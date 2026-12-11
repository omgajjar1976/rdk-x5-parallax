"""Pure helpers (no ROS, no BPU) so they can be tested on any machine."""

import ctypes
import os

import cv2
import numpy as np


_LB = {}


def nv12_resized(y, uv, height, width):
    """An NV12 frame (y: HxW, uv: H/2 x W/2 x 2) shrunk to height x width: one (height * 3/2, width) buffer, as the lane model takes it."""
    small_y = cv2.resize(y, (width, height), interpolation=cv2.INTER_AREA)
    small_uv = cv2.resize(uv, (width // 2, height // 2), interpolation=cv2.INTER_AREA)
    return np.vstack([small_y, small_uv.reshape(height // 2, width)])


def lines_mask(scores, size):
    """The lane model's two score planes (2, h, w: not a line, a line) -> a mask of `size` (height, width), 255 on lines."""
    mask = (scores[1] > scores[0]).astype(np.uint8) * 255
    return cv2.resize(mask, (size[1], size[0]), interpolation=cv2.INTER_NEAREST)


def letterbox_nv12(y, uv, size=640):
    """Letterbox an NV12 frame (y: HxW, uv: H/2 x W/2 x 2) to the model input; size: a side or (height, width).

    Reuses one output buffer per input size; an exact 2x downscale (1280-wide camera) is a strided copy.
    """
    h, w = y.shape
    H, W = (size, size) if isinstance(size, int) else size
    s = min(W / w, H / h)
    nw, nh = int(w * s) // 2 * 2, int(h * s) // 2 * 2
    top, left = (H - nh) // 2 // 2 * 2, (W - nw) // 2 // 2 * 2
    if (h, w, H, W) not in _LB:
        buf = np.empty(H * W * 3 // 2, np.uint8)
        buf[: H * W] = 127
        buf[H * W :] = 128
        _LB[(h, w, H, W)] = buf
    buf = _LB[(h, w, H, W)]
    oy = buf[: H * W].reshape(H, W)
    ouv = buf[H * W :].reshape(H // 2, W // 2, 2)
    if (nw, nh) == (w // 2, h // 2):
        oy[top : top + nh, left : left + nw] = y[::2, ::2]
        ouv[top // 2 : (top + nh) // 2, left // 2 : (left + nw) // 2] = uv[::2, ::2]
    else:
        oy[top : top + nh, left : left + nw] = cv2.resize(y, (nw, nh), interpolation=cv2.INTER_AREA)
        ouv[top // 2 : (top + nh) // 2, left // 2 : (left + nw) // 2] = cv2.resize(
            uv, (nw // 2, nh // 2), interpolation=cv2.INTER_AREA
        )
    return buf.reshape(1, H * 3 // 2, W, 1)


def bgr_pair_to_nv12(left, right):
    """Two BGR frames -> one NV12 frame, left on top of right (the mipi_cam /image_combine_raw layout)."""
    both = np.vstack([left, right])
    h, w = both.shape[:2]
    i420 = cv2.cvtColor(both, cv2.COLOR_BGR2YUV_I420).reshape(-1)
    out = np.empty_like(i420)
    out[: w * h] = i420[: w * h]
    out[w * h :: 2] = i420[w * h : w * h + w * h // 4]  # U
    out[w * h + 1 :: 2] = i420[w * h + w * h // 4 :]  # V
    return out


def p3_metres_to_mm(p):
    """Projection matrix with Tx = -fx*B in px*m -> px*mm, the unit mipi_cam publishes and stereo_yolo reads."""
    q = list(p)
    q[3] *= 1000.0
    return q


TRAFFIC_LIGHT = 9  # COCO class id

# Second look at the upper part of the picture, at 2x: three overlapping tiles, half the image wide, in the model's
# shape (input height / width = 0.6). Small, far traffic lights are only a few pixels in the whole picture.
TILE_COUNT, TILE_TOP, TILE_ZOOM, TILE_ASPECT = 3, 40 / 352, 2, 0.6


def overlaps(boxes, others, threshold):
    """-> for each of `boxes` (xyxy) whether its overlap (intersection over union) with any of `others` exceeds threshold."""
    out = np.zeros(len(boxes), bool)
    for o in others:
        w = np.minimum(boxes[:, 2], o[2]) - np.maximum(boxes[:, 0], o[0])
        h = np.minimum(boxes[:, 3], o[3]) - np.maximum(boxes[:, 1], o[1])
        both = np.maximum(w, 0) * np.maximum(h, 0)
        either = (boxes[:, 2] - boxes[:, 0]) * (boxes[:, 3] - boxes[:, 1]) + (o[2] - o[0]) * (o[3] - o[1]) - both
        out |= both > threshold * either
    return out


def zoom2x(img):
    """Twice as large in both directions, bilinear, exact integers: out[2i] = (3 in[i] + in[i-1] + 2) // 4 and
    out[2i+1] = (3 in[i] + in[i+1] + 2) // 4, edges repeated. img: HxW or HxWxC uint8. Same arithmetic in C++."""

    def up(x, axis):
        n = x.shape[axis]
        x = x.astype(np.uint16)
        before = np.take(x, np.maximum(np.arange(n) - 1, 0), axis)
        after = np.take(x, np.minimum(np.arange(n) + 1, n - 1), axis)
        pair = np.stack([(3 * x + before + 2) >> 2, (3 * x + after + 2) >> 2], axis + 1)
        shape = list(x.shape)
        shape[axis] = 2 * n
        return pair.reshape(shape).astype(np.uint8)

    return up(up(img, 1), 0)


def tile_rect(k, width, height):
    """-> (x, y, w, h) of tile k (mod 3) in image pixels."""
    tw = width // 2
    return (width // 4) * (k % TILE_COUNT), round(TILE_TOP * height), tw, int(tw * TILE_ASPECT)


def tile_boxes_back(xyxy, rect):
    """Boxes found in the 2x enlarged tile -> image pixels."""
    x, y, _, _ = rect
    return xyxy / TILE_ZOOM + np.array([x, y, x, y], np.float32)


def wanted(ids, scores, score, light_score):
    """-> mask of detections to keep. Traffic lights have their own, lower threshold: their lamp must still be read as a
    clearly lit colour, and a head of 7 x 18 px against a dark wall scored only 0.15-0.24."""
    return scores >= np.where(ids == TRAFFIC_LIGHT, light_score, score)


def decode_yolov8_level(cls, box, scale, stride, score):
    """One YOLOv8 head level (cls: [..]HxWxC logits, box: [..]HxWx64 DFL bins) -> xyxy (model input px), class ids, scores.

    A flat (cells x C) cls is read as a square grid.

    scale: per-channel dequant scale for an int32 box output (64,), or None for float output.
    Only rows above the score threshold are dequantized and decoded.
    """
    c = cls.reshape(-1, cls.shape[-1])
    mx = c.max(1)
    idx = np.flatnonzero(mx >= -np.log(1 / score - 1))
    if idx.size == 0:
        return np.zeros((0, 4), np.float32), np.zeros(0, int), np.zeros(0, np.float32)
    ids = c[idx].argmax(1)
    sc = 1 / (1 + np.exp(-mx[idx]))
    b = box.reshape(-1, box.shape[-1])[idx].astype(np.float32)
    if scale is not None:
        b *= scale
    b = b.reshape(-1, 4, 16)
    b = np.exp(b - b.max(2, keepdims=True))
    ltrb = (b * np.arange(16, dtype=np.float32)).sum(2) / b.sum(2)
    g = cls.shape[-2] if cls.ndim >= 3 else int(round(np.sqrt(c.shape[0])))  # grid width
    gx, gy = idx % g + 0.5, idx // g + 0.5
    xyxy = np.stack([gx - ltrb[:, 0], gy - ltrb[:, 1], gx + ltrb[:, 2], gy + ltrb[:, 3]], 1) * stride
    return xyxy.astype(np.float32), ids, sc.astype(np.float32)


def nms(xyxy, scores, ids, iou=0.45, score=0.0):
    """Class-wise NMS (OpenCV); returns kept indices."""
    if len(xyxy) == 0:
        return np.zeros(0, int)
    xywh = np.c_[xyxy[:, :2], xyxy[:, 2:] - xyxy[:, :2]].tolist()
    return np.asarray(cv2.dnn.NMSBoxesBatched(xywh, scores.tolist(), ids.tolist(), score, iou), int).reshape(-1)


def search_px(fxB, min_distance_m, full=260):
    """Disparity search range (px) that reaches min_distance_m; the full range if that is 0 or fx*B is unknown."""
    return full if not fxB or min_distance_m <= 0 else min(full, int(fxB / min_distance_m) + 2)


def _load_native():
    """The C++ version of box_disparity (native/box_disparity.cpp), if tools/build_native.sh has built it.
    PARALLAX_NATIVE=0 keeps the Python version."""
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'native', 'libparallax_stereo.so')
    if os.environ.get('PARALLAX_NATIVE') == '0' or not os.path.exists(path):
        return None
    fn = ctypes.CDLL(path).parallax_box_disparity
    u8 = np.ctypeslib.ndpointer(np.uint8, ndim=2, flags='C_CONTIGUOUS')
    f64 = np.ctypeslib.ndpointer(np.float64, ndim=1, flags='C_CONTIGUOUS')
    fn.argtypes = [
        u8,
        u8,
        ctypes.c_int,
        ctypes.c_int,
        ctypes.c_int,
        f64,
        ctypes.c_int,
        ctypes.c_int,
        ctypes.c_double,
        ctypes.c_double,
        ctypes.c_int,
        f64,
    ]
    fn.restype = ctypes.c_int
    return fn


NATIVE = _load_native()


def box_disparity(L, R, box, max_disp=260, half=7, min_std=12.0, min_ncc=0.75, grid=7, pool=None):
    """Median disparity of one box: the C++ version when it is built, else box_disparity_py (same results)."""
    if NATIVE is not None and L.dtype == np.uint8 and R.dtype == np.uint8 and L.shape == R.shape:
        a, b = np.ascontiguousarray(L), np.ascontiguousarray(R)
        out = np.zeros(2)
        n = NATIVE(
            a,
            b,
            a.shape[0],
            a.shape[1],
            a.shape[1],
            np.array(box, np.float64).reshape(4),
            int(max_disp),
            half,
            min_std,
            min_ncc,
            grid,
            out,
        )
        if n >= 0:  # -1: sizes the C++ code does not take; fall through to Python
            return (float(out[0]), float(out[1]), n) if n >= 5 else (None, None, n)
    return box_disparity_py(L, R, box, max_disp, half, min_std, min_ncc, grid, pool)


def box_disparity_py(L, R, box, max_disp=260, half=7, min_std=12.0, min_ncc=0.75, grid=7, pool=None):
    """Median disparity (px, R shifted left) over textured patches in the middle of box; None if too few.

    Returns (median, iqr, n_patches). L, R: rectified grey images, same size. pool: a thread pool to share the patch rows
    (OpenCV releases the GIL; same result, set cv2 to 1 thread). Python per box took ~39 ms on the board without it.
    """
    h, w = L.shape
    x0, y0, x1, y1 = box
    # central 60% of the box: less background bleeding in at the edges
    cx0, cx1 = x0 + 0.2 * (x1 - x0), x1 - 0.2 * (x1 - x0)
    cy0, cy1 = y0 + 0.2 * (y1 - y0), y1 - 0.2 * (y1 - y0)
    # at most grid x grid patch centres per box: cost stays flat for big boxes (a tall bottle took 890 ms;
    # each small matchTemplate costs ~1.3 ms on the busy A55 cores, so the grid is kept small)
    # both ends clipped so every patch lies fully inside the image, also for boxes hugging an edge
    vs = np.unique(np.linspace(*np.clip((cy0, cy1), half, h - half - 2), grid).astype(int))
    us = np.unique(np.linspace(*np.clip((cx0, cx1), half + 1, w - half - 2), grid).astype(int))

    def row(v):
        ds = []
        for u in us:
            p = L[v - half : v + half + 1, u - half : u + half + 1]
            if cv2.meanStdDev(p)[1][0, 0] < min_std:
                continue
            a = max(0, u - half - max_disp)
            strip = R[v - half : v + half + 1, a : u + half + 1]
            r = cv2.matchTemplate(strip, p, cv2.TM_CCOEFF_NORMED)[0]
            k = int(np.argmax(r))
            if r[k] < min_ncc or k == 0 or k == len(r) - 1:
                continue
            den = r[k - 1] - 2 * r[k] + r[k + 1]
            off = 0.5 * (r[k - 1] - r[k + 1]) / den if den < 0 else 0.0
            ds.append((u - half) - (a + k + off))
        return ds

    ds = [d for found in (pool.map(row, vs) if pool else map(row, vs)) for d in found]
    if len(ds) < 5:
        return None, None, len(ds)
    ds = np.asarray(ds)
    q1, med, q3 = np.percentile(ds, [25, 50, 75])
    return float(med), float(q3 - q1), len(ds)


def net_distance(depth_mm, box):
    """Distance a depth network (StereoNet, uint16 mm, same pixels as the left image) gives what stands in a box
    (x, y, w, h): a low percentile of the box's central part, so background seen around the object does not win."""
    x, y, w, h = box
    d = depth_mm[
        y + int(0.2 * h) : y + max(int(0.8 * h), int(0.2 * h) + 1),
        x + int(0.2 * w) : x + max(int(0.8 * w), int(0.2 * w) + 1),
    ]
    v = d[(d > 300) & (d < 65000)]
    return float(np.percentile(v, 35)) / 1000.0 if v.size >= max(4, 0.2 * d.size) else float('nan')


def nearer_check(z, depth_mm, box, gate_m):
    """Our distance, checked against the network's: under `gate_m` the nearer of the two. Never makes an object farther,
    never invents or removes one; a missing distance stays missing (the planner has its own rules for that)."""
    if depth_mm is None or not z < gate_m:
        return z
    other = net_distance(depth_mm, box)
    return min(z, other) if other == other else z
