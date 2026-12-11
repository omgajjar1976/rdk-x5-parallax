"""What the left camera shows at a junction: the stop line, the traffic light heads and the straight lane ahead.
Pure (no ROS). Same flat-road assumptions as lane_geom.

A stop line is paint ACROSS our lane and short along it: a top view of the lane, a top-hat along the road that keeps
only marks shorter than a metre (lane lines and zebra stripes run far longer), and the nearest row where such marks
reach across the lane."""

import cv2
import numpy as np

from lane_geom import centre_y
from car import CAM_FORWARD_M, CAM_HEIGHT_M, CAM_LEFT_M

X_MIN, X_MAX, X_STEP, Y_STEP = 6.5, 22.0, 0.1, 0.05
HALF_M = 2.2  # looked at on each side of the lane centre (inside the lane lines)
SHORT_M = 1.1  # paint longer than this along the road is not a stop line
CONTRAST = 25  # grey levels above the road
COVER, SPAN = 0.35, 0.75  # share of the width painted (the line is dashed), and from first to last paint


class StopLine:
    def __init__(self, fx, fy, cx, cy):
        self.fx, self.fy, self.cx, self.cy = fx, fy, cx, cy
        self.xs = np.arange(X_MIN, X_MAX + 1e-6, X_STEP)
        self.offs = np.arange(HALF_M, -HALF_M - 1e-6, -Y_STEP)  # left to right
        self.kernel = np.ones((int(SHORT_M / X_STEP) | 1, 1), np.uint8)

    def find(self, grey, fit=None):
        """-> distance (m, forward from the REAR AXLE) of the nearest paint across our lane, or None."""
        cover, span = self.profile(grey, fit)
        ok = (cover >= COVER) & (span >= SPAN)
        for r in np.nonzero(ok)[0]:  # a neighbouring row must carry some of it too
            if (r > 0 and cover[r - 1] >= COVER / 2) or (r + 1 < len(cover) and cover[r + 1] >= COVER / 2):
                return float(self.xs[r])
        return None

    def profile(self, grey, fit=None):
        """-> per row of the road ahead: (share painted across the lane, share from the first to the last paint)."""
        # each row runs at right angles to the LANE, not to the car: the approach may still be on a bend
        x = self.xs[:, None]
        centre = centre_y(fit, self.xs)[:, None] if fit else 0.0
        slope = (fit[1] + 2 * fit[2] * self.xs)[:, None] if fit else 0.0
        w = self.offs[None, :]
        z = np.maximum(x - w * slope - CAM_FORWARD_M, 2.0)
        u = (self.cx - self.fx * (centre + w - CAM_LEFT_M) / z).astype(np.float32)
        v = np.broadcast_to(self.cy + self.fy * CAM_HEIGHT_M / z, u.shape).astype(np.float32)
        top = cv2.remap(grey, u, v, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)  # row 0 = nearest
        short = cv2.morphologyEx(top, cv2.MORPH_TOPHAT, self.kernel) > CONTRAST
        cover = short.mean(1)
        first = np.argmax(short, 1)
        last = short.shape[1] - 1 - np.argmax(short[:, ::-1], 1)
        span = np.where(cover > 0, (last - first) / (short.shape[1] - 1), 0.0)
        return cover, span


RED, AMBER, GREEN = 1, 2, 3
NAMES = {0: 'unknown', RED: 'red', AMBER: 'amber', GREEN: 'green'}
UPRIGHT = 1.5  # a signal head standing on a post: its height over its width, at least
LAMP_SAT_SHARE = 0.8  # of the most saturated lit pixel: only those count
LAMP_PIXELS = 3  # lit pixels needed: a head is only about 8 x 18 px at the stop line (4 missed the pole's green)


LAMP_PAD = 2  # pixels around the detector's box: a lamp is 4 px and a box 1-2 px off lost it (green most often)


def lamp_crop(bgr, box):
    """The pixels to read for a traffic-light box (x0, y0, x1, y1)."""
    x0, y0, x1, y1 = (int(v) for v in box)
    return bgr[max(y0 - LAMP_PAD, 0) : y1 + 1 + LAMP_PAD, max(x0 - LAMP_PAD, 0) : x1 + 1 + LAMP_PAD]


LAMP_MIN_S, LAMP_MIN_V = 110, 170  # a lit lamp: saturated and bright
LAMP_AREA_PX = (3, 700)
LAMP_FILL = 0.45  # share of its bounding box a round lamp fills
LAMP_RING_PX, LAMP_DARK_RING = (
    3,
    0.6,
)  # the housing: this share of the ring around a lit lamp must be well below the lamp's brightness
LAMP_DARK_V = 0.6


def find_lamps(bgr, horizon=None):
    """Lit signal lamps in a picture, whatever the detector says, for any signal: a compact, saturated, bright blob of a lamp's hue
    with a dark housing around it. A red wall, the sky, blue glass, a car's tail light (no housing) are not. The colour comes with the
    blob, not from counting pixels of a box. -> [(x, y, w, h, colour, score)] (score: how well it fills its box and how dark the ring is).
    horizon: the picture row of the camera's own height: a signal's lamps hang above the camera, road paint and tail lights do not."""
    if bgr is None or bgr.size == 0:
        return []
    if horizon is not None:
        bgr = bgr[: max(int(horizon), 0)]
        if bgr.size == 0:
            return []
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    h, sat, val = hsv[..., 0], hsv[..., 1], hsv[..., 2]
    bright = (sat >= LAMP_MIN_S) & (val >= LAMP_MIN_V)
    hues = ((RED, (h < 8) | (h > 165)), (AMBER, (h >= 12) & (h <= 35)), (GREEN, (h >= 45) & (h <= 100)))
    out = []
    for colour, band in hues:
        mask = (bright & band).astype(np.uint8)
        count, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
        for i in range(1, count):
            x, y, w, hh, area = (int(v) for v in stats[i])
            if not LAMP_AREA_PX[0] <= area <= LAMP_AREA_PX[1] or not 0.4 <= w / hh <= 2.5 or area < LAMP_FILL * w * hh:
                continue
            x0, y0 = max(x - LAMP_RING_PX, 0), max(y - LAMP_RING_PX, 0)
            x1, y1 = min(x + w + LAMP_RING_PX, h.shape[1]), min(y + hh + LAMP_RING_PX, h.shape[0])
            window = val[y0:y1, x0:x1]
            ring = labels[y0:y1, x0:x1] != i  # everything near the blob but the blob itself
            lamp_v = float(val[labels == i].mean())
            dark = float((window[ring] < LAMP_DARK_V * lamp_v).mean()) if ring.any() else 0.0
            if dark >= LAMP_DARK_RING:
                out.append((x, y, w, hh, colour, round(dark * area / (w * hh), 3)))
    return out


def lamp_colour(bgr):
    """The lit lamp in a traffic-light box: RED, AMBER, GREEN or 0 (nothing clearly lit)."""
    if bgr.size == 0:
        return 0
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    h, s, v = hsv[..., 0].astype(int), hsv[..., 1], hsv[..., 2]
    lit = (s > 70) & (v > 110)  # the unlit lamps, the housing and the sky are dimmer or paler
    band = (
        (h < 8) | (h > 165) | ((h >= 12) & (h <= 35)) | ((h >= 45) & (h <= 100))
    )  # the hues of a red, amber or green lamp
    if (
        lit & band
    ).any():  # a lit lamp is the most saturated of those: a red brick wall behind a small green lamp is not (J11, 6 Dec)
        lit &= band & (s >= LAMP_SAT_SHARE * s[lit & band].max())  # (other hues, blue glass for one, do not compete)
    n = {
        RED: int((lit & ((h < 8) | (h > 165))).sum()),
        AMBER: int((lit & (h >= 12) & (h <= 35)).sum()),
        GREEN: int((lit & (h >= 45) & (h <= 100)).sum()),
    }
    best = max(n, key=n.get)
    return best if n[best] >= LAMP_PIXELS and n[best] >= 0.7 * sum(n.values()) else 0


def head_colour(bgr, box):
    """The lit lamp of a detected traffic light: the pixel count of the box (lamp_colour), and only where that finds nothing the blob finder
    (find_lamps). The finder first misread an upright head as red during green in the live, chroma-subsampled pictures. 0: nothing lit."""
    crop = lamp_crop(bgr, box)
    colour = lamp_colour(crop)
    if colour:
        return colour
    blobs = find_lamps(crop)
    return max(blobs, key=lambda b: b[5] * b[2] * b[3])[4] if blobs else 0


ROI_SCALE, ROI_REACH = (
    3,
    1.6,
)  # a region where the map puts one of our heads is read at 3x, over its own size times 1.6 and a margin


def lamp_crop_box(bgr, u, v, w, h):
    """The picture region read for a head the map puts at centre u, v with size w x h: (x0, y0, x1, y1)."""
    half = int(ROI_REACH * max(w, h)) + 8
    return (
        max(int(u) - half, 0),
        max(int(v) - half, 0),
        min(int(u) + half, bgr.shape[1]),
        min(int(v) + half, bgr.shape[0]),
    )


ARROW_DARK_V, ARROW_GLYPH_V, ARROW_SURROUND = (
    60,
    70,
    0.55,
)  # the housing is dark (V < 60); a lamp's glyph in it is V >= 70 with housing around it
ARROW_LIT_V, ARROW_LEAD_V, ARROW_GAP_PX = (
    130,
    25,
    2,
)  # the lit glyph: at least V 130 and 25 above any other; glyph pixels more than 2 px apart are separate lamps


def lit_lamp_position(bgr):
    """The lit lamp of an arrow head by WHERE it is, for when its colour is lost: a lit green arrow renders almost white at 22 x 8 px (9 Dec: 84 of
    84 frames of a true green read as nothing). The head's lamps are in a row, red, amber, green from the left; the glyphs of the unlit ones are dim
    (V 80-110), the lit one is brighter (V 130+). Glyph pixels (dim or bright, with the dark housing around them) are grouped by column into
    lamps; the brightest lamp is the lit one: first = RED, last = GREEN, between = AMBER. 0: fewer than two lamps, or none clearly brighter."""
    if bgr is None or bgr.size == 0:
        return 0
    v = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)[..., 2].astype(np.float32)
    share = cv2.blur((v < ARROW_DARK_V).astype(np.float32), (7, 7))
    ys, xs = np.nonzero((v >= ARROW_GLYPH_V) & (share >= ARROW_SURROUND))
    if len(xs) < 4:
        return 0
    order = np.argsort(xs, kind='stable')
    xs, ys = xs[order], ys[order]
    groups = [[0]]
    for i in range(1, len(xs)):
        if xs[i] - xs[i - 1] > ARROW_GAP_PX:
            groups.append([i])
        else:
            groups[-1].append(i)
    if len(groups) < 2:
        return 0
    peaks = [max(v[ys[i], xs[i]] for i in g) for g in groups]
    best = int(np.argmax(peaks))
    others = max(p for k, p in enumerate(peaks) if k != best)
    if peaks[best] < ARROW_LIT_V or peaks[best] - others < ARROW_LEAD_V:
        return 0
    return RED if best == 0 else (GREEN if best == len(groups) - 1 else AMBER)


def read_region(bgr, u, v, w, h):
    """The lit lamp in the region where the map says one of our heads is (centre u, v and size w x h in pixels), read directly: the detector finds
    a head of 23 x 9 px only some of the time (score 0.3-0.6) and then not always the same lamp. The region is read at ROI_SCALE: a lit lamp that
    is one clear blob in its dark housing gives its colour (two different colours: the larger blob); none, the pixel count. 0: nothing lit."""
    x0, y0, x1, y1 = lamp_crop_box(bgr, u, v, w, h)
    if x1 - x0 < 4 or y1 - y0 < 4:
        return 0
    big = cv2.resize(bgr[y0:y1, x0:x1], None, fx=ROI_SCALE, fy=ROI_SCALE, interpolation=cv2.INTER_LINEAR)
    blobs = find_lamps(big)
    if blobs:
        return max(blobs, key=lambda b: b[5] * b[2] * b[3])[4]
    return lamp_colour(big) or lit_lamp_position(bgr[y0:y1, x0:x1])


def overhead_colour(heads, centre_x):
    """Colour of the overhead (lying) head for going straight, 0 = not seen: it can take a state away, never give one.
    centre_x: the camera axis (px); from our lane the left-turn head hangs left of it, the straight one right of it."""
    over = [(b, c) for b, c in heads if b[2] >= b[3] and b[0] + b[2] / 2 > centre_x and c]
    return max(over, key=lambda h: h[0][0])[1] if over else 0


def straight_signal(heads, centre_x):
    """heads: [((x, y, w, h), colour)] of every traffic light seen. -> the state for driving STRAIGHT, or 0.
    All upright heads (at least 1.5 times as tall as wide: the three lamps in a column) must show the same readable colour;
    the city's pole is the only one there, in San Francisco another road's post is visible too, and then the car stays
    stopped. Guessing which head is ours from where it appears once ran a red light (6 Dec): that needs the map. The
    overhead head on our side must not contradict it; the other overhead head is the left-turn light and is ignored.
    (Asking for both overhead heads failed on the board, whose detector often finds only one of them.)"""
    colours = {c for b, c in heads if b[3] >= UPRIGHT * b[2] and c}
    if len(colours) != 1:
        return 0
    colour = colours.pop()
    return colour if overhead_colour(heads, centre_x) in (0, colour) else 0


ARM_X_MIN, ARM_X_MAX = 5.0, 14.0  # the straight approach arm seen from the stop line
ARM_MARK_M, ARM_CONTRAST = 0.6, 30
ARM_SLOPES = np.arange(-0.25, 0.2501, 0.005)
ARM_HALVES = np.arange(2.4, 3.001, 0.05)
ARM_ROWS = (15, 6)  # image rows needed on the better / the weaker (dashed) line


class ArmLine:
    """One STRAIGHT lane through the paint ahead: centre y(x) = a + b x, its lines at +/- half. Seen while waiting."""

    def __init__(self, fx, fy, cx, cy):
        self.xs = np.arange(ARM_X_MIN, ARM_X_MAX + 1e-6, 0.1)
        self.ys = np.arange(8.0, -8.0 - 1e-6, -0.05)
        z = (self.xs - CAM_FORWARD_M)[:, None]
        self.map_u = (cx - fx * (self.ys[None, :] - CAM_LEFT_M) / z).astype(np.float32)
        self.map_v = np.repeat((cy + fy * CAM_HEIGHT_M / z).astype(np.float32), len(self.ys), 1)
        self.kernel = np.ones((1, int(ARM_MARK_M / 0.05) | 1), np.uint8)

    def _best(self, r, x, y, slopes):
        """-> (score, a, b, half) of the best pair of lines over these slopes, or None."""
        n, rows_n = len(slopes), len(self.xs)
        k = np.round((y[None, :] - slopes[:, None] * x[None, :]) / 0.1).astype(np.int32) + 100  # offset bins of 0.1 m
        np.clip(k, 0, 200, out=k)
        seen = np.zeros(n * rows_n * 201, np.uint8)
        seen[((np.arange(n, dtype=np.int32)[:, None] * rows_n + r[None, :]) * 201 + k).ravel()] = 1
        seen = seen.reshape(n, rows_n, 201)
        seen[..., 0] = seen[..., 200] = 0  # the clipped ends are not paint
        near = seen.copy()
        near[..., 1:] |= seen[..., :-1]
        near[..., :-1] |= seen[..., 1:]
        rows = near.sum(1, dtype=np.int32)  # (slopes, offsets): rows with paint there
        best = None
        for half in ARM_HALVES:
            h = int(round(half / 0.1))
            left, right = rows[:, 2 * h :], rows[:, : 201 - 2 * h]  # lines at centre +h and -h
            centre = (np.arange(left.shape[1]) + h - 100) * 0.1
            good = (
                (np.maximum(left, right) >= ARM_ROWS[0])
                & (np.minimum(left, right) >= ARM_ROWS[1])
                & (np.abs(centre) < 1.8)
            )
            score = np.where(good, left + right, 0)
            i, j = np.unravel_index(int(np.argmax(score)), score.shape)
            if score[i, j] and (best is None or score[i, j] > best[0]):
                best = (int(score[i, j]), float(centre[j]), float(slopes[i]), float(half))
        return best

    def find(self, grey):
        """-> (a, b, half) or None."""
        top = cv2.remap(grey, self.map_u, self.map_v, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=0)
        r, c = np.nonzero(cv2.morphologyEx(top, cv2.MORPH_TOPHAT, self.kernel) > ARM_CONTRAST)
        if len(r) < sum(ARM_ROWS):
            return None
        x, y = self.xs[r], self.ys[c]
        # the slope at which the paint piles up into two lines: coarse, then fine around the best (all slopes at once)
        best = self._best(r, x, y, ARM_SLOPES[::4])
        if best is None:
            return None
        best = max(best, self._best(r, x, y, best[2] + ARM_SLOPES[:9] - ARM_SLOPES[4]) or best)
        _, a, b, half = best
        for _ in range(2):  # refine on the paint belonging to the two lines
            off = y - (a + b * x)
            side = np.where(np.abs(off - half) < 0.25, 1.0, np.where(np.abs(off + half) < 0.25, -1.0, 0.0))
            m = side != 0
            if m.sum() < sum(ARM_ROWS):
                return None
            a, b, half = np.linalg.lstsq(np.c_[np.ones(m.sum()), x[m], side[m]], y[m], rcond=None)[0]
        return float(a), float(b), float(half)
