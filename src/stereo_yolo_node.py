#!/usr/bin/env python3
"""YOLO11 on the BPU + a stereo distance per object + the lane, for the RDK X5 with a GS130W stereo camera.

In:  /image_combine_raw  (sensor_msgs/Image nv12, left on top of right, rectified by mipi_cam,
                          which must run with mipi_rotation:=90.0 so disparity is horizontal)
     /image_combine_raw/right/camera_info  (rectified P: fx = P[0], fx*B = -P[3] in px*mm)
     /hil/ego/speed, /hil/planner/held     (lane work only: at rest, and while crossing a junction)
Out: /stereo_yolo/detections  (ai_msgs/PerceptionTargets, same stamp as the image;
                               roi type = "<class> <Z>m" for the web view, attribute distance_m)
     /stereo_yolo/lane        (std_msgs/String JSON {stamp, fit, stop, arm}, with lane_cam_height_m > 0)
     /stereo_yolo/perf        (std_msgs/String JSON, timings per frame)

Distance per box: NCC patch search along the same row in the right image over the central part of
the box, median disparity with sub-pixel fit, Z = fx*B / d (planar depth from the left camera).
"""

import collections
import json
import os
import sys
import time
from concurrent.futures import ThreadPoolExecutor

import cv2
import numpy as np
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Float32, String
from ai_msgs.msg import Attribute, PerceptionTargets, Roi, Target

# D-Robotics helpers (package hobot-sp-samples). The board-only imports sit in load_model/detect so that a laptop backend
# can subclass this node and replace just those two.
PYDEV = os.environ.get('PYDEV_DEMO', '/app/pydev_demo')

AT_REST_MPS = 0.3  # below this the car counts as standing
STOP_RECENT_S = 120.0  # the straight lane ahead is looked for this long after a stop line was last seen...
ARM_EVERY = 4  # ...and only every 4th frame
STRAIGHT_C2 = 0.01  # the approach lane may be carried straight on if it bends less than this (1/m: radius over 100 m, at most 1.1 m off over 15 m)
SUMMARY_FRAMES = 30  # one log line per this many frames

import stereo_geom  # noqa: E402
from junction_vision import NAMES, ArmLine, StopLine, find_lamps, head_colour, lamp_crop_box, read_region  # noqa: E402
from lane_geom import LANE_WIDTH_M, LaneTracker  # noqa: E402
from node_main import run_node  # noqa: E402
from stereo_geom import (
    box_disparity,
    lines_mask,
    nv12_resized,
    decode_yolov8_level,
    TRAFFIC_LIGHT,
    TILE_COUNT,
    letterbox_nv12,
    nms,
    search_px,
    overlaps,
    tile_boxes_back,
    tile_rect,
    wanted,
    zoom2x,
)  # noqa: E402

COCO = [l.strip() for l in open(os.path.join(PYDEV, '02_detection_sample/03_ultralytics_yolov8/coco_classes.names'))]


class StereoYolo(Node):
    def __init__(self):
        super().__init__('stereo_yolo')
        self.declare_parameter('model', '/app/pydev_demo/models/yolo11m_detect_bayese_640x640_nv12_modified.bin')
        self.declare_parameter('score_thres', 0.25)
        self.declare_parameter('light_score_thres', 0.12)  # traffic lights only
        self.declare_parameter('nms_thres', 0.45)
        self.closer_look = self.declare_parameter('closer_look', True).value  # a 2x second look while waiting at a line
        self.blob_lamps = self.declare_parameter(
            'blob_lamps', True
        ).value  # lit lamps found by their own look, whatever the detector says
        self.horizon = None  # the picture row of the camera's own height (cy)
        text = os.environ.get(
            'LANE_BLACKOUT', ''
        )  # test hook: 'from,to' simulation seconds in which the camera's lane is dropped
        self.blackout = tuple(float(v) for v in text.split(',')) if text else None
        self.look_closer = False  # on while the car stands after a stop line (set with the lane work)
        self.direct_ok = (
            False  # the map's heads were all read directly in the last frame: the zoomed second look is not needed
        )
        self.tiles = collections.deque(maxlen=TILE_COUNT)  # traffic lights of the last tiles
        self.tile_n = 0
        self.score = self.get_parameter('score_thres').value
        self.light_score = self.get_parameter('light_score_thres').value
        self.nms = self.get_parameter('nms_thres').value
        self.load_model()
        self.load_lane_model(self.declare_parameter('lane_model', 'none').value)
        # nearest distance that must be measurable; sets the stereo search range (0 = full 260 px, for close-range use)
        self.min_distance = self.declare_parameter('min_distance_m', 0.0).value
        threads = self.declare_parameter('stereo_threads', os.cpu_count() or 1).value
        self.pool = ThreadPoolExecutor(threads) if threads > 1 else None
        if self.pool:
            cv2.setNumThreads(1)  # our threads share the patches; OpenCV's own would only get in their way
        self.fxB = None  # px*m, from camera_info
        # lane following: camera height above the road (m); 0 = off. Position of the left camera from the rear axle.
        self.lane_height = self.declare_parameter('lane_cam_height_m', 0.0).value
        self.lane_forward = self.declare_parameter('lane_cam_forward_m', 1.72).value
        self.lane_left = self.declare_parameter('lane_cam_left_m', 0.04).value
        self.lane_width = self.declare_parameter('lane_width_m', LANE_WIDTH_M).value  # from the map
        self.lane = None
        self.pub_lane = self.create_publisher(String, '/stereo_yolo/lane', 10)
        self.pub_lane_mask = self.create_publisher(
            Image, '/stereo_yolo/lane_mask', 2
        )  # the network's lane lines, half size
        self.acc, self.t_acc = [], time.perf_counter()
        self.create_subscription(CameraInfo, '/image_combine_raw/right/camera_info', self.on_info, 1)
        # depth 1: newest frame, no backlog; RELIABLE because best-effort drops whole 4 MB frames (got none)
        latest = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Image, '/image_combine_raw', self.on_image, latest)
        self.pub = self.create_publisher(PerceptionTargets, '/stereo_yolo/detections', 10)
        self.pub_perf = self.create_publisher(String, '/stereo_yolo/perf', 10)
        self.ego_speed = None  # the car's speedometer: the junction's lane line is looked for only at rest
        self.stop_seen_t, self.frame_n = -1e9, 0
        # crossing a junction the planner follows a held line; the lane search starts from it, not from the last paint seen
        # (a tracker still holding the approach bend locked onto the NEXT lane on the far side)
        self.held = None
        self.head_rois = None  # where the planner's map says our signal heads are in the picture: [[u, v, w, h], ...]
        self.create_subscription(
            String, '/hil/planner/heads', lambda m: setattr(self, 'head_rois', json.loads(m.data)), 1
        )
        self.create_subscription(String, '/hil/planner/held', lambda m: setattr(self, 'held', json.loads(m.data)), 1)
        self.create_subscription(Float32, '/hil/ego/speed', lambda m: setattr(self, 'ego_speed', m.data), 1)
        self.get_logger().info(f'model {self.mn} loaded | stereo distance: {"C++" if stereo_geom.NATIVE else "Python"}')

    def load_model(self):
        import hbm_runtime

        self.m = hbm_runtime.HB_HBMRuntime(self.get_parameter('model').value)
        self.mn = self.m.model_names[0]
        self.inp = self.m.input_names[self.mn][0]
        outs = self.m.output_names[self.mn]
        shp = self.m.output_shapes[self.mn]
        self.quants = self.m.output_quants[self.mn]
        # the model's own input size (640x640 or e.g. 640x384; NV12 inputs are described as 1x3xHxW)
        self.in_h, self.in_w = (int(v) for v in self.m.input_shapes[self.mn][self.inp][-2:])
        # pair class/box heads by grid size (output order differs between model builds)
        self.heads = [
            (
                next(k for k in outs if shp[k][1] == self.in_h // s and shp[k][-1] == 80),
                next(k for k in outs if shp[k][1] == self.in_h // s and shp[k][-1] == 64),
                s,
            )
            for s in (8, 16, 32)
        ]
        self.scales = {
            k: (q.scale.astype(np.float32) if int(q.quant_type) == 2 else None) for k, q in self.quants.items()
        }

    def on_info(self, ci):
        if self.lane_height > 0 and self.lane is None and ci.p[0] > 0:
            self.lane = LaneTracker(
                ci.p[0], ci.p[5], ci.p[2], ci.p[6], self.lane_height, self.lane_forward, self.lane_left, self.lane_width
            )
            self.stop_line = StopLine(ci.p[0], ci.p[5], ci.p[2], ci.p[6])
            self.arm_line = ArmLine(ci.p[0], ci.p[5], ci.p[2], ci.p[6])
        if ci.p[0] > 0 and ci.p[3] < 0:
            fxB = -ci.p[3] / 1000.0  # P[3] = -fx*B with B in mm
            if self.fxB is None:
                self.get_logger().info(
                    f'rectified fx={ci.p[0]:.2f}px  fx*B={fxB:.3f}px*m  B={fxB / ci.p[0] * 1000:.2f}mm'
                )
            self.fxB = fxB
        if ci.p[0] > 0:
            self.horizon = ci.p[6]

    def detect(self, y, uv):
        """-> (boxes xyxy in image pixels, COCO class ids, scores) for one NV12 left frame (y: HxW, uv: H/2 x W/2 x 2).
        While waiting at a line, one tile per frame is looked at in 2x too; its traffic lights join those of the last tiles."""
        boxes, ids, scores = self._infer(y, uv)
        if (
            not self.look_closer or self.direct_ok
        ):  # (a second YOLO pass costs about 40 ms: not when the map-guided read has the lamps)
            self.tiles.clear()
            return boxes, ids, scores
        h, w = y.shape
        x0, y0, tw, th = rect = tile_rect(self.tile_n, w, h)
        self.tile_n += 1
        big_y = zoom2x(y[y0 : y0 + th, x0 : x0 + tw])
        big_uv = zoom2x(uv[y0 // 2 : (y0 + th) // 2, x0 // 2 : (x0 + tw) // 2])
        tb, ti, ts = self._infer(big_y, big_uv)
        lights = ti == TRAFFIC_LIGHT
        self.tiles.append((tile_boxes_back(tb[lights], rect), ti[lights], ts[lights]))
        # the second look only ADDS lights: one the first look found keeps its own box (its lamp colour is read from it)
        first = boxes[ids == TRAFFIC_LIGHT]
        extra = [t for t in self.tiles if len(t[0])]
        B = np.concatenate([boxes] + [t[0][~overlaps(t[0], first, 0.3)] for t in extra]).astype(np.float32)
        I = np.concatenate([ids] + [t[1][~overlaps(t[0], first, 0.3)] for t in extra])
        S = np.concatenate([scores] + [t[2][~overlaps(t[0], first, 0.3)] for t in extra])
        keep = nms(B, S, I, self.nms)
        return B[keep], I[keep], S[keep]

    def _infer(self, y, uv):
        """The model on one NV12 frame."""
        if PYDEV not in sys.path:
            sys.path.insert(0, PYDEV)
        import utils.postprocess_utils as post

        h, w = y.shape
        out = self.m.run({self.mn: {self.inp: letterbox_nv12(y, uv, (self.in_h, self.in_w))}})[self.mn]
        B, S, I = [], [], []
        for cn, bn, stride in self.heads:
            # own dequant: utils.dequantize_tensor skips SCALE (=2) outputs, leaving an int32 box head raw
            lowest = min(self.score, self.light_score)
            b, ids, s = decode_yolov8_level(out[cn], out[bn], self.scales[bn], stride, lowest)
            B.append(b)
            S.append(s)
            I.append(ids)
        B, S, I = np.concatenate(B), np.concatenate(S), np.concatenate(I)
        mask = wanted(I, S, self.score, self.light_score)
        B, S, I = B[mask], S[mask], I[mask]
        keep = nms(B, S, I, self.nms)
        return post.scale_coords_back(B[keep], w, h, self.in_w, self.in_h, 1), I[keep], S[keep]

    def on_image(self, msg):
        if self.fxB is None:
            return
        t0 = time.perf_counter()
        left, right, uv = self._split(msg)
        if self.lane is not None:  # before detection: steering should not wait for the model
            self._publish_lane(left, uv, msg.header)
        t1 = time.perf_counter()
        boxes, ids, scores = self.detect(left, uv)
        t2 = time.perf_counter()
        out = self._targets(msg.header, left, right, uv, boxes, ids, scores)
        self.pub.publish(out)
        t3 = time.perf_counter()
        age = (self.get_clock().now().nanoseconds - (msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec)) / 1e6
        self._report(
            {
                'unpack_ms': 1e3 * (t1 - t0),
                'yolo_ms': 1e3 * (t2 - t1),
                'stereo_ms': 1e3 * (t3 - t2),
                'total_ms': 1e3 * (t3 - t0),
                'age_ms': age,
                'n': len(boxes),
            },
            out,
        )

    @staticmethod
    def _split(msg):
        """The stacked NV12 frame -> left grey, right grey, left colour plane."""
        width, both = msg.width, msg.height
        height = both // 2
        data = np.frombuffer(msg.data, np.uint8)
        grey = data[: width * both].reshape(both, width)
        uv = data[width * both :].reshape(both // 2, width // 2, 2)[: height // 2]  # left half of the UV plane rows
        return grey[:height], grey[height:], uv

    def load_lane_model(self, path):
        """The lane-line network on the BPU. 'none', or a model that cannot be loaded: the lane comes from the paint finder alone."""
        self.lane_dnn = None
        if path in ('', 'none'):
            return
        try:
            import hbm_runtime

            dnn = hbm_runtime.HB_HBMRuntime(path)
            name = dnn.model_names[0]
            inp = dnn.input_names[name][0]
            self.lane_dnn, self.lane_dnn_name, self.lane_dnn_input = dnn, name, inp
            self.lane_dnn_size = tuple(int(v) for v in dnn.input_shapes[name][inp][-2:])
            self.get_logger().info(f'lane lines from {name}')
        except Exception as e:  # whatever the runtime raises: the car drives on the paint finder
            self.get_logger().error(f'no lane model, lane from paint only: {e}')

    def lane_mask(self, y, uv):
        """The lane-line mask (image-sized, 255 = line) of a segmentation network for one NV12 left frame, or None without a network."""
        if self.lane_dnn is None:
            return None
        frame = nv12_resized(y, uv, *self.lane_dnn_size)
        out = self.lane_dnn.run({self.lane_dnn_name: {self.lane_dnn_input: frame.reshape(-1)}})[self.lane_dnn_name]
        scores = np.asarray(out['lines'])[0]
        return lines_mask(scores if scores.shape[0] == 2 else scores.transpose(2, 0, 1), y.shape)

    def _publish_lane(self, left, uv, header):
        """The lane to steer by, paint across it (stop line) and, at a junction, the straight lane ahead."""
        t0 = time.perf_counter()
        stamp = header.stamp.sec + header.stamp.nanosec * 1e-9
        if self.held:  # crossing a junction: search from the line the planner is holding
            self.lane.set_prior(self.held)
        mask = self.lane_mask(left, uv)
        if mask is not None:
            self._publish_mask(mask, header)
        fit = self.lane.update(left, mask)
        if self.blackout and self.blackout[0] <= stamp <= self.blackout[1]:
            fit = None  # test hook: the camera sees no lane for this stretch of simulation time
        stop = self.stop_line.find(left, fit)  # paint across our lane: where a junction starts
        if stop is not None:
            self.stop_seen_t = stamp
        self.frame_n += 1
        # one straight lane ahead, held while crossing a junction. Only where it can matter (at rest, a stop line seen
        # before) and only every 4th frame: run at the start of a drive it made results late and the car never left
        at_rest = self.ego_speed is not None and abs(self.ego_speed) < AT_REST_MPS
        near_line = at_rest and 0.0 <= stamp - self.stop_seen_t < STOP_RECENT_S
        self.look_closer = self.closer_look and near_line
        arm = self.arm_line.find(left) if near_line and self.frame_n % ARM_EVERY == 0 else None
        if (
            near_line
            and self.frame_n % ARM_EVERY == 0
            and arm is None
            and fit is not None
            and abs(fit[2]) < STRAIGHT_C2
        ):
            arm = (fit[0], fit[1], fit[3])  # no paint inside the junction: go on in the lane the car stands in
        self.pub_lane.publish(
            String(
                data=json.dumps(
                    {
                        'stamp': stamp,
                        'fit': fit,
                        'source': self.lane.source,
                        'stop': stop,
                        'arm': arm,
                        'ms': round(1e3 * (time.perf_counter() - t0), 2),
                    }
                )
            )
        )

    def _publish_mask(self, mask, header):
        small = mask[::2, ::2]
        msg = Image(header=header, height=small.shape[0], width=small.shape[1], encoding='mono8', step=small.shape[1])
        msg.data = small.tobytes()
        self.pub_lane_mask.publish(msg)

    def _targets(self, header, left, right, uv, boxes, ids, scores):
        """One ai_msgs target per box, with its stereo distance (and the lamp colour of a traffic light)."""
        out = PerceptionTargets()
        out.header = header
        bgr = None  # colour is needed only to read traffic lights
        search = search_px(self.fxB, self.min_distance)
        for box, class_id, score in zip(boxes, ids, scores):
            disparity, spread, patches = box_disparity(left, right, box, max_disp=search, pool=self.pool)
            z = self.fxB / disparity if disparity and disparity > 0.5 else float('nan')
            name = COCO[int(class_id)]
            target = Target()
            target.type = name
            roi = Roi()
            roi.type = f'{name} {z:.2f}m' if np.isfinite(z) else f'{name} ?m'
            roi.rect.x_offset, roi.rect.y_offset = int(box[0]), int(box[1])
            roi.rect.width, roi.rect.height = int(box[2] - box[0]), int(box[3] - box[1])
            roi.confidence = float(score)
            target.rois.append(roi)
            if name == 'traffic light':
                if bgr is None:
                    bgr = cv2.cvtColorTwoPlane(left, uv, cv2.COLOR_YUV2BGR_NV12)
                target.attributes.append(_attribute('lamp', head_colour(bgr, box)))
            for key, value in (
                ('distance_m', z),
                ('disparity_px', disparity or 0.0),
                ('disparity_iqr_px', spread or 0.0),
                ('patches', patches),
            ):
                target.attributes.append(_attribute(key, value))
            out.targets.append(target)
        self._read_expected_heads(out, left, uv)
        out.targets.extend(self._lone_lamps(left, uv, boxes[ids == TRAFFIC_LIGHT]))
        return out

    def _read_expected_heads(self, out, left, uv):
        """Where the planner's map says one of our heads is, read the picture there directly (junction_vision.read_region) and let that reading stand
        for whatever the detector made of it: its box and colour replace the detector's lights near it. Nothing lit there: the detector's stay."""
        if not self.head_rois or not self.horizon:
            self.direct_ok = False
            return
        top = int(self.horizon) // 2 * 2
        bgr = cv2.cvtColorTwoPlane(left[:top], uv[: top // 2], cv2.COLOR_YUV2BGR_NV12)
        self.direct_ok = True
        for i, (u, v, w, h) in enumerate(self.head_rois):
            colour = read_region(bgr, u, v, w, h)
            self._record_head(bgr, i, u, v, w, h, colour, out.header.stamp)
            if not colour:
                self.direct_ok = False
                continue
            reach = 2.0 * max(w, h)
            out.targets = [
                t
                for t in out.targets
                if not (
                    t.type == 'traffic light'
                    and abs(t.rois[0].rect.x_offset + t.rois[0].rect.width / 2 - u) < reach
                    and abs(t.rois[0].rect.y_offset + t.rois[0].rect.height / 2 - v) < reach
                )
            ]
            target = Target()
            target.type = 'traffic light'
            roi = Roi()
            roi.type = 'traffic light ?m'
            roi.rect.x_offset, roi.rect.y_offset, roi.rect.width, roi.rect.height = (
                int(u - w / 2),
                int(v - h / 2),
                int(w),
                int(h),
            )
            roi.confidence = 1.0
            target.rois.append(roi)
            for key, value in (
                ('lamp', colour),
                ('distance_m', float('nan')),
                ('disparity_px', 0.0),
                ('disparity_iqr_px', 0.0),
                ('patches', 0),
            ):
                target.attributes.append(_attribute(key, value))
            out.targets.append(target)

    def _record_head(self, bgr, i, u, v, w, h, colour, stamp):
        """HEAD_DUMP=<dir>: the picture region read for each of our signal heads, every frame, named with the time and what was read. Meant for
        a laptop drive: a head that is not read at its green (7-9 Dec: a lit left arrow read as nothing for its whole 6 s) leaves its own evidence."""
        folder = os.environ.get('HEAD_DUMP')
        if not folder:
            return
        x0, y0, x1, y1 = lamp_crop_box(bgr, u, v, w, h)
        os.makedirs(folder, exist_ok=True)
        t = stamp.sec + stamp.nanosec * 1e-9
        cv2.imwrite(os.path.join(folder, f'{t:09.2f}_{i}_{NAMES[colour]}.png'), bgr[y0:y1, x0:x1])

    def _lone_lamps(self, left, uv, lights):
        """Targets for lit lamps found by their own look (junction_vision.find_lamps) where the detector found no traffic light: a lamp
        says nothing about its head, so the box is the lamp's, one pixel taller than wide (neither an upright nor an overhead head)."""
        if not self.blob_lamps or not self.horizon:
            return []
        top = int(self.horizon) // 2 * 2
        found = find_lamps(cv2.cvtColorTwoPlane(left[:top], uv[: top // 2], cv2.COLOR_YUV2BGR_NV12), self.horizon)
        out = []
        for x, y, w, h, colour, score in found:
            cx, cy = x + w / 2, y + h / 2
            if any(b[0] - 2 <= cx <= b[2] + 2 and b[1] - 2 <= cy <= b[3] + 2 for b in lights):
                continue
            target = Target()
            target.type = 'traffic light'
            roi = Roi()
            roi.type = 'traffic light ?m'
            roi.rect.x_offset, roi.rect.y_offset, roi.rect.width, roi.rect.height = int(x), int(y), int(w), int(w) + 1
            roi.confidence = float(score)
            target.rois.append(roi)
            for key, value in (
                ('lamp', colour),
                ('distance_m', float('nan')),
                ('disparity_px', 0.0),
                ('disparity_iqr_px', 0.0),
                ('patches', 0),
            ):
                target.attributes.append(_attribute(key, value))
            out.append(target)
        return out

    def _report(self, timing, out):
        """Timings of this frame on /stereo_yolo/perf, and a summary line per SUMMARY_FRAMES."""
        self.pub_perf.publish(String(data=json.dumps({k: round(v, 2) for k, v in timing.items()})))
        self.acc.append(timing)
        if len(self.acc) < SUMMARY_FRAMES:
            return
        dt = time.perf_counter() - self.t_acc
        mean = {k: np.mean([a[k] for a in self.acc]) for k in timing}
        self.get_logger().info(
            f'{SUMMARY_FRAMES / dt:.1f} fps | yolo {mean["yolo_ms"]:.1f} ms, stereo {mean["stereo_ms"]:.1f} ms, '
            f'total {mean["total_ms"]:.1f} ms, frame age {mean["age_ms"]:.0f} ms, objects {mean["n"]:.1f} | '
            + ', '.join(f'{r.type}' for t in out.targets for r in t.rois)
        )
        self.acc, self.t_acc = [], time.perf_counter()


def _attribute(key, value):
    attribute = Attribute()
    attribute.type, attribute.value = key, float(value)
    return attribute


def main():
    run_node(StereoYolo)


if __name__ == '__main__':
    main()
