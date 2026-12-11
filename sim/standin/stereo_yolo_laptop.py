#!/usr/bin/env python3
"""Stand-in for the board's perception on the laptop: src/stereo_yolo_node.py with ONLY the model replaced.

Same ROS node, topics, parameters, stereo distance code and messages. YOLO11m runs in float on the laptop GPU instead of
the board's quantised BPU model, so detections are close but not identical (see parity.py). With emulate_board (default)
results come out as late and as seldom as the board delivered them in recorded drives (board_profile.json, sim time).
Run:  python3 stereo_yolo_laptop.py --ros-args -p use_sim_time:=true
"""

import json
import os
import random
import sys

import cv2
import numpy as np
import rclpy

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', '..', 'src'))
# PYDEV_DEMO: D-Robotics' pydev_demo folder (letterbox, class names), set by env.sh
from stereo_geom import lines_mask, nv12_resized, wanted  # noqa: E402
from stereo_yolo_node import StereoYolo  # noqa: E402


class _Hold:
    """Takes the node's published message so it can be released at the board's pace."""

    def __init__(self):
        self.msg = None

    def publish(self, msg):
        self.msg = msg


FRAME_S = 0.066  # camera period in sim time


class LaptopYolo(StereoYolo):
    def __init__(self):
        super().__init__()
        self.emulate = self.declare_parameter('emulate_board', True).value
        self.rng = random.Random(self.declare_parameter('seed', 1).value)
        self.profile = json.load(open(os.path.join(HERE, 'board_profile.json')))
        self.real_pub, self.pub = self.pub, _Hold()
        self.busy_until, self.pending = 0.0, []
        if self.emulate:
            self.create_timer(0.01, self.release)
        self.get_logger().info(
            'LAPTOP stand-in for the board' + (', board timing emulated' if self.emulate else ', no timing emulation')
        )

    def load_model(self):
        from ultralytics import YOLO

        self.load_lane_net()

        name = os.environ.get('LAPTOP_YOLO', 'yolo11m')  # accuracy trials only: the emulated timing stays YOLO11m's
        local = os.path.join(HERE, 'models', f'{name}.pt')
        self.model = YOLO(local if os.path.exists(local) else f'{name}.pt')  # else Ultralytics downloads it
        self.mn = f'{name} (laptop, float)'

    def _infer(self, y, uv):
        """The float model on one NV12 frame, with the board node's own rules: traffic lights keep their lower score threshold (the
        arrow head is 24 x 8 px and scores 0.2-0.4) and the base class's 2x second look runs on top of this, as on the board."""
        h, w = y.shape
        bgr = cv2.cvtColor(np.vstack([y, uv.reshape(h // 2, w)]), cv2.COLOR_YUV2BGR_NV12)  # what the board's model sees
        r = self.model.predict(bgr, imgsz=640, conf=min(self.score, self.light_score), iou=self.nms, verbose=False)[
            0
        ].boxes
        boxes, ids, scores = (
            r.xyxy.cpu().numpy().astype(np.float32),
            r.cls.cpu().numpy().astype(np.int64),
            r.conf.cpu().numpy(),
        )
        mask = wanted(ids, scores, self.score, self.light_score)
        return boxes[mask], ids[mask], scores[mask]

    def load_lane_net(self):
        """The lane-line network, when its traced file is there (LANE_NET=off: paint finder only)."""
        path = os.environ.get('LANE_NET', os.path.join(HERE, 'models', 'lanelines_320x176.ts'))
        self.lane_net = None
        if path != 'off' and os.path.exists(path):
            import torch

            self.lane_net = torch.jit.load(path, map_location='cuda' if torch.cuda.is_available() else 'cpu').eval()
            self.get_logger().info(f'lane lines from {os.path.basename(path)}')

    def lane_mask(self, y, uv):
        if self.lane_net is None:
            return None
        import torch

        h, w = y.shape
        frame = nv12_resized(
            y, uv, h // 2, w // 2
        )  # shrunk as on the board (the model runs at half size), then as its input reads it
        rgb = cv2.cvtColor(frame, cv2.COLOR_YUV2RGB_NV12)
        with torch.no_grad():
            x = torch.from_numpy(rgb).to(next(self.lane_net.parameters()).device).permute(2, 0, 1)[None].float() / 255
            out = self.lane_net(x)  # ours gives the line scores alone; TwinLiteNet (drivable, lines)
            lines = (out[1] if isinstance(out, (tuple, list)) else out)[0].cpu().numpy()
        return lines_mask(lines, (h, w))

    def detect(self, y, uv):
        self._dump(y, uv)
        return super().detect(y, uv)

    def _dump(self, y, uv):
        """DUMP_FRAMES=<dir>,<from s>,<to s>,<every n>: the frames the model sees between those simulation times, for looking at what the car saw."""
        spec = os.environ.get('DUMP_FRAMES')
        if not spec:
            return
        folder, start, end, every = spec.split(',')
        now = self.sim_now()
        self.dumped = getattr(self, 'dumped', 0) + 1
        if float(start) <= now <= float(end) and self.dumped % int(every) == 0:
            h, w = y.shape
            os.makedirs(folder, exist_ok=True)
            cv2.imwrite(
                os.path.join(folder, f'{now:08.2f}.png'),
                cv2.cvtColor(np.vstack([y, uv.reshape(h // 2, w)]), cv2.COLOR_YUV2BGR_NV12),
            )

    def sim_now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def delay(self, kind, n):
        m = self.profile[kind]
        return max(m['base'] + m['per_object'] * n + self.rng.choice(m['residuals']), 0.0)

    def on_image(self, msg):
        now = self.sim_now()
        if self.emulate and now < self.busy_until:
            return  # the board would still be busy with the previous frame
        self.pub.msg = None
        super().on_image(msg)
        out = self.pub.msg
        if out is None:
            return
        if not self.emulate:
            self.real_pub.publish(out)
            return
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        # the board's measured interval between results already includes waiting for the next camera frame
        self.busy_until = now + max(self.delay('interval', len(out.targets)) - FRAME_S, 0.0)
        self.pending.append((stamp + self.delay('age', len(out.targets)), out))

    def release(self):
        now = self.sim_now()
        while self.pending and self.pending[0][0] <= now:
            self.real_pub.publish(self.pending.pop(0)[1])


def main():
    rclpy.init()
    node = LaptopYolo()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
