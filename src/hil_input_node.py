#!/usr/bin/env python3
"""Simulator stereo -> the real camera's topics, on the RDK X5.

In:  /hil/stereo/{left,right}/image_raw  (sensor_msgs/Image bgr8, best effort, same stamp for a pair)
     /hil/stereo/{left,right}/camera_info (Tx in px*m)
     or /hil/stereo/nv12/image_raw      (the pair ALREADY converted by the sender with the same function: half the bytes
                                        on the link and nothing to convert here; passed on unchanged)
Out: /image_combine_raw                          (nv12, left on top of right, same stamp as the pair)
     /image_combine_raw/{left,right}/camera_info (Tx in px*mm, like mipi_cam)

Run with use_sim_time:=true: stamps are simulator time. A pair is dropped (and counted) if its other eye
never arrives or if it is older than max_age_s in simulator time.
"""

import array
import time

import numpy as np
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

from node_main import run_node
from stereo_geom import bgr_pair_to_nv12, p3_metres_to_mm

SIDES = ('left', 'right')


class HilInput(Node):
    def __init__(self):
        super().__init__('hil_input')
        self.max_age = self.declare_parameter('max_age_s', 0.2).value
        self.pending = {}  # stamp ns -> {side: Image}
        self.info = {}
        self.n = {'left': 0, 'right': 0, 'out': 0, 'unpaired': 0, 'stale': 0}
        self.ms = []
        latest = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.RELIABLE)
        self.pub = self.create_publisher(Image, '/image_combine_raw', latest)
        self.pub_info = {s: self.create_publisher(CameraInfo, f'/image_combine_raw/{s}/camera_info', 10) for s in SIDES}
        for s in SIDES:
            self.create_subscription(
                Image, f'/hil/stereo/{s}/image_raw', lambda m, s=s: self.on_image(s, m), qos_profile_sensor_data
            )
            self.create_subscription(
                CameraInfo,
                f'/hil/stereo/{s}/camera_info',
                lambda m, s=s: self.info.__setitem__(s, m),
                qos_profile_sensor_data,
            )
        self.create_subscription(Image, '/hil/stereo/nv12/image_raw', self.on_nv12, qos_profile_sensor_data)
        self.t_log = time.monotonic()
        self.create_timer(0.2, self.log)  # sim-time timer: ticks only while /clock runs

    def on_image(self, side, msg):
        self.n[side] += 1
        key = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        pair = self.pending.setdefault(key, {})
        pair[side] = msg
        if len(pair) < 2:
            while len(self.pending) > 4:  # the other eye of the oldest ones is not coming
                del self.pending[min(self.pending)]
                self.n['unpaired'] += 1
            return
        del self.pending[key]
        if not self.usable(key):
            return
        t0 = time.perf_counter()
        l, r = pair['left'], pair['right']
        assert l.encoding == r.encoding == 'bgr8' and (l.width, l.height) == (r.width, r.height), (
            l.encoding,
            r.encoding,
        )
        a, b = (np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3) for m in (l, r))
        out = Image(height=2 * l.height, width=l.width, step=l.width, encoding='nv12')
        out.header = l.header
        out.data = array.array('B', bgr_pair_to_nv12(a, b).tobytes())  # array.array skips rclpy's per-byte check
        self.ms.append(1e3 * (time.perf_counter() - t0))
        self.send(out)

    def on_nv12(self, msg):
        if (
            msg.encoding != 'nv12'
            or msg.step != msg.width
            or msg.height % 4
            or len(msg.data) != msg.width * msg.height * 3 // 2
        ):
            self.get_logger().error(
                f'refused: not a stacked NV12 pair ({msg.encoding} {msg.width}x{msg.height}, {len(msg.data)} bytes)',
                throttle_duration_sec=5.0,
            )
            return
        self.n['left'] += 1
        self.n['right'] += 1
        if self.usable(msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec):
            self.send(msg)

    def usable(self, key):
        """Both camera_infos known and the image (stamp in ns) not older than max_age_s."""
        if len(self.info) < 2:
            return False
        now = self.get_clock().now().nanoseconds
        if now and (now - key) * 1e-9 > self.max_age:
            self.n['stale'] += 1
            return False
        return True

    def send(self, out):
        self.pub.publish(out)
        for s in SIDES:
            ci = self.info[s]
            ci.header.stamp = out.header.stamp
            copy = CameraInfo(
                header=ci.header,
                width=ci.width,
                height=ci.height,
                distortion_model=ci.distortion_model,
                d=ci.d,
                k=ci.k,
                r=ci.r,
                p=p3_metres_to_mm(ci.p),
            )
            self.pub_info[s].publish(copy)
        self.n['out'] += 1

    def log(self):
        dt = time.monotonic() - self.t_log
        if dt < 5.0:
            return
        ms = f'{np.mean(self.ms):.1f}' if self.ms else '-'
        self.get_logger().info(
            f'per wall second: in L {self.n["left"] / dt:.1f} R {self.n["right"] / dt:.1f}, out {self.n["out"] / dt:.1f} '
            f'| dropped unpaired {self.n["unpaired"]} stale {self.n["stale"]} | convert {ms} ms'
        )
        self.n, self.ms, self.t_log = {k: 0 for k in self.n}, [], time.monotonic()


def main():
    run_node(HilInput)


if __name__ == '__main__':
    main()
