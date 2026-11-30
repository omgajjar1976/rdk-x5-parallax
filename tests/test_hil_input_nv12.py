"""hil_input accepts the pair already converted to NV12 by the sender: the board-side output must be exactly what the
bgr8 path produces, with the same camera_info and the same stale check. Needs ROS 2; skips otherwise."""
import array
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
try:
    import rclpy
    from sensor_msgs.msg import CameraInfo, Image
except ImportError:
    print('skipped: ROS 2 not available')
    raise SystemExit(0)
from builtin_interfaces.msg import Time
from rclpy.parameter import Parameter

import hil_input_node
from stereo_geom import bgr_pair_to_nv12

rclpy.init(args=['--ros-args', '-p', 'use_sim_time:=true'])
n = hil_input_node.HilInput()
clock = [100.05]
n.get_clock().now = lambda: rclpy.time.Time(nanoseconds=int(clock[0] * 1e9), clock_type=rclpy.clock.ClockType.ROS_TIME)
images, infos = [], []
n.pub.publish = images.append
for side in ('left', 'right'):
    n.pub_info[side].publish = lambda m, side=side: infos.append((side, m.header.stamp.sec, m.header.stamp.nanosec, list(m.p)))
rng = np.random.default_rng(0)
L, R = (rng.integers(0, 256, (352, 640, 3), np.uint8) for _ in range(2))
stamp = Time(sec=100, nanosec=1000)


def image(data, encoding, h, step):
    m = Image(height=h, width=640, step=step, encoding=encoding)
    m.header.stamp = stamp
    m.data = array.array('B', data.tobytes())
    return m


def info(tx):
    m = CameraInfo(width=640, height=352)
    m.p = [284.1, 0.0, 320.0, tx, 0.0, 284.1, 176.0, 0.0, 0.0, 0.0, 1.0, 0.0]
    return m


nv12 = image(bgr_pair_to_nv12(L, R), 'nv12', 704, 640)
n.on_nv12(nv12)
assert not images, 'without both camera_infos nothing is passed on'
n.info['left'], n.info['right'] = info(0.0), info(-22.728)
n.on_image('left', image(L, 'bgr8', 352, 1920))
n.on_image('right', image(R, 'bgr8', 352, 1920))
via_bgr, via_bgr_info = images.pop(), infos[:]
infos.clear()
n.on_nv12(nv12)
got = images.pop()
assert (got.encoding, got.height, got.width, got.step) == (via_bgr.encoding, via_bgr.height, via_bgr.width, via_bgr.step)
assert bytes(got.data) == bytes(via_bgr.data) and got.header.stamp == via_bgr.header.stamp
assert infos == via_bgr_info and abs(infos[1][3][3] + 22728.0) < 1e-6, infos
for wrong in (image(bgr_pair_to_nv12(L, R)[:-640], 'nv12', 704, 640), image(L, 'bgr8', 352, 1920)):
    n.on_nv12(wrong)
    assert not images, 'a wrong format or a short image is refused, not passed to perception'
clock[0] = 100.5
n.on_nv12(nv12)
assert not images and n.n['stale'] == 1, 'an old image is dropped, as for bgr8'
print('hil_input nv12 checks passed')
