"""The command carries the stamp of the IMAGE it came from, unchanged through planner and safety (for T4 latency).
Needs ROS 2 + ai_msgs sourced; skips otherwise.   python3 tests/test_stamp_chain.py"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
try:
    import rclpy
    from ai_msgs.msg import PerceptionTargets
except ImportError:
    print('skipped: ROS 2 / ai_msgs not available')
    raise SystemExit(0)
from builtin_interfaces.msg import Time
from rclpy.parameter import Parameter
from sensor_msgs.msg import CameraInfo
from std_msgs.msg import Float32

import planner_node
import safety_node

rclpy.init(args=['--ros-args', '-p', 'use_sim_time:=true'])
p, s = planner_node.PlannerNode(), safety_node.SafetyNode()
clock = [100.0]


def fake_now():
    return rclpy.time.Time(nanoseconds=int(clock[0] * 1e9), clock_type=rclpy.clock.ClockType.ROS_TIME)


for n in (p, s):
    n.get_clock().now = fake_now
sent, out = [], []
p.pub.publish, s.pub.publish = sent.append, out.append
ci = CameraInfo(width=640, height=352)
ci.p = [284.1, 0.0, 320.0, -22728.0, 0.0, 284.1, 176.0, 0.0, 0.0, 0.0, 1.0, 0.0]
p.on_info(ci)
p.tick(); s.tick()
assert not sent, 'no speedometer yet: the planner stays silent'
p.on_speed(Float32(data=0.0))
p.tick()
assert sent[-1].header.stamp.sec == 100, 'before any image: the send time'

det = PerceptionTargets()
det.header.stamp = Time(sec=99, nanosec=876543210)      # an exact stamp: a float round trip would change the nanoseconds
n_sent = len(sent)
p.on_detections(det)
assert len(sent) == n_sent + 1, 'a new result is decided and sent AT ONCE, not at the next 15 Hz tick'
assert (sent[-1].header.stamp.sec, sent[-1].header.stamp.nanosec) == (99, 876543210)
n_out = len(out)
s.on_cmd(sent[-1])
assert len(out) == n_out + 1 and out[-1].drive.speed == sent[-1].drive.speed, 'a new command is forwarded AT ONCE'
for dt in (0.05, 0.1):
    clock[0] = 100.0 + dt
    p.on_speed(Float32(data=0.0))
    p.tick()
    assert (sent[-1].header.stamp.sec, sent[-1].header.stamp.nanosec) == (99, 876543210), sent[-1].header.stamp
    s.on_cmd(sent[-1])
    s.tick()
    assert (out[-1].header.stamp.sec, out[-1].header.stamp.nanosec) == (99, 876543210), out[-1].header.stamp
assert out[-1].drive.speed > 0
s.on_estop(type('B', (), {'data': True})())
assert out[-1].drive.speed == 0.0, 'the e-stop acts at once'
s.on_cmd(sent[-1])
assert out[-1].drive.speed == 0.0, 'a command forwarded at once still passes the e-stop gate'
s.tick()
assert out[-1].drive.speed == 0.0
print('stamp chain checks passed')
