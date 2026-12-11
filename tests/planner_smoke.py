#!/usr/bin/env python3
"""Run the real planner node and feed it messages, junction handling on and off: it must answer with state, not die.
Needs the ROS environment (source sim/standin/env.sh); not part of the pure tests."""

import array
import json
import os
import struct
import subprocess
import sys
import time

import rclpy
from ai_msgs.msg import Attribute, PerceptionTargets, Roi, Target
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, PointCloud2
from std_msgs.msg import Float32, String

SRC = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src')
rclpy.init()
node = rclpy.create_node('planner_smoke')
got = []
node.create_subscription(String, '/hil/planner/state', lambda m: got.append(json.loads(m.data)), 50)
clock = node.create_publisher(Clock, '/clock', 10)
info = node.create_publisher(CameraInfo, '/image_combine_raw/right/camera_info', 10)
speed = node.create_publisher(Float32, '/hil/ego/speed', 10)
lane = node.create_publisher(String, '/stereo_yolo/lane', 10)
dets = node.create_publisher(PerceptionTargets, '/stereo_yolo/detections', 10)
odom = node.create_publisher(Odometry, '/hil/odom', 10)
from rclpy.qos import qos_profile_sensor_data  # noqa: E402

lidar = node.create_publisher(PointCloud2, '/hil/lidar/points', qos_profile_sensor_data)
ok = True
for junction in ('true', 'false'):
    got.clear()
    p = subprocess.Popen(
        [
            sys.executable,
            os.path.join(SRC, 'planner_node.py'),
            '--ros-args',
            '-p',
            'use_sim_time:=true',
            '-p',
            'steer:=true',
            '-p',
            f'stop_line:={junction}',
        ],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.PIPE,
        text=True,
    )
    t0 = time.time()
    while time.time() - t0 < 4 and p.poll() is None:
        t = time.time() - t0 + 1.0
        sec, ns = int(t), int((t % 1) * 1e9)
        c = Clock()
        c.clock.sec, c.clock.nanosec = sec, ns
        clock.publish(c)
        ci = CameraInfo()
        ci.width, ci.height = 640, 352
        ci.p = [284.1, 0.0, 320.0, 0.0, 0.0, 284.1, 176.0, 0.0, 0.0, 0.0, 1.0, 0.0]
        info.publish(ci)
        speed.publish(Float32(data=2.0 if t < 2.5 else 0.0))
        od = Odometry()
        od.pose.pose.position.x, od.pose.pose.orientation.w = min(t, 2.5) * 2.0, 1.0
        odom.publish(od)
        pc = PointCloud2()
        pc.header.stamp.sec, pc.header.stamp.nanosec, pc.height, pc.width, pc.point_step = sec, ns, 1, 5, 12
        pc.data = array.array('B', struct.pack('15f', *(v for i in range(5) for v in (12.0 + 0.05 * i, 0.0, 0.5))))
        lidar.publish(pc)
        lane.publish(
            String(
                data=json.dumps(
                    {
                        'stamp': t,
                        'fit': [0.0, 0.0, 0.0, 2.69],
                        'stop': 8.0 if t < 2.5 else None,
                        'arm': [0.0, 0.0, 2.69],
                    }
                )
            )
        )
        msg = PerceptionTargets()
        msg.header.stamp.sec, msg.header.stamp.nanosec = sec, ns
        for x, y, w, h in ((470, 158, 9, 17), (393, 103, 17, 7)):
            tg = Target()
            tg.type = 'traffic light'
            r = Roi()
            r.rect.x_offset, r.rect.y_offset, r.rect.width, r.rect.height = x, y, w, h
            tg.rois.append(r)
            for k, v in (('distance_m', 11.5), ('lamp', 1.0 if t < 4 else 3.0)):
                a = Attribute()
                a.type, a.value = k, v
                tg.attributes.append(a)
            msg.targets.append(tg)
        dets.publish(msg)
        rclpy.spin_once(node, timeout_sec=0.02)
        time.sleep(0.03)
    alive = p.poll() is None
    p.terminate()
    err = p.communicate(timeout=10)[1]
    good = alive and len(got) > 10 and 'Traceback' not in err.split('KeyboardInterrupt')[0]
    ok &= good
    print(
        f'stop_line={junction}: {"ok" if good else "FAILED"} | {len(got)} state messages | last junction={got[-1].get("junction") if got else None} lidar={got[-1].get("lidar") if got else None}'
    )
    if not good:
        print(err[-1500:])
node.destroy_node()
rclpy.shutdown()
sys.exit(0 if ok else 1)
