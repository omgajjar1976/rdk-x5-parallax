#!/usr/bin/env python3
"""The town features in the board's planner node, without the simulator: a car "driving" at 5 m/s is sent the signal timetable, then a
blocked road, then a new destination; prints the route and note the planner reports after each. Run on the board with the planner node
already up (map_file, route_from END_J01_W_J01_0,12.0, route_to J21_END_J21_E,20.0, stop_line true, use_odom false, use_lidar false):
    board_planner_smoke.py <timetable.json>"""

import json
import sys
import time

import rclpy
from ai_msgs.msg import PerceptionTargets
from sensor_msgs.msg import CameraInfo
from std_msgs.msg import Float32, String


def main(plan_path):
    rclpy.init()
    node = rclpy.create_node('board_planner_smoke')
    state = {}
    node.create_subscription(String, '/hil/planner/state', lambda m: state.__setitem__('s', json.loads(m.data)), 10)
    pub = {
        name: node.create_publisher(kind, topic, 10)
        for name, kind, topic in (
            ('info', CameraInfo, '/image_combine_raw/right/camera_info'),
            ('speed', Float32, '/hil/ego/speed'),
            ('boxes', PerceptionTargets, '/stereo_yolo/detections'),
            ('plan', String, '/v2x/signal_plan'),
            ('traffic', String, '/v2x/traffic'),
            ('dest', String, '/v2x/destination'),
        )
    }
    info = CameraInfo(height=352, width=640)
    info.p = [284.109, 0.0, 320.0, -17.0, 0.0, 284.109, 176.0, 0.0, 0.0, 0.0, 1.0, 0.0]
    plan = open(plan_path).read()

    def drive(seconds, extra=()):
        end, due = time.time() + seconds, 0.0
        while time.time() < end:
            if time.time() >= due:
                due = time.time() + 0.1
                pub['info'].publish(info)
                pub['speed'].publish(Float32(data=5.0))
                boxes = PerceptionTargets()
                boxes.header.stamp = node.get_clock().now().to_msg()
                pub['boxes'].publish(boxes)
                for name, text in extra:
                    pub[name].publish(String(data=text))
            rclpy.spin_once(node, timeout_sec=0.01)
        s = state.get('s') or {}
        return s.get('map') or {}, s

    while pub['speed'].get_subscription_count() == 0:
        rclpy.spin_once(node, timeout_sec=0.1)
    where, s = drive(0.4, [('plan', plan)])
    print('timetable :', s.get('signal'), '| route', where.get('route'))
    where, _ = drive(0.3, [('traffic', json.dumps({'J11_J21': 0.3}))])
    print('blocked   :', where.get('note'), '| route', where.get('route'))
    where, _ = drive(0.3, [('dest', 'J11_J10,30.0')])
    print('new goal  :', where.get('note'), '| route', where.get('route'))


if __name__ == '__main__':
    main(*sys.argv[1:])
