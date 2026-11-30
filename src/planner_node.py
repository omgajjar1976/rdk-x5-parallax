#!/usr/bin/env python3
"""Planner on the RDK X5: detections -> speed command (logic in planner_logic.py).

In:  /stereo_yolo/detections, /image_combine_raw/right/camera_info (fx, fy, cx),
     /hil/ego/speed (std_msgs/Float32 m/s, the car's speedometer)
Out: /hil/planner/cmd    ackermann_msgs/AckermannDriveStamped, at once for each result and at 15 Hz, to the safety node (steering 0: straight road only);
                         header.stamp = stamp of the image the command is based on (send time before the first image)
     /hil/planner/state  std_msgs/String JSON {t, reason, speed, gap, res: [arrival time, image age then, interval]}
Run with use_sim_time:=true.
"""
import json
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from ackermann_msgs.msg import AckermannDriveStamped
from ai_msgs.msg import PerceptionTargets
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo
from std_msgs.msg import Float32, String

from planner_logic import Obj, Planner


class PlannerNode(Node):
    def __init__(self):
        super().__init__('planner')
        self.cruise = self.declare_parameter('cruise_mps', 20 / 3.6).value
        self.cam_height = self.declare_parameter('cam_height_m', 0.0).value   # camera above a flat road; 0 = off
        self.planner, self.reason = None, None
        self.src_stamp = None      # header.stamp of the newest image behind the decision, sent with the command
        self.log_det = None        # the newest result as received, written once into the state topic (for replay)
        self.arrived = None        # (sim time a result arrived, its image age then, gap since the previous one)
        self.create_subscription(CameraInfo, '/image_combine_raw/right/camera_info', self.on_info, 1)
        self.create_subscription(PerceptionTargets, '/stereo_yolo/detections', self.on_detections, 1)
        self.create_subscription(Float32, '/hil/ego/speed', self.on_speed, 10)
        self.pub = self.create_publisher(AckermannDriveStamped, '/hil/planner/cmd', 1)
        self.pub_state = self.create_publisher(String, '/hil/planner/state', 10)
        self.create_timer(1 / 15, self.tick)

    def on_info(self, ci):
        if self.planner is None and ci.p[0] > 0:
            self.planner = Planner(fx=ci.p[0], fy=ci.p[5], cx=ci.p[2], img_h=ci.height, cruise_mps=self.cruise,
                                   cam_height_m=self.cam_height, cy=ci.p[6])
            self.get_logger().info(f'camera fx={ci.p[0]:.1f} cx={ci.p[2]:.0f}, cruise {self.cruise * 3.6:.0f} km/h, '
                                   + (f'road distance on (height {self.cam_height:.2f} m)' if self.cam_height else 'road distance off'))

    def on_speed(self, m):
        if self.planner is not None:
            self.planner.odometry(self.get_clock().now().nanoseconds * 1e-9, float(m.data))

    def on_detections(self, msg):
        if self.planner is None:
            return
        objs = []
        for t in msg.targets:
            r = t.rois[0].rect
            z = next((a.value for a in t.attributes if a.type == 'distance_m'), float('nan'))
            objs.append(Obj(t.type, (r.x_offset, r.y_offset, r.width, r.height), z))
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.src_stamp = msg.header.stamp
        now = self.get_clock().now().nanoseconds * 1e-9
        prev = self.arrived[0] if self.arrived else now
        self.arrived = (now, now - stamp, now - prev)
        self.planner.see(objs, stamp, arrived=now)
        self.log_det = {'stamp': round(stamp, 3), 'arrived': round(now, 3),
                        'objs': [[o.cls, [int(v) for v in o.box], round(o.z, 2) if math.isfinite(o.z) else None] for o in objs]}
        self.tick()          # decide and send at once: waiting for the 15 Hz timer added up to 67 ms

    def tick(self):
        now = self.get_clock().now()
        t = now.nanoseconds * 1e-9
        if self.planner is None or t == 0 or not self.planner.odo:   # no speedometer yet: stay silent, the car stays braked
            return
        d = self.planner.decide(t)
        m = AckermannDriveStamped()
        m.header.stamp = self.src_stamp or now.to_msg()   # the IMAGE's stamp, so the bridge can measure image-to-command
        m.drive.speed = float(d.speed)
        self.pub.publish(m)
        gap = round(d.gap, 2) if math.isfinite(d.gap) else None
        self.pub_state.publish(String(data=json.dumps({'t': round(t, 3), 'state': self.planner.state, 'reason': d.reason, 'speed': round(d.speed, 2), 'gap': gap,
                                                   'crossing': self.planner.crossing, 'near': self.planner.nearest, 'det': self.log_det,
                                                   'res': [round(v, 3) for v in self.arrived] if self.arrived else None})))
        self.log_det = None
        if d.reason != self.reason:
            self.get_logger().info(f'sim {t:.2f}s  {self.reason} -> {d.reason}  speed {d.speed:.1f} m/s  gap {gap} m')
            self.reason = d.reason


def main():
    rclpy.init()
    node = PlannerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
