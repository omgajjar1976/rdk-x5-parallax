#!/usr/bin/env python3
"""Planner on the RDK X5: the ROS side of driver.py. Messages in, one command out; the decisions are made there.

In:  /stereo_yolo/detections, /stereo_yolo/lane
     /image_combine_raw/right/camera_info (fx, fy, cx, cy)
     /hil/ego/speed       std_msgs/Float32 m/s, the car's speedometer
     /hil/odom            from odometry_node (use_odom)
     /hil/lidar/points    front LiDAR (use_lidar)
     /StereoNetNode/stereonet_depth  (net_check_m, needs StereoNet running)
Out: /hil/planner/cmd     ackermann_msgs/AckermannDriveStamped, at once for each result and at 15 Hz, to the safety node;
                          header.stamp = stamp of the image the command is based on (send time before the first image)
     /hil/planner/state   std_msgs/String JSON, see Driver._status
     /hil/planner/heads   std_msgs/String JSON: where our signal heads are in the picture, [[u, v, w, h], ...], or null (for stereo_yolo to read them)
     /hil/planner/held    std_msgs/String JSON: the straight line held through a junction, or null (for stereo_yolo's lane search)
Run with use_sim_time:=true.
"""

import json
import math

import numpy as np
from ackermann_msgs.msg import AckermannDriveStamped
from ai_msgs.msg import PerceptionTargets
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from std_msgs.msg import Float32, String

from driver import Detection, Driver, Settings
from node_main import run_node

COMMAND_HZ = 15.0


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def detection(target):
    """One ai_msgs target from stereo_yolo -> driver.Detection."""
    rect = target.rois[0].rect
    values = {a.type: a.value for a in reversed(target.attributes)}
    return Detection(
        target.type,
        (rect.x_offset, rect.y_offset, rect.width, rect.height),
        values.get('distance_m', float('nan')),
        values.get('lamp'),
    )


class PlannerNode(Node):
    def __init__(self):
        super().__init__('planner')
        settings = Settings(
            cruise_mps=self.declare_parameter('cruise_mps', 20 / 3.6).value,
            cam_height_m=self.declare_parameter('cam_height_m', 0.0).value,
            steer=self.declare_parameter('steer', False).value,
            stop_line=self.declare_parameter('stop_line', False).value,
            use_lidar=self.declare_parameter('use_lidar', True).value,
            use_odom=self.declare_parameter('use_odom', True).value,
            signal_heads=self.declare_parameter('signal_heads', 'none').value,
            map_file=self.declare_parameter('map_file', 'none').value,
            route_from=self.declare_parameter('route_from', 'none').value,
            route_to=self.declare_parameter('route_to', 'none').value,
            # dynamic typing: both 22 and 22.0 are accepted
            net_check_m=float(
                self.declare_parameter('net_check_m', 0.0, ParameterDescriptor(dynamic_typing=True)).value
            ),
        )
        self.driver = Driver(settings)
        self.src_stamp = None  # header.stamp of the newest image behind the decision
        self.reason, self.stage = None, None  # what was last logged
        if settings.use_lidar:  # no LiDAR publishing = no effect
            self.create_subscription(PointCloud2, '/hil/lidar/points', self.on_lidar, qos_profile_sensor_data)
        if settings.use_odom:  # without it the position is guessed from speed and commanded steering
            self.create_subscription(Odometry, '/hil/odom', self.on_odom, 50)
        self.create_subscription(String, '/stereo_yolo/lane', self.on_lane, 1)
        self.create_subscription(CameraInfo, '/image_combine_raw/right/camera_info', self.on_info, 1)
        self.create_subscription(PerceptionTargets, '/stereo_yolo/detections', self.on_detections, 1)
        self.create_subscription(Float32, '/hil/ego/speed', self.on_speed, 10)
        self.create_subscription(String, '/v2x/signal_plan', lambda m: self.driver.signal_plan(m.data, self.now()), 1)
        self.create_subscription(String, '/v2x/traffic', lambda m: self.driver.traffic(m.data, self.now()), 1)
        self.create_subscription(String, '/v2x/destination', lambda m: self.driver.destination(m.data, self.now()), 1)
        if settings.net_check_m:
            self.create_subscription(Image, '/StereoNetNode/stereonet_depth', self.on_depth, 5)
        self.pub = self.create_publisher(AckermannDriveStamped, '/hil/planner/cmd', 1)
        self.pub_state = self.create_publisher(String, '/hil/planner/state', 10)
        self.pub_held = self.create_publisher(String, '/hil/planner/held', 1)
        self.pub_heads = self.create_publisher(String, '/hil/planner/heads', 1)
        self.pub_indicator = self.create_publisher(String, '/hil/planner/indicator', 1)
        self.create_timer(1 / COMMAND_HZ, self.tick)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # ---- inputs
    def on_info(self, ci):
        if self.driver.camera(ci.p[0], ci.p[5], ci.p[2], ci.p[6], ci.height):
            height = self.driver.set.cam_height_m
            self.get_logger().info(
                f'camera fx={ci.p[0]:.1f} cx={ci.p[2]:.0f}, cruise {self.driver.set.cruise_mps * 3.6:.0f} km/h, '
                + (f'road distance on (height {height:.2f} m)' if height else 'road distance off')
            )

    def on_depth(self, m):
        if m.encoding in ('mono16', '16UC1'):
            depth = np.frombuffer(m.data, np.uint16).reshape(m.height, m.width)
            self.driver.stereonet_depth((m.header.stamp.sec, m.header.stamp.nanosec), depth)

    def on_lidar(self, m):
        points = np.frombuffer(m.data, np.float32).reshape(-1, m.point_step // 4)[:, :3]
        self.driver.lidar_scan(points, seconds(m.header.stamp), self.now())

    def on_odom(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        self.driver.odometry(p.x, p.y, 2.0 * math.atan2(q.z, q.w), m.twist.twist.linear.x, self.now())

    def on_lane(self, m):
        self.driver.lane_seen(json.loads(m.data), self.now())

    def on_speed(self, m):
        self.driver.speedometer(float(m.data), self.now())

    def on_detections(self, msg):
        if self.driver.planner is None:
            return
        self.src_stamp = msg.header.stamp
        self.driver.detections(
            (msg.header.stamp.sec, msg.header.stamp.nanosec),
            seconds(msg.header.stamp),
            [detection(t) for t in msg.targets],
            self.now(),
        )
        self.tick()  # decide and send at once: waiting for the 15 Hz timer added up to 67 ms

    # ---- output
    def tick(self):
        now = self.get_clock().now()
        t = now.nanoseconds * 1e-9
        if t == 0 or not self.driver.ready():
            return
        command, status = self.driver.step(t)
        m = AckermannDriveStamped()
        m.header.stamp = self.src_stamp or now.to_msg()  # the IMAGE's stamp, so the bridge can measure image-to-command
        m.drive.speed, m.drive.steering_angle = command.speed, command.steer
        self.pub.publish(m)
        self.pub_state.publish(String(data=json.dumps(status)))
        self.pub_held.publish(String(data=json.dumps(status['held'])))
        self.pub_heads.publish(String(data=json.dumps(status['heads'])))
        self.pub_indicator.publish(String(data=status['indicator']))
        self.log_changes(t, command, status['gap'])

    def log_changes(self, t, command, gap):
        junction = self.driver.junction
        if junction is not None and junction.state != self.stage:
            self.get_logger().info(f'sim {t:.2f}s  junction: {junction.state.value}')
            self.stage = junction.state
        if command.reason != self.reason:
            self.get_logger().info(
                f'sim {t:.2f}s  {self.reason} -> {command.reason}  speed {command.speed:.1f} m/s  gap {gap} m'
            )
            self.reason = command.reason


def main():
    run_node(PlannerNode)


if __name__ == '__main__':
    main()
