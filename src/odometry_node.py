#!/usr/bin/env python3
"""Odometry of the car from its wheel sensors and gyro.

In:  /hil/ego/wheels (sensor_msgs/JointState: rear wheel angles), /hil/ego/imu (sensor_msgs/Imu: yaw rate)
Out: /hil/odom (nav_msgs/Odometry: position and heading since the node started, speed, yaw rate)"""

import math

from nav_msgs.msg import Odometry as OdomMsg
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState

from node_main import run_node
from odometry import Odometry


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class OdometryNode(Node):
    def __init__(self):
        super().__init__('odometry')
        self.o, self.t_gyro, self.t_wheel, self.rate = Odometry(), None, None, 0.0
        self.pub = self.create_publisher(OdomMsg, '/hil/odom', 10)
        self.create_subscription(Imu, '/hil/ego/imu', self.on_imu, 50)
        self.create_subscription(JointState, '/hil/ego/wheels', self.on_wheels, 50)

    def on_imu(self, m):
        t = seconds(m.header.stamp)
        if self.t_gyro is not None:
            self.o.gyro(m.angular_velocity.z, t - self.t_gyro)
        self.t_gyro, self.rate = t, m.angular_velocity.z - self.o.bias

    def on_wheels(self, m):
        t = seconds(m.header.stamp)
        ds = self.o.wheel(m.position[0], m.position[1])
        out = OdomMsg()
        out.header.stamp, out.header.frame_id, out.child_frame_id = m.header.stamp, 'odom', 'rear_axle'
        out.pose.pose.position.x, out.pose.pose.position.y = self.o.x, self.o.y
        out.pose.pose.orientation.z, out.pose.pose.orientation.w = math.sin(self.o.th / 2), math.cos(self.o.th / 2)
        if self.t_wheel is not None and t > self.t_wheel:
            out.twist.twist.linear.x = ds / (t - self.t_wheel)
        out.twist.twist.angular.z = 0.0 if self.o.still else self.rate
        self.t_wheel = t
        self.pub.publish(out)


def main():
    run_node(OdometryNode)


if __name__ == '__main__':
    main()
