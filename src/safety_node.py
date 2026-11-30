#!/usr/bin/env python3
"""Safety gate on the RDK X5: the only publisher of the car's command.

In:  /hil/planner/cmd, /hil/estop (std_msgs/Bool, true latches), /hil/estop_reset (std_msgs/Empty)
Out: /hil/cmd_drive  at once for each command and e-stop, and at 15 Hz, header.stamp passed through from the planner (the image's stamp). Speed 0 means full brake in the bridge; if this node dies the bridge watchdog brakes.
Run with use_sim_time:=true.
"""
import rclpy
from rclpy.executors import ExternalShutdownException
from ackermann_msgs.msg import AckermannDriveStamped
from rclpy.node import Node
from std_msgs.msg import Bool, Empty

from planner_logic import SafetyGate


class SafetyNode(Node):
    def __init__(self):
        super().__init__('safety')
        self.g = SafetyGate()
        self.src_stamp = None
        self.create_subscription(AckermannDriveStamped, '/hil/planner/cmd', self.on_cmd, 1)
        self.create_subscription(Bool, '/hil/estop', self.on_estop, 10)
        self.create_subscription(Empty, '/hil/estop_reset', self.on_reset, 10)
        self.pub = self.create_publisher(AckermannDriveStamped, '/hil/cmd_drive', 1)
        self.create_timer(1 / 15, self.tick)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_cmd(self, m):
        self.g.command(m.drive.speed, m.drive.steering_angle, self.now())
        self.src_stamp = m.header.stamp
        self.tick()          # forward at once through the same gate; the timer keeps braking if commands stop

    def on_estop(self, m):
        if m.data:
            self.g.estop()
            self.get_logger().warn('E-STOP latched (reset on /hil/estop_reset)')
            self.tick()

    def on_reset(self, _):
        self.g.reset()
        self.get_logger().info('e-stop reset')

    def tick(self):
        if self.now() == 0:
            return
        speed, steer = self.g.gate(self.now())
        m = AckermannDriveStamped()
        m.header.stamp = self.src_stamp or self.get_clock().now().to_msg()   # passed through: the image's stamp
        m.drive.speed, m.drive.steering_angle = float(speed), float(steer)
        self.pub.publish(m)


def main():
    rclpy.init()
    node = SafetyNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
