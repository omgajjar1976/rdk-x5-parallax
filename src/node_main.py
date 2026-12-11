"""How every board node starts and stops."""

import rclpy
from rclpy.executors import ExternalShutdownException


def run_node(make_node):
    """Spin the node until Ctrl+C or a stop signal."""
    rclpy.init()
    node = make_node()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():  # a real error. A stop signal can also surface as RCLError from the middle of a spin.
            raise
