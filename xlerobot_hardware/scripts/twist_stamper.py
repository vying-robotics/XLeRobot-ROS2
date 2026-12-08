#!/usr/bin/env python3
r"""Plain Twist -> TwistStamped for diff_drive_controller, which only takes stamped commands.
twist_mux and its inputs (Nav2, docking, Foxglove, keyboard) use plain Twist.

    ros2 run xlerobot_hardware twist_stamper.py --ros-args \
        -r cmd_vel_in:=cmd_vel -r cmd_vel_out:=/diff_drive_controller/cmd_vel
"""
from geometry_msgs.msg import Twist, TwistStamped
import rclpy
from rclpy.node import Node


class TwistStamper(Node):
    """Republish each Twist stamped with the current time (diff_drive_controller's cmd_vel_timeout uses the stamp)."""

    def __init__(self):
        super().__init__("twist_stamper")
        self._frame = self.declare_parameter("frame_id", "base_footprint").value
        self._pub = self.create_publisher(TwistStamped, "cmd_vel_out", 10)
        self.create_subscription(Twist, "cmd_vel_in", self._on_twist, 10)

    def _on_twist(self, msg: Twist) -> None:
        out = TwistStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = self._frame
        out.twist = msg
        self._pub.publish(out)


def main():
    rclpy.init()
    node = TwistStamper()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
