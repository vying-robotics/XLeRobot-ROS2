#!/usr/bin/env python3
"""Wheel odometry for XLeRobot's differential-drive base: integrates driver's measured base velocity.

Subscribes to base_velocity (geometry_msgs/TwistStamped, from the wheel encoders, published by xlerobot_driver)
    and publishes odom (nav_msgs/Odometry, with covariances for a later robot_localization EKF that fuses the IMU)
    and unless publish_tf is false (e.g. when EKF publishes it), the TF odom -> base_footprint

Turn calibration: driver's effective wheelbase (0.518 m, docs/hardware.md) makes odometry match real turns to ~1 %
"""
import math

from geometry_msgs.msg import TransformStamped, TwistStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import TransformBroadcaster

POSE_COV = [0.01, 0.01, 1e6, 1e6, 1e6, 0.03]      # x, y, (z, roll, pitch: not measured), yaw  [m^2, rad^2]
TWIST_COV = [0.002, 0.001, 1e6, 1e6, 1e6, 0.01]   # vx, vy (~0: no lateral motion), (vz, wx, wy), wz
MAX_DT = 0.5                                      # s: larger gaps (driver restart) are not integrated


def diagonal(values):
    cov = [0.0] * 36
    for i, v in enumerate(values):
        cov[7 * i] = v
    return cov


class WheelOdometry(Node):
    def __init__(self):
        super().__init__("wheel_odometry")
        self.odom_frame = self.declare_parameter("odom_frame", "odom").value
        self.base_frame = self.declare_parameter("base_frame", "base_footprint").value
        self.publish_tf = self.declare_parameter("publish_tf", True).value

        self.x = self.y = self.yaw = 0.0
        self.last = None

        self.pub = self.create_publisher(Odometry, "odom", 10)
        self.tf = TransformBroadcaster(self) if self.publish_tf else None
        self.create_subscription(TwistStamped, "base_velocity", self.on_velocity, qos_profile_sensor_data)

    def on_velocity(self, msg: TwistStamped):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        v, w = msg.twist.linear.x, msg.twist.angular.z

        if self.last is not None and 0.0 < t - self.last < MAX_DT:
            dt = t - self.last
            heading = self.yaw + 0.5 * w * dt  # midpoint heading: exact for a constant-curvature step
            self.x += v * math.cos(heading) * dt
            self.y += v * math.sin(heading) * dt
            self.yaw = math.atan2(math.sin(self.yaw + w * dt), math.cos(self.yaw + w * dt))

        self.last = t
        qz, qw = math.sin(self.yaw / 2), math.cos(self.yaw / 2)

        odom = Odometry()
        odom.header.stamp = msg.header.stamp
        odom.header.frame_id, odom.child_frame_id = self.odom_frame, self.base_frame
        odom.pose.pose.position.x, odom.pose.pose.position.y = self.x, self.y
        odom.pose.pose.orientation.z, odom.pose.pose.orientation.w = qz, qw
        odom.pose.covariance = diagonal(POSE_COV)
        odom.twist.twist.linear.x, odom.twist.twist.angular.z = v, w
        odom.twist.covariance = diagonal(TWIST_COV)
        self.pub.publish(odom)

        if self.tf is not None:
            tf = TransformStamped()
            tf.header = odom.header
            tf.child_frame_id = self.base_frame
            tf.transform.translation.x, tf.transform.translation.y = self.x, self.y
            tf.transform.rotation.z, tf.transform.rotation.w = qz, qw
            self.tf.sendTransform(tf)


def main():
    rclpy.init()
    node = WheelOdometry()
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
