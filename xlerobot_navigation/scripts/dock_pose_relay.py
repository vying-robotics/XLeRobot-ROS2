#!/usr/bin/env python3
"""Dock detection for opennav_docking from apriltag_ros detections of workbench tag.
        On each detection, look up its TF and publish as a PoseStamped on detected_dock_pose,
        already in the docking server's fixed frame (odom)
    In camera frame the server transforms it at image stamp with a 0.2 s wait,
        and the EKF's odom TF sometimes arrives ~0.3 s late:
        one failed transform aborts approach ("Failed to transform detected dock pose")
    Dock plugin (config/docking.yaml) turns tag pose into robot's docked pose with its external_detection_* offsets"""
from apriltag_msgs.msg import AprilTagDetectionArray
from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener


class DockPoseRelay(Node):
    def __init__(self):
        super().__init__("dock_pose_relay")
        self.tag_frame = self.declare_parameter("tag_frame", "workbench_tag").value
        self.tag_id = self.declare_parameter("tag_id", 0).value
        self.fixed_frame = self.declare_parameter("fixed_frame", "odom").value  # = docking_server fixed_frame
        self.buf = Buffer()
        TransformListener(self.buf, self)
        self.pub = self.create_publisher(PoseStamped, "detected_dock_pose", 10)
        self.create_subscription(AprilTagDetectionArray, "detections", self.on_detections, 10)

    def on_detections(self, msg: AprilTagDetectionArray):
        if not any(d.id == self.tag_id for d in msg.detections):
            return
        try:
            # latest tag transform in fixed frame (exact-stamp lookup with a timeout mostly timed out: 1.3 Hz of 24 Hz)
            t = self.buf.lookup_transform(self.fixed_frame, self.tag_frame, rclpy.time.Time())
        except Exception as e:  # noqa: BLE001 - TF not ready yet
            self.get_logger().debug(f"tag TF: {e}")
            return
        p = PoseStamped()
        p.header = t.header
        p.pose.position.x, p.pose.position.y, p.pose.position.z = (t.transform.translation.x,
                                                                   t.transform.translation.y,
                                                                   t.transform.translation.z)
        p.pose.orientation = t.transform.rotation
        self.pub.publish(p)


def main():
    rclpy.init()
    n = DockPoseRelay()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
