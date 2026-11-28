#!/usr/bin/env python3
"""Dock detection for opennav_docking: on each apriltag_ros detection of workbench tag,
    look up its TF and publish it as a PoseStamped on detected_dock_pose (frame: the camera's)
    Dock plugin (config/docking.yaml) converts tag pose into the robot's docked pose with its external_detection_* offsets."""
import rclpy
from apriltag_msgs.msg import AprilTagDetectionArray
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener


class DockPoseRelay(Node):
    def __init__(self):
        super().__init__("dock_pose_relay")
        self.tag_frame = self.declare_parameter("tag_frame", "workbench_tag").value
        self.tag_id = self.declare_parameter("tag_id", 0).value
        self.buf = Buffer(); TransformListener(self.buf, self)
        self.pub = self.create_publisher(PoseStamped, "detected_dock_pose", 10)
        self.create_subscription(AprilTagDetectionArray, "detections", self.on_detections, 10)

    def on_detections(self, msg: AprilTagDetectionArray):
        if not any(d.id == self.tag_id for d in msg.detections):
            return
        try:
            # latest tag transform (an exact-stamp lookup with a timeout mostly timed out: 1.3 Hz of 24 Hz)
            t = self.buf.lookup_transform(msg.header.frame_id, self.tag_frame, rclpy.time.Time())
        except Exception as e:  # noqa: BLE001 - TF not ready yet
            self.get_logger().debug(f"tag TF: {e}")
            return
        p = PoseStamped(); p.header = t.header
        p.pose.position.x, p.pose.position.y, p.pose.position.z = (t.transform.translation.x,
                                                                   t.transform.translation.y,
                                                                   t.transform.translation.z)
        p.pose.orientation = t.transform.rotation
        self.pub.publish(p)


def main():
    rclpy.init(); n = DockPoseRelay()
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
