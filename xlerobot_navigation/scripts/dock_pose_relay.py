#!/usr/bin/env python3
"""Dock detection for opennav_docking from apriltag_ros detections of workbench tag.
        On each detection, look up its TF and publish as a PoseStamped on detected_dock_pose,
        already in the docking server's fixed frame (odom)
    In camera frame the server transforms it at image stamp with a 0.2 s wait,
        and the EKF's odom TF sometimes arrives ~0.3 s late:
        one failed transform aborts approach ("Failed to transform detected dock pose")
    Dock plugin (config/docking.yaml) turns tag pose into robot's docked pose with its external_detection_* offsets
TF is listened to only while a dock_robot / undock_robot goal is active (their action status topics):
    a standing Python listener decodes all of /tf, ~0.4 core while docked and idle.
    Detections outside a goal are dropped."""
from action_msgs.msg import GoalStatus, GoalStatusArray
from apriltag_msgs.msg import AprilTagDetectionArray
from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_action_status_default
from tf2_ros import Buffer, TransformListener


class DockPoseRelay(Node):
    def __init__(self):
        super().__init__("dock_pose_relay")
        self.tag_frame = self.declare_parameter("tag_frame", "workbench_tag").value
        self.tag_id = self.declare_parameter("tag_id", 0).value
        self.fixed_frame = self.declare_parameter("fixed_frame", "odom").value  # = docking_server fixed_frame
        self.buf = Buffer()
        self.listener = None                       # TransformListener while a docking goal is active
        self.active = {}                           # action -> has an active goal
        self.pub = self.create_publisher(PoseStamped, "detected_dock_pose", 10)
        self.create_subscription(AprilTagDetectionArray, "detections", self.on_detections, 10)
        for action in ("dock_robot", "undock_robot"):
            self.create_subscription(GoalStatusArray, f"{action}/_action/status",
                                     lambda msg, a=action: self.on_goal_status(a, msg),
                                     qos_profile_action_status_default)

    def on_goal_status(self, action: str, msg: GoalStatusArray) -> None:
        """Listen to TF while any docking or undocking goal is accepted, running or canceling."""
        self.active[action] = any(s.status in (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING,
                                               GoalStatus.STATUS_CANCELING) for s in msg.status_list)
        if any(self.active.values()) and self.listener is None:
            self.listener = TransformListener(self.buf, self)
            self.get_logger().info("docking goal active: listening to TF")
        elif not any(self.active.values()) and self.listener is not None:
            self.listener.unregister()
            self.listener = None
            self.buf.clear()
            self.get_logger().info("no docking goal: TF listener off")

    def on_detections(self, msg: AprilTagDetectionArray):
        if self.listener is None or not any(d.id == self.tag_id for d in msg.detections):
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
