#!/usr/bin/env python3
"""Navigation skills as services, for UI (Foxglove service-call panels) and later planner.

    /skills/dock, /skills/undock, /skills/stop, /skills/go_to_<place>   std_srvs/Trigger
    /skills/status                                                      std_msgs/String (latched: activity, last result)

Each Trigger starts a Nav2 / docking action and returns right away (Foxglove's bridge can't call ROS 2 actions),
    progress and results go to /skills/status.
    Stop cancels all goals of the three actions, also ones sent from elsewhere, and sends zero velocity.
    Places and dock come from the places file (xlerobot_ui ui.launch.py places_file; config/places.yaml is an example)

Safety: go_to is refused while robot is within keep_out_radius of the docked pose
    (Nav2 can't reverse, so a goal from next to the workbench turns robot in place there:
        undock first, it reverses straight out),
    and unless AMCL's position std is below max_pose_std (an unset pose must never pass the keep-out check))

Stop cancels every action that can move the base (navigate, path following, behaviors, docking) and sends zero velocity

Safety layer 1 (robot.launch.py safety:=true): collision monitor would stop docking's final approach to workbench,
    so dock switches it off once docking reaches staging pose (INITIAL_PERCEPTION).
    It switches it back on when docking ends (any outcome), and on stop.
    The drive to staging pose and undocking (reversing into the room) stay guarded.
"""
import math

from action_msgs.srv import CancelGoal
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.action import DockRobot, NavigateToPose, UndockRobot
from nav2_msgs.srv import Toggle
import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener

ACTIONS = {"navigate": (NavigateToPose, "navigate_to_pose"), "dock": (DockRobot, "dock_robot"),
           "undock": (UndockRobot, "undock_robot")}
# Every action that can drive the base (stop cancels all of them, including goals sent from elsewhere)
MOTION_ACTIONS = ("navigate_to_pose", "navigate_through_poses", "follow_path", "spin", "backup", "drive_on_heading",
                  "assisted_teleop", "dock_robot", "undock_robot")
STATUS_NAMES = {4: "succeeded", 5: "canceled", 6: "aborted"}


class NavSkills(Node):
    def __init__(self):
        super().__init__("nav_skills")
        self.dock_id = self.declare_parameter("dock_id", "workbench").value
        self.dock_type = self.declare_parameter("dock_type", "workbench_dock").value
        self.dock_xy = list(self.declare_parameter("dock_xy", [-0.318, -0.013]).value)
        self.keep_out = self.declare_parameter("keep_out_radius", 0.45).value
        self.max_pose_std = self.declare_parameter("max_pose_std", 0.15).value
        names = self.declare_parameter("place_names", ["workbench_front"]).value
        self.places = {n: list(self.declare_parameter(f"place_{n}", [0.0, 0.0, 0.0]).value) for n in names}

        cb = ReentrantCallbackGroup()
        self.actions = {k: ActionClient(self, t, name, callback_group=cb) for k, (t, name) in ACTIONS.items()}
        self.cancels = {name: self.create_client(CancelGoal, f"{name}/_action/cancel_goal", callback_group=cb)
                        for name in MOTION_ACTIONS}
        self.pose_std = None  # AMCL position std (m), from /amcl_pose
        self.create_subscription(PoseWithCovarianceStamped, "amcl_pose", self.on_amcl_pose,         # AMCL latches it:
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),  #  a restart gets it
                                 callback_group=cb)
        self.busy = None  # label of the running skill
        self.stop_timer = None
        self.status_pub = self.create_publisher(String, "skills/status",
                                                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.cmd_pub = self.create_publisher(Twist, "cmd_vel_stop", 10)  # twist_mux's top priority
        self.safety = self.create_client(Toggle, "collision_monitor/toggle", callback_group=cb)
        self.safety_off = False  # collision monitor switched off for docking's final approach
        self.buf = Buffer()
        TransformListener(self.buf, self)

        self.create_service(Trigger, "skills/dock", lambda req, res: self.on_dock(res), callback_group=cb)
        self.create_service(Trigger, "skills/undock", lambda req, res: self.on_undock(res), callback_group=cb)
        self.create_service(Trigger, "skills/stop", lambda req, res: self.on_stop(res), callback_group=cb)
        for n in self.places:
            self.create_service(Trigger, f"skills/go_to_{n}", lambda req, res, n=n: self.on_go_to(n, res),
                                callback_group=cb)
        self.report(f"idle (places: {', '.join(self.places)})")

    def on_amcl_pose(self, msg) -> None:
        c = msg.pose.covariance
        self.pose_std = math.sqrt(max(c[0], c[7]))

    def report(self, text: str) -> None:
        self.get_logger().info(text)
        self.status_pub.publish(String(data=text))

    def reply(self, res, ok: bool, text: str):
        res.success, res.message = ok, text
        self.report(text)
        return res

    # Skills
    def on_dock(self, res):
        goal = DockRobot.Goal(dock_id=self.dock_id, navigate_to_staging_pose=True)
        return self.start(res, "dock", goal, f"dock at {self.dock_id}")

    def on_undock(self, res):
        return self.start(res, "undock", UndockRobot.Goal(dock_type=self.dock_type), "undock")

    def on_go_to(self, name: str, res):
        dist = self.distance_to_dock()
        if dist is None:
            return self.reply(res, False, f"go_to {name} refused: no map pose (is localization running?)")
        if self.pose_std is None or self.pose_std > self.max_pose_std:
            std = "unknown" if self.pose_std is None else f"{self.pose_std:.2f} m"
            return self.reply(res, False,
                              f"go_to {name} refused: pose uncertain (std {std}), set the starting pose first")
        if dist < self.keep_out:
            return self.reply(res, False, f"go_to {name} refused: {dist:.2f} m from the dock, undock first")
        x, y, yaw_deg = self.places[name]

        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = "map"
        goal.pose.pose.position.x, goal.pose.pose.position.y = float(x), float(y)
        goal.pose.pose.orientation.z = math.sin(math.radians(yaw_deg) / 2)
        goal.pose.pose.orientation.w = math.cos(math.radians(yaw_deg) / 2)
        return self.start(res, "navigate", goal, f"go_to {name}")

    def on_stop(self, res):
        for client in self.cancels.values():  # zero goal id and stamp = cancel every goal of that action
            if client.service_is_ready():
                client.call_async(CancelGoal.Request())
        self.stops_left = 10

        if self.stop_timer is not None:
            self.stop_timer.cancel()
        self.stop_timer = self.create_timer(0.1, self.send_zero)

        self.busy = None
        self.set_safety(True)
        return self.reply(res, True, "stop: all navigation and docking goals cancelled")

    def send_zero(self):
        self.cmd_pub.publish(Twist())
        self.stops_left -= 1
        if self.stops_left <= 0:
            self.stop_timer.cancel()

    # Safety layer 1
    def set_safety(self, enable: bool) -> None:
        """Switch collision monitor on or off (no monitor: safety:=false, nothing to do)."""
        if enable == (not self.safety_off):
            return
        if not self.safety.service_is_ready():
            self.safety_off = not enable
            return
        self.safety.call_async(Toggle.Request(enable=enable))
        self.safety_off = not enable
        self.report(f"collision monitor {'on' if enable else 'off for final docking approach'}")

    def on_dock_feedback(self, msg) -> None:
        if msg.feedback.state in (DockRobot.Feedback.INITIAL_PERCEPTION, DockRobot.Feedback.CONTROLLING,
                                  DockRobot.Feedback.RETRY):
            self.set_safety(False)

    # Actions
    def start(self, res, kind: str, goal, label: str):
        if self.busy:
            return self.reply(res, False, f"{label} refused: busy with {self.busy} (stop first)")

        client = self.actions[kind]
        if not client.wait_for_server(timeout_sec=1.0):
            return self.reply(res, False, f"{label} refused: {ACTIONS[kind][1]} server not running")

        self.busy = label
        feedback = self.on_dock_feedback if kind == "dock" else None
        client.send_goal_async(goal, feedback_callback=feedback).add_done_callback(
            lambda f: self.on_goal_response(f, label))
        return self.reply(res, True, f"started: {label}")

    def on_goal_response(self, future, label: str):
        handle = future.result()
        if not handle.accepted:
            self.busy = None
            self.set_safety(True)
            self.report(f"{label}: rejected")
            return
        handle.get_result_async().add_done_callback(lambda f: self.on_result(f, label))

    def on_result(self, future, label: str):
        wrapped = future.result()
        error = getattr(wrapped.result, "error_code", 0)
        text = f"{label}: {STATUS_NAMES.get(wrapped.status, wrapped.status)}" + (f" (error {error})" if error else "")

        if self.busy == label:
            self.busy = None
        self.set_safety(True)
        self.report(text)

    def distance_to_dock(self):
        try:
            t = self.buf.lookup_transform("map", "base_footprint", rclpy.time.Time())
        except Exception:  # noqa: BLE001 - no localization yet
            return None
        return math.hypot(t.transform.translation.x - self.dock_xy[0], t.transform.translation.y - self.dock_xy[1])


def main():
    rclpy.init()
    node = NavSkills()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
