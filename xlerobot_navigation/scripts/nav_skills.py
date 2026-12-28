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

Doors (optional, places file):
    door_names, door_<name> [x_out, y_out, x_in, y_in]
    (two points on door's axis, outside and inside, clear of any threshold ramp)
    and door_<name>_region [xmin, ymin, xmax, ymax] (box of room behind it).
    go_to between the two sides passes both door points (navigate_through_poses),
    and dock from inside leaves through them first: robot crosses straight and centered, turns only clear of threshold

Safety layer 1 (robot.launch.py safety:=true): collision monitor would stop docking's final approach to workbench,
    so dock switches it off once docking reaches staging pose (INITIAL_PERCEPTION).
    It switches it back on when docking ends (any outcome), and on stop.
    The drive to staging pose and undocking (reversing into the room) stay guarded.
"""
import math
import time

from action_msgs.srv import CancelGoal
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.action import DockRobot, NavigateThroughPoses, NavigateToPose, UndockRobot
from nav2_msgs.srv import Toggle
import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger
from tf2_ros import Buffer, TransformListener

ACTIONS = {"navigate": (NavigateToPose, "navigate_to_pose"),
           "through": (NavigateThroughPoses, "navigate_through_poses"),
           "dock": (DockRobot, "dock_robot"), "undock": (UndockRobot, "undock_robot")}
# Every action that can drive the base (stop cancels all of them, including goals sent from elsewhere)
MOTION_ACTIONS = ("navigate_to_pose", "navigate_through_poses", "follow_path", "spin", "backup", "drive_on_heading",
                  "assisted_teleop", "dock_robot", "undock_robot")
STATUS_NAMES = {4: "succeeded", 5: "canceled", 6: "aborted"}


def in_box(xy, box) -> bool:
    return box[0] <= xy[0] <= box[2] and box[1] <= xy[1] <= box[3]


def door_route(doors: dict, start, goal) -> list:
    """Return via poses (x, y, yaw deg) through doors between start and goal (x, y): exits first, then entries.

    doors: name -> ((x_out, y_out), (x_in, y_in), region box); crossing one passes both its points along its axis.
    start None (no map pose): no vias.
    """
    if start is None:
        return []
    exits, entries = [], []
    for (xo, yo), (xi, yi), box in doors.values():
        yaw_in = math.degrees(math.atan2(yi - yo, xi - xo))
        if in_box(start, box) and not in_box(goal, box):
            exits += [(xi, yi, yaw_in + 180.0), (xo, yo, yaw_in + 180.0)]
        elif in_box(goal, box) and not in_box(start, box):
            entries += [(xo, yo, yaw_in), (xi, yi, yaw_in)]
    return exits + entries


def map_pose(x: float, y: float, yaw_deg: float) -> PoseStamped:
    p = PoseStamped()
    p.header.frame_id = "map"
    p.pose.position.x, p.pose.position.y = float(x), float(y)
    p.pose.orientation.z = math.sin(math.radians(yaw_deg) / 2)
    p.pose.orientation.w = math.cos(math.radians(yaw_deg) / 2)
    return p


class NavSkills(Node):
    def __init__(self):
        super().__init__("nav_skills")
        self.dock_id = self.declare_parameter("dock_id", "workbench").value
        self.dock_type = self.declare_parameter("dock_type", "workbench_dock").value
        self.dock_xy = list(self.declare_parameter("dock_xy", [-0.318, -0.013]).value)
        self.keep_out = self.declare_parameter("keep_out_radius", 0.45).value
        self.max_pose_std = self.declare_parameter("max_pose_std", 0.15).value
        # rear ZED detection paused while docked (base can't move, rear detections never stop arms): ~0.8 core;
        #   "" turns this off. Undock resumes it and waits until people_guard reports the camera live.
        self.rear_det_service = self.declare_parameter("rear_detection_service",
                                                       "/zed_rear/zed_node/enable_obj_det").value
        self.pause_radius = self.declare_parameter("pause_docked_radius", 0.10).value   # m from dock (AMCL)
        self.resume_wait_s = self.declare_parameter("resume_wait_s", 10.0).value
        names = self.declare_parameter("place_names", ["workbench_front"]).value
        self.places = {n: list(self.declare_parameter(f"place_{n}", [0.0, 0.0, 0.0]).value) for n in names}
        self.doors = {}                                             # name -> ((x_out, y_out), (x_in, y_in), region box)
        for n in self.declare_parameter("door_names", [""]).value:  # [""]: no doors (ROS can't type an empty list)
            if n:
                xo, yo, xi, yi = self.declare_parameter(f"door_{n}", [0.0, 0.0, 0.0, 0.0]).value
                self.doors[n] = ((xo, yo), (xi, yi), list(self.declare_parameter(f"door_{n}_region", [0.0] * 4).value))

        cb = ReentrantCallbackGroup()
        self.actions = {k: ActionClient(self, t, name, callback_group=cb) for k, (t, name) in ACTIONS.items()}
        self.cancels = {name: self.create_client(CancelGoal, f"{name}/_action/cancel_goal", callback_group=cb)
                        for name in MOTION_ACTIONS}
        self.pose_std = None  # AMCL position std (m), from /amcl_pose
        self.amcl_xy = None   # AMCL position (map), from /amcl_pose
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
        self.rear_paused = False
        self.people_status = None  # people_guard's latest status (None: people safety not running)
        self.paused_pub = self.create_publisher(Bool, "safety/rear_detection_paused",
                                                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.paused_pub.publish(Bool(data=False))
        self.create_subscription(String, "safety/people", self.on_people_status,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL), callback_group=cb)
        self.rear_det = (self.create_client(SetBool, self.rear_det_service, callback_group=cb)
                         if self.rear_det_service else None)
        self.create_timer(5.0, self.maybe_pause_rear, callback_group=cb)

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
        self.amcl_xy = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    def on_people_status(self, msg: String) -> None:
        self.people_status = msg.data

    # Rear ZED detection pause while docked
    def call_rear_detection(self, enable: bool, timeout_s: float = 5.0) -> bool:
        if self.rear_det is None or not self.rear_det.wait_for_service(timeout_sec=1.0):
            return False
        future = self.rear_det.call_async(SetBool.Request(data=enable))
        end = time.monotonic() + timeout_s
        while not future.done() and time.monotonic() < end:
            time.sleep(0.05)
        return future.done() and future.result() is not None and future.result().success

    def maybe_pause_rear(self) -> None:
        """Pause rear detection when docked and idle (also covers the docked start); people safety must be running."""
        if (self.rear_paused or self.busy or self.rear_det is None or self.people_status is None
                or self.amcl_xy is None or self.pose_std is None or self.pose_std > self.max_pose_std):
            return
        if math.hypot(self.amcl_xy[0] - self.dock_xy[0], self.amcl_xy[1] - self.dock_xy[1]) > self.pause_radius:
            return
        if self.call_rear_detection(False):
            self.rear_paused = True
            self.paused_pub.publish(Bool(data=True))
            self.report("rear ZED detection paused while docked")

    def resume_rear(self) -> bool:
        """Rear detection back on before leaving dock; True once people_guard reports every camera live."""
        if not self.rear_paused:
            return True
        self.call_rear_detection(True)
        self.rear_paused = False
        self.paused_pub.publish(Bool(data=False))
        end = time.monotonic() + self.resume_wait_s
        while time.monotonic() < end:
            st = self.people_status or ""
            if not st.startswith(("stop: detection silent", "hold:")):
                self.report("rear ZED detection resumed")
                return True
            time.sleep(0.1)
        return False

    def report(self, text: str) -> None:
        self.get_logger().info(text)
        self.status_pub.publish(String(data=text))

    def reply(self, res, ok: bool, text: str):
        self.report(text)
        if res is None:   # chained step, no service call to answer
            return None
        res.success, res.message = ok, text
        return res

    # Skills
    def on_dock(self, res):
        goal = DockRobot.Goal(dock_id=self.dock_id, navigate_to_staging_pose=True)
        xy = self.robot_xy()
        vias = door_route(self.doors, xy, self.dock_xy) if xy is not None else []
        if vias:   # out through door first: docking's own drive to staging pose takes shortest path
            leg = NavigateThroughPoses.Goal(poses=[map_pose(*v) for v in vias])
            return self.start(res, "through", leg, "leave room for dock",
                              then=lambda: self.start(None, "dock", goal, f"dock at {self.dock_id}"))
        return self.start(res, "dock", goal, f"dock at {self.dock_id}")

    def on_undock(self, res):
        if not self.resume_rear():
            return self.reply(res, False, f"undock refused: rear detection not live after {self.resume_wait_s:.0f} s")
        return self.start(res, "undock", UndockRobot.Goal(dock_type=self.dock_type), "undock")

    def on_go_to(self, name: str, res):
        xy = self.robot_xy()   # once: a second lookup can miss its window under load and crash the node
        if xy is None:
            return self.reply(res, False, f"go_to {name} refused: no map pose (is localization running?)")

        dist = math.hypot(xy[0] - self.dock_xy[0], xy[1] - self.dock_xy[1])
        if self.pose_std is None or self.pose_std > self.max_pose_std:
            std = "unknown" if self.pose_std is None else f"{self.pose_std:.2f} m"
            return self.reply(res, False,
                              f"go_to {name} refused: pose uncertain (std {std}), set the starting pose first")
        if dist < self.keep_out:
            return self.reply(res, False, f"go_to {name} refused: {dist:.2f} m from the dock, undock first")
        x, y, yaw_deg = self.places[name]

        vias = door_route(self.doors, xy, (x, y))
        if vias:
            self.get_logger().info(f"go_to {name}: through {len(vias) // 2} door(s) via {vias}")
            goal = NavigateThroughPoses.Goal(poses=[map_pose(*v) for v in vias] + [map_pose(x, y, yaw_deg)])
            return self.start(res, "through", goal, f"go_to {name}")
        goal = NavigateToPose.Goal(pose=map_pose(x, y, yaw_deg))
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
    def start(self, res, kind: str, goal, label: str, then=None):
        """Send goal; then() runs once it succeeds (next leg of a chained skill)."""
        if self.busy:
            return self.reply(res, False, f"{label} refused: busy with {self.busy} (stop first)")

        client = self.actions[kind]
        if not client.wait_for_server(timeout_sec=1.0):
            return self.reply(res, False, f"{label} refused: {ACTIONS[kind][1]} server not running")

        self.busy = label
        feedback = self.on_dock_feedback if kind == "dock" else None
        client.send_goal_async(goal, feedback_callback=feedback).add_done_callback(
            lambda f: self.on_goal_response(f, label, then))
        return self.reply(res, True, f"started: {label}")

    def on_goal_response(self, future, label: str, then=None):
        handle = future.result()
        if not handle.accepted:
            self.busy = None
            self.set_safety(True)
            self.report(f"{label}: rejected")
            return
        handle.get_result_async().add_done_callback(lambda f: self.on_result(f, label, then))

    def on_result(self, future, label: str, then=None):
        wrapped = future.result()
        error = getattr(wrapped.result, "error_code", 0)
        text = f"{label}: {STATUS_NAMES.get(wrapped.status, wrapped.status)}" + (f" (error {error})" if error else "")

        if self.busy == label:
            self.busy = None
        self.set_safety(True)
        self.report(text)
        if then is not None and wrapped.status == 4:   # succeeded: next leg
            then()

    def robot_xy(self, wait_s: float = 1.0):
        """Return robot's (x, y) on map now, or None without localization.

        TF is listened to only for this lookup (requests only):
            a standing Python listener decodes all of /tf (odometry 30 Hz, arm and head joints, ZED frames),
            about a core while idle.
        """
        buf = Buffer()
        listener = TransformListener(buf, self)
        try:
            if not buf.can_transform("map", "base_footprint", rclpy.time.Time(), timeout=Duration(seconds=wait_s)):
                return None
            t = buf.lookup_transform("map", "base_footprint", rclpy.time.Time())
        except Exception:  # noqa: BLE001 - no localization yet
            return None
        finally:
            listener.unregister()
        return t.transform.translation.x, t.transform.translation.y

    def distance_to_dock(self):
        xy = self.robot_xy()
        return None if xy is None else math.hypot(xy[0] - self.dock_xy[0], xy[1] - self.dock_xy[1])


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
