#!/usr/bin/env python3
"""Safety layer 1 check without hardware: collision monitor between twist_mux and the base, on fake scans.

Run it while these are up (as in Jazzy dev container):
    ros2 launch xlerobot_navigation robot.launch.py mock_hardware:=true    # safety:=true is default
    ros2 run xlerobot_navigation nav_skills.py                             # for docking case
    python3 test/safety_check.py
It publishes:
    a fake /scan_filtered (monitor's source) in base_footprint, with obstacle points where each case wants them;
    teleop on cmd_vel_ui (twist_mux);
    a fake dock_robot action server for docking case.
It reads the monitor's output on cmd_vel. Prints PASS / FAIL per case; exit code 1 if any case fails.
"""
import math
import sys
import threading
import time

from geometry_msgs.msg import Twist
from nav2_msgs.action import DockRobot
from nav2_msgs.srv import Toggle
import rclpy
from rclpy.action import ActionServer
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Trigger

BEAMS = 720


class SafetyCheck(Node):
    def __init__(self):
        super().__init__("safety_check")
        cb = ReentrantCallbackGroup()
        self.obstacles: list[tuple[float, float]] = []   # (x, y) in base_footprint
        self.scanning = True
        self.cmd = Twist()
        self.out: list[tuple[float, float, float]] = []   # (time, linear.x, angular.z) on cmd_vel
        self.scan_pub = self.create_publisher(LaserScan, "/scan_filtered", 10)
        self.cmd_pub = self.create_publisher(Twist, "cmd_vel_ui", 10)
        self.create_subscription(Twist, "cmd_vel", self.on_out, 10, callback_group=cb)
        self.create_timer(0.1, self.tick, callback_group=cb)
        self.toggle = self.create_client(Toggle, "collision_monitor/toggle", callback_group=cb)
        self.dock = self.create_client(Trigger, "skills/dock", callback_group=cb)
        self.dock_states: list[int] = []
        ActionServer(self, DockRobot, "dock_robot", self.fake_dock, callback_group=cb)

    def tick(self):
        if self.scanning:
            scan = LaserScan()
            scan.header.stamp = self.get_clock().now().to_msg()
            scan.header.frame_id = "base_footprint"
            scan.angle_min, scan.angle_max = -math.pi, math.pi
            scan.angle_increment = 2 * math.pi / BEAMS
            scan.range_min, scan.range_max = 0.05, 12.0
            ranges = [math.inf] * BEAMS
            for x, y, *kind in self.obstacles:
                # a small object: 5 beams' worth of points, 6 cm wide; a wall or door frame point ("wall"): just there
                #   (spreading a wall's points would move its surface 3 cm closer than it is)
                for dy in (0.0,) if kind == ["wall"] else (-0.03, -0.015, 0.0, 0.015, 0.03):
                    a, r = math.atan2(y + dy, x), math.hypot(x, y + dy)
                    i = int((a - scan.angle_min) / scan.angle_increment) % BEAMS
                    ranges[i] = min(ranges[i], r)
            scan.ranges = ranges
            self.scan_pub.publish(scan)
        self.cmd_pub.publish(self.cmd)

    def on_out(self, msg):
        self.out.append((time.monotonic(), msg.linear.x, msg.angular.z))

    def measure(self, seconds=1.5):
        """Median output over the last second of `seconds`, after monitor has reacted."""
        time.sleep(seconds)
        now = time.monotonic()
        recent = [o for o in self.out if now - o[0] < 1.0]
        if not recent:
            return 0.0, 0.0       # nothing published = base not commanded
        lin = sorted(o[1] for o in recent)[len(recent) // 2]
        ang = sorted(o[2] for o in recent)[len(recent) // 2]
        return lin, ang

    def fake_dock(self, handle):
        """Docking as opennav_docking reports it: staging, perception, approach, then success."""
        phases = ((DockRobot.Feedback.NAV_TO_STAGING_POSE, 3.0), (DockRobot.Feedback.INITIAL_PERCEPTION, 0.5),
                  (DockRobot.Feedback.CONTROLLING, 3.0))
        for state, seconds in phases:
            fb = DockRobot.Feedback(state=state)
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                handle.publish_feedback(fb)
                self.dock_states.append(state)
                time.sleep(0.2)
        handle.succeed()
        return DockRobot.Result(success=True)


def main():
    rclpy.init()
    node = SafetyCheck()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    results = []

    def case(name, obstacles, linear, angular=0.0, expect=None, seconds=1.5, ang_between=None):
        """expect (linear, angular) within 0.02 / 0.05; ang_between (lo, hi): angular in that range instead."""
        node.obstacles, node.cmd = obstacles, Twist()
        node.cmd.linear.x, node.cmd.angular.z = linear, angular
        lin, ang = node.measure(seconds)
        exp_lin, exp_ang = expect
        ang_ok = ang_between[0] < ang < ang_between[1] if ang_between else abs(ang - exp_ang) < 0.05
        ok = abs(lin - exp_lin) < 0.02 and ang_ok
        results.append(ok)
        print(f"{'PASS' if ok else 'FAIL'}  {name}: commanded ({linear:+.2f}, {angular:+.2f}) "
              f"-> out ({lin:+.3f}, {ang:+.3f}), expected ({exp_lin:+.3f}, {exp_ang:+.3f})", flush=True)

    time.sleep(3.0)   # monitor sees scans and teleop
    case("clear", [], 0.2, expect=(0.2, 0.0))
    case("obstacle 0.5 m ahead (slow zone)", [(0.5, 0.0)], 0.2, expect=(0.06, 0.0))
    case("obstacle 0.6m ahead (past the 0.45m slow zone): full speed", [(0.67, 0.0)], 0.2, expect=(0.2, 0.0))
    case("obstacle 0.25 m ahead (stop zone)", [(0.25, 0.0)], 0.2, expect=(0.0, 0.0))
    case("obstacle ahead, reversing", [(0.25, 0.0)], -0.2, expect=(-0.2, 0.0))
    case("obstacle 0.4 m behind, reversing (stop zone)", [(-0.42, 0.0)], -0.2, expect=(0.0, 0.0))
    case("obstacle behind, forward", [(-0.42, 0.0)], 0.2, expect=(0.2, 0.0))
    # Turning in place: approach polygon (footprint, simulated 1 s ahead).
    case("turning in place, obstacle 0.25 m ahead (the front edge would reach it after ~70 deg): turns",
         [(0.25, 0.0)], 0.0, 0.5, expect=(0.0, 0.5))
    case("turning in place, obstacle 1 cm behind the back bar, swept by the turn within ~0.1 s: (nearly) stopped",
         [(-0.32, 0.22)], 0.0, 0.5, expect=(0.0, 0.0), ang_between=(-0.01, 0.12))
    # Rack leg 1-3 cm beside the rear right corner (Dec 13: with a 1 cm margin round the footprint it froze every motion).
    leg = [(x, y, "wall") for x in (-0.27, -0.28, -0.29, -0.30) for y in (-0.30, -0.31, -0.32)]
    case("rack leg 1 cm beside the rear right corner, driving forward (past it): full speed", leg, 0.2,
         expect=(0.2, 0.0))
    case("rack leg 1 cm beside the rear right corner, turning left (corner swings into it): (nearly) stopped", leg,
         0.0, 0.5, expect=(0.0, 0.0), ang_between=(-0.01, 0.15))
    case("rack leg 1 cm beside the rear right corner, turning right (corner swings away): turns", leg, 0.0, -0.5,
         expect=(0.0, -0.5))
    wall_x = [x / 100 for x in range(-90, 91)]          # wall points every 1 cm, x -0.9..0.9 
                                                        # (lidar's 1800 beams are ~2 mm apart there;
                                                        # 5 cm left approach polygon below its 4 points)
    case("turning in place, 91 cm hallway, centred (corners sweep 0.425 m < 0.455 m): turns",
         [(x, y, "wall") for x in wall_x for y in (0.455, -0.455)], 0.0, 0.5, expect=(0.0, 0.5))
    case("turning in place, 91 cm hallway, 8 cm off centre: slowed, not stopped",
         [(x, y, "wall") for x in wall_x for y in (0.535, -0.375)], 0.0, 0.5, expect=(0.0, 0.0), ang_between=(0.08, 0.45))
    case("turning in place, kitchen gap (walls at +-0.36 m): slowed, not stopped",
         [(x, y, "wall") for x in wall_x for y in (0.36, -0.36)], 0.0, 0.5, expect=(0.0, 0.0), ang_between=(0.05, 0.4))
    case("turning in place, obstacle 0.55 m away", [(0.55, 0.0)], 0.0, 0.5, expect=(0.0, 0.5))
    posts = [(x / 10, s * 0.40) for x in range(2, 10) for s in (1, -1)]
    case("doorway posts at y +-0.40", posts, 0.2, expect=(0.2, 0.0))
    posts = [(x / 10, s * 0.33, "wall") for x in range(2, 10) for s in (1, -1)]   # frame's inner faces: 66cm apart
    case("66 cm doorway (frame faces at y +-0.33): full speed (slow zone 1cm past the sides)", posts,
         0.2, expect=(0.2, 0.0))
    posts = [(x / 10, s * 0.26) for x in range(2, 10) for s in (1, -1)]
    case("gap narrower than robot (posts at y +-0.26): stopped", posts, 0.2, expect=(0.0, 0.0))

    if node.toggle.wait_for_service(timeout_sec=3.0):
        node.toggle.call_async(Toggle.Request(enable=False))
        case("toggled off, obstacle 0.25 m ahead", [(0.25, 0.0)], 0.2, expect=(0.2, 0.0))
        node.toggle.call_async(Toggle.Request(enable=True))
        case("toggled on again, obstacle 0.25 m ahead", [(0.25, 0.0)], 0.2, expect=(0.0, 0.0))
    else:
        results.append(False)
        print("FAIL  collision_monitor/toggle service missing", flush=True)

    node.scanning = False
    case("lidar silent (source timeout), clear path", [], 0.2, expect=(0.0, 0.0), seconds=2.5)
    node.scanning = True
    case("lidar back", [], 0.2, expect=(0.2, 0.0), seconds=2.0)

    if node.dock.wait_for_service(timeout_sec=3.0):
        node.obstacles, node.cmd = [(0.25, 0.0)], Twist()
        node.cmd.linear.x = 0.2
        node.dock.call_async(Trigger.Request())
        time.sleep(1.0)
        during_staging = node.measure(1.5)[0]
        while DockRobot.Feedback.CONTROLLING not in node.dock_states:
            time.sleep(0.1)
        during_approach = node.measure(1.5)[0]
        time.sleep(2.5)                                        # docking ends, monitor back on
        after = node.measure(1.5)[0]
        for name, got, exp in (("docking: drive to staging guarded", during_staging, 0.0),
                               ("docking: final approach unguarded", during_approach, 0.2),
                               ("docking: guarded again after docking", after, 0.0)):
            ok = abs(got - exp) < 0.02
            results.append(ok)
            print(f"{'PASS' if ok else 'FAIL'}  {name}: out {got:+.3f}, expected {exp:+.3f}", flush=True)
    else:
        print("SKIP  docking case: /skills/dock missing (start nav_skills.py)", flush=True)

    node.cmd = Twist()
    print(f"{sum(results)}/{len(results)} passed", flush=True)
    rclpy.shutdown()
    sys.exit(0 if all(results) else 1)


if __name__ == "__main__":
    main()
