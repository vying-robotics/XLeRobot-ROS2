#!/usr/bin/env python3
"""Safety layer 2 check without hardware: people_guard.py + collision monitor's people zones, on fake ZED detections.

Run it with (Jazzy dev container and ros-jazzy-zed-msgs):
    ros2 launch xlerobot_navigation robot.launch.py mock_hardware:=true people:=true
    python3 test/people_check.py
It publishes:
    a clear /scan_filtered (lidar zones see nothing);
    zed_msgs/ObjectsStamped on both ZEDs' obj_det/objects at 15 Hz,
        with objects each case wants (base_footprint, or zed_front_camera_link to check TF path);
    teleop on cmd_vel_ui (twist_mux), 0.2 m/s forward;
    a fake skills/stop_skill (counts calls).
It reads the monitor's output on cmd_vel and people_guard's safety/people. PASS / FAIL per case; exit 1 if any fails.
"""
import math
import sys
import threading
import time

from geometry_msgs.msg import Twist
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger
from zed_msgs.msg import Object, ObjectsStamped

TOPICS = {"front": "/zed_front/zed_node/obj_det/objects", "rear": "/zed_rear/zed_node/obj_det/objects"}


class PeopleCheck(Node):
    def __init__(self):
        super().__init__("people_check")
        cb = ReentrantCallbackGroup()
        self.objects = {"front": [], "rear": []}          # camera -> [(label, confidence, x, y, frame)]
        self.silent: set[str] = set()
        self.cmd = Twist()
        self.out: list[tuple[float, float]] = []          # (time, linear.x) on cmd_vel
        self.status, self.stop_calls = "", 0
        self.scan_pub = self.create_publisher(LaserScan, "scan_filtered", 10)
        self.obj_pubs = {cam: self.create_publisher(ObjectsStamped, topic, 10) for cam, topic in TOPICS.items()}
        self.cmd_pub = self.create_publisher(Twist, "cmd_vel_ui", 10)

        self.create_subscription(Twist, "cmd_vel", lambda m: self.out.append((time.monotonic(), m.linear.x)), 10,
                                 callback_group=cb)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, "safety/people", lambda m: setattr(self, "status", m.data), latched,
                                 callback_group=cb)
        self.create_service(Trigger, "skills/stop_skill", self.on_stop, callback_group=cb)
        self.create_timer(1 / 15, self.tick, callback_group=cb)

    def on_stop(self, request, response):
        self.stop_calls += 1
        response.success, response.message = True, "stopped (fake)"
        return response

    def tick(self):
        now = self.get_clock().now().to_msg()
        scan = LaserScan()
        scan.header.stamp, scan.header.frame_id = now, "base_footprint"
        scan.angle_min, scan.angle_max, scan.angle_increment = -math.pi, math.pi, 2 * math.pi / 720
        scan.range_min, scan.range_max, scan.ranges = 0.05, 12.0, [math.inf] * 720
        self.scan_pub.publish(scan)

        for cam, pub in self.obj_pubs.items():
            if cam in self.silent:
                continue
            for frame in {o[4] for o in self.objects[cam]} or {"base_footprint"}:
                msg = ObjectsStamped()
                msg.header.stamp, msg.header.frame_id = now, frame
                for label, conf, x, y, f in self.objects[cam]:
                    if f == frame:
                        obj = Object()
                        obj.label, obj.confidence, obj.position = label, conf, [x, y, 0.0]
                        msg.objects.append(obj)
                pub.publish(msg)
        self.cmd_pub.publish(self.cmd)

    def measure(self, seconds=2.0):
        """Median linear.x on cmd_vel over the last second of `seconds`."""
        time.sleep(seconds)
        now = time.monotonic()
        recent = sorted(v for t, v in self.out if now - t < 1.0)
        return recent[len(recent) // 2] if recent else 0.0


def main():
    rclpy.init()
    node = PeopleCheck()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    node.cmd.linear.x = 0.2
    results = []

    def case(name, front=(), rear=(), silent=(), expect=0.2, status=None, seconds=2.0):
        node.objects = {"front": list(front), "rear": list(rear)}
        node.silent = set(silent)
        got = node.measure(seconds)
        ok = abs(got - expect) < 0.02 and (status is None or node.status.startswith(status))
        results.append(ok)
        print(f"{'PASS' if ok else 'FAIL'}  {name}: out {got:+.3f} (expected {expect:+.3f}), status '{node.status}'",
              flush=True)

    def person(x, y, conf=80.0, label="Person", frame="base_footprint"):
        return (label, conf, x, y, frame)

    time.sleep(4.0)   # people_guard, monitor and TF up
    case("no one around", expect=0.2, status="clear")
    case("person 3 m ahead", front=[person(3.07, 0.0)], expect=0.2, status="clear")
    case("person 1.2 m ahead: slow", front=[person(1.27, 0.0)], expect=0.06, status="slow: person 1.2 m front")
    calls = node.stop_calls
    case("person 0.5 m ahead: stop", front=[person(0.57, 0.0)], expect=0.0, status="stop: person 0.5 m front")
    ok = node.stop_calls == calls + 1
    results.append(ok)
    print(f"{'PASS' if ok else 'FAIL'}  arm skill stopped once on entering 0.8 m: {node.stop_calls - calls} call(s)",
          flush=True)
    
    case("person 0.5 m behind, driving forward: stop (zones all round)", rear=[person(-0.81, 0.0)], expect=0.0,
         status="stop: person 0.5 m rear")
    case("animal 1.0 m to the left: slow", front=[person(0.0, 1.29, label="Animal")], expect=0.06,
         status="slow: animal 1.0 m left")
    case("bag 0.5 m ahead: ignored", front=[person(0.57, 0.0, label="Bag")], expect=0.2, status="clear")
    case("person at confidence 30 %: ignored", front=[person(0.57, 0.0, conf=30.0)], expect=0.2, status="clear")
    case("rear ZED silent: base held (fail-safe)", silent=["rear"], expect=0.0, status="stop: detection silent",
         seconds=3.0)
    case("rear ZED back", expect=0.2, status="clear", seconds=3.0)
    case("person 0.5 m ahead of the front ZED (its own frame, through TF): stop",
         front=[person(0.5, 0.0, frame="zed_front_camera_link")], expect=0.0, status="stop: person")
    case("everyone gone", expect=0.2, status="clear")

    node.cmd = Twist()
    print(f"{sum(results)}/{len(results)} passed", flush=True)
    rclpy.shutdown()
    sys.exit(0 if all(results) else 1)


if __name__ == "__main__":
    main()
