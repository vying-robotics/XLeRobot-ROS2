#!/usr/bin/env python3
"""Safety layer 1 on robot: log each collision-monitor event and time each stop.

    python3 test/safety_robot_log.py               # while robot.launch.py (safety:=true) and lidar.launch.py run
For every change of /collision_monitor_state (nothing -> slowdown -> stop), prints time, zone,
    and wheel speed (/odom).
For every stop:
    - speed when the stop was ordered;
    - time until the wheels stand still (|v| < 0.01 m/s, measured from /odom);
    - distance travelled after the order.
Measure final gap to the obstacle with a tape. Ctrl-C prints a summary of all stops.
"""
import math
import time

from nav2_msgs.msg import CollisionMonitorState
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node

NAMES = {0: "clear", 1: "STOP", 2: "slowdown", 3: "approach", 4: "limit"}


class SafetyLog(Node):
    def __init__(self):
        super().__init__("safety_robot_log")
        self.state = None
        self.speed = 0.0
        self.pos = (0.0, 0.0)
        self.stop = None        # (time ordered, position, speed) of the stop being timed
        self.stops = []         # (speed at order, seconds to standstill, meters after order)
        self.t0 = time.monotonic()
        self.create_subscription(CollisionMonitorState, "collision_monitor_state", self.on_state, 10)
        self.create_subscription(Odometry, "odom", self.on_odom, 20)
        self.get_logger().info("logging collision monitor events (Ctrl-C for the summary)")

    def on_state(self, msg):
        if msg.action_type == self.state:
            return
        self.state = msg.action_type
        name = NAMES.get(msg.action_type, str(msg.action_type))
        elapsed = time.monotonic() - self.t0
        print(f"{elapsed:7.2f} s  {name:9s} {msg.polygon_name or '':6s}  wheels {self.speed:+.3f} m/s", flush=True)
        if msg.action_type == CollisionMonitorState.STOP and abs(self.speed) > 0.01:
            self.stop = (time.monotonic(), self.pos, self.speed)

    def on_odom(self, msg):
        self.speed = msg.twist.twist.linear.x
        self.pos = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        if self.stop and abs(self.speed) < 0.01:
            t, p, v = self.stop
            seconds, metres = time.monotonic() - t, math.dist(p, self.pos)
            self.stops.append((v, seconds, metres))
            print(f"          standstill {seconds:.2f} s after the stop order, {100 * metres:.1f} cm travelled "
                  f"(was {v:+.3f} m/s)", flush=True)
            self.stop = None

    def summary(self):
        if not self.stops:
            print("no timed stops")
            return
        for i, (v, s, m) in enumerate(self.stops, 1):
            print(f"stop {i}: from {v:+.3f} m/s, standstill after {s:.2f} s, {100 * m:.1f} cm")
        print(f"median: {sorted(s for _, s, _ in self.stops)[len(self.stops) // 2]:.2f} s, "
              f"{100 * sorted(m for _, _, m in self.stops)[len(self.stops) // 2]:.1f} cm after the order")


def main():
    rclpy.init()
    node = SafetyLog()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.summary()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
