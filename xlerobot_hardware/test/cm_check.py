"""Checks for cm_smoke.sh: controllers active, /joint_states from the fake servos, arm command reaches the buses.

    python3 cm_check.py   (with real_hardware.launch.py running on fake buses)
"""
import sys
import time

from controller_manager_msgs.srv import ListControllers
from geometry_msgs.msg import TwistStamped
import rclpy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

ARMS = [f"{j}_{c}" for c in "LR" for j in ("Rotation", "Pitch", "Elbow", "Wrist_Pitch", "Wrist_Roll", "Jaw")]
CONTROLLERS = {"joint_state_broadcaster", "arms_controller", "diff_drive_controller"}


def wait_for(node, check, timeout, what):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
        if check():
            return
    sys.exit(f"FAIL: {what} within {timeout:.0f} s")


def main():
    rclpy.init()
    node = rclpy.create_node("cm_check")
    latest = {}
    node.create_subscription(JointState, "joint_states", lambda m: latest.update(zip(m.name, m.position)), 10)

    client = node.create_client(ListControllers, "controller_manager/list_controllers")
    active = set()

    def controllers_active():
        if not client.service_is_ready():
            return False
        future = client.call_async(ListControllers.Request())
        rclpy.spin_until_future_complete(node, future, timeout_sec=1.0)
        if future.result() is not None:
            active.clear()
            active.update(c.name for c in future.result().controller if c.state == "active")
        return CONTROLLERS <= active

    wait_for(node, controllers_active, 30, f"controllers {sorted(CONTROLLERS)} active (active: {sorted(active)})")
    print("controllers active:", sorted(active))
    wait_for(node, lambda: all(j in latest for j in ARMS + ["left_wheel_joint", "right_wheel_joint"]), 10,
             "/joint_states with all 14 joints")
    start = [latest[j] for j in ARMS]
    print("joint states:", ", ".join(f"{j} {latest[j]:+.3f}" for j in ARMS[:3]), "...")

    # Arms: Elbow_R +0.05 rad, everything else held where it is
    target = list(start)
    k = ARMS.index("Elbow_R")
    target[k] += 0.05
    pub = node.create_publisher(Float64MultiArray, "arms_controller/commands", 10)
    end = time.monotonic() + 10
    while time.monotonic() < end and abs(latest["Elbow_R"] - target[k]) > 0.01:
        pub.publish(Float64MultiArray(data=target))
        rclpy.spin_once(node, timeout_sec=0.05)
    if abs(latest["Elbow_R"] - target[k]) > 0.01:
        sys.exit(f"FAIL: Elbow_R at {latest['Elbow_R']:+.4f}, commanded {target[k]:+.4f}")
    moved = [j for j, s in zip(ARMS, start) if j != "Elbow_R" and abs(latest[j] - s) > 0.01]
    if moved:
        sys.exit(f"FAIL: joints moved without a command: {moved}")
    print(f"Elbow_R {start[k]:+.4f} -> {latest['Elbow_R']:+.4f} (commanded {target[k]:+.4f}); others held")

    # Base: forward 0.1 m/s -> both wheels turn forward (left motor mirrored on the bus, not in the joint)
    cmd = node.create_publisher(TwistStamped, "diff_drive_controller/cmd_vel", 10)
    wheels = {}
    node.create_subscription(JointState, "joint_states", lambda m: wheels.update(zip(m.name, m.velocity)), 10)
    end = time.monotonic() + 5
    while time.monotonic() < end and not (wheels.get("left_wheel_joint", 0) > 1.0
                                          and wheels.get("right_wheel_joint", 0) > 1.0):
        msg = TwistStamped()
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.twist.linear.x = 0.1
        cmd.publish(msg)
        rclpy.spin_once(node, timeout_sec=0.05)
    left, right = wheels.get("left_wheel_joint", 0.0), wheels.get("right_wheel_joint", 0.0)
    if not (left > 1.0 and right > 1.0):
        sys.exit(f"FAIL: wheel speeds {left:+.2f} / {right:+.2f} rad/s for 0.1 m/s forward (expected ~1.6 each)")
    print(f"base 0.1 m/s forward: wheels {left:+.2f} / {right:+.2f} rad/s (0.1 / 0.062 = 1.61)")
    print("PASS")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
