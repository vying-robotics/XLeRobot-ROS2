"""Checks for ros2_control_default_smoke.sh: robot.launch.py's default servo path (ros2_control) on fake buses.

    python3 ros2_control_default_check.py   (with robot.launch.py safety:=false running on fake buses)

Controllers active;
    a teleop command on cmd_vel_ui goes through twist_mux and the stamper onto /diff_drive_controller/cmd_vel;
    /odom (diff_drive_controller, remapped) moves forward;
    driver's topics the skill runner reads (twin_bridge: driver-named /joint_states, base_velocity) are there.
"""
import sys
import time

from controller_manager_msgs.srv import ListControllers
from geometry_msgs.msg import Twist, TwistStamped, Vector3
from nav_msgs.msg import Odometry
import rclpy
from sensor_msgs.msg import JointState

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
    node = rclpy.create_node("ros2_control_default_check")
    seen = {}
    node.create_subscription(TwistStamped, "/diff_drive_controller/cmd_vel", lambda m: seen.update(stamped=m), 10)
    node.create_subscription(Odometry, "/odom", lambda m: seen.update(odom=m), 10)
    node.create_subscription(JointState, "/joint_states", lambda m: seen.update(states=m), 10)
    node.create_subscription(TwistStamped, "/base_velocity", lambda m: seen.update(base_velocity=m), 10)

    client = node.create_client(ListControllers, "/controller_manager/list_controllers")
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

    wait_for(node, controllers_active, 40, f"controllers {sorted(CONTROLLERS)} active (active: {sorted(active)})")
    print("controllers active:", sorted(active))
    wait_for(node, lambda: "states" in seen and "base_velocity" in seen, 10,
             "driver topics (/joint_states, /base_velocity) from twin_bridge")
    names = list(seen["states"].name)
    print(f"driver topics: /joint_states ({len(names)} joints, e.g. {names[0]}), /base_velocity")

    # Teleop priority input of twist_mux (xlerobot_bringup/config/twist_mux.yaml) -> cmd_vel -> stamper -> controller
    teleop = node.create_publisher(Twist, "cmd_vel_ui", 10)
    end = time.monotonic() + 10
    while time.monotonic() < end:
        teleop.publish(Twist(linear=Vector3(x=0.1)))
        rclpy.spin_once(node, timeout_sec=0.05)
        odom = seen.get("odom")
        if "stamped" in seen and odom is not None and odom.twist.twist.linear.x > 0.08:   # ramping up to 0.1
            break

    if "stamped" not in seen:
        sys.exit("FAIL: nothing on /diff_drive_controller/cmd_vel for a cmd_vel_ui command (twist_mux / stamper)")
    print(f"stamped: /diff_drive_controller/cmd_vel linear.x {seen['stamped'].twist.linear.x:+.2f}, "
          f"frame '{seen['stamped'].header.frame_id}'")

    odom = seen.get("odom")
    if odom is None or odom.twist.twist.linear.x <= 0.03:
        speed = None if odom is None else odom.twist.twist.linear.x
        sys.exit(f"FAIL: /odom forward speed {speed} for 0.1 m/s commanded (expected ~0.1)")
    print(f"/odom: linear.x {odom.twist.twist.linear.x:+.3f} m/s, frame {odom.header.frame_id} -> "
          f"{odom.child_frame_id}")

    print("PASS")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
