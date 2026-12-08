"""Publish the two SO-101 leader arms as ROS joint states for the leader/follower relay.

Reads both leaders through LeRobot in degrees (the same units as xlerobot_driver) and publishes
`leader/joint_states` with the driver's joint names (`left_arm_shoulder_pan`, ...): arm joints in
radians, grippers as an opening from 0.0 to 1.0. The leaders must already be calibrated with LeRobot
(ids `<leader_id>_left` / `<leader_id>_right`, e.g. by running `training/teleop_leader.sh` once).
With `mock:=true` it publishes a slow sine wave instead, for testing without hardware.
"""

import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState

MOTORS = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper")
SIDES = ("left", "right")


def leader_to_ros(motor: str, value: float) -> float:
    """Leader degrees (or gripper percent) to ROS radians (or gripper opening 0..1)."""
    if motor == "gripper":
        return min(1.0, max(0.0, value / 100.0))
    return math.radians(value)


class LeaderArmsPublisher(Node):
    def __init__(self) -> None:
        super().__init__("xlerobot_leader_arms")
        self.declare_parameter("left_arm_port", "/dev/leader_left")
        self.declare_parameter("right_arm_port", "/dev/leader_right")
        self.declare_parameter("leader_id", "xlerobot_leader")
        self.declare_parameter("topic", "leader/joint_states")
        self.declare_parameter("publish_rate", 30.0)
        self.declare_parameter("mock", False)

        self._mock = bool(self.get_parameter("mock").value)
        self._names = [f"{side}_arm_{motor}" for side in SIDES for motor in MOTORS]
        self._arms = {}
        self._start = time.monotonic()
        if not self._mock:
            self._connect_arms()

        topic = str(self.get_parameter("topic").value)
        self._publisher = self.create_publisher(JointState, topic, qos_profile_sensor_data)
        rate = float(self.get_parameter("publish_rate").value)
        self.create_timer(1.0 / rate, self._publish)
        self.get_logger().info(
            f"Publishing {'mock ' if self._mock else ''}leader joint states on '{topic}' at {rate:.0f} Hz"
        )

    def _connect_arms(self) -> None:
        # Imported here so mock mode works without LeRobot installed.
        from lerobot.teleoperators.so_leader import SOLeader, SOLeaderTeleopConfig

        leader_id = str(self.get_parameter("leader_id").value)
        for side in SIDES:
            config = SOLeaderTeleopConfig(
                id=f"{leader_id}_{side}",
                port=str(self.get_parameter(f"{side}_arm_port").value),
                use_degrees=True,
            )
            arm = SOLeader(config)
            if not arm.calibration:   # loaded from file; is_calibrated reads bus (LeRobot 0.7), not connected yet
                self.get_logger().warning(
                    f"Leader '{config.id}' has no calibration file. Calibrate it with LeRobot first "
                    "(e.g. run training/teleop_leader.sh once)."
                )
            arm.connect(calibrate=False)  # never prompt for input inside a ROS launch
            self._arms[side] = arm

    def _publish(self) -> None:
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(self._names)
        if self._mock:
            t = time.monotonic() - self._start
            positions = []
            for side in SIDES:
                for i, motor in enumerate(MOTORS):
                    if motor == "gripper":
                        positions.append(0.5 + 0.4 * math.sin(0.5 * t))
                    else:
                        positions.append(0.3 * math.sin(0.5 * t + i))
            msg.position = positions
        else:
            positions = []
            for side in SIDES:
                action = self._arms[side].get_action()
                positions += [leader_to_ros(m, float(action[f"{m}.pos"])) for m in MOTORS]
            msg.position = positions
        self._publisher.publish(msg)

    def close(self) -> None:
        for arm in self._arms.values():
            if arm.is_connected:
                arm.disconnect()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = LeaderArmsPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
