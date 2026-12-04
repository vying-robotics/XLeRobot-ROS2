"""Driver node on mock hardware: arm commands written on arrival vs on command timer"""
from math import isclose, radians
import unittest

import rclpy
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState

from xlerobot_driver.driver_node import XLeRobotDriver


def make_driver(on_arrival: bool) -> XLeRobotDriver:
    # command and state timers slowed right down, so only the callback can move mock arm
    return XLeRobotDriver(parameter_overrides=[
        Parameter("mock_hardware", value=True),
        Parameter("write_joints_on_arrival", value=on_arrival),
        Parameter("command_rate", value=0.01),
        Parameter("state_publish_rate", value=0.01),
    ])


class WriteOnArrivalTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def send_and_spin(self, on_arrival: bool) -> float:
        driver = make_driver(on_arrival)
        sender = rclpy.create_node("test_sender")
        pub = sender.create_publisher(JointState, "joint_commands", 10)
        try:
            for _ in range(50):   # wait for discovery
                if pub.get_subscription_count():
                    break
                rclpy.spin_once(driver, timeout_sec=0.02)
            msg = JointState()
            msg.name, msg.position = ["left_arm_elbow_flex"], [radians(10.0)]
            pub.publish(msg)
            for _ in range(20):
                rclpy.spin_once(driver, timeout_sec=0.02)
            return driver._robot.get_observation()["left_arm_elbow_flex.pos"]
        finally:
            driver.close()
            driver.destroy_node()
            sender.destroy_node()

    def test_written_on_arrival(self):
        self.assertTrue(isclose(self.send_and_spin(True), 10.0, abs_tol=1e-6))

    def test_default_waits_for_timer(self):
        self.assertEqual(self.send_and_spin(False), 0.0)


if __name__ == "__main__":
    unittest.main()
