"""xlerobot_ros robot against the real driver node on mock hardware (needs rclpy and LeRobot in one Python)"""
import threading
import time
import unittest

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter

from xlerobot_driver.driver_node import XLeRobotDriver
from xlerobot_policy.xlerobot_ros import XLeRobotROS, XLeRobotROSConfig

# xlerobot_2wheels features with use_head=false (its _state_ft), same order
EXPECTED = [f"{side}_arm_{j}.pos" for side in ("left", "right")
            for j in ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper")] + ["x.vel", "theta.vel"]


class XLeRobotROSTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.driver = XLeRobotDriver(parameter_overrides=[
            Parameter("mock_hardware", value=True), Parameter("write_joints_on_arrival", value=True),
            Parameter("state_publish_rate", value=30.0)])
        cls.executor = SingleThreadedExecutor()
        cls.executor.add_node(cls.driver)
        cls.spin = threading.Thread(target=cls.executor.spin, daemon=True)
        cls.spin.start()
        cls.robot = XLeRobotROS(XLeRobotROSConfig())
        cls.robot.connect()

    @classmethod
    def tearDownClass(cls):
        cls.robot.disconnect()
        cls.executor.shutdown()
        cls.driver.close()
        cls.driver.destroy_node()
        rclpy.shutdown()

    def test_features_match_xlerobot_2wheels(self):
        self.assertEqual(list(self.robot.action_features), EXPECTED)
        self.assertEqual(list(self.robot.observation_features), EXPECTED)
        self.assertEqual(self.robot.robot_type, "xlerobot_2wheels")

    def test_action_reaches_driver_and_comes_back(self):
        obs = self.robot.get_observation()
        target = {k: v for k, v in obs.items() if k.endswith(".pos")}
        target["right_arm_elbow_flex.pos"] += 10.0   # inside the driver's 15 deg step bound
        target["left_arm_gripper.pos"] += 10.0   # the step bound covers grippers too
        t0 = time.monotonic()
        self.robot.send_action({**target, "x.vel": 0.2, "theta.vel": 30.0})
        while time.monotonic() - t0 < 1.0:
            obs = self.robot.get_observation()
            if abs(obs["right_arm_elbow_flex.pos"] - target["right_arm_elbow_flex.pos"]) < 1e-6:
                break
            time.sleep(0.005)
        print(f"command -> joint state back in {1000 * (time.monotonic() - t0):.0f} ms (30 Hz state publishing)")
        self.assertAlmostEqual(obs["right_arm_elbow_flex.pos"], target["right_arm_elbow_flex.pos"], places=6)
        self.assertAlmostEqual(obs["left_arm_gripper.pos"], target["left_arm_gripper.pos"], places=6)
        self.assertEqual(self.driver._robot.get_observation()["x.vel"], 0.0)   # base never driven from the policy

    def test_step_bound_applies(self):
        obs = self.robot.get_observation()
        target = {k: v for k, v in obs.items() if k.endswith(".pos")}
        start = target["left_arm_shoulder_pan.pos"]
        self.robot.send_action({**target, "left_arm_shoulder_pan.pos": start + 40.0})
        time.sleep(0.2)
        self.assertAlmostEqual(self.robot.get_observation()["left_arm_shoulder_pan.pos"], start + 15.0, places=6)


if __name__ == "__main__":
    unittest.main()
