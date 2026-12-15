"""xlerobot_ros robot against real driver node on mock hardware (needs rclpy and LeRobot in one Python)."""
import threading
import time
import unittest

import cv2
import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from sensor_msgs.msg import CompressedImage
from xlerobot_driver.driver_node import XLeRobotDriver
from xlerobot_policy.xlerobot_ros import XLeRobotROS, XLeRobotROSConfig

# xlerobot_2wheels features with use_head=false (its _state_ft), same order
EXPECTED = [f"{side}_arm_{j}.pos" for side in ("left", "right")
            for j in ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper")]
EXPECTED += ["x.vel", "theta.vel"]


class FakeCamera:
    """Stands in for a LeRobot camera: RGB frames with a red left half."""

    def __init__(self):
        self.is_connected = False
        self.frame = np.zeros((480, 640, 3), np.uint8)
        self.frame[:, :320, 0] = 255

    def connect(self):
        self.is_connected = True

    def async_read(self):
        return self.frame

    def disconnect(self):
        self.is_connected = False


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

    def test_command_step_cap_ramps_arm_joints_not_grippers(self):
        robot = XLeRobotROS(XLeRobotROSConfig(max_command_step_deg=8.0))
        robot.cameras = {}
        robot.connect()
        try:
            obs = robot.get_observation()
            target = {k: v for k, v in obs.items() if k.endswith(".pos")}
            start, grip = target["right_arm_elbow_flex.pos"], target["right_arm_gripper.pos"]
            want = {**target, "right_arm_elbow_flex.pos": start + 30.0, "right_arm_gripper.pos": grip + 12.0}
            sent = [robot.send_action(want) for _ in range(5)]
            steps = [round(s["right_arm_elbow_flex.pos"] - start, 6) for s in sent]
            self.assertEqual(steps, [8.0, 16.0, 24.0, 30.0, 30.0])
            self.assertAlmostEqual(sent[0]["right_arm_gripper.pos"], grip + 12.0, places=6)   # grippers not capped
            time.sleep(0.7)                               # previous command stale: cap starts from measured pose
            back = robot.send_action(target)
            measured = robot.get_observation()["right_arm_elbow_flex.pos"]
            self.assertAlmostEqual(back["right_arm_elbow_flex.pos"], measured - 8.0, delta=0.5)
        finally:
            robot.disconnect()

    def test_camera_frames_republished_for_foxglove(self):
        """Camera frames go out as JPEG on cams/<name>/image/compressed at ~5 Hz.

        Colours intact, with or without a policy loop."""
        robot = XLeRobotROS(XLeRobotROSConfig(image_publish_hz=5.0))
        robot.cameras = {"head": FakeCamera()}
        robot.connect()
        got = []
        listener = rclpy.create_node("image_listener")
        listener.create_subscription(CompressedImage, "cams/head/image/compressed", got.append, 10)
        ex = SingleThreadedExecutor()
        ex.add_node(listener)
        t0 = time.monotonic()
        while time.monotonic() - t0 < 1.2:   # no get_observation: idle, as while Nav2 drives between skills
            ex.spin_once(timeout_sec=0.03)
        for _ in range(10):
            ex.spin_once(timeout_sec=0.05)
        robot.disconnect()
        listener.destroy_node()
        self.assertGreaterEqual(len(got), 3)
        self.assertLessEqual(len(got), 8)   # ~5 Hz, not every frame
        img = cv2.imdecode(np.frombuffer(bytes(got[-1].data), np.uint8), cv2.IMREAD_COLOR)
        self.assertEqual(img.shape, (480, 640, 3))
        self.assertGreater(img[240, 100, 2], 200)   # red stays red: RGB -> BGR before encoding
        self.assertLess(img[240, 500, 2], 50)
        self.assertEqual(got[-1].header.frame_id, "head_camera")


if __name__ == "__main__":
    unittest.main()
