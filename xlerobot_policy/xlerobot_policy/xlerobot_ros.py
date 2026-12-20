"""LeRobot robot `xlerobot_ros`: XLeRobot's arms through ROS driver (xlerobot_driver), cameras read directly.

xlerobot_driver stays the only owner of servo buses (docs/skill_runner.md):
    observation: latest /joint_states (arm joints, driver units: degrees, gripper percent) + /base_velocity,
        plus the USB cameras through LeRobot's own camera classes, exactly as xlerobot_2wheels reads them
    action: arm targets -> /joint_commands (JointState, ROS units).
        Base velocities are not sent (skills run docked, base stays with twist_mux and Nav2)
    images: while connected, a thread publishes each camera's newest frame as JPEG on
        /<image_topic_prefix>/<camera>/image/compressed at ~image_publish_hz, independent of control loop:
        Foxglove shows cameras during skills, while Nav2 drives between skills, and when idle.
        Planner can look()
            (same topics as xlerobot_ui's usb_cams.py, which serves them when LeRobot doesn't hold cameras)
Features and robot_type match xlerobot_2wheels (use_head=false), so recorded episodes merge with earlier datasets
Run xlerobot_driver with write_joints_on_arrival:=true (no timer between command and bus write)

Importing this module registers robot type: RobotConfig `--robot.type=xlerobot_ros`
"""
from dataclasses import dataclass, field
from functools import cached_property
from math import degrees
import threading
import time
from typing import Any

from geometry_msgs.msg import TwistStamped
from lerobot.cameras import CameraConfig
from lerobot.cameras.utils import make_cameras_from_configs
from lerobot.robots import Robot, RobotConfig
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, JointState
from xlerobot_driver.conversions import (
    ARM_JOINTS,
    GRIPPER_JOINTS,
    hardware_to_ros_position,
    ros_to_hardware_position,
)
from xlerobot_policy.step_limit import limit_steps

BASE_KEYS = ("x.vel", "theta.vel")


@RobotConfig.register_subclass("xlerobot_ros")
@dataclass(kw_only=True)
class XLeRobotROSConfig(RobotConfig):
    cameras: dict[str, CameraConfig] = field(default_factory=dict)
    joint_states_topic: str = "joint_states"
    joint_command_topic: str = "joint_commands"
    base_velocity_topic: str = "base_velocity"
    state_timeout_s: float = 0.5       # observation refused when driver's joint states are older (driver stopped)
    connect_timeout_s: float = 10.0    # wait this long for first joint state
    publish_images: bool = True        # republish camera frames as JPEG for Foxglove / look()
    image_topic_prefix: str = "cams"
    image_publish_hz: float = 5.0
    image_jpeg_quality: int = 70
    # Cap on each arm joint's change from previous command, degrees (grippers exempt); None: off.
    #   Smooths seams between served chunks (step_limit.py); driver's own 15 deg bound stays.
    max_command_step_deg: float | None = None
    # Previous command older than this (between runs, after a hold): cap starts from the measured position
    command_reference_timeout_s: float = 0.5


class XLeRobotROS(Robot):
    config_class = XLeRobotROSConfig
    name = "xlerobot_ros"
    # Waiting between predictions: driver keeps the arms at their last target, base isn't driven from here
    supports_command_hold = True

    def __init__(self, config: XLeRobotROSConfig):
        super().__init__(config)
        self.config = config
        self.robot_type = "xlerobot_2wheels"   # recorded as xlerobot_2wheels: same features, datasets merge
        self.cameras = make_cameras_from_configs(config.cameras)
        self._node: Node | None = None
        self._executor: SingleThreadedExecutor | None = None
        self._spin: threading.Thread | None = None
        self._lock = threading.Lock()
        self._positions: dict[str, float] = {}
        self._positions_time = 0.0
        self._base = dict.fromkeys(BASE_KEYS, 0.0)
        self._owns_rclpy = False
        self._image_pubs: dict[str, Any] = {}
        self._image_thread: threading.Thread | None = None
        self._image_stop = threading.Event()
        self._last_command: dict[str, float] = {}           # "<joint>.pos" -> driver units, after step cap
        self._last_command_time = 0.0

    @cached_property
    def observation_features(self) -> dict[str, type | tuple]:
        cams = {k: (c.height, c.width, 3) for k, c in self.config.cameras.items()}
        return {**dict.fromkeys([f"{j}.pos" for j in ARM_JOINTS] + list(BASE_KEYS), float), **cams}

    @cached_property
    def action_features(self) -> dict[str, type]:
        return dict.fromkeys([f"{j}.pos" for j in ARM_JOINTS] + list(BASE_KEYS), float)

    @property
    def is_connected(self) -> bool:
        return self._node is not None and all(c.is_connected for c in self.cameras.values())

    @property
    def is_calibrated(self) -> bool:
        return True   # driver owns calibration

    def calibrate(self) -> None:
        pass

    def configure(self) -> None:
        pass

    def connect(self, calibrate: bool = True) -> None:
        del calibrate
        if not rclpy.ok():
            rclpy.init()
            self._owns_rclpy = True
        self._node = rclpy.create_node("xlerobot_ros_robot")
        self._node.create_subscription(JointState, self.config.joint_states_topic, self._on_joint_states,
                                       qos_profile_sensor_data)
        self._node.create_subscription(TwistStamped, self.config.base_velocity_topic, self._on_base_velocity,
                                       qos_profile_sensor_data)
        self._commands = self._node.create_publisher(JointState, self.config.joint_command_topic, 10)
        if self.config.publish_images and self.cameras:
            self._image_pubs = {name: self._node.create_publisher(
                CompressedImage, f"{self.config.image_topic_prefix}/{name}/image/compressed", 1)
                for name in self.cameras}
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self._node)
        self._spin = threading.Thread(target=self._executor.spin, daemon=True)
        self._spin.start()

        deadline = time.monotonic() + self.config.connect_timeout_s
        while not self._has_all_joints():
            if time.monotonic() > deadline:
                self.disconnect()
                raise TimeoutError(f"no {self.config.joint_states_topic} with all arm joints from the driver "
                                   f"within {self.config.connect_timeout_s:.0f} s (driver running?)")
            time.sleep(0.02)
        for cam in self.cameras.values():
            cam.connect()
        if self._image_pubs:
            self._image_stop.clear()
            self._image_thread = threading.Thread(target=self._publish_images, daemon=True)
            self._image_thread.start()

    def _has_all_joints(self) -> bool:
        with self._lock:
            return all(f"{j}.pos" in self._positions for j in ARM_JOINTS)

    def _on_joint_states(self, msg: JointState) -> None:
        values = {f"{n}.pos": ros_to_hardware_position(n, p) for n, p in zip(msg.name, msg.position) if n in ARM_JOINTS}
        if not values:
            return   # other joint names on the topic (ros2_control's URDF names): not driver's state, not fresh
        with self._lock:
            self._positions.update(values)
            self._positions_time = time.monotonic()

    def _on_base_velocity(self, msg: TwistStamped) -> None:
        with self._lock:   # driver publishes theta in rad/s; LeRobot features use deg/s
            self._base = {"x.vel": msg.twist.linear.x, "theta.vel": degrees(msg.twist.angular.z)}

    def get_observation(self) -> dict[str, Any]:
        if self._node is None:
            raise ConnectionError(f"{self} is not connected")
        with self._lock:
            age = time.monotonic() - self._positions_time
            obs: dict[str, Any] = {**self._positions, **self._base}
        if age > self.config.state_timeout_s:
            raise TimeoutError(f"joint states {age:.2f} s old (driver stopped?)")
        for key, cam in self.cameras.items():
            obs[key] = cam.async_read()
        return obs

    def _publish_images(self) -> None:
        """Newest frame of each camera as JPEG every 1 / image_publish_hz s, in its own thread (not control loop).

        read_latest() peeks without taking frame:
            async_read() here consumed the new-frame event control loop's
            async_read() waits on, so about half its cycles waited a frame more (loop 17-20 Hz instead of 30).
        """
        import cv2  # LeRobot's camera dependency
        period = 1.0 / self.config.image_publish_hz
        while not self._image_stop.wait(period):
            node = self._node
            if node is None:
                continue
            stamp = node.get_clock().now().to_msg()
            for name, pub in self._image_pubs.items():   # LeRobot cameras deliver RGB; read_latest is thread-safe
                try:
                    frame = self.cameras[name].read_latest(max_age_ms=500)
                except (TimeoutError, RuntimeError, ConnectionError):   # camera hiccup: skip this frame, keep going
                    continue
                ok, jpg = cv2.imencode(".jpg", cv2.cvtColor(frame, cv2.COLOR_RGB2BGR),
                                       [cv2.IMWRITE_JPEG_QUALITY, self.config.image_jpeg_quality])
                if ok:
                    msg = CompressedImage(format="jpeg", data=jpg.tobytes())
                    msg.header.stamp, msg.header.frame_id = stamp, f"{name}_camera"
                    pub.publish(msg)

    def send_action(self, action: dict[str, Any]) -> dict[str, Any]:
        if self._node is None:
            raise ConnectionError(f"{self} is not connected")
        targets = {f"{j}.pos": float(action[f"{j}.pos"]) for j in ARM_JOINTS if f"{j}.pos" in action}
        if self.config.max_command_step_deg:
            now = time.monotonic()
            with self._lock:
                fresh = now - self._last_command_time <= self.config.command_reference_timeout_s
                reference = dict(self._last_command if fresh else self._positions)
            targets = limit_steps(targets, reference, self.config.max_command_step_deg,
                                  exempt=frozenset(f"{j}.pos" for j in GRIPPER_JOINTS))
            with self._lock:
                self._last_command, self._last_command_time = {**self._last_command, **targets}, now
        msg = JointState()
        msg.header.stamp = self._node.get_clock().now().to_msg()
        for key, value in targets.items():
            joint = key[:-len(".pos")]
            msg.name.append(joint)
            msg.position.append(hardware_to_ros_position(joint, value))
        self._commands.publish(msg)   # driver bounds each step (max_relative_target_degrees) and writes on arrival
        return {**targets, **dict.fromkeys(BASE_KEYS, 0.0)}   # recorded actions: what was sent

    def hold(self) -> None:
        pass   # driver keeps arms at their last target

    def disconnect(self) -> None:
        self._image_stop.set()
        if self._image_thread is not None:
            self._image_thread.join(timeout=2.0)
            self._image_thread = None
        self._image_pubs = {}
        for cam in self.cameras.values():
            if cam.is_connected:
                cam.disconnect()
        if self._executor is not None:
            self._executor.shutdown()
        if self._node is not None:
            self._node.destroy_node()
        self._node = self._executor = None
        if self._spin is not None:
            self._spin.join(timeout=2.0)
        if self._owns_rclpy and rclpy.ok():
            rclpy.shutdown()
