"""Step 1 reference: joint angles from LeRobot's own bus code (no torque change).
Read through Python chain the plugin is tested against (LeRobot _normalize -> xlerobot_driver -> twin_bridge),
written to /tmp/ros2_control_reference.json.

read_compare.sh runs it; by hand, from repo root:
    PYTHONPATH=xlerobot_hardware/scripts python3 xlerobot_hardware/test/robot/read_reference.py
Calibration from HF_LEROBOT_HOME / HF_HOME like LeRobot. Nothing else may hold servo buses.
"""
import json
import os
from pathlib import Path
import types

from lerobot.motors.motors_bus import (
    Motor,
    MotorCalibration,
    MotorNormMode,
    SerialMotorsBus,
)
from twin_bridge import TwinBridge
from xlerobot_driver.conversions import hardware_to_ros_position
import yaml

URDF = ["Rotation", "Pitch", "Elbow", "Wrist_Pitch", "Wrist_Roll", "Jaw"]
ARM = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
PORTS = {"left": "/dev/xlerobot_left", "right": "/dev/xlerobot_right"}
home = os.environ.get("HF_LEROBOT_HOME") or os.path.join(os.environ.get("HF_HOME", "~/.cache/huggingface"), "lerobot")
with open(os.path.expanduser(os.path.join(home, "calibration/robots/xlerobot_2wheels/xlerobot.json"))) as f:
    calibration = json.load(f)
with open(Path(__file__).resolve().parents[2] / "config" / "twin_bridge.yaml") as f:
    jm = yaml.safe_load(f)["twin_bridge"]["ros__parameters"]
twin = types.SimpleNamespace(_joints=[f"{u}_{c}" for c in "LR" for u in URDF], _signs=jm["signs"],
                             _offsets=jm["offsets"], _closed=jm["gripper_closed"], _open=jm["gripper_open"])
out = {}
for k, (side, chain) in enumerate((("left", "L"), ("right", "R"))):
    names = [f"{side}_arm_{m}" for m in ARM]
    motors = {n: Motor(calibration[n]["id"], "sts3215",
                       MotorNormMode.RANGE_0_100 if n.endswith("gripper") else MotorNormMode.DEGREES) for n in names}
    bus = SerialMotorsBus(PORTS[side], motors, {n: MotorCalibration(**calibration[n]) for n in names})
    bus.connect(handshake=False)
    try:
        raw = bus.sync_read("Present_Position", normalize=False)
        norm = bus._normalize({motors[n].id: raw[n] for n in names})
    finally:
        bus.disconnect(disable_torque=False)
    for i, n in enumerate(names):
        out[f"{URDF[i]}_{chain}"] = TwinBridge.to_twin(twin, 6 * k + i, hardware_to_ros_position(n, norm[motors[n].id]))
with open("/tmp/ros2_control_reference.json", "w") as f:
    json.dump(out, f, indent=1)
print(f"reference: {len(out)} joints read")
