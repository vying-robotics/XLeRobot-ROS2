"""Expected unit conversions from Python stack itself, for test_conversions.cpp (test/fixtures/conversions.json).
    LeRobot 0.7 SerialMotorsBus._normalize / _unnormalize on the robot's calibration, xlerobot_driver conversions,
    twin_bridge.to_twin, xlerobot_2wheels wheel functions

    Run where LeRobot 0.7.0 (Jetson's) and rclpy share a Python: xlerobot-ros2:jazzy-dev image,
        plus pyzmq (XLeRobot plugin package imports it).
    twin_bridge, xlerobot_driver, and plugin source on the path:
        pip install --break-system-packages pyzmq
    PYTHONPATH=xlerobot_hardware/scripts:<XLeRobot>/software/src/robots:xlerobot_driver:$PYTHONPATH \
        python3 generate_fixture.py <calibration.json> <twin_bridge.yaml> <out.json>
"""
import json
import math
import sys
import types

from lerobot.motors.motors_bus import (
    Motor,
    MotorCalibration,
    MotorNormMode,
    SerialMotorsBus,
)
from twin_bridge import TwinBridge  # xlerobot_hardware/scripts
from xlerobot_2wheels.xlerobot_2wheels import XLerobot2Wheels
from xlerobot_driver.conversions import (
    hardware_to_ros_position,
    ros_to_hardware_position,
)
import yaml

ARM = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper")
URDF = ("Rotation", "Pitch", "Elbow", "Wrist_Pitch", "Wrist_Roll", "Jaw")


def frange(a, b, step):
    out, x = [], a
    while x <= b:
        out.append(round(x, 6))
        x += step
    return out


def main():
    with open(sys.argv[1]) as f:
        calibration = json.load(f)
    with open(sys.argv[2]) as f:
        jm = yaml.safe_load(f)["twin_bridge"]["ros__parameters"]
    twin = types.SimpleNamespace(_joints=[f"{u}_{c}" for c in "LR" for u in URDF], _signs=jm["signs"],
                                 _offsets=jm["offsets"], _closed=jm["gripper_closed"], _open=jm["gripper_open"])
    cases = {"calibration": calibration, "joint_map": jm, "motors": {}, "wheels": {}}
    for k, (side, chain) in enumerate((("left", "L"), ("right", "R"))):
        names = [f"{side}_arm_{m}" for m in ARM]
        motors = {n: Motor(calibration[n]["id"], "sts3215",
                           MotorNormMode.RANGE_0_100 if n.endswith("gripper") else MotorNormMode.DEGREES)
                  for n in names}
        cal = {n: MotorCalibration(**calibration[n]) for n in names}
        bus = SerialMotorsBus("/dev/null", motors, cal)
        for i, n in enumerate(names):
            c = calibration[n]
            raws = sorted(set(list(range(0, 4096, 13)) + [c["range_min"] - 1, c["range_min"], c["range_max"],
                                                          c["range_max"] + 1, (c["range_min"] + c["range_max"]) // 2]))
            values = frange(-10, 110, 0.73) if n.endswith("gripper") else frange(-185, 185, 1.37)
            norm = [bus._normalize({c["id"]: r})[c["id"]] for r in raws]
            index = 6 * k + i
            # LeRobot value -> driver ROS value -> twin URDF angle (the path the twin is driven by today)
            urdf = [TwinBridge.to_twin(twin, index, hardware_to_ros_position(n, v)) for v in norm]
            cases["motors"][n] = {
                "joint": f"{URDF[i]}_{chain}", "raws": raws, "normalized": norm, "urdf": urdf,
                "values": values, "unnormalized": [bus._unnormalize({c["id"]: v})[c["id"]] for v in values],
                "ros_to_hardware_samples": [[v / 100.0, ros_to_hardware_position(n, v / 100.0)] for v in values]
                if n.endswith("gripper") else []}
    # Wheels: plugin kinematics per body command, then its _body_to_wheel_raw (mirroring, scaling, rounding)
    plugin = types.SimpleNamespace(config=types.SimpleNamespace(wheel_radius=0.062, wheelbase=0.518),
                                   _degps_to_raw=XLerobot2Wheels._degps_to_raw)
    pairs = []
    for x in frange(-0.6, 0.6, 0.05):
        for theta in frange(-180, 180, 22.5):
            r, base = 0.062, 0.518
            left = (x - math.radians(theta) * base / 2) / r          # wheel rad/s, forward positive (before mirroring)
            right = (x + math.radians(theta) * base / 2) / r
            raw = XLerobot2Wheels._body_to_wheel_raw(plugin, x, theta)
            pairs.append([left, right, raw["base_left_wheel"], raw["base_right_wheel"]])
    cases["wheels"]["to_raw"] = pairs
    cases["wheels"]["raw_to_degps"] = [[v, XLerobot2Wheels._raw_to_degps(v)] for v in range(-3000, 3001, 7)]
    with open(sys.argv[3], "w") as f:
        json.dump(cases, f, indent=1)
    arm_cases = sum(len(m["raws"]) + len(m["values"]) for m in cases["motors"].values())
    print(f"{arm_cases} arm cases, {len(pairs)} wheel pairs")


if __name__ == "__main__":
    main()
