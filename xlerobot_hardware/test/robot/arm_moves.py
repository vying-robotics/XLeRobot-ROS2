"""ros2_control robot test step 2: small arm moves through arms_controller (plugin active), from current pose.

Each joint in turn +3 deg (-3 deg if a stop blocks it) and back while the others hold;
one 25 deg wrist-roll step (plugin bounds each write to 15 deg around the last read);
a 5 s hold; back to start pose. Prints tracking per joint.
    cd <repo root> && src/xlerobot_hardware/test/robot/with_plugin.sh src/xlerobot_hardware/test/robot/arm_moves.py
"""
import math
import time

import rclpy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

JOINTS = [f"{j}_{s}" for s in "LR" for j in ("Rotation", "Pitch", "Elbow", "Wrist_Pitch", "Wrist_Roll", "Jaw")]
rclpy.init()
node = rclpy.create_node("rc_arm_moves")
state = {}
node.create_subscription(JointState, "/joint_states", lambda m: state.update(zip(m.name, m.position)), 10)
pub = node.create_publisher(Float64MultiArray, "/arms_controller/commands", 10)


def spin(seconds, target=None):
    """Spin, publishing target (list, URDF order) at 50 Hz if given."""
    end = time.time() + seconds
    while time.time() < end:
        if target is not None:
            pub.publish(Float64MultiArray(data=list(target)))
        rclpy.spin_once(node, timeout_sec=0.02)


def pose():
    return [state[j] for j in JOINTS]


spin(1.0)
q0 = pose()
print("start pose (deg):", " ".join(f"{j}={math.degrees(v):+.1f}" for j, v in zip(JOINTS, q0)))
spin(1.0, q0)
print(f"{'joint':14s} {'step':>5s} {'reached':>8s} {'error':>7s} {'back err':>8s}")
for i, j in enumerate(JOINTS):
    for step in (3.0, -3.0):
        target = list(q0)
        target[i] += math.radians(step)
        spin(1.5, target)
        reached = math.degrees(pose()[i] - q0[i])
        if abs(reached - step) < 1.0:
            break
    spin(1.5, q0)
    back = math.degrees(pose()[i] - q0[i])
    print(f"{j:14s} {step:+5.0f} {reached:+8.2f} {reached - step:+7.2f} {back:+8.2f}")
i = JOINTS.index("Wrist_Roll_L")
target = list(q0)
target[i] += math.radians(25.0)
t0 = time.time()
reached_t = None
end = t0 + 2.5
while time.time() < end:
    pub.publish(Float64MultiArray(data=target))
    rclpy.spin_once(node, timeout_sec=0.02)
    if reached_t is None and abs(math.degrees(pose()[i] - q0[i]) - 25.0) < 1.0:
        reached_t = time.time() - t0
print(f"Wrist_Roll_L +25 deg step: reached {math.degrees(pose()[i] - q0[i]):+.2f} deg"
      + (f" after {reached_t:.2f} s" if reached_t else " (not within 1 deg)"))
spin(1.5, q0)
samples = []
end = time.time() + 5.0
while time.time() < end:
    pub.publish(Float64MultiArray(data=q0))
    rclpy.spin_once(node, timeout_sec=0.02)
    samples.append(pose())
drift = max(abs(math.degrees(s[k] - q0[k])) for s in samples for k in range(12))
print(f"5 s hold at the start pose: max deviation {drift:.2f} deg over {len(samples)} samples")
spin(1.0, q0)
node.destroy_node()
rclpy.shutdown()
