"""Step 1 comparison: plugin's /joint_states (averaged 1.5 s) vs /tmp/ros2_control_reference.json; pass < 0.1 deg."""
import json
import math
import time

import rclpy
from sensor_msgs.msg import JointState

rclpy.init()
node = rclpy.create_node("compare_reads")
acc = {}
node.create_subscription(JointState, "/joint_states",
                         lambda m: [acc.setdefault(n, []).append(p) for n, p in zip(m.name, m.position)], 10)
end = time.time() + 1.5
while time.time() < end:
    rclpy.spin_once(node, timeout_sec=0.1)
with open("/tmp/ros2_control_reference.json") as f:
    ref = json.load(f)
worst = 0.0
for joint, r in ref.items():
    p = sum(acc[joint]) / len(acc[joint])
    worst = max(worst, abs(math.degrees(p - r)))
    print(f"  {joint:14s} reference {math.degrees(r):+8.3f} deg  plugin {math.degrees(p):+8.3f} deg  "
          f"diff {math.degrees(p - r):+.4f}")
print(f"worst difference {worst:.4f} deg over {len(ref)} joints: {'PASS' if worst < 0.1 else 'FAIL'} (< 0.1 deg)")
node.destroy_node()
rclpy.shutdown()
