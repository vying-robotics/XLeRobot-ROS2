"""ros2_control robot test step 3 (base on blocks, wheels free): gripper 15 deg step, then diff_drive_controller phases.

Grippers: both jaws +15 deg (opening) and back.
Wheels: forward 0.1 m/s, stop (cmd_vel_timeout 0.25 s), backward, turn left 0.3 rad/s, turn right, stop.
Compares wheel speeds and odometry with expected values (radius 0.062, separation SEP, default 0.518).
    cd <repo root> && src/xlerobot_hardware/test/robot/with_plugin.sh src/xlerobot_hardware/test/robot/wheels_lifted.py
"""
import math
import os
import time

from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
import rclpy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

R = 0.062
SEP = float(os.environ.get("SEP", "0.518"))   # the controller's wheel_separation (real robot: effective 0.518)
JOINTS = [f"{j}_{s}" for s in "LR" for j in ("Rotation", "Pitch", "Elbow", "Wrist_Pitch", "Wrist_Roll", "Jaw")]
rclpy.init()
node = rclpy.create_node("rc_wheels")
pos, vel, odom = {}, {}, {}


def on_js(m):
    pos.update(zip(m.name, m.position))
    vel.update(zip(m.name, m.velocity))


def on_odom(m):
    odom.update(v=m.twist.twist.linear.x, w=m.twist.twist.angular.z, x=m.pose.pose.position.x)


node.create_subscription(JointState, "/joint_states", on_js, 10)
node.create_subscription(Odometry, "/diff_drive_controller/odom", on_odom, 10)
arms = node.create_publisher(Float64MultiArray, "/arms_controller/commands", 10)
base = node.create_publisher(TwistStamped, "/diff_drive_controller/cmd_vel", 10)


def spin(seconds, arm=None, twist=None, sample=None):
    end, out = time.time() + seconds, []
    while time.time() < end:
        if arm is not None:
            arms.publish(Float64MultiArray(data=list(arm)))
        if twist is not None:
            m = TwistStamped()
            m.header.stamp = node.get_clock().now().to_msg()
            m.twist.linear.x, m.twist.angular.z = twist
            base.publish(m)
        rclpy.spin_once(node, timeout_sec=0.02)
        if sample is not None:
            out.append(sample())
    return out


spin(1.0)
q0 = [pos[j] for j in JOINTS]
target = list(q0)
for j in ("Jaw_L", "Jaw_R"):
    target[JOINTS.index(j)] += math.radians(15.0)
spin(2.0, arm=target)
print("grippers +15 deg: " + ", ".join(f"{j} {math.degrees(pos[j] - q0[JOINTS.index(j)]):+.1f}"
                                       for j in ("Jaw_L", "Jaw_R")))
spin(2.0, arm=q0)
print("grippers back:    " + ", ".join(f"{j} {math.degrees(pos[j] - q0[JOINTS.index(j)]):+.1f}"
                                       for j in ("Jaw_L", "Jaw_R")))


def wheels():
    return (vel.get("left_wheel_joint", float("nan")), vel.get("right_wheel_joint", float("nan")),
            odom.get("v", 0.0), odom.get("w", 0.0))


print(f"{'phase':16s} {'left rad/s':>10s} {'exp':>6s} {'right rad/s':>11s} {'exp':>6s} {'odom v':>7s} {'odom w':>7s}")
for name, v, w in (("forward 0.1", 0.1, 0.0), ("backward 0.1", -0.1, 0.0),
                   ("turn left 0.3", 0.0, 0.3), ("turn right 0.3", 0.0, -0.3)):
    s = spin(2.0, arm=q0, twist=(v, w), sample=wheels)[-25:]   # last 0.5 s
    mean = [sum(x[k] for x in s) / len(s) for k in range(4)]
    el, er = (v - w * SEP / 2) / R, (v + w * SEP / 2) / R
    print(f"{name:16s} {mean[0]:+10.2f} {el:+6.2f} {mean[1]:+11.2f} {er:+6.2f} {mean[2]:+7.3f} {mean[3]:+7.3f}")
    t0 = time.time()
    stopped = None
    while time.time() - t0 < 1.5:   # no commands: diff_drive_controller brakes after cmd_vel_timeout
        arms.publish(Float64MultiArray(data=q0))
        rclpy.spin_once(node, timeout_sec=0.02)
        if (stopped is None and abs(vel.get("left_wheel_joint", 1)) < 0.05
                and abs(vel.get("right_wheel_joint", 1)) < 0.05):
            stopped = time.time() - t0
    print(f"{'':16s} stopped {stopped:.2f} s after the last command" if stopped is not None
          else f"{'':16s} NOT stopped within 1.5 s")
print(f"odometry x after the run: {odom.get('x', 0.0):+.3f} m (wheels lifted, so it integrates the commands)")
node.destroy_node()
rclpy.shutdown()
