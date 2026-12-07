"""XLeRobot's servos through ros2_control: twin's controllers on the real buses (xlerobot_hardware/XLeRobotSystem)

    ros2 launch xlerobot_hardware real_hardware.launch.py
    ros2 launch xlerobot_hardware real_hardware.launch.py port1:=/dev/pts/3 port2:=/dev/pts/5   # fake buses (test/cm_smoke.sh)

Replaces xlerobot_driver (stop it first: one process per serial port).
Not wired into navigation / bringup yet:
    arms   /arms_controller/commands (std_msgs/Float64MultiArray, URDF joint order and units, as the twin)
    base   /diff_drive_controller/cmd_vel (geometry_msgs/TwistStamped); odometry and odom -> base_footprint TF
    state  /joint_states (URDF names, radians)
Wheel geometry comes from xlerobot_sim/config/controllers.yaml (wheel_separation 0.51 m measured, wheel_radius 0.062 m);
    config/real_robot.yaml adds wheel_separation_multiplier 1.016 (effective 0.518 m from turn tests, as the driver and LeRobot)
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterFile, ParameterValue
from launch_ros.substitutions import FindPackageShare

# Same place LeRobot keeps it: HF_LEROBOT_HOME, else HF_HOME/lerobot, else ~/.cache/huggingface/lerobot (Jetson: HF_HOME=/data/huggingface)
LEROBOT_HOME = os.environ.get("HF_LEROBOT_HOME") or os.path.join(os.environ.get("HF_HOME", "~/.cache/huggingface"), "lerobot")
CALIBRATION = os.path.join(LEROBOT_HOME, "calibration/robots/xlerobot_2wheels/xlerobot.json")


def generate_launch_description():
    sim_share = FindPackageShare("xlerobot_sim")
    controllers_file = PathJoinSubstitution([sim_share, "config", "controllers.yaml"])
    real_file = PathJoinSubstitution([FindPackageShare("xlerobot_hardware"), "config", "real_robot.yaml"])
    robot_description = ParameterValue(
        Command([
            FindExecutable(name="xacro"), " ",
            PathJoinSubstitution([FindPackageShare("xlerobot_hardware"), "urdf", "xlerobot_real.urdf.xacro"]),
            " port1:=", LaunchConfiguration("port1"),
            " port2:=", LaunchConfiguration("port2"),
            " calibration_file:=", LaunchConfiguration("calibration_file"),
        ]),
        value_type=str,
    )
    spawners = [
        Node(package="controller_manager", executable="spawner",
             arguments=[name, "--param-file", controllers_file, *extra], output="screen")
        for name, extra in (("joint_state_broadcaster", []), ("arms_controller", []),
                            ("diff_drive_controller", ["--param-file", real_file]))
    ]
    return LaunchDescription([
        DeclareLaunchArgument("port1", default_value="/dev/xlerobot_left", description="Bus 1: left arm"),
        DeclareLaunchArgument("port2", default_value="/dev/xlerobot_right", description="Bus 2: right arm + wheels"),
        DeclareLaunchArgument("calibration_file", default_value=CALIBRATION, description="LeRobot calibration"),
        DeclareLaunchArgument("update_rate", default_value="50",
                              description="Control loop (Hz); the twin runs 100, the buses' read + write time decides"),
        DeclareLaunchArgument("rviz", default_value="false", description="Open RViz"),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{"robot_description": robot_description}],
            output="screen",
        ),
        Node(
            package="controller_manager",
            executable="ros2_control_node",
            parameters=[ParameterFile(controllers_file),
                        {"update_rate": ParameterValue(LaunchConfiguration("update_rate"), value_type=int)}],
            output="screen",
            emulate_tty=True,
            on_exit=Shutdown(),
        ),
        *spawners,
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", PathJoinSubstitution([FindPackageShare("xlerobot_description"), "rviz", "display.rviz"])],
            condition=IfCondition(LaunchConfiguration("rviz")),
        ),
    ])
