"""XLeRobot's servos through ros2_control: twin's controllers on the real buses (xlerobot_hardware/XLeRobotSystem)

    ros2 launch xlerobot_hardware real_hardware.launch.py
    ros2 launch xlerobot_hardware real_hardware.launch.py port1:=/dev/pts/3 port2:=/dev/pts/5   # fake buses (test/cm_smoke.sh)

Replaces xlerobot_driver (stop it first: one process per serial port).
Not wired into navigation / bringup yet:
    arms   /arms_controller/commands (std_msgs/Float64MultiArray, URDF joint order and units, as the twin)
    base   /diff_drive_controller/cmd_vel (geometry_msgs/TwistStamped); odometry and odom -> base_footprint TF
    state  /joint_states (URDF names, radians)
Wheel geometry comes from xlerobot_sim/config/controllers.yaml (wheel_separation 0.505 m, wheel_radius 0.062 m);
    training/rollout_real.sh passes wheelbase 0.518 m to LeRobot
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterFile, ParameterValue
from launch_ros.substitutions import FindPackageShare

CALIBRATION = "~/.cache/huggingface/lerobot/calibration/robots/xlerobot_2wheels/xlerobot.json"


def generate_launch_description():
    sim_share = FindPackageShare("xlerobot_sim")
    controllers_file = PathJoinSubstitution([sim_share, "config", "controllers.yaml"])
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
        Node(package="controller_manager", executable="spawner", arguments=[name, "--param-file", controllers_file],
             output="screen")
        for name in ("joint_state_broadcaster", "arms_controller", "diff_drive_controller")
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
