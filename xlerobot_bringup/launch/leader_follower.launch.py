"""Start the XLeRobot driver and name-based leader/follower teleop."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    driver_config = PathJoinSubstitution(
        [FindPackageShare("xlerobot_bringup"), "config", "driver.yaml"]
    )
    teleop_config = PathJoinSubstitution(
        [FindPackageShare("xlerobot_bringup"), "config", "leader_follower.yaml"]
    )
    mock_hardware = LaunchConfiguration("mock_hardware")
    robot_variant = LaunchConfiguration("robot_variant")
    robot_id = LaunchConfiguration("robot_id")
    calibrate_on_connect = LaunchConfiguration("calibrate_on_connect")
    port1 = LaunchConfiguration("port1")
    port2 = LaunchConfiguration("port2")
    arm_p_coefficient = LaunchConfiguration("arm_p_coefficient")
    state_publish_rate = LaunchConfiguration("state_publish_rate")
    command_rate = LaunchConfiguration("command_rate")

    return LaunchDescription(
        [
            DeclareLaunchArgument("mock_hardware", default_value="false"),
            DeclareLaunchArgument("use_driver", default_value="true",
                                  description="Start xlerobot_driver (false: something else, e.g. the MuJoCo twin, takes joint_commands)"),
            DeclareLaunchArgument("robot_variant", default_value="xlerobot_2wheels"),
            DeclareLaunchArgument("robot_id", default_value="xlerobot"),
            DeclareLaunchArgument("calibrate_on_connect", default_value="false"),
            DeclareLaunchArgument("port1", default_value="/dev/xlerobot_left"),
            DeclareLaunchArgument("port2", default_value="/dev/xlerobot_right"),
            DeclareLaunchArgument("arm_p_coefficient", default_value="16"),
            DeclareLaunchArgument("state_publish_rate", default_value="15.0"),
            DeclareLaunchArgument("command_rate", default_value="30.0"),
            DeclareLaunchArgument("leader_left_port", default_value="/dev/leader_left"),
            DeclareLaunchArgument("leader_right_port", default_value="/dev/leader_right"),
            Node(
                package="xlerobot_driver",
                executable="xlerobot_driver",
                condition=IfCondition(LaunchConfiguration("use_driver")),
                parameters=[
                    driver_config,
                    {
                        "mock_hardware": ParameterValue(mock_hardware, value_type=bool),
                        "robot_variant": robot_variant,
                        "robot_id": robot_id,
                        "calibrate_on_connect": ParameterValue(
                            calibrate_on_connect, value_type=bool
                        ),
                        "port1": port1,
                        "port2": port2,
                        "arm_p_coefficient": ParameterValue(
                            arm_p_coefficient, value_type=int
                        ),
                        "state_publish_rate": ParameterValue(
                            state_publish_rate, value_type=float
                        ),
                        "command_rate": ParameterValue(
                            command_rate, value_type=float
                        ),
                    },
                ],
                output="screen",
                emulate_tty=True,
            ),
            Node(
                package="xlerobot_teleop",
                executable="leader_arms_publisher",
                parameters=[
                    {
                        "mock": ParameterValue(mock_hardware, value_type=bool),
                        "left_arm_port": LaunchConfiguration("leader_left_port"),
                        "right_arm_port": LaunchConfiguration("leader_right_port"),
                    }
                ],
                output="screen",
                emulate_tty=True,
            ),
            Node(
                package="xlerobot_teleop",
                executable="leader_follower",
                parameters=[teleop_config],
                output="screen",
                emulate_tty=True,
            ),
        ]
    )
