"""Start follower servo buses and name-based leader/follower teleop.

    ros2 launch xlerobot_bringup leader_follower.launch.py                     # ros2_control plugin (default)
    ros2 launch xlerobot_bringup leader_follower.launch.py hardware:=driver    # xlerobot_driver (fallback)
    ros2 launch xlerobot_bringup leader_follower.launch.py use_driver:=false   # neither: the twin takes joint_commands

hardware:=ros2_control: xlerobot_hardware's real_hardware.launch.py (driver_topics:=true) replaces driver:
its twin_bridge turns joint_commands into /arms_controller/commands with the same LeRobot <-> URDF maths
(xlerobot_hardware/config/twin_bridge.yaml) and publishes driver's joint_states and base_velocity back.
mock_hardware:=true mocks followers (driver's mock, whatever hardware says) and leaders: nothing real is opened.
    The plugin on fake buses: xlerobot_hardware real_hardware.launch.py port1:= port2:= (test/cm_smoke.sh).
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)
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
    hardware = LaunchConfiguration("hardware")
    # Followers: plugin unless hardware:=driver or mock_hardware:=true (driver's mock); none when use_driver:=false
    use_driver = LaunchConfiguration("use_driver")
    ros2_control = PythonExpression(["'", use_driver, "' == 'true' and '", hardware, "' == 'ros2_control' and '",
                                     mock_hardware, "' != 'true'"])
    driver = PythonExpression(["'", use_driver, "' == 'true' and ('", hardware, "' == 'driver' or '",
                               mock_hardware, "' == 'true')"])
    # Same calibration lookup as LeRobot and real_hardware.launch.py (HF_LEROBOT_HOME, else HF_HOME/lerobot)
    hf_home = os.environ.get("HF_HOME", "~/.cache/huggingface")
    lerobot_home = os.environ.get("HF_LEROBOT_HOME") or os.path.join(hf_home, "lerobot")

    return LaunchDescription(
        [
            DeclareLaunchArgument("mock_hardware", default_value="false"),
            DeclareLaunchArgument("use_driver", default_value="true",
                                  description="Start the follower buses (false: something else, e.g. the MuJoCo twin, "
                                              "takes joint_commands)"),
            DeclareLaunchArgument("hardware", default_value="ros2_control", choices=["driver", "ros2_control"],
                                  description="Follower servo buses: ros2_control plugin (xlerobot_hardware), or "
                                              "xlerobot_driver; mock_hardware:=true always uses the driver's mock"),
            DeclareLaunchArgument("calibration_file",
                                  default_value=os.path.join(lerobot_home,
                                                             "calibration/robots/xlerobot_2wheels/xlerobot.json"),
                                  description="ros2_control: LeRobot calibration"),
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
                condition=IfCondition(driver),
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
            # ros2_control: plugin + controllers + driver-topic bridge instead of driver
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(PathJoinSubstitution(
                    [FindPackageShare("xlerobot_hardware"), "launch", "real_hardware.launch.py"])),
                launch_arguments={"port1": port1, "port2": port2, "driver_topics": "true",
                                  "calibration_file": LaunchConfiguration("calibration_file")}.items(),
                condition=IfCondition(ros2_control),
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
