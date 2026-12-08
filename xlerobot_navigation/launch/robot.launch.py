"""Navigation for robot: URDF (robot_state_publisher), xlerobot_driver + gamepad teleop, wheel odometry (odom -> base_footprint)
    Sensor mounts (lidar_link, zed_*_camera_link) are in URDF (xlerobot_description)

    ros2 launch xlerobot_navigation robot.launch.py                      # real robot, gamepad driving (hold A)
    ros2 launch xlerobot_navigation robot.launch.py teleop:=false        # driver + twist_mux only (Nav2 / keyboard / Foxglove drive)
    ros2 launch xlerobot_navigation robot.launch.py mock_hardware:=true  # no hardware, for testing TF tree
    ros2 launch xlerobot_navigation robot.launch.py ekf:=true            # + front ZED gyro fused in an EKF (config/ekf.yaml)
    ros2 launch xlerobot_navigation robot.launch.py hardware:=ros2_control   # ros2_control plugin instead of the driver

hardware:=ros2_control (xlerobot_hardware, docs/ros2_control.md): real_hardware.launch.py replaces driver,
its own robot_state_publisher (real URDF) and wheel_odometry.py; twist_mux's cmd_vel is stamped onto diff_drive_controller,
which publishes /odom (and odom -> base_footprint unless ekf:=true). mock_hardware is driver-only

Arms are not commanded here; trajectory macro is off so no gamepad button can move them
"""
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = Path(get_package_share_directory("xlerobot_navigation"))
    urdf = Path(get_package_share_directory("xlerobot_description")) / "urdf" / "xlerobot.urdf.xacro"
    bringup_launch = Path(get_package_share_directory("xlerobot_bringup")) / "launch" / "joy_teleop.launch.py"
    mock = LaunchConfiguration("mock_hardware")
    teleop = LaunchConfiguration("teleop")
    ekf = LaunchConfiguration("ekf")
    hardware = LaunchConfiguration("hardware")
    use_driver = PythonExpression(["'", hardware, "' == 'driver'"])
    hardware_launch = Path(get_package_share_directory("xlerobot_hardware")) / "launch" / "real_hardware.launch.py"
    # Same calibration lookup as LeRobot and real_hardware.launch.py (HF_LEROBOT_HOME, else HF_HOME/lerobot)
    lerobot_home = os.environ.get("HF_LEROBOT_HOME") or os.path.join(os.environ.get("HF_HOME", "~/.cache/huggingface"), "lerobot")

    # twist_mux always: cmd_vel feeds driver or, with ros2_control, the stamper to diff_drive_controller
    driver_args = {"mock_hardware": mock, "enable_macro": "false", "use_driver": use_driver, "use_mux": "true"}.items()
    actions = [
        DeclareLaunchArgument("mock_hardware", default_value="false"),
        DeclareLaunchArgument("teleop", default_value="true", description="gamepad teleop (false: driver only)"),
        DeclareLaunchArgument("ekf", default_value="false", description="fuse the front ZED gyro (EKF publishes odom TF)"),
        DeclareLaunchArgument("hardware", default_value="driver", choices=["driver", "ros2_control"],
                              description="servo buses: xlerobot_driver, or the ros2_control plugin (xlerobot_hardware)"),
        DeclareLaunchArgument("port1", default_value="/dev/xlerobot_left", description="ros2_control: bus 1"),
        DeclareLaunchArgument("port2", default_value="/dev/xlerobot_right", description="ros2_control: bus 2"),
        DeclareLaunchArgument("calibration_file",
                              default_value=os.path.join(lerobot_home, "calibration/robots/xlerobot_2wheels/xlerobot.json"),
                              description="ros2_control: LeRobot calibration"),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{"robot_description": ParameterValue(Command(["xacro ", str(urdf)]), value_type=str)}],
            condition=IfCondition(use_driver),
        ),
        # Driver + joystick + teleop; teleop:=false starts same driver without the gamepad nodes
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(bringup_launch)), launch_arguments=driver_args,
                                 condition=IfCondition(teleop)),
        Node(
            package="xlerobot_driver",
            executable="xlerobot_driver",
            parameters=[str(Path(get_package_share_directory("xlerobot_bringup")) / "config" / "driver.yaml"),
                        {"mock_hardware": ParameterValue(mock, value_type=bool)}],
            output="screen",
            condition=IfCondition(PythonExpression(["'", teleop, "' != 'true' and '", hardware, "' == 'driver'"])),
        ),
        # Velocity priority for driver-only case (with teleop, joy_teleop.launch.py starts its own mux)
        Node(package="twist_mux", executable="twist_mux", output="screen",
             parameters=[str(Path(get_package_share_directory("xlerobot_bringup")) / "config" / "twist_mux.yaml")],
             remappings=[("cmd_vel_out", "cmd_vel")], condition=UnlessCondition(teleop)),
        # With EKF, it publishes odom -> base_footprint and wheel odometry only publishes /odom
        Node(package="xlerobot_navigation", executable="wheel_odometry.py", name="wheel_odometry", output="screen",
             parameters=[{"publish_tf": ParameterValue(PythonExpression(["'", ekf, "' != 'true'"]), value_type=bool)}],
             condition=IfCondition(use_driver)),
        # ros2_control: plugin + controllers; diff_drive_controller takes twist_mux's cmd_vel (stamped) and publishes /odom
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(hardware_launch)),
                                 launch_arguments={"odom_topic": "/odom", "twist_in": "cmd_vel",
                                                   "odom_tf": PythonExpression(["'", ekf, "' != 'true'"]),
                                                   "port1": LaunchConfiguration("port1"), "port2": LaunchConfiguration("port2"),
                                                   "calibration_file": LaunchConfiguration("calibration_file")}.items(),
                                 condition=UnlessCondition(use_driver)),
        Node(package="robot_localization", executable="ekf_node", name="ekf_filter_node", output="screen",
             parameters=[str(share / "config" / "ekf.yaml")], condition=IfCondition(ekf)),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share / "launch" / "zed.launch.py")),
                                 launch_arguments={"rear": "false"}.items(), condition=IfCondition(ekf)),
    ]
    return LaunchDescription(actions)
