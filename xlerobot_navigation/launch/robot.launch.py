"""Navigation for robot: URDF (robot_state_publisher), xlerobot_driver + gamepad teleop, wheel odometry (odom -> base_footprint)
    Sensor mounts (lidar_link, zed_*_camera_link) are in URDF (xlerobot_description)

    ros2 launch xlerobot_navigation robot.launch.py                      # real robot, gamepad driving (hold A)
    ros2 launch xlerobot_navigation robot.launch.py teleop:=false        # driver + twist_mux only (Nav2 / keyboard / Foxglove drive)
    ros2 launch xlerobot_navigation robot.launch.py mock_hardware:=true  # no hardware, for testing TF tree
    ros2 launch xlerobot_navigation robot.launch.py ekf:=true            # + front ZED gyro fused in an EKF (config/ekf.yaml)

Arms are not commanded here; trajectory macro is off so no gamepad button can move them
"""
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

    driver_args = {"mock_hardware": mock, "enable_macro": "false"}.items()
    actions = [
        DeclareLaunchArgument("mock_hardware", default_value="false"),
        DeclareLaunchArgument("teleop", default_value="true", description="gamepad teleop (false: driver only)"),
        DeclareLaunchArgument("ekf", default_value="false", description="fuse the front ZED gyro (EKF publishes odom TF)"),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{"robot_description": ParameterValue(Command(["xacro ", str(urdf)]), value_type=str)}],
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
            condition=UnlessCondition(teleop),
        ),
        # Velocity priority for driver-only case (with teleop, joy_teleop.launch.py starts its own mux)
        Node(package="twist_mux", executable="twist_mux", output="screen",
             parameters=[str(Path(get_package_share_directory("xlerobot_bringup")) / "config" / "twist_mux.yaml")],
             remappings=[("cmd_vel_out", "cmd_vel")], condition=UnlessCondition(teleop)),
        # With EKF, it publishes odom -> base_footprint and wheel odometry only publishes /odom
        Node(package="xlerobot_navigation", executable="wheel_odometry.py", name="wheel_odometry", output="screen",
             parameters=[{"publish_tf": ParameterValue(PythonExpression(["'", ekf, "' != 'true'"]), value_type=bool)}]),
        Node(package="robot_localization", executable="ekf_node", name="ekf_filter_node", output="screen",
             parameters=[str(share / "config" / "ekf.yaml")], condition=IfCondition(ekf)),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share / "launch" / "zed.launch.py")),
                                 launch_arguments={"rear": "false"}.items(), condition=IfCondition(ekf)),
    ]
    return LaunchDescription(actions)
