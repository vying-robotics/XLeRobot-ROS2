"""RPLIDAR A2M12 on /dev/rplidar (udev: hardware/udev/99-xlerobot.rules.template).
    Publishes /scan in frame lidar_link

The A2M12 runs at 256000 baud (also set by switch on USB adapter cable)

Driver: Slamtec's sllidar_ros2 (built from source in ~/sllidar_ws and source ~/sllidar_ws/install/setup.bash).
    Not available through rosdep.
Sensitivity mode with angle_compensate: 1800 beams per scan, constant count, ~74 % valid, 10 Hz
The apt rplidar_ros 2.1.0 crashed in Sensitivity mode ("malloc(): invalid size")
    and gave only 360 beams in Standard mode

Cart-leg mask on by default: /scan_filtered as well,
    which collision monitor, AMCL and Nav2's costmaps read (needs robot.launch.py's TF);
    filter:=false publishes /scan only

    ros2 launch xlerobot_navigation lidar.launch.py
    ros2 launch xlerobot_navigation lidar.launch.py filter:=false
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config = Path(get_package_share_directory("xlerobot_navigation")) / "config"
    return LaunchDescription([
        DeclareLaunchArgument("serial_port", default_value="/dev/rplidar"),
        DeclareLaunchArgument("frame_id", default_value="lidar_link"),
        DeclareLaunchArgument("filter", default_value="true",
                              description="publish /scan_filtered with the cart masked"),
        Node(
            package="sllidar_ros2",
            executable="sllidar_node",
            name="rplidar",
            output="screen",
            parameters=[{
                "channel_type": "serial",
                "serial_port": LaunchConfiguration("serial_port"),
                "serial_baudrate": 256000,   # A2M12
                "frame_id": LaunchConfiguration("frame_id"),
                "scan_mode": "Sensitivity",
                "inverted": False,
                "angle_compensate": True,
            }],
        ),
        Node(
            package="laser_filters",
            executable="scan_to_scan_filter_chain",
            name="lidar_filter",
            output="screen",
            parameters=[str(config / "lidar_filter.yaml")],
            remappings=[("scan", "scan"), ("scan_filtered", "scan_filtered")],
            condition=IfCondition(LaunchConfiguration("filter")),
        ),
    ])
