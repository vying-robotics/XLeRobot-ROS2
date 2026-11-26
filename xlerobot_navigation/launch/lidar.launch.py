"""RPLIDAR A2M12 on /dev/rplidar (udev: hardware/udev/99-xlerobot.rules),
    publishing /scan in frame lidar_link

The A2M12 runs at 256000 baud (also set by switch on USB adapter cable);
    rplidar_ros's own rplidar.launch.py hard-codes 115200 and /dev/ttyUSB0, so it is not used.

Scan mode Standard (4K points/s, 360 beams per scan):
    - In Sensitivity mode, angle_compensate crashed the driver at start ("malloc(): invalid size", rplidar_ros 2.1.0)
    - Without angle_compensate, beam count varies per scan (1395-1403), which slam_toolbox rejects.

Optional cart-leg mask: filter:=true publishes /scan_filtered

    ros2 launch xlerobot_navigation lidar.launch.py
    ros2 launch xlerobot_navigation lidar.launch.py filter:=true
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
        DeclareLaunchArgument("filter", default_value="false", description="publish /scan_filtered with the cart masked"),
        Node(
            package="rplidar_ros",
            executable="rplidar_composition",
            name="rplidar",
            output="screen",
            parameters=[{
                "serial_port": LaunchConfiguration("serial_port"),
                "serial_baudrate": 256000,   # A2M12
                "frame_id": LaunchConfiguration("frame_id"),
                "scan_mode": "Standard",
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
