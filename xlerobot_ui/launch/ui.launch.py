"""UI: Foxglove bridge (ws://<robot>:8765) and
    navigation skills node (xlerobot_navigation: Trigger services for Foxglove's service-call panels, status on /skills/status)
    Run alongside localization, pathplanner, and docking

    ros2 launch xlerobot_ui ui.launch.py
Foxglove: open connection -> Foxglove WebSocket -> ws://xlerobot.local:8765, then import config/foxglove_layout.json
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    navigation = Path(get_package_share_directory("xlerobot_navigation"))
    bridge = Path(get_package_share_directory("foxglove_bridge")) / "launch" / "foxglove_bridge_launch.xml"
    return LaunchDescription([
        DeclareLaunchArgument("port", default_value="8765"),
        IncludeLaunchDescription(AnyLaunchDescriptionSource(str(bridge)),
                                 launch_arguments={"port": LaunchConfiguration("port")}.items()),
        Node(package="xlerobot_navigation", executable="nav_skills.py", name="nav_skills", output="screen",
             parameters=[str(navigation / "config" / "places.yaml")]),
    ])
