"""UI: Foxglove bridge (ws://<robot>:8765) and navigation skills node.
    Navigation skills (xlerobot_navigation: Trigger services for Foxglove's service-call panels,
        status on /skills/status)
    Run alongside localization, pathplanner, and docking

    ros2 launch xlerobot_ui ui.launch.py
Foxglove: open connection -> Foxglove WebSocket -> ws://xlerobot.local:8765, then import config/foxglove_layout.json
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HEADING_MARKER = ("{header: {frame_id: base_footprint}, ns: heading, id: 0, type: 0, action: 0, "
                  "pose: {orientation: {w: 1.0}}, "
                  "scale: {x: 0.03, y: 0.07, z: 0.09}, color: {r: 0.26, g: 0.63, b: 0.28, a: 1.0}, "
                  "points: [{x: 0.0, y: 0.0, z: 0.05}, {x: 0.4, y: 0.0, z: 0.05}], frame_locked: true}")


def generate_launch_description():
    navigation = Path(get_package_share_directory("xlerobot_navigation"))
    bridge = Path(get_package_share_directory("foxglove_bridge")) / "launch" / "foxglove_bridge_launch.xml"
    return LaunchDescription([
        DeclareLaunchArgument("port", default_value="8765"),
        DeclareLaunchArgument("places_file", default_value=str(navigation / "config" / "places.yaml"),
                              description="nav_skills places and dock (robot profile)"),
        IncludeLaunchDescription(AnyLaunchDescriptionSource(str(bridge)),
                                 launch_arguments={"port": LaunchConfiguration("port")}.items()),
        Node(package="xlerobot_navigation", executable="nav_skills.py", name="nav_skills", output="screen",
             parameters=[LaunchConfiguration("places_file")]),
        # Heading arrow for 3D panel: robot centre -> 0.4 m ahead in base_footprint, moves with TF (frame_locked)
        # Explicit marker since Foxglove draws /amcl_pose arrow backwards
        ExecuteProcess(cmd=["ros2", "topic", "pub", "-r", "2", "/ui/heading", "visualization_msgs/msg/Marker",
                            HEADING_MARKER],
                       output="log"),
    ])
