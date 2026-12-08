"""Nav2 path planning: planner, controller, behaviors (spin, backup, wait) and the BT navigator, under one lifecycle manager.
     Run alongside localization.launch.py.

    ros2 launch xlerobot_navigation localization.launch.py     # terminal 1: robot + lidar + map + AMCL
    ros2 launch xlerobot_navigation pathplanner.launch.py      # terminal 2
    ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \\
      "{pose: {header: {frame_id: map}, pose: {position: {x: 1.0, y: 0.0}, orientation: {w: 1.0}}}}"

Controller, behaviors (and docking) publish cmd_vel_nav, twist_mux's lowest priority: Foxglove arrows, keyboard, and Stop override
First-test speeds: 0.15 m/s, 0.5 rad/s (config/controller.yaml)
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = Path(get_package_share_directory("xlerobot_navigation")) / "config"
    return LaunchDescription([
        Node(package="nav2_controller", executable="controller_server", name="controller_server", output="screen",
             parameters=[str(config / "controller.yaml")], remappings=[("cmd_vel", "cmd_vel_nav")]),
        Node(package="nav2_planner", executable="planner_server", name="planner_server", output="screen",
             parameters=[str(config / "planner_server.yaml")]),
        Node(package="nav2_behaviors", executable="behavior_server", name="behavior_server", output="screen",
             parameters=[str(config / "recovery.yaml")], remappings=[("cmd_vel", "cmd_vel_nav")]),
        Node(package="nav2_bt_navigator", executable="bt_navigator", name="bt_navigator", output="screen",
             parameters=[str(config / "bt.yaml")]),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager", name="lifecycle_manager_pathplanner",
             output="screen", parameters=[{"autostart": True, "node_names": ["controller_server", "planner_server",
                                                                            "behavior_server", "bt_navigator"]}]),
    ])
