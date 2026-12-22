r"""Nav2 path planning: planner, controller, behaviors (spin, backup, wait), BT navigator, one lifecycle manager.
     Run alongside localization.launch.py.

    ros2 launch xlerobot_navigation localization.launch.py     # terminal 1: robot + lidar + map + AMCL
    ros2 launch xlerobot_navigation pathplanner.launch.py      # terminal 2
    ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
      "{pose: {header: {frame_id: map}, pose: {position: {x: 1.0, y: 0.0}, orientation: {w: 1.0}}}}"

Controller, behaviors (and docking) publish cmd_vel_nav,
    twist_mux's lowest priority: Foxglove arrows, keyboard, and Stop override
First-test speeds: 0.15 m/s, 0.5 rad/s (config/controller.yaml)
"""
from pathlib import Path
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
sys.path.insert(0, str(Path(__file__).resolve().parent))    # nav_composition.py, installed beside launch files
from nav_composition import lifecycle_manager, nav_nodes    # noqa: E402 - after the path insert

NAV2_NODES = ["controller_server", "planner_server", "behavior_server", "bt_navigator"]


def generate_launch_description():
    config = Path(get_package_share_directory("xlerobot_navigation")) / "config"
    return LaunchDescription([
        DeclareLaunchArgument("composition", default_value="true", choices=["true", "false"],
                              description="servers as components in one process (false: one process each)"),
        *nav_nodes("pathplanner_container", [
            {"package": "nav2_controller", "plugin": "nav2_controller::ControllerServer",
             "executable": "controller_server", "name": "controller_server",
             "parameters": [str(config / "controller.yaml")], "remappings": [("cmd_vel", "cmd_vel_nav")]},
            {"package": "nav2_planner", "plugin": "nav2_planner::PlannerServer", "executable": "planner_server",
             "name": "planner_server", "parameters": [str(config / "planner_server.yaml")]},
            {"package": "nav2_behaviors", "plugin": "behavior_server::BehaviorServer", "executable": "behavior_server",
             "name": "behavior_server", "parameters": [str(config / "recovery.yaml")],
             "remappings": [("cmd_vel", "cmd_vel_nav")]},
            {"package": "nav2_bt_navigator", "plugin": "nav2_bt_navigator::BtNavigator", "executable": "bt_navigator",
             "name": "bt_navigator", "parameters": [str(config / "bt.yaml")]},
            lifecycle_manager("lifecycle_manager_pathplanner", NAV2_NODES)]),
    ])
