"""Build a map with slam_toolbox: robot (driver, wheel odometry, TFs), lidar and online async SLAM

    ros2 launch xlerobot_navigation mapping.launch.py                 # drive with gamepad (hold A)
    ros2 launch xlerobot_navigation mapping.launch.py filter:=false   # SLAM on raw /scan (default: /scan_filtered)

1. Drive slowly through every room
2. Go back to start to close the loop
3. Then save (in another terminal):
    ros2 run nav2_map_server map_saver_cli -f ~/maps/home
4. Copy home.yaml / home.pgm into this package's maps/

Watch from workstation: rviz2 with Fixed Frame map, Map /map, LaserScan /scan, TF
slam_toolbox (Jazzy) is a lifecycle node: configured, then activated here, as its own online_async_launch.py does
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription, RegisterEventHandler
from launch.events import matches_action
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import LifecycleNode
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition


def generate_launch_description():
    share = Path(get_package_share_directory("xlerobot_navigation"))
    flt = LaunchConfiguration("filter")
    scan_topic = PythonExpression(["'/scan_filtered' if '", flt, "' == 'true' else '/scan'"])
    slam = LifecycleNode(
        package="slam_toolbox",
        executable="async_slam_toolbox_node",
        name="slam_toolbox",
        namespace="",
        output="screen",
        parameters=[str(share / "config" / "slam_toolbox.yaml"),
                    {"scan_topic": scan_topic, "use_lifecycle_manager": False}],
    )
    return LaunchDescription([
        DeclareLaunchArgument("filter", default_value="true", description="SLAM on /scan_filtered (robot masked)"),
        DeclareLaunchArgument("teleop", default_value="true"),
        DeclareLaunchArgument("mock_hardware", default_value="false"),
        DeclareLaunchArgument("ekf", default_value="false", description="fuse the front ZED gyro"),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share / "launch" / "robot.launch.py")),
                                 launch_arguments={"teleop": LaunchConfiguration("teleop"),
                                                   "mock_hardware": LaunchConfiguration("mock_hardware"),
                                                   "ekf": LaunchConfiguration("ekf")}.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share / "launch" / "lidar.launch.py")),
                                 launch_arguments={"filter": flt}.items()),
        slam,
        EmitEvent(event=ChangeState(lifecycle_node_matcher=matches_action(slam),
                                    transition_id=Transition.TRANSITION_CONFIGURE)),
        RegisterEventHandler(OnStateTransition(
            target_lifecycle_node=slam, start_state="configuring", goal_state="inactive",
            entities=[EmitEvent(event=ChangeState(lifecycle_node_matcher=matches_action(slam),
                                                  transition_id=Transition.TRANSITION_ACTIVATE))])),
    ])
