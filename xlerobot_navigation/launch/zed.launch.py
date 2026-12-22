"""Both ZED X Mini cameras, by serial number.
    zed_front (4 mm, S/N 53676806) and zed_rear (2.2 mm, S/N 56608510)

Needs ZED SDK and zed-ros2-wrapper (built in its own workspace, not a package.xml dependency, rosdep can't install it)
    ~/zed_ws on the Jetson:
        source ~/zed_ws/install/setup.bash first;

ZED's own tracking and TF are off (config/zed_override.yaml). As a boot service the node needs LimitRTPRIO=5 (ZED Link
    driver >= 1.5.0).
Rear camera starts START_DELAY_S after the front: if opened at the same moment through the one capture card,
    second camera stalls at "CAMERA OPENING"

    ros2 launch xlerobot_navigation zed.launch.py                 # both
    ros2 launch xlerobot_navigation zed.launch.py rear:=false     # front only
    ros2 launch xlerobot_navigation zed.launch.py detect:=true    # + person / animal detection
                                                                  # (safety layer 2, config/zed_override_detect.yaml)
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression

CAMERAS = {"zed_front": "53676806", "zed_rear": "56608510"}
START_DELAY_S = 10.0


def generate_launch_description():
    config = Path(get_package_share_directory("xlerobot_navigation")) / "config"
    # detect:=true: person / animal detection on (safety layer 2, people_guard.py), else plain overrides
    override = PythonExpression(["'", str(config / "zed_override_detect.yaml"), "' if '", LaunchConfiguration("detect"),
                                 "' == 'true' else '", str(config / "zed_override.yaml"), "'"])
    zed_launch = str(Path(get_package_share_directory("zed_wrapper")) / "launch" / "zed_camera.launch.py")
    actions = [DeclareLaunchArgument("front", default_value="true"),
               DeclareLaunchArgument("rear", default_value="true"),
               DeclareLaunchArgument("detect", default_value="false", choices=["true", "false"],
                                     description="ZED SDK person / animal detection (safety layer 2)")]
    for i, (name, serial) in enumerate(CAMERAS.items()):
        camera = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(zed_launch),
            launch_arguments={
                "camera_name": name,
                "camera_model": "zedxm",
                "serial_number": serial,
                "publish_tf": "false",
                "publish_map_tf": "false",
                # camera -> IMU frame:
                #   front only, its gyro is fused (EKF, imu0);
                #   rear's (~100 Hz) has no user and every TF listener decodes it
                "publish_imu_tf": "true" if name == "zed_front" else "false",
                "ros_params_override_path": override,
            }.items(),
            condition=IfCondition(LaunchConfiguration(name.removeprefix("zed_"))),
        )
        actions.append(TimerAction(period=i * START_DELAY_S, actions=[camera]) if i else camera)
    return LaunchDescription(actions)
