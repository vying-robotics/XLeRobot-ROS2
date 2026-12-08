"""XLeRobot's servos through ros2_control: twin's controllers on the real buses (xlerobot_hardware/XLeRobotSystem).

    ros2 launch xlerobot_hardware real_hardware.launch.py
    ros2 launch xlerobot_hardware real_hardware.launch.py port1:=/dev/pts/3 port2:=/dev/pts/5   # fake buses (cm_smoke)
    ros2 launch xlerobot_hardware real_hardware.launch.py odom_topic:=/odom twist_in:=cmd_vel   # as navigation uses it
    ros2 launch xlerobot_hardware real_hardware.launch.py driver_topics:=true    # driver drop-in (skill runner)

Replaces xlerobot_driver (stop it first: one process per serial port).
    arms   /arms_controller/commands (std_msgs/Float64MultiArray, URDF joint order and units, as the twin)
    base   /diff_drive_controller/cmd_vel (geometry_msgs/TwistStamped); twist_in:=<topic> adds a stamper from a plain
        Twist
           topic (twist_mux's cmd_vel). Odometry on odom_topic, odom -> base_footprint TF unless odom_tf:=false (EKF
               owns it)
    state  /joint_states (URDF names, radians)
    driver_topics:=true adds twin_bridge (scripts/, arms only): xlerobot_driver's joint_commands -> arms,
            and its joint_states (driver names and units) + base_velocity back at 30 Hz,
                so policy and teleop run unchanged.
            URDF-named states then move to /joint_state_broadcaster/joint_states (use_local_topics):
                /joint_states carries only driver's, as with driver
Wheel geometry comes from xlerobot_hardware/config/controllers.yaml
    (wheel_separation 0.51 m measured, wheel_radius 0.062 m);
    config/real_robot.yaml adds wheel_separation_multiplier 1.016
        (effective 0.518 m from turn tests, as the driver and LeRobot)
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterFile, ParameterValue
from launch_ros.substitutions import FindPackageShare

# Same place LeRobot keeps it: HF_LEROBOT_HOME, else HF_HOME/lerobot, else ~/.cache/huggingface/lerobot
#   (Jetson: HF_HOME=/data/huggingface)
HF_HOME = os.environ.get("HF_HOME", "~/.cache/huggingface")
LEROBOT_HOME = os.environ.get("HF_LEROBOT_HOME") or os.path.join(HF_HOME, "lerobot")
CALIBRATION = os.path.join(LEROBOT_HOME, "calibration/robots/xlerobot_2wheels/xlerobot.json")


def generate_launch_description():
    hardware_share = FindPackageShare("xlerobot_hardware")
    controllers_file = PathJoinSubstitution([hardware_share, "config", "controllers.yaml"])
    real_file = PathJoinSubstitution([FindPackageShare("xlerobot_hardware"), "config", "real_robot.yaml"])
    robot_description = ParameterValue(
        Command([
            FindExecutable(name="xacro"), " ",
            PathJoinSubstitution([FindPackageShare("xlerobot_hardware"), "urdf", "xlerobot_real.urdf.xacro"]),
            " port1:=", LaunchConfiguration("port1"),
            " port2:=", LaunchConfiguration("port2"),
            " calibration_file:=", LaunchConfiguration("calibration_file"),
        ]),
        value_type=str,
    )
    diff_drive_args = ["--param-file", real_file, "--controller-ros-args",
                       ["-r ~/odom:=", LaunchConfiguration("odom_topic"),
                        " -p enable_odom_tf:=", LaunchConfiguration("odom_tf")]]
    driver_topics = LaunchConfiguration("driver_topics")
    # "--param", not "-p": the spawner would take "-p ..." as its own -p (--param-file)
    jsb_args = ["--controller-ros-args", ["--param use_local_topics:=", driver_topics]]
    urdf_states = PythonExpression(
        ["'/joint_state_broadcaster/joint_states' if '", driver_topics, "' == 'true' else '/joint_states'"])
    spawners = [
        Node(package="controller_manager", executable="spawner",
             arguments=[name, "--param-file", controllers_file, *extra], output="screen")
        for name, extra in (("joint_state_broadcaster", jsb_args), ("arms_controller", []),
                            ("diff_drive_controller", diff_drive_args))
    ]
    return LaunchDescription([
        DeclareLaunchArgument("port1", default_value="/dev/xlerobot_left", description="Bus 1: left arm"),
        DeclareLaunchArgument("port2", default_value="/dev/xlerobot_right", description="Bus 2: right arm + wheels"),
        DeclareLaunchArgument("calibration_file", default_value=CALIBRATION, description="LeRobot calibration"),
        DeclareLaunchArgument("update_rate", default_value="50",
                              description="Control loop (Hz); the twin runs 100, the buses' read + write time decides"),
        DeclareLaunchArgument("rviz", default_value="false", description="Open RViz"),
        DeclareLaunchArgument("odom_topic", default_value="/diff_drive_controller/odom",
                              description="Odometry topic (navigation: /odom, as wheel_odometry.py published it)"),
        DeclareLaunchArgument("odom_tf", default_value="true",
                              description="Publish odom -> base_footprint "
                                          "(false when robot_localization's EKF publishes it)"),
        DeclareLaunchArgument("driver_topics", default_value="false",
                              description="Also take and publish xlerobot_driver's topics (twin_bridge): "
                                          "joint_commands, driver-style joint_states, base_velocity"),
        DeclareLaunchArgument("twist_in", default_value="",
                              description="Plain Twist topic to stamp onto /diff_drive_controller/cmd_vel "
                                          "(navigation: cmd_vel)"),
        Node(package="xlerobot_hardware", executable="twist_stamper.py", output="screen",
             remappings=[("cmd_vel_in", LaunchConfiguration("twist_in")),
                         ("cmd_vel_out", "/diff_drive_controller/cmd_vel")],
             condition=IfCondition(PythonExpression(["'", LaunchConfiguration("twist_in"), "' != ''"]))),
        Node(package="xlerobot_hardware", executable="twin_bridge.py", output="screen",
             parameters=[PathJoinSubstitution([hardware_share, "config", "twin_bridge.yaml"]),
                         {"bridge_base": False, "driver_state": True, "odom_topic": LaunchConfiguration("odom_topic"),
                          "urdf_joint_states_topic": urdf_states}],
             condition=IfCondition(driver_topics)),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{"robot_description": robot_description}],
            remappings=[("joint_states", urdf_states)],
            output="screen",
        ),
        Node(
            package="controller_manager",
            executable="ros2_control_node",
            parameters=[ParameterFile(controllers_file),
                        {"update_rate": ParameterValue(LaunchConfiguration("update_rate"), value_type=int)}],
            output="screen",
            emulate_tty=True,
            on_exit=Shutdown(),
        ),
        *spawners,
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", PathJoinSubstitution([FindPackageShare("xlerobot_description"), "rviz", "display.rviz"])],
            condition=IfCondition(LaunchConfiguration("rviz")),
        ),
    ])
