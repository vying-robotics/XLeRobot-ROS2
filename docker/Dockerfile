# Development image: ROS 2 Jazzy (Ubuntu 24.04), the same ROS 2 version the Jetson runs natively (JetPack 7.2).
FROM osrf/ros:jazzy-desktop

ARG DEBIAN_FRONTEND=noninteractive

# Packages this project builds on: ros2_control, Nav2, mapping/localization, URDF tools, WebUI bridge
RUN apt-get update && apt-get install -y --no-install-recommends \
      python3-colcon-common-extensions \
      ros-jazzy-ros2-control \
      ros-jazzy-ros2-controllers \
      ros-jazzy-xacro \
      ros-jazzy-joint-state-publisher-gui \
      ros-jazzy-navigation2 \
      ros-jazzy-nav2-bringup \
      ros-jazzy-slam-toolbox \
      ros-jazzy-robot-localization \
      ros-jazzy-foxglove-bridge \
      ros-jazzy-joy \
      ros-jazzy-mujoco-ros2-control \
      ros-jazzy-teleop-twist-keyboard \
      python3-pip \
    && rm -rf /var/lib/apt/lists/*

# LeRobot in the same Python as ROS 2, for xlerobot_driver and the leader-arm publisher.
# CPU-only PyTorch keeps the image smaller: training runs in the workstation's conda env, not here.
RUN pip install --no-cache-dir --break-system-packages --ignore-installed \
      --extra-index-url https://download.pytorch.org/whl/cpu \
      "torch==2.15.0+cpu" "torchvision==0.29.2+cpu" "lerobot[feetech]==0.7.0"
# --ignore-installed: pip can't uninstall Debian-managed packages (e.g. packaging) that ROS installed; it puts
# newer copies in /usr/local instead, which take precedence. Checked: rclpy pub/sub, tf2 and sensor_msgs_py work with numpy 2.2.

WORKDIR /ws
# Source ROS for every user (container runs as host user, see compose.yaml)
RUN echo "source /opt/ros/jazzy/setup.bash" >> /etc/bash.bashrc \
 && echo "[ -f /ws/install/setup.bash ] && source /ws/install/setup.bash" >> /etc/bash.bashrc
CMD ["bash"]
