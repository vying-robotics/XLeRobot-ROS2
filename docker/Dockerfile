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
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ws
# Source ROS for every user (container runs as host user, see compose.yaml)
RUN echo "source /opt/ros/jazzy/setup.bash" >> /etc/bash.bashrc \
 && echo "[ -f /ws/install/setup.bash ] && source /ws/install/setup.bash" >> /etc/bash.bashrc
CMD ["bash"]
