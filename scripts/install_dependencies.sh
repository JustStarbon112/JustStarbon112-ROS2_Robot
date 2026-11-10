#!/usr/bin/env bash
set -euo pipefail

sudo apt-get update
sudo apt-get install -y \
  python3-colcon-common-extensions \
  python3-opencv \
  python3-pyqt5 \
  python3-serial \
  python3-yaml \
  ros-humble-cv-bridge \
  ros-humble-imu-tools \
  ros-humble-navigation2 \
  ros-humble-nav2-bringup \
  ros-humble-robot-state-publisher \
  ros-humble-rviz2 \
  ros-humble-robot-localization \
  ros-humble-slam-toolbox \
  ros-humble-joy

echo "Dependencies installed. Build with: source /opt/ros/humble/setup.bash && colcon build --symlink-install"
