FROM ros:humble-ros-base-jammy

ENV DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-lc"]

RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential git i2c-tools python3-colcon-common-extensions python3-opencv python3-serial python3-smbus \
      ros-humble-cv-bridge ros-humble-joy \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /robot_ws
RUN git clone --depth 1 https://github.com/Slamtec/sllidar_ros2.git /robot_ws/src/sllidar_ros2 \
    && source /opt/ros/humble/setup.bash \
    && colcon build --merge-install --packages-select sllidar_ros2 --cmake-args -DCMAKE_BUILD_TYPE=Release
COPY src/mecanum_robot /robot_ws/src/mecanum_robot
RUN source /opt/ros/humble/setup.bash \
    && source /robot_ws/install/setup.bash \
    && colcon build --merge-install --packages-select mecanum_robot

COPY pi/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]
CMD ["ros2", "launch", "mecanum_robot", "robot.launch.py"]
