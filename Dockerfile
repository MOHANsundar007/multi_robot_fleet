# multi_robot_fleet - ROS 2 Humble + Gazebo Classic 11 + Nav2
FROM osrf/ros:humble-desktop-full

ENV DEBIAN_FRONTEND=noninteractive \
    TURTLEBOT3_MODEL=waffle \
    RCUTILS_COLORIZED_OUTPUT=1

RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-humble-navigation2 \
      ros-humble-nav2-bringup \
      ros-humble-nav2-mppi-controller \
      ros-humble-gazebo-ros-pkgs \
      ros-humble-turtlebot3-description \
      ros-humble-slam-toolbox \
      ros-humble-rosbridge-suite \
      ros-humble-xacro \
      ros-humble-teleop-twist-keyboard \
      python3-colcon-common-extensions \
      python3-numpy python3-scipy python3-matplotlib python3-yaml python3-pytest \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /fleet_ws
COPY fleet_ws/src ./src
RUN . /opt/ros/humble/setup.sh && colcon build --event-handlers console_cohesion+

COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh
EXPOSE 8080 9090
ENTRYPOINT ["/entrypoint.sh"]
CMD ["ros2", "launch", "fleet_bringup", "fleet.launch.py", "headless:=true"]
