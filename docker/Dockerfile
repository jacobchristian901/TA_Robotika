# Project line follower - turunan base image bersama (ROS 2 Humble + Gazebo + TurtleBot3)
FROM robotics-base:humble

USER root

RUN apt-get update && apt-get install -y --no-install-recommends ros-humble-xacro ros-humble-robot-state-publisher ros-humble-joint-state-publisher python3-numpy python3-pil poppler-utils && rm -rf /var/lib/apt/lists/*

COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh

USER dev
WORKDIR /ws
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
