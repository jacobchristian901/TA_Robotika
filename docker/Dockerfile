# Project line follower - turunan base image bersama (docker/Dockerfile.base -> robotics-base:humble).
# Base sudah berisi ROS 2 Humble, colcon, rviz2, Gazebo Classic + gazebo_ros_pkgs, Nav2, SLAM Toolbox, TurtleBot3.
# Di sini hanya ditambahkan yang khusus project ini (lihat README bagian 2).
FROM robotics-base:humble

USER root

# Paket apt khusus project (tidak ada di base):
#   xacro, robot_state_publisher : launch/sim.launch.py memproses URDF dan menerbitkannya
#   python3-numpy                : ir_sensor_node, pid, dan tes offline
#   python3-pil, poppler-utils   : maps/build_arena.py (PDF -> png via pdftoppm) dan tes offline
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-humble-xacro ros-humble-robot-state-publisher \
    python3-numpy python3-pil poppler-utils \
    && rm -rf /var/lib/apt/lists/*

# Alat offline (bukan runtime robot): maps/build_arena.py, maps/make_line_mesh.py, tests/ray_check.py.
# numpy dikunci <2 supaya tidak menimpa numpy bawaan apt yang dipakai paket ROS Humble.
RUN pip3 install --no-cache-dir "numpy<2" trimesh rtree opencv-python-headless mapbox-earcut

COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh

USER dev
WORKDIR /ws
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
