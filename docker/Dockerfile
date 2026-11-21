# Nihok on ROS 2 Jazzy (Ubuntu 24.04) with Gazebo Harmonic, RViz and the URDF tools.
# The workspace is mounted at /nihok_ws, so your edits are on your disk; the build output stays in the container's volumes.
FROM osrf/ros:jazzy-desktop

RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-jazzy-ros-gz \
        ros-jazzy-xacro \
        ros-jazzy-robot-state-publisher \
        ros-jazzy-joint-state-publisher \
        ros-jazzy-joint-state-publisher-gui \
        ros-jazzy-rviz2 \
        python3-colcon-common-extensions \
    && rm -rf /var/lib/apt/lists/*

COPY entrypoint.sh /entrypoint.sh
# build/ install/ log/ are volumes (see compose.yaml); making them here lets the ubuntu user write to them.
RUN chmod +x /entrypoint.sh \
    && mkdir -p /nihok_ws/build /nihok_ws/install /nihok_ws/log && chown -R ubuntu:ubuntu /nihok_ws \
    && echo '[ -f /nihok_ws/docker/bashrc ] && source /nihok_ws/docker/bashrc' >> /home/ubuntu/.bashrc

# ubuntu is UID 1000 like the usual desktop user, so files built here belong to you on the host.
USER ubuntu
WORKDIR /nihok_ws
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
