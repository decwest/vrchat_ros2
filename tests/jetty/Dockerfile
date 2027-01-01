# Build the ordinary Lyrical workspace first. Gazebo is optional for users.
ARG BASE=vrchat-ros2:desktop
FROM ${BASE}
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
    ros-lyrical-ros-gz-sim ros-lyrical-ros-gz-bridge ros-lyrical-gz-ros2-control \
    python3-numpy libgl1-mesa-dri libegl1 && rm -rf /var/lib/apt/lists/*
CMD ["bash", "/ws/tests/jetty/start.sh"]
