ARG DISTRO=lyrical
FROM ros:${DISTRO}-ros-base
SHELL ["/bin/bash", "-c"]
RUN apt-get update && apt-get install -y --no-install-recommends \
    python3-colcon-common-extensions liburdfdom-tools \
    ros-${ROS_DISTRO}-controller-manager ros-${ROS_DISTRO}-diff-drive-controller \
    ros-${ROS_DISTRO}-joint-state-broadcaster ros-${ROS_DISTRO}-robot-state-publisher \
    ros-${ROS_DISTRO}-simulation-interfaces ros-${ROS_DISTRO}-diagnostic-msgs \
    ros-${ROS_DISTRO}-xacro ros-${ROS_DISTRO}-ros2controlcli ros-${ROS_DISTRO}-tf2-ros-py \
    && rm -rf /var/lib/apt/lists/*
WORKDIR /ws
COPY ros2 ros2
RUN source /opt/ros/$ROS_DISTRO/setup.bash && colcon build --base-paths ros2 \
    --event-handlers console_direct+ && source install/setup.bash && \
    for backend in vrchat gazebo; do \
      xacro ros2/vrchat_ros2_examples/urdf/diffbot.urdf.xacro backend:=$backend -o /ws/diffbot-$backend.urdf && \
      check_urdf /ws/diffbot-$backend.urdf || exit 1; \
    done
COPY tools tools
COPY tests tests
COPY samples samples
COPY LICENSE .
RUN source install/setup.bash && python3 -m unittest discover -s tests && \
    python3 tests/compare_urdf.py samples/diffbot.urdf diffbot-vrchat.urdf diffbot-gazebo.urdf
CMD ["bash", "-c", "source install/setup.bash && exec ros2 launch vrchat_ros2_examples diffbot.launch.py osc_host:=host.docker.internal listen_host:=0.0.0.0"]
