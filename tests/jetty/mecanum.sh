#!/bin/bash
# Disposable Jetty container only. Use loopback for ROS, OSC and Gazebo.
set -eo pipefail
source /ws/install/setup.bash
export GZ_IP=127.0.0.1
cd /ws
python3 tests/jetty/mecanum.py --prepare "$@"
gz sim -s -r /tmp/cart.sdf >/tmp/sim.log 2>&1 &
ros2 run ros_gz_bridge parameter_bridge \
  '/cart/drive@geometry_msgs/msg/Twist]gz.msgs.Twist' \
  '/cart/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry' \
  --ros-args -r /cart/drive:=/jetty/drive -r /cart/odom:=/jetty/odom >/tmp/bridge.log 2>&1 &
ros2 launch vrchat_ros2_examples robot.launch.py model_file:=/tmp/cart.urdf osc_port:=19000 >/tmp/cart.log 2>&1 &
python3 tests/jetty/mecanum.py "$@" || { tail -n 20 /tmp/{sim,bridge,cart}.log; exit 1; }
