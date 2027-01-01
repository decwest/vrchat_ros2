#!/bin/bash
# Run in a disposable, isolated container.
set -eo pipefail
source /ws/install/setup.bash
cd /ws
export LIBGL_ALWAYS_SOFTWARE=1
export GZ_IP=127.0.0.1
export GZ_SIM_RESOURCE_PATH=/ws/tests/jetty
model=ros2/vrchat_ros2_examples
robot=${1:-diffbot}
extra=()
remaps=()
camera=/camera
file=/tmp/robot.urdf
if [[ $robot == diffbot ]]; then
  xacro $model/urdf/diffbot.urdf.xacro backend:=gazebo comparison:=true \
  camera_xyz:="0.06 0 0.04" controllers_file:="/ws/$model/config/controllers.yaml" -o /tmp/robot.urdf
else
  python3 tests/jetty/catalog.py "$robot"
  extra=('/bench_cmd@geometry_msgs/msg/Twist]gz.msgs.Twist' '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry')
  file=/tmp/bench.urdf
  if [[ $robot == pr2 ]]; then
    file=/tmp/bench.sdf
    remaps=(-r /scan:=/base_scan)
    camera=/vrchat/camera
  fi
fi
rgbd=()
if [[ $robot != burger ]]; then
  rgbd=(
  '/camera/image@sensor_msgs/msg/Image[gz.msgs.Image'
  '/camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image'
  '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo'
  '/camera/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked'
  )
fi
gz sim -s -r -v 3 --headless-rendering /ws/tests/jetty/room.sdf >/tmp/sim.log 2>&1 &
server=$!
ros2 run ros_gz_bridge parameter_bridge \
  '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock' \
  "${extra[@]}" "/$robot/pose@geometry_msgs/msg/PoseStamped[gz.msgs.Pose" \
  '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan' \
  "${rgbd[@]}" \
  --ros-args -r /camera/image:=$camera/color/image_raw -r /camera/depth_image:=$camera/depth/image_raw \
  -r /camera/camera_info:=/_jetty/info -r /camera/points:=/_jetty/points \
  -r /$robot/pose:=/_jetty/pose "${remaps[@]}" >/tmp/bridge.log 2>&1 &
python3 tests/jetty/adapter.py "$robot" >/tmp/adapter.log 2>&1 &
adapter=$!
# This fixture always starts at world (0,0,0), yaw zero. Do not correct wheel drift.
ros2 run tf2_ros static_transform_publisher --frame-id world --child-frame-id odom \
  --ros-args -p use_sim_time:=true >/tmp/anchor.log 2>&1 &
python3 -c 'import yaml; yaml.safe_dump({"robot_state_publisher": {"ros__parameters": {"robot_description": open("/tmp/robot.urdf").read(), "use_sim_time": True}}}, open("/tmp/rsp.yaml","w"))'
ros2 run robot_state_publisher robot_state_publisher --ros-args --params-file /tmp/rsp.yaml >/tmp/rsp.log 2>&1 &
ros2 run ros_gz_sim create -world bench -file "$file" -name "$robot" -z 0.001
if [[ $robot == diffbot ]]; then
  ros2 run controller_manager spawner joint_state_broadcaster --param-file "$model/config/controllers.yaml"
  ros2 run controller_manager spawner diff_drive_controller --param-file "$model/config/controllers.yaml" --controller-ros-args "-r ~/cmd_vel:=/cmd_vel -r ~/odom:=/odom -p base_frame_id:=base_footprint"
fi
kill -0 "$adapter"
echo READY
wait -n "$server" "$adapter"
