#!/bin/bash
# Run in a disposable, isolated container.
set -eo pipefail
source /ws/install/setup.bash
cd /ws
export LIBGL_ALWAYS_SOFTWARE=1
export GZ_IP=127.0.0.1
export GZ_SIM_RESOURCE_PATH=/ws/tests/jetty
model=ros2/vrchat_ros2_examples
xacro $model/urdf/diffbot.urdf.xacro backend:=gazebo comparison:=true \
  camera_xyz:="0.06 0 0.04" controllers_file:="/ws/$model/config/controllers.yaml" -o /tmp/robot.urdf
gz sim -s -r -v 3 --headless-rendering /ws/tests/jetty/room.sdf >/tmp/sim.log 2>&1 &
server=$!
ros2 run ros_gz_bridge parameter_bridge \
  '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock' \
  '/diffbot/pose@geometry_msgs/msg/PoseStamped[gz.msgs.Pose' \
  '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan' \
  '/camera/image@sensor_msgs/msg/Image[gz.msgs.Image' \
  '/camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image' \
  '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo' \
  '/camera/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked' \
  --ros-args -r /camera/image:=/camera/color/image_raw -r /camera/depth_image:=/camera/depth/image_raw \
  -r /camera/camera_info:=/_jetty/info -r /camera/points:=/_jetty/points \
  -r /diffbot/pose:=/_jetty/pose >/tmp/bridge.log 2>&1 &
python3 tests/jetty/adapter.py >/tmp/adapter.log 2>&1 &
# This fixture always starts at world (0,0,0), yaw zero. Do not correct wheel drift.
ros2 run tf2_ros static_transform_publisher --frame-id world --child-frame-id odom \
  --ros-args -p use_sim_time:=true >/tmp/anchor.log 2>&1 &
python3 -c 'import yaml; yaml.safe_dump({"robot_state_publisher": {"ros__parameters": {"robot_description": open("/tmp/robot.urdf").read(), "use_sim_time": True}}}, open("/tmp/rsp.yaml","w"))'
ros2 run robot_state_publisher robot_state_publisher --ros-args --params-file /tmp/rsp.yaml >/tmp/rsp.log 2>&1 &
ros2 run ros_gz_sim create -world bench -file /tmp/robot.urdf -name diffbot -z 0.001
ros2 run controller_manager spawner joint_state_broadcaster --param-file "$model/config/controllers.yaml"
ros2 run controller_manager spawner diff_drive_controller --param-file "$model/config/controllers.yaml" --controller-ros-args "-r ~/cmd_vel:=/cmd_vel -r ~/odom:=/odom -p base_frame_id:=base_footprint"
echo READY
wait "$server"
