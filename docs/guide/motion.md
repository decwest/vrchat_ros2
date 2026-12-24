# Motion and pose

## DiffDrive

Use one Gazebo drive plugin. The converter accepts the `gz::sim::systems::` and `ignition::gazebo::systems::` prefixes.

```xml
<gazebo>
  <plugin filename="gz-sim-diff-drive-system" name="gz::sim::systems::DiffDrive">
    <left_joint>wheel_left_joint</left_joint>
    <right_joint>wheel_right_joint</right_joint>
    <wheel_separation>0.16</wheel_separation>
    <wheel_radius>0.033</wheel_radius>
    <topic>/cmd_vel</topic>
    <odom_topic>/odom</odom_topic>
  </plugin>
</gazebo>
```

Hybrid reads the topic names and accepts `geometry_msgs/msg/TwistStamped` with `linear.x` in m/s and `angular.z` in rad/s. Lateral commands are rejected. The avatar moves as a rigid body. Wheel geometry, contact forces and torque do not enter this calculation.

## VelocityControl

Use `gz::sim::systems::VelocityControl` for omnidirectional bases. The `topic` field selects the command topic. Positive `linear.y` moves left in the robot frame. If the source has no supported drive plugin, `--drive omni` selects this mode. The fallback is differential drive.

## OdometryPublisher

The managed session integrates commanded motion. The `odom_topic` field selects the `nav_msgs/msg/Odometry` output. The default is `/odom` with TF from `odom` to `base_footprint`. Conflicting topic declarations fail conversion.

## PosePublisher

Select `--pose` or declare a Gazebo PosePublisher. RGB-D also enables pose. The shader encodes the rendered robot pose in the VRChat stream camera. The Windows receiver decodes it and ROS 2 publishes `geometry_msgs/msg/PoseStamped` on `/vrchat/pose`. Compare changes relative to the starting pose when checking odometry. This observation covers the robot and does not report participant poses or every robot link.

Motion is limited to ±5 m along each planar axis from the anchor. The wearer's walking distance is independent of this limit.
