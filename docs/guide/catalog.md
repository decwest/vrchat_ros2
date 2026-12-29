# Plugin catalog

The converter reads selected Gazebo system and sensor declarations from URDF or expanded Xacro. Each entry maps to an implementation in the Unity editor, the avatar or ROS 2. Gazebo shared libraries are never loaded. The table describes the Hybrid path.

| System or sensor | Input | Output or behavior |
|---|---|---|
| [DiffDrive](motion.md#diffdrive) | Forward and yaw velocity | Planar differential motion |
| [VelocityControl](motion.md#velocitycontrol) | Forward, lateral and yaw velocity | Omnidirectional motion |
| [OdometryPublisher](motion.md#odometrypublisher) | Integrated commands | Odometry and dynamic TF |
| [PosePublisher](motion.md#posepublisher) | Desktop marker, or Spout with RGB-D | Observed pose in the VRChat world |
| [LiDAR](sensors.md#lidar) | Planar `lidar`, `gpu_lidar` or Classic `ray` | Sparse LaserScan from colliders |
| [RGB-D camera](sensors.md#rgb-d-camera) | `rgbd_camera` or `camera` | Color, depth, calibration and point cloud |
| [Depth Scan](sensors.md#depth-scan) | Camera depth and optional height band | LaserScan projected from visible surfaces |

## Configuration flow

1. Keep the Gazebo declarations in the source model. Add [visibility rules](visibility.md) only when needed.
2. Convert the model with `tools/prepare_robot.py`. Check the selected topics and effective limits.
3. Import the prepared model in Unity and use that same file in the [managed session](session.md).

Changing the sensor selection, pose, projection camera or visibility requires a new avatar build. A runtime depth height override only changes the ROS projection.
