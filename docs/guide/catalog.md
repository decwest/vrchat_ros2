# Plugin catalog

The converter reads selected Gazebo system and sensor declarations from URDF or expanded Xacro. Each entry maps to an implementation in the Unity editor, the avatar or ROS 2. Gazebo shared libraries are never loaded. The table describes the Hybrid path.

| System or sensor | Input | Output or behavior |
|---|---|---|
| [DiffDrive](motion.md#diffdrive) | Forward and yaw velocity | Planar differential motion |
| [MecanumDrive](motion.md#mecanumdrive) | Forward, lateral and yaw velocity | Omnidirectional body motion with command and odometry topic selection |
| [VelocityControl](motion.md#velocitycontrol) | Forward, lateral and yaw velocity | Omnidirectional motion |
| [OdometryPublisher](motion.md#odometrypublisher) | Integrated commands | Odometry and dynamic TF |
| [PosePublisher](motion.md#posepublisher) | Desktop marker, or Spout with RGB-D | Observed pose in the VRChat world |
| [LiDAR](sensors.md#lidar) | Planar `lidar`, `gpu_lidar` or Classic `ray` | Sparse LaserScan from colliders |
| [RGB-D camera](sensors.md#rgb-d-camera) | `rgbd_camera` or `camera` | Color, depth, calibration and point cloud |
| [Depth Scan](sensors.md#depth-scan) | Camera depth and optional height band | LaserScan projected from visible surfaces |

## Check compatibility

Run a trial conversion on a trusted URDF or Xacro. This example exercises the bundled Diffbot with a Gazebo hardware declaration and the front RGB-D camera. Run it from the repository root using the [setup environment](quickstart.md).

```powershell
& $py tools/prepare_robot.py ros2/vrchat_ros2_examples/urdf/diffbot.urdf.xacro --xacro --xacro-arg backend:=gazebo --name diffbot --menu Diffbot --drive differential --rgbd front --check
```

The check runs the converter and mesh processing in a temporary directory. It does not start Gazebo, Unity or VRChat. Xacro expansion can execute expressions, so use only trusted inputs. For a persistent build, remove `--check` and supply an output directory immediately after the source file. The generated package includes `compatibility.json` with the effective Hybrid profile and diagnostic entries.

| Status | Meaning | Example |
|---|---|---|
| SUPPORTED | Value or structure reused | Command topic or matching optical frame |
| ADAPTED | Backend-specific mapping or default | Camera resolution or planar drive |
| IGNORED | Setting has no effect on this path | Wheel radius, sensor update rate or controller hardware |
| REJECTED | CLI exits with an error before publishing a package | Incompatible optical transform or ambiguous drive |

The report covers drive plugins, sensor selection and settings, controller declarations and selected geometry conversions. It is not a general SDF validator or a guarantee of runtime behavior. The managed Hybrid path uses body velocity commands and omits the source ros2_control block. The separate Diffbot controller launch still uses its original Xacro. Explicitly choose the Hybrid drive if the only control source is ros2_control or an unknown simulator plugin.

A pre-existing `vrchat_camera_optical_frame` must be a fixed child of the selected camera mount with zero translation and roll, pitch, yaw of −π/2, 0, −π/2. If absent, the converter creates it.

## Configuration flow

1. Keep the Gazebo declarations in the source model. Add [visibility rules](visibility.md) only when needed.
2. Convert the model with `tools/prepare_robot.py`. Check the selected topics and effective limits.
3. Import the prepared model in Unity and use that same file in the [managed session](session.md).

Changing the sensor selection, pose, projection camera or visibility requires a new avatar build. A runtime depth height override only changes the ROS projection.
