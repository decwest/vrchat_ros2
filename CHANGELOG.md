# Changelog

## v0.1.0 (2026-12-25)

Bring a mobile robot into an existing VRChat world and drive it from the avatar menu or ROS 2. This first release runs on PC VRChat for Windows. No world modifications or Gazebo process are required.

### Try it

Start with [AI-Assisted Setup](https://decwest.github.io/vrchat_ros2/guide/ai-setup.html) or [drive PR2 manually](https://decwest.github.io/vrchat_ros2/guide/quickstart.html). The first drive uses the VRChat SDK sample avatar and a sensor-free PR2. You can test it locally without uploading an avatar, installing ROS 2 or starting Docker.

To reproduce this release, use Git to check out the tag and follow the guide from the virtual environment step.

```powershell
git clone --branch v0.1.0 https://github.com/decwest/vrchat_ros2.git
Set-Location vrchat_ros2
```

### Included

- **Robot import.** Prepare PR2, TurtleBot3 Burger or your own URDF/Xacro. The converter reads [selected Gazebo declarations](https://decwest.github.io/vrchat_ros2/guide/catalog.html), simplifies meshes and builds a rigid robot for a Unity avatar.
- **Motion and control.** Switch between standalone menu controls and ROS 2 over OSC. Use differential or omnidirectional drive, odometry, TF and the simulation services under `/vrchat` to play, pause, reset or stop the robot.
- **Sensors.** Publish a sparse planar laser scan, observed robot pose, RGB-D images, colored point clouds and depth scans with optional height limits. Inspect the data in RViz2.
- **Setup tools.** Use the repository's setup skill, the local Unity batch helper and `tools/doctor.py --json` to check your environment.

### Compatibility and limitations

- Tested with Unity 2022.3.22f1, VRChat SDK Base and Avatars 3.10.7, and Windows Python 3.12. The live ROS 2 workflow uses Lyrical with Docker Desktop and WSL 2. CI also covers Jazzy and Humble with simulated peers. See [Requirements](https://decwest.github.io/vrchat_ros2/guide/requirements.html).
- Travel is limited to ±5 m per planar axis from the anchor. Obstacles do not physically stop the robot. Pausing affects only the robot.
- The laser reports changes and can go stale at rest. Pose and RGB-D require a working Spout stream. Treat missing observations as unknown.
- Local SDK test avatars are visible only to the wearer. Shared tests require an uploaded avatar. Remote participants may need an avatar reload to see the same robot state.

The source archives include the ROS 2 packages, Unity editor package and setup tools. Obtain avatars and robot models separately. The MIT license covers the project's original code and documentation text. See [third-party content](https://decwest.github.io/vrchat_ros2/guide/credits.html) for model and screenshot terms.
