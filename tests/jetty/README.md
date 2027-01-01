# Diffbot comparison on ROS 2 Lyrical

This optional bench runs a real Gazebo Jetty server in an isolated Docker container. The PC VRChat test runs separately. Both read `ros2/vrchat_ros2_examples/urdf/diffbot.urdf.xacro` with `comparison:=true`. No Gazebo process or package is needed for ordinary VRChat use.

## Headless Jetty

From the checkout root in PowerShell, build the ordinary Lyrical image and its optional extension. Use a fresh container per run.

```powershell
docker build -t vrchat-ros2:desktop .
docker build -f tests/jetty/Dockerfile -t vrchat-ros2:jetty .
docker run -d --rm --network none --name diffbot-jetty vrchat-ros2:jetty
docker logs -f diffbot-jetty
```

When both controllers are active and the log says READY, exit the log viewer with Ctrl+C. In a second terminal you can also inspect /tmp/sim.log, /tmp/rsp.log and /tmp/bridge.log inside the container.

```powershell
docker exec diffbot-jetty bash -c 'source install/setup.bash && python3 tests/jetty/compare.py gazebo --drive'
docker stop diffbot-jetty
```

The fixture adds inertia, two low-friction support contacts and a forward scanner. The server runs physics and Ogre 2 sensors with software rendering. Gazebo uses gz_ros2_control and the shared wheel controller settings. The bridge supplies simulation time and sensor topics. The Gazebo PosePublisher streams the model pose at up to 30 Hz. The wall starts at x = 2.50 m. The scanner and camera are 0.12 and 0.18 m ahead of the base, respectively. Initial central ranges should be about 2.38 and 2.32 m.

## PC VRChat

Use the Python environment and test project from the [quickstart](../../docs/guide/quickstart.md). Generate a Hybrid avatar from the same source. Build it locally with the prepared URDF, then wear it in a private instance.

```powershell
& $py tools/prepare_robot.py ros2/vrchat_ros2_examples/urdf/diffbot.urdf.xacro ../bench --xacro --xacro-arg comparison:=true --xacro-arg "camera_xyz:=0.06 0 0.04" --drive differential --name diffbot --menu Diffbot --lidar laser --rgbd front
$model = "../bench/vrchat_ros2_examples/urdf/diffbot.urdf"
& $py tools/bringup.py $model --image vrchat-ros2:desktop --name diffbot-vrc
```

Turn on OSC and Spout Stream. Use a flat private floor with at least 1 m clear around the robot and a full-height wall 2–3 m ahead. In another PowerShell window check for PAUSED and ready and inspect a stationary sample first.

```powershell
docker exec diffbot-vrc bash -c 'source install/setup.bash && ros2 run vrchat_ros2_bridge sim status && python3 tests/jetty/compare.py vrchat'
```

Only run the next command with the area clear. There is no obstacle avoidance. Use `sim pause` in another terminal to interrupt. Stop releases the anchor.

```powershell
docker exec diffbot-vrc bash -c 'source install/setup.bash && ros2 run vrchat_ros2_bridge sim play && python3 tests/jetty/compare.py vrchat --drive; ros2 run vrchat_ros2_bridge sim pause'
docker exec diffbot-vrc bash -c 'source install/setup.bash && ros2 run vrchat_ros2_bridge sim stop'
docker stop diffbot-vrc
```

## Shared ROS 2 interface

The comparison client uses the same topic names and frame checks in both runs. Jetty uses simulation time. Hybrid uses the host clock and adds a readiness check. No shared world asset is required.

| Topic | Type | Frame or convention |
| --- | --- | --- |
| `/cmd_vel` | geometry_msgs/TwistStamped | base_link, +X forward, +Z left turn |
| `/odom` | nav_msgs/Odometry | odom → base_footprint |
| `/world/pose` | geometry_msgs/PoseStamped | world, measured independently of odometry |
| `/scan` | sensor_msgs/LaserScan | laser_link, 19 rays |
| `/camera/{color,depth}/image_raw` | sensor_msgs/Image | rgb8 and 32FC1 metres |
| `/camera/{color,depth}/camera_info` | sensor_msgs/CameraInfo | 80 × 60, principal point (39.5, 29.5) |
| `/camera/points` | sensor_msgs/PointCloud2 | organized XYZRGB |

Both trees connect `world → odom → base_footprint → base_link`. The fixed base height comes from the wheel radius (0.08 m). The bench starts at the world origin with zero yaw, so its static world-to-odom transform is identity. Hybrid establishes the transform at the observed anchor. Use the measured pose to evaluate drift. Hybrid also publishes the same measurement on the legacy `/vrchat/pose` topic.

All camera messages use `vrchat_camera_optical_frame` (+X right, +Y down, +Z forward). In the Jetty 10.7 fixture, the native cloud had forward/left/up coordinates despite its optical label. The bench-only adapter rotates XYZ to (−Y, −Z, X), preserves packed color, centers calibration on integer pixel indices and maps the bench pose to world. Recheck these assumptions when changing Gazebo versions or cameras. The client checks the projection of pixel (40, 30) and compares cloud Z to depth at matching timestamps before driving.

## Reading the results

The same client commands 0.2 m/s forward, reverse, then 15 degrees/s left and right, each for two seconds on the backend clock. Each sample follows a stationary interval. Compare relative [x metres, y metres, yaw degrees] from the initial pose, not the absolute origins of the two worlds. Check odometry against TF and independently against world motion. Both comparison models use base_footprint as the odometry child. Both camera and scanner frames must be reachable. The Hybrid controller integrates commanded planar velocity and uses a shader to observe the resulting pose. Its odometry does not measure wheel contact.

Compare changes in range on the straight segments. The center_m value is the last finite central scan hit, with age_s in seconds. VRChat updates lidar on changes, so old hits are not current measurements. depth_m is the central depth pixel. Depth and collider geometry can differ. Points counts cloud slots, not necessarily valid points. Each JSON line contains only numeric measurements and metadata. Do not assume sensor streams are synchronized across backends.

## Phase 10.3 checks

The isolated Jetty run measured 0.3915 m forward and 26.94° left against 0.4000 m and 30° of odometry. At startup the center cloud Z and image depth were both 2.32 m. A separate ROS 2 Hybrid run used synthetic OSC and RGB-D packets at a translated and rotated origin. This checks the ROS integration only. The live VRChat results below predate the shared frame and topic checks.

## Phase 10.2 observations

One matched run used ROS 2 Lyrical, Jetty (gz-sim 10.7.0) and PC VRChat with the local SDK build, OSC and Spout. Each command was held for two seconds on its own backend clock. The targets were a simulated wall in Gazebo and a different surface in an existing VRChat world. Magnitudes below describe a single run and are not accuracy specifications.

| Measurement | Jetty | Hybrid |
|---|---:|---:|
| Forward odometry and TF (m) | 0.40000 | 0.40028 |
| Forward world displacement (m) | 0.39151 | 0.40028 |
| Left yaw from odometry and TF (degrees) | 30.000 | 30.001 |
| Left yaw in world (degrees) | 26.937 | 30.001 |
| Forward change in center laser range (m) | 0.39153 | 0.40014 |
| Forward change in center depth (m) | 0.39151 | 0.40000 |
| Final heading relative to start (degrees) | -0.026 | -0.006 |

The two TF trees returned identical base_link-relative laser and camera positions. Both reported 80 by 60 RGB and depth, fx about 51.96 px and 4800 organized cloud slots. The difference between Jetty wheel odometry and model motion was repeatable in a second run. This test does not isolate its cause.

Hybrid had no fresh central ray at the stationary start. The first and last finite hits during the forward leg were 0.970 and 0.570 m. Depth went from 1.340 to 0.940 m. Laser timestamps predate the stopped snapshots, so use changes over the motion rather than interpreting the last hit as a new sample. The raw 0.37 m separation has the opposite sign to the 0.06 m expected for a shared perpendicular plane. The operator confirmed all four motions and reported a step or protrusion at the bottom of the wall. The laser was 4 cm below the camera, so they may have observed different surfaces. Compare collider geometry and rendered surfaces on an uninterrupted wall before applying any calibration.
