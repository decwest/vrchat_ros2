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

## PR2 and TurtleBot3 Burger

Use the same optional Jetty image as above, rebuilt with the current tests and samples. Generate the profiles outside the checkout. The Burger wheel test also needs the original hash-checked URDF because the Hybrid export removes inertia and collisions.

```powershell
& $py samples/pr2.py ../bench-pr2 --lidar --rgbd --depth-scan-height 0.20 0.40
& $py samples/turtlebot3_burger.py ../bench-burger --lidar --pose
& $py tests/jetty/burger_source.py ../bench-burger/original.urdf
$pr2 = (Resolve-Path ../bench-pr2/pr2_description/urdf/pr2.urdf).Path
$burger = (Resolve-Path ../bench-burger/turtlebot3_description/urdf/turtlebot3_burger.urdf).Path
$original = (Resolve-Path ../bench-burger/original.urdf).Path
docker run -d --rm --network none --name pr2-jetty -v "${pr2}:/model.urdf:ro" vrchat-ros2:jetty bash tests/jetty/start.sh pr2
docker run -d --rm --network none --name burger-jetty -v "${burger}:/model.urdf:ro" -v "${original}:/original.urdf:ro" vrchat-ros2:jetty bash tests/jetty/start.sh burger
```

Wait for READY in each log. Each container has its own world and ROS graph.

```powershell
foreach ($name in 'pr2-jetty','burger-jetty') {
  docker exec $name bash -c 'source install/setup.bash && python3 tests/jetty/compare.py gazebo --model /model.urdf --drive > /tmp/run.jsonl'
  if ($LASTEXITCODE) { throw "Drive failed in $name" }
  $robot = $name.Split('-')[0]
  docker exec $name python3 tests/jetty/verify.py $robot /tmp/run.jsonl
  if ($LASTEXITCODE) { throw "Check failed in $name" }
  docker stop $name
}
```

| Profile | Jetty drive | Scan topic and frame | RGB-D |
| --- | --- | --- | --- |
| PR2 | VelocityControl, OdometryPublisher | /base_scan, base_laser_link | /vrchat/camera, 160 × 120 |
| Burger | DiffDrive, two physical wheels | /scan, base_scan | None |

PR2 uses a rigid gravity-free SDF body with sensors placed using the prepared URDF's fixed transforms, including head tilt. This checks body motion, mounting geometry and sensor output. It does not exercise articulated dynamics, self-occlusion or the original PR2 controllers. Burger expands the pinned ROBOTIS description with the shared Burger Xacro, retaining collisions, wheel joints and inertias while omitting visual meshes. Both use the prepared URDF for robot_state_publisher. The bench converts stamped velocity to native Twist with a 300 ms timeout and broadcasts the odometry transform from Gazebo odometry. Compare against model pose for an independent measurement.

For live tests follow the PC steps above with the matching avatar and prepared model. Append `--model /model.urdf` to the comparison command. PR2 adds left and right 30 cm strafes before turning. Burger has no depth guard. After confirming clearance manually, add `--clear-floor` to its drive command. A Burger built without `--pose` can still check odometry, TF below odom and laser readings. Its live world field is null. Neither robot avoids obstacles.

### Catalog results (Phase 10.4)

The Jetty checker uses the known 2.5 m wall, the laser offset and measured yaw to predict the central range at each stop. Its regression thresholds are 15 mm for range and depth change, 20 mm for planar displacement and 4° for heading (including Diffbot wheel slip). Only apply these checks to the supplied room.

| Jetty model | Forward | Lateral | Left turn | Center scan before → after forward |
| --- | ---: | ---: | ---: | ---: |
| PR2 | 400.0 mm | 300.0 mm | 29.97° | 2.225 → 1.825 m |
| Burger | 399.5 mm | — | 30.02° | 2.533 → 2.134 m |

PR2 yielded 401 matching center depth/cloud pairs. Burger published no camera stream. Separate isolated Hybrid sessions exercised both prepared profiles with a simulated OSC peer and synthetic observations, including world pose on Burger. These runs check the ROS path only.

### Live PC PR2 Sensors

The local PR2 Sensors avatar and Jetty fixture used the same fixed sensor mounts, 160 × 120 camera and 19 laser rays. This older avatar uses a 0.02 m laser minimum and center-row depth scan. The Jetty profile specifies 0.08 m and a height band. This comparison covers the base laser and RGB-D topics, not near-limit behavior or the derived depth scan.

| Relative to the start of each run | Jetty | PC VRChat |
| --- | ---: | ---: |
| Forward X (mm) | 400.00 | 399.96 |
| Left strafe Y (mm) | 300.00 | 300.68 |
| Left yaw (°) | 29.970 | 30.063 |
| Final planar residual (mm) | 0.60 | 0.69 |
| Final yaw residual (°) | 0.000 | 0.059 |

The same client sampled seven stops including the start. The maximum difference between relative world poses was 1.28 mm in the plane and 0.094° in yaw. Odometry and its TF agreed at every stop. These single-run differences do not establish absolute accuracy. The Jetty fixture uses body velocity control and the two rooms have different wall distances.

The live run received 485 scans and 596 synchronized depth/cloud pairs. At every paired center pixel, optical Z agreed with depth. At rest after the drive, all 87 paired messages on `/world/pose` and `/vrchat/pose` were identical. The center depth decreased from 2.690 to 2.288 m during the forward leg.

For the two straight stops, transform the central laser hit and center optical point into `base_footprint` using the URDF mounts, including the 0.10 rad downward camera pitch. Their forward coordinates differed by 0.63 and 0.96 mm in VRChat. This checks consistency on the observed wall only. The laser hits were already 0.74–0.75 s old at sampling, beyond the 0.25 s validity window. The two sensors see different heights and cannot be assumed to hit the same surface.

### Live PC Burger Sensors

This local avatar has a 19-ray laser and no PosePublisher. Spout was off. Both runs used the same comparison client with the respective prepared URDF. In each case the scan frame was `base_scan`, 32 mm behind and 172 mm above `base_link`. The common TF path was `odom → base_footprint → base_link → base_scan`. No measured world pose or world-to-odom transform was available on this avatar.

| Measurement | Jetty | PC VRChat |
| --- | ---: | ---: |
| Forward odometry (mm) | 400.00 | 400.07 |
| Center range increase from forward to reverse endpoint (mm) | 399.02 | 400.07 |
| Left yaw relative to start, odometry (°) | 29.970 | 29.998 |
| Final yaw relative to start, odometry (°) | −0.030 | −0.078 |

The operator confirmed all four moves and the return to following after release. The comparison received 348 live scans. A separate subscriber recorded 1,097 matching timestamps on odometry and the odom-to-base_footprint transform. Planar position and yaw agreed at every pair. These streams share their motion source.

For a separate geometric check, use the last scan of each moving leg. Convert the nine central rays (−40° through +40°) to planar points and fit a line by orthogonal least squares. Choose the wall normal pointing forward. After reversing, turning left and turning right, its bearing was +4.299°, −25.699° and +4.378°, respectively. This implies turns of +29.998° and −30.076° relative to the wall. The central return increased from 1.0916 to 1.4917 m while reversing. The initial stationary scan was unavailable. The last changes were 0.75–0.77 s old at the stopped snapshots, so these are retrospective checks only. A single wall cannot establish absolute position or drift parallel to it.

## MecanumDrive comparison

After rebuilding both images, run the isolated bench with:

```powershell
docker run --rm --network none vrchat-ros2:jetty bash tests/jetty/mecanum.sh
```

The test reads Jetty's bundled `mecanum_drive.sdf` locally and removes visuals to avoid remote mesh downloads. It runs the four-wheel Gazebo system and copies the same plugin declaration into a minimal URDF for Hybrid conversion. This tests declaration reuse only. The converter still requires URDF or Xacro as input.

The client sends identical body velocities to the two ROS endpoints. The Gazebo bridge uses Twist on a separate ROS topic while Hybrid uses TwistStamped on `/cart/drive`. Jetty wheel odometry and Hybrid integrated odometry are checked against the expected planar motion for left, right and combined X/Y/yaw commands. Each leg lasts approximately two seconds. The limits are 30 mm and 0.05 rad per leg to allow for scheduling and the different clocks. This test uses loopback, without a VRChat client or measured avatar pose.

## Signed drive limits

Run these in separate disposable Jetty containers after rebuilding both images.

```powershell
docker run --rm --network none vrchat-ros2:jetty bash tests/jetty/mecanum.sh --limits DiffDrive
docker run --rm --network none vrchat-ros2:jetty bash tests/jetty/mecanum.sh --limits MecanumDrive
```

The harness uses the installed diff_drive and mecanum_drive worlds. It sets odometry to 50 Hz and shares the [asymmetric limits](../../docs/guide/motion.md#velocity-and-acceleration-limits) with Hybrid. For each enabled axis, it requests positive motion beyond the configured speed cap, reverses, then holds zero. Compare the two plateaus, slopes inside each ramp and final stop in each backend's odometry clock. Filtering and scheduling can affect transient samples. This measures controller behavior, without an avatar or wheel-ground pose measurement.

### Live PC Burger acceleration comparison (Phase 10.5.2.1)

On PC VRChat with Burger Sensors, OSC on and Spout off, both DiffDrive
configurations limited speed to +/-0.20 m/s. Only the second limited
acceleration to +/-0.20 m/s^2. Each leg commanded +0.20 or -0.20 m/s for
2 s, then streamed zero for 1.85 s. Values are mean magnitudes over two
round trips (four legs) per configuration, facing a stationary wall.

| Measurement | No acceleration limit | Acceleration limited |
| --- | ---: | ---: |
| LiDAR displacement at 1 s | 19.45 cm | 9.54 cm |
| LiDAR displacement after zero command | 0.44 cm | 10.47 cm |
| Total LiDAR displacement per leg | 39.89 cm | 40.03 cm |
| Odometry displacement after zero command | 0.07 cm | 10.02 cm |
| First odometry speed below 0.001 m/s after zero | Next sample | 1.01 s |

The center beam reports changes. Distances use the first finite reading
per leg and include sampling and transport delay. Odometry and TF agreed
on x across 1,682 paired samples. In a separate visual replay of one round
trip per setting, the operator reported smoother motion on the second
(acceleration-limited) run. At this speed, allow about 10 cm for braking
with the limiter and keep publishing zero through the ramp.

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

The isolated Jetty run measured 0.3915 m forward and 26.94° left against 0.4000 m and 30° of odometry. At startup the center cloud Z and image depth were both 2.32 m. A separate ROS 2 Hybrid run used synthetic OSC and RGB-D packets at a translated and rotated origin. This checks the ROS integration only. See Phase 10.3.1 for the corresponding live VRChat test.

## Phase 10.3.1 live PC VRChat check

The existing local Diffbot avatar used the same prepared model as the new comparison build (verified after ignoring XML ordering). The same comparison client ran on both systems. These are single-run displacements relative to each starting pose, with different walls and clocks.

| Measurement | Jetty 10.7 | Live Hybrid |
| --- | ---: | ---: |
| Forward odometry (m) | 0.4000 | 0.4005 |
| Forward world displacement (m) | 0.3915 | 0.4005 |
| Decrease in center depth (m) | 0.3915 | 0.4020 |
| Left turn, odometry (°) | 30.00 | 30.02 |
| Left turn, world pose (°) | 26.94 | 30.02 |
| Matched center depth and cloud Z pairs | 420 | 417 |

The operator confirmed forward and reverse motion, both turns and the return to following after release. All five stationary samples agreed between odometry and TF. The live shader pose after the return was 0.56 mm and 0.010° from the start. These are residuals from one run, not absolute accuracy guarantees. Two stationary checks found identical stamped messages on both pose topics (86 and 87 pairs). All five optical center samples projected back to (40, 30) within 0.01 pixel.

Hybrid received 325 scans during motion. At the initial stop there was no fresh center hit. After the forward and reverse legs, the last finite laser readings were 2.226 and 2.626 m versus image depths of 2.166 and 2.566 m. The approximately 6 cm difference agrees with the longitudinal mount offset on a flat wall. The hits were already 0.76–0.77 s old at sampling, beyond the 0.25 s timeout. Do not treat them as simultaneous measurements or use them for clearance.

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
