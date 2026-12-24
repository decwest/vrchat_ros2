# LiDAR and RGB-D

## LiDAR

Select a sensor with `--lidar NAME` or the `lidar` attribute in [the sensor configuration](visibility.md). A fixed URDF link supplies the mount. Omit the sensor pose or use six zeros.

The avatar casts 19 rays at 10° increments across the forward 180°. Index 9 points forward. Gazebo `lidar/range` or `ray/range` limits are intersected with 0.02–5 m. The converter preserves the topic when available. The Classic laser plugin can supply `topicName`. Sampling frequency, noise and resolution remain specific to the backend.

| LaserScan value | Meaning |
|---|---|
| Finite range | Recent hit within the effective limits |
| Positive infinity | Miss, 5 m endpoint or a hit beyond the selected maximum |
| NaN | Unknown, too close or expired |

OSC sends changes. A stationary scene may produce no fresh scan. The default `scan_ttl` is 0.25 seconds per ray. Check the age of the entire message as well as its values.

## RGB-D camera

Select `--rgbd NAME`. The mount, horizontal field of view, clipping range and topic prefix come from the selected camera. Unity generates depth even when the input is an RGB camera. An 80 × 60 input keeps that resolution. Other sizes map to 160 × 120. The clipping range is limited to 0.05–8 m.

| Relative topic under the camera prefix | ROS 2 type |
|---|---|
| `color/image_raw`, `depth/image_raw` | `sensor_msgs/msg/Image` |
| `color/camera_info`, `depth/camera_info` | `sensor_msgs/msg/CameraInfo` |
| `points` | `sensor_msgs/msg/PointCloud2` |
| `depth/scan` | `sensor_msgs/msg/LaserScan` |

## Depth Scan

By default the projection uses the two central rows in the camera mount frame. A height band selects points from the whole image relative to `base_footprint`. Each angular bin returns the nearest valid horizontal distance or NaN. The level frame `vrchat_depth_scan` sits at the midpoint of the band. Invisible regions stay unknown.

```powershell
& $py tools/bringup.py $model --depth-scan-height 0.20 0.40
```

Use `--depth-scan-center` to override a saved band. The ROS launch equivalents are `depth_scan_height:=0.20,0.40` and `depth_scan_height:=center`. The raw point cloud and base laser are unchanged.

## RViz2

Enable WSLg and Docker Desktop integration with your WSL distribution. Build the base image in [Run a ROS 2 session](session.md) first. Stop any running session before starting this one.

```powershell
docker build -f Dockerfile.rviz --build-arg BASE_IMAGE=vrchat-ros2:desktop -t vrchat-ros2:rviz .
& $py tools/bringup.py $model --rviz
```

Keep the model in its generated package under `urdf/`. Compare the orange base scan and cyan depth scan. A collider and a rendered surface can occupy different positions.
