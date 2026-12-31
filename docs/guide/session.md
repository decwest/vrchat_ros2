# Run a ROS 2 session

Start from [a local test avatar](quickstart.md) that you can already drive. Release the anchor before switching to ROS 2. Use one controller at a time. Stop any standalone OSC relay or Pilot process before starting the managed session.

## Start paused

Use Docker Desktop with Linux containers and WSL 2. If you use the Docker CLI from WSL, [check which engine it uses](requirements.md#check-the-engine). Build the Lyrical image once from the repository root. Use Windows PowerShell for the launcher.

```powershell
docker build -t vrchat-ros2:desktop .
```

In PC VRChat, wear your Hybrid avatar, enable OSC in the VRChat action menu and stand still. For [pose without RGB-D](motion.md#posepublisher), leave Spout off and keep the top left of the game visible. For an RGB-D build or a legacy Spout avatar, enable **Spout Stream** on the stream camera and include your avatar in the camera view. The lens can be hidden. The first PR2 build needs no Spout receiver.

If you reopened PowerShell, restore the paths from the repository root. The following paths are for the first PR2 build. For other builds, use the matching `$model` from the [Robot Catalog](robots.md).

```powershell
$py = "../vrchat-env/Scripts/python.exe"
$model = "../pr2-demo/pr2_description/urdf/pr2.urdf"
```

Use the same URDF you imported into Unity. In the [first drive](quickstart.md) PowerShell session, run the following command and leave it open.

```powershell
& $py tools/bringup.py $model
```

The Windows launcher starts the OSC relay, the sensor reader selected by the URDF and the ROS 2 container. It requests external control and anchoring. Wait for **PAUSED** and **ready**. If readiness fails, [check the connection](troubleshooting.md).

## Send a short command

Open another PowerShell window.

```powershell
docker exec -it vrchat-ros2 bash
```

Run these commands inside the container. This example assumes PR2 with open space ahead and no other publisher on `/cmd_vel`.

```bash
source /ws/install/setup.bash
ros2 run vrchat_ros2_bridge sim status
ros2 run vrchat_ros2_bridge sim play
ros2 topic pub -r 10 --times 10 /cmd_vel geometry_msgs/msg/TwistStamped '{header: auto, twist: {linear: {x: 0.1}}}'
ros2 run vrchat_ros2_bridge sim pause
ros2 topic echo /odom --once
```

Expect a short forward movement followed by a stationary robot. The distance depends on command timing. For a different model, check the [configured topics](motion.md).

## Reset and stop

Use `ros2 run vrchat_ros2_bridge sim` with one of the following commands.

| Command | Effect |
|---|---|
| `status` | Check readiness, feedback age and the last fault |
| `play` | Accept new velocity commands |
| `pause` | Hold position and discard old commands |
| `reset` | Return an anchored robot to its start pose and pause |
| `stop` | Release the anchor and return to follow mode |

Run `ros2 run vrchat_ros2_bridge sim stop` and check that the robot follows you. Press Ctrl+C in the launcher terminal. Turn off Spout manually. A forced exit or dropped UDP packets can prevent release.

## ROS 2 launch and services

In a sourced workspace with the required Windows transport already available, the ROS entry point is:

```bash
ros2 launch vrchat_ros2_examples vrchat.launch.py model_file:=/absolute/path/to/model.urdf
ros2 service list -t | grep /vrchat/
```

Run the service query in another sourced terminal. The default namespace exposes `get_simulator_features`, `get_simulation_state`, `set_simulation_state` and `reset_simulation` using `simulation_interfaces`. Pausing controls the robot. The world, participants and sensors continue in real time. Leave `use_sim_time` off.

## World TF and entities

A managed session exposes one robot. Its entity name comes from the prepared URDF's `<robot name="...">`. Discover the name before querying it. These services use the same ROS types and suffixes as the [Gazebo simulation interfaces](https://gazebosim.org/docs/latest/ros2_sim_interfaces/). Change the service prefix to `/vrchat` in a Gazebo client.

```bash
ros2 service call /vrchat/get_entities simulation_interfaces/srv/GetEntities '{}'
ros2 service call /vrchat/get_entity_info simulation_interfaces/srv/GetEntityInfo "{entity: 'pr2'}"
ros2 service call /vrchat/get_entity_state simulation_interfaces/srv/GetEntityState "{entity: 'pr2'}"
ros2 service call /vrchat/get_entities_states simulation_interfaces/srv/GetEntitiesStates "{filters: {filter: 'pr.*'}}"
ros2 run tf2_ros tf2_echo world base_footprint
```

Discovery and robot category metadata work even without sensors. Both list services accept full-name regular expressions (Python syntax) and category filters. Tag and spatial filters are unsupported. The session does not enumerate participants or world objects. It cannot spawn or delete entities. Use [world placement](#place-the-robot-in-world) to move the managed robot.

With [PosePublisher](motion.md#posepublisher), the first valid observation after the lock echo fixes the origin, including the floor height and heading.

```text
world → odom → base_footprint → robot links
```

- **TF** composes the fixed anchor with planar odometry. RViz uses `world` as its fixed frame for pose builds. The floor grid stays in `odom`. Without pose, the TF tree starts at `odom`.
- **EntityState** returns the latest measured `base_footprint` pose covered by published TF, in `world` with the original ROS observation stamp. A sample arriving between odometry ticks waits for the next tick (normally 20 ms). Use the returned stamp for TF lookup and allow time for delivery on the separate TF topic. Motion can lag odometry. Twist and acceleration are finite differences in world axes, sensitive to timing and noise. They start at zero until two and three samples are available, respectively.
- **Pause** holds the anchor. **Reset** retains the anchor. For a robot with PosePublisher, reset returns while the robot is paused. After sending the zero pose, the session waits for two consecutive observations within 5 mm and 0.5° of the original anchor. Until then, status reports `waiting for observed reset origin`, play is blocked and state queries return `RESULT_INCORRECT_STATE`. The raw `/vrchat/pose` topic continues to report measurements. **Stop** clears the anchor and any pending observation. The next anchor can be anywhere in the world.
- **Lost feedback** stops new `world` → `odom` broadcasts. TF buffers may retain older samples, so check timestamps. State queries return `RESULT_INCORRECT_STATE` without a fresh locked pose, `RESULT_FEATURE_UNSUPPORTED` without PosePublisher and `RESULT_NOT_FOUND` for an unknown name. Check `ENTITY_STATE_GETTING` in `get_simulator_features` before requesting state.

## Drive to a world goal

Use `sim goto ENTITY X Y YAW` for a short drive on a clear, level floor. It sends stamped velocity commands and reads measured poses from `GetEntityState`. It does **no path planning or obstacle avoidance**. Leave space for the whole robot to translate and turn.

Rebuild the Docker image after updating. Prepare PR2 or TurtleBot3 Burger with `--pose` for desktop pose feedback. Start a managed session in a private instance and keep the pose panel visible. Leave the robot paused and ready, with no other velocity controller running.

```bash
ros2 run vrchat_ros2_bridge sim status
ros2 service call /vrchat/get_entity_state simulation_interfaces/srv/GetEntityState "{entity: 'pr2'}"
```

Choose a nearby **absolute** position in `world` on the current floor. Replace the example coordinates in metres and final yaw in radians (+Y is π/2). The session reports its drive type and resolved command topic automatically.

```bash
ros2 run vrchat_ros2_bridge sim goto pr2 5.0 2.0 1.5707963268
```

The client checks the goal against the anchored workspace before starting. PR2 translates directly. Burger turns toward the goal and drives forward. Both turn to the final heading at the destination. Speed is limited to 0.25 m/s and 0.8 rad/s. Arrival requires measurements within 5 mm and 0.5° for 0.3 s. These thresholds describe feedback, not independent accuracy.

Press Ctrl+C to cancel or run `ros2 run vrchat_ros2_bridge sim pause` in another terminal. The client requests a stop and pause on arrival, cancellation, timeout or missing feedback. It rejects poses older than 250 ms. Check `sim status` before retrying. To drive back, use the original coordinates and heading with `goto`. Reset and placement change the pose instantly.

## Patrol world waypoints

Use the same paused session and [world feedback](#drive-to-a-world-goal) as `goto`. Write a UTF-8 CSV with the header `x,y,yaw`. Each row gives absolute world coordinates in metres and a final heading in radians. Choose positions on one level floor. Check clearance on every leg, including the approach to the first point and the connection between laps. **There is no obstacle avoidance.**

For example, if the robot starts at (5, 2) facing +X, this route moves 60 cm forward, 30 cm left, then diagonally back to the start. Replace the example coordinates for your instance. Save the file as `route.csv` on Windows.

```text
x,y,yaw
5.6,2.0,0
5.6,2.3,0.785398
5.0,2.0,0
```

Copy the route into the running container and execute it from PowerShell.

```powershell
docker cp ./route.csv vrchat-ros2:/tmp/route.csv
docker exec -it vrchat-ros2 bash -c 'source /ws/install/setup.bash && ros2 run vrchat_ros2_bridge sim patrol pr2 /tmp/route.csv --laps 3'
```

The client validates all rows and workspace bounds before playing. It stops at each waypoint, confirms the same position and heading tolerances as `goto`, and prints the lap, waypoint, measured pose and errors. One lap visits each row once. Omit `--laps` for a single pass. To return to the starting pose, include it as the last row. Otherwise the final lap ends at the last listed point.

The session pauses after the last point. Ctrl+C, an external pause, stale feedback or a failed leg ends the route. No remaining points are attempted. Check the session and current pose before restarting. A new command begins at row one.

## Place the robot in world

Use a managed robot with PosePublisher in a private instance. Pause, wait for `ready`, and inspect its measured position first. Choose a clear destination on the same floor. Placement is instantaneous and does not check collisions or follow terrain.

```bash
ros2 run vrchat_ros2_bridge sim pause
ros2 run vrchat_ros2_bridge sim status
ros2 service call /vrchat/get_entity_state simulation_interfaces/srv/GetEntityState "{entity: 'pr2'}"
```

The following example places PR2 at **absolute** world coordinates (5 m, 2 m) facing +Y. Substitute coordinates suitable for your world. The last argument is yaw in radians, positive counterclockwise from +X.

```bash
ros2 run vrchat_ros2_bridge sim place pr2 5.0 2.0 1.5707963268
```

The CLI uses the measured height, selects the installed service layout and checks the observed pose for up to five seconds. A timeout leaves the command accepted but unconfirmed. Check feedback before retrying. Run `ros2 run vrchat_ros2_bridge sim reset` to return to the original anchor.

### Standard service

Check for `ENTITY_STATE_SETTING` in `get_simulator_features`. The service type is `simulation_interfaces/srv/SetEntityState`. Use the same message as a Gazebo client, with the service prefix changed to `/vrchat`. This Lyrical example assumes a floor height of −0.17 m. Replace `z` with the value from `get_entity_state`.

```bash
ros2 service call /vrchat/set_entity_state simulation_interfaces/srv/SetEntityState \
  "{entity: 'pr2', set_pose: true, state: {header: {frame_id: 'world'}, pose: {position: {x: 5.0, y: 2.0, z: -0.17}, orientation: {z: 0.70710678, w: 0.70710678}}}}"
```

- Inspect `ros2 interface show simulation_interfaces/srv/SetEntityState`. If flags are present, specify `set_pose: true`. Unselected components are ignored. All flags false is a no-op. On the tested Humble and Jazzy packages omit the flags and leave twist and acceleration at zero.
- The frame must be `world` or empty. The request timestamp is ignored. Use a unit yaw quaternion. Height must match the anchor within 5 mm. The robot retains its anchor height. The [workspace limit](motion.md#workspace) applies along each **anchor-relative** axis after rotation into `odom`.
- Placement keeps `world` → `odom` fixed and changes `odom` → `base_footprint`. The session remains paused. Unlike continuous driving, the odometry jump is intentional. Velocity and acceleration history is cleared.
- A successful pose request means the target was accepted. Until two consecutive observations agree within 5 mm and 0.5°, state queries and play are blocked. Wait for a fresh measured state and check readiness before resuming. If confirmation fails, check the visible marker or Spout stream and reset or stop.
- Unknown names return `RESULT_NOT_FOUND`. Invalid pose or workspace violations return `INVALID_POSE`. A moving, unanchored or unready session returns `RESULT_INCORRECT_STATE`. Unsupported frames, nonzero selected twist or acceleration, and robots without PosePublisher return `RESULT_FEATURE_UNSUPPORTED`. Use the command velocity topic for driving.
