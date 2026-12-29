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
