# vrchat_ros2

Bring a mobile robot into an existing VRChat world and drive it with ROS 2. A Unity editor tool builds the robot into your avatar from a URDF. You can use the VRChat Expressions menu, send velocity commands over OSC, or inspect the robot's RGB-D point cloud in RViz2. The world needs no modifications.

**Development preview** · Windows PC VRChat · [ROS 2 integration tests](https://github.com/decwest/vrchat_ros2/actions/workflows/ros.yml) · [MIT](LICENSE)

[![Watch a ROS 2 robot drive in TSUKUYOMI](docs/_static/tsukuyomi.jpg)](docs/_static/vrchat_ros2-demo.mp4)

**[Watch the demo](docs/_static/vrchat_ros2-demo.mp4)** · 39.5 seconds · Silent MP4 · 15.4 MB

Filmed in [【公式】仮想空間＜ツクヨミ＞【超かぐや姫！】](https://vrchat.com/home/world/wrld_2dfd7562-8127-4091-856b-f34a2947b22b) (opening and closing scenes).

At 0:10, compare PR2's motion in VRChat with the live point cloud in RViz2. At 0:31, see how to [reuse your Gazebo model](docs/guide/robots.md#your-own-robot) with supported drive and sensor settings.

## Start here

1. [Drive TurtleBot3 Burger](docs/guide/quickstart.md) in a local SDK test avatar. No avatar upload or external controller is required for the first drive.
2. [Connect ROS 2](docs/guide/session.md) with Docker Desktop and WSL 2. Start paused, check the connection, then send a short velocity command.
3. [Add sensors to PR2](docs/guide/robots.md) or reuse your own Gazebo URDF/Xacro. [Select which players to observe](docs/guide/visibility.md) when building the avatar.

| Robot | Motion | Example |
|---|---|---|
| TurtleBot3 Burger | Differential | [First drive](docs/guide/quickstart.md) |
| PR2 | Omnidirectional, fixed arms | [Base laser and RGB-D](docs/guide/robots.md#pr2) |
| Castella | Omnidirectional | [Shared Xacro](docs/guide/robots.md#castella) |
| WHILL CR2 | Differential | [Local URDF](docs/guide/robots.md#whill-cr2) |

## Documentation

[Plugin catalog](docs/guide/catalog.md) · [Motion and odometry](docs/guide/motion.md) · [Sensor topics](docs/guide/sensors.md) · [Experiments](docs/guide/experiments.md) · [Troubleshooting](docs/guide/troubleshooting.md)

Build the searchable English manual from the repository root with Python 3.12 in PowerShell.

```powershell
python -m venv ../vrchat-docs
$py = "../vrchat-docs/Scripts/python.exe"
& $py -m pip install -r docs/requirements.txt
& $py -m sphinx -W --keep-going -b html docs docs/_build/html
Start-Process docs/_build/html/index.html
```

## Scope and validation

ROS 2 Lyrical is the primary development target. CI exercises Lyrical, Jazzy and Humble with simulated peers. Live VRChat tests are separate. The local SDK test avatar is visible only to its wearer. Other participants need the wearer to use an uploaded avatar.

The robot moves within ±5 m on each planar axis from its anchor. It has no physical collision response. Treat missing sensor data as unknown. Standalone control refers to avatar-only operation on PC VRChat. A native Quest build is outside the current scope.

## License

The original code and documentation text use the [MIT License](LICENSE). The demo video and thumbnail show third-party content. The code license does not grant rights to those assets. Obtain robot models, avatars, Unity and the VRChat SDK separately under their respective terms. The optional [RViz2 control panel](https://github.com/decwest/q_simulation_interfaces) is a separate Apache-2.0 project.
