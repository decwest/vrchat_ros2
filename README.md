# vrchat_ros2

Bring a mobile robot into an existing VRChat world and drive it with ROS 2. A Unity editor tool builds the robot into your avatar from a URDF. You can use the VRChat Expressions menu, send velocity commands over OSC, or inspect the robot's RGB-D point cloud in RViz2. The world needs no modifications.

**Development preview** · PC VRChat on Windows · [Documentation](https://decwest.github.io/vrchat_ros2/) · [ROS 2 integration tests](https://github.com/decwest/vrchat_ros2/actions/workflows/ros.yml) · [MIT](LICENSE)

![A mobile robot at the red torii gate in TSUKUYOMI](docs/_static/tsukuyomi.jpg)

*Screenshot from [【公式】仮想空間＜ツクヨミ＞【超かぐや姫！】](https://vrchat.com/home/world/wrld_2dfd7562-8127-4091-856b-f34a2947b22b).* This independent project is not affiliated with or endorsed by VRChat Inc. or the creators of the world.

## Start here

1. [Drive TurtleBot3 Burger](docs/guide/quickstart.md) in a local SDK test avatar. No avatar upload or external controller is required for the first drive.
2. [Connect ROS 2](docs/guide/session.md) with Docker Desktop and WSL 2. Start paused, check the connection, then send a short velocity command.
3. [Add sensors to PR2](docs/guide/robots.md) and [view the point cloud in RViz2](docs/guide/sensors.md#rviz2). [Select which players to observe](docs/guide/visibility.md) when building the avatar.

Have a Gazebo model? [Prepare your own URDF or Xacro](docs/guide/robots.md#your-own-robot) and check the [supported plugins](docs/guide/catalog.md) before importing it into Unity.

| Robot | Motion | Example |
|---|---|---|
| TurtleBot3 Burger | Differential | [First drive](docs/guide/quickstart.md) |
| PR2 | Omnidirectional, fixed arms | [Base laser and RGB-D](docs/guide/robots.md#pr2) |
| Castella | Omnidirectional | [Shared Xacro](docs/guide/robots.md#castella) (private model required) |
| WHILL CR2 | Differential | [Local URDF](docs/guide/robots.md#whill-cr2) |

## Documentation

[Plugin catalog](docs/guide/catalog.md) · [Motion and odometry](docs/guide/motion.md) · [Sensor topics](docs/guide/sensors.md) · [Observation targets](docs/guide/visibility.md) · [Experiments](docs/guide/experiments.md) · [Troubleshooting](docs/guide/troubleshooting.md)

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

The [MIT License](LICENSE) covers the original code and documentation text. The screenshot is excluded. See [Third-party content](docs/guide/credits.md) for the world credit, robot model sources and external dependencies.
