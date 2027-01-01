# vrchat_ros2

Bring a mobile robot into an existing VRChat world and drive it with ROS 2. A Unity editor tool builds the robot into your avatar from a URDF. You can use the VRChat Expressions menu, send velocity commands over OSC, or inspect the robot's RGB-D point cloud in RViz2. The world needs no modifications.

[**v0.1.0**](https://github.com/decwest/vrchat_ros2/releases/tag/v0.1.0) · PC VRChat on Windows · [Documentation](https://decwest.github.io/vrchat_ros2/) · [ROS 2 integration tests](https://github.com/decwest/vrchat_ros2/actions/workflows/ros.yml) · [MIT](LICENSE)

![A mobile robot at the red torii gate in TSUKUYOMI](docs/_static/tsukuyomi.jpg)

*Screenshot from [【公式】仮想空間＜ツクヨミ＞【超かぐや姫！】](https://vrchat.com/home/world/wrld_2dfd7562-8127-4091-856b-f34a2947b22b).* This project is independent of VRChat Inc. and the world creators.

## AI-Assisted Setup

Paste this into a coding agent that can run commands on your Windows PC. The [setup skill](.agents/skills/vrchat-ros2-setup/SKILL.md) is included in the repository. No separate skill installation is required to read it.

```text
Help me drive PR2 in PC VRChat using https://github.com/decwest/vrchat_ros2.
Clone the repository and read AGENTS.md and .agents/skills/vrchat-ros2-setup/SKILL.md.
Check my setup with tools/doctor.py and install the Python dependencies in a new venv.
Generate PR2 without sensors for the first drive.
Use a fresh Unity project and the SDK sample avatar. Build and test locally without uploading.
Preserve existing projects. Guide me through sign-in and the first standalone drive.
Tell me what you verified and what still needs my input.
```

Prefer to do it yourself? Follow the steps below. Use [setup diagnostics](docs/guide/diagnostics.md) to check your environment.

## Requirements

**Build a local avatar on Windows** with Unity **2022.3.22f1**, VRChat SDK Base and Avatars (tested with **3.10.7**) and the Unity package in this repository. We recommend VRChat Creator Companion and Unity Hub. The [PR2 quickstart](docs/guide/quickstart.md) uses Git, internet access, the SDK sample avatar and Python 3.12 with NumPy, PyMeshLab and Xacro.

| After the build | Runtime requirements |
|---|---|
| Standalone drive | PC VRChat and the built Hybrid avatar. You can close Unity. No Python, ROS 2, Docker or headset is needed. |
| ROS 2 control and OSC LiDAR | PC VRChat with OSC, Windows Python, the prepared URDF and Docker Desktop with WSL 2 and Linux containers. ROS 2 runs inside the image. |
| [World pose](docs/guide/motion.md#posepublisher) without RGB-D | PC desktop mode with Python `mss`. Keep the 64 × 16 marker visible. |
| RGB-D with world pose | Add VRChat Spout Stream, Windows SpoutGL and NumPy. |
| RViz2 | Add WSLg, Docker Desktop integration for the default WSL distribution and the RViz2 image. |

You can build and inspect containers from the WSL Docker CLI when it shares the Desktop engine. The launcher still uses the Windows CLI. A separate Docker Engine inside WSL is unverified for live VRChat sessions. See [Requirements and Docker options](docs/guide/requirements.md) for versions and an engine check.

## Start here

1. [Drive PR2](docs/guide/quickstart.md) in a local SDK test avatar. No avatar upload or external controller is required for the first drive.
2. [Connect ROS 2](docs/guide/session.md) with Docker Desktop and WSL 2. Start paused, check the connection, then send a short velocity command.
3. [Add sensors to PR2](docs/guide/robots.md#pr2) and [view the point cloud in RViz2](docs/guide/sensors.md#rviz2). [Select which players to observe](docs/guide/visibility.md) when building the avatar.

Have a Gazebo model? [Prepare your own URDF or Xacro](docs/guide/robots.md#your-own-robot) and check the [supported plugins](docs/guide/catalog.md) before importing it into Unity.

| Robot | Motion | Example |
|---|---|---|
| PR2 | Omnidirectional, fixed arms | [First drive](docs/guide/quickstart.md) · [Add sensors](docs/guide/robots.md#pr2) |
| TurtleBot3 Burger | Differential | [Build with LiDAR](docs/guide/robots.md#turtlebot3-burger) |

## Documentation

[Plugin catalog](docs/guide/catalog.md) · [Motion and odometry](docs/guide/motion.md) · [World TF and entities](docs/guide/session.md#world-tf-and-entities) · [World placement](docs/guide/session.md#place-the-robot-in-world) · [Drive to a world goal](docs/guide/session.md#drive-to-a-world-goal) · [Waypoint patrol](docs/guide/session.md#patrol-world-waypoints) · [Sensor topics](docs/guide/sensors.md) · [Observation targets](docs/guide/visibility.md) · [Experiments](docs/guide/experiments.md) · [Troubleshooting](docs/guide/troubleshooting.md)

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

The default travel limit is ±5 m per planar axis from the starting pose. Set [the workspace](docs/guide/motion.md#workspace) when preparing a Hybrid model. It has no physical collision response. Treat missing sensor data as unknown. Standalone control refers to avatar-only operation on PC VRChat. A native Quest build is outside the current scope.

## License

The [MIT License](LICENSE) covers the original code and documentation text. The screenshot is excluded. See [Third-party content](docs/guide/credits.md) for the world credit, robot model sources and external dependencies.
