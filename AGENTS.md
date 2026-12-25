# Working on vrchat_ros2

Use the repository root as the working directory. Keep generated models, Unity projects and virtual environments outside the checkout. Preserve existing user projects and assets.

## Installation

Use sensor-free PR2 for a first local drive unless the user chooses another model. Read [.agents/skills/vrchat-ros2-setup/SKILL.md](.agents/skills/vrchat-ros2-setup/SKILL.md) even if your client does not discover skills. Follow [the quickstart](docs/guide/quickstart.md) for the tested versions and commands. Inspect the actual host with [doctor](docs/guide/diagnostics.md). Report which stages you verified. Local SDK tests require no avatar upload.

For a user's own model read [robot catalog](docs/guide/robots.md) and the [plugin catalog](docs/guide/catalog.md). Only expand trusted Xacro. Import the same generated URDF in Unity and ROS. Keep robot-specific models out of commits.

## Runtime

- Windows runs the PC VRChat client, Unity and the optional Python OSC/Spout transport. Docker Desktop runs ROS 2 in Linux. Standalone control runs inside the avatar.
- Use one controller at a time. A bound port or odometry alone cannot prove avatar motion. Start ROS control paused and check feedback before driving. See [session](docs/guide/session.md) and [troubleshooting](docs/guide/troubleshooting.md).
- A simulation pause affects the robot only. There is no collision response. Keep trials local unless the user asks for a shared test.

## Development

- Edit conversion tools in `tools/`, profile parsing in `ros2/vrchat_ros2_plugins` and avatar generation in `unity/VRChatROS2/Editor`. Check all three when changing model fields.
- Run `python -B -m unittest discover -s tests`. ROS integration commands live in `.github/workflows/ros.yml`. Distinguish simulated peers from live VRChat tests.
- Keep README and the Sphinx manual in English. Run `python -m sphinx -W -b html docs docs/_build/html` with docs/requirements.txt installed, then `python .github/check_manual.py docs/_build/html`. Publication is a separate operation.
