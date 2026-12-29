# Requirements

**For a first drive, build the PR2 avatar and run PC VRChat.** You can add ROS 2 later using the same Hybrid avatar. The desktop test needs no headset, SteamVR, Gazebo, world project or avatar upload. Standalone means control from the avatar menu on PC. A native Quest build is outside this guide.

## Build the avatar

These tools prepare the model and build a local test avatar. Close Unity after the build. Reopen it when changing the robot, sensor selection or avatar.

| Component | Purpose |
|---|---|
| Windows PC, Git and internet access | Obtain the repository, SDK, Python packages and upstream model files. PR2 generation runs Git to fetch a pinned revision even if you downloaded this repository as a ZIP. |
| [VRChat Creator Companion](https://vcc.docs.vrchat.com/guides/getting-started/) and Unity Hub | Recommended way to install the editor and create an **Avatars** project. An existing compatible project copy also works. |
| [Unity Editor 2022.3.22f1](https://creators.vrchat.com/sdk/upgrade/current-unity-version/) | Use the VRChat-supported editor with the Windows PC build target. Check the project version before opening it. |
| VRChat SDK Base and Avatars | Tested together at **3.10.7**. Use matching packages managed by Creator Companion. Sign in to the SDK for Build & Test. |
| Avatar and local Unity package | Use the SDK Robot Avatar PC sample or your own avatar with a free root Expressions menu slot. Add `unity/VRChatROS2/package.json` from disk. |
| Windows Python and pip | Tested with **Python 3.12**, NumPy, `pymeshlab==2025.7.post1` for mesh reduction and `xacro==2.2.0` for Xacro expansion. Embedded COLLADA diffuse colors optionally require `pycollada==0.9.3`. Use the [first drive commands](quickstart.md) in an isolated environment. |

The tested versions are a reproducible starting point. We have not established minimum versions for the SDK or Python packages. The optional Contact position probe uses SDK Base 3.10.6 or newer. The standard PR2 build does not need that probe.

The samples in the [Robot Catalog](robots.md) fetch model files separately. For a custom model, keep mesh paths intact. If Xacro depends on other ROS packages, expand it in a sourced ROS workspace with those packages installed before conversion.

## Run the robot

Start with the first row and add the rows that apply. Keep the generated model package for ROS sessions. The launcher reads the same URDF used to build the avatar.

| Mode or feature | What runs at this stage |
|---|---|
| Standalone | PC VRChat with the built Hybrid avatar selected. Leave the robot's OSC switch off. Unity, Python, Docker and ROS 2 can all be closed. |
| ROS 2 control and OSC LiDAR | Enable OSC in PC VRChat. Run `tools/bringup.py` with **Windows Python** and the Linux ROS image using [Docker Desktop with WSL 2](#docker-on-windows). The first PR2 build and the LiDAR-only Burger both run without Spout. |
| Pose without RGB-D | Install `mss` in Windows Python. Use desktop mode with the upper left of the game visible at native resolution. |
| RGB-D or legacy Spout pose | Add `SpoutGL==0.1.2` to the Windows environment. Enable **Spout Stream** on the VRChat stream camera with your avatar visible. |
| RGB-D, point cloud and depth scan | Use a camera-enabled avatar, the pose transport above and NumPy on Windows. Follow the [PR2 example](robots.md#pr2). |
| RViz2 | Add WSLg, a default WSL 2 distribution with Docker Desktop integration and the image built from `Dockerfile.rviz`. See [RViz2 setup](sensors.md#rviz2). |

The [ROS session](session.md) builds ROS 2 Lyrical and the workspace into a Linux image. The host needs no separate ROS installation for this route. CI also tests Jazzy and Humble with simulated peers. The live PC workflow was tested with Lyrical.

## Docker on Windows

The Docker CLI selects an engine. Running the CLI in WSL does not tell you where the engine runs.

| Configuration | What works |
|---|---|
| Windows CLI with Docker Desktop using Linux containers and the WSL 2 backend | Tested path for the Windows launcher. Start here for ROS 2 control. |
| WSL CLI connected to the same Docker Desktop engine | You can build images and run `docker exec` from WSL. Keep the Windows CLI available and start the launcher from Windows. RViz2 uses both CLIs. |
| Docker Engine installed independently inside WSL 2 | Can build Linux images and run container tests. Live VRChat control with this engine alone is unverified. The current Windows launcher does not support it as a drop-in replacement. |

### Check the engine

For RViz2 or when switching between terminals, run these commands in PowerShell. The second command uses the default WSL distribution.

```powershell
docker info --format '{{.OSType}} {{.ID}}'
wsl.exe --exec docker info --format '{{.OSType}} {{.ID}}'
```

Both commands should report `linux` and the same engine ID. Context names may differ. If the second command fails or the IDs differ, check the default distribution with `wsl.exe --list --verbose` and review [Docker Desktop WSL integration](https://docs.docker.com/desktop/features/wsl/). Avoid mixing an independently installed engine and Desktop integration in the same distribution. Matching IDs alone do not verify OSC or Spout connectivity.

### Why a WSL-only engine needs extra work

The launcher normally mounts a Windows URDF path. For RViz2 it converts the package path with `wslpath` and creates the container through WSL for access to the WSLg display socket. In both cases it starts, stops and removes the container with the Windows CLI.

The container sends OSC to [host.docker.internal](https://docs.docker.com/desktop/features/networking/networking-how-tos/) on UDP 9000. The Windows relay receives VRChat feedback on UDP 9001 and sends it to Windows loopback port 19001, mapped to container UDP 9001. The optional Windows pose or RGB-D reader sends to loopback UDP 9010, mapped to the same container port.

A separate engine inside WSL needs compatible mounts and routes in both directions. The WSL host and Windows host can have different addresses under [WSL networking](https://learn.microsoft.com/en-us/windows/wsl/networking). Changing the CLI alone does not configure those routes. The [ROS launch entry point](session.md#ros-2-launch-and-services) is available for custom setups that supply their own transport.

## Verify your setup

Run [setup diagnostics](diagnostics.md) with the Windows interpreter. Use `--ros` after building the image and `--session` after starting the launcher. Check for **PAUSED** and **ready** before sending motion commands.
