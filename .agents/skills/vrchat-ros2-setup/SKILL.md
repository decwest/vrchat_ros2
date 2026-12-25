---
name: vrchat-ros2-setup
description: Set up vrchat_ros2 on Windows for a first local PC VRChat drive with the TurtleBot3 Burger Hybrid avatar. Use for initial installation, Unity SDK sample builds, and first-drive verification. Route custom URDF work to the robot guide.
---

# First local drive

Work from the vrchat_ros2 checkout root. Resolve the paths below there. If the user only gave a URL, clone it into a new folder. Use a short local scratch path with space for Unity's Library. Keep the checkout, venv, robot output and Unity project as siblings. Check before reusing files. Do not edit the user's avatar project, upload anything, accept agreements, or take over an existing session as part of this local trial.

## Establish a baseline

- Read `docs/guide/quickstart.md`. The first target is standalone Burger. ROS 2, Docker, Spout and a headset are optional.
- Verify the interpreter by running it. A WindowsApps alias can be a stub. Try `py -3.12`, a configured Python or an existing Python 3.12 installation with venv support. Use an isolated venv and the exact pip command from the guide.
- If a separate Python installation is needed, keep it in scratch. For `uv python install`, check local help for both `--no-bin` and `--no-registry`. Use both with a trial-local install directory. The first flag alone can still register the interpreter in Windows.
- Run `& $py tools/doctor.py --json` with that interpreter. Address missing dependencies. A warning can mean a nonstandard installation path. Check the actual location before installing anything. See `docs/guide/diagnostics.md`.
- Generate the Burger with `--lidar` and run the guide's dry run. Expect differential drive, a scan topic and Spout off. A dry run does not build an avatar or observe movement.

## Prepare Unity

Prefer a new VCC Avatars project. If no GUI is available, a fresh copy of the installed VCC Avatar template and matching cached VPM packages can work. On Windows check `%LOCALAPPDATA%/VRChatCreatorCompanion/VRCTemplates/Avatar` and `Repos` under the same VCC directory. Copy the template to scratch. Restore compatible com.vrchat.base and com.vrchat.avatars packages in the copy's Packages directory, respecting the SDK's vpmDependencies. Verify each package.json. Never edit the template or cache. If unavailable, guide the user through Creator Companion. Leave sign-in and license prompts to the user.

Use the editor version in ProjectSettings/ProjectVersion.txt. With the new project closed, add `dev.decwest.vrchat-ros2` to the existing Packages/manifest.json dependencies with a `file:` path to unity/VRChatROS2 relative to Packages, using forward slashes. Preserve other entries. Run `& $py tools/doctor.py --project $project --editor $editor --json`. Check Unity compilation separately.

## Build locally

Use the guide's interactive steps or the optional batch helper for a fresh SDK sample project. For batch mode, set absolute paths for `$project`, `$editor` (Unity.exe) and `$model` (generated URDF). Use a fresh log outside Assets. Copy `scripts/BurgerSetup.cs` from this skill into the new project's Assets/Editor folder. Run Unity with these arguments and wait for exit.

```text
-batchmode -projectPath "<project>" -buildTarget Win64 -executeMethod BurgerSetup.Run -burgerUrdf "<model>" -buildLocalBurger -logFile "<log>"
```

Omit `-buildLocalBurger` for scene verification only. Omit `-quit` because the SDK build is asynchronous. The helper saves Assets/VRChatROS2Burger.unity and exits. Verify exit code zero and the log marker `BurgerSetup local Build & Test completed` for a local build.

For a busy pipe after scene verification, wait for both the editor and its Bee worker to exit. Check the worker PID if the log says `More than one copy of bee_backend`. Retry with a fresh log and add `-resumeBurger` to the original command only for the same saved scene and model. Never delete locks or stop unrelated editors. If a clean restart still fails, report the last error and use the interactive path. For a missing SDK sample or login, use the interactive guide. Keep logs local and redact account details.

## Confirm the result

In a private instance, ask the wearer to choose **ROS 2 Burger Local** (or the interactive build name) under SDK Test Avatars. Leave the robot's OSC switch off. Follow the guide's anchor, forward, turn, stop and follow checks. Separate evidence for generated model, compiled scene, SDK build and observed movement. If waiting for the wearer, give the exact next action and retain the working paths.

Only if ROS control was requested, follow `docs/guide/session.md`. Start paused. Check `--session` once bringup is running. Verify space and readiness before motion. Release the anchor and stop only the processes started for the trial. Consult `docs/guide/troubleshooting.md` on failure.
