# Setup diagnostics

Choose the [requirements for your workflow](requirements.md) first. Run the checks with the Windows Python environment from the [PR2 guide](quickstart.md). The doctor uses the Python standard library. It does not install software, change the project or send motion commands.

```powershell
& $py tools/doctor.py
& $py tools/doctor.py --project ../AvatarTest --json
```

Replace `../AvatarTest` with your Unity project root. Use `--editor "D:/Unity/Editor/Unity.exe"` for a custom editor location. The package check reads local package metadata. Open Unity to verify compilation.

## Optional checks

| Flag | When to use it | Evidence |
|---|---|---|
| `--ros` | Before a [ROS session](session.md) | WSL 2 distribution, Docker Linux engine, desktop image and local UDP bindings on Windows |
| `--ros --image vrchat-ros2:rviz` | Before RViz2 | Checks the RViz image instead of the desktop image |
| `--spout` or `--spout NAME` | RGB-D or legacy Spout builds | Lists senders through SpoutGL and checks for the selected name, default `VRCSender1` |
| `--session` | During a trusted local session | Runs `sim status` in the default `vrchat-ros2` container and reports readiness and available feedback ages |

A sender can be present without decodable frames. A UDP binding does not identify the sender. Verify the avatar and drive visually. For a custom container or namespace, use the status command printed by the launcher. See [troubleshooting](troubleshooting.md).

## Reading JSON

Add `--json` to any command. Schema version 1 reports `schema_version`, `failed` and a `checks` array. Each check has a stable `name`, a `status` and a human-readable `detail`. Status can be `ok`, `info`, `warn` or `fail`. The exit code is 1 if any check fails, 0 otherwise, or 2 for invalid arguments. Warnings and missing optional checks still require judgment. Exit code 0 alone does not mean the robot is ready to move.
