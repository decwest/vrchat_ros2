# Select observation targets

The default is world geometry only. Add a single `vrchat_sensors` element directly under `robot` in the source model. The following example includes other players and excludes the wearer.

```xml
<vrchat_sensors lidar="lrf_1" rgbd="camera_2" scan_ttl="0.25">
  <visibility world="true" self="false" others="true"/>
  <depth_scan min_height="0.20" max_height="0.40"/>
</vrchat_sensors>
```

| Flag | Default | Target |
|---|---|---|
| `world` | true | World colliders for laser rays and rendered surfaces for cameras |
| `self` | false | Local player, potentially including parts of the robot |
| `others` | false | Remote players |

## Per-sensor overrides

```xml
<vrchat_sensors lidar="lrf_1" rgbd="camera_2">
  <visibility others="true"/>
  <visibility sensor="lidar" world="true"/>
</vrchat_sensors>
```

The camera includes the world and other players. The laser uses only the world. A sensor-specific rule replaces the entire common rule for that sensor. Omitted flags take their defaults. Select at least one target. Disabling world geometry may remove occlusion by walls.

## Build and check

For PR2, use the sample flags directly.

```powershell
& $py samples/pr2.py ../pr2-hri --lidar --rgbd --lidar-targets world others --rgbd-targets world others
& $py tools/bringup.py ../pr2-hri/pr2_description/urdf/pr2.urdf --dry-run
```

For your own robot, place `samples/vrchat_sensors.xacro` next to your main Xacro file and include it inside the robot element with `<xacro:include filename="vrchat_sensors.xacro"/>`. Replace `lrf_1` and `camera_2` in the sample with your Gazebo sensor names. Pass `--xacro-arg vrchat:=true --xacro-arg observe_others:=true` to the converter. The extension is omitted in the default Gazebo expansion.

Rebuild the Hybrid avatar after changing targets. The dry run describes the URDF and cannot inspect the worn avatar. The [VRChat raycast component](https://creators.vrchat.com/avatars/avatar-components/raycast/) uses different collision handling for remote players. Review the [experiment limits](experiments.md) before planning a study.
