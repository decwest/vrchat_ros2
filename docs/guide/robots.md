# Robot examples

Use the [first drive environment](quickstart.md) and run each example from the repository root. Only expand Xacro from sources you trust. Keep generated meshes alongside the URDF and select a fresh output directory for each build.

## PR2

The conversion fixes the arms in a transport pose. The base can translate sideways. Install the Windows Spout receiver to use the head camera.

```powershell
& $py -m pip install SpoutGL==0.1.2
& $py samples/pr2.py ../pr2-sensors --lidar --rgbd --depth-scan-height 0.20 0.40
$model = "../pr2-sensors/pr2_description/urdf/pr2.urdf"
& $py tools/bringup.py $model --dry-run
```

Build the Hybrid avatar using this URDF. Enable OSC and Spout, then [start the session](session.md). Check `/base_scan` and `/vrchat/camera/points`. To include participants, choose [visibility targets](visibility.md) before building.

## Castella

Use a local checkout of [ytlab_castella](https://github.com/Takahashi-Lab-Keio/ytlab_castella) beside this repository. Select the planar laser and front camera by their Gazebo sensor names. Disable the multilayer Hesai sensor in this example.

```powershell
& $py -m pip install SpoutGL==0.1.2
& $py -X utf8 tools/prepare_robot.py ../ytlab_castella/ytlab_castella_modules/urdf/castella.urdf.xacro ../castella-demo --name castella --menu Castella --xacro --xacro-arg enable_hesai:=false --lidar lrf_1 --rgbd camera_2
$model = "../castella-demo/ytlab_castella_modules/urdf/castella.urdf"
```

The shared configuration uses `/model/castella/cmd_vel`, `/model/castella/odometry`, `/lrf_1/scan` and `/camera_2/points`.

## WHILL CR2

Provide your own extracted description package. This example uses the standard variant without a basket and package-relative mesh references.

```powershell
& $py tools/prepare_robot.py ../whill_cr2_clean_description/urdf/whill_cr2_clean.urdf ../whill-demo --name whill_cr2 --menu WHILL
```

Use the output path printed by the converter. This configuration uses differential drive without sensors.

## Your own robot

Start with a connected URDF tree rooted at `base_footprint`. Use a fixed joint to locate each sensor. Select a single drive system and up to one planar laser and one camera. Use `--joint name:=value` to bake a fixed posture, in radians or metres. The [plugin catalog](catalog.md) lists which Gazebo settings carry over.
