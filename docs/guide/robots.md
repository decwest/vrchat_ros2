# Robot Catalog

Use the [first drive environment](quickstart.md#prepare-the-pc) and run each example from the repository root. Only expand Xacro from sources you trust. Keep generated meshes alongside the URDF and select a fresh output directory for each build.

## PR2

Start with the [sensor-free PR2](quickstart.md). To add the base laser and head camera, generate a second model and rebuild the avatar.

```powershell
& $py -m pip install SpoutGL==0.1.2
& $py samples/pr2.py ../pr2-sensors --lidar --rgbd --depth-scan-height 0.20 0.40
$model = "../pr2-sensors/pr2_description/urdf/pr2.urdf"
& $py tools/bringup.py $model --dry-run
```

Build the Hybrid avatar using this URDF. Enable OSC and Spout, then [start the session](session.md). Check `/base_scan` and `/vrchat/camera/points`. To see the colored point cloud, follow the [RViz2 setup](sensors.md#rviz2). To include participants, choose [visibility targets](visibility.md) before building.

## TurtleBot3 Burger

For a differential-drive robot with a planar laser, run the following commands. No Spout stream is needed.

```powershell
& $py samples/turtlebot3_burger.py ../robots-lite --lidar
$model = "../robots-lite/turtlebot3_description/urdf/turtlebot3_burger.urdf"
& $py tools/bringup.py $model --dry-run
```

Follow the [Unity build steps](quickstart.md#build-a-local-avatar) with the Burger URDF. In **Expressions → Burger**, setup is the fifth item. Burger has no sideways controls.

## Your own robot

Start with the [conversion check](catalog.md#check-compatibility) before importing a new robot into Unity.

Start with a single URDF tree rooted at `base_footprint` or `base_link`. For a `base_link` root, the converter adds a fixed parent frame named `base_footprint` to the output only. The frames coincide by default. Use `--base-height 0.25` if the original root is 25 cm above the floor. This signed offset is in metres along ROS Z. The tool does not infer ground contact from meshes. Omit the option for a model already rooted at `base_footprint`.

Use a fixed joint to locate each sensor. Select a single drive system and up to one planar laser and one camera. Use `--joint name:=value` to bake a fixed posture, in radians or metres. The [plugin catalog](catalog.md) lists which Gazebo settings carry over.

Place the description in `PACKAGE/urdf/`. Hybrid accepts mesh, box and cylinder visuals. Boxes and cylinders become binary STL files in the output package. Primitives without a material get a neutral gray material. Binary STL requires a named URDF material. Use package-relative references such as `package://cart_description/meshes/body.stl` and keep the assets in the same package. The converter accepts binary STL and DAE meshes. Choose a fresh output directory outside the input package.

For static COLLADA meshes with embedded colors, install the optional reader in the same environment:

```powershell
& $py -m pip install pycollada==0.9.3
```

Omit the visual's URDF `<material>` to use the DAE scene's material bindings. The converter applies node transforms, units and the up axis, then writes binary STL parts grouped by diffuse color and named URDF materials. Repeated instances share files and each counts toward the triangle budget. Use triangles or convex polylists and opaque diffuse RGBA. The output is opaque. Separate transparency, lighting, texture maps, skins and animation are not reproduced. Explicit URDF materials keep the existing DAE panel path (a single untransformed, UV-mapped panel in metres with Z up).

**Which frame defines up?** For DAE visuals with embedded colors, the default `--dae-axis asset` converts the file's `up_axis` to ROS Z up. Some exporters already put that rotation in URDF joint or visual origins. Applying it again can turn individual parts sideways while their joints remain in the right places. If the exporter does this, use `--dae-axis urdf` to keep the mesh in its link frame. Both modes preserve scene node transforms, units, URDF origins and mesh scale. No source files are rewritten.

For a mixed package, keep the default and override only the affected meshes by their exact URDF filename. Repeat the option for each URI. All instances of one URI use the same mode.

```powershell
& $py tools/prepare_robot.py ../cart_description/urdf/cart.urdf ../cart-checked --name cart --menu Cart --drive omni --dae-axis-override package://cart_description/meshes/frame.dae=urdf
```

The reverse also works: set `--dae-axis urdf` and use `=asset` for exceptions. Check the reported mesh counts and preview the generated URDF from the front and side before building. These options leave STL and explicitly textured DAE panels unchanged.

For example, replace the paths below with your own package and model names. A Xacro with a Gazebo `VelocityControl` system and a `/cart/cmd_vel` topic should produce an omnidirectional profile using that topic.

```powershell
& $py tools/prepare_robot.py ../cart_description/urdf/cart.urdf.xacro ../cart-test --name cart --menu Cart --xacro
$model = "../cart-test/cart_description/urdf/cart.urdf"
& $py tools/bringup.py $model --dry-run
```

Omit `--xacro` for a plain URDF. Check the printed profile, then use the generated URDF in the [Unity build steps](quickstart.md#build-a-local-avatar). The root menu entry in this example is **Cart**.
