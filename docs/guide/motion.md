# Motion and pose

## DiffDrive

Use one Gazebo drive plugin. The converter accepts the `gz::sim::systems::` and `ignition::gazebo::systems::` prefixes.

```xml
<gazebo>
  <plugin filename="gz-sim-diff-drive-system" name="gz::sim::systems::DiffDrive">
    <left_joint>wheel_left_joint</left_joint>
    <right_joint>wheel_right_joint</right_joint>
    <wheel_separation>0.16</wheel_separation>
    <wheel_radius>0.033</wheel_radius>
    <topic>/cmd_vel</topic>
    <odom_topic>/odom</odom_topic>
  </plugin>
</gazebo>
```

Hybrid reads the topic names and accepts `geometry_msgs/msg/TwistStamped` with `linear.x` in m/s and `angular.z` in rad/s. Lateral commands are rejected. The avatar moves as a rigid body. Wheel geometry, contact forces and torque do not enter this calculation.

## MecanumDrive

Keep the [Gazebo MecanumDrive](https://gazebosim.org/api/sim/10/classgz_1_1sim_1_1systems_1_1MecanumDrive.html) declaration in the original URDF or Xacro. The converter selects `omni` automatically. Use the joint names and dimensions of your own base.

```xml
<gazebo>
  <plugin filename="gz-sim-mecanum-drive-system" name="gz::sim::systems::MecanumDrive">
    <front_left_joint>front_left_wheel_joint</front_left_joint>
    <front_right_joint>front_right_wheel_joint</front_right_joint>
    <back_left_joint>rear_left_wheel_joint</back_left_joint>
    <back_right_joint>rear_right_wheel_joint</back_right_joint>
    <wheel_separation>0.42</wheel_separation>
    <wheelbase>0.50</wheelbase>
    <wheel_radius>0.08</wheel_radius>
    <topic>/cart/drive</topic>
    <odom_topic>/cart/odom</odom_topic>
  </plugin>
</gazebo>
```

Hybrid reads `topic` and `odom_topic`. Set both explicitly to share names with Gazebo. Omitted fields keep the Hybrid defaults `cmd_vel` and `odom`, which differ from Gazebo's model-scoped defaults. Send `geometry_msgs/msg/TwistStamped` with positive X forward, positive Y left and positive yaw counterclockwise. All three components can be combined. The output is `nav_msgs/msg/Odometry`.

The avatar uses planar body motion. Wheel joints, roller contact, dimensions and custom TF settings are ignored. Review `compatibility.json` before driving. Select only one drive system in the expanded model. A conflicting `--drive differential` or a different `odom_topic` from OdometryPublisher fails conversion.

## Velocity and acceleration limits

For DiffDrive and MecanumDrive, put the signed limits inside the Gazebo drive plugin in your source URDF or Xacro. Regenerate the prepared model and relaunch ROS 2. These limits apply to the ROS body controller in both launch modes. Standalone avatar animations and the separate ros2_control launch do not use this profile.

```xml
<min_velocity>-0.15</min_velocity>
<max_velocity>0.20</max_velocity>
<min_acceleration>-0.30</min_acceleration>
<max_acceleration>0.40</max_acceleration>
<min_angular_velocity>-0.30</min_angular_velocity>
<max_angular_velocity>0.40</max_angular_velocity>
<min_angular_acceleration>-0.60</min_angular_acceleration>
<max_angular_acceleration>0.80</max_angular_acceleration>
```

| Quantity | Common min / max | Linear override | Angular override |
| --- | --- | --- | --- |
| Velocity | `min_velocity`, `max_velocity` | `min_linear_velocity`, `max_linear_velocity` | `min_angular_velocity`, `max_angular_velocity` |
| Acceleration | `min_acceleration`, `max_acceleration` | `min_linear_acceleration`, `max_linear_acceleration` | `min_angular_acceleration`, `max_angular_acceleration` |

Each override replaces only the corresponding side of a common bound. A missing bound stays unrestricted within the Hybrid command envelope. For symmetric limits, specify both signs. MecanumDrive limits X and Y independently in m/s and m/s². Angular bounds apply to yaw in rad/s and rad/s². The effective values appear under `profile.limits` in `compatibility.json`. Jerk is ignored.

In this example the robot takes 0.50 s to reach +0.20 m/s from rest. A zero command from that speed takes about 0.67 s to brake at −0.30 m/s². From reverse, the positive acceleration bound governs braking. Continue streaming zero commands through the ramp. A single zero command is subject to the same command timeout as any other target.

Hybrid rejects duplicate, nonfinite and malformed settings. Velocity bounds must include zero and configured acceleration bounds must allow braking in both directions. Existing input guards remain in effect before limiting. Commands above 1 m/s combined linear speed or π rad/s yaw are rejected. Command expiry, invalid input, pause, reset and workspace protection cancel the ramp immediately. Allow room for ordinary braking and use session pause for an immediate stop.

## VelocityControl

Use `gz::sim::systems::VelocityControl` for omnidirectional bases. The `topic` field selects the command topic. Positive `linear.y` moves left in the robot frame. If the source has no supported drive plugin, `--drive omni` selects this mode. Plain descriptions without controller declarations default to differential drive with a diagnostic. If a model has an unrecognized simulator plugin or a ros2_control block and no recognized drive, explicitly specify `--drive differential` or `--drive omni`.

## OdometryPublisher

The managed session integrates commanded motion. The `odom_topic` field selects the `nav_msgs/msg/Odometry` output. The default is `/odom` with TF from `odom` to `base_footprint`. Conflicting topic declarations fail conversion.

## PosePublisher

Select `--pose` or declare a Gazebo PosePublisher. ROS 2 publishes the measured robot position and yaw as `geometry_msgs/msg/PoseStamped` on `/world/pose`, with `header.frame_id` set to `world`. Existing clients can keep using `/vrchat/pose`. Both topics carry the same stamped measurement. Subscribe to one of them. Unity (X, Y, Z) maps to ROS (Z, −X, Y) in metres. The frame name changed in Phase 9.1. Update consumers and rebuild the ROS image together. Odometry still starts at the anchor in `odom`. The managed session publishes [world TF and entity state](session.md#world-tf-and-entities) when a fresh anchored observation is available.

To measure pose without a stream camera, prepare a fresh desktop PR2 from the repository root.

```powershell
& $py -m pip install mss
& $py samples/pr2.py ../pr2-pose --pose --lidar
$model = "../pr2-pose/pr2_description/urdf/pr2.urdf"
& $py tools/bringup.py $model --dry-run
```

Rebuild the Hybrid avatar with that URDF and [start the session](session.md) with Spout off. While anchored, the local client draws a 64 × 16 marker eight physical pixels from the top and left of the VRChat game area. Windows reads only that rectangle. Keep it visible at native resolution. A covered or minimized window, scaling or post-processing can interrupt observations. Missing, corrupt or repeated packets do not produce fresh poses. Desktop mode is the target for this path. Headset mirroring is unverified.

RGB-D automatically includes pose in the Spout stream. Previously generated Spout profiles keep their original transport. Use the same generated URDF on both sides.

Compare changes relative to the starting pose when checking odometry. This observation covers the robot and does not report participant poses or every robot link.

## Workspace

Prepared Hybrid robots default to ±5 m per planar axis relative to the initial robot pose. This is a square in the odometry frame. Turning does not rotate its boundaries. Walking away from an anchored robot does not consume travel. Sensor ranges are independent.

Set the half-width in metres when generating a model with `samples/pr2.py`, `samples/turtlebot3_burger.py` or `tools/prepare_robot.py`. For example:

```powershell
& $py samples/pr2.py ../pr2-long --workspace-extent 100
$model = "../pr2-long/pr2_description/urdf/pr2.urdf"
& $py tools/bringup.py $model --dry-run
```

Alternatively put this element directly under `<robot>` in the source URDF or Xacro:

```xml
<vrchat_workspace extent="100"/>
```

The source element and CLI must agree if both are present. The prepared `<vrchat>` profile stores `workspace_extent`. The converter accepts 0.01 to 200 m, from one standalone step to the current experimental upper bound. This is a software range, not a guarantee of visibility or tracking.

**Rebuild the avatar and use the same generated URDF for ROS 2.** Update the Docker image when upgrading from a version without workspace support. OSC packets carry normalized positions without a scale identifier. A 100 m avatar with a 5 m bridge will move 20 times farther than commanded. Check the extent printed by bringup before enabling motion. For the optional PC Pilot, pass `--model` with the prepared URDF. The standalone OSC demo and pose trial accept `--workspace-extent` and keep their original trajectories.

Velocity control rejects a step that would leave the square and stops at the last valid pose. Command motion back inside to resume. Managed sessions report `workspace_extent_m` and `workspace_limited` on `/diagnostics`. A blocked translation stays flagged until translation succeeds or the session resets. Standalone uses 1 cm increments. PC Pilot rejects a whole menu move if its endpoint would exceed the limit.

Long ranges are experimental. With default [VRChat float synchronization](https://creators.vrchat.com/avatars/animator-parameters/), observers receive roughly one position step per 1/127 of the half-width (about 79 cm at ±100 m). The local OSC input has higher precision. Check remote motion, visibility and pose feedback separately. The optional legacy Contact probe remains calibrated for the original workspace.

### Experimental split position for observers

For ROS 2 control, try `--position-sync split` with `samples/pr2.py` or
`tools/prepare_robot.py`. The equivalent source setting is
`<vrchat_workspace extent="100" position_sync="split"/>`. The default is
`single`. Use a fresh output directory, reinstall the avatar, rebuild the
Docker image and pass the same prepared URDF to bringup and PC Pilot.
For direct OSC demo and pose trial scripts pass both flags explicitly.

```powershell
& $py samples/pr2.py ../pr2-split --workspace-extent 100 --position-sync split
```

Split mode adds two synced floats (16 bits). It changes OSC translation only.
Standalone and yaw retain their original encoding. Do not mix encodings
during a session. The receiver combines X and Z with their respective
fine offsets. Each OSC pose is sent in a single immediate bundle. This
keeps the values together on the PC, but does not guarantee matching
interpolation or arrival times on other clients. A mismatched update can
cause a visible jump. Use the default for shared experiments until you
verify the split avatar with a second client.

Use the [PC observer trial](observer.md) to compare a short drive and longer runs at shared landmarks.

### Looking away from the robot

The pose and RGB-D panels use screen-space shaders. Unity still tests their
mesh bounds against the viewing camera before running those shaders. The
installer expands the horizontal half-width of both panels to the distance
from the origin to a workspace corner plus 12 m. The vertical half-height
remains 12 m. Rebuild older avatars to apply this change. It does not extend
the range of the depth camera or LiDAR.

Stay near the lock point during long runs. Moving far away from the lock
point, changing elevation, hiding the avatar or turning off Spout can still
interrupt feedback. Treat missing data as unknown.
