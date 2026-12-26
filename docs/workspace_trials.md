# Phase 8 workspace comparison

Use ROS 2 with one robot in a flat private instance of an unmodified world.
Record client versions, avatar scale, visibility settings and the prepared URDF.
Start paused. Verify pose feedback and a 0.5 m move before long runs.

| Candidate | Trial | Failure to check |
| --- | --- | --- |
| A. Normalized position | Set ±5, 10, 25, 50, 100 and 200 m | Remote stepping and culling |
| B. Coarse and fine position | Cross positive and negative carry points in both directions | Partial updates and jumps |
| C. Moving origin | Repeat shifts without resetting odometry | Drift and inconsistent anchors |
| D. World frame | Revisit one world pose from different avatar starts | Placement feasibility and repeatability |

A is the default. B is opt-in for OSC. C and D are proposals. D concerns the reference frame
and may use B or C for transport. Measure combinations separately.

Drive at 0.5 m/s, holding for 5 seconds at each reachable checkpoint (5, 10,
25, 50 and 100 m), then reverse to the start. Repeat for each axis and sign.
Compare common route segments with the wearer stationary and walking alongside.
Stop on tracking loss. Missing scans do not establish clearance.

Compare odometry with shader pose relative to its first valid sample. Report
completed distance, return error, 95th percentile position error, largest
unexpected jump, longest feedback gap and boundary recovery. Log diagnostics,
scan freshness and RGB-D counts. Unchanged OSC readings may not be resent.

With consenting PC observers, compare alignment at fixed landmarks and visible
jumps after both fresh and late joins. Track culling separately. Prioritize
continuous ROS odometry, repeatable placement and recovery at 100 m, then
remote smoothness, parameter cost and standalone support. Extend to 200 m
after the 100 m case is stable.

## Off-screen sensor regression

Run the Unity batch test `CameraGridCheck.Run` on a generated Spout scene
with `-cameraScene Assets/YourScene.unity -cameraOutput <fresh-directory>
-viewExtent 100` for a 100 m half-width. Use a graphics device. The viewer
faces away from the robot at the origin-to-corner distance. Check both
panels in camera modes 1 and 2 and their absence in modes 0 and 3.

In a private instance, leave the operator at the lock point. Stop at 100 m,
look away for 10 seconds, then face the robot again. Record operator
confirmation separately from sensor timestamps. Verify the pose, RGB,
depth and cloud streams through the turn and the return trip. A steady
message rate alone cannot rule out a frozen image. Check for changing depth
or point counts as the robot moves. Report OSC scan hits separately.

### PR2 local trial (100 m half-width)

In Unity, the original 24 m box lost both panels in mode 1 with the viewer
141.4 m away and facing away. Workspace-sized bounds passed all four modes.
In a separate VRChat Build & Test run at up to 0.5 m/s, the relative shader
position reached 99.998 m and returned to 0.002 m. These are offsets from
the initial sample, not independently surveyed distances. Across 536.8 s
including stops and a short warm-up, 15,876 RGB/depth/cloud sets shared
timestamps. The longest observed callback gap was 61 ms across the four
pose and camera topics. The 60.85 s turnaround window yielded 1,801 sets.
Viewer orientation was not instrumented. LiDAR returned 3,198 messages
but was stale at the finish. This run does not establish continuous LiDAR
coverage or visibility for other clients.

## Split position checks

For each normalized horizontal coordinate u, transmit k/127 and
2(127u - k), where k = round(127u). The FX tree adds the second
parameter divided by 254 to the first and scales by the workspace extent.
Both values fit the signed float range. At 100 m half-width, nearest-step
quantization gives a nominal 3.10 mm step. This assumes the coarse value
round-trips to the intended network code.

Run `python tests/observer_replay.py` for a deterministic 100 m out-and-back
comparison at 0.5 m/s. The 10 Hz cadence and nearest rounding are illustrative.
These are target positions before rendering, not measured network rates.

| Model | Peak error | Largest target change | Unchanged updates |
| --- | ---: | ---: | ---: |
| Single | 393.70 mm | 787.40 mm | 3746/4000 |
| Split, paired | 1.55 mm | 52.70 mm | 0/4000 |
| Split, fine one tick late | 738.93 mm | 840.10 mm | 1/4000 |

For the generated hybrid scene, run Unity in batch mode with
`-executeMethod SplitPositionCheck.Run -splitScene Assets/YourScene.unity -extent 100`.
This exercises the actual FX graph with IsLocal false at every carry point.
It does not simulate VRChat network delivery.

Before a shared run, verify the bundled OSC input locally at 0.39, 0.40 and
1.5 m and return to zero. With a second PC client, compare both modes over
the same route. Watch the first carry at 0.394 m, repeat in reverse, stop
at 5, 50 and 100 m, then return. Check alignment at landmarks, snapping,
late joins, and whether the observer sees the robot remain fixed while the
wearer walks. Record local pose feedback separately from observer reports.
