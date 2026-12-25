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

A is implemented. B through D are proposals. D concerns the reference frame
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
