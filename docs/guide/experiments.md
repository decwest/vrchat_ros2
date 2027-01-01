# Experiments and limitations

## What has been tested?

| Test | Evidence | Open question |
|---|---|---|
| ROS 2 integration | Lyrical, Jazzy and Humble CI with simulated OSC and image inputs | Behavior on each user's Windows machine |
| PC VRChat driving | Burger and PR2 moved in live trials | Independent setup on a clean machine |
| Fresh Unity project | The SDK sample avatar drove Burger and PR2 on the development PC. PR2 also supplied LiDAR and RGB-D data to ROS 2 and a colored point cloud in RViz2. | First-time setup on another PC |
| Shared world | Friends observed a custom robot in standalone mode after an avatar reload | Consistency on late join and remote motion smoothness |
| Local avatar sensing | A PR2 test build observed its wearer | Remote player detection |
| Nav2 | Forward slowdown and stopping in a controlled trial | Route planning, avoidance and blind spots |

## A stationary participant

In a single-user PR2 trial, the wearer stepped in front of the anchored robot. The camera and laser included the world and both player layers. Over a stable six-second interval, all 178 depth frames contained a point closer than 3.5 m in each of three height bands. The laser produced no new scans during this interval.

| Height above the base | Before | Stable interval | After |
|---|---:|---:|---:|
| 0.20–0.40 m | 4.609 m | 2.565 m | 4.609 m |
| 0.50–0.90 m | 4.607 m | 2.457 m | 4.607 m |
| 1.00–1.50 m | 4.605 m | 2.572 m | 4.605 m |

Each value is the median of the nearest horizontal distance across the 27 central directions per frame. The threshold was selected after observing this background. There was no independent ground truth. These observations establish feasibility for this scene only.

## Repeat with another participant

For an uploaded PR2 with split position, follow the [PC observer trial](observer.md) for short and long routes, observer ratings and CSV export.

Agree on what will be measured before starting. Use an uploaded avatar in a private instance and compare the anchor against a shared landmark. Record an empty background, a stationary interval, a crossing and a second empty background. Check what each participant sees after rejoining. Keep remote-player results separate from wearer observations. A local SDK test avatar alone cannot establish shared visibility.
