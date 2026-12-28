# Test motion with a PC observer

Use this protocol to check how an uploaded PR2 appears to another person.
The script measures the wearer's shader pose and odometry. Only an observer
on another client can report remote visibility, alignment and smoothness.

## Before meeting

- Use two PC clients in the same private instance. The observer needs only
  VRChat. Agree on the route and what to record. The CSV contains local
  motion data and manually entered ratings. It contains no images or usernames.
- Use a private uploaded Hybrid avatar on the operator's account. Select it
  from **My Avatars**. A local SDK Test Avatar cannot be used for this test.
- Use the exact prepared URDF that built the avatar. This procedure expects
  a 100 m half-width, split position, Spout pose, default topics
  (`/cmd_vel`, `/odom`, `/vrchat/pose`) and the default `/vrchat` services.
  The [sensor PR2](robots.md) supports this configuration. To prepare a
  new model, use the following options before installing in Unity.

```powershell
& $py samples/pr2.py ../pr2-split --lidar --rgbd --workspace-extent 100 --position-sync split
```

Skip generation if you already have the matching model. Rebuild the image
from the repository root to include the trial and position sync diagnostic.
Preview either route without starting ROS, VRChat or Docker containers.

```powershell
docker build -t vrchat-ros2:observer .
& $py tools/observer_trial.py short --dry-run
& $py tools/observer_trial.py long --distance 100 --dry-run
```

## Agree on a starting point

1. Pick a flat, clear lane with visible floor markings and room beyond
   the turnaround. There is no collision avoidance. Start with at least
   2 m clear for the short route. Inspect both directions before each leg.
2. The observer should allow the operator's avatar to display and watch
   from the side, clear of the route. Note avatar visibility and distance
   settings. Agree on a stop signal and one landmark beside the robot.
3. On the operator PC, stop Pilot and any other velocity publisher. Enable
   VRChat OSC and Spout Stream, include your own avatar, close the menus
   and stand still facing down the lane. Leave the robot in follow mode.
4. In PowerShell A, start the [managed session](session.md). Keep this
   window open. Adjust the paths to match your installation.

```powershell
$py = "../vrchat-env/Scripts/python.exe"
$model = "../pr2-split/pr2_description/urdf/pr2.urdf"
& $py tools/bringup.py $model --name pr2-peer --image vrchat-ros2:observer
```

Wait for **PAUSED** and **ready**. Check that both people see the same
robot at the same mark. Take a small step sideways, then return. If the
observer sees the robot follow you, end the session and reload the avatar
before retrying. Keep the wearer near the anchor during the trial.
A ready session does not establish obstacle clearance.

## Run the short route first

In PowerShell B, enter the container. Keep the shell open for both routes.

```powershell
docker exec -it pr2-peer bash
```

Inside that shell:

```bash
source /ws/install/setup.bash
cd /ws
ros2 run vrchat_ros2_bridge sim status
python3 tools/observer_trial.py short --output /tmp/short.csv
```

Type `go` only after the observer is ready. The robot moves 1.5 m at
up to 0.25 m/s, pauses for a report, then reverses to zero on the next
`go`. Each leg takes about 7 seconds. Watch for a jump near 0.394 m and
1.181 m in both directions. Ask whether the robot moved smoothly, whether
it remained visible, and which landmark it stopped beside.

At each stop enter one observer rating for the preceding leg.
Use separate notes for additional observations or multiple observers.

| Entry | Meaning |
|---|---|
| `ok` | Visible, smooth and aligned with the agreed mark |
| `jump` | Stepping, snapping or a sudden reversal |
| `hidden` | Robot or avatar disappeared |
| `offset` | Stopped at a different landmark |
| `follow` | Stayed attached to the wearer |
| `unknown` | Missed the movement or could not judge |

## Extend the distance

Start near zero only after a successful short test. Choose a maximum
of 5, 10, 25, 50 or 100 m. Use a fresh filename for every run.
For example, the 25 m test takes about 100 seconds of travel plus slowing
and observer stops. The full 100 m run takes at least 6 minutes 40 seconds.

```bash
python3 tools/observer_trial.py long --distance 25 --output /tmp/long25.csv
```

The full route is **0 → 5 → 10 → 25 → 50 → 100 → 50 → 25 → 10 → 5 → 0 m**.
The robot reverses without turning. The operator must enter `go` for
each leg. At an intermediate outbound stop, enter `back` at the next
drive prompt to plan an early return through the same marks. Confirm
each reverse leg separately. Entering a rating never starts motion.

First keep the observer near the origin to test visibility at distance.
For a second pass let the observer walk alongside to separate distance
culling from motion jumps. For a late join test, hold at 5 m while the
observer rejoins. Compare the landmark before moving again. Record the
first point where the views diverge and whether reloading restored them.

## Stop and save

During motion press **Ctrl+C** in the trial terminal to request zero
velocity and pause. At a drive prompt, Enter ends the trial without
starting a new leg. Check the session after any interruption. If needed,
run the pause command below in another PowerShell window.

```powershell
docker exec pr2-peer bash -c 'source /ws/install/setup.bash && ros2 run vrchat_ros2_bridge sim pause'
```

The automatic checks cover session state, fresh local feedback, controller
conflicts, travel limits and checkpoint alignment. If the session loses
tracking, inspect the cause before restarting. Do not reset while far
away unless both people expect a jump to the origin.

After the last report, run these commands inside the container:

```bash
ros2 run vrchat_ros2_bridge sim status
ros2 run vrchat_ros2_bridge sim stop
exit
```

Check follow mode on both PCs. **Copy the logs before closing PowerShell A.**
The launcher removes the container on exit. In PowerShell B copy only the
files you created, using a new destination for each session.

```powershell
$results = "../observer-" + (Get-Date -Format yyyyMMdd-HHmmss)
New-Item -ItemType Directory $results
docker cp pr2-peer:/tmp/short.csv $results
docker cp pr2-peer:/tmp/long25.csv $results
Import-Csv "$results/short.csv" | Where-Object event -eq observer
```

Press Ctrl+C in PowerShell A and turn off Spout. The CSV uses elapsed
seconds and positions relative to the start of the trial. Sample rows
pair a local shader callback with the latest odometry. They are not
time-synchronized measurements of remote error. Compare `hold` rows
with `observer` ratings and notes from the other PC. Report missing
observations separately from successful runs.
