# Troubleshooting

## The robot follows me after anchoring

In standalone mode, leave the robot's OSC switch off. For ROS 2 control, enable OSC in VRChat and keep the launcher running. Check `ros2 run vrchat_ros2_bridge sim status` inside the container. A second relay or controller can occupy UDP port 9001.

## The session stays paused

Check the readiness message before running `sim play`. A pause is expected at startup. If the external-control acknowledgment is missing, check the worn Hybrid avatar and OSC. If pose or camera data is missing, verify the stream before retrying. A reset clears old motion commands.

## Spout is missing or the camera is blank

In the same Windows environment, run `& $py tools/shader_stream.py --list-spout`. Enable Spout Stream on the VRChat stream camera. Include your own avatar in its view and look for the encoded pattern in the preview. For a different sender name, pass `--spout NAME` to the launcher. Lens Visibility can be turned off. Turn Spout off after the experiment.

## LiDAR stops publishing

A constant range may produce no new OSC events. Check `scan_state` and `scan_age_s` in the status output. Use the depth stream for repeated observations. A missing central pixel or a stale scan does not prove free space.

## A friend sees the wrong pose

Check whether the wearer is using an uploaded avatar. Return to follow mode and reload the avatar before anchoring again. This recovered one session. Confirm the shared position against a landmark before collecting observations.
