# First drive with TurtleBot3 Burger

**Goal** — Drive a local test robot from the Expressions menu. This path requires no ROS installation, Spout stream, avatar upload or world modifications.

For assisted setup, copy the [AI setup prompt](https://github.com/decwest/vrchat_ros2#set-up-with-an-ai-agent) into a coding agent on your Windows PC. You can also run [setup diagnostics](diagnostics.md) at any stage.

## Prepare the PC

Use Windows, PC VRChat, Git, Python 3.12 and an avatar project managed by VRChat Creator Companion. The tested editor and Avatars SDK combination is Unity 2022.3.22f1 and SDK 3.10.7. You can start from a new **Avatars** project in Creator Companion. The SDK includes a sample avatar. If you prefer your own avatar, work in a project copy and leave one free slot in its root Expressions menu.

Check that `python --version` prints Python 3.12. If it opens the Microsoft Store or prints only `Python`, replace `python` in the environment creation command with `py -3.12` or the full path to your Python 3.12 executable.

From PowerShell, clone the repository and create an isolated Python environment. If you already have a development checkout, open PowerShell in its root and start at the `python -m venv` line.

```powershell
git clone https://github.com/decwest/vrchat_ros2.git
Set-Location vrchat_ros2
python -m venv ../burger-env
$py = "../burger-env/Scripts/python.exe"
& $py -m pip install numpy pymeshlab==2025.7.post1 xacro==2.2.0
& $py samples/turtlebot3_burger.py ../robots-lite --lidar
$model = "../robots-lite/turtlebot3_description/urdf/turtlebot3_burger.urdf"
& $py tools/bringup.py $model --dry-run
```

Keep this PowerShell window open. The next examples reuse `$py` and `$model`.

The sample fetches pinned ROBOTIS files, checks their hashes and simplifies the visual meshes. Keep the generated package together. The dry run should show differential drive, LiDAR targeting the world and Spout off. Use a fresh output directory to regenerate a model.

## Build a local avatar

1. In Unity, open **Window → Package Manager → + → Add package from disk** and select `unity/VRChatROS2/package.json` in this checkout.
2. For the SDK sample, open **Avatar Dynamics Robot Avatar PC** under `Packages/com.vrchat.avatars/Samples/Dynamics/Robot Avatar` and select the root with the VRC Avatar Descriptor. If the sample is hidden, import **Robot Avatar** from the **Samples** tab of **VRChat SDK - Avatars** in Package Manager. Save a copy in **Assets** before editing. For your own avatar, select its root in the scene instead.
3. Choose **Tools → VRChat ROS 2 → Create Hybrid avatar from mesh URDF** and select the generated Burger URDF.
4. Disable the original avatar, keep the generated copy active and save to a new scene. In the VRChat SDK panel, select the PC target and run **Build & Test**.
5. In VRChat, enter a private instance and choose the local build under **Avatars → Other → SDK Test Avatars**.

## Test the anchor and drive

In **Expressions → Burger**, open the anchor/demo submenu. Leave the robot's OSC toggle off. Select the anchor action and step sideways. Burger should stay on the floor. Return one menu level, command a 50 cm advance, wait for it to finish and try a turn. Select **STOP**, then release the anchor to return to follow mode.

The generated menu currently uses Japanese labels. For Burger, the drive menu lists forward, turn right, STOP, reverse, setup and turn left in that order. In setup, the first item anchors the robot and the fifth releases it. The second and fourth items move the robot by two metres.

Next, [connect ROS 2](session.md) with the same model or [choose another robot](robots.md).
