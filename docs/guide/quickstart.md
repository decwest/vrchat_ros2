# First drive with PR2

**Goal** — Drive PR2 without sensors from the Expressions menu. This path requires no ROS installation, Spout stream, avatar upload or world modifications.

For assisted setup, copy the [AI setup prompt](ai-setup.rst) into a coding agent on your Windows PC. You can also run [setup diagnostics](diagnostics.md) at any stage.

## Prepare the PC

Check the [build requirements](requirements.md#build-the-avatar) first. These PowerShell instructions use Git, Windows Python 3.12 and PC VRChat. You can start from a new **Avatars** project in Creator Companion. The SDK includes a sample avatar. If you prefer your own avatar, work in a project copy and leave one free slot in its root Expressions menu.

Check that `python --version` prints Python 3.12. If it opens the Microsoft Store or prints only `Python`, replace `python` in the environment creation command with `py -3.12` or the full path to your Python 3.12 executable.

From PowerShell, clone the repository and create an isolated Python environment. If you already have a development checkout, open PowerShell in its root and start at the `python -m venv` line.

```powershell
git clone https://github.com/decwest/vrchat_ros2.git
Set-Location vrchat_ros2
python -m venv ../vrchat-env
$py = "../vrchat-env/Scripts/python.exe"
& $py -m pip install numpy pymeshlab==2025.7.post1 xacro==2.2.0
```

## Generate PR2

For the first drive, leave the sensors off. If you prefer [TurtleBot3 Burger](robots.md#turtlebot3-burger), use its generation commands instead.

```powershell
& $py samples/pr2.py ../pr2-demo
$model = "../pr2-demo/pr2_description/urdf/pr2.urdf"
& $py tools/bringup.py $model --dry-run
```

Keep this PowerShell window open. The next examples reuse `$py` and `$model`.

The script uses Git to fetch a pinned revision of `pr2_description`, fixes the arms in a transport pose and prepares the meshes. Keep the generated package together. The dry run should show `pr2.urdf (omni)` and `Spout: off` with no scan topic. Use a fresh output directory to regenerate a model.

## Build a local avatar

1. In Unity, open **Window → Package Manager → + → Add package from disk** and select `unity/VRChatROS2/package.json` in this checkout.
2. For the SDK sample, open **Avatar Dynamics Robot Avatar PC** under `Packages/com.vrchat.avatars/Samples/Dynamics/Robot Avatar` and select the root with the VRC Avatar Descriptor. If the sample is hidden, import **Robot Avatar** from the **Samples** tab of **VRChat SDK - Avatars** in Package Manager. Save a copy in **Assets** before editing. For your own avatar, select its root in the scene instead.
3. Choose **Tools → VRChat ROS 2 → Create Hybrid avatar from mesh URDF** and select the generated URDF at `$model`.
4. Disable the original avatar, keep the generated copy active and save to a new scene. In the VRChat SDK panel, select the PC target and run **Build & Test**.
5. In VRChat, enter a private instance and choose the local build under **Avatars → Other → SDK Test Avatars**.

## Test the anchor and drive

The generated menu uses Japanese labels. The positions below refer to the PR2 menu.

1. Open **Expressions → PR2**. Select the sixth item (setup) and leave **OSC** off.
2. Choose the first item (anchor). Step sideways and check that PR2 stays in place.
3. Go back one level. Choose the first item to advance 50 cm. Wait for the motion to finish, then try the second item for a 45° right turn or the third for a 50 cm step to the right.
4. Select **STOP**. Open setup again and choose the fifth item to return to follow mode.

Next, [connect ROS 2](session.md) with the same model or [add sensors to PR2](robots.md#pr2).
