# Third-party content

The MIT license covers the original vrchat_ros2 code and documentation text. Third-party software, models and artwork retain their own terms. This independent project is not affiliated with or endorsed by VRChat Inc. or the world creators.

## Screenshot

`docs/_static/tsukuyomi.jpg` shows a robot in [【公式】仮想空間＜ツクヨミ＞【超かぐや姫！】](https://vrchat.com/home/world/wrld_2dfd7562-8127-4091-856b-f34a2947b22b). The image illustrates a live test in an existing world. It is excluded from the MIT license. No permission to reuse the depicted artwork or models is granted by this repository. Consult the [world guidelines](https://www.cho-kaguyahime.com/tsukuyomi-kansha-sai/news/detail.html?id=177), [fan creation guidelines](https://www.cho-kaguyahime.com/special/detail.html?id=1024) and [VRChat guidelines](https://hello.vrchat.com/video-content-guidelines) before sharing. The screenshot does not include a license to extract or redistribute world assets.

## Robot descriptions

The repository contains conversion code and example configurations. Obtain the following models separately. Retain upstream license notices and review the terms before distributing a converted model or uploading an avatar.

| Model | Source and handling |
|---|---|
| TurtleBot3 Burger | The sample downloads [ROBOTIS files](https://github.com/ROBOTIS-GIT/turtlebot3/tree/0def6a8d61f169a5727846a6aa7d79ebf4406b0a) and keeps the upstream Apache-2.0 license and a modification note in the output. |
| PR2 | The sample fetches [pr2_description](https://github.com/PR2/pr2_common/tree/9a8e4fbcf66523ca14faf651c23513ee1ac29ccb/pr2_description). The upstream package declares BSD. See the generated `upstream-package.xml` and `SOURCE.txt` for provenance. |
| Castella | The example requires your own authorized copy of the private Castella model. Model files are not included. |
| WHILL CR2 | Supply your own description package and check the terms of your copy. |

## Software and avatars

Install Unity, the VRChat SDK and your avatar separately. The Robot Avatar sample comes with the SDK and has its own license file. See the [VRChat SDK terms](https://hello.vrchat.com/legal/sdk). The optional [RViz2 control panel](https://github.com/decwest/q_simulation_interfaces) is a separate Apache-2.0 project. The optional Docker build installs its LICENSE and NOTICE.

## Project license

The full MIT license is in `LICENSE` at the repository root. See the [source repository](https://github.com/decwest/vrchat_ros2).
