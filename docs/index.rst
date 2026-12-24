vrchat_ros2
===========

.. rst-class:: lead

   Bring a ROS 2 robot into an existing VRChat world. Drive it from an avatar menu or a ROS 2 node, then inspect its view of the world in RViz2.

.. raw:: html

   <video controls playsinline preload="metadata" width="1920" height="1080" style="width:100%;height:auto" poster="_static/tsukuyomi.jpg" aria-label="A robot in TSUKUYOMI, PR2 and its point cloud in RViz2, and Gazebo model conversion">
     <source src="_static/vrchat_ros2-demo.mp4" type="video/mp4">
     <a href="_static/vrchat_ros2-demo.mp4">Download the silent demo</a>
   </video>

Filmed in `【公式】仮想空間＜ツクヨミ＞【超かぐや姫！】 <https://vrchat.com/home/world/wrld_2dfd7562-8127-4091-856b-f34a2947b22b>`_ (opening and closing scenes).

At 0:10, watch PR2 move alongside its live RGB-D point cloud in RViz2.
At 0:31, see how to reuse a Gazebo robot description. The converter reads URDF or Xacro and maps :doc:`supported drive and sensor settings <guide/catalog>`. Build the avatar with the VRChat SDK in Unity.

**Documentation** |release| · PC VRChat · ROS 2 Lyrical, Jazzy and Humble

Start with :doc:`TurtleBot3 Burger <guide/quickstart>` for a first drive.
Choose :doc:`PR2 <guide/robots>` for a head-mounted RGB-D camera and a base laser.
To adapt your own robot, start with the :doc:`plugin catalog <guide/catalog>`.

.. toctree::
   :caption: Getting started
   :maxdepth: 1

   guide/quickstart
   guide/robots
   guide/session

.. toctree::
   :caption: Plugin reference
   :maxdepth: 1

   guide/catalog
   guide/motion
   guide/sensors
   guide/visibility

.. toctree::
   :caption: Experiments and support
   :maxdepth: 1

   guide/experiments
   guide/troubleshooting

What does the simulation cover?
-------------------------------

The avatar carries a rigid robot. ROS 2 integrates planar velocity commands while the VRChat client supplies rendered images and raycast observations. No world-side scripts or Gazebo process are required. Obstacles do not physically stop the robot.

`Source code <https://github.com/decwest/vrchat_ros2>`_ · `Integration tests <https://github.com/decwest/vrchat_ros2/actions/workflows/ros.yml>`_
