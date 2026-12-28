vrchat_ros2
===========

.. rst-class:: lead

   Bring a ROS 2 robot into an existing VRChat world. Drive it from an avatar menu or a ROS 2 node, then inspect its view of the world in RViz2.

.. figure:: _static/tsukuyomi.jpg
   :alt: A mobile robot at the red torii gate in TSUKUYOMI
   :width: 100%

   Screenshot from `【公式】仮想空間＜ツクヨミ＞【超かぐや姫！】 <https://vrchat.com/home/world/wrld_2dfd7562-8127-4091-856b-f34a2947b22b>`_. This image is outside the project's MIT license. See :doc:`guide/credits`.

**Documentation** |release| · PC VRChat · ROS 2 Lyrical, Jazzy and Humble

Start with :doc:`guide/ai-setup` or follow the :doc:`PR2 quickstart <guide/quickstart>` yourself.
The :doc:`guide/robots` also covers PR2 sensors, TurtleBot3 Burger and your own model.

.. toctree::
   :caption: Getting started
   :maxdepth: 1

   guide/ai-setup
   guide/requirements
   guide/quickstart
   guide/diagnostics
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
   guide/observer
   guide/troubleshooting
   guide/credits
   license

What does the simulation cover?
-------------------------------

The avatar carries a rigid robot. ROS 2 integrates planar velocity commands while the VRChat client supplies rendered images and raycast observations. No world-side scripts or Gazebo process are required. Obstacles do not physically stop the robot.

`Source code <https://github.com/decwest/vrchat_ros2>`_ · `Integration tests <https://github.com/decwest/vrchat_ros2/actions/workflows/ros.yml>`_
