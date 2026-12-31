# wolf_gazebo_interface

This standalone repository contains Gazebo hardware-interface plugin implementations.

**Distribution boundary:** this repository is not selected by the maintained
[WoLF meta-repository](https://github.com/graiola/wolf) and is not included in
the supported Ubuntu 24.04 / ROS 2 Jazzy / Gazebo Harmonic application image.

The coordinated WoLF robot descriptions use the standard Gazebo Harmonic `gz_ros2_control` backend. This repository is not required by that build; its plugin is not an admitted runtime dependency.

For the coordinated current distribution, component ownership and installation,
use [WoLF](https://github.com/graiola/wolf) and
[wolf-setup](https://github.com/graiola/wolf-setup).
