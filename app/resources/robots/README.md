# Robot library

Industrial robots for ctrl3CAD, made by `tools/robots.py` from the ROS-Industrial support packages:
each robot's kinematics (joint origins in mm and degrees, axes, limits, speeds, passive linkage joints)
from its URDF/xacro, and its visual meshes (STL/COLLADA) turned into one binary STL per link in the
link's own frame, in mm, simplified to at most 24000 triangles per robot, each triangle's colour in its
attribute (0x8000 | RGB555).

Sources (the commits they were made from):

- kuka_experimental 8d9292b04a22628b1b78d989e2ddd3abb913bf92
- abb 45f4769d826cf3ac62a65495f2db67b78b0c81df
- fanuc d8f42bd73584b255df87098395512538882caea1
- Universal_Robots_ROS2_Description d2d53bb3dd80ff343852c01464474fd2aee18453
- motoman 846fbbc57c60223f12bf4795ea6404982d57709e
- staubli 367d92ec7432867d9ba87c3399d49a940c4afc67, staubli_experimental 256a71acea2161b64e12af1a6b925a7f26695007
- khi_robot 678dd3fbc4f75fd76c1fd5277116d0edc6528f13

- KUKA: https://github.com/ros-industrial/kuka_experimental, Apache License 2.0 (LICENSE-KUKA-Apache-2.0.txt)
- ABB: https://github.com/ros-industrial/abb, Apache License 2.0 (LICENSE-ABB-Apache-2.0.txt)
- FANUC: https://github.com/ros-industrial/fanuc, BSD 3-Clause (LICENSE-FANUC-BSD-3-Clause.txt)
- Universal Robots: https://github.com/UniversalRobots/Universal_Robots_ROS2_Description, BSD 3-Clause
  (LICENSE-UR-description-BSD-3-Clause.txt); the meshes under Universal Robots A/S' Terms and Conditions for Use
  of Graphical Documentation (LICENSE-UR-Graphical-Documentation.txt, also in each ur_* folder).
  © 2023 Universal Robots A/S. Use hereof is subject to Universal Robots A/S' Terms and Conditions for Use of
  Graphical Documentation. The UR meshes are not recoloured.
- Yaskawa: https://github.com/ros-industrial/motoman, BSD 3-Clause (LICENSE-Yaskawa-motoman-BSD-3-Clause.txt)
- Staubli: https://github.com/ros-industrial/staubli and /staubli_experimental, Apache License 2.0
  (LICENSE-Staubli-Apache-2.0.txt)
- Kawasaki: https://github.com/Kawasaki-Robotics/khi_robot, BSD 3-Clause (LICENSE-Kawasaki-BSD-3-Clause.txt), the
  kinematics only: its meshes come from Kawasaki's CAD data under Kawasaki's own disclaimer and are not
  redistributed here; the Kawasaki robots' shapes are plain ones drawn by ctrl3CAD.
- Delta robots (ABB IRB 360 FlexPicker, FANUC M-1iA and M-3iA, KUKA KR DELTA, Yaskawa MPP3H): drawn by ctrl3CAD
  (tools/delta_robots.py) from the makers' published working range and sizes - no maker data is used; their
  geometry is close to the data sheets, not exact. Same licence as ctrl3CAD.

The meshes were changed (simplified, scaled to mm, moved into each link's frame, recoloured to the
makers' usual colours; ABB's arms got a plain red plate where the maker puts its label - no logo is
drawn). The models are the
ROS-Industrial project's, not the makers': check them against the maker's data sheet before relying
on them. KUKA, ABB, FANUC, Universal Robots, Yaskawa, Motoman, Staubli, Kawasaki, FlexPicker and KR DELTA are trademarks of their owners.
