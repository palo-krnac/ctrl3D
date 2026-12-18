# Robot library

Industrial robots for ctrl3D, made by `tools/robots.py` from the ROS-Industrial support packages:
each robot's kinematics (joint origins in mm and degrees, axes, limits, speeds, passive linkage joints)
from its URDF/xacro, and its visual meshes (STL/COLLADA) turned into one binary STL per link in the
link's own frame, in mm, simplified to at most 24000 triangles per robot, each triangle's colour in its
attribute (0x8000 | RGB555).

Sources (the commits they were made from):

- kuka_experimental 8d9292b04a22628b1b78d989e2ddd3abb913bf92
- abb 45f4769d826cf3ac62a65495f2db67b78b0c81df
- fanuc d8f42bd73584b255df87098395512538882caea1

- KUKA: https://github.com/ros-industrial/kuka_experimental, Apache License 2.0 (LICENSE-KUKA-Apache-2.0.txt)
- ABB: https://github.com/ros-industrial/abb, Apache License 2.0 (LICENSE-ABB-Apache-2.0.txt)
- FANUC: https://github.com/ros-industrial/fanuc, BSD 3-Clause (LICENSE-FANUC-BSD-3-Clause.txt)

The meshes were changed (simplified, scaled to mm, moved into each link's frame, recoloured to the
makers' usual colours; ABB's arms got a plain red plate where the maker puts its label - no logo is
drawn). The models are the
ROS-Industrial project's, not the makers': check them against the maker's data sheet before relying
on them. KUKA, ABB and FANUC are trademarks of their owners.
