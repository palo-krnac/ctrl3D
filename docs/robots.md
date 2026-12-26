# Robots

> Check every exported program in the robot's manual mode at reduced speed first. The simulation is not a safety function.

## The library

79 robots: KUKA, ABB, FANUC, Universal Robots, Yaskawa, Stäubli and Kawasaki, among them six delta robots. A double click puts one into the assembly. Kinematics and most shapes come from the makers' ROS packages; Kawasaki and the delta robots are drawn from published sizes. Sources and licences are in `app/resources/robots/README.md`.

A robot can be jogged by its axes or in X, Y, Z, A, B, C, with the arm configuration you choose.

## Programs

**Robot Program** teaches points where the robot stands, on a face, along an edge or from a CSV file.

- **Moves:** PTP, LIN and CIRC with blending; HOME. The tool stands square to the surface, in a corner along its bisector, with its lead and work angle; its turn is chosen to stay clear of singularities.
- **Steps:** grip and release a part, place, show and hide, outputs, wait for an input, message, pause, wait, call another program. A dropped part falls on what is under it.
- **Tools and frames:** several in one program, calibrated from four and three points. Targets in a frame move with it.
- **External axes:** a track under the robot, or a positioner, in step with it.
- **Collision-free path:** planned around everything in the cell with a safe distance. A collision map says which pairs not to check.
- **Conveyors** with feeders, end sensors and removal; **cameras** that give pictures, depth, point clouds and the parts they see.
- **Processes:** drilling and riveting in the holes of the model, weaving for welds, painting with the thickness of the coat, machining and 3D printing from G-code, grippers with moving fingers.

The simulation shows what does not work: a point out of reach, an axis beyond its limit or speed, a singularity, a collision. A report gives the cycle time by steps.

## Export

KUKA KRL, ABB RAPID, FANUC TP, Universal Robots URScript, Yaskawa INFORM, Stäubli VAL3, Kawasaki AS, Denso PacScript, Epson SPEL+, Comau PDL2, Nachi, Mitsubishi MELFA BASIC, Doosan DRL and G-code. Arcs can be written as straight pieces and long programs split.

**Controller link** connects live: KUKA RSI, ABB EGM, FANUC Stream Motion and Universal Robots. The assembly follows the robot, or the program runs on it at reduced speed. It has been tried against simulated controllers only.

## ROS

- **Import** of URDF and xacro with STL and COLLADA meshes.
- **Export** of an assembly as a ROS 2 package with URDF, meshes and launch files for RViz.
- **Live link** over rosbridge: `/joint_states` both ways, trajectories to a controller.

Over MCP: `robot_program`, `robot_program_export`, `robot_reach`, `robot_target`, `robot_curve`, `robot_plan`, `robot_calibrate`, `conveyor`, `camera`, `camera_image`, `import_urdf`, `export_ros`.
