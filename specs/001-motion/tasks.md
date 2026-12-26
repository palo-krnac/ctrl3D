# Tasks 001: Motion

`[ ]` waits, `[x]` is done. Each group is one PR with tests, translations and pictures.

## 1. Linear guides and screws (R1.1-R1.4)
- [x] Library parts: rail `linear_rail`, carriage `linear_carriage`, ball screw `ball_screw` (ends, nut), support unit
      `screw_support` (BK fixed, BF floating)
- [x] Catalogue tables of sizes and load ratings
- [x] Calculations: life of a guide (ISO 14728-1), static safety, sharing of the load between carriages; life of a
      screw (ISO 3408-5), critical speed, buckling, driving torque
- [x] Linear axis in one command (MCP `linear_axis`, window), tie for the simulation
- [x] Tests, translations, previews in the library, pictures

## 2. Motion elements, steady state, diagram (R2, R3, R4.1)
- [x] `Motion.h`: axis, element, connection; motor, coupling, gearboxes, screw, rack, belt, winder, load, brake
- [x] Steady state with branches
- [x] Motion diagram with ISO 3952-1 symbols and IEC 81346 designations, from the model kept in the assembly
- [x] Library parts for an IEC motor, servo motor, jaw coupling, planetary gearbox (with the Motion property)
- [x] Linear axis along Y and Z too
- [ ] A model made by itself from the geometry of the assembly (coaxial shafts) - with step 5

## 3. Sensors (R5)
- [x] Parts and detection zones, end stops and the reference point of an axis
- [x] Switching by the geometry of the assembly (a ray from the sensor's face, material of the target), PLC signals
- [x] States of the sensors during the animation

## 4. Sizing and simulation in time (R4.2-R4.4)
- [x] Motion profiles, J/i², peak and RMS torque, checks
- [x] Integrator, winder D(t), tension, taper
- [x] Graphs
- [ ] Elasticity and backlash in the simulation; graphs in step with the animation - with step 5

## 5. Animation and video (R7)
- [x] Timeline, ties of axes to components, collisions during motion
- [x] Export of MP4 / AVI / PNG
- [x] The growing roll of a winder and a running belt in the picture; states of sensors during motion
- [x] Editing of the timeline between poses; an arm led to a point with the direction of its tool

## 6. PLC (R6)
- [x] Signal bus, table, import and export
- [x] Virtual drive CiA 402 / PROFIdrive
- [x] Modbus TCP runtime: virtual commissioning with a real PLC (sensors from the geometry, virtual drives move the axes)
- [x] OPC UA runtime: a server with encryption (Basic256Sha256, Aes128/Aes256, Sign / SignAndEncrypt), certificates, login
- [x] ctrl32 runtime: a ctrl32 project as the PLC of the machine (Modbus TCP, a first CiA 402 program, a web screen),
      verified with the ctrl32 runtime for Linux
- [ ] PLCSIM Advanced

## 7. G-code (R8)
- [x] Interpreter (LinuxCNC/ISO, Fanuc, Marlin), planner (speed, acceleration, jerk, corners, look-ahead), toolpath,
      stepping by lines, overtravel, forces of the axes
- [ ] Removal of material

## 8. Robots (R9) - before the PLC
- [x] Library of robots from ROS-Industrial (KUKA, ABB, FANUC; kinematics, limits, speeds, meshes, passive joints)
- [x] Mesh components (STL with colours), simplification of meshes
- [x] Forward and inverse kinematics, jogging (axes, X Y Z A B C, tool), singularities
- [x] Robot program: points, PTP / LIN / CIRC, speed, blending, waits, outputs, gripping and releasing of a part
- [x] Working envelope
- [x] Export of KRL, RAPID, TP
- [x] Colours of the robots by their makers

### 8.1 What offline programming needs
Program instructions:
- [x] PTP, LIN, CIRC, speed, blending, wait, set output, attach and detach a part (GRIP, RELEASE)
- [x] Tools and frames in the program, several of them (each move its own)
- [x] Safe distance in planning a collision-free path
- [x] Message, pause, subprogram call, wait for input (the simulation unrolls calls; the export writes the programs called)
- [x] Events of the simulation: show and hide a part, wait for a part, conveyor
- [x] More events: absolute and relative place of a part (PLACE), robot home (HOME), copies of a part and a feeder
- [x] Arcs turned into straight moves, long programs split

Targets:
- [x] Joint targets
- [x] Targets on a surface (click a face: its normal, in a corner the bisector), approach and retract
- [x] Cartesian targets in a frame
- [x] Arm configuration (flip / up / top, KUKA S and T, ABB cf, FANUC config) chosen at the target

Production projects:
- [x] Following a curve: welding, deburring, gluing, with lead angle, work angle and distance
- [x] A curve from CSV and from a whole edge in one click
- [x] Following points (drilling, riveting)
- [x] Robot machining and 3D printing from G-code (no APT yet)
- [x] Welding with weaving, painting and spraying
- [x] Path optimisation: turning the tool about its axis to avoid singularities and limits
- [ ] ... and collisions

Simulation and checks:
- [x] Collisions during motion, singularities, limits and speeds of the axes
- [x] Planner of collision-free paths (RRT-Connect + shortening), with external axes
- [x] Collision map, report of the cycle time by steps
- [x] Conveyors (direction, speed, stop, a row of parts, started by an output, end sensor)
- [x] Simulated cameras (2D / 3D): picture, depth (16-bit PNG), point cloud (PLY), parts found and their place, camera on
      the flange, video through a camera
- [x] A part put on a conveyor goes on (also on one that starts empty)
- [x] Simple gravity (a released part falls on what is under it)
- [x] Video export
- [ ] 3D simulation in HTML for sharing

External axes and mechanisms:
- [x] Linear track (7th axis) and positioner in step with the robot (up to 6 more axes)
- [x] Mechanisms of your own (grippers with moving fingers, linear axes) as tools
- [x] Calibration of a tool (4 points) and a frame (3 points)
- [ ] Calibration of the robot
- [x] Work frame of the program (KUKA $BASE, ABB wobjdata)

Real robots and interfaces:
- [x] ROS (rosbridge): following and sending of a trajectory
- [x] Drivers for a direct connection (KUKA RSI, ABB EGM, FANUC Stream Motion, URScript; no EKI and RWS yet; tried
      against simulated controllers)
- [x] API for AI agents (MCP)
- [ ] Python API

Post-processors (besides KRL, RAPID, TP):
- [x] Universal Robots (URScript), Yaskawa (INFORM), Stäubli (VAL3), Kawasaki (AS)
- [x] Denso (PacScript), Epson (SPEL+), Comau (PDL2), Nachi (FD), Mitsubishi (MELFA BASIC), Doosan (DRL), G-code

More robots and exchange:
- [x] ROS: import of URDF/xacro, export of a ROS 2 package, live link over rosbridge
- [x] Universal Robots (9, under their terms for graphics), Yaskawa (12), Stäubli (12), Kawasaki (7, kinematics; shapes
      drawn by ctrl3CAD, because Kawasaki's CAD data must not be passed on)
- [x] Delta robots (ABB IRB 360, FANUC M-1iA / M-3iA, KUKA KR DELTA, Yaskawa MPP3): analytical kinematics, arms and rods
      drawn by the place of the platform, pick and place from a conveyor

## 9. Alongside
- [x] Gears (R10): spur, helical, internal, rack, planetary set; involute and root from the tool, profile shift,
      backlash; the pair and ISO 6336; DXF; ISO 1340 table
- [x] Gears (R10): bevel, worm and worm wheel; the gear table on a drawing in one command
- [ ] `.ctrl3dlib` and a web catalogue (R11)
- [ ] Round and roller guides, trapezoidal screws, rack (R1.5)
