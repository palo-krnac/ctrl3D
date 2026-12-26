# Specification 001: Motion - drives, simulation, control

**State:** mostly done, see `tasks.md` · **Principles:** `.specify/memory/constitution.md`

## Goal
ctrl3CAD can design, calculate and simulate the whole motion of a machine or a line: from the motor through
couplings, gears and guides to the working axis, with all quantities (speeds, torques, forces, tensions, powers,
life), with motion in 3D, video, sensors, PLC logic, G-code and robots. The drive is drawn as a single-line
kinematic diagram with symbols.

## Users and scenarios
1. **Winder:** a designer puts together a motor, coupling, planetary gearbox and winder and gives the web speed
   and tension. The program works out speed, torque and power on every axis in time, from an empty core to a full
   roll, and says whether motor and gearbox are enough.
2. **Gantry run by G-code:** a user builds a gantry from the library's linear guides and ball screws, assigns the
   axes X, Y, Z, loads G-code and starts the simulation: the gantry moves, the tool draws its path, the axes show
   forces and torques, and the result is a video.
3. **Virtual commissioning:** a line with sensors and drives is connected to a PLC program (the ctrl32 runtime,
   CODESYS, SIMATIC PLCSIM Advanced, a real PLC). The program drives the simulation, the sensors answer it.
4. **Robot cell:** a KUKA, ABB or FANUC robot takes a part off a conveyor and puts it into a machine. The path is
   taught in 3D, checked for reach, singularities, collisions and cycle time, and exported in the robot's language.

## Requirements

### R1 Library: linear guides and screws
- R1.1 Profile rails with ball carriages, sizes 15, 20, 25, 30, 35, 45; flanged or narrow, standard or long; the
  rail cut to length with its hole pitch and end distance.
- R1.2 Ball screws 12 to 40 mm with 4 to 20 mm lead, machined ends and a flanged nut (DIN 69051); fixed (BK) and
  floating (BF) support units.
- R1.3 Life of a guide to ISO 14728-1 (L = (C/P)³ · 50 km for balls), static safety, sharing of the load between
  carriages; of a screw to ISO 3408-5 (L = (Ca/Fm)³ · 10⁶ revolutions), critical speed, buckling, driving torque.
- R1.4 A linear axis in one command: two rails, carriages, screw with nut, support units, table; with the
  calculation and the connections for the simulation.
- R1.5 Round guides, roller guides (V-slot), trapezoidal screws, rack and pinion.

### R2 Motion elements and axes
- R2.1 A rotary axis (n, φ, ω, α, M, P, J) and a linear axis (s, v, a, F, P, m). An element has one axis or more.
- R2.2 Elements: motor (asynchronous, servo, stepper, DC; characteristic M(n)), couplings (rigid, elastic, gear,
  disc, slip), gearboxes (spur, planetary, worm, bevel, belt, chain), conversion of motion (ball screw, rack and
  pinion, linear belt, cam), load, brake, winder and unwinder, rollers (guide, pull), robot joints.
- R2.3 Every element has catalogue parameters (a planetary gearbox: i, η, T2N, T2B, T2NOT, n1N, n1max, J1,
  stiffness, backlash, F2R, F2A) and calculated values on every axis.

### R3 Motion diagram
- R3.1 A single-line kinematic diagram with symbols to ISO 3952-1: the shaft a thick line, the motor a circle with
  M, couplings, bearings, gears, screw, winder, brake, joints. Under a symbol its designation (IEC 81346: -M, -G,
  -C, -W) and main value; at shafts speed and torque.
- R3.2 The diagram is generated from the assembly and can be drawn by hand; an element is tied to a component in 3D.

### R4 Calculations
- R4.1 Steady state: speeds forward from the motor, loads back to it, losses.
- R4.2 Sizing: motion profile (trapezoid, S-curve), inertia at the motor (J/i²), peak and RMS torque, check of
  motor and gearbox, ratio of inertias.
- R4.3 Simulation in time (fixed step, optionally with elasticity and backlash); a winder with D(t), tension, taper.
- R4.4 Graphs at the axes, in step with the animation.

### R5 Sensors
- R5.1 Limit, inductive, capacitive, optical and magnetic cylinder sensors, encoders, diameter and tension sensors
  in the library, with a detection zone, switching distance, hysteresis and delay.
- R5.2 They switch by the geometry in the simulation; end stops, reference point, software limits of an axis.

### R6 PLC and signals
- R6.1 Signal bus: a table (name, type, direction, addresses for each target) generated from the model; import and
  export (TIA Portal table, PLCopen XML, ctrl32 project, plan32).
- R6.2 A virtual drive for every axis (control and status word, setpoint and actual position and speed to CiA 402 /
  PROFIdrive).
- R6.3 The ctrl32 runtime (IEC 61131-3, PLCopen MC_ blocks), with synchronised time.
- R6.4 Adapters: OPC UA, Modbus TCP, CODESYS, SIMATIC PLCSIM Advanced (synchronised), a real S7 and ctrl32 hardware.
- R6.5 A table of states, signals over time, forcing, simulation of faults.

### R7 3D animation and video
- R7.1 Everything tied to an axis moves: shafts, gears in mesh, planets, carriages; the roll grows, the web runs.
- R7.2 Timeline, stepping, speeding up; collisions during motion with place and time.
- R7.3 MP4 video (resolution, fps, a fixed camera or one on a path, values in the picture).

### R8 G-code
- R8.1 An ISO 6983 / RS-274 interpreter (G0-G3, G17-G19, G20/G21, G90/G91, G54-G59, F, S, M3/M5, T, G4), dialects
  LinuxCNC/Fanuc and Marlin; a library of its own.
- R8.2 A trajectory planner with limits of speed, acceleration and jerk for each axis and look-ahead.
- R8.3 The toolpath in 3D, stepping by lines, collisions, overtravel, forces and torques on the axes; removal of
  material later.

### R9 Robots
- R9.1 Robots in the library (DH parameters, import of URDF and STEP links), joint limits, masses.
- R9.2 Forward and inverse kinematics (6-axis, SCARA, delta, Cartesian), configurations, singularities, reach.
- R9.3 Jogging by joints and in the coordinates of the world, tool and workpiece; TCP, user frames.
- R9.4 Targets, paths on edges and faces, MoveJ, MoveL, MoveC with blending; cycle time, collisions, joint torques,
  gripper through signals.
- R9.5 Post-processors: KUKA KRL (.src/.dat), ABB RAPID (.mod), FANUC TP (.ls). Reference robots KUKA KR 6 R900,
  ABB IRB 1200, FANUC LR Mate 200iD.

### R10 Gears
- R10.1 Spur, helical, internal, rack, bevel, worm and worm wheel, planetary set.
- R10.2 Exact involute (ISO 53, ISO 21771), profile shift, backlash; STEP and DXF for production.
- R10.3 Calculation of the pair (centre distance, contact ratio, undercut, ISO 6336 bending and contact, ISO 1328),
  assembly condition of a planetary set; a drawing with the gear table (ISO 1340).

### R11 Makers' models in the library
- R11.1 A `.ctrl3dlib` package (zip): the model in full resolution (XBF with colours and names), a JSON that ties it
  to the generated part (type, size, ports, properties), a preview, optionally the original STEP.
- R11.2 The installer has the generated parts and the most used models; others come from a web catalogue when
  inserted, into a cache, with a version; without a network the generated part. Models whose licence does not allow
  passing on are only linked.

## Out of scope (for now)
Finite element analysis of whole structures, hydraulic dynamics in time, safety PLC.

## Acceptance
- The winder example gives values equal to a hand calculation (test).
- A gantry from the library runs G-code; the result is a video and a report on the loads of the axes.
- A PLC program in the ctrl32 runtime homes an axis on a limit switch in the simulation.
- KUKA, ABB and FANUC robots run the same path; the programs written are syntactically valid.
- Every step has tests in both builds, complete translations and pictures in its PR.
