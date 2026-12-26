# Plan 001: Motion

Follows from `spec.md` and the principles in `.specify/memory/constitution.md`.

## Architecture

| Layer | What is added |
|---|---|
| core | `Motion.h`: axes, elements, connections, calculations (steady state, sizing, simulation in time); library parts (guides, screws, motion elements, sensors, gears) in the `PipingKind` system as before; the motion diagram as a drawing (an Underlay like the P&ID); G-code (interpreter, planner) as a library `gcode`; robot kinematics `Robot.h` |
| geom | ties of axes to components (transformations in time), collisions during motion (the existing `findClashes`), detection zones of sensors |
| io | `.ctrl3dlib`, URDF, robot post-processors, signal tables (xlsx, PLCopen XML) |
| runtime | a new library `sim`: signal bus, virtual drives, adapters (internal ctrl32, OPC UA, Modbus TCP, PLCSIM Advanced); runs outside the main thread |
| mcp | tools for every function (`linear_axis`, `motion_*`, `simulate`, `gcode_*`, `robot_*`, `signals`, `video`) |
| app | library, windows, simulation panel (timeline, graphs, signals), motion diagram editor, video export |

## Data model
- The motion model is kept in the properties of the assembly (like routes and panels): `Motion <name>` = a text with
  the elements, their parameters, axes and ties to components. Elements in 3D are library components named
  `<name>: <designation> <part>`.
- An axis: id, kind (rotary, linear), the components it carries and their axis of motion in the assembly.
- Results of the simulation: time series for each axis (a file next to the assembly), not in the assembly.

## Calculations
- Steady state and sizing: a graph of elements, kinematics spread from the motor, forces and torques back.
- Time: fixed step (1 ms), inertias reduced to the axis; elastic connections as stiffness and damping.
- Standards and formulas are verified in tests against examples from literature and catalogues.

## Video
Rendered step by step by the existing renderer and encoded with FFmpeg (libav*, optional in the build; without it a
sequence of PNG files).

## Risks
- Makers' data: catalogue values are approximate and can be overwritten; makers' models by their licence.
- PLCSIM Advanced: Windows only, a Siemens licence; the adapter is optional.
- Large assemblies in a simulation: only what is tied to an axis is animated, the rest is static.

## Order (each item a PR of its own, with pictures)
1. Linear guides and screws in the library, their life, a linear axis (R1.1-R1.4).
2. Motion elements and axes, steady state, the motion diagram (R2, R3, R4.1).
3. Sensors in the library (R5).
4. Sizing and simulation in time, graphs, winder (R4.2-R4.4).
5. 3D animation, collisions during motion, video (R7).
6. Signal bus, virtual drives, ctrl32 runtime, adapters (R6).
7. G-code (R8).
8. Robots and post-processors (R9).
9. Gears (R10), makers' models (R11), round and roller guides (R1.5) alongside.
