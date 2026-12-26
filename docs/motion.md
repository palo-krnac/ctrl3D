# Motion

## Joints

A joint says how one component moves against another: a **Revolute Joint** turns it about an axis, a **Prismatic Joint** shifts it in a direction. Click the command, then a face of the component that stands (a cylinder gives its axis, a flat face the line through its middle), then the component that moves. Where they stand now is 0.

- Parameters has a slider, the exact value and limits. The component can also be dragged in the model.
- Joints go one after another, so links make an arm. Dragging an arm by its end moves all the joints above it (inverse kinematics); Ctrl moves only the link's own joint.
- One joint moves a component, and joints cannot form a loop. A component on a joint is placed by the joint, not by mates.

**Coupled joints.** **Driven by** ties a joint to another one with a **ratio**: gears (minus the teeth of the driving wheel over those of the driven one), a screw and nut (pitch / 360, mm per degree), or a rack and pinion (360 / pitch circumference). Every joint keeps its limits.

**Poses.** **Save Pose** remembers the joints. Poses in order make a motion, which **Play Motion** runs. In Parameters each pose has its name, the time to reach it, how long the assembly stands in it, and how it arrives:

- **stops gently**, the usual way;
- **runs through** without stopping, and without overshooting any value;
- at an **even speed** all the way from the pose before.

With **Tool in a straight line** the tool goes to the pose in a line, turning evenly, instead of each joint going by itself.

**Collisions.** While joints move, components that hit something turn red. **Stop at Collision** stops a joint moved by hand just before it touches. Pairs joined by a joint or a gear ratio do not count.

## Timeline

**Timeline** opens the motion under the view: a row with the poses, and a row for every free joint with its value over time.

| To | Do |
| --- | --- |
| See a moment | drag the marker on the ruler; the arm stays where you leave it |
| Move a pose in time | drag it; the next one stays in time. With Shift all that follows goes along |
| Stand longer in a pose | drag the end of its bar, or **Stand Here for...** in its menu |
| Change a joint's value | drag its key up or down (Ctrl for fine steps), or double-click and type it |
| Add a pose | move the joints and press **Add Pose**, or double-click in the timeline |
| Leave a joint out of a pose | **Take ... out of This Pose** in the menu of its key: the joint runs on between the poses that have it |
| Zoom, shift | wheel, middle button |

A joint can have a speed it may not exceed (**Fastest** in its parameters; robots from the library bring theirs). Where the motion goes faster, its curve is red. **Fit Times to Speeds** gives every way the shortest time the speeds allow. A straight way the arm cannot follow is red, and its tooltip says how far off it gets. **Check Collisions** marks the moments something is hit.

## Move Tool

**Move Tool** brings the end of an arm to a place and a direction; the program finds the joints.

1. Choose the moved part and pick the tool point on it: a face (the tool points out of it), a round edge or a corner. It is kept with the assembly.
2. Type where it is to go, use − and + in steps along the axes of the assembly or of the tool, or press **Onto a Clicked Face** and click: the tool comes square to the face at the distance given.
3. **Save Pose** adds the pose to the motion, with **In a straight line** reached in a line.

Angles are A about Z, B about Y and C about X. The direction can be held whole, only along the tool's axis (a drill, a torch), or left free. When the arm does not get there, the window says how much is missing and which joints are at their end. Going in a straight line the arm keeps its stand, so it does not turn its wrist over on the way.

**Keep Direction** makes an arm dragged by the mouse keep the direction of the part you drag.

## Drives

A drive is a chain of elements: motor, couplings, gearboxes, screw, rack, belt, winder, cylinder, loads, brake. The program works out speeds, torques, forces, powers and losses on every shaft, checks the motor and gearbox, and draws a kinematic diagram with ISO 3952-1 symbols.

- **Drive Sizing** starts from the load.
- **Motion Profile** sizes a drive in time: trapezoid or S-curve, inertia at the motor, peak and RMS torque, braking energy, and winders with growing diameter and tension taper, with graphs.

## Motion study and video

The assembly moves in time, by drives, poses or a robot program: rolls grow, belts run, sensors switch. It shows collisions on the way and saves MP4, AVI or PNG with values in the picture.

## Sensors and signals

**Sensors** from the library switch by the geometry of the assembly and the material of their target. The program checks limit switches and the reference switch of an axis, with braking distance and what is left to the end stop.

The **Signal Bus** lists all signals between machine and PLC, with addresses for SIMATIC, CODESYS, Modbus TCP, OPC UA and ctrl32. It exchanges them with TIA Portal, PLCopen XML, ctrl32 and plan32.

## Virtual commissioning

The machine becomes a server for a real PLC: the PLC reads sensors and drives, writes control words and setpoints, and the axes in the assembly move in real time.

- **Modbus TCP**, or **OPC UA** at `opc.tcp://…:4840` with nodes `ns=2;s=ctrl3CAD.<name>`: open or encrypted (Basic256Sha256, Aes128_Sha256_RsaOaep, Aes256_Sha256_RsaPss), with certificates, anonymous or with a user name.
- **Virtual Drive** behaves as a servo drive seen from the PLC: CiA 402 (CANopen, EtherCAT) or PROFIdrive, with state machine, modes and faults.
- **ctrl32 PLC Project** makes a ctrl32 project that is the PLC of this machine, with every signal, a first program and a web screen.

## G-code

**G-code** runs a CNC program on the machine in the assembly: LinuxCNC / ISO 6983, Fanuc or Marlin, planned with the speed, acceleration and jerk of the axes, played or stepped line by line with its toolpath. It reports overtravel, axis forces and collisions.

Over MCP: `add_joint`, `set_joints`, `remove_joint`, `reach`, `collisions`, `save_pose`, `go_to_pose`, `set_pose`, `remove_pose`, `check_motion`, `motion`, `motion_sizing`, `motion_schematic`, `motion_study`, `motion_video`, `sensors`, `sensor_axis`, `signal_bus`, `virtual_drive`, `commissioning`, `gcode`.

Limits: only revolute and prismatic joints. Move Tool finds joint values, it does not plan a way around obstacles; for robots from the library the [robot program](robots.md) does.
