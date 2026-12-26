# Motion

## Joints

A joint says how one component moves against another: a **Revolute Joint** turns it about an axis, a **Prismatic Joint** shifts it in a direction. Click the command, then a face of the component that stands (a cylinder gives its axis, a flat face the line through its middle), then the component that moves. Where they stand now is 0.

- Parameters has a slider, the exact value and limits. The component can also be dragged in the model.
- Joints go one after another, so links make an arm. Dragging an arm by its end moves all the joints above it (inverse kinematics); Ctrl moves only the link's own joint.
- One joint moves a component, and joints cannot form a loop. A component on a joint is placed by the joint, not by mates.

**Coupled joints.** **Driven by** ties a joint to another one with a **ratio**: gears (minus the teeth of the driving wheel over those of the driven one), a screw and nut (pitch / 360, mm per degree), or a rack and pinion (360 / pitch circumference). Every joint keeps its limits.

**Poses.** **Save Pose** remembers the joints. Poses in order make a motion, which **Play Motion** runs with smooth starts and stops. Names, times and order can be changed.

**Collisions.** While joints move, components that hit something turn red. **Stop at Collision** stops a joint moved by hand just before it touches. Pairs joined by a joint or a gear ratio do not count.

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

Over MCP: `add_joint`, `set_joints`, `remove_joint`, `reach`, `collisions`, `save_pose`, `go_to_pose`, `remove_pose`, `motion`, `motion_sizing`, `motion_schematic`, `motion_study`, `motion_video`, `sensors`, `sensor_axis`, `signal_bus`, `virtual_drive`, `commissioning`, `gcode`.

Limits: only revolute and prismatic joints; motion between poses has no timeline to edit; an arm can be sent to a point, not to a point with a given orientation (robots from the library can).
