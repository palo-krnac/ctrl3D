# Assemblies

**File > New Assembly** opens an assembly (`.ctrl3dasm`).

- **Insert Component** adds a part (`.ctrl3d`), another assembly (`.ctrl3dasm`) or finished geometry (`.step`, `.stp`, `.brep`). The same file can be inserted many times. The first component is fixed.
- The place of a component is set in Parameters (X, Y, Z) or with **Move** and **Rotate**.
- **Hide / Show**, **Fixed / Free** and **Open Component** (in a new tab; the assembly redraws when you come back).
- A click on the model picks the component the face belongs to.

Paths to components are kept relative to the assembly, so the folder can be moved.

## Mates

Click a mate on the **Assembly** tab, then a place on one component and on the other; the second comes to the first.

| Mate | What it does |
| --- | --- |
| **Coincident**, **Distance** | Two places together, or parallel at a distance: faces, straight or round edges and corners in any pair. A round edge stands for its centre. |
| **Concentric** | Cylindrical faces, round edges or a corner on one axis |
| **Tangent** | A round face on a flat one or on another round one, inside too |
| **Parallel**, **Perpendicular**, **Angle** | Turn only, between flat faces, cylinder axes and straight edges |

A click near the end of an edge means its corner, marked with a dot. An edge against a face is measured the way it looks: a parallel edge lies along the face. A component is first only shifted to its place; it turns only when the mates cannot be met otherwise.

Mates are listed in the tree under **Mates**, where a distance can be changed, the faces flipped and a mate suppressed or deleted. Mates that contradict each other are refused.

A free component can be dragged by the mouse; it keeps its mates and takes along what is tied to it. Joints, which make an assembly move, are described in [Motion](motion.md).

## Interference

**Evaluate > Interference** lists every pair of components that run into each other and shows them in red. It works on the triangles the assembly is shown with; faces that only touch and cylinders that fit into each other do not count, so a very shallow overlap (about 0.15 % of the size of the parts) does not either. **Clashes** checks a plant: routes, ducts, trays, platforms and equipment that overlap or lack their clearance, measured between surfaces.

## STEP

**Import.** A STEP file with several parts can be **taken apart**: every different part becomes a `.ctrl3d` file with its name and colour, sub-assemblies become `.ctrl3dasm`, and everything stands in its place, fixed for now. The parts lie in `<name>.parts` next to the assembly, each once. A part from STEP has no feature history: it can be added to, drilled and cut, but its original sizes cannot be changed. Otherwise the file comes in as one body.

**Export** (File > Export STEP) writes all visible components in their places with names, colours and sub-assemblies, each part once. Components from STL files are not bodies and are left out, with a message.

## FreeCAD

**File > Import FreeCAD (.FCStd)** turns a FreeCAD document into an assembly. Every visible body becomes a component in its place. `App::Part`, the built-in Assembly workbench (from 1.0), Assembly3, Assembly4 and A2plus are supported, and `App::Link` including links to other files.

**Feature history.** PartDesign bodies are turned into parts with a feature tree of their own where possible: sketches (lines, circles, arcs, with the dimensions and relations that exist here), Pad, Pocket, Revolution, Groove, LinearPattern, PolarPattern, Mirrored, Fillet and Chamfer. After every feature the part is compared with the body FreeCAD stored for it (volume, surface, centre of gravity) and the feature is kept only when it agrees. One that cannot be converted (MultiTransform, a pattern along an edge, an ellipse or spline) goes in as a finished body and the conversion continues after it. The part is therefore always exact, and editable from its last inconvertible feature on.

Assembly joints are not imported; components stay where they were and are fixed. Arrays of links come in as one instance. Colours come over for whole objects, not for single faces.
