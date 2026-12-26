# Changelog

Versions are numbered MAJOR.MINOR.PATCH. Before 1.0, MINOR means new functions and PATCH fixes, and the file format can change between MINOR versions. The manual in `docs/` describes the functions in full.

## Unreleased

### Name and licence
- The program is now called ctrl3CAD, before it was ctrl3D. Files (`.ctrl3d`, `.ctrl3dasm`, `.ctrl3ddrw`), settings, the library and the name of the executable stay as they were. OPC UA nodes are called `ctrl3CAD.<name>`.
- The program is under the GNU LGPL 2.1 or later.

### Parts and the window
- Colours of single faces: saved, written to STEP, and kept on their face when a later change renumbers the faces.
- Opacity of parts, 5 to 100 %. Glass and clear plastics among the materials.
- Properties of parts and assemblies (File > Properties): part number, description, finish, supplier and your own.
- Features can be dragged to another place in the tree, but not before what they depend on.
- Several faces can be selected with Shift or Ctrl. Linear patterns can follow the directions of the sketch.
- View cube, with its corner and the place of the view bar chosen in the settings.
- The toolbar is split into Assembly, Piping, HVAC, Electrical, Hydraulics and Motion tabs, so nothing is hidden. A checked icon is orange.
- Open takes STEP files; files on the command line or double-clicked are opened.
- Patterns of many holes and forms are many times faster.

### Assemblies
- A STEP assembly can be taken apart into parts and sub-assemblies with their names and colours (MCP `import_step_assembly`).
- Mates to straight and round edges and to corners, in any pair with faces. A component is first only shifted to its place and turned only when it has to be.
- STEP export of assemblies with names, colours and sub-assemblies, every part once: the file of a hall is almost ten times smaller.
- Interference lists all components that run into each other; parts that only touch are no longer reported. Clashes checks routes, ducts, trays, platforms and equipment with their clearance.

### Sheet metal
- Edge flanges on every kind of edge: walls on walls, tabs in windows, round edges, collars on holes, rolled parts and sheets drawn from their edge; with gaps, mitres, reliefs, return lips, gussets and corner closing.
- Hems: open, teardrop and rolled, also on round edges, on each other and all the way round.
- Sketched bends, jogs, a box in one step, and forms: round, louver, slot, bridge or an outline of your own.
- Patterns and mirrors of walls, bends and forms.
- Any plate, several features or a STEP import, can be turned into sheet. Imported bent, rolled and conical parts unfold.
- Cuts drawn on the flat pattern stay when the part is bent, across bends and on round edges too.
- Bend data for the press brake, K-factor from the bend deduction, messages about walls that run into the sheet.
- Nesting of flat patterns for laser, plasma and water jet, with DXF and PDF for every sheet.

### Weldments and steel
- Welded frames as separate bars: ends fitted to the bars they run into, corners where one bar runs through, I beams and channels, end caps and gussets, a bill with cutting plan and weld list, and an assembly with the welds as solids.
- Sections with all their properties as in the steel tables: IPE, IPN, HEA, HEB, HEM, UPE, UPN, square, rectangular and round tubes, angles and flats, with their rounded corners.
- Members checked to EN 1993-1-1, classes 1 to 4, with buckling, lateral torsional buckling and bending with compression.
- Joint Check to EN 1993-1-8: bolts, welds, end plates, fin plates, web angles, header plates, beam and column splices, column bases with anchors to EN 1992-4, bracing, and the eaves and ridge of a frame. Each with a report in PDF, a 3D model and a drawing.
- Steel Structures: a whole hall from one set of inputs. Loads to EN 1991 with earthquake and impact, second order analysis, sizes found by themselves, all joints, secondary steel, cladding, gates and windows, gutters, foundations with reinforcement, floor slab and fire resistance.
- Monopitch and duopitch roofs, several naves, bays of different length, lean-tos, and mezzanines with stairs.
- A bill with your own prices, saved as a workbook with formulas.
- Crane runways with fatigue, tube trusses and joints, beams on concrete walls, stairs and platforms on their own.
- NC files (DSTV) of bars and plates, and wrap-around templates for round tubes.
- IFC4 export for architects and structural engineers.

### Drawings
- Drawings as documents (`*.ctrl3ddrw`) with sheets by ISO, ASME, DIN, STN and JIS; output to PDF, DXF, DWG, SVG and paper.
- Projected, section, offset, aligned, half, broken-out, removed, revolved, detail, auxiliary, broken, cropped and exploded views, flat patterns, and alternate positions of assemblies.
- Smart, automatic, model, baseline, chain, ordinate and chamfer dimensions, hole callouts and tables, tolerances and fits to ISO 286.
- Geometric tolerances, datums, surface finish, welding symbols, weld beads, threads to ISO 6410, centre lines, hatching by material.
- Parts lists of your own shape with sub-assemblies, balloons by themselves, tables, revision tables.
- Title Block Editor, templates, layers, drawing by hand, and DXF and DWG files laid on a sheet.
- Dimensions that lost their edge after a change of the model are found and put back.
- Drawings of large assemblies: projections side by side and kept on the disk, a sheet that zooms at once.
- Greek letters are written properly in PDF; texts on the screen keep their width as in the PDF.

### Piping and plant
- Pipes, fittings, flanges, gaskets, bolts, valves, supports and equipment to EN and ASME, with a flange generator.
- Pipe routes through points, picked and dragged in the model or found by the program, several lines at once. Butt-welded steel, PE, PVC, threaded steel and copper; bent pipe, weldolets, insulation, supports, springs, slope, vents and drains, instruments.
- Pipe racks, with supports of the routes on their beams.
- Checks of collisions, wall thickness, expansion, supports, stresses, nozzle loads and pressure test, and a finite element analysis with friction and wind.
- Isometrics, spools, weld logs, material lists, line lists, PCF, and an editable P&ID of the plant.
- Flow and pressure loss, and the operating point of a pump with its NPSH.
- HVAC ducts, cable trays with cable lengths, hydraulics with power units and ISO 1219 diagrams, electrical panels with wiring and an export for plan32.
- Platforms, stairs and ladders to EN ISO 14122, and layout drawings of the plant.

### Motion
- Timeline of the motion through the poses: poses dragged in time, values of joints changed by the mouse, standing in a pose, running through without a stop, even speed, and times fitted to the speeds of the joints.
- Move Tool: the end of an arm brought to a place and a direction, typed, in steps or square onto a clicked face, also in a straight line. Arms dragged by the mouse can keep their direction.
- Revolute and prismatic joints, coupled by ratios; arms dragged by their end; poses and motion between them; collisions while moving, with a stop.
- Drives from motor to load: steady state, sizing in time, winders, diagrams with ISO 3952-1 symbols.
- Motion studies with video, growing rolls, running belts and states of sensors.
- Rails, carriages, ball screws and whole linear axes with their life; motors, servo motors and planetary gearboxes in the library.
- Gears: spur, helical, internal, bevel, worm, racks and planetary sets with an exact involute and strength to ISO 6336.
- Sensors that switch by the geometry, a signal bus with exchange for TIA Portal, PLCopen XML, ctrl32 and plan32.
- Virtual drives (CiA 402, PROFIdrive) and virtual commissioning over Modbus TCP and OPC UA, encrypted too; the ctrl32 project of the machine's PLC.
- G-code (LinuxCNC / ISO, Fanuc, Marlin) on the machine in the assembly.

### Robots
- 79 robots of KUKA, ABB, FANUC, Universal Robots, Yaskawa, Stäubli and Kawasaki, six of them delta robots, in their makers' colours.
- Robot programs taught on the model, with grippers, tools, frames, external axes, conveyors, cameras, calibration, and paths planned around collisions.
- Welding with weaving, painting, drilling, machining and 3D printing from G-code.
- Export for KUKA, ABB, FANUC, Universal Robots, Yaskawa, Stäubli, Kawasaki, Denso, Epson, Comau, Nachi, Mitsubishi and Doosan, and as G-code.
- Live links to KUKA RSI, ABB EGM, FANUC Stream Motion and Universal Robots, tried against simulated controllers.
- ROS: import of URDF and xacro, export of a ROS 2 package, a live link over rosbridge.

### Library and render
- My parts: parts and bodies of your own in the library, in categories.
- Render with a choice of lights and backgrounds, a transparent one too, glass, and a better smoothing of the grain.

### Fixes
- Suppressing the only wall a mirror or pattern repeated no longer crashes the program.
- The server's answers are no longer broken by a note of the geometry kernel at STEP export.
- Long notes in the Parameters panel are no longer cut off, and the panel does not push the model aside.
- Fields that are switched off are grey.

## 0.2.0

### Parts
- Smart Dimension: the straight distance of two points, a point and a line or two parallel lines, the angle of two lines, and dimensions between two things made by clicking the second.
- Dimensions from straight edges of the model in a sketch. A slanted line can be dimensioned horizontally or vertically; dimension texts can be dragged.
- Driven dimensions, and colours that show what the sketch still leaves free.
- The first dimension of a new part scales the sketch to the typed size (can be switched off).
- A sketch on a face follows the face, and dimensions from the model follow the model.
- Faint guide lines while drawing.
- Measuring of parts and assemblies with Smart Dimension outside a sketch.
- Ribs, threads with a real helix, tapped holes.
- Sheet metal: base flange, flat pattern and DXF. Weldments: structural members with mitred corners and a cut list.
- STL export for 3D printing. Duplicating of sketches, planes and features.
- After a change a part is rebuilt only from the changed feature on.

### Assemblies
- Tangent mate, also from inside.
- A click always picks the component under the cursor. Dragging shows a live preview in very large assemblies.
- Hiding, showing and moving components of large assemblies is several times faster. Meshes are kept on the disk, so a large assembly opens again quickly, and a click on a model with millions of triangles no longer freezes.
- FreeCAD import of bodies with a long history is many times faster (80 features: 51 s to 4.7 s).
- Library of standard parts: screws, nuts, washers, pins, keys, retaining rings, bearings, bearing units and steel sections, ISO or DIN, with pictures.

### Program
- Installer for Windows, also without administrator rights.
- Photorealistic render with studio light, soft shadows, reflections and smoothing of the grain; it runs in the background.
- On laptops with two graphics cards the faster one is asked for.
- Green tick to confirm the work in hand, a menu on the right button in the tree, panning with the right button.
- Base planes hide after the first sketch. Zoom to fit centres the model.

## 0.1.0

The first numbered release. A test build for Windows; Linux and macOS were built in CI only.

### Parts
- Sketches with lines, rectangles, circles, arcs, slots, trimming, corner fillets, offsets, mirroring and construction lines, dimensions and relations, on any flat face or reference plane.
- Extrude, cut, revolve, sweep, loft, holes, fillet, chamfer, shell, draft, patterns, mirror, reference planes.
- Material, colour, volume, mass, measuring.

### Assemblies
- Components from parts, assemblies and STEP files; coincident, distance, concentric, parallel, perpendicular and angle mates; dragging.
- STEP import, and export of parts and assemblies.
- FreeCAD import with the feature history where it can be converted.

### Program
- Display by the graphics card, several open documents, a settings window, a small toolbar at the cursor.
- English, Slovak, Czech, German, Polish, Hungarian, French, Spanish and Italian.
- MCP server for AI agents.

### Known limits
- No ribs, tangent mates, sheet metal, weldments or final render.
- A sketch does not follow the face it was drawn on.
- Translations other than Slovak and English were not checked by native speakers.
