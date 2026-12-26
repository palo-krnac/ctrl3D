# Weldments and steel structures

Everything here is on the **Weldments** tab.

> The checks follow the Eurocodes and show the formulas and clauses they use, but they are an aid. A structure has to be verified by a qualified structural engineer, with the national annexes that apply.

## Weldments

The **Weldments** tab makes welded frames out of bar stock.

1. Draw a sketch with the axes of the frame: every line is one bar. Construction lines are left out.
2. Click **Structural Member** and pick the profile: rectangular or round tube, angle, flat or round bar, I beam (IPE, HEA, HEB, HEM) or channel (UPE), in a standard size or your own. The section stands centred on the line, its width in the sketch plane, and can be turned about the bar.
3. Corners are mitred, or one of the two bars runs through and the other stops at its side. With **Fit the ends to the bars they run into** every end is sawn along the face it meets or shaped to a round tube or a corner of several bars, also those of earlier frames of the part: a frame in space is several sketches, each with its member.
4. **End Cap** closes the selected ends: on the end, flush (the bar is cut shorter) or inside the tube. **Gusset** puts a stiffening plate into the corner of two selected flat faces, with the height of its ends, a notch for the weld, and several side by side.
5. **Cut List** shows what the frame is made of. *Bill*: equal pieces together with length, end cuts, count and mass; a hole drilled into one of them makes it a piece of its own. *Cutting plan*: the bars cut out of the lengths they are sold in, with the saw cut. *Welds*: where the pieces are welded, fillet or butt, the throat, the length and the weld metal. All of it saves as a workbook, and **Make an Assembly** turns the frame into an assembly where every bar, cap and gusset is a part of its own, with the fillet welds as solids.

Over MCP: `structural_member`, `end_cap`, `gusset`, `cut_list`, `weldment_assembly`.

Limits: the welds are counted from where the pieces touch; preparation of the edges, weld symbols on the drawing and the strength of the welds are not derived from them (the Joint Check does the latter for one weld). The assembly is made from the frame as it is now and does not follow later changes of it. An angle or a channel is fitted along its outside box, not along its open side, except a bar that fits between the flanges.

## Sections

I and H beams (IPE 80 to 600, IPN 80 to 400, HEA and HEB 100 to 600, HEM 100 to 300), channels (UPE, UPN), square and rectangular tubes cold formed (EN 10219, 20×20 to 300×300, 30×20 to 300×200) and hot finished (EN 10210), round tubes, equal and unequal angles and flats (EN 10058), drawn with their rounded corners and roots.

Every section has its properties as in the steel tables: A, mass, painted area, Iy, Iz, Wel, Wpl, radii of gyration, It, Wt, Iw and Avz, worked out from the exact shape. Over MCP: `section_properties`.

**Check** next to a section (`steel_check`) verifies a member to EN 1993-1-1: steels S235 to S460, classes 1 to 4, buckling, lateral torsional buckling, shear, and compression with bending by Annex B.

## Steel halls

**Steel Structures** designs a whole hall from one set of inputs. **Find the Sizes** picks the lightest sections that pass.

- **Shapes:** duopitch or monopitch roof, several naves with inner columns and valley gutters, bays of different length, a lean-to or canopy along a wall, a mezzanine with stairs.
- **Loads to EN 1991:** snow, also drifted and slid from higher roofs, wind, imposed loads, cranes, temperature, vehicle impact, and earthquake to EN 1998-1 (class DCL). The program makes the combinations.
- **Frame:** second order analysis with initial imperfection, columns, rafters with haunches, fly braces, and the eaves, ridge and base joints. The force the bracing adds goes into columns, anchors and rafters.
- **Secondary steel:** purlins and rails, hot rolled or thin-walled Z and C (EN 1993-1-3), with sag rods, gable posts, bracing, and guard posts against vehicles.
- **Envelope:** trapezoidal sheets or sandwich panels, rooflights, gates, doors and windows with their frames and flashings, gutters and downpipes to EN 12056-3.
- **Ground:** pad footings (EN 1997-1, EN 1992-1-1, EN 1992-4) with their reinforcement, plinth beams, and a floor slab for fork lifts with joints and ties.
- **Fire:** R 15 to R 120 to EN 1993-1-2, with critical temperatures, section factors and the thickness of boards or spray.

The result is an assembly with all its joints; a drawing with details, foundations, reinforcement, parts list and shop sheets of every bar and plate; a structural report in PDF; and a **bill** with prices. The bill counts steel, bolts, sheets, concrete, reinforcement, paint, work, earthworks and transport, with a cutting plan of the bars. It saves as a workbook with formulas and your own unit prices.

There are also separate windows for a portal frame, purlin, wall rail, hall bracing, crane runway with fatigue (EN 1993-6), tube truss, tube joint (EN 1993-1-8 chapter 7), beam on a concrete wall, stairs (EN ISO 14122-3) and platform.

Over MCP: `steel_hall`, `portal_frame`, `purlin`, `wall_rail`, `hall_bracing`, `crane_runway`, `tube_truss`, `tube_joint`, `beam_on_wall`, `steel_stairs`, `steel_platform`; the bill comes from `steel_hall` with `bill` and `prices`.

## Joint Check

Joints to EN 1993-1-8, each with its check by failure mode, a report in PDF, a 3D model with bolts and welds, and a drawing with the loose plates.

| Joint | MCP |
| --- | --- |
| Bolts M12 to M36, classes 4.6 to 10.9; fillet welds | `bolt_check`, `weld_check` |
| End plate, eaves and ridge of a frame, also for uplift; component method, stiffness and classification | `end_plate_check` |
| Fin plate, web angles, header plate: on a column flange or web, or on a girder from one or both sides | `fin_plate_check`, `web_angle_check`, `header_plate_check` |
| Beam splice, column splice | `beam_splice_check`, `column_splice_check` |
| Column base with anchors in concrete (EN 1992-4), bending about both axes | `column_base_check` |
| Bracing of angles or tubes, single or crossed, with the buckling of the bar | `brace_check` |
| The column itself between its beams | `column_check` |

## NC files

**File > NC Files of Bars and Plates (DSTV)** writes a `.nc1` file for every bar and plate with its holes, cut-outs and slanted ends, and a list `pieces.csv`. The mass by the file is compared with the body and a difference is reported; what the files leave out is listed with the reason. Round tubes with shaped ends also get a 1:1 wrap-around template in DXF. Over MCP: `export_nc`.

## IFC

**File > Export IFC** writes a part or an assembly as an IFC4 building model (ISO 16739-1) for architects and structural engineers. Pieces of halls and other steel structures are what they are: columns, beams, purlins, braces, plates, bolts, anchors, footings, slabs, cladding, gates and windows. Bars carry their section with its sizes, steel, axis, length and mass. Other parts go as general elements with their shape. Over MCP: `export_ifc`.

Limits: shapes are triangle meshes, not exact solids; everything is on one storey; loads and releases are not carried over. Structures saved by an older version of the program lack the data that says what each piece is and have to be made again.
