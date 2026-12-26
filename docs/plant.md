# Plant: piping, ducts, trays, hydraulics, panels

> Sizes of plastic, threaded and pressed fittings are typical of makers' catalogues. The strength checks are an aid and do not replace a stress analysis by a qualified engineer.

## Piping parts

**Library > Piping** asks field by field: standard, type, pressure, size, wall, ends, length. Each part has its material and properties for the parts list and knows where it connects.

**Pipes**

| Standard | Sizes | Walls |
| --- | --- | --- |
| EN 10220 / ISO 4200, steel | DN 6 to 1200 | the series of EN 10220 |
| ASME B36.10M, steel | NPS 1/8 to 48 | schedule 10 to 160, STD, XS, XXS |
| ASME B36.19M, stainless | NPS 1/8 to 30 | 5S, 10S, 40S, 80S |
| EN ISO 1127, stainless | DN 6 to 600 | 1.0 to 12.5 mm |
| DIN 11850 series 2, food | DN 10 to 150 | 1.5 / 2.0 mm |
| EN 10255, threaded | DN 6 to 150 | L, M, H |
| EN 1057, copper | 6 to 267 mm | by diameter |
| EN 12201 / ISO 4427, PE 100 | 16 to 630 mm | SDR 7.4 to 33 |
| EN ISO 1452, PVC-U | 12 to 630 mm | SDR 11 to 41 |

**Butt-weld fittings** (ASME B16.9, MSS SP-43, EN 10253): elbows 15° to 180°, tees, reducers, caps, stub ends. **Branch outlets** to MSS SP-97. **Bent pipe** through points.

**Flanges:** EN 1092-1 types 11, 01, 02, 05, 12 and 13, PN 2.5 to 400, with facings A to H; ASME B16.5 WN, SO, SW, THD, LJ and BL, Class 150 to 2500, RF, FF and RTJ. **Own sizes** makes any other and refuses one that cannot be made. Gaskets to EN 1514-1, ASME B16.21 and B16.20; stud bolts with their length worked out.

**Valves** with flanges: gate, globe, ball, butterfly, swing check, Y strainer and magnetic flowmeter, lengths to EN 558 or ASME B16.10.

**Other fittings:** PE 100 electrofusion, PVC-U cemented, malleable iron EN 10242, copper press EN 1254-7. **Supports:** clamps with hanger rods, shoes, U-bolts to DIN 3570. **Equipment:** pumps to EN 733, vessels, tanks, heat exchangers, compressors, with nozzles.

Pipe ends are square, V 30° to EN ISO 9692-1, 37.5° to ASME B16.25, J, or threaded.

## Pipe routes

**Pipe Route** lays piping through points. A pipe class says the system, size, wall, elbows, flanges and so on; the run has branches, each with its own table of points and size.

- **Points** are typed or picked in the model, dragged there, added with Ctrl + click and removed with Shift + click. The program adds the bends along X, Y and Z, with 45° bends, or goes straight.
- **Find Route** finds the way between two nozzles by itself, around everything in the assembly and over pipe racks. **Route Lines** does it for a whole list of lines.
- It cuts the pipes, puts in elbows, tees, reducers, flanges and caps, and says what cannot be made.
- In the table of points: valves, flanged joints, instruments, anchors, guides, expansion joints and field welds.
- **Pipe class options:** bent pipe instead of elbows, weldolets or stub-ins instead of tees, supports at spans by the pipe, spring supports, insulation with cladding, vents and drains, slope.
- **Systems** other than butt-welded steel: PE 100, PVC-U, threaded steel and pressed copper.

The route stays in the assembly: its window opens it again and lays it anew after a change.

**Pipe Rack** builds a steel rack of portal frames with one to three levels, also right **under the routes**; their supports then stand on its beams.

### Checks

| Tab | What it shows |
| --- | --- |
| Check | Collisions, slope, high points without a vent, wall thickness by EN 13480-3 or ASME B31.3, flange ratings, stresses from pressure, weight and expansion |
| Expansion | Expansion between anchors, legs long enough or not, strokes of expansion joints |
| Supports | Every support with its load and movement, and the springs chosen |
| Nozzle Loads | Forces and moments on equipment, pumps against API 610 |
| Pressure Test | Test pressure, water needed, vents and drains, ends to close, supports full of water |
| FE Analysis | The route as a 3D frame with flexible elbows, friction, wind, lifting supports; stresses, displacements, restraints and the shape when hot |

**Pipe Flow** gives velocity and pressure loss of water, air or steam for every size, or for each branch of a route, and with a pump its operating point and NPSH.

### Documents

- **Isometric** (ISO 6412-2) with numbered welds, dimensions, parts list and cut list.
- **Spools** with the weld list and a sheet for every spool; a bending table for bent pipe.
- **Weld log and material list** as a workbook, with testing by PED and EN 13480-5 or ASME B31.3.
- **P&ID** from the routes, valves to ISO 10628-2 and instruments to ISO 14617 / ISA-5.1. You can add instruments, control valves, signal lines and notes, and they stay when it is drawn again.
- **Line list**, and **PCF** for Isogen and stress programs.
- **Layout Drawing**: a plan and elevation of the whole plant on a grid.

## Ducts and cable trays

**HVAC duct** (EN 1505 / 1506) is a system of the pipe route: round or rectangular, with outlets, dampers, a silencer and hangers. It shows flows, velocities and the pressure the fan has to give.

**Cable tray** (EN 61537): perforated, solid, ladder or wire, with covers and supports, its fill and load. **Cables** leads cables between components through the trays by the shortest way and lists their lengths.

## Hydraulics

Tubes to EN 10305-4, 24° fittings to ISO 8434-1 L and S, hoses to EN 853 and 856, power units with tank, motor, pump and valve block, routes with velocities and losses, and an ISO 1219 diagram from the assembly.

## Electrical panels

An enclosure with its mounting plate, rails, ducts, breakers, contactors, PLC and terminals laid out by themselves; wires through the ducts with their fill, terminal lists, a drawing to scale and an export for plan32.

## Platforms, stairs and ladders

In the library: platforms with gratings or chequer plate and railings, stairs with landings, and fixed ladders with cages, checked to EN ISO 14122.

Over MCP: `piping_list`, `piping_part`, `pipe_route`, `auto_route`, `route_check`, `route_fem`, `route_expansion`, `nozzle_loads`, `route_test`, `route_isometric`, `route_pid`, `route_weld_log`, `route_mto`, `route_line_list`, `export_pcf`, `pipe_rack`, `pipe_flow`, `route_flow`, `pump_point`, `cable_schedule`, `layout_drawing`.
