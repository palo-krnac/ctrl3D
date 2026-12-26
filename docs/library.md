# Library of standard parts

The **Library** panel on the right makes standard parts to size, each with a picture. A double click asks for the size and length. In an assembly the part goes in as a component; otherwise it opens as a part of its own. It is an ordinary part made of sketches and features, so it can be opened and changed. The files go into the folder `toolbox` next to the saved assembly.

**My parts** holds parts and bodies of your own, in categories if you like: copies in the library folder of the program's data.

| Part | ISO / EN | DIN |
| --- | --- | --- |
| Hexagon bolts, full and part thread | 4017, 4014 | 933, 931 |
| Socket head cap screw | 4762 | 912 |
| Button head and countersunk socket screws | 7380, 10642 | –, 7991 |
| Slotted cheese head screw | 1207 | 84 |
| Set screws, flat and cone point | 4026, 4027 | 913, 914 |
| Threaded rod | – | 976 |
| Hexagon nut, thin nut, lock nut | 4032, 4035, 7040 | 934, 439, 985 |
| Washers: plain, large, spring | 7089, 7093 | 125, 9021, 127 |
| Dowel pin, parallel key | 2338, 773 | 7, 6885 |
| Retaining rings for shafts and bores | – | 471, 472 |
| Ball bearings of the series 60 and 62 | 15 | 625 |
| Insert bearings UC, units UCP, UCF, UCFL, UCT (204 to 210) | – | – |
| Steel sections | see [Steel](steel.md) | |
| Pipes, fittings, flanges, valves | see [Plant](plant.md) | |

The standard, ISO or DIN, is chosen in the settings. It changes the designation and in places the size: hexagons of DIN M10, M12 and M14 are 1 mm wider, DIN nuts are lower.

**Drives.** Stepper motors NEMA 17, 23 and 34, servo motors with 40, 60 and 80 mm flanges, IEC motors, planetary gearboxes 40 to 120 with ratios 3 to 100, couplings. Torques, speeds and powers are typical of the size, not of one maker.

**Linear motion.** Profile rails 15 to 45 with carriages, ball screws 12 to 40 mm with nuts, support units; a whole linear axis in one command, with life (ISO 14728-1, ISO 3408-5), critical speed and buckling.

**Sensors.** Inductive, capacitive, limit switches, optical, cylinder sensors and encoders. See [Motion](motion.md).

**Robots.** See [Robots](robots.md).

## Gears

**Features > Gear**, or the library, makes spur, helical, internal, bevel (straight and spiral) and worm gears, racks and planetary sets, cut as by a hob: an exact involute, the root from the tool, profile shift and backlash.

- The pair is calculated together: centre distance, contact ratio, undercut, and strength to ISO 6336.
- The body gets a keyway (DIN 6885), splines (ISO 14, DIN 5480), flats, a square or hexagon, hubs, a set screw, chamfers and lightening holes.
- Gears in mesh come as an assembly that turns. DXF for cutting; the gear table goes on the drawing in one click. Over MCP: `gear`, `gear_table`.

## Where the sizes come from

Compared with public tables and catalogues: ISO 4762, 4017, 4032, 4035, 7040, 7089, 7380 and 10642, DIN 912, 933, 934, 985, 7991, 127 B, 471, 472 and 6885, bearings 60 and 62 with their balls, UCF and UCFL, UCP and UCT 204 to 210, and the areas of the steel sections.

**Written without comparison; check them before production:** ISO 4014 (shortest length with a part thread), ISO 1207 below M10, set screws ISO 4026 and 4027 / DIN 913 and 914, large washers above M10, dowel pins.

Catalogues differ in places: UCT 208 has a 16 mm groove by one maker and 18 mm by others, UCP 209 a height of 106 or 108 mm.

Housings of bearing units are simplified: their connecting sizes are right, the casting is not detailed. UC inserts have no set screws or seals. The spring washer is drawn flat. Threads end without a run-out. There are no inch fasteners.
