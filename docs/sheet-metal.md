# Sheet metal

The **Sheet Metal** tab makes parts that can be unfolded and cut out.

## Starting

- **From a plate you already have.** The plate can be an ordinary extrusion, several features together, or a STEP import. At the first sheet metal command the program offers to turn it into sheet. For a plate of several features it takes the outline and thickness from the body as it is, suppresses the old features and puts a sketch and a Base Flange in their place.
- **From nothing.** Click **Base Flange** in an empty part, draw the outline of the plate and confirm with the green tick. Holes in the outline are kept.
- **From an edge view.** Sketch an open chain of lines, for example an L, U or Z, and click **Base Flange**. Sharp corners are bent with the given radius; an arc is sheet rolled to that radius (a trough, a half pipe, a pipe with a seam, but not a closed circle).

**Base Flange** asks for the thickness, inner bend radius, width across the bends and the **K-factor**. **From bend deduction...** works the K-factor out of the deduction your workshop gives for a 90° bend. The drawn line is one face of the sheet; **Material on the other side** turns it over.

## Walls

**Edge Flange** adds a wall with a real bend: click a straight outer edge of the plate (Shift for more), then the command, and give the height (measured outside), angle and radius. The commands also work the other way round: the command first, then the edge, guided by a text above the model.

- **Where a wall can stand:** on the plate, on the free end or the side of another wall, on the ends and sides of a sheet drawn from its edge, on the side of a rolled part, on an edge a cut has made, on a straight edge of a window (a tab), on a piece of an edge that another wall has shortened, and on round edges.
- **Gaps at the ends** make it narrower than its edge, so several walls fit on one edge. A negative gap makes it longer, to close a corner.
- **Close corners to neighbouring walls** (on by default) runs the wall up to the outer face of its neighbour.
- **Position** of a 90° wall: material inside, material outside, or bend outside. Where a wall set into the plate ends next to flat sheet, the flat pattern gets a rip, or a relief of the given **Relief width**.
- **Mitres** cut its ends at up to 85°.
- **Return lip** adds a lip turned in, cut at 45° where neighbours meet.
- **Gussets** press ribs across the bend: their number, width and depth.
- **A box in one step:** Edge Flange with no edge selected offers walls on all straight sides at once.

**Round edges.** A wall on an arc, round a disc or on the rim of a hole (a collar) takes the whole edge, without gaps, mitres, reliefs or gussets, and no other wall can stand on it. The sheet stretches or gathers there, so its flat pattern is approximate.

**Inner corners.** Two walls in an inner corner need the same piece of sheet; both get a gap and a 45° mitre by themselves. The gap follows the thickness, radius and height until you change it by hand.

**Hem** folds an edge back: an **open hem**, a **teardrop hem** (its length can be found by itself, so that its end comes back to the sheet) or a **rolled edge** up to 330°. **Outside flush with the edge** keeps the part as wide as the sheet was. Hems meeting in a corner are mitred or give way to each other. A hem can stand on a hem, folded in or out.

**Sketched Bend** bends a plate along a straight line drawn on its face, square or slanted, also across holes and notches or on a round plate. The smaller side moves, towards the face with the line; two options turn that round. **Jog** makes a step: two opposite bends, the far side parallel to the plate. The smallest step is (2 × radius + thickness) × (1 − cos angle).

## Forms

**Form** presses a shape into the sheet. Click a flat face and take a finished tool (round form, louver, slot form, bridge) or draw an outline of your own.

- **Outline**: any closed shape, with its depth, direction and an edge radius. The outline is the inside; the walls stand a thickness outside it.
- **Louver**: a rectangle cut along one long side and tilted about the other.
- **Bridge**: a strip cut along both long sides and lifted, rising at 45° at its ends. It has to be longer than twice the depth plus two thicknesses.

In the DXF forms are marked on the layer `FORM`; the cuts louvers and bridges need are on `CUT`. A form over the edge of the sheet or over a hole is refused.

## Repeating

Walls, hems, sketched bends, forms and cuts can go into linear and circular patterns and mirrors. A copy of a wall is a real wall on the edge it lands on; one that lands on none is left out, with a message.

## Flat pattern

**Flat Pattern** shows the sheet unfolded, with its bend lines; another click bends it again. Parameters lists its size, bends and holes, and for every bend its direction, angle and inner radius. **Export DXF** writes it in millimetres: `CUT` the outline and holes, `BEND` the bend lines, `BEND_TEXT` their data (`UP 90 R2`), `FORM` the forms.

The unfolded length is that of the flat pieces plus `angle × (radius + K × thickness)` for each bend. For steel bent in a press the K-factor is about 0.44; the supplier or the press brake has the exact value.

**Imported parts** without a base flange unfold too, if they are one sheet of one thickness bent along straight lines, with sharp bends, rolled without a flat face, or a rolled cone. A rolled part has to be open.

**Cuts in the bent part** go to the right place in the flat pattern. A cut that goes through a bend or through the sheet at a slant is taken from unfolding the body itself; at a slant it is drawn as far as it reaches on both sides, so the opening is free through the whole thickness.

**Cuts drawn on the flat pattern** stay when the sheet is bent again, wherever they lie: on walls, across bends, on round edges, over the edge of the sheet, with islands. Circles and arcs stay smooth in the bend. Rounded corners made on the flat sheet stay flat only.

**Messages.** The program says when a wall runs into the sheet, when strips of the flat pattern overlap, when a cut removes nothing and when a piece of the body is not sheet. It still makes the part.

A plate cannot be bent along a line that goes through a standing wall: leave the wall a gap, or bend first.

## Nesting

**Sheet Metal > Nesting** lays flat patterns on stock sheets for laser, plasma or water jet. Give the parts with their counts and whether they may turn or flip, the sheets in stock with theirs, and the machine, which sets the gap and the border. Parts are nested in their true shape, small ones into the holes of large ones. The program tries many orders in the time given and keeps the one that needs the fewest sheets.

The result shows every sheet with its use, the remnant, cut length, pierces, thickness and material. It writes a DXF for each sheet (`CUT`, `BEND`, `SHEET`, `LABEL`) and a PDF. Over MCP: `nest_parts`.

## For developers

`python3 tools/checks/sheet_volume_check.py tools/checks/sheet_parts.json` goes through 175 prepared parts, and `python3 tools/checks/sheet_sweep.py [seed] [count]` makes hundreds more. Each is checked in independent ways: the volume against the area of the DXF, the pattern from features against that from the body, saving, undo, thickness changes and the way through STEP.
