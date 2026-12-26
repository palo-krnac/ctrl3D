# Drawings

A drawing is a document of its own (`*.ctrl3ddrw`) with one or more sheets. **File > New Drawing** draws the open part or assembly: front, top and side view and an isometric one, in the largest standard scale that fits.

## Sheets

- **Paper** A4 to A0, upright or lying, or a size of your own. **Scale** by ISO 5455, 1:1000 to 50:1.
- **Standard** ISO, ASME, DIN, STN / ČSN or JIS: it sets line widths, lettering, arrows and dimension style. First or third angle **projection**.
- **Title block** by ISO 7200, ASME Y14.1 or a simple workshop one. Material and mass fill themselves in from the first view. The **Title Block Editor** moves and changes its boxes and adds your own fields and a logo; layouts are saved as `*.ctrl3dtitle`.
- **Your own values** over the standard's: line widths, lettering height, decimal sign, ends of dimension lines.
- **Templates** (`*.ctrl3ddrt`) keep sheets, title block and settings for new drawings.
- **Layers** have a colour, line width, and are shown or printed or not.
- **Revision table** in the upper right corner, with revision marks on the views.
- **DXF and DWG files** can be laid on a sheet, for example a company title block.

The sheet is moved and zoomed like the 3D window. Views are dragged, a double click opens their model, and the tree lists sheets with their views.

## Views

- **Model view** from any side, or of a pose of an assembly; **projected views** keep their alignment and change sides with the projection of the sheet.
- **Section**, **offset**, **aligned** and **half section**, **broken-out section**, removed and revolved sections. Bolts, nuts, washers, pins and keys are not cut (ISO 128-50); a part of your own can be marked not to be cut either.
- **Detail**, **auxiliary**, **broken** and **cropped view**.
- **Flat pattern view** of a sheet metal part with a bend table.
- **Exploded view** of an assembly, by hand or by itself, with lines showing where the parts came from.
- **Alternate positions** of joints in dashed lines with two dots.
- **Hatching** by material, or its own pattern, angle and spacing for every part.
- Visible edges are thick, hidden ones dashed, and tangent ones thin. Threads are drawn by ISO 6410, axes of holes and shafts by themselves.
- **Arrange Views** lays the sheet out anew.

## Dimensions

**Smart Dimension** dimensions the edges, circles and points you pick in a view. Equal holes are counted by themselves (4× ⌀10). The value is measured on the model, so it does not depend on the scale.

- **Auto Dimension** adds the overall sizes and hole diameters; **Model Dimensions** brings those the part was modelled with.
- **Baseline**, **chain** and **ordinate** dimensions, **Auto Ordinate** for a whole view, **chamfer dimension**, **hole callout** and **hole table**.
- **Tolerances:** symmetric, deviations, fits by ISO 286 with a **fit table**, theoretically exact and reference sizes.
- **Check Drawing** finds dimensions that lost their edge after a change of the model (orange on the screen) and puts them back or removes them.

## Notes and symbols

Notes with or without a leader, **geometric tolerances** (ISO 1101) and **datum features** (ISO 5459), surface finish (ISO 1302 / 21920-1), **welding symbols** (ISO 2553, AWS A2.4 on ASME sheets), weld beads on views, centre marks and centre lines, gear tables, tables of your own, and drawing by hand with lines, circles, arcs and text.

A note or title block box can show a property of the model: `$PRP:"Name"`.

## Parts list

**Parts List** (ISO 7573) stands above the title block. Columns, their order, sorting and numbering can be changed, cells overwritten, parts left out and rows added. A sub-assembly shows as one row, as its parts, or both. **Balloons** (ISO 6433) number themselves; **Auto Balloons** adds them to every part of a view, and several can be stacked on one leader.

## Output

PDF, SVG and DXF in true size as vectors, and printing on Ctrl+P. **DWG** (AutoCAD 2018) is a closed format: the sheet is converted from DXF by the free ODA File Converter or by LibreDWG, which you install yourself.

## Large assemblies

Projections of the views are worked out side by side and kept on the disk, so a drawing opens at once until its model changes. Zooming and panning use a picture of the sheet that sharpens when you stop. Threads are not modelled for drawings.

Over MCP: `new_drawing`, `add_drawing_view`, `add_projected_view`, `add_section_view`, `add_dimension`, `add_note`, `add_symbol`, `set_parts_list`, `check_drawing`, `export_drawing` and others; `CTRL3D_PROJECTION_CACHE` turns the disk cache on for the server.
