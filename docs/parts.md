# Parts

A part is a tree of features saved in a `.ctrl3d` file.

## The 3D window

| Action | Control |
| --- | --- |
| Rotate | middle mouse button |
| Pan | right mouse button, or Ctrl + middle button |
| Zoom | wheel, or Shift + middle button |
| Zoom to fit | F, or double click with the middle button |
| Standard views | Ctrl+1 to Ctrl+7, or the view bar in the window |

The view cube turns with the model; click a face, edge or corner of it to look from there. Its corner and the place of the view bar are chosen in Settings > Display. The mouse buttons can be changed in the settings too.

After a click in the 3D window a small toolbar next to the cursor offers the commands that suit what was clicked.

The **green tick** in the upper right corner (or Enter) confirms the work in hand: it leaves the sketch or the measuring and clears the selection. A click into empty space clears the selection as well.

The model is drawn by the graphics card through OpenGL. Without OpenGL the program falls back to software drawing; `CTRL3D_SOFTWARE=1` in the environment forces it. The status bar shows the card, the number of triangles, the memory they take and the time of one frame.

## The first part

1. Click **Sketch**. The view turns square to the plane.
2. Draw a **Rectangle** with two clicks. The cursor snaps to existing points and shows the size.
3. Take **Smart Dimension**, click a line, place the text and type the length.
4. Leave the sketch. It stays selected, so click **Extrude** and type the height.
5. Click a face of the body, **Sketch**, draw a **Circle**, leave the sketch and choose **Cut**: a hole.
6. Click an edge (Shift adds more) and choose **Fillet** or **Chamfer**.

The dimensions of the selected feature, line, circle or dimension are changed in the **Parameters** panel under the tree.

## Sketches

**Where a sketch can lie.** On a base plane, on any flat face, slanted ones too, or on a **Reference Plane** parallel to a face or plane at a distance.

**Tools.** Line, rectangle, circle, arc, slot, corner fillet, **Trim** (removes the clicked piece up to its nearest intersections), **Offset** (a copy of a closed outline in or out), **Mirror Sketch** and **Construction Line** (not part of the profile, good as an axis). While drawing, a faint dashed line shows when the cursor is level with an existing point.

**Relations.** Select with **Select** (Shift for more) and choose Horizontal, Vertical, **Parallel**, **Perpendicular**, **Equal**, **Concentric**, **Tangent** or **On Line**. Points, lines and circles can be dragged; dimensions and relations hold.

**Smart Dimension** measures what you click:

- one line: its length, or its horizontal or vertical extent when it is slanted and the text goes above, below or beside it;
- a circle: its diameter; an arc: its radius;
- two points: the horizontal, vertical or straight distance, by where the text goes;
- two parallel lines, or a line and a point: the distance square to the line;
- two lines at an angle: the angle, whichever of the four the text is put into;
- a circle or an arc with something else: measured from its centre;
- corners, hole centres and straight edges of the model as well as sketch geometry.

Dimension texts can be dragged; a double click changes the value.

**Driven dimensions.** A dimension of something already determined is added in brackets. It only shows the size, follows the geometry and can be switched to driving where something is still free.

**How far a sketch is determined.** What dimensions and relations hold is drawn dark, what can still move is blue. The status bar says that the sketch is fully defined or how many freedoms are left. The origin does not move.

The first dimension in a new part scales the whole sketch to the typed size, so it does not matter how large you drew it (Settings > Sketch).

**A sketch follows the model.** A sketch on a face remembers the face: when the body changes, the sketch moves with it and dimensions from edges and corners of the model hold from their new places. It follows the shift of the face; when the face tilts or disappears, the sketch stays where it was. Faces and edges are remembered by their order on the body before the sketch, so a feature inserted earlier that adds or removes faces can put the sketch on another face. Editing an older sketch snaps to the body it was drawn on, not to the finished part.

## Features

| Feature | What it does |
| --- | --- |
| **Extrude**, **Cut** | Pull a profile out, or remove it. A sketch can be picked in the model or the tree, several with Shift. |
| **Revolve** | Turns a profile about a sketch axis or line by an angle, one way or symmetrically, adding or removing. The profile lies on one side of the axis. |
| **Sweep** | Leads the profile of one sketch along the path of another (one chain of lines and arcs, best starting in the profile's plane). |
| **Loft** | Joins closed profiles on different planes, smooth or with flat faces. |
| **Hole** | Drills at every circle of a sketch: plain, counterbored or countersunk, to a depth or through, with presets M3 to M20, tapped if you like. |
| **Thread** | Cuts a real ISO helix into a shaft or a hole, M3 to M24 or your own diameter and pitch. In the **Hole** window **Thread (tapped hole)** drills for the tap and cuts the thread; the diameter is then the nominal size. |
| **Rib** | Fills a thin wall between an open sketch line and the body, half the thickness on each side of the sketch plane, so the plane has to lie inside the body. |
| **Shell** | Hollows the body, open at the clicked face. |
| **Draft** | Tilts side faces from a flat face, for taking a part out of its mould. |
| **Linear Pattern** | Repeats features along an axis, a sketch direction or square to a face, in one or two directions. |
| **Circular Pattern** | Repeats them about an axis or a cylindrical face. |
| **Mirror** | Mirrors features, or the whole body when none is selected, over a plane or flat face. |
| **Fillet**, **Chamfer** | Round or bevel edges. Selecting them in the tree lights up the faces they made. |

A double click on a feature in the tree opens the window it was made in. The right button offers edit, rename, duplicate, suppress and delete; a duplicated feature gets its own copies of its sketches. Features can be dragged to another place in the tree, but not before what they depend on. Base planes disappear once the part has a sketch or a body, and come back while one is selected in the tree.

## Measuring

**Smart Dimension** outside a sketch (key D) measures the part or assembly: the length of an edge, the diameter or radius of a round one, the area of a face, and with a second click the distance or angle between two things, with its X, Y and Z parts in the status bar. Round edges are measured from their centres. The dimensions stay on the screen; Esc removes them one by one.

**Measure** (Evaluate tab) gives the length of the selected edges, the area of a face and the smallest distance between two edges or an edge and a face; with nothing selected the volume, surface, centre of gravity and mass.

## Material and colour

**Material** (Features tab) sets the material from the library and a colour of your own. It gives the part its colour and density, so **Volume and Mass** knows the mass. Opacity can be 5 to 100 %. Imported STEP parts keep their colours.

**Single faces** can be coloured: select them and choose Material. The colour goes before the part's, is saved, written to STEP and shown in assemblies, and stays on its face when a later change renumbers the faces. When a change splits a face in two, one piece keeps the colour.

**Properties** (File > Properties…) hold the part number, description, finish, supplier and properties of your own, for parts lists and title blocks.

## Files

- Save and open: `.ctrl3d`. Several files can be open, each in a tab with its own undo; Ctrl+Tab changes between them, Ctrl+W closes one.
- STEP in and out, B-rep in, STL out (binary, in millimetres, finer than on the screen).
- **Export DXF** of flat patterns: see [Sheet metal](sheet-metal.md). IFC4: see [Steel](steel.md).

## Known limits

Fillets and chamfers remember their edges by order. After a change of earlier features they can move to other edges.
