# Nurbix user guide

## Welcome
Nurbix is a CAD program for exact solid models. You draw a sketch, turn it into a solid, round and drill it, put parts together, draw them and make toolpaths for a machine — all in one program, on Windows, macOS and Linux.

This guide walks through the program from the first start to finished files. Menu paths are written like **Modify ▸ Fillet edge…**. Every command can also be found by name: press **Ctrl+K** and type a few letters.

Nurbix is free and open source software, in beta. If something does not work, **Help ▸ Report a problem…** prepares a report for you.

### The start card
An empty model shows the start card. On its left: a new sketch, a first body, opening and importing, and the last projects. On its right:
- **Lessons:** seven short ones done in the program itself. A card says what to do, the button to press is ringed, and the lesson goes on by itself when it is done. Begin with "A plate with two holes". They are also under **Help ▸ Lessons**.
- **Sample projects:** finished models to look at and take apart, also under **File ▸ Open sample**. The **gear reducer** has everything one project can hold: 68 parts with mates, a motion simulation, a strength study, a tolerance chain, drawings, a milling and a turning job.
- **Templates:** new models with their drawing sheets, title block and tolerances set up, also under **File ▸ New from template**. **File ▸ Templates…** keeps the open project as a template of your own and chooses what every new model starts from.

### Several projects at once
Whatever you open or start while a project is open comes in a tab beside it. Click a tab or press Ctrl+Tab to go from one to another; each keeps its own undo steps, view and unsaved work, and a dot marks the ones with changes. Close one with its ×, the middle mouse button or Ctrl+W: if it has changes that are not saved, Nurbix asks what to do with them.

**Copying between projects:** select bodies or components, press Ctrl+C, go to the other project and press Ctrl+V. They keep their features and come where they stood; in their own project they come beside the originals. Values that parameters drove stay as they were, no longer driven.

## The window
- **Menu bar** at the top: File, Edit, Create, Modify, Assembly, CAM, Analysis, Plugins, View, Help. At its right: command search, the light/dark switch and the switches of the two side panels.
- **Ribbon** under it: the commands as buttons, in tabs (Model, Assembly, Surface, Mesh, Analysis, Drawing, CAM, View), each with its name under it; on a narrow window the last groups fold into one button each. Point at a button to read what it does and what it needs. At the ribbon's right: new, open, save, import, export, undo and redo. While you sketch, the ribbon holds the sketch's tools.
- **Model tree** on the left: every body, with an eye to show or hide it and a menu on right click (rename, isolate, duplicate, delete); Ctrl+click picks several. The selected body lists its features under it. Bodies used up by a boolean are folded away at the bottom.
- **Properties** on the right: the selected body's sizes, placement, measurements and material, in sections that fold away. A tool you open (a hole, a pattern, a toolpath…) comes as a tab beside it, so the model stays in view.
- **Viewport** in the middle: the model. The **view cube** at the top right turns the view — click a face, an edge or a corner. The **view bar** at the bottom: fit, shading, edges, grid, projection, section, measure, and face and edge picking.
- **Status bar** at the bottom: what just happened, and the number of bodies and triangles. Work that takes a while (building bodies, exports, toolpaths, drawings, analyses, renders…) goes on in the background and is shown here with its time and progress; **Cancel** stops it. Cancelling the building of a change takes the change back.

On a narrow window the side panels fold away by themselves; bring them back with the two panel buttons at the menu bar's right or by dragging their edge.

### Moving around
| Do | To |
|---|---|
| Left drag | orbit |
| Middle or right drag, or Shift + left drag | pan |
| Wheel | zoom |
| F | fit everything |
| 0, 1, 3, 7 | isometric, front, right, top |

**Help ▸ Keyboard shortcuts** lists every shortcut and changes them: click a command's keys and press the new ones. **F4** repeats the last command, and **Space** opens the commands most used in a ring round the pointer.

### Settings
**Edit ▸ Settings…** chooses the theme (dark or light), the accent colour, the interface scale and the language (English or Türkçe), and whether Nurbix tells you at start when a newer version is out. They are kept for the next start.

**3D mouse:** a SpaceMouse moves, zooms and turns the model with its cap. Its speed and directions are in the settings, its buttons under **Help ▸ Keyboard shortcuts**. On Linux install the package `spacenavd`.

## Your first part
A plate with a hole and rounded corners:

1. **Create ▸ Sketch on plane ▸ XY (top)**. The sketch canvas opens.
2. Choose **Rectangle** and click two opposite corners.
3. Give it sizes: press **Esc**, select the bottom line, press **D** (Dimension), type `80` and Enter; select a side line, **D**, `50`. The first size scales the whole drawing with it. Double-click a dimension to change it later. Lines that can still move are blue; what is fully defined turns the colour of the text.
4. Choose **Circle**, click in the middle, then click again for its size; select it and give it a **Dimension** of `6` (the radius).
5. In the panel on the right leave **Extrude** and set **Depth** to `8`.
6. Press **Finish sketch**. The plate appears; the circle became a hole.
7. Press **E** (or **View ▸ Select edges**) and click one of the four vertical corner edges. Then **Modify ▸ Fillet edge…**, click the other three as well, radius `4`, apply.
8. **File ▸ Save** (Ctrl+S) writes a `.nbx` project. **File ▸ Export ▸ Export STEP…** writes a file any CAD program opens.

## Sketches
A sketch is a drawing on a plane. Start one on a main plane (**Create ▸ Sketch on plane**), on a reference plane (**Create ▸ Reference geometry…**) or on a flat face of a body (**Modify ▸ Sketch on face (cut)…** cuts into the body, **(boss)…** adds to it, **(split faces)…** only splits its faces). On a curved face (a cylinder, a cone, a ball) the same commands open the sketch on the face laid out flat, and what you draw, text too, is wrapped round it: raised, sunk in or only drawn on it. A sketch on a face or a reference plane goes with it when it moves; a plane can be made a distance from a face, and the distance can be a parameter.

- **Tools:** Line, Rectangle, Circle, Arc, Polygon, Slot, Spline, Ellipse, Text, Trim, Offset, Mirror, Pattern, Move (also turns and scales), Fillet and Chamfer at a corner.
- **Drawings:** a DXF, DWG or SVG file (a logo, say) dropped on the open sketch is added to it and stays selected; **Move** brings it to its place and size.
- **Selecting:** click, Shift+click for more, or drag a box: to the right it picks what lies wholly inside, to the left all it touches.
- **Drawing:** a line near level or upright snaps to it and stays so; a point near the origin or another point lands on it. Esc ends the line, then the tool.
- **Constraints** (on the ribbon, each lit when what is selected suits it; their signs stand on the drawing, a click picks one and Delete removes it): horizontal, vertical, coincident, perpendicular, parallel, tangent, equal, symmetric, collinear and more. **Dimension** fixes a length, a radius, an angle or a distance. A value can be an expression of parameters (see Parameters).
- **Construction** turns lines into helpers: they hold constraints but stay out of the solid.
- The model's edges are seen behind the sketch; what you draw near one in its plane is caught by it.
- **Use model edges** brings a face's outline and picked edges into the sketch.
- **Picture** (under **More**, or drop a PNG or JPEG file on the sketch) puts a photo, a scan or a catalogue page under the drawing to draw over. **True size** takes two points on it and the distance between them, **Straighten** two points on a line that should be level or upright, **Origin here** the point that comes to the origin.

### From sketch to solid
| Operation | Makes | The sketch needs |
|---|---|---|
| Extrude | a solid of a depth, to both sides, through the body or up to a face (**Ends**) | closed loops |
| Extrude with draft | sloped side walls | closed loops |
| Revolve | a solid turned about an axis | a profile on one side of the axis |
| Loft | a taper or twist | closed loops |
| Flat face | a section for **Create ▸ Loft through sections…** | closed loops |
| Shell (open box) | an open container | closed loops |
| Pipe | a tube along a path | one open line or arc chain |
| Sweep | a profile moved along a path | an open path and a closed profile at its start |
| Helix | springs and coils | a profile beside the sketch's Y axis |
| Rib | a stiffening wall between two walls | one open line, wall to wall |

## Editing
- Select a body and its sizes appear in **Properties ▸ Parameters**; change them and the body rebuilds.
- The **model tree** lists the selected body's features in order; right-click one to roll the body back to it, move it earlier or remove it. A fillet's or chamfer's size changes under **Properties ▸ Edit features**.
- **Edit ▸ Parameters…** holds named values and equations (`width = 80`, `hole = width / 6`). Right-click a value in Properties, a size or a position, to bind it to an expression.
- **Undo** (Ctrl+Z) and **Redo** (Ctrl+Shift+Z) work everywhere.

## Changing a body
- **Fillet and chamfer:** press **E**, click an edge, then **Modify ▸ Fillet edge…** or **Chamfer edge…**. While the tool is open, every edge you click is added to the same step (a second click takes it out); started on a picked face, it takes all the face's edges. Edges that run on tangentially are rounded together; a radius can also change along the edge. Tick **Curvature continuous (G2)** where reflections should cross the round's borders without a kink. A chamfer can have **two distances**, or a distance and an **angle**: both are drawn on the edge, and **Swap sides** exchanges them.
- **Round corner:** click an edge near a corner, then **Modify ▸ Round corner…**.
- **Full round:** click a narrow face (the top of a rib, the rim of a disc, the bottom of a groove), then **Modify ▸ Full round**: one round takes its place, with the radius that fits.
- **Shell:** **Modify ▸ Shell…** hollows the body to a wall thickness; a face picked with **F2** stays open.
- **Hole:** pick a flat face (**F2**), then **Modify ▸ Hole…**: simple, counterbored, countersunk or tapped, in metric (M1.6 to M36, fine threads too), inch (UNC, UNF) and pipe (G, NPT) sizes, through or to a depth.
- **Thread:** pick the round edge at a shaft's or hole's end, then **Modify ▸ Thread**.
- **Scale:** **Modify ▸ Scale…** makes a body larger or smaller: by a factor, by another along each axis, or to a size you type.
- **Bend, twist, taper, stretch:** **Modify ▸ Bend, twist, taper, stretch…** flexes a body over all or a part of its length; the rest stays or goes along. The new shape is drawn while you choose.
- **Freeform shapes:** **Create ▸ Freeform…** begins a smooth body as a box, a ball, a cylinder or a ring inside a cage. Click faces, edges or points of the cage (Ctrl+click for more) and drag them or an arrow; **Draw out**, **Inset** and **Join by a tube** make spouts, hollows and handles, **Sharp** a crisp edge. Double-click an edge for its whole line. **The same on both sides** keeps it symmetric. Shells, holes and rounds come after, as on any body; **Edit the cage…** in Properties takes it up again.
- **Lattice filling:** **Modify ▸ Lattice filling…** makes a body light for 3D printing: pick a cell by its picture (gyroid, honeycomb, octet struts…), set its size and thickness or how much it fills, and how thick the skin stays. Click a face to leave it open, so that powder or resin gets out. Make holes and rounds on the body first; the lattice follows it.
- **Paint and finish:** **Modify ▸ Paint and finish…** makes bodies look like what they are of. Click a body, or a face of it, and pick steel, plastic, glass, oak, a lamp… by its picture; change color, roughness or the pattern below. **Stick a picture on…** puts a label or a sign where you click; drag it to move it. **View ▸ See through** turns the picked bodies to glass, to look inside.
- **Photos of the model:** **View ▸ Render…** makes them from the view you are in. Pick the light by its picture: daylight, an evening sun, a studio; or take a photo of real surroundings with **Light from a picture…**. Choose the floor and what is behind it; *nothing (clear)* gives a PNG to lay over a page. With *Out of focus* turned up, click in the picture on what is to be sharp. The picture gets better while you look at it; **Save picture…** writes it.
- **Films:** **View ▸ Make a film…** makes one of scenes: the model goes round, comes apart, goes together again or moves, and the camera stands, goes round it or goes to another view. Begin with a ready one (**Going round**, **Apart and together**, **The motion**), change what you like and press play: the view shows the film. **Make the film…** writes it as MP4, AVI or GIF. What comes apart and how is set in **Assembly ▸ Exploded view**.
- **Pipes:** **Create ▸ Pipes…** lays a pipe with its elbows, tees and flanges: click the opening it begins at, then the one it ends at. Click further points for it to go through and drag them; **+** begins a branch. **Find a way round the bodies** looks for a clear way. Properties has the parts list, and a bend table for tube bent from one piece.
- **Hoses:** **Create ▸ Hose…**: click the pipe or thread it begins at, then the one it ends at. It takes the size and the fittings that go with them and the shape a real hose would: the shortest that is nowhere bent too tight, or one of the length you have. Click points or clips for it to go through.
- **Cable harness:** **Create ▸ Cable harness…**: click where connectors sit, press **Lay from connector to connector** under **Bundles**, and say under **Wires** which pins are joined (or read a list). Every wire gets its cut length, every bundle its thickness, and **Board drawing…** spreads it out flat in its true length.
- **Curves by formulas:** **Create ▸ Curves in space ▸ Equation curve…** draws helices, spirals, waves and any curve you can write; sweep a section along it for a spring or a cable. A closed flat one becomes a solid with **Surface from curves ▸ Extrude curves…**.
- **Scans:** **Modify ▸ Scans…** opens what a 3D scanner measured (E57, PLY, PCD, PTX, XYZ). **Take stray points away** cleans it, **Lay the scans over one another** puts several scans together by themselves, **Lay onto** a body brings them onto the model. Then **Compare with the body** shows in colors where the part differs, and **Make the mesh** makes a closed body of the points. If a scan does not find its place, click three places on it and the same three on the rest.
- **From a scan to a model:** with the mesh selected, **Modify ▸ Faces of a scan…** and **Find the faces** show the planes, bores and other surfaces in it, each in its color with its size. Turn on **Round the sizes to**, press **Put the scan on the axes**, and then either take a **Section to a sketch** and build the part from it, or press **Make the solid**. Edges the scan shows slightly rounded are then listed by size under **Rounded edges**, and **Round these edges** makes fillets of them. For a handle or a sculpted shape press **Make the freeform body** instead: a smooth body you can go on pulling into shape. The window says how far the scan lies from what was made.
- **Pattern, mirror, boolean, split:** **Modify ▸ Pattern…** (copies in a row or round an axis), **Feature pattern…** (holes, cuts and bosses copied in a row, round an axis, along an edge, at points or all over a face; click a copy's dot to leave it out), **Mirror…** (the image joined to the body, or a body that follows it), **Boolean…** (union, subtract, intersect), **Split body…** (in two by a plane), **Split faces…** (the body stays one: part of a face then takes a load or a draft of its own).
- **Standard parts:** **Create ▸ Standard part…** adds bolts, screws, set screws, studs, nuts, washers and pins, by ISO and DIN in millimetres or by ASME in inches. Pick a hole first (**F2**) and the part takes its size and length from it. **Detail** says how much is shown: outer sizes, the full shape, or the thread cut as well.
- **Gears:** **Create ▸ Gears…** makes two gears that fit each other: give the teeth, the module and the width. With power and speed it checks their strength. **Insert** puts them in mesh so that one turns the other.
- **Bearings, keys, retaining rings, pins and seals:** pick a shaft or a bore (**F2**), then **Create ▸ Machine element…**. The sizes that fit are offered, and the keyway or groove is cut for you.

## Assemblies
Bodies in one project make an assembly. Mates place them:

1. Choose **Assembly ▸ Mate…** and click a face of the part that stays, then a face of the part to place.
2. The panel offers the mates those two faces allow: face to face, flush, parallel, at an angle; for round faces a hinge, a slider or a common axis; for spheres a ball joint. Choose one.
3. **Assembly ▸ Release mates** frees the selected body again.

A part that is used more than once is a component: select its bodies and choose **Assembly ▸ Make a component**, then put in more with Ctrl+D or a pattern. A change to one changes all of them; double click a component in the tree to edit it in place.

A part that several projects use can have a file of its own: **Properties ▸ Component ▸ Save as a part file…** writes it, **Assembly ▸ Insert a part file…** puts it into another project. When the file is saved again, the part changes in all of them.

Mates may close a loop, as in a four-bar linkage: change the **Turn** of its crank in Properties, or run a motion study, and the other parts follow.

**Assembly ▸ Motion simulation…** works out how the mechanism moves over time. Pick a joint in its list and give it a motor (a speed, for example), give the driven shaft its load as a brake, add forces and springs, and choose **Work out**. The motion plays below the view with the forces in the joints as arrows, and curves show speeds, forces, the motor's torque and its power; point at a curve to read it, **Save as CSV…** for a table. Gears, belts, racks and screws are made in Properties: tick **Coupled** on the hinge or slider that follows. Bodies do not touch one another in it: only mates and couplings hold them.

**Analysis ▸ Tolerance chain…** tells how much a gap in the assembly varies when every part keeps to its tolerances: pick the two faces of the gap, and the parts between them are found. Say how large the gap may be and it tells whether that holds, and which part matters most.

**Assembly ▸ Interference check** shows where bodies overlap, **Assembly ▸ Bill of materials** lists the parts and is where their numbers, descriptions and fields of your own are filled in (also in **Properties ▸ Part data**; the drawing's parts list and STEP files take them over), and the motion study and exploded view show how the assembly moves and comes apart.

## Technical drawings
**File ▸ Export drawing (PDF / SVG / DXF / DWG)…** opens the drawing in place of the model, its settings in the panel on the right: front, top, side and isometric views with dimensions, a title block, sections (also stepped, aligned and half), broken-out sections drawn on the sheet, detail and auxiliary views, tables of holes and of revisions, the other positions of what moves, and GD&T. Tolerances are set there and kept with the project. Save the drawing as PDF, SVG, DXF or DWG, or print it (**File ▸ Print drawing…**, Ctrl+P). **Check** lists what it lacks or gives twice: holes without a size or a place, texts over one another, empty fields; a click shows the place on the sheet.

## CAM
- **CAM ▸ Machining job…** takes a part from its blank to the finished shape. Press **Suggest operations**: it sets the part up from above and from below, picks tools from your library and works everything out. Red lines say what would collide and where. **▶** plays the cutting, **Save G-code…** writes the program, **Setup sheet…** a page for the machine's operator. With rotary axes chosen under **Machine** there are four and five axis operations too: along faces with a leaning tool, walls with the tool's side, round an axis, and holes from every side. The commands below make single toolpaths.
- **CAM ▸ Turning…** makes shafts and bushes on a lathe from bar. **Suggest the job** chooses the bar, one or two clampings and the operations: facing, drilling, roughing, finishing, grooves, threads and parting off.
- **CAM ▸ 2.5D roughing…** and **2.5D finishing…** for pockets and outlines; **3-axis finishing…** for curved surfaces; **Drilling…** finds the holes.
- **CAM ▸ 2D cutting…** for routers, lasers, plasma and knives; **V-carve…** for engraving.
- **CAM ▸ Tool library…** keeps your tools; **Simulate stock…** cuts a virtual block and shows what is left and any gouges.
- G-code is written for GRBL, LinuxCNC, Mach3, Fanuc or Haas. **CAM ▸ Save job G-code…** writes every operation into one file with tool changes.

Always check toolpaths and G-code before running a machine.

## Analysis and simulation
- **View ▸ Measure** (M): click points, edges and faces for distances and angles.
- **View ▸ Section plane** cuts the view open; **View ▸ Zebra stripes** and **Surface analysis** show surface quality and draft.
- **Analysis ▸ Strength study…**: hold faces, put loads on others and press **Work out** to see stress, deflection and the safety factor.
  The same window finds natural frequencies, buckling, heat flow, what happens when the material yields, and how long a part lasts under a load that comes and goes.
  Take sheet metal and tanks as **Thin wall**, frames as **Beams**: they are worked out in a moment.

Analysis results are estimates for design, not certified calculations: check important parts by other means.

## Files
- **File ▸ Import…** reads STEP, IGES, SAT, Parasolid XT, JT, Rhino 3dm, STL, OBJ, 3MF, and DXF, DWG and SVG drawings (as sketches). You can also drop a file on the window.
- **File ▸ Export…** writes STEP (with PMI), IGES, SAT, STL, OBJ, 3MF, glTF and 3D PDF.
- **File ▸ Export ▸ Web page…** makes one file that shows the model in any browser, on a phone too: to turn, cut open, measure, take apart and move. Send it to someone who has no CAD program. It holds triangles only, not how the model is made; choose whether masses and measuring go with it.
- Projects are `.nbx` files. **File ▸ Open recent** lists the latest ones.
- Unsaved work is saved in the background every two minutes; after a crash or power cut the next start offers it back.
- **Macros:** **Plugins ▸ Record a macro** takes down what you do; **Macros…** plays it on the bodies picked, with the values you ticked asked for. **File ▸ Many files at once…** does it in a whole list of files and writes them in another format.
- **Several people, one folder:** who opens a project that is open at somebody else is told so, and a file saved by somebody else is never written over unasked. **File ▸ Working together…** has the comments on the model, with arrows and words drawn over the view, and the approval, which the drawings' title blocks show.
- **File ▸ Revisions…** keeps numbered copies of a project with notes and compares them. **Analysis ▸ Compare shapes…** shows in colour which faces changed, also between two bodies.

## AI assistants and the command line
Nurbix has a built-in Model Context Protocol server, so an AI assistant can model with it. In Claude Code: `claude mcp add nurbix -- nurbix mcp`. The assistant can make solids from profiles, drill, round, combine, pattern and mirror, measure mass and sections, check interference, render a picture, write STEP, drawings and G-code, and undo a step.

On the command line: `nurbix convert model.step model.stl` converts between formats, `nurbix info model.step` summarises a file, `nurbix --help` lists the rest.

## When something goes wrong
- **The window does not open or draws wrongly:** update the graphics driver. On a virtual machine or over remote desktop, start Nurbix with the environment variable `NURBIX_SOFTWARE_GPU=1`.
- **The program closed with an error:** a report was written; the next start offers it. Send it with **Help ▸ Report a problem…**.
- **Logs** are in the `nurbix/logs` folder beside the settings (Windows `%APPDATA%\nurbix\logs`, macOS `~/Library/Application Support/nurbix/logs`, Linux `~/.config/nurbix/logs`).
- **Nothing is sent by itself.** Reports leave your computer only when you send them.

## Licence and privacy
Nurbix is free software under the GNU General Public License, version 3 or later: you may use it for personal and commercial work, and study, change and share its code (the full text is in `LICENSE`; there is no warranty). It collects no usage data. The only network use is a daily check for a newer version, which you can turn off in Settings.
