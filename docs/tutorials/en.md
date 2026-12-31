# Tutorials

Short, hands-on lessons. Each one takes a few minutes and ends with something you can save, print or machine. The pictures are taken from Nurbix itself. The first of them can also be done inside the program, step by step with the buttons ringed: **Help ▸ Lessons**.

## 1. A plate with two holes
You will draw a sketch with sizes and constraints and turn it into a solid.

1. **Create ▸ Sketch on plane ▸ XY (top)**.
2. Choose **Rectangle** and click two opposite corners.
3. Press **Esc**, select its bottom line and press **D** (Dimension): type `80` where its length appears, then Enter. Do the same for a side line with `50`.
4. Choose **Circle**: click at about a third of the length, then again for its size. Draw a second, smaller one further right.
5. Select the first circle and press **Dimension**: that is its radius; type `8`. Select both circles and press **Equal** on the ribbon so they have the same radius. Select the two centres and press **H** (horizontal).
6. Place the holes with **Dimension** again: the first centre and the left line give the distance from the side (`30`), the first centre and the bottom line the height (`25`), the two centres the distance between them (`30`). When the card at the canvas's lower left says **Fully constrained**, nothing in the sketch can move any more.
7. In the panel on the right leave **Extrude**, set **Depth** to `12` and press **Finish sketch**.

![The sketch with its sizes and constraints](t-sketch)

![The plate after Finish sketch](t-plate)

Change a size later: select the plate and press **Edit sketch…** in Properties.

## 2. Rounding and changing your mind
Fillets and chamfers stay editable: you can change or remove them at any time.

1. Press **E** to pick edges and click a vertical edge of the plate.
2. **Modify ▸ Fillet edge…**, radius `4`, apply. Edges that continue tangentially are rounded with it.
3. Pick a top edge and choose **Modify ▸ Chamfer edge…**, distance `1`.
4. Select the body: in **Properties ▸ Edit features** change the fillet's radius; the model rebuilds. In the model tree, a right click on a feature removes it or moves it earlier.

![Fillets and a chamfer, with their sizes in Edit features](g-part)

## 3. Two parts held by mates
An assembly is several bodies in one project; mates say how they sit on each other.

1. Make a flat base: **Create ▸ Box**, and set its sizes in Properties.
2. Add a second box and drag its **Placement** above the base.
3. Choose **Assembly ▸ Mate…** and click the base's top face: it is the one that stays.
4. Click the bottom face of the second box and choose **Face to face**. The box now sits on the base.
5. Move the base: the box follows. **Assembly ▸ Release mates** frees it.

![A box held on a base by a mate](g-assembly)

**Assembly ▸ Interference check** shows any overlap; **Assembly ▸ Bill of materials** lists the parts.

## 4. A technical drawing
1. Open or make a part, then **File ▸ Export drawing (PDF / SVG / DXF / DWG)…**.
2. The drawing shows the front, top, side and isometric views with dimensions and a title block.
3. Tick **Section view A-A** for a section through the middle; choose a detail view if a small feature needs it.
4. Set the tolerances (they are kept with the project) and save as PDF, SVG, DXF or DWG.

![The drawing window with a section view](g-drawing)

## 5. From a part to G-code
1. Open the part and choose **CAM ▸ 2.5D roughing…**.
2. Enter the tool diameter, the step down and step over, the feeds and the spindle speed.
3. Under **Post-processor** choose your controller (GRBL, LinuxCNC, Mach3, Fanuc or Haas).
4. Press **Generate**: the toolpaths appear on the part.
5. **Simulate stock…** cuts a virtual block: it shows what is left and warns about gouges, rapid moves through stock and cuts deeper than the flutes.
6. **Save G-code…** writes the program. Add finishing or drilling and save them all with **CAM ▸ Save job G-code…**.

![Roughing toolpaths on a part](g-cam)

![The stock simulation and its report](t-sim)

Always check the program in your machine's own software before cutting.

## 6. Ready for 3D printing
1. Make or open the part.
2. **File ▸ Export 3MF…** (or **Export STL…**) writes the triangles a slicer needs; 3MF keeps the units and colours.
3. Open the file in your slicer (PrusaSlicer, Cura, Bambu Studio…) and print.

Hollow parts print faster: **Modify ▸ Shell…** with a wall of 2 mm, leaving the bottom face open (pick it with **F2** first).

## 7. Modelling with an AI assistant
Nurbix can be driven by an AI assistant through the Model Context Protocol.

1. With Claude Code installed, run once: `claude mcp add nurbix -- nurbix mcp` (on Windows give the full path of `nurbix.exe`).
2. Ask for a part in plain words, for example: "an 80 × 50 plate, 12 thick, with two 16 mm holes 30 apart, corners rounded 4 mm; export plate.step".
3. The assistant uses Nurbix's tools step by step: it makes the solid, drills, rounds, measures and writes the file. Ask it to render a picture to check, or to undo a step.

The assistant works on your computer through Nurbix; your models stay with you.
