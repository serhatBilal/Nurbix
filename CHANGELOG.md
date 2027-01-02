# Changelog

All notable changes to Nurbix. Versions follow [Semantic Versioning](https://semver.org);
a release is a `v*` tag, built for Linux, Windows and macOS by `.github/workflows/release.yml`.

## Unreleased

### Added
- **Paint and finish** (Modify menu, Drawing tab, a body's menu): bodies and single faces look like what they are
  of. 43 ready-made looks (metals, plastics, paints, glass, wood, concrete, lamps), or colour, metal, roughness,
  glass and light by hand; patterns in their true size such as brushed steel, knurls, tread plate, carbon cloth
  and oak; pictures stuck on a place as labels, signs or screens and dragged where they belong. Looks stay on
  their faces while the model changes, are seen in the view and in renders, and go into STEP, IGES and glTF files
  as far as those can hold them. View ▸ See through turns bodies to glass. For the assistant: `paint`.
- Renders have real glass, which bends and colours light, and lamps that light what is round them.
- **Render, made anew** (View menu): six lights chosen by their picture (daylight, overcast, evening sun, three
  studios) or any HDRI; a matte or polished floor; a colour or nothing behind the model; depth of field set by a
  click on what is to be sharp; true colours for product pictures; sizes up to 4K and A4 in print. The picture appears at
  once, gets better while one looks, follows the view and the settings, and its grain is smoothed away, so that a
  clean picture takes seconds. PNG with a clear background, JPEG, or the clipboard; `nurbix convert part.nbx
  part.png` on the command line, a richer `render` and a `render_file` for the assistant.
- **Films** (View menu): scenes in which the model goes round, comes apart, goes together again or moves as its
  motion study says, while the camera stands, goes round or goes to another view. The view plays the film while it
  is set up. Written as MP4 (AV1, free of royalties), AVI, GIF or a picture of each frame, drawn as in the view or
  made of photos; from the command line (`nurbix convert part.nbx film.mp4`) and by the assistant (`film`) too.
- **The model as a web page** (File ▸ Export): one file of HTML that shows it in any browser, on a phone too,
  without a network or anything to install. Whoever gets it turns it, looks through its tree, reads masses and part
  numbers, cuts it open, measures it by its true faces and edges, takes it apart and plays its motion. It is chosen
  what goes with it; the exact surfaces and the features never do. `nurbix convert part.step part.html`, too.
- **3D scans** (Modify ▸ Scans): points from a scanner (E57, PLY, PCD, PTX, PTS, XYZ) are cleaned, laid over one
  another and onto a body without a first guess, compared with it in colors, and made one closed mesh of. A scan
  that could lie in more than one way is marked instead of guessed; three clicks lay it by hand. On the command
  line (`nurbix convert scan.e57 part.stl`) and for the assistant (`scan`), too.
- **From a scan to a model** (Modify ▸ Faces of a scan): the planes, cylinders, cones, spheres and tori a scanned mesh
  shows are found with their sizes, each in its color. What is nearly parallel, square or on one axis is made so and
  sizes are rounded, as far as the points allow. By its faces the scan is put on the axes, a section becomes a sketch of
  lines and arcs, and the whole a solid of exact faces, with word of how far the scan lies from it. Shapes that are no
  row of planes and cylinders get a freeform body: a net of quads that runs along the shape is woven over the scan and
  its smooth surface laid on the points, sharp edges kept, as near as is asked. Edges rounded by too little to show as
  faces are measured on the scan and given back to the solid as fillets and chamfers, to be changed like any other. The
  assistant's tool is `scan_faces`.
- **Macros** (Plugins menu): record what you do to a body and play it on others, one after the other or with other
  values. Each step is listed and can be taken out, its values ticked to be asked for. Edges and faces are found by
  what made them; where a body is made another way and one is not where it was, the macro stops and says so rather than
  take another. The assistant's tool is `macro`.
- **SAT files** (`.sat`), the text files of programs built on ACIS, are read (versions 1.5 to 7) and written (7.0):
  solids, voids, sheets and curves with their exact faces, colors and names, in the window, on the command line, for
  many files at once, for the assistant and in Python.
- **Many files at once** (File menu, `nurbix batch`): a list of files opened one after the other, a macro played in each
  if you like, and all of them written in another format into a folder.
- **Working together** (File menu): projects in a folder several people share. Who opens one that is open at somebody
  else is told who and where, and a file somebody else saved meanwhile is never written over unasked; that version
  stays as a revision. Comments stand on places of the model, with arrows, boxes and words drawn over the view, answers
  and a mark when they are done. A project is in work, for review, approved or obsolete: approving keeps a revision and
  is written in the title blocks, and a change afterwards puts it in work again. All of it lies beside the project's
  file; there is no server. The assistant's tools are `comments` and `approval`.
- **Keyboard shortcuts of your own.** Help ▸ Keyboard shortcuts now changes them: click a command's keys and press
  the new ones. Every command of the menus and every tool of the sketcher can have keys; keys another command
  had are taken from it and the window says so.
- **Repeat the last command** with F4 (Edit menu).
- **Faces and edges are picked without a mode.** A click on a body already selected picks the face or edge under
  the pointer, which is outlined before it is clicked; Ctrl+click adds edges, Esc lets go of them. An edge behind
  the part is no longer taken for the one in front.
- **A filter for picking:** with View ▸ Select faces or Select edges on, only flat, round or free-form faces, or
  only straight, round or free-form edges. A box drawn over the part takes the round edges alone, too.
- **All edges like it** (View menu, right click): the rims of all holes of one size picked at once.
- **Commands round the pointer** (Space): a ring of the eight most used for what is picked. Hold the key, move
  towards one and let go.
- **A picture under a sketch:** drop a photo, a scan or a catalogue page on the sketch and draw over it. Two points
  and the distance between them bring it to its true size, two points on a line straighten it. It is kept in the
  project.
- **Several projects at once, in tabs.** What is opened or started comes beside the open project instead of in its
  place. Ctrl+Tab goes round them, Ctrl+W closes one; each has its own undo steps, view, background work and
  autosave. The file of a part opens in a tab too.
- **Copy, cut and paste** bodies and components, within a project, between tabs or to another Nurbix: they come
  with their features and their parts.
- **3D mouse.** The model follows the cap of a SpaceMouse, also in sketches and on drawing sheets, and its buttons
  run commands of your choice (Settings ▸ 3D mouse; on Linux through `spacenavd`). Not yet tried with a device in
  hand: tell us how yours behaves.
- **Chamfers with two distances,** or with a distance and an angle. Both are drawn on the picked edges while the
  window is open, and a click exchanges the two faces. They work on straight and round edges, whole rims, tangent
  chains and edges between curved faces, and both values can be parameters.
- **Scale** (Modify menu): a body made larger or smaller by one factor, by another along each axis, or to a size
  you type, as a step of its history. The new outline is drawn while you choose; faces stay exact, so a round hole
  scaled along one axis is an exact ellipse. Also for the assistant (`scale`) and in Python (`stretched`).
- **Equation curves** (Create ▸ Curves in space): a curve by formulas for x, y and z, or for a radius, an angle and
  a height, drawn while you type. Eleven are ready to begin with, from a helix to a cam disc; the values in the
  formulas can be parameters. Sweep a section along one for a spring, a cable or a thread of your own.
- **Solids from closed curves.** Extrude curves… fills closed flat curves, those inside others as holes: a cam or a
  wing's section given by formulas is a solid that follows them. With no curve picked it takes those of the body
  selected. Also for the assistant (`surface` with `solid`).
- **SVG drawings** open as sketches (File ▸ Import…, or drop the file on the window): a logo to engrave, a pattern
  to cut. Circles and arcs come in as circles and arcs, the size is true where the file says it, else your first
  dimension sets it. An SVG, DXF or DWG dropped on an open sketch is added to that sketch.
- **Move** in sketches: what is selected is moved, turned and scaled together, or brought to a width you type, its
  dimensions going along.
- **Feature patterns** at points and over a face: holes, cuts and bosses go where a table says (typed, pasted from a
  spreadsheet, from a CSV file, or clicked on the part) or fill a face in staggered rows, squares or rings, keeping
  a margin to its outlines and other holes. Several features are copied together, the copies are drawn before they
  are made, and a click leaves one out. A double click on a pattern in the tree opens its window again. Also for the
  assistant (`feature_pattern`).
- **More functions in formulas:** `exp`, `ln`, `log`, `sinh`, `cosh`, `tanh`, `atan2` and `mod`.
- **Split faces** along a drawing, by a plane, or where another body, a surface or curves cross them. The body stays
  one; its pieces of face take a load, a draft or a round each by itself, and later steps keep them apart.
- **Full round** (Modify menu): a narrow face — the top of a rib, the rim of a disc, the end of a tube, the bottom of
  a groove — made the one round that touches it and the faces on both sides of it. The radius follows from them,
  also where they lean. Also for the assistant (`full_round`) and in Python.
- **Text and drawings on curved faces.** Pick a cylinder, a cone, a ball or any other curved face and choose Cut,
  Boss or Split faces: the sketch opens on the face laid out flat, lengths are kept, and what you draw is wrapped
  round the face, raised from it, sunk into it or only drawn on it. The walls stand square to the face everywhere,
  a letter's bend is one smooth wall, and the drawing follows the face when it changes. It can be edited,
  patterned round the axis and mirrored. Also for the assistant (`extrude` on a curved face) and in Python
  (`wrap`).
- **Bend, twist, taper and stretch** (Modify menu): a body flexed over all or a part of its length, as a step of its
  history: what lies before that stretch stays, what lies after it goes along. The new edges are drawn while you
  choose. Flat and round faces become exact round, ring-shaped and screw faces, and a body that would run into
  itself is refused. Also for meshes, the assistant (`flex`) and in Python (`bent`, `twisted`, `tapered`,
  `drawn_out`).
- **Standard parts by the shelf.** Create ▸ Standard part… has 33 kinds where it had 4: bolts, screws, set screws,
  studs, nuts, washers and pins by ISO, EN and DIN, and the inch ones of ASME B18, each in all its sizes and lengths
  and with fine threads where they come so. They have their chamfers, sockets, points and domes now, or only their
  outer sizes for big assemblies, or the thread itself cut as a solid. Parts in existing projects stay as they were.
- **Part numbers, descriptions and fields of your own.** Properties ▸ Part data keeps with a body or a component
  its number, a description and whatever else you want to say of it (supplier, coating). The bill of materials is a
  table to fill them in, and numbers all parts that have none in the pattern you give. They go to its CSV file, to
  columns of the parts list on assembly drawings, to the drawing number of a part's own sheet, and to STEP files,
  from which they are also read. Also for the assistant (`part_data`, `bill_of_materials`).
- **Half and broken-out sections on drawings.** A section can cut one half of the view and leave the other as it is
  seen from outside; or open a piece of any flat view: click round it on the sheet and the model is cut there down
  to the axis of the hole in it, or as deep as you say.
- **Drawings as DWG** (R2000, which every CAD program of today opens): lines on layers with their widths and dash
  patterns, arcs whole, texts as texts. Dashed curves in a DXF are one polyline now, their dashes even all along.
- **Check a drawing.** File ▸ Check drawing lists what a drawing lacks, gives twice or shows badly: holes without a size
  or a place, faces without a dimension, texts over one another, views off the paper, empty fields. A click shows the
  place on its sheet. Also on the command line (`nurbix check part.nbx --drawing`) and for AI assistants.
- **Print a drawing** (Ctrl+P): all sheets or the open one, on a printer of the system, at their scale or made to fit
  another paper.
- **Flat pattern of any bent sheet** (Create ▸ Sheet metal ▸ Flat pattern): of a sheet metal body with the holes cut in it since,
  or of a part read from a STEP file. Holes across a bend are rolled out with it, conical bends too; dimples and
  pockets are marked, not cut. Properties lists the bends; the DXF has layers for bends up and bends down.
- **Solid to sheet metal** (Create menu): draw a housing as a block, choose the face to begin with and the edges to bend,
  on marks in the view or in a list; walls that meet without a bend are cut apart with a gap, bend ends and corners
  get reliefs. The sheet is drawn over the solid while you choose, and follows it afterwards.
- **Sheet metal between two outlines**: hoppers, square-to-round transitions, channels that widen; bent without
  stretching, slit where wanted, following its outlines, and laid flat exactly.
- **Flat patterns take every surface that can be rolled out** (oblique cones and cylinders of imported parts too), and
  **wide bends in several strokes** of the press brake.
- **Walls on the edges of any sheet**: one or several edges picked, each wall with its angle, radius and length, narrower
  than its edge if wanted; the sheet grows by the bend or keeps its size, with reliefs. 180° makes a hem.
- **Bends along a line** across a wall, and **steps** of two bends (jogs); the flat sheet keeps its size.
- **Tabs and slots**: tabs along an edge, and slots in a second part that follow them.
- **Punched forms** in any flat wall of a sheet: dimples, beads, louvers, bridges and collars round a hole, one or a
  grid of them, the sheet as thick over the form as beside it. They are marked in the flat pattern, and the forms
  of parts read from STEP files are told from bends there, too.
- **Sheet metal for AI assistants:** the MCP server makes sheet metal bodies, takes solids and outlines to sheet, adds
  walls, bends, tabs, slots and forms, and lays sheets flat (`sheet_metal`, `sheet_from_solid`, `lofted_sheet`,
  `sheet_step`, `flat_pattern`).
- **A Sheet metal tab** in the ribbon and a submenu under Create.
- **Frames of members in space** (Create ▸ Frames, a tab of the ribbon): beams, tubes, angles, tees, bars and slotted
  aluminium profiles along the lines of any body or the edges of a solid, straight or bent. More than 550 sizes of
  EN and AISC tables with their radii, or a section of your own from a flat face.
- **Joints of any number of members:** mitred or butted corners, members that run through, tubes notched and beams
  coped to the shape of what they meet, crossing braces cut; each joint can be set by itself.
- **Lines to build on:** a frame with bays, levels and braces, a roof truss, or straight lines from point to point,
  their measures driven by parameters.
- **Gusset plates** in the corners of members, flat or round: click one corner, take all like it. Each with its own
  legs, a cut-off corner, in the middle or flush.
- **Caps, plugs and feet with bolt holes** on the ends of members, which can be made shorter for them.
- **Weld beads** along the seams between solids, found by themselves: in one run or in stretches, with their length and
  mass; flush seams and places with no room for a bead are told apart.
- **Cut list** of a frame: count, section, length, end cuts and mass, to copy or to save as CSV, or as a table on the
  drawing with balloons.
- **Cutting plan**: which pieces are sawn from which bar of the stock, for one or several lengths of bars, with the saw
  cut; it tells where no plan takes less.
- **Strength of frames as beams**, each section worked out from its real outline: bending, torsion and shear.
- **Frames for AI assistants**: `frame_lines`, `profiles`, `frame`, `gusset_plates`, `end_plates`, `weld_beads` and
  `cut_list`.
- **Bend tables**: K-factors, allowances or deductions by thickness, radius and angle, typed in or read from a CSV
  file, in place of one K-factor.
- **Bends on drawings**: a flat pattern's bend lines say `UP 90° R2`, or have tags and a table.
- **`nurbix flat`** on the command line writes the flat patterns of a file as DXF.
- **More dimensions where there is room.** On a sheet large enough every dimension and callout is written, not only the
  first eight on a side and twelve on a view. Curves drawn beside a part no longer make its drawing an assembly's
  without dimensions, and the parts list of a sheet has only the parts that are on it.
- **The other position of what moves on drawings:** an open lid or the far end of a stroke, in thin dash and two dots,
  worked out from a hinge, slider or angle mate at another value.
- **Tables on drawings.** The holes of a view in a table with their places, sizes and depths, a tag on each in place of
  the callouts; and a table of revisions, whose last one goes into the title block.
- **More hole and thread sizes.** Holes come in M1.6 to M36 and in inch sizes with their own clearances, counterbores
  and 82° countersinks; tapped ones also in metric fine, UNF and the pipe threads G and NPT. Modify ▸ Thread cuts
  metric fine, UNC and UNF too.
- **The model behind the sketch.** A sketch opens on the face it is drawn on, with the edges of the bodies seen
  through it; corners and edges in its plane catch what is drawn near them.
- **More mates.** A part sits in the middle between two faces (of a slot, a plate, two holes) and stays there when
  either gets wider. A part runs along a path of edges or along a curve, turning with it if you like. A roller, a
  ball or a flat face follows a cam. Two cylinders touch, beside each other or one in the other; a ball lies on a
  face or keeps to an axis. Also for the assistant (`mate`).
- **Mechanisms move by hand.** With Move on, drag a body itself: it goes as its mates let it, and all that hangs on it
  follows, also round closed linkages and through gears. With *Stop at contact* it stops at what it runs into, or
  slides along it.
- **Flexible components.** A cylinder, a hinge or any other sub-assembly can be made *flexible*: what is mated in it
  moves by itself, there only, while its part and every other one of it stay as they are. Mate the rod of a cylinder
  to an arm, drag the arm, and the cylinder follows. Assistants have it as `flexible`.
- **Mirrored components.** Mirror now takes components: bolts, shafts and plates that are their own mirror image are
  used again, a part with a left and a right gets an image that follows it. Nurbix finds out which is which from
  the faces. Assistants use `mirror` for it.
- **Cut through parts** (Assembly): a hole drilled through everything a body goes through, where the parts are put
  together. It is there only, and the part stays whole, or in every one of the part. Any other step can be put on
  one component alone as well (*Change here only*). Assistants have them as `cut_through` and `here_only`.
- **Exploded views in steps.** Assembly ▸ Exploded view takes a model apart one thing after the other: by itself
  (screws the way they are screwed out, the rest along what holds it, each clear of the others) or by dragging what
  you pick, a step for each drag. Play it apart and together, change or reorder the steps, and tick Taken apart on a
  drawing's sheet for an exploded drawing with its parts list and balloons. Also for the assistant (`explode`).
- **Controllers of your own** (CAM ▸ Controllers). Change how programs are written for your machine, text by text: the
  tool change, the beginning and the end, cycles, arcs, decimals, line numbers. A program beside it shows what comes
  out, with the lines of the part you are changing standing out, and is read back to see that the tool still goes the
  same way. They are kept in a library, go with the project, and can be given to others as a file. Also for the
  assistant (`controller`), Python and `nurbix machine`.
- **Lathes of your own.** What lathe programs say at their beginning, at a tool change, where the work is turned round
  or in a thread is changed in CAM ▸ Controllers, too, and a turning job is written for such a lathe.
- **Mill-turn: driven tools in a turning job.** Say that the lathe has them (and a Y axis, if it has one), and the
  suggestion adds what turning leaves: keyways, flats and hexagons, holes across the axis and in the front beside
  it. Mills, drills and taps work from the side at the angles they are needed at, or across the front with the
  spindle turning along. What they cut is checked against the part, the bar and the chuck, shown in the view and
  played move by move, and known in the second clamping. Written for Fanuc and Haas lathes and for your own.
- **Slots and narrow flats**, a new operation for milling too: keyways with an end mill of their width, ramped into or
  entered from their open end.
- **Siemens Sinumerik and Heidenhain TNC** (plain language): programs for both, with their cycles, work offsets and
  leaning tools; such programs can be opened and looked at too.
- **Speeds and feeds by the material.** Say what the part is made of (21 materials, from hardened steel to wood) and
  what the machine can do, and milling and turning jobs run by it: spindle, feeds, and passes no deeper than the tool
  bears. Every operation shows its cutting speed, chip, power and torque, and says what does not suit the tool or the
  motor. The tool library fills in its speeds for a material, and CAM ▸ Cutting data works them out for any tool.
  Also for the assistant (`cutting_data`).
- **Zero found by a touch probe**, as the first operation of a setup: sides, middles and the top of the blank, or
  faces you pick (holes, bosses, grooves, walls), are touched on the machine and the work offset is corrected. The
  program is written with the machine's own cycles for Fanuc and Haas (Renishaw) and Heidenhain, and with plain
  probing moves for LinuxCNC and Siemens. Where the probe would not reach a surface freely, it is refused.
- **Wire cutting** (CAM menu): programs for wire erosion machines. The openings and outlines a wire can cut are found
  by themselves, upright or leaning (drafted walls, cones, a square below and a circle above), each with its start
  hole, its entry and, for the part itself, a tab that holds it until all passes are done. The wire's way is checked
  against the part, shown pass by pass, and written for Fanuc ROBOCUT, Sodick and AccuteX, or for a controller of
  your own. Also for the assistant (`wire_cutting`) and on the command line (`nurbix wire`).
- **Nesting** (CAM menu). The project's plates and bent sheets, laid flat for it, are laid out on the sheets they are
  cut from: close together, turned as you allow, small parts in the holes of large ones, leftovers before whole sheets,
  each thickness and material by itself. Better layouts are looked for as long as you like. Every sheet goes out as DXF
  or SVG or straight to 2D cutting for a program, with a cutting list to print. Also for the assistant (`nest`).
- **2D cutting finishes one part before it begins the next,** which saves most of the way between cuts on a full sheet.
- **Vibration in strength studies.** Three new things a study can look for: the **harmonic response** to loads or a
  shake of the supports over a range of frequencies, with the curve and its worst frequency; the **response in
  time** to a load there at once, a pulse or a table, played or looked at moment by moment; and **random
  vibration** from a table of levels (g²/Hz), with root mean squares and three times those. Assistants ask for
  them through the `strength` tool.
- **Cams and paths in the motion simulation.** What is mated to a path of edges runs along it under motors, weight
  and friction; cams drive their round, pointed and flat followers. The force between cam and follower is drawn over
  time, and a note tells when the follower would lift off and what force it takes to keep it on.
- **Reports of strength studies.** **Report…** writes a study on a page to print or to keep as PDF: the verdict, the
  material, every support and load, all figures and pictures painted by stress, displacement and safety factor. Also
  on the command line (`nurbix strength project.nbx study report.html`) and for the assistant.
- **Lattice fillings.** Modify ▸ Lattice filling… puts a cell repeated over and over in place of a body's inside:
  gyroid, diamond, Schwarz P and lidinoid walls, a honeycomb, or cubic, centred, octet, tetrahedral and foam
  struts, under a skin of its own thickness or without one. The cell is picked by its picture; its thickness or
  the share it fills is set, the one worked out from the other; walls and struts can get thicker toward one side,
  cells longer along an axis; faces clicked in the view stay open, so that powder and resin get out. The lattice
  follows the body it was made from, is measured and weighed like any other, and goes out as STL, 3MF or OBJ. Also
  for the assistant (`lattice`) and in Python (`nurbix.lattice`).
- **Pipes** (Create menu, or the new Piping tab): click the openings of two bodies and the pipe between them is laid
  along the axes, with its elbows, tees, reducers, flanges, gaskets and caps, each by its standard (EN 10220 and
  EN 10253, ASME B36 and B16, flanges PN 10, 16, 40 and Class 150). A flange is known by its bolt holes and gives
  the size. Points to go through are clicked and dragged, branches begin anywhere on the run, and a button finds a
  way round the bodies. Tubes bent from one piece come with a table for the bender. The run follows the bodies it
  joins; its parts list goes to CSV and onto drawings, with balloons. Also for the assistant (`pipes`,
  `pipe_sizes`).
- **Hoses** (Create menu, Piping tab): click the two pipes or threads and the hose between them takes the shape
  a real one would, that of an elastic rod at rest. It is the shortest that is nowhere bent tighter than it may
  be, or one of a given length whose tightest bend is told and marked; it can hang by its weight, and go through
  points and clips. Hydraulic hose by EN 853 with crimped fittings and union nuts, or any hose pushed on and
  clamped; cut length and parts on the list and on drawings. For the assistant: `hose`.
- **Cable harnesses** (Create menu, Piping tab): connectors on bodies, bundles between them through points and
  clips, branching off one another or laid by one button, and the wires from pin to pin, typed, joined connector to
  connector or read from a table. Each wire takes the shortest way: that gives its cut length, resistance and
  weight, and how thick each bundle is and how tightly it may bend. The board drawing spreads it out flat in its
  true length, on paper or in full size, with the tables of wires, pins and parts. For the assistant: `harness`.
- **Freeform bodies.** Create ▸ Freeform… begins a smooth body, a grip, a housing or a mug, as a box, a ball, a
  cylinder, a ring, a sheet or from a body of flat faces, and shapes it by its cage: pick points, edges or faces in
  the view and move, turn or scale them; draw faces out, sink smaller ones into them, join two by a handle, put rings
  of edges in, close holes, make edges sharp. One half can go along with the other. The body is made of few exact
  spline faces that run on into each other without a crease, so shells, holes, rounds, drawings and STEP files work
  on it like on any other, and stay when the cage is pulled again. Also for the assistant (`freeform`, `cage`) and in
  Python (`nurbix.Cage`).
- **The lightest stiff shape (topology optimisation).** A strength study can look for the shape a part should have: give
  the room there is, what holds and loads it and how much may stay, and it finds where the material belongs. It can
  be the same on both sides, or all along an axis to be cut out of a plate, with a thinnest wall. The shape is then
  meshed and checked under the same loads, and can be taken as a body.
- **Bolts and friction in strength studies.** Pick the hole under a bolt's head and it is tightened: the hole at its
  other end and whether it has a nut there are found, size and strength class are chosen from lists, the torque is
  told. The outcome shows what every bolt bears before and after the loads, how near it is to yielding, and how much
  of the friction that holds the joint is used. Bodies that press on each other may now rub.
- **Strength studies tell how far they are** and stop when told to.

### Changed
- Seams where one smooth spline face runs on into the next, with the same curvature, are no longer drawn as edges of
  the body.
- A spline face with a pinched spot is no longer shown with hundreds of thousands of triangles.
- STEP and IGES files leave out bodies of more than 100 000 triangles, and say so: they made files of gigabytes that
  no program could read.

### Fixed
- Threads in IGES files: a face that winds round many times could come out many times too wide.
- What a file held when it was opened is said in Turkish too where that is the language.
- Dimensions, notes and tolerances on the faces of an imported solid hold through its first feature too.
- The render shows an exploded view exploded.
- **The interference check** skipped bodies made of several solids that touch: frames of members, plates and welds.
  It takes each of their solids by itself now.
- A bearing load in a strength study that also pulls along its hole no longer loses that part of it.
- **The tool libraries were not kept on Windows:** saving them failed with "no configuration folder".
- **Lathe programs** turned the coolant off at the first tool change and not on again for the next tools.
- **The stop sign of the players** (motion, milling, turning) was an empty box.
- **Mates that contradict each other** no longer push two bodies on and on across the model: they stay where they are,
  and the conflict is shown as before.
- **Components in components:** a body deleted in one of two alike parts of an open component came back; mates were lost
  in the other copies when bodies of an open component were made a component of their own, and when one was taken
  apart. Mates to deleted parts are no longer kept.
- **Mates go along with the faces they were made on** when a shape changes: a lid stays on a box that gets higher, in
  every component of the part. Before, they kept to the place where the face had been.
- A second mate of one kind to the same body no longer takes the place of the first, so a part can stand with two
  faces against two walls of a corner.
- **Strength analysis:** a count could run over while the inside of a body was told from its outside.
- **Sketches in a narrow window:** the sizes of Fillet, Chamfer, Offset and Pattern could not be typed once the
  ribbon had folded them into a menu: the first click closed it. The folded menus also show their icons now.
- **The assistant's `measure`** gives volume, area and centre from the surfaces themselves, as the program does; on round
  bodies it was a little off.
- **The check for faces running through one another** takes a tenth of a second on a mesh of 50 000 triangles where it
  took ten.
- **Threads on long shafts:** a helix whose turns came out even was drawn as a straight line, so Modify ▸ Thread
  failed or took half a minute for some lengths. A thread cut from both ends of one rod is exact now, too.
- **DXF drawings** left out letters such as ş, ğ or ł; they are all written now. The Hole window is in Turkish
  throughout.
- **Large feature patterns** are cut at once instead of one copy after another: 400 holes take about a second
  where they took minutes. Patterns in existing projects stay as they are.
- **A ring cut through the wall of a tube** left its core on the wrong side of the hole and the cut failed.
- **Small cuts into a barrel-shaped side** could be missed.
- **A project opened by a double click**, or named on the command line, did not get into the list of recent files.
- **Solids with two nearly flat faces side by side** were at times refused as not closed by Cut, Add and other steps.
- **Points that crowd a spline** no longer hide it or take its clicks.
- **Long edges seen in perspective are picked where they are clicked,** and a point measured on one is the point
  under the pointer; it was taken further along the edge.

## 0.1.0-beta.10 (2026-12-31)

From a blank to a finished part, and from a mechanism on the screen to its forces. Machining jobs run over
several setups, with four and five axis milling and turning; mechanisms move under motors, loads and
friction; strength studies tell stress, buckling, heat and fatigue; gears, bearings and other machine
elements come ready to fit. Seven lessons inside the program show the way. Opening, rounding and
hollowing are several times faster, and hollows inside a STEP solid are no longer lost.

### Added
- **A machining job: from the blank to the part, in as many setups as it takes.** CAM ▸ Machining job
  keeps with the project what is machined out of what (a block, a round bar or a drawn casting), what
  holds it, the sides the tool comes from with their zeros, the tools and the operations: facing,
  adaptive roughing, walls and floors, surfaces, drilling, reaming and tapping. Every operation is
  worked out from the material the ones before it left, whatever side they came from, and run on it
  at once: the window says where a tool or its holder would hit the part, the material or a clamp,
  how long it all takes and what is left. It can be watched move by move, and saved as G-code with the
  work turned by hand or by rotary axes (A, B, A + C, B + C), and as a sheet for the machine's
  operator. Suggest operations fills an empty job from the tool library. Also as `nurbix machine` on the command
  line and as the `machining` tool for assistants.
- **Turning.** CAM ▸ Turning makes a shaft or a bush on a lathe from bar, in one or two clampings, the second
  turned end for end: facing, roughing, finishing, grooves, threads, drilling and boring, parting off. The
  axis is found from the part's round faces. Every operation works on what the ones before it left and
  is checked at once against the part, the chuck and what the tool can reach; the material is shown with
  a quarter cut away and can be watched coming off. Suggest the job fills in the bar, the clampings,
  the tools and the operations. G-code for Fanuc, Haas and LinuxCNC, a setup sheet, `nurbix turn` on the
  command line and the `turning` tool for assistants.
- **Four and five axis milling.** In a machining job on a machine with rotary axes the tool may lean while it
  cuts: along faces, upright with only as much lean as its holder needs or square to the surface; along
  walls with its side; round an axis, to rough and finish shafts and cams; and into holes from every
  side in one setup. Tables (A, B, A + C, B + C), a B head over a C table and A + C or B + C heads, with
  how far and how fast each axis turns. The control can keep the tool's tip on its way (`G43.4`, `G234`),
  or the program makes up for the table itself. The tool, its shank and its holder are measured
  against the part and what holds it at every place, and the material is shown and played as it is
  from every side. Checked by simulation only, like all programs.
- **Motion simulation.** Assembly ▸ Motion simulation works out how a mechanism moves over time: hinges and
  sliders driven by motors (a speed, places, formulas, a torque), gravity, loads, brakes, friction,
  damping, springs and the stops of limited mates, with the bodies' own masses. Gears, belts, racks and
  screws hand on their forces to the shafts. The motion is played with the forces in the joints as arrows,
  and speeds, joint forces, motor torque and power are drawn as curves and saved as CSV. Bodies do not
  touch one another in it. Also as `nurbix motion` on the command line and as the `motion` tool for
  assistants.
- **Strength studies.** Analysis ▸ Strength study replaces the FEA window. A project keeps any number of
  studies, each of a solid, a thin wall (as a shell, its middle found by the program) or a welded frame
  (as beams): stress and deflection, natural frequencies, buckling, heat. New are torques, bearing
  loads, sliding supports, supports along one direction, weight, turning, warmth and the stress it
  makes; a material that yields, hardens and stays bent, up to the load the part gives way at; and fatigue:
  how often a load that comes and goes is borne. The outcome is painted on the bent body with the
  largest value marked, and gives the forces of the supports. Materials with their strengths from
  structural steel to plastics. Also as `nurbix strength` on the command line, which fails when a part does
  not bear its loads, and as the `strength` tool for assistants.
- **Gears.** Create ▸ Gears makes two gears that run together with the teeth a cutter would leave: involute
  flanks, true feet, undercut where there is one. Outside gears (straight, helical, herringbone), ring gears,
  racks, bevel gears and worms with their wheels; profile shifts chosen or made to fit a given distance;
  strength of feet and flanks after ISO 6336. They are inserted in mesh and coupled. The teeth are exact
  faces that can be drawn, exported and machined.
- **Machine elements.** Create ▸ Machine element puts ball and roller bearings, keys, retaining rings, dowel pins
  and shaft seals on a picked shaft or into a picked bore: the sizes that fit are offered, the keyway or
  groove is cut, and a bearing's life is told for its load and speed.
- **Tolerance chains.** Analysis ▸ Tolerance chain tells how much the distance between two faces of an assembly
  varies, worst case and likely, finds the parts between them by itself and says which one matters most.
- **Two versions of a part compared face by face.** Analysis ▸ Compare shapes, and Compare in File ▸ Revisions,
  show new, changed and gone faces in colour, with the volume, area and mass before and after. Works on
  imported parts too.
- **Lessons.** Seven short ones on the start card and under Help ▸ Lessons: a plate with holes, rounds and
  second thoughts, an assembly, a drawing, a strength study, a machining job, and a look round a whole
  gear reducer. A card says what to do, the button to press is ringed, and the lesson goes on by itself
  when it is done.
- **A gear reducer among the samples**, 68 parts made in Nurbix from an empty project: helical gears, shafts,
  bearings, seals, keys and screws in a split housing, with its motion simulation, the strength of its
  output shaft, a tolerance chain, three drawing sheets, a milling job and a turning job.
- **Templates.** File ▸ New from template starts with the sheets, title block and tolerances set up, from one of
  four that come with the program or from a project of your own kept with File ▸ Templates. One of them can be
  what every new model starts from.
- **A new start card** with the last projects, the lessons, the samples with their pictures and the templates.
- **Drawings: hidden lines** as is usual, on every view or on none, chosen for each sheet.
- **Tools have a flute length, a stick-out and a holder,** and the library knows taps and reamers.
- **Ring gears:** a gear coupling may be with teeth inside. Assistants can couple mates with the `couple` tool.
- **Assistants have the tools** `gears`, `element`, `tolerance_chain`, `compare`, `fastener` (bolts, screws,
  nuts and washers put into holes) and `look` (colour, material, shown or hidden), and can draw profiles
  with round sides.

### Changed
- **Drawings of turned parts and assemblies say more.** The diameters of a shaft stand across it where no view
  shows them as circles, a section carries the sizes no other view shows, and parts hidden inside an assembly
  get their balloon in a section. Balloons stand round the view without their leaders crossing. Datums
  are put only on faces the part can rest on, and long parts lists fit beside the views.
- **Nothing unsaved is given up without a word.** New, Open, a sample, a template or a lesson ask first
  whether to save the changes.
- **The first size of a model's first sketch scales the whole drawing**, so that it keeps its proportions, and the
  sketch stays in view.
- **Fit shows all of the model, as large as it goes.** It cut off the lower corner of a cube and left flat parts
  small. The first body of an empty model comes into view by itself.
- **The outcome of a strength study is shown without the other bodies**, which hid a shaft in its housing; a
  checkbox shows them again.
- **A strength study works on parts that nothing holds one way when their loads balance that way**, such as a
  shaft in two bearings with a torque in and out. It was refused. A note tells it.
- **Threads and springs have true helical edges** where they had chains of short straight lines, in the
  program and in the STEP and IGES files it writes.
- **The mesh for analysis stands on the part's own faces and edges.** Sharp edges were bevelled a little,
  which doubled the stress shown beside some of them. Elements follow curves and thin walls and grow
  inwards, so that there are fewer of them for the same exactness.
- **Analysis is much faster** on large parts and on elements of very different sizes. A fan with 268,000
  nodes is solved in 14 s instead of 159.
- **Toolpaths are worked out on the part as finely as it is cut**, not on the triangles it is shown with, and
  paths along walls keep exactly their distance: sharp corners were rounded by up to a tenth of a
  millimetre, more on large parts.
- **3-axis finishing no longer goes up and down at the end of every line or level** where the next one
  begins close by: it goes on over the part. A bowl 41 mm wide is finished with one plunge.
- **The simulation makes a whole move at once** instead of step by step: a job is checked several times
  faster, and what a move cuts is exact to the cell.
- **Opening, rounding, bevelling and hollowing are faster.** Reading a file and measuring what is in
  it takes 1.7 s instead of 9.0 for a buggy's front suspension, 1.5 s instead of 4.5 for a cast
  housing and 1.2 s instead of 2.3 for an industrial robot; rounding the edges of the NIST test part
  FTC-10 one after another takes 1.7 s instead of 6.2, and hollowing CTC-04 0.7 s instead of 1.2.
  Faces that a step leaves as they were are not meshed again each time the result is checked or
  shown, the points a B-spline edge is searched by are worked out once for all threads, and welding,
  the check whether a body is closed and the question whether a point is on a face look at far fewer
  places. The results are the same.
- **All edges of a lever and of a shaft with a flat are bevelled in one step.** Where a bevelled
  outline runs past a hollow upright edge that is bevelled too, it goes on over what fills that edge;
  a corner lifted off by such a fill is no longer taken for one that was left sharp. Bevels round a
  keyway come out alike in all four of its corners, without the splinters one of them had, and many
  edges of both kinds at once take about a third of the time.
- **More imported parts are hollowed with a face open.** The rounded foot of a ramp that runs out in
  a point on the open face, engraved letters with one stroke close beside another, an outline whose
  lines and arcs meet at a hair's angle, and the round mouth of a hole that comes in two halves no
  longer stop it. Of the six largest flat faces of each NIST test file, ten more can be opened at a wall
  of 1 % of the part's size.
- **A corner where edges of both kinds meet is rounded at once.** Where a block stands on a plate level with its
  side, or a rib meets a bracket, an edge that stands out and two hollow ones come together; with all edges
  picked, each of the three waited for the others and the step was refused. The hollow rounds now run
  round the foot of the third, as a ball rolls there.
- **Many edges in one step come out faster and more often.** The check of the result looks at far fewer
  places, a step is not made again another way where its result is sound, and it no longer matters which
  edge of a chain was picked first. A round may run up to a face that another round of the same step cuts back.
- **Joining, cutting and crossing large bodies is faster**, and where the exact way finds no answer the triangles
  are cut along their crossing instead of being split over and over: such results are closed far more often.
  A cut that runs over the last bit of a round before its edge is found.
- **Hollowing a large imported part takes a second or two** where it took up to half a minute: the way that
  suits parts out of files is tried first, and what cannot come to an end is given up early.
- **The Python module measures exactly**: volume, area, centre and the areas of faces come from the faces
  themselves, not from triangles. Several edges are rounded or bevelled in one call, and STEP files are
  repaired on reading as the program does.

### Fixed
- **Voids inside a solid are read from STEP and written as voids.** A closed box with a hollow inside came in
  as a full one, without a word: its volume and mass were too large. Balls loose in a bearing's race
  come in whole. Written, such parts are one solid with its voids for other programs too.
- **Hyperbolas and parabolas in STEP and BREP files are read exactly**: a cone or a hexagon head cut along
  its axis. Those edges were left out or came in as short straight lines, and the part was open.
- **More STEP files come in closed.** An edge that ends where its closed curve begins goes the way the file says,
  and faces whose outline runs the wrong way round are turned, with a note.
- **The tip of a drilled hole is written to STEP so that other programs find the face.** They read the part as broken.
- **The interference check is quick and right for parts that fit exactly.** A shaft in a bearing of its own size
  was told to overlap, for the flats of the triangles they are shown with; now the round faces themselves
  decide. Gears in mesh are checked in a moment instead of a minute.
- **Strength studies follow round walls exactly.** The elements stood on the flat triangles a round face is
  drawn with; the highest stress in a thick tube under pressure came out 2 % too high, now 0.3 %.
- **What is fixed on a shaft turns with it in the motion simulation:** a mate with no way to go is no joint.
- **The mouth of a hole in a round wall is rounded and bevelled in imported parts too.** Many programs
  write such an edge as one closed curve. It was taken for a point: the step said it was done and
  changed nothing, and an IGES file left the hole's outline out. A step that leaves a picked edge as
  it was is now refused.
- **A fine mesh of a bevelled shaft is closed.** At some finenesses, where the border of a face ran a
  hair past a corner and came back, a strip of triangles along it was left out, and an STL file or a
  check that fine found the body open.
- **Two blind holes of the same size on one axis, drilled from both sides, are two holes** in drawings and to a
  drill; they were taken for one going through.
- **A hole beside a wall is told as open to the drill only where the drill's edge passes too**, not its axis alone.
- **A screw in its tapped hole, and a nut on its bolt, are no longer told as overlapping.**
- **Adaptive roughing of a deep housing comes to an end.** Where every way on would have cut too much it went
  back and forth for ever.
- **A bearing load on a part of a round face, and a torque on a face that does not go all the way round,** act
  with the whole force or torque given.
- **A body that touches itself along an edge is told as closed**, as it bounds a volume.

## 0.1.0-beta.9 (2026-12-29)

Rounding, bevelling and hollowing hold up on far more parts. All edges of most common parts are
rounded or bevelled in one step; blades, bosses and keys are rounded at the foot on many more
surfaces; rounds may use up a whole face; and more imported solids are hollowed with exact faces and
even walls, with a face open too. More of what cannot be made right is refused, where it came out
with splinters or gaps.

### Added
- **Curvature-continuous rounds larger than the rounded corners they run past.** They were refused
  where an arc's round was made; they now end in a point there and meet above it, as those do.
- **A body that is there in triangles only says so, and why.** Where a joined, cut or crossed body
  could not be made with exact faces, its triangles stood in without a word. The reason is now told
  in the status line, in the model tree and in the properties, and to tools that drive the program;
  a feature on top that fails for it tells it too.
- **A cut that would leave a wall of no thickness is told as that**: a hole that comes right up to a
  side, a cylinder as wide as its block. It was "could not rebuild the result boundary".

### Changed
- **All edges of a part rounded in one step, on more parts.** Thirty common parts (brackets, a
  flange, shafts, a pulley, a link, a lever, boxes with ribs and bosses) were rounded and bevelled
  whole, by their outer and inner edges and by pairs. Edges the part is hollow in are now filled
  first and the others run on round what fills them: every edge of a bracket with a gusset is
  rounded in about a second, without the spurs that stood in its inner corners. A round along an arc
  and one along the straight edge at its end meet in the line their surfaces cross in.
- **The feet of steps, bars and arms that run round corners.** Where a bar runs into a round eye
  (the arm of a lever, the web of a link) all the edges between them are rounded or bevelled at
  once: over the top first, then up the sides. So is a step that goes round the upright edge of
  another. All edges of a block with two steps and of a link are bevelled in one step now, and those
  of a shaft with a keyway at more sizes; they were refused.
- **The foot of a boss or a blade is rounded all round its corners, whatever it stands on.** The
  rounds of its sides now go on past the corner and meet there in a clean mitre, one face for each
  edge: twisted blades on a plate, rectangular bosses and keys on a round shaft, blades that reach
  over the rim of a hub. So far only flat sides on a flat face came out like that; a boss on a shaft
  got twenty small faces, twisted blades with corners were refused.
- **Blades with a round nose and a sharp tail are rounded at the foot.** A turbine or fan blade,
  twisted or not, on a plate, a shaft or a cone: its round runs on from side to side round the nose
  and meets itself in a mitre at the tail, one face for each edge. Twisted ones were refused so far;
  straight ones on a shaft or a cone took long and came out with edges up to a hundredth of a
  millimetre off their faces, on the cone not closed. Blades with round ends are rounded across the
  rim of a hub too, and blades with corners across a rim where the hub turns by as little as
  eighteen degrees.
- **Rounds and bevels that use up a whole face.** Both rims of a wall rounded by half its thickness,
  a step as high as the rounds at its foot and its top, a slot's floor or a key's top rounded by half
  its width, a post that comes to a point: the rounds now meet in one edge and the face between them
  is gone, whichever comes first, also where a wall is that thin along one stretch only. The floor
  of a slot and the top of a key were refused; a wall came out open along its top where its corners
  were round, and with a spike in each corner where they were sharp and its rims were rounded one
  after the other.
- **Imported parts are hollowed exactly with a face open too.** Below an open face that goes on
  smoothly in the round beside it the walls now end square at the opening, also where such rounds
  meet at a corner, where a rounded edge runs along the opening, or where a bead goes round it.
  With each of their six largest flat faces open in turn, and walls of half a percent of their
  size, the NIST test parts gave 24 exact shells and now give 88, of the 108 with room for the wall.
- **More imported parts are hollowed with even walls where the wall is thicker than their rounds.**
  A round given in free form that turns about a corner of a post comes together in the wall, but
  only nearly in a point; the faces beside it now meet there. So do strips that the wall uses up
  exactly, and edges that lie almost one on the other. On the NIST test parts 31 shells that were
  refused, or came out in triangles, are now made with exact faces (180 of them, at eight walls).
- **Free-form rounds that a wall all but uses up** (a blade's foot of radius 1 at a wall of 0.95)
  no longer keep a solid from being hollowed exactly, nor do walls hardly thicker than the gaps
  between a file's own faces. Ventilator, closed, has exact faces all through at every wall tried
  from 0.04 to 1.6 mm; it was refused at 0.05 mm and between 0.75 and 0.95 mm.
- **Solids with curvature-continuous rounds are hollowed with even walls and exact faces** also
  where the rounds run past corners narrower than they are, and where they are only a little larger
  than the wall is thick: such a round bends more tightly in its middle than the wall allows, and
  the cavity now has an edge there. Many of these came out with uneven walls or were refused.
- **Slopes and low pads at an opening.** A side that slopes away from the open
  face keeps its wall up to the opening past a round between the two that is smaller than the wall;
  a pad on the open face lower than the wall is thick ends its wall square below the opening. Both
  were refused or came out in triangles.
- **An opening is made straight in the open face**, without cutting the whole solid with its
  cavity. Ventilator with its hub open, walls 0.23 mm thick, now has exact faces all through.
- **The sides of a drafted extrusion are planes and cones**, and those of a scaled one planes; they
  were free-form faces of the same shape. They are exported to STEP as what they are, and rounds
  along them are true cylinders and rings.

### Fixed
- **Small ledges and splinters where a hollow edge is rounded together with a rim at its end.** The
  rim now runs on round what fills the hollow edge in, and where only that one rim was picked its
  round ends there in one flat cap; it had left strips a tenth of the size wide. Where a round ends
  under a slope (the side of a dovetail) it goes on as far as the slope's plane, and no longer stops
  short of it in a step. What cannot be made without such strips is refused.
- **A bevel that would turn over is refused.** Where two faces lie almost in one plane at the edge
  and one of them curves the other way (the round end of a tab), a wide bevel cut into the solid
  where it should have filled in, or left a loose lid on its top. A smaller one is made as before.
- **A round or a bevel that just reaches past the foot of a boss close by** no longer gives a solid
  whose borders cross there, by less than the mesh shows.
- **Filling in one hollow edge no longer parts the faces and edges it ends on**: its flat ends are
  one with the faces they lie in. The foot of a lever's arm rounded at one corner gave three new
  faces and now gives one.
- **All edges picked, with the lines in them that only part a flat side in pieces** (as a joined
  body has them): these no longer change what the rounds and bevels of the others come to. A bevel
  could end in a sharp point at such a line.
- **A drill or a cylinder that comes up to a rounded corner along its border** (a hole as wide as
  the corner's own rounding, say) cuts exact faces. The result was left with borders of short
  straight pieces.
- **Shelling with the floor of a recess open** opens it also where the recess is shallower than the
  wall is thick. The floor stayed closed from inside, and the shell was told to have uneven walls.
- **The same part gives the same round however it is given.** An edge whose flat side goes on in
  another piece of the same plane (as a union of blocks leaves it) was rounded or bevelled right
  through the next step; it ends where the edge does. A part with such sides in one piece, or
  turned at a slant, now comes out alike.
- **Several rounds or bevels at a corner where one fills in and another takes off** are checked more
  closely. A fill left hanging over a cut, or ended in a step, a corner that stayed sharp, and a
  round that ran on into an edge nobody had picked were let through now and then; they are now made
  in an order that comes out right, or refused.
- Two edges that leave a corner of a face side by side are drawn without crossing each other.
- The nearest place on a free-form face is also found from a point about three of its radii away.
  The search went to and fro over it there and could stop short.
- A sliver of a face no wider than one chord, and a corner where one edge ends a hair past the
  next, are drawn and exported without a gap.

## 0.1.0-beta.8 (2026-12-26)

Meshes come back as solids, and rounding, bevelling and hollowing hold up on far more shapes. An STL
or OBJ becomes the part it was made from, with true cylinders, cones, balls and rings; assemblies of
Parasolid, JT and Rhino files open as components; the isometric view of a drawing takes dimensions;
own features go on curved faces; and the messages of what went wrong are all there in Turkish.

### Added
- **Dimensions on the isometric view.** Edges, corners and circles are dimensioned there as on the
  other views. The value is the true length, diameter or angle, drawn in the plane of the model it
  lies in.
- **Holes and faces given in free form are known for what they are.** Some systems write every
  cylinder, plane and arc of a STEP file as a B-spline. Such a hole now has a diameter and an axis:
  it is called out on drawings, dimensioned, toleranced and mated like any other. Faces turned
  about an axis with any outline take roundness, runout, position and coaxiality.
- **Own features go on curved faces too**: a standoff on a pipe, a keyhole in a dome. They stand
  square to the face at the point clicked and reach down to it all round.
- **Rounds and bevels larger than the rounded corners they run past.** A 3 mm round or bevel along
  the top of a plate whose corners are rounded by 2 mm was refused. The corner's piece now ends in a
  point, and above it the sides' pieces meet in an exact mitre. So too for the rim and the floor of
  a pocket and the foot of a boss, with slanted walls, and between lines and arcs. Such parts are
  hollowed with exact walls.
- **A flat face between round walls can be moved**: the end of a shaft, the top of a plate with
  round corners, the floor of a slot. Only faces between flat walls could be until now.
- **Assemblies from Parasolid, JT and Rhino files open as components**, nested as in the file, like
  those of STEP files. A screw that is there thirty times is one part with thirty places: change
  one and all change, and the STEP file written from it has the shape once. Blocks of Rhino files,
  which were left out, are read, mirrored, scaled and nested ones too.

### Changed
- **Mesh to solid finds the part behind the mesh.** Planes, cylinders, cones, balls and rings come
  back from an STL, OBJ, 3MF or JT mesh as exact faces far more often, however coarse or fine it is:
  rounds, chamfers, countersinks, bent tubes and faces cut into pieces by others. They meet in true
  circles, lines and curves instead of polylines, so a hole read from an STL can be rounded or
  measured like one drawn here. On our 187 test parts, meshed and turned back, 96 % of the curved
  area comes back as the surface it was, against 73 % before, and every one of them closes.
- A free-form region of a mesh becomes one face instead of hundreds of flat ones, and drilling or
  joining such a solid away from that face keeps all its other faces exact.

### Fixed
- **Outlines with sharp corners among rounded ones are rounded whole.** Rounding or bevelling the
  top of a plate with one sharp corner and three rounded ones, of a D, a lens or a keyhole, or the
  rim, the floor or the foot of a pocket or a boss of such a shape, left the sharp corners open or
  with a burr, took seconds, or was refused. The pieces now meet in an exact mitre in every corner,
  whatever lines and arcs run into it. Where two arcs bend away from each other before they could
  meet, the round goes on straight to the mitre.
- The rim of a dimple is rounded where a hole or another cut stands too close to it for the rim to
  be edited alone.
- A round or bevel along a narrow neck, where its two sides would cross each other, is refused as
  too large.
- **Every edge at once, also where corners and arcs mix.** Picking all edges of a plate, a pocket or
  a boss with straight, rounded, inner and outer corners gives exact cylinders, quarter rings and
  balls in one step. Before, some came out with sharp mitres where a ball belongs, with a corner
  left unfilled (an L-shaped pocket with all its edges picked), or not at all.
- **A ball too big for a short edge or a narrow face rounds over it.** Rounding all edges of a solid
  with a small bevel, a cut corner or a short edge left sharp creases there. The round now goes from
  one large face to the next, as a rolling ball does.
- Two rounds that meet at a corner of slanted walls are joined exactly where one of them ends first.
  Most such picks were refused before.
- A round that another one had cut short is carried on to the end of its edge.
- **Several edges at once are checked against each edge alone.** Where rounds or bevels picked
  together ran over each other, the result sometimes kept a gap or a small step between them, or
  lost material no ball reaches. Such a result is now tried in another order, and refused with a
  reason of its own if none is right.
- **Bevels round an inner corner.** Bevelling all edges of an L- or cross-shaped plate was refused
  at some sizes, and at others left a small post standing in the inner corners. The bevel along the
  rim now goes on round what fills them, up to sizes that leave hardly anything of a side.
- All edges of a D or a keyhole are bevelled in one step at every size that fits.
- **Spindles and apples.** An arc turned about an axis through its two ends came out inside out, or
  as the wrong part of its ring, where its centre lies beyond the axis (an olive, a rugby ball), and
  the cut faces of a half disc turned by less than a full turn looked inwards. Such solids are now
  right, and cut, drilled and joined exactly.
- STEP files with a torus that runs through its own axis (`DEGENERATE_TOROIDAL_SURFACE`) are read,
  and such faces are written that way.
- **Parts with thin slanted holes can be cut and joined.** The wall of a thin hole that meets a bore
  or a face at a slant was often left with a gap in the triangles booleans fall back on, and the
  next step was refused.
- A round along the rim of a slanted hole that is too large for its sharp end, where it would fold
  back over itself, is refused as too large. Before, a wrong face came out, or the step after it
  failed.
- The borders of rounds lie on their faces also where a round runs over a notch in the rim or ends
  in a slanted wall: they were up to a tenth of a millimetre off there.
- **Outlines with rounded corners can be extruded with a draft.** Where a line runs on smoothly in
  an arc the two often miss each other by rounding when the outline is moved in or out, and the
  step gave nothing.
- A round made by a boolean whose border runs beside its faces by more than 0.4 % of its radius is
  made another way or refused; up to 2 % was let through.
- The triangles booleans fall back on follow a round that runs from mitre to mitre. They cut
  straight across it, which left gaps at the mitres.
- **More real parts are hollowed with even walls.** Of the solids of the NIST test parts and of a fan
  of free-form blades, eight came out with a wall uneven somewhere at 0.2 % of their size, now one.
  What stood in the way: corner patches that only come close to a ball or a ring and lean a third of
  a degree along their borders; such patches with a side that is a single point; borders that are
  ellipses, or that come in several pieces; two halves of a bent pipe; and holes that leave a sliver
  of an edge beside a corner. Most of these shells are made several times faster too.
- A B-spline patch with a pointed side faces the right way at that point too: moved outwards or
  inwards, its tip was off by up to the distance it was moved.
- Below an edge that a file gives a little off its own faces, a shell's edge could run to and fro
  over itself. It now goes straight on, on both faces.
- An outline that runs back over itself no longer sends the triangulation round for ever.
- **No outline of a sketch is left out in silence.** Extruding with a draft, revolving, shelling,
  lofting and the like made what they could of a sketch with several outlines and said nothing of
  the rest: a small one that comes to a point under the draft was just missing. The sketch now stays
  open and says so; a body of an older project that was made so tells it too, instead of being
  shown without them.
- **What goes wrong is said in Turkish too.** In the Turkish interface some 260 messages of the
  kernel, the sketcher, the expressions, the analyses and the file readers still came out in
  English; a few came out as bare code words ("TooCostly") in either language and are sentences now.

## 0.1.0-beta.7 (2026-12-25)

Rounding and hollowing reach further. Many edges, or all of a solid, are rounded in one step, with
curvature-continuous borders if you like; what is rounded one step after another meets cleanly in
any order; and real parts from other programs, with twisted blades, drilled holes and engraved
letters, are hollowed with exact faces. The Python module comes ready-made for the first time.

### Added
- **Fillet and chamfer several edges in one step.** While the tool is open, every edge clicked
  joins it, and a second click takes it out; started on a picked face it takes all the face's
  edges. The rims of pockets and the feet of bosses meet in clean mitres in their corners, at any
  angle.
- **Curvature-continuous fillets (G2).** Tick *Curvature continuous* in the Fillet tool, or later
  in Properties, and the faces' curvature runs on into the round instead of jumping at its border,
  so reflections and zebra stripes cross it without a kink. The borders stay where the arc of that
  radius has them, and corners in which three rounds meet, pockets, bosses and whole boxes are made
  with them. The assistant's and the Python module's `fillet` take `smooth`.
- **A body's position and rotation can go by the parameters.** Right-click a value under Placement
  in Properties and give it an expression, as for a size. The bodies joined to it go along, in every
  configuration and member of a part family; the assistant's `parameters` tool does the same.
- **Help ▸ Report a problem…** can open the bug form on GitHub, filled in with the report. Nothing
  is sent before you press the button there.
- The Python module now comes ready-made with every release: a wheel for Linux,
  Windows and macOS, for Python 3.9 and later.
- A page on how to report a security problem in private (`SECURITY.md`).

### Fixed
- **Shells of free-form parts are exact.** A fan wheel read from a STEP file, thirteen twisted
  blades on a hub with all their small transition faces, came out with an inside of triangles whose
  wall was half as thick as asked for in some places and several times as thick in others. Its
  inside is now made of the moved faces themselves, for walls up to 0.6 mm on that wheel, 80 mm
  across. A wall that could not be made even is told as such for large parts and free-form ones
  too.
- **So are shells of machined parts with engraved letters.** On most of the public test parts of
  NIST, plates and castings with drilled holes, rounds and letters cut in less deep than the wall
  is thick, a thin wall came out as triangles that were off here and there, or not at all. Their
  insides are made of exact faces now, and in a fraction of the time.
- The pointed end of a drilled hole was taken for a wall that is off: a right shell was thrown away
  for a worse one, and told as uneven. Deviation and the smallest gap between bodies measured past
  the tip of a cone to its rim instead of to the tip.
- **The corners inside a shell are where its walls meet.** Where a shell's inside has to be told out
  of a grid, as beside pockets that touch a drilled hole, its corners could lie up to half a grid
  cell off, and a flat inner face drawn through such a corner leaned over the whole wall. Its
  exact faces also run past more of the places where only triangles will do.
- **The size of a part counts what bulges out past its edges.** The box round a cone or a ball had
  no height, and that round domes, rings and free-form skins could be up to a third too small.
  Size limits in the design rules, the Python module's overlap check and the safe height of its
  drilling programs went by it, and the shells of some such solids were refused. Sizes shown and
  told to the assistant are those of the faces now, not of the triangles they are drawn by, which
  end a few hundredths of a millimetre short on a round.
- A closed shell could be shown, and exported as a mesh, with two triangles missing beside a
  strip of an open face as thin as a hair.
- Deviation could tell a place right beside a sharp edge of a free-form face to be on the wrong
  side of it.
- Reading a few files could stop with an error while a face that runs all the way round was cut
  into triangles.
- The fields of the Parameters window were too narrow to read an expression in.
- Where the rims of a pocket meet in its corner, the second rounded edge tapered off to a point
  instead of meeting the first one, and a second chamfer ran on through the wall behind the corner.
- A hole over a rounded rim, breaking through the wall below it, kept a seam along its bore, and
  its own rim could not be rounded afterwards.
- A hole that leaves only a crumb of a face's corner standing, or cuts across it by a hair, fell
  back to a mesh or was refused: the short cut there was not found.
- A deep through hole could stop short of coming out exact because its drill was far longer than
  the part.
- Two bores of nearly the same size that cross, or a ball with several flats or dents close to each
  other, were refused or left as a mesh.

### Changed
- All the edges of a solid rounded in one step are made in one go, straight on its faces and
  without booleans: boxes, prisms, pockets, bosses and steps come out exact to the last corner,
  hollow corners included. Corners that are not square had small tongues left over, and an L-shaped
  block was refused.
- Edges of one corner that are rounded or chamfered one after another meet as if they had been
  made in the other order, at any angle and with any sizes, sharp corners and hollow ones: the
  later one goes on exactly through what the earlier one has cut its edge short by. A chamfer made
  after a round left a lip and a small ledge there, and rounds left narrow extra faces. An edge
  that runs on into the round at the foot of a block ends flat where the round begins.
- A round or chamfer whose border came out beside its faces is tried again with another
  clearance, and refused where that is more than a fiftieth of its size. Some on imported parts
  were off by a tenth.
- One feature after another on the same solid goes further before anything is refused or falls back
  to a mesh. Rounds and chamfers run on over earlier rounds and past corners, on twisted and
  free-form blocks too, and the rims of slanting and free-form holes are rounded and bevelled with
  exact borders at larger sizes. Cuts that do not close up at the first try are made again more
  finely before the mesh takes over.
- A round or chamfer too large for its faces is refused in seconds where it took up to half a
  minute, and the message says so more often instead of speaking of a failed cut.
- How often a cut, round or chamfer is tried again goes by the size of the work and no longer by
  the clock, so a model comes out the same on a slow or busy computer as on a fast one.

## 0.1.0-beta.6 (2026-12-24)

A second release for the kernel, for solids that are rounded before they are hollowed. Rounds and
chamfers are true cylinders, tori, planes and cones wherever they can be, and follow the rolling
ball exactly where they cannot; shells take all of them along, exactly and mostly in a second or
two; and a shell whose wall is off somewhere is never handed over without a word.

### Changed
- Rounds and chamfers along a chain of lines and arcs are made of true cylinders and tori, planes
  and cones, wherever the chain ends: at a slanted or curved face, or where a face goes on round
  the end (the foot of a tower on a slab). They were spline surfaces there, up to a ten-thousandth
  of a millimetre off. Their borders with the faces at the ends follow both faces all the way.
- So are those along an arc that ends where more than three faces meet, or at a wall that stops
  short of the round. Shells of such solids are exact and take about a second; they took up to half
  a minute, or were refused.
- The other rounds and chamfers along a chain (between curved faces, or tapering off to a point)
  are surfaces through the true arcs of the rolling ball, and their edges are smooth curves on
  both faces to a millionth of the part's size. The edges were chains of short straight pieces.
- Solids with a round between two curved faces (where a boss runs into a cone, or a hole into a
  dimple) are hollowed exactly too: the round moves in with its neighbours. This took up to half a
  minute and was refused or, at times, slightly wrong. Some of these solids, such as those
  whose round would fold over itself as it moves in, still go the slow way.
- Shells keep an even wall in more corners: where a round along a foot stops half way at a step,
  and where the border between a round and a flat face runs askew into a third wall.
- What fills a corner of a shell out can end square where no face's own wall ends it: where a round
  begins behind a third wall, and beside an open floor that meets a rounded wall. These shells are
  exact now; they took the slow way, up to a quarter of a minute, and could be too thick there.
- Where the sharp inner corners of a shell leave no single answer (several walls and rounds that
  meet at a slant in one corner), its inner corners are rounded by the thickness of the wall
  instead. Such shells are exact now; they took up to half a minute, were refused, or had a wall
  that was off.
- Solids whose faces all go on smoothly in one another at a corner (two holes that run into each
  other, their ridge and their rims rounded) are hollowed exactly, in a second or two. They took up
  to half a minute.
- A chamfer along a chain that runs out in the tip of a face, as at the root of a turbine blade,
  keeps its width as long as it can and tapers off there, across the seams between the faces too.
  It was refused. One that is too wide for the tip is refused as too large, not because of the
  faces.
- Solids with many rounds between curved faces are hollowed exactly as well (up to forty such
  rounds; it was six), in a third of the time: a plate with nine pairs of holes that run into each
  other, all rounded, in nine seconds.
- Two features whose walls just touch, the web between them exactly twice as thick as the wall,
  no longer send a shell the slow way. In a survey of 720 solids with up to two chains
  rounded, 693 are hollowed exactly; where the wall of one of the others is off, Nurbix says so.
- Work on free-form surfaces takes less time: the nearest point of a surface is found without
  looking over all of it.
- When no exact shell can be made and the wall of the one that is made is found to be off in some
  corner, Nurbix says so, in the window and over MCP.

### Fixed
- The nearest point of a slanted swept face was up to a thousandth of a millimetre off, and with it
  the rounds, chamfers and cuts along such a face.
- Where a round along a chain passes from one face to the next, it was up to a few thousandths of a
  millimetre off its place.
- A round or chamfer along a full circle as large as the step it stands at (the foot of a boss 3 mm
  high rounded by 3 mm) takes the whole wall and ends at the edge beyond it, exactly. It was cut by
  triangles.
- Rounds and chamfers along curved edges kept their size only at some places along the edge: between
  them they could be off by a hundredth of the size, and by a tenth where the edge turns sharply.
  They are now worked out on the edge itself (not on a polygon close to it), at up to ten times as
  many places where that is what it takes.
- A round or chamfer along an arc that ends at a wall that stops short of it, or runs into one,
  cut a small step into the solid past that wall.
- The end of a chamfer along an arc that runs into a slanted face lay up to a thousandth of a
  millimetre off.
- Shells of rounded solids with an open face that goes on smoothly in a round: where the round ends
  at another wall or at a step they were refused, left as triangles or, at times, wrong, after up to
  a minute. Nearly all of them are exact now and take about a second.
- The round at the foot of a boss beside a pocket ended in an edge of no thickness hanging over the
  pocket. It ends at the pocket's walls.

## 0.1.0-beta.5 (2026-12-23)

A release for the kernel. Shells are exact for almost everything made of flat and round faces,
rounded solids too, and most take about a second; rounds and chamfers are made at more edges,
checked after they are made, and refused rather than wrong; booleans that have to go through
triangles follow the true faces. Several operations that could give a wrong solid without a word are mended.

### Changed
- Shells are worked out in a new way, all faces of the inner side at once, and come out exact for
  almost everything made of flat, cylindrical, conical and spherical faces: features that cut or
  run into each other, walls that pass within a tenth of a millimetre of each other or stand
  closer than twice the wall, corners that are cut away and come back as the walls are moved,
  and openings beside other features or in half of a floor. In a survey of 2,400 solids thrown
  together by chance (4,220 shells) none is refused and 3 are left with faces of triangles; in
  0.1.0-beta.4 it was 31 of the first 600 solids' shells.
- Solids with rounded edges are hollowed in that way as well: a box rounded all over, a can or a
  box with a round rim, pockets and bosses with rounds, closed or open at a face the rounds run
  into. A round larger than the wall goes on inside, smaller by the wall; of one no larger than
  the wall nothing is left inside, and the wall goes straight up to the opening. Before, many of
  these took over 20 seconds or came out as triangles; most take about a second now, a rounded
  box a fifth of one. (Where an edge is only partly rounded, or the round itself is left as
  triangles, a shell can still be slow.)
- Every exact shell of flat, cylindrical, conical, spherical and torus faces has its walls and
  its opening measured before it is handed on. One with a wall too thin, too thick or missing, or
  an opening too narrow, is dropped, and the next way of making it is tried.
- They are quicker, too: solids that took up to a minute take about a second, and a plate with 30
  blind holes a fraction of a second instead of four or five.
- Rounds and chamfers beside other features: a box or a pocket with rounded corners takes a round
  (or a chamfer) of the same size along its rim or floor, with balls (cone tips) in the corners;
  an edge that ends at a boss, a cone or a dimple is closed on that very face; an arc or a line
  that earlier features left in pieces is rounded as the one edge it is. Most of what
  does not fit is refused at once, where it could take half a minute.
- A round along a straight edge that ends at a curved or slanted face is a true cylinder (a
  chamfer a true plane) up to that very face, in STEP files too; shells of such solids are exact.
- A chamfer along edges that run smoothly into one another between curved faces (the rim of a
  block with a bulging top and round corners, say) is made in one piece, as a round is. Where one
  of the faces runs out in a point, or the edge goes on between other faces, it tapers off if it
  cannot stay as wide to the end.
- Imported parts whose faces lie a little off their own edges, up to a hundredth of a millimetre
  or so, take rounds and chamfers: of the edges of a fan housing 118 of 144 tries succeed instead
  of 82, and all 200 on the NIST test part CTC-01 instead of 180. (Where faces and edges lie
  apart by a tenth of the round's size, as some engraved letters do, the round can be off by as
  much.)
- What cannot be rounded is told sooner in most cases.
- A corner with one convex and two concave edges (the foot of a tower standing on a slab) is
  rounded in one piece, and at once.
- Unions, cuts and intersections that have to go through triangles come out nearly as true as the
  others: corners are put where their faces cross, edges the cut did not come near are kept as
  they were, and the rest follow their two faces to about a millionth of the solid's size. Before,
  they followed the triangles' chords, a tenth of a millimetre off in a part half a metre long.

### Fixed
- Rounds and chamfers that came out closed but wrong: a fill hanging over a hole or a pocket
  beside the edge, a cut going on into a boss, a round ending in the air short of a slanted wall,
  a round along edges between which a face curves away (beside an earlier round, or in a dimple)
  made as if it were flat, and the rim of a boss rounded across a cut in its side. They are made
  right now or refused. The survey rounds solids thrown together by chance, some with an earlier
  round, and asks at 1,500 places by each edge whether a ball of that radius would have changed
  them (for chamfers, whether their section would). 18 of 1,800 rounds did not pass before; now
  two do not, each at a single place, where the round is cut off at the edge's end.
- Unions and cuts through triangles lost a whole ball or ring that the other solid did not touch:
  a solid apart from the other, or a round hollow inside one.
- A chamfer along a chain of edges that left a thin flap at the joint of two of its cuts (NIST test
  parts FTC-06 and STC-06).
- A cut along a chain of edges that was left out for most of the way, in a solid that closed all
  the same (found on the NIST test part STC-06). Every such cut is now checked along the edge.
- Shells of some solids, most of them with a ball cut out of them, whose inner walls ran through
  each other: too thin or too thick in places, though closed. The survey now compares the
  cavities, of closed and of open shells, with their volume worked out on its own, and asks at
  some thousands of places under the faces whether there is wall where there should be.
- Side panels whose contents ran off to the right, some of them with a choice or a button out of
  reach: Stock simulation (its Close button), Draft faces (the pull along Z), Relief from image,
  FEA and the detail views of a drawing. The pre-release checks now measure every panel.
- Unions, cuts and intersections that fell back on triangles: where a face of one solid lies on a
  round rim of the other, where walls pass very close to each other without meeting, where two
  faces of one solid lie on one plane but face opposite ways, where round faces meet in an arc
  of more than half a turn, where a ball is cut into two caps, where a cut goes through the tip
  of a cone, and where a cone's tip is left standing over a hole through it.

## 0.1.0-beta.4 (2026-12-23)

The largest release so far. Bodies, sketches and drawings follow what they are made from;
assemblies are built of components used many times, with closed mechanisms; curves and surfaces
come up to G3; drawings have many sheets, and tolerances given in 3D go out to STEP. New too:
families of parts, rules and features of your own, and chamfers at far more edges.

### Added
- Bodies made from other bodies follow them: mirror images, offset surfaces, surfaces through
  edges (skin, Coons, Gordon, fill, blend), knitted bodies, mold halves and flat patterns are
  worked out again when what they are made from changes, however long the chain. The model tree
  shows what a body follows; a right click ▸ **Stop following** keeps it as it is, and so does
  deleting what it is made from.
- **Modify ▸ Mirror…**: a body's mirror image across a main plane, a flat face or a reference
  plane, joined to the body as a step of its history or as a body that follows it. A mirror
  across a face of the body moves with that face.

- Sketches on a face, and holes made with the Hole window, go with the face: when it moves or
  tilts, so do the pocket, the boss and the hole. A hole through the body stays through however
  thick the body becomes.
- An extrusion can end at a depth, to both sides of its sketch, through the whole body, or at a
  face of the body (flat, slanted, cylindrical or a ball): the **Ends** choice in the sketch and
  in Properties ▸ Sketch tools.

- Reference planes and axes follow the face, edge or reference they are made from, and their
  distance or angle can be an expression of the parameters. They can be opened again and changed.
- A sketch on a reference plane, and a body sketched on a face of another body, go with them.

- **Create ▸ Loft through sections…**: a solid through flat faces one after another, of any
  shapes (a square into a circle, a triangle into a hexagon), with their holes: straight, smooth
  through three and more, or square to the first and the last. It follows its sections.
- The sketch operation **Flat face** leaves a sketch as it is drawn, for a loft to go through.
- A loft is led by **guide curves** that meet its sections: it goes through every one of them and
  stays smooth across them. **Closed to a ring**, it goes on from the last section to the first.
- **Curves in space (Create ▸ Curves in space)**: splines through points clicked or typed, curves
  laid onto a body, the curves in which two bodies meet, two views combined into one curve, lines
  of a face, and sketches left as curves. They are bodies that follow what they are made from,
  and go out to STEP and come in from it. **Extrude curves…** draws a surface out of them.
- **Create ▸ Sweep along a curve…**: a flat face, a sketch or curves carried along a smooth curve
  in space, open or closed. The section turns as little as it can, keeps a direction up, or looks
  at a guide curve. Its size, its turn and the dimensions of its sketch follow **laws** along the
  way: constant, linear, a smooth step, through points, or a formula. It follows its section and
  its path.
- An end of a loft can run **on from the faces beside it**, tangent to them all along its outline. A
  loft with guides says how far it is off them.
- A **blend goes all round** two closed borders in one piece, however many edges they are made of and
  wherever they begin: a cap and a wall become a solid with continuous curvature.
- The sample **Computer mouse**: free-form curves to a closed solid whose faces meet with continuous
  curvature.
- Blends and matched surfaces go up to **G3**: the rate at which the curvature changes across the
  edge agrees as well.
- **Curvature comb** on picked curves, on the lines of a face and on curves in space.
- **Check joins…** grades how faces meet (gap, G0 to G3), with the numbers and where it is worst.
- **Trim with body…** cuts exactly: the new border is the curve in which the two meet, traced on
  the surfaces themselves. A surface can be cut by another surface and by curves laid on it, not
  only by a solid, and two surfaces can be cut by each other and joined in one step.
- **Shape by control points…**: any face, a solid's too, pulled into shape by its net of control points
  in the view, with a reach, a plane of symmetry and more points where needed; its edges keep
  position, tangent plane or curvature exactly, whatever is pulled.
- **Knit and heal…** makes sewn faces meet exactly: corners go where their surfaces meet, edges
  become the curve two surfaces cross in, surfaces that run on into each other are bent to meet,
  slivers go, and holes up to a chosen length are closed. It says the largest gap before and after.
- Two pipes of one width whose axes meet now cross in exact ellipses, and surfaces about one axis in
  exact circles, in every boolean, instead of splines close to them.
- MCP tools `curve`, `surface`, `loft`, `sweep`, `trim`, `knit`, `shape`, `blend`, `match_edge` and `joins`.

- **Components (Assembly ▸ Make a component)**: a part or a sub-assembly that is in the model any
  number of times. Duplicate and Pattern put in more of it; a change to one changes all, and it
  moves, is picked and is mated as one. Components nest, with their own mates.
- **Edit in place**: a component opened where it is, the rest drawn back; what is moved, added or
  deleted in it is so in every other one. **Make independent** parts one from the others,
  **Take apart** gives its bodies back.
- **Part files (Assembly ▸ Insert a part file…)**: a project put in as a component that follows
  its file; saved again, it changes in every assembly it is in, and mates stay. **Save as a part
  file…** gives a component a file of its own. The assembly keeps a copy and opens without it.
- **Closed mechanisms**: mates that close a loop (a four-bar linkage, a crank with its rod and
  piston, a scissor lift) are solved together. Any hinge or slider of the loop can be driven,
  by hand, between limits or in a motion study, and the others follow; it stops where the loop
  cannot go on or a limit of another joint is met.
- STEP assemblies open as components, nested as in the file, and components are written to STEP
  as an assembly, each part once: files get smaller and other systems show the tree.
- **Assemblies for AI assistants (MCP)**: make components, insert part files, list the tree, mate
  bodies by their faces and drive mechanisms; STEP assemblies and projects keep their components.
- The bill of materials lists the components with what each holds, or all parts counted.

- **Drawings of several sheets**: each with its own paper (A4 to A0, ANSI A to E), scale,
  first- or third-angle projection and bodies, so an assembly and the drawings of its parts fit
  in one project. A PDF holds them all.
- **Any number of views on a sheet**: all six sides, and as many sections, details, auxiliary and
  broken views as wanted, taken from any view, also from one on another sheet, which is marked
  there. Sections show centre lines, and details of sections are hatched.
- Section views are cut on the surfaces themselves: straight hole walls, true arcs, exact
  outlines of the cut faces.
- **Dimensions placed by hand on drawings**: lengths, distances, diameters, radii and angles
  between the edges and faces picked on the sheet, with tolerances, fits and boxed or reference
  values. They hold to the model and follow its changes; one whose edge is gone says so instead of
  measuring something else. The program's own dimensions can be switched off.
- The drawing sheet can be zoomed and moved in the window.
- **Dimensions and tolerances in 3D**: datums, sizes and fits, distances, angles, the 14 geometric
  tolerances with material conditions and datum systems, surface texture and notes are given to the
  faces of a body and shown beside it. They follow the model, and what the standards do not allow
  is refused with the reason. STEP files (AP242) carry them as drawn annotations and as semantic
  PMI that other programs can read. MCP tool: `tolerances`.
- The drawing of a part shows the datums, sizes, tolerances and notes given to its faces, each once
  on the view it is read best on, in place of the ones the program makes up. Holes with a position
  tolerance are located from its datums by exact dimensions.
- MCP: the `sheets` tool sets up the drawing, `dimensions` places dimensions on it; `drawing`
  writes it.

- **Families of parts (Edit ▸ Part family…)**: one model and a table of its members, the
  parameters (and features some do not have) in its columns. The table is opened from and saved
  to CSV, copied from and pasted into a spreadsheet; a column that is no parameter yet becomes
  one. **Write all members** puts each in a file of its own: STEP, IGES, STL, 3MF, OBJ, glTF,
  projects or drawings.
- A part file that is a family asks which member goes into the assembly. A component is made
  another member where it is, with its mates: **Member** in Properties ▸ Component.
- Expressions take conditions: `if(d < 10, 1, 1.5)`, `< <= > >= = !=`, `and`, `or`, `not`; `min`
  and `max` take any number of values.
- `nurbix convert --member <name>` and `--members` write one or all members of a family; `nurbix
  info` names them.
- **Rules (Analysis ▸ Rules…)**: conditions the project has to meet, such as
  `wall("Case") >= 1.2` or `gap("Lid", "Case") >= 0.2`, over the parameters and what the bodies
  measure: thinnest wall, smallest hole, mass, volume, sizes, gaps and overlaps. They are watched
  while you work, broken ones are marked in the view with the advice given for them, and members
  of a family that break one are not written.
- **Own features (Modify ▸ Own feature…)**: a project placed on a flat face of any part as one
  step of its history, its bodies added or cut, with its own values, ready sizes and rules; shown
  in the view before it is made, it follows its face and can be repeated in a pattern. **Edit ▸
  Make a feature…** makes a project one. A standoff, a keyhole and an O-ring groove come along.
  MCP: `feature`.
- **MCP models keep their history**: what `create`, `extrude`, `revolve`, `roof`, `boolean`,
  `hole`, `fillet`, `chamfer` and `shell` make are steps that open in the program with their
  sketches, dimensions and values, instead of fixed shapes. Numbers may be expressions over the
  project's parameters; `extrude` and `revolve` draw on a face of a body, adding to it or cutting
  into it; `hole` makes holes to a standard; a `mirror` image follows its body; `steps` lists the
  history, changes its values and takes steps out.
- One fillet or chamfer step holds several edges (made through MCP).
- The diameter of a hole can be changed, and bound to a parameter, in Properties.
- `nurbix check <project>` tells of a project's rules and fails when one is broken; MCP: `rules`.
- Undo takes back changes of the part family table, the rules and the drawing as well.
- MCP: `parameters` (named values, and what they drive), `family` (the table, the member shown,
  all of them written) and `exchange` (a component made another member); `insert` takes a member.
- Sample project: a family of hexagon bolts, M5 to M20.

### Changed
- Chamfers are made at far more edges: along curved edges (a hole through a cylinder, a dimple in a
  wall), all the way round a rim, and where the edge ends at a wall, at a corner or at another
  feature. In a survey of 600 made-up parts what was refused fell from 142 to 26.
- Shells keep exact faces where features overlap by less than the wall (a boss cut by a hole, two
  bosses into each other, a dimple into a pocket); their cavities were left as triangles before.
- Parallel cylinders are cut along straight lines and two balls along a circle, exactly.
- MCP: a blind `hole` ends in the point of the drill below its depth, as holes made in the program
  do, and `center` is the middle of a `slot`.
- **Intersection curves** are a body of curves that follows both bodies; they used to join the
  picked curves and stay as they were.
- STEP files say what is in them: an open surface goes out as a surface, not as a solid.
- Numbers in project files are read back to the last bit, so saving again changes nothing.
- Cuts through lofted and other ruled free-form faces are up to ten times faster, and cuts between
  free-form surfaces three times.
- A surface made from others is worked out once for everything that follows it, not again for each.
- Thicken, Extend, Trim and Match surface are steps of the body's history like rounds are: their
  values can be changed later, bound to parameters, moved and removed. (They made a new body
  before and hid the old one.) The body that trims, or that is matched to, is followed.
- A rib is a step of its body: its sketch and thickness can be edited, and it fills up to the
  walls as they are when the body changes.

### Fixed
- A round along a long arc could be cut off where the arc came back past the face it ends at,
  giving a wrong solid without a word.
- A shell that does not close is refused; one could be handed on before.
- A closed body with a face a sliver wide could be shown and written out with a gap: the step that
  mends the seams of imported files opened it.
- A boss joined over a blind hole that touches its wall from inside gave a body that was not closed.
- A feature that a family member or a configuration leaves out keeps its place in the history. The
  values of the features after it went by the wrong step before, and what held to their faces lost
  its hold.
- Taking a feature out of a body's history, or moving it, no longer loses the faces that later
  features, dimensions, tolerances and other bodies hold to, nor what families leave out; a body
  moved before it was combined stays where it is.
- An assembly read from STEP and saved as a project could not be opened again ("its component has
  no shape for it"). Projects saved so open now.
- File ▸ New kept the old project's file, parameters and drawing, so that saving wrote the new
  model over the old project.
- The Delete key deleted the selected body while the drawing was open in the model's place.
- Sections of drawings: a cut face could stay without hatching when its outline ran along the
  seam of a face or met itself only within the tolerance of an imported file; the bend of an
  aligned section is no longer drawn as a line across the cut face.
- Texts on the drawing shown in the window and in DXF files were over a third larger than in PDF
  and SVG files and could run into one another.
- A blind hole with a very thin bottom was called THRU on drawings and drilled as one in CAM.
- The drawing of a plain round part (a pin, a disc) gives its diameter: a view of nothing but
  circles got no dimensions.
- Deviation is measured to a body's faces themselves. In the MCP and Python tools it was measured to
  the triangles that show the body, which stand off a rounded face by up to 0.1 mm on a part of
  100 mm.
- A surface or a solid with a border that is one closed spline could not be cut across that border.
- STEP: names that a file breaks between two lines no longer keep the line break.
- MCP: a project's bodies that were moved or turned are where the project has them, sizes of turned
  bodies are exact, and bodies hidden in a project stay hidden.
- The colour button in Properties no longer rounds the colour of a body that is only looked at.
- A new reference could get the name of one still there after another was deleted.
- A skin through two opposite edges of a face crossed over itself: the curves are now turned to
  run one way.
- A sketch of circles alone opened zoomed in on their centres, looking empty; Fit now takes in
  the whole circles.
- A long thin body through another could be cut at one side of it only, giving a wrong solid
  without a word: the second of two curves close together was missed. Every crossing is now
  worked out where it is, and one between two sample points is looked for.
- A cut whose end was moved onto a corner close by could turn back on itself there, by less than
  a thousandth of a millimetre, and leave the solid open when drawn very finely.
- A part file put into an assembly kept the features its active configuration leaves out, once
  the assembly was saved and opened again. Bodies used up by booleans no longer come along.

## 0.1.0-beta.3 (2026-12-22)

A big one: a new interface, long work in the background with a way to cancel it, and a kernel
gone over with thousands of random solids. If you have 0.1.0-beta.1, please download this by
hand: beta.1 cannot tell you of newer betas.

### Added
- Inches: lengths can be shown and typed in inches (Settings ▸ Units); files stay in
  millimetres. A length field also takes units and sums: `12mm`, `1/2in`, `3*4 + 0.5in`.
- Mouse: the view turned and moved as in SolidWorks, Fusion, Onshape, Blender or Rhino
  (Settings ▸ Mouse).
- Mates have their own section in Properties, apart from the measurements.
- Sketching: dimensions stand on the drawing with their lines and arrows and are typed there
  (at once when made, by a double click later); constraints show as signs that can be picked
  and deleted; lines near level or upright snap and stay so, points land on the origin; a
  dragged box selects; keys for the tools (L, R, C, A, S, T, D…).
- Move and rotate in the view (T): arrows, squares and arcs on the selected bodies, in round
  steps that suit the zoom (Ctrl: any value); the move can be typed exactly afterwards.
- A box selects bodies or edges in the view: drawn rightwards what lies in it, leftwards what
  it touches (Ctrl + left drag, or just left drag in the other mouse styles). Ctrl+click adds
  a body to the selection.
- A right click in the view opens a menu of what suits the face, edge or body under it.
- Long work goes on in the background with the window free: exports, toolpaths and stock
  simulation, drawings, interference and motion studies, rounds, shells, knitting, molds,
  mesh repair, analyses and renders. The status bar shows how long it has taken and how far
  it is, and Cancel stops it; cancelling the building of a change takes the change back.
- Several bodies can be selected (Ctrl+click in the model tree) to hide, isolate, move,
  duplicate or delete them together; the tree has a filter by name.
- Chamfers of rims that another hole or pocket cuts short, of a cone's or a sphere's rim and
  of curved edges; the rim of a hole or a boss is chamfered exactly and at once.

### Changed
- A new interface. The ribbon names every button and says what it needs; while sketching it
  holds the sketch's tools. A tool opens as a tab of the side panel instead of a window over
  the model, and the drawing's sheet takes the model's place. The menus have an Assembly and
  an Analysis menu, and the exports a menu of their own.
- Mates are made in one panel: click a face of each body and choose among the mates the two
  allow, instead of setting an anchor first.
- The model tree shows each feature with its icon, folds away bodies used up by a boolean,
  and holds the history's commands (roll back, move earlier, remove) on a right click.
- A selected body keeps its own colour, tinted, with bright edges, instead of turning orange.
- Editing is far quicker on parts with a long history: the solids of the steps are kept, so a
  change computes only what follows it (the last of 40 holes: 2.3 s before, 0.12 s now).
- Volume, area, centre of mass and inertia come from the surfaces themselves, not from the
  triangles shown: within one part in 100,000 on the reference parts, and one in 10,000 where
  they have free-form faces (it was up to one in a thousand). They are shown with their
  units, and masses once a material is chosen.
- Copies and patterns share what is built of their original: they appear at once.
- Checking for interference is several times faster on finely curved bodies.
- The wheel zooms towards the cursor.
- The colour scale of FEA results stands at the left on its own card, with steps between its
  ends; the solver's report is translated.

### Fixed
- Unions, cuts and intersections were gone over with hundreds of random and deliberately
  awkward pairs of solids (flush, tangent, touching), checked by the volumes they must have;
  wrong or missing results on tangent, touching and flush solids are mended.
- Parts of tens of metres: cylinders could not be drawn or cut. Size and distance from the
  origin no longer matter.
- Shells opened through the floor of a hole, the floor or side of a pocket or a face that
  carries bosses have exact walls and take well under a second in most cases (they fell back
  on a method that took up to half a minute, or found none); the ones that still need that
  method take a third of the time.
- Rounds of a rim that another hole or pocket cuts short are exact and immediate.
- The exact volume of a face with a straight edge across an arc.
- Drawings: datum signs and dimension values keep clear of each other and of a section's
  cutting line.
- A failure inside the kernel while a body was built was tried again for ever, or closed the
  program; the body now says that it could not be built.
- Saving writes a new file and puts it in place of the old one, so a crash or a power cut
  while saving leaves the project whole.

## 0.1.0-beta.2 (2026-12-20)

A small fix release. If you have 0.1.0-beta.1, please download this one by hand: beta.1
cannot tell you of newer betas (the fix below), beta.2 and later will.

### Fixed
- Update notices: a beta now hears of the next beta (GitHub's "latest release" leaves
  pre-releases out, and beta.1 and beta.2 were taken for the same version); the channel
  follows what is installed. 0.1.0-beta.1 itself is told only of the first full release.

## 0.1.0-beta.1 (2026-12-03)

The first public release of Nurbix: a parametric 3D CAD program on its own exact NURBS
kernel, free software under the GNU GPL, version 3 or later. It is a beta: please report
what breaks (Help ▸ Report a problem…, or an issue on GitHub).

Highlights: exact solids (booleans, fillets and chamfers along tangent chains, shells, holes,
threads), constrained sketches, assemblies with mates and motion studies, technical drawings
with sections and GD&T, sheet metal, moulds, freeform surfaces; static, modal, buckling,
thermal and contact FEA; 2.5D and 3-axis CAM with stock simulation and G-code for GRBL,
LinuxCNC, Mach3, Fanuc and Haas; STEP (with PMI), IGES, Parasolid XT, JT, Rhino 3dm, DWG/DXF,
STL, OBJ and 3MF; a command line, a Python module and an MCP server for AI assistants. The
interface is in English and Turkish.

### Added
- Command line: `nurbix convert <input> <output>` (STEP, IGES, STL, OBJ, 3MF, `.nbx` in;
  those and glTF out; a STEP from AP242 keeps its PMI and saved views) and `nurbix info <file>`.
- glTF (`.glb`) export, from the File menu and the command line.
- Technical drawing: the tolerance values (position, flatness, perpendicularity, the general
  tolerance note) are set in the Drawing window and saved with the project.
- Draft analysis (View ▸ Surface analysis ▸ Draft): faces coloured by how they release along
  a pull direction, with the area of each class.
- Interference check (View ▸ Interference check): overlapping bodies listed with the volume
  they share, the overlaps drawn through the model.
- Mate limits: slider and angle mates hold their slide or angle within a range, and can run
  between the limits.
- Sketch construction geometry: kept for constraints and dimensions, left out of profiles
  and paths.
- Sketch from DXF: lines, arcs, circles and polylines of an ASCII DXF open as a sketch.
- Help ▸ About and `nurbix --version` give the version and the commit.
- Command search (Ctrl+K): every menu command by name (English names or Turkish words), run
  from the keyboard.
- Exploded view (View ▸ Exploded view): bodies drawn apart from the middle of the assembly.
- Split body (Modify ▸ Split body…): a body cut in two by a plane; ribs across the gaps of a
  body, from an open line in a sketch.
- Sketch: offset of lines, arcs and circles; model edges brought into a sketch; mirror and
  linear or circular patterns of the selection; splines through points and ellipses.
- Reference geometry (Create ▸ Reference geometry…): planes, axes and points to build and
  sketch on.
- Hole Wizard (Modify ▸ Hole…): simple, counterbored, countersunk and tapped ISO metric holes
  (M1.6–M24; ISO 273 clearances, DIN 974-1 counterbores, ISO 10642 countersinks), blind with a
  drill point or through all, at a point of a planar face; editable afterwards as a hole, the
  depth bindable to parameters. Tapped holes show a cosmetic thread (a ring in the 3D view; a
  thread callout, a three-quarter circle and hidden lines on the drawing), and every such hole
  is called out whole on the drawing ("Ø9 THRU, CBORE Ø15 DEPTH 8.6").
- Knit surfaces (Modify ▸ Knit surfaces…): surface bodies sewn where their edges meet within a
  tolerance, one body per connected piece, a solid when it closes a volume.
- Assembly drawings: a parts list above the title block (ISO 7573) and balloons in the
  isometric view, each pointing at a visible point of its part.
- Technical drawings: countersinks and counterbores found in the geometry are called out with
  their holes ("Ø6 THRU, CSK Ø12 X 90°", "Ø6 THRU, CBORE Ø10 DEPTH 6"), chamfers on shafts as
  "C1", rounds on circular edges as "R2".
- Technical drawings as PDF (File ▸ Export drawing, `nurbix convert model.step drawing.pdf`):
  one A3 page with ISO line weights and dashes, Helvetica text; `convert` also writes the
  drawing as SVG or DXF.
- Standard parts (Create ▸ Standard part…): ISO 4017 hex bolts, ISO 4762 socket head cap
  screws, ISO 4032 hex nuts and ISO 7089 washers, M3–M24, sized in Properties and named for the
  bill of materials; seated in a picked hole made with Hole… and every hole like it, sized and
  of a length for it, stacking on the parts already there.
- Feature pattern (Modify ▸ Feature pattern…): a cut, boss or hole of a body repeated in a row,
  a grid or a circle, or mirrored across a plane, as one step of its history that follows its
  seed; counts, spacings and angles are editable and bindable to parameters.
- Parameters (Edit ▸ Parameters…): named expressions that drive body values (sizes, depths,
  fillets, shells, the depths of cuts) and sketch dimensions; the values stay bound through
  later fillets, shells, cuts and booleans, are saved with the project and undone with the
  bodies.
- NURBS core: knot removal, degree reduction and least-squares curve fitting (with a version
  that finds the fewest control points within a tolerance).
- STEP: edges given only by a parameter curve on a surface (PCURVE), or whose 3D curve cannot
  be read, get their 3D curve from the surface.
- IGES: files of the compressed form, parametric spline surfaces, whole surfaces that
  close on themselves, and sewing across T-junctions (an edge running along two edges of its
  neighbours); Knit sews those too.
- Python module `nurbix` (crates/py): primitives, profiles, booleans, fillets, chamfers,
  shells, measures, meshes and CAD files from scripts.
- Turkish interface: menus, windows, buttons, tooltips and status messages in English or
  Turkish (Help ▸ Language, `--lang`, `NURBIX_LANG`, the system locale); the command search
  finds commands by either name.
- Technical drawing: a section view (the model cut by a plane square to the front view, the cut
  faces hatched, the cutting line marked) and a detail view (a round piece of a view drawn
  larger), set in the Drawing window and saved with the project.
- Technical drawing edited by hand in the Drawing window: a live sheet where views are dragged,
  dimension lines moved, dimensions and callouts hidden, and the title block's fields filled
  in; saved with the project and written to the exported files.
- Assembly: a body can have several mates, settled together by a solver; new mates (flush,
  parallel, perpendicular, tangent); a mated body moved by hand takes the bodies joined to it
  along; mates that cannot all hold are reported.
- Sheet metal (Create ▸ Sheet metal): a base with flanges bent up or down from its edges
  (several bends each, insets at the ends), as an exact solid, with its flat pattern as a body
  or a DXF (bend allowance by the K-factor).
- Surface tools (Create ▸ Surface tools): offset a surface body, thicken it into a solid,
  extend it past a free edge, trim it with a solid.
- Direct editing (Modify menu, on the face picked with F2): Move face (a planar face along its
  direction, a hole or boss resized or moved), Draft faces (tilted about a neutral plane for a
  pull direction) and Delete face (a hole, pocket, boss, chamfer or round taken away), each a
  step of the body's history.
- Feature tree with rollback: the selected body's features are listed under it in the Model
  panel; a click rolls the body back to just after a feature, what is done then goes under the
  later ones, and they come back when rolled forward.
- References hold through changes: fillets, shells and face edits find their edges and faces by
  where they come from (the faces' names through the history), not only by where they lay.
- N-sided fill (Create ▸ Surface from curves ▸ Fill a loop of curves…): a surface through a
  closed loop of any number of picked curves, with an optional bulge.
- STEP: PMI given on an assembly is bound to the component occurrences it names
  (COMPONENT_PATH_SHAPE_ASPECT), and shown only on those instances.
- Exact surface–surface intersection curves (`nurbix_brep::ssi`): marching with Newton
  correction on the surfaces themselves, exact lines/circles/ellipses where a plane cuts an
  analytic surface, B-splines within tolerance elsewhere, trimmed to the faces' outlines;
  Create ▸ Surface tools ▸ Intersection curves with body…
- Booleans on the faces themselves (`nurbix_brep::exact`, tried first by `boolean()`):
  intersection curves traced on the surfaces become exact edges, faces are cut along them and
  their pieces sorted by the side of the other solid they lie on; coincident faces, tangent
  contact and cuts through a vertex still go to the mesh boolean (`boolean_mesh`)
- Chain fillets through more corners: where both faces give way to rounds tangent to them (the
  edge runs on into the crease of two earlier fillets and closes in a point where it fades),
  and where a straight edge ends against two faces at a vertex of four edges (two bevels); a
  chain that only fits at a smaller size is reported as too large
- Booleans on the faces themselves now take coincident faces too: a boss on a face, a pocket flush with it, blocks sharing planes and edges; faces that only touch along a cut are told apart by their bending, cuts may end at vertices, polyline edges are split
- Shell: where the exact cavity cannot be split out, a hybrid cavity — exact offset faces wherever they close up, thinned faces of triangles (borders kept, on the exact surfaces) in between — before the old single faceted cavity; Ventilator 26–88 % exact by area, NIST parts 22–84 %; open shells now come out closed, the STEP form too
- NURBS kernel: control points of derivative curves and derivatives from them (A3.3/A3.4, `NurbsCurve::deriv_ctrl`, `derivs_by_ctrl`, `hodograph`), surface knot refinement (A5.5, `ops::refine_u`/`refine_v`), local cubic curve and bicubic surface interpolation (`fit::interpolate_curve_local`, `fit::interpolate_surface_local`).
- CAM post-processor: roughing and finishing G-code for GRBL 1.1, LinuxCNC, Mach3, Fanuc or Haas (header, program number, decimal points, tool change with length offset, coolant, line numbers), chosen in both CAM dialogs; the plain dialect writes what Nurbix always wrote.
- CAM ▸ Drilling…: vertical round holes open from above found on the B-Rep (counterbores left out, drill points set the depth), one drill per size, G81/G82/G83 canned cycles per controller (plain moves on GRBL, manual tool changes there), holes shown in the viewport.
- CAM roughing: ramp entry (Ramp angle) down each depth's own path from just above the depth already cut, a helix on round paths, plunging only where the path is too short; ramps drawn in the viewport.
- Viewport level of detail and culling (View ▸ Level of detail and culling): bodies out of view or under a pixel are not drawn, those under 48 pixels are drawn from a coarse vertex-clustered copy without edges.
- FEA heat transfer: steady conduction with faces held at a temperature, heated, or cooled by convection and heat made inside; the body coloured by temperature, the heat through each face listed (FEA window, --demo thermal).
- CAM fixes after review: LOD now works in orthographic views; a hole under a counterbore or countersink is entered at its top (the retract plane sat below the part's surface); coolant off before each tool change; rest roughing keeps plunging; the Fanuc Q format's assumption (DPI = 0) and the sources of the dialect rules are stated.
- CAM ▸ 2.5D finishing…: walls run a tool radius off at every stepdown and every floor's height, floors (upward horizontal faces) pocketed at their heights, no allowance; the 2.5D dialog chooses roughing, rest roughing or finishing.
- CAM 3-axis rest finishing: raster passes of a smaller tool only where a larger finishing tool left material (concave corners, tight fillets), from the lowest the larger tool's surface came over a fine grid.
- FEA linear buckling: load factors and buckling shapes under the given supports and loads (geometric stiffness of the static stresses, subspace iteration), shown in the FEA window like the vibration modes (--demo buckling).
- FEA bonded assemblies: the visible bodies touching the analysed one meshed on their own and tied where they meet (penalty ties onto the faces' quadratic shape functions, meshes need not match); faces of any of them fixed or loaded, all coloured by stress (--demo bonded).
- Weldments (sketch operation Weldment): a standard section (tubes, angles, IPE, flat bar) along every sketch line, mitred where two members meet, with the cut list in Properties (--demo weldment).
- Motion study: a slider or angle mate with limits driven in steps, the visible bodies checked for overlaps at each (fits told from collisions), the paths of the moving bodies drawn and any step shown (--demo motion).
- File ▸ Revisions…: noted revisions of a project kept beside its file, listed, opened as an unsaved copy and compared with the model body by body (and its parameters).
- Plugins: Python scripts in the configuration folder's nurbix/plugins run as separate processes with the visible bodies as a STEP input; the models they leave are imported (Plugins menu and manager; example examples/plugins/stairs).
- View ▸ Render…: the visible bodies path traced on the CPU (diffuse and GGX specular, sky and sun with shadows, a floor), tone mapped and saved as PNG.
- Fixes after review of 53–61: plugin output goes to files (a chatty script no longer stalls) and the run folder is deleted after import; weldment members ending on another member's side are cut back to its face and the cut list counts such ends and crowded ones; no ramps drawn for finishing passes.
- Modify ▸ Mold…: core and cavity halves of a body for a pull direction and a flat parting plane (cores standing in pockets go with the half they can leave with), undercut faces judged by the half forming them, the parting line drawn.
- The kernel in the browser: crates/web builds a WebAssembly module (plain C interface) that reads and meshes STEP files and runs a B-Rep boolean; a demo page draws the result; CI builds it.
- 3D PDF export (File > Export 3D PDF..., convert --3d): the bodies as U3D (ECMA-363) in a PDF 3D annotation, the current view as its first view, a rendered poster for readers without 3D. The U3D base mesh coding matches the U3D reference implementation byte for byte on its samples; not yet tried in Adobe Reader.
- FEA frictionless contact (FEA window: Frictionless contact instead of glue; --demo contact): parts press where they face each other and may slide or separate; penalty at the faces' Gauss points onto the other part's curved faces, open/closed set by damped Newton; a part held only by contact that opens or slides is reported.
- Parasolid XT reader (nurbix-xt; File > Import and convert): text .x_t files from V9 to V36, with embedded schemas or without; bodies, assemblies, colours and names; analytic, B-spline, swept, spun, offset and rolling ball blend surfaces. Built from the published XT Format Reference and the files themselves; all 34 public sample files tried parse, 33 give bodies (one, a lone loopless torus, is refused).
- JT reader (nurbix-jt; File > Import and convert): JT 9.x tessellations — each part's finest LOD decoded with the JT 9 topology coder (dual mesh, Appendix E of the JT File Format Reference 9.5), Int32CDP2 codecs (bit-length, arithmetic, chopper), quantised and float coordinates, Deering and float normals; assembly transforms (mirrored ones flip the winding), materials, names, units (metres when the file gives none). Every topology, coordinate and normal array is checked against the file's own hash: all 128 shape LODs of the 7 public JT 9 samples pass. NIST CTC-02's LOD0 vertices lie on the STEP surfaces of the same part (median 1e-5 mm); LOD0 volumes differ from the STEP solids by 0.1 % (CTC-01), 0.5 % (FTC-11) and 2.3 % (CTC-02, a coarse tessellation). JT 8 files are refused with a message (JT 10: below).
- JT 10 files (nurbix-jt): xz-compressed segments, the third-generation integer packets (JT 10 bit-length, probability tables with escape bits, out-of-band values only with an escape, the move-to-front codec — its decoder is not in the reference; offsets -1 take a new value, others index a 16-value window, checked by the files' hashes), the 32+32-bit attribute masks, float arrays as IEEE bits, one-word Deering codes. All 27 shape LODs of the two public JT 10 samples pass their hashes; the NIST JT 10.5 assembly (36 parts, all closed, placed in its inch frame) is bundled for CI. JT 8 is still refused.
- Binary Parasolid XT (nurbix-xt; File > Import, convert): neutral and IEEE typed binary data (.x_b, and the XT segments JT files embed) through the same node reader as text — fields at their binary widths, pointer-coded indices and counts, unset values; FIELD_NAMES (node type 99) added to the derived base schema.
- JT parts as exact B-Rep: where a JT file carries a part's Parasolid XT segment, the part comes in as a B-Rep body placed by the JT transforms and units (similarity placements; mirrored or unequally scaled ones, and bodies that do not close when tessellated as the app shows them, stay triangles). On the NIST JT 10.5 assembly 20 of 36 parts come in as B-Rep; all 35 XT bodies lie within 0.07 mm of their JT triangles.
- Binary XT verified on public files: little-endian bare binary (a V28 SolidWorks-style .x_b, 23 bodies) reads; a V9-schema neutral binary .x_b does not yet (LIST layout); typed binary untried. B-Reps are keyed on the part that carries the XT segment (instances below it no longer duplicate the body); a unit test places a B-Rep and its triangles in an inch part inside a metre assembly.
- DWG reader (nurbix-dwg; File > Import, like DXF into a sketch): R14 to R2018 — the R13–R15 container, the R2004+ container (masked page headers, LZ77 variant; also R2010/R2013/R2018) and the R2007 container (Reed-Solomon interleaving undone without correction, the R21 LZ77 variant with its byte order table); lines, arcs, circles, light-weight, 2D and 3D polylines of model and paper space, INSUNITS from the header variables (a field program generated from the specification), class names for the kinds not read (R2007+ string streams). Written from the ODA Open Design Specification 5.4.1; where files disagree, files are followed (object map runs restart at zero, no nolinks bit in R2004+, colour-book colours carry no RGB, BLL length is three bits, R2010 object sizes count from after the handle-stream size, R2010+ headers carry the size in bits, class version fields are BL). ACadSharp's one drawing in R14, R2000, R2004, R2007, R2010, R2013 and R2018 sketches exactly as its DXF; R2000, R2007 and an R2018 sample (MIT) are bundled.
- Reference parts: 28 parts built with the kernel's own operations (primitives, booleans, revolve, draft and tapered extrude, loft, sweep, helix, fillets and chamfers, shells, hole patterns, constrained sketches) checked against closed-form volume, area, centre of mass and bounding box; the table is `docs/REFERENCE.md` (all 28 pass).
- Autosave and recovery: unsaved changes are written every two minutes (in the background) to `nurbix/autosave/` in the configuration folder, one file per running Nurbix held by a lock; saving removes it, quitting with unsaved changes keeps it, and the next start offers such work back (Recover / Discard / Later). `NURBIX_AUTOSAVE_SECS`, `NURBIX_AUTOSAVE=0`, `NURBIX_AUTOSAVE_DIR`.
- DXF and DWG to sketch: ellipses (a whole one as a sketch ellipse) and splines (control points, rational, closed or periodic, or fit points only), elliptical arcs and splines as sketch splines through points of the exact curve. DWG R2013+ splines kept by fit points get the control points AutoCAD makes from them (`nurbix_dwg::interpolate`).
- DXF and DWG to sketch: block inserts (INSERT, MINSERT grids) are opened, nested blocks too: entities moved, turned, scaled and mirrored into place (circles become ellipses under an uneven scale). DWG blocks come from their BLOCK_HEADER (base point) and the entities they own.
- Sketch constraints: collinear lines, circles tangent to each other (from outside or inside), the distance of a point from a line (keeping its side) and the length of an arc — the last two as dimensions that parameters can drive.
- `nurbix_brep::fillet_edges`: several edges rounded as one fillet, a corner where three of them meet on three planes (all convex) becoming the rolling ball's sphere — a box with every edge rounded is the inner box grown by a ball. The Python `fillet(r, edges)` uses it.
- Faces on one plane, cylinder or cone merged, and edges on one line or circle (`nurbix_brep::unify`, OCCT's UnifySameDomain): Boolean results (the Boolean feature, Python `+ - &`) no longer leave the tops of blocks set side by side as split faces; Modify ▸ Merge faces on one surface does it for a body read from a file.
- Sketch text (Text tool): the outlines of a TrueType / OpenType font (the interface's own, or any installed) placed at a click, lines and splines with the letters' holes, to extrude or to engrave from a sketch on a face (`--demo text`).
- `nurbix mcp`: a Model Context Protocol server on stdin/stdout for AI assistants (`claude mcp add nurbix -- nurbix mcp`): open, list, create, boolean, transform, edges, faces, fillet, chamfer, shell, measure, export and render (a PNG) on a session of named bodies.
- Configurations (Edit ▸ Parameters): named sets of other expressions for some parameters and of features left out of bodies; one is in force at a time and switching puts the left-out features back; saved with the project (the file keeps the whole history).
- Feature pattern along an edge: copies of a cut, boss or hole spaced along a picked edge (straight, arc, circle or curve) from the point nearest the feature, optionally turned with the edge's tangent; spacing 0 shares the rest of the edge (a closed edge all round).
- Mesh to solid (Modify menu; MCP `solidify`): a closed mesh body (STL, OBJ, 3MF, JT) made a solid, its triangles on one plane or one cylinder merged into exact faces, the rest kept as facets (`nurbix_brep::mesh_to_brep`).
- Sheet metal on a sketched base (Create ▸ Sheet metal from sketch): the outline's lines and arcs and its holes, flanges on its straight edges, placed on the sketch's plane; corner reliefs where two flanges meet; flat patterns with exact arcs (DXF ARC and CIRCLE) and refused when they would overlap themselves.
- CAM ▸ Simulate stock…: the roughing, finishing and drilling paths made so far cut a height-map block round the part (flat, ball and pointed tools); the material left, gouges, rapids through stock and cuts above the flutes are reported with where they happen, and the stock can be added as a body (`nurbix_mesh::stock`).
- Exact hidden lines in drawings (`nurbix_brep::hlr`): the B-Rep edges' own curves and exact outlines (cylinder and cone rulings, sphere circles), split where they cross and sorted by rays towards the viewer; circles seen square on stay arcs in SVG, DXF (ARC/CIRCLE) and PDF.
- Sketch solver: a constructive start places every point two constraints pin down on placed points (keeping the orientation the points had, so a dimension edit does not mirror a triangle) and holds them while Levenberg–Marquardt solves the rest; a 200-point strip of triangles solves in 0.06 ms instead of 0.27 s.
- Bull-nose (corner radius) end mills in 3-axis finishing, rest finishing and the stock simulation: corners and faces in closed form, edges by a golden-section search along them.
- Modelled ISO metric threads (Modify ▸ Thread): the ISO 68-1 groove swept along a helix and cut into the shaft or hole a picked circular edge bounds, its size and length editable in Properties (`nurbix_brep::thread`).
- Move face on curved faces: cylinders (slanted holes too), cones, spheres and tori offset or moved, their edges rebuilt as the curves in which the new surfaces meet their neighbours and their corners where the faces now meet.
- Delete face takes away a round or bevel between non-planar faces too: a strip's two neighbours carried on along their own surfaces to the curve in which they meet (its end faces' corners closing up), a ring's two neighbours to their closed meeting curve.
- Sweep with a guide curve: a construction spline beside the sketch's path turns each section to face where it crosses the section's plane and scales it with its distance (`nurbix_brep::sweep_guided`).
- FreeCAD documents (.FCStd) and OCCT BRep text files (.brep, .brp) open as exact B-Rep bodies: each PartDesign body's shape and the visible solids outside bodies, with their names (`nurbix_brep::occt`).
- Plastic part features (Modify ▸ Boss…, Lip / groove…): a screw boss with draft, hole and ribs on the picked face; a lip raised from, or a groove with clearance cut into, a shelled body's rim (`nurbix_brep::plastic`).
- Mesh booleans by corefinement (`nurbix_mesh::corefine`): exact orientation predicates, crossing points shared by both sides, a closed result without T-junctions; two 16 384-triangle balls unite in 61 ms (the BSP took 36 s and left open edges). Inputs touching in special position still go to the BSP.
- Orientation repair on STEP and IGES import (`nurbix_brep::repair`): faces a file gives the wrong sense are turned back (each face checked against its own loops, then made consistent across shared edges, faces whose loops do not tell turned where fewer edges stay open, the whole outward), kept only when the triangles then close; 10 more of the corpus's 185 solids close.
- Tessellation: a band whose rim steps right next to the seam kept the step's far corner (it was dropped as the rim's closing point, leaving a crack); 2 more corpus solids close.
- Tessellation of bands round a period: a rim's last point a period on from its first no longer comes twice (a band on a closed B-spline was left partly empty), and the two rims are joined where they come nearest each other in space, square across when that is not much longer (a join at the rims' extremes could run along a step of a rim). 3 more corpus solids close (157 of 185 before repair, 167 after), and one more NIST JT part comes in as B-Rep (21 of 36).
- Delete face takes a blend away whole (`direct::delete_blend`, `blend_chain`): a round joined to others without a crease goes with them (a box's rounded corner, its ball and three rounds; every round of a fully rounded box), the gap filled by the box round them cut to the material side of each face beside them, added for a convex blend and taken away for a concave one (an L block's inner round, a boss's foot), kept only when every face of the result lies on a face left. On four NIST and AS1 parts 25 more faces can be taken away (none fewer).
- Sketch solver: rigid structures no point reaches alone are placed by cluster merging (`nurbix_solver` `cluster`, after Fudos–Hoffmann as solidcraft's `decompose.rs` does it, reduced to distances and coincidences): three clusters pairwise sharing a point make their triangle on the side its points were, two sharing two points join rigidly, what joins the ground is placed and propagation goes on. A triangle hung between two fixed points by three bars now keeps its branch through large edits (plain LM fell into another solution).
- Booleans of solids that only touch (at a point, along a line or an edge, round a circle, or tangent) give the plain result: the union both side by side, the difference the first, the intersection empty. Their insides are checked apart by sampling each face a little way in. Before, two boxes sharing an edge or two rods side by side failed (BrokenBoundary), and a torus resting on a plate vanished from the union.
- Shell from the wall's definition (`round_shell::shell_round`), when the faces' own offsets cannot be joined, for solids of planes and whole cylinders: each kept face's inward prism, a pipe round each concave edge (a spindle when the hole is narrower than the wall) and a ball in each concave corner taken from the solid one after another. The cavity is exact with rounded inner corners. A counterbored plate shelled 6 thick (the face offset gives up) now has exact faces instead of erosion's triangles, within 0.2 % of erosion's volume.
- Spindle tori close on their axis in the tessellator (two faces either side of their widest circle, as a ball is made). `unify` drops loops that bound nothing (a seam run there and back as a loop of its own).
- Rhino .3dm import (new crate `nurbix-3dm`, written from the openNURBS toolkit's source): B-Reps, extrusions (holes and caps; open profiles as sheets) and lone NURBS surfaces, with object names, layer names and colours, and the model's unit. Surfaces of revolution come in as cylinders, cones, balls and tori where they are, sum surfaces as exact NURBS. File ▸ Import, `convert` and `info` take it; meshes, curves and annotations are counted as left out.
- Surfaces of revolution find their parameters for points far round a ball (the search starts in the generating curve's half plane rather than on the pole).
- Tessellation of imported parts: extrusions of slanted circles and ellipses find their parameters exactly (the point slid along the sweep into the curve's plane), an extrusion of a closed B-spline closes round it, and B-spline surfaces seed their closest-point search with at least four points per knot span. STEP corpus: 163 of 185 solids close before repair (157 before), 174 after; the NIST JT 10.5 assembly brings 35 of its 36 parts in as B-Rep (21 before).
- Orientation repair tries the faces' own loops, then their shared edges, then the open edges, each from where the last left off and again from the start, keeping the first that closes (a wrong verdict from a face's loops no longer blocks the repair).
- Rhino .3dm: meshes (zlib-compressed arrays) come in as mesh bodies, extrusions with mitred ends as solids capped on their mitres.
- Shells by erosion: where two offsets touch (faces meeting smoothly, a face and its edge's pipe, a pipe and its end's ball) the cavity's border is placed in closed form, the edge moved in by the wall, as OCCT binds the image of a tangent edge to both faces. More of the cavity comes out exact: Ventilator 1 mm 26 % to 33 %, 0.5 mm 88 % to 89 % (and faster), NIST CTC-02 94 % to 98 %, STC-06 87 % to 90 %.
- Shells by erosion: a cavity that comes out less than half exact is tried again with its necks (facing walls drawing together until the gap is about two walls, narrower than the grid) left to triangles from the start, so that the faces about them stay exact; the better is kept. Ventilator at 1 mm: 33 % to 46 % of the cavity exact (closed to a millionth of its size); other parts unchanged.
- Tessellation: a boundary segment that crosses one already in (a hole a sliver wide, its sides closer than their chords' sag) is split where they cross instead of being left out. Left out, it opened the face's inside-outside fill and lost whole regions: two faces of a KR600 part were missing 688 and 4 432 mm² and now come out to their area. The parts close to their file's tolerance (1e-5 of their size).
- B-spline surfaces straight between their control points one way (a polyline swept: kinks at every knot) find their closest points again from the next seeds when Newton stops off the surface at a kink; on Rhino's polyline extrusions the edges' points came out up to 0.24 mm off.
- Tessellation: where a face's boundary crosses itself in its parameters, the crossing edges are sampled finer (a third of the deflection each round, up to five, as OCCT's BRepMesh_ModelHealer does) and every face along them is meshed again, so both sides keep the same points. The finer meshes are kept only where they leave those faces no less closed; splitting at the crossing stays as the last resort. A slit (an edge walked out and back in one loop) goes back over the same parameters and is counted as one, not taken for a crossing. KR600 parts 0–3 go from 228 to 78 open edges, and these are T-junctions conform closes; RC parts 0, 1 and 64 go from 65/20/38 to 12/0/10. Two more corpus parts close as they are (165 of 185).
- .3dm: an extrusion with a hole now closes. Its sides are B-splines straight between control points (polylines swept), and a point on a short side of the profile, with no seed in its span, was found at the kink before it (0.03 mm off); the closest point now walks on from the middles of the spans beside, kink by kink. All solids of the extrusion sample close.
- Tessellation: a face from one loop round a periodic surface to its pole (a cone to its apex, a sphere's cap) is cut to the pole away from its holes, as faces between two such loops already were; cut at the loop's first point, a hole across that place was split where the cuts crossed it, at points the face beside does not have. One more corpus part closes as it is (166 of 185), and a ball drilled off-centre now keeps its exact intersection curves instead of falling back to polylines.
- .3dm: a B-Rep edge on a B-spline runs over the stretch of its curve the file gives (openNURBS' proxy curve domain), not just between its two ends: on a closed curve ending where the curve begins, the ends alone took the other half. The disk brake sample's 32 faces that would not mesh now do, and one more of its solids closes (64 of 66; of the two left, one is open in the file).
- Sketcher: the solver names what is wrong. Constraints that conflict and constraints that are redundant are found by name (the Jacobian's rows, scaled to unit length, taken oldest first; each row that depends on those before it makes a group with the rows it combines; from the groups the constraint in most of them is set aside, then the one of fewest equations, then the newest, as FreeCAD's sketcher solver chooses, and the rest looked at again until nothing depends; the rest solved, what was set aside and holds is redundant, the rest conflicts). The status line names them, the constraint list shows conflicting ones in red and redundant ones in amber with a button to remove the redundant ones, and the geometry the constraints hold is drawn green while what can still move stays light (points blue).
- CAM: arcs in the G-code. Runs of cutting moves on a circle become one G2/G3 arc (helical where the height changes evenly), runs on a line one move, where they stay within a tolerance of the lines (each point within half of it of the circle, each line's sag within the other half, one way round, under 350°; Kåsa's least-squares circle moved onto the ends' bisector). The writer moves each centre onto the bisector of the ends as written, so the radius at both ends agrees to the last digit (controllers refuse a few microns: GRBL 0.005 mm); a cut after an arc always restates G1. The stock simulation follows arcs. In the app the post-processor has 'Arcs (G2/G3)', on at 0.01 mm: a waterline finish goes from 574 lines to 153, a raster finish from 1245 to 935.
- CAM drilling: the route through each group's holes is made shorter after nearest-first, by 2-opt (a stretch run backwards) and relocation (one hole moved elsewhere in the route) until neither helps, as FreeCAD's CAM orders its holes. On 120 scattered holes the route is over 5% shorter; holes either side of the origin that nearest-first crossed back and forth over are visited one side then the other.
- CAM 2D cutting (CAM ▸ 2D cutting): the visible bodies cut out of a sheet along their outline and holes by a router, a laser, a plasma torch, a water jet, a drag knife or a pen. The path runs half the cutter's width or the kerf outside the parts (or inside openings, or on the lines); holes are cut before the outlines round them; each contour starts in the middle of its longest edge with the material kept on the tool's right (climb), is entered and left on the waste side along an arc or a line (shortened or left out where the waste has no room) and overcut to close. A router steps down and climbs over tabs left on the parts; a laser switches its beam per contour (GRBL's M4) and goes dark over tabs; a plasma torch senses the height (G38.2, G92), pierces at its height, waits and cuts at its own; a drag knife's axis swings round each corner by the blade's offset. Under it a new offset of regions in the plane (crates/mesh/src/offset2d.rs: raw offsets with round corners, cut where they cross, pieces kept where they lie the full distance away; parts growing together, holes too small and waists too narrow all follow) and three new post-processor moves (spindle or torch on/off, dwell, probe).
- CAM ▸ Open G-code: a program from any CAM system read back (crates/mesh/src/gcode.rs, RS274/NGC as LinuxCNC reads it: G0–G3 with I J K or R, helical arcs, the XZ and YZ planes, inches, incremental moves and centres, canned cycles G73/G81–G89 spelled out with G98/G99, tool changes, the spindle, dwells including Fanuc's milliseconds, probing with G38.2 or Fanuc's G31 and the G92 after it; homing and machine coordinates left out, cutter compensation reported), drawn in the viewport, reported on (tools, extent, lengths, words not followed), simulated on the stock and timed. Timing (crates/mesh/src/timing.rs) follows the machine's limits per axis: rapid and feed rates, acceleration, the speed small arcs allow, corners passed by GRBL's junction deviation, the speeds brought within reach of the acceleration backward and forward, each piece a trapezoid, as LinuxCNC's time estimate does; roughing, finishing and 2D cutting report their time on the machine too. Every Nurbix program (roughing, router and plasma cutting, drilling) reads back as written in every dialect, with and without arcs. The 2D router now goes down at rapid to just above the material before plunging.
- Sketcher: reference (driven) dimensions. A dimension marked 'ref' is measured from the sketch after every solve and drives nothing (shown in brackets in a cooler colour; its value and expression cannot be set); made driving again it holds what it measured. A dimension the sketch already holds, or could not hold as well, comes in as a reference instead of being refused, as FreeCAD's sketcher offers. The solver solves, counts freedom and diagnoses with the driving constraints only, naming findings by the constraints as listed.
- Sketcher tools: 3-point arcs and circles (a circle through existing points stays on them), an arc on from a line's end tangent to it, Extend (a line's end on to the next line, circle or arc), Split (a line kept straight across the cut, an arc's halves sharing its centre), a circle tangent to three selected lines or circles (placed by the solver with the rest held still), and Close gaps (open ends no further apart than the gap joined by coincidences, nearest first, as FreeCAD's sketch validation does). Profiles now close through coincident points as through shared ones: before, a coincidence made the ends meet but left the region open.
- Waterline finishing checked against a fin thinner than its grid: every level follows it, each point the tool's radius off it. The grid only finds the contours (the points are put on the exact contour by the drop-cutter), and the field it samples is the part grown by the tool, so no feature the tool can follow is narrower than the tool; a push-cutter (pycam, OpenCAMLib) would find the same contours and is not added.
- CAM ▸ V-carve: a V cutter along the middle of the visible bodies' outline (their section halfway up), as deep at each point as the widest circle that fits there allows (radius / tan(half angle)), held at the deepest allowed where the shape is wider. The middle line is found from a Voronoi diagram of points along the outline (the Delaunay triangulation's circumcentres), as FreeCAD's CAM V-carve finds it, its spurs from the sampling pruned (points next to one another along the outline, or seen from the axis under 30° apart). Previewed cyan to violet with depth, simulated with a pointed tool.
- Mesh to solid now finds spheres, cones and tori besides planes and cylinders. A sphere by a least-squares fit to the corners; a cone or a torus by the axis every facet's normal line meets (H. Pottmann's line-geometric fit), refined ring by ring from the corners, then the corners in the plane through the axis on a line (a cone) or a circle (a torus). Facets are chords: a cylinder or sphere whose facets' middles stand outside it is rejected. Small flat groups lying on a curved face beside them (slivers round a pole) join it. A whole ball or ring becomes the exact primitive. The solid keeps its new faces only where it still meshes closed and holds the mesh's volume; else they are left out. Cylinder axes are refined from the corners' rings too, and a seed's neighbour across a sharp edge no longer gives a wrong axis. On the NIST parts 10–67% fewer triangles stay facets, every solid closed and its volume as the mesh's.
- Modify ▸ Repair mesh and Smooth mesh (crates/mesh/src/heal.rs). A mesh is checked for open edges, edges of three triangles or more, degenerate and repeated triangles, neighbours facing opposite ways, holes, pieces and triangles cutting through one another, and healed of what needs no guess: points welded, degenerate and repeated triangles dropped, every piece turned one way and outward, holes filled (ear clipping in the rim's plane, or round a point at its middle). Smoothing is Taubin's (it does not shrink the mesh), open edges kept. After FreeCAD's mesh evaluation, repair and smoothing.
- View ▸ Deviation from a scan…: a point cloud (XYZ/ASC text, PCD ASCII or binary, PLY ASCII or binary little-endian) or a mesh's points (STL, OBJ) compared with the selected body: each point's signed distance to it (nearest point over a grid of the reference's triangles, the sign by the angle-weighted pseudo-normal of the nearest face, edge or corner), coloured green within the tolerance, warm outside and cool inside, points on the far side left out; the range, mean, RMS and share within the tolerance. Point-cloud readers in crates/mesh/src/points.rs, distances in crates/mesh/src/deviation.rs; demo --demo deviation. After FreeCAD's Inspection workbench and Points module.
- Assembly joints: a hinge (Mate: hinge on anchor axis) turns all the way round about the anchor axis, its place along it held, and is drivable like a slider (limits, Move between limits, Motion study); a ball joint (Mate: use sphere centre as anchor, then Mate: ball joint on anchor) holds a sphere's centre on another's and leaves the turn free. A hinge or slider can be coupled to another (Properties ▸ Coupled): gears (teeth, turning opposite ways), a belt (pulley diameters, the same way), a rack and pinion (pitch radius) or a screw (lead per turn: a nut sliding on a turning screw, or a hinge going in along its axis as it turns); the offset is set so nothing jumps, and couplings follow in motion studies and while a mate is moved. After FreeCAD Assembly's joints; demo --demo joints.
- Drawing additions (Drawing window): a stepped section (the cutting plane steps across at a point along the line; each band cut at its own plane, the cutting line jogged with thick corners), an auxiliary view looking square onto an inclined face (set from the selected planar face; drawn exactly), a broken view of the front view with a band of its length taken out (break lines, its overall length written as it is), locating dimensions as baseline, chain or ordinate (ISO 129-1: values at the ends of extension lines, the origin marked 0), and surface texture (ISO 1302: any process, machined or no removal, with Ra) and weld symbols (ISO 2553: fillet, square butt, single V, single bevel, spot; size, other side, all round) placed on the front, top or left view. After FreeCAD TechDraw and LibreCAD; demo --demo drawing-more.
- Straight skeleton and roofs: a sketch's closed loops (holes too) roofed at a slope (sketch op Roof): every edge moves inward at one speed, the corners trace the skeleton's arcs, edge and split events taken in time order (Felkel and Obdržálek's wavefront), nodes met at one place and time made one; each edge's face lifted by the time the wavefront reaches it, faces exact planes, hips and ridges where they meet, closed underneath. Checked: every face's nodes as far from its edge as their time, the faces tiling the polygon, a convex roof's volume as the integral of the distance in. crates/mesh/src/skeleton.rs; after OpenSCAD's roof; demo --demo roof.
- Create ▸ Relief from image…: a grey picture (PNG, JPEG) or a table of numbers (OpenSCAD surface() files: a row a line, # comments) made a closed solid: its heights on a flat base, each cell split along its flatter diagonal, walls round; or as a lithophane, turned over in tone (dark thick, light thin; preset 100 mm, 0.8 base, 2.4 relief). The picture is averaged down to at most a chosen number of samples along its longer side. crates/mesh/src/relief.rs; JPEG reading added; demo --demo relief.
- Adaptive clearing (CAM ▸ Roughing ▸ Adaptive clearing): the load held at the stepover all the way, no full-width cuts into corners. What is cut at each depth is kept on a grid a twelfth of the tool's radius fine (only cells wholly under the tool count as cut, so no sliver stands between passes); each step the tool turns, from past hard right round to straight back, as far as it takes for the area newly cut to come to the stepover's width times the step, the material on its right (climb). When nothing is left within reach it goes on through what it has cut to the nearest uncut place without lifting, a link that would bite deeper than the load handing over to the steps; it starts from the air clear of the stock, closed pockets on a circle the ramp makes a helix; a pass along the part ends each depth. Open paths are kept as such in G-code (no return to the start, straight down in the air). Checked against offset roughing in the stock simulation: no gouges, no rapids into stock, the same left; the worst step 1.25× the load. After FreeCAD's Adaptive2d, written anew on a grid; demo --demo cam-adaptive.
- Spline continuity in the sketcher: a spline and the line or arc at one of its ends, then Tangent (G1), G2 (the same tangent and curvature) or Free end; the ends are made one point if they are not. The spline is interpolated taking the curve's direction out of the joint as its end derivative, and for G2 the curve's signed curvature as its second (0 from a line, ±1/r from an arc), so it follows as the line or arc moves; kept in the file, through deleting and mirrored or patterned copies. Combs shows each spline's curvature comb. New nurbix_nurbs::fit::interpolate_curve_ends (The NURBS Book 9.2.2, with second derivatives too). After dune3d; demo --demo sketch-g2.
- CAM ▸ Tool library…: your end mills, V-bits and drills with their cutting data (feed, plunge, speed, depth of cut, stepover), kept in ~/.config/nurbix/tools.json; one click puts a tool into the 2.5D, 3-axis finishing or 2D cutting window, its number the T a job changes to. CAM ▸ Save job G-code…: the 2.5D paths, the 3-axis finish and the drilling made so far in one program, changing tools between them (drilling keeping its own changes). 2D cutting ▸ Dogbones in corners (router): at every corner the round cutter cannot reach, a run along the corner's bisector until the cutter touches the corner, so square parts fit.
- Modify ▸ Minkowski sum…: a body swept over a convex one (rounded by a ball, grown by a box) as a new mesh body. A convex body is summed exactly as the hull of the vertex sums, whatever the other's resolution; one that is not convex as itself together with each face swept over the convex one (convex faces whole, others by triangles), which the mesh boolean takes from a convex body of up to 200 corners (a finely tessellated ball is refused there, not given a broken result). New exact quickhull (crates/mesh/src/minkowski.rs); after OpenSCAD's minkowski(); demo --demo minkowski.
- Sketch Fillet and Chamfer now round corners where a line meets an arc or two arcs meet, not only two lines: the fillet's centre where the curves' offsets cross (a line r off, a circle r larger or smaller than the arc, on the side the other curve leaves to), the curves trimmed to where it touches them, held tangent (arc–line tangency to a line; to an arc the two centres in line with the touching point through a construction line), and the horizontal and vertical constraints that held the corner moved to the line's new end, so the fillet follows when the sketch changes; a chamfer cuts r along each, round an arc by its length. Their messages are translated.
- Drawing ▸ Section view A-A ▸ aligned: the cutting line bends at a point by an angle (through a hub to a hole off the line, say); the arm past the bend is cut by its own plane and turned back about the bend into the plane of the first, both drawn and hatched as one section; the cutting line drawn bent, thick at the bend, an arrow square to each arm. Saved with the project; demo --demo drawing-aligned.
- Mesh to solid finds cylinders made of long thin facets and cylinders running tangentially into domes and rounds: a seed's axis point is now the centre of the circle through the edge it shares with a neighbour and the two facets' far corners, seen along the axis (the facets' middles' normal lines missed the axis by a fraction of a millimetre where thin facets meet at a small turn), and every neighbour is tried, the one growing the largest cylinder kept. On the NIST parts 25–93% fewer triangles stay facets (ctc-03 355 → 26, ctc-01 762 → 217, ftc-11 1824 → 128), every solid closed, volumes unchanged.
- Mesh to solid keeps more spheres, cones and tori: the solid with them is checked against the solid without them, both tessellated alike (the check against the mesh refused good solids for the chords' loss on small radii, the same in the solid accepted instead); one that fails is tried again with one kind left out at a time (cones, tori, spheres), only at last with none. NIST ftc-08 now keeps its 15 spheres (889 facets, was 1346), ctc-02 its 45 spheres (4372, was 4725), ctc-04 52 spheres and 8 cones (2374, was 3296); every solid closed, volumes unchanged.
- Imported parts: faces that meet along edges that are one in space but not in the file (a long edge on one side, two on the other) are no longer left with cracks between them: a face's side with another face's rim point on it is split there, kept when it leaves the faces less open (KR600 parts 0–3: 78 open edges each → 0). Import repair also keeps once a face the file gives twice (the same boundary and the same region; the copy kept the one that lets the solid close), applied only when the solid then closes. Probe crates/step/examples/twin_probe.
- What is shown and written out is mended where faces meet: rim points of different faces a hair apart (within 1e-5 of the part's size, a fiftieth of the chords' sag) are made one, and a face's side with another face's rim point on it is split there, kept when fewer edges stay open (counted by exact points). The checks that judge shells, booleans and repairs keep the faces as they mesh alone (healing there had steered the shell to fewer exact faces: FTC-11 45 % → 20.6 %, now 45 % again). Every shell of the comparison set now closes at 1e-7 of its size: Ventilator 1 mm (52.1 % exact, was 1e-6) and 0.5 mm (83.3 %, was 1e-5), CTC-01, CTC-02, FTC-11. Imported corpus: 167 parts close as tessellated (was 166). nurbix_brep::tessellate_part_healed; probe crates/step/examples/shell_gaps.
- Turkish interface: the last untranslated texts translated (stock simulation, CAM and blend statuses, field prefixes such as depth, wall, twist), new bodies named in the interface's language (Kutu 1, Silindir 1), and a test that fails when a text handed to the interface has no Turkish.
- Interface: dark and light themes with accent colours and interface scale (Settings), vector icon set, ribbon with grouped commands that folds to icons on narrow windows, recent files, eye toggle in the tree
- Viewport: view cube whose faces, edges and corners turn the view smoothly, and a floating view bar for fit, shading, edges, grid, projection, section and measuring
- Model tree with body icons and failure colours; foldable property sections; feature names and a few missed statuses and titles in Turkish
- Tool windows open in one place, the viewport's top left, clear of the panels; boolean bodies and history entries named in the interface language
- Responsive layout: the side panels fold away on narrow windows (properties under 1100 px, tree under 820) and slide back with ribbon toggles or a drag
- Welcome card on an empty model with quick starts and recent files; files dropped on the window are opened or imported; the program starts empty instead of on a sample scene
- MCP: extrude and revolve 2D profiles, holes, patterns, copy, rename, interference check, undo, scaling, and tool annotations for clients
- Python: holes, linear and circular patterns, overlap and interference checks, profiles on the three planes, and type hints (nurbix.pyi) for editors
- Release binaries strip their symbols, and the distribution build adds LTO and path remapping
- Ships its third-party notices, tells of newer releases once a day (can be turned off), and is labelled Beta
- Application icon: window and taskbar icon, Windows executable icon, macOS app bundle, Linux desktop entry, logo on the welcome card and in About
- Windows: no console window opens behind the program; commands typed in a terminal still print there
- Session log and crash reports: a failure writes a report and says where it is, and the next start offers it; the log records the version, system and graphics adapter
- Graphics: the program picks the best graphics adapter and falls back to software drawing where there is no usable card; a graphics failure is explained instead of ending silently
- Linux builds run on Ubuntu 22.04, Debian 12 and later, also as an AppImage; one macOS build for Apple Silicon and Intel; every package has a SHA-256 file
- Help menu: the user guide inside the program (searchable, offline), keyboard shortcuts, a ready problem report, update check; symbols that showed as empty boxes (the menu arrow ▸ and others) now draw
- Seven sample projects come with the program, opened from the welcome card or File > Open sample
- Windows installer: Start menu entry, .nbx opened by Nurbix, optional STEP/IGES/STL association, uninstaller, no administrator rights needed; the portable zip stays
- Release process: checklist (docs/RELEASING.md), version and changelog script, release text from the changelog, pre-releases, optional VirusTotal scan
- Quality pass script (scripts/qa.sh); file dialog titles and file type names in the interface language
- Web site, ready to publish once the domain and hosting exist: home, download and privacy pages in English and Turkish
- User guide for new users in English and Turkish, inside the program and on the web site
- Tutorials in English and Turkish on the web site; site pictures from the program; the welcome card no longer covers G-code being viewed; G-code spelled one way in Turkish
- Roadmap page on the web site
- Exact mirror: a mirror copy of a solid is an exact solid (it used to be a mesh), also in MCP (mirror) and Python (Part.mirrored)
- MCP: sections, mass, technical drawings, CAM G-code, mesh repair and smoothing, scan deviation, reliefs, Minkowski sums and roofs for AI assistants
- Python: constrained sketches with the program's solver, sweeps, lofts, pipes, coils and roofs, mesh tools, technical drawings and CAM G-code
- Web site redesigned: dark-first look with self-hosted Inter, NURBS line art hero, tabbed workflow, feature bento, AI/Python terminal, theme switch and mobile menu
- Twisted lofts and other ruled faces between skew lines are tessellated to the deflection (were two triangles a face); boolean robustness measure
- Exact booleans: a tube cut in several places keeps its bands; intersection splines checked between their points against both surfaces (no hooks off the face); synthetic free-form set 72 % -> 92 % exact (159, in progress)
- Exact booleans: two curves of one face pair crossing inside the faces get a vertex (equal cylinders at right angles, pipe tees); tangent and grazing test set (160, in progress)
- Exact booleans: a curved face touching a wall along a line (a cylinder against a wall) is clipped exactly
- Exact booleans: an intersection line passing across a small hole is clipped there (near-tangent drills in NIST test parts)
- Booleans no longer hand on parts that do not close (a wider tolerance tried, else an error); merging edges no longer opens a part (joins all or nowhere, arcs at most half a turn) (161, in progress)
- Exact booleans: edges leaving a vertex tangent to each other told apart further along; cut ends on edges the surfaces only touch along
- Fillets and chamfers of straight or round edges between faces ending on planes edit the B-Rep directly first (no boolean): exact, faster
- A face round a pole whose ring turns back on itself (a ball cut by a twisted face) is tessellated closed: its seam to the pole is laid where it crosses nothing
- Free-form fillets: the rolling ball at an edge's end is checked along the faces' normals (B-spline faces taken on by their tangent planes past their border); fillet measure
- Fillets between free-form faces built on the faces themselves (rolling ball, skinned round, faces cut along the contact curves): 42 of 56 free-form edges exact, was 2
- Direct free-form fillets checked by the side the round lies on (not a triangle volume, too coarse for small rounds): 48 of 56 free-form edges rounded (162 done)
- Rounding several edges at once: two rounds meet at a corner in a mitre (no lip), smooth seams are left out when every edge is picked, chains are rounded once, flat B-spline faces count as planes; pyramid apexes and frustums round
- Edges rounded one at a time meet earlier rounds in mitres (no lip at the corners) (163 done)
- Measure of references to edges surviving edits
- References to edges of sketched extrusions hold when the sketch gains lines
- Large-assembly measures: frame bench in the app and CPU timings
- Large assemblies: 10 000 bodies draw in under 33 ms a frame, picking and refresh fast, files read in the background
- Booleans: cuts across a curved face border reach it
- Booleans: curves of the other solid lying on a face, run along an edge or kept on both sides, stay exact
- Booleans: cuts leaving a face's edge tangent to it stay exact
- Exact booleans: short curves between a corner and an edge found, rounds touching an edge along a stretch, and bands with a notched rim tessellated closed at every fineness
- Open source: Nurbix is now free software under the GNU GPL, version 3 or later (LICENSE, package licence fields, About, welcome card and `nurbix --version` notices, site, guides). CONTRIBUTING.md with a contributor licence agreement (draft), `scripts/public_export.sh` for a history-free public repository with secret and e-mail checks.
- Rounds along arcs and curved edges are built on the faces themselves first: past an arc's ends the ball rolls on round its circle (a hole breaking out of a rim rounds directly), and an edge rounded alone where it runs on smoothly into the next edge stops square to it with a flat cap. Random operation chains: 42 of 50 clean (was 37).
- Licences and safety notes for the open release: the copyright and licence notices of the projects some code follows or adapts (cadrs, SolidCraft, csgrs, openNURBS, FerroJT) in licenses/adapted and THIRD-PARTY-NOTICES.txt; the FEA window and every G-code export say their results must be checked before they are relied on; the privacy page names GitHub as the update check's server; the program's icons and the site's pictures are now in the repository (a clean checkout builds).

### Changed
- Faces on one cylinder or cone also merge into a band when they close round the axis (two half-cylinders become one face), with face and edge merging done from work queues (thousands of faces in a fraction of a second).
- Boolean results come with their faces on one surface merged: an edge or face picked on such a result before may now be one with its neighbour (the Python bracket example's 50 mm upright edges, two pieces before, are now found and rounded).
- Tessellation: a curved face may take up to 2000 lattice cells a direction (250 000 in all)
  instead of 250, so long faces (a coil of several turns) meet the deflection and angle asked;
  faces of up to 250 a direction mesh as before.
- Fillets: circles that a file wrote as NURBS (between coaxial faces) are made exact circles
  first, so the exact rim edits take them (NIST AP242 FTC-07 drill points, CTC-04).
- View ▸ Curvature analysis is now View ▸ Surface analysis.

### Fixed
- Points on a screw surface many turns long are found on the right turn without a hint (a sloping profile line's sweep was laid out a turn off, so cutting a thread gave an inside-out face).
- Chamfers made one after another met at a corner with a step of small faces instead of a mitre: a cutter ended on a bevel made before now reaches that bevel's plane over its whole section.
- DXF and DWG: a LINE with a downward extrusion was mirrored; its points are world points.
- Sketch view: Fit frames large drawings (an imported floor plan stayed zoomed in at 2 px a unit).
- Drawing features: a cone face running to its apex (a drill point) now reaches its apex; its two ends both sat at the hole's floor before, so drill points were never recognised.
- Sketch regions: arcs were taken as whole circles when finding holes, so holes in loops of
  many arcs were lost.
- Sketcher: the Helix operation was picked as Draft.
- A STEP file ending inside an enumeration (`.T`) crashed the reader; damaged STEP and IGES
  files are now tested to be refused or read, never to crash.

## Development milestone (2026-11-07, not released)

The first internal version: NURBS kernel; exact B-Rep with booleans, fillets and chamfers (tangent
chains, variable radius, corner blends), shells; constrained 2D sketches with extrude,
revolve, loft, sweep, pipe and helix; surfaces from curves (skin, Coons, Gordon), G0–G2 blend
and match; assemblies with face, axis, angle and slider mates and a bill of materials;
STEP (AP203/AP214/AP242 with PMI and saved views), IGES, STL, OBJ and 3MF import and export;
technical drawings (SVG/DXF) with automatic dimensions and GD&T; linear static and modal
finite element analysis; 2.5D roughing, rest machining and 3-axis finishing with G-code.
