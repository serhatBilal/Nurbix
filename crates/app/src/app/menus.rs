//! The menu bar. Every entry is a command ([`super::palette::Cmd`]): its name, help and
//! whether it can run come from the command's own tables, the same for the ribbon, the menus,
//! the right-click menu and the command search.

use super::leave::Go;
use super::lessons::At;
use super::palette::{Cmd, COMMANDS};
use super::NurbixApp;
use crate::i18n::{tr, tr_path};
use crate::model::Analysis;
use crate::sketch::{SketchData, SketchOp, SketchPlane};
use crate::sketcher::SketchSession;
use crate::ui::icons::{self, Icon};
use eframe::egui;

/// What a command does, for its tooltip ("" where the name says it).
pub(super) fn help(c: Cmd) -> &'static str {
    match c {
        Cmd::CheckDrawing => "what the drawing lacks, gives twice or shows badly: holes without a size or a place, dimensions given more than once, texts over one another, views off the paper, empty fields",
        Cmd::PrintDrawing => "the sheets of the drawing on paper, at their scale",
        Cmd::Templates => "this project kept as what others begin with, and what every new model starts from",
        Cmd::EdgesLike => "the other edges of the body that are the same picked too, as the rims of all holes of one size",
        Cmd::Halo => "the commands most used for what is picked, in a ring round the pointer: hold the key, move towards one and let go",
        Cmd::Pattern => "copies of the whole selected body, as new bodies",
        Cmd::FeaturePattern => "a cut, boss or hole of the selected body repeated in a row, a grid or a circle, or mirrored, as one step of its history",
        Cmd::Thread => "a modelled ISO metric thread cut from the picked circular edge into its shaft (at the major diameter) or hole (at the tap drill); size and length in Properties",
        Cmd::Hole => "a simple, counterbored, countersunk or tapped ISO metric hole into the selected planar face",
        Cmd::StandardPart => "an ISO bolt, socket screw, nut or washer; pick a hole's wall (F2) to seat it in that hole and the ones like it",
        Cmd::Gears => "two gears that run together (spur, helical, herringbone, ring, rack, bevel, worm): their distance, contact and strength worked out, put in mesh and coupled so that one turns the other",
        Cmd::MachineElement => "bearings, parallel keys, retaining rings, dowel pins and shaft seals; pick a shaft or a bore (F2) to put one there, its keyway or groove cut",
        Cmd::Changes => "what changed between two bodies, or since an earlier state of the project, face by face: new, gone and with another outline, with the volume and mass before and after",
        Cmd::Chain => "how much the distance between two faces of an assembly varies when every part keeps to its tolerances: worst case, likely spread, and which part counts for how much",
        Cmd::SheetMetal => "a flat base with flanges bent from its edges; sizes, bends and the flat pattern in Properties",
        Cmd::ToSheet => "a solid drawn as a block made sheet metal: a flat face becomes the first wall, the edges chosen are bent, and walls that meet without a bend are cut apart",
        Cmd::LoftedSheet => "a sheet from one outline to another in a parallel plane: a hopper, a square mouth going over into a round one; it can be laid flat without being stretched",
        Cmd::EdgeWall => "a wall bent from each picked edge of a sheet: angle, radius and length, narrower than the edge if wanted, the sheet growing by the bend or keeping its size; 180° folds the edge over",
        Cmd::BendLine => "a wall of a sheet bent along a line beside the picked edge, or stepped by two bends there and back",
        Cmd::PunchForm => "dimples, beads, louvers, bridges or collars round a hole punched in the picked wall of a sheet, one or a grid of them; marked in the flat pattern",
        Cmd::SheetTabs => "tabs on the picked edge of a sheet, and slots for them in another body that follow them",
        Cmd::Record => "what you do to the bodies from now on is taken down as steps, to be done again on other bodies, with other values or in many files",
        Cmd::Macros => "the macros there are: their steps, the values they ask for; play them on the bodies picked",
        Cmd::PlayAgain => "the macro played last, on the bodies picked now",
        Cmd::ManyFiles => "opens one file after the other, plays a macro in it if you like, and writes it in another format into a folder",
        Cmd::Team => "who has the project open, comments on it with what is drawn over the view, and its approval; beside the project's file, for everybody who can open it",
        Cmd::Comment => "a comment on a place of the model or on the view, with arrows, boxes and words drawn over it; others see it, and answer",
        Cmd::Pipes => "pipes from opening to opening with their elbows, tees, reducers and flanges, or bent from one tube; they follow the bodies they join, and there is a parts list",
        Cmd::Harness => "connectors, the bundles of wires between them and a wire list: cut lengths, how thick each bundle is, and a flat drawing of the board to make it on",
        Cmd::Hose => "a hose from opening to opening in the shape it takes by itself, as short as its bend radius allows or as long as it is cut, with its fittings or clamps",
        Cmd::Skeleton => "the lines members of a frame stand on: a frame with bays, levels and braces, a truss, or straight lines from point to point; their measures can be parameters",
        Cmd::Frame => "beams, tubes, angles and slotted profiles of the catalogue along the lines and edges picked, mitred, butted or cut to the shape of what they meet, with a cut list",
        Cmd::Gussets => "plates in the corners members meet in, flat or round ones: click the corners, or take all like one; they follow the members",
        Cmd::EndPlates => "caps, plugs and feet with bolt holes on the ends of members",
        Cmd::WeldBeads => "the beads along the seams between solids, found by themselves, with their length and mass; in one run or in stretches",
        Cmd::CuttingPlan => "which pieces of all frames shown are sawn from which bar of the stock, so that as little as can be is left",
        Cmd::FlatPattern => "the selected body laid flat, with its holes and bend lines: sheet metal or any solid that is bent sheet, one read from a file too; seen from the face picked, or its largest",
        Cmd::SheetFromSketch => "sheet metal whose base is the selected sketch's outline (lines, arcs, holes), on its plane; flanges go on its straight edges",
        Cmd::Freeform => "a smooth body that follows a cage of points, edges and faces pulled into shape in the view: grips, housings, mugs; the selected freeform body is taken up again",
        Cmd::Relief => "a grey picture or a table of numbers made a solid: a height map, or a lithophane",
        Cmd::SketchSplit => "lines drawn on the face part it: its pieces take a load, a draft or a round each by itself, the body stays as it is",
        Cmd::SplitFaces => "the faces of the selected body parted where a plane crosses them, the body still one: for draft from a parting line, loads and rounds on part of a face",
        Cmd::Unify => "neighbouring faces of one plane, cylinder or cone made one face, and edges of one line or circle one edge",
        Cmd::Scans => "points measured by a scanner (E57, PLY, PCD, PTX, XYZ) cleaned, laid over one another and onto a body, and made a mesh of",
        Cmd::ScanFaces => "the planes, cylinders and other surfaces a scanned mesh shows, with their sizes; by them it is put on the axes, cut into sketches of lines and arcs, and made a solid",
        Cmd::MeshToSolid => "a closed mesh (STL, OBJ, 3MF, JT) made a solid: its planes, cylinders, cones, spheres and tori exact faces, free-form ones faces of triangles",
        Cmd::Lattice => "a body's inside made of a cell repeated over and over (gyroid, honeycomb, octet struts and others), under a skin or without one: light and stiff, for 3D printing",
        Cmd::Minkowski => "a body swept over a convex one: rounded by a ball, grown by a box",
        Cmd::RepairMesh => "the selected mesh checked and healed: points welded, degenerate and repeated triangles dropped, turned one way and outward, holes filled",
        Cmd::SmoothMesh => "the selected mesh smoothed (Taubin: bumps out, its size kept; open edges stay)",
        Cmd::Sweep => "a flat face, a sketch or curves carried along a smooth curve in space; size, turn and the sketch's dimensions may change along the way by a law",
        Cmd::Loft => "a solid through flat faces one after another (sketches made flat faces, faces of bodies), of any shapes; it follows them",
        Cmd::Component => "the picked bodies made one part: it moves as one, and every copy of it changes with it",
        Cmd::InsertPart => "a project put in as a component: when its file changes, so does it",
        Cmd::EditInPlace => super::components::OPEN_HELP,
        Cmd::NetPoints => "a face pulled into shape by its control points; its edges keep position, tangent plane or curvature",
        Cmd::Knit => "surface bodies sewn where their edges meet, the gaps between them healed and small holes closed: a solid when they close a volume",
        Cmd::OpenGcode => "Read a program back (any CAM system's): preview, report, time, stock",
        Cmd::MachiningJob => "the whole way from the blank to the part: setups, tools and operations, worked out together, checked, played move by move and saved as G-code",
        Cmd::Turning => "a shaft or a bush made on a lathe from bar: facing, drilling, roughing, finishing, grooves, threads and parting off, turned end for end, checked, played and saved as G-code",
        Cmd::WireCutting => "openings and outlines cut by the wire of a wire erosion machine, upright or leaning, in several passes: found by themselves, checked against the part, played and saved as G-code",
        Cmd::Moving => "how the mechanism moves under motors, gravity, loads, springs and friction: speeds, the forces in the joints, the torque and the power it takes, as curves over time",
        Cmd::ToolLibrary => "your tools and their cutting data, put into the CAM windows with one click",
        Cmd::Nesting => "the flat parts and bent sheets of the project laid out on the sheets they are cut from, close together, with a drawing and a program of every sheet and a cutting list",
        Cmd::CuttingData => "spindle speed and feeds for a tool in a material, and the power, the torque and the force they take",
        Cmd::Controllers => "how programs are written for your machine: the tool change, the beginning and the end, cycles, arcs, numbers, each as you want it, with a program to see it in",
        Cmd::SaveJob => "the 2.5D paths, the 3-axis finish and the drilling made so far in one program, changing tools between them",
        Cmd::SimulateStock => "the paths made so far cut a block of stock: material left, gouges, rapids through stock, cuts above the flutes",
        Cmd::Comb => "how the picked curves, or the lines of the picked face, bend: teeth as high as the curvature",
        Cmd::Joins => "whether the faces of a body, or at two picked edges, meet with a gap, at an angle, tangent (G1), with one curvature (G2) or smoother (G3), with the numbers",
        Cmd::Deviation => "a point cloud or mesh (E57, PLY, PCD, XYZ, STL, OBJ) coloured by its distance to the selected body",
        Cmd::LevelOfDetail => "Bodies under 48 pixels on screen drawn coarse, out of view or under a pixel not drawn (bodies shown as they are)",
        Cmd::Mate => "places a body on another by a face, an axis or a sphere of each: pick the two, then how they hold together",
        Cmd::Looks => "what a body or a single face looks like: metal, plastic, glass, wood, a lamp, a color of its own, a pattern in its true size, a picture stuck on",
        Cmd::SeeThrough => "the picked bodies like glass, to see what is behind and in them; again for solid",
        Cmd::Tolerances => "datums, sizes, tolerance frames and notes on the faces of a body: they follow the model and go into STEP files",
        Cmd::ReleaseMate => "the body stops following the face / axis it was mated to",
        Cmd::CutParts => "the picked body cut out of all it goes through, where they stand: a hole drilled through parts put together, there only or in every one of them",
        Cmd::MoveFace => "the picked face moved along its direction or by a vector: the faces round it follow; a hole is resized or moved",
        Cmd::DraftFaces => "planar faces tilted about a neutral plane so the part releases along a pull direction",
        Cmd::FullRound => "the picked narrow face (a rib's top, a disc's rim, a groove's bottom) made the one round that touches it and the faces on both sides of it",
        Cmd::DeleteFace => "the hole, pocket, boss, chamfer or round the picked face belongs to taken away",
        Cmd::Boss => "a screw boss standing on the picked face: a post with a hole and ribs, its draft",
        Cmd::OwnFeature => "a feature of your own, or one that comes with the program (standoff, keyhole, O-ring groove), on the picked face with its values",
        Cmd::MakeFeature => "which bodies of the project are added and which cut where it is placed on a part: it can then be placed like the others",
        Cmd::Lip => "a lip raised from, or a groove cut into, the picked rim of a shelled body",
        Cmd::Mirror => "the body's mirror image joined to it, or as a body that follows it: across a main plane, the flat face picked or a reference plane",
        Cmd::SurfOffset => "the selected surface body's parallel at a distance, as a body that follows it",
        Cmd::Scale => "the selected body made larger or smaller: by one factor, another along each axis, or to a size",
        Cmd::Flex => "the selected body bent, twisted, tapered or drawn out over a stretch of its length: what lies before it stays, what lies after it goes along",
        Cmd::SurfThicken => "the selected surface body made a solid of a thickness, as a step of its history",
        Cmd::SurfExtend => "the surface carried on past the edge picked (E), tangent to it",
        Cmd::SurfTrim => "the selected surface body cut exactly by a surface, a solid or curves laid on it, one side kept; or both surfaces cut and joined",
        Cmd::SurfIntersect => "the exact curves in which the selected body's faces meet another body's, as a body of curves that follows both",
        Cmd::CurvePoints => "a smooth curve in space through points clicked or typed, open or closed: a guide for a loft, the border of a surface",
        Cmd::CurveEquation => "a curve in space by formulas for x, y and z (or radius, angle and z): helices, spirals, waves, involutes; its values can be parameters",
        Cmd::CurveProject => "the picked curves laid onto the selected body along a direction; they follow both",
        Cmd::CurveCombine => "the one curve in space that looks like the selected curves from their side and like another sketch's from its own",
        Cmd::CurveIso => "the parameter line of the picked face at a share of the way across it",
        Cmd::SurfSheet => "the picked curves, or those of the body selected, drawn out along a direction: a sheet, or a solid of what closed ones enclose",
        Cmd::SurfFill => "a surface filling the closed loop of the picked curves, whatever their number: a patch per corner, meeting in the middle",
        Cmd::SurfSkin => "a surface through the picked curves, in the order picked (Shift+click edges in edge mode)",
        Cmd::SurfCoons => "a surface between four picked curves that close a loop",
        Cmd::SurfGordon => "a surface through a net of picked curves running two ways",
        Cmd::SurfBlend => "a surface joining two picked edges, tangent or curvature continuous to both",
        Cmd::SurfMatch => "the first picked surface edge moved onto the second, with its tangent or curvature",
        _ => "",
    }
}

/// What a command waits for, told on its greyed button.
pub(super) fn needs(c: Cmd) -> &'static str {
    match c {
        Cmd::NextProject | Cmd::PreviousProject => "Open a second project first",
        Cmd::CloseProject => "Nothing is open yet",
        Cmd::Shell => "Select a solid with planar faces (optionally pick a face with F2 to open)",
        Cmd::Fillet | Cmd::Chamfer => {
            "Click an edge (View > Select edges) or a face, for all its edges (View > Select faces)"
        }
        Cmd::Lattice => "A solid is needed",
        Cmd::LoftedSheet => "Two outlines are needed: sketches left as curves or as a flat face, or flat faces of bodies",
        Cmd::EdgeWall | Cmd::BendLine | Cmd::SheetTabs => {
            "Click a straight edge of the sheet first"
        }
        Cmd::Thread => "Enable View > Select edges and click an edge",
        Cmd::RoundCorner => "Select edges, then click an edge close to the corner you want",
        Cmd::Hole => "View > Select faces, then click a planar face",
        Cmd::SketchCut
        | Cmd::SketchBoss
        | Cmd::SketchSplit
        | Cmd::MoveFace
        | Cmd::DraftFaces
        | Cmd::DeleteFace
        | Cmd::FullRound
        | Cmd::Boss
        | Cmd::PunchForm
        | Cmd::Lip => "View > Select faces, then click a face",
        Cmd::SurfOffset | Cmd::SurfThicken | Cmd::SurfExtend | Cmd::SurfTrim => {
            "select a surface body (an edge of it for Extend) first"
        }
        Cmd::SurfSkin
        | Cmd::SurfCoons
        | Cmd::SurfGordon
        | Cmd::SurfFill
        | Cmd::SurfSheet
        | Cmd::SurfBlend
        | Cmd::SurfMatch
        | Cmd::ClearCurves => "Shift+click edges in edge mode (E) to pick the curves first",
        Cmd::SurfIntersect => "Select a body first",
        Cmd::CurveCombine => "Select a body of curves first (in the sketch: Operation > Curves)",
        Cmd::CurveProject => {
            "Shift+click curves in edge mode (E), then select the body they go onto"
        }
        Cmd::CurveIso => "View > Select faces, then click a face",
        Cmd::SheetFromSketch => "Select a sketch's body first",
        Cmd::ReleaseMate => "Select a mated body first",
        Cmd::CutParts => "Select the body to cut with first",
        Cmd::Undo | Cmd::Redo | Cmd::Again => "",
        Cmd::EdgesLike => "Pick an edge first",
        Cmd::PrintDrawing | Cmd::CheckDrawing => "Nothing to draw",
        _ => "Select a body first",
    }
}

/// A command's name in a menu: the last part of its place in the menus, and its keys.
pub(super) fn name_and_keys(c: Cmd) -> (String, String) {
    let path = COMMANDS
        .iter()
        .find(|e| e.0 == c)
        .map_or_else(String::new, |e| tr_path(e.1));
    let last = path.rsplit(" > ").next().unwrap_or("").to_string();
    // (what copies and pastes has its keys everywhere)
    let always = match c {
        Cmd::Copy => "Ctrl+C",
        Cmd::Cut => "Ctrl+X",
        Cmd::Paste => "Ctrl+V",
        _ => "",
    };
    let keys = super::palette::cmd_keys(c).or_else(|| crate::keys::Keys::parse(always));
    let keys = keys.map_or(String::new(), |k| k.shown());
    (last, keys)
}

/// A submenu's name, in line with the entries that have an icon.
pub(super) fn sub(name: &str) -> String {
    format!("        {}", tr(name))
}

impl NurbixApp {
    /// `resp` with the command's tooltip: its name and keys, what it does, and, where it
    /// cannot run, what it waits for.
    pub(super) fn cmd_tip(&self, c: Cmd, resp: egui::Response) -> egui::Response {
        let enabled = self.cmd_enabled(c);
        let tip = |ui: &mut egui::Ui| {
            ui.set_max_width(320.0);
            let (name, keys) = name_and_keys(c);
            ui.horizontal(|ui| {
                ui.strong(name);
                if !keys.is_empty() {
                    ui.weak(keys);
                }
            });
            if !help(c).is_empty() {
                ui.label(tr(help(c)));
            }
            if !enabled && !needs(c).is_empty() {
                let pal = crate::ui::palette(ui.ctx());
                ui.colored_label(pal.warn, tr(needs(c)));
            }
        };
        if resp.enabled() {
            resp.on_hover_ui(tip)
        } else {
            resp.on_disabled_hover_ui(tip)
        }
    }

    /// Menu entries for `cmds`, each run when clicked.
    pub(super) fn items(&mut self, ui: &mut egui::Ui, cmds: &[Cmd]) {
        for &c in cmds {
            self.item(ui, c, None);
        }
    }

    /// A menu entry: icon (or a tick where the command is a switch that is on), name, keys.
    pub(super) fn item(&mut self, ui: &mut egui::Ui, c: Cmd, icon: Option<Icon>) {
        let (mut name, keys) = name_and_keys(c);
        if let (Cmd::Again, Some(last)) = (c, self.last_cmd) {
            name = format!("{name}: {}", name_and_keys(last).0);
        }
        let enabled = self.cmd_enabled(c);
        let on = self.cmd_on(c);
        let pal = crate::ui::palette(ui.ctx());
        let resp = ui.add_enabled(
            enabled,
            egui::Button::new(format!("        {name}"))
                .shortcut_text(keys)
                .min_size(egui::vec2(210.0, 24.0)),
        );
        let at = egui::Rect::from_center_size(
            egui::pos2(resp.rect.left() + 14.0, resp.rect.center().y),
            egui::vec2(16.0, 16.0),
        );
        let mark = if on { Some(Icon::Check) } else { icon };
        if let Some(i) = mark {
            let color = if !enabled {
                pal.text_faint.gamma_multiply(0.6)
            } else if on {
                pal.accent
            } else {
                pal.text
            };
            icons::paint(ui.painter(), at, i, color);
        }
        if self.lesson_at() == At::Do(c) {
            crate::ui::strip::ring(ui, resp.rect);
        }
        let resp = self.cmd_tip(c, resp);
        if resp.clicked() {
            ui.close();
            self.run_cmd(c);
        }
    }

    /// Starts a sketch on `plane`.
    pub(super) fn sketch_on(&mut self, plane: SketchPlane) {
        self.sketch = Some(SketchSession::new(
            SketchData::new(plane),
            None,
            SketchOp::Extrude { depth: 5.0 },
        ));
        if let Some(s) = &mut self.sketch {
            s.first = self.bodies.is_empty();
        }
        self.status =
            tr("Sketch: draw with Line / Rectangle / Circle, add constraints, then Finish").into();
    }

    /// The planes a sketch can lie on: the three main ones, and the reference planes.
    pub(super) fn sketch_planes_menu(&mut self, ui: &mut egui::Ui) {
        self.item(ui, Cmd::SketchXy, Some(Icon::SketchXy));
        self.item(ui, Cmd::SketchXz, Some(Icon::SketchXz));
        self.item(ui, Cmd::SketchYz, Some(Icon::SketchYz));
        let planes: Vec<(String, u64, SketchPlane)> = self
            .settings
            .references
            .iter()
            .filter_map(|r| r.kind.sketch_plane().map(|p| (r.name.clone(), r.id, p)))
            .collect();
        if !planes.is_empty() {
            ui.separator();
        }
        for (name, id, plane) in planes {
            if ui.button(format!("        {name}")).clicked() {
                self.sketch_on(plane);
                if let Some(s) = &mut self.sketch {
                    let was = crate::place::flat(&plane);
                    s.data.base = Some(crate::place::Base::Plane { id, was });
                }
                ui.close();
            }
        }
    }

    pub(super) fn menu_bar(&mut self, ui: &mut egui::Ui) {
        egui::MenuBar::new().ui(ui, |ui| {
            ui.menu_button(tr("File"), |ui| {
                self.items(ui, &[Cmd::New, Cmd::OpenProject]);
                self.sample_and_recent_menus(ui);
                self.items(
                    ui,
                    &[
                        Cmd::Save,
                        Cmd::SaveAs,
                        Cmd::CloseProject,
                        Cmd::Templates,
                        Cmd::Revisions,
                        Cmd::Team,
                    ],
                );
                ui.separator();
                self.items(ui, &[Cmd::Import, Cmd::ManyFiles]);
                ui.menu_button(sub("Export"), |ui| {
                    self.items(
                        ui,
                        &[
                            Cmd::ExportStep,
                            Cmd::ExportIges,
                            Cmd::ExportSat,
                            Cmd::ExportStl,
                            Cmd::Export3mf,
                            Cmd::ExportObj,
                            Cmd::ExportGlb,
                            Cmd::ExportPdf3d,
                            Cmd::ExportPage,
                        ],
                    );
                });
                ui.separator();
                self.items(
                    ui,
                    &[Cmd::ExportDrawing, Cmd::CheckDrawing, Cmd::PrintDrawing],
                );
            });
            ui.menu_button(tr("Edit"), |ui| {
                self.items(ui, &[Cmd::Undo, Cmd::Redo, Cmd::Again]);
                ui.separator();
                self.items(
                    ui,
                    &[Cmd::Cut, Cmd::Copy, Cmd::Paste, Cmd::Duplicate, Cmd::Delete],
                );
                ui.separator();
                self.items(
                    ui,
                    &[
                        Cmd::Parameters,
                        Cmd::Family,
                        Cmd::MakeFeature,
                        Cmd::Settings,
                    ],
                );
            });
            ui.menu_button(tr("Create"), |ui| {
                ui.menu_button(sub("Sketch on plane"), |ui| self.sketch_planes_menu(ui));
                self.items(ui, &[Cmd::Reference]);
                self.item(ui, Cmd::Loft, Some(Icon::Loft));
                self.item(ui, Cmd::Sweep, Some(Icon::Sweep));
                ui.separator();
                for (c, i) in [
                    (Cmd::AddBox, Icon::Box),
                    (Cmd::AddCylinder, Icon::Cylinder),
                    (Cmd::AddSphere, Icon::Sphere),
                    (Cmd::AddCone, Icon::Cone),
                    (Cmd::AddTorus, Icon::Torus),
                    (Cmd::Freeform, Icon::Freeform),
                ] {
                    self.item(ui, c, Some(i));
                }
                ui.separator();
                self.items(
                    ui,
                    &[
                        Cmd::StandardPart,
                        Cmd::Gears,
                        Cmd::MachineElement,
                        Cmd::Relief,
                    ],
                );
                ui.menu_button(sub("Sheet metal"), |ui| {
                    for (c, i) in [
                        (Cmd::SheetMetal, Icon::Sheet),
                        (Cmd::SheetFromSketch, Icon::Sketch),
                        (Cmd::ToSheet, Icon::ToSheet),
                        (Cmd::LoftedSheet, Icon::LoftedSheet),
                    ] {
                        self.item(ui, c, Some(i));
                    }
                    ui.separator();
                    for (c, i) in [
                        (Cmd::EdgeWall, Icon::EdgeWall),
                        (Cmd::BendLine, Icon::BendLine),
                        (Cmd::SheetTabs, Icon::SheetTabs),
                        (Cmd::PunchForm, Icon::PunchForm),
                    ] {
                        self.item(ui, c, Some(i));
                    }
                    ui.separator();
                    self.item(ui, Cmd::FlatPattern, Some(Icon::Unfold));
                });
                ui.menu_button(sub("Frames"), |ui| {
                    self.item(ui, Cmd::Skeleton, Some(Icon::Skeleton));
                    self.item(ui, Cmd::Frame, Some(Icon::Frame));
                    ui.separator();
                    self.item(ui, Cmd::Gussets, Some(Icon::Gusset));
                    self.item(ui, Cmd::EndPlates, Some(Icon::EndPlate));
                    self.item(ui, Cmd::WeldBeads, Some(Icon::Weld));
                    ui.separator();
                    self.item(ui, Cmd::CuttingPlan, Some(Icon::CutPlan));
                });
                self.item(ui, Cmd::Pipes, Some(Icon::Pipes));
                self.item(ui, Cmd::Hose, Some(Icon::Hose));
                self.item(ui, Cmd::Harness, Some(Icon::Harness));
                ui.separator();
                ui.menu_button(sub("Curves in space"), |ui| {
                    self.items(
                        ui,
                        &[
                            Cmd::CurvePoints,
                            Cmd::CurveEquation,
                            Cmd::CurveProject,
                            Cmd::SurfIntersect,
                            Cmd::CurveCombine,
                            Cmd::CurveIso,
                        ],
                    );
                });
                ui.menu_button(sub("Surface from curves"), |ui| {
                    self.surface_curves_menu(ui);
                });
                ui.menu_button(sub("Surface tools"), |ui| {
                    self.items(
                        ui,
                        &[
                            Cmd::SurfOffset,
                            Cmd::SurfThicken,
                            Cmd::SurfExtend,
                            Cmd::SurfTrim,
                            Cmd::NetPoints,
                            Cmd::Knit,
                        ],
                    );
                });
            });
            ui.menu_button(tr("Modify"), |ui| {
                for (c, i) in [(Cmd::Fillet, Icon::Fillet), (Cmd::Chamfer, Icon::Chamfer)] {
                    self.item(ui, c, Some(i));
                }
                self.items(ui, &[Cmd::RoundCorner]);
                self.item(ui, Cmd::FullRound, Some(Icon::FullRound));
                for (c, i) in [
                    (Cmd::Shell, Icon::Shell),
                    (Cmd::Lattice, Icon::Lattice),
                    (Cmd::Hole, Icon::Hole),
                    (Cmd::Thread, Icon::Thread),
                ] {
                    self.item(ui, c, Some(i));
                }
                self.items(ui, &[Cmd::SketchCut, Cmd::SketchBoss]);
                self.item(ui, Cmd::SketchSplit, Some(Icon::SplitFace));
                ui.separator();
                self.items(ui, &[Cmd::MoveFace, Cmd::DraftFaces, Cmd::DeleteFace]);
                self.items(ui, &[Cmd::Boss, Cmd::Lip, Cmd::OwnFeature]);
                ui.separator();
                self.item(ui, Cmd::Looks, Some(Icon::Brush));
                ui.separator();
                self.item(ui, Cmd::Move, Some(Icon::Move));
                self.item(ui, Cmd::Scale, Some(Icon::Scale));
                self.item(ui, Cmd::Flex, Some(Icon::Flex));
                self.items(ui, &[Cmd::Pattern, Cmd::FeaturePattern]);
                self.item(ui, Cmd::Mirror, Some(Icon::Mirror));
                ui.menu_button(sub("Mirror copy"), |ui| {
                    self.items(ui, &[Cmd::MirrorX, Cmd::MirrorY, Cmd::MirrorZ]);
                });
                ui.separator();
                self.item(ui, Cmd::Boolean, Some(Icon::Boolean));
                self.items(ui, &[Cmd::Split]);
                self.item(ui, Cmd::SplitFaces, Some(Icon::SplitFace));
                self.items(ui, &[Cmd::Unify, Cmd::Mold]);
                ui.separator();
                self.item(ui, Cmd::Scans, Some(Icon::Scan));
                self.item(ui, Cmd::ScanFaces, Some(Icon::ScanFaces));
                self.items(
                    ui,
                    &[
                        Cmd::MeshToSolid,
                        Cmd::RepairMesh,
                        Cmd::SmoothMesh,
                        Cmd::Minkowski,
                    ],
                );
            });
            ui.menu_button(tr("Assembly"), |ui| {
                self.items(ui, &[Cmd::Component, Cmd::InsertPart, Cmd::EditInPlace]);
                ui.separator();
                self.items(ui, &[Cmd::Mate, Cmd::ReleaseMate]);
                ui.separator();
                self.item(ui, Cmd::Mirror, Some(Icon::Mirror));
                self.item(ui, Cmd::CutParts, Some(Icon::Boolean));
                ui.separator();
                self.items(ui, &[Cmd::StandardPart, Cmd::Gears, Cmd::MachineElement]);
                ui.separator();
                self.items(ui, &[Cmd::Moving]);
                ui.separator();
                self.items(ui, &[Cmd::Interference, Cmd::Explode, Cmd::Bom]);
            });
            ui.menu_button("CAM", |ui| {
                self.items(
                    ui,
                    &[
                        Cmd::Roughing,
                        Cmd::Finishing25,
                        Cmd::Finishing,
                        Cmd::Drilling,
                        Cmd::Cut2d,
                        Cmd::Nesting,
                        Cmd::VCarve,
                    ],
                );
                ui.separator();
                self.items(
                    ui,
                    &[
                        Cmd::MachiningJob,
                        Cmd::Turning,
                        Cmd::WireCutting,
                        Cmd::ToolLibrary,
                        Cmd::CuttingData,
                        Cmd::Controllers,
                        Cmd::SimulateStock,
                        Cmd::SaveJob,
                        Cmd::OpenGcode,
                    ],
                );
            });
            ui.menu_button(tr("Analysis"), |ui| {
                self.items(ui, &[Cmd::Fea]);
                ui.separator();
                self.items(
                    ui,
                    &[
                        Cmd::Measure,
                        Cmd::Section,
                        Cmd::Interference,
                        Cmd::Chain,
                        Cmd::Changes,
                        Cmd::Deviation,
                        Cmd::Rules,
                    ],
                );
                ui.separator();
                self.items(ui, &[Cmd::Zebra, Cmd::Comb, Cmd::Joins]);
                ui.menu_button(sub("Surface analysis"), |ui| self.analysis_menu(ui));
            });
            ui.menu_button(tr("Plugins"), |ui| self.plugins_menu(ui));
            ui.menu_button(tr("View"), |ui| {
                self.items(
                    ui,
                    &[
                        Cmd::FitAll,
                        Cmd::Isometric,
                        Cmd::Front,
                        Cmd::Right,
                        Cmd::Top,
                        Cmd::Orthographic,
                    ],
                );
                ui.separator();
                self.items(
                    ui,
                    &[
                        Cmd::ShadedFaces,
                        Cmd::Edges,
                        Cmd::Grid,
                        Cmd::Pmi,
                        Cmd::PmiList,
                        Cmd::Tolerances,
                    ],
                );
                self.saved_views_menu(ui);
                self.items(ui, &[Cmd::LevelOfDetail]);
                ui.separator();
                self.items(
                    ui,
                    &[
                        Cmd::SelectFaces,
                        Cmd::SelectEdges,
                        Cmd::EdgesLike,
                        Cmd::Halo,
                    ],
                );
                ui.separator();
                self.items(ui, &[Cmd::SeeThrough, Cmd::Explode, Cmd::Render, Cmd::Film]);
                ui.separator();
                self.item(ui, Cmd::Comment, Some(Icon::Comment));
                ui.separator();
                self.items(ui, &[Cmd::ToggleTree, Cmd::ToggleProps, Cmd::ToggleTheme]);
                self.items(ui, &[Cmd::NextProject, Cmd::PreviousProject]);
            });
            ui.menu_button(tr("Help"), |ui| self.help_menu(ui));
            self.bar_buttons(ui);
        });
    }

    fn sample_and_recent_menus(&mut self, ui: &mut egui::Ui) {
        ui.menu_button(sub("New from template"), |ui| self.templates_menu(ui));
        ui.menu_button(sub("Open sample"), |ui| {
            for (k, s) in super::samples::SAMPLES.iter().enumerate() {
                if ui.button(tr(s.name)).on_hover_text(tr(s.what)).clicked() {
                    ui.close();
                    self.leave(Go::Sample(k));
                }
            }
        });
        let recent = crate::prefs::recent();
        ui.add_enabled_ui(!recent.is_empty(), |ui| {
            ui.menu_button(sub("Open recent"), |ui| {
                for p in recent {
                    let name = p.file_name().map_or_else(
                        || p.display().to_string(),
                        |n| n.to_string_lossy().into_owned(),
                    );
                    let r = ui.button(name).on_hover_text(p.display().to_string());
                    if r.clicked() {
                        ui.close();
                        self.leave(Go::File(p));
                    }
                }
            });
        });
    }

    fn analysis_menu(&mut self, ui: &mut egui::Ui) {
        for (label, a) in [
            ("Off", Analysis::Off),
            ("Gaussian curvature", Analysis::Gaussian),
            ("Mean curvature", Analysis::Mean),
            ("Draft", Analysis::Draft),
        ] {
            if ui.radio_value(&mut self.analysis, a, tr(label)).clicked() {
                self.upload_pending = true;
                ui.close();
            }
        }
    }

    fn plugins_menu(&mut self, ui: &mut egui::Ui) {
        self.items(ui, &[Cmd::Record, Cmd::Macros, Cmd::PlayAgain]);
        self.macros_menu(ui);
        ui.separator();
        self.items(ui, &[Cmd::Plugins]);
        let found = crate::plugins::folder()
            .map(|d| crate::plugins::discover(&d).0)
            .unwrap_or_default();
        if !found.is_empty() {
            ui.separator();
        }
        for p in found.into_iter().filter(|p| p.enabled) {
            let busy = self.plugin_job.is_some();
            if ui
                .add_enabled(!busy, egui::Button::new(&p.name))
                .on_hover_text(&p.description)
                .clicked()
            {
                ui.close();
                self.when_built(move |app| app.run_plugin(p));
            }
        }
    }

    /// The saved views of the bodies with PMI, in the order of the bodies.
    fn saved_views_menu(&mut self, ui: &mut egui::Ui) {
        let views: Vec<(u64, usize, String)> = self
            .bodies
            .iter()
            .filter_map(|b| Some((b, self.pmi_shown.get(&b.id)?)))
            .flat_map(|(b, p)| {
                p.views
                    .iter()
                    .enumerate()
                    .map(move |(vi, v)| (b.id, vi, format!("{}: {}", b.name, v.name)))
            })
            .collect();
        if views.is_empty() {
            return;
        }
        ui.menu_button(sub("Saved views"), |ui| {
            if ui
                .radio(self.pmi_view.is_none(), tr("All annotations"))
                .clicked()
            {
                self.set_saved_view(None);
                ui.close();
            }
            for (id, vi, label) in views {
                if ui.radio(self.pmi_view == Some((id, vi)), label).clicked() {
                    self.show_pmi = true;
                    self.set_saved_view(Some((id, vi)));
                    ui.close();
                }
            }
        });
    }

    fn help_menu(&mut self, ui: &mut egui::Ui) {
        ui.menu_button(sub("Lessons"), |ui| {
            for (k, l) in super::lessons::LESSONS.iter().enumerate() {
                if ui.button(tr(l.name)).on_hover_text(tr(l.what)).clicked() {
                    ui.close();
                    self.leave(Go::Lesson(k));
                }
            }
        });
        self.items(ui, &[Cmd::Guide, Cmd::Shortcuts, Cmd::Report]);
        if let Some(site) = crate::links::SITE {
            if ui.button(sub("Web site")).clicked() {
                ui.close();
                crate::links::open(site);
            }
        }
        if ui
            .add_enabled(
                self.update_rx.is_none(),
                egui::Button::new(sub("Check for updates")),
            )
            .clicked()
        {
            ui.close();
            self.update_note = None;
            self.update_rx = crate::update::start(true);
            self.about_open = true;
        }
        ui.separator();
        ui.menu_button(sub("Language"), |ui| {
            use crate::i18n::Lang;
            let now = crate::i18n::lang();
            for (l, name) in [(Lang::En, "English"), (Lang::Tr, "Türkçe")] {
                if ui.radio(now == l, name).clicked() && now != l {
                    // kept for the next start; every text follows from the next frame
                    crate::i18n::set_lang(l);
                    crate::i18n::save_lang(l);
                    ui.close();
                }
            }
        });
        self.items(ui, &[Cmd::About]);
    }
}
