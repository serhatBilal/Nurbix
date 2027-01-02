//! The ribbon under the menu bar: the commands in tabs, grouped, each an icon with its name
//! under it ([`crate::ui::strip`]). While a sketch is drawn its own tab stands in their place.
//! Also what stands at the right of the menu bar and of the tabs, and the Settings window.

use super::lessons::At;
use super::palette::Cmd;
use super::NurbixApp;
use crate::i18n::{tf, tr};
use crate::ui::icons::{self, Icon};
use crate::ui::strip::{self, Btn, Group, Host};
use crate::ui::theme::{Mode, Theme, ACCENTS};
use eframe::egui::{self, vec2, Vec2};

/// What a button of the ribbon does: a command, or a menu of several.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum Act {
    Run(Cmd),
    /// The planes to sketch on.
    Planes,
    /// These commands, with their icons.
    List(&'static [(Cmd, Icon)]),
    /// Surfaces made from the picked curves.
    Curves,
}

/// A ribbon button: what it does, icon and short name.
type Item = (Act, Icon, &'static str);

/// A group of a tab: its name and its buttons.
type Section = (&'static str, Vec<Item>);

/// The tabs: their names, and the groups of each.
fn tabs() -> Vec<(&'static str, Vec<Section>)> {
    use Act::{Curves, List, Planes, Run};
    vec![
        (
            "Model",
            vec![
                (
                    "Sketch",
                    vec![
                        (Planes, Icon::Sketch, "Sketch"),
                        (Run(Cmd::SketchBoss), Icon::Plane, "Boss"),
                        (Run(Cmd::SketchCut), Icon::Pocket, "Cut"),
                    ],
                ),
                (
                    "Create",
                    vec![
                        (Run(Cmd::AddBox), Icon::Box, "Box"),
                        (Run(Cmd::AddCylinder), Icon::Cylinder, "Cylinder"),
                        (
                            List(&[
                                (Cmd::AddSphere, Icon::Sphere),
                                (Cmd::AddCone, Icon::Cone),
                                (Cmd::AddTorus, Icon::Torus),
                                (Cmd::Relief, Icon::Relief),
                            ]),
                            Icon::Sphere,
                            "Other",
                        ),
                        (Run(Cmd::Freeform), Icon::Freeform, "Freeform"),
                    ],
                ),
                (
                    "Modify",
                    vec![
                        (Run(Cmd::Fillet), Icon::Fillet, "Fillet"),
                        (Run(Cmd::Chamfer), Icon::Chamfer, "Chamfer"),
                        (Run(Cmd::Shell), Icon::Shell, "Shell"),
                        (Run(Cmd::Lattice), Icon::Lattice, "Lattice"),
                        (Run(Cmd::Hole), Icon::Hole, "Hole"),
                        (Run(Cmd::Thread), Icon::Thread, "Thread"),
                        (
                            List(&[
                                (Cmd::MoveFace, Icon::MoveFace),
                                (Cmd::DraftFaces, Icon::Draft),
                                (Cmd::DeleteFace, Icon::Cross),
                                (Cmd::Boss, Icon::Plane),
                                (Cmd::OwnFeature, Icon::StandardPart),
                                (Cmd::Lip, Icon::Shell),
                                (Cmd::RoundCorner, Icon::Fillet),
                                (Cmd::FullRound, Icon::FullRound),
                            ]),
                            Icon::MoveFace,
                            "Face",
                        ),
                    ],
                ),
                (
                    "Place",
                    vec![
                        (Run(Cmd::Move), Icon::Move, "Move"),
                        (Run(Cmd::Scale), Icon::Scale, "Scale"),
                        (Run(Cmd::Flex), Icon::Flex, "Flex"),
                        (
                            List(&[
                                (Cmd::Pattern, Icon::Pattern),
                                (Cmd::FeaturePattern, Icon::Pattern),
                            ]),
                            Icon::Pattern,
                            "Pattern",
                        ),
                        (
                            List(&[
                                (Cmd::Mirror, Icon::Mirror),
                                (Cmd::MirrorX, Icon::SketchYz),
                                (Cmd::MirrorY, Icon::SketchXz),
                                (Cmd::MirrorZ, Icon::SketchXy),
                            ]),
                            Icon::Mirror,
                            "Mirror",
                        ),
                    ],
                ),
                (
                    "Bodies",
                    vec![
                        (Run(Cmd::Boolean), Icon::Boolean, "Boolean"),
                        (Run(Cmd::Split), Icon::Split, "Split"),
                        (Run(Cmd::SplitFaces), Icon::SplitFace, "Split faces"),
                        (Run(Cmd::Mold), Icon::Mold, "Mold"),
                    ],
                ),
                (
                    "Construct",
                    vec![
                        (Run(Cmd::Reference), Icon::Axes, "Reference"),
                        (Run(Cmd::Parameters), Icon::Parameters, "Parameters"),
                        (Run(Cmd::Family), Icon::Bom, "Family"),
                    ],
                ),
            ],
        ),
        (
            "Assembly",
            vec![
                (
                    "Components",
                    vec![
                        (Run(Cmd::Component), Icon::Component, "Component"),
                        (Run(Cmd::InsertPart), Icon::Import, "Part file"),
                        (Run(Cmd::EditInPlace), Icon::Pencil, "Edit in place"),
                    ],
                ),
                (
                    "Mates",
                    vec![
                        (Run(Cmd::Mate), Icon::Mate, "Mate"),
                        (Run(Cmd::ReleaseMate), Icon::Cross, "Release"),
                    ],
                ),
                (
                    "Parts",
                    vec![
                        (Run(Cmd::Import), Icon::Import, "Import"),
                        (Run(Cmd::StandardPart), Icon::StandardPart, "Standard"),
                        (Run(Cmd::Gears), Icon::Gear, "Gears"),
                        (Run(Cmd::MachineElement), Icon::Bearing, "Elements"),
                        (Run(Cmd::Move), Icon::Move, "Move"),
                        (Run(Cmd::Duplicate), Icon::Copy, "Duplicate"),
                        (Run(Cmd::Pattern), Icon::Pattern, "Pattern"),
                        (Run(Cmd::Mirror), Icon::Mirror, "Mirror"),
                        (Run(Cmd::CutParts), Icon::Boolean, "Cut through"),
                    ],
                ),
                (
                    "Motion",
                    vec![(Run(Cmd::Moving), Icon::Motion, "Simulate motion")],
                ),
                (
                    "Inspect",
                    vec![
                        (Run(Cmd::Interference), Icon::Interference, "Interference"),
                        (Run(Cmd::Explode), Icon::Explode, "Exploded"),
                        (Run(Cmd::Bom), Icon::Bom, "Parts list"),
                    ],
                ),
            ],
        ),
        (
            "Surface",
            vec![
                (
                    "Curves",
                    vec![
                        (Run(Cmd::SelectEdges), Icon::EdgePick, "Pick edges"),
                        (Run(Cmd::CurvePoints), Icon::SkSpline, "Spline"),
                        (Run(Cmd::CurveEquation), Icon::Equation, "Equation"),
                        (Run(Cmd::CurveProject), Icon::SkProject, "Project"),
                        (Run(Cmd::SurfIntersect), Icon::Boolean, "Intersect"),
                        (Run(Cmd::CurveCombine), Icon::SkCombs, "Combine"),
                        (Run(Cmd::CurveIso), Icon::Zebra, "On face"),
                        (Curves, Icon::Loft, "From curves"),
                    ],
                ),
                (
                    "Surfaces",
                    vec![
                        (Run(Cmd::SurfOffset), Icon::SkOffset, "Offset"),
                        (Run(Cmd::SurfThicken), Icon::Thicken, "Thicken"),
                        (Run(Cmd::SurfExtend), Icon::SkExtend, "Extend"),
                        (Run(Cmd::SurfTrim), Icon::SkTrim, "Trim"),
                        (Run(Cmd::NetPoints), Icon::NetPoints, "Shape"),
                        (Run(Cmd::Knit), Icon::Knit, "Knit"),
                        (Run(Cmd::Loft), Icon::Loft, "Loft"),
                        (Run(Cmd::Sweep), Icon::Sweep, "Sweep"),
                        (Run(Cmd::Unify), Icon::Unify, "Unify"),
                    ],
                ),
                (
                    "Quality",
                    vec![
                        (Run(Cmd::Zebra), Icon::Zebra, "Zebra"),
                        (Run(Cmd::Comb), Icon::SkCombs, "Comb"),
                        (Run(Cmd::Joins), Icon::SkSmooth, "Joins"),
                        (Run(Cmd::Gaussian), Icon::Curvature, "Curvature"),
                        (Run(Cmd::Draft), Icon::Draft, "Draft"),
                        (Run(Cmd::AnalysisOff), Icon::Shaded, "Plain"),
                    ],
                ),
            ],
        ),
        (
            "Sheet metal",
            vec![
                (
                    "Base",
                    vec![
                        (Run(Cmd::SheetMetal), Icon::Sheet, "Flanged base"),
                        (Run(Cmd::SheetFromSketch), Icon::Sketch, "From sketch"),
                        (Run(Cmd::ToSheet), Icon::ToSheet, "From solid"),
                        (Run(Cmd::LoftedSheet), Icon::LoftedSheet, "Between outlines"),
                    ],
                ),
                (
                    "Bend",
                    vec![
                        (Run(Cmd::SelectEdges), Icon::EdgePick, "Pick edges"),
                        (Run(Cmd::EdgeWall), Icon::EdgeWall, "Edge wall"),
                        (Run(Cmd::BendLine), Icon::BendLine, "Bend, step"),
                        (Run(Cmd::SheetTabs), Icon::SheetTabs, "Tabs"),
                    ],
                ),
                (
                    "Punch and cut",
                    vec![
                        (Run(Cmd::PunchForm), Icon::PunchForm, "Form"),
                        (Run(Cmd::SketchCut), Icon::Pocket, "Cut"),
                        (Run(Cmd::Hole), Icon::Hole, "Hole"),
                    ],
                ),
                (
                    "Lay flat",
                    vec![
                        (Run(Cmd::FlatPattern), Icon::Unfold, "Flat pattern"),
                        (Run(Cmd::ExportDrawing), Icon::Drawing, "Drawing"),
                    ],
                ),
            ],
        ),
        (
            "Frames",
            vec![
                (
                    "Lines",
                    vec![
                        (Run(Cmd::Skeleton), Icon::Skeleton, "Frame, truss"),
                        (Run(Cmd::SelectEdges), Icon::EdgePick, "Pick edges"),
                    ],
                ),
                (
                    "Members",
                    vec![
                        (Run(Cmd::Frame), Icon::Frame, "Members"),
                        (Run(Cmd::SketchCut), Icon::Pocket, "Cut"),
                        (Run(Cmd::Hole), Icon::Hole, "Hole"),
                    ],
                ),
                (
                    "Put together",
                    vec![
                        (Run(Cmd::Gussets), Icon::Gusset, "Gussets"),
                        (Run(Cmd::EndPlates), Icon::EndPlate, "End plates"),
                        (Run(Cmd::WeldBeads), Icon::Weld, "Welds"),
                    ],
                ),
                (
                    "Documents",
                    vec![
                        (Run(Cmd::ExportDrawing), Icon::Drawing, "Drawing"),
                        (Run(Cmd::CuttingPlan), Icon::CutPlan, "Cutting plan"),
                        (Run(Cmd::Bom), Icon::Bom, "Parts list"),
                    ],
                ),
            ],
        ),
        (
            "Piping",
            vec![
                (
                    "Lay",
                    vec![
                        (Run(Cmd::Pipes), Icon::Pipes, "Pipes"),
                        (Run(Cmd::Hose), Icon::Hose, "Hose"),
                        (Run(Cmd::Harness), Icon::Harness, "Cable harness"),
                        (Run(Cmd::CurvePoints), Icon::SkSpline, "Spline"),
                    ],
                ),
                (
                    "Connections",
                    vec![
                        (Run(Cmd::Hole), Icon::Hole, "Hole"),
                        (Run(Cmd::StandardPart), Icon::StandardPart, "Standard"),
                    ],
                ),
                (
                    "Documents",
                    vec![
                        (Run(Cmd::ExportDrawing), Icon::Drawing, "Drawing"),
                        (Run(Cmd::Bom), Icon::Bom, "Parts list"),
                    ],
                ),
            ],
        ),
        (
            "Mesh",
            vec![(
                "Mesh",
                vec![
                    (Run(Cmd::Scans), Icon::Scan, "Scans"),
                    (Run(Cmd::ScanFaces), Icon::ScanFaces, "Scan faces"),
                    (Run(Cmd::MeshToSolid), Icon::MeshSolid, "To solid"),
                    (Run(Cmd::RepairMesh), Icon::MeshRepair, "Repair"),
                    (Run(Cmd::SmoothMesh), Icon::Shaded, "Smooth"),
                    (Run(Cmd::Deviation), Icon::Deviation, "Deviation"),
                    (Run(Cmd::Relief), Icon::Relief, "Relief"),
                    (Run(Cmd::Minkowski), Icon::Minkowski, "Minkowski"),
                ],
            )],
        ),
        (
            "Analysis",
            vec![
                (
                    "Inspect",
                    vec![
                        (Run(Cmd::Measure), Icon::Measure, "Measure"),
                        (Run(Cmd::Section), Icon::Section, "Section view"),
                        (Run(Cmd::Interference), Icon::Interference, "Interference"),
                        (Run(Cmd::Chain), Icon::Chain, "Tolerances"),
                        (Run(Cmd::Changes), Icon::Changes, "Compare"),
                        (Run(Cmd::Rules), Icon::Check, "Rules"),
                    ],
                ),
                (
                    "Surfaces",
                    vec![
                        (Run(Cmd::Zebra), Icon::Zebra, "Zebra"),
                        (Run(Cmd::Comb), Icon::SkCombs, "Comb"),
                        (Run(Cmd::Joins), Icon::SkSmooth, "Joins"),
                        (Run(Cmd::Gaussian), Icon::Curvature, "Curvature"),
                        (Run(Cmd::Draft), Icon::Draft, "Draft"),
                        (Run(Cmd::AnalysisOff), Icon::Shaded, "Plain"),
                    ],
                ),
                ("Simulation", vec![(Run(Cmd::Fea), Icon::Fea, "Strength")]),
            ],
        ),
        (
            "Drawing",
            vec![(
                "Documents",
                vec![
                    (Run(Cmd::ExportDrawing), Icon::Drawing, "Drawing"),
                    (Run(Cmd::Tolerances), Icon::Tolerance, "Tolerances"),
                    (Run(Cmd::PmiList), Icon::Gcode, "PMI"),
                    (Run(Cmd::Bom), Icon::Bom, "Parts list"),
                    (Run(Cmd::Looks), Icon::Brush, "Paint"),
                    (Run(Cmd::Render), Icon::Render, "Render"),
                    (Run(Cmd::Film), Icon::Film, "Film"),
                ],
            )],
        ),
        (
            "CAM",
            vec![
                (
                    "Milling",
                    vec![
                        (Run(Cmd::Roughing), Icon::Roughing, "Roughing"),
                        (Run(Cmd::Finishing25), Icon::Pocket, "2.5D finish"),
                        (Run(Cmd::Finishing), Icon::Finishing, "3-axis"),
                        (Run(Cmd::Drilling), Icon::Drilling, "Drilling"),
                    ],
                ),
                (
                    "Cutting",
                    vec![
                        (Run(Cmd::Cut2d), Icon::Cut2d, "2D cutting"),
                        (Run(Cmd::Nesting), Icon::Nesting, "Nesting"),
                        (Run(Cmd::VCarve), Icon::SkText, "V-carve"),
                    ],
                ),
                (
                    "Job",
                    vec![
                        (Run(Cmd::MachiningJob), Icon::Roughing, "Machining job"),
                        (Run(Cmd::Turning), Icon::Turning, "Turning"),
                        (Run(Cmd::WireCutting), Icon::WireCut, "Wire cutting"),
                        (Run(Cmd::ToolLibrary), Icon::Tools, "Tools"),
                        (Run(Cmd::SimulateStock), Icon::Simulate, "Simulate"),
                        (Run(Cmd::SaveJob), Icon::Gcode, "Save job"),
                        (Run(Cmd::OpenGcode), Icon::Open, "Open G-code"),
                    ],
                ),
            ],
        ),
        (
            "View",
            vec![
                (
                    "Camera",
                    vec![
                        (Run(Cmd::FitAll), Icon::Fit, "Fit"),
                        (Run(Cmd::Isometric), Icon::Iso, "Iso"),
                        (Run(Cmd::Front), Icon::Front, "Front"),
                        (Run(Cmd::Top), Icon::Top, "Top"),
                        (Run(Cmd::Right), Icon::Right, "Right"),
                        (Run(Cmd::Orthographic), Icon::Ortho, "Ortho"),
                    ],
                ),
                (
                    "Show",
                    vec![
                        (Run(Cmd::ShadedFaces), Icon::Shaded, "Shaded"),
                        (Run(Cmd::Edges), Icon::Edges, "Edges"),
                        (Run(Cmd::Grid), Icon::Grid, "Grid"),
                        (Run(Cmd::Pmi), Icon::SkDimension, "PMI"),
                    ],
                ),
                (
                    "Select",
                    vec![
                        (Run(Cmd::SelectFaces), Icon::Faces, "Faces"),
                        (Run(Cmd::SelectEdges), Icon::EdgePick, "Edges"),
                    ],
                ),
                (
                    "Review",
                    vec![
                        (Run(Cmd::Comment), Icon::Comment, "Add comment"),
                        (Run(Cmd::Team), Icon::People, "Team"),
                    ],
                ),
                (
                    "Repeat",
                    vec![
                        (Run(Cmd::Record), Icon::Record, "Record"),
                        (Run(Cmd::Macros), Icon::Macro, "Macros"),
                        (Run(Cmd::ManyFiles), Icon::ManyFiles, "Many files"),
                    ],
                ),
                (
                    "Program",
                    vec![
                        (Run(Cmd::Plugins), Icon::Plugins, "Plugins"),
                        (Run(Cmd::Settings), Icon::Settings, "Settings"),
                        (Run(Cmd::Guide), Icon::Help, "Guide"),
                    ],
                ),
            ],
        ),
    ]
}

/// Whether the button `act` runs `c`, or has it in its menu.
fn has(act: Act, c: Cmd) -> bool {
    match act {
        Act::Run(x) => x == c,
        Act::Planes => matches!(c, Cmd::SketchXy | Cmd::SketchXz | Cmd::SketchYz),
        Act::List(l) => l.iter().any(|x| x.0 == c),
        Act::Curves => false,
    }
}

/// The tab with the command's button.
pub(super) fn tab_of(c: Cmd) -> Option<usize> {
    let on = |t: &(&str, Vec<Section>)| t.1.iter().flat_map(|s| &s.1).any(|b| has(b.0, c));
    tabs().iter().position(on)
}

impl Host<Act> for NurbixApp {
    fn wanted(&self, act: Act, _name: &str) -> bool {
        matches!(self.lesson_at(), At::Do(c) if has(act, c))
    }

    fn tip(&self, act: Act, resp: egui::Response) -> egui::Response {
        match act {
            Act::Run(c) => self.cmd_tip(c, resp),
            _ => resp,
        }
    }

    fn popup(&mut self, ui: &mut egui::Ui, act: Act) {
        match act {
            Act::Run(c) => self.item(ui, c, None),
            Act::Planes => self.sketch_planes_menu(ui),
            Act::List(l) => {
                for &(c, i) in l {
                    self.item(ui, c, Some(i));
                }
            }
            Act::Curves => self.surface_curves_menu(ui),
        }
    }
}

/// The tabs' names in a row, the one chosen underlined; returns the one clicked.
pub(super) fn tab_row(ui: &mut egui::Ui, names: &[&str], chosen: usize) -> Option<usize> {
    let pal = crate::ui::palette(ui.ctx());
    let mut hit = None;
    ui.spacing_mut().item_spacing.x = 2.0;
    for (k, name) in names.iter().enumerate() {
        let on = k == chosen;
        let galley = ui.painter().layout_no_wrap(
            tr(name).to_string(),
            egui::FontId::proportional(13.0),
            if on { pal.text } else { pal.text_dim },
        );
        let (rect, resp) =
            ui.allocate_exact_size(vec2(galley.size().x + 20.0, 26.0), egui::Sense::click());
        if resp.hovered() && !on {
            ui.painter().rect_filled(rect, 6.0, pal.surface_hover);
        }
        ui.painter()
            .galley(rect.center() - galley.size() * 0.5, galley, pal.text);
        if on {
            let line = egui::Rect::from_min_max(
                egui::pos2(rect.left() + 8.0, rect.bottom() - 2.5),
                egui::pos2(rect.right() - 8.0, rect.bottom() - 0.5),
            );
            ui.painter().rect_filled(line, 1.0, pal.accent);
        }
        resp.widget_info(|| egui::WidgetInfo::selected(egui::Role::Button, true, on, tr(name)));
        if resp.clicked() {
            hit = Some(k);
        }
    }
    hit
}

impl NurbixApp {
    /// The ribbon: its tabs, then the chosen tab's groups; a sketch's own while one is drawn.
    pub(super) fn ribbon_ui(&mut self, ui: &mut egui::Ui) {
        ui.add_space(2.0);
        if let Some(sk) = &mut self.sketch {
            ui.horizontal(|ui| {
                tab_row(ui, &["Sketch"], 0);
            });
            ui.add_space(2.0);
            sk.ribbon(ui);
            ui.add_space(2.0);
            return;
        }
        let all = tabs();
        self.ribbon_tab = self.ribbon_tab.min(all.len() - 1);
        ui.horizontal(|ui| {
            let names: Vec<&str> = all.iter().map(|t| t.0).collect();
            if let Some(k) = tab_row(ui, &names, self.ribbon_tab) {
                self.ribbon_tab = k;
            }
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                self.quick_access(ui);
            });
        });
        ui.add_space(2.0);
        let groups: Vec<Group<Act>> = all[self.ribbon_tab]
            .1
            .iter()
            .map(|(name, items)| Group {
                name,
                compact: false,
                items: items
                    .iter()
                    .map(|&(act, icon, name)| Btn {
                        act,
                        icon,
                        name,
                        on: matches!(act, Act::Run(c) if self.cmd_on(c)),
                        enabled: match act {
                            Act::Run(c) => self.cmd_enabled(c),
                            _ => true,
                        },
                        menu: !matches!(act, Act::Run(_)),
                    })
                    .collect(),
            })
            .collect();
        if let Some(Act::Run(c)) = strip::show(ui, all[self.ribbon_tab].0, &groups, self) {
            self.run_cmd(c);
        }
        ui.add_space(2.0);
    }

    /// The files' and the history's buttons at the right of the tabs (laid from the right).
    fn quick_access(&mut self, ui: &mut egui::Ui) {
        ui.spacing_mut().item_spacing.x = 2.0;
        for (k, (cmd, icon)) in [
            (Cmd::Redo, Icon::Redo),
            (Cmd::Undo, Icon::Undo),
            (Cmd::ExportStep, Icon::Export),
            (Cmd::Import, Icon::Import),
            (Cmd::Save, Icon::Save),
            (Cmd::OpenProject, Icon::Open),
            (Cmd::New, Icon::New),
        ]
        .into_iter()
        .enumerate()
        {
            if k == 2 || k == 4 {
                let pal = crate::ui::palette(ui.ctx());
                let (r, _) = ui.allocate_exact_size(vec2(9.0, 18.0), egui::Sense::hover());
                ui.painter().rect_filled(
                    egui::Rect::from_center_size(r.center(), vec2(1.0, 16.0)),
                    0.0,
                    pal.border,
                );
            }
            let r = icons::button(ui, icon, None, 16.0, false, self.cmd_enabled(cmd));
            if self.lesson_at() == At::Do(cmd) {
                strip::ring(ui, r.rect);
            }
            if self.cmd_tip(cmd, r).clicked() {
                self.run_cmd(cmd);
            }
        }
    }

    /// The menu bar's right end: the panels' switches, the theme, the command search, and word
    /// of a newer release.
    pub(super) fn bar_buttons(&mut self, ui: &mut egui::Ui) {
        let pal = crate::ui::palette(ui.ctx());
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            ui.spacing_mut().item_spacing.x = 2.0;
            let dark = self.theme.mode == Mode::Dark;
            for (cmd, icon) in [
                (Cmd::ToggleProps, Icon::PanelRight),
                (Cmd::ToggleTree, Icon::PanelLeft),
                (Cmd::ToggleTheme, if dark { Icon::Sun } else { Icon::Moon }),
            ] {
                let r = icons::button(ui, icon, None, 16.0, false, true);
                if self.cmd_tip(cmd, r).clicked() {
                    self.run_cmd(cmd);
                }
            }
            ui.add_space(6.0);
            // the search: a field to click, opening the command window (where there is room)
            let room = ui.available_width();
            if room > 180.0 {
                let w = room.min(240.0);
                let (rect, resp) = ui.allocate_exact_size(vec2(w, 22.0), egui::Sense::click());
                let fill = if resp.hovered() {
                    pal.surface_hover
                } else {
                    pal.surface
                };
                ui.painter().rect(
                    rect,
                    6.0,
                    fill,
                    egui::Stroke::new(1.0, pal.border),
                    egui::StrokeKind::Inside,
                );
                let at = egui::Rect::from_center_size(
                    egui::pos2(rect.left() + 13.0, rect.center().y),
                    Vec2::splat(13.0),
                );
                icons::paint(ui.painter(), at, Icon::Search, pal.text_dim);
                let font = egui::FontId::proportional(12.0);
                ui.painter().text(
                    egui::pos2(rect.left() + 25.0, rect.center().y),
                    egui::Align2::LEFT_CENTER,
                    tr("Search commands"),
                    font.clone(),
                    pal.text_faint,
                );
                ui.painter().text(
                    egui::pos2(rect.right() - 8.0, rect.center().y),
                    egui::Align2::RIGHT_CENTER,
                    "Ctrl+K",
                    font,
                    pal.text_faint,
                );
                resp.widget_info(|| {
                    egui::WidgetInfo::labeled(egui::Role::Button, true, tr("Search commands"))
                });
                if resp.clicked() {
                    self.palette = Some(super::palette::Palette::default());
                }
                ui.add_space(6.0);
            }
            // a newer release: its chip opens the release page, × hides it for that version
            if let Some(r) = self.update.clone() {
                if ui
                    .small_button("×")
                    .on_hover_text(tr("Do not tell me about this version again"))
                    .clicked()
                {
                    crate::update::dismiss(&r.version);
                    self.update = None;
                }
                let chip = egui::Button::new(
                    egui::RichText::new(tf!("New version {}", r.version))
                        .size(11.5)
                        .color(pal.accent),
                )
                .fill(pal.accent_soft)
                .corner_radius(10.0);
                if ui
                    .add(chip)
                    .on_hover_text(tr("Open the release page to download it"))
                    .clicked()
                {
                    crate::update::open_page(&r.url);
                }
            }
        });
    }

    /// The Settings window.
    pub(super) fn settings_ui(&mut self, ctx: &egui::Context) {
        if !self.settings_open {
            return;
        }
        let mut open = true;
        let mut t = self.theme;
        crate::ui::task_window(tr("Settings"))
            .open(&mut open)
            .floating(460.0, 420.0)
            .show(ctx, |ui| {
                egui::Grid::new("settings")
                    .num_columns(2)
                    .spacing([16.0, 10.0])
                    .show(ui, |ui| {
                        ui.label(tr("Theme"));
                        ui.horizontal(|ui| {
                            ui.selectable_value(&mut t.mode, Mode::Dark, tr("Dark"));
                            ui.selectable_value(&mut t.mode, Mode::Light, tr("Light"));
                        });
                        ui.end_row();
                        ui.label(tr("Accent colour"));
                        ui.horizontal(|ui| {
                            for (k, (name, c)) in ACCENTS.iter().enumerate() {
                                let (r, resp) =
                                    ui.allocate_exact_size(Vec2::splat(22.0), egui::Sense::click());
                                ui.painter().circle_filled(r.center(), 9.0, *c);
                                if k == t.accent {
                                    ui.painter().circle_stroke(
                                        r.center(),
                                        10.5,
                                        egui::Stroke::new(2.0, ui.visuals().text_color()),
                                    );
                                }
                                if resp.on_hover_text(tr(name)).clicked() {
                                    t.accent = k;
                                }
                            }
                        });
                        ui.end_row();
                        ui.label(tr("Interface scale"));
                        ui.horizontal(|ui| {
                            for s in [0.9f32, 1.0, 1.15, 1.3, 1.5] {
                                ui.selectable_value(&mut t.scale, s, format!("{:.0}%", s * 100.0));
                            }
                        });
                        ui.end_row();
                        ui.label(tr("Units"));
                        ui.horizontal(|ui| {
                            let mut inch = crate::units::inches();
                            ui.selectable_value(&mut inch, false, tr("Millimetres"));
                            ui.selectable_value(&mut inch, true, tr("Inches"))
                                .on_hover_text(tr(
                                    "Shown and typed in inches; files stay in millimetres",
                                ));
                            if inch != crate::units::inches() {
                                crate::units::choose(inch);
                            }
                        });
                        ui.end_row();
                        ui.label(tr("Mouse"));
                        let now = crate::nav::style();
                        let shown = crate::nav::STYLES.iter().find(|s| s.0 == now);
                        ui.vertical(|ui| {
                            egui::ComboBox::from_id_salt("mouse")
                                .width(220.0)
                                .selected_text(tr(shown.map_or("", |s| s.2)))
                                .show_ui(ui, |ui| {
                                    for (s, _, name, how) in crate::nav::STYLES {
                                        if ui
                                            .selectable_label(s == now, tr(name))
                                            .on_hover_text(tr(how))
                                            .clicked()
                                        {
                                            crate::nav::choose(s);
                                        }
                                    }
                                });
                            ui.small(tr(shown.map_or("", |s| s.3)));
                        });
                        ui.end_row();
                        ui.label(tr("3D mouse"));
                        super::solid_mouse::settings(ui);
                        ui.end_row();
                        ui.label(tr("Updates"));
                        let mut on = crate::update::enabled();
                        if ui
                            .checkbox(&mut on, tr("Tell me at start when a newer version is out"))
                            .on_hover_text(tr(
                                "Asks GitHub at most once a day; sends no files or personal data",
                            ))
                            .changed()
                        {
                            crate::update::set_enabled(on);
                        }
                        ui.end_row();
                        ui.label(tr("Language"));
                        ui.horizontal(|ui| {
                            use crate::i18n::{lang, save_lang, set_lang, Lang};
                            let mut l = lang();
                            ui.selectable_value(&mut l, Lang::En, "English");
                            ui.selectable_value(&mut l, Lang::Tr, "Türkçe");
                            if l != lang() {
                                set_lang(l);
                                save_lang(l);
                            }
                        });
                        ui.end_row();
                    });
            });
        if t.mode != self.theme.mode || t.accent != self.theme.accent || t.scale != self.theme.scale
        {
            self.theme = Theme::new(t.mode, t.accent, t.scale);
            self.theme_changed = true;
        }
        self.settings_open = open;
    }
}

#[cfg(test)]
mod tests {
    use super::super::palette::COMMANDS;
    use super::*;

    /// Every name on the ribbon and in Settings has its Turkish, and every button's command has
    /// a menu entry (its tooltip).
    #[test]
    fn every_ribbon_name_is_translated_and_every_button_has_a_tooltip() {
        let keys: std::collections::HashSet<&str> =
            crate::i18n::turkish::PAIRS.iter().map(|p| p.0).collect();
        let mut missing = Vec::new();
        let mut want = |n: &'static str| {
            if !keys.contains(n) && !missing.contains(&n) {
                missing.push(n);
            }
        };
        for (tab, groups) in tabs() {
            want(tab);
            for (group, items) in groups {
                want(group);
                for (act, _, name) in items {
                    want(name);
                    let cmds: Vec<Cmd> = match act {
                        Act::Run(c) => vec![c],
                        Act::List(l) => l.iter().map(|x| x.0).collect(),
                        _ => vec![],
                    };
                    for cmd in cmds {
                        assert!(
                            COMMANDS.iter().any(|e| e.0 == cmd),
                            "{cmd:?} has no menu entry"
                        );
                        for text in [
                            super::super::menus::help(cmd),
                            super::super::menus::needs(cmd),
                        ] {
                            if !text.is_empty() {
                                want(text);
                            }
                        }
                    }
                }
            }
        }
        for (name, _) in ACCENTS {
            want(name);
        }
        assert!(missing.is_empty(), "no Turkish for {missing:?}");
    }
}
