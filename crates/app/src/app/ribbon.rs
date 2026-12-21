//! The ribbon under the menu bar: the commands in tabs (Model, Mesh, Analysis, Drawing, CAM,
//! View), grouped, each an icon with its name under it. Where the window is too narrow for the
//! names the icons stand alone (the name in the tooltip), and narrower still the row scrolls.
//! Also the Settings window: theme, accent colour, scale, language.

use super::palette::{Cmd, COMMANDS};
use super::NurbixApp;
use crate::i18n::{tf, tr, tr_path};
use crate::ui::icons::{self, Icon};
use crate::ui::theme::{Mode, Theme, ACCENTS};
use eframe::egui::{self, Vec2};

/// A ribbon button: its command, icon and short name.
type Item = (Cmd, Icon, &'static str);

/// A group of buttons under its name.
type Group = (&'static str, Vec<Item>);

/// The tabs: name and groups.
fn tabs() -> Vec<(&'static str, Vec<Group>)> {
    vec![
        (
            "Model",
            vec![
                (
                    "File",
                    vec![
                        (Cmd::New, Icon::New, "New"),
                        (Cmd::OpenProject, Icon::Open, "Open"),
                        (Cmd::Save, Icon::Save, "Save"),
                        (Cmd::Import, Icon::Import, "Import"),
                        (Cmd::ExportStep, Icon::Export, "STEP"),
                    ],
                ),
                (
                    "Create",
                    vec![
                        (Cmd::AddBox, Icon::Box, "Box"),
                        (Cmd::AddCylinder, Icon::Cylinder, "Cylinder"),
                        (Cmd::AddSphere, Icon::Sphere, "Sphere"),
                        (Cmd::AddCone, Icon::Cone, "Cone"),
                        (Cmd::AddTorus, Icon::Torus, "Torus"),
                    ],
                ),
                (
                    "Sketch",
                    vec![
                        (Cmd::SketchXy, Icon::Sketch, "XY"),
                        (Cmd::SketchXz, Icon::Sketch, "XZ"),
                        (Cmd::SketchYz, Icon::Sketch, "YZ"),
                        (Cmd::SketchCut, Icon::Hole, "Cut"),
                        (Cmd::SketchBoss, Icon::Plane, "Boss"),
                        (Cmd::Reference, Icon::Plane, "Reference"),
                    ],
                ),
                (
                    "Modify",
                    vec![
                        (Cmd::Fillet, Icon::Fillet, "Fillet"),
                        (Cmd::Chamfer, Icon::Chamfer, "Chamfer"),
                        (Cmd::Shell, Icon::Shell, "Shell"),
                        (Cmd::Hole, Icon::Hole, "Hole"),
                        (Cmd::Thread, Icon::Thread, "Thread"),
                        (Cmd::Pattern, Icon::Pattern, "Pattern"),
                        (Cmd::MirrorZ, Icon::Mirror, "Mirror"),
                        (Cmd::Boolean, Icon::Boolean, "Boolean"),
                        (Cmd::Split, Icon::Split, "Split"),
                    ],
                ),
                (
                    "Parts",
                    vec![
                        (Cmd::StandardPart, Icon::StandardPart, "Standard"),
                        (Cmd::FeaturePattern, Icon::Pattern, "Feature pattern"),
                        (Cmd::Knit, Icon::Knit, "Knit"),
                        (Cmd::Unify, Icon::Unify, "Unify"),
                        (Cmd::Mold, Icon::Mold, "Mold"),
                        (Cmd::Parameters, Icon::Parameters, "Parameters"),
                    ],
                ),
            ],
        ),
        (
            "Mesh",
            vec![(
                "Mesh",
                vec![
                    (Cmd::MeshToSolid, Icon::MeshSolid, "To solid"),
                    (Cmd::RepairMesh, Icon::MeshRepair, "Repair"),
                    (Cmd::SmoothMesh, Icon::Shaded, "Smooth"),
                    (Cmd::Deviation, Icon::Deviation, "Deviation"),
                    (Cmd::Relief, Icon::Relief, "Relief"),
                    (Cmd::Minkowski, Icon::Minkowski, "Minkowski"),
                ],
            )],
        ),
        (
            "Analysis",
            vec![
                (
                    "Inspect",
                    vec![
                        (Cmd::Measure, Icon::Measure, "Measure"),
                        (Cmd::Section, Icon::Section, "Section"),
                        (Cmd::Interference, Icon::Interference, "Interference"),
                        (Cmd::Bom, Icon::Bom, "Parts list"),
                    ],
                ),
                (
                    "Surfaces",
                    vec![
                        (Cmd::Zebra, Icon::Zebra, "Zebra"),
                        (Cmd::Gaussian, Icon::Curvature, "Curvature"),
                        (Cmd::Draft, Icon::Draft, "Draft"),
                        (Cmd::AnalysisOff, Icon::Shaded, "Plain"),
                    ],
                ),
                ("Simulation", vec![(Cmd::Fea, Icon::Fea, "FEA")]),
            ],
        ),
        (
            "Drawing",
            vec![(
                "Documents",
                vec![
                    (Cmd::ExportDrawing, Icon::Drawing, "Drawing"),
                    (Cmd::PmiList, Icon::Gcode, "PMI"),
                    (Cmd::Bom, Icon::Bom, "Parts list"),
                    (Cmd::Render, Icon::Render, "Render"),
                ],
            )],
        ),
        (
            "CAM",
            vec![
                (
                    "Milling",
                    vec![
                        (Cmd::Roughing, Icon::Roughing, "Roughing"),
                        (Cmd::Finishing25, Icon::Roughing, "2.5D finish"),
                        (Cmd::Finishing, Icon::Finishing, "3-axis"),
                        (Cmd::Drilling, Icon::Drilling, "Drilling"),
                    ],
                ),
                (
                    "Cutting",
                    vec![
                        (Cmd::Cut2d, Icon::Cut2d, "2D cutting"),
                        (Cmd::VCarve, Icon::Cut2d, "V-carve"),
                    ],
                ),
                (
                    "Job",
                    vec![
                        (Cmd::ToolLibrary, Icon::Tools, "Tools"),
                        (Cmd::SimulateStock, Icon::Simulate, "Simulate"),
                        (Cmd::SaveJob, Icon::Gcode, "Save job"),
                        (Cmd::OpenGcode, Icon::Open, "Open G-code"),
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
                        (Cmd::FitAll, Icon::Fit, "Fit"),
                        (Cmd::Isometric, Icon::Iso, "Iso"),
                        (Cmd::Front, Icon::Front, "Front"),
                        (Cmd::Top, Icon::Top, "Top"),
                        (Cmd::Right, Icon::Right, "Right"),
                        (Cmd::Orthographic, Icon::Ortho, "Ortho"),
                    ],
                ),
                (
                    "Show",
                    vec![
                        (Cmd::ShadedFaces, Icon::Shaded, "Shaded"),
                        (Cmd::Edges, Icon::Edges, "Edges"),
                        (Cmd::Grid, Icon::Grid, "Grid"),
                        (Cmd::Pmi, Icon::Drawing, "PMI"),
                    ],
                ),
                (
                    "Select",
                    vec![
                        (Cmd::SelectFaces, Icon::Faces, "Faces"),
                        (Cmd::SelectEdges, Icon::EdgePick, "Edges"),
                    ],
                ),
                (
                    "Program",
                    vec![
                        (Cmd::Plugins, Icon::Plugins, "Plugins"),
                        (Cmd::Settings, Icon::Settings, "Settings"),
                        (Cmd::About, Icon::Help, "About"),
                    ],
                ),
            ],
        ),
    ]
}

/// The tooltip of a command: its full name as the menus give it.
pub(super) fn tooltip(c: Cmd) -> String {
    COMMANDS
        .iter()
        .find(|e| e.0 == c)
        .map_or_else(String::new, |e| tr_path(e.1))
}

impl NurbixApp {
    /// The ribbon: its tabs, then the chosen tab's groups.
    pub(super) fn ribbon_ui(&mut self, ui: &mut egui::Ui) {
        let pal = crate::ui::palette(ui.ctx());
        let all = tabs();
        self.ribbon_tab = self.ribbon_tab.min(all.len() - 1);
        ui.add_space(2.0);
        ui.horizontal(|ui| {
            for (k, (name, _)) in all.iter().enumerate() {
                let on = k == self.ribbon_tab;
                let text = egui::RichText::new(tr(name)).size(13.0).color(if on {
                    pal.accent
                } else {
                    pal.text_dim
                });
                let r = ui.add(egui::Button::new(text).frame(false));
                if on {
                    let rect = r.rect;
                    ui.painter().line_segment(
                        [
                            rect.left_bottom() + Vec2::new(2.0, 2.0),
                            rect.right_bottom() + Vec2::new(-2.0, 2.0),
                        ],
                        egui::Stroke::new(2.0, pal.accent),
                    );
                }
                if r.clicked() {
                    self.ribbon_tab = k;
                }
            }
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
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
                    ui.add_space(6.0);
                }
                let dark = self.theme.mode == Mode::Dark;
                if icons::button(
                    ui,
                    if dark { Icon::Sun } else { Icon::Moon },
                    None,
                    16.0,
                    false,
                    true,
                )
                .on_hover_text(tr("Light / dark theme"))
                .clicked()
                {
                    self.run_cmd(Cmd::ToggleTheme);
                }
                if icons::button(ui, Icon::Search, None, 16.0, false, true)
                    .on_hover_text(tr("Search commands  Ctrl+K"))
                    .clicked()
                {
                    self.palette = Some(super::palette::Palette::with_query(String::new()));
                }
                for (cmd, icon, tip) in [
                    (Cmd::ToggleProps, Icon::PanelRight, "Properties panel"),
                    (Cmd::ToggleTree, Icon::PanelLeft, "Model tree"),
                ] {
                    if icons::button(ui, icon, None, 16.0, self.cmd_on(cmd), true)
                        .on_hover_text(tr(tip))
                        .clicked()
                    {
                        self.run_cmd(cmd);
                    }
                }
                ui.add_space(6.0);
                for (cmd, icon, tip) in [
                    (Cmd::Redo, Icon::Redo, "Redo  Ctrl+Shift+Z"),
                    (Cmd::Undo, Icon::Undo, "Undo  Ctrl+Z"),
                ] {
                    if icons::button(ui, icon, None, 16.0, false, self.cmd_enabled(cmd))
                        .on_hover_text(tr(tip))
                        .clicked()
                    {
                        self.run_cmd(cmd);
                    }
                }
            });
        });
        let groups = &all[self.ribbon_tab].1;
        // names under the icons when they fit (as wide as icons::button lays them), else icons
        let font = egui::FontId::proportional(11.0);
        let full: f32 = groups
            .iter()
            .map(|(_, items)| {
                let row: f32 = items
                    .iter()
                    .map(|(_, _, name)| {
                        let w = ui
                            .painter()
                            .layout_no_wrap(tr(name).to_string(), font.clone(), pal.text)
                            .size()
                            .x;
                        (w + 10.0).max(22.0 + 14.0) + 2.0
                    })
                    .sum();
                row + 9.0
            })
            .sum();
        let labels = full <= ui.available_width();
        egui::ScrollArea::horizontal()
            .id_salt("ribbon-scroll")
            .show(ui, |ui| {
                ui.horizontal(|ui| {
                    // (room for the group names under the buttons from the first frame)
                    ui.set_min_height(if labels { 74.0 } else { 36.0 });
                    for (gi, (gname, items)) in groups.iter().enumerate() {
                        if gi > 0 {
                            ui.add_space(4.0);
                            let (r, _) = ui.allocate_exact_size(
                                Vec2::new(1.0, if labels { 52.0 } else { 30.0 }),
                                egui::Sense::hover(),
                            );
                            ui.painter().rect_filled(r, 0.0, pal.border);
                            ui.add_space(4.0);
                        }
                        ui.vertical(|ui| {
                            ui.horizontal(|ui| {
                                ui.spacing_mut().item_spacing.x = 2.0;
                                for &(cmd, icon, name) in items {
                                    let label = labels.then(|| tr(name));
                                    let resp = icons::button(
                                        ui,
                                        icon,
                                        label,
                                        if labels { 22.0 } else { 20.0 },
                                        self.cmd_on(cmd),
                                        self.cmd_enabled(cmd),
                                    );
                                    let tip = tooltip(cmd);
                                    let resp = if labels {
                                        resp.on_hover_text(tip)
                                    } else {
                                        resp.on_hover_text(format!("{}\\n{}", tr(name), tip))
                                    };
                                    if resp.clicked() {
                                        self.run_cmd(cmd);
                                    }
                                }
                            });
                            if labels {
                                ui.label(
                                    egui::RichText::new(tr(gname))
                                        .size(10.5)
                                        .color(pal.text_faint),
                                );
                            }
                        });
                    }
                });
            });
        ui.add_space(2.0);
    }

    /// The Settings window.
    pub(super) fn settings_ui(&mut self, ctx: &egui::Context) {
        if !self.settings_open {
            return;
        }
        let mut open = true;
        let mut t = self.theme;
        crate::ui::task_window(ctx, tr("Settings"))
            .open(&mut open)
            .collapsible(false)
            .resizable(false)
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
                for (cmd, _, name) in items {
                    want(name);
                    assert!(
                        COMMANDS.iter().any(|e| e.0 == cmd),
                        "{cmd:?} has no menu entry"
                    );
                }
            }
        }
        for (name, _) in ACCENTS {
            want(name);
        }
        assert!(missing.is_empty(), "no Turkish for {missing:?}");
    }
}
