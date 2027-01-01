//! CAM ▸ Tool library: the end mills, V-bits and drills at hand with their cutting data,
//! kept for the user (not the project) and put into the CAM windows with one click; and
//! CAM ▸ Save job: the operations made so far (2.5D, 3-axis finishing, drilling) one after
//! another in one program, changing tools between them.

use super::NurbixApp;
use crate::i18n::{tf, tr};
use crate::tooling::{default_library, load_library, num, save_library, ToolDef, ToolKind};
use eframe::egui;
use nurbix_mesh::finish::Cutter;
use nurbix_mesh::post::{join, write};

/// The tool library window: the tools and what was last said.
#[derive(Default)]
pub struct ToolLibrary {
    pub open: bool,
    pub tools: Option<Vec<ToolDef>>,
    /// The tool numbers the 2.5D and the 3-axis paths are cut with (in a job).
    pub rough_tool: Option<u32>,
    pub finish_tool: Option<u32>,
    /// What they are to cut when their speeds are filled in.
    pub cutting: crate::job_speeds::Cutting,
}

/// What a click in the library asks for.
enum Use {
    Rough(usize),
    Finish(usize),
    Cut2d(usize),
}

impl NurbixApp {
    pub(super) fn tool_library_ui(&mut self, ctx: &egui::Context) {
        if !self.tools.open {
            return;
        }
        let tools = self.tools.tools.get_or_insert_with(load_library);
        let (mut use_, mut gone, mut save, mut reset, mut close) =
            (None, None, false, false, false);
        let mut fill = false;
        crate::ui::task_window(tr("Tool library"))
            .floating(1040.0, 560.0)
            .show(ctx, |ui| {
                ui.weak(tr(
                    "Your tools and their cutting data (kept for you, not in the project). Use puts a tool into a CAM window; its number is the T a job changes to.",
                ));
                egui::ScrollArea::vertical().max_height(360.0).show(ui, |ui| {
                    egui::Grid::new("tool-library").striped(true).num_columns(14).show(ui, |ui| {
                        for h in ["T", "Name", "Kind", "D", "r / angle", "HSS", "Teeth", "Feed", "Plunge", "rpm", "Stepdown", "Stepover %", "Use", ""] {
                            ui.strong(tr(h));
                        }
                        ui.end_row();
                        for (k, t) in tools.iter_mut().enumerate() {
                            ui.add(egui::DragValue::new(&mut t.number).range(1..=999));
                            ui.add_sized([110.0, 18.0], egui::TextEdit::singleline(&mut t.name));
                            egui::ComboBox::from_id_salt(("tool-kind", k))
                                .selected_text(tr(t.kind.label()))
                                .show_ui(ui, |ui| {
                                    for kind in ToolKind::ALL {
                                        ui.selectable_value(&mut t.kind, kind, tr(kind.label()));
                                    }
                                });
                            ui.add(egui::DragValue::new(&mut t.diameter).speed(0.05).range(0.01..=200.0));
                            match t.kind {
                                ToolKind::Bull => {
                                    ui.add(egui::DragValue::new(&mut t.corner).speed(0.05).range(0.0..=0.5 * t.diameter).prefix("r "));
                                }
                                ToolKind::VBit | ToolKind::Drill => {
                                    ui.add(egui::DragValue::new(&mut t.angle).speed(0.5).range(10.0..=170.0).suffix("°"));
                                }
                                _ => {
                                    ui.label("");
                                }
                            }
                            let mut hss = t.of_hss();
                            let of = ui.checkbox(&mut hss, "");
                            if of.changed() {
                                t.hss = Some(hss);
                            }
                            of.on_hover_text(tr("Of high-speed steel; if not ticked, of carbide"));
                            let mut teeth = t.cuts();
                            let drag = egui::DragValue::new(&mut teeth).speed(0.05).range(1..=40);
                            if ui.add_enabled(t.kind.mills(), drag).changed() {
                                t.teeth = teeth;
                            }
                            ui.add(egui::DragValue::new(&mut t.feed).speed(5.0).range(1.0..=1e5));
                            ui.add(egui::DragValue::new(&mut t.plunge).speed(5.0).range(1.0..=1e5));
                            ui.add(egui::DragValue::new(&mut t.spindle).speed(50.0).range(0.0..=1e5));
                            ui.add(egui::DragValue::new(&mut t.stepdown).speed(0.05).range(0.0..=100.0));
                            let mut pct = t.stepover * 100.0;
                            ui.add(egui::DragValue::new(&mut pct).speed(0.5).range(0.0..=100.0));
                            t.stepover = pct / 100.0;
                            ui.horizontal(|ui| {
                                let mill = t.kind.mills();
                                if ui
                                    .add_enabled(t.kind == ToolKind::Flat, egui::Button::new(tr("2.5D")))
                                    .on_hover_text(tr("2.5D roughing and finishing take a flat end mill"))
                                    .clicked()
                                {
                                    use_ = Some(Use::Rough(k));
                                }
                                if ui.add_enabled(mill, egui::Button::new(tr("3-axis"))).clicked() {
                                    use_ = Some(Use::Finish(k));
                                }
                                if ui.add_enabled(mill, egui::Button::new(tr("2D"))).clicked() {
                                    use_ = Some(Use::Cut2d(k));
                                }
                            });
                            if ui.small_button("×").on_hover_text(tr("remove the tool")).clicked() {
                                gone = Some(k);
                            }
                            ui.end_row();
                        }
                    });
                });
                let cutting = &mut self.tools.cutting;
                egui::Grid::new("library-material")
                    .num_columns(2)
                    .show(ui, |ui| {
                        super::speeds::material_rows(ui, "library-stuff", cutting);
                    });
                ui.horizontal(|ui| {
                    fill = ui
                        .add_enabled(
                            cutting.material().is_some(),
                            egui::Button::new(tr("Fill in speeds and feeds")),
                        )
                        .on_hover_text(tr(
                            "For every tool, by this material and the tool's own depth of cut and stepover",
                        ))
                        .on_disabled_hover_text(tr("Say what is cut"))
                        .clicked();
                    if ui.button(tr("Add tool")).clicked() {
                        let number = tools.iter().map(|t| t.number).max().unwrap_or(0) + 1;
                        let mut t = default_library()[0].clone();
                        t.number = number;
                        t.name.clear();
                        tools.push(t);
                    }
                    save = ui.button(tr("Save library")).clicked();
                    reset = ui.button(tr("Defaults")).clicked();
                    close = ui.button(tr("Close")).clicked();
                });
            });
        if let Some(k) = gone {
            tools.remove(k);
        }
        if fill {
            tools
                .iter_mut()
                .for_each(|t| crate::job_speeds::fill(t, &self.tools.cutting));
        }
        if reset {
            *tools = default_library();
        }
        if save {
            self.status = match save_library(tools) {
                Ok(()) => tr("Tool library saved").into(),
                Err(e) => tf!("Tool library not saved: {}", e),
            };
        }
        if let Some(u) = use_ {
            let tools = self.tools.tools.clone().unwrap_or_default();
            match u {
                Use::Rough(k) => {
                    let t = &tools[k];
                    let p = &mut self.cam.params;
                    p.tool_diameter = t.diameter;
                    p.feed = t.feed;
                    p.plunge_feed = t.plunge;
                    p.spindle = t.spindle;
                    if t.stepdown > 0.0 {
                        p.stepdown = t.stepdown;
                    }
                    if t.stepover > 0.0 {
                        p.stepover = t.stepover.min(1.0);
                    }
                    self.tools.rough_tool = Some(t.number);
                    self.cam.open = true;
                    self.status = tf!("2.5D milling with {}", t.describe());
                }
                Use::Finish(k) => {
                    let t = &tools[k];
                    let f = &mut self.cam.finish;
                    if let Some(c) = t.cutter() {
                        f.cutter = c;
                    }
                    f.tool_diameter = t.diameter;
                    f.corner = t.corner;
                    f.feed = t.feed;
                    f.plunge_feed = t.plunge;
                    f.spindle = t.spindle;
                    if t.stepover > 0.0 {
                        f.stepover = t.stepover * t.diameter;
                    }
                    self.tools.finish_tool = Some(t.number);
                    self.cam.finish_open = true;
                    self.status = tf!("3-axis finishing with {}", t.describe());
                }
                Use::Cut2d(k) => {
                    let t = &tools[k];
                    let p = &mut self.cut2d.params;
                    p.width = t.diameter;
                    p.feed = t.feed;
                    p.plunge_feed = t.plunge;
                    p.spindle = t.spindle;
                    if t.stepdown > 0.0 {
                        p.stepdown = t.stepdown;
                    }
                    self.cut2d.open = true;
                    self.status = tf!("2D cutting with {}", t.describe());
                }
            }
        }
        if close {
            self.tools.open = false;
        }
    }

    /// The operations made so far as one program: the 2.5D paths, the 3-axis finish and the
    /// drilling, in that order, changing tools between them.
    pub(super) fn job_program(&self, title: &str) -> Option<nurbix_mesh::post::Program> {
        let mut ops = Vec::new();
        if let Some(tp) = &self.cam.paths {
            let p = &self.cam.params;
            let number = self.tools.rough_tool.unwrap_or(self.cam.post.tool);
            let note = format!("T{number} D{} flat end mill", num(p.tool_diameter));
            ops.push((number, note, nurbix_mesh::cam::program(tp, p, title)));
        }
        if let Some(f) = &self.cam.finish_paths {
            let p = &self.cam.finish;
            let number = self.tools.finish_tool.unwrap_or(self.cam.post.tool + 1);
            let kind = match p.cutter {
                Cutter::Ball => "ball",
                Cutter::Flat => "flat",
                Cutter::Bull => "bull-nose",
            };
            let note = format!("T{number} D{} {kind} end mill", num(p.tool_diameter));
            ops.push((number, note, nurbix_mesh::finish::program(f, p, title)));
        }
        if let Some((holes, top)) = &self.cam.drill_holes {
            if let Ok(prog) = nurbix_mesh::drill::program(holes, *top, &self.cam.drill, title) {
                ops.push((0, String::new(), prog));
            }
        }
        (!ops.is_empty()).then(|| join(ops))
    }

    pub(super) fn save_job(&mut self) {
        if self.job_program("job").is_none() {
            self.status =
                tr("Save job: make some paths first (2.5D, 3-axis finishing, drilling)").into();
            return;
        }
        let Some(path) = super::cam::gcode_dialog("job", &self.cam.post.style().extension) else {
            return;
        };
        let title = super::cam::title_of(&path);
        let text = self.job_program(&title).map(|p| write(&p, &self.cam.post));
        self.status = super::cam::write_gcode(&path, text);
    }
}
