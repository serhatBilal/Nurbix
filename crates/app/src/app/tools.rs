//! CAM ▸ Tool library: the end mills, V-bits and drills at hand with their cutting data,
//! kept for the user (not the project) and put into the CAM windows with one click; and
//! CAM ▸ Save job: the operations made so far (2.5D, 3-axis finishing, drilling) one after
//! another in one program, changing tools between them.

use super::NurbixApp;
use crate::i18n::{tf, tr};
use eframe::egui;
use nurbix_mesh::finish::Cutter;
use nurbix_mesh::post::{join, write};
use serde::{Deserialize, Serialize};

/// What a tool is.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum ToolKind {
    Flat,
    Ball,
    /// A flat end mill with round corners (`corner`).
    Bull,
    /// A V-bit of included angle `angle`.
    VBit,
    /// A drill with a point of included angle `angle`.
    Drill,
}

impl ToolKind {
    const ALL: [ToolKind; 5] = [
        ToolKind::Flat,
        ToolKind::Ball,
        ToolKind::Bull,
        ToolKind::VBit,
        ToolKind::Drill,
    ];

    fn label(self) -> &'static str {
        match self {
            ToolKind::Flat => "flat end mill",
            ToolKind::Ball => "ball end mill",
            ToolKind::Bull => "bull-nose end mill",
            ToolKind::VBit => "V-bit",
            ToolKind::Drill => "drill",
        }
    }
}

/// A tool of the library and how it cuts.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ToolDef {
    /// Its pocket in the tool changer (`T` number).
    pub number: u32,
    pub name: String,
    pub kind: ToolKind,
    pub diameter: f64,
    /// A bull-nose's corner radius.
    #[serde(default)]
    pub corner: f64,
    /// A V-bit's or a drill point's included angle (degrees).
    #[serde(default)]
    pub angle: f64,
    /// Feeds (mm/min) and speed (rpm).
    pub feed: f64,
    pub plunge: f64,
    pub spindle: f64,
    /// Depth of cut and stepover (a share of the diameter) for end mills.
    #[serde(default)]
    pub stepdown: f64,
    #[serde(default)]
    pub stepover: f64,
}

impl ToolDef {
    /// The kind of cutter a 3-axis finish takes it as, if it is an end mill.
    fn cutter(&self) -> Option<Cutter> {
        match self.kind {
            ToolKind::Flat => Some(Cutter::Flat),
            ToolKind::Ball => Some(Cutter::Ball),
            ToolKind::Bull => Some(Cutter::Bull),
            ToolKind::VBit | ToolKind::Drill => None,
        }
    }

    /// One line saying what it is: "T3 D6 flat end mill".
    pub fn describe(&self) -> String {
        let mut s = format!(
            "T{} D{} {}",
            self.number,
            num(self.diameter),
            self.kind.label()
        );
        if !self.name.trim().is_empty() {
            s += &format!(" ({})", self.name.trim());
        }
        s
    }
}

fn num(v: f64) -> String {
    let s = format!("{v:.3}");
    s.trim_end_matches('0').trim_end_matches('.').to_string()
}

/// A start: common tools with moderate data for aluminium on a small machine.
pub fn default_library() -> Vec<ToolDef> {
    let t = |number,
             name: &str,
             kind,
             diameter,
             corner,
             angle,
             feed,
             plunge,
             spindle,
             stepdown,
             stepover| ToolDef {
        number,
        name: name.into(),
        kind,
        diameter,
        corner,
        angle,
        feed,
        plunge,
        spindle,
        stepdown,
        stepover,
    };
    vec![
        t(
            1,
            "3 flutes",
            ToolKind::Flat,
            6.0,
            0.0,
            0.0,
            800.0,
            200.0,
            12000.0,
            2.0,
            0.4,
        ),
        t(
            2,
            "",
            ToolKind::Ball,
            3.0,
            0.0,
            0.0,
            1000.0,
            250.0,
            18000.0,
            0.5,
            0.15,
        ),
        t(
            3,
            "2 flutes",
            ToolKind::Flat,
            3.0,
            0.0,
            0.0,
            600.0,
            150.0,
            18000.0,
            1.0,
            0.4,
        ),
        t(
            4,
            "",
            ToolKind::Bull,
            10.0,
            1.0,
            0.0,
            1000.0,
            250.0,
            10000.0,
            3.0,
            0.4,
        ),
        t(
            5,
            "engraving",
            ToolKind::VBit,
            12.0,
            0.0,
            90.0,
            600.0,
            200.0,
            16000.0,
            0.0,
            0.0,
        ),
        t(
            6,
            "for M8 taps",
            ToolKind::Drill,
            6.8,
            0.0,
            118.0,
            120.0,
            120.0,
            2500.0,
            0.0,
            0.0,
        ),
    ]
}

/// Where the library is kept: the user's configuration folder.
fn library_path() -> Option<std::path::PathBuf> {
    let base = if let Some(d) = std::env::var_os("XDG_CONFIG_HOME").filter(|d| !d.is_empty()) {
        std::path::PathBuf::from(d)
    } else {
        std::path::PathBuf::from(std::env::var_os("HOME")?).join(".config")
    };
    Some(base.join("nurbix").join("tools.json"))
}

/// The library as saved, or the default one.
pub fn load_library() -> Vec<ToolDef> {
    library_path()
        .and_then(|p| std::fs::read_to_string(p).ok())
        .and_then(|t| serde_json::from_str(&t).ok())
        .unwrap_or_else(default_library)
}

fn save_library(tools: &[ToolDef]) -> Result<(), String> {
    let path = library_path().ok_or("no configuration folder")?;
    if let Some(dir) = path.parent() {
        std::fs::create_dir_all(dir).map_err(|e| e.to_string())?;
    }
    let text = serde_json::to_string_pretty(tools).map_err(|e| e.to_string())?;
    std::fs::write(path, text).map_err(|e| e.to_string())
}

/// The tool library window: the tools and what was last said.
#[derive(Default)]
pub struct ToolLibrary {
    pub open: bool,
    pub tools: Option<Vec<ToolDef>>,
    /// The tool numbers the 2.5D and the 3-axis paths are cut with (in a job).
    pub rough_tool: Option<u32>,
    pub finish_tool: Option<u32>,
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
        crate::ui::task_window(ctx, tr("Tool library"))
            .resizable(true)
            .default_width(860.0)
            .show(ctx, |ui| {
                ui.weak(tr(
                    "Your tools and their cutting data (kept for you, not in the project). Use puts a tool into a CAM window; its number is the T a job changes to.",
                ));
                egui::ScrollArea::vertical().max_height(360.0).show(ui, |ui| {
                    egui::Grid::new("tool-library").striped(true).num_columns(12).show(ui, |ui| {
                        for h in ["T", "Name", "Kind", "D", "r / angle", "Feed", "Plunge", "rpm", "Stepdown", "Stepover %", "Use", ""] {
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
                            ui.add(egui::DragValue::new(&mut t.feed).speed(5.0).range(1.0..=1e5));
                            ui.add(egui::DragValue::new(&mut t.plunge).speed(5.0).range(1.0..=1e5));
                            ui.add(egui::DragValue::new(&mut t.spindle).speed(50.0).range(0.0..=1e5));
                            ui.add(egui::DragValue::new(&mut t.stepdown).speed(0.05).range(0.0..=100.0));
                            let mut pct = t.stepover * 100.0;
                            ui.add(egui::DragValue::new(&mut pct).speed(0.5).range(0.0..=100.0));
                            t.stepover = pct / 100.0;
                            ui.horizontal(|ui| {
                                let mill = !matches!(t.kind, ToolKind::VBit | ToolKind::Drill);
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
                ui.horizontal(|ui| {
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
        let Some(path) = super::cam::gcode_dialog("job", self.cam.post.dialect) else {
            return;
        };
        let title = super::cam::title_of(&path);
        let text = self.job_program(&title).map(|p| write(&p, &self.cam.post));
        self.status = super::cam::write_gcode(&path, text);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_library_is_written_and_read_back() {
        let tools = default_library();
        let text = serde_json::to_string(&tools).unwrap();
        assert!(text.contains("\"kind\":\"v-bit\"") && text.contains("\"kind\":\"bull\""));
        let back: Vec<ToolDef> = serde_json::from_str(&text).unwrap();
        assert_eq!(back, tools);
        // an entry written without the optional fields reads with them naught
        let old = r#"[{"number":9,"name":"x","kind":"ball","diameter":2.0,"feed":500.0,"plunge":100.0,"spindle":20000.0}]"#;
        let t: Vec<ToolDef> = serde_json::from_str(old).unwrap();
        assert_eq!((t[0].stepover, t[0].corner), (0.0, 0.0));
        assert_eq!(t[0].describe(), "T9 D2 ball end mill (x)");
    }
}
