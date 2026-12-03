//! CAM ▸ Open G-code: a program from any CAM system (or one Nurbix wrote) read back, drawn in
//! the viewport, reported on (tools, extent, lengths, words not followed) and timed on the
//! machine's limits; the stock simulation runs it too. The limits also time the programs
//! Nurbix makes.

use super::NurbixApp;
use crate::i18n::{tf, tr};
use eframe::egui::{self, Color32, Pos2, Rect, Stroke};
use nurbix_mesh::gcode::{read, Report};
use nurbix_mesh::post::{Move, Program};
use nurbix_mesh::stock::Shape;
use nurbix_mesh::timing::{estimate, Limits, Timing};
use nurbix_nurbs::Vec3;

/// A program read from a file.
pub struct Loaded {
    pub name: String,
    pub program: Program,
    pub report: Report,
}

/// The G-code window, the program read and the machine's limits.
pub struct GcodeView {
    pub open: bool,
    pub loaded: Option<Loaded>,
    pub limits: Limits,
    /// The end mill the program is simulated with: flat, ball or bull nose, its diameter.
    pub shape: Shape,
    pub diameter: f64,
}

impl Default for GcodeView {
    fn default() -> Self {
        GcodeView {
            open: false,
            loaded: None,
            limits: Limits::default(),
            shape: Shape::Flat,
            diameter: 6.0,
        }
    }
}

/// `seconds` as `1 h 02 min`, `3 min 05 s` or `12.3 s`.
pub fn duration(seconds: f64) -> String {
    let s = seconds.max(0.0);
    if s >= 3600.0 {
        format!(
            "{} h {:02} min",
            (s / 3600.0) as u64,
            ((s % 3600.0) / 60.0) as u64
        )
    } else if s >= 60.0 {
        format!("{} min {:02} s", (s / 60.0) as u64, (s % 60.0) as u64)
    } else {
        format!("{s:.1} s")
    }
}

impl NurbixApp {
    /// The time `prog` takes on the machine's limits, as text.
    pub(super) fn time_text(&self, prog: &Program) -> String {
        let t = estimate(prog, &self.gview.limits);
        tf!(
            "~{} on the machine ({} at feed alone)",
            duration(t.total),
            duration(t.at_feed)
        )
    }

    pub(super) fn gcode_open_file(&mut self) {
        let Some(path) = rfd::FileDialog::new()
            .add_filter("G-code", &["nc", "gcode", "ngc", "tap", "cnc", "txt"])
            .pick_file()
        else {
            return;
        };
        match std::fs::read_to_string(&path) {
            Ok(text) => {
                let name = path
                    .file_name()
                    .map(|n| n.to_string_lossy().into_owned())
                    .unwrap_or_default();
                self.gcode_load(name, &text);
            }
            Err(e) => self.status = tf!("Cannot read {}: {}", path.display(), e),
        }
    }

    pub(super) fn gcode_load(&mut self, name: String, text: &str) {
        let (program, report) = read(text, 1e-3);
        let moves = program.moves.len();
        self.status = tf!(
            "G-code {}: {} lines, {} moves, {}",
            name,
            report.lines,
            moves,
            self.time_text(&program)
        );
        self.gview.loaded = Some(Loaded {
            name,
            program,
            report,
        });
        self.gview.open = true;
    }

    pub(super) fn gcode_dialog_ui(&mut self, ctx: &egui::Context) {
        if !self.gview.open {
            return;
        }
        let (mut open_file, mut simulate, mut close) = (false, false, false);
        let timing: Option<Timing> = self
            .gview
            .loaded
            .as_ref()
            .map(|l| estimate(&l.program, &self.gview.limits));
        let v = &mut self.gview;
        crate::ui::task_window(ctx, tr("G-code"))
            .collapsible(false)
            .resizable(false)
            .show(ctx, |ui| {
                match &v.loaded {
                    Some(l) => {
                        let r = &l.report;
                        ui.label(egui::RichText::new(&l.name).strong());
                        if let Some(title) = l.program.notes.first() {
                            ui.weak(title);
                        }
                        ui.label(tf!(
                            "{} lines · {} moves{}",
                            r.lines,
                            l.program.moves.len(),
                            if r.inch { tr(" · read in inches") } else { "" }
                        ));
                        if !r.tools.is_empty() {
                            let t: Vec<String> = r.tools.iter().map(|t| format!("T{t}")).collect();
                            ui.label(tf!("Tools: {}", t.join(", ")));
                        }
                        if let Some((lo, hi)) = r.bounds {
                            ui.label(tf!(
                                "Cuts within X {} … {}, Y {} … {}, Z {} … {}",
                                format!("{:.2}", lo[0]),
                                format!("{:.2}", hi[0]),
                                format!("{:.2}", lo[1]),
                                format!("{:.2}", hi[1]),
                                format!("{:.2}", lo[2]),
                                format!("{:.2}", hi[2])
                            ));
                        }
                        ui.label(tf!(
                            "Cutting {} mm, rapids {} mm",
                            format!("{:.0}", r.cut_length),
                            format!("{:.0}", r.rapid_length)
                        ));
                        if let Some(t) = &timing {
                            ui.label(
                                egui::RichText::new(tf!("Time: {}", duration(t.total))).strong(),
                            );
                            ui.weak(tf!(
                                "cutting {}, rapids {}, waits {}, tool changes {}; at feed alone {}",
                                duration(t.cutting),
                                duration(t.rapid),
                                duration(t.waiting),
                                duration(t.tool_changes),
                                duration(t.at_feed)
                            ));
                        }
                        if !r.warnings.is_empty() {
                            ui.separator();
                            ui.label(tr("Not followed:"));
                            for (w, n) in r.warnings.iter().take(12) {
                                ui.colored_label(
                                    Color32::from_rgb(235, 175, 70),
                                    format!("{w} ×{n}"),
                                );
                            }
                        }
                    }
                    None => {
                        ui.label(tr("No program read yet."));
                    }
                }
                egui::CollapsingHeader::new(tr("Machine limits"))
                    .default_open(false)
                    .show(ui, |ui| {
                        egui::Grid::new("limits").num_columns(4).show(ui, |ui| {
                            let lim = &mut v.limits;
                            ui.label("");
                            ui.label("X");
                            ui.label("Y");
                            ui.label("Z");
                            ui.end_row();
                            let rows: [(&str, &mut [f64; 3], f64); 3] = [
                                ("Rapid (mm/min)", &mut lim.rapid, 50.0),
                                ("Fastest feed (mm/min)", &mut lim.max_feed, 50.0),
                                ("Acceleration (mm/s²)", &mut lim.accel, 5.0),
                            ];
                            for (label, vals, speed) in rows {
                                ui.label(tr(label));
                                for v in vals.iter_mut() {
                                    ui.add(egui::DragValue::new(v).speed(speed).range(1.0..=1e6));
                                }
                                ui.end_row();
                            }
                            ui.label(tr("Corner deviation (mm)"));
                            ui.add(
                                egui::DragValue::new(&mut lim.deviation)
                                    .speed(0.001)
                                    .range(0.0..=5.0),
                            );
                            ui.end_row();
                            ui.label(tr("Tool change (s)"));
                            ui.add(
                                egui::DragValue::new(&mut lim.tool_change)
                                    .speed(0.5)
                                    .range(0.0..=600.0),
                            );
                            ui.end_row();
                        });
                    });
                ui.horizontal(|ui| {
                    ui.label(tr("Simulated with"));
                    egui::ComboBox::from_id_salt("gview_tool")
                        .selected_text(match v.shape {
                            Shape::Ball => tr("ball"),
                            Shape::Bull(_) => tr("bull nose"),
                            _ => tr("flat"),
                        })
                        .show_ui(ui, |ui| {
                            ui.selectable_value(&mut v.shape, Shape::Flat, tr("flat"));
                            ui.selectable_value(&mut v.shape, Shape::Ball, tr("ball"));
                            ui.selectable_value(
                                &mut v.shape,
                                Shape::Bull(0.1 * v.diameter),
                                tr("bull nose"),
                            );
                        });
                    ui.label("D");
                    ui.add(
                        egui::DragValue::new(&mut v.diameter)
                            .speed(0.1)
                            .range(0.1..=100.0),
                    );
                });
                ui.horizontal(|ui| {
                    open_file = ui.button(tr("Open G-code…")).clicked();
                    simulate = ui
                        .add_enabled(v.loaded.is_some(), egui::Button::new(tr("Simulate stock…")))
                        .clicked();
                    close = ui.button(tr("Close")).clicked();
                });
            });
        if open_file {
            self.gcode_open_file();
        }
        if simulate {
            self.sim_run();
        }
        if close {
            self.gview.open = false;
            self.gview.loaded = None;
        }
    }

    /// The program read, in the viewport: rapids thin and red, cuts green.
    pub(super) fn draw_gcode(&self, ui: &egui::Ui, rect: Rect) {
        let Some(l) = &self.gview.loaded else {
            return;
        };
        let painter = ui.painter_at(rect);
        let proj = |q: [f64; 3]| {
            self.camera
                .project(
                    Vec3::new(q[0], q[1], q[2]),
                    rect.width() as f64,
                    rect.height() as f64,
                )
                .map(|s| Pos2::new(rect.left() + s[0] as f32, rect.top() + s[1] as f32))
        };
        let (rapid_col, cut_col) = (
            Color32::from_rgba_unmultiplied(230, 90, 80, 150),
            Color32::from_rgb(110, 230, 120),
        );
        let mut pos = [f64::NAN; 3];
        let seg = |a: [f64; 3], b: [f64; 3], col: Color32, w: f32| {
            if let (Some(p), Some(q)) = (proj(a), proj(b)) {
                painter.line_segment([p, q], Stroke::new(w, col));
            }
        };
        for m in &l.program.moves {
            match *m {
                Move::Rapid { x, y, z } | Move::Cut { x, y, z, .. } => {
                    let to = [
                        x.unwrap_or(pos[0]),
                        y.unwrap_or(pos[1]),
                        z.unwrap_or(pos[2]),
                    ];
                    if pos.iter().chain(&to).all(|v| v.is_finite()) {
                        let (col, w) = match m {
                            Move::Rapid { .. } => (rapid_col, 0.8),
                            _ => (cut_col, 1.2),
                        };
                        seg(pos, to, col, w);
                    }
                    pos = to;
                }
                Move::Arc {
                    x,
                    y,
                    z,
                    cx,
                    cy,
                    ccw,
                    ..
                } => {
                    if pos.iter().all(|v| v.is_finite()) {
                        let r = (pos[0] - cx).hypot(pos[1] - cy);
                        let a0 = (pos[1] - cy).atan2(pos[0] - cx);
                        let tau = std::f64::consts::TAU;
                        let mut sweep = (y - cy).atan2(x - cx) - a0;
                        if ccw && sweep <= 0.0 {
                            sweep += tau;
                        } else if !ccw && sweep >= 0.0 {
                            sweep -= tau;
                        }
                        let n = ((sweep.abs() / 0.1).ceil() as usize).max(2);
                        let mut prev = pos;
                        for k in 1..=n {
                            let t = k as f64 / n as f64;
                            let a = a0 + sweep * t;
                            let q = [
                                cx + r * a.cos(),
                                cy + r * a.sin(),
                                pos[2] + (z - pos[2]) * t,
                            ];
                            seg(prev, q, cut_col, 1.2);
                            prev = q;
                        }
                    }
                    pos = [x, y, z];
                }
                Move::Probe { set_z, .. } => pos[2] = set_z,
                _ => {}
            }
        }
    }
}
