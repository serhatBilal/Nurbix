//! CAM ▸ 2D cutting: the visible bodies cut out of a sheet along their outline and holes (the
//! section halfway up them), by a router, a laser, a plasma torch, a water jet, a drag knife or
//! a pen; previewed in the viewport and saved as G-code for the chosen controller.

use super::NurbixApp;
use crate::i18n::{tf, tr};
use crate::model::refresh_cache;
use eframe::egui::{self, Color32, Pos2, Rect, Stroke};
use nurbix_mesh::cut2d::{plan, program, Cut2d, Cut2dParams, Lead, Machine, Side};
use nurbix_mesh::post::write;
use nurbix_mesh::vcarve::{carve, VCarve, VCarveParams};
use nurbix_nurbs::Vec3;

/// The 2D cutting dialog's settings and its last plan, and the V-carve dialog's.
pub struct Cut2dState {
    pub open: bool,
    /// Which sheet of the nesting is cut (none: what is shown).
    pub from: Option<usize>,
    pub params: Cut2dParams,
    /// How far past the bottom of the sheet the router cuts.
    pub breakthrough: f64,
    /// The plan and the settings it was made with.
    pub plan: Option<(Cut2d, Cut2dParams)>,
    pub v_open: bool,
    pub v_params: VCarveParams,
    pub v_plan: Option<(VCarve, VCarveParams)>,
}

impl Default for Cut2dState {
    fn default() -> Self {
        Cut2dState {
            open: false,
            from: None,
            params: Cut2dParams::new(Machine::Router),
            breakthrough: 0.5,
            plan: None,
            v_open: false,
            v_params: VCarveParams::default(),
            v_plan: None,
        }
    }
}

/// Loops in the plane, and the bottom and top of what they outline.
type Sheet = (Vec<Vec<[f64; 2]>>, f64, f64);

impl NurbixApp {
    /// The visible bodies' section halfway up them (their outlines and holes in the plane),
    /// and their bottom and top.
    fn shown_outline(&mut self) -> Option<Sheet> {
        refresh_cache(&self.bodies, &mut self.cache);
        let mut mesh = nurbix_mesh::TriMesh::default();
        for b in self.bodies.iter().filter(|b| b.visible) {
            let Some(built) = self.cache.get(b.id) else {
                continue;
            };
            let wx = b.world_xform();
            mesh.append(&nurbix_mesh::TriMesh {
                vertices: built.mesh.vertices.iter().map(|v| wx.point(*v)).collect(),
                normals: Vec::new(),
                triangles: built.mesh.triangles.clone(),
            });
        }
        let (lo, hi) = mesh.bounds()?;
        let mid = 0.5 * (lo.z + hi.z);
        let loops: Vec<Vec<[f64; 2]>> = mesh
            .section_loops(Vec3::new(0.0, 0.0, 1.0), mid, |v| v)
            .into_iter()
            .map(|l| l.into_iter().map(|p| [p.x, p.y]).collect())
            .collect();
        (!loops.is_empty()).then_some((loops, lo.z, hi.z))
    }

    /// What is cut: a sheet of the nesting (its corner the zero, its top at 0) or what is shown.
    fn sheet_outline(&mut self) -> Option<Sheet> {
        match self.cut2d.from {
            Some(k) => {
                let (loops, thick) = self.nest_sheet(k)?;
                (!loops.is_empty()).then_some((loops, -thick, 0.0))
            }
            None => self.shown_outline(),
        }
    }

    pub(super) fn cut2d_generate(&mut self) {
        let Some((loops, bottom, top)) = self.sheet_outline() else {
            self.cut2d.plan = None;
            self.status = tr("No visible body to cut out").to_string();
            return;
        };
        let mut p = self.cut2d.params.clone();
        p.top = top;
        if p.machine == Machine::Router {
            // through the sheet and a little past it
            p.depth = top - bottom + self.cut2d.breakthrough;
        }
        let t = std::time::Instant::now();
        match plan(&loops, &p) {
            Ok(cut) => {
                let length: f64 = cut
                    .contours
                    .iter()
                    .map(|c| {
                        c.path
                            .windows(2)
                            .map(|w| (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]))
                            .sum::<f64>()
                    })
                    .sum();
                let mut msg = tf!(
                    "2D cutting: {} contours, {} mm round them, in {}",
                    cut.contours.len(),
                    format!("{length:.0}"),
                    format!("{:.1?}", t.elapsed())
                );
                msg += &format!("; {}", self.time_text(&program(&cut, &p, "timing")));
                if cut.lost > 0 {
                    msg += &tf!(
                        "; {} loop(s) too small for the width or cut round together",
                        cut.lost
                    );
                }
                if cut.short_leads > 0 {
                    msg += &tf!("; {} lead(s) shortened to fit", cut.short_leads);
                }
                self.status = msg;
                self.cut2d.plan = Some((cut, p));
            }
            Err(e) => {
                self.cut2d.plan = None;
                self.status = tf!("2D cutting failed: {}", e);
            }
        }
    }

    pub(super) fn cut2d_gcode(&self, title: &str) -> Option<String> {
        let (cut, p) = self.cut2d.plan.as_ref()?;
        Some(write(&program(cut, p, title), &self.cam.post))
    }

    fn cut2d_save(&mut self) {
        if self.cut2d.plan.is_none() {
            return;
        }
        let Some(path) = super::cam::gcode_dialog("cutting", &self.cam.post.style().extension)
        else {
            return;
        };
        let text = self.cut2d_gcode(&super::cam::title_of(&path));
        self.status = super::cam::write_gcode(&path, text);
    }

    pub(super) fn cut2d_dialog_ui(&mut self, ctx: &egui::Context) {
        if !self.cut2d.open {
            return;
        }
        let (mut generate, mut save, mut close) = (false, false, false);
        let planned = self.cut2d.plan.is_some();
        let sheets = self.nest_sheets().len();
        let was = self.cut2d.from;
        self.cut2d.from = was.filter(|k| *k < sheets);
        let (st, post) = (&mut self.cut2d, &mut self.cam.post);
        crate::ui::task_window(tr("2D cutting"))
            .show(ctx, |ui| {
                ui.weak(tr(
                    "The visible bodies cut out of a sheet along their outline and holes (their \
                     section halfway up), holes first.",
                ));
                if sheets > 0 {
                    let name = |of: Option<usize>| match of {
                        Some(k) => tf!("Sheet {} of the nesting", k + 1),
                        None => tr("The visible bodies").to_string(),
                    };
                    crate::ui::rows(ui, "cut2d-of", |ui| {
                        ui.label(tr("What is cut"));
                        crate::ui::list(ui, "cut2d-from", 200.0)
                            .selected_text(name(st.from))
                            .show_ui(ui, |ui| {
                                for of in std::iter::once(None).chain((0..sheets).map(Some)) {
                                    ui.selectable_value(&mut st.from, of, name(of));
                                }
                            });
                        ui.end_row();
                    });
                }
                let p = &mut st.params;
                let before = p.machine;
                egui::ComboBox::from_label(tr("Machine"))
                    .selected_text(tr(p.machine.name()))
                    .show_ui(ui, |ui| {
                        for m in Machine::ALL {
                            ui.selectable_value(&mut p.machine, m, tr(m.name()));
                        }
                    });
                if p.machine != before {
                    // the usual settings of the machine chosen
                    *p = Cut2dParams::new(p.machine);
                }
                let m = p.machine;
                ui.horizontal_wrapped(|ui| {
                    ui.label(tr("Side"));
                    ui.radio_value(&mut p.side, Side::Outside, tr("Outside (parts keep size)"));
                    ui.radio_value(&mut p.side, Side::Inside, tr("Inside (openings)"));
                    ui.radio_value(&mut p.side, Side::On, tr("On the line"));
                });
                egui::Grid::new("cut2d").num_columns(2).show(ui, |ui| {
                    let row =
                        |ui: &mut egui::Ui, label: &str, v: &mut f64, speed: f64, max: f64| {
                            ui.label(tr(label));
                            ui.add(egui::DragValue::new(v).speed(speed).range(0.0..=max));
                            ui.end_row();
                        };
                    match m {
                        Machine::Router => {
                            row(ui, "Cutter diameter (mm)", &mut p.width, 0.1, 100.0);
                            row(ui, "Stepdown (mm)", &mut p.stepdown, 0.1, 100.0);
                            row(ui, "Breakthrough (mm)", &mut st.breakthrough, 0.1, 10.0);
                            row(ui, "Plunge feed (mm/min)", &mut p.plunge_feed, 10.0, 1e5);
                            row(ui, "Spindle (rpm)", &mut p.spindle, 100.0, 1e5);
                        }
                        Machine::Laser => {
                            row(ui, "Kerf (mm)", &mut p.width, 0.01, 10.0);
                            row(ui, "Power (S)", &mut p.spindle, 10.0, 1e5);
                            row(ui, "Focus above the top (mm)", &mut p.cut_height, 0.1, 50.0);
                            ui.label(tr("Passes"));
                            ui.add(egui::DragValue::new(&mut p.passes).range(1..=50));
                            ui.end_row();
                        }
                        Machine::Plasma | Machine::Waterjet => {
                            row(ui, "Kerf (mm)", &mut p.width, 0.05, 20.0);
                            row(ui, "Pierce height (mm)", &mut p.pierce_height, 0.1, 50.0);
                            row(ui, "Cut height (mm)", &mut p.cut_height, 0.1, 50.0);
                            row(ui, "Pierce delay (s)", &mut p.pierce_delay, 0.05, 30.0);
                            row(ui, "Plunge feed (mm/min)", &mut p.plunge_feed, 10.0, 1e5);
                        }
                        Machine::DragKnife => {
                            row(ui, "Blade offset (mm)", &mut p.knife_offset, 0.01, 5.0);
                            row(ui, "Depth below the top (mm)", &mut p.depth, 0.05, 20.0);
                        }
                        Machine::Pen => {
                            row(ui, "Pen down below the top (mm)", &mut p.depth, 0.05, 20.0);
                        }
                    }
                    row(ui, "Feed (mm/min)", &mut p.feed, 10.0, 1e5);
                    row(ui, "Clearance (mm)", &mut p.clearance, 0.5, 200.0);
                    if m.has_width() {
                        ui.label(tr("Lead in/out"));
                        ui.horizontal(|ui| {
                            ui.radio_value(&mut p.lead, Lead::Arc, tr("Arc"));
                            ui.radio_value(&mut p.lead, Lead::Line, tr("Line"));
                            ui.radio_value(&mut p.lead, Lead::None, tr("None"));
                        });
                        ui.end_row();
                        if p.lead != Lead::None {
                            row(ui, "Lead length (mm)", &mut p.lead_length, 0.1, 50.0);
                        }
                        row(ui, "Overcut (mm)", &mut p.overcut, 0.1, 20.0);
                    }
                    if matches!(m, Machine::Router | Machine::Laser) {
                        ui.label(tr("Tabs per part"));
                        ui.add(egui::DragValue::new(&mut p.tabs).range(0..=50));
                        ui.end_row();
                        if p.tabs > 0 {
                            row(ui, "Tab width (mm)", &mut p.tab_width, 0.1, 100.0);
                            if m == Machine::Router {
                                row(ui, "Tab height (mm)", &mut p.tab_height, 0.1, 50.0);
                            }
                        }
                    }
                });
                if m.has_width() {
                    ui.checkbox(
                        &mut p.climb,
                        tr("Climb (material kept on the tool's right)"),
                    );
                }
                if m == Machine::Router {
                    ui.checkbox(&mut p.dogbone, tr("Dogbones in corners"))
                        .on_hover_text(tr(
                            "at every corner the round cutter cannot reach, a run along the corner's bisector until it touches the corner, so square parts fit",
                        ));
                }
                if m == Machine::Plasma {
                    ui.horizontal_wrapped(|ui| {
                        ui.checkbox(&mut p.probe, tr("Initial height sensing (G38.2)"));
                        if p.probe {
                            ui.label(tr("Switch offset (mm)"));
                            ui.add(
                                egui::DragValue::new(&mut p.switch_offset)
                                    .speed(0.05)
                                    .range(0.0..=20.0),
                            );
                        }
                    });
                }
                super::cam::post_ui(ui, post);
                ui.horizontal_wrapped(|ui| {
                    generate = ui.button(tr("Generate")).clicked();
                    save = ui
                        .add_enabled(planned, egui::Button::new(tr("Save G-code…")))
                        .clicked();
                    close = ui.button(tr("Close")).clicked();
                });
            });
        if self.cut2d.from != was {
            self.cut2d.plan = None;
        }
        let p = &mut self.cut2d.params;
        p.stepdown = p.stepdown.max(0.05);
        p.width = p.width.max(0.0);
        if generate {
            self.cut2d_generate();
        }
        if save {
            self.cut2d_save();
        }
        if close {
            self.cut2d.open = false;
            self.cut2d.plan = None;
        }
    }

    pub(super) fn vcarve_generate(&mut self) {
        let Some((loops, _, top)) = self.shown_outline() else {
            self.cut2d.v_plan = None;
            self.status = tr("No visible body to carve").to_string();
            return;
        };
        let mut p = self.cut2d.v_params.clone();
        p.top = top;
        match carve(&loops, &p) {
            Ok(v) => {
                let prog = nurbix_mesh::vcarve::program(&v, &p, "timing");
                let mut msg = tf!("V-carve: {} runs, {}", v.paths.len(), self.time_text(&prog));
                if v.capped > 0 {
                    msg += tr("; held at the deepest allowed where wider (clear the middle with a flat cutter)");
                }
                self.status = msg;
                self.cut2d.v_plan = Some((v, p));
            }
            Err(e) => {
                self.cut2d.v_plan = None;
                self.status = tf!("V-carve failed: {}", e);
            }
        }
    }

    pub(super) fn vcarve_dialog_ui(&mut self, ctx: &egui::Context) {
        if !self.cut2d.v_open {
            return;
        }
        let (mut generate, mut save, mut close) = (false, false, false);
        let planned = self.cut2d.v_plan.is_some();
        let (p, post) = (&mut self.cut2d.v_params, &mut self.cam.post);
        crate::ui::task_window(tr("V-carve")).show(ctx, |ui| {
            ui.weak(tr(
                "A V cutter along the middle of the visible bodies' outline (their section \
                     halfway up), as deep as the shape is wide, into their top.",
            ));
            egui::Grid::new("vcarve").num_columns(2).show(ui, |ui| {
                let row =
                    |ui: &mut egui::Ui, label: &str, v: &mut f64, speed: f64, lo: f64, hi: f64| {
                        ui.label(tr(label));
                        ui.add(egui::DragValue::new(v).speed(speed).range(lo..=hi));
                        ui.end_row();
                    };
                row(ui, "Cutter angle (°)", &mut p.angle, 1.0, 10.0, 170.0);
                row(ui, "Deepest (mm)", &mut p.max_depth, 0.1, 0.0, 100.0);
                row(
                    ui,
                    "Outline sampled every (mm)",
                    &mut p.spacing,
                    0.01,
                    0.01,
                    5.0,
                );
                row(ui, "Feed (mm/min)", &mut p.feed, 10.0, 1.0, 1e5);
                row(
                    ui,
                    "Plunge feed (mm/min)",
                    &mut p.plunge_feed,
                    10.0,
                    1.0,
                    1e5,
                );
                row(ui, "Spindle (rpm)", &mut p.spindle, 100.0, 0.0, 1e5);
                row(ui, "Clearance (mm)", &mut p.clearance, 0.5, 0.5, 200.0);
            });
            super::cam::post_ui(ui, post);
            ui.horizontal_wrapped(|ui| {
                generate = ui.button(tr("Generate")).clicked();
                save = ui
                    .add_enabled(planned, egui::Button::new(tr("Save G-code…")))
                    .clicked();
                close = ui.button(tr("Close")).clicked();
            });
        });
        if generate {
            self.vcarve_generate();
        }
        if save {
            if let Some((v, p)) = &self.cut2d.v_plan {
                if let Some(path) =
                    super::cam::gcode_dialog("vcarve", &self.cam.post.style().extension)
                {
                    let text = write(
                        &nurbix_mesh::vcarve::program(v, p, &super::cam::title_of(&path)),
                        &self.cam.post,
                    );
                    self.status = super::cam::write_gcode(&path, Some(text));
                }
            }
        }
        if close {
            self.cut2d.v_open = false;
            self.cut2d.v_plan = None;
        }
    }

    /// The V-carve's runs (cyan to violet with depth) and the planned contours on the sheet's
    /// top: paths in cyan (outlines) or amber (holes),
    /// leads in white, tabs in red.
    pub(super) fn draw_cut2d(&self, ui: &egui::Ui, rect: Rect) {
        if let Some((v, p)) = &self.cut2d.v_plan {
            // the V-carve's runs, darker the deeper
            let painter = ui.painter_at(rect);
            for run in &v.paths {
                let pts: Vec<Pos2> = run
                    .iter()
                    .filter_map(|q| {
                        self.camera
                            .project(
                                Vec3::new(q[0], q[1], q[2]),
                                rect.width() as f64,
                                rect.height() as f64,
                            )
                            .map(|s| Pos2::new(rect.left() + s[0] as f32, rect.top() + s[1] as f32))
                    })
                    .collect();
                let deep = run.iter().map(|q| p.top - q[2]).fold(0.0f64, f64::max);
                let t = (deep / p.max_depth.max(1e-9)).clamp(0.0, 1.0) as f32;
                // cyan where shallow to violet where deep (clear of the parts' warm colours)
                let col =
                    Color32::from_rgb((60.0 + 150.0 * t) as u8, (220.0 - 160.0 * t) as u8, 255);
                painter.add(egui::Shape::line(pts, Stroke::new(1.5, col)));
            }
        }
        // (a sheet of the nesting is shown in its window)
        let Some((cut, p)) = self
            .cut2d
            .plan
            .as_ref()
            .filter(|_| self.cut2d.from.is_none())
        else {
            return;
        };
        let painter = ui.painter_at(rect);
        let proj = |q: [f64; 2]| {
            self.camera
                .project(
                    Vec3::new(q[0], q[1], p.top),
                    rect.width() as f64,
                    rect.height() as f64,
                )
                .map(|s| Pos2::new(rect.left() + s[0] as f32, rect.top() + s[1] as f32))
        };
        let line = |pts: &[[f64; 2]], col: Color32, w: f32| {
            let s: Vec<Pos2> = pts.iter().filter_map(|q| proj(*q)).collect();
            painter.add(egui::Shape::line(s, Stroke::new(w, col)));
        };
        for c in &cut.contours {
            let col = if c.outline {
                Color32::from_rgb(80, 215, 255)
            } else {
                Color32::from_rgb(255, 190, 70)
            };
            line(&c.path, col, 1.5);
            line(&c.lead_in, Color32::WHITE, 1.5);
            line(&c.lead_out, Color32::WHITE, 1.0);
            // each tab: the stretch of the path it spans
            for &(a, b) in &c.tabs {
                let mut s = 0.0;
                let mut stretch = Vec::new();
                for w in c.path.windows(2) {
                    let l = (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]);
                    for k in 0..=8 {
                        let at = s + l * k as f64 / 8.0;
                        if at >= a && at <= b {
                            let t = k as f64 / 8.0;
                            stretch.push([
                                w[0][0] + (w[1][0] - w[0][0]) * t,
                                w[0][1] + (w[1][1] - w[0][1]) * t,
                            ]);
                        }
                    }
                    s += l;
                }
                line(&stretch, Color32::from_rgb(240, 70, 70), 4.0);
            }
            if let Some(q) = proj(c.lead_in.first().copied().unwrap_or(c.path[0])) {
                painter.circle_filled(q, 3.0, Color32::WHITE);
            }
        }
    }
}
