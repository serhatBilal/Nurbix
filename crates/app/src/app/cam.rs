//! CAM ▸ 2.5D roughing (and rest roughing after a larger tool), 3-axis finishing and drilling:
//! tool paths for the visible bodies, previewed in the viewport and saved as G-code for the
//! chosen controller.

use super::controllers::{controller_list, name_of};
use super::NurbixApp;
use crate::i18n::{tf, tr};
use crate::model::refresh_cache;
use eframe::egui::{self, Color32, Pos2, Rect, Stroke};
use nurbix_mesh::cam::{finish_walls_floors, rest_rough, rough, CamParams, PreviousTool, Toolpath};
use nurbix_mesh::drill::{groups, CycleKind, DrillParams, Hole};
use nurbix_mesh::finish::{finish, rest_finish, Cutter, Finish, FinishParams, Strategy};
use nurbix_mesh::post::{write, Machine, Post};
use nurbix_mesh::stock::{Report, Shape, Sim, Stock, Tool};
use nurbix_mesh::TriMesh;
use nurbix_nurbs::Vec3;

/// What the 2.5D dialog makes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CamOp {
    Rough,
    Rest,
    Finish,
}

/// The roughing and finishing dialogs' settings and the last computed paths.
pub struct CamState {
    pub params: CamParams,
    pub open: bool,
    pub paths: Option<Toolpath>,
    /// Roughing, rest roughing (only what a larger tool, `prev`, left: by default the last
    /// roughing's tool), or finishing the walls and floors.
    pub op: CamOp,
    /// What finishing does.
    pub walls: bool,
    pub floors: bool,
    pub prev: PreviousTool,
    pub finish: FinishParams,
    pub finish_open: bool,
    pub finish_paths: Option<Finish>,
    /// Rest finishing after a larger tool (by default the last finishing's).
    pub finish_rest: bool,
    pub finish_prev: (Cutter, f64),
    /// The controller G-code is written for (both dialogs).
    pub post: Post,
    pub drill: DrillParams,
    pub drill_open: bool,
    /// The holes found for drilling and the top of the visible bodies.
    pub drill_holes: Option<(Vec<Hole>, f64)>,
    /// Stock simulation: its window, settings and last result.
    pub sim_open: bool,
    /// The end mills' flute length as a multiple of their diameter (0: not checked).
    pub sim_flute: f64,
    /// Stock over the part's top.
    pub sim_above: f64,
    pub sim: Option<SimResult>,
}

/// One program to simulate: what it is, its moves, its tools by number and the first tool.
type SimRun = (String, nurbix_mesh::post::Program, Vec<(u32, Tool)>, Tool);

/// A stock simulation's outcome.
pub struct SimResult {
    pub report: Report,
    /// What ran, in order.
    pub ran: Vec<String>,
    pub stock: Stock,
    pub seconds: f64,
}

impl Default for CamState {
    fn default() -> Self {
        CamState {
            params: CamParams::default(),
            open: false,
            paths: None,
            op: CamOp::Rough,
            walls: true,
            floors: true,
            prev: PreviousTool {
                tool_diameter: 12.0,
                stepdown: 3.0,
                allowance: 0.0,
            },
            finish: FinishParams::default(),
            finish_open: false,
            finish_paths: None,
            finish_rest: false,
            finish_prev: (Cutter::Ball, 10.0),
            // arcs within 0.01 mm of the toolpath's lines: shorter programs, smoother motion
            post: Post {
                arc_tolerance: 0.01,
                ..Post::default()
            },
            drill: DrillParams::default(),
            drill_open: false,
            drill_holes: None,
            sim_open: false,
            sim_flute: 3.0,
            sim_above: 0.0,
            sim: None,
        }
    }
}

impl NurbixApp {
    /// All visible bodies as one world-space mesh.
    fn cam_mesh(&mut self) -> TriMesh {
        refresh_cache(&self.bodies, &mut self.cache);
        let mut out = TriMesh::default();
        for b in self.bodies.iter().filter(|b| b.visible) {
            let Some(built) = self.cache.get(b.id) else {
                continue;
            };
            let wx = b.world_xform();
            out.append(&TriMesh {
                vertices: built.mesh.vertices.iter().map(|v| wx.point(*v)).collect(),
                normals: Vec::new(),
                triangles: built.mesh.triangles.clone(),
            });
        }
        out
    }

    pub(super) fn cam_generate(&mut self) {
        self.when_built(Self::cam_generate_built);
    }

    fn cam_generate_built(&mut self) {
        let mesh = self.cam_mesh();
        let (op, params, prev) = (self.cam.op, self.cam.params.clone(), self.cam.prev.clone());
        let (walls, floors) = (self.cam.walls, self.cam.floors);
        let what = match op {
            CamOp::Rest => tf!("Rest roughing after D{}", prev.tool_diameter),
            CamOp::Finish => tr("Finishing").to_string(),
            CamOp::Rough => tr("Roughing").to_string(),
        };
        self.run_task(what.clone(), &self.visible_ids(), move || {
            let t = std::time::Instant::now();
            let result = match op {
                CamOp::Rest => rest_rough(&mesh, &params, &prev),
                CamOp::Finish => finish_walls_floors(&mesh, &params, walls, floors),
                CamOp::Rough => rough(&mesh, &params),
            };
            let took = t.elapsed();
            Box::new(move |app| app.cam_take(op, what, params, result, took))
        });
    }

    /// The bodies shown.
    pub(super) fn visible_ids(&self) -> Vec<u64> {
        self.bodies
            .iter()
            .filter(|b| b.visible)
            .map(|b| b.id)
            .collect()
    }

    /// Paths worked out with `params` taken into the dialog.
    fn cam_take(
        &mut self,
        op: CamOp,
        what: String,
        params: CamParams,
        result: Result<Toolpath, String>,
        took: std::time::Duration,
    ) {
        match result {
            Ok(tp) => {
                let paths: usize = tp.passes.iter().map(|p| p.paths.len()).sum();
                let prog = nurbix_mesh::cam::program(&tp, &params, "timing");
                self.status = tf!(
                    "{}: {} depths, {} paths, cut {} mm ({}), in {}",
                    what,
                    tp.passes.len(),
                    paths,
                    format!("{:.0}", tp.cut_length),
                    self.time_text(&prog),
                    format!("{took:.1?}")
                );
                if op == CamOp::Rough {
                    // a rest pass after this one starts from this tool
                    let p = &params;
                    self.cam.prev = PreviousTool {
                        tool_diameter: p.tool_diameter,
                        stepdown: p.stepdown,
                        allowance: p.allowance,
                    };
                }
                self.cam.paths = Some(tp);
            }
            Err(e) => {
                self.cam.paths = None;
                self.status = tf!("{} failed: {}", what, e);
            }
        }
    }

    fn cam_save(&mut self) {
        let Some(tp) = &self.cam.paths else {
            return;
        };
        let name = if tp.rest_after.is_some() {
            "rest"
        } else {
            "roughing"
        };
        let Some(path) = gcode_dialog(name, &self.cam.post.style().extension) else {
            return;
        };
        let text = self.roughing_gcode(&title_of(&path));
        self.status = write_gcode(&path, text);
    }

    /// The roughing paths as G-code for the chosen controller.
    pub(super) fn roughing_gcode(&self, title: &str) -> Option<String> {
        let tp = self.cam.paths.as_ref()?;
        let prog = nurbix_mesh::cam::program(tp, &self.cam.params, title);
        Some(write(&prog, &self.cam.post))
    }

    /// The finishing paths as G-code for the chosen controller.
    pub(super) fn finishing_gcode(&self, title: &str) -> Option<String> {
        let f = self.cam.finish_paths.as_ref()?;
        let prog = nurbix_mesh::finish::program(f, &self.cam.finish, title);
        Some(write(&prog, &self.cam.post))
    }

    pub(super) fn cam_dialog_ui(&mut self, ctx: &egui::Context) {
        if !self.cam.open {
            return;
        }
        let (mut generate, mut save, mut close) = (false, false, false);
        let mut simulate = false;
        let (p, op, prev) = (&mut self.cam.params, &mut self.cam.op, &mut self.cam.prev);
        let (walls, floors) = (&mut self.cam.walls, &mut self.cam.floors);
        crate::ui::task_window(tr("2.5D milling")).show(ctx, |ui| {
            ui.weak(tr(
                "Flat end mill from above (+Z), all visible bodies, stock = outline + margin.",
            ));
            ui.horizontal_wrapped(|ui| {
                ui.radio_value(op, CamOp::Rough, tr("Roughing"));
                ui.radio_value(op, CamOp::Rest, tr("Rest roughing"));
                ui.radio_value(op, CamOp::Finish, tr("Finishing"));
            });
            if *op == CamOp::Finish {
                ui.horizontal_wrapped(|ui| {
                    ui.checkbox(walls, tr("Walls"));
                    ui.checkbox(floors, tr("Floors"));
                })
                .response
                .on_hover_text(tr(
                    "No allowance: the walls a tool radius off at every stepdown and at \
                         every floor's height, the floors pocketed at their heights.",
                ));
            }
            let rest = *op == CamOp::Rest;
            egui::Grid::new("cam").num_columns(2).show(ui, |ui| {
                let row = |ui: &mut egui::Ui, label: &str, v: &mut f64, speed: f64, max: f64| {
                    ui.label(tr(label));
                    ui.add(egui::DragValue::new(v).speed(speed).range(0.0..=max));
                    ui.end_row();
                };
                row(ui, "Tool diameter (mm)", &mut p.tool_diameter, 0.1, 100.0);
                let mut pct = p.stepover * 100.0;
                row(ui, "Stepover (% of D)", &mut pct, 1.0, 100.0);
                p.stepover = (pct / 100.0).clamp(0.01, 1.0);
                row(ui, "Stepdown (mm)", &mut p.stepdown, 0.1, 100.0);
                row(ui, "Allowance (mm)", &mut p.allowance, 0.01, 10.0);
                row(ui, "Stock margin (mm)", &mut p.stock_margin, 0.1, 100.0);
                row(ui, "Clearance (mm)", &mut p.clearance, 0.5, 200.0);
                row(ui, "Feed (mm/min)", &mut p.feed, 10.0, 1e5);
                row(ui, "Plunge feed (mm/min)", &mut p.plunge_feed, 10.0, 1e5);
                row(ui, "Spindle (rpm)", &mut p.spindle, 100.0, 1e5);
                row(
                    ui,
                    "Ramp angle (°, 0 = plunge)",
                    &mut p.ramp_angle,
                    0.1,
                    45.0,
                );
            });
            if *op == CamOp::Rough {
                ui.checkbox(&mut p.adaptive, tr("Adaptive clearing"))
                    .on_hover_text(tr(
                        "the load held at the stepover all the way (no full-width cuts into \
                             corners): the tool turns to keep the area it cuts per step the same, \
                             links through what it has cut, enters closed pockets on a helix",
                    ));
            }
            if rest {
                ui.weak(tr(
                    "Corners and slots the larger tool could not reach, and the steps its \
                         stepdown left on slopes. The last roughing's tool is filled in.",
                ));
                egui::Grid::new("cam_rest").num_columns(2).show(ui, |ui| {
                    let row =
                        |ui: &mut egui::Ui, label: &str, v: &mut f64, speed: f64, max: f64| {
                            ui.label(tr(label));
                            ui.add(egui::DragValue::new(v).speed(speed).range(0.0..=max));
                            ui.end_row();
                        };
                    row(
                        ui,
                        "Previous tool diameter (mm)",
                        &mut prev.tool_diameter,
                        0.1,
                        100.0,
                    );
                    row(ui, "Previous stepdown (mm)", &mut prev.stepdown, 0.1, 100.0);
                    row(
                        ui,
                        "Previous allowance (mm)",
                        &mut prev.allowance,
                        0.01,
                        10.0,
                    );
                });
            }
            post_ui(ui, &mut self.cam.post);
            ui.horizontal_wrapped(|ui| {
                generate = ui.button(tr("Generate")).clicked();
                save = ui
                    .add_enabled(
                        self.cam.paths.is_some(),
                        egui::Button::new(tr("Save G-code…")),
                    )
                    .clicked();
                simulate = ui
                    .add_enabled(
                        self.cam.paths.is_some(),
                        egui::Button::new(tr("Simulate stock…")),
                    )
                    .clicked();
                close = ui.button(tr("Close")).clicked();
            });
        });
        p.tool_diameter = p.tool_diameter.max(0.01);
        p.stepdown = p.stepdown.max(0.01);
        prev.tool_diameter = prev.tool_diameter.max(0.01);
        prev.stepdown = prev.stepdown.max(0.01);
        if generate {
            self.cam_generate();
        }
        if save {
            self.cam_save();
        }
        if simulate {
            self.sim_run();
        }
        if close {
            self.cam.open = false;
            self.cam.paths = None;
        }
    }

    /// The computed paths in the viewport: roughing coloured by depth (rest roughing in orange
    /// shades), finishing in cyan.
    pub(super) fn draw_toolpaths(&self, ui: &egui::Ui, rect: Rect) {
        if let Some((holes, top)) = &self.cam.drill_holes {
            // each hole's drill stroke, from the initial level to the tip's depth
            let painter = ui.painter_at(rect);
            let p = &self.cam.drill;
            let up = top + p.clearance;
            for h in holes {
                let ends = [
                    Vec3::new(h.x, h.y, up),
                    Vec3::new(h.x, h.y, nurbix_mesh::drill::depth(h, p)),
                ]
                .map(|q| {
                    self.camera
                        .project(q, rect.width() as f64, rect.height() as f64)
                        .map(|p| Pos2::new(rect.left() + p[0] as f32, rect.top() + p[1] as f32))
                });
                if let [Some(a), Some(b)] = ends {
                    let col = Color32::from_rgb(255, 220, 60);
                    painter.line_segment([a, b], Stroke::new(2.0, col));
                    painter.circle_stroke(b, 3.0, Stroke::new(1.5, col));
                }
            }
        }
        if let Some(f) = &self.cam.finish_paths {
            let painter = ui.painter_at(rect);
            let col = Color32::from_rgb(80, 215, 255);
            for path in &f.paths {
                let pts: Vec<Pos2> = path
                    .iter()
                    .filter_map(|q| {
                        self.camera
                            .project(*q, rect.width() as f64, rect.height() as f64)
                            .map(|p| Pos2::new(rect.left() + p[0] as f32, rect.top() + p[1] as f32))
                    })
                    .collect();
                painter.add(egui::Shape::line(pts, Stroke::new(1.0, col)));
            }
        }
        let Some(tp) = &self.cam.paths else {
            return;
        };
        let painter = ui.painter_at(rect);
        let proj = |x: f64, y: f64, z: f64| {
            self.camera
                .project(
                    Vec3::new(x, y, z),
                    rect.width() as f64,
                    rect.height() as f64,
                )
                .map(|p| Pos2::new(rect.left() + p[0] as f32, rect.top() + p[1] as f32))
        };
        let n = tp.passes.len().max(2) as f32;
        // ramps into each depth, in white
        if self.cam.params.ramp_angle > 0.0 && tp.rest_after.is_none() && !tp.finishing {
            for (k, pass) in tp.passes.iter().enumerate() {
                let above = if k == 0 { tp.top } else { tp.passes[k - 1].z };
                for (i, (path, &linked)) in pass.paths.iter().zip(&pass.linked).enumerate() {
                    // (an open path starts in the air: straight down, no ramp)
                    if linked || pass.is_open(i) {
                        continue;
                    }
                    let Some(r) = nurbix_mesh::cam::ramp(
                        path,
                        above + nurbix_mesh::cam::RAMP_GAP,
                        pass.z,
                        &self.cam.params,
                    ) else {
                        continue;
                    };
                    let pts: Vec<Pos2> =
                        r.iter().filter_map(|(q, z)| proj(q[0], q[1], *z)).collect();
                    painter.add(egui::Shape::line(pts, Stroke::new(1.5, Color32::WHITE)));
                }
            }
        }
        for (k, pass) in tp.passes.iter().enumerate() {
            let t = k as f32 / (n - 1.0);
            let col = if tp.rest_after.is_some() {
                Color32::from_rgb(255, (200.0 - 90.0 * t) as u8, (60.0 - 40.0 * t) as u8)
            } else {
                Color32::from_rgb((60.0 + 190.0 * t) as u8, (200.0 - 120.0 * t) as u8, 255)
            };
            for (i, path) in pass.paths.iter().enumerate() {
                let mut pts: Vec<Pos2> = path
                    .iter()
                    .filter_map(|q| proj(q[0], q[1], pass.z))
                    .collect();
                if let Some(f) = pts.first().copied().filter(|_| !pass.is_open(i)) {
                    pts.push(f);
                }
                painter.add(egui::Shape::line(pts, Stroke::new(1.0, col)));
            }
        }
    }

    pub(super) fn finish_generate(&mut self) {
        self.when_built(Self::finish_generate_built);
    }

    fn finish_generate_built(&mut self) {
        let mesh = self.cam_mesh();
        let (rest, params, prev) = (
            self.cam.finish_rest,
            self.cam.finish.clone(),
            self.cam.finish_prev,
        );
        self.run_task(tr("Finishing").into(), &self.visible_ids(), move || {
            let t = std::time::Instant::now();
            let result = if rest {
                rest_finish(&mesh, &params, prev)
            } else {
                finish(&mesh, &params)
            };
            let took = t.elapsed();
            Box::new(move |app| app.finish_take(rest, params, result, took))
        });
    }

    fn finish_take(
        &mut self,
        rest: bool,
        params: FinishParams,
        result: Result<Finish, String>,
        took: std::time::Duration,
    ) {
        match result {
            Ok(f) => {
                if !rest {
                    // a rest pass after this one starts from this tool
                    self.cam.finish_prev = (params.cutter, params.tool_diameter);
                }
                let points: usize = f.paths.iter().map(|p| p.len()).sum();
                let prog = nurbix_mesh::finish::program(&f, &params, "timing");
                self.status = tf!(
                    "Finishing: {} paths, {} points, cut {} mm ({}), in {}",
                    f.paths.len(),
                    points,
                    format!("{:.0}", f.cut_length),
                    self.time_text(&prog),
                    format!("{took:.1?}")
                );
                self.cam.finish_paths = Some(f);
            }
            Err(e) => {
                self.cam.finish_paths = None;
                self.status = tf!("Finishing failed: {}", e);
            }
        }
    }

    fn finish_save(&mut self) {
        if self.cam.finish_paths.is_none() {
            return;
        }
        let Some(path) = gcode_dialog("finishing", &self.cam.post.style().extension) else {
            return;
        };
        let text = self.finishing_gcode(&title_of(&path));
        self.status = write_gcode(&path, text);
    }

    /// The holes a drill reaches from above in the visible bodies.
    pub(super) fn drill_find(&mut self) {
        self.when_built(Self::drill_find_built);
    }

    fn drill_find_built(&mut self) {
        refresh_cache(&self.bodies, &mut self.cache);
        let mut holes = Vec::new();
        let mut top = f64::MIN;
        for b in self.bodies.iter().filter(|b| b.visible) {
            let Some(built) = self.cache.get(b.id) else {
                continue;
            };
            let wx = b.world_xform();
            for v in built.mesh.vertices.iter() {
                top = top.max(wx.point(*v).z);
            }
            if let Some(part) = &built.part {
                holes.extend(nurbix_brep::drill_holes(part, &built.mesh, &wx));
            }
        }
        if holes.is_empty() {
            self.cam.drill_holes = None;
            self.status =
                tr("No round vertical holes open from above in the visible bodies").to_string();
            return;
        }
        let sizes = groups(&holes, &self.cam.drill).len();
        self.status = tf!("Drilling: {} holes in {} sizes", holes.len(), sizes);
        self.cam.drill_holes = Some((holes, top));
    }

    /// The drilling program as G-code for the chosen controller.
    pub(super) fn drilling_gcode(&self, title: &str) -> Option<String> {
        let (holes, top) = self.cam.drill_holes.as_ref()?;
        let prog = nurbix_mesh::drill::program(holes, *top, &self.cam.drill, title).ok()?;
        Some(write(&prog, &self.cam.post))
    }

    fn drill_save(&mut self) {
        if self.cam.drill_holes.is_none() {
            return;
        }
        let Some(path) = gcode_dialog("drilling", &self.cam.post.style().extension) else {
            return;
        };
        let text = self.drilling_gcode(&title_of(&path));
        self.status = write_gcode(&path, text);
    }

    pub(super) fn drill_dialog_ui(&mut self, ctx: &egui::Context) {
        if !self.cam.drill_open {
            return;
        }
        let (mut find, mut save, mut close) = (false, false, false);
        let mut simulate = false;
        let (p, post, found) = (
            &mut self.cam.drill,
            &mut self.cam.post,
            &self.cam.drill_holes,
        );
        crate::ui::task_window(tr("Drilling")).show(ctx, |ui| {
            ui.weak(tr(
                "Round vertical holes open from above in the visible bodies, one drill per \
                     size; counterbores and countersinks are left for milling.",
            ));
            match found {
                Some((holes, _)) => {
                    for g in groups(holes, p) {
                        let through = g.holes.iter().filter(|h| h.through).count();
                        ui.label(tf!(
                            "T{}: drill D{:.3}, {} holes ({} through)",
                            g.tool,
                            g.diameter,
                            g.holes.len(),
                            through
                        ));
                    }
                }
                None => {
                    ui.label(tr("No holes found yet."));
                }
            }
            ui.horizontal_wrapped(|ui| {
                ui.label(tr("Cycle"));
                ui.radio_value(&mut p.cycle, CycleKind::Drill, tr("G81 drill"));
                ui.radio_value(&mut p.cycle, CycleKind::Dwell, tr("G82 dwell"));
                ui.radio_value(&mut p.cycle, CycleKind::Peck, tr("G83 peck"));
            });
            egui::Grid::new("drill").num_columns(2).show(ui, |ui| {
                let row = |ui: &mut egui::Ui, label: &str, v: &mut f64, speed: f64, max: f64| {
                    ui.label(tr(label));
                    ui.add(egui::DragValue::new(v).speed(speed).range(0.0..=max));
                    ui.end_row();
                };
                match p.cycle {
                    CycleKind::Dwell => row(ui, "Dwell (s)", &mut p.dwell, 0.05, 60.0),
                    CycleKind::Peck => row(ui, "Peck depth (mm)", &mut p.peck, 0.1, 50.0),
                    CycleKind::Drill | CycleKind::Tap(_) | CycleKind::Bore => {}
                }
                row(ui, "Retract above the hole (mm)", &mut p.retract, 0.1, 50.0);
                row(ui, "Clearance (mm)", &mut p.clearance, 0.5, 200.0);
                row(ui, "Breakthrough (mm)", &mut p.breakthrough, 0.1, 20.0);
                row(ui, "Point angle (°)", &mut p.point_angle, 1.0, 180.0);
                row(ui, "Feed (mm/min)", &mut p.feed, 10.0, 1e5);
                row(ui, "Spindle (rpm)", &mut p.spindle, 100.0, 1e5);
                ui.label(tr("First tool number"));
                ui.add(egui::DragValue::new(&mut p.first_tool).range(1..=999));
                ui.end_row();
            });
            post_ui(ui, post);
            ui.horizontal_wrapped(|ui| {
                find = ui.button(tr("Find holes")).clicked();
                save = ui
                    .add_enabled(found.is_some(), egui::Button::new(tr("Save G-code…")))
                    .clicked();
                simulate = ui
                    .add_enabled(found.is_some(), egui::Button::new(tr("Simulate stock…")))
                    .clicked();
                close = ui.button(tr("Close")).clicked();
            });
        });
        p.peck = p.peck.max(0.01);
        p.point_angle = p.point_angle.clamp(30.0, 180.0);
        if find {
            self.drill_find();
        }
        if save {
            self.drill_save();
        }
        if simulate {
            self.sim_run();
        }
        if close {
            self.cam.drill_open = false;
            self.cam.drill_holes = None;
        }
    }

    pub(super) fn finish_dialog_ui(&mut self, ctx: &egui::Context) {
        if !self.cam.finish_open {
            return;
        }
        let (mut generate, mut save, mut close) = (false, false, false);
        let mut simulate = false;
        let has = self.cam.finish_paths.is_some();
        let (p, post) = (&mut self.cam.finish, &mut self.cam.post);
        let (rest, prev) = (&mut self.cam.finish_rest, &mut self.cam.finish_prev);
        crate::ui::task_window(tr("3-axis finishing"))
            .show(ctx, |ui| {
                ui.weak(tr(
                    "Tool from above (+Z) over all visible bodies; tip positions in the G-code.",
                ));
                ui.horizontal_wrapped(|ui| {
                    ui.label(tr("Tool"));
                    ui.radio_value(&mut p.cutter, Cutter::Ball, tr("Ball"));
                    ui.radio_value(&mut p.cutter, Cutter::Flat, tr("Flat"));
                    ui.radio_value(&mut p.cutter, Cutter::Bull, tr("Bull nose"));
                    if p.cutter == Cutter::Bull {
                        ui.label(tr("corner R"));
                        ui.add(
                            egui::DragValue::new(&mut p.corner)
                                .speed(0.05)
                                .range(0.0..=0.5 * p.tool_diameter),
                        );
                    }
                });
                ui.horizontal_wrapped(|ui| {
                    ui.label(tr("Strategy"));
                    ui.radio_value(&mut p.strategy, Strategy::RasterX, tr("Raster X"));
                    ui.radio_value(&mut p.strategy, Strategy::RasterY, tr("Raster Y"));
                    ui.radio_value(&mut p.strategy, Strategy::Waterline, tr("Waterline"));
                });
                egui::Grid::new("finish").num_columns(2).show(ui, |ui| {
                    let row =
                        |ui: &mut egui::Ui, label: &str, v: &mut f64, speed: f64, max: f64| {
                            ui.label(tr(label));
                            ui.add(egui::DragValue::new(v).speed(speed).range(0.0..=max));
                            ui.end_row();
                        };
                    row(ui, "Tool diameter (mm)", &mut p.tool_diameter, 0.1, 100.0);
                    row(ui, "Stepover (mm)", &mut p.stepover, 0.01, 50.0);
                    row(ui, "Level step, waterline (mm)", &mut p.z_step, 0.01, 50.0);
                    row(ui, "Tolerance (mm)", &mut p.tolerance, 0.001, 1.0);
                    row(ui, "Margin (mm)", &mut p.margin, 0.1, 100.0);
                    row(ui, "Clearance (mm)", &mut p.clearance, 0.5, 200.0);
                    row(ui, "Feed (mm/min)", &mut p.feed, 10.0, 1e5);
                    row(ui, "Plunge feed (mm/min)", &mut p.plunge_feed, 10.0, 1e5);
                    row(ui, "Spindle (rpm)", &mut p.spindle, 100.0, 1e5);
                });
                ui.checkbox(rest, tr("Rest machining: only what a larger tool left"))
                    .on_hover_text(tr(
                        "Raster passes only where the larger finishing tool could not reach \
                         (concave corners and tight fillets). The last finishing's tool is filled in.",
                    ));
                if *rest {
                    ui.horizontal_wrapped(|ui| {
                        ui.label(tr("Previous tool"));
                        ui.radio_value(&mut prev.0, Cutter::Ball, tr("Ball"));
                        ui.radio_value(&mut prev.0, Cutter::Flat, tr("Flat"));
                        ui.radio_value(&mut prev.0, Cutter::Bull, tr("Bull nose"));
                        ui.label(tr("D (mm)"));
                        ui.add(
                            egui::DragValue::new(&mut prev.1)
                                .speed(0.1)
                                .range(0.01..=100.0),
                        );
                    });
                }
                post_ui(ui, post);
                ui.horizontal_wrapped(|ui| {
                    generate = ui.button(tr("Generate")).clicked();
                    save = ui
                        .add_enabled(has, egui::Button::new(tr("Save G-code…")))
                        .clicked();
                    simulate = ui
                        .add_enabled(has, egui::Button::new(tr("Simulate stock…")))
                        .clicked();
                    close = ui.button(tr("Close")).clicked();
                });
            });
        p.tool_diameter = p.tool_diameter.max(0.01);
        p.corner = p.corner.clamp(0.0, 0.5 * p.tool_diameter);
        p.stepover = p.stepover.max(0.005);
        p.z_step = p.z_step.max(0.005);
        p.tolerance = p.tolerance.max(1e-4);
        if generate {
            self.finish_generate();
        }
        if save {
            self.finish_save();
        }
        if simulate {
            self.sim_run();
        }
        if close {
            self.cam.finish_open = false;
            self.cam.finish_paths = None;
        }
    }
}

impl NurbixApp {
    /// Cuts a block round the visible bodies with the paths made so far, in order: roughing
    /// (or rest roughing, or 2.5D finishing), 3-axis finishing, drilling.
    pub(super) fn sim_run(&mut self) {
        self.cam.sim_open = true;
        self.when_built(Self::sim_run_built);
    }

    fn sim_run_built(&mut self) {
        let mesh = self.cam_mesh();
        let Some((lo, hi)) = mesh.bounds() else {
            self.status = tr("Simulate stock: nothing visible to machine").into();
            return;
        };
        let flute = |d: f64| self.cam.sim_flute.max(0.0) * d;
        let end_mill = |shape: Shape, d: f64| Tool {
            shape,
            diameter: d,
            flute: flute(d),
            ..Tool::default()
        };
        let mut runs: Vec<SimRun> = Vec::new();
        if let Some(tp) = &self.cam.paths {
            let p = &self.cam.params;
            let what = match (tp.finishing, tp.rest_after) {
                (true, _) => tr("2.5D finishing").to_string(),
                (false, Some(d)) => tf!("Rest roughing after D{}", d),
                _ => tr("Roughing").to_string(),
            };
            let prog = nurbix_mesh::cam::program(tp, p, "simulation");
            runs.push((
                what,
                prog,
                Vec::new(),
                end_mill(Shape::Flat, p.tool_diameter),
            ));
        }
        if let Some(f) = &self.cam.finish_paths {
            let p = &self.cam.finish;
            let shape = match p.cutter {
                Cutter::Ball => Shape::Ball,
                Cutter::Flat => Shape::Flat,
                Cutter::Bull => Shape::Bull(p.corner),
            };
            let prog = nurbix_mesh::finish::program(f, p, "simulation");
            runs.push((
                tr("3-axis finishing").to_string(),
                prog,
                Vec::new(),
                end_mill(shape, p.tool_diameter),
            ));
        }
        if let Some((holes, top)) = &self.cam.drill_holes {
            let p = &self.cam.drill;
            if let Ok(prog) = nurbix_mesh::drill::program(holes, *top, p, "simulation") {
                let tools: Vec<(u32, Tool)> = groups(holes, p)
                    .iter()
                    .map(|g| {
                        let drill = Tool {
                            shape: Shape::Point(p.point_angle),
                            diameter: g.diameter,
                            ..Tool::default()
                        };
                        (g.tool, drill)
                    })
                    .collect();
                if let Some(&(_, first)) = tools.first() {
                    runs.push((tr("Drilling").to_string(), prog, tools, first));
                }
            }
        }
        if let Some((cut, p)) = &self.cut2d.plan {
            // (a sheet of the nesting is not what is shown)
            let here = self.cut2d.from.is_none();
            if here && p.machine == nurbix_mesh::cut2d::Machine::Router {
                let prog = nurbix_mesh::cut2d::program(cut, p, "simulation");
                runs.push((
                    tr("2D cutting").to_string(),
                    prog,
                    Vec::new(),
                    end_mill(Shape::Flat, p.width),
                ));
            }
        }
        if let Some((v, p)) = &self.cut2d.v_plan {
            runs.push((
                tr("V-carve").to_string(),
                nurbix_mesh::vcarve::program(v, p, "simulation"),
                Vec::new(),
                Tool {
                    shape: Shape::Point(p.angle),
                    diameter: 2.0 * p.max_depth * (0.5 * p.angle.to_radians()).tan() + 1.0,
                    ..Tool::default()
                },
            ));
        }
        if let Some(l) = &self.gview.loaded {
            let v = &self.gview;
            runs.push((
                l.name.clone(),
                l.program.clone(),
                Vec::new(),
                end_mill(v.shape, v.diameter),
            ));
        }
        if runs.is_empty() {
            self.cam.sim = None;
            self.status =
                tr("Simulate stock: make roughing, finishing or drilling paths first").into();
            return;
        }
        // cells an eighth of the smallest tool, at most about two million of them
        let smallest = runs
            .iter()
            .flat_map(|(_, _, tools, first)| {
                tools.iter().map(|t| t.1.diameter).chain([first.diameter])
            })
            .fold(f64::MAX, f64::min);
        let margin = self.cam.params.stock_margin.max(0.0);
        let area = (hi.x - lo.x + 2.0 * margin) * (hi.y - lo.y + 2.0 * margin);
        let cell = (smallest / 8.0).max((area / 2.0e6).sqrt());
        let tol = (2.0 * self.cam.finish.tolerance).max(0.02);
        let above = self.cam.sim_above;
        self.run_task(
            tr("Stock simulation").into(),
            &self.visible_ids(),
            move || {
                let t = std::time::Instant::now();
                let sim = Sim::new(&mesh, margin, above, cell, tol).map(|mut sim| {
                    let mut ran = Vec::new();
                    for (what, prog, tools, first) in &runs {
                        sim.run(prog, tools, *first);
                        ran.push(what.clone());
                    }
                    SimResult {
                        report: sim.report(),
                        ran,
                        stock: sim.stock,
                        seconds: t.elapsed().as_secs_f64(),
                    }
                });
                Box::new(move |app| app.sim_take(sim))
            },
        );
    }

    fn sim_take(&mut self, sim: Option<SimResult>) {
        let Some(sim) = sim else {
            self.status = tr("Simulate stock: nothing visible to machine").into();
            return;
        };
        let report = &sim.report;
        let warn = report.gouges + report.rapid_hits + report.shank_hits;
        self.status = if warn == 0 {
            tf!(
                "Simulate stock: {} mm³ removed, {} mm³ left (thickest {:.2} mm), no gouges or collisions",
                report.removed.round(),
                report.left.round(),
                report.thickest
            )
        } else {
            tf!(
                "Simulate stock: {} gouged cells, {} rapids through stock, {} cuts above the flutes",
                report.gouges,
                report.rapid_hits,
                report.shank_hits
            )
        };
        self.cam.sim = Some(sim);
    }

    /// The stock simulation's window: its settings and what it found.
    pub(super) fn sim_dialog_ui(&mut self, ctx: &egui::Context) {
        if !self.cam.sim_open {
            return;
        }
        let (mut rerun, mut add, mut close) = (false, false, false);
        crate::ui::task_window(tr("Stock simulation"))
            .show(ctx, |ui| {
                ui.weak(tr(
                    "A block round the visible bodies (the roughing's stock margin past them) cut by the paths made so far.",
                ));
                egui::Grid::new("sim").num_columns(2).show(ui, |ui| {
                    ui.label(tr("Stock above the top (mm)"));
                    ui.add(egui::DragValue::new(&mut self.cam.sim_above).speed(0.1).range(0.0..=1000.0));
                    ui.end_row();
                    ui.label(tr("Flute length (× diameter)"))
                        .on_hover_text(tr("end mills only; 0 leaves it unchecked"));
                    ui.add(egui::DragValue::new(&mut self.cam.sim_flute).speed(0.1).range(0.0..=50.0));
                    ui.end_row();
                });
                if let Some(r) = &self.cam.sim {
                    ui.separator();
                    ui.label(tf!("Ran: {} ({:.1} s, cells {:.3} mm)", r.ran.join(", "), r.seconds, r.stock.cell));
                    let rep = &r.report;
                    let at = |p: [f64; 3]| format!("({:.2}, {:.2}, {:.2})", p[0], p[1], p[2]);
                    // (a label in a grid runs on to the right unless told to wrap)
                    fn wrapped(ui: &mut egui::Ui, text: impl Into<egui::WidgetText>) {
                        ui.add(egui::Label::new(text).wrap());
                    }
                    egui::Grid::new("sim_report").num_columns(2).show(ui, |ui| {
                        ui.label(tr("Removed"));
                        ui.label(format!("{:.0} mm³", rep.removed));
                        ui.end_row();
                        ui.label(tr("Left on the part"));
                        if rep.left > 0.0 {
                            wrapped(ui, tf!("{} mm³, thickest {:.3} mm at {}", rep.left.round(), rep.thickest, at(rep.thickest_at)));
                        } else {
                            ui.label(tr("nothing"));
                        }
                        ui.end_row();
                        let bad = |ui: &mut egui::Ui, n: usize, text: String| {
                            if n == 0 {
                                ui.label(tr("none"));
                            } else {
                                let red = Color32::from_rgb(230, 80, 60);
                                wrapped(ui, egui::RichText::new(text).color(red));
                            }
                        };
                        ui.label(tr("Gouges"));
                        bad(ui, rep.gouges, tf!("{:.2} mm², {:.3} mm deep at {}", rep.gouge_area, rep.deepest_gouge, at(rep.gouge_at)));
                        ui.end_row();
                        ui.label(tr("Rapids through stock"));
                        bad(ui, rep.rapid_hits, tf!("{}, the first at {}", rep.rapid_hits, at(rep.rapid_at)));
                        ui.end_row();
                        ui.label(tr("Cuts above the flutes"));
                        bad(ui, rep.shank_hits, tf!("{}, the first at {}", rep.shank_hits, at(rep.shank_at)));
                        ui.end_row();
                    });
                }
                ui.horizontal_wrapped(|ui| {
                    rerun = ui.button(tr("Run again")).clicked();
                    add = ui
                        .add_enabled(self.cam.sim.is_some(), egui::Button::new(tr("Add the stock as a body")))
                        .clicked();
                    close = ui.button(tr("Close")).clicked();
                });
            });
        if rerun {
            self.sim_run();
        }
        if add {
            if let Some(r) = &self.cam.sim {
                let mesh = r.stock.mesh();
                let before = self.bodies.clone();
                let id = self.add(
                    crate::model::Geometry::Mesh(std::sync::Arc::new(mesh)),
                    [0.0; 3],
                );
                if let Some(b) = self.bodies.iter_mut().find(|b| b.id == id) {
                    b.name = tr("Simulated stock").to_string();
                }
                self.push_undo(before);
            }
        }
        if close {
            self.cam.sim_open = false;
            self.cam.sim = None;
        }
    }
}

/// The post-processor settings: controller, tool number, coolant, line numbers.
pub(super) fn post_ui(ui: &mut egui::Ui, post: &mut Post) {
    ui.label(egui::RichText::new(tr("Check every toolpath and the G-code (simulation, a dry run above the part) before running a machine.")).small().weak());
    egui::CollapsingHeader::new(tr("Post-processor"))
        .default_open(true)
        .show(ui, |ui| {
            egui::Grid::new("post").num_columns(2).show(ui, |ui| {
                ui.label(tr("Controller"));
                let now = name_of(post);
                // (one that cannot be used cannot be picked)
                let picked = controller_list(ui, "post_dialect", &now, Machine::Mill);
                if let Some(Ok(p)) = picked.map(|c| c.post()) {
                    (post.dialect, post.control) = (p.dialect, p.control);
                }
                ui.end_row();
                let style = post.style();
                ui.label(tr("Tool number"));
                let tool = egui::DragValue::new(&mut post.tool).range(1..=999);
                ui.add_enabled(style.names_tools(), tool);
                ui.end_row();
                if style.numbered().0 {
                    ui.label(tr("Program number (O)"));
                    ui.add(egui::DragValue::new(&mut post.program).range(1..=9999));
                    ui.end_row();
                }
            });
            ui.checkbox(&mut post.coolant, tr("Coolant (M8)"));
            ui.checkbox(&mut post.line_numbers, tr("Line numbers (N10, N20...)"));
            ui.horizontal_wrapped(|ui| {
                let mut arcs = post.arc_tolerance > 0.0;
                if ui
                    .checkbox(&mut arcs, tr("Arcs (G2/G3)"))
                    .on_hover_text(tr(
                        "Runs of short lines on a circle written as one arc, on a straight line as one move",
                    ))
                    .changed()
                {
                    post.arc_tolerance = if arcs { 0.01 } else { 0.0 };
                }
                if arcs {
                    ui.add(
                        egui::DragValue::new(&mut post.arc_tolerance)
                            .speed(0.001)
                            .range(0.0005..=0.5)
                            .suffix(" mm"),
                    )
                    .on_hover_text(tr("How far the arcs may stray from the toolpath's lines"));
                }
            });
        });
}

/// Where to save a program whose file ends with `ending`.
pub(super) fn gcode_dialog(name: &str, ending: &str) -> Option<std::path::PathBuf> {
    let ending = ending.trim().trim_start_matches('.');
    let mut all = vec!["nc", "gcode", "ngc", "tap", "mpf", "h"];
    if !ending.is_empty() && !all.contains(&ending) {
        all.insert(0, ending);
    }
    rfd::FileDialog::new()
        .add_filter("G-code", &all)
        .set_file_name(format!("{name}.{ending}").trim_end_matches('.'))
        .save_file()
}

pub(super) fn title_of(path: &std::path::Path) -> String {
    path.file_stem()
        .map(|s| s.to_string_lossy().into_owned())
        .unwrap_or_default()
}

pub(super) fn write_gcode(path: &std::path::Path, text: Option<String>) -> String {
    match text.map(|t| std::fs::write(path, t)) {
        Some(Ok(())) => tf!("G-code written to {}", path.display()),
        Some(Err(e)) => tf!("Save failed: {}", e),
        None => String::new(),
    }
}
