//! Modify ▸ Scale: the selected body made larger or smaller, by one factor or another along each
//! of its axes, or to a size asked for. A step of its history; a mesh is changed where it is.

use super::NurbixApp;
use crate::i18n::{tf, tr};
use crate::model::{FaceEdit, Geometry};
use eframe::egui::{self, Color32, Pos2, Rect, Stroke};
use nurbix_brep::stretch::Stretch;
use nurbix_nurbs::Vec3;
use std::sync::Arc;

/// The window, for the body it was opened on.
pub struct ScaleTool {
    body: u64,
    by: [f64; 3],
    /// Another factor along each axis.
    each: bool,
    /// What stays where it is: the body's middle, the middle of its underside, its origin.
    stays: usize,
    /// The body's box, in its own axes.
    bounds: (Vec3, Vec3),
}

const STAYS: [&str; 3] = [
    "The body's middle",
    "The middle of its underside",
    "The body's origin",
];

/// The most edges drawn as they will be; a body of more is shown by its box.
const MOST: usize = 3000;

impl ScaleTool {
    fn how(&self) -> Stretch {
        let about = self.about();
        Stretch {
            about: Vec3::new(about[0], about[1], about[2]),
            by: self.by,
        }
    }

    fn about(&self) -> [f64; 3] {
        let (lo, hi) = self.bounds;
        let mid = (lo + hi) * 0.5;
        match self.stays {
            0 => [mid.x, mid.y, mid.z],
            1 => [mid.x, mid.y, lo.z],
            _ => [0.0; 3],
        }
    }
}

impl NurbixApp {
    pub(super) fn open_scale(&mut self) {
        let Some(id) = self.selected else {
            return;
        };
        crate::model::refresh_cache(&self.bodies, &mut self.cache);
        let Some(built) = self.cache.get(id) else {
            return;
        };
        self.scale_tool = Some(ScaleTool {
            body: id,
            by: [1.0; 3],
            each: false,
            stays: 0,
            bounds: built.bounds,
        });
    }

    pub(super) fn scale_tool_ui(&mut self, ctx: &egui::Context) {
        let Some(mut d) = self.scale_tool.take() else {
            return;
        };
        // (the body is another once it is changed: its size has to be read anew)
        if self.selected != Some(d.body) {
            return;
        }
        let (mut open, mut apply) = (true, false);
        crate::ui::task_window(tr("Scale"))
            .open(&mut open)
            .show(ctx, |ui| {
                ui.horizontal_wrapped(|ui| {
                    for (each, name) in [(false, "Uniform"), (true, "Along each axis")] {
                        if ui.selectable_label(d.each == each, tr(name)).clicked() {
                            d.each = each;
                            d.by = [d.by[0]; 3];
                        }
                    }
                });
                let size = d.bounds.1 - d.bounds.0;
                let size = [size.x, size.y, size.z];
                if !d.each {
                    ui.horizontal_wrapped(|ui| {
                        ui.label(tr("Factor"));
                        if factor(ui, &mut d.by[0]).changed() {
                            d.by = [d.by[0]; 3];
                        }
                    });
                }
                egui::Grid::new("scale").num_columns(3).show(ui, |ui| {
                    ui.label("");
                    ui.weak(tr("New size"));
                    if d.each {
                        ui.weak(tr("Factor"));
                    }
                    ui.end_row();
                    for k in 0..3 {
                        ui.label(["X", "Y", "Z"][k]);
                        // (a size asked for tells the factor; a flat body has none to tell)
                        let mut to = size[k] * d.by[k];
                        let drag = crate::units::len(&mut to).speed(0.05).range(1e-6..=1e7);
                        if ui.add_enabled(size[k] > 1e-9, drag).changed() {
                            d.by[k] = to / size[k];
                            if !d.each {
                                d.by = [d.by[k]; 3];
                            }
                        }
                        if d.each {
                            factor(ui, &mut d.by[k]);
                        }
                        ui.end_row();
                    }
                });
                ui.horizontal_wrapped(|ui| {
                    ui.label(tr("Stays in place"));
                    egui::ComboBox::from_id_salt("scale_stays")
                        .selected_text(tr(STAYS[d.stays]))
                        .show_ui(ui, |ui| {
                            for (k, name) in STAYS.iter().enumerate() {
                                ui.selectable_value(&mut d.stays, k, tr(name));
                            }
                        });
                });
                let same = d.by.iter().all(|k| (k - 1.0).abs() < 1e-12);
                apply = ui
                    .add_enabled(!same, egui::Button::new(tr("Apply")))
                    .clicked();
            });
        if apply {
            self.apply_scale(&d);
        } else if open {
            self.scale_tool = Some(d);
        }
    }

    /// The body's edges as they will be, drawn over it.
    pub(super) fn draw_scale(&self, ui: &egui::Ui, rect: Rect) {
        let Some(d) = &self.scale_tool else {
            return;
        };
        let (Some(body), Some(built)) = (
            self.bodies.iter().find(|b| b.id == d.body),
            self.cache.get(d.body),
        ) else {
            return;
        };
        let how = d.how();
        if how.by == [1.0; 3] {
            return;
        }
        let (w, h) = (rect.width() as f64, rect.height() as f64);
        let world = body.world_xform();
        let on = |p: Vec3| -> Option<Pos2> {
            let p = self.camera.project(world.point(how.point(p)), w, h)?;
            Some(Pos2::new(
                rect.left() + p[0] as f32,
                rect.top() + p[1] as f32,
            ))
        };
        let painter = ui.painter_at(rect);
        let line = Stroke::new(1.5_f32, Color32::from_rgb(255, 170, 40));
        let draw = |pts: &[Vec3]| {
            for two in pts.windows(2) {
                if let (Some(a), Some(b)) = (on(two[0]), on(two[1])) {
                    painter.line_segment([a, b], line);
                }
            }
        };
        let edges = &built.edge_polys;
        if (1..=MOST).contains(&edges.len()) {
            edges.iter().for_each(|e| draw(e));
            return;
        }
        let (lo, hi) = d.bounds;
        let at = |i: usize| {
            let pick = |k: usize, lo, hi| if i >> k & 1 == 0 { lo } else { hi };
            Vec3::new(
                pick(0, lo.x, hi.x),
                pick(1, lo.y, hi.y),
                pick(2, lo.z, hi.z),
            )
        };
        for i in 0..8 {
            for k in (0..3).filter(|k| i >> k & 1 == 0) {
                draw(&[at(i), at(i | 1 << k)]);
            }
        }
    }

    fn apply_scale(&mut self, d: &ScaleTool) {
        let Some(b) = self.bodies.iter().find(|b| b.id == d.body) else {
            return;
        };
        let (about, by, how) = (d.about(), d.by, d.how());
        // triangles are moved as they are
        if let Geometry::Mesh(mesh) = &b.geom {
            let mesh = mesh.clone();
            self.change_body(tr("Scale").into(), d.body, move || {
                let mut mesh = (*mesh).clone();
                for v in &mut mesh.vertices {
                    *v = how.point(*v);
                }
                let said = tf!("Mesh scaled: {} triangles", mesh.triangles.len());
                Ok((Geometry::Mesh(Arc::new(mesh)), said))
            });
            return;
        }
        let edit = FaceEdit::Scale {
            about,
            by,
            each: d.each,
        };
        self.commit_face_edit(d.body, edit);
    }
}

fn factor(ui: &mut egui::Ui, by: &mut f64) -> egui::Response {
    ui.add(
        egui::DragValue::new(by)
            .speed(0.005)
            .range(1e-4..=1e4)
            .max_decimals(6),
    )
}
