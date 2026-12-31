//! Modify ▸ Bend, twist, taper, stretch: the selected body flexed over a stretch of its length,
//! as a step of its history; a mesh is changed where it is.

use super::NurbixApp;
use crate::flexed::{Flexed, Kind, KINDS};
use crate::i18n::{tf, tr};
use crate::model::{FaceEdit, Geometry};
use eframe::egui::{self, Color32, Pos2, Rect, Stroke};
use nurbix_nurbs::Vec3;
use std::sync::Arc;

/// The window, for the body it was opened on.
pub struct FlexTool {
    body: u64,
    kind: Kind,
    /// The body's axis its length goes along, and whether its upper end is the one that stays.
    axis: usize,
    upper: bool,
    /// Which of the two other axes a bend goes towards, and whether back along it.
    side: usize,
    back: bool,
    /// What keeps its length in a bend: the middle, the inner side, the outer side.
    keeps: usize,
    /// A twist or a taper is about the body's own axis rather than its middle.
    own: bool,
    /// From the end that stays.
    start: f64,
    length: f64,
    amounts: [f64; 4],
    /// The body's box, in its own axes.
    bounds: (Vec3, Vec3),
}

const KEEPS: [&str; 3] = ["The middle", "The inner side", "The outer side"];

/// The most edges drawn as they will be; a body of more is shown by its box.
const MOST: usize = 1500;

impl FlexTool {
    fn new(body: u64, bounds: (Vec3, Vec3)) -> FlexTool {
        let size = bounds.1 - bounds.0;
        let size = [size.x, size.y, size.z];
        // along its longest side, over the thinner of the other two
        let axis = (0..3).fold(2, |a, k| {
            if size[k] > size[a] * (1.0 + 1e-9) {
                k
            } else {
                a
            }
        });
        let [p, q] = others(axis);
        let side = usize::from(size[q] < size[p] * (1.0 - 1e-9));
        let mut d = FlexTool {
            body,
            kind: Kind::Bend,
            axis,
            upper: false,
            side,
            back: false,
            keeps: 0,
            own: false,
            start: 0.0,
            length: 0.0,
            amounts: [90.0, 90.0, 0.5, 0.0],
            bounds,
        };
        d.whole();
        // (no tighter than the body allows)
        let thick = [size[p], size[q]][side];
        let most = (1.6 * d.length / thick.max(1e-9)).to_degrees();
        if most < 90.0 {
            d.amounts[0] = (most / 5.0).floor().max(1.0) * 5.0;
        }
        d
    }

    fn extent(&self) -> f64 {
        let (lo, hi) = self.bounds;
        let d = hi - lo;
        [d.x, d.y, d.z][self.axis].max(1e-9)
    }

    /// The stretch over the whole body.
    fn whole(&mut self) {
        (self.start, self.length) = (0.0, self.extent());
        self.amounts[3] = 1.5 * self.length;
    }

    fn towards(&self) -> [f64; 3] {
        let mut to = [0.0; 3];
        to[others(self.axis)[self.side]] = if self.back { -1.0 } else { 1.0 };
        to
    }

    fn how(&self) -> Flexed {
        let (lo, hi) = self.bounds;
        let (lo, hi) = ([lo.x, lo.y, lo.z], [hi.x, hi.y, hi.z]);
        let mut about = [0, 1, 2].map(|k| 0.5 * (lo[k] + hi[k]));
        let side = others(self.axis)[self.side];
        match self.kind {
            Kind::Bend if self.keeps > 0 => {
                // (the inner side is the one it bends towards)
                let far = (self.keeps == 1) != (self.back != (self.amounts[0] < 0.0));
                about[side] = if far { hi[side] } else { lo[side] };
            }
            Kind::Twist | Kind::Taper if self.own => about = [0.0; 3],
            _ => {}
        }
        about[self.axis] = if self.upper { hi } else { lo }[self.axis];
        let mut along = [0.0; 3];
        along[self.axis] = if self.upper { -1.0 } else { 1.0 };
        Flexed {
            kind: self.kind,
            about,
            along,
            towards: self.towards(),
            start: self.start,
            length: self.length,
            amount: self.amounts[self.kind as usize],
        }
    }

    /// The radius of a bend on its inner side.
    fn inside(&self) -> f64 {
        let (lo, hi) = self.bounds;
        let d = hi - lo;
        let thick = [d.x, d.y, d.z][others(self.axis)[self.side]];
        let r = self.length / self.amounts[0].to_radians().abs().max(1e-12);
        r - [0.5, 0.0, 1.0][self.keeps] * thick
    }
}

fn others(axis: usize) -> [usize; 2] {
    match axis {
        0 => [1, 2],
        1 => [0, 2],
        _ => [0, 1],
    }
}

impl NurbixApp {
    pub(super) fn open_flex(&mut self) {
        let Some(id) = self.selected else {
            return;
        };
        crate::model::refresh_cache(&self.bodies, &mut self.cache);
        let Some(built) = self.cache.get(id) else {
            return;
        };
        self.flex_tool = Some(FlexTool::new(id, built.bounds));
    }

    pub(super) fn flex_tool_ui(&mut self, ctx: &egui::Context) {
        let Some(mut d) = self.flex_tool.take() else {
            return;
        };
        // (the body is another once it is changed: its size has to be read anew)
        if self.selected != Some(d.body) {
            return;
        }
        let (mut open, mut apply) = (true, false);
        crate::ui::task_window(tr("Flex"))
            .open(&mut open)
            .show(ctx, |ui| {
                ui.horizontal_wrapped(|ui| {
                    for kind in KINDS {
                        ui.selectable_value(&mut d.kind, kind, tr(kind.label()));
                    }
                });
                egui::Grid::new("flex").num_columns(2).show(ui, |ui| {
                    d.rows(ui);
                });
                if d.kind == Kind::Bend {
                    let r = d.inside();
                    match r > 0.0 {
                        true => ui.weak(tf!("Radius inside: {}", crate::units::length(r))),
                        false => ui.colored_label(
                            ui.visuals().warn_fg_color,
                            tr("Too tight: a longer stretch or a smaller angle is needed"),
                        ),
                    };
                }
                let idle = match d.kind {
                    Kind::Bend => d.amounts[0].abs() < 1e-6 || d.inside() <= 0.0,
                    Kind::Twist => d.amounts[1].abs() < 1e-6,
                    Kind::Taper => (d.amounts[2] - 1.0).abs() < 1e-9,
                    Kind::Stretch => (d.amounts[3] - d.length).abs() < 1e-9,
                };
                apply = ui
                    .add_enabled(!idle, egui::Button::new(tr("Apply")))
                    .clicked();
            });
        if apply {
            self.apply_flex(&d);
        } else if open {
            self.flex_tool = Some(d);
        }
    }

    /// The body's edges as they will be, and both ends of the stretch, drawn over it.
    pub(super) fn draw_flex(&self, ui: &egui::Ui, rect: Rect) {
        let Some(d) = &self.flex_tool else {
            return;
        };
        let (Some(body), Some(built)) = (
            self.bodies.iter().find(|b| b.id == d.body),
            self.cache.get(d.body),
        ) else {
            return;
        };
        let flexed = d.how();
        let Ok(how) = flexed.how() else {
            return;
        };
        let (w, h) = (rect.width() as f64, rect.height() as f64);
        let world = body.world_xform();
        let on = |p: Vec3| -> Option<Pos2> {
            let p = self.camera.project(world.point(p), w, h)?;
            Some(Pos2::new(
                rect.left() + p[0] as f32,
                rect.top() + p[1] as f32,
            ))
        };
        let painter = ui.painter_at(rect);
        let stroke = |two: [Vec3; 2], line: Stroke| {
            if let [Some(a), Some(b)] = two.map(on) {
                painter.line_segment([a, b], line);
            }
        };
        let (lo, hi) = d.bounds;
        // the ends of the stretch, on the body as it is
        let f = &how.frame;
        let mid = (lo + hi) * 0.5 - f.o;
        let mid = f.o + f.x * mid.dot(f.x) + f.y * mid.dot(f.y);
        let half = |v: Vec3| {
            let s = (hi - lo) * 0.58;
            s.x * v.x.abs() + s.y * v.y.abs() + s.z * v.z.abs()
        };
        let (x, y) = (f.x * half(f.x), f.y * half(f.y));
        let thin = Stroke::new(1.0_f32, ui.visuals().weak_text_color());
        for z in [0.0, how.length] {
            let o = mid + f.z * z;
            let q = [o - x - y, o + x - y, o + x + y, o - x + y];
            (0..4).for_each(|k| stroke([q[k], q[(k + 1) % 4]], thin));
        }
        // straight lines too go round: each in pieces no longer than a part of the stretch
        let line = Stroke::new(1.5_f32, Color32::from_rgb(255, 170, 40));
        let step = (how.length / 24.0).max(1e-3 * (hi - lo).length());
        let draw = |pts: &[Vec3]| {
            for two in pts.windows(2) {
                let n = ((two[1] - two[0]).length() / step).ceil().clamp(1.0, 200.0) as usize;
                let at = |k: usize| how.point(two[0] + (two[1] - two[0]) * (k as f64 / n as f64));
                (0..n).for_each(|k| stroke([at(k), at(k + 1)], line));
            }
        };
        let edges = &built.edge_polys;
        if (1..=MOST).contains(&edges.len()) {
            edges.iter().for_each(|e| draw(e));
            return;
        }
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

    fn apply_flex(&mut self, d: &FlexTool) {
        let Some(b) = self.bodies.iter().find(|b| b.id == d.body) else {
            return;
        };
        let how = d.how();
        if let Geometry::Mesh(mesh) = &b.geom {
            let mesh = mesh.clone();
            self.change_body(tr(how.kind.label()).into(), d.body, move || {
                let mesh = how.mesh(&mesh)?;
                let said = tf!("Mesh flexed: {} triangles", mesh.triangles.len());
                Ok((Geometry::Mesh(Arc::new(mesh)), said))
            });
            return;
        }
        self.commit_face_edit(d.body, FaceEdit::Flex(how));
    }
}

impl FlexTool {
    fn rows(&mut self, ui: &mut egui::Ui) {
        const AXES: [&str; 3] = ["X", "Y", "Z"];
        let was = (self.axis, self.upper);
        ui.label(tr("Along"));
        ui.horizontal(|ui| {
            for (k, name) in AXES.iter().enumerate() {
                ui.selectable_value(&mut self.axis, k, *name);
            }
        });
        ui.end_row();
        if self.axis != was.0 {
            (self.side, self.back) = (0, false);
            self.whole();
        }
        ui.label(tr("Stays in place"));
        ui.horizontal(|ui| {
            for (upper, sign) in [(false, "−"), (true, "+")] {
                let name = format!("{sign}{}", AXES[self.axis]);
                ui.selectable_value(&mut self.upper, upper, name);
            }
        });
        ui.end_row();
        if self.upper != was.1 && self.axis == was.0 {
            // (the same stretch, counted from the other end)
            self.start = self.extent() - self.start - self.length;
        }
        if self.kind == Kind::Bend {
            ui.label(tr("Towards"));
            ui.horizontal(|ui| {
                for (side, axis) in others(self.axis).into_iter().enumerate() {
                    for (back, sign) in [(false, "+"), (true, "−")] {
                        let on = (self.side, self.back) == (side, back);
                        let name = format!("{sign}{}", AXES[axis]);
                        if ui.selectable_label(on, name).clicked() {
                            (self.side, self.back) = (side, back);
                        }
                    }
                }
            });
            ui.end_row();
        }
        ui.label(tr("Start"));
        ui.horizontal(|ui| {
            ui.add(crate::units::len(&mut self.start).speed(0.1));
            if ui.button(tr("Whole length")).clicked() {
                self.whole();
            }
        });
        ui.end_row();
        ui.label(tr("Length"));
        let drag = crate::units::len(&mut self.length).speed(0.1);
        ui.add(drag.range(1e-4..=1e7));
        ui.end_row();
        ui.label(tr(self.kind.amount()));
        let amount = &mut self.amounts[self.kind as usize];
        let drag = match self.kind {
            Kind::Bend => (egui::DragValue::new(amount).speed(0.5)).range(-720.0..=720.0),
            Kind::Twist => (egui::DragValue::new(amount).speed(0.5)).range(-36000.0..=36000.0),
            Kind::Taper => (egui::DragValue::new(amount).speed(0.005)).range(1e-3..=1e3),
            Kind::Stretch => crate::units::len(amount).speed(0.1).range(1e-4..=1e7),
        };
        ui.add(drag);
        ui.end_row();
        match self.kind {
            Kind::Bend => {
                ui.label(tr("Keeps its length"));
                egui::ComboBox::from_id_salt("flex_keeps")
                    .selected_text(tr(KEEPS[self.keeps]))
                    .show_ui(ui, |ui| {
                        for (k, name) in KEEPS.iter().enumerate() {
                            ui.selectable_value(&mut self.keeps, k, tr(name));
                        }
                    });
                ui.end_row();
            }
            Kind::Twist | Kind::Taper => {
                ui.label(tr("Axis through"));
                let name = |own| match own {
                    false => tr("The body's middle"),
                    true => tr("The body's origin"),
                };
                egui::ComboBox::from_id_salt("flex_about")
                    .selected_text(name(self.own))
                    .show_ui(ui, |ui| {
                        for own in [false, true] {
                            ui.selectable_value(&mut self.own, own, name(own));
                        }
                    });
                ui.end_row();
            }
            Kind::Stretch => {}
        }
    }
}
