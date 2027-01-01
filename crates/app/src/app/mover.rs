//! Move and rotate (T): handles on the selected bodies in the view. An arrow moves along an
//! axis, a square in the plane of two, an arc turns about the third. Steps are round numbers
//! that suit the zoom (Ctrl held: any value), and what was moved can be typed exactly
//! afterwards. Bodies joined by mates go together.

use super::NurbixApp;
use crate::assembly::Model;
use eframe::egui::{self, pos2, Color32, PointerButton, Pos2, Rect, Shape, Stroke, Vec2};
use nurbix_brep::Xform;
use nurbix_nurbs::Vec3;

/// The length of an arrow, in points.
const ARM: f64 = 92.0;
/// Where the squares lie along their two axes and the arcs' radius, as shares of the arrow.
const SQUARE: (f64, f64) = (0.26, 0.44);
const ARC: f64 = 0.82;
/// Steps of a turn, degrees.
const TURN_STEP: f64 = 5.0;

/// A handle, by its axis (0 x, 1 y, 2 z).
#[derive(Clone, Copy, Debug, PartialEq)]
enum Handle {
    Along(usize),
    /// In the plane across the axis.
    Across(usize),
    About(usize),
}

/// Where a body stood: its id, position and rotation.
type Stood = (u64, [f64; 3], [f64; 3]);

/// A move under way, or just made and still open to a typed value.
struct Grab {
    handle: Handle,
    /// The handles' centre before the move.
    centre: Vec3,
    /// The value under the pointer when the handle was taken (a turn: the last angle seen).
    from: [f64; 2],
    /// The move without its steps, and with them: lengths along the handle's axes, or degrees.
    raw: [f64; 2],
    value: [f64; 2],
    stood: Vec<Stood>,
    /// The bodies as they were, until the move is an undo step.
    before: Option<Model>,
    held: bool,
    /// The undo steps and edits there were after the move: others since end it.
    stamp: (usize, u64),
}

#[derive(Default)]
pub(super) struct Mover {
    pub on: bool,
    grab: Option<Grab>,
    hot: Option<Handle>,
    /// The bodies the last move was made on.
    of: Vec<u64>,
}

pub(super) fn axis(k: usize) -> Vec3 {
    [
        Vec3::new(1.0, 0.0, 0.0),
        Vec3::new(0.0, 1.0, 0.0),
        Vec3::new(0.0, 0.0, 1.0),
    ][k % 3]
}

/// How far along the line through `c` with unit direction `a` it passes nearest to the ray.
pub(super) fn along(c: Vec3, a: Vec3, (o, d): (Vec3, Vec3)) -> Option<f64> {
    let w = c - o;
    let b = a.dot(d);
    let room = 1.0 - b * b;
    (room > 1e-4).then(|| (b * d.dot(w) - a.dot(w)) / room)
}

/// The ray's place in the plane through `c` across `n`, from `c`.
pub(super) fn on_plane(c: Vec3, n: Vec3, (o, d): (Vec3, Vec3)) -> Option<Vec3> {
    let slope = d.dot(n);
    (slope.abs() > 1e-3).then(|| o + d * ((c - o).dot(n) / slope) - c)
}

/// What the ray points at on `handle`: lengths along its axes, or the angle in degrees.
fn reading(handle: Handle, c: Vec3, ray: (Vec3, Vec3)) -> Option<[f64; 2]> {
    match handle {
        Handle::Along(k) => along(c, axis(k), ray).map(|t| [t, 0.0]),
        Handle::Across(k) => {
            on_plane(c, axis(k), ray).map(|p| [p.dot(axis(k + 1)), p.dot(axis(k + 2))])
        }
        Handle::About(k) => on_plane(c, axis(k), ray).map(|p| {
            let angle = p.dot(axis(k + 2)).atan2(p.dot(axis(k + 1)));
            [angle.to_degrees(), 0.0]
        }),
    }
}

/// The least of 1, 2, 5, 10, 20… (in `unit`s) not below `least`.
pub(crate) fn round_step(least: f64, unit: f64) -> f64 {
    let x = (least / unit).max(1e-9);
    let ten = 10f64.powf(x.log10().floor());
    let k = [1.0, 2.0, 5.0, 10.0].into_iter().find(|k| k * ten >= x);
    k.unwrap_or(10.0) * ten * unit
}

/// A body that stood at (`pos`, `rot`) after the move `value` of `handle` about `centre`.
fn moved(
    handle: Handle,
    value: [f64; 2],
    centre: Vec3,
    pos: [f64; 3],
    rot: [f64; 3],
) -> ([f64; 3], [f64; 3]) {
    let p = Vec3::new(pos[0], pos[1], pos[2]);
    let to = match handle {
        Handle::Along(k) => p + axis(k) * value[0],
        Handle::Across(k) => p + axis(k + 1) * value[0] + axis(k + 2) * value[1],
        Handle::About(k) => {
            let q = Xform::rotation_about(axis(k), value[0].to_radians());
            let p = q.dir(p - centre) + centre;
            let r = crate::model::rotation(rot);
            let mut m = [[0.0; 3]; 3];
            for (a, row) in m.iter_mut().enumerate() {
                for (b, e) in row.iter_mut().enumerate() {
                    *e = (0..3).map(|j| q.r[a][j] * r[j][b]).sum();
                }
            }
            let rot = crate::model::euler_from_matrix(&m).map(crate::units::tidy);
            return ([p.x, p.y, p.z], rot);
        }
    };
    ([to.x, to.y, to.z].map(crate::units::tidy), rot)
}

pub(super) fn segment_distance(p: Pos2, a: Pos2, b: Pos2) -> f32 {
    let ab = b - a;
    let t = ((p - a).dot(ab) / ab.length_sq().max(1e-6)).clamp(0.0, 1.0);
    (p - (a + ab * t)).length()
}

/// The handles laid out on the screen.
struct Layout {
    /// World units per point at the centre.
    per_point: f64,
    shapes: Vec<(Handle, Vec<Pos2>)>,
}

impl NurbixApp {
    pub(super) fn on_screen(&self, rect: Rect, v: Vec3) -> Option<Pos2> {
        self.camera
            .project(v, rect.width() as f64, rect.height() as f64)
            .map(|p| pos2(rect.left() + p[0] as f32, rect.top() + p[1] as f32))
    }

    /// The middle of the selected bodies (of each one's box, so that it goes with them).
    fn mover_centre(&self) -> Option<Vec3> {
        let picked = self.picked_bodies();
        let (mut sum, mut n) = (Vec3::ZERO, 0.0);
        for b in &self.bodies {
            if !b.visible || !picked.contains(&b.id) {
                continue;
            }
            if let Some(built) = self.cache.get(b.id) {
                let by = self.blown(b.id);
                sum += Vec3::new(by[0], by[1], by[2]);
                sum += b
                    .world_xform()
                    .point((built.bounds.0 + built.bounds.1) * 0.5);
                n += 1.0;
            }
        }
        (n > 0.0).then(|| sum * (1.0 / n))
    }

    /// World units per point of the screen at `c`; `None` behind the eye.
    pub(super) fn per_point(&self, rect: Rect, c: Vec3) -> Option<f64> {
        let (f, ..) = self.camera.basis();
        let depth = if self.camera.ortho {
            self.camera.dist
        } else {
            (c - self.camera.eye()).dot(f)
        };
        (depth > 0.0).then(|| 2.0 * depth * (self.camera.fov_y / 2.0).tan() / rect.height() as f64)
    }

    fn mover_layout(&self, rect: Rect, c: Vec3) -> Option<Layout> {
        let (f, ..) = self.camera.basis();
        let per_point = self.per_point(rect, c)?;
        let l = ARM * per_point;
        let view = if self.camera.ortho {
            f
        } else {
            let v = c - self.camera.eye();
            v * (1.0 / v.length().max(1e-12))
        };
        let at = |v: Vec3| self.on_screen(rect, c + v * l);
        let mut shapes = Vec::new();
        for k in 0..3 {
            let (a, x, y) = (axis(k), axis(k + 1), axis(k + 2));
            let square = a.dot(view).abs();
            // (seen along itself an arrow is a dot, seen from its edge a plane a line)
            if square < 0.985 {
                let line: Option<Vec<Pos2>> = [0.14, 1.0].map(|t| at(a * t)).into_iter().collect();
                shapes.extend(line.map(|s| (Handle::Along(k), s)));
            }
            if square > 0.12 {
                let (s0, s1) = SQUARE;
                let quad: Option<Vec<Pos2>> = [(s0, s0), (s1, s0), (s1, s1), (s0, s1)]
                    .map(|(s, t)| at(x * s + y * t))
                    .into_iter()
                    .collect();
                shapes.extend(quad.map(|s| (Handle::Across(k), s)));
                let arc: Option<Vec<Pos2>> = (0..=20)
                    .map(|i| {
                        let t = (12.0 + 66.0 * i as f64 / 20.0).to_radians();
                        at((x * t.cos() + y * t.sin()) * ARC)
                    })
                    .collect();
                // (what comes apart goes straight)
                let turns = arc.filter(|_| !self.exploding());
                shapes.extend(turns.map(|s| (Handle::About(k), s)));
            }
        }
        Some(Layout { per_point, shapes })
    }

    /// The handle at `p`.
    fn handle_at(layout: &Layout, p: Pos2) -> Option<Handle> {
        let inside = |q: &[Pos2]| {
            let side = |a: Pos2, b: Pos2| (b - a).x * (p - a).y - (b - a).y * (p - a).x;
            let s: Vec<f32> = (0..4).map(|i| side(q[i], q[(i + 1) % 4])).collect();
            s.iter().all(|v| *v >= 0.0) || s.iter().all(|v| *v <= 0.0)
        };
        let mut best: Option<(f32, Handle)> = None;
        for (h, pts) in &layout.shapes {
            let d = match h {
                Handle::Across(_) if inside(pts) => 2.0,
                Handle::Across(_) => continue,
                _ => pts
                    .windows(2)
                    .map(|w| segment_distance(p, w[0], w[1]))
                    .fold(f32::MAX, f32::min),
            };
            if d <= 8.0 && best.is_none_or(|(b, _)| d < b) {
                best = Some((d, *h));
            }
        }
        best.map(|(_, h)| h)
    }

    /// Whether there are handles: of Move, or those that make the steps of an exploded view
    /// (which shows bodies where they are not).
    fn handles_on(&self) -> bool {
        match self.explode_open {
            true => self.exploding(),
            false => self.mover.on,
        }
    }

    /// How the model was after a move: it can be typed over as long as nothing else is done.
    fn mover_stamp(&self) -> (usize, u64) {
        match self.exploding() {
            true => (self.settings.drawing.exploded.steps.len(), u64::MAX),
            false => (self.undo.len(), self.edits),
        }
    }

    /// Whether the handles are in use: the pointer on one of them, or one taken.
    pub(super) fn mover_busy(&self) -> bool {
        self.handles_on()
            && (self.mover.hot.is_some()
                || self.mover.grab.as_ref().is_some_and(|g| g.held)
                || self.pulling.held.is_some())
    }

    /// Takes, drags and leaves the handles; before the view takes the drag for itself.
    pub(super) fn mover_input(&mut self, ui: &egui::Ui, rect: Rect, resp: &egui::Response) {
        self.mover.hot = None;
        if !self.handles_on() {
            self.mover.grab = None;
            self.pull_end();
            return;
        }
        if self.pulling.held.is_some() {
            let at = resp.interact_pointer_pos();
            match at.filter(|_| resp.dragged_by(PointerButton::Primary)) {
                Some(p) => self.pull_to(rect, p),
                None => self.pull_end(),
            }
            ui.ctx().request_repaint();
            return;
        }
        let picked = self.picked_bodies();
        let stamp = self.mover_stamp();
        if self
            .mover
            .grab
            .as_ref()
            .is_some_and(|g| !g.held && (g.stamp != stamp || self.mover.of != picked))
        {
            self.mover.grab = None;
        }
        if let Some(mut g) = self.mover.grab.take_if(|g| g.held) {
            self.mover.hot = Some(g.handle);
            let Some(p) = resp
                .interact_pointer_pos()
                .filter(|_| resp.dragged_by(PointerButton::Primary))
            else {
                g.held = false;
                g.stamp = stamp;
                // (taken and put back where it was: no move)
                self.mover.grab = g.before.is_none().then_some(g);
                return;
            };
            if let Some(now) = reading(g.handle, g.centre, self.view_ray(rect, p)) {
                let free = ui.input(|i| i.modifiers.command);
                let snap = |v: f64, s: f64| if free { v } else { (v / s).round() * s };
                if matches!(g.handle, Handle::About(_)) {
                    let mut d = (now[0] - g.from[0]) % 360.0;
                    if d > 180.0 {
                        d -= 360.0;
                    } else if d < -180.0 {
                        d += 360.0;
                    }
                    g.from = now;
                    g.raw[0] += d;
                    g.value = [snap(g.raw[0], TURN_STEP), 0.0];
                } else {
                    let per_point = self
                        .mover_layout(rect, g.centre)
                        .map_or(1e-3, |l| l.per_point);
                    let unit = if crate::units::inches() { 25.4 } else { 1.0 };
                    let s = round_step(per_point * 5.0, unit);
                    g.raw = [now[0] - g.from[0], now[1] - g.from[1]];
                    g.value = g.raw.map(|v| snap(v, s));
                }
                self.make_move(&mut g);
            }
            self.mover.grab = Some(g);
            ui.ctx().request_repaint();
            return;
        }
        let laid = self
            .mover_centre()
            .and_then(|c| Some((c, self.mover_layout(rect, c)?)));
        let handle = |p: Pos2| Self::handle_at(&laid.as_ref()?.1, p);
        if let Some(p) = resp.hover_pos() {
            self.mover.hot = handle(p);
        }
        if resp.drag_started_by(PointerButton::Primary) {
            let Some(p) = ui.input(|i| i.pointer.press_origin()) else {
                return;
            };
            let (Some(handle), Some((c, _))) = (handle(p), &laid) else {
                // (the body itself)
                if !self.exploding() && self.pull_start(rect, p) {
                    if let Some(now) = resp.interact_pointer_pos() {
                        self.pull_to(rect, now);
                    }
                }
                return;
            };
            let c = *c;
            let Some(from) = reading(handle, c, self.view_ray(rect, p)) else {
                return;
            };
            // the bodies joined to these by mates go with them
            let mut all: Vec<usize> = picked
                .iter()
                .flat_map(|id| crate::model::mate_group(&self.bodies, *id))
                .collect();
            all.sort_unstable();
            all.dedup();
            let stood = all
                .iter()
                .map(|&i| (self.bodies[i].id, self.bodies[i].pos, self.bodies[i].rot))
                .collect();
            self.mover.hot = Some(handle);
            self.mover.of = picked;
            self.mover.grab = Some(Grab {
                handle,
                centre: c,
                from,
                raw: [0.0; 2],
                value: [0.0; 2],
                stood,
                before: Some(self.bodies.clone()),
                held: true,
                stamp,
            });
        }
    }

    /// Puts the bodies where the move says, as one undo step.
    fn make_move(&mut self, g: &mut Grab) {
        if g.before.is_some() && g.value == [0.0; 2] {
            return;
        }
        if self.exploding() {
            let (x, y) = (g.value[0], g.value[1]);
            let by = match g.handle {
                Handle::Along(k) | Handle::About(k) => axis(k) * x,
                Handle::Across(k) => axis(k + 1) * x + axis(k + 2) * y,
            };
            let first = g.before.take().is_some();
            self.drag_blast([by.x, by.y, by.z], first);
            return;
        }
        if let Some(before) = g.before.take() {
            self.push_undo(before);
        }
        let stood: std::collections::HashMap<u64, ([f64; 3], [f64; 3])> =
            g.stood.iter().map(|s| (s.0, (s.1, s.2))).collect();
        for b in &mut self.bodies {
            if let Some((pos, rot)) = stood.get(&b.id) {
                (b.pos, b.rot) = moved(g.handle, g.value, g.centre, *pos, *rot);
            }
        }
        self.dirty = true;
        self.upload_pending = true;
    }

    /// Draws the handles, the move's size beside them, and the field to type it in.
    pub(super) fn mover_ui(&mut self, ui: &mut egui::Ui, rect: Rect) {
        if !self.handles_on() {
            return;
        }
        if !self.exploding() {
            self.pull_ui(ui, rect);
        }
        let pal = crate::ui::palette(ui.ctx());
        let painter = ui.painter_at(rect);
        let Some((c, layout)) = self
            .mover_centre()
            .and_then(|c| Some((c, self.mover_layout(rect, c)?)))
        else {
            return;
        };
        let pulled = self.pulling.held.is_some();
        let held = pulled || self.mover.grab.as_ref().is_some_and(|g| g.held);
        for (h, pts) in &layout.shapes {
            let (Handle::Along(k) | Handle::Across(k) | Handle::About(k)) = *h;
            let base = [
                Color32::from_rgb(230, 80, 80),
                Color32::from_rgb(96, 190, 80),
                Color32::from_rgb(84, 136, 240),
            ][k];
            let hot = self.mover.hot == Some(*h);
            // while one is dragged the others stand back
            let color = match (hot, held) {
                (true, _) => Color32::from_rgb(255, 196, 40),
                (_, true) => base.gamma_multiply(0.35),
                _ => base,
            };
            let width = if hot { 4.0f32 } else { 2.8 };
            match h {
                Handle::Along(_) => {
                    let (a, b) = (pts[0], pts[1]);
                    let d = (b - a).normalized();
                    let side = Vec2::new(-d.y, d.x) * if hot { 6.5 } else { 5.5 };
                    painter.line_segment([a, b - d * 8.0], Stroke::new(width, color));
                    painter.add(Shape::convex_polygon(
                        vec![b + d * 6.0, b - d * 9.0 + side, b - d * 9.0 - side],
                        color,
                        Stroke::NONE,
                    ));
                }
                Handle::Across(_) => {
                    painter.add(Shape::convex_polygon(
                        pts.clone(),
                        color.gamma_multiply(if hot { 0.6 } else { 0.3 }),
                        Stroke::new(1.2f32, color),
                    ));
                }
                Handle::About(_) => {
                    painter.add(Shape::line(pts.clone(), Stroke::new(width, color)));
                }
            }
        }
        if let Some(p) = self.on_screen(rect, c) {
            painter.circle_filled(p, 3.5, pal.text);
        }
        if self.mover.hot.is_some() || pulled {
            ui.ctx().set_cursor_icon(if held {
                egui::CursorIcon::Grabbing
            } else {
                egui::CursorIcon::Grab
            });
        }
        self.mover_field(ui, rect, c, &layout);
    }

    fn mover_field(&mut self, ui: &egui::Ui, rect: Rect, c: Vec3, layout: &Layout) {
        let Some(mut g) = self.mover.grab.take() else {
            return;
        };
        if g.value == [0.0; 2] && g.held {
            self.mover.grab = Some(g);
            return;
        }
        let low = layout.shapes.iter().flat_map(|(_, p)| p).map(|p| p.y);
        let low = low.fold(f32::MIN, f32::max).min(rect.bottom() - 60.0);
        let x = self.on_screen(rect, c).map_or(rect.center().x, |p| p.x);
        let mut value = g.value;
        let names: &[&str] = match g.handle {
            Handle::Along(k) => &["X", "Y", "Z"][k..=k],
            Handle::Across(0) => &["Y", "Z"],
            Handle::Across(1) => &["Z", "X"],
            Handle::Across(_) => &["X", "Y"],
            Handle::About(k) => &["X", "Y", "Z"][k..=k],
        };
        egui::Area::new(egui::Id::unique("mover-value"))
            .fixed_pos(pos2(x, low + 14.0))
            .pivot(egui::Align2::CENTER_TOP)
            .constrain_to(rect)
            .interactable(!g.held)
            .show(ui.ctx(), |ui| {
                egui::Frame::popup(ui.style()).show(ui, |ui| {
                    ui.horizontal(|ui| {
                        for (name, v) in names.iter().zip(value.iter_mut()) {
                            if matches!(g.handle, Handle::About(_)) {
                                ui.label(format!("∠ {name}"));
                                ui.add(crate::units::turn(v).speed(0.5));
                            } else {
                                ui.label(format!("Δ{name}"));
                                ui.add(crate::units::len(v).speed(0.05));
                            }
                        }
                    });
                });
            });
        if !g.held && value != g.value {
            g.value = value;
            self.make_move(&mut g);
        }
        if !g.held {
            g.stamp = self.mover_stamp();
        }
        self.mover.grab = Some(g);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_ray_reads_the_axis_the_plane_and_the_angle() {
        let c = Vec3::new(1.0, 2.0, 3.0);
        // looking straight down at (4, 2, 3)
        let ray = (Vec3::new(4.0, 2.0, 50.0), Vec3::new(0.0, 0.0, -1.0));
        let near = |a: f64, b: f64| (a - b).abs() < 1e-9;
        assert!(near(reading(Handle::Along(0), c, ray).unwrap()[0], 3.0));
        // along the line of sight itself nothing can be read
        assert!(reading(Handle::Along(2), c, ray).is_none());
        let p = reading(Handle::Across(2), c, ray).unwrap();
        assert!(near(p[0], 3.0) && near(p[1], 0.0));
        let up = (Vec3::new(1.0, 7.0, 50.0), Vec3::new(0.0, 0.0, -1.0));
        assert!(near(reading(Handle::About(2), c, up).unwrap()[0], 90.0));
    }

    #[test]
    fn steps_are_round_numbers() {
        assert_eq!(round_step(0.3, 1.0), 0.5);
        assert_eq!(round_step(6.0, 1.0), 10.0);
        assert!((round_step(20.0, 25.4) - 25.4).abs() < 1e-9);
    }

    #[test]
    fn a_turn_goes_about_the_centre() {
        let c = Vec3::new(10.0, 0.0, 0.0);
        let (pos, rot) = moved(Handle::About(2), [90.0, 0.0], c, [12.0, 0.0, 1.0], [0.0; 3]);
        assert!((pos[0] - 10.0).abs() < 1e-9 && (pos[1] - 2.0).abs() < 1e-9);
        assert!((rot[2] - 90.0).abs() < 1e-9 && rot[0].abs() < 1e-9);
        let (pos, rot) = moved(Handle::Across(2), [3.0, -1.0], c, [1.0; 3], [5.0; 3]);
        assert_eq!((pos, rot), ([4.0, 0.0, 1.0], [5.0; 3]));
    }
}
