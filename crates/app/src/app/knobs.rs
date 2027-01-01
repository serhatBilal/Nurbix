//! Points set and dragged in the view, for the windows whose lines go through them: pipes,
//! hoses, cable harnesses. What a click means (an opening of a body, a point), the points drawn
//! and dragged, and the arrows at the one chosen.

use super::mover::{along, on_plane, round_step, segment_distance};
use super::NurbixApp;
use crate::model::pick_snap;
use crate::piping::{flange_at, mouth, openings};
use eframe::egui::{self, Color32, PointerButton, Pos2, Rect, Shape, Stroke, Vec2};
use nurbix_brep::Part;
use nurbix_nurbs::Vec3;

/// How long the arrows at a chosen point are, in points of the screen.
const ARM: f64 = 64.0;
pub(super) const GOLD: Color32 = Color32::from_rgb(255, 176, 40);

/// What lies under the pointer.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Hot {
    Knob(usize),
    /// The arrow along x, y or z at the chosen one.
    Arrow(usize),
}

/// A point being dragged.
struct Grab {
    hot: Hot,
    knob: usize,
    centre: Vec3,
    way: Vec3,
    from: Vec3,
}

/// What the pointer does with the points.
#[derive(Default)]
pub(super) struct Knobs {
    hot: Option<Hot>,
    grab: Option<Grab>,
}

/// A point of a line, in the world.
pub(super) struct Knob {
    pub(super) at: Vec3,
    /// It can be dragged; else it lies on something.
    pub(super) free: bool,
    /// It is of the line shown.
    pub(super) own: bool,
}

/// What came of the pointer.
pub(super) enum Moved {
    Nothing,
    Chosen(usize),
    To(usize, Vec3),
}

/// What a click in the view means.
pub(super) enum Clicked {
    /// The opening of a body, by its round edge.
    Rim(u64, usize, Part),
    Point(Vec3),
}

fn axis(k: usize) -> Vec3 {
    let on = |i: usize| f64::from(u8::from(i == k));
    Vec3::new(on(0), on(1), on(2))
}

impl Knobs {
    /// Whether a point is under the pointer or being dragged.
    pub(super) fn busy(&self) -> bool {
        self.grab.is_some() || self.hot.is_some()
    }
}

impl NurbixApp {
    /// What a click means for a line `half` thick to its side: the opening of a body other than
    /// `own`, a corner of curves, a point in front of a face as far as the line is thick, or,
    /// beside all bodies, a point level with the `last` of the line.
    pub(super) fn clicked_place(
        &self,
        rect: Rect,
        at: Pos2,
        own: Option<u64>,
        half: f64,
        last: Option<Vec3>,
    ) -> Option<Clicked> {
        let other = |id: u64| Some(id) != own;
        let rim = (self.edge_at(rect, at).filter(|e| other(e.0))).and_then(|(id, e)| {
            let part = self.world_part(id)?;
            mouth(&part, e).map(|e| (id, e, part))
        });
        let (o, dir) = self.view_ray(rect, at);
        let hit = crate::model::pick_face(&self.shown_bodies(), &self.cache, o, dir);
        let hit = hit.filter(|h| other(h.0));
        // (a click on the flat face beside a hole means the hole nearest to it)
        let rim = rim.or_else(|| {
            let (id, face, p) = hit?;
            let part = self.world_part(id)?;
            let round = openings(&part, face).into_iter().filter_map(|(k, o)| {
                let off = ((p - o.at).length() - 0.5 * o.d).abs();
                (off < 0.5 * o.d || flange_at(&part, k).is_some()).then_some((off, k))
            });
            let k = round.min_by(|a, b| a.0.total_cmp(&b.0))?.1;
            Some((id, k, part))
        });
        if let Some((id, e, part)) = rim {
            return Some(Clicked::Rim(id, e, part));
        }
        let (w, h) = (rect.width() as f64, rect.height() as f64);
        let cam = self.camera.clone();
        let project = move |v: Vec3| cam.project(v, w, h);
        let cursor = [(at.x - rect.left()) as f64, (at.y - rect.top()) as f64];
        let shown = self.shown_bodies();
        if let Some(p) = pick_snap(&shown, &self.cache, &project, cursor, 10.0, 0.0) {
            return Some(Clicked::Point(p));
        }
        if let Some((id, face, p)) = hit {
            let part = self.world_part(id)?;
            let f = part.faces.get(face)?;
            let (u, v) = f.surface.inverse(p, None);
            let n = f.surface.normal(u, v) * if f.same_sense { 1.0 } else { -1.0 };
            // (on a flat face along the axes nobody aims at hundredths)
            let unit = if crate::units::inches() { 25.4 } else { 1.0 };
            let step = self
                .per_point(rect, p)
                .map(|s| 0.2 * round_step(s * 3.0, unit));
            let flat = matches!(f.surface, nurbix_brep::geom::Surface::Plane(_));
            let across = (0..3).find(|k| n.dot(axis(*k)).abs() > 1.0 - 1e-9);
            let p = match (step, across.filter(|_| flat)) {
                (Some(step), Some(k)) => {
                    let neat = |i: usize, v: f64| match i == k {
                        true => v,
                        false => (v / step).round() * step,
                    };
                    Vec3::new(neat(0, p.x), neat(1, p.y), neat(2, p.z))
                }
                _ => p,
            };
            return Some(Clicked::Point(p + n * half));
        }
        // in the plane through the last point that faces the viewer most
        let c = last?;
        let (toward, ..) = self.camera.basis();
        let most = (0..3).max_by(|a, b| {
            let off = |k: usize| axis(k).dot(toward).abs();
            off(*a).total_cmp(&off(*b))
        })?;
        let by = on_plane(c, axis(most), (o, dir))?;
        let unit = if crate::units::inches() { 25.4 } else { 1.0 };
        let step = round_step(self.per_point(rect, c)? * 3.0, unit);
        let snap = |v: f64| (v / step).round() * step;
        let by = Vec3::new(snap(by.x), snap(by.y), snap(by.z));
        Some(Clicked::Point(c + by))
    }

    /// The arrows at a point that can be dragged, on the screen.
    fn knob_arrows(
        &self,
        knobs: &[Knob],
        chosen: Option<usize>,
        rect: Rect,
    ) -> Vec<(usize, [Pos2; 2])> {
        let Some(c) = chosen.and_then(|k| knobs.get(k)).filter(|k| k.free) else {
            return Vec::new();
        };
        let Some(per) = self.per_point(rect, c.at) else {
            return Vec::new();
        };
        let arrow = |k: usize| {
            let a = self.on_screen(rect, c.at + axis(k) * (0.16 * ARM * per))?;
            let b = self.on_screen(rect, c.at + axis(k) * (ARM * per))?;
            // (seen along itself an arrow is a dot)
            ((b - a).length() > 12.0).then_some((k, [a, b]))
        };
        (0..3).filter_map(arrow).collect()
    }

    fn knob_hot(&self, knobs: &[Knob], chosen: Option<usize>, rect: Rect, at: Pos2) -> Option<Hot> {
        let arrows = self.knob_arrows(knobs, chosen, rect);
        let near = (arrows.iter()).map(|(k, [a, b])| (segment_distance(at, *a, *b), *k));
        let best = near.min_by(|a, b| a.0.total_cmp(&b.0));
        if let Some((_, k)) = best.filter(|b| b.0 <= 6.0) {
            return Some(Hot::Arrow(k));
        }
        let off = |k: &Knob| self.on_screen(rect, k.at).map(|p| p.distance(at));
        let near = (knobs.iter().enumerate()).filter_map(|(i, k)| Some((off(k)?, i)));
        let best = near.filter(|n| n.0 <= 9.0);
        best.min_by(|a, b| a.0.total_cmp(&b.0))
            .map(|b| Hot::Knob(b.1))
    }

    /// Takes clicks on the points and drags of them, before the view takes them for itself.
    pub(super) fn drag_knobs(
        &self,
        s: &mut Knobs,
        knobs: &[Knob],
        chosen: Option<usize>,
        ui: &egui::Ui,
        rect: Rect,
        resp: &egui::Response,
    ) -> Moved {
        s.hot = None;
        if let Some(g) = s.grab.take() {
            s.hot = Some(g.hot);
            let held = resp.dragged_by(PointerButton::Primary);
            let Some(p) = resp.interact_pointer_pos().filter(|_| held) else {
                return Moved::Nothing;
            };
            let ray = self.view_ray(rect, p);
            let free = ui.input(|i| i.modifiers.command);
            let unit = if crate::units::inches() { 25.4 } else { 1.0 };
            let step = round_step(self.per_point(rect, g.centre).unwrap_or(1e-3) * 3.0, unit);
            let snap = |v: f64| if free { v } else { (v / step).round() * step };
            let by = match g.hot {
                Hot::Knob(_) => on_plane(g.centre, g.way, ray).map(|d| d - g.from),
                Hot::Arrow(_) => along(g.centre, g.way, ray).map(|d| g.way * snap(d - g.from.x)),
            };
            // (in the plane of the screen nobody aims at hundredths)
            let neat = |v: f64| {
                if free {
                    v
                } else {
                    (v / (0.2 * step)).round() * (0.2 * step)
                }
            };
            let round = |p: Vec3| match g.hot {
                Hot::Knob(_) => Vec3::new(neat(p.x), neat(p.y), neat(p.z)),
                Hot::Arrow(_) => p,
            };
            let to = by.map(|by| round(g.centre + by));
            let knob = g.knob;
            s.grab = Some(g);
            ui.ctx().request_repaint();
            return to.map_or(Moved::Nothing, |p| Moved::To(knob, p));
        }
        s.hot = (resp.hover_pos()).and_then(|p| self.knob_hot(knobs, chosen, rect, p));
        if resp.clicked_by(PointerButton::Primary) {
            if let Some(Hot::Knob(k)) = s.hot {
                return Moved::Chosen(k);
            }
        }
        if !resp.drag_started_by(PointerButton::Primary) {
            return Moved::Nothing;
        }
        let Some(p) = ui.input(|i| i.pointer.press_origin()) else {
            return Moved::Nothing;
        };
        let Some(hot) = self.knob_hot(knobs, chosen, rect, p) else {
            return Moved::Nothing;
        };
        let knob = match hot {
            Hot::Knob(k) => k,
            Hot::Arrow(_) => chosen.unwrap_or(0),
        };
        let Some(k) = knobs.get(knob).filter(|k| k.free) else {
            return Moved::Chosen(knob);
        };
        let ray = self.view_ray(rect, p);
        let (toward, ..) = self.camera.basis();
        let taken = match hot {
            Hot::Knob(_) => on_plane(k.at, toward, ray).map(|d| (toward, d)),
            Hot::Arrow(a) => along(k.at, axis(a), ray).map(|d| (axis(a), Vec3::new(d, 0.0, 0.0))),
        };
        if let Some((way, from)) = taken {
            s.hot = Some(hot);
            s.grab = Some(Grab {
                hot,
                knob,
                centre: k.at,
                way,
                from,
            });
        }
        Moved::Chosen(knob)
    }

    /// Draws the points, round ones that can be dragged and square ones, and the arrows of the
    /// one chosen.
    pub(super) fn draw_knobs(
        &self,
        s: &Knobs,
        knobs: &[Knob],
        chosen: Option<usize>,
        ui: &egui::Ui,
        rect: Rect,
    ) {
        let painter = ui.painter_at(rect);
        let pal = crate::ui::palette(ui.ctx());
        for (i, k) in knobs.iter().enumerate() {
            let Some(p) = self.on_screen(rect, k.at) else {
                continue;
            };
            let picked = chosen == Some(i);
            let fill = match (picked, k.own) {
                (true, _) => GOLD,
                (_, true) => pal.accent,
                _ => pal.text_faint,
            };
            let big = picked || s.hot == Some(Hot::Knob(i));
            let r = if big { 6.0 } else { 4.5 };
            let rim = Stroke::new(1.4_f32, pal.panel);
            match k.free {
                true => painter.circle(p, r, fill, rim),
                false => painter.rect(
                    Rect::from_center_size(p, Vec2::splat(1.8 * r)),
                    2.0,
                    fill,
                    rim,
                    egui::StrokeKind::Middle,
                ),
            };
        }
        for (k, [a, b]) in self.knob_arrows(knobs, chosen, rect) {
            let (name, base) = super::netpoints::ARROWS[k];
            let color = if s.hot == Some(Hot::Arrow(k)) {
                GOLD
            } else {
                base
            };
            let way = (b - a).normalized();
            let side = Vec2::new(-way.y, way.x) * 5.0;
            painter.line_segment([a, b - way * 7.0], Stroke::new(2.4_f32, color));
            painter.add(Shape::convex_polygon(
                vec![b + way * 5.0, b - way * 8.0 + side, b - way * 8.0 - side],
                color,
                Stroke::NONE,
            ));
            let font = egui::FontId::proportional(12.0);
            let middle = egui::Align2::CENTER_CENTER;
            painter.text(b + way * 14.0, middle, name, font, color);
        }
        if s.hot.is_some() {
            ui.ctx().set_cursor_icon(match s.grab {
                Some(_) => egui::CursorIcon::Grabbing,
                None => egui::CursorIcon::Grab,
            });
        }
    }

    /// Draws a line of the world as wide on the screen as what it stands for.
    pub(super) fn draw_band(
        &self,
        painter: &egui::Painter,
        rect: Rect,
        line: &[Vec3],
        wide: f64,
        color: Color32,
    ) {
        let pts: Option<Vec<Pos2>> = line.iter().map(|p| self.on_screen(rect, *p)).collect();
        let per = line.first().and_then(|p| self.per_point(rect, *p));
        if let (Some(pts), Some(per)) = (pts, per) {
            let w = ((wide / per) as f32).clamp(2.0, 400.0);
            painter.add(Shape::line(pts, Stroke::new(w, color)));
        }
    }
}
