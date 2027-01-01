//! Picking faces and edges of the bodies in the view. No mode is needed: a click on a body
//! already selected takes the face or the edge under the pointer, which is outlined before it
//! is clicked. View ▸ Select faces and Select edges keep to one of the two, and there a kind
//! can be chosen (flat faces, round edges…). "All edges like it" takes the others of the body
//! that are the same: the rims of all holes of one size.

use super::{pick_hit, NurbixApp};
use crate::i18n::{tf, tr};
use crate::model::{pick_edge, pick_face};
use eframe::egui::{self, pos2, Pos2, Rect, Stroke};
use nurbix_brep::{Curve, Edge, Part, Surface};
use nurbix_nurbs::Vec3;

/// The kinds of faces a pick can be kept to.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(super) enum FaceKind {
    #[default]
    Any,
    Flat,
    Round,
    Free,
}

/// The kinds of edges a pick can be kept to.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(super) enum EdgeKind {
    #[default]
    Any,
    Straight,
    Round,
    Free,
}

pub(super) const FACE_KINDS: [(FaceKind, &str); 4] = [
    (FaceKind::Any, "All faces"),
    (FaceKind::Flat, "Flat faces"),
    (FaceKind::Round, "Round faces"),
    (FaceKind::Free, "Free-form faces"),
];

pub(super) const EDGE_KINDS: [(EdgeKind, &str); 4] = [
    (EdgeKind::Any, "All edges"),
    (EdgeKind::Straight, "Straight edges"),
    (EdgeKind::Round, "Round edges"),
    (EdgeKind::Free, "Free-form edges"),
];

fn face_kind(s: &Surface) -> FaceKind {
    match s.plain().as_ref().map(|p| &*p.0) {
        Some(Surface::Plane(_)) => FaceKind::Flat,
        Some(
            Surface::Cylinder { .. }
            | Surface::Cone { .. }
            | Surface::Sphere { .. }
            | Surface::Torus { .. },
        ) => FaceKind::Round,
        _ => FaceKind::Free,
    }
}

fn edge_kind(e: &Edge) -> EdgeKind {
    match e.curve {
        Curve::Line { .. } => EdgeKind::Straight,
        Curve::Circle { .. } => EdgeKind::Round,
        _ => EdgeKind::Free,
    }
}

/// How the two sides of an edge stand to each other at its middle: 1 for an outer edge (the rim
/// of a hole), -1 for an inner one (round its bottom), 0 where they run on smoothly.
fn fold(part: &Part, e: &Edge, sides: &[(usize, bool)]) -> i8 {
    let [(f1, forward), (f2, _)] = *sides else {
        return 0;
    };
    let (a, b) = e.range();
    let t = 0.5 * (a + b);
    let at = e.curve.point(t);
    let out = |f: usize| {
        let face = &part.faces[f];
        let (u, v) = face.surface.inverse(at, None);
        face.surface.normal(u, v) * if face.same_sense { 1.0 } else { -1.0 }
    };
    // the edge the way the first face's loop runs, the face on its left
    let way = if forward == (b > a) { 1.0 } else { -1.0 };
    let along = e.curve.tangent(t) * way;
    let turn = out(f1).cross(out(f2)).dot(along) / along.length().max(1e-300);
    if turn.abs() < 1e-3 {
        0
    } else {
        turn.signum() as i8
    }
}

/// The edges of `part` that are like `edge`: straight ones as long, arcs of its radius and
/// length, between faces of the same kinds, outer or inner as it is, `edge` itself among them.
/// Of a free-form edge, itself alone.
pub(super) fn edges_like(part: &Part, edge: usize) -> Vec<usize> {
    let edges = part.edges();
    let Some(of) = edges.get(edge) else {
        return Vec::new();
    };
    let at: std::collections::HashMap<*const Edge, usize> = edges
        .iter()
        .enumerate()
        .map(|(k, e)| (std::sync::Arc::as_ptr(e), k))
        .collect();
    let mut sides: Vec<Vec<(usize, bool)>> = vec![Vec::new(); edges.len()];
    for (fi, f) in part.faces.iter().enumerate() {
        for ce in f.loops.iter().flat_map(|l| &l.coedges) {
            if let Some(&k) = at.get(&std::sync::Arc::as_ptr(&ce.edge)) {
                sides[k].push((fi, ce.forward));
            }
        }
    }
    let between = |k: usize| {
        let kinds = sides[k].iter().map(|s| face_kind(&part.faces[s.0].surface));
        let mut kinds: Vec<u8> = kinds.map(|k| k as u8).collect();
        kinds.sort_unstable();
        (kinds, fold(part, &edges[k], &sides[k]))
    };
    let own = between(edge);
    // (what tells it from others: two lengths)
    let size = |e: &Edge| {
        let (a, b) = e.range();
        match &e.curve {
            Curve::Line { .. } => Some([(e.end - e.start).length(), 0.0]),
            Curve::Circle { radius, .. } => Some([*radius, radius * (b - a).abs()]),
            _ => None,
        }
    };
    let Some(want) = size(of) else {
        return vec![edge];
    };
    let near = |a: f64, b: f64| (a - b).abs() <= 1e-6 * (1.0 + a.abs().max(b.abs()));
    (0..edges.len())
        .filter(|&k| {
            edge_kind(&edges[k]) == edge_kind(of)
                && size(&edges[k]).is_some_and(|s| near(s[0], want[0]) && near(s[1], want[1]))
                && between(k) == own
        })
        .collect()
}

/// A face or an edge of a body.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Sub {
    Face(u64, usize),
    Edge(u64, usize),
}

/// What the pointer is over, kept while it rests: the place, the body's revision and the
/// lines of the outline drawn, in the world.
#[derive(Default)]
pub(super) struct Hover {
    at: Option<(Pos2, u64, u64)>,
    lines: Vec<Vec<Vec3>>,
}

impl NurbixApp {
    /// The face or edge at `p`, an edge that can be seen before the face beside it: of the
    /// kinds chosen, of one body where `only` names it.
    pub(super) fn sub_at(&self, rect: Rect, p: Pos2, only: Option<u64>) -> Option<(Sub, Vec3)> {
        let (o, dir) = self.view_ray(rect, p);
        let (w, h) = (rect.width() as f64, rect.height() as f64);
        let project = |v: Vec3| self.camera.project(v, w, h);
        let cursor = [(p.x - rect.left()) as f64, (p.y - rect.top()) as f64];
        let shown = self.shown_bodies();
        let front = pick_hit(&shown, &self.cache, o, dir);
        let ray = Some((o, dir, front.map(|(_, at)| at)));
        let own = |id: u64| only.is_none_or(|b| b == id);
        let any = |_: u64, _: usize| true;
        if let Some((id, e)) =
            pick_edge(&shown, &self.cache, &project, cursor, 6.0, ray, &any).filter(|e| own(e.0))
        {
            return Some((Sub::Edge(id, e), front.map_or(o, |(_, at)| at)));
        }
        let (id, f, at) = pick_face(&shown, &self.cache, o, dir).filter(|f| own(f.0))?;
        Some((Sub::Face(id, f), at))
    }

    /// Whether a pick may take the face `f` of body `id` (View ▸ Select faces with a kind).
    pub(super) fn face_wanted(&self, id: u64, f: usize) -> bool {
        self.pick_kinds.0 == FaceKind::Any
            || self
                .part_of(id)
                .and_then(|p| p.faces.get(f).map(|f| face_kind(&f.surface)))
                == Some(self.pick_kinds.0)
    }

    /// Whether a pick may take an edge of a body (View ▸ Select edges with a kind).
    pub(super) fn edges_wanted(&self) -> impl Fn(u64, usize) -> bool + '_ {
        let want = if self.edge_mode {
            self.pick_kinds.1
        } else {
            EdgeKind::Any
        };
        // (the kinds of a body's edges are looked up once)
        let known = std::cell::RefCell::new(std::collections::HashMap::new());
        move |id, e| {
            if want == EdgeKind::Any {
                return true;
            }
            let mut known = known.borrow_mut();
            let kinds: &mut Vec<EdgeKind> = known.entry(id).or_insert_with(|| {
                let part = self.part_of(id);
                part.map_or_else(Vec::new, |p| {
                    p.edges().iter().map(|e| edge_kind(e)).collect()
                })
            });
            kinds.get(e) == Some(&want)
        }
    }

    /// A click in the view with no mode on: the body there is selected (a component whole), and
    /// a click on it again picks its face or edge. With Ctrl bodies are added to the selection
    /// or taken from it, and so are edges once one is picked.
    pub(super) fn pick_click(&mut self, rect: Rect, p: Pos2, ctrl: bool) {
        if let Some((id, _)) = self.selected_edge.filter(|_| ctrl) {
            if let Some((Sub::Edge(id, e), _)) = self.sub_at(rect, p, Some(id)) {
                self.toggle_edge(id, e);
                self.upload_pending = true;
                return;
            }
        }
        let hit = self.body_at(rect, p, self.view_ray(rect, p));
        if ctrl && hit.is_some() && hit == self.selected_edge.map(|e| e.0) {
            // (beside an edge of the body they are picked on: it is not let go for that)
            return;
        }
        let unit = hit.map_or_else(Vec::new, |id| self.whole_unit(id));
        if ctrl {
            if !unit.is_empty() {
                self.toggle_bodies(&unit);
            }
            return;
        }
        let sorted = |mut v: Vec<u64>| {
            v.sort_unstable();
            v
        };
        match hit {
            Some(id) if sorted(self.picked_bodies()) == sorted(unit.clone()) => {
                self.pick_sub(rect, p, id);
            }
            _ => {
                self.pick_bodies(&unit);
                self.drop_sub();
            }
        }
    }

    /// A plain click on a body that is the selection already: its face or edge under the
    /// pointer is picked, or let go when it was.
    pub(super) fn pick_sub(&mut self, rect: Rect, p: Pos2, id: u64) {
        let Some((sub, at)) = self.sub_at(rect, p, Some(id)) else {
            return;
        };
        let had = self.picked_sub();
        self.drop_sub();
        if had == Some(sub) {
            return;
        }
        match sub {
            Sub::Face(id, f) => {
                self.selected_face = Some((id, f));
                self.face_hit = Some(at);
            }
            Sub::Edge(id, e) => self.selected_edge = Some((id, e)),
        }
    }

    /// The one face or edge picked.
    pub(super) fn picked_sub(&self) -> Option<Sub> {
        let edge = self.selected_edge.map(|(id, e)| Sub::Edge(id, e));
        edge.or(self.selected_face.map(|(id, f)| Sub::Face(id, f)))
    }

    /// Lets go of the face, the edges and the corner picked; the body stays selected.
    pub(super) fn drop_sub(&mut self) {
        self.selected_face = None;
        self.face_hit = None;
        self.selected_edge = None;
        self.edge_set = None;
        self.selected_corner = None;
        self.upload_pending = true;
    }

    /// The other edges like the one picked, picked with it.
    pub(super) fn pick_edges_like(&mut self) {
        let Some((id, e)) = self.selected_edge else {
            return;
        };
        let Some(part) = self.part_of(id) else {
            return;
        };
        let set = edges_like(&part, e);
        let rev = self.bodies.iter().find(|b| b.id == id).map_or(0, |b| b.rev);
        self.status = tf!(
            "{} edges picked (Ctrl+click adds or removes one)",
            set.len()
        );
        self.edge_set = Some((id, rev, set));
        self.selected_corner = None;
        self.upload_pending = true;
    }

    /// Outlines the face or edge a click would pick.
    pub(super) fn hover_ui(&mut self, ui: &egui::Ui, rect: Rect, resp: &egui::Response) {
        let busy = self.measure_mode
            || self.wire_tool.is_some()
            || self.net_tool.is_some()
            || self.free_tool.is_some()
            || self.mover.on
            || self.select_from.is_some()
            || ui.input(|i| i.pointer.any_down());
        let p = resp.hover_pos().filter(|_| resp.hovered() && !busy);
        let Some(p) = p else {
            self.hover = Hover::default();
            return;
        };
        let modes = self.face_mode || self.edge_mode;
        let one = self.selected.filter(|_| self.also().is_empty());
        if !modes && one.is_none() {
            self.hover = Hover::default();
            return;
        }
        let rev = one
            .and_then(|id| self.bodies.iter().find(|b| b.id == id))
            .map_or(0, |b| b.rev);
        let key = Some((p, one.unwrap_or(0), rev));
        if self.hover.at != key {
            self.hover.at = key;
            let sub = if self.face_mode {
                self.face_at(rect, p).map(|(id, f, _)| Sub::Face(id, f))
            } else if self.edge_mode {
                self.edge_at(rect, p).map(|(id, e)| Sub::Edge(id, e))
            } else {
                self.sub_at(rect, p, one).map(|s| s.0)
            };
            self.hover.lines = sub
                .filter(|s| self.picked_sub() != Some(*s))
                .map_or_else(Vec::new, |s| self.outline_of(s));
        }
        // (near the colour of what is picked, on the blue lines of a selected body)
        let color = egui::Color32::from_rgb(255, 170, 40);
        let (w, h) = (rect.width() as f64, rect.height() as f64);
        let painter = ui.painter_at(rect);
        for l in &self.hover.lines {
            let pts: Vec<Pos2> = l
                .iter()
                .filter_map(|v| self.camera.project(*v, w, h))
                .map(|p| pos2(rect.left() + p[0] as f32, rect.top() + p[1] as f32))
                .collect();
            painter.add(egui::Shape::line(
                pts,
                Stroke::new(3.0, color.gamma_multiply(0.8)),
            ));
        }
    }

    /// The lines drawn round a face, or along an edge.
    pub(super) fn outline_of(&self, s: Sub) -> Vec<Vec<Vec3>> {
        let (Sub::Face(id, _) | Sub::Edge(id, _)) = s;
        let (Some(b), Some(built)) = (self.bodies.iter().find(|b| b.id == id), self.cache.get(id))
        else {
            return Vec::new();
        };
        let wx = b.world_xform();
        let line = |k: usize| {
            let l = built.edge_polys.get(k)?;
            Some(l.iter().map(|v| wx.point(*v)).collect::<Vec<_>>())
        };
        match s {
            Sub::Edge(_, e) => line(e).into_iter().collect(),
            Sub::Face(_, f) => {
                let Some(part) = &built.part else {
                    return Vec::new();
                };
                let Some(face) = part.faces.get(f) else {
                    return Vec::new();
                };
                let round: std::collections::HashSet<*const Edge> = face
                    .loops
                    .iter()
                    .flat_map(|l| &l.coedges)
                    .map(|c| std::sync::Arc::as_ptr(&c.edge))
                    .collect();
                part.edges()
                    .iter()
                    .enumerate()
                    .filter(|(_, e)| round.contains(&std::sync::Arc::as_ptr(e)))
                    .filter_map(|(k, _)| line(k))
                    .collect()
            }
        }
    }

    /// The face under `p` where View ▸ Select faces is on: of the kind chosen.
    pub(super) fn face_at(&self, rect: Rect, p: Pos2) -> Option<(u64, usize, Vec3)> {
        let (o, dir) = self.view_ray(rect, p);
        pick_face(&self.shown_bodies(), &self.cache, o, dir)
            .filter(|&(id, f, _)| self.face_wanted(id, f))
    }

    /// The edge by `p` where View ▸ Select edges is on: of the kind chosen, one that can be
    /// seen before one behind something.
    pub(super) fn edge_at(&self, rect: Rect, p: Pos2) -> Option<(u64, usize)> {
        let (o, dir) = self.view_ray(rect, p);
        let (w, h) = (rect.width() as f64, rect.height() as f64);
        let project = |v: Vec3| self.camera.project(v, w, h);
        let cursor = [(p.x - rect.left()) as f64, (p.y - rect.top()) as f64];
        let shown = self.shown_bodies();
        let front = pick_hit(&shown, &self.cache, o, dir).map(|(_, at)| at);
        let ok = self.edges_wanted();
        let at = |ray| pick_edge(&shown, &self.cache, &project, cursor, 7.0, ray, &ok);
        at(Some((o, dir, front))).or_else(|| at(None))
    }

    /// The kind chosen, beside the bar at the foot of the view.
    pub(super) fn kinds_ui(&mut self, ui: &mut egui::Ui) {
        let (mut f, mut e) = self.pick_kinds;
        let list = |ui: &mut egui::Ui, now: &str, names: &[&'static str]| {
            let mut to = None;
            egui::ComboBox::from_id_salt("pick-kind")
                .width(118.0)
                .selected_text(tr(now))
                .show_ui(ui, |ui| {
                    for (k, n) in names.iter().enumerate() {
                        if ui.selectable_label(*n == now, tr(n)).clicked() {
                            to = Some(k);
                        }
                    }
                });
            to
        };
        if self.edge_mode {
            let now = EDGE_KINDS.iter().find(|k| k.0 == e).map_or("", |k| k.1);
            if let Some(k) = list(ui, now, &EDGE_KINDS.map(|k| k.1)) {
                e = EDGE_KINDS[k].0;
            }
        } else {
            let now = FACE_KINDS.iter().find(|k| k.0 == f).map_or("", |k| k.1);
            if let Some(k) = list(ui, now, &FACE_KINDS.map(|k| k.1)) {
                f = FACE_KINDS[k].0;
            }
        }
        if (f, e) != self.pick_kinds {
            self.pick_kinds = (f, e);
            self.hover = Hover::default();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_rims_of_holes_of_one_size_are_like_each_other() {
        let mut plate = nurbix_brep::primitives::box_part(60.0, 40.0, 10.0);
        for (x, y, r) in [(10.0, 20.0, 3.0), (30.0, 20.0, 3.0), (50.0, 20.0, 5.0)] {
            let hole = nurbix_brep::primitives::cylinder_part(r, 40.0)
                .transformed(&nurbix_brep::Xform::translation(Vec3::new(x, y, -20.0)));
            plate =
                nurbix_brep::boolean(&plate, &hole, nurbix_mesh::csg::BoolOp::Subtract).unwrap();
        }
        let edges = plate.edges();
        let rim = |r: f64| {
            let of = |e: &Edge| matches!(e.curve, Curve::Circle { radius, .. } if (radius - r).abs() < 1e-9);
            (0..edges.len())
                .filter(|&k| of(&edges[k]))
                .collect::<Vec<_>>()
        };
        let (small, large) = (rim(3.0), rim(5.0));
        assert!(small.len() >= 4 && !large.is_empty());
        assert_eq!(edges_like(&plate, small[0]), small);
        assert_eq!(edges_like(&plate, large[0]), large);
        // the plate's upright edges, all ten long; not the seams of the holes, as long as they
        let upright = (0..edges.len())
            .find(|&k| {
                let d = edges[k].end - edges[k].start;
                edge_kind(&edges[k]) == EdgeKind::Straight && d.z.abs() > 9.0 && {
                    let p = edges[k].start;
                    p.x < 1.0 && p.y < 1.0
                }
            })
            .unwrap();
        assert_eq!(edges_like(&plate, upright).len(), 4);
        assert!(edges_like(&plate, 10_000).is_empty());
    }

    #[test]
    fn the_rim_of_a_blind_hole_is_not_like_its_bottom() {
        // two blind holes and a boss, all of one radius
        let mut part = nurbix_brep::primitives::box_part(60.0, 40.0, 10.0);
        let rod = |x: f64, z: f64| {
            nurbix_brep::primitives::cylinder_part(3.0, 20.0)
                .transformed(&nurbix_brep::Xform::translation(Vec3::new(x, 20.0, z)))
        };
        use nurbix_mesh::csg::BoolOp;
        for (x, z, op) in [
            (10.0, 6.0, BoolOp::Subtract),
            (30.0, 6.0, BoolOp::Subtract),
            (50.0, 5.0, BoolOp::Union),
        ] {
            part = nurbix_brep::boolean(&part, &rod(x, z), op).unwrap();
        }
        let edges = part.edges();
        let at = |x: f64, z: f64| {
            (0..edges.len())
                .find(|&k| match &edges[k].curve {
                    Curve::Circle { frame, .. } => {
                        (frame.o.x - x).abs() < 1e-6 && (frame.o.z - z).abs() < 1e-6
                    }
                    _ => false,
                })
                .unwrap()
        };
        let like = |k: usize| {
            let mut v: Vec<(i32, i32)> = edges_like(&part, k)
                .iter()
                .map(|&k| match &edges[k].curve {
                    Curve::Circle { frame, .. } => (frame.o.x as i32, frame.o.z.round() as i32),
                    _ => unreachable!(),
                })
                .collect();
            v.sort_unstable();
            v.dedup();
            v
        };
        // the rims of the holes and the boss' end stand out, the holes' bottoms and the
        // boss' foot lie in
        assert_eq!(like(at(10.0, 10.0)), [(10, 10), (30, 10), (50, 25)]);
        assert_eq!(like(at(10.0, 6.0)), [(10, 6), (30, 6), (50, 10)]);
    }

    #[test]
    fn every_kind_has_its_turkish() {
        let keys: std::collections::HashSet<&str> =
            crate::i18n::turkish::PAIRS.iter().map(|p| p.0).collect();
        for n in FACE_KINDS
            .map(|k| k.1)
            .into_iter()
            .chain(EDGE_KINDS.map(|k| k.1))
        {
            assert!(keys.contains(n), "{n}");
        }
    }
}
