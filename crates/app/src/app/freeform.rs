//! Create ▸ Freeform…: a smooth body that follows a cage of points, edges and faces. Any of
//! them are picked and moved, turned or scaled in the view, the same on both sides of planes
//! of symmetry where asked; faces are drawn out, rings of edges put in, holes closed, faces
//! joined by tubes, edges made sharp. The body follows while they are pulled, and each change
//! is an undo step. Later steps of the body's history stay on it.

use super::mover::{along, axis, on_plane, round_step, segment_distance};
use super::NurbixApp;
use crate::assembly::Model;
use crate::i18n::{tf, tr};
use crate::model::Geometry;
use crate::params::{cage_of, put_cage};
use eframe::egui::{self, Color32, PointerButton, Pos2, Rect, Shape, Stroke, Vec2};
use nurbix_brep::cage::{Ends, Pull, Side};
use nurbix_brep::subd::{pair, Cage};
use nurbix_nurbs::Vec3;
use std::collections::BTreeSet;
use std::sync::Arc;

/// The length of an arrow, in points.
const ARM: f64 = 70.0;

/// What is picked of the cage.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Kind {
    Points,
    Edges,
    Faces,
}

/// What the handles do to it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum How {
    Move,
    Turn,
    Scale,
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Hot {
    Point(u32),
    Edge(Side),
    Face(u32),
    /// Along or about x, y, z (0 to 2); the way the picked look, or all ways alike (3).
    Handle(usize),
}

/// A pull under way.
struct Grab {
    hot: Hot,
    centre: Vec3,
    way: Vec3,
    /// What the pointer was at when it took hold.
    from: Vec3,
    /// The cage as it was.
    cage: Cage,
    done: Pull,
    /// The bodies as they were, until the pull is an undo step.
    before: Option<Model>,
}

pub(super) struct FreeTool {
    id: u64,
    /// The body as it was last seen.
    rev: u64,
    cage: Cage,
    kind: Kind,
    how: How,
    points: BTreeSet<u32>,
    edges: BTreeSet<Side>,
    faces: BTreeSet<u32>,
    /// The same on both sides of the planes where x, y, z are 0.
    same: [bool; 3],
    hot: Option<Hot>,
    grab: Option<Grab>,
    /// How far faces are drawn out (0: by the size of the faces), and the steps of a tube.
    far: f64,
    steps: usize,
    error: Option<String>,
}

/// What a new cage begins as.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Start {
    Block,
    Ball,
    Tube,
    Ring,
    Sheet,
    /// The selected body, where it has flat faces only.
    Body,
}

/// The window before there is a body.
pub(super) struct FreeStart {
    what: Start,
    size: [f64; 3],
    parts: [usize; 3],
    error: Option<String>,
}

impl Default for FreeStart {
    fn default() -> Self {
        FreeStart {
            what: Start::Block,
            size: [60.0, 40.0, 30.0],
            parts: [2; 3],
            error: None,
        }
    }
}

impl FreeStart {
    fn of(what: Start) -> FreeStart {
        let (size, parts) = match what {
            Start::Block | Start::Body => ([60.0, 40.0, 30.0], [2, 2, 2]),
            Start::Ball => ([25.0, 0.0, 0.0], [2, 2, 2]),
            Start::Tube => ([20.0, 50.0, 0.0], [8, 3, 0]),
            Start::Ring => ([30.0, 10.0, 0.0], [8, 4, 0]),
            Start::Sheet => ([80.0, 60.0, 0.0], [4, 3, 0]),
        };
        FreeStart {
            what,
            size,
            parts,
            error: None,
        }
    }

    fn cage(&self) -> Cage {
        let (s, n) = (self.size, self.parts);
        match self.what {
            Start::Block | Start::Body => {
                let mut c = Cage::block(s, n);
                // (standing on the ground)
                c.points.iter_mut().for_each(|p| p.z += 0.5 * s[2]);
                c
            }
            Start::Ball => Cage::ball(s[0]),
            Start::Tube => Cage::tube(s[0], s[1], [n[0], n[1]], true),
            Start::Ring => Cage::ring(s[0], s[1], [n[0], n[1]]),
            Start::Sheet => Cage::sheet([s[0], s[1]], [n[0], n[1]]),
        }
    }
}

const ARROWS: [(&str, Color32); 4] = [
    ("X", Color32::from_rgb(230, 80, 80)),
    ("Y", Color32::from_rgb(96, 190, 80)),
    ("Z", Color32::from_rgb(84, 136, 240)),
    ("N", Color32::from_rgb(200, 120, 230)),
];
const GOLD: Color32 = Color32::from_rgb(255, 196, 40);
const SHARP: Color32 = Color32::from_rgb(240, 120, 40);

impl FreeTool {
    fn new(id: u64, rev: u64, cage: Cage) -> FreeTool {
        FreeTool {
            id,
            rev,
            cage,
            kind: Kind::Faces,
            how: How::Move,
            points: BTreeSet::new(),
            edges: BTreeSet::new(),
            faces: BTreeSet::new(),
            same: [false; 3],
            hot: None,
            grab: None,
            far: 0.0,
            steps: 2,
            error: None,
        }
    }

    /// The points that go with what is picked.
    fn held(&self) -> BTreeSet<u32> {
        match self.kind {
            Kind::Points => self.points.clone(),
            Kind::Edges => self.edges.iter().flatten().copied().collect(),
            Kind::Faces => self.cage.points_of(&self.faces),
        }
    }

    fn let_go(&mut self) {
        self.points.clear();
        self.edges.clear();
        self.faces.clear();
    }

    fn is_picked(&self, h: Hot) -> bool {
        match h {
            Hot::Point(p) => self.points.contains(&p),
            Hot::Edge(e) => self.edges.contains(&e),
            Hot::Face(f) => self.faces.contains(&f),
            Hot::Handle(_) => true,
        }
    }

    fn pick(&mut self, h: Hot, add: bool) {
        fn one<T: Ord + Copy>(set: &mut BTreeSet<T>, x: T, add: bool) {
            if !add {
                set.clear();
            }
            if !set.remove(&x) {
                set.insert(x);
            }
        }
        match h {
            Hot::Point(p) => one(&mut self.points, p, add),
            Hot::Edge(e) => one(&mut self.edges, e, add),
            Hot::Face(f) => one(&mut self.faces, f, add),
            Hot::Handle(_) => {}
        }
    }

    /// What is picked, as another kind of thing: points as the edges and faces between them.
    fn turn_to(&mut self, kind: Kind) {
        let held = self.held();
        let all = |c: &[u32]| c.iter().all(|p| held.contains(p));
        self.edges = self.cage.edges().into_iter().filter(|e| all(e)).collect();
        let faces = self.cage.faces.iter().enumerate().filter(|f| all(f.1));
        self.faces = faces.map(|f| f.0 as u32).collect();
        self.points = held;
        self.kind = kind;
    }

    /// The middle of what is picked and the way it looks, in the body's own coordinates.
    fn centre(&self) -> Option<(Vec3, Vec3)> {
        let held = self.held();
        if held.is_empty() {
            return None;
        }
        let c = self.cage.middle(&held);
        let looks = |f: u32| self.cage.looks(f).1;
        let n = if self.kind == Kind::Faces {
            self.faces.iter().fold(Vec3::ZERO, |s, &f| s + looks(f))
        } else {
            (0..self.cage.faces.len() as u32)
                .filter(|&f| self.cage.faces[f as usize].iter().any(|p| held.contains(p)))
                .fold(Vec3::ZERO, |s, f| s + looks(f))
        };
        let l = n.length();
        Some((c, if l > 1e-9 { n * (1.0 / l) } else { axis(2) }))
    }

    fn both_faces(&self) -> BTreeSet<u32> {
        self.cage.both_faces(&self.faces, self.same)
    }

    fn both_edges(&self) -> BTreeSet<Side> {
        self.cage.both_edges(&self.edges, self.same)
    }

    /// How far faces and edges are drawn out.
    fn draw(&self) -> f64 {
        match self.far {
            f if f != 0.0 => f,
            _ => 0.5 * self.cage.mean_edge(),
        }
    }

    /// Does something to the cage; where it cannot be, it stays as it was and the window says
    /// why.
    fn change(&mut self, by: impl FnOnce(&mut FreeTool) -> Result<(), String>) -> bool {
        let was = self.cage.clone();
        self.error = by(self).err();
        if self.error.is_some() {
            self.cage = was;
            return false;
        }
        let (np, nf) = (self.cage.points.len() as u32, self.cage.faces.len() as u32);
        let edges = self.cage.edges();
        self.points.retain(|p| *p < np);
        self.faces.retain(|f| *f < nf);
        self.edges.retain(|e| edges.contains(e));
        self.cage != was
    }
}

/// The tool laid out on the screen.
struct Layout {
    points: Vec<Option<Pos2>>,
    /// How near every face is to the eye, and whether it looks at it.
    faces: Vec<(f64, bool)>,
    /// The handles as lines of points, and the way each goes in the world.
    handles: Vec<(usize, Vec3, Vec<Pos2>)>,
    per_point: f64,
}

fn inside(p: Pos2, c: &[Pos2]) -> bool {
    let mut odd = false;
    for k in 0..c.len() {
        let (a, b) = (c[k], c[(k + 1) % c.len()]);
        if (a.y > p.y) != (b.y > p.y) && p.x < a.x + (p.y - a.y) / (b.y - a.y) * (b.x - a.x) {
            odd = !odd;
        }
    }
    odd
}

impl Layout {
    /// What lies at `p`: a handle before what is picked, what looks at the eye before what
    /// does not, and then the nearest.
    fn at(&self, p: Pos2, t: &FreeTool) -> Option<Hot> {
        let handle = self.handles.iter().filter_map(|(k, _, line)| {
            let d = match line.len() {
                1 => (line[0] - p).length() - 4.0,
                _ => line
                    .windows(2)
                    .map(|w| segment_distance(p, w[0], w[1]))
                    .fold(f32::MAX, f32::min),
            };
            (d <= 6.0).then_some((d, Hot::Handle(*k)))
        });
        if let Some((_, h)) = handle.min_by(|a, b| a.0.total_cmp(&b.0)) {
            return Some(h);
        }
        let mut best: Option<((bool, f64), Hot)> = None;
        let mut take = |seen: bool, rank: f64, h: Hot| {
            if best.as_ref().is_none_or(|b| (seen, rank) > b.0) {
                best = Some(((seen, rank), h));
            }
        };
        match t.kind {
            Kind::Points => {
                let mut seen = vec![false; self.points.len()];
                for (c, f) in t.cage.faces.iter().zip(&self.faces) {
                    c.iter().for_each(|&p| seen[p as usize] |= f.1);
                }
                for (k, q) in self.points.iter().enumerate() {
                    if let Some(d) = q.map(|q| (q - p).length()).filter(|d| *d <= 9.0) {
                        take(seen[k], -d as f64, Hot::Point(k as u32));
                    }
                }
            }
            Kind::Edges => {
                for (c, f) in t.cage.faces.iter().zip(&self.faces) {
                    for k in 0..c.len() {
                        let (a, b) = (c[k], c[(k + 1) % c.len()]);
                        if let (Some(x), Some(y)) =
                            (self.points[a as usize], self.points[b as usize])
                        {
                            let d = segment_distance(p, x, y);
                            if d <= 7.0 {
                                take(f.1, -d as f64, Hot::Edge(pair(a, b)));
                            }
                        }
                    }
                }
            }
            Kind::Faces => {
                for (k, (c, f)) in t.cage.faces.iter().zip(&self.faces).enumerate() {
                    let c: Option<Vec<Pos2>> = c.iter().map(|&p| self.points[p as usize]).collect();
                    if c.is_some_and(|c| inside(p, &c)) {
                        take(f.1, f.0, Hot::Face(k as u32));
                    }
                }
            }
        }
        best.map(|b| b.1)
    }
}

impl NurbixApp {
    /// Opens the tool on the selected freeform body, else the window to begin one.
    pub(super) fn open_freeform(&mut self) {
        let found = self
            .selected
            .and_then(|id| self.bodies.iter().find(|b| b.id == id));
        let cage = found.and_then(|b| Some((b.id, b.rev, cage_of(&b.geom)?.as_ref().clone())));
        self.close_windows_over_view();
        match cage {
            Some((id, rev, cage)) => self.free_tool = Some(FreeTool::new(id, rev, cage)),
            None => self.free_start = Some(FreeStart::default()),
        }
        self.selected_face = None;
        self.upload_pending = true;
    }

    fn close_windows_over_view(&mut self) {
        (self.net_tool, self.free_start) = (None, None);
        self.mover.on = false;
        self.drop_sub();
    }

    pub(super) fn close_freeform(&mut self) -> bool {
        let had = self.free_tool.is_some() || self.free_start.is_some();
        (self.free_tool, self.free_start) = (None, None);
        had
    }

    /// Esc: lets go of what is picked first, then closes the tool. Whether there was one.
    pub(super) fn escape_freeform(&mut self) -> bool {
        match &mut self.free_tool {
            Some(t) if !t.held().is_empty() => {
                t.let_go();
                true
            }
            _ => self.close_freeform(),
        }
    }

    /// Del: takes the picked faces out, makes faces one across the picked edges. Whether the
    /// tool had it.
    pub(super) fn delete_in_freeform(&mut self) -> bool {
        let Some(mut t) = self.free_tool.take() else {
            return false;
        };
        let changed = t.change(|t| t.delete());
        if changed {
            self.free_commit(&mut t, false, true);
        }
        self.free_tool = Some(t);
        true
    }

    /// The body as the tool has it; `undo`: as an undo step of its own.
    fn free_commit(&mut self, t: &mut FreeTool, rough: bool, undo: bool) {
        let before = undo.then(|| self.bodies.clone());
        let rev = self.rev();
        let Some(b) = self.bodies.iter_mut().find(|b| b.id == t.id) else {
            return;
        };
        if !put_cage(&mut b.geom, t.cage.clone(), rough) {
            return;
        }
        b.rev = rev;
        t.rev = rev;
        if let Some(before) = before {
            self.push_undo(before);
        }
        self.dirty = true;
        self.upload_pending = true;
    }

    /// Goes along with what became of the body meanwhile (undone, or changed elsewhere);
    /// `None` when it is gone.
    fn free_now(&self, mut t: FreeTool) -> Option<FreeTool> {
        let b = self.bodies.iter().find(|b| b.id == t.id && b.visible)?;
        if b.rev != t.rev {
            let cage = cage_of(&b.geom)?;
            if **cage != t.cage {
                let alike = cage.faces == t.cage.faces;
                t.cage = cage.as_ref().clone();
                t.grab = None;
                if !alike {
                    t.let_go();
                }
            }
            t.rev = b.rev;
        }
        Some(t)
    }

    /// Whether the tool has the pointer: on a handle, a point, or what is picked already.
    pub(super) fn free_busy(&self) -> bool {
        self.free_tool.as_ref().is_some_and(|t| {
            t.grab.is_some()
                || t.hot
                    .is_some_and(|h| matches!(h, Hot::Point(_)) || t.is_picked(h))
        })
    }

    fn free_layout(&self, t: &FreeTool, rect: Rect) -> Option<Layout> {
        let b = self.bodies.iter().find(|b| b.id == t.id)?;
        let xf = b.world_xform();
        let (toward, ..) = self.camera.basis();
        let world: Vec<Vec3> = t.cage.points.iter().map(|p| xf.point(*p)).collect();
        let faces = (0..t.cage.faces.len() as u32).map(|f| {
            let (c, n) = t.cage.looks(f);
            let (c, n) = (xf.point(c), xf.dir(n));
            (c.dot(toward), n.dot(toward) > 0.0)
        });
        let mut out = Layout {
            points: world.iter().map(|p| self.on_screen(rect, *p)).collect(),
            faces: faces.collect(),
            handles: Vec::new(),
            per_point: 1.0,
        };
        let Some((c, n)) = t.centre() else {
            return Some(out);
        };
        let (c, n) = (xf.point(c), xf.dir(n));
        out.per_point = self.per_point(rect, c)?;
        let arm = ARM * out.per_point;
        for k in 0..4 {
            let way = if k < 3 { axis(k) } else { n };
            let line: Option<Vec<Pos2>> = match (t.how, k) {
                (How::Turn, 3) => None,
                (How::Turn, _) => {
                    let (x, y) = (axis((k + 1) % 3), axis((k + 2) % 3));
                    (0..=48)
                        .map(|i| {
                            let (s, c1) = (i as f64 * std::f64::consts::TAU / 48.0).sin_cos();
                            self.on_screen(rect, c + (x * c1 + y * s) * (0.85 * arm))
                        })
                        .collect()
                }
                (How::Scale, 3) => self.on_screen(rect, c).map(|p| vec![p]),
                _ => {
                    let ends = [0.16, 1.0].map(|s| self.on_screen(rect, c + way * (s * arm)));
                    let line: Option<Vec<Pos2>> = ends.into_iter().collect();
                    // (seen along itself an arrow is a dot)
                    line.filter(|l| (l[1] - l[0]).length() > 14.0)
                }
            };
            out.handles.extend(line.map(|l| (k, way, l)));
        }
        Some(out)
    }

    /// Picks and pulls; before the view takes the drag for itself.
    pub(super) fn free_input(&mut self, ui: &egui::Ui, rect: Rect, resp: &egui::Response) {
        let Some(t) = self.free_tool.take() else {
            return;
        };
        let Some(mut t) = self.free_now(t) else {
            return;
        };
        t.hot = None;
        if self.explode_open {
            t.grab = None;
        } else {
            self.free_drag(&mut t, ui, rect, resp);
        }
        // (let go: the surface itself in place of its triangles)
        let rough = self.bodies.iter().find(|b| b.id == t.id);
        let rough = rough.is_some_and(|b| matches!(b.geom, Geometry::Freeform { rough: true, .. }));
        if rough && t.grab.is_none() {
            self.free_commit(&mut t, false, false);
        }
        self.free_tool = Some(t);
    }

    fn free_drag(&mut self, t: &mut FreeTool, ui: &egui::Ui, rect: Rect, resp: &egui::Response) {
        let Some(b) = self.bodies.iter().find(|b| b.id == t.id) else {
            return;
        };
        let xf = b.world_xform();
        let (toward, ..) = self.camera.basis();
        if let Some(mut g) = t.grab.take() {
            t.hot = Some(g.hot);
            let held = resp.dragged_by(PointerButton::Primary);
            let Some(p) = resp.interact_pointer_pos().filter(|_| held) else {
                return;
            };
            let ray = self.view_ray(rect, p);
            let free = ui.input(|i| i.modifiers.command);
            let unit = self.per_point(rect, g.centre).unwrap_or(1e-3);
            let step = round_step(unit * 2.0, if crate::units::inches() { 25.4 } else { 1.0 });
            let snap = |v: f64, step: f64| if free { v } else { (v / step).round() * step };
            let done = match (g.hot, t.how) {
                (Hot::Handle(k), How::Turn) => {
                    let (x, y) = (axis((k + 1) % 3), axis((k + 2) % 3));
                    on_plane(g.centre, g.way, ray).map(|d| {
                        let d = d - g.centre;
                        let by = (d.dot(y)).atan2(d.dot(x)) - g.from.x;
                        Pull::Turn(g.way, snap(by.to_degrees(), 1.0).to_radians())
                    })
                }
                (Hot::Handle(3), How::Scale) => {
                    let by = (f64::from(p.x) - g.from.x) / 120.0;
                    Some(Pull::Scale([snap(by.exp(), 0.01).max(0.01); 3]))
                }
                (Hot::Handle(k), How::Scale) => along(g.centre, g.way, ray).map(|d| {
                    let mut by = [1.0; 3];
                    by[k] = snap(1.0 + (d - g.from.x) / (ARM * unit), 0.01).max(0.0);
                    Pull::Scale(by)
                }),
                (Hot::Handle(_) | Hot::Face(_), _) => along(g.centre, g.way, ray)
                    .map(|d| Pull::Move(g.way * snap(d - g.from.x, step))),
                _ => on_plane(g.centre, g.way, ray).map(|d| Pull::Move(d - g.from)),
            };
            if let Some(done) = done.filter(|d| *d != g.done) {
                g.done = done;
                let back = xf.inverse();
                let to = |p: Vec3| back.point(done.on(xf.point(p), g.centre));
                t.cage = g.cage.moved(&t.held(), t.same, to);
                let first = g.before.take();
                self.free_commit(t, true, false);
                if let Some(before) = first {
                    self.push_undo(before);
                }
            }
            t.grab = Some(g);
            ui.ctx().request_repaint();
            return;
        }
        let Some(layout) = self.free_layout(t, rect) else {
            return;
        };
        t.hot = resp.hover_pos().and_then(|p| layout.at(p, t));
        let add = ui.input(|i| i.modifiers.command || i.modifiers.shift);
        if resp.double_clicked_by(PointerButton::Primary) {
            if let Some(Hot::Edge(e)) = t.hot {
                // (the first click of the two picked it, or let go of it)
                t.edges.extend(t.cage.line_of(e));
            }
        } else if resp.clicked_by(PointerButton::Primary) {
            match t.hot {
                Some(h) => t.pick(h, add),
                None if !add => t.let_go(),
                None => {}
            }
        }
        if resp.drag_started_by(PointerButton::Primary) {
            let Some(p) = ui.input(|i| i.pointer.press_origin()) else {
                return;
            };
            let Some(hot) = layout.at(p, t) else {
                return;
            };
            if let Hot::Point(_) = hot {
                if !t.is_picked(hot) {
                    t.pick(hot, false);
                }
            }
            if !t.is_picked(hot) {
                return;
            }
            let Some((c, n)) = t.centre() else {
                return;
            };
            let (c, n) = (xf.point(c), xf.dir(n));
            let ray = self.view_ray(rect, p);
            let flat = |d: Option<f64>| d.map(|d| Vec3::new(d, 0.0, 0.0));
            let taken = match (hot, t.how) {
                (Hot::Handle(k), How::Turn) => {
                    let (x, y) = (axis((k + 1) % 3), axis((k + 2) % 3));
                    let on = on_plane(c, axis(k), ray).map(|d| d - c);
                    flat(on.map(|d| d.dot(y).atan2(d.dot(x)))).map(|f| (c, axis(k), f))
                }
                (Hot::Handle(3), How::Scale) => flat(Some(f64::from(p.x))).map(|f| (c, n, f)),
                (Hot::Handle(k), _) => {
                    let way = if k < 3 { axis(k) } else { n };
                    flat(along(c, way, ray)).map(|f| (c, way, f))
                }
                (Hot::Face(f), _) => {
                    let (m, n) = t.cage.looks(f);
                    let (m, n) = (xf.point(m), xf.dir(n));
                    flat(along(m, n, ray)).map(|f| (m, n, f))
                }
                _ => {
                    let at = match hot {
                        Hot::Point(k) => t.cage.points[k as usize],
                        Hot::Edge(e) => t.cage.middle(&e.into_iter().collect()),
                        _ => t.cage.points[0],
                    };
                    let at = xf.point(at);
                    on_plane(at, toward, ray).map(|d| (at, toward, d))
                }
            };
            if let Some((centre, way, from)) = taken {
                t.hot = Some(hot);
                t.grab = Some(Grab {
                    hot,
                    centre,
                    way,
                    from,
                    cage: t.cage.clone(),
                    done: Pull::Move(Vec3::ZERO),
                    before: Some(self.bodies.clone()),
                });
            }
        }
    }

    /// Draws the cage, what is picked of it and the handles.
    pub(super) fn free_draw(&self, ui: &egui::Ui, rect: Rect) {
        let Some(t) = self.free_tool.as_ref().filter(|_| !self.explode_open) else {
            return;
        };
        let Some(layout) = self.free_layout(t, rect) else {
            return;
        };
        let pal = crate::ui::palette(ui.ctx());
        let painter = ui.painter_at(rect);
        let n = t.cage.points.len();
        let mut seen = vec![false; n];
        let mut edges: std::collections::BTreeMap<Side, bool> = Default::default();
        for (c, f) in t.cage.faces.iter().zip(&layout.faces) {
            for k in 0..c.len() {
                seen[c[k] as usize] |= f.1;
                *edges.entry(pair(c[k], c[(k + 1) % c.len()])).or_default() |= f.1;
            }
        }
        // the faces picked and the one under the pointer
        for (k, c) in t.cage.faces.iter().enumerate() {
            let hot = t.hot == Some(Hot::Face(k as u32));
            let picked = t.kind == Kind::Faces && t.faces.contains(&(k as u32));
            if !hot && !picked {
                continue;
            }
            let Some(c) = c
                .iter()
                .map(|&p| layout.points[p as usize])
                .collect::<Option<Vec<Pos2>>>()
            else {
                continue;
            };
            let fill = if picked { GOLD } else { pal.accent };
            let fill = fill.gamma_multiply(if picked && hot { 0.5 } else { 0.32 });
            // (as a fan about its middle: it need not be convex)
            let mid = c.iter().fold(Vec2::ZERO, |s, p| s + p.to_vec2()) / c.len() as f32;
            let mut fan = egui::Mesh::default();
            fan.colored_vertex(mid.to_pos2(), fill);
            c.iter().for_each(|p| fan.colored_vertex(*p, fill));
            let n = c.len() as u32;
            (0..n).for_each(|i| fan.add_triangle(0, i + 1, (i + 1) % n + 1));
            painter.add(Shape::mesh(fan));
        }
        for (e, front) in &edges {
            let (Some(a), Some(b)) = (layout.points[e[0] as usize], layout.points[e[1] as usize])
            else {
                continue;
            };
            let picked = t.kind == Kind::Edges && t.edges.contains(e);
            let hot = t.hot == Some(Hot::Edge(*e));
            let sharp = t.cage.sharp.contains(e);
            let (wide, color) = match (picked, hot, sharp) {
                (true, ..) => (3.0f32, GOLD),
                (_, true, _) => (3.0, pal.accent),
                (.., true) => (2.2, SHARP),
                _ => (1.1, pal.accent),
            };
            let strong = if *front || picked || hot { 0.9 } else { 0.25 };
            painter.line_segment([a, b], Stroke::new(wide, color.gamma_multiply(strong)));
        }
        for (k, p) in layout.points.iter().enumerate() {
            let Some(p) = *p else { continue };
            let k = k as u32;
            let corner = t.cage.corners.contains(&k);
            if t.kind != Kind::Points {
                if corner {
                    painter.circle_filled(p, 3.4, SHARP);
                }
                continue;
            }
            let (hot, picked) = (t.hot == Some(Hot::Point(k)), t.points.contains(&k));
            let fill = match (picked, corner) {
                (true, _) => GOLD,
                (_, true) => SHARP,
                _ => pal.accent,
            };
            let strong = if seen[k as usize] || picked || hot {
                1.0
            } else {
                0.35
            };
            let r = if hot || picked { 5.5 } else { 4.0 };
            let rim = Stroke::new(1.2f32, pal.panel.gamma_multiply(strong));
            painter.circle(p, r, fill.gamma_multiply(strong), rim);
        }
        for (k, _, line) in &layout.handles {
            let (name, base) = ARROWS[*k];
            let hot = t.hot == Some(Hot::Handle(*k));
            let color = if hot { GOLD } else { base };
            let wide = Stroke::new(2.4f32, color);
            match (t.how, line.len()) {
                (_, 1) => {
                    let c = if hot { GOLD } else { pal.text };
                    painter.circle(line[0], 7.0, c.gamma_multiply(0.35), Stroke::new(1.8f32, c));
                    continue;
                }
                (How::Turn, _) => {
                    painter.add(Shape::line(line.clone(), wide));
                    continue;
                }
                _ => {}
            }
            let (a, b) = (line[0], line[1]);
            let d = (b - a).normalized();
            let side = Vec2::new(-d.y, d.x) * 5.0;
            painter.line_segment([a, b - d * 7.0], wide);
            let head = match t.how {
                How::Scale => vec![
                    b + d * 3.0 + side,
                    b + d * 3.0 - side,
                    b - d * 7.0 - side,
                    b - d * 7.0 + side,
                ],
                _ => vec![b + d * 5.0, b - d * 8.0 + side, b - d * 8.0 - side],
            };
            painter.add(Shape::convex_polygon(head, color, Stroke::NONE));
            let font = egui::FontId::proportional(12.0);
            painter.text(b + d * 14.0, egui::Align2::CENTER_CENTER, name, font, color);
        }
        // how far it went
        if let Some(g) = t.grab.as_ref().filter(|g| g.done != Pull::Move(Vec3::ZERO)) {
            let said = match g.done {
                Pull::Move(d) => crate::units::length(d.length()),
                Pull::Turn(_, a) => format!(
                    "{}°",
                    crate::expr::show((a.to_degrees() * 10.0).round() / 10.0)
                ),
                Pull::Scale(k) => {
                    let of = k.into_iter().find(|k| *k != 1.0).unwrap_or(1.0);
                    format!("× {}", crate::expr::show((of * 100.0).round() / 100.0))
                }
            };
            if let Some(p) = ui.input(|i| i.pointer.hover_pos()) {
                let at = p + Vec2::new(16.0, -14.0);
                let font = egui::FontId::proportional(13.0);
                let text = painter.layout_no_wrap(said, font, pal.text);
                let room = Rect::from_min_size(at, text.size()).expand(4.0);
                painter.rect_filled(room, 4.0, pal.panel);
                painter.galley(at, text, pal.text);
            }
        }
        if let Some(h) = t.hot {
            ui.ctx().set_cursor_icon(match (&t.grab, t.is_picked(h)) {
                (Some(_), _) => egui::CursorIcon::Grabbing,
                (None, true) => egui::CursorIcon::Grab,
                _ => egui::CursorIcon::PointingHand,
            });
        }
    }

    /// The tool's windows.
    pub(super) fn freeform_ui(&mut self, ctx: &egui::Context) {
        self.freeform_start_ui(ctx);
        let Some(mut t) = self.free_tool.take() else {
            return;
        };
        let mut open = true;
        let mut changed = false;
        let failed = self.cache.get(t.id).and_then(|c| c.error.clone());
        let faces = self.part_of(t.id).map(|p| p.faces.len());
        crate::ui::task_window(tr("Freeform")).open(&mut open).show(ctx, |ui| {
            ui.horizontal_wrapped(|ui| {
                for (k, name) in [
                    (Kind::Points, tr("Points")),
                    (Kind::Edges, tr("Edges")),
                    (Kind::Faces, tr("Faces")),
                ] {
                    if ui.selectable_label(t.kind == k, name).clicked() && t.kind != k {
                        t.turn_to(k);
                    }
                }
            });
            ui.horizontal_wrapped(|ui| {
                for (k, name) in [
                    (How::Move, tr("Move")),
                    (How::Turn, tr("Turn about")),
                    (How::Scale, tr("Scale")),
                ] {
                    ui.selectable_value(&mut t.how, k, name);
                }
            });
            ui.horizontal_wrapped(|ui| {
                ui.label(tr("The same on both sides"));
                for (k, name) in ["X", "Y", "Z"].into_iter().enumerate() {
                    ui.toggle_value(&mut t.same[k], name);
                }
            })
            .response
            .on_hover_text(tr("what is done on one side of the plane through the origin across this axis is done on the other too, where the cage has the same points there"));
            ui.separator();
            changed |= t.picked_ui(ui);
            ui.separator();
            changed |= t.whole_ui(ui);
            ui.separator();
            let n = t.cage.faces.len();
            ui.label(match faces {
                Some(f) => tf!("The cage has {} faces, the body {}", n, f),
                None => tf!("The cage has {} faces", n),
            });
            let why = t.error.as_ref().or(failed.as_ref());
            if let Some(e) = why {
                ui.colored_label(crate::ui::palette(ui.ctx()).danger, crate::i18n::tr_said(e));
            }
        });
        if changed {
            self.free_commit(&mut t, false, true);
        }
        if open {
            self.free_tool = Some(t);
        }
    }

    fn freeform_start_ui(&mut self, ctx: &egui::Context) {
        let Some(mut s) = self.free_start.take() else {
            return;
        };
        let (mut open, mut begin) = (true, false);
        crate::ui::task_window(tr("Freeform")).open(&mut open).show(ctx, |ui| {
            ui.label(tr("A smooth body that follows a cage you pull into shape. Begin with:"));
            let mut what = s.what;
            ui.horizontal_wrapped(|ui| {
                for (k, name) in [
                    (Start::Block, tr("Box")),
                    (Start::Ball, tr("Sphere")),
                    (Start::Tube, tr("Cylinder")),
                    (Start::Ring, tr("Ring")),
                    (Start::Sheet, tr("Flat sheet")),
                    (Start::Body, tr("The selected body")),
                ] {
                    ui.selectable_value(&mut what, k, name);
                }
            });
            if what != s.what {
                s = FreeStart::of(what);
            }
            let sizes: &[&str] = match s.what {
                Start::Block => &["Width", "Depth", "Height"],
                Start::Ball => &["Radius"],
                Start::Tube => &["Radius", "Height"],
                Start::Ring => &["Major radius", "Minor radius"],
                Start::Sheet => &["Width", "Depth"],
                Start::Body => &[],
            };
            let parts: &[&str] = match s.what {
                Start::Block => &["Faces along X", "Faces along Y", "Faces along Z"],
                Start::Tube => &["Faces round", "Faces along"],
                Start::Ring => &["Faces round", "Faces across"],
                Start::Sheet => &["Faces along X", "Faces along Y"],
                Start::Ball | Start::Body => &[],
            };
            crate::ui::rows(ui, "free-start", |ui| {
                for (v, name) in s.size.iter_mut().zip(sizes) {
                    ui.label(tr(name));
                    ui.add(crate::units::len(v).speed(0.5).range(1e-3..=1e6));
                    ui.end_row();
                }
                for (k, name) in parts.iter().enumerate() {
                    let least = match (s.what, k) {
                        (Start::Tube, 0) | (Start::Ring, _) => 3,
                        _ => 1,
                    };
                    ui.label(tr(name));
                    ui.add(egui::DragValue::new(&mut s.parts[k]).range(least..=64).speed(0.05));
                    ui.end_row();
                }
            });
            if s.what == Start::Body {
                ui.weak(tr("A body of flat faces becomes its own cage, all edges sharp: let go of those that are to be smooth."));
            }
            if let Some(e) = &s.error {
                ui.colored_label(crate::ui::palette(ui.ctx()).danger, crate::i18n::tr_said(e));
            }
            begin = ui.button(tr("Begin")).clicked();
        });
        if begin {
            match self.begin_freeform(&s) {
                Ok(()) => return,
                Err(e) => s.error = Some(e),
            }
        }
        if open {
            self.free_start = Some(s);
        }
    }

    fn begin_freeform(&mut self, s: &FreeStart) -> Result<(), String> {
        let whole = |cage: Cage| Geometry::Freeform {
            cage: Arc::new(cage),
            rough: false,
        };
        let id = if s.what == Start::Body {
            let id = self.selected.ok_or("Select a body first")?;
            let part = self
                .part_of(id)
                .ok_or("Select a body with exact faces first")?;
            let cage = Cage::of_part(&part, true)?;
            let before = self.bodies.clone();
            let rev = self.rev();
            let b = self.bodies.iter_mut().find(|b| b.id == id);
            let b = b.ok_or("Select a body first")?;
            (b.geom, b.rev) = (whole(cage), rev);
            self.push_undo(before);
            self.dirty = true;
            id
        } else {
            self.add(whole(s.cage()), [0.0; 3])
        };
        self.selected = Some(id);
        let b = self.bodies.iter().find(|b| b.id == id);
        if let Some((rev, cage)) = b.and_then(|b| Some((b.rev, cage_of(&b.geom)?))) {
            self.free_tool = Some(FreeTool::new(id, rev, cage.as_ref().clone()));
        }
        self.free_start = None;
        self.upload_pending = true;
        Ok(())
    }

    /// `--demo freeform`, `freeform-start`: a mug out of one cylinder, its handle two faces
    /// drawn out and joined.
    pub(super) fn demo_freeform(&mut self, d: &str) {
        if d == "freeform-start" {
            self.free_start = Some(FreeStart::of(Start::Tube));
            return;
        }
        let Ok(cage) = mug() else { return };
        let id = self.add(
            Geometry::Freeform {
                cage: Arc::new(cage.clone()),
                rough: false,
            },
            [0.0; 3],
        );
        self.rename(id, tr("Mug").into());
        self.selected = Some(id);
        self.camera.set_view(-35.0, 28.0);
        self.fit_view();
        if d == "freeform-body" {
            return;
        }
        let rev = self.bodies.last().map_or(0, |b| b.rev);
        let mut t = FreeTool::new(id, rev, cage);
        if d == "freeform-edges" {
            t.kind = Kind::Edges;
            let top = |e: &Side| {
                let p = e.map(|p| t.cage.points[p as usize]);
                p.iter().all(|p| p.z > 90.0 && p.x.hypot(p.y) > 35.9)
            };
            let all = t.cage.edges().into_iter().filter(top);
            let rim = all.max_by_key(|e| t.cage.line_of(*e).len());
            t.edges = rim.map_or_else(BTreeSet::new, |e| t.cage.line_of(e));
            t.how = How::Scale;
        } else {
            let far = (0..t.cage.faces.len() as u32).max_by(|a, b| {
                let out = |f: u32| t.cage.looks(f).0.x;
                out(*a).total_cmp(&out(*b))
            });
            t.faces.extend(far);
        }
        self.free_tool = Some(t);
    }
}

/// A mug: a cylinder sunk from above, with a handle.
pub(super) fn mug() -> Result<Cage, String> {
    let (r, h) = (36.0, 92.0);
    let mut c = Cage::tube(r, h, [8, 4], true);
    let top = BTreeSet::from([c.faces.len() as u32 - 1]);
    c.inset(&top, 0.13)?;
    c.draw_out(&top, -(h - 9.0))?;
    c.put_ring(
        // (a ring down the inside keeps the wall even)
        {
            let inner = c.points_of(&top);
            let up = c
                .edges()
                .into_iter()
                .find(|e| inner.contains(&e[0]) != inner.contains(&e[1]));
            up.ok_or("pick edges of the cage first")?
        },
        0.5,
    )?;
    // the two faces the handle leaves from: the same way round, near the top and the bottom
    let side = |c: &Cage, z: f64| {
        let all = (0..c.faces.len() as u32).filter(|&f| {
            let (m, n) = c.looks(f);
            n.z.abs() < 0.1 && m.x * n.x + m.y * n.y > 0.0 && (m.z - z).abs() < 0.13 * h
        });
        all.max_by(|a, b| {
            let out = |f: u32| c.looks(f).1.dot(Vec3::new(0.92, 0.38, 0.0));
            out(*a).total_cmp(&out(*b))
        })
    };
    let (low, high) = (side(&c, 0.375 * h), side(&c, 0.875 * h));
    let (Some(low), Some(high)) = (low, high) else {
        return Err("pick faces of the cage first".into());
    };
    for (f, up) in [(low, 1.0), (high, -1.0)] {
        let one = BTreeSet::from([f]);
        c.inset(&one, 0.3)?;
        c.draw_out(&one, 24.0)?;
        // (the ends turned towards each other)
        let (m, n) = c.looks(f);
        let turn = Pull::Turn(n.cross(axis(2)), up * 1.1);
        for p in c.points_of(&one) {
            let p = &mut c.points[p as usize];
            *p = turn.on(*p, m) + axis(2) * (up * 3.0);
        }
    }
    c.join(Ends::Faces(low, high), 1)?;
    Ok(c)
}

/// What can be done to what is picked: its name, what it does, and how many have to be picked.
type Button = (&'static str, &'static str, usize, usize);

#[rustfmt::skip]
fn buttons(kind: Kind) -> &'static [Button] {
    const ANY: usize = usize::MAX;
    match kind {
        Kind::Faces => &[
            ("Draw out", "the faces go out with walls round them; then pull them on", 1, ANY),
            ("Inset", "a smaller face within each, to draw out or sink", 1, ANY),
            ("Join by a tube", "two faces with as many corners: a handle, or a hole right through", 2, 2),
            ("Take out", "leaves a hole (Del)", 1, ANY),
            ("Grow", "the faces beside them too", 1, ANY),
        ],
        Kind::Edges => &[
            ("Sharp", "the surface breaks along the edges", 1, ANY),
            ("Smooth", "sharp edges let go", 1, ANY),
            ("Ring across", "a ring of edges in the middle of this one, all the way round: more points where more shape is wanted", 1, 1),
            ("Whole line", "the edges on from it, end to end (or click it twice)", 1, ANY),
            ("Draw out", "border edges go on into new faces", 1, ANY),
            ("Close the hole", "one face over the hole the edge lies on", 1, 1),
            ("Join by a tube", "the two holes the edges lie on", 2, 2),
            ("Take out", "the faces on both sides become one (Del)", 1, ANY),
        ],
        Kind::Points => &[
            ("Make one", "all of them one point in their middle", 2, ANY),
            ("Edge between", "parts the face they are corners of", 2, 2),
            ("Flatten", "onto the plane nearest to them all", 4, ANY),
            ("Even out", "each nearer to the middle of those round it", 1, ANY),
            ("Corner", "a sharp line or a border turns a corner here instead of running round; again: lets go", 1, ANY),
        ],
    }
}

impl FreeTool {
    fn delete(&mut self) -> Result<(), String> {
        match self.kind {
            Kind::Faces => {
                let all = self.both_faces();
                if all.is_empty() {
                    return Err("pick faces of the cage first".into());
                }
                self.faces.clear();
                self.cage.take_out(&all)
            }
            Kind::Edges => {
                let all = self.both_edges();
                if all.is_empty() {
                    return Err("pick edges of the cage first".into());
                }
                self.edges.clear();
                self.cage.dissolve(&all)
            }
            Kind::Points => Err("pick faces or edges of the cage first".into()),
        }
    }

    /// What is picked and what can be done to it. Whether the cage changed.
    fn picked_ui(&mut self, ui: &mut egui::Ui) -> bool {
        let held = self.held();
        let mut changed = false;
        if held.is_empty() {
            ui.weak(match self.kind {
                Kind::Points => tr("Click a point (Ctrl: more of them), then drag it or an arrow."),
                Kind::Edges => tr("Click an edge (Ctrl: more of them, twice: the whole line), then drag it or an arrow."),
                Kind::Faces => tr("Click a face (Ctrl: more of them), then drag it or an arrow."),
            });
            return false;
        }
        // where the middle of it is: typed
        if let Some((c, _)) = self.centre() {
            let mut at = [c.x, c.y, c.z];
            ui.horizontal_wrapped(|ui| {
                for (name, v) in ["X", "Y", "Z"].iter().zip(at.iter_mut()) {
                    ui.label(*name);
                    ui.add(crate::units::len(v).speed(0.1));
                }
            });
            let by = Vec3::new(at[0], at[1], at[2]) - c;
            if by.length() > 1e-9 {
                self.cage = self.cage.moved(&held, self.same, |p| p + by);
                changed = true;
            }
        }
        let mut asked: Option<&str> = None;
        let many = match self.kind {
            Kind::Points => self.points.len(),
            Kind::Edges => self.edges.len(),
            Kind::Faces => self.faces.len(),
        };
        ui.horizontal_wrapped(|ui| {
            for (what, hint, from, to) in buttons(self.kind) {
                let on = (*from..=*to).contains(&many);
                let button = ui.add_enabled(on, egui::Button::new(tr(what)));
                if button.on_hover_text(tr(hint)).clicked() {
                    asked = Some(what);
                }
            }
        });
        if matches!(self.kind, Kind::Faces | Kind::Edges) {
            crate::ui::rows(ui, "free-draw", |ui| {
                ui.label(tr("Draw out by"));
                let by_size = self.far == 0.0;
                let far = crate::units::len(&mut self.far).speed(0.2);
                ui.add(match by_size {
                    true => far.custom_formatter(|_, _| tr("by size").to_string()),
                    false => far,
                });
                ui.end_row();
                if many == 2 {
                    ui.label(tr("Steps of a tube"));
                    let steps = egui::DragValue::new(&mut self.steps).range(1..=50);
                    ui.add(steps.speed(0.05));
                    ui.end_row();
                }
            });
        }
        if let Some(what) = asked {
            changed |= self.change(|t| t.run(what));
        }
        changed
    }

    /// Carries out what a button says.
    fn run(&mut self, what: &str) -> Result<(), String> {
        let d = self.draw();
        match (self.kind, what) {
            (Kind::Faces, "Draw out") => {
                let all = self.both_faces();
                self.cage.draw_out(&all, d)
            }
            (Kind::Faces, "Inset") => {
                let all = self.both_faces();
                self.cage.inset(&all, 0.35)
            }
            (Kind::Faces, "Join by a tube") => {
                let two: Vec<u32> = self.faces.iter().copied().collect();
                let [a, b] = two[..] else {
                    return Err("pick two faces of the cage".into());
                };
                self.faces.clear();
                self.cage.join(Ends::Faces(a, b), self.steps)
            }
            (_, "Take out") => self.delete(),
            (_, "Grow") => {
                let sides = self.cage.sides()?;
                self.faces = self.cage.grown(&self.faces, &sides);
                Ok(())
            }
            (_, "Sharp" | "Smooth") => {
                let all = self.both_edges();
                self.cage.sharpen(&all, what == "Sharp");
                Ok(())
            }
            (_, "Ring across") => {
                let Some(&e) = self.edges.first() else {
                    return Ok(());
                };
                let mut all = vec![e];
                let other: Vec<Side> = self.both_edges().into_iter().filter(|x| *x != e).collect();
                let ring: BTreeSet<Side> = self
                    .cage
                    .ring_of(e)
                    .iter()
                    .map(|e| pair(e[0], e[1]))
                    .collect();
                all.extend(other.into_iter().filter(|x| !ring.contains(x)));
                let mut new = BTreeSet::new();
                for e in all {
                    if self.cage.edges().contains(&e) {
                        new.extend(self.cage.put_ring(e, 0.5)?);
                    }
                }
                self.edges = new;
                Ok(())
            }
            (_, "Whole line") => {
                let more: BTreeSet<Side> = self
                    .edges
                    .iter()
                    .flat_map(|e| self.cage.line_of(*e))
                    .collect();
                self.edges = more;
                Ok(())
            }
            (Kind::Edges, "Draw out") => {
                let all = self.both_edges();
                self.edges = self.cage.draw_out_edges(&all, d)?;
                Ok(())
            }
            (_, "Close the hole") => {
                let Some(&e) = self.edges.first() else {
                    return Ok(());
                };
                self.cage.close(e).map(drop)
            }
            (Kind::Edges, "Join by a tube") => {
                let two: Vec<Side> = self.edges.iter().copied().collect();
                let [a, b] = two[..] else {
                    return Err("pick two edges of the cage".into());
                };
                self.edges.clear();
                self.cage.join(Ends::Holes(a, b), self.steps)
            }
            (_, "Make one") => {
                let held = self.held();
                let p = self.cage.weld(&held)?;
                self.points = BTreeSet::from([p]);
                Ok(())
            }
            (_, "Edge between") => {
                let two: Vec<u32> = self.points.iter().copied().collect();
                let [a, b] = two[..] else {
                    return Err("pick two points or more".into());
                };
                self.cage.part_face(a, b)
            }
            (_, "Flatten") => {
                let held = self.held();
                self.cage.flatten(&held)
            }
            (_, "Even out") => {
                let mut all = self.held();
                for (_, image) in self.cage.across(self.same) {
                    let more: Vec<u32> = all.iter().filter_map(|p| image[*p as usize]).collect();
                    all.extend(more);
                }
                self.cage.even_out(&all, 0.5);
                Ok(())
            }
            (_, "Corner") => {
                let on = self.points.iter().any(|p| !self.cage.corners.contains(p));
                for p in self.points.clone() {
                    match on {
                        true => self.cage.corners.insert(p),
                        false => self.cage.corners.remove(&p),
                    };
                }
                Ok(())
            }
            _ => Ok(()),
        }
    }

    /// What is done to all of the cage. Whether it changed.
    fn whole_ui(&mut self, ui: &mut egui::Ui) -> bool {
        let mut changed = false;
        ui.horizontal_wrapped(|ui| {
            ui.label(tr("Copy one half onto the other"))
                .on_hover_text(tr(
                    "the half on the side named stays, the other becomes its mirror image",
                ));
            for (k, up, name) in [
                (0, true, "+X"),
                (0, false, "−X"),
                (1, true, "+Y"),
                (1, false, "−Y"),
                (2, true, "+Z"),
                (2, false, "−Z"),
            ] {
                if ui.small_button(name).clicked() {
                    changed |= self.change(|t| {
                        t.let_go();
                        t.cage.mirrored(k, up)
                    });
                    self.same[k] |= changed;
                }
            }
        });
        ui.horizontal_wrapped(|ui| {
            if ui
                .button(tr("Finer cage"))
                .on_hover_text(tr(
                    "every face of the cage parted in four; the body stays as it is",
                ))
                .clicked()
            {
                changed |= self.change(|t| {
                    if t.cage.faces.len() > 1500 {
                        return Err("the cage has faces enough already".into());
                    }
                    t.let_go();
                    t.cage = t.cage.refined()?;
                    Ok(())
                });
            }
            if ui
                .button(tr("All"))
                .on_hover_text(tr("picks all points, edges or faces"))
                .clicked()
            {
                self.points = (0..self.cage.points.len() as u32).collect();
                self.edges = self.cage.edges();
                self.faces = (0..self.cage.faces.len() as u32).collect();
            }
        });
        changed
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn what_the_buttons_say_is_done() {
        let mut t = FreeTool::new(1, 1, Cage::block([40.0; 3], [2; 3]));
        let sound = |t: &FreeTool| nurbix_brep::subd::body(&t.cage, "").map(|b| b.0.faces.len());
        t.same = [true, false, false];
        let side = (0..t.cage.faces.len() as u32)
            .find(|&f| t.cage.looks(f).1.x > 0.9)
            .unwrap();
        t.faces.insert(side);
        assert!(t.change(|t| t.run("Draw out")));
        assert_eq!(t.cage.faces.len(), 32);
        assert!((t.cage.looks(side).0.x - 30.0).abs() < 1e-9);
        assert!(t.change(|t| t.run("Inset")) && t.cage.faces.len() == 40);
        assert!(sound(&t).is_ok());
        assert!(t.change(|t| t.delete()) && t.cage.faces.len() == 38);
        t.turn_to(Kind::Edges);
        let e = *t.cage.edges().iter().next().unwrap();
        t.edges = BTreeSet::from([e]);
        assert!(t.change(|t| t.run("Whole line")) || t.edges.len() > 1);
        let n = t.edges.len();
        assert!(t.change(|t| t.run("Sharp")) && t.cage.sharp.len() >= n);
        // refused: it says why and stays what it was
        let was = t.cage.clone();
        assert!(!t.change(|t| t.run("Close the hole")));
        assert!(t.error.as_ref().unwrap().contains("no hole") && t.cage == was);
        assert!(t.change(|t| t.run("Smooth")) && t.cage.sharp.is_empty());
        t.turn_to(Kind::Points);
        assert!(!t.points.is_empty());
        assert!(t.change(|t| t.run("Even out")));
        assert!(sound(&t).is_ok());
    }

    #[test]
    fn a_mug_is_a_body_with_a_handle() {
        let c = mug().unwrap();
        let (part, kink) = nurbix_brep::subd::body(&c, "").unwrap();
        assert!(
            kink < 1e-6 && part.faces.len() < 120,
            "{kink} {}",
            part.faces.len()
        );
        // one hole right through, its handle's
        let (v, e, f) = (c.points.len(), c.edges().len(), c.faces.len());
        assert_eq!(v + f, e);
        assert!(c.is_closed(&c.sides().unwrap()));
    }

    #[test]
    fn every_button_is_done_and_has_its_turkish() {
        let known = crate::i18n::known();
        for kind in [Kind::Points, Kind::Edges, Kind::Faces] {
            for (what, hint, ..) in buttons(kind) {
                for text in [what, hint] {
                    assert!(known.contains(text), "{text}");
                }
                // (each either does something or says why not)
                let mut t = FreeTool::new(1, 1, Cage::tube(20.0, 30.0, [8, 3], false));
                let was = t.cage.clone();
                t.kind = kind;
                t.points = BTreeSet::from([0]);
                t.edges = BTreeSet::from([*was.edges().iter().next().unwrap()]);
                t.faces = BTreeSet::from([0]);
                let before = (t.edges.clone(), t.faces.clone());
                t.change(|t| t.run("Sharp"));
                let done = t.change(|t| t.run(what));
                let now = (t.edges.clone(), t.faces.clone());
                assert!(
                    done || t.error.is_some() || now != before || *what == "Sharp",
                    "{what}"
                );
            }
        }
    }
}
