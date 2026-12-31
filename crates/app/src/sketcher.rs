//! Interactive 2D sketch editor: drawing tools, constraint tools and a dimension list.
#![allow(clippy::needless_range_loop)]

use crate::i18n::{tf, tr};
use crate::sketch::SketchData;
use crate::sketch::SketchOp;
use eframe::egui::{self, Color32, PointerButton, Pos2, Rect, Sense, Stroke, Vec2};
use nurbix_brep::ProfileAxis;
use nurbix_mesh::csg::BoolOp;
use nurbix_solver::{
    ArcId, Circle, Constraint, Diagnosis, EllipseId, Geo, Line, Pt, SplineEnd, SplineId, Status,
};
use std::f64::consts::PI;

mod behind;
mod marks;
mod panel;
mod shift;
mod underlay;
pub use behind::Behind;
#[cfg(test)]
pub use panel::has_button;
pub use panel::{end_combo, shortcuts};

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Tool {
    Select,
    Line,
    Rect,
    Circle,
    Arc,
    Polygon,
    Slot,
    Trim,
    Spline,
    Ellipse,
    Text,
    /// An arc by its two ends and a point on it.
    Arc3,
    /// A circle through three points.
    Circle3,
    /// An arc on from a line's end, tangent to it.
    TangentArc,
    /// A line's end on to the next curve.
    Extend,
    /// A line or an arc cut in two where clicked.
    Split,
}

#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Item {
    P(Pt),
    L(Line),
    C(Circle),
    A(ArcId),
    S(SplineId),
    E(EllipseId),
}

#[derive(Clone, Copy, Debug)]
enum Pending {
    None,
    Line(Pt),
    Rect([f64; 2]),
    Circle(Pt),
    /// Arc: centre chosen.
    ArcCenter(Pt),
    /// Arc: centre and start point chosen.
    ArcStart(Pt, Pt),
    /// Regular polygon: centre chosen.
    Polygon(Pt),
    /// Slot: first centre chosen.
    SlotA([f64; 2]),
    /// Slot: both centres chosen.
    SlotB([f64; 2], [f64; 2]),
    /// Spline: points picked so far (in `spline_pts`).
    Spline,
    /// Ellipse: centre chosen.
    EllipseCenter(Pt),
    /// Ellipse: centre and the end of the major axis chosen.
    EllipseMajor(Pt, Pt),
    /// Three-point arc: its first end, then both ends chosen.
    Arc3A(Pt),
    Arc3B(Pt, Pt),
    /// Three-point circle: the points so far (an existing point where one was clicked).
    Circle3A([f64; 2], Option<Pt>),
    Circle3B([([f64; 2], Option<Pt>); 2]),
    /// Tangent arc: from this end of this line.
    TangentFrom(Line, Pt),
}

/// How a finished sketch solid combines with the body it was drawn on.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Join {
    New,
    Cut,
    Boss,
    /// The body stays as it is, its faces parted along the sketch.
    Split,
}

impl Join {
    /// How a body's step `op` uses its sketch.
    pub fn of(op: BoolOp) -> Join {
        match op {
            BoolOp::Subtract => Join::Cut,
            BoolOp::Imprint => Join::Split,
            _ => Join::Boss,
        }
    }

    /// The step a body gets; none where the sketch makes a body of its own.
    pub fn op(self) -> Option<BoolOp> {
        match self {
            Join::New => None,
            Join::Cut => Some(BoolOp::Subtract),
            Join::Boss => Some(BoolOp::Union),
            Join::Split => Some(BoolOp::Imprint),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Outcome {
    Continue,
    Finish,
    Cancel,
}

/// Editor for a 3D sweep path: one row of x / y / z per point (plane coordinates) with remove
/// buttons and an add button. Returns whether anything changed.
pub fn path3_editor(ui: &mut egui::Ui, pts: &mut Vec<[f64; 3]>) -> bool {
    let mut changed = false;
    let mut remove = None;
    for (i, p) in pts.iter_mut().enumerate() {
        ui.horizontal(|ui| {
            ui.label(format!("{}", i + 1));
            for (k, name) in ["x ", "y ", "z "].iter().enumerate() {
                changed |= ui
                    .add(crate::units::len(&mut p[k]).speed(0.1).prefix(*name))
                    .changed();
            }
            if ui.small_button("×").clicked() {
                remove = Some(i);
            }
        });
    }
    if let Some(i) = remove {
        pts.remove(i);
        changed = true;
    }
    ui.horizontal(|ui| {
        if ui.button(tr("+ point")).clicked() {
            let next = pts
                .last()
                .map_or([0.0, 0.0, 0.0], |p| [p[0] + 5.0, p[1], p[2]]);
            pts.push(next);
            changed = true;
        }
        if !pts.is_empty() && ui.button(tr("clear")).clicked() {
            pts.clear();
            changed = true;
        }
    });
    changed
}

/// The picked edge `start` continued through the edges that join it end to end without a
/// kink (direction change under about 15°) — a tangent chain, the usual sweep path selection —
/// in order, each with whether it runs backwards. Edges are polylines; their ends meet within
/// `tol`. A chain that closes on itself stops there. With `through_corners` the chain also turns
/// at corners where exactly one other edge continues it (an outline path with sharp bends).
pub fn edge_chain_order(
    edges: &[Vec<nurbix_nurbs::Vec3>],
    start: usize,
    tol: f64,
    through_corners: bool,
) -> Vec<(usize, bool)> {
    use nurbix_nurbs::Vec3;
    if edges.get(start).is_none_or(|e| e.len() < 2) {
        return Vec::new();
    }
    let unit = |v: Vec3| v * (1.0 / v.length().max(1e-300));
    let smooth = 15f64.to_radians().cos();
    // first point and last point of an edge run as ordered, with its last direction
    let ends = |&(i, back): &(usize, bool)| {
        let e = &edges[i];
        let k = e.len();
        if back {
            (e[k - 1], e[0], unit(e[0] - e[1]))
        } else {
            (e[0], e[k - 1], unit(e[k - 1] - e[k - 2]))
        }
    };
    let mut order = vec![(start, false)];
    let mut used = vec![false; edges.len()];
    used[start] = true;
    // grow at the end; then turn the chain round and grow at the other end
    for _ in 0..2 {
        loop {
            let first = ends(&order[0]).0;
            let (_, end, dir) = ends(&order[order.len() - 1]);
            if (end - first).length() <= tol {
                break; // closed
            }
            let at_end = |e: &Vec<Vec3>| {
                e.len() >= 2
                    && ((e[0] - end).length() <= tol || (e[e.len() - 1] - end).length() <= tol)
            };
            // a corner is followed only when it is unambiguous
            let corner_ok = through_corners && edges.iter().filter(|e| at_end(e)).count() == 2;
            let bend = if corner_ok { -1.0 } else { smooth };
            let next = edges.iter().enumerate().find_map(|(i, e)| {
                if used[i] || e.len() < 2 {
                    return None;
                }
                let k = e.len();
                if (e[0] - end).length() <= tol && unit(e[1] - e[0]).dot(dir) >= bend {
                    Some((i, false))
                } else if (e[k - 1] - end).length() <= tol
                    && unit(e[k - 2] - e[k - 1]).dot(dir) >= bend
                {
                    Some((i, true))
                } else {
                    None
                }
            });
            let Some(next) = next else {
                break;
            };
            used[next.0] = true;
            order.push(next);
        }
        // turned round twice: back in the picked edge's direction at the end
        order.reverse();
        for o in &mut order {
            o.1 = !o.1;
        }
    }
    order
}

/// Edges in order, each with whether it runs backwards.
pub type EdgeOrder = Vec<(usize, bool)>;

/// The edges `picked` (indices into `ends`, the two end points of every edge) in the order they
/// join end to end, each with whether it runs backwards, and whether they close up. The first
/// picked edge keeps its direction. Branches and gaps (ends further apart than `tol`) are
/// refused.
pub fn order_edges(
    ends: &[(nurbix_nurbs::Vec3, nurbix_nurbs::Vec3)],
    picked: &[usize],
    tol: f64,
) -> Result<(EdgeOrder, bool), &'static str> {
    let mut picked: Vec<usize> = picked.to_vec();
    let mut seen = std::collections::HashSet::new();
    picked.retain(|i| *i < ends.len() && seen.insert(*i));
    let Some(&first) = picked.first() else {
        return Err("no edges picked");
    };
    // the corners: end points merged within `tol`
    let mut corners: Vec<nurbix_nurbs::Vec3> = Vec::new();
    let mut corner = |p: nurbix_nurbs::Vec3| {
        corners
            .iter()
            .position(|q| (*q - p).length() <= tol)
            .unwrap_or_else(|| {
                corners.push(p);
                corners.len() - 1
            })
    };
    let at: Vec<(usize, usize)> = picked
        .iter()
        .map(|&i| (corner(ends[i].0), corner(ends[i].1)))
        .collect();
    let mut degree = vec![0usize; corners.len()];
    for &(a, b) in &at {
        degree[a] += 1;
        degree[b] += 1;
    }
    if degree.iter().any(|d| *d > 2) {
        return Err("the picked edges branch: pick one chain");
    }
    let open: Vec<usize> = (0..degree.len()).filter(|c| degree[*c] == 1).collect();
    let closed = open.is_empty();
    // walk from an end of an open chain, from the first edge's start round a loop
    let mut c = if closed { at[0].0 } else { open[0] };
    let mut used = vec![false; picked.len()];
    let mut order = Vec::with_capacity(picked.len());
    while let Some(k) = (0..picked.len()).find(|&k| !used[k] && (at[k].0 == c || at[k].1 == c)) {
        used[k] = true;
        let back = at[k].0 != c;
        order.push((picked[k], back));
        c = if back { at[k].0 } else { at[k].1 };
    }
    if order.len() < picked.len() {
        return Err("the picked edges do not join end to end");
    }
    // the first picked edge runs the way it was drawn
    if order.iter().any(|&(i, back)| i == first && back) {
        order.reverse();
        for o in &mut order {
            o.1 = !o.1;
        }
    }
    Ok((order, closed))
}

/// A sweep path along model edges: points in order, and the indices of those where it turns
/// sharply (index 0 when a closed path turns where it closes).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct EdgePath {
    pub points: Vec<nurbix_nurbs::Vec3>,
    pub corners: Vec<usize>,
}

/// The path along `edges` taken in `order` (see [`order_edges`]), placed by `to_world`, each
/// edge sampled within `defl` of its exact curve. It turns sharply where the edges' own end
/// directions differ by more than 1°.
pub fn edge_path(
    edges: &[std::sync::Arc<nurbix_brep::Edge>],
    order: &[(usize, bool)],
    closed: bool,
    to_world: &nurbix_brep::Xform,
    defl: f64,
) -> EdgePath {
    use nurbix_nurbs::Vec3;
    let unit = |v: Vec3| v * (1.0 / v.length().max(1e-300));
    let sharp = 1f64.to_radians().cos();
    let mut points: Vec<Vec3> = Vec::new();
    let mut corners = Vec::new();
    let (mut first_leave, mut last_arrive) = (None, None::<Vec3>);
    for &(i, back) in order {
        let Some(e) = edges.get(i) else { continue };
        let mut poly = e.polyline(defl);
        let (ts, te) = e.end_tangents();
        let (leave, arrive) = if back {
            poly.reverse();
            (te * -1.0, ts * -1.0)
        } else {
            (ts, te)
        };
        let (leave, arrive) = (unit(to_world.dir(leave)), unit(to_world.dir(arrive)));
        let poly = poly.into_iter().map(|p| to_world.point(p));
        match last_arrive {
            Some(a) => {
                if a.dot(leave) < sharp {
                    corners.push(points.len() - 1);
                }
                points.extend(poly.skip(1));
            }
            None => {
                first_leave = Some(leave);
                points.extend(poly);
            }
        }
        last_arrive = Some(arrive);
    }
    if closed && points.len() > 3 {
        let n = points.len() - 1;
        points[n] = points[0];
        if let (Some(a), Some(l)) = (last_arrive, first_leave) {
            if a.dot(l) < sharp {
                corners.insert(0, 0);
            }
        }
    }
    // points on top of each other make no chord
    let size = points.iter().fold(1.0f64, |m, p| m.max(p.length()));
    let mut kept: Vec<Vec3> = Vec::with_capacity(points.len());
    let mut index = Vec::with_capacity(points.len());
    for p in &points {
        if kept
            .last()
            .is_none_or(|q: &Vec3| (*q - *p).length() > 1e-9 * size)
        {
            kept.push(*p);
        }
        index.push(kept.len() - 1);
    }
    EdgePath {
        corners: corners.iter().map(|&c| index[c]).collect(),
        points: kept,
    }
}

/// Sweep paths offered from the edges picked in the 3D view (world space).
#[derive(Clone, Debug, Default)]
pub struct EdgeHints {
    /// The picked edge and the edges that continue it without a kink.
    pub tangent: Option<EdgePath>,
    /// The same, turning at sharp corners where one other edge goes on.
    pub outline: Option<EdgePath>,
    /// The edges picked with Ctrl+click, in the order they join (or why they do not), and how
    /// many there are.
    pub picked: Option<Result<EdgePath, &'static str>>,
    pub count: usize,
}

/// The drawing and the picture under it, for undo.
type Step = (nurbix_solver::Sketch, Option<crate::picture::Picture>);

pub struct SketchSession {
    pub data: SketchData,
    /// Body being edited, if any.
    pub body: Option<u64>,
    pub op: SketchOp,
    /// Body the sketch was started on (face sketches) and how to combine with it.
    pub target: Option<u64>,
    pub join: Join,
    /// When editing a sketch tool inside a boolean chain: which one (oldest first).
    pub tool_index: Option<usize>,
    /// The body's flat faces level with the sketch, to extrude to: how far each is.
    pub levels: Vec<(f64, crate::model::FaceRef)>,
    /// Sweep paths along the edges picked in the 3D view.
    pub edge_hints: EdgeHints,
    /// Model edges to bring into the sketch (the picked face's outline, the picked edges),
    /// projected onto its plane: polylines in sketch coordinates and whether each closes.
    pub reference: Vec<(Vec<[f64; 2]>, bool)>,
    /// The first sketch of an empty model, drawn by eye: its first size scales all of it.
    pub first: bool,
    /// Whether `reference` was asked for (once, when a new sketch starts).
    pub reference_asked: bool,
    /// The model behind the sketch, whether it is shown, and the plane it was laid on (and
    /// whether as the face it is wrapped round, laid out flat).
    pub behind: Behind,
    pub behind_shown: bool,
    pub behind_on: Option<(crate::sketch::SketchPlane, bool)>,
    /// The face it is drawn on is curved: a sketch can be wrapped round it.
    pub on_round: bool,
    /// Distance of Offset.
    offset: f64,
    /// How far apart open ends may be for "Close gaps" to join them.
    gap: f64,
    /// The values of the project's parameters, for dimensions driven by expressions.
    pub params: std::collections::HashMap<String, f64>,
    /// Spline points picked so far: an existing sketch point, or a place for a new one.
    spline_pts: Vec<(Option<Pt>, [f64; 2])>,
    /// Pattern: instances, the linear step, the circular sweep (degrees).
    pat_count: u32,
    pat_step: [f64; 2],
    pat_angle: f64,
    /// What the Move button does to what is picked.
    shift: shift::Shift,
    undo: Vec<Step>,
    redo: Vec<Step>,
    coalescing: bool,
    corner: f64,
    sides: u32,
    pub tool: Tool,
    /// The ribbon's button a lesson asks for.
    pub shown_button: Option<&'static str>,
    center: [f64; 2],
    scale: f64,
    sel: Vec<Item>,
    pending: Pending,
    dragging: Option<Pt>,
    pub status: String,
    /// What the solver last said about the constraints (see [`Diagnosis`]), and the sketch's
    /// counts it was found for (found again when they change).
    diag: Diagnosis,
    diag_key: [usize; 6],
    /// A dimension is being dragged: the diagnosis waits until it is let go.
    diag_stale: bool,
    /// The Text tool's text, height (the em) and font (into [`crate::text::fonts`]).
    text: String,
    text_height: f64,
    text_font: usize,
    /// Splines drawn with their curvature combs.
    pub combs: bool,
    /// What a button asked for: finish, cancel (told by [`Self::canvas`]).
    asked: Outcome,
    /// The dimension being typed on the canvas, and one just made, to be typed next.
    typing: Option<marks::Typing>,
    type_next: Option<usize>,
    /// The constraint picked by its sign.
    picked_sign: Option<usize>,
    /// Where a box picking curves began.
    boxed: Option<[f64; 2]>,
    /// What is done with the picture under the sketch.
    underlay: underlay::Underlay,
}

impl SketchSession {
    pub fn new(data: SketchData, body: Option<u64>, op: SketchOp) -> Self {
        let tool = if data.is_empty() {
            Tool::Line
        } else {
            Tool::Select
        };
        let mut s = Self {
            data,
            body,
            op,
            target: None,
            join: Join::New,
            tool_index: None,
            levels: Vec::new(),
            edge_hints: EdgeHints::default(),
            reference: Vec::new(),
            first: false,
            reference_asked: false,
            behind: Behind::default(),
            behind_shown: true,
            behind_on: None,
            on_round: false,
            underlay: Default::default(),
            offset: 1.0,
            gap: 0.05,
            combs: false,
            asked: Outcome::Continue,
            typing: None,
            type_next: None,
            picked_sign: None,
            boxed: None,
            params: Default::default(),
            spline_pts: Vec::new(),
            pat_count: 3,
            pat_step: [10.0, 0.0],
            pat_angle: 360.0,
            shift: Default::default(),
            undo: Vec::new(),
            redo: Vec::new(),
            coalescing: false,
            corner: 2.0,
            sides: 6,
            tool,
            shown_button: None,
            center: [0.0, 0.0],
            scale: 30.0,
            sel: Vec::new(),
            pending: Pending::None,
            dragging: None,
            status: String::new(),
            diag: Diagnosis::default(),
            diag_key: [usize::MAX; 6],
            diag_stale: false,
            text: "Nurbix".into(),
            text_height: 10.0,
            text_font: 0,
        };
        s.fit();
        // NURBIX_SKETCH_VIEW="x,y,pixels per unit" frames the sketch (for screenshots)
        let view: Vec<f64> = std::env::var("NURBIX_SKETCH_VIEW")
            .unwrap_or_default()
            .split(',')
            .filter_map(|v| v.trim().parse().ok())
            .collect();
        if let [x, y, scale] = view[..] {
            if scale > 0.0 {
                (s.center, s.scale) = ([x, y], scale);
            }
        }
        s
    }

    /// Start a sketch on a body's face: the solid will cut into (or build on) `target`.
    pub fn on_target(mut self, target: u64, join: Join) -> Self {
        self.target = Some(target);
        self.join = join;
        if let SketchOp::Extrude { depth }
        | SketchOp::Loft { depth, .. }
        | SketchOp::Draft { depth, .. }
        | SketchOp::Shell { depth, .. } = &mut self.op
        {
            *depth = if matches!(join, Join::Cut | Join::Split) {
                -depth.abs()
            } else {
                depth.abs()
            };
        }
        self
    }

    /// Whether the sketch is to be wrapped round the face it is drawn on.
    pub fn wraps(&self) -> bool {
        matches!(self.op, SketchOp::Wrap { .. })
    }

    /// Remember the current sketch so the next change can be undone.
    fn snap(&mut self) {
        self.undo
            .push((self.data.sk.clone(), self.data.picture.clone()));
        if self.undo.len() > 100 {
            self.undo.remove(0);
        }
        self.redo.clear();
        self.sel.clear();
    }

    /// Puts the drawing, and the picture under it, back as they stood; how they stood till now.
    fn put_back(&mut self, (sk, mut picture): Step) -> Step {
        // (how the picture is seen is not a step of the work)
        if let (Some(p), Some(now)) = (&mut picture, &self.data.picture) {
            (p.strength, p.shown) = (now.strength, now.shown);
        }
        (
            std::mem::replace(&mut self.data.sk, sk),
            std::mem::replace(&mut self.data.picture, picture),
        )
    }

    fn undo_step(&mut self) {
        if let Some(prev) = self.undo.pop() {
            let now = self.put_back(prev);
            self.redo.push(now);
            self.sel.clear();
            self.pending = Pending::None;
            self.solve();
        }
    }

    fn redo_step(&mut self) {
        if let Some(next) = self.redo.pop() {
            let now = self.put_back(next);
            self.undo.push(now);
            self.sel.clear();
            self.pending = Pending::None;
            self.solve();
        }
    }

    /// The least and the greatest coordinates of what is drawn; none for an empty sketch.
    fn extent(&self) -> Option<[[f64; 2]; 2]> {
        let sk = &self.data.sk;
        let mut pts: Vec<[f64; 2]> = (0..sk.num_points()).map(|i| sk.point(Pt(i))).collect();
        // circles reach past their centres
        for c in (0..sk.num_circles()).map(nurbix_solver::Circle) {
            let ([x, y], r) = (sk.point(sk.center(c)), sk.radius(c));
            pts.extend([[x - r, y - r], [x + r, y + r]]);
        }
        let (mut lo, mut hi) = ([f64::MAX; 2], [f64::MIN; 2]);
        for p in &pts {
            for k in 0..2 {
                lo[k] = lo[k].min(p[k]);
                hi[k] = hi[k].max(p[k]);
            }
        }
        match pts.is_empty() {
            true => self.behind_extent(),
            false => Some([lo, hi]),
        }
    }

    /// Where on the screen the drawing lies.
    fn spread(&self, rect: Rect) -> Rect {
        let [lo, hi] = self.extent().unwrap_or([self.center; 2]);
        Rect::from_two_pos(self.to_screen(rect, lo), self.to_screen(rect, hi))
    }

    fn fit(&mut self) {
        if let Some(extent) = self.extent() {
            self.fit_to(extent);
        }
    }

    fn fit_to(&mut self, [lo, hi]: [[f64; 2]; 2]) {
        self.center = [(lo[0] + hi[0]) / 2.0, (lo[1] + hi[1]) / 2.0];
        let extent = (hi[0] - lo[0]).max(hi[1] - lo[1]).max(1.0);
        // (as far out as a large drawing needs: the grid follows the scale)
        self.scale = (400.0 / extent).clamp(1e-4, 400.0);
    }

    pub fn set_status(&mut self) {
        self.solve();
    }

    fn solve(&mut self) {
        let st = self.data.sk.solve();
        if self.coalescing {
            // a dimension dragged: solved every frame, looked into once let go
            self.diag_stale = true;
            self.status = match st {
                Status::Solved => String::new(),
                Status::Failed { residual } => {
                    tf!("Constraints conflict (error {})", format!("{residual:.3e}"))
                }
            };
            return;
        }
        self.diag_stale = false;
        self.refresh_diagnosis();
        let d = &self.diag;
        let names = |cs: &[usize]| {
            cs.iter()
                .map(|&i| {
                    format!(
                        "#{} {}",
                        i + 1,
                        tr(&describe(&self.data.sk.constraints()[i]))
                    )
                })
                .collect::<Vec<_>>()
                .join(", ")
        };
        self.status = match st {
            Status::Solved if !d.redundant.is_empty() => {
                tf!("{} DOF · redundant: {}", d.dof, names(&d.redundant))
            }
            Status::Solved if d.dof == 0 => tr("Fully constrained").into(),
            Status::Solved => tf!("{} degrees of freedom", d.dof),
            Status::Failed { .. } if !d.conflicting.is_empty() => {
                tf!("Constraints conflict: {}", names(&d.conflicting))
            }
            Status::Failed { residual } => {
                tf!("Constraints conflict (error {})", format!("{residual:.3e}"))
            }
        };
    }

    /// The sketch's counts the diagnosis depends on.
    fn diag_key(&self) -> [usize; 6] {
        let sk = &self.data.sk;
        [
            sk.num_points(),
            sk.num_lines(),
            sk.num_circles(),
            sk.num_arcs(),
            sk.constraints().len(),
            sk.num_ellipses() + sk.num_splines(),
        ]
    }

    fn refresh_diagnosis(&mut self) {
        self.diag = self.data.sk.diagnose();
        self.diag_key = self.diag_key();
    }

    /// Remove the constraints the solver found redundant (they add nothing).
    fn remove_redundant(&mut self) {
        let mut gone = self.diag.redundant.clone();
        if gone.is_empty() {
            return;
        }
        self.snap();
        gone.sort_unstable();
        for &i in gone.iter().rev() {
            self.data.sk.remove_constraint(i);
        }
        self.solve();
    }

    // ---------- coordinate helpers ----------
    fn to_screen(&self, rect: Rect, p: [f64; 2]) -> Pos2 {
        Pos2::new(
            rect.center().x + ((p[0] - self.center[0]) * self.scale) as f32,
            rect.center().y - ((p[1] - self.center[1]) * self.scale) as f32,
        )
    }

    fn to_world(&self, rect: Rect, s: Pos2) -> [f64; 2] {
        [
            self.center[0] + (s.x - rect.center().x) as f64 / self.scale,
            self.center[1] - (s.y - rect.center().y) as f64 / self.scale,
        ]
    }

    fn nearest_point(&self, w: [f64; 2], tol_px: f64) -> Option<Pt> {
        let sk = &self.data.sk;
        (0..sk.num_points())
            .map(|i| {
                (
                    Pt(i),
                    (sk.point(Pt(i))[0] - w[0]).hypot(sk.point(Pt(i))[1] - w[1]) * self.scale,
                )
            })
            .filter(|(_, d)| *d <= tol_px)
            .min_by(|a, b| a.1.total_cmp(&b.1))
            .map(|(p, _)| p)
    }

    /// The curve under `w`, points not counted (a click near a line's end is on the line).
    fn hit_curve(&self, w: [f64; 2]) -> Option<Item> {
        match self.hit(w) {
            Some(Item::P(p)) => {
                // the one line or arc ending there
                let sk = &self.data.sk;
                let lines: Vec<Item> = (0..sk.num_lines())
                    .map(Line)
                    .filter(|&l| {
                        let (a, b) = sk.line_points(l);
                        a == p || b == p
                    })
                    .map(Item::L)
                    .collect();
                (lines.len() == 1).then(|| lines[0])
            }
            other => other,
        }
    }

    /// A circle tangent to the three lines or circles selected: placed by the solver from
    /// the middle of them.
    fn tangent_circle(&mut self) {
        let (lines, circles) = (self.selected_lines(), self.selected_circles());
        if lines.len() + circles.len() != 3 {
            self.status = tr("Tangent circle: select three lines or circles").into();
            return;
        }
        let sk = &self.data.sk;
        // a start: the middle of the lines' midpoints and the circles' centres, as far from
        // them on average as they are
        let refs: Vec<[f64; 2]> = lines
            .iter()
            .map(|&l| {
                let (a, b) = sk.line_points(l);
                let (p, q) = (sk.point(a), sk.point(b));
                [0.5 * (p[0] + q[0]), 0.5 * (p[1] + q[1])]
            })
            .chain(circles.iter().map(|&c| sk.point(sk.center(c))))
            .collect();
        let o = [
            refs.iter().map(|p| p[0]).sum::<f64>() / 3.0,
            refs.iter().map(|p| p[1]).sum::<f64>() / 3.0,
        ];
        let gap = |l: Line| {
            let (a, b) = sk.line_points(l);
            let (p, q) = (sk.point(a), sk.point(b));
            let (dx, dy) = (q[0] - p[0], q[1] - p[1]);
            ((o[0] - p[0]) * dy - (o[1] - p[1]) * dx).abs() / dx.hypot(dy).max(1e-12)
        };
        let gaps: Vec<f64> = lines
            .iter()
            .map(|&l| gap(l))
            .chain(circles.iter().map(|&c| {
                let ctr = sk.point(sk.center(c));
                ((o[0] - ctr[0]).hypot(o[1] - ctr[1]) - sk.radius(c).abs()).abs()
            }))
            .collect();
        let r0 = (gaps.iter().sum::<f64>() / 3.0).max(1e-3);
        let inside: Vec<bool> = circles
            .iter()
            .map(|&c| {
                let ctr = sk.point(sk.center(c));
                (o[0] - ctr[0]).hypot(o[1] - ctr[1]) < sk.radius(c).abs()
            })
            .collect();
        self.snap();
        let before = self.data.sk.clone();
        let sk = &mut self.data.sk;
        let held = sk.num_points();
        let c = sk.add_point(o[0], o[1]);
        let new = sk.add_circle(c, r0);
        for &l in &lines {
            sk.add_constraint(Constraint::Tangent(l, new));
        }
        for (&k, &inner) in circles.iter().zip(&inside) {
            sk.add_constraint(Constraint::TangentCircles(k, new, inner));
        }
        // the new circle placed with everything else held where it is, then the holds let go
        // (the sketch already satisfied, nothing moves)
        let keep = sk.constraints().len();
        for i in 0..held {
            let q = sk.point(Pt(i));
            sk.add_constraint(Constraint::Fixed(Pt(i), q));
        }
        for &k in &circles {
            let r = sk.radius(k);
            sk.add_constraint(Constraint::Radius(k, r));
        }
        let placed = sk.solve().is_solved();
        while sk.constraints().len() > keep {
            sk.remove_constraint(sk.constraints().len() - 1);
        }
        if placed && sk.solve().is_solved() {
            self.sel.clear();
            self.solve();
        } else {
            self.data.sk = before;
            self.undo.pop();
            self.status = tr("No circle tangent to those three found from here").into();
        }
    }

    fn hit(&self, w: [f64; 2]) -> Option<Item> {
        if let Some(p) = self.nearest_point(w, 9.0) {
            if !self.crowded().contains(&p) {
                return Some(Item::P(p));
            }
        }
        let sk = &self.data.sk;
        let mut best: Option<(f64, Item)> = None;
        let mut consider = |d: f64, it: Item| {
            if d * self.scale <= 7.0 && best.is_none_or(|(b, _)| d < b) {
                best = Some((d, it));
            }
        };
        for i in 0..sk.num_lines() {
            let (a, b) = sk.line_points(Line(i));
            let (pa, pb) = (sk.point(a), sk.point(b));
            let (dx, dy) = (pb[0] - pa[0], pb[1] - pa[1]);
            let l2 = dx * dx + dy * dy;
            let t = if l2 > 0.0 {
                (((w[0] - pa[0]) * dx + (w[1] - pa[1]) * dy) / l2).clamp(0.0, 1.0)
            } else {
                0.0
            };
            consider(
                (w[0] - pa[0] - t * dx).hypot(w[1] - pa[1] - t * dy),
                Item::L(Line(i)),
            );
        }
        for i in 0..sk.num_circles() {
            let c = Circle(i);
            let o = sk.point(sk.center(c));
            consider(
                ((w[0] - o[0]).hypot(w[1] - o[1]) - sk.radius(c)).abs(),
                Item::C(c),
            );
        }
        for i in 0..sk.num_arcs() {
            let a = ArcId(i);
            let (c, s0, e0) = sk.arc_points(a);
            let (o, ps, pe) = (sk.point(c), sk.point(s0), sk.point(e0));
            let ang = |p: [f64; 2]| (p[1] - o[1]).atan2(p[0] - o[0]);
            let sweep = (ang(pe) - ang(ps)).rem_euclid(2.0 * PI);
            let along = (ang(w) - ang(ps)).rem_euclid(2.0 * PI);
            if along <= sweep {
                consider(
                    ((w[0] - o[0]).hypot(w[1] - o[1]) - sk.arc_radius(a)).abs(),
                    Item::A(a),
                );
            }
        }
        // splines and ellipses: the nearest of their drawn segments
        let near = |pts: &[[f64; 2]]| {
            pts.windows(2)
                .map(|ab| {
                    let (a, b) = (ab[0], ab[1]);
                    let d = [b[0] - a[0], b[1] - a[1]];
                    let l2 = d[0] * d[0] + d[1] * d[1];
                    let t = if l2 > 0.0 {
                        (((w[0] - a[0]) * d[0] + (w[1] - a[1]) * d[1]) / l2).clamp(0.0, 1.0)
                    } else {
                        0.0
                    };
                    (w[0] - a[0] - t * d[0]).hypot(w[1] - a[1] - t * d[1])
                })
                .fold(f64::INFINITY, f64::min)
        };
        for i in 0..sk.num_splines() {
            let sp = SplineId(i);
            consider(
                near(&crate::sketch::spline_polyline(sk, sp, 24)),
                Item::S(sp),
            );
        }
        for i in 0..sk.num_ellipses() {
            let e = EllipseId(i);
            let pts: Vec<[f64; 2]> = (0..=96)
                .map(|k| crate::sketch::ellipse_at(sk, e, 2.0 * PI * k as f64 / 96.0).0)
                .collect();
            consider(near(&pts), Item::E(e));
        }
        best.map(|(_, it)| it)
    }

    fn point_or_new(&mut self, w: [f64; 2]) -> Pt {
        match self.nearest_point(w, 9.0) {
            Some(p) => p,
            None => self.data.sk.add_point(w[0], w[1]),
        }
    }

    // ---------- constraints ----------
    fn selected_points(&self) -> Vec<Pt> {
        self.sel
            .iter()
            .filter_map(|i| if let Item::P(p) = i { Some(*p) } else { None })
            .collect()
    }
    fn selected_lines(&self) -> Vec<Line> {
        self.sel
            .iter()
            .filter_map(|i| if let Item::L(l) = i { Some(*l) } else { None })
            .collect()
    }
    fn selected_arcs(&self) -> Vec<ArcId> {
        self.sel
            .iter()
            .filter_map(|i| if let Item::A(a) = i { Some(*a) } else { None })
            .collect()
    }
    fn selected_circles(&self) -> Vec<Circle> {
        self.sel
            .iter()
            .filter_map(|i| if let Item::C(c) = i { Some(*c) } else { None })
            .collect()
    }

    fn add(&mut self, c: Constraint) {
        self.snap();
        let idx = self.data.sk.add_constraint(c);
        let before = self.data.sk.clone();
        self.solve();
        let failed = matches!(self.data.sk.solve(), Status::Failed { .. });
        let redundant = !failed && self.diag.redundant.contains(&idx);
        if !failed && !redundant && before.is_dimension(idx) {
            self.type_next = Some(idx);
        }
        if (failed || redundant) && before.is_dimension(idx) {
            // a dimension the sketch already holds (or cannot hold too): kept as a reference,
            // measured where the sketch is
            self.data.sk = before;
            self.data.sk.set_reference(idx, true);
            self.solve();
            self.status = tr(
                "The sketch already holds this: added as a reference dimension (measured, driving nothing)",
            )
            .into();
        } else if failed {
            self.data.sk = before;
            self.data.sk.remove_constraint(idx);
            self.solve();
            self.status = tr("Constraint conflicts with existing ones and was not added").into();
        }
    }

    fn line_ends(&self, l: Line) -> (Pt, Pt) {
        self.data.sk.line_points(l)
    }

    fn apply(&mut self, kind: &str) {
        let (pts, lines, circles) = (
            self.selected_points(),
            self.selected_lines(),
            self.selected_circles(),
        );
        let sk = &self.data.sk;
        let dist = |a: Pt, b: Pt| {
            let (p, q) = (sk.point(a), sk.point(b));
            (p[0] - q[0]).hypot(p[1] - q[1])
        };
        let arcs = self.selected_arcs();
        // a spline and a line or an arc: how the spline meets it at the end they share
        let splines: Vec<SplineId> = self
            .sel
            .iter()
            .filter_map(|i| match i {
                Item::S(s) => Some(*s),
                _ => None,
            })
            .collect();
        if let ([s], true) = (
            splines.as_slice(),
            matches!(kind, "tangent" | "g2" | "free-end"),
        ) {
            let other = match (
                pts.as_slice(),
                lines.as_slice(),
                circles.as_slice(),
                arcs.as_slice(),
            ) {
                ([], [l], [], []) => Some(Geo::Line(*l)),
                ([], [], [], [a]) => Some(Geo::Arc(*a)),
                _ => None,
            };
            match (kind, other) {
                ("free-end", None) if pts.is_empty() && lines.is_empty() && arcs.is_empty() => {
                    self.snap();
                    for end in 0..2 {
                        self.data.sk.set_spline_end(*s, end, SplineEnd::Free);
                    }
                    self.status = tr("Both ends of the spline free").into();
                }
                (_, Some(g)) => self.spline_meet(*s, g, kind),
                _ => {
                    self.status =
                        tr("Select a spline and the line or arc at one of its ends").into()
                }
            }
            return;
        }
        let arc_constraint = match (
            kind,
            pts.is_empty(),
            lines.as_slice(),
            circles.is_empty(),
            arcs.as_slice(),
        ) {
            ("dimension", true, [], true, [a]) => {
                Some(Constraint::ArcRadius(*a, sk.arc_radius(*a)))
            }
            ("tangent", true, [l], true, [a]) => Some(Constraint::TangentArcLine(*l, *a)),
            ("arc-length", true, [], true, [a]) => {
                Some(Constraint::ArcLength(*a, arc_length(sk, *a)))
            }
            _ => None,
        };
        if let Some(c) = arc_constraint {
            self.add(c);
            return;
        }
        let c: Option<Constraint> =
            match (kind, pts.as_slice(), lines.as_slice(), circles.as_slice()) {
                ("horizontal", [a, b], [], []) => Some(Constraint::Horizontal(*a, *b)),
                ("horizontal", [], [l], []) => {
                    let (a, b) = self.line_ends(*l);
                    Some(Constraint::Horizontal(a, b))
                }
                ("vertical", [a, b], [], []) => Some(Constraint::Vertical(*a, *b)),
                ("vertical", [], [l], []) => {
                    let (a, b) = self.line_ends(*l);
                    Some(Constraint::Vertical(a, b))
                }
                ("coincident", [a, b], [], []) => Some(Constraint::Coincident(*a, *b)),
                ("fixed", [a], [], []) => Some(Constraint::Fixed(*a, sk.point(*a))),
                ("parallel", [], [a, b], []) => Some(Constraint::Parallel(*a, *b)),
                ("perpendicular", [], [a, b], []) => Some(Constraint::Perpendicular(*a, *b)),
                ("equal", [], [a, b], []) => Some(Constraint::EqualLength(*a, *b)),
                ("equal", [], [], [a, b]) => Some(Constraint::EqualRadius(*a, *b)),
                ("tangent", [], [l], [c]) => Some(Constraint::Tangent(*l, *c)),
                ("on-line", [p], [l], []) => Some(Constraint::PointOnLine(*p, *l)),
                ("midpoint", [p], [l], []) => Some(Constraint::Midpoint(*p, *l)),
                ("concentric", [], [], [a, b]) => Some(Constraint::Concentric(*a, *b)),
                ("collinear", [], [a, b], []) => Some(Constraint::Collinear(*a, *b)),
                // touching from inside when one centre is inside the other circle
                ("tangent", [], [], [a, b]) => {
                    let (p, q) = (sk.point(sk.center(*a)), sk.point(sk.center(*b)));
                    let d = (p[0] - q[0]).hypot(p[1] - q[1]);
                    let inner = d < sk.radius(*a).max(sk.radius(*b));
                    Some(Constraint::TangentCircles(*a, *b, inner))
                }
                // a point and a line: its distance, on the side it is on
                ("dimension", [p], [l], []) => {
                    let (a, b) = self.line_ends(*l);
                    let (a, b, q) = (sk.point(a), sk.point(b), sk.point(*p));
                    let d = [b[0] - a[0], b[1] - a[1]];
                    let len = d[0].hypot(d[1]).max(1e-12);
                    let signed = (d[0] * (q[1] - a[1]) - d[1] * (q[0] - a[0])) / len;
                    Some(Constraint::PointLineDistance(*p, *l, signed))
                }
                ("dimension", [a, b], [], []) => Some(Constraint::Distance(*a, *b, dist(*a, *b))),
                ("dimension", [], [l], []) => {
                    let (a, b) = self.line_ends(*l);
                    Some(Constraint::Distance(a, b, dist(a, b)))
                }
                ("dimension", [], [], [c]) => Some(Constraint::Radius(*c, sk.radius(*c))),
                ("dimension", [], [l1, l2], []) => {
                    let (d1, d2) = (self.line_dir(*l1), self.line_dir(*l2));
                    Some(Constraint::Angle(
                        *l1,
                        *l2,
                        (d1[0] * d2[1] - d1[1] * d2[0]).atan2(d1[0] * d2[0] + d1[1] * d2[1]),
                    ))
                }
                _ => None,
            };
        match c {
            Some(c) => self.add(c),
            None => self.status = tf!("Select the right entities for “{}”", kind),
        }
    }

    /// Spline `s` made to meet `g` (a line or an arc) at the end nearest it: tangentially
    /// (`kind` "tangent"), with the same curvature too ("g2"), or freely ("free-end"); the two
    /// ends made one point first if they are not.
    fn spline_meet(&mut self, s: SplineId, g: Geo, kind: &str) {
        let sk = &self.data.sk;
        let sp = sk.spline_points(s);
        let (first, last) = (sp[0], sp[sp.len() - 1]);
        let ends: Vec<Pt> = match g {
            Geo::Line(l) => {
                let (a, b) = sk.line_points(l);
                vec![a, b]
            }
            Geo::Arc(a) => {
                let (_, s0, e0) = sk.arc_points(a);
                vec![s0, e0]
            }
            _ => return,
        };
        let dist = |a: Pt, b: Pt| {
            let (p, q) = (sk.point(a), sk.point(b));
            (p[0] - q[0]).hypot(p[1] - q[1])
        };
        let Some((end, mine, theirs)) = [(0, first), (1, last)]
            .into_iter()
            .flat_map(|(e, p)| ends.iter().map(move |q| (e, p, *q)))
            .min_by(|a, b| dist(a.1, a.2).total_cmp(&dist(b.1, b.2)))
        else {
            return;
        };
        if mine != theirs && dist(mine, theirs) > 1e-9 {
            let joined = self.data.sk.constraints().iter().any(|c| {
                matches!(c, Constraint::Coincident(a, b) if (*a, *b) == (mine, theirs) || (*a, *b) == (theirs, mine))
            });
            if !joined {
                self.add(Constraint::Coincident(mine, theirs));
            }
        }
        self.snap();
        let cond = match kind {
            "g2" => SplineEnd::Curvature(g),
            "tangent" => SplineEnd::Tangent(g),
            _ => SplineEnd::Free,
        };
        self.data.sk.set_spline_end(s, end, cond);
        self.solve();
        self.status = match cond {
            SplineEnd::Curvature(_) => {
                tr("The spline meets it with the same tangent and curvature (G2)")
            }
            SplineEnd::Tangent(_) => tr("The spline meets it tangentially (G1)"),
            SplineEnd::Free => tr("The spline's end is free"),
        }
        .into();
    }

    fn line_dir(&self, l: Line) -> [f64; 2] {
        let (a, b) = self.data.sk.line_points(l);
        let (p, q) = (self.data.sk.point(a), self.data.sk.point(b));
        [q[0] - p[0], q[1] - p[1]]
    }

    // ---------- drawing + input ----------
    /// The points inside splines so full of them, at this zoom, that they would hide the
    /// curve: neither drawn nor picked.
    fn crowded(&self) -> std::collections::HashSet<Pt> {
        let sk = &self.data.sk;
        let mut all = std::collections::HashSet::new();
        for i in 0..sk.num_splines() {
            let through = sk.spline_points(SplineId(i));
            let long: f64 = through
                .windows(2)
                .map(|w| (sk.point(w[0]), sk.point(w[1])))
                .map(|(a, b)| (a[0] - b[0]).hypot(a[1] - b[1]))
                .sum();
            if through.len() > 2 && long * self.scale < 12.0 * (through.len() - 1) as f64 {
                all.extend(&through[1..through.len() - 1]);
            }
        }
        all
    }

    pub fn canvas(&mut self, ui: &mut egui::Ui) -> Outcome {
        ui.spacing_mut().item_spacing.y = 0.0;
        self.tool_strip(ui);
        self.shortcuts(ui);
        let (resp, painter) = ui.allocate_painter(ui.available_size(), Sense::click_and_drag());
        let rect = resp.rect;
        let pal = crate::ui::palette(ui.ctx());
        painter.rect_filled(rect, 0.0, pal.canvas);
        let grid = pal.border.gamma_multiply(0.75);

        // navigation
        if resp.dragged_by(PointerButton::Middle) || resp.dragged_by(PointerButton::Secondary) {
            let d = resp.drag_delta();
            self.center[0] -= d.x as f64 / self.scale;
            self.center[1] += d.y as f64 / self.scale;
        }
        if let Some(m) = crate::puck::step(ui.ctx()) {
            let high = rect.height() as f64 / self.scale;
            self.center[0] -= m.slide[0] * high;
            self.center[1] -= m.slide[1] * high;
            self.scale = (self.scale * m.slide[2].exp()).clamp(1e-4, 5000.0);
        }
        if resp.hovered() {
            let scroll = ui.input(|i| i.smooth_scroll_delta.y);
            if scroll != 0.0 {
                let cursor = resp.hover_pos().map(|p| self.to_world(rect, p));
                self.scale = (self.scale * (scroll as f64 * 0.002).exp()).clamp(1e-4, 5000.0);
                if let (Some(c), Some(p)) = (cursor, resp.hover_pos()) {
                    let after = self.to_world(rect, p);
                    self.center[0] += c[0] - after[0];
                    self.center[1] += c[1] - after[1];
                }
            }
        }

        self.picture_draw(ui.ctx(), &painter, rect);

        // grid
        let step = {
            let raw = 40.0 / self.scale;
            let p = 10f64.powf(raw.log10().floor());
            [1.0, 2.0, 5.0, 10.0]
                .iter()
                .map(|m| m * p)
                .find(|&s| s >= raw)
                .unwrap_or(10.0 * p)
        };
        let (lo, hi) = (
            self.to_world(rect, rect.left_bottom()),
            self.to_world(rect, rect.right_top()),
        );
        let mut x = (lo[0] / step).floor() * step;
        while x <= hi[0] {
            let (a, b) = (
                self.to_screen(rect, [x, lo[1]]),
                self.to_screen(rect, [x, hi[1]]),
            );
            painter.line_segment(
                [a, b],
                Stroke::new(
                    if x.abs() < step * 1e-6 {
                        1.5_f32
                    } else {
                        0.5_f32
                    },
                    if x.abs() < step * 1e-6 {
                        Color32::from_rgb(160, 70, 70)
                    } else {
                        grid
                    },
                ),
            );
            x += step;
        }
        let mut y = (lo[1] / step).floor() * step;
        while y <= hi[1] {
            let (a, b) = (
                self.to_screen(rect, [lo[0], y]),
                self.to_screen(rect, [hi[0], y]),
            );
            painter.line_segment(
                [a, b],
                Stroke::new(
                    if y.abs() < step * 1e-6 {
                        1.5_f32
                    } else {
                        0.5_f32
                    },
                    if y.abs() < step * 1e-6 {
                        Color32::from_rgb(80, 140, 70)
                    } else {
                        grid
                    },
                ),
            );
            y += step;
        }

        self.draw_behind(&painter, rect, pal.text_dim);

        let cursor_w = resp.hover_pos().map(|p| self.to_world(rect, p));
        let aim = cursor_w.map(|w| self.aimed(w));
        let snapped = aim.map(|(w, _)| w);

        // input
        for (k, _) in crate::keys::pressed(ui.ctx()) {
            match crate::app::undoes(k).filter(|_| !crate::keys::waiting()) {
                Some(true) => self.undo_step(),
                Some(false) => self.redo_step(),
                None => {}
            }
        }
        let shift = ui.input(|i| i.modifiers.shift || i.modifiers.command);
        let asks = self.asks_for_picture();
        if resp.drag_started_by(PointerButton::Primary) && self.tool == Tool::Select && !asks {
            if let Some(Item::P(p)) = cursor_w.and_then(|w| self.hit(w)) {
                self.snap();
                self.dragging = Some(p);
            } else if cursor_w.is_some_and(|w| self.hit(w).is_none()) {
                self.boxed = cursor_w;
            }
        }
        if let Some(a) = self.boxed {
            if resp.drag_stopped() {
                self.boxed = None;
                if let Some(b) = cursor_w {
                    self.pick_box(a, b, shift);
                }
            }
        }
        if let (Some(p), true) = (self.dragging, resp.dragged_by(PointerButton::Primary)) {
            if let Some(w) = cursor_w {
                let st = self.data.sk.drag(p, w);
                if !st.is_solved() {
                    self.status = tr("Cannot move: constrained").into();
                }
            }
        }
        if resp.drag_stopped() && self.dragging.take().is_some() {
            self.solve();
        }
        if resp.clicked_by(PointerButton::Primary) {
            if let Some(w) = cursor_w {
                if asks {
                    self.picture_click(w);
                } else {
                    self.draw_click(w, shift);
                }
            }
        }
        // a spline ends with a right click or Enter; Escape drops what is drawing
        if resp.clicked_by(PointerButton::Secondary)
            || (matches!(self.pending, Pending::Spline)
                && ui.input(|i| i.key_pressed(egui::Key::Enter)))
        {
            self.finish_spline();
            self.pending = Pending::None;
        }
        let typing = ui.ctx().egui_wants_keyboard_input();
        if !typing && ui.input(|i| i.key_pressed(egui::Key::Escape)) {
            // first what is being drawn, then the tool, then what is picked
            if asks {
                self.picture_escape();
            } else if !matches!(self.pending, Pending::None) {
                self.spline_pts.clear();
                self.pending = Pending::None;
            } else if self.tool != Tool::Select {
                self.tool = Tool::Select;
            } else {
                self.sel.clear();
                self.picked_sign = None;
            }
        }
        if !typing && ui.input(|i| i.key_pressed(egui::Key::Delete)) {
            if !self.sel.is_empty() {
                self.delete_selection();
            } else if let Some(i) = self.picked_sign.take() {
                if i < self.data.sk.constraints().len() {
                    self.snap();
                    self.data.sk.remove_constraint(i);
                    self.solve();
                }
            }
        }

        // entities: in the text's colour where the constraints hold every point of them, in the
        // accent colour where they can still move
        if self.diag_key != self.diag_key() {
            self.refresh_diagnosis();
        }
        let held_col = pal.text;
        let loose_col = pal.accent;
        let loose = |p: Pt| self.diag.free_points.contains(&p);
        let sel_col = Color32::from_rgb(255, 160, 40);
        // a sweep path along model edges seen in the plane: the profile goes round its start
        if matches!(self.op, SketchOp::Sweep { .. }) && self.data.edge_path.len() >= 2 {
            let col = Color32::from_rgb(90, 200, 170);
            let pts: Vec<Pos2> = self
                .data
                .edge_path
                .iter()
                .map(|p| self.to_screen(rect, [p[0], p[1]]))
                .collect();
            painter.add(egui::Shape::line(pts.clone(), Stroke::new(1.0_f32, col)));
            painter.circle_stroke(pts[0], 5.0, Stroke::new(1.5_f32, col));
            painter.text(
                pts[0] + Vec2::new(8.0, -8.0),
                egui::Align2::LEFT_BOTTOM,
                tr("path start"),
                egui::FontId::proportional(12.0),
                col,
            );
        }
        let is_sel = |it: Item| self.sel.contains(&it);
        let sk = &self.data.sk;
        // construction geometry: thin, dashed, muted
        let cons_col = pal.text_dim;
        let draw = |pts: Vec<Pos2>, cons: bool, sel: bool, held: bool| {
            let col = if sel {
                sel_col
            } else if cons {
                cons_col
            } else if held {
                held_col
            } else {
                loose_col
            };
            if cons {
                painter.extend(egui::Shape::dashed_line(
                    &pts,
                    Stroke::new(1.2_f32, col),
                    7.0,
                    4.0,
                ));
            } else {
                painter.add(egui::Shape::line(pts, Stroke::new(2.0_f32, col)));
            }
        };
        for i in 0..sk.num_lines() {
            let l = Line(i);
            let (a, b) = sk.line_points(l);
            draw(
                vec![
                    self.to_screen(rect, sk.point(a)),
                    self.to_screen(rect, sk.point(b)),
                ],
                sk.is_construction(Geo::Line(l)),
                is_sel(Item::L(l)),
                !loose(a) && !loose(b),
            );
        }
        for i in 0..sk.num_circles() {
            let c = Circle(i);
            let (o, r) = (sk.point(sk.center(c)), sk.radius(c).abs());
            let pts: Vec<Pos2> = (0..=96)
                .map(|k| {
                    let t = 2.0 * PI * k as f64 / 96.0;
                    self.to_screen(rect, [o[0] + r * t.cos(), o[1] + r * t.sin()])
                })
                .collect();
            let held = !loose(sk.center(c)) && !self.diag.free_radii.contains(&c);
            draw(
                pts,
                sk.is_construction(Geo::Circle(c)),
                is_sel(Item::C(c)),
                held,
            );
        }
        for i in 0..sk.num_arcs() {
            let a = ArcId(i);
            let (c, s0, e0) = sk.arc_points(a);
            let (o, ps, pe) = (sk.point(c), sk.point(s0), sk.point(e0));
            let r = sk.arc_radius(a);
            let a0 = (ps[1] - o[1]).atan2(ps[0] - o[0]);
            let sweep = ((pe[1] - o[1]).atan2(pe[0] - o[0]) - a0).rem_euclid(2.0 * PI);
            let pts: Vec<Pos2> = (0..=48)
                .map(|k| {
                    let t = a0 + sweep * k as f64 / 48.0;
                    self.to_screen(rect, [o[0] + r * t.cos(), o[1] + r * t.sin()])
                })
                .collect();
            let held = !loose(c) && !loose(s0) && !loose(e0);
            draw(
                pts,
                sk.is_construction(Geo::Arc(a)),
                is_sel(Item::A(a)),
                held,
            );
        }
        for i in 0..sk.num_splines() {
            let sp = SplineId(i);
            if self.combs {
                // the comb's longest tooth a fifth of the spline's size
                let pl = crate::sketch::spline_polyline(sk, sp, 24);
                let (lo, hi) = pl.iter().fold(([f64::MAX; 2], [f64::MIN; 2]), |(l, h), p| {
                    (
                        [l[0].min(p[0]), l[1].min(p[1])],
                        [h[0].max(p[0]), h[1].max(p[1])],
                    )
                });
                let size = (hi[0] - lo[0]).hypot(hi[1] - lo[1]);
                let raw = crate::sketch::curvature_comb(sk, sp, 16, 1.0);
                let most = raw
                    .iter()
                    .map(|(p, t)| (t[0] - p[0]).hypot(t[1] - p[1]))
                    .fold(0.0, f64::max);
                if most > 1e-12 {
                    let k = 0.2 * size / most;
                    let comb_col = egui::Color32::from_rgb(230, 120, 220);
                    let tips: Vec<Pos2> = raw
                        .iter()
                        .map(|(p, t)| {
                            let tip = [p[0] + (t[0] - p[0]) * k, p[1] + (t[1] - p[1]) * k];
                            let (a, b) = (self.to_screen(rect, *p), self.to_screen(rect, tip));
                            painter.line_segment([a, b], egui::Stroke::new(0.6, comb_col));
                            b
                        })
                        .collect();
                    painter.add(egui::Shape::line(tips, egui::Stroke::new(1.0, comb_col)));
                }
            }
            // a mark at each end made to meet a curve: G1 or G2
            for end in 0..2 {
                let label = match sk.spline_end(sp, end) {
                    SplineEnd::Tangent(_) => "G1",
                    SplineEnd::Curvature(_) => "G2",
                    SplineEnd::Free => continue,
                };
                let ps = sk.spline_points(sp);
                let at = self.to_screen(
                    rect,
                    sk.point(if end == 0 { ps[0] } else { ps[ps.len() - 1] }),
                );
                painter.text(
                    at + egui::vec2(6.0, -6.0),
                    egui::Align2::LEFT_BOTTOM,
                    label,
                    egui::FontId::proportional(11.0),
                    egui::Color32::from_rgb(230, 120, 220),
                );
            }
            let pts: Vec<Pos2> = crate::sketch::spline_polyline(sk, sp, 24)
                .into_iter()
                .map(|w| self.to_screen(rect, w))
                .collect();
            let held = sk.spline_points(sp).iter().all(|p| !loose(*p));
            draw(
                pts,
                sk.is_construction(Geo::Spline(sp)),
                is_sel(Item::S(sp)),
                held,
            );
        }
        for i in 0..sk.num_ellipses() {
            let e = EllipseId(i);
            let pts: Vec<Pos2> = (0..=96)
                .map(|k| {
                    let t = 2.0 * PI * k as f64 / 96.0;
                    self.to_screen(rect, crate::sketch::ellipse_at(sk, e, t).0)
                })
                .collect();
            let held = !self.diag.free_ellipses.contains(&e);
            draw(
                pts,
                sk.is_construction(Geo::Ellipse(e)),
                is_sel(Item::E(e)),
                held,
            );
        }
        let crowded = self.crowded();
        for i in 0..sk.num_points() {
            let p = Pt(i);
            if crowded.contains(&p) && !is_sel(Item::P(p)) {
                continue;
            }
            let col = if is_sel(Item::P(p)) {
                sel_col
            } else if loose(p) {
                loose_col
            } else {
                held_col
            };
            painter.rect_filled(
                Rect::from_center_size(self.to_screen(rect, sk.point(p)), Vec2::splat(6.0)),
                1.0,
                col,
            );
        }
        self.draw_shift(&painter, rect);
        let sk = &self.data.sk;
        // preview of the element being drawn
        if let (Some(s), true) = (snapped, !matches!(self.pending, Pending::None)) {
            let stroke = Stroke::new(1.5_f32, pal.text.gamma_multiply(0.6));
            match self.pending {
                Pending::Line(p) => {
                    painter.line_segment(
                        [self.to_screen(rect, sk.point(p)), self.to_screen(rect, s)],
                        stroke,
                    );
                }
                Pending::Rect(a) => {
                    painter.rect_stroke(
                        Rect::from_two_pos(self.to_screen(rect, a), self.to_screen(rect, s)),
                        0.0,
                        stroke,
                        egui::StrokeKind::Middle,
                    );
                }
                Pending::Circle(c) => {
                    let o = sk.point(c);
                    painter.circle_stroke(
                        self.to_screen(rect, o),
                        (((s[0] - o[0]).hypot(s[1] - o[1])) * self.scale) as f32,
                        stroke,
                    );
                }
                Pending::ArcCenter(c) => {
                    let o = sk.point(c);
                    painter
                        .line_segment([self.to_screen(rect, o), self.to_screen(rect, s)], stroke);
                }
                Pending::ArcStart(c, st) => {
                    let (o, ps) = (sk.point(c), sk.point(st));
                    let r = (ps[0] - o[0]).hypot(ps[1] - o[1]);
                    let a0 = (ps[1] - o[1]).atan2(ps[0] - o[0]);
                    let sweep = ((s[1] - o[1]).atan2(s[0] - o[0]) - a0).rem_euclid(2.0 * PI);
                    let pts: Vec<Pos2> = (0..=48)
                        .map(|k| {
                            let t = a0 + sweep * k as f64 / 48.0;
                            self.to_screen(rect, [o[0] + r * t.cos(), o[1] + r * t.sin()])
                        })
                        .collect();
                    painter.add(egui::Shape::line(pts, stroke));
                }
                Pending::SlotA(a) => {
                    painter
                        .line_segment([self.to_screen(rect, a), self.to_screen(rect, s)], stroke);
                }
                Pending::SlotB(a, b) => {
                    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
                    let l = dx.hypot(dy);
                    let h = ((s[0] - a[0]) * -dy + (s[1] - a[1]) * dx).abs() / l;
                    let mut pts = Vec::new();
                    let ang = dy.atan2(dx);
                    for k in 0..=24 {
                        let t = ang - PI / 2.0 + PI * k as f64 / 24.0;
                        pts.push(self.to_screen(rect, [b[0] + h * t.cos(), b[1] + h * t.sin()]));
                    }
                    for k in 0..=24 {
                        let t = ang + PI / 2.0 + PI * k as f64 / 24.0;
                        pts.push(self.to_screen(rect, [a[0] + h * t.cos(), a[1] + h * t.sin()]));
                    }
                    pts.push(pts[0]);
                    painter.add(egui::Shape::line(pts, stroke));
                }
                Pending::Polygon(c) => {
                    let o = sk.point(c);
                    let r = (s[0] - o[0]).hypot(s[1] - o[1]);
                    let a0 = (s[1] - o[1]).atan2(s[0] - o[0]);
                    let n = self.sides.max(3) as usize;
                    let pts: Vec<Pos2> = (0..=n)
                        .map(|i| {
                            let a = a0 + 2.0 * PI * i as f64 / n as f64;
                            self.to_screen(rect, [o[0] + r * a.cos(), o[1] + r * a.sin()])
                        })
                        .collect();
                    painter.add(egui::Shape::line(pts, stroke));
                }
                Pending::Spline => {
                    let mut pts: Vec<Pos2> = self
                        .spline_pts
                        .iter()
                        .map(|(_, w)| self.to_screen(rect, *w))
                        .collect();
                    pts.push(self.to_screen(rect, s));
                    for p in &pts {
                        painter.circle_stroke(*p, 3.0, stroke);
                    }
                    painter.add(egui::Shape::line(pts, stroke));
                }
                Pending::EllipseCenter(c) => {
                    painter.line_segment(
                        [self.to_screen(rect, sk.point(c)), self.to_screen(rect, s)],
                        stroke,
                    );
                }
                Pending::EllipseMajor(c, m) => {
                    let (o, q) = (sk.point(c), sk.point(m));
                    let u = [q[0] - o[0], q[1] - o[1]];
                    let a = u[0].hypot(u[1]).max(1e-300);
                    let b = ((s[0] - o[0]) * u[1] - (s[1] - o[1]) * u[0]).abs() / a;
                    let (ux, uy) = (u[0] / a, u[1] / a);
                    let pts: Vec<Pos2> = (0..=96)
                        .map(|k| {
                            let t = 2.0 * PI * k as f64 / 96.0;
                            let (ct, st) = (t.cos(), t.sin());
                            self.to_screen(
                                rect,
                                [
                                    o[0] + a * ct * ux - b * st * uy,
                                    o[1] + a * ct * uy + b * st * ux,
                                ],
                            )
                        })
                        .collect();
                    painter.add(egui::Shape::line(pts, stroke));
                }
                Pending::Arc3A(a) | Pending::Circle3A(_, Some(a)) => {
                    painter.line_segment(
                        [self.to_screen(rect, sk.point(a)), self.to_screen(rect, s)],
                        stroke,
                    );
                }
                Pending::Circle3A(q, None) => {
                    painter
                        .line_segment([self.to_screen(rect, q), self.to_screen(rect, s)], stroke);
                }
                Pending::Arc3B(..) | Pending::Circle3B(..) | Pending::TangentFrom(..) => {
                    // the circle or arc the next click makes
                    let (pts, whole) = match self.pending {
                        Pending::Arc3B(a, b) => ([sk.point(a), s, sk.point(b)], false),
                        Pending::Circle3B([q1, q2]) => {
                            let at = |q: ([f64; 2], Option<Pt>)| q.1.map_or(q.0, |p| sk.point(p));
                            ([at(q1), at(q2), s], true)
                        }
                        Pending::TangentFrom(l, at) => {
                            let (a, b) = sk.line_points(l);
                            let other = if a == at { b } else { a };
                            let (p, q) = (sk.point(at), sk.point(other));
                            let len = (p[0] - q[0]).hypot(p[1] - q[1]).max(1e-12);
                            let t = [(p[0] - q[0]) / len, (p[1] - q[1]) / len];
                            let n = [-t[1], t[0]];
                            let ch = [s[0] - p[0], s[1] - p[1]];
                            let across = ch[0] * n[0] + ch[1] * n[1];
                            if across.abs() < 1e-9 {
                                ([p, p, p], false)
                            } else {
                                let r = (ch[0] * ch[0] + ch[1] * ch[1]) / (2.0 * across);
                                let o = [p[0] + n[0] * r, p[1] + n[1] * r];
                                // the arc's middle: halfway round from p to s
                                let a0 = (p[1] - o[1]).atan2(p[0] - o[0]);
                                let a1 = (s[1] - o[1]).atan2(s[0] - o[0]);
                                let mut d = a1 - a0;
                                if across > 0.0 {
                                    d = d.rem_euclid(2.0 * PI);
                                } else {
                                    d = -(-d).rem_euclid(2.0 * PI);
                                }
                                let m = a0 + 0.5 * d;
                                (
                                    [p, [o[0] + r.abs() * m.cos(), o[1] + r.abs() * m.sin()], s],
                                    false,
                                )
                            }
                        }
                        _ => unreachable!(),
                    };
                    if let Some((o, r)) = crate::sketch::circle_through(pts[0], pts[1], pts[2]) {
                        let ang = |p: [f64; 2]| (p[1] - o[1]).atan2(p[0] - o[0]);
                        let (a0, am, a1) = (ang(pts[0]), ang(pts[1]), ang(pts[2]));
                        let ccw = (am - a0).rem_euclid(2.0 * PI) < (a1 - a0).rem_euclid(2.0 * PI);
                        let sweep = if whole {
                            2.0 * PI
                        } else if ccw {
                            (a1 - a0).rem_euclid(2.0 * PI)
                        } else {
                            -(a0 - a1).rem_euclid(2.0 * PI)
                        };
                        let line: Vec<Pos2> = (0..=64)
                            .map(|k| {
                                let t = a0 + sweep * k as f64 / 64.0;
                                self.to_screen(rect, [o[0] + r * t.cos(), o[1] + r * t.sin()])
                            })
                            .collect();
                        painter.add(egui::Shape::line(line, stroke));
                    }
                }
                Pending::None => {}
            }
        }
        // the sign of a line about to be snapped level or upright, and of the origin caught
        if let (Some((w, l)), true) = (aim, resp.hovered()) {
            let at = self.to_screen(rect, w);
            if let Some(l) = l {
                let icon = match l {
                    marks::Level::Horizontal => crate::ui::icons::Icon::SkHorizontal,
                    marks::Level::Vertical => crate::ui::icons::Icon::SkVertical,
                };
                let r = Rect::from_center_size(at + Vec2::new(18.0, 18.0), Vec2::splat(15.0));
                crate::ui::icons::paint(&painter, r, icon, pal.accent);
            } else if self.tool != Tool::Select && Some(w) != cursor_w {
                painter.circle_stroke(at, 7.0, Stroke::new(1.5_f32, pal.accent));
            }
        }
        // the box picking curves: whole ones to the right, all it touches (dashed) to the left
        if let (Some(a), Some(b)) = (self.boxed, cursor_w) {
            let r = Rect::from_two_pos(self.to_screen(rect, a), self.to_screen(rect, b));
            painter.rect_filled(r, 0.0, pal.accent_soft);
            let line = Stroke::new(1.0_f32, pal.accent);
            if b[0] < a[0] {
                let c = [
                    r.left_top(),
                    r.right_top(),
                    r.right_bottom(),
                    r.left_bottom(),
                    r.left_top(),
                ];
                painter.extend(egui::Shape::dashed_line(&c, line, 5.0, 4.0));
            } else {
                painter.rect_stroke(r, 0.0, line, egui::StrokeKind::Inside);
            }
        }
        self.draw_marks(ui, &painter, rect);
        self.picture_marks(&painter, rect, cursor_w);
        self.status_card(&painter, rect, cursor_w);
        std::mem::replace(&mut self.asked, Outcome::Continue)
    }

    /// How far the sketch is held, and where the pointer is, in the canvas's lower corners.
    fn status_card(&self, painter: &egui::Painter, rect: Rect, cursor: Option<[f64; 2]>) {
        let pal = crate::ui::palette(painter.ctx());
        if !self.status.is_empty() && self.data.sk.num_points() > 0 {
            // (in either language)
            let bad = self.status.contains("conflict") || self.status.contains("çeliş");
            let held = self.diag.dof == 0 && self.diag.redundant.is_empty();
            let dot = if bad {
                pal.danger
            } else if held {
                Color32::from_rgb(72, 187, 120)
            } else {
                pal.accent
            };
            let galley = painter.layout(
                crate::i18n::tr_said(&self.status),
                egui::FontId::proportional(12.5),
                if bad { pal.danger } else { pal.text },
                rect.width() * 0.6,
            );
            let size = galley.size() + Vec2::new(32.0, 12.0);
            let r = Rect::from_min_size(rect.left_bottom() + Vec2::new(12.0, -12.0 - size.y), size);
            painter.rect(
                r,
                7.0,
                pal.panel,
                Stroke::new(1.0_f32, pal.border),
                egui::StrokeKind::Inside,
            );
            painter.circle_filled(r.left_center() + Vec2::new(13.0, 0.0), 4.0, dot);
            painter.galley(r.min + Vec2::new(24.0, 6.0), galley, pal.text);
        }
        if let Some(w) = cursor {
            painter.text(
                rect.right_bottom() + Vec2::new(-12.0, -12.0),
                egui::Align2::RIGHT_BOTTOM,
                format!(
                    "X {}   Y {}",
                    crate::units::place(w[0]),
                    crate::units::place(w[1])
                ),
                egui::FontId::monospace(11.5),
                pal.text_dim,
            );
        }
    }

    fn click(&mut self, w: [f64; 2], multi: bool) {
        match self.tool {
            Tool::Select => match self.hit(w) {
                Some(it) => {
                    if multi {
                        if let Some(i) = self.sel.iter().position(|x| *x == it) {
                            self.sel.remove(i);
                        } else {
                            self.sel.push(it);
                        }
                    } else {
                        self.sel = vec![it];
                    }
                }
                None if !multi => self.sel.clear(),
                None => {}
            },
            Tool::Line => match self.pending {
                Pending::Line(a) => {
                    let existing = self.nearest_point(w, 9.0);
                    let b = self.point_or_new(w);
                    if a != b {
                        self.snap();
                        self.data.sk.add_line(a, b);
                    }
                    self.pending = if existing.is_some() {
                        Pending::None
                    } else {
                        Pending::Line(b)
                    };
                    self.solve();
                }
                _ => self.pending = Pending::Line(self.point_or_new(w)),
            },
            Tool::Rect => match self.pending {
                Pending::Rect(a) => {
                    if (a[0] - w[0]).abs() > 1e-9 && (a[1] - w[1]).abs() > 1e-9 {
                        self.snap();
                        // (a corner clicked on a point of the sketch is that point)
                        let (first, last) = (self.point_or_new(a), self.point_or_new(w));
                        let sk = &mut self.data.sk;
                        let p = [
                            first,
                            sk.add_point(w[0], a[1]),
                            last,
                            sk.add_point(a[0], w[1]),
                        ];
                        for i in 0..4 {
                            sk.add_line(p[i], p[(i + 1) % 4]);
                        }
                        sk.add_constraint(Constraint::Horizontal(p[0], p[1]));
                        sk.add_constraint(Constraint::Vertical(p[1], p[2]));
                        sk.add_constraint(Constraint::Horizontal(p[2], p[3]));
                        sk.add_constraint(Constraint::Vertical(p[3], p[0]));
                    }
                    self.pending = Pending::None;
                    self.solve();
                }
                _ => self.pending = Pending::Rect(w),
            },
            Tool::Arc3 => match self.pending {
                Pending::Arc3A(a) => {
                    let b = self.point_or_new(w);
                    if b != a {
                        self.pending = Pending::Arc3B(a, b);
                    }
                }
                Pending::Arc3B(a, b) => {
                    self.snap();
                    match crate::sketch::add_arc3(&mut self.data.sk, a, b, w) {
                        Ok(_) => self.solve(),
                        Err(e) => self.status = e,
                    }
                    self.pending = Pending::None;
                }
                _ => self.pending = Pending::Arc3A(self.point_or_new(w)),
            },
            Tool::Circle3 => {
                let here = (w, self.nearest_point(w, 9.0));
                let at = |q: ([f64; 2], Option<Pt>), sk: &nurbix_solver::Sketch| match q.1 {
                    Some(p) => sk.point(p),
                    None => q.0,
                };
                match self.pending {
                    Pending::Circle3A(a, pa) => self.pending = Pending::Circle3B([(a, pa), here]),
                    Pending::Circle3B([q1, q2]) => {
                        let sk = &self.data.sk;
                        let pts = [at(q1, sk), at(q2, sk), at(here, sk)];
                        match crate::sketch::circle_through(pts[0], pts[1], pts[2]) {
                            Some((o, r)) => {
                                self.snap();
                                let sk = &mut self.data.sk;
                                let c = sk.add_point(o[0], o[1]);
                                let circle = sk.add_circle(c, r);
                                // the points clicked on stay on it
                                for q in [q1, q2, here] {
                                    if let Some(p) = q.1 {
                                        sk.add_constraint(Constraint::PointOnCircle(p, circle));
                                    }
                                }
                                self.solve();
                            }
                            None => self.status = tr("The three points are in a line").into(),
                        }
                        self.pending = Pending::None;
                    }
                    _ => self.pending = Pending::Circle3A(here.0, here.1),
                }
            }
            Tool::TangentArc => match self.pending {
                Pending::TangentFrom(l, at) => {
                    let end = self.nearest_point(w, 9.0);
                    self.snap();
                    match crate::sketch::add_tangent_arc(&mut self.data.sk, l, at, w, end) {
                        Ok(_) => self.solve(),
                        Err(e) => self.status = e,
                    }
                    self.pending = Pending::None;
                }
                _ => {
                    let start = self.nearest_point(w, 9.0).and_then(|p| {
                        let lines: Vec<Line> = (0..self.data.sk.num_lines())
                            .map(Line)
                            .filter(|&l| {
                                let (a, b) = self.data.sk.line_points(l);
                                a == p || b == p
                            })
                            .collect();
                        (lines.len() == 1).then(|| (lines[0], p))
                    });
                    match start {
                        Some((l, p)) => self.pending = Pending::TangentFrom(l, p),
                        None => {
                            self.status =
                                tr("Tangent arc: click the free end of a line first").into()
                        }
                    }
                }
            },
            Tool::Extend => match self.hit_curve(w) {
                Some(Item::L(l)) => {
                    self.snap();
                    match crate::sketch::extend_line(&mut self.data.sk, l, w) {
                        Ok(()) => self.solve(),
                        Err(e) => self.status = e,
                    }
                }
                _ => self.status = tr("Extend: click a line near the end to extend").into(),
            },
            Tool::Split => {
                let item = match self.hit_curve(w) {
                    Some(Item::L(l)) => Some(crate::sketch::SplitItem::Line(l)),
                    Some(Item::A(a)) => Some(crate::sketch::SplitItem::Arc(a)),
                    _ => None,
                };
                match item {
                    Some(it) => {
                        self.snap();
                        match crate::sketch::split_curve(&mut self.data.sk, it, w) {
                            Ok(()) => self.solve(),
                            Err(e) => self.status = e,
                        }
                    }
                    None => {
                        self.status = tr("Split: click a line or an arc where to cut it").into()
                    }
                }
            }
            Tool::Trim => match self.hit(w) {
                Some(Item::L(l)) => {
                    self.snap();
                    match crate::sketch::trim_line(&mut self.data.sk, l, w) {
                        Ok(()) => {
                            self.sel.clear();
                            self.solve();
                        }
                        Err(e) => self.status = e,
                    }
                }
                _ => self.status = tr("Trim: click a line that is crossed by another curve").into(),
            },
            Tool::Slot => match self.pending {
                Pending::SlotA(a) => {
                    if (a[0] - w[0]).hypot(a[1] - w[1]) > 1e-9 {
                        self.pending = Pending::SlotB(a, w);
                    }
                }
                Pending::SlotB(a, b) => {
                    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
                    let l = dx.hypot(dy);
                    let h = ((w[0] - a[0]) * -dy + (w[1] - a[1]) * dx).abs() / l;
                    self.snap();
                    match crate::sketch::add_slot(&mut self.data.sk, a, b, h.max(1e-6)) {
                        Ok(()) => self.solve(),
                        Err(e) => self.status = e,
                    }
                    self.pending = Pending::None;
                }
                _ => self.pending = Pending::SlotA(w),
            },
            Tool::Polygon => match self.pending {
                Pending::Polygon(c) => {
                    let o = self.data.sk.point(c);
                    let r = (w[0] - o[0]).hypot(w[1] - o[1]);
                    if r > 1e-9 {
                        self.snap();
                        let a0 = (w[1] - o[1]).atan2(w[0] - o[0]);
                        let n = self.sides.max(3) as usize;
                        let sk = &mut self.data.sk;
                        let verts: Vec<Pt> = (0..n)
                            .map(|i| {
                                let a = a0 + 2.0 * PI * i as f64 / n as f64;
                                sk.add_point(o[0] + r * a.cos(), o[1] + r * a.sin())
                            })
                            .collect();
                        let lines: Vec<Line> = (0..n)
                            .map(|i| sk.add_line(verts[i], verts[(i + 1) % n]))
                            .collect();
                        for v in &verts {
                            sk.add_constraint(Constraint::Distance(c, *v, r));
                        }
                        for l in &lines[1..] {
                            sk.add_constraint(Constraint::EqualLength(lines[0], *l));
                        }
                    }
                    self.pending = Pending::None;
                    self.solve();
                }
                _ => self.pending = Pending::Polygon(self.point_or_new(w)),
            },
            Tool::Arc => match self.pending {
                Pending::ArcCenter(c) => {
                    let st = self.point_or_new(w);
                    self.pending = if st == c {
                        Pending::ArcCenter(c)
                    } else {
                        Pending::ArcStart(c, st)
                    };
                }
                Pending::ArcStart(c, st) => {
                    let (o, ps) = (self.data.sk.point(c), self.data.sk.point(st));
                    let r = (ps[0] - o[0]).hypot(ps[1] - o[1]);
                    let ang = (w[1] - o[1]).atan2(w[0] - o[0]);
                    // the end point sits on the circle in the direction of the click
                    let e = self
                        .data
                        .sk
                        .add_point(o[0] + r * ang.cos(), o[1] + r * ang.sin());
                    self.snap();
                    self.data.sk.add_arc(c, st, e);
                    self.pending = Pending::None;
                    self.solve();
                }
                _ => self.pending = Pending::ArcCenter(self.point_or_new(w)),
            },
            Tool::Spline => {
                let near = self.nearest_point(w, 9.0);
                let at = near.map_or(w, |p| self.data.sk.point(p));
                let tol = 9.0 / self.scale;
                let close = |q: [f64; 2]| (q[0] - at[0]).hypot(q[1] - at[1]) <= tol;
                // the last point again ends it; the first again closes and ends it
                if self.spline_pts.last().is_some_and(|l| close(l.1)) {
                    self.finish_spline();
                } else if self.spline_pts.len() >= 3 && close(self.spline_pts[0].1) {
                    let first = self.spline_pts[0];
                    self.spline_pts.push(first);
                    self.finish_spline();
                } else {
                    self.spline_pts.push((near, at));
                    self.pending = Pending::Spline;
                }
            }
            Tool::Text => self.place_text(w),
            Tool::Ellipse => match self.pending {
                Pending::EllipseCenter(c) => {
                    let o = self.data.sk.point(c);
                    if (w[0] - o[0]).hypot(w[1] - o[1]) > 1e-9 {
                        let m = self.data.sk.add_point(w[0], w[1]);
                        self.pending = Pending::EllipseMajor(c, m);
                    }
                }
                Pending::EllipseMajor(c, m) => {
                    let (o, q) = (self.data.sk.point(c), self.data.sk.point(m));
                    let u = [q[0] - o[0], q[1] - o[1]];
                    let a = u[0].hypot(u[1]).max(1e-300);
                    // the minor semi-axis: how far the click is from the major axis
                    let b = ((w[0] - o[0]) * u[1] - (w[1] - o[1]) * u[0]).abs() / a;
                    if b > 1e-9 {
                        self.snap();
                        self.data.sk.add_ellipse(c, m, b);
                        self.solve();
                    }
                    self.pending = Pending::None;
                }
                _ => self.pending = Pending::EllipseCenter(self.point_or_new(w)),
            },
            Tool::Circle => match self.pending {
                Pending::Circle(c) => {
                    let o = self.data.sk.point(c);
                    let r = (w[0] - o[0]).hypot(w[1] - o[1]);
                    if r > 1e-9 {
                        self.snap();
                        self.data.sk.add_circle(c, r);
                    }
                    self.pending = Pending::None;
                    self.solve();
                }
                _ => self.pending = Pending::Circle(self.point_or_new(w)),
            },
        }
    }

    /// The Text tool's text placed with its baseline starting at `w`.
    fn place_text(&mut self, w: [f64; 2]) {
        let Some(font) = crate::text::fonts().get(self.text_font) else {
            return;
        };
        let made = crate::text::font_data(font).and_then(|data| {
            crate::text::outlines(&data, font.index, &self.text, self.text_height, w)
        });
        match made {
            Ok(contours) if !contours.is_empty() => {
                self.snap();
                let tol = (self.text_height * 1e-6).max(1e-9);
                let (lines, splines) =
                    crate::text::add_to_sketch(&mut self.data.sk, &contours, tol);
                self.solve();
                self.status = tf!("Text: {} lines, {} splines", lines, splines);
            }
            Ok(_) => self.status = tr("Nothing to draw in this text").into(),
            Err(e) => self.status = tf!("Text failed: {}", e),
        }
    }

    /// Ends the spline being drawn: two points or more make one.
    fn finish_spline(&mut self) {
        let picks = std::mem::take(&mut self.spline_pts);
        if picks.len() < 2 {
            return;
        }
        self.snap();
        let mut made: Vec<([f64; 2], Pt)> = Vec::new();
        let mut pts = Vec::with_capacity(picks.len());
        for (near, at) in picks {
            let p = match near {
                Some(p) => p,
                None => match made.iter().find(|(w, _)| *w == at) {
                    Some(&(_, p)) => p,
                    None => {
                        let p = self.data.sk.add_point(at[0], at[1]);
                        made.push((at, p));
                        p
                    }
                },
            };
            if pts.last() != Some(&p) {
                pts.push(p);
            }
        }
        if pts.len() >= 2 {
            self.data.sk.add_spline(pts);
            self.solve();
        }
        self.pending = Pending::None;
    }

    /// The selected lines, arcs and circles.
    fn selected_curves(&self) -> (Vec<Line>, Vec<ArcId>, Vec<Circle>) {
        let c = self.selected_all();
        (c.lines, c.arcs, c.circles)
    }

    /// Every selected curve.
    fn selected_all(&self) -> crate::sketch::Curves {
        let mut c = crate::sketch::Curves::default();
        for it in &self.sel {
            match it {
                Item::L(l) => c.lines.push(*l),
                Item::A(a) => c.arcs.push(*a),
                Item::C(k) => c.circles.push(*k),
                Item::S(sp) => c.splines.push(*sp),
                Item::E(e) => c.ellipses.push(*e),
                Item::P(_) => {}
            }
        }
        c
    }

    /// Mirrors the selection across the last line selected.
    fn mirror_selection(&mut self) {
        let Some(axis) = self.sel.iter().rev().find_map(|it| match it {
            Item::L(l) => Some(*l),
            _ => None,
        }) else {
            self.status = tr("Mirror: select what to mirror, then the mirror line last").into();
            return;
        };
        let picked = self.selected_all();
        let before = self.data.sk.clone();
        match crate::sketch::mirror_entities(&mut self.data.sk, &picked, axis) {
            Ok(n) => {
                self.undo.push((before, self.data.picture.clone()));
                self.redo.clear();
                self.sel.clear();
                self.solve();
                self.status = tf!("Mirror: {} entities", n);
            }
            Err(e) => {
                self.data.sk = before;
                self.status = tf!("Mirror: {}", e);
            }
        }
    }

    /// Repeats the selection along a line (by the step) or round a point (over the angle).
    fn pattern_selection(&mut self, circular: bool) {
        let picked = self.selected_all();
        let n = self.pat_count as usize;
        let [dx, dy] = self.pat_step;
        let centre = self
            .sel
            .iter()
            .rev()
            .find_map(|it| match it {
                Item::P(p) => Some(self.data.sk.point(*p)),
                _ => None,
            })
            .unwrap_or([0.0, 0.0]);
        let sweep = self.pat_angle.to_radians();
        // a whole turn spaces the instances evenly round it; less spans the angle
        let step = if (self.pat_angle.abs() - 360.0).abs() < 1e-9 {
            sweep / n as f64
        } else {
            sweep / (n.max(2) - 1) as f64
        };
        let place = move |q: [f64; 2], k: usize| {
            if circular {
                let t = step * k as f64;
                let (x, y) = (q[0] - centre[0], q[1] - centre[1]);
                [
                    centre[0] + x * t.cos() - y * t.sin(),
                    centre[1] + x * t.sin() + y * t.cos(),
                ]
            } else {
                [q[0] + dx * k as f64, q[1] + dy * k as f64]
            }
        };
        let before = self.data.sk.clone();
        match crate::sketch::pattern_entities(&mut self.data.sk, &picked, n, &place) {
            Ok(m) => {
                self.undo.push((before, self.data.picture.clone()));
                self.redo.clear();
                self.sel.clear();
                self.status = tf!("Pattern: {} entities in {} instances", m, n);
            }
            Err(e) => {
                self.data.sk = before;
                self.status = tf!("Pattern: {}", e);
            }
        }
    }

    /// Offsets the selected lines, arcs and circles by the Offset distance.
    pub fn offset_selection(&mut self) {
        let (lines, arcs, circles) = self.selected_curves();
        if lines.is_empty() && arcs.is_empty() && circles.is_empty() {
            self.status = tr("Select lines, arcs or circles to offset").into();
            return;
        }
        let before = self.data.sk.clone();
        match crate::sketch::offset_entities(
            &mut self.data.sk,
            &lines,
            &arcs,
            &circles,
            self.offset,
        ) {
            Ok(n) => {
                self.undo.push((before, self.data.picture.clone()));
                self.redo.clear();
                self.sel.clear();
                self.status = tf!("Offset: {} entities", n);
            }
            Err(e) => {
                self.data.sk = before;
                self.status = tf!("Offset: {}", e);
            }
        }
    }

    /// Selects every line, arc and circle (as a demo would before an offset), with the Offset
    /// distance `d`.
    pub fn select_curves(&mut self, d: f64) {
        let sk = &self.data.sk;
        self.sel = (0..sk.num_lines())
            .map(|i| Item::L(Line(i)))
            .chain((0..sk.num_arcs()).map(|i| Item::A(ArcId(i))))
            .chain((0..sk.num_circles()).map(|i| Item::C(Circle(i))))
            .collect();
        self.offset = d;
    }

    /// Brings the model edges given with the sketch (`reference`) into it.
    pub fn use_reference(&mut self) {
        self.undo
            .push((self.data.sk.clone(), self.data.picture.clone()));
        self.redo.clear();
        let refs = std::mem::take(&mut self.reference);
        let n = refs.len();
        for (pts, closed) in refs {
            if closed {
                crate::sectionio::add_loops(&mut self.data.sk, &[pts]);
            } else {
                crate::sectionio::add_polyline(&mut self.data.sk, &pts);
            }
        }
        self.fit();
        self.status = tf!("{} model edge outlines brought into the sketch", n);
    }

    /// Turns the selected lines, circles and arcs into construction geometry, or back when all
    /// of them already are.
    fn toggle_construction(&mut self) {
        let geos: Vec<Geo> = self
            .sel
            .iter()
            .filter_map(|it| match it {
                Item::L(l) => Some(Geo::Line(*l)),
                Item::C(c) => Some(Geo::Circle(*c)),
                Item::A(a) => Some(Geo::Arc(*a)),
                Item::S(sp) => Some(Geo::Spline(*sp)),
                Item::E(e) => Some(Geo::Ellipse(*e)),
                Item::P(_) => None,
            })
            .collect();
        if geos.is_empty() {
            self.status = tr("Select lines, circles or arcs first").into();
            return;
        }
        let on = !geos.iter().all(|g| self.data.sk.is_construction(*g));
        self.undo
            .push((self.data.sk.clone(), self.data.picture.clone()));
        self.redo.clear();
        for g in geos {
            self.data.sk.set_construction(g, on);
        }
        self.status = if on {
            tr("Construction geometry: left out of profiles").into()
        } else {
            tr("Back to normal geometry").into()
        };
    }

    fn delete_selection(&mut self) {
        self.snap();
        // rebuild the sketch without the selected entities (and constraints that reference them)
        let old = self.data.sk.clone();
        let mut sk = nurbix_solver::Sketch::new();
        let n = old.num_points();
        let mut keep_p = vec![true; n];
        let sel = std::mem::take(&mut self.sel);
        let (mut drop_l, mut drop_c) =
            (vec![false; old.num_lines()], vec![false; old.num_circles()]);
        let mut drop_a = vec![false; old.num_arcs()];
        let mut drop_s = vec![false; old.num_splines()];
        let mut drop_e = vec![false; old.num_ellipses()];
        for it in &sel {
            match it {
                Item::P(p) => keep_p[p.0] = false,
                Item::L(l) => drop_l[l.0] = true,
                Item::C(c) => drop_c[c.0] = true,
                Item::A(a) => drop_a[a.0] = true,
                Item::S(sp) => drop_s[sp.0] = true,
                Item::E(e) => drop_e[e.0] = true,
            }
        }
        for l in 0..old.num_lines() {
            let (a, b) = old.line_points(Line(l));
            if !keep_p[a.0] || !keep_p[b.0] {
                drop_l[l] = true;
            }
        }
        for c in 0..old.num_circles() {
            if !keep_p[old.center(Circle(c)).0] {
                drop_c[c] = true;
            }
        }
        let pmap: Vec<Option<Pt>> = (0..n)
            .map(|i| {
                keep_p[i].then(|| {
                    let p = old.point(Pt(i));
                    sk.add_point(p[0], p[1])
                })
            })
            .collect();
        let mut lmap = vec![None; old.num_lines()];
        for l in 0..old.num_lines() {
            if !drop_l[l] {
                let (a, b) = old.line_points(Line(l));
                if let (Some(a), Some(b)) = (pmap[a.0], pmap[b.0]) {
                    lmap[l] = Some(sk.add_line(a, b));
                }
            }
        }
        let mut cmap = vec![None; old.num_circles()];
        for c in 0..old.num_circles() {
            if !drop_c[c] {
                if let Some(ctr) = pmap[old.center(Circle(c)).0] {
                    cmap[c] = Some(sk.add_circle(ctr, old.radius(Circle(c))));
                }
            }
        }
        let mut amap = vec![None; old.num_arcs()];
        for a in 0..old.num_arcs() {
            let (c, s0, e0) = old.arc_points(ArcId(a));
            if !drop_a[a] {
                if let (Some(c), Some(s0), Some(e0)) = (pmap[c.0], pmap[s0.0], pmap[e0.0]) {
                    amap[a] = Some(sk.add_arc(c, s0, e0));
                }
            }
        }
        // splines with every point kept, ellipses with their centre and axis end
        for k in 0..old.num_splines() {
            let sp = SplineId(k);
            let pts: Option<Vec<Pt>> = old.spline_points(sp).iter().map(|p| pmap[p.0]).collect();
            if let (false, Some(pts)) = (drop_s[k], pts) {
                let new = sk.add_spline(pts);
                if old.is_construction(Geo::Spline(sp)) {
                    sk.set_construction(Geo::Spline(new), true);
                }
                // how its ends meet lines and arcs that are kept
                for end in 0..2 {
                    let kept = |g: Geo| match g {
                        Geo::Line(l) => lmap[l.0].map(Geo::Line),
                        Geo::Arc(a) => amap[a.0].map(Geo::Arc),
                        _ => None,
                    };
                    let cond = match old.spline_end(sp, end) {
                        SplineEnd::Tangent(g) => kept(g).map(SplineEnd::Tangent),
                        SplineEnd::Curvature(g) => kept(g).map(SplineEnd::Curvature),
                        SplineEnd::Free => None,
                    };
                    if let Some(c) = cond {
                        sk.set_spline_end(new, end, c);
                    }
                }
            }
        }
        for k in 0..old.num_ellipses() {
            let e = EllipseId(k);
            let (c, m, b) = old.ellipse(e);
            if let (false, Some(c), Some(m)) = (drop_e[k], pmap[c.0], pmap[m.0]) {
                let new = sk.add_ellipse(c, m, b);
                if old.is_construction(Geo::Ellipse(e)) {
                    sk.set_construction(Geo::Ellipse(new), true);
                }
            }
        }
        // construction geometry stays construction
        for (l, m) in lmap.iter().enumerate() {
            if let Some(m) = m {
                if old.is_construction(Geo::Line(Line(l))) {
                    sk.set_construction(Geo::Line(*m), true);
                }
            }
        }
        for (c, m) in cmap.iter().enumerate() {
            if let Some(m) = m {
                if old.is_construction(Geo::Circle(Circle(c))) {
                    sk.set_construction(Geo::Circle(*m), true);
                }
            }
        }
        for (a, m) in amap.iter().enumerate() {
            if let Some(m) = m {
                if old.is_construction(Geo::Arc(ArcId(a))) {
                    sk.set_construction(Geo::Arc(*m), true);
                }
            }
        }
        let ma = |a: ArcId| amap[a.0];
        let (mp, ml, mc) = (
            |p: Pt| pmap[p.0],
            |l: Line| lmap[l.0],
            |c: Circle| cmap[c.0],
        );
        for con in old.constraints() {
            use Constraint as K;
            let mapped = match *con {
                K::ArcRadius(a, v) => ma(a).map(|a| K::ArcRadius(a, v)),
                K::TangentArcLine(l, a) => ml(l).zip(ma(a)).map(|(l, a)| K::TangentArcLine(l, a)),
                K::Coincident(a, b) => mp(a).zip(mp(b)).map(|(a, b)| K::Coincident(a, b)),
                K::Horizontal(a, b) => mp(a).zip(mp(b)).map(|(a, b)| K::Horizontal(a, b)),
                K::Vertical(a, b) => mp(a).zip(mp(b)).map(|(a, b)| K::Vertical(a, b)),
                K::Distance(a, b, d) => mp(a).zip(mp(b)).map(|(a, b)| K::Distance(a, b, d)),
                K::HorizontalDistance(a, b, d) => mp(a)
                    .zip(mp(b))
                    .map(|(a, b)| K::HorizontalDistance(a, b, d)),
                K::VerticalDistance(a, b, d) => {
                    mp(a).zip(mp(b)).map(|(a, b)| K::VerticalDistance(a, b, d))
                }
                K::Fixed(a, t) => mp(a).map(|a| K::Fixed(a, t)),
                K::PointOnLine(p, l) => mp(p).zip(ml(l)).map(|(p, l)| K::PointOnLine(p, l)),
                K::PointOnCircle(p, c) => mp(p).zip(mc(c)).map(|(p, c)| K::PointOnCircle(p, c)),
                K::Midpoint(p, l) => mp(p).zip(ml(l)).map(|(p, l)| K::Midpoint(p, l)),
                K::Parallel(a, b) => ml(a).zip(ml(b)).map(|(a, b)| K::Parallel(a, b)),
                K::Perpendicular(a, b) => ml(a).zip(ml(b)).map(|(a, b)| K::Perpendicular(a, b)),
                K::EqualLength(a, b) => ml(a).zip(ml(b)).map(|(a, b)| K::EqualLength(a, b)),
                K::Radius(c, v) => mc(c).map(|c| K::Radius(c, v)),
                K::EqualRadius(a, b) => mc(a).zip(mc(b)).map(|(a, b)| K::EqualRadius(a, b)),
                K::Angle(a, b, t) => ml(a).zip(ml(b)).map(|(a, b)| K::Angle(a, b, t)),
                K::Tangent(l, c) => ml(l).zip(mc(c)).map(|(l, c)| K::Tangent(l, c)),
                K::Symmetric(p, q, l) => mp(p)
                    .zip(mp(q))
                    .zip(ml(l))
                    .map(|((p, q), l)| K::Symmetric(p, q, l)),
                K::Concentric(a, b) => mc(a).zip(mc(b)).map(|(a, b)| K::Concentric(a, b)),
                K::Collinear(a, b) => ml(a).zip(ml(b)).map(|(a, b)| K::Collinear(a, b)),
                K::TangentCircles(a, b, inner) => mc(a)
                    .zip(mc(b))
                    .map(|(a, b)| K::TangentCircles(a, b, inner)),
                K::PointLineDistance(p, l, d) => {
                    mp(p).zip(ml(l)).map(|(p, l)| K::PointLineDistance(p, l, d))
                }
                K::ArcLength(a, v) => ma(a).map(|a| K::ArcLength(a, v)),
            };
            if let Some(m) = mapped {
                sk.add_constraint(m);
            }
        }
        self.data.sk = sk;
        self.solve();
    }

    /// `(value, unit suffix, anchor position)` for dimensional constraints.
    fn dimension_label(&self, c: &Constraint) -> Option<(f64, &'static str, [f64; 2])> {
        let sk = &self.data.sk;
        let mid = |a: Pt, b: Pt| {
            let (p, q) = (sk.point(a), sk.point(b));
            [(p[0] + q[0]) / 2.0, (p[1] + q[1]) / 2.0]
        };
        match *c {
            Constraint::Distance(a, b, d)
            | Constraint::HorizontalDistance(a, b, d)
            | Constraint::VerticalDistance(a, b, d) => Some((d, "", mid(a, b))),
            Constraint::Radius(c, v) => Some((v, " R", sk.point(sk.center(c)))),
            Constraint::ArcRadius(a, v) => Some((v, " R", sk.point(sk.arc_points(a).0))),
            Constraint::Angle(l, _, t) => {
                let (a, _) = sk.line_points(l);
                Some((t * 180.0 / PI, "°", sk.point(a)))
            }
            Constraint::PointLineDistance(p, _, d) => Some((d.abs(), "", sk.point(p))),
            Constraint::ArcLength(a, v) => {
                let (c, st, en) = sk.arc_points(a);
                let (o, p, q) = (sk.point(c), sk.point(st), sk.point(en));
                // in the middle of the arc
                let (t0, mut t1) = (
                    (p[1] - o[1]).atan2(p[0] - o[0]),
                    (q[1] - o[1]).atan2(q[0] - o[0]),
                );
                while t1 <= t0 {
                    t1 += 2.0 * PI;
                }
                let (t, r) = (0.5 * (t0 + t1), (p[0] - o[0]).hypot(p[1] - o[1]));
                Some((v, " L", [o[0] + r * t.cos(), o[1] + r * t.sin()]))
            }
            _ => None,
        }
    }

    /// The dimensions' expressions with parameter `old` named `new` (Edit ▸ Parameters).
    pub fn rename_parameter(&mut self, old: &str, new: &str) {
        for i in 0..self.data.sk.constraints().len() {
            let renamed = self
                .data
                .sk
                .expr(i)
                .map(|e| crate::expr::rename(e, old, new))
                .filter(|r| Some(r.as_str()) != self.data.sk.expr(i));
            if let Some(r) = renamed {
                self.data.sk.set_expr(i, Some(r));
            }
        }
    }

    /// Side panel: constraint list with editable dimensions.
    fn constraints_ui(&mut self, ui: &mut egui::Ui) {
        let mut remove = None;
        let mut changed = false;
        let pre = self.data.sk.clone();
        if !ui.input(|i| i.pointer.any_down()) {
            self.coalescing = false;
            if self.diag_stale {
                self.solve();
            }
        }
        let n = self.data.sk.constraints().len();
        // what the solver found: conflicting in red, redundant in amber
        let (conflicting, redundant) = (self.diag.conflicting.clone(), self.diag.redundant.clone());
        if !redundant.is_empty()
            && ui
                .button(tf!("Remove {} redundant constraint(s)", redundant.len()))
                .on_hover_text(tr(
                    "They add nothing: the sketch stays as it is without them",
                ))
                .clicked()
        {
            self.remove_redundant();
            return;
        }
        egui::ScrollArea::vertical().show(ui, |ui| {
            for i in 0..n {
                let c = self.data.sk.constraints()[i];
                ui.horizontal(|ui| {
                    let name = format!("#{} {}", i + 1, tr(&describe(&c)));
                    if conflicting.contains(&i) {
                        ui.colored_label(Color32::from_rgb(230, 90, 80), name).on_hover_text(tr(
                            "Conflicts: without it the others solve, and it does not hold there",
                        ));
                    } else if redundant.contains(&i) {
                        ui.colored_label(Color32::from_rgb(235, 175, 70), name)
                            .on_hover_text(tr("Redundant: the others already hold it"));
                    } else {
                        ui.label(name);
                    }
                    // a dimension an expression drives, or a reference, is not typed or dragged
                    let reference = self.data.sk.is_reference(i);
                    let free = self.data.sk.expr(i).is_none() && !reference;
                    let edited = match c {
                        Constraint::Distance(a, b, mut d) => ui
                            .add_enabled(free, crate::units::len(&mut d).speed(0.05))
                            .changed()
                            .then_some(Constraint::Distance(a, b, d)),
                        Constraint::HorizontalDistance(a, b, mut d) => ui
                            .add_enabled(free, crate::units::len(&mut d).speed(0.05))
                            .changed()
                            .then_some(Constraint::HorizontalDistance(a, b, d)),
                        Constraint::VerticalDistance(a, b, mut d) => ui
                            .add_enabled(free, crate::units::len(&mut d).speed(0.05))
                            .changed()
                            .then_some(Constraint::VerticalDistance(a, b, d)),
                        Constraint::ArcRadius(k, mut r) => ui
                            .add_enabled(free, crate::units::len(&mut r).speed(0.05).range(1e-6..=1e9))
                            .changed()
                            .then_some(Constraint::ArcRadius(k, r)),
                        Constraint::Radius(k, mut r) => ui
                            .add_enabled(free, crate::units::len(&mut r).speed(0.05).range(1e-6..=1e9))
                            .changed()
                            .then_some(Constraint::Radius(k, r)),
                        Constraint::Angle(a, b, t) => {
                            let mut deg = t * 180.0 / PI;
                            ui.add_enabled(free, egui::DragValue::new(&mut deg).speed(0.5).suffix("°"))
                                .changed()
                                .then_some(Constraint::Angle(a, b, deg * PI / 180.0))
                        }
                        // the distance is shown and typed without its sign (the side it keeps)
                        Constraint::PointLineDistance(p, l, d) => {
                            let mut v = d.abs();
                            ui.add_enabled(free, crate::units::len(&mut v).speed(0.05).range(0.0..=1e9))
                                .changed()
                                .then_some(Constraint::PointLineDistance(p, l, if d < 0.0 { -v } else { v }))
                        }
                        Constraint::ArcLength(k, mut v) => ui
                            .add_enabled(free, crate::units::len(&mut v).speed(0.05).range(1e-6..=1e9))
                            .changed()
                            .then_some(Constraint::ArcLength(k, v)),
                        _ => None,
                    };
                    if let Some(e) = edited {
                        self.data.sk.set_constraint(i, e);
                        changed = true;
                    }
                    // a dimension may follow an expression of the parameters
                    let dimension = matches!(
                        c,
                        Constraint::Distance(..)
                            | Constraint::HorizontalDistance(..)
                            | Constraint::VerticalDistance(..)
                            | Constraint::ArcRadius(..)
                            | Constraint::Radius(..)
                            | Constraint::Angle(..)
                            | Constraint::PointLineDistance(..)
                            | Constraint::ArcLength(..)
                    );
                    if dimension {
                        // a reference: measured, in brackets, driving nothing
                        let mut on = reference;
                        if ui
                            .toggle_value(&mut on, "ref")
                            .on_hover_text(tr(
                                "Reference dimension: measured from the sketch, drives nothing",
                            ))
                            .changed()
                            && self.data.sk.set_reference(i, on)
                        {
                            changed = true;
                        }
                    }
                    if dimension && !reference {
                        let mut text = self.data.sk.expr(i).unwrap_or("").to_string();
                        let r = ui
                            .add(
                                egui::TextEdit::singleline(&mut text)
                                    .hint_text(tr("= expr"))
                                    .desired_width(70.0),
                            )
                            .on_hover_text(tr("drive this dimension by an expression of the parameters (Edit > Parameters)"));
                        if r.changed() {
                            let t = text.trim().to_string();
                            self.data.sk.set_expr(i, (!t.is_empty()).then_some(t));
                            changed = true;
                        }
                        if let Some(e) = self.data.sk.expr(i).map(str::to_string) {
                            match crate::expr::eval(&e, &self.params) {
                                Ok(v) => {
                                    let before = self.data.sk.constraints()[i];
                                    self.data.sk.set_value(i, v);
                                    changed |= self.data.sk.constraints()[i] != before;
                                }
                                Err(why) => {
                                    ui.colored_label(Color32::LIGHT_RED, "!")
                                        .on_hover_text(crate::i18n::tr_said(&why));
                                }
                            }
                        }
                    }
                    if ui.small_button("×").clicked() {
                        remove = Some(i);
                    }
                });
            }
        });
        if let Some(i) = remove {
            self.data.sk.remove_constraint(i);
            changed = true;
        }
        if changed {
            if !self.coalescing {
                self.undo.push((pre, self.data.picture.clone()));
                self.redo.clear();
                self.coalescing = true;
            }
            self.solve();
        }
    }
}

/// The length of arc `a` along it (counter-clockwise from its start to its end).
fn arc_length(sk: &nurbix_solver::Sketch, a: ArcId) -> f64 {
    let (c, st, en) = sk.arc_points(a);
    let (o, p, q) = (sk.point(c), sk.point(st), sk.point(en));
    let sweep =
        ((q[1] - o[1]).atan2(q[0] - o[0]) - (p[1] - o[1]).atan2(p[0] - o[0])).rem_euclid(2.0 * PI);
    (p[0] - o[0]).hypot(p[1] - o[1]) * sweep
}

fn describe(c: &Constraint) -> String {
    match c {
        Constraint::Coincident(..) => "Coincident".into(),
        Constraint::Horizontal(..) => "Horizontal".into(),
        Constraint::Vertical(..) => "Vertical".into(),
        Constraint::Distance(..) => "Distance".into(),
        Constraint::HorizontalDistance(..) => "Horiz. distance".into(),
        Constraint::VerticalDistance(..) => "Vert. distance".into(),
        Constraint::Fixed(..) => "Fixed".into(),
        Constraint::PointOnLine(..) => "Point on line".into(),
        Constraint::PointOnCircle(..) => "Point on circle".into(),
        Constraint::Midpoint(..) => "Midpoint".into(),
        Constraint::Parallel(..) => "Parallel".into(),
        Constraint::Perpendicular(..) => "Perpendicular".into(),
        Constraint::EqualLength(..) => "Equal length".into(),
        Constraint::Radius(..) => "Radius".into(),
        Constraint::EqualRadius(..) => "Equal radius".into(),
        Constraint::Angle(..) => "Angle".into(),
        Constraint::Tangent(..) => "Tangent".into(),
        Constraint::Symmetric(..) => "Symmetric".into(),
        Constraint::Concentric(..) => "Concentric".into(),
        Constraint::ArcRadius(..) => "Arc radius".into(),
        Constraint::TangentArcLine(..) => "Tangent (arc)".into(),
        Constraint::Collinear(..) => "Collinear".into(),
        Constraint::TangentCircles(..) => "Tangent (circles)".into(),
        Constraint::PointLineDistance(..) => "Point–line distance".into(),
        Constraint::ArcLength(..) => "Arc length".into(),
    }
}

/// A choice of the standard weldment sections; true when it changed.
pub fn section_combo(ui: &mut egui::Ui, id: &str, section: &mut usize) -> bool {
    let before = *section;
    egui::ComboBox::from_id_salt(id)
        .selected_text(crate::sketch::SECTIONS.get(*section).map_or("?", |s| s.0))
        .show_ui(ui, |ui| {
            for (i, (name, _)) in crate::sketch::SECTIONS.iter().enumerate() {
                ui.selectable_value(section, i, *name);
            }
        });
    *section != before
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sketch::{profiles, SketchPlane};

    #[test]
    fn a_sketch_of_one_circle_opens_with_the_circle_in_view() {
        let mut d = SketchData::new(crate::sketch::SketchPlane::Xy);
        let c = d.sk.add_point(30.0, -20.0);
        d.sk.add_circle(c, 25.0);
        let s = SketchSession::new(d, None, SketchOp::Extrude { depth: 1.0 });
        assert_eq!(s.center, [30.0, -20.0]);
        assert!((s.scale - 8.0).abs() < 1e-9, "{}", s.scale);
    }

    #[test]
    fn text_placed_with_the_text_tool_extrudes_into_letters() {
        let data = SketchData::new(SketchPlane::Xy);
        let mut s = SketchSession::new(data, None, SketchOp::Extrude { depth: 2.0 });
        s.tool = Tool::Text;
        s.text = "Ab".into();
        s.text_height = 10.0;
        s.click([3.0, 4.0], false);
        assert!(s.status.starts_with("Text:"), "{}", s.status);
        // "A" with its hole and "b" with its hole
        let (regions, open) = profiles(&s.data.sk);
        assert_eq!((regions.len(), open), (2, 0));
        assert!(regions.iter().all(|r| r.holes.len() == 1));
        let part = crate::sketch::build_sketch(&s.data, SketchOp::Extrude { depth: 2.0 }).unwrap();
        let (mut m, rep) =
            nurbix_brep::tessellate_part(&part, &nurbix_brep::TessParams::for_part(&part));
        assert_eq!(rep.failed_faces, 0);
        m.weld(1e-6);
        assert!(m.is_watertight());
        let area: f64 = regions.iter().map(|r| r.area()).sum();
        assert!(
            (m.signed_volume() - 2.0 * area).abs() < 2e-3 * 2.0 * area,
            "{} vs {}",
            m.signed_volume(),
            2.0 * area
        );
        // one undo takes the whole text back
        s.undo_step();
        assert_eq!(s.data.sk.num_points(), 0);
    }

    #[test]
    fn a_circle_comes_tangent_to_three_lines_and_through_three_points() {
        let mut data = SketchData::new(SketchPlane::Xy);
        let sk = &mut data.sk;
        let p = [
            sk.add_point(0.0, 0.0),
            sk.add_point(30.0, 0.0),
            sk.add_point(0.0, 40.0),
        ];
        let l: Vec<Line> = (0..3).map(|i| sk.add_line(p[i], p[(i + 1) % 3])).collect();
        let mut s = SketchSession::new(data, None, SketchOp::Extrude { depth: 2.0 });
        s.sel = l.iter().map(|&l| Item::L(l)).collect();
        s.tangent_circle();
        assert_eq!(s.data.sk.num_circles(), 1, "{}", s.status);
        // the circle inside the 3-4-5 triangle: radius (30 + 40 - 50) / 2 = 10 at (10, 10)
        let c = Circle(0);
        let (o, r) = (s.data.sk.point(s.data.sk.center(c)), s.data.sk.radius(c));
        assert!(
            (r.abs() - 10.0).abs() < 1e-6
                && (o[0] - 10.0).abs() < 1e-6
                && (o[1] - 10.0).abs() < 1e-6,
            "{o:?} {r}"
        );
        // a circle through the triangle's corners: on them, held there by constraints
        clicks(
            &mut s,
            Tool::Circle3,
            &[[0.0, 0.0], [30.0, 0.0], [0.0, 40.0]],
        );
        assert_eq!(s.data.sk.num_circles(), 2);
        let k = Circle(1);
        assert!((s.data.sk.radius(k).abs() - 25.0).abs() < 1e-6);
        let on = s
            .data
            .sk
            .constraints()
            .iter()
            .filter(|c| matches!(c, Constraint::PointOnCircle(_, x) if *x == k))
            .count();
        assert_eq!(on, 3);
    }

    #[test]
    fn a_dimension_the_sketch_already_holds_comes_in_as_a_reference() {
        use nurbix_solver::Constraint as K;
        let mut data = SketchData::new(SketchPlane::Xy);
        let sk = &mut data.sk;
        let (a, b) = (sk.add_point(0.0, 0.0), sk.add_point(4.0, 0.0));
        sk.add_line(a, b);
        sk.add_constraint(K::Fixed(a, [0.0, 0.0]));
        sk.add_constraint(K::Horizontal(a, b));
        sk.add_constraint(K::HorizontalDistance(a, b, 4.0));
        let mut s = SketchSession::new(data, None, SketchOp::Extrude { depth: 2.0 });
        s.set_status();
        // the length again: held already, so a reference
        s.add(K::Distance(a, b, 4.0));
        assert!(s.data.sk.is_reference(3), "{}", s.status);
        // a length it cannot have: a reference too, measuring 4, the sketch unchanged
        s.add(K::Distance(a, b, 9.0));
        assert!(s.data.sk.is_reference(4));
        assert!(
            matches!(s.data.sk.constraints()[4], K::Distance(_, _, d) if (d - 4.0).abs() < 1e-9)
        );
        assert_eq!(s.data.sk.point(b), [4.0, 0.0]);
        // a constraint that is no dimension and conflicts is left out
        s.add(K::Vertical(a, b));
        assert_eq!(s.data.sk.constraints().len(), 5);
        assert!(s.diag.redundant.is_empty() && s.diag.conflicting.is_empty());
    }

    #[test]
    fn the_new_constraints_come_from_their_selections() {
        let mut data = SketchData::new(SketchPlane::Xy);
        let sk = &mut data.sk;
        let (a, b, c, d) = (
            sk.add_point(0.0, 0.0),
            sk.add_point(4.0, 0.2),
            sk.add_point(7.0, 0.6),
            sk.add_point(10.0, -0.3),
        );
        let (l1, l2) = (sk.add_line(a, b), sk.add_line(c, d));
        let (o1, o2) = (sk.add_point(0.0, 10.0), sk.add_point(6.0, 10.0));
        let (c1, c2) = (sk.add_circle(o1, 3.0), sk.add_circle(o2, 2.0));
        let p = sk.add_point(2.0, 5.0);
        let (ac, a0, a1) = (
            sk.add_point(20.0, 0.0),
            sk.add_point(23.0, 0.0),
            sk.add_point(20.0, 3.0),
        );
        let arc = sk.add_arc(ac, a0, a1);
        let mut s = SketchSession::new(data, None, SketchOp::Extrude { depth: 5.0 });
        let last = |s: &SketchSession| *s.data.sk.constraints().last().unwrap();
        s.sel = vec![Item::L(l1), Item::L(l2)];
        s.apply("collinear");
        assert_eq!(last(&s), Constraint::Collinear(l1, l2));
        // centres 6 apart, radii 3 and 2: they touch from outside
        s.sel = vec![Item::C(c1), Item::C(c2)];
        s.apply("tangent");
        assert_eq!(last(&s), Constraint::TangentCircles(c1, c2, false));
        // the point is left of the line (after the collinear solve the line is near y = 0)
        s.sel = vec![Item::P(p), Item::L(l1)];
        s.apply("dimension");
        let Constraint::PointLineDistance(q, l, dist) = last(&s) else {
            panic!("{:?}", last(&s))
        };
        assert!((q, l) == (p, l1) && dist > 4.0 && dist < 6.0, "{dist}");
        s.sel = vec![Item::A(arc)];
        s.apply("arc-length");
        let Constraint::ArcLength(k, len) = last(&s) else {
            panic!("{:?}", last(&s))
        };
        assert!(
            k == arc && (len - 1.5 * std::f64::consts::PI).abs() < 1e-9,
            "{len}"
        );
        // their values are dimensions: shown and edited like the others
        assert!(s.dimension_label(&last(&s)).is_some());
        assert!(s.data.sk.set_value(s.data.sk.constraints().len() - 1, 6.0));
    }

    #[test]
    fn a_tangent_chain_follows_smooth_joins_and_stops_at_corners() {
        use nurbix_nurbs::Vec3;
        let v = |x: f64, y: f64| Vec3::new(x, y, 0.0);
        // a line, a quarter arc tangent to it, another line tangent to the arc, then a corner
        let arc: Vec<Vec3> = (0..=8)
            .map(|i| {
                let a = -std::f64::consts::FRAC_PI_2 + std::f64::consts::FRAC_PI_2 * i as f64 / 8.0;
                v(10.0 + 2.0 * a.cos(), 2.0 + 2.0 * a.sin())
            })
            .collect();
        let edges = vec![
            vec![v(0.0, 0.0), v(10.0, 0.0)],
            // stored backwards: the chain must turn it round
            arc.iter().rev().copied().collect(),
            vec![v(12.0, 2.0), v(12.0, 9.0)],
            vec![v(12.0, 9.0), v(5.0, 9.0)],
        ];
        // through corners the outline also takes the last, sharply bent edge
        let outline = edge_chain_order(&edges, 0, 1e-9, true);
        assert_eq!(outline, [(0, false), (1, true), (2, false), (3, false)]);
        let chain = edge_chain_order(&edges, 0, 1e-9, false);
        assert_eq!(chain, [(0, false), (1, true), (2, false)]);
        // picked in the middle, the chain still runs from end to end, the picked way
        assert_eq!(edge_chain_order(&edges, 2, 1e-9, false), chain);
        assert_eq!(
            edge_chain_order(&edges, 1, 1e-9, false),
            [(2, true), (1, false), (0, true)]
        );
    }

    #[test]
    fn picked_edges_are_put_in_the_order_they_join() {
        use nurbix_nurbs::Vec3;
        let v = |x: f64, y: f64| Vec3::new(x, y, 0.0);
        // a square's sides, stored any way round, and a spoke from one corner
        let ends = [
            (v(0.0, 0.0), v(4.0, 0.0)),
            (v(4.0, 4.0), v(4.0, 0.0)),
            (v(4.0, 4.0), v(0.0, 4.0)),
            (v(0.0, 0.0), v(0.0, 4.0)),
            (v(4.0, 4.0), v(9.0, 9.0)),
        ];
        // three sides picked out of order: an open chain, the first picked edge as drawn
        let (order, closed) = order_edges(&ends, &[2, 0, 1], 1e-9).unwrap();
        assert!(!closed);
        assert_eq!(order, [(0, false), (1, true), (2, false)]);
        let (order, closed) = order_edges(&ends, &[0, 2, 1], 1e-9).unwrap();
        assert!(!closed);
        assert_eq!(order, [(0, false), (1, true), (2, false)]);
        // all four close up, starting along the first picked edge
        let (order, closed) = order_edges(&ends, &[1, 3, 0, 2], 1e-9).unwrap();
        assert!(closed);
        assert_eq!(order[0], (1, false));
        assert_eq!(order.len(), 4);
        // a branch or a gap is refused
        assert!(order_edges(&ends, &[0, 1, 2, 4], 1e-9).is_err());
        assert!(order_edges(&ends, &[0, 2], 1e-9).is_err());
    }

    #[test]
    fn an_edge_path_turns_at_sharp_corners_only() {
        use nurbix_brep::{Curve, Edge, Frame, Xform};
        use nurbix_nurbs::Vec3;
        use std::sync::Arc;
        let v = |x: f64, y: f64| Vec3::new(x, y, 0.0);
        let line =
            |a: Vec3, b: Vec3| Arc::new(Edge::new(Curve::Line { o: a, dir: b - a }, a, b, true));
        // a line, a quarter arc tangent to it, then a line at a right angle to the arc's end
        let frame = Frame {
            o: v(10.0, 2.0),
            x: Vec3::new(1.0, 0.0, 0.0),
            y: Vec3::new(0.0, 1.0, 0.0),
            z: Vec3::new(0.0, 0.0, 1.0),
        };
        let arc = Arc::new(Edge::new(
            Curve::Circle { frame, radius: 2.0 },
            v(10.0, 0.0),
            v(12.0, 2.0),
            true,
        ));
        let edges = vec![
            line(v(0.0, 0.0), v(10.0, 0.0)),
            arc,
            line(v(2.0, 2.0), v(12.0, 2.0)),
        ];
        let order = [(0, false), (1, false), (2, true)];
        let path = edge_path(&edges, &order, false, &Xform::IDENTITY, 1e-3);
        // the arc's end turns back along the last line: a sharp corner there, none where the
        // arc leaves the first line
        assert_eq!(path.corners.len(), 1);
        let c = path.corners[0];
        assert!((path.points[c] - v(12.0, 2.0)).length() < 1e-12);
        assert!((path.points[0] - v(0.0, 0.0)).length() < 1e-12);
        assert!((path.points[path.points.len() - 1] - v(2.0, 2.0)).length() < 1e-12);
        // the arc is followed closely, not cut across
        let mid = path.points[1..c]
            .iter()
            .map(|p| ((*p - v(10.0, 2.0)).length() - 2.0).abs())
            .fold(0.0, f64::max);
        assert!(mid < 1e-9, "{mid}");
        // a closed square turns at every corner, its start too
        let sq = [v(0.0, 0.0), v(4.0, 0.0), v(4.0, 4.0), v(0.0, 4.0)];
        let sides: Vec<_> = (0..4).map(|i| line(sq[i], sq[(i + 1) % 4])).collect();
        let order: Vec<_> = (0..4).map(|i| (i, false)).collect();
        let path = edge_path(&sides, &order, true, &Xform::IDENTITY, 1e-3);
        assert_eq!(path.points.len(), 5);
        assert_eq!(path.points[0], path.points[4]);
        assert_eq!(path.corners, [0, 1, 2, 3]);
    }

    fn session() -> SketchSession {
        SketchSession::new(
            SketchData::new(SketchPlane::Xy),
            None,
            SketchOp::Extrude { depth: 5.0 },
        )
    }

    fn clicks(s: &mut SketchSession, tool: Tool, pts: &[[f64; 2]]) {
        s.tool = tool;
        s.pending = Pending::None;
        for p in pts {
            s.click(*p, false);
        }
    }

    fn area(s: &SketchSession) -> f64 {
        profiles(&s.data.sk).0.iter().map(|p| p.area()).sum()
    }

    #[test]
    fn rectangle_tool_makes_a_constrained_rectangle() {
        let mut s = session();
        clicks(&mut s, Tool::Rect, &[[0.0, 0.0], [10.0, 6.0]]);
        assert_eq!(s.data.sk.num_lines(), 4);
        assert!((area(&s) - 60.0).abs() < 1e-6, "{}", area(&s));
        assert!(matches!(s.pending, Pending::None));
    }

    #[test]
    fn line_tool_closes_a_triangle_on_its_first_point() {
        let mut s = session();
        clicks(
            &mut s,
            Tool::Line,
            &[[0.0, 0.0], [8.0, 0.0], [0.0, 6.0], [0.0, 0.0]],
        );
        assert_eq!(s.data.sk.num_lines(), 3);
        // closing on the first point reuses it: three points, one closed region
        assert_eq!(s.data.sk.num_points(), 3);
        assert!((area(&s) - 24.0).abs() < 1e-6, "{}", area(&s));
    }

    #[test]
    fn circle_and_polygon_tools() {
        let mut s = session();
        clicks(&mut s, Tool::Circle, &[[0.0, 0.0], [5.0, 0.0]]);
        assert_eq!(s.data.sk.num_circles(), 1);
        assert!((area(&s) - std::f64::consts::PI * 25.0).abs() < 1e-6);
        let mut p = session();
        p.sides = 6;
        clicks(&mut p, Tool::Polygon, &[[0.0, 0.0], [4.0, 0.0]]);
        assert_eq!(p.data.sk.num_lines(), 6);
        // regular hexagon with circumradius 4
        let want = 3.0 * 3.0_f64.sqrt() / 2.0 * 16.0;
        assert!((area(&p) - want).abs() < 1e-3, "{} vs {want}", area(&p));
    }

    #[test]
    fn slot_tool_needs_three_clicks_and_has_the_exact_area() {
        let mut s = session();
        // centres 10 apart, half width 2
        clicks(&mut s, Tool::Slot, &[[0.0, 0.0], [10.0, 0.0], [10.0, 2.0]]);
        assert!(matches!(s.pending, Pending::None));
        let want = 10.0 * 4.0 + std::f64::consts::PI * 4.0;
        assert!((area(&s) - want).abs() < 1e-3, "{} vs {want}", area(&s));
    }

    #[test]
    fn trim_tool_removes_the_clicked_piece_between_crossings() {
        let mut s = session();
        // a long horizontal line crossed by two verticals
        clicks(&mut s, Tool::Line, &[[0.0, 0.0], [20.0, 0.0]]);
        s.pending = Pending::None;
        clicks(&mut s, Tool::Line, &[[6.0, -4.0], [6.0, 4.0]]);
        s.pending = Pending::None;
        clicks(&mut s, Tool::Line, &[[14.0, -4.0], [14.0, 4.0]]);
        assert_eq!(s.data.sk.num_lines(), 3);
        s.tool = Tool::Trim;
        s.click([10.0, 0.0], false);
        // the middle piece is gone: left + right pieces + the two verticals
        assert_eq!(s.data.sk.num_lines(), 4, "{}", s.status);
    }

    #[test]
    fn select_tool_picks_and_clears() {
        let mut s = session();
        clicks(&mut s, Tool::Rect, &[[0.0, 0.0], [10.0, 6.0]]);
        s.tool = Tool::Select;
        s.click([5.0, 0.0], false);
        assert_eq!(s.sel.len(), 1);
        s.click([50.0, 50.0], false);
        assert!(s.sel.is_empty());
    }
}
