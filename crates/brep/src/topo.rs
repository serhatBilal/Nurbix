//! Boundary-representation topology: edges, loops, faces and parts.

use crate::geom::{Curve, Surface};
use nurbix_nurbs::{NurbsCurve, Vec3};
use std::f64::consts::TAU;
use std::sync::Arc;

#[derive(Clone)]
pub struct Edge {
    pub curve: Curve,
    pub start: Vec3,
    pub end: Vec3,
    /// Curve parameter at `start` and `end`; for periodic curves `tb` is
    /// unwrapped so that the edge runs monotonically from `ta` to `tb`.
    ta: f64,
    tb: f64,
    /// It parts one surface into two faces on purpose ([`crate::imprint`]): the two are not
    /// made one again.
    pub parting: bool,
    /// The box round the points [`Part::bounds`] samples on the edge, found when first asked
    /// for (edges are not changed once made).
    extent: Extent,
}

/// A box kept for an edge; a copy of the edge (which may then be changed) finds its own.
#[derive(Default)]
struct Extent(std::sync::OnceLock<(Vec3, Vec3)>);

impl Clone for Extent {
    fn clone(&self) -> Self {
        Extent::default()
    }
}

// the box is kept, no part of the edge: it stays out
impl std::fmt::Debug for Edge {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Edge")
            .field("curve", &self.curve)
            .field("start", &self.start)
            .field("end", &self.end)
            .field("ta", &self.ta)
            .field("tb", &self.tb)
            .finish()
    }
}

/// The parameters `ta → tb` of a stretch of `c` that runs along it or (`same` false) against it:
/// where `c` closes on itself, an end at the place it does so has two, of which the points
/// alone do not tell which.
fn at_the_seam(c: &NurbsCurve, ta: f64, tb: f64, same: bool) -> (f64, f64) {
    if (tb > ta) == same {
        return (ta, tb);
    }
    let (lo, hi) = c.domain();
    let (first, last) = (c.point_at(lo), c.point_at(hi));
    if (first - last).length() > 1e-9 * (1.0 + first.length()) {
        return (ta, tb);
    }
    let near = |t: f64| (t - lo).min(hi - t) <= 1e-9 * (hi - lo);
    let (from, to) = if same { (lo, hi) } else { (hi, lo) };
    match (near(ta), near(tb)) {
        (true, false) => (from, tb),
        (false, true) => (ta, to),
        _ => (ta, tb),
    }
}

impl Edge {
    /// `same_sense` tells whether `start → end` follows the curve's parametric direction.
    pub fn new(curve: Curve, start: Vec3, end: Vec3, same_sense: bool) -> Edge {
        let scale = (end - start).length().max(1.0);
        let closed = (end - start).length() < 1e-9 * scale;
        let (ta, tb) = match (&curve, curve.period()) {
            (_, Some(per)) => {
                let ta = curve.inverse(start);
                let tend = curve.inverse(end);
                let wrap = |x: f64| x.rem_euclid(per);
                let tb = match (same_sense, closed) {
                    (true, true) => ta + per,
                    (false, true) => ta - per,
                    (true, false) => ta + wrap(tend - ta),
                    (false, false) => ta - wrap(ta - tend),
                };
                (ta, tb)
            }
            (Curve::Polyline(p), None) => {
                let n = (p.len() - 1) as f64;
                if same_sense {
                    (0.0, n)
                } else {
                    (n, 0.0)
                }
            }
            (Curve::Nurbs(c), None) if closed => {
                let (a, b) = c.domain();
                if same_sense {
                    (a, b)
                } else {
                    (b, a)
                }
            }
            _ => {
                let (ta, tb) = (curve.inverse(start), curve.inverse(end));
                match &curve {
                    Curve::Nurbs(c) => at_the_seam(c, ta, tb, same_sense),
                    _ => (ta, tb),
                }
            }
        };
        Edge {
            curve,
            start,
            end,
            ta,
            tb,
            parting: false,
            extent: Extent::default(),
        }
    }

    /// The edge over the stretch `ta → tb` of `curve`, from `start` to `end` (the curve's
    /// points there): for a stretch the points alone do not tell (a closed curve cut where
    /// it begins).
    pub fn spanning(curve: Curve, start: Vec3, end: Vec3, ta: f64, tb: f64) -> Edge {
        Edge {
            curve,
            start,
            end,
            ta,
            tb,
            parting: false,
            extent: Extent::default(),
        }
    }

    /// The box round the edge's points as [`Part::bounds`] samples them.
    pub(crate) fn extent(&self) -> (Vec3, Vec3) {
        *self.extent.0.get_or_init(|| {
            let mut pts = self.polyline(1e-3 * (self.end - self.start).length().max(1e-3));
            // (an arc's own ends the way of each axis)
            let round = match &self.curve {
                Curve::Circle { frame, radius } => Some((frame, *radius, *radius)),
                Curve::Ellipse { frame, a, b } => Some((frame, *a, *b)),
                _ => None,
            };
            if let Some((frame, a, b)) = round {
                let (lo, hi) = (self.ta.min(self.tb), self.ta.max(self.tb));
                let ways = [
                    (frame.x.x, frame.y.x),
                    (frame.x.y, frame.y.y),
                    (frame.x.z, frame.y.z),
                ];
                for (x, y) in ways {
                    let t = (b * y).atan2(a * x);
                    for t in [t, t + std::f64::consts::PI] {
                        let t = lo + (t - lo).rem_euclid(std::f64::consts::TAU);
                        if t <= hi {
                            pts.push(self.curve.point(t));
                        }
                    }
                }
            }
            pts.iter().fold((pts[0], pts[0]), |(lo, hi), v| {
                (
                    Vec3::new(lo.x.min(v.x), lo.y.min(v.y), lo.z.min(v.z)),
                    Vec3::new(hi.x.max(v.x), hi.y.max(v.y), hi.z.max(v.z)),
                )
            })
        })
    }

    /// The edge parting what `other` parts.
    pub(crate) fn like(mut self, other: &Edge) -> Edge {
        self.parting = other.parting;
        self
    }

    /// Curve parameters at `start` and at `end`.
    pub fn range(&self) -> (f64, f64) {
        (self.ta, self.tb)
    }

    /// The edge as one NURBS curve from `start` to `end`.
    pub fn to_nurbs(&self) -> Option<nurbix_nurbs::NurbsCurve> {
        use nurbix_nurbs::NurbsCurve;
        let (ta, tb) = (self.ta, self.tb);
        if let Curve::Line { .. } = self.curve {
            return NurbsCurve::new_bspline(1, vec![0.0, 0.0, 1.0, 1.0], &[self.start, self.end])
                .ok();
        }
        let c = self.curve.nurbs_between(ta.min(tb), ta.max(tb))?;
        Some(if tb >= ta {
            c
        } else {
            nurbix_nurbs::ops::reversed(&c)
        })
    }

    /// Whether `start → end` follows the curve's parametric direction.
    pub fn same_sense(&self) -> bool {
        self.tb >= self.ta
    }

    /// Unit directions along the edge (from `start` towards `end`) at its start and at its end.
    pub fn end_tangents(&self) -> (Vec3, Vec3) {
        let s = if self.tb >= self.ta { 1.0 } else { -1.0 };
        let unit = |v: Vec3| {
            let l = v.length();
            if l > 0.0 {
                v / l
            } else {
                v
            }
        };
        (
            unit(self.curve.tangent(self.ta) * s),
            unit(self.curve.tangent(self.tb) * s),
        )
    }

    pub fn is_degenerate(&self) -> bool {
        self.ta == self.tb
            || (self.start - self.end).length() < 1e-12
                && self.curve.period().is_none()
                && !self.is_ring()
    }

    /// Whether it is one closed free-form curve: it begins and ends in one point, with no period
    /// to tell the way between, and is away from there on it.
    pub(crate) fn is_ring(&self) -> bool {
        let (ta, tb) = (self.ta, self.tb);
        let away = |x: f64| (self.curve.point(ta + (tb - ta) * x) - self.start).length() > 1e-9;
        ta != tb
            && (self.start - self.end).length() < 1e-12
            && self.curve.period().is_none()
            && (away(0.25) || away(0.5))
    }

    /// Points from `start` to `end`; chord error at most `defl`. Deterministic, so
    /// the two faces sharing an edge produce identical vertices.
    pub fn polyline(&self, defl: f64) -> Vec<Vec3> {
        let (ta, tb) = (self.ta, self.tb);
        let mut pts = match &self.curve {
            Curve::Line { .. } => vec![self.start, self.end],
            Curve::Circle { radius, .. } => arc_samples(&self.curve, ta, tb, *radius, defl),
            Curve::Ellipse { a, b, .. } => arc_samples(&self.curve, ta, tb, a.max(*b), defl),
            Curve::Polyline(p) => {
                let mut v: Vec<Vec3> = p.to_vec();
                if tb < ta {
                    v.reverse();
                }
                v
            }
            Curve::Nurbs(n) => {
                let mut out = vec![self.curve.point(ta)];
                adaptive(
                    &self.curve,
                    n.knots(),
                    ta,
                    tb,
                    out[0],
                    self.curve.point(tb),
                    defl,
                    0,
                    &mut out,
                );
                // straight B-splines must not keep their forced subdivision points
                simplify(&out, defl * 0.25)
            }
        };
        if let Some(first) = pts.first_mut() {
            *first = self.start;
        }
        if let Some(last) = pts.last_mut() {
            *last = self.end;
        }
        pts
    }
}

fn arc_samples(c: &Curve, ta: f64, tb: f64, r: f64, defl: f64) -> Vec<Vec3> {
    let span = (tb - ta).abs();
    let step = if defl >= r {
        std::f64::consts::FRAC_PI_2
    } else {
        2.0 * (1.0 - defl / r).acos()
    };
    let n = ((span / step.clamp(TAU / 720.0, TAU / 8.0)).ceil() as usize).clamp(2, 4096);
    (0..=n)
        .map(|i| c.point(ta + (tb - ta) * i as f64 / n as f64))
        .collect()
}

/// The points after `pa` of a chain within `defl` of the B-spline `c` from `ta` to `tb`.
#[allow(clippy::too_many_arguments)]
fn adaptive(
    c: &Curve,
    knots: &[f64],
    ta: f64,
    tb: f64,
    pa: Vec3,
    pb: Vec3,
    defl: f64,
    depth: u32,
    out: &mut Vec<Vec3>,
) {
    let tm = 0.5 * (ta + tb);
    let pm = c.point(tm);
    let sag = (pm - (pa + pb) * 0.5).length();
    if depth < 14 && (depth < 3 || sag > defl || comes_back(c, knots, [ta, tb], [pa, pb], defl)) {
        adaptive(c, knots, ta, tm, pa, pm, defl, depth + 1, out);
        adaptive(c, knots, tm, tb, pm, pb, defl, depth + 1, out);
    } else {
        out.push(pb);
    }
}

/// Whether a stretch of several of the spline's spans whose middle lies on its chord leaves the
/// chord elsewhere: whole turns of a helix have their ends and their middles in line.
fn comes_back(
    c: &Curve,
    knots: &[f64],
    [ta, tb]: [f64; 2],
    [pa, pb]: [Vec3; 2],
    defl: f64,
) -> bool {
    let (lo, hi) = (ta.min(tb), ta.max(tb));
    let first = knots.partition_point(|k| *k <= lo);
    let within = knots[first..].partition_point(|k| *k < hi);
    if within < 2 || knots[first] == knots[first + within - 1] {
        return false;
    }
    // (at the golden section, which whole turns do not share out)
    let q = c.point(ta + 0.381966 * (tb - ta)) - pa;
    let d = pb - pa;
    let l2 = d.dot(d);
    let t = if l2 > 0.0 {
        (q.dot(d) / l2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    (q - d * t).length() > defl
}

/// Douglas–Peucker simplification keeping both end points.
pub(crate) fn simplify(pts: &[Vec3], tol: f64) -> Vec<Vec3> {
    if pts.len() <= 2 {
        return pts.to_vec();
    }
    let mut keep = vec![false; pts.len()];
    keep[0] = true;
    keep[pts.len() - 1] = true;
    let mut stack = vec![(0, pts.len() - 1)];
    while let Some((a, b)) = stack.pop() {
        let (pa, pb) = (pts[a], pts[b]);
        let d = pb - pa;
        let l2 = d.dot(d);
        let (mut worst, mut wi) = (0.0, a);
        for (i, p) in pts.iter().enumerate().take(b).skip(a + 1) {
            let t = if l2 > 0.0 {
                ((*p - pa).dot(d) / l2).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let dist = (*p - (pa + d * t)).length();
            if dist > worst {
                (worst, wi) = (dist, i);
            }
        }
        if worst > tol {
            keep[wi] = true;
            stack.push((a, wi));
            stack.push((wi, b));
        }
    }
    pts.iter()
        .zip(keep)
        .filter(|(_, k)| *k)
        .map(|(p, _)| *p)
        .collect()
}

/// An edge used by a loop, possibly traversed against its own direction.
#[derive(Clone, Debug)]
pub struct CoEdge {
    pub edge: Arc<Edge>,
    pub forward: bool,
}

#[derive(Clone, Debug, Default)]
pub struct Loop {
    pub coedges: Vec<CoEdge>,
}

impl Loop {
    /// The loop walked the other way round.
    pub(crate) fn reversed(&self) -> Loop {
        let back = self.coedges.iter().rev().map(|c| CoEdge {
            edge: c.edge.clone(),
            forward: !c.forward,
        });
        Loop {
            coedges: back.collect(),
        }
    }

    /// Closed polyline (first point not repeated) with consecutive duplicates removed.
    pub fn polyline(&self, defl: f64) -> Vec<Vec3> {
        let mut out: Vec<Vec3> = Vec::new();
        for ce in &self.coedges {
            let mut p = ce.edge.polyline(defl);
            if !ce.forward {
                p.reverse();
            }
            for q in p {
                if out.last().is_none_or(|l| (*l - q).length() > 1e-12) {
                    out.push(q);
                }
            }
        }
        while out.len() > 1 && (out[0] - out[out.len() - 1]).length() <= 1e-12 {
            out.pop();
        }
        out
    }
}

#[derive(Clone, Debug)]
pub struct Face {
    pub surface: Surface,
    /// `false` when the face normal is opposite to the surface normal.
    pub same_sense: bool,
    pub loops: Vec<Loop>,
}

impl Face {
    /// The face facing the other way, its loops walked backwards.
    pub fn turned_over(&self) -> Face {
        Face {
            surface: self.surface.clone(),
            same_sense: !self.same_sense,
            loops: self.loops.iter().map(Loop::reversed).collect(),
        }
    }

    /// Whether it is a face of its own triangles.
    pub(crate) fn is_mesh(&self) -> bool {
        matches!(self.surface, Surface::Mesh(_))
    }
}

#[derive(Clone, Debug, Default)]
pub struct Part {
    pub name: String,
    pub faces: Vec<Face>,
    /// Display colour of the whole solid (from STEP styling), if any.
    pub color: Option<[f32; 3]>,
    /// Per-face display colours, parallel to `faces` (empty when no face has its own colour).
    pub face_colors: Vec<Option<[f32; 3]>>,
    /// The faces' names by where they come from (see [`crate::naming`]), parallel to `faces`;
    /// empty when the part has none.
    pub names: Vec<String>,
    /// Curves in space, of a part that has no faces: a part has faces or wires, never both.
    pub wires: Vec<Arc<Edge>>,
}

/// An edge that is one closed curve, and its two halves.
pub(crate) type Halved = (Arc<Edge>, [Arc<Edge>; 2]);

/// The halves of [`Part::rings_halved`] as the one edge again, wherever every face still walks
/// one right after the other.
pub(crate) fn rings_whole(faces: &mut [Face], halves: &[Halved]) {
    for (whole, [a, b]) in halves {
        let half = |ce: &CoEdge| Arc::ptr_eq(&ce.edge, a) || Arc::ptr_eq(&ce.edge, b);
        // the place in a loop of the half walked first (the other after it, round the end)
        let pair = |l: &Loop| -> Option<usize> {
            let n = l.coedges.len();
            (0..n).find(|&i| {
                let (x, y) = (&l.coedges[i], &l.coedges[(i + 1) % n]);
                let (p, q) = if x.forward { (a, b) } else { (b, a) };
                x.forward == y.forward && Arc::ptr_eq(&x.edge, p) && Arc::ptr_eq(&y.edge, q)
            })
        };
        let loops = || faces.iter().flat_map(|f| &f.loops);
        let whole_in = |l: &Loop| match l.coedges.iter().filter(|ce| half(ce)).count() {
            0 => true,
            2 => pair(l).is_some(),
            _ => false,
        };
        if !loops().all(whole_in) {
            continue;
        }
        for l in faces.iter_mut().flat_map(|f| &mut f.loops) {
            let Some(i) = pair(l) else { continue };
            let n = l.coedges.len();
            l.coedges[i].edge = whole.clone();
            l.coedges.remove((i + 1) % n);
        }
    }
}

/// The part with every pair of free-form edges that make one closed curve as that one curve (the
/// mouth of a hole in a round wall as other programs write it), and how many those are.
#[cfg(test)]
pub(crate) fn with_whole_rings(part: &Part) -> (Part, usize) {
    let free = |e: &&Arc<Edge>| matches!(e.curve, Curve::Nurbs(_));
    let same = |a: Vec3, b: Vec3| (a - b).length() < 1e-9;
    let edges = part.edges();
    let mut halves: Vec<Halved> = Vec::new();
    for (k, a) in edges.iter().enumerate().filter(|(_, e)| free(e)) {
        for b in edges[k + 1..].iter().filter(free) {
            if !(same(a.end, b.start) && same(b.end, a.start)) {
                continue;
            }
            let mut points = Vec::new();
            for e in [a, b] {
                let (ta, tb) = e.range();
                let at = |k: usize| e.curve.point(ta + (tb - ta) * k as f64 / 48.0);
                points.extend((0..48).map(at));
            }
            points.push(points[0]);
            let curve = nurbix_nurbs::fit::interpolate_curve(&points, 3).unwrap();
            let (ta, tb) = curve.domain();
            let whole = Edge::spanning(Curve::Nurbs(curve.into()), a.start, a.start, ta, tb);
            halves.push((Arc::new(whole), [a.clone(), b.clone()]));
        }
    }
    let mut out = part.clone();
    rings_whole(&mut out.faces, &halves);
    (out, halves.len())
}

impl Part {
    /// Whether it is curves alone.
    pub fn is_wire(&self) -> bool {
        self.faces.is_empty() && !self.wires.is_empty()
    }

    /// The part with every edge that is one closed free-form curve in two halves (see
    /// [`Edge::is_ring`]: where edges meet end to end such a one has none), and those edges with
    /// their halves.
    pub(crate) fn rings_halved(&self) -> (std::borrow::Cow<'_, Part>, Vec<Halved>) {
        let mut halves: Vec<Halved> = Vec::new();
        for e in self.edges() {
            if e.is_ring() {
                let (ta, tb) = e.range();
                let mid = 0.5 * (ta + tb);
                let p = e.curve.point(mid);
                let first = Edge::spanning(e.curve.clone(), e.start, p, ta, mid).like(&e);
                let second = Edge::spanning(e.curve.clone(), p, e.end, mid, tb).like(&e);
                halves.push((e, [Arc::new(first), Arc::new(second)]));
            }
        }
        if halves.is_empty() {
            return (std::borrow::Cow::Borrowed(self), halves);
        }
        let mut out = self.clone();
        for l in out.faces.iter_mut().flat_map(|f| &mut f.loops) {
            let walked = std::mem::take(&mut l.coedges);
            for ce in walked {
                let Some((_, [a, b])) = halves.iter().find(|h| Arc::ptr_eq(&h.0, &ce.edge)) else {
                    l.coedges.push(ce);
                    continue;
                };
                let order = if ce.forward { [a, b] } else { [b, a] };
                l.coedges.extend(order.map(|e| CoEdge {
                    edge: e.clone(),
                    forward: ce.forward,
                }));
            }
        }
        (std::borrow::Cow::Owned(out), halves)
    }

    /// Whether it is a surface with a border (an edge only one face uses).
    pub fn is_sheet(&self) -> bool {
        let mut uses: std::collections::HashMap<*const Edge, u32> = Default::default();
        let loops = self.faces.iter().flat_map(|f| &f.loops);
        for ce in loops.flat_map(|l| &l.coedges) {
            *uses.entry(Arc::as_ptr(&ce.edge)).or_default() += 1;
        }
        uses.values().any(|&n| n == 1)
    }

    /// Unique edges (shared edges appear once); of a part without faces its curves.
    pub fn edges(&self) -> Vec<Arc<Edge>> {
        if self.faces.is_empty() {
            return self.wires.clone();
        }
        let mut seen = nurbix_mesh::weld::QuickMap::default();
        let mut out = Vec::new();
        for f in &self.faces {
            for l in &f.loops {
                for ce in &l.coedges {
                    if seen.insert(Arc::as_ptr(&ce.edge), ()).is_none() {
                        out.push(ce.edge.clone());
                    }
                }
            }
        }
        out
    }

    /// The box round the part, with what of its faces bulges out past their edges.
    pub fn bounds(&self) -> Option<(Vec3, Vec3)> {
        if self.is_wire() {
            return crate::wire::bounds(&self.wires);
        }
        crate::extent::of(self)
    }

    /// The box round the part's edges alone.
    pub(crate) fn edge_bounds(&self) -> Option<(Vec3, Vec3)> {
        if self.is_wire() {
            return crate::wire::bounds(&self.wires);
        }
        let mut it = self.edges().into_iter().map(|e| e.extent());
        let first = it.next()?;
        Some(it.fold(first, |(lo, hi), (a, b)| {
            (
                Vec3::new(lo.x.min(a.x), lo.y.min(a.y), lo.z.min(a.z)),
                Vec3::new(hi.x.max(b.x), hi.y.max(b.y), hi.z.max(b.z)),
            )
        }))
    }
}

impl Part {
    /// The part with every face on a [`Surface::Mesh`] replaced by its triangles as plane
    /// faces; the borders those faces share are split into the same segments in the faces
    /// beside them. Formats and operations that need exact surfaces take this form.
    pub fn split_mesh_faces(&self) -> Part {
        use crate::geom::{Frame, Surface};
        use std::collections::{HashMap, HashSet};
        if !self
            .faces
            .iter()
            .any(|f| matches!(f.surface, Surface::Mesh(_)))
        {
            return self.clone();
        }
        let key = |p: Vec3| (p.x.to_bits(), p.y.to_bits(), p.z.to_bits());
        type Key = (u64, u64, u64);
        let mut segments: HashMap<(Key, Key), Arc<Edge>> = HashMap::new();
        let mut segment = |a: Vec3, b: Vec3| -> CoEdge {
            let (ka, kb) = (key(a), key(b));
            let fwd = ka <= kb;
            let (s, t) = if fwd { (a, b) } else { (b, a) };
            let edge = segments
                .entry(if fwd { (ka, kb) } else { (kb, ka) })
                .or_insert_with(|| {
                    Arc::new(Edge::new(Curve::Line { o: s, dir: t - s }, s, t, true))
                })
                .clone();
            CoEdge { edge, forward: fwd }
        };
        // the borders of mesh faces, split wherever they are used
        let mut split: HashSet<*const Edge> = HashSet::new();
        for f in &self.faces {
            if matches!(f.surface, Surface::Mesh(_)) {
                for l in &f.loops {
                    for ce in &l.coedges {
                        split.insert(Arc::as_ptr(&ce.edge));
                    }
                }
            }
        }
        let mut faces = Vec::with_capacity(self.faces.len());
        let mut colors = Vec::new();
        for (fi, f) in self.faces.iter().enumerate() {
            let color = self.face_colors.get(fi).copied().flatten();
            match &f.surface {
                Surface::Mesh(m) => {
                    for t in &m.tris {
                        let [a, b, c] = t.map(|i| m.points[i as usize]);
                        let [a, b, c] = if f.same_sense { [a, b, c] } else { [a, c, b] };
                        let n = (b - a).cross(c - a);
                        if n.length() <= 0.0 {
                            continue;
                        }
                        let n = n / n.length();
                        let x = (b - a) / (b - a).length();
                        faces.push(Face {
                            surface: Surface::Plane(Frame::new(a, n, x)),
                            same_sense: true,
                            loops: vec![Loop {
                                coedges: vec![segment(a, b), segment(b, c), segment(c, a)],
                            }],
                        });
                        colors.push(color);
                    }
                }
                _ => {
                    let loops = f
                        .loops
                        .iter()
                        .map(|l| Loop {
                            coedges: l
                                .coedges
                                .iter()
                                .flat_map(|ce| {
                                    if !split.contains(&Arc::as_ptr(&ce.edge)) {
                                        return vec![ce.clone()];
                                    }
                                    let mut pts = ce.edge.polyline(f64::INFINITY);
                                    if !ce.forward {
                                        pts.reverse();
                                    }
                                    pts.windows(2)
                                        .filter(|w| w[0] != w[1])
                                        .map(|w| segment(w[0], w[1]))
                                        .collect()
                                })
                                .collect(),
                        })
                        .collect();
                    faces.push(Face {
                        surface: f.surface.clone(),
                        same_sense: f.same_sense,
                        loops,
                    });
                    colors.push(color);
                }
            }
        }
        Part {
            name: self.name.clone(),
            faces,
            color: self.color,
            face_colors: if self.face_colors.is_empty() {
                Vec::new()
            } else {
                colors
            },
            names: Vec::new(),
            wires: self.wires.clone(),
        }
    }
}
