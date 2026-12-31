//! Curves in space: what a sketch draws left as curves, splines through points, curves laid
//! onto a body along a direction, the curves in which two bodies meet, the curve seen as two
//! plane curves from two sides, the parameter lines of a face; and the sheets drawn out of
//! curves.

use crate::geom::{Curve, Frame, Surface};
use crate::ssi::{face_range, intersect_parts};
use crate::topo::{CoEdge, Edge, Face, Loop, Part};
use nurbix_nurbs::fit::{interpolate_curve, interpolate_curve_ends};
use nurbix_nurbs::pieces::closed_cubic;
use nurbix_nurbs::{NurbsCurve, Vec3};
use nurbix_solver::{ArcId, Circle, EllipseId, Geo, Line, Sketch, SplineId};
use std::f64::consts::TAU;
use std::sync::Arc;

/// Curves meeting at less than this angle (radians) run on into one another.
const SMOOTH: f64 = 1e-3;

/// Why curves cannot be made.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WireError {
    /// Nothing is drawn.
    Empty,
    /// Points of a spline are too few, or two lie on one another.
    Points,
    /// The curves are straight, or lie in no plane: they show no direction of their own.
    NoPlane,
    /// The curve runs along the direction it is drawn out.
    Along,
    /// They do not come onto the body.
    Misses,
    /// The bodies do not meet.
    Apart,
    /// The face is not there, or has no such line.
    Face,
    /// They do not close, or lie in no plane: they enclose nothing.
    Open,
    /// They cross themselves or one another.
    Cross,
}

impl std::fmt::Display for WireError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            WireError::Empty => "there are no curves",
            WireError::Points => "a spline needs two points or more, none on the one before it",
            WireError::NoPlane => "the curves lie in no plane: give the direction",
            WireError::Along => "a curve runs along the direction",
            WireError::Misses => "the curves do not meet the body along this direction",
            WireError::Apart => "the two do not meet",
            WireError::Face => "the face has no such line",
            WireError::Open => "only closed curves that lie in one plane make a solid",
            WireError::Cross => "the curves cross themselves or one another",
        })
    }
}

impl std::error::Error for WireError {}

/// A part of the curves `edges` alone.
pub fn wire_part(edges: Vec<Edge>, name: &str) -> Part {
    Part {
        name: name.into(),
        wires: edges.into_iter().map(Arc::new).collect(),
        ..Default::default()
    }
}

fn unit(v: Vec3) -> Option<Vec3> {
    let l = v.length();
    (l > 1e-12).then(|| v * (1.0 / l))
}

fn line(a: Vec3, b: Vec3) -> Edge {
    let d = b - a;
    let l = d.length();
    let dir = d * (1.0 / l.max(1e-300));
    Edge::spanning(Curve::Line { o: a, dir }, a, b, 0.0, l)
}

fn spline(c: NurbsCurve) -> Edge {
    let (t0, t1) = c.domain();
    let (a, b) = (c.point_at(t0), c.point_at(t1));
    Edge::spanning(Curve::Nurbs(Arc::new(c)), a, b, t0, t1)
}

/// A tooth of a curvature comb: a point, and the curvature there as a vector to the side the
/// curve bends to (its length one over the radius).
#[derive(Clone, Copy, Debug)]
pub struct Tooth {
    pub at: Vec3,
    pub bend: Vec3,
}

/// The curvature of `curve` over `range` at `n` parameters or more, evenly spaced between its
/// knots, so that a jump at a knot is seen as one.
pub fn comb(curve: &Curve, (a, b): (f64, f64), n: usize) -> Vec<Tooth> {
    let (lo, hi) = (a.min(b), a.max(b));
    let mut stops = vec![lo];
    if let Curve::Nurbs(c) = curve {
        let near = 1e-9 * (hi - lo);
        for &k in c.knots() {
            if k > stops[stops.len() - 1] + near && k < hi - near {
                stops.push(k);
            }
        }
    }
    stops.push(hi);
    let mut out = Vec::new();
    for w in stops.windows(2) {
        let steps = (n as f64 * (w[1] - w[0]) / (hi - lo)).ceil().max(4.0) as usize;
        for k in 0..=steps {
            let s = k as f64 / steps as f64;
            // (just inside: at the knot itself only one side answers)
            let s = s.clamp(1e-7, 1.0 - 1e-7);
            let t = w[0] + (w[1] - w[0]) * s;
            let (d, dd) = (curve.tangent(t), curve.second_derivative(t));
            let l2 = d.dot(d);
            if l2 > 1e-300 {
                let bend = (dd - d * (dd.dot(d) / l2)) * (1.0 / l2);
                let at = curve.point(t);
                out.push(Tooth { at, bend });
            }
        }
    }
    out
}

/// The combs of face `face` along the parameter line [`iso`] gives: how its normal sections
/// bend along the line.
pub fn face_combs(
    part: &Part,
    face: usize,
    along_u: bool,
    share: f64,
    n: usize,
) -> Vec<Vec<Tooth>> {
    let Some(f) = part.faces.get(face) else {
        return Vec::new();
    };
    let spans = iso_spans(f, along_u, share, size_of(&[part]));
    let (held, spans) = spans.unwrap_or_default();
    let line = |w: [f64; 2]| {
        let tooth = |k: usize| {
            let t = w[0] + (w[1] - w[0]) * k as f64 / n as f64;
            let (u, v) = if along_u { (t, held) } else { (held, t) };
            let [at, su, sv, ..] = f.surface.derivs2(u, v);
            let way = if along_u { su } else { sv };
            let bend = f.surface.normal(u, v) * f.surface.normal_curvature(u, v, way);
            Tooth { at, bend }
        };
        (0..=n).map(tooth).collect()
    };
    spans.into_iter().map(line).collect()
}

/// How long the curves are together.
pub fn length(edges: &[Arc<Edge>]) -> f64 {
    let one = |e: &Edge| -> f64 {
        let (a, b) = e.range();
        let h = (b - a) / 64.0;
        let run =
            |k: usize| crate::sections::length(&e.curve, a + h * k as f64, a + h * (k + 1) as f64);
        (0..64).map(run).sum::<f64>().abs()
    };
    edges.iter().map(|e| one(e)).sum()
}

/// The box round the curves, to rounding.
pub fn bounds(edges: &[Arc<Edge>]) -> Option<(Vec3, Vec3)> {
    let axes = [
        Vec3::new(1.0, 0.0, 0.0),
        Vec3::new(0.0, 1.0, 0.0),
        Vec3::new(0.0, 0.0, 1.0),
    ];
    // how far the curves reach along `d`
    let far = |d: Vec3| {
        let one = |e: &Edge| {
            const N: usize = 128;
            let reach = |t: f64| at(e, t).dot(d);
            let best = (0..=N)
                .map(|k| k as f64 / N as f64)
                .max_by(|a, b| reach(*a).total_cmp(&reach(*b)))
                .unwrap_or(0.0);
            let step = 1.0 / N as f64;
            let (mut lo, mut hi) = ((best - step).max(0.0), (best + step).min(1.0));
            for _ in 0..50 {
                let (x, y) = (lo + (hi - lo) / 3.0, hi - (hi - lo) / 3.0);
                if reach(x) > reach(y) {
                    hi = y;
                } else {
                    lo = x;
                }
            }
            reach(0.5 * (lo + hi)).max(reach(best))
        };
        edges.iter().map(|e| one(e)).fold(f64::MIN, f64::max)
    };
    let [hx, hy, hz] = axes.map(far);
    let [lx, ly, lz] = axes.map(|a| -far(a * -1.0));
    (!edges.is_empty()).then(|| (Vec3::new(lx, ly, lz), Vec3::new(hx, hy, hz)))
}

/// `e` run the other way.
pub fn reversed(e: &Edge) -> Edge {
    let (ta, tb) = e.range();
    Edge::spanning(e.curve.clone(), e.end, e.start, tb, ta)
}

fn at(e: &Edge, t: f64) -> Vec3 {
    let (ta, tb) = e.range();
    e.curve.point(ta + (tb - ta) * t)
}

/// The curves the sketch `sk` draws on `plane`, each as it is (lines, arcs, circles, ellipses,
/// splines), construction geometry left out.
pub fn sketch_curves(sk: &Sketch, plane: &Frame) -> Vec<Edge> {
    let p2 = |p: [f64; 2]| plane.at(p[0], p[1], 0.0);
    let mut out = Vec::new();
    for l in (0..sk.num_lines()).map(Line) {
        let (a, b) = sk.line_points(l);
        let (a, b) = (p2(sk.point(a)), p2(sk.point(b)));
        if !sk.is_construction(Geo::Line(l)) && (b - a).length() > 1e-9 {
            out.push(line(a, b));
        }
    }
    let round = |c: [f64; 2], r: f64, a0: f64, sweep: f64| {
        let frame = Frame {
            o: p2(c),
            x: plane.x,
            y: plane.y,
            z: plane.z,
        };
        let at = |t: f64| frame.at(r * t.cos(), r * t.sin(), 0.0);
        let curve = Curve::Circle { frame, radius: r };
        let end = if sweep >= TAU { at(a0) } else { at(a0 + sweep) };
        Edge::spanning(curve, at(a0), end, a0, a0 + sweep)
    };
    for a in (0..sk.num_arcs()).map(ArcId) {
        let (c, p, q) = sk.arc_points(a);
        let (c, p, q) = (sk.point(c), sk.point(p), sk.point(q));
        let r = (p[0] - c[0]).hypot(p[1] - c[1]);
        if sk.is_construction(Geo::Arc(a)) || r <= 1e-9 {
            continue;
        }
        let a0 = (p[1] - c[1]).atan2(p[0] - c[0]);
        let sweep = ((q[1] - c[1]).atan2(q[0] - c[0]) - a0).rem_euclid(TAU);
        out.push(round(c, r, a0, if sweep < 1e-9 { TAU } else { sweep }));
    }
    for i in 0..sk.num_circles() {
        let (c, r) = (sk.center(Circle(i)), sk.radius(Circle(i)));
        if !sk.is_construction(Geo::Circle(Circle(i))) && r > 1e-9 {
            out.push(round(sk.point(c), r, 0.0, TAU));
        }
    }
    for e in (0..sk.num_ellipses()).map(EllipseId) {
        let (c, m, b) = sk.ellipse(e);
        let (o, q) = (p2(sk.point(c)), p2(sk.point(m)));
        let a = (q - o).length();
        if sk.is_construction(Geo::Ellipse(e)) || a <= 1e-9 || b <= 1e-9 {
            continue;
        }
        let frame = Frame::new(o, plane.z, q - o);
        out.push(Edge::spanning(
            Curve::Ellipse { frame, a, b },
            q,
            q,
            0.0,
            TAU,
        ));
    }
    for s in (0..sk.num_splines()).map(SplineId) {
        if sk.is_construction(Geo::Spline(s)) {
            continue;
        }
        if let Some(c) = crate::sketch2d::spline_curve(sk, s) {
            let pts: Vec<Vec3> = c
                .control_points()
                .iter()
                .map(|h| p2([h.project().x, h.project().y]))
                .collect();
            if let Ok(c) = NurbsCurve::new_bspline(c.degree(), c.knots().to_vec(), &pts) {
                out.push(spline(c));
            }
        }
    }
    out
}

/// The spline through `points`, closed to a ring or leaving its ends along `ends` (any
/// length) where given.
pub fn through(points: &[Vec3], closed: bool, ends: [Option<Vec3>; 2]) -> Result<Edge, WireError> {
    let size = points
        .iter()
        .map(|p| (*p - points[0]).length())
        .fold(0.0, f64::max);
    let mut pts = points.to_vec();
    if closed && pts.len() > 1 && (pts[0] - pts[pts.len() - 1]).length() > 1e-9 * size {
        pts.push(pts[0]);
    }
    let steps: Vec<f64> = pts.windows(2).map(|w| (w[1] - w[0]).length()).collect();
    let few = pts.len() < if closed { 4 } else { 2 };
    if few || steps.iter().any(|s| *s <= 1e-9 * size) {
        return Err(WireError::Points);
    }
    let made = if closed {
        let total: f64 = steps.iter().sum();
        let mut run = vec![0.0];
        for s in &steps {
            run.push(run[run.len() - 1] + s / total);
        }
        *run.last_mut().expect("a first") = 1.0;
        closed_cubic(&run, &pts, 1).and_then(|(k, c)| NurbsCurve::new_bspline(3, k, &c))
    } else if ends.iter().all(Option::is_none) {
        if pts.len() == 2 {
            return Ok(line(pts[0], pts[1]));
        }
        interpolate_curve(&pts, (pts.len() - 1).min(3))
    } else {
        // (as fast as the points follow one another)
        let total: f64 = steps.iter().sum();
        let way = |d: Option<Vec3>| -> Vec<Vec3> {
            d.and_then(unit).map(|d| d * total).into_iter().collect()
        };
        interpolate_curve_ends(&pts, 3, &way(ends[0]), &way(ends[1]))
    };
    made.map(spline).map_err(|_| WireError::Points)
}

/// The plane the curves lie in: its normal. None where they are straight or in no plane.
pub fn normal_of(edges: &[Arc<Edge>]) -> Option<Vec3> {
    let pts: Vec<Vec3> = edges
        .iter()
        .flat_map(|e| (0..=16).map(move |k| at(e, k as f64 / 16.0)))
        .collect();
    let o = *pts.first()?;
    let far = |f: &dyn Fn(Vec3) -> f64| {
        pts.iter()
            .copied()
            .map(|p| (f(p), p))
            .max_by(|a, b| a.0.total_cmp(&b.0))
    };
    let (size, a) = far(&|p| (p - o).length())?;
    let x = unit(a - o)?;
    let (off, b) = far(&|p| ((p - o) - x * (p - o).dot(x)).length())?;
    if off < 1e-6 * size {
        return None;
    }
    let n = unit(x.cross(b - o))?;
    let (out, _) = far(&|p| (p - o).dot(n).abs())?;
    // (looking up rather than down, so the way does not turn with the order of the curves)
    let up = [n.z, n.y, n.x].into_iter().find(|c| c.abs() > 1e-9);
    (out < 1e-6 * size).then_some(if up < Some(0.0) { n * -1.0 } else { n })
}

/// The sheet that `e` sweeps going from `from` to `to` along the unit way `dir`.
fn sheet_face(e: &Edge, dir: Vec3, from: f64, to: f64) -> Result<Face, WireError> {
    let mut runs = 0.0;
    for k in 0..16 {
        let step = at(e, (k + 1) as f64 / 16.0) - at(e, k as f64 / 16.0);
        runs += step.cross(dir).length();
        if step.cross(dir).length() < 1e-6 * step.length() {
            return Err(WireError::Along);
        }
    }
    if runs <= 0.0 {
        return Err(WireError::Along);
    }
    let (ta, tb) = e.range();
    let moved = |d: f64| {
        let x = crate::Xform::translation(dir * d);
        Edge::spanning(x.curve(&e.curve), x.point(e.start), x.point(e.end), ta, tb)
    };
    let (low, high) = (Arc::new(moved(from)), Arc::new(moved(to)));
    let closed = (e.start - e.end).length() < 1e-9;
    let left = Arc::new(line(low.start, high.start));
    let right = if closed {
        left.clone()
    } else {
        Arc::new(line(low.end, high.end))
    };
    let way = e.curve.tangent(ta) * (tb - ta).signum();
    let n = way.cross(dir);
    let (surface, same_sense) = match &e.curve {
        Curve::Line { .. } => (Surface::Plane(Frame::new(low.start, n, way)), true),
        Curve::Circle { frame, radius } if frame.z.cross(dir).length() < 1e-12 => {
            let frame = Frame {
                o: frame.o + dir * from,
                ..*frame
            };
            // (its normal looks away from the axis)
            let out = n.dot(e.start - frame.o) > 0.0;
            let radius = *radius;
            (Surface::Cylinder { frame, radius }, out)
        }
        _ => {
            let c = e.to_nurbs().ok_or(WireError::Empty)?;
            let far = |d: f64| {
                let pts = c.control_points().iter().map(|h| {
                    let p = h.project() + dir * d;
                    nurbix_nurbs::Vec4::from_point(p, h.w)
                });
                NurbsCurve::from_homogeneous(c.degree(), c.knots().to_vec(), pts.collect())
            };
            let s = far(from)
                .and_then(|a| Ok([a, far(to)?]))
                .and_then(|cs| nurbix_nurbs::construct::skin(&cs, 1))
                .map_err(|_| WireError::Along)?;
            (Surface::nurbs(s), true)
        }
    };
    let co = |e: &Arc<Edge>, forward: bool| CoEdge {
        edge: e.clone(),
        forward,
    };
    Ok(Face {
        surface,
        same_sense,
        loops: vec![Loop {
            coedges: vec![
                co(&low, true),
                co(&right, true),
                co(&high, false),
                co(&left, false),
            ],
        }],
    })
}

/// The sheet the curves sweep along `dir` (its length does not count) from `from` to `to`:
/// curves that run on into one another share their borders.
pub fn sheet(edges: &[Arc<Edge>], dir: Vec3, from: f64, to: f64) -> Result<Part, WireError> {
    let dir = unit(dir).ok_or(WireError::NoPlane)?;
    if edges.is_empty() {
        return Err(WireError::Empty);
    }
    if (to - from).abs() < 1e-9 {
        return Err(WireError::Along);
    }
    let (from, to) = (from.min(to), from.max(to));
    let mut faces: Vec<Face> = Vec::new();
    for chain in chains(edges) {
        let first = faces.len();
        for e in &chain {
            faces.push(sheet_face(e, dir, from, to)?);
        }
        // the borders between neighbours are one
        let last = faces.len() - 1;
        let closed = (chain[0].start - chain[chain.len() - 1].end).length() < 1e-7;
        for k in first..=last {
            let next = if k < last {
                k + 1
            } else if closed && last > first {
                first
            } else {
                continue;
            };
            let right = faces[k].loops[0].coedges[1].edge.clone();
            faces[next].loops[0].coedges[3].edge = right;
        }
    }
    Ok(Part {
        name: "sheet".into(),
        faces,
        ..Default::default()
    })
}

/// Whether the curves enclose a part of the plane they lie in: all of them closed, by
/// themselves or end to end, and flat together.
pub fn encloses(edges: &[Arc<Edge>]) -> bool {
    !edges.is_empty() && normal_of(edges).is_some() && chains(edges).iter().all(|c| closes(c))
}

fn closes(chain: &[Edge]) -> bool {
    let (a, b) = (chain[0].start, chain[chain.len() - 1].end);
    (a - b).length() <= 1e-6 * length_of(chain).max(1e-6)
}

fn length_of(chain: &[Edge]) -> f64 {
    let steps = |e: &Edge| -> f64 {
        (0..16)
            .map(|k| (at(e, (k + 1) as f64 / 16.0) - at(e, k as f64 / 16.0)).length())
            .sum()
    };
    chain.iter().map(steps).sum()
}

/// The solid that what the curves enclose sweeps going along `dir` (its length does not count)
/// from `from` to `to`. Curves inside others are holes, those inside a hole bodies again.
pub fn solid(edges: &[Arc<Edge>], dir: Vec3, from: f64, to: f64) -> Result<Part, WireError> {
    let dir = unit(dir).ok_or(WireError::NoPlane)?;
    if edges.is_empty() {
        return Err(WireError::Empty);
    }
    let n = normal_of(edges).ok_or(WireError::Open)?;
    let up = n.dot(dir);
    if up.abs() < 1e-3 || (to - from).abs() < 1e-9 {
        return Err(WireError::Along);
    }
    let n = n * up.signum();
    let mut chains = chains(edges);
    if !chains.iter().all(|c| closes(c)) {
        return Err(WireError::Open);
    }
    // each as a fine outline in the plane: which way round it goes, and what it lies in
    let plane = Frame::new(edges[0].start, n, Vec3::new(1.0, 0.0, 0.0));
    let flat = |p: Vec3| [(p - plane.o).dot(plane.x), (p - plane.o).dot(plane.y)];
    let outline = |c: &[Edge]| -> Vec<[f64; 2]> {
        let fine = |e: &Edge| match e.curve {
            Curve::Line { .. } => 1,
            _ => 256,
        };
        let points = |e: &Edge| {
            let n = fine(e);
            (0..n)
                .map(|k| flat(at(e, k as f64 / n as f64)))
                .collect::<Vec<_>>()
        };
        c.iter().flat_map(points).collect()
    };
    let area = |o: &[[f64; 2]]| -> f64 {
        let next = o.iter().cycle().skip(1);
        0.5 * (o.iter().zip(next))
            .map(|(a, b)| a[0] * b[1] - a[1] * b[0])
            .sum::<f64>()
    };
    let outlines: Vec<Vec<[f64; 2]>> = chains.iter().map(|c| outline(c)).collect();
    let within = |a: usize, b: usize| {
        // (by most of its points: one of them may lie on the other's outline)
        let inside = |p: &&[f64; 2]| crate::sketch2d::contains(&outlines[b], **p);
        2 * outlines[a].iter().filter(inside).count() > outlines[a].len()
    };
    let count = chains.len();
    let around: Vec<Vec<usize>> = (0..count)
        .map(|a| (0..count).filter(|b| *b != a && within(a, *b)).collect())
        .collect();
    // those that bound the material from outside go round to the left, holes to the right
    for (k, chain) in chains.iter_mut().enumerate() {
        let outer = around[k].len().is_multiple_of(2);
        if (area(&outlines[k]) > 0.0) != outer {
            *chain = chain.iter().rev().map(reversed).collect();
        }
    }
    let ordered: Vec<Arc<Edge>> = chains.iter().flatten().cloned().map(Arc::new).collect();
    let mut part = sheet(&ordered, dir, from, to)?;
    // (the sheet has its faces chain by chain, in the way of each)
    let mut sides = Vec::with_capacity(count);
    let mut first = 0;
    for chain in &chains {
        sides.push(first..first + chain.len());
        first += chain.len();
    }
    if first != part.faces.len() {
        return Err(WireError::Open);
    }
    let (low, high) = (from.min(to), from.max(to));
    let ring = |k: usize, top: bool| {
        let side = |f: usize| {
            let of = &part.faces[f].loops[0].coedges;
            CoEdge {
                edge: of[if top { 2 } else { 0 }].edge.clone(),
                forward: top,
            }
        };
        let mut coedges: Vec<CoEdge> = sides[k].clone().map(side).collect();
        if !top {
            coedges.reverse();
        }
        Loop { coedges }
    };
    let mut ends = Vec::new();
    for k in (0..count).filter(|k| around[*k].len().is_multiple_of(2)) {
        let mut own = vec![k];
        own.extend(
            (0..count)
                .filter(|h| around[*h].len() == around[k].len() + 1 && around[*h].contains(&k)),
        );
        for top in [false, true] {
            let (d, z) = if top { (high, n) } else { (low, n * -1.0) };
            ends.push(Face {
                surface: Surface::Plane(Frame::new(plane.o + dir * d, z, plane.x)),
                same_sense: true,
                loops: own.iter().map(|k| ring(*k, top)).collect(),
            });
        }
    }
    part.faces.extend(ends);
    part.name = "extruded".into();
    // it closes, and nothing of it runs through the rest
    let params = crate::TessParams::for_part(&part);
    let (mut mesh, report) = crate::tessellate_part(&part, &params);
    let size = part.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
    mesh.weld(1e-7 * size);
    if report.failed_faces > 0 || nurbix_mesh::heal::self_intersections(&mesh) > 0 {
        return Err(WireError::Cross);
    }
    if !mesh.is_closed() || mesh.signed_volume() <= 0.0 {
        return Err(WireError::Open);
    }
    Ok(part)
}

/// The curves put end to end: each chain in the way of its first curve, those after it turned
/// to follow. Where more than two meet a chain ends.
pub fn chains(edges: &[Arc<Edge>]) -> Vec<Vec<Edge>> {
    let size = edges
        .iter()
        .flat_map(|e| [e.start, e.end])
        .map(|p| (p - edges[0].start).length())
        .fold(1e-3, f64::max);
    let near = |a: Vec3, b: Vec3| (a - b).length() < 1e-6 * size;
    let ends_at = |p: Vec3| -> Vec<(usize, bool)> {
        let of = edges.iter().enumerate();
        of.flat_map(|(i, e)| [(i, false, e.start), (i, true, e.end)])
            .filter(|(_, _, q)| near(*q, p))
            .map(|(i, end, _)| (i, end))
            .collect()
    };
    let mut used = vec![false; edges.len()];
    let mut out = Vec::new();
    for i in 0..edges.len() {
        if used[i] {
            continue;
        }
        used[i] = true;
        let mut chain = std::collections::VecDeque::from([(*edges[i]).clone()]);
        let closed = near(edges[i].start, edges[i].end);
        // (a closed curve is a chain by itself)
        let ways: &[bool] = if closed { &[] } else { &[false, true] };
        for &back in ways {
            loop {
                let p = if back {
                    chain[0].start
                } else {
                    chain[chain.len() - 1].end
                };
                let here = ends_at(p);
                let next = here.iter().find(|(j, _)| !used[*j]);
                let (Some(&(j, end)), 2) = (next, here.len()) else {
                    break;
                };
                used[j] = true;
                // (its far end goes on: forwards where its start is here)
                let e = if end != back {
                    reversed(&edges[j])
                } else {
                    (*edges[j]).clone()
                };
                if back {
                    chain.push_front(e);
                } else {
                    chain.push_back(e);
                }
            }
        }
        out.push(chain.into());
    }
    out
}

/// The curves that run smoothly on from curve `of` both ways, end to end, it among them.
pub fn smooth_run(edges: &[Arc<Edge>], of: usize) -> Vec<Edge> {
    let Some(own) = edges.get(of) else {
        return Vec::new();
    };
    let mine = |e: &Edge| {
        let same = |a: Vec3, b: Vec3| (a - b).length() < 1e-9;
        let mid = |e: &Edge| at(e, 0.5);
        same(mid(e), mid(own))
            && (same(e.start, own.start) && same(e.end, own.end)
                || same(e.start, own.end) && same(e.end, own.start))
    };
    for chain in chains(edges) {
        let Some(k) = chain.iter().position(mine) else {
            continue;
        };
        let n = chain.len();
        let on = |a: &Edge, b: &Edge| {
            let (p, q) = (a.end_tangents().1, b.end_tangents().0);
            p.cross(q).length() < SMOOTH && p.dot(q) > 0.0
        };
        let ring = n > 1 && (chain[0].start - chain[n - 1].end).length() < 1e-6;
        // back to where it turns, then forwards
        let mut first = k;
        let mut count = 1;
        while count < n {
            let before = if first > 0 {
                first - 1
            } else if ring {
                n - 1
            } else {
                break;
            };
            if !on(&chain[before], &chain[first]) {
                break;
            }
            first = before;
            count += 1;
        }
        let mut last = k;
        while count < n {
            let after = if last + 1 < n {
                last + 1
            } else if ring {
                0
            } else {
                break;
            };
            if !on(&chain[last], &chain[after]) {
                break;
            }
            last = after;
            count += 1;
        }
        return (0..count).map(|i| chain[(first + i) % n].clone()).collect();
    }
    vec![(**own).clone()]
}

fn size_of(parts: &[&Part]) -> f64 {
    parts
        .iter()
        .filter_map(|p| p.bounds())
        .map(|(lo, hi)| (hi - lo).length())
        .fold(1e-3, f64::max)
}

/// From where to where a sheet out of `edges` along `dir` must go to pass through all of
/// `part`.
fn reach(edges: &[Arc<Edge>], part: &Part, dir: Vec3) -> Option<(f64, f64)> {
    let (lo, hi) = part.bounds()?;
    let (mut a, mut b) = (f64::MAX, f64::MIN);
    for k in 0..8 {
        let p = Vec3::new(
            if k & 1 == 0 { lo.x } else { hi.x },
            if k & 2 == 0 { lo.y } else { hi.y },
            if k & 4 == 0 { lo.z } else { hi.z },
        );
        (a, b) = (a.min(p.dot(dir)), b.max(p.dot(dir)));
    }
    let own = edges
        .iter()
        .flat_map(|e| (0..=16).map(move |k| at(e, k as f64 / 16.0).dot(dir)));
    let (mut c, mut d) = (f64::MAX, f64::MIN);
    for x in own {
        (c, d) = (c.min(x), d.max(x));
    }
    // (the box is round the edges alone: a face may bulge past it)
    let more = 0.6 * (hi - lo).length() + 1.0;
    Some((a - d - more, b - c + more))
}

fn met(c: &crate::ssi::SsiCurve) -> Option<Edge> {
    let (a, b) = (*c.points.first()?, *c.points.last()?);
    let b = if c.closed { a } else { b };
    Some(Edge::spanning(c.curve.clone(), a, b, c.range.0, c.range.1))
}

/// The curves `edges` laid onto `part` along `dir`, both ways (none: square to the plane they
/// lie in). `all`: on every face they come to, else on the first alone.
pub fn project(
    edges: &[Arc<Edge>],
    part: &Part,
    dir: Option<Vec3>,
    all: bool,
) -> Result<Vec<Edge>, WireError> {
    if edges.is_empty() {
        return Err(WireError::Empty);
    }
    let dir = match dir {
        Some(d) => unit(d).ok_or(WireError::NoPlane)?,
        None => normal_of(edges).ok_or(WireError::NoPlane)?,
    };
    let (from, to) = reach(edges, part, dir).ok_or(WireError::Misses)?;
    let mut out = Vec::new();
    for e in edges {
        let sheet = Part {
            faces: vec![sheet_face(e, dir, from, to)?],
            ..Default::default()
        };
        let tol = 1e-5 * size_of(&[part]);
        // where along the curve each lies, and how far off it, at some of its points
        let place = |p: Vec3| -> (f64, f64) {
            let flat = |q: Vec3| q - dir * q.dot(dir);
            let off = |t: f64| (flat(at(e, t)) - flat(p)).length();
            let k = (0..=64)
                .min_by(|a, b| off(*a as f64 / 64.0).total_cmp(&off(*b as f64 / 64.0)))
                .unwrap_or(0) as f64;
            let (mut lo, mut hi) = (((k - 1.0) / 64.0).max(0.0), ((k + 1.0) / 64.0).min(1.0));
            for _ in 0..60 {
                let (x, y) = (lo + (hi - lo) / 3.0, hi - (hi - lo) / 3.0);
                if off(x) < off(y) {
                    hi = y;
                } else {
                    lo = x;
                }
            }
            let t = 0.5 * (lo + hi);
            (t, (p - at(e, t)).dot(dir))
        };
        struct Piece {
            edge: Edge,
            at: [(f64, f64); 5],
        }
        let mut pieces: Vec<Piece> = intersect_parts(&sheet, part, tol)
            .iter()
            .filter_map(|c| met(&c.curve))
            // (a wall along the direction is met in a line that shows as a point)
            .filter(|e| {
                (0..8).any(|k| {
                    let step = at(e, (k + 1) as f64 / 8.0) - at(e, k as f64 / 8.0);
                    step.cross(dir).length() > 1e-4 * step.length()
                })
            })
            .map(|edge| {
                let at = [0.02, 0.25, 0.5, 0.75, 0.98].map(|t| place(at(&edge, t)));
                Piece { edge, at }
            })
            .collect();
        // the same curve again (along the border of two faces) once
        let mut k = 0;
        while k < pieces.len() {
            let mids = |p: &Piece| [0.02, 0.5, 0.98].map(|t| at(&p.edge, t));
            let m = mids(&pieces[k]);
            let twice = pieces[..k].iter().any(|p| {
                let q = mids(p);
                let gap = |a: usize, b: usize| (m[a] - q[b]).length() < 20.0 * tol;
                gap(1, 1) && (gap(0, 0) && gap(2, 2) || gap(0, 2) && gap(2, 0))
            });
            if twice {
                pieces.remove(k);
            } else {
                k += 1;
            }
        }
        if !all {
            let hidden = |i: usize| {
                let (t, d) = pieces[i].at[2];
                pieces.iter().enumerate().any(|(j, p)| {
                    let (mut lo, mut hi) = (f64::MAX, f64::MIN);
                    p.at.iter()
                        .for_each(|a| (lo, hi) = (lo.min(a.0), hi.max(a.0)));
                    if j == i || t < lo || t > hi {
                        return false;
                    }
                    // how far off the other is there
                    let near = p.at.windows(2).find(|w| (w[0].0 - t) * (w[1].0 - t) <= 0.0);
                    let off = near.map_or(p.at[2].1, |w| {
                        let part = (t - w[0].0) / (w[1].0 - w[0].0);
                        let part = if part.is_finite() { part } else { 0.5 };
                        w[0].1 + (w[1].1 - w[0].1) * part
                    });
                    off.abs() + 10.0 * tol < d.abs()
                })
            };
            let keep: Vec<bool> = (0..pieces.len()).map(|i| !hidden(i)).collect();
            let mut keep = keep.into_iter();
            pieces.retain(|_| keep.next().unwrap_or(true));
        }
        // in the order and the way of the curve
        for p in &mut pieces {
            if p.at[4].0 < p.at[0].0 && (p.at[4].0 - p.at[0].0).abs() < 0.9 {
                p.edge = reversed(&p.edge);
            }
        }
        pieces.sort_by(|a, b| a.at[2].0.total_cmp(&b.at[2].0));
        out.extend(pieces.into_iter().map(|p| p.edge));
    }
    if out.is_empty() {
        return Err(WireError::Misses);
    }
    Ok(joined(out))
}

/// Ends that meet within rounding put on one another.
fn joined(mut edges: Vec<Edge>) -> Vec<Edge> {
    let size = edges
        .iter()
        .map(|e| (e.start - edges[0].start).length() + (e.end - e.start).length())
        .fold(1e-3, f64::max);
    let mut seen: Vec<Vec3> = Vec::new();
    for e in &mut edges {
        for p in [&mut e.start, &mut e.end] {
            match seen.iter().find(|q| (**q - *p).length() < 1e-5 * size) {
                Some(q) => *p = *q,
                None => seen.push(*p),
            }
        }
    }
    edges
}

/// The curves in which the faces of `a` and `b` meet.
pub fn intersection(a: &Part, b: &Part) -> Result<Vec<Edge>, WireError> {
    let tol = (1e-5 * size_of(&[a, b])).max(1e-6);
    let found: Vec<Edge> = intersect_parts(a, b, tol)
        .iter()
        .filter_map(|c| met(&c.curve))
        .collect();
    if found.is_empty() {
        return Err(WireError::Apart);
    }
    Ok(joined(found))
}

/// The curve that looks like `a` seen square to its plane and like `b` seen square to its
/// own.
pub fn combined(a: &[Arc<Edge>], b: &[Arc<Edge>]) -> Result<Vec<Edge>, WireError> {
    let whole = |e: &[Arc<Edge>]| Part {
        wires: e.to_vec(),
        ..Default::default()
    };
    let (na, nb) = match (normal_of(a), normal_of(b)) {
        (Some(a), Some(b)) => (a, b),
        _ => return Err(WireError::NoPlane),
    };
    if na.cross(nb).length() < 1e-6 {
        return Err(WireError::Along);
    }
    let sheet_of = |e: &[Arc<Edge>], other: &[Arc<Edge>], n: Vec3| {
        let (from, to) = reach(e, &whole(other), n).ok_or(WireError::Empty)?;
        sheet(e, n, from, to)
    };
    intersection(&sheet_of(a, b, na)?, &sheet_of(b, a, nb)?)
}

/// The stretches of the parameter line of face `f` at the share `share` of the way across it
/// that lie on the face, and the other parameter, held along them.
fn iso_spans(
    f: &crate::topo::Face,
    along_u: bool,
    share: f64,
    size: f64,
) -> Option<(f64, Vec<[f64; 2]>)> {
    let [u0, u1, v0, v1] = face_range(f);
    let outline = crate::tess::face_outline(f, 1e-5 * size)?;
    let ((from, to), (lo, hi)) = if along_u {
        ((u0, u1), (v0, v1))
    } else {
        ((v0, v1), (u0, u1))
    };
    let held = lo + (hi - lo) * share.clamp(0.0, 1.0);
    // (just inside at its very border)
    let look = held.clamp(lo + 1e-7 * (hi - lo), hi - 1e-7 * (hi - lo));
    let turn = |q: &[f64; 2]| if along_u { (q[0], q[1]) } else { (q[1], q[0]) };
    let mut cuts: Vec<f64> = Vec::new();
    for l in outline.iter() {
        for k in 0..l.len() {
            let ((s, a), (t, b)) = (turn(&l[k]), turn(&l[(k + 1) % l.len()]));
            if (a > look) != (b > look) {
                cuts.push((s + (t - s) * (look - a) / (b - a)).clamp(from, to));
            }
        }
    }
    cuts.sort_by(f64::total_cmp);
    let long = |w: &[f64]| w[1] - w[0] >= 1e-9 * (to - from);
    let spans = cuts.chunks_exact(2).filter(|w| long(w));
    Some((held, spans.map(|w| [w[0], w[1]]).collect()))
}

/// The parameter line of face `face` that runs along `u` (or along `v`) the share `share` of
/// the way across it (0 to 1), as far as the face goes.
pub fn iso(part: &Part, face: usize, along_u: bool, share: f64) -> Result<Vec<Edge>, WireError> {
    let f = part.faces.get(face).ok_or(WireError::Face)?;
    let size = size_of(&[part]);
    let (held, spans) = iso_spans(f, along_u, share, size).ok_or(WireError::Face)?;
    let point = |t: f64| {
        if along_u {
            f.surface.point(t, held)
        } else {
            f.surface.point(held, t)
        }
    };
    let mut out = Vec::new();
    for w in spans {
        if let Some(e) = curve_within(&|x| point(w[0] + (w[1] - w[0]) * x), 1e-6 * size) {
            out.push(e);
        }
    }
    if out.is_empty() {
        return Err(WireError::Face);
    }
    Ok(out)
}

/// The curve `p` goes along from 0 to 1, within `tol`: a line where it is one, else a spline.
fn curve_within(p: &dyn Fn(f64) -> Vec3, tol: f64) -> Option<Edge> {
    let (a, b) = (p(0.0), p(1.0));
    let straight = (1..16).all(|k| {
        let q = p(k as f64 / 16.0) - a;
        let d = b - a;
        (q - d * (q.dot(d) / d.dot(d).max(1e-300))).length() < 0.1 * tol
    });
    if straight {
        return ((b - a).length() > tol).then(|| line(a, b));
    }
    let mut n = 16;
    loop {
        let pts: Vec<Vec3> = (0..=n).map(|k| p(k as f64 / n as f64)).collect();
        let at: Vec<f64> = (0..=n).map(|k| k as f64 / n as f64).collect();
        let c = nurbix_nurbs::fit::interpolate_curve_at(&pts, &at, 3).ok()?;
        let off = (0..n)
            .map(|k| (k as f64 + 0.5) / n as f64)
            .map(|t| (c.point_at(t) - p(t)).length())
            .fold(0.0, f64::max);
        if off <= tol || n >= 256 {
            return Some(spline(c));
        }
        n *= 2;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::primitives::{box_part, cylinder_part, sphere_part};
    use crate::{tessellate_part, TessParams, Xform};

    fn v(x: f64, y: f64, z: f64) -> Vec3 {
        Vec3::new(x, y, z)
    }

    fn arcs(e: Vec<Edge>) -> Vec<Arc<Edge>> {
        e.into_iter().map(Arc::new).collect()
    }

    fn circle(o: Vec3, z: Vec3, r: f64) -> Edge {
        let frame = Frame::new(
            o,
            z,
            if z.x.abs() < 0.9 {
                v(1.0, 0.0, 0.0)
            } else {
                v(0.0, 1.0, 0.0)
            },
        );
        let p = frame.at(r, 0.0, 0.0);
        Edge::spanning(Curve::Circle { frame, radius: r }, p, p, 0.0, TAU)
    }

    fn long(e: &[Edge]) -> f64 {
        e.iter()
            .map(|e| {
                (0..400)
                    .map(|k| (at(e, (k + 1) as f64 / 400.0) - at(e, k as f64 / 400.0)).length())
                    .sum::<f64>()
            })
            .sum()
    }

    #[test]
    fn a_sketch_left_as_curves_keeps_every_kind() {
        let mut sk = Sketch::default();
        let p = [
            [0.0, 0.0],
            [10.0, 0.0],
            [10.0, 5.0],
            [15.0, 5.0],
            [20.0, 9.0],
            [26.0, 4.0],
        ]
        .map(|p| sk.add_point(p[0], p[1]));
        sk.add_line(p[0], p[1]);
        sk.add_arc(p[2], p[1], p[3]);
        sk.add_spline(vec![p[3], p[4], p[5]]);
        let c = sk.add_point(50.0, 0.0);
        sk.add_circle(c, 3.0);
        let plane = Frame::new(v(0.0, 0.0, 7.0), v(0.0, -1.0, 0.0), v(1.0, 0.0, 0.0));
        let e = sketch_curves(&sk, &plane);
        assert_eq!(e.len(), 4);
        for e in &e {
            assert!((at(e, 0.0) - e.start).length() < 1e-9);
            assert!((at(e, 1.0) - e.end).length() < 1e-9);
            assert!((0..=8).all(|k| at(e, k as f64 / 8.0).y.abs() < 1e-9));
        }
        assert!((long(&e[1..2]) - 5.0 * TAU / 4.0).abs() < 1e-3);
        // the arc runs into the line and the spline with a corner or without
        let chain = &chains(&arcs(e))[0];
        assert_eq!(chain.len(), 3);
    }

    #[test]
    fn splines_go_through_their_points() {
        let pts = [
            v(0.0, 0.0, 0.0),
            v(5.0, 3.0, 2.0),
            v(9.0, 0.0, 6.0),
            v(3.0, -4.0, 4.0),
        ];
        for closed in [false, true] {
            let e = through(&pts, closed, [None; 2]).unwrap();
            for p in pts {
                assert!((e.curve.point(e.curve.inverse(p)) - p).length() < 1e-9);
            }
            assert_eq!((e.start - e.end).length() < 1e-12, closed);
        }
        let c = circle(v(1.0, 2.0, 3.0), v(0.0, 0.6, 0.8), 5.0);
        let (lo, hi) = bounds(&arcs(vec![c])).unwrap();
        assert!((lo - v(-4.0, -2.0, 0.0)).length() < 1e-9, "{lo:?}");
        assert!((hi - v(6.0, 6.0, 6.0)).length() < 1e-9, "{hi:?}");
        let e = through(&pts[..2], false, [Some(v(0.0, 0.0, 3.0)), None]).unwrap();
        assert!(e.end_tangents().0.cross(v(0.0, 0.0, 1.0)).length() < 1e-9);
        assert_eq!(
            through(&[pts[0], pts[0]], false, [None; 2]).unwrap_err(),
            WireError::Points
        );
    }

    #[test]
    fn curves_laid_onto_a_body_lie_on_it() {
        // a circle onto a cylinder lying across: on the near side, or on both
        let across = cylinder_part(10.0, 60.0).transformed(&Xform::from_frames(
            &Frame::world(),
            &Frame::new(v(-30.0, 0.0, 0.0), v(1.0, 0.0, 0.0), v(0.0, 1.0, 0.0)),
        ));
        let c = arcs(vec![circle(v(0.0, 0.0, 30.0), v(0.0, 0.0, 1.0), 5.0)]);
        let one = project(&c, &across, None, false).unwrap();
        let both = project(&c, &across, None, true).unwrap();
        assert!((long(&both) - 2.0 * long(&one)).abs() < 1e-2);
        for e in &one {
            for k in 0..=40 {
                let p = at(e, k as f64 / 40.0);
                assert!((p.y.hypot(p.z) - 10.0).abs() < 1e-3 && p.z > 0.0, "{p:?}");
                assert!((p.x.hypot(p.y) - 5.0).abs() < 1e-3, "{p:?}");
            }
        }
        // a line over the edge of a box: down on its top alone
        let b = box_part(20.0, 20.0, 5.0);
        let l = arcs(vec![line(v(-5.0, 10.0, 9.0), v(15.0, 12.0, 9.0))]);
        let e = project(&l, &b, Some(v(0.0, 0.0, 1.0)), false).unwrap();
        assert_eq!(e.len(), 1);
        assert!(
            (e[0].start - v(0.0, 10.5, 5.0)).length() < 1e-6,
            "{:?}",
            e[0].start
        );
        assert!(
            (e[0].end - v(15.0, 12.0, 5.0)).length() < 1e-6,
            "{:?}",
            e[0].end
        );
        assert_eq!(
            project(&l, &b, None, false).unwrap_err(),
            WireError::NoPlane
        );
        let off = arcs(vec![line(v(-5.0, 90.0, 9.0), v(15.0, 90.0, 9.0))]);
        let missed = project(&off, &b, Some(v(0.0, 0.0, 1.0)), false);
        assert_eq!(missed.unwrap_err(), WireError::Misses);
    }

    #[test]
    fn two_views_make_the_curve_between_them() {
        // a circle seen from the top, a slope seen from the front: a tilted ellipse
        let top = arcs(vec![circle(v(0.0, 0.0, 50.0), v(0.0, 0.0, 1.0), 8.0)]);
        let front = arcs(vec![
            line(v(-10.0, -70.0, 0.0), v(0.0, -70.0, 2.0)),
            line(v(0.0, -70.0, 2.0), v(10.0, -70.0, 8.0)),
        ]);
        let e = combined(&top, &front).unwrap();
        for e in &e {
            for k in 0..=20 {
                let p = at(e, k as f64 / 20.0);
                let z = if p.x < 0.0 {
                    2.0 + 0.2 * p.x
                } else {
                    2.0 + 0.6 * p.x
                };
                assert!((p.x.hypot(p.y) - 8.0).abs() < 1e-4, "{p:?}");
                assert!((p.z - z).abs() < 1e-4, "{p:?}");
            }
        }
        let chain = chains(&arcs(e));
        assert_eq!(chain.len(), 1);
    }

    #[test]
    fn bodies_meet_in_curves() {
        let e = intersection(&sphere_part(10.0), &box_part(30.0, 30.0, 6.0)).unwrap();
        assert!(e.iter().all(|e| (e.start.length() - 10.0).abs() < 1e-6));
        let far = box_part(1.0, 1.0, 1.0).transformed(&Xform::translation(v(50.0, 0.0, 0.0)));
        assert_eq!(
            intersection(&sphere_part(10.0), &far).unwrap_err(),
            WireError::Apart
        );
    }

    #[test]
    fn the_smooth_run_stops_at_corners() {
        let mut e = vec![
            line(v(0.0, 0.0, 0.0), v(10.0, 0.0, 0.0)),
            line(v(20.0, 0.0, 0.0), v(10.0, 0.0, 0.0)),
            line(v(20.0, 0.0, 0.0), v(20.0, 9.0, 0.0)),
        ];
        let run = smooth_run(&arcs(e.clone()), 1);
        assert_eq!(run.len(), 2);
        assert!((run[0].end - run[1].start).length() < 1e-12);
        e.swap(0, 2);
        assert_eq!(smooth_run(&arcs(e.clone()), 0).len(), 1);
        assert_eq!(smooth_run(&arcs(e), 2).len(), 2);
    }

    #[test]
    fn sheets_and_lines_of_faces() {
        let c = arcs(vec![circle(v(0.0, 0.0, 0.0), v(0.0, 0.0, 1.0), 5.0)]);
        let s = sheet(&c, v(0.0, 0.0, 2.0), 0.0, 12.0).unwrap();
        let (m, rep) = tessellate_part(&s, &TessParams::for_part(&s));
        assert_eq!(rep.failed_faces, 0);
        assert!((m.surface_area() - TAU * 5.0 * 12.0).abs() < 2.0);
        // a bent path: three faces that share their borders
        let spl = through(
            &[v(20.0, 5.0, 0.0), v(25.0, 9.0, 0.0), v(33.0, 5.0, 0.0)],
            false,
            [None; 2],
        );
        let path = arcs(vec![
            line(v(0.0, 0.0, 0.0), v(10.0, 0.0, 0.0)),
            line(v(20.0, 5.0, 0.0), v(10.0, 0.0, 0.0)),
            spl.unwrap(),
        ]);
        let s = sheet(&path, v(0.0, 0.0, 1.0), -2.0, 4.0).unwrap();
        assert_eq!((s.faces.len(), s.edges().len()), (3, 10));
        assert_eq!(
            tessellate_part(&s, &TessParams::for_part(&s))
                .1
                .failed_faces,
            0
        );
        let along = arcs(vec![line(v(0.0, 0.0, 0.0), v(0.0, 0.0, 5.0))]);
        assert_eq!(
            sheet(&along, v(0.0, 0.0, 1.0), 0.0, 1.0).unwrap_err(),
            WireError::Along
        );
        // lines of a cylinder's side: a ring, and a straight one
        let part = cylinder_part(5.0, 20.0);
        let side = part
            .faces
            .iter()
            .position(|f| matches!(f.surface, Surface::Cylinder { .. }));
        let ring = iso(&part, side.unwrap(), true, 0.25).unwrap();
        assert!((long(&ring) - TAU * 5.0).abs() < 1e-2);
        assert!((ring[0].start.z - 5.0).abs() < 1e-6);
        let up = iso(&part, side.unwrap(), false, 0.5).unwrap();
        assert!((long(&up) - 20.0).abs() < 1e-3);
    }

    #[test]
    fn closed_flat_curves_make_a_solid() {
        use std::f64::consts::PI;
        let v = Vec3::new;
        let ring = |x: f64, r: f64| {
            let frame = Frame::new(v(x, 0.0, 0.0), v(0.0, 0.0, 1.0), v(1.0, 0.0, 0.0));
            let curve = Curve::Circle { frame, radius: r };
            let p = curve.point(0.0);
            Arc::new(Edge::spanning(curve, p, p, 0.0, 2.0 * PI))
        };
        let side = |a: Vec3, b: Vec3| Arc::new(line(a, b));
        let measured = |p: &Part| {
            let (mesh, tags, _) =
                crate::tess::tessellate_part_tagged(p, &crate::TessParams::for_part(p));
            crate::mass_props(p, &mesh, &tags).volume
        };
        let up = v(0.0, 0.0, 1.0);
        // a disc in the hole of a ring, and a plate beside them drawn the wrong way round, one
        // of its sides against the others
        let c = [
            v(20.0, -5.0, 0.0),
            v(20.0, 5.0, 0.0),
            v(30.0, 5.0, 0.0),
            v(30.0, -5.0, 0.0),
        ];
        let mut all = vec![ring(0.0, 10.0), ring(0.0, 6.0), ring(1.0, 3.0)];
        all.extend([
            side(c[0], c[1]),
            side(c[2], c[1]),
            side(c[2], c[3]),
            side(c[3], c[0]),
        ]);
        assert!(encloses(&all));
        for (dir, from, to) in [(up, 0.0, 4.0), (up, 3.0, -1.0), (up * -2.0, 1.0, 5.0)] {
            let p = solid(&all, dir, from, to).unwrap();
            assert_eq!(p.faces.len(), 7 + 6);
            let want = 4.0 * (PI * (100.0 - 36.0 + 9.0) + 100.0);
            assert!(
                (measured(&p) - want).abs() < 1e-6 * want,
                "{}",
                measured(&p)
            );
        }
        // leaning: as high, as much of it
        let p = solid(&all[..1], v(1.0, 0.0, 1.0), 0.0, 2.0f64.sqrt() * 4.0).unwrap();
        let off = measured(&p) - 400.0 * PI;
        assert!(off.abs() < 1e-5 * 400.0 * PI, "{off}");
        // open, crossing, and along the plane
        assert!(!encloses(&all[3..5]));
        assert_eq!(solid(&all[3..5], up, 0.0, 1.0).err(), Some(WireError::Open));
        let two = [ring(0.0, 10.0), ring(8.0, 5.0)];
        assert_eq!(solid(&two, up, 0.0, 1.0).err(), Some(WireError::Cross));
        assert_eq!(
            solid(&two[..1], v(1.0, 0.0, 0.0), 0.0, 1.0).err(),
            Some(WireError::Along)
        );
    }
}
