//! Sketch data model: constrained 2D geometry on a plane, and its conversion to B-Rep profiles.

pub use nurbix_brep::sketch2d::*;
use nurbix_brep::{extrude, revolve, Frame, Loop2, Part, Profile, ProfileAxis, Seg2};
use nurbix_nurbs::Vec3;
use nurbix_solver::{Line, Pt, Sketch};
use std::f64::consts::TAU;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SketchPlane {
    Xy,
    Xz,
    Yz,
    /// Any plane (e.g. a face of a solid): origin, outward normal and the sketch X direction.
    Custom {
        origin: [f64; 3],
        normal: [f64; 3],
        x: [f64; 3],
    },
}

impl SketchPlane {
    pub const ALL: [SketchPlane; 3] = [SketchPlane::Xy, SketchPlane::Xz, SketchPlane::Yz];

    pub fn label(self) -> &'static str {
        match self {
            SketchPlane::Xy => "XY (top)",
            SketchPlane::Xz => "XZ (front)",
            SketchPlane::Yz => "YZ (right)",
            SketchPlane::Custom { .. } => "Face plane",
        }
    }

    /// Sketch X/Y axes in world space, extrusion along the plane normal.
    pub fn frame(self) -> Frame {
        if let SketchPlane::Custom { origin, normal, x } = self {
            let v = |a: [f64; 3]| Vec3::new(a[0], a[1], a[2]);
            return Frame::new(v(origin), v(normal), v(x));
        }
        let (x, y) = match self {
            SketchPlane::Custom { .. } => unreachable!(),
            SketchPlane::Xy => (Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 1.0, 0.0)),
            SketchPlane::Xz => (Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 0.0, 1.0)),
            SketchPlane::Yz => (Vec3::new(0.0, 1.0, 0.0), Vec3::new(0.0, 0.0, 1.0)),
        };
        Frame::new(Vec3::ZERO, x.cross(y), x)
    }
}

#[derive(Clone, Debug)]
pub struct SketchData {
    pub sk: Sketch,
    pub plane: SketchPlane,
    /// Optional 3D sweep path (plane coordinates: x, y, and z along the plane normal) that
    /// replaces the sketch's open chain for a Sweep.
    pub path3: Vec<[f64; 3]>,
    /// Optional sweep path along model edges (plane coordinates), followed point by point
    /// rather than smoothed, that replaces both of the others; it turns sharply at the points
    /// listed in `edge_corners`.
    pub edge_path: Vec<[f64; 3]>,
    pub edge_corners: Vec<usize>,
    /// A hole made to a standard (Modify ▸ Hole…): the sketch is made from it.
    pub hole: Option<crate::hole::HoleSpec>,
    /// The face it was drawn on, which it moves with.
    pub on: Option<crate::seat::On>,
    /// What it lies on when that is not the body it is used on: a face of another body, a
    /// reference plane.
    pub base: Option<crate::place::Base>,
    /// Where its extrusion ends.
    pub end: crate::seat::End,
}

impl SketchData {
    pub fn new(plane: SketchPlane) -> Self {
        Self {
            sk: Sketch::new(),
            plane,
            path3: Vec::new(),
            edge_path: Vec::new(),
            edge_corners: Vec::new(),
            hole: None,
            on: None,
            base: None,
            end: Default::default(),
        }
    }

    pub fn is_empty(&self) -> bool {
        self.sk.num_lines() == 0 && self.sk.num_circles() == 0
    }
}

/// Operation that turns a sketch into a solid.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SketchOp {
    Extrude {
        depth: f64,
    },
    /// Revolve about a sketch axis through the origin; `angle` in degrees (360 = full turn).
    Revolve {
        axis: ProfileAxis,
        angle: f64,
    },
    /// Extrusion whose far section is scaled by `scale` and twisted by `twist` degrees.
    Loft {
        depth: f64,
        scale: f64,
        twist: f64,
    },
    /// Open-topped container: extrusion hollowed with side `wall` and bottom `floor` thickness.
    Shell {
        depth: f64,
        wall: f64,
        floor: f64,
    },
    /// Extrusion with side walls drafted by `angle` degrees (positive narrows towards the end).
    Draft {
        depth: f64,
        angle: f64,
    },
    /// Closed loops swept along a helix about the sketch's Y axis (x = distance from the axis):
    /// `pitch` advance per turn, `turns` number of turns (springs, coils, threads).
    Helix {
        pitch: f64,
        turns: f64,
    },
    /// Closed loops of the sketch (drawn around the path start: sketch X = sideways to the left
    /// of the path, sketch Y = up) swept along the sketch's open line/arc chain.
    /// The section turns by `twist` degrees about the path and scales to `scale` at its end.
    Sweep {
        twist: f64,
        scale: f64,
        /// Climb along the plane normal over the whole path (0 = flat path).
        rise: f64,
    },
    /// Tube of `radius` (hollow when `wall > 0`) along the sketch's open line/arc chain.
    Pipe {
        radius: f64,
        wall: f64,
    },
    /// A welded frame: a member of the standard section `section` (an index into
    /// [`SECTIONS`]) along every line of the sketch, mitred where two meet, its section
    /// upright to the sketch plane.
    Weldment {
        section: usize,
    },
    /// A roof over each closed loop: its straight skeleton's faces lifted to lean at `angle`
    /// degrees from the sketch plane (hips and ridges where they meet).
    Roof {
        angle: f64,
    },
    /// The closed loops as flat faces: a sketch as it is drawn, for a loft to go through.
    Flat,
    /// What is drawn left as curves in space, open or closed.
    Curves,
    /// A rib: the sketch's open chain, drawn from wall to wall of the body it stands on, fills
    /// the gap between them up to the body, `thickness` thick about the sketch plane (built
    /// with the body, see [`rib_part`]).
    Rib {
        thickness: f64,
    },
}

// (the sketch-to-profile code lives in nurbix_brep::sketch2d)

/// Lines meeting at point `p` (as `(line, other end point)`).
fn lines_at(sk: &Sketch, p: Pt) -> Vec<(Line, Pt)> {
    (0..sk.num_lines())
        .filter_map(|i| {
            let l = Line(i);
            let (a, b) = sk.line_points(l);
            (a == p).then_some((l, b)).or((b == p).then_some((l, a)))
        })
        .collect()
}

/// The open ends of the sketch's curves (a point only one line, arc or spline end meets,
/// coincidences counted as shared points) within `tol` of one another joined by coincidences,
/// nearest first; how many were joined and how many ends stay open. What an imported drawing
/// needs where its outlines do not quite meet (FreeCAD's sketch validation does the same).
pub fn close_gaps(sk: &mut Sketch, tol: f64) -> (usize, usize) {
    let open = open_ends(sk);
    let mut pairs: Vec<(f64, Pt, Pt)> = Vec::new();
    for (i, &a) in open.iter().enumerate() {
        for &b in &open[i + 1..] {
            let (p, q) = (sk.point(a), sk.point(b));
            let d = (p[0] - q[0]).hypot(p[1] - q[1]);
            if d <= tol {
                pairs.push((d, a, b));
            }
        }
    }
    pairs.sort_by(|x, y| x.0.total_cmp(&y.0));
    let mut done = std::collections::HashSet::new();
    let mut joined = 0;
    for (_, a, b) in pairs {
        if done.contains(&a) || done.contains(&b) {
            continue;
        }
        done.insert(a);
        done.insert(b);
        sk.add_constraint(nurbix_solver::Constraint::Coincident(a, b));
        joined += 1;
    }
    let _ = sk.solve();
    (joined, open_ends(sk).len())
}

/// The circle through three points: its centre and radius (`None` when they are in a line).
pub fn circle_through(a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> Option<([f64; 2], f64)> {
    let d = 2.0 * (a[0] * (b[1] - c[1]) + b[0] * (c[1] - a[1]) + c[0] * (a[1] - b[1]));
    let scale = [a, b, c]
        .iter()
        .flat_map(|p| [p[0].abs(), p[1].abs()])
        .fold(1.0f64, f64::max);
    if d.abs() <= 1e-12 * scale * scale {
        return None;
    }
    let sq = |p: [f64; 2]| p[0] * p[0] + p[1] * p[1];
    let ux = (sq(a) * (b[1] - c[1]) + sq(b) * (c[1] - a[1]) + sq(c) * (a[1] - b[1])) / d;
    let uy = (sq(a) * (c[0] - b[0]) + sq(b) * (a[0] - c[0]) + sq(c) * (b[0] - a[0])) / d;
    let o = [ux, uy];
    Some((o, (a[0] - o[0]).hypot(a[1] - o[1])))
}

/// An arc from `a` to `b` through `via` (its centre a new point); arcs run anticlockwise,
/// so when `via` is on the clockwise side the ends are taken the other way round.
pub fn add_arc3(
    sk: &mut Sketch,
    a: Pt,
    b: Pt,
    via: [f64; 2],
) -> Result<nurbix_solver::ArcId, String> {
    let (pa, pb) = (sk.point(a), sk.point(b));
    let (o, _) = circle_through(pa, pb, via).ok_or("the three points are in a line")?;
    let ang = |p: [f64; 2]| (p[1] - o[1]).atan2(p[0] - o[0]);
    let ccw_to = |from: f64, to: f64| (to - from).rem_euclid(TAU);
    // via between a and b going anticlockwise from a?
    let anticlockwise = ccw_to(ang(pa), ang(via)) < ccw_to(ang(pa), ang(pb));
    let c = sk.add_point(o[0], o[1]);
    Ok(if anticlockwise {
        sk.add_arc(c, a, b)
    } else {
        sk.add_arc(c, b, a)
    })
}

/// An arc on from the end `at` of line `l`, tangent to it, to the point `to` (a new point,
/// or `end` when given): kept tangent by a constraint.
pub fn add_tangent_arc(
    sk: &mut Sketch,
    l: Line,
    at: Pt,
    to: [f64; 2],
    end: Option<Pt>,
) -> Result<nurbix_solver::ArcId, String> {
    let (a, b) = sk.line_points(l);
    let other = if a == at {
        b
    } else if b == at {
        a
    } else {
        return Err("the arc starts at an end of the line".into());
    };
    let (p, q) = (sk.point(at), sk.point(other));
    // on along the line from its other end
    let t = {
        let (dx, dy) = (p[0] - q[0], p[1] - q[1]);
        let len = dx.hypot(dy);
        if len <= 0.0 {
            return Err("the line has no length".into());
        }
        [dx / len, dy / len]
    };
    let n = [-t[1], t[0]];
    let chord = [to[0] - p[0], to[1] - p[1]];
    let across = chord[0] * n[0] + chord[1] * n[1];
    let c2 = chord[0] * chord[0] + chord[1] * chord[1];
    if across.abs() <= 1e-9 * c2.sqrt().max(1e-12) {
        return Err("the point is straight on from the line: no arc".into());
    }
    // the centre on the normal at the start, as far as the chord's ends are from it
    let r = c2 / (2.0 * across);
    let o = [p[0] + n[0] * r, p[1] + n[1] * r];
    let e = end.unwrap_or_else(|| sk.add_point(to[0], to[1]));
    let c = sk.add_point(o[0], o[1]);
    // turning left (anticlockwise) from `at` to the point, or right: from the point to `at`
    let arc = if across > 0.0 {
        sk.add_arc(c, at, e)
    } else {
        sk.add_arc(c, e, at)
    };
    sk.add_constraint(nurbix_solver::Constraint::TangentArcLine(l, arc));
    Ok(arc)
}

/// Where the ray from `p` along `d` (unit) first meets another curve of the sketch past `p`
/// (not line `skip`): the distance along it.
fn ray_hit(sk: &Sketch, p: [f64; 2], d: [f64; 2], skip: Line) -> Option<f64> {
    let mut best: Option<f64> = None;
    let mut take = |t: f64| {
        if t > 1e-9 && best.is_none_or(|b| t < b) {
            best = Some(t);
        }
    };
    for i in 0..sk.num_lines() {
        let l = Line(i);
        if l == skip {
            continue;
        }
        let (a, b) = sk.line_points(l);
        let (qa, qb) = (sk.point(a), sk.point(b));
        let e = [qb[0] - qa[0], qb[1] - qa[1]];
        let den = d[0] * e[1] - d[1] * e[0];
        if den.abs() < 1e-12 {
            continue;
        }
        let w = [qa[0] - p[0], qa[1] - p[1]];
        let t = (w[0] * e[1] - w[1] * e[0]) / den;
        let u = (w[0] * d[1] - w[1] * d[0]) / den;
        if (-1e-9..=1.0 + 1e-9).contains(&u) {
            take(t);
        }
    }
    // circles and arcs: where the ray crosses the circle (on the arc's sweep for an arc)
    // (centre, radius, the arc's start angle and sweep; none for a whole circle)
    type Round = ([f64; 2], f64, Option<(f64, f64)>);
    let mut round: Vec<Round> = (0..sk.num_circles())
        .map(|i| {
            let c = nurbix_solver::Circle(i);
            (sk.point(sk.center(c)), sk.radius(c).abs(), None)
        })
        .collect();
    for i in 0..sk.num_arcs() {
        let a = nurbix_solver::ArcId(i);
        let (c, s0, e0) = sk.arc_points(a);
        let (o, ps, pe) = (sk.point(c), sk.point(s0), sk.point(e0));
        let a0 = (ps[1] - o[1]).atan2(ps[0] - o[0]);
        let sweep = ((pe[1] - o[1]).atan2(pe[0] - o[0]) - a0).rem_euclid(TAU);
        round.push((o, sk.arc_radius(a), Some((a0, sweep))));
    }
    for (o, r, span) in round {
        let w = [p[0] - o[0], p[1] - o[1]];
        let b = w[0] * d[0] + w[1] * d[1];
        let disc = b * b - (w[0] * w[0] + w[1] * w[1] - r * r);
        if disc < 0.0 {
            continue;
        }
        for t in [-b - disc.sqrt(), -b + disc.sqrt()] {
            let q = [p[0] + d[0] * t, p[1] + d[1] * t];
            let on = span.is_none_or(|(a0, sweep)| {
                ((q[1] - o[1]).atan2(q[0] - o[0]) - a0).rem_euclid(TAU) <= sweep + 1e-9
            });
            if on {
                take(t);
            }
        }
    }
    best
}

/// The end of line `l` nearer `click` moved on along the line to the first curve it meets.
/// An end other curves share is not moved (they would move with it).
pub fn extend_line(sk: &mut Sketch, l: Line, click: [f64; 2]) -> Result<(), String> {
    let (a, b) = sk.line_points(l);
    let (pa, pb) = (sk.point(a), sk.point(b));
    let near_b =
        (click[0] - pb[0]).hypot(click[1] - pb[1]) < (click[0] - pa[0]).hypot(click[1] - pa[1]);
    let (end, from, to) = if near_b { (b, pa, pb) } else { (a, pb, pa) };
    let shared = (0..sk.num_lines())
        .filter(|&i| {
            let (x, y) = sk.line_points(Line(i));
            Line(i) != l && (x == end || y == end)
        })
        .count()
        + (0..sk.num_arcs())
            .filter(|&i| {
                let (_, x, y) = sk.arc_points(nurbix_solver::ArcId(i));
                x == end || y == end
            })
            .count();
    if shared > 0 {
        return Err("that end is joined to another curve".into());
    }
    let len = (to[0] - from[0]).hypot(to[1] - from[1]);
    if len <= 0.0 {
        return Err("the line has no length".into());
    }
    let d = [(to[0] - from[0]) / len, (to[1] - from[1]) / len];
    let t = ray_hit(sk, to, d, l).ok_or("nothing to extend to along the line")?;
    sk.set_point(end, [to[0] + d[0] * t, to[1] + d[1] * t]);
    Ok(())
}

/// Line or arc split in two where `click` falls on it: a new point there shared by both
/// halves (a line's halves kept in line by a constraint; an arc's share its centre, so they
/// keep one radius).
pub fn split_curve(sk: &mut Sketch, item: SplitItem, click: [f64; 2]) -> Result<(), String> {
    match item {
        SplitItem::Line(l) => {
            let (a, b) = sk.line_points(l);
            let (pa, pb) = (sk.point(a), sk.point(b));
            let e = [pb[0] - pa[0], pb[1] - pa[1]];
            let l2 = e[0] * e[0] + e[1] * e[1];
            let t = ((click[0] - pa[0]) * e[0] + (click[1] - pa[1]) * e[1]) / l2.max(1e-300);
            if !(0.01..=0.99).contains(&t) {
                return Err("click within the line, away from its ends".into());
            }
            let m = sk.add_point(pa[0] + e[0] * t, pa[1] + e[1] * t);
            let cons = sk.is_construction(nurbix_solver::Geo::Line(l));
            sk.set_line(l, a, m);
            let half = sk.add_line(m, b);
            sk.set_construction(nurbix_solver::Geo::Line(half), cons);
            sk.add_constraint(nurbix_solver::Constraint::Collinear(l, half));
        }
        SplitItem::Arc(arc) => {
            let (c, s0, e0) = sk.arc_points(arc);
            let (o, ps, pe) = (sk.point(c), sk.point(s0), sk.point(e0));
            let r = sk.arc_radius(arc);
            let a0 = (ps[1] - o[1]).atan2(ps[0] - o[0]);
            let sweep = ((pe[1] - o[1]).atan2(pe[0] - o[0]) - a0).rem_euclid(TAU);
            let at = ((click[1] - o[1]).atan2(click[0] - o[0]) - a0).rem_euclid(TAU);
            if !(at > 0.01 * sweep && at < 0.99 * sweep) {
                return Err("click within the arc, away from its ends".into());
            }
            let ang = a0 + at;
            let m = sk.add_point(o[0] + r * ang.cos(), o[1] + r * ang.sin());
            let cons = sk.is_construction(nurbix_solver::Geo::Arc(arc));
            sk.set_arc(arc, c, s0, m);
            let rest = sk.add_arc(c, m, e0);
            sk.set_construction(nurbix_solver::Geo::Arc(rest), cons);
        }
    }
    Ok(())
}

/// What [`split_curve`] splits.
#[derive(Clone, Copy, Debug)]
pub enum SplitItem {
    Line(Line),
    Arc(nurbix_solver::ArcId),
}

/// A curve ending at a corner: a line and its other end, or an arc and whether the corner is
/// its start.
#[derive(Clone, Copy)]
enum CornerCurve {
    Line(Line, Pt),
    Arc(nurbix_solver::ArcId, bool),
}

/// The lines and arcs ending at `p`.
fn curves_at(sk: &Sketch, p: Pt) -> Vec<CornerCurve> {
    let mut out: Vec<CornerCurve> = lines_at(sk, p)
        .into_iter()
        .map(|(l, o)| CornerCurve::Line(l, o))
        .collect();
    for i in 0..sk.num_arcs() {
        let a = nurbix_solver::ArcId(i);
        let (_, s0, e0) = sk.arc_points(a);
        if s0 == p {
            out.push(CornerCurve::Arc(a, true));
        } else if e0 == p {
            out.push(CornerCurve::Arc(a, false));
        }
    }
    out
}

/// Replace the corner `p` where two lines, a line and an arc, or two arcs meet by a tangent
/// arc of radius `r` (`chamfer = false`) or a straight cut `r` from the corner along each
/// (`chamfer = true`); the curves trimmed to it and held to it by constraints.
pub fn round_corner(sk: &mut Sketch, p: Pt, r: f64, chamfer: bool) -> Result<(), String> {
    let at = curves_at(sk, p);
    match at.as_slice() {
        [CornerCurve::Line(..), CornerCurve::Line(..)] => round_line_corner(sk, p, r, chamfer),
        [c1, c2] => round_arc_corner(sk, p, r, chamfer, *c1, *c2),
        _ => Err("select a corner where exactly two lines or arcs meet".into()),
    }
}

/// For each of two corner curves that is a line: its far end and its new end at the corner.
fn line_ends(c1: CornerCurve, t1: Pt, c2: CornerCurve, t2: Pt) -> Vec<(Pt, Pt)> {
    [(c1, t1), (c2, t2)]
        .into_iter()
        .filter_map(|(c, t)| match c {
            CornerCurve::Line(_, far) => Some((far, t)),
            CornerCurve::Arc(..) => None,
        })
        .collect()
}

/// [`round_corner`] where an arc meets a line or another arc.
fn round_arc_corner(
    sk: &mut Sketch,
    p: Pt,
    r: f64,
    chamfer: bool,
    c1: CornerCurve,
    c2: CornerCurve,
) -> Result<(), String> {
    use nurbix_solver::Constraint as K;
    let unit = |v: [f64; 2]| {
        let l = v[0].hypot(v[1]).max(1e-300);
        [v[0] / l, v[1] / l]
    };
    let dot = |a: [f64; 2], b: [f64; 2]| a[0] * b[0] + a[1] * b[1];
    let pp = sk.point(p);
    // each curve's way out of the corner
    let away = |sk: &Sketch, c: CornerCurve| -> [f64; 2] {
        match c {
            CornerCurve::Line(_, o) => {
                let q = sk.point(o);
                unit([q[0] - pp[0], q[1] - pp[1]])
            }
            CornerCurve::Arc(a, at_start) => {
                let (c, _, _) = sk.arc_points(a);
                let o = sk.point(c);
                let ccw = unit([-(pp[1] - o[1]), pp[0] - o[0]]);
                if at_start {
                    ccw
                } else {
                    [-ccw[0], -ccw[1]]
                }
            }
        }
    };
    let (u1, u2) = (away(sk, c1), away(sk, c2));
    let turn = dot(u1, u2).clamp(-1.0, 1.0).acos();
    if !(1e-3..=std::f64::consts::PI - 1e-3).contains(&turn) {
        return Err("the curves meet tangentially here: no corner to round".into());
    }
    // the point `d` along a curve from the corner (along its line or round its arc), if the
    // curve is that long
    let along = |sk: &Sketch, c: CornerCurve, d: f64| -> Option<[f64; 2]> {
        match c {
            CornerCurve::Line(_, o) => {
                let q = sk.point(o);
                let len = (q[0] - pp[0]).hypot(q[1] - pp[1]);
                (d < len - 1e-9).then(|| {
                    let u = unit([q[0] - pp[0], q[1] - pp[1]]);
                    [pp[0] + u[0] * d, pp[1] + u[1] * d]
                })
            }
            CornerCurve::Arc(a, at_start) => {
                let (c, s0, e0) = sk.arc_points(a);
                let (o, ps, pe) = (sk.point(c), sk.point(s0), sk.point(e0));
                let rad = (ps[0] - o[0]).hypot(ps[1] - o[1]);
                let (a0, a1) = (
                    (ps[1] - o[1]).atan2(ps[0] - o[0]),
                    (pe[1] - o[1]).atan2(pe[0] - o[0]),
                );
                let sweep = (a1 - a0).rem_euclid(std::f64::consts::TAU);
                let turn = d / rad;
                (turn < sweep - 1e-9).then(|| {
                    let ang = if at_start { a0 + turn } else { a1 - turn };
                    [o[0] + rad * ang.cos(), o[1] + rad * ang.sin()]
                })
            }
        }
    };
    // the curve's end at the corner moved to `q` (a new point)
    let trim = |sk: &mut Sketch, c: CornerCurve, q: Pt| match c {
        CornerCurve::Line(l, o) => sk.set_line(l, q, o),
        CornerCurve::Arc(a, at_start) => {
            let (ctr, s0, e0) = sk.arc_points(a);
            if at_start {
                sk.set_arc(a, ctr, q, e0);
            } else {
                sk.set_arc(a, ctr, s0, q);
            }
        }
    };
    if chamfer {
        let (Some(t1), Some(t2)) = (along(sk, c1, r), along(sk, c2, r)) else {
            return Err("the cut is longer than a curve at the corner".into());
        };
        let (t1p, t2p) = (sk.add_point(t1[0], t1[1]), sk.add_point(t2[0], t2[1]));
        trim(sk, c1, t1p);
        trim(sk, c2, t2p);
        move_corner_constraints(sk, p, &line_ends(c1, t1p, c2, t2p));
        sk.add_line(t1p, t2p);
        return Ok(());
    }
    // where the fillet's centre may be for each curve: a line `r` off it, on the side the other
    // curve leaves to; a circle `r` larger or smaller than the arc, outside it where the other
    // leaves outward
    enum Locus {
        Line([f64; 2], [f64; 2]),
        Circle([f64; 2], f64),
    }
    let locus =
        |sk: &Sketch, c: CornerCurve, u: [f64; 2], other: [f64; 2]| -> Result<Locus, String> {
            match c {
                CornerCurve::Line(..) => {
                    let mut n = [-u[1], u[0]];
                    if dot(n, other) < 0.0 {
                        n = [-n[0], -n[1]];
                    }
                    Ok(Locus::Line([pp[0] + n[0] * r, pp[1] + n[1] * r], u))
                }
                CornerCurve::Arc(a, _) => {
                    let (c, _, _) = sk.arc_points(a);
                    let o = sk.point(c);
                    let rad = sk.arc_radius(a);
                    let out = unit([pp[0] - o[0], pp[1] - o[1]]);
                    let big = if dot(other, out) > 0.0 {
                        rad + r
                    } else {
                        rad - r
                    };
                    if big <= 1e-9 {
                        return Err("radius too large for the arc at the corner".into());
                    }
                    Ok(Locus::Circle(o, big))
                }
            }
        };
    let (l1, l2) = (locus(sk, c1, u1, u2)?, locus(sk, c2, u2, u1)?);
    let line_circle = |a: [f64; 2], d: [f64; 2], o: [f64; 2], rr: f64| -> Vec<[f64; 2]> {
        let f = [a[0] - o[0], a[1] - o[1]];
        let (qb, qc) = (2.0 * dot(f, d), dot(f, f) - rr * rr);
        let disc = qb * qb - 4.0 * qc;
        if disc < 0.0 {
            return Vec::new();
        }
        let s = disc.sqrt();
        [(-qb - s) / 2.0, (-qb + s) / 2.0]
            .iter()
            .map(|t| [a[0] + d[0] * t, a[1] + d[1] * t])
            .collect()
    };
    let candidates: Vec<[f64; 2]> = match (&l1, &l2) {
        (Locus::Line(a, d), Locus::Circle(o, rr)) | (Locus::Circle(o, rr), Locus::Line(a, d)) => {
            line_circle(*a, *d, *o, *rr)
        }
        (Locus::Circle(o1, r1), Locus::Circle(o2, r2)) => {
            let dv = [o2[0] - o1[0], o2[1] - o1[1]];
            let dd = dv[0].hypot(dv[1]);
            if dd < 1e-12 || dd > r1 + r2 || dd < (r1 - r2).abs() {
                Vec::new()
            } else {
                let a = (r1 * r1 - r2 * r2 + dd * dd) / (2.0 * dd);
                let h = (r1 * r1 - a * a).max(0.0).sqrt();
                let m = [o1[0] + dv[0] * a / dd, o1[1] + dv[1] * a / dd];
                vec![
                    [m[0] - dv[1] * h / dd, m[1] + dv[0] * h / dd],
                    [m[0] + dv[1] * h / dd, m[1] - dv[0] * h / dd],
                ]
            }
        }
        _ => Vec::new(),
    };
    // where the fillet touches each curve from a centre `q`
    let touch = |sk: &Sketch, c: CornerCurve, q: [f64; 2]| -> [f64; 2] {
        match c {
            CornerCurve::Line(_, o) => {
                let e = sk.point(o);
                let u = unit([e[0] - pp[0], e[1] - pp[1]]);
                let t = dot([q[0] - pp[0], q[1] - pp[1]], u);
                [pp[0] + u[0] * t, pp[1] + u[1] * t]
            }
            CornerCurve::Arc(a, _) => {
                let (c, _, _) = sk.arc_points(a);
                let o = sk.point(c);
                let rad = sk.arc_radius(a);
                let v = unit([q[0] - o[0], q[1] - o[1]]);
                [o[0] + v[0] * rad, o[1] + v[1] * rad]
            }
        }
    };
    // the centre whose touching points lie ahead on both curves, within them; the nearest
    let fits = |sk: &Sketch, c: CornerCurve, u: [f64; 2], t: [f64; 2]| {
        let d = (t[0] - pp[0]).hypot(t[1] - pp[1]);
        dot([t[0] - pp[0], t[1] - pp[1]], u) > 0.0 && along(sk, c, d).is_some()
    };
    let ctr = candidates
        .into_iter()
        .filter(|q| fits(sk, c1, u1, touch(sk, c1, *q)) && fits(sk, c2, u2, touch(sk, c2, *q)))
        .min_by(|a, b| {
            let d = |q: &[f64; 2]| (q[0] - pp[0]).hypot(q[1] - pp[1]);
            d(a).total_cmp(&d(b))
        })
        .ok_or("radius too large for the curves at the corner")?;
    let (t1, t2) = (touch(sk, c1, ctr), touch(sk, c2, ctr));
    let (t1p, t2p) = (sk.add_point(t1[0], t1[1]), sk.add_point(t2[0], t2[1]));
    trim(sk, c1, t1p);
    trim(sk, c2, t2p);
    move_corner_constraints(sk, p, &line_ends(c1, t1p, c2, t2p));
    let cp = sk.add_point(ctr[0], ctr[1]);
    // counterclockwise from the touching point that comes first
    let cross = (t1[0] - ctr[0]) * (t2[1] - ctr[1]) - (t1[1] - ctr[1]) * (t2[0] - ctr[0]);
    let (s0, e0) = if cross > 0.0 { (t1p, t2p) } else { (t2p, t1p) };
    let fillet = sk.add_arc(cp, s0, e0);
    sk.add_constraint(K::ArcRadius(fillet, r));
    // held tangent: to a line by the arc–line tangency; to an arc by the centres lying in line
    // with the touching point (a construction line from centre to centre through it)
    for (c, t) in [(c1, t1p), (c2, t2p)] {
        match c {
            CornerCurve::Line(l, _) => {
                sk.add_constraint(K::TangentArcLine(l, fillet));
            }
            CornerCurve::Arc(a, _) => {
                let (oc, _, _) = sk.arc_points(a);
                let axis = sk.add_line(oc, cp);
                sk.set_construction(nurbix_solver::Geo::Line(axis), true);
                sk.add_constraint(K::PointOnLine(t, axis));
            }
        }
    }
    Ok(())
}

/// The horizontal and vertical constraints between the corner `p` and the far end of a line
/// that met there moved to the line's new end: `ends` holds each line's far end and new end.
fn move_corner_constraints(sk: &mut Sketch, p: Pt, ends: &[(Pt, Pt)]) {
    use nurbix_solver::Constraint as K;
    for i in 0..sk.constraints().len() {
        let c = sk.constraints()[i];
        let (x, y, horizontal) = match c {
            K::Horizontal(x, y) => (x, y, true),
            K::Vertical(x, y) => (x, y, false),
            _ => continue,
        };
        if x != p && y != p {
            continue;
        }
        let other = if x == p { y } else { x };
        let Some(&(_, n)) = ends.iter().find(|(far, _)| *far == other) else {
            continue;
        };
        let (x, y) = (if x == p { n } else { x }, if y == p { n } else { y });
        sk.set_constraint(
            i,
            if horizontal {
                K::Horizontal(x, y)
            } else {
                K::Vertical(x, y)
            },
        );
    }
}

/// [`round_corner`] where two lines meet.
fn round_line_corner(sk: &mut Sketch, p: Pt, r: f64, chamfer: bool) -> Result<(), String> {
    use nurbix_solver::Constraint as K;
    let at = lines_at(sk, p);
    let [(l1, a), (l2, b)] = at.as_slice() else {
        return Err("select a corner where exactly two lines meet".into());
    };
    let (pp, pa, pb) = (sk.point(p), sk.point(*a), sk.point(*b));
    let unit = |v: [f64; 2]| {
        let l = v[0].hypot(v[1]);
        [v[0] / l, v[1] / l]
    };
    let (u1, u2) = (
        unit([pa[0] - pp[0], pa[1] - pp[1]]),
        unit([pb[0] - pp[0], pb[1] - pp[1]]),
    );
    let cos_t = (u1[0] * u2[0] + u1[1] * u2[1]).clamp(-1.0, 1.0);
    let theta = cos_t.acos(); // interior angle between the lines
    if !(1e-3..=std::f64::consts::PI - 1e-3).contains(&theta) {
        return Err("lines are (anti)parallel at this corner".into());
    }
    let leg = if chamfer { r } else { r / (theta / 2.0).tan() };
    let (len1, len2) = (
        (pa[0] - pp[0]).hypot(pa[1] - pp[1]),
        (pb[0] - pp[0]).hypot(pb[1] - pp[1]),
    );
    if leg >= len1 - 1e-9 || leg >= len2 - 1e-9 {
        return Err("radius too large for the adjacent lines".into());
    }
    let (t1, t2) = (
        [pp[0] + u1[0] * leg, pp[1] + u1[1] * leg],
        [pp[0] + u2[0] * leg, pp[1] + u2[1] * leg],
    );
    let (t1p, t2p) = (sk.add_point(t1[0], t1[1]), sk.add_point(t2[0], t2[1]));
    sk.set_line(*l1, t1p, *a);
    sk.set_line(*l2, t2p, *b);
    // constraints that pinned the old corner now pin the cut points
    move_corner_constraints(sk, p, &[(*a, t1p), (*b, t2p)]);
    if chamfer {
        sk.add_line(t1p, t2p);
    } else {
        let bis = unit([u1[0] + u2[0], u1[1] + u2[1]]);
        let dist = r / (theta / 2.0).sin();
        let ctr = sk.add_point(pp[0] + bis[0] * dist, pp[1] + bis[1] * dist);
        // arcs run counter-clockwise: start at the tangent point that comes first going ccw
        let cc = sk.point(ctr);
        let cross = (t1[0] - cc[0]) * (t2[1] - cc[1]) - (t1[1] - cc[1]) * (t2[0] - cc[0]);
        let (s0, e0) = if cross > 0.0 { (t1p, t2p) } else { (t2p, t1p) };
        let arc = sk.add_arc(ctr, s0, e0);
        sk.add_constraint(K::ArcRadius(arc, r));
        sk.add_constraint(K::TangentArcLine(*l1, arc));
        sk.add_constraint(K::TangentArcLine(*l2, arc));
    }
    Ok(())
}

/// Add a slot (stadium) whose end-cap centres are `a` and `b` with half-width `h`: two lines
/// and two semicircular arcs, tied together with radius and tangency constraints.
pub fn add_slot(sk: &mut Sketch, a: [f64; 2], b: [f64; 2], h: f64) -> Result<(), String> {
    use nurbix_solver::Constraint as K;
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let len = dx.hypot(dy);
    if len < 1e-9 || h < 1e-9 {
        return Err("slot needs two distinct centres and a positive width".into());
    }
    let n = [-dy / len * h, dx / len * h]; // left normal scaled by the half-width
    let (ca, cb) = (sk.add_point(a[0], a[1]), sk.add_point(b[0], b[1]));
    let p1 = sk.add_point(a[0] + n[0], a[1] + n[1]);
    let p2 = sk.add_point(b[0] + n[0], b[1] + n[1]);
    let p3 = sk.add_point(b[0] - n[0], b[1] - n[1]);
    let p4 = sk.add_point(a[0] - n[0], a[1] - n[1]);
    let top = sk.add_line(p1, p2);
    let bottom = sk.add_line(p3, p4);
    // counter-clockwise arcs: the cap at B bulges along +u, the one at A along -u
    let arc_b = sk.add_arc(cb, p3, p2);
    let arc_a = sk.add_arc(ca, p1, p4);
    sk.add_constraint(K::Distance(ca, cb, len));
    sk.add_constraint(K::ArcRadius(arc_a, h));
    sk.add_constraint(K::ArcRadius(arc_b, h));
    sk.add_constraint(K::TangentArcLine(top, arc_a));
    sk.add_constraint(K::TangentArcLine(top, arc_b));
    sk.add_constraint(K::TangentArcLine(bottom, arc_a));
    sk.add_constraint(K::TangentArcLine(bottom, arc_b));
    Ok(())
}

/// Crossings of line `l` (as parameters `t ∈ (0,1)` of its own segment) with every other line
/// and circle; each carries the entity the new end point must stay attached to.
fn line_crossings(sk: &Sketch, l: Line) -> Vec<(f64, Option<Line>, Option<nurbix_solver::Circle>)> {
    let (a, b) = sk.line_points(l);
    let (pa, pb) = (sk.point(a), sk.point(b));
    let d = [pb[0] - pa[0], pb[1] - pa[1]];
    let mut out = Vec::new();
    for i in 0..sk.num_lines() {
        let m = Line(i);
        if m == l {
            continue;
        }
        let (c, e) = sk.line_points(m);
        let (pc, pe) = (sk.point(c), sk.point(e));
        let f = [pe[0] - pc[0], pe[1] - pc[1]];
        let den = d[0] * f[1] - d[1] * f[0];
        if den.abs() < 1e-12 {
            continue;
        }
        let g = [pc[0] - pa[0], pc[1] - pa[1]];
        let t = (g[0] * f[1] - g[1] * f[0]) / den;
        let u = (g[0] * d[1] - g[1] * d[0]) / den;
        if t > 1e-9 && t < 1.0 - 1e-9 && (-1e-9..=1.0 + 1e-9).contains(&u) {
            out.push((t, Some(m), None));
        }
    }
    for i in 0..sk.num_circles() {
        let c = nurbix_solver::Circle(i);
        let (o, r) = (sk.point(sk.center(c)), sk.radius(c));
        let f = [pa[0] - o[0], pa[1] - o[1]];
        let (qa, qb, qc) = (
            d[0] * d[0] + d[1] * d[1],
            2.0 * (f[0] * d[0] + f[1] * d[1]),
            f[0] * f[0] + f[1] * f[1] - r * r,
        );
        let disc = qb * qb - 4.0 * qa * qc;
        if disc <= 0.0 || qa < 1e-18 {
            continue;
        }
        for t in [
            (-qb - disc.sqrt()) / (2.0 * qa),
            (-qb + disc.sqrt()) / (2.0 * qa),
        ] {
            if t > 1e-9 && t < 1.0 - 1e-9 {
                out.push((t, None, Some(c)));
            }
        }
    }
    out.sort_by(|x, y| x.0.total_cmp(&y.0));
    out
}

/// Remove the part of `line` around `click` that lies between its nearest crossings with other
/// lines / circles. New end points stay attached to the crossing entity.
pub fn trim_line(sk: &mut Sketch, line: Line, click: [f64; 2]) -> Result<(), String> {
    use nurbix_solver::Constraint as K;
    let (a, b) = sk.line_points(line);
    let (pa, pb) = (sk.point(a), sk.point(b));
    let d = [pb[0] - pa[0], pb[1] - pa[1]];
    let l2 = d[0] * d[0] + d[1] * d[1];
    if l2 < 1e-18 {
        return Err("degenerate line".into());
    }
    let tc = (((click[0] - pa[0]) * d[0] + (click[1] - pa[1]) * d[1]) / l2).clamp(0.0, 1.0);
    let cross = line_crossings(sk, line);
    let lo = cross.iter().rev().find(|c| c.0 < tc).copied();
    let hi = cross.iter().find(|c| c.0 > tc).copied();
    if lo.is_none() && hi.is_none() {
        return Err("nothing crosses this line: delete it instead".into());
    }
    let at = |t: f64| [pa[0] + d[0] * t, pa[1] + d[1] * t];
    let attach = |sk: &mut Sketch, c: (f64, Option<Line>, Option<nurbix_solver::Circle>)| {
        let p = sk.add_point(at(c.0)[0], at(c.0)[1]);
        if let Some(m) = c.1 {
            sk.add_constraint(K::PointOnLine(p, m));
        }
        if let Some(k) = c.2 {
            sk.add_constraint(K::PointOnCircle(p, k));
        }
        p
    };
    match (lo, hi) {
        (Some(lo), Some(hi)) => {
            let (pl, ph) = (attach(sk, lo), attach(sk, hi));
            sk.set_line(line, a, pl);
            let rest = sk.add_line(ph, b);
            // the far piece is what the line was
            let g = nurbix_solver::Geo::Line;
            if sk.is_construction(g(line)) {
                sk.set_construction(g(rest), true);
            }
        }
        (Some(lo), None) => {
            let pl = attach(sk, lo);
            sk.set_line(line, a, pl);
        }
        (None, Some(hi)) => {
            let ph = attach(sk, hi);
            sk.set_line(line, ph, b);
        }
        (None, None) => unreachable!(),
    }
    Ok(())
}

/// Build the solid for `op` from every region of the sketch.
/// Sweep one profile; the analytic sweep unless the section twists or scales.
pub fn sweep_profile(
    path: &[nurbix_brep::Seg2],
    profile: &nurbix_brep::Profile,
    plane: &nurbix_brep::Frame,
    twist: f64,
    scale: f64,
    rise: f64,
) -> Result<Part, nurbix_brep::SweepError> {
    if rise.abs() > 1e-9 {
        return nurbix_brep::sweep_rising(path, profile, plane, twist.to_radians(), scale, rise);
    }
    if twist.abs() < 1e-9 && (scale - 1.0).abs() < 1e-9 {
        nurbix_brep::sweep(path, profile, plane)
    } else {
        nurbix_brep::sweep_twisted(path, profile, plane, twist.to_radians(), scale)
    }
}

/// Sweep one profile along the 3D path of `data` (a spline through its points).
pub fn sweep_profile3(
    data: &SketchData,
    profile: &nurbix_brep::Profile,
    twist: f64,
    scale: f64,
) -> Result<Part, nurbix_brep::SweepError> {
    let start = data.path3.first().map_or([0.0, 0.0], |p| [p[0], p[1]]);
    nurbix_brep::sweep_through_points(
        &data.path3,
        &profile.translated([-start[0], -start[1]]),
        &data.plane.frame(),
        twist.to_radians(),
        scale,
    )
}

/// Sweep one profile along the edge path of `data` (sharp corners mitred); like a 3D point
/// path, the profile sits around the path's start.
pub fn sweep_profile_edges(
    data: &SketchData,
    profile: &nurbix_brep::Profile,
    twist: f64,
    scale: f64,
) -> Result<Part, nurbix_brep::SweepError> {
    let start = data.edge_path.first().map_or([0.0, 0.0], |p| [p[0], p[1]]);
    let pts: Vec<Vec3> = data
        .edge_path
        .iter()
        .map(|p| Vec3::new(p[0], p[1], p[2]))
        .collect();
    nurbix_brep::sweep_path3(
        &pts,
        &data.edge_corners,
        &profile.translated([-start[0], -start[1]]),
        &data.plane.frame(),
        twist.to_radians(),
        scale,
    )
}

pub fn build_sketch(data: &SketchData, op: SketchOp) -> Option<Part> {
    match op {
        SketchOp::Extrude { depth } => extrude_sketch(data, depth),
        // made with the body it stands on (rib_part), never alone
        SketchOp::Rib { .. } => None,
        SketchOp::Helix { pitch, turns } => {
            let (profs, _) = profiles(&data.sk);
            let plane = data.plane.frame();
            let faces: Vec<_> = profs
                .iter()
                .filter_map(|p| nurbix_brep::helix_sweep(p, &plane, pitch, turns).ok())
                .flat_map(|part| part.faces)
                .collect();
            (!faces.is_empty()).then(|| Part {
                name: "sketch helix".into(),
                faces,
                ..Default::default()
            })
        }
        SketchOp::Sweep { twist, scale, .. } if !data.edge_path.is_empty() => {
            let (profs, _) = profiles(&data.sk);
            let faces: Vec<_> = profs
                .iter()
                .filter_map(|p| sweep_profile_edges(data, p, twist, scale).ok())
                .flat_map(|part| part.faces)
                .collect();
            (!faces.is_empty()).then(|| Part {
                name: "sketch sweep".into(),
                faces,
                ..Default::default()
            })
        }
        SketchOp::Sweep { twist, scale, .. } if !data.path3.is_empty() => {
            let (profs, _) = profiles(&data.sk);
            let faces: Vec<_> = profs
                .iter()
                .filter_map(|p| sweep_profile3(data, p, twist, scale).ok())
                .flat_map(|part| part.faces)
                .collect();
            (!faces.is_empty()).then(|| Part {
                name: "sketch sweep".into(),
                faces,
                ..Default::default()
            })
        }
        SketchOp::Sweep { twist, scale, .. } if spline_path(&data.sk).is_some() => {
            let (pts, guide) = spline_path(&data.sk)?;
            let start = [pts[0].x, pts[0].y];
            let (profs, _) = profiles(&data.sk);
            let to_plane =
                nurbix_brep::Xform::from_frames(&nurbix_brep::Frame::world(), &data.plane.frame());
            let faces: Vec<_> = profs
                .iter()
                .filter_map(|p| {
                    let p = p.translated([-start[0], -start[1]]);
                    let part = match &guide {
                        Some(g) => nurbix_brep::sweep_guided(&pts, g, &p).ok()?,
                        None => nurbix_brep::sweep_polyline3(&pts, &p, twist.to_radians(), scale)
                            .ok()?,
                    };
                    Some(part.transformed(&to_plane))
                })
                .flat_map(|part| part.faces)
                .collect();
            (!faces.is_empty()).then(|| Part {
                name: "sketch sweep".into(),
                faces,
                ..Default::default()
            })
        }
        SketchOp::Sweep { twist, scale, rise } => {
            let path = open_path(&data.sk)?;
            let start = path[0].start();
            let (profs, _) = profiles(&data.sk);
            let plane = data.plane.frame();
            let faces: Vec<_> = profs
                .iter()
                .filter_map(|p| {
                    sweep_profile(
                        &path,
                        &p.translated([-start[0], -start[1]]),
                        &plane,
                        twist,
                        scale,
                        rise,
                    )
                    .ok()
                })
                .flat_map(|part| part.faces)
                .collect();
            (!faces.is_empty()).then(|| Part {
                name: "sketch sweep".into(),
                faces,
                ..Default::default()
            })
        }
        SketchOp::Curves => {
            let edges = nurbix_brep::wire::sketch_curves(&data.sk, &data.plane.frame());
            (!edges.is_empty()).then(|| nurbix_brep::wire::wire_part(edges, "curves"))
        }
        SketchOp::Flat => {
            let (profs, _) = profiles(&data.sk);
            let plane = data.plane.frame();
            let faces: Vec<_> = profs
                .iter()
                .filter_map(|p| nurbix_brep::sections::flat_face(p, &plane).ok())
                .collect();
            (!faces.is_empty()).then(|| Part {
                name: "sketch".into(),
                faces,
                ..Default::default()
            })
        }
        SketchOp::Roof { angle } => {
            let (profs, _) = profiles(&data.sk);
            let to_plane =
                nurbix_brep::Xform::from_frames(&nurbix_brep::Frame::world(), &data.plane.frame());
            let faces: Vec<_> = profs
                .iter()
                .filter_map(|p| {
                    let outer = p.outer.polyline_points();
                    let holes: Vec<Vec<[f64; 2]>> =
                        p.holes.iter().map(|h| h.polyline_points()).collect();
                    let mesh = nurbix_mesh::skeleton::roof(&outer, &holes, angle)?;
                    let size = mesh
                        .bounds()
                        .map_or(1.0, |(lo, hi)| (hi - lo).length())
                        .max(1e-9);
                    let (part, _) = nurbix_brep::mesh_to_brep(
                        &mesh.vertices,
                        &mesh.triangles,
                        "roof",
                        1e-7 * size,
                    );
                    Some(part.transformed(&to_plane))
                })
                .flat_map(|part| part.faces)
                .collect();
            (!faces.is_empty()).then(|| Part {
                name: "sketch roof".into(),
                faces,
                ..Default::default()
            })
        }
        SketchOp::Draft { depth, angle } => {
            let (profs, _) = profiles(&data.sk);
            let plane = data.plane.frame();
            let faces: Vec<_> = profs
                .iter()
                .filter_map(|p| {
                    nurbix_brep::draft_extrude(p, &plane, depth, angle.to_radians()).ok()
                })
                .flat_map(|part| part.faces)
                .collect();
            (!faces.is_empty()).then(|| Part {
                name: "sketch draft".into(),
                faces,
                ..Default::default()
            })
        }
        SketchOp::Pipe { radius, wall } => {
            let path = open_path(&data.sk)?;
            nurbix_brep::pipe(&path, &data.plane.frame(), radius, wall).ok()
        }
        SketchOp::Weldment { section } => {
            let members = weldment_members(data, section).ok()?;
            let faces: Vec<_> = members.into_iter().flat_map(|m| m.part.faces).collect();
            (!faces.is_empty()).then(|| Part {
                name: "weldment".into(),
                faces,
                ..Default::default()
            })
        }
        SketchOp::Shell { depth, wall, floor } => {
            let (profs, _) = profiles(&data.sk);
            let plane = data.plane.frame();
            let faces: Vec<_> = profs
                .iter()
                .filter_map(|p| nurbix_brep::shell_extrude(p, &plane, depth, wall, floor).ok())
                .flat_map(|part| part.faces)
                .collect();
            (!faces.is_empty()).then(|| Part {
                name: "sketch shell".into(),
                faces,
                ..Default::default()
            })
        }
        SketchOp::Loft {
            depth,
            scale,
            twist,
        } => {
            let (profs, _) = profiles(&data.sk);
            let plane = data.plane.frame();
            let faces: Vec<_> = profs
                .iter()
                .filter_map(|p| {
                    nurbix_brep::tapered_extrude(p, &plane, depth, scale, twist.to_radians()).ok()
                })
                .flat_map(|part| part.faces)
                .collect();
            (!faces.is_empty()).then(|| Part {
                name: "sketch loft".into(),
                faces,
                ..Default::default()
            })
        }
        SketchOp::Revolve { axis, angle } => {
            let (profs, _) = profiles(&data.sk);
            let plane = data.plane.frame();
            let faces: Vec<_> = profs
                .iter()
                .filter_map(|p| revolve(p, &plane, axis, angle.to_radians()).ok())
                .flat_map(|part| part.faces)
                .collect();
            (!faces.is_empty()).then(|| Part {
                name: "sketch revolution".into(),
                faces,
                ..Default::default()
            })
        }
    }
}

/// Extrude every region of the sketch by `depth` along the plane normal into one `Part`.
/// The curve of a spline: a cubic (lower degree for fewer points) through its points, in the
/// sketch's coordinates (z = 0).
/// A guided sweep's path and guide: the sketch's open chain (lines, arcs, splines) and its
/// first open construction spline, both finely sampled (plane coordinates, z 0); `None` when
/// either is missing.
pub fn spline_path(sk: &Sketch) -> Option<(Vec<Vec3>, Option<Vec<Vec3>>)> {
    let path = open_path(sk)?;
    let guide = (0..sk.num_splines())
        .map(nurbix_solver::SplineId)
        .filter(|&s| sk.is_construction(nurbix_solver::Geo::Spline(s)))
        .find(|&s| {
            let p = sk.spline_points(s);
            p.len() >= 2 && p.first() != p.last()
        })?;
    let c = spline_curve(sk, guide)?;
    let (a, b) = c.domain();
    let n = 24 * sk.spline_points(guide).len().max(2);
    let guide: Vec<Vec3> = (0..=n)
        .map(|k| {
            let q = c.point_at(a + (b - a) * k as f64 / n as f64);
            Vec3::new(q.x, q.y, 0.0)
        })
        .collect();
    // the path: lines cut in pieces, arcs every few degrees
    let size = path.iter().fold(1.0f64, |m, sg| {
        let p = sg.start();
        m.max(p[0].abs()).max(p[1].abs())
    });
    let mut pts: Vec<Vec3> = vec![{
        let p = path[0].start();
        Vec3::new(p[0], p[1], 0.0)
    }];
    for sg in &path {
        let at = |t: f64| -> [f64; 2] {
            match *sg {
                Seg2::Line { a, b } => [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t],
                Seg2::Arc { center, r, a0, a1 } => {
                    let u = a0 + (a1 - a0) * t;
                    [center[0] + r * u.cos(), center[1] + r * u.sin()]
                }
            }
        };
        let k = match *sg {
            Seg2::Line { a, b } => {
                (((b[0] - a[0]).hypot(b[1] - a[1]) / (0.01 * size)).ceil() as usize).clamp(2, 200)
            }
            Seg2::Arc { a0, a1, .. } => (((a1 - a0).abs() / 0.05).ceil() as usize).max(2),
        };
        for s in 1..=k {
            let q = at(s as f64 / k as f64);
            pts.push(Vec3::new(q[0], q[1], 0.0));
        }
    }
    pts.dedup_by(|p, q| (*p - *q).length() < 1e-9);
    (pts.len() >= 3).then_some((pts, Some(guide)))
}

/// One piece of a chain to offset, in the direction the chain runs: a line from `a` to `b`, or
/// an arc about `c` from `a` to `b`, counter-clockwise when `ccw`.
#[derive(Clone, Copy, Debug)]
enum Piece {
    Line {
        a: [f64; 2],
        b: [f64; 2],
    },
    Arc {
        c: [f64; 2],
        a: [f64; 2],
        b: [f64; 2],
        ccw: bool,
    },
}

impl Piece {
    fn ends(&self) -> ([f64; 2], [f64; 2]) {
        match *self {
            Piece::Line { a, b } | Piece::Arc { a, b, .. } => (a, b),
        }
    }

    /// The piece moved `s` to its left (as it runs); `None` when an arc would vanish.
    fn offset(&self, s: f64) -> Option<Piece> {
        match *self {
            Piece::Line { a, b } => {
                let d = [b[0] - a[0], b[1] - a[1]];
                let l = d[0].hypot(d[1]);
                (l > 0.0).then(|| {
                    let n = [-d[1] / l * s, d[0] / l * s];
                    Piece::Line {
                        a: [a[0] + n[0], a[1] + n[1]],
                        b: [b[0] + n[0], b[1] + n[1]],
                    }
                })
            }
            Piece::Arc { c, a, b, ccw } => {
                let r = (a[0] - c[0]).hypot(a[1] - c[1]);
                // left of a counter-clockwise arc is towards its centre
                let r2 = if ccw { r - s } else { r + s };
                (r2 > 1e-9 * r.max(1.0) && r > 0.0).then(|| {
                    let k = r2 / r;
                    let at = |p: [f64; 2]| [c[0] + (p[0] - c[0]) * k, c[1] + (p[1] - c[1]) * k];
                    Piece::Arc {
                        c,
                        a: at(a),
                        b: at(b),
                        ccw,
                    }
                })
            }
        }
    }
}

/// Where the lines through `p0`–`p1` and `q0`–`q1` cross, if they do.
fn cross_lines(p0: [f64; 2], p1: [f64; 2], q0: [f64; 2], q1: [f64; 2]) -> Option<[f64; 2]> {
    let d = [p1[0] - p0[0], p1[1] - p0[1]];
    let e = [q1[0] - q0[0], q1[1] - q0[1]];
    let den = d[0] * e[1] - d[1] * e[0];
    if den.abs() < 1e-12 * (d[0].hypot(d[1]) * e[0].hypot(e[1])).max(1e-300) {
        return None;
    }
    let t = ((q0[0] - p0[0]) * e[1] - (q0[1] - p0[1]) * e[0]) / den;
    Some([p0[0] + d[0] * t, p0[1] + d[1] * t])
}

/// Copies of the given lines, arcs and circles `d` away. A closed chain or circle moves
/// outwards (inwards when `d` is negative), one lying inside another of those given the other
/// way, so the region between them grows or shrinks as one (a face's outline and its holes);
/// open chains move to the left of the way they run from their first point. Joined chains
/// stay joined: lines meet where their offsets cross, tangent joints stay tangent, other
/// joints get a short line. Returns how many entities were made.
pub fn offset_entities(
    sk: &mut Sketch,
    lines: &[Line],
    arcs: &[nurbix_solver::ArcId],
    circles: &[nurbix_solver::Circle],
    d: f64,
) -> Result<usize, String> {
    if d == 0.0 || !d.is_finite() {
        return Err("give an offset distance".into());
    }
    // the chains the selected lines and arcs make, by their end points
    #[derive(Clone, Copy)]
    enum E {
        L,
        A(nurbix_solver::ArcId),
    }
    let mut ents: Vec<(E, usize, usize)> = lines
        .iter()
        .map(|&l| {
            let (a, b) = sk.line_points(l);
            (E::L, a.0, b.0)
        })
        .collect();
    ents.extend(arcs.iter().map(|&a| {
        let (_, s, e) = sk.arc_points(a);
        (E::A(a), s.0, e.0)
    }));
    let mut used = vec![false; ents.len()];
    let at = |sk: &Sketch, i: usize| sk.point(Pt(i));
    let mut chains: Vec<(Vec<Piece>, bool)> = Vec::new();
    for start in 0..ents.len() {
        if used[start] {
            continue;
        }
        // from `start` forwards and backwards along the chain
        let mut order: Vec<(usize, bool)> = vec![(start, true)];
        used[start] = true;
        for forward in [true, false] {
            loop {
                let (k, fwd) = if forward {
                    *order.last().unwrap()
                } else {
                    order[0]
                };
                let end = {
                    let (_, a, b) = ents[k];
                    if forward == fwd {
                        b
                    } else {
                        a
                    }
                };
                let next =
                    (0..ents.len()).find(|&j| !used[j] && (ents[j].1 == end || ents[j].2 == end));
                let Some(j) = next else { break };
                used[j] = true;
                let starts_there = ents[j].1 == end;
                if forward {
                    order.push((j, starts_there));
                } else {
                    order.insert(0, (j, !starts_there));
                }
            }
        }
        let pieces: Vec<Piece> = order
            .iter()
            .map(|&(k, fwd)| {
                let (e, a, b) = ents[k];
                let (a, b) = if fwd { (a, b) } else { (b, a) };
                match e {
                    E::L => Piece::Line {
                        a: at(sk, a),
                        b: at(sk, b),
                    },
                    E::A(arc) => {
                        let (c, ..) = sk.arc_points(arc);
                        Piece::Arc {
                            c: at(sk, c.0),
                            a: at(sk, a),
                            b: at(sk, b),
                            // sketch arcs run counter-clockwise from their start
                            ccw: fwd,
                        }
                    }
                }
            })
            .collect();
        let first = pieces[0].ends().0;
        let last = pieces[pieces.len() - 1].ends().1;
        let closed = pieces.len() > 1 && (first[0] - last[0]).hypot(first[1] - last[1]) < 1e-9;
        chains.push((pieces, closed));
    }
    // the closed outlines given, as polygons: chains, then circles
    let ring = |c: [f64; 2], r: f64| -> Vec<[f64; 2]> {
        (0..48)
            .map(|k| {
                let t = TAU * k as f64 / 48.0;
                [c[0] + r * t.cos(), c[1] + r * t.sin()]
            })
            .collect()
    };
    let mut outlines: Vec<Vec<[f64; 2]>> = chains
        .iter()
        .filter(|(_, closed)| *closed)
        .map(|(p, _)| p.iter().map(|q| q.ends().0).collect())
        .collect();
    outlines.extend(
        circles
            .iter()
            .map(|&c| ring(sk.point(sk.center(c)), sk.radius(c).abs())),
    );
    // inside an odd number of the others: a hole of the region, moved the other way
    let inside = |k: usize| {
        let p = outlines[k][0];
        (0..outlines.len())
            .filter(|&j| j != k && contains(&outlines[j], p))
            .count()
            % 2
            == 1
    };
    let flips: Vec<bool> = (0..outlines.len()).map(inside).collect();
    let mut made = 0;
    let mut closed_k = 0;
    for (pieces, closed) in &chains {
        // outwards on a closed chain: right of a counter-clockwise one
        let s = if *closed {
            let poly: Vec<[f64; 2]> = pieces.iter().map(|p| p.ends().0).collect();
            let out = if signed_area2(&poly) > 0.0 { -d } else { d };
            let flip = flips[closed_k];
            closed_k += 1;
            if flip {
                -out
            } else {
                out
            }
        } else {
            d
        };
        made += offset_chain(sk, pieces, *closed, s, d)?;
    }
    for (k, &c) in circles.iter().enumerate() {
        let dd = if flips[closed_k + k] { -d } else { d };
        let r = sk.radius(c).abs() + dd;
        if r <= 0.0 {
            return Err("the offset would shrink a circle to nothing".into());
        }
        let ctr = sk.point(sk.center(c));
        let p = sk.add_point(ctr[0], ctr[1]);
        sk.add_circle(p, r);
        made += 1;
    }
    Ok(made)
}

/// One chain moved `s` to its left, into the sketch; how many entities it made.
fn offset_chain(
    sk: &mut Sketch,
    pieces: &[Piece],
    closed: bool,
    s: f64,
    d: f64,
) -> Result<usize, String> {
    let mut moved: Vec<Piece> = Vec::with_capacity(pieces.len());
    for p in pieces {
        moved.push(
            p.offset(s)
                .ok_or("the offset would shrink an arc to nothing")?,
        );
    }
    // the joints: where consecutive offsets meet
    let n = moved.len();
    let joints = if closed { n } else { n - 1 };
    let mut bridges: Vec<([f64; 2], [f64; 2])> = Vec::new();
    for j in 0..joints {
        let (i, k) = (j, (j + 1) % n);
        let (e0, e1) = (moved[i].ends().1, moved[k].ends().0);
        if (e0[0] - e1[0]).hypot(e0[1] - e1[1]) < 1e-9 * (1.0 + d.abs()) {
            continue;
        }
        match (moved[i], moved[k]) {
            (Piece::Line { a: p0, b: p1 }, Piece::Line { a: q0, b: q1 }) => {
                match cross_lines(p0, p1, q0, q1) {
                    Some(x) => {
                        if let Piece::Line { b, .. } = &mut moved[i] {
                            *b = x;
                        }
                        if let Piece::Line { a, .. } = &mut moved[k] {
                            *a = x;
                        }
                    }
                    None => bridges.push((e0, e1)),
                }
            }
            _ => bridges.push((e0, e1)),
        }
    }
    // into the sketch: one point per joint
    let mut made = 0;
    let mut pts: Vec<Pt> = Vec::new();
    let mut point = |sk: &mut Sketch, q: [f64; 2]| {
        if let Some(&p) = pts.iter().find(|&&p| {
            let w = sk.point(p);
            (w[0] - q[0]).hypot(w[1] - q[1]) < 1e-9 * (1.0 + d.abs())
        }) {
            return p;
        }
        let p = sk.add_point(q[0], q[1]);
        pts.push(p);
        p
    };
    for p in &moved {
        match *p {
            Piece::Line { a, b } => {
                let (pa, pb) = (point(sk, a), point(sk, b));
                if pa != pb {
                    sk.add_line(pa, pb);
                    made += 1;
                }
            }
            Piece::Arc { c, a, b, ccw } => {
                let (pa, pb) = (point(sk, a), point(sk, b));
                let pc = sk.add_point(c[0], c[1]);
                if ccw {
                    sk.add_arc(pc, pa, pb);
                } else {
                    sk.add_arc(pc, pb, pa);
                }
                made += 1;
            }
        }
    }
    for (a, b) in bridges {
        let (pa, pb) = (point(sk, a), point(sk, b));
        sk.add_line(pa, pb);
        made += 1;
    }
    Ok(made)
}

/// Sketch curves taken together (a selection).
#[derive(Clone, Debug, Default)]
pub struct Curves {
    pub lines: Vec<Line>,
    pub arcs: Vec<nurbix_solver::ArcId>,
    pub circles: Vec<nurbix_solver::Circle>,
    pub splines: Vec<nurbix_solver::SplineId>,
    pub ellipses: Vec<nurbix_solver::EllipseId>,
}

impl Curves {
    fn is_empty(&self) -> bool {
        self.lines.is_empty()
            && self.arcs.is_empty()
            && self.circles.is_empty()
            && self.splines.is_empty()
            && self.ellipses.is_empty()
    }
}

/// Copies of the given lines, arcs and circles with their points put through `map`; entities
/// sharing a point share its copy. With `mirror` the copies' arcs run the other way round
/// (a reflection turns counter-clockwise into clockwise). Returns the copies' count and, for
/// each point copied, its copy.
fn copy_entities(
    sk: &mut Sketch,
    curves: &Curves,
    map: &dyn Fn([f64; 2]) -> [f64; 2],
    mirror: bool,
) -> (usize, Vec<(Pt, Pt)>) {
    let (lines, arcs, circles) = (&curves.lines, &curves.arcs, &curves.circles);
    let mut copied: Vec<(Pt, Pt)> = Vec::new();
    let mut copy = |sk: &mut Sketch, p: Pt| {
        if let Some(&(_, q)) = copied.iter().find(|(o, _)| *o == p) {
            return q;
        }
        let w = map(sk.point(p));
        let q = sk.add_point(w[0], w[1]);
        copied.push((p, q));
        q
    };
    let mut made = 0;
    // each copied line and arc's copy, for the splines meeting them
    let mut geo_copy: Vec<(nurbix_solver::Geo, nurbix_solver::Geo)> = Vec::new();
    for &l in lines {
        let (a, b) = sk.line_points(l);
        let (qa, qb) = (copy(sk, a), copy(sk, b));
        let new = sk.add_line(qa, qb);
        geo_copy.push((nurbix_solver::Geo::Line(l), nurbix_solver::Geo::Line(new)));
        if sk.is_construction(nurbix_solver::Geo::Line(l)) {
            sk.set_construction(nurbix_solver::Geo::Line(new), true);
        }
        made += 1;
    }
    for &a in arcs {
        let (c, st, en) = sk.arc_points(a);
        let (qc, qs, qe) = (copy(sk, c), copy(sk, st), copy(sk, en));
        let new = if mirror {
            sk.add_arc(qc, qe, qs)
        } else {
            sk.add_arc(qc, qs, qe)
        };
        geo_copy.push((nurbix_solver::Geo::Arc(a), nurbix_solver::Geo::Arc(new)));
        if sk.is_construction(nurbix_solver::Geo::Arc(a)) {
            sk.set_construction(nurbix_solver::Geo::Arc(new), true);
        }
        made += 1;
    }
    for &c in circles {
        let r = sk.radius(c);
        let qc = copy(sk, sk.center(c));
        let new = sk.add_circle(qc, r);
        if sk.is_construction(nurbix_solver::Geo::Circle(c)) {
            sk.set_construction(nurbix_solver::Geo::Circle(new), true);
        }
        made += 1;
    }
    // splines through the copied points (a reflection or a turn keeps their shape), ellipses
    // about the copied centre and axis end
    for &sp in &curves.splines {
        let through: Vec<Pt> = sk.spline_points(sp).to_vec();
        let pts: Vec<Pt> = through.iter().map(|&p| copy(sk, p)).collect();
        let new = sk.add_spline(pts);
        if sk.is_construction(nurbix_solver::Geo::Spline(sp)) {
            sk.set_construction(nurbix_solver::Geo::Spline(new), true);
        }
        // its ends meeting the copies of the curves the original's ends meet (a curve not
        // copied: the copy's end left free)
        for end in 0..2 {
            use nurbix_solver::SplineEnd;
            let copied_geo = |g| geo_copy.iter().find(|(o, _)| *o == g).map(|(_, n)| *n);
            let cond = match sk.spline_end(sp, end) {
                SplineEnd::Tangent(g) => copied_geo(g).map(SplineEnd::Tangent),
                SplineEnd::Curvature(g) => copied_geo(g).map(SplineEnd::Curvature),
                SplineEnd::Free => None,
            };
            if let Some(c) = cond {
                sk.set_spline_end(new, end, c);
            }
        }
        made += 1;
    }
    for &e in &curves.ellipses {
        let (c, m, b) = sk.ellipse(e);
        let (qc, qm) = (copy(sk, c), copy(sk, m));
        let new = sk.add_ellipse(qc, qm, b);
        if sk.is_construction(nurbix_solver::Geo::Ellipse(e)) {
            sk.set_construction(nurbix_solver::Geo::Ellipse(new), true);
        }
        made += 1;
    }
    (made, copied)
}

/// Mirror images of the given lines, arcs and circles across the line `axis`, each copied
/// point held symmetric to its original about the axis, so the mirror follows edits.
pub fn mirror_entities(sk: &mut Sketch, curves: &Curves, axis: Line) -> Result<usize, String> {
    let (a, b) = sk.line_points(axis);
    let (pa, pb) = (sk.point(a), sk.point(b));
    let d = [pb[0] - pa[0], pb[1] - pa[1]];
    let l2 = d[0] * d[0] + d[1] * d[1];
    if l2 <= 0.0 {
        return Err("the mirror line has no length".into());
    }
    let curves = Curves {
        lines: curves
            .lines
            .iter()
            .copied()
            .filter(|l| *l != axis)
            .collect(),
        ..curves.clone()
    };
    if curves.is_empty() {
        return Err("select what to mirror besides the mirror line".into());
    }
    let reflect = move |p: [f64; 2]| {
        let t = ((p[0] - pa[0]) * d[0] + (p[1] - pa[1]) * d[1]) / l2;
        let f = [pa[0] + d[0] * t, pa[1] + d[1] * t];
        [2.0 * f[0] - p[0], 2.0 * f[1] - p[1]]
    };
    let (made, copied) = copy_entities(sk, &curves, &reflect, true);
    for (p, q) in copied {
        // a point on the axis is its own image
        let w = sk.point(p);
        let r = reflect(w);
        if (r[0] - w[0]).hypot(r[1] - w[1]) > 1e-12 * (1.0 + l2.sqrt()) {
            sk.add_constraint(nurbix_solver::Constraint::Symmetric(p, q, axis));
        } else {
            sk.add_constraint(nurbix_solver::Constraint::Coincident(p, q));
        }
    }
    Ok(made)
}

/// `count − 1` further copies of the given lines, arcs and circles, copy `k` put through
/// `place(point, k)` (a step along a line, or a turn about a centre).
pub fn pattern_entities(
    sk: &mut Sketch,
    curves: &Curves,
    count: usize,
    place: &dyn Fn([f64; 2], usize) -> [f64; 2],
) -> Result<usize, String> {
    if count < 2 {
        return Err("a pattern needs at least two instances".into());
    }
    if curves.is_empty() {
        return Err("select what to repeat".into());
    }
    let mut made = 0;
    for k in 1..count {
        let map = |p: [f64; 2]| place(p, k);
        made += copy_entities(sk, curves, &map, false).0;
    }
    Ok(made)
}

/// Points along a chain of segments, both ends included (arcs every 5° or so).
fn chain_points(path: &[Seg2]) -> Vec<[f64; 2]> {
    let mut out: Vec<[f64; 2]> = Vec::new();
    for s in path {
        match *s {
            Seg2::Line { a, b } => {
                if out.is_empty() {
                    out.push(a);
                }
                out.push(b);
            }
            Seg2::Arc { center, r, a0, a1 } => {
                let n = (((a1 - a0).abs() / 0.09).ceil() as usize).max(2);
                let start = usize::from(!out.is_empty());
                for i in start..=n {
                    let t = a0 + (a1 - a0) * i as f64 / n as f64;
                    out.push([center[0] + r * t.cos(), center[1] + r * t.sin()]);
                }
            }
        }
    }
    out
}

/// The nearest point to `p` on the closed polyline `ring`: distance, segment, place along it.
fn foot_on(ring: &[[f64; 2]], p: [f64; 2]) -> (f64, usize, f64) {
    let m = ring.len();
    (0..m)
        .map(|i| {
            let (a, b) = (ring[i], ring[(i + 1) % m]);
            let d = [b[0] - a[0], b[1] - a[1]];
            let l2 = d[0] * d[0] + d[1] * d[1];
            let t = if l2 > 0.0 {
                (((p[0] - a[0]) * d[0] + (p[1] - a[1]) * d[1]) / l2).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let q = [a[0] + d[0] * t, a[1] + d[1] * t];
            ((q[0] - p[0]).hypot(q[1] - p[1]), i, t)
        })
        .min_by(|x, y| x.0.total_cmp(&y.0))
        .unwrap_or((f64::INFINITY, 0, 0.0))
}

/// The way round `ring` from foot `from` to foot `to` (each a segment and a place along it),
/// forwards or backwards, both feet included.
fn round_ring(
    ring: &[[f64; 2]],
    from: (usize, f64),
    to: (usize, f64),
    forward: bool,
) -> Vec<[f64; 2]> {
    let m = ring.len();
    let at = |(i, t): (usize, f64)| {
        let (a, b) = (ring[i], ring[(i + 1) % m]);
        [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t]
    };
    let mut out = vec![at(from)];
    let direct = from.0 == to.0
        && if forward {
            to.1 >= from.1
        } else {
            to.1 <= from.1
        };
    if !direct {
        if forward {
            let mut i = (from.0 + 1) % m;
            loop {
                out.push(ring[i]);
                if i == to.0 {
                    break;
                }
                i = (i + 1) % m;
            }
        } else {
            let mut i = from.0;
            loop {
                out.push(ring[i]);
                i = (i + m - 1) % m;
                if i == to.0 {
                    break;
                }
            }
        }
    }
    out.push(at(to));
    out
}

fn signed_area2(poly: &[[f64; 2]]) -> f64 {
    let m = poly.len();
    0.5 * (0..m)
        .map(|i| {
            let (a, b) = (poly[i], poly[(i + 1) % m]);
            a[0] * b[1] - b[0] * a[1]
        })
        .sum::<f64>()
}

/// A rib from the open chain of `data`, drawn from wall to wall of a body: the chain closed
/// by the body's outline in the sketch plane on the side of the gap it bridges, made
/// `thickness` thick about the plane. `section` is the body's cut by the sketch plane, in
/// sketch coordinates.
pub fn rib_part(
    data: &SketchData,
    thickness: f64,
    section: &[Vec<[f64; 2]>],
) -> Result<Part, String> {
    if thickness.is_nan() || thickness <= 0.0 {
        return Err("a rib needs a thickness".into());
    }
    let path = open_path(&data.sk)
        .ok_or("a rib needs one open chain of lines/arcs drawn from wall to wall")?;
    let pts = chain_points(&path);
    let (a, b) = (pts[0], pts[pts.len() - 1]);
    let length: f64 = pts
        .windows(2)
        .map(|w| (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]))
        .sum();
    // the outline both ends lie on (a ring of the section, its repeated last point dropped)
    let rings: Vec<Vec<[f64; 2]>> = section
        .iter()
        .map(|l| {
            let mut l = l.clone();
            while l.len() > 1 && l.first() == l.last() {
                l.pop();
            }
            l
        })
        .filter(|l| l.len() >= 3)
        .collect();
    let (gap, k, fa, fb) = rings
        .iter()
        .enumerate()
        .map(|(k, r)| {
            let (da, sa, ta) = foot_on(r, a);
            let (db, sb, tb) = foot_on(r, b);
            (da.max(db), k, (sa, ta), (sb, tb))
        })
        .min_by(|x, y| x.0.total_cmp(&y.0))
        .ok_or("the sketch plane does not cut the body")?;
    if gap > 0.25 * length + thickness {
        return Err("draw the rib's two ends on the body's walls".into());
    }
    let ring = &rings[k];
    let material = |p: [f64; 2]| rings.iter().filter(|r| contains(r, p)).count() % 2 == 1;
    // the two ways of closing the chain: back round the outline either way; the rib fills
    // the one on the side of the chain where there is no material
    let mid = pts.len() / 2;
    let (p0, p1) = (pts[mid.saturating_sub(1)], pts[mid.max(1)]);
    let along = [p1[0] - p0[0], p1[1] - p0[1]];
    let l = along[0].hypot(along[1]).max(1e-300);
    let left = [-along[1] / l, along[0] / l];
    let probe = 1e-4 * length.max(thickness);
    let centre = [(p0[0] + p1[0]) / 2.0, (p0[1] + p1[1]) / 2.0];
    let mut best: Option<(f64, Vec<[f64; 2]>)> = None;
    for forward in [true, false] {
        let mut poly = pts.clone();
        let back = round_ring(ring, fb, fa, forward);
        poly.extend(back);
        let area = signed_area2(&poly);
        // the inside of the closed outline lies left of the chain when it turns
        // counter-clockwise
        let side = if area > 0.0 { 1.0 } else { -1.0 };
        let q = [
            centre[0] + left[0] * probe * side,
            centre[1] + left[1] * probe * side,
        ];
        if area.abs() > 0.0 && !material(q) && best.as_ref().is_none_or(|(b, _)| area.abs() < *b) {
            best = Some((area.abs(), poly));
        }
    }
    let (_, mut poly) = best.ok_or("the rib's chain lies inside the body: draw it across a gap")?;
    poly.dedup_by(|x, y| (x[0] - y[0]).hypot(x[1] - y[1]) < 1e-12);
    if signed_area2(&poly) < 0.0 {
        poly.reverse();
    }
    let n = poly.len();
    let outer = Loop2 {
        segs: (0..n)
            .map(|i| Seg2::Line {
                a: poly[i],
                b: poly[(i + 1) % n],
            })
            .filter(|s| match s {
                Seg2::Line { a, b } => (a[0] - b[0]).hypot(a[1] - b[1]) > 1e-12,
                _ => true,
            })
            .collect(),
    };
    let frame = data.plane.frame();
    let start = Frame {
        o: frame.o - frame.z * (thickness / 2.0),
        ..frame
    };
    let mut part = extrude(
        &Profile {
            outer,
            holes: vec![],
        },
        &start,
        thickness,
    )
    .map_err(|e| format!("rib: {e:?}"))?;
    part.name = "rib".into();
    Ok(part)
}

pub fn extrude_sketch(data: &SketchData, depth: f64) -> Option<Part> {
    let (profs, _) = profiles(&data.sk);
    let mut plane = data.plane.frame();
    if data.end == crate::seat::End::Symmetric {
        plane.o = plane.o - plane.z * (0.5 * depth);
    }
    let mut faces = Vec::new();
    for p in &profs {
        if let Ok(part) = extrude(p, &plane, depth) {
            faces.extend(part.faces);
        }
    }
    (!faces.is_empty()).then(|| Part {
        name: "sketch extrusion".into(),
        faces,
        ..Default::default()
    })
}

/// Standard sections for weldments (millimetres; nominal sizes, drawn without their rolling
/// radii): name and section.
pub const SECTIONS: [(&str, nurbix_brep::weldment::Section); 10] = {
    use nurbix_brep::weldment::Section::*;
    [
        (
            "Square tube 40x40x3",
            RectTube {
                w: 40.0,
                h: 40.0,
                t: 3.0,
            },
        ),
        (
            "Square tube 50x50x4",
            RectTube {
                w: 50.0,
                h: 50.0,
                t: 4.0,
            },
        ),
        (
            "Rectangular tube 60x40x3",
            RectTube {
                w: 40.0,
                h: 60.0,
                t: 3.0,
            },
        ),
        ("Round tube 33.7x3.2", RoundTube { d: 33.7, t: 3.2 }),
        ("Round tube 48.3x3.2", RoundTube { d: 48.3, t: 3.2 }),
        (
            "Angle 40x40x4",
            Angle {
                a: 40.0,
                b: 40.0,
                t: 4.0,
            },
        ),
        (
            "Angle 50x50x5",
            Angle {
                a: 50.0,
                b: 50.0,
                t: 5.0,
            },
        ),
        (
            "IPE 80",
            IBeam {
                h: 80.0,
                b: 46.0,
                tw: 3.8,
                tf: 5.2,
            },
        ),
        (
            "IPE 100",
            IBeam {
                h: 100.0,
                b: 55.0,
                tw: 4.1,
                tf: 5.7,
            },
        ),
        ("Flat bar 40x8", Flat { w: 40.0, t: 8.0 }),
    ]
};

/// The cut list of a weldment sketch (cheap: from the plan, no solids), with how many ends
/// three or more members meet at (left square) and how many met another's side (cut back).
pub fn weldment_cut_list(
    data: &SketchData,
    section: usize,
) -> Result<(Vec<nurbix_brep::weldment::CutItem>, usize, usize), String> {
    let (_, s) = SECTIONS
        .get(section)
        .ok_or_else(|| "unknown section".to_string())?;
    let plan = nurbix_brep::weldment::plan(&weldment_lines(data)?, s, data.plane.frame().z)?;
    let count = |f: &dyn Fn(&nurbix_brep::weldment::Plan) -> [bool; 2]| {
        plan.iter().flat_map(f).filter(|b| *b).count()
    };
    let items = nurbix_brep::weldment::cut_list(
        &plan
            .iter()
            .map(|p| (p.length, p.angles))
            .collect::<Vec<_>>(),
    );
    Ok((items, count(&|p| p.crowded), count(&|p| p.abuts)))
}

/// The lines of a weldment sketch that are not construction geometry, in world space.
fn weldment_lines(data: &SketchData) -> Result<Vec<[Vec3; 2]>, String> {
    let f = data.plane.frame();
    let lines: Vec<[Vec3; 2]> = (0..data.sk.num_lines())
        .map(Line)
        .filter(|&l| !data.sk.is_construction(nurbix_solver::Geo::Line(l)))
        .map(|l| {
            let (a, b) = data.sk.line_points(l);
            let (a, b) = (data.sk.point(a), data.sk.point(b));
            [f.at(a[0], a[1], 0.0), f.at(b[0], b[1], 0.0)]
        })
        .collect();
    if lines.is_empty() {
        return Err("a weldment needs lines".into());
    }
    Ok(lines)
}

/// The members of a weldment sketch: every line that is not construction geometry, in world
/// space, with the section of [`SECTIONS`] at `section`.
pub fn weldment_members(
    data: &SketchData,
    section: usize,
) -> Result<Vec<nurbix_brep::weldment::Member>, String> {
    let (_, s) = SECTIONS
        .get(section)
        .ok_or_else(|| "unknown section".to_string())?;
    nurbix_brep::weldment::frame(&weldment_lines(data)?, s, data.plane.frame().z)
}

/// Names for the faces of a solid extruded from `data`'s sketch, by the sketch entity each
/// comes from rather than by its order: a side by the line, arc or circle it stands on
/// (`0.sL3`, `0.sA1`, `0.sC0`), the end faces by which way they face (`0.cap+`, `0.cap-`, with
/// their order among such when there are several). Lines added to the sketch then leave the
/// names of the faces of the others as they were, so references to edges between them hold
/// (the order of the faces round a profile changes when a line is added: PLAN 165). A face no
/// entity accounts for keeps its name by order.
pub fn name_extrusion(part: &mut Part, data: &SketchData) {
    use nurbix_solver::{ArcId, Circle, Geo, Line};
    let sk = &data.sk;
    let frame = data.plane.frame();
    let size = part
        .bounds()
        .map_or(1.0, |(lo, hi)| (hi - lo).length())
        .max(1e-9);
    let tol = 1e-6 * size;
    let flat = |p: Vec3| [(p - frame.o).dot(frame.x), (p - frame.o).dot(frame.y)];
    let dist_seg = |q: [f64; 2], a: [f64; 2], b: [f64; 2]| {
        let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
        let l2 = dx * dx + dy * dy;
        let t = if l2 > 0.0 {
            (((q[0] - a[0]) * dx + (q[1] - a[1]) * dy) / l2).clamp(0.0, 1.0)
        } else {
            0.0
        };
        (q[0] - a[0] - t * dx).hypot(q[1] - a[1] - t * dy)
    };
    // the entity a side's middle stands over, and how near
    let entity_at = |q: [f64; 2]| -> Option<String> {
        let mut best: Option<(f64, String)> = None;
        let mut offer = |d: f64, name: String| {
            if d < 1e3 * tol && best.as_ref().is_none_or(|b| d < b.0) {
                best = Some((d, name));
            }
        };
        for i in 0..sk.num_lines() {
            let l = Line(i);
            if sk.is_construction(Geo::Line(l)) {
                continue;
            }
            let (a, b) = sk.line_points(l);
            offer(dist_seg(q, sk.point(a), sk.point(b)), format!("sL{i}"));
        }
        for i in 0..sk.num_arcs() {
            let a = ArcId(i);
            if sk.is_construction(Geo::Arc(a)) {
                continue;
            }
            let (c, _, _) = sk.arc_points(a);
            let c = sk.point(c);
            offer(
                ((q[0] - c[0]).hypot(q[1] - c[1]) - sk.arc_radius(a)).abs(),
                format!("sA{i}"),
            );
        }
        for i in 0..sk.num_circles() {
            let c = Circle(i);
            if sk.is_construction(Geo::Circle(c)) {
                continue;
            }
            let o = sk.point(sk.center(c));
            offer(
                ((q[0] - o[0]).hypot(q[1] - o[1]) - sk.radius(c)).abs(),
                format!("sC{i}"),
            );
        }
        best.map(|b| b.1)
    };
    let mut names: Vec<String> = Vec::with_capacity(part.faces.len());
    let (mut up, mut down) = (0, 0);
    for (i, f) in part.faces.iter().enumerate() {
        let m = nurbix_brep::naming::face_middle(f);
        let (u, v) = f.surface.inverse(m, None);
        let n = f.surface.normal(u, v) * if f.same_sense { 1.0 } else { -1.0 };
        let along = n.dot(frame.z);
        let name = if along > 1.0 - 1e-9 {
            up += 1;
            if up == 1 {
                "cap+".to_string()
            } else {
                format!("cap+{}", up - 1)
            }
        } else if along < -1.0 + 1e-9 {
            down += 1;
            if down == 1 {
                "cap-".to_string()
            } else {
                format!("cap-{}", down - 1)
            }
        } else {
            entity_at(flat(m)).unwrap_or_else(|| format!("f{i}"))
        };
        names.push(name);
    }
    // (two faces from one entity, should it happen, told apart)
    let mut seen: std::collections::HashMap<String, usize> = std::collections::HashMap::new();
    part.names = names
        .into_iter()
        .map(|n| {
            let k = seen.entry(n.clone()).or_insert(0);
            *k += 1;
            if *k == 1 {
                format!("0.{n}")
            } else {
                format!("0.{n}#{}", *k - 1)
            }
        })
        .collect();
}

#[cfg(test)]
mod tests {
    use super::*;
    use nurbix_brep::{tessellate_part, TessParams};
    use nurbix_solver::Constraint;

    #[test]
    fn splines_and_ellipses_make_regions_close_to_their_curves() {
        use nurbix_solver::{EllipseId, SplineId};
        // an ellipse 10 × 5: its region's area is π a b within the arcs' tolerance
        let mut sk = Sketch::new();
        let (c, m) = (sk.add_point(3.0, -2.0), sk.add_point(13.0, -2.0));
        sk.add_ellipse(c, m, 5.0);
        let (regions, open) = profiles(&sk);
        assert_eq!((regions.len(), open), (1, 0));
        let area = regions[0].outer.signed_area().abs();
        let want = std::f64::consts::PI * 50.0;
        assert!((area - want).abs() < 2e-4 * want, "{area} vs {want}");
        // every arc within a ten-thousandth of the size of the true ellipse
        for seg in &regions[0].outer.segs {
            if let Seg2::Arc { center, r, a0, a1 } = *seg {
                for k in 0..=8 {
                    let t = a0 + (a1 - a0) * k as f64 / 8.0;
                    let q = [center[0] + r * t.cos(), center[1] + r * t.sin()];
                    let (x, y) = ((q[0] - 3.0) / 10.0, (q[1] + 2.0) / 5.0);
                    assert!((x * x + y * y - 1.0).abs() < 4e-4, "{q:?}");
                }
            }
        }
        let e = EllipseId(0);
        assert!((ellipse_at(&sk, e, std::f64::consts::FRAC_PI_2).0[1] - 3.0).abs() < 1e-12);
        // a spline arch closed by a line: one region, its area that of the drawn curve
        let mut arch = Sketch::new();
        let p: Vec<Pt> = [[0.0, 0.0], [5.0, 4.0], [12.0, 5.0], [20.0, 0.0]]
            .iter()
            .map(|q| arch.add_point(q[0], q[1]))
            .collect();
        arch.add_spline(p.clone());
        arch.add_line(p[3], p[0]);
        let (regions, open) = profiles(&arch);
        assert_eq!((regions.len(), open), (1, 0));
        let area = regions[0].outer.signed_area().abs();
        let curve = spline_polyline(&arch, SplineId(0), 400);
        let drawn = 0.5
            * curve
                .windows(2)
                .map(|w| w[0][0] * w[1][1] - w[1][0] * w[0][1])
                .sum::<f64>()
                .abs();
        assert!((area - drawn).abs() < 1e-3 * drawn, "{area} vs {drawn}");
        // an open spline is a sweep path from its first point to its last
        let mut path = Sketch::new();
        let q: Vec<Pt> = [[0.0, 0.0], [10.0, 3.0], [20.0, 0.0]]
            .iter()
            .map(|v| path.add_point(v[0], v[1]))
            .collect();
        path.add_spline(q);
        let segs = open_path(&path).unwrap();
        assert!(segs.len() >= 2);
        let s0 = segs[0].start();
        assert!(s0[0].abs() < 1e-12 && s0[1].abs() < 1e-12, "{s0:?}");
        // a construction spline is no part of profiles
        arch.set_construction(nurbix_solver::Geo::Spline(SplineId(0)), true);
        assert_eq!(profiles(&arch).0.len(), 0);
        // an ellipse inside a closed spline is a hole of its region
        let mut cam = Sketch::new();
        let p: Vec<Pt> = [
            [30.0, 0.0],
            [18.0, 16.0],
            [-4.0, 18.0],
            [-16.0, 6.0],
            [-14.0, -10.0],
            [10.0, -16.0],
        ]
        .iter()
        .map(|q| cam.add_point(q[0], q[1]))
        .collect();
        let mut ring = p.clone();
        ring.push(p[0]);
        cam.add_spline(ring);
        let (c, m) = (cam.add_point(2.0, 0.0), cam.add_point(10.0, 3.0));
        cam.add_ellipse(c, m, 4.0);
        let (regions, open) = profiles(&cam);
        assert_eq!((regions.len(), open, regions[0].holes.len()), (1, 0, 1));
        // and an extruded ellipse has the volume of its area
        let mut d = SketchData::new(SketchPlane::Xy);
        let (c, m) = (d.sk.add_point(0.0, 0.0), d.sk.add_point(8.0, 0.0));
        d.sk.add_ellipse(c, m, 3.0);
        let part = extrude_sketch(&d, 4.0).unwrap();
        let (mesh, rep) = tessellate_part(&part, &TessParams::for_part(&part));
        assert_eq!(rep.failed_faces, 0);
        let want = std::f64::consts::PI * 24.0 * 4.0;
        assert!(
            (mesh.signed_volume() - want).abs() < 5e-3 * want,
            "{}",
            mesh.signed_volume()
        );
    }

    #[test]
    fn mirrors_follow_their_originals_and_patterns_repeat_them() {
        use nurbix_solver::{ArcId, Circle};
        // a quarter arc and a line meeting it, mirrored across the vertical line x = 0
        let mut sk = Sketch::new();
        let (a0, a1) = (sk.add_point(0.0, -5.0), sk.add_point(0.0, 5.0));
        let axis = sk.add_line(a0, a1);
        let (c, s0, e0) = (
            sk.add_point(4.0, 0.0),
            sk.add_point(6.0, 0.0),
            sk.add_point(4.0, 2.0),
        );
        let arc = sk.add_arc(c, s0, e0);
        let tip = sk.add_point(1.0, 2.0);
        let l = sk.add_line(e0, tip);
        let picked = Curves {
            lines: vec![axis, l],
            arcs: vec![arc],
            ..Default::default()
        };
        let made = mirror_entities(&mut sk, &picked, axis).unwrap();
        assert_eq!(made, 2);
        // the copied arc runs from the image of the end to the image of the start
        let (mc, ms, me) = sk.arc_points(ArcId(1));
        assert_eq!(sk.point(mc), [-4.0, 0.0]);
        assert_eq!(sk.point(ms), [-4.0, 2.0]);
        assert_eq!(sk.point(me), [-6.0, 0.0]);
        // the arc's end and the line share one image point
        assert_eq!(sk.line_points(Line(2)).0, ms);
        // moving the original moves the mirror once solved
        sk.set_point(tip, [2.0, 3.0]);
        sk.add_constraint(nurbix_solver::Constraint::Fixed(tip, [2.0, 3.0]));
        sk.add_constraint(nurbix_solver::Constraint::Fixed(a0, [0.0, -5.0]));
        sk.add_constraint(nurbix_solver::Constraint::Fixed(a1, [0.0, 5.0]));
        let _ = sk.solve();
        let image = sk.line_points(Line(2)).1;
        let w = sk.point(image);
        assert!(
            (w[0] + 2.0).abs() < 1e-6 && (w[1] - 3.0).abs() < 1e-6,
            "{w:?}"
        );
        // a circle repeated 4 times round the origin, and a line 3 times along x
        let mut p = Sketch::new();
        let o = p.add_point(10.0, 0.0);
        let k = p.add_circle(o, 1.0);
        let turn = |q: [f64; 2], i: usize| {
            let t = std::f64::consts::TAU * i as f64 / 4.0;
            [
                q[0] * t.cos() - q[1] * t.sin(),
                q[0] * t.sin() + q[1] * t.cos(),
            ]
        };
        let one = Curves {
            circles: vec![k],
            ..Default::default()
        };
        assert_eq!(pattern_entities(&mut p, &one, 4, &turn).unwrap(), 3);
        let c2 = p.point(p.center(Circle(2)));
        assert!((c2[0] + 10.0).abs() < 1e-12 && c2[1].abs() < 1e-12);
        let (q0, q1) = (p.add_point(0.0, 0.0), p.add_point(0.0, 5.0));
        let line = p.add_line(q0, q1);
        let step = |q: [f64; 2], i: usize| [q[0] + 7.0 * i as f64, q[1]];
        let lines = Curves {
            lines: vec![line],
            ..Default::default()
        };
        pattern_entities(&mut p, &lines, 3, &step).unwrap();
        assert_eq!(p.point(p.line_points(Line(2)).0), [14.0, 0.0]);
        assert!(pattern_entities(&mut p, &lines, 1, &step).is_err());
    }

    #[test]
    fn offsets_keep_chains_joined_and_go_outwards_from_closed_ones() {
        use nurbix_solver::{ArcId, Circle};
        // a 10 × 6 rectangle drawn clockwise: 1 outwards is 12 × 8, whichever way it runs
        let mut sk = Sketch::new();
        let p: Vec<Pt> = [[0.0, 0.0], [0.0, 6.0], [10.0, 6.0], [10.0, 0.0]]
            .iter()
            .map(|q| sk.add_point(q[0], q[1]))
            .collect();
        let ls: Vec<Line> = (0..4).map(|i| sk.add_line(p[i], p[(i + 1) % 4])).collect();
        assert_eq!(offset_entities(&mut sk, &ls, &[], &[], 1.0).unwrap(), 4);
        let (regions, open) = profiles(&sk);
        assert_eq!((regions.len(), open), (1, 0));
        let outer = polygon(&regions[0].outer);
        let (lo, hi) = outer
            .iter()
            .fold(([f64::MAX; 2], [f64::MIN; 2]), |(l, h), q| {
                (
                    [l[0].min(q[0]), l[1].min(q[1])],
                    [h[0].max(q[0]), h[1].max(q[1])],
                )
            });
        assert_eq!((lo, hi), ([-1.0, -1.0], [11.0, 7.0]));
        assert_eq!(regions[0].holes.len(), 1);
        // a slot (two lines, two half circles of radius 4) 0.5 inwards: radius 3.5, still
        // tangent, one closed loop
        let mut slot = Sketch::new();
        add_slot(&mut slot, [0.0, 0.0], [10.0, 0.0], 4.0).unwrap();
        let lines: Vec<Line> = (0..slot.num_lines()).map(Line).collect();
        let arcs: Vec<ArcId> = (0..slot.num_arcs()).map(ArcId).collect();
        offset_entities(&mut slot, &lines, &arcs, &[], -0.5).unwrap();
        let radii: Vec<f64> = (arcs.len()..slot.num_arcs())
            .map(|a| slot.arc_radius(ArcId(a)))
            .collect();
        assert_eq!(radii.len(), 2);
        assert!(radii.iter().all(|r| (r - 3.5).abs() < 1e-9), "{radii:?}");
        assert_eq!(slot.num_lines(), 4, "no bridging lines at tangent joints");
        let (regions, open) = profiles(&slot);
        assert_eq!((regions.len(), open), (1, 0));
        // an open L to its left: the corner moves to where the offsets cross
        let mut l = Sketch::new();
        let q: Vec<Pt> = [[0.0, 0.0], [10.0, 0.0], [10.0, 5.0]]
            .iter()
            .map(|v| l.add_point(v[0], v[1]))
            .collect();
        let ls = [l.add_line(q[0], q[1]), l.add_line(q[1], q[2])];
        offset_entities(&mut l, &ls, &[], &[], 1.0).unwrap();
        let corner = l.line_points(Line(2)).1;
        assert_eq!(l.point(corner), [9.0, 1.0]);
        // a face's outline with a hole, both given: inwards shrinks the outline and grows the
        // hole (the region shrinks as one)
        let mut face = Sketch::new();
        let p: Vec<Pt> = [[0.0, 0.0], [20.0, 0.0], [20.0, 10.0], [0.0, 10.0]]
            .iter()
            .map(|q| face.add_point(q[0], q[1]))
            .collect();
        let ls: Vec<Line> = (0..4)
            .map(|i| face.add_line(p[i], p[(i + 1) % 4]))
            .collect();
        let o = face.add_point(10.0, 5.0);
        let hole = face.add_circle(o, 2.0);
        offset_entities(&mut face, &ls, &[], &[hole], -1.0).unwrap();
        assert!((face.radius(Circle(1)) - 3.0).abs() < 1e-12);
        let corner = face.line_points(Line(4)).0;
        assert_eq!(face.point(corner), [1.0, 1.0]);
        // circles grow outwards; shrinking one to nothing is refused
        let mut c = Sketch::new();
        let o = c.add_point(1.0, 1.0);
        let k = c.add_circle(o, 3.0);
        offset_entities(&mut c, &[], &[], &[k], 2.0).unwrap();
        assert!((c.radius(Circle(1)) - 5.0).abs() < 1e-12);
        assert!(offset_entities(&mut c, &[], &[], &[k], -4.0).is_err());
    }

    #[test]
    fn a_rib_fills_the_corner_of_an_l_up_to_its_walls() {
        // an L in the sketch plane: base 0..40 × 0..5, wall 0..5 × 0..30
        let section = vec![vec![
            [0.0, 0.0],
            [40.0, 0.0],
            [40.0, 5.0],
            [5.0, 5.0],
            [5.0, 30.0],
            [0.0, 30.0],
        ]];
        // the rib's line from the wall at height 25 to the base at x 30
        let mut data = SketchData::new(SketchPlane::Xz);
        let (p, q) = (data.sk.add_point(5.0, 25.0), data.sk.add_point(30.0, 5.0));
        data.sk.add_line(p, q);
        let rib = rib_part(&data, 2.0, &section).unwrap();
        let (m, rep) = tessellate_part(&rib, &TessParams::for_part(&rib));
        assert_eq!(rep.failed_faces, 0);
        // the triangle between the line and the inner corner (5, 5), 2 thick
        let want = 0.5 * 25.0 * 20.0 * 2.0;
        assert!(
            (m.signed_volume() - want).abs() < 1e-6 * want,
            "{}",
            m.signed_volume()
        );
        // drawn the other way round, the same rib
        let mut back = SketchData::new(SketchPlane::Xz);
        let (p, q) = (back.sk.add_point(30.0, 5.0), back.sk.add_point(5.0, 25.0));
        back.sk.add_line(p, q);
        let rib = rib_part(&back, 2.0, &section).unwrap();
        let (m, _) = tessellate_part(&rib, &TessParams::for_part(&rib));
        assert!((m.signed_volume() - want).abs() < 1e-6 * want);
        // ends far from the walls, or no open chain, are refused
        let mut far = SketchData::new(SketchPlane::Xz);
        let (p, q) = (far.sk.add_point(60.0, 50.0), far.sk.add_point(70.0, 60.0));
        far.sk.add_line(p, q);
        assert!(rib_part(&far, 2.0, &section).is_err());
        assert!(rib_part(&SketchData::new(SketchPlane::Xz), 2.0, &section).is_err());
    }

    #[test]
    fn construction_geometry_is_left_out_of_profiles_and_paths() {
        use nurbix_solver::Geo;
        let mut sk = Sketch::new();
        rect(&mut sk, 0.0, 0.0, 10.0, 10.0);
        let ctr = sk.add_point(5.0, 5.0);
        let c = sk.add_circle(ctr, 2.0);
        let (prof, _) = profiles(&sk);
        assert_eq!((prof.len(), prof[0].holes.len()), (1, 1));
        sk.set_construction(Geo::Circle(c), true);
        let (prof, _) = profiles(&sk);
        assert_eq!((prof.len(), prof[0].holes.len()), (1, 0));
        // a construction diagonal neither splits the square nor leaves a chain open
        let (a, b) = (sk.add_point(0.0, 0.0), sk.add_point(10.0, 10.0));
        let d = sk.add_line(a, b);
        sk.set_construction(Geo::Line(d), true);
        let (prof, open) = profiles(&sk);
        assert_eq!((prof.len(), open), (1, 0));
        // a path with a construction line beside it is still the one open path
        let mut path = Sketch::new();
        let q: Vec<_> = [
            [0.0, 0.0],
            [10.0, 0.0],
            [10.0, 10.0],
            [30.0, 30.0],
            [40.0, 30.0],
        ]
        .iter()
        .map(|p| path.add_point(p[0], p[1]))
        .collect();
        path.add_line(q[0], q[1]);
        path.add_line(q[1], q[2]);
        let aside = path.add_line(q[3], q[4]);
        assert!(open_path(&path).is_none());
        path.set_construction(Geo::Line(aside), true);
        assert_eq!(open_path(&path).map(|p| p.len()), Some(2));
        // saved with the sketch; sketches saved before construction geometry read as none
        let text = serde_json::to_string(&path).unwrap();
        let back: Sketch = serde_json::from_str(&text).unwrap();
        assert!(back.is_construction(Geo::Line(aside)));
        let old = text.replace(",\"construction\":[[false,false,true],[],[]]", "");
        assert_ne!(old, text);
        let back: Sketch = serde_json::from_str(&old).unwrap();
        assert!(!back.is_construction(Geo::Line(aside)));
    }

    fn rect(sk: &mut Sketch, x0: f64, y0: f64, x1: f64, y1: f64) {
        let p = [
            sk.add_point(x0, y0),
            sk.add_point(x1, y0),
            sk.add_point(x1, y1),
            sk.add_point(x0, y1),
        ];
        for i in 0..4 {
            sk.add_line(p[i], p[(i + 1) % 4]);
        }
    }

    #[test]
    fn square_with_hole_and_island() {
        let mut d = SketchData::new(SketchPlane::Xy);
        rect(&mut d.sk, 0.0, 0.0, 10.0, 10.0);
        let c = d.sk.add_point(5.0, 5.0);
        d.sk.add_circle(c, 2.0); // hole
        let c2 = d.sk.add_point(5.0, 5.0);
        d.sk.add_circle(c2, 1.0); // island inside the hole
        let (profs, open) = profiles(&d.sk);
        assert_eq!(open, 0);
        assert_eq!(profs.len(), 2, "outer plate and the island");
        let part = extrude_sketch(&d, 2.0).unwrap();
        let (m, rep) = tessellate_part(&part, &TessParams::for_part(&part));
        assert_eq!(rep.failed_faces, 0, "{:?}", rep.failures);
        let exact = (100.0 - std::f64::consts::PI * 4.0 + std::f64::consts::PI) * 2.0;
        assert!(
            (m.signed_volume() - exact).abs() / exact < 8e-3,
            "{} vs {exact}",
            m.signed_volume()
        );
    }

    #[test]
    fn open_chains_are_reported_and_ignored() {
        let mut d = SketchData::new(SketchPlane::Xz);
        let (a, b, c) = (
            d.sk.add_point(0.0, 0.0),
            d.sk.add_point(1.0, 0.0),
            d.sk.add_point(1.0, 1.0),
        );
        d.sk.add_line(a, b);
        d.sk.add_line(b, c);
        let (profs, open) = profiles(&d.sk);
        assert!(profs.is_empty() && open == 1);
        assert!(extrude_sketch(&d, 1.0).is_none());
    }

    #[test]
    fn solved_dimensions_drive_the_solid() {
        let mut d = SketchData::new(SketchPlane::Yz);
        let p = [
            d.sk.add_point(0.0, 0.0),
            d.sk.add_point(3.0, 0.2),
            d.sk.add_point(3.1, 2.0),
            d.sk.add_point(-0.1, 1.9),
        ];
        for i in 0..4 {
            d.sk.add_line(p[i], p[(i + 1) % 4]);
        }
        d.sk.add_constraint(Constraint::Fixed(p[0], [0.0, 0.0]));
        d.sk.add_constraint(Constraint::Horizontal(p[0], p[1]));
        d.sk.add_constraint(Constraint::Vertical(p[1], p[2]));
        d.sk.add_constraint(Constraint::Horizontal(p[2], p[3]));
        d.sk.add_constraint(Constraint::Vertical(p[3], p[0]));
        let w =
            d.sk.add_constraint(Constraint::HorizontalDistance(p[0], p[1], 4.0));
        d.sk.add_constraint(Constraint::VerticalDistance(p[1], p[2], 3.0));
        assert!(d.sk.solve().is_solved());
        let vol = |d: &SketchData| {
            let part = extrude_sketch(d, 2.0).unwrap();
            tessellate_part(&part, &TessParams::for_part(&part))
                .0
                .signed_volume()
        };
        assert!((vol(&d) - 24.0).abs() < 1e-6);
        // editing a dimension changes the geometry parametrically
        d.sk.set_constraint(w, Constraint::HorizontalDistance(p[0], p[1], 10.0));
        assert!(d.sk.solve().is_solved());
        assert!((vol(&d) - 60.0).abs() < 1e-6);
    }

    #[test]
    fn arc_profiles_extrude_and_revolve_with_exact_volumes() {
        use std::f64::consts::PI;
        // half disc of radius 2: an arc (centre origin, from (2,0) ccw to (-2,0)) closed by a line
        let mut d = SketchData::new(SketchPlane::Xy);
        let (c, a, b) = (
            d.sk.add_point(0.0, 0.0),
            d.sk.add_point(2.0, 0.0),
            d.sk.add_point(-2.0, 0.0),
        );
        d.sk.add_arc(c, a, b);
        d.sk.add_line(b, a);
        let (profs, open) = profiles(&d.sk);
        assert_eq!((profs.len(), open), (1, 0));
        let vol = |op: SketchOp| {
            let part = build_sketch(&d, op).unwrap();
            tessellate_part(&part, &TessParams::for_part(&part))
                .0
                .signed_volume()
        };
        let half_disc = PI * 4.0 / 2.0;
        assert!(
            (vol(SketchOp::Extrude { depth: 3.0 }) - half_disc * 3.0).abs() / (half_disc * 3.0)
                < 8e-3
        );
        // revolving the half disc about the X axis (its diameter) gives a sphere of radius 2
        let sphere = 4.0 / 3.0 * PI * 8.0;
        let v = vol(SketchOp::Revolve {
            axis: ProfileAxis::X,
            angle: 360.0,
        });
        assert!((v - sphere).abs() / sphere < 1.5e-2, "{v} vs {sphere}");
        // a quarter turn is a quarter of the volume
        let q = vol(SketchOp::Revolve {
            axis: ProfileAxis::X,
            angle: 90.0,
        });
        assert!((q - sphere / 4.0).abs() / (sphere / 4.0) < 1.5e-2, "{q}");
    }

    #[test]
    fn corners_with_arcs_are_rounded_tangent_and_stay_so() {
        use nurbix_solver::{ArcId, Constraint as K};
        let dist = |p: [f64; 2], q: [f64; 2]| (p[0] - q[0]).hypot(p[1] - q[1]);
        // a line from (0, 0) to the corner (10, 0), an arc of radius 10 about (20, 0) leaving
        // the corner downward
        let mut sk = Sketch::new();
        let (a, p) = (sk.add_point(0.0, 0.0), sk.add_point(10.0, 0.0));
        let l = sk.add_line(a, p);
        let (c, e) = (sk.add_point(20.0, 0.0), sk.add_point(20.0, -10.0));
        let big = sk.add_arc(c, p, e);
        sk.add_constraint(K::Fixed(a, [0.0, 0.0]));
        sk.add_constraint(K::Fixed(c, [20.0, 0.0]));
        sk.add_constraint(K::Horizontal(a, p));
        sk.add_constraint(K::ArcRadius(big, 10.0));
        round_corner(&mut sk, p, 2.0, false).unwrap();
        assert!(sk.solve().is_solved());
        let fillet = ArcId(sk.num_arcs() - 1);
        let check = |sk: &Sketch, big_r: f64| {
            let (fc, fs, fe) = sk.arc_points(fillet);
            let f = sk.point(fc);
            assert!((sk.arc_radius(fillet) - 2.0).abs() < 1e-7);
            // 2 from the line, and the big arc's radius and 2 from its centre: tangent to both
            assert!((f[1].abs() - 2.0).abs() < 1e-7, "{f:?}");
            assert!((dist(f, sk.point(c)) - (big_r + 2.0)).abs() < 1e-7, "{f:?}");
            // the curves end where the fillet does
            let (lp, _) = sk.line_points(l);
            let (_, bs, _) = sk.arc_points(big);
            let ends = [fs, fe];
            assert!(ends.contains(&lp) && ends.contains(&bs));
        };
        check(&sk, 10.0);
        // the big arc made larger: the fillet follows, tangent still
        let i = sk
            .constraints()
            .iter()
            .position(|k| matches!(k, K::ArcRadius(x, _) if *x == big))
            .unwrap();
        sk.set_constraint(i, K::ArcRadius(big, 11.0));
        assert!(sk.solve().is_solved());
        check(&sk, 11.0);
        // two arcs meeting at a corner of about 58°: about (0, 0) radius 10 ending at (10, 0),
        // and about (15, 8) starting there, a quarter turn round; a fillet of 3 between
        let mut sk = Sketch::new();
        let (o1, s1, p) = (
            sk.add_point(0.0, 0.0),
            sk.add_point(0.0, -10.0),
            sk.add_point(10.0, 0.0),
        );
        let a1 = sk.add_arc(o1, s1, p);
        let r2 = 89f64.sqrt();
        let end = (-8.0f64).atan2(-5.0) + std::f64::consts::FRAC_PI_2;
        let (o2, e2) = (
            sk.add_point(15.0, 8.0),
            sk.add_point(15.0 + r2 * end.cos(), 8.0 + r2 * end.sin()),
        );
        let a2 = sk.add_arc(o2, p, e2);
        round_corner(&mut sk, p, 3.0, false).unwrap();
        assert!(sk.solve().is_solved());
        let fillet = ArcId(sk.num_arcs() - 1);
        let f = sk.point(sk.arc_points(fillet).0);
        for (o, arc) in [(o1, a1), (o2, a2)] {
            let d = dist(f, sk.point(o));
            let r = sk.arc_radius(arc);
            assert!(
                (d - (r + 3.0)).abs() < 1e-7 || (d - (r - 3.0)).abs() < 1e-7,
                "{d} from a centre of an arc of {r}"
            );
        }
        // and a chamfer at a line–arc corner: a cut 2 long from the corner along each
        let mut sk = Sketch::new();
        let (a, p) = (sk.add_point(0.0, 0.0), sk.add_point(10.0, 0.0));
        sk.add_line(a, p);
        let (c, e) = (sk.add_point(20.0, 0.0), sk.add_point(20.0, -10.0));
        sk.add_arc(c, p, e);
        let lines = sk.num_lines();
        round_corner(&mut sk, p, 2.0, true).unwrap();
        assert_eq!(sk.num_lines(), lines + 1);
        let (q1, q2) = sk.line_points(Line(lines));
        let (q1, q2) = (sk.point(q1), sk.point(q2));
        assert!((dist(q1, [8.0, 0.0]).min(dist(q2, [8.0, 0.0]))) < 1e-9);
        // round the arc: 2 along it from the corner, 0.2 radians
        let on_arc = if dist(q1, [8.0, 0.0]) < 1e-9 { q2 } else { q1 };
        assert!((dist(on_arc, [20.0, 0.0]) - 10.0).abs() < 1e-9);
        let ang = (on_arc[1]).atan2(on_arc[0] - 20.0);
        assert!(
            (ang - (std::f64::consts::PI + 0.2)).abs() < 1e-9
                || (ang + std::f64::consts::PI - 0.2).abs() < 1e-9,
            "{ang}"
        );
    }

    #[test]
    fn filleted_and_chamfered_corners_have_exact_areas() {
        use std::f64::consts::PI;
        let area = |chamfer: bool, r: f64| {
            let mut d = SketchData::new(SketchPlane::Xy);
            let p = [
                d.sk.add_point(0.0, 0.0),
                d.sk.add_point(10.0, 0.0),
                d.sk.add_point(10.0, 6.0),
                d.sk.add_point(0.0, 6.0),
            ];
            for i in 0..4 {
                d.sk.add_line(p[i], p[(i + 1) % 4]);
            }
            round_corner(&mut d.sk, p[2], r, chamfer).unwrap();
            assert!(d.sk.solve().is_solved());
            let (profs, open) = profiles(&d.sk);
            assert_eq!((profs.len(), open), (1, 0), "loop must stay closed");
            profs[0].area()
        };
        // a quarter-disc fillet removes r² (1 - π/4); a chamfer removes r²/2
        assert!((area(false, 2.0) - (60.0 - 4.0 * (1.0 - PI / 4.0))).abs() < 1e-6);
        assert!((area(true, 2.0) - (60.0 - 2.0)).abs() < 1e-6);
        // invalid requests are rejected
        let mut d = SketchData::new(SketchPlane::Xy);
        let (a, b, c) = (
            d.sk.add_point(0.0, 0.0),
            d.sk.add_point(1.0, 0.0),
            d.sk.add_point(1.0, 1.0),
        );
        d.sk.add_line(a, b);
        d.sk.add_line(b, c);
        assert!(round_corner(&mut d.sk, b, 5.0, false).is_err());
        assert!(round_corner(&mut d.sk, a, 0.1, false).is_err());
    }

    #[test]
    fn regular_polygon_constraints_keep_it_regular_when_resized() {
        use nurbix_solver::Constraint;
        let mut d = SketchData::new(SketchPlane::Xy);
        let c = d.sk.add_point(0.0, 0.0);
        let n = 6usize;
        let verts: Vec<_> = (0..n)
            .map(|i| {
                let a = std::f64::consts::TAU * i as f64 / n as f64;
                d.sk.add_point(5.0 * a.cos() + 0.1, 5.0 * a.sin())
            })
            .collect();
        let lines: Vec<_> = (0..n)
            .map(|i| d.sk.add_line(verts[i], verts[(i + 1) % n]))
            .collect();
        d.sk.add_constraint(Constraint::Fixed(c, [0.0, 0.0]));
        let dims: Vec<_> = verts
            .iter()
            .map(|v| d.sk.add_constraint(Constraint::Distance(c, *v, 4.0)))
            .collect();
        for l in &lines[1..] {
            d.sk.add_constraint(Constraint::EqualLength(lines[0], *l));
        }
        assert!(d.sk.solve().is_solved());
        let area = |d: &SketchData| profiles(&d.sk).0[0].area();
        let hex = |r: f64| 1.5 * 3f64.sqrt() * r * r;
        assert!((area(&d) - hex(4.0)).abs() < 1e-6);
        for (i, v) in verts.iter().enumerate() {
            d.sk.set_constraint(dims[i], Constraint::Distance(c, *v, 2.0));
        }
        assert!(d.sk.solve().is_solved());
        assert!((area(&d) - hex(2.0)).abs() < 1e-6);
    }

    #[test]
    fn slot_has_exact_area_and_stays_a_slot_when_the_radius_changes() {
        use std::f64::consts::PI;
        let mut d = SketchData::new(SketchPlane::Xy);
        add_slot(&mut d.sk, [0.0, 0.0], [10.0, 5.0], 2.0).unwrap();
        assert!(d.sk.solve().is_solved());
        let (profs, open) = profiles(&d.sk);
        assert_eq!(
            (profs.len(), open),
            (1, 0),
            "lines and arcs close into one loop"
        );
        let len = 125f64.sqrt();
        assert!(
            (profs[0].area() - (len * 4.0 + PI * 4.0)).abs() < 1e-6,
            "{}",
            profs[0].area()
        );
        // widening the slot keeps it a valid slot with the new radius
        let radius_constraints: Vec<usize> =
            d.sk.constraints()
                .iter()
                .enumerate()
                .filter(|(_, c)| matches!(c, nurbix_solver::Constraint::ArcRadius(..)))
                .map(|(i, _)| i)
                .collect();
        for (k, i) in radius_constraints.iter().enumerate() {
            let arc = nurbix_solver::ArcId(k);
            d.sk.set_constraint(*i, nurbix_solver::Constraint::ArcRadius(arc, 3.0));
        }
        assert!(d.sk.solve().is_solved());
        let wide = profiles(&d.sk).0[0].area();
        assert!((wide - (len * 6.0 + PI * 9.0)).abs() < 1e-5, "{wide}");
        assert!(add_slot(&mut d.sk, [1.0, 1.0], [1.0, 1.0], 1.0).is_err());
    }

    #[test]
    fn trimming_lines_against_lines_and_circles() {
        let mut d = SketchData::new(SketchPlane::Xy);
        let sk = &mut d.sk;
        let (a, b) = (sk.add_point(0.0, 0.0), sk.add_point(10.0, 0.0));
        let horizontal = sk.add_line(a, b);
        let (c, e) = (sk.add_point(4.0, -3.0), sk.add_point(4.0, 3.0));
        sk.add_line(c, e);
        let (f, g) = (sk.add_point(7.0, -3.0), sk.add_point(7.0, 3.0));
        sk.add_line(f, g);
        // click the middle piece: both neighbours are crossings → two lines remain
        trim_line(sk, horizontal, [5.5, 0.0]).unwrap();
        assert_eq!(sk.num_lines(), 4);
        assert!(sk.solve().is_solved());
        let ends: Vec<_> = (0..sk.num_lines())
            .map(|i| {
                let (p, q) = sk.line_points(Line(i));
                (sk.point(p), sk.point(q))
            })
            .collect();
        assert!(ends
            .iter()
            .any(|(p, q)| p[0] == 0.0 && (q[0] - 4.0).abs() < 1e-9));
        assert!(ends
            .iter()
            .any(|(p, q)| (p[0] - 7.0).abs() < 1e-9 && q[0] == 10.0));
        // trimming the outer stub of one remaining piece against a circle
        let ctr = sk.add_point(2.0, 0.0);
        sk.add_circle(ctr, 1.0);
        let first = (0..sk.num_lines())
            .find(|&i| sk.point(sk.line_points(Line(i)).0)[0] == 0.0)
            .unwrap();
        trim_line(sk, Line(first), [0.2, 0.0]).unwrap();
        assert!(sk.solve().is_solved());
        let (p, _) = sk.line_points(Line(first));
        assert!(
            (sk.point(p)[0] - 1.0).abs() < 1e-6,
            "starts at the circle: {:?}",
            sk.point(p)
        );
        // a line nothing crosses cannot be trimmed
        let (x, y) = (sk.add_point(0.0, 20.0), sk.add_point(1.0, 20.0));
        let lonely = sk.add_line(x, y);
        assert!(trim_line(sk, lonely, [0.5, 20.0]).is_err());
    }

    #[test]
    fn loft_op_tapers_a_sketch_into_a_frustum() {
        let mut d = SketchData::new(SketchPlane::Xy);
        rect(&mut d.sk, 0.0, 0.0, 2.0, 2.0);
        let op = SketchOp::Loft {
            depth: 3.0,
            scale: 2.0,
            twist: 0.0,
        };
        let part = build_sketch(&d, op).unwrap();
        let v = tessellate_part(&part, &TessParams::for_part(&part))
            .0
            .signed_volume();
        assert!((v - 28.0).abs() < 1e-6, "{v}");
    }

    #[test]
    fn shell_op_hollows_the_sketch() {
        let mut d = SketchData::new(SketchPlane::Xy);
        rect(&mut d.sk, 0.0, 0.0, 10.0, 6.0);
        let op = SketchOp::Shell {
            depth: 4.0,
            wall: 1.0,
            floor: 1.0,
        };
        let part = build_sketch(&d, op).unwrap();
        let v = tessellate_part(&part, &TessParams::for_part(&part))
            .0
            .signed_volume();
        assert!((v - 144.0).abs() < 1e-6, "{v}");
    }

    fn elbow(sk: &mut Sketch) {
        let p = [
            sk.add_point(0.0, 0.0),
            sk.add_point(10.0, 0.0),
            sk.add_point(15.0, 5.0),
            sk.add_point(15.0, 15.0),
        ];
        let c = sk.add_point(10.0, 5.0);
        sk.add_line(p[0], p[1]);
        sk.add_arc(c, p[1], p[2]);
        sk.add_line(p[2], p[3]);
    }

    #[test]
    fn pipe_op_sweeps_a_circle_along_the_sketch_path() {
        let mut d = SketchData::new(SketchPlane::Xy);
        elbow(&mut d.sk);
        let path = open_path(&d.sk).unwrap();
        assert_eq!(path.len(), 3);
        let op = SketchOp::Pipe {
            radius: 1.0,
            wall: 0.0,
        };
        let part = build_sketch(&d, op).unwrap();
        let v = tessellate_part(&part, &TessParams::for_part(&part))
            .0
            .signed_volume();
        let want = std::f64::consts::PI * (10.0 + 5.0 * std::f64::consts::FRAC_PI_2 + 10.0);
        assert!((v - want).abs() / want < 0.015, "{v} vs {want}");
        // sketched on another plane the pipe follows it
        d.plane = SketchPlane::Xz;
        let moved = build_sketch(&d, op).unwrap();
        let (lo, hi) = moved.bounds().unwrap();
        assert!(hi.y - lo.y < 2.5 && hi.z - lo.z > 15.0, "{lo:?} {hi:?}");
    }

    #[test]
    fn a_weldment_puts_a_member_on_every_line_and_lists_its_cuts() {
        // a 400 × 300 rectangle on XZ with a construction diagonal (no member)
        let mut d = SketchData::new(SketchPlane::Xz);
        let p = [
            d.sk.add_point(0.0, 0.0),
            d.sk.add_point(400.0, 0.0),
            d.sk.add_point(400.0, 300.0),
            d.sk.add_point(0.0, 300.0),
        ];
        for i in 0..4 {
            d.sk.add_line(p[i], p[(i + 1) % 4]);
        }
        let diagonal = d.sk.add_line(p[0], p[2]);
        d.sk.set_construction(nurbix_solver::Geo::Line(diagonal), true);
        let part = build_sketch(&d, SketchOp::Weldment { section: 0 }).unwrap();
        let mut m = tessellate_part(&part, &TessParams::for_part(&part)).0;
        m.weld(1e-6);
        // 40 × 40 × 3 tube: 444 mm² along 1400 mm of centre line
        let v = m.signed_volume();
        assert!((v - 444.0 * 1400.0).abs() < 1e-3 * v, "{v}");
        // upright to the sketch plane: the frame 40 thick along y
        let (lo, hi) = m.bounds().unwrap();
        assert!((hi.y - lo.y - 40.0).abs() < 1e-6 && (hi.x - lo.x - 440.0).abs() < 1e-6);
        let (list, crowded, abuts) = weldment_cut_list(&d, 0).unwrap();
        assert_eq!((crowded, abuts), (0, 0));
        assert_eq!(list.len(), 2);
        assert_eq!((list[0].count, list[1].count), (2, 2));
        assert!((list[0].length - 440.0).abs() < 1e-9 && (list[1].length - 340.0).abs() < 1e-9);
        assert!(weldment_cut_list(&SketchData::new(SketchPlane::Xy), 0).is_err());
    }

    #[test]
    fn a_spline_path_with_a_construction_spline_guide_sweeps_a_frustum() {
        // a circle r 2 at the start of a straight spline 30 long along x; a construction
        // spline from 2 to 5 off it beside
        let mut d = SketchData::new(SketchPlane::Xy);
        let sk = &mut d.sk;
        let path: Vec<_> = (0..4).map(|k| sk.add_point(10.0 * k as f64, 0.0)).collect();
        sk.add_spline(path);
        let guide: Vec<_> = (0..3)
            .map(|k| sk.add_point(15.0 * k as f64, 2.0 + 1.5 * k as f64))
            .collect();
        let g = sk.add_spline(guide);
        sk.set_construction(nurbix_solver::Geo::Spline(g), true);
        let c = sk.add_point(0.0, 0.0);
        sk.add_circle(c, 2.0);
        assert!(spline_path(&d.sk).is_some());
        let op = SketchOp::Sweep {
            twist: 0.0,
            scale: 1.0,
            rise: 0.0,
        };
        let part = build_sketch(&d, op).expect("swept");
        let (mut m, _) =
            nurbix_brep::tessellate_part(&part, &nurbix_brep::TessParams::for_part(&part));
        let v = m.signed_volume();
        m.weld(1e-6);
        assert!(m.is_watertight());
        let want = std::f64::consts::PI * 30.0 / 3.0 * (4.0 + 10.0 + 25.0);
        assert!((v - want).abs() < 0.01 * want, "{v} vs {want}");
        // without the guide: the plain sweep along the spline
        d.sk.set_construction(nurbix_solver::Geo::Spline(g), false);
        assert!(spline_path(&d.sk).is_none());
    }

    #[test]
    fn open_path_rejects_closed_and_branching_sketches() {
        let mut d = SketchData::new(SketchPlane::Xy);
        rect(&mut d.sk, 0.0, 0.0, 4.0, 3.0);
        assert!(open_path(&d.sk).is_none());
        let mut d = SketchData::new(SketchPlane::Xy);
        elbow(&mut d.sk);
        assert!(open_path(&d.sk).is_some());
        // a spur from the middle of the chain makes it branch
        let spur = d.sk.add_point(10.0, -5.0);
        d.sk.add_line(nurbix_solver::Pt(1), spur);
        assert!(open_path(&d.sk).is_none());
    }

    #[test]
    fn draft_op_narrows_the_walls() {
        let mut d = SketchData::new(SketchPlane::Xy);
        rect(&mut d.sk, 0.0, 0.0, 10.0, 10.0);
        let op = SketchOp::Draft {
            depth: 10.0,
            angle: 5.0,
        };
        let part = build_sketch(&d, op).unwrap();
        let v = tessellate_part(&part, &TessParams::for_part(&part))
            .0
            .signed_volume();
        let top = 10.0 - 20.0 * 5.0_f64.to_radians().tan();
        let want = 10.0 / 3.0 * (100.0 + top * top + 10.0 * top);
        assert!((v - want).abs() < 1e-6, "{v} vs {want}");
    }

    #[test]
    fn a_spline_meets_a_line_and_an_arc_tangentially_and_as_curved() {
        use nurbix_solver::{Geo, SplineEnd};
        let mut sk = Sketch::new();
        // a line along x ending at (10, 0), the spline on from there
        let (a, b) = (sk.add_point(0.0, 0.0), sk.add_point(10.0, 0.0));
        let l = sk.add_line(a, b);
        let (p1, p2) = (sk.add_point(15.0, 3.0), sk.add_point(20.0, 8.0));
        let s = sk.add_spline(vec![b, p1, p2]);
        let start = |sk: &Sketch| {
            let c = spline_curve(sk, s).unwrap();
            let d = c.derivs_at(c.domain().0, 2);
            let (d1, d2) = (d[1], d[2]);
            let speed = d1.x.hypot(d1.y);
            (
                [d1.x / speed, d1.y / speed],
                (d1.x * d2.y - d1.y * d2.x) / speed.powi(3),
            )
        };
        let (free, _) = start(&sk);
        assert!(free[1].abs() > 0.1, "free, it leaves upward: {free:?}");
        sk.set_spline_end(s, 0, SplineEnd::Tangent(Geo::Line(l)));
        let (t, k) = start(&sk);
        assert!((t[0] - 1.0).abs() < 1e-9 && t[1].abs() < 1e-9, "{t:?}");
        assert!(k.abs() > 1e-3, "tangent only, it still bends at once: {k}");
        sk.set_spline_end(s, 0, SplineEnd::Curvature(Geo::Line(l)));
        let (t, k) = start(&sk);
        assert!((t[0] - 1.0).abs() < 1e-9 && k.abs() < 1e-9, "{t:?} {k}");
        // still through its points
        let c = spline_curve(&sk, s).unwrap();
        let end = c.point_at(c.domain().1);
        assert!((end.x - 20.0).abs() < 1e-9 && (end.y - 8.0).abs() < 1e-9);
        // an arc about (10, 10) from (10, 0) round to (20, 10), the spline on from its end:
        // going on counterclockwise (up), bending left as the arc, 1/10
        let mut sk = Sketch::new();
        let (c0, s0, e0) = (
            sk.add_point(10.0, 10.0),
            sk.add_point(10.0, 0.0),
            sk.add_point(20.0, 10.0),
        );
        let arc = sk.add_arc(c0, s0, e0);
        let (q1, q2) = (sk.add_point(22.0, 16.0), sk.add_point(18.0, 22.0));
        let s = sk.add_spline(vec![e0, q1, q2]);
        sk.set_spline_end(s, 0, SplineEnd::Curvature(Geo::Arc(arc)));
        let (t, k) = start(&sk);
        assert!(t[0].abs() < 1e-9 && (t[1] - 1.0).abs() < 1e-9, "{t:?}");
        assert!((k - 0.1).abs() < 1e-9, "{k}");
        // the comb's first tooth as long as the curvature times the scale, on the outside
        let comb = curvature_comb(&sk, s, 8, 50.0);
        let (p, tip) = comb[0];
        assert!(((tip[0] - p[0]).hypot(tip[1] - p[1]) - 5.0).abs() < 1e-6);
        assert!(tip[0] > p[0], "away from the arc's centre: {tip:?}");
        // kept when the sketch is written and read back
        let text = serde_json::to_string(&sk).unwrap();
        let back: Sketch = serde_json::from_str(&text).unwrap();
        assert_eq!(back.spline_end(s, 0), SplineEnd::Curvature(Geo::Arc(arc)));
        assert_eq!(back.spline_end(s, 1), SplineEnd::Free);
    }

    #[test]
    fn roof_op_makes_a_closed_hipped_roof_of_planes() {
        // a 20 × 10 rectangle on the XZ plane, roofed at 45°: 5 high, its faces exact planes
        let mut d = SketchData::new(SketchPlane::Xz);
        rect(&mut d.sk, 0.0, 0.0, 20.0, 10.0);
        let part = build_sketch(&d, SketchOp::Roof { angle: 45.0 }).unwrap();
        assert!(part
            .faces
            .iter()
            .all(|f| matches!(f.surface, nurbix_brep::Surface::Plane(_))));
        assert_eq!(part.faces.len(), 5);
        let mut mesh = tessellate_part(&part, &TessParams::for_part(&part)).0;
        mesh.weld(1e-9);
        assert!(mesh.is_watertight());
        let want = 0.5 * 10.0 * 5.0 * 10.0 + 10.0 * 10.0 * 5.0 / 3.0;
        assert!(
            (mesh.signed_volume().abs() - want).abs() < 1e-6,
            "{}",
            mesh.signed_volume()
        );
        // standing off the plane by 5 along its normal
        let (lo, hi) = mesh.bounds().unwrap();
        assert!(((hi - lo).y - 5.0).abs() < 1e-9, "{lo:?} {hi:?}");
    }

    #[test]
    fn sweep_op_uses_loops_as_profile_and_the_open_chain_as_path() {
        let mut d = SketchData::new(SketchPlane::Xy);
        // path: straight 12 long starting at the origin
        let (a, b) = (d.sk.add_point(0.0, 0.0), d.sk.add_point(12.0, 0.0));
        d.sk.add_line(a, b);
        // profile: 2 × 3 rectangle around the path start (x sideways, y up)
        rect(&mut d.sk, -1.0, -1.5, 1.0, 1.5);
        let part = build_sketch(
            &d,
            SketchOp::Sweep {
                twist: 0.0,
                scale: 1.0,
                rise: 0.0,
            },
        )
        .unwrap();
        let v = tessellate_part(&part, &TessParams::for_part(&part))
            .0
            .signed_volume();
        assert!((v - 72.0).abs() < 1e-6, "{v}");
        // the same sketch still works as a pipe path (closed loops are ignored)
        assert!(open_path(&d.sk).is_some());
    }

    #[test]
    fn sweep_along_a_3d_point_path_replaces_the_sketched_chain() {
        let mut d = SketchData::new(SketchPlane::Xy);
        rect(&mut d.sk, -1.0, -1.5, 1.0, 1.5);
        // a straight climb of 12 along x with 5 rising: length 13
        d.path3 = vec![[0.0, 0.0, 0.0], [6.0, 0.0, 2.5], [12.0, 0.0, 5.0]];
        let part = build_sketch(
            &d,
            SketchOp::Sweep {
                twist: 0.0,
                scale: 1.0,
                rise: 0.0,
            },
        )
        .unwrap();
        let v = tessellate_part(&part, &TessParams::for_part(&part))
            .0
            .signed_volume();
        let want = 6.0 * 13.0;
        assert!((v - want).abs() < 0.03 * want, "{v} vs {want}");
    }

    #[test]
    fn sweep_along_an_edge_path_turns_its_corners_on_mitres() {
        let mut d = SketchData::new(SketchPlane::Xy);
        rect(&mut d.sk, -1.0, -1.0, 1.0, 1.0);
        // a 3D point path is set too, but the edge path wins
        d.path3 = vec![[0.0, 0.0, 0.0], [6.0, 0.0, 2.5], [12.0, 0.0, 5.0]];
        // the outline of a 20 x 20 square 5 above the plane, sharp at every corner
        d.edge_path = vec![
            [0.0, 0.0, 5.0],
            [20.0, 0.0, 5.0],
            [20.0, 20.0, 5.0],
            [0.0, 20.0, 5.0],
            [0.0, 0.0, 5.0],
        ];
        d.edge_corners = vec![0, 1, 2, 3];
        let op = SketchOp::Sweep {
            twist: 0.0,
            scale: 1.0,
            rise: 0.0,
        };
        let part = build_sketch(&d, op).unwrap();
        let (mut m, rep) = tessellate_part(&part, &TessParams::for_part(&part));
        assert_eq!(rep.failed_faces, 0);
        // a square frame: 22 x 22 outside, 18 x 18 inside, 2 high
        let v = m.signed_volume();
        assert!((v - 320.0).abs() < 1e-6, "{v}");
        let (lo, hi) = m.vertices.iter().fold(
            (
                Vec3::new(f64::MAX, f64::MAX, f64::MAX),
                Vec3::new(f64::MIN, f64::MIN, f64::MIN),
            ),
            |(lo, hi), p| {
                (
                    Vec3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z)),
                    Vec3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z)),
                )
            },
        );
        assert!((lo - Vec3::new(-1.0, -1.0, 4.0)).length() < 1e-9, "{lo:?}");
        assert!((hi - Vec3::new(21.0, 21.0, 6.0)).length() < 1e-9, "{hi:?}");
        m.weld(1e-9);
        assert!(m.is_watertight());
    }

    #[test]
    fn helix_op_winds_the_sketch_profile_into_a_coil() {
        let mut d = SketchData::new(SketchPlane::Xy);
        rect(&mut d.sk, 5.0, 0.0, 7.0, 1.0);
        let op = SketchOp::Helix {
            pitch: 3.0,
            turns: 2.0,
        };
        let part = build_sketch(&d, op).unwrap();
        let params = TessParams {
            deflection: TessParams::for_part(&part).deflection * 0.2,
            max_angle: 0.08,
            refine: true,
        };
        let v = tessellate_part(&part, &params).0.signed_volume();
        let want = 2.0 * 6.0 * std::f64::consts::TAU * 2.0;
        assert!((v - want).abs() / want < 0.01, "{v} vs {want}");
    }

    /// A 10 × 10 square of four lines with their own corner points, `gap` apart at each
    /// corner.
    fn loose_square(gap: f64) -> Sketch {
        let mut sk = Sketch::new();
        let c = [[0.0, 0.0], [10.0, 0.0], [10.0, 10.0], [0.0, 10.0]];
        for i in 0..4 {
            let (p, q) = (c[i], c[(i + 1) % 4]);
            let a = sk.add_point(p[0] + gap, p[1]);
            let b = sk.add_point(q[0], q[1] + gap);
            sk.add_line(a, b);
        }
        sk
    }

    #[test]
    fn close_gaps_joins_ends_that_nearly_meet_and_the_square_closes() {
        let mut sk = loose_square(0.01);
        assert_eq!(profiles(&sk).0.len(), 0);
        // too small a gap joins nothing
        let mut tight = sk.clone();
        assert_eq!(close_gaps(&mut tight, 0.001), (0, 8));
        assert_eq!(close_gaps(&mut sk, 0.05), (4, 0));
        let (regions, open) = profiles(&sk);
        assert_eq!((regions.len(), open), (1, 0));
        assert!(
            (regions[0].area() - 100.0).abs() < 1e-6,
            "{}",
            regions[0].area()
        );
    }

    #[test]
    fn a_coincidence_closes_a_profile_like_a_shared_point() {
        let mut sk = loose_square(0.0);
        // the corners meet without sharing points: no profile until they are made coincident
        assert_eq!(profiles(&sk).0.len(), 0);
        for (a, b) in [(1, 2), (3, 4), (5, 6), (7, 0)] {
            sk.add_constraint(Constraint::Coincident(Pt(a), Pt(b)));
        }
        assert!(sk.solve().is_solved());
        assert_eq!(profiles(&sk).0.len(), 1);
    }

    #[test]
    fn three_point_arcs_run_through_their_middle_point() {
        assert_eq!(
            circle_through([1.0, 0.0], [0.0, 1.0], [-1.0, 0.0]).map(|(o, r)| (
                o[0].abs() < 1e-12 && o[1].abs() < 1e-12,
                (r - 1.0).abs() < 1e-12
            )),
            Some((true, true))
        );
        assert!(circle_through([0.0, 0.0], [1.0, 1.0], [2.0, 2.0]).is_none());
        for (via, start_is_a) in [([0.0, 10.0], true), ([0.0, -10.0], false)] {
            let mut sk = Sketch::new();
            let (a, b) = (sk.add_point(10.0, 0.0), sk.add_point(-10.0, 0.0));
            let arc = add_arc3(&mut sk, a, b, via).unwrap();
            let (c, st, _) = sk.arc_points(arc);
            assert_eq!(st == a, start_is_a);
            let o = sk.point(c);
            assert!(o[0].abs() < 1e-9 && o[1].abs() < 1e-9);
        }
    }

    #[test]
    fn a_tangent_arc_leaves_the_line_along_it() {
        let mut sk = Sketch::new();
        let (a, b) = (sk.add_point(0.0, 0.0), sk.add_point(10.0, 0.0));
        let l = sk.add_line(a, b);
        // turning left up to (20, 10): a quarter of radius 10 about (10, 10)
        let arc = add_tangent_arc(&mut sk, l, b, [20.0, 10.0], None).unwrap();
        assert!(sk.solve().is_solved());
        let (c, st, en) = sk.arc_points(arc);
        assert_eq!(st, b);
        let o = sk.point(c);
        assert!(
            (o[0] - 10.0).abs() < 1e-9 && (o[1] - 10.0).abs() < 1e-9,
            "{o:?}"
        );
        assert!((sk.point(en)[0] - 20.0).abs() < 1e-9);
        // turning right down to (20, -10): the arc runs from there back to the line's end
        let arc = add_tangent_arc(&mut sk, l, b, [20.0, -10.0], None).unwrap();
        let (c, st, en) = sk.arc_points(arc);
        assert_eq!(en, b);
        assert!((sk.point(c)[1] + 10.0).abs() < 1e-9 && sk.point(st)[1] < 0.0);
        // straight on: no arc
        assert!(add_tangent_arc(&mut sk, l, b, [20.0, 0.0], None).is_err());
    }

    #[test]
    fn a_line_extends_to_the_next_line_or_circle() {
        let mut sk = Sketch::new();
        let (a, b) = (sk.add_point(0.0, 0.0), sk.add_point(5.0, 0.0));
        let l = sk.add_line(a, b);
        let (p, q) = (sk.add_point(10.0, -5.0), sk.add_point(10.0, 5.0));
        sk.add_line(p, q);
        extend_line(&mut sk, l, [4.0, 0.0]).unwrap();
        assert_eq!(sk.point(b), [10.0, 0.0]);
        // the other way to a circle round (-20, 0) of radius 5
        let o = sk.add_point(-20.0, 0.0);
        sk.add_circle(o, 5.0);
        extend_line(&mut sk, l, [1.0, 0.0]).unwrap();
        assert!((sk.point(a)[0] + 15.0).abs() < 1e-9, "{:?}", sk.point(a));
        // nothing beyond
        let mut lone = Sketch::new();
        let (x, y) = (lone.add_point(0.0, 0.0), lone.add_point(1.0, 0.0));
        let only = lone.add_line(x, y);
        assert!(extend_line(&mut lone, only, [1.0, 0.0]).is_err());
    }

    #[test]
    fn lines_and_arcs_split_where_clicked() {
        let mut sk = Sketch::new();
        let (a, b) = (sk.add_point(0.0, 0.0), sk.add_point(10.0, 0.0));
        let l = sk.add_line(a, b);
        split_curve(&mut sk, SplitItem::Line(l), [4.0, 0.3]).unwrap();
        assert_eq!(sk.num_lines(), 2);
        let (_, m) = sk.line_points(l);
        assert_eq!(sk.point(m), [4.0, 0.0]);
        assert!(matches!(sk.constraints()[0], Constraint::Collinear(..)));
        assert!(sk.solve().is_solved());
        // a quarter arc split in the middle: two eighths sharing the centre
        let (c, s0, e0) = (
            sk.add_point(0.0, 20.0),
            sk.add_point(5.0, 20.0),
            sk.add_point(0.0, 25.0),
        );
        let arc = sk.add_arc(c, s0, e0);
        split_curve(&mut sk, SplitItem::Arc(arc), [4.0, 24.0]).unwrap();
        assert_eq!(sk.num_arcs(), 2);
        let (c1, _, m1) = sk.arc_points(arc);
        let (c2, m2, e2) = sk.arc_points(nurbix_solver::ArcId(1));
        assert!(c1 == c && c2 == c && m1 == m2 && e2 == e0);
        let pm = sk.point(m1);
        assert!((pm[0] - pm[1] + 20.0).abs() < 1e-9, "{pm:?}");
        assert!(split_curve(&mut sk, SplitItem::Arc(arc), [5.0, 20.01]).is_err());
    }
}
