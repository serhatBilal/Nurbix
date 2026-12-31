//! 2D geometric constraint solver.
//!
//! A [`Sketch`] owns a flat vector of unknowns (point coordinates, circle radii) and a list of
//! constraints that each contribute residual equations. [`Sketch::solve`] places what the
//! constraints pin down point by point (see `construct`), then drives the remaining residuals
//! to zero with Levenberg–Marquardt; [`Sketch::dof`] reports the remaining degrees of freedom.
#![forbid(unsafe_code)]

mod cluster;
mod construct;
mod linalg;
mod moved;

use linalg::{row_basis, solve_spd};
pub use moved::{Moving, Similar};
use std::f64::consts::PI;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Pt(pub usize);
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Line(pub usize);
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Circle(pub usize);
/// Circular arc running counter-clockwise from its start point to its end point.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct ArcId(pub usize);

/// A spline through sketch points (see [`Sketch::add_spline`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct SplineId(pub usize);
/// An ellipse (see [`Sketch::add_ellipse`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct EllipseId(pub usize);

/// A drawn entity of a sketch (what can be construction geometry).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum Geo {
    Line(Line),
    Circle(Circle),
    Arc(ArcId),
    Spline(SplineId),
    Ellipse(EllipseId),
}

#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum Constraint {
    Coincident(Pt, Pt),
    Horizontal(Pt, Pt),
    Vertical(Pt, Pt),
    /// Distance between two points.
    Distance(Pt, Pt, f64),
    HorizontalDistance(Pt, Pt, f64),
    VerticalDistance(Pt, Pt, f64),
    Fixed(Pt, [f64; 2]),
    PointOnLine(Pt, Line),
    PointOnCircle(Pt, Circle),
    Midpoint(Pt, Line),
    Parallel(Line, Line),
    Perpendicular(Line, Line),
    EqualLength(Line, Line),
    Radius(Circle, f64),
    EqualRadius(Circle, Circle),
    /// Angle from the first line's direction to the second's, in radians.
    Angle(Line, Line, f64),
    /// Line tangent to a circle.
    Tangent(Line, Circle),
    /// Points are mirror images across a line.
    Symmetric(Pt, Pt, Line),
    /// Two circles share a centre.
    Concentric(Circle, Circle),
    /// Radius of an arc.
    ArcRadius(ArcId, f64),
    /// A line ends on an end point of the arc and meets it tangentially there.
    TangentArcLine(Line, ArcId),
    /// The second line lies on the line of the first.
    Collinear(Line, Line),
    /// Two circles touch: from outside, or (`true`) one inside the other.
    TangentCircles(Circle, Circle, bool),
    /// Signed distance of a point from a line: positive to the left of the line's direction.
    PointLineDistance(Pt, Line, f64),
    /// Length of an arc (along it).
    ArcLength(ArcId, f64),
}

/// How a spline meets a line or an arc at one of its ends (see [`Sketch::set_spline_end`]):
/// the spline is made to leave the end as the curve arrives there.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum SplineEnd {
    #[default]
    Free,
    /// Tangent to the curve (G1).
    Tangent(Geo),
    /// Tangent to it and as curved (G2).
    Curvature(Geo),
}

impl SplineEnd {
    /// The curve it meets, if any.
    pub fn geo(self) -> Option<Geo> {
        match self {
            SplineEnd::Free => None,
            SplineEnd::Tangent(g) | SplineEnd::Curvature(g) => Some(g),
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub enum Status {
    Solved,
    /// Constraints conflict or cannot be reached; `residual` is the largest remaining error.
    Failed {
        residual: f64,
    },
}

impl Status {
    pub fn is_solved(&self) -> bool {
        matches!(self, Status::Solved)
    }
}

#[derive(Clone, Debug, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Sketch {
    x: Vec<f64>,
    points: Vec<[usize; 2]>,
    lines: Vec<(Pt, Pt)>,
    circles: Vec<(Pt, usize)>,
    #[cfg_attr(feature = "serde", serde(default))]
    arcs: Vec<(Pt, Pt, Pt)>,
    constraints: Vec<Constraint>,
    /// Construction lines, circles and arcs, by index (an entry missing is not one): drawn
    /// and constrained like the rest, left out of profiles and paths.
    #[cfg_attr(feature = "serde", serde(default))]
    construction: [Vec<bool>; 3],
    /// Splines: the points they pass through, in order.
    #[cfg_attr(feature = "serde", serde(default))]
    splines: Vec<Vec<Pt>>,
    /// Ellipses: centre, the end of the major semi-axis, and the minor semi-axis' variable.
    #[cfg_attr(feature = "serde", serde(default))]
    ellipses: Vec<(Pt, Pt, usize)>,
    /// Construction splines and ellipses, as `construction` for the others.
    #[cfg_attr(feature = "serde", serde(default))]
    construction_more: [Vec<bool>; 2],
    /// The expression driving each dimension (by constraint; an entry missing is none).
    #[cfg_attr(feature = "serde", serde(default))]
    exprs: Vec<Option<String>>,
    /// Reference (driven) dimensions, by constraint (an entry missing is a driving one): left
    /// out of solving, their values measured from the geometry after it.
    #[cfg_attr(feature = "serde", serde(default))]
    reference: Vec<bool>,
    /// How each spline meets the curve at its start and its end (an entry missing is free).
    #[cfg_attr(feature = "serde", serde(default))]
    spline_ends: Vec<[SplineEnd; 2]>,
}

const TOL: f64 = 1e-9;

impl Sketch {
    pub fn new() -> Self {
        Self::default()
    }

    fn var(&mut self, v: f64) -> usize {
        self.x.push(v);
        self.x.len() - 1
    }

    pub fn add_point(&mut self, x: f64, y: f64) -> Pt {
        let (ix, iy) = (self.var(x), self.var(y));
        self.points.push([ix, iy]);
        Pt(self.points.len() - 1)
    }

    fn flags(&self, g: Geo) -> (&Vec<bool>, usize) {
        match g {
            Geo::Line(l) => (&self.construction[0], l.0),
            Geo::Circle(c) => (&self.construction[1], c.0),
            Geo::Arc(a) => (&self.construction[2], a.0),
            Geo::Spline(s) => (&self.construction_more[0], s.0),
            Geo::Ellipse(e) => (&self.construction_more[1], e.0),
        }
    }

    /// Whether `g` is construction geometry.
    pub fn is_construction(&self, g: Geo) -> bool {
        let (v, i) = self.flags(g);
        v.get(i).copied().unwrap_or(false)
    }

    /// Makes `g` construction geometry (or not).
    pub fn set_construction(&mut self, g: Geo, on: bool) {
        let (v, i) = match g {
            Geo::Line(l) => (&mut self.construction[0], l.0),
            Geo::Circle(c) => (&mut self.construction[1], c.0),
            Geo::Arc(a) => (&mut self.construction[2], a.0),
            Geo::Spline(s) => (&mut self.construction_more[0], s.0),
            Geo::Ellipse(e) => (&mut self.construction_more[1], e.0),
        };
        if v.len() <= i {
            if !on {
                return;
            }
            v.resize(i + 1, false);
        }
        v[i] = on;
    }

    pub fn add_line(&mut self, a: Pt, b: Pt) -> Line {
        self.lines.push((a, b));
        Line(self.lines.len() - 1)
    }

    /// Re-attach a line to different end points.
    pub fn set_line(&mut self, l: Line, a: Pt, b: Pt) {
        self.lines[l.0] = (a, b);
    }

    pub fn add_circle(&mut self, center: Pt, radius: f64) -> Circle {
        let r = self.var(radius);
        self.circles.push((center, r));
        Circle(self.circles.len() - 1)
    }

    /// Arc around `center` from `start` counter-clockwise to `end`; both end points are kept
    /// at the same distance from the centre automatically.
    pub fn add_arc(&mut self, center: Pt, start: Pt, end: Pt) -> ArcId {
        self.arcs.push((center, start, end));
        ArcId(self.arcs.len() - 1)
    }

    /// Gives arc `a` new centre, start and end points.
    pub fn set_arc(&mut self, a: ArcId, center: Pt, start: Pt, end: Pt) {
        self.arcs[a.0] = (center, start, end);
    }

    pub fn arc_points(&self, a: ArcId) -> (Pt, Pt, Pt) {
        self.arcs[a.0]
    }

    pub fn arc_radius(&self, a: ArcId) -> f64 {
        let (c, s, _) = self.arcs[a.0];
        let (c, s) = (self.point(c), self.point(s));
        (s[0] - c[0]).hypot(s[1] - c[1])
    }

    pub fn num_arcs(&self) -> usize {
        self.arcs.len()
    }

    pub fn add_constraint(&mut self, c: Constraint) -> usize {
        self.constraints.push(c);
        self.constraints.len() - 1
    }

    pub fn remove_constraint(&mut self, i: usize) {
        self.constraints.remove(i);
        if i < self.exprs.len() {
            self.exprs.remove(i);
        }
        if i < self.reference.len() {
            self.reference.remove(i);
        }
    }

    /// Whether constraint `i` is a dimension (a value: distance, radius, angle, length).
    pub fn is_dimension(&self, i: usize) -> bool {
        matches!(
            self.constraints.get(i),
            Some(
                Constraint::Distance(..)
                    | Constraint::HorizontalDistance(..)
                    | Constraint::VerticalDistance(..)
                    | Constraint::Radius(..)
                    | Constraint::ArcRadius(..)
                    | Constraint::Angle(..)
                    | Constraint::PointLineDistance(..)
                    | Constraint::ArcLength(..)
            )
        )
    }

    /// Whether dimension `i` is a reference (driven by the geometry, not driving it).
    pub fn is_reference(&self, i: usize) -> bool {
        self.reference.get(i).copied().unwrap_or(false)
    }

    /// Makes dimension `i` a reference (measured, left out of solving) or a driving one again
    /// (holding the value it last measured, so nothing moves). Only dimensions can be
    /// references; false otherwise. A reference follows no expression.
    pub fn set_reference(&mut self, i: usize, on: bool) -> bool {
        if !self.is_dimension(i) {
            return false;
        }
        if self.reference.len() <= i {
            self.reference.resize(i + 1, false);
        }
        self.reference[i] = on;
        if on {
            self.set_expr(i, None);
            self.measure_references();
        }
        true
    }

    /// The sketch with only its driving constraints, and the index each of them has here;
    /// `None` when every constraint drives.
    fn driving(&self) -> Option<(Sketch, Vec<usize>)> {
        if !self.reference.iter().any(|r| *r) {
            return None;
        }
        let mut d = self.clone();
        let keep: Vec<usize> = (0..self.constraints.len())
            .filter(|&i| !self.is_reference(i))
            .collect();
        d.constraints = keep.iter().map(|&i| self.constraints[i]).collect();
        d.exprs = keep
            .iter()
            .map(|&i| self.exprs.get(i).cloned().flatten())
            .collect();
        d.reference.clear();
        Some((d, keep))
    }

    /// Each reference dimension's value measured from the geometry.
    fn measure_references(&mut self) {
        for i in 0..self.constraints.len() {
            if !self.is_reference(i) {
                continue;
            }
            let x = &self.x;
            let pt = |p: Pt| {
                let [ix, iy] = self.points[p.0];
                (x[ix], x[iy])
            };
            let dir = |l: Line| {
                let (a, b) = self.lines[l.0];
                let (pa, pb) = (pt(a), pt(b));
                (pa, (pb.0 - pa.0, pb.1 - pa.1))
            };
            let c = match self.constraints[i] {
                Constraint::Distance(a, b, _) => {
                    let (p, q) = (pt(a), pt(b));
                    Constraint::Distance(a, b, (q.0 - p.0).hypot(q.1 - p.1))
                }
                Constraint::HorizontalDistance(a, b, _) => {
                    Constraint::HorizontalDistance(a, b, pt(b).0 - pt(a).0)
                }
                Constraint::VerticalDistance(a, b, _) => {
                    Constraint::VerticalDistance(a, b, pt(b).1 - pt(a).1)
                }
                Constraint::Radius(c, _) => Constraint::Radius(c, x[self.circles[c.0].1]),
                Constraint::ArcRadius(a, _) => {
                    let (c, st, _) = self.arcs[a.0];
                    let (o, p) = (pt(c), pt(st));
                    Constraint::ArcRadius(a, (p.0 - o.0).hypot(p.1 - o.1))
                }
                Constraint::Angle(l1, l2, _) => {
                    let ((_, d1), (_, d2)) = (dir(l1), dir(l2));
                    let th = (d1.0 * d2.1 - d1.1 * d2.0).atan2(d1.0 * d2.0 + d1.1 * d2.1);
                    Constraint::Angle(l1, l2, th)
                }
                Constraint::PointLineDistance(p, l, _) => {
                    let (a, d) = dir(l);
                    let q = pt(p);
                    let len = d.0.hypot(d.1).max(1e-12);
                    Constraint::PointLineDistance(
                        p,
                        l,
                        (d.0 * (q.1 - a.1) - d.1 * (q.0 - a.0)) / len,
                    )
                }
                Constraint::ArcLength(a, _) => {
                    let (c, st, en) = self.arcs[a.0];
                    let (o, p, q) = (pt(c), pt(st), pt(en));
                    let (u, v) = ((p.0 - o.0, p.1 - o.1), (q.0 - o.0, q.1 - o.1));
                    let sweep = (v.1.atan2(v.0) - u.1.atan2(u.0)).rem_euclid(2.0 * PI);
                    Constraint::ArcLength(a, u.0.hypot(u.1) * sweep)
                }
                other => other,
            };
            self.constraints[i] = c;
        }
    }

    /// The expression driving dimension `i`, if any.
    pub fn expr(&self, i: usize) -> Option<&str> {
        self.exprs.get(i).and_then(|e| e.as_deref())
    }

    /// Drives dimension `i` by an expression (or not, with `None`).
    pub fn set_expr(&mut self, i: usize, e: Option<String>) {
        if self.exprs.len() <= i {
            if e.is_none() {
                return;
            }
            self.exprs.resize(i + 1, None);
        }
        self.exprs[i] = e;
    }

    /// Sets the value of dimension `i` (a distance, radius, or an angle in degrees); whether it
    /// is one.
    pub fn set_value(&mut self, i: usize, v: f64) -> bool {
        if self.is_reference(i) {
            return false;
        }
        use Constraint as K;
        let Some(c) = self.constraints.get_mut(i) else {
            return false;
        };
        match c {
            K::Distance(_, _, d)
            | K::HorizontalDistance(_, _, d)
            | K::VerticalDistance(_, _, d) => *d = v,
            K::Radius(_, r) | K::ArcRadius(_, r) => *r = v,
            K::Angle(_, _, t) => *t = v.to_radians(),
            K::ArcLength(_, l) => *l = v,
            // the distance from a line keeps its side
            K::PointLineDistance(_, _, d) => *d = if *d < 0.0 { -v.abs() } else { v.abs() },
            _ => return false,
        }
        true
    }

    pub fn set_constraint(&mut self, i: usize, c: Constraint) {
        self.constraints[i] = c;
    }

    pub fn constraints(&self) -> &[Constraint] {
        &self.constraints
    }

    pub fn point(&self, p: Pt) -> [f64; 2] {
        let [ix, iy] = self.points[p.0];
        [self.x[ix], self.x[iy]]
    }

    pub fn set_point(&mut self, p: Pt, v: [f64; 2]) {
        let [ix, iy] = self.points[p.0];
        self.x[ix] = v[0];
        self.x[iy] = v[1];
    }

    /// The whole drawing `k` times as large about the origin, the dimension `i` with it, so
    /// that a sketch drawn by eye keeps its proportions when it gets its first size. Not when
    /// another length or a place away from the origin is given already: `false`, and nothing
    /// changes.
    pub fn scale_with(&mut self, i: usize, k: f64) -> bool {
        use Constraint as K;
        let given = |j: usize, c: &K| match c {
            K::Fixed(_, p) => p[0] != 0.0 || p[1] != 0.0,
            K::Distance(..)
            | K::HorizontalDistance(..)
            | K::VerticalDistance(..)
            | K::Radius(..)
            | K::ArcRadius(..)
            | K::ArcLength(..)
            | K::PointLineDistance(..) => j != i && !self.is_reference(j),
            _ => false,
        };
        let length = match self.constraints.get(i) {
            Some(
                K::Distance(_, _, v)
                | K::HorizontalDistance(_, _, v)
                | K::VerticalDistance(_, _, v)
                | K::Radius(_, v)
                | K::ArcRadius(_, v)
                | K::ArcLength(_, v)
                | K::PointLineDistance(_, _, v),
            ) => *v,
            _ => return false,
        };
        let fits = k.is_finite() && k > 0.0 && !self.is_reference(i);
        if !fits || (self.constraints.iter().enumerate()).any(|(j, c)| given(j, c)) {
            return false;
        }
        self.x.iter_mut().for_each(|x| *x *= k);
        self.set_value(i, length * k)
    }

    pub fn radius(&self, c: Circle) -> f64 {
        self.x[self.circles[c.0].1]
    }

    pub fn center(&self, c: Circle) -> Pt {
        self.circles[c.0].0
    }

    pub fn line_points(&self, l: Line) -> (Pt, Pt) {
        self.lines[l.0]
    }

    pub fn num_points(&self) -> usize {
        self.points.len()
    }
    pub fn num_lines(&self) -> usize {
        self.lines.len()
    }
    pub fn num_circles(&self) -> usize {
        self.circles.len()
    }

    /// A spline through `points` (two or more), in order: a cubic (fewer points, lower degree)
    /// interpolating them; the points are ordinary sketch points.
    pub fn add_spline(&mut self, points: Vec<Pt>) -> SplineId {
        self.splines.push(points);
        SplineId(self.splines.len() - 1)
    }

    /// How spline `s` meets the curve at its start (`end` 0) or its end (1).
    pub fn spline_end(&self, s: SplineId, end: usize) -> SplineEnd {
        self.spline_ends
            .get(s.0)
            .map_or(SplineEnd::Free, |e| e[end.min(1)])
    }

    /// Make spline `s` meet a line or an arc at its start (`end` 0) or end (1) tangentially,
    /// or with the same curvature too; the curve's end and the spline's should be one point
    /// (a coincidence keeps them so). Only lines and arcs are taken.
    pub fn set_spline_end(&mut self, s: SplineId, end: usize, cond: SplineEnd) {
        if !matches!(cond.geo(), None | Some(Geo::Line(_)) | Some(Geo::Arc(_))) {
            return;
        }
        if self.spline_ends.len() <= s.0 {
            self.spline_ends.resize(s.0 + 1, [SplineEnd::Free; 2]);
        }
        self.spline_ends[s.0][end.min(1)] = cond;
    }

    pub fn spline_points(&self, s: SplineId) -> &[Pt] {
        &self.splines[s.0]
    }

    pub fn num_splines(&self) -> usize {
        self.splines.len()
    }

    /// An ellipse about `center` whose major semi-axis runs to `major`, its minor semi-axis
    /// `minor` long.
    pub fn add_ellipse(&mut self, center: Pt, major: Pt, minor: f64) -> EllipseId {
        let m = self.var(minor);
        self.ellipses.push((center, major, m));
        EllipseId(self.ellipses.len() - 1)
    }

    /// Centre, the end of the major semi-axis and the minor semi-axis' length.
    pub fn ellipse(&self, e: EllipseId) -> (Pt, Pt, f64) {
        let (c, m, b) = self.ellipses[e.0];
        (c, m, self.x[b])
    }

    pub fn num_ellipses(&self) -> usize {
        self.ellipses.len()
    }

    // ----- residuals -----
    fn residuals(&self, x: &[f64]) -> Vec<f64> {
        self.residuals_owned(x, None)
    }

    /// The residuals, and with `owners` the constraint each comes from (`None` for an arc's
    /// own equation: its two radii equal).
    fn residuals_owned(&self, x: &[f64], mut owners: Option<&mut Vec<Option<usize>>>) -> Vec<f64> {
        let pt = |p: Pt| {
            let [ix, iy] = self.points[p.0];
            (x[ix], x[iy])
        };
        let dir = |l: Line| {
            let (a, b) = self.lines[l.0];
            let (pa, pb) = (pt(a), pt(b));
            (pa, (pb.0 - pa.0, pb.1 - pa.1))
        };
        let len = |d: (f64, f64)| d.0.hypot(d.1).max(1e-12);
        let cross = |u: (f64, f64), v: (f64, f64)| u.0 * v.1 - u.1 * v.0;
        let dot = |u: (f64, f64), v: (f64, f64)| u.0 * v.0 + u.1 * v.1;
        let mut r = Vec::with_capacity(self.constraints.len() * 2);
        for (ci, c) in self.constraints.iter().enumerate() {
            let before = r.len();
            match *c {
                Constraint::Coincident(a, b) => {
                    let (p, q) = (pt(a), pt(b));
                    r.extend([p.0 - q.0, p.1 - q.1]);
                }
                Constraint::Horizontal(a, b) => r.push(pt(a).1 - pt(b).1),
                Constraint::Vertical(a, b) => r.push(pt(a).0 - pt(b).0),
                Constraint::Distance(a, b, d) => {
                    let (p, q) = (pt(a), pt(b));
                    r.push((q.0 - p.0).hypot(q.1 - p.1) - d);
                }
                Constraint::HorizontalDistance(a, b, d) => r.push(pt(b).0 - pt(a).0 - d),
                Constraint::VerticalDistance(a, b, d) => r.push(pt(b).1 - pt(a).1 - d),
                Constraint::Fixed(a, t) => {
                    let p = pt(a);
                    r.extend([p.0 - t[0], p.1 - t[1]]);
                }
                Constraint::PointOnLine(p, l) => {
                    let (a, d) = dir(l);
                    let q = pt(p);
                    r.push(cross(d, (q.0 - a.0, q.1 - a.1)) / len(d));
                }
                Constraint::PointOnCircle(p, c) => {
                    let (ctr, rv) = self.circles[c.0];
                    let (q, o) = (pt(p), pt(ctr));
                    r.push((q.0 - o.0).hypot(q.1 - o.1) - x[rv]);
                }
                Constraint::Midpoint(p, l) => {
                    let (a, d) = dir(l);
                    let q = pt(p);
                    r.extend([q.0 - (a.0 + 0.5 * d.0), q.1 - (a.1 + 0.5 * d.1)]);
                }
                Constraint::Parallel(l1, l2) => {
                    let ((_, d1), (_, d2)) = (dir(l1), dir(l2));
                    r.push(cross(d1, d2) / (len(d1) * len(d2)));
                }
                Constraint::Perpendicular(l1, l2) => {
                    let ((_, d1), (_, d2)) = (dir(l1), dir(l2));
                    r.push(dot(d1, d2) / (len(d1) * len(d2)));
                }
                Constraint::EqualLength(l1, l2) => {
                    let ((_, d1), (_, d2)) = (dir(l1), dir(l2));
                    r.push(len(d1) - len(d2));
                }
                Constraint::Radius(c, v) => r.push(x[self.circles[c.0].1] - v),
                Constraint::EqualRadius(c1, c2) => {
                    r.push(x[self.circles[c1.0].1] - x[self.circles[c2.0].1])
                }
                Constraint::Angle(l1, l2, th) => {
                    let ((_, d1), (_, d2)) = (dir(l1), dir(l2));
                    let mut e = cross(d1, d2).atan2(dot(d1, d2)) - th;
                    e = (e + PI).rem_euclid(2.0 * PI) - PI;
                    r.push(e);
                }
                Constraint::Tangent(l, c) => {
                    let (ctr, rv) = self.circles[c.0];
                    let (a, d) = dir(l);
                    let o = pt(ctr);
                    let dist = cross(d, (o.0 - a.0, o.1 - a.1)) / len(d);
                    r.push(dist * dist - x[rv] * x[rv]);
                }
                Constraint::Symmetric(p, q, l) => {
                    let (a, d) = dir(l);
                    let (pp, qq) = (pt(p), pt(q));
                    let mid = ((pp.0 + qq.0) / 2.0 - a.0, (pp.1 + qq.1) / 2.0 - a.1);
                    r.push(cross(d, mid) / len(d));
                    r.push(dot(d, (qq.0 - pp.0, qq.1 - pp.1)) / len(d));
                }
                Constraint::ArcRadius(a, v) => {
                    let (c, st, _) = self.arcs[a.0];
                    let (o, p) = (pt(c), pt(st));
                    r.push((p.0 - o.0).hypot(p.1 - o.1) - v);
                }
                Constraint::TangentArcLine(l, a) => {
                    let (c, st, en) = self.arcs[a.0];
                    let (la, lb) = self.lines[l.0];
                    let shared = [st, en].into_iter().find(|p| *p == la || *p == lb);
                    match shared {
                        Some(p) => {
                            let (_, d) = dir(l);
                            let (q, o) = (pt(p), pt(c));
                            let rad = (q.0 - o.0, q.1 - o.1);
                            r.push(dot(d, rad) / (len(d) * len(rad)));
                        }
                        None => r.push(0.0),
                    }
                }
                Constraint::Concentric(c1, c2) => {
                    let (a, b) = (pt(self.circles[c1.0].0), pt(self.circles[c2.0].0));
                    r.extend([a.0 - b.0, a.1 - b.1]);
                }
                Constraint::Collinear(l1, l2) => {
                    let (a, d) = dir(l1);
                    let (p, q) = self.lines[l2.0];
                    for e in [pt(p), pt(q)] {
                        r.push(cross(d, (e.0 - a.0, e.1 - a.1)) / len(d));
                    }
                }
                Constraint::TangentCircles(c1, c2, inner) => {
                    let ((o1, r1), (o2, r2)) = (self.circles[c1.0], self.circles[c2.0]);
                    let (p, q) = (pt(o1), pt(o2));
                    let gap = if inner {
                        (x[r1] - x[r2]).abs()
                    } else {
                        x[r1] + x[r2]
                    };
                    r.push((q.0 - p.0).hypot(q.1 - p.1) - gap);
                }
                Constraint::PointLineDistance(p, l, d) => {
                    let (a, dl) = dir(l);
                    let q = pt(p);
                    r.push(cross(dl, (q.0 - a.0, q.1 - a.1)) / len(dl) - d);
                }
                Constraint::ArcLength(a, l) => {
                    let (c, st, en) = self.arcs[a.0];
                    let (o, p, q) = (pt(c), pt(st), pt(en));
                    let (u, v) = ((p.0 - o.0, p.1 - o.1), (q.0 - o.0, q.1 - o.1));
                    let sweep = (v.1.atan2(v.0) - u.1.atan2(u.0)).rem_euclid(2.0 * PI);
                    r.push(len(u) * sweep - l);
                }
            }
            if let Some(o) = owners.as_deref_mut() {
                o.extend(std::iter::repeat_n(Some(ci), r.len() - before));
            }
        }
        for &(c, st, en) in &self.arcs {
            let (o, p, q) = (pt(c), pt(st), pt(en));
            r.push((p.0 - o.0).hypot(p.1 - o.1) - (q.0 - o.0).hypot(q.1 - o.1));
            if let Some(o) = owners.as_deref_mut() {
                o.push(None);
            }
        }
        r
    }

    fn jacobian(&self, x: &[f64]) -> Vec<Vec<f64>> {
        let all: Vec<usize> = (0..x.len()).collect();
        self.jacobian_of(x, &all)
    }

    /// The Jacobian's columns of the unknowns `free`.
    fn jacobian_of(&self, x: &[f64], free: &[usize]) -> Vec<Vec<f64>> {
        let m = self.residuals(x).len();
        let n = free.len();
        let mut j = vec![vec![0.0; n]; m];
        let mut xp = x.to_vec();
        for (col, &k) in free.iter().enumerate() {
            let h = 1e-7 * x[k].abs().max(1.0);
            xp[k] = x[k] + h;
            let rp = self.residuals(&xp);
            xp[k] = x[k] - h;
            let rm = self.residuals(&xp);
            xp[k] = x[k];
            for i in 0..m {
                j[i][col] = (rp[i] - rm[i]) / (2.0 * h);
            }
        }
        j
    }

    /// Adjust all unknowns so every constraint holds: what the constraints pin down point by
    /// point is placed first, on the branch it was on (see `construct`), and held while the
    /// rest is solved from where it stands. On failure the sketch is left at the best point
    /// found from where it was.
    pub fn solve(&mut self) -> Status {
        if let Some((mut d, _)) = self.driving() {
            let st = d.solve_all();
            self.x = d.x;
            self.measure_references();
            return st;
        }
        self.solve_all()
    }

    /// [`Sketch::solve`] with every constraint driving.
    fn solve_all(&mut self) -> Status {
        if self.residuals(&self.x).is_empty() {
            return Status::Solved;
        }
        let n = self.x.len();
        let all: Vec<usize> = (0..n).collect();
        let seed = construct::seed(self);
        let free: Vec<usize> = (0..n).filter(|&i| !seed.held[i]).collect();
        if free.len() < n || seed.x != self.x {
            let (x, st) = self.lm(seed.x.clone(), &free);
            if st.is_solved() {
                self.x = x;
                return st;
            }
            if free.len() < n {
                let (x, st) = self.lm(seed.x, &all);
                if st.is_solved() {
                    self.x = x;
                    return st;
                }
            }
        }
        let (x, st) = self.lm(self.x.clone(), &all);
        self.x = x;
        st
    }

    /// Levenberg–Marquardt from `x` moving only the unknowns `free`: where it ended and how.
    fn lm(&self, mut x: Vec<f64>, free: &[usize]) -> (Vec<f64>, Status) {
        let n = free.len();
        let mut r = self.residuals(&x);
        let mut cost: f64 = r.iter().map(|v| v * v).sum();
        let mut lambda = 1e-3;
        for _ in 0..200 {
            if r.iter().all(|v| v.abs() < TOL) {
                break;
            }
            if n == 0 {
                break;
            }
            let j = self.jacobian_of(&x, free);
            let mut jtj = vec![vec![0.0; n]; n];
            let mut g = vec![0.0; n];
            for (row, ri) in j.iter().zip(&r) {
                for a in 0..n {
                    if row[a] != 0.0 {
                        g[a] -= row[a] * ri;
                        for b in 0..n {
                            jtj[a][b] += row[a] * row[b];
                        }
                    }
                }
            }
            let mut improved = false;
            for _ in 0..12 {
                let mut a = jtj.clone();
                for (k, row) in a.iter_mut().enumerate() {
                    row[k] += lambda * (1.0 + jtj[k][k]);
                }
                if let Some(step) = solve_spd(a, g.clone()) {
                    let mut cand = x.clone();
                    for (k, &v) in free.iter().enumerate() {
                        cand[v] += step[k];
                    }
                    let rc = self.residuals(&cand);
                    let cc: f64 = rc.iter().map(|v| v * v).sum();
                    if cc.is_finite() && cc < cost {
                        x = cand;
                        r = rc;
                        cost = cc;
                        lambda = (lambda * 0.3).max(1e-12);
                        improved = true;
                        break;
                    }
                }
                lambda *= 10.0;
            }
            if !improved {
                break;
            }
        }
        let res = r.iter().fold(0.0f64, |m, v| m.max(v.abs()));
        let st = if res < 1e-7 {
            Status::Solved
        } else {
            Status::Failed { residual: res }
        };
        (x, st)
    }

    /// Move point `p` towards `target` while keeping every constraint satisfied.
    /// Returns the status; on failure the previous geometry is restored.
    pub fn drag(&mut self, p: Pt, target: [f64; 2]) -> Status {
        let saved = self.x.clone();
        self.constraints.push(Constraint::Fixed(p, target));
        let status = self.solve();
        self.constraints.pop();
        if !status.is_solved() {
            self.x = saved;
        }
        status
    }

    /// `(degrees of freedom, redundant equations)` at the current configuration.
    pub fn dof(&self) -> (usize, usize) {
        if let Some((d, _)) = self.driving() {
            return d.dof();
        }
        let j = self.jacobian(&self.x);
        let order: Vec<usize> = (0..j.len()).collect();
        let rk = row_basis(&j, &order, DEPENDENT).kept.len();
        (self.x.len() - rk, j.len().saturating_sub(rk))
    }

    /// What holds the sketch back or leaves it loose, at its current configuration (solve
    /// first): the constraints that are redundant (removed, nothing changes) and those that
    /// conflict (removed, the rest solves, and they do not hold there), the groups of
    /// constraints that depend on one another, those that do not hold, and the points and
    /// circles left free to move.
    ///
    /// The method is FreeCAD's sketcher solver's (planegcs `identifyConflictingRedundant
    /// Constraints`), written anew here: the Jacobian's rows, scaled to unit length, are
    /// taken in order (an arc's own equations first, then the constraints oldest first), and
    /// each row that depends on those before it makes a group with the rows it is a
    /// combination of. From each group one constraint is set aside: the one in the most
    /// groups, then the one of fewest equations, then the newest. The rest is solved from
    /// where it stands; a constraint set aside that holds there is redundant, one that does
    /// not conflicts. A parameter is fixed when its own direction lies in the rows' span (no
    /// motion the constraints allow moves it).
    pub fn diagnose(&self) -> Diagnosis {
        if let Some((d, keep)) = self.driving() {
            // the driving sketch's findings, by this sketch's constraints
            let mut g = d.diagnose();
            let back = |v: &mut Vec<usize>| v.iter_mut().for_each(|i| *i = keep[*i]);
            back(&mut g.redundant);
            back(&mut g.conflicting);
            back(&mut g.unsatisfied);
            g.groups.iter_mut().for_each(back);
            return g;
        }
        let mut owners = Vec::new();
        let r = self.residuals_owned(&self.x, Some(&mut owners));
        let j = self.jacobian(&self.x);
        // an arc's own equations first, then the constraints in the order they were added
        let mut order: Vec<usize> = (0..j.len()).filter(|&i| owners[i].is_none()).collect();
        order.extend((0..j.len()).filter(|&i| owners[i].is_some()));
        let basis = row_basis(&j, &order, DEPENDENT);
        let rows_of = |c: usize| owners.iter().filter(|o| **o == Some(c)).count();

        // groups of constraints depending on one another, by rows
        let row_groups: Vec<Vec<usize>> = basis
            .dependent
            .iter()
            .map(|(i, terms)| {
                let mut g: Vec<usize> = terms.iter().map(|t| t.0).collect();
                g.push(*i);
                g
            })
            .collect();
        let mut groups: Vec<Vec<usize>> = row_groups
            .iter()
            .map(|g| {
                let mut cs: Vec<usize> = g.iter().filter_map(|&i| owners[i]).collect();
                cs.sort_unstable();
                cs.dedup();
                cs
            })
            .filter(|g| !g.is_empty())
            .collect();
        groups.sort();
        groups.dedup();

        // constraints set aside until no row depends on the others: in each pass one from
        // every group not met yet, the one in the most groups first, then the one of fewest
        // equations, then the newest (FreeCAD's choice); then the rows left are looked at
        // again, since one set aside can meet several groups and still leave equations too
        // many
        let mut aside: Vec<usize> = Vec::new();
        let mut now = row_groups.clone();
        while !now.is_empty() {
            let mut met = vec![false; now.len()];
            let before = aside.len();
            loop {
                let mut count: std::collections::BTreeMap<usize, usize> = Default::default();
                for (g, rows) in now.iter().enumerate() {
                    if met[g] {
                        continue;
                    }
                    let mut cs: Vec<usize> = rows.iter().filter_map(|&i| owners[i]).collect();
                    cs.sort_unstable();
                    cs.dedup();
                    for c in cs {
                        *count.entry(c).or_default() += 1;
                    }
                }
                let Some((&pick, _)) = count.iter().max_by(|a, b| {
                    a.1.cmp(b.1)
                        .then(rows_of(*b.0).cmp(&rows_of(*a.0)))
                        .then(a.0.cmp(b.0))
                }) else {
                    break;
                };
                aside.push(pick);
                for (g, rows) in now.iter().enumerate() {
                    if rows.iter().any(|&i| owners[i] == Some(pick)) {
                        met[g] = true;
                    }
                }
            }
            if aside.len() == before {
                // only an arc's own equations left depending on one another
                break;
            }
            let left: Vec<usize> = order
                .iter()
                .copied()
                .filter(|&i| owners[i].is_none_or(|c| !aside.contains(&c)))
                .collect();
            now = row_basis(&j, &left, DEPENDENT)
                .dependent
                .into_iter()
                .map(|(i, terms)| {
                    let mut g: Vec<usize> = terms.iter().map(|t| t.0).collect();
                    g.push(i);
                    g
                })
                .collect();
        }
        aside.sort_unstable();

        // the rest solved from here: what was set aside and holds there is redundant
        let (mut redundant, mut conflicting) = (Vec::new(), Vec::new());
        if !aside.is_empty() {
            let mut rest = self.clone();
            for &c in aside.iter().rev() {
                rest.remove_constraint(c);
            }
            let solved = rest.lm(self.x.clone(), &(0..self.x.len()).collect::<Vec<_>>());
            let x = if solved.1.is_solved() {
                solved.0
            } else {
                self.x.clone()
            };
            let mut own = Vec::new();
            let rx = self.residuals_owned(&x, Some(&mut own));
            for &c in &aside {
                let worst = rx
                    .iter()
                    .zip(&own)
                    .filter(|(_, o)| **o == Some(c))
                    .fold(0.0f64, |m, (v, _)| m.max(v.abs()));
                if solved.1.is_solved() && worst < 1e-7 {
                    redundant.push(c);
                } else {
                    conflicting.push(c);
                }
            }
        }

        let mut unsatisfied: Vec<usize> = r
            .iter()
            .zip(&owners)
            .filter(|(v, o)| v.abs() >= 1e-7 && o.is_some())
            .filter_map(|(_, o)| *o)
            .collect();
        unsatisfied.dedup();

        // a parameter is fixed when its direction lies in the span of the rows
        let free = |k: usize| basis.q.iter().map(|q| q[k] * q[k]).sum::<f64>() < 1.0 - 1e-7;
        let free_points = (0..self.points.len())
            .filter(|&p| self.points[p].iter().any(|&k| free(k)))
            .map(Pt)
            .collect();
        let free_radii = (0..self.circles.len())
            .filter(|&c| free(self.circles[c].1))
            .map(Circle)
            .collect();
        let free_ellipses = (0..self.ellipses.len())
            .filter(|&e| {
                let (c, m, b) = self.ellipses[e];
                free(b)
                    || [c, m]
                        .iter()
                        .any(|p| self.points[p.0].iter().any(|&k| free(k)))
            })
            .map(EllipseId)
            .collect();
        Diagnosis {
            dof: self.x.len() - basis.kept.len(),
            free_ellipses,
            redundant,
            conflicting,
            groups,
            unsatisfied,
            free_points,
            free_radii,
        }
    }
}

/// A row of the Jacobian is taken to depend on the rows before it when what is left of it off
/// their span is shorter than this, of its unit length (the Jacobian is found by central
/// differences, good to about 1e-9).
const DEPENDENT: f64 = 1e-7;

/// See [`Sketch::diagnose`]. Constraints by their index in [`Sketch::constraints`].
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Diagnosis {
    pub dof: usize,
    /// Set aside, the rest solves and these still hold: they add nothing.
    pub redundant: Vec<usize>,
    /// Set aside, the rest solves and these do not hold there (or it does not solve).
    pub conflicting: Vec<usize>,
    /// Constraints that depend on one another, a group per dependent equation.
    pub groups: Vec<Vec<usize>>,
    /// Constraints that do not hold where the sketch stands.
    pub unsatisfied: Vec<usize>,
    /// Points the constraints still let move.
    pub free_points: Vec<Pt>,
    /// Circles whose radius the constraints still let change.
    pub free_radii: Vec<Circle>,
    /// Ellipses the constraints still let move or change (their centre, axis or minor
    /// semi-axis).
    pub free_ellipses: Vec<EllipseId>,
}

#[cfg(test)]
mod tests;
