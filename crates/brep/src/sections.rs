//! Lofts: a solid through flat sections one after another, of any shapes. The corners of the
//! section with the most of them are led to corners of the others where these have one (each
//! to the one it lies nearest to), and to points between them where not: a square goes into a
//! circle by four faces. Holes go into holes.
//!
//! Between two sections the sides are ruled (planes, cylinders and cones where they are
//! that); through several they run smoothly, or from each to the next (ruled), and they may
//! leave the first section and arrive at the last square to it.

mod along;
mod beside;
mod guided;

pub use along::{sweep_along, Along, AlongError, Hold, Shape};
pub use beside::Wall;
pub use guided::Guide;

use crate::geom::{Curve, Frame, Surface};
use crate::loft::{co, oriented, seg_edge};
use crate::profile::{Profile, ProfileError};
use crate::topo::{Edge, Face, Loop, Part};
use nurbix_nurbs::construct::{skin_through, Way};
use nurbix_nurbs::{NurbsCurve, NurbsSurface, Vec3};
use std::f64::consts::TAU;
use std::sync::Arc;

/// A flat section: its plane and its closed outlines, each of edges end to end.
#[derive(Clone, Debug)]
pub struct Section {
    pub plane: Frame,
    pub loops: Vec<Vec<Edge>>,
    /// The faces beside it, where it is a face of a body.
    pub walls: Vec<Wall>,
}

/// How a loft goes through its sections.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LoftHow {
    /// Straight from each section to the next, with an edge at every section.
    pub ruled: bool,
    /// Square to the first and to the last section there, with this weight (1: as strong as
    /// it is far to the next section, a bend then as round as a circle); not with `ruled`.
    pub square: [Option<f64>; 2],
    /// There the sides run on from the faces beside the section, tangent to them, instead of
    /// square to it (as strongly as `square` says, 1 where it says nothing).
    pub beside: [bool; 2],
    /// From the last section on to the first again: a ring without ends.
    pub ring: bool,
}

#[derive(Debug, PartialEq)]
pub enum SectionsError {
    Profile(ProfileError),
    /// Fewer than two sections.
    TooFew,
    /// The face is not flat.
    NotFlat,
    /// An outline is not closed.
    Open,
    /// The sections have different numbers of holes.
    Holes,
    /// A section reaches to or through the plane of the one next to it.
    Crossing,
    /// A ring of fewer than three sections.
    Ring,
    /// A guide does not lead from section to section.
    Guide(String),
    /// A side could not be made.
    Side(String),
}

impl std::fmt::Display for SectionsError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            SectionsError::Profile(e) => e.fmt(f),
            SectionsError::TooFew => f.write_str("a loft needs two sections or more"),
            SectionsError::NotFlat => f.write_str("a section is not a flat face"),
            SectionsError::Open => f.write_str("the outline of a section is not closed"),
            SectionsError::Holes => f.write_str("the sections have different numbers of holes"),
            SectionsError::Crossing => {
                f.write_str("a section reaches through the plane of the one next to it")
            }
            SectionsError::Ring => f.write_str("a closed loft needs three sections or more"),
            SectionsError::Guide(why) => f.write_str(why),
            SectionsError::Side(why) => write!(f, "a side of the loft failed: {why}"),
        }
    }
}

impl std::error::Error for SectionsError {}

fn unit(v: Vec3) -> Vec3 {
    v * (1.0 / v.length().max(1e-300))
}

impl Section {
    /// The section `p` drawn on `plane`.
    pub fn of_profile(p: &Profile, plane: &Frame) -> Result<Section, SectionsError> {
        let loops = oriented(p).map_err(SectionsError::Profile)?;
        let edge = |s| Edge::clone(&seg_edge(s, plane));
        Ok(Section {
            plane: *plane,
            loops: loops
                .iter()
                .map(|l| l.segs.iter().map(edge).collect())
                .collect(),
            walls: Vec::new(),
        })
    }

    /// Face `fi` of `part`, which must be flat.
    pub fn of_face(part: &Part, fi: usize) -> Result<Section, SectionsError> {
        let face = part.faces.get(fi).ok_or(SectionsError::NotFlat)?;
        let Surface::Plane(plane) = &face.surface else {
            return Err(SectionsError::NotFlat);
        };
        let edge = |c: &crate::topo::CoEdge| {
            let (e, (ta, tb)) = (&c.edge, c.edge.range());
            if c.forward {
                Edge::clone(e)
            } else {
                Edge::spanning(e.curve.clone(), e.end, e.start, tb, ta)
            }
        };
        Ok(Section {
            plane: *plane,
            loops: face
                .loops
                .iter()
                .map(|l| {
                    let real = l.coedges.iter().filter(|c| !c.edge.is_degenerate());
                    real.map(edge).collect()
                })
                .collect(),
            walls: Wall::beside(part, fi),
        })
    }
}

/// Joints of an outline of more edges than this lead edges of the loft only where they are
/// corners (a drawn spline is many short arcs).
const MANY: usize = 24;
/// Turning less than this, an outline runs on smoothly.
const SMOOTH: f64 = 0.02;

/// A closed outline by the length run along it.
struct Outline {
    edges: Vec<Edge>,
    /// Of each edge: the lengths run at equal steps of its parameter.
    runs: Vec<Vec<f64>>,
    /// The length at which each edge starts, then the whole.
    at: Vec<f64>,
}

/// The length of `c` from the parameter `a` to `b` (signed as `b - a`).
pub(crate) fn length(c: &Curve, a: f64, b: f64) -> f64 {
    const X: [f64; 3] = [0.0, 0.538_469_310_105_683, 0.906_179_845_938_664];
    const W: [f64; 3] = [
        0.568_888_888_888_888_9,
        0.478_628_670_499_366_5,
        0.236_926_885_056_189_1,
    ];
    let (mid, half) = (0.5 * (a + b), 0.5 * (b - a));
    let speed = |x: f64| c.tangent(mid + half * x).length();
    let two = |k: usize| W[k] * (speed(X[k]) + speed(-X[k]));
    half * (W[0] * speed(0.0) + two(1) + two(2))
}

impl Outline {
    fn new(mut edges: Vec<Edge>, size: f64) -> Result<Outline, SectionsError> {
        let n = edges.len();
        if n == 0 {
            return Err(SectionsError::Open);
        }
        for i in 0..n {
            let next = edges[(i + 1) % n].start;
            let e = &edges[i];
            if (e.end - next).length() > 1e-5 * size {
                return Err(SectionsError::Open);
            }
            let (ta, tb) = e.range();
            edges[i] = Edge::spanning(e.curve.clone(), e.start, next, ta, tb);
        }
        let o = Outline::chain(edges);
        if o.len() <= 1e-9 * size {
            return Err(SectionsError::Open);
        }
        Ok(o)
    }

    /// Edges end to end, closed or not.
    fn chain(edges: Vec<Edge>) -> Outline {
        let runs: Vec<Vec<f64>> = edges
            .iter()
            .map(|e| {
                let (ta, tb) = e.range();
                let steps = match &e.curve {
                    Curve::Line { .. } | Curve::Circle { .. } => 1,
                    Curve::Polyline(p) => 4 * p.len(),
                    _ => 256,
                };
                if let Curve::Circle { radius, .. } = &e.curve {
                    return vec![0.0, radius * (tb - ta).abs()];
                }
                let mut run = vec![0.0];
                let t = |k: usize| ta + (tb - ta) * k as f64 / steps as f64;
                for k in 1..=steps {
                    run.push(run[k - 1] + length(&e.curve, t(k - 1), t(k)).abs());
                }
                run
            })
            .collect();
        let mut at = vec![0.0];
        for r in &runs {
            at.push(at[at.len() - 1] + r[r.len() - 1]);
        }
        Outline { edges, runs, at }
    }

    fn len(&self) -> f64 {
        self.at[self.at.len() - 1]
    }

    /// The edge at the length `s` (of one round, or the end of it) and how far along it that
    /// is, in lengths; a joint within reach is taken itself, as the start of its edge.
    fn seek(&self, s: f64) -> (usize, f64) {
        let (n, near) = (self.edges.len(), 1e-9 * self.len());
        let s = s.rem_euclid(self.len());
        if let Some(i) = (0..=n).find(|&i| (self.at[i] - s).abs() < near) {
            return (i % n, 0.0);
        }
        let i = (0..n).rfind(|&i| self.at[i] <= s).unwrap_or(0);
        (i, s - self.at[i])
    }

    /// The parameter of edge `i` where `run` has been run along it.
    fn param(&self, i: usize, run: f64) -> f64 {
        let (r, (ta, tb)) = (&self.runs[i], self.edges[i].range());
        let steps = r.len() - 1;
        let k = r.partition_point(|&x| x <= run).clamp(1, steps);
        let part = ((run - r[k - 1]) / (r[k] - r[k - 1]).max(1e-300)).clamp(0.0, 1.0);
        let at = |k: f64| ta + (tb - ta) * k / steps as f64;
        let (from, to) = (at(k as f64 - 1.0), at(k as f64));
        let mut t = at(k as f64 - 1.0 + part);
        let c = &self.edges[i].curve;
        if !matches!(c, Curve::Line { .. } | Curve::Circle { .. }) {
            for _ in 0..4 {
                let more = run - r[k - 1] - length(c, from, t).abs();
                let speed = c.tangent(t).length().max(1e-300);
                t = (t + more / speed * (tb - ta).signum()).clamp(from.min(to), from.max(to));
            }
        }
        t
    }

    fn point(&self, s: f64) -> Vec3 {
        match self.seek(s) {
            (i, 0.0) => self.edges[i].start,
            (i, run) => self.edges[i].curve.point(self.param(i, run)),
        }
    }

    /// The edges from the length `a` to `b` (past it by one round or less).
    fn between(&self, a: f64, b: f64) -> Vec<Edge> {
        let (n, near) = (self.edges.len(), 1e-9 * self.len());
        let (pa, pb) = (self.point(a), self.point(b));
        // a circle of one edge has no joint of its own
        if let (1, true) = (n, self.edges[0].curve.period().is_some()) {
            let ((ta, tb), whole) = (self.edges[0].range(), self.len());
            let t = |s: f64| {
                let laps = (s / whole).floor();
                self.param(0, s - laps * whole) + laps * (tb - ta)
            };
            let e = &self.edges[0].curve;
            let (from, to) = (t(a), t(b));
            let to = if (b - a - whole).abs() < near {
                from + (tb - ta)
            } else {
                to
            };
            return vec![Edge::spanning(e.clone(), pa, pb, from, to)];
        }
        let mut out: Vec<Edge> = Vec::new();
        for lap in 0..3 {
            for i in 0..n {
                let s0 = self.at[i] + lap as f64 * self.len();
                let s1 = self.at[i + 1] + lap as f64 * self.len();
                let (lo, hi) = (s0.max(a), s1.min(b));
                if hi - lo <= near {
                    continue;
                }
                let e = &self.edges[i];
                let (ta, tb) = e.range();
                let (from, start) = if lo - s0 <= near {
                    (ta, e.start)
                } else {
                    (self.param(i, lo - s0), pa)
                };
                let (to, end) = if s1 - hi <= near {
                    (tb, e.end)
                } else {
                    (self.param(i, hi - s0), pb)
                };
                out.push(Edge::spanning(e.curve.clone(), start, end, from, to));
            }
        }
        out
    }

    /// The one circle all of it lies on: its centre.
    fn circle(&self) -> Option<Vec3> {
        let of = |e: &Edge| match &e.curve {
            Curve::Circle { frame, radius } => Some((frame.o, *radius)),
            _ => None,
        };
        let (o, r) = of(&self.edges[0])?;
        let same = |e| of(e).is_some_and(|(p, q)| (p - o).length() + (q - r).abs() < 1e-9 * r);
        self.edges.iter().all(same).then_some(o)
    }

    /// The lengths at which edges of the loft start.
    fn corners(&self) -> Vec<f64> {
        let n = self.edges.len();
        if self.circle().is_some() {
            return Vec::new();
        }
        (0..n)
            .filter(|&i| {
                let (before, e) = (&self.edges[(i + n - 1) % n], &self.edges[i]);
                let turn = before.end_tangents().1.cross(e.end_tangents().0).length();
                let back = before.end_tangents().1.dot(e.end_tangents().0) < 0.0;
                // one line or one circle in pieces has no corner between them
                let on = match (&before.curve, &e.curve) {
                    (Curve::Line { .. }, Curve::Line { .. }) => turn < 1e-9,
                    (
                        Curve::Circle {
                            frame: f,
                            radius: r,
                        },
                        Curve::Circle {
                            frame: g,
                            radius: q,
                        },
                    ) => (f.o - g.o).length() + (r - q).abs() < 1e-9 * r,
                    _ => n == 1 && turn < SMOOTH,
                };
                back || turn > SMOOTH || (n <= MANY && !on)
            })
            .map(|i| self.at[i])
            .collect()
    }

    /// The lengths at which it turns at once.
    fn turns(&self) -> Vec<f64> {
        let n = self.edges.len();
        (0..n)
            .filter(|&i| {
                let (a, b) = (
                    self.edges[(i + n - 1) % n].end_tangents().1,
                    self.edges[i].end_tangents().0,
                );
                a.cross(b).length() > SMOOTH || a.dot(b) < 0.0
            })
            .map(|i| self.at[i])
            .collect()
    }

    fn samples(&self, n: usize) -> Vec<Vec3> {
        (0..n)
            .map(|k| self.point(self.len() * k as f64 / n as f64))
            .collect()
    }

    /// The middle of it and its mean distance from there.
    fn middle(&self) -> (Vec3, f64) {
        let pts = self.samples(128);
        let sum = |it: Vec<Vec3>| it.into_iter().fold(Vec3::ZERO, |a, b| a + b);
        let mid = self
            .circle()
            .unwrap_or_else(|| sum(pts.clone()) * (1.0 / pts.len() as f64));
        let far = pts.iter().map(|p| (*p - mid).length()).sum::<f64>() / pts.len() as f64;
        (mid, far.max(1e-300))
    }
}

/// `v` turned as the direction `from` is turned onto `to` the short way.
fn turned(v: Vec3, from: Vec3, to: Vec3) -> Vec3 {
    let (axis, cos) = (from.cross(to), from.dot(to));
    if axis.length() < 1e-12 || cos < -0.999_999 {
        return v;
    }
    v * cos + axis.cross(v) + axis * (axis.dot(v) / (1.0 + cos))
}

/// Outline `b` as seen beside another: about its middle, of size one, its plane turned onto
/// the other's.
struct Beside {
    mid: Vec3,
    size: f64,
    from: Vec3,
    to: Vec3,
}

impl Beside {
    fn at(&self, p: Vec3) -> Vec3 {
        turned((p - self.mid) * (1.0 / self.size), self.from, self.to)
    }
}

/// The lengths along `b` that the lengths `at` along `a` go to (rising from the first, within
/// one round of it). `na`, `nb`: the directions the loft goes through them.
fn led(a: &Outline, at: &[f64], na: Vec3, b: &Outline, nb: Vec3) -> Vec<f64> {
    let ((ma, ra), (mb, rb)) = (a.middle(), b.middle());
    let sees = |mid, size, from| Beside {
        mid,
        size,
        from,
        to: na,
    };
    let (va, vb) = (sees(ma, ra, na), sees(mb, rb, nb));
    let pts: Vec<Vec3> = at.iter().map(|&s| va.at(a.point(s))).collect();
    let (la, lb, m) = (a.len(), b.len(), at.len());
    let corners = b.corners();
    if corners.is_empty() {
        // a circle: the point in the direction of each
        if b.circle().is_some() {
            let (e1, start) = (vb.at(b.point(0.0)), b.point(0.25 * lb));
            let e2 = vb.at(start);
            let angles: Vec<f64> = pts.iter().map(|p| p.dot(e2).atan2(p.dot(e1))).collect();
            let mut out = vec![angles[0].rem_euclid(TAU)];
            for k in 1..m {
                out.push(out[k - 1] + (angles[k] - angles[k - 1]).rem_euclid(TAU));
            }
            let gap = 1e-3 / m as f64;
            let whole = out[0] + TAU;
            let steps = out.windows(2).all(|w| w[1] - w[0] > gap);
            if steps && whole - out[m - 1] > gap {
                return out.iter().map(|x| x / TAU * lb).collect();
            }
        }
        // else by the length run, from where the two lie nearest all along
        const N: usize = 64;
        let whole: Vec<Vec3> = a.samples(N).iter().map(|&p| va.at(p)).collect();
        let off = |s: f64| -> f64 {
            whole
                .iter()
                .enumerate()
                .map(|(k, p)| {
                    let d = vb.at(b.point(s + lb * k as f64 / N as f64)) - *p;
                    d.dot(d)
                })
                .sum()
        };
        let step = lb / 180.0;
        let best = (0..180)
            .map(|k| k as f64 * step)
            .min_by(|x, y| off(*x).total_cmp(&off(*y)))
            .unwrap_or(0.0);
        let (mut lo, mut hi) = (best - step, best + step);
        for _ in 0..40 {
            let (x, y) = (lo + (hi - lo) / 3.0, hi - (hi - lo) / 3.0);
            if off(x) < off(y) {
                hi = y;
            } else {
                lo = x;
            }
        }
        let s = 0.5 * (lo + hi);
        let first = (s + at[0] / la * lb).rem_euclid(lb);
        return at.iter().map(|x| first + (x - at[0]) / la * lb).collect();
    }
    // every corner of `b` to one of the points, in order round, the sum of the squared
    // distances least: `r` is the point its first corner takes
    let k = corners.len();
    let cost: Vec<Vec<f64>> = corners
        .iter()
        .map(|&s| {
            let q = vb.at(b.point(s));
            pts.iter().map(|p| (q - *p).dot(q - *p)).collect()
        })
        .collect();
    let mut best: (f64, Vec<usize>) = (f64::MAX, Vec::new());
    for r in 0..m {
        // least[j][i]: corners 0..=j placed, j at the point r + i
        let mut least = vec![vec![f64::MAX; m]; k];
        let mut from = vec![vec![0usize; m]; k];
        least[0][0] = cost[0][r];
        for j in 1..k {
            let (mut low, mut who) = (f64::MAX, 0);
            for i in j..m {
                // (a hair's difference is none: of equal ways the first is taken)
                if least[j - 1][i - 1] < low - 1e-9 {
                    (low, who) = (least[j - 1][i - 1], i - 1);
                }
                if low < f64::MAX {
                    least[j][i] = low + cost[j][(r + i) % m];
                    from[j][i] = who;
                }
            }
        }
        let mut end = 0;
        for i in 0..m {
            if least[k - 1][i] < least[k - 1][end] - 1e-9 {
                end = i;
            }
        }
        if least[k - 1][end] < best.0 - 1e-9 {
            let mut to = vec![0; k];
            let mut i = end;
            for j in (0..k).rev() {
                to[j] = i;
                i = from[j][i];
            }
            best = (least[k - 1][end], to.iter().map(|i| (r + i) % m).collect());
        }
    }
    // the points between two corners by the length run between them
    let mut out = vec![0.0; m];
    for j in 0..k {
        let (i0, i1) = (best.1[j], best.1[(j + 1) % k]);
        let steps = if k == 1 { m } else { (i1 + m - i0) % m };
        let s0 = corners[j];
        let run = if k == 1 {
            lb
        } else {
            (corners[(j + 1) % k] - s0).rem_euclid(lb)
        };
        let sa = |i: usize| (at[i % m] - at[i0]).rem_euclid(la);
        let whole = if k == 1 { la } else { sa(i1) };
        for d in 0..steps {
            out[(i0 + d) % m] = s0 + run * sa(i0 + d) / whole;
        }
    }
    let first = out[0].rem_euclid(lb);
    for x in &mut out {
        *x = first + (*x - first).rem_euclid(lb);
    }
    out
}

/// A section as the loft goes through it.
struct Placed {
    /// The way it goes through.
    n: Vec3,
    o: Vec3,
    /// The outline first, then the holes in the order of the first section's.
    outlines: Vec<Outline>,
}

fn area(pts: &[Vec3], n: Vec3) -> f64 {
    let o = pts[0];
    (1..pts.len())
        .map(|i| (pts[i - 1] - o).cross(pts[i] - o).dot(n))
        .sum::<f64>()
        * 0.5
}

/// Every section with the way through it: away from the one before, towards the next
/// (`ring`: the first comes after the last again).
fn placed(sections: &[Section], ring: bool) -> Result<Vec<Placed>, SectionsError> {
    let points = |s: &Section| -> Vec<Vec3> {
        let along = |e: &Edge| {
            let (ta, tb) = e.range();
            (0..16)
                .map(|k| e.curve.point(ta + (tb - ta) * k as f64 / 16.0))
                .collect::<Vec<_>>()
        };
        s.loops.iter().flatten().flat_map(along).collect()
    };
    let pts: Vec<Vec<Vec3>> = sections.iter().map(points).collect();
    if pts.iter().any(Vec::is_empty) {
        return Err(SectionsError::Open);
    }
    let all = pts.iter().flatten();
    let (lo, hi) = all.fold((pts[0][0], pts[0][0]), |(lo, hi), p| {
        (
            Vec3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z)),
            Vec3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z)),
        )
    });
    let size = (hi - lo).length().max(1e-300);
    // the side of the plane of `i` all of `j` lies on
    let side = |i: usize, j: usize| -> Result<f64, SectionsError> {
        let (o, z) = (sections[i].plane.o, unit(sections[i].plane.z));
        let far = |s: f64| pts[j].iter().all(|p| (*p - o).dot(z) * s > 1e-6 * size);
        [1.0, -1.0]
            .into_iter()
            .find(|&s| far(s))
            .ok_or(SectionsError::Crossing)
    };
    let mut out: Vec<Placed> = Vec::new();
    for (i, s) in sections.iter().enumerate() {
        let n = sections.len();
        let before = (i > 0 || ring).then(|| side(i, (i + n - 1) % n));
        let after = (i + 1 < n || ring).then(|| side(i, (i + 1) % n));
        let (before, after) = (before.transpose()?, after.transpose()?);
        let way = match (before, after) {
            (Some(b), Some(a)) if a == b => return Err(SectionsError::Crossing),
            (_, Some(a)) => a,
            (Some(b), None) => -b,
            _ => return Err(SectionsError::TooFew),
        };
        let n = unit(s.plane.z) * way;
        let mut loops: Vec<(f64, Outline)> = Vec::new();
        for l in &s.loops {
            let o = Outline::new(l.clone(), size)?;
            loops.push((area(&o.samples(256), n), o));
        }
        loops.sort_by(|a, b| b.0.abs().total_cmp(&a.0.abs()));
        // the outline runs counter-clockwise about the way through, holes clockwise
        let mut outlines = Vec::new();
        for (k, (area, o)) in loops.into_iter().enumerate() {
            outlines.push(if (area > 0.0) == (k == 0) {
                o
            } else {
                let back = o.edges.iter().rev().map(|e| {
                    let (ta, tb) = e.range();
                    Edge::spanning(e.curve.clone(), e.end, e.start, tb, ta)
                });
                Outline::new(back.collect(), size)?
            });
        }
        // each hole to the one it lies nearest to in the section before
        if let Some(last) = out.last() {
            if last.outlines.len() != outlines.len() {
                return Err(SectionsError::Holes);
            }
            let see = |p: &Placed| {
                let (mid, size) = p.outlines[0].middle();
                Beside {
                    mid,
                    size,
                    from: p.n,
                    to: last.n,
                }
            };
            let now = Placed {
                n,
                o: s.plane.o,
                outlines,
            };
            let (va, vb) = (see(last), see(&now));
            let to: Vec<Vec3> = last.outlines[1..]
                .iter()
                .map(|h| va.at(h.middle().0))
                .collect();
            let mut free: Vec<Option<Outline>> = now.outlines.into_iter().map(Some).collect();
            let at: Vec<Vec3> = free.iter().flatten().map(|h| vb.at(h.middle().0)).collect();
            let mut pairs: Vec<(f64, usize, usize)> = (0..to.len())
                .flat_map(|i| (1..at.len()).map(move |j| (i, j)))
                .map(|(i, j)| ((to[i] - at[j]).length(), i, j))
                .collect();
            pairs.sort_by(|a, b| a.0.total_cmp(&b.0));
            let mut holes: Vec<Option<Outline>> = to.iter().map(|_| None).collect();
            for (_, i, j) in pairs {
                if holes[i].is_none() {
                    holes[i] = free[j].take();
                }
            }
            let outline = free[0].take();
            out.push(Placed {
                outlines: outline
                    .into_iter()
                    .chain(holes.into_iter().flatten())
                    .collect(),
                ..now
            });
        } else {
            out.push(Placed {
                n,
                o: s.plane.o,
                outlines,
            });
        }
    }
    Ok(out)
}

/// The flat surface of a net that lies in one plane, facing as the net does.
fn flat(s: &NurbsSurface, size: f64) -> Option<Surface> {
    let net: Vec<Vec3> = s.control_points().iter().map(|h| h.project()).collect();
    let o = net[0];
    let far = |from: Vec3| {
        let by = |p: &&Vec3| (**p - from).length();
        net.iter().max_by(|a, b| by(a).total_cmp(&by(b))).copied()
    };
    let x = unit(far(o)? - o);
    let off = |p: Vec3| (p - o) - x * (p - o).dot(x);
    let y = net
        .iter()
        .map(|p| off(*p))
        .max_by(|a, b| a.length().total_cmp(&b.length()))?;
    if y.length() < 1e-9 * size {
        return None;
    }
    let z = unit(x.cross(y));
    if net.iter().any(|p| (*p - o).dot(z).abs() > 1e-10 * size) {
        return None;
    }
    // a net that folds back on itself in its plane is no flat face
    let ((u0, u1), (v0, v1)) = (s.domain_u(), s.domain_v());
    let mut way = 0.0;
    for i in 0..5 {
        for j in 0..5 {
            let (u, v) = (0.01 + 0.245 * i as f64, 0.01 + 0.245 * j as f64);
            let d = s.partials(u0 + (u1 - u0) * u, v0 + (v1 - v0) * v, 1);
            let n = d[1][0].cross(d[0][1]).dot(z);
            if n * way < 0.0 {
                return None;
            }
            way = n;
        }
    }
    (way != 0.0).then(|| Surface::Plane(Frame::new(o, z * way.signum(), x)))
}

/// The cylinder or cone a side ruled between two arcs lies on (with the way it faces).
fn round(a: &[Edge], b: &[Edge], n: Vec3, hole: bool) -> Option<(Surface, bool)> {
    let ([a], [b]) = (a, b) else {
        return None;
    };
    let (
        Curve::Circle {
            frame: f,
            radius: r,
        },
        Curve::Circle {
            frame: g,
            radius: q,
        },
    ) = (&a.curve, &b.curve)
    else {
        return None;
    };
    let (d, near) = (g.o - f.o, 1e-9 * (r + q));
    let h = d.dot(n);
    let swept = |e: &Edge| (e.range().1 - e.range().0).abs();
    let (x, y) = (unit(a.start - f.o), unit(b.start - g.o));
    let coaxial = (d - n * h).length() < near && unit(f.z).cross(unit(g.z)).length() < 1e-9;
    if !coaxial || (x - y).length() > 1e-9 || (swept(a) - swept(b)).abs() > 1e-9 {
        return None;
    }
    let frame = Frame::new(f.o, n, x);
    let surface = if (r - q).abs() < near {
        Surface::Cylinder { frame, radius: *r }
    } else {
        Surface::Cone {
            frame,
            radius: *r,
            semi_angle: ((q - r) / h).atan(),
        }
    };
    Some((surface, !hole))
}

fn curve_of(edges: &[Edge]) -> Option<NurbsCurve> {
    let parts: Vec<NurbsCurve> = edges.iter().map(Edge::to_nurbs).collect::<Option<_>>()?;
    let c = match &parts[..] {
        [one] => one.clone(),
        many => nurbix_nurbs::ops::join(many)?,
    };
    // the weights at both ends one: neighbours then agree all along the edge between them
    let ctrl = c.control_points();
    let (w0, w1) = (ctrl[0].w, ctrl[ctrl.len() - 1].w);
    if (w0 / w1 - 1.0).abs() > 1e-9 {
        return None;
    }
    let ctrl = ctrl.iter().map(|h| *h * (1.0 / w0)).collect();
    NurbsCurve::from_homogeneous(c.degree(), c.knots().to_vec(), ctrl).ok()
}

/// The face that closes a loft at section `s`, looking along its way through (or against it).
fn cap(p: &Placed, s: &Section, way: f64, loops: Vec<Loop>) -> Face {
    Face {
        surface: Surface::Plane(Frame::new(p.o, p.n * way, s.plane.x)),
        same_sense: true,
        loops,
    }
}

/// The solid through `sections`, in their order: its first face the first section, its second
/// the last, then the sides (a ring has the sides alone). `guides`: curves that meet every
/// section's outline and lead the sides between them.
pub fn loft_sections(
    sections: &[Section],
    how: &LoftHow,
    guides: &[Guide],
) -> Result<Part, SectionsError> {
    if sections.len() < 2 {
        return Err(SectionsError::TooFew);
    }
    if how.beside != [false; 2] && !guides.is_empty() {
        return Err(SectionsError::Side(
            "with guides the sides cannot run on from the faces beside".into(),
        ));
    }
    if how.ring || !guides.is_empty() {
        return guided::loft_guided(sections, how, guides);
    }
    let failed = |why: &str| SectionsError::Side(why.into());
    let placed = placed(sections, false)?;
    let last = placed.len() - 1;
    let mids: Vec<Vec3> = placed.iter().map(|p| p.outlines[0].middle().0).collect();
    let mut run = vec![0.0];
    for w in mids.windows(2) {
        run.push(run[run.len() - 1] + (w[1] - w[0]).length());
    }
    let long = run[last];
    // how strongly each end is felt, and where the sides run on from the faces beside it
    let beside = if how.ruled { [false; 2] } else { how.beside };
    let square = [0, 1].map(|k| match beside[k] {
        true => Some(how.square[k].unwrap_or(1.0)),
        false => how.square[k].filter(|_| !how.ruled),
    });
    // the stretches made of one side each, by their sections
    let straight = how.ruled || (last == 1 && square == [None; 2]);
    let stretches: Vec<(usize, usize)> = if straight {
        (0..last).map(|i| (i, i + 1)).collect()
    } else {
        vec![(0, last)]
    };
    let mut sides = Vec::new();
    let (mut first_cap, mut last_cap) = (Vec::new(), Vec::new());
    for l in 0..placed[0].outlines.len() {
        let of = |i: usize| &placed[i].outlines[l];
        // the section with the most corners leads, from it to both ends
        let count: Vec<usize> = (0..=last).map(|i| of(i).corners().len()).collect();
        let lead = (0..=last).rev().max_by_key(|&i| count[i]).unwrap_or(0);
        let mut at: Vec<Vec<f64>> = vec![Vec::new(); last + 1];
        at[lead] = of(lead).corners();
        if at[lead].is_empty() {
            at[lead] = vec![0.0];
        }
        let step = |at: &mut Vec<Vec<f64>>, from: usize, to: usize| {
            at[to] = led(of(from), &at[from], placed[from].n, of(to), placed[to].n);
        };
        for i in (0..lead).rev() {
            step(&mut at, i + 1, i);
        }
        for i in lead + 1..=last {
            step(&mut at, i - 1, i);
        }
        let m = at[lead].len();
        // the pieces of every section: pieces[section][k], between its points k and k + 1
        let pieces: Vec<Vec<Vec<Edge>>> = (0..=last)
            .map(|i| {
                let whole = of(i).len();
                (0..m)
                    .map(|k| {
                        let to = if k + 1 < m {
                            at[i][k + 1]
                        } else {
                            at[i][0] + whole
                        };
                        of(i).between(at[i][k], to)
                    })
                    .collect()
            })
            .collect();
        if pieces.iter().flatten().any(Vec::is_empty) {
            return Err(failed("two of its edges run together"));
        }
        let shared: Vec<Vec<Vec<Arc<Edge>>>> = pieces
            .iter()
            .map(|s| {
                s.iter()
                    .map(|p| p.iter().map(|e| Arc::new(e.clone())).collect())
                    .collect()
            })
            .collect();
        let mut on = [Vec::new(), Vec::new()];
        for (k, i) in [(0, 0), (1, last)] {
            if beside[k] {
                on[k] = beside::RunOn::all(&pieces[i], &sections[i].walls, placed[i].n, long)?;
            }
        }
        for &(s0, s1) in &stretches {
            let params: Vec<f64> = (s0..=s1)
                .map(|i| (run[i] - run[s0]) / (run[s1] - run[s0]))
                .collect();
            // (a bend between two sections runs along circles at the weight one)
            let end = |k: usize, i: usize| {
                let next = if k == 0 { i + 1 } else { i - 1 };
                let turn = placed[i].n.dot(placed[next].n).clamp(-1.0, 1.0).acos();
                square[k].map(|w| w / (turn / 4.0).cos().powi(2))
            };
            let side = |k: usize| -> Result<NurbsSurface, SectionsError> {
                let curves: Vec<NurbsCurve> = (s0..=s1)
                    .map(|i| curve_of(&pieces[i][k]))
                    .collect::<Option<_>>()
                    .ok_or_else(|| failed("an edge has no curve form"))?;
                let q = if straight { 1 } else { 3 };
                let each = [(0, s0), (1, s1)].map(|(e, i)| {
                    let (strong, on) = (end(e, i).unwrap_or(1.0), on[e].get(k));
                    move |u: f64, p: Vec3| {
                        on.map_or(Vec3::ZERO, |w: &beside::RunOn| w.at(u, p) * strong)
                    }
                });
                let way = |e: usize, i: usize| {
                    let strong = end(e, i)?;
                    Some(match beside[e] {
                        true => Way::Each(&each[e]),
                        false => Way::All(placed[i].n * strong),
                    })
                };
                skin_through(&curves, &params, q, way(0, s0), way(1, s1))
                    .map_err(|e| SectionsError::Side(e.to_string()))
            };
            let made: Vec<NurbsSurface> = (0..m).map(side).collect::<Result<_, _>>()?;
            let rungs: Vec<Arc<Edge>> = (0..m)
                .map(|k| {
                    let (p, q) = (shared[s0][k][0].start, shared[s1][k][0].start);
                    if straight {
                        return Ok(Edge::new(Curve::Line { o: p, dir: q - p }, p, q, true));
                    }
                    let s = &made[k];
                    let column = s.control_points()[..s.net_size().1].to_vec();
                    let knots = s.knots_v().to_vec();
                    let c = NurbsCurve::from_homogeneous(s.degrees().1, knots, column)
                        .map_err(|e| SectionsError::Side(e.to_string()))?;
                    Ok(Edge::spanning(Curve::Nurbs(Arc::new(c)), p, q, 0.0, 1.0))
                })
                .map(|e: Result<Edge, SectionsError>| e.map(Arc::new))
                .collect::<Result<_, _>>()?;
            for (k, s) in made.into_iter().enumerate() {
                let round = straight
                    .then(|| round(&pieces[s0][k], &pieces[s1][k], placed[s0].n, l > 0))
                    .flatten();
                let (surface, same_sense) = round
                    .or_else(|| flat(&s, long).map(|s| (s, true)))
                    .unwrap_or_else(|| (Surface::nurbs(s), true));
                let mut coedges: Vec<_> = shared[s0][k].iter().map(|e| co(e, true)).collect();
                coedges.push(co(&rungs[(k + 1) % m], true));
                coedges.extend(shared[s1][k].iter().rev().map(|e| co(e, false)));
                coedges.push(co(&rungs[k], false));
                sides.push(Face {
                    surface,
                    same_sense,
                    loops: vec![Loop { coedges }],
                });
            }
        }
        let round = |i: usize| shared[i].iter().flatten();
        first_cap.push(Loop {
            coedges: round(0).rev().map(|e| co(e, false)).collect(),
        });
        last_cap.push(Loop {
            coedges: round(last).map(|e| co(e, true)).collect(),
        });
    }
    let mut faces = vec![
        cap(&placed[0], &sections[0], -1.0, first_cap),
        cap(&placed[last], &sections[last], 1.0, last_cap),
    ];
    faces.extend(sides);
    Ok(Part {
        name: "loft".into(),
        faces,
        ..Default::default()
    })
}

/// The flat faces inside the outlines `p` on `plane`: a sketch as it is drawn.
pub fn flat_face(p: &Profile, plane: &Frame) -> Result<Face, SectionsError> {
    let s = Section::of_profile(p, plane)?;
    let coedges = |l: Vec<Edge>| l.into_iter().map(|e| co(&Arc::new(e), true)).collect();
    Ok(Face {
        surface: Surface::Plane(*plane),
        same_sense: true,
        loops: s
            .loops
            .into_iter()
            .map(|l| Loop {
                coedges: coedges(l),
            })
            .collect(),
    })
}

#[cfg(test)]
pub(super) mod tests {
    use super::*;
    use crate::profile::{Loop2, Seg2};
    use crate::tess::{tessellate_part_tagged, TessParams};

    pub fn plane(o: [f64; 3], z: [f64; 3], x: [f64; 3]) -> Frame {
        let v = |a: [f64; 3]| Vec3::new(a[0], a[1], a[2]);
        Frame::new(v(o), v(z), v(x))
    }

    pub fn up(z: f64) -> Frame {
        plane([0.0, 0.0, z], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0])
    }

    pub fn polygon(pts: &[[f64; 2]]) -> Loop2 {
        let n = pts.len();
        let line = |i: usize| Seg2::Line {
            a: pts[i],
            b: pts[(i + 1) % n],
        };
        Loop2 {
            segs: (0..n).map(line).collect(),
        }
    }

    pub fn rect(w: f64, h: f64) -> Loop2 {
        let (w, h) = (w / 2.0, h / 2.0);
        polygon(&[[-w, -h], [w, -h], [w, h], [-w, h]])
    }

    pub fn circle(at: [f64; 2], r: f64, a0: f64) -> Loop2 {
        Loop2 {
            segs: vec![Seg2::Arc {
                center: at,
                r,
                a0,
                a1: a0 + TAU,
            }],
        }
    }

    pub fn slab(w: f64, h: f64, r: f64) -> Loop2 {
        let (x, y) = (w / 2.0 - r, h / 2.0 - r);
        let q = TAU / 4.0;
        let arc = |c: [f64; 2], k: f64| Seg2::Arc {
            center: c,
            r,
            a0: k * q,
            a1: (k + 1.0) * q,
        };
        let line = |a, b| Seg2::Line { a, b };
        Loop2 {
            segs: vec![
                line([-x, -y - r], [x, -y - r]),
                arc([x, -y], 3.0),
                line([x + r, -y], [x + r, y]),
                arc([x, y], 0.0),
                line([x, y + r], [-x, y + r]),
                arc([-x, y], 1.0),
                line([-x - r, y], [-x - r, -y]),
                arc([-x, -y], 2.0),
            ],
        }
    }

    pub fn on(outer: Loop2, holes: Vec<Loop2>, at: Frame) -> Section {
        Section::of_profile(&Profile { outer, holes }, &at).unwrap()
    }

    /// The volume of the solid, which must be closed and face outwards.
    pub fn volume(p: &Part) -> f64 {
        let (mut m, tags, report) = tessellate_part_tagged(p, &TessParams::for_part(p));
        assert_eq!(report.failed_faces, 0, "{:?}", report.failures);
        let v = crate::mass_props(p, &m, &tags).volume;
        m.weld(1e-7);
        let mut open = std::collections::HashMap::new();
        for t in &m.triangles {
            for k in 0..3 {
                let (a, b) = (t[k], t[(k + 1) % 3]);
                *open.entry((a.min(b), a.max(b))).or_insert(0i32) += if a < b { 1 } else { -1 };
            }
        }
        assert!(open.values().all(|&n| n == 0), "the mesh is open");
        v
    }

    pub fn smooth(a: Option<f64>, b: Option<f64>) -> LoftHow {
        LoftHow {
            ruled: false,
            square: [a, b],
            ..LoftHow::default()
        }
    }

    #[test]
    fn a_square_into_a_smaller_one_is_a_frustum_of_planes() {
        let s = [
            on(rect(20.0, 20.0), vec![], up(0.0)),
            on(rect(10.0, 10.0), vec![], up(12.0)),
        ];
        let p = loft_sections(&s, &LoftHow::default(), &[]).unwrap();
        assert_eq!(p.faces.len(), 6);
        assert!(p
            .faces
            .iter()
            .all(|f| matches!(f.surface, Surface::Plane(_))));
        // h/3 (A + B + √AB)
        assert!((volume(&p) - 12.0 / 3.0 * (400.0 + 100.0 + 200.0)).abs() < 1e-6);
    }

    #[test]
    fn circles_make_cones_and_cylinders_wherever_they_start() {
        let s = [
            on(
                circle([0.0; 2], 10.0, 0.3),
                vec![circle([0.0; 2], 4.0, 1.0)],
                up(0.0),
            ),
            on(
                circle([0.0; 2], 6.0, 2.0),
                vec![circle([0.0; 2], 4.0, 5.0)],
                up(9.0),
            ),
        ];
        let p = loft_sections(&s, &LoftHow::default(), &[]).unwrap();
        assert_eq!(p.faces.len(), 4);
        let is = |f: fn(&Surface) -> bool| p.faces.iter().filter(|x| f(&x.surface)).count();
        assert_eq!(is(|s| matches!(s, Surface::Cone { .. })), 1);
        assert_eq!(is(|s| matches!(s, Surface::Cylinder { .. })), 1);
        let pi = std::f64::consts::PI;
        let want = pi * 9.0 / 3.0 * (100.0 + 36.0 + 60.0) - pi * 16.0 * 9.0;
        assert!((volume(&p) - want).abs() < 1e-3 * want, "{}", volume(&p));
    }

    #[test]
    fn a_square_goes_into_a_circle_by_its_corners() {
        // the section halfway is the mean of both: its area by the support of the two
        let s = [
            on(rect(20.0, 20.0), vec![], up(0.0)),
            on(circle([0.0; 2], 6.0, 0.7), vec![], up(15.0)),
        ];
        let p = loft_sections(&s, &LoftHow::default(), &[]).unwrap();
        assert_eq!(p.faces.len(), 6);
        // the corners go to the points of the circle at 45°
        let c = 6.0 / 2f64.sqrt();
        let ends = p.edges().into_iter().filter(|e| {
            let far = |v: Vec3| (v.x.abs() - c).abs() + (v.y.abs() - c).abs() < 1e-9;
            matches!(e.curve, Curve::Line { .. }) && (far(e.end) && e.end.z > 14.0)
        });
        assert_eq!(ends.count(), 4);
        let v = volume(&p);
        assert!(v > 15.0 * 113.0 && v < 15.0 * 400.0, "{v}");
        // the other way round it is the same solid
        let back: Vec<Section> = s.iter().rev().cloned().collect();
        let q = loft_sections(&back, &LoftHow::default(), &[]).unwrap();
        assert!((volume(&q) - v).abs() < 1e-3 * v);
    }

    #[test]
    fn sections_of_other_shapes_meet() {
        let tri = polygon(&[[-9.0, -6.0], [9.0, -6.0], [0.0, 11.0]]);
        let six: Vec<[f64; 2]> = (0..6)
            .map(|k| (k as f64 * TAU / 6.0).sin_cos())
            .map(|(s, c)| [8.0 * c, 8.0 * s])
            .collect();
        let shapes = [
            tri,
            rect(18.0, 10.0),
            polygon(&six),
            slab(24.0, 12.0, 3.0),
            circle([1.0, 0.5], 7.0, 0.2),
        ];
        for (i, a) in shapes.iter().enumerate() {
            for (j, b) in shapes.iter().enumerate() {
                for how in [LoftHow::default(), smooth(Some(1.0), Some(1.0))] {
                    let s = [
                        on(a.clone(), vec![], up(0.0)),
                        on(b.clone(), vec![], up(20.0)),
                    ];
                    let v = volume(&loft_sections(&s, &how, &[]).unwrap());
                    let area = |l: &Loop2| l.signed_area().abs();
                    let (lo, hi) = (area(a).min(area(b)), area(a).max(area(b)));
                    assert!(
                        v > 20.0 * lo * 0.8 && v < 20.0 * hi * 1.2,
                        "{i} to {j}: {v} beside {lo} and {hi}"
                    );
                }
            }
        }
    }

    #[test]
    fn it_leaves_the_sections_square_where_asked() {
        // a quarter bend between a section lying and one standing
        let s = [
            on(circle([0.0; 2], 5.0, 0.0), vec![], up(0.0)),
            on(
                circle([0.0; 2], 5.0, 0.0),
                vec![],
                plane([30.0, 0.0, 30.0], [-1.0, 0.0, 0.0], [0.0, 1.0, 0.0]),
            ),
        ];
        let p = loft_sections(&s, &smooth(Some(1.0), Some(1.0)), &[]).unwrap();
        assert_eq!(p.faces.len(), 3);
        let Surface::Nurbs(n) = &p.faces[2].surface else {
            panic!("a bent side is free-form");
        };
        let side = n.inner();
        for u in [0.1, 0.4, 0.8] {
            let (a, b) = (side.derivs_at(u, 0.0, 1), side.derivs_at(u, 1.0, 1));
            assert!(unit(a[0][1]).z > 1.0 - 1e-9);
            assert!(unit(b[0][1]).x > 1.0 - 1e-9);
        }
        let v = volume(&p);
        let bend = std::f64::consts::PI * 25.0 * 30.0 * TAU / 4.0;
        assert!((v - bend).abs() < 2e-3 * bend, "{v} beside {bend}");
    }

    /// The most the sides of `loft` turn from the faces of `body` along its face `fi`.
    fn turn(body: &Part, fi: usize, loft: &Part) -> f64 {
        let mut worst = 0.0f64;
        for w in Wall::beside(body, fi) {
            let (a, b) = w.edge.range();
            for i in 1..40 {
                let p = w.edge.curve.point(a + (b - a) * i as f64 / 40.0);
                let n = |s: &Surface| {
                    let (u, v) = s.inverse(p, None);
                    (unit(s.normal(u, v)), (s.point(u, v) - p).length())
                };
                let sides = loft.faces[2..].iter().map(|f| n(&f.surface));
                let near = sides.min_by(|x, y| x.1.total_cmp(&y.1)).unwrap();
                assert!(near.1 < 1e-6, "{}", near.1);
                worst = worst.max(near.0.cross(n(&w.surface).0).length());
            }
        }
        worst
    }

    #[test]
    fn it_runs_on_from_the_faces_beside_its_sections() {
        let run = |a: Section, b: Section| loft_sections(&[a, b], &LoftHow::default(), &[]);
        let how = LoftHow {
            beside: [true, false],
            ..LoftHow::default()
        };
        let rounded = |w: f64, r: f64, z: f64| on(slab(w, w, r), vec![], up(z));
        // off the top of a tapered block, of a cone, and of a tapered block with round corners
        for body in [
            run(
                on(rect(30.0, 30.0), vec![], up(0.0)),
                on(rect(20.0, 20.0), vec![], up(20.0)),
            ),
            run(
                on(circle([0.0; 2], 15.0, 0.0), vec![], up(0.0)),
                on(circle([0.0; 2], 10.0, 0.0), vec![], up(20.0)),
            ),
            run(rounded(30.0, 6.0, 0.0), rounded(20.0, 4.0, 20.0)),
        ] {
            let body = body.unwrap();
            let s = [
                Section::of_face(&body, 1).unwrap(),
                on(circle([4.0, 0.0], 6.0, 0.3), vec![], up(45.0)),
            ];
            let free = loft_sections(&s, &LoftHow::default(), &[]).unwrap();
            assert!(turn(&body, 1, &free) > 0.05);
            let p = loft_sections(&s, &how, &[]).unwrap();
            assert!(volume(&p) > 2000.0);
            let off = turn(&body, 1, &p);
            assert!(off < 2e-5, "{off}");
        }
        // nothing beside a drawn section, and a face that lies along the section
        let flat = [
            on(rect(9.0, 9.0), vec![], up(0.0)),
            on(rect(5.0, 5.0), vec![], up(9.0)),
        ];
        assert!(loft_sections(&flat, &how, &[]).is_err());
    }

    #[test]
    fn through_three_sections_smooth_or_ruled() {
        let s = [
            on(rect(20.0, 20.0), vec![circle([0.0; 2], 3.0, 0.0)], up(0.0)),
            on(
                circle([0.0; 2], 6.0, 0.0),
                vec![circle([0.0; 2], 3.0, 1.0)],
                up(15.0),
            ),
            on(rect(16.0, 12.0), vec![rect(4.0, 4.0)], up(30.0)),
        ];
        let ruled = LoftHow {
            ruled: true,
            ..Default::default()
        };
        let a = loft_sections(&s, &LoftHow::default(), &[]).unwrap();
        let b = loft_sections(&s, &ruled, &[]).unwrap();
        assert_eq!((a.faces.len(), b.faces.len()), (2 + 8, 2 + 16));
        let (va, vb) = (volume(&a), volume(&b));
        assert!((va - vb).abs() < 0.25 * vb, "{va} {vb}");
        // round a half turn by the section in the middle
        let u = [
            on(rect(6.0, 6.0), vec![], up(0.0)),
            on(
                rect(6.0, 6.0),
                vec![],
                plane([20.0, 0.0, 20.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]),
            ),
            on(rect(6.0, 6.0), vec![], {
                plane([40.0, 0.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0])
            }),
        ];
        let p = loft_sections(&u, &smooth(Some(1.0), Some(1.0)), &[]).unwrap();
        assert!(volume(&p) > 36.0 * 50.0);
    }

    #[test]
    fn what_cannot_be_lofted_is_refused() {
        let how = LoftHow::default();
        let a = on(rect(20.0, 20.0), vec![], up(0.0));
        assert_eq!(
            loft_sections(std::slice::from_ref(&a), &how, &[]).unwrap_err(),
            SectionsError::TooFew
        );
        let b = on(rect(10.0, 10.0), vec![rect(2.0, 2.0)], up(5.0));
        assert_eq!(
            loft_sections(&[a.clone(), b], &how, &[]).unwrap_err(),
            SectionsError::Holes
        );
        let c = plane([0.0, 0.0, 3.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]);
        let c = on(rect(10.0, 10.0), vec![], c);
        assert_eq!(
            loft_sections(&[a, c], &how, &[]).unwrap_err(),
            SectionsError::Crossing
        );
    }

    #[test]
    fn a_face_of_a_solid_is_a_section() {
        let b = crate::primitives::box_part(20.0, 10.0, 5.0);
        let top = (0..6)
            .find(|&i| {
                let f = &b.faces[i];
                let Surface::Plane(p) = &f.surface else {
                    return false;
                };
                p.z.z * if f.same_sense { 1.0 } else { -1.0 } > 0.9
            })
            .unwrap();
        let s = [
            Section::of_face(&b, top).unwrap(),
            on(circle([10.0, 5.0], 4.0, 0.0), vec![], up(25.0)),
        ];
        let p = loft_sections(&s, &smooth(Some(1.0), None), &[]).unwrap();
        assert!(volume(&p) > 20.0 * 50.0);
        // and it joins the solid it stands on
        let both = crate::boolean(&b, &p, nurbix_mesh::csg::BoolOp::Union).unwrap();
        assert!((volume(&both) - volume(&p) - 1000.0).abs() < 1.0);
    }

    /// Sections of random shapes, sizes and tilts: closed solids of a volume between those of
    /// the sections, whose cut and common part with a block make up the whole.
    #[test]
    fn random_sections_make_sound_solids() {
        use nurbix_mesh::csg::BoolOp;
        use rayon::prelude::*;
        let refused = std::sync::atomic::AtomicUsize::new(0);
        let bad: Vec<String> = (0..90u64)
            .into_par_iter()
            .filter_map(|seed| {
                let mut x = seed.wrapping_mul(0x9e37_79b9_7f4a_7c15) | 1;
                let mut next = move || {
                    x ^= x << 13;
                    x ^= x >> 7;
                    x ^= x << 17;
                    (x >> 11) as f64 / (1u64 << 53) as f64
                };
                let shape = |next: &mut dyn FnMut() -> f64| -> Loop2 {
                    let (r, a) = (6.0 + 6.0 * next(), TAU * next());
                    match (next() * 4.0) as usize {
                        0 => circle([0.0; 2], r, a),
                        1 => slab(2.0 * r, 1.4 * r, 0.4 * r),
                        2 => {
                            // a wavy closed curve of many short arcs, as splines are drawn
                            let at = |t: f64| {
                                let q = r * (1.0 + 0.12 * (3.0 * t + a).cos());
                                [q * t.cos(), q * t.sin()]
                            };
                            let n = 60;
                            let t = |k: usize| (k % n) as f64 * TAU / n as f64;
                            polygon(&(0..n).map(|k| at(t(k))).collect::<Vec<_>>())
                        }
                        _ => {
                            // (five sides or more: the hole stays inside)
                            let n = 5 + (next() * 5.0) as usize;
                            let at = |k: usize, d: f64, q: f64| {
                                let t = a + (k as f64 + 0.5 * d) * TAU / n as f64;
                                [r * (0.8 + 0.2 * q) * t.cos(), r * (0.8 + 0.2 * q) * t.sin()]
                            };
                            let pts: Vec<[f64; 2]> =
                                (0..n).map(|k| at(k, next(), next())).collect();
                            polygon(&pts)
                        }
                    }
                };
                let n = 2 + (next() * 2.0) as usize;
                let sections: Vec<Section> = (0..n)
                    .map(|i| {
                        let tilt = 0.25;
                        let z = [
                            tilt * (next() - 0.5),
                            tilt * (next() - 0.5),
                            if next() < 0.5 { 1.0 } else { -1.0 },
                        ];
                        let o = [6.0 * next(), 6.0 * next(), 22.0 * i as f64];
                        let holes = vec![circle([0.5, 0.0], 1.5 + next(), TAU * next())];
                        let p = shape(&mut next);
                        on(p, holes, plane(o, z, [1.0, 0.0, 0.0]))
                    })
                    .collect();
                let how = LoftHow {
                    beside: [false; 2],
                    ruled: next() < 0.3,
                    square: [0, 1].map(|_| (next() < 0.5).then_some(1.0)),
                    ring: false,
                };
                let whole = match loft_sections(&sections, &how, &[]) {
                    Ok(p) => p,
                    Err(e) => return Some(format!("{seed}: {e}")),
                };
                let block = crate::primitives::box_part(40.0, 40.0, 11.0)
                    .transformed(&crate::Xform::translation(Vec3::new(3.0, -20.0, 7.3)));
                let run = || {
                    let v = volume(&whole);
                    // (a third of them cut: many free-form faces take their time)
                    if whole.faces.len() > 24 || seed % 3 != 0 {
                        return (v, Ok(v), Ok(0.0));
                    }
                    let cut = crate::boolean(&whole, &block, BoolOp::Subtract).map(|p| volume(&p));
                    let both =
                        crate::boolean(&whole, &block, BoolOp::Intersect).map(|p| volume(&p));
                    (v, cut, both)
                };
                let Ok((v, cut, both)) = std::panic::catch_unwind(run) else {
                    return Some(format!("{seed}: no closed solid"));
                };
                let long = 22.0 * (n - 1) as f64;
                if !(v > 40.0 * long && v < 500.0 * long) {
                    return Some(format!("{seed}: volume {v}"));
                }
                match (cut, both) {
                    (Ok(a), Ok(b)) if (a + b - v).abs() < 2e-3 * v => None,
                    // (the block's corner can leave a sliver no cut is made of: refused)
                    (Err(_), _) | (_, Err(_)) => {
                        refused.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                        None
                    }
                    (a, b) => Some(format!("{seed}: {v} is not {a:?} and {b:?}")),
                }
            })
            .collect();
        assert!(bad.is_empty(), "{} of 90:\n{}", bad.len(), bad.join("\n"));
        assert!(refused.into_inner() <= 1);
    }
}
