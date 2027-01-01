//! Geometric continuity between surfaces — G0 (position), G1 (tangent plane), G2 (curvature),
//! G3 (how the curvature goes on):
//! a face sampled along one of its edges, a side of a B-spline patch matched to a face edge,
//! and blend surfaces bridging two face edges.
//!
//! G2 across a shared boundary with G1 holds when the normal curvatures agree in one direction
//! crossing the boundary: `n · S_vv = II_T(S_v, S_v)` for the cross derivative `S_v` of the
//! patch, `II_T` being the second fundamental form of the face it continues. G3 holds when the
//! curvature of the normal sections across the boundary also changes at the same rate on both
//! sides: `n · S_vvv = C_T(S_v, S_v, S_v) + 3 II_T(S_v, S_vv)`, `C_T` being the cubic form of the
//! face (the third-order term of its height over the tangent plane).

use crate::geom::Surface;
use crate::topo::{Edge, Part};
use nurbix_nurbs::basis::{basis_funs, ders_basis_funs, find_span};
use nurbix_nurbs::fit::{interpolate_curve_at, least_squares_controls};
use nurbix_nurbs::ops::{elevate, map_u, refine_u, refine_v, reversed_v, transposed};
use nurbix_nurbs::{NurbsSurface, Vec3, Vec4};
use std::sync::Arc;

mod rail;
pub use rail::Rail;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Continuity {
    G0,
    G1,
    G2,
    G3,
}

impl Continuity {
    /// Number of derivatives that agree across the boundary.
    pub fn order(self) -> usize {
        match self {
            Continuity::G0 => 0,
            Continuity::G1 => 1,
            Continuity::G2 => 2,
            Continuity::G3 => 3,
        }
    }

    /// The continuity of which `order` derivatives agree.
    pub fn of_order(order: usize) -> Continuity {
        match order {
            0 => Continuity::G0,
            1 => Continuity::G1,
            2 => Continuity::G2,
            _ => Continuity::G3,
        }
    }
}

fn unit(v: Vec3) -> Vec3 {
    let l = v.length();
    if l > 0.0 {
        v * (1.0 / l)
    } else {
        v
    }
}

/// Length of `c` between the parameters `t0` and `t1` (signed with `t1 - t0`), by 5-point
/// Gauss–Legendre quadrature.
fn arc(c: &crate::geom::Curve, t0: f64, t1: f64) -> f64 {
    const X: [f64; 5] = [
        0.0,
        -0.538_469_310_105_683,
        0.538_469_310_105_683,
        -0.906_179_845_938_664,
        0.906_179_845_938_664,
    ];
    const W: [f64; 5] = [
        0.568_888_888_888_889,
        0.478_628_670_499_366,
        0.478_628_670_499_366,
        0.236_926_885_056_189,
        0.236_926_885_056_189,
    ];
    let (m, h) = (0.5 * (t0 + t1), 0.5 * (t1 - t0));
    X.iter()
        .zip(W)
        .map(|(x, w)| w * c.tangent(m + h * x).length())
        .sum::<f64>()
        * h.abs()
}

/// A face of a part seen along one of its edges.
#[derive(Clone)]
pub struct FaceEdge {
    surface: Surface,
    /// +1 when the face normal is the surface normal, -1 otherwise.
    sense: f64,
    edge: Arc<Edge>,
    /// Whether the face's loop runs along the edge in the edge's own direction (the face lies
    /// on the left of its loops).
    forward: bool,
    /// Arc-length table of the edge: (fraction of the length, curve parameter).
    table: Vec<(f64, f64)>,
    length: f64,
}

/// The face at a point of the edge.
#[derive(Clone, Copy, Debug)]
pub struct EdgeSample {
    pub p: Vec3,
    /// Unit tangent of the edge, from its start towards its end.
    pub tangent: Vec3,
    /// Unit normal of the face.
    pub normal: Vec3,
    /// Unit direction in the face's tangent plane, across the edge, away from the face.
    pub out: Vec3,
    /// Surface parameters of the point.
    pub uv: (f64, f64),
}

impl FaceEdge {
    /// The faces of `part` along `edge`: one for a boundary edge of an open surface, two for
    /// an edge between faces.
    pub fn of(part: &Part, edge: &Arc<Edge>) -> Vec<FaceEdge> {
        let (ta, tb) = edge.range();
        let n = 256;
        let mut table = vec![(0.0, ta)];
        let mut acc = 0.0;
        for i in 1..=n {
            let (t0, t1) = (
                ta + (tb - ta) * (i - 1) as f64 / n as f64,
                ta + (tb - ta) * i as f64 / n as f64,
            );
            acc += arc(&edge.curve, t0, t1);
            table.push((acc, t1));
        }
        let length = acc.max(1e-300);
        for e in &mut table {
            e.0 /= length;
        }
        let mut out = Vec::new();
        for f in &part.faces {
            for ce in f.loops.iter().flat_map(|l| &l.coedges) {
                if Arc::ptr_eq(&ce.edge, edge) {
                    out.push(FaceEdge {
                        surface: f.surface.clone(),
                        sense: if f.same_sense { 1.0 } else { -1.0 },
                        edge: edge.clone(),
                        forward: ce.forward,
                        table: table.clone(),
                        length,
                    });
                }
            }
        }
        out
    }

    /// The curve parameter at the fraction `s` of the length: exact arc length (Newton on
    /// Gauss–Legendre integrals), so samples follow the edge smoothly.
    fn param_at(&self, s: f64) -> f64 {
        let k = self
            .table
            .partition_point(|e| e.0 < s)
            .clamp(1, self.table.len() - 1);
        let (a, b) = (self.table[k - 1], self.table[k]);
        let target = (s - a.0) * self.length;
        let mut t = a.1 + (b.1 - a.1) * ((s - a.0) / (b.0 - a.0).max(1e-300)).clamp(0.0, 1.0);
        let (lo, hi) = (a.1.min(b.1), a.1.max(b.1));
        let sign = if b.1 >= a.1 { 1.0 } else { -1.0 };
        for _ in 0..6 {
            let f = arc(&self.edge.curve, a.1, t) - target;
            let speed = self.edge.curve.tangent(t).length().max(1e-300);
            let next = (t - sign * f / speed).clamp(lo, hi);
            let done = (next - t).abs() < 1e-15 * (1.0 + t.abs());
            t = next;
            if done {
                break;
            }
        }
        t
    }

    pub fn length(&self) -> f64 {
        self.length
    }

    pub fn surface(&self) -> &Surface {
        &self.surface
    }

    /// The face at the fraction `s` of the edge's length (from its start); `hint` carries the
    /// surface parameters from one sample to the next.
    pub fn sample(&self, s: f64, hint: &mut Option<(f64, f64)>) -> EdgeSample {
        let s = s.clamp(0.0, 1.0);
        let (ta, tb) = self.edge.range();
        let t = if s <= 0.0 {
            ta
        } else if s >= 1.0 {
            tb
        } else {
            self.param_at(s)
        };
        self.sample_t(t, hint)
    }

    /// The face at the edge's curve parameter `t` (within its range).
    pub fn sample_t(&self, t: f64, hint: &mut Option<(f64, f64)>) -> EdgeSample {
        let (ta, tb) = self.edge.range();
        let p = if t == ta {
            self.edge.start
        } else if t == tb {
            self.edge.end
        } else {
            self.edge.curve.point(t)
        };
        let tangent = unit(self.edge.curve.tangent(t) * if tb >= ta { 1.0 } else { -1.0 });
        let uv = self.surface.inverse_beside(p, *hint, 1e-4 * self.length);
        *hint = Some(uv);
        let normal = unit(self.surface.normal(uv.0, uv.1) * self.sense);
        let along = if self.forward {
            tangent
        } else {
            tangent * -1.0
        };
        // the face lies on the left of its loop: inward = n × t, so outward = t × n
        let out = unit(along.cross(normal));
        EdgeSample {
            p,
            tangent,
            normal,
            out,
            uv,
        }
    }

    /// Curve parameters of the edge nearest to the points `pts` (in order along them), when
    /// they follow the edge closely and monotonically from one end to the other; ends are
    /// pulled onto the edge's ends (unless the edge is closed). `None` otherwise.
    pub fn follow(&self, pts: &[Vec3]) -> Option<Vec<f64>> {
        let (ta, tb) = self.edge.range();
        let c = &self.edge.curve;
        let period = c.period();
        let mut ts: Vec<f64> = Vec::with_capacity(pts.len());
        for p in pts {
            let mut t = c.inverse(*p);
            if let (Some(per), Some(&prev)) = (period, ts.last()) {
                t = crate::geom::unwrap_near(t, prev, per);
            }
            ts.push(t);
        }
        let (lo, hi) = (ta.min(tb), ta.max(tb));
        if let Some(per) = period {
            // the turn of the sequence that lies best within the edge's range
            let mid = 0.5 * (ts[0] + ts[ts.len() - 1]);
            let k = ((0.5 * (lo + hi) - mid) / per).round();
            for t in &mut ts {
                *t += k * per;
            }
        }
        let rising = ts[ts.len() - 1] > ts[0];
        if ts
            .windows(2)
            .any(|w| (w[1] > w[0]) != rising || w[1] == w[0])
        {
            return None;
        }
        let span = (ts[ts.len() - 1] - ts[0]).abs();
        if span < 0.9 * (hi - lo) {
            return None;
        }
        let closed = (self.edge.start - self.edge.end).length() <= 1e-9 * self.length.max(1.0);
        if !closed {
            let (want0, want1) = if rising == (tb >= ta) {
                (ta, tb)
            } else {
                (tb, ta)
            };
            let (f0, f1) = (ts[0], ts[ts.len() - 1]);
            let n = ts.len() - 1;
            for (i, t) in ts.iter_mut().enumerate() {
                let f = i as f64 / n as f64;
                *t += (1.0 - f) * (want0 - f0) + f * (want1 - f1);
            }
        }
        let slack = 1e-9 * (hi - lo).max(1.0);
        if ts.iter().any(|t| *t < lo - slack || *t > hi + slack) {
            return None;
        }
        // they must stay close: within a fifth of the edge's length
        let far = pts
            .iter()
            .zip(&ts)
            .map(|(p, t)| (*p - c.point(*t)).length())
            .fold(0.0, f64::max);
        (far <= 0.2 * self.length).then_some(ts)
    }

    /// `m` samples at equal arc length from the edge's start to its end.
    pub fn samples(&self, m: usize) -> Vec<EdgeSample> {
        let mut hint = None;
        (0..m)
            .map(|i| self.sample(i as f64 / (m - 1).max(1) as f64, &mut hint))
            .collect()
    }

    /// Normal curvature of the face at a sample in the tangent direction `d`, signed against
    /// the face normal (positive where the face bends towards it).
    pub fn curvature(&self, at: &EdgeSample, d: Vec3) -> f64 {
        self.surface.normal_curvature(at.uv.0, at.uv.1, d) * self.sense
    }

    /// The part along the face normal of the third derivative of a curve on the face that
    /// leaves the sample with the derivatives `d` and `d2` (see [`Surface::normal_third`]).
    pub fn third(&self, at: &EdgeSample, d: Vec3, d2: Vec3) -> f64 {
        self.surface.normal_third(at.uv.0, at.uv.1, d, d2) * self.sense
    }
}

/// How well two surfaces meet along a boundary: the largest gap, the largest angle between
/// their normals (degrees), the largest difference of normal curvature across the boundary
/// (relative to the larger of the two, or to 1/size for nearly flat faces) and that of the rate
/// at which it changes across it (relative to the larger, or to 1/size²).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ContinuityReport {
    pub gap: f64,
    pub angle_deg: f64,
    pub curvature: f64,
    pub rate: f64,
}

impl ContinuityReport {
    /// The larger of each of the two.
    fn add(&mut self, o: ContinuityReport) {
        self.gap = self.gap.max(o.gap);
        self.angle_deg = self.angle_deg.max(o.angle_deg);
        self.curvature = self.curvature.max(o.curvature);
        self.rate = self.rate.max(o.rate);
    }

    /// What of it the continuity of the order `k` is about, the rest zero.
    fn up_to(self, k: usize) -> ContinuityReport {
        let of = |j: usize, x: f64| if k >= j { x } else { 0.0 };
        ContinuityReport {
            gap: self.gap,
            angle_deg: of(1, self.angle_deg),
            curvature: of(2, self.curvature),
            rate: of(3, self.rate),
        }
    }

    /// The best continuity it meets within `tol` (and 0.01°, 1 % curvature, 5 % of its rate);
    /// `None` where even the positions differ.
    pub fn reached(&self, tol: f64) -> Option<Continuity> {
        (0..4)
            .map(Continuity::of_order)
            .take_while(|c| self.within(*c, tol))
            .last()
    }

    /// Whether the boundary meets `cont` within `tol` (and 0.01°, 1 % curvature, 5 % of the
    /// rate at which it changes).
    pub fn within(&self, cont: Continuity, tol: f64) -> bool {
        self.gap <= tol
            && (cont.order() < 1 || self.angle_deg <= 0.01)
            && (cont.order() < 2 || self.curvature <= 0.01)
            && (cont.order() < 3 || self.rate <= 0.05)
    }
}

/// Continuity of a patch at the point of its boundary `(u, v)` (where `S_v` crosses into the
/// patch) against the face sample `e`, as far as the continuity of the order `k` is about it.
fn measure(
    s: &NurbsSurface,
    u: f64,
    v: f64,
    e: &EdgeSample,
    face: &FaceEdge,
    scale: f64,
    k: usize,
) -> ContinuityReport {
    if k == 0 {
        return ContinuityReport {
            gap: (s.point_at(u, v) - e.p).length(),
            ..Default::default()
        };
    }
    let d = s.derivs_at(u, v, 3);
    let (p, su, sv, svv, svvv) = (d[0][0], d[1][0], d[0][1], d[0][2], d[0][3]);
    let gap = (p - e.p).length();
    let ns = unit(su.cross(sv));
    let angle = ns.dot(e.normal).abs().min(1.0).acos().to_degrees();
    let l2 = sv.dot(sv);
    let (ks, kt) = if l2 > 1e-300 && k >= 2 {
        (e.normal.dot(svv) / l2, face.curvature(e, sv))
    } else {
        (0.0, 0.0)
    };
    // the side's own cross curve against one on the face with the same two derivatives
    let l3 = l2 * l2.sqrt();
    let (rs, rt) = if l2 > 1e-300 && k >= 3 {
        let bent = 3.0 * face.surface.bend(e.uv, sv, svv) * face.sense;
        let along = face.third(e, sv, Vec3::ZERO);
        ((e.normal.dot(svvv) - bent) / l3, along / l3)
    } else {
        (0.0, 0.0)
    };
    ContinuityReport {
        gap,
        angle_deg: angle,
        curvature: apart(ks, kt, 1.0 / scale),
        rate: apart(rs, rt, 1.0 / (scale * scale)),
    }
    .up_to(k)
}

/// How far `a` and `b` differ, relative to the larger of them or to `least`.
fn apart(a: f64, b: f64, least: f64) -> f64 {
    (a - b).abs() / a.abs().max(b.abs()).max(least)
}

/// How two faces meet along an edge, as they are: the largest of each measure, and where.
#[derive(Clone, Copy, Debug)]
pub struct Join {
    pub report: ContinuityReport,
    /// Where the gap, the angle, the curvature and its rate differ the most.
    pub worst: [Vec3; 4],
}

/// The faces `a` and `b` compared along the edge of `a`, at the points of the edge of `b`
/// nearest to it; stretches of `a` that go on past the end of `b` are left out. `None` where
/// the two do not run along each other.
pub fn join(a: &FaceEdge, b: &FaceEdge) -> Option<Join> {
    const N: usize = 65;
    let scale = a.length.min(b.length).max(1e-300);
    let mut out: Option<Join> = None;
    let mut hint = None;
    let (tb0, tb1) = b.edge.range();
    let (lo, hi) = (tb0.min(tb1), tb0.max(tb1));
    let ends = (b.edge.start - b.edge.end).length() > 1e-9 * scale;
    for e in a.samples(N) {
        let mut t = b.edge.curve.inverse(e.p);
        if let Some(per) = b.edge.curve.period() {
            t = crate::geom::unwrap_near(t, 0.5 * (lo + hi), per);
        }
        let past = t < lo || t > hi;
        let f = b.sample_t(t.clamp(lo, hi), &mut hint);
        let off = f.p - e.p;
        if ends && past && off.dot(f.tangent).abs() > 1e-6 * scale {
            continue;
        }
        let same = if e.normal.dot(f.normal) < 0.0 {
            -1.0
        } else {
            1.0
        };
        let (ka, kb) = (a.curvature(&e, e.out), b.curvature(&f, e.out) * same);
        // (across the edge, in the other face's own plane)
        let across = unit(e.out - f.normal * e.out.dot(f.normal));
        let (ra, rb) = (
            a.third(&e, e.out, Vec3::ZERO),
            b.third(&f, across, Vec3::ZERO) * same,
        );
        let angle = e.normal.cross(f.normal).length();
        let here = [
            off.length(),
            angle.atan2(e.normal.dot(f.normal).abs()).to_degrees(),
            apart(ka, kb, 1.0 / scale),
            apart(ra, rb, 1.0 / (scale * scale)),
        ];
        let j = out.get_or_insert(Join {
            report: ContinuityReport::default(),
            worst: [e.p; 4],
        });
        let r = &mut j.report;
        let most = [&mut r.gap, &mut r.angle_deg, &mut r.curvature, &mut r.rate];
        for ((most, at), here) in most.into_iter().zip(&mut j.worst).zip(here) {
            if here > *most {
                (*most, *at) = (here, e.p);
            }
        }
    }
    out
}

/// Every edge of `part` between two faces that meet there at less than `angle` degrees: its
/// number among the part's edges, and how the faces meet.
pub fn joins(part: &Part, angle: f64) -> Vec<(usize, Join)> {
    let edges = part.edges();
    let mut faces: std::collections::HashMap<*const Edge, Vec<&crate::topo::Face>> =
        Default::default();
    for f in &part.faces {
        for ce in f.loops.iter().flat_map(|l| &l.coedges) {
            faces.entry(Arc::as_ptr(&ce.edge)).or_default().push(f);
        }
    }
    let one = |(i, e): (usize, &Arc<Edge>)| {
        let [f, g] = faces.get(&Arc::as_ptr(e))?[..] else {
            return None;
        };
        // (a glance at its middle first: most edges are plainly corners)
        let (ta, tb) = e.range();
        let mid = e.curve.point(0.5 * (ta + tb));
        let normal = |f: &crate::topo::Face| {
            let (u, v) = f.surface.inverse(mid, None);
            unit(f.surface.normal(u, v)) * if f.same_sense { 1.0 } else { -1.0 }
        };
        if normal(f).dot(normal(g)) < angle.to_radians().cos() - 1e-12 {
            return None;
        }
        // (a seam: the face goes on into itself)
        if std::ptr::eq(f, g) {
            return None;
        }
        let two = Part {
            faces: vec![f.clone(), g.clone()],
            ..Default::default()
        };
        let [a, b] = &FaceEdge::of(&two, e)[..] else {
            return None;
        };
        let j = join(a, b)?;
        (j.report.angle_deg <= angle).then_some((i, j))
    };
    edges.iter().enumerate().filter_map(one).collect()
}

/// Whether the surface runs on from one face into the other over their common edge as if it
/// were one: no crease, no step in its curvature (looked at in a few points).
pub fn runs_on(f: &crate::topo::Face, g: &crate::topo::Face, edge: &Edge) -> bool {
    let (ta, tb) = edge.range();
    let len = (1..=8)
        .map(|i| ta + (tb - ta) * i as f64 / 8.0)
        .fold((0.0, edge.start), |(l, p), t| {
            let q = edge.curve.point(t);
            (l + (q - p).length(), q)
        })
        .0;
    let mut hints = [None; 2];
    [0.5, 0.25, 0.75].into_iter().all(|s| {
        let t = ta + (tb - ta) * s;
        let (p, along) = (edge.curve.point(t), unit(edge.curve.tangent(t)));
        let [(n, kf), (m, kg)] = [0, 1].map(|k| {
            let face = [f, g][k];
            let (u, v) = face.surface.inverse(p, hints[k]);
            hints[k] = Some((u, v));
            let n = unit(face.surface.normal(u, v));
            let across = unit(n.cross(along));
            let k = [along, across].map(|d| face.surface.normal_curvature(u, v, d));
            (n, k)
        });
        let way = if n.dot(m) < 0.0 { -1.0 } else { 1.0 };
        let sense = if f.same_sense == g.same_sense {
            1.0
        } else {
            -1.0
        };
        way == sense
            && n.cross(m).length() < 1e-3
            && (0..2).all(|i| apart(kf[i], kg[i] * way, 0.2 / len.max(1e-300)) < 0.03)
    })
}

/// A side of a patch's parameter domain.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Side {
    U0,
    U1,
    V0,
    V1,
}

fn to_v0(s: &NurbsSurface, side: Side) -> NurbsSurface {
    match side {
        Side::V0 => s.clone(),
        Side::V1 => reversed_v(s),
        Side::U0 => transposed(s),
        Side::U1 => reversed_v(&transposed(s)),
    }
}

fn from_v0(s: &NurbsSurface, side: Side) -> NurbsSurface {
    match side {
        Side::V0 => s.clone(),
        Side::V1 => reversed_v(s),
        Side::U0 => transposed(s),
        Side::U1 => transposed(&reversed_v(s)),
    }
}

/// The side of the patch that `edge` runs along, if one lies within `tol` of it.
pub fn side_of(s: &NurbsSurface, edge: &Edge, tol: f64) -> Option<Side> {
    let ((u0, u1), (v0, v1)) = (s.domain_u(), s.domain_v());
    let (ta, tb) = edge.range();
    let probes: Vec<Vec3> = (1..8)
        .map(|i| edge.curve.point(ta + (tb - ta) * i as f64 / 8.0))
        .collect();
    let sides = [
        (Side::U0, Some(u0), None),
        (Side::U1, Some(u1), None),
        (Side::V0, None, Some(v0)),
        (Side::V1, None, Some(v1)),
    ];
    let n = 200;
    sides
        .iter()
        .map(|&(side, fu, fv)| {
            let line: Vec<Vec3> = (0..=n)
                .map(|i| {
                    let t = i as f64 / n as f64;
                    s.point_at(
                        fu.unwrap_or(u0 + (u1 - u0) * t),
                        fv.unwrap_or(v0 + (v1 - v0) * t),
                    )
                })
                .collect();
            let off = probes
                .iter()
                .map(|q| {
                    line.windows(2)
                        .map(|w| {
                            let d = w[1] - w[0];
                            let t = ((*q - w[0]).dot(d) / d.dot(d).max(1e-300)).clamp(0.0, 1.0);
                            (*q - (w[0] + d * t)).length()
                        })
                        .fold(f64::MAX, f64::min)
                })
                .fold(0.0, f64::max);
            (side, off)
        })
        .filter(|(_, off)| *off <= tol)
        .min_by(|a, b| a.1.total_cmp(&b.1))
        .map(|(side, _)| side)
}

/// Basis functions of a `u` row at `u`: (index of the first, values).
fn basis(s: &NurbsSurface, u: f64) -> (usize, Vec<f64>) {
    let (p, _) = s.degrees();
    let (nu, _) = s.net_size();
    let k = s.knots_u();
    let u = u.clamp(k[p], k[nu]);
    let span = find_span(nu - 1, p, u, k);
    (span - p, basis_funs(span, u, p, k))
}

fn insert_v(s: &NurbsSurface, at: f64) -> Option<NurbsSurface> {
    refine_v(s, &[at]).ok()
}

fn insert_u(s: &NurbsSurface, at: &[f64]) -> Option<NurbsSurface> {
    refine_u(s, at).ok()
}

/// Rows `0..=k` of a patch whose `v = v0` side is set to the targets: position `d[0]` and the
/// cross derivatives `d[1]`, `d[2]`, `d[3]` at the parameters `us` (rational patches keep their
/// weights; the constraints are linear in homogeneous coordinates).
fn rows_for(
    s: &NurbsSurface,
    us: &[f64],
    d: &[[Vec3; 4]],
    k: usize,
) -> Result<NurbsSurface, String> {
    const CHOOSE: [[f64; 4]; 4] = [
        [1.0, 0.0, 0.0, 0.0],
        [1.0, 1.0, 0.0, 0.0],
        [1.0, 2.0, 1.0, 0.0],
        [1.0, 3.0, 3.0, 1.0],
    ];
    let (nu, nv) = s.net_size();
    let (p, q) = s.degrees();
    let kv = s.knots_v();
    let c = s.control_points();
    let w = |i: usize, j: usize| c[i * nv + j].w;
    // the j-th derivative at the side: a combination of the rows 0..=j
    let across = ders_basis_funs(q, kv[q], q, k, kv);
    // homogeneous targets: the j-th derivative of D·W
    let mut targets: Vec<Vec<Vec3>> = vec![Vec::with_capacity(us.len()); k + 1];
    for (&u, dd) in us.iter().zip(d) {
        let (first, b) = basis(s, u);
        let weight = |j: usize| -> f64 {
            (0..=j)
                .map(|m| {
                    let row = b.iter().enumerate();
                    across[j][m] * row.map(|(t, n)| n * w(first + t, m)).sum::<f64>()
                })
                .sum()
        };
        let ws: Vec<f64> = (0..=k).map(weight).collect();
        for (j, target) in targets.iter_mut().enumerate() {
            let term = |i: usize| dd[i] * (CHOOSE[j][i] * ws[j - i]);
            target.push((0..=j).map(term).fold(Vec3::ZERO, |a, b| a + b));
        }
    }
    let knots = s.knots_u();
    let mut rows: Vec<Vec<Vec3>> = Vec::with_capacity(k + 1);
    for (j, t) in targets.iter().enumerate() {
        let ends = (t[0], t[t.len() - 1]);
        let fit = least_squares_controls(us, t, p, knots, Some(ends)).map_err(|e| e.to_string())?;
        let row = (0..nu)
            .map(|i| {
                let before = (0..j).fold(Vec3::ZERO, |a, m| a + rows[m][i] * across[j][m]);
                (fit[i] - before) * (1.0 / across[j][j])
            })
            .collect();
        rows.push(row);
    }
    let mut ctrl = c.to_vec();
    for (j, row) in rows.iter().enumerate() {
        for (i, h) in row.iter().enumerate() {
            ctrl[i * nv + j] = Vec4::new(h.x, h.y, h.z, w(i, j));
        }
    }
    NurbsSurface::from_homogeneous((p, q), (s.knots_u().to_vec(), kv.to_vec()), (nu, nv), ctrl)
        .map_err(|e| e.to_string())
}

fn size_of(s: &NurbsSurface) -> f64 {
    let (mut lo, mut hi) = (
        Vec3::new(f64::MAX, f64::MAX, f64::MAX),
        Vec3::new(f64::MIN, f64::MIN, f64::MIN),
    );
    for h in s.control_points() {
        let p = h.project();
        lo = Vec3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z));
        hi = Vec3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z));
    }
    (hi - lo).length().max(1e-9)
}

/// The patch `s` with its side `side` moved onto the face edge `target` with continuity
/// `cont`. The patch keeps its parametrisation along the side; across it, its own cross
/// derivatives are kept as far as the continuity allows (projected into the face's tangent
/// plane for G1, with the face's normal curvature for G2 and its change across the side for G3). With `keep_far`, knots are added
/// so the rows that change leave the opposite side and its own continuity untouched.
/// Knots along the side are added until the result is within `tol` (see
/// [`ContinuityReport::within`]).
pub fn match_side(
    s: &NurbsSurface,
    side: Side,
    target: &FaceEdge,
    cont: Continuity,
    keep_far: bool,
    tol: f64,
) -> Result<(NurbsSurface, ContinuityReport), String> {
    let k = cont.order();
    let mut base = to_v0(s, side);
    // enough degree and rows across the side
    let (_, q) = base.degrees();
    if q < k + 1 {
        base = transposed(
            &map_u(&transposed(&base), &|c| elevate(c, k + 1)).ok_or("degree elevation failed")?,
        );
    }
    let rows_needed = if keep_far { 2 * (k + 1) } else { k + 1 };
    while base.net_size().1 < rows_needed.max(2) {
        let kv = base.knots_v().to_vec();
        let q = base.degrees().1;
        let next = kv[q + 1..]
            .iter()
            .copied()
            .find(|&x| x > kv[q])
            .ok_or("no span to split")?;
        base = insert_v(&base, 0.5 * (kv[q] + next)).ok_or("knot insertion failed")?;
    }
    let scale = size_of(&base);
    let (u0, u1) = base.domain_u();
    let v0 = base.domain_v().0;
    // which way the side runs along the edge
    let (a, b) = (base.point_at(u0, v0), base.point_at(u1, v0));
    let (t0, t1) = (
        target.sample(0.0, &mut None).p,
        target.sample(1.0, &mut None).p,
    );
    let reversed = (a - t1).length() + (b - t0).length() < (a - t0).length() + (b - t1).length();
    let to_s = |u: f64| {
        let f = (u - u0) / (u1 - u0);
        if reversed {
            1.0 - f
        } else {
            f
        }
    };
    let mut best: Option<(NurbsSurface, ContinuityReport, f64)> = None;
    let score = |r: &ContinuityReport| {
        (r.gap / tol)
            .max(if k >= 1 { r.angle_deg / 0.01 } else { 0.0 })
            .max(if k >= 2 { r.curvature / 0.01 } else { 0.0 })
            .max(if k >= 3 { r.rate / 0.05 } else { 0.0 })
    };
    for _round in 0..12 {
        let nu = base.net_size().0;
        let knots = base.knots_u().to_vec();
        let p = base.degrees().0;
        // the same number of samples in every knot span: fitting at the even ones, checking
        // at the odd ones in between
        let per = 2 * (p + 1);
        let mut all: Vec<f64> = Vec::new();
        for w in knots.windows(2) {
            if w[1] > w[0] {
                for i in 0..2 * per {
                    all.push(w[0] + (w[1] - w[0]) * i as f64 / (2 * per) as f64);
                }
            }
        }
        all.push(u1);
        // the patch's own side, projected onto the edge, keeps the patch's parametrisation
        // (circles stay circles); arc length when the side is elsewhere
        let side_pts: Vec<Vec3> = all.iter().map(|&u| base.point_at(u, v0)).collect();
        let samples: Vec<EdgeSample> = match target.follow(&side_pts) {
            Some(ts) => {
                let mut hint = None;
                ts.iter().map(|&t| target.sample_t(t, &mut hint)).collect()
            }
            None => {
                let mut order: Vec<usize> = (0..all.len()).collect();
                if reversed {
                    order.reverse();
                }
                let mut samples = vec![None; all.len()];
                let mut hint = None;
                for &i in &order {
                    samples[i] = Some(target.sample(to_s(all[i]), &mut hint));
                }
                samples.into_iter().map(|x| x.expect("sampled")).collect()
            }
        };
        let mut us = Vec::new();
        let mut targets = Vec::new();
        for i in (0..all.len()).step_by(2) {
            let u = all[i];
            let e = &samples[i];
            let d = base.derivs_at(u, v0, 3);
            let (sv, svv, svvv) = (d[0][1], d[0][2], d[0][3]);
            let len = sv.length().max(1e-12 * scale);
            // across the side: the patch's own direction in the face's tangent plane, leaving
            // the face; the face's own outward direction when the patch folds back over it
            let flat = sv - e.normal * sv.dot(e.normal);
            let d1 = if flat.dot(e.out) > 0.2 * flat.length() && flat.length() > 0.2 * len {
                flat
            } else {
                e.out * len
            };
            let d2 = {
                let tangential = svv - e.normal * svv.dot(e.normal);
                let bend = if k >= 2 { target.curvature(e, d1) } else { 0.0 };
                tangential + e.normal * (bend * d1.dot(d1))
            };
            let d3 = {
                let tangential = svvv - e.normal * svvv.dot(e.normal);
                let rate = if k >= 3 { target.third(e, d1, d2) } else { 0.0 };
                tangential + e.normal * rate
            };
            us.push(u);
            targets.push([e.p, d1, d2, d3]);
        }
        let candidate = rows_for(&base, &us, &targets, k)?;
        // check everywhere, and refine the spans that are off
        let mut report = ContinuityReport::default();
        let mut bad_spans = std::collections::BTreeSet::new();
        for (i, &u) in all.iter().enumerate() {
            let r = measure(&candidate, u, v0, &samples[i], target, scale, k);
            report.add(r);
            if !r.within(cont, tol) {
                let span = find_span(nu - 1, p, u.clamp(knots[p], knots[nu]), &knots);
                bad_spans.insert(span);
            }
        }
        if std::env::var_os("NURBIX_MATCH_DEBUG").is_some() {
            eprintln!(
                "round: nu {nu} report {report:?} bad spans {}",
                bad_spans.len()
            );
        }
        let sc = score(&report);
        if best.as_ref().is_none_or(|b| sc < b.2) {
            best = Some((candidate, report, sc));
        }
        if bad_spans.is_empty() || nu > 400 {
            break;
        }
        let mids: Vec<f64> = bad_spans
            .iter()
            .filter(|&&sp| knots[sp + 1] > knots[sp])
            .map(|&sp| 0.5 * (knots[sp] + knots[sp + 1]))
            .collect();
        if mids.is_empty() {
            break;
        }
        base = insert_u(&base, &mids).ok_or("knot insertion failed")?;
    }
    let (surf, report, _) = best.ok_or("no candidate")?;
    Ok((from_v0(&surf, side), report))
}

/// One side of a blend: the face edge, the continuity there and the tension (1 = default
/// bulge; larger values make the blend leave the face more slowly).
#[derive(Clone)]
pub struct BlendSide<'a> {
    pub edge: &'a FaceEdge,
    pub continuity: Continuity,
    pub tension: f64,
}

/// [`blend_rails`] between two edges.
pub fn blend(
    a: BlendSide,
    b: BlendSide,
    tol: f64,
) -> Result<(NurbsSurface, [ContinuityReport; 2]), String> {
    let rails = [Rail::one(a.edge), Rail::one(b.edge)];
    let ends = [(a.continuity, a.tension), (b.continuity, b.tension)];
    blend_rails([&rails[0], &rails[1]], ends, tol)
}

/// Blend surface from border `a` to border `b`, each with the continuity it is met with and
/// how strongly (`ends`): `u` runs along the borders, `v` across from `a`
/// (v = 0) to `b` (v = 1); across, each station is a Bézier curve of degree
/// `order(a) + order(b) + 1` whose end control points give the position, tangent, normal
/// curvature and its change across the edge of each face, as far as the continuity asks.
/// Stations are added where they are needed until both sides are within `tol` (and 0.005°,
/// 0.5 %, 2 %) between them.
/// Two closed borders make a closed ring, as smooth where it closes as elsewhere.
pub fn blend_rails(
    rails: [&Rail; 2],
    ends: [(Continuity, f64); 2],
    tol: f64,
) -> Result<(NurbsSurface, [ContinuityReport; 2]), String> {
    let [a, b] = rails;
    let ring = a.is_closed();
    if ring != b.is_closed() {
        return Err("one border closes and the other does not".into());
    }
    let turned;
    let b = if ring {
        turned = b.beside(a);
        &turned
    } else {
        b
    };
    let [(ca, ta), (cb, tb)] = ends;
    let (ka, kb) = (ca.order(), cb.order());
    let deg = ka + kb + 1;
    let at = |r: &Rail, s: f64| r.sample(s, &mut None).0.p;
    let (a0, a1, b0, b1) = (at(a, 0.0), at(a, 1.0), at(b, 0.0), at(b, 1.0));
    let flip =
        !ring && (a0 - b1).length() + (a1 - b0).length() < (a0 - b0).length() + (a1 - b1).length();
    let mut scale = (a0 - a1)
        .length()
        .max((b0 - b1).length())
        .max((a0 - b0).length())
        .max(1e-9);
    if ring {
        scale = scale.max(a.length().max(b.length()) / std::f64::consts::PI);
    }
    let mut last = None;
    // (closer together only where they have to be: at the ends of an oval, say)
    let mut params: Vec<f64> = (0..33).map(|i| i as f64 / 32.0).collect();
    for _ in 0..8 {
        let m = params.len();
        let (mut ha, mut hb) = (None, None);
        let sa: Vec<_> = params.iter().map(|s| a.sample(*s, &mut ha)).collect();
        let way = |s: f64| if flip { 1.0 - s } else { s };
        let sb: Vec<_> = params.iter().map(|s| b.sample(way(*s), &mut hb)).collect();
        let mut rows: Vec<Vec<Vec3>> = vec![Vec::with_capacity(m); deg + 1];
        for ((ea, fa), (eb, fb)) in sa.iter().zip(&sb) {
            let dist = (eb.p - ea.p).length();
            let (al, bl) = (ta * dist, tb * dist);
            let d = deg as f64;
            let mut q = vec![Vec3::ZERO; deg + 1];
            q[0] = ea.p;
            q[deg] = eb.p;
            if ka >= 1 {
                q[1] = q[0] + ea.out * (al / d);
            }
            if kb >= 1 {
                q[deg - 1] = q[deg] + eb.out * (bl / d);
            }
            if ka >= 2 {
                let s2 = ea.normal * (fa.curvature(ea, ea.out) * al * al);
                q[2] = q[1] * 2.0 - q[0] + s2 * (1.0 / (d * (d - 1.0)));
            }
            if kb >= 2 {
                let s2 = eb.normal * (fb.curvature(eb, eb.out) * bl * bl);
                q[deg - 2] = q[deg - 1] * 2.0 - q[deg] + s2 * (1.0 / (d * (d - 1.0)));
            }
            let third = 1.0 / (d * (d - 1.0) * (d - 2.0));
            if ka >= 3 {
                let s3 = ea.normal * fa.third(ea, ea.out * al, Vec3::ZERO);
                q[3] = (q[2] - q[1]) * 3.0 + q[0] + s3 * third;
            }
            if kb >= 3 {
                let s3 = eb.normal * fb.third(eb, eb.out * bl, Vec3::ZERO);
                q[deg - 3] = (q[deg - 2] - q[deg - 1]) * 3.0 + q[deg] + s3 * third;
            }
            for (j, r) in rows.iter_mut().enumerate() {
                r.push(q[j]);
            }
        }
        let nv = deg + 1;
        let (ku, ctrl) = if ring {
            // (the last station is the first again, to the last digit)
            let mut all = Vec::with_capacity(m * nv);
            for i in 0..m {
                all.extend(rows.iter().map(|r| r[i % (m - 1)]));
            }
            nurbix_nurbs::pieces::closed_cubic(&params, &all, nv).map_err(|e| e.to_string())?
        } else {
            let curves = rows
                .iter()
                .map(|r| interpolate_curve_at(r, &params, 3))
                .collect::<Result<Vec<_>, _>>()
                .map_err(|e| e.to_string())?;
            let nu = curves[0].control_points().len();
            let at = |i: usize, j: usize| curves[j].control_points()[i].project();
            let all = (0..nu).flat_map(|i| (0..nv).map(move |j| (i, j)));
            (
                curves[0].knots().to_vec(),
                all.map(|(i, j)| at(i, j)).collect(),
            )
        };
        let nu = ctrl.len() / nv;
        let ctrl: Vec<Vec4> = ctrl.iter().map(|p| Vec4::new(p.x, p.y, p.z, 1.0)).collect();
        let mut kv = vec![0.0; nv];
        kv.extend(std::iter::repeat_n(1.0, nv));
        let surf = NurbsSurface::from_homogeneous((3, deg), (ku, kv), (nu, nv), ctrl)
            .map_err(|e| e.to_string())?;
        // between the stations
        let ok = |r: &ContinuityReport, k: usize| {
            r.gap <= tol
                && (k < 1 || r.angle_deg <= 0.005)
                && (k < 2 || r.curvature <= 0.005)
                && (k < 3 || r.rate <= 0.02)
        };
        let mut ra = ContinuityReport::default();
        let mut rb = ContinuityReport::default();
        let mut bad = vec![false; m - 1];
        let (mut ha, mut hb) = (None, None);
        for i in 0..m - 1 {
            let s = (params[i] + params[i + 1]) * 0.5;
            let (ea, fa) = a.sample(s, &mut ha);
            let (eb, fb) = b.sample(way(s), &mut hb);
            let ma = measure(&surf, s, 0.0, &ea, fa, scale, ka);
            // at v = 1 the patch's S_v points into face b: the measure is symmetric in it
            let mb = measure(&surf, s, 1.0, &eb, fb, scale, kb);
            bad[i] = !ok(&ma, ka) || !ok(&mb, kb);
            ra.add(ma);
            rb.add(mb);
        }
        last = Some((surf, [ra, rb]));
        if !bad.contains(&true) || m > 700 {
            break;
        }
        // (with the ones beside them, so that the steps change gently)
        let near = |i: usize| bad[i.saturating_sub(1)..(i + 2).min(m - 1)].contains(&true);
        let mut next = Vec::with_capacity(2 * m);
        for i in 0..m - 1 {
            next.push(params[i]);
            if near(i) {
                next.push((params[i] + params[i + 1]) * 0.5);
            }
        }
        next.push(1.0);
        params = next;
    }
    last.ok_or_else(|| "no blend".into())
}
