//! Rounds and chamfers of circular edges between faces of revolution about the circle's axis
//! (a plane square to it, a coaxial cylinder or cone, a sphere on it), exactly: the new face is
//! a piece of a torus for a round, of a cone (a cylinder, a plane) for a chamfer, bordered by
//! circles on the two faces.
//!
//! An arc that stops where another feature cuts the rim short ends on that feature's face: the
//! contact circles are cut where they meet its edges with the two faces, and the new face meets
//! it in a curve found point by point round the axis. (A rim that goes all the way round is
//! edited by the parent module, with the section worked out here.)

use super::direct_free::{
    end_kind, far_end, goes_round, splice, taken_on, trimmed, Band, End, Reach,
};
use super::{circular_section, diag_of, faces_of, fillet_feet, CircularSection, Curve2};
use crate::geom::{Curve, Frame, Surface};
use crate::ssi;
use crate::topo::{Edge, Part};
use nurbix_nurbs::Vec3;
use std::f64::consts::{PI, TAU};
use std::sync::Arc;

/// The value, or `None` from the function with why (shown with NURBIX_FILLET_TRACE set).
macro_rules! need {
    ($e:expr, $why:expr) => {
        match $e {
            Some(x) => x,
            None => {
                if std::env::var_os("NURBIX_FILLET_TRACE").is_some() {
                    eprintln!("rim_arc: {}", $why);
                }
                return None;
            }
        }
    };
}

/// The new face's section in the edge's meridian plane, in (r − R, z) about the edge.
pub(super) struct Section {
    pub sec: CircularSection,
    /// Where it meets the two faces.
    pub feet: [[f64; 2]; 2],
    /// The round's centre; `None` for a chamfer.
    pub centre: Option<[f64; 2]>,
    size: f64,
}

impl Section {
    /// The section of a round of radius `size`, or of a chamfer `size` wide on both faces.
    pub fn new(
        part: &Part,
        edge: &Arc<Edge>,
        faces: [usize; 2],
        size: f64,
        chamfer: bool,
    ) -> Option<Section> {
        let Curve::Circle { frame, radius } = &edge.curve else {
            return None;
        };
        let sec = circular_section(part, edge, frame, *radius, faces).ok()?;
        let (feet, centre) = if chamfer {
            let a = along(&sec.curves[0], sec.inward[0], size)?;
            let b = along(&sec.curves[1], sec.inward[1], size)?;
            // (faces that run on into each other have no edge to break)
            let sine = (a[0] * b[1] - a[1] * b[0]).abs() / (size * size);
            if sine < 1e-3 {
                return None;
            }
            ([a, b], None)
        } else {
            let sgn = if sec.convex { 1.0 } else { -1.0 };
            let (c, a, b) = fillet_feet(&sec.curves[0], &sec.curves[1], sgn, size).ok()?;
            ([a, b], Some(c))
        };
        let least = 1e-6 * radius;
        let on = |p: &[f64; 2]| radius + p[0] > least;
        (feet.iter().all(on) && centre.is_none_or(|c| on(&c))).then_some(Section {
            sec,
            feet,
            centre,
            size,
        })
    }

    /// The section's point at `u` from the first face (0) to the second (1).
    fn point(&self, u: f64) -> [f64; 2] {
        let [a, b] = self.feet;
        let Some(c) = self.centre else {
            return [a[0] + (b[0] - a[0]) * u, a[1] + (b[1] - a[1]) * u];
        };
        let t0 = (a[1] - c[1]).atan2(a[0] - c[0]);
        let t1 = (b[1] - c[1]).atan2(b[0] - c[0]);
        let turn = (t1 - t0 + PI).rem_euclid(TAU) - PI;
        let (s, co) = (t0 + turn * u).sin_cos();
        [c[0] + self.size * co, c[1] + self.size * s]
    }

    /// The new face's surface, about the axis `cf.z`.
    pub fn surface(&self, cf: &Frame, radius: f64) -> Surface {
        let (axis, x) = (self.sec.axis, self.sec.radial);
        if let Some(c) = self.centre {
            return Surface::Torus {
                frame: Frame::new(cf.o + axis * c[1], axis, x),
                major: radius + c[0],
                minor: self.size,
            };
        }
        let [a, b] = self.feet;
        let (dr, dz) = (b[0] - a[0], b[1] - a[1]);
        let tiny = 1e-9 * self.size;
        if dz.abs() < tiny {
            return Surface::Plane(Frame::new(cf.o + axis * a[1], axis, x));
        }
        if dr.abs() < tiny {
            return Surface::Cylinder {
                frame: Frame::new(cf.o, axis, x),
                radius: radius + a[0],
            };
        }
        // (a cone opens along its axis)
        let slope = dr / dz;
        Surface::Cone {
            frame: Frame::new(cf.o + axis * a[1], axis * slope.signum(), x),
            radius: radius + a[0],
            semi_angle: slope.abs().atan(),
        }
    }

    /// The direction out of the solid at the section's middle, in the meridian plane.
    fn out(&self) -> [f64; 2] {
        let m = self.point(0.5);
        match self.centre {
            Some(c) if self.sec.convex => [m[0] - c[0], m[1] - c[1]],
            Some(c) => [c[0] - m[0], c[1] - m[1]],
            None => {
                // towards the old edge where the corner is cut off, away from it where filled
                let [a, b] = self.feet;
                let n = [b[1] - a[1], a[0] - b[0]];
                let to_edge = -(n[0] * m[0] + n[1] * m[1]);
                let s = if (to_edge > 0.0) == self.sec.convex {
                    1.0
                } else {
                    -1.0
                };
                [n[0] * s, n[1] * s]
            }
        }
    }

    /// Whether the surface's own normal points out of the solid.
    pub fn same_sense(&self, surface: &Surface, cf: &Frame, radius: f64) -> bool {
        let (axis, x) = (self.sec.axis, self.sec.radial);
        let (m, n) = (self.point(0.5), self.out());
        let p = cf.o + x * (radius + m[0]) + axis * m[1];
        let (u, v) = surface.inverse(p, None);
        surface.normal(u, v).dot(x * n[0] + axis * n[1]) > 0.0
    }
}

/// The point of a face's meridian `size` away from the edge, on the side the face lies.
fn along(c: &Curve2, inward: [f64; 2], size: f64) -> Option<[f64; 2]> {
    let towards = |p: [f64; 2]| p[0] * inward[0] + p[1] * inward[1] > 0.0;
    match *c {
        Curve2::Line { n } => {
            let l = n[0].hypot(n[1]);
            let d = [-n[1] / l * size, n[0] / l * size];
            Some(if towards(d) { d } else { [-d[0], -d[1]] })
        }
        Curve2::Circle { o, r, .. } => {
            let half = size / (2.0 * r);
            if half >= 0.7 {
                return None;
            }
            let turn = 2.0 * half.asin();
            [turn, -turn]
                .into_iter()
                .map(|t| {
                    let (s, c) = t.sin_cos();
                    let (x, y) = (-o[0], -o[1]);
                    [o[0] + x * c - y * s, o[1] + x * s + y * c]
                })
                .find(|p| towards(*p))
        }
    }
}

/// Round or chamfer an arc of a rim by editing the faces about it. With `smooth_ends`, an end
/// where the rim runs on (split by a vertex) is closed by a flat cap. `None` where the edge is
/// not such an arc, or the new face runs off the two faces or the ones at its ends.
pub(super) fn rim_arc(
    part: &Part,
    edge_index: usize,
    size: f64,
    chamfer: bool,
    smooth_ends: bool,
) -> Option<Part> {
    let edges = part.edges();
    let edge = edges.get(edge_index)?;
    let Curve::Circle { frame: cf, radius } = &edge.curve else {
        return None;
    };
    let radius = *radius;
    let diag = diag_of(part);
    let tol = 1e-6 * diag;
    if !(size > 0.0 && size.is_finite()) || (edge.end - edge.start).length() < 1e-9 * diag {
        return None;
    }
    let uses = faces_of(part, edge);
    let [(f1, fw1), (f2, fw2)] = uses[..] else {
        return None;
    };
    if f1 == f2 || fw1 == fw2 {
        return None;
    }
    let faces = [f1, f2];
    let ends = [
        need!(
            end_kind(part, edge.start, faces, edge, 1e-6 * diag, smooth_ends),
            "start is no corner of three faces"
        ),
        need!(
            end_kind(part, edge.end, faces, edge, 1e-6 * diag, smooth_ends),
            "end is no corner of three faces"
        ),
    ];
    let section = need!(Section::new(part, edge, faces, size, chamfer), "no section");
    let axis = cf.z;
    let (ta, tb) = edge.range();
    let at = |m: [f64; 2], t: f64| {
        let (s, c) = t.sin_cos();
        cf.o + (cf.x * c + cf.y * s) * (radius + m[0]) + axis * m[1]
    };
    let meridian = |p: Vec3| {
        let d = p - cf.o;
        let z = d.dot(axis);
        [(d - axis * z).length() - radius, z]
    };
    // the angle of a point round the axis, the turn nearest `near`
    let angle = |p: Vec3, near: f64| {
        let d = p - cf.o;
        let t = d.dot(cf.y).atan2(d.dot(cf.x));
        near + (t - near + PI).rem_euclid(TAU) - PI
    };
    let reach = section.feet.map(|f| f[0].hypot(f[1]));
    // how far beyond its foot a point of face `k` lies from the edge
    let beyond = |k: usize, p: Vec3| {
        let m = meridian(p);
        m[0].hypot(m[1]) - reach[k]
    };

    // where the contact circle on face `k` meets the side edge leaving the end `v`: the first
    // point along it as far from the edge as the foot
    let corner = |k: usize, side: &Edge, v: Vec3, t_end: f64| -> Option<(Vec3, f64)> {
        let (a, b) = side.range();
        let (a, b) = if (side.start - v).length() < (side.end - v).length() {
            (a, b)
        } else {
            (b, a)
        };
        let n = 400;
        let point = |i: f64| side.curve.point(a + (b - a) * i / n as f64);
        let i = (1..=n).find(|&i| beyond(k, point(i as f64)) >= 0.0)?;
        let (mut lo, mut hi) = (i as f64 - 1.0, i as f64);
        for _ in 0..60 {
            let mid = 0.5 * (lo + hi);
            if beyond(k, point(mid)) >= 0.0 {
                hi = mid;
            } else {
                lo = mid;
            }
        }
        let p = point(hi);
        // (on the circle itself: the side edge may lie a tolerance off the face)
        let t = angle(p, t_end);
        let q = at(section.feet[k], t);
        ((q - p).length() < tol).then_some((q, t))
    };
    // where the face goes on round the corner: where the circle meets the third face taken on
    let round_corner = |k: usize, third: usize, t_end: f64, way: f64| -> Option<(Vec3, f64)> {
        let surface = &part.faces[third].surface;
        let mut hint = None;
        let mut gap = |t: f64| {
            let p = at(section.feet[k], t);
            let (u, v) = surface.inverse(p, hint);
            hint = Some((u, v));
            (p - surface.point(u, v)).dot(surface.normal(u, v))
        };
        let (mut t0, mut t1) = (t_end, t_end + 1e-4 * way);
        let (mut g0, mut g1) = (gap(t0), gap(t1));
        for _ in 0..60 {
            if g1.abs() < 1e-4 * tol {
                return Some((at(section.feet[k], t1), t1));
            }
            if (g1 - g0).abs() < 1e-300 {
                break;
            }
            let step = -g1 * (t1 - t0) / (g1 - g0);
            (t0, g0) = (t1, g1);
            t1 += step.clamp(-0.2, 0.2);
            if (t1 - t_end).abs() * radius > 5.0 * size {
                break;
            }
            g1 = gap(t1);
        }
        None
    };
    // into each face from the edge, across it
    let into = |k: usize, t: f64| {
        let (s, c) = t.sin_cos();
        let f = section.feet[k];
        (cf.x * c + cf.y * s) * f[0] + axis * f[1]
    };
    let mut spots = [[(Vec3::ZERO, 0.0); 2]; 2];
    let mut reach_at = [[Reach::On(0), Reach::On(0)], [Reach::On(0), Reach::On(0)]];
    for (j, (end, v, t)) in [(&ends[0], edge.start, ta), (&ends[1], edge.end, tb)]
        .into_iter()
        .enumerate()
    {
        for k in 0..2 {
            spots[j][k] = match end {
                End::Corner(third, sides) if goes_round(&sides[k][0], edge, v, into(k, t)) => {
                    let outward = if j == 0 { ta - tb } else { tb - ta };
                    let (p, s) = need!(
                        round_corner(k, *third, t, outward.signum()),
                        "a contact circle misses the third face taken on"
                    );
                    reach_at[j][k] = need!(
                        taken_on(part, [faces[k], *third], &sides[k][0], v, p, tol),
                        "no edge past the corner"
                    );
                    (p, s)
                }
                End::Corner(_, sides) => {
                    let mut near = v;
                    let mut found = None;
                    for (m, e) in sides[k].iter().enumerate() {
                        if let Some(x) = corner(k, e, near, t) {
                            reach_at[j][k] = Reach::On(m);
                            found = Some(x);
                            break;
                        }
                        near = far_end(e, near);
                    }
                    need!(found, "a contact circle misses a side edge")
                }
                _ => (at(section.feet[k], t), t),
            };
        }
    }
    let way = (tb - ta).signum();
    for k in 0..2 {
        let (t0, t1) = (spots[0][k].1, spots[1][k].1);
        // something is left of the contact circle, and no more than the circle
        if (t1 - t0) * way <= 1e-9 || (t1 - t0).abs() >= TAU {
            need!(None, "nothing left of a contact circle");
        }
        // no other border of the face in the strip that goes
        let (lo, hi) = (t0.min(t1), t0.max(t1));
        let mid = 0.5 * (lo + hi);
        let step = 0.25 * size;
        for ce in part.faces[faces[k]].loops.iter().flat_map(|l| &l.coedges) {
            if Arc::ptr_eq(&ce.edge, edge) {
                continue;
            }
            // (of a side edge, what is left of it past the contact circle)
            let mut rest = ce.edge.clone();
            let mut gone = false;
            for j in 0..2 {
                if let End::Corner(_, sides) = &ends[j] {
                    let Reach::On(m) = reach_at[j][k] else {
                        continue;
                    };
                    let mut v = [edge.start, edge.end][j];
                    for (i, e) in sides[k][..=m].iter().enumerate() {
                        if Arc::ptr_eq(e, &ce.edge) {
                            if i < m {
                                gone = true;
                            } else {
                                let q = spots[j][k].0;
                                rest = need!(trimmed(&rest, v, q, tol), "a side edge not cut");
                            }
                        }
                        v = far_end(e, v);
                    }
                }
            }
            if gone {
                continue;
            }
            for (p, _) in super::dense_points(&rest, radius * 1e-3, step) {
                let (off, t) = (beyond(k, p), angle(p, mid));
                let slack = 1e-6 * reach[k] + tol;
                let angular = tol / radius + 1e-9;
                if off < -slack && t > lo + angular && t < hi - angular {
                    // (a side edge leaving the corner outside the strip's own stretch, or
                    // the edge's own ends, are met at its borders only)
                    need!(None, "another border in the strip");
                }
            }
        }
    }
    let contact = |k: usize| {
        let f = section.feet[k];
        let curve = Curve::Circle {
            frame: Frame {
                o: cf.o + axis * f[1],
                ..*cf
            },
            radius: radius + f[0],
        };
        let [(p, s), (q, e)] = [spots[0][k], spots[1][k]];
        Arc::new(Edge::spanning(curve, p, q, s, e))
    };
    let contacts = [contact(0), contact(1)];
    let surface = section.surface(cf, radius);

    // the new face's border at each end, from the first face to the second
    let across = |j: usize| -> Option<Arc<Edge>> {
        let [(from, t0), (to, t1)] = spots[j];
        let End::Corner(face, _) = &ends[j] else {
            // its own section
            let curve = match section.centre {
                None => Curve::Line {
                    o: from,
                    dir: to - from,
                },
                Some(c) => {
                    let o = at(c, t0);
                    let n = (from - o).cross(to - o);
                    Curve::Circle {
                        frame: Frame::new(o, n, from - o),
                        radius: size,
                    }
                }
            };
            return Some(Arc::new(Edge::new(curve, from, to, true)));
        };
        let end = &part.faces[*face].surface;
        let mut hint = None;
        let mut gap = |m: [f64; 2], t: f64| {
            let p = at(m, t);
            let (u, v) = end.inverse(p, hint);
            hint = Some((u, v));
            (p - end.point(u, v)).dot(end.normal(u, v))
        };
        let n = 48;
        let mut pts = vec![from];
        let (mut last, mut before) = (t0, t0);
        for i in 1..n {
            let m = section.point(i as f64 / n as f64);
            // (carried on from the two points before; the secant method from there)
            let (mut x0, mut x1) = (last, 2.0 * last - before);
            if (x1 - x0).abs() < 1e-7 {
                x1 = x0 + 1e-6 * way;
            }
            let (mut g0, mut g1) = (gap(m, x0), gap(m, x1));
            let mut found = None;
            for _ in 0..60 {
                if g1.abs() < 1e-4 * tol {
                    found = Some(x1);
                    break;
                }
                if (g1 - g0).abs() < 1e-300 {
                    break;
                }
                let step = -g1 * (x1 - x0) / (g1 - g0);
                (x0, g0) = (x1, g1);
                x1 += step.clamp(-0.2, 0.2);
                g1 = gap(m, x1);
            }
            let x = need!(found, "the end face is not reached");
            // one unbroken curve: no jump to another branch
            if (x - last).abs() * radius > 2.0 * size.max(radius * 0.05) {
                need!(None, "the end curve jumps");
            }
            (before, last) = (last, x);
            pts.push(at(m, x));
        }
        if (t1 - last).abs() * radius > 2.0 * size.max(radius * 0.05) {
            need!(None, "the end curve misses the second corner");
        }
        pts.push(to);
        let (curve, range) = ssi::curve_through(&pts, false, &surface, end, tol, diag);
        Some(Arc::new(Edge::spanning(curve, from, to, range.0, range.1)))
    };
    let (a0, a1) = (across(0)?, across(1)?);
    let (m, n) = (section.point(0.5), section.out());
    let mid = 0.5 * (spots[0][0].1 + spots[1][0].1);
    let (s, c) = mid.sin_cos();
    let radial = cf.x * c + cf.y * s;
    let tangent = |t: f64| {
        let (s, c) = t.sin_cos();
        (cf.y * c - cf.x * s) * way
    };
    splice(
        part,
        &Band {
            edge,
            faces,
            forward: fw1,
            ends: [&ends[0], &ends[1]],
            along: [tangent(ta), tangent(tb)],
            contacts: [&contacts[0], &contacts[1]],
            across: [&a0, &a1],
            reach: reach_at,
            surface: &surface,
            out: (at(m, mid), radial * n[0] + axis * n[1]),
            convex: section.sec.convex,
            tol,
            alone: true,
        },
    )
}
