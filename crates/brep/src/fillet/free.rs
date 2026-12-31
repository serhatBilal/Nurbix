//! Rolling-ball cutter for edges between free-form faces (any surface kind, any edge curve).
//!
//! Along the edge the ball centre is found on the true surfaces by Newton iteration; the
//! cutter is a solid whose side faces are NURBS surfaces interpolated through the stations
//! (legs, and one smooth fillet face on the ball), applied with the usual boolean.

use super::strip::{advance, Strip};
use super::uneven::Legs;
use super::{
    clip_half_space, clip_near, diag_of, faces_of, third_face_normal, Cutter, FilletError,
};
use crate::geom::{Curve, Frame, Surface};
use crate::outline;
use crate::profile::{revolve, Loop2, Profile, ProfileAxis, Seg2};
use crate::topo::{CoEdge, Edge, Face, Loop, Part};
use nurbix_nurbs::fit::{interpolate_curve, interpolate_surface};
use nurbix_nurbs::Vec3;
use rayon::prelude::*;
use std::collections::HashMap;
use std::sync::Arc;

fn arc_samples() -> usize {
    8
}

fn unit(v: Vec3) -> Vec3 {
    v * (1.0 / v.length())
}

/// Foot point of `p` on face `fi` and the outward unit normal there.
pub(super) fn foot(part: &Part, fi: usize, p: Vec3, hint: &mut Option<(f64, f64)>) -> (Vec3, Vec3) {
    let f = &part.faces[fi];
    let (u, v) = f.surface.inverse(p, *hint);
    *hint = Some((u, v));
    let n = f.surface.normal(u, v) * if f.same_sense { 1.0 } else { -1.0 };
    (f.surface.point(u, v), n)
}

/// `n` points of the edge at (nearly) equal arc length, with unit tangents.
pub(super) fn stations(edge: &Edge, n: usize, diag: f64) -> Vec<(Vec3, Vec3)> {
    let poly = edge.polyline(diag * 5e-4);
    let mut cum = vec![0.0];
    for w in poly.windows(2) {
        cum.push(cum.last().copied().unwrap_or(0.0) + (w[1] - w[0]).length());
    }
    let total = cum.last().copied().unwrap_or(0.0);
    let at = |s: f64| {
        let k = cum.partition_point(|&c| c < s).clamp(1, poly.len() - 1);
        let t = ((s - cum[k - 1]) / (cum[k] - cum[k - 1]).max(1e-300)).clamp(0.0, 1.0);
        poly[k - 1] + (poly[k] - poly[k - 1]) * t
    };
    // (on the curve itself, not on a chord of it; a curve given by points is its chords)
    let given = matches!(edge.curve, Curve::Polyline(_));
    let onto = |p: Vec3| {
        let q = edge.curve.point(edge.curve.inverse(p));
        if (q - p).length() < diag * 2e-3 {
            q
        } else {
            p
        }
    };
    let pts: Vec<Vec3> = (0..n)
        .map(|i| (i, at(total * i as f64 / (n - 1) as f64)))
        .map(|(i, p)| {
            if given || i == 0 || i == n - 1 {
                p
            } else {
                onto(p)
            }
        })
        .collect();
    (0..n)
        .map(|i| {
            // the end tangents come from the fine polyline (the coarse chord is off by half a step)
            let m = poly.len();
            let exact = |p: Vec3, chord: Vec3| {
                let t = unit(edge.curve.tangent(edge.curve.inverse(p)));
                if t.dot(chord) < 0.0 {
                    t * -1.0
                } else {
                    t
                }
            };
            if i == 0 {
                (pts[0], exact(poly[0], poly[1] - poly[0]))
            } else if i == n - 1 {
                (pts[i], exact(poly[m - 1], poly[m - 1] - poly[m - 2]))
            } else {
                let chord = unit(pts[i + 1] - pts[i - 1]);
                (pts[i], if given { chord } else { exact(pts[i], chord) })
            }
        })
        .collect()
}

/// One station's outline: five segments (point lists), the fillet arc being the third.
type Outline = Vec<Vec<Vec3>>;

/// [`section_at`] for a round.
#[allow(clippy::too_many_arguments)]
fn outline_at(
    part: &Part,
    faces: [usize; 2],
    e: Vec3,
    t: Vec3,
    fw: [bool; 2],
    size: f64,
    pm: f64,
    hints: &mut [Option<(f64, f64)>; 2],
) -> Result<(Outline, bool), FilletError> {
    section_at(part, faces, e, t, fw, size, false, None, pm, hints)
}

/// The angle between the ways into two faces from the point `e` of their edge.
fn angle_at(part: &Part, faces: [usize; 2], e: Vec3, t: Vec3, fw: [bool; 2]) -> f64 {
    let into = [0, 1].map(|k| {
        let (_, n) = foot(part, faces[k], e, &mut None);
        unit(n.cross(if fw[k] { t } else { t * -1.0 }))
    });
    into[0].dot(into[1]).clamp(-1.0, 1.0).acos()
}

#[allow(clippy::too_many_arguments)]
fn section_at(
    part: &Part,
    faces: [usize; 2],
    e: Vec3,
    t: Vec3,
    fw: [bool; 2],
    size: f64,
    chamfer: bool,
    legs: Option<Legs>,
    pm: f64,
    hints: &mut [Option<(f64, f64)>; 2],
) -> Result<(Outline, bool), FilletError> {
    // (a ball of no size has no arc: its directions would be nothing)
    if size.is_nan() || size <= 0.0 {
        return Err(FilletError::BadSize);
    }
    let (_, n1) = foot(part, faces[0], e, &mut hints[0]);
    let (_, n2) = foot(part, faces[1], e, &mut hints[1]);
    let (e1, e2) = (
        if fw[0] { t } else { t * -1.0 },
        if fw[1] { t } else { t * -1.0 },
    );
    let convex = n1.cross(n2).dot(e1) > 0.0;
    let (u1, u2) = (unit(n1.cross(e1)), unit(n2.cross(e2)));
    let phi = u1.dot(u2).clamp(-1.0, 1.0).acos();
    // (a ball would touch faces this near to one plane, or to each other, anywhere; a chamfer is
    // measured along them)
    let flat = if chamfer {
        super::direct_free::FLAT
    } else {
        0.02
    };
    if !(flat..=std::f64::consts::PI - flat).contains(&phi) {
        return Err(FilletError::Degenerate);
    }
    let section = if chamfer {
        // the points of the faces `size` away from the edge, and the line between them
        let shares = match legs {
            Some(legs) => legs.shares(phi).ok_or(FilletError::BadSize)?,
            None => [1.0; 2],
        };
        let wide = shares.map(|k| k * size);
        let (_, [p1, p2], _) = super::direct_free::bevel(part, faces, e, t, fw, wide, hints)
            .ok_or(FilletError::Degenerate)?;
        let (_, m1) = foot(part, faces[0], p1, &mut hints[0]);
        let (_, m2) = foot(part, faces[1], p2, &mut hints[1]);
        (p1, m1, p2, m2, None)
    } else {
        // first guess: the ball tangent to the two tangent planes at the edge point
        let bis = unit(u1 + u2);
        let mut c = e + bis * (size / (phi / 2.0).sin());
        // the ball may sink a little into both faces so the cutter crosses them at a small angle
        // instead of touching tangentially; tried 0.3 % – 3 % on a curved rim, which moved the
        // boolean's failure around rather than removing it, so it stays exact (tangent) for now
        let delta = 0.0 * size;
        let depth = size - delta;
        let target = if convex { -depth } else { depth };
        for _ in 0..30 {
            let mut rows: Vec<(f64, Vec3)> = Vec::with_capacity(3);
            for k in 0..2 {
                let (q, n) = foot(part, faces[k], c, &mut hints[k]);
                rows.push((target - (c - q).dot(n), n));
            }
            rows.push((-(c - e).dot(t), t));
            let m = [
                [
                    rows[0].1.dot(rows[0].1),
                    rows[0].1.dot(rows[1].1),
                    rows[0].1.dot(rows[2].1),
                ],
                [
                    rows[1].1.dot(rows[0].1),
                    rows[1].1.dot(rows[1].1),
                    rows[1].1.dot(rows[2].1),
                ],
                [
                    rows[2].1.dot(rows[0].1),
                    rows[2].1.dot(rows[1].1),
                    rows[2].1.dot(rows[2].1),
                ],
            ];
            let det = m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
                - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
                + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
            if det.abs() < 1e-12 {
                return Err(FilletError::Degenerate);
            }
            let r = [rows[0].0, rows[1].0, rows[2].0];
            let solve = |col: usize| {
                let mut a = m;
                for i in 0..3 {
                    a[i][col] = r[i];
                }
                (a[0][0] * (a[1][1] * a[2][2] - a[1][2] * a[2][1])
                    - a[0][1] * (a[1][0] * a[2][2] - a[1][2] * a[2][0])
                    + a[0][2] * (a[1][0] * a[2][1] - a[1][1] * a[2][0]))
                    / det
            };
            let y = [solve(0), solve(1), solve(2)];
            let step = rows
                .iter()
                .zip(y)
                .fold(Vec3::ZERO, |a, ((_, g), yy)| a + *g * yy);
            c += step;
            if step.length() < 1e-10 * size {
                break;
            }
        }
        let (f1p, f1n) = foot(part, faces[0], c, &mut hints[0]);
        let (f2p, f2n) = foot(part, faces[1], c, &mut hints[1]);
        // piecewise-smooth fitted faces (twisted sweeps) leave a little residual. The distance is
        // measured along the face's normal at the foot, as it was solved for: at an end of the
        // edge the ball can reach past where a B-spline face ends, its foot then held at the
        // face's border and the face taken on by its tangent plane there
        if ((c - f1p).dot(f1n).abs() - depth).abs() > 5e-3 * size
            || ((c - f2p).dot(f2n).abs() - depth).abs() > 5e-3 * size
        {
            return Err(FilletError::Degenerate);
        }
        // where the ball's surface crosses each face, on the edge side of the closest point
        let reach = (size * size - depth * depth).sqrt();
        let (p1, m1) = foot(part, faces[0], f1p - u1 * reach, &mut hints[0]);
        let (p2, m2) = foot(part, faces[1], f2p - u2 * reach, &mut hints[1]);
        (p1, m1, p2, m2, Some(c))
    };
    let (p1, m1, p2, m2, centre) = section;
    // legs pushed off the faces (away from the material when removing, into it when adding)
    let sgn = if convex { 1.0 } else { -1.0 };
    let (off1, off2) = (m1 * (sgn * pm), m2 * (sgn * pm));
    let ex = u1;
    let ey = unit(t.cross(u1));
    let l2 = |v: Vec3| [v.dot(ex), v.dot(ey)];
    let (a1, a2) = (l2(u1), l2(u2));
    let rhs = l2(off2 - off1);
    let det = -a1[0] * a2[1] + a2[0] * a1[1];
    if det.abs() < 1e-9 {
        return Err(FilletError::Degenerate);
    }
    let a = (rhs[0] * -a2[1] + a2[0] * rhs[1]) / det;
    let corner = e + off1 + u1 * a;
    let (b1, b2) = (p1 + off1, p2 + off2);
    let mut arc = match centre {
        None => vec![p1, p2],
        Some(c) => {
            // the arc between the feet on the ball (great circle)
            let (d1, d2) = (unit(p1 - c), unit(p2 - c));
            let w = d1.dot(d2).clamp(-1.0, 1.0).acos();
            if w < 1e-6 {
                return Err(FilletError::Degenerate);
            }
            (0..arc_samples() + 2)
                .map(|i| {
                    let s = i as f64 / (arc_samples() + 1) as f64;
                    let dir = (d1 * ((1.0 - s) * w).sin() + d2 * (s * w).sin()) * (1.0 / w.sin());
                    c + dir * size
                })
                .collect()
        }
    };
    let last = arc.len() - 1;
    arc[0] = p1;
    arc[last] = p2;
    Ok((
        vec![
            vec![corner, b1],
            vec![b1, p1],
            arc,
            vec![p2, b2],
            vec![b2, corner],
        ],
        convex,
    ))
}

fn co(e: &Arc<Edge>, forward: bool) -> CoEdge {
    CoEdge {
        edge: e.clone(),
        forward,
    }
}

/// The overhanging end section of a cutter: the outline at the end station `from` slid along the
/// tangent `t` and flattened into the plane perpendicular to it, `by` from the station — with
/// `lift`, `by` past the farthest of its points. Feet on a curved face lie off the plane of
/// their section: one near the plane `by` out, or past it, falls back onto the station's own
/// point, the cutter running nowhere there.
pub(super) fn end_section(o: &Outline, from: Vec3, t: Vec3, by: f64, lift: bool) -> Outline {
    let dir = by.signum();
    let past = o
        .iter()
        .flatten()
        .map(|&p| (p - from).dot(t) * dir)
        .fold(0.0, f64::max);
    let by = if lift { by + dir * past } else { by };
    o.iter()
        .map(|s| {
            s.iter()
                .map(|&p| {
                    let q = p + t * by;
                    let plane_o = from + t * by;
                    q - t * (q - plane_o).dot(t)
                })
                .collect()
        })
        .collect()
}

/// Where an edge ends at `v` (going on along `out`) on a flat face that the round, whose section
/// there is `o`, reaches past the borders of, or on one it runs into: the way across that face,
/// onwards. What lies beyond its plane is not all open there, and a cutter that went on past it
/// would leave a step in the solid beside the face.
fn wall_too_short(part: &Part, v: Vec3, out: Vec3, own: [usize; 2], o: &Outline) -> Option<Vec3> {
    let diag = diag_of(part);
    let tol = 1e-7 * diag;
    let at = |f: &Face| {
        let mut edges = f.loops.iter().flat_map(|l| &l.coedges);
        edges.any(|c| (c.edge.start - v).length() < tol || (c.edge.end - v).length() < tol)
    };
    let mut thirds = (part.faces.iter().enumerate()).filter(|(k, f)| !own.contains(k) && at(f));
    let (Some((_, face)), None) = (thirds.next(), thirds.next()) else {
        return None;
    };
    let Surface::Plane(frame) = &face.surface else {
        return None;
    };
    let n = frame.z * if face.same_sense { 1.0 } else { -1.0 };
    let square = n.dot(out);
    if square < -0.1 {
        // (the edge ends in a hollow corner, at a wall it runs into: beyond it is all solid)
        return Some(-n);
    }
    if square < 0.1 {
        return None;
    }
    let outline = crate::tess::face_outline(face, 1e-5 * diag)?;
    let arc = &o[2];
    // (a little to the side of the borders it touches in those points)
    let mid = arc[arc.len() / 2];
    let outside = [arc[0], arc[arc.len() - 1]].into_iter().any(|p| {
        let p = p + ((mid + v) * 0.5 - p) * 1e-2;
        let q = p - out * ((p - v).dot(n) / square);
        !crate::tess::outline_contains(face, &outline, q)
    });
    outside.then_some(n)
}

/// The cutter whose sections at the stations `st` of an arc (about `frame.z`) are `outlines`,
/// run on by `margin` at both ends: one section turned about the axis, where they are all the
/// same to within `tol`; `None` where they are not, or it does not stay beside the axis.
fn turned_cutter(
    frame: &Frame,
    st: &[(Vec3, Vec3)],
    outlines: &[Outline],
    margin: f64,
    tol: f64,
) -> Option<Part> {
    let axis = frame.z;
    // (away from the axis, along it; and how far off the station's own meridian plane)
    let flat = |p: Vec3, out: Vec3| {
        let d = p - frame.o;
        ([d.dot(out), d.dot(axis)], d.dot(axis.cross(out)).abs())
    };
    let outs: Vec<Vec3> = (st.iter())
        .map(|(p, _)| {
            let d = *p - frame.o;
            unit(d - axis * d.dot(axis))
        })
        .collect();
    let first: Vec<Vec<[f64; 2]>> = (outlines[0].iter())
        .map(|s| s.iter().map(|p| flat(*p, outs[0]).0).collect())
        .collect();
    let same = |(o, out): (&Outline, &Vec3)| {
        let mut both = o.iter().zip(&first);
        both.all(|(s, f)| {
            s.len() == f.len()
                && s.iter().zip(f).all(|(p, m)| {
                    let (q, off) = flat(*p, *out);
                    off.max((q[0] - m[0]).hypot(q[1] - m[1])) <= tol
                })
        })
    };
    if !outlines.iter().zip(&outs).all(same) {
        return None;
    }
    let at = |m: [f64; 2]| Vec3::new(m[0], m[1], 0.0);
    let mut segs = Vec::new();
    for s in &first {
        let (a, b) = (s[0], s[s.len() - 1]);
        if s.len() == 2 {
            segs.push(Seg2::Line { a, b });
            continue;
        }
        let m = s[s.len() / 2];
        let c = circumcentre(at(a), at(m), at(b))?;
        let c = [c.x, c.y];
        let angle = |p: [f64; 2]| (p[1] - c[1]).atan2(p[0] - c[0]);
        segs.push(super::arc_between(
            c,
            (a[0] - c[0]).hypot(a[1] - c[1]),
            angle(a),
            angle(b),
        ));
    }
    let nearest = (first.iter().flatten()).fold(f64::MAX, |r, p| r.min(p[0]));
    let radius = (st[0].0 - frame.o).dot(outs[0]);
    if nearest <= 1e-3 * radius {
        return None;
    }
    // (the steps from station to station are small: their turns add up)
    let turn: f64 = outs
        .windows(2)
        .map(|w| w[0].cross(w[1]).dot(axis).atan2(w[0].dot(w[1])))
        .sum();
    let over = margin / radius;
    let all = turn.abs() + 2.0 * over;
    if all > std::f64::consts::TAU - over {
        return None;
    }
    // turned the way the arc goes, from a little before its start
    let back = over * -turn.signum();
    let x = outs[0] * back.cos() + axis.cross(outs[0]) * back.sin();
    let (y, segs) = if turn > 0.0 {
        (axis, segs)
    } else {
        // (the axis turned over: heights change sign, and the way round the outline)
        let over = |p: [f64; 2]| [p[0], -p[1]];
        let segs = (segs.iter().rev())
            .map(|s| match *s {
                Seg2::Line { a, b } => Seg2::Line {
                    a: over(b),
                    b: over(a),
                },
                Seg2::Arc { center, r, a0, a1 } => Seg2::Arc {
                    center: over(center),
                    r,
                    a0: -a1,
                    a1: -a0,
                },
            })
            .collect();
        (-axis, segs)
    };
    let profile = Profile {
        outer: Loop2 { segs },
        holes: vec![],
    };
    let plane = Frame {
        o: frame.o,
        x,
        y,
        z: x.cross(y),
    };
    revolve(&profile, &plane, ProfileAxis::Y, all).ok()
}

/// Cutter for rounding `edge` with a ball of radius `size` rolling between its two faces, or
/// for chamfering it `size` wide on both.
pub(super) fn free_cutter(
    part: &Part,
    edge: &Arc<Edge>,
    size: f64,
    chamfer: bool,
    legs: Option<Legs>,
    leg_factor: f64,
) -> Result<Cutter, FilletError> {
    let uses = faces_of(part, edge);
    let [(f1, fw1), (f2, fw2)] = uses.as_slice() else {
        return Err(FilletError::NotBetweenPlanes);
    };
    if f1 == f2 {
        return Err(FilletError::NotBetweenPlanes);
    }
    // a closed rim gets a ring-shaped cutter (no end caps, the first section closes the last)
    let closed = (edge.end - edge.start).length() < 1e-9;
    let diag = diag_of(part);
    let len = if closed {
        edge.polyline(diag * 5e-4)
            .windows(2)
            .map(|w| (w[1] - w[0]).length())
            .sum()
    } else {
        (edge.end - edge.start).length().max(1e-9)
    };
    let n = ((len / size * 3.0) as usize).clamp(12, 60);
    let mut st = stations(edge, n, diag);
    let pm = 0.1 * leg_factor * size;
    let margin = 0.1 * leg_factor * size;
    let mut hints = [None, None];
    let mut outlines: Vec<Outline> = Vec::with_capacity(n + 2);
    let mut convex = true;
    for (i, &(e, t)) in st.iter().enumerate() {
        let (o, cx) = section_at(
            part,
            [*f1, *f2],
            e,
            t,
            [*fw1, *fw2],
            size,
            chamfer,
            legs,
            pm,
            &mut hints,
        )?;
        if i == 0 {
            convex = cx;
        } else if cx != convex {
            return Err(FilletError::Degenerate);
        }
        outlines.push(o);
    }
    // At an end closed by a flat face that is not square to the edge, the cutter must reach that
    // face over its whole section: it runs on past the end until it does, and is ended on the
    // face's plane below (else the corner keeps a step)
    let closing = |v: Vec3, outward: Vec3| {
        third_face_normal(part, v, outward, [*f1, *f2])
            .filter(|n3| n3.dot(outward).abs() < 1.0 - 1e-3 && n3.dot(outward) > 1e-6)
    };
    let (v0, v1) = (st[0], st[n - 1]);
    let sections = (outlines[0].clone(), outlines[n - 1].clone());
    for (at_start, (v, t)) in [(true, v0), (false, v1)] {
        let out = if at_start { t * -1.0 } else { t };
        if closed || !convex {
            continue;
        }
        let Some(n3) = closing(v, out) else {
            continue;
        };
        let o = if at_start {
            &outlines[0]
        } else {
            &outlines[outlines.len() - 1]
        };
        // how far the section's own points lie short of the plane, along the edge
        let short = o
            .iter()
            .flatten()
            .map(|&p| (v - p).dot(n3) / n3.dot(out))
            .fold(0.0, f64::max);
        let run = (1.2 * short).min(4.0 * size);
        // (an arc turns: past where it runs level with the face it comes back through its plane)
        let most = match &edge.curve {
            Curve::Circle { frame, radius } => {
                let to_centre = frame.o - v;
                let to_centre = to_centre - frame.z * to_centre.dot(frame.z);
                let level = n3.dot(out).atan2(-n3.dot(unit(to_centre)));
                0.95 * level * radius
            }
            _ => f64::MAX,
        };
        let turns_back = run > most;
        let run = run.min(most);
        if turns_back {
            let d = if run < 1e-3 * size { 0.0 } else { run };
            let (p, t) = super::direct_free::run_on(part, [*f1, *f2], edge, v, out, d, t);
            let mut none = [None, None];
            let last = section_at(
                part,
                [*f1, *f2],
                p,
                t,
                [*fw1, *fw2],
                size,
                chamfer,
                legs,
                pm,
                &mut none,
            );
            let past = |p: &Vec3| (*p - v).dot(n3) > -1e-3 * size;
            if !last.is_ok_and(|(o, _)| o.iter().flatten().all(past)) {
                return Err(FilletError::BadSize);
            }
        }
        if run < margin {
            continue;
        }
        let steps = 4;
        let more: Option<Vec<((Vec3, Vec3), Outline)>> = (1..=steps)
            .map(|k| {
                let d = run * k as f64 / steps as f64;
                let (p, t) = super::direct_free::run_on(part, [*f1, *f2], edge, v, out, d, t);
                let o = section_at(
                    part,
                    [*f1, *f2],
                    p,
                    t,
                    [*fw1, *fw2],
                    size,
                    chamfer,
                    legs,
                    pm,
                    &mut [None, None],
                );
                o.ok().map(|(o, _)| ((p, t), o))
            })
            .collect();
        for (s, o) in more.into_iter().flatten() {
            if at_start {
                st.insert(0, s);
                outlines.insert(0, o);
            } else {
                st.push(s);
                outlines.push(o);
            }
        }
    }
    // what the ball touches is on the part: a section that reaches farther from the edge than
    // the part is large found a foot where a face's surface runs away (two faces next to
    // smooth, a surface past its border)
    let runs_away = |(&(e, _), o): (&(Vec3, Vec3), &Outline)| {
        o.iter().flatten().any(|p| (*p - e).length() > diag)
    };
    if st.iter().zip(&outlines).any(runs_away) {
        return Err(FilletError::Degenerate);
    }
    let n = st.len();
    let (e0, t0) = st[0];
    let (e1, t1) = st[n - 1];
    let build = |lift: bool| -> Result<Part, FilletError> {
        let mut outlines = outlines.clone();
        if closed {
            let first = outlines[0].clone();
            *outlines.last_mut().expect("outlines") = first;
        } else {
            let first = end_section(&outlines[0], e0, t0, -margin, lift);
            let last = end_section(&outlines[n - 1], e1, t1, margin, lift);
            outlines.insert(0, first);
            outlines.push(last);
        }
        let ns = outlines.len();
        // orientation: make the outline run counter-clockwise about the tangent
        let tm = st[n / 2].1;
        let mid = &outlines[ns / 2];
        let ring: Vec<Vec3> = mid.iter().map(|s| s[0]).collect();
        let area: f64 = (0..ring.len())
            .map(|i| ring[i].cross(ring[(i + 1) % ring.len()]).dot(tm))
            .sum();
        if area < 0.0 {
            for o in &mut outlines {
                o.reverse();
                for s in o.iter_mut() {
                    s.reverse();
                }
            }
        }
        let nseg = 5;
        let cap_edges = |o: &Outline| -> Vec<Arc<Edge>> {
            o.iter()
                .map(|s| {
                    let (a, b) = (s[0], s[s.len() - 1]);
                    let curve = if s.len() == 2 {
                        Curve::Line { o: a, dir: b - a }
                    } else {
                        Curve::Polyline(Arc::new(s.clone()))
                    };
                    Arc::new(Edge::new(curve, a, b, true))
                })
                .collect()
        };
        // The sections are cut into spans, each a strip of NURBS bands between two outline
        // sections. A rim that closes on itself is split in two so that no periodic surface (with
        // its seam) is needed: both spans share the first section and the middle one.
        let spans: Vec<(usize, usize)> = if closed {
            vec![(0, ns / 2), (ns / 2, ns - 1)]
        } else {
            vec![(0, ns - 1)]
        };
        let mut bounds: std::collections::HashMap<usize, Vec<Arc<Edge>>> = Default::default();
        for &(a, b) in &spans {
            for r in [a, b] {
                let r = if closed && r == ns - 1 { 0 } else { r };
                bounds.entry(r).or_insert_with(|| cap_edges(&outlines[r]));
            }
        }
        let mut faces = Vec::new();
        for &(a, b) in &spans {
            let rows = &outlines[a..=b];
            let (first, last) = (
                &bounds[&a],
                &bounds[&if closed && b == ns - 1 { 0 } else { b }],
            );
            let h = rows.len() / 2;
            let tm = unit(rows[h + 1][0][0] - rows[h - 1][0][0]);
            // rungs along the sections at each outline vertex
            let mut rungs: Vec<Arc<Edge>> = Vec::new();
            for m in 0..nseg {
                let pts: Vec<Vec3> = rows.iter().map(|o| o[m][0]).collect();
                let curve = interpolate_curve(&pts, 3).map_err(|_| FilletError::Degenerate)?;
                rungs.push(Arc::new(Edge::new(
                    Curve::Nurbs(Arc::new(curve)),
                    pts[0],
                    pts[pts.len() - 1],
                    true,
                )));
            }
            for k in 0..nseg {
                let nv = rows[0][k].len();
                let grid: Vec<Vec3> = rows.iter().flat_map(|o| o[k].iter().copied()).collect();
                let surf = interpolate_surface(&grid, rows.len(), nv, 3, nv.min(4) - 1)
                    .map_err(|_| FilletError::Degenerate)?;
                let surface = Surface::nurbs(surf);
                let mo = &rows[rows.len() / 2][k];
                let (pa, pb) = (mo[0], mo[mo.len() - 1]);
                let probe = mo[mo.len() / 2];
                let (u, v) = surface.inverse(probe, None);
                let outward = (pb - pa).cross(tm);
                let same_sense = surface.normal(u, v).dot(outward) > 0.0;
                faces.push(Face {
                    surface,
                    same_sense,
                    loops: vec![Loop {
                        coedges: vec![
                            co(&first[k], true),
                            co(&rungs[(k + 1) % nseg], true),
                            co(&last[k], false),
                            co(&rungs[k], false),
                        ],
                    }],
                });
            }
        }
        if !closed {
            let (cap0, cap1) = (&bounds[&0], &bounds[&(ns - 1)]);
            for (edges, o, t, sign) in [
                (cap0, &outlines[0], t0, -1.0),
                (cap1, &outlines[ns - 1], t1, 1.0),
            ] {
                let org = o[0][0];
                let x = unit(o[1][0] - o[0][0]);
                let x = unit(x - t * x.dot(t));
                let coedges = if sign > 0.0 {
                    edges.iter().map(|e| co(e, true)).collect()
                } else {
                    edges.iter().rev().map(|e| co(e, false)).collect()
                };
                faces.push(Face {
                    surface: Surface::Plane(Frame::new(org, t * sign, x)),
                    same_sense: true,
                    loops: vec![Loop { coedges }],
                });
            }
        }
        Ok(Part {
            name: "fillet cutter".into(),
            faces,
            ..Default::default()
        })
    };
    let ended = |mut cutter: Part| -> Result<Cutter, FilletError> {
        if convex && !closed {
            for ((v, t), sign) in [(v0, -1.0), (v1, 1.0)] {
                let end = if sign < 0.0 { &sections.0 } else { &sections.1 };
                let short = wall_too_short(part, v, t * sign, [*f1, *f2], end);
                if let Some(n3) = short.or_else(|| closing(v, t * sign)) {
                    let margin = if short.is_some() { 0.0 } else { margin };
                    // an edge that comes back through the face's plane farther on (a long arc):
                    // only what lies past the plane at this end goes
                    let past = |p: Vec3| (p - v).dot(n3) > 0.05 * leg_factor * size;
                    let own = 6.0 * size;
                    let back = |p: Vec3| past(p) && (p - v).length() > own;
                    cutter = if st.iter().any(|(p, _)| back(*p)) {
                        clip_near(&cutter, v, n3, margin, own)?
                    } else {
                        clip_half_space(&cutter, v, n3, margin, diag)?
                    };
                }
            }
        }
        Ok(Cutter {
            part: cutter,
            add: !convex,
        })
    };
    // along an arc between faces of revolution about its axis: exactly a revolved section
    if let (Curve::Circle { frame, .. }, false) = (&edge.curve, closed) {
        if let Some(cutter) = turned_cutter(frame, &st, &outlines, margin, 1e-9 * diag) {
            return ended(cutter);
        }
    }
    // an end section that falls back onto its station (a foot on a curved face lying past the
    // plane of the overhang) pinches a corner of the round face to a point, and a round too large
    // for its faces folds: it meshes into tens of thousands of triangles, and the cut shatters
    // (FTC-06: 200 s; one that serves has a few thousand at most)
    let crumpled = |cutter: &Part| {
        let params = crate::tess::TessParams {
            deflection: diag * 4e-4,
            max_angle: 0.15,
            refine: false,
        };
        let (mesh, _) = crate::tess::tessellate_part(cutter, &params);
        mesh.triangles.len() > 20_000
    };
    // Then its ends are flattened past every point of their stations - only then, as cuts that
    // work are sensitive to the overhang
    let lifted = || -> Result<Cutter, FilletError> {
        if closed {
            return Err(FilletError::Degenerate);
        }
        let cutter = build(true)?;
        if crumpled(&cutter) {
            return Err(FilletError::Degenerate);
        }
        ended(cutter)
    };
    let cutter = build(false)?;
    if crumpled(&cutter) {
        return lifted();
    }
    let cutter = ended(cutter)?;
    let near = |o: &Outline, from: Vec3, t: Vec3, by: f64| {
        o.iter()
            .flatten()
            .any(|&p| (p - from).dot(t) * by.signum() > 0.75 * by.abs())
    };
    let pinched = !closed
        && (near(&outlines[0], e0, t0, -margin) || near(&outlines[n - 1], e1, t1, margin))
        && crumpled(&cutter.part);
    if pinched {
        lifted()
    } else {
        Ok(cutter)
    }
}

/// One edge that is no line rounded or bevelled as a chain by itself (see
/// [`chain_free_fillet`]): a rim that closes on itself in two halves, an open edge as it is.
pub(super) fn lone_strips(
    part: &Part,
    edge_index: usize,
    size: f64,
    across: Across,
) -> Option<Part> {
    let edge = part.edges().get(edge_index)?.clone();
    if matches!(edge.curve, Curve::Line { .. }) {
        return None;
    }
    if (edge.end - edge.start).length() > 1e-9 {
        // (not one that would close in a point: the ball shrinks towards it, and the cutters may
        // yet take the whole ball there)
        let (chain, always) = ([edge], || true);
        return exact_or_sampled(|exact| {
            rolled_chain(
                part,
                &chain,
                &[true],
                false,
                size,
                across,
                Ends::Faces,
                &always,
                exact,
                &Default::default(),
            )
        });
    }
    let (a, b) = edge.range();
    let mid = 0.5 * (a + b);
    let p = edge.curve.point(mid);
    let half = |from, to, a, b| Arc::new(Edge::spanning(edge.curve.clone(), from, to, a, b));
    let halves = [half(edge.start, p, a, mid), half(p, edge.end, mid, b)];
    let mut halved = part.clone();
    for l in halved.faces.iter_mut().flat_map(|f| &mut f.loops) {
        while let Some(at) = (l.coedges.iter()).position(|c| Arc::ptr_eq(&c.edge, &edge)) {
            let forward = l.coedges[at].forward;
            let mut two = halves.clone().map(|e| co(&e, forward));
            if !forward {
                two.reverse();
            }
            l.coedges.splice(at..=at, two);
        }
    }
    chain_free_fillet(&halved, &halves, &[true, true], true, size, across).ok()?
}

/// Round a rim that closes on itself (an elliptical or free-form hole, say) by editing the
/// B-Rep: both faces are trimmed to the ball's contact curves and the rolling-ball surface,
/// as two NURBS strips, takes the place of the edge. Nothing is intersected, so the contact
/// stays tangent. `None` when the edge is not such a rim or the result is not a closed solid.
pub(super) fn closed_rim_fillet(part: &Part, edge_index: usize, size: f64) -> Option<Part> {
    let edges = part.edges();
    let edge = edges.get(edge_index)?;
    if (edge.end - edge.start).length() > 1e-9 || matches!(edge.curve, Curve::Line { .. }) {
        return None;
    }
    let uses = faces_of(part, edge);
    let [(f1, fw1), (f2, fw2)] = uses.as_slice() else {
        return None;
    };
    if f1 == f2 {
        return None;
    }
    // each face must see the rim as a loop of its own (nothing else on that loop)
    for &fi in [f1, f2] {
        let alone = part.faces[fi]
            .loops
            .iter()
            .any(|l| l.coedges.len() == 1 && Arc::ptr_eq(&l.coedges[0].edge, edge));
        if !alone {
            return None;
        }
    }
    let diag = diag_of(part);
    let len: f64 = edge
        .polyline(diag * 5e-4)
        .windows(2)
        .map(|w| (w[1] - w[0]).length())
        .sum();
    let n = ((len / size * 2.0) as usize).clamp(24, 96) & !1;
    let st = stations(edge, n + 1, diag);
    let mut hints = [None, None];
    let mut rows: Vec<Vec<Vec3>> = Vec::with_capacity(n + 1);
    let mut convex = true;
    for (i, &(e, t)) in st.iter().take(n).enumerate() {
        let (o, cx) =
            outline_at(part, [*f1, *f2], e, t, [*fw1, *fw2], size, 0.0, &mut hints).ok()?;
        if i == 0 {
            convex = cx;
        } else if cx != convex {
            return None;
        }
        rows.push(o[2].clone());
    }
    rows.push(rows[0].clone());
    let h = n / 2;
    let line = |pts: Vec<Vec3>| {
        let (a, b) = (pts[0], pts[pts.len() - 1]);
        Arc::new(Edge::new(Curve::Polyline(Arc::new(pts)), a, b, true))
    };
    let pick = |k: usize, r: std::ops::RangeInclusive<usize>| -> Vec<Vec3> {
        r.map(|i| {
            if k == 0 {
                rows[i][0]
            } else {
                rows[i][rows[i].len() - 1]
            }
        })
        .collect()
    };
    // contact curves of each face in two halves, and the two junction arcs
    let c1 = [line(pick(0, 0..=h)), line(pick(0, h..=n))];
    let c2 = [line(pick(1, 0..=h)), line(pick(1, h..=n))];
    let j = [line(rows[0].clone()), line(rows[h].clone())];
    let outward = {
        let mut hint = None;
        let (_, a) = foot(part, *f1, st[0].0, &mut hint);
        let mut hint = None;
        let (_, b) = foot(part, *f2, st[0].0, &mut hint);
        unit(a + b)
    };
    let mut out = part.clone();
    // trim the two faces to their contact curves
    for (fi, fw, c) in [(*f1, *fw1, &c1), (*f2, *fw2, &c2)] {
        let new: Vec<CoEdge> = if fw {
            vec![co(&c[0], true), co(&c[1], true)]
        } else {
            vec![co(&c[1], false), co(&c[0], false)]
        };
        for l in &mut out.faces[fi].loops {
            if l.coedges.len() == 1 && Arc::ptr_eq(&l.coedges[0].edge, edge) {
                l.coedges = new.clone();
            }
        }
    }
    // the two strips of the ball surface
    for (a, b, first, last) in [(0, h, &j[0], &j[1]), (h, n, &j[1], &j[0])] {
        let slab = &rows[a..=b];
        let nv = slab[0].len();
        let grid: Vec<Vec3> = slab.iter().flat_map(|r| r.iter().copied()).collect();
        let surf = interpolate_surface(&grid, slab.len(), nv, 3, nv.min(4) - 1).ok()?;
        let surface = Surface::nurbs(surf);
        let mid = &slab[slab.len() / 2];
        let (u, v) = surface.inverse(mid[mid.len() / 2], None);
        let same_sense = surface.normal(u, v).dot(outward) > 0.0;
        let k = usize::from(a != 0);
        out.faces.push(Face {
            surface,
            same_sense,
            loops: vec![Loop {
                coedges: vec![
                    co(first, true),
                    co(&c2[k], true),
                    co(last, false),
                    co(&c1[k], false),
                ],
            }],
        });
    }
    Some(out)
}

/// Edges of the part with an end at `v`.
fn edges_at(part: &Part, v: Vec3, tol: f64) -> Vec<Arc<Edge>> {
    let mut out: Vec<Arc<Edge>> = Vec::new();
    for f in &part.faces {
        for l in &f.loops {
            for ce in &l.coedges {
                let e = &ce.edge;
                if ((e.start - v).length() < tol || (e.end - v).length() < tol)
                    && !out.iter().any(|o| Arc::ptr_eq(o, e))
                {
                    out.push(e.clone());
                }
            }
        }
    }
    out
}

/// The direction in which `e` leaves its end `v`.
fn leaving(e: &Edge, v: Vec3, tol: f64) -> Vec3 {
    let (t0, t1) = e.end_tangents();
    unit(if (e.start - v).length() < tol {
        t0
    } else {
        t1 * -1.0
    })
}

/// The way from `a` to `b` in as many points as a ball's arc has.
fn in_steps(a: Vec3, b: Vec3) -> Vec<Vec3> {
    let n = arc_samples() + 1;
    let at = |i: usize| {
        if i == n {
            b
        } else {
            a + (b - a) * (i as f64 / n as f64)
        }
    };
    (0..=n).map(at).collect()
}

/// How far `p` is from the nearest of `rims`.
fn room(p: Vec3, rims: &[Arc<Edge>]) -> f64 {
    rims.iter()
        .map(|e| {
            let (a, b) = e.range();
            let (lo, hi) = (a.min(b), a.max(b));
            let mut t = e.curve.inverse(p);
            if let Some(period) = e.curve.period() {
                t = lo + (t - lo).rem_euclid(period);
            }
            let ends = (e.start - p).length().min((e.end - p).length());
            if (lo..=hi).contains(&t) {
                ends.min((e.curve.point(t) - p).length())
            } else {
                ends
            }
        })
        .fold(f64::MAX, f64::min)
}

/// Whether a ball of `size` rolled along the edge touches both its faces inside them (or on a
/// neighbour that continues one smoothly) at most of a few stations clear of the ends. A ball
/// far too big for a face reaches past its other edges all along, and a cutter built from the
/// two faces carves whatever lies beyond: NIST FTC-09 (a plate 0.12 thick) lost 5–9 % of its
/// volume to 'fillets' of 1 on its rims. A round running off its face only here and there (the
/// rim of a hole in a hexagonal plate, past the flats) is left to the cutter. Stations where
/// the ball cannot be placed do not count.
pub(super) fn ball_fits(part: &Part, edge_index: usize, size: f64, chamfer: bool) -> bool {
    fits(part, edge_index, size, chamfer, None)
}

/// [`ball_fits`] for a chamfer not alike on both faces.
pub(super) fn bevel_fits(part: &Part, edge_index: usize, size: f64, legs: Option<Legs>) -> bool {
    fits(part, edge_index, size, true, legs)
}

/// The points of the two faces of `edge` that lie `wide` away from its point `at` (and the way it
/// runs there), square to it.
pub(super) fn bevel_feet(
    part: &Part,
    edge: &Arc<Edge>,
    at: (Vec3, Vec3),
    wide: [f64; 2],
) -> Option<[Vec3; 2]> {
    let [(f1, fw1), (f2, fw2)] = faces_of(part, edge)[..] else {
        return None;
    };
    let mut hints = [None, None];
    let made = super::direct_free::bevel(part, [f1, f2], at.0, at.1, [fw1, fw2], wide, &mut hints)?;
    Some(made.1)
}

fn fits(part: &Part, edge_index: usize, size: f64, chamfer: bool, legs: Option<Legs>) -> bool {
    let edges = part.edges();
    let Some(edge) = edges.get(edge_index) else {
        return true;
    };
    let uses = faces_of(part, edge);
    let [(f1, fw1), (f2, fw2)] = uses.as_slice() else {
        return true;
    };
    if f1 == f2 || size.is_nan() || size <= 0.0 {
        return true;
    }
    let diag = diag_of(part);
    let st = stations(edge, 9, diag);
    let mut hints = [None, None];
    let mut outlines: HashMap<usize, Option<outline::Outline>> = HashMap::new();
    let (mut placed, mut off) = (0, [0, 0]);
    for &(e, t) in &st[1..st.len() - 1] {
        let Ok((o, _)) = section_at(
            part,
            [*f1, *f2],
            e,
            t,
            [*fw1, *fw2],
            size,
            chamfer,
            legs,
            0.0,
            &mut hints,
        ) else {
            continue;
        };
        placed += 1;
        let arc = &o[2];
        for (k, (f, q)) in [(*f1, arc[0]), (*f2, arc[arc.len() - 1])]
            .into_iter()
            .enumerate()
        {
            if !touches_inside(part, f, q, size, diag, &mut outlines) {
                off[k] += 1;
            }
        }
    }
    off.iter().all(|&n| 2 * n <= placed)
}

/// Whether a cutter serves for the chain of `edges` (one edge, or several running on smoothly):
/// it touches nothing it must not ([`strays`]), and its flat ends close the faces there.
pub(super) fn cutter_serves(
    part: &Part,
    edges: &[Arc<Edge>],
    size: f64,
    chamfer: bool,
) -> Result<(), FilletError> {
    serves(part, edges, size, chamfer, &|_| None)
}

/// How a chamfer lies on the two faces of an edge (`None`: alike on both).
type LegsOf<'a> = &'a dyn Fn(&Arc<Edge>) -> Option<Legs>;

/// [`cutter_serves`] for a chamfer not alike on both faces.
pub(super) fn serves(
    part: &Part,
    edges: &[Arc<Edge>],
    size: f64,
    chamfer: bool,
    legs: LegsOf,
) -> Result<(), FilletError> {
    let ends = open_ends(part, edges);
    if strays(part, edges, &ends, size, chamfer, legs) {
        return Err(FilletError::BadSize);
    }
    if ends
        .iter()
        .any(|e| !e.closes_flat(part, size, chamfer, legs))
    {
        return Err(FilletError::NotStraight);
    }
    Ok(())
}

/// Where a chain ends: at `v`, going on along the unit `out`, `t` the edge's own direction.
struct OpenEnd {
    edge: Arc<Edge>,
    v: Vec3,
    out: Vec3,
    t: Vec3,
    /// The two faces of the edge there, with the sense they run it in.
    own: [(usize, bool); 2],
    /// The other faces with a corner there.
    third: Vec<usize>,
    /// The plane a cutter that takes away is ended on.
    plane: Option<Vec3>,
}

fn open_ends(part: &Part, edges: &[Arc<Edge>]) -> Vec<OpenEnd> {
    let diag = diag_of(part);
    let tol = 1e-7 * diag;
    let near = |p: Vec3, q: Vec3| (p - q).length() < tol;
    let mut out = Vec::new();
    for e in edges {
        let uses = faces_of(part, e);
        let [a, b] = uses.as_slice() else {
            continue;
        };
        let (ts, te) = e.end_tangents();
        for (v, t, on) in [(e.start, ts, ts * -1.0), (e.end, te, te)] {
            let ends = edges.iter().flat_map(|x| [x.start, x.end]);
            if ends.filter(|p| near(*p, v)).count() > 1 {
                continue;
            }
            let at = |fi: &usize| {
                let mut rims = part.faces[*fi].loops.iter().flat_map(|l| &l.coedges);
                rims.any(|c| near(c.edge.start, v) || near(c.edge.end, v))
            };
            let others = (0..part.faces.len()).filter(|fi| *fi != a.0 && *fi != b.0);
            out.push(OpenEnd {
                edge: e.clone(),
                v,
                out: on,
                t,
                own: [*a, *b],
                third: others.filter(at).collect(),
                plane: third_face_normal(part, v, on, [a.0, b.0])
                    .filter(|n| n.dot(on).abs() > 1e-6),
            });
        }
    }
    out
}

impl OpenEnd {
    /// Whether a cutter ended flat here (square to the edge, or on [`OpenEnd::plane`]) ends on
    /// the face there: neither short of it nor past it.
    fn closes_flat(&self, part: &Part, size: f64, chamfer: bool, legs: LegsOf) -> bool {
        let [third] = self.third[..] else {
            return true;
        };
        let (faces, fw) = (self.own.map(|u| u.0), self.own.map(|u| u.1));
        let mut hints = [None, None];
        let at = section_at(
            part,
            faces,
            self.v,
            self.t,
            fw,
            size,
            chamfer,
            legs(&self.edge),
            0.0,
            &mut hints,
        );
        let Ok((o, convex)) = at else {
            return true;
        };
        let (_, n) = foot(part, third, self.v, &mut None);
        let facing = n.dot(self.out);
        if facing.abs() < 0.1 {
            return true;
        }
        let arc = &o[2];
        let slack = 0.03 * size;
        [arc[0], arc[arc.len() / 2], arc[arc.len() - 1]]
            .into_iter()
            .all(|p| {
                let p = match self.plane {
                    Some(n) if convex => p - self.out * ((p - self.v).dot(n) / n.dot(self.out)),
                    _ => p,
                };
                let (q, m) = foot(part, third, p, &mut None);
                let off = (p - q).dot(m);
                // (a cut may go on into the open, and a fill into material)
                match (convex, facing > 0.0) {
                    (true, true) => off > -slack,
                    (false, false) => off < slack,
                    _ => off.abs() < slack,
                }
            })
    }
}

/// Whether a cutter's boolean did what it was for: at places along `edges`, clear of the ends
/// of the row, the middle of the corner the round (or the chamfer) takes off is out of `done`,
/// or that of the corner it fills in is within. A boolean can give a closed solid with the cut
/// left out for the better part (a chamfer along a rim of NIST STC-06).
pub(super) fn cutter_served(
    part: &Part,
    done: &Part,
    edges: &[Arc<Edge>],
    size: f64,
    chamfer: bool,
) -> bool {
    served(part, done, edges, size, chamfer, None)
}

/// [`cutter_served`] for a chamfer not alike on both faces.
pub(super) fn bevel_served(
    part: &Part,
    done: &Part,
    edges: &[Arc<Edge>],
    size: f64,
    legs: Legs,
) -> bool {
    served(part, done, edges, size, true, Some(legs))
}

fn served(
    part: &Part,
    done: &Part,
    edges: &[Arc<Edge>],
    size: f64,
    chamfer: bool,
    legs: Option<Legs>,
) -> bool {
    let diag = diag_of(part);
    let p = crate::tess::TessParams::for_part(done);
    let p = crate::tess::TessParams {
        deflection: p.deflection.min(0.03 * size),
        ..p
    };
    let solid = nurbix_mesh::tree::Tree::new(&crate::tess::tessellate_part(done, &p).0);
    let ends: Vec<Vec3> = open_ends(part, edges).iter().map(|e| e.v).collect();
    for edge in edges {
        let uses = faces_of(part, edge);
        let [(f1, fw1), (f2, fw2)] = uses.as_slice() else {
            continue;
        };
        if f1 == f2 {
            continue;
        }
        let path = Path::new(edge.polyline(diag * 5e-4), false);
        let n = ((path.total() / size).ceil() as usize).clamp(4, 40) & !1;
        let st = stations(edge, n + 1, diag);
        let mut hints = [None, None];
        for (k, &(e, t)) in st.iter().enumerate().take(n).skip(1) {
            if k != n / 2 && ends.iter().any(|v| (*v - e).length() < 2.0 * size) {
                continue;
            }
            let (faces, fw) = ([*f1, *f2], [*fw1, *fw2]);
            let Ok((o, convex)) =
                section_at(part, faces, e, t, fw, size, chamfer, legs, 0.0, &mut hints)
            else {
                continue;
            };
            let arc = &o[2];
            let mid = match arc[..] {
                [a, b] => (a + b) * 0.5,
                _ => arc[arc.len() / 2],
            };
            // (an edge almost flat has no corner to speak of)
            if (mid - e).length() < 0.15 * size {
                continue;
            }
            if solid.inside(e + (mid - e) * 0.5) == convex {
                if super::trace() {
                    eprintln!("cutter_served: not at {e:?}");
                }
                return false;
            }
        }
    }
    true
}

/// Places beside `edge`, close to its ends, that its round (or its chamfer) takes off, or, where
/// `false`, fills in, as far as its two faces tell.
pub(super) fn by_the_ends(part: &Part, edge: &Edge, size: f64, chamfer: bool) -> Vec<(Vec3, bool)> {
    let uses = part.faces.iter().enumerate().flat_map(|(f, face)| {
        let of = face.loops.iter().flat_map(|l| &l.coedges);
        of.filter(|c| std::ptr::eq(&*c.edge, edge))
            .map(move |c| (f, c.forward))
    });
    let [(f1, fw1), (f2, fw2)] = uses.collect::<Vec<_>>()[..] else {
        return Vec::new();
    };
    let (a, b) = edge.range();
    let long = Path::new(edge.polyline(diag_of(part) * 5e-4), false).total();
    let mut hints = [None, None];
    let mut out = Vec::new();
    for k in [0.1, 0.3, 0.6, 1.0] {
        let part_of = k * size / long;
        if part_of > 0.5 || f1 == f2 {
            break;
        }
        for t in [a + (b - a) * part_of, b - (b - a) * part_of] {
            let (e, way) = (edge.curve.point(t), edge.curve.tangent(t));
            let way = unit(way) * (b - a).signum();
            let of = [fw1, fw2];
            let section = section_at(
                part,
                [f1, f2],
                e,
                way,
                of,
                size,
                chamfer,
                None,
                0.0,
                &mut hints,
            );
            let Ok((o, convex)) = section else { continue };
            let arc = &o[2];
            let mid = match arc[..] {
                [a, b] => (a + b) * 0.5,
                _ => arc[arc.len() / 2],
            };
            if (mid - e).length() > 0.15 * size {
                out.extend([0.5, 0.8].map(|deep| (e + (mid - e) * deep, convex)));
            }
        }
    }
    out
}

/// Whether `done` is `part` with material only taken off, or only filled in, next to `edges`:
/// the round (or chamfer) of a chain does one of them. Where one cutter after the other goes
/// through triangles, the second can stumble over the slivers the first has left at their
/// joint and leave a flap in the open (found on the NIST test parts FTC-06 and STC-06).
pub(super) fn one_way(part: &Part, done: &Part, edges: &[Arc<Edge>], size: f64) -> bool {
    let diag = diag_of(part);
    let fine = (0.005 * size).max(1e-5 * diag);
    let mesh = |p: &Part| {
        let t = crate::tess::TessParams::for_part(p);
        let t = crate::tess::TessParams {
            deflection: t.deflection.min(fine),
            ..t
        };
        crate::tess::tessellate_part(p, &t).0
    };
    let (old, new) = rayon::join(|| mesh(part), || mesh(done));
    let tree = nurbix_mesh::tree::Tree::new;
    let (before, after) = rayon::join(|| tree(&old), || tree(&new));
    let clear = (0.02 * size).max(4.0 * fine);
    let mut seed = 0x9e37_79b9_7f4a_7c15_u64;
    let mut random = || {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        (seed >> 11) as f64 / (1u64 << 52) as f64 - 1.0
    };
    let mut places = Vec::new();
    for edge in edges {
        let path = Path::new(edge.polyline(5e-4 * diag), false);
        let n = ((path.total() / size).ceil() as usize).clamp(2, 24);
        for (k, (e, _)) in stations(edge, n + 1, diag).into_iter().enumerate() {
            // (the joints and the ends are where it goes wrong)
            let many = if k == 0 || k == n { 160 } else { 24 };
            for _ in 0..many {
                let d = Vec3::new(random(), random(), random());
                places.push(e + d * (1.1 * size));
            }
        }
    }
    let far = |t: &nurbix_mesh::tree::Tree, q: Vec3| t.near(q, 0.0, clear).is_empty();
    let changed = |added: bool| {
        places.par_iter().any(|&q| {
            let (was, is) = (before.inside(q), after.inside(q));
            was != is && is == added && far(&before, q) && far(&after, q)
        })
    };
    // and the new solid's own surface next to the edges: in the old one where material went,
    // out of it where some came
    let boxes: Vec<(Vec3, Vec3)> = (edges.iter())
        .map(|e| {
            let m = Vec3::new(1.0, 1.0, 1.0) * (1.5 * size);
            let (lo, hi) = e.extent();
            (lo - m, hi + m)
        })
        .collect();
    let beside = |q: Vec3| {
        let within = |(lo, hi): &(Vec3, Vec3)| {
            (lo.x..hi.x).contains(&q.x)
                && (lo.y..hi.y).contains(&q.y)
                && (lo.z..hi.z).contains(&q.z)
        };
        boxes.iter().any(within)
    };
    let surface = |added: bool| {
        new.triangles.par_iter().any(|t| {
            let [a, b, c] = t.map(|i| new.vertices[i as usize]);
            let near = |q: &Vec3| beside(*q) && far(&before, *q) && before.inside(*q) != added;
            let middles = [(a + b) * 0.5, (b + c) * 0.5, (c + a) * 0.5];
            let third = (a + b + c) * (1.0 / 3.0);
            [a, b, c, third].iter().chain(&middles).any(near)
        })
    };
    let (added, taken) = (
        surface(true) || changed(true),
        surface(false) || changed(false),
    );
    !(added && taken)
}

/// Whether a cutter made for the chain of `edges` would change what it must not: somewhere
/// along it the ball touches a face past that face's border, and there a cut goes into other
/// material (a boss standing on the face), or a fill hangs over nothing (a pocket's mouth).
/// Where a cut runs out into the open, or a fill into material, it does no harm.
fn strays(
    part: &Part,
    edges: &[Arc<Edge>],
    ends: &[OpenEnd],
    size: f64,
    chamfer: bool,
    legs: LegsOf,
) -> bool {
    let diag = diag_of(part);
    let fine = (diag * 5e-4).min(0.01 * size);
    let slack = 0.03 * size;
    let mut outlines: HashMap<usize, Option<outline::Outline>> = HashMap::new();
    let mut solid: Option<nurbix_mesh::tree::Tree> = None;
    for edge in edges {
        let uses = faces_of(part, edge);
        let [(f1, fw1), (f2, fw2)] = uses.as_slice() else {
            continue;
        };
        if f1 == f2 {
            continue;
        }
        let lengths = edge.polyline(diag * 5e-4);
        let long: f64 = lengths.windows(2).map(|w| (w[1] - w[0]).length()).sum();
        let n = ((long / (0.2 * size)).ceil() as usize).clamp(8, 96) + 1;
        let st = stations(edge, n, diag);
        let own = legs(edge);
        let mut hints = [None, None];
        for &(e, t) in &st[1..n - 1] {
            let (faces, fw) = ([*f1, *f2], [*fw1, *fw2]);
            let Ok((o, convex)) =
                section_at(part, faces, e, t, fw, size, chamfer, own, 0.0, &mut hints)
            else {
                continue;
            };
            let arc = &o[2];
            for (fi, q) in [(*f1, arc[0]), (*f2, arc[arc.len() - 1])] {
                let face = &part.faces[fi];
                let outline = outlines
                    .entry(fi)
                    .or_insert_with(|| crate::tess::face_outline(face, fine));
                let on = |o: &outline::Outline| crate::tess::outline_contains(face, o, q);
                if outline.as_ref().is_none_or(on) {
                    continue;
                }
                let rims: Vec<Arc<Edge>> = face
                    .loops
                    .iter()
                    .flat_map(|l| l.coedges.iter().map(|c| c.edge.clone()))
                    .collect();
                if room(q, &rims) < slack {
                    continue;
                }
                // (a cut is ended on the plane of the face there; a fill is not)
                let past = |end: &OpenEnd| {
                    let side = |p: Vec3| end.plane.map(|n| (p - end.v).dot(n) > 0.0);
                    side(q) != side(e)
                };
                if convex && ends.iter().any(past) {
                    continue;
                }
                let (_, normal) = foot(part, fi, q, &mut None);
                let solid = solid.get_or_insert_with(|| {
                    let p = crate::tess::TessParams {
                        deflection: fine,
                        ..crate::tess::TessParams::for_part(part)
                    };
                    nurbix_mesh::tree::Tree::new(&crate::tess::tessellate_part(part, &p).0)
                });
                let probe = q + normal * if convex { slack } else { -slack };
                if solid.inside(probe) == convex {
                    if super::trace() {
                        eprintln!("strays: at {e:?} the ball touches face {fi} past it, at {q:?}");
                    }
                    return true;
                }
            }
        }
    }
    false
}

fn touches_inside(
    part: &Part,
    fi: usize,
    q: Vec3,
    size: f64,
    diag: f64,
    outlines: &mut HashMap<usize, Option<outline::Outline>>,
) -> bool {
    let mut on = |gi: usize| {
        let g = &part.faces[gi];
        outlines
            .entry(gi)
            .or_insert_with(|| crate::tess::face_outline(g, diag * 5e-4))
            .as_ref()
            .is_none_or(|o| crate::tess::outline_contains(g, o, q))
    };
    if on(fi) {
        return true;
    }
    let face = &part.faces[fi];
    let rims: Vec<Arc<Edge>> = face
        .loops
        .iter()
        .flat_map(|l| l.coedges.iter().map(|c| c.edge.clone()))
        .collect();
    let near = 1e-3 * size;
    if room(q, &rims) < near {
        return true;
    }
    let (_, n) = foot(part, fi, q, &mut None);
    let smooth = 2f64.to_radians().cos();
    (0..part.faces.len()).any(|gi| {
        gi != fi && rims.iter().any(|e| face_has(part, gi, e)) && {
            let (p, m) = foot(part, gi, q, &mut None);
            (p - q).length() < near && m.dot(n) > smooth && on(gi)
        }
    })
}

fn face_has(part: &Part, fi: usize, e: &Arc<Edge>) -> bool {
    part.faces[fi]
        .loops
        .iter()
        .any(|l| l.coedges.iter().any(|c| Arc::ptr_eq(&c.edge, e)))
}

/// One end of a fillet edge: the two neighbouring edges that run on into the faces, and the
/// third face that closes the corner.
struct FilletEnd {
    e1: Arc<Edge>,
    e2: Arc<Edge>,
    third: usize,
    /// Where two faces close the end, meeting in an edge from the vertex: that edge and the
    /// face beside `e2` (`third` is then the one beside `e1`).
    split: Option<(Arc<Edge>, usize)>,
}

fn fillet_end(
    part: &Part,
    edge: &Arc<Edge>,
    v: Vec3,
    f1: usize,
    f2: usize,
    tol: f64,
) -> Option<FilletEnd> {
    let inc = edges_at(part, v, tol);
    if inc.len() != 3 {
        return None;
    }
    let others: Vec<&Arc<Edge>> = inc.iter().filter(|e| !Arc::ptr_eq(e, edge)).collect();
    let (a, b) = (others[0], others[1]);
    let (e1, e2) = match (face_has(part, f1, a), face_has(part, f1, b)) {
        (true, false) => (a, b),
        (false, true) => (b, a),
        _ => return None,
    };
    if !face_has(part, f2, e2) || face_has(part, f2, e1) {
        return None;
    }
    let third = (0..part.faces.len())
        .find(|&fi| fi != f1 && fi != f2 && face_has(part, fi, e1) && face_has(part, fi, e2))?;
    Some(FilletEnd {
        e1: e1.clone(),
        e2: e2.clone(),
        third,
        split: None,
    })
}

/// [`fillet_end`] at a vertex of four edges: the edge ends against two faces that meet in
/// the fourth edge (a corner cut off by two bevels, the tip of a roof).
fn fillet_end_two(
    part: &Part,
    edge: &Arc<Edge>,
    v: Vec3,
    f1: usize,
    f2: usize,
    tol: f64,
) -> Option<FilletEnd> {
    let inc = edges_at(part, v, tol);
    if inc.len() != 4 {
        return None;
    }
    let others: Vec<&Arc<Edge>> = inc.iter().filter(|e| !Arc::ptr_eq(e, edge)).collect();
    let pick = |in1: bool, in2: bool| {
        let mut found = others
            .iter()
            .filter(|e| face_has(part, f1, e) == in1 && face_has(part, f2, e) == in2);
        let e = found.next()?;
        found.next().is_none().then(|| (*e).clone())
    };
    let (e1, e2, e3) = (pick(true, false)?, pick(false, true)?, pick(false, false)?);
    let beside = |a: &Arc<Edge>, not: usize| {
        (0..part.faces.len())
            .find(|&fi| fi != not && face_has(part, fi, a) && face_has(part, fi, &e3))
    };
    let (third, second) = (beside(&e1, f1)?, beside(&e2, f2)?);
    if third == second {
        return None;
    }
    Some(FilletEnd {
        e1,
        e2,
        third,
        split: Some((e3, second)),
    })
}

/// `e` with the end at `v` moved to `to` (same curve; a polyline keeps only its points between
/// the new ends — its edges always run its whole length).
fn cut_edge(e: &Arc<Edge>, v: Vec3, to: Vec3, tol: f64) -> Option<Arc<Edge>> {
    let (s, t) = if (e.start - v).length() < tol {
        (to, e.end)
    } else {
        (e.start, to)
    };
    if (s - t).length() < 1e-6 {
        return None;
    }
    let curve = match &e.curve {
        Curve::Polyline(p) => {
            let (a, b) = (along_polyline(p, s), along_polyline(p, t));
            let (lo, hi, first, last) = if a <= b { (a, b, s, t) } else { (b, a, t, s) };
            let mut pts = vec![first];
            pts.extend(
                p.iter()
                    .enumerate()
                    .filter(|&(k, _)| k as f64 > lo + 1e-9 && (k as f64) < hi - 1e-9)
                    .map(|(_, q)| *q),
            );
            pts.push(last);
            Curve::Polyline(Arc::new(pts))
        }
        c => c.clone(),
    };
    Some(Arc::new(Edge::new(curve, s, t, e.same_sense())))
}

/// The edge `e` between two `faces`, one end of it `v` moved on to `q` (no farther than `most`):
/// `None` where the way there leaves the first face. A line or a conic is taken on as it is, any
/// other curve along the crossing of the two surfaces (the second face's in `grown`, taken on
/// past its borders).
#[allow(clippy::too_many_arguments)]
fn taken_on(
    part: &Part,
    grown: &Part,
    faces: [usize; 2],
    e: &Edge,
    v: Vec3,
    q: Vec3,
    most: f64,
    tol: f64,
) -> Option<Arc<Edge>> {
    let far = (q - v).length();
    if far > most {
        return None;
    }
    let diag = diag_of(part);
    let (face, other) = (&part.faces[faces[0]], &grown.faces[faces[1]]);
    let plain = !matches!(e.curve, Curve::Nurbs(_) | Curve::Polyline(_));
    let onto = |p: Vec3| match plain {
        true => Some(e.curve.point(e.curve.inverse(p))),
        false => crate::ssi::onto_both(p, &face.surface, &other.surface, 0.01 * tol)
            .filter(|x| (*x - p).length() < 0.5 * far),
    };
    let way: Vec<Vec3> = [0.25, 0.5, 0.75, 1.0]
        .iter()
        .map(|x| onto(v + (q - v) * *x))
        .collect::<Option<_>>()?;
    let outline = crate::tess::face_outline(face, (0.01 * far).min(5e-4 * diag))?;
    let on = |p: &Vec3| crate::tess::outline_contains(face, &outline, *p);
    if !way.iter().all(on) {
        return None;
    }
    let at_start = (e.start - v).length() < tol;
    let end = way[3];
    if plain {
        let (a, b) = if at_start {
            (end, e.end)
        } else {
            (e.start, end)
        };
        return Some(Arc::new(Edge::new(e.curve.clone(), a, b, e.same_sense())));
    }
    let (a, b) = e.range();
    let own = (0..=24).map(|i| match i {
        0 => e.start,
        24 => e.end,
        _ => e.curve.point(a + (b - a) * i as f64 / 24.0),
    });
    let pts: Vec<Vec3> = match at_start {
        true => way.iter().rev().copied().chain(own).collect(),
        false => own.chain(way.iter().copied()).collect(),
    };
    let long = super::plain::crossing(&pts, &face.surface, &other.surface, tol, diag);
    Some(long)
}

/// Where along the polyline `p` its point nearest `q` lies: segment index plus the fraction.
fn along_polyline(p: &[Vec3], q: Vec3) -> f64 {
    let mut best = (f64::MAX, 0.0);
    for (k, w) in p.windows(2).enumerate() {
        let d = w[1] - w[0];
        let len2 = d.dot(d);
        let u = if len2 > 0.0 {
            ((q - w[0]).dot(d) / len2).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let dist = (w[0] + d * u - q).length();
        if dist < best.0 {
            best = (dist, k as f64 + u);
        }
    }
    best.1
}

/// Round an open edge between two faces by editing the B-Rep: the faces are trimmed to the
/// ball's contact curves, the rolling-ball surface (one NURBS strip) takes the edge's place,
/// and each end closes in the planar third face, which loses a corner to the end section.
/// `None` when an end is not a plain three-face corner on a plane roughly perpendicular to the
/// edge, or when the result is not a closed solid.
pub(super) fn open_edge_fillet(part: &Part, edge_index: usize, size: f64) -> Option<Part> {
    let edges = part.edges();
    let edge = edges.get(edge_index)?;
    // straight edges keep the analytic cutters
    if (edge.end - edge.start).length() < 1e-9 || matches!(edge.curve, Curve::Line { .. }) {
        return None;
    }
    let uses = faces_of(part, edge);
    let [(f1, fw1), (f2, fw2)] = uses.as_slice() else {
        return None;
    };
    if f1 == f2 {
        return None;
    }
    let diag = diag_of(part);
    let tol = 1e-7 * diag.max(1.0);
    let planar =
        |e: FilletEnd| matches!(part.faces[e.third].surface, Surface::Plane(_)).then_some(e);
    let end0 = fillet_end(part, edge, edge.start, *f1, *f2, tol).and_then(planar)?;
    let end1 = fillet_end(part, edge, edge.end, *f1, *f2, tol).and_then(planar)?;
    if end0.third == end1.third
        || Arc::ptr_eq(&end0.e1, &end1.e1)
        || Arc::ptr_eq(&end0.e2, &end1.e2)
    {
        return None;
    }
    let len: f64 = edge
        .polyline(diag * 5e-4)
        .windows(2)
        .map(|w| (w[1] - w[0]).length())
        .sum();
    let n = ((len / size * 2.0) as usize).clamp(16, 80);
    let st = stations(edge, n + 1, diag);
    let mut hints = [None, None];
    let mut rows: Vec<Vec<Vec3>> = Vec::with_capacity(n + 1);
    let mut convex = true;
    for (i, &(e, t)) in st.iter().enumerate() {
        let (o, cx) =
            outline_at(part, [*f1, *f2], e, t, [*fw1, *fw2], size, 0.0, &mut hints).ok()?;
        if i == 0 {
            convex = cx;
        } else if cx != convex {
            return None;
        }
        rows.push(o[2].clone());
    }
    // the end sections must lie in the third planes (up to a small tilt) to be snapped there
    for (end, (_, t)) in [(&end0, st[0]), (&end1, st[n])] {
        let Surface::Plane(fr) = &part.faces[end.third].surface else {
            return None;
        };
        if fr.z.dot(t).abs() < 0.97 {
            return None;
        }
    }
    // snap the end contact points onto the old edges that continue them
    let on_edge = |e: &Arc<Edge>, p: Vec3| -> Option<Vec3> {
        if e.curve.period().is_some() {
            return None;
        }
        let t = e.curve.inverse(p);
        let q = e.curve.point(t);
        ((q - p).length() < 0.3 * size).then_some(q)
    };
    let last = rows.len() - 1;
    let ends = [(&end0, 0usize, edge.start), (&end1, last, edge.end)];
    let mut cuts: Vec<(Arc<Edge>, Arc<Edge>)> = Vec::new();
    for &(end, r, v) in &ends {
        let w = rows[r].len() - 1;
        let p1 = on_edge(&end.e1, rows[r][0])?;
        let p2 = on_edge(&end.e2, rows[r][w])?;
        rows[r][0] = p1;
        rows[r][w] = p2;
        cuts.push((end.e1.clone(), cut_edge(&end.e1, v, p1, tol)?));
        cuts.push((end.e2.clone(), cut_edge(&end.e2, v, p2, tol)?));
    }
    let line = |pts: Vec<Vec3>| {
        let (a, b) = (pts[0], pts[pts.len() - 1]);
        Arc::new(Edge::new(Curve::Polyline(Arc::new(pts)), a, b, true))
    };
    let c1 = line(rows.iter().map(|r| r[0]).collect());
    let c2 = line(rows.iter().map(|r| r[r.len() - 1]).collect());
    let j = [line(rows[0].clone()), line(rows[last].clone())];
    let outward = {
        let mut hint = None;
        let (_, a) = foot(part, *f1, st[n / 2].0, &mut hint);
        let mut hint = None;
        let (_, b) = foot(part, *f2, st[n / 2].0, &mut hint);
        unit(a + b)
    };
    let nv = rows[0].len();
    let grid: Vec<Vec3> = rows.iter().flat_map(|r| r.iter().copied()).collect();
    let surf = interpolate_surface(&grid, rows.len(), nv, 3, nv.min(4) - 1).ok()?;
    let surface = Surface::nurbs(surf);
    let mid = &rows[rows.len() / 2];
    let (u, v) = surface.inverse(mid[mid.len() / 2], None);
    let same_sense = surface.normal(u, v).dot(outward) > 0.0;

    let mut out = part.clone();
    // 1. shortened neighbours everywhere they occur
    for f in &mut out.faces {
        for l in &mut f.loops {
            for ce in &mut l.coedges {
                if let Some((_, new)) = cuts.iter().find(|(old, _)| Arc::ptr_eq(old, &ce.edge)) {
                    ce.edge = new.clone();
                }
            }
        }
    }
    // 2. the two faces switch from the edge to their contact curves
    for (fi, fw, c) in [(*f1, *fw1, &c1), (*f2, *fw2, &c2)] {
        for l in &mut out.faces[fi].loops {
            for ce in &mut l.coedges {
                if Arc::ptr_eq(&ce.edge, edge) {
                    *ce = co(c, fw);
                }
            }
        }
    }
    // 3. each third face gains the end section between the two shortened edges
    let mut strip_flags = [true, true];
    for (k, &(end, _, _)) in ends.iter().enumerate() {
        let new1 = cuts
            .iter()
            .find(|(o, _)| Arc::ptr_eq(o, &end.e1))
            .map(|c| c.1.clone())?;
        let new2 = cuts
            .iter()
            .find(|(o, _)| Arc::ptr_eq(o, &end.e2))
            .map(|c| c.1.clone())?;
        let p1 = rows[if k == 0 { 0 } else { last }][0];
        let mut done = false;
        for l in &mut out.faces[end.third].loops {
            let m = l.coedges.len();
            for i in 0..m {
                let (a, b) = (&l.coedges[i], &l.coedges[(i + 1) % m]);
                let tail = if a.forward { a.edge.end } else { a.edge.start };
                let ok = (Arc::ptr_eq(&a.edge, &new1) && Arc::ptr_eq(&b.edge, &new2))
                    || (Arc::ptr_eq(&a.edge, &new2) && Arc::ptr_eq(&b.edge, &new1));
                if ok {
                    let forward = (tail - p1).length() < 1e-9;
                    l.coedges.insert(i + 1, co(&j[k], forward));
                    strip_flags[k] = !forward;
                    done = true;
                    break;
                }
            }
            if done {
                break;
            }
        }
        if !done {
            return None;
        }
    }
    // the strip's loop: its end sections must run opposite to the third faces' use of them
    let coedges = if strip_flags[0] {
        vec![
            co(&j[0], true),
            co(&c2, true),
            co(&j[1], false),
            co(&c1, false),
        ]
    } else {
        vec![
            co(&c1, true),
            co(&j[1], true),
            co(&c2, false),
            co(&j[0], false),
        ]
    };
    if strip_flags[0] == strip_flags[1] {
        // the strip must use its two end sections in opposite senses
        return None;
    }
    out.faces.push(Face {
        surface,
        same_sense,
        loops: vec![Loop { coedges }],
    });
    Some(out)
}

/// One edge of a chain: whether the travel runs along it, its faces on the chain's two sides
/// and whether each of those faces' loops runs with the travel there.
struct Link {
    edge: Arc<Edge>,
    along: bool,
    faces: [usize; 2],
    with: [bool; 2],
}

/// Whether the faces of `l` keep one section all along its edge: a line between planes and
/// cylinders along it (to a model's slack in direction).
fn prismatic(part: &Part, l: &Link) -> bool {
    let Curve::Line { dir, .. } = &l.edge.curve else {
        return false;
    };
    let d = unit(*dir);
    l.faces.iter().all(|&f| match &part.faces[f].surface {
        Surface::Plane(fr) => unit(fr.z).dot(d).abs() < 1e-6,
        Surface::Cylinder { frame, .. } => unit(frame.z).cross(d).length() < 1e-6,
        _ => false,
    })
}

/// How far along `t` from `q` the surface lies: Newton steps on its tangent planes, from `q`.
/// `None` where the line runs along the surface or the steps do not settle.
fn reach_along(s: &Surface, q: Vec3, t: Vec3, tol: f64) -> Option<f64> {
    let (mut d, mut hint) = (0.0, None);
    for _ in 0..20 {
        let p = q + t * d;
        let (a, b) = s.inverse(p, hint);
        hint = Some((a, b));
        let n = unit(s.normal(a, b));
        if n.dot(t).abs() < 0.1 {
            return None;
        }
        let step = n.dot(s.point(a, b) - p) / n.dot(t);
        d += step;
        if step.abs() < 1e-3 * tol {
            return Some(d);
        }
    }
    None
}

/// A polyline by arc length (wrapping round when closed).
struct Path {
    pts: Vec<Vec3>,
    cum: Vec<f64>,
    closed: bool,
}

impl Path {
    fn new(pts: Vec<Vec3>, closed: bool) -> Path {
        let mut cum = vec![0.0];
        for w in pts.windows(2) {
            cum.push(cum[cum.len() - 1] + (w[1] - w[0]).length());
        }
        Path { pts, cum, closed }
    }

    fn total(&self) -> f64 {
        self.cum[self.cum.len() - 1]
    }

    fn seg(&self, s: f64) -> (usize, f64) {
        let s = if self.closed {
            s.rem_euclid(self.total())
        } else {
            s.clamp(0.0, self.total())
        };
        let k = self
            .cum
            .partition_point(|&c| c < s)
            .clamp(1, self.pts.len() - 1);
        let t =
            ((s - self.cum[k - 1]) / (self.cum[k] - self.cum[k - 1]).max(1e-300)).clamp(0.0, 1.0);
        (k, t)
    }

    fn at(&self, s: f64) -> Vec3 {
        let (k, t) = self.seg(s);
        self.pts[k - 1] + (self.pts[k] - self.pts[k - 1]) * t
    }

    fn dir(&self, s: f64) -> Vec3 {
        let (k, _) = self.seg(s);
        unit(self.pts[k] - self.pts[k - 1])
    }
}

/// Where the rolling ball passes from one face of a side of the chain to the next, across
/// the seam between them at a vertex `v`: the ball touching those faces on the seam and the
/// face of the other side. Its centre and the seam point.
#[allow(clippy::too_many_arguments)]
fn crossing(
    [part, grown]: [&Part; 2],
    seam: &Edge,
    v: Vec3,
    side: [usize; 2],
    other: usize,
    convex: bool,
    size: f64,
    diag: f64,
) -> Option<(Vec3, Vec3)> {
    let mut sp = seam.polyline(diag * 2e-4);
    if (sp[0] - v).length() > (sp[sp.len() - 1] - v).length() {
        sp.reverse();
    }
    let path = Path::new(sp, false);
    let sg = if convex { -1.0 } else { 1.0 };
    // how far the ball touching the side on the seam at `lam` sinks into the other face
    let g = |lam: f64| -> (f64, Vec3, Vec3) {
        // (on the seam itself: its chords stray from the faces by more than the ball may)
        let q0 = seam.curve.point(seam.curve.inverse(path.at(lam)));
        let (q, n1) = foot(part, side[0], q0, &mut None);
        let (_, n2) = foot(part, side[1], q0, &mut None);
        let c = q + unit(n1 + n2) * (sg * size);
        let (qa, na) = foot(grown, other, c, &mut None);
        ((c - qa).dot(na) - sg * size, c, q)
    };
    let reach = path.total().min(8.0 * size);
    let steps = 64;
    let at = |i: usize| reach * i as f64 / steps as f64;
    let mut before = g(0.0).0;
    let mut found = None;
    for i in 1..=steps {
        let here = g(at(i)).0;
        if (here > 0.0) != (before > 0.0) {
            let (mut lo, mut hi) = (at(i - 1), at(i));
            for _ in 0..60 {
                let mid = 0.5 * (lo + hi);
                if (g(mid).0 > 0.0) == (before > 0.0) {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            // (not where the foot only leaps from one part of the face to another)
            let (off, c, q) = g(0.5 * (lo + hi));
            if off.abs() < 0.01 * size {
                found = Some((c, q));
                break;
            }
        }
        before = here;
    }
    let (c, q) = found?;
    // the point on the seam's own curve
    let q = seam.curve.point(seam.curve.inverse(q));
    Some((c, q))
}

/// The ball's arc (as `outline_at` samples it) from its contact `p1` to its contact `p2`.
fn ball_arc(c: Vec3, p1: Vec3, p2: Vec3, size: f64) -> Option<Vec<Vec3>> {
    let (d1, d2) = (unit(p1 - c), unit(p2 - c));
    let w = d1.dot(d2).clamp(-1.0, 1.0).acos();
    if w < 1e-6 {
        return None;
    }
    let n = arc_samples() + 1;
    let mut arc: Vec<Vec3> = (0..=n)
        .map(|i| {
            let s = i as f64 / n as f64;
            c + (d1 * ((1.0 - s) * w).sin() + d2 * (s * w).sin()) * (size / w.sin())
        })
        .collect();
    arc[0] = p1;
    arc[n] = p2;
    Some(arc)
}

/// Centre of the circle through three points.
pub(super) fn circumcentre(a: Vec3, b: Vec3, c: Vec3) -> Option<Vec3> {
    let (ab, ac) = (b - a, c - a);
    let n = ab.cross(ac);
    let d = 2.0 * n.dot(n);
    if d < 1e-300 {
        return None;
    }
    Some(a + (n.cross(ab) * ac.dot(ac) + ac.cross(n) * ab.dot(ab)) * (1.0 / d))
}

/// A ball's arc (sampled evenly) run on by two samples past each end along its circle.
fn run_on(row: &[Vec3]) -> Option<Vec<Vec3>> {
    let n = row.len() - 1;
    if n < 3 {
        return None;
    }
    let c = circumcentre(row[1], row[n / 2], row[n - 1])?;
    let r = (row[1] - c).length();
    let (d1, d2) = (unit(row[0] - c), unit(row[n] - c));
    let w = d1.dot(d2).clamp(-1.0, 1.0).acos();
    if w < 1e-6 {
        return None;
    }
    let at = |s: f64| c + (d1 * ((1.0 - s) * w).sin() + d2 * (s * w).sin()) * (r / w.sin());
    let step = 1.0 / n as f64;
    let mut out = vec![at(-2.0 * step), at(-step)];
    out.extend_from_slice(row);
    out.push(at(1.0 + step));
    out.push(at(1.0 + 2.0 * step));
    Some(out)
}

/// Round a tangent chain between free-form faces in one piece by editing the B-Rep: one
/// family of rolling balls runs along the whole chain; where a side passes from one face to
/// the next across a seam (a smooth edge at a vertex of the chain) the ball touching both
/// there is found exactly, the seam is shortened to it and that ball's arc joins the two
/// fillet strips. The faces are trimmed to the contact curves and each edge of the chain gives
/// one NURBS strip of the ball surface; an open chain closes at its ends in third faces as a
/// single edge does (see [`Close::Face`]), or in a point (see [`Close::Point`]). `None` when the
/// chain is not of that kind; refused where the ball goes round a bend tighter than itself (the
/// narrow end of a slanted hole's rim): the round would fold back over itself there.
pub(super) fn chain_free_fillet(
    part: &Part,
    chain: &[Arc<Edge>],
    along: &[bool],
    closed: bool,
    size: f64,
    across: Across,
) -> Result<Option<Part>, FilletError> {
    let always = || true;
    let folded = std::cell::Cell::new(false);
    let out = exact_or_sampled(|exact| {
        rolled_chain(
            part,
            chain,
            along,
            closed,
            size,
            across,
            Ends::Any,
            &always,
            exact,
            &folded,
        )
    });
    match folded.get() && out.is_none() {
        true => Err(FilletError::BadSize),
        false => Ok(out),
    }
}

/// What `made` makes with exact strips; with sampled ones where that does not close up.
fn exact_or_sampled(made: impl Fn(bool) -> Option<(Part, bool)>) -> Option<Part> {
    let (out, skinned) = made(true)?;
    if !skinned || super::rim_result_is_sound(&out) {
        return Some(out);
    }
    made(false).map(|m| m.0)
}

/// Round an open edge one end of which closes in a point (see [`Close::Point`]), as a chain of
/// one edge. `None` when neither end does, or when it is not `alone` (asked only then: it may
/// take a while).
pub(super) fn pointed_edge_fillet(
    part: &Part,
    edge_index: usize,
    size: f64,
    alone: &dyn Fn() -> bool,
) -> Option<Part> {
    let edge = part.edges().get(edge_index)?.clone();
    let (chain, along) = ([edge], [true]);
    let across = Across::Round;
    exact_or_sampled(|exact| {
        rolled_chain(
            part,
            &chain,
            &along,
            false,
            size,
            across,
            Ends::Point,
            alone,
            exact,
            &Default::default(),
        )
    })
}

/// A strip through the ball's true arcs, and its edges along the two faces.
type Skin = (Surface, [Arc<Edge>; 2]);

/// A face that gains a piece of an end arc: the face, its two edges the piece lies between
/// (as they were) and the piece.
type Gain<'a> = (usize, &'a Arc<Edge>, &'a Arc<Edge>, &'a Arc<Edge>);

/// Where a third face closing an open chain cuts its round.
#[derive(Clone, Copy, PartialEq)]
enum Cut {
    /// A plane square to the travel: in the section at the vertex.
    Square,
    /// Past a straight edge whose faces keep their section along it ([`prismatic`]): the
    /// section moved along the travel onto the face.
    Along,
    /// Past a curved edge: each point of the section followed on with the ball (the travel run
    /// on straight past the vertex) to where the face cuts it.
    Followed,
}

/// What the strips of [`chain_free_fillet`] are across the edge.
#[derive(Clone, Copy, PartialEq)]
pub(super) enum Across {
    Round,
    /// A chamfer not alike on both faces, as wide all the way.
    Uneven(Legs),
    /// A chamfer as wide all the way up to its ends: it only tapers off where the two faces run
    /// into each other. Not made where an end closes in another point.
    Chamfer,
    /// A chamfer that tapers off to any such end, as a round does.
    ChamferTapering,
}

/// Which ends of an open chain [`rolled_chain`] is to make.
#[derive(Clone, Copy, PartialEq)]
enum Ends {
    Any,
    /// Both in faces across the travel.
    Faces,
    /// One of them in a point at least.
    Point,
}

/// How an open chain ends at its last vertex.
enum Close {
    /// In a third face across the travel, which takes the end arc where it cuts the round (see
    /// [`Cut`]).
    Face { end: FilletEnd, cut: Cut },
    /// In a point: the strip closes there. Either the two faces meet tangentially at the
    /// vertex (the crease fades out: the ball's arc shrinks to nothing by itself, `taper`
    /// none), or the ball shrinks to nothing over `taper` of the travel: where the crease runs
    /// on straight in an edge between other faces, or where one of the faces ends in a `cusp`
    /// (its next edge runs on tangentially). The ball would spill over a cusp's edge as near to
    /// it as `short`: the strip closes that far from the vertex, and the edge stays sharp from
    /// there on (the cusp itself as it was: a chord of the contacts into it would cross it).
    Point {
        taper: f64,
        cusp: bool,
        short: f64,
        /// The other edges at the vertex of each of the two faces (the contacts must stay
        /// short of them).
        rims: [Vec<Arc<Edge>>; 2],
    },
}

/// [`chain_free_fillet`]; `ends`: how it may close; with [`Ends::Point`] only when the chain
/// is `alone`. With `exact` the strips that are no plain surface go through the ball's true arcs
/// (see [`Strip`]) where they can; whether any does is told too.
/// `folded` is set where the round would fold back over itself (see [`advance`]).
#[allow(clippy::too_many_arguments)]
fn rolled_chain(
    part: &Part,
    chain: &[Arc<Edge>],
    along: &[bool],
    closed: bool,
    size: f64,
    across: Across,
    ends: Ends,
    alone: &dyn Fn() -> bool,
    exact_strips: bool,
    folded: &std::cell::Cell<bool>,
) -> Option<(Part, bool)> {
    let chamfer = across != Across::Round;
    let legs = match across {
        Across::Uneven(legs) => Some(legs),
        _ => None,
    };
    let m = chain.len();
    if m == 0 || along.len() != m || (m == 1 && closed) {
        return None;
    }
    let diag = diag_of(part);
    let tol = 1e-7 * diag.max(1.0);
    // the faces of each edge in the roles of the first one's
    let mut links: Vec<Link> = Vec::with_capacity(m);
    for (k, e) in chain.iter().enumerate() {
        let uses = faces_of(part, e);
        let [(f1, w1), (f2, w2)] = uses.as_slice() else {
            return None;
        };
        if f1 == f2 {
            return None;
        }
        let swap = match links.last() {
            None => false,
            Some(p) if *f1 == p.faces[0] || *f2 == p.faces[1] => false,
            Some(p) if *f2 == p.faces[0] || *f1 == p.faces[1] => true,
            Some(p) => {
                // no face goes on: both give way at the vertex to faces that run on from
                // them smoothly (two rounds that meet there, each tangent to one of the
                // walls). The roles follow the normals there.
                let v = if p.along { p.edge.end } else { p.edge.start };
                let normal = |f: usize| foot(part, f, v, &mut None).1;
                let (a, b) = (normal(p.faces[0]), normal(p.faces[1]));
                let (n1, n2) = (normal(*f1), normal(*f2));
                let smooth = 2f64.to_radians().cos();
                if n1.dot(a) > smooth && n2.dot(b) > smooth {
                    false
                } else if n2.dot(a) > smooth && n1.dot(b) > smooth {
                    true
                } else {
                    return None;
                }
            }
        };
        let ((fa, wa), (fb, wb)) = if swap {
            ((*f2, *w2), (*f1, *w1))
        } else {
            ((*f1, *w1), (*f2, *w2))
        };
        links.push(Link {
            edge: e.clone(),
            along: along[k],
            faces: [fa, fb],
            with: [wa == along[k], wb == along[k]],
        });
    }
    // free-form faces taken on past their borders, for balls that reach out there: just past an
    // end of the chain, or a joint, where the face itself ends
    let grown = {
        let mut grown = part.clone();
        let longest = links
            .iter()
            .map(|l| (l.edge.end - l.edge.start).length())
            .fold(0.0, f64::max);
        let reach = (12.0 * size).max(0.06 * longest);
        let ends = |f: &Face| {
            let tips = chain.iter().flat_map(|e| [e.start, e.end]);
            let near = |p: Vec3| tips.clone().any(|q| (q - p).length() < tol);
            let mut rims = f.loops.iter().flat_map(|l| &l.coedges);
            rims.any(|c| near(c.edge.start) || near(c.edge.end))
        };
        for f in &mut grown.faces {
            if ends(f) {
                if let Some(more) = f.surface.run_on(reach) {
                    f.surface = more;
                }
            }
        }
        grown
    };
    // the travel, its vertices and the arc length of each
    let mut pts: Vec<Vec3> = Vec::new();
    let mut at_vertex: Vec<f64> = Vec::with_capacity(m + 1);
    let mut verts: Vec<Vec3> = Vec::with_capacity(m + 1);
    let defl = diag * 2e-4;
    for l in &links {
        let mut p = l.edge.polyline(defl);
        if !l.along {
            p.reverse();
        }
        if pts.is_empty() {
            pts.push(p[0]);
        }
        verts.push(p[0]);
        at_vertex.push(Path::new(pts.clone(), false).total());
        for q in p.into_iter().skip(1) {
            if (q - pts[pts.len() - 1]).length() > 1e-12 {
                pts.push(q);
            }
        }
    }
    verts.push(pts[pts.len() - 1]);
    let path = Path::new(pts, closed);
    let total = path.total();
    at_vertex.push(total);
    let exact = |k: usize, p: Vec3, approx: Vec3| {
        let (_, na) = foot(&grown, links[k].faces[0], p, &mut None);
        let (_, nb) = foot(&grown, links[k].faces[1], p, &mut None);
        let t = na.cross(nb);
        let l = t.length();
        if l > 0.05 {
            t * (approx.dot(t).signum() / l)
        } else {
            approx
        }
    };
    // the strip's section at a place of the travel, from one face to the other: the ball's arc,
    // or the chamfer's line in as many steps
    let section = |faces: [usize; 2], e: Vec3, t: Vec3, with: [bool; 2], r: f64| {
        let mut hints = [None, None];
        section_at(&grown, faces, e, t, with, r, chamfer, legs, 0.0, &mut hints).map(
            |(mut o, convex)| {
                let row = o.swap_remove(2);
                let row = if chamfer {
                    in_steps(row[0], row[1])
                } else {
                    row
                };
                (row, convex)
            },
        )
    };
    // the link at an arc length of the travel
    let link_at = |s: f64| (0..m).rfind(|&k| at_vertex[k] <= s).unwrap_or(0);
    // the place at an arc length and the direction of the travel there, for the faces of link
    // `k`. (A ball only needs the plane it touches them in; a chamfer is measured from the edge
    // itself, whichever link that is there.)
    let station = |k: usize, s: f64| -> (Vec3, Vec3) {
        let p = path.at(s);
        if !chamfer {
            return (p, exact(k, p, path.dir(s)));
        }
        let k = link_at(if closed { s.rem_euclid(total) } else { s });
        let curve = &links[k].edge.curve;
        let e = curve.point(curve.inverse(p));
        (e, exact(k, e, path.dir(s)))
    };
    // ... and `d` past it on the travel run on there: straight for a ball, for a chamfer bent
    // as the edge is before it (an arc on round its circle)
    let run_past = |k: usize, s: f64, d: f64| -> (Vec3, Vec3) {
        let (e, t) = station(k, s);
        if !chamfer {
            return (e + t * d, t);
        }
        if let Curve::Circle { frame, radius } = &links[k].edge.curve {
            let out = e - frame.o;
            let round = unit(frame.z.cross(out));
            let (sin, cos) = (d / radius * t.dot(round).signum()).sin_cos();
            let on = |v: Vec3| v * cos + frame.z.cross(v) * sin;
            return (frame.o + on(out), on(t));
        }
        let (b, u) = station(k, s - d);
        (b + t * (2.0 * d), unit(t * 2.0 - u))
    };
    // how the open ends close: in a third face, or in a point
    let mut closes: Vec<Close> = Vec::new();
    if !closed {
        for (k, s, v) in [(0, 0.0, verts[0]), (m - 1, total, verts[m])] {
            let l = &links[k];
            let t = exact(k, v, path.dir(s));
            // a plane square to the travel, or any face the travel crosses (not grazing it)
            let prismatic = prismatic(part, l);
            let face = fillet_end(part, &l.edge, v, l.faces[0], l.faces[1], tol).and_then(|end| {
                let surface = &grown.faces[end.third].surface;
                let square = match surface {
                    Surface::Plane(fr) => fr.z.dot(t).abs(),
                    _ => {
                        let (a, b) = surface.inverse(v, None);
                        unit(surface.normal(a, b)).dot(t).abs()
                    }
                };
                let cut = if matches!(surface, Surface::Plane(_)) && square >= 1.0 - 1e-9 {
                    Cut::Square
                } else if prismatic {
                    Cut::Along
                } else {
                    Cut::Followed
                };
                (cut == Cut::Square || square >= 0.2).then_some(Close::Face { end, cut })
            });
            // ... or two planes that meet in an edge from the vertex, past a straight edge
            // whose faces keep their section along it
            let face = face.or_else(|| {
                let end = fillet_end_two(part, &l.edge, v, l.faces[0], l.faces[1], tol)?;
                let (_, second) = end.split.as_ref()?;
                let crossed = [end.third, *second].iter().all(|&f| {
                    matches!(&part.faces[f].surface, Surface::Plane(fr) if unit(fr.z).dot(t).abs() >= 0.2)
                });
                (prismatic && crossed).then_some(Close::Face {
                    end,
                    cut: Cut::Along,
                })
            });
            if let Some(face) = face {
                closes.push(face);
                continue;
            }
            let incident = edges_at(part, v, tol);
            let rims: [Vec<Arc<Edge>>; 2] = [0, 1].map(|j| {
                incident
                    .iter()
                    .filter(|e| !Arc::ptr_eq(e, &l.edge) && face_has(part, l.faces[j], e))
                    .cloned()
                    .collect()
            });
            // the chain's own direction into it from the vertex
            let inward = leaving(&l.edge, v, tol);
            let cusp = rims
                .iter()
                .flatten()
                .any(|e| leaving(e, v, tol).dot(inward) > 0.999);
            let runs_on = incident
                .iter()
                .any(|e| !Arc::ptr_eq(e, &l.edge) && leaving(e, v, tol).dot(inward) < -0.999);
            let (_, na) = foot(&grown, l.faces[0], v, &mut None);
            let (_, nb) = foot(&grown, l.faces[1], v, &mut None);
            let fades = na.dot(nb) > 1f64.to_radians().cos();
            let as_wide = match across {
                Across::Chamfer | Across::Uneven(_) => cusp || !fades,
                _ => false,
            };
            if as_wide || !(cusp || runs_on || fades) {
                return None;
            }
            closes.push(Close::Point {
                // (a chamfer is as wide where the crease fades)
                taper: if fades && !cusp && !chamfer {
                    0.0
                } else {
                    f64::NAN
                },
                cusp,
                short: 0.0,
                rims,
            });
        }
    }
    let pointed = closes.iter().any(|c| matches!(c, Close::Point { .. }));
    let as_asked = match ends {
        Ends::Any => true,
        Ends::Faces => !pointed,
        Ends::Point => pointed && alone(),
    };
    if !as_asked {
        return None;
    }
    // the ball shrinks to nothing towards such a point in a smooth step: at a cusp over one and
    // a half balls, down to where the full ball begins to spill over the faces' other edges
    // there; elsewhere down to the vertex, over four times as far as it spills (the faces widen
    // at least as fast as the ball then) and no less than one and a half balls
    let tapering = closes
        .iter()
        .filter(|c| matches!(c, Close::Point { taper, .. } if taper.is_nan()))
        .count();
    // an inner vertex that only splits the edge (the same surfaces on both sides: one face, or
    // one surface split there by a seam): a cusp's sharp rest may run on past it
    let splits = |k: usize| {
        let (prev, next) = (&links[k - 1], &links[k]);
        (0..2).all(|j| {
            prev.faces[j] == next.faces[j]
                || super::same_surface(
                    &part.faces[prev.faces[j]].surface,
                    &part.faces[next.faces[j]].surface,
                    tol,
                )
        })
    };
    for (i, c) in closes.iter_mut().enumerate() {
        let Close::Point {
            taper,
            cusp,
            short,
            rims,
        } = c
        else {
            continue;
        };
        if !taper.is_nan() {
            continue;
        }
        let k = if i == 0 { 0 } else { m - 1 };
        let (se, sign) = if i == 0 { (0.0, 1.0) } else { (total, -1.0) };
        // the edge itself; for a cusp's rest, on past vertices that only split it
        let run = if !*cusp {
            at_vertex[k + 1] - at_vertex[k]
        } else if i == 0 {
            let last = (1..m).find(|&j| !splits(j)).unwrap_or(m);
            at_vertex[last]
        } else {
            let first = (1..m).rev().find(|&j| !splits(j)).unwrap_or(0);
            total - at_vertex[first]
        };
        // along the end edge (or eight balls of it) in eighty steps; past it, as far as the rest
        // may run, in steps that grow with the way (a cusp too narrow for the ball far from its
        // tip may stay sharp over a twentieth of the whole travel)
        let first = (8.0 * size).min(at_vertex[k + 1] - at_vertex[k]);
        let most = if *cusp { 0.05 * total } else { 0.0 };
        let reach = (8.0 * size).max(most).min(run);
        let h = first / 80.0;
        let on = |d: &f64| Some(d + (0.1 * size).max(0.02 * d));
        let steps = (1..=80)
            .map(|q| h * q as f64)
            .chain(std::iter::successors(on(&first), on).take_while(|d| *d < reach));
        let (mut spill, mut fits) = (h, false);
        for d in steps {
            let s = se + sign * d;
            let k = if *cusp { link_at(s) } else { k };
            let (e, t) = station(k, s);
            let over = match section(links[k].faces, e, t, links[k].with, size) {
                Ok((o, _)) => {
                    let row = &o;
                    (row[0] - e).length() >= room(e, &rims[0])
                        || (row[row.len() - 1] - e).length() >= room(e, &rims[1])
                }
                Err(_) => true,
            };
            // (from the vertex on: farther, a ball that fails is no spill of this end)
            if !over {
                fits = true;
                break;
            }
            spill = d;
        }
        let cap = total * if tapering == 2 { 0.45 } else { 0.9 };
        if *cusp {
            // (nowhere in reach does it fit)
            if reach > 8.0 * size && !fits {
                return None;
            }
            // the sharp rest must not reach past the edges it may run along
            if spill >= 0.9 * run {
                return None;
            }
            *short = spill;
            *taper = (1.5 * size).min(cap - spill);
        } else {
            *taper = (4.0 * spill).max(1.5 * size).min(cap);
        }
        if *taper <= 0.0 {
            return None;
        }
    }
    let shrink: Vec<(f64, f64, f64)> = closes
        .iter()
        .enumerate()
        .filter_map(|(i, c)| match c {
            Close::Point { taper, short, .. } if *taper > 0.0 => {
                Some((if i == 0 { 0.0 } else { total }, *short, *taper))
            }
            _ => None,
        })
        .collect();
    let radius = |s: f64| -> f64 {
        shrink.iter().fold(size, |r, &(se, short, len)| {
            let x = (((s - se).abs() - short) / len).clamp(0.0, 1.0);
            r * x * x * (3.0 - 2.0 * x)
        })
    };
    // where the travel's strips begin and end: short of a cusp
    let shortened = |i: usize| match closes.get(i) {
        Some(Close::Point { short, .. }) => *short,
        _ => 0.0,
    };
    let (s_first, s_last) = (shortened(0), total - shortened(1));
    // the links the strips run along: a cusp's sharp rest may take whole edges, left as they
    // are, and part of the next
    let (k0, k1) = if closed {
        (0, m - 1)
    } else {
        let k1 = (0..m)
            .find(|&k| at_vertex[k + 1] >= s_last)
            .unwrap_or(m - 1);
        (link_at(s_first).min(k1), k1)
    };
    // which way the edge turns: from the middle of the first edge rounded
    let convex = {
        // (of what is rounded of it, as wide as it is there)
        let s = 0.5 * (at_vertex[k0].max(s_first) + at_vertex[k0 + 1].min(s_last));
        let (e, t) = station(k0, s);
        let wide = radius(s).max(1e-3 * size);
        let (_, cx) = section(links[k0].faces, e, t, links[k0].with, wide).ok()?;
        cx
    };
    // the inner vertices (all of them when closed): the ball where a side changes face
    struct Joint {
        /// Arc length of the ball's foot on the travel, in the sections of the strip before it
        /// and of the one after.
        s: [f64; 2],
        /// The places near the vertex where those strips' own ball is this very one.
        known: [Vec<f64>; 2],
        row: Vec<Vec3>,
        /// The seams, to be shortened from the vertex to the ball's contacts.
        cut: Vec<(Arc<Edge>, Vec3, Vec3)>,
    }
    let inner: Vec<usize> = if closed {
        (0..m).collect()
    } else {
        (k0 + 1..=k1).collect()
    };
    let mut joints: Vec<Option<Joint>> = (0..m).map(|_| None).collect();
    for &k in &inner {
        let (prev, next) = (&links[(k + m - 1) % m], &links[k]);
        let v = verts[k];
        let sv = at_vertex[k];
        let same = [
            prev.faces[0] == next.faces[0],
            prev.faces[1] == next.faces[1],
        ];
        let incident = edges_at(part, v, tol);
        let is_chain = |e: &Arc<Edge>| Arc::ptr_eq(e, &prev.edge) || Arc::ptr_eq(e, &next.edge);
        let others: Vec<&Arc<Edge>> = incident.iter().filter(|e| !is_chain(e)).collect();
        // whether a side only passes from one face to another of the same surface
        let one_surface = |side: usize| {
            super::same_surface(
                &part.faces[prev.faces[side]].surface,
                &part.faces[next.faces[side]].surface,
                tol,
            )
        };
        match (same, others.as_slice()) {
            ([true, true], []) => {
                // a vertex that only splits the edge: the ball in its plane
                let t = exact(k, v, path.dir(sv));
                let (o, cx) = section(next.faces, v, t, next.with, radius(sv)).ok()?;
                if cx != convex {
                    return None;
                }
                joints[k] = Some(Joint {
                    s: [sv, sv],
                    known: Default::default(),
                    row: o,
                    cut: Vec::new(),
                });
            }
            // (at full size: a ball shrinking towards a cusp is not followed across a seam; a
            // chamfer is, between any two surfaces)
            ([a, b], [seam])
                if a != b && (radius(sv) >= size || chamfer && !one_surface(usize::from(a))) =>
            {
                let side = usize::from(a);
                let other = 1 - side;
                if chamfer {
                    // the place of the travel whose section meets the seam as far from the
                    // edge as the chamfer is wide there
                    let mut sp = seam.polyline(defl);
                    if (sp[0] - v).length() > (sp[sp.len() - 1] - v).length() {
                        sp.reverse();
                    }
                    let along = Path::new(sp, false);
                    let meets = |lam: f64| -> (f64, f64, Vec3) {
                        let q = seam.curve.point(seam.curve.inverse(along.at(lam)));
                        let mut s = sv;
                        for _ in 0..60 {
                            let (e, t) = station(k, s);
                            let d = (q - e).dot(t);
                            s += d.clamp(-size, size);
                            if d.abs() < 1e-12 * diag {
                                break;
                            }
                        }
                        let wide = radius(s.clamp(0.0, total));
                        let (e, t) = station(k, s);
                        let l = &links[k];
                        let share = legs.map_or(1.0, |legs| {
                            let phi = angle_at(&grown, l.faces, e, t, l.with);
                            legs.shares(phi).map_or(1.0, |two| two[side])
                        });
                        ((q - e).length() - wide * share, s, q)
                    };
                    let reach = along.total().min(8.0 * size);
                    let step = reach / 64.0;
                    let i = (1..=64).find(|&i| meets(step * i as f64).0 > 0.0)?;
                    let (mut lo, mut hi) = (step * (i - 1) as f64, step * i as f64);
                    for _ in 0..50 {
                        let mid = 0.5 * (lo + hi);
                        if meets(mid).0 > 0.0 {
                            hi = mid;
                        } else {
                            lo = mid;
                        }
                    }
                    let (_, s, q) = meets(0.5 * (lo + hi));
                    let l = if s < sv { prev } else { next };
                    let (e, t) = station(k, s);
                    let wide = radius(s.clamp(0.0, total));
                    let (mut row, cx) = section(l.faces, e, t, l.with, wide).ok()?;
                    let w = row.len() - 1;
                    let end = if side == 0 { 0 } else { w };
                    let slack = [prev.faces[side], next.faces[side]]
                        .iter()
                        .map(|&f| (foot(&grown, f, q, &mut None).0 - q).length())
                        .fold(0.0, f64::max);
                    if cx != convex || (row[end] - q).length() > 1e-3 * size + slack {
                        return None;
                    }
                    row[end] = q;
                    joints[k] = Some(Joint {
                        s: [s, s],
                        known: Default::default(),
                        row: in_steps(row[0], row[w]),
                        cut: vec![((*seam).clone(), v, q)],
                    });
                    continue;
                }
                if !face_has(part, prev.faces[side], seam)
                    || !face_has(part, next.faces[side], seam)
                {
                    return None;
                }
                let (c, q) = crossing(
                    [part, &grown],
                    seam,
                    v,
                    [prev.faces[side], next.faces[side]],
                    next.faces[other],
                    convex,
                    size,
                    diag,
                )?;
                // the joint is that ball's arc between its two contacts (the seam's curve may
                // stray from either of its faces by the model's slack)
                let (p, _) = foot(&grown, next.faces[other], c, &mut None);
                let (pa, pb) = if side == 0 { (q, p) } else { (p, q) };
                let slack = [prev.faces[side], next.faces[side]]
                    .iter()
                    .map(|&f| (foot(&grown, f, q, &mut None).0 - q).length())
                    .fold(0.0, f64::max);
                if ((pa - c).length() - size).abs() > 1e-3 * size + slack
                    || ((pb - c).length() - size).abs() > 1e-3 * size + slack
                {
                    return None;
                }
                let row = ball_arc(c, pa, pb, size)?;
                // where the ball's plane meets the travel near the vertex, in the sections of
                // each strip (the exact tangents of its own faces along the travel): the strip
                // before ends at the ball, the one after starts there (on an inclined seam the
                // two differ, and either strip run past its own would touch the other face's
                // continuation instead of its face)
                let roots = |h: &dyn Fn(f64) -> f64| -> Vec<f64> {
                    let w = 4.0 * size;
                    let n = 200;
                    let mut found: Vec<f64> = Vec::new();
                    let (mut s0, mut h0) = (sv - w, h(sv - w));
                    for i in 1..=n {
                        let s1 = sv - w + 2.0 * w * i as f64 / n as f64;
                        let h1 = h(s1);
                        if (h1 > 0.0) != (h0 > 0.0) {
                            let (mut lo, mut hi) = (s0, s1);
                            for _ in 0..50 {
                                let mid = 0.5 * (lo + hi);
                                if (h(mid) > 0.0) == (h0 > 0.0) {
                                    lo = mid;
                                } else {
                                    hi = mid;
                                }
                            }
                            found.push(0.5 * (lo + hi));
                        }
                        (s0, h0) = (s1, h1);
                    }
                    // nearest the vertex first
                    found.sort_by(|a, b| (a - sv).abs().total_cmp(&(b - sv).abs()));
                    found
                };
                let plane = |kk: usize, s: f64| {
                    let p = path.at(s);
                    (c - p).dot(exact(kk, p, path.dir(s)))
                };
                let km = (k + m - 1) % m;
                // (the roots where the edge's own ball is that very one)
                let its = |kk: usize, found: &[f64]| -> Vec<f64> {
                    let off = |s: f64| -> Option<f64> {
                        let (e, t) = station(kk, s);
                        let l = &links[kk];
                        let (o, _) = section(l.faces, e, t, l.with, size).ok()?;
                        let [a, b] = [0, row.len() - 1].map(|i| (o[i] - row[i]).length());
                        Some(a.max(b))
                    };
                    let is = |s: &f64| off(*s).is_some_and(|d| d < 1e-4 * size);
                    found.iter().copied().filter(is).collect()
                };
                // in the sections of the edge on either side of the vertex
                let one = *roots(&|s: f64| plane(if s < sv { km } else { k }, s)).first()?;
                let (behind, ahead) = (roots(&|s: f64| plane(km, s)), roots(&|s: f64| plane(k, s)));
                let after = ahead.first().copied().unwrap_or(one);
                // (the sections of the edge before, taken on along the next edge, meet the
                // ball's plane again further on: the strip before ends short of the one after,
                // or with it where both meet it at one station)
                let before = (behind.iter().copied())
                    .find(|&s| s <= after + 1e-9 * size)
                    .map(|s| s.min(after));
                joints[k] = Some(Joint {
                    s: before.map_or([one, one], |b| [b, after]),
                    known: [its(km, &behind), its(k, &ahead)],
                    row,
                    cut: vec![((*seam).clone(), v, q)],
                });
            }
            // a seam between two faces of one surface, where the ball shrinks towards a cusp:
            // the edge only goes on, the ball in its plane meets the seam at its contact there,
            // and the seam is shortened to it
            ([a, b], [seam]) if a != b && one_surface(usize::from(a)) => {
                let side = usize::from(a);
                let t = exact(k, v, path.dir(sv));
                let (o, cx) = section(next.faces, v, t, next.with, radius(sv)).ok()?;
                if cx != convex {
                    return None;
                }
                let row = o;
                let q = if side == 0 {
                    row[0]
                } else {
                    row[row.len() - 1]
                };
                if (seam.curve.point(seam.curve.inverse(q)) - q).length() > 1e-6 * diag {
                    return None;
                }
                joints[k] = Some(Joint {
                    s: [sv, sv],
                    known: Default::default(),
                    cut: vec![((*seam).clone(), v, q)],
                    row,
                });
            }
            // both faces give way to faces that run on from them smoothly (the edge runs on
            // into the crease between two rounds, each tangent to one of the walls): the
            // ball in the vertex's plane touches all four where the two seams lie in that
            // plane, its contacts on them; both seams are shortened to it
            ([false, false], [one, two]) if radius(sv) >= size => {
                let seam_of = |side: usize| {
                    [one, two].into_iter().find(|e| {
                        face_has(part, prev.faces[side], e) && face_has(part, next.faces[side], e)
                    })
                };
                let (Some(s0), Some(s1)) = (seam_of(0), seam_of(1)) else {
                    return None;
                };
                if Arc::ptr_eq(s0, s1) {
                    return None;
                }
                let t = exact(k, v, path.dir(sv));
                let (o, cx) = section(next.faces, v, t, next.with, radius(sv)).ok()?;
                if cx != convex {
                    return None;
                }
                let row = o;
                let (q0, q1) = (row[0], row[row.len() - 1]);
                // the contacts lie on the seams, and on the faces before them too
                for (q, seam, side) in [(q0, s0, 0), (q1, s1, 1)] {
                    let slack = [prev.faces[side], next.faces[side]]
                        .iter()
                        .map(|&f| (foot(&grown, f, q, &mut None).0 - q).length())
                        .fold(0.0, f64::max);
                    let off = (seam.curve.point(seam.curve.inverse(q)) - q).length();
                    if off > 1e-3 * size + slack || slack > 1e-3 * size {
                        return None;
                    }
                }
                joints[k] = Some(Joint {
                    s: [sv, sv],
                    known: Default::default(),
                    cut: vec![((*s0).clone(), v, q0), ((*s1).clone(), v, q1)],
                    row,
                });
            }
            _ => return None,
        }
    }
    // open ends: the end arc, snapped onto the neighbours that a third face shortens,
    // or the vertex itself where the strip closes in a point
    let mut moves: Vec<(Arc<Edge>, Vec3, Vec3)> = Vec::new();
    // (neighbours that run on past the vertex: as they were, and longer)
    let mut taken: Vec<(Arc<Edge>, Arc<Edge>)> = Vec::new();
    let mut widened: Vec<usize> = Vec::new();
    let mut end_rows: Vec<Vec<Vec3>> = Vec::new();
    // the sharp rest of an end edge short of a cusp (from the vertex to the point)
    let mut rests: [Option<Arc<Edge>>; 2] = [None, None];
    // at an end cut by its third face: the square section at the vertex, how far past the
    // vertex the face cuts the round, and where along the travel the contacts end
    let mut squares: [Option<Vec<Vec3>>; 2] = [None, None];
    let mut past = [0.0; 2];
    let mut tips: [Option<[f64; 2]>; 2] = [None, None];
    // where two faces close an end: the place in its row of the corner between them
    let mut corners: [Option<usize>; 2] = [None, None];
    for (i, c) in closes.iter().enumerate() {
        let (k, s, v) = if i == 0 {
            (0, 0.0, verts[0])
        } else {
            (m - 1, total, verts[m])
        };
        let l = &links[k];
        let Close::Face { end, cut } = c else {
            let point = if shortened(i) > 0.0 {
                let q = path.at(if i == 0 { s_first } else { s_last });
                // the link it stops on, and its vertex towards the cusp
                let (j, near) = if i == 0 {
                    (k0, verts[k0])
                } else {
                    (k1, verts[k1 + 1])
                };
                let l = &links[j];
                let p = l.edge.curve.point(l.edge.curve.inverse(q));
                if (p - near).length() > tol {
                    let far = if (l.edge.start - near).length() < tol {
                        l.edge.end
                    } else {
                        l.edge.start
                    };
                    rests[i] = Some(cut_edge(&l.edge, far, p, tol)?);
                    p
                } else {
                    near
                }
            } else {
                v
            };
            end_rows.push(vec![point; arc_samples() + 2]);
            continue;
        };
        {
            let t = exact(k, v, path.dir(s));
            let (o, cx) = section(l.faces, v, t, l.with, radius(s)).ok()?;
            if cx != convex {
                return None;
            }
            let mut row = o;
            let w = row.len() - 1;
            // the third face cuts the section, run on along the edge, where it crosses it (no
            // farther back than half the edge, nor past by more than ten balls); its ends on the
            // neighbours, between the vertex and their other ends
            let out = if i == 0 { -1.0 } else { 1.0 };
            let reach = 0.5 * (at_vertex[k + 1] - at_vertex[k]);
            // where two faces close the end: the corner of the end arc on the edge they meet in
            let mut corner: Option<(usize, Vec3)> = None;
            if *cut == Cut::Along {
                let surface = &grown.faces[end.third].surface;
                let shift: Vec<f64> = match &end.split {
                    None => row
                        .iter()
                        .map(|q| reach_along(surface, *q, t, tol))
                        .collect::<Option<_>>()?,
                    Some((e3, second)) => {
                        // each point of the section runs on to the face it meets on that
                        // face's side of the edge between the two
                        let d3 = leaving(e3, v, tol);
                        let side = |f: usize, e: &Arc<Edge>| -> Option<(Vec3, &Surface)> {
                            let s = &part.faces[f].surface;
                            let Surface::Plane(fr) = s else {
                                return None;
                            };
                            let m = unit(unit(fr.z).cross(d3));
                            let m = if m.dot(leaving(e, v, tol)) >= 0.0 {
                                m
                            } else {
                                m * -1.0
                            };
                            Some((m, s))
                        };
                        let (m1, s1) = side(end.third, &end.e1)?;
                        let (m2, s2) = side(*second, &end.e2)?;
                        let mut on_first = Vec::with_capacity(w + 1);
                        let mut shift = Vec::with_capacity(w + 1);
                        for q in &row {
                            let (a, b) =
                                (reach_along(s1, *q, t, tol)?, reach_along(s2, *q, t, tol)?);
                            let (ok1, ok2) = (
                                (*q + t * a - v).dot(m1) >= -1e-9 * diag,
                                (*q + t * b - v).dot(m2) >= -1e-9 * diag,
                            );
                            let first = match (ok1, ok2) {
                                (true, false) => true,
                                (false, true) => false,
                                (true, true) => {
                                    (*q + t * a - v).dot(m1) >= (*q + t * b - v).dot(m2)
                                }
                                (false, false) => return None,
                            };
                            on_first.push(first);
                            shift.push(if first { a } else { b });
                        }
                        // the section starts on the first face and ends on the second, with
                        // one change between: there the round meets the edge the two share
                        let change = (0..w).filter(|&j| on_first[j] != on_first[j + 1]).count();
                        if !on_first[0] || on_first[w] || change != 1 {
                            return None;
                        }
                        let j = (0..w).find(|&j| on_first[j] != on_first[j + 1])?;
                        // on that edge, where its line meets the ball's cylinder along the
                        // travel: seen along the travel, where it enters the ball's circle
                        // (a chamfer's: where that line meets the plane of the strip there)
                        let lam = if chamfer {
                            let n = (row[w] - row[0]).cross(t);
                            (row[0] - v).dot(n) / d3.dot(n)
                        } else {
                            let c = circumcentre(row[0], row[w / 2], row[w])?;
                            let flat = |x: Vec3| x - t * x.dot(t);
                            let (v0, dir) = (flat(v - c), flat(d3));
                            let (qa, qb, qc) = (
                                dir.dot(dir),
                                2.0 * v0.dot(dir),
                                v0.dot(v0) - radius(s).powi(2),
                            );
                            let disc = qb * qb - 4.0 * qa * qc;
                            if qa < 1e-18 || disc < 0.0 {
                                return None;
                            }
                            [
                                (-qb - disc.sqrt()) / (2.0 * qa),
                                (-qb + disc.sqrt()) / (2.0 * qa),
                            ]
                            .into_iter()
                            .filter(|x| *x > 0.0)
                            .fold(f64::MAX, f64::min)
                        };
                        if !(lam > 0.0 && lam < f64::MAX) {
                            return None;
                        }
                        let x = v + d3 * lam;
                        // the section's point nearest it takes its place (not an end)
                        let at = |k: usize| (row[k] + t * shift[k] - x).length();
                        let k = if at(j) <= at(j + 1) { j } else { j + 1 };
                        if k == 0 || k == w {
                            return None;
                        }
                        let far = if (e3.start - v).length() < tol {
                            e3.end
                        } else {
                            e3.start
                        };
                        if lam >= (far - v).length() * (1.0 - 1e-6) {
                            return None;
                        }
                        corner = Some((k, x));
                        shift
                    }
                };
                let back = shift.iter().map(|d| -out * d).fold(0.0, f64::max);
                if back > reach {
                    return None;
                }
                past[i] = shift.iter().map(|d| out * d).fold(0.0, f64::max);
                if past[i] > 10.0 * size {
                    return None;
                }
                squares[i] = Some(row.clone());
                for (q, d) in row.iter_mut().zip(shift) {
                    *q += t * d;
                }
                if let Some((k, x)) = corner {
                    row[k] = x;
                }
            } else if *cut == Cut::Followed {
                // the ball's section at a station of the end edge, the travel run on straight
                // past the vertex
                let ball_at = |at: f64| -> Option<Vec<Vec3>> {
                    let (e, dir) = if out * (at - s) > 0.0 {
                        run_past(k, s, at - s)
                    } else {
                        station(k, at)
                    };
                    let (o, cx) =
                        section(l.faces, e, dir, l.with, radius(at.clamp(0.0, total))).ok()?;
                    (cx == convex).then_some(o)
                };
                let outside = |p: Vec3| {
                    let (q, n) = foot(&grown, end.third, p, &mut None);
                    (p - q).dot(n) > 0.0
                };
                let n = 48;
                let stations: Vec<f64> = (0..=n)
                    .map(|q| s - out * reach + out * (reach + 10.0 * size) * q as f64 / n as f64)
                    .collect();
                // (far past the vertex the run-on travel may leave the faces behind)
                let balls: Vec<Option<Vec<Vec3>>> =
                    stations.iter().map(|&at| ball_at(at)).collect();
                let mut cut_at = Vec::with_capacity(w + 1);
                for j in 0..=w {
                    // the crossing nearest the vertex, then halved down
                    let side: Vec<Option<bool>> = balls
                        .iter()
                        .map(|b| b.as_ref().map(|b| outside(b[j])))
                        .collect();
                    let q = (0..n)
                        .filter(|&q| matches!((side[q], side[q + 1]), (Some(a), Some(b)) if a != b))
                        .min_by(|&a, &b| {
                            (stations[a] - s).abs().total_cmp(&(stations[b] - s).abs())
                        })?;
                    let side_q = side[q]?;
                    let (mut lo, mut hi) = (stations[q], stations[q + 1]);
                    for _ in 0..40 {
                        let mid = 0.5 * (lo + hi);
                        if outside(ball_at(mid)?[j]) == side_q {
                            lo = mid;
                        } else {
                            hi = mid;
                        }
                    }
                    let at = 0.5 * (lo + hi);
                    cut_at.push((at, foot(&grown, end.third, ball_at(at)?[j], &mut None).0));
                }
                past[i] = cut_at
                    .iter()
                    .map(|(at, _)| out * (at - s))
                    .fold(0.0, f64::max);
                squares[i] = Some(row.clone());
                tips[i] = Some([cut_at[0].0, cut_at[w].0]);
                row = cut_at.into_iter().map(|(_, p)| p).collect();
            }
            let mut longer: [Option<Arc<Edge>>; 2] = [None, None];
            if *cut != Cut::Square {
                for (j, (e, q)) in [(&end.e1, row[0]), (&end.e2, row[w])]
                    .into_iter()
                    .enumerate()
                {
                    let far = if (e.start - v).length() < tol {
                        e.end
                    } else {
                        e.start
                    };
                    let a = (q - v).dot(far - v) / (far - v).dot(far - v);
                    if a.abs() < 1e-6 || a > 1.0 - 1e-6 {
                        return None;
                    }
                    // past the vertex, where the face goes on round it: the neighbour runs on
                    // over the face as far, and the third face with it
                    if a < 0.0 {
                        let beyond = if j == 0 {
                            end.third
                        } else {
                            end.split.as_ref().map_or(end.third, |s| s.1)
                        };
                        let faces = [l.faces[j], beyond];
                        // (as it is by now, where the chain's other end took it on too)
                        let now = taken.iter().find(|(old, _)| Arc::ptr_eq(old, e));
                        let now = now.map_or(e, |(_, now)| now);
                        let long = taken_on(part, &grown, faces, now, v, q, 10.0 * size, tol)?;
                        longer[j] = Some(long);
                        widened.push(beyond);
                    }
                }
            }
            // onto the neighbour (an arc of a circle too, though not a whole one)
            let on_edge = |e: &Arc<Edge>, p: Vec3| -> Option<Vec3> {
                if (e.end - e.start).length() < tol {
                    return None;
                }
                let q = e.curve.point(e.curve.inverse(p));
                ((q - p).length() < 0.3 * size).then_some(q)
            };
            for (j, (e, at)) in [(&end.e1, 0), (&end.e2, w)].into_iter().enumerate() {
                row[at] = match longer[j].take() {
                    Some(long) => {
                        let q = if (e.start - v).length() < tol {
                            long.start
                        } else {
                            long.end
                        };
                        match taken.iter_mut().find(|(old, _)| Arc::ptr_eq(old, e)) {
                            Some((_, now)) => *now = long,
                            None => taken.push((e.clone(), long)),
                        }
                        q
                    }
                    None => {
                        let q = on_edge(e, row[at])?;
                        moves.push((e.clone(), v, q));
                        q
                    }
                };
            }
            if *cut == Cut::Along {
                let sq = squares[i].as_ref()?;
                let along = |a: Vec3, b: Vec3| s + (a - b).dot(path.dir(s));
                tips[i] = Some([along(row[0], sq[0]), along(row[w], sq[w])]);
            }
            if let (Some((e3, _)), Some((_, x))) = (&end.split, corner) {
                moves.push((e3.clone(), v, x));
            }
            corners[i] = corner.map(|c| c.0);
            end_rows.push(row);
        }
    }
    // the seams and end neighbours shortened; one met at both its ends (a seam crossed at both,
    // a rim running out over one face) is shortened at both
    let mut cuts = taken;
    let seams = joints
        .iter()
        .flat_map(|j| j.as_ref().map(|j| j.cut.clone()).unwrap_or_default());
    for (old, v, to) in seams.chain(moves.iter().cloned()) {
        match cuts.iter_mut().find(|(o, _)| Arc::ptr_eq(o, &old)) {
            Some((_, cur)) => *cur = cut_edge(cur, v, to, tol)?,
            None => {
                let new = cut_edge(&old, v, to, tol)?;
                cuts.push((old, new));
            }
        }
    }
    // where the balls turn back on their way (a tight bend), a joint's ball comes by more than
    // once: each strip goes from the last place of the one at its start to the first place of
    // the one at its end
    for k in k0..=k1 {
        let next = (k + 1) % m;
        let lap = if closed && k == m - 1 { total } else { 0.0 };
        let places = |at: usize, side: usize| -> Vec<f64> {
            let j = joints[at].as_ref().expect("joint");
            match j.known[side].is_empty() {
                true => vec![j.s[side]],
                false => j.known[side].clone(),
            }
        };
        let (first, last) = (!closed && k == k0, !closed && k == k1);
        let from = if first { vec![s_first] } else { places(k, 1) };
        let to = if last { vec![s_last] } else { places(next, 0) };
        let pairs = (from.iter()).flat_map(|&a| to.iter().map(move |&b| (a, b + lap)));
        let nearest =
            (pairs.filter(|(a, b)| a < b)).min_by(|x, y| (x.1 - x.0).total_cmp(&(y.1 - y.0)));
        let (a, b) = nearest?;
        if let Some(j) = joints[k].as_mut().filter(|_| !first) {
            j.s[1] = a;
        }
        if let Some(j) = joints[next].as_mut().filter(|_| !last) {
            j.s[0] = b - lap;
        }
    }
    // the rows of each edge's strip, from the ball at its start to the one at its end
    let line = |pts: Vec<Vec3>| {
        let (a, b) = (pts[0], pts[pts.len() - 1]);
        Arc::new(Edge::new(Curve::Polyline(Arc::new(pts)), a, b, true))
    };
    let start_row = |k: usize| -> (f64, Vec<Vec3>) {
        if !closed && k == k0 {
            (s_first, end_rows[0].clone())
        } else {
            let j = joints[k].as_ref().expect("joint");
            (j.s[1], j.row.clone())
        }
    };
    let end_row = |k: usize| -> (f64, Vec<Vec3>) {
        if !closed && k == k1 {
            (s_last, end_rows[1].clone())
        } else {
            let j = joints[(k + 1) % m].as_ref().expect("joint");
            // the closing joint lies at the travel's start: one lap on
            let s = if closed && k == m - 1 {
                j.s[0] + total
            } else {
                j.s[0]
            };
            (s, j.row.clone())
        }
    };
    let mut strips: Vec<Vec<Vec<Vec3>>> = Vec::with_capacity(m);
    // beyond each joint, a few balls of the strip's own family (on its faces run on, in
    // planes square to the travel's tangent there): the fit through them turns at the joint as
    // the ball does
    let mut ghosts: Vec<[Option<Vec<Vec<Vec3>>>; 2]> = Vec::with_capacity(m);
    // the points of each strip's contact curves
    let mut sides: Vec<[Vec<Vec3>; 2]> = Vec::with_capacity(m);
    // where along the travel each strip's rows were taken
    let mut places: Vec<Vec<f64>> = Vec::with_capacity(m);
    for (k, link) in links.iter().enumerate() {
        // (a link wholly in a cusp's sharp rest: left as it is)
        if k < k0 || k > k1 {
            ghosts.push([Some(Vec::new()), Some(Vec::new())]);
            strips.push(Vec::new());
            sides.push([Vec::new(), Vec::new()]);
            places.push(Vec::new());
            continue;
        }
        let ((sa, ra), (sb, rb)) = (start_row(k), end_row(k));
        if sb <= sa {
            return None;
        }
        // an end of the chain here cut by its third face: its square section
        let square = |i: usize| {
            let here = !closed && k == if i == 0 { k0 } else { k1 };
            squares[i].as_ref().filter(|_| here)
        };
        let mut n = (((sb - sa) / size * 2.0).ceil() as usize).clamp(6, 80);
        // a point at either end of this strip: next to it the ball has shrunk to almost
        // nothing, or a fading crease leaves too little angle to place it, and the strip runs
        // on to the point; the contacts must stay short of the faces' other edges there
        let point = |i: usize| match closes.get(i) {
            Some(Close::Point { rims, .. }) if (i == 0 && k == k0) || (i == 1 && k == k1) => {
                Some(rims)
            }
            _ => None,
        };
        let (pa, pb) = (point(0), point(1));
        // a ball as large as the hollow it rolls in, its centre on the hollow's axis, touches it
        // anywhere: no strip follows contacts that leap about (its mesh took eight seconds)
        let leaps = |x: &[Vec3], y: &[Vec3], step: f64| {
            let leap = |a: Vec3, b: Vec3| (a - b).length() > (1.2 * size).max(4.0 * step);
            leap(x[0], y[0]) || leap(x[x.len() - 1], y[y.len() - 1])
        };
        let (found, step) = loop {
            let mut found: Vec<Option<Vec<Vec3>>> = Vec::with_capacity(n);
            for i in 1..n {
                let s = sa + (sb - sa) * i as f64 / n as f64;
                // (all the way: a cusp narrows with the square of the distance, and a chord across
                // more than the last step would cut the face's other edge)
                let r = radius(s);
                if r < 1e-3 * size {
                    found.push(None);
                    continue;
                }
                let (e, t) = station(k, s);
                let row = match section(link.faces, e, t, link.with, r) {
                    Ok((o, cx)) if cx == convex => o,
                    _ => {
                        found.push(None);
                        continue;
                    }
                };
                let inside = |rims: &[Vec<Arc<Edge>>; 2]| {
                    (row[0] - e).length() < 0.95 * room(e, &rims[0])
                        && (row[row.len() - 1] - e).length() < 0.95 * room(e, &rims[1])
                };
                if !pa.is_none_or(inside) || !pb.is_none_or(inside) {
                    return None;
                }
                found.push(Some(row));
            }
            // gaps only run up to a point
            let first = found.iter().position(Option::is_some)?;
            let last = found.iter().rposition(Option::is_some)?;
            if (first > 0 && pa.is_none())
                || (last + 1 < found.len() && pb.is_none())
                || found[first..=last].iter().any(Option::is_none)
            {
                return None;
            }
            let step = (sb - sa) / n as f64;
            let ends = [square(0).unwrap_or(&ra), square(1).unwrap_or(&rb)];
            let rows = found.iter().flatten();
            let rows: Vec<&Vec<Vec3>> =
                [ends[0]].into_iter().chain(rows).chain([ends[1]]).collect();
            if !rows.windows(2).any(|w| leaps(w[0], w[1], step)) {
                break (found, step);
            }
            // (a ball large for a short edge may only cover much ground between a few stations)
            if n >= 48 {
                return None;
            }
            n *= 2;
        };
        // the contacts: the ends of the rows, as far as a cutting end face lets them run
        let mut contacts: [Vec<Vec3>; 2] = [Vec::new(), Vec::new()];
        for (j, side) in contacts.iter_mut().enumerate() {
            let tip = |r: &[Vec3]| if j == 0 { r[0] } else { r[r.len() - 1] };
            let ends = |i: usize, s: f64| match (square(i), tips[i]) {
                (Some(_), Some(at)) => at[j],
                _ => s,
            };
            let (lo, hi) = (ends(0, sa), ends(1, sb));
            side.push(tip(&ra));
            for (i, row) in found.iter().enumerate() {
                let s = sa + step * (i + 1) as f64;
                if let Some(row) = row
                    .as_ref()
                    .filter(|_| lo + 0.01 * step < s && s < hi - 0.01 * step)
                {
                    side.push(tip(row));
                }
            }
            side.push(tip(&rb));
        }
        sides.push(contacts);
        // (the strip through a cut end's square section, and run on past it)
        let taken = (1..n).filter(|&i| found[i - 1].is_some());
        let inside = taken.map(|i| sa + step * i as f64);
        let at: Vec<f64> = [sa].into_iter().chain(inside).chain([sb]).collect();
        let mut rows = vec![square(0).cloned().unwrap_or(ra)];
        rows.extend(found.into_iter().flatten());
        rows.push(square(1).cloned().unwrap_or(rb));
        // the family may not reach far past a joint (a ball almost as large as a hollow it
        // rolls in): closer balls then, and failing those the neighbour's rows
        let mut runs: [Option<Vec<Vec<Vec3>>>; 2] = [None, None];
        for (end, s, joint) in [(0, sa, closed || k > k0), (1, sb, closed || k < k1)] {
            if !joint {
                // past a cut end: balls as far as its face cuts the round
                let mut beyond = Vec::new();
                if square(end).is_some() && past[end] > 0.0 {
                    let along = if end == 0 { -1.0 } else { 1.0 } * step.max(0.6 * past[end]);
                    for i in 1..=3 {
                        let (g, t) = run_past(k, s, along * i as f64);
                        let (o, cx) = section(link.faces, g, t, link.with, radius(s)).ok()?;
                        if cx != convex {
                            return None;
                        }
                        beyond.push(o);
                    }
                    if end == 0 {
                        beyond.reverse();
                    }
                }
                runs[end] = Some(beyond);
                continue;
            }
            let sign = if end == 0 { -1.0 } else { 1.0 };
            for frac in [1.0, 0.5, 0.25, 0.125, 0.06, 0.03] {
                let found: Option<Vec<Vec<Vec3>>> = (1..=3)
                    .map(|i| {
                        let along = sign * frac * step * i as f64;
                        let (g, t) = run_past(k, s, along);
                        // (not where the ball has shrunk to almost nothing, short of a point)
                        let r = radius((s + along).clamp(0.0, total));
                        if r < 1e-3 * size {
                            return None;
                        }
                        let (o, cx) = section(link.faces, g, t, link.with, r).ok()?;
                        (cx == convex).then_some(o)
                    })
                    .collect();
                // (nor where it leaps to somewhere else, or is no ball's arc: held at the border of
                // a face it has gone past)
                let joint = if end == 0 {
                    &rows[0]
                } else {
                    &rows[rows.len() - 1]
                };
                let found = found.filter(|run| {
                    let all: Vec<&Vec<Vec3>> = [joint].into_iter().chain(run).collect();
                    let holds = |r: &Vec<Vec3>| super::strip::section(r, chamfer, 2.0 * tol);
                    !all.windows(2).any(|w| leaps(w[0], w[1], step))
                        && run.iter().all(|r| holds(r).is_some())
                });
                if let Some(mut run) = found {
                    if end == 0 {
                        run.reverse();
                    }
                    runs[end] = Some(run);
                    break;
                }
            }
            // (a chamfer that cannot be run on ends at the joint: its next strip lies at an
            // angle to it, not along it as the ball's does)
            if chamfer && runs[end].is_none() {
                runs[end] = Some(Vec::new());
            }
        }
        ghosts.push(runs);
        strips.push(rows);
        places.push(at);
    }
    let ghosts: Vec<[Vec<Vec<Vec3>>; 2]> = (0..m)
        .map(|k| {
            let [before, after] = &ghosts[k];
            let before = before.clone().unwrap_or_else(|| {
                let p = &strips[(k + m - 1) % m];
                p[p.len().saturating_sub(4)..p.len() - 1].to_vec()
            });
            let after = after.clone().unwrap_or_else(|| {
                let q = &strips[(k + 1) % m];
                q[1..4.min(q.len())].to_vec()
            });
            [before, after]
        })
        .collect();
    // (looked at closer where the round goes on slowly: the fold may lie between two sections)
    let folds = |k: usize, rows: &[(f64, &Vec<Vec3>)]| -> bool {
        let link = &links[k];
        let between = |a: f64, b: f64| {
            let s = 0.5 * (a + b);
            let (e, t) = station(k, s);
            let (o, _) = section(link.faces, e, t, link.with, radius(s)).ok()?;
            Some((s, o))
        };
        type Placed = (f64, Vec<Vec3>);
        let mut pairs: Vec<(Placed, Placed, usize)> = rows
            .windows(2)
            .filter(|w| advance(w[0].1, w[1].1).is_some_and(|x| x < 0.5))
            .map(|w| ((w[0].0, w[0].1.clone()), (w[1].0, w[1].1.clone()), 0))
            .collect();
        while let Some((a, b, depth)) = pairs.pop() {
            match advance(&a.1, &b.1) {
                Some(x) if x < -1e-3 => {
                    if super::trace() {
                        eprintln!("fillet: the round folds over itself");
                    }
                    return true;
                }
                Some(x) if x < 0.5 && depth < 4 => {
                    if let Some(mid) = between(a.0, b.0) {
                        pairs.push((a, mid.clone(), depth + 1));
                        pairs.push((mid, b, depth + 1));
                    }
                }
                _ => {}
            }
        }
        false
    };
    let placed = |k: usize| -> Vec<(f64, &Vec<Vec3>)> {
        places[k].iter().copied().zip(&strips[k]).collect()
    };
    if !chamfer && (0..m).any(|k| folds(k, &placed(k))) {
        folded.set(true);
        return None;
    }
    // a strip along a line or an arc whose sections all lie on a cylinder, a torus, a plane or a
    // cone is that, not a spline through them
    let fine = 1e-9 * diag.max(1.0);
    let plain: Vec<Option<Surface>> = strips
        .iter()
        .enumerate()
        .map(|(k, rows)| {
            // (not one that tapers off to a point)
            if rows.is_empty() || !shrink.is_empty() {
                return None;
            }
            super::plain::surface(&links[k].edge.curve, rows, size, chamfer, fine)
        })
        .collect();
    // the others through the ball's true arcs, closer until those between lie on them too
    let whole = closes.iter().all(|c| matches!(c, Close::Face { .. }));
    let skinned = |k: usize| -> Option<Skin> {
        let ([before, after], link) = (&ghosts[k], &links[k]);
        let near = 2.0 * tol;
        let mut rows: Vec<(f64, Vec<Vec3>)> = (places[k].iter().copied())
            .zip(strips[k].iter().cloned())
            .collect();
        let strip = loop {
            let all = before.iter().chain(rows.iter().map(|r| &r.1)).chain(after);
            let strip = Strip::through(all, chamfer, near)?;
            let between: Vec<Option<(f64, Vec<Vec3>)>> = rows
                .windows(2)
                .map(|w| {
                    let s = 0.5 * (w[0].0 + w[1].0);
                    let (e, t) = station(k, s);
                    let (o, cx) = section(link.faces, e, t, link.with, radius(s)).ok()?;
                    (cx == convex).then_some((s, o))
                })
                .collect();
            // (next to a point there may be none)
            if between.iter().any(Option::is_none) && whole {
                return None;
            }
            let strays =
                |r: &Option<(f64, Vec<Vec3>)>| r.as_ref().is_some_and(|r| !strip.holds(&r.1));
            let off: Vec<bool> = between.iter().map(strays).collect();
            if !off.contains(&true) {
                let close: Vec<(f64, &Vec<Vec3>)> = rows.iter().map(|r| (r.0, &r.1)).collect();
                if !chamfer && folds(k, &close) {
                    folded.set(true);
                    return None;
                }
                if strip.swings {
                    return None;
                }
                break strip;
            }
            // (sections this close that still leap: the strips meet there at a kink, or the
            // faces with a gap between them; next to a point they may have to be close, and so
            // at the narrow ends of a slanted hole's rim, which the ball goes round in a wide
            // sweep: there they come together as they get closer)
            let leaps = |i: usize| {
                let ((a, x), (b, y)) = (&rows[i], &rows[i + 1]);
                let r = radius(*a).min(radius(*b));
                let tip = |j: usize| (x[j * (x.len() - 1)] - y[j * (y.len() - 1)]).length();
                let sweeps = tip(0).max(tip(1)) < 0.2 * r;
                let close = if whole && !sweeps { 1e-2 } else { 1e-3 };
                off[i] && b - a < close * r
            };
            if rows.len() > 400 || (0..off.len()).any(leaps) {
                return None;
            }
            // (where it strays, and beside it)
            let last = off.len() - 1;
            let mut closer = Vec::with_capacity(rows.len() + between.len());
            for (i, (row, mid)) in rows.iter().zip(between).enumerate() {
                closer.push(row.clone());
                if off[i.saturating_sub(1)..=(i + 1).min(last)].contains(&true) {
                    closer.extend(mid);
                }
            }
            closer.extend(rows.pop());
            rows = closer;
        };
        let ends = |j: usize| {
            let pts = &sides[k][j];
            strip.side(j, pts[0], pts[pts.len() - 1], 50.0 * tol)
        };
        let borders = [ends(0)?, ends(1)?];
        Some((strip.surface, borders))
    };
    let skins: Option<Vec<Option<Skin>>> = if exact_strips {
        (0..m)
            .map(|k| match &plain[k] {
                None if !strips[k].is_empty() => skinned(k).map(Some),
                _ => Some(None),
            })
            .collect()
    } else {
        None
    };
    if folded.get() {
        return None;
    }
    let all_exact = skins.is_some();
    let skins = skins.unwrap_or_else(|| (0..m).map(|_| None).collect());
    // the surfaces known before the fits
    let known: Vec<Option<&Surface>> = plain
        .iter()
        .zip(&skins)
        .map(|(p, s)| p.as_ref().or(s.as_ref().map(|s| &s.0)))
        .collect();
    let border = |pts: Vec<Vec3>, plain: bool| {
        let found = plain
            .then(|| super::plain::border(&pts, fine, tol))
            .flatten();
        found.map_or_else(|| line(pts), Arc::new)
    };
    // edges: one arc per joint and end, the contact curves of each strip
    let joint_arc: Vec<Option<Arc<Edge>>> = joints
        .iter()
        .enumerate()
        .map(|(k, j)| {
            let both = known[k].is_some() && known[(k + m - 1) % m].is_some();
            j.as_ref().map(|j| border(j.row.clone(), both))
        })
        .collect();
    // (none where the strip closes in a point; two pieces where two faces close it)
    let end_arcs: Vec<Vec<Arc<Edge>>> = closes
        .iter()
        .zip(&end_rows)
        .enumerate()
        .map(|(i, (c, r))| {
            let Close::Face { end, cut } = c else {
                return Vec::new();
            };
            // where a plain strip meets the end's face
            let meets = |pts: &[Vec3], face: usize| match known[if i == 0 { k0 } else { k1 }] {
                Some(_) if *cut == Cut::Square => border(pts.to_vec(), true),
                Some(s) => super::plain::crossing(pts, s, &part.faces[face].surface, tol, diag),
                None => line(pts.to_vec()),
            };
            match (corners[i], &end.split) {
                (Some(k), Some((_, second))) => {
                    vec![meets(&r[..=k], end.third), meets(&r[k..], *second)]
                }
                _ => vec![meets(r, end.third)],
            }
        })
        .collect();
    let arc_at_start = |k: usize| -> Vec<Arc<Edge>> {
        if !closed && k == k0 {
            end_arcs[0].clone()
        } else {
            joint_arc[k].iter().cloned().collect()
        }
    };
    let arc_at_end = |k: usize| -> Vec<Arc<Edge>> {
        if !closed && k == k1 {
            end_arcs[1].clone()
        } else {
            joint_arc[(k + 1) % m].iter().cloned().collect()
        }
    };
    let contact: Vec<Option<[Arc<Edge>; 2]>> = sides
        .into_iter()
        .zip(plain.iter().zip(&skins))
        .map(|([a, b], (plain, skin))| {
            if let Some((_, borders)) = skin {
                return Some(borders.clone());
            }
            let plain = plain.is_some();
            (!a.is_empty()).then(|| [border(a, plain), border(b, plain)])
        })
        .collect();
    let mut out = part.clone();
    // (a third face that grows with its edge taken on may reach past where its surface ended)
    for f in widened {
        out.faces[f].surface = grown.faces[f].surface.clone();
    }
    // 1. shortened seams and end neighbours everywhere they occur
    for f in &mut out.faces {
        for l in &mut f.loops {
            for ce in &mut l.coedges {
                if let Some((_, new)) = cuts.iter().find(|(old, _)| Arc::ptr_eq(old, &ce.edge)) {
                    ce.edge = new.clone();
                }
            }
        }
    }
    // 2. each edge of the chain gives way to its contact curves in its two faces (and to its
    // sharp rest short of a cusp at an end)
    for (k, (l, curves)) in links.iter().zip(&contact).enumerate() {
        let Some(curves) = curves else {
            continue;
        };
        // the rests in the travel's order: the first from the vertex, the last to it
        let before = if k == k0 { rests[0].clone() } else { None };
        let after = if k == k1 { rests[1].clone() } else { None };
        for (side, curve) in curves.iter().enumerate() {
            let with = l.with[side];
            let mut pieces: Vec<CoEdge> = Vec::with_capacity(3);
            if let Some(r) = &before {
                pieces.push(co(r, ((r.start - verts[k0]).length() < tol) == with));
            }
            pieces.push(co(curve, with));
            if let Some(r) = &after {
                pieces.push(co(r, ((r.end - verts[k1 + 1]).length() < tol) == with));
            }
            if !with {
                pieces.reverse();
            }
            let mut done = false;
            for lp in &mut out.faces[l.faces[side]].loops {
                if let Some(at) = lp
                    .coedges
                    .iter()
                    .position(|ce| Arc::ptr_eq(&ce.edge, &l.edge))
                {
                    lp.coedges.splice(at..at + 1, pieces.clone());
                    done = true;
                    break;
                }
            }
            if !done {
                return None;
            }
        }
    }
    // 3. the strips: each runs against its faces' use of the contact curves. Each surface is
    // fitted through its rows run on past the contacts and past its joints (the strip's edges
    // trim it): it turns there as the ball does, not as a fit's end would, so it meets the
    // faces and the next strip tangentially, and its edges lie inside its parameters.
    for (k, rows) in strips.iter().enumerate() {
        let Some([ca, cb]) = &contact[k] else {
            continue;
        };
        let (j0, j1) = (arc_at_start(k), arc_at_end(k));
        // (an arc in pieces is walked piece by piece, backwards from its last)
        let forth =
            |arc: &[Arc<Edge>]| -> Vec<CoEdge> { arc.iter().map(|j| co(j, true)).collect() };
        let back =
            |arc: &[Arc<Edge>]| -> Vec<CoEdge> { arc.iter().rev().map(|j| co(j, false)).collect() };
        let coedges: Vec<CoEdge> = if links[k].with[0] {
            [
                forth(&j0),
                vec![co(cb, true)],
                back(&j1),
                vec![co(ca, false)],
            ]
        } else {
            [
                vec![co(ca, true)],
                forth(&j1),
                vec![co(cb, false)],
                back(&j0),
            ]
        }
        .into_iter()
        .flatten()
        .collect();
        let spline = || -> Option<Surface> {
            let [before, after] = &ghosts[k];
            let fit: Vec<Vec<Vec3>> = before
                .iter()
                .chain(rows.iter())
                .chain(after.iter())
                .map(|r| {
                    // (a chamfer's rows are straight: their ends will do)
                    if chamfer {
                        let (a, b) = (r[0], r[r.len() - 1]);
                        let more = (b - a) * 0.15;
                        return Some(vec![a - more, b + more]);
                    }
                    // a point's row stays a point
                    if r.iter()
                        .all(|p| (*p - r[0]).length() <= 1e-12 * (1.0 + r[0].length()))
                    {
                        Some(vec![r[0]; r.len() + 4])
                    } else {
                        run_on(r)
                    }
                })
                .collect::<Option<_>>()?;
            let nv = fit[0].len();
            let grid: Vec<Vec3> = fit.iter().flat_map(|r| r.iter().copied()).collect();
            let surf =
                interpolate_surface(&grid, fit.len(), nv, 3, if chamfer { 1 } else { 3 }).ok()?;
            Some(Surface::nurbs(surf))
        };
        let surface = match known[k] {
            Some(s) => s.clone(),
            None => spline()?,
        };
        let mid = &rows[rows.len() / 2];
        let probe = mid[mid.len() / 2];
        let outward = {
            let (_, a) = foot(&grown, links[k].faces[0], mid[0], &mut None);
            let (_, b) = foot(&grown, links[k].faces[1], mid[mid.len() - 1], &mut None);
            unit(a + b)
        };
        let (u, v) = surface.inverse(probe, None);
        let same_sense = surface.normal(u, v).dot(outward) > 0.0;
        out.faces.push(Face {
            surface,
            same_sense,
            loops: vec![Loop { coedges }],
        });
    }
    // 4. an open chain's ends: each third face gains its end arc between the shortened edges,
    // run against the strip's use of it
    if !closed {
        for (i, c) in closes.iter().enumerate() {
            let Close::Face { end, .. } = c else {
                continue;
            };
            let find = |old: &Arc<Edge>| {
                cuts.iter()
                    .find(|(o, _)| Arc::ptr_eq(o, old))
                    .map(|c| c.1.clone())
            };
            // the strip uses the start arc forward (A to B) when its face A runs with the
            // travel, the end arc backward; the third face the other way
            let k = if i == 0 { 0 } else { m - 1 };
            let strip_forward = (i == 0) == links[k].with[0];
            let want = !strip_forward;
            // (two faces: each its piece, between its neighbour and the edge they share)
            let gains: Vec<Gain> = match (&end.split, end_arcs[i].as_slice()) {
                (None, [arc]) => vec![(end.third, &end.e1, &end.e2, arc)],
                (Some((e3, second)), [first, last]) => vec![
                    (end.third, &end.e1, e3, first),
                    (*second, e3, &end.e2, last),
                ],
                _ => return None,
            };
            for (face, old1, old2, arc) in gains {
                let (new1, new2) = (find(old1)?, find(old2)?);
                let mut done = false;
                for l in &mut out.faces[face].loops {
                    let n = l.coedges.len();
                    for j in 0..n {
                        let (a, b) = (&l.coedges[j], &l.coedges[(j + 1) % n]);
                        let ok = (Arc::ptr_eq(&a.edge, &new1) && Arc::ptr_eq(&b.edge, &new2))
                            || (Arc::ptr_eq(&a.edge, &new2) && Arc::ptr_eq(&b.edge, &new1));
                        if ok {
                            let tail = if a.forward { a.edge.end } else { a.edge.start };
                            let forward = (tail - arc.start).length() < 1e-9;
                            if forward != want {
                                return None;
                            }
                            l.coedges.insert(j + 1, co(arc, forward));
                            done = true;
                            break;
                        }
                    }
                    if done {
                        break;
                    }
                }
                if !done {
                    return None;
                }
            }
        }
    }
    Some((out, all_exact && skins.iter().any(Option::is_some)))
}
