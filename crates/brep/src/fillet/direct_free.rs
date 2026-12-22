//! An edge between two faces of any kind rounded by editing the B-Rep, with no boolean.
//!
//! A ball of the round's radius rolls along the edge touching both faces: at stations along
//! the edge (and a little past its ends: round its circle for an arc, along its tangent
//! otherwise, the faces taken on by their tangent planes where a B-spline face stops) its
//! centre is found on the true surfaces, and the arc of the ball
//! between the two points it touches is a rational quadratic. The arcs skinned along the
//! stations make the round's surface, exact at every station; its two border curves are where
//! it meets the faces (the contact curves), and they are the round's edges with the faces, so
//! the round face and its edges agree exactly.
//!
//! Each end of the edge is a vertex where a third face meets the two. There the contact curves
//! cross that face's edges with the two faces, and the round's surface meets the third face in
//! a curve (traced on both surfaces) between those two points. The two faces are cut back to
//! their contact curves, the third face's corner is cut off along that curve (or filled out to
//! it, on a concave edge), and the round face is put in between.
//!
//! An end where the edge runs on smoothly into the next edge between the same two faces (a
//! rim split in pieces) has no third face: an edge rounded alone stops there square to the
//! edge, its last section closing the round, and a flat cap fills the corner between that
//! arc and the two faces (their lines in the section's plane: a plane's, or a cylinder's or
//! cone's along its axis). A link of a tangent chain leaves such an end to the cutter.
//!
//! The result is taken only when every edge is used once each way, it tessellates closed and
//! the round lies on its side of both faces (in the solid on a convex edge, outside it on a
//! concave one); else `None` and the cutter is tried.

use super::free::stations;
use super::{diag_of, faces_of, rim_result_is_sound};
use crate::geom::{Curve, Surface};
use crate::ssi;
use crate::topo::{CoEdge, Edge, Face, Loop, Part};
use nurbix_nurbs::{NurbsCurve, Vec3, Vec4};
use std::collections::HashMap;
use std::sync::Arc;

/// The value, or `None` from the function with why (shown with NURBIX_FILLET_TRACE set).
macro_rules! need {
    ($e:expr, $why:expr) => {
        match $e {
            Some(x) => x,
            None => {
                if std::env::var_os("NURBIX_FILLET_TRACE").is_some() {
                    eprintln!("free_direct: {}", $why);
                }
                return None;
            }
        }
    };
}

fn unit(v: Vec3) -> Vec3 {
    let l = v.length();
    if l > 0.0 {
        v * (1.0 / l)
    } else {
        v
    }
}

/// The point of face `fi`'s surface nearest `p` and the face's outward normal there. A
/// B-spline face is taken on past its border by its own polynomial (its end spans carried on,
/// up to a third of its parameter range beyond): a ball at an end of the edge can touch the
/// surface just past where the face stops, and a foot held at the border would not be square
/// to the surface.
fn foot(part: &Part, fi: usize, p: Vec3, hint: &mut Option<(f64, f64)>) -> (Vec3, Vec3) {
    let f = &part.faces[fi];
    let sign = if f.same_sense { 1.0 } else { -1.0 };
    let (mut u, mut v) = f.surface.inverse(p, *hint);
    if let Surface::Nurbs(n) = &f.surface {
        let s: &nurbix_nurbs::NurbsSurface = n;
        let ((u0, u1), (v0, v1)) = (s.domain_u(), s.domain_v());
        let (mu, mv) = (0.34 * (u1 - u0), 0.34 * (v1 - v0));
        for _ in 0..20 {
            let d = s.derivs_at(u, v, 2);
            let r = d[0][0] - p;
            let (su, sv) = (d[1][0], d[0][1]);
            let g = [su.dot(r), sv.dot(r)];
            let a = su.dot(su) + d[2][0].dot(r);
            let b = su.dot(sv) + d[1][1].dot(r);
            let c = sv.dot(sv) + d[0][2].dot(r);
            let det = a * c - b * b;
            if det.abs() < 1e-300 {
                break;
            }
            let (du, dv) = ((c * g[0] - b * g[1]) / det, (a * g[1] - b * g[0]) / det);
            u = (u - du).clamp(u0 - mu, u1 + mu);
            v = (v - dv).clamp(v0 - mv, v1 + mv);
            if du.abs() < 1e-14 * (u1 - u0) && dv.abs() < 1e-14 * (v1 - v0) {
                break;
            }
        }
        *hint = Some((u.clamp(u0, u1), v.clamp(v0, v1)));
        let d = s.derivs_at(u, v, 1);
        let n = unit(d[1][0].cross(d[0][1]));
        return (d[0][0], n * sign);
    }
    *hint = Some((u, v));
    (f.surface.point(u, v), f.surface.normal(u, v) * sign)
}

/// The ball at the point `e` of the edge (tangent `t`): its centre and where it touches the
/// two faces; `None` where it cannot be put there.
#[allow(clippy::too_many_arguments)]
fn ball(
    part: &Part,
    faces: [usize; 2],
    e: Vec3,
    t: Vec3,
    fw: [bool; 2],
    r: f64,
    slack: f64,
    hints: &mut [Option<(f64, f64)>; 2],
) -> Option<(Vec3, [Vec3; 2], bool)> {
    let (_, n1) = foot(part, faces[0], e, &mut hints[0]);
    let (_, n2) = foot(part, faces[1], e, &mut hints[1]);
    let (e1, e2) = (
        if fw[0] { t } else { t * -1.0 },
        if fw[1] { t } else { t * -1.0 },
    );
    let convex = n1.cross(n2).dot(e1) > 0.0;
    let (u1, u2) = (unit(n1.cross(e1)), unit(n2.cross(e2)));
    let phi = u1.dot(u2).clamp(-1.0, 1.0).acos();
    if !(0.02..=std::f64::consts::PI - 0.02).contains(&phi) {
        return None;
    }
    let mut c = e + unit(u1 + u2) * (r / (phi / 2.0).sin());
    let target = if convex { -r } else { r };
    for _ in 0..40 {
        let mut rows: Vec<(f64, Vec3)> = Vec::with_capacity(3);
        for k in 0..2 {
            let (q, n) = foot(part, faces[k], c, &mut hints[k]);
            rows.push((target - (c - q).dot(n), n));
        }
        rows.push((-(c - e).dot(t), t));
        let m: [[f64; 3]; 3] =
            std::array::from_fn(|i| std::array::from_fn(|j| rows[i].1.dot(rows[j].1)));
        let det3 = |a: [[f64; 3]; 3]| {
            a[0][0] * (a[1][1] * a[2][2] - a[1][2] * a[2][1])
                - a[0][1] * (a[1][0] * a[2][2] - a[1][2] * a[2][0])
                + a[0][2] * (a[1][0] * a[2][1] - a[1][1] * a[2][0])
        };
        let det = det3(m);
        if det.abs() < 1e-12 {
            return None;
        }
        let rhs = [rows[0].0, rows[1].0, rows[2].0];
        let y: [f64; 3] = std::array::from_fn(|col| {
            let mut a = m;
            for (i, row) in a.iter_mut().enumerate() {
                row[col] = rhs[i];
            }
            det3(a) / det
        });
        let step = rows
            .iter()
            .zip(y)
            .fold(Vec3::ZERO, |acc, ((_, g), yy)| acc + *g * yy);
        c += step;
        if step.length() < 1e-11 * r.max(1.0) {
            break;
        }
    }
    let (q1, n1) = foot(part, faces[0], c, &mut hints[0]);
    let (q2, n2) = foot(part, faces[1], c, &mut hints[1]);
    let off = |q: Vec3, n: Vec3| ((c - q).dot(n).abs() - r).abs();
    if off(q1, n1) > slack * r || off(q2, n2) > slack * r {
        if std::env::var_os("NURBIX_FILLET_TRACE").is_some() {
            eprintln!(
                "free_direct: ball at ({:.3},{:.3},{:.3}) off by {:.2e} / {:.2e} (r {r:.3})",
                e.x,
                e.y,
                e.z,
                off(q1, n1),
                off(q2, n2)
            );
        }
        return None;
    }
    // each point the ball touches lies on its own face's side of the edge (not on the face
    // carried on past it: a ball on the far side would grow the solid)
    // (at the edge's ends and past them the faces are carried on, and the ball may touch
    // them there: those stations are held loosely and left out of this)
    if slack < 1e-4 && ((q1 - e).dot(u1) <= 0.0 || (q2 - e).dot(u2) <= 0.0) {
        if std::env::var_os("NURBIX_FILLET_TRACE").is_some() {
            eprintln!(
                "free_direct: the ball at ({:.3},{:.3},{:.3}) touches past the edge",
                e.x, e.y, e.z
            );
        }
        return None;
    }
    Some((c, [q1, q2], convex))
}

/// A chamfer's section at the point `e` of the edge (tangent `t`): the points of the two faces
/// `w` away from it square to the edge, and a point on the solid's side of the line between
/// them on a convex edge (on the side away from the edge on a concave one), as the ball's
/// centre is for a round.
fn bevel(
    part: &Part,
    faces: [usize; 2],
    e: Vec3,
    t: Vec3,
    fw: [bool; 2],
    w: f64,
    hints: &mut [Option<(f64, f64)>; 2],
) -> Option<(Vec3, [Vec3; 2], bool)> {
    let (_, n1) = foot(part, faces[0], e, &mut hints[0]);
    let (_, n2) = foot(part, faces[1], e, &mut hints[1]);
    let along = |f: bool| if f { t } else { t * -1.0 };
    let convex = n1.cross(n2).dot(along(fw[0])) > 0.0;
    let into = [unit(n1.cross(along(fw[0]))), unit(n2.cross(along(fw[1])))];
    if into[0].cross(into[1]).length() < 0.02 {
        return None;
    }
    let mut q = [Vec3::ZERO; 2];
    for k in 0..2 {
        let mut x = e + into[k] * w;
        let mut settled = false;
        for _ in 0..100 {
            let (p, _) = foot(part, faces[k], x, &mut hints[k]);
            let d = p - e;
            let next = e + unit(d - t * d.dot(t)) * w;
            settled = (next - x).length() < 1e-12 * w.max(1.0);
            x = next;
            if settled {
                break;
            }
        }
        let (p, _) = foot(part, faces[k], x, &mut hints[k]);
        if !settled || (p - x).length() > 1e-6 * w || (x - e).dot(into[k]) <= 0.0 {
            return None;
        }
        q[k] = x;
    }
    Some((q[0] + q[1] - e, q, convex))
}

/// The arc of the ball about `c` from `a` to `b` (the short way), a rational quadratic.
fn arc(c: Vec3, a: Vec3, b: Vec3) -> Option<NurbsCurve> {
    let (da, db) = (a - c, b - c);
    let r = 0.5 * (da.length() + db.length());
    let cos = (unit(da).dot(unit(db))).clamp(-1.0, 1.0);
    let theta = cos.acos();
    if !(0.02..=std::f64::consts::PI - 0.02).contains(&theta) {
        return None;
    }
    let w = (theta / 2.0).cos();
    let mid = c + unit(da + db) * (r / w);
    NurbsCurve::from_homogeneous(
        2,
        vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
        vec![
            Vec4::from_point(a, 1.0),
            Vec4::from_point(mid, w),
            Vec4::from_point(b, 1.0),
        ],
    )
    .ok()
}

/// The parameter of `e`'s curve at its point nearest `p`, within its stretch.
fn param_in(e: &Edge, p: Vec3) -> f64 {
    let (ta, tb) = e.range();
    let (lo, hi) = (ta.min(tb), ta.max(tb));
    let mut t = e.curve.inverse(p);
    if let Some(per) = e.curve.period() {
        let mid = 0.5 * (lo + hi);
        t = mid + (t - mid + 0.5 * per).rem_euclid(per) - 0.5 * per;
    }
    t.clamp(lo, hi)
}

/// The piece of `e` from `q` (a point of it) to its end away from `v`.
pub(super) fn trimmed(e: &Arc<Edge>, v: Vec3, q: Vec3, tol: f64) -> Option<Arc<Edge>> {
    let (ta, tb) = e.range();
    let t = param_in(e, q);
    let at = e.curve.point(t);
    if (at - q).length() > 50.0 * tol {
        return None;
    }
    let piece = if (e.start - v).length() < (e.end - v).length() {
        if (e.end - q).length() < tol {
            return None;
        }
        Edge::spanning(e.curve.clone(), q, e.end, t, tb)
    } else {
        if (e.start - q).length() < tol {
            return None;
        }
        Edge::spanning(e.curve.clone(), e.start, q, ta, t)
    };
    Some(Arc::new(piece))
}

/// Where the curve `c` crosses the edge `e` (both on one face), from `guess`: the edge's point
/// there and the curve's parameter.
fn crossing(c: &Curve, e: &Edge, guess: Vec3, tol: f64) -> Option<(Vec3, f64)> {
    let mut x = guess;
    for _ in 0..200 {
        let s = c.inverse(x);
        let p = c.point(s);
        let q = e.curve.point(param_in(e, p));
        if (p - q).length() < 0.1 * tol {
            return Some((q, s));
        }
        if (q - x).length() < 1e-3 * tol {
            // settled apart: they do not cross here
            return ((p - q).length() < 50.0 * tol).then_some((q, s));
        }
        x = q;
    }
    None
}

/// The faces at an end `v` of the edge besides its two: the third face, and its edges with
/// each of the two that end at `v`.
fn end_of(
    part: &Part,
    v: Vec3,
    faces: [usize; 2],
    edge: &Arc<Edge>,
    tol: f64,
) -> Option<(usize, [Arc<Edge>; 2])> {
    let touches = |e: &Arc<Edge>| (e.start - v).length() < tol || (e.end - v).length() < tol;
    let users = |e: &Arc<Edge>| -> Vec<usize> {
        (0..part.faces.len())
            .filter(|&i| {
                part.faces[i]
                    .loops
                    .iter()
                    .flat_map(|l| &l.coedges)
                    .any(|c| Arc::ptr_eq(&c.edge, e))
            })
            .collect()
    };
    let mut third: Option<usize> = None;
    let mut sides: [Option<Arc<Edge>>; 2] = [None, None];
    for (k, &f) in faces.iter().enumerate() {
        for c in part.faces[f].loops.iter().flat_map(|l| &l.coedges) {
            if Arc::ptr_eq(&c.edge, edge) || c.edge.is_degenerate() || !touches(&c.edge) {
                continue;
            }
            let u = users(&c.edge);
            let [a, b] = u.as_slice() else {
                return None;
            };
            let other = if *a == f { *b } else { *a };
            if faces.contains(&other) {
                return None;
            }
            if third.is_some_and(|t| t != other) || sides[k].is_some() {
                return None;
            }
            third = Some(other);
            sides[k] = Some(c.edge.clone());
        }
    }
    let [Some(s1), Some(s2)] = sides else {
        return None;
    };
    Some((third?, [s1, s2]))
}

/// Where the ball stands past an end of `edge`: the point `d` on from the end `v` (leaving it
/// along `out`) and the travel there (`travel`, the stations' direction at that end). An arc
/// goes on round its circle, as the faces it parts do (a hole's rim between its wall and a
/// face: a section square to the arc's tangent far past the end would miss a small hole's
/// wall), as far as a share of the circle the edge leaves free; any other edge along its
/// tangent.
fn run_on_of(edge: &Edge, ext: f64) -> impl Fn(Vec3, Vec3, f64, Vec3) -> (Vec3, Vec3) + '_ {
    // the angle per length and the most the run-on may turn past each end
    let circle = match &edge.curve {
        Curve::Circle { radius, .. } if *radius > 0.0 => {
            let (ta, tb) = edge.range();
            let free = std::f64::consts::TAU - (tb - ta).abs();
            Some((1.0 / radius, (0.4 * free).min(std::f64::consts::FRAC_PI_2)))
        }
        _ => None,
    };
    move |v: Vec3, out: Vec3, d: f64, travel: Vec3| {
        let Some((per_len, most)) = circle else {
            return (v + out * d, travel);
        };
        let t = edge.curve.inverse(v);
        let dir = edge.curve.tangent(t);
        let sign = if dir.dot(out) >= 0.0 { 1.0 } else { -1.0 };
        // (the extent shrinks with the room: the farthest station at `most`)
        let turn = d * per_len * (most / (ext * per_len)).min(1.0);
        let s = t + sign * turn;
        // the curve's tangent turns on smoothly: the travel keeps its sense to it
        let keep = if dir.dot(travel) >= 0.0 { 1.0 } else { -1.0 };
        (edge.curve.point(s), unit(edge.curve.tangent(s)) * keep)
    }
}

/// An end of the edge being rounded.
pub(super) enum End {
    /// A corner where a third face meets the two: that face, and its edges with each.
    Corner(usize, [Arc<Edge>; 2]),
    /// The edge runs on smoothly into the next edge between the same two faces (a rim split
    /// in pieces): the round stops square to the edge there.
    Smooth,
}

/// What the end `v` of `edge` (between `faces`) is: see [`End`] (a smooth end only with
/// `smooth`); `None` for anything else.
pub(super) fn end_kind(
    part: &Part,
    v: Vec3,
    faces: [usize; 2],
    edge: &Arc<Edge>,
    tol: f64,
    smooth: bool,
) -> Option<End> {
    let along = |e: &Edge| unit(e.curve.tangent(e.curve.inverse(v)));
    if let Some((third, sides)) = end_of(part, v, faces, edge, tol) {
        // a side running on from the edge tangentially (the foot of a round at a mixed
        // corner): the contact curve runs beside it and never crosses it
        if sides
            .iter()
            .any(|s| along(edge).dot(along(s)).abs() > 1.0 - 1e-6)
        {
            return None;
        }
        return Some(End::Corner(third, sides));
    }
    if !smooth {
        return None;
    }
    let touches = |e: &Arc<Edge>| (e.start - v).length() < tol || (e.end - v).length() < tol;
    let others: Vec<Arc<Edge>> = part
        .edges()
        .into_iter()
        .filter(|e| !Arc::ptr_eq(e, edge) && !e.is_degenerate() && touches(e))
        .collect();
    let [next] = others.as_slice() else {
        return None;
    };
    let mut users: Vec<usize> = (0..part.faces.len())
        .filter(|&i| {
            part.faces[i]
                .loops
                .iter()
                .flat_map(|l| &l.coedges)
                .any(|c| Arc::ptr_eq(&c.edge, next))
        })
        .collect();
    users.sort_unstable();
    let mut want = faces.to_vec();
    want.sort_unstable();
    if users != want {
        return None;
    }
    (along(edge).dot(along(next)).abs() > 1.0 - 1e-6).then_some(End::Smooth)
}

/// Round the edge `edge_index` of `part` with radius `r`, or chamfer it `r` wide on both
/// faces, by editing its faces (see the module). `None` where this does not apply or the result is not sound. With `smooth_ends`
/// an end where the edge runs on smoothly into the next is closed by a flat cap (an edge
/// rounded alone); without, such an end is left to the cutter (a link of a tangent chain,
/// whose round runs on into the next link's).
pub(super) fn free_direct(
    part: &Part,
    edge_index: usize,
    r: f64,
    chamfer: bool,
    smooth_ends: bool,
) -> Option<Part> {
    let edges = part.edges();
    let edge = edges.get(edge_index)?.clone();
    if !(r > 0.0 && r.is_finite()) || edge.is_degenerate() {
        return None;
    }
    let diag = diag_of(part);
    let tol = 1e-6 * diag.max(1.0);
    if (edge.end - edge.start).length() < 1e-9 * diag {
        return None;
    }
    let uses = faces_of(part, &edge);
    let [(f1, fw1), (f2, fw2)] = uses.as_slice() else {
        return None;
    };
    let (f1, f2, fw1, fw2) = (*f1, *f2, *fw1, *fw2);
    if f1 == f2 || fw1 == fw2 {
        return None;
    }
    let (v0, v1) = (edge.start, edge.end);
    let end0 = need!(
        end_kind(part, v0, [f1, f2], &edge, 10.0 * tol, smooth_ends),
        "start is no corner of three faces, nor a smooth run on"
    );
    let end1 = need!(
        end_kind(part, v1, [f1, f2], &edge, 10.0 * tol, smooth_ends),
        "end is no corner of three faces, nor a smooth run on"
    );

    // stations: along the edge, and a little past each end along its tangent there
    let len = (v1 - v0).length();
    let n = ((len / r * 3.0) as usize).clamp(12, 60);
    let st = stations(&edge, n, diag);
    let (t0, tn) = (st[0].1, st[n - 1].1);
    // (far enough for an end face that meets the edge aslant: the round reaches past the
    // corner by about r over the tangent of the angle)
    let ext = 4.0 * r;
    let past = [1.0, 0.625, 0.3];
    let run_on = run_on_of(&edge, ext);
    // (only at a corner: where the edge runs on smoothly the round stops at its end)
    let pre = if matches!(end0, End::Corner(..)) {
        past.len()
    } else {
        0
    };
    let post = if matches!(end1, End::Corner(..)) {
        past.len()
    } else {
        0
    };
    let mut points: Vec<(Vec3, Vec3)> = Vec::with_capacity(n + 6);
    points.extend(
        past[..pre]
            .iter()
            .map(|f| run_on(v0, t0 * -1.0, f * ext, t0)),
    );
    points.extend(st.iter().copied());
    points.extend(
        past[..post]
            .iter()
            .rev()
            .map(|f| run_on(v1, tn, f * ext, tn)),
    );
    let mut hints = [None, None];
    let mut balls = Vec::with_capacity(points.len());
    let mut convex = None;
    for (k, &(e, t)) in points.iter().enumerate() {
        // past the edge's ends a B-spline face is taken on by its tangent plane at its border,
        // where the solve settles less tightly; those stations only shape what the end faces
        // cut away
        // (and at the ends themselves: the ball can touch a face just past its border there;
        // not where the round stops at a smooth end: its section there closes it)
        let past = (pre > 0 && k <= pre) || (post > 0 && k + post + 1 >= points.len());
        let slack = if past { 2e-2 } else { 1e-6 };
        let (c, q, cx) = need!(
            if chamfer {
                bevel(part, [f1, f2], e, t, [fw1, fw2], r, &mut hints)
            } else {
                ball(part, [f1, f2], e, t, [fw1, fw2], r, slack, &mut hints)
            },
            "no section at a station"
        );
        if convex.is_some_and(|x| x != cx) {
            return None;
        }
        convex = Some(cx);
        balls.push((c, q));
    }
    let convex = convex?;
    let sections: Vec<NurbsCurve> = need!(
        balls
            .iter()
            .map(|(c, q)| if chamfer {
                NurbsCurve::new_bspline(1, vec![0.0, 0.0, 1.0, 1.0], q).ok()
            } else {
                arc(*c, q[0], q[1])
            })
            .collect::<Option<_>>(),
        "an arc too flat or too wide"
    );
    let surf = need!(
        nurbix_nurbs::construct::skin(&sections, 3).ok(),
        "skinning failed"
    );
    // the border rows: where the round meets face 1 (u = 0) and face 2 (u = 1)
    let (nu, nv) = surf.net_size();
    let row = |i: usize| -> Option<Curve> {
        let ctrl: Vec<Vec4> = (0..nv).map(|j| surf.control_points()[i * nv + j]).collect();
        let deg = surf.degrees().1;
        NurbsCurve::from_homogeneous(deg, surf.knots_v().to_vec(), ctrl)
            .ok()
            .map(|c| Curve::Nurbs(Arc::new(c)))
    };
    let (c1, c2) = (row(0)?, row(nu - 1)?);
    let round = Surface::nurbs(surf.clone());

    // the corners: where the contact curves cross the end faces' edges with the two faces
    let at_station = |k: usize, side: usize| balls[k].1[side];
    // (at a smooth end: where the ball touches at the end's station, the contact curve's end)
    let (k0, k1) = (pre, points.len() - 1 - post);
    let corner = |end: &End, k: usize, side: usize, c: &Curve| -> Option<(Vec3, f64)> {
        let q = at_station(k, side);
        match end {
            End::Corner(_, sides) => {
                let x = crossing(c, &sides[side], q, tol);
                if x.is_none() && std::env::var_os("NURBIX_FILLET_TRACE").is_some() {
                    let e = &sides[side];
                    eprintln!(
                        "free_direct: side {side} edge {:.3?}->{:.3?} (length {:.3}), ball touches at {q:.3?}, r {r:.3}",
                        e.start, e.end, (e.end - e.start).length()
                    );
                }
                x
            }
            End::Smooth => {
                let s = c.inverse(q);
                ((c.point(s) - q).length() < tol).then_some((q, s))
            }
        }
    };
    let (q10, s10) = need!(corner(&end0, k0, 0, &c1), "contact 1 misses the start face");
    let (q20, s20) = need!(corner(&end0, k0, 1, &c2), "contact 2 misses the start face");
    let (q11, s11) = need!(corner(&end1, k1, 0, &c1), "contact 1 misses the end face");
    let (q21, s21) = need!(corner(&end1, k1, 1, &c2), "contact 2 misses the end face");
    if s11 <= s10 || s21 <= s20 {
        return None;
    }
    // the curve in which the round meets an end face, from its corner on face 1 to that on 2
    // The curve in which the round meets an end face, from its corner on face 1 (on the
    // round's border u = 0, at `sa` along it) to that on face 2 (u = 1, at `sb`). Across the
    // round it is one point for each u: where along the round the end face is reached, found
    // from the straight guess between the corners by the secant method on the distance to
    // the end face's surface.
    let size = diag.max(1.0);
    let end_curve = |end: usize, from: Vec3, to: Vec3, sa: f64, sb: f64| -> Option<Arc<Edge>> {
        let f = &part.faces[end];
        let gap = |p: Vec3, hint: &mut Option<(f64, f64)>| {
            let (u, v) = f.surface.inverse(p, *hint);
            *hint = Some((u, v));
            (p - f.surface.point(u, v)).dot(f.surface.normal(u, v))
        };
        let steps = 24;
        let mut pts = Vec::with_capacity(steps + 1);
        let mut hint = None;
        for k in 0..=steps {
            let u = k as f64 / steps as f64;
            let mut v0 = sa + (sb - sa) * u;
            let mut v1 = v0 + 1e-3;
            let mut g0 = gap(surf.point_at(u, v0.clamp(0.0, 1.0)), &mut hint);
            let mut g1 = gap(surf.point_at(u, v1.clamp(0.0, 1.0)), &mut hint);
            let mut found = None;
            for _ in 0..60 {
                if g0.abs() < 1e-3 * tol {
                    found = Some(v0);
                    break;
                }
                if (g1 - g0).abs() < 1e-300 {
                    break;
                }
                let v2 = v1 - g1 * (v1 - v0) / (g1 - g0);
                (v0, g0) = (v1, g1);
                v1 = v2;
                if !(-0.01..=1.01).contains(&v1) {
                    break;
                }
                g1 = gap(surf.point_at(u, v1.clamp(0.0, 1.0)), &mut hint);
            }
            let Some(v) = found else {
                if std::env::var_os("NURBIX_FILLET_TRACE").is_some() {
                    eprintln!("free_direct: end curve: no v at u {u:.3} (guess {:.4}, last {v1:.4}, gap {g1:.2e})", sa + (sb - sa) * u);
                }
                return None;
            };
            pts.push(surf.point_at(u, v.clamp(0.0, 1.0)));
        }
        if (pts[0] - from).length() > 50.0 * tol || (pts[steps] - to).length() > 50.0 * tol {
            if std::env::var_os("NURBIX_FILLET_TRACE").is_some() {
                eprintln!("free_direct: end curve ends off the corners by {:.2e} and {:.2e} (tol {tol:.1e})", (pts[0] - from).length(), (pts[steps] - to).length());
            }
            return None;
        }
        pts[0] = from;
        pts[steps] = to;
        let (curve, range) = ssi::curve_through(&pts, false, &round, &f.surface, tol, size);
        Some(Arc::new(Edge::spanning(curve, from, to, range.0, range.1)))
    };
    // at a corner the curve with the third face; at a smooth end the round's last section
    // (an arc from face 1's corner to face 2's, as the round's border there)
    let end_edge = |end: &End, k: usize, from: Vec3, to: Vec3, sa: f64, sb: f64| match end {
        End::Corner(face, _) => end_curve(*face, from, to, sa, sb),
        End::Smooth => Some(Arc::new(Edge::spanning(
            Curve::Nurbs(Arc::new(sections[k].clone())),
            from,
            to,
            0.0,
            1.0,
        ))),
    };
    let a0 = need!(
        end_edge(&end0, k0, q10, q20, s10, s20),
        "no curve with the start face"
    );
    let a1 = need!(
        end_edge(&end1, k1, q11, q21, s11, s21),
        "no curve with the end face"
    );
    let k1e = Arc::new(Edge::spanning(c1.clone(), q10, q11, s10, s11));
    let k2e = Arc::new(Edge::spanning(c2.clone(), q20, q21, s20, s21));
    // (the middle of one station's own arc, against that station's centre)
    let mid = balls.len() / 2;
    let p = sections[mid].point_at(0.5);
    let out = splice(
        part,
        &Band {
            edge: &edge,
            faces: [f1, f2],
            forward: fw1,
            ends: [&end0, &end1],
            along: [t0, tn],
            contacts: [&k1e, &k2e],
            across: [&a0, &a1],
            surface: &round,
            out: (
                p,
                if convex {
                    p - balls[mid].0
                } else {
                    balls[mid].0 - p
                },
            ),
            convex,
            tol,
        },
    )?;
    // On the round's side: at every station on the edge the middle of the arc lies in the
    // solid on a convex edge (the round cuts the corner off) and outside it on a concave one
    // (it fills the corner in), against both faces' tangent planes where the ball touches.
    // (A volume taken from the triangles cannot tell: their own error is far larger than a
    // small round.)
    let mut hints = [None, None];
    for k in k0..=k1 {
        let (_, q) = balls[k];
        let m = sections[k].point_at(0.5);
        for (side, f) in [(0, f1), (1, f2)] {
            let (_, n) = foot(part, f, q[side], &mut hints[side]);
            let into = (m - q[side]).dot(n);
            let wrong = if convex {
                into > 1e-9 * r
            } else {
                into < -1e-9 * r
            };
            need!(
                (!wrong).then_some(()),
                "the round is on the wrong side of a face"
            );
        }
    }
    if std::env::var_os("NURBIX_FILLET_TRACE").is_some() {
        eprintln!(
            "free_direct: done, {:.3?} -> {:.3?}, ends {} / {}",
            v0,
            v1,
            if pre > 0 { "corner" } else { "smooth" },
            if post > 0 { "corner" } else { "smooth" }
        );
    }
    Some(out)
}

/// A face put in an edge's place: what [`splice`] needs to know of it.
pub(super) struct Band<'a> {
    pub edge: &'a Arc<Edge>,
    /// The two faces at the edge, and how the first uses it.
    pub faces: [usize; 2],
    pub forward: bool,
    /// The edge's ends, and its direction at each.
    pub ends: [&'a End; 2],
    pub along: [Vec3; 2],
    /// The new face's borders with the two faces, run from the edge's start to its end.
    pub contacts: [&'a Arc<Edge>; 2],
    /// Its borders at the edge's start and end, run from the first face to the second.
    pub across: [&'a Arc<Edge>; 2],
    pub surface: &'a Surface,
    /// A point of the face and the direction out of the solid there.
    pub out: (Vec3, Vec3),
    pub convex: bool,
    pub tol: f64,
}

/// `part` with the edge replaced by the face `band`: the two faces cut back to its borders,
/// the end faces' corners cut off along its ends (or filled out to them), a flat cap at a
/// smooth end. `None` unless every edge comes out used once each way and the result closes.
pub(super) fn splice(part: &Part, band: &Band) -> Option<Part> {
    let (edge, [f1, f2], fw1, tol) = (band.edge, band.faces, band.forward, band.tol);
    let ([end0, end1], [t0, tn]) = (band.ends, band.along);
    let ([k1e, k2e], [a0, a1]) = (band.contacts, band.across);
    let (round, convex) = (band.surface, band.convex);
    let (v0, v1) = (edge.start, edge.end);
    // the side edges cut back to the corners (at a corner end), and the cap's sides (at a
    // smooth end): from the corner on each face straight to the end, where the plane square to
    // the edge meets that face (a face's line there: a plane's, a cylinder's or a cone's
    // through the end along its axis; any other face is left to the cutter)
    let mut cut: Vec<(Arc<Edge>, Arc<Edge>)> = Vec::new();
    let mut cut_at: [Option<[Arc<Edge>; 2]>; 2] = [None, None];
    let mut caps: [Option<[Arc<Edge>; 2]>; 2] = [None, None];
    let on_face = |f: usize, a: Vec3, b: Vec3| {
        let mut hint = None;
        (1..8).all(|i| {
            let p = a + (b - a) * (i as f64 / 8.0);
            (foot(part, f, p, &mut hint).0 - p).length() < tol
        })
    };
    for (j, (end, v, qa, qb)) in [
        (end0, v0, k1e.start, k2e.start),
        (end1, v1, k1e.end, k2e.end),
    ]
    .into_iter()
    .enumerate()
    {
        match end {
            End::Corner(_, sides) => {
                let mut left = sides.clone();
                for (k, q) in [qa, qb].into_iter().enumerate() {
                    // (one edge may leave the corners at both ends: a hole through the side
                    // of a boss. It is cut at both)
                    let whole = cut
                        .iter()
                        .find(|(from, _)| Arc::ptr_eq(from, &sides[k]))
                        .map_or(&sides[k], |(_, to)| to)
                        .clone();
                    let piece = need!(trimmed(&whole, v, q, tol), "side edge not cut");
                    cut.retain(|(from, _)| !Arc::ptr_eq(from, &sides[k]));
                    cut.push((sides[k].clone(), piece.clone()));
                    if let (1, Some(first)) = (j, &mut cut_at[0]) {
                        for e in first.iter_mut().filter(|e| Arc::ptr_eq(e, &whole)) {
                            *e = piece.clone();
                        }
                    }
                    left[k] = piece;
                }
                cut_at[j] = Some(left);
            }
            End::Smooth => {
                need!(
                    ((qa - v).length() > tol && (qb - v).length() > tol).then_some(()),
                    "a cap side of no length"
                );
                need!(
                    (on_face(f1, qa, v) && on_face(f2, qb, v)).then_some(()),
                    "a cap side off its face"
                );
                let line =
                    |q: Vec3| Arc::new(Edge::new(Curve::Line { o: q, dir: v - q }, q, v, true));
                caps[j] = Some([line(qa), line(qb)]);
            }
        }
    }
    let mut out = part.clone();
    let swap = |faces: &mut Vec<Face>, from: &Arc<Edge>, to: &Arc<Edge>| {
        for f in faces.iter_mut() {
            for c in f.loops.iter_mut().flat_map(|l| l.coedges.iter_mut()) {
                if Arc::ptr_eq(&c.edge, from) {
                    c.edge = to.clone();
                }
            }
        }
    };
    for (from, to) in &cut {
        swap(&mut out.faces, from, to);
    }
    // the two faces: the edge becomes their contact curve (run the way the edge was), with
    // a cap's side between it and a smooth end
    for (side, f, k) in [(0, f1, k1e), (1, f2, k2e)] {
        let at_start = caps[0].as_ref().map(|c| c[side].clone());
        let at_end = caps[1].as_ref().map(|c| c[side].clone());
        for l in out.faces[f].loops.iter_mut() {
            while let Some(i) = l.coedges.iter().position(|c| Arc::ptr_eq(&c.edge, edge)) {
                let use_ = |edge: &Arc<Edge>, forward: bool| CoEdge {
                    edge: edge.clone(),
                    forward,
                };
                let seq: Vec<CoEdge> = if l.coedges[i].forward {
                    // v0 -> q0, the contact curve, q1 -> v1
                    at_start
                        .iter()
                        .map(|e| use_(e, false))
                        .chain([use_(k, true)])
                        .chain(at_end.iter().map(|e| use_(e, true)))
                        .collect()
                } else {
                    at_end
                        .iter()
                        .map(|e| use_(e, false))
                        .chain([use_(k, false)])
                        .chain(at_start.iter().map(|e| use_(e, true)))
                        .collect()
                };
                l.coedges.splice(i..=i, seq);
            }
        }
    }
    // the end faces: the corner between the two cut edges replaced by the end curve
    for (end, cut, a) in [(end0, &cut_at[0], a0), (end1, &cut_at[1], a1)] {
        let (End::Corner(end, _), Some(s)) = (end, cut) else {
            continue;
        };
        let end = *end;
        let mut done = false;
        for l in out.faces[end].loops.iter_mut() {
            let m = l.coedges.len();
            let pos = |e: &Arc<Edge>| l.coedges.iter().position(|c| Arc::ptr_eq(&c.edge, e));
            let (Some(i), Some(j)) = (pos(&s[0]), pos(&s[1])) else {
                continue;
            };
            // the arc goes between them, from where the first (in the loop's order) ends
            let (first, second) = if (i + 1) % m == j {
                (i, j)
            } else if (j + 1) % m == i {
                (j, i)
            } else {
                return None;
            };
            let fc = &l.coedges[first];
            let end_pt = if fc.forward {
                fc.edge.end
            } else {
                fc.edge.start
            };
            let forward = (a.start - end_pt).length() < (a.end - end_pt).length();
            l.coedges.insert(
                first + 1,
                CoEdge {
                    edge: a.clone(),
                    forward,
                },
            );
            let _ = second;
            done = true;
            break;
        }
        if !done {
            return None;
        }
    }
    // the round face: each of its edges the other way from its neighbour's use
    let k1_fw = !fw1;
    let ring = if k1_fw {
        // q10 -> q11, then the end curve at v1 from face 1's corner to face 2's, back along
        // contact curve 2, and the end curve at v0 from face 2's corner to face 1's
        vec![
            CoEdge {
                edge: k1e.clone(),
                forward: true,
            },
            CoEdge {
                edge: a1.clone(),
                forward: true,
            },
            CoEdge {
                edge: k2e.clone(),
                forward: false,
            },
            CoEdge {
                edge: a0.clone(),
                forward: false,
            },
        ]
    } else {
        vec![
            CoEdge {
                edge: k1e.clone(),
                forward: false,
            },
            CoEdge {
                edge: a0.clone(),
                forward: true,
            },
            CoEdge {
                edge: k2e.clone(),
                forward: true,
            },
            CoEdge {
                edge: a1.clone(),
                forward: false,
            },
        ]
    };
    let (p, out_dir) = band.out;
    let (u, v) = round.inverse(p, None);
    let same_sense = round.normal(u, v).dot(out_dir) > 0.0;
    out.faces.push(Face {
        surface: round.clone(),
        same_sense,
        loops: vec![Loop { coedges: ring }],
    });
    // the caps at smooth ends: flat, square to the edge, between the round's last section
    // and the two faces' sides; each edge the other way from its use by its neighbour,
    // facing back along the edge on a convex edge (the corner past the end is kept) and on
    // past the end on a concave one
    for (cap, arc_edge, v, inward) in [(&caps[0], a0, v0, t0), (&caps[1], a1, v1, tn * -1.0)] {
        let Some([s1, s2]) = cap else {
            continue;
        };
        let used = |e: &Arc<Edge>| {
            out.faces
                .iter()
                .flat_map(|f| &f.loops)
                .flat_map(|l| &l.coedges)
                .find(|c| Arc::ptr_eq(&c.edge, e))
                .map(|c| c.forward)
        };
        let mut left: Vec<CoEdge> = need!(
            [arc_edge, s1, s2]
                .into_iter()
                .map(|e| {
                    used(e).map(|f| CoEdge {
                        edge: e.clone(),
                        forward: !f,
                    })
                })
                .collect::<Option<Vec<_>>>(),
            "a cap's edge without its neighbour"
        );
        let head = |c: &CoEdge| if c.forward { c.edge.end } else { c.edge.start };
        let tail = |c: &CoEdge| if c.forward { c.edge.start } else { c.edge.end };
        let mut ring = vec![left.remove(0)];
        while !left.is_empty() {
            let at = head(ring.last().expect("ring"));
            let i = need!(
                left.iter().position(|c| (tail(c) - at).length() < tol),
                "a cap's edges do not close"
            );
            ring.push(left.remove(i));
        }
        let outward = if convex { inward } else { inward * -1.0 };
        let x = unit(s1.start - v);
        out.faces.push(Face {
            surface: Surface::Plane(crate::geom::Frame::new(v, outward, x)),
            same_sense: true,
            loops: vec![Loop { coedges: ring }],
        });
    }
    // every edge once each way
    let mut uses: HashMap<*const Edge, [usize; 2]> = HashMap::new();
    for c in out
        .faces
        .iter()
        .flat_map(|f| &f.loops)
        .flat_map(|l| &l.coedges)
    {
        uses.entry(Arc::as_ptr(&c.edge)).or_default()[c.forward as usize] += 1;
    }
    need!(
        uses.values().all(|u| *u == [1, 1]).then_some(()),
        "edges not used once each way"
    );
    need!(
        rim_result_is_sound(&out).then_some(()),
        "result does not tessellate closed"
    );
    out.name = part.name.clone();
    out.color = part.color;
    Some(out)
}

/// Where a straight edge between two planes ends on an earlier round (one of its faces runs
/// on there into a circular arc tangent to the edge: the end of that round): the solids to
/// cut away (or add, on a concave edge) after rounding the edge with radius `r`, so that the
/// two rounds meet in a mitre. The edge was cut short by the earlier round, so its own round
/// stops where that one begins and leaves a lip over it; each solid is the round's section
/// carried on past such an end as far as the earlier round reaches (its radius).
pub(super) fn mitre_prisms(part: &Part, edge_index: usize, r: f64) -> Vec<(Part, bool)> {
    use crate::profile::{extrude, Loop2, Profile, Seg2};
    let mut out = Vec::new();
    let edges = part.edges();
    let Some(edge) = edges.get(edge_index) else {
        return out;
    };
    if !matches!(edge.curve, Curve::Line { .. }) {
        return out;
    }
    let uses = faces_of(part, edge);
    let [(f1, fw1), (f2, fw2)] = uses.as_slice() else {
        return out;
    };
    if !matches!(part.faces[*f1].surface, Surface::Plane(_))
        || !matches!(part.faces[*f2].surface, Surface::Plane(_))
    {
        return out;
    }
    let tol = 1e-7 * diag_of(part).max(1.0);
    let t = unit(edge.end - edge.start);
    for (v, t_out) in [(edge.start, t * -1.0), (edge.end, t)] {
        // the earlier round's end arc at v, tangent to the edge, on one of its faces
        let reach = [*f1, *f2].iter().find_map(|&f| {
            part.faces[f]
                .loops
                .iter()
                .flat_map(|l| &l.coedges)
                .find_map(|c| {
                    let Curve::Circle { radius, .. } = &c.edge.curve else {
                        return None;
                    };
                    let at = if (c.edge.start - v).length() < tol {
                        c.edge.start
                    } else if (c.edge.end - v).length() < tol {
                        c.edge.end
                    } else {
                        return None;
                    };
                    let tangent = unit(c.edge.curve.tangent(c.edge.curve.inverse(at)));
                    (tangent.dot(t).abs() > 1.0 - 1e-6).then_some(*radius)
                })
        });
        let Some(reach) = reach else {
            continue;
        };
        let mut hints = [None, None];
        let Some((c, q, convex)) = ball(part, [*f1, *f2], v, t, [*fw1, *fw2], r, 1e-6, &mut hints)
        else {
            continue;
        };
        // the section in a frame at v: x towards the first contact, z on past the end
        let x = unit(q[0] - v);
        let y = t_out.cross(x);
        let flat = |p: Vec3| [(p - v).dot(x), (p - v).dot(y)];
        let (a, b, o) = (flat(q[0]), flat(q[1]), flat(c));
        let angle = |p: [f64; 2]| (p[1] - o[1]).atan2(p[0] - o[0]);
        let (a0, mut a1) = (angle(a), angle(b));
        // the short way round
        while a1 - a0 > std::f64::consts::PI {
            a1 -= std::f64::consts::TAU;
        }
        while a0 - a1 > std::f64::consts::PI {
            a1 += std::f64::consts::TAU;
        }
        // (its sides stood off the faces, out where there is no material on a convex edge
        // and into the solid on a concave one, so that none lies on a face of the part)
        let mut h2 = [None, None];
        let away = |k: usize, h: &mut [Option<(f64, f64)>; 2]| {
            let (_, n) = foot(part, [*f1, *f2][k], q[k], &mut h[k]);
            let n = if convex { n } else { n * -1.0 };
            [n.dot(x), n.dot(y)]
        };
        let (n1, n2) = (away(0, &mut h2), away(1, &mut h2));
        let m = 0.5 * r;
        let a_out = [a[0] + n1[0] * m, a[1] + n1[1] * m];
        let b_out = [b[0] + n2[0] * m, b[1] + n2[1] * m];
        let corner = [(n1[0] + n2[0]) * m, (n1[1] + n2[1]) * m];
        let segs = vec![
            Seg2::Line { a: a_out, b: a },
            Seg2::Arc {
                center: o,
                r,
                a0,
                a1,
            },
            Seg2::Line { a: b, b: b_out },
            Seg2::Line {
                a: b_out,
                b: corner,
            },
            Seg2::Line {
                a: corner,
                b: a_out,
            },
        ];
        let mut ring = Loop2 { segs };
        if ring.signed_area() < 0.0 {
            ring = ring.reversed();
        }
        let back = 0.02 * r;
        let frame = crate::geom::Frame {
            o: v - t_out * back,
            x,
            y,
            z: t_out,
        };
        let profile = Profile {
            outer: ring,
            holes: Vec::new(),
        };
        if let Ok(prism) = extrude(&profile, &frame, reach + 2.0 * back) {
            out.push((prism, !convex));
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::primitives::box_part;
    use crate::tess::{tessellate_part, TessParams};

    fn volume(p: &Part) -> f64 {
        let (mut m, rep) = tessellate_part(
            p,
            &TessParams {
                deflection: 1e-4,
                max_angle: 0.02,
                refine: true,
            },
        );
        assert_eq!(rep.failed_faces, 0);
        m.weld(1e-7);
        assert!(m.is_watertight());
        m.signed_volume()
    }

    /// A box's edge rounded on the faces themselves: the volume taken is (1 - pi/4) r^2 L,
    /// and the round's borders lie on the two faces.
    #[test]
    fn a_box_edge_rounded_directly_loses_the_right_volume() {
        let (r, l) = (1.5, 10.0);
        let b = box_part(l, 6.0, 4.0);
        let edges = b.edges();
        // an edge along x
        let k = (0..edges.len())
            .find(|&i| {
                let e = &edges[i];
                ((e.end - e.start).length() - l).abs() < 1e-9
            })
            .unwrap();
        let out = free_direct(&b, k, r, false, true).expect("rounded");
        let lost = volume(&b) - volume(&out);
        let want = (1.0 - std::f64::consts::FRAC_PI_4) * r * r * l;
        assert!((lost - want).abs() < 2e-3 * want, "{lost} vs {want}");
        assert_eq!(out.faces.len(), b.faces.len() + 1);
    }

    /// The full circle `rim` (centre `o`, radius `rad`, about z, starting on +x) split in three
    /// arcs, at 0, 90° and 270°, in every loop that uses it; the arcs.
    fn split_rim(part: &mut Part, rim: &Arc<Edge>, o: Vec3, rad: f64) -> [Arc<Edge>; 3] {
        use crate::geom::Frame;
        use std::f64::consts::{FRAC_PI_2, PI};
        let frame = Frame {
            o,
            ..Frame::world()
        };
        let at = |a: f64| o + Vec3::new(rad * a.cos(), rad * a.sin(), 0.0);
        let piece = |a: f64, b: f64| {
            Arc::new(Edge::spanning(
                Curve::Circle { frame, radius: rad },
                at(a),
                at(b),
                a,
                b,
            ))
        };
        let arcs = [
            piece(0.0, FRAC_PI_2),
            piece(FRAC_PI_2, 1.5 * PI),
            piece(1.5 * PI, 2.0 * PI),
        ];
        for f in &mut part.faces {
            for l in &mut f.loops {
                if let Some(i) = l.coedges.iter().position(|e| Arc::ptr_eq(&e.edge, rim)) {
                    let fw = l.coedges[i].forward;
                    let mut seq: Vec<CoEdge> = arcs
                        .iter()
                        .map(|e| CoEdge {
                            edge: e.clone(),
                            forward: fw,
                        })
                        .collect();
                    if !fw {
                        seq.reverse();
                    }
                    l.coedges.splice(i..=i, seq);
                }
            }
        }
        arcs
    }

    /// The corner section a round of radius `r` takes or fills, (1 - pi/4) r^2, and how far
    /// its centroid lies from the corner along either face.
    fn corner_section(r: f64) -> (f64, f64) {
        use std::f64::consts::PI;
        let area = (1.0 - PI / 4.0) * r * r;
        let quarter = PI * r * r / 4.0;
        let inset = (r * r * r / 2.0 - quarter * (r - 4.0 * r / (3.0 * PI))) / area;
        (area, inset)
    }

    /// A cylinder whose top rim is split in three arcs (at 0, 90° and 270°, none on the
    /// seam), the arc from 90° to 270° rounded alone: the round stops square to the rim at
    /// both ends, closed by a flat cap each, and takes half the rim's round: the corner's
    /// section carried half round about the axis at its centroid's radius.
    #[test]
    fn half_a_split_rim_rounds_with_flat_caps_at_its_smooth_ends() {
        let (rad, h, r) = (8.0, 16.0, 1.5);
        let mut c = crate::primitives::cylinder_part(rad, h);
        let rim = c.faces[1].loops[0].coedges[0].edge.clone();
        let arcs = split_rim(&mut c, &rim, Vec3::new(0.0, 0.0, h), rad);
        let k = c
            .edges()
            .iter()
            .position(|e| Arc::ptr_eq(e, &arcs[1]))
            .unwrap();
        let out = free_direct(&c, k, r, false, true).expect("rounded");
        // the round and two caps
        assert_eq!(out.faces.len(), c.faces.len() + 3);
        let lost = volume(&c) - volume(&out);
        let (area, inset) = corner_section(r);
        let want = area * std::f64::consts::PI * (rad - inset);
        assert!((lost - want).abs() < 2e-3 * want, "{lost} vs {want}");
    }

    /// The same on a concave rim, a boss's foot on a block: the round fills half the foot,
    /// and the caps face on past its ends.
    #[test]
    fn half_a_split_concave_rim_fills_with_flat_caps() {
        use crate::geom::Frame;
        let (rad, r) = (6.0, 1.2);
        let b = crate::primitives::box_part(30.0, 30.0, 4.0);
        let w = Frame {
            o: Vec3::new(15.0, 15.0, 2.0),
            ..Frame::world()
        };
        let boss = crate::primitives::cylinder_part_in(w, rad, 8.0);
        let mut u = crate::boolean(&b, &boss, nurbix_mesh::csg::BoolOp::Union).expect("union");
        let rim = u
            .edges()
            .into_iter()
            .find(|e| matches!(e.curve, Curve::Circle { .. }) && (e.start.z - 4.0).abs() < 1e-9)
            .expect("the boss's foot");
        let arcs = split_rim(&mut u, &rim, Vec3::new(15.0, 15.0, 4.0), rad);
        let k = u
            .edges()
            .iter()
            .position(|e| Arc::ptr_eq(e, &arcs[1]))
            .unwrap();
        let out = free_direct(&u, k, r, false, true).expect("rounded");
        assert_eq!(out.faces.len(), u.faces.len() + 3);
        let gained = volume(&out) - volume(&u);
        let (area, inset) = corner_section(r);
        let want = area * std::f64::consts::PI * (rad + inset);
        assert!((gained - want).abs() < 2e-3 * want, "{gained} vs {want}");
    }

    /// A hole through a cylinder's top near its rim, breaking out of the side: the arc where
    /// the hole meets the top ends on the cylinder's side, a curved third face. The ball runs
    /// on round the hole past the arc's ends (a section along the arc's tangent that far
    /// would miss so small a hole), and the round takes about the corner's section carried
    /// along the arc at its centroid's radius about the hole's axis.
    #[test]
    fn a_hole_breaking_out_of_a_rim_is_rounded_along_its_arc() {
        use crate::geom::Frame;
        let (rad, h, hole, r) = (8.0, 16.0, 0.66, 0.3);
        let c = crate::primitives::cylinder_part(rad, h);
        let axis = Vec3::new(-7.6, 0.0, -1.0);
        let tool = crate::primitives::cylinder_part_in(
            Frame {
                o: axis,
                ..Frame::world()
            },
            hole,
            h + 2.0,
        );
        let cut = crate::boolean(&c, &tool, nurbix_mesh::csg::BoolOp::Subtract).expect("hole");
        let edges = cut.edges();
        let k = (0..edges.len())
            .find(|&i| {
                let e = &edges[i];
                matches!(&e.curve, Curve::Circle { radius, .. } if (radius - hole).abs() < 1e-9)
                    && (e.start.z - h).abs() < 1e-9
            })
            .expect("the hole's arc on the top");
        let e = &edges[k];
        let (ta, tb) = e.range();
        let out = free_direct(&cut, k, r, false, true).expect("rounded");
        let lost = volume(&cut) - volume(&out);
        let (area, inset) = corner_section(r);
        let want = area * (tb - ta).abs() * (hole + inset);
        // (the ends, where the round meets the side aslant, take a little more or less)
        assert!((lost - want).abs() < 0.1 * want, "{lost} vs {want}");
    }

    /// The sides of a twisted loft (ruled B-spline faces) rounded where they meet each other
    /// and the base: closed, less volume, the contact curves on their faces.
    #[test]
    fn edges_of_a_twisted_loft_round_directly() {
        use crate::{tapered_extrude, Frame, Profile};
        let p = tapered_extrude(
            &Profile::rectangle(8.0, 6.0),
            &Frame::world(),
            10.0,
            0.6,
            0.7,
        )
        .unwrap();
        let before = volume(&p);
        let mut done = 0;
        for k in 0..p.edges().len() {
            let Some(out) = free_direct(&p, k, 0.25, false, true) else {
                continue;
            };
            done += 1;
            let after = volume(&out);
            assert!(
                after < before && before - after < 0.25 * 0.25 * 20.0,
                "edge {k}"
            );
            // the round's borders on the faces they meet
            let round = out.faces.last().unwrap();
            for c in &round.loops[0].coedges {
                let others: Vec<&Face> = out
                    .faces
                    .iter()
                    .filter(|f| {
                        !std::ptr::eq(*f, round)
                            && f.loops
                                .iter()
                                .flat_map(|l| &l.coedges)
                                .any(|d| Arc::ptr_eq(&d.edge, &c.edge))
                    })
                    .collect();
                assert_eq!(others.len(), 1);
                let (ta, tb) = c.edge.range();
                for i in 0..=8 {
                    let q = c.edge.curve.point(ta + (tb - ta) * i as f64 / 8.0);
                    let (u, v) = others[0].surface.inverse(q, None);
                    let off = (others[0].surface.point(u, v) - q).length();
                    assert!(off < 1e-3, "edge {k}: border off its face by {off}");
                }
            }
        }
        assert!(done >= 8, "only {done} edges rounded");
    }
}
