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
//! A chain can also be rounded link after link ([`linked`]), where its links end at sharp corners
//! on one another as lone edges do (a blade's sharp tail): at a joint, where the edge runs on
//! smoothly though a face may give way to the next, the round stops at the ball that touches the
//! seam between those two. A cap closes the solid there until the next link goes on from the
//! same ball.
//!
//! The result is taken only when every edge is used once each way, it tessellates closed and
//! the round lies on its side of both faces (in the solid on a convex edge, outside it on a
//! concave one); else `None` and the cutter is tried.

use super::free::stations;
use super::{diag_of, faces_of};
use crate::geom::{Curve, Frame, Surface};
use crate::ssi;
use crate::topo::{CoEdge, Edge, Face, Loop, Part};
use nurbix_nurbs::{NurbsCurve, NurbsSurface, Vec3, Vec4};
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

/// The least angle at an edge that a chamfer is still told the side of.
pub(super) const FLAT: f64 = 1e-3;

/// A chamfer's section at the point `e` of the edge (tangent `t`): the points of the two faces
/// `wide` away from it square to the edge, and a point on the solid's side of the line between
/// them on a convex edge (on the side away from the edge on a concave one), as the ball's
/// centre is for a round.
pub(super) fn bevel(
    part: &Part,
    faces: [usize; 2],
    e: Vec3,
    t: Vec3,
    fw: [bool; 2],
    wide: [f64; 2],
    hints: &mut [Option<(f64, f64)>; 2],
) -> Option<(Vec3, [Vec3; 2], bool)> {
    let (_, n1) = foot(part, faces[0], e, &mut hints[0]);
    let (_, n2) = foot(part, faces[1], e, &mut hints[1]);
    let along = |f: bool| if f { t } else { t * -1.0 };
    let convex = n1.cross(n2).dot(along(fw[0])) > 0.0;
    let into = [unit(n1.cross(along(fw[0]))), unit(n2.cross(along(fw[1])))];
    if into[0].cross(into[1]).length() < FLAT {
        return None;
    }
    let mut q = [Vec3::ZERO; 2];
    for k in 0..2 {
        let w = wide[k];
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
        if !settled || (p - x).length() > 1e-6 * w.max(1.0) || (x - e).dot(into[k]) <= 0.0 {
            return None;
        }
        q[k] = x;
    }
    // (faces almost in one plane at the edge that curve the other way before that: the line between
    // the two places runs on the wrong side of the edge, or of a face where it leaves it, and
    // would fill in what is to be taken off)
    let mid = q[0] + q[1] - e * 2.0;
    let mut wrong = (mid.dot(n1 + n2) < 0.0) != convex;
    for (k, to) in [(0, q[1] - q[0]), (1, q[0] - q[1])] {
        let (_, n) = foot(part, faces[k], q[k], &mut hints[k]);
        wrong |= (to.dot(n) < 0.0) != convex;
    }
    if into[0].dot(into[1]) < 0.0 && wrong {
        return None;
    }
    Some((q[0] + q[1] - e, q, convex))
}

/// The arc of the ball about `c` from `a` to `b` (the short way), a rational quadratic.
pub(super) fn arc(c: Vec3, a: Vec3, b: Vec3) -> Option<NurbsCurve> {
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

/// The parameters at which two curves meet, from the places nearest `from`: found along their
/// tangents, so at a slight angle too (where going from the one to the nearest place of the other
/// and back hardly comes on).
fn meeting(c: &Curve, d: &Curve, from: Vec3, tol: f64) -> Option<(f64, f64)> {
    let within = |c: &Curve, t: f64| match c {
        Curve::Nurbs(n) => t.clamp(n.domain().0, n.domain().1),
        _ => t,
    };
    let (mut s, mut t) = (c.inverse(from), d.inverse(from));
    for _ in 0..50 {
        let gap = d.point(t) - c.point(s);
        if gap.length() < 1e-2 * tol {
            return Some((s, t));
        }
        let (a, b) = (c.tangent(s), d.tangent(t));
        let (aa, bb, ab) = (a.dot(a), b.dot(b), a.dot(b));
        let det = aa * bb - ab * ab;
        if det <= 1e-6 * aa * bb {
            return None;
        }
        let (ga, gb) = (gap.dot(a), gap.dot(b));
        s = within(c, s + (ga * bb - gb * ab) / det);
        t = within(d, t + (ga * ab - gb * aa) / det);
    }
    None
}

/// Where the curve `c` crosses the edge `e` (both on one face), from `guess`: the edge's point
/// there and the curve's parameter.
fn crossing(c: &Curve, e: &Edge, guess: Vec3, tol: f64, loose: f64) -> Option<(Vec3, f64)> {
    let from = |mut x: Vec3| {
        for _ in 0..200 {
            let s = c.inverse(x);
            let p = c.point(s);
            let q = e.curve.point(param_in(e, p));
            if (p - q).length() < 0.1 * tol {
                return Some((q, s));
            }
            if (q - x).length() < 1e-3 * tol {
                // settled apart: they do not cross here
                return ((p - q).length() < loose).then_some((q, s));
            }
            x = q;
        }
        None
    };
    // (beside the middle of an arc its nearest point may be the wrong end: from along it then)
    from(guess)
        .or_else(|| {
            let (a, b) = e.range();
            let along = (0..=8).map(|k| e.curve.point(a + (b - a) * k as f64 / 8.0));
            let found = along.filter_map(from);
            found.min_by(|x, y| {
                let far = |x: &(Vec3, f64)| (x.0 - guess).length();
                far(x).total_cmp(&far(y))
            })
        })
        .or_else(|| {
            let (s, t) = meeting(c, &e.curve, guess, tol)?;
            let x = e.curve.point(t);
            ((e.curve.point(param_in(e, x)) - x).length() < tol).then_some((x, s))
        })
}

/// The faces at an end `v` of the edge besides its two: the third face, and its edges with
/// each of the two that end at `v`, taken on past vertices where only the two faces meet (a
/// rim split in pieces).
fn end_of(
    part: &Part,
    v: Vec3,
    faces: [usize; 2],
    edge: &Arc<Edge>,
    tol: f64,
) -> Option<(usize, [Vec<Arc<Edge>>; 2])> {
    let at = |e: &Arc<Edge>, v: Vec3| (e.start - v).length() < tol || (e.end - v).length() < tol;
    let touches = |e: &Arc<Edge>| at(e, v);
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
    let third = third?;
    let all = part.edges();
    let run = |first: Arc<Edge>, f: usize| -> Vec<Arc<Edge>> {
        let mut run = vec![first];
        let mut from = v;
        while run.len() < 8 {
            let last = run.last().expect("a first piece");
            let to = far_end(last, from);
            let there: Vec<&Arc<Edge>> = all
                .iter()
                .filter(|e| !e.is_degenerate() && at(e, to) && !Arc::ptr_eq(e, last))
                .collect();
            let [next] = there[..] else {
                break;
            };
            if Arc::ptr_eq(next, edge) {
                break;
            }
            let mut two = users(next);
            two.sort_unstable();
            if two != [f.min(third), f.max(third)] || run.iter().any(|e| Arc::ptr_eq(e, next)) {
                break;
            }
            from = to;
            run.push(next.clone());
        }
        run
    };
    Some((third, [run(s1, faces[0]), run(s2, faces[1])]))
}

/// The end of `e` away from its end at `v`.
pub(super) fn far_end(e: &Edge, v: Vec3) -> Vec3 {
    if (e.start - v).length() < (e.end - v).length() {
        e.end
    } else {
        e.start
    }
}

/// How the new face's border on one of the two faces ends at a corner.
#[derive(Clone)]
pub(super) enum Reach {
    /// On this piece of the side edge (those before it go).
    On(usize),
    /// Just at the far end of the side edge, which goes whole: where an earlier round's border
    /// and this one's meet on the edge of their two faces.
    All,
    /// Past the corner: the face goes on round it, and the third face is taken on through it as
    /// far as the border. The side edge made longer that much.
    Longer(Arc<Edge>),
    /// The same, with an edge of its own from the border to the corner.
    More(Arc<Edge>),
}

/// How far from the corner `v` the round of `edge` with radius `r` takes the border of face `f`
/// along `side`, the third edge there: where the ball rolled on (or not yet as far) touches the
/// face on that edge.
pub(super) fn reach_along(
    part: &Part,
    edge: &Arc<Edge>,
    side: &Edge,
    f: usize,
    v: Vec3,
    r: f64,
) -> Option<f64> {
    let uses = super::faces_of(part, edge);
    let [(f1, fw1), (f2, fw2)] = uses[..] else {
        return None;
    };
    let (a, b) = edge.range();
    let t = unit(edge.curve.tangent(edge.curve.inverse(v))) * (b - a).signum();
    let mut hints = [None, None];
    let mut on = v;
    for _ in 0..30 {
        let (_, q, _) = ball(part, [f1, f2], on, t, [fw1, fw2], r, 2e-2, &mut hints)?;
        let q = q[(f == f2) as usize];
        // (past its end too, where it is but a piece of a circle or a line)
        let near = side.curve.point(match side.curve {
            Curve::Line { .. } | Curve::Circle { .. } => side.curve.inverse(q),
            _ => param_in(side, q),
        });
        let step = (near - q).dot(t);
        if step.abs() < 1e-9 * r {
            return Some((near - v).length());
        }
        on += t * step;
        if (on - v).length() > 5.0 * r {
            break;
        }
    }
    None
}

/// The direction in which the side edge `e` leaves the corner `v`.
pub(super) fn leaving(e: &Edge, v: Vec3) -> Vec3 {
    let t = unit(e.curve.tangent(e.curve.inverse(v)));
    let (a, b) = e.range();
    let from_start = (e.start - v).length() < (e.end - v).length();
    if from_start == (b > a) {
        t
    } else {
        t * -1.0
    }
}

/// Whether a face goes on round the corner `v` of the edge `edge`: its side edge leaves to the
/// other side of the edge than the face lies on (`into`).
pub(super) fn goes_round(side: &Edge, edge: &Edge, v: Vec3, into: Vec3) -> bool {
    let way = leaving(side, v);
    let d = way.dot(into);
    let back = way.dot(leaving(edge, v)) > 0.99;
    if d.abs() > 0.02 && !back {
        return d < 0.0;
    }
    // (square to it at first, as an earlier round's own end is, or back along the edge, the face
    // coming to a point between the two: where it goes then)
    let (a, b) = side.range();
    let from_start = (side.start - v).length() < (side.end - v).length();
    let on = |t: f64| {
        side.curve.point(if from_start {
            a + (b - a) * t
        } else {
            b - (b - a) * t
        })
    };
    let (from, to) = (on(0.0), on(0.1));
    let gone = to - from;
    if back {
        let by = edge.curve.point(param_in(edge, to));
        return (to - by).dot(into) < -1e-6 * gone.length();
    }
    gone.dot(into) < -1e-3 * gone.length()
}

/// The side edge `now`, its end at the corner `v` taken on as far as `longer` goes there.
fn joined(longer: &Edge, now: &Edge, v: Vec3) -> Edge {
    let at_start = (now.start - v).length() < (now.end - v).length();
    if let Curve::Line { .. } = now.curve {
        // (`longer` runs from the border on; the edge keeps its own direction, which its faces
        // use it by)
        let (q, far) = (longer.start, far_end(now, v));
        let (a, b) = if at_start { (q, far) } else { (far, q) };
        return Edge::new(Curve::Line { o: a, dir: b - a }, a, b, true);
    }
    let ((la, lb), (na, nb)) = (longer.range(), now.range());
    if at_start {
        Edge::spanning(now.curve.clone(), longer.start, now.end, la, nb)
    } else {
        Edge::spanning(now.curve.clone(), now.start, longer.end, na, lb)
    }
}

/// The point `d` along the meeting of two faces taken on past the edge's end `v`, which it
/// leaves in the direction `out`, and the direction there.
fn carried_on(part: &Part, faces: [usize; 2], v: Vec3, out: Vec3, d: f64) -> Option<(Vec3, Vec3)> {
    let steps = 12;
    let h = d / steps as f64;
    let (mut x, mut t) = (v, out);
    let mut hints = [None, None];
    for _ in 0..steps {
        let guess = x + t * h;
        let mut y = guess;
        let mut settled = false;
        for _ in 0..30 {
            let (pa, na) = foot(part, faces[0], y, &mut hints[0]);
            let (pb, nb) = foot(part, faces[1], y, &mut hints[1]);
            let det = na.dot(nb.cross(t));
            if det.abs() < 1e-3 {
                return None;
            }
            let step = (nb.cross(t) * (pa - y).dot(na)
                + t.cross(na) * (pb - y).dot(nb)
                + na.cross(nb) * (guess - y).dot(t))
                * (1.0 / det);
            y += step;
            if step.length() < 1e-10 * d {
                settled = true;
                let n = unit(na.cross(nb));
                t = if n.dot(t) < 0.0 { n * -1.0 } else { n };
                break;
            }
        }
        if !settled || (y - guess).length() > h {
            return None;
        }
        x = y;
    }
    Some((x, t))
}

/// Where the edge's course is `d` past its end `v`, which it leaves in the direction `out`, and
/// the direction there (in the sense of `travel`): round its circle for an arc, else along the
/// meeting of its two faces, or straight on where they have none.
pub(super) fn run_on(
    part: &Part,
    faces: [usize; 2],
    edge: &Edge,
    v: Vec3,
    out: Vec3,
    d: f64,
    travel: Vec3,
) -> (Vec3, Vec3) {
    if !matches!(edge.curve, Curve::Circle { .. }) {
        if let Some((p, t)) = carried_on(part, faces, v, out, d) {
            let same = t.dot(out) * travel.dot(out) >= 0.0;
            return (p, if same { t } else { t * -1.0 });
        }
    }
    run_on_of(edge, d)(v, out, d, travel)
}

/// Points from `q` to `v` along the meeting of two faces (`None` for the plane through `v`
/// square to `n`), both of which hold both points.
fn traced(
    part: &Part,
    on: [Option<usize>; 2],
    n: Vec3,
    q: Vec3,
    v: Vec3,
    tol: f64,
) -> Option<Vec<Vec3>> {
    let along = unit(v - q);
    let steps = 16;
    let mut hints = [None, None];
    let mut pts = vec![q];
    for i in 1..steps {
        let guess = q + (v - q) * (i as f64 / steps as f64);
        let mut x = guess;
        let mut settled = false;
        for _ in 0..50 {
            let mut at = |k: usize| match on[k] {
                Some(f) => foot(part, f, x, &mut hints[k]),
                None => (v, n),
            };
            let ((pa, na), (pb, nb)) = (at(0), at(1));
            let gaps = [(pa - x).dot(na), (pb - x).dot(nb), (guess - x).dot(along)];
            let det = na.dot(nb.cross(along));
            if det.abs() < 1e-6 {
                return None;
            }
            let step =
                (nb.cross(along) * gaps[0] + along.cross(na) * gaps[1] + na.cross(nb) * gaps[2])
                    * (1.0 / det);
            x += step;
            if step.length() < 1e-4 * tol {
                settled = true;
                break;
            }
        }
        if !settled || (x - guess).length() > (v - q).length() {
            return None;
        }
        pts.push(x);
    }
    pts.push(v);
    Some(pts)
}

/// Where `c`, a curve on the first of `faces`, crosses the curve of their edge `side` past its
/// end `v`, near `q`: the point, the parameter there of `c`, and the edge made longer that far.
/// `None` where that curve ends before, or leaves one of the two faces' surfaces.
fn on_its_border(
    part: &Part,
    faces: [usize; 2],
    side: &Edge,
    v: Vec3,
    (c, q): (&Curve, Vec3),
    tol: f64,
) -> Option<(Vec3, f64, Reach)> {
    let (a, b) = side.range();
    let from_start = (side.start - v).length() < (side.end - v).length();
    let near = if from_start { a } else { b };
    // (round a circle the way that is nearer to the corner)
    let param = |p: Vec3| {
        let t = side.curve.inverse(p);
        let turn = side.curve.period();
        turn.map_or(t, |turn| t + ((near - t) / turn).round() * turn)
    };
    let mut x = q;
    let found = (0..60).find_map(|_| {
        let s = c.inverse(x);
        let p = c.point(s);
        let t = param(p);
        let last = std::mem::replace(&mut x, side.curve.point(t));
        ((x - last).length() < 1e-3 * tol && (x - p).length() < tol).then_some((s, t))
    });
    let (s, t) = found.or_else(|| {
        let (s, t) = meeting(c, &side.curve, x, tol)?;
        x = side.curve.point(t);
        Some((s, param(x)))
    })?;
    let past = if from_start { a - t } else { t - b } * (b - a);
    if past <= 0.0
        || side
            .curve
            .period()
            .is_some_and(|turn| (t - near).abs() > 0.4 * turn)
    {
        return None;
    }
    let on_both = (1..=16).all(|k| {
        let p = side.curve.point(near + (t - near) * k as f64 / 16.0);
        faces.iter().all(|&f| {
            let surface = &part.faces[f].surface;
            let (u, v) = surface.inverse(p, None);
            (surface.point(u, v) - p).length() < tol
        })
    });
    if !on_both {
        return None;
    }
    let longer = if let Curve::Line { .. } = side.curve {
        // (from the border on: see [`joined`])
        let far = far_end(side, v);
        Edge::new(Curve::Line { o: x, dir: far - x }, x, far, true)
    } else if from_start {
        Edge::spanning(side.curve.clone(), x, side.end, t, b)
    } else {
        Edge::spanning(side.curve.clone(), side.start, x, a, t)
    };
    Some((x, s, Reach::Longer(Arc::new(longer))))
}

/// The edge between faces `fa` and `fb` from `q`, a point of both past the corner `v`, to `v`:
/// their side edge `side` made longer where its curve goes there, or an edge of its own.
pub(super) fn taken_on(
    part: &Part,
    [fa, fb]: [usize; 2],
    side: &Edge,
    v: Vec3,
    q: Vec3,
    tol: f64,
) -> Option<Reach> {
    let far = far_end(side, v);
    let d = leaving(side, v);
    match &side.curve {
        Curve::Line { .. } if (q - v).cross(d).length() < tol && (q - v).dot(d) < 0.0 => {
            let line = Curve::Line { o: q, dir: far - q };
            return Some(Reach::Longer(Arc::new(Edge::new(line, q, far, true))));
        }
        Curve::Circle { frame, radius } => {
            let (a, b) = side.range();
            let from_start = (side.start - v).length() < (side.end - v).length();
            let (near, other) = if from_start { (a, b) } else { (b, a) };
            let l = frame.local(q);
            let back = -(other - near).signum();
            let turn = ((l.y.atan2(l.x) - near) * back).rem_euclid(std::f64::consts::TAU);
            let t = near + back * turn;
            if (side.curve.point(t) - q).length() < tol
                && turn * radius < 4.0 * (q - v).length()
                && (t - other).abs() < std::f64::consts::TAU - 1e-6
            {
                let e = if from_start {
                    Edge::spanning(side.curve.clone(), q, side.end, t, b)
                } else {
                    Edge::spanning(side.curve.clone(), side.start, q, a, t)
                };
                return Some(Reach::Longer(Arc::new(e)));
            }
        }
        _ => {}
    }
    let pts = traced(part, [Some(fa), Some(fb)], Vec3::ZERO, q, v, tol)?;
    let (sa, sb) = (&part.faces[fa].surface, &part.faces[fb].surface);
    let (curve, range) = ssi::curve_through(&pts, false, sa, sb, tol, diag_of(part).max(1.0));
    Some(Reach::More(Arc::new(Edge::spanning(
        curve, q, v, range.0, range.1,
    ))))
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
    /// A corner where a third face meets the two: that face, and its edges with each (in
    /// pieces, where they run on past vertices of only the two faces).
    Corner(usize, [Vec<Arc<Edge>>; 2]),
    /// The edge runs on smoothly into the next edge between the same two faces (a rim split
    /// in pieces): the round stops square to the edge there.
    Smooth,
    /// The edge runs on smoothly into one that is to be rounded after it ([`linked`]): the
    /// round stops at the ball `Stop`, in a cap that is none of the solid's faces and goes when
    /// the next round comes. Where one of the two faces gives way to another there, on the side
    /// told, it is the ball that touches both in the edge between them.
    Joint(Stop, Option<(usize, Arc<Edge>)>),
    /// The same with the next edge rounded already: its cap goes.
    Capped(Stop, Cap),
}

/// A ball and where it touches the two faces.
#[derive(Clone, Copy)]
pub(super) struct Stop {
    centre: Vec3,
    touches: [Vec3; 2],
    /// Whether nothing is to be rounded after it: its cap is there to stay.
    stays: bool,
}

/// Where the round of a chain's link stopped at a joint of the chain.
#[derive(Clone)]
pub(super) struct Cap {
    /// The joint, and the ball's centre there.
    v: Vec3,
    centre: Vec3,
    /// The round's last section, and from the start and the end of it an edge to the joint each.
    arc: Arc<Edge>,
    sides: [Arc<Edge>; 2],
    /// Whether the arc runs from the second face to the first of the link that comes to it.
    turned: bool,
}

/// What a link of a chain is told of the others: which edges are still to be rounded, and the
/// caps at the joints of those that are.
#[derive(Clone, Default)]
struct Links {
    todo: Vec<Arc<Edge>>,
    caps: Vec<Cap>,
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
        // corner): the contact curve runs beside it and never crosses it (it does one that
        // turns back beside the edge and rises from it: where an earlier round ended on this
        // face)
        if sides
            .iter()
            .any(|s| leaving(edge, v).dot(leaving(&s[0], v)) < -1.0 + 1e-6)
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

/// What an end of a chain's link is, as far as the chain goes.
enum Joint {
    At(End),
    /// A joint, but none that a ball rolls over.
    Lost,
    /// The chain does not go on there.
    None,
}

/// What the end `v` of a link (its edge, faces and which way they use it) is by what is known of
/// the others.
fn joint_at(
    part: &Part,
    (edge, faces, fw): (&Arc<Edge>, [usize; 2], [bool; 2]),
    v: Vec3,
    r: f64,
    links: &Links,
    tol: f64,
) -> Joint {
    let lost = |why: &str| {
        if super::trace() {
            eprintln!("joint at {v:.3?}: {why}");
        }
        Joint::Lost
    };
    let uses = |f: usize, e: &Arc<Edge>| {
        let mut on = part.faces[f].loops.iter().flat_map(|l| &l.coedges);
        on.any(|c| Arc::ptr_eq(&c.edge, e))
    };
    if let Some(cap) = links.caps.iter().find(|c| (c.v - v).length() < tol) {
        let turned = uses(faces[1], &cap.sides[0]);
        let (a, b) = (turned as usize, !turned as usize);
        if !uses(faces[0], &cap.sides[a]) || !uses(faces[1], &cap.sides[b]) {
            return lost("its cap borders other faces");
        }
        let ends = [cap.arc.start, cap.arc.end];
        let stop = Stop {
            centre: cap.centre,
            touches: [ends[a], ends[b]],
            stays: false,
        };
        let cap = Cap {
            turned,
            ..cap.clone()
        };
        return Joint::At(End::Capped(stop, cap));
    }
    let touches = |e: &Arc<Edge>| (e.start - v).length() < tol || (e.end - v).length() < tol;
    let onward = leaving(edge, v) * -1.0;
    let waits = |e: &&Arc<Edge>| touches(e) && onward.dot(leaving(e, v)) > 1.0 - 1e-5;
    if !links.todo.iter().any(|e| waits(&e)) {
        return Joint::None;
    }
    // (that edge as it is by now: one it was made one with may have come to it)
    let all = part.edges();
    let here = all.iter().filter(|e| !e.is_degenerate() && touches(e));
    let others: Vec<&Arc<Edge>> = here.filter(|e| !Arc::ptr_eq(e, edge)).collect();
    let Some(next) = others.iter().copied().find(waits) else {
        return lost("the next edge is gone");
    };
    let others: Vec<&Arc<Edge>> = (others.into_iter())
        .filter(|e| !Arc::ptr_eq(e, next))
        .collect();
    let same = faces.map(|f| uses(f, next));
    let (a, b) = edge.range();
    let t = unit(edge.curve.tangent(edge.curve.inverse(v))) * (b - a).signum();
    let mut hints = [None, None];
    let Some((centre, touches, convex)) = ball(part, faces, v, t, fw, r, 1e-2, &mut hints) else {
        return lost("no ball");
    };
    match (same, &others[..]) {
        ([true, true], []) => Joint::At(End::Joint(
            Stop {
                centre,
                touches,
                stays: false,
            },
            None,
        )),
        ([true, false] | [false, true], [seam]) => {
            let k = same[0] as usize;
            let reach = if convex { -r } else { r };
            // the ball that touches the face giving way right on that edge, and how far it is
            // from touching the other
            let mut hints = [None, None];
            let mut at = |w: f64| {
                let p = seam.curve.point(w);
                let (_, n) = foot(part, faces[k], p, &mut hints[0]);
                let c = p + n * reach;
                let (q, m) = foot(part, faces[1 - k], c, &mut hints[1]);
                ((c - q).dot(m) - reach, c, p, q)
            };
            let (lo, hi) = seam.range();
            let mut w0 = param_in(seam, touches[k]);
            let mut w1 = w0 + 1e-3 * if w0 - lo < hi - w0 { hi - lo } else { lo - hi };
            let mut g0 = at(w0).0;
            for _ in 0..60 {
                let (g1, centre, p, q) = at(w1);
                if g1.abs() < 1e-11 * r.max(1.0) {
                    if (w1 - lo) * (w1 - hi) >= 0.0 {
                        break;
                    }
                    let touches = if k == 0 { [p, q] } else { [q, p] };
                    let stop = Stop {
                        centre,
                        touches,
                        stays: false,
                    };
                    return Joint::At(End::Joint(stop, Some((k, (*seam).clone()))));
                }
                let step = -g1 * (w1 - w0) / (g1 - g0);
                (w0, g0) = (w1, g1);
                w1 += step;
                if !w1.is_finite() {
                    break;
                }
            }
            lost("no ball touches the edge between the faces")
        }
        _ => lost(&format!(
            "faces go on {same:?}, {} edges besides",
            others.len()
        )),
    }
}

/// The edge that `edge` runs on into at its end `v`, where one of its two faces gives way there to
/// another it is smooth with, along one more edge.
pub(super) fn onward(part: &Part, edge: &Arc<Edge>, v: Vec3, tol: f64) -> Option<Arc<Edge>> {
    let touches = |e: &Arc<Edge>| (e.start - v).length() < tol || (e.end - v).length() < tol;
    let here = part.edges().into_iter();
    let here = here.filter(|e| !Arc::ptr_eq(e, edge) && !e.is_degenerate() && touches(e));
    let on = leaving(edge, v) * -1.0;
    let (next, seam): (Vec<_>, Vec<_>) = here.partition(|e| on.dot(leaving(e, v)) > 1.0 - 1e-6);
    let ([next], [seam]) = (&next[..], &seam[..]) else {
        return None;
    };
    (super::lies_smooth(part, seam) && !super::lies_smooth(part, next)).then(|| next.clone())
}

/// The end `v` of an edge rounded alone that runs on there beside another face ([`onward`]): the
/// round stops in a flat cap square to it, one corner of which lies on the edge between the two
/// faces. `None` where that edge leaves askew.
fn at_a_seam(
    part: &Part,
    link: (&Arc<Edge>, [usize; 2], [bool; 2]),
    v: Vec3,
    r: f64,
    tol: f64,
) -> Option<End> {
    let links = Links {
        todo: vec![onward(part, link.0, v, tol)?],
        caps: Vec::new(),
    };
    let Joint::At(End::Joint(stop, Some(seam))) = joint_at(part, link, v, r, &links, tol) else {
        return None;
    };
    let [p, q] = stop.touches.map(|p| p - stop.centre);
    let n = p.cross(q);
    let flat = (v - stop.centre).dot(n).abs() < tol * n.length();
    let straight = matches!(seam.1.curve, Curve::Line { .. });
    let stop = Stop {
        stays: true,
        ..stop
    };
    (flat && straight).then_some(End::Joint(stop, Some(seam)))
}

/// `n` places along the edge as [`stations`], but from and to where the ball stands at the stops
/// (before the edge's end, or past it along its tangent).
fn stations_between(
    edge: &Edge,
    n: usize,
    diag: f64,
    stops: [Option<Stop>; 2],
) -> Option<Vec<(Vec3, Vec3)>> {
    let fine = stations(edge, 401, diag);
    let mut far = vec![0.0];
    for w in fine.windows(2) {
        far.push(far[far.len() - 1] + (w[1].0 - w[0].0).length());
    }
    let total = far[400];
    let at = |s: f64| -> (Vec3, Vec3) {
        if s <= 0.0 || s >= total {
            let (k, past) = if s <= 0.0 { (0, s) } else { (400, s - total) };
            return (fine[k].0 + fine[k].1 * past, fine[k].1);
        }
        let k = far.partition_point(|x| *x < s).clamp(1, 400);
        let x = (s - far[k - 1]) / (far[k] - far[k - 1]).max(1e-300);
        let p = fine[k - 1].0 + (fine[k].0 - fine[k - 1].0) * x;
        let t = edge.curve.inverse(p);
        let way = unit(edge.curve.tangent(t));
        let way = if way.dot(fine[k].1) < 0.0 {
            way * -1.0
        } else {
            way
        };
        (edge.curve.point(t), way)
    };
    // (by the secant method: round a tight nose a big ball's centre moves far faster along the
    // tangent than the place on the edge does)
    let end = |s: f64, stop: Option<Stop>| -> Option<f64> {
        let Some(stop) = stop else {
            return Some(s);
        };
        let r = (stop.centre - stop.touches[0]).length();
        let most = (0.45 * total).max(r);
        let ahead = |s: f64| {
            let (p, t) = at(s);
            (stop.centre - p).dot(t)
        };
        let step = 1e-3 * total;
        let (mut s0, mut s1) = (s - step, s + step);
        let (mut g0, mut g1) = (ahead(s0), ahead(s1));
        for _ in 0..30 {
            if g1.abs() < 1e-12 * diag || g1 == g0 {
                break;
            }
            let next = s1 - g1 * (s1 - s0) / (g1 - g0);
            (s0, g0) = (s1, g1);
            s1 = next.clamp(s - most, s + most);
            g1 = ahead(s1);
        }
        (g1.abs() < 1e-6 * r).then_some(s1)
    };
    let (a, b) = (end(0.0, stops[0])?, end(total, stops[1])?);
    if b - a <= 0.0 {
        return None;
    }
    let place = |i: usize| at(a + (b - a) * i as f64 / (n - 1) as f64);
    Some((0..n).map(place).collect())
}

/// The edges `picked` of `part`, each with those that run on smoothly from it, rounded with
/// radius `r` one after another on the faces themselves: a link of a chain stops at the joint,
/// where the next goes on from the same ball, and at a corner the round that comes later ends on
/// the one before. `None` where any of them cannot be made so or the result is not sound.
pub(super) fn linked(part: &Part, picked: &[usize], r: f64) -> Option<Part> {
    if !(r > 0.0 && r.is_finite()) {
        return None;
    }
    let all = part.edges();
    let mut set: Vec<usize> = Vec::new();
    for &i in picked {
        for k in super::chain::tangent_chain(part, i) {
            if !set.contains(&k) {
                set.push(k);
            }
        }
    }
    // (with nothing to round along one of them there is no round to run on)
    if (set.iter()).any(|&i| super::remains(part, &all[i]).is_none()) {
        return None;
    }
    let order = super::farthest_first(part, &set, r);
    let tiny = 1e-7 * diag_of(part).max(1.0);
    let (still, order): (Vec<usize>, Vec<usize>) =
        (order.into_iter()).partition(|&i| stands_still(part, &all[i], r, tiny));
    let moving = order.len();
    let order = order.iter().chain(&still);
    let edges: Vec<Arc<Edge>> = order.map(|&i| all[i].clone()).collect();
    let near = 1e-6 * diag_of(part).max(1.0);
    if super::trace() {
        eprintln!("linked: {} edges", edges.len());
    }
    let ends: Vec<Vec3> = edges.iter().flat_map(|e| [e.start, e.end]).collect();
    [0.0, 0.5, 1.0].iter().find_map(|&most| {
        let (from, faces) = match most > 0.0 {
            true => widened(part, &ends, 4.0 * r, most)?,
            false => (part.clone(), Vec::new()),
        };
        // (far past a corner where the faces an end stands on hardly turn: the rounds meet there
        // where the first has been taken on to the next face)
        [(4.0, false), (4.0, true), (1.5, true), (12.0, true)]
            .iter()
            .find_map(|&(ext, carried)| {
                let mut out = from.clone();
                let mut links = Links {
                    todo: edges.clone(),
                    caps: Vec::new(),
                };
                for (k, e) in edges.iter().enumerate() {
                    links.todo.retain(|t| !Arc::ptr_eq(t, e));
                    if super::trace() {
                        eprintln!(
                            "linked: {:.3?} -> {:.3?}, taken on by {most}",
                            e.start, e.end
                        );
                    }
                    // (one that is gone was made one with an edge before it)
                    let Some(i) = super::remains(&out, e) else {
                        continue;
                    };
                    if k >= moving {
                        out = stood(&out, e, r, &mut links, tiny)?;
                        continue;
                    }
                    let whole = super::chain::whole_stretch(&out, i);
                    let (on, i) = whole.unwrap_or((out, i));
                    let how = (ext * r, carried);
                    out = free_direct_by(&on, i, r, false, true, how, Some(&mut links))?;
                }
                for &k in &faces {
                    let old = &part.faces[k].surface;
                    // (planes made one on the way leave fewer faces)
                    let Some(f) = out.faces.get_mut(k) else {
                        continue;
                    };
                    let mut on = f.loops.iter().flat_map(|l| &l.coedges);
                    if on.all(|c| lies_on(&c.edge, old, near)) {
                        f.surface = old.clone();
                    }
                }
                let beside = |f: &Face| {
                    let mut on = f.loops.iter().flat_map(|l| &l.coedges);
                    on.any(|c| {
                        !all.iter().any(|e| Arc::ptr_eq(e, &c.edge))
                            && !lies_on(&c.edge, &f.surface, near)
                    })
                };
                let whole = links.caps.is_empty() && !out.faces.iter().any(beside);
                let told = |why: &str| {
                    if super::trace() {
                        eprintln!("linked: {why}");
                    }
                };
                if !whole {
                    told(match links.caps.is_empty() {
                        true => "an edge beside its face",
                        false => "an end left open",
                    });
                    return None;
                }
                let Some(out) = super::used_up::settled(part, out) else {
                    told("not sound");
                    return None;
                };
                if !super::check::within_the_ball(part, &out, &set, r) {
                    told("takes what the ball cannot reach");
                    return None;
                }
                Some(out)
            })
    })
}

/// Whether the ball of the radius `r` stands still along the edge `e` of `part`: along the arc in
/// which a round of its own radius, already there, meets a face square to it.
fn stands_still(part: &Part, e: &Arc<Edge>, r: f64, tol: f64) -> bool {
    let [(f, with), (g, along)] = faces_of(part, e)[..] else {
        return false;
    };
    let (a, b) = e.range();
    let mut hints = [None, None];
    let mut at = |k: f64| {
        let t = a + (b - a) * k;
        let way = unit(e.curve.tangent(t)) * (b - a).signum();
        let p = e.curve.point(t);
        ball(part, [f, g], p, way, [with, along], r, 1e-2, &mut hints).map(|b| b.0)
    };
    let (Some(from), Some(mid), Some(to)) = (at(0.0), at(0.5), at(1.0)) else {
        return false;
    };
    (mid - from).length().max((to - from).length()) < tol && (e.end - e.start).length() > 10.0 * tol
}

/// The edge `e` of `part`, along which the ball stands still ([`stands_still`]), rounded between
/// the two links of its chain that end at it already: the ball's own surface takes the place of
/// their caps.
fn stood(part: &Part, e: &Arc<Edge>, r: f64, links: &mut Links, tol: f64) -> Option<Part> {
    let convex = super::sticks_out(part, e);
    let cap = |v: Vec3| {
        links
            .caps
            .iter()
            .find(|c| (c.v - v).length() < tol)
            .cloned()
    };
    let caps = [cap(e.start)?, cap(e.end)?];
    let c = caps[0].centre;
    if (caps[1].centre - c).length() > tol {
        return None;
    }
    let is_side = |x: &Arc<Edge>| {
        caps.iter()
            .flat_map(|c| &c.sides)
            .any(|s| Arc::ptr_eq(s, x))
    };
    let ends = |c: &CoEdge| match c.forward {
        true => (c.edge.start, c.edge.end),
        false => (c.edge.end, c.edge.start),
    };
    let mut out = part.clone();
    // (the caps go, and leave the ball's borders with their rounds)
    let mut ring: Vec<CoEdge> = Vec::new();
    for cap in &caps {
        let at = out.faces.iter().position(|f| {
            let mut on = f.loops.iter().flat_map(|l| &l.coedges);
            f.loops.len() == 1
                && on.clone().count() == 3
                && on.any(|c| Arc::ptr_eq(&c.edge, &cap.arc))
                && on.any(|c| is_side(&c.edge))
        })?;
        let mut own = out.faces[at].loops[0].coedges.iter();
        ring.push(own.find(|c| Arc::ptr_eq(&c.edge, &cap.arc))?.clone());
        out.faces.remove(at);
    }
    // the two faces along the edge end where the ball touches them: in a point, or its arc
    for f in &mut out.faces {
        for l in &mut f.loops {
            let n = l.coedges.len();
            let Some(at) = l.coedges.iter().position(|c| Arc::ptr_eq(&c.edge, e)) else {
                continue;
            };
            let (before, after) = ((at + n - 1) % n, (at + 1) % n);
            let sides = [&l.coedges[before], &l.coedges[after]];
            if n < 4 || !sides.iter().all(|c| is_side(&c.edge)) {
                return None;
            }
            let (from, to) = (ends(sides[0]).0, ends(sides[1]).1);
            let arc = match (to - from).length() < tol {
                true => None,
                false => {
                    let (x, y) = (from - c, to - c);
                    let frame = Frame::new(c, x.cross(y), x);
                    let radius = r;
                    let arc = Edge::new(Curve::Circle { frame, radius }, from, to, true);
                    let (a, b) = arc.range();
                    let mid = arc.curve.point(0.5 * (a + b));
                    let (u, v) = f.surface.inverse(mid, None);
                    if (f.surface.point(u, v) - mid).length() > tol {
                        return None;
                    }
                    Some(Arc::new(arc))
                }
            };
            let mut coedges: Vec<CoEdge> = (0..n - 3)
                .map(|k| l.coedges[(after + 1 + k) % n].clone())
                .collect();
            if let Some(edge) = arc {
                let one = |forward| CoEdge {
                    edge: edge.clone(),
                    forward,
                };
                coedges.push(one(true));
                ring.push(one(false));
            }
            l.coedges = coedges;
        }
    }
    let mut left = ring.split_off(1);
    while !left.is_empty() {
        let to = ends(&ring[ring.len() - 1]).1;
        let next = left.iter().position(|c| (ends(c).0 - to).length() < tol)?;
        ring.push(left.remove(next));
    }
    let middle = ring.iter().fold(Vec3::ZERO, |s, e| s + ends(e).0 - c);
    let z = (ends(&ring[0]).0 - c).cross(middle);
    out.faces.push(Face {
        surface: Surface::Sphere {
            frame: Frame::new(c, z, middle),
            radius: r,
        },
        same_sense: convex,
        loops: vec![Loop { coedges: ring }],
    });
    if !out.face_colors.is_empty() {
        out.face_colors.resize(out.faces.len(), None);
    }
    links
        .caps
        .retain(|c| !caps.iter().any(|x| Arc::ptr_eq(&x.arc, &c.arc)));
    if super::trace() {
        eprintln!("linked: the ball stands at {c:.3?}");
    }
    Some(out)
}

/// Round the edge `edge_index` of `part` with radius `r`, or chamfer it `r` wide on both
/// faces, by editing its faces (see the module). `None` where this does not apply or the result
/// is not sound. With `smooth_ends` an end where the edge runs on smoothly into the next is
/// closed by a flat cap (an edge rounded alone); without, such an end is left to the cutter (a
/// link of a tangent chain, whose round runs on into the next link's).
pub(super) fn free_direct(
    part: &Part,
    edge_index: usize,
    r: f64,
    chamfer: bool,
    smooth_ends: bool,
) -> Option<Part> {
    // how far past a corner the sections go on (enough for an end face met aslant; less where
    // the faces curve away before), and whether along the faces' own meeting or straight
    let ways: &[(f64, bool)] = if chamfer {
        &[(4.0, true), (1.5, true), (4.0, false)]
    } else {
        &[(4.0, false), (4.0, true), (1.5, true)]
    };
    let edge = part.edges().get(edge_index)?.clone();
    let ways = match edge.curve {
        Curve::Line { .. } => &ways[..1],
        _ => ways,
    };
    let made = |part: &Part| {
        ways.iter().find_map(|&(ext, carried)| {
            free_direct_by(
                part,
                edge_index,
                r,
                chamfer,
                smooth_ends,
                (ext * r, carried),
                None,
            )
        })
    };
    let near = 1e-6 * diag_of(part).max(1.0);
    // (a free-form face that stops at the corner has nothing for the round to end on: its end
    // comes out beside the face)
    let known = part.edges();
    let beside = |out: &Part| {
        let new = |c: &&CoEdge| !known.iter().any(|e| Arc::ptr_eq(e, &c.edge));
        out.faces.iter().any(|f| {
            let mut on = f.loops.iter().flat_map(|l| &l.coedges).filter(new);
            on.any(|c| !lies_on(&c.edge, &f.surface, near))
        })
    };
    let done = made(part);
    if done.as_ref().is_some_and(|out| !beside(out)) {
        return done;
    }
    let taken_on = |&most: &f64| {
        let (wide, faces) = widened(part, &[edge.start, edge.end], 4.0 * r, most)?;
        let mut out = made(&wide)?;
        for k in faces {
            let old = &part.faces[k].surface;
            let mut on = out.faces[k].loops.iter().flat_map(|l| &l.coedges);
            if on.all(|c| lies_on(&c.edge, old, near)) {
                out.faces[k].surface = old.clone();
            }
        }
        (!beside(&out)).then_some(out)
    };
    // (as little as serves: far out a surface of high degree goes its own way)
    [0.5, 1.0].iter().find_map(taken_on).or(done)
}

/// `part` with the faces that reach the places `ends` taken on past their surfaces' borders by
/// about `far` where they end (and by no more than the share `most` of what they are long); and
/// which those are.
fn widened(part: &Part, ends: &[Vec3], far: f64, most: f64) -> Option<(Part, Vec<usize>)> {
    let tiny = 1e-9 * diag_of(part);
    let at_end = |v: Vec3| ends.iter().any(|w| (v - *w).length() < tiny);
    let near = |f: &Face| {
        let mut on = f.loops.iter().flat_map(|l| &l.coedges);
        on.any(|c| at_end(c.edge.start) || at_end(c.edge.end))
    };
    let mut out = part.clone();
    let mut faces = Vec::new();
    for (k, f) in out.faces.iter_mut().enumerate().filter(|(_, f)| near(f)) {
        if let Some(wide) = f.surface.run_on_within(far, most) {
            f.surface = wide;
            faces.push(k);
        }
    }
    (!faces.is_empty()).then_some((out, faces))
}

/// How far the edges of `made` that `part` does not have lie off their faces.
pub(super) fn strayed(part: &Part, made: &Part) -> f64 {
    use rayon::prelude::*;
    let old: std::collections::HashSet<*const Edge> =
        part.edges().iter().map(Arc::as_ptr).collect();
    let uses = made
        .faces
        .iter()
        .flat_map(|f| f.loops.iter().map(move |l| (f, l)));
    let new: Vec<(&Face, &Arc<Edge>)> = uses
        .flat_map(|(f, l)| l.coedges.iter().map(move |c| (f, &c.edge)))
        .filter(|(_, e)| !old.contains(&Arc::as_ptr(e)))
        .collect();
    let off = |(f, e): &(&Face, &Arc<Edge>)| {
        let (a, b) = e.range();
        let at = |k: usize| {
            let p = e.curve.point(a + (b - a) * k as f64 / 16.0);
            let (u, v) = f.surface.inverse(p, None);
            (f.surface.point(u, v) - p).length()
        };
        (0..=16).map(at).fold(0.0, f64::max)
    };
    new.par_iter().map(off).reduce(|| 0.0, f64::max)
}

/// Whether the edge lies on the surface as far as that one goes.
fn lies_on(edge: &Edge, surface: &Surface, tol: f64) -> bool {
    let (a, b) = edge.range();
    (0..=16).all(|k| {
        let p = edge.curve.point(a + (b - a) * k as f64 / 16.0);
        let (u, v) = surface.inverse(p, None);
        (surface.point(u, v) - p).length() < tol
    })
}

/// Where the sections of a strip were taken (and the way along the edge there), the ball's
/// centre and the points it touches at each, and whether the edge is convex.
type Rolled = (Vec<(Vec3, Vec3)>, Vec<(Vec3, [Vec3; 2])>, bool);

fn free_direct_by(
    part: &Part,
    edge_index: usize,
    r: f64,
    chamfer: bool,
    smooth_ends: bool,
    (ext, carried): (f64, bool),
    links: Option<&mut Links>,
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
    let end_at = |v: Vec3| -> Option<End> {
        let joint = links.as_deref().map(|links| {
            let link = (&edge, [f1, f2], [fw1, fw2]);
            joint_at(part, link, v, r, links, 10.0 * tol)
        });
        match joint {
            Some(Joint::At(end)) => Some(end),
            Some(Joint::Lost) => None,
            Some(Joint::None) | None => end_kind(part, v, [f1, f2], &edge, 10.0 * tol, smooth_ends)
                .or_else(|| {
                    let link = (&edge, [f1, f2], [fw1, fw2]);
                    let alone = smooth_ends && !chamfer && links.is_none();
                    alone.then(|| at_a_seam(part, link, v, r, 10.0 * tol))?
                }),
        }
    };
    let end0 = need!(
        end_at(v0),
        "start is no corner of three faces, nor a smooth run on"
    );
    let end1 = need!(
        end_at(v1),
        "end is no corner of three faces, nor a smooth run on"
    );
    let stops = [&end0, &end1].map(|e| match e {
        End::Joint(stop, _) | End::Capped(stop, _) => Some(*stop),
        End::Corner(..) | End::Smooth => None,
    });

    // stations: along the edge, and a little past each end along its tangent there
    let len = (v1 - v0).length();
    let least = ((len / r * 3.0) as usize).clamp(12, 60);
    let (t0, tn) = {
        let st = stations(&edge, least, diag);
        (st[0].1, st[least - 1].1)
    };
    // (far enough for an end face that meets the edge aslant: the round reaches past the
    // corner by about r over the tangent of the angle)
    let past = |finer: usize| {
        (0..finer).fold(vec![1.0, 0.625, 0.3], |all, _| {
            let next = all[1..].iter().chain([&0.0]);
            let halves = all.iter().zip(next).flat_map(|(a, b)| [*a, 0.5 * (a + b)]);
            halves.collect()
        })
    };
    let straight = run_on_of(&edge, ext);
    let round_axis = matches!(edge.curve, Curve::Circle { .. });
    let run_on = |v: Vec3, out: Vec3, d: f64, travel: Vec3| {
        let along = (carried && !round_axis)
            .then(|| carried_on(part, [f1, f2], v, out, d))
            .flatten();
        match along {
            Some((p, t)) => (
                p,
                if t.dot(out) * travel.dot(out) < 0.0 {
                    t * -1.0
                } else {
                    t
                },
            ),
            None => straight(v, out, d, travel),
        }
    };
    // (only at a corner: where the edge runs on smoothly the round stops at its end)
    let corners = [&end0, &end1].map(|e| matches!(e, End::Corner(..)));
    let ends_at = |finer: usize| corners.map(|c| if c { past(finer).len() } else { 0 });
    // the sections at `n` places along the edge, and past its ends
    let rolled = |n: usize, finer: usize| -> Option<Rolled> {
        let (past, [pre, post]) = (past(finer), ends_at(finer));
        let mut points: Vec<(Vec3, Vec3)> = Vec::with_capacity(n + 2 * past.len());
        points.extend(
            past[..pre]
                .iter()
                .map(|f| run_on(v0, t0 * -1.0, f * ext, t0)),
        );
        points.extend(match stops {
            [None, None] => stations(&edge, n, diag),
            _ => need!(
                stations_between(&edge, n, diag, stops),
                "no place on the edge for the ball at a joint"
            ),
        });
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
            // (at a joint the ball is known)
            let stop = [(pre, stops[0]), (points.len() - 1 - post, stops[1])];
            if let Some(stop) = stop.iter().find_map(|(at, stop)| stop.filter(|_| *at == k)) {
                balls.push((stop.centre, stop.touches));
                continue;
            }
            // past the edge's ends a B-spline face is taken on by its tangent plane at its border,
            // where the solve settles less tightly; those stations only shape what the end faces
            // cut away
            // (and at the ends themselves: the ball can touch a face just past its border there;
            // not where the round stops at a smooth end: its section there closes it)
            let past = (pre > 0 && k <= pre) || (post > 0 && k + post + 1 >= points.len());
            let slack = if past { 2e-2 } else { 1e-6 };
            let (c, q, cx) = need!(
                if chamfer {
                    bevel(part, [f1, f2], e, t, [fw1, fw2], [r; 2], &mut hints)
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
        Some((points, balls, convex))
    };
    let skinned = |balls: &[(Vec3, [Vec3; 2])]| {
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
        Some((sections, surf))
    };
    // (as many as it takes for the surface through them to pass through those between, too)
    let off = |surf: &NurbsSurface, next: &Rolled, on: std::ops::Range<usize>| -> f64 {
        let surface = Surface::nurbs(surf.clone());
        let mut hint = None;
        let off = on.skip(1).step_by(2).map(|k| {
            let [a, b] = next.1[k].1;
            let from = |p: Vec3, hint: Option<(f64, f64)>| {
                let at = surface.inverse(p, hint);
                ((surface.point(at.0, at.1) - p).length(), Some(at))
            };
            let (x, at) = from(a, hint);
            hint = at;
            x.max(from(b, None).0)
        });
        off.fold(0.0, f64::max)
    };
    let [pre, post] = ends_at(0);
    let mut n = least;
    let mut now = rolled(n, 0)?;
    let (mut sections, mut surf) = skinned(&now.1)?;
    while n < 200 {
        let Some(next) = rolled(2 * n - 1, 0) else {
            break;
        };
        if off(&surf, &next, pre..next.0.len() - post) <= tol {
            break;
        }
        let Some(finer) = skinned(&next.1) else {
            break;
        };
        (sections, surf) = finer;
        now = next;
        n = 2 * n - 1;
    }
    // (and past the corners, where another round may end on this one)
    let [mut pre, mut post] = [pre, post];
    for finer in 1..5 {
        let Some(next) = rolled(n, finer) else {
            break;
        };
        let [a, b] = ends_at(finer);
        let last = next.0.len();
        if off(&surf, &next, 0..a).max(off(&surf, &next, last - b - 1..last)) <= tol {
            break;
        }
        let Some(better) = skinned(&next.1) else {
            break;
        };
        (sections, surf) = better;
        now = next;
        [pre, post] = [a, b];
    }
    let (points, balls, convex) = now;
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
    let plain = plain_band(part, &edge, [f1, f2], &balls[balls.len() / 2], r, chamfer);
    let round = (plain.clone()).unwrap_or_else(|| Surface::nurbs(surf.clone()));

    // how far apart things that should meet may lie: as far as the faces here do from their own
    // edges (in imported parts)
    let thirds = [&end0, &end1].into_iter().filter_map(|e| match e {
        End::Corner(third, _) => Some(*third),
        End::Smooth | End::Joint(..) | End::Capped(..) => None,
    });
    let gaps = thirds.chain([f1, f2]).map(|f| super::apart(part, f));
    let loose = (2.0 * gaps.fold(0.0, f64::max))
        .min(0.05 * r)
        .max(50.0 * tol);
    // the corners: where the contact curves cross the end faces' edges with the two faces
    let at_station = |k: usize, side: usize| balls[k].1[side];
    // (at a smooth end: where the ball touches at the end's station, the contact curve's end)
    let (k0, k1) = (pre, points.len() - 1 - post);
    let corner = |end: &End, k: usize, side: usize, c: &Curve| -> Option<(Vec3, f64, Reach)> {
        let q = at_station(k, side);
        let (v, t) = points[k];
        match end {
            End::Corner(third, sides) => {
                let (f, fw) = [(f1, fw1), (f2, fw2)][side];
                let (_, n) = foot(part, f, v, &mut None);
                let into = unit(n.cross(if fw { t } else { t * -1.0 }));
                if goes_round(&sides[side][0], &edge, v, into) {
                    // (along its border an earlier round touches the face: no crossing to find
                    // there, but the border itself goes on)
                    if let Some(x) =
                        on_its_border(part, [f, *third], &sides[side][0], v, (c, q), tol)
                    {
                        return Some(x);
                    }
                    // where the border meets the third face taken on
                    let surface = &part.faces[*third].surface;
                    let mut hint = None;
                    let mut gap = |s: f64| {
                        let p = c.point(s);
                        let (u, v) = surface.inverse(p, hint);
                        hint = Some((u, v));
                        (p - surface.point(u, v)).dot(surface.normal(u, v))
                    };
                    let mut s0 = c.inverse(q);
                    let mut s1 = if s0 < 0.5 { s0 + 1e-3 } else { s0 - 1e-3 };
                    let (mut g0, mut g1) = (gap(s0), gap(s1));
                    for _ in 0..60 {
                        if g1.abs() < 1e-3 * tol {
                            break;
                        }
                        let s2 = s1 - g1 * (s1 - s0) / (g1 - g0);
                        if !(0.0..=1.0).contains(&s2) {
                            return None;
                        }
                        (s0, g0) = (s1, g1);
                        s1 = s2;
                        g1 = gap(s1);
                    }
                    let p = c.point(s1);
                    if g1.abs() >= 1e-3 * tol || (p - v).length() > (5.0 * r).max(ext) {
                        return None;
                    }
                    let reach = taken_on(part, [f, *third], &sides[side][0], v, p, tol)?;
                    return Some((p, s1, reach));
                }
                let x = sides[side].iter().enumerate().find_map(|(m, e)| {
                    let (p, s) = crossing(c, e, q, tol, loose)?;
                    // (held at the piece's end: it is the next one that is crossed)
                    let ends = (p - e.start).length().min((p - e.end).length());
                    (ends > tol).then_some((p, s, Reach::On(m)))
                });
                let last = || {
                    let e = sides[side].last()?;
                    let far = sides[side].iter().fold(v, |v, e| far_end(e, v));
                    let (p, s) = crossing(c, e, q, tol, loose)?;
                    ((p - far).length() <= tol).then_some((far, s, Reach::All))
                };
                let x = x.or_else(last);
                if x.is_none() && std::env::var_os("NURBIX_FILLET_TRACE").is_some() {
                    let e = &sides[side][0];
                    eprintln!(
                        "free_direct: side {side} edge {:.3?}->{:.3?} (length {:.3}), ball touches at {q:.3?}, r {r:.3}",
                        e.start, e.end, (e.end - e.start).length()
                    );
                }
                x
            }
            End::Smooth | End::Joint(..) | End::Capped(..) => {
                let s = c.inverse(q);
                ((c.point(s) - q).length() < tol).then_some((q, s, Reach::On(0)))
            }
        }
    };
    let (q10, s10, r10) = need!(corner(&end0, k0, 0, &c1), "contact 1 misses the start face");
    let (q20, s20, r20) = need!(corner(&end0, k0, 1, &c2), "contact 2 misses the start face");
    let (q11, s11, r11) = need!(corner(&end1, k1, 0, &c1), "contact 1 misses the end face");
    let (q21, s21, r21) = need!(corner(&end1, k1, 1, &c2), "contact 2 misses the end face");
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
            // (the corners are known; and where the end face is an earlier round it touches the
            // face there as this one does: the distance between the two has no plain zero)
            let corner = [(0, from), (steps, to)].into_iter().find(|c| c.0 == k);
            if let Some((_, p)) = corner {
                need!(
                    (gap(p, &mut hint).abs() < loose).then_some(()),
                    "a corner off the end face"
                );
                pts.push(p);
                continue;
            }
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
        if let Some(e) = (plain.as_ref()).and_then(|b| plain_end(b, &f.surface, from, to)) {
            return Some(Arc::new(e));
        }
        let (curve, range) = ssi::curve_through(&pts, false, &round, &f.surface, tol, size);
        Some(Arc::new(Edge::spanning(curve, from, to, range.0, range.1)))
    };
    // at a corner the curve with the third face; at a smooth end the round's last section
    // (an arc from face 1's corner to face 2's, as the round's border there)
    let end_edge = |end: &End, k: usize, from: Vec3, to: Vec3, sa: f64, sb: f64| match end {
        End::Corner(face, _) => end_curve(*face, from, to, sa, sb),
        End::Capped(_, cap) => Some(cap.arc.clone()),
        End::Joint(..) => {
            let arc = Curve::Nurbs(Arc::new(sections[k].clone()));
            Some(Arc::new(Edge::spanning(arc, from, to, 0.0, 1.0)))
        }
        End::Smooth => {
            let (v, t) = points[k];
            let square = Surface::Plane(Frame::new(v, t, from - v));
            let plain = (plain.as_ref()).and_then(|b| plain_end(b, &square, from, to));
            Some(Arc::new(plain.unwrap_or_else(|| {
                let arc = Curve::Nurbs(Arc::new(sections[k].clone()));
                Edge::spanning(arc, from, to, 0.0, 1.0)
            })))
        }
    };
    let a0 = need!(
        end_edge(&end0, k0, q10, q20, s10, s20),
        "no curve with the start face"
    );
    let a1 = need!(
        end_edge(&end1, k1, q11, q21, s11, s21),
        "no curve with the end face"
    );
    let border = |c: &Curve, a: Vec3, b: Vec3, sa: f64, sb: f64| {
        Arc::new(match plain {
            Some(_) => Edge::new(Curve::Line { o: a, dir: b - a }, a, b, true),
            None => Edge::spanning(c.clone(), a, b, sa, sb),
        })
    };
    let (k1e, k2e) = (
        border(&c1, q10, q11, s10, s11),
        border(&c2, q20, q21, s20, s21),
    );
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
            reach: [[r10, r20], [r11, r21]],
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
            alone: links.is_none(),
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
    if let Some(links) = links {
        for (end, v, arc) in [(&end0, v0, &a0), (&end1, v1, &a1)] {
            if let End::Capped(_, cap) = end {
                links.caps.retain(|c| !Arc::ptr_eq(&c.arc, &cap.arc));
            }
            let End::Joint(stop, _) = end else {
                continue;
            };
            let ring = out.faces.iter().flat_map(|f| &f.loops).find(|l| {
                let has = l.coedges.iter().any(|c| Arc::ptr_eq(&c.edge, arc));
                has && l.coedges.len() == 3
            })?;
            let side = |p: Vec3| {
                let mut on = ring.coedges.iter().map(|c| &c.edge);
                on.find(|e| {
                    let ends = [e.start, e.end];
                    let has = |p: Vec3| ends.iter().any(|q| (*q - p).length() < tol);
                    !Arc::ptr_eq(e, arc) && has(p) && has(v)
                })
            };
            links.caps.push(Cap {
                v,
                centre: stop.centre,
                arc: arc.clone(),
                sides: [side(arc.start)?.clone(), side(arc.end)?.clone()],
                turned: false,
            });
        }
    }
    Some(out)
}

/// The band along a straight edge between planes and cylinders that run with it, whose section
/// stays the same all the way: a round's cylinder, a chamfer's plane (`at`: the ball's centre
/// and the points it touches, or a chamfer's, in some section).
fn plain_band(
    part: &Part,
    edge: &Edge,
    faces: [usize; 2],
    at: &(Vec3, [Vec3; 2]),
    r: f64,
    chamfer: bool,
) -> Option<Surface> {
    let Curve::Line { dir, .. } = &edge.curve else {
        return None;
    };
    let d = unit(*dir);
    let runs_with = |f: &usize| match &part.faces[*f].surface {
        Surface::Plane(fr) => unit(fr.z).dot(d).abs() < 1e-9,
        Surface::Cylinder { frame, .. } => unit(frame.z).cross(d).length() < 1e-9,
        _ => false,
    };
    if !faces.iter().all(runs_with) {
        return None;
    }
    let (c, [a, b]) = *at;
    // (a cylinder's seam away from the round)
    Some(match chamfer {
        true => Surface::Plane(Frame::new(a, d.cross(b - a), d)),
        false => Surface::Cylinder {
            frame: Frame::new(c, d, (c - a) + (c - b)),
            radius: r,
        },
    })
}

/// The border from `from` to `to` of a [`plain_band`] with a plane where it is a line or an arc
/// of a circle.
fn plain_end(band: &Surface, end: &Surface, from: Vec3, to: Vec3) -> Option<Edge> {
    let Surface::Plane(fr) = end else {
        return None;
    };
    match band {
        Surface::Plane(_) => {
            let line = Curve::Line {
                o: from,
                dir: to - from,
            };
            Some(Edge::new(line, from, to, true))
        }
        Surface::Cylinder { frame, radius } if unit(fr.z).cross(frame.z).length() < 1e-9 => {
            let o = frame.o + frame.z * (from - frame.o).dot(frame.z);
            let (a, b) = (from - o, to - o);
            let angle = unit(a).dot(unit(b)).clamp(-1.0, 1.0).acos();
            let circle = Curve::Circle {
                frame: Frame::new(o, a.cross(b), a),
                radius: *radius,
            };
            Some(Edge::spanning(circle, from, to, 0.0, angle))
        }
        _ => None,
    }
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
    /// Where the borders with the two faces end, at the edge's start and at its end.
    pub reach: [[Reach; 2]; 2],
    pub surface: &'a Surface,
    /// A point of the face and the direction out of the solid there.
    pub out: (Vec3, Vec3),
    pub convex: bool,
    pub tol: f64,
    /// Whether the result must be a solid (one with caps at the joints of a chain is not yet).
    pub alone: bool,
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
    // the pieces of side edges that go, and the edges past a corner, from the border to it
    let mut gone: Vec<Arc<Edge>> = Vec::new();
    let mut more: [[Option<Arc<Edge>>; 2]; 2] = Default::default();
    let mut whole_gone: [[Option<Arc<Edge>>; 2]; 2] = Default::default();
    let mut caps: [Option<[Arc<Edge>; 2]>; 2] = [None, None];
    // the piece of an edge between a face of a chain's link and the next one's that a cap takes
    let mut pieces: Vec<(usize, usize, Arc<Edge>, Arc<Edge>)> = Vec::new();
    let mut filled: Vec<Arc<Edge>> = Vec::new();
    // (one side edge may be changed at both ends: what it is by now)
    let current = |cut: &[(Arc<Edge>, Arc<Edge>)], from: &Arc<Edge>| {
        cut.iter()
            .find(|(e, _)| Arc::ptr_eq(e, from))
            .map_or(from, |(_, to)| to)
            .clone()
    };
    type Sides = Option<[Arc<Edge>; 2]>;
    let swap_cut = |cut: &mut Vec<(Arc<Edge>, Arc<Edge>)>,
                    first: &mut Sides,
                    from: &Arc<Edge>,
                    whole: &Arc<Edge>,
                    piece: &Arc<Edge>| {
        cut.retain(|(e, _)| !Arc::ptr_eq(e, from));
        cut.push((from.clone(), piece.clone()));
        for e in first.iter_mut().flatten().filter(|e| Arc::ptr_eq(e, whole)) {
            *e = piece.clone();
        }
    };
    let on_face = |f: usize, a: Vec3, b: Vec3| {
        let mut hint = None;
        (1..8).all(|i| {
            let p = a + (b - a) * (i as f64 / 8.0);
            (foot(part, f, p, &mut hint).0 - p).length() < tol
        })
    };
    // a cap's side from the round to the edge's end `v`: straight where the face is (across a
    // cylinder or a cone's axis plane), else where the cap's plane, square to `n`, meets it
    let cap_side = |f: usize, q: Vec3, v: Vec3, n: Vec3| -> Option<Arc<Edge>> {
        if on_face(f, q, v) {
            let line = Curve::Line { o: q, dir: v - q };
            return Some(Arc::new(Edge::new(line, q, v, true)));
        }
        if (q - v).dot(n).abs() > tol {
            return None;
        }
        let pts = traced(part, [Some(f), None], n, q, v, tol)?;
        let cap = Surface::Plane(crate::geom::Frame::new(v, n, unit(q - v)));
        let of = &part.faces[f].surface;
        let size = diag_of(part).max(1.0);
        let (curve, range) = ssi::curve_through(&pts, false, of, &cap, tol, size);
        Some(Arc::new(Edge::spanning(curve, q, v, range.0, range.1)))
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
                let stops = |r: &Reach| matches!(r, Reach::On(_) | Reach::All);
                if !band.reach[j].iter().any(stops) {
                    need!(None, "both faces go on round the corner");
                }
                if band.reach[j].iter().all(|r| matches!(r, Reach::All)) {
                    need!(None, "nothing left of both side edges");
                }
                let mut left = [sides[0][0].clone(), sides[1][0].clone()];
                for (k, q) in [qa, qb].into_iter().enumerate() {
                    let (side, v) = match &band.reach[j][k] {
                        Reach::On(m) => {
                            let near = sides[k][..*m].iter().fold(v, |v, e| far_end(e, v));
                            gone.extend(sides[k][..*m].iter().cloned());
                            (&sides[k][*m], near)
                        }
                        Reach::All => {
                            // (it stands until the round's end is in its place)
                            let (last, before) = sides[k].split_last().expect("a side edge");
                            gone.extend(before.iter().cloned());
                            if cut.iter().any(|(c, _)| Arc::ptr_eq(c, last)) {
                                need!(None, "a side edge gone at one end and cut at the other");
                            }
                            whole_gone[j][k] = Some(last.clone());
                            left[k] = last.clone();
                            continue;
                        }
                        Reach::Longer(e) => {
                            let from = &sides[k][0];
                            let whole = current(&cut, from);
                            let piece = Arc::new(joined(e, &whole, v));
                            swap_cut(&mut cut, &mut cut_at[0], from, &whole, &piece);
                            left[k] = piece;
                            continue;
                        }
                        Reach::More(e) => {
                            more[j][k] = Some(e.clone());
                            left[k] = current(&cut, &sides[k][0]);
                            continue;
                        }
                    };
                    // (one edge may leave the corners at both ends: a hole through the side
                    // of a boss. It is cut at both)
                    let whole = current(&cut, side);
                    let piece = need!(trimmed(&whole, v, q, tol), "side edge not cut");
                    swap_cut(&mut cut, &mut cut_at[0], side, &whole, &piece);
                    left[k] = piece;
                }
                cut_at[j] = Some(left);
            }
            End::Capped(_, cap) => {
                gone.extend(cap.sides.iter().cloned());
                filled.push(cap.arc.clone());
            }
            End::Joint(stop, seam) => {
                let mut two = [qa, qb].map(|q| {
                    let line = Curve::Line { o: q, dir: v - q };
                    Arc::new(Edge::new(line, q, v, true))
                });
                // (one that stays lies on the faces)
                if stop.stays {
                    let n = [t0, tn][j];
                    for (k, (f, q)) in [(f1, qa), (f2, qb)].into_iter().enumerate() {
                        if seam.as_ref().is_none_or(|s| s.0 != k) {
                            two[k] = need!(cap_side(f, q, v, n), "a cap side off its face");
                        }
                    }
                }
                if let Some((k, seam)) = seam {
                    let q = [qa, qb][*k];
                    let whole = current(&cut, seam);
                    let rest = need!(trimmed(&whole, v, q, tol), "the edge at a joint not cut");
                    let (ta, tb) = whole.range();
                    let at_start = (whole.start - v).length() < (whole.end - v).length();
                    let piece = Edge::spanning(
                        whole.curve.clone(),
                        q,
                        v,
                        param_in(&whole, q),
                        if at_start { ta } else { tb },
                    );
                    swap_cut(&mut cut, &mut cut_at[0], seam, &whole, &rest);
                    two[*k] = Arc::new(piece);
                    pieces.push((j, *k, seam.clone(), two[*k].clone()));
                }
                caps[j] = Some(two);
            }
            End::Smooth => {
                need!(
                    ((qa - v).length() > tol && (qb - v).length() > tol).then_some(()),
                    "a cap side of no length"
                );
                caps[j] = Some([
                    need!(cap_side(f1, qa, v, [t0, tn][j]), "a cap side off its face"),
                    need!(cap_side(f2, qb, v, [t0, tn][j]), "a cap side off its face"),
                ]);
            }
        }
    }
    let later: Vec<&Arc<Edge>> = whole_gone.iter().flatten().flatten().collect();
    if gone
        .iter()
        .chain(later.iter().copied())
        .enumerate()
        .any(|(i, e)| {
            let mut before = gone.iter().chain(later.iter().copied()).take(i);
            cut.iter().any(|(c, _)| Arc::ptr_eq(c, e)) || before.any(|g| Arc::ptr_eq(g, e))
        })
    {
        need!(None, "nothing left of a side edge");
    }
    let mut out = part.clone();
    for l in out.faces.iter_mut().flat_map(|f| f.loops.iter_mut()) {
        l.coedges
            .retain(|c| !gone.iter().any(|g| Arc::ptr_eq(g, &c.edge)));
    }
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
        // (or the edge from the border back to the corner)
        let from = |j: usize| {
            let own = pieces.iter().any(|p| (p.0, p.1) == (j, side));
            caps[j]
                .as_ref()
                .filter(|_| !own)
                .map(|c| c[side].clone())
                .or(more[j][side].clone())
        };
        let (at_start, at_end) = (from(0), from(1));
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
    // (what the cap at a joint takes of an edge there borders the face the chain goes on along)
    for (_, side, seam, piece) in &pieces {
        let rest = current(&cut, seam);
        let mut of = (out.faces.iter_mut().enumerate()).filter(|(k, _)| *k != [f1, f2][*side]);
        let found = of.find_map(|(_, f)| {
            f.loops.iter_mut().find_map(|l| {
                let at = l.coedges.iter().position(|c| Arc::ptr_eq(&c.edge, &rest))?;
                Some((l, at))
            })
        });
        let (l, at) = need!(found, "the edge at a joint has no second face");
        let c = &l.coedges[at];
        let head = if c.forward { c.edge.end } else { c.edge.start };
        let ahead = (head - piece.start).length() < tol;
        let place = if ahead { at + 1 } else { at };
        let edge = piece.clone();
        l.coedges.insert(
            place,
            CoEdge {
                edge,
                forward: ahead,
            },
        );
    }
    // the end faces: the corner between the two cut edges replaced by the end curve
    for (end, cut, a, more, whole, v) in [
        (end0, &cut_at[0], a0, &more[0], &whole_gone[0], v0),
        (end1, &cut_at[1], a1, &more[1], &whole_gone[1], v1),
    ] {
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
            // the end curve goes between them, from where the first (in the loop's order) ends;
            // `a` runs from the first side to the second. (Of a face with these two edges only
            // each follows the other.)
            let order = [(i, j, true), (j, i, false)]
                .into_iter()
                .find(|&(x, y, forward)| {
                    let c = &l.coedges[x];
                    let end = if c.forward { c.edge.end } else { c.edge.start };
                    // (past the corner, from the corner: an edge of its own leads to it)
                    let from = match (&more[!forward as usize], forward) {
                        (Some(e), _) => e.end,
                        // (of an edge that goes whole the end is still the corner)
                        (None, _) if whole[!forward as usize].is_some() => v,
                        (None, true) => a.start,
                        (None, false) => a.end,
                    };
                    (x + 1) % m == y && (end - from).length() < 50.0 * tol
                });
            let (first, _, forward) = need!(order, "the end face's corner is not found");
            let (before, after) = if forward {
                (&more[0], &more[1])
            } else {
                (&more[1], &more[0])
            };
            let seq = before
                .iter()
                .map(|e| (e, false))
                .chain([(a, forward)])
                .chain(after.iter().map(|e| (e, true)))
                .map(|(e, forward)| CoEdge {
                    edge: e.clone(),
                    forward,
                });
            l.coedges.splice(first + 1..first + 1, seq);
            done = true;
            break;
        }
        if !done {
            return None;
        }
    }
    for l in out.faces.iter_mut().flat_map(|f| f.loops.iter_mut()) {
        l.coedges
            .retain(|c| !later.iter().any(|g| Arc::ptr_eq(g, &c.edge)));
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
    let mut ring = ring;
    for (end, arc) in [(end0, a0), (end1, a1)] {
        let turned = matches!(end, End::Capped(_, cap) if cap.turned);
        for c in ring
            .iter_mut()
            .filter(|c| turned && Arc::ptr_eq(&c.edge, arc))
        {
            c.forward = !c.forward;
        }
    }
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
    out.faces.retain(|f| {
        let only = |a: &Arc<Edge>| matches!(&f.loops[..], [l] if matches!(&l.coedges[..], [c] if Arc::ptr_eq(&c.edge, a)));
        !filled.iter().any(only)
    });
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
    if band.alone {
        out = need!(
            super::used_up::settled(part, out),
            "result does not tessellate closed"
        );
    }
    out.name = part.name.clone();
    out.color = part.color;
    Some(out)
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
