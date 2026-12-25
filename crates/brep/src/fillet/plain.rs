//! The plain surface and borders of a strip rolled along a line or an arc: a cylinder or a torus
//! for a round, a plane, a cone or a cylinder for a chamfer, instead of a spline through the
//! strip's sections. Found from the sections themselves, and only taken where they all lie on it.

use crate::geom::{Curve, Frame, Surface};
use crate::ssi;
use crate::topo::Edge;
use nurbix_nurbs::Vec3;
use std::sync::Arc;

fn unit(v: Vec3) -> Vec3 {
    v * (1.0 / v.length())
}

/// Centre of the circle through the first, the middle and the last of `pts`.
fn centre(pts: &[Vec3]) -> Option<Vec3> {
    super::free::circumcentre(pts[0], pts[pts.len() / 2], pts[pts.len() - 1])
}

fn holds(s: &Surface, pts: &[Vec3], tol: f64) -> bool {
    pts.iter().all(|p| {
        let (u, v) = s.inverse(*p, None);
        (s.point(u, v) - *p).length() <= tol
    })
}

/// The surface all of `rows` (sections across `edge`, each from one face to the other) lie on to
/// within `tol`, where `edge` is a line or an arc and there is a plain one.
pub(super) fn surface(
    edge: &Curve,
    rows: &[Vec<Vec3>],
    size: f64,
    chamfer: bool,
    tol: f64,
) -> Option<Surface> {
    let mid = &rows[rows.len() / 2];
    let (a, b) = (mid[0], mid[mid.len() - 1]);
    if (b - a).length() < 1e-3 * size {
        return None;
    }
    let found = match edge {
        Curve::Line { dir, .. } => {
            let d = unit(*dir);
            if chamfer {
                Surface::Plane(Frame::new(a, d.cross(b - a), d))
            } else {
                let c = centre(mid)?;
                // (the seam away from the round)
                Surface::Cylinder {
                    frame: Frame::new(c, d, (c - a) + (c - b)),
                    radius: size,
                }
            }
        }
        Curve::Circle { frame, .. } => {
            let z = frame.z;
            let flat = |p: Vec3| {
                let h = (p - frame.o).dot(z);
                let out = p - frame.o - z * h;
                (out.length(), h, out)
            };
            // (a border that shrinks to a point on the axis, an arc as tight as the size: such a
            // face would end in the tip of its cone)
            if flat(a).0.min(flat(b).0) < 1e-3 * size {
                return None;
            }
            // (the seam across from the strip's middle)
            let (_, _, out) = flat(a + b);
            let (_, _, middle) = flat(mid[mid.len() / 2]);
            let x = if middle.length() > 1e-6 * size {
                -middle
            } else {
                out
            };
            if chamfer {
                let ((ra, ha, _), (rb, hb, _)) = (flat(a), flat(b));
                let (dr, dh) = (rb - ra, hb - ha);
                let tiny = 1e-9 * size;
                if dh.abs() < tiny {
                    Surface::Plane(Frame::new(frame.o + z * ha, z, x))
                } else if dr.abs() < tiny {
                    Surface::Cylinder {
                        frame: Frame::new(frame.o, z, x),
                        radius: ra,
                    }
                } else {
                    // (a cone opens along its axis)
                    let slope = dr / dh;
                    Surface::Cone {
                        frame: Frame::new(frame.o + z * ha, z * slope.signum(), x),
                        radius: ra,
                        semi_angle: slope.abs().atan(),
                    }
                }
            } else {
                let (major, h, _) = flat(centre(mid)?);
                // (one that runs through its own axis is left to the spline)
                if major < 1.001 * size {
                    return None;
                }
                Surface::Torus {
                    frame: Frame::new(frame.o + z * h, z, x),
                    major,
                    minor: size,
                }
            }
        }
        _ => return None,
    };
    rows.iter().all(|r| holds(&found, r, tol)).then_some(found)
}

/// The line or the arc (less than a full turn) through `pts`, in their order, to within `tol`;
/// the first and the last, which may have been put onto another edge there, to within `ends`.
pub(super) fn border(pts: &[Vec3], tol: f64, ends: f64) -> Option<Edge> {
    let (a, b) = (pts[0], pts[pts.len() - 1]);
    let along = b - a;
    if along.length() < 10.0 * ends {
        return None;
    }
    let d = unit(along);
    let off = |p: &Vec3| (*p - a - d * (*p - a).dot(d)).length();
    if pts.iter().all(|p| off(p) <= ends) {
        return Some(Edge::new(Curve::Line { o: a, dir: along }, a, b, true));
    }
    let last = pts.len() - 1;
    let within = |i: usize| if i == 0 || i == last { ends } else { tol };
    let inner = if pts.len() >= 5 { &pts[1..last] } else { pts };
    let c = centre(inner)?;
    let (x, r) = (a - c, (inner[0] - c).length());
    // (the way the points go round: their steps' areas add up)
    let turn: Vec3 = pts
        .windows(2)
        .map(|w| (w[0] - c).cross(w[1] - c))
        .fold(Vec3::ZERO, |s, n| s + n);
    if turn.length() < 1e-12 * r * r {
        return None;
    }
    let frame = Frame::new(c, turn, x);
    let on = |(i, p): (usize, &Vec3)| {
        let q = *p - c;
        let h = q.dot(frame.z);
        h.hypot((q - frame.z * h).length() - r) <= within(i)
    };
    let circle = Curve::Circle { frame, radius: r };
    pts.iter()
        .enumerate()
        .all(on)
        .then(|| Edge::new(circle.clone(), a, b, true))
}

/// The border through `pts` where the surfaces `a` and `b` cross.
pub(super) fn crossing(pts: &[Vec3], a: &Surface, b: &Surface, tol: f64, diag: f64) -> Arc<Edge> {
    // (a ball's arc has few points: more between them, all on both surfaces)
    let onto = |q: Vec3| ssi::onto_both(q, a, b, 0.01 * tol);
    let mut all = pts.to_vec();
    let last = all.len() - 1;
    for q in &mut all[1..last] {
        *q = onto(*q).unwrap_or(*q);
    }
    for _ in 0..2 {
        let mut more = vec![all[0]];
        for w in all.windows(2) {
            // (one left on its chord would bend the curve off both)
            more.extend(onto((w[0] + w[1]) * 0.5));
            more.push(w[1]);
        }
        all = more;
    }
    let (curve, range) = ssi::curve_through(&all, false, a, b, tol, diag.max(1.0));
    let (from, to) = (pts[0], pts[pts.len() - 1]);
    Arc::new(Edge::spanning(curve, from, to, range.0, range.1))
}
