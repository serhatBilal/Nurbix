//! Circles written as NURBS: an edge between two faces that turn about the same axis
//! (cylinders, cones, tori, spheres centred on it, planes across it) is a circle about that
//! axis, whatever curve the file gave it. Senders often write such edges as B-splines (NIST
//! FTC-07: a drill hole's wall meeting its 118° point); made exact circles again, the edits
//! that know circular rims (fillets without a boolean) take them.

use crate::geom::{Curve, Frame, Surface};
use crate::topo::{Edge, Part};
use nurbix_nurbs::Vec3;
use std::collections::HashMap;
use std::sync::Arc;

/// How far a NURBS edge may stray from the circle of its faces, relative to its radius:
/// senders' B-spline circles keep within 3.2e-5 on the NIST models; edges between coaxial
/// faces that are no circles (a seam along a cone) stray by tens of percent.
const STRAY: f64 = 1e-4;

/// The axis (point, unit direction) a surface turns about, when it has one.
fn axis_of(s: &Surface) -> Option<(Vec3, Vec3)> {
    let f = match s {
        Surface::Cylinder { frame, .. }
        | Surface::Cone { frame, .. }
        | Surface::Torus { frame, .. } => frame,
        _ => return None,
    };
    let l = f.z.length();
    (l > 0.0).then(|| (f.o, f.z / l))
}

/// Whether surface `s` turns about the axis (`o`, unit `z`) too: same axis, a sphere centred
/// on it, or a plane across it. `size` sets the tolerance of "on the axis".
fn about(s: &Surface, o: Vec3, z: Vec3, size: f64) -> bool {
    let off = |p: Vec3| {
        let d = p - o;
        (d - z * d.dot(z)).length()
    };
    match s {
        Surface::Plane(f) => f.z.cross(z).length() <= 1e-7 * f.z.length(),
        Surface::Sphere { frame, .. } => off(frame.o) <= 1e-7 * size,
        s => axis_of(s).is_some_and(|(p, d)| d.cross(z).length() <= 1e-7 && off(p) <= 1e-7 * size),
    }
}

/// The exact circle of a NURBS edge lying between faces on surfaces `a` and `b` that turn
/// about one axis: its frame (the edge running counter-clockwise about `z` from `x`) and
/// radius; `None` when the faces share no axis or the edge strays from the circle.
fn circle_between(e: &Edge, a: &Surface, b: &Surface) -> Option<(Frame, f64)> {
    let Curve::Nurbs(_) = e.curve else {
        return None;
    };
    let (ta, tb) = e.range();
    let pts: Vec<Vec3> = (0..=32)
        .map(|k| e.curve.point(ta + (tb - ta) * k as f64 / 32.0))
        .collect();
    let size = pts.iter().map(|p| p.length()).fold(1.0, f64::max);
    let (o, z) = [a, b]
        .into_iter()
        .filter_map(axis_of)
        .find(|&(o, z)| about(a, o, z, size) && about(b, o, z, size))
        .or_else(|| match (a, b) {
            // a plane across a sphere: the axis is the plane's normal through the centre
            (Surface::Plane(f), Surface::Sphere { frame, .. })
            | (Surface::Sphere { frame, .. }, Surface::Plane(f)) => {
                let l = f.z.length();
                (l > 0.0).then(|| (frame.o, f.z / l))
            }
            _ => None,
        })?;
    let hs: Vec<f64> = pts.iter().map(|p| (*p - o).dot(z)).collect();
    let rs: Vec<f64> = pts
        .iter()
        .map(|p| {
            let d = *p - o;
            (d - z * d.dot(z)).length()
        })
        .collect();
    let n = pts.len() as f64;
    let (h, r) = (hs.iter().sum::<f64>() / n, rs.iter().sum::<f64>() / n);
    let stray = hs
        .iter()
        .map(|x| (x - h).abs())
        .chain(rs.iter().map(|x| (x - r).abs()))
        .fold(0.0, f64::max);
    if !(r > 1e-9 * size && stray <= STRAY * r) {
        return None;
    }
    let c = o + z * h;
    let x = e.start - c;
    let x = x - z * x.dot(z);
    if x.length() <= 1e-12 * size {
        return None;
    }
    let x = x / x.length();
    // which way the edge turns: by a point a quarter along it
    let q = pts[8] - c;
    let z = if x.cross(q).dot(z) >= 0.0 {
        z
    } else {
        z * -1.0
    };
    Some((
        Frame {
            o: c,
            x,
            y: z.cross(x),
            z,
        },
        r,
    ))
}

/// `part` with every NURBS edge that is a circle between coaxial faces made an exact circle;
/// `None` when there is none. Edges keep their order (and so their indices in
/// [`Part::edges`]).
pub fn exact_circles(part: &Part) -> Option<Part> {
    let mut faces_of: HashMap<*const Edge, Vec<usize>> = HashMap::new();
    for (fi, f) in part.faces.iter().enumerate() {
        for l in &f.loops {
            for c in &l.coedges {
                if matches!(c.edge.curve, Curve::Nurbs(_)) {
                    faces_of.entry(Arc::as_ptr(&c.edge)).or_default().push(fi);
                }
            }
        }
    }
    let mut made: HashMap<*const Edge, Arc<Edge>> = HashMap::new();
    for e in part.edges() {
        let Some(fs) = faces_of.get(&Arc::as_ptr(&e)) else {
            continue;
        };
        let [fa, fb] = fs[..] else {
            continue;
        };
        if let Some((frame, radius)) =
            circle_between(&e, &part.faces[fa].surface, &part.faces[fb].surface)
        {
            let circle = Edge::new(Curve::Circle { frame, radius }, e.start, e.end, true);
            made.insert(Arc::as_ptr(&e), Arc::new(circle));
        }
    }
    if made.is_empty() {
        return None;
    }
    let mut out = part.clone();
    for f in &mut out.faces {
        for l in &mut f.loops {
            for c in &mut l.coedges {
                if let Some(e) = made.get(&Arc::as_ptr(&c.edge)) {
                    c.edge = e.clone();
                }
            }
        }
    }
    Some(out)
}

/// `part` with every B-spline face that is flat (its control points all on one plane, within
/// a millionth of the part's size) made a plane, facing the same way; `None` when there is
/// none. Its edges stay as they are (they lie on the plane), and so does their order: a
/// tapered extrusion's sides come as B-splines, and rounds and corners know planes.
pub fn exact_planes(part: &Part) -> Option<Part> {
    use crate::geom::{Frame, Surface};
    let size = part
        .bounds()
        .map_or(1.0, |(lo, hi)| (hi - lo).length())
        .max(1e-9);
    let tol = 1e-6 * size;
    let mut out = part.clone();
    let mut changed = false;
    for f in &mut out.faces {
        let Surface::Nurbs(n) = &f.surface else {
            continue;
        };
        let s: &nurbix_nurbs::NurbsSurface = n;
        let pts: Vec<nurbix_nurbs::Vec3> = s.control_points().iter().map(|h| h.project()).collect();
        let ((u0, u1), (v0, v1)) = (s.domain_u(), s.domain_v());
        let (um, vm) = (0.5 * (u0 + u1), 0.5 * (v0 + v1));
        let o = s.point_at(um, vm);
        let d = s.derivs_at(um, vm, 1);
        let normal = d[1][0].cross(d[0][1]);
        let len = normal.length();
        if len < 1e-300 {
            continue;
        }
        let z = normal * (1.0 / len);
        if pts.iter().any(|p| (*p - o).dot(z).abs() > tol) {
            continue;
        }
        let x = {
            let t = d[1][0];
            let t = t - z * t.dot(z);
            if t.length() < 1e-300 {
                continue;
            }
            t * (1.0 / t.length())
        };
        f.surface = Surface::Plane(Frame::new(o, z, x));
        changed = true;
    }
    changed.then_some(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::primitives::cylinder_part;
    use std::f64::consts::PI;

    /// A cylinder whose rims are the B-splines of their circles.
    fn cylinder_with_nurbs_rims() -> Part {
        let mut p = cylinder_part(5.0, 8.0);
        let mut made: HashMap<*const Edge, Arc<Edge>> = HashMap::new();
        for e in p.edges() {
            if let (Curve::Circle { .. }, Some(n)) = (&e.curve, e.to_nurbs()) {
                let nurbs = Edge::new(Curve::Nurbs(Arc::new(n)), e.start, e.end, true);
                made.insert(Arc::as_ptr(&e), Arc::new(nurbs));
            }
        }
        for f in &mut p.faces {
            for l in &mut f.loops {
                for c in &mut l.coedges {
                    if let Some(e) = made.get(&Arc::as_ptr(&c.edge)) {
                        c.edge = e.clone();
                    }
                }
            }
        }
        p
    }

    #[test]
    fn nurbs_rims_between_a_cylinder_and_its_caps_become_circles() {
        let p = cylinder_with_nurbs_rims();
        let before: Vec<_> = p.edges();
        assert!(before.iter().any(|e| matches!(e.curve, Curve::Nurbs(_))));
        let q = exact_circles(&p).expect("rims recognised");
        let after = q.edges();
        assert_eq!(before.len(), after.len());
        for (b, a) in before.iter().zip(&after) {
            // same ends, same place along the edge
            assert!((a.start - b.start).length() < 1e-12 && (a.end - b.end).length() < 1e-12);
            let (ta, tb) = b.range();
            let (sa, sb) = a.range();
            let mid_b = b.curve.point(0.5 * (ta + tb));
            let mid_a = a.curve.point(0.5 * (sa + sb));
            assert!((mid_a - mid_b).length() < 1e-9, "{mid_a:?} {mid_b:?}");
            if matches!(b.curve, Curve::Nurbs(_)) {
                let Curve::Circle { radius, frame } = &a.curve else {
                    panic!("not made a circle: {:?}", a.curve);
                };
                assert!((radius - 5.0).abs() < 1e-9);
                assert!(frame.z.cross(Vec3::new(0.0, 0.0, 1.0)).length() < 1e-9);
                assert!(((sb - sa).abs() - 2.0 * PI).abs() < 1e-9);
            }
        }
        // nothing left to make
        assert!(exact_circles(&q).is_none());
    }

    #[test]
    fn a_round_on_a_nurbs_rim_is_made_without_a_boolean() {
        let p = cylinder_with_nurbs_rims();
        let rim = p
            .edges()
            .iter()
            .position(|e| matches!(e.curve, Curve::Nurbs(_)))
            .unwrap();
        let out = crate::fillet::fillet_edge(&p, rim, 1.0, false).unwrap();
        // the direct edit puts a torus where the boolean would leave mesh-rebuilt faces
        assert!(out
            .faces
            .iter()
            .any(|f| matches!(f.surface, Surface::Torus { .. })));
    }
}
