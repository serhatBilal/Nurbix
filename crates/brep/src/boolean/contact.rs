//! Why a boolean cannot be made: two solids whose boundaries touch along a line, where the
//! result would have to hang together (or a wall of it end) with no thickness at all. A hole
//! that comes right up to a side of its block is the common case. Such a result is no solid,
//! and the boolean is right to refuse it; this tells it apart from one that merely failed.

use crate::geom::Surface;
use crate::tess::{tessellate_face, TessParams};
use crate::topo::{Face, Part};
use nurbix_mesh::csg::BoolOp;
use nurbix_nurbs::Vec3;

/// A flat or cylindrical face: a point of it (of its axis), the axis, the radius.
enum Round<'a> {
    Flat(Vec3, Vec3),
    Cylinder(&'a crate::geom::Frame, f64),
}

fn round_of(f: &Face) -> Option<Round<'_>> {
    match &f.surface {
        Surface::Plane(w) => Some(Round::Flat(w.o, w.z)),
        Surface::Cylinder { frame, radius } => Some(Round::Cylinder(frame, *radius)),
        _ => None,
    }
}

/// The lines (a point and a direction) along which two such faces' surfaces touch without
/// crossing, within `tol`. Two planes do not.
fn tangent_lines(f: &Face, g: &Face, tol: f64) -> Vec<(Vec3, Vec3)> {
    match (round_of(f), round_of(g)) {
        (Some(Round::Flat(p, n)), Some(Round::Cylinder(w, r)))
        | (Some(Round::Cylinder(w, r)), Some(Round::Flat(p, n))) => {
            let far = (p - w.o).dot(n);
            let along = n.dot(w.z).abs() < 1e-9 && (far.abs() - r).abs() < tol;
            along.then(|| (w.o + n * far, w.z)).into_iter().collect()
        }
        (Some(Round::Cylinder(v, r)), Some(Round::Cylinder(w, s))) => {
            let between = w.o - v.o;
            let between = between - v.z * between.dot(v.z);
            let far = between.length();
            if v.z.cross(w.z).length() > 1e-9 || far < tol {
                return Vec::new();
            }
            let way = between * (1.0 / far);
            [r, -r]
                .into_iter()
                .filter(|x| ((far - x).abs() - s).abs() < tol)
                .map(|x| (v.o + way * x, v.z))
                .collect()
        }
        _ => Vec::new(),
    }
}

/// The way out of the solid through `f` at `q`, and how the face bends there across a line of
/// contact: towards the way out (a hole's wall) or away from it (a pin's), one over the radius.
fn outward(f: &Face, q: Vec3) -> (Vec3, f64) {
    let (u, v) = f.surface.inverse(q, None);
    let sign = if f.same_sense { 1.0 } else { -1.0 };
    let n = f.surface.normal(u, v) * sign;
    let bend = match &f.surface {
        Surface::Cylinder { frame, radius } => {
            let r = q - frame.o;
            let r = r - frame.z * r.dot(frame.z);
            -r.dot(n).signum() / radius
        }
        _ => 0.0,
    };
    (n, bend)
}

/// Whether the result of `op` on `a` and `b` would have no thickness along a line in which a
/// flat or cylindrical face of the one touches such a face of the other.
pub(super) fn leaves_no_thickness(a: &Part, b: &Part, op: BoolOp) -> bool {
    let Some((lo, hi)) = super::union_bounds(a.bounds(), b.bounds()) else {
        return false;
    };
    let size = (hi - lo).length().max(1e-9);
    let tol = 1e-6 * size;
    let fine = TessParams {
        deflection: 1e-4 * size,
        max_angle: 0.1,
        refine: false,
    };
    a.faces.iter().any(|f| {
        b.faces.iter().any(|g| {
            tangent_lines(f, g, tol).into_iter().any(|(at, way)| {
                let ((n, bend), (m, other)) = (outward(f, at), outward(g, at));
                // what is kept lies between the two faces, and on both sides of the line
                let pinched = match op {
                    BoolOp::Subtract => n.dot(m) > 0.0 && bend - other > 1e-9,
                    BoolOp::Intersect => n.dot(m) < 0.0 && bend + other > 1e-9,
                    BoolOp::Union => n.dot(m) < 0.0 && bend + other < -1e-9,
                    BoolOp::Imprint => false,
                };
                pinched && both_there(f, g, at, way, size, &fine)
            })
        })
    })
}

/// Whether the faces both reach the line through `at` along `way` in some stretch of it.
fn both_there(f: &Face, g: &Face, at: Vec3, way: Vec3, size: f64, fine: &TessParams) -> bool {
    let (Some(f), Some(g)) = (tessellate_face(f, fine), tessellate_face(g, fine)) else {
        return false;
    };
    let reach = |m: &nurbix_mesh::TriMesh| {
        let along = m.vertices.iter().map(|&p| (p - at).dot(way));
        along.fold((f64::MAX, f64::MIN), |(l, h), t| (l.min(t), h.max(t)))
    };
    let ((l, h), (k, i)) = (reach(&f), reach(&g));
    let (from, to) = (l.max(k), h.min(i));
    if to - from < 1e-4 * size {
        return false;
    }
    const PARTS: usize = 64;
    let line: Vec<Vec3> = (0..PARTS)
        .map(|k| at + way * (from + (to - from) * (k as f64 + 0.5) / PARTS as f64))
        .collect();
    let near = 2.0 * fine.deflection;
    let of = |m| nurbix_mesh::deviation::distances(m, &line);
    let (x, y) = (of(&f), of(&g));
    x.iter()
        .zip(&y)
        .any(|(x, y)| x.abs() < near && y.abs() < near)
}
