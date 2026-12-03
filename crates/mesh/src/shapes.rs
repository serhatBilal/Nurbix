//! Primitive solids built from exact NURBS patches and tessellated.
//! All meshes are outward-oriented (positive signed volume).

use crate::tessellate::tessellate_surface;
use crate::TriMesh;
use nurbix_nurbs::primitives::{make_arc, make_circle, make_revolved_surface};
use nurbix_nurbs::{NurbsCurve, Vec3};
use std::f64::consts::{FRAC_PI_2, TAU};

const Z: Vec3 = Vec3::new(0.0, 0.0, 1.0);
const X: Vec3 = Vec3::new(1.0, 0.0, 0.0);

fn line(a: Vec3, b: Vec3) -> NurbsCurve {
    NurbsCurve::new_bspline(1, vec![0.0, 0.0, 1.0, 1.0], &[a, b]).expect("valid line")
}

fn revolve(profile: &NurbsCurve, nu: usize, nv: usize) -> TriMesh {
    let s = make_revolved_surface(profile, Vec3::ZERO, Z, TAU).expect("valid revolve");
    tessellate_surface(&s, nu, nv)
}

/// Sphere centred at the origin. `segments` controls the longitudinal resolution.
pub fn sphere(radius: f64, segments: usize) -> TriMesh {
    let prof = make_arc(Vec3::ZERO, X, Z, radius, -FRAC_PI_2, FRAC_PI_2).expect("valid arc");
    revolve(&prof, segments * 2, segments)
}

/// Cylinder with base on z = 0, axis along +Z, with end caps.
pub fn cylinder(radius: f64, height: f64, segments: usize) -> TriMesh {
    let r = Vec3::new(radius, 0.0, 0.0);
    let top = Vec3::new(0.0, 0.0, height);
    let mut m = revolve(&line(r, r + top), segments, 1);
    m.append(&revolve(&line(Vec3::ZERO, r), segments, 1));
    m.append(&revolve(&line(r + top, top), segments, 1));
    m
}

/// Cone with base radius on z = 0 and apex at z = height.
pub fn cone(radius: f64, height: f64, segments: usize) -> TriMesh {
    let r = Vec3::new(radius, 0.0, 0.0);
    let mut m = revolve(&line(r, Vec3::new(0.0, 0.0, height)), segments, 1);
    m.append(&revolve(&line(Vec3::ZERO, r), segments, 1));
    m
}

/// Torus around Z with major radius `major` and tube radius `minor`.
pub fn torus(major: f64, minor: f64, segments: usize) -> TriMesh {
    let prof = make_circle_xz(Vec3::new(major, 0.0, 0.0), minor);
    revolve(&prof, segments * 2, segments)
}

fn make_circle_xz(center: Vec3, r: f64) -> NurbsCurve {
    // Counter-clockwise in the XZ plane (x_axis = X, y_axis = Z).
    make_arc(center, X, Z, r, 0.0, TAU).unwrap_or_else(|_| make_circle(center, r).expect("circle"))
}

/// Axis-aligned box with its minimum corner at the origin.
pub fn cuboid(sx: f64, sy: f64, sz: f64) -> TriMesh {
    let mut m = TriMesh::default();
    let faces: [(Vec3, Vec3, Vec3); 6] = [
        // (origin, u-edge, v-edge) with u × v pointing outward
        (
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(0.0, sy, 0.0),
            Vec3::new(sx, 0.0, 0.0),
        ), // -Z
        (
            Vec3::new(0.0, 0.0, sz),
            Vec3::new(sx, 0.0, 0.0),
            Vec3::new(0.0, sy, 0.0),
        ), // +Z
        (
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(sx, 0.0, 0.0),
            Vec3::new(0.0, 0.0, sz),
        ), // -Y
        (
            Vec3::new(0.0, sy, 0.0),
            Vec3::new(0.0, 0.0, sz),
            Vec3::new(sx, 0.0, 0.0),
        ), // +Y
        (
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(0.0, 0.0, sz),
            Vec3::new(0.0, sy, 0.0),
        ), // -X
        (
            Vec3::new(sx, 0.0, 0.0),
            Vec3::new(0.0, sy, 0.0),
            Vec3::new(0.0, 0.0, sz),
        ), // +X
    ];
    for (o, u, v) in faces {
        let n = u.cross(v);
        let n = n / n.length();
        let base = m.vertices.len() as u32;
        m.vertices.extend([o, o + u, o + u + v, o + v]);
        m.normals.extend([n; 4]);
        m.triangles.push([base, base + 1, base + 2]);
        m.triangles.push([base, base + 2, base + 3]);
    }
    m
}
