use crate::TriMesh;
use nurbix_nurbs::{NurbsCurve, NurbsSurface, Vec3};

/// Uniform `nu × nv` grid tessellation (quads split into triangles).
/// Normals at poles are recovered from a slightly offset sample.
pub fn tessellate_surface(s: &NurbsSurface, nu: usize, nv: usize) -> TriMesh {
    let (nu, nv) = (nu.max(1), nv.max(1));
    let ((u0, u1), (v0, v1)) = (s.domain_u(), s.domain_v());
    let mut m = TriMesh::default();
    for i in 0..=nu {
        let u = u0 + (u1 - u0) * i as f64 / nu as f64;
        for j in 0..=nv {
            let v = v0 + (v1 - v0) * j as f64 / nv as f64;
            m.vertices.push(s.point_at(u, v));
            m.normals.push(robust_normal(s, u, v, (u0, u1), (v0, v1)));
        }
    }
    let idx = |i: usize, j: usize| (i * (nv + 1) + j) as u32;
    for i in 0..nu {
        for j in 0..nv {
            let (a, b, c, d) = (idx(i, j), idx(i + 1, j), idx(i + 1, j + 1), idx(i, j + 1));
            m.triangles.push([a, b, c]);
            m.triangles.push([a, c, d]);
        }
    }
    m
}

fn robust_normal(s: &NurbsSurface, u: f64, v: f64, du: (f64, f64), dv: (f64, f64)) -> Vec3 {
    if let Some(n) = s.normal_at(u, v) {
        return n;
    }
    let (eu, ev) = ((du.1 - du.0) * 1e-4, (dv.1 - dv.0) * 1e-4);
    let nudge = |x: f64, lo: f64, hi: f64, e: f64| if x - lo < hi - x { x + e } else { x - e };
    s.normal_at(nudge(u, du.0, du.1, eu), nudge(v, dv.0, dv.1, ev))
        .unwrap_or(Vec3::new(0.0, 0.0, 1.0))
}

/// Sample a curve into `segments + 1` points.
pub fn tessellate_curve(c: &NurbsCurve, segments: usize) -> Vec<Vec3> {
    let (a, b) = c.domain();
    let n = segments.max(1);
    (0..=n)
        .map(|i| c.point_at(a + (b - a) * i as f64 / n as f64))
        .collect()
}
