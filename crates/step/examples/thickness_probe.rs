//! `thickness_probe file.step part` — local wall thickness of every face: rays shot inward from
//! sample points of the face to the opposite side of the solid.
use nurbix_brep::{tessellate_part_tagged, Surface, TessParams};
use nurbix_nurbs::Vec3;

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let model = nurbix_step::read_step(&std::fs::read_to_string(&a[1]).unwrap()).unwrap();
    let idx: usize = a[2].parse().unwrap();
    let part = &model.parts[idx];
    let (m, tags, _) = tessellate_part_tagged(part, &TessParams::for_part(part));
    let tri = |t: usize| m.triangle_vertices(t);
    // Möller–Trumbore
    let hit = |o: Vec3, d: Vec3, t: usize| -> Option<f64> {
        let [a, b, c] = tri(t);
        let (e1, e2) = (b - a, c - a);
        let p = d.cross(e2);
        let det = e1.dot(p);
        if det.abs() < 1e-14 {
            return None;
        }
        let inv = 1.0 / det;
        let s = o - a;
        let u = s.dot(p) * inv;
        if !(0.0..=1.0).contains(&u) {
            return None;
        }
        let q = s.cross(e1);
        let v = d.dot(q) * inv;
        if v < 0.0 || u + v > 1.0 {
            return None;
        }
        let dist = e2.dot(q) * inv;
        (dist > 1e-6).then_some(dist)
    };
    let mut rows = Vec::new();
    for fi in 0..part.faces.len() {
        let mine: Vec<usize> = (0..tags.len())
            .filter(|&t| tags[t] as usize == fi)
            .collect();
        let mut th: Vec<f64> = Vec::new();
        for &t in mine.iter().step_by((mine.len() / 40).max(1)) {
            let [a, b, c] = tri(t);
            let Some(n) = m.face_normal(t) else { continue };
            let o = (a + b + c) * (1.0 / 3.0);
            let d = -n;
            let best = (0..tags.len())
                .filter(|&u| u != t)
                .filter_map(|u| hit(o + d * 1e-6, d, u))
                .fold(f64::INFINITY, f64::min);
            if best.is_finite() {
                th.push(best);
            }
        }
        th.sort_by(f64::total_cmp);
        let kind = match &part.faces[fi].surface {
            Surface::Plane(_) => "plane",
            Surface::Cylinder { .. } => "cyl",
            Surface::Cone { .. } => "cone",
            Surface::Sphere { .. } => "sphere",
            Surface::Torus { .. } => "torus",
            Surface::Nurbs(_) => "nurbs",
            Surface::Revolution { .. } => "revol",
            _ => "other",
        };
        let area: f64 = mine
            .iter()
            .map(|&t| {
                let [a, b, c] = tri(t);
                0.5 * (b - a).cross(c - a).length()
            })
            .sum();
        if let (Some(lo), Some(med)) = (th.first(), th.get(th.len() / 2)) {
            rows.push((*lo, *med, fi, kind, area, mine.len()));
        }
    }
    rows.sort_by(|a, b| a.0.total_cmp(&b.0));
    for (lo, med, fi, kind, area, n) in rows {
        println!("face {fi:3} {kind:6} area {area:9.3} tris {n:5}: thickness min {lo:.3} median {med:.3}");
    }
}
