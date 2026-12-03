//! `tess_probe file.step [face]` — the first part (or one face of it) tessellated at several
//! deflections: whether it closes, its open edges, its volume.
//!
//! `TESS_AT=k,angle,weld[,other.step]`: once, as the mesh booleans do: deflection `k` and the
//! weld `weld` times the diagonal of the part's box (with `other.step`'s, the two together),
//! no refinement; the open edges listed with the faces they border.
use nurbix_brep::{tessellate_part, tessellate_part_tagged, Part, TessParams};

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let p = nurbix_step::read_step(&std::fs::read_to_string(&a[1]).unwrap())
        .unwrap()
        .parts
        .remove(0);
    let part = match a.get(2) {
        Some(f) => Part {
            faces: vec![p.faces[f.parse::<usize>().unwrap()].clone()],
            ..Default::default()
        },
        None => p.clone(),
    };
    let size = p.bounds().map_or(1.0, |(l, h)| (h - l).length());
    if let Ok(at) = std::env::var("TESS_AT") {
        let f: Vec<&str> = at.split(',').collect();
        let num = |i: usize| f[i].parse::<f64>().unwrap();
        let (mut lo, mut hi) = p.bounds().unwrap();
        if let Some(other) = f.get(3) {
            let q = nurbix_step::read_step(&std::fs::read_to_string(other).unwrap())
                .unwrap()
                .parts
                .remove(0);
            let (l2, h2) = q.bounds().unwrap();
            lo = nurbix_nurbs::Vec3::new(lo.x.min(l2.x), lo.y.min(l2.y), lo.z.min(l2.z));
            hi = nurbix_nurbs::Vec3::new(hi.x.max(h2.x), hi.y.max(h2.y), hi.z.max(h2.z));
        }
        let diag = (hi - lo).length();
        let params = TessParams {
            deflection: diag * num(0),
            max_angle: num(1),
            refine: false,
        };
        let (mut m, tags, rep) = tessellate_part_tagged(&part, &params);
        m.weld(diag * num(2));
        // directed sides: each once, and its reverse once (as is_watertight asks)
        let mut uses: std::collections::HashMap<(u32, u32), Vec<u32>> = Default::default();
        for (t, tag) in m.triangles.iter().zip(&tags) {
            for i in 0..3 {
                uses.entry((t[i], t[(i + 1) % 3])).or_default().push(*tag);
            }
        }
        let open: Vec<_> = uses
            .iter()
            .filter(|((x, y), f)| f.len() != 1 || uses.get(&(*y, *x)).map(Vec::len) != Some(1))
            .collect();
        println!(
            "deflection {:e}: {} triangles, failed {}, unmatched sides {}, watertight {}",
            params.deflection,
            m.triangles.len(),
            rep.failed_faces,
            open.len(),
            m.is_watertight()
        );
        for ((x, y), f) in open {
            let (a, b) = (m.vertices[*x as usize], m.vertices[*y as usize]);
            println!(
                "  faces {f:?}: ({:.5}, {:.5}, {:.5})-({:.5}, {:.5}, {:.5})",
                a.x, a.y, a.z, b.x, b.y, b.z
            );
        }
        return;
    }
    for k in [1e-3, 3e-4, 1e-4, 5e-5, 2e-5, 1e-5] {
        for refine in [false, true] {
            let params = TessParams {
                deflection: size * k,
                max_angle: 0.05,
                refine,
            };
            let (mut m, rep) = tessellate_part(&part, &params);
            m.weld(size * 1e-7);
            let mut uses: std::collections::HashMap<(u32, u32), i32> = Default::default();
            for t in &m.triangles {
                for i in 0..3 {
                    let (x, y) = (t[i], t[(i + 1) % 3]);
                    *uses.entry((x.min(y), x.max(y))).or_default() += 1;
                }
            }
            let open = uses.values().filter(|n| **n == 1).count();
            println!(
                "deflection {k:e} refine {refine}: {} triangles, open edges {open}, failed {}, volume {:.4}",
                m.triangles.len(),
                rep.failed_faces,
                m.signed_volume()
            );
        }
    }
}
