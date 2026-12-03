//! `open3dm file.3dm` — for each part that does not close (repaired and mended as the app takes
//! it): the edges left open or run twice the same way, by faces, with the faces' surface kinds.
use nurbix_brep::TessParams;
use std::collections::{BTreeMap, HashMap};
fn main() {
    let a: Vec<String> = std::env::args().collect();
    let m = nurbix_3dm::read_3dm(&std::fs::read(&a[1]).unwrap()).unwrap();
    for (pi, o) in m.parts.iter().enumerate() {
        let fixed = nurbix_brep::repair::repair_orientation(&o.part).map(|r| r.0);
        let p = fixed.as_ref().unwrap_or(&o.part);
        let (t, tags, _) = nurbix_brep::tessellate_part_healed(p, &TessParams::for_part(p));
        let tol = 1e-6 * p.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
        let key = |i: u32| {
            let q = t.vertices[i as usize];
            [q.x, q.y, q.z].map(|c| (c / tol).round() as i64)
        };
        let mut dir: HashMap<([i64; 3], [i64; 3]), Vec<u32>> = HashMap::new();
        for (ti, tri) in t.triangles.iter().enumerate() {
            for k in 0..3 {
                let (u, v) = (key(tri[k]), key(tri[(k + 1) % 3]));
                if u != v {
                    dir.entry((u, v)).or_default().push(tags[ti]);
                }
            }
        }
        let mut alone: BTreeMap<u32, usize> = BTreeMap::new();
        let mut same: BTreeMap<Vec<u32>, usize> = BTreeMap::new();
        for ((u, v), fs) in &dir {
            if fs.len() > 1 {
                let mut f = fs.clone();
                f.sort_unstable();
                *same.entry(f).or_default() += 1;
            }
            if !dir.contains_key(&(*v, *u)) {
                for f in fs {
                    *alone.entry(*f).or_default() += 1;
                }
            }
        }
        if alone.is_empty() && same.is_empty() {
            continue;
        }
        let kind = |f: u32| format!("{:?}", std::mem::discriminant(&p.faces[f as usize].surface));
        println!(
            "part {pi} ({} faces): open by face {alone:?}",
            p.faces.len()
        );
        println!("  same way by faces {same:?}");
        // where face 54's open edges are, and how near another face's points come
        let first = alone.keys().copied().find(|f| {
            p.faces[*f as usize].loops.len() == 1
                && matches!(p.faces[*f as usize].surface, nurbix_brep::Surface::Nurbs(_))
        });
        for (ti, tri) in t.triangles.iter().enumerate() {
            if Some(tags[ti]) != first {
                continue;
            }
            for k in 0..3 {
                let (u, v) = (key(tri[k]), key(tri[(k + 1) % 3]));
                if u != v && !dir.contains_key(&(v, u)) {
                    let q = t.vertices[tri[k] as usize];
                    let near = t
                        .triangles
                        .iter()
                        .enumerate()
                        .filter(|(tj, _)| tags[*tj] != tags[ti])
                        .flat_map(|(_, x)| x.iter().map(|&w| t.vertices[w as usize]))
                        .map(|w| ((w - q).length(), w))
                        .min_by(|a, b| a.0.total_cmp(&b.0));
                    println!(
                        "  open on face {:?} at {q:?} -> nearest other {near:?}",
                        first
                    );
                }
            }
        }
        if let Some(f54) = first {
            let ptr = |e: &std::sync::Arc<nurbix_brep::Edge>| std::sync::Arc::as_ptr(e);
            for (li, l) in p.faces[f54 as usize].loops.iter().enumerate() {
                for c in &l.coedges {
                    let users: Vec<usize> = p
                        .faces
                        .iter()
                        .enumerate()
                        .filter(|(_, g)| {
                            g.loops
                                .iter()
                                .flat_map(|l| &l.coedges)
                                .any(|d| ptr(&d.edge) == ptr(&c.edge))
                        })
                        .map(|(i, _)| i)
                        .collect();
                    println!(
                        "  face {f54} loop {li} edge {:?}..{:?} curve {:?} used by {users:?}",
                        c.edge.start,
                        c.edge.end,
                        std::mem::discriminant(&c.edge.curve)
                    );
                }
            }
        }
        // the faces nearest a point
        if let Ok(xyz) = std::env::var("NEAR") {
            let v: Vec<f64> = xyz.split(',').filter_map(|x| x.parse().ok()).collect();
            let q = nurbix_nurbs::Vec3::new(v[0], v[1], v[2]);
            let mut best: Vec<(f64, u32)> = Vec::new();
            for (ti, tri) in t.triangles.iter().enumerate() {
                let c = (t.vertices[tri[0] as usize]
                    + t.vertices[tri[1] as usize]
                    + t.vertices[tri[2] as usize])
                    * (1.0 / 3.0);
                best.push(((c - q).length(), tags[ti]));
            }
            best.sort_by(|a, b| a.0.total_cmp(&b.0));
            let mut shown = Vec::new();
            for (d, f) in best {
                if !shown.iter().any(|(g, _)| *g == f) {
                    shown.push((f, d));
                }
                if shown.len() >= 5 {
                    break;
                }
            }
            println!("  nearest faces {shown:?}");
        }
        for f in alone.keys() {
            let face = &p.faces[*f as usize];
            println!(
                "  face {f}: {} loops, sense {}, surface {}",
                face.loops.len(),
                face.same_sense,
                kind(*f)
            );
        }
    }
}
