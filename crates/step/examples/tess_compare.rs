//! `tess_compare file.step part` — the part tessellated whole and face by face (welded): do they
//! close up, and how many directed edges are unmatched in each.
use nurbix_brep::{tessellate_face, tessellate_part, TessParams};
use nurbix_mesh::TriMesh;
use std::collections::HashMap;
fn unmatched(m: &TriMesh) -> usize {
    let mut dir: HashMap<(u32, u32), usize> = HashMap::new();
    for t in &m.triangles {
        for k in 0..3 {
            *dir.entry((t[k], t[(k + 1) % 3])).or_default() += 1;
        }
    }
    dir.iter()
        .filter(|((a, b), n)| dir.get(&(*b, *a)).copied().unwrap_or(0) != **n)
        .count()
}
fn main() {
    let a: Vec<String> = std::env::args().collect();
    let model = nurbix_step::read_step(&std::fs::read_to_string(&a[1]).unwrap()).unwrap();
    let mut part = model.parts[a[2].parse::<usize>().unwrap()].clone();
    for i in a[3..].iter().filter_map(|s| s.parse::<usize>().ok()) {
        part.faces[i].same_sense = !part.faces[i].same_sense;
    }
    let part = &part;
    let p = TessParams::for_part(part);
    let d = part.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
    let (mut whole, _) = tessellate_part(part, &p);
    whole.weld(1e-6 * d);
    let mut each = TriMesh::default();
    for f in &part.faces {
        if let Some(m) = tessellate_face(f, &p) {
            each.append(&m);
        }
    }
    each.weld(1e-6 * d);
    for (i, f) in part.faces.iter().enumerate() {
        if let Some(mut m) = tessellate_face(f, &p) {
            m.weld(1e-6 * d);
            let mut dir: HashMap<(u32, u32), usize> = HashMap::new();
            for t in &m.triangles {
                for k in 0..3 {
                    *dir.entry((t[k], t[(k + 1) % 3])).or_default() += 1;
                }
            }
            let twice = dir.values().filter(|n| **n > 1).count();
            if twice > 0 {
                println!("  face {i}: {twice} edges used twice the same way by its own triangles ({} triangles)", m.triangles.len());
            }
        }
    }
    // shells: faces joined by shared edges
    {
        let n = part.faces.len();
        let mut up: Vec<usize> = (0..n).collect();
        fn root(up: &mut [usize], mut i: usize) -> usize {
            while up[i] != i {
                up[i] = up[up[i]];
                i = up[i];
            }
            i
        }
        let mut by_edge: HashMap<*const nurbix_brep::topo::Edge, usize> = HashMap::new();
        for (i, f) in part.faces.iter().enumerate() {
            for c in f.loops.iter().flat_map(|l| &l.coedges) {
                let k = std::sync::Arc::as_ptr(&c.edge);
                if let Some(&j) = by_edge.get(&k) {
                    let (a, b) = (root(&mut up, i), root(&mut up, j));
                    up[a] = b;
                } else {
                    by_edge.insert(k, i);
                }
            }
        }
        let mut shells: HashMap<usize, Vec<usize>> = HashMap::new();
        for i in 0..n {
            let r = root(&mut up, i);
            shells.entry(r).or_default().push(i);
        }
        let mut list: Vec<Vec<usize>> = shells.into_values().collect();
        list.sort_by_key(|s| s[0]);
        for s in &list {
            let mut m = TriMesh::default();
            for &i in s {
                if let Some(t) = tessellate_face(&part.faces[i], &p) {
                    m.append(&t);
                }
            }
            m.weld(1e-6 * d);
            println!(
                "  shell of {} faces (first {}): unmatched {}, volume {:.3}",
                s.len(),
                s[0],
                unmatched(&m),
                m.signed_volume()
            );
        }
    }
    if std::env::var_os("WHERE").is_some() {
        let (mut m, tags, _) = nurbix_brep::tessellate_part_tagged(part, &p);
        let k: f64 = std::env::var("WELD")
            .ok()
            .and_then(|v| v.parse().ok())
            .unwrap_or(1e-6);
        // welded without dropping triangles (the tags stay with them): each vertex to the
        // first within k·d of it
        let cell = k * d;
        let key = |p: nurbix_nurbs::Vec3| {
            [
                (p.x / cell).floor() as i64,
                (p.y / cell).floor() as i64,
                (p.z / cell).floor() as i64,
            ]
        };
        let mut grid: HashMap<[i64; 3], Vec<u32>> = HashMap::new();
        let mut map = vec![0u32; m.vertices.len()];
        for (i, &q) in m.vertices.iter().enumerate() {
            let c = key(q);
            let mut found = None;
            'look: for dx in -1..=1 {
                for dy in -1..=1 {
                    for dz in -1..=1 {
                        if let Some(l) = grid.get(&[c[0] + dx, c[1] + dy, c[2] + dz]) {
                            if let Some(&j) = l
                                .iter()
                                .find(|&&j| (m.vertices[j as usize] - q).length() <= cell)
                            {
                                found = Some(j);
                                break 'look;
                            }
                        }
                    }
                }
            }
            map[i] = found.unwrap_or_else(|| {
                grid.entry(c).or_default().push(i as u32);
                i as u32
            });
        }
        for t in &mut m.triangles {
            *t = t.map(|v| map[v as usize]);
        }
        let mut dir: HashMap<(u32, u32), Vec<u32>> = HashMap::new();
        for (t, tri) in m.triangles.iter().enumerate() {
            if tri[0] == tri[1] || tri[1] == tri[2] || tri[0] == tri[2] {
                continue;
            }
            for k in 0..3 {
                dir.entry((tri[k], tri[(k + 1) % 3]))
                    .or_default()
                    .push(tags.get(t).copied().unwrap_or(0));
            }
        }
        let edges = part.edges();
        let polys: Vec<Vec<nurbix_nurbs::Vec3>> =
            edges.iter().map(|e| e.polyline(p.deflection)).collect();
        let near_edge = |q: nurbix_nurbs::Vec3| -> f64 {
            polys
                .iter()
                .flat_map(|pl| pl.windows(2))
                .map(|w| {
                    let dd = w[1] - w[0];
                    let t = ((q - w[0]).dot(dd) / dd.dot(dd).max(1e-300)).clamp(0.0, 1.0);
                    (w[0] + dd * t - q).length()
                })
                .fold(f64::MAX, f64::min)
        };
        let mut shown = 0;
        let (mut on, mut off) = (0, 0);
        for ((a, b), fs) in &dir {
            let back = dir.get(&(*b, *a)).map_or(0, |v| v.len());
            if back != fs.len() {
                let (pa, pb) = (m.vertices[*a as usize], m.vertices[*b as usize]);
                let mid = (pa + pb) * 0.5;
                let de = near_edge(mid);
                if de < k.max(1e-6) * d {
                    on += 1
                } else {
                    off += 1
                }
                if shown
                    < std::env::var("SHOW")
                        .ok()
                        .and_then(|v| v.parse().ok())
                        .unwrap_or(6)
                {
                    println!("  unmatched {a}->{b} faces {fs:?} (back {back}), length {:.3}, mid off B-Rep edges by {de:.3e}", (pb - pa).length());
                    shown += 1;
                }
            }
        }
        println!("  unmatched on a B-Rep edge {on}, inside faces {off}");
        let mut twice: std::collections::BTreeMap<Vec<u32>, usize> = Default::default();
        for fs in dir.values().filter(|fs| fs.len() > 1) {
            let mut k = fs.clone();
            k.sort();
            *twice.entry(k).or_default() += 1;
        }
        let mut list: Vec<_> = twice.into_iter().collect();
        list.sort_by_key(|e| std::cmp::Reverse(e.1));
        println!(
            "  edges used twice the same way, by faces: {:?}",
            &list[..list.len().min(8)]
        );
    }
    if let Ok(fi) = std::env::var("ALONE").map(|v| v.parse::<usize>().unwrap()) {
        // the face meshed alone: its open edges, on its boundary or not
        let f = &part.faces[fi];
        let mut m = tessellate_face(f, &p).unwrap_or_default();
        m.weld(1e-9 * d);
        let pts: Vec<nurbix_nurbs::Vec3> = f
            .loops
            .iter()
            .flat_map(|l| l.polyline(p.deflection))
            .collect();
        let segs: Vec<(nurbix_nurbs::Vec3, nurbix_nurbs::Vec3)> = f
            .loops
            .iter()
            .flat_map(|l| {
                let pl = l.polyline(p.deflection);
                (0..pl.len())
                    .map(move |i| (pl[i], pl[(i + 1) % pl.len()]))
                    .collect::<Vec<_>>()
            })
            .collect();
        let off = |q: nurbix_nurbs::Vec3| {
            segs.iter()
                .map(|(a, b)| {
                    let dd = *b - *a;
                    let t = ((q - *a).dot(dd) / dd.dot(dd).max(1e-300)).clamp(0.0, 1.0);
                    (*a + dd * t - q).length()
                })
                .fold(f64::MAX, f64::min)
        };
        let mut dir: HashMap<(u32, u32), usize> = HashMap::new();
        for t in &m.triangles {
            for k in 0..3 {
                *dir.entry((t[k], t[(k + 1) % 3])).or_default() += 1;
            }
        }
        let open: Vec<(u32, u32)> = dir
            .keys()
            .filter(|(a, b)| !dir.contains_key(&(*b, *a)))
            .copied()
            .collect();
        let inner: Vec<f64> = open
            .iter()
            .map(|(a, b)| off((m.vertices[*a as usize] + m.vertices[*b as usize]) * 0.5))
            .filter(|x| *x > 1e-6 * d)
            .collect();
        println!(
            "  face {fi} alone: {} triangles, {} boundary points, {} open edges, {} of them off the boundary {:?}",
            m.triangles.len(),
            pts.len(),
            open.len(),
            inner.len(),
            &inner[..inner.len().min(6)]
        );
    }
    if let Ok(fi) = std::env::var("LOOPS").map(|v| v.parse::<usize>().unwrap()) {
        let f = &part.faces[fi];
        if let nurbix_brep::Surface::Plane(fr) = &f.surface {
            let n = fr.z * if f.same_sense { 1.0 } else { -1.0 };
            let polys: Vec<Vec<(f64, f64)>> = f
                .loops
                .iter()
                .map(|l| {
                    l.polyline(p.deflection)
                        .iter()
                        .map(|q| {
                            let r = *q - fr.o;
                            (r.dot(fr.x), r.dot(fr.y))
                        })
                        .collect()
                })
                .collect();
            let area = |pl: &[(f64, f64)]| {
                pl.iter()
                    .zip(pl.iter().cycle().skip(1))
                    .map(|(a, b)| a.0 * b.1 - b.0 * a.1)
                    .sum::<f64>()
                    * 0.5
            };
            let inside = |pt: (f64, f64), pl: &[(f64, f64)]| {
                let mut c = false;
                let n = pl.len();
                for i in 0..n {
                    let (a, b) = (pl[i], pl[(i + 1) % n]);
                    if (a.1 > pt.1) != (b.1 > pt.1)
                        && pt.0 < (b.0 - a.0) * (pt.1 - a.1) / (b.1 - a.1) + a.0
                    {
                        c = !c;
                    }
                }
                c
            };
            println!(
                "  face {fi}: plane normal·z {:.0}, {} loops",
                n.dot(fr.z),
                f.loops.len()
            );
            let mesh_area = |face: &nurbix_brep::topo::Face| {
                tessellate_face(face, &p).map_or(-1.0, |m| {
                    (0..m.triangles.len())
                        .map(|t| {
                            let [a, b, c] = m.triangle_vertices(t);
                            0.5 * (b - a).cross(c - a).length()
                        })
                        .sum::<f64>()
                })
            };
            let mut thin = f.clone();
            thin.loops = f
                .loops
                .iter()
                .zip(&polys)
                .filter(|(_, pl)| area(pl).abs() > 1.0)
                .map(|(l, _)| l.clone())
                .collect();
            let sum: f64 = polys.iter().map(|pl| area(pl)).sum();
            println!(
                "    loops' area {sum:.3}; mesh {:.3}; without the slivers {:.3}",
                mesh_area(f),
                mesh_area(&thin)
            );
            for (i, pl) in polys.iter().enumerate() {
                let within: Vec<usize> = (0..polys.len())
                    .filter(|&j| j != i && inside(pl[0], &polys[j]))
                    .collect();
                println!(
                    "    loop {i}: {} pts, area {:.3}, inside loops {within:?}, edges {}",
                    pl.len(),
                    area(pl),
                    f.loops[i].coedges.len()
                );
            }
        }
    }
    if std::env::var_os("TOLS").is_some() {
        let (m0, _) = tessellate_part(part, &p);
        for k in [1e-6, 1e-5, 1e-4, 1e-3] {
            let mut m = m0.clone();
            m.weld(k * d);
            let mut tags = vec![0u32; m.triangles.len()];
            let before = unmatched(&m);
            nurbix_mesh::repair::conform(&mut m, &mut tags, k * d);
            println!(
                "  weld {k:e}·size ({:.4} mm): unmatched {before}, after conform {}",
                k * d,
                unmatched(&m)
            );
        }
    }
    println!(
        "whole: {} triangles, unmatched {}; face by face: {} triangles, unmatched {}",
        whole.triangles.len(),
        unmatched(&whole),
        each.triangles.len(),
        unmatched(&each)
    );
}
