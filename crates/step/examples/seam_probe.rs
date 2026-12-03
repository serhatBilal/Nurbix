//! `seam_probe file.step part` — for each edge of the part, how the two faces' tessellations
//! sample it: points of one face's boundary near the edge with no point of the other there.
use nurbix_brep::{tessellate_face, TessParams};
use std::collections::HashMap;
use std::sync::Arc;

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let model = nurbix_step::read_step(&std::fs::read_to_string(&a[1]).unwrap()).unwrap();
    let part = &model.parts[a[2].parse::<usize>().unwrap()];
    let p = TessParams::for_part(part);
    let diag = part.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
    let meshes: Vec<_> = part.faces.iter().map(|f| tessellate_face(f, &p)).collect();
    let mut users: HashMap<*const nurbix_brep::topo::Edge, Vec<usize>> = HashMap::new();
    for (fi, f) in part.faces.iter().enumerate() {
        for ce in f.loops.iter().flat_map(|l| &l.coedges) {
            users.entry(Arc::as_ptr(&ce.edge)).or_default().push(fi);
        }
    }
    // the whole part's triangles: edges used twice the same way, by face
    let (mut m, tags, _) = nurbix_brep::tessellate_part_tagged(part, &p);
    m.weld(1e-6 * diag);
    let mut dir: HashMap<(u32, u32), Vec<u32>> = HashMap::new();
    for (t, tri) in m.triangles.iter().enumerate() {
        for k in 0..3 {
            dir.entry((tri[k], tri[(k + 1) % 3]))
                .or_default()
                .push(tags[t]);
        }
    }
    let mut same: HashMap<(u32, u32), usize> = HashMap::new();
    let mut lone: HashMap<u32, usize> = HashMap::new();
    for ((a, b), fs) in &dir {
        if fs.len() > 1 {
            *same
                .entry((fs[0].min(fs[1]), fs[0].max(fs[1])))
                .or_default() += 1;
        }
        if !dir.contains_key(&(*b, *a)) {
            for f in fs {
                *lone.entry(*f).or_default() += 1;
            }
        }
    }
    println!("same-way edges between faces {same:?}; edges with no reverse by face {lone:?}");
    for ((a, b), fs) in &dir {
        if !dir.contains_key(&(*b, *a)) {
            let (pa, pb) = (m.vertices[*a as usize], m.vertices[*b as usize]);
            let near = |q: nurbix_nurbs::Vec3, skip: u32| {
                m.vertices
                    .iter()
                    .enumerate()
                    .filter(|(i, _)| *i as u32 != skip)
                    .map(|(_, v)| (*v - q).length())
                    .fold(f64::MAX, f64::min)
            };
            println!(
                "  lone {a}->{b} face {fs:?} len {:.3e} ends near-other {:.2e} {:.2e} at {pa:?}",
                (pb - pa).length(),
                near(pa, *a),
                near(pb, *b)
            );
        }
    }
    let tight = |q: &nurbix_brep::topo::Part| {
        let (mut m, _) = nurbix_brep::tessellate_part(q, &p);
        m.weld(1e-6 * diag);
        m.is_watertight()
    };
    let (o1, t1) = nurbix_brep::repair::orient_faces(part);
    let (o2, t2) = nurbix_brep::repair::orient_consistently(&o1);
    let vol = |q: &nurbix_brep::topo::Part| nurbix_brep::tessellate_part(q, &p).0.signed_volume();
    println!(
        "volumes: input {} oriented {} consistent {}",
        vol(part),
        vol(&o1),
        vol(&o2)
    );
    println!(
        "orient_faces turned {t1}: tight {}; then consistently turned {t2}: tight {}",
        tight(&o1),
        tight(&o2)
    );
    for (fi, f) in part.faces.iter().enumerate() {
        for ce in f.loops.iter().flat_map(|l| &l.coedges) {
            println!(
                "  face {fi} coedge {:p} forward {} range {:?}",
                Arc::as_ptr(&ce.edge),
                ce.forward,
                ce.edge.range()
            );
        }
    }
    for (fi, f) in part.faces.iter().enumerate() {
        if let Some(m) = &meshes[fi] {
            let (mut agree, mut total) = (0, 0);
            for t in 0..m.triangles.len() {
                let [a, b, c] = m.triangle_vertices(t);
                let n = (b - a).cross(c - a);
                let (u, v) = f.surface.inverse((a + b + c) * (1.0 / 3.0), None);
                let sn = f.surface.normal(u, v) * if f.same_sense { 1.0 } else { -1.0 };
                total += 1;
                if n.dot(sn) > 0.0 {
                    agree += 1;
                }
            }
            println!("face {fi}: triangles agreeing with the sense {agree}/{total}");
        }
    }
    for fi in lone.keys() {
        let f = &part.faces[*fi as usize];
        println!(
            "  face {fi}: same_sense {} loops {:?} surface {:?}",
            f.same_sense,
            f.loops.iter().map(|l| l.coedges.len()).collect::<Vec<_>>(),
            std::mem::discriminant(&f.surface)
        );
    }
    for (fi, f) in part.faces.iter().enumerate() {
        for ce in f.loops.iter().flat_map(|l| &l.coedges) {
            let fs = &users[&Arc::as_ptr(&ce.edge)];
            let poly = ce.edge.polyline(p.deflection);
            let near_edge = |q: nurbix_nurbs::Vec3| {
                poly.windows(2).any(|w| {
                    let d = w[1] - w[0];
                    let t = ((q - w[0]).dot(d) / d.dot(d).max(1e-300)).clamp(0.0, 1.0);
                    (w[0] + d * t - q).length() < 1e-5 * diag
                })
            };
            let on = |m: &Option<nurbix_mesh::TriMesh>| -> Vec<nurbix_nurbs::Vec3> {
                m.as_ref()
                    .map(|m| {
                        m.vertices
                            .iter()
                            .copied()
                            .filter(|q| near_edge(*q))
                            .collect()
                    })
                    .unwrap_or_default()
            };
            for &g in fs.iter().filter(|g| **g != fi) {
                let (mine, theirs) = (on(&meshes[fi]), on(&meshes[g]));
                let lone = mine
                    .iter()
                    .filter(|q| !theirs.iter().any(|r| (**q - *r).length() < 1e-6 * diag))
                    .count();
                if lone > 0 {
                    println!("face {fi} ({} loops) vs face {g}: edge polyline {} pts, mine {} near it, {} with no match; curve {:?}", f.loops.len(), poly.len(), mine.len(), lone, std::mem::discriminant(&ce.edge.curve));
                }
            }
        }
    }
}
#[allow(dead_code)]
fn unused() {}
