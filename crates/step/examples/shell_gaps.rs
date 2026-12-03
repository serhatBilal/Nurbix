//! `shell_gaps file.step part thickness` — shell the part, tessellate it and weld at 1e-7 of
//! its size: the edges left open, by the kinds of the faces they belong to (mesh patch or exact
//! surface), and how far each open edge's ends are from the nearest point of another face.
use nurbix_brep::{shell_body, tessellate_part_healed, Surface, TessParams};
use std::collections::{BTreeMap, HashMap};
fn main() {
    let a: Vec<String> = std::env::args().collect();
    let model = nurbix_step::read_step(&std::fs::read_to_string(&a[1]).unwrap()).unwrap();
    let part = &model.parts[a[2].parse::<usize>().unwrap()];
    let t: f64 = a[3].parse().unwrap();
    let s = shell_body(part, t, &[]).unwrap();
    let (m, tags, _) = tessellate_part_healed(&s, &TessParams::for_part(&s));
    let size = s.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
    let tol = std::env::var("GAP_TOL")
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(1e-7)
        * size;
    let key = |i: u32| {
        let q = m.vertices[i as usize];
        [q.x, q.y, q.z].map(|c| (c / tol).round() as i64)
    };
    // per directed edge (its ends' keys): its ends' vertices and its face
    type Uses = HashMap<([i64; 3], [i64; 3]), (u32, u32, u32)>;
    let mut dir: Uses = HashMap::new();
    for (ti, t) in m.triangles.iter().enumerate() {
        for k in 0..3 {
            let (p, q) = (key(t[k]), key(t[(k + 1) % 3]));
            if p != q {
                dir.insert((p, q), (t[k], t[(k + 1) % 3], tags[ti]));
            }
        }
    }
    let kind = |f: u32| match s.faces[f as usize].surface {
        Surface::Mesh(_) => "mesh",
        _ => "exact",
    };
    let mut by_kind: BTreeMap<&str, usize> = BTreeMap::new();
    let mut gaps: Vec<f64> = Vec::new();
    for ((p, q), (va, _, f)) in &dir {
        if dir.contains_key(&(*q, *p)) {
            continue;
        }
        *by_kind.entry(kind(*f)).or_default() += 1;
        let (vb, pa0) = (dir[&(*p, *q)].1, m.vertices[*va as usize]);
        // the nearest point of another face, and that face
        let other = m
            .triangles
            .iter()
            .enumerate()
            .filter(|(ti, _)| tags[*ti] != *f)
            .flat_map(|(ti, t)| {
                let g = tags[ti];
                t.iter().map(move |&v| (g, v))
            })
            .map(|(g, v)| (g, (m.vertices[v as usize] - pa0).length()))
            .min_by(|x, y| x.1.total_cmp(&y.1));
        println!(
            "open {:?}->{:?} face {f} ({}) len {:.3e}; nearest other face {:?}",
            pa0,
            m.vertices[vb as usize],
            kind(*f),
            (m.vertices[vb as usize] - pa0).length(),
            other.map(|(g, d)| (g, kind(g), d))
        );
        // the nearest vertex of another face to this edge's start
        let pa = m.vertices[*va as usize];
        let near = m
            .vertices
            .iter()
            .enumerate()
            .filter(|(i, _)| key(*i as u32) != *p)
            .map(|(_, v)| (*v - pa).length())
            .fold(f64::MAX, f64::min);
        gaps.push(near / size);
    }
    gaps.sort_by(f64::total_cmp);
    println!("open edges at 1e-7: {:?}", by_kind);
    if !gaps.is_empty() {
        println!(
            "nearest other point (share of size): min {:.2e} median {:.2e} max {:.2e}",
            gaps[0],
            gaps[gaps.len() / 2],
            gaps[gaps.len() - 1]
        );
    }
}
