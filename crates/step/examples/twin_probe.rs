//! `twin_probe file.step part [cons]` — the faces the file gives twice dropped (and with `cons`
//! the senses made consistent): the edges left open or run twice the same way, by faces.
use nurbix_brep::{tessellate_part_tagged, TessParams};
use std::collections::{BTreeMap, HashMap};
fn main() {
    let a: Vec<String> = std::env::args().collect();
    let model = nurbix_step::read_step(&std::fs::read_to_string(&a[1]).unwrap()).unwrap();
    let part = &model.parts[a[2].parse::<usize>().unwrap()];
    let (single, n) = nurbix_brep::repair::drop_twin_faces(part);
    println!("twin faces dropped: {n}");
    let single = if a.get(3).map(|s| s.as_str()) == Some("cons") {
        nurbix_brep::repair::orient_consistently(&single).0
    } else {
        single
    };
    let (m, tags, _) = tessellate_part_tagged(&single, &TessParams::for_part(&single));
    let tol = 1e-6 * single.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
    let key = |i: u32| {
        let q = m.vertices[i as usize];
        [q.x, q.y, q.z].map(|c| (c / tol).round() as i64)
    };
    let mut dir: HashMap<([i64; 3], [i64; 3]), Vec<u32>> = HashMap::new();
    for (ti, t) in m.triangles.iter().enumerate() {
        for k in 0..3 {
            let (p, q) = (key(t[k]), key(t[(k + 1) % 3]));
            if p != q {
                dir.entry((p, q)).or_default().push(tags[ti]);
            }
        }
    }
    let mut alone: BTreeMap<u32, usize> = BTreeMap::new();
    let mut same: BTreeMap<Vec<u32>, usize> = BTreeMap::new();
    for ((p, q), fs) in &dir {
        if fs.len() > 1 {
            let mut f = fs.clone();
            f.sort_unstable();
            *same.entry(f).or_default() += 1;
        }
        if !dir.contains_key(&(*q, *p)) {
            for f in fs {
                *alone.entry(*f).or_default() += 1;
            }
        }
    }
    println!("open by face: {alone:?}");
    println!("same way by faces: {same:?}");
}
