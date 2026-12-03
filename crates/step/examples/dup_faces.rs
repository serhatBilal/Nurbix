//! `dup_faces file.step...` — per part: edges used by more than two faces, and faces that repeat
//! another (the same edges).
use std::collections::HashMap;
use std::sync::Arc;
fn main() {
    for path in std::env::args().skip(1) {
        let model = nurbix_step::read_step(&std::fs::read_to_string(&path).unwrap()).unwrap();
        for (pi, part) in model.parts.iter().enumerate() {
            let mut uses: HashMap<*const nurbix_brep::topo::Edge, usize> = HashMap::new();
            let mut sets: HashMap<Vec<usize>, Vec<usize>> = HashMap::new();
            for (fi, f) in part.faces.iter().enumerate() {
                let mut es: Vec<usize> = f
                    .loops
                    .iter()
                    .flat_map(|l| &l.coedges)
                    .map(|c| Arc::as_ptr(&c.edge) as usize)
                    .collect();
                for &e in &es {
                    *uses.entry(e as *const _).or_default() += 1;
                }
                es.sort();
                sets.entry(es).or_default().push(fi);
            }
            // faces lying on one another: the same surface and the same outline points
            let size = part.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
            let outline = |f: &nurbix_brep::topo::Face| -> Vec<[i64; 3]> {
                let mut v: Vec<[i64; 3]> = f
                    .loops
                    .iter()
                    .flat_map(|l| l.polyline(1e-3 * size))
                    .map(|p| [p.x, p.y, p.z].map(|c| (c / (1e-5 * size)).round() as i64))
                    .collect();
                v.sort();
                v.dedup();
                v
            };
            let outs: Vec<_> = part.faces.iter().map(outline).collect();
            let mut on: Vec<(usize, usize, bool)> = Vec::new();
            for i in 0..part.faces.len() {
                for j in i + 1..part.faces.len() {
                    if outs[i] == outs[j]
                        && nurbix_brep::naming::same_surface(
                            &part.faces[i].surface,
                            &part.faces[j].surface,
                            size,
                        )
                    {
                        on.push((i, j, part.faces[i].same_sense == part.faces[j].same_sense));
                    }
                }
            }
            if !on.is_empty() {
                println!(
                    "{} #{pi}: faces on one another (i, j, same sense): {on:?}",
                    std::path::Path::new(&path)
                        .file_name()
                        .unwrap()
                        .to_string_lossy()
                );
            }
            let over = uses.values().filter(|n| **n > 2).count();
            let dups: Vec<&Vec<usize>> = sets.values().filter(|v| v.len() > 1).collect();
            if over > 0 || !dups.is_empty() {
                println!(
                    "{} #{pi}: {} faces, edges used 3+ times {over}, repeated faces {:?}",
                    std::path::Path::new(&path)
                        .file_name()
                        .unwrap()
                        .to_string_lossy(),
                    part.faces.len(),
                    dups
                );
            }
        }
    }
}
