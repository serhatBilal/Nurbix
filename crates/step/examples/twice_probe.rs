//! `twice_probe file.step` — faces of the first part that run along an edge more than once.
use nurbix_brep::Edge;
use std::collections::HashMap;
use std::sync::Arc;

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let p = nurbix_step::read_step(&std::fs::read_to_string(&a[1]).unwrap())
        .unwrap()
        .parts
        .remove(0);
    for (i, f) in p.faces.iter().enumerate() {
        type Uses = (Arc<Edge>, usize, Vec<bool>);
        let mut uses: HashMap<*const Edge, Uses> = HashMap::new();
        for ce in f.loops.iter().flat_map(|l| &l.coedges) {
            let u = uses
                .entry(Arc::as_ptr(&ce.edge))
                .or_insert_with(|| (ce.edge.clone(), 0, Vec::new()));
            u.1 += 1;
            u.2.push(ce.forward);
        }
        for (e, n, dirs) in uses.into_values() {
            if n > 1 {
                println!(
                    "face {i} ({} loops, {:?}): edge {:?}..{:?} used {n}x {dirs:?}",
                    f.loops.len(),
                    format!("{:?}", f.surface)
                        .chars()
                        .take(40)
                        .collect::<String>(),
                    e.start,
                    e.end
                );
            }
        }
    }
}
