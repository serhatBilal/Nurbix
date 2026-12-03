//! `face_probe file.step face...` — the loops of faces of the file's first part: each edge's
//! ends, its kind and the faces it is shared with.
use std::sync::Arc;

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let p = nurbix_step::read_step(&std::fs::read_to_string(&a[1]).unwrap())
        .unwrap()
        .parts
        .remove(0);
    let short = |v: nurbix_nurbs::Vec3| format!("({:.3},{:.3},{:.3})", v.x, v.y, v.z);
    for i in a[2..].iter().map(|s| s.parse::<usize>().unwrap()) {
        let f = &p.faces[i];
        let surface: String = format!("{:?}", f.surface).chars().take(100).collect();
        println!("face {i}: {surface}");
        for (li, l) in f.loops.iter().enumerate() {
            println!("  loop {li}:");
            for ce in &l.coedges {
                let (s, e) = if ce.forward {
                    (ce.edge.start, ce.edge.end)
                } else {
                    (ce.edge.end, ce.edge.start)
                };
                let with: Vec<usize> = p
                    .faces
                    .iter()
                    .enumerate()
                    .filter(|(j, g)| {
                        *j != i
                            && g.loops
                                .iter()
                                .flat_map(|l| &l.coedges)
                                .any(|c| Arc::ptr_eq(&c.edge, &ce.edge))
                    })
                    .map(|(j, _)| j)
                    .collect();
                let kind: String = format!("{:?}", ce.edge.curve).chars().take(8).collect();
                println!("    {} -> {} {kind} with {with:?}", short(s), short(e));
            }
        }
    }
}
