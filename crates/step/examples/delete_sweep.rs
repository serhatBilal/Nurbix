//! `delete_sweep file.step [max_faces]` — every face of every part (up to `max_faces` faces a
//! part) taken away with `delete_face`: how many succeed, by the face's surface kind and by
//! the path taken (a blend chain of more than one face), and the time.
use nurbix_brep::direct::{blend_chain, delete_face};
use std::collections::BTreeMap;
fn main() {
    let a: Vec<String> = std::env::args().collect();
    let max: usize = a.get(2).and_then(|s| s.parse().ok()).unwrap_or(400);
    let model = nurbix_step::read_step(&std::fs::read_to_string(&a[1]).unwrap()).unwrap();
    let t = std::time::Instant::now();
    let mut by: BTreeMap<String, (usize, usize)> = BTreeMap::new();
    let (mut chains, mut chain_ok) = (0, 0);
    for part in model
        .parts
        .iter()
        .filter(|p| p.faces.len() >= 4 && p.faces.len() <= max)
    {
        for i in 0..part.faces.len() {
            let kind = format!("{:?}", std::mem::discriminant(&part.faces[i].surface));
            let ok = delete_face(part, i).is_ok();
            let e = by.entry(kind).or_default();
            e.0 += 1;
            if ok {
                e.1 += 1;
            }
            if blend_chain(part, i).len() > 1 {
                chains += 1;
                chain_ok += ok as usize;
            }
        }
    }
    let (n, ok) = by.values().fold((0, 0), |a, b| (a.0 + b.0, a.1 + b.1));
    println!("{by:?}\nfaces {n}, taken away {ok}; in a blend chain {chains}, taken away {chain_ok}; in {:.1?}", t.elapsed());
}
