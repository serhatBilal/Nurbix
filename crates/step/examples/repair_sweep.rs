//! `repair_sweep file.step...` — per part: faces, B-Rep edges used by one face only (free),
//! edges whose two uses lie apart, and whether the tessellation closes up; then totals.
use nurbix_brep::{Part, TessParams, TessReport};

/// The part's tessellation; with `HEALED` set, mended where faces meet (as the app shows it).
fn tessellate_part(part: &Part, p: &TessParams) -> (nurbix_mesh::TriMesh, TessReport) {
    if std::env::var_os("HEALED").is_some() {
        let (m, _, r) = nurbix_brep::tessellate_part_healed(part, p);
        (m, r)
    } else {
        nurbix_brep::tessellate_part(part, p)
    }
}
use std::collections::HashMap;
use std::sync::Arc;

fn main() {
    let (mut parts, mut closed_brep, mut closed_mesh) = (0, 0, 0);
    for path in std::env::args().skip(1) {
        let Ok(model) = nurbix_step::read_step(&std::fs::read_to_string(&path).unwrap_or_default())
        else {
            println!("{path}: not read");
            continue;
        };
        let name = std::path::Path::new(&path)
            .file_name()
            .unwrap()
            .to_string_lossy()
            .to_string();
        let mut seen = std::collections::HashSet::new();
        for (pi, part) in model.parts.iter().enumerate() {
            if !seen.insert(Arc::as_ptr(&Arc::new(())) as usize + pi) || part.faces.len() < 3 {
                continue;
            }
            parts += 1;
            let mut uses: HashMap<*const nurbix_brep::topo::Edge, usize> = HashMap::new();
            for f in &part.faces {
                for ce in f.loops.iter().flat_map(|l| &l.coedges) {
                    *uses.entry(Arc::as_ptr(&ce.edge)).or_default() += 1;
                }
            }
            let free = uses.values().filter(|n| **n == 1).count();
            let (mut m, rep) = tessellate_part(part, &TessParams::for_part(part));
            let diag = part.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
            m.weld(1e-6 * diag);
            let tight = m.is_watertight() && rep.failed_faces == 0;
            if free == 0 {
                closed_brep += 1;
            }
            if tight {
                closed_mesh += 1;
            }
            let gap = if tight {
                0.0
            } else {
                // the smallest weld (in parts of the size) that closes it
                let (m0, _) = tessellate_part(part, &TessParams::for_part(part));
                [1e-5, 1e-4, 1e-3, 1e-2]
                    .into_iter()
                    .find(|k| {
                        let mut w = m0.clone();
                        w.weld(k * diag);
                        w.is_watertight()
                    })
                    .unwrap_or(f64::INFINITY)
            };
            let conformed = if tight {
                true
            } else {
                let (mut m0, _) = tessellate_part(part, &TessParams::for_part(part));
                m0.weld(1e-6 * diag);
                let mut tags = vec![0u32; m0.triangles.len()];
                let dfl = TessParams::for_part(part).deflection;
                nurbix_mesh::repair::conform(&mut m0, &mut tags, dfl);
                m0.weld(1e-6 * diag);
                m0.is_watertight()
            };
            // edges used twice the same way (a face turned the wrong way) and edges alone
            let (same_way, alone) = {
                let mut dir: HashMap<(u32, u32), usize> = HashMap::new();
                for t in &m.triangles {
                    for k in 0..3 {
                        *dir.entry((t[k], t[(k + 1) % 3])).or_default() += 1;
                    }
                }
                let same = dir.values().filter(|c| **c > 1).count();
                let alone = dir
                    .keys()
                    .filter(|(a, b)| !dir.contains_key(&(*b, *a)))
                    .count();
                (same, alone)
            };
            let (fixed, turned) =
                nurbix_brep::repair::repair_orientation(part).unwrap_or((part.clone(), 0));
            let (fixed_tight, after) = {
                let (mut m2, rep2) = tessellate_part(&fixed, &TessParams::for_part(&fixed));
                m2.weld(1e-6 * diag);
                let mut dir: HashMap<(u32, u32), usize> = HashMap::new();
                for t in &m2.triangles {
                    for k in 0..3 {
                        *dir.entry((t[k], t[(k + 1) % 3])).or_default() += 1;
                    }
                }
                let same = dir.values().filter(|c| **c > 1).count();
                let alone = dir
                    .keys()
                    .filter(|(a, b)| !dir.contains_key(&(*b, *a)))
                    .count();
                (m2.is_watertight() && rep2.failed_faces == 0, (same, alone))
            };
            if tight && turned > 0 {
                println!("{name} part {pi}: closed, but {turned} faces would be turned!");
            }
            let ends = part
                .faces
                .iter()
                .flat_map(|f| &f.loops)
                .flat_map(|l| &l.coedges)
                .map(|ce| {
                    let e = &ce.edge;
                    let (a, b) = e.range();
                    (e.curve.point(a) - e.start)
                        .length()
                        .max((e.curve.point(b) - e.end).length())
                })
                .fold(0.0f64, f64::max);
            if free > 0 || !tight {
                println!(
                    "ENDS {name}#{pi}: worst edge end off its vertex by {:.2e} of the size",
                    ends / diag
                );
                println!(
                    "OPEN {}#{pi} faces {} turned {turned} closes {fixed_tight} after: same-way {} alone {}",
                    name,
                    part.faces.len(),
                    after.0,
                    after.1
                );
                println!("  oriented: {turned} faces turned, closes {fixed_tight}");
                println!("  closes at weld {gap:e} of the size; conformed closes {conformed}; same-way edges {same_way}, edges alone {alone}; kind {}", if same_way > 0 && same_way * 2 >= alone { "orientation" } else { "gaps" });
                println!(
                    "{name} part {pi} ({}): {} faces, free edges {free}, failed faces {}, mesh closed {tight}",
                    part.name,
                    part.faces.len(),
                    rep.failed_faces
                );
            }
        }
    }
    println!("parts {parts}, B-Rep closed {closed_brep}, mesh closed {closed_mesh}");
}
