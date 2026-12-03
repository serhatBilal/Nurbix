//! `closure_sweep file.step...` — for every part of three faces or more that does not close up
//! once tessellated, the faces whose triangles leave edges unmatched (with the surface type, the
//! number of loops when more than one, and how many edges), and a count by surface type.
use nurbix_brep::{tessellate_part_tagged, Surface, TessParams};
use std::collections::{BTreeMap, HashMap};
fn main() {
    let mut kinds: BTreeMap<String, usize> = BTreeMap::new();
    for path in std::env::args().skip(1) {
        let Ok(model) = nurbix_step::read_step(&std::fs::read_to_string(&path).unwrap()) else {
            continue;
        };
        for (pi, part) in model.parts.iter().enumerate() {
            if part.faces.len() < 3 {
                continue;
            }
            let p = TessParams::for_part(part);
            let (mut m, tags, _) = tessellate_part_tagged(part, &p);
            // welded without dropping triangles, so that `tags` stays with them
            let tol = 1e-6 * part.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
            {
                let mut ids: HashMap<[i64; 3], u32> = HashMap::new();
                let mut map = vec![0u32; m.vertices.len()];
                for (i, q) in m.vertices.iter().enumerate() {
                    let k = [q.x, q.y, q.z].map(|c| (c / tol).round() as i64);
                    map[i] = *ids.entry(k).or_insert(i as u32);
                }
                for t in &mut m.triangles {
                    *t = t.map(|v| map[v as usize]);
                }
                m.triangles
                    .retain(|t| t[0] != t[1] && t[1] != t[2] && t[0] != t[2]);
            }
            let mut users: HashMap<(u32, u32), Vec<u32>> = HashMap::new();
            for (ti, t) in m.triangles.iter().enumerate() {
                for k in 0..3 {
                    users
                        .entry((t[k], t[(k + 1) % 3]))
                        .or_default()
                        .push(tags[ti]);
                }
            }
            let mut bad: BTreeMap<u32, usize> = BTreeMap::new();
            for ((a, b), fs) in &users {
                if fs.len() != 1 || users.get(&(*b, *a)).map(|r| r.len()) != Some(1) {
                    for f in fs {
                        *bad.entry(*f).or_default() += 1;
                    }
                }
            }
            if bad.is_empty() {
                continue;
            }
            let name = |s: &Surface| match s {
                Surface::Plane(_) => "plane",
                Surface::Cylinder { .. } => "cylinder",
                Surface::Cone { .. } => "cone",
                Surface::Sphere { .. } => "sphere",
                Surface::Torus { .. } => "torus",
                Surface::Nurbs(_) => "nurbs",
                Surface::Revolution { .. } => "revolution",
                Surface::Extrusion { .. } => "extrusion",
                _ => "other",
            };
            let list: Vec<String> = bad
                .iter()
                .map(|(f, n)| {
                    let face = &part.faces[*f as usize];
                    *kinds.entry(name(&face.surface).into()).or_default() += 1;
                    format!(
                        "{f}:{}{}x{n}",
                        name(&face.surface),
                        if face.loops.len() > 1 {
                            format!("({}L)", face.loops.len())
                        } else {
                            String::new()
                        }
                    )
                })
                .collect();
            println!(
                "{} part {pi} ({} faces): {}",
                std::path::Path::new(&path)
                    .file_name()
                    .unwrap()
                    .to_string_lossy(),
                part.faces.len(),
                list.join(" ")
            );
        }
    }
    println!("faces with unmatched edges by surface: {kinds:?}");
}
