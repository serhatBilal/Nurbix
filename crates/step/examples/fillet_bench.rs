//! Time a fillet on the first suitable straight edge of every part of a STEP file.
use nurbix_brep::{fillet_edge, Curve, Surface};
use std::time::Instant;

fn main() {
    let path = std::env::args()
        .nth(1)
        .expect("usage: fillet_bench file.step [size]");
    let size: f64 = std::env::args()
        .nth(2)
        .and_then(|s| s.parse().ok())
        .unwrap_or(0.5);
    let text = std::fs::read_to_string(&path).expect("read");
    let model = nurbix_step::read_step(&text).expect("parse");
    for part in &model.parts {
        let edges = part.edges();
        // straight edges whose two faces are planes
        let mut tried = 0;
        for (i, e) in edges.iter().enumerate() {
            let circle = matches!(e.curve, Curve::Circle { .. });
            if !(matches!(e.curve, Curve::Line { .. }) || circle)
                || (!circle && (e.end - e.start).length() < 4.0 * size)
            {
                continue;
            }
            let uses: Vec<usize> = part
                .faces
                .iter()
                .enumerate()
                .filter(|(_, f)| {
                    f.loops
                        .iter()
                        .any(|l| l.coedges.iter().any(|c| std::sync::Arc::ptr_eq(&c.edge, e)))
                })
                .map(|(i, _)| i)
                .collect();
            let planar = uses
                .iter()
                .all(|&f| matches!(part.faces[f].surface, Surface::Plane(_)));
            if uses.len() != 2 || (!circle && !planar) {
                continue;
            }
            let t = Instant::now();
            let r = fillet_edge(part, i, size, false);
            println!(
                "{:>24} faces={:>4} {} edge {:>4}: {} in {:.0?}",
                part.name.chars().take(24).collect::<String>(),
                part.faces.len(),
                if circle { "circle" } else { "line  " },
                i,
                match &r {
                    Ok(p) => {
                        let params = nurbix_brep::TessParams::for_part(p);
                        let (mut m, rep) = nurbix_brep::tessellate_part(p, &params);
                        let v = m.signed_volume();
                        let (m0, _) = nurbix_brep::tessellate_part(
                            part,
                            &nurbix_brep::TessParams::for_part(part),
                        );
                        m.weld(1e-6);
                        format!(
                            "ok → {} faces, failed {} watertight {} volume {:+.4} ({:.3}%)",
                            p.faces.len(),
                            rep.failed_faces,
                            m.is_watertight(),
                            v - m0.signed_volume(),
                            100.0 * (v - m0.signed_volume()) / m0.signed_volume()
                        )
                    }
                    Err(e) => format!("err {e}"),
                },
                t.elapsed()
            );
            tried += 1;
            if tried >= 4 {
                break;
            }
        }
    }
}
