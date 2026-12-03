//! Read IGES files and report what came in: bodies, faces, sewing, tessellation, volume;
//! then write them back out and read that again.
//! `cargo run --release -p nurbix-iges --example iges_probe -- a.igs b.igs`

use nurbix_brep::tess::{tessellate_part, TessParams};

fn main() {
    for path in std::env::args().skip(1) {
        let t = std::time::Instant::now();
        let text = match std::fs::read_to_string(&path) {
            Ok(t) => t,
            Err(e) => {
                println!("{path}: {e}");
                continue;
            }
        };
        let model = match nurbix_iges::read_iges(&text) {
            Ok(m) => m,
            Err(e) => {
                println!("{path}: {e}");
                continue;
            }
        };
        let faces: usize = model.parts.iter().map(|p| p.faces.len()).sum();
        println!(
            "{path}: {} bodies, {faces} faces, {} edges sewn, {} warnings, read in {:.2?}",
            model.parts.len(),
            model.sewn_edges,
            model.warnings.len(),
            t.elapsed()
        );
        for w in model.warnings.iter().take(8) {
            println!("  warning: {w}");
        }
        for (i, p) in model.parts.iter().enumerate() {
            let mut uses = std::collections::HashMap::new();
            for ce in p
                .faces
                .iter()
                .flat_map(|f| &f.loops)
                .flat_map(|l| &l.coedges)
            {
                *uses.entry(std::sync::Arc::as_ptr(&ce.edge)).or_insert(0) += 1;
            }
            let free = uses.values().filter(|&&n| n == 1).count();
            println!(
                "  body {i}: {} edges, {free} used by one face only",
                uses.len()
            );
            let (mut mesh, rep) = tessellate_part(p, &TessParams::for_part(p));
            let diag = mesh.bounds().map_or(1.0, |(a, b)| (b - a).length());
            mesh.weld(diag * 1e-9);
            println!(
                "  body {i}: {} faces, {} failed, {} triangles, watertight {}, volume {:.4}, area {:.4}",
                p.faces.len(),
                rep.failed_faces,
                mesh.triangles.len(),
                mesh.is_watertight(),
                mesh.signed_volume(),
                mesh.surface_area()
            );
        }
        let t = std::time::Instant::now();
        let (out, report) = nurbix_iges::write_iges(&model.parts, "probe");
        let again = nurbix_iges::read_iges(&out).expect("written file reads back");
        let area = |parts: &[nurbix_brep::Part]| -> f64 {
            parts
                .iter()
                .map(|p| {
                    tessellate_part(p, &TessParams::for_part(p))
                        .0
                        .surface_area()
                })
                .sum()
        };
        let (a0, a1) = (area(&model.parts), area(&again.parts));
        println!(
            "  written and read back in {:.2?}: {} faces skipped, {} bodies, area {a1:.4} ({:+.3}%)",
            t.elapsed(),
            report.skipped_faces,
            again.parts.len(),
            (a1 / a0 - 1.0) * 100.0
        );
    }
}
