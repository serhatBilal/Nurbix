//! Development tool: `cargo run --release -p nurbix-step --example stepinfo -- file.step`
use nurbix_brep::{tessellate_part, TessParams};
use std::time::Instant;

fn main() {
    for path in std::env::args().skip(1) {
        let text = std::fs::read_to_string(&path).expect("read file");
        let t0 = Instant::now();
        let model = match nurbix_step::read_step(&text) {
            Ok(m) => m,
            Err(e) => {
                println!("{path}: ERROR {e}");
                continue;
            }
        };
        let t_read = t0.elapsed();
        println!(
            "{path}: schema={} parts={} warnings={} read={:?}",
            model.schema,
            model.parts.len(),
            model.warnings.len(),
            t_read
        );
        for w in model.warnings.iter().take(5) {
            println!("   warn: {w}");
        }
        for i in &model.instances {
            let o = i.xform.t;
            println!(
                "   instance '{}' part={} t=({:.1},{:.1},{:.1})",
                i.name, i.part, o.x, o.y, o.z
            );
        }
        let mut total_tris = 0;
        let mut reasons: std::collections::BTreeMap<&str, usize> = Default::default();
        let mut failed = 0;
        let t1 = Instant::now();
        for part in &model.parts {
            let (mut mesh, rep) = tessellate_part(part, &TessParams::for_part(part));
            failed += rep.failed_faces;
            for (_, why) in &rep.failures {
                *reasons.entry(*why).or_insert(0usize) += 1;
            }
            total_tris += mesh.triangles.len();
            let vol = mesh.signed_volume();
            let area = mesh.surface_area();
            mesh.weld(1e-6);
            println!(
                "   part '{}': faces={} failed={} tris={} volume={:.4} area={:.4} watertight={}",
                part.name,
                rep.faces,
                rep.failed_faces,
                mesh.triangles.len(),
                vol,
                area,
                mesh.is_watertight()
            );
        }
        for (why, n) in &reasons {
            println!("   failure: {why} x{n}");
        }
        println!(
            "   total tris={total_tris} failed_faces={failed} tess={:?}",
            t1.elapsed()
        );
    }
}
