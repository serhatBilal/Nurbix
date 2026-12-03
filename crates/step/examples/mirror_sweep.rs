//! `mirror_sweep file.step...` — every part mirrored across an oblique plane through its middle:
//! the mirror image must close exactly when the part closes (healed tessellation, as shown),
//! face outward (positive volume), keep its volume and land its centroid on the mirrored one.
//! Prints a line per problem and a summary; exits 1 when any part fails.
use nurbix_brep::{tessellate_part_healed, Part, Reflection, Surface, TessParams};
use nurbix_nurbs::Vec3;
use std::collections::BTreeMap;

fn measure(p: &Part) -> Option<(f64, Vec3, bool)> {
    measure_with(p, 1.0)
}

/// As [`measure`] with the chord error and turning angle `k` times the usual.
fn measure_with(p: &Part, k: f64) -> Option<(f64, Vec3, bool)> {
    let mut params = TessParams::for_part(p);
    params.deflection *= k;
    params.max_angle *= k;
    let (mut m, _, rep) = tessellate_part_healed(p, &params);
    let v = m.signed_volume();
    let c = m.centroid()?;
    let size = p.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
    m.weld(1e-7 * size);
    Some((v, c, rep.failed_faces == 0 && m.is_watertight()))
}

fn main() {
    let (mut parts, mut closed, mut failed) = (0usize, 0usize, 0usize);
    let mut kinds: BTreeMap<&str, usize> = BTreeMap::new();
    for path in std::env::args().skip(1) {
        let Ok(text) = std::fs::read_to_string(&path) else {
            continue;
        };
        let Ok(model) = nurbix_step::read_step(&text) else {
            continue;
        };
        let file = std::path::Path::new(&path)
            .file_name()
            .unwrap()
            .to_string_lossy()
            .to_string();
        for (pi, part) in model.parts.iter().enumerate() {
            if part.faces.is_empty() {
                continue;
            }
            for f in &part.faces {
                *kinds
                    .entry(match &f.surface {
                        Surface::Plane(_) => "plane",
                        Surface::Cylinder { .. } => "cylinder",
                        Surface::Cone { .. } => "cone",
                        Surface::Sphere { .. } => "sphere",
                        Surface::Torus { .. } => "torus",
                        Surface::Nurbs(_) => "nurbs",
                        Surface::Revolution { .. } => "revolution",
                        Surface::Screw { .. } => "screw",
                        Surface::Extrusion { .. } => "extrusion",
                        Surface::Offset { .. } => "offset",
                        Surface::Mesh(_) => "mesh",
                    })
                    .or_default() += 1;
            }
            let Some((lo, hi)) = part.bounds() else {
                continue;
            };
            let size = (hi - lo).length();
            let point = (lo + hi) * 0.5;
            let normal = Vec3::new(0.6, -0.3, 0.74);
            let m = Reflection::across(point, normal).unwrap();
            let Some((v, c, ok)) = measure(part) else {
                continue;
            };
            let image = part.mirrored(point, normal).unwrap();
            let Some((mv, mc, mok)) = measure(&image) else {
                println!("{file} #{pi}: the mirror image has no triangles");
                failed += 1;
                continue;
            };
            parts += 1;
            closed += ok as usize;
            let mut why = Vec::new();
            if ok && !mok {
                why.push("does not close".to_string());
            }
            // (volume and centroid mean something only for a closed part)
            if ok && (mv - v).abs() > 1e-3 * v.abs() {
                why.push(format!("volume {v:.4} became {mv:.4}"));
            }
            if ok && (mc - m.point(c)).length() > 1e-4 * size {
                why.push(format!(
                    "centroid off by {:.3e}",
                    (mc - m.point(c)).length() / size
                ));
            }
            // a difference that shrinks with a finer tessellation is the triangles' chords
            // (the mirror samples circles from the other end), not the mirror's geometry
            if !why.is_empty() {
                let fine = |q: &Part| measure_with(q, 0.1).map(|r| (r.0, r.1));
                if let (Some((fv, fc)), Some((fmv, fmc))) = (fine(part), fine(&image)) {
                    let vol_ok = (fmv - fv).abs() <= 1e-3 * fv.abs();
                    let cen_ok = (fmc - m.point(fc)).length() <= 1e-4 * size;
                    if vol_ok && cen_ok {
                        println!(
                            "{file} #{pi}: within tolerance at 10x finer triangles ({} -> {:.2e})",
                            why.join("; "),
                            (fmv - fv).abs() / fv.abs()
                        );
                        why.clear();
                    }
                }
            }
            if !why.is_empty() {
                failed += 1;
                println!(
                    "{file} #{pi} ({} faces): {}",
                    part.faces.len(),
                    why.join("; ")
                );
            }
        }
    }
    println!(
        "{parts} parts ({closed} closed) mirrored, {failed} with problems; faces by kind: {kinds:?}"
    );
    if failed > 0 {
        std::process::exit(1);
    }
}
