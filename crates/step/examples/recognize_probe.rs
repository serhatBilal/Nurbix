//! `recognize_probe file.step...` — each part tessellated, welded and made a solid again from
//! its triangles (as an STL of it would be): what its faces became and whether the solid
//! meshes closed.
use nurbix_brep::{tessellate_part, TessParams};
fn main() {
    for path in std::env::args().skip(1) {
        let Ok(text) = std::fs::read_to_string(&path) else {
            continue;
        };
        let Ok(model) = nurbix_step::read_step(&text) else {
            continue;
        };
        for (i, part) in model.parts.iter().enumerate().take(6) {
            let (mut m, rep) = tessellate_part(part, &TessParams::for_part(part));
            if rep.failed_faces > 0 {
                continue;
            }
            let size = part.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
            m.weld(1e-6 * size);
            if !m.is_watertight() {
                continue;
            }
            // the part's true volume, near enough: tessellated twenty times finer
            let fine = TessParams {
                deflection: TessParams::for_part(part).deflection / 20.0,
                ..TessParams::for_part(part)
            };
            let truth = tessellate_part(part, &fine).0.signed_volume();
            let (solid, c) =
                nurbix_brep::recognize::mesh_to_brep(&m.vertices, &m.triangles, "p", 1e-5 * size);
            let (mut m2, rep2) = tessellate_part(&solid, &TessParams::for_part(&solid));
            m2.weld(1e-6 * size);
            println!(
                "{}#{i}: planes {} cylinders {} cones {} spheres {} tori {} facets {} faces {} closed {} volume {:.4} (mesh {:.4})",
                path.rsplit('/').next().unwrap_or(""),
                c.planes,
                c.cylinders,
                c.cones,
                c.spheres,
                c.tori,
                c.facets,
                solid.faces.len(),
                rep2.failed_faces == 0 && m2.is_watertight(),
                m2.signed_volume() / truth,
                m.signed_volume() / truth
            );
        }
    }
}
