//! Shell every part (closed, small wall) and report the outcome: how many of the result's faces
//! are triangles, and whether its walls were found to be off somewhere.
use nurbix_brep::{shell_body, shell_erode, tessellate_part, TessParams};

fn main() {
    let path = std::env::args()
        .nth(1)
        .expect("usage: shell_sweep file.step [fraction]");
    let frac: f64 = std::env::args()
        .nth(2)
        .and_then(|s| s.parse().ok())
        .unwrap_or(0.01);
    let model = nurbix_step::read_step(&std::fs::read_to_string(&path).unwrap()).unwrap();
    let (mut ok, mut err) = (0, 0);
    for (i, part) in model.parts.iter().enumerate() {
        let Some((lo, hi)) = part.bounds() else {
            continue;
        };
        let t = frac * (hi - lo).length();
        let t0 = std::time::Instant::now();
        let res = if std::env::var_os("ERODE").is_some() {
            shell_erode(part, t, &[])
        } else {
            shell_body(part, t, &[])
        };
        match res {
            Ok(out) => {
                let (m0, _) = tessellate_part(part, &TessParams::for_part(part));
                let (mut m1, rep) = tessellate_part(&out, &TessParams::for_part(&out));
                let v1 = m1.signed_volume();
                m1.weld(1e-5);
                let wt = m1.is_watertight();
                let mesh =
                    |f: &&nurbix_brep::Face| matches!(f.surface, nurbix_brep::Surface::Mesh(_));
                println!(
                    "part {i} ({} faces): ok, mesh {} off {}, volume {:.1} → {:.1}, failed faces {} watertight {wt} in {:.0?}",
                    part.faces.len(),
                    out.faces.iter().filter(mesh).count(),
                    nurbix_brep::shell_is_uneven(part, t, &[]),
                    m0.signed_volume(),
                    v1,
                    rep.failed_faces,
                    t0.elapsed()
                );
                ok += 1;
            }
            Err(e) => {
                println!("part {i} ({} faces): {e}", part.faces.len());
                err += 1;
            }
        }
    }
    println!("ok {ok}, refused {err}");
}
