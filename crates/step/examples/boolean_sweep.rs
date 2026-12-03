//! Drill a small cylinder through several places of every part and report the outcome.
use nurbix_brep::{boolean, primitives::cylinder_part, tessellate_part, TessParams, Xform};
use nurbix_mesh::csg::BoolOp;
use nurbix_nurbs::Vec3;

fn main() {
    let path = std::env::args()
        .nth(1)
        .expect("usage: boolean_sweep file.step");
    let model = nurbix_step::read_step(&std::fs::read_to_string(&path).unwrap()).unwrap();
    let (mut ok, mut broken, mut empty, mut other) = (0, 0, 0, 0);
    for (pi, part) in model.parts.iter().enumerate() {
        let Some((lo, hi)) = part.bounds() else {
            continue;
        };
        let d = hi - lo;
        let r = 0.03 * d.length();
        for (k, (fx, fy)) in [(0.5, 0.5), (0.3, 0.4), (0.7, 0.6), (0.45, 0.2), (0.2, 0.8)]
            .iter()
            .enumerate()
        {
            // vertical drill through the whole height
            let tool = cylinder_part(r, d.z * 1.4).transformed(&Xform::translation(Vec3::new(
                lo.x + d.x * fx,
                lo.y + d.y * fy,
                lo.z - 0.2 * d.z,
            )));
            match boolean(part, &tool, BoolOp::Subtract) {
                Ok(out) => {
                    let (mut m, rep) = tessellate_part(&out, &TessParams::for_part(&out));
                    m.weld(1e-4 * d.length());
                    if rep.failed_faces == 0 && !m.is_watertight() {
                        let (m0, _) = tessellate_part(part, &TessParams::for_part(part));
                        println!("part {pi} drill {k}: result is not watertight (volume {:.2} -> {:.2}, tool {:.2})", m0.signed_volume(), tessellate_part(&out, &TessParams::for_part(&out)).0.signed_volume(), std::f64::consts::PI * r * r * d.z);
                        if std::env::var("UNMATCHED").is_ok() {
                            report_unmatched(&out, &TessParams::for_part(&out));
                            let mut uses: std::collections::HashMap<(u32, u32), i32> =
                                Default::default();
                            for t in &m.triangles {
                                for q in 0..3 {
                                    *uses.entry((t[q], t[(q + 1) % 3])).or_default() += 1;
                                }
                            }
                            let multi = uses.values().filter(|&&c| c > 1).count();
                            for (&(a, b), _) in uses.iter().filter(|(_, &c)| c > 1) {
                                println!(
                                    "   multi {:?} -> {:?}",
                                    m.vertices[a as usize], m.vertices[b as usize]
                                );
                            }
                            let open = uses
                                .keys()
                                .filter(|&&(a, b)| !uses.contains_key(&(b, a)))
                                .count();
                            println!("   welded mesh: {multi} multiply-used directed edges, {open} without partner");
                        }
                        other += 1;
                    } else if rep.failed_faces == 0 {
                        ok += 1;
                    } else {
                        other += 1;
                        println!(
                            "part {pi} drill {k}: ok but {} failed faces",
                            rep.failed_faces
                        );
                    }
                }
                Err(nurbix_brep::BoolError::BrokenBoundary) => broken += 1,
                Err(nurbix_brep::BoolError::EmptyResult) => empty += 1,
                Err(e) => {
                    other += 1;
                    println!("part {pi} drill {k}: {e}");
                }
            }
        }
    }
    println!("ok {ok}, broken boundary {broken}, empty {empty}, other {other}");
}

/// List the directed mesh edges of the per-face tessellations that have no opposite partner,
/// with the faces they belong to.
fn report_unmatched(part: &nurbix_brep::Part, params: &TessParams) {
    type Key = (i64, i64, i64);
    let q = |v: nurbix_nurbs::Vec3| {
        (
            (v.x * 1e4).round() as i64,
            (v.y * 1e4).round() as i64,
            (v.z * 1e4).round() as i64,
        )
    };
    let mut dirs: std::collections::HashMap<(Key, Key), Vec<usize>> = Default::default();
    for (fi, f) in part.faces.iter().enumerate() {
        if let Ok(fm) = nurbix_brep::try_tessellate_face(f, params) {
            for t in &fm.triangles {
                for k in 0..3 {
                    let a = q(fm.vertices[t[k] as usize]);
                    let b = q(fm.vertices[t[(k + 1) % 3] as usize]);
                    dirs.entry((a, b)).or_default().push(fi);
                }
            }
        }
    }
    let mut shown = 0;
    for ((a, b), faces) in &dirs {
        if !dirs.contains_key(&(*b, *a)) && shown < 8 {
            shown += 1;
            println!("   unmatched {a:?} -> {b:?} in faces {faces:?}");
        }
    }
    for (fi, f) in part.faces.iter().enumerate() {
        println!(
            "   loops of face {fi}: {:?}",
            nurbix_brep::diagnose_loops(f, params.deflection)
        );
        println!(
            "   face {fi}: {:?} sense {} loops {:?}",
            std::mem::discriminant(&f.surface),
            f.same_sense,
            f.loops.iter().map(|l| l.coedges.len()).collect::<Vec<_>>()
        );
    }
}
