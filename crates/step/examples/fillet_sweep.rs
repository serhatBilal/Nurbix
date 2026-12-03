//! Fillet every eligible edge of every part (one at a time) and report failures.
use nurbix_brep::{fillet_edge, tessellate_part, Curve, Surface, TessParams};
use std::time::Instant;

fn main() {
    let path = std::env::args()
        .nth(1)
        .expect("usage: fillet_sweep file.step [size] [max-per-part]");
    let size: f64 = std::env::args()
        .nth(2)
        .and_then(|s| s.parse().ok())
        .unwrap_or(0.4);
    let cap: usize = std::env::args()
        .nth(3)
        .and_then(|s| s.parse().ok())
        .unwrap_or(40);
    let model =
        nurbix_step::read_step(&std::fs::read_to_string(&path).expect("read")).expect("parse");
    let (mut ok, mut fail, mut leaky, mut skipped) = (0, 0, 0, 0);
    let mut reasons: std::collections::BTreeMap<String, usize> = Default::default();
    let t0 = Instant::now();
    for (pi, part) in model.parts.iter().enumerate() {
        let (m0, _) = tessellate_part(part, &TessParams::for_part(part));
        let v0 = m0.signed_volume();
        let mut tried = 0;
        for (i, e) in part.edges().iter().enumerate() {
            if tried >= cap {
                break;
            }
            let circle = matches!(e.curve, Curve::Circle { .. });
            let line = matches!(e.curve, Curve::Line { .. });
            let nurbs = matches!(e.curve, Curve::Nurbs(_));
            if !(circle || line || nurbs) {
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
            if uses.len() != 2 {
                skipped += 1;
                continue;
            }
            tried += 1;
            let kinds: Vec<_> = uses
                .iter()
                .map(|&f| match &part.faces[f].surface {
                    Surface::Plane(_) => "plane",
                    Surface::Cylinder { .. } => "cyl",
                    Surface::Cone { .. } => "cone",
                    Surface::Sphere { .. } => "sphere",
                    Surface::Torus { .. } => "torus",
                    _ => "free",
                })
                .collect();
            // the largest angle between the two faces' normals along the edge: a smooth edge
            // (faces tangent all along) has no corner to round, and refusing it is right
            let bend = e
                .polyline(1e-3 * (m0.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length())))
                .iter()
                .map(|&q| {
                    let n: Vec<_> = uses
                        .iter()
                        .map(|&f| {
                            let face = &part.faces[f];
                            let (u, v) = face.surface.inverse(q, None);
                            face.surface.normal(u, v) * if face.same_sense { 1.0 } else { -1.0 }
                        })
                        .collect();
                    n[0].dot(n[1]).clamp(-1.0, 1.0).acos()
                })
                .fold(0.0, f64::max);
            let smooth = bend < 1f64.to_radians();
            match fillet_edge(part, i, size, false) {
                Ok(out) => {
                    let (mut m, rep) = tessellate_part(&out, &TessParams::for_part(&out));
                    let v = m.signed_volume();
                    m.weld(1e-6);
                    if rep.failed_faces > 0
                        || !m.is_watertight()
                        || (v - v0).abs() > 0.05 * v0.abs()
                    {
                        leaky += 1;
                        println!("part {pi} edge {i} ({} {:?}): LEAKY failed={} watertight={} dv={:+.3}%", if circle { "circle" } else if line { "line" } else { "nurbs" }, kinds, rep.failed_faces, m.is_watertight(), 100.0 * (v - v0) / v0);
                    } else {
                        ok += 1;
                    }
                }
                Err(err) => {
                    fail += 1;
                    if std::env::var_os("VERBOSE").is_some() && !smooth {
                        println!(
                            "part {pi} edge {i} {kinds:?} bend {:.1}°: {err}",
                            bend.to_degrees()
                        );
                    }
                    *reasons
                        .entry(format!(
                            "{}{} {:?}: {err}",
                            if smooth { "smooth " } else { "" },
                            if circle {
                                "circle"
                            } else if line {
                                "line"
                            } else {
                                "nurbs"
                            },
                            kinds
                        ))
                        .or_default() += 1;
                }
            }
        }
    }
    for (r, n) in &reasons {
        println!("  {n:>4} × {r}");
    }
    println!(
        "ok {ok}, refused/failed {fail}, leaky {leaky}, skipped(non 2-face) {skipped} in {:.1?}",
        t0.elapsed()
    );
}
