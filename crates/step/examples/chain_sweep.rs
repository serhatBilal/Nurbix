//! Round every tangent chain (of two edges or more) of every part, one at a time, and report.
use nurbix_brep::{fillet_chain, tangent_chain, tessellate_part, TessParams};
use std::time::Instant;

/// The largest angle between the two faces' normals along edge `i` (0 for a smooth edge).
fn bend(part: &nurbix_brep::Part, i: usize) -> f64 {
    let edges = part.edges();
    let e = &edges[i];
    let uses: Vec<usize> = part
        .faces
        .iter()
        .enumerate()
        .filter(|(_, f)| {
            f.loops
                .iter()
                .any(|l| l.coedges.iter().any(|c| std::sync::Arc::ptr_eq(&c.edge, e)))
        })
        .map(|(k, _)| k)
        .collect();
    if uses.len() != 2 {
        return 0.0;
    }
    let diag = part.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
    e.polyline(1e-3 * diag)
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
        .fold(0.0, f64::max)
}

fn main() {
    let path = std::env::args()
        .nth(1)
        .expect("usage: chain_sweep file.step [size] [max-per-part]");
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
    let (mut ok, mut fail, mut leaky, mut single) = (0, 0, 0, 0);
    let mut reasons: std::collections::BTreeMap<String, usize> = Default::default();
    let t0 = Instant::now();
    for (pi, part) in model.parts.iter().enumerate() {
        let (m0, _) = tessellate_part(part, &TessParams::for_part(part));
        let v0 = m0.signed_volume();
        let mut seen: Vec<Vec<usize>> = Vec::new();
        for i in 0..part.edges().len() {
            if seen.len() >= cap {
                break;
            }
            let mut chain = tangent_chain(part, i);
            if chain.len() < 2 {
                continue;
            }
            chain.sort_unstable();
            if seen.contains(&chain) {
                continue;
            }
            seen.push(chain.clone());
            // a chain of smooth edges (faces tangent all along) has nothing to round
            if bend(part, i) < 1f64.to_radians() {
                single += 1;
                continue;
            }
            let t = Instant::now();
            match fillet_chain(part, i, size, false) {
                Ok(out) => {
                    let (mut m, rep) = tessellate_part(&out, &TessParams::for_part(&out));
                    let v = m.signed_volume();
                    m.weld(1e-5);
                    if rep.failed_faces == 0 && m.is_watertight() && v > 0.0 {
                        ok += 1;
                        println!(
                            "part {pi} chain of {} at edge {i}: ok, {} faces, dV {:+.4} ({:.0} ms)",
                            chain.len(),
                            out.faces.len() as i64 - part.faces.len() as i64,
                            v - v0,
                            t.elapsed().as_secs_f64() * 1e3
                        );
                    } else {
                        leaky += 1;
                        println!(
                            "part {pi} chain of {} at edge {i}: LEAKY ({} failed faces)",
                            chain.len(),
                            rep.failed_faces
                        );
                    }
                }
                Err(e) => {
                    fail += 1;
                    *reasons.entry(e.to_string()).or_default() += 1;
                    println!("part {pi} chain of {} at edge {i}: {e}", chain.len());
                }
            }
        }
    }
    for (r, n) in &reasons {
        println!("{n:6} × {r}");
    }
    println!(
        "ok {ok}, refused/failed {fail}, leaky {leaky}, smooth (nothing to round) {single} in {:.1?}",
        t0.elapsed()
    );
}
