//! `chain_probe [case] [size]` — round every tangent chain of a test solid and report the
//! result: `key` (a keyway milled into the side of a shaft), `keyboss` (a key standing on the
//! shaft instead), `keyend` (a keyway running out over the shaft's end). Their rims run over
//! the curved shaft: straight sides and the intersection curves of the round ends. `OUT=f.stl`
//! writes the last result.
use nurbix_brep::primitives::cylinder_part_in;
use nurbix_brep::{
    boolean, extrude, fillet_chain, tangent_chain, tessellate_part, Frame, Loop2, Part, Profile,
    Seg2, TessParams,
};
use nurbix_mesh::csg::BoolOp;
use nurbix_nurbs::Vec3;
use std::f64::consts::PI;

fn case(name: &str) -> Part {
    // a slot with round ends, 8 wide and 30 long between the centres of its ends
    let (r, half) = (4.0, 15.0);
    let stadium = Profile {
        outer: Loop2 {
            segs: vec![
                Seg2::Line {
                    a: [-r, -half],
                    b: [-r, half],
                },
                Seg2::Arc {
                    center: [0.0, half],
                    r,
                    a0: PI,
                    a1: 0.0,
                },
                Seg2::Line {
                    a: [r, half],
                    b: [r, -half],
                },
                Seg2::Arc {
                    center: [0.0, -half],
                    r,
                    a0: 0.0,
                    a1: -PI,
                },
            ],
        },
        holes: Vec::new(),
    };
    // drawn on the plane x = 14 (its y along z), 6 deep into a shaft of radius 20 along z
    let plane = Frame::new(
        Vec3::new(14.0, 0.0, if name == "keyend" { 55.0 } else { 30.0 }),
        Vec3::new(1.0, 0.0, 0.0),
        Vec3::new(0.0, 1.0, 0.0),
    );
    let shaft = cylinder_part_in(Frame::world(), 20.0, 60.0);
    let key = name == "keyboss";
    let tool = extrude(&stadium, &plane, if key { 10.0 } else { 20.0 }).unwrap();
    let op = if key { BoolOp::Union } else { BoolOp::Subtract };
    boolean(&shaft, &tool, op).unwrap()
}

/// A fine tessellation, so volumes compare to a fraction of a cubic millimetre.
fn fine() -> TessParams {
    TessParams {
        deflection: 2e-3,
        max_angle: 0.05,
        refine: true,
    }
}

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let name = a.get(1).map_or("key", |s| s.as_str());
    let size: f64 = a.get(2).and_then(|s| s.parse().ok()).unwrap_or(2.0);
    let part = case(name);
    let v0 = tessellate_part(&part, &fine()).0.signed_volume();
    let edges = part.edges();
    println!(
        "{name}: {} faces, {} edges, volume {v0:.3}",
        part.faces.len(),
        edges.len()
    );
    let mut seen: Vec<Vec<usize>> = Vec::new();
    for i in 0..edges.len() {
        let mut chain = tangent_chain(&part, i);
        chain.sort_unstable();
        if chain.len() < 2 || seen.contains(&chain) {
            continue;
        }
        seen.push(chain.clone());
        let t = std::time::Instant::now();
        match fillet_chain(&part, i, size, false) {
            Ok(out) => {
                let (mut m, rep) = tessellate_part(&out, &fine());
                let v = m.signed_volume();
                m.weld(1e-5);
                println!(
                    "chain {chain:?}: ok, {} faces, volume {:+.3}, watertight {}, failed faces {} ({:.0?})",
                    out.faces.len(),
                    v - v0,
                    m.is_watertight(),
                    rep.failed_faces,
                    t.elapsed()
                );
                if let Ok(path) = std::env::var("OUT") {
                    m.normals.clear();
                    std::fs::write(&path, nurbix_mesh::io::write_stl_binary(&m)).ok();
                }
            }
            Err(e) => println!("chain {chain:?}: {e} ({:.0?})", t.elapsed()),
        }
    }
}
