//! Times the boolean on the faces themselves against the mesh boolean.
use nurbix_brep::boolean::boolean_mesh;
use nurbix_brep::exact::boolean_exact;
use nurbix_brep::geom::Frame;
use nurbix_brep::primitives::*;
use nurbix_brep::tess::{tessellate_part, TessParams};
use nurbix_brep::xform::Xform;
use nurbix_brep::Part;
use nurbix_mesh::csg::BoolOp;
use nurbix_nurbs::Vec3;
use std::time::Instant;

fn volume(p: &Part) -> f64 {
    let (mut m, _) = tessellate_part(p, &TessParams::for_part(p));
    m.weld(1e-7);
    m.signed_volume()
}

fn main() {
    let z = Vec3::new(0.0, 0.0, 1.0);
    let x = Vec3::new(1.0, 0.0, 0.0);
    let at = |p: Part, d: [f64; 3]| p.transformed(&Xform::translation(Vec3::new(d[0], d[1], d[2])));
    let pin = |px: f64, py: f64, r: f64| {
        cylinder_part_in(Frame::new(Vec3::new(px, py, -2.0), z, x), r, 24.0)
    };
    let cases: Vec<(&str, Part, Vec<Part>)> = vec![
        (
            "plate, one hole",
            box_part(100.0, 100.0, 20.0),
            vec![pin(50.0, 50.0, 8.0)],
        ),
        (
            "plate, 25 holes one after another",
            box_part(100.0, 100.0, 20.0),
            (0..25)
                .map(|k| {
                    pin(
                        12.0 + 19.0 * (k % 5) as f64,
                        12.0 + 19.0 * (k / 5) as f64,
                        4.0,
                    )
                })
                .collect(),
        ),
        (
            "ring less a ball",
            torus_part(40.0, 12.0),
            vec![at(sphere_part(15.0), [43.0, 6.0, 3.0])],
        ),
        (
            "plate, 9 pockets flush with its top",
            box_part(100.0, 100.0, 20.0),
            (0..9)
                .map(|k| {
                    at(
                        box_part(16.0, 16.0, 8.0),
                        [
                            12.0 + 30.0 * (k % 3) as f64,
                            12.0 + 30.0 * (k / 3) as f64,
                            12.0,
                        ],
                    )
                })
                .collect(),
        ),
        (
            "plate, a boss standing on it",
            box_part(100.0, 100.0, 20.0),
            vec![at(box_part(30.0, 30.0, 15.0), [35.0, 35.0, 20.0])],
        ),
        (
            "ball less a slanted pin",
            sphere_part(30.0),
            vec![cylinder_part_in(
                Frame::new(Vec3::new(4.0, 3.0, -50.0), Vec3::new(0.2, 0.1, 1.0), x),
                9.0,
                100.0,
            )],
        ),
    ];
    for (name, base, tools) in cases {
        let op = if name.contains("boss") {
            BoolOp::Union
        } else {
            BoolOp::Subtract
        };
        let mut out = Vec::new();
        for exact in [true, false] {
            let t = Instant::now();
            let mut part = base.clone();
            let mut ok = true;
            for tool in &tools {
                let r = if exact {
                    boolean_exact(&part, tool, op).map_err(|e| format!("{e:?}"))
                } else {
                    boolean_mesh(&part, tool, op).map_err(|e| format!("{e:?}"))
                };
                match r {
                    Ok(p) => part = p,
                    Err(e) => {
                        println!(
                            "  {name}: {} failed: {e}",
                            if exact { "faces" } else { "mesh" }
                        );
                        ok = false;
                        break;
                    }
                }
            }
            let ms = t.elapsed().as_secs_f64() * 1e3;
            let polylines = part
                .edges()
                .iter()
                .filter(|e| matches!(e.curve, nurbix_brep::Curve::Polyline(_)))
                .count();
            out.push((
                ok,
                ms,
                volume(&part),
                part.faces.len(),
                part.edges().len(),
                polylines,
            ));
        }
        println!("{name}:");
        for (label, (ok, ms, v, f, e, pl)) in ["  on the faces", "  by the mesh "].iter().zip(&out)
        {
            println!(
                "{label} ok {ok} {ms:8.1} ms  volume {v:.3}  faces {f} edges {e} (polylines {pl})"
            );
        }
    }
}
