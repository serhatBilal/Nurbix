//! `pair_probe a.step b.step [union|subtract|intersect]` — the boolean of the first parts of two
//! files, how it was made and whether it closes (NURBIX_EXACT_DEBUG for the exact path's reasons).
use nurbix_mesh::csg::BoolOp;

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let read = |p: &str| {
        nurbix_step::read_step(&std::fs::read_to_string(p).unwrap())
            .unwrap()
            .parts
            .remove(0)
    };
    let (a, b) = (read(&args[0]), read(&args[1]));
    let op = match args.get(2).map(|s| s.as_str()) {
        Some("union") => BoolOp::Union,
        Some("intersect") => BoolOp::Intersect,
        _ => BoolOp::Subtract,
    };
    // PAIR_SSI=1: the curves each pair of faces meets in, with their ends
    if std::env::var_os("PAIR_SSI").is_some() {
        let size = a.bounds().map_or(1.0, |(l, h)| (h - l).length());
        for c in nurbix_brep::ssi::intersect_parts(&a, &b, 1e-5 * size) {
            let pts = &c.curve.points;
            println!(
                "faces {:?}: {} points, {:?} .. {:?}",
                c.faces,
                pts.len(),
                pts.first(),
                pts.last()
            );
        }
    }
    let t = std::time::Instant::now();
    match nurbix_brep::boolean(&a, &b, op) {
        Ok(r) => {
            let (mut m, rep) =
                nurbix_brep::tessellate_part(&r, &nurbix_brep::TessParams::for_part(&r));
            m.weld(r.bounds().map_or(1.0, |(l, h)| (h - l).length()) * 1e-7);
            println!(
                "{} faces, closed {}, volume {:.4}, {:.0} ms",
                r.faces.len(),
                rep.failed_faces == 0 && m.is_watertight(),
                m.signed_volume(),
                t.elapsed().as_secs_f64() * 1e3
            );
        }
        Err(e) => println!("failed: {e:?}"),
    }
    // PAIR_FINE=1: the result tessellated finely too (as the tests measure volumes), with the
    // faces that fail and the open edges
    if std::env::var_os("PAIR_FINE").is_some() {
        if let Ok(r) = nurbix_brep::exact::boolean_exact(&a, &b, op) {
            // PAIR_OUT=file.step: the exact result written out
            if let Ok(out) = std::env::var("PAIR_OUT") {
                let _ = std::fs::write(
                    out,
                    nurbix_step::write_step(std::slice::from_ref(&r), "result"),
                );
            }
            let size = r.bounds().map_or(1.0, |(l, h)| (h - l).length());
            let params = nurbix_brep::TessParams {
                deflection: size * 2e-5,
                max_angle: 0.05,
                refine: true,
            };
            let (mut m, rep) = nurbix_brep::tessellate_part(&r, &params);
            m.weld(size * 1e-7);
            println!(
                "fine: failed faces {:?}, watertight {}, volume {:.4}",
                rep.failures,
                m.is_watertight(),
                m.signed_volume()
            );
            // the open edges (used by one triangle) and each face's own volume share
            let mut uses: std::collections::HashMap<(u32, u32), i32> = Default::default();
            for t in &m.triangles {
                for k in 0..3 {
                    let (x, y) = (t[k], t[(k + 1) % 3]);
                    *uses.entry((x.min(y), x.max(y))).or_default() += 1;
                }
            }
            for ((x, y), n) in uses.iter().filter(|(_, n)| **n != 2).take(12) {
                println!(
                    "  open {:?} - {:?} ({n})",
                    m.vertices[*x as usize], m.vertices[*y as usize]
                );
            }
            for (fi, f) in r.faces.iter().enumerate() {
                let one = nurbix_brep::Part {
                    faces: vec![f.clone()],
                    ..Default::default()
                };
                let (fm, _) = nurbix_brep::tessellate_part(&one, &params);
                let (cm, _) =
                    nurbix_brep::tessellate_part(&one, &nurbix_brep::TessParams::for_part(&r));
                let area = |mm: &nurbix_mesh::TriMesh| -> f64 {
                    (0..mm.triangles.len())
                        .map(|t| {
                            let [a, b, c] = mm.triangle_vertices(t);
                            0.5 * (b - a).cross(c - a).length()
                        })
                        .sum()
                };
                let (af, ac) = (area(&fm), area(&cm));
                if (af - ac).abs() > 1e-3 * ac.max(1e-9) {
                    println!("  face {fi}: area fine {af:.4} coarse {ac:.4}");
                }
            }
        }
    }
}
