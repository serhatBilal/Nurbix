//! `debug_part file.step part_index` — report faces whose boundary edges stay unmatched.
use nurbix_brep::{diagnose_loops, try_tessellate_face, Surface, TessParams};
use std::collections::HashMap;

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let text = std::fs::read_to_string(&a[1]).unwrap();
    let idx: usize = a[2].parse().unwrap();
    let model = nurbix_step::read_step(&text).unwrap();
    let part = &model.parts[idx];
    let p = TessParams::for_part(part);
    let tol = p.deflection * 1e-3;
    let key = |v: nurbix_nurbs::Vec3| {
        (
            (v.x / tol).round() as i64,
            (v.y / tol).round() as i64,
            (v.z / tol).round() as i64,
        )
    };
    let mut edges: HashMap<_, Vec<usize>> = HashMap::new();
    for (fi, f) in part.faces.iter().enumerate() {
        let name = match &f.surface {
            Surface::Plane(_) => "plane",
            Surface::Cylinder { .. } => "cylinder",
            Surface::Cone { .. } => "cone",
            Surface::Sphere { .. } => "sphere",
            Surface::Torus { .. } => "torus",
            Surface::Nurbs(_) => "nurbs",
            Surface::Revolution { .. } => "revolution",
            Surface::Screw { .. } => "screw",
            Surface::Mesh(_) => "mesh",
            Surface::Offset { .. } => "offset",
            Surface::Extrusion { .. } => "extrusion",
        };
        match try_tessellate_face(f, &p) {
            Err(why) => {
                println!(
                    "face {fi} ({name}) FAILED: {why} loops={} same_sense={} windings={:?}",
                    f.loops.len(),
                    f.same_sense,
                    diagnose_loops(f, p.deflection)
                );
                for l in &f.loops {
                    for ce in &l.coedges {
                        println!(
                            "    coedge fwd={} degenerate={} start={:?} end={:?} curve={}",
                            ce.forward,
                            ce.edge.is_degenerate(),
                            ce.edge.start,
                            ce.edge.end,
                            match &ce.edge.curve {
                                nurbix_brep::Curve::Line { .. } => "line",
                                nurbix_brep::Curve::Circle { .. } => "circle",
                                nurbix_brep::Curve::Ellipse { .. } => "ellipse",
                                nurbix_brep::Curve::Nurbs(_) => "nurbs",
                                nurbix_brep::Curve::Polyline(_) => "polyline",
                            }
                        );
                    }
                }
                if let Surface::Cone {
                    frame,
                    radius,
                    semi_angle,
                } = &f.surface
                {
                    println!(
                        "    cone o={:?} z={:?} r={radius} a={semi_angle}",
                        frame.o, frame.z
                    );
                }
            }
            Ok(m) => {
                for t in &m.triangles {
                    for k in 0..3 {
                        edges
                            .entry((
                                key(m.vertices[t[k] as usize]),
                                key(m.vertices[t[(k + 1) % 3] as usize]),
                            ))
                            .or_default()
                            .push(fi);
                    }
                }
            }
        }
    }
    let dup: Vec<_> = edges.iter().filter(|(_, f)| f.len() > 1).collect();
    println!("directed edges used more than once: {}", dup.len());
    for ((a, b), f) in dup.iter().take(8) {
        let c = |k: &(i64, i64, i64)| (k.0 as f64 * tol, k.1 as f64 * tol, k.2 as f64 * tol);
        println!("   faces {f:?} edge {:.2?} -> {:.2?}", c(a), c(b));
    }
    // UNMATCHED_DUMP
    let dump: Option<usize> = std::env::var("DUMP_FACE").ok().and_then(|v| v.parse().ok());
    let mut bad: HashMap<usize, usize> = HashMap::new();
    for ((x, y), faces) in &edges {
        if !edges.contains_key(&(*y, *x)) {
            if let Some(d) = dump {
                if faces.contains(&d) {
                    let c = |k: &(i64, i64, i64)| {
                        (k.0 as f64 * tol, k.1 as f64 * tol, k.2 as f64 * tol)
                    };
                    println!("   unmatched in face {d}: {:.3?} -> {:.3?}", c(x), c(y));
                }
            }
            for f in faces {
                *bad.entry(*f).or_default() += 1;
            }
        }
    }
    let mut bad: Vec<_> = bad.into_iter().collect();
    bad.sort();
    for (fi, n) in bad {
        let f = &part.faces[fi];
        println!(
            "face {fi}: {n} unmatched edges; surface={:?} loops={} same_sense={}",
            std::mem::discriminant(&f.surface),
            f.loops.len(),
            f.same_sense
        );
    }
}
