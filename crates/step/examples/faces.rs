use nurbix_brep::Surface;
fn main() {
    let a: Vec<String> = std::env::args().collect();
    let model = nurbix_step::read_step(&std::fs::read_to_string(&a[1]).unwrap()).unwrap();
    let part = &model.parts[a[2].parse::<usize>().unwrap()];
    let only: Option<usize> = a.get(3).and_then(|x| x.parse().ok());
    for (i, f) in part.faces.iter().enumerate() {
        if only.is_some_and(|o| o != i) {
            continue;
        }
        if only.is_some() {
            // dump_face
            for (li, l) in f.loops.iter().enumerate() {
                for ce in &l.coedges {
                    println!(
                        "  loop {li} coedge fwd={} {:?} -> {:?} deg={}",
                        ce.forward,
                        ce.edge.start,
                        ce.edge.end,
                        ce.edge.is_degenerate()
                    );
                }
            }
        }
        let d = match &f.surface {
            Surface::Plane(fr) => format!("plane n={:?}", fr.z),
            Surface::Cylinder { radius, frame } => {
                format!("cylinder r={radius} axis={:?}", frame.z)
            }
            Surface::Cone {
                radius, semi_angle, ..
            } => format!("cone r={radius} a={semi_angle}"),
            Surface::Sphere { .. } => "sphere".into(),
            Surface::Torus { .. } => "torus".into(),
            Surface::Revolution { .. } => "revolution".into(),
            Surface::Screw { .. } => "screw".into(),
            Surface::Mesh(_) => "mesh".into(),
            Surface::Offset { .. } => "offset".into(),
            Surface::Extrusion { .. } => "extrusion".into(),
            Surface::Nurbs(n) => format!(
                "nurbs deg={:?} dom_u={:?} dom_v={:?} ctrl={}",
                n.degrees(),
                n.domain_u(),
                n.domain_v(),
                n.control_points().len()
            ),
        };
        if let Surface::Nurbs(n) = &f.surface {
            let ((u0, u1), (v0, v1)) = (n.domain_u(), n.domain_v());
            for (fu, fv) in [(0.5, 0.25), (0.5, 0.75)] {
                let (u, v) = (u0 + (u1 - u0) * fu, v0 + (v1 - v0) * fv);
                println!(
                    "    uv=({fu},{fv}) p={:?} n={:?}",
                    n.point_at(u, v),
                    n.normal_at(u, v)
                );
            }
        }
        println!(
            "face {i}: same_sense={} loops={} {d}",
            f.same_sense,
            f.loops.len()
        );
    }
}

#[allow(dead_code)]
fn unused() {}
