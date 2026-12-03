//! Dump faces and edges of one part: part_dump file.step part_index
use nurbix_brep::{Curve, Surface};

fn main() {
    let path = std::env::args().nth(1).expect("file");
    let idx: usize = std::env::args()
        .nth(2)
        .and_then(|s| s.parse().ok())
        .unwrap_or(0);
    let model = nurbix_step::read_step(&std::fs::read_to_string(path).unwrap()).unwrap();
    let part = &model.parts[idx];
    println!("part {idx}: {} faces", part.faces.len());
    for (i, f) in part.faces.iter().enumerate() {
        let d = match &f.surface {
            Surface::Plane(fr) => format!("plane o={:?} z={:?}", fr.o, fr.z),
            Surface::Cylinder { frame, radius } => {
                format!("cyl o={:?} z={:?} r={radius}", frame.o, frame.z)
            }
            Surface::Cone {
                frame,
                radius,
                semi_angle,
            } => format!(
                "cone o={:?} z={:?} r={radius} a={semi_angle}",
                frame.o, frame.z
            ),
            Surface::Sphere { frame, radius } => format!("sphere o={:?} r={radius}", frame.o),
            _ => "other".into(),
        };
        println!(
            "face {i} sense {} loops {:?}: {d}",
            f.same_sense,
            f.loops.iter().map(|l| l.coedges.len()).collect::<Vec<_>>()
        );
    }
    for (i, e) in part.edges().iter().enumerate() {
        let k = match &e.curve {
            Curve::Line { .. } => "line".to_string(),
            Curve::Circle { frame, radius } => {
                format!("circle o={:?} z={:?} r={radius}", frame.o, frame.z)
            }
            _ => "other".into(),
        };
        println!("edge {i}: {k} {:?} -> {:?}", e.start, e.end);
    }
}
