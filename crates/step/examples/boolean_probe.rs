//! Probe: subtract a small box that pokes through the middle of every part's bounding box.
use nurbix_brep::{boolean, primitives::box_part, Xform};
use nurbix_mesh::csg::BoolOp;
use nurbix_nurbs::Vec3;
use std::time::Instant;

fn main() {
    let path = std::env::args()
        .nth(1)
        .expect("usage: boolean_probe file.step");
    let model = nurbix_step::read_step(&std::fs::read_to_string(path).unwrap()).unwrap();
    for part in &model.parts {
        let Some((lo, hi)) = part.bounds() else {
            continue;
        };
        let d = hi - lo;
        let size = d.length() * 0.05;
        let mid = (lo + hi) * 0.5;
        let tool = box_part(size, size, size * 3.0).transformed(&Xform::translation(
            mid - Vec3::new(size / 2.0, size / 2.0, size * 1.5),
        ));
        let t = Instant::now();
        let r = boolean(part, &tool, BoolOp::Subtract);
        println!(
            "{:>24} faces {:>4}: {:?} in {:.0?}",
            part.name.chars().take(24).collect::<String>(),
            part.faces.len(),
            r.map(|p| p.faces.len()),
            t.elapsed()
        );
    }
}
