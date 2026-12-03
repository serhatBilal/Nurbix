//! `section_dump file.step part axis offset` — outline loops of a planar section as text
//! (one loop per line: x0 y0 x1 y1 ... in the plane's two other coordinates).
use nurbix_brep::{tessellate_part, TessParams};
use nurbix_nurbs::Vec3;

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let model = nurbix_step::read_step(&std::fs::read_to_string(&a[1]).unwrap()).unwrap();
    let part = &model.parts[a[2].parse::<usize>().unwrap()];
    let axis: usize = a[3].parse().unwrap();
    let off: f64 = a[4].parse().unwrap();
    let p = TessParams::for_part(part);
    let (m, _) = tessellate_part(
        part,
        &TessParams {
            deflection: p.deflection * 0.2,
            ..p
        },
    );
    let mut n = Vec3::ZERO;
    match axis {
        0 => n.x = 1.0,
        1 => n.y = 1.0,
        _ => n.z = 1.0,
    }
    let (u, v) = match axis {
        0 => (1, 2),
        1 => (0, 2),
        _ => (0, 1),
    };
    for l in m.section_loops(n, off, |p| p) {
        let c = |p: Vec3, k: usize| [p.x, p.y, p.z][k];
        let s: Vec<String> = l
            .iter()
            .map(|p| format!("{:.4} {:.4}", c(*p, u), c(*p, v)))
            .collect();
        println!("{}", s.join(" "));
    }
}
