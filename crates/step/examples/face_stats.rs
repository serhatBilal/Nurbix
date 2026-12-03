//! `face_stats file.step part` — per face: triangles, vertices and area of its tessellation.
use nurbix_brep::{tessellate_face, TessParams};
fn main() {
    let a: Vec<String> = std::env::args().collect();
    let model = nurbix_step::read_step(&std::fs::read_to_string(&a[1]).unwrap()).unwrap();
    let part = &model.parts[a[2].parse::<usize>().unwrap()];
    let p = TessParams::for_part(part);
    for (i, f) in part.faces.iter().enumerate() {
        match tessellate_face(f, &p) {
            Some(m) => {
                let area: f64 = (0..m.triangles.len())
                    .map(|t| {
                        let [a, b, c] = m.triangle_vertices(t);
                        0.5 * (b - a).cross(c - a).length()
                    })
                    .sum();
                println!("{i} {} {} {area:.4}", m.triangles.len(), m.vertices.len());
            }
            None => println!("{i} failed"),
        }
    }
}
