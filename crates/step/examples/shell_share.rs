//! `shell_share file.step part thickness` — shell the part and report how much of the result's
//! area lies on exact faces (not triangles), the time, and whether it closes.
use nurbix_brep::{shell_body, tessellate_face, Surface, TessParams};
fn main() {
    let a: Vec<String> = std::env::args().collect();
    let model = nurbix_step::read_step(&std::fs::read_to_string(&a[1]).unwrap()).unwrap();
    let part = &model.parts[a[2].parse::<usize>().unwrap()];
    let t: f64 = a[3].parse().unwrap();
    let t0 = std::time::Instant::now();
    let s = shell_body(part, t, &[]).unwrap();
    let el = t0.elapsed();
    let p = TessParams::for_part(&s);
    let area = |f: &nurbix_brep::topo::Face| {
        tessellate_face(f, &p).map_or(0.0, |m| {
            (0..m.triangles.len())
                .map(|i| {
                    let [a, b, c] = m.triangle_vertices(i);
                    0.5 * (b - a).cross(c - a).length()
                })
                .sum::<f64>()
        })
    };
    let (mut exact, mut tri) = (0.0, 0.0);
    for f in &s.faces {
        if matches!(f.surface, Surface::Mesh(_)) {
            tri += area(f)
        } else {
            exact += area(f)
        }
    }
    // (as shown and written out: the faces mended where they meet)
    let (m0, _, _) = nurbix_brep::tessellate_part_healed(&s, &p);
    let d = s.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
    let closes_at = [1e-7, 1e-6, 1e-5]
        .iter()
        .find(|k| {
            let mut w = m0.clone();
            w.weld(**k * d);
            w.is_watertight()
        })
        .copied();
    eprintln!("closes at weld {closes_at:?}·size");
    let mut m = m0;
    m.weld(1e-7 * d);
    let cavity_exact = exact - part.faces.iter().map(area).sum::<f64>();
    println!("{} faces; exact area {exact:.1}, triangles {tri:.1}; cavity exact share {:.1} %; closed {}; {el:.1?}", s.faces.len(), 100.0 * cavity_exact / (cavity_exact + tri).max(1e-9), m.is_watertight());
}
