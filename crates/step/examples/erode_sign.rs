//! `erode_sign file.step part t x y z [x y z ...]` — how the sign of the distance comes out.
fn main() {
    let a: Vec<String> = std::env::args().collect();
    let model = nurbix_step::read_step(&std::fs::read_to_string(&a[1]).unwrap()).unwrap();
    let part = &model.parts[a[2].parse::<usize>().unwrap()];
    let t: f64 = a[3].parse().unwrap();
    let pts: Vec<nurbix_nurbs::Vec3> = a[4..]
        .chunks(3)
        .map(|c| {
            let v: Vec<f64> = c.iter().map(|s| s.parse().unwrap()).collect();
            nurbix_nurbs::Vec3::new(v[0], v[1], v[2])
        })
        .collect();
    for l in nurbix_brep::erode::debug_sign(part, t, &pts) {
        println!("{l}");
    }
}
