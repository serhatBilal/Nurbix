//! `erode_debug file.step part t cx cz r y` — labels of points around a circle (axis y), or
//! `erode_debug file.step part t pts x y z [x y z ...]` — labels of the given points.
fn main() {
    let a: Vec<String> = std::env::args().collect();
    let model = nurbix_step::read_step(&std::fs::read_to_string(&a[1]).unwrap()).unwrap();
    let part = &model.parts[a[2].parse::<usize>().unwrap()];
    let f = |i: usize| a[i].parse::<f64>().unwrap();
    let t = f(3);
    let pts: Vec<nurbix_nurbs::Vec3> = if a[4] == "pts" {
        a[5..]
            .chunks(3)
            .map(|c| {
                let v: Vec<f64> = c.iter().map(|s| s.parse().unwrap()).collect();
                nurbix_nurbs::Vec3::new(v[0], v[1], v[2])
            })
            .collect()
    } else {
        let (cx, cz, r, y) = (f(4), f(5), f(6), f(7));
        (0..24)
            .map(|k| {
                let ang = k as f64 * std::f64::consts::TAU / 24.0;
                nurbix_nurbs::Vec3::new(cx + r * ang.cos(), y, cz + r * ang.sin())
            })
            .collect()
    };
    for l in nurbix_brep::erode::debug_labels(part, t, &pts) {
        println!("{l}");
    }
}
