//! `erode_switch file.step part t ax ay az bx by bz` — the element-change search between two points.
fn main() {
    let a: Vec<String> = std::env::args().collect();
    let model = nurbix_step::read_step(&std::fs::read_to_string(&a[1]).unwrap()).unwrap();
    let part = &model.parts[a[2].parse::<usize>().unwrap()];
    let f = |i: usize| a[i].parse::<f64>().unwrap();
    let p = nurbix_nurbs::Vec3::new(f(4), f(5), f(6));
    let q = nurbix_nurbs::Vec3::new(f(7), f(8), f(9));
    for l in nurbix_brep::erode::debug_switch(part, f(3), p, q) {
        println!("{l}");
    }
}
