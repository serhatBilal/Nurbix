//! `repair_trace file.step part` — each step of the orientation repair: faces turned, closure.
use nurbix_brep::repair::{orient_consistently, orient_faces, repair_orientation};
use nurbix_brep::{tessellate_part, Part, TessParams};
fn closes(p: &Part) -> bool {
    let (mut m, rep) = tessellate_part(p, &TessParams::for_part(p));
    let d = p.bounds().map_or(1.0, |(a, b)| (b - a).length());
    m.weld(1e-6 * d);
    rep.failed_faces == 0 && m.is_watertight()
}
fn senses(a: &Part, b: &Part) -> Vec<usize> {
    a.faces
        .iter()
        .zip(&b.faces)
        .enumerate()
        .filter(|(_, (x, y))| x.same_sense != y.same_sense)
        .map(|(i, _)| i)
        .collect()
}
fn main() {
    let a: Vec<String> = std::env::args().collect();
    let model = nurbix_step::read_step(&std::fs::read_to_string(&a[1]).unwrap()).unwrap();
    let part = &model.parts[a[2].parse::<usize>().unwrap()];
    let (o1, _) = orient_faces(part);
    println!(
        "orient_faces turned {:?}, closes {}",
        senses(part, &o1),
        closes(&o1)
    );
    let (o2, _) = orient_consistently(&o1);
    println!(
        "consistently: turned (vs input) {:?}, closes {}",
        senses(part, &o2),
        closes(&o2)
    );
    match repair_orientation(part) {
        Some((p, n)) => println!(
            "repair: {n} turned {:?}, closes {}",
            senses(part, &p),
            closes(&p)
        ),
        None => println!("repair: none"),
    }
}
