//! `ssi_pair a.step fa b.step fb` — the curves face `fa` of the first part of `a.step` and
//! face `fb` of the first part of `b.step` meet in (as the exact boolean traces them).
fn main() {
    let a: Vec<String> = std::env::args().collect();
    let read = |p: &str| {
        nurbix_step::read_step(&std::fs::read_to_string(p).unwrap())
            .unwrap()
            .parts
            .remove(0)
    };
    let (pa, pb) = (read(&a[1]), read(&a[3]));
    let (fa, fb) = (
        a[2].parse::<usize>().unwrap(),
        a[4].parse::<usize>().unwrap(),
    );
    let size = pa.bounds().map_or(1.0, |(l, h)| (h - l).length());
    let curves = nurbix_brep::ssi::intersect_faces(&pa.faces[fa], &pb.faces[fb], 2e-6 * size);
    println!("{} curves", curves.len());
    for c in curves {
        println!(
            "  {} points {:?} .. {:?} closed {}",
            c.points.len(),
            c.points.first(),
            c.points.last(),
            c.closed
        );
    }
}
