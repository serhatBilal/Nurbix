//! Parameter curves of STEP files measured against the edges' 3D curves:
//! `cargo run --release -p nurbix-step --example pcurve_probe -- a.stp b.stp`.

fn main() {
    for path in std::env::args().skip(1) {
        let Ok(text) = std::fs::read_to_string(&path) else {
            println!("{path}: cannot read");
            continue;
        };
        let Ok(file) = nurbix_step::part21::parse(&text) else {
            println!("{path}: cannot parse");
            continue;
        };
        let mut rd = nurbix_step::reader::Reader::new(&file);
        let c = rd.check_pcurves();
        println!(
            "{path}: {} parameter curves, {} made, farthest {:.3e}",
            c.pcurves, c.lifted, c.worst
        );
        for f in &c.failures {
            println!("  {f}");
        }
    }
}
