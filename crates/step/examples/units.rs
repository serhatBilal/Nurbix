fn main() {
    for path in std::env::args().skip(1) {
        let text = std::fs::read_to_string(&path).unwrap();
        let file = nurbix_step::part21::parse(&text).unwrap();
        let r = nurbix_step::reader::Reader::new(&file);
        let (l, a) = r.units();
        println!("{path}: length = {l} mm/unit, angle = {a} rad/unit");
    }
}
