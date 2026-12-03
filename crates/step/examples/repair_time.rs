//! `repair_time file.step...` — per part: how long the import's orientation repair takes,
//! whether it closed already and whether it was repaired (the slowest first).
fn main() {
    for path in std::env::args().skip(1) {
        let model = nurbix_step::read_step(&std::fs::read_to_string(&path).unwrap()).unwrap();
        let mut rows: Vec<(f64, usize, usize, &'static str)> = model
            .parts
            .iter()
            .enumerate()
            .map(|(i, p)| {
                let t = std::time::Instant::now();
                let (mut m, rep) =
                    nurbix_brep::tessellate_part(p, &nurbix_brep::TessParams::for_part(p));
                let diag = p.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
                m.weld(1e-6 * diag);
                let closed = rep.failed_faces == 0 && m.is_watertight();
                let once = t.elapsed().as_secs_f64();
                let t = std::time::Instant::now();
                let r = nurbix_brep::repair::repair_orientation(p);
                eprintln!("    part {i}: one tessellation {once:.3} s, closes {closed}");
                let what = match &r {
                    Some(_) => "repaired",
                    None => "as it was",
                };
                (t.elapsed().as_secs_f64(), i, p.faces.len(), what)
            })
            .collect();
        rows.sort_by(|a, b| b.0.total_cmp(&a.0));
        let total: f64 = rows.iter().map(|r| r.0).sum();
        println!("{path}: {} parts, {total:.2} s in all", rows.len());
        for (t, i, f, w) in rows.iter().take(8) {
            println!("  part {i}: {t:.3} s, {f} faces, {w}");
        }
    }
}
