//! `asm_info file.step` — the assembly instances a STEP file reads as: path, part, placement.
fn main() {
    let path = std::env::args().nth(1).expect("usage: asm_info file.step");
    let model =
        nurbix_step::read_step(&std::fs::read_to_string(&path).expect("read")).expect("parse");
    println!(
        "{} parts, {} instances",
        model.parts.len(),
        model.instances.len()
    );
    for (i, p) in model.parts.iter().enumerate() {
        println!("part {i}: {} ({} faces)", p.name, p.faces.len());
    }
    for inst in &model.instances {
        println!(
            "instance '{}' -> part {} at {:.3?}",
            inst.name, inst.part, inst.xform.t
        );
    }
}
