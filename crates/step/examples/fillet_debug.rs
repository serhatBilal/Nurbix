//! fillet_debug file.step part edge size: fillet one edge and list open mesh edges.
use nurbix_brep::{fillet_edge, tessellate_part, TessParams};

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let model = nurbix_step::read_step(&std::fs::read_to_string(&a[1]).unwrap()).unwrap();
    let part = &model.parts[a[2].parse::<usize>().unwrap()];
    let edge: usize = a[3].parse().unwrap();
    let size: f64 = a[4].parse().unwrap();
    let out = fillet_edge(part, edge, size, false).unwrap();
    let params = TessParams::for_part(&out);
    let (mut m, rep) = tessellate_part(&out, &params);
    println!("failed faces {}", rep.failed_faces);
    m.weld(1e-6);
    let mut uses: std::collections::HashMap<(u32, u32), i32> = Default::default();
    for t in &m.triangles {
        for k in 0..3 {
            *uses.entry((t[k], t[(k + 1) % 3])).or_default() += 1;
        }
    }
    let bad: Vec<_> = uses
        .iter()
        .filter(|(&(x, y), &c)| c != 1 || uses.get(&(y, x)) != Some(&1))
        .collect();
    println!("open directed edges: {}", bad.len());
    for (&(x, y), c) in bad.iter().take(10) {
        println!(
            "  {:?} -> {:?} x{c}",
            m.vertices[x as usize], m.vertices[y as usize]
        );
    }
    for (i, f) in out.faces.iter().enumerate() {
        match tessellate_face_report(f, &params) {
            Ok(n) => println!("face {i}: {n} tris"),
            Err(e) => println!("face {i}: ERROR {e}"),
        }
    }
}

fn tessellate_face_report(f: &nurbix_brep::Face, p: &TessParams) -> Result<usize, &'static str> {
    nurbix_brep::try_tessellate_face(f, p).map(|m| m.triangles.len())
}
