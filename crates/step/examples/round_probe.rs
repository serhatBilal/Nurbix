//! `round_probe file.step edge size [chamfer] [chain]` — round or chamfer one edge of the file's
//! first part, or with `chain` the edges that run on smoothly from it too: the faces' surfaces
//! along it, and the kinds of the edges before and after.
use nurbix_brep::{Curve, Part, Surface};
use std::collections::BTreeMap;

fn kinds(p: &Part) -> BTreeMap<&'static str, usize> {
    let mut m = BTreeMap::new();
    for e in p.edges() {
        let k = match &e.curve {
            Curve::Line { .. } => "line",
            Curve::Circle { .. } => "circle",
            Curve::Ellipse { .. } => "ellipse",
            Curve::Nurbs(_) => "nurbs",
            Curve::Polyline(_) => "polyline",
        };
        *m.entry(k).or_default() += 1;
    }
    m
}

fn surface(s: &Surface) -> String {
    format!("{s:?}").chars().take(90).collect()
}

/// BOOL_DUMP=name: the operands of each boolean that goes to the mesh written as
/// name.N.a.step, name.N.b.step, with name.N.txt saying the operation and why.
fn dump(a: &Part, b: &Part, op: nurbix_mesh::csg::BoolOp, why: &str) {
    use std::sync::atomic::{AtomicUsize, Ordering};
    static N: AtomicUsize = AtomicUsize::new(0);
    let Ok(name) = std::env::var("BOOL_DUMP") else {
        return;
    };
    let n = N.fetch_add(1, Ordering::Relaxed);
    for (k, p) in [("a", a), ("b", b)] {
        let _ = std::fs::write(
            format!("{name}.{n}.{k}.step"),
            nurbix_step::write_step(std::slice::from_ref(p), k),
        );
    }
    let _ = std::fs::write(format!("{name}.{n}.txt"), format!("{op:?}: {why}\n"));
    eprintln!("wrote {name}.{n}.*");
}

fn main() {
    nurbix_brep::on_mesh_fallback(dump);
    let a: Vec<String> = std::env::args().collect();
    let p = nurbix_step::read_step(&std::fs::read_to_string(&a[1]).unwrap())
        .unwrap()
        .parts
        .remove(0);
    let (edge, size): (usize, f64) = (a[2].parse().unwrap(), a[3].parse().unwrap());
    let chamfer = a[4..].iter().any(|s| s == "chamfer");
    let chain = a[4..].iter().any(|s| s == "chain");
    for (i, f) in p.faces.iter().enumerate() {
        if f.loops
            .iter()
            .flat_map(|l| &l.coedges)
            .any(|c| std::sync::Arc::ptr_eq(&c.edge, &p.edges()[edge]))
        {
            println!("face {i}: {}", surface(&f.surface));
        }
    }
    println!("edge {edge}: {:?}", p.edges()[edge].curve);
    println!("before: {:?}", kinds(&p));
    if chain {
        println!("chain: {:?}", nurbix_brep::tangent_chain(&p, edge));
    }
    let made = match chain {
        true => nurbix_brep::fillet_chain(&p, edge, size, chamfer),
        false => nurbix_brep::fillet_edge(&p, edge, size, chamfer),
    };
    match made {
        Ok(q) => {
            println!("after:  {:?}", kinds(&q));
            // ROUND_OUT=file.step: the result written out
            if let Ok(out) = std::env::var("ROUND_OUT") {
                let _ = std::fs::write(out, nurbix_step::write_step(&[q], "rounded"));
            }
        }
        Err(e) => println!("failed: {e:?}"),
    }
}
