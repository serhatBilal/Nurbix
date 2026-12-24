//! `edge_around file.step edge` — an edge of the file's first part with its two faces, and at
//! each of its ends every edge and face that meets there: what a round has to get along with.
use nurbix_brep::{Edge, Face};
use nurbix_nurbs::Vec3;
use std::sync::Arc;

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let model = nurbix_step::read_step(&std::fs::read_to_string(&a[1]).unwrap()).unwrap();
    let part = &model.parts[0];
    let edges = part.edges();
    let k: usize = a[2].parse().unwrap();
    let has = |f: &Face, e: &Arc<Edge>| {
        let mut all = f.loops.iter().flat_map(|l| &l.coedges);
        all.any(|c| Arc::ptr_eq(&c.edge, e))
    };
    let on = |e: &Arc<Edge>| -> Vec<usize> {
        let all = 0..part.faces.len();
        all.filter(|&i| has(&part.faces[i], e)).collect()
    };
    let word = |s: String| s.split([' ', '(']).next().unwrap_or("").to_string();
    let kind = |i: &usize| {
        let f = &part.faces[*i];
        let r = match &f.surface {
            nurbix_brep::Surface::Cylinder { radius, .. } => format!(" r{radius:.3}"),
            nurbix_brep::Surface::Torus { major, minor, .. } => format!(" {major:.3}/{minor:.3}"),
            nurbix_brep::Surface::Sphere { radius, .. } => format!(" r{radius:.3}"),
            _ => String::new(),
        };
        format!("{i}:{}{r}", word(format!("{:?}", f.surface)))
    };
    let normal = |i: usize, p: Vec3| {
        let f = &part.faces[i];
        let (u, v) = f.surface.inverse(p, None);
        f.surface.normal(u, v) * if f.same_sense { 1.0 } else { -1.0 }
    };
    let turn = |e: &Arc<Edge>, p: Vec3| match on(e)[..] {
        [f, g] => {
            let (m, n) = (normal(f, p), normal(g, p));
            // (outward normals that part over the edge: it stands out)
            m.dot(n).clamp(-1.0, 1.0).acos().to_degrees()
        }
        _ => 0.0,
    };
    let length = |e: &Edge| -> f64 {
        let line = e.polyline(1e-3);
        line.windows(2).map(|w| (w[1] - w[0]).length()).sum()
    };
    let tell = |i: usize, p: Vec3| {
        let e = &edges[i];
        let faces: Vec<String> = on(e).iter().map(kind).collect();
        println!(
            "  edge {i} {} {:.4} long, {:.2} deg there, {faces:?} from {} to {}",
            word(format!("{:?}", e.curve)),
            length(e),
            turn(e, p),
            show(e.start),
            show(e.end),
        );
    };
    fn show(p: Vec3) -> String {
        format!("({:.4}, {:.4}, {:.4})", p.x, p.y, p.z)
    }
    let e = &edges[k];
    for (name, v) in [("start", e.start), ("end", e.end)] {
        println!("{name} {}", show(v));
        for (i, other) in edges.iter().enumerate() {
            let (s, t) = (other.start, other.end);
            if (s - v).length() < 1e-6 || (t - v).length() < 1e-6 {
                tell(i, v);
            }
        }
    }
}
