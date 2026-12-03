//! `edge_info file.step part edge...` — the faces and end points of B-Rep edges (by the index
//! of `Part::edges`); `edge_info file.step part faces A B` — the edges two faces share, with the
//! angle between their normals along each.
use nurbix_nurbs::Vec3;
use std::sync::Arc;

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let model = nurbix_step::read_step(&std::fs::read_to_string(&a[1]).unwrap()).unwrap();
    let part = &model.parts[a[2].parse::<usize>().unwrap()];
    let edges = part.edges();
    let faces_of = |edge: &Arc<nurbix_brep::Edge>| -> Vec<usize> {
        part.faces
            .iter()
            .enumerate()
            .filter(|(_, f)| {
                f.loops
                    .iter()
                    .any(|l| l.coedges.iter().any(|c| Arc::ptr_eq(&c.edge, edge)))
            })
            .map(|(i, _)| i)
            .collect()
    };
    if a[3] == "faces" {
        let (fa, fb): (usize, usize) = (a[4].parse().unwrap(), a[5].parse().unwrap());
        let normal = |f: usize, p: Vec3| {
            let face = &part.faces[f];
            let (u, v) = face.surface.inverse(p, None);
            face.surface.normal(u, v) * if face.same_sense { 1.0 } else { -1.0 }
        };
        for (i, e) in edges.iter().enumerate() {
            let fs = faces_of(e);
            if fs.contains(&fa) && fs.contains(&fb) {
                let line = e.polyline(0.01);
                let angles: Vec<f64> = [0, line.len() / 2, line.len() - 1]
                    .iter()
                    .map(|&k| {
                        normal(fa, line[k])
                            .dot(normal(fb, line[k]))
                            .clamp(-1.0, 1.0)
                            .acos()
                            .to_degrees()
                    })
                    .collect();
                println!(
                    "edge {i}: {:.3?} -> {:.3?}, normal angles {angles:.2?}",
                    e.start, e.end
                );
            }
        }
        return;
    }
    for e in a[3..].iter().filter_map(|s| s.parse::<usize>().ok()) {
        let edge = &edges[e];
        let line = edge.polyline(0.01);
        println!(
            "edge {e}: faces {:?}, {:.3?} -> {:.3?}, {} points, mid {:.3?}",
            faces_of(edge),
            edge.start,
            edge.end,
            line.len(),
            line[line.len() / 2]
        );
    }
}
