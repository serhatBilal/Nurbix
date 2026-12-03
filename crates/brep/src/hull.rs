//! Small convex-hull helper: a polyhedron with planar polygon faces from a point set.

use crate::geom::{Curve, Frame, Surface};
use crate::topo::{CoEdge, Edge, Face, Loop, Part};
use nurbix_nurbs::Vec3;
use std::collections::HashMap;
use std::sync::Arc;

/// Convex polyhedron with planar polygon faces spanned by `points` (brute-force hull; the
/// point sets here have at most a dozen entries).
pub fn hull_part(points: &[Vec3], name: &str) -> Option<Part> {
    let mut pts: Vec<Vec3> = Vec::new();
    for p in points {
        if !pts.iter().any(|q| (*q - *p).length() < 1e-9) {
            pts.push(*p);
        }
    }
    let scale = pts.iter().map(|p| p.length()).fold(1.0_f64, f64::max);
    let eps = 1e-9 * scale;
    let mut planes: Vec<(Vec3, f64, Vec<usize>)> = Vec::new();
    for i in 0..pts.len() {
        for j in i + 1..pts.len() {
            for k in j + 1..pts.len() {
                let n = (pts[j] - pts[i]).cross(pts[k] - pts[i]);
                if n.length() < 1e-12 * scale * scale {
                    continue;
                }
                let n = n * (1.0 / n.length());
                let off = n.dot(pts[i]);
                let side: Vec<f64> = pts.iter().map(|p| n.dot(*p) - off).collect();
                let (above, below) = (
                    side.iter().any(|d| *d > eps),
                    side.iter().any(|d| *d < -eps),
                );
                if above && below {
                    continue;
                }
                let (n, off) = if above { (n * -1.0, -off) } else { (n, off) };
                if planes
                    .iter()
                    .any(|(m, o, _)| m.dot(n) > 1.0 - 1e-9 && (o - off).abs() < eps)
                {
                    continue;
                }
                let on: Vec<usize> = (0..pts.len()).filter(|&t| side[t].abs() <= eps).collect();
                planes.push((n, off, on));
            }
        }
    }
    if planes.len() < 4 {
        return None;
    }
    let mut edges: HashMap<(usize, usize), Arc<Edge>> = HashMap::new();
    let mut faces = Vec::new();
    for (n, _, on) in planes {
        let c = on.iter().fold(Vec3::ZERO, |a, &t| a + pts[t]) * (1.0 / on.len() as f64);
        let frame = Frame::new(c, n, pts[on[0]] - c);
        let mut ring = on.clone();
        ring.sort_by(|&a, &b| {
            let ang = |t: usize| {
                let l = frame.local(pts[t]);
                l.y.atan2(l.x)
            };
            ang(a).total_cmp(&ang(b))
        });
        let mut coedges = Vec::new();
        for w in 0..ring.len() {
            let (i, j) = (ring[w], ring[(w + 1) % ring.len()]);
            let (lo, hi) = (i.min(j), i.max(j));
            let e = edges
                .entry((lo, hi))
                .or_insert_with(|| {
                    let (a, b) = (pts[lo], pts[hi]);
                    Arc::new(Edge::new(Curve::Line { o: a, dir: b - a }, a, b, true))
                })
                .clone();
            coedges.push(CoEdge {
                edge: e,
                forward: i < j,
            });
        }
        faces.push(Face {
            surface: Surface::Plane(frame),
            same_sense: true,
            loops: vec![Loop { coedges }],
        });
    }
    Some(Part {
        name: name.into(),
        faces,
        ..Default::default()
    })
}
