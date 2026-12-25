//! The solid a flat face sweeps when it is moved along its normal, whatever its outline.

use crate::boolean::boolean;
use crate::geom::{Curve, Frame, Surface};
use crate::recognize::form::Form;
use crate::topo::{CoEdge, Edge, Face, Loop, Part};
use crate::xform::Xform;
use nurbix_mesh::csg::BoolOp;
use nurbix_nurbs::Vec3;
use std::sync::Arc;

fn unit(v: Vec3) -> Vec3 {
    v * (1.0 / v.length().max(1e-300))
}

/// The outward normal of face `face` of `part` when that is flat.
fn outward(part: &Part, face: usize) -> Option<Vec3> {
    let f = part.faces.get(face)?;
    let (surface, turned) = f.surface.plain()?;
    match &*surface {
        Surface::Plane(p) => Some(unit(p.z) * if f.same_sense != turned { 1.0 } else { -1.0 }),
        _ => None,
    }
}

/// The solid the flat face `face` of `part` sweeps when it moves by `d` along its outward
/// normal (against it when `d` is below 0); none when it is not flat.
pub fn prism(part: &Part, face: usize, d: f64) -> Option<Part> {
    let n = outward(part, face)?;
    if !(d.is_finite() && d != 0.0) {
        return None;
    }
    let here = Part {
        name: part.name.clone(),
        faces: vec![part.faces[face].clone()],
        ..Default::default()
    };
    let there = here.transformed(&Xform::translation(n * d));
    let (low, high) = if d > 0.0 {
        (here, there)
    } else {
        (there, here)
    };
    let (low, high) = (&low.faces[0], &high.faces[0]);
    let mut faces = vec![
        Face {
            surface: low.surface.clone(),
            same_sense: !low.same_sense,
            loops: low.loops.iter().map(Loop::reversed).collect(),
        },
        high.clone(),
    ];
    let begin = |c: &CoEdge| if c.forward { c.edge.start } else { c.edge.end };
    for (l, h) in low.loops.iter().zip(&high.loops) {
        let up: Vec<Arc<Edge>> = (l.coedges.iter().zip(&h.coedges))
            .map(|(a, b)| {
                let (a, b) = (begin(a), begin(b));
                Arc::new(Edge::new(Curve::Line { o: a, dir: b - a }, a, b, true))
            })
            .collect();
        for (i, (a, b)) in l.coedges.iter().zip(&h.coedges).enumerate() {
            let co = |edge: &Arc<Edge>, forward: bool| CoEdge {
                edge: edge.clone(),
                forward,
            };
            let loops = vec![Loop {
                coedges: vec![
                    a.clone(),
                    co(&up[(i + 1) % up.len()], true),
                    co(&b.edge, !b.forward),
                    co(&up[i], false),
                ],
            }];
            let (surface, same_sense) = wall(&a.edge, a.forward, n);
            faces.push(Face {
                surface,
                same_sense,
                loops,
            });
        }
    }
    Some(Part {
        name: part.name.clone(),
        faces,
        ..Default::default()
    })
}

/// The wall that stands on `e`, walked `forward` with the solid on its left, along `n`; and
/// whether its normal points out of the solid.
fn wall(e: &Edge, forward: bool, n: Vec3) -> (Surface, bool) {
    let (ta, tb) = e.range();
    let t = 0.5 * (ta + tb);
    let step = 1e-3 * (tb - ta) * if forward { 1.0 } else { -1.0 };
    let (p, on) = (
        e.curve.point(t),
        e.curve.point(t + step) - e.curve.point(t - step),
    );
    let out = unit(on.cross(n));
    match &e.curve {
        Curve::Line { .. } => (Surface::Plane(Frame::new(p, out, n)), true),
        Curve::Circle { frame, radius } if unit(frame.z).cross(n).length() < 1e-9 => (
            Surface::Cylinder {
                frame: Frame::new(frame.o, n, frame.x),
                radius: *radius,
            },
            (p - frame.o).dot(out) > 0.0,
        ),
        c => {
            let s = Surface::Extrusion {
                curve: Arc::new(c.clone()),
                dir: n,
            };
            let along = s.normal(t, 0.0).dot(out);
            (s, along > 0.0)
        }
    }
}

/// `part` with its flat face `face` moved by `d` along its normal, the walls round it going on
/// as they are; none when one of them is not straight that way.
pub(crate) fn moved(part: &Part, face: usize, d: f64) -> Option<Part> {
    let n = outward(part, face)?;
    let mine: Vec<*const Edge> = (part.faces[face].loops.iter())
        .flat_map(|l| &l.coedges)
        .map(|c| Arc::as_ptr(&c.edge))
        .collect();
    let beside = |f: &Face| {
        let mut on = f.loops.iter().flat_map(|l| &l.coedges);
        on.any(|c| mine.contains(&Arc::as_ptr(&c.edge)))
    };
    let along = |d: Vec3| unit(d).cross(n).length() < 1e-9;
    let straight = |f: &Face| match f.surface.form() {
        Form::Plain(Surface::Plane(p), _) => unit(p.z).dot(n).abs() < 1e-9,
        Form::Plain(Surface::Cylinder { frame, .. }, _) => along(frame.z),
        Form::Straight(d) => along(d),
        _ => false,
    };
    let walls = part.faces.iter().enumerate();
    if !(walls.filter(|(i, f)| *i != face && beside(f))).all(|(_, f)| straight(f)) {
        return None;
    }
    let op = match d > 0.0 {
        true => BoolOp::Union,
        false => BoolOp::Subtract,
    };
    let out = boolean(part, &prism(part, face, d)?, op).ok()?;
    let out = crate::unify(&out);
    // (a face of triangles would be a poorer part than it was)
    let meshed = |p: &Part| p.faces.iter().filter(|f| f.is_mesh()).count();
    (!out.faces.is_empty() && meshed(&out) <= meshed(part)).then(|| Part {
        name: part.name.clone(),
        color: part.color,
        names: Vec::new(),
        face_colors: Vec::new(),
        ..out
    })
}
