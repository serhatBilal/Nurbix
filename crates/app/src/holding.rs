//! What dimensions placed by hand hold to: edges, their ends and faces of bodies, found again
//! in the bodies as they are now, or said to be gone.

use crate::model::{Body, BuiltCache, FaceRef};
use nurbix_brep::{Curve, Edge, EdgeForm, EdgeRef, Form, Part, Surface, Xform};
use nurbix_mesh::drawing::placed::{EdgeKey, FaceKey, Held, On, Target};
use nurbix_nurbs::Vec3;
use std::f64::consts::TAU;
use std::sync::Arc;

/// A piece of a part by its number.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Piece {
    Edge(usize),
    /// The start of an edge, or its end when `true`.
    End(usize, bool),
    Face(usize),
}

pub fn edge_key(e: &EdgeRef) -> EdgeKey {
    EdgeKey {
        index: e.index,
        sig: e.sig,
        faces: e.faces,
    }
}

pub fn edge_ref(e: &EdgeKey) -> EdgeRef {
    EdgeRef {
        index: e.index,
        sig: e.sig,
        faces: e.faces,
    }
}

pub fn face_key(f: &FaceRef) -> FaceKey {
    FaceKey {
        index: f.index,
        at: f.at,
        name: f.name,
    }
}

pub fn face_ref(f: &FaceKey) -> FaceRef {
    FaceRef {
        index: f.index,
        at: f.at,
        name: f.name,
    }
}

/// What a dimension keeps to hold to `piece` of the body `id`.
pub fn target(id: u64, part: &Part, piece: Piece) -> Option<Target> {
    let edge = |i: usize| (i < part.edges().len()).then(|| edge_key(&EdgeRef::of(part, i)));
    let on = match piece {
        Piece::Edge(i) => On::Edge(edge(i)?),
        Piece::End(i, end) => On::End(edge(i)?, end),
        Piece::Face(i) => On::Face(face_key(&FaceRef::of(part, i)?)),
    };
    Some(Target { body: id, on })
}

/// The piece of `part` that `on` holds to, when it is there.
pub fn piece(part: &Part, on: &On) -> Option<Piece> {
    Some(match on {
        On::Edge(e) => Piece::Edge(edge_ref(e).found(part)?),
        On::End(e, end) => Piece::End(edge_ref(e).found(part)?, *end),
        On::Face(f) => Piece::Face(face_ref(f).found(part)?),
    })
}

/// What `t` holds to as it lies in the world now; `None` when it is gone.
pub fn find(bodies: &[Body], cache: &BuiltCache, t: &Target) -> Option<Held> {
    let b = bodies.iter().find(|b| b.id == t.body)?;
    let part = cache.get(b.id)?.part.as_ref()?;
    held(part, &part.edges(), &b.world_xform(), piece(part, &t.on)?)
}

fn unit(v: Vec3) -> Vec3 {
    v * (1.0 / v.length().max(1e-300))
}

/// `piece` of `part` (whose edges are `edges`) placed by `x`; `None` for what cannot be
/// measured from: a free-form curve or surface that is no plain one, nor turned about an axis.
pub fn held(part: &Part, edges: &[Arc<Edge>], x: &Xform, piece: Piece) -> Option<Held> {
    match piece {
        Piece::End(i, end) => {
            let e = edges.get(i)?;
            Some(Held::Point(x.point(if end { e.end } else { e.start })))
        }
        Piece::Edge(i) => {
            let e = edges.get(i)?;
            match e.form()? {
                EdgeForm::Line => Some(Held::Line(x.point(e.start), x.point(e.end))),
                EdgeForm::Arc {
                    centre,
                    axis,
                    radius,
                    ..
                } => Some(Held::Circle {
                    centre: x.point(centre),
                    axis: unit(x.dir(axis)),
                    radius: radius * x.s,
                    arc: arc_of(e, edges).map(|(d, sweep)| (unit(x.dir(d)), sweep)),
                }),
            }
        }
        Piece::Face(i) => {
            let f = part.faces.get(i)?;
            let points = |faces: &mut dyn Iterator<Item = &nurbix_brep::Face>| -> Vec<Vec3> {
                faces
                    .flat_map(|f| &f.loops)
                    .flat_map(|l| &l.coedges)
                    .flat_map(|c| {
                        let (a, b) = c.edge.range();
                        let n = if matches!(c.edge.curve, Curve::Line { .. }) {
                            1
                        } else {
                            48
                        };
                        (0..=n).map(move |k| c.edge.curve.point(a + (b - a) * k as f64 / n as f64))
                    })
                    .collect()
            };
            // from one end to the other of what the faces `on` have along an axis
            let over = |frame: &nurbix_brep::Frame, pts: &[Vec3]| -> Option<(Vec3, Vec3)> {
                let z = unit(frame.z);
                let along = pts.iter().map(|p| (*p - frame.o).dot(z));
                let lo = along.clone().fold(f64::MAX, f64::min);
                let hi = along.fold(f64::MIN, f64::max);
                (hi > lo).then(|| (x.point(frame.o + z * lo), x.point(frame.o + z * hi)))
            };
            let Some((surface, _)) = f.surface.plain() else {
                let Form::Turned(frame) = f.surface.form() else {
                    return None;
                };
                let (a, b) = over(&frame, &points(&mut std::iter::once(f)))?;
                return Some(Held::Axis(a, b));
            };
            match &*surface {
                Surface::Plane(p) => Some(Held::Plane {
                    normal: unit(x.dir(p.z)),
                    rim: points(&mut std::iter::once(f))
                        .iter()
                        .map(|q| x.point(*q))
                        .collect(),
                }),
                Surface::Cylinder { frame, .. } | Surface::Cone { frame, .. } => {
                    // all the faces on it together: a hole in two halves is one
                    let size = part.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
                    let same = |g: &&nurbix_brep::Face| {
                        (g.surface.plain()).is_some_and(|(g, _)| {
                            nurbix_brep::naming::same_surface(&surface, &g, size)
                        })
                    };
                    let pts = points(&mut part.faces.iter().filter(same));
                    let (a, b) = over(frame, &pts)?;
                    match &*surface {
                        Surface::Cylinder { radius, .. } => Some(Held::Cylinder {
                            a,
                            b,
                            radius: radius * x.s,
                            arc: round_of(frame, &pts).map(|(d, s)| (unit(x.dir(d)), s)),
                        }),
                        _ => Some(Held::Axis(a, b)),
                    }
                }
                Surface::Torus { frame, .. } => Some(Held::Axis(
                    x.point(frame.o),
                    x.point(frame.o + unit(frame.z)),
                )),
                Surface::Sphere { frame, radius } => Some(Held::Sphere {
                    centre: x.point(frame.o),
                    radius: radius * x.s,
                }),
                _ => None,
            }
        }
    }
}

/// The direction to the middle of the circular edge `e` and how far round it goes; `None` when
/// it goes all the way, alone or with the others on its circle.
fn arc_of(e: &Edge, edges: &[Arc<Edge>]) -> Option<(Vec3, f64)> {
    let Some(EdgeForm::Arc {
        centre,
        axis,
        radius,
        mid,
        sweep,
    }) = e.form()
    else {
        return None;
    };
    let tol = 1e-6 * radius;
    let ends = |g: &Edge| {
        [g.start, g.end]
            .iter()
            .all(|p| ((*p - centre).length() - radius).abs() < 10.0 * tol)
    };
    let whole: f64 = edges
        .iter()
        .filter(|g| ends(g))
        .filter_map(|g| match g.form()? {
            EdgeForm::Arc {
                centre: c,
                axis: z,
                radius: r,
                sweep,
                ..
            } => ((r - radius).abs() < tol
                && (c - centre).length() < tol
                && z.cross(axis).length() < 1e-6)
                .then_some(sweep),
            EdgeForm::Line => None,
        })
        .sum();
    (whole <= TAU - 1e-6).then_some((mid, sweep))
}

/// How far round the axis of `frame` the points `pts` of a face's edges go: `None` all the way
/// (but for a slot), else the direction to the middle and the angle.
fn round_of(frame: &nurbix_brep::Frame, pts: &[Vec3]) -> Option<(Vec3, f64)> {
    let mut at: Vec<f64> = pts
        .iter()
        .map(|p| {
            let d = *p - frame.o;
            d.dot(frame.y).atan2(d.dot(frame.x)).rem_euclid(TAU)
        })
        .collect();
    at.sort_by(f64::total_cmp);
    let (first, last) = (*at.first()?, *at.last()?);
    let (gap, from) = at
        .windows(2)
        .map(|w| (w[1] - w[0], w[1]))
        .chain([(first + TAU - last, first)])
        .max_by(|a, b| a.0.total_cmp(&b.0))?;
    if gap < 0.6 {
        return None;
    }
    let sweep = TAU - gap;
    let mid = from + 0.5 * sweep;
    Some((frame.x * mid.cos() + frame.y * mid.sin(), sweep))
}

/// A body for the tests.
#[cfg(test)]
pub fn body(id: u64, geom: crate::model::Geometry) -> Body {
    Body {
        id,
        name: format!("body {id}"),
        geom,
        xf: Xform::IDENTITY,
        rot: [0.0; 3],
        pos: [0.0; 3],
        color: [0.5; 3],
        density: 1.0,
        mates: Vec::new(),
        visible: true,
        rev: 0,
        tail: Default::default(),
        used: false,
        callouts: Vec::new(),
        looks: Default::default(),
        card: Default::default(),
        member: None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::{refresh_cache, Geometry, Operand};
    use nurbix_mesh::csg::BoolOp;

    fn drilled(x: f64) -> Geometry {
        let op = |geom: Geometry, xf: Xform| Arc::new(Operand { geom, xf });
        Geometry::Boolean {
            a: op(block(x), Xform::IDENTITY),
            b: op(
                Geometry::Cylinder { r: 4.0, h: 40.0 },
                Xform::translation(Vec3::new(10.0, 15.0, -5.0)),
            ),
            op: BoolOp::Subtract,
        }
    }

    fn block(x: f64) -> Geometry {
        Geometry::Box {
            sx: x,
            sy: 30.0,
            sz: 20.0,
        }
    }

    #[test]
    fn what_is_held_is_followed_through_a_change_and_missed_when_gone() {
        let mut bodies = vec![body(7, drilled(40.0))];
        let mut cache = BuiltCache::default();
        refresh_cache(&bodies, &mut cache);
        let part = cache.get(7).unwrap().part.clone().unwrap();
        let edges = part.edges();
        let hold = |p| target(7, &part, p).unwrap();
        let x_of = |h: &Held| match h {
            Held::Plane { normal, rim } => normal.x.abs() * rim[0].x,
            _ => 0.0,
        };
        let all: Vec<(usize, Held)> = (0..part.faces.len())
            .filter_map(|i| Some((i, held(&part, &edges, &Xform::IDENTITY, Piece::Face(i))?)))
            .collect();
        let end = all.iter().find(|(_, h)| x_of(h) == 40.0).unwrap().0;
        let hole = all
            .iter()
            .find(|(_, h)| matches!(h, Held::Cylinder { .. }))
            .unwrap()
            .0;
        let (end, hole) = (hold(Piece::Face(end)), hold(Piece::Face(hole)));
        // longer: the end face is where it is now, the hole the whole of it
        bodies[0].geom = drilled(65.0);
        bodies[0].rev += 1;
        bodies[0].pos = [100.0, 0.0, 0.0];
        refresh_cache(&bodies, &mut cache);
        assert_eq!(x_of(&find(&bodies, &cache, &end).unwrap()), 165.0);
        match find(&bodies, &cache, &hole).unwrap() {
            Held::Cylinder { radius, arc, a, b } => {
                assert!((radius - 4.0).abs() < 1e-9 && arc.is_none());
                assert!(((b - a).length() - 20.0).abs() < 1e-9 && (a.x - 110.0).abs() < 1e-9);
            }
            h => panic!("{h:?}"),
        }
        // the hole filled: gone, not another face
        bodies[0].geom = block(65.0);
        bodies[0].rev += 1;
        refresh_cache(&bodies, &mut cache);
        assert!(find(&bodies, &cache, &hole).is_none());
        assert!(find(&bodies, &cache, &end).is_some());
        bodies.clear();
        assert!(find(&bodies, &cache, &end).is_none());
    }
}
