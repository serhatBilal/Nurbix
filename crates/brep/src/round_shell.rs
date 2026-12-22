//! Shells with rounded inner corners, built from the definition of the wall: the points of the
//! solid within the wall's thickness `t` of its kept faces (the open faces do not count).
//!
//! An inside point's nearest point on the boundary lies on a face (the point is then on the
//! face's inward normal), on a concave edge or on a concave corner, never on a convex edge or
//! corner (a ball inside the solid cannot touch one). So the wall is the solid cut down to the
//! union of each kept face's inward prism (its points moved in by up to `t`), a tube round each
//! concave edge and a ball at each corner such an edge meets (Rossignac and Requicha's
//! offsets; OCCT's thick solids join with pipes the same way, its `GeomAbs_Arc`). The cavity is
//! the solid with those taken away, one after another (a union of them would leave prisms
//! that only touch along an edge), and the shell the solid less the cavity. Every face is
//! exact: planes moved in, pipes (cylinders, tori) round the concave edges, balls in the
//! concave corners. (cadrs's `offset/round.rs`, MIT or Apache-2.0, builds its shells from the
//! same definition when the faces' own offsets cannot be joined.)
//!
//! Faces: planes and whole cylinders (a hole's or a boss's wall between two rims across its
//! axis); concave edges: lines and circles.

use crate::boolean::{boolean, BoolError};
use crate::geom::{Curve, Frame, Surface};
use crate::primitives::{cylinder_part_in, sphere_part, torus_part};
use crate::profile::{extrude, Profile};
use crate::topo::{Edge, Face, Part};
use crate::xform::Xform;
use nurbix_mesh::csg::BoolOp;
use nurbix_nurbs::Vec3;
use std::collections::HashMap;
use std::sync::Arc;

/// Why a rounded shell could not be built.
#[derive(Debug, PartialEq)]
pub enum RoundShellError {
    /// A face or concave edge of a kind this construction does not take.
    Unsupported(&'static str),
    /// A boolean of the construction failed.
    Boolean(BoolError),
    /// Nothing of the solid lies deeper than the wall.
    TooThick,
}

pub(crate) fn unit(v: Vec3) -> Vec3 {
    v * (1.0 / v.length().max(1e-300))
}

/// The face's outward normal at `p`.
pub(crate) fn outward(part: &Part, face: usize, p: Vec3) -> Vec3 {
    let f = &part.faces[face];
    let (u, v) = f.surface.inverse(p, None);
    f.surface.normal(u, v) * if f.same_sense { 1.0 } else { -1.0 }
}

/// The edges `f` uses twice: its seams.
pub(crate) fn seams(f: &Face) -> Vec<*const Edge> {
    let all: Vec<*const Edge> = f
        .loops
        .iter()
        .flat_map(|l| &l.coedges)
        .map(|c| Arc::as_ptr(&c.edge))
        .collect();
    let count = |e: &*const Edge| all.iter().filter(|x| *x == e).count();
    all.iter().filter(|e| count(e) > 1).copied().collect()
}

/// Arcs about one axis (height along it, angle covered) gathered into whole circles, lowest
/// first; `None` where one is not whole.
pub(crate) fn whole_rims(arcs: &[(f64, f64)]) -> Option<Vec<(f64, f64)>> {
    let mut rims: Vec<(f64, f64)> = Vec::new();
    for &(h, a) in arcs {
        match rims
            .iter_mut()
            .find(|(x, _)| (*x - h).abs() < 1e-9 * (1.0 + h.abs()))
        {
            Some(r) => r.1 += a,
            None => rims.push((h, a)),
        }
    }
    rims.sort_by(|a, b| a.0.total_cmp(&b.0));
    rims.iter()
        .all(|r| (r.1 - std::f64::consts::TAU).abs() < 1e-6)
        .then_some(rims)
}

/// A whole cylinder face's axis frame (origin on its lower rim's plane), radius and length.
fn whole_cylinder(part: &Part, face: usize) -> Option<(Frame, f64, f64)> {
    let f = &part.faces[face];
    let Surface::Cylinder { frame, radius } = &f.surface else {
        return None;
    };
    let z = unit(frame.z);
    let mut along: Vec<(f64, f64)> = Vec::new();
    let twice = seams(f);
    for ce in f.loops.iter().flat_map(|l| &l.coedges) {
        let e = &ce.edge;
        match &e.curve {
            Curve::Circle { frame: c, .. } if unit(c.z).cross(z).length() < 1e-9 => {
                let (a, b) = e.range();
                along.push(((c.o - frame.o).dot(z), (b - a).abs()));
            }
            // a seam along the side
            Curve::Line { .. } if twice.contains(&Arc::as_ptr(e)) => {}
            _ => return None,
        }
    }
    let rims = whole_rims(&along)?;
    let &[(lo, _), (hi, _)] = rims.as_slice() else {
        return None;
    };
    (hi > lo).then(|| (Frame::new(frame.o + z * lo, z, frame.x), *radius, hi - lo))
}

/// The face's inward prism `t` deep.
fn prism(part: &Part, face: usize, t: f64) -> Result<Part, RoundShellError> {
    let f = &part.faces[face];
    match &f.surface {
        Surface::Plane(_) => {
            let (frame, loops) = crate::plastic::face_loops(part, face)
                .ok_or(RoundShellError::Unsupported("a face's outline"))?;
            let mut loops = loops.into_iter();
            let outer = loops
                .next()
                .ok_or(RoundShellError::Unsupported("an empty face"))?;
            let profile = Profile {
                outer,
                holes: loops.collect(),
            };
            // its frame's z is the outward normal: in is -z
            extrude(&profile, &frame, -t)
                .map_err(|_| RoundShellError::Unsupported("a face's outline"))
        }
        Surface::Cylinder { .. } => {
            let (axis, r, len) = whole_cylinder(part, face).ok_or(RoundShellError::Unsupported(
                "a cylinder face that is not whole",
            ))?;
            // material outside (a hole's wall): the ring out to r + t; inside (a boss): in to r - t
            let hole = !f.same_sense;
            let (ro, ri) = if hole { (r + t, r) } else { (r, r - t) };
            let outer = cylinder_part_in(axis, ro, len);
            if ri <= 1e-9 * r {
                return Ok(outer);
            }
            // the inner cylinder a little longer, so the ring's ends are cut clean
            let pad = 1e-3 * len.max(t);
            let inner = cylinder_part_in(
                Frame {
                    o: axis.o - unit(axis.z) * pad,
                    ..axis
                },
                ri,
                len + 2.0 * pad,
            );
            boolean(&outer, &inner, BoolOp::Subtract).map_err(RoundShellError::Boolean)
        }
        _ => Err(RoundShellError::Unsupported(
            "a face that is not a plane or a whole cylinder",
        )),
    }
}

/// The tube of radius `t` round edge `e`.
fn tube(e: &Edge, t: f64) -> Result<Part, RoundShellError> {
    match &e.curve {
        Curve::Circle { .. }
            if (e.range().1 - e.range().0).abs() < std::f64::consts::TAU - 1e-9 =>
        {
            Err(RoundShellError::Unsupported(
                "a concave edge that is an arc",
            ))
        }
        Curve::Line { .. } => {
            let d = e.end - e.start;
            let l = d.length();
            let across = if d.x.abs() < 0.9 * l {
                Vec3::new(1.0, 0.0, 0.0)
            } else {
                Vec3::new(0.0, 1.0, 0.0)
            };
            Ok(cylinder_part_in(Frame::new(e.start, d, across), t, l))
        }
        Curve::Circle { frame, radius } if *radius > t * (1.0 + 1e-3) => {
            let place = Frame::new(frame.o, frame.z, frame.x);
            Ok(torus_part(*radius, t).transformed(&Xform::from_frames(&Frame::world(), &place)))
        }
        // a circle smaller than the wall: the points within `t` of it make a spindle torus's
        // outer part, the disc about the circle's point turned about the axis (its part on
        // this side of the axis: the other side's disc lies within it)
        Curve::Circle { frame, radius } if *radius > 1e-9 * t => {
            let r = *radius;
            // a circle as wide as the wall (a horn torus, pinched on the axis): the tube a
            // hair wider, a spindle with a short stretch of axis
            let t = t.max(r * (1.0 + 1e-5));
            // the spindle's outer part, in two halves either side of its widest circle (as a
            // ball is made), each closing on the axis
            let a = unit(frame.z);
            let place = Frame::new(frame.o, a, frame.x);
            let surface = Surface::Torus {
                frame: place,
                major: r,
                minor: t,
            };
            let start = place.at(r + t, 0.0, 0.0);
            let equator = Arc::new(Edge::new(
                Curve::Circle {
                    frame: place,
                    radius: r + t,
                },
                start,
                start,
                true,
            ));
            let half = |forward: bool| crate::topo::Face {
                surface: surface.clone(),
                same_sense: true,
                loops: vec![crate::topo::Loop {
                    coedges: vec![crate::topo::CoEdge {
                        edge: equator.clone(),
                        forward,
                    }],
                }],
            };
            Ok(Part {
                name: "spindle".into(),
                faces: vec![half(true), half(false)],
                ..Default::default()
            })
        }
        _ => Err(RoundShellError::Unsupported(
            "a concave edge that is not a line or a circle",
        )),
    }
}

/// The cavity of `part` with walls `t` thick round the faces not in `open`, and the shell.
pub fn shell_round(part: &Part, t: f64, open: &[usize]) -> Result<Part, RoundShellError> {
    let size = part.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
    let kept: Vec<usize> = (0..part.faces.len())
        .filter(|i| !open.contains(i))
        .collect();
    // the faces of each edge, with the coedge's way
    let mut users: HashMap<*const Edge, Vec<(usize, bool)>> = HashMap::new();
    let mut edges: HashMap<*const Edge, Arc<Edge>> = HashMap::new();
    for (fi, f) in part.faces.iter().enumerate() {
        for ce in f.loops.iter().flat_map(|l| &l.coedges) {
            users
                .entry(Arc::as_ptr(&ce.edge))
                .or_default()
                .push((fi, ce.forward));
            edges
                .entry(Arc::as_ptr(&ce.edge))
                .or_insert_with(|| ce.edge.clone());
        }
    }
    // concave edges between two faces, at least one of them kept
    let mut concave: Vec<Arc<Edge>> = Vec::new();
    let mut keys: Vec<_> = users.keys().copied().collect();
    keys.sort();
    for k in keys {
        let us = &users[&k];
        if us.len() != 2 || us[0].0 == us[1].0 {
            continue;
        }
        let ((f1, fwd), (f2, _)) = (us[0], us[1]);
        if open.contains(&f1) && open.contains(&f2) {
            continue;
        }
        let e = &edges[&k];
        let (ta, tb) = e.range();
        let tm = 0.5 * (ta + tb);
        let m = e.curve.point(tm);
        // into face 1 from the edge (it lies left of its coedges seen from outside)
        let along = e.curve.tangent(tm) * if (tb >= ta) == fwd { 1.0 } else { -1.0 };
        let (n1, n2) = (outward(part, f1, m), outward(part, f2, m));
        let into1 = n1.cross(unit(along));
        if n2.dot(into1) > 1e-9 && n1.cross(n2).length() > 1e-9 {
            concave.push(e.clone());
        }
    }
    // the cavity: the solid less every prism, tube and ball, one at a time
    let mut cavity = part.clone();
    let mut take = |tool: Part| -> Result<(), RoundShellError> {
        // (a step of the cavity may pass through a part that does not close)
        match crate::boolean::boolean_allowing_open(&cavity, &tool, BoolOp::Subtract) {
            Ok(c) => {
                cavity = crate::unify::unify(&c);
                Ok(())
            }
            Err(BoolError::EmptyResult) => Err(RoundShellError::TooThick),
            Err(e) => Err(RoundShellError::Boolean(e)),
        }
    };
    for &f in &kept {
        take(prism(part, f, t)?)?;
    }
    for e in &concave {
        take(tube(e, t)?)?;
    }
    let mut corners: Vec<Vec3> = Vec::new();
    for e in &concave {
        if matches!(e.curve, Curve::Line { .. }) {
            for p in [e.start, e.end] {
                if !corners.iter().any(|q| (*q - p).length() < 1e-9 * size) {
                    corners.push(p);
                }
            }
        }
    }
    for p in corners {
        take(sphere_part(t).transformed(&Xform::translation(p)))?;
    }
    let cavity = crate::unify::unify(&cavity);
    boolean(part, &cavity, BoolOp::Subtract)
        .map(|s| crate::unify::unify(&s))
        .map_err(RoundShellError::Boolean)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::primitives::box_part;
    use std::f64::consts::PI;

    fn volume(p: &Part) -> f64 {
        let (mut m, rep) = crate::tess::tessellate_part(p, &crate::tess::TessParams::for_part(p));
        assert_eq!(rep.failed_faces, 0);
        let v = m.signed_volume();
        let d = m.bounds().map_or(1.0, |(a, b)| (b - a).length());
        m.weld(1e-7 * d);
        assert!(m.is_watertight());
        v
    }

    #[test]
    fn a_box_is_hollowed_with_sharp_inner_corners() {
        // a box has no concave edge: its cavity is the box moved in
        let b = box_part(10.0, 8.0, 6.0);
        let s = shell_round(&b, 1.0, &[]).unwrap();
        let want = 480.0 - 8.0 * 6.0 * 4.0;
        assert!((volume(&s) - want).abs() < 1e-6 * want, "{}", volume(&s));
        assert!(s
            .faces
            .iter()
            .all(|f| matches!(f.surface, Surface::Plane(_))));
    }

    #[test]
    fn an_l_block_gets_a_pipe_in_its_inner_corner() {
        // an L block: its inner edge concave, the cavity's corner opposite it rounded by a
        // pipe of the wall's radius
        let l = crate::unify::unify(
            &boolean(
                &box_part(30.0, 20.0, 10.0),
                &box_part(15.0, 20.0, 10.0)
                    .transformed(&Xform::translation(Vec3::new(15.0, 0.0, 10.0))),
                BoolOp::Union,
            )
            .unwrap(),
        );
        let t = 2.0;
        let s = shell_round(&l, t, &[]).unwrap();
        assert!(s.faces.iter().any(
            |f| matches!(f.surface, Surface::Cylinder { radius, .. } if (radius - t).abs() < 1e-9)
        ));
        // the cavity across y (16 long): the base's inner 26 × 6 and the step's inner 11 × 10
        // above it, and by the concave edge the t × t square the prisms leave, less the
        // quarter of the pipe's disc in it
        let cavity = 9000.0 - volume(&s);
        let round = 16.0 * (26.0 * 6.0 + 11.0 * 10.0 + t * t - PI * t * t / 4.0);
        assert!((cavity - round).abs() < 2e-3 * round, "{cavity} vs {round}");
    }

    fn counterbored_plate() -> Part {
        use crate::primitives::cylinder_part;
        let at = |p: Part, x: f64, y: f64, z: f64| {
            p.transformed(&Xform::translation(Vec3::new(x, y, z)))
        };
        let cut = |a: &Part, b: Part| boolean(a, &b, BoolOp::Subtract).unwrap();
        // Ø6 through under a Ø10 counterbore 4 deep, in a 60 × 40 × 20 plate
        let p = cut(
            &box_part(60.0, 40.0, 20.0),
            at(cylinder_part(5.0, 10.0), 15.0, 20.0, 16.0),
        );
        crate::unify::unify(&cut(&p, at(cylinder_part(3.0, 30.0), 15.0, 20.0, -5.0)))
    }

    fn exact(p: &Part) -> bool {
        p.faces
            .iter()
            .all(|f| !matches!(f.surface, Surface::Mesh(_)))
    }

    #[test]
    fn a_counterbored_plate_is_hollowed_with_exact_pipes() {
        // the hole's and the counterbore's walls get rings, their concave rims pipes: a torus
        // round the counterbore's foot (t = 2), a spindle round the hole's (t = 6, wider than
        // the hole: the face-by-face offset gives up there)
        let p = counterbored_plate();
        for t in [2.0, 6.0] {
            let s = shell_round(&p, t, &[]).unwrap();
            assert!(exact(&s));
            assert!(s
                .faces
                .iter()
                .any(|f| matches!(f.surface, Surface::Torus { .. })));
            // erosion (the same wall, its rounded part in triangles) agrees
            let e = crate::erode::shell_erode(&p, t, &[]).unwrap();
            let (vs, ve) = (volume(&s), volume(&e));
            assert!((vs - ve).abs() < 2e-3 * vs, "t = {t}: {vs} vs erosion {ve}");
        }
        assert_eq!(
            crate::shell::shell_planar(&p, 6.0, &[]).err(),
            Some(crate::shell::ShellError::TooThick)
        );
        // and shell_body takes this way then, before erosion's triangles
        let s = crate::shell::shell_body(&p, 6.0, &[]).unwrap();
        assert!(exact(&s));
    }

    #[test]
    fn a_tube_round_a_circle_smaller_than_the_wall_is_a_spindle() {
        // the points within t of a circle of radius r < t: Pappus over the disc about the
        // circle's point, its part this side of the axis
        for (r, t) in [(3.0, 6.0), (5.0, 5.0), (3.0, 4.0)] {
            let c = Frame::new(
                Vec3::new(1.0, 2.0, 3.0),
                Vec3::new(0.0, 0.0, 1.0),
                Vec3::new(1.0, 0.0, 0.0),
            );
            let p = c.o + c.x * r;
            let e = Edge::new(
                Curve::Circle {
                    frame: c,
                    radius: r,
                },
                p,
                p,
                true,
            );
            let s = tube(&e, t).unwrap();
            let n = 4000;
            let want: f64 = (0..n)
                .map(|i| {
                    let x = (r + t) * (i as f64 + 0.5) / n as f64;
                    let h = t * t - (x - r) * (x - r);
                    if h > 0.0 {
                        2.0 * PI * x * 2.0 * h.sqrt() * (r + t) / n as f64
                    } else {
                        0.0
                    }
                })
                .sum();
            let v = volume(&s);
            assert!((v - want).abs() < 0.01 * want, "r {r} t {t}: {v} vs {want}");
        }
    }
}
