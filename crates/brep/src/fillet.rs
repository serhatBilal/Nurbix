//! Fillets and chamfers on straight edges between two planar faces.
//!
//! The rounded (or bevelled) corner region next to the edge is built as a prism and applied
//! with a boolean: subtracted from the solid at convex edges, added at concave ones.

use crate::boolean::{boolean, boolean_told, BoolError};
use crate::geom::{Curve, Frame, Surface};
use crate::hull::hull_part;
use crate::profile::{extrude, revolve, Loop2, Profile, ProfileAxis, Seg2};
use crate::topo::{Edge, Face, Part};
use nurbix_mesh::csg::BoolOp;
use nurbix_nurbs::Vec3;
use std::sync::Arc;

mod chain;
mod check;
mod direct_free;
mod free;
mod full;
mod mitre;
mod net;
mod plain;
mod rim_arc;
mod shrink;
mod smooth;
mod strip;
mod uneven;
mod used_up;

pub use full::{full_round, full_round_of, FullRound};
use uneven::Legs;
pub use uneven::{chamfer_edges_uneven, uneven_marks, Second, Uneven};

pub use smooth::smooth_rounds;

pub use chain::{fillet_chain, fillet_chain_edges, fillet_ref_chain, tangent_chain};

#[derive(Debug, PartialEq)]
pub enum FilletError {
    /// No such edge in the part.
    NoSuchEdge,
    /// Only straight edges are supported.
    NotStraight,
    /// The edge must be shared by exactly two planar faces.
    NotBetweenPlanes,
    /// The faces are (almost) coplanar or fold onto each other.
    Degenerate,
    /// The size is not positive or does not fit.
    BadSize,
    /// The vertex is not a corner of three planar faces whose edges are all convex or all concave.
    NotACorner,
    /// The faces' curvature cannot run on into a round there.
    NotSmooth,
    /// Several rounds run over each other so that they cannot be told apart in one step.
    RunTogether,
    /// The face has no two sides across from each other to round it between.
    NoSides,
    /// The face is not as wide all along, or its sides do not lean alike.
    NotEven,
    Boolean(BoolError),
}

impl std::fmt::Display for FilletError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            FilletError::NoSuchEdge => write!(f, "edge not found"),
            FilletError::NotStraight => write!(
                f,
                "this edge cannot be rounded or chamfered: a face beside it or at its end is too small for the size, or is of a kind not handled"
            ),
            FilletError::NotBetweenPlanes => {
                write!(f, "the edge must lie between two faces that meet at an angle")
            }
            FilletError::Degenerate => write!(f, "the two faces are coplanar or degenerate here"),
            FilletError::BadSize => write!(f, "size must be positive and fit the edges"),
            FilletError::NotACorner => {
                write!(
                    f,
                    "the vertex must be a corner of three planar faces whose edges are all convex or all concave (mixed corners are rounded edge by edge)"
                )
            }
            FilletError::NotSmooth => write!(
                f,
                "the faces' curvature cannot run on into these rounds: one is cut short by another or by a face it touches"
            ),
            FilletError::RunTogether => write!(
                f,
                "these edges cannot be done in one step: their rounds or bevels run over each other; do them one after another"
            ),
            FilletError::NoSides => write!(
                f,
                "a full round needs a narrow face with a face on either side of it"
            ),
            FilletError::NotEven => write!(
                f,
                "the face cannot be made one full round: it is not equally wide all along, or its sides lean differently along it"
            ),
            FilletError::Boolean(e) => write!(f, "{e}"),
        }
    }
}

impl std::error::Error for FilletError {}

/// The prism to combine with the solid, and how: `add == false` ⇒ subtract it (convex edge),
/// `add == true` ⇒ unite it (concave edge).
pub struct Cutter {
    pub part: Part,
    pub add: bool,
}

/// Faces `(index, coedge runs forward)` that use `edge`.
fn faces_of(part: &Part, edge: &Arc<Edge>) -> Vec<(usize, bool)> {
    let mut out = Vec::new();
    for (fi, f) in part.faces.iter().enumerate() {
        for l in &f.loops {
            for ce in &l.coedges {
                if Arc::ptr_eq(&ce.edge, edge) {
                    out.push((fi, ce.forward));
                }
            }
        }
    }
    out
}

/// The meridian view of a circular edge between two faces of revolution: both faces as lines
/// in (r - R, z) coordinates relative to the edge point, and whether the edge is convex.
struct CircularSection {
    radial: Vec3,
    axis: Vec3,
    curves: [Curve2; 2],
    /// The way each face lies from the edge.
    inward: [[f64; 2]; 2],
    convex: bool,
}

fn circular_section(
    part: &Part,
    edge: &Arc<Edge>,
    cf: &Frame,
    radius: f64,
    faces: [usize; 2],
) -> Result<CircularSection, FilletError> {
    let axis = cf.z;
    let tol = 1e-7 * diag_of(part);
    let p0 = edge.start;
    let radial = (p0 - cf.o) / radius;
    let on_axis = |q: Vec3| (q - cf.o).cross(axis).length() < tol.max(1e-9);
    let mut curves = Vec::new();
    let mut inward = Vec::new();
    for fi in faces {
        let face = &part.faces[fi];
        let sign = if face.same_sense { 1.0 } else { -1.0 };
        let eligible = match &face.surface {
            Surface::Plane(fr) => fr.z.cross(axis).length() < 1e-9,
            Surface::Cylinder { frame, .. } | Surface::Cone { frame, .. } => {
                frame.z.cross(axis).length() < 1e-9 && on_axis(frame.o)
            }
            Surface::Sphere { frame, .. } => on_axis(frame.o),
            _ => false,
        };
        if !eligible {
            return Err(FilletError::NotBetweenPlanes);
        }
        // outward normal at the edge point, in meridian coordinates
        let (u, v) = face.surface.inverse(p0, None);
        let n3 = face.surface.normal(u, v) * sign;
        curves.push(match &face.surface {
            // a sphere's meridian is a circle about its centre on the axis
            Surface::Sphere { frame, radius: rs } => {
                let centre = [-radius, (frame.o - cf.o).dot(axis)];
                let to_edge = [-centre[0], -centre[1]];
                let n2 = [n3.dot(radial), n3.dot(axis)];
                let q = if n2[0] * to_edge[0] + n2[1] * to_edge[1] >= 0.0 {
                    1.0
                } else {
                    -1.0
                };
                Curve2::Circle {
                    o: centre,
                    r: *rs,
                    q,
                }
            }
            _ => Curve2::Line {
                n: [n3.dot(radial), n3.dot(axis)],
            },
        });
        // into the face from the edge: a face lies on the left of its edges seen from outside
        // (where its other borders lie does not tell: past an arc's ends a face may lie on
        // both sides of the circle)
        let forward = face
            .loops
            .iter()
            .flat_map(|l| &l.coedges)
            .find(|c| Arc::ptr_eq(&c.edge, edge))
            .is_none_or(|c| c.forward);
        let (t0, _) = edge.end_tangents();
        let d = n3.cross(if forward { t0 } else { t0 * -1.0 });
        inward.push([d.dot(radial), d.dot(axis)]);
    }
    // convex when the other face lies behind this face's plane
    let n1 = match curves[0] {
        Curve2::Line { n } => n,
        // outward normal at the edge point (the origin) of a meridian circle
        Curve2::Circle { o, q, .. } => {
            let l = o[0].hypot(o[1]).max(1e-12);
            [-q * o[0] / l, -q * o[1] / l]
        }
    };
    let convex = n1[0] * inward[1][0] + n1[1] * inward[1][1] < 0.0;
    Ok(CircularSection {
        radial,
        axis,
        curves: [curves[0], curves[1]],
        inward: [inward[0], inward[1]],
        convex,
    })
}

/// The arcs that together make up the full circle through `edge` (those accepted by `belongs`)
/// (STEP files usually split a circle into two half arcs). `None` unless they close up.
fn rim_edges(
    part: &Part,
    edge: &Arc<Edge>,
    belongs: &dyn Fn(&Arc<Edge>) -> bool,
) -> Option<Vec<Arc<Edge>>> {
    let Curve::Circle { frame: cf, radius } = &edge.curve else {
        return None;
    };
    let tol = 1e-7 * diag_of(part) + 1e-9 * radius;
    let mut rim = Vec::new();
    for e in part.edges() {
        let Curve::Circle { frame, radius: r } = &e.curve else {
            continue;
        };
        let d = frame.o - cf.o;
        let coaxial = frame.z.cross(cf.z).length() < 1e-9
            && d.cross(cf.z).length() < tol
            && d.dot(cf.z).abs() < tol
            && (r - radius).abs() < tol;
        if !coaxial {
            continue;
        }
        if belongs(&e) {
            rim.push(e);
        }
    }
    // together they must cover the whole circle
    let mut sweep = 0.0;
    for e in &rim {
        let pts = e.polyline(radius * 1e-2);
        let closed = (e.start - e.end).length() < 1e-9 * radius.max(1.0);
        if closed {
            sweep += std::f64::consts::TAU;
            continue;
        }
        let ang = |p: Vec3| {
            let d = p - cf.o;
            d.dot(cf.y).atan2(d.dot(cf.x))
        };
        for w in pts.windows(2) {
            let mut da = ang(w[1]) - ang(w[0]);
            while da > std::f64::consts::PI {
                da -= std::f64::consts::TAU;
            }
            while da < -std::f64::consts::PI {
                da += std::f64::consts::TAU;
            }
            sweep += da.abs();
        }
    }
    ((sweep - std::f64::consts::TAU).abs() < 1e-3 * std::f64::consts::TAU).then_some(rim)
}

/// Whether two faces lie on the same analytic surface (a hole wall split into two half
/// cylinders, say).
pub(crate) fn same_surface(a: &Surface, b: &Surface, tol: f64) -> bool {
    let line_dist = |p: Vec3, o: Vec3, d: Vec3| (p - o).cross(d).length();
    match (a, b) {
        (Surface::Plane(fa), Surface::Plane(fb)) => {
            fa.z.cross(fb.z).length() < 1e-9 && (fb.o - fa.o).dot(fa.z).abs() < tol
        }
        (
            Surface::Cylinder {
                frame: fa,
                radius: ra,
            },
            Surface::Cylinder {
                frame: fb,
                radius: rb,
            },
        ) => {
            fa.z.cross(fb.z).length() < 1e-9
                && line_dist(fb.o, fa.o, fa.z) < tol
                && (ra - rb).abs() < tol
        }
        (
            Surface::Cone {
                frame: fa,
                radius: ra,
                semi_angle: sa,
            },
            Surface::Cone {
                frame: fb,
                radius: rb,
                semi_angle: sb,
            },
        ) => {
            fa.z.cross(fb.z).length() < 1e-9
                && line_dist(fb.o, fa.o, fa.z) < tol
                && (sa - sb).abs() < 1e-9
                && ((fb.o - fa.o).dot(fa.z) * sa.tan() + ra - rb).abs() < tol
        }
        (
            Surface::Sphere {
                frame: fa,
                radius: ra,
            },
            Surface::Sphere {
                frame: fb,
                radius: rb,
            },
        ) => (fa.o - fb.o).length() < tol && (ra - rb).abs() < tol,
        _ => false,
    }
}

/// Order `arcs` (each traversed start → end, or reversed) into one closed chain of coedges.
fn chain_ring(arcs: &[Arc<Edge>]) -> Option<Vec<crate::topo::CoEdge>> {
    use crate::topo::CoEdge;
    let tol = 1e-7
        * arcs
            .iter()
            .map(|a| (a.end - a.start).length())
            .fold(1.0, f64::max);
    let mut used = vec![false; arcs.len()];
    let mut out = vec![CoEdge {
        edge: arcs[0].clone(),
        forward: true,
    }];
    used[0] = true;
    let mut cur = arcs[0].end;
    let first = arcs[0].start;
    while out.len() < arcs.len() {
        let next = (0..arcs.len()).find_map(|i| {
            if used[i] {
                return None;
            }
            if (arcs[i].start - cur).length() < tol {
                Some((i, true))
            } else if (arcs[i].end - cur).length() < tol {
                Some((i, false))
            } else {
                None
            }
        })?;
        used[next.0] = true;
        cur = if next.1 {
            arcs[next.0].end
        } else {
            arcs[next.0].start
        };
        out.push(CoEdge {
            edge: arcs[next.0].clone(),
            forward: next.1,
        });
    }
    ((cur - first).length() < tol).then_some(out)
}

/// Round a circular edge between two faces of revolution (plane / cylinder / cone / sphere about
/// the circle's axis) by editing the B-Rep directly instead of cutting with a boolean: the two
/// faces are trimmed back to the tangent circles and a toroidal face joins them. Exact, fast and
/// immune to boolean degeneracies. The circle may be split into several arcs. `None` means the
/// situation is outside what this handles (the caller then falls back to the boolean cutter).
/// The points of `e` (its polyline at `defl`) with every stretch cut no longer than `step`,
/// each marked whether it is one of the polyline's own: a straight edge comes nearest to
/// something between its corners.
fn dense_points(e: &Edge, defl: f64, step: f64) -> Vec<(Vec3, bool)> {
    let pts = e.polyline(defl);
    let mut out = Vec::with_capacity(pts.len());
    for w in pts.windows(2) {
        let n = ((w[1] - w[0]).length() / step).ceil().max(1.0) as usize;
        out.extend((0..n).map(|i| (w[0] + (w[1] - w[0]) * (i as f64 / n as f64), i == 0)));
    }
    out.extend(pts.last().map(|&p| (p, true)));
    out
}

/// The border of the faces `side` across from the circle `rim` about `cf`, where all of it lies
/// on the circle at the radius and height `at`: a full ring, as those faces walk it.
fn far_border(
    part: &Part,
    side: &[usize],
    rim: &[Arc<Edge>],
    cf: &Frame,
    at: (f64, f64),
    tol: f64,
) -> Option<Vec<crate::topo::CoEdge>> {
    let mut ring: Vec<crate::topo::CoEdge> = Vec::new();
    for ce in (side.iter())
        .flat_map(|&f| &part.faces[f].loops)
        .flat_map(|l| &l.coedges)
    {
        if rim.iter().any(|r| Arc::ptr_eq(r, &ce.edge)) {
            continue;
        }
        // (a seam between them, or of one with itself)
        if faces_of(part, &ce.edge).iter().all(|u| side.contains(&u.0)) {
            continue;
        }
        let Curve::Circle { frame, radius } = &ce.edge.curve else {
            return None;
        };
        let off = frame.o - cf.o - cf.z * at.1;
        if off.length() > tol || (radius - at.0).abs() > tol || frame.z.cross(cf.z).length() > 1e-9
        {
            return None;
        }
        ring.push(ce.clone());
    }
    // (in their order round the circle)
    let edges: Vec<Arc<Edge>> = ring.iter().map(|c| c.edge.clone()).collect();
    if edges.is_empty()
        || rim_edges(part, &edges[0], &|e| {
            edges.iter().any(|r| Arc::ptr_eq(r, e))
        })?
        .len()
            != edges.len()
    {
        return None;
    }
    let mut chain = chain_ring(&edges)?;
    let first = ring.iter().find(|c| Arc::ptr_eq(&c.edge, &chain[0].edge))?;
    if first.forward != chain[0].forward {
        chain.reverse();
        for c in &mut chain {
            c.forward = !c.forward;
        }
    }
    Some(chain)
}

/// Round (or chamfer) a rim that goes all the way round, exactly, by editing the faces along it.
fn direct_circular_fillet(
    part: &Part,
    edge_index: usize,
    size: f64,
    chamfer: bool,
) -> Option<Part> {
    use crate::topo::{CoEdge, Face, Loop};
    use std::collections::HashMap;
    let edges = part.edges();
    let edge = edges.get(edge_index)?;
    let Curve::Circle { frame: cf, radius } = &edge.curve else {
        return None;
    };
    let radius = *radius;
    let uses = faces_of(part, edge);
    let tol_s = 1e-7 * diag_of(part) + 1e-9 * radius;
    let fa = uses.first()?.0;
    let fb = uses.iter().find(|(f, _)| *f != fa)?.0;
    if uses.len() != 2 {
        return None;
    }
    let faces = [fa, fb];
    // which side of the rim a face is on: the same surface as the first or the second face
    let side_of = |fi: usize| -> Option<usize> {
        let surf = &part.faces[fi].surface;
        let a = same_surface(surf, &part.faces[fa].surface, tol_s);
        let b = same_surface(surf, &part.faces[fb].surface, tol_s);
        match (a, b) {
            (true, false) => Some(0),
            (false, true) => Some(1),
            _ => None,
        }
    };
    let belongs = |e: &Arc<Edge>| {
        let u = faces_of(part, e);
        u.len() == 2
            && match (side_of(u[0].0), side_of(u[1].0)) {
                (Some(x), Some(y)) => x != y,
                _ => false,
            }
    };
    let Some(rim) = rim_edges(part, edge, &belongs) else {
        return (!chamfer).then(|| partial_arc_fillet(part, edge_index, size))?;
    };
    // every face along the rim, by side
    let mut groups: [Vec<usize>; 2] = [Vec::new(), Vec::new()];
    for e in &rim {
        for (f, _) in faces_of(part, e) {
            let k = side_of(f)?;
            if !groups[k].contains(&f) {
                groups[k].push(f);
            }
        }
    }
    let section = rim_arc::Section::new(part, edge, faces, size, chamfer)?;
    let sec = &section.sec;
    let [p1, p2] = section.feet;
    let axis = sec.axis;
    let o = cf.o;
    // meridian (x, y) relative to the edge point → radius and height about the circle plane
    let rz = |m: [f64; 2]| (radius + m[0], m[1]);
    let (r1, z1) = rz(p1);
    let (r2, z2) = rz(p2);
    let is_rim = |e: &Arc<Edge>| rim.iter().any(|r| Arc::ptr_eq(r, e));
    // the tangent points must stay on the faces: closer to the edge than any other boundary
    let meridian = |q: Vec3| {
        let d = q - o;
        let z = d.dot(axis);
        [(d - axis * z).length() - radius, z]
    };
    // a side as deep as the round is wide goes altogether: the round runs on to its far border
    let far = [(r1, z1), (r2, z2)];
    let far: [Option<Vec<CoEdge>>; 2] =
        [0, 1].map(|k| far_border(part, &groups[k], &rim, cf, far[k], tol_s));
    for (k, fi) in groups
        .iter()
        .enumerate()
        .filter(|(k, _)| far[*k].is_none())
        .flat_map(|(k, g)| g.iter().map(move |fi| (k, fi)))
    {
        let foot = if k == 0 { p1 } else { p2 };
        let reach = foot[0].hypot(foot[1]);
        let defl = 1e-2 * radius.min(reach);
        for l in &part.faces[*fi].loops {
            for ce in &l.coedges {
                if is_rim(&ce.edge) {
                    continue;
                }
                // (the boundary's own points kept a little farther off than the tangent point;
                // between them, where a straight edge comes nearest, it must not be crossed —
                // but for seams leaving the rim, which follow the trimmed boundary)
                let seam = rim.iter().any(|r| {
                    [r.start, r.end].iter().any(|v| {
                        (ce.edge.start - *v).length() < tol_s || (ce.edge.end - *v).length() < tol_s
                    })
                });
                let step = if seam { f64::INFINITY } else { 0.25 * reach };
                for (q, own) in dense_points(&ce.edge, defl, step) {
                    let m = meridian(q);
                    if matches!(sec.curves[k], Curve2::Circle { .. }) {
                        // a curved meridian: any other boundary point nearer than the tangent
                        // point means the fillet would run off the face
                        let near = if own { 1.2 } else { 1.0 } * reach;
                        if m[0].hypot(m[1]) < near && m[0].hypot(m[1]) > 1e-9 * radius {
                            return None;
                        }
                        continue;
                    }
                    let along = (m[0] * foot[0] + m[1] * foot[1]) / reach;
                    let off_line = (m[0] * foot[1] - m[1] * foot[0]).abs() / reach;
                    let near = if own { 1.02 } else { 1.0 } * reach;
                    // (a border where two surfaces cross follows the face only nearly, and
                    // between its points it is a chord)
                    let nearly = 1e-3 * (radius + reach) + defl;
                    if off_line < nearly && along > 1e-9 * radius && along < near {
                        return None;
                    }
                }
            }
        }
    }
    // a point on the old circle moves radially to radius `r` and height `z`
    let moved = |p: Vec3, r: f64, z: f64| o + axis * z + (p - o) * (r / radius);
    let sides = [(r1, z1), (r2, z2)];
    // new arcs, one per old arc and side
    let mut new_arcs: [HashMap<*const Edge, Arc<Edge>>; 2] = [HashMap::new(), HashMap::new()];
    for e in &rim {
        let Curve::Circle { frame, .. } = &e.curve else {
            return None;
        };
        for (k, &(r, z)) in sides.iter().enumerate() {
            let fr = Frame {
                o: frame.o + axis * z,
                ..*frame
            };
            new_arcs[k].insert(
                Arc::as_ptr(e),
                Arc::new(Edge::new(
                    Curve::Circle {
                        frame: fr,
                        radius: r,
                    },
                    moved(e.start, r, z),
                    moved(e.end, r, z),
                    e.same_sense(),
                )),
            );
        }
    }
    // other edges (seams) that end on the old circle follow the trimmed boundary
    let tol = 1e-7 * diag_of(part);
    let on_rim = |p: Vec3| {
        rim.iter()
            .any(|e| (e.start - p).length() < tol || (e.end - p).length() < tol)
    };
    let mut seams: Vec<HashMap<*const Edge, Arc<Edge>>> = vec![HashMap::new(), HashMap::new()];
    for (k, fi) in groups
        .iter()
        .enumerate()
        .filter(|(k, _)| far[*k].is_none())
        .flat_map(|(k, g)| g.iter().map(move |fi| (k, fi)))
    {
        let (r, z) = sides[k];
        for l in &part.faces[*fi].loops {
            for ce in &l.coedges {
                if is_rim(&ce.edge) {
                    continue;
                }
                let (s0, e0) = (ce.edge.start, ce.edge.end);
                let (at_start, at_end) = (on_rim(s0), on_rim(e0));
                if !at_start && !at_end {
                    continue;
                }
                let Curve::Line { .. } = ce.edge.curve else {
                    return None;
                };
                // a seam may only belong to faces of this side
                let foreign = part.faces.iter().enumerate().any(|(i, f)| {
                    !groups[k].contains(&i)
                        && f.loops
                            .iter()
                            .any(|l| l.coedges.iter().any(|c| Arc::ptr_eq(&c.edge, &ce.edge)))
                });
                if foreign {
                    return None;
                }
                if seams[k].contains_key(&Arc::as_ptr(&ce.edge)) {
                    continue;
                }
                let a = if at_start { moved(s0, r, z) } else { s0 };
                let b = if at_end { moved(e0, r, z) } else { e0 };
                seams[k].insert(
                    Arc::as_ptr(&ce.edge),
                    Arc::new(Edge::new(Curve::Line { o: a, dir: b - a }, a, b, true)),
                );
            }
        }
    }
    let ring = |k: usize| -> Option<Loop> {
        if let Some(coedges) = &far[k] {
            // (in the place of the side that goes)
            return Some(Loop {
                coedges: coedges.clone(),
            });
        }
        let arcs: Vec<Arc<Edge>> = rim
            .iter()
            .filter_map(|e| new_arcs[k].get(&Arc::as_ptr(e)).cloned())
            .collect();
        let mut coedges = chain_ring(&arcs)?;
        // the side face keeps running each arc its old way; the torus face, sharing it, runs
        // it the other way (so it lies left of its loops seen from outside, as faces do)
        let side = groups[k]
            .iter()
            .flat_map(|fi| part.faces[*fi].loops.iter())
            .flat_map(|l| l.coedges.iter())
            .find_map(|ce| {
                new_arcs[k]
                    .get(&Arc::as_ptr(&ce.edge))
                    .map(|a| (a.clone(), ce.forward))
            });
        if let Some((arc, forward)) = side {
            if coedges
                .iter()
                .any(|c| Arc::ptr_eq(&c.edge, &arc) && c.forward == forward)
            {
                coedges.reverse();
                for c in &mut coedges {
                    c.forward = !c.forward;
                }
            }
        }
        Some(Loop { coedges })
    };
    let surface = section.surface(cf, radius);
    let rim_face = Face {
        same_sense: section.same_sense(&surface, cf, radius),
        surface,
        loops: vec![ring(0)?, ring(1)?],
    };
    let mut out_faces: Vec<Face> = Vec::with_capacity(part.faces.len() + 1);
    let mut face_colors: Vec<Option<[f32; 3]>> = Vec::with_capacity(part.face_colors.len() + 1);
    for (fi, f) in part.faces.iter().enumerate() {
        let Some(k) = groups.iter().position(|g| g.contains(&fi)) else {
            out_faces.push(f.clone());
            face_colors.extend(part.face_colors.get(fi));
            continue;
        };
        if far[k].is_some() {
            continue;
        }
        face_colors.extend(part.face_colors.get(fi));
        out_faces.push(Face {
            surface: f.surface.clone(),
            same_sense: f.same_sense,
            loops: f
                .loops
                .iter()
                .map(|l| Loop {
                    coedges: l
                        .coedges
                        .iter()
                        .map(|ce| {
                            let key = Arc::as_ptr(&ce.edge);
                            let edge = new_arcs[k]
                                .get(&key)
                                .or_else(|| seams[k].get(&key))
                                .cloned()
                                .unwrap_or_else(|| ce.edge.clone());
                            CoEdge {
                                edge,
                                forward: ce.forward,
                            }
                        })
                        .collect(),
                })
                .collect(),
        });
    }
    out_faces.push(rim_face);
    if !face_colors.is_empty() {
        face_colors.push(None);
    }
    Some(Part {
        name: part.name.clone(),
        faces: out_faces,
        color: part.color,
        face_colors,
        names: Vec::new(),
        wires: Vec::new(),
    })
}

/// Round a circular arc edge (not a full ring) between two faces of revolution whose ends meet
/// planes that contain the axis (half pipes, sectors): the torus patch is bounded by the two
/// trimmed arcs and two fillet-profile arcs lying in the end planes, which lose the corner.
fn partial_arc_fillet(part: &Part, edge_index: usize, size: f64) -> Option<Part> {
    use crate::topo::{CoEdge, Face, Loop};
    let edges = part.edges();
    let edge = edges.get(edge_index)?;
    let Curve::Circle { frame: cf, radius } = &edge.curve else {
        return None;
    };
    let radius = *radius;
    if (edge.start - edge.end).length() < 1e-9 * radius {
        return None;
    }
    let uses = faces_of(part, edge);
    if uses.len() != 2 {
        return None;
    }
    let faces = [uses[0].0, uses[1].0];
    if faces[0] == faces[1] {
        return None;
    }
    let sec = circular_section(part, edge, cf, radius, faces).ok()?;
    let sgn = if sec.convex { 1.0 } else { -1.0 };
    let (c, p1, p2) = fillet_feet(&sec.curves[0], &sec.curves[1], sgn, size).ok()?;
    let (axis, o) = (sec.axis, cf.o);
    let rz = |m: [f64; 2]| (radius + m[0], m[1]);
    let sides = [rz(p1), rz(p2)];
    let (rc, zc) = rz(c);
    if sides.iter().any(|s| s.0 < 1e-6 * radius) || rc < 1e-6 * radius {
        return None;
    }
    let moved = |p: Vec3, r: f64, z: f64| o + axis * z + (p - o) * (r / radius);
    let tol = 1e-7 * diag_of(part);
    // the end planes: one extra face at each arc end, a plane through the axis
    let mut end_faces = [0usize; 2];
    for (n, pt) in [edge.start, edge.end].into_iter().enumerate() {
        let mut found = None;
        for (fi, f) in part.faces.iter().enumerate() {
            if faces.contains(&fi) {
                continue;
            }
            let touches = f.loops.iter().any(|l| {
                l.coedges
                    .iter()
                    .any(|c| (c.edge.start - pt).length() < tol || (c.edge.end - pt).length() < tol)
            });
            if !touches {
                continue;
            }
            if found.is_some() {
                return None;
            }
            found = Some(fi);
        }
        let fi = found?;
        let Surface::Plane(fr) = &part.faces[fi].surface else {
            return None;
        };
        if fr.z.dot(axis).abs() > 1e-9 || fr.z.dot(o - fr.o).abs() > tol.max(1e-9) {
            return None;
        }
        end_faces[n] = fi;
    }
    let at_end = |p: Vec3| -> Option<usize> {
        [edge.start, edge.end]
            .iter()
            .position(|e| (*e - p).length() < tol)
    };
    // trimmed arcs
    let new_arc = |r: f64, z: f64| {
        Arc::new(Edge::new(
            Curve::Circle {
                frame: Frame {
                    o: cf.o + axis * z,
                    ..*cf
                },
                radius: r,
            },
            moved(edge.start, r, z),
            moved(edge.end, r, z),
            edge.same_sense(),
        ))
    };
    let arcs = [
        new_arc(sides[0].0, sides[0].1),
        new_arc(sides[1].0, sides[1].1),
    ];
    // straight edges leaving the arc ends follow the trimmed boundary
    let mut seams: std::collections::HashMap<*const Edge, Arc<Edge>> = Default::default();
    for (k, &fi) in faces.iter().enumerate() {
        let (r, z) = sides[k];
        for l in &part.faces[fi].loops {
            for ce in &l.coedges {
                if Arc::ptr_eq(&ce.edge, edge) {
                    continue;
                }
                let (s0, e0) = (ce.edge.start, ce.edge.end);
                let (a_s, a_e) = (at_end(s0).is_some(), at_end(e0).is_some());
                if !a_s && !a_e {
                    continue;
                }
                let Curve::Line { .. } = ce.edge.curve else {
                    return None;
                };
                let a = if a_s { moved(s0, r, z) } else { s0 };
                let b = if a_e { moved(e0, r, z) } else { e0 };
                seams.entry(Arc::as_ptr(&ce.edge)).or_insert_with(|| {
                    Arc::new(Edge::new(Curve::Line { o: a, dir: b - a }, a, b, true))
                });
            }
        }
    }
    // profile arcs in the end planes
    let mut profile: Vec<Arc<Edge>> = Vec::new();
    for (n, pt) in [edge.start, edge.end].into_iter().enumerate() {
        let Surface::Plane(fr) = &part.faces[end_faces[n]].surface else {
            return None;
        };
        let (x0, x1) = (
            moved(pt, sides[0].0, sides[0].1),
            moved(pt, sides[1].0, sides[1].1),
        );
        let ce = moved(pt, rc, zc);
        let sgn_n = if (x0 - ce).cross(x1 - ce).dot(fr.z) >= 0.0 {
            1.0
        } else {
            -1.0
        };
        profile.push(Arc::new(Edge::new(
            Curve::Circle {
                frame: Frame::new(ce, fr.z * sgn_n, x0 - ce),
                radius: size,
            },
            x0,
            x1,
            true,
        )));
    }
    let build = |flip: bool| -> Option<Part> {
        let mut out_faces: Vec<Face> = Vec::with_capacity(part.faces.len() + 1);
        for (fi, f) in part.faces.iter().enumerate() {
            let k = faces.iter().position(|g| *g == fi);
            let ens: Vec<usize> = (0..2).filter(|&n| end_faces[n] == fi).collect();
            let mut loops = Vec::new();
            for l in &f.loops {
                let mut cos: Vec<CoEdge> = Vec::new();
                for ce in &l.coedges {
                    let key = Arc::as_ptr(&ce.edge);
                    let edge2 = if let Some(k) = k {
                        if Arc::ptr_eq(&ce.edge, edge) {
                            arcs[k].clone()
                        } else {
                            seams.get(&key).cloned().unwrap_or_else(|| ce.edge.clone())
                        }
                    } else {
                        seams.get(&key).cloned().unwrap_or_else(|| ce.edge.clone())
                    };
                    cos.push(CoEdge {
                        edge: edge2,
                        forward: ce.forward,
                    });
                }
                if !ens.is_empty() {
                    // insert the profile arcs where the loop passes the old corners
                    let m = l.coedges.len();
                    let mut with: Vec<CoEdge> = Vec::with_capacity(m + 2);
                    for (i, cur) in cos.iter().enumerate().take(m) {
                        with.push(cur.clone());
                        let old = &l.coedges[i];
                        let old_end = if old.forward {
                            old.edge.end
                        } else {
                            old.edge.start
                        };
                        for &n in &ens {
                            let pt = [edge.start, edge.end][n];
                            if (old_end - pt).length() < tol {
                                let new_end = if cur.forward {
                                    cur.edge.end
                                } else {
                                    cur.edge.start
                                };
                                let to_first = (new_end - profile[n].start).length()
                                    < (new_end - profile[n].end).length();
                                with.push(CoEdge {
                                    edge: profile[n].clone(),
                                    forward: to_first,
                                });
                            }
                        }
                    }
                    cos = with;
                }
                loops.push(Loop { coedges: cos });
            }
            out_faces.push(Face {
                surface: f.surface.clone(),
                same_sense: f.same_sense,
                loops,
            });
        }
        let mut ring = vec![
            CoEdge {
                edge: arcs[0].clone(),
                forward: true,
            },
            CoEdge {
                edge: profile[1].clone(),
                forward: true,
            },
            CoEdge {
                edge: arcs[1].clone(),
                forward: false,
            },
            CoEdge {
                edge: profile[0].clone(),
                forward: false,
            },
        ];
        if flip {
            ring.reverse();
            for c in &mut ring {
                c.forward = !c.forward;
            }
        }
        out_faces.push(Face {
            surface: Surface::Torus {
                frame: Frame::new(o + axis * zc, axis, sec.radial),
                major: rc,
                minor: size,
            },
            same_sense: sec.convex,
            loops: vec![Loop { coedges: ring }],
        });
        let mut face_colors = part.face_colors.clone();
        if !face_colors.is_empty() {
            face_colors.push(None);
        }
        Some(Part {
            name: part.name.clone(),
            faces: out_faces,
            color: part.color,
            face_colors,
            names: Vec::new(),
            wires: Vec::new(),
        })
    };
    // the loop direction of the torus patch follows from the outcome: keep the one that closes
    let (m0, _) = crate::tess::tessellate_part(part, &crate::tess::TessParams::for_part(part));
    let v0 = m0.signed_volume();
    for flip in [false, true] {
        let cand = build(flip)?;
        let (mut m, rep) =
            crate::tess::tessellate_part(&cand, &crate::tess::TessParams::for_part(&cand));
        let v = m.signed_volume();
        m.weld(1e-6 * diag_of(part));
        let right_way = if sec.convex { v < v0 } else { v > v0 };
        if rep.failed_faces == 0
            && m.is_watertight()
            && right_way
            && (v - v0).abs() < 0.2 * v0.abs()
        {
            return Some(cand);
        }
    }
    None
}

/// Cutter for a full circular edge between two faces of revolution about the circle's axis
/// (plane, cylinder, cone): the meridian section of the fillet revolved about the axis.
fn general_circular_cutter(
    part: &Part,
    edge: &Arc<Edge>,
    cf: &Frame,
    radius: f64,
    faces: [usize; 2],
    size: f64,
    chamfer: bool,
) -> Result<Cutter, FilletError> {
    if chamfer {
        return Err(FilletError::NotBetweenPlanes);
    }
    let sec = circular_section(part, edge, cf, radius, faces)?;
    let (radial, axis, convex) = (sec.radial, sec.axis, sec.convex);
    let sgn = if convex { 1.0 } else { -1.0 };
    let profile = curved_profile(&sec.curves[0], &sec.curves[1], sgn, size, 0.1 * size)?;
    // meridian coordinates → (r, z): shift by the circle radius
    let profile = profile.translated([radius, 0.0]);
    // a revolved profile must stay off the axis
    let min_r = profile
        .outer
        .segs
        .iter()
        .flat_map(|sg| match *sg {
            Seg2::Line { a, b } => vec![a[0], b[0]],
            Seg2::Arc { center, r, a0, a1 } => (0..=24)
                .map(|k| center[0] + r * (a0 + (a1 - a0) * k as f64 / 24.0).cos())
                .collect(),
        })
        .fold(f64::MAX, f64::min);
    if min_r <= 1e-6 * radius {
        return Err(FilletError::BadSize);
    }
    let pf = Frame {
        o: cf.o,
        x: radial,
        y: axis,
        z: radial.cross(axis),
    };
    let cutter = revolve(&profile, &pf, ProfileAxis::Y, std::f64::consts::TAU)
        .map_err(|_| FilletError::Degenerate)?;
    Ok(Cutter {
        part: cutter,
        add: !convex,
    })
}

/// Cutter for a full circular edge between a plane and a coaxial cylinder (the rim of a boss,
/// hole or cup): the 2D corner profile revolved about the common axis.
fn circular_cutter(
    part: &Part,
    edge: &Arc<Edge>,
    cf: &Frame,
    radius: f64,
    size: f64,
    chamfer: bool,
) -> Result<Cutter, FilletError> {
    if (edge.start - edge.end).length() > 1e-9 * radius.max(1.0) {
        return Err(FilletError::NotStraight); // partial arcs are not supported
    }
    let uses = faces_of(part, edge);
    let [(f1, _), (f2, _)] = uses.as_slice() else {
        return Err(FilletError::NotBetweenPlanes);
    };
    let axis = cf.z;
    let (mut plane, mut cyl) = (None, None);
    for fi in [*f1, *f2] {
        let face = &part.faces[fi];
        match &face.surface {
            Surface::Plane(fr) if fr.z.cross(axis).length() < 1e-9 => plane = Some((fi, fr, face)),
            Surface::Cylinder { frame, radius: r }
                if (r - radius).abs() < 1e-9 * radius.max(1.0)
                    && frame.z.cross(axis).length() < 1e-9
                    && (cf.o - frame.o).cross(axis).length() < 1e-9 * radius.max(1.0) =>
            {
                cyl = Some((fi, face))
            }
            _ => {}
        }
    }
    let (Some((pfi, pfr, pface)), Some((_, cface))) = (plane, cyl) else {
        return general_circular_cutter(part, edge, cf, radius, [*f1, *f2], size, chamfer);
    };
    // everything is expressed with y = outward plane normal, x = radial reference
    let np = pfr.z * if pface.same_sense { 1.0 } else { -1.0 };
    let radial = (edge.start - cf.o) / radius;
    let q = if cface.same_sense { 1.0 } else { -1.0 }; // outward normal = q · radial
                                                       // which side of the plane does the cylinder face extend to?
    let height = cface
        .loops
        .iter()
        .flat_map(|l| l.polyline(radius * 1e-2))
        .map(|p| (p - cf.o).dot(np))
        .fold(0.0_f64, |m, h| if h.abs() > m.abs() { h } else { m });
    if height.abs() < 1e-9 * radius.max(1.0) {
        return Err(FilletError::Degenerate);
    }
    let convex = height < 0.0;
    let t = size;
    let pf = Frame {
        o: cf.o,
        x: radial,
        y: np,
        z: radial.cross(np),
    };
    // (radial offset into the empty/material side, height) → (r, z)
    let sign = if convex { -q } else { q };
    let to_rz = |rho: f64, z: f64| [radius + sign * rho, z];
    let mut segs: Vec<Seg2> = Vec::new();
    let min_r;
    let mut above = None;
    if convex {
        // overhang into the air keeps the cutter off the original faces
        let m = 0.1 * size;
        let pts = [
            to_rz(-m, m),
            to_rz(t, m),
            to_rz(t, 0.0),
            to_rz(0.0, -t),
            to_rz(-m, -t),
        ];
        min_r = pts.iter().map(|p| p[0]).fold(f64::MAX, f64::min);
        segs.push(Seg2::Line {
            a: pts[0],
            b: pts[1],
        });
        segs.push(Seg2::Line {
            a: pts[1],
            b: pts[2],
        });
        if chamfer {
            segs.push(Seg2::Line {
                a: pts[2],
                b: pts[3],
            });
        } else {
            let c = to_rz(t, -t);
            let ang = |p: [f64; 2]| (p[1] - c[1]).atan2(p[0] - c[0]);
            segs.push(arc_between(c, t, ang(pts[2]), ang(pts[3])));
        }
        segs.push(Seg2::Line {
            a: pts[3],
            b: pts[4],
        });
        segs.push(Seg2::Line {
            a: pts[4],
            b: pts[0],
        });
    } else {
        let pts = [to_rz(0.0, 0.0), to_rz(t, 0.0), to_rz(0.0, t)];
        min_r = pts.iter().map(|p| p[0]).fold(f64::MAX, f64::min);
        above = above_the_face(part, pfi, edge, &pf, [radius, sign * size]);
        if above.is_some() {
            // (sunk into both faces a little: it ends in walls there, in no tips)
            let deep = 0.25 * size;
            let ends = [to_rz(-deep, -deep), to_rz(t, -deep), pts[1]];
            for w in ends.windows(2) {
                segs.push(Seg2::Line { a: w[0], b: w[1] });
            }
        } else {
            segs.push(Seg2::Line {
                a: pts[0],
                b: pts[1],
            });
        }
        if chamfer {
            segs.push(Seg2::Line {
                a: pts[1],
                b: pts[2],
            });
        } else {
            let c = to_rz(t, t);
            let ang = |p: [f64; 2]| (p[1] - c[1]).atan2(p[0] - c[0]);
            segs.push(arc_between(c, t, ang(pts[1]), ang(pts[2])));
        }
        let back = match segs[0] {
            Seg2::Line { a, .. } if above.is_some() => vec![pts[2], [a[0], pts[2][1]], a],
            _ => vec![pts[2], pts[0]],
        };
        for w in back.windows(2) {
            segs.push(Seg2::Line { a: w[0], b: w[1] });
        }
    }
    let least = |s: &Seg2| match s {
        Seg2::Line { a, b } => a[0].min(b[0]),
        Seg2::Arc { .. } => f64::MAX,
    };
    let min_r = segs.iter().map(least).fold(min_r, f64::min);
    if min_r <= 1e-6 * radius {
        return Err(FilletError::BadSize);
    }
    let profile = Profile {
        outer: Loop2 { segs },
        holes: vec![],
    };
    let mut cutter = revolve(&profile, &pf, ProfileAxis::Y, std::f64::consts::TAU)
        .map_err(|_| FilletError::Degenerate)?;
    if let Some(above) = above {
        cutter = boolean(&cutter, &above, BoolOp::Intersect).map_err(FilletError::Boolean)?;
    }
    Ok(Cutter {
        part: cutter,
        add: !convex,
    })
}

/// What lies right above the flat `face`, a little deeper too, when the ring filled in along
/// its circular border `edge` (from the radius `r` on by `wide`, in the frame `at`: `y` up)
/// would reach over another border of the face: over a pocket beside a boss, or past the
/// plate's side. Such a ring ends there, level with the pocket's wall; hung over it, it would
/// end in an edge of no thickness.
fn above_the_face(
    part: &Part,
    face: usize,
    edge: &Arc<Edge>,
    at: &Frame,
    [r, wide]: [f64; 2],
) -> Option<Part> {
    let (lo, hi) = (r.min(r + wide), r.max(r + wide));
    let tiny = 1e-6 * hi;
    let own = |l: &crate::topo::Loop| l.coedges.iter().any(|c| Arc::ptr_eq(&c.edge, edge));
    let f = &part.faces[face];
    let mine = f.loops.iter().position(own)?;
    let mut over = false;
    for (k, l) in f.loops.iter().enumerate() {
        let line = l.polyline(1e-2 * hi);
        let far = |p: Vec3| {
            let d = p - at.o;
            (d - at.y * d.dot(at.y)).length()
        };
        let reaches = line.windows(2).any(|w| {
            let step = w[1] - w[0];
            let x = (at.o - w[0]).dot(step) / step.dot(step).max(1e-300);
            let near = far(w[0] + step * x.clamp(0.0, 1.0));
            let most = far(w[0]).max(far(w[1]));
            near < hi - tiny && most > lo + tiny
        });
        over |= k != mine && reaches;
    }
    if !over {
        return None;
    }
    let (frame, mut loops) = crate::plastic::face_loops(part, face)?;
    let c = frame.local(at.o);
    if wide > 0.0 {
        // (a boss: its own outline goes, the ring lies all round it)
        loops.remove(mine);
    } else {
        loops[mine] = crate::profile::circle_loop([c.x, c.y], r + wide.abs(), true);
    }
    let most = |l: &Loop2| l.signed_area().abs();
    let outer = (0..loops.len()).max_by(|a, b| most(&loops[*a]).total_cmp(&most(&loops[*b])))?;
    let outer = loops.remove(outer);
    let profile = Profile {
        outer,
        holes: loops,
    };
    let up = frame.z.dot(at.y).signum();
    let deep = 0.5 * wide.abs();
    let from = Frame {
        o: frame.o - at.y * deep,
        ..frame
    };
    extrude(&profile, &from, up * (deep + 1.5 * wide.abs())).ok()
}

/// Shorter arc around `c` from angle `a0` to angle `a1`.
fn arc_between(c: [f64; 2], r: f64, a0: f64, a1: f64) -> Seg2 {
    use std::f64::consts::{PI, TAU};
    let mut delta = a1 - a0;
    while delta > PI {
        delta -= TAU;
    }
    while delta < -PI {
        delta += TAU;
    }
    Seg2::Arc {
        center: c,
        r,
        a0,
        a1: a0 + delta,
    }
}

pub fn edge_cutter(
    part: &Part,
    edge_index: usize,
    size: f64,
    chamfer: bool,
) -> Result<Cutter, FilletError> {
    edge_cutter_var(part, edge_index, size, None, chamfer)
}

/// Like [`edge_cutter`] with a size that varies linearly from `size` at the edge start to
/// `size_end` at its end (straight edges only).
pub fn edge_cutter_var(
    part: &Part,
    edge_index: usize,
    size: f64,
    size_end: Option<f64>,
    chamfer: bool,
) -> Result<Cutter, FilletError> {
    edge_cutter_opts(
        part,
        edge_index,
        size,
        size_end,
        chamfer,
        None,
        1.0,
        Ends::Chain,
    )
}

/// Section of the cutter for a fillet (radius `size`) or chamfer (leg `size`) of an edge between
/// two planes, around the edge point: `n` are the faces' outward normals there, `u` the directions
/// into each face away from the edge, `to2` maps a vector from the edge point to section
/// coordinates. The legs are pushed off the faces by `pm`, away from the material for a removed
/// (convex) section and into it for an added one: coplanar contact is fragile for faces that are
/// not axis aligned.
#[allow(clippy::too_many_arguments)]
fn planar_section(
    n: [Vec3; 2],
    u: [Vec3; 2],
    convex: bool,
    size: f64,
    chamfer: bool,
    legs: Option<Legs>,
    pm: f64,
    to2: &dyn Fn(Vec3) -> [f64; 2],
) -> Result<Profile, FilletError> {
    let [n1, n2] = n;
    let [u1, u2] = u;
    let phi = u1.dot(u2).clamp(-1.0, 1.0).acos();
    let t = if chamfer {
        size
    } else {
        size / (phi / 2.0).tan()
    };
    let [k1, k2] = match legs {
        Some(legs) => legs.shares(phi).ok_or(FilletError::BadSize)?,
        None => [1.0; 2],
    };
    let (p1, p2) = (to2(u1 * (t * k1)), to2(u2 * (t * k2)));
    let sgn = if convex { 1.0 } else { -1.0 };
    let (v1, v2) = (to2(n1), to2(n2));
    let (l1, l2) = (to2(u1), to2(u2));
    let off1 = [sgn * pm * v1[0], sgn * pm * v1[1]];
    let off2 = [sgn * pm * v2[0], sgn * pm * v2[1]];
    // intersection of the two shifted leg lines: a·l1 - b·l2 = off2 - off1
    let rhs = [off2[0] - off1[0], off2[1] - off1[1]];
    let det = l1[0] * (-l2[1]) - (-l2[0]) * l1[1];
    if det.abs() < 1e-9 {
        return Err(FilletError::Degenerate);
    }
    let a = (rhs[0] * (-l2[1]) - (-l2[0]) * rhs[1]) / det;
    let corner = [off1[0] + a * l1[0], off1[1] + a * l1[1]];
    let b1 = [p1[0] + off1[0], p1[1] + off1[1]];
    let b2 = [p2[0] + off2[0], p2[1] + off2[1]];
    let mut segs = vec![Seg2::Line { a: corner, b: b1 }, Seg2::Line { a: b1, b: p1 }];
    if chamfer {
        segs.push(Seg2::Line { a: p1, b: p2 });
    } else {
        let bis = (u1 + u2) / (u1 + u2).length();
        let c = to2(bis * (size / (phi / 2.0).sin()));
        let ang = |p: [f64; 2]| (p[1] - c[1]).atan2(p[0] - c[0]);
        let a1 = ang(p1);
        let mut delta = ang(p2) - a1;
        while delta > std::f64::consts::PI {
            delta -= std::f64::consts::TAU;
        }
        while delta < -std::f64::consts::PI {
            delta += std::f64::consts::TAU;
        }
        segs.push(Seg2::Arc {
            center: c,
            r: size,
            a0: a1,
            a1: a1 + delta,
        });
    }
    segs.push(Seg2::Line { a: p2, b: b2 });
    segs.push(Seg2::Line { a: b2, b: corner });
    Ok(Profile {
        outer: Loop2 { segs },
        holes: vec![],
    })
}

/// [`edge_cutter_var`] with the clearance of the cutter from the faces (and its overhang at
/// the ends) scaled by `leg_factor`; a different clearance can avoid a degenerate boolean.
#[allow(clippy::too_many_arguments)]
fn edge_cutter_opts(
    part: &Part,
    edge_index: usize,
    size: f64,
    size_end: Option<f64>,
    chamfer: bool,
    legs: Option<Legs>,
    leg_factor: f64,
    ends: Ends,
) -> Result<Cutter, FilletError> {
    if size <= 0.0 || !size.is_finite() || size_end.is_some_and(|e| e <= 0.0 || !e.is_finite()) {
        return Err(FilletError::BadSize);
    }
    let edges = part.edges();
    let edge = edges.get(edge_index).ok_or(FilletError::NoSuchEdge)?;
    if let Curve::Circle { frame, radius } = &edge.curve {
        if size_end.is_some() {
            return Err(FilletError::NotStraight);
        }
        if legs.is_some() {
            return free::free_cutter(part, edge, size, chamfer, legs, leg_factor);
        }
        return match circular_cutter(part, edge, frame, *radius, size, chamfer) {
            // a partial arc: roll the ball along it instead
            Err(FilletError::NotStraight) => {
                free::free_cutter(part, edge, size, chamfer, legs, leg_factor)
            }
            // a chamfer of a rim beside a cone or a sphere
            Err(FilletError::NotBetweenPlanes) if chamfer => {
                free::free_cutter(part, edge, size, chamfer, legs, leg_factor)
            }
            other => other,
        };
    }
    if !matches!(edge.curve, Curve::Line { .. }) {
        if size_end.is_some() {
            return Err(FilletError::NotStraight);
        }
        return free::free_cutter(part, edge, size, chamfer, legs, leg_factor);
    }
    let uses = faces_of(part, edge);
    let [(f1, fw1), (f2, fw2)] = uses.as_slice() else {
        return Err(FilletError::NotBetweenPlanes);
    };
    if f1 == f2 {
        return Err(FilletError::NotBetweenPlanes);
    }
    let span = edge.end - edge.start;
    let len = span.length();
    if len < 1e-9 {
        return Err(FilletError::Degenerate);
    }
    let d = span / len;
    let (Some((n1, c1)), Some((n2, c2))) = (
        face_at_edge(part, *f1, edge.start, d),
        face_at_edge(part, *f2, edge.start, d),
    ) else {
        // a face the planar/parallel-cylinder machinery cannot describe: roll the ball on the
        // true surfaces
        if size_end.is_some() {
            return Err(FilletError::NotBetweenPlanes);
        }
        return free::free_cutter(part, edge, size, chamfer, legs, leg_factor);
    };
    if chamfer && size_end.is_none() && (c1.is_some() || c2.is_some()) {
        return free::free_cutter(part, edge, size, chamfer, legs, leg_factor);
    }
    let (e1, e2) = (if *fw1 { d } else { -d }, if *fw2 { d } else { -d });
    let convex = n1.cross(n2).dot(e1) > 0.0;
    // directions into each face, away from the edge
    let unit = |v: Vec3| v / v.length();
    let (u1, u2) = (unit(n1.cross(e1)), unit(n2.cross(e2)));
    let cos_phi = u1.dot(u2).clamp(-1.0, 1.0);
    let phi = cos_phi.acos();
    if !(0.02..=std::f64::consts::PI - 0.02).contains(&phi) {
        return Err(FilletError::Degenerate);
    }
    let start = edge.start;
    let big = size.max(size_end.unwrap_or(size));

    // Removed (convex) prisms overhang the ends slightly; added (concave) prisms stay flush.
    let margin = if convex { 0.1 * leg_factor * big } else { 0.0 };
    // At an end closed by a third face that is not square to the edge (a bevel or a round
    // made before), the prism is ended on that face's plane below; it must reach that plane
    // over its whole section, or the corner keeps a step where the two cuts should meet in a
    // mitre: it runs on past the end until it does
    let reach = 1.5 * big * (1.0 + 0.1 * leg_factor) * (1.0 + 1.0 / (0.5 * phi).tan());
    let deep = if chamfer {
        big
    } else {
        big / (0.5 * phi).tan()
    };
    let run_on = |v: Vec3, outward: Vec3| -> f64 {
        // (one of a chain's edges goes on into the next one's cutter)
        if ends != Ends::Chain {
            match past_the_end(part, edge, v, outward, [u1, u2], deep, [chamfer, convex]) {
                Past::Lip(far) if size_end.is_none() && ends == Ends::Through => {
                    return far + 0.1 * leg_factor * big;
                }
                Past::Lip(_) | Past::Solid => return 0.0,
                Past::Open => {}
            }
        }
        if !convex || size_end.is_some() {
            return margin;
        }
        match third_face_normal(part, v, d, [*f1, *f2]) {
            // (one that leans back over the edge too: what is under it is cut as far as its plane)
            Some(n3) if n3.dot(d).abs() < 1.0 - 1e-6 && n3.dot(outward).abs() > 1e-6 => {
                let side = (n3 - d * n3.dot(d)).length();
                (margin + reach * side / n3.dot(outward).abs()).clamp(margin, 20.0 * big)
            }
            _ => margin,
        }
    };
    let (run0, run1) = (run_on(edge.start, d * -1.0), run_on(edge.end, d));
    let frame = Frame::new(start - d * run0, d, u1);
    let local = |p: Vec3| {
        let l = frame.local(p);
        [l.x, l.y]
    };
    let dir2 = |v: Vec3| [v.dot(frame.x), v.dot(frame.y)];
    // The 2D section of the cutter for a fillet / chamfer of the given size, in `frame`
    let profile_for = |size: f64| -> Result<Profile, FilletError> {
        if c1.is_some() || c2.is_some() {
            if chamfer {
                return Err(FilletError::NotBetweenPlanes);
            }
            let curve = |n: Vec3, c: Option<(Vec3, f64, f64)>| match c {
                None => Curve2::Line { n: dir2(n) },
                Some((o, r, q)) => Curve2::Circle { o: local(o), r, q },
            };
            return curved_profile(
                &curve(n1, c1),
                &curve(n2, c2),
                if convex { 1.0 } else { -1.0 },
                size,
                0.1 * leg_factor * size,
            );
        }
        planar_section(
            [n1, n2],
            [u1, u2],
            convex,
            size,
            chamfer,
            legs,
            0.1 * leg_factor * size,
            &dir2,
        )
    };
    let mut cutter = match size_end {
        None => extrude(&profile_for(size)?, &frame, len + run0 + run1)
            .map_err(|_| FilletError::Degenerate)?,
        Some(end) => {
            // size at the overhanging ends: the linear ramp extended by the margin
            let at = |s: f64| (size + (end - size) * s / len).max(1e-6 * size);
            let far = Frame {
                o: frame.o + d * (len + run0 + run1),
                ..frame
            };
            crate::loft::loft(
                &profile_for(at(-run0))?,
                &frame,
                &profile_for(at(len + run1))?,
                &far,
            )
            .map_err(|_| FilletError::Degenerate)?
        }
    };
    if convex {
        // at a vertex whose third face is not square to the edge, the overhang would bite into
        // that face: end the prism on that face's plane (pushed out by the margin) instead
        for (v, outward) in [(edge.start, d * -1.0), (edge.end, d)] {
            if let Some(n3) = third_face_normal(part, v, d, [*f1, *f2]) {
                // only a face that closes the edge end (its outward normal points past the
                // end) limits the prism; one that continues alongside must not clip it
                if n3.dot(d).abs() < 1.0 - 1e-6 && n3.dot(outward) > 1e-6 {
                    cutter = clip_half_space(&cutter, v, n3, margin, diag_of(part))?;
                } else if n3.dot(outward) < -1e-6 {
                    // the edge rises out of that face (a mixed vertex: the face meets the
                    // other two faces in concave edges): the overhang would dig into it, so
                    // end the prism flush on its plane
                    cutter = clip_half_space(&cutter, v, n3 * -1.0, 0.0, diag_of(part))?;
                }
            }
        }
    }
    Ok(Cutter {
        part: cutter,
        add: !convex,
    })
}

/// Axis point, radius and `q` (+1 material inside the cylinder, -1 outside).
type CylinderInfo = (Vec3, f64, f64);

/// Outward normal of face `fi` at the edge point `s`, and for a cylinder parallel to the edge
/// direction `d` its (axis point, radius, ±1 = material inside / outside the cylinder).
fn face_at_edge(part: &Part, fi: usize, s: Vec3, d: Vec3) -> Option<(Vec3, Option<CylinderInfo>)> {
    let face = &part.faces[fi];
    match &face.surface {
        Surface::Plane(fr) => Some((fr.z * if face.same_sense { 1.0 } else { -1.0 }, None)),
        Surface::Cylinder { frame, radius } if frame.z.cross(d).length() < 1e-9 => {
            let rel = s - frame.o;
            let radial = rel - frame.z * rel.dot(frame.z);
            if (radial.length() - radius).abs() > 1e-6 * radius.max(1.0) {
                return None;
            }
            let q = if face.same_sense { 1.0 } else { -1.0 };
            Some((radial * (q / radial.length()), Some((frame.o, *radius, q))))
        }
        _ => None,
    }
}

/// A face seen in the section plane of the edge: a line through the origin or a circle.
#[derive(Clone, Copy)]
enum Curve2 {
    /// Line through the origin with outward normal `n`.
    Line { n: [f64; 2] },
    /// Circle; `q = +1` when the material is inside.
    Circle { o: [f64; 2], r: f64, q: f64 },
}

/// Points at signed offset `off` from the curve towards its outward side.
fn offset_curve(c: Curve2, off: f64) -> Curve2Off {
    match c {
        Curve2::Line { n } => Curve2Off::Line { n, c: off },
        Curve2::Circle { o, r, q } => Curve2Off::Circle {
            o,
            r: (r + q * off).abs(),
        },
    }
}

#[derive(Clone, Copy)]
enum Curve2Off {
    /// `n·p = c`
    Line {
        n: [f64; 2],
        c: f64,
    },
    Circle {
        o: [f64; 2],
        r: f64,
    },
}

fn dot2(a: [f64; 2], b: [f64; 2]) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}

/// Intersections of two offset curves.
fn intersect2(a: Curve2Off, b: Curve2Off) -> Vec<[f64; 2]> {
    use Curve2Off::{Circle, Line};
    let line_circle = |n: [f64; 2], c: f64, o: [f64; 2], r: f64| {
        // foot of the circle centre on the line, then ± along the line
        let dist = dot2(n, o) - c;
        let h2 = r * r - dist * dist;
        if h2 < 0.0 {
            return Vec::new();
        }
        let foot = [o[0] - n[0] * dist, o[1] - n[1] * dist];
        let t = [-n[1], n[0]];
        let h = h2.sqrt();
        vec![
            [foot[0] + t[0] * h, foot[1] + t[1] * h],
            [foot[0] - t[0] * h, foot[1] - t[1] * h],
        ]
    };
    match (a, b) {
        (Line { n: n1, c: c1 }, Line { n: n2, c: c2 }) => {
            let det = n1[0] * n2[1] - n1[1] * n2[0];
            if det.abs() < 1e-12 {
                return Vec::new();
            }
            vec![[
                (c1 * n2[1] - c2 * n1[1]) / det,
                (n1[0] * c2 - n2[0] * c1) / det,
            ]]
        }
        (Line { n, c }, Circle { o, r }) | (Circle { o, r }, Line { n, c }) => {
            line_circle(n, c, o, r)
        }
        (Circle { o: o1, r: r1 }, Circle { o: o2, r: r2 }) => {
            let dv = [o2[0] - o1[0], o2[1] - o1[1]];
            let dd = dot2(dv, dv).sqrt();
            if dd < 1e-12 || dd > r1 + r2 || dd < (r1 - r2).abs() {
                return Vec::new();
            }
            let x = (dd * dd + r1 * r1 - r2 * r2) / (2.0 * dd);
            let h = (r1 * r1 - x * x).max(0.0).sqrt();
            let u = [dv[0] / dd, dv[1] / dd];
            let m = [o1[0] + u[0] * x, o1[1] + u[1] * x];
            vec![
                [m[0] - u[1] * h, m[1] + u[0] * h],
                [m[0] + u[1] * h, m[1] - u[0] * h],
            ]
        }
    }
}

fn nearest_to_origin(pts: Vec<[f64; 2]>) -> Option<[f64; 2]> {
    pts.into_iter()
        .min_by(|a, b| dot2(*a, *a).total_cmp(&dot2(*b, *b)))
}

/// Segment of curve `c` (shifted outwards by `shift`) between two points on it.
fn leg(c: Curve2, shift: f64, a: [f64; 2], b: [f64; 2]) -> Seg2 {
    match c {
        Curve2::Line { .. } => Seg2::Line { a, b },
        Curve2::Circle { o, r, q } => {
            let rr = (r + q * shift).abs();
            let ang = |p: [f64; 2]| (p[1] - o[1]).atan2(p[0] - o[0]);
            let (a0, a1) = (ang(a), ang(b));
            let mut delta = a1 - a0;
            while delta > std::f64::consts::PI {
                delta -= std::f64::consts::TAU;
            }
            while delta < -std::f64::consts::PI {
                delta += std::f64::consts::TAU;
            }
            Seg2::Arc {
                center: o,
                r: rr,
                a0,
                a1: a0 + delta,
            }
        }
    }
}

/// Fillet centre and the two tangent points in the section plane.
type FilletFeet = ([f64; 2], [f64; 2], [f64; 2]);

/// Fillet centre and the two tangent points for a fillet of radius `size` between curves `a` and
/// `b` (`sgn = +1`: centre inside the material, `-1`: outside).
fn fillet_feet(a: &Curve2, b: &Curve2, sgn: f64, size: f64) -> Result<FilletFeet, FilletError> {
    let centre = nearest_to_origin(intersect2(
        offset_curve(*a, -sgn * size),
        offset_curve(*b, -sgn * size),
    ))
    .ok_or(FilletError::Degenerate)?;
    let foot = |c: &Curve2| match *c {
        Curve2::Line { n } => {
            let d = dot2(n, centre);
            [centre[0] - n[0] * d, centre[1] - n[1] * d]
        }
        Curve2::Circle { o, r, .. } => {
            let v = [centre[0] - o[0], centre[1] - o[1]];
            let l = dot2(v, v).sqrt();
            [o[0] + v[0] * r / l, o[1] + v[1] * r / l]
        }
    };
    Ok((centre, foot(a), foot(b)))
}

/// Cutter section for a fillet between two faces that are lines or circles in the section
/// plane (`sgn = +1` convex: material removed; `-1` concave: material added).
fn curved_profile(
    a: &Curve2,
    b: &Curve2,
    sgn: f64,
    size: f64,
    pm: f64,
) -> Result<Profile, FilletError> {
    let (centre, p1, p2) = fillet_feet(a, b, sgn, size)?;
    // legs pushed off the faces by `pm` (outwards when removing, inwards when adding)
    let corner = nearest_to_origin(intersect2(
        offset_curve(*a, sgn * pm),
        offset_curve(*b, sgn * pm),
    ))
    .ok_or(FilletError::Degenerate)?;
    let push = |c: &Curve2, p: [f64; 2]| match *c {
        Curve2::Line { n } => [p[0] + sgn * pm * n[0], p[1] + sgn * pm * n[1]],
        Curve2::Circle { o, r, q } => {
            let v = [p[0] - o[0], p[1] - o[1]];
            let l = dot2(v, v).sqrt();
            let rr = (r + q * sgn * pm).abs();
            [o[0] + v[0] * rr / l, o[1] + v[1] * rr / l]
        }
    };
    let (b1, b2) = (push(a, p1), push(b, p2));
    let ang = |p: [f64; 2]| (p[1] - centre[1]).atan2(p[0] - centre[0]);
    let a1 = ang(p1);
    let mut delta = ang(p2) - a1;
    while delta > std::f64::consts::PI {
        delta -= std::f64::consts::TAU;
    }
    while delta < -std::f64::consts::PI {
        delta += std::f64::consts::TAU;
    }
    let segs = vec![
        leg(*a, sgn * pm, corner, b1),
        Seg2::Line { a: b1, b: p1 },
        Seg2::Arc {
            center: centre,
            r: size,
            a0: a1,
            a1: a1 + delta,
        },
        Seg2::Line { a: p2, b: b2 },
        leg(*b, sgn * pm, b2, corner),
    ];
    Ok(Profile {
        outer: Loop2 { segs },
        holes: vec![],
    })
}

/// How much of a cutter's hidden sides (see [`check::cutter_shows`]) may show at most: a corner
/// where its flat end meets a curved face, and no strip along it.
const SHOWS: f64 = 0.05;

/// Whether what the fillets try is told (NURBIX_FILLET_TRACE set).
fn trace() -> bool {
    std::env::var_os("NURBIX_FILLET_TRACE").is_some()
}

/// Which way made a fillet, told with NURBIX_FILLET_TRACE set.
fn made_by(way: &str) {
    if trace() {
        eprintln!("fillet: made by {way}");
    }
}

fn diag_of(part: &Part) -> f64 {
    part.bounds()
        .map_or(1.0, |(lo, hi)| (hi - lo).length().max(1e-9))
}

/// Outward normal at `v` of the one face (besides `skip`) that has a corner there: a plane, or
/// a curved face that closes an edge arriving along `d` (not one that goes on beside it).
fn third_face_normal(part: &Part, v: Vec3, d: Vec3, skip: [usize; 2]) -> Option<Vec3> {
    let tol = 1e-7 * diag_of(part);
    let mut found: Option<Vec3> = None;
    for (fi, f) in part.faces.iter().enumerate() {
        if skip.contains(&fi) {
            continue;
        }
        let touches = f.loops.iter().any(|l| {
            l.coedges
                .iter()
                .any(|c| (c.edge.start - v).length() < tol || (c.edge.end - v).length() < tol)
        });
        if !touches {
            continue;
        }
        let n = match &f.surface {
            Surface::Plane(fr) => fr.z * if f.same_sense { 1.0 } else { -1.0 },
            _ => {
                let (_, n) = free::foot(part, fi, v, &mut None);
                if n.dot(d).abs() < 0.1 * d.length() {
                    return None;
                }
                n
            }
        };
        if found.is_some() {
            return None; // more than three faces meet here: leave the end square
        }
        found = Some(n);
    }
    found
}

/// How a cutter ends where its edge runs on smoothly into another one.
#[derive(Clone, Copy, PartialEq)]
enum Ends {
    /// As anywhere: that edge is rounded too, by the next cutter.
    Chain,
    /// Under the earlier round that has cut the edge short, or flat where there is none.
    Through,
    /// Flat.
    Flat,
}

/// What the cutter of an edge meets past the edge's end: see [`past_the_end`].
enum Past {
    /// Nothing the edge says: the face there tells (see [`third_face_normal`]).
    Open,
    /// What an earlier round has left of the corner over the edge, gone this far past the end.
    Lip(f64),
    /// The solid (or in a hollow corner the open), going on.
    Solid,
}

/// What lies past the end `v` of the straight `edge` (going on along `out`, its faces lying `u`
/// from it), whose cutter reaches `deep` into both faces. Where another edge runs on
/// smoothly from it, the solid goes on there. An earlier round has mostly cut the edge short,
/// and the next edge bends in over it: the cutter goes on through what is left of the corner,
/// as if the edges had been taken off the other way round. Anywhere else it must end at `v`,
/// or it leaves a ledge in the solid as deep as its overhang. (In a hollow corner the same holds
/// of what is filled in.)
fn past_the_end(
    part: &Part,
    edge: &Arc<Edge>,
    v: Vec3,
    out: Vec3,
    u: [Vec3; 2],
    deep: f64,
    [chamfer, convex]: [bool; 2],
) -> Past {
    let tol = 1e-7 * diag_of(part);
    let smooth = 2f64.to_radians().cos();
    let mut past = Past::Open;
    for e in part.edges() {
        if Arc::ptr_eq(&e, edge) || e.is_degenerate() {
            continue;
        }
        let (ts, te) = e.end_tangents();
        let from_start = (e.start - v).length() < tol;
        let leaving = match (from_start, (e.end - v).length() < tol) {
            (true, false) => ts,
            (false, true) => -te,
            _ => continue,
        };
        if leaving.dot(out) < smooth {
            continue;
        }
        // (no edge of the solid: it parts one flat side of a wall that goes on there)
        let flat = |(f, _): (usize, bool)| matches!(part.faces[f].surface, Surface::Plane(_));
        if faces_of(part, &e).into_iter().all(flat) && lies_smooth(part, &e) {
            return Past::Solid;
        }
        let mut line = e.polyline(0.01 * deep);
        if !from_start {
            line.reverse();
        }
        let mut level = (if from_start { te } else { -ts }).dot(out) < 0.05;
        let (mut far, mut clear) = (0.0, false);
        for p in line {
            let (h, a) = ((p - v).dot(out), u.map(|u| (p - v).dot(u)));
            if a.iter().any(|a| *a < -1e-3 * deep) {
                return Past::Solid;
            }
            if h < far - tol {
                // (round a narrow corner it comes back)
                level = true;
                break;
            }
            far = h;
            if a.iter().any(|a| *a > deep) {
                clear = true;
                break;
            }
        }
        if !clear && !level {
            // (something else has cut the next edge short before it bent away)
            match open_from(part, v, out, u, deep, [chamfer, convex]) {
                Some(h) => far = far.max(h),
                None => return Past::Solid,
            }
        }
        // (the farthest of them)
        past = match past {
            Past::Lip(other) => Past::Lip(far.max(other)),
            _ => Past::Lip(far),
        };
    }
    past
}

/// How far past the end `v` of an edge, along `out`, the solid first leaves the whole corner free
/// that its round (or chamfer), reaching `deep` along its faces' directions `u`, takes off (or
/// fills the whole of it already, in a hollow corner).
fn open_from(
    part: &Part,
    v: Vec3,
    out: Vec3,
    u: [Vec3; 2],
    deep: f64,
    [chamfer, convex]: [bool; 2],
) -> Option<f64> {
    let p = crate::tess::TessParams::for_part(part);
    let p = crate::tess::TessParams {
        deflection: p.deflection.min(0.005 * deep),
        ..p
    };
    let solid = nurbix_mesh::tree::Tree::new(&crate::tess::tessellate_part(part, &p).0);
    // places in the corner, near the round and halfway to the edge: a round's section touches
    // the two faces, whose control point the edge is
    let half = (0.5 * u[0].dot(u[1]).clamp(-1.0, 1.0).acos()).sin();
    let places: Vec<Vec3> = (0..=10)
        .flat_map(|k| {
            let s = 0.02 + 0.096 * k as f64;
            let [a, b] = u.map(|u| u * deep);
            let q = match chamfer {
                true => a * (1.0 - s) + b * s,
                // (the arc as a rational quadratic, its weight the sine of half the angle)
                false => {
                    let (wa, wm, wb) = ((1.0 - s).powi(2), 2.0 * s * (1.0 - s) * half, s * s);
                    (a * wa + b * wb) / (wa + wm + wb)
                }
            };
            [q * 0.95, q * 0.5]
        })
        .collect();
    let step = 0.05 * deep;
    let most = (diag_of(part) / step).min(400.0) as usize;
    (1..most)
        .map(|k| step * k as f64)
        .find(|h| (places.iter()).all(|q| solid.inside(v + out * *h + *q) != convex))
}

/// Whether the open edge ends at a face, other than its own two, that is not flat.
fn ends_on_a_curved_face(part: &Part, edge: &Arc<Edge>) -> bool {
    let tol = 1e-7 * diag_of(part);
    if (edge.start - edge.end).length() < tol {
        return false;
    }
    let own = faces_of(part, edge);
    part.faces.iter().enumerate().any(|(fi, f)| {
        let at = |v: Vec3| (v - edge.start).length() < tol || (v - edge.end).length() < tol;
        let mut rims = f.loops.iter().flat_map(|l| &l.coedges);
        !matches!(f.surface, Surface::Plane(_))
            && own.iter().all(|(g, _)| *g != fi)
            && rims.any(|c| at(c.edge.start) || at(c.edge.end))
    })
}

/// Take off what of `solid` has `n·(p - v) > offset` within `reach` of `v`.
fn clip_near(solid: &Part, v: Vec3, n: Vec3, offset: f64, reach: f64) -> Result<Part, FilletError> {
    use crate::primitives::box_part;
    use crate::xform::Xform;
    let frame = Frame::new(v + n * offset, n, Vec3::new(0.0, 0.0, 1.0));
    let block = box_part(2.0 * reach, 2.0 * reach, reach)
        .transformed(&Xform::translation(Vec3::new(-reach, -reach, 0.0)))
        .transformed(&Xform::from_frames(&Frame::world(), &frame));
    boolean(solid, &block, BoolOp::Subtract).map_err(FilletError::Boolean)
}

/// Keep the part of `solid` with `n·(p - v) <= offset` (a large box on that side).
fn clip_half_space(
    solid: &Part,
    v: Vec3,
    n: Vec3,
    offset: f64,
    diag: f64,
) -> Result<Part, FilletError> {
    use crate::primitives::box_part;
    use crate::xform::Xform;
    // just big enough to hold the solid on its side of the plane: the boolean meshes both at a
    // deflection set by their joint size, and a slab sized by the whole part left a cutter's
    // narrow faces (its legs) too coarse to close (NIST CTC-05: 'operand A is not a closed solid')
    let reach = solid.bounds().map_or(diag, |(lo, hi)| {
        (0..8)
            .map(|k| {
                let c = Vec3::new(
                    if k & 1 == 0 { lo.x } else { hi.x },
                    if k & 2 == 0 { lo.y } else { hi.y },
                    if k & 4 == 0 { lo.z } else { hi.z },
                );
                (c - v).length()
            })
            .fold(0.0, f64::max)
    });
    let big = 2.5 * (reach + offset.abs());
    let frame = Frame::new(v + n * offset, n, Vec3::new(0.0, 0.0, 1.0));
    let slab = box_part(big, big, big).transformed(&Xform::translation(Vec3::new(
        -big / 2.0,
        -big / 2.0,
        -big,
    )));
    let slab = slab.transformed(&Xform::from_frames(&Frame::world(), &frame));
    boolean(solid, &slab, BoolOp::Intersect).map_err(FilletError::Boolean)
}

/// A reference to an edge that survives upstream edits. On a part whose faces are named (see
/// [`crate::naming`]) the edge is the one between the two faces it was between — whatever
/// sizes those have now. Otherwise, or when those faces are gone, it is found by its index
/// and a geometric signature (midpoint and direction of a straight edge): when the index no
/// longer points at the same edge the closest parallel edge is used instead.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EdgeRef {
    pub index: usize,
    pub sig: Option<([f64; 3], [f64; 3])>,
    /// The names (hashed) of the two faces the edge lies between, and which of the edges
    /// between them it is.
    pub faces: Option<([u64; 2], u32)>,
}

impl EdgeRef {
    /// Reference by index only (no recovery when the model changes).
    pub fn index(index: usize) -> EdgeRef {
        EdgeRef {
            index,
            sig: None,
            faces: None,
        }
    }

    pub fn of(part: &Part, index: usize) -> EdgeRef {
        // curves in space are known by their order alone: one drawn anew elsewhere is still
        // the one
        if part.is_wire() {
            return EdgeRef::index(index);
        }
        let sig = part.edges().get(index).and_then(|e| edge_sig(e));
        EdgeRef {
            index,
            sig,
            faces: crate::naming::edge_name(part, index),
        }
    }

    /// Index of the referenced edge in `part`, if it can still be found.
    pub fn resolve(&self, part: &Part) -> Option<usize> {
        // by where it comes from: between the two faces it was between
        if let Some(([a, b], nth)) = self.faces {
            let between = crate::naming::edges_between(part, a, b);
            // (of a face's own free edges another is not a stand-in)
            let other = between.first().filter(|_| a != b);
            if let Some(i) = between.get(nth as usize).or(other) {
                // taken only if it still runs the way the edge ran (a straight edge along
                // the same line direction, a ring about the same axis): faces named by an
                // order that has changed under them (a sketch drawn again) put other faces
                // under the names, and the edge between them runs elsewhere — then the
                // reference is found by its shape below, never silently on that one
                let agrees = match (self.sig, part.edges().get(*i).and_then(|e| edge_sig(e))) {
                    (Some((_, d0)), Some((_, d))) => {
                        let len = |d: [f64; 3]| (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
                        let (l0, l1) = (len(d0), len(d));
                        let align = (d[0] * d0[0] + d[1] * d0[1] + d[2] * d0[2]) / (l0 * l1);
                        (l0 - l1).abs() < 0.5 && align.abs() > 0.999
                    }
                    // a curved edge, or one made without its shape: by its faces alone
                    _ => true,
                };
                if agrees {
                    return Some(*i);
                }
            }
        }
        let edges = part.edges();
        let Some((mid0, dir0)) = self.sig else {
            return (self.index < edges.len()).then_some(self.index);
        };
        let diag = part
            .bounds()
            .map_or(1.0, |(lo, hi)| (hi - lo).length().max(1e-9));
        let score = |e: &Edge| {
            let (mid, dir) = edge_sig(e)?;
            let len = |d: [f64; 3]| (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
            let (l0, l1) = (len(dir0), len(dir));
            let align = (dir[0] * dir0[0] + dir[1] * dir0[1] + dir[2] * dir0[2]) / (l0 * l1);
            ((l0 - l1).abs() < 0.5 && align.abs() > 0.999).then(|| {
                ((mid[0] - mid0[0]).powi(2)
                    + (mid[1] - mid0[1]).powi(2)
                    + (mid[2] - mid0[2]).powi(2))
                .sqrt()
            })
        };
        if let Some(d) = edges.get(self.index).and_then(|e| score(e)) {
            if d <= 1e-6 * diag {
                return Some(self.index);
            }
        }
        edges
            .iter()
            .enumerate()
            .filter_map(|(i, e)| score(e).map(|d| (i, d)))
            .min_by(|a, b| a.1.total_cmp(&b.1))
            .map(|(i, _)| i)
    }
}

impl EdgeRef {
    /// Index of the referenced edge in `part` when it is there for certain: between the same
    /// two faces, or in the very same place. Never another that only runs like it, as
    /// [`EdgeRef::resolve`] may give.
    pub fn found(&self, part: &Part) -> Option<usize> {
        let edges = part.edges();
        let ring = |d: [f64; 3]| (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt() > 1.5;
        if let Some(([a, b], nth)) = self.faces {
            let between = crate::naming::edges_between(part, a, b);
            let one = match between[..] {
                [one] => Some(one),
                _ => between.get(nth as usize).copied(),
            };
            // (of the same kind: a line has not become a ring)
            let kind = |i: usize| edges.get(i).and_then(|e| edge_sig(e)).map(|s| ring(s.1));
            if let Some(i) = one.filter(|i| kind(*i) == self.sig.map(|s| ring(s.1))) {
                return Some(i);
            }
        }
        let Some((mid, dir)) = self.sig else {
            return (self.faces.is_none() && self.index < edges.len()).then_some(self.index);
        };
        let size = part.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
        let same = |i: usize| {
            edges
                .get(i)
                .and_then(|e| edge_sig(e))
                .is_some_and(|(m, d)| {
                    let near = |a: [f64; 3], b: [f64; 3], tol: f64| {
                        (0..3).all(|k| (a[k] - b[k]).abs() <= tol)
                    };
                    near(m, mid, 1e-6 * size)
                        && (near(d, dir, 1e-6) || near(d.map(|x| -x), dir, 1e-6))
                })
        };
        std::iter::once(self.index)
            .chain(0..edges.len())
            .find(|i| same(*i))
    }
}

fn edge_sig(e: &Edge) -> Option<([f64; 3], [f64; 3])> {
    if let Curve::Circle { frame, .. } = &e.curve {
        // a full ring is identified by a point on it and its axis
        // direction of length 2 marks a ring (lines carry a unit direction)
        let (p, a) = (e.start, frame.z * 2.0);
        return Some(([p.x, p.y, p.z], [a.x, a.y, a.z]));
    }
    if !matches!(e.curve, Curve::Line { .. }) {
        return None;
    }
    let d = e.end - e.start;
    let l = d.length();
    if l < 1e-12 {
        return None;
    }
    let (m, d) = ((e.start + e.end) * 0.5, d * (1.0 / l));
    Some(([m.x, m.y, m.z], [d.x, d.y, d.z]))
}

/// Round a corner where three planar faces meet at `vertex` (any angles; all three edges convex
/// or all concave): the three
/// edges get a fillet of radius `size` and the corner a spherical blend.
///
/// The rolling ball touches all three faces; its centre `c` lies on the axis of every edge
/// fillet. The blend is cut first (the corner wedge up to the planes through `c` normal to the
/// edges, minus the ball), then the three edge prisms, which overlap the removed corner so that
/// no coplanar contact arises.
pub fn fillet_corner(part: &Part, vertex: Vec3, size: f64) -> Result<Part, FilletError> {
    use crate::primitives::sphere_part;
    use crate::xform::Xform;
    if size <= 0.0 || !size.is_finite() {
        return Err(FilletError::BadSize);
    }
    let diag = part
        .bounds()
        .map_or(1.0, |(lo, hi)| (hi - lo).length().max(1e-9));
    let tol = 1e-7 * diag;
    let edges = part.edges();
    let mut incident: Vec<(usize, Vec3, f64)> = Vec::new();
    for (i, e) in edges.iter().enumerate() {
        if !matches!(e.curve, Curve::Line { .. }) {
            continue;
        }
        let other = if (e.start - vertex).length() < tol {
            e.end
        } else if (e.end - vertex).length() < tol {
            e.start
        } else {
            continue;
        };
        let d = other - vertex;
        incident.push((i, d * (1.0 / d.length()), d.length()));
    }
    if incident.len() != 3 {
        return Err(FilletError::NotACorner);
    }
    // the three planar faces around the vertex and their outward normals
    let mut face_ids: Vec<usize> = Vec::new();
    for (i, _, _) in &incident {
        for (f, _) in faces_of(part, &edges[*i]) {
            if !face_ids.contains(&f) {
                face_ids.push(f);
            }
        }
    }
    if face_ids.len() != 3 {
        return Err(FilletError::NotACorner);
    }
    let mut normals = Vec::new();
    for f in &face_ids {
        match &part.faces[*f].surface {
            Surface::Plane(fr) => {
                normals.push(fr.z * if part.faces[*f].same_sense { 1.0 } else { -1.0 })
            }
            _ => return Err(FilletError::NotACorner),
        }
    }
    // ball centre: distance `size` inside every face plane, (c - V)·n_i = -size
    let det3 = |a: Vec3, b: Vec3, c: Vec3| a.dot(b.cross(c));
    let det = det3(normals[0], normals[1], normals[2]);
    if det.abs() < 1e-9 {
        return Err(FilletError::NotACorner);
    }
    // solve N x = (-s, -s, -s) with the reciprocal basis of the normals
    let reciprocal = [
        normals[1].cross(normals[2]) * (1.0 / det),
        normals[2].cross(normals[0]) * (1.0 / det),
        normals[0].cross(normals[1]) * (1.0 / det),
    ];
    // all three edges convex (removed prisms) or all concave (added prisms)
    let mut prisms = Vec::new();
    let mut adds = Vec::new();
    for (i, _, _) in &incident {
        let cutter = edge_cutter(part, *i, size, false)?;
        adds.push(cutter.add);
        prisms.push(cutter.part);
    }
    if adds.iter().any(|a| *a != adds[0]) {
        // mixed convex / concave corner: no single ball blends it. Round the convex edges
        // first; each leaves a rounded foot where it meets the concave faces, and the concave
        // edges together with those new foot arcs form one tangent chain around the vertex,
        // which is then rounded edge by edge with the same radius (a cylinder along the
        // lines, a torus around the arcs), so the blend closes without gaps or fins.
        let refs: Vec<(EdgeRef, bool)> = incident
            .iter()
            .zip(&adds)
            .map(|((i, _, _), add)| (EdgeRef::of(part, *i), *add))
            .collect();
        let mut cur = part.clone();
        for (r, _) in refs.iter().filter(|(_, add)| !add) {
            let i = r.resolve(&cur).ok_or(FilletError::NotACorner)?;
            cur = fillet_edge(&cur, i, size, false)?;
        }
        let near = 2.0 * size + tol;
        let at_vertex = |p: Vec3| (p - vertex).length() < near;
        // (one convex edge: the foot is one line, arc, line, made in one piece)
        let foot = cur.edges().iter().position(|e| {
            !matches!(e.curve, Curve::Line { .. }) && at_vertex(e.start) && at_vertex(e.end)
        });
        if let Some(i) = foot.filter(|_| adds.iter().filter(|a| **a).count() == 2) {
            let chain = tangent_chain(&cur, i);
            let whole = refs
                .iter()
                .filter(|(_, add)| *add)
                .all(|(r, _)| r.resolve(&cur).is_some_and(|k| chain.contains(&k)));
            if whole {
                if let Ok(done) = fillet_chain(&cur, i, size, false) {
                    return Ok(done);
                }
            }
        }
        // otherwise the foot arcs first (they join the concave lines tangentially), then the
        // lines
        for _ in 0..4 {
            let arc = cur.edges().iter().enumerate().find_map(|(i, e)| {
                (!matches!(e.curve, Curve::Line { .. })
                    && at_vertex(e.start)
                    && at_vertex(e.end)
                    && matches!(edge_cutter(&cur, i, size, false), Ok(c) if c.add))
                .then_some(i)
            });
            let Some(i) = arc else { break };
            cur = fillet_edge(&cur, i, size, false)?;
        }
        for (r, _) in refs.iter().filter(|(_, add)| *add) {
            let i = r.resolve(&cur).ok_or(FilletError::NotACorner)?;
            cur = fillet_edge(&cur, i, size, false)?;
        }
        return Ok(cur);
    }
    let concave = adds[0];
    // the rolling ball lies inside the material for a convex corner, in the empty wedge for a
    // concave one
    let toward = if concave { size } else { -size };
    let c = vertex + (reciprocal[0] + reciprocal[1] + reciprocal[2]) * toward;
    // edges must be long enough to hold the blend
    for (_, d, len) in &incident {
        if *len < (c - vertex).dot(*d) + 1.2 * size {
            return Err(FilletError::BadSize);
        }
    }
    // corner wedge cutter: pushed off the faces by a margin (away from the material for a
    // removed corner, into it for an added one), inwards up to the planes through c
    let m = 0.1 * size;
    let mut corners: Vec<Vec3> = Vec::new();
    // half-spaces n·p <= off, plus d·(p - c) <= 0 for each edge direction d
    let planes: Vec<(Vec3, f64)> = normals
        .iter()
        .map(|n| {
            if concave {
                (*n * -1.0, -n.dot(vertex) + m)
            } else {
                (*n, n.dot(vertex) + m)
            }
        })
        .chain(incident.iter().map(|(_, d, _)| (*d, d.dot(c))))
        .collect();
    for i in 0..6 {
        for j in i + 1..6 {
            for k in j + 1..6 {
                let (a, b, cc) = (planes[i], planes[j], planes[k]);
                let det = det3(a.0, b.0, cc.0);
                if det.abs() < 1e-12 {
                    continue;
                }
                let p = (b.0.cross(cc.0) * a.1 + cc.0.cross(a.0) * b.1 + a.0.cross(b.0) * cc.1)
                    * (1.0 / det);
                if planes.iter().all(|(n, o)| n.dot(p) <= o + 1e-9 * diag) {
                    corners.push(p);
                }
            }
        }
    }
    let wedge = hull_part(&corners, "corner wedge").ok_or(FilletError::Degenerate)?;
    let op = if concave {
        BoolOp::Union
    } else {
        BoolOp::Subtract
    };
    // Exactly tangent contacts (ball against cylinders and faces) are fragile for solids that
    // are not axis aligned, so retry with the ball a hair larger or smaller.
    let mut last = FilletError::Degenerate;
    for factor in [1.0, 1.004, 0.996, 1.012, 0.988] {
        // turn the ball so its poles and seam do not sit on the tangent points / cut planes
        let spin = Xform::rotation_about(Vec3::new(1.0, 2.0, 3.0) * (1.0 / 14.0_f64.sqrt()), 0.37);
        let ball = sphere_part(size * factor)
            .transformed(&spin)
            .transformed(&Xform::translation(c));
        let attempt = (|| -> Result<Part, BoolError> {
            let corner = boolean(&wedge, &ball, BoolOp::Subtract)?;
            let mut out = boolean(part, &corner, op)?;
            for prism in &prisms {
                out = boolean(&out, prism, op)?;
            }
            Ok(out)
        })();
        match attempt {
            Ok(out) => return Ok(out),
            Err(e) => last = FilletError::Boolean(e),
        }
    }
    Err(last)
}

/// A straight edge at a vertex: its index, unit direction away from the vertex and length.
type Incident = (usize, Vec3, f64);

/// The corner of `part` at `vertex` where the straight edges `incident` (index, unit direction
/// away from the vertex, length) meet three planar faces, all convex, prepared for a ball of
/// radius `size`: the ball's centre and the wedge to cut there (the corner up to the planes
/// through the centre square to the edges, pushed off the faces by a margin). The ball itself
/// is taken out of the wedge by the caller.
fn convex_corner_wedge(
    part: &Part,
    vertex: Vec3,
    incident: &[(usize, Vec3, f64)],
    size: f64,
) -> Result<(Vec3, Part), FilletError> {
    let diag = diag_of(part);
    let edges = part.edges();
    let mut face_ids: Vec<usize> = Vec::new();
    for (i, _, _) in incident {
        for (f, _) in faces_of(part, &edges[*i]) {
            if !face_ids.contains(&f) {
                face_ids.push(f);
            }
        }
    }
    if incident.len() != 3 || face_ids.len() != 3 {
        return Err(FilletError::NotACorner);
    }
    let mut normals = Vec::new();
    for f in &face_ids {
        match &part.faces[*f].surface {
            Surface::Plane(fr) => {
                normals.push(fr.z * if part.faces[*f].same_sense { 1.0 } else { -1.0 })
            }
            _ => return Err(FilletError::NotACorner),
        }
    }
    let det3 = |a: Vec3, b: Vec3, c: Vec3| a.dot(b.cross(c));
    let det = det3(normals[0], normals[1], normals[2]);
    if det.abs() < 1e-9 {
        return Err(FilletError::NotACorner);
    }
    let reciprocal = (normals[1].cross(normals[2])
        + normals[2].cross(normals[0])
        + normals[0].cross(normals[1]))
        * (1.0 / det);
    // the ball centre lies `size` inside every face
    let c = vertex - reciprocal * size;
    for (_, d, len) in incident {
        if *len < (c - vertex).dot(*d) + 1.2 * size {
            return Err(FilletError::BadSize);
        }
    }
    let m = 0.1 * size;
    let planes: Vec<(Vec3, f64)> = normals
        .iter()
        .map(|n| (*n, n.dot(vertex) + m))
        .chain(incident.iter().map(|(_, d, _)| (*d, d.dot(c))))
        .collect();
    let mut corners: Vec<Vec3> = Vec::new();
    for i in 0..6 {
        for j in i + 1..6 {
            for k in j + 1..6 {
                let (a, b, cc) = (planes[i], planes[j], planes[k]);
                let det = det3(a.0, b.0, cc.0);
                if det.abs() < 1e-12 {
                    continue;
                }
                let p = (b.0.cross(cc.0) * a.1 + cc.0.cross(a.0) * b.1 + a.0.cross(b.0) * cc.1)
                    * (1.0 / det);
                if planes.iter().all(|(n, o)| n.dot(p) <= o + 1e-9 * diag) {
                    corners.push(p);
                }
            }
        }
    }
    let wedge = hull_part(&corners, "corner wedge").ok_or(FilletError::Degenerate)?;
    Ok((c, wedge))
}

/// Whether the two faces of `edge` run on smoothly into each other at its middle.
fn lies_smooth(part: &Part, edge: &Arc<Edge>) -> bool {
    let faces = faces_of(part, edge);
    let [(f1, _), (f2, _)] = faces.as_slice() else {
        return false;
    };
    let (ta, tb) = edge.range();
    let m = edge.curve.point(0.5 * (ta + tb));
    let normal = |f: usize| {
        let face = &part.faces[f];
        let (u, v) = face.surface.inverse(m, None);
        face.surface.normal(u, v) * if face.same_sense { 1.0 } else { -1.0 }
    };
    normal(*f1).dot(normal(*f2)) > 1.0 - 1e-6
}

/// The edges (indices into [`Part::edges`]) of face `face` at which it meets another face at an
/// angle: those that can be rounded.
pub fn sharp_edges_of(part: &Part, face: usize) -> Vec<usize> {
    let Some(f) = part.faces.get(face) else {
        return Vec::new();
    };
    let all = part.edges();
    let own = f.loops.iter().flat_map(|l| &l.coedges);
    let mut out: Vec<usize> = own
        .filter_map(|c| all.iter().position(|e| Arc::ptr_eq(e, &c.edge)))
        .filter(|&i| {
            // (not a seam, whose two sides are this one face)
            let faces = faces_of(part, &all[i]);
            faces.len() == 2 && faces[0].0 != faces[1].0 && !lies_smooth(part, &all[i])
        })
        .collect();
    out.sort_unstable();
    out.dedup();
    out
}

/// Round the edges `edges` of `part` (indices into [`Part::edges`]) with radius `size` as one
/// feature. Where three of them meet at a corner of three planes, all convex, the corner is the
/// rolling ball's sphere (as [`fillet_corner`] makes it), not rounds crossing each other: the
/// corners and their edges are cut with cutters made on `part` as it is (a box with every edge
/// rounded is the inner box grown by a ball). The other edges are then rounded one after
/// another, each with the edges running on smoothly from it ([`crate::fillet_ref_chain`]).
pub fn fillet_edges(part: &Part, edges: &[usize], size: f64) -> Result<Part, FilletError> {
    if let Some(made) = in_halves(part, edges, |p, e| fillet_edges(p, e, size)) {
        return made;
    }
    let edges = &sharp_of(part, edges)[..];
    let whole = in_whole_sides(part, edges);
    let (part, edges) = match &whole {
        Some((p, own)) => (p, &own[..]),
        None => (part, edges),
    };
    plainest(part, edges, size, false, || {
        rounded_at_once(part, edges, size)
    })
    .and_then(|made| none_left(part, edges, made))
}

/// [`fillet_edges`] as one feature, whatever the edges are.
fn rounded_at_once(part: &Part, edges: &[usize], size: f64) -> Result<Part, FilletError> {
    use crate::primitives::sphere_part;
    use crate::xform::Xform;
    if size <= 0.0 || !size.is_finite() {
        return Err(FilletError::BadSize);
    }
    // flat B-spline faces made planes (edge indices stay): corners and rounds know planes
    let planed = crate::circles::exact_planes(part);
    let part = planed.as_ref().unwrap_or(part);
    let all = part.edges();
    let mut picked: Vec<usize> = edges.to_vec();
    picked.sort_unstable();
    picked.dedup();
    if picked.iter().any(|&i| i >= all.len()) {
        return Err(FilletError::NoSuchEdge);
    }
    // edges along which the faces run on smoothly (a slot's sides into its round ends, a
    // round's own borders) have nothing to round: left out, so that picking every edge works
    picked.retain(|&i| !lies_smooth(part, &all[i]));
    if picked.is_empty() {
        return Ok(part.clone());
    }
    if let Some(mut done) = net::rounds(part, &picked, size) {
        done.name = part.name.clone();
        done.color = part.color;
        return Ok(done);
    }
    // (one alone has nothing to meet)
    let good =
        |p: &Part| picked.len() < 2 || check::as_the_ball_rolls(part, p, &picked, size, false);
    if let Some(mut done) = hollow_first(part, &picked, size).filter(&good) {
        made_by("those that are hollow, then those that stand out, each at once");
        done.name = part.name.clone();
        done.color = part.color;
        return Ok(done);
    }
    let (done, left) = chain::outlines(part, &picked, size, false);
    if left.len() < picked.len() {
        let left: Vec<usize> = (left.iter())
            .filter_map(|&i| remains(&done, &all[i]))
            .collect();
        return match left.is_empty() {
            true => Ok(done),
            false => rounded_at_once(&done, &left, size),
        };
    }
    let tol = 1e-7 * diag_of(part);
    // the corners where three picked straight edges meet, and nothing else does
    let mut corners: Vec<(Vec3, Vec<Incident>)> = Vec::new();
    for &i in &picked {
        let e = &all[i];
        if !matches!(e.curve, Curve::Line { .. }) {
            continue;
        }
        for v in [e.start, e.end] {
            if corners.iter().any(|(w, _)| (*w - v).length() < tol) {
                continue;
            }
            let incident: Vec<(usize, Vec3, f64)> = all
                .iter()
                .enumerate()
                .filter_map(|(k, f)| {
                    let other = if (f.start - v).length() < tol {
                        f.end
                    } else if (f.end - v).length() < tol {
                        f.start
                    } else {
                        return None;
                    };
                    let d = other - v;
                    Some((k, d * (1.0 / d.length()), d.length()))
                })
                .collect();
            let straight_picked = incident
                .iter()
                .all(|(k, _, _)| picked.contains(k) && matches!(all[*k].curve, Curve::Line { .. }));
            if incident.len() == 3 && straight_picked {
                corners.push((v, incident));
            }
        }
    }
    // the corner wedges and the cutters of the edges at them, all from `part`
    let mut wedges = Vec::new();
    let mut at_corners: Vec<usize> = Vec::new();
    for (v, incident) in &corners {
        let Ok((c, wedge)) = convex_corner_wedge(part, *v, incident, size) else {
            continue;
        };
        let cutters: Result<Vec<Cutter>, FilletError> = incident
            .iter()
            .map(|(k, _, _)| edge_cutter(part, *k, size, false))
            .collect();
        match cutters {
            Ok(cs) if cs.iter().all(|c| !c.add) => {
                wedges.push((c, wedge));
                for (k, _, _) in incident {
                    if !at_corners.contains(k) {
                        at_corners.push(*k);
                    }
                }
            }
            _ => continue,
        }
    }
    let rest: Vec<usize> = (picked.iter().copied())
        .filter(|i| !at_corners.contains(i))
        .collect();
    // The edges are rounded one after another, which meets as if in any order: what one has cut
    // another short by, that goes on through. Where that fails, or leaves faces of triangles,
    // those that are no chains are cut with cutters made on the part as given, all reaching
    // their edge's full length, convex edges first, then concave ones.
    let lone: Vec<usize> = picked
        .iter()
        .copied()
        .filter(|i| !at_corners.contains(i) && chain::tangent_chain(part, *i).len() < 2)
        .collect();
    let together = |from: &Part| -> Option<Part> {
        if lone.len() < 2 {
            return None;
        }
        let cutters: Vec<Cutter> = lone
            .iter()
            .map(|&i| edge_cutter_opts(part, i, size, None, false, None, 1.0, Ends::Chain).ok())
            .collect::<Option<_>>()?;
        let mut cur = from.clone();
        for add in [false, true] {
            for c in cutters.iter().filter(|c| c.add == add) {
                let op = if add { BoolOp::Union } else { BoolOp::Subtract };
                cur = boolean(&cur, &c.part, op).ok()?;
            }
        }
        let shows = |(c, &k): (&Cutter, &usize)| {
            check::cutter_shows(part, (&all[k], &c.part, c.add), &cur, size) > SHOWS
        };
        if cutters.iter().zip(&lone).any(shows) {
            return None;
        }
        // (closed as the program draws it: where two rounds meet at a corner whose third edge
        // stays sharp, their mitre ends in a point at the corner, which the coarse triangles
        // of a boolean's operand fold over; the exact boolean takes the part as drawn)
        let edges: Vec<Arc<Edge>> = lone.iter().map(|&i| all[i].clone()).collect();
        let close = (1.5 * loose(part)).max(4e-3 * size);
        (rim_result_is_sound(&cur)
            && loose(&cur) <= close
            && free::cutter_served(part, &cur, &edges, size, false))
        .then_some(cur)
    };
    let mut out = part.clone();
    if !wedges.is_empty() {
        let prisms: Vec<Part> = at_corners
            .iter()
            .map(|&k| edge_cutter(part, k, size, false).map(|c| c.part))
            .collect::<Result<_, _>>()?;
        // tangent contacts (ball against the rounds and faces) are fragile: where the true ball
        // fails, retry with it a hair larger or smaller, turned so its poles and seam miss the cut planes
        let mut last = FilletError::Degenerate;
        let mut done = None;
        for factor in [1.0, 1.004, 0.996, 1.012, 0.988] {
            let spin =
                Xform::rotation_about(Vec3::new(1.0, 2.0, 3.0) * (1.0 / 14.0_f64.sqrt()), 0.37);
            let attempt = (|| -> Result<Part, FilletError> {
                let mut cur = part.clone();
                for (c, wedge) in &wedges {
                    let ball = sphere_part(size * factor)
                        .transformed(&spin)
                        .transformed(&Xform::translation(*c));
                    let corner =
                        boolean(wedge, &ball, BoolOp::Subtract).map_err(FilletError::Boolean)?;
                    cur = boolean(&cur, &corner, BoolOp::Subtract).map_err(FilletError::Boolean)?;
                }
                for prism in &prisms {
                    cur = boolean(&cur, prism, BoolOp::Subtract).map_err(FilletError::Boolean)?;
                }
                // (what one leaves the next may take)
                let shows = |(prism, &k): (&Part, &usize)| {
                    check::cutter_shows(part, (&all[k], prism, false), &cur, size) > SHOWS
                };
                if prisms.iter().zip(&at_corners).any(shows) {
                    return Err(FilletError::RunTogether);
                }
                Ok(ends_made_whole(part, cur))
            })();
            match attempt {
                Ok(p) if cut_result_is_sound(&p) => {
                    done = Some(p);
                    break;
                }
                Ok(_) => last = FilletError::Degenerate,
                Err(e) => last = e,
            }
        }
        out = done.ok_or(last)?;
        out.name = part.name.clone();
        out.color = part.color;
    }
    let in_turn = one_by_one(part, out.clone(), &rest, size, false, &good);
    let meshed = |p: &Part| {
        let of = p.faces.iter();
        of.filter(|f| matches!(f.surface, Surface::Mesh(_))).count()
    };
    if (in_turn.as_ref()).is_ok_and(|p| meshed(p) <= meshed(part)) {
        return in_turn;
    }
    // chains whose ends meet at sharp corners: link after link, each corner's rounds ending on one
    // another (many edges take long to try so)
    if wedges.is_empty() && (2..=24).contains(&picked.len()) {
        if let Some(mut p) = direct_free::linked(part, &picked, size).filter(&good) {
            made_by("links one after another");
            p.name = part.name.clone();
            p.color = part.color;
            return Ok(p);
        }
    }
    if let Some(mut p) = together(&out) {
        p.name = part.name.clone();
        p.color = part.color;
        let rest: Vec<usize> = (rest.into_iter()).filter(|i| !lone.contains(i)).collect();
        let made = one_by_one(part, p, &rest, size, false, &good);
        if in_turn.is_err() || (made.as_ref()).is_ok_and(|p| meshed(p) <= meshed(part)) {
            return made.or(in_turn);
        }
    }
    in_turn
}

/// The edges `edges` of `part` rounded or bevelled in two goes where they cannot be at once: one
/// rim after the other ([`rim_after_rim`]), or those the solid stands out in and those it is
/// hollow in, either first. `None` where it can be neither way, or takes what it should not. With
/// it whether it is clean as made: bevels whose border goes on over what the hollow ones fill in.
fn in_two_goes(part: &Part, edges: &[usize], size: f64, chamfer: bool) -> Option<(Part, bool)> {
    let all = part.edges();
    if !(size > 0.0 && size.is_finite()) || edges.iter().any(|&i| i >= all.len()) {
        return None;
    }
    let mut picked: Vec<usize> = edges.to_vec();
    picked.sort_unstable();
    picked.dedup();
    picked.retain(|&i| !lies_smooth(part, &all[i]));
    let good = |p: &Part| check::as_the_ball_rolls(part, p, &picked, size, chamfer);
    if let Some(made) = rim_after_rim(part, &picked, size, chamfer, &good) {
        return Some((made, false));
    }
    let (out, hollow): (Vec<usize>, Vec<usize>) =
        (picked.iter()).partition(|&&i| sticks_out(part, &all[i]));
    if out.is_empty() || hollow.is_empty() {
        return None;
    }
    let mut asked: Vec<usize> = picked
        .iter()
        .flat_map(|&i| tangent_chain(part, i))
        .collect();
    asked.sort_unstable();
    asked.dedup();
    let tol = 1e-7 * diag_of(part).max(1.0);
    let step = |p: &Part, own: &[usize], over: bool| -> Option<Part> {
        // (one that is gone was used up by a round of the others)
        let left: Vec<(usize, usize)> = (own.iter())
            .filter_map(|&i| Some((i, remains(p, &all[i])?)))
            .collect();
        let mut own: Vec<usize> = left.iter().map(|k| k.1).collect();
        if over {
            let between = filled_between(part, p, &left);
            if between.is_empty() {
                return None;
            }
            own.extend(between);
        }
        // (round the end of an edge done before they can run on into one nobody asked for)
        let now = p.edges();
        let chained = own.iter().flat_map(|&i| tangent_chain(p, i));
        let strays = |k: usize| {
            let old = (0..all.len()).filter(|i| asked.binary_search(i).is_err());
            let mut old = old.filter(|&i| used_up::lies_along(&all[i], &now[k], tol));
            old.next().is_some()
        };
        if chained.into_iter().any(strays) {
            return None;
        }
        match chamfer {
            true => chamfer_edges(p, &own, size).ok(),
            false => fillet_edges(p, &own, size).ok(),
        }
    };
    let filled = step(part, &hollow, false);
    let plainly = part.faces.len() + asked.len();
    // (a bevel's border goes on over what fills the hollow edges between two others, where it can)
    let over = (filled.as_ref().filter(|_| chamfer)).and_then(|p| step(p, &out, true));
    let over = over.filter(&good);
    let clean = over.is_some();
    let made = over.or_else(|| {
        // (both ways may do, one of them with chips where the cutters of the second go met the
        // first: the plainer one)
        let before = (filled.as_ref())
            .and_then(|p| step(p, &out, false))
            .filter(&good);
        if chamfer && (before.as_ref()).is_some_and(|p| p.faces.len() <= plainly) {
            return before;
        }
        let after = step(part, &out, false).and_then(|p| step(&p, &hollow, false));
        ([after.filter(&good), before].into_iter().flatten()).min_by_key(plain)
    })?;
    made_by("those that stand out and those that are hollow one after the other");
    Some((made, clean))
}

/// What the plainer of two solids has less of: faces, then edges.
fn plain(part: &Part) -> (usize, usize) {
    (part.faces.len(), part.edges().len())
}

/// The edges of `filled`, `part` with hollow edges bevelled, that join two of the edges `left`
/// (each as it was in `part` and as it is now) where they met: the border of a flat face both run
/// along goes on over what fills the hollow edge between them.
fn filled_between(part: &Part, filled: &Part, left: &[(usize, usize)]) -> Vec<usize> {
    let (was, now) = (part.edges(), filled.edges());
    let tol = 1e-6 * diag_of(part);
    let ends = |e: &Edge| [e.start, e.end];
    let one_of = |v: Vec3, e: &Edge| ends(e).iter().any(|w| (*w - v).length() < tol);
    let mut found = Vec::new();
    for (n, &(a, a_now)) in left.iter().enumerate() {
        for &(b, b_now) in &left[n + 1..] {
            let met = ends(&was[a]).into_iter().any(|v| one_of(v, &was[b]));
            if !met
                || ends(&now[a_now])
                    .into_iter()
                    .any(|v| one_of(v, &now[b_now]))
            {
                continue;
            }
            let joins = |e: &Edge| {
                let [s, t] = ends(e);
                (one_of(s, &now[a_now]) && one_of(t, &now[b_now]))
                    || (one_of(s, &now[b_now]) && one_of(t, &now[a_now]))
            };
            let own = |k: &usize| left.iter().any(|l| l.1 == *k);
            let flat = |e: &Arc<Edge>| -> Vec<usize> {
                let mut of: Vec<usize> = faces_of(filled, e).iter().map(|x| x.0).collect();
                of.retain(|&f| matches!(filled.faces[f].surface, Surface::Plane(_)));
                of
            };
            let on_both = |f: &usize| [a_now, b_now].iter().all(|&k| flat(&now[k]).contains(f));
            let between =
                |k: &usize| !own(k) && joins(&now[*k]) && flat(&now[*k]).iter().any(on_both);
            found.extend((0..now.len()).filter(between));
        }
    }
    found.sort_unstable();
    found.dedup();
    found
}

/// The edges `picked` of `part` rounded in two goes, those the solid is hollow in first, each with
/// one edit of the solid ([`net::rounds`]): the others run on round the ends of what those have
/// filled in. `None` where they are of one kind, or do not meet, or cannot be made so.
fn hollow_first(part: &Part, picked: &[usize], size: f64) -> Option<Part> {
    let all = part.edges();
    let tol = 1e-7 * diag_of(part);
    let (out, hollow): (Vec<usize>, Vec<usize>) =
        (picked.iter()).partition(|&&i| sticks_out(part, &all[i]));
    let ends = |i: usize| [all[i].start, all[i].end];
    let near = |v: Vec3, i: usize| ends(i).iter().any(|w| (*w - v).length() < tol);
    let meets = |i: &usize| ends(*i).iter().any(|v| hollow.iter().any(|&k| near(*v, k)));
    if hollow.len() < 2 || out.len() < 2 || !out.iter().any(meets) {
        return None;
    }
    let filled = net::rounds(part, &hollow, size)?;
    let left = out.iter().map(|&i| remains(&filled, &all[i]));
    net::rounds(&filled, &left.collect::<Option<Vec<_>>>()?, size)
}

/// The edges `picked` of `part`, two outlines that do not touch each other, rounded or bevelled
/// one after the other, either first: rounds that use up what lies between them (both rims of a
/// wall whose corners are sharp inside) may come out in one order only. `None` where they do in
/// neither, or are no such edges.
fn rim_after_rim(
    part: &Part,
    picked: &[usize],
    size: f64,
    chamfer: bool,
    good: &dyn Fn(&Part) -> bool,
) -> Option<Part> {
    let all = part.edges();
    let tol = 1e-6 * diag_of(part);
    let meet = |a: usize, b: usize| {
        let ends = |i: usize| [all[i].start, all[i].end];
        let near = |v: Vec3| ends(b).iter().any(|w| (*w - v).length() < tol);
        a == b || ends(a).into_iter().any(near)
    };
    let mut rims: Vec<Vec<usize>> = Vec::new();
    for &i in picked {
        let mut own = tangent_chain(part, i);
        let (with, others): (Vec<_>, Vec<_>) =
            (rims.into_iter()).partition(|r| r.iter().any(|&a| own.iter().any(|&b| meet(a, b))));
        own.extend(with.into_iter().flatten());
        own.sort_unstable();
        own.dedup();
        rims = others;
        rims.push(own);
    }
    let chain = |p: &Part, own: &[usize]| tangent_chain(p, own[0]).len() >= own.len();
    let [one, other] = &rims[..] else {
        return None;
    };
    if chain(part, one) && chain(part, other) {
        return None;
    }
    // (rounds that do not come near each other are the same in any order)
    let edges = |rim: &[usize]| rim.iter().map(|&i| all[i].clone()).collect::<Vec<_>>();
    let other = edges(other);
    let mut far = one
        .iter()
        .map(|&i| chain::nearest(&all[i], &other, 0.01 * size));
    if far.all(|d| d > 2.5 * size) {
        return None;
    }
    let step = |p: Part, rim: &Vec<usize>| -> Option<Part> {
        let own = rim.iter().map(|&i| remains(&p, &all[i]));
        let own: Vec<usize> = own.collect::<Option<_>>()?;
        let made = match (chain(&p, &own), chamfer) {
            (true, _) => fillet_chain(&p, own[0], size, chamfer),
            (_, true) => chamfer_edges(&p, &own, size),
            (_, false) => fillet_edges(&p, &own, size),
        };
        made.ok()
    };
    let out = [[0, 1], [1, 0]].into_iter().find_map(|order| {
        let first = step(part.clone(), &rims[order[0]])?;
        step(first, &rims[order[1]]).filter(good)
    })?;
    made_by("rims one after another");
    Some(out)
}

/// Bevel the edges `edges` of `part` (indices into [`Part::edges`]) by `size` as one feature, each
/// with the edges running on smoothly from it. What one of them cuts another short by, the other
/// goes on through, so that the order does not matter.
pub fn chamfer_edges(part: &Part, edges: &[usize], size: f64) -> Result<Part, FilletError> {
    if let Some(made) = in_halves(part, edges, |p, e| chamfer_edges(p, e, size)) {
        return made;
    }
    let edges = &sharp_of(part, edges)[..];
    let whole = in_whole_sides(part, edges);
    let (part, edges) = match &whole {
        Some((p, own)) => (p, &own[..]),
        None => (part, edges),
    };
    plainest(part, edges, size, true, || {
        bevelled_at_once(part, edges, size)
    })
    .and_then(|made| none_left(part, edges, made))
}

/// The edges `edges` of `part` rounded or bevelled as `at_once` does it, or in two goes
/// ([`in_two_goes`]) where it cannot, or where some of them are hollow, some stand out and there
/// are more new faces than edges: chips, it may be, where the one kind cuts into the other.
/// Many bevels of both kinds are tried in two goes first, which is the shorter way.
fn plainest(
    part: &Part,
    edges: &[usize],
    size: f64,
    chamfer: bool,
    at_once: impl FnOnce() -> Result<Part, FilletError>,
) -> Result<Part, FilletError> {
    let two = || in_two_goes(part, edges, size, chamfer);
    let all = part.edges();
    let known = edges.iter().all(|&i| i < all.len());
    let some = (edges.iter())
        .filter(|&&i| known && sticks_out(part, &all[i]))
        .count();
    let mixed = known && some > 0 && some < edges.len();
    // (a face for each edge and those that run on from it)
    let mut run: Vec<usize> = Vec::new();
    let faces = match mixed {
        true => {
            let of = &mut run;
            for &i in edges {
                of.extend(tangent_chain(part, i));
            }
            of.sort_unstable();
            of.dedup();
            // (and one for each corner three rounds meet in)
            let corners = match chamfer {
                true => 0,
                false => picked_corners(part, of).len(),
            };
            part.faces.len() + of.len() + corners
        }
        false => usize::MAX,
    };
    let first = (chamfer && mixed && edges.len() > 3).then(two);
    if let Some(Some((made, clean))) = &first {
        if *clean || made.faces.len() <= faces {
            return Ok(made.clone());
        }
    }
    let two = || first.unwrap_or_else(two).map(|p| p.0);
    let done = match at_once() {
        Ok(done) => done,
        Err(e) => return two().ok_or(e),
    };
    // (chips are smaller than the ball, and lie where the two kinds meet: with none there, what is
    // more are faces cut in two)
    let tol = 1e-7 * diag_of(part);
    let ends = |i: usize| [all[i].start, all[i].end];
    let mut meet: Vec<Vec3> = Vec::new();
    for v in run.iter().flat_map(|&i| ends(i)) {
        let mut here = run
            .iter()
            .filter(|&&i| ends(i).iter().any(|w| (*w - v).length() < tol));
        let first = here.next().map(|&i| sticks_out(part, &all[i]));
        if here.any(|&i| Some(sticks_out(part, &all[i])) != first) {
            meet.push(v);
        }
    }
    let small = |p: &Part| {
        let chip = |f: &&Face| {
            let edges = f.loops.iter().flat_map(|l| &l.coedges);
            let Some((lo, hi)) = edges.map(|c| c.edge.extent()).reduce(|a, b| {
                (
                    Vec3::new(a.0.x.min(b.0.x), a.0.y.min(b.0.y), a.0.z.min(b.0.z)),
                    Vec3::new(a.1.x.max(b.1.x), a.1.y.max(b.1.y), a.1.z.max(b.1.z)),
                )
            }) else {
                return false;
            };
            let middle = (lo + hi) * 0.5;
            (hi - lo).length() < size && meet.iter().any(|v| (*v - middle).length() < 4.0 * size)
        };
        p.faces.iter().filter(chip).count()
    };
    if !mixed || done.faces.len() <= faces || (!chamfer && small(&done) <= small(part)) {
        return Ok(done);
    }
    // (of two bevels with as many faces the one with fewer edges: a chip has more of them)
    let plainer = two().filter(|p| match chamfer {
        true => plain(p) < plain(&done),
        false => p.faces.len() < done.faces.len(),
    });
    Ok(plainer.unwrap_or(done))
}

/// [`chamfer_edges`] as one feature, whatever the edges are.
fn bevelled_at_once(part: &Part, edges: &[usize], size: f64) -> Result<Part, FilletError> {
    if size <= 0.0 || !size.is_finite() {
        return Err(FilletError::BadSize);
    }
    let all = part.edges();
    let mut picked: Vec<usize> = edges.to_vec();
    picked.sort_unstable();
    picked.dedup();
    if picked.iter().any(|&i| i >= all.len()) {
        return Err(FilletError::NoSuchEdge);
    }
    picked.retain(|&i| !lies_smooth(part, &all[i]));
    if let Some((turned, picks)) = odd_corners_bevelled(part, &picked, size) {
        return bevelled_at_once(&turned, &picks, size);
    }
    let good =
        |p: &Part| picked.len() < 2 || check::as_the_ball_rolls(part, p, &picked, size, true);
    // (the edges that stand on a rim bevelled whole come after it; where that leaves something of
    // what they take, they come first)
    let on_rims = stand_on_rims(part, &picked);
    let with_last = |last: &[usize]| {
        let first: Vec<usize> = (picked.iter().copied())
            .filter(|i| !last.contains(i))
            .collect();
        let (mut done, mut left) = chain::outlines(part, &first, size, true);
        for &i in last {
            // (as it would be cut alone, right through the rims' bevels)
            match with_first_cutter(part, &done, i, size, true) {
                Some(cut) if left.is_empty() => done = cut,
                _ => left.push(i),
            }
        }
        left.sort_unstable();
        one_by_one(part, done, &left, size, true, &good)
    };
    match with_last(&on_rims) {
        Err(_) if !on_rims.is_empty() => with_last(&[]),
        done => done,
    }
}

/// Those of the edges `picked` of `part` that end in a corner of a plane face whose whole outline
/// is picked, and are not in one themselves.
fn stand_on_rims(part: &Part, picked: &[usize]) -> Vec<usize> {
    let all = part.edges();
    let index = |e: &Arc<Edge>| all.iter().position(|x| Arc::ptr_eq(x, e));
    // (those of parallel faces together: a plate's top and its foot)
    let mut rims: Vec<(Vec3, Vec<Vec<usize>>)> = Vec::new();
    for f in &part.faces {
        let Surface::Plane(at) = &f.surface else {
            continue;
        };
        let n = at.z / at.z.length();
        for l in &f.loops {
            let Some(own) = (l.coedges.iter())
                .map(|c| index(&c.edge).filter(|i| picked.contains(i)))
                .collect::<Option<Vec<usize>>>()
            else {
                continue;
            };
            match rims.iter_mut().find(|r| r.0.cross(n).length() < 1e-9) {
                Some(r) => r.1.push(own),
                None => rims.push((n, vec![own])),
            }
        }
    }
    let tol = 1e-7 * diag_of(part);
    let meet = |a: usize, b: usize| {
        let ends = |i: usize| [all[i].start, all[i].end];
        let near = |v: Vec3| ends(b).iter().any(|w| (*w - v).length() < tol);
        ends(a).into_iter().any(near)
    };
    // (those with the most arcs first, then those with the most edges; of two that share a corner
    // only one goes whole)
    rims.sort_by_key(|(_, r)| {
        let edges = || r.iter().flatten();
        let bent = edges().filter(|&&i| !matches!(all[i].curve, Curve::Line { .. }));
        std::cmp::Reverse((bent.count(), edges().count()))
    });
    let mut whole: Vec<Vec<usize>> = Vec::new();
    for r in rims.into_iter().flat_map(|r| r.1) {
        let mut before = whole.iter().flatten();
        if !before.any(|&a| r.iter().any(|&b| a == b || meet(a, b))) {
            whole.push(r);
        }
    }
    let rim = |i: usize| whole.iter().flatten().any(|&k| k == i);
    let others = picked.iter().copied().filter(|&i| !rim(i));
    others
        .filter(|&i| whole.iter().flatten().any(|&k| meet(i, k)))
        .collect()
}

/// `part` with those of the edges `picked` bevelled that turn the other way than the two they meet
/// in a corner (the upright edges in a pocket's corners, with its rim), and the edges left to
/// bevel in it: the others, and in every such corner the one the bevel has put between the two,
/// which they run on along. `None` where there is no such corner, or it does not come out so.
fn odd_corners_bevelled(part: &Part, picked: &[usize], size: f64) -> Option<(Part, Vec<usize>)> {
    let all = part.edges();
    let corners = picked_corners(part, picked);
    let odd: Vec<(Vec3, usize, Vec<usize>)> = (corners.into_iter())
        .filter_map(|(v, here)| odd_one(part, &here).map(|i| (v, i, here)))
        .collect();
    // (one that runs into a corner another is the odd one of comes after that: a boss's foot
    // after the upright edge it runs round)
    let after = |i: usize| (odd.iter()).any(|(_, k, here)| *k != i && here.contains(&i));
    let free: Vec<usize> = odd.iter().map(|o| o.1).filter(|&i| !after(i)).collect();
    let mut odd = odd;
    odd.retain(|o| free.is_empty() || free.contains(&o.1));
    if odd.is_empty() {
        return None;
    }
    let tol = 1e-6 * diag_of(part);
    let mut first: Vec<usize> = odd.iter().map(|o| o.1).collect();
    // (with those that join two of them round such an edge's bevel)
    let ends = |i: usize| [all[i].start, all[i].end];
    let joins = |i: usize| {
        let near = |v: Vec3, k: usize| ends(k).iter().any(|w| (*w - v).length() < tol);
        let alike = |k: usize| sticks_out(part, &all[k]) == sticks_out(part, &all[i]);
        let at = |v: Vec3| first.iter().any(|&k| k != i && near(v, k) && alike(k));
        ends(i).into_iter().all(at)
    };
    let joining: Vec<usize> = (picked.iter().copied())
        .filter(|&i| !first.contains(&i) && joins(i))
        .collect();
    first.extend(joining);
    first.sort_unstable();
    first.dedup();
    let (done, left) = chain::outlines(part, &first, size, true);
    let out = one_by_one(part, done, &left, size, true, &|_| true).ok()?;
    let now = out.edges();
    let rest = picked.iter().filter(|i| !first.contains(i));
    let mut picks: Vec<usize> = rest
        .map(|&i| remains(&out, &all[i]))
        .collect::<Option<_>>()?;
    for (v, i, here) in &odd {
        // where the other two begin now
        let begins = |k: usize| {
            let e = &now[remains(&out, &all[k])?];
            let nearer = (e.start - *v).length() < (e.end - *v).length();
            Some(if nearer { e.start } else { e.end })
        };
        let others = here.iter().filter(|k| *k != i).map(|&k| begins(k));
        let ends = others.collect::<Option<Vec<Vec3>>>()?;
        let near = |p: Vec3, q: Vec3| (p - q).length() < tol;
        let between = |e: &Arc<Edge>| {
            (near(e.start, ends[0]) && near(e.end, ends[1]))
                || (near(e.start, ends[1]) && near(e.end, ends[0]))
        };
        picks.push(now.iter().position(between)?);
    }
    picks.sort_unstable();
    picks.dedup();
    Some((out, picks))
}

/// [`fillet_edges`] with the faces' curvature running on into the rounds (see [`smooth_rounds`]).
pub fn fillet_edges_smooth(part: &Part, edges: &[usize], size: f64) -> Result<Part, FilletError> {
    smooth_rounds(part, &fillet_edges(part, edges, size)?, size)
}

/// The corners of `part` where three edges and nothing else meet, all of them `picked`.
fn picked_corners(part: &Part, picked: &[usize]) -> Vec<(Vec3, Vec<usize>)> {
    let all = part.edges();
    let tol = 1e-7 * diag_of(part);
    let mut corners: Vec<(Vec3, Vec<usize>)> = Vec::new();
    for v in picked.iter().flat_map(|&i| [all[i].start, all[i].end]) {
        if corners.iter().any(|(w, _)| (*w - v).length() < tol) {
            continue;
        }
        let at = |p: Vec3| (p - v).length() < tol;
        let here: Vec<usize> = (0..all.len())
            .filter(|&i| at(all[i].start) || at(all[i].end))
            .collect();
        let open = here.iter().all(|&i| !(at(all[i].start) && at(all[i].end)));
        if here.len() == 3 && open && here.iter().all(|i| picked.contains(i)) {
            corners.push((v, here));
        }
    }
    corners
}

/// Of the three edges `here` that meet in a corner the one that turns the other way than the other
/// two (the upright edge in a pocket's corner), if there is one.
fn odd_one(part: &Part, here: &[usize]) -> Option<usize> {
    let all = part.edges();
    let out: Vec<usize> = (here.iter().copied())
        .filter(|&i| sticks_out(part, &all[i]))
        .collect();
    match out[..] {
        [one] => Some(one),
        [_, _] => here.iter().copied().find(|i| !out.contains(i)),
        _ => None,
    }
}

/// Of the edges `picked` of `part` those to be rounded before the others: at every corner where
/// three of them (and nothing else) meet, one. Its round lets the other two run on smoothly into
/// each other round the corner. It is the one that turns the other way than those two (the
/// upright edge in a pocket's corner); where all three turn alike, one that stands square on a flat
/// face the other two lie in (they make a flat chain then), or any one. Told with them are those
/// that stand so but run on round their other end's corner: with the edge they run on into they
/// go before the two.
fn firsts(part: &Part, picked: &[usize]) -> (Vec<usize>, Vec<usize>) {
    let corners = picked_corners(part, picked);
    let mut first: Vec<usize> = Vec::new();
    let mut alike = Vec::new();
    for (_, here) in &corners {
        match odd_one(part, here) {
            Some(i) => first.push(i),
            None => alike.push(here),
        }
    }
    // (one that leads to a corner that has none yet either serves both; one that leads to a
    // corner that has would give that corner two)
    let mut before = Vec::new();
    for here in &alike {
        if here.iter().any(|i| first.contains(i)) {
            continue;
        }
        let rank = |i: usize| {
            let other = corners.iter().map(|c| &c.1).filter(|c| c != here);
            let mut other = other.filter(|c| c.contains(&i));
            let far = match other.next() {
                Some(c) if c.iter().any(|i| first.contains(i)) => 2,
                Some(c) if alike.contains(&c) => 0,
                _ => 1,
            };
            (far == 2, !stands_square(part, i, here), far)
        };
        let square = here.iter().copied().find(|&i| !rank(i).1);
        match square.filter(|&i| rank(i).0) {
            Some(i) => before.push(i),
            None => first.extend(here.iter().copied().min_by_key(|&i| rank(i))),
        }
    }
    first.sort_unstable();
    first.dedup();
    (first, before)
}

/// Whether the edge `i`, one of the three `here` that meet in a corner, is a line square to a flat
/// face the other two lie in.
fn stands_square(part: &Part, i: usize, here: &[usize]) -> bool {
    let all = part.edges();
    let Curve::Line { dir, .. } = all[i].curve else {
        return false;
    };
    let on = |k: usize| faces_of(part, &all[k]).into_iter().map(|(f, _)| f);
    let mut others = here.iter().copied().filter(|&k| k != i);
    let (Some(j), Some(k)) = (others.next(), others.next()) else {
        return false;
    };
    let shared = on(j).find(|&f| on(k).any(|g| g == f));
    shared.is_some_and(|f| match &part.faces[f].surface {
        Surface::Plane(w) => w.z.cross(dir).length() < 1e-6 * dir.length(),
        _ => false,
    })
}

/// The edges `lone` of `part` in the order in which their rounds can end on each other: where
/// two of them meet at a corner whose third edge stays as it is, the one that reaches farther
/// along that edge first. (The other then ends on its round; the other way round that one would
/// have to end on the round and on the face beside it.) In the order given where nothing is
/// told, or where each would have to be before the next all round.
fn farthest_first(part: &Part, lone: &[usize], size: f64) -> Vec<usize> {
    let all = part.edges();
    let tol = 1e-7 * diag_of(part);
    let at = |i: usize, v: Vec3| {
        [all[i].start, all[i].end]
            .iter()
            .any(|w| (*w - v).length() < tol)
    };
    let faces = |i: usize| faces_of(part, &all[i]).into_iter().map(|(f, _)| f);
    let mut before: Vec<(usize, usize)> = Vec::new();
    for &i in lone {
        for v in [all[i].start, all[i].end] {
            let here: Vec<usize> = (0..all.len()).filter(|&k| at(k, v)).collect();
            let others = here.iter().copied().filter(|&k| k != i);
            let [j, k] = others.collect::<Vec<_>>()[..] else {
                continue;
            };
            let (j, side) = if lone.contains(&j) { (j, k) } else { (k, j) };
            if !lone.contains(&j) || lone.contains(&side) {
                continue;
            }
            let reach = |i: usize| {
                let f = faces(i).find(|&f| faces(side).any(|g| g == f))?;
                direct_free::reach_along(part, &all[i], &all[side], f, v, size)
            };
            if let (Some(a), Some(b)) = (reach(i), reach(j)) {
                if a > b + 1e-6 * size {
                    before.push((i, j));
                }
            }
        }
    }
    let mut left = lone.to_vec();
    let mut order = Vec::new();
    while !left.is_empty() {
        let free = |j: &usize| !before.iter().any(|(a, b)| b == j && left.contains(a));
        let next = left.iter().position(free).unwrap_or(0);
        order.push(left.remove(next));
    }
    order
}

/// Whether the solid stands out in the edge (and is not hollow there).
fn sticks_out(part: &Part, edge: &Arc<Edge>) -> bool {
    let [(f, along), (g, _)] = faces_of(part, edge)[..] else {
        return true;
    };
    let (a, b) = edge.range();
    let t = 0.5 * (a + b);
    let p = edge.curve.point(t);
    let step = 1e-4 * (b - a);
    let d = (edge.curve.point(t + step) - edge.curve.point(t - step)) * step.signum();
    let d = if (b > a) == along { d } else { d * -1.0 };
    let normal = |f: usize| {
        let face = &part.faces[f];
        let (u, v) = face.surface.inverse(p, None);
        face.surface.normal(u, v) * if face.same_sense { 1.0 } else { -1.0 }
    };
    normal(f).cross(normal(g)).dot(d) > 0.0
}

/// The edges `picked` of `part` rounded or bevelled one after another in `out`, which is `part`
/// with others done already: one at each corner of three ([`firsts`]), then the tangent chains
/// whole, while they are as they were (what an earlier round leaves can run on smoothly from an
/// edge, and is none of its chain), then the edges that are alone.
fn one_by_one(
    part: &Part,
    out: Part,
    picked: &[usize],
    size: f64,
    chamfer: bool,
    good: &dyn Fn(&Part) -> bool,
) -> Result<Part, FilletError> {
    let all = part.edges();
    let (first, before) = match chamfer {
        true => (Vec::new(), Vec::new()),
        false => firsts(part, picked),
    };
    // (the other edges of those corners run on round them then)
    let round_a_corner = |i: usize| {
        let ends = |i: usize| [all[i].start, all[i].end];
        let tol = 1e-7 * diag_of(part);
        let at = first.iter().flat_map(|&f| ends(f));
        let mut at = at.filter(|v| ends(i).iter().any(|w| (*w - *v).length() < tol));
        at.any(|v| {
            let here = (0..all.len()).filter(|&k| ends(k).iter().any(|w| (*w - v).length() < tol));
            here.clone().count() == 3 && here.clone().all(|k| picked.contains(&k))
        })
    };
    let rest = picked.iter().copied().filter(|i| !first.contains(i));
    let (mut chained, lone): (Vec<usize>, Vec<usize>) =
        rest.partition(|&i| chain::tangent_chain(part, i).len() > 1 || round_a_corner(i));
    chained.sort_by_key(|i| !before.contains(i));
    let (links, first): (Vec<usize>, Vec<usize>) =
        (first.iter()).partition(|&&i| chain::tangent_chain(part, i).len() > 1);
    // (of a chain any edge stands for it all: another may be gone with a neighbour's round)
    let [links, chained] = [links, chained].map(|edges| {
        let mut every: Vec<usize> = Vec::new();
        for i in edges {
            let mut of = chain::tangent_chain(part, i);
            let at = of.iter().position(|&k| k == i).unwrap_or(0);
            of.rotate_left(at);
            of.retain(|k| !every.contains(k));
            every.extend(of);
        }
        (every, true)
    });
    let lone = match chamfer {
        // (what fills in a hollow edge first: the bevels of the rims at its ends cut it off)
        true => {
            let (out, hollow): (Vec<usize>, Vec<usize>) =
                (lone.into_iter()).partition(|&i| sticks_out(part, &all[i]));
            [hollow, out].concat()
        }
        false => farthest_first(part, &lone, size),
    };
    let [first, lone] = [first, lone].map(|edges| (edges, false));
    // (a round that must follow a curved face at one end cannot meet others in mitres at the
    // other: it goes first, and they meet it)
    let (mut curved, flat): (Vec<usize>, Vec<usize>) =
        (lone.0.iter()).partition(|&&i| ends_on_a_curved_face(part, &all[i]));
    curved.extend(flat);
    if !chamfer {
        curved = farthest_first(part, &curved, size);
    }
    let curved = (curved, false);
    let shares = |i: usize, k: usize| {
        let tol = 1e-7 * diag_of(part);
        let ends = |i: usize| [all[i].start, all[i].end];
        let near = |v: &Vec3, w: &Vec3| (*v - *w).length() < tol;
        ends(i).iter().any(|v| ends(k).iter().any(|w| near(v, w)))
    };
    let meets_another = |i: usize| picked.iter().any(|&k| k != i && shares(i, k));
    let by_a_hollow = |i: usize| {
        let mut others = picked.iter().filter(|&&k| k != i && shares(i, k));
        sticks_out(part, &all[i]) && others.any(|&k| !sticks_out(part, &all[k]))
    };
    let step = |on: &Part, &(i, whole): &(usize, bool)| -> Result<Part, FilletError> {
        let mut out = on.clone();
        let plain = matches!(all[i].curve, Curve::Line { .. } | Curve::Circle { .. });
        let meets = !whole && meets_another(i);
        let free = !plain && meets;
        let closing = if meets {
            Closing::Mitre
        } else {
            Closing::Point
        };
        // (it stops where it runs on round what another has filled in)
        let filled = !chamfer && by_a_hollow(i);
        let mut stops = false;
        // (cut in two by a round across it, it is there twice; cut to nothing, or taken with
        // its chain, not at all)
        for _ in 0..4 {
            let Some(i) = remains(&out, &all[i]) else {
                break;
            };
            if whole {
                out = chain::fillet_chain(&out, i, size, chamfer)?;
                continue;
            }
            let (on, i) = chain::whole_stretch(&out, i).unwrap_or((out, i));
            stops |= filled && runs_on_beside(&on, i);
            // (where others end on this round it goes on past the corner: a line's and an arc's
            // always do, a strip's own surface stops there)
            let direct = || {
                let made = direct_free::free_direct(&on, i, size, false, true);
                let made = made.filter(rim_result_is_sound)?;
                made_by("the edit between any faces");
                Some(made)
            };
            let direct = (free && !chamfer).then(direct).flatten();
            out = match direct {
                Some(made) => made,
                None => fillet_with_retries(&on, i, size, None, chamfer, closing)?,
            };
        }
        // (cut short by an earlier round, it may have ended there: it goes on to where the edge
        // of the part as given ended)
        if !whole && !stops && !reaches_its_ends(part, &out, i, size, chamfer) {
            if let Some(better) = with_first_cutter(part, on, i, size, chamfer) {
                made_by("a cutter along the edge as it was");
                return Ok(better);
            }
        }
        Ok(out)
    };
    // (in any order they meet alike, but not in every one can each be made)
    let mut orders: Vec<Vec<(usize, bool)>> = Vec::new();
    for then in [[&chained, &curved], [&chained, &lone], [&curved, &chained]] {
        let steps = [&links, &first].into_iter().chain(then);
        let steps = steps.flat_map(|(edges, whole)| edges.iter().map(|&i| (i, *whole)));
        let steps: Vec<(usize, bool)> = steps.collect();
        if !orders.contains(&steps) {
            orders.push(steps);
        }
    }
    // (a few that run round each other's corners: the others first, too, and those in the middle,
    // which the ones on both their sides end on then)
    if (2..=8).contains(&lone.0.len()) {
        let tol = 1e-7 * diag_of(part);
        let ends = |i: usize| [all[i].start, all[i].end];
        let near = |a: Vec3, b: usize| ends(b).iter().any(|w| (*w - a).length() < tol);
        let met = |i: usize| {
            let by = |v: &Vec3| lone.0.iter().any(|&k| k != i && near(*v, k));
            ends(i).iter().filter(|v| by(v)).count()
        };
        let turned: Vec<usize> = lone.0.iter().rev().copied().collect();
        let mut inmost = lone.0.clone();
        let bent = |i: usize| !matches!(all[i].curve, Curve::Line { .. });
        inmost.sort_by_key(|&i| std::cmp::Reverse((met(i), bent(i))));
        // (every other one of a row, then those between)
        let mut apart: Vec<usize> = Vec::new();
        for &i in &inmost {
            if !(ends(i).iter()).any(|v| apart.iter().any(|&k| near(*v, k))) {
                apart.push(i);
            }
        }
        inmost.sort_by_key(|i| !apart.contains(i));
        for then in [turned, inmost] {
            let steps = [&links, &first, &chained].into_iter();
            let steps = steps.flat_map(|(edges, whole)| edges.iter().map(|&i| (i, *whole)));
            let then = then.into_iter().map(|i| (i, false));
            let steps: Vec<(usize, bool)> = steps.chain(then).collect();
            if !orders.contains(&steps) {
                orders.push(steps);
            }
        }
    }
    let mut last = None;
    // the order tried before, and the solid after each of its steps up to the one that failed:
    // what the next one begins with alike is not made again
    let mut before: (Vec<(usize, bool)>, Vec<Part>) = (Vec::new(), Vec::new());
    let mut plainest: Option<Part> = None;
    // (once all have failed: the edge the last one failed at before the others, a few times)
    let mut more = 3;
    let mut next = 0;
    while next < orders.len() {
        let steps = orders[next].clone();
        next += 1;
        // (many edges take long: another order for them only where their rounds run together)
        if picked.len() > 24 && !matches!(last, None | Some(FilletError::RunTogether)) {
            break;
        }
        let alike = steps.iter().zip(&before.0).take_while(|(a, b)| a == b);
        let alike = alike.count();
        if alike > before.1.len() {
            // (it would fail at the same step)
            continue;
        }
        let mut made = std::mem::take(&mut before.1);
        made.truncate(alike);
        let failed = steps[alike..].iter().find_map(|s| {
            let done = step(made.last().unwrap_or(&out), s);
            done.map(|p| made.push(p)).err()
        });
        let Some(e) = failed else {
            let done = made.pop().unwrap_or_else(|| out.clone());
            let faces = done.faces.len();
            if plainest.as_ref().is_some_and(|p| p.faces.len() <= faces) {
                // (no better than what there is)
            } else if good(&done) {
                // (one face for each: nothing plainer to be had. With more of them, a few edges
                // may come out plainer in another order)
                if faces <= out.faces.len() + steps.len() || lone.0.len() > 8 {
                    return Ok(done);
                }
                plainest = Some(done);
            } else {
                last = Some(FilletError::RunTogether);
            }
            before = (steps, made);
            continue;
        };
        last = last.or(Some(e));
        if next == orders.len() && plainest.is_none() && more > 0 && made.len() < steps.len() {
            more -= 1;
            let mut sooner = steps.clone();
            sooner[..=made.len()].rotate_right(1);
            if !orders.contains(&sooner) {
                orders.push(sooner);
            }
        }
        before = (steps, made);
    }
    plainest.ok_or(last.unwrap_or(FilletError::Degenerate))
}

/// Whether the round (or the chamfer) of the edge `i` of `part`, in `done` with others, takes off
/// (or fills in) close to the edge's ends what it does alone.
fn reaches_its_ends(part: &Part, done: &Part, i: usize, size: f64, chamfer: bool) -> bool {
    let edges = part.edges();
    let places = free::by_the_ends(part, &edges[i], size, chamfer);
    let mut params = crate::tess::TessParams::for_part(done);
    params.deflection = params.deflection.min(0.03 * size);
    let tree = |p: &Part| nurbix_mesh::tree::Tree::new(&crate::tess::tessellate_part(p, &params).0);
    let now = tree(done);
    let mut left = places.into_iter().filter(|(p, off)| now.inside(*p) == *off);
    let Some(first) = left.next() else {
        return true;
    };
    let left: Vec<(Vec3, bool)> = std::iter::once(first).chain(left).collect();
    // (another face may stand there: what the edge takes alone tells)
    let was = tree(part);
    let Ok(alone) = fillet_edge(part, i, size, chamfer) else {
        return true;
    };
    let alone = tree(&alone);
    !(left.iter()).any(|(p, off)| was.inside(*p) == *off && alone.inside(*p) != *off)
}

/// The edge `i` of `part` rounded or bevelled in `on`, which is `part` with others done, by
/// a cutter along the edge as it was, where that reaches the edge's ends.
fn with_first_cutter(part: &Part, on: &Part, i: usize, size: f64, chamfer: bool) -> Option<Part> {
    let own = [part.edges()[i].clone()];
    [Ends::Through, Ends::Flat, Ends::Chain]
        .into_iter()
        .find_map(|ends| {
            let cutter = edge_cutter_opts(part, i, size, None, chamfer, None, 1.0, ends).ok()?;
            let op = match cutter.add {
                true => BoolOp::Union,
                false => BoolOp::Subtract,
            };
            let mut out = boolean(on, &cutter.part, op).ok()?;
            if check::cutter_shows(on, (&own[0], &cutter.part, cutter.add), &out, size) > SHOWS {
                return None;
            }
            out = ends_made_whole(on, out);
            out.name = part.name.clone();
            out.color = part.color;
            let good = rim_result_is_sound(&out)
                && free::cutter_served(part, &out, &own, size, chamfer)
                && reaches_its_ends(part, &out, i, size, chamfer)
                && (!cutter.add || fills_as_alone(part, on, &out, i, size, chamfer));
            good.then_some(out)
        })
}

/// Whether `done`, which is `on` (`part` with others done) with the edge `i` filled in, is filled
/// only where that edge does so alone, and not where another round has taken off.
fn fills_as_alone(part: &Part, on: &Part, done: &Part, i: usize, size: f64, chamfer: bool) -> bool {
    let Ok(alone) = fillet_edge(part, i, size, chamfer) else {
        return false;
    };
    let mut params = crate::tess::TessParams::for_part(done);
    params.deflection = params.deflection.min(0.02 * size);
    let mesh = |p: &Part| crate::tess::tessellate_part(p, &params).0;
    let tree = |p: &Part| nurbix_mesh::tree::Tree::new(&mesh(p));
    let (was, before, alone) = (tree(part), tree(on), tree(&alone));
    let made = mesh(done);
    // places a little under the skin
    let mut places = made.triangles.iter().flat_map(|t| {
        let [a, b, c] = t.map(|k| made.vertices[k as usize]);
        let n = (b - a).cross(c - a);
        let n = n / n.length().max(1e-300);
        let mid = (a + b + c) / 3.0;
        [mid, (mid + a) * 0.5, (mid + b) * 0.5, (mid + c) * 0.5].map(|p| p - n * (0.1 * size))
    });
    let wrong = |p: Vec3| !before.inside(p) && (was.inside(p) || !alone.inside(p));
    // (one that lies on a face is told by what is around it)
    let by = 0.03 * size;
    let around = [
        Vec3::new(by, 0.0, 0.0),
        Vec3::new(0.0, by, 0.0),
        Vec3::new(0.0, 0.0, by),
    ];
    !places.any(|p| wrong(p) && around.iter().all(|d| wrong(p + *d) && wrong(p - *d)))
}

/// The edge of `part` that is still where `edge` was, wholly or a piece of it, and still sharp.
fn remains(part: &Part, edge: &Edge) -> Option<usize> {
    let tol = 1e-6 * diag_of(part);
    let (a, b) = edge.range();
    let all = part.edges();
    let on = |e: &Edge, k: f64| {
        let t = a + (b - a) * k;
        let (p, way) = (edge.curve.point(t), edge.curve.tangent(t));
        // (an edge that only ends there goes another way)
        let along = |d: Vec3| way.cross(d).length() < 1e-3 * way.length() * d.length();
        let (c, d) = e.range();
        let (c, d) = (c.min(d), c.max(d));
        let t = e.curve.inverse(p);
        let within = [t, t + std::f64::consts::TAU, t - std::f64::consts::TAU];
        let round = matches!(e.curve, Curve::Circle { .. } | Curve::Ellipse { .. });
        let within = within[..if round { 3 } else { 1 }].iter();
        let slack = 1e-9 * (d - c).abs();
        within.copied().any(|t| t > c - slack && t < d + slack)
            && (e.curve.point(t) - p).length() < tol
            && along(e.curve.tangent(t))
    };
    [0.5, 0.3, 0.7, 0.1, 0.9].iter().find_map(|&k| {
        all.iter().position(|e| {
            // (nor is it one that leaves it smoothly right there)
            !e.is_degenerate()
                && on(e, k)
                && (on(e, k + 2e-3) || on(e, k - 2e-3))
                && !lies_smooth(part, e)
        })
    })
}

/// Resolve `edge` in `part` and round or bevel it.
pub fn fillet_ref(
    part: &Part,
    edge: &EdgeRef,
    size: f64,
    chamfer: bool,
) -> Result<Part, FilletError> {
    let index = edge.resolve(part).ok_or(FilletError::NoSuchEdge)?;
    fillet_edge(part, index, size, chamfer)
}

/// [`fillet_ref`] with an optional end size (variable radius).
pub fn fillet_ref_var(
    part: &Part,
    edge: &EdgeRef,
    size: f64,
    size_end: Option<f64>,
    chamfer: bool,
) -> Result<Part, FilletError> {
    let index = edge.resolve(part).ok_or(FilletError::NoSuchEdge)?;
    match size_end {
        Some(end) => fillet_edge_var(part, index, size, end, chamfer),
        None => fillet_edge(part, index, size, chamfer),
    }
}

/// Fillet whose radius (chamfer distance) runs linearly from `size` at the edge start to
/// `size_end` at its end.
pub fn fillet_edge_var(
    part: &Part,
    edge_index: usize,
    size: f64,
    size_end: f64,
    chamfer: bool,
) -> Result<Part, FilletError> {
    fillet_with_retries(
        part,
        edge_index,
        size,
        Some(size_end),
        chamfer,
        Closing::Never,
    )
}

/// Whether an edited part tessellates into a closed solid (checked before it replaces the
/// operand).
fn rim_result_is_sound(part: &Part) -> bool {
    let (mut m, rep) = crate::tess::tessellate_part(part, &crate::tess::TessParams::for_part(part));
    m.weld(1e-5);
    rep.failed_faces == 0 && m.is_watertight() && m.signed_volume() > 0.0
}

/// How far a face's surface is from its own edges' ends: nothing in a solid made here, up to a
/// hundredth of a millimetre and more in some imported ones.
fn apart(part: &Part, face: usize) -> f64 {
    let f = &part.faces[face];
    let rims = f.loops.iter().flat_map(|l| &l.coedges);
    rims.map(|c| {
        let (u, v) = f.surface.inverse(c.edge.start, None);
        (f.surface.point(u, v) - c.edge.start).length()
    })
    .fold(0.0, f64::max)
}

/// [`apart`], the most of any face's.
fn loose(part: &Part) -> f64 {
    let faces = 0..part.faces.len();
    faces.map(|f| apart(part, f)).fold(0.0, f64::max)
}

/// How far the edges of `done` that `part` did not have run beside their faces at most, by a few
/// places on each.
fn astray(part: &Part, done: &Part) -> f64 {
    let old: Vec<*const Edge> = part.edges().iter().map(Arc::as_ptr).collect();
    let mut most = 0.0f64;
    for f in &done.faces {
        let rims = f.loops.iter().flat_map(|l| &l.coedges);
        for c in rims.filter(|c| !old.contains(&Arc::as_ptr(&c.edge))) {
            let (a, b) = c.edge.range();
            for k in 0..=8 {
                let p = c.edge.curve.point(a + (b - a) * k as f64 / 8.0);
                let (u, v) = f.surface.inverse(p, None);
                most = most.max((f.surface.point(u, v) - p).length());
            }
        }
    }
    most
}

/// Whether a cutter boolean's result closes up: tessellated coarse, as booleans see their
/// operands (whether the faces meet does not hang on refining inside them).
fn cut_result_is_sound(part: &Part) -> bool {
    let params = crate::tess::TessParams {
        refine: false,
        ..crate::tess::TessParams::for_part(part)
    };
    let (mut m, rep) = crate::tess::tessellate_part(part, &params);
    m.weld(1e-5);
    rep.failed_faces == 0 && m.is_watertight() && m.signed_volume() > 0.0
}

/// Whether a round may close in a point at an end (see [`free::pointed_edge_fillet`]).
#[derive(Clone, Copy, PartialEq)]
enum Closing {
    /// Not that of an edge of a chain rounded edge after edge (the ball would shrink to nothing
    /// at every vertex of the chain).
    Never,
    /// That of an edge alone in its tangent chain.
    Point,
    /// So may that of an edge that meets others to be rounded with it, but it ends on their
    /// rounds in a mitre where it can.
    Mitre,
}

/// Those of `edges` at which two faces meet at an angle: the others only part a side in pieces
/// (picked with everything else), and there is nothing to round.
fn sharp_of(part: &Part, edges: &[usize]) -> Vec<usize> {
    let all = part.edges();
    let smooth = |i: usize| all.get(i).is_some_and(|e| lies_smooth(part, e));
    edges.iter().copied().filter(|&i| !smooth(i)).collect()
}

/// `made`, if none of the edges `picked` of `part` is still there as it was: a step that leaves
/// one out says so.
fn none_left(part: &Part, picked: &[usize], made: Part) -> Result<Part, FilletError> {
    let (all, now) = (part.edges(), made.edges());
    let still = |i: &usize| (all.get(*i)).is_some_and(|e| now.iter().any(|x| Arc::ptr_eq(x, e)));
    match picked.iter().any(still) {
        true => Err(FilletError::NotStraight),
        false => Ok(made),
    }
}

/// What `make` gives with the edges `picked` that are one closed free-form curve (the mouth of a
/// hole in a round wall, as other programs write it) in two halves each; `None` where none are.
fn in_halves(
    part: &Part,
    picked: &[usize],
    make: impl Fn(&Part, &[usize]) -> Result<Part, FilletError>,
) -> Option<Result<Part, FilletError>> {
    let (halved, halves) = part.rings_halved();
    let all = part.edges();
    let of = |i: &usize| {
        halves
            .iter()
            .find(|h| all.get(*i).is_some_and(|e| Arc::ptr_eq(e, &h.0)))
    };
    if !picked.iter().any(|i| of(i).is_some()) {
        return None;
    }
    let now = halved.edges();
    let place = |e: &Arc<Edge>| now.iter().position(|x| Arc::ptr_eq(x, e));
    let mut own = Vec::new();
    for i in picked {
        match (of(i), all.get(*i)) {
            (Some((_, two)), _) => own.extend(two.iter().filter_map(place)),
            (None, Some(e)) => own.extend(place(e)),
            (None, None) => return Some(Err(FilletError::NoSuchEdge)),
        }
    }
    Some(make(&halved, &own).map(|mut made| {
        crate::topo::rings_whole(&mut made.faces, &halves);
        made
    }))
}

/// `part` with the flat faces in pieces about the ends of the edges `picked` made whole (a boolean
/// parts a side along another solid's top: there an edge's end is no corner like any other), and
/// those edges' places in it; `None` where none are.
fn in_whole_sides(part: &Part, picked: &[usize]) -> Option<(Part, Vec<usize>)> {
    let all = part.edges();
    let tol = 1e-7 * diag_of(part);
    let own: Vec<&Arc<Edge>> = picked.iter().map(|&i| all.get(i)).collect::<Option<_>>()?;
    let near = |v: Vec3| {
        own.iter()
            .any(|e| (v - e.start).length() < tol || (v - e.end).length() < tol)
    };
    let parts_a_side = |(i, e): (usize, &Arc<Edge>)| {
        (near(e.start) || near(e.end)) && !picked.contains(&i) && lies_smooth(part, e)
    };
    if !all.iter().enumerate().any(parts_a_side) {
        return None;
    }
    let (whole, own) = net::made_whole(part, picked);
    if whole.faces.len() == part.faces.len() {
        return None;
    }
    let now = whole.edges();
    let place = |e: &Arc<Edge>| now.iter().position(|x| Arc::ptr_eq(x, e));
    let at: Vec<usize> = own.iter().map(place).collect::<Option<_>>()?;
    Some((whole, at))
}

/// `out`, which is `part` after a cutter, with the flat ends of what fills in a hollow edge made one
/// with the faces of the part they lie in (a stretch of a rim left between the two would be taken
/// for one that can still be rounded), and the edges the cutter's own corners have parted whole.
fn ends_made_whole(part: &Part, out: Part) -> Part {
    let tol = 1e-7 * diag_of(part);
    let was = part.edges();
    let alike = |a: &Edge, b: &Edge| {
        let near = |v: Vec3, w: Vec3| (v - w).length() < tol;
        near(a.start, b.start) && near(a.end, b.end) || near(a.start, b.end) && near(a.end, b.start)
    };
    let new = |e: &Arc<Edge>| !was.iter().any(|w| alike(w, e));
    let seams: Vec<Arc<Edge>> = (out.edges().into_iter())
        .filter(|e| new(e) && lies_smooth(&out, e))
        .collect();
    let mut whole = match seams.is_empty() {
        true => out.clone(),
        false => chain::merged_planes(&out, &seams),
    };
    // (and the rims about them, which the cutter's own corners have parted)
    let rims: Vec<Arc<Edge>> = whole.edges().into_iter().filter(new).collect();
    if let Some((joined, _)) = chain::joined_stretches(&whole, &rims) {
        whole = joined;
    }
    let fewer = whole.edges().len() < out.edges().len();
    match fewer && rim_result_is_sound(&whole) && loose(&whole) <= loose(&out).max(tol) {
        true => whole,
        false => out,
    }
}

/// Whether the edge `i` of `part` runs on smoothly at an end into another, one of its faces giving
/// way there to one it is smooth with: a rim that an earlier round has filled in the corner of.
fn runs_on_beside(part: &Part, i: usize) -> bool {
    let tol = 1e-5 * diag_of(part).max(1.0);
    part.edges().get(i).is_some_and(|e| {
        let on = |v: Vec3| direct_free::onward(part, e, v, tol).is_some();
        on(e.start) || on(e.end)
    })
}

/// Run the cutter boolean, retrying with other clearances when the first attempt degenerates
/// (boundary that cannot be rebuilt, operand not closed, tessellation trouble).
fn fillet_with_retries(
    part: &Part,
    edge_index: usize,
    size: f64,
    size_end: Option<f64>,
    chamfer: bool,
    closing: Closing,
) -> Result<Part, FilletError> {
    let points = closing != Closing::Never;
    // circles written as NURBS made circles again: the exact rim edits know them
    let circled = crate::circles::exact_circles(part);
    let part = circled.as_ref().unwrap_or(part);
    let whole = in_whole_sides(part, &[edge_index]);
    let (part, edge_index) = match &whole {
        Some((p, own)) => (p, own[0]),
        None => (part, edge_index),
    };
    // circular rims are edited exactly, without a boolean
    if size_end.is_none() {
        if let Some(done) = direct_circular_fillet(part, edge_index, size, chamfer) {
            // (a part that was open before stays so, and is no reason to refuse)
            if rim_result_is_sound(&done) || !chamfer && !rim_result_is_sound(part) {
                made_by("the whole rim's edit");
                return Ok(done);
            }
        }
        if let Some(done) = rim_arc::rim_arc(part, edge_index, size, chamfer, points) {
            made_by("an arc's edit");
            return Ok(done);
        }
    }
    // a line (or an arc) between faces that keep one section along it, ending on planes: the
    // B-Rep edited directly, first - no boolean, so no tangent contact for one to trip on
    if size_end.is_none() && std::env::var_os("NURBIX_DIRECT_LAST").is_none() {
        if let Some(done) = chain::edge_direct(part, edge_index, size, chamfer, points) {
            made_by("a straight edge's edit");
            return Ok(done);
        }
        let round = || net::beside_round_walls(part, edge_index, size);
        if let Some(done) = (!chamfer).then(round).flatten() {
            made_by("an upright edge's edit");
            return Ok(done);
        }
    }
    if size_end.is_none() {
        let across = match chamfer {
            true => free::Across::Chamfer,
            false => free::Across::Round,
        };
        // (only with exact skins: the cutters below may yet give the round's exact borders)
        let given = |p: &Part| {
            let edges = p.edges();
            let points = |e: &&Arc<Edge>| matches!(e.curve, Curve::Polyline(_));
            edges.iter().filter(points).count()
        };
        let done = free::lone_strips(part, edge_index, size, across);
        let done = done.filter(|d| given(d) <= given(part));
        let done = done.and_then(|d| used_up::settled(part, d));
        if let Some(done) = done {
            made_by("an edge's strips");
            return Ok(done);
        }
    }
    if size_end.is_none() && !chamfer {
        // (one whose border runs beside its faces is no round: see the cutters below)
        let near = |done: &Part| astray(part, done) <= (1.5 * loose(part)).max(4e-3 * size);
        let settled = |done: Part| used_up::settled(part, done).filter(near);
        if let Some(done) = free::closed_rim_fillet(part, edge_index, size).and_then(settled) {
            made_by("a closed rim's rolling ball");
            return Ok(done);
        }
        if let Some(done) = free::open_edge_fillet(part, edge_index, size).and_then(settled) {
            made_by("an open edge's rolling ball");
            return Ok(done);
        }
        if points {
            let alone = || chain::tangent_chain(part, edge_index).len() == 1;
            if let Some(done) = free::pointed_edge_fillet(part, edge_index, size, &alone) {
                if rim_result_is_sound(&done) {
                    // (it closes in a point beside an earlier round, too)
                    let whole = || direct_free::free_direct(part, edge_index, size, false, true);
                    let whole = (closing == Closing::Mitre).then(whole).flatten();
                    if let Some(whole) = whole.filter(rim_result_is_sound) {
                        made_by("the edit between any faces");
                        return Ok(whole);
                    }
                    made_by("a pointed edge's rolling ball");
                    return Ok(done);
                }
            }
        }
    }
    // a ball (or a chamfer) too big for the faces: the cutter would carve past them
    if size_end.is_none() && !free::ball_fits(part, edge_index, size, chamfer) {
        return Err(FilletError::BadSize);
    }
    let mut last = FilletError::Degenerate;
    // (told by the work done, not by the clock: the same on every computer)
    let mut effort = 0.0;
    // the cutter only touches the faces, and that tangent contact can leave the boolean's
    // result open by a sliver (on planes and cylinders too: 43 edges of NIST CTC-02): results
    // are checked before they are taken. Against curved faces other than cylinders (a cone, a
    // free-form face) other clearances hardly ever mend them (once in 45 edges of the
    // Ventilator) but each costs a boolean of the whole part: there they are tried once
    let fragile = part
        .edges()
        .get(edge_index)
        .map(|e| faces_of(part, e))
        .is_some_and(|fs| {
            fs.iter().any(|(f, _)| {
                !matches!(
                    part.faces[*f].surface,
                    Surface::Plane(_) | Surface::Cylinder { .. }
                )
            })
        });
    // between faces other than planes and cylinders: the round built on the faces themselves
    // first (no boolean, whose cut the round's tangent contact makes fragile)
    // and along an arc or a curve between any faces: the cutter's run-on past the edge's
    // ends leaves a curved face slowly, which the boolean finds no lying edge for
    let curved = part
        .edges()
        .get(edge_index)
        .is_some_and(|e| !matches!(e.curve, Curve::Line { .. }));
    // (a chamfer's cutter knows straight edges between planes and whole rims only)
    let round_side = part.edges().get(edge_index).is_some_and(|e| {
        faces_of(part, e)
            .iter()
            .any(|(f, _)| !matches!(part.faces[*f].surface, Surface::Plane(_)))
    });
    // (a cutter's end is flat, square to the edge or on the plane there: it goes on into a boss
    // the edge runs up to, or hangs over the dimple it ends at)
    let round_end = size_end.is_none()
        && part
            .edges()
            .get(edge_index)
            .is_some_and(|e| ends_on_a_curved_face(part, e));
    let serves = match (size_end, part.edges().get(edge_index)) {
        (None, Some(e)) => free::cutter_serves(part, std::slice::from_ref(e), size, chamfer),
        _ => Ok(()),
    };
    // (and where a cutter would do harm: beside a corner the faces go on round, say)
    // (nor does its overhang where the edge runs on smoothly beside another face: it would go on
    // into what an earlier round has filled in there)
    let runs_on = size_end.is_none() && !chamfer && runs_on_beside(part, edge_index);
    let first =
        fragile || curved || round_end || runs_on || round_side && chamfer || serves.is_err();
    if first && size_end.is_none() {
        // (an edge rounded alone closes its round at smooth ends; a chain's link runs on)
        if let Some(done) = direct_free::free_direct(part, edge_index, size, chamfer, points) {
            made_by("the edit between any faces");
            return Ok(done);
        }
    }
    serves?;
    let own: Vec<_> = (part.edges().get(edge_index).cloned())
        .into_iter()
        .collect();
    let factors: &[f64] = if fragile {
        &[1.0]
    } else {
        &[1.0, 0.4, 2.0, 0.15, 3.5]
    };
    // (a round's cutter that goes on under an earlier round touches both that round and the face
    // the two are tangent to in one point: where the boolean trips on it, it ends flat)
    // (and an end of an edge can come out beside its faces where the cutter just passes another
    // edge: the next clearance mostly serves better, and the closest of all is taken)
    let mut close = None;
    let (mut least, mut best) = (f64::MAX, None::<(f64, Part)>);
    let mut chipped = None::<(f64, Part)>;
    let ways: &[Ends] = match points {
        true => &[Ends::Through, Ends::Flat],
        false => &[Ends::Chain],
    };
    for (&ends, &factor) in ways
        .iter()
        .flat_map(|w| factors.iter().map(move |f| (w, f)))
    {
        // a failing boolean on a heavy part is slow: do not multiply the wait
        if effort > 2500.0 {
            break;
        }
        let cutter = match edge_cutter_opts(
            part, edge_index, size, size_end, chamfer, None, factor, ends,
        ) {
            Ok(cutter) => cutter,
            // (one before it did)
            Err(_) if best.is_some() || chipped.is_some() => break,
            Err(e) => return Err(e),
        };
        let op = if cutter.add {
            BoolOp::Union
        } else {
            BoolOp::Subtract
        };
        match boolean_told(part, &cutter.part, op, &mut effort) {
            // closed as the next boolean will see it, and as it is shown: a cutter whose legs
            // pass close to a face (a small hole in a large part) can leave faces lying on each
            // other that only the finer mesh shows (a messy cut on the corpus; and cuts where
            // two faces of the part met in a fin of the coarse mesh, NIST FTC-09 and CTC-05)
            Ok(mut out)
                if cut_result_is_sound(&out)
                    && rim_result_is_sound(&out)
                    && !used_up::rims_cross(part, &out)
                    && (size_end.is_some()
                        || free::cutter_served(part, &out, &own, size, chamfer)) =>
            {
                made_by(if round_end {
                    "a cutter, at a curved end"
                } else {
                    "a cutter"
                });
                out = ends_made_whole(part, out);
                out.name = part.name.clone();
                out.color = part.color;
                let off = loose(&out);
                let close = *close.get_or_insert_with(|| (1.5 * loose(part)).max(1e-4 * size));
                // (in a part whose edges lie this far beside their faces a strip as wide may show
                // all along, by no fault of the cutter)
                if size_end.is_none() && close < 0.02 * size {
                    let of = (&*own[0], &cutter.part, cutter.add);
                    let shown = check::cutter_shows(part, of, &out, size);
                    if shown > SHOWS || shown > 0.0 && off > close.max(4e-3 * size) {
                        last = FilletError::RunTogether;
                        continue;
                    }
                    if shown > 0.0 {
                        // (a corner of it at a curved end: another way may leave none)
                        if chipped.as_ref().is_none_or(|(s, _)| shown < *s) {
                            chipped = Some((shown, out));
                        }
                        continue;
                    }
                }
                if off <= close {
                    return Ok(out);
                }
                if trace() {
                    eprintln!("fillet: an edge ends {off:.2e} beside its face");
                }
                // (one that hardly mends it: it is the faces that lie so, not the cut)
                let same = off > 0.5 * least;
                least = least.min(off);
                if off > close.max(4e-3 * size) {
                    // (no round any more, where its border runs beside it: they lie either
                    // within a six hundredth of the size, or from a hundredth on)
                    last = FilletError::Degenerate;
                } else if best.as_ref().is_none_or(|(b, _)| off < *b) {
                    best = Some((off, out));
                }
                if same {
                    break;
                }
            }
            Ok(_) => last = FilletError::Degenerate,
            Err(e) => {
                // (a solid that does not close for one cutter does not for the next either)
                let hopeless = matches!(e, BoolError::NotClosed("A"));
                last = FilletError::Boolean(e);
                if hopeless {
                    break;
                }
            }
        }
    }
    if let Some((_, out)) = best.or(chipped) {
        return Ok(out);
    }
    // a line (or an arc) between faces that keep one section along it, ending on planes: the
    // B-Rep edited directly where the boolean could not rebuild the result (the round meets the
    // faces tangentially, which can leave its mesh open by a sliver)
    if size_end.is_none() {
        if let Some(done) = chain::edge_direct(part, edge_index, size, chamfer, points) {
            made_by("a straight edge's edit");
            return Ok(done);
        }
    }
    Err(last)
}

/// Round or bevel `edge_index` of `part` (index into [`Part::edges`]).
pub fn fillet_edge(
    part: &Part,
    edge_index: usize,
    size: f64,
    chamfer: bool,
) -> Result<Part, FilletError> {
    fillet_with_retries(part, edge_index, size, None, chamfer, Closing::Point)
}

/// [`fillet_edge`] for an edge of a tangent chain rounded edge after edge: its ends stay
/// flush with the next edge's.
pub(crate) fn fillet_chain_link(
    part: &Part,
    edge_index: usize,
    size: f64,
    chamfer: bool,
) -> Result<Part, FilletError> {
    fillet_with_retries(part, edge_index, size, None, chamfer, Closing::Never)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::primitives::box_part;
    use crate::tess::{tessellate_part, TessParams};
    use crate::xform::Xform;
    use std::f64::consts::PI;

    #[test]
    fn the_mouth_of_a_hole_in_a_round_wall_given_as_one_curve_is_rounded() {
        // a rod drilled through crosswise
        let rod = crate::primitives::cylinder_part(10.0, 40.0);
        let turn = Xform::rotation_about(Vec3::new(1.0, 0.0, 0.0), 0.5 * PI);
        let drill = crate::primitives::cylinder_part(3.0, 40.0)
            .transformed(&turn)
            .transformed(&Xform::translation(Vec3::new(0.0, 20.0, 20.0)));
        let halves = boolean(&rod, &drill, BoolOp::Subtract).unwrap();
        let (whole, rings) = crate::topo::with_whole_rings(&halves);
        assert_eq!(rings, 2);
        let volume = |p: &Part| tessellate_part(p, &fine(p)).0.signed_volume();
        let was = volume(&halves);
        for make in [fillet_edges, chamfer_edges] {
            let cut = [&halves, &whole].map(|p| {
                let free = |e: &Arc<Edge>| matches!(e.curve, Curve::Nurbs(_));
                let edges = p.edges();
                let mouths: Vec<usize> = (0..edges.len()).filter(|k| free(&edges[*k])).collect();
                let made = make(p, &mouths, 0.5).unwrap();
                assert!(made.edges().iter().all(|e| !e.is_degenerate()));
                assert!(crate::shell::is_sound(&made));
                was - volume(&made)
            });
            assert!(
                cut[0] > 0.5 && (cut[0] - cut[1]).abs() < 0.02 * cut[0],
                "{cut:?}"
            );
        }
    }

    #[test]
    fn a_step_that_leaves_an_edge_as_it_was_is_none() {
        let block = box_part(10.0, 20.0, 30.0);
        let one = fillet_edges(&block, &[0], 1.0).unwrap();
        assert!(none_left(&block, &[0], one.clone()).is_ok());
        assert!(none_left(&block, &[0], block.clone()).is_err());
        let edges = block.edges();
        let now = one.edges();
        let still = |k: &usize| now.iter().any(|e| Arc::ptr_eq(e, &edges[*k]));
        let other = (1..edges.len()).find(still).expect("edges far off stay");
        assert!(none_left(&block, &[0, other], one).is_err());
    }

    /// Fine tessellation: volume differences of a few percent of a fillet need a tight mesh.
    pub(super) fn fine(p: &Part) -> TessParams {
        TessParams {
            deflection: TessParams::for_part(p).deflection * 0.05,
            max_angle: 0.03,
            refine: true,
        }
    }

    fn volume(p: &Part) -> f64 {
        let (mut m, rep) = tessellate_part(p, &super::tests::fine(p));
        assert_eq!(rep.failed_faces, 0, "{:?}", rep.failures);
        let v = m.signed_volume();
        m.weld(1e-6);
        assert!(m.is_watertight());
        v
    }

    /// The rim of a dimple with a hole drilled so close to it that the round runs into the hole:
    /// the same solid as the dimple rounded first and drilled then.
    #[test]
    fn the_rim_of_a_dimple_is_rounded_beside_a_hole() {
        use crate::primitives::{cylinder_part, sphere_part};
        let at = |p: Part, x: f64, z: f64| p.transformed(&Xform::translation(Vec3::new(x, 0.0, z)));
        let block = box_part(20.0, 20.0, 8.0)
            .transformed(&Xform::translation(Vec3::new(-10.0, -10.0, 0.0)));
        let dimpled = boolean(&block, &at(sphere_part(6.0), 0.0, 11.0), BoolOp::Subtract).unwrap();
        let rim = 27.0f64.sqrt();
        let hole = at(cylinder_part(0.5, 10.0), rim + 0.51, -1.0);
        let rounded = |p: &Part| {
            let on = |q: Vec3| (q.x.hypot(q.y) - rim).abs() < 1e-6 && (q.z - 8.0).abs() < 1e-6;
            let edges = p.edges();
            let e = edges.iter().position(|e| on(e.start) && on(e.end)).unwrap();
            fillet_edge(p, e, 0.8, false).unwrap()
        };
        let drilled = |p: &Part| boolean(p, &hole, BoolOp::Subtract).unwrap();
        let (one, other) = (rounded(&drilled(&dimpled)), drilled(&rounded(&dimpled)));
        let (a, b) = (volume(&one), volume(&other));
        assert!(volume(&drilled(&dimpled)) - a > 0.8);
        assert!((a - b).abs() < 0.01, "{a} vs {b}");
        assert_eq!(one.faces.len(), other.faces.len());
    }

    /// Index of the straight edge whose end points are (approximately) `a` and `b`.
    fn find_edge(p: &Part, a: Vec3, b: Vec3) -> usize {
        p.edges()
            .iter()
            .position(|e| {
                let near = |x: Vec3, y: Vec3| (x - y).length() < 1e-6;
                (near(e.start, a) && near(e.end, b)) || (near(e.start, b) && near(e.end, a))
            })
            .expect("edge present")
    }

    #[test]
    fn convex_fillet_and_chamfer_remove_the_exact_corner_volume() {
        let b = box_part(10.0, 10.0, 10.0);
        let e = find_edge(&b, Vec3::new(0.0, 0.0, 10.0), Vec3::new(10.0, 0.0, 10.0));
        let r = 2.0;
        let rounded = fillet_edge(&b, e, r, false).unwrap();
        let exact = 1000.0 - (1.0 - PI / 4.0) * r * r * 10.0;
        assert!(
            (volume(&rounded) - exact).abs() / exact < 3e-3,
            "{} vs {exact}",
            volume(&rounded)
        );
        assert!(rounded
            .faces
            .iter()
            .any(|f| matches!(f.surface, Surface::Cylinder { .. })));
        assert_eq!(rounded.faces.len(), 7);
        let bevelled = fillet_edge(&b, e, r, true).unwrap();
        assert!((volume(&bevelled) - 980.0).abs() < 1e-6);
        assert_eq!(bevelled.faces.len(), 7);
    }

    #[test]
    fn concave_edges_gain_material_and_bad_requests_fail() {
        // L-shaped solid: a slab and a wall along y
        let slab = box_part(10.0, 10.0, 5.0);
        let wall = box_part(5.0, 10.0, 10.0);
        let l = crate::boolean(&slab, &wall, BoolOp::Union).unwrap();
        let inner = find_edge(&l, Vec3::new(5.0, 0.0, 5.0), Vec3::new(5.0, 10.0, 5.0));
        let before = volume(&l);
        let filled = fillet_edge(&l, inner, 1.5, false).unwrap();
        let gain = (1.0 - PI / 4.0) * 1.5 * 1.5 * 10.0;
        assert!(
            (volume(&filled) - before - gain).abs() < 0.1,
            "{} → {}",
            before,
            volume(&filled)
        );
        // cylinders have no straight planar-planar edges, indices past the end do not exist
        let b = box_part(2.0, 2.0, 2.0);
        assert_eq!(
            fillet_edge(&b, 99, 0.2, false).unwrap_err(),
            FilletError::NoSuchEdge
        );
        assert_eq!(
            fillet_edge(&b, 0, -1.0, false).unwrap_err(),
            FilletError::BadSize
        );
        let moved = b.transformed(&Xform::translation(Vec3::new(1.0, 2.0, 3.0)));
        assert!(fillet_edge(&moved, 0, 0.3, false).is_ok());
    }
}

#[cfg(test)]
mod chained {
    use super::*;
    use crate::primitives::{box_part, cylinder_part, cylinder_part_in};
    use crate::tess::{tessellate_part, TessParams};
    use std::f64::consts::PI;

    fn edge_where(p: &Part, f: impl Fn(Vec3) -> bool) -> usize {
        p.edges()
            .iter()
            .position(|e| f(e.start) && f(e.end))
            .expect("edge")
    }

    #[test]
    fn a_round_as_large_as_a_step_takes_its_whole_wall() {
        // a boss 3 high and a hole 3 deep, rounded 3 (and chamfered as wide) at their feet and
        // rims: the wall goes, and the round runs into the edge beyond it
        let block = box_part(40.0, 40.0, 10.0);
        let rod = |z: f64| {
            let world = Frame::world();
            let o = Vec3::new(20.0, 20.0, z);
            cylinder_part_in(Frame::new(o, world.z, world.x), 8.0, 3.0)
        };
        let boss = boolean(&block, &rod(10.0), BoolOp::Union).unwrap();
        let hole = boolean(&block, &rod(7.0), BoolOp::Subtract).unwrap();
        let volume = |p: &Part| {
            let (mut m, rep) = tessellate_part(p, &super::tests::fine(p));
            assert_eq!(rep.failed_faces, 0, "{:?}", rep.failures);
            let v = m.signed_volume();
            m.weld(1e-6);
            assert!(m.is_watertight());
            v
        };
        let r = 3.0;
        for (part, z, sign, out) in [
            (&boss, 10.0, 1.0, 1.0),
            (&boss, 13.0, -1.0, -1.0),
            (&hole, 7.0, 1.0, -1.0),
            (&hole, 10.0, -1.0, 1.0),
        ] {
            let at = |p: Vec3| {
                let d = (p.x - 20.0).hypot(p.y - 20.0);
                (p.z - z).abs() < 1e-9 && (d - 8.0).abs() < 1e-6
            };
            let edge = edge_where(part, at);
            for chamfer in [false, true] {
                let done = fillet_edge(part, edge, r, chamfer).unwrap();
                assert_eq!(done.faces.len(), part.faces.len(), "z {z}");
                let known =
                    |e: &Arc<Edge>| matches!(e.curve, Curve::Line { .. } | Curve::Circle { .. });
                assert!(done.edges().iter().all(known));
                let (area, middle) = if chamfer {
                    (0.5 * r * r, r / 3.0)
                } else {
                    let share = (10.0 - 3.0 * PI) / (12.0 - 3.0 * PI);
                    ((1.0 - PI / 4.0) * r * r, share * r)
                };
                let want = sign * 2.0 * PI * (8.0 + out * middle) * area;
                let got = volume(&done) - volume(part);
                assert!(
                    (got - want).abs() < 2e-2 * want.abs(),
                    "z {z}: {got} vs {want}"
                );
            }
        }
    }

    #[test]
    fn the_rolling_ball_cutter_rounds_a_straight_box_edge() {
        let b = box_part(10.0, 10.0, 10.0);
        let edges = b.edges();
        let e = edges
            .iter()
            .position(|e| {
                (e.start.z - 10.0).abs() < 1e-9
                    && (e.end.z - 10.0).abs() < 1e-9
                    && e.start.y.abs() < 1e-9
                    && e.end.y.abs() < 1e-9
            })
            .unwrap();
        let c = free::free_cutter(&b, &edges[e], 1.0, false, None, 1.0).unwrap();
        let out = boolean(&b, &c.part, BoolOp::Subtract).unwrap();
        let (mut m, rep) = tessellate_part(&out, &super::tests::fine(&out));
        m.weld(1e-6);
        assert_eq!(rep.failed_faces, 0);
        assert!(m.is_watertight());
        // quarter-round spandrel: (1 - pi/4) r^2 over the 10-long edge
        let want = 10.0 * (1.0 - std::f64::consts::PI / 4.0);
        assert!((1000.0 - m.signed_volume() - want).abs() < 0.03 * want);
    }

    #[test]
    fn a_cutter_ends_past_every_point_of_its_end_sections() {
        // a foot on a curved face lies off the plane of its section: the overhanging end is
        // flattened past it, never back onto the station
        let (from, t) = (Vec3::new(0.0, 0.0, 0.0), Vec3::new(1.0, 0.0, 0.0));
        let station = vec![
            vec![Vec3::new(-0.1, 1.0, 0.0), Vec3::new(0.0, 0.0, 1.0)],
            vec![Vec3::new(0.05, -1.0, 0.0)],
        ];
        // a point 0.1 behind the station falls back onto it on the plane 0.1 out; lifted, the
        // plane lies 0.1 past it
        let first = free::end_section(&station, from, t, -0.1, false);
        assert!(first.iter().flatten().all(|p| (p.x + 0.1).abs() < 1e-12));
        let first = free::end_section(&station, from, t, -0.1, true);
        assert!(first.iter().flatten().all(|p| (p.x + 0.2).abs() < 1e-12));
        let last = free::end_section(&station, from, t, 0.1, true);
        assert!(last.iter().flatten().all(|p| (p.x - 0.15).abs() < 1e-12));
        // a section in its plane is only slid, lifted or not
        let flat = vec![vec![Vec3::new(0.0, 1.0, 0.0), Vec3::new(0.0, 0.0, 1.0)]];
        let end = free::end_section(&flat, from, t, -0.1, true);
        assert!(end.iter().flatten().all(|p| (p.x + 0.1).abs() < 1e-12));
    }

    #[test]
    fn a_half_pipe_rim_is_rounded_directly_between_its_end_planes() {
        use crate::profile::{extrude, Loop2, Profile, Seg2};
        let profile = Profile {
            outer: Loop2 {
                segs: vec![
                    Seg2::Arc {
                        center: [0.0, 0.0],
                        r: 5.0,
                        a0: 0.0,
                        a1: PI,
                    },
                    Seg2::Line {
                        a: [-5.0, 0.0],
                        b: [5.0, 0.0],
                    },
                ],
            },
            holes: vec![],
        };
        let d = extrude(&profile, &Frame::world(), 10.0).unwrap();
        let edges = d.edges();
        let rim = edges
            .iter()
            .position(|e| {
                matches!(e.curve, Curve::Circle { .. })
                    && (e.start.z - 10.0).abs() < 1e-9
                    && (e.end.z - 10.0).abs() < 1e-9
            })
            .unwrap();
        let out = fillet_edge(&d, rim, 1.0, false).unwrap();
        let (mut m, rep) = tessellate_part(&out, &super::tests::fine(&out));
        let (m0, _) = tessellate_part(&d, &super::tests::fine(&d));
        let removed = m0.signed_volume() - m.signed_volume();
        m.weld(1e-6);
        assert_eq!(rep.failed_faces, 0, "{:?}", rep.failures);
        assert!(m.is_watertight());
        let x = (10.0 - 3.0 * PI) / (3.0 * (4.0 - PI));
        let want = PI * (5.0 - x) * (1.0 - PI / 4.0);
        assert!((removed - want).abs() < 0.03 * want, "{removed} vs {want}");
    }

    #[test]
    fn a_concave_half_ring_rim_is_filled_directly() {
        use crate::profile::{extrude, Loop2, Profile, Seg2};
        let profile = Profile {
            outer: Loop2 {
                segs: vec![
                    Seg2::Arc {
                        center: [0.0, 0.0],
                        r: 8.0,
                        a0: 0.0,
                        a1: PI,
                    },
                    Seg2::Line {
                        a: [-8.0, 0.0],
                        b: [-5.0, 0.0],
                    },
                    Seg2::Arc {
                        center: [0.0, 0.0],
                        r: 5.0,
                        a0: PI,
                        a1: 0.0,
                    },
                    Seg2::Line {
                        a: [5.0, 0.0],
                        b: [8.0, 0.0],
                    },
                ],
            },
            holes: vec![],
        };
        let d = extrude(&profile, &Frame::world(), 10.0).unwrap();
        let edges = d.edges();
        let rim = edges
            .iter()
            .position(|e| {
                matches!(e.curve, Curve::Circle { radius, .. } if (radius - 5.0).abs() < 1e-9)
                    && (e.start.z - 10.0).abs() < 1e-9
                    && (e.end.z - 10.0).abs() < 1e-9
            })
            .unwrap();
        let out = fillet_edge(&d, rim, 1.0, false).unwrap();
        let (mut m, rep) = tessellate_part(&out, &super::tests::fine(&out));
        let (m0, _) = tessellate_part(&d, &super::tests::fine(&d));
        let removed = m0.signed_volume() - m.signed_volume();
        m.weld(1e-6);
        assert_eq!(rep.failed_faces, 0, "{:?}", rep.failures);
        assert!(m.is_watertight());
        assert!(removed > 0.0 && removed < 20.0, "{removed}");
    }

    #[test]
    fn an_elliptical_hole_rim_is_rounded() {
        use crate::boolean::boolean;
        use crate::primitives::cylinder_part_in;
        use nurbix_mesh::csg::BoolOp;
        let b = box_part(40.0, 40.0, 20.0);
        let t: f64 = 0.5;
        let axis = Vec3::new(t.sin(), 0.0, t.cos());
        let origin = Vec3::new(20.0 - 12.0 * t.sin(), 20.0, 20.0 - 12.0 * t.cos());
        let tool = cylinder_part_in(
            Frame::new(origin, axis, Vec3::new(0.0, 1.0, 0.0)),
            4.0,
            40.0,
        );
        let d = boolean(&b, &tool, BoolOp::Subtract).unwrap();
        let rim = d
            .edges()
            .iter()
            .position(|e| {
                !matches!(e.curve, Curve::Line { .. })
                    && (e.start.z - 20.0).abs() < 1e-6
                    && (e.end.z - 20.0).abs() < 1e-6
            })
            .expect("rim");
        let out = fillet_edge(&d, rim, 0.8, false).unwrap();
        let (mut m, rep) = tessellate_part(&out, &super::tests::fine(&out));
        let (m0, _) = tessellate_part(&d, &super::tests::fine(&d));
        let removed = m0.signed_volume() - m.signed_volume();
        m.weld(1e-5);
        assert_eq!(rep.failed_faces, 0, "{:?}", rep.failures);
        assert!(m.is_watertight());
        assert!(removed > 0.5 && removed < 30.0, "{removed}");
    }

    #[test]
    fn a_curved_edge_of_a_twisted_sweep_is_rounded() {
        use crate::profile::{Loop2, Profile, Seg2};
        use crate::sweep::sweep_local_twisted;
        let c = [[-2.0, -2.0], [2.0, -2.0], [2.0, 2.0], [-2.0, 2.0]];
        let profile = Profile {
            outer: Loop2 {
                segs: (0..4)
                    .map(|i| Seg2::Line {
                        a: c[i],
                        b: c[(i + 1) % 4],
                    })
                    .collect(),
            },
            holes: vec![],
        };
        let path = [Seg2::Line {
            a: [0.0, 0.0],
            b: [20.0, 0.0],
        }];
        let body = sweep_local_twisted(&path, &profile, 0.6, 0.8).unwrap();
        let edges = body.edges();
        let rim = edges
            .iter()
            .position(|e| {
                !matches!(e.curve, Curve::Line { .. }) && (e.end - e.start).length() > 10.0
            })
            .expect("a curved edge");
        let direct = free::open_edge_fillet(&body, rim, 0.4).expect("direct edit");
        assert!(rim_result_is_sound(&direct));
        let out = fillet_edge(&body, rim, 0.4, false).expect("fillet");
        let (mut m, rep) = tessellate_part(&out, &super::tests::fine(&out));
        let (m0, _) = tessellate_part(&body, &super::tests::fine(&body));
        let removed = m0.signed_volume() - m.signed_volume();
        m.weld(1e-4);
        assert_eq!(rep.failed_faces, 0, "{:?}", rep.failures);
        assert!(m.is_watertight());
        assert!(removed > 0.0 && removed < 10.0, "{removed}");
    }

    #[test]
    fn successive_edge_operations_stay_closed_solids() {
        let b = box_part(40.0, 30.0, 20.0);
        let e1 = edge_where(&b, |v| v.y.abs() < 1e-6 && (v.z - 20.0).abs() < 1e-6);
        let p1 = fillet_edge(&b, e1, 4.0, false).unwrap();
        let e2 = edge_where(&p1, |v| {
            (v.x - 40.0).abs() < 1e-6 && (v.z - 20.0).abs() < 1e-6
        });
        let p2 = fillet_edge(&p1, e2, 4.0, false).unwrap();
        let e3 = edge_where(&p2, |v| v.x.abs() < 1e-6 && v.y.abs() < 1e-6);
        let p3 = fillet_edge(&p2, e3, 3.0, true).unwrap();
        for p in [&p1, &p2, &p3] {
            let (mut m, rep) = tessellate_part(p, &TessParams::for_part(p));
            assert_eq!(rep.failed_faces, 0);
            m.weld(1e-6);
            assert!(m.is_watertight());
        }
        // each operation only ever removes material
        let vol = |p: &Part| {
            tessellate_part(p, &TessParams::for_part(p))
                .0
                .signed_volume()
        };
        assert!(vol(&p1) < 24000.0 && vol(&p2) < vol(&p1) && vol(&p3) < vol(&p2));
    }

    #[test]
    fn an_edge_is_found_only_when_it_is_there() {
        use crate::primitives::box_part;
        let named = |x: f64| {
            let mut p = box_part(x, 30.0, 20.0);
            crate::naming::name_base(&mut p);
            p
        };
        let (small, large) = (named(40.0), named(70.0));
        for i in 0..12 {
            let r = EdgeRef::of(&small, i);
            assert_eq!(r.found(&large), Some(i));
            // without the names only the edges that stayed where they were
            let bare = EdgeRef { faces: None, ..r };
            assert_eq!(bare.found(&small), Some(i));
            let moved = (small.edges()[i].start - large.edges()[i].start).length()
                + (small.edges()[i].end - large.edges()[i].end).length();
            assert_eq!(bare.found(&large).is_some(), moved < 1e-9, "{i}");
        }
    }

    #[test]
    fn edge_refs_follow_their_edge_through_edits() {
        let small = box_part(10.0, 10.0, 10.0);
        let top = small
            .edges()
            .iter()
            .position(|e| {
                (e.start - Vec3::new(0.0, 0.0, 10.0)).length() < 1e-9
                    && (e.end - Vec3::new(10.0, 0.0, 10.0)).length() < 1e-9
            })
            .unwrap();
        let r = EdgeRef::of(&small, top);
        assert_eq!(r.resolve(&small), Some(top));
        // a stale index is corrected by the signature, even after the box grows
        let big = box_part(14.0, 10.0, 12.0);
        let stale = EdgeRef {
            index: (top + 3) % 12,
            ..r
        };
        let found = stale.resolve(&big).unwrap();
        let e = &big.edges()[found];
        assert!((e.start.z - 12.0).abs() < 1e-9 && (e.end.z - 12.0).abs() < 1e-9);
        assert!((e.start.y).abs() < 1e-9 && (e.end.y).abs() < 1e-9);
        // and the fillet still lands on that edge
        let rounded = fillet_ref(&big, &stale, 1.0, false).unwrap();
        let removed = big_volume(&big) - big_volume(&rounded);
        assert!(
            (removed - (1.0 - std::f64::consts::PI / 4.0) * 14.0).abs() < 0.1,
            "{removed}"
        );
        assert_eq!(EdgeRef::index(99).resolve(&big), None);
    }

    fn big_volume(p: &Part) -> f64 {
        use crate::tess::tessellate_part;
        tessellate_part(p, &super::tests::fine(p)).0.signed_volume()
    }

    fn circle_edge_at(p: &Part, z: f64) -> usize {
        p.edges()
            .iter()
            .position(|e| {
                matches!(e.curve, Curve::Circle { .. })
                    && (e.start.z - z).abs() < 1e-9
                    && (e.end - e.start).length() < 1e-9
            })
            .unwrap()
    }

    #[test]
    fn a_rim_round_that_runs_off_its_face_between_corners_is_not_edited_directly() {
        use crate::profile::{extrude, Profile};
        // a hexagonal plate (corners at 10, flats at 8.66) with a hole of radius 7.5: rounded
        // with 1.3, the round would touch the top out at 8.8, past the flats though short of
        // the corners. The direct edit judged the face by its corners alone and trimmed it by
        // a circle crossing its edges; the round is left to the cutter instead
        let plate = Profile::polygon(6, 10.0).with_circular_hole([0.0, 0.0], 7.5);
        let part = extrude(&plate, &Frame::world(), 3.0).unwrap();
        let rim = part
            .edges()
            .iter()
            .position(|e| {
                matches!(e.curve, Curve::Circle { radius, .. } if (radius - 7.5).abs() < 1e-9)
                    && (e.start.z - 3.0).abs() < 1e-9
            })
            .expect("rim");
        let round = |size: f64| {
            let out = fillet_edge(&part, rim, size, false).unwrap();
            let (mut m, rep) = tessellate_part(&out, &TessParams::for_part(&out));
            assert_eq!(rep.failed_faces, 0, "{:?}", rep.failures);
            m.weld(1e-6);
            assert!(m.is_watertight(), "r {size}: open");
            out
        };
        // within the flats: one torus face, edited directly
        let inside = round(1.0);
        assert_eq!(inside.faces.len(), part.faces.len() + 1);
        assert!(inside
            .faces
            .iter()
            .any(|f| matches!(f.surface, Surface::Torus { .. })));
        // past them: closed all the same
        round(1.3);
    }

    #[test]
    fn the_ceiling_rim_of_a_blind_bore_gains_its_round() {
        use crate::xform::Xform;
        use std::f64::consts::PI;
        // a block with a blind bore (radius 5) from below, its ceiling a disc bounded by the
        // rim alone: every boundary point of the disc is on the rim, so which way the disc runs
        // from it cannot be read from the boundary (it was read from rounding noise and the
        // round was built on the far side of the corner, adding 125 of material, not 6.4)
        let block = box_part(20.0, 20.0, 8.0)
            .transformed(&Xform::translation(Vec3::new(-10.0, -10.0, 0.0)));
        let bore =
            cylinder_part(5.0, 5.0).transformed(&Xform::translation(Vec3::new(0.0, 0.0, -1.0)));
        let part = boolean(&block, &bore, BoolOp::Subtract).unwrap();
        let rim = circle_edge_at(&part, 4.0);
        let before = big_volume(&part);
        for r in [1.0, 0.5] {
            let out = fillet_edge(&part, rim, r, false).unwrap();
            assert!(out
                .faces
                .iter()
                .any(|f| matches!(f.surface, Surface::Torus { major, .. } if (major - (5.0 - r)).abs() < 1e-9)));
            // the corner left by a quarter disc of radius r, turned about the axis (Pappus)
            let spandrel = (1.0 - PI / 4.0) * r * r;
            let reach = r * (10.0 - 3.0 * PI) / (12.0 - 3.0 * PI);
            let want = 2.0 * PI * (5.0 - reach) * spandrel;
            let gained = big_volume(&out) - before;
            assert!(
                (gained - want).abs() < 0.01 * want,
                "r {r}: {gained} vs {want}"
            );
        }
    }

    #[test]
    fn a_rim_bounding_a_disc_alone_is_judged_by_the_disc_itself() {
        use crate::xform::Xform;
        // the side of the rim the disc runs to is not read from the disc's boundary (the rim
        // itself, every point of which is the edge's own to rounding): in either order of the
        // two faces, the ceiling rim of a blind bore is concave and the top rim of a cylinder
        // convex
        let block = box_part(20.0, 20.0, 8.0)
            .transformed(&Xform::translation(Vec3::new(-10.0, -10.0, 0.0)));
        let bore =
            cylinder_part(5.0, 5.0).transformed(&Xform::translation(Vec3::new(0.0, 0.0, -1.0)));
        let blind = boolean(&block, &bore, BoolOp::Subtract).unwrap();
        let post = cylinder_part(3.0, 6.0);
        for (part, z, convex) in [(&blind, 4.0, false), (&post, 6.0, true)] {
            let edges = part.edges();
            let edge = &edges[circle_edge_at(part, z)];
            let Curve::Circle { frame, radius } = &edge.curve else {
                panic!("rim");
            };
            let uses = faces_of(part, edge);
            let (a, b) = (uses[0].0, uses[1].0);
            for faces in [[a, b], [b, a]] {
                let sec = circular_section(part, edge, frame, *radius, faces).unwrap();
                assert_eq!(sec.convex, convex, "z {z}, faces {faces:?}");
            }
        }
    }

    #[test]
    fn rounding_and_chamfering_the_rim_of_a_cylinder() {
        use std::f64::consts::PI;
        let (r, h, t) = (3.0, 5.0, 0.5);
        let cyl = cylinder_part(r, h);
        let v0 = big_volume(&cyl);
        let top = circle_edge_at(&cyl, h);
        let rounded = fillet_edge(&cyl, top, t, false).unwrap();
        let removed = v0 - big_volume(&rounded);
        // 2π ∫∫ r dA over the square minus a quarter disc
        let want = 2.0
            * PI
            * ((r - t / 2.0) * t * t - (r - (t - 4.0 * t / (3.0 * PI))) * PI * t * t / 4.0);
        assert!((removed - want).abs() < 0.12, "{removed} vs {want}");
        let bevel = fillet_edge(&cyl, top, t, true).unwrap();
        let removed = v0 - big_volume(&bevel);
        let want = 2.0 * PI * (r - t / 3.0) * t * t / 2.0;
        assert!((removed - want).abs() < 0.12, "{removed} vs {want}");
        // the bottom rim works too (plane normal points the other way)
        let bottom = fillet_edge(&cyl, circle_edge_at(&cyl, 0.0), t, false).unwrap();
        assert!((big_volume(&bottom) - big_volume(&rounded)).abs() < 0.15);
    }

    #[test]
    fn rounding_the_mouth_and_the_floor_corner_of_a_cup() {
        use crate::profile::{revolve, Loop2, Profile, ProfileAxis, Seg2};
        use std::f64::consts::{PI, TAU};
        // cup: outer radius 3, height 5, bore radius 2 down to a floor 1 thick
        let pts = [
            [0.0, 0.0],
            [3.0, 0.0],
            [3.0, 5.0],
            [2.0, 5.0],
            [2.0, 1.0],
            [0.0, 1.0],
        ];
        let segs = (0..6)
            .map(|i| Seg2::Line {
                a: pts[i],
                b: pts[(i + 1) % 6],
            })
            .collect();
        let profile = Profile {
            outer: Loop2 { segs },
            holes: vec![],
        };
        let cup = revolve(&profile, &Frame::world(), ProfileAxis::Y, TAU).unwrap();
        let v0 = big_volume(&cup);
        let t = 0.4;
        let ring = |radius: f64, z: f64| {
            cup.edges()
                .iter()
                .position(|e| {
                    matches!(e.curve, Curve::Circle { .. })
                        && ((e.start.x.hypot(e.start.z)) - radius).abs() < 1e-9
                        && (e.start.y - z).abs() < 1e-9
                })
                .unwrap()
        };
        let corner = |mean_r: f64, quarter_r: f64| {
            2.0 * PI * (mean_r * t * t - quarter_r * PI * t * t / 4.0)
        };
        // convex mouth: material lies outside the bore, r = 2 + ρ
        let mouth = fillet_edge(&cup, ring(2.0, 5.0), t, false).unwrap();
        let removed = v0 - big_volume(&mouth);
        let want = corner(2.0 + t / 2.0, 2.0 + t - 4.0 * t / (3.0 * PI));
        assert!((removed - want).abs() < 0.1, "mouth: {removed} vs {want}");
        // concave floor corner: fillet material sits inside the bore, r = 2 − ρ
        let floor = fillet_edge(&cup, ring(2.0, 1.0), t, false).unwrap();
        let added = big_volume(&floor) - v0;
        let want = corner(2.0 - t / 2.0, 2.0 - (t - 4.0 * t / (3.0 * PI)));
        assert!((added - want).abs() < 0.1, "floor: {added} vs {want}");
    }

    #[test]
    fn hole_rims_from_a_boolean_are_exact_circles_that_can_be_rounded() {
        use std::f64::consts::PI;
        let plate = box_part(20.0, 20.0, 4.0);
        let bore = cylinder_part_in(
            Frame::new(
                Vec3::new(10.0, 10.0, -1.0),
                Vec3::new(0.0, 0.0, 1.0),
                Vec3::new(1.0, 0.0, 0.0),
            ),
            2.0,
            6.0,
        );
        let holed = crate::boolean::boolean(&plate, &bore, BoolOp::Subtract).unwrap();
        let rings: Vec<_> = holed
            .edges()
            .into_iter()
            .filter(|e| matches!(e.curve, Curve::Circle { .. }))
            .collect();
        assert_eq!(rings.len(), 2, "top and bottom rim become exact circles");
        for e in &rings {
            let Curve::Circle { frame, radius } = &e.curve else {
                unreachable!()
            };
            assert!((radius - 2.0).abs() < 1e-9);
            assert!((frame.o.x - 10.0).abs() < 1e-9 && (frame.o.y - 10.0).abs() < 1e-9);
        }
        let v0 = big_volume(&holed);
        let t = 0.4;
        let mouth = holed
            .edges()
            .iter()
            .position(|e| matches!(e.curve, Curve::Circle { .. }) && (e.start.z - 4.0).abs() < 1e-6)
            .unwrap();
        let rounded = fillet_edge(&holed, mouth, t, false).unwrap();
        let removed = v0 - big_volume(&rounded);
        // material is outside the bore: r = 2 + ρ
        let want = 2.0
            * PI
            * ((2.0 + t / 2.0) * t * t - (2.0 + (t - 4.0 * t / (3.0 * PI))) * PI * t * t / 4.0);
        assert!((removed - want).abs() < 0.1, "{removed} vs {want}");
    }

    #[test]
    fn rounding_a_box_corner_blends_three_edges_with_a_sphere() {
        use std::f64::consts::PI;
        let (l, r) = (10.0, 2.0);
        let cube = box_part(l, l, l);
        let corner = Vec3::new(l, l, l);
        let before = big_volume(&cube);
        let rounded = fillet_corner(&cube, corner, r).unwrap();
        let removed = before - big_volume(&rounded);
        let want = 3.0 * (1.0 - PI / 4.0) * r * r * (l - r) + r * r * r * (1.0 - PI / 6.0);
        assert!((removed - want).abs() / want < 0.03, "{removed} vs {want}");
        assert!(rounded
            .faces
            .iter()
            .any(|f| matches!(f.surface, Surface::Sphere { .. })));
        // closed solid, no tessellation failures
        let (mut m, rep) = tessellate_part(&rounded, &super::tests::fine(&rounded));
        assert_eq!(rep.failed_faces, 0);
        // booleans merge vertices up to 5e-7 of the diagonal, so weld at that scale; a few
        // hairline cracks remain where three faces meet at the sphere seam
        m.weld(1e-4);
        let mut uses: std::collections::HashMap<(u32, u32), i32> = Default::default();
        for t in &m.triangles {
            for k in 0..3 {
                *uses.entry((t[k], t[(k + 1) % 3])).or_default() += 1;
            }
        }
        let open = uses
            .iter()
            .filter(|(&(a, b), &c)| c != 1 || uses.get(&(b, a)) != Some(&1))
            .count();
        assert!(
            open * 500 < uses.len(),
            "{open} open of {} edges",
            uses.len()
        );
        // a vertex of the rounded solid is no longer a three-edge corner
        assert!(matches!(
            fillet_corner(&cube, Vec3::new(3.0, 3.0, 3.0), r),
            Err(FilletError::NotACorner)
        ));
        assert!(matches!(
            fillet_corner(&cube, corner, 20.0),
            Err(FilletError::BadSize)
        ));
    }

    #[test]
    fn rotated_boxes_round_like_axis_aligned_ones() {
        use std::f64::consts::PI;
        let (l, r) = (10.0, 2.0);
        let spin =
            crate::Xform::rotation_about(Vec3::new(1.0, 2.0, 3.0) * (1.0 / 14.0_f64.sqrt()), 0.7)
                .then(&crate::Xform::translation(Vec3::new(3.0, -2.0, 5.0)));
        let cube = box_part(l, l, l).transformed(&spin);
        let before = big_volume(&cube);
        // one edge
        let edge = cube
            .edges()
            .iter()
            .position(|e| {
                (e.start - spin.point(Vec3::new(0.0, l, l))).length() < 1e-9
                    && (e.end - spin.point(Vec3::new(l, l, l))).length() < 1e-9
            })
            .unwrap();
        let rounded = fillet_edge(&cube, edge, r, false).unwrap();
        let want = (1.0 - PI / 4.0) * r * r * l;
        assert!((before - big_volume(&rounded) - want).abs() < 0.1);
        // one corner
        let corner = fillet_corner(&cube, spin.point(Vec3::new(l, l, l)), r).unwrap();
        let want = 3.0 * (1.0 - PI / 4.0) * r * r * (l - r) + r * r * r * (1.0 - PI / 6.0);
        let removed = before - big_volume(&corner);
        assert!((removed - want).abs() / want < 0.03, "{removed} vs {want}");
    }

    #[test]
    fn concave_fillets_work_on_rotated_solids() {
        use std::f64::consts::PI;
        let slab = box_part(10.0, 10.0, 5.0);
        let wall = box_part(5.0, 10.0, 10.0);
        let l = crate::boolean(&slab, &wall, BoolOp::Union).unwrap();
        let spin =
            crate::Xform::rotation_about(Vec3::new(2.0, -1.0, 1.0) * (1.0 / 6.0_f64.sqrt()), 0.9)
                .then(&crate::Xform::translation(Vec3::new(-4.0, 1.0, 2.0)));
        let l = l.transformed(&spin);
        let (a, b) = (
            spin.point(Vec3::new(5.0, 0.0, 5.0)),
            spin.point(Vec3::new(5.0, 10.0, 5.0)),
        );
        let inner = l
            .edges()
            .iter()
            .position(|e| {
                ((e.start - a).length() < 1e-9 && (e.end - b).length() < 1e-9)
                    || ((e.start - b).length() < 1e-9 && (e.end - a).length() < 1e-9)
            })
            .unwrap();
        let before = big_volume(&l);
        let filled = fillet_edge(&l, inner, 1.5, false).unwrap();
        let gain = (1.0 - PI / 4.0) * 1.5 * 1.5 * 10.0;
        assert!((big_volume(&filled) - before - gain).abs() < 0.15);
    }

    #[test]
    fn successive_fillets_on_a_rotated_box_stay_closed() {
        let spin =
            crate::Xform::rotation_about(Vec3::new(1.0, 1.0, 0.0) * (1.0 / 2.0_f64.sqrt()), 0.6);
        let cube = box_part(10.0, 10.0, 10.0).transformed(&spin);
        let find = |p: &Part, a: Vec3, b: Vec3| {
            p.edges().iter().position(|e| {
                ((e.start - spin.point(a)).length() < 1e-6
                    && (e.end - spin.point(b)).length() < 1e-6)
                    || ((e.start - spin.point(b)).length() < 1e-6
                        && (e.end - spin.point(a)).length() < 1e-6)
            })
        };
        let top_back = (Vec3::new(0.0, 0.0, 10.0), Vec3::new(10.0, 0.0, 10.0));
        let first = fillet_edge(
            &cube,
            find(&cube, top_back.0, top_back.1).unwrap(),
            1.0,
            false,
        )
        .unwrap();
        // the far, parallel edge is still a plain straight edge between two planes
        let top_front = (Vec3::new(0.0, 10.0, 10.0), Vec3::new(10.0, 10.0, 10.0));
        let second = fillet_edge(
            &first,
            find(&first, top_front.0, top_front.1).unwrap(),
            1.0,
            false,
        )
        .unwrap();
        let (mut m, rep) = tessellate_part(&second, &super::tests::fine(&second));
        assert_eq!(rep.failed_faces, 0);
        m.weld(1e-4);
        assert!(m.is_watertight());
    }

    #[test]
    fn every_edge_of_an_oblique_prism_can_be_rounded_cleanly() {
        let prism = extrude(&Profile::polygon(3, 10.0), &Frame::world(), 20.0).unwrap();
        for i in 0..prism.edges().len() {
            let out =
                fillet_edge(&prism, i, 2.0, false).unwrap_or_else(|e| panic!("edge {i}: {e}"));
            let (mut m, rep) = tessellate_part(&out, &super::tests::fine(&out));
            assert_eq!(rep.failed_faces, 0, "edge {i}");
            m.weld(1e-4);
            assert!(m.is_watertight(), "edge {i} not watertight");
        }
    }

    #[test]
    fn corner_blends_work_on_non_right_angled_corners() {
        // equilateral triangular prism: the top corners have faces at 90°, 90° and 60°
        let prism = extrude(&Profile::polygon(3, 10.0), &Frame::world(), 20.0).unwrap();
        let mut top: Vec<Vec3> = Vec::new();
        for e in prism.edges() {
            for p in [e.start, e.end] {
                if (p.z - 20.0).abs() < 1e-9 && !top.iter().any(|q| (*q - p).length() < 1e-9) {
                    top.push(p);
                }
            }
        }
        assert_eq!(top.len(), 3);
        let before = big_volume(&prism);
        let removed: Vec<f64> = top
            .iter()
            .map(|v| {
                let out = fillet_corner(&prism, *v, 2.0).unwrap();
                assert!(out
                    .faces
                    .iter()
                    .any(|f| matches!(f.surface, Surface::Sphere { .. })));
                let (mut m, rep) = tessellate_part(&out, &super::tests::fine(&out));
                assert_eq!(rep.failed_faces, 0);
                m.weld(1e-4);
                let mut uses: std::collections::HashMap<(u32, u32), i32> = Default::default();
                for t in &m.triangles {
                    for k in 0..3 {
                        *uses.entry((t[k], t[(k + 1) % 3])).or_default() += 1;
                    }
                }
                let open = uses
                    .iter()
                    .filter(|(&(a, b), &c)| c != 1 || uses.get(&(b, a)) != Some(&1))
                    .count();
                assert!(open * 500 < uses.len(), "{open} open of {}", uses.len());
                before - big_volume(&out)
            })
            .collect();
        // the three corners are equivalent by symmetry
        for w in &removed {
            assert!((w - removed[0]).abs() < 0.03 * removed[0], "{removed:?}");
        }
        assert!(removed[0] > 50.0 && removed[0] < 90.0, "{removed:?}");
    }

    #[test]
    fn concave_corner_blends_fill_the_inside_of_a_cavity() {
        use std::f64::consts::PI;
        let outer = box_part(30.0, 30.0, 30.0);
        let pocket_tool = box_part(10.0, 10.0, 12.0)
            .transformed(&crate::Xform::translation(Vec3::new(10.0, 10.0, 22.0)));
        let pocket = crate::boolean(&outer, &pocket_tool, BoolOp::Subtract).unwrap();
        // pocket 10 × 10 in plan, 8 deep: the floor corner at (10, 10, 22) has edges 10, 10 and 8
        let r = 2.0;
        let corner = Vec3::new(10.0, 10.0, 22.0);
        let before = big_volume(&pocket);
        let filled = fillet_corner(&pocket, corner, r).unwrap();
        let strip = (1.0 - PI / 4.0) * r * r;
        let want = strip * (8.0 + 8.0 + 6.0) + r * r * r * (1.0 - PI / 6.0);
        let gained = big_volume(&filled) - before;
        assert!((gained - want).abs() / want < 0.05, "{gained} vs {want}");
        assert!(filled
            .faces
            .iter()
            .any(|f| matches!(f.surface, Surface::Sphere { .. })));
    }

    #[test]
    fn variable_radius_fillet_removes_the_integrated_volume() {
        use std::f64::consts::PI;
        let cube = box_part(10.0, 10.0, 10.0);
        let edge = cube
            .edges()
            .iter()
            .position(|e| {
                (e.start - Vec3::new(0.0, 0.0, 10.0)).length() < 1e-9
                    && (e.end - Vec3::new(10.0, 0.0, 10.0)).length() < 1e-9
            })
            .unwrap();
        let before = big_volume(&cube);
        let (r1, r2) = (1.0, 3.0);
        let out = fillet_edge_var(&cube, edge, r1, r2, false).unwrap();
        // ∫ (1 - π/4) r(s)² ds for r linear from r1 to r2 over L = 10
        let want = (1.0 - PI / 4.0) * 10.0 * (r1 * r1 + r1 * r2 + r2 * r2) / 3.0;
        let removed = before - big_volume(&out);
        assert!((removed - want).abs() / want < 0.03, "{removed} vs {want}");
        // closed and consistent
        let (mut m, rep) = tessellate_part(&out, &super::tests::fine(&out));
        assert_eq!(rep.failed_faces, 0);
        m.weld(1e-4);
        assert!(m.is_watertight());
        // reversing the ramp removes the same volume
        let back = fillet_edge_var(&cube, edge, r2, r1, false).unwrap();
        assert!((before - big_volume(&back) - removed).abs() < 0.05 * removed);
        assert!(matches!(
            fillet_edge_var(&cube, edge, 1.0, -1.0, false),
            Err(FilletError::BadSize)
        ));
    }

    /// Area of the region between a line, a circle meeting it at 90° (material outside the
    /// circle) and the fillet arc of radius `r` — computed independently of the kernel.
    fn notch_corner_area(big_r: f64, r: f64) -> f64 {
        // circle centre (-big_r, 0) mirrored to (big_r, 0) is equivalent; use centre (R, 0), edge at O
        let o = [big_r, 0.0];
        let cx = big_r - ((big_r + r).powi(2) - r * r).sqrt();
        let c = [cx, r];
        let p1 = [cx, 0.0];
        let k = big_r / (big_r + r);
        let p2 = [o[0] + (c[0] - o[0]) * k, o[1] + (c[1] - o[1]) * k];
        let mut poly: Vec<[f64; 2]> = vec![[0.0, 0.0], p1];
        // fillet arc from p1 to p2 around c (short way)
        let a0 = (p1[1] - c[1]).atan2(p1[0] - c[0]);
        let mut da = (p2[1] - c[1]).atan2(p2[0] - c[0]) - a0;
        while da > std::f64::consts::PI {
            da -= std::f64::consts::TAU;
        }
        while da < -std::f64::consts::PI {
            da += std::f64::consts::TAU;
        }
        for i in 1..=2000 {
            let t = a0 + da * i as f64 / 2000.0;
            poly.push([c[0] + r * t.cos(), c[1] + r * t.sin()]);
        }
        // circle arc from p2 back to O
        let b0 = (p2[1] - o[1]).atan2(p2[0] - o[0]);
        let mut db = (0.0 - o[1]).atan2(0.0 - o[0]) - b0;
        while db > std::f64::consts::PI {
            db -= std::f64::consts::TAU;
        }
        while db < -std::f64::consts::PI {
            db += std::f64::consts::TAU;
        }
        for i in 1..=2000 {
            let t = b0 + db * i as f64 / 2000.0;
            poly.push([o[0] + big_r * t.cos(), o[1] + big_r * t.sin()]);
        }
        let mut a = 0.0;
        for i in 0..poly.len() {
            let (p, q) = (poly[i], poly[(i + 1) % poly.len()]);
            a += p[0] * q[1] - q[0] * p[1];
        }
        a.abs() * 0.5
    }

    #[test]
    fn fillet_between_a_plane_and_a_parallel_cylinder() {
        // plate 40 × 20 × 5 with a round notch (R = 4) cut into its y = 0 side at x = 20
        let plate = box_part(40.0, 20.0, 5.0);
        let tool = cylinder_part_in(
            Frame::new(
                Vec3::new(20.0, 0.0, -1.0),
                Vec3::new(0.0, 0.0, 1.0),
                Vec3::new(1.0, 0.0, 0.0),
            ),
            4.0,
            7.0,
        );
        let notched = crate::boolean(&plate, &tool, BoolOp::Subtract).unwrap();
        let edge = notched
            .edges()
            .iter()
            .position(|e| {
                matches!(e.curve, Curve::Line { .. })
                    && (e.start.x - 24.0).abs() < 1e-6
                    && (e.end.x - 24.0).abs() < 1e-6
                    && e.start.y.abs() < 1e-6
                    && (e.start.z - e.end.z).abs() > 1.0
            })
            .expect("vertical notch edge");
        let r = 1.0;
        let before = big_volume(&notched);
        let out = fillet_edge(&notched, edge, r, false).unwrap();
        let removed = before - big_volume(&out);
        let want = notch_corner_area(4.0, r) * 5.0;
        assert!((removed - want).abs() / want < 0.05, "{removed} vs {want}");
        let (mut m, rep) = tessellate_part(&out, &super::tests::fine(&out));
        assert_eq!(rep.failed_faces, 0);
        m.weld(1e-4);
        assert!(m.is_watertight());
    }

    #[test]
    fn concave_fillet_where_a_rod_meets_a_wall() {
        // plate 40 × 20 × 5 with a round rod (R = 4) fused to its y = 0 side at x = 20
        let plate = box_part(40.0, 20.0, 5.0);
        let rod = cylinder_part_in(
            Frame::new(
                Vec3::new(20.0, 0.0, 0.0),
                Vec3::new(0.0, 0.0, 1.0),
                Vec3::new(1.0, 0.0, 0.0),
            ),
            4.0,
            5.0,
        );
        let fused = crate::boolean(&plate, &rod, BoolOp::Union).unwrap();
        let edge = fused
            .edges()
            .iter()
            .position(|e| {
                matches!(e.curve, Curve::Line { .. })
                    && (e.start.x - 24.0).abs() < 1e-6
                    && (e.end.x - 24.0).abs() < 1e-6
                    && e.start.y.abs() < 1e-6
                    && (e.start.z - e.end.z).abs() > 1.0
            })
            .expect("junction edge");
        let r = 1.0;
        let before = big_volume(&fused);
        let out = fillet_edge(&fused, edge, r, false).unwrap();
        let gained = big_volume(&out) - before;
        let want = notch_corner_area(4.0, r) * 5.0;
        assert!((gained - want).abs() / want < 0.08, "{gained} vs {want}");
    }

    /// Volume removed by rounding the convex corner between two meridian lines, by Pappus:
    /// `2π · r̄ · A` over the corner region, computed independently of the kernel. `edge` is the
    /// corner point (r, z); `t1`, `t2` unit directions along the lines away from it.
    fn pappus_line_corner(edge: [f64; 2], t1: [f64; 2], t2: [f64; 2], r: f64) -> f64 {
        // inward bisector and the fillet centre at distance r from both lines
        let cosphi = t1[0] * t2[0] + t1[1] * t2[1];
        let phi = cosphi.acos();
        let b = [t1[0] + t2[0], t1[1] + t2[1]];
        let bl = b[0].hypot(b[1]);
        let c = [
            edge[0] + b[0] / bl * r / (phi / 2.0).sin(),
            edge[1] + b[1] / bl * r / (phi / 2.0).sin(),
        ];
        let tl = r / (phi / 2.0).tan();
        let p1 = [edge[0] + t1[0] * tl, edge[1] + t1[1] * tl];
        let p2 = [edge[0] + t2[0] * tl, edge[1] + t2[1] * tl];
        let a1 = (p1[1] - c[1]).atan2(p1[0] - c[0]);
        let mut da = (p2[1] - c[1]).atan2(p2[0] - c[0]) - a1;
        while da > std::f64::consts::PI {
            da -= std::f64::consts::TAU;
        }
        while da < -std::f64::consts::PI {
            da += std::f64::consts::TAU;
        }
        let mut poly = vec![edge, p1];
        for i in 1..=4000 {
            let t = a1 + da * i as f64 / 4000.0;
            poly.push([c[0] + r * t.cos(), c[1] + r * t.sin()]);
        }
        // polygon area and first moment about the axis (x = 0)
        let (mut area, mut mx) = (0.0, 0.0);
        for i in 0..poly.len() {
            let (p, q) = (poly[i], poly[(i + 1) % poly.len()]);
            let cr = p[0] * q[1] - q[0] * p[1];
            area += cr;
            mx += cr * (p[0] + q[0]);
        }
        let (area, mx) = (area / 2.0, mx / 6.0);
        std::f64::consts::TAU * mx.abs() * (area / area.abs())
    }

    #[test]
    fn rims_between_a_cylinder_and_a_cone_can_be_rounded() {
        use crate::profile::{revolve, Loop2, Profile, ProfileAxis, Seg2};
        use std::f64::consts::TAU;
        // bullet: cylinder r = 3 up to y = 4, cone to r = 1 at y = 6, flat top
        let pts = [[0.0, 0.0], [3.0, 0.0], [3.0, 4.0], [1.0, 6.0], [0.0, 6.0]];
        let segs = (0..5)
            .map(|i| Seg2::Line {
                a: pts[i],
                b: pts[(i + 1) % 5],
            })
            .collect();
        let bullet = revolve(
            &Profile {
                outer: Loop2 { segs },
                holes: vec![],
            },
            &Frame::world(),
            ProfileAxis::Y,
            TAU,
        )
        .unwrap();
        let ring = |radius: f64, y: f64| {
            bullet
                .edges()
                .iter()
                .position(|e| {
                    matches!(e.curve, Curve::Circle { .. })
                        && (e.start.x.hypot(e.start.z) - radius).abs() < 1e-9
                        && (e.start.y - y).abs() < 1e-9
                })
                .unwrap()
        };
        let before = big_volume(&bullet);
        let r = 0.6;
        // cylinder / cone shoulder at (3, 4): lines go down (-y) and along the cone (-1, 1)/√2
        let shoulder = fillet_edge(&bullet, ring(3.0, 4.0), r, false).unwrap();
        let want = pappus_line_corner(
            [3.0, 4.0],
            [0.0, -1.0],
            [
                -std::f64::consts::FRAC_1_SQRT_2,
                std::f64::consts::FRAC_1_SQRT_2,
            ],
            r,
        );
        let removed = before - big_volume(&shoulder);
        assert!((removed - want).abs() / want < 0.06, "{removed} vs {want}");
        // cone / flat top at (1, 6)
        let tip = fillet_edge(&bullet, ring(1.0, 6.0), r, false).unwrap();
        let want = pappus_line_corner(
            [1.0, 6.0],
            [-1.0, 0.0],
            [
                std::f64::consts::FRAC_1_SQRT_2,
                -std::f64::consts::FRAC_1_SQRT_2,
            ],
            r,
        );
        let removed = before - big_volume(&tip);
        // an obtuse corner removes very little: compare in absolute terms
        assert!((removed - want).abs() < 0.01, "{removed} vs {want}");
    }

    #[test]
    fn corner_blend_boundary_is_clean_not_fragmented() {
        // the ball slightly larger than the fillets crosses them instead of touching them
        // tangentially: exactly three long arcs separate the sphere from the three cylinders
        let cube = box_part(10.0, 10.0, 10.0);
        let out = fillet_corner(&cube, Vec3::new(10.0, 10.0, 10.0), 2.0).unwrap();
        let sphere_faces = out
            .faces
            .iter()
            .filter(|f| matches!(f.surface, Surface::Sphere { .. }))
            .count();
        assert_eq!(sphere_faces, 1);
        let on_sphere: Vec<_> = out
            .edges()
            .into_iter()
            .filter(|e| {
                out.faces.iter().any(|f| {
                    matches!(f.surface, Surface::Sphere { .. })
                        && f.loops
                            .iter()
                            .any(|l| l.coedges.iter().any(|c| Arc::ptr_eq(&c.edge, e)))
                })
            })
            .collect();
        assert_eq!(on_sphere.len(), 3, "sphere patch bounded by three arcs");
        // (each about a quarter of a circle of the ball's radius: not a stub; as exact
        // circles they take few points)
        for e in &on_sphere {
            let pts = e.polyline(0.01);
            let length: f64 = pts.windows(2).map(|w| (w[1] - w[0]).length()).sum();
            assert!(length > 2.0, "arc is not a stub: {length}");
        }
    }

    #[test]
    fn bore_mouths_round_for_several_plate_and_radius_combinations() {
        // regression: the revolved cutter's seam used to coincide with the bore's seam
        for (w, h, r, t) in [
            (40.0, 10.0, 8.0, 2.0),
            (40.0, 10.0, 8.0, 1.0),
            (40.0, 10.0, 8.0, 3.0),
            (20.0, 4.0, 2.0, 0.4),
            (30.0, 6.0, 5.0, 1.5),
        ] {
            let plate = box_part(w, w, h);
            let bore = cylinder_part_in(
                Frame::new(
                    Vec3::new(w / 2.0, w / 2.0, -2.0),
                    Vec3::new(0.0, 0.0, 1.0),
                    Vec3::new(1.0, 0.0, 0.0),
                ),
                r,
                h + 4.0,
            );
            let holed = crate::boolean::boolean(&plate, &bore, BoolOp::Subtract).unwrap();
            let mouth = holed
                .edges()
                .iter()
                .position(|e| {
                    matches!(e.curve, Curve::Circle { .. }) && (e.start.z - h).abs() < 1e-6
                })
                .unwrap();
            let out = fillet_edge(&holed, mouth, t, false)
                .unwrap_or_else(|e| panic!("plate {w}×{h}, bore r {r}, fillet {t}: {e}"));
            let (mut m, rep) = tessellate_part(&out, &super::tests::fine(&out));
            assert_eq!(rep.failed_faces, 0);
            m.weld(1e-4);
            assert!(m.is_watertight());
        }
    }

    #[test]
    fn circular_rims_are_edited_exactly_with_one_rim_face() {
        let cyl = cylinder_part(3.0, 5.0);
        let top = cyl
            .edges()
            .iter()
            .position(|e| matches!(e.curve, Curve::Circle { .. }) && (e.start.z - 5.0).abs() < 1e-9)
            .unwrap();
        let out = fillet_edge(&cyl, top, 0.5, false).unwrap();
        assert_eq!(out.faces.len(), cyl.faces.len() + 1);
        let torus: Vec<_> = out
            .faces
            .iter()
            .filter_map(|f| match f.surface {
                Surface::Torus { major, minor, .. } => Some((major, minor)),
                _ => None,
            })
            .collect();
        assert_eq!(torus.len(), 1);
        assert!((torus[0].0 - 2.5).abs() < 1e-9 && (torus[0].1 - 0.5).abs() < 1e-9);
        // the other circles are untouched exact circles at the tangent heights
        let rings = out
            .edges()
            .iter()
            .filter(|e| matches!(e.curve, Curve::Circle { .. }))
            .count();
        assert_eq!(rings, 3, "bottom rim plus the two tangent circles");
        // a fillet bigger than the lid is refused instead of corrupting the solid
        assert!(fillet_edge(&cyl, top, 4.0, false).is_err());
    }

    #[test]
    fn the_rim_of_a_cut_sphere_is_rounded_by_direct_editing() {
        use crate::primitives::sphere_part;
        // sphere of radius 5 cut by the plane z = 3: a flat face (r = 4) on a round body
        let ball = sphere_part(5.0);
        let slab = box_part(20.0, 20.0, 20.0)
            .transformed(&crate::Xform::translation(Vec3::new(-10.0, -10.0, -17.0)));
        let cut = crate::boolean(&ball, &slab, BoolOp::Intersect).unwrap();
        let rim = cut
            .edges()
            .iter()
            .position(|e| matches!(e.curve, Curve::Circle { .. }) && (e.start.z - 3.0).abs() < 1e-6)
            .expect("rim circle");
        let open_edges = |p: &Part| {
            let (mut m, rep) = tessellate_part(p, &super::tests::fine(p));
            assert_eq!(rep.failed_faces, 0);
            // (a weld of 1e-4 merged the fine cells round the sphere's pole into folds)
            m.weld(1e-6);
            let mut uses: std::collections::HashMap<(u32, u32), i32> = Default::default();
            for t in &m.triangles {
                for k in 0..3 {
                    *uses.entry((t[k], t[(k + 1) % 3])).or_default() += 1;
                }
            }
            uses.iter()
                .filter(|(&(a, b), &c)| c != 1 || uses.get(&(b, a)) != Some(&1))
                .count()
        };
        let before = big_volume(&cut);
        let r = 0.4;
        let out = fillet_edge(&cut, rim, r, false).unwrap();
        assert_eq!(
            out.faces.len(),
            cut.faces.len() + 1,
            "one new toroidal face"
        );
        let removed = before - big_volume(&out);
        // local approximation: two lines meeting at the rim (r = 4, z = 3); the sphere's
        // tangent heads down and outwards
        let want = pappus_line_corner([4.0, 3.0], [-1.0, 0.0], [0.6, -0.8], r);
        assert!((removed - want).abs() / want < 0.2, "{removed} vs {want}");
        // both close up
        assert_eq!(open_edges(&cut), 0);
        assert_eq!(open_edges(&out), 0);
    }

    /// Replace the circle edge `e` by two half arcs (as many STEP exporters write them).
    fn split_circle(part: &Part, e: &Arc<Edge>) -> Part {
        use crate::topo::{CoEdge, Face, Loop};
        let Curve::Circle { frame, .. } = &e.curve else {
            panic!("not a circle")
        };
        let mid = frame.o * 2.0 - e.start;
        let a1 = Arc::new(Edge::new(e.curve.clone(), e.start, mid, true));
        let a2 = Arc::new(Edge::new(e.curve.clone(), mid, e.start, true));
        let faces = part
            .faces
            .iter()
            .map(|f| Face {
                surface: f.surface.clone(),
                same_sense: f.same_sense,
                loops: f
                    .loops
                    .iter()
                    .map(|l| Loop {
                        coedges: l
                            .coedges
                            .iter()
                            .flat_map(|ce| {
                                if Arc::ptr_eq(&ce.edge, e) {
                                    let (x, y) = (a1.clone(), a2.clone());
                                    if ce.forward {
                                        vec![
                                            CoEdge {
                                                edge: x,
                                                forward: true,
                                            },
                                            CoEdge {
                                                edge: y,
                                                forward: true,
                                            },
                                        ]
                                    } else {
                                        vec![
                                            CoEdge {
                                                edge: y,
                                                forward: false,
                                            },
                                            CoEdge {
                                                edge: x,
                                                forward: false,
                                            },
                                        ]
                                    }
                                } else {
                                    vec![ce.clone()]
                                }
                            })
                            .collect(),
                    })
                    .collect(),
            })
            .collect();
        Part {
            faces,
            ..part.clone()
        }
    }

    #[test]
    fn rims_split_into_half_arcs_are_rounded_like_whole_circles() {
        let cyl = cylinder_part(3.0, 5.0);
        let top = cyl
            .edges()
            .into_iter()
            .find(|e| matches!(e.curve, Curve::Circle { .. }) && (e.start.z - 5.0).abs() < 1e-9)
            .unwrap();
        let split = split_circle(&cyl, &top);
        assert_eq!(split.edges().len(), cyl.edges().len() + 1);
        let arc = split
            .edges()
            .iter()
            .position(|e| {
                matches!(e.curve, Curve::Circle { .. })
                    && (e.start.z - 5.0).abs() < 1e-9
                    && (e.start - e.end).length() > 1.0
            })
            .unwrap();
        let out = fillet_edge(&split, arc, 0.5, false).unwrap();
        assert_eq!(out.faces.len(), cyl.faces.len() + 1, "one toroidal face");
        // identical to rounding the unsplit circle
        let whole = fillet_edge(
            &cyl,
            cyl.edges()
                .iter()
                .position(|e| Arc::ptr_eq(e, &top))
                .unwrap(),
            0.5,
            false,
        )
        .unwrap();
        let (va, vb) = (big_volume(&out), big_volume(&whole));
        assert!((va - vb).abs() < 1e-3 * vb, "{va} vs {vb}");
        let (mut m, rep) = tessellate_part(&out, &super::tests::fine(&out));
        assert_eq!(rep.failed_faces, 0);
        m.weld(1e-6);
        assert!(m.is_watertight());
    }

    #[test]
    fn toroidal_fillet_takes_the_short_way_round_the_tube() {
        // concave rim: the fillet arc runs from the tube's inner side (v = π) down to v = -π/2;
        // the face must be the quarter of the torus, not the other three quarters
        let pin = cylinder_part(5.0, 20.0);
        let head = cylinder_part(8.0, 4.0)
            .transformed(&crate::Xform::translation(Vec3::new(0.0, 0.0, -4.0)));
        let both = crate::boolean(&head, &pin, BoolOp::Union).unwrap();
        let rim = both
            .edges()
            .iter()
            .position(|e| {
                matches!(e.curve, Curve::Circle { .. })
                    && (e.start.z).abs() < 1e-6
                    && ((e.start.x.hypot(e.start.y)) - 5.0).abs() < 1e-6
            })
            .expect("pin / head junction");
        let before = big_volume(&both);
        let out = fillet_edge(&both, rim, 0.8, false).unwrap();
        let gained = big_volume(&out) - before;
        // added ring: (1 - π/4)·r² · 2π·(5 + r·(1 - 4/(3(4-π)))…) ≈ area × centroid radius
        let area = (1.0 - std::f64::consts::PI / 4.0) * 0.64;
        assert!(
            gained > 0.0 && gained < area * std::f64::consts::TAU * 6.0,
            "{gained}"
        );
        assert!(gained > area * std::f64::consts::TAU * 5.0, "{gained}");
        let (mut m, rep) = tessellate_part(&out, &super::tests::fine(&out));
        assert_eq!(rep.failed_faces, 0);
        m.weld(1e-5);
        assert!(m.is_watertight());
    }

    #[test]
    fn mixed_convex_and_concave_corner_is_rounded_edge_by_edge() {
        use crate::xform::Xform;
        use nurbix_mesh::csg::BoolOp;
        let base = box_part(10.0, 10.0, 4.0);
        let tower =
            box_part(4.0, 4.0, 4.0).transformed(&Xform::translation(Vec3::new(2.0, 2.0, 4.0)));
        let l = crate::boolean(&base, &tower, BoolOp::Union).unwrap();
        let v = Vec3::new(6.0, 2.0, 4.0);
        let out = fillet_corner(&l, v, 0.5).expect("mixed corner");
        let (mut m, rep) = tessellate_part(&out, &TessParams::for_part(&out));
        let vol = m.signed_volume();
        m.weld(1e-6);
        assert_eq!(rep.failed_faces, 0, "{:?}", rep.failures);
        assert!(m.is_watertight());
        assert!((vol - 464.0).abs() < 1.0, "{vol}");
    }

    /// Volume and closedness of a part tessellated finely.
    fn solid_volume(p: &Part) -> (f64, bool, usize) {
        let (mut m, rep) = tessellate_part(p, &super::tests::fine(p));
        let vol = m.signed_volume();
        m.weld(1e-6);
        (vol, m.is_watertight(), rep.failed_faces)
    }

    #[test]
    fn a_tower_foot_corner_is_rounded_as_one_tangent_chain() {
        // 20 x 20 x 8 slab with an 8 x 8 x 8 tower on it; the corner at the foot of the
        // tower has one convex (the tower's vertical edge) and two concave edges
        let slab = box_part(20.0, 20.0, 8.0);
        let tower = box_part(8.0, 8.0, 8.0)
            .transformed(&crate::xform::Xform::translation(Vec3::new(4.0, 4.0, 8.0)));
        let l = crate::boolean(&slab, &tower, BoolOp::Union).unwrap();
        let r = 1.5;
        let out = fillet_corner(&l, Vec3::new(12.0, 4.0, 8.0), r).expect("mixed corner");
        // removed on the vertical edge, added on the two foot lines and on the quarter torus
        // around the rounded edge (Pappus: the section's centroid lies 1.8345 r' out)
        let k = 1.0 - PI / 4.0;
        let section = k * r * r;
        let torus = section * 1.8345 / 1.5 * r * (PI / 2.0);
        let want = 3712.0 - section * 8.0 + 2.0 * section * 6.5 + torus;
        let (vol, closed, failed) = solid_volume(&out);
        assert_eq!(failed, 0);
        assert!(closed, "closed solid");
        assert!((vol - want).abs() < 0.03, "{vol} vs {want}");
        // 11 faces before, the round of the upright edge and the three pieces of the foot
        assert_eq!(out.faces.len(), 15);
        let count = |is: fn(&Surface) -> bool| out.faces.iter().filter(|f| is(&f.surface)).count();
        assert_eq!(count(|s| matches!(s, Surface::Cylinder { .. })), 3);
        assert_eq!(count(|s| matches!(s, Surface::Torus { .. })), 1);
    }

    #[test]
    fn a_strip_that_runs_away_from_the_part_is_refused() {
        // the foot's arc rounded alone leaves short edges between faces next to smooth: the
        // ball along one of them touched a face's surface two metres from a part of 32 mm
        let slab = box_part(20.0, 20.0, 8.0);
        let tower = box_part(8.0, 8.0, 8.0)
            .transformed(&crate::xform::Xform::translation(Vec3::new(4.0, 4.0, 8.0)));
        let l = crate::boolean(&slab, &tower, BoolOp::Union).unwrap();
        let v = Vec3::new(12.0, 4.0, 8.0);
        let upright = |e: &Arc<Edge>| {
            (e.start - v).length().min((e.end - v).length()) < 1e-9
                && (e.start.z - e.end.z).abs() > 7.0
        };
        let e = l.edges().iter().position(upright).expect("edge");
        let one = fillet_edge(&l, e, 1.5, false).unwrap();
        let near = |p: Vec3| (p - v).length() < 3.0;
        let foot =
            |e: &Arc<Edge>| !matches!(e.curve, Curve::Line { .. }) && near(e.start) && near(e.end);
        let arc = one.edges().iter().position(foot).expect("arc");
        let arc_alone = fillet_edge(&one, arc, 1.5, false).unwrap();
        let mut served = 0;
        for i in 0..arc_alone.edges().len() {
            if let Ok(c) = edge_cutter(&arc_alone, i, 1.5, false) {
                let (lo, hi) = c.part.bounds().expect("bounds");
                assert!((hi - lo).length() < 100.0, "edge {i}: {lo:?} {hi:?}");
                served += 1;
            }
        }
        assert!(served > 10, "{served}");
    }
}
