//! Direct editing: faces of a solid moved, tilted or taken away without its history.
//!
//! Planar faces are edited by their planes: the faces whose planes change are given new ones
//! and every corner they touch is put where its faces' planes now meet, the straight edges
//! between the corners following ([`offset_face`], [`move_faces`], [`draft_faces`]). The
//! topology stays: an edit that would need a new edge or lose a face is refused.
//!
//! [`delete_face`] takes a feature away: a hole, pocket or boss (the faces reached from the
//! picked one without crossing into a face through one of its inner outlines; those outlines
//! go with them), or a chamfer or round between two planar faces (they are carried on to
//! where they meet). A round joined to others without a crease goes with them
//! ([`blend_chain`], [`delete_blend`]: a box's rounded corner, its ball and three rounds), the
//! gap filled by a solid cut to the faces round it.
//!
//! Cylindrical faces whose rims lie on planes across their axis — holes and bosses — are
//! resized by [`offset_face`] and moved by [`move_faces`].
//!
//! Other curved faces (cylinders, cones, spheres and tori anywhere) are offset and moved by
//! giving them their new surfaces and rebuilding what touches them (`resurface`): each edge
//! of a changed face becomes the curve in which its two faces' surfaces now meet near where
//! it was (traced by [`crate::ssi`]: exact where a plane cuts an analytic surface), each
//! corner the point where its faces now meet (Newton steps on their surfaces from where it
//! was carried), and an edge along which a face meets itself (a seam) is carried with the
//! surface's parameters. (cadrs's local operations, `cadrs_kernel/src/native/local.rs`, MIT
//! or Apache-2.0, work the same way.)

use crate::geom::{rotate_dir, Curve, Frame, Surface};
use crate::tess::{tessellate_part, TessParams};
use crate::topo::{CoEdge, Edge, Face, Loop, Part};
use crate::xform::Xform;
use nurbix_nurbs::Vec3;
use std::collections::{HashMap, HashSet};
use std::sync::Arc;

#[derive(Debug, Clone, PartialEq)]
pub enum DirectError {
    /// There is no such face.
    NoFace,
    /// The face (or one meeting it at a corner that moves) is of a kind this edit cannot
    /// carry: a curved face where planes are needed, a hole whose rims are not circles on
    /// planes across its axis.
    Unsupported(&'static str),
    /// An edge that would have to change is not straight.
    Curved,
    /// The corner's faces no longer meet in one point (more than three met there), or the
    /// planes are parallel.
    Corner,
    /// The edit turns the solid inside out, opens it or makes faces cross.
    Invalid,
}

impl std::fmt::Display for DirectError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            DirectError::NoFace => f.write_str("no such face"),
            DirectError::Unsupported(why) => f.write_str(why),
            DirectError::Curved => f.write_str("a curved edge would have to change"),
            DirectError::Corner => {
                f.write_str("the faces at a corner would no longer meet in one point")
            }
            DirectError::Invalid => f.write_str("the result is not a valid solid"),
        }
    }
}

type Key = [i64; 3];

fn unit(v: Vec3) -> Vec3 {
    v * (1.0 / v.length().max(1e-300))
}

/// A plane as its outward unit normal and its distance from the origin along it.
#[derive(Clone, Copy, Debug)]
struct Plane {
    n: Vec3,
    d: f64,
}

fn plane_of(f: &Face) -> Option<Plane> {
    let Surface::Plane(fr) = &f.surface else {
        return None;
    };
    let n = unit(fr.z) * if f.same_sense { 1.0 } else { -1.0 };
    Some(Plane { n, d: n.dot(fr.o) })
}

/// The point where three planes meet.
fn meet(a: Plane, b: Plane, c: Plane) -> Option<Vec3> {
    let det = a.n.dot(b.n.cross(c.n));
    if det.abs() < 1e-9 {
        return None;
    }
    Some((b.n.cross(c.n) * a.d + c.n.cross(a.n) * b.d + a.n.cross(b.n) * c.d) * (1.0 / det))
}

/// The solid seen as corners: which faces meet at each.
struct Corners {
    cell: f64,
    size: f64,
    /// Corner → the faces with it on their outlines.
    faces: HashMap<Key, Vec<usize>>,
    at: HashMap<Key, Vec3>,
}

impl Corners {
    fn new(part: &Part) -> Corners {
        let size = part
            .bounds()
            .map_or(1.0, |(lo, hi)| (hi - lo).length())
            .max(1e-9);
        let mut c = Corners {
            cell: 1e-7 * size,
            size,
            faces: HashMap::new(),
            at: HashMap::new(),
        };
        for (fi, f) in part.faces.iter().enumerate() {
            for ce in f.loops.iter().flat_map(|l| &l.coedges) {
                for p in [ce.edge.start, ce.edge.end] {
                    let k = c.key(p);
                    let list = c.faces.entry(k).or_default();
                    if !list.contains(&fi) {
                        list.push(fi);
                    }
                    c.at.insert(k, p);
                }
            }
        }
        c
    }

    fn key(&self, p: Vec3) -> Key {
        [
            (p.x / self.cell).round() as i64,
            (p.y / self.cell).round() as i64,
            (p.z / self.cell).round() as i64,
        ]
    }
}

/// `part` with the planes of the faces in `planes` replaced and the faces in `gone` taken
/// away: the corners those faces touch go where their faces' planes meet, straight edges
/// follow, edges whose ends come together vanish.
fn replan(
    part: &Part,
    planes: &HashMap<usize, Plane>,
    gone: &HashSet<usize>,
) -> Result<Part, DirectError> {
    let corners = Corners::new(part);
    let plane_now = |fi: usize| -> Option<Plane> {
        planes
            .get(&fi)
            .copied()
            .or_else(|| plane_of(&part.faces[fi]))
    };
    // the faces beside each face taken away (they supply the third plane of its corners)
    let mut beside: HashMap<usize, Vec<usize>> = HashMap::new();
    let mut users: HashMap<*const Edge, Vec<usize>> = HashMap::new();
    for (fi, f) in part.faces.iter().enumerate() {
        for ce in f.loops.iter().flat_map(|l| &l.coedges) {
            users.entry(Arc::as_ptr(&ce.edge)).or_default().push(fi);
        }
    }
    for &g in gone {
        let mut list = Vec::new();
        for ce in part.faces[g].loops.iter().flat_map(|l| &l.coedges) {
            for &o in &users[&Arc::as_ptr(&ce.edge)] {
                if o != g && !gone.contains(&o) && !list.contains(&o) {
                    list.push(o);
                }
            }
        }
        beside.insert(g, list);
    }
    // where each corner that moves goes
    let mut moved: HashMap<Key, Vec3> = HashMap::new();
    for (k, faces) in &corners.faces {
        let touched = faces
            .iter()
            .any(|f| planes.contains_key(f) || gone.contains(f));
        if !touched {
            continue;
        }
        let old = corners.at[k];
        let mut here: Vec<Plane> = Vec::new();
        for &f in faces.iter().filter(|f| !gone.contains(f)) {
            here.push(plane_now(f).ok_or(DirectError::Unsupported(
                "a curved face meets a corner that would move",
            ))?);
        }
        // the corner of a face taken away: the faces beside that face close it
        let mut spare: Vec<Plane> = Vec::new();
        for g in faces.iter().filter(|f| gone.contains(f)) {
            for &o in &beside[g] {
                if !faces.contains(&o) {
                    if let Some(p) = plane_now(o) {
                        spare.push(p);
                    }
                }
            }
        }
        // the three planes that fix the point best; with too few, one of the spare ones
        let mut best: Option<(f64, Vec3)> = None;
        let n = here.len();
        for a in 0..n {
            for b in a + 1..n {
                for c in b + 1..n {
                    let det = here[a].n.dot(here[b].n.cross(here[c].n)).abs();
                    if let Some(p) = meet(here[a], here[b], here[c]) {
                        if best.is_none_or(|(d, _)| det > d) {
                            best = Some((det, p));
                        }
                    }
                }
                if n == 2 {
                    for s in &spare {
                        if let Some(p) = meet(here[a], here[b], *s) {
                            // of the spare planes, the one that moves the corner least
                            let near = -(p - old).length();
                            if best.is_none_or(|(d, _)| near > d) {
                                best = Some((near, p));
                            }
                        }
                    }
                }
            }
        }
        let (_, p) = best.ok_or(DirectError::Corner)?;
        // every face of the corner must still pass through it
        if here
            .iter()
            .any(|pl| (pl.n.dot(p) - pl.d).abs() > 1e-6 * corners.size)
        {
            return Err(DirectError::Corner);
        }
        moved.insert(*k, p);
    }
    // the edges between the corners
    let mut made: HashMap<(Key, Key), Arc<Edge>> = HashMap::new();
    let mut faces = Vec::new();
    for (fi, f) in part.faces.iter().enumerate() {
        if gone.contains(&fi) {
            continue;
        }
        let surface = match planes.get(&fi) {
            Some(pl) => {
                let Surface::Plane(fr) = &f.surface else {
                    return Err(DirectError::Unsupported(
                        "only planar faces take a new plane",
                    ));
                };
                let z = pl.n * if f.same_sense { 1.0 } else { -1.0 };
                let o = fr.o - pl.n * (pl.n.dot(fr.o) - pl.d);
                Surface::Plane(Frame::new(o, z, fr.x))
            }
            None => f.surface.clone(),
        };
        let mut loops = Vec::new();
        for l in &f.loops {
            let mut coedges = Vec::new();
            for ce in &l.coedges {
                let e = &ce.edge;
                let (ka, kb) = (corners.key(e.start), corners.key(e.end));
                let (ma, mb) = (moved.get(&ka), moved.get(&kb));
                if ma.is_none() && mb.is_none() {
                    coedges.push(ce.clone());
                    continue;
                }
                let (a, b) = (ma.copied().unwrap_or(e.start), mb.copied().unwrap_or(e.end));
                if (a - b).length() <= 1e-7 * corners.size {
                    // its ends came together: the edge is no more
                    continue;
                }
                if !matches!(e.curve, Curve::Line { .. }) {
                    return Err(DirectError::Curved);
                }
                let (na, nb) = (corners.key(a), corners.key(b));
                let swap = nb < na;
                let key = if swap { (nb, na) } else { (na, nb) };
                let edge = made
                    .entry(key)
                    .or_insert_with(|| {
                        let (s, t) = if swap { (b, a) } else { (a, b) };
                        Arc::new(Edge::new(Curve::Line { o: s, dir: t - s }, s, t, true))
                    })
                    .clone();
                coedges.push(CoEdge {
                    edge,
                    forward: ce.forward != swap,
                });
            }
            let closed_curve = coedges.len() == 1
                && (coedges[0].edge.start - coedges[0].edge.end).length() <= 1e-9 * corners.size;
            if coedges.len() >= 3 || closed_curve || (coedges.len() == 2 && !all_lines(&coedges)) {
                loops.push(Loop { coedges });
            } else if !coedges.is_empty() {
                return Err(DirectError::Invalid);
            }
        }
        if loops.is_empty() {
            return Err(DirectError::Invalid);
        }
        faces.push(Face {
            surface,
            same_sense: f.same_sense,
            loops,
        });
    }
    let out = Part {
        name: part.name.clone(),
        faces,
        color: part.color,
        ..Default::default()
    };
    valid(part, out)
}

fn all_lines(coedges: &[CoEdge]) -> bool {
    coedges
        .iter()
        .all(|c| matches!(c.edge.curve, Curve::Line { .. }))
}

/// `out` if it is a closed solid with its faces the right way round.
fn valid(before: &Part, out: Part) -> Result<Part, DirectError> {
    let (mut m, rep) = tessellate_part(&out, &TessParams::for_part(&out));
    if rep.failed_faces > 0 {
        return Err(DirectError::Invalid);
    }
    let v = m.signed_volume();
    let diag = m.bounds().map_or(1.0, |(a, b)| (b - a).length());
    m.weld(1e-7 * diag);
    let (m0, _) = tessellate_part(before, &TessParams::for_part(before));
    // (a solid stays one, the same way round; an open body is left to its user)
    let was_solid = m0.signed_volume() > 0.0;
    if was_solid && (!m.is_watertight() || v <= 0.0) {
        return Err(DirectError::Invalid);
    }
    Ok(out)
}

/// The faces that are one cylinder with face `face` (a wall in halves is two faces), with its
/// axis (a point, a unit direction) and radius.
fn cylinder_faces(part: &Part, face: usize) -> Option<(Vec<usize>, Vec3, Vec3, f64)> {
    let Surface::Cylinder { frame, radius } = &part.faces.get(face)?.surface else {
        return None;
    };
    let (o, z, r) = (frame.o, unit(frame.z), *radius);
    let tol = 1e-7 * (1.0 + r);
    let same: Vec<usize> = part
        .faces
        .iter()
        .enumerate()
        .filter(|(_, f)| match &f.surface {
            Surface::Cylinder {
                frame: g,
                radius: s,
            } => {
                let off = g.o - o;
                (s - r).abs() < tol
                    && unit(g.z).cross(z).length() < 1e-9
                    && (off - z * off.dot(z)).length() < tol
            }
            _ => false,
        })
        .map(|(i, _)| i)
        .collect();
    // those joined to the picked one through shared edges
    let mut group = vec![face];
    let mut k = 0;
    while k < group.len() {
        for ce in part.faces[group[k]].loops.iter().flat_map(|l| &l.coedges) {
            for &o in &same {
                let shares = part.faces[o]
                    .loops
                    .iter()
                    .flat_map(|l| &l.coedges)
                    .any(|c| Arc::ptr_eq(&c.edge, &ce.edge));
                if shares && !group.contains(&o) {
                    group.push(o);
                }
            }
        }
        k += 1;
    }
    Some((group, o, z, r))
}

/// The hole or boss of cylinder face `face` with a new radius (`grow` added to it) and moved
/// by `shift` (across its axis): its faces and the circles and lines bounding them; the
/// planar faces holding its rims take the new rims.
fn recyl(part: &Part, face: usize, grow: f64, shift: Vec3) -> Result<Part, DirectError> {
    let (group, o, z, r) = cylinder_faces(part, face).ok_or(DirectError::NoFace)?;
    let r2 = r + grow;
    if r2 <= 1e-9 || shift.dot(z).abs() > 1e-9 * (1.0 + shift.length()) {
        return Err(DirectError::Unsupported(
            "the radius must stay positive and the move lie across the axis",
        ));
    }
    let tol = 1e-6 * (1.0 + r);
    // a point of the cylinder as it will be: out from the axis to the new radius, then moved
    let place = |p: Vec3| {
        let rel = p - o;
        let along = z * rel.dot(z);
        o + along + unit(rel - along) * r2 + shift
    };
    let mut edges: HashMap<*const Edge, Arc<Edge>> = HashMap::new();
    for &g in &group {
        for ce in part.faces[g].loops.iter().flat_map(|l| &l.coedges) {
            let e = &ce.edge;
            if edges.contains_key(&Arc::as_ptr(e)) {
                continue;
            }
            let (s, t) = (place(e.start), place(e.end));
            let curve = match &e.curve {
                Curve::Circle { frame, radius } => {
                    let on_axis = {
                        let off = frame.o - o;
                        (off - z * off.dot(z)).length() < tol
                    };
                    if !on_axis
                        || (radius - r).abs() > tol
                        || unit(frame.z).cross(z).length() > 1e-9
                    {
                        return Err(DirectError::Unsupported(
                            "the hole's rims must be circles about its axis",
                        ));
                    }
                    Curve::Circle {
                        frame: Frame {
                            o: frame.o + shift,
                            ..*frame
                        },
                        radius: r2,
                    }
                }
                Curve::Line { dir, .. } if unit(*dir).cross(z).length() < 1e-9 => Curve::Line {
                    o: place(e.start),
                    dir: *dir,
                },
                _ => {
                    return Err(DirectError::Unsupported(
                        "the hole's edges must be circles about its axis and lines along it",
                    ))
                }
            };
            edges.insert(
                Arc::as_ptr(e),
                Arc::new(Edge::new(curve, s, t, e.same_sense())),
            );
        }
    }
    let mut out = part.clone();
    for (fi, f) in out.faces.iter_mut().enumerate() {
        let mut uses = false;
        for ce in f.loops.iter_mut().flat_map(|l| &mut l.coedges) {
            if let Some(e) = edges.get(&Arc::as_ptr(&ce.edge)) {
                ce.edge = e.clone();
                uses = true;
            }
        }
        if group.contains(&fi) {
            if let Surface::Cylinder { frame, radius } = &mut f.surface {
                frame.o += shift;
                *radius = r2;
            }
        } else if uses {
            // the faces holding the rims: planes across the axis
            let across = plane_of(f).is_some_and(|p| p.n.cross(z).length() < 1e-9);
            if !across {
                return Err(DirectError::Unsupported(
                    "the hole's rims must lie on planar faces across its axis",
                ));
            }
        }
    }
    valid(part, out)
}

/// A flat face beside round walls that stand straight up to it, moved by `d` along its normal:
/// the end of a shaft, the floor of a pocket with round corners. `e` where the walls are not so.
fn run_on(part: &Part, face: usize, d: f64, e: DirectError) -> Result<Part, DirectError> {
    if !matches!(e, DirectError::Unsupported(_) | DirectError::Curved) {
        return Err(e);
    }
    valid(part, crate::prism::moved(part, face, d).ok_or(e)?)
}

/// Face `face` moved by `d` along its outward direction: a planar face with its plane (the
/// faces round it grow or shrink to meet it), a hole or boss's wall with its radius.
pub fn offset_face(part: &Part, face: usize, d: f64) -> Result<Part, DirectError> {
    let f = part.faces.get(face).ok_or(DirectError::NoFace)?;
    if let Some(p) = plane_of(f) {
        let planes = HashMap::from([(face, Plane { n: p.n, d: p.d + d })]);
        return replan(part, &planes, &HashSet::new()).or_else(|e| run_on(part, face, d, e));
    }
    match &f.surface {
        // a wall looking away from its axis grows outwards, a hole's inwards
        Surface::Cylinder { .. } => {
            recyl(part, face, if f.same_sense { d } else { -d }, Vec3::ZERO)
        }
        _ => offset_curved(part, face, d),
    }
    .or_else(|e| match &f.surface {
        // a cylinder the hole rule refused: by its new surface
        Surface::Cylinder { .. } => offset_curved(part, face, d).map_err(|_| e),
        _ => Err(e),
    })
}

/// A curved face (cylinder, cone, sphere, torus) moved `d` along its outward normal by its
/// offset surface.
fn offset_curved(part: &Part, face: usize, d: f64) -> Result<Part, DirectError> {
    let f = part.faces.get(face).ok_or(DirectError::NoFace)?;
    let s = if f.same_sense { d } else { -d };
    let surface = match &f.surface {
        Surface::Cylinder { frame, radius } => Surface::Cylinder {
            frame: *frame,
            radius: radius + s,
        },
        Surface::Sphere { frame, radius } => Surface::Sphere {
            frame: *frame,
            radius: radius + s,
        },
        Surface::Torus {
            frame,
            major,
            minor,
        } => Surface::Torus {
            frame: *frame,
            major: *major,
            minor: minor + s,
        },
        // the normal leans back by the half angle: the radius at the frame grows by s / cos
        Surface::Cone {
            frame,
            radius,
            semi_angle,
        } => Surface::Cone {
            frame: *frame,
            radius: radius + s / semi_angle.cos(),
            semi_angle: *semi_angle,
        },
        _ => {
            return Err(DirectError::Unsupported(
                "only planar faces, cylinders, cones, spheres and tori can be moved",
            ))
        }
    };
    let small = match &surface {
        Surface::Cylinder { radius, .. } | Surface::Sphere { radius, .. } => *radius,
        Surface::Torus { minor, .. } => *minor,
        _ => 1.0,
    };
    if small <= 1e-9 {
        return Err(DirectError::Invalid);
    }
    resurface(part, &HashMap::from([(face, surface)]), d.abs())
}

/// A face's surface moved by `shift`.
fn shifted(s: &Surface, shift: Vec3) -> Option<Surface> {
    let mv = |f: &Frame| Frame {
        o: f.o + shift,
        ..*f
    };
    Some(match s {
        Surface::Plane(f) => Surface::Plane(mv(f)),
        Surface::Cylinder { frame, radius } => Surface::Cylinder {
            frame: mv(frame),
            radius: *radius,
        },
        Surface::Cone {
            frame,
            radius,
            semi_angle,
        } => Surface::Cone {
            frame: mv(frame),
            radius: *radius,
            semi_angle: *semi_angle,
        },
        Surface::Sphere { frame, radius } => Surface::Sphere {
            frame: mv(frame),
            radius: *radius,
        },
        Surface::Torus {
            frame,
            major,
            minor,
        } => Surface::Torus {
            frame: mv(frame),
            major: *major,
            minor: *minor,
        },
        _ => return None,
    })
}

/// The point where the surfaces meet nearest `start`: Newton steps on their tangent planes
/// (least squares, held a little towards the start where they do not decide it).
fn meet_surfaces(surfaces: &[&Surface], start: Vec3, scale: f64) -> Option<Vec3> {
    let mut p = start;
    for _ in 0..40 {
        // normal equations of n_i · (p + dp − q_i) = 0, plus a small pull to p
        let mut a = [[0.0f64; 3]; 3];
        let mut b = [0.0f64; 3];
        let mut worst = 0.0f64;
        for s in surfaces {
            let (u, v) = s.inverse(p, None);
            let q = s.point(u, v);
            let n = unit(s.normal(u, v));
            let r = n.dot(q - p);
            worst = worst.max(r.abs());
            let nv = [n.x, n.y, n.z];
            for i in 0..3 {
                for j in 0..3 {
                    a[i][j] += nv[i] * nv[j];
                }
                b[i] += nv[i] * r;
            }
        }
        if worst < 1e-12 * scale {
            return Some(p);
        }
        for (i, row) in a.iter_mut().enumerate() {
            row[i] += 1e-9;
        }
        let det = |m: &[[f64; 3]; 3]| {
            m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
                - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
                + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
        };
        let d = det(&a);
        if d.abs() < 1e-300 {
            return None;
        }
        let mut dp = [0.0; 3];
        for (k, x) in dp.iter_mut().enumerate() {
            let mut m = a;
            for (i, row) in m.iter_mut().enumerate() {
                row[k] = b[i];
            }
            *x = det(&m) / d;
        }
        p += Vec3::new(dp[0], dp[1], dp[2]);
    }
    let ok = surfaces.iter().all(|s| {
        let (u, v) = s.inverse(p, None);
        (s.point(u, v) - p).length() < 1e-7 * scale
    });
    ok.then_some(p)
}

/// `part` with faces given new surfaces (see the module's description); `reach` is about
/// how far the edges move.
fn resurface(part: &Part, new: &HashMap<usize, Surface>, reach: f64) -> Result<Part, DirectError> {
    let surf = |fi: usize| new.get(&fi).unwrap_or(&part.faces[fi].surface);
    let (lo, hi) = part.bounds().unwrap_or((Vec3::ZERO, Vec3::ZERO));
    let scale = (hi - lo).length().max(1e-9);
    let key = |p: Vec3| -> Key {
        let q = 1e-7 * scale;
        [
            (p.x / q).round() as i64,
            (p.y / q).round() as i64,
            (p.z / q).round() as i64,
        ]
    };
    // each edge's faces, each corner's faces
    let mut users: HashMap<*const Edge, (Arc<Edge>, Vec<usize>)> = HashMap::new();
    for (fi, f) in part.faces.iter().enumerate() {
        for ce in f.loops.iter().flat_map(|l| &l.coedges) {
            users
                .entry(Arc::as_ptr(&ce.edge))
                .or_insert_with(|| (ce.edge.clone(), Vec::new()))
                .1
                .push(fi);
        }
    }
    let mut corners: HashMap<Key, (Vec3, Vec<usize>, bool)> = HashMap::new();
    for (e, fs) in users.values() {
        let seam = fs.len() == 2 && fs[0] == fs[1];
        for p in [e.start, e.end] {
            let c = corners.entry(key(p)).or_insert((p, Vec::new(), false));
            for &f in fs {
                if !c.1.contains(&f) {
                    c.1.push(f);
                }
            }
            c.2 |= seam && new.contains_key(&fs[0]);
        }
    }
    // a point carried with a changed face's parameters
    let carry = |fi: usize, p: Vec3| {
        let old = &part.faces[fi].surface;
        let (u, v) = old.inverse(p, None);
        surf(fi).point(u, v)
    };
    let mut moved: HashMap<Key, Vec3> = HashMap::new();
    for (k, (p, fs, on_seam)) in &corners {
        let Some(&changed) = fs.iter().find(|f| new.contains_key(f)) else {
            continue;
        };
        let start = carry(changed, *p);
        let mut list: Vec<&Surface> = fs.iter().map(|&f| surf(f)).collect();
        // on a seam the corner keeps the seam's place round the axis: the plane through it
        // across the surface's turning direction holds it there
        let held;
        if *on_seam {
            let s = surf(changed);
            let (u, v) = s.inverse(start, None);
            let h = 1e-6;
            let su = s.point(u + h, v) - s.point(u - h, v);
            if su.length() > 1e-12 {
                held = Surface::Plane(Frame::new(start, su, unit(s.normal(u, v))));
                list.push(&held);
            }
        }
        let at = meet_surfaces(&list, start, scale).ok_or(DirectError::Corner)?;
        moved.insert(*k, at);
    }
    let place = |p: Vec3| moved.get(&key(p)).copied().unwrap_or(p);
    let tol = 1e-5 * scale;
    let mut edges: HashMap<*const Edge, Arc<Edge>> = HashMap::new();
    for (ptr, (e, fs)) in &users {
        if !fs.iter().any(|f| new.contains_key(f)) {
            continue;
        }
        let (s, t) = (place(e.start), place(e.end));
        let (ta, tb) = e.range();
        let old_dir = e.curve.tangent(ta) * if tb >= ta { 1.0 } else { -1.0 };
        let curve = if fs.len() == 2 && fs[0] == fs[1] {
            // a seam: carried with the surface's parameters
            let pts: Vec<Vec3> = (0..=16)
                .map(|k| carry(fs[0], e.curve.point(ta + (tb - ta) * k as f64 / 16.0)))
                .collect();
            match &e.curve {
                Curve::Line { .. } => Curve::Line { o: s, dir: t - s },
                Curve::Circle { .. } => {
                    circle_through(pts[0], pts[5], pts[11]).ok_or(DirectError::Curved)?
                }
                _ => Curve::Polyline(Arc::new(pts)),
            }
        } else if fs.len() == 2 {
            meeting_curve(
                &part.faces[fs[0]],
                surf(fs[0]),
                &part.faces[fs[1]],
                surf(fs[1]),
                e,
                &place,
                reach,
                tol,
            )
            .ok_or(DirectError::Curved)?
        } else {
            return Err(DirectError::Unsupported("an edge is not between two faces"));
        };
        // the new edge runs the way the old one did
        let closed = (e.end - e.start).length() < 1e-9 * scale;
        let same = match (&curve, curve.period()) {
            (Curve::Line { o, .. }, _) if (*o - s).length() < 1e-12 && !closed => true,
            (Curve::Polyline(_), _) => true,
            _ => {
                let t0 = curve.inverse(s);
                curve.tangent(t0).dot(old_dir) > 0.0
            }
        };
        edges.insert(*ptr, Arc::new(Edge::new(curve, s, t, same)));
    }
    let mut out = part.clone();
    for (fi, f) in out.faces.iter_mut().enumerate() {
        if let Some(s) = new.get(&fi) {
            f.surface = s.clone();
        }
        for ce in f.loops.iter_mut().flat_map(|l| &mut l.coedges) {
            if let Some(e) = edges.get(&Arc::as_ptr(&ce.edge)) {
                ce.edge = e.clone();
            }
        }
    }
    valid(part, out)
}

/// The circle through three points.
fn circle_through(a: Vec3, b: Vec3, c: Vec3) -> Option<Curve> {
    let (ab, ac) = (b - a, c - a);
    let n = ab.cross(ac);
    let l2 = n.dot(n);
    if l2 < 1e-24 {
        return None;
    }
    let centre = a + (n.cross(ab) * ac.dot(ac) + ac.cross(n) * ab.dot(ab)) * (0.5 / l2);
    let radius = (a - centre).length();
    Some(Curve::Circle {
        frame: Frame::new(centre, n, a - centre),
        radius,
    })
}

/// The curve in which the two faces' new surfaces meet near where edge `e` ran (its ends now
/// at `place` of the old ones).
#[allow(clippy::too_many_arguments)]
fn meeting_curve(
    fa: &Face,
    sa: &Surface,
    fb: &Face,
    sb: &Surface,
    e: &Edge,
    place: &dyn Fn(Vec3) -> Vec3,
    reach: f64,
    tol: f64,
) -> Option<Curve> {
    let (ta, tb) = e.range();
    let target = place(e.curve.point(0.5 * (ta + tb)));
    // each face's range on its new surface, widened by what the edit may move
    let widen = |f: &Face, s: &Surface| {
        let probe = Face {
            surface: s.clone(),
            same_sense: f.same_sense,
            loops: f.loops.clone(),
        };
        let r = crate::ssi::face_range(&probe);
        let pad = |lo: f64, hi: f64, per: Option<f64>| {
            let span = hi - lo;
            match per {
                Some(p) if span >= p - 1e-6 => (lo, hi),
                Some(p) => {
                    let w = (0.25 * span + 0.3).min(0.5 * (p - span));
                    (lo - w, hi + w)
                }
                None => {
                    let w = 0.25 * span + 3.0 * reach + 10.0 * tol;
                    (lo - w, hi + w)
                }
            }
        };
        let (u0, u1) = pad(r[0], r[1], s.period_u());
        let (v0, v1) = pad(r[2], r[3], s.period_v());
        [u0, u1, v0, v1]
    };
    let (ra, rb) = (widen(fa, sa), widen(fb, sb));
    let curves = crate::ssi::intersect(
        crate::ssi::Patch {
            surface: sa,
            range: ra,
        },
        crate::ssi::Patch {
            surface: sb,
            range: rb,
        },
        tol,
        24,
    );
    curves
        .into_iter()
        .map(|c| {
            let d = c
                .points
                .iter()
                .map(|p| (*p - target).length())
                .fold(f64::MAX, f64::min);
            (d, c)
        })
        .filter(|(d, _)| d.is_finite())
        .min_by(|a, b| a.0.total_cmp(&b.0))
        .map(|(_, c)| c.curve)
}

/// The faces `faces` moved by `shift`: planar faces by its part along their normals, holes
/// and bosses (cylinders) as they are, across their axes.
pub fn move_faces(part: &Part, faces: &[usize], shift: Vec3) -> Result<Part, DirectError> {
    let mut planes = HashMap::new();
    let mut out = part.clone();
    let mut done: Vec<usize> = Vec::new();
    for &fi in faces {
        let f = part.faces.get(fi).ok_or(DirectError::NoFace)?;
        if let Some(p) = plane_of(f) {
            planes.insert(
                fi,
                Plane {
                    n: p.n,
                    d: p.d + p.n.dot(shift),
                },
            );
        } else if !done.contains(&fi) {
            // (the same indices: a cylinder edit keeps the faces where they are)
            let hole = cylinder_faces(&out, fi)
                .and_then(|(group, ..)| recyl(&out, fi, 0.0, shift).ok().map(|p| (group, p)));
            match hole {
                Some((group, p)) => {
                    out = p;
                    done.extend(group);
                }
                None => {
                    let s =
                        shifted(&out.faces[fi].surface, shift).ok_or(DirectError::Unsupported(
                            "only planar faces, cylinders, cones, spheres and tori can be moved",
                        ))?;
                    out = resurface(&out, &HashMap::from([(fi, s)]), shift.length())?;
                    done.push(fi);
                }
            }
        }
    }
    if planes.is_empty() {
        return Ok(out);
    }
    replan(&out, &planes, &HashSet::new()).or_else(|e| match faces[..] {
        [one] => run_on(&out, one, planes[&one].n.dot(shift), e),
        _ => Err(e),
    })
}

/// The planar faces `faces` tilted by `angle` degrees about the lines where they cross the
/// neutral plane (through `neutral`, across the pull direction `pull`): a positive angle
/// turns them to face along the pull, so the solid narrows that way, as a mould releases.
pub fn draft_faces(
    part: &Part,
    faces: &[usize],
    neutral: Vec3,
    pull: Vec3,
    angle: f64,
) -> Result<Part, DirectError> {
    let d = unit(pull);
    if pull.length() < 1e-12 || !angle.is_finite() || angle.abs() >= 89.0 {
        return Err(DirectError::Unsupported(
            "the pull direction or the angle is out of range",
        ));
    }
    let mut planes = HashMap::new();
    for &fi in faces {
        let f = part.faces.get(fi).ok_or(DirectError::NoFace)?;
        let p = plane_of(f).ok_or(DirectError::Unsupported("only planar faces can be drafted"))?;
        let hinge = p.n.cross(d);
        if hinge.length() < 1e-6 {
            return Err(DirectError::Unsupported(
                "a face across the pull direction cannot be drafted",
            ));
        }
        // a point on the face's plane and on the neutral plane
        let q = p.n * p.d;
        let nd = p.n.dot(d);
        let b = (d.dot(neutral) - d.dot(q)) / (1.0 - nd * nd);
        let on = q + p.n * (-b * nd) + d * b;
        let n = unit(rotate_dir(p.n, unit(hinge), angle.to_radians()));
        planes.insert(fi, Plane { n, d: n.dot(on) });
    }
    replan(part, &planes, &HashSet::new())
}

/// `part` without the feature face `face` belongs to (see the module's description).
pub fn delete_face(part: &Part, face: usize) -> Result<Part, DirectError> {
    if face >= part.faces.len() {
        return Err(DirectError::NoFace);
    }
    // the faces using each edge, and whether as part of an inner outline
    let mut users: HashMap<*const Edge, Vec<(usize, bool)>> = HashMap::new();
    for (fi, f) in part.faces.iter().enumerate() {
        for (li, l) in f.loops.iter().enumerate() {
            for ce in &l.coedges {
                users
                    .entry(Arc::as_ptr(&ce.edge))
                    .or_default()
                    .push((fi, li > 0));
            }
        }
    }
    // from the picked face over shared edges, never into a face through an inner outline
    let mut feature = vec![face];
    let mut k = 0;
    while k < feature.len() {
        for ce in part.faces[feature[k]].loops.iter().flat_map(|l| &l.coedges) {
            for &(o, inner) in &users[&Arc::as_ptr(&ce.edge)] {
                if !inner && !feature.contains(&o) {
                    feature.push(o);
                }
            }
        }
        k += 1;
    }
    if feature.len() < part.faces.len() {
        let gone: HashSet<usize> = feature.into_iter().collect();
        let lost: HashSet<*const Edge> = gone
            .iter()
            .flat_map(|&g| part.faces[g].loops.iter().flat_map(|l| &l.coedges))
            .map(|c| Arc::as_ptr(&c.edge))
            .collect();
        let faces: Vec<Face> = part
            .faces
            .iter()
            .enumerate()
            .filter(|(i, _)| !gone.contains(i))
            .map(|(_, f)| Face {
                loops: f
                    .loops
                    .iter()
                    .filter(|l| {
                        !l.coedges
                            .iter()
                            .all(|c| lost.contains(&Arc::as_ptr(&c.edge)))
                    })
                    .cloned()
                    .collect(),
                ..f.clone()
            })
            .collect();
        let out = Part {
            name: part.name.clone(),
            faces,
            color: part.color,
            ..Default::default()
        };
        // (a face of a round that only looks like a feature, its far side an extra outline
        // of its neighbour, leaves the solid open: then it is a round after all)
        if let Ok(p) = valid(part, out) {
            return Ok(p);
        }
    }
    // no feature of its own: a chamfer or round, its neighbours carried on to meet (planes by
    // their planes, other surfaces along their own surfaces)
    replan(part, &HashMap::new(), &HashSet::from([face]))
        .or_else(|e| delete_strip(part, face).map_err(|_| e))
        .or_else(|e| {
            // a blend joined to others without a crease (a round running into a corner ball):
            // all of it goes
            let chain = blend_chain(part, face);
            if matches!(part.faces[face].surface, Surface::Plane(_)) && chain.len() == 1 {
                return Err(e);
            }
            delete_blend(part, &chain).map_err(|_| e)
        })
}

/// The rounds joined to `face` without a crease: faces that are not planes, reached from it
/// over edges along which the two faces are smooth (a box's rounded corner:
/// its ball and the three rounds that meet it).
pub fn blend_chain(part: &Part, face: usize) -> Vec<usize> {
    let size = part.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
    let mut users: HashMap<*const Edge, Vec<usize>> = HashMap::new();
    for (fi, f) in part.faces.iter().enumerate() {
        for ce in f.loops.iter().flat_map(|l| &l.coedges) {
            users.entry(Arc::as_ptr(&ce.edge)).or_default().push(fi);
        }
    }
    let flat = |f: usize| matches!(part.faces[f].surface, Surface::Plane(_));
    let normal = |f: usize, p: Vec3| {
        let fc = &part.faces[f];
        let (u, v) = fc.surface.inverse(p, None);
        fc.surface.normal(u, v) * if fc.same_sense { 1.0 } else { -1.0 }
    };
    let mut chain = vec![face];
    let mut k = 0;
    while k < chain.len() {
        let f = chain[k];
        for ce in part.faces[f].loops.iter().flat_map(|l| &l.coedges) {
            let e = &ce.edge;
            let (ta, tb) = e.range();
            let mid = e.curve.point(0.5 * (ta + tb));
            if (mid - e.start).length() < 1e-9 * size && (e.end - e.start).length() < 1e-9 * size {
                continue;
            }
            for &o in &users[&Arc::as_ptr(e)] {
                if o == f || chain.contains(&o) || flat(o) {
                    continue;
                }
                // smooth along the edge: the two faces' normals within 10° at its middle (a
                // corner ball meets its rounds only nearly tangent)
                if normal(f, mid).dot(normal(o, mid)) > 10f64.to_radians().cos() {
                    chain.push(o);
                }
            }
        }
        k += 1;
    }
    chain.sort_unstable();
    chain
}

/// The material side of a face's surface as a solid big enough round `centre` (radius
/// `reach`): for a plane the half space behind it, for a cylinder or sphere the solid it
/// bounds; with whether the material is inside that solid (outside: a hole's wall).
fn side_solid(f: &Face, centre: Vec3, reach: f64) -> Option<(Part, bool)> {
    use crate::primitives::{box_part, cylinder_part_in, sphere_part};
    let sign = if f.same_sense { 1.0 } else { -1.0 };
    match &f.surface {
        Surface::Plane(fr) => {
            let out = unit(fr.z) * sign;
            let on = centre - out * (centre - fr.o).dot(out);
            // a cube of side 2·reach, its top on the plane, under it
            let frame = Frame::new(on - out * (2.0 * reach), out, fr.x);
            let o = frame.o - frame.x * reach - frame.y * reach;
            let place = Frame { o, ..frame };
            let cube = box_part(2.0 * reach, 2.0 * reach, 2.0 * reach);
            Some((
                cube.transformed(&Xform::from_frames(&Frame::world(), &place)),
                true,
            ))
        }
        Surface::Cylinder { frame, radius } => {
            let z = unit(frame.z);
            let along = (centre - frame.o).dot(z);
            let base = Frame::new(frame.o + z * (along - reach), z, frame.x);
            Some((cylinder_part_in(base, *radius, 2.0 * reach), sign > 0.0))
        }
        Surface::Sphere { frame, radius } => Some((
            sphere_part(*radius).transformed(&Xform::translation(frame.o)),
            sign > 0.0,
        )),
        _ => None,
    }
}

/// Which side of a face's surface `p` lies: below zero on the material side.
fn side_of(f: &Face, p: Vec3) -> Option<f64> {
    let sign = if f.same_sense { 1.0 } else { -1.0 };
    match &f.surface {
        Surface::Plane(fr) => Some((p - fr.o).dot(unit(fr.z)) * sign),
        Surface::Cylinder { frame, radius } => {
            let z = unit(frame.z);
            let d = p - frame.o;
            Some(((d - z * d.dot(z)).length() - radius) * sign)
        }
        Surface::Sphere { frame, radius } => Some(((p - frame.o).length() - radius) * sign),
        _ => None,
    }
}

/// The faces `gone` (a blend: rounds, chamfers, corner balls) taken away and the gap closed by
/// the faces round them carried on along their own surfaces. The gap's filling is found as a
/// solid: the box round the faces taken away, cut down to the material side of each face
/// beside them, added to the part (a convex blend: it lies inside the faces it runs between)
/// or, cut down to the other side of those faces (and still the material side of the faces
/// across its ends), taken from it (a concave one). The result must lie on the
/// surfaces of the faces kept; a box too tight leaves faces on its own sides, and is grown.
/// (A reduced take on cadrs's defeaturing, `cadrs_kernel/src/native/defeature.rs`, MIT or
/// Apache-2.0, which traces the gap's cell on the neighbours' intersection curves instead.)
pub fn delete_blend(part: &Part, gone: &[usize]) -> Result<Part, DirectError> {
    use crate::boolean::boolean;
    use nurbix_mesh::csg::BoolOp;
    if gone.is_empty() || gone.iter().any(|&g| g >= part.faces.len()) {
        return Err(DirectError::NoFace);
    }
    let size = part.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
    let gone_set: HashSet<usize> = gone.iter().copied().collect();
    // the faces beside the blend
    let mut users: HashMap<*const Edge, Vec<usize>> = HashMap::new();
    for (fi, f) in part.faces.iter().enumerate() {
        for ce in f.loops.iter().flat_map(|l| &l.coedges) {
            users.entry(Arc::as_ptr(&ce.edge)).or_default().push(fi);
        }
    }
    // and which of them carry it (meet it smoothly: the faces a round runs between) rather
    // than cut across its ends
    let normal = |f: &Face, p: Vec3| {
        let (u, v) = f.surface.inverse(p, None);
        f.surface.normal(u, v) * if f.same_sense { 1.0 } else { -1.0 }
    };
    let mut beside: Vec<usize> = Vec::new();
    let mut carries: HashSet<usize> = HashSet::new();
    for &g in gone {
        for ce in part.faces[g].loops.iter().flat_map(|l| &l.coedges) {
            let e = &ce.edge;
            let (ta, tb) = e.range();
            let mid = e.curve.point(0.5 * (ta + tb));
            for &o in &users[&Arc::as_ptr(e)] {
                if gone_set.contains(&o) {
                    continue;
                }
                if !beside.contains(&o) {
                    beside.push(o);
                }
                let smooth = normal(&part.faces[g], mid).dot(normal(&part.faces[o], mid))
                    > 10f64.to_radians().cos();
                if smooth {
                    carries.insert(o);
                }
            }
        }
    }
    if beside.is_empty() || carries.is_empty() {
        return Err(DirectError::Invalid);
    }
    // points of the blend, its box, and on which sides of its neighbours it lies
    let p = TessParams::for_part(part);
    let mut pts: Vec<Vec3> = Vec::new();
    for &g in gone {
        let m = crate::tess::tessellate_face(&part.faces[g], &p).ok_or(DirectError::Invalid)?;
        // the triangles' middles put on the surface (a chord's sag would take one near a
        // smooth edge across the face it runs along)
        let surface = &part.faces[g].surface;
        for t in 0..m.triangles.len() {
            let [a, b, c] = m.triangle_vertices(t);
            let (u, v) = surface.inverse((a + b + c) * (1.0 / 3.0), None);
            pts.push(surface.point(u, v));
        }
        pts.extend_from_slice(&m.vertices);
    }
    let (mut inside, mut outside) = (false, false);
    for &o in beside.iter().filter(|o| carries.contains(o)) {
        let f = &part.faces[o];
        for q in &pts {
            let d = side_of(f, *q).ok_or(DirectError::Unsupported(
                "a face beside the blend is not a plane, cylinder or sphere",
            ))?;
            inside |= d < -1e-6 * size;
            outside |= d > 1e-6 * size;
        }
    }
    let convex = match (inside, outside) {
        (true, false) => true,
        (false, true) => false,
        _ => {
            return Err(DirectError::Unsupported(
                "the blend is neither convex nor concave",
            ))
        }
    };
    let (mut lo, mut hi) = (pts[0], pts[0]);
    for q in &pts {
        lo = Vec3::new(lo.x.min(q.x), lo.y.min(q.y), lo.z.min(q.z));
        hi = Vec3::new(hi.x.max(q.x), hi.y.max(q.y), hi.z.max(q.z));
    }
    let extent = (hi - lo).length().max(1e-9 * size);
    let centre = (lo + hi) * 0.5;
    let kept: Vec<&Surface> = part
        .faces
        .iter()
        .enumerate()
        .filter(|(i, _)| !gone_set.contains(i))
        .map(|(_, f)| &f.surface)
        .collect();
    let mut last = DirectError::Invalid;
    for grow in [0.02, 0.2, 0.5, 1.0] {
        let g = extent * grow;
        let (a, b) = (lo - Vec3::new(g, g, g), hi + Vec3::new(g, g, g));
        let d = b - a;
        let mut fill =
            crate::primitives::box_part(d.x, d.y, d.z).transformed(&Xform::translation(a));
        let reach = 2.0 * (extent + g) + 1e-6 * size;
        let mut ok = true;
        for &o in &beside {
            let Some((solid, material_inside)) = side_solid(&part.faces[o], centre, reach) else {
                return Err(DirectError::Unsupported(
                    "a face beside the blend is not a plane, cylinder or sphere",
                ));
            };
            // keep the material side of a face carrying a convex blend, the other side of one
            // carrying a concave blend; of a face across the blend's end, the material side
            let keep_material = convex || !carries.contains(&o);
            let op = if material_inside == keep_material {
                BoolOp::Intersect
            } else {
                BoolOp::Subtract
            };
            match boolean(&fill, &solid, op) {
                Ok(f) if !f.faces.is_empty() => fill = f,
                _ => {
                    ok = false;
                    break;
                }
            }
        }
        if !ok {
            continue;
        }
        let op = if convex {
            BoolOp::Union
        } else {
            BoolOp::Subtract
        };
        let Ok(out) = boolean(part, &fill, op) else {
            continue;
        };
        let out = crate::unify::unify(&out);
        // every face on a surface of a face kept, none of the blend's left
        let on_kept = out.faces.iter().all(|f| {
            kept.iter()
                .any(|s| crate::naming::same_surface(&f.surface, s, size))
        });
        if !on_kept {
            last = DirectError::Unsupported("the gap does not close on the faces round it");
            continue;
        }
        match valid(part, out) {
            Ok(p) => return Ok(p),
            Err(e) => last = e,
        }
    }
    Err(last)
}

/// The face `face` between two others taken away, those two carried on along their own
/// surfaces to where they meet: a strip (four edges: two sides along its neighbours, two ends
/// on faces across it, whose corners close up) or a ring (two closed edges).
fn delete_strip(part: &Part, face: usize) -> Result<Part, DirectError> {
    let f = &part.faces[face];
    let (lo, hi) = part.bounds().unwrap_or((Vec3::ZERO, Vec3::ZERO));
    let scale = (hi - lo).length().max(1e-9);
    let key = |p: Vec3| -> Key {
        let q = 1e-7 * scale;
        [
            (p.x / q).round() as i64,
            (p.y / q).round() as i64,
            (p.z / q).round() as i64,
        ]
    };
    // the other face along each edge of the face
    let other = |e: &Arc<Edge>| {
        part.faces.iter().enumerate().find_map(|(fi, g)| {
            (fi != face
                && g.loops
                    .iter()
                    .flat_map(|l| &l.coedges)
                    .any(|c| Arc::ptr_eq(&c.edge, e)))
            .then_some(fi)
        })
    };
    let tol = 1e-5 * scale;
    // the strip's width: how far the new edge may lie from the old ones
    let reach = {
        let pts: Vec<Vec3> = f
            .loops
            .iter()
            .flat_map(|l| l.polyline(1e-2 * scale))
            .collect();
        let (a, b) = pts.iter().fold(
            (
                Vec3::new(f64::MAX, f64::MAX, f64::MAX),
                Vec3::new(f64::MIN, f64::MIN, f64::MIN),
            ),
            |(a, b), p| {
                (
                    Vec3::new(a.x.min(p.x), a.y.min(p.y), a.z.min(p.z)),
                    Vec3::new(b.x.max(p.x), b.y.max(p.y), b.z.max(p.z)),
                )
            },
        );
        (b - a).length()
    };
    let same_way = |curve: &Curve, s: Vec3, old: &Edge| {
        let (ta, tb) = old.range();
        let old_dir = old.curve.tangent(ta) * if tb >= ta { 1.0 } else { -1.0 };
        match curve {
            Curve::Polyline(_) => true,
            _ => curve.tangent(curve.inverse(s)).dot(old_dir) > 0.0,
        }
    };
    let ident = |p: Vec3| p;
    let mut out = part.clone();
    // the new shared edge in place of the two sides `ea` (of face `a`) and `eb` (of `b`),
    // its ends at `place` of theirs
    let mut joined: HashMap<*const Edge, (Arc<Edge>, bool)> = HashMap::new();
    let mut moved: HashMap<Key, Vec3> = HashMap::new();
    let mut gone_edges: HashSet<*const Edge> = HashSet::new();
    // the face's edges but its seams (an edge it meets itself along)
    let all: Vec<&CoEdge> = f.loops.iter().flat_map(|l| &l.coedges).collect();
    let rims: Vec<&Arc<Edge>> = all
        .iter()
        .filter(|c| all.iter().filter(|d| Arc::ptr_eq(&d.edge, &c.edge)).count() == 1)
        .map(|c| &c.edge)
        .collect();
    let closed = |e: &Edge| (e.end - e.start).length() < 1e-9 * scale;
    let seams: Vec<*const Edge> = all
        .iter()
        .filter(|c| !rims.iter().any(|r| Arc::ptr_eq(r, &c.edge)))
        .map(|c| Arc::as_ptr(&c.edge))
        .collect();
    let ring = rims.len() == 2 && rims.iter().all(|e| closed(e));
    match f.loops.as_slice() {
        _ if ring => {
            let (ea, eb) = (rims[0], rims[1]);
            for s in &seams {
                gone_edges.insert(*s);
            }
            let (a, b) = (
                other(ea).ok_or(DirectError::NoFace)?,
                other(eb).ok_or(DirectError::NoFace)?,
            );
            let (fa, fb) = (&part.faces[a], &part.faces[b]);
            let curve = meeting_curve(fa, &fa.surface, fb, &fb.surface, ea, &ident, reach, tol)
                .ok_or(DirectError::Curved)?;
            // the new edge's corner where another edge (a seam) met one of the old ones
            let touched = |p: Vec3| {
                part.faces
                    .iter()
                    .enumerate()
                    .filter(|(gi, _)| *gi != face)
                    .flat_map(|(_, g)| g.loops.iter().flat_map(|l| &l.coedges))
                    .any(|c| {
                        !Arc::ptr_eq(&c.edge, ea)
                            && !Arc::ptr_eq(&c.edge, eb)
                            && (key(c.edge.start) == key(p) || key(c.edge.end) == key(p))
                    })
            };
            let from = if touched(eb.start) {
                eb.start
            } else {
                ea.start
            };
            let start = curve.point(curve.inverse(from));
            for old in [ea, eb] {
                moved.insert(key(old.start), start);
            }
            let e = Arc::new(Edge::new(curve.clone(), start, start, true));
            for old in [ea, eb] {
                // each face keeps going round the way it went
                let fwd = same_way(&curve, start, old);
                joined.insert(Arc::as_ptr(old), (e.clone(), fwd));
            }
        }
        [l] if l.coedges.len() == 4 => {
            let ce = &l.coedges;
            let mut done = None;
            // which opposite pair are the sides: try both
            for i in 0..2 {
                let side = |k: usize| &ce[(i + k) % 4];
                let (sa, sc, sb, sd) = (side(0), side(1), side(2), side(3));
                let ids: Option<Vec<usize>> =
                    [sa, sc, sb, sd].iter().map(|c| other(&c.edge)).collect();
                let Some(ids) = ids else { continue };
                let (a, c, b, d) = (ids[0], ids[1], ids[2], ids[3]);
                if a == b {
                    continue;
                }
                let start_of = |c: &CoEdge| if c.forward { c.edge.start } else { c.edge.end };
                // the corners: v0 → v1 along the A side, v1 → v2 across C, ...
                let v = [start_of(sa), start_of(sc), start_of(sb), start_of(sd)];
                let (fa, fb) = (&part.faces[a], &part.faces[b]);
                let ss = |i: usize| &part.faces[i].surface;
                let mid = |p: Vec3, q: Vec3| (p + q) * 0.5;
                let (Some(pc), Some(pd)) = (
                    meet_surfaces(&[ss(a), ss(b), ss(c)], mid(v[1], v[2]), scale),
                    meet_surfaces(&[ss(a), ss(b), ss(d)], mid(v[3], v[0]), scale),
                ) else {
                    continue;
                };
                let Some(curve) = meeting_curve(
                    fa,
                    &fa.surface,
                    fb,
                    &fb.surface,
                    &sa.edge,
                    &ident,
                    reach,
                    tol,
                ) else {
                    continue;
                };
                done = Some((
                    sa.edge.clone(),
                    sb.edge.clone(),
                    [sc.edge.clone(), sd.edge.clone()],
                    v,
                    pc,
                    pd,
                    curve,
                ));
                break;
            }
            let (ea, eb, ends, v, pc, pd, curve) = done.ok_or(DirectError::Corner)?;
            let place = |p: Vec3| {
                let k = key(p);
                if k == key(v[1]) || k == key(v[2]) {
                    pc
                } else if k == key(v[3]) || k == key(v[0]) {
                    pd
                } else {
                    p
                }
            };
            let (s, t) = (place(ea.start), place(ea.end));
            let fwd = same_way(&curve, s, &ea);
            let e = Arc::new(Edge::new(curve, s, t, fwd));
            joined.insert(Arc::as_ptr(&ea), (e.clone(), true));
            // the other side ran between the same corners: along the new edge or against it
            let keeps = key(place(eb.start)) == key(s);
            joined.insert(Arc::as_ptr(&eb), (e, keeps));
            for end in &ends {
                gone_edges.insert(Arc::as_ptr(end));
            }
            for p in v {
                moved.insert(key(p), place(p));
            }
        }
        _ => {
            return Err(DirectError::Unsupported(
                "only a face with two sides and two ends, or a ring, can be taken away so",
            ))
        }
    }
    // the edges ending at a closed-up corner reach the new corner
    let mut redone: HashMap<*const Edge, Arc<Edge>> = HashMap::new();
    for g in &out.faces {
        for c in g.loops.iter().flat_map(|l| &l.coedges) {
            let e = &c.edge;
            let ptr = Arc::as_ptr(e);
            if joined.contains_key(&ptr) || gone_edges.contains(&ptr) || redone.contains_key(&ptr) {
                continue;
            }
            let (s, t) = (
                moved.get(&key(e.start)).copied(),
                moved.get(&key(e.end)).copied(),
            );
            if s.is_none() && t.is_none() {
                continue;
            }
            let (s, t) = (s.unwrap_or(e.start), t.unwrap_or(e.end));
            let (ta, tb) = e.range();
            let fwd = match e.curve {
                Curve::Polyline(_) => tb >= ta,
                _ => same_way(&e.curve, s, e),
            };
            redone.insert(ptr, Arc::new(Edge::new(e.curve.clone(), s, t, fwd)));
        }
    }
    let mut faces = Vec::new();
    for (fi, g) in out.faces.iter_mut().enumerate() {
        if fi == face {
            continue;
        }
        let mut g = g.clone();
        for l in &mut g.loops {
            l.coedges
                .retain(|c| !gone_edges.contains(&Arc::as_ptr(&c.edge)));
            for c in &mut l.coedges {
                let ptr = Arc::as_ptr(&c.edge);
                if let Some((e, keeps)) = joined.get(&ptr) {
                    c.forward = if *keeps { c.forward } else { !c.forward };
                    c.edge = e.clone();
                } else if let Some(e) = redone.get(&ptr) {
                    c.edge = e.clone();
                }
            }
        }
        faces.push(g);
    }
    out.faces = faces;
    out.face_colors.clear();
    out.names.clear();
    valid(part, out)
}

/// What [`move_faces`] and the others take as a transform's shift, for callers that have one.
pub fn shift_of(x: &Xform) -> Vec3 {
    x.t
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::boolean::boolean;
    use crate::fillet_edge;
    use crate::primitives::{box_part, cylinder_part, cylinder_part_in};
    use nurbix_mesh::csg::BoolOp;
    use std::f64::consts::PI;

    fn volume(p: &Part) -> f64 {
        let (mut m, rep) = tessellate_part(p, &TessParams::for_part(p));
        assert_eq!(rep.failed_faces, 0);
        let v = m.signed_volume();
        m.weld(1e-7);
        assert!(m.is_watertight());
        v
    }

    fn face_with(p: &Part, n: Vec3, at: f64) -> usize {
        p.faces
            .iter()
            .position(|f| {
                plane_of(f).is_some_and(|pl| (pl.n - n).length() < 1e-9 && (pl.d - at).abs() < 1e-9)
            })
            .unwrap()
    }

    /// The volume from a fine tessellation (curved faces' chords cost a part in a few hundred
    /// at the usual one), checking the solid closes.
    /// Its volume by its surfaces, not by triangles.
    fn exact_volume(p: &Part) -> f64 {
        let (mesh, tags, _) = crate::tess::tessellate_part_tagged(p, &TessParams::for_part(p));
        crate::mass_props(p, &mesh, &tags).volume
    }

    fn fine_volume(p: &Part) -> f64 {
        let mut prm = TessParams::for_part(p);
        prm.deflection *= 0.05;
        let (mut m, rep) = tessellate_part(p, &prm);
        assert_eq!(rep.failed_faces, 0);
        let v = m.signed_volume();
        m.weld(1e-7);
        assert!(m.is_watertight());
        v
    }

    fn kind_face(p: &Part, pick: impl Fn(&Surface) -> bool) -> usize {
        p.faces.iter().position(|f| pick(&f.surface)).unwrap()
    }

    #[test]
    fn a_slanted_hole_through_a_plate_is_resized_with_its_elliptic_rims() {
        // a 40 × 40 × 10 plate, a hole of radius 4 through it at 30 degrees to its normal
        let plate = box_part(40.0, 40.0, 10.0);
        let t = 30f64.to_radians();
        let axis = Vec3::new(t.sin(), 0.0, t.cos());
        let frame = Frame::new(
            Vec3::new(20.0, 20.0, 5.0) - axis * 20.0,
            axis,
            Vec3::new(0.0, 1.0, 0.0),
        );
        let drill = crate::primitives::cylinder_part_in(frame, 4.0, 40.0);
        let holed = boolean(&plate, &drill, BoolOp::Subtract).unwrap();
        let v0 = fine_volume(&holed);
        let wall = kind_face(&holed, |s| matches!(s, Surface::Cylinder { .. }));
        // 1 towards the axis: radius 3
        let small = offset_face(&holed, wall, 1.0).expect("offset");
        let v1 = fine_volume(&small);
        let want = PI * (16.0 - 9.0) * 10.0 / t.cos();
        assert!(
            ((v1 - v0) - want).abs() < 1e-3 * want,
            "{} vs {want}",
            v1 - v0
        );
        // and moved 3 along x
        let moved = move_faces(&holed, &[wall], Vec3::new(3.0, 0.0, 0.0)).expect("move");
        assert!((fine_volume(&moved) - v0).abs() < 1e-3 * v0);
    }

    #[test]
    fn a_dome_a_ring_and_a_cone_are_offset_by_their_surfaces() {
        // a half ball of radius 10 on its flat face
        let ball = crate::primitives::sphere_part(10.0);
        let below = box_part(40.0, 40.0, 20.0)
            .transformed(&Xform::translation(Vec3::new(-20.0, -20.0, -20.0)));
        let dome = boolean(&ball, &below, BoolOp::Subtract).unwrap();
        let cap = kind_face(&dome, |s| matches!(s, Surface::Sphere { .. }));
        let bigger = offset_face(&dome, cap, 1.0).expect("dome");
        let want = 2.0 / 3.0 * PI * (11f64.powi(3) - 1000.0);
        let (vb, vd) = (fine_volume(&bigger), fine_volume(&dome));
        assert!(
            ((vb - vd) - want).abs() < 1e-3 * want,
            "{vb} {vd} {want} faces {}",
            bigger.faces.len()
        );
        // a ring: its tube thicker by 0.5
        let ring = crate::primitives::torus_part(10.0, 2.0);
        let tube = kind_face(&ring, |s| matches!(s, Surface::Torus { .. }));
        let fat = offset_face(&ring, tube, 0.5).expect("ring");
        let want = 2.0 * PI * PI * 10.0 * (2.5f64.powi(2) - 4.0);
        assert!(((fine_volume(&fat) - fine_volume(&ring)) - want).abs() < 1e-3 * want);
        // a cone (radius 5, height 10): its side out by 0.5, the base disc growing to meet it
        let cone = crate::primitives::cone_part(5.0, 10.0);
        let side = kind_face(&cone, |s| matches!(s, Surface::Cone { .. }));
        let out = offset_face(&cone, side, 0.5).expect("cone");
        assert!(fine_volume(&out) > fine_volume(&cone) + 10.0);
    }

    #[test]
    fn a_round_or_bevel_on_a_cylinder_is_taken_away_and_the_cylinder_comes_back() {
        let cyl = cylinder_part(10.0, 20.0);
        let full = fine_volume(&cyl);
        let top = cyl
            .edges()
            .iter()
            .position(|e| matches!(e.curve, Curve::Circle { .. }) && e.start.z > 19.0)
            .unwrap();
        for chamfer in [false, true] {
            let rounded = fillet_edge(&cyl, top, 2.0, chamfer).expect("rounded");
            let ring = kind_face(&rounded, |s| {
                matches!(s, Surface::Torus { .. } | Surface::Cone { .. })
            });
            let back = delete_face(&rounded, ring).expect("taken away");
            assert_eq!(back.faces.len(), 3, "{chamfer}");
            assert!((fine_volume(&back) - full).abs() < 1e-3 * full, "{chamfer}");
        }
    }

    #[test]
    fn a_round_between_a_flat_and_a_cylinder_is_taken_away() {
        // a half cylinder (r 10, 20 long along z) lying on its flat face, the edge where the
        // flat meets the round filleted
        let cyl = cylinder_part(10.0, 20.0);
        let cut = box_part(40.0, 40.0, 40.0)
            .transformed(&Xform::translation(Vec3::new(-20.0, -40.0, -10.0)));
        let half = boolean(&cyl, &cut, BoolOp::Subtract).unwrap();
        let full = fine_volume(&half);
        let edge = half
            .edges()
            .iter()
            .position(|e| matches!(e.curve, Curve::Line { .. }) && e.start.x > 9.0)
            .unwrap();
        let rounded = fillet_edge(&half, edge, 2.0, false).expect("filleted");
        assert!(fine_volume(&rounded) < full - 0.5);
        let strip = rounded.faces.len() - 1;
        let strip = (0..rounded.faces.len())
            .find(|&i| {
                matches!(rounded.faces[i].surface, Surface::Cylinder { radius, .. } if (radius - 2.0).abs() < 1e-9)
            })
            .unwrap_or(strip);
        let back = delete_face(&rounded, strip).expect("taken away");
        assert_eq!(back.faces.len(), half.faces.len());
        assert!((fine_volume(&back) - full).abs() < 1e-3 * full);
    }

    #[test]
    fn a_flat_face_beside_round_walls_moves_with_them() {
        let z = Vec3::new(0.0, 0.0, 1.0);
        let pi = std::f64::consts::PI;
        // the end of a shaft, out and in
        let cyl = cylinder_part(10.0, 20.0);
        let top = face_with(&cyl, z, 20.0);
        for d in [5.0, -7.5] {
            let out = offset_face(&cyl, top, d).expect("moved");
            assert_eq!(out.faces.len(), 3, "{d}");
            let full = exact_volume(&out);
            assert!(
                (full / (pi * 100.0 * (20.0 + d)) - 1.0).abs() < 1e-6,
                "{d}: {full}"
            );
        }
        assert!(offset_face(&cyl, top, -25.0).is_err());
        // a plate with one round corner and a hole: its top, its hole going along
        let plate = boolean(
            &box_part(40.0, 30.0, 8.0),
            &cylinder_part(5.0, 20.0).transformed(&Xform::translation(Vec3::new(12.0, 12.0, -5.0))),
            BoolOp::Subtract,
        )
        .unwrap();
        let corner = plate
            .edges()
            .iter()
            .position(|e| {
                let m = (e.start + e.end) * 0.5;
                (m - Vec3::new(40.0, 30.0, 4.0)).length() < 1e-9
            })
            .unwrap();
        let plate = fillet_edge(&plate, corner, 6.0, false).unwrap();
        let area = 40.0 * 30.0 - 36.0 * (1.0 - pi / 4.0) - pi * 25.0;
        let top = face_with(&plate, z, 8.0);
        for d in [3.0, -2.0] {
            let out = offset_face(&plate, top, d).expect("moved");
            assert_eq!(out.faces.len(), plate.faces.len(), "{d}");
            let full = exact_volume(&out);
            assert!(
                (full / (area * (8.0 + d)) - 1.0).abs() < 1e-6,
                "{d}: {full}"
            );
        }
        // walls that lean or are rounded over to it are refused as before
        let rim = cyl
            .edges()
            .iter()
            .position(|e| matches!(e.curve, Curve::Circle { .. }) && e.start.z > 19.0)
            .unwrap();
        let soft = fillet_edge(&cyl, rim, 2.0, false).unwrap();
        let top = face_with(&soft, z, 20.0);
        assert!(offset_face(&soft, top, 1.0).is_err());
    }

    #[test]
    fn planar_faces_move_and_tilt_with_their_corners() {
        let b = box_part(10.0, 6.0, 4.0);
        let z = Vec3::new(0.0, 0.0, 1.0);
        let top = face_with(&b, z, 4.0);
        // the top raised by 2, then lowered below where it was
        assert!((volume(&offset_face(&b, top, 2.0).unwrap()) - 360.0).abs() < 1e-9);
        assert!((volume(&offset_face(&b, top, -1.5).unwrap()) - 150.0).abs() < 1e-9);
        // moved by a vector: only its part along the normal counts
        let moved = move_faces(&b, &[top], Vec3::new(3.0, -2.0, 1.0)).unwrap();
        assert!((volume(&moved) - 300.0).abs() < 1e-9);
        // through the bottom: refused
        assert_eq!(offset_face(&b, top, -5.0).err(), Some(DirectError::Invalid));
        // the four walls drafted 5° about the bottom: the box narrows upwards
        let walls: Vec<usize> = (0..6)
            .filter(|&i| plane_of(&b.faces[i]).is_some_and(|p| p.n.z.abs() < 0.5))
            .collect();
        let d = draft_faces(&b, &walls, Vec3::ZERO, z, 5.0).unwrap();
        let t = 5f64.to_radians().tan();
        // ∫ (10 − 2 z t)(6 − 2 z t) dz over 0..4
        let want = 240.0 - 32.0 * t * 8.0 + 4.0 * t * t * 64.0 / 3.0;
        assert!((volume(&d) - want).abs() < 1e-9, "{} {want}", volume(&d));
        let (lo, hi) = d.bounds().unwrap();
        assert!(
            (hi.x - lo.x - 10.0).abs() < 1e-9,
            "the bottom keeps its size"
        );
        // about the top instead: it widens downwards
        let d = draft_faces(&b, &walls, Vec3::new(0.0, 0.0, 4.0), z, 5.0).unwrap();
        assert!(volume(&d) > 240.0);
        assert!(draft_faces(&b, &[top], Vec3::ZERO, z, 5.0).is_err());
    }

    #[test]
    fn holes_are_resized_moved_and_taken_away() {
        let plate = box_part(40.0, 30.0, 10.0);
        let drill =
            cylinder_part(5.0, 20.0).transformed(&Xform::translation(Vec3::new(20.0, 15.0, -5.0)));
        let drilled = boolean(&plate, &drill, BoolOp::Subtract).unwrap();
        let full = 12000.0;
        let hole = |r: f64| PI * r * r * 10.0;
        assert!((volume(&drilled) - (full - hole(5.0))).abs() < 0.01 * hole(5.0));
        let wall = drilled
            .faces
            .iter()
            .position(|f| matches!(f.surface, Surface::Cylinder { .. }))
            .unwrap();
        // the wall moved 1 outwards (into the hole): radius 4; and the other way: 7
        for (d, r) in [(1.0, 4.0), (-2.0, 7.0)] {
            let p = offset_face(&drilled, wall, d).unwrap();
            assert!(
                (volume(&p) - (full - hole(r))).abs() < 0.01 * hole(r),
                "{d}"
            );
            assert!(p.faces.iter().any(|f| matches!(f.surface, Surface::Cylinder { radius, .. } if (radius - r).abs() < 1e-9)));
        }
        // moved across its axis: the same volume, the hole elsewhere
        let p = move_faces(&drilled, &[wall], Vec3::new(8.0, -4.0, 0.0)).unwrap();
        assert!((volume(&p) - volume(&drilled)).abs() < 1e-6);
        let Surface::Cylinder { frame, .. } = &p.faces[wall].surface else {
            panic!()
        };
        assert!((frame.o.x - 28.0).abs() < 1e-9 && (frame.o.y - 11.0).abs() < 1e-9);
        // along its own axis a through hole stays as it is
        let along = move_faces(&drilled, &[wall], Vec3::new(0.0, 0.0, 1.0)).unwrap();
        assert!((volume(&along) - volume(&drilled)).abs() < 1e-6);
        // taken away: the plate again
        let healed = delete_face(&drilled, wall).unwrap();
        assert_eq!(healed.faces.len(), 6);
        assert!((volume(&healed) - full).abs() < 1e-9);
        // a blind pocket goes with its floor
        let pocket =
            box_part(10.0, 8.0, 6.0).transformed(&Xform::translation(Vec3::new(5.0, 5.0, 6.0)));
        let cut = boolean(&plate, &pocket, BoolOp::Subtract).unwrap();
        assert_eq!(cut.faces.len(), 11);
        let floor = cut
            .faces
            .iter()
            .position(|f| plane_of(f).is_some_and(|p| p.n.z > 0.5 && (p.d - 6.0).abs() < 1e-9))
            .unwrap();
        let healed = delete_face(&cut, floor).unwrap();
        assert_eq!(healed.faces.len(), 6);
        assert!((volume(&healed) - full).abs() < 1e-9);
    }

    #[test]
    fn chamfers_and_rounds_are_taken_away_by_carrying_their_neighbours_on() {
        let b = box_part(10.0, 6.0, 4.0);
        let edge = b
            .edges()
            .iter()
            .position(|e| {
                (e.start.z - 4.0).abs() < 1e-9
                    && (e.end.z - 4.0).abs() < 1e-9
                    && (e.end - e.start).x.abs() > 9.0
            })
            .unwrap();
        for chamfer in [true, false] {
            let cut = fillet_edge(&b, edge, 1.0, chamfer).unwrap();
            assert_eq!(cut.faces.len(), 7);
            assert!(volume(&cut) < 240.0 - 1.0);
            let extra = cut
                .faces
                .iter()
                .position(|f| match (&f.surface, chamfer) {
                    (Surface::Cylinder { .. }, false) => true,
                    (Surface::Plane(_), true) => {
                        plane_of(f).is_some_and(|p| p.n.z > 0.1 && p.n.z < 0.9)
                    }
                    _ => false,
                })
                .unwrap();
            let healed = delete_face(&cut, extra).unwrap();
            assert_eq!(healed.faces.len(), 6, "chamfer {chamfer}");
            assert!((volume(&healed) - 240.0).abs() < 1e-9, "chamfer {chamfer}");
        }
        // a face of the plain box is no feature and no chamfer: refused
        assert!(delete_face(&b, 0).is_err());
        assert_eq!(delete_face(&b, 99).err(), Some(DirectError::NoFace));
    }

    fn edge_near(p: &Part, q: Vec3) -> usize {
        let es = p.edges();
        let mid = |e: &Edge| {
            let (t0, t1) = e.range();
            (e.curve.point(0.5 * (t0 + t1)) - q).length()
        };
        (0..es.len())
            .min_by(|&a, &b| mid(&es[a]).total_cmp(&mid(&es[b])))
            .unwrap()
    }

    fn all_planes(p: &Part) -> bool {
        p.faces
            .iter()
            .all(|f| matches!(f.surface, Surface::Plane(_)))
    }

    #[test]
    fn a_rounded_corner_goes_whole_ball_and_rounds() {
        // the ball and the three rounds meet nearly tangent: picking any of them takes all
        let b = box_part(20.0, 20.0, 20.0);
        let c = crate::fillet::fillet_corner(&b, Vec3::new(20.0, 20.0, 20.0), 4.0).unwrap();
        for i in (0..c.faces.len()).filter(|&i| !matches!(c.faces[i].surface, Surface::Plane(_))) {
            assert_eq!(blend_chain(&c, i).len(), 4);
            let d = delete_face(&c, i).unwrap();
            assert!(all_planes(&d) && d.faces.len() == 6);
            assert!((volume(&d) - 8000.0).abs() < 1e-6, "{}", volume(&d));
        }
        // a box with every edge rounded: one round picked, all its rounds and balls go
        let all: Vec<usize> = (0..b.edges().len()).collect();
        let rb = crate::fillet::fillet_edges(&b, &all, 3.0).unwrap();
        let round = (0..rb.faces.len())
            .find(|&i| matches!(rb.faces[i].surface, Surface::Cylinder { .. }))
            .unwrap();
        let d = delete_face(&rb, round).unwrap();
        assert!(all_planes(&d) && d.faces.len() == 6);
        assert!((volume(&d) - 8000.0).abs() < 1e-6);
    }

    #[test]
    fn concave_rounds_and_rounds_on_curved_faces_are_taken_away() {
        // an L block's inner edge (the round fills the corner: it is taken from the part)
        let l = boolean(
            &box_part(30.0, 20.0, 10.0),
            &box_part(15.0, 20.0, 10.0)
                .transformed(&Xform::translation(Vec3::new(15.0, 0.0, 10.0))),
            BoolOp::Union,
        )
        .unwrap();
        let l = crate::unify::unify(&l);
        let lf = fillet_edge(&l, edge_near(&l, Vec3::new(15.0, 10.0, 10.0)), 3.0, false).unwrap();
        let round = lf
            .faces
            .iter()
            .position(|f| matches!(f.surface, Surface::Cylinder { .. }))
            .unwrap();
        let d = delete_blend(&lf, &[round]).unwrap();
        assert!(all_planes(&d) && d.faces.len() == 8);
        assert!((volume(&d) - 9000.0).abs() < 1e-6);
        // a boss's top rim (a torus between a plane and a cylinder) and its foot
        let plate = box_part(40.0, 40.0, 5.0);
        let axis = Frame::new(
            Vec3::new(20.0, 20.0, 5.0),
            Vec3::new(0.0, 0.0, 1.0),
            Vec3::new(1.0, 0.0, 0.0),
        );
        let pb = crate::unify::unify(
            &boolean(&plate, &cylinder_part_in(axis, 8.0, 10.0), BoolOp::Union).unwrap(),
        );
        let v = fine_volume(&pb);
        // (a rim's middle by its parameter: across from where it starts)
        for at in [Vec3::new(12.0, 20.0, 15.0), Vec3::new(12.0, 20.0, 5.0)] {
            let r = fillet_edge(&pb, edge_near(&pb, at), 2.0, false).unwrap();
            let torus = r
                .faces
                .iter()
                .position(|f| matches!(f.surface, Surface::Torus { .. }))
                .unwrap();
            let d = delete_blend(&r, &[torus]).unwrap();
            assert_eq!(d.faces.len(), pb.faces.len());
            assert!(
                (fine_volume(&d) - v).abs() < 1e-5 * v,
                "{} vs {v}",
                fine_volume(&d)
            );
        }
    }

    #[test]
    fn a_round_with_a_hole_through_it_goes_and_the_hole_stays() {
        // the hole's wall is beside the round, the material outside it: the filling keeps clear
        let plate = box_part(40.0, 30.0, 6.0);
        let pr = fillet_edge(
            &plate,
            edge_near(&plate, Vec3::new(20.0, 0.0, 6.0)),
            3.0,
            false,
        )
        .unwrap();
        let drill = cylinder_part_in(
            Frame::new(
                Vec3::new(20.0, 2.5, -1.0),
                Vec3::new(0.0, 0.0, 1.0),
                Vec3::new(1.0, 0.0, 0.0),
            ),
            1.5,
            10.0,
        );
        let holed = crate::unify::unify(&boolean(&pr, &drill, BoolOp::Subtract).unwrap());
        let want = volume(&boolean(&plate, &drill, BoolOp::Subtract).unwrap());
        let round = holed
            .faces
            .iter()
            .position(|f| matches!(f.surface, Surface::Cylinder { radius, .. } if (radius - 3.0).abs() < 1e-9))
            .unwrap();
        let d = delete_face(&holed, round).unwrap();
        assert!(
            (volume(&d) - want).abs() < 1e-6 * want,
            "{} vs {want}",
            volume(&d)
        );
        assert_eq!(
            d.faces
                .iter()
                .filter(|f| matches!(f.surface, Surface::Cylinder { .. }))
                .count(),
            1
        );
    }
}
