//! Where a sketch lies on the body it is used on, and how far its extrusion goes: worked out
//! from the body as it is when the feature is made, so both follow a change underneath.
//!
//! A sketch drawn on a face holds on to the face by its name ([`On`]); when the face has moved
//! or tilted, the sketch goes with it. In the face's plane the sketch keeps its place. An
//! extrusion can end at a depth, half of it to each side, past the whole body, or at another
//! face of it ([`End`]).

use crate::model::{FaceRef, Operand};
use crate::sketch::{SketchData, SketchOp, SketchPlane};
use nurbix_brep::{naming, primitives, Frame, Part, Surface, Xform};
use nurbix_mesh::csg::BoolOp;
use nurbix_nurbs::Vec3;
use std::sync::Arc;

/// The face a sketch was drawn on, and its plane then (in the sketch's coordinates): of a curved
/// one the plane that touched it where the sketch was begun.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct On {
    pub face: FaceRef,
    pub origin: [f64; 3],
    pub normal: [f64; 3],
}

/// Where an extrusion ends.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum End {
    /// At its depth.
    #[default]
    Blind,
    /// Half its depth to each side of the sketch.
    Symmetric,
    /// Past the whole body, the way its depth points.
    Through,
    /// At a face of the body.
    UpTo(FaceRef),
}

fn v3(a: [f64; 3]) -> Vec3 {
    Vec3::new(a[0], a[1], a[2])
}

fn a3(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

fn unit(v: Vec3) -> Vec3 {
    v * (1.0 / v.length().max(1e-300))
}

impl On {
    /// The face's plane in other coordinates.
    pub fn placed(&self, to: &Xform) -> On {
        On {
            origin: a3(to.point(v3(self.origin))),
            normal: a3(unit(to.dir(v3(self.normal)))),
            ..*self
        }
    }
}

/// Whether what a sketch makes as the tool of the boolean `used` depends on the body it is used
/// on.
pub fn needs_body(data: &SketchData, op: SketchOp, used: BoolOp) -> bool {
    data.on.is_some()
        || (used == BoolOp::Imprint && matches!(op, SketchOp::Extrude { .. }))
        || data.hole.as_ref().is_some_and(|h| h.depth.is_none())
        || matches!(op, SketchOp::Rib { .. } | SketchOp::Wrap { .. })
        || (matches!(op, SketchOp::Extrude { .. })
            && matches!(data.end, End::Through | End::UpTo(_)))
}

/// Face `index` of `part` by its name; the faces of a solid read from a file, which has no
/// names yet, by those it will have.
pub fn face_ref(part: &Part, index: usize) -> Option<FaceRef> {
    let mut face = FaceRef::of(part, index)?;
    face.name
        .get_or_insert_with(|| naming::name_hash(&format!("0.f{index}")));
    Some(face)
}

/// The outward plane of a flat face.
pub fn plane_of(part: &Part, index: usize) -> Option<(Vec3, Vec3)> {
    let f = part.faces.get(index)?;
    let (surface, turned) = f.surface.plain()?;
    match &*surface {
        Surface::Plane(p) => Some((
            p.o,
            unit(p.z) * if f.same_sense != turned { 1.0 } else { -1.0 },
        )),
        _ => None,
    }
}

/// The point of face `index` of `part` nearest to `p`, and the outward normal there: the plane
/// that touches a curved face, that of a flat one.
pub fn touching(part: &Part, index: usize, p: Vec3) -> Option<(Vec3, Vec3)> {
    let f = part.faces.get(index)?;
    let (u, v) = f.surface.inverse(p, None);
    let (q, n) = (f.surface.point(u, v), f.surface.normal(u, v));
    let there = q.length().is_finite() && n.length() > 0.5;
    there.then(|| (q, unit(n) * if f.same_sense { 1.0 } else { -1.0 }))
}

/// The flat face `index` of `part` for a sketch to lie on, `to` taking the part's coordinates
/// into the sketch's.
pub fn on_face(part: &Part, index: usize, to: &Xform) -> Option<On> {
    let (o, n) = plane_of(part, index)?;
    Some(On {
        face: face_ref(part, index)?,
        origin: a3(to.point(o)),
        normal: a3(unit(to.dir(n))),
    })
}

/// Face `index` of `part` for a sketch to lie on, a curved one touched near the point `at` (in
/// the part's coordinates), `to` taking those into the sketch's.
pub fn on_any(part: &Part, index: usize, at: Vec3, to: &Xform) -> Option<On> {
    on_face(part, index, to).or_else(|| {
        let (o, n) = touching(part, index, at)?;
        Some(On {
            face: face_ref(part, index)?,
            origin: a3(to.point(o)),
            normal: a3(unit(to.dir(n))),
        })
    })
}

/// The plane of a sketch on the curved face it touches nearest `at` (see
/// [`nurbix_brep::wrap::plane_at`]).
pub fn plane_touching(face: &nurbix_brep::Face, at: Vec3, x: Option<Vec3>) -> Option<SketchPlane> {
    let f = nurbix_brep::wrap::plane_at(face, at, x)?;
    Some(SketchPlane::Custom {
        origin: a3(f.o),
        normal: a3(f.z),
        x: a3(f.x),
    })
}

/// How the face a sketch lies on has moved since: the motion (in the sketch's coordinates)
/// that takes the sketch along, and the face's plane now. None while it is where it was, and
/// when it is not surely found.
pub fn motion(on: &On, about: Vec3, place: &Xform, onto: &Part) -> Option<(Xform, Vec3, Vec3)> {
    let i = naming::face_named(onto, on.face.name?)?;
    let back = place.inverse();
    let (was, up) = (v3(on.origin), unit(v3(on.normal)));
    let flat = plane_of(onto, i);
    let (o, n) = flat.or_else(|| {
        // (a curved one: where a plane that looks the same way touches it now)
        nurbix_brep::wrap::contact(&onto.faces[i], place.point(was), unit(place.dir(up)))
    })?;
    let (o, n) = (back.point(o), unit(back.dir(n)));
    let turn = n.dot(up);
    let size = onto
        .bounds()
        .map_or(1.0, |(lo, hi)| (hi - lo).length())
        .max(1e-9)
        / place.s;
    if flat.is_none() {
        // (it goes with the place where it touches, all the way)
        let axis = up.cross(n);
        let still = axis.length() < 1e-9 && (o - was).length() < 1e-9 * size;
        if turn < 0.1 || still {
            return None;
        }
        let spin = match axis.length() < 1e-12 {
            true => Xform::IDENTITY,
            false => Xform::rotation_about(unit(axis), axis.length().atan2(turn)),
        };
        let m = (Xform::translation(-was).then(&spin)).then(&Xform::translation(o));
        return Some((m, o, n));
    }
    if turn > 1.0 - 1e-12 {
        let step = (o - was).dot(up);
        return (step.abs() > 1e-9 * size).then(|| (Xform::translation(up * step), o, n));
    }
    // (turned right round it is another face under the old name)
    if turn < 0.1 {
        return None;
    }
    // tilted: the sketch's origin goes along the old direction onto the new plane, and the
    // sketch turns by the least turn that lays it there
    let foot = about - up * (about - was).dot(up);
    let to = foot + up * ((o - foot).dot(n) / turn);
    let axis = up.cross(n);
    let spin = Xform::rotation_about(unit(axis), axis.length().atan2(turn));
    let m = Xform::translation(-foot)
        .then(&spin)
        .then(&Xform::translation(to));
    Some((m, o, n))
}

/// The plane `p` taken along by `m`.
pub fn carried(p: &SketchPlane, m: &Xform) -> SketchPlane {
    let f = p.frame();
    SketchPlane::Custom {
        origin: a3(m.point(f.o)),
        normal: a3(m.dir(f.z)),
        x: a3(m.dir(f.x)),
    }
}

/// `data` where the face it lies on is now; `None` when that is where it was.
pub fn moved(data: &SketchData, place: &Xform, onto: &Part) -> Option<SketchData> {
    let on = data.on.as_ref()?;
    let (m, o, n) = motion(on, data.plane.frame().o, place, onto)?;
    let mut d = data.clone();
    d.plane = carried(&d.plane, &m);
    d.on = Some(On {
        origin: a3(o),
        normal: a3(n),
        ..*on
    });
    Some(d)
}

/// How far `onto` reaches from the plane of `f` along `dir` (either way along its normal), in
/// the units of `f`.
fn reach(onto: &Part, f: &Frame, dir: f64) -> Option<f64> {
    let (lo, hi) = onto.bounds()?;
    (0..8)
        .map(|k| {
            let c = Vec3::new(
                if k & 1 == 0 { lo.x } else { hi.x },
                if k & 2 == 0 { lo.y } else { hi.y },
                if k & 4 == 0 { lo.z } else { hi.z },
            );
            (c - f.o).dot(f.z) * dir
        })
        .reduce(f64::max)
}

/// The solid of the sketch of `tool` at `place`, used on `onto` (both in one set of
/// coordinates).
pub fn solid(data: &SketchData, op: SketchOp, place: &Xform, onto: &Part) -> Result<Part, String> {
    let now = moved(data, place, onto);
    let mut data = now.unwrap_or_else(|| data.clone());
    let frame = place.frame(&data.plane.frame());
    let made = |data: &SketchData, op| {
        let mut p = crate::sketch::build_sketch(data, op)
            .ok_or("the sketch has no closed region, or its solid cannot be made")?;
        if matches!(op, SketchOp::Extrude { .. }) {
            crate::sketch::name_extrusion(&mut p, data);
        } else {
            naming::name_base(&mut p);
        }
        Ok::<Part, String>(p.transformed(place))
    };
    // a hole through the body goes through it however thick it has become
    if let Some(h) = data.hole.as_mut().filter(|h| h.depth.is_none()) {
        let inward = Frame {
            z: frame.y * -1.0,
            ..frame
        };
        let far = reach(onto, &inward, 1.0).unwrap_or(0.0) / place.s;
        if far > h.through {
            h.through = 1.2 * far;
            crate::hole::refresh(&mut data);
        }
        return made(&data, op);
    }
    let SketchOp::Extrude { depth } = op else {
        return made(&data, op);
    };
    let way = if depth < 0.0 { -1.0 } else { 1.0 };
    match data.end {
        End::Blind | End::Symmetric => made(&data, op),
        End::Through => {
            let far = reach(onto, &frame, way).unwrap_or(0.0);
            let size = onto.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
            if far <= 1e-9 * size {
                return Err("there is nothing of the body on that side of the sketch".into());
            }
            let depth = way * (far + 0.02 * size) / place.s;
            made(&data, SketchOp::Extrude { depth })
        }
        End::UpTo(face) => {
            let i = match face.name.and_then(|n| naming::face_named(onto, n)) {
                Some(i) => i,
                None => face
                    .resolve(onto)
                    .filter(|_| onto.names.is_empty() || face.name.is_none())
                    .ok_or("the face to extrude to is no longer found")?,
            };
            up_to(&onto.faces[i].surface, onto, &frame, way, &|length| {
                made(
                    &data,
                    SketchOp::Extrude {
                        depth: length / place.s,
                    },
                )
            })
        }
    }
}

/// A sketch wrapped round a face of the body it is used on, all in the body's coordinates.
pub struct Wrapped {
    pub face: usize,
    pub drawing: Vec<nurbix_brep::pieces::Region>,
    pub plane: Frame,
    /// How far it is raised; sunk where negative, 0 where only the face is parted.
    pub height: f64,
}

/// The sketch of `data` at `place` wrapped round the face of `onto` it was drawn on, `depth` off
/// it the way the boolean `used` takes it.
pub fn wrapped(
    data: &SketchData,
    depth: f64,
    used: BoolOp,
    place: &Xform,
    onto: &Part,
) -> Result<Wrapped, String> {
    let on = data.on.as_ref();
    let on =
        on.ok_or("a sketch is wrapped round the face it is drawn on, and this lies on none")?;
    let face = match on.face.name.and_then(|n| naming::face_named(onto, n)) {
        Some(i) => i,
        None => (on.face.resolve(onto))
            .filter(|_| onto.names.is_empty() || on.face.name.is_none())
            .ok_or("the face the sketch is wrapped round is no longer found")?,
    };
    let now = moved(data, place, onto);
    let data = now.as_ref().unwrap_or(data);
    let (drawing, _) = nurbix_brep::sketch2d::regions(&data.sk);
    if drawing.is_empty() {
        return Err("the sketch has no closed region".into());
    }
    Ok(Wrapped {
        face,
        drawing: match (place.s - 1.0).abs() < 1e-12 {
            true => drawing,
            false => drawing.iter().map(|p| p.scaled(place.s)).collect(),
        },
        plane: place.frame(&data.plane.frame()),
        height: match used {
            BoolOp::Imprint => 0.0,
            BoolOp::Subtract => -depth.abs() * place.s,
            _ => depth.abs() * place.s,
        },
    })
}

impl Wrapped {
    /// `onto` with the drawing raised from its face or sunk into it, as step `step` of its
    /// history.
    pub fn made(&self, onto: &Part, step: usize) -> Result<Part, String> {
        let (d, p) = (&self.drawing, &self.plane);
        nurbix_brep::wrap::emboss(onto, self.face, d, p, self.height, step)
            .map_err(|e| e.to_string())
    }

    /// The solid it adds to `onto` or takes from it.
    pub fn solid(&self, onto: &Part) -> Result<Part, String> {
        let (d, p) = (&self.drawing, &self.plane);
        nurbix_brep::wrap::tool(onto, self.face, d, p, self.height).map_err(|e| e.to_string())
    }
}

/// The walls over the lines of the sketch of `tool` at `place`, closed or not, to part the faces
/// of `onto` with: to the depth `depth`, half of it to each side, or both ways through the body.
pub fn walls(data: &SketchData, depth: f64, place: &Xform, onto: &Part) -> Result<Part, String> {
    let now = moved(data, place, onto);
    let data = now.as_ref().unwrap_or(data);
    let frame = data.plane.frame();
    let edges = nurbix_brep::wire::sketch_curves(&data.sk, &frame);
    if edges.is_empty() {
        return Err("the sketch has no curves".into());
    }
    let (from, to) = match data.end {
        End::Blind | End::UpTo(_) => (0.0, depth),
        End::Symmetric => (-0.5 * depth, 0.5 * depth),
        End::Through => {
            let at = place.frame(&frame);
            let size = onto.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
            let far = |way: f64| {
                let far = reach(onto, &at, way).unwrap_or(0.0).max(0.0);
                way * (far + 0.02 * size) / place.s
            };
            (far(-1.0), far(1.0))
        }
    };
    let edges: Vec<Arc<nurbix_brep::topo::Edge>> = edges.into_iter().map(Arc::new).collect();
    let mut p = nurbix_brep::wire::sheet(&edges, frame.z, from, to)
        .map_err(|_| "the sketch's lines cannot be extruded".to_string())?;
    naming::name_base(&mut p);
    Ok(p.transformed(place))
}

/// The prism `prism` makes to a (signed) length from the plane of `f`, ending at `face`.
fn up_to(
    face: &Surface,
    onto: &Part,
    f: &Frame,
    way: f64,
    prism: &dyn Fn(f64) -> Result<Part, String>,
) -> Result<Part, String> {
    let size = onto
        .bounds()
        .map_or(1.0, |(lo, hi)| (hi - lo).length())
        .max(1e-9);
    // the sketch's outline: the prism's points in its plane
    let outline = |p: &Part| -> Vec<Vec3> {
        let mut out = Vec::new();
        for e in p.edges() {
            let (a, b) = e.range();
            for k in 0..=8 {
                let q = e.curve.point(a + (b - a) * k as f64 / 8.0);
                if (q - f.o).dot(f.z).abs() < 1e-7 * size {
                    out.push(q);
                }
            }
        }
        out
    };
    let crossed = || "the face to extrude to crosses the sketch".to_string();
    let (long, cutter, keep) = match face {
        Surface::Plane(p) => {
            let n = unit(p.z);
            let lean = n.dot(f.z);
            if lean.abs() < 1e-6 {
                return Err("the face to extrude to stands along the extrusion".into());
            }
            if n.cross(f.z).length() < 1e-9 {
                let d = (p.o - f.o).dot(f.z);
                if d.abs() < 1e-9 * size {
                    return Err("the face to extrude to lies in the sketch's plane".into());
                }
                return prism(d);
            }
            // slanted: far enough for the whole outline, then what is past the face cut off
            let far: Vec<f64> = outline(&prism(way * size)?)
                .iter()
                .map(|q| (p.o - *q).dot(n) / lean)
                .collect();
            let (lo, hi) = far
                .iter()
                .fold((f64::MAX, f64::MIN), |(l, h), d| (l.min(*d), h.max(*d)));
            if far.is_empty() || lo * hi <= 0.0 || lo.abs().min(hi.abs()) < 1e-9 * size {
                return Err(crossed());
            }
            let length = 1.2 * if lo > 0.0 { hi } else { lo };
            // the side of the face the outline is on
            let near = -(lean * lo).signum();
            let big = 4.0 * (size + length.abs() + (f.o - p.o).length());
            let z = n * near;
            let middle = f.o - n * (f.o - p.o).dot(n);
            let at = Frame::new(
                middle,
                z,
                if z.cross(f.x).length() > 1e-3 {
                    f.x
                } else {
                    f.y
                },
            );
            let half = primitives::box_part(big, big, big)
                .transformed(&Xform::translation(Vec3::new(-0.5 * big, -0.5 * big, 0.0)))
                .transformed(&Xform::from_frames(&Frame::world(), &at));
            (length, half, true)
        }
        Surface::Cylinder { frame, radius } => {
            let axis = unit(frame.z);
            let off = |v: Vec3| v - axis * v.dot(axis);
            let points = outline(&prism(way * size)?);
            let (long, inside) = into_round(&points, f.z, way, *radius, size, &|q| {
                (off(q - frame.o), off(f.z))
            })?;
            // the rod: past the prism both ways
            let along = |q: &Vec3| (*q - frame.o).dot(axis);
            let wide = points
                .iter()
                .map(|q| (along(q) - along(&points[0])).abs())
                .fold(0.0, f64::max);
            let half = 2.0 * (wide + long.abs() + radius);
            let foot = frame.o + axis * (along(&points[0]) + 0.5 * long * f.z.dot(axis) - half);
            let rod =
                primitives::cylinder_part_in(Frame::new(foot, axis, frame.x), *radius, 2.0 * half);
            (long, rod, inside)
        }
        Surface::Sphere { frame, radius } => {
            let points = outline(&prism(way * size)?);
            let (long, inside) =
                into_round(&points, f.z, way, *radius, size, &|q| (q - frame.o, f.z))?;
            let ball = primitives::sphere_part(*radius).transformed(&Xform::translation(frame.o));
            (long, ball, inside)
        }
        _ => {
            return Err("the face to extrude to has to be flat, a cylinder or a ball".into());
        }
    };
    let whole = prism(long)?;
    let op = if keep {
        BoolOp::Intersect
    } else {
        BoolOp::Subtract
    };
    let cut = nurbix_brep::boolean(&whole, &cutter, op)
        .map_err(|_| "the face to extrude to is not met by the whole sketch".to_string())?;
    let mut out = Part {
        name: whole.name.clone(),
        ..cut
    };
    let past = out
        .bounds()
        .and_then(|_| reach_of(&out, f, long.signum()))
        .is_none_or(|r| r > 0.999 * long.abs());
    if past {
        return Err("the face to extrude to is not met by the whole sketch".into());
    }
    naming::inherit(&mut out, &whole, Some(&cutter), 0);
    Ok(out)
}

/// How far the edges of `part` reach from the plane of `f` along `dir`.
fn reach_of(part: &Part, f: &Frame, dir: f64) -> Option<f64> {
    part.edges()
        .iter()
        .flat_map(|e| {
            let (a, b) = e.range();
            (0..=16)
                .map(move |k| a + (b - a) * k as f64 / 16.0)
                .map(|t| e.curve.point(t))
                .collect::<Vec<_>>()
        })
        .map(|q| (q - f.o).dot(f.z) * dir)
        .reduce(f64::max)
}

/// How long a prism of the outline `points` along `z` has to be to end at a round face of
/// radius `radius`, and whether it starts inside it. From outside it ends within the round,
/// from inside past it. `off` gives, for a point, how it lies from the round's axis or centre,
/// and how that changes along `z`.
fn into_round(
    points: &[Vec3],
    z: Vec3,
    way: f64,
    radius: f64,
    size: f64,
    off: &dyn Fn(Vec3) -> (Vec3, Vec3),
) -> Result<(f64, bool), String> {
    let missed = || "the face to extrude to is not met by the whole sketch".to_string();
    let far = |q: Vec3| off(q).0.length() - radius;
    let (mut inside, mut outside) = (false, false);
    for q in points {
        inside |= far(*q) < 1e-7 * size;
        outside |= far(*q) > -1e-7 * size;
    }
    if points.is_empty() || inside == outside {
        return Err("the face to extrude to crosses the sketch".into());
    }
    // where the line up from each point passes nearest the middle, and how near
    let mut turns = Vec::with_capacity(points.len());
    for q in points {
        let (r, d) = off(*q);
        let dd = d.dot(d);
        if dd < 1e-12 {
            return Err("the face to extrude to stands along the extrusion".into());
        }
        let t = -r.dot(d) / dd;
        let half = (radius * radius - (r + d * t).dot(r + d * t)).max(0.0) / dd;
        turns.push((t, half.sqrt()));
    }
    let span = |v: &mut dyn Iterator<Item = f64>| {
        v.fold((f64::MAX, f64::MIN), |(l, h), x| (l.min(x), h.max(x)))
    };
    if inside {
        // out through the wall, whichever way the extrusion goes
        let (_, last) = span(&mut turns.iter().map(|(t, h)| t * way + h));
        return Ok((way * 1.2 * last, true));
    }
    // a length at which the whole end lies within the round
    let (lo, hi) = span(&mut turns.iter().map(|(t, _)| *t));
    let ends = |t: f64| points.iter().all(|q| far(*q + z * t) < -1e-6 * radius);
    (0..=20)
        .map(|k| {
            lo + (hi - lo) * (((k + 1) / 2) as f64 * if k % 2 == 0 { 0.05 } else { -0.05 } + 0.5)
        })
        .find(|t| ends(*t))
        .map(|t| (t, false))
        .ok_or_else(missed)
}

/// The flat faces of `part` level with the sketch of `data` (at `place`): how far each lies
/// from it, and the face. For the choice of what to extrude to.
pub fn levels(data: &SketchData, place: &Xform, part: &Part) -> Vec<(f64, FaceRef)> {
    let f = place.frame(&data.plane.frame());
    let mut out: Vec<(f64, FaceRef)> = (0..part.faces.len())
        .filter_map(|i| {
            let (o, n) = plane_of(part, i)?;
            let d = (o - f.o).dot(f.z) / place.s;
            (n.cross(f.z).length() < 1e-9 && d.abs() > 1e-6).then_some((d, face_ref(part, i)?))
        })
        .collect();
    out.sort_by(|a, b| a.0.total_cmp(&b.0));
    out.dedup_by(|a, b| (a.0 - b.0).abs() < 1e-6);
    out
}

/// The step of `g` that uses its `k`-th sketch tool (in the order of
/// `model::sketch_tool_mut`): the body before, the tool, and how it is joined to it.
pub fn step_of(
    g: &crate::model::Geometry,
    k: usize,
) -> Option<(&Arc<Operand>, &Arc<Operand>, BoolOp)> {
    use crate::model::Geometry;
    fn walk<'a>(
        g: &'a Geometry,
        k: &mut usize,
    ) -> Option<(&'a Arc<Operand>, &'a Arc<Operand>, BoolOp)> {
        match g {
            Geometry::Boolean { a, b, op } => walk(&a.geom, k).or_else(|| {
                if matches!(b.geom, Geometry::Sketch { .. }) {
                    if *k == 0 {
                        return Some((a, b, *op));
                    }
                    *k -= 1;
                }
                walk(&b.geom, k)
            }),
            Geometry::Fillet { base, .. }
            | Geometry::FilletCorner { base, .. }
            | Geometry::Shell { base, .. }
            | Geometry::FaceEdit { base, .. }
            | Geometry::Pattern { base, .. } => walk(&base.geom, k),
            _ => None,
        }
    }
    let mut k = k;
    walk(g, &mut k)
}

/// Whether the `k`-th sketch tool of `g` is cut out of the body.
pub fn cuts(g: &crate::model::Geometry, k: usize) -> bool {
    step_of(g, k).is_some_and(|s| s.2 == BoolOp::Subtract)
}

/// A sketch tool of a body as it lies on the body now.
pub struct ToolNow {
    pub data: SketchData,
    pub op: SketchOp,
    /// How it is joined to the body.
    pub join: BoolOp,
    /// The flat faces level with it (see [`levels`]).
    pub levels: Vec<(f64, FaceRef)>,
}

/// The `k`-th sketch tool of `g`: `None` when there is no such tool.
pub fn tool_now(g: &crate::model::Geometry, k: usize) -> Option<ToolNow> {
    let (a, b, join) = step_of(g, k)?;
    let crate::model::Geometry::Sketch { data, op } = &b.geom else {
        return None;
    };
    let onto = crate::model::evaluated(a).map(|p| p.transformed(&a.xf));
    let now = onto.as_ref().and_then(|p| moved(data, &b.xf, p));
    let data = now.unwrap_or_else(|| (**data).clone());
    let levels = onto.map_or(Vec::new(), |p| levels(&data, &b.xf, &p));
    Some(ToolNow {
        data,
        op: *op,
        join,
        levels,
    })
}

/// The tool of a boolean as it lies on `onto` now (the tool itself when it has not moved).
pub fn tool_on(tool: &Operand, place: &Xform, onto: &Part) -> Operand {
    if let crate::model::Geometry::Sketch { data, op } = &tool.geom {
        if let Some(d) = moved(data, place, onto) {
            return Operand {
                geom: crate::model::Geometry::Sketch {
                    data: Arc::new(d),
                    op: *op,
                },
                xf: tool.xf,
            };
        }
    }
    tool.clone()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::{evaluated, explain_failure, FaceEdit, Geometry};
    use nurbix_brep::{tessellate_part, TessParams};

    fn op(geom: Geometry) -> Arc<Operand> {
        Arc::new(Operand {
            geom,
            xf: Xform::IDENTITY,
        })
    }

    fn block(sx: f64, sy: f64, sz: f64) -> Geometry {
        Geometry::Box { sx, sy, sz }
    }

    fn part(g: &Geometry) -> Part {
        (*evaluated(&op(g.clone())).unwrap_or_else(|| panic!("{}", explain_failure(g)))).clone()
    }

    fn volume(g: &Geometry) -> f64 {
        solid_volume(&part(g))
    }

    /// Measured on the surfaces themselves.
    fn solid_volume(p: &Part) -> f64 {
        let (_, report) = tessellate_part(p, &TessParams::for_part(p));
        assert_eq!(report.failed_faces, 0);
        let g = Geometry::Brep(Arc::new(p.clone()));
        crate::model::build(&g).measures().volume
    }

    fn near(got: f64, want: f64) {
        assert!((got - want).abs() < 1e-4 * want.abs(), "{got}, not {want}");
    }

    /// The flat face of `p` facing `n`, the farthest that way.
    fn facing(p: &Part, n: [f64; 3]) -> usize {
        (0..p.faces.len())
            .filter_map(|i| Some((i, plane_of(p, i)?)))
            .filter(|(_, (_, m))| m.dot(v3(n)) > 0.9)
            .max_by(|a, b| a.1 .0.dot(v3(n)).total_cmp(&b.1 .0.dot(v3(n))))
            .map(|(i, _)| i)
            .expect("a face that way")
    }

    /// A sketch on the face of `g` facing `n`, a circle of radius `r` at (x, y) of the body.
    fn sketch_on(g: &Geometry, n: [f64; 3], at: [f64; 3], r: f64) -> SketchData {
        let p = part(g);
        let i = facing(&p, n);
        let (o, m) = plane_of(&p, i).unwrap();
        let x = if m.x.abs() > 0.9 {
            [0.0, 1.0, 0.0]
        } else {
            [1.0, 0.0, 0.0]
        };
        let x = unit(v3(x) - m * v3(x).dot(m));
        let mut d = SketchData::new(SketchPlane::Custom {
            origin: a3(o),
            normal: a3(m),
            x: a3(x),
        });
        let f = d.plane.frame();
        let q = v3(at) - f.o;
        let c = d.sk.add_point(q.dot(f.x), q.dot(f.y));
        d.sk.add_circle(c, r);
        d.on = on_face(&p, i, &Xform::IDENTITY);
        assert!(d.on.is_some());
        d
    }

    fn with(g: Geometry, data: &SketchData, depth: f64, join: BoolOp) -> Geometry {
        Geometry::Boolean {
            a: op(g),
            b: op(Geometry::Sketch {
                data: Arc::new(data.clone()),
                op: SketchOp::Extrude { depth },
            }),
            op: join,
        }
    }

    const UP: [f64; 3] = [0.0, 0.0, 1.0];
    const PI: f64 = std::f64::consts::PI;

    #[test]
    fn a_sketch_goes_with_the_face_it_was_drawn_on() {
        let start = block(40.0, 30.0, 10.0);
        let d = sketch_on(&start, UP, [12.0, 9.0, 0.0], 3.0);
        for h in [10.0, 25.0, 4.0] {
            let bored = with(block(40.0, 30.0, h), &d, -2.0, BoolOp::Subtract);
            near(volume(&bored), 1200.0 * h - PI * 9.0 * 2.0);
            let pin = with(block(40.0, 30.0, h), &d, 5.0, BoolOp::Union);
            near(volume(&pin), 1200.0 * h + PI * 9.0 * 5.0);
            let (_, hi) = part(&pin).bounds().unwrap();
            assert!((hi.z - h - 5.0).abs() < 1e-9);
        }
        // reopened, it lies on the face as that is now, and saved so it stays there
        let bored = with(block(40.0, 30.0, 25.0), &d, -2.0, BoolOp::Subtract);
        let now = tool_now(&bored, 0).unwrap();
        assert!((now.data.plane.frame().o.z - 25.0).abs() < 1e-9);
        assert_eq!(now.levels.len(), 1);
        assert!((now.levels[0].0 + 25.0).abs() < 1e-9);
        let again = with(block(40.0, 30.0, 25.0), &now.data, -2.0, BoolOp::Subtract);
        near(volume(&again), volume(&bored));
        // without its face it stays where it was drawn
        let mut loose = d.clone();
        loose.on = None;
        let buried = with(block(40.0, 30.0, 25.0), &loose, -2.0, BoolOp::Subtract);
        let (_, hi) = part(&buried).bounds().unwrap();
        assert!((hi.z - 25.0).abs() < 1e-9 && volume(&buried) > volume(&bored) - 1.0);
    }

    #[test]
    fn a_sketch_tilts_with_its_face() {
        // the top drafted about the block's edge: the boss stands square on it
        let start = block(40.0, 30.0, 10.0);
        let d = sketch_on(&start, UP, [12.0, 9.0, 0.0], 3.0);
        let p = part(&start);
        let top = facing(&p, UP);
        let tilted = Geometry::FaceEdit {
            base: op(start.clone()),
            edit: FaceEdit::Draft {
                faces: vec![FaceRef::of(&p, top).unwrap()],
                neutral: [0.0, 0.0, 0.0],
                pull: [1.0, 0.0, 0.0],
                angle: 10.0,
            },
        };
        let bare = volume(&tilted);
        let boss = with(tilted.clone(), &d, 5.0, BoolOp::Union);
        near(volume(&boss) - bare, PI * 9.0 * 5.0);
        let n = plane_of(&part(&tilted), facing(&part(&tilted), UP))
            .unwrap()
            .1;
        assert!(n.z < 0.99);
        assert!(tool_now(&boss, 0).unwrap().data.plane.frame().z.dot(n) > 1.0 - 1e-9);
    }

    #[test]
    fn an_extrusion_ends_on_both_sides_past_the_body_or_at_a_face() {
        let start = block(40.0, 30.0, 10.0);
        let mut d = sketch_on(&start, UP, [12.0, 9.0, 0.0], 3.0);
        // both sides: half of it sticks out
        d.end = End::Symmetric;
        near(
            volume(&with(start.clone(), &d, 6.0, BoolOp::Union)),
            12000.0 + PI * 9.0 * 3.0,
        );
        // through, however thick the block becomes
        d.end = End::Through;
        for h in [10.0, 80.0] {
            let g = with(block(40.0, 30.0, h), &d, -1.0, BoolOp::Subtract);
            near(volume(&g), (1200.0 - PI * 9.0) * h);
        }
        // upwards there is nothing to go through
        let g = with(start.clone(), &d, 1.0, BoolOp::Subtract);
        assert!(evaluated(&op(g.clone())).is_none());
        assert!(
            explain_failure(&g).contains("nothing of the body"),
            "{}",
            explain_failure(&g)
        );
        // from the floor of a step up to the level of the top beside it
        let step = |h: f64| Geometry::Boolean {
            a: op(block(40.0, 30.0, 10.0)),
            b: op(block(15.0, 30.0, h)),
            op: BoolOp::Union,
        };
        let low = step(25.0);
        let p = part(&low);
        let floor = (0..p.faces.len())
            .find(|&i| plane_of(&p, i).is_some_and(|(o, n)| n.z > 0.9 && (o.z - 10.0).abs() < 1e-9))
            .unwrap();
        let (o, n) = plane_of(&p, floor).unwrap();
        let mut d = SketchData::new(SketchPlane::Custom {
            origin: [0.0, 0.0, o.z],
            normal: a3(n),
            x: [1.0, 0.0, 0.0],
        });
        let c = d.sk.add_point(30.0, 15.0);
        d.sk.add_circle(c, 4.0);
        d.on = on_face(&p, floor, &Xform::IDENTITY);
        d.end = End::UpTo(face_ref(&p, facing(&p, UP)).unwrap());
        for h in [25.0, 42.0] {
            let (_, hi) = part(&step(h)).bounds().unwrap();
            let g = with(step(h), &d, 1.0, BoolOp::Union);
            near(volume(&g) - volume(&step(h)), PI * 16.0 * (hi.z - 10.0));
        }
    }

    #[test]
    fn an_extrusion_ends_at_slanted_and_round_faces() {
        // a prism to a slanted plane: as high as the plane over its middle
        let start = block(100.0, 40.0, 10.0);
        let p = part(&start);
        let tilted = Geometry::FaceEdit {
            base: op(start.clone()),
            edit: FaceEdit::Draft {
                faces: vec![FaceRef::of(&p, facing(&p, UP)).unwrap()],
                neutral: [50.0, 0.0, 0.0],
                pull: [1.0, 0.0, 0.0],
                angle: 5.0,
            },
        };
        let p = part(&tilted);
        let top = facing(&p, UP);
        let (o, n) = plane_of(&p, top).unwrap();
        // from a plane under the block up to its slanted top, beside it
        let mut d = SketchData::new(SketchPlane::Custom {
            origin: [0.0, 100.0, -20.0],
            normal: UP,
            x: [1.0, 0.0, 0.0],
        });
        let c = d.sk.add_point(30.0, 0.0);
        d.sk.add_circle(c, 5.0);
        d.end = End::UpTo(face_ref(&p, top).unwrap());
        let up = SketchOp::Extrude { depth: 1.0 };
        let post = solid(&d, up, &Xform::IDENTITY, &p).unwrap();
        let over = o.z - ((30.0 - o.x) * n.x + (100.0 - o.y) * n.y) / n.z;
        near(solid_volume(&post), PI * 25.0 * (over + 20.0));
        // a post under a pipe ends in its round, one over it too (the pipe along X)
        let pipe = Geometry::Cylinder { r: 10.0, h: 200.0 };
        let lie = Xform::rotation_about(Vec3::new(0.0, 1.0, 0.0), 0.5 * PI);
        let pipe = part(&pipe).transformed(&lie);
        let wall = (0..pipe.faces.len())
            .find(|&i| matches!(pipe.faces[i].surface, Surface::Cylinder { .. }))
            .unwrap();
        for (z, way) in [(-40.0, 1.0), (40.0, -1.0)] {
            let mut d = SketchData::new(SketchPlane::Custom {
                origin: [0.0, 0.0, z],
                normal: UP,
                x: [1.0, 0.0, 0.0],
            });
            let c = d.sk.add_point(100.0, 0.0);
            d.sk.add_circle(c, 4.0);
            d.end = End::UpTo(face_ref(&pipe, wall).unwrap());
            let up = SketchOp::Extrude { depth: way };
            let post = solid(&d, up, &Xform::IDENTITY, &pipe).unwrap();
            // its height over the disc: 40 less the round, integrated
            let n = 20000;
            let want: f64 = (0..n)
                .map(|k| {
                    let y = -4.0 + 8.0 * (k as f64 + 0.5) / n as f64;
                    let wide = 2.0 * (16.0 - y * y).sqrt();
                    wide * (40.0 - (100.0 - y * y).sqrt()) * 8.0 / n as f64
                })
                .sum();
            near(solid_volume(&post), want);
        }
        // a face the outline does not wholly meet is refused, and so is one along the way
        let mut wide = SketchData::new(SketchPlane::Custom {
            origin: [0.0, 0.0, -40.0],
            normal: UP,
            x: [1.0, 0.0, 0.0],
        });
        let c = wide.sk.add_point(100.0, 0.0);
        wide.sk.add_circle(c, 14.0);
        wide.end = End::UpTo(face_ref(&pipe, wall).unwrap());
        assert!(solid(&wide, up, &Xform::IDENTITY, &pipe).is_err());
        let side = part(&start);
        wide.end = End::UpTo(face_ref(&side, facing(&side, [1.0, 0.0, 0.0])).unwrap());
        let e = solid(&wide, up, &Xform::IDENTITY, &side).unwrap_err();
        assert!(e.contains("stands along"), "{e}");
    }

    #[test]
    fn a_hole_and_its_copies_go_with_the_face_and_come_back_from_a_file() {
        use crate::hole::{Fit, HoleKind, HoleSpec, SIZES};
        use crate::pattern::PatternKind;
        let start = block(100.0, 60.0, 10.0);
        let p = part(&start);
        let on = on_face(&p, facing(&p, UP), &Xform::IDENTITY);
        let m6 = SIZES.iter().position(|s| s.name == "M6").unwrap();
        let drilled = |h: f64, depth: Option<f64>| {
            let spec = HoleSpec::standard(HoleKind::Simple, m6, Fit::Normal, depth, 50.0);
            let mut data = spec.sketch(
                Vec3::new(15.0, 15.0, 10.0),
                v3(UP),
                Vec3::new(1.0, 0.0, 0.0),
            );
            data.on = on;
            Geometry::Boolean {
                a: op(block(100.0, 60.0, h)),
                b: op(Geometry::Sketch {
                    data: Arc::new(data),
                    op: crate::hole::OP,
                }),
                op: BoolOp::Subtract,
            }
        };
        let bore = PI * 3.3 * 3.3;
        // through a block that has become thicker than the hole was made for
        near(volume(&drilled(300.0, None)), (6000.0 - bore) * 300.0);
        // its mouth is on the face
        let mouths = |g: &Geometry| -> Vec<f64> {
            crate::hole::notes(g, &Xform::IDENTITY)
                .iter()
                .map(|n| n.mouth.z)
                .collect()
        };
        assert_eq!(mouths(&drilled(10.0, Some(4.0))), [10.0]);
        let deep = drilled(22.0, Some(4.0));
        assert!((mouths(&deep)[0] - 22.0).abs() < 1e-9);
        // three in a row, and one mirrored: all on the face
        let row = Geometry::Pattern {
            base: op(deep.clone()),
            how: crate::pattern::Pattern::new(
                1,
                PatternKind::Linear {
                    dir: [1.0, 0.0, 0.0],
                    step: 20.0,
                    count: 3.0,
                    dir2: [0.0, 1.0, 0.0],
                    step2: 15.0,
                    count2: 1.0,
                },
            ),
        };
        assert_eq!(mouths(&row).len(), 3);
        assert!(mouths(&row).iter().all(|z| (z - 22.0).abs() < 1e-9));
        let one = 6000.0 * 22.0 - volume(&deep);
        near(6000.0 * 22.0 - volume(&row), 3.0 * one);
        let image = Geometry::Pattern {
            base: op(deep),
            how: crate::pattern::Pattern::new(
                1,
                PatternKind::Mirror {
                    point: [50.0, 0.0, 0.0],
                    normal: [1.0, 0.0, 0.0],
                },
            ),
        };
        near(6000.0 * 22.0 - volume(&image), 2.0 * one);
        // saved and read back, a changed block still takes them along
        let mut d = sketch_on(&start, UP, [12.0, 9.0, 0.0], 3.0);
        d.end = End::UpTo(face_ref(&p, facing(&p, [0.0, 0.0, -1.0])).unwrap());
        let g = with(block(40.0, 30.0, 17.0), &d, -1.0, BoolOp::Subtract);
        near(volume(&g), (1200.0 - PI * 9.0) * 17.0);
        let back = crate::doc::through_a_file(&g);
        near(volume(&back), volume(&g));
        assert_eq!(tool_now(&back, 0).unwrap().data.end, d.end);
    }

    #[test]
    fn what_cannot_be_turned_round_as_a_sketch_is_mirrored_as_a_solid() {
        use crate::pattern::PatternKind;
        let start = block(100.0, 60.0, 10.0);
        let p = part(&start);
        let mut d = sketch_on(&start, UP, [12.0, 9.0, 0.0], 3.0);
        d.end = End::UpTo(face_ref(&p, facing(&p, [0.0, 0.0, -1.0])).unwrap());
        let image = Geometry::Pattern {
            base: op(with(start, &d, -1.0, BoolOp::Subtract)),
            how: crate::pattern::Pattern::new(
                1,
                PatternKind::Mirror {
                    point: [50.0, 0.0, 0.0],
                    normal: [1.0, 0.0, 0.0],
                },
            ),
        };
        near(volume(&image), (6000.0 - 2.0 * PI * 9.0) * 10.0);
    }

    /// The block's faces parted along the sketch of `d`.
    fn parted(base: Geometry, d: &SketchData, how: SketchOp) -> Geometry {
        Geometry::Boolean {
            a: op(base),
            b: op(Geometry::Sketch {
                data: Arc::new(d.clone()),
                op: how,
            }),
            op: BoolOp::Imprint,
        }
    }

    #[test]
    fn faces_are_split_along_a_sketch_and_follow_it() {
        let up = [0.0, 0.0, 1.0];
        let base = block(40.0, 30.0, 20.0);
        let d = sketch_on(&base, up, [15.0, 12.0, 20.0], 5.0);
        // the face alone: a disc in it, whatever the block's height
        for h in [20.0, 8.0, 33.0] {
            let g = parted(block(40.0, 30.0, h), &d, SketchOp::Curves);
            let p = part(&g);
            assert_eq!(p.faces.len(), 7, "{h}");
            near(volume(&g), 1200.0 * h);
            let discs = p.faces.iter().filter(|f| {
                f.loops.len() == 1
                    && (f.loops[0].coedges.iter()).all(|ce| (ce.edge.start.z - h).abs() < 1e-9)
                    && f.loops[0].coedges.iter().all(|ce| ce.edge.parting)
            });
            assert_eq!(discs.count(), 1, "{h}");
        }
        // through the body: both ends and nothing else; down to a depth: as the top alone
        let mut through = d.clone();
        through.end = End::Through;
        let deep = SketchOp::Extrude { depth: -4.0 };
        assert_eq!(part(&parted(base.clone(), &through, deep)).faces.len(), 8);
        assert_eq!(part(&parted(base.clone(), &d, deep)).faces.len(), 7);
        // what is made after it keeps them apart: a round, a cut, a draft beside it
        let g = parted(base.clone(), &d, SketchOp::Curves);
        let p = part(&g);
        let edge = (0..p.edges().len())
            .find(|i| {
                let e = &p.edges()[*i];
                e.start.z > 19.0 && e.end.z > 19.0 && !e.parting && e.start.x + e.end.x > 79.0
            })
            .unwrap();
        let round = Geometry::Fillet {
            base: op(g.clone()),
            edge: nurbix_brep::EdgeRef::of(&p, edge),
            size: 3.0,
            size_end: None,
            chamfer: false,
            bevel: None,
            smooth: false,
            chain: false,
            more: Vec::new(),
        };
        assert_eq!(part(&round).faces.len(), 8);
        let hole = sketch_on(&base, up, [32.0, 20.0, 20.0], 2.0);
        let drilled = with(round, &hole, -30.0, BoolOp::Subtract);
        let p = part(&drilled);
        assert_eq!(p.faces.len(), 9);
        let marked = p.edges().iter().filter(|e| e.parting).count();
        assert!(marked > 0);
        // and as a feature repeated along the block
        let row = Geometry::Pattern {
            base: op(parted(block(80.0, 30.0, 20.0), &d, SketchOp::Curves)),
            how: crate::pattern::Pattern::new(
                1,
                crate::pattern::PatternKind::Linear {
                    dir: [1.0, 0.0, 0.0],
                    count: 4.0,
                    step: 15.0,
                    dir2: [0.0, 1.0, 0.0],
                    count2: 1.0,
                    step2: 0.0,
                },
            ),
        };
        assert_eq!(part(&row).faces.len(), 10);
    }

    /// A sketch on the curved face of the rod `g`, touching it at `at`: a circle of radius `r`
    /// that far across and up from there.
    fn sketch_round(g: &Geometry, at: [f64; 3], c: [f64; 2], r: f64) -> SketchData {
        let p = part(g);
        let round = |i: &usize| plane_of(&p, *i).is_none();
        let i = (0..p.faces.len()).find(round).unwrap();
        let mut d = SketchData::new(plane_touching(&p.faces[i], v3(at), None).unwrap());
        let c = d.sk.add_point(c[0], c[1]);
        d.sk.add_circle(c, r);
        d.on = on_any(&p, i, v3(at), &Xform::IDENTITY);
        assert!(d.on.is_some());
        d
    }

    fn round_with(g: Geometry, data: &SketchData, depth: f64, join: BoolOp) -> Geometry {
        Geometry::Boolean {
            a: op(g),
            b: op(Geometry::Sketch {
                data: Arc::new(data.clone()),
                op: SketchOp::Wrap { depth },
            }),
            op: join,
        }
    }

    fn rod(r: f64, h: f64) -> Geometry {
        Geometry::Cylinder { r, h }
    }

    #[test]
    fn a_sketch_wrapped_round_a_face_follows_it() {
        use BoolOp::{Imprint, Subtract, Union};
        let d = sketch_round(&rod(20.0, 60.0), [0.0, 20.0, 30.0], [6.0, 2.0], 4.0);
        // (what stands on it grows wider outwards)
        let want = |r: f64, h: f64| PI * 16.0 * h * (1.0 + h / (2.0 * r));
        for (r, h) in [(20.0, 60.0), (30.0, 45.0), (12.0, 60.0)] {
            let bare = PI * r * r * h;
            for (join, by) in [(Union, 1.5), (Subtract, -1.5)] {
                let g = round_with(rod(r, h), &d, 1.5, join);
                let got = volume(&g) - bare;
                assert!(
                    (got - want(r, by)).abs() < 0.05,
                    "{got}, not {}",
                    want(r, by)
                );
                // where it was drawn: 6 along the round from the place it touches
                let now = tool_now(&g, 0).unwrap().data.plane.frame();
                assert!((now.o - Vec3::new(0.0, r, 30.0)).length() < 1e-9);
            }
            let g = round_with(rod(r, h), &d, 1.5, Imprint);
            assert_eq!(part(&g).faces.len(), 4);
            // saved and read back it is the same
            let back = crate::doc::through_a_file(&round_with(rod(r, h), &d, 1.5, Union));
            assert!((volume(&back) - bare - want(r, 1.5)).abs() < 0.05);
        }
        // a face of it is known by its name: a second on top of the first's
        let g = round_with(rod(20.0, 60.0), &d, 1.5, Union);
        assert!(
            part(&g).names.iter().any(|n| n == "1.t.top0"),
            "{:?}",
            part(&g).names
        );
    }

    #[test]
    fn a_sketch_on_a_curved_face_is_used_flat_too() {
        // a flat milled on a rod and one pin through it, from the plane that touches it
        let mut d = sketch_round(&rod(20.0, 60.0), [0.0, 20.0, 30.0], [0.0, 0.0], 4.0);
        for (r, end) in [(20.0, End::Blind), (15.0, End::Through)] {
            d.end = end;
            let bored = with(rod(r, 60.0), &d, -5.0, BoolOp::Subtract);
            let got = PI * r * r * 60.0 - volume(&bored);
            // (the disc of the pin, less what is missing under the plane)
            let n = 400;
            let under = |x: f64| r - (r * r - x * x).sqrt();
            let chord = |x: f64| 2.0 * (16.0f64 - x * x).max(0.0).sqrt();
            let step = 8.0 / n as f64;
            let sum = |f: &dyn Fn(f64) -> f64| -> f64 {
                (0..n)
                    .map(|i| f(-4.0 + (i as f64 + 0.5) * step) * step)
                    .sum()
            };
            let want = match end {
                End::Through => sum(&|x| chord(x) * 2.0 * (r - under(x))),
                _ => sum(&|x| chord(x) * (5.0 - under(x))),
            };
            assert!((got - want).abs() < 0.2, "{got}, not {want}");
        }
        let mut d = sketch_round(&rod(20.0, 60.0), [0.0, 20.0, 30.0], [0.0, 0.0], 4.0);
        d.sk = nurbix_solver::Sketch::new();
        let q = [[-18.0, -10.0], [18.0, -10.0], [18.0, 10.0], [-18.0, 10.0]];
        let q = q.map(|p| d.sk.add_point(p[0], p[1]));
        for i in 0..4 {
            d.sk.add_line(q[i], q[(i + 1) % 4]);
        }
        let milled = with(rod(20.0, 60.0), &d, -5.0, BoolOp::Subtract);
        let half = (15.0f64 / 20.0).acos();
        let want = 400.0 * (half - half.sin() * half.cos()) * 20.0;
        let got = PI * 400.0 * 60.0 - volume(&milled);
        assert!((got - want).abs() < 0.2, "{got}, not {want}");
    }

    #[test]
    fn a_wrapped_sketch_is_patterned_and_mirrored() {
        use crate::pattern::{Pattern, PatternKind};
        let d = sketch_round(&rod(20.0, 60.0), [20.0, 0.0, 30.0], [6.0, 2.0], 4.0);
        let bare = PI * 400.0 * 60.0;
        for join in [BoolOp::Union, BoolOp::Subtract] {
            let one = round_with(rod(20.0, 60.0), &d, 1.5, join);
            let by = volume(&one) - bare;
            let kinds = [
                (
                    5.0,
                    PatternKind::Circular {
                        point: [0.0; 3],
                        dir: UP,
                        angle: 360.0,
                        count: 5.0,
                    },
                ),
                (
                    2.0,
                    PatternKind::Mirror {
                        point: [0.0; 3],
                        normal: [0.0, 1.0, 0.0],
                    },
                ),
            ];
            for (times, kind) in kinds {
                let all = Geometry::Pattern {
                    base: op(one.clone()),
                    how: Pattern::new(1, kind),
                };
                let got = volume(&all) - bare;
                assert!((got - times * by).abs() < 0.1, "{got}, not {}", times * by);
            }
        }
    }

    #[test]
    fn a_sketch_that_cannot_be_wrapped_says_why() {
        let why = |g: &Geometry| crate::model::build(g).error.unwrap_or_default();
        let on = |r: f64| sketch_round(&rod(20.0, 200.0), [20.0, 0.0, 100.0], [0.0, 0.0], r);
        let big = round_with(rod(20.0, 200.0), &on(63.0), 1.0, BoolOp::Union);
        assert!(
            why(&big).contains("without covering itself"),
            "{}",
            why(&big)
        );
        let deep = round_with(rod(20.0, 200.0), &on(5.0), 25.0, BoolOp::Subtract);
        assert!(why(&deep).contains("bends more sharply"), "{}", why(&deep));
        let mut loose = on(5.0);
        loose.on = None;
        let loose = round_with(rod(20.0, 200.0), &loose, 1.0, BoolOp::Union);
        assert!(why(&loose).contains("lies on none"), "{}", why(&loose));
    }

    #[test]
    fn a_split_that_splits_nothing_says_so() {
        let base = block(40.0, 30.0, 20.0);
        let mut d = sketch_on(&base, [0.0, 0.0, 1.0], [15.0, 12.0, 20.0], 5.0);
        d.sk = nurbix_solver::Sketch::new();
        let (a, b) = (d.sk.add_point(2.0, 2.0), d.sk.add_point(9.0, 9.0));
        d.sk.add_line(a, b);
        let why = |g: &Geometry| crate::model::build(g).error.unwrap_or_default();
        let g = parted(base.clone(), &d, SketchOp::Curves);
        let e = why(&g);
        assert!(e.contains("does not go right across the surface"), "{e}");
        let far = Geometry::Boolean {
            a: op(base),
            b: Arc::new(Operand {
                geom: block(5.0, 5.0, 5.0),
                xf: Xform::translation(Vec3::new(500.0, 0.0, 0.0)),
            }),
            op: BoolOp::Imprint,
        };
        let e = why(&far);
        assert!(e.contains("do not cross"), "{e}");
    }
}
