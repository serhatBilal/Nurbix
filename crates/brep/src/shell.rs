//! Hollow extrusions: inward profile offset plus a boolean cavity.

use crate::boolean::{boolean, BoolError};
use crate::geom::{Frame, Surface};
use crate::hull::hull_part;
use crate::profile::{extrude, Loop2, Profile, ProfileError, Seg2, P2};
use crate::topo::{CoEdge, Edge, Face, Loop, Part};
use nurbix_mesh::csg::BoolOp;
use nurbix_nurbs::Vec3;
use std::sync::Arc;

#[derive(Debug, PartialEq)]
pub enum ShellError {
    /// The solid has faces or edges of a kind the offset construction does not handle.
    NotConvexPlanar,
    /// A face index to open does not exist.
    NoSuchFace,
    Profile(ProfileError),
    /// The wall is so thick that the offset profile collapses.
    TooThick,
    Boolean(BoolError),
}

impl std::fmt::Display for ShellError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            ShellError::Profile(e) => e.fmt(f),
            ShellError::TooThick => f.write_str("wall thickness collapses the profile"),
            ShellError::NotConvexPlanar => f.write_str(
                "only solids bounded by planes, cylinders, spheres and cones (straight or circular edges) can be shelled",
            ),
            ShellError::NoSuchFace => f.write_str("the face to open does not exist"),
            ShellError::Boolean(e) => write!(f, "cavity boolean failed: {e}"),
        }
    }
}

impl std::error::Error for ShellError {}

/// A corner where four surfaces meet: after the offset it becomes two vertices `x` and `y`,
/// `x` on the diagonal faces and `faces_x[2]`, `y` on the diagonal faces and the fourth one.
struct Split {
    x: Vec3,
    y: Vec3,
    faces_x: [usize; 3],
    diag: [usize; 2],
}

fn sub(a: P2, b: P2) -> P2 {
    [a[0] - b[0], a[1] - b[1]]
}

fn dist(a: P2, b: P2) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}

/// An offset segment as an unbounded carrier.
#[derive(Clone, Copy)]
pub(crate) enum Carrier {
    Line { p: P2, d: P2 },
    Circle { c: P2, r: f64 },
}

pub(crate) fn carrier(seg: &Seg2, dist: f64) -> Option<Carrier> {
    match *seg {
        Seg2::Line { a, b } => {
            let d = sub(b, a);
            let l = d[0].hypot(d[1]);
            if l < 1e-12 {
                return None;
            }
            let n = [-d[1] / l, d[0] / l];
            Some(Carrier::Line {
                p: [a[0] + n[0] * dist, a[1] + n[1] * dist],
                d: [d[0] / l, d[1] / l],
            })
        }
        Seg2::Arc { center, r, a0, a1 } => {
            // material is on the left: left of a CCW arc is towards the centre
            let r = if a1 > a0 { r - dist } else { r + dist };
            (r > 1e-9).then_some(Carrier::Circle { c: center, r })
        }
    }
}

pub(crate) fn intersect(a: Carrier, b: Carrier, near: P2) -> Option<P2> {
    let pick = |pts: &[P2]| {
        pts.iter()
            .copied()
            .min_by(|x, y| dist(*x, near).total_cmp(&dist(*y, near)))
    };
    match (a, b) {
        (Carrier::Line { p, d }, Carrier::Line { p: q, d: e }) => {
            let den = d[0] * e[1] - d[1] * e[0];
            if den.abs() < 1e-12 {
                return None;
            }
            let g = sub(q, p);
            let t = (g[0] * e[1] - g[1] * e[0]) / den;
            Some([p[0] + d[0] * t, p[1] + d[1] * t])
        }
        (Carrier::Line { p, d }, Carrier::Circle { c, r })
        | (Carrier::Circle { c, r }, Carrier::Line { p, d }) => {
            let f = sub(p, c);
            let (b, cc) = (f[0] * d[0] + f[1] * d[1], f[0] * f[0] + f[1] * f[1] - r * r);
            // (a line that touches the circle misses it by rounding as often as not, and what
            // it goes in by rounding comes out of the root ten thousand times as large)
            let disc = b * b - cc;
            let touches = 1e-10 * r * r;
            if disc < -touches {
                return None;
            }
            let s = if disc < touches { 0.0 } else { disc.sqrt() };
            pick(&[
                [p[0] + d[0] * (-b - s), p[1] + d[1] * (-b - s)],
                [p[0] + d[0] * (-b + s), p[1] + d[1] * (-b + s)],
            ])
        }
        (Carrier::Circle { c: c0, r: r0 }, Carrier::Circle { c: c1, r: r1 }) => {
            let d = dist(c0, c1);
            let slack = 1e-10 * r0.min(r1);
            if d < 1e-12 || d > r0 + r1 + slack || d < (r0 - r1).abs() - slack {
                return None;
            }
            let x = (d * d + r0 * r0 - r1 * r1) / (2.0 * d);
            let h = r0 * r0 - x * x;
            let h = if h < 1e-10 * r0.min(r1).powi(2) {
                0.0
            } else {
                h.sqrt()
            };
            let u = [(c1[0] - c0[0]) / d, (c1[1] - c0[1]) / d];
            let m = [c0[0] + u[0] * x, c0[1] + u[1] * x];
            pick(&[
                [m[0] - u[1] * h, m[1] + u[0] * h],
                [m[0] + u[1] * h, m[1] - u[0] * h],
            ])
        }
    }
}

/// Offset a closed, consistently oriented loop towards the material (its left side) by `d`.
pub(crate) fn offset_loop(l: &Loop2, d: f64) -> Option<Loop2> {
    let n = l.segs.len();
    let car: Vec<Carrier> = l
        .segs
        .iter()
        .map(|s| carrier(s, d))
        .collect::<Option<_>>()?;
    if n == 1 {
        return match (l.segs[0], car[0]) {
            (Seg2::Arc { center, a0, a1, .. }, Carrier::Circle { r, .. }) => Some(Loop2 {
                segs: vec![Seg2::Arc { center, r, a0, a1 }],
            }),
            _ => None,
        };
    }
    // new vertex at the start of segment i = intersection of carrier i-1 and i
    let verts: Vec<P2> = (0..n)
        .map(|i| {
            let prev = (i + n - 1) % n;
            let orig = l.segs[i].start();
            intersect(car[prev], car[i], orig).or_else(|| match car[i] {
                Carrier::Line { p, d } => {
                    let t = (orig[0] - p[0]) * d[0] + (orig[1] - p[1]) * d[1];
                    Some([p[0] + d[0] * t, p[1] + d[1] * t])
                }
                _ => None,
            })
        })
        .collect::<Option<_>>()?;
    let mut segs = Vec::with_capacity(n);
    for i in 0..n {
        let (a, b) = (verts[i], verts[(i + 1) % n]);
        segs.push(match (l.segs[i], car[i]) {
            (Seg2::Line { a: oa, b: ob }, _) => {
                let (od, nd) = (sub(ob, oa), sub(b, a));
                if od[0] * nd[0] + od[1] * nd[1] <= 1e-12 {
                    return None; // the segment vanished or flipped
                }
                Seg2::Line { a, b }
            }
            (Seg2::Arc { center, a0, a1, .. }, Carrier::Circle { r, .. }) => {
                let ccw = a1 > a0;
                let ang = |p: P2| (p[1] - center[1]).atan2(p[0] - center[0]);
                let (s, mut e) = (ang(a), ang(b));
                // keep the original winding and sweep (≈ unchanged for concentric offsets)
                let want = (a1 - a0).abs();
                let sweep = if ccw { e - s } else { s - e };
                let sweep = sweep.rem_euclid(std::f64::consts::TAU);
                if (sweep - want).abs() > 0.5 && (sweep - want).abs() < std::f64::consts::TAU - 0.5
                {
                    return None;
                }
                let sweep = if (sweep - want).abs() > std::f64::consts::PI {
                    want
                } else {
                    sweep
                };
                e = if ccw { s + sweep } else { s - sweep };
                Seg2::Arc {
                    center,
                    r,
                    a0: s,
                    a1: e,
                }
            }
            _ => return None,
        });
    }
    Some(Loop2 { segs })
}

impl Profile {
    /// The profile shrunk by `d` towards its material (outer boundary moves in, holes grow).
    pub fn offset_inward(&self, d: f64) -> Result<Profile, ShellError> {
        let outer = if self.outer.signed_area() < 0.0 {
            self.outer.reversed()
        } else {
            self.outer.clone()
        };
        let holes = self.holes.iter().map(|h| {
            if h.signed_area() > 0.0 {
                h.reversed()
            } else {
                h.clone()
            }
        });
        let outer = offset_loop(&outer, d).ok_or(ShellError::TooThick)?;
        let holes = holes
            .map(|h| offset_loop(&h, d).ok_or(ShellError::TooThick))
            .collect::<Result<Vec<_>, _>>()?;
        let p = Profile { outer, holes };
        if p.outer.signed_area() <= 1e-9 || p.area() <= 1e-9 {
            return Err(ShellError::TooThick);
        }
        Ok(p)
    }
}

/// Hollow a convex solid bounded by planar faces: walls of `thickness`, with the faces listed in
/// `open` removed (the cavity breaks through them). The cavity is the intersection of the face
/// half-spaces moved inwards by `thickness`.
pub fn shell_convex(part: &Part, thickness: f64, open: &[usize]) -> Result<Part, ShellError> {
    if thickness <= 0.0 || !thickness.is_finite() {
        return Err(ShellError::TooThick);
    }
    if open.iter().any(|&f| f >= part.faces.len()) {
        return Err(ShellError::NoSuchFace);
    }
    let diag = part
        .bounds()
        .map_or(1.0, |(lo, hi)| (hi - lo).length().max(1e-9));
    // face planes `n·p <= off` (outward normals)
    let mut planes: Vec<(Vec3, f64)> = Vec::new();
    for f in &part.faces {
        let Surface::Plane(fr) = &f.surface else {
            return Err(ShellError::NotConvexPlanar);
        };
        let n = fr.z * if f.same_sense { 1.0 } else { -1.0 };
        planes.push((n, n.dot(fr.o)));
    }
    // convexity: every corner of the solid lies on the inner side of every plane
    let eps = 1e-7 * diag;
    for e in part.edges() {
        if !matches!(e.curve, crate::geom::Curve::Line { .. }) {
            return Err(ShellError::NotConvexPlanar);
        }
        for p in [e.start, e.end] {
            if planes.iter().any(|(n, o)| n.dot(p) > o + eps) {
                return Err(ShellError::NotConvexPlanar);
            }
        }
    }
    let cavity_planes: Vec<(Vec3, f64)> = planes
        .iter()
        .enumerate()
        .map(|(i, (n, o))| {
            if open.contains(&i) {
                (*n, o + 0.1 * diag)
            } else {
                (*n, o - thickness)
            }
        })
        .collect();
    let mut corners: Vec<Vec3> = Vec::new();
    let m = cavity_planes.len();
    for i in 0..m {
        for j in i + 1..m {
            for k in j + 1..m {
                let (a, b, c) = (cavity_planes[i], cavity_planes[j], cavity_planes[k]);
                let det = a.0.dot(b.0.cross(c.0));
                if det.abs() < 1e-9 {
                    continue;
                }
                let p = (b.0.cross(c.0) * a.1 + c.0.cross(a.0) * b.1 + a.0.cross(b.0) * c.1)
                    * (1.0 / det);
                if cavity_planes.iter().all(|(n, o)| n.dot(p) <= o + eps) {
                    corners.push(p);
                }
            }
        }
    }
    let cavity = hull_part(&corners, "cavity").ok_or(ShellError::TooThick)?;
    // a cavity thinner than a hair means the walls met
    let (lo, hi) = cavity.bounds().ok_or(ShellError::TooThick)?;
    if (hi - lo).length() < 1e-6 * diag {
        return Err(ShellError::TooThick);
    }
    boolean(part, &cavity, BoolOp::Subtract).map_err(ShellError::Boolean)
}

/// Solve the small dense system `g · x = y` by Gaussian elimination with pivoting.
#[allow(clippy::needless_range_loop)]
fn solve_small(mut g: Vec<Vec<f64>>, mut y: Vec<f64>) -> Option<Vec<f64>> {
    let k = y.len();
    for c in 0..k {
        let piv = (c..k).max_by(|&a, &b| g[a][c].abs().total_cmp(&g[b][c].abs()))?;
        if g[piv][c].abs() < 1e-12 {
            return None;
        }
        g.swap(c, piv);
        y.swap(c, piv);
        for r in c + 1..k {
            let m = g[r][c] / g[c][c];
            for cc in c..k {
                g[r][cc] -= m * g[c][cc];
            }
            y[r] -= m * y[c];
        }
    }
    for c in (0..k).rev() {
        for cc in c + 1..k {
            y[c] -= g[c][cc] * y[cc];
        }
        y[c] /= g[c][c];
    }
    Some(y)
}

/// A face surface seen as a signed distance function (positive outside the material), so that
/// its inward offset is the level set `F = -thickness`.
#[derive(Clone)]
pub(crate) enum Offsetable {
    Plane {
        n: Vec3,
        d: f64,
    },
    Cylinder {
        o: Vec3,
        axis: Vec3,
        r: f64,
        s: f64,
    },
    Sphere {
        c: Vec3,
        r: f64,
        s: f64,
    },
    Cone {
        o: Vec3,
        axis: Vec3,
        r0: f64,
        alpha: f64,
        s: f64,
    },
    /// (`major` below zero: the part across the axis from the tube's middle)
    Torus {
        o: Vec3,
        axis: Vec3,
        major: f64,
        minor: f64,
        s: f64,
    },
    /// Free-form face: signed distance through the closest point on the surface.
    Nurbs {
        surface: Surface,
        s: f64,
    },
    /// Extrusion / revolution / screw face: same distance rule, offset surface fitted over
    /// the face's parameter box.
    Swept {
        surface: Surface,
        s: f64,
    },
}

/// Whether a cone face lies past its apex, or a spindle torus face across its axis: there the
/// surface faces the other way to what the offsets here assume (judged at the boundary vertex
/// farthest from the axis).
fn across_axis(f: &Face) -> bool {
    let frame = match &f.surface {
        Surface::Cone { frame, .. } => frame,
        Surface::Torus {
            frame,
            major,
            minor,
        } if minor > major => frame,
        _ => return false,
    };
    let off = |p: Vec3| {
        let l = frame.local(p);
        l.x.hypot(l.y)
    };
    let far = f
        .loops
        .iter()
        .flat_map(|l| l.coedges.iter())
        .map(|c| c.edge.start)
        .max_by(|a, b| off(*a).total_cmp(&off(*b)));
    let Some(p) = far else { return false };
    let (_, v) = f.surface.inverse(p, None);
    match &f.surface {
        Surface::Cone {
            radius, semi_angle, ..
        } => radius + v * semi_angle.tan() < 0.0,
        Surface::Torus { major, minor, .. } => major + minor * v.cos() < 0.0,
        _ => false,
    }
}

impl Offsetable {
    pub(crate) fn of(f: &Face) -> Option<Offsetable> {
        let across = across_axis(f);
        let sense = if f.same_sense { 1.0 } else { -1.0 };
        Some(match &f.surface {
            Surface::Plane(fr) => {
                let n = fr.z * sense;
                Offsetable::Plane { n, d: n.dot(fr.o) }
            }
            Surface::Cylinder { frame, radius } => Offsetable::Cylinder {
                o: frame.o,
                axis: frame.z,
                r: *radius,
                s: sense,
            },
            Surface::Sphere { frame, radius } => Offsetable::Sphere {
                c: frame.o,
                r: *radius,
                s: sense,
            },
            Surface::Cone { .. } if across => return None,
            Surface::Cone {
                frame,
                radius,
                semi_angle,
            } => Offsetable::Cone {
                o: frame.o,
                axis: frame.z,
                r0: *radius,
                alpha: *semi_angle,
                s: sense,
            },
            Surface::Torus {
                frame,
                major,
                minor,
            } => Offsetable::Torus {
                o: frame.o,
                axis: frame.z,
                major: if across { -*major } else { *major },
                minor: *minor,
                s: if across { -sense } else { sense },
            },
            Surface::Nurbs(_) => Offsetable::Nurbs {
                surface: f.surface.clone(),
                s: sense,
            },
            Surface::Extrusion { .. }
            | Surface::Revolution { .. }
            | Surface::Screw { .. }
            | Surface::Offset { .. } => Offsetable::Swept {
                surface: f.surface.clone(),
                s: sense,
            },
            Surface::Mesh(_) => return None,
        })
    }

    /// Whether it is the part of a torus that lies across its axis from the tube's middle.
    pub(crate) fn across(&self) -> bool {
        matches!(self, Offsetable::Torus { major, .. } if *major < 0.0)
    }

    /// Signed distance (outside positive) and its unit gradient at `p`.
    pub(crate) fn eval(&self, p: Vec3) -> (f64, Vec3) {
        match *self {
            Offsetable::Plane { n, d } => (n.dot(p) - d, n),
            Offsetable::Cylinder { o, axis, r, s } => {
                let rel = p - o;
                let rad = rel - axis * rel.dot(axis);
                let l = rad.length().max(1e-300);
                (s * (l - r), rad * (s / l))
            }
            Offsetable::Sphere { c, r, s } => {
                let rel = p - c;
                let l = rel.length().max(1e-300);
                (s * (l - r), rel * (s / l))
            }
            Offsetable::Cone {
                o,
                axis,
                r0,
                alpha,
                s,
            } => {
                let rel = p - o;
                let z = rel.dot(axis);
                let rad = rel - axis * z;
                let l = rad.length().max(1e-300);
                let (sa, ca) = alpha.sin_cos();
                (
                    s * (l - r0 - z * alpha.tan()) * ca,
                    (rad * (ca / l) - axis * sa) * s,
                )
            }
            Offsetable::Nurbs { ref surface, s } | Offsetable::Swept { ref surface, s } => {
                // near the face boundary the inner corner can lie beyond the patch: measure to
                // the surface continued past its domain
                let (u, v) = surface.inverse_extended(p, None);
                let n = surface.normal(u, v) * s;
                ((p - surface.point(u, v)).dot(n), n)
            }
            Offsetable::Torus {
                o,
                axis,
                major,
                minor,
                s,
            } => {
                let rel = p - o;
                let z = rel.dot(axis);
                let rad = rel - axis * z;
                let rho = rad.length().max(1e-300);
                let (dr, dz) = (rho - major, z);
                let l = dr.hypot(dz).max(1e-300);
                (
                    s * (l - minor),
                    (rad * (dr / (l * rho)) + axis * (dz / l)) * s,
                )
            }
        }
    }

    /// The face surface moved inwards by `t` (and whether it still exists).
    pub(crate) fn moved(&self, f: &Face, t: f64) -> Option<Surface> {
        Some(match (self, &f.surface) {
            (Offsetable::Plane { n, .. }, Surface::Plane(fr)) => Surface::Plane(Frame {
                o: fr.o - *n * t,
                ..*fr
            }),
            (Offsetable::Cylinder { r, s, .. }, Surface::Cylinder { frame, .. }) => {
                let nr = r - s * t;
                (nr > 1e-9).then_some(Surface::Cylinder {
                    frame: *frame,
                    radius: nr,
                })?
            }
            (Offsetable::Sphere { r, s, .. }, Surface::Sphere { frame, .. }) => {
                let nr = r - s * t;
                (nr > 1e-9).then_some(Surface::Sphere {
                    frame: *frame,
                    radius: nr,
                })?
            }
            (
                Offsetable::Cone { r0, alpha, s, .. },
                Surface::Cone {
                    frame, semi_angle, ..
                },
            ) => Surface::Cone {
                frame: *frame,
                radius: r0 - s * t / alpha.cos(),
                semi_angle: *semi_angle,
            },
            (
                Offsetable::Torus {
                    minor, s, major: m, ..
                },
                Surface::Torus { frame, major, .. },
            ) => {
                let nm = minor - s * t;
                // (what lies across the axis is gone once the tube no longer reaches it)
                let least = if *m < 0.0 { *major } else { 0.0 };
                (nm > least + 1e-9).then_some(Surface::Torus {
                    frame: *frame,
                    major: *major,
                    minor: nm,
                })?
            }
            (Offsetable::Nurbs { surface, s } | Offsetable::Swept { surface, s }, _) => {
                // the exact parallel surface; it exists while it does not fold over itself
                // within the face (offset beyond the radius of curvature on the concave side)
                let (mut lo, mut hi) = ([f64::MAX; 2], [f64::MIN; 2]);
                let mut hint = None;
                for l in &f.loops {
                    for q in l.polyline(1e-2) {
                        let uv = surface.inverse(q, hint);
                        hint = Some(uv);
                        for (k, c) in [uv.0, uv.1].into_iter().enumerate() {
                            lo[k] = lo[k].min(c);
                            hi[k] = hi[k].max(c);
                        }
                    }
                }
                if lo[0] > hi[0] || hi[0] - lo[0] < 1e-9 || hi[1] - lo[1] < 1e-9 {
                    return None;
                }
                let off = Surface::Offset {
                    base: Arc::new(surface.clone()),
                    d: -s * t,
                };
                let (hu, hv) = ((hi[0] - lo[0]) * 1e-4, (hi[1] - lo[1]) * 1e-4);
                let areas = |i: i32, j: i32| {
                    let u = lo[0] + (hi[0] - lo[0]) * f64::from(i) / 10.0;
                    let v = lo[1] + (hi[1] - lo[1]) * f64::from(j) / 10.0;
                    let n = surface.normal(u, v);
                    [surface, &off].map(|sf| {
                        let su = sf.point(u + hu, v) - sf.point(u, v);
                        let sv = sf.point(u, v + hv) - sf.point(u, v);
                        su.cross(sv).dot(n)
                    })
                };
                let all: Vec<[f64; 2]> = (0..=10)
                    .flat_map(|i| (0..=10).map(move |j| (i, j)))
                    .map(|(i, j)| areas(i, j))
                    .collect();
                // (a side that is a single point has no area to tell by)
                let least = all.iter().fold(0.0f64, |a, x| a.max(x[0].abs())) * 1e-4;
                if (all.iter()).any(|[own, off]| own.abs() > least && off / own < 0.05) {
                    return None;
                }
                off
            }
            _ => return None,
        })
    }
}

/// Hollow any solid bounded by planes, cylinders, spheres and cones (straight or circular
/// edges): every face surface moves inwards by `thickness`, the inner vertices are the
/// intersections of the moved surfaces (found by Newton iteration from the old vertex) and the
/// inner faces (turned inside out) are added to the solid. A face listed in `open` is removed
/// from the cavity: it keeps its outline and gets the inner outline as a hole, so the cavity
/// opens there.
///
/// The result is checked (closed, positive volume, no inner face turned inside out), so a wall
/// too thick for the shape reports [`ShellError::TooThick`].
pub fn shell_planar(part: &Part, thickness: f64, open: &[usize]) -> Result<Part, ShellError> {
    if thickness <= 0.0 || !thickness.is_finite() {
        return Err(ShellError::TooThick);
    }
    if open.iter().any(|&f| f >= part.faces.len()) {
        return Err(ShellError::NoSuchFace);
    }
    // faces that turn inside out in the offset (narrower than the wall) vanish from the inner
    // shell like the ones whose surface vanishes; each round may uncover more of them
    let mut forced: std::collections::HashSet<usize> = Default::default();
    for _ in 0..6 {
        match shell_offset(part, thickness, open, &forced)? {
            Attempt::Done(out) => return Ok(out),
            Attempt::Collapse(faces) => {
                let before = forced.len();
                forced.extend(faces);
                if forced.len() == before {
                    break;
                }
            }
        }
    }
    Err(ShellError::TooThick)
}

/// Outcome of one offset construction: the shell, or the faces whose inner copy came out
/// turned inside out (to be dropped in the next round).
enum Attempt {
    Done(Part),
    Collapse(Vec<usize>),
}

fn shell_offset(
    part: &Part,
    thickness: f64,
    open: &[usize],
    forced: &std::collections::HashSet<usize>,
) -> Result<Attempt, ShellError> {
    let diag = part
        .bounds()
        .map_or(1.0, |(lo, hi)| (hi - lo).length().max(1e-9));
    let tol = 1e-7 * diag;
    let surfs: Vec<Offsetable> = part
        .faces
        .iter()
        .map(|f| Offsetable::of(f).ok_or(ShellError::NotConvexPlanar))
        .collect::<Result<_, _>>()?;
    // a face whose offset vanishes (a convex fillet or blend thinner than the wall) is dropped
    // from the inner shell: its neighbours meet directly there
    let removed: std::collections::HashSet<usize> = part
        .faces
        .iter()
        .enumerate()
        .filter(|(fi, f)| {
            !open.contains(fi) && (forced.contains(fi) || surfs[*fi].moved(f, thickness).is_none())
        })
        .map(|(fi, _)| fi)
        .collect();
    // vertices and the faces meeting at each
    let mut verts: Vec<Vec3> = Vec::new();
    let mut at: Vec<Vec<usize>> = Vec::new();
    let find = |verts: &mut Vec<Vec3>, at: &mut Vec<Vec<usize>>, p: Vec3| {
        if let Some(i) = verts.iter().position(|q| (*q - p).length() < tol) {
            return i;
        }
        verts.push(p);
        at.push(Vec::new());
        verts.len() - 1
    };
    let mut edge_faces: std::collections::HashMap<*const Edge, Vec<usize>> = Default::default();
    for (fi, f) in part.faces.iter().enumerate() {
        for l in &f.loops {
            for ce in &l.coedges {
                let faces_at = edge_faces.entry(Arc::as_ptr(&ce.edge)).or_default();
                if !faces_at.contains(&fi) {
                    faces_at.push(fi);
                }
                for p in [ce.edge.start, ce.edge.end] {
                    let v = find(&mut verts, &mut at, p);
                    if !at[v].contains(&fi) {
                        at[v].push(fi);
                    }
                }
            }
        }
    }
    // ---- collapse plan for the removed faces ----
    // vertex classes (union-find over `verts`), edges that vanish, and pairs of edges that
    // become one inner edge (the two long sides of a strip): secondary → (primary, flipped)
    let vert_at = |p: Vec3| verts.iter().position(|q| (*q - p).length() < tol);
    let mut parent: Vec<usize> = (0..verts.len()).collect();
    fn root_of(parent: &mut [usize], mut x: usize) -> usize {
        while parent[x] != x {
            parent[x] = parent[parent[x]];
            x = parent[x];
        }
        x
    }
    let union = |parent: &mut Vec<usize>, a: usize, b: usize| {
        let (ra, rb) = (root_of(parent, a), root_of(parent, b));
        if ra != rb {
            parent[rb.max(ra)] = rb.min(ra);
        }
    };
    let mut dropped: std::collections::HashSet<*const Edge> = Default::default();
    let mut alias: std::collections::HashMap<*const Edge, (*const Edge, bool)> = Default::default();
    let mut removed_sorted: Vec<usize> = removed.iter().copied().collect();
    removed_sorted.sort_unstable();
    for &r in &removed_sorted {
        let f = &part.faces[r];
        if f.loops.len() != 1 {
            return Err(ShellError::TooThick);
        }
        let cos = &f.loops[0].coedges;
        let mut times: std::collections::HashMap<*const Edge, usize> = Default::default();
        for ce in cos {
            *times.entry(Arc::as_ptr(&ce.edge)).or_default() += 1;
        }
        // seams (edges the face uses twice) belong to the face alone
        let mut seq: Vec<&CoEdge> = Vec::new();
        for ce in cos {
            let key = Arc::as_ptr(&ce.edge);
            if times[&key] > 1 {
                dropped.insert(key);
            } else {
                seq.push(ce);
            }
        }
        let end_vertices = |ce: &CoEdge| -> Result<(usize, usize), ShellError> {
            Ok((
                vert_at(ce.edge.start).ok_or(ShellError::NotConvexPlanar)?,
                vert_at(ce.edge.end).ok_or(ShellError::NotConvexPlanar)?,
            ))
        };
        let length = |ce: &CoEdge| -> f64 {
            ce.edge
                .polyline(diag * 2e-4)
                .windows(2)
                .map(|w| (w[1] - w[0]).length())
                .sum()
        };
        let keep: Option<(usize, usize)> = match seq.len() {
            2 => Some((0, 1)),
            3 => {
                // a strip that ends in a point: its two long sides survive as one edge, the
                // short third side collapses
                let lens = [length(seq[0]), length(seq[1]), length(seq[2])];
                let short = (0..3)
                    .min_by(|&a, &b| lens[a].total_cmp(&lens[b]))
                    .unwrap_or(0);
                let sides: Vec<usize> = (0..3).filter(|&k| k != short).collect();
                Some((sides[0], sides[1]))
            }
            4 => {
                let (l0, l1) = (
                    length(seq[0]) + length(seq[2]),
                    length(seq[1]) + length(seq[3]),
                );
                Some(if l0 >= l1 { (0, 2) } else { (1, 3) })
            }
            _ => return Err(ShellError::TooThick),
        };
        for (k, ce) in seq.iter().enumerate() {
            let is_kept = keep.is_some_and(|(a, b)| k == a || k == b);
            if !is_kept {
                dropped.insert(Arc::as_ptr(&ce.edge));
                let (a, b) = end_vertices(ce)?;
                union(&mut parent, a, b);
            }
        }
        if let Some((ka, kb)) = keep {
            let (ea, eb) = (seq[ka], seq[kb]);
            if edge_faces[&Arc::as_ptr(&ea.edge)]
                .iter()
                .any(|f| removed.contains(f) && *f != r)
                || edge_faces[&Arc::as_ptr(&eb.edge)]
                    .iter()
                    .any(|f| removed.contains(f) && *f != r)
            {
                return Err(ShellError::TooThick);
            }
            // two closed sides (a collar around a hole) unite at their single vertices
            let (a0, a1) = end_vertices(ea)?;
            let (b0, b1) = end_vertices(eb)?;
            if a0 == a1 && b0 == b1 {
                union(&mut parent, a0, b0);
            }
            // the strip's sides run against each other in the face's loop
            alias.insert(
                Arc::as_ptr(&eb.edge),
                (Arc::as_ptr(&ea.edge), ea.forward == eb.forward),
            );
        }
    }
    let root: Vec<usize> = (0..verts.len()).map(|i| root_of(&mut parent, i)).collect();
    let vertex_of = |p: Vec3| {
        verts
            .iter()
            .position(|q| (*q - p).length() < tol)
            .map(|i| root[i])
    };
    // faces around each vertex class, without the removed ones
    let mut class_at: Vec<Vec<usize>> = vec![Vec::new(); verts.len()];
    for (vi, faces) in at.iter().enumerate() {
        for &f in faces {
            if !removed.contains(&f) && !class_at[root[vi]].contains(&f) {
                class_at[root[vi]].push(f);
            }
        }
    }
    let mut class_pos: Vec<Vec3> = verts.clone();
    {
        let mut count = vec![0usize; verts.len()];
        let mut sum = vec![Vec3::ZERO; verts.len()];
        for (vi, p) in verts.iter().enumerate() {
            sum[root[vi]] += *p;
            count[root[vi]] += 1;
        }
        for vi in 0..verts.len() {
            if count[vi] > 0 {
                class_pos[vi] = sum[vi] / count[vi] as f64;
            }
        }
    }
    // inner vertex: Newton on the moved surfaces around it (coincident surfaces count once)
    let target = |f: usize| if open.contains(&f) { 0.0 } else { -thickness };
    let newton = |p0: Vec3, uniq: &[usize]| -> Result<Vec3, ShellError> {
        let mut p = p0;
        for _ in 0..40 {
            // minimum-norm step towards F_i(p) = target_i for the (up to three) surfaces
            let rows: Vec<(f64, Vec3)> = uniq
                .iter()
                .map(|&f| {
                    let (val, g) = surfs[f].eval(p);
                    (target(f) - val, g)
                })
                .collect();
            let k = rows.len();
            // Gram matrix G = N Nᵀ (k × k), solve G y = r, step = Nᵀ y
            let mut g = vec![vec![0.0; k]; k];
            for i in 0..k {
                for j in 0..k {
                    g[i][j] = rows[i].1.dot(rows[j].1);
                }
            }
            let y: Vec<f64> = rows.iter().map(|r| r.0).collect();
            // tangent-continuous neighbours have parallel normals (singular Gram matrix): a
            // small ridge gives the minimum-norm solution of the consistent system
            let ridged = |eps: f64| {
                let mut gr = g.clone();
                for (i, row) in gr.iter_mut().enumerate() {
                    row[i] += eps;
                }
                gr
            };
            let Some(y) = solve_small(g.clone(), y.clone())
                .or_else(|| solve_small(ridged(1e-9), y.clone()))
                .or_else(|| solve_small(ridged(1e-6), y))
            else {
                return Err(ShellError::NotConvexPlanar);
            };
            let mut step = rows
                .iter()
                .zip(&y)
                .fold(Vec3::ZERO, |a, ((_, grad), yy)| a + *grad * *yy);
            // nearly dependent normals throw the step far away: keep it within a few walls and
            // back off while the residual grows
            let reach = 3.0 * thickness;
            if step.length() > reach {
                step = step * (reach / step.length());
            }
            let residual = |q: Vec3| {
                uniq.iter()
                    .map(|&f| (target(f) - surfs[f].eval(q).0).powi(2))
                    .sum::<f64>()
            };
            let before = residual(p);
            let mut k = 1.0;
            for _ in 0..8 {
                if residual(p + step * k) <= before * (1.0 + 1e-9) {
                    break;
                }
                k *= 0.5;
            }
            p += step * k;
            if (step * k).length() < 1e-12 * diag {
                break;
            }
        }
        // refitted free-form offsets only match their surfaces to a part of the wall
        let slack = 0.1 * thickness;
        let worst = uniq
            .iter()
            .map(|&f| (surfs[f].eval(p).0 - target(f)).abs())
            .fold(0.0, f64::max);
        if worst > slack {
            return Err(ShellError::NotConvexPlanar);
        }
        Ok(p)
    };
    // faces sharing an edge that ends at each vertex class
    let partner: std::collections::HashMap<*const Edge, *const Edge> =
        alias.iter().map(|(sec, (prim, _))| (*prim, *sec)).collect();
    let mut adjacent_at: std::collections::HashMap<usize, Vec<(usize, usize)>> = Default::default();
    {
        let mut seen: std::collections::HashSet<*const Edge> = Default::default();
        for f in &part.faces {
            for l in &f.loops {
                for ce in &l.coedges {
                    let key = Arc::as_ptr(&ce.edge);
                    if !seen.insert(key) || dropped.contains(&key) || alias.contains_key(&key) {
                        continue;
                    }
                    let mut fs: Vec<usize> = edge_faces[&key]
                        .iter()
                        .copied()
                        .filter(|f| !removed.contains(f))
                        .collect();
                    if let Some(sec) = partner.get(&key) {
                        fs.extend(
                            edge_faces[sec]
                                .iter()
                                .copied()
                                .filter(|f| !removed.contains(f)),
                        );
                    }
                    if fs.len() != 2 {
                        continue;
                    }
                    for pt in [ce.edge.start, ce.edge.end] {
                        if let Some(vi) = vertex_of(pt) {
                            adjacent_at.entry(vi).or_default().push((fs[0], fs[1]));
                        }
                    }
                }
            }
        }
    }
    let mut inner: Vec<Vec3> = vec![Vec3::ZERO; verts.len()];
    let mut splits: std::collections::HashMap<usize, Split> = Default::default();
    for vi in 0..verts.len() {
        if root[vi] != vi {
            continue;
        }
        let faces = &class_at[vi];
        let p0 = class_pos[vi];
        let mut uniq: Vec<usize> = Vec::new();
        for &f in faces {
            let dup = uniq.iter().any(|&g| {
                crate::fillet::same_surface(
                    &part.faces[g].surface,
                    &part.faces[f].surface,
                    1e-6 * diag,
                ) && open.contains(&g) == open.contains(&f)
            });
            if !dup {
                uniq.push(f);
            }
        }
        // faces that join tangentially here (same normal) have offsets that coincide to first
        // order: one of them stands for the group, otherwise the system is singular and a
        // smooth transition looks like a corner where four surfaces fail to meet
        let normal_at = |f: usize| surfs[f].eval(p0).1;
        let mut reps: Vec<usize> = Vec::new();
        for &f in &uniq {
            let n = normal_at(f);
            let tangent = reps.iter().any(|&g| {
                let m = normal_at(g);
                n.cross(m).length() < 0.02
                    && n.dot(m) > 0.0
                    && open.contains(&g) == open.contains(&f)
            });
            if !tangent {
                reps.push(f);
            }
        }
        // the reduced system first; where it has no solution nearby (a degenerate corner), all
        // surfaces as they are
        if reps.len() < uniq.len() && reps.len() >= 2 {
            if let Ok(p) = newton(p0, &reps) {
                let worst = reps
                    .iter()
                    .map(|&f| (surfs[f].eval(p).0 - target(f)).abs())
                    .fold(0.0, f64::max);
                if worst <= 1e-4 * thickness {
                    inner[vi] = p;
                    continue;
                }
            }
        }
        // where four or more surfaces meet, an approximate common point is not good enough
        // (it bends the edges into each other): unless they truly meet, the corner is split
        let strict = uniq.len() >= 4;
        let solved = newton(p0, &uniq).and_then(|p| {
            let worst = uniq
                .iter()
                .map(|&f| (surfs[f].eval(p).0 - target(f)).abs())
                .fold(0.0, f64::max);
            if strict && worst > 1e-4 * thickness {
                Err(ShellError::NotConvexPlanar)
            } else {
                Ok(p)
            }
        });
        match solved {
            Ok(p) => inner[vi] = p,
            Err(e) => {
                // four surfaces cannot meet in one point: the corner opens up into two inner
                // vertices joined by a short new edge along two opposite faces
                let pairs = adjacent_at.get(&vi).cloned().unwrap_or_default();
                let split = (uniq.len() == 4 && uniq.iter().all(|f| !open.contains(f)))
                    .then(|| {
                        let adj = |x: usize, y: usize| {
                            pairs
                                .iter()
                                .any(|&(p, q)| (p, q) == (x, y) || (p, q) == (y, x))
                        };
                        // opposite faces do not share an edge here
                        let mut best: Option<Split> = None;
                        for (i, &da) in uniq.iter().enumerate() {
                            for &dc in uniq.iter().skip(i + 1) {
                                if adj(da, dc) {
                                    continue;
                                }
                                let others: Vec<usize> = uniq
                                    .iter()
                                    .copied()
                                    .filter(|&f| f != da && f != dc)
                                    .collect();
                                let (o1, o2) = (others[0], others[1]);
                                let (Ok(x), Ok(y)) =
                                    (newton(p0, &[da, dc, o1]), newton(p0, &[da, dc, o2]))
                                else {
                                    continue;
                                };
                                // each inner vertex must lie inside the offset of the face it
                                // does not touch
                                let inside = |p: Vec3, f: usize| {
                                    surfs[f].eval(p).0 - target(f) <= 0.02 * thickness
                                };
                                if inside(x, o2) && inside(y, o1) {
                                    let cand = Split {
                                        x,
                                        y,
                                        faces_x: [da, dc, o1],
                                        diag: [da, dc],
                                    };
                                    if best
                                        .as_ref()
                                        .is_none_or(|b| (b.x - b.y).length() < (x - y).length())
                                    {
                                        best = Some(cand);
                                    }
                                }
                            }
                        }
                        best
                    })
                    .flatten();
                match split {
                    Some(sp) => {
                        splits.insert(vi, sp);
                        inner[vi] = p0;
                    }
                    // no valid split: the best common point, if it is close enough
                    None if strict => inner[vi] = newton(p0, &uniq)?,
                    None => return Err(e),
                }
            }
        }
    }
    // inner copy of every edge
    let mut inner_edge: std::collections::HashMap<*const Edge, Arc<Edge>> = Default::default();
    // the surviving faces on both sides of an edge (a strip's two sides count as one edge)
    let inner_faces_of = |key: *const Edge| -> Vec<usize> {
        let mut fs: Vec<usize> = edge_faces[&key]
            .iter()
            .copied()
            .filter(|f| !removed.contains(f))
            .collect();
        let other = alias
            .get(&key)
            .map(|a| a.0)
            .or_else(|| partner.get(&key).copied());
        if let Some(o) = other {
            fs.extend(
                edge_faces[&o]
                    .iter()
                    .copied()
                    .filter(|f| !removed.contains(f)),
            );
        }
        fs
    };
    // where an edge ends after the offset (a split corner has two candidates)
    let endpoint = |e: &Arc<Edge>, p: Vec3| -> Result<Vec3, ShellError> {
        let vi = vertex_of(p).ok_or(ShellError::NotConvexPlanar)?;
        Ok(match splits.get(&vi) {
            Some(sp) => {
                let fs = inner_faces_of(Arc::as_ptr(e));
                if fs.iter().all(|f| sp.faces_x.contains(f)) {
                    sp.x
                } else {
                    sp.y
                }
            }
            None => inner[vi],
        })
    };
    // the new edge of every split corner, along the two diagonal faces
    let mut bridges: std::collections::HashMap<usize, Arc<Edge>> = Default::default();
    for (&vi, sp) in &splits {
        let steps = 6;
        let mut pts = vec![sp.x];
        for k in 1..steps {
            let q = sp.x + (sp.y - sp.x) * (k as f64 / steps as f64);
            pts.push(newton(q, &sp.diag).unwrap_or(q));
        }
        pts.push(sp.y);
        bridges.insert(
            vi,
            Arc::new(Edge::new(
                crate::geom::Curve::Polyline(Arc::new(pts)),
                sp.x,
                sp.y,
                true,
            )),
        );
    }
    for f in &part.faces {
        for l in &f.loops {
            for ce in &l.coedges {
                let key = Arc::as_ptr(&ce.edge);
                if inner_edge.contains_key(&key)
                    || dropped.contains(&key)
                    || alias.contains_key(&key)
                {
                    continue;
                }
                let (a, b) = (
                    endpoint(&ce.edge, ce.edge.start)?,
                    endpoint(&ce.edge, ce.edge.end)?,
                );
                let outer = ce.edge.end - ce.edge.start;
                // an edge whose inner copy runs backwards has collapsed: the wall is too thick
                // for the feature (the offset surfaces cross before they reach the corner)
                if outer.length() > 4.0 * thickness
                    && (b - a).dot(outer) < 0.0
                    && vertex_of(ce.edge.start) != vertex_of(ce.edge.end)
                {
                    return Err(ShellError::TooThick);
                }
                let curve = match &ce.edge.curve {
                    crate::geom::Curve::Line { .. } => {
                        crate::geom::Curve::Line { o: a, dir: b - a }
                    }
                    crate::geom::Curve::Circle { frame, .. } => {
                        // the circle keeps its axis; centre and radius follow the new end points
                        let axis = frame.z;
                        let centre = frame.o + axis * ((a - frame.o).dot(axis));
                        let radius = (a - centre).length();
                        let centre_b = frame.o + axis * ((b - frame.o).dot(axis));
                        let closed = (ce.edge.start - ce.edge.end).length() < tol;
                        let exact = radius > 1e-9
                            && (centre - centre_b).length() <= 1e-6 * diag
                            && ((b - centre).length() - radius).abs() <= 1e-6 * diag
                            && !(closed && (a - b).length() > 1e-6 * diag);
                        if exact {
                            crate::geom::Curve::Circle {
                                frame: Frame {
                                    o: centre,
                                    ..*frame
                                },
                                radius,
                            }
                        } else {
                            // end vertices that only fit the offset surfaces approximately: a
                            // spiral between them (angles of the old arc, radius and height
                            // blended from one end to the other)
                            let mut pts = ce.edge.polyline(diag * 2e-4);
                            let n = pts.len();
                            let rel = |q: Vec3| {
                                let d = q - frame.o;
                                (d.dot(axis), d - axis * d.dot(axis))
                            };
                            let (za, ra) = rel(a);
                            let (zb, rb) = rel(b);
                            let (ra_len, rb_len) = (ra.length(), rb.length());
                            for (k, q) in pts.iter_mut().enumerate() {
                                let f = if n > 1 {
                                    k as f64 / (n - 1) as f64
                                } else {
                                    0.0
                                };
                                let (_, rad) = rel(*q);
                                let dir = rad * (1.0 / rad.length().max(1e-300));
                                let r = ra_len + (rb_len - ra_len) * f;
                                let z = za + (zb - za) * f;
                                *q = frame.o + axis * z + dir * r;
                            }
                            if n > 1 {
                                pts[0] = a;
                                pts[n - 1] = b;
                            }
                            crate::geom::Curve::Polyline(Arc::new(pts))
                        }
                    }
                    _ => {
                        // free-form edge: trace the intersection of the moved neighbour
                        // surfaces by Newton from sample points of the old edge
                        let adj = inner_faces_of(key);
                        let mut uniq: Vec<usize> = Vec::new();
                        for f in adj {
                            if !uniq.iter().any(|&g| {
                                crate::fillet::same_surface(
                                    &part.faces[g].surface,
                                    &part.faces[f].surface,
                                    1e-6 * diag,
                                )
                            }) {
                                uniq.push(f);
                            }
                        }
                        let old = ce.edge.polyline(diag * 2e-4);
                        let last = old.len().saturating_sub(1);
                        // a tangent (smooth) edge: both offsets coincide along it, so the
                        // inner edge is the old one moved along the common normal
                        if uniq.len() == 2 {
                            let mid = old[last / 2];
                            let (g1, g2) = (surfs[uniq[0]].eval(mid).1, surfs[uniq[1]].eval(mid).1);
                            if g1.cross(g2).length() < 0.02 && g1.dot(g2) > 0.0 {
                                uniq.truncate(1);
                            }
                        }
                        // the old samples morphed so that the ends meet the inner vertices (a
                        // third surface can move them a long way along the edge), then pulled
                        // onto the moved neighbour surfaces
                        let mut cum = vec![0.0];
                        for w in old.windows(2) {
                            cum.push(cum.last().copied().unwrap_or(0.0) + (w[1] - w[0]).length());
                        }
                        let total = cum.last().copied().unwrap_or(1.0).max(1e-300);
                        let (shift_a, shift_b) = (a - old[0], b - old[last]);
                        let guess = |k: usize| {
                            let f = cum[k] / total;
                            old[k] + shift_a * (1.0 - f) + shift_b * f
                        };
                        // pulled points keep their order along the edge: one that lands behind
                        // its predecessor (or on it, or past the end) would fold the boundary
                        // back on itself, so it is left out. Where the old edge runs steadily
                        // along its chord the new one must do so along its own chord; round
                        // edges compare against the guesses instead.
                        let along = |q: Vec3, p0: Vec3, p1: Vec3| {
                            let d = p1 - p0;
                            (q - p0).dot(d) / d.dot(d).max(1e-300)
                        };
                        let chordwise = (old[last] - old[0]).length() > 1e-9 * diag
                            && old.windows(2).all(|w| {
                                along(w[1], old[0], old[last]) > along(w[0], old[0], old[last])
                            })
                            && (b - a).length() > 1e-9 * diag;
                        // a point of the new curve in the plane across the old edge at a
                        // sample: Newton on the two moved surfaces and that plane together,
                        // so the point cannot slide along the curve (past a corner, or onto
                        // its neighbour's place)
                        let slice = |o: Vec3, n: Vec3| -> Option<Vec3> {
                            if uniq.len() != 2 {
                                return None;
                            }
                            let mut p = o;
                            for _ in 0..30 {
                                let (v1, g1) = surfs[uniq[0]].eval(p);
                                let (v2, g2) = surfs[uniq[1]].eval(p);
                                let r = vec![
                                    target(uniq[0]) - v1,
                                    target(uniq[1]) - v2,
                                    -(p - o).dot(n),
                                ];
                                let m = vec![
                                    vec![g1.x, g1.y, g1.z],
                                    vec![g2.x, g2.y, g2.z],
                                    vec![n.x, n.y, n.z],
                                ];
                                let d = solve_small(m, r)?;
                                let mut step = Vec3::new(d[0], d[1], d[2]);
                                let reach = 3.0 * thickness;
                                if step.length() > reach {
                                    step = step * (reach / step.length());
                                }
                                p += step;
                                if step.length() < 1e-10 * diag {
                                    break;
                                }
                            }
                            let res = uniq
                                .iter()
                                .map(|&f| (surfs[f].eval(p).0 - target(f)).abs())
                                .fold(0.0, f64::max);
                            (res <= 0.02 * thickness && (p - o).length() < 6.0 * thickness)
                                .then_some(p)
                        };
                        let mut pts = vec![a];
                        let mut prev_guess = guess(0);
                        let mut prev_t = 0.0;
                        for k in 1..last {
                            let across = old[k + 1] - old[k - 1];
                            let pulled =
                                slice(guess(k), across * (1.0 / across.length().max(1e-300)))
                                    .ok_or(ShellError::NotConvexPlanar)
                                    .or_else(|_| newton(guess(k), &uniq));
                            let Ok(q) = pulled else {
                                continue;
                            };
                            let g = guess(k);
                            let from = pts[pts.len() - 1];
                            let t = along(q, a, b);
                            let ordered = if chordwise {
                                t > prev_t && t < 1.0
                            } else {
                                (q - from).dot(g - prev_guess) > 0.0
                                    && (b - q).dot(guess(last) - g) > 0.0
                            };
                            if (q - from).length() > 1e-7 * diag && ordered {
                                pts.push(q);
                                prev_guess = g;
                                prev_t = t;
                            }
                        }
                        pts.push(b);
                        crate::geom::Curve::Polyline(Arc::new(pts))
                    }
                };
                // polylines are stored from `a` to `b`; only the exact circle keeps the old
                // edge's sense along its (unchanged) frame
                let same_sense = match &curve {
                    crate::geom::Curve::Circle { .. } => ce.edge.same_sense(),
                    _ => true,
                };
                inner_edge.insert(key, Arc::new(Edge::new(curve, a, b, same_sense)));
            }
        }
    }
    let mut faces: Vec<Face> = Vec::new();
    // the open faces' inner outlines, in the faces' own planes
    let mut mouths: Vec<Face> = Vec::new();
    // (original face, its inner copy in `faces`)
    let mut inner_of: Vec<(usize, usize)> = Vec::new();
    for (fi, f) in part.faces.iter().enumerate() {
        if removed.contains(&fi) {
            // nothing is left of it inside: the outer face stays alone
            faces.push(f.clone());
            continue;
        }
        // the inner face: the surface moved in, turned inside out
        let inner_loops: Vec<Loop> = f
            .loops
            .iter()
            .map(|l| {
                // inner copies in the original order, with the new edge of a split corner
                // inserted where the loop turns round it
                let kept: Vec<&CoEdge> = l
                    .coedges
                    .iter()
                    .filter(|ce| !dropped.contains(&Arc::as_ptr(&ce.edge)))
                    .collect();
                let m = kept.len();
                let mut seq: Vec<CoEdge> = Vec::with_capacity(m + 2);
                for (i, ce) in kept.iter().enumerate() {
                    let key = Arc::as_ptr(&ce.edge);
                    let (prim, flip) = alias.get(&key).copied().unwrap_or((key, false));
                    seq.push(CoEdge {
                        edge: inner_edge[&prim].clone(),
                        forward: ce.forward != flip,
                    });
                    let next = kept[(i + 1) % m];
                    let tail = if ce.forward {
                        ce.edge.end
                    } else {
                        ce.edge.start
                    };
                    let head = if next.forward {
                        next.edge.start
                    } else {
                        next.edge.end
                    };
                    let Some(vi) = vertex_of(tail) else { continue };
                    let Some(sp) = splits.get(&vi) else { continue };
                    if !sp.diag.contains(&fi) {
                        continue;
                    }
                    if let (Ok(from), Ok(to)) =
                        (endpoint(&ce.edge, tail), endpoint(&next.edge, head))
                    {
                        if (from - to).length() > 1e-12 {
                            seq.push(CoEdge {
                                edge: bridges[&vi].clone(),
                                forward: (from - sp.x).length() < 1e-12,
                            });
                        }
                    }
                }
                Loop {
                    coedges: seq
                        .into_iter()
                        .rev()
                        .map(|ce| CoEdge {
                            forward: !ce.forward,
                            ..ce
                        })
                        .collect(),
                }
            })
            .collect();
        if open.contains(&fi) {
            // the open face keeps its outline and gains the inner outline as a hole
            let mut loops = f.loops.clone();
            mouths.push(Face {
                surface: f.surface.clone(),
                same_sense: !f.same_sense,
                loops: inner_loops.clone(),
            });
            match rims(f, &inner_loops, diag) {
                Some(rims) => faces.extend(rims),
                None => {
                    loops.extend(inner_loops);
                    faces.push(Face {
                        surface: f.surface.clone(),
                        same_sense: f.same_sense,
                        loops,
                    });
                }
            }
        } else {
            faces.push(f.clone());
            let moved = surfs[fi].moved(f, thickness).ok_or(ShellError::TooThick)?;
            inner_of.push((fi, faces.len()));
            faces.push(Face {
                surface: moved,
                same_sense: !f.same_sense,
                loops: inner_loops,
            });
        }
    }
    let mut out = Part {
        name: part.name.clone(),
        faces,
        color: part.color,
        face_colors: Vec::new(),
        names: Vec::new(),
        wires: Vec::new(),
    };
    // sanity: tessellates, closes up, keeps a positive volume smaller than the solid
    // an inner face whose outline runs the other way round (about its outward normal) than
    // its outer face's has been turned inside out: the face is too narrow for the wall
    let turn = |f: &Face| -> f64 {
        let Some(l) = f.loops.first() else {
            return 0.0;
        };
        let mut pts: Vec<Vec3> = Vec::new();
        for ce in &l.coedges {
            let mut q = ce.edge.polyline(diag * 1e-3);
            if !ce.forward {
                q.reverse();
            }
            pts.extend(q);
        }
        if pts.len() < 3 {
            return 0.0;
        }
        let c = pts.iter().fold(Vec3::ZERO, |a, p| a + *p) / pts.len() as f64;
        let area = (0..pts.len()).fold(Vec3::ZERO, |a, k| {
            a + (pts[k] - c).cross(pts[(k + 1) % pts.len()] - c)
        });
        let (u, v) = f.surface.inverse(pts[0], None);
        let n = f.surface.normal(u, v) * if f.same_sense { 1.0 } else { -1.0 };
        area.dot(n)
    };
    let tiny = 1e-9 * diag * diag;
    let flipped: Vec<usize> = inner_of
        .iter()
        .filter(|&&(fi, ii)| {
            let (so, si) = (turn(&part.faces[fi]), turn(&out.faces[ii]));
            so.abs() > tiny && si.abs() > tiny && so * si < 0.0
        })
        .map(|&(fi, _)| fi)
        .collect();
    if !flipped.is_empty() {
        return Ok(Attempt::Collapse(flipped));
    }
    // inner edges are our own polylines: where one folds a face outline over itself in the
    // face's parameter plane (two curves meeting at a very small angle near a corner, a pulled
    // point that slipped past its neighbour), its offending interior points are dropped from
    // the shared edge, so both faces keep identical boundaries
    let inner_faces: Vec<usize> = inner_of.iter().map(|&(_, ii)| ii).collect();
    unfold_inner_edges(&mut out, &inner_faces, 0.25 * thickness);
    // a coarse mesh is enough to see that the shell closes and keeps its volume
    let params = {
        let fine = crate::tess::TessParams::for_part(&out);
        crate::tess::TessParams {
            deflection: fine.deflection * 4.0,
            max_angle: fine.max_angle.max(0.4),
            refine: false,
        }
    };
    let (mut m, rep) = crate::tess::tessellate_part(&out, &params);
    let vol = m.signed_volume();
    // refitted free-form walls meet their exact edges only to the fit accuracy
    let freeform = surfs
        .iter()
        .any(|o| matches!(o, Offsetable::Nurbs { .. } | Offsetable::Swept { .. }));
    m.weld(if freeform { 3e-4 } else { 1e-6 } * diag);
    let (m0, _) = crate::tess::tessellate_part(part, &crate::tess::TessParams::for_part(part));
    let whole = m0.signed_volume();
    if rep.failed_faces > 0 || !m.is_watertight() || vol <= 0.0 || vol >= whole {
        let inner = inner_faces.iter().map(|&i| &out.faces[i]);
        return through_open_faces(part, inner.chain(&mouths), whole)
            .map(Attempt::Done)
            .ok_or(ShellError::TooThick);
    }
    Ok(Attempt::Done(out))
}

/// What is left of a planar open face: the ends of the walls about it, a ring for each of its
/// outlines and that outline moved in. Where the walls stand outside the face (the floor of a
/// pocket, a boss on the face) the outline is moved the other way and the ring looks the other
/// way. `None` where the rings cross or overlap (walls that run into each other, an outline
/// with both hollow and sharp edges) or the face is not planar.
fn rims(f: &Face, inner: &[Loop], diag: f64) -> Option<Vec<Face>> {
    let Surface::Plane(frame) = &f.surface else {
        return None;
    };
    type Poly = Vec<[f64; 2]>;
    let flat = |l: &Loop| -> Poly {
        l.polyline(diag * 1e-4)
            .into_iter()
            .map(|p| {
                let d = p - frame.o;
                [d.dot(frame.x), d.dot(frame.y)]
            })
            .collect()
    };
    let area = |p: &Poly| -> f64 {
        let n = p.len();
        (0..n)
            .map(|i| {
                let (a, b) = (p[i], p[(i + 1) % n]);
                0.5 * (a[0] * b[1] - a[1] * b[0])
            })
            .sum()
    };
    let holds = |poly: &Poly, q: [f64; 2]| -> bool {
        let n = poly.len();
        let mut odd = false;
        for i in 0..n {
            let (a, b) = (poly[i], poly[(i + 1) % n]);
            if (a[1] > q[1]) != (b[1] > q[1])
                && q[0] < a[0] + (q[1] - a[1]) / (b[1] - a[1]) * (b[0] - a[0])
            {
                odd = !odd;
            }
        }
        odd
    };
    if inner.len() != f.loops.len() || inner.iter().any(|l| l.coedges.is_empty()) {
        return None;
    }
    let polys: Vec<[Poly; 2]> = f
        .loops
        .iter()
        .zip(inner)
        .map(|(a, b)| [flat(a), flat(b)])
        .collect();
    let all: Vec<&Poly> = polys.iter().flatten().collect();
    if all.iter().any(|p| p.len() < 3) {
        return None;
    }
    let bounds = |p: &Poly| {
        p.iter().fold(
            [f64::MAX, f64::MAX, f64::MIN, f64::MIN],
            |b: [f64; 4], q| {
                [
                    b[0].min(q[0]),
                    b[1].min(q[1]),
                    b[2].max(q[0]),
                    b[3].max(q[1]),
                ]
            },
        )
    };
    for (i, p) in all.iter().enumerate() {
        let bp = bounds(p);
        for q in &all[i + 1..] {
            let bq = bounds(q);
            if bp[0] > bq[2] || bq[0] > bp[2] || bp[1] > bq[3] || bq[1] > bp[3] {
                continue;
            }
            let cross = (0..p.len()).any(|a| {
                let (a0, a1) = (p[a], p[(a + 1) % p.len()]);
                (0..q.len())
                    .any(|b| crate::tess::segments_cross(a0, a1, q[b], q[(b + 1) % q.len()]))
            });
            if cross {
                return None;
            }
        }
    }
    let mut out = Vec::with_capacity(polys.len());
    for (k, [old, new]) in polys.iter().enumerate() {
        let shrunk = area(new).abs() < area(old).abs();
        let (big, small) = if shrunk { (old, new) } else { (new, old) };
        let within = |q: [f64; 2]| holds(big, q) && !holds(small, q);
        let apart = polys
            .iter()
            .enumerate()
            .all(|(j, other)| j == k || other.iter().all(|p| !within(p[0])));
        if !holds(big, small[0]) || !apart {
            return None;
        }
        // (seen from outside, the face lies on the left of its outlines)
        let outline = (area(old) > 0.0) == f.same_sense;
        let (a, b) = (f.loops[k].clone(), inner[k].clone());
        out.push(Face {
            surface: f.surface.clone(),
            same_sense: f.same_sense == (outline == shrunk),
            loops: if shrunk { vec![a, b] } else { vec![b, a] },
        });
    }
    Some(out)
}

/// The shell where an open face has a hollow edge (the floor or a side of a pocket, the bottom
/// of a blind hole): the walls beside it lie outside its outline there, so the outline moved in
/// is no hole in the face. The inner faces (turned into the cavity) and the open faces' moved
/// outlines close up into the cavity itself, which is taken from the solid. `None` where the
/// cavity does not close or the cut needs the mesh.
fn through_open_faces<'a>(
    part: &Part,
    inner: impl Iterator<Item = &'a Face>,
    whole: f64,
) -> Option<Part> {
    let faces: Vec<Face> = inner
        .map(|f| Face {
            surface: f.surface.clone(),
            same_sense: !f.same_sense,
            loops: f
                .loops
                .iter()
                .map(|l| Loop {
                    coedges: l
                        .coedges
                        .iter()
                        .rev()
                        .map(|ce| CoEdge {
                            edge: ce.edge.clone(),
                            forward: !ce.forward,
                        })
                        .collect(),
                })
                .collect(),
        })
        .collect();
    let cavity = Part {
        faces,
        ..Part::default()
    };
    let volume = |p: &Part| -> Option<f64> {
        let params = crate::tess::TessParams::for_part(p);
        let (mut m, rep) = crate::tess::tessellate_part(p, &params);
        let v = m.signed_volume();
        m.weld(1e-6 * p.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length()));
        (rep.failed_faces == 0 && m.is_watertight() && v > 0.0).then_some(v)
    };
    let hollow = volume(&cavity)?;
    let out =
        crate::exact::boolean_exact(part, &cavity, nurbix_mesh::csg::BoolOp::Subtract).ok()?;
    // all of the cavity lies in the solid
    let v = volume(&out)?;
    ((whole - hollow - v).abs() < 0.01 * whole).then_some(out)
}

/// Drop interior points of polyline edges that fold a face outline over itself in the face's
/// parameter plane (a sharp backtrack, or a crossing of two pieces of the outline). The edges
/// are shared, so the faces on both sides lose the same points. A few rounds, since removing one
/// point can uncover the next.
fn unfold_inner_edges(part: &mut Part, faces: &[usize], max_dev: f64) {
    type Uv = (f64, f64);
    for _ in 0..4 {
        let mut drop: std::collections::HashMap<*const Edge, std::collections::HashSet<usize>> =
            Default::default();
        let mut stored: std::collections::HashMap<*const Edge, Vec<Vec3>> = Default::default();
        for f in &part.faces {
            for l in &f.loops {
                for ce in &l.coedges {
                    if let crate::geom::Curve::Polyline(p) = &ce.edge.curve {
                        stored.insert(Arc::as_ptr(&ce.edge), p.to_vec());
                    }
                }
            }
        }
        for &fi in faces {
            let f = &part.faces[fi];
            for l in &f.loops {
                // (uv, droppable point: edge and index in its stored points)
                let mut seq: Vec<(Uv, Option<(*const Edge, usize)>)> = Vec::new();
                let mut hint = None;
                for ce in &l.coedges {
                    let (pts, droppable) = match &ce.edge.curve {
                        crate::geom::Curve::Polyline(p) if ce.edge.same_sense() => {
                            (p.to_vec(), true)
                        }
                        _ => (ce.edge.polyline(1e-3), false),
                    };
                    let n = pts.len();
                    let order: Vec<usize> = if ce.forward {
                        (0..n).collect()
                    } else {
                        (0..n).rev().collect()
                    };
                    for (k, &i) in order.iter().enumerate() {
                        if k == 0 && !seq.is_empty() {
                            continue;
                        }
                        let uv = f.surface.inverse(pts[i], hint);
                        hint = Some(uv);
                        let tag =
                            (droppable && i > 0 && i + 1 < n).then_some((Arc::as_ptr(&ce.edge), i));
                        seq.push((uv, tag));
                    }
                }
                let m = seq.len();
                if m < 4 {
                    continue;
                }
                // cost of dropping a point: how far it lies from the chord of its neighbours
                let cost = |k: usize| -> Option<f64> {
                    let (e, i) = seq[k].1?;
                    let pts = stored.get(&e)?;
                    let (a, q, b) = (pts[i - 1], pts[i], pts[i + 1]);
                    let d = b - a;
                    let t = ((q - a).dot(d) / d.dot(d).max(1e-300)).clamp(0.0, 1.0);
                    Some((q - (a + d * t)).length())
                };
                // each fold drops its cheapest point, if one is cheap enough
                let mut resolve = |cands: &[usize]| {
                    let best = cands
                        .iter()
                        .filter_map(|&k| cost(k).map(|c| (c, k)))
                        .filter(|(c, _)| *c <= max_dev)
                        .min_by(|x, y| x.0.total_cmp(&y.0));
                    if let Some((_, k)) = best {
                        if let Some((e, i)) = seq[k].1 {
                            drop.entry(e).or_default().insert(i);
                        }
                    }
                };
                let sub = |a: Uv, b: Uv| (a.0 - b.0, a.1 - b.1);
                let cross = |a: Uv, b: Uv| a.0 * b.1 - a.1 * b.0;
                let dot = |a: Uv, b: Uv| a.0 * b.0 + a.1 * b.1;
                // sharp backtracks
                for k in 1..m - 1 {
                    let (s1, s2) = (sub(seq[k].0, seq[k - 1].0), sub(seq[k + 1].0, seq[k].0));
                    let (l1, l2) = (dot(s1, s1).sqrt(), dot(s2, s2).sqrt());
                    if l1 * l2 > 0.0 && dot(s1, s2) < 0.0 && cross(s1, s2).abs() < 0.2 * l1 * l2 {
                        resolve(&[k, k - 1, k + 1]);
                    }
                }
                // crossings of non-adjacent pieces (the closing piece only for an outline that
                // does not wind round a periodic surface)
                let (mut lo, mut hi) = ((f64::MAX, f64::MAX), (f64::MIN, f64::MIN));
                for (q, _) in &seq {
                    lo = (lo.0.min(q.0), lo.1.min(q.1));
                    hi = (hi.0.max(q.0), hi.1.max(q.1));
                }
                let span = (hi.0 - lo.0).hypot(hi.1 - lo.1);
                let gap = sub(seq[0].0, seq[m - 1].0);
                let pieces = if dot(gap, gap).sqrt() < 0.25 * span {
                    m
                } else {
                    m - 1
                };
                let seg = |k: usize| (seq[k].0, seq[(k + 1) % m].0);
                let boxes: Vec<(Uv, Uv)> = (0..pieces)
                    .map(|k| {
                        let (a, b) = seg(k);
                        ((a.0.min(b.0), a.1.min(b.1)), (a.0.max(b.0), a.1.max(b.1)))
                    })
                    .collect();
                for j in 0..pieces {
                    for k in j + 2..pieces {
                        if j == 0 && k + 1 == m && pieces == m {
                            continue;
                        }
                        let (bj, bk) = (boxes[j], boxes[k]);
                        if bj.1 .0 < bk.0 .0
                            || bk.1 .0 < bj.0 .0
                            || bj.1 .1 < bk.0 .1
                            || bk.1 .1 < bj.0 .1
                        {
                            continue;
                        }
                        let ((p1, p2), (q1, q2)) = (seg(j), seg(k));
                        let d1 = cross(sub(p2, p1), sub(q1, p1));
                        let d2 = cross(sub(p2, p1), sub(q2, p1));
                        let d3 = cross(sub(q2, q1), sub(p1, q1));
                        let d4 = cross(sub(q2, q1), sub(p2, q1));
                        if d1 * d2 < 0.0 && d3 * d4 < 0.0 {
                            resolve(&[j, (j + 1) % m, k, (k + 1) % m]);
                        }
                    }
                }
            }
        }
        if drop.is_empty() {
            return;
        }
        // rebuild the touched edges and swap them in everywhere they are used
        let mut swap: std::collections::HashMap<*const Edge, Arc<Edge>> = Default::default();
        for f in &part.faces {
            for l in &f.loops {
                for ce in &l.coedges {
                    let key = Arc::as_ptr(&ce.edge);
                    if swap.contains_key(&key) {
                        continue;
                    }
                    let (Some(gone), crate::geom::Curve::Polyline(p)) =
                        (drop.get(&key), &ce.edge.curve)
                    else {
                        continue;
                    };
                    let kept: Vec<Vec3> = p
                        .iter()
                        .enumerate()
                        .filter(|(i, _)| !gone.contains(i))
                        .map(|(_, q)| *q)
                        .collect();
                    swap.insert(
                        key,
                        Arc::new(Edge::new(
                            crate::geom::Curve::Polyline(Arc::new(kept)),
                            ce.edge.start,
                            ce.edge.end,
                            true,
                        )),
                    );
                }
            }
        }
        for f in &mut part.faces {
            for l in &mut f.loops {
                for ce in &mut l.coedges {
                    if let Some(new) = swap.get(&Arc::as_ptr(&ce.edge)) {
                        ce.edge = new.clone();
                    }
                }
            }
        }
    }
}

/// A shell, and whether its walls were measured and found not to be right: rounded or too thick
/// in some corner.
#[derive(Clone)]
struct Shelled {
    part: Part,
    uneven: bool,
}

/// Hollowed solids recently made, by a fingerprint of what they were made from: a model
/// rebuilds its history whenever it is looked at again, and hollowing a large free-form solid
/// takes a while.
static RECENT: std::sync::Mutex<Vec<(u64, Shelled)>> = std::sync::Mutex::new(Vec::new());

/// A hash of everything [`shell_body`] reads.
fn fingerprint(part: &Part, thickness: f64, open: &[usize]) -> u64 {
    use std::hash::{Hash, Hasher};
    let mut h = std::collections::hash_map::DefaultHasher::new();
    thickness.to_bits().hash(&mut h);
    open.hash(&mut h);
    for f in &part.faces {
        format!("{:?}", f.surface).hash(&mut h);
        f.same_sense.hash(&mut h);
        for l in &f.loops {
            l.coedges.len().hash(&mut h);
            for ce in &l.coedges {
                for p in [ce.edge.start, ce.edge.end] {
                    [p.x, p.y, p.z].map(f64::to_bits).hash(&mut h);
                }
                format!("{:?}", ce.edge.curve).hash(&mut h);
                ce.forward.hash(&mut h);
            }
        }
    }
    h.finish()
}

/// Hollow any solid: the exact construction for a convex planar solid; for one of planes,
/// cylinders, cones, spheres and tori the cavity trimmed out of the moved faces
/// (`trim_shell`: sharp inner corners, exact edges, checked against the wall). Where
/// that cannot be made, and for other surfaces, the face-by-face offset of a small solid or
/// erosion ([`crate::erode::shell_erode`]: features thinner than two walls stay solid, inner
/// corners opposite concave edges are round), each falling back on the other.
///
/// Whichever way the exact faces of such a solid are made, its walls are measured before it is
/// handed on (`trim_shell::walls_right`); one with a wall too thin, too thick or missing is
/// dropped for the next way.
///
/// The last few results are kept: asking again for one of them returns it at once.
pub fn shell_body(part: &Part, thickness: f64, open: &[usize]) -> Result<Part, ShellError> {
    shell_told(part, thickness, open).map(|s| s.part)
}

/// Whether the walls of what [`shell_body`] makes of the same were measured and found not to be
/// as thick as asked for everywhere: in some corner the wall is off. Such a shell is closed, and
/// no better one could be made. (At once right after [`shell_body`].)
pub fn shell_is_uneven(part: &Part, thickness: f64, open: &[usize]) -> bool {
    shell_told(part, thickness, open).is_ok_and(|s| s.uneven)
}

fn shell_told(part: &Part, thickness: f64, open: &[usize]) -> Result<Shelled, ShellError> {
    let key = fingerprint(part, thickness, open);
    let known = RECENT
        .lock()
        .ok()
        .and_then(|r| r.iter().find(|(k, _)| *k == key).map(|(_, p)| p.clone()));
    if let Some(p) = known {
        return Ok(p);
    }
    let out = shell_body_new(part, thickness, open)?;
    if let Ok(mut r) = RECENT.lock() {
        r.retain(|(k, _)| *k != key);
        r.push((key, out.clone()));
        if r.len() > 6 {
            r.remove(0);
        }
    }
    Ok(out)
}

/// Closed as it is shown, and with no two parts of its surface touching (corners a millionth of
/// its size apart are one to whatever reads it).
pub(crate) fn is_sound(part: &Part) -> bool {
    let params = crate::tess::TessParams::for_part(part);
    closes(crate::tess::tessellate_part_tagged(part, &params))
}

/// [`is_sound`] for a construction whose faces are checked in other ways too: what is a hair off
/// at a corner does not count (see [`crate::tess::tessellate_part_laid`]).
pub(crate) fn is_sound_as_laid(part: &Part) -> bool {
    let params = crate::tess::TessParams::for_part(part);
    closes(crate::tess::tessellate_part_laid(part, &params))
}

fn closes(laid: (nurbix_mesh::TriMesh, Vec<u32>, crate::tess::TessReport)) -> bool {
    let (mesh, _, report) = laid;
    let size = mesh.bounds().map_or(1.0, |(a, b)| (b - a).length());
    report.failed_faces == 0
        && [1e-7, 1e-6].iter().all(|w| {
            let mut m = mesh.clone();
            m.weld(w * size);
            m.is_watertight()
        })
}

fn shell_body_new(part: &Part, thickness: f64, open: &[usize]) -> Result<Shelled, ShellError> {
    let even = |part: Part| Shelled {
        part,
        uneven: false,
    };
    match shell_convex(part, thickness, open) {
        Err(ShellError::NotConvexPlanar) => {}
        other => return other.map(even),
    }
    let trace = std::env::var_os("NURBIX_SHELL_TRACE").is_some();
    let taken = |made: Result<Part, crate::round_shell::RoundShellError>, what: &str| {
        if let (Err(e), true) = (&made, trace) {
            eprintln!("{what}: {e:?}");
        }
        made.ok().filter(is_sound)
    };
    let analytic = part.faces.iter().all(|f| {
        matches!(
            f.surface,
            Surface::Plane(_)
                | Surface::Cylinder { .. }
                | Surface::Cone { .. }
                | Surface::Sphere { .. }
                | Surface::Torus { .. }
        )
    });
    // (a few strips rolled along a curve among them; not a body of free-form faces)
    let free = part.faces.iter();
    let free = free.filter(|f| matches!(f.surface, Surface::Nurbs(_)));
    let few = free.count() <= 40 && part.faces.len() <= 160;
    let told = analytic
        || few
            && part.faces.iter().all(|f| {
                matches!(
                    f.surface,
                    Surface::Plane(_)
                        | Surface::Cylinder { .. }
                        | Surface::Cone { .. }
                        | Surface::Sphere { .. }
                        | Surface::Torus { .. }
                        | Surface::Nurbs(_)
                )
            });
    // (whichever way it is made it is checked from outside: a wrong one is not handed on)
    let within = |p: &Part, what: &str, slack: f64, loose: bool| {
        use crate::trim_shell::walls_right;
        let wrong =
            (told || loose) && walls_right(part, thickness, open, p, slack, loose) == Some(false);
        if wrong && trace {
            eprintln!("{what}: walls that are not right");
        }
        !wrong
    };
    let right = |p: &Part, what: &str| within(p, what, 1e-3, false);
    // the wall's inner side trimmed out of the moved faces, and checked: right wherever it can
    // be made. What follows is for the rest
    let sharp = part.faces.iter().all(|f| {
        matches!(
            f.surface,
            Surface::Plane(_)
                | Surface::Cylinder { .. }
                | Surface::Cone { .. }
                | Surface::Sphere { .. }
        )
    });
    let trimmed = || {
        let made = told.then(|| crate::trim_shell::shell_trimmed(part, thickness, open))?;
        taken(made, "shell_trimmed").filter(|p| right(p, "shell_trimmed"))
    };
    // (a part whose faces are free-form, or meet only as well as a file's do)
    let faces = part.faces.len();
    let loosely = || {
        let made = crate::trim_shell::shell_loose(part, thickness, open);
        taken(made, "shell_loose").filter(|p| within(p, "shell_loose", 1e-3, true))
    };
    let made = match faces {
        // (large ones come out of files, and take the first way long to fail)
        61..=1000 => loosely().or_else(trimmed),
        0..=60 => trimmed().or_else(loosely),
        _ => trimmed(),
    };
    if let Some(p) = made {
        return Ok(even(p));
    }
    let simple = analytic && part.faces.len() <= 40;
    // the wall face by face, exact with sharp inner corners, or from its definition, exact
    // with rounded ones, when the faces' own offsets cannot be joined (before erosion, whose
    // rounded parts are triangles)
    let exact = || -> Option<Part> {
        let few = part.faces.len() <= 80;
        let round = (part.faces.iter())
            .all(|f| matches!(f.surface, Surface::Plane(_) | Surface::Cylinder { .. }));
        let made = (few && sharp).then(|| crate::sharp_shell::shell_sharp(part, thickness, open));
        let sharp = made.and_then(|m| taken(m, "shell_sharp"));
        sharp.filter(|p| right(p, "shell_sharp")).or_else(|| {
            let made =
                (few && round).then(|| crate::round_shell::shell_round(part, thickness, open));
            let made = made.and_then(|m| taken(m, "shell_round"));
            made.filter(|p| right(p, "shell_round"))
        })
    };
    // (a shell of a closed solid is closed, whichever way it is made)
    let closed = is_sound(part);
    let whole = |p: Part| match !closed || is_sound(&p) {
        true => Ok(p),
        false => Err(ShellError::Boolean(BoolError::NotClosed("result"))),
    };
    let planar = || {
        let made = shell_planar(part, thickness, open).and_then(whole)?;
        match right(&made, "shell_planar") {
            true => Ok(made),
            false => Err(ShellError::Boolean(BoolError::NotClosed("walls"))),
        }
    };
    let eroded = || {
        let made = crate::erode::shell_erode(part, thickness, open)?;
        let part = whole(made)?;
        // (what erosion makes is a little off everywhere: that is not worth a word)
        let uneven = !within(&part, "shell_erode", 0.02, !told && faces <= 1000);
        Ok(Shelled { part, uneven })
    };
    if simple {
        planar().map(even).or_else(|e| match exact() {
            Some(p) => Ok(even(p)),
            None => eroded().map_err(|_| e),
        })
    } else {
        eroded().or_else(|e| planar().map(even).map_err(|_| e))
    }
}

/// An open-topped container: `profile` extruded by `depth` and hollowed with side walls `wall`
/// thick and a closed bottom `floor` thick (`floor = 0` gives a through tube).
pub fn shell_extrude(
    profile: &Profile,
    plane: &Frame,
    depth: f64,
    wall: f64,
    floor: f64,
) -> Result<Part, ShellError> {
    let body = extrude(profile, plane, depth).map_err(ShellError::Profile)?;
    let inner = profile.offset_inward(wall)?;
    let sgn = depth.signum();
    let (start, len) = if floor > 0.0 {
        (sgn * floor, sgn * (depth.abs() - floor + 1.0))
    } else {
        (-sgn, sgn * (depth.abs() + 2.0))
    };
    if depth.abs() <= floor {
        return Err(ShellError::TooThick);
    }
    let plane = Frame {
        o: plane.at(0.0, 0.0, start),
        ..*plane
    };
    let cavity = extrude(&inner, &plane, len).map_err(ShellError::Profile)?;
    boolean(&body, &cavity, BoolOp::Subtract).map_err(ShellError::Boolean)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tess::{tessellate_part, TessParams};

    fn volume(p: &Part) -> f64 {
        tessellate_part(p, &TessParams::for_part(p))
            .0
            .signed_volume()
    }

    #[test]
    fn a_skew_pyramid_apex_where_four_planes_meet_is_split_in_the_offset() {
        use crate::boolean::boolean;
        use crate::primitives::{box_part, faceted_part};
        use nurbix_mesh::csg::BoolOp;
        // the four roof planes do not offset into one point (the base is not symmetric)
        let v = vec![
            Vec3::new(2.0, 3.0, 14.0),
            Vec3::new(-9.0, -1.0, 3.0),
            Vec3::new(5.0, -4.0, 3.0),
            Vec3::new(4.0, 5.0, 3.0),
            Vec3::new(-5.0, 4.0, 3.0),
        ];
        let tris: Vec<[u32; 3]> = vec![
            [0, 1, 2],
            [0, 2, 3],
            [0, 3, 4],
            [0, 4, 1],
            [1, 4, 3],
            [1, 3, 2],
        ];
        let pyramid = faceted_part(&v, &tris, "pyramid");
        let plinth = box_part(20.0, 20.0, 5.0).transformed(&crate::xform::Xform::translation(
            Vec3::new(-10.0, -10.0, -2.0),
        ));
        let body = boolean(&plinth, &pyramid, BoolOp::Union).unwrap();
        let hollow = shell_body(&body, 0.3, &[]).expect("shell");
        let (v0, v1) = (volume(&body), volume(&hollow));
        assert!(v1 > 0.0 && v1 < 0.9 * v0, "{v0} -> {v1}");
        let (mut m, rep) = tessellate_part(&hollow, &TessParams::for_part(&hollow));
        m.weld(1e-6);
        assert_eq!(rep.failed_faces, 0);
        assert!(m.is_watertight());
    }

    #[test]
    fn a_convex_fillet_thinner_than_the_wall_vanishes_in_the_inner_shell() {
        use crate::fillet::fillet_edge;
        use crate::primitives::box_part;
        let b = box_part(20.0, 20.0, 20.0);
        // a straight top edge rounded with r = 0.5, then hollowed with a 1.0 wall
        let e = b
            .edges()
            .iter()
            .position(|e| {
                (e.start.z - 20.0).abs() < 1e-9
                    && (e.end.z - 20.0).abs() < 1e-9
                    && e.start.y.abs() < 1e-9
                    && e.end.y.abs() < 1e-9
            })
            .unwrap();
        let rounded = fillet_edge(&b, e, 0.5, false).unwrap();
        let hollow = shell_body(&rounded, 1.0, &[]).expect("shell with a vanishing fillet");
        let (v0, v1) = (volume(&rounded), volume(&hollow));
        // inner cavity is a box 18 x 18 x 18 with its sharp corner cut by nothing: 8000 - 5832
        assert!((v1 - (v0 - 5832.0)).abs() < 0.01 * v0, "{v0} -> {v1}");
        let (mut m, rep) = tessellate_part(&hollow, &TessParams::for_part(&hollow));
        m.weld(1e-6);
        assert_eq!(rep.failed_faces, 0);
        assert!(m.is_watertight());
    }

    #[test]
    fn offsetting_a_rectangle_shrinks_every_side() {
        let p = Profile::rectangle(10.0, 6.0).offset_inward(1.0).unwrap();
        assert!((p.area() - 8.0 * 4.0).abs() < 1e-9);
        assert_eq!(
            Profile::rectangle(10.0, 6.0).offset_inward(3.0).err(),
            Some(ShellError::TooThick)
        );
    }

    #[test]
    fn offsetting_circles_and_rounded_profiles() {
        let c = Profile::circle([0.0, 0.0], 5.0).offset_inward(1.5).unwrap();
        assert!((c.area() - std::f64::consts::PI * 3.5 * 3.5).abs() < 1e-9);
        let r = Profile::rounded_rectangle(10.0, 6.0, 1.0)
            .offset_inward(0.5)
            .unwrap();
        // inner rounded rectangle 9×5 with corner radius 0.5
        let want = 9.0 * 5.0 - (4.0 - std::f64::consts::PI) * 0.25;
        assert!((r.area() - want).abs() < 1e-9, "{} vs {want}", r.area());
        let s = Profile::slot(8.0, 3.0).offset_inward(0.5).unwrap();
        assert!(s.area() < Profile::slot(8.0, 3.0).area());
        let h = Profile::rectangle(10.0, 10.0)
            .with_circular_hole([5.0, 5.0], 1.0)
            .offset_inward(0.5)
            .unwrap();
        assert!((h.area() - (81.0 - std::f64::consts::PI * 2.25)).abs() < 1e-9);
    }

    #[test]
    fn open_box_has_the_expected_volume() {
        let p = Profile::rectangle(10.0, 6.0);
        let part = shell_extrude(&p, &Frame::world(), 4.0, 1.0, 1.0).unwrap();
        let want = 10.0 * 6.0 * 4.0 - 8.0 * 4.0 * 3.0;
        assert!((volume(&part) - want).abs() < 1e-6, "{}", volume(&part));
        let tube = shell_extrude(
            &Profile::circle([0.0, 0.0], 3.0),
            &Frame::world(),
            5.0,
            0.5,
            0.0,
        )
        .unwrap();
        let want = std::f64::consts::PI * (9.0 - 6.25) * 5.0;
        assert!((volume(&tube) - want).abs() / want < 5e-3);
        let down = shell_extrude(&p, &Frame::world(), -4.0, 1.0, 1.0).unwrap();
        assert!((volume(&down) - 144.0).abs() < 1e-6, "{}", volume(&down));
    }

    #[test]
    fn convex_solids_can_be_shelled_with_open_faces() {
        use crate::primitives::box_part;
        let cube = box_part(10.0, 10.0, 10.0);
        // open the top face (the one whose outward normal is +z)
        let top = cube
            .faces
            .iter()
            .position(|f| match &f.surface {
                Surface::Plane(fr) => (fr.z * if f.same_sense { 1.0 } else { -1.0 }).z > 0.99,
                _ => false,
            })
            .unwrap();
        let cup = shell_convex(&cube, 1.0, &[top]).unwrap();
        assert!((volume(&cup) - 424.0).abs() < 1e-6, "{}", volume(&cup));
        // fully closed: a void inside, wall volume 1000 - 8³
        let closed = shell_convex(&cube, 1.0, &[]).unwrap();
        assert!(
            (volume(&closed) - 488.0).abs() < 1e-6,
            "{}",
            volume(&closed)
        );
        // a tilted, non axis-aligned solid: triangular prism, open top
        let prism = extrude(&Profile::polygon(3, 10.0), &Frame::world(), 20.0).unwrap();
        let top = prism
            .faces
            .iter()
            .position(|f| match &f.surface {
                Surface::Plane(fr) => (fr.z * if f.same_sense { 1.0 } else { -1.0 }).z > 0.99,
                _ => false,
            })
            .unwrap();
        let tray = shell_convex(&prism, 1.0, &[top]).unwrap();
        let area = 3.0_f64.sqrt() / 4.0 * 300.0; // side² = 300
        let want = area * 20.0 - area * 0.64 * 19.0;
        assert!(
            (volume(&tray) - want).abs() / want < 5e-3,
            "{} vs {want}",
            volume(&tray)
        );
        // too thick, concave or curved solids are refused
        assert_eq!(
            shell_convex(&cube, 6.0, &[]).err(),
            Some(ShellError::TooThick)
        );
        assert_eq!(
            shell_convex(&crate::primitives::cylinder_part(2.0, 3.0), 0.5, &[]).err(),
            Some(ShellError::NotConvexPlanar)
        );
        assert_eq!(
            shell_convex(&cube, 1.0, &[99]).err(),
            Some(ShellError::NoSuchFace)
        );
    }

    #[test]
    fn non_convex_planar_solids_can_be_shelled() {
        use crate::boolean::boolean;
        use crate::primitives::box_part;
        // L-shaped solid: slab 10×10×5 plus a wall 5 wide and 10 high (x in [0,5], z in [0,10])
        let slab = box_part(10.0, 10.0, 5.0);
        let wall = box_part(5.0, 10.0, 10.0);
        let l = boolean(&slab, &wall, BoolOp::Union).unwrap();
        assert_eq!(volume(&l).round(), 750.0);
        let closed = shell_planar(&l, 1.0, &[]).unwrap();
        // inner L (cross-section 39) over y in [1, 9]: 750 - 312
        assert!(
            (volume(&closed) - 438.0).abs() < 1e-3,
            "{}",
            volume(&closed)
        );
        // open the wall's top face (normal +z, at z = 10)
        let top = l
            .faces
            .iter()
            .position(|f| match &f.surface {
                Surface::Plane(fr) => {
                    let n = fr.z * if f.same_sense { 1.0 } else { -1.0 };
                    n.z > 0.99 && (fr.o.z - 10.0).abs() < 1e-9
                }
                _ => false,
            })
            .unwrap();
        let open = shell_planar(&l, 1.0, &[top]).unwrap();
        // the cavity also fills the wall column up to z = 10: 312 + 3·8·1
        assert!((volume(&open) - 414.0).abs() < 1e-3, "{}", volume(&open));
        // the dispatcher uses the convex path for convex solids and this one otherwise
        assert!(shell_body(&l, 1.0, &[top]).is_ok());
        let cube = box_part(10.0, 10.0, 10.0);
        assert!((volume(&shell_body(&cube, 1.0, &[]).unwrap()) - 488.0).abs() < 1e-6);
        // far too thick: the inner solid would turn inside out
        assert_eq!(shell_planar(&l, 4.0, &[]).err(), Some(ShellError::TooThick));
    }

    #[test]
    fn curved_solids_can_be_shelled_too() {
        use crate::primitives::{cylinder_part, cylinder_part_in, sphere_part};
        use std::f64::consts::PI;
        // cylinder r = 5, h = 10, wall 1
        let cyl = cylinder_part(5.0, 10.0);
        let closed = shell_planar(&cyl, 1.0, &[]).unwrap();
        assert!(
            (volume(&closed) - 122.0 * PI).abs() / (122.0 * PI) < 2e-3,
            "{}",
            volume(&closed)
        );
        let top = cyl
            .faces
            .iter()
            .position(|f| match &f.surface {
                Surface::Plane(fr) => {
                    let n = fr.z * if f.same_sense { 1.0 } else { -1.0 };
                    n.z > 0.99
                }
                _ => false,
            })
            .unwrap();
        let cup = shell_body(&cyl, 1.0, &[top]).unwrap();
        assert!(
            (volume(&cup) - 106.0 * PI).abs() / (106.0 * PI) < 2e-3,
            "{}",
            volume(&cup)
        );
        // sphere r = 4, wall 1
        let ball = shell_planar(&sphere_part(4.0), 1.0, &[]).unwrap();
        let want = 4.0 / 3.0 * PI * (64.0 - 27.0);
        assert!(
            (volume(&ball) - want).abs() / want < 5e-3,
            "{} vs {want}",
            volume(&ball)
        );
        // plate with a through bore: both the outline and the bore wall move
        let plate = crate::primitives::box_part(20.0, 20.0, 4.0);
        let bore = cylinder_part_in(
            Frame::new(
                Vec3::new(10.0, 10.0, -1.0),
                Vec3::new(0.0, 0.0, 1.0),
                Vec3::new(1.0, 0.0, 0.0),
            ),
            3.0,
            6.0,
        );
        let holed = crate::boolean::boolean(&plate, &bore, BoolOp::Subtract).unwrap();
        let hollow = shell_body(&holed, 0.5, &[]).unwrap();
        let outer = 20.0 * 20.0 * 4.0 - PI * 9.0 * 4.0;
        let inner = 19.0 * 19.0 * 3.0 - PI * 3.5 * 3.5 * 3.0;
        assert!(
            (volume(&hollow) - (outer - inner)).abs() / (outer - inner) < 5e-3,
            "{} vs {}",
            volume(&hollow),
            outer - inner
        );
        // a wall as thick as the sphere's radius cannot work
        assert_eq!(
            shell_planar(&sphere_part(4.0), 5.0, &[]).err(),
            Some(ShellError::TooThick)
        );
    }

    #[test]
    fn a_torus_can_be_hollowed() {
        use crate::primitives::torus_part;
        use std::f64::consts::PI;
        // R = 6, r = 2, wall 0.5: inner minor radius 1.5
        let hollow = shell_planar(&torus_part(6.0, 2.0), 0.5, &[]).unwrap();
        let want = 2.0 * PI * PI * 6.0 * (4.0 - 2.25);
        assert!(
            (volume(&hollow) - want).abs() / want < 1.5e-2,
            "{} vs {want}",
            volume(&hollow)
        );
    }

    #[test]
    fn inner_edges_from_reversed_curves_run_from_start_to_end() {
        use crate::profile::{extrude, Loop2, Profile, Seg2};
        use std::f64::consts::PI;
        // a D-shaped block whose round top edge is a rational B-spline half circle that runs
        // against the edge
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
        let mut d = extrude(&profile, &Frame::world(), 10.0).unwrap();
        let rim = d
            .edges()
            .into_iter()
            .find(|e| {
                matches!(e.curve, crate::geom::Curve::Circle { .. })
                    && (e.start.z - 10.0).abs() < 1e-9
            })
            .unwrap();
        let (a, b) = (rim.start, rim.end);
        let w = std::f64::consts::FRAC_1_SQRT_2;
        // the half circle from `b` back to `a`
        let ctrl = [
            Vec3::new(b.x, b.y, 10.0),
            Vec3::new(b.x, 5.0, 10.0),
            Vec3::new(0.0, 5.0, 10.0),
            Vec3::new(a.x, 5.0, 10.0),
            Vec3::new(a.x, a.y, 10.0),
        ];
        let half = nurbix_nurbs::NurbsCurve::new(
            2,
            vec![0.0, 0.0, 0.0, 0.5, 0.5, 1.0, 1.0, 1.0],
            &ctrl,
            &[1.0, w, 1.0, w, 1.0],
        )
        .unwrap();
        let reversed = Arc::new(Edge::new(
            crate::geom::Curve::Nurbs(Arc::new(half)),
            a,
            b,
            false,
        ));
        for f in &mut d.faces {
            for l in &mut f.loops {
                for ce in &mut l.coedges {
                    if Arc::ptr_eq(&ce.edge, &rim) {
                        ce.edge = reversed.clone();
                    }
                }
            }
        }
        let hollow = shell_planar(&d, 1.0, &[]).expect("shell");
        // inner: the circle of radius 4 cut at y = 1, 8 high
        let inner = 16.0 * (0.25f64).acos() - 15f64.sqrt();
        let want = PI * 25.0 / 2.0 * 10.0 - inner * 8.0;
        assert!(
            (volume(&hollow) - want).abs() < 0.01 * want,
            "{} vs {want}",
            volume(&hollow)
        );
        for f in &hollow.faces {
            for l in &f.loops {
                for ce in &l.coedges {
                    let pts = ce.edge.polyline(1e-3);
                    let dir = ce.edge.end - ce.edge.start;
                    let along: Vec<f64> =
                        pts.iter().map(|p| (*p - ce.edge.start).dot(dir)).collect();
                    assert!(
                        along.windows(2).all(|w| w[1] >= w[0] - 1e-9),
                        "edge folds back on itself: {along:?}"
                    );
                }
            }
        }
    }

    #[test]
    fn a_free_form_face_is_offset_through_its_fitted_surface() {
        // a cube whose top face is a (flat) NURBS patch instead of a plane
        let mut cube = crate::primitives::box_part(10.0, 10.0, 10.0);
        let top = cube
            .faces
            .iter()
            .position(|f| match &f.surface {
                Surface::Plane(fr) => {
                    let n = fr.z * if f.same_sense { 1.0 } else { -1.0 };
                    n.z > 0.99 && (fr.o.z - 10.0).abs() < 1e-9
                }
                _ => false,
            })
            .unwrap();
        let pts = [
            Vec3::new(0.0, 0.0, 10.0),
            Vec3::new(0.0, 10.0, 10.0),
            Vec3::new(10.0, 0.0, 10.0),
            Vec3::new(10.0, 10.0, 10.0),
        ];
        let patch = nurbix_nurbs::NurbsSurface::new(
            1,
            1,
            vec![0.0, 0.0, 1.0, 1.0],
            vec![0.0, 0.0, 1.0, 1.0],
            2,
            2,
            &pts,
            &[1.0; 4],
        )
        .unwrap();
        cube.faces[top].surface = Surface::nurbs(patch);
        cube.faces[top].same_sense = true;
        let hollow = shell_planar(&cube, 1.0, &[]).unwrap();
        assert!((volume(&hollow) - 488.0).abs() < 0.5, "{}", volume(&hollow));

        // the same with the top's edges as B-spline curves running against their edges: the inner
        // edges are polylines and must keep their points in order from start to end
        let mut swap: std::collections::HashMap<*const Edge, Arc<Edge>> = Default::default();
        for l in &cube.faces[top].loops {
            for ce in &l.coedges {
                let (a, b) = (ce.edge.start, ce.edge.end);
                let reversed = nurbix_nurbs::NurbsCurve::new_bspline(
                    3,
                    vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
                    &[b, b + (a - b) / 3.0, b + (a - b) * (2.0 / 3.0), a],
                )
                .unwrap();
                swap.insert(
                    Arc::as_ptr(&ce.edge),
                    Arc::new(Edge::new(
                        crate::geom::Curve::Nurbs(Arc::new(reversed)),
                        a,
                        b,
                        false,
                    )),
                );
            }
        }
        for f in &mut cube.faces {
            for l in &mut f.loops {
                for ce in &mut l.coedges {
                    if let Some(e) = swap.get(&Arc::as_ptr(&ce.edge)) {
                        ce.edge = e.clone();
                    }
                }
            }
        }
        let hollow = shell_planar(&cube, 1.0, &[]).expect("shell with reversed curve edges");
        assert!((volume(&hollow) - 488.0).abs() < 0.5, "{}", volume(&hollow));
        // every inner edge runs steadily from its start to its end
        for f in &hollow.faces {
            for l in &f.loops {
                for ce in &l.coedges {
                    let pts = ce.edge.polyline(1e-3);
                    let d = ce.edge.end - ce.edge.start;
                    let along: Vec<f64> = pts.iter().map(|p| (*p - ce.edge.start).dot(d)).collect();
                    assert!(
                        along.windows(2).all(|w| w[1] >= w[0] - 1e-9),
                        "edge folds back on itself: {along:?}"
                    );
                }
            }
        }
        let (mut m, rep) = tessellate_part(&hollow, &TessParams::for_part(&hollow));
        m.weld(1e-6);
        assert_eq!(rep.failed_faces, 0);
        assert!(m.is_watertight());
    }
}
