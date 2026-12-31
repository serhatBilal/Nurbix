//! Drawings laid round a face: raised from it, sunk into it, or drawn on it.
//!
//! A drawing on the plane that touches the face is wrapped round it. A cylinder and a cone roll
//! off flat, so what is drawn keeps its lengths and angles on them; on a sphere lengths and
//! directions from the point of contact are kept, on a torus lengths along its two ways through
//! that point; on a free-form face the drawing falls square to its plane. Every point then stands
//! off the face along the face's own direction there: the raised (or sunk) face is the exact
//! parallel of the one below, the walls between are ruled along those directions.
//!
//! Where the drawing lies inside the face and what is raised or sunk meets nothing else of the
//! body, the faces are put in as they are ([`emboss`]); otherwise [`block`] is the solid to join
//! to the body or to cut from it.

use crate::geom::{Curve, Frame, Surface};
use crate::naming::same_surface;
use crate::pieces::{self, fitted, Piece, Region as Drawn};
use crate::profile::Seg2;
use crate::sketch2d::contains;
use crate::tess::{tessellate_face, tessellate_part_tagged, TessParams};
use crate::topo::{CoEdge, Edge, Face, Loop, Part};
use nurbix_mesh::TriMesh;
use nurbix_nurbs::{NurbsCurve, NurbsSurface, Vec3};
use std::cell::Cell;
use std::collections::HashMap;
use std::f64::consts::TAU;
use std::sync::Arc;

/// Why a drawing is not laid on a face.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WrapError {
    /// The drawing has no closed outline.
    Empty,
    /// The drawing's plane does not look at the face.
    Away,
    /// The drawing goes round the face and over itself, or past where the face can be seen from
    /// its plane.
    Round,
    /// The face has no parallel this far off.
    Deep,
    /// The drawing runs over the edge of the face.
    Over,
    /// What is raised or sunk meets another face.
    Meets,
    /// The faces made do not close up.
    Open,
}

impl std::fmt::Display for WrapError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            WrapError::Empty => "the drawing has no closed outline",
            WrapError::Away => "the plane of the drawing does not look at the face",
            WrapError::Round => {
                "the drawing is too large to lie on the face without covering itself"
            }
            WrapError::Deep => "the face cannot be moved this far: it bends more sharply than that",
            WrapError::Over => "the drawing runs over the edge of the face",
            WrapError::Meets => "what is raised or sunk runs into another face",
            WrapError::Open => "the faces round the drawing do not close up",
        })
    }
}

impl std::error::Error for WrapError {}

fn unit(v: Vec3) -> Vec3 {
    v * (1.0 / v.length().max(1e-300))
}

/// `v` less what of it goes along the unit `n`, as a unit vector.
fn across(v: Vec3, n: Vec3) -> Option<Vec3> {
    let w = v - n * v.dot(n);
    (w.length() > 1e-6 * v.length()).then(|| unit(w))
}

/// Where a plane looking along `up` touches the surface of `f` near `at`: the point and the
/// outward direction there.
pub fn contact(f: &Face, at: Vec3, up: Vec3) -> Option<(Vec3, Vec3)> {
    let up = unit(up);
    let out = if f.same_sense { 1.0 } else { -1.0 };
    let nearest = || {
        let (u, v) = f.surface.inverse(at, None);
        let (q, n) = (f.surface.point(u, v), f.surface.normal(u, v));
        (q.length().is_finite() && n.length() > 0.5).then(|| (q, unit(n) * out))
    };
    match &f.surface {
        Surface::Cylinder { frame, radius } => {
            let a = unit(frame.z);
            if up.dot(a).abs() > 0.9 {
                return nearest();
            }
            let n = across(up, a)?;
            let along = (at - frame.o).dot(a);
            Some((frame.o + a * along + n * (out * radius), n))
        }
        Surface::Sphere { frame, radius } => Some((frame.o + up * (out * radius), up)),
        Surface::Cone {
            frame, semi_angle, ..
        } => {
            // the line of the cone on the side that looks along `up`, nearest `at` on it
            let a = unit(frame.z);
            let Some(rho) = across(up * out, a).filter(|_| up.dot(a).abs() < 0.999) else {
                return nearest();
            };
            let (q, _) = nearest()?;
            let v = f.surface.inverse(q, None).1;
            let u = rho.dot(frame.y).atan2(rho.dot(frame.x));
            let n = f.surface.normal(u, v);
            let _ = semi_angle;
            Some((f.surface.point(u, v), unit(n) * out))
        }
        _ => nearest(),
    }
}

/// The plane of a drawing for the curved face `f`, touching it where it is nearest `at`: its Y up
/// the axis of a round face, else as upright as it goes, or its X along `x`. None where the face
/// has no direction there, or `x` stands on it.
pub fn plane_at(f: &Face, at: Vec3, x: Option<Vec3>) -> Option<Frame> {
    let (u, v) = f.surface.inverse(at, None);
    let (o, n) = (f.surface.point(u, v), f.surface.normal(u, v));
    if !o.length().is_finite() || n.length() < 0.5 {
        return None;
    }
    let n = unit(n) * if f.same_sense { 1.0 } else { -1.0 };
    let x = match x {
        Some(x) => across(x, n)?,
        None => {
            let up = match f.surface.axis() {
                Some(axis) if n.dot(unit(axis.z)).abs() < 0.99 => {
                    // (of the two ways along it the one that looks up)
                    let z = unit(axis.z);
                    let lead = [z.z, z.y, z.x].into_iter().find(|c| c.abs() > 1e-9);
                    z * lead.map_or(1.0, f64::signum)
                }
                _ if n.z.abs() < 0.99 => Vec3::new(0.0, 0.0, 1.0),
                _ => Vec3::new(0.0, 1.0, 0.0),
            };
            unit(up.cross(n))
        }
    };
    Some(Frame::new(o, n, x))
}

/// How points of the drawing's plane come onto a face.
enum How {
    /// About an axis: where the drawing touches, the way out from the axis there (from the
    /// axis' point `c`), the axis, the radius.
    Cylinder {
        c: Vec3,
        rho: Vec3,
        r: f64,
    },
    /// From the apex: the way out there, the axis from the apex into the cone, the sine and
    /// cosine of half its angle, the distance from the apex.
    Cone {
        apex: Vec3,
        rho: Vec3,
        axis: Vec3,
        sin: f64,
        cos: f64,
        far: f64,
    },
    Sphere {
        c: Vec3,
        rho: Vec3,
        r: f64,
    },
    /// The parameters at the contact, and how far they run to a unit of length.
    Torus {
        at: (f64, f64),
        per: [f64; 2],
    },
    /// Square to the drawing's plane.
    Fallen,
}

/// The way a drawing's plane is laid on a face.
pub struct Laying<'a> {
    surface: &'a Surface,
    how: How,
    plane: Frame,
    /// Where the plane touches the face, and the ways across and along the face there, square
    /// to each other and to the way out.
    o: Vec3,
    e: Vec3,
    g: Vec3,
    /// 1 where the face looks as its surface does, else -1.
    out: f64,
    hint: Cell<Option<(f64, f64)>>,
}

impl<'a> Laying<'a> {
    pub fn new(f: &'a Face, plane: &Frame) -> Result<Laying<'a>, WrapError> {
        let up = unit(plane.z);
        let (o, n) = contact(f, plane.o, up).ok_or(WrapError::Away)?;
        if n.dot(up) < 0.2 {
            return Err(WrapError::Away);
        }
        let out = if f.same_sense { 1.0 } else { -1.0 };
        let mut e = across(plane.x, n).ok_or(WrapError::Away)?;
        let mut g = n.cross(e);
        let how = match &f.surface {
            Surface::Cylinder { frame, radius } => {
                g = unit(frame.z);
                e = g.cross(n);
                How::Cylinder {
                    c: o - n * (out * radius),
                    rho: n * out,
                    r: *radius,
                }
            }
            Surface::Cone {
                frame,
                radius,
                semi_angle,
            } if semi_angle.abs() > 1e-6 => {
                let way = semi_angle.signum();
                let axis = unit(frame.z) * way;
                let (sin, cos) = semi_angle.abs().sin_cos();
                let apex = frame.o - unit(frame.z) * (radius / semi_angle.tan());
                let rho = across(o - apex, axis).ok_or(WrapError::Away)?;
                // (on the side of the apex the face is on)
                if (o - apex).dot(axis) <= 0.0 {
                    return Err(WrapError::Away);
                }
                g = axis * cos + rho * sin;
                e = g.cross(n);
                How::Cone {
                    apex,
                    rho,
                    axis,
                    sin,
                    cos,
                    far: (o - apex).length(),
                }
            }
            Surface::Sphere { frame, radius } => How::Sphere {
                c: frame.o,
                rho: n * out,
                r: *radius,
            },
            Surface::Torus {
                frame,
                major,
                minor,
            } => {
                let at = f.surface.inverse(o, None);
                // (below zero on what lies across the axis)
                let round = major + minor * at.1.cos();
                if round.abs() < 1e-6 * minor.abs() {
                    return Err(WrapError::Away);
                }
                let radial = frame.x * at.0.cos() + frame.y * at.0.sin();
                e = unit(unit(frame.z).cross(radial)) * round.signum();
                g = radial * -at.1.sin() + unit(frame.z) * at.1.cos();
                How::Torus {
                    at,
                    per: [1.0 / round.abs(), 1.0 / minor],
                }
            }
            _ => How::Fallen,
        };
        Ok(Laying {
            surface: &f.surface,
            how,
            plane: *plane,
            o,
            e,
            g,
            out,
            hint: Cell::new(None),
        })
    }

    /// A point of the drawing as lengths across and along the face from the contact.
    fn flat(&self, p: [f64; 2]) -> (f64, f64) {
        let d = self.plane.at(p[0], p[1], 0.0) - self.o;
        (d.dot(self.e), d.dot(self.g))
    }

    /// The point of the face for a point of the drawing, and the outward direction there.
    pub fn at(&self, p: [f64; 2]) -> Result<(Vec3, Vec3), WrapError> {
        let (s, t) = self.flat(p);
        match self.how {
            How::Cylinder { c, rho, r } => {
                let (sin, cos) = (s / r).sin_cos();
                let w = rho * cos + self.e * sin;
                ((s / r).abs() < TAU / 2.0 - 1e-6)
                    .then_some((c + self.g * t + w * r, w * self.out))
                    .ok_or(WrapError::Round)
            }
            How::Cone {
                apex,
                rho,
                axis,
                sin,
                cos,
                far,
            } => {
                let (x, y) = (far + t, s);
                let turn = y.atan2(x) / sin;
                if x.hypot(y) < 1e-3 * far || turn.abs() > TAU / 2.0 - 1e-6 {
                    return Err(WrapError::Round);
                }
                let (st, ct) = turn.sin_cos();
                let w = rho * ct + self.e * st;
                Ok((
                    apex + (axis * cos + w * sin) * x.hypot(y),
                    (w * cos - axis * sin) * self.out,
                ))
            }
            How::Sphere { c, rho, r } => {
                let d = s.hypot(t);
                if d / r > TAU / 2.0 - 1e-3 {
                    return Err(WrapError::Round);
                }
                let (sin, cos) = (d / r).sin_cos();
                // (sin d/r over d, whatever d)
                let k = if d > 1e-12 * r { sin / d } else { 1.0 / r };
                let w = rho * cos + (self.e * s + self.g * t) * k;
                Ok((c + w * r, w * self.out))
            }
            How::Torus { at, per } => {
                let (du, dv) = (s * per[0], t * per[1]);
                if du.abs() > TAU / 2.0 - 1e-6 || dv.abs() > TAU / 2.0 - 1e-6 {
                    return Err(WrapError::Round);
                }
                let (u, v) = (at.0 + du, at.1 + dv);
                Ok((
                    self.surface.point(u, v),
                    unit(self.surface.normal(u, v)) * self.out,
                ))
            }
            How::Fallen => {
                let (from, up) = (self.plane.at(p[0], p[1], 0.0), unit(self.plane.z));
                let size = (from - self.o).length().max(1e-6);
                let mut q = self.o + (from - self.o) - up * (from - self.o).dot(up);
                for _ in 0..60 {
                    let uv = self.surface.inverse(q, self.hint.get());
                    self.hint.set(Some(uv));
                    let on = self.surface.point(uv.0, uv.1);
                    let n = unit(self.surface.normal(uv.0, uv.1)) * self.out;
                    let look = n.dot(up);
                    if look < 0.15 || look.is_nan() {
                        return Err(WrapError::Round);
                    }
                    // the plane touching there, met along the way the drawing falls
                    let next = from + up * ((on - from).dot(n) / look);
                    let step = (next - q).length();
                    q = next;
                    if step < 1e-12 * size && (on - q).length() < 1e-9 * size {
                        return Ok((on, n));
                    }
                }
                // (the surface ends before it)
                Err(WrapError::Over)
            }
        }
    }
    /// The point of the drawing that is so far across and along the face from the contact.
    fn drawn(&self, (s, t): (f64, f64)) -> Result<[f64; 2], WrapError> {
        let (x, y, d) = (self.plane.x, self.plane.y, self.plane.o - self.o);
        let (a, b) = (s - d.dot(self.e), t - d.dot(self.g));
        let (xe, ye, xg, yg) = (x.dot(self.e), y.dot(self.e), x.dot(self.g), y.dot(self.g));
        let det = xe * yg - ye * xg;
        match det.abs() > 1e-6 {
            true => Ok([(a * yg - b * ye) / det, (b * xe - a * xg) / det]),
            false => Err(WrapError::Away),
        }
    }

    /// How far round an axis a point of the face lies (an angle, 0 where the drawing touches),
    /// and how far along; none where the face is not laid round one.
    fn round(&self, p: Vec3) -> Option<(f64, f64)> {
        match self.how {
            How::Cylinder { c, rho, .. } => {
                let d = p - c;
                Some((d.dot(self.e).atan2(d.dot(rho)), d.dot(self.g)))
            }
            How::Cone { apex, rho, .. } => {
                let d = p - apex;
                Some((d.dot(self.e).atan2(d.dot(rho)), d.length()))
            }
            How::Torus { at, per } => {
                let half = |a: f64| (a + 0.5 * TAU).rem_euclid(TAU) - 0.5 * TAU;
                let (u, v) = self.surface.inverse(p, Some(at));
                Some((half(u - at.0), half(v - at.1) / per[1]))
            }
            How::Sphere { .. } | How::Fallen => None,
        }
    }

    /// The point of the drawing that comes to lie so far round and along.
    fn unrolled(&self, (turn, along): (f64, f64)) -> Result<[f64; 2], WrapError> {
        self.drawn(match self.how {
            How::Cylinder { r, .. } => (r * turn, along),
            How::Cone { sin, far, .. } => {
                let (s, c) = (turn * sin).sin_cos();
                (along * s, along * c - far)
            }
            How::Torus { per, .. } => (turn / per[0], along),
            How::Sphere { .. } | How::Fallen => return Err(WrapError::Away),
        })
    }

    /// The point of the drawing that comes to lie on the point `p` of the face.
    pub fn from(&self, p: Vec3) -> Result<[f64; 2], WrapError> {
        if let Some(at) = self.round(p) {
            return self.unrolled(at);
        }
        match self.how {
            How::Sphere { c, rho, r } => {
                let w = p - c;
                let (x, y) = (w.dot(self.e), w.dot(self.g));
                let off = x.hypot(y);
                let k = match off > 1e-12 * r {
                    true => r * off.atan2(w.dot(rho)) / off,
                    false => 1.0,
                };
                self.drawn((x * k, y * k))
            }
            _ => {
                let d = self.plane.local(p);
                Ok([d.x, d.y])
            }
        }
    }
}

/// One stretch of an outline on the face: along it at two distances, and the wall between.
struct Stretch {
    rails: [Arc<Edge>; 2],
    wall: Face,
}

/// An outline laid on the face, walked with what it encloses on its left (seen from outside).
struct Ring {
    stretches: Vec<Stretch>,
    flat: Vec<[f64; 2]>,
}

impl Ring {
    /// The outline at one of its two distances, walked as it is or `back`.
    fn at(&self, level: usize, back: bool) -> Loop {
        let on = self.stretches.iter().map(|s| CoEdge {
            edge: s.rails[level].clone(),
            forward: true,
        });
        let ring = Loop {
            coedges: on.collect(),
        };
        match back {
            true => ring.reversed(),
            false => ring,
        }
    }
}

/// One piece of an outline on the face at the distances `off`, from `ends` to `ends`.
fn stretch(
    map: &Laying,
    seg: &Piece,
    off: [f64; 2],
    ends: [&[Vec3; 2]; 2],
    sides: [&Arc<Edge>; 2],
    tol: f64,
) -> Result<Stretch, WrapError> {
    let point = |k: f64| -> Result<[Vec3; 2], WrapError> {
        let (p, n) = map.at(seg.at(k))?;
        Ok(off.map(|d| p + n * d))
    };
    let straight = matches!(seg, Piece::Seg(Seg2::Line { .. }));
    let ((sa, ta), (sb, tb)) = (map.flat(seg.at(0.0)), map.flat(seg.at(1.0)));
    let long = (sb - sa).hypot(tb - ta);
    let line = |a: Vec3, b: Vec3| {
        Edge::spanning(
            Curve::Line {
                o: a,
                dir: unit(b - a),
            },
            a,
            b,
            0.0,
            (b - a).length(),
        )
    };
    // the plane wall over a rail that starts along `d`
    let up = ends[0][1] - ends[0][0];
    let flat = |d: Vec3| Surface::Plane(Frame::new(ends[0][0], unit(d).cross(unit(up)), d));
    let (rails, surface) = match &map.how {
        // along the axis, or from the apex
        How::Cylinder { .. } if straight && (sb - sa).abs() < 1e-10 * long => {
            let rails = [0, 1].map(|k| line(ends[0][k], ends[1][k]));
            (rails, flat(ends[1][0] - ends[0][0]))
        }
        How::Cone { far, .. }
            if straight && (sa * (far + tb) - sb * (far + ta)).abs() < 1e-10 * long * far =>
        {
            let rails = [0, 1].map(|k| line(ends[0][k], ends[1][k]));
            (rails, flat(ends[1][0] - ends[0][0]))
        }
        // round the axis
        How::Cylinder { c, rho, r } if straight && (tb - ta).abs() < 1e-10 * long => {
            let way = (sb - sa).signum();
            let start = *rho * (sa / r).cos() + map.e * (sa / r).sin();
            let axis = rho.cross(map.e) * way;
            let frame = Frame::new(*c + map.g * ta, axis, start);
            let turn = (sb - sa).abs() / r;
            let rails = [0, 1].map(|k| {
                let circle = Curve::Circle {
                    frame,
                    radius: r + map.out * off[k],
                };
                Edge::spanning(circle, ends[0][k], ends[1][k], 0.0, turn)
            });
            (rails, flat(axis.cross(start)))
        }
        _ => {
            let ends = [*ends[0], *ends[1]];
            let made = fitted(&point, &seg.breaks(), ends, tol)?.ok_or(WrapError::Round)?;
            let [a, b] = &made.nets;
            let net: Vec<Vec3> = a.iter().zip(b).flat_map(|(p, q)| [*p, *q]).collect();
            let wall = NurbsSurface::new(
                5,
                1,
                made.knots.clone(),
                vec![0.0, 0.0, 1.0, 1.0],
                a.len(),
                2,
                &net,
                &vec![1.0; net.len()],
            )
            .map_err(|_| WrapError::Open)?;
            let rail = |k: usize| {
                let curve = NurbsCurve::new_bspline(5, made.knots.clone(), &made.nets[k])
                    .map_err(|_| WrapError::Open)?;
                let curve = Curve::Nurbs(Arc::new(curve));
                Ok::<Edge, WrapError>(Edge::spanning(curve, ends[0][k], ends[1][k], 0.0, 1.0))
            };
            ([rail(0)?, rail(1)?], Surface::nurbs(wall))
        }
    };
    let rails = rails.map(Arc::new);
    let walk = |edge: &Arc<Edge>, forward| CoEdge {
        edge: edge.clone(),
        forward,
    };
    let wall = Face {
        surface,
        same_sense: true,
        loops: vec![Loop {
            coedges: vec![
                walk(&rails[0], true),
                walk(sides[1], true),
                walk(&rails[1], false),
                walk(sides[0], false),
            ],
        }],
    };
    Ok(Stretch { rails, wall })
}

/// `l`, walked with what it encloses on its left, laid on the face at the distances `off`.
fn ring(map: &Laying, l: &[Piece], off: [f64; 2], tol: f64) -> Result<Ring, WrapError> {
    let segs: Vec<Piece> = match l {
        // (a whole circle in two halves)
        [one] => vec![one.part(0.0, 0.5), one.part(0.5, 1.0)],
        l => l.to_vec(),
    };
    map.hint.set(None);
    let corners: Vec<[Vec3; 2]> = segs
        .iter()
        .map(|s| {
            let (p, n) = map.at(s.at(0.0))?;
            Ok(off.map(|d| p + n * d))
        })
        .collect::<Result<_, WrapError>>()?;
    let sides: Vec<Arc<Edge>> = corners
        .iter()
        .map(|[a, b]| {
            let d = *b - *a;
            let line = Curve::Line {
                o: *a,
                dir: unit(d),
            };
            Arc::new(Edge::spanning(line, *a, *b, 0.0, d.length()))
        })
        .collect();
    let n = segs.len();
    let stretches = (0..n)
        .map(|i| {
            let j = (i + 1) % n;
            stretch(
                map,
                &segs[i],
                off,
                [&corners[i], &corners[j]],
                [&sides[i], &sides[j]],
                tol,
            )
        })
        .collect::<Result<_, WrapError>>()?;
    Ok(Ring {
        stretches,
        flat: pieces::polygon(&segs),
    })
}

/// What a region of a drawing makes: its outline and holes at the two distances.
struct Region {
    rings: Vec<Ring>,
    /// Its area as drawn.
    area: f64,
}

fn regions(map: &Laying, drawing: &[Drawn], off: [f64; 2]) -> Result<Vec<Region>, WrapError> {
    if drawing.is_empty() {
        return Err(WrapError::Empty);
    }
    let mut loops = Vec::new();
    for p in drawing {
        loops.push((p.walked().ok_or(WrapError::Empty)?, p.area()));
    }
    let points = || {
        let pieces = loops.iter().flat_map(|l| &l.0).flatten();
        pieces.flat_map(|s| (0..8).map(|k| s.at(k as f64 / 8.0)))
    };
    // (whether it comes round onto itself, however its pieces are turned)
    let spread = points()
        .map(|p| map.flat(p))
        .fold([f64::MAX, f64::MIN, f64::MAX, f64::MIN], |b, (s, t)| {
            [b[0].min(s), b[1].max(s), b[2].min(t), b[3].max(t)]
        });
    let size = (spread[1] - spread[0]).hypot(spread[3] - spread[2]);
    if size.is_nan() || size <= 1e-9 {
        return Err(WrapError::Empty);
    }
    let tol = (1e-8 * size).max(1e-9);
    loops
        .into_iter()
        .map(|(loops, area)| {
            let rings = loops.iter().map(|l| ring(map, l, off, tol));
            Ok(Region {
                rings: rings.collect::<Result<_, WrapError>>()?,
                area,
            })
        })
        .collect()
}

/// The face of `f`'s surface over a region of the drawing at `off`.
fn cover(f: &Face, region: &Region, level: usize, off: f64) -> Result<Face, WrapError> {
    let face = |surface, level| Face {
        surface,
        same_sense: f.same_sense,
        loops: region.rings.iter().map(|r| r.at(level, false)).collect(),
    };
    if off == 0.0 {
        return Ok(face(f.surface.clone(), level));
    }
    // (told within the region: a free-form face may bend more sharply elsewhere)
    let below = face(f.surface.clone(), level);
    let moved = crate::shell::Offsetable::of(f).and_then(|o| o.moved(&below, -off));
    let surface = moved.ok_or(WrapError::Deep)?;
    if let Surface::Cone {
        frame,
        radius,
        semi_angle,
    } = &surface
    {
        // (it must not come to the cone's tip on the way)
        let beyond = |p: Vec3| radius + frame.local(p).z * semi_angle.tan() <= 1e-9;
        let mut on = below.loops.iter().flat_map(|l| &l.coedges);
        if on.any(|c| beyond(c.edge.start)) {
            return Err(WrapError::Deep);
        }
    }
    Ok(face(surface, level))
}

fn walls(region: &Region) -> impl Iterator<Item = &Face> {
    region
        .rings
        .iter()
        .flat_map(|r| &r.stretches)
        .map(|s| &s.wall)
}

/// The solid over (or under) a drawing laid on face `face` of `part`, between the distances
/// `from` and `to` from it (outwards positive), `from` the lower one.
pub fn block(
    part: &Part,
    face: usize,
    drawing: &[Drawn],
    plane: &Frame,
    from: f64,
    to: f64,
) -> Result<Part, WrapError> {
    let f = part.faces.get(face).ok_or(WrapError::Away)?;
    let map = Laying::new(f, plane)?;
    let all = regions(&map, drawing, [from, to])?;
    let (mut faces, mut names) = (Vec::new(), Vec::new());
    for (k, region) in all.iter().enumerate() {
        faces.push(cover(f, region, 1, to)?);
        names.push(format!("top{k}"));
        faces.push(cover(f, region, 0, from)?.turned_over());
        names.push(format!("under{k}"));
        for (i, wall) in walls(region).enumerate() {
            faces.push(wall.clone());
            names.push(format!("side{k}.{i}"));
        }
    }
    let made = Part {
        name: "wrapped".into(),
        faces,
        names,
        ..Default::default()
    };
    let (mut mesh, _, report) = tessellate_part_tagged(&made, &TessParams::for_part(&made));
    mesh.weld(1e-7 * size_of(&made));
    match report.failed_faces == 0 && mesh.is_watertight() && mesh.signed_volume() > 0.0 {
        true => Ok(made),
        false => Err(WrapError::Open),
    }
}

/// The solid a drawing raised or sunk by `height` (as [`emboss`] takes it) adds to `part` or
/// takes from it, to be used again elsewhere: it goes a little past the face, unless the face
/// ends under it.
pub fn tool(
    part: &Part,
    face: usize,
    drawing: &[Drawn],
    plane: &Frame,
    height: f64,
) -> Result<Part, WrapError> {
    let f = part.faces.get(face).ok_or(WrapError::Away)?;
    let size = size_of(part);
    let past = match height == 0.0 {
        true => 1e-3 * size,
        false => (0.1 * height.abs()).min(1e-3 * size),
    };
    let over = || {
        let all = regions(&Laying::new(f, plane)?, drawing, [0.0, height])?;
        Ok::<bool, WrapError>(!inside(f, &all, size))
    };
    let from = match height > 0.0 && over()? {
        true => 0.0,
        false => -past,
    };
    match height < 0.0 {
        true => block(part, face, drawing, plane, height, past),
        false => block(part, face, drawing, plane, from, height.max(past)),
    }
}

/// The outlines of the face `f` laid out flat in the plane of a drawing for it, each a chain of
/// points: what is drawn over a line there lies on it on the face. A face right round an axis is
/// cut open at the back.
pub fn laid_out(f: &Face, plane: &Frame, sag: f64) -> Result<Vec<Vec<[f64; 2]>>, WrapError> {
    let laying = Laying::new(f, plane)?;
    let mut uses: HashMap<*const Edge, usize> = HashMap::new();
    for c in f.loops.iter().flat_map(|l| &l.coedges) {
        *uses.entry(Arc::as_ptr(&c.edge)).or_default() += 1;
    }
    let mut out = Vec::new();
    // (how far along the back it goes)
    let mut back: Option<[f64; 2]> = None;
    const HALF: f64 = 0.5 * TAU;
    let edges = f.loops.iter().flat_map(|l| &l.coedges).map(|c| &c.edge);
    for e in edges.filter(|e| uses[&Arc::as_ptr(e)] == 1 && !e.is_degenerate()) {
        let mut chain: Vec<[f64; 2]> = Vec::new();
        let mut prev: Option<(f64, f64)> = None;
        for p in e.polyline(sag) {
            let Some(at) = laying.round(p) else {
                chain.push(laying.from(p)?);
                continue;
            };
            if let Some(was) = prev.filter(|was| (at.0 - was.0).abs() > HALF) {
                let (to, from) = (HALF - was.0.abs(), HALF - at.0.abs());
                let k = to / (to + from).max(1e-300);
                let along = was.1 + (at.1 - was.1) * k;
                let [lo, hi] = back.get_or_insert([along, along]);
                (*lo, *hi) = (lo.min(along), hi.max(along));
                let side = HALF.copysign(was.0);
                chain.push(laying.unrolled((side, along))?);
                out.push(std::mem::take(&mut chain));
                chain.push(laying.unrolled((-side, along))?);
            }
            chain.push(laying.unrolled(at)?);
            prev = Some(at);
        }
        out.push(chain);
    }
    if let Some([lo, hi]) = back.filter(|[lo, hi]| hi > lo) {
        for side in [-HALF, HALF] {
            out.push(vec![
                laying.unrolled((side, lo))?,
                laying.unrolled((side, hi))?,
            ]);
        }
    }
    out.retain(|l| l.len() > 1);
    Ok(out)
}

fn size_of(part: &Part) -> f64 {
    let size = part.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
    size.max(1e-9)
}

type Box3 = (Vec3, Vec3);

fn box_of(points: impl Iterator<Item = Vec3>) -> Box3 {
    points.fold(
        (
            Vec3::new(1e300, 1e300, 1e300),
            Vec3::new(-1e300, -1e300, -1e300),
        ),
        |(lo, hi), p| {
            (
                Vec3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z)),
                Vec3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z)),
            )
        },
    )
}

fn apart(a: &Box3, b: &Box3, by: f64) -> bool {
    a.0.x > b.1.x + by
        || b.0.x > a.1.x + by
        || a.0.y > b.1.y + by
        || b.0.y > a.1.y + by
        || a.0.z > b.1.z + by
        || b.0.z > a.1.z + by
}

/// How far two segments are from each other.
fn between(a: [Vec3; 2], b: [Vec3; 2]) -> f64 {
    let (d1, d2, r) = (a[1] - a[0], b[1] - b[0], a[0] - b[0]);
    let (l1, l2, f) = (d1.dot(d1), d2.dot(d2), d2.dot(r));
    let (c, m) = (d1.dot(r), d1.dot(d2));
    let den = l1 * l2 - m * m;
    let mut s = match den > 1e-14 * l1 * l2 {
        true => ((m * f - c * l2) / den).clamp(0.0, 1.0),
        false => 0.0,
    };
    let mut t = if l2 > 0.0 { (m * s + f) / l2 } else { 0.0 };
    if !(0.0..=1.0).contains(&t) {
        t = t.clamp(0.0, 1.0);
        s = if l1 > 0.0 {
            ((m * t - c) / l1).clamp(0.0, 1.0)
        } else {
            0.0
        };
    }
    (a[0] + d1 * s - b[0] - d2 * t).length()
}

/// The area a polygon encloses.
fn area_of(poly: &[[f64; 2]]) -> f64 {
    let n = poly.len();
    let part = |i: usize| {
        let (a, b) = (poly[i], poly[(i + 1) % n]);
        0.5 * (a[0] * b[1] - b[0] * a[1])
    };
    (0..n).map(part).sum::<f64>().abs()
}

fn from_mesh(m: &TriMesh, p: Vec3) -> f64 {
    let near = |t: usize| {
        let [a, b, c] = m.triangle_vertices(t);
        (nurbix_mesh::deviation::closest_on_triangle(p, a, b, c).0 - p).length()
    };
    (0..m.triangles.len()).map(near).fold(f64::MAX, f64::min)
}

/// Whether the regions lie inside the face `f`, clear of its outlines, with none of the face's
/// outlines within them.
fn inside(f: &Face, all: &[Region], size: f64) -> bool {
    let (defl, gap) = (2e-5 * size, 1e-4 * size);
    let mut uses: HashMap<*const Edge, usize> = HashMap::new();
    for c in f.loops.iter().flat_map(|l| &l.coedges) {
        *uses.entry(Arc::as_ptr(&c.edge)).or_default() += 1;
    }
    // (a seam is no outline)
    let rim: Vec<Vec<Vec3>> = f
        .loops
        .iter()
        .flat_map(|l| &l.coedges)
        .filter(|c| uses[&Arc::as_ptr(&c.edge)] == 1 && !c.edge.is_degenerate())
        .map(|c| c.edge.polyline(defl))
        .collect();
    let rim: Vec<(Box3, Vec<Vec3>)> = rim
        .into_iter()
        .flat_map(|p| {
            let cut: Vec<Vec<Vec3>> = p.windows(2).map(<[Vec3]>::to_vec).collect();
            cut.chunks(16)
                .map(|c| {
                    let mut run = vec![c[0][0]];
                    run.extend(c.iter().map(|s| s[1]));
                    (box_of(run.iter().copied()), run)
                })
                .collect::<Vec<_>>()
        })
        .collect();
    let drawn = || all.iter().flat_map(|r| &r.rings).flat_map(|r| &r.stretches);
    for s in drawn() {
        let line = s.rails[0].polyline(defl);
        let own = box_of(line.iter().copied());
        for (b, run) in rim.iter().filter(|(b, _)| !apart(&own, b, gap)) {
            let _ = b;
            let close = |p: &[Vec3]| {
                run.windows(2)
                    .any(|q| between([p[0], p[1]], [q[0], q[1]]) < gap)
            };
            if line.windows(2).any(close) {
                return false;
            }
        }
    }
    let params = TessParams {
        deflection: 1e-4 * size,
        max_angle: 0.1,
        refine: true,
    };
    let Some(mesh) = tessellate_face(f, &params) else {
        return false;
    };
    all.iter().all(|r| {
        let rings = r.rings.iter();
        let mut starts = rings.map(|ring| ring.stretches[0].rails[0].start);
        if starts.any(|p| from_mesh(&mesh, p) > 3e-4 * size) {
            return false;
        }
        // an outline of the face inside the region: a hole that would be covered
        let own = Face {
            surface: f.surface.clone(),
            same_sense: f.same_sense,
            loops: r.rings.iter().map(|r| r.at(0, false)).collect(),
        };
        let edges = own.loops.iter().flat_map(|l| &l.coedges);
        let around = box_of(edges.flat_map(|c| c.edge.polyline(defl)));
        let near: Vec<Vec3> = rim
            .iter()
            .filter(|(b, _)| !apart(&around, b, 0.2 * size_of_box(&around)))
            .map(|(_, run)| run[0])
            .collect();
        if near.is_empty() {
            return true;
        }
        tessellate_face(&own, &params)
            .is_some_and(|m| near.iter().all(|p| from_mesh(&m, *p) > 3e-4 * size))
    })
}

fn size_of_box(b: &Box3) -> f64 {
    (b.1 - b.0).length()
}

/// The triangles of `mesh` that come within `reach` of the box `b`.
fn near_box(mesh: &TriMesh, b: &Box3, reach: f64) -> TriMesh {
    let keep = |t: &[u32; 3]| {
        let of = box_of(t.iter().map(|i| mesh.vertices[*i as usize]));
        !apart(&of, b, reach)
    };
    TriMesh {
        vertices: mesh.vertices.clone(),
        triangles: mesh.triangles.iter().filter(|t| keep(t)).copied().collect(),
        ..Default::default()
    }
}

/// `part` with a drawing laid on its face `face` and raised by `height` from it (sunk where
/// that is negative; with 0 the face is parted along the drawing), as step `place` of its
/// history: faces keep their names, the new ones are the step's own.
pub fn emboss(
    part: &Part,
    face: usize,
    drawing: &[Drawn],
    plane: &Frame,
    height: f64,
    place: usize,
) -> Result<Part, WrapError> {
    let f = part.faces.get(face).ok_or(WrapError::Away)?;
    // (faces on one surface made one first, as any other step leaves them)
    let mut whole = crate::unify::unify(part);
    crate::naming::inherit(&mut whole, part, None, place);
    let size = size_of(part);
    let up = unit(plane.z);
    let touch = contact(f, plane.o, up).ok_or(WrapError::Away)?.0;
    let off = |i: usize| {
        let params = TessParams {
            deflection: 1e-3 * size,
            max_angle: 0.2,
            refine: true,
        };
        tessellate_face(&whole.faces[i], &params).map_or(f64::MAX, |m| from_mesh(&m, touch))
    };
    let on = |g: &Face| g.same_sense == f.same_sense && same_surface(&g.surface, &f.surface, size);
    let on: Vec<usize> = (0..whole.faces.len())
        .filter(|i| on(&whole.faces[*i]))
        .collect();
    let now = match on.as_slice() {
        [] => return Err(WrapError::Away),
        [one] => *one,
        many => {
            let offs: Vec<f64> = many.iter().map(|i| off(*i)).collect();
            let best = (0..many.len()).min_by(|a, b| offs[*a].total_cmp(&offs[*b]));
            many[best.unwrap_or(0)]
        }
    };
    match laid_in(&whole, now, drawing, plane, height, place) {
        Err(why @ (WrapError::Over | WrapError::Open | WrapError::Meets)) if height != 0.0 => {
            let over = why == WrapError::Over;
            joined(&whole, now, drawing, plane, height, place, over)
        }
        made => made,
    }
}

/// The drawing raised or sunk as a solid of its own, joined to the body or cut from it.
fn joined(
    part: &Part,
    face: usize,
    drawing: &[Drawn],
    plane: &Frame,
    height: f64,
    place: usize,
    over: bool,
) -> Result<Part, WrapError> {
    use nurbix_mesh::csg::BoolOp;
    // (a little past the face, so that the two cross there; what is raised over the face's edge
    // begins right at the face)
    let past = (0.1 * height.abs()).min(1e-3 * size_of(part));
    let ways = match height > 0.0 {
        true if over => vec![(0.0, height)],
        true => vec![(-past, height), (0.0, height)],
        false if over => vec![(height, 0.0)],
        false => vec![(height, past)],
    };
    let op = match height > 0.0 {
        true => BoolOp::Union,
        false => BoolOp::Subtract,
    };
    let mut found = Err(match over {
        true => WrapError::Over,
        false => WrapError::Meets,
    });
    for (from, to) in ways {
        let tool = block(part, face, drawing, plane, from, to)?;
        if let Ok(cut) = crate::exact::boolean_told(part, &tool, op, &mut 0.0) {
            found = Ok((crate::unify::unify(&cut), tool));
            break;
        }
    }
    let (mut made, tool) = found?;
    let size = size_of(part);
    match (solid_of(part, size).1, solid_of(&made, size).1) {
        (Some(was), Some(is)) if (is - was) * height > 0.0 => {
            crate::naming::inherit(&mut made, part, Some(&tool), place);
            Ok(made)
        }
        _ => Err(match over {
            true => WrapError::Over,
            false => WrapError::Meets,
        }),
    }
}

/// The drawing put into the face as it is.
fn laid_in(
    part: &Part,
    face: usize,
    drawing: &[Drawn],
    plane: &Frame,
    height: f64,
    place: usize,
) -> Result<Part, WrapError> {
    let f = part.faces.get(face).ok_or(WrapError::Away)?;
    let size = size_of(part);
    let map = Laying::new(f, plane)?;
    let scribed = height == 0.0;
    // (drawn only: the walls between are not used, but there must be some)
    let off = if scribed { 1e-3 * size } else { height };
    let mut all = regions(&map, drawing, [0.0, off])?;
    if !inside(f, &all, size) {
        return Err(WrapError::Over);
    }
    if scribed {
        for s in all
            .iter_mut()
            .flat_map(|r| &mut r.rings)
            .flat_map(|r| &mut r.stretches)
        {
            let mut e = (*s.rails[0]).clone();
            e.parting = true;
            s.rails[0] = Arc::new(e);
        }
    }
    // what is left of the face: outside every region, and in the holes of each
    let first = |r: &Region| r.rings[0].flat[0];
    let mut rest: Vec<(f64, Vec<Loop>)> = Vec::new();
    let mut holes: Vec<(&Ring, usize)> = Vec::new();
    for r in &all {
        for hole in &r.rings[1..] {
            holes.push((hole, rest.len()));
            let area = area_of(&hole.flat);
            rest.push((area, vec![hole.at(0, true)]));
        }
    }
    let mut outside = f.loops.clone();
    for r in &all {
        let round = holes.iter().filter(|(h, _)| contains(&h.flat, first(r)));
        let least = round.min_by(|a, b| rest[a.1].0.total_cmp(&rest[b.1].0));
        let edge = r.rings[0].at(0, true);
        match least {
            Some((_, i)) => rest[*i].1.push(edge),
            None => outside.push(edge),
        }
    }
    let of = |loops| Face {
        surface: f.surface.clone(),
        same_sense: f.same_sense,
        loops,
    };
    let named = part.names.len() == part.faces.len();
    let own = |i: usize| match named {
        true => part.names[i].clone(),
        false => format!("0.f{i}"),
    };
    let (mut faces, mut names) = (Vec::new(), Vec::new());
    for (i, old) in part.faces.iter().enumerate() {
        if i != face {
            faces.push(old.clone());
            names.push(own(i));
            continue;
        }
        let mut pieces = crate::exact::without_seams(f, vec![outside.clone()], size);
        pieces.extend(rest.iter().map(|r| r.1.clone()));
        for (k, loops) in pieces.into_iter().enumerate() {
            faces.push(of(loops));
            names.push(match k {
                0 => own(i),
                k => format!("{}#{k}", own(i)),
            });
        }
    }
    let mut area = 0.0;
    for (k, region) in all.iter().enumerate() {
        area += region.area;
        let level = usize::from(!scribed);
        faces.push(cover(f, region, level, if scribed { 0.0 } else { height })?);
        names.push(format!("{place}.t.top{k}"));
        if !scribed {
            for (i, wall) in walls(region).enumerate() {
                faces.push(wall.clone());
                names.push(format!("{place}.t.side{k}.{i}"));
            }
        }
    }
    let made = Part {
        name: part.name.clone(),
        color: part.color,
        faces,
        names,
        ..Default::default()
    };
    check(part, &made, &all, area, height)?;
    Ok(made)
}

/// The triangles of `part`, as fine as for display, and its volume where they close.
fn solid_of(part: &Part, size: f64) -> (TriMesh, Option<f64>) {
    let (mut mesh, tags, report) = tessellate_part_tagged(part, &TessParams::for_part(part));
    let volume = crate::massprops::mass_props(part, &mesh, &tags).volume;
    mesh.weld(1e-7 * size);
    let whole = report.failed_faces == 0 && mesh.is_watertight();
    (mesh, whole.then_some(volume))
}

/// Whether the faces of `made` close up as those of `part` did, with what was asked for added,
/// and nothing going through anything.
fn check(
    part: &Part,
    made: &Part,
    all: &[Region],
    area: f64,
    height: f64,
) -> Result<(), WrapError> {
    let size = size_of(part);
    let ((before, was), (after, is)) = (solid_of(part, size), solid_of(made, size));
    match (was, is) {
        (Some(was), Some(is)) => {
            // (on a tight bend more or less of it than flat)
            let (change, flat) = (is - was, area * height);
            let noise = 1e-6 * was.abs();
            let fits = |c: f64| c * flat.signum() > 0.2 * flat.abs() && c.abs() < 5.0 * flat.abs();
            if !fits(change) && (change - flat).abs() > noise {
                return Err(WrapError::Open);
            }
        }
        (None, None) if !before.is_watertight() => {}
        _ => return Err(WrapError::Open),
    }
    let rails = all.iter().flat_map(|r| &r.rings).flat_map(|r| &r.stretches);
    let around = box_of(rails.flat_map(|s| {
        s.rails
            .iter()
            .flat_map(|e| e.polyline(1e-3 * size))
            .collect::<Vec<_>>()
    }));
    let crossings = |m: &TriMesh| {
        nurbix_mesh::heal::self_intersections(&near_box(m, &around, height.abs() + 1e-3 * size))
    };
    let now = crossings(&after);
    if now > 0 && now > crossings(&before) {
        return Err(WrapError::Meets);
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::boolean::boolean;
    use crate::primitives::{box_part, cone_part, cylinder_part, sphere_part, torus_part};
    use crate::profile::{Loop2, Profile};
    use crate::xform::Xform;
    use nurbix_mesh::csg::BoolOp;
    use std::f64::consts::PI;

    fn v(x: f64, y: f64, z: f64) -> Vec3 {
        Vec3::new(x, y, z)
    }

    fn moved(p: Part, z: f64) -> Part {
        p.transformed(&Xform::translation(v(0.0, 0.0, z)))
    }

    fn volume(p: &Part) -> f64 {
        solid_of(p, size_of(p)).1.expect("a closed solid")
    }

    fn near(got: f64, want: f64, by: f64) {
        assert!((got - want).abs() < by, "{got}, not {want}");
    }

    fn outline(q: &[[f64; 2]]) -> Loop2 {
        let n = q.len();
        let side = |i: usize| Seg2::Line {
            a: q[i],
            b: q[(i + 1) % n],
        };
        Loop2 {
            segs: (0..n).map(side).collect(),
        }
    }

    fn circle(x: f64, y: f64, r: f64) -> Loop2 {
        Loop2 {
            segs: vec![Seg2::Arc {
                center: [x, y],
                r,
                a0: 0.0,
                a1: TAU,
            }],
        }
    }

    fn solo(outer: Loop2) -> Drawn {
        with_holes(outer, Vec::new())
    }

    fn with_holes(outer: Loop2, holes: Vec<Loop2>) -> Drawn {
        (&Profile { outer, holes }).into()
    }

    /// An L, an O with a dot in it, a triangle.
    fn word() -> Vec<Drawn> {
        vec![
            solo(outline(&[
                [-16.0, 0.0],
                [-9.0, 0.0],
                [-9.0, 2.0],
                [-14.0, 2.0],
                [-14.0, 12.0],
                [-16.0, 12.0],
            ])),
            with_holes(circle(0.0, 6.0, 6.0), vec![circle(0.0, 6.0, 4.0)]),
            solo(circle(0.0, 6.0, 1.5)),
            solo(outline(&[[9.0, 0.0], [17.0, 1.0], [12.0, 11.0]])),
        ]
    }

    fn area(drawing: &[Drawn]) -> f64 {
        drawing.iter().map(Drawn::area).sum()
    }

    /// The plane that touches a round body about the Z axis `z` up it, `turn` round, looking
    /// `out` or in.
    fn touching(turn: f64, r: f64, z: f64, out: bool) -> Frame {
        let d = v(turn.cos(), turn.sin(), 0.0);
        let n = d * if out { 1.0 } else { -1.0 };
        Frame::new(d * r + v(0.0, 0.0, z), n, v(0.0, 0.0, 1.0).cross(n))
    }

    /// The face of `p` on a cylinder of radius `r`.
    fn round_face(p: &Part, r: f64) -> usize {
        let on = |f: &Face| matches!(f.surface, Surface::Cylinder { radius, .. } if (radius - r).abs() < 1e-9);
        p.faces.iter().position(on).unwrap()
    }

    #[test]
    fn a_word_stands_on_a_rod_and_in_a_bore() {
        let word = word();
        let rod = cylinder_part(20.0, 60.0);
        let bore = moved(cylinder_part(20.0, 80.0), -10.0);
        let tube = boolean(&cylinder_part(30.0, 60.0), &bore, BoolOp::Subtract).unwrap();
        // (what stands on a round face grows wider outwards, in a bore narrower)
        for (body, out, wider) in [(&rod, true, 1.0), (&tube, false, -1.0)] {
            let face = round_face(body, 20.0);
            for turn in [0.0, 2.0] {
                for h in [1.5, -1.5] {
                    let plane = touching(turn, 20.0, 24.0, out);
                    let made = emboss(body, face, &word, &plane, h, 3).unwrap();
                    let want = area(&word) * h * (1.0 + wider * h / 40.0);
                    near(volume(&made) - volume(body), want, 0.02);
                    // four tops, sixteen walls (circles in halves), the face within the O
                    assert_eq!(made.faces.len(), body.faces.len() + 4 + 15 + 1);
                    assert!(
                        made.names.iter().any(|n| n == "3.t.side1.0"),
                        "{:?}",
                        made.names
                    );
                }
            }
        }
    }

    #[test]
    fn lengths_drawn_are_lengths_on_the_face() {
        // on a cone, which rolls off flat: a band twelve wide and four high, parted
        let cone = cone_part(30.0, 80.0);
        let slant = 30.0f64.hypot(80.0);
        let band = [solo(outline(&[
            [-6.0, 0.0],
            [6.0, 0.0],
            [6.0, 4.0],
            [-6.0, 4.0],
        ]))];
        for turn in [0.0f64, 2.5] {
            let d = v(turn.cos(), turn.sin(), 0.0);
            let n = d * (80.0 / slant) + v(0.0, 0.0, 30.0 / slant);
            let at = d * (30.0 * (1.0 - 25.0 / 80.0)) + v(0.0, 0.0, 25.0);
            let plane = Frame::new(at, n, v(0.0, 0.0, 1.0).cross(d));
            let made = emboss(&cone, 0, &band, &plane, 0.0, 1).unwrap();
            assert_eq!(made.faces.len(), 3);
            let (mesh, tags, _) = tessellate_part_tagged(&made, &TessParams::for_part(&made));
            let areas = crate::massprops::face_areas(&made, &mesh, &tags);
            near(areas[2], 48.0, 1e-3);
            near(volume(&made), volume(&cone), 1.0);
            // (and it stays parted)
            assert_eq!(crate::unify::unify(&made).faces.len(), 3);
        }
    }

    #[test]
    fn a_dot_on_a_ball_and_a_ring() {
        let dot = [solo(circle(0.0, 0.0, 6.0))];
        // a cap as wide as the dot is, measured over the ball
        let ball = sphere_part(25.0);
        let cap = TAU * (1.0 - (6.0f64 / 25.0).cos());
        for d in [v(0.3, -0.8, 0.4), v(0.0, 0.0, 1.0), v(1.0, 0.0, 0.0)] {
            let d = unit(d);
            let plane = Frame::new(d * 25.0, d, v(0.1, 1.0, 0.3).cross(d));
            let face = usize::from(d.z < 0.0);
            for h in [1.0f64, -1.0] {
                let made = emboss(&ball, face, &dot, &plane, h, 1).unwrap();
                let want = cap * ((25.0 + h).powi(3) - 25.0f64.powi(3)) / 3.0;
                near(volume(&made) - volume(&ball), want, 0.03);
            }
        }
        // on the outside of a ring, over both its seams
        let ring = torus_part(60.0, 20.0);
        let plane = touching(0.0, 80.0, 0.0, true);
        let made = emboss(&ring, 0, &dot, &plane, 1.0, 1).unwrap();
        // (its area there: as drawn, narrower above and below the middle)
        let own = 36.0 * PI * (1.0 - 9.0 / (2.0 * 20.0 * 80.0));
        near(
            volume(&made) - volume(&ring),
            own * (1.0 + 0.5 * (1.0 / 20.0 + 1.0 / 80.0)),
            0.3,
        );
    }

    #[test]
    fn what_runs_over_an_edge_or_through_a_wall_is_joined_or_cut() {
        let word = word();
        let rod = cylinder_part(20.0, 60.0);
        let face = round_face(&rod, 20.0);
        // raised over the end: whole all the same
        let plane = touching(2.0, 20.0, 54.0, true);
        let made = emboss(&rod, face, &word, &plane, 1.5, 1).unwrap();
        near(
            volume(&made) - volume(&rod),
            area(&word) * 1.5 * (1.0 + 1.5 / 40.0),
            0.02,
        );
        // a groove to past both ends: an eighth of the way round, two deep
        let wide = 20.0 * PI / 4.0;
        let groove = [solo(outline(&[
            [0.0, -10.0],
            [wide, -10.0],
            [wide, 70.0],
            [0.0, 70.0],
        ]))];
        let made = emboss(
            &rod,
            face,
            &groove,
            &touching(0.3, 20.0, 0.0, true),
            -2.0,
            1,
        )
        .unwrap();
        near(
            volume(&rod) - volume(&made),
            PI / 8.0 * (400.0 - 324.0) * 60.0,
            0.05,
        );
        // through a wall two thick
        let bore = moved(cylinder_part(18.0, 80.0), -10.0);
        let tube = boolean(&rod, &bore, BoolOp::Subtract).unwrap();
        let plane = touching(2.0, 20.0, 24.0, true);
        let made = emboss(&tube, round_face(&tube, 20.0), &word, &plane, -4.0, 1).unwrap();
        near(
            volume(&tube) - volume(&made),
            area(&word) * 2.0 * 0.95,
            0.03,
        );
    }

    #[test]
    fn a_small_island_in_a_barrels_side_stays() {
        // the side is a tube bent round an axis it crosses, seen from across that axis: small
        // walls through it went unseen, and the island with them
        use crate::profile::{revolve_local, ProfileAxis};
        let half = 25.0f64.atan2(30.0);
        let line = |a, b| Seg2::Line { a, b };
        let outer = Loop2 {
            segs: vec![
                line([0.0, -25.0], [20.0, -25.0]),
                Seg2::Arc {
                    center: [-10.0, 0.0],
                    r: 30.0f64.hypot(25.0),
                    a0: -half,
                    a1: half,
                },
                line([20.0, 25.0], [0.0, 25.0]),
                line([0.0, 25.0], [0.0, -25.0]),
            ],
        };
        let side = Profile {
            outer,
            holes: Vec::new(),
        };
        let barrel = revolve_local(&side, ProfileAxis::Y, TAU).unwrap();
        let bent = |f: &Face| matches!(f.surface, Surface::Torus { .. });
        let face = barrel.faces.iter().position(bent).unwrap();
        let square = |c: [f64; 2], h: f64| {
            outline(&[
                [c[0] - h, c[1] - h],
                [c[0] + h, c[1] - h],
                [c[0] + h, c[1] + h],
                [c[0] - h, c[1] + h],
            ])
        };
        // over the barrel's end, so that it is cut out as a solid
        let f = &barrel.faces[face];
        let (at, n) = contact(f, v(-21.0, -22.0, 6.0), v(-1.0, -0.6, 0.3)).unwrap();
        let plane = Frame::new(at, n, v(0.0, 1.0, 0.0));
        let sunk = |holes: Vec<Loop2>| {
            let drawing = [with_holes(square([0.0, 0.0], 4.5), holes)];
            emboss(&barrel, face, &drawing, &plane, -1.5, 1).unwrap()
        };
        let (plain, island) = (sunk(Vec::new()), sunk(vec![square([0.3, 0.2], 0.35)]));
        assert_eq!(island.faces.len(), plain.faces.len() + 5);
        near(volume(&island) - volume(&plain), 0.49 * 1.5, 0.1);
    }

    #[test]
    fn a_cut_under_something_raised_leaves_that_as_it_is() {
        let rod = cylinder_part(20.0, 60.0);
        let (face, plane) = (round_face(&rod, 20.0), touching(0.0, 20.0, 30.0, true));
        let square = outline(&[[-4.0, -4.0], [4.0, -4.0], [4.0, 4.0], [-4.0, 4.0]]);
        let raised = emboss(&rod, face, &[solo(square)], &plane, 2.0, 1).unwrap();
        let face = round_face(&raised, 20.0);
        let disc = [solo(circle(4.0, 0.0, 3.0))];
        let made = emboss(&raised, face, &disc, &plane, -2.0, 2).unwrap();
        let want = PI * 9.0 * 2.0 * (1.0 - 2.0 / 40.0);
        near(volume(&raised) - volume(&made), want, 0.01);
    }

    #[test]
    fn a_smooth_curve_goes_on_as_one_wall() {
        use crate::pieces::Piece;
        // an ellipse, and a spline that closes with a line
        let through = [
            [-9.0, 8.0],
            [-4.0, 14.0],
            [2.0, 11.0],
            [5.0, 15.0],
            [9.0, 8.0],
        ];
        let through: Vec<Vec3> = through.iter().map(|p| v(p[0], p[1], 0.0)).collect();
        let curve = nurbix_nurbs::fit::interpolate_curve(&through, 3).unwrap();
        let curve = Piece::Curve(Arc::new(curve), [0.0, 1.0]);
        let base = Seg2::Line {
            a: [9.0, 8.0],
            b: [-9.0, 8.0],
        };
        let drawing = [
            Drawn {
                outer: vec![Piece::Ellipse(
                    [[0.0, 0.0], [8.0, 2.0], [-1.0, 4.0]],
                    [0.0, TAU],
                )],
                holes: Vec::new(),
            },
            Drawn {
                outer: vec![curve, Piece::Seg(base)],
                holes: Vec::new(),
            },
        ];
        near(drawing[0].area(), PI * 34.0, 1e-6);
        let rod = cylinder_part(20.0, 60.0);
        let (face, plane) = (round_face(&rod, 20.0), touching(2.0, 20.0, 24.0, true));
        for h in [1.5, -1.5] {
            let made = emboss(&rod, face, &drawing, &plane, h, 1).unwrap();
            assert_eq!(made.faces.len(), 3 + 2 + 2 + 2);
            let want = area(&drawing) * h * (1.0 + h / 40.0);
            near(volume(&made) - volume(&rod), want, 0.02);
        }
    }

    #[test]
    fn a_face_in_two_halves_takes_a_drawing_over_both() {
        let rod = cylinder_part(20.0, 60.0);
        let half = |x: f64| {
            let block = box_part(60.0, 60.0, 80.0);
            let block = block.transformed(&Xform::translation(v(x, -30.0, -10.0)));
            boolean(&rod, &block, BoolOp::Intersect).unwrap()
        };
        let both = boolean(&half(0.0), &half(-60.0), BoolOp::Union).unwrap();
        let round = round_face(&both, 20.0);
        assert!(both.faces.len() > 3);
        let made = emboss(
            &both,
            round,
            &word(),
            &touching(PI / 2.0, 20.0, 24.0, true),
            1.5,
            1,
        );
        let want = area(&word()) * 1.5 * (1.0 + 1.5 / 40.0);
        near(volume(&made.unwrap()) - volume(&rod), want, 0.02);
    }

    #[test]
    fn a_face_is_laid_out_as_its_drawing_is_laid_on() {
        // to a point of the face and back, on each kind
        let (rod, cone) = (cylinder_part(20.0, 60.0), cone_part(30.0, 80.0));
        let (ball, ring) = (sphere_part(25.0), torus_part(60.0, 20.0));
        let slope = unit(v(80.0, 0.0, 30.0));
        let cases = [
            (&rod, touching(0.0, 20.0, 24.0, true)),
            (
                &cone,
                Frame::new(v(15.0, 0.0, 40.0), slope, v(0.0, 1.0, 0.0)),
            ),
            (&ball, touching(0.0, 25.0, 0.0, true)),
            (&ring, touching(0.0, 80.0, 0.0, true)),
        ];
        for (part, plane) in cases {
            let on = |f: &&Face| !matches!(f.surface, Surface::Plane(_));
            let laying = Laying::new(part.faces.iter().find(on).unwrap(), &plane).unwrap();
            for p in [[0.0, 0.0], [7.0, -3.0], [-12.0, 9.0]] {
                let q = laying.from(laying.at(p).unwrap().0).unwrap();
                assert!((q[0] - p[0]).hypot(q[1] - p[1]) < 1e-9, "{q:?}, not {p:?}");
            }
        }
        // a rod's wall is a sheet as long as the way round, cut open at the back
        let plane = touching(2.0, 20.0, 24.0, true);
        let sheet = laid_out(&rod.faces[round_face(&rod, 20.0)], &plane, 1e-3).unwrap();
        let points = || sheet.iter().flatten();
        let span = |k: usize| {
            let ends = points().fold((f64::MAX, f64::MIN), |(l, h), p| (l.min(p[k]), h.max(p[k])));
            [ends.0, ends.1]
        };
        for (got, want) in [(span(0), [-20.0 * PI, 20.0 * PI]), (span(1), [-24.0, 36.0])] {
            near(got[0], want[0], 1e-9);
            near(got[1], want[1], 1e-9);
        }
        let on_rim = |p: &[f64; 2]| {
            let ends = (p[1] + 24.0).abs().min((p[1] - 36.0).abs());
            ends.min(20.0 * PI - p[0].abs()) < 1e-9
        };
        assert!(points().all(on_rim));
    }

    #[test]
    fn the_solid_of_a_drawing_does_elsewhere_what_the_drawing_does() {
        let rod = cylinder_part(20.0, 60.0);
        let face = round_face(&rod, 20.0);
        // clear of the ends, and over one
        for z in [24.0, 54.0] {
            let plane = touching(0.5, 20.0, z, true);
            for (h, op) in [(1.5, BoolOp::Union), (-1.5, BoolOp::Subtract)] {
                let there = emboss(&rod, face, &word(), &plane, h, 1).unwrap();
                let turn = Xform::rotation_about(v(0.0, 0.0, 1.0), 2.0);
                let copy = tool(&rod, face, &word(), &plane, h)
                    .unwrap()
                    .transformed(&turn);
                let made = boolean(&rod, &copy, op).unwrap();
                near(volume(&made), volume(&there), 0.02);
            }
        }
    }

    #[test]
    fn what_cannot_lie_there_is_refused() {
        let rod = cylinder_part(5.0, 60.0);
        let face = round_face(&rod, 5.0);
        let plane = touching(1.0, 5.0, 30.0, true);
        let bar = |half: f64| {
            [solo(outline(&[
                [-half, -2.0],
                [half, -2.0],
                [half, 2.0],
                [-half, 2.0],
            ]))]
        };
        // longer than the way round
        let made = |half: f64, h: f64| emboss(&rod, face, &bar(half), &plane, h, 1).err();
        assert_eq!(made(16.0, 1.0), Some(WrapError::Round));
        assert_eq!(made(15.0, 1.0), None);
        // deeper than the axis
        assert_eq!(made(3.0, -5.5), Some(WrapError::Deep));
        // drawn on a plane square to the axis
        let ends = Frame::new(v(0.0, 0.0, 60.0), v(0.0, 0.0, 1.0), v(1.0, 0.0, 0.0));
        assert_eq!(
            emboss(&rod, face, &bar(3.0), &ends, 1.0, 1).err(),
            Some(WrapError::Away)
        );
        assert_eq!(
            emboss(&rod, face, &[], &plane, 1.0, 1).err(),
            Some(WrapError::Empty)
        );
    }
}
