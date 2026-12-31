//! A solid bent, twisted, tapered or drawn out over a stretch of its length: what lies before the
//! stretch stays, what lies after it goes along as it is. What is drawn along the length keeps an
//! exact form (bent it is turned about the bend's axis, twisted it goes round like a screw); any
//! other face or edge becomes a smooth spline within 1e-8 of the body's size.

use crate::exact::SplitError;
use crate::geom::{Curve, Frame, MeshSurface, Surface};
use crate::pieces::{fitted, fitted_surface};

use crate::ssi::face_range;
use crate::stretch::Stretch;
use crate::tess::{tessellate_face, tessellate_part_tagged, TessParams};
use crate::topo::{CoEdge, Edge, Face, Loop, Part};
use crate::xform::Xform;
use nurbix_mesh::TriMesh;
use nurbix_nurbs::{NurbsSurface, Vec3};
use std::collections::HashMap;
use std::f64::consts::{FRAC_PI_4, TAU};
use std::sync::Arc;

/// What is done to the stretch.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum How {
    /// Its far end turned by the angle (radians) towards the frame's y, about an axis along the
    /// frame's x; lengths in the plane y = 0 stay.
    Bend(f64),
    /// Its far end turned by the angle (radians) about the frame's z.
    Twist(f64),
    /// Its far end so many times as wide, about the frame's z.
    Taper(f64),
    /// So many times as long.
    Draw(f64),
}

/// The stretch from the frame's origin on along its z.
#[derive(Clone, Copy, Debug)]
pub struct Flex {
    pub frame: Frame,
    pub length: f64,
    pub how: How,
}

/// Why a body cannot be flexed so.
#[derive(Clone, Debug, PartialEq)]
pub enum FlexError {
    /// A length or factor that is not above 0, an angle that is none.
    Bad,
    /// The stretch holds nothing of the body.
    Apart,
    /// The body reaches the axis it is bent about.
    Tight,
    /// What is bent runs into itself.
    Meets,
    /// A face or edge that cannot be followed.
    Surface,
    /// The faces made do not close.
    Open,
}

impl std::fmt::Display for FlexError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            FlexError::Bad => "the length and the factor must be more than 0, the angle not 0",
            FlexError::Apart => "nothing of the body lies in that stretch",
            FlexError::Tight => {
                "too tight a bend: the body reaches the axis it is bent about; take a longer \
                 stretch or a smaller angle"
            }
            FlexError::Meets => "the body would run into itself",
            FlexError::Surface => "a face of the body cannot be followed",
            FlexError::Open => "the faces made do not close",
        })
    }
}

impl std::error::Error for FlexError {}

fn v(x: f64, y: f64, z: f64) -> Vec3 {
    Vec3::new(x, y, z)
}

fn unit(p: Vec3) -> Vec3 {
    p / p.length().max(1e-300)
}

/// Where along the length a face or an edge lies.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Lies {
    Before,
    In,
    After,
    /// All of it at one place in the stretch.
    At(f64),
}

/// The change in the frame's own coordinates.
struct Map {
    l: f64,
    how: How,
    size: f64,
}

impl Flex {
    /// Where a point of the body goes.
    pub fn point(&self, p: Vec3) -> Vec3 {
        let f = &self.frame;
        let d = p - f.o;
        let map = Map {
            l: self.length,
            how: self.how,
            size: 1.0,
        };
        let q = map.point(v(d.dot(f.x), d.dot(f.y), d.dot(f.z)));
        f.o + f.x * q.x + f.y * q.y + f.z * q.z
    }
}

impl Map {
    /// What lies at `z` moved as a whole, for `z` in the stretch (a rigid motion but for what a
    /// taper does across).
    fn at(&self, z: f64, p: Vec3) -> Vec3 {
        let k = z / self.l;
        match self.how {
            How::Bend(angle) => {
                let r = self.l / angle;
                let (sin, cos) = (angle * k).sin_cos();
                let (y, z) = (r - p.y, p.z - z);
                v(p.x, r - y * cos + z * sin, y * sin + z * cos)
            }
            How::Twist(angle) => {
                let (sin, cos) = (angle * k).sin_cos();
                v(p.x * cos - p.y * sin, p.x * sin + p.y * cos, p.z)
            }
            How::Taper(by) => {
                let s = 1.0 + (by - 1.0) * k;
                v(p.x * s, p.y * s, p.z)
            }
            How::Draw(by) => v(p.x, p.y, p.z + (by - 1.0) * z),
        }
    }

    /// A point of the stretch (followed on as if it went on past its ends).
    fn within(&self, p: Vec3) -> Vec3 {
        self.at(p.z, p)
    }

    fn point(&self, p: Vec3) -> Vec3 {
        self.at(p.z.clamp(0.0, self.l), p)
    }

    /// [`Map::at`] as a motion, or a stretch across for a taper.
    fn motion(&self, z: f64) -> Result<Xform, Stretch> {
        if let How::Taper(by) = self.how {
            let s = 1.0 + (by - 1.0) * z / self.l;
            return Err(Stretch {
                about: Vec3::ZERO,
                by: [s, s, 1.0],
            });
        }
        let o = self.at(z, Vec3::ZERO);
        let [x, y, z] =
            [v(1.0, 0.0, 0.0), v(0.0, 1.0, 0.0), v(0.0, 0.0, 1.0)].map(|d| self.at(z, d) - o);
        let from = Frame::new(Vec3::ZERO, v(0.0, 0.0, 1.0), v(1.0, 0.0, 0.0));
        Ok(Xform::from_frames(&from, &Frame { o, x, y, z }))
    }

    /// Where points lie, one of which is `one`: all on its side of each end, but for a little that
    /// a cut has left there.
    fn lies(&self, points: impl Iterator<Item = Vec3>, one: Option<f64>) -> Option<Lies> {
        let (lo, hi) = points.fold((f64::MAX, f64::MIN), |(lo, hi), p| {
            (lo.min(p.z), hi.max(p.z))
        });
        let eps = self.eps();
        let one = one.unwrap_or(0.5 * (lo + hi));
        let near = |z: f64| (lo - z).abs().max((hi - z).abs()) <= eps && (one - z).abs() <= eps;
        Some(match () {
            () if near(0.0) || (one <= 0.0 && hi <= eps) => Lies::Before,
            () if near(self.l) || (one >= self.l && lo >= self.l - eps) => Lies::After,
            () if one <= 0.0 || one >= self.l || lo < -eps || hi > self.l + eps => return None,
            () if hi - lo < 1e-10 * self.size && (one - lo).abs() < 1e-10 * self.size => {
                Lies::At(one)
            }
            () => Lies::In,
        })
    }

    fn eps(&self) -> f64 {
        3e-5 * self.size
    }

    /// How many times its size what is at `p` gets.
    fn grown(&self, p: Vec3) -> f64 {
        let (k, inside) = (p.z / self.l, p.z > 0.0 && p.z < self.l);
        match self.how {
            How::Bend(angle) if inside => 1.0 - p.y * angle / self.l,
            How::Taper(by) => (1.0 + (by - 1.0) * k.clamp(0.0, 1.0)).powi(2),
            How::Draw(by) if inside => by,
            _ => 1.0,
        }
    }

    /// The volume of the solid within `mesh` once changed, no triangle of which goes over an end
    /// of the stretch.
    fn volume(&self, mesh: &TriMesh) -> f64 {
        // (the flow of `x · grown` along x through the triangles, by six points in each)
        const AT: [(f64, f64); 2] = [
            (0.445_948_490_915_965, 0.223_381_589_678_011),
            (0.091_576_213_509_771, 0.109_951_743_655_322),
        ];
        let of = |t: usize| {
            let [a, b, c] = mesh.triangle_vertices(t);
            let across = 0.5 * (b - a).cross(c - a).x;
            let middle = (a + b + c) * (1.0 / 3.0);
            let flow = |p: Vec3| p.x * self.grown(p + (middle - p) * 1e-9);
            let sum = AT.iter().map(|&(k, w)| {
                let at = |a: Vec3, b: Vec3, c: Vec3| flow(a * (1.0 - 2.0 * k) + (b + c) * k);
                w * (at(a, b, c) + at(b, c, a) + at(c, a, b))
            });
            across * sum.sum::<f64>()
        };
        (0..mesh.triangles.len()).map(of).sum()
    }

    fn tol(&self) -> f64 {
        1e-8 * self.size
    }

    fn edge(&self, e: &Edge) -> Option<Edge> {
        let lies = self.lies(e.polyline(1e-3 * self.size).into_iter(), None)?;
        let z = match lies {
            Lies::Before => return Some(e.clone()),
            Lies::After => Some(self.l),
            Lies::At(z) => Some(z),
            Lies::In => None,
        };
        let [start, end] = [e.start, e.end].map(|p| match z {
            Some(z) => self.at(z, p),
            None => self.within(p),
        });
        let along = |c: Curve| Edge::new(c, start, end, e.same_sense());
        if let Some(z) = z {
            let curve = match self.motion(z) {
                Ok(m) => m.curve(&e.curve),
                Err(s) => s.curve(&e.curve)?,
            };
            return Some(match self.motion(z) {
                // (the same stretch of the same curve)
                Ok(_) => {
                    let (ta, tb) = e.range();
                    Edge::spanning(curve, start, end, ta, tb)
                }
                Err(_) => along(curve),
            });
        }
        if let How::Draw(by) = self.how {
            let long = Stretch {
                about: Vec3::ZERO,
                by: [1.0, 1.0, by],
            };
            return Some(along(long.curve(&e.curve)?));
        }
        let straight = |a: Vec3, b: Vec3| {
            Edge::new(
                Curve::Line {
                    o: a,
                    dir: unit(b - a),
                },
                a,
                b,
                true,
            )
        };
        if let Curve::Line { dir, .. } = &e.curve {
            let d = unit(*dir);
            let across = d.x.hypot(d.y);
            let middle = e.start.x.hypot(e.start.y);
            match self.how {
                // (round the axis of the bend)
                How::Bend(angle) if across < 1e-12 => {
                    let r = self.l / angle;
                    let o = v(e.start.x, r, 0.0);
                    let up = (e.end.z - e.start.z).signum() * angle.signum();
                    let frame = Frame::new(o, v(-up, 0.0, 0.0), start - o);
                    let radius = (r - e.start.y).abs();
                    let turn = angle.abs() * (e.end.z - e.start.z).abs() / self.l;
                    let circle = Curve::Circle { frame, radius };
                    return Some(Edge::spanning(circle, start, end, 0.0, turn));
                }
                How::Twist(_) if across < 1e-12 && middle < 1e-9 * self.size => {
                    return Some(straight(start, end));
                }
                How::Taper(_) if across < 1e-12 => return Some(straight(start, end)),
                _ => {}
            }
        }
        if let Curve::Polyline(p) = &e.curve {
            let p = p.iter().map(|p| self.within(*p)).collect();
            return Some(along(Curve::Polyline(Arc::new(p))));
        }
        let (a, b) = e.range();
        let at = |k: f64| {
            let t = if k == 1.0 { b } else { a + (b - a) * k };
            Ok::<_, ()>([self.within(e.curve.point(t))])
        };
        let breaks: Vec<f64> = bends(&e.curve, a.min(b), a.max(b))
            .into_iter()
            .map(|t| (t - a) / (b - a))
            .collect();
        let breaks = match a < b {
            true => breaks,
            false => breaks.into_iter().rev().collect(),
        };
        // (the curve's own ends: a file's vertices lie a little off them)
        let ends = [at(0.0).ok()?, at(1.0).ok()?];
        let made = fitted(&at, &breaks, ends, self.tol()).ok()??;
        let curve = nurbix_nurbs::NurbsCurve::new_bspline(5, made.knots, &made.nets[0]).ok()?;
        Some(Edge::spanning(
            Curve::Nurbs(Arc::new(curve)),
            start,
            end,
            0.0,
            1.0,
        ))
    }

    /// The curve in which a surface drawn along z crosses z = 0.
    fn section(&self, s: &Surface) -> Option<Curve> {
        let along = |d: Vec3| d.x.hypot(d.y) < 1e-12;
        let flat = |p: Vec3| v(p.x, p.y, 0.0);
        match s {
            Surface::Plane(f) if f.z.z.abs() < 1e-12 => {
                // (from the plane's own origin brought down to z = 0)
                let dir = unit(v(-f.z.y, f.z.x, 0.0));
                Some(Curve::Line { o: flat(f.o), dir })
            }
            Surface::Cylinder { frame, radius } if along(frame.z) => {
                let x = if frame.x.length() > 0.5 {
                    frame.x
                } else {
                    frame.y
                };
                let frame = Frame::new(flat(frame.o), v(0.0, 0.0, 1.0), flat(x));
                let radius = *radius;
                Some(Curve::Circle { frame, radius })
            }
            Surface::Extrusion { curve, dir } if along(*dir) => match &**curve {
                Curve::Line { o, dir } => Some(Curve::Line {
                    o: flat(*o),
                    dir: unit(flat(*dir)),
                }),
                Curve::Circle { frame, .. } | Curve::Ellipse { frame, .. } if along(frame.z) => {
                    let down = Xform::translation(v(0.0, 0.0, -frame.o.z));
                    Some(down.curve(curve))
                }
                Curve::Nurbs(n) => {
                    let net: Vec<Vec3> = (n.control_points().iter())
                        .map(|c| flat(c.project()))
                        .collect();
                    let w: Vec<f64> = n.control_points().iter().map(|c| c.w).collect();
                    let knots = n.knots().to_vec();
                    let made = nurbix_nurbs::NurbsCurve::new(n.degree(), knots, &net, &w);
                    Some(Curve::Nurbs(Arc::new(made.ok()?)))
                }
                _ => None,
            },
            _ => None,
        }
    }

    /// The image of what is drawn along z from `section`.
    fn drawn(&self, section: Curve) -> Option<Surface> {
        match self.how {
            How::Bend(angle) => {
                let r = self.l / angle;
                let (o, axis) = (v(0.0, r, 0.0), v(-1.0, 0.0, 0.0));
                Some(match &section {
                    Curve::Line { o: p, dir } if dir.x.abs() < 1e-12 => {
                        let frame = Frame::new(v(p.x, r, 0.0), axis, v(0.0, 1.0, 0.0));
                        Surface::Plane(frame)
                    }
                    Curve::Line { o: p, dir } if dir.y.abs() < 1e-12 => Surface::Cylinder {
                        frame: Frame::new(o, axis, v(0.0, 1.0, 0.0)),
                        radius: (p.y - r).abs(),
                    },
                    Curve::Circle { frame, radius } if (frame.o.y - r).abs() > *radius => {
                        let o = v(frame.o.x, r, 0.0);
                        Surface::Torus {
                            frame: Frame::new(o, axis, v(0.0, 1.0, 0.0)),
                            major: (frame.o.y - r).abs(),
                            minor: *radius,
                        }
                    }
                    _ => Surface::Revolution {
                        curve: Arc::new(section),
                        origin: o,
                        axis,
                    },
                })
            }
            How::Twist(angle) => Some(Surface::Screw {
                curve: Arc::new(section),
                origin: Vec3::ZERO,
                axis: v(0.0, 0.0, 1.0),
                pitch: self.l * TAU / angle,
            }),
            How::Taper(by) => match &section {
                Curve::Line { o, dir } => {
                    // (across it, x = c at 0 and x = by·c at the far end)
                    let n = v(dir.y, -dir.x, 0.0);
                    let c = o.dot(n);
                    let up = unit(n * (c * (by - 1.0)) + v(0.0, 0.0, self.l));
                    Some(Surface::Plane(Frame::new(n * c, dir.cross(up), *dir)))
                }
                Curve::Circle { frame, radius } if frame.o.length() < 1e-9 * self.size => {
                    Some(Surface::Cone {
                        frame: *frame,
                        radius: *radius,
                        semi_angle: (radius * (by - 1.0) / self.l).atan(),
                    })
                }
                section => {
                    let whole = match section {
                        Curve::Nurbs(n) => n.clone(),
                        _ => Arc::new(section.nurbs_between(0.0, TAU)?),
                    };
                    let mut net = Vec::new();
                    let mut w = Vec::new();
                    for c in whole.control_points() {
                        let p = c.project();
                        net.extend([p, v(p.x * by, p.y * by, self.l)]);
                        w.extend([c.w; 2]);
                    }
                    let (p, n) = (whole.degree(), whole.control_points().len());
                    let up = vec![0.0, 0.0, 1.0, 1.0];
                    let made = NurbsSurface::new(p, 1, whole.knots().to_vec(), up, n, 2, &net, &w);
                    Some(Surface::nurbs(made.ok()?))
                }
            },
            How::Draw(_) => None,
        }
    }

    /// Whether a twist leaves the surface in its place: it is round about the axis.
    fn round(&self, s: &Surface) -> bool {
        let about = |o: Vec3, d: Vec3| d.x.hypot(d.y) < 1e-12 && o.x.hypot(o.y) < 1e-9 * self.size;
        match s {
            Surface::Cylinder { frame, .. }
            | Surface::Cone { frame, .. }
            | Surface::Torus { frame, .. } => about(frame.o, frame.z),
            Surface::Sphere { frame, .. } => frame.o.x.hypot(frame.o.y) < 1e-9 * self.size,
            Surface::Revolution { origin, axis, .. } => about(*origin, *axis),
            _ => false,
        }
    }

    fn surface(&self, face: &Face, lies: Lies) -> Option<Surface> {
        let z = match lies {
            Lies::Before => return Some(face.surface.clone()),
            Lies::After => Some(self.l),
            Lies::At(z) => Some(z),
            Lies::In => None,
        };
        if let Some(z) = z {
            return match self.motion(z) {
                Ok(m) => Some(m.surface(&face.surface)),
                Err(s) => s.surface(face),
            };
        }
        if let Surface::Mesh(m) = &face.surface {
            return Some(Surface::Mesh(Arc::new(MeshSurface {
                points: m.points.iter().map(|&p| self.within(p)).collect(),
                tris: m.tris.clone(),
            })));
        }
        if let How::Draw(by) = self.how {
            let long = Stretch {
                about: Vec3::ZERO,
                by: [1.0, 1.0, by],
            };
            if let Some(s) = long.surface(face) {
                return Some(s);
            }
        }
        if matches!(self.how, How::Twist(_)) && self.round(&face.surface) {
            return Some(face.surface.clone());
        }
        if let Some(s) = self.section(&face.surface).and_then(|c| self.drawn(c)) {
            return Some(s);
        }
        let placed = crate::tess::well_placed(face);
        let face = placed.as_ref().unwrap_or(face);
        let s = &face.surface;
        let [u, w] = ranges(face);
        let breaks = |way: usize, [a, b]: [f64; 2]| bends_across(s, way, a, b);
        let (bu, bv) = (breaks(0, u), breaks(1, w));
        let at = |u: f64, w: f64| self.within(s.point(u, w));
        let made = fitted_surface(&at, [&bu, &bv], self.tol())?;
        Some(Surface::nurbs(made))
    }

    /// `face` with its edges as `edge` gives them.
    fn face(
        &self,
        face: &Face,
        mesh: &TriMesh,
        edge: &mut dyn FnMut(&Arc<Edge>) -> Option<Arc<Edge>>,
    ) -> Option<Face> {
        // (its largest triangle tells of its inside)
        let corners = (0..mesh.triangles.len()).map(|t| mesh.triangle_vertices(t));
        let area = |[a, b, c]: &[Vec3; 3]| (*b - *a).cross(*c - *a).length();
        let [a, b, c] = corners.max_by(|a, b| area(a).total_cmp(&area(b)))?;
        let inside = (a + b + c) * (1.0 / 3.0);
        let edges = face.loops.iter().flat_map(|l| &l.coedges);
        let rim: Vec<Vec3> = edges
            .flat_map(|c| c.edge.polyline(1e-3 * self.size))
            .collect();
        let lies = match rim.is_empty() {
            true => self.lies(mesh.vertices.iter().copied(), Some(inside.z)),
            false => self.lies(rim.into_iter(), Some(inside.z)),
        };
        let lies = lies?;
        let surface = self.surface(face, lies)?;
        let mut loops = Vec::with_capacity(face.loops.len());
        for l in &face.loops {
            let coedges = l.coedges.iter().map(|c| {
                Some(CoEdge {
                    edge: edge(&c.edge)?,
                    forward: c.forward,
                })
            });
            loops.push(Loop {
                coedges: coedges.collect::<Option<_>>()?,
            });
        }
        if lies == Lies::Before {
            let same_sense = face.same_sense;
            return Some(Face {
                surface,
                same_sense,
                loops,
            });
        }
        // which side is out: as at the middle of its largest triangle
        let (s, t) = face.surface.inverse(inside, None);
        let (p, n) = (face.surface.point(s, t), face.surface.normal(s, t));
        let x = unit(n.cross(if n.x.abs() < 0.7 {
            v(1.0, 0.0, 0.0)
        } else {
            v(0.0, 1.0, 0.0)
        }));
        let (y, h) = (n.cross(x), 1e-5 * self.size);
        let to = |d: Vec3| self.point(p + d * h) - self.point(p - d * h);
        let up = to(x).cross(to(y));
        // (a spline fitted over the same parameters has it there)
        let q = self.point(p);
        let off = |(s, t): &(f64, f64)| (surface.point(*s, *t) - q).length();
        let found = [surface.inverse(q, None), surface.inverse(q, Some((s, t)))];
        let (s, t) = match off(&found[0]) <= off(&found[1]) {
            true => found[0],
            false => found[1],
        };
        let same = surface.normal(s, t).dot(up) > 0.0;
        // (a plane as it lay, so that the two sides of an end can be one face again)
        let (surface, same) = match surface {
            Surface::Plane(f) if !same => (Surface::Plane(Frame::new(f.o, -f.z, f.x)), true),
            s => (s, same),
        };
        Some(Face {
            surface,
            same_sense: same == face.same_sense,
            loops,
        })
    }
}

/// Where between `a` and `b` (rising) a curve bends otherwise than before, its ends too.
fn bends(c: &Curve, a: f64, b: f64) -> Vec<f64> {
    let eps = 1e-9 * (b - a);
    let mut out = vec![a];
    match c {
        Curve::Line { .. } | Curve::Polyline(_) => {}
        Curve::Circle { .. } | Curve::Ellipse { .. } => out.extend(turns(a, b)),
        Curve::Nurbs(n) => out.extend(inner(n.knots(), a, b, eps)),
    }
    out.push(b);
    out
}

/// What cuts a turn into eighths at most.
fn turns(a: f64, b: f64) -> Vec<f64> {
    let n = ((b - a) / FRAC_PI_4 - 1e-9).ceil().max(1.0) as usize;
    (1..n).map(|i| a + (b - a) * i as f64 / n as f64).collect()
}

fn inner(knots: &[f64], a: f64, b: f64, eps: f64) -> Vec<f64> {
    let mut out: Vec<f64> = (knots.iter().copied())
        .filter(|k| *k > a + eps && *k < b - eps)
        .collect();
    out.dedup_by(|x, y| (*x - *y).abs() < eps);
    out
}

/// [`bends`] for a surface along its u (`way` 0) or v.
fn bends_across(s: &Surface, way: usize, a: f64, b: f64) -> Vec<f64> {
    let round = || [vec![a], turns(a, b), vec![b]].concat();
    match (s, way) {
        (Surface::Cylinder { .. } | Surface::Cone { .. }, 0)
        | (Surface::Sphere { .. } | Surface::Torus { .. }, _)
        | (Surface::Revolution { .. } | Surface::Screw { .. }, 0) => round(),
        (Surface::Revolution { curve, .. } | Surface::Screw { curve, .. }, _)
        | (Surface::Extrusion { curve, .. }, 0) => bends(curve, a, b),
        (Surface::Nurbs(n), way) => {
            let knots = if way == 0 { n.knots_u() } else { n.knots_v() };
            [vec![a], inner(knots, a, b, 1e-9 * (b - a)), vec![b]].concat()
        }
        (Surface::Offset { base, .. }, way) => bends_across(base, way, a, b),
        _ => vec![a, b],
    }
}

/// The parameters a face takes, with a little room beside it where its surface has some.
fn ranges(face: &Face) -> [[f64; 2]; 2] {
    let s = &face.surface;
    let [u0, u1, v0, v1] = face_range(face);
    let wide = |[a, b]: [f64; 2], period: Option<f64>| {
        let room = 0.02 * (b - a);
        match period {
            Some(p) if b - a > p - 1e-6 => [a, a + p],
            Some(p) if b - a + 2.0 * room >= p => {
                let room = 0.5 * (p - (b - a));
                [a - room, b + room]
            }
            _ => [a - room, b + room],
        }
    };
    let mut u = wide([u0, u1], s.period_u());
    let mut w = wide([v0, v1], s.period_v());
    fn base(s: &Surface) -> &Surface {
        match s {
            Surface::Offset { base: b, .. } => base(b),
            s => s,
        }
    }
    let within = |r: &mut [f64; 2], (a, b): (f64, f64)| *r = [r[0].max(a), r[1].min(b)];
    let held = |c: &Curve| match c {
        Curve::Nurbs(n) => n.domain(),
        Curve::Polyline(p) => (0.0, p.len() as f64 - 1.0),
        _ => (f64::MIN, f64::MAX),
    };
    match base(s) {
        Surface::Nurbs(n) => {
            within(&mut u, n.domain_u());
            within(&mut w, n.domain_v());
        }
        Surface::Revolution { curve, .. } | Surface::Screw { curve, .. } => {
            within(&mut w, held(curve));
        }
        Surface::Extrusion { curve, .. } => within(&mut u, held(curve)),
        Surface::Sphere { .. } => {
            let quarter = std::f64::consts::FRAC_PI_2;
            within(&mut w, (-quarter, quarter));
        }
        // (no farther than the tip, where the surface goes through itself)
        Surface::Cone {
            radius, semi_angle, ..
        } if semi_angle.tan().abs() > 1e-12 => {
            let tip = -radius / semi_angle.tan();
            match tip <= v0 + 1e-9 * (1.0 + v0.abs()) {
                true => within(&mut w, (tip, f64::MAX)),
                false if tip >= v1 - 1e-9 * (1.0 + v1.abs()) => within(&mut w, (f64::MIN, tip)),
                false => {}
            }
        }
        _ => {}
    }
    [u, w]
}

/// A flat rectangle across z at `z`, a little larger than the body between `lo` and `hi`.
fn sheet(z: f64, (lo, hi): (Vec3, Vec3)) -> Part {
    let h = 0.1 * (hi - lo).length();
    let (lo, hi) = (lo - v(h, h, h), hi + v(h, h, h));
    let q = [
        v(lo.x, lo.y, z),
        v(hi.x, lo.y, z),
        v(hi.x, hi.y, z),
        v(lo.x, hi.y, z),
    ];
    let side = |i: usize| {
        let (a, b) = (q[i], q[(i + 1) % 4]);
        let line = Curve::Line {
            o: a,
            dir: unit(b - a),
        };
        CoEdge {
            edge: Arc::new(Edge::new(line, a, b, true)),
            forward: true,
        }
    };
    let frame = Frame::new(q[0], v(0.0, 0.0, 1.0), v(1.0, 0.0, 0.0));
    Part {
        faces: vec![Face {
            surface: Surface::Plane(frame),
            same_sense: true,
            loops: vec![Loop {
                coedges: (0..4).map(side).collect(),
            }],
        }],
        ..Default::default()
    }
}

/// `part` flexed. Faces keep their names; one the ends of the stretch part is made one again
/// where it still lies on one surface.
pub fn flex(part: &Part, by: &Flex) -> Result<Part, FlexError> {
    let sound = by.length > 0.0
        && match by.how {
            How::Bend(a) | How::Twist(a) => a.abs() > 1e-9 && a.is_finite(),
            How::Taper(k) | How::Draw(k) => k > 0.0 && k.is_finite(),
        };
    if !sound {
        return Err(FlexError::Bad);
    }
    let own = Frame::new(Vec3::ZERO, v(0.0, 0.0, 1.0), v(1.0, 0.0, 0.0));
    let f = Frame::new(by.frame.o, by.frame.z, by.frame.x);
    let mut whole = part.transformed(&Xform::from_frames(&f, &own));
    let (lo, hi) = whole.bounds().ok_or(FlexError::Apart)?;
    let size = (hi - lo).length().max(1e-9);
    let map = Map {
        l: by.length,
        how: by.how,
        size,
    };
    let eps = 1e-7 * size;
    if lo.z >= by.length - eps || hi.z <= eps {
        return Err(FlexError::Apart);
    }
    // its faces parted at both ends of the stretch
    let mut ends = Vec::new();
    for z in [0.0, by.length] {
        if lo.z >= z - eps || hi.z <= z + eps {
            continue;
        }
        whole = match crate::exact::imprint(&whole, &sheet(z, (lo, hi))) {
            Ok(p) => p,
            Err(SplitError::Apart) => continue,
            Err(_) => return Err(FlexError::Surface),
        };
        ends.push(z);
    }
    let params = TessParams::for_part(&whole);
    if let How::Bend(angle) = by.how {
        // (as far as the bend goes; `within` turns what lies past the axis inside out)
        let (mesh, _, _) = tessellate_part_tagged(&whole, &params);
        let room = 1e-3 * size;
        let reaches = |p: &Vec3| {
            p.z > -eps && p.z < by.length + eps && p.y * angle > by.length - room * angle.abs()
        };
        if mesh.vertices.iter().any(reaches) {
            return Err(FlexError::Tight);
        }
    }
    let mut done: HashMap<*const Edge, Arc<Edge>> = HashMap::new();
    let mut edge = |e: &Arc<Edge>| -> Option<Arc<Edge>> {
        if let Some(made) = done.get(&Arc::as_ptr(e)) {
            return Some(made.clone());
        }
        let mut made = map.edge(e)?.like(e);
        // (parted for the bend's sake only)
        let p = e.polyline(1e-3 * size);
        let at_end = |z: &f64| p.iter().all(|p| (p.z - z).abs() < map.eps());
        made.parting &= !ends.iter().any(at_end);
        let made = Arc::new(made);
        done.insert(Arc::as_ptr(e), made.clone());
        Some(made)
    };
    let mut faces = Vec::with_capacity(whole.faces.len());
    let mut meshes = Vec::with_capacity(whole.faces.len());
    for f in &whole.faces {
        let mesh = tessellate_face(f, &params).ok_or(FlexError::Surface)?;
        faces.push(map.face(f, &mesh, &mut edge).ok_or(FlexError::Surface)?);
        meshes.push(mesh);
    }
    let wires: Option<Vec<_>> = whole.wires.iter().map(&mut edge).collect();
    let bent = Part {
        faces,
        wires: wires.ok_or(FlexError::Surface)?,
        ..whole.clone()
    };
    let bent = bent.transformed(&Xform::from_frames(&own, &f));
    check(&whole, &bent, &map)?;
    let joined = crate::unify::unify(&bent);
    let sound = joined.faces.len() == bent.faces.len() || check(&whole, &joined, &map).is_ok();
    Ok(if sound { joined } else { bent })
}

/// Whether the faces made close as those of `whole` did, hold what they should, and do not run
/// into one another.
fn check(whole: &Part, made: &Part, map: &Map) -> Result<(), FlexError> {
    let seen = |p: &Part| {
        let (mut mesh, tags, report) = tessellate_part_tagged(p, &TessParams::for_part(p));
        let volume = crate::massprops::mass_props(p, &mesh, &tags).volume;
        mesh.weld(1e-7 * map.size);
        (mesh, report.failed_faces, volume)
    };
    let ((was, ..), (now, failed, got)) = (seen(whole), seen(made));
    if failed > 0 {
        return Err(FlexError::Open);
    }
    if was.is_watertight() {
        let want = map.volume(&was);
        if !now.is_watertight() || (got - want).abs() > 0.03 * want.abs() {
            return Err(FlexError::Open);
        }
        let crossings = nurbix_mesh::heal::self_intersections;
        let through = crossings(&now);
        if through > 0 && through > crossings(&was) {
            return Err(FlexError::Meets);
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::boolean::boolean;
    use crate::primitives::{box_part, cylinder_part, sphere_part};
    use nurbix_mesh::csg::BoolOp;
    use std::f64::consts::{FRAC_PI_2, PI};

    /// The volume and the middle.
    fn measured(p: &Part) -> (f64, Vec3) {
        let t = TessParams {
            deflection: 0.05 * TessParams::for_part(p).deflection,
            max_angle: 0.05,
            refine: true,
        };
        let (mut m, tags, report) = tessellate_part_tagged(p, &t);
        assert_eq!(report.failed_faces, 0, "{:?}", report.failures);
        let made = crate::massprops::mass_props(p, &m, &tags);
        let (lo, hi) = p.bounds().unwrap();
        m.weld(1e-7 * (hi - lo).length());
        assert!(m.is_watertight());
        (made.volume, m.centroid().unwrap())
    }

    fn moved(p: Part, by: Vec3) -> Part {
        p.transformed(&Xform::translation(by))
    }

    /// A bar along z about the axis, from 0 to `h`.
    fn bar(w: f64, d: f64, h: f64) -> Part {
        let (lo, _) = box_part(w, d, h).bounds().unwrap();
        moved(box_part(w, d, h), v(-0.5 * w, -0.5 * d, 0.0) - lo)
    }

    fn up(z: f64, length: f64, how: How) -> Flex {
        let frame = Frame::new(v(0.0, 0.0, z), v(0.0, 0.0, 1.0), v(1.0, 0.0, 0.0));
        Flex { frame, length, how }
    }

    fn near(got: f64, want: f64, by: f64) {
        assert!((got - want).abs() < by, "{got}, not {want}");
    }

    fn kinds(p: &Part) -> String {
        let mut all: Vec<&str> = (p.faces.iter())
            .map(|f| match f.surface {
                Surface::Plane(_) => "plane",
                Surface::Cylinder { .. } => "cylinder",
                Surface::Cone { .. } => "cone",
                Surface::Torus { .. } => "torus",
                Surface::Screw { .. } => "screw",
                Surface::Nurbs(_) => "spline",
                Surface::Revolution { .. } => "turned",
                _ => "other",
            })
            .collect();
        all.sort();
        all.join(" ")
    }

    #[test]
    fn a_bar_bent_in_its_middle_is_flat_round_and_flat() {
        let part = bar(10.0, 6.0, 100.0);
        for angle in [FRAC_PI_2, -0.7, 2.5] {
            let made = flex(&part, &up(30.0, 40.0, How::Bend(angle))).unwrap();
            // (its two sides stay one face each)
            assert_eq!(made.faces.len(), 10);
            assert_eq!(kinds(&made).matches("cylinder").count(), 2);
            near(measured(&made).0, 6000.0, 1e-3);
            let end = up(30.0, 40.0, How::Bend(angle)).point(v(0.0, 0.0, 100.0));
            let r = 40.0 / angle;
            let want = v(
                0.0,
                r * (1.0 - angle.cos()) + 30.0 * angle.sin(),
                30.0 + r * angle.sin() + 30.0 * angle.cos(),
            );
            assert!((end - want).length() < 1e-9);
        }
        // all of it, off its middle: what lies towards the axis is pressed together
        let off = moved(part, v(0.0, 3.0, 0.0));
        let made = flex(&off, &up(0.0, 100.0, How::Bend(1.0))).unwrap();
        assert_eq!(kinds(&made), "cylinder cylinder plane plane plane plane");
        near(measured(&made).0, 6000.0 * (1.0 - 3.0 / 100.0), 1e-3);
    }

    #[test]
    fn a_rod_bends_into_a_ring_and_a_bar_twists_into_a_screw() {
        let rod = cylinder_part(5.0, 100.0);
        let made = flex(&rod, &up(0.0, 100.0, How::Bend(3.0))).unwrap();
        assert_eq!(kinds(&made), "plane plane torus");
        near(measured(&made).0, PI * 2500.0, 0.05);
        let part = bar(10.0, 6.0, 100.0);
        for angle in [FRAC_PI_2, -3.0 * PI] {
            let made = flex(&part, &up(0.0, 100.0, How::Twist(angle))).unwrap();
            assert_eq!(kinds(&made), "plane plane screw screw screw screw");
            near(measured(&made).0, 6000.0, 0.02);
        }
        let made = flex(&part, &up(20.0, 50.0, How::Twist(1.0))).unwrap();
        assert_eq!(made.faces.len(), 14);
        near(measured(&made).0, 6000.0, 0.02);
        // a rod does not show it
        let made = flex(&rod, &up(0.0, 100.0, How::Twist(2.0))).unwrap();
        assert_eq!(kinds(&made), "cylinder plane plane");
    }

    #[test]
    fn what_crosses_the_length_goes_along_as_splines() {
        // a bar with a hole through it each way, a slanted end and a round pocket
        let mut part = bar(12.0, 8.0, 60.0);
        let turn = |d: Vec3| Xform::rotation_about(d, FRAC_PI_2);
        let drill = |r: f64, d: Vec3, at: Vec3| {
            let rod = moved(cylinder_part(r, 40.0), v(0.0, 0.0, -20.0));
            moved(rod.transformed(&turn(d)), at)
        };
        let ball = moved(sphere_part(3.0), v(6.0, 1.0, 45.0));
        let wedge = moved(bar(40.0, 40.0, 40.0), v(0.0, 0.0, 0.0));
        let wedge = wedge.transformed(&Xform::rotation_about(v(1.0, 0.0, 0.0), 0.3));
        let wedge = moved(wedge, v(0.0, 0.0, 55.0));
        let tools = [
            drill(2.0, v(1.0, 0.0, 0.0), v(1.0, 0.0, 15.0)),
            drill(1.5, v(0.0, 1.0, 0.0), v(0.0, 0.5, 30.0)),
            ball,
            wedge,
        ];
        for t in &tools {
            part = boolean(&part, t, BoolOp::Subtract).unwrap();
        }
        let (was, middle) = measured(&part);
        for (how, want) in [
            (How::Bend(1.2), was * (1.0 - middle.y * 1.2 / 70.0)),
            (How::Bend(-1.2), was * (1.0 + middle.y * 1.2 / 70.0)),
            (How::Twist(1.5), was),
            (How::Draw(1.4), was * 1.4),
        ] {
            let made = flex(&part, &up(-2.0, 70.0, how)).unwrap();
            assert_eq!(made.faces.len(), part.faces.len(), "{how:?}");
            near(measured(&made).0, want, 2e-5 * want);
        }
        let made = flex(&part, &up(-2.0, 70.0, How::Taper(0.5))).unwrap();
        assert_eq!(made.faces.len(), part.faces.len());
        // the ends of the stretch right through the holes and the pocket
        for how in [How::Bend(0.8), How::Twist(0.8)] {
            let made = flex(&part, &up(15.0, 30.0, how)).unwrap();
            let (got, _) = measured(&made);
            match how {
                How::Twist(_) => near(got, was, 2e-5 * was),
                _ => near(got, was, 5e-3 * was),
            }
        }
    }

    #[test]
    fn a_taper_makes_a_wedge_and_a_cone() {
        let made = flex(&bar(10.0, 6.0, 50.0), &up(0.0, 50.0, How::Taper(0.5))).unwrap();
        assert_eq!(kinds(&made), "plane plane plane plane plane plane");
        near(
            measured(&made).0,
            60.0 * 50.0 * (1.0 + 0.5 + 0.25) / 3.0,
            1e-3,
        );
        let made = flex(&cylinder_part(5.0, 50.0), &up(10.0, 20.0, How::Taper(2.0))).unwrap();
        assert_eq!(kinds(&made), "cone cylinder cylinder plane plane");
        let want = PI * 25.0 * (10.0 + 20.0 * 7.0 / 3.0 + 20.0 * 4.0);
        near(measured(&made).0, want, 0.05);
        // off the axis it leans
        let off = moved(cylinder_part(2.0, 50.0), v(6.0, 0.0, 0.0));
        let made = flex(&off, &up(0.0, 50.0, How::Taper(0.5))).unwrap();
        near(measured(&made).0, PI * 4.0 * 50.0 * 1.75 / 3.0, 0.01);
    }

    #[test]
    fn what_cannot_be_flexed_is_refused() {
        let part = bar(10.0, 6.0, 100.0);
        let said = |by: &Flex| flex(&part, by).unwrap_err();
        assert_eq!(said(&up(0.0, 0.0, How::Bend(1.0))), FlexError::Bad);
        assert_eq!(said(&up(0.0, 10.0, How::Taper(0.0))), FlexError::Bad);
        assert_eq!(said(&up(120.0, 10.0, How::Bend(1.0))), FlexError::Apart);
        assert_eq!(said(&up(40.0, 4.0, How::Bend(1.5))), FlexError::Tight);
        // right round and through itself
        assert_eq!(said(&up(10.0, 30.0, How::Bend(5.5))), FlexError::Meets);
    }

    #[test]
    fn a_flexed_body_is_worked_on_as_any_other() {
        let part = bar(20.0, 12.0, 80.0);
        for how in [How::Bend(1.0), How::Twist(1.0)] {
            let made = flex(&part, &up(0.0, 80.0, how)).unwrap();
            let (was, _) = measured(&made);
            // a hole across it halfway up
            let at = up(0.0, 80.0, how);
            let (o, x) = (at.point(v(0.0, 0.0, 40.0)), at.point(v(1.0, 0.0, 40.0)));
            let across = unit(x - o);
            let rod = moved(cylinder_part(3.0, 60.0), v(0.0, 0.0, -30.0));
            let to = Frame::new(o, across, v(0.0, 0.0, 1.0));
            let from = Frame::new(Vec3::ZERO, v(0.0, 0.0, 1.0), v(1.0, 0.0, 0.0));
            let rod = rod.transformed(&Xform::from_frames(&from, &to));
            let cut = boolean(&made, &rod, BoolOp::Subtract).unwrap();
            assert_eq!(cut.faces.len(), made.faces.len() + 1, "{how:?}");
            near(was - measured(&cut).0, PI * 9.0 * 20.0, 6.0);
        }
    }
}
