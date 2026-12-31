//! Similarity transforms (rotation + uniform scale + translation) of B-Rep geometry.

use crate::geom::{Curve, Frame, Surface};
use crate::topo::{CoEdge, Edge, Face, Loop, Part};
use nurbix_nurbs::{NurbsCurve, NurbsSurface, Vec3, Vec4};
use std::collections::HashMap;
use std::sync::Arc;

/// A plane a 2D profile is drawn on, through the origin.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SketchPlane {
    /// x → X, y → Y; its normal +Z.
    Xy,
    /// The front plane: x → X, y → Z; its normal -Y (towards the viewer of a front view).
    Xz,
    /// x → Y, y → Z; its normal +X.
    Yz,
}

impl SketchPlane {
    /// `"xy"`, `"xz"` or `"yz"` (either case).
    pub fn from_name(name: &str) -> Option<SketchPlane> {
        match name.to_ascii_lowercase().as_str() {
            "xy" => Some(SketchPlane::Xy),
            "xz" => Some(SketchPlane::Xz),
            "yz" => Some(SketchPlane::Yz),
            _ => None,
        }
    }

    /// The placement taking a profile's own coordinates (in z = 0, raised along +z) onto the
    /// plane with its origin at `at`.
    pub fn placement(self, at: Vec3) -> Xform {
        let turn = match self {
            SketchPlane::Xy => Xform::IDENTITY,
            SketchPlane::Xz => {
                Xform::rotation_about(Vec3::new(1.0, 0.0, 0.0), std::f64::consts::FRAC_PI_2)
            }
            SketchPlane::Yz => Xform::rotation_about(
                Vec3::new(1.0, 1.0, 1.0) * (1.0 / 3f64.sqrt()),
                2.0 * std::f64::consts::FRAC_PI_3,
            ),
        };
        turn.then(&Xform::translation(at))
    }
}

/// `p' = s · R · p + t` with `R` a proper rotation.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Xform {
    pub r: [[f64; 3]; 3],
    pub t: Vec3,
    pub s: f64,
}

impl Xform {
    pub const IDENTITY: Xform = Xform {
        r: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
        t: Vec3::ZERO,
        s: 1.0,
    };

    /// Rotation by `angle` radians about the unit `axis` through the origin (right-hand rule).
    pub fn rotation_about(axis: Vec3, angle: f64) -> Xform {
        let (s, c) = angle.sin_cos();
        let (x, y, z) = (axis.x, axis.y, axis.z);
        let k = 1.0 - c;
        Xform {
            r: [
                [c + x * x * k, x * y * k - z * s, x * z * k + y * s],
                [y * x * k + z * s, c + y * y * k, y * z * k - x * s],
                [z * x * k - y * s, z * y * k + x * s, c + z * z * k],
            ],
            t: Vec3::ZERO,
            s: 1.0,
        }
    }

    pub fn translation(t: Vec3) -> Xform {
        Xform {
            t,
            ..Xform::IDENTITY
        }
    }

    pub fn is_identity(&self) -> bool {
        *self == Xform::IDENTITY
    }

    /// Rotate only (for directions).
    pub fn dir(&self, v: Vec3) -> Vec3 {
        let r = &self.r;
        Vec3::new(
            r[0][0] * v.x + r[0][1] * v.y + r[0][2] * v.z,
            r[1][0] * v.x + r[1][1] * v.y + r[1][2] * v.z,
            r[2][0] * v.x + r[2][1] * v.y + r[2][2] * v.z,
        )
    }

    /// Rotate and scale (for free vectors such as line directions).
    pub fn vector(&self, v: Vec3) -> Vec3 {
        self.dir(v) * self.s
    }

    pub fn point(&self, p: Vec3) -> Vec3 {
        self.vector(p) + self.t
    }

    /// The transform that applies `self` first and then `other`.
    pub fn then(&self, other: &Xform) -> Xform {
        let mut r = [[0.0; 3]; 3];
        for (i, row) in r.iter_mut().enumerate() {
            for (j, v) in row.iter_mut().enumerate() {
                *v = (0..3).map(|k| other.r[i][k] * self.r[k][j]).sum();
            }
        }
        Xform {
            r,
            s: self.s * other.s,
            t: other.point(self.t),
        }
    }

    /// The transform undoing `self`.
    pub fn inverse(&self) -> Xform {
        let mut r = [[0.0; 3]; 3];
        for (i, row) in r.iter_mut().enumerate() {
            for (j, v) in row.iter_mut().enumerate() {
                *v = self.r[j][i];
            }
        }
        let mut x = Xform {
            r,
            s: 1.0 / self.s,
            t: Vec3::ZERO,
        };
        x.t = x.point(self.t) * -1.0;
        x
    }

    /// Maps coordinates expressed in frame `a` to the same coordinates in frame `b`.
    pub fn from_frames(a: &Frame, b: &Frame) -> Xform {
        let (ax, ay, az) = (a.x, a.y, a.z);
        let (bx, by, bz) = (b.x, b.y, b.z);
        // R = B · Aᵀ  (columns of A and B are the frame axes)
        let mut r = [[0.0; 3]; 3];
        let (ac, bc) = ([ax, ay, az], [bx, by, bz]);
        let comp = |v: Vec3, i: usize| [v.x, v.y, v.z][i];
        for (i, row) in r.iter_mut().enumerate() {
            for (j, v) in row.iter_mut().enumerate() {
                *v = (0..3).map(|k| comp(bc[k], i) * comp(ac[k], j)).sum();
            }
        }
        let mut x = Xform {
            r,
            t: Vec3::ZERO,
            s: 1.0,
        };
        x.t = b.o - x.point(a.o);
        x
    }

    pub fn frame(&self, f: &Frame) -> Frame {
        Frame {
            o: self.point(f.o),
            x: self.dir(f.x),
            y: self.dir(f.y),
            z: self.dir(f.z),
        }
    }

    fn homogeneous(&self, c: Vec4) -> Vec4 {
        let p = self.vector(c.xyz()) + self.t * c.w;
        Vec4::new(p.x, p.y, p.z, c.w)
    }

    pub fn curve(&self, c: &Curve) -> Curve {
        match c {
            Curve::Line { o, dir } => Curve::Line {
                o: self.point(*o),
                dir: self.vector(*dir),
            },
            Curve::Circle { frame, radius } => Curve::Circle {
                frame: self.frame(frame),
                radius: radius * self.s,
            },
            Curve::Ellipse { frame, a, b } => Curve::Ellipse {
                frame: self.frame(frame),
                a: a * self.s,
                b: b * self.s,
            },
            Curve::Polyline(p) => {
                Curve::Polyline(Arc::new(p.iter().map(|v| self.point(*v)).collect()))
            }
            Curve::Nurbs(n) => {
                let ctrl = n
                    .control_points()
                    .iter()
                    .map(|&c| self.homogeneous(c))
                    .collect();
                Curve::Nurbs(Arc::new(
                    NurbsCurve::from_homogeneous(n.degree(), n.knots().to_vec(), ctrl)
                        .expect("valid transformed curve"),
                ))
            }
        }
    }

    pub fn surface(&self, s: &Surface) -> Surface {
        let k = self.s;
        match s {
            Surface::Plane(f) => Surface::Plane(self.frame(f)),
            Surface::Cylinder { frame, radius } => Surface::Cylinder {
                frame: self.frame(frame),
                radius: radius * k,
            },
            Surface::Cone {
                frame,
                radius,
                semi_angle,
            } => Surface::Cone {
                frame: self.frame(frame),
                radius: radius * k,
                semi_angle: *semi_angle,
            },
            Surface::Sphere { frame, radius } => Surface::Sphere {
                frame: self.frame(frame),
                radius: radius * k,
            },
            Surface::Torus {
                frame,
                major,
                minor,
            } => Surface::Torus {
                frame: self.frame(frame),
                major: major * k,
                minor: minor * k,
            },
            Surface::Revolution {
                curve,
                origin,
                axis,
            } => Surface::Revolution {
                curve: Arc::new(self.curve(curve)),
                origin: self.point(*origin),
                axis: self.dir(*axis),
            },
            Surface::Screw {
                curve,
                origin,
                axis,
                pitch,
            } => Surface::Screw {
                curve: Arc::new(self.curve(curve)),
                origin: self.point(*origin),
                axis: self.dir(*axis),
                pitch: pitch * k,
            },
            Surface::Extrusion { curve, dir } => Surface::Extrusion {
                curve: Arc::new(self.curve(curve)),
                dir: self.dir(*dir),
            },
            Surface::Offset { base, d } => Surface::Offset {
                base: Arc::new(self.surface(base)),
                d: d * k,
            },
            Surface::Mesh(m) => Surface::Mesh(Arc::new(crate::geom::MeshSurface {
                points: m.points.iter().map(|&p| self.point(p)).collect(),
                tris: m.tris.clone(),
            })),
            Surface::Nurbs(n) => {
                let ctrl = n
                    .control_points()
                    .iter()
                    .map(|&c| self.homogeneous(c))
                    .collect();
                Surface::nurbs(
                    NurbsSurface::from_homogeneous(
                        n.degrees(),
                        (n.knots_u().to_vec(), n.knots_v().to_vec()),
                        n.net_size(),
                        ctrl,
                    )
                    .expect("valid transformed surface"),
                )
            }
        }
    }
}

/// The reflection across a plane (through `point`, unit normal `n`): an improper transform
/// (determinant -1), which [`Xform`] (rotation, uniform scale, move) cannot hold. A mirror image
/// turns handedness round, so besides moving every point it must keep the frames of analytic
/// surfaces and conics right-handed (one axis turned round, which runs their angle the other
/// way), turn the senses of surfaces whose normal comes out reversed, and run every loop the
/// other way (a face lies left of its loops seen from outside).
#[derive(Clone, Copy, Debug)]
pub struct Reflection {
    point: Vec3,
    n: Vec3,
}

impl Reflection {
    /// The reflection across the plane through `point` with normal `normal` (any length but
    /// zero).
    pub fn across(point: Vec3, normal: Vec3) -> Option<Reflection> {
        let l = normal.length();
        (l > 0.0 && l.is_finite()).then(|| Reflection {
            point,
            n: normal * (1.0 / l),
        })
    }

    pub fn point(&self, p: Vec3) -> Vec3 {
        p - self.n * (2.0 * (p - self.point).dot(self.n))
    }

    pub fn dir(&self, v: Vec3) -> Vec3 {
        v - self.n * (2.0 * v.dot(self.n))
    }

    /// A homogeneous control point (weighted coordinates and weight).
    fn homogeneous(&self, c: Vec4) -> Vec4 {
        // the reflection is affine: D·p + t with D = I - 2nnᵀ and t = 2(point·n)n
        let t = self.n * (2.0 * self.point.dot(self.n));
        let p = self.dir(c.xyz()) + t * c.w;
        Vec4::new(p.x, p.y, p.z, c.w)
    }

    /// The mirror image of a frame, kept right-handed: x and z mirrored, y turned round (so a
    /// point at angle t of the frame's plane lands at angle -t of the new one).
    pub fn frame(&self, f: &Frame) -> Frame {
        Frame {
            o: self.point(f.o),
            x: self.dir(f.x),
            y: self.dir(f.y) * -1.0,
            z: self.dir(f.z),
        }
    }

    /// The mirror image of a curve, and whether its parameter runs the other way (circles and
    /// ellipses: their right-handed frame turns their angle round; the others keep it).
    pub fn curve(&self, c: &Curve) -> (Curve, bool) {
        match c {
            Curve::Line { o, dir } => (
                Curve::Line {
                    o: self.point(*o),
                    dir: self.dir(*dir),
                },
                false,
            ),
            Curve::Circle { frame, radius } => (
                Curve::Circle {
                    frame: self.frame(frame),
                    radius: *radius,
                },
                true,
            ),
            Curve::Ellipse { frame, a, b } => (
                Curve::Ellipse {
                    frame: self.frame(frame),
                    a: *a,
                    b: *b,
                },
                true,
            ),
            Curve::Polyline(p) => (
                Curve::Polyline(Arc::new(p.iter().map(|v| self.point(*v)).collect())),
                false,
            ),
            Curve::Nurbs(n) => {
                let ctrl = n
                    .control_points()
                    .iter()
                    .map(|&c| self.homogeneous(c))
                    .collect();
                (
                    Curve::Nurbs(Arc::new(
                        NurbsCurve::from_homogeneous(n.degree(), n.knots().to_vec(), ctrl)
                            .expect("valid mirrored curve"),
                    )),
                    false,
                )
            }
        }
    }

    /// The mirror image of a surface, and whether a face on it must turn its sense so that its
    /// outward normal is the mirror image of the old one. Analytic surfaces (right-handed
    /// frames) keep their normals' sense; a surface mirrored point for point with the same
    /// parameters (NURBS; revolutions, screws and extrusions of curves that keep their
    /// parameter) has Su × Sv reversed by the mirror.
    pub fn surface(&self, s: &Surface) -> (Surface, bool) {
        match s {
            Surface::Plane(f) => (Surface::Plane(self.frame(f)), false),
            Surface::Cylinder { frame, radius } => (
                Surface::Cylinder {
                    frame: self.frame(frame),
                    radius: *radius,
                },
                false,
            ),
            Surface::Cone {
                frame,
                radius,
                semi_angle,
            } => (
                Surface::Cone {
                    frame: self.frame(frame),
                    radius: *radius,
                    semi_angle: *semi_angle,
                },
                false,
            ),
            Surface::Sphere { frame, radius } => (
                Surface::Sphere {
                    frame: self.frame(frame),
                    radius: *radius,
                },
                false,
            ),
            Surface::Torus {
                frame,
                major,
                minor,
            } => (
                Surface::Torus {
                    frame: self.frame(frame),
                    major: *major,
                    minor: *minor,
                },
                false,
            ),
            // a rotation by u about a seen in a mirror is a rotation by u about -a', so the
            // surface keeps its parameters with the axis turned round
            Surface::Revolution {
                curve,
                origin,
                axis,
            } => {
                let (c, reversed) = self.curve(curve);
                (
                    Surface::Revolution {
                        curve: Arc::new(c),
                        origin: self.point(*origin),
                        axis: self.dir(*axis) * -1.0,
                    },
                    !reversed,
                )
            }
            Surface::Screw {
                curve,
                origin,
                axis,
                pitch,
            } => {
                let (c, reversed) = self.curve(curve);
                (
                    Surface::Screw {
                        curve: Arc::new(c),
                        origin: self.point(*origin),
                        axis: self.dir(*axis) * -1.0,
                        // (a right-hand screw becomes a left-hand one)
                        pitch: -pitch,
                    },
                    !reversed,
                )
            }
            Surface::Extrusion { curve, dir } => {
                let (c, reversed) = self.curve(curve);
                (
                    Surface::Extrusion {
                        curve: Arc::new(c),
                        dir: self.dir(*dir),
                    },
                    !reversed,
                )
            }
            // B + d·N: when the base's normal comes out reversed, the same offset is -d along it
            Surface::Offset { base, d } => {
                let (b, flip) = self.surface(base);
                (
                    Surface::Offset {
                        base: Arc::new(b),
                        d: if flip { -d } else { *d },
                    },
                    flip,
                )
            }
            // triangles turned round keep their normals the mirror images of the old ones
            Surface::Mesh(m) => (
                Surface::Mesh(Arc::new(crate::geom::MeshSurface {
                    points: m.points.iter().map(|&p| self.point(p)).collect(),
                    tris: m.tris.iter().map(|&[a, b, c]| [a, c, b]).collect(),
                })),
                false,
            ),
            Surface::Nurbs(n) => {
                let ctrl = n
                    .control_points()
                    .iter()
                    .map(|&c| self.homogeneous(c))
                    .collect();
                (
                    Surface::nurbs(
                        NurbsSurface::from_homogeneous(
                            n.degrees(),
                            (n.knots_u().to_vec(), n.knots_v().to_vec()),
                            n.net_size(),
                            ctrl,
                        )
                        .expect("valid mirrored surface"),
                    ),
                    true,
                )
            }
        }
    }
}

impl Part {
    /// The mirror image of the part across the plane through `point` with normal `normal`
    /// (exact: every surface and curve mirrored, faces facing outward, loops the right way
    /// round, shared edges still shared). `None` for a zero normal.
    pub fn mirrored(&self, point: Vec3, normal: Vec3) -> Option<Part> {
        let m = Reflection::across(point, normal)?;
        let mut cache: HashMap<*const Edge, Arc<Edge>> = HashMap::new();
        let faces = self
            .faces
            .iter()
            .map(|f| {
                let (surface, flip) = m.surface(&f.surface);
                Face {
                    surface,
                    same_sense: f.same_sense != flip,
                    loops: f
                        .loops
                        .iter()
                        .map(|l| Loop {
                            // the face must stay left of its loops: each runs the other way
                            coedges: l
                                .coedges
                                .iter()
                                .rev()
                                .map(|ce| {
                                    let edge = cache
                                        .entry(Arc::as_ptr(&ce.edge))
                                        .or_insert_with(|| {
                                            let e = &ce.edge;
                                            let (curve, reversed) = m.curve(&e.curve);
                                            Arc::new(
                                                Edge::new(
                                                    curve,
                                                    m.point(e.start),
                                                    m.point(e.end),
                                                    e.same_sense() != reversed,
                                                )
                                                .like(e),
                                            )
                                        })
                                        .clone();
                                    CoEdge {
                                        edge,
                                        forward: !ce.forward,
                                    }
                                })
                                .collect(),
                        })
                        .collect(),
                }
            })
            .collect();
        Some(Part {
            name: self.name.clone(),
            faces,
            color: self.color,
            face_colors: self.face_colors.clone(),
            names: self.names.clone(),
            wires: self
                .wires
                .iter()
                .map(|e| {
                    let (curve, reversed) = m.curve(&e.curve);
                    let (a, b) = (m.point(e.start), m.point(e.end));
                    Arc::new(Edge::new(curve, a, b, e.same_sense() != reversed).like(e))
                })
                .collect(),
        })
    }

    /// Geometrically transformed copy; edges shared between faces stay shared.
    pub fn transformed(&self, x: &Xform) -> Part {
        // the identity keeps every bit (and spares the copying of every surface)
        if *x == Xform::IDENTITY {
            return self.clone();
        }
        let mut cache: HashMap<*const Edge, Arc<Edge>> = HashMap::new();
        let faces = self
            .faces
            .iter()
            .map(|f| Face {
                surface: x.surface(&f.surface),
                same_sense: f.same_sense,
                loops: f
                    .loops
                    .iter()
                    .map(|l| Loop {
                        coedges: l
                            .coedges
                            .iter()
                            .map(|ce| {
                                let edge = cache
                                    .entry(Arc::as_ptr(&ce.edge))
                                    .or_insert_with(|| {
                                        let e = &ce.edge;
                                        Arc::new(
                                            Edge::new(
                                                x.curve(&e.curve),
                                                x.point(e.start),
                                                x.point(e.end),
                                                e.same_sense(),
                                            )
                                            .like(e),
                                        )
                                    })
                                    .clone();
                                CoEdge {
                                    edge,
                                    forward: ce.forward,
                                }
                            })
                            .collect(),
                    })
                    .collect(),
            })
            .collect();
        Part {
            name: self.name.clone(),
            faces,
            color: self.color,
            face_colors: self.face_colors.clone(),
            names: self.names.clone(),
            wires: self
                .wires
                .iter()
                .map(|e| {
                    let (a, b) = (x.point(e.start), x.point(e.end));
                    Arc::new(Edge::new(x.curve(&e.curve), a, b, e.same_sense()).like(e))
                })
                .collect(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::primitives::{box_part, cylinder_part};
    use crate::tess::{tessellate_part, TessParams};

    fn rot_z(deg: f64) -> Xform {
        let (s, c) = deg.to_radians().sin_cos();
        Xform {
            r: [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]],
            t: Vec3::ZERO,
            s: 1.0,
        }
    }

    #[test]
    fn frames_map_coordinates() {
        let a = Frame::new(
            Vec3::new(1.0, 2.0, 3.0),
            Vec3::new(0.0, 0.0, 1.0),
            Vec3::new(1.0, 0.0, 0.0),
        );
        let b = Frame::new(
            Vec3::new(-4.0, 0.5, 9.0),
            Vec3::new(1.0, 1.0, 0.0),
            Vec3::new(0.0, 0.0, 1.0),
        );
        let x = Xform::from_frames(&a, &b);
        let p = Vec3::new(0.3, -1.2, 2.2);
        let local = a.local(p);
        assert!((x.point(p) - b.at(local.x, local.y, local.z)).length() < 1e-12);
    }

    #[test]
    fn composition_applies_left_to_right() {
        let a = rot_z(90.0);
        let b = Xform::translation(Vec3::new(1.0, 0.0, 0.0));
        let p = Vec3::new(1.0, 0.0, 0.0);
        assert!((a.then(&b).point(p) - b.point(a.point(p))).length() < 1e-12);
        assert!((a.then(&b).point(p) - Vec3::new(1.0, 1.0, 0.0)).length() < 1e-12);
    }

    #[test]
    fn sketch_planes_take_the_profile_axes_where_they_say() {
        let close = |a: Vec3, b: Vec3| (a - b).length() < 1e-12;
        let (x, y, z) = (
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
            Vec3::new(0.0, 0.0, 1.0),
        );
        let front = SketchPlane::Xz.placement(Vec3::ZERO);
        assert!(
            close(front.point(x), x) && close(front.point(y), z) && close(front.point(z), y * -1.0)
        );
        let side = SketchPlane::Yz.placement(Vec3::new(5.0, 0.0, 0.0));
        assert!(close(side.point(x), Vec3::new(5.0, 1.0, 0.0)));
        assert!(close(side.point(y), Vec3::new(5.0, 0.0, 1.0)));
        assert!(close(side.point(z), Vec3::new(6.0, 0.0, 0.0)));
        assert_eq!(SketchPlane::from_name("XZ"), Some(SketchPlane::Xz));
    }

    #[test]
    fn transformed_part_keeps_volume_scales_and_stays_watertight() {
        let part = cylinder_part(1.0, 3.0);
        let x = rot_z(33.0).then(&Xform {
            s: 2.0,
            t: Vec3::new(5.0, 6.0, 7.0),
            ..Xform::IDENTITY
        });
        let moved = part.transformed(&x);
        let vol = |p: &Part| {
            let (mut m, _) = tessellate_part(p, &TessParams::for_part(p));
            let v = m.signed_volume();
            m.weld(1e-9);
            assert!(m.is_watertight());
            v
        };
        let ratio = vol(&moved) / vol(&part);
        assert!(
            (ratio - 8.0).abs() < 0.05,
            "uniform scale 2 → volume ×8, got {ratio}"
        );
        let b = box_part(1.0, 2.0, 3.0).transformed(&x);
        assert!((vol(&b) - 6.0 * 8.0).abs() < 1e-6);
    }

    /// Volume, centroid and closedness of a part's tessellation (the volume signed: positive
    /// when the faces face outward).
    fn measured(p: &Part) -> (f64, Vec3, bool) {
        let (mut m, rep) = tessellate_part(p, &TessParams::for_part(p));
        let v = m.signed_volume();
        let c = m.centroid().expect("triangles");
        let size = p.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
        m.weld(1e-7 * size);
        (v, c, rep.failed_faces == 0 && m.is_watertight())
    }

    fn mirror_holds(name: &str, p: &Part, m: &Reflection, point: Vec3, normal: Vec3) {
        let (v, c, closed) = measured(p);
        let q = p.mirrored(point, normal).expect("a normal");
        let (mv, mc, mclosed) = measured(&q);
        assert!(closed, "{name}: the original does not close");
        assert!(mclosed, "{name}: its mirror image does not close");
        assert!(mv > 0.0, "{name}: the mirror image faces inward ({mv})");
        assert!(
            (mv - v).abs() <= 2e-3 * v.abs(),
            "{name}: volume {v} became {mv}"
        );
        let size = p.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
        assert!(
            (mc - m.point(c)).length() < 2e-3 * size,
            "{name}: centroid {mc:?}, not {:?}",
            m.point(c)
        );
        // mirrored twice it is the part again
        let back = q.mirrored(point, normal).unwrap();
        let (bv, bc, bclosed) = measured(&back);
        assert!(
            bclosed && (bv - v).abs() <= 2e-3 * v.abs() && (bc - c).length() < 2e-3 * size,
            "{name}: twice"
        );
    }

    #[test]
    fn mirror_images_close_face_outward_and_keep_volume() {
        use crate::geom::Frame;
        use crate::profile::{Profile, ProfileAxis, Seg2};
        let slot = crate::profile::extrude_local(&Profile::slot(20.0, 6.0), 4.0).unwrap();
        let ring = crate::profile::revolve_local(
            &Profile::rectangle(2.0, 3.0).scaled_rotated(1.0, 0.0),
            ProfileAxis::Y,
            std::f64::consts::TAU,
        );
        let ring = ring.unwrap_or_else(|_| crate::primitives::torus_part(5.0, 1.0));
        let drilled = crate::boolean(
            &box_part(10.0, 8.0, 6.0),
            &cylinder_part(2.0, 10.0).transformed(&Xform::translation(Vec3::new(5.0, 4.0, -2.0))),
            nurbix_mesh::csg::BoolOp::Subtract,
        )
        .unwrap();
        let rounded = crate::fillet_edges(&box_part(10.0, 8.0, 6.0), &[0], 2.0).unwrap();
        let twisted = crate::sweep::sweep_local_twisted(
            &[Seg2::Line {
                a: [0.0, 0.0],
                b: [10.0, 0.0],
            }],
            &Profile::rectangle(2.0, 2.0),
            1.0,
            1.0,
        )
        .unwrap();
        // a coil (screw surfaces of circles) and a thickened saddle (an offset of a NURBS
        // surface): the two kinds no file of the corpus has
        let coil =
            crate::helix::helix_sweep_local(&Profile::circle([3.0, 0.0], 0.5), 2.0, 2.5).unwrap();
        let saddle = {
            let mut pts = Vec::new();
            for i in 0..3 {
                for j in 0..3 {
                    let (x, y) = (5.0 * i as f64, 5.0 * j as f64);
                    let zx = if i == 1 { 0.0 } else { 0.04 * x * x };
                    let zy = if j == 1 { 0.0 } else { 0.04 * y * y };
                    pts.push(Vec3::new(x, y, zx - zy));
                }
            }
            let k = vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0];
            let s = NurbsSurface::new(2, 2, k.clone(), k, 3, 3, &pts, &[1.0; 9]).unwrap();
            crate::surfacing::thicken(&crate::primitives::surface_part(s, "saddle"), 0.5).unwrap()
        };
        assert!(coil
            .faces
            .iter()
            .any(|f| matches!(f.surface, Surface::Screw { .. })));
        assert!(saddle
            .faces
            .iter()
            .any(|f| matches!(f.surface, Surface::Offset { .. })));
        let parts: Vec<(&str, Part)> = vec![
            ("coil", coil),
            ("thickened saddle", saddle),
            ("box", box_part(3.0, 4.0, 5.0)),
            ("cylinder", cylinder_part(1.5, 4.0)),
            ("cone", crate::primitives::cone_part(2.0, 3.0)),
            ("sphere", crate::primitives::sphere_part(2.0)),
            ("torus", crate::primitives::torus_part(4.0, 1.0)),
            ("slot", slot),
            ("ring", ring),
            ("drilled block", drilled),
            ("rounded block", rounded),
            ("twisted sweep", twisted),
        ];
        let planes = [
            (Vec3::new(3.0, 0.0, 0.0), Vec3::new(1.0, 0.0, 0.0)),
            (Vec3::new(1.0, 1.0, 1.0), Vec3::new(1.0, 2.0, -1.0)),
        ];
        for (name, p) in &parts {
            for (point, normal) in planes {
                let m = Reflection::across(point, normal).unwrap();
                mirror_holds(name, p, &m, point, normal);
            }
        }
        // the frames of a mirror image stay right-handed
        let m = Reflection::across(Vec3::ZERO, Vec3::new(0.3, -1.0, 0.2)).unwrap();
        let f = m.frame(&Frame::world());
        assert!((f.x.cross(f.y) - f.z).length() < 1e-12);
        assert!(Reflection::across(Vec3::ZERO, Vec3::ZERO).is_none());
    }

    #[test]
    fn a_mirror_image_takes_further_booleans_and_fillets() {
        let m = (Vec3::new(0.0, 0.0, 0.0), Vec3::new(1.0, 0.0, 0.0));
        let block = box_part(10.0, 8.0, 6.0).mirrored(m.0, m.1).unwrap();
        // drilled after mirroring: the hole's volume comes off
        let tool =
            cylinder_part(2.0, 10.0).transformed(&Xform::translation(Vec3::new(-5.0, 4.0, -2.0)));
        let drilled = crate::boolean(&block, &tool, nurbix_mesh::csg::BoolOp::Subtract).unwrap();
        let (v, _, closed) = measured(&drilled);
        let want = 480.0 - std::f64::consts::PI * 4.0 * 6.0;
        assert!(
            closed && (v - want).abs() < 3e-3 * want,
            "drilled mirror image: {v}, want {want}"
        );
        // rounded after mirroring: as much comes off as from the original, edge for edge (the
        // mirror runs the loops the other way, so the edges' numbers differ: found by place)
        let original = box_part(10.0, 8.0, 6.0);
        let refl = Reflection::across(m.0, m.1).unwrap();
        let mid = |e: &Edge| (e.start + e.end) * 0.5;
        let oe = &original.edges()[0];
        let k = block
            .edges()
            .iter()
            .position(|e| (mid(e) - refl.point(mid(oe))).length() < 1e-9)
            .expect("the edge's mirror image");
        let (orig, _, _) = measured(&crate::fillet_edges(&original, &[0], 2.0).unwrap());
        let (mirr, _, closed) = measured(&crate::fillet_edges(&block, &[k], 2.0).unwrap());
        assert!(
            closed && (orig - mirr).abs() < 2e-3 * orig,
            "fillet: {orig} vs {mirr}"
        );
    }
}
