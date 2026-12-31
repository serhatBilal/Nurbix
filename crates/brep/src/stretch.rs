//! A solid made larger or smaller, by one factor or by another along each axis. The images are
//! exact: planes, straight lines and B-splines stay what they are, circles turn into ellipses,
//! and a round surface becomes a drawn or turned one of an ellipse, or the rational B-spline it
//! is, where no elementary surface is left.

use crate::geom::{Curve, Frame, MeshSurface, Surface};
use crate::ssi::face_range;
use crate::topo::{CoEdge, Edge, Face, Loop, Part};
use crate::xform::Xform;
use nurbix_nurbs::primitives::make_revolved_surface;
use nurbix_nurbs::{NurbsCurve, NurbsSurface, Vec3, Vec4};
use std::collections::HashMap;
use std::f64::consts::{FRAC_PI_2, TAU};
use std::sync::Arc;

/// Every point goes away from `about` by the factors `by`, along x, y and z.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Stretch {
    pub about: Vec3,
    pub by: [f64; 3],
}

/// What cannot be stretched.
#[derive(Clone, Debug, PartialEq)]
pub enum StretchError {
    /// A factor that is not a positive number.
    BadFactor,
    /// A face whose surface has no exact image (an offset of a free-form surface).
    Surface,
}

impl std::fmt::Display for StretchError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            StretchError::BadFactor => "a scale factor must be more than 0",
            StretchError::Surface => {
                "a face parallel to a free-form one can only be scaled by one factor all round"
            }
        })
    }
}

impl std::error::Error for StretchError {}

fn unit(v: Vec3) -> Vec3 {
    v / v.length().max(1e-300)
}

/// A way square to `v`.
fn square_to(v: Vec3) -> Vec3 {
    let (x, y) = (Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 1.0, 0.0));
    unit(v.cross(if v.x.abs() < 0.9 * v.length() { x } else { y }))
}

impl Stretch {
    fn dir(&self, v: Vec3) -> Vec3 {
        Vec3::new(v.x * self.by[0], v.y * self.by[1], v.z * self.by[2])
    }

    pub fn point(&self, p: Vec3) -> Vec3 {
        self.about + self.dir(p - self.about)
    }

    fn homogeneous(&self, c: Vec4) -> Vec4 {
        let p = self.point(c.project());
        Vec4::from_point(p, c.w)
    }

    fn net(&self, s: &NurbsSurface) -> Option<NurbsSurface> {
        let ctrl = s.control_points().iter().map(|&c| self.homogeneous(c));
        let knots = (s.knots_u().to_vec(), s.knots_v().to_vec());
        NurbsSurface::from_homogeneous(s.degrees(), knots, s.net_size(), ctrl.collect()).ok()
    }

    /// The factors along the axis of `frame` and square to it, where they keep what is round
    /// about it round.
    fn round_about(&self, frame: &Frame) -> Option<(f64, f64)> {
        let along = self.dir(frame.z).dot(frame.z);
        let across = self.dir(frame.x).dot(frame.x);
        let kept = |v: Vec3, k: f64| (self.dir(v) - v * k).length() < 1e-12 * k;
        let all = kept(frame.z, along) && kept(frame.x, across) && kept(frame.y, across);
        all.then_some((along, across))
    }

    fn moved(&self, frame: &Frame) -> Frame {
        Frame {
            o: self.point(frame.o),
            ..*frame
        }
    }

    /// The ellipse whose points are `o + p·cos t + q·sin t`.
    fn ellipse(o: Vec3, p: Vec3, q: Vec3) -> Curve {
        // (its axes are where the two ends of a diameter's pair are square to each other)
        let (pp, qq, pq) = (p.dot(p), q.dot(q), p.dot(q));
        let turn = 0.5 * (2.0 * pq).atan2(pp - qq);
        let at = |t: f64| p * t.cos() + q * t.sin();
        let (a, b) = (at(turn), at(turn + FRAC_PI_2));
        let (la, lb) = (a.length(), b.length());
        let frame = Frame::new(o, unit(a.cross(b)), unit(a));
        match (la - lb).abs() < 1e-12 * la {
            true => Curve::Circle { frame, radius: la },
            false => Curve::Ellipse {
                frame,
                a: la,
                b: lb,
            },
        }
    }

    pub fn curve(&self, c: &Curve) -> Option<Curve> {
        Some(match c {
            Curve::Line { o, dir } => Curve::Line {
                o: self.point(*o),
                dir: self.dir(*dir),
            },
            Curve::Circle { frame, radius } => Self::ellipse(
                self.point(frame.o),
                self.dir(frame.x * *radius),
                self.dir(frame.y * *radius),
            ),
            Curve::Ellipse { frame, a, b } => Self::ellipse(
                self.point(frame.o),
                self.dir(frame.x * *a),
                self.dir(frame.y * *b),
            ),
            Curve::Polyline(p) => {
                Curve::Polyline(Arc::new(p.iter().map(|v| self.point(*v)).collect()))
            }
            Curve::Nurbs(n) => {
                let ctrl = n.control_points().iter().map(|&c| self.homogeneous(c));
                let image =
                    NurbsCurve::from_homogeneous(n.degree(), n.knots().to_vec(), ctrl.collect());
                Curve::Nurbs(Arc::new(image.ok()?))
            }
        })
    }

    /// The image of what is turned about the axis of `frame`: the curve `line` (over
    /// `span`), by the angles `turn` (from where `line` lies).
    fn turned(
        &self,
        frame: &Frame,
        line: &Curve,
        span: [f64; 2],
        turn: [f64; 2],
    ) -> Option<Surface> {
        let whole = line.period().is_some_and(|p| span[1] - span[0] >= p);
        let piece = Curve::Nurbs(Arc::new(line.nurbs_between(span[0], span[1])?));
        if self.round_about(frame).is_some() {
            // (a whole ring stays one that comes round)
            return Some(Surface::Revolution {
                curve: Arc::new(self.curve(if whole { line } else { &piece })?),
                origin: self.point(frame.o),
                axis: frame.z,
            });
        }
        let angle = (turn[1] - turn[0]).min(TAU);
        let to = Xform::rotation_about(frame.z, turn[0]);
        let to = Xform::translation(frame.o * -1.0)
            .then(&to)
            .then(&Xform::translation(frame.o));
        let Curve::Nurbs(line) = to.curve(&piece) else {
            return None;
        };
        let net = make_revolved_surface(&line, frame.o, frame.z, angle).ok()?;
        Some(Surface::nurbs(self.net(&net)?))
    }

    /// The image of the surface `face` lies on, at least where it does.
    pub(crate) fn surface(&self, face: &Face) -> Option<Surface> {
        // the range the face takes with some room beside it; a turn all but whole is whole
        let range = || {
            let [u0, u1, v0, v1] = face_range(face);
            let (du, dv) = (0.02 * (u1 - u0), 0.02 * (v1 - v0));
            let whole = u1 - u0 > TAU - 0.3;
            let turn = match whole {
                true => [u0, u0 + TAU],
                false => [u0 - du, u1 + du],
            };
            (turn, [v0 - dv, v1 + dv])
        };
        let line = |frame: &Frame, x: f64, dir: Vec3| Curve::Line {
            o: frame.o + frame.x * x,
            dir,
        };
        Some(match &face.surface {
            Surface::Plane(f) => {
                let (x, y) = (self.dir(f.x), self.dir(f.y));
                Surface::Plane(Frame::new(self.point(f.o), unit(x.cross(y)), unit(x)))
            }
            Surface::Cylinder { frame, radius } => match self.round_about(frame) {
                Some((_, across)) => Surface::Cylinder {
                    frame: self.moved(frame),
                    radius: radius * across,
                },
                None => Surface::Extrusion {
                    curve: Arc::new(self.curve(&Curve::Circle {
                        frame: *frame,
                        radius: *radius,
                    })?),
                    dir: unit(self.dir(frame.z)),
                },
            },
            Surface::Cone {
                frame,
                radius,
                semi_angle,
            } => match self.round_about(frame) {
                Some((along, across)) => Surface::Cone {
                    frame: self.moved(frame),
                    radius: radius * across,
                    semi_angle: (semi_angle.tan() * across / along).atan(),
                },
                None => {
                    let (turn, mut span) = range();
                    // (no farther than the tip, where the surface goes through itself)
                    let slope = semi_angle.tan();
                    if slope.abs() > 1e-12 {
                        let tip = -radius / slope;
                        let [.., v0, v1] = face_range(face);
                        if tip <= v0 + 1e-9 * (1.0 + v0.abs()) {
                            span[0] = span[0].max(tip);
                        } else if tip >= v1 - 1e-9 * (1.0 + v1.abs()) {
                            span[1] = span[1].min(tip);
                        }
                    }
                    let dir = frame.x * slope + frame.z;
                    self.turned(frame, &line(frame, *radius, dir), span, turn)?
                }
            },
            Surface::Sphere { radius, .. } => {
                // (its poles well away from the face's border, where it has none in it)
                let placed = crate::tess::well_placed(face);
                let Surface::Sphere { frame, .. } = &placed.as_ref().unwrap_or(face).surface else {
                    return None;
                };
                let half = Curve::Circle {
                    frame: Frame::new(frame.o, frame.x.cross(frame.z), frame.x),
                    radius: *radius,
                };
                // (from pole to pole)
                self.turned(frame, &half, [-FRAC_PI_2, FRAC_PI_2], [0.0, TAU])?
            }
            Surface::Torus {
                frame,
                major,
                minor,
            } => {
                let (turn, _) = range();
                let ring = Curve::Circle {
                    frame: Frame::new(frame.o + frame.x * *major, frame.x.cross(frame.z), frame.x),
                    radius: *minor,
                };
                self.turned(frame, &ring, [0.0, TAU], turn)?
            }
            Surface::Revolution {
                curve,
                origin,
                axis,
            } => {
                let away = curve.point(0.5 * (range().1[0] + range().1[1])) - *origin;
                let x = away - *axis * away.dot(*axis);
                let x = match x.length() > 1e-9 * (1.0 + away.length()) {
                    true => unit(x),
                    false => square_to(*axis),
                };
                let frame = Frame::new(*origin, *axis, x);
                if self.round_about(&frame).is_some() {
                    return Some(Surface::Revolution {
                        curve: Arc::new(self.curve(curve)?),
                        origin: self.point(*origin),
                        axis: *axis,
                    });
                }
                let (turn, span) = range();
                let span = match &**curve {
                    Curve::Nurbs(n) => {
                        let (a, b) = n.domain();
                        [span[0].max(a), span[1].min(b)]
                    }
                    Curve::Polyline(p) => [span[0].max(0.0), span[1].min(p.len() as f64 - 1.0)],
                    _ => span,
                };
                self.turned(&frame, curve, span, turn)?
            }
            Surface::Screw {
                curve,
                origin,
                axis,
                pitch,
            } => {
                let frame = Frame::new(*origin, *axis, square_to(*axis));
                match self.round_about(&frame) {
                    Some((along, _)) => Surface::Screw {
                        curve: Arc::new(self.curve(curve)?),
                        origin: self.point(*origin),
                        axis: *axis,
                        pitch: pitch * along,
                    },
                    None => {
                        let [u0, u1, v0, v1] = face_range(face);
                        let net = face.surface.screw_nurbs([u0, u1], [v0, v1])?;
                        Surface::nurbs(self.net(&net)?)
                    }
                }
            }
            Surface::Extrusion { curve, dir } => Surface::Extrusion {
                curve: Arc::new(self.curve(curve)?),
                dir: unit(self.dir(*dir)),
            },
            Surface::Offset { .. } => return None,
            Surface::Mesh(m) => Surface::Mesh(Arc::new(MeshSurface {
                points: m.points.iter().map(|&p| self.point(p)).collect(),
                tris: m.tris.clone(),
            })),
            Surface::Nurbs(n) => Surface::nurbs(self.net(n)?),
        })
    }
}

/// `part` made larger or smaller; its faces stay in their order.
pub fn stretched(part: &Part, how: Stretch) -> Result<Part, StretchError> {
    let [x, y, z] = how.by;
    if ![x, y, z].iter().all(|k| *k > 0.0 && k.is_finite()) {
        return Err(StretchError::BadFactor);
    }
    let same = |a: f64, b: f64| (a - b).abs() <= 1e-12 * a;
    if same(x, y) && same(x, z) {
        return Ok(part.transformed(&Xform {
            t: how.about * (1.0 - x),
            s: x,
            ..Xform::IDENTITY
        }));
    }
    let image = |e: &Arc<Edge>| {
        let curve = how.curve(&e.curve)?;
        let (a, b) = (how.point(e.start), how.point(e.end));
        Some(Arc::new(Edge::new(curve, a, b, e.same_sense()).like(e)))
    };
    let mut done: HashMap<*const Edge, Arc<Edge>> = HashMap::new();
    let mut faces = Vec::with_capacity(part.faces.len());
    for f in &part.faces {
        let surface = how.surface(f).ok_or(StretchError::Surface)?;
        let mut loops = Vec::with_capacity(f.loops.len());
        for l in &f.loops {
            let mut coedges = Vec::with_capacity(l.coedges.len());
            for c in &l.coedges {
                let key = Arc::as_ptr(&c.edge);
                let edge = match done.get(&key) {
                    Some(e) => e.clone(),
                    None => {
                        let e = image(&c.edge).ok_or(StretchError::Surface)?;
                        done.insert(key, e.clone());
                        e
                    }
                };
                coedges.push(CoEdge {
                    edge,
                    forward: c.forward,
                });
            }
            loops.push(Loop { coedges });
        }
        // the face looks the way it did: the new surface may have its normal the other way
        let same_sense = match f.loops.first().and_then(|l| l.coedges.first()) {
            None => f.same_sense,
            Some(_) => {
                let [u0, u1, v0, v1] = face_range(f);
                let (u, v) = (0.5 * (u0 + u1), 0.5 * (v0 + v1));
                let p = f.surface.point(u, v);
                let n = f.surface.normal(u, v);
                // (normals go by the inverse of the factors)
                let n = Vec3::new(n.x / x, n.y / y, n.z / z);
                let (s, t) = surface.inverse(how.point(p), None);
                (surface.normal(s, t).dot(n) > 0.0) == f.same_sense
            }
        };
        faces.push(Face {
            surface,
            same_sense,
            loops,
        });
    }
    let wires: Option<Vec<_>> = part.wires.iter().map(image).collect();
    Ok(Part {
        name: part.name.clone(),
        faces,
        color: part.color,
        face_colors: part.face_colors.clone(),
        names: part.names.clone(),
        wires: wires.ok_or(StretchError::Surface)?,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::boolean::boolean;
    use crate::primitives::{box_part, cone_part, cylinder_part, sphere_part, torus_part};
    use crate::tess::{tessellate_part, TessParams};
    use nurbix_mesh::csg::BoolOp;

    fn measured(p: &Part) -> (f64, Vec3) {
        let t = TessParams {
            deflection: 0.05 * TessParams::for_part(p).deflection,
            max_angle: 0.05,
            refine: true,
        };
        let (mut m, rep) = tessellate_part(p, &t);
        assert_eq!(rep.failed_faces, 0, "{:?}", rep.failures);
        let (v, c) = (m.signed_volume(), m.centroid().unwrap());
        let (lo, hi) = p.bounds().unwrap();
        m.weld(1e-7 * (hi - lo).length());
        assert!(m.is_watertight());
        (v, c)
    }

    fn holds(name: &str, p: &Part, by: [f64; 3]) -> Part {
        let how = Stretch {
            about: Vec3::new(1.0, -2.0, 0.5),
            by,
        };
        let q = stretched(p, how).unwrap_or_else(|e| panic!("{name}: {e}"));
        let ((v, c), (w, d)) = (measured(p), measured(&q));
        let want = v * by[0] * by[1] * by[2];
        assert!(
            (w - want).abs() < 2e-3 * want,
            "{name} {by:?}: {w}, not {want}"
        );
        let size = q.bounds().map(|(lo, hi)| (hi - lo).length()).unwrap();
        let off = (how.point(c) - d).length();
        assert!(off < 2e-3 * size, "{name} {by:?}: middle off by {off}");
        // every edge lies on its faces as well as it did
        let off = |f: &Face, e: &Edge| {
            let (a, b) = e.range();
            let at = |k: i32| e.curve.point(a + (b - a) * k as f64 / 8.0);
            let away = (0..=8).map(at).map(|p| {
                let (u, v) = f.surface.inverse(p, None);
                (f.surface.point(u, v) - p).length()
            });
            away.fold(0.0, f64::max)
        };
        for (f, g) in p.faces.iter().zip(&q.faces) {
            let edges = |f: &Face| -> Vec<Arc<Edge>> {
                let all = f.loops.iter().flat_map(|l| &l.coedges);
                all.map(|c| c.edge.clone()).collect()
            };
            for (d, e) in edges(f).iter().zip(edges(g)) {
                let (was, is) = (off(f, d), off(g, &e));
                assert!(
                    is < 1e-7 * size + 4.0 * was,
                    "{name} {by:?}: edge off its face by {is}, before {was}"
                );
            }
        }
        q
    }

    /// Each kind of round surface, whole, cut and lying across the axes.
    #[test]
    fn solids_grow_by_another_factor_along_each_axis() {
        let slanted = Xform::rotation_about(Vec3::new(0.6, 0.0, 0.8), 0.7);
        let cut = |p: &Part| {
            let b = box_part(20.0, 20.0, 20.0)
                .transformed(&Xform::translation(Vec3::new(0.7, -10.0, -10.0)));
            boolean(p, &b, BoolOp::Subtract).unwrap()
        };
        for (name, p) in [
            ("block", box_part(3.0, 4.0, 5.0)),
            ("rod", cylinder_part(2.0, 5.0)),
            ("cone", cone_part(2.0, 5.0)),
            ("ball", sphere_part(2.0)),
            ("ring", torus_part(4.0, 1.0)),
        ] {
            for p in [&p, &cut(&p), &cut(&p).transformed(&slanted)] {
                holds(name, p, [2.0, 2.0, 2.0]);
                holds(name, p, [1.0, 1.0, 2.5]);
                holds(name, p, [1.5, 0.7, 1.0]);
            }
        }
    }

    #[test]
    fn what_stays_round_stays_a_cylinder_or_a_cone() {
        let long = holds("rod", &cylinder_part(2.0, 5.0), [1.5, 1.5, 3.0]);
        let round = |s: &Surface| matches!(s, Surface::Cylinder { radius, .. } if *radius == 3.0);
        assert!(long.faces.iter().any(|f| round(&f.surface)));
        let high = holds("cone", &cone_part(2.0, 5.0), [1.0, 1.0, 2.0]);
        let cone = |s: &Surface| matches!(s, Surface::Cone { .. });
        assert!(high.faces.iter().any(|f| cone(&f.surface)));
        for by in [[1.0, 0.0, 1.0], [1.0, -1.0, 1.0], [f64::NAN; 3]] {
            let about = Vec3::ZERO;
            let made = stretched(&long, Stretch { about, by });
            assert_eq!(made.unwrap_err(), StretchError::BadFactor);
        }
    }

    /// A stretched solid is a solid like any other.
    #[test]
    fn a_stretched_part_takes_further_steps() {
        let drill =
            cylinder_part(2.0, 20.0).transformed(&Xform::translation(Vec3::new(5.0, 5.0, -5.0)));
        let drilled = boolean(&box_part(10.0, 10.0, 6.0), &drill, BoolOp::Subtract).unwrap();
        let q = holds("plate", &drilled, [2.0, 1.0, 1.0]);
        let (v, _) = measured(&q);
        let bar =
            box_part(30.0, 2.0, 2.0).transformed(&Xform::translation(Vec3::new(-5.0, 6.0, 2.0)));
        let cut = boolean(&q, &bar, BoolOp::Subtract).unwrap();
        let hole = boolean(&bar, &q, BoolOp::Intersect).unwrap();
        assert!((v - measured(&hole).0 - measured(&cut).0).abs() < 1e-3 * v);
        let edges = q.edges();
        let rim = (0..edges.len())
            .find(|&i| matches!(edges[i].curve, Curve::Ellipse { .. }) && edges[i].start.z > 1.0)
            .unwrap();
        let rounded = crate::fillet_edges(&q, &[rim], 0.4).unwrap();
        assert!(measured(&rounded).0 < v);
    }
}
