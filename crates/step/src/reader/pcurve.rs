//! Curves given in a surface's parameter plane (`PCURVE`): an edge whose geometry is one, or
//! a `SURFACE_CURVE` whose 3D curve cannot be read, gets its 3D curve from the surface and the
//! 2D curve. Lines on planes and the lines of constant `u` or `v` of the elementary surfaces
//! come out exact (lines, circles); the rest is interpolated through points of the surface.
//!
//! The parameters are those of ISO 10303-42, which the surfaces here share: angles of
//! cylinders, cones, spheres, tori and surfaces of revolution in the file's plane-angle unit,
//! lengths in its length unit, B-spline surfaces by their knots.

use super::{list, refp, Reader, R};
use crate::part21::Param;
use nurbix_brep::{Curve, Edge, Frame, Surface};
use nurbix_nurbs::{fit::interpolate_curve_at, NurbsCurve, Vec3, Vec4};
use std::sync::Arc;

/// What [`Reader::check_pcurves`] found.
#[derive(Debug, Default, Clone)]
pub struct PcurveCheck {
    /// Parameter curves of edges that also have a 3D curve.
    pub pcurves: usize,
    /// Those of which a 3D curve could be made.
    pub lifted: usize,
    /// The farthest a curve made from a parameter curve lies from the edge's own 3D curve.
    pub worst: f64,
    /// Why the others could not be made (first few).
    pub failures: Vec<String>,
}

/// How the parameters of `s` in a file scale to ours: angles by `ang` (radians per unit).
fn uv_scale(s: &Surface, ang: f64) -> (f64, f64) {
    let turning = |c: &Curve| {
        if matches!(c, Curve::Circle { .. } | Curve::Ellipse { .. }) {
            ang
        } else {
            1.0
        }
    };
    match s {
        Surface::Cylinder { .. } | Surface::Cone { .. } => (ang, 1.0),
        Surface::Sphere { .. } | Surface::Torus { .. } => (ang, ang),
        Surface::Revolution { curve, .. } | Surface::Screw { curve, .. } => (ang, turning(curve)),
        Surface::Extrusion { curve, .. } => (turning(curve), 1.0),
        Surface::Offset { base, .. } => uv_scale(base, ang),
        Surface::Plane(_) | Surface::Nurbs(_) | Surface::Mesh(_) => (1.0, 1.0),
    }
}

/// The axis the surface turns about with `u`, when it does.
fn turning_axis(s: &Surface) -> Option<(Vec3, Vec3)> {
    match s {
        Surface::Cylinder { frame, .. }
        | Surface::Cone { frame, .. }
        | Surface::Sphere { frame, .. }
        | Surface::Torus { frame, .. } => Some((frame.o, frame.z)),
        Surface::Revolution { origin, axis, .. } => Some((*origin, *axis)),
        _ => None,
    }
}

/// A curve of the plane `z = 0` laid into the plane of `f`.
fn plane_curve(f: &Frame, c2: &Curve) -> R<Curve> {
    let at = |p: Vec3| f.at(p.x, p.y, 0.0);
    let dir = |d: Vec3| f.x * d.x + f.y * d.y;
    let frame = |g: &Frame| {
        let (x, y) = (dir(g.x), dir(g.y));
        Frame {
            o: at(g.o),
            x,
            y,
            z: x.cross(y),
        }
    };
    Ok(match c2 {
        Curve::Line { o, dir: d } => Curve::Line {
            o: at(*o),
            dir: dir(*d),
        },
        Curve::Circle { frame: g, radius } => Curve::Circle {
            frame: frame(g),
            radius: *radius,
        },
        Curve::Ellipse { frame: g, a, b } => Curve::Ellipse {
            frame: frame(g),
            a: *a,
            b: *b,
        },
        Curve::Nurbs(c) => {
            let ctrl: Vec<Vec4> = c
                .control_points()
                .iter()
                .map(|h| {
                    let p = f.o * h.w + f.x * h.x + f.y * h.y;
                    Vec4::new(p.x, p.y, p.z, h.w)
                })
                .collect();
            let n = NurbsCurve::from_homogeneous(c.degree(), c.knots().to_vec(), ctrl)
                .map_err(|e| e.to_string())?;
            Curve::Nurbs(Arc::new(n))
        }
        Curve::Polyline(p) => Curve::Polyline(Arc::new(p.iter().map(|q| at(*q)).collect())),
    })
}

/// The parameter of the line `o + t·dir` of the parameter plane (in the file's units, scaled
/// to ours by `scale`) at the point `p` of `surf`: of the copies of `p`'s parameters a period
/// apart, the one nearest the line.
fn line_param(surf: &Surface, o: Vec3, dir: Vec3, scale: (f64, f64), p: Vec3) -> f64 {
    let (u, v) = surf.inverse(p, None);
    let turns = |per: Option<f64>| -> Vec<f64> {
        match per {
            Some(per) => (-2..=2).map(|k| k as f64 * per).collect(),
            None => vec![0.0],
        }
    };
    let mut best = (f64::MAX, 0.0);
    for du in turns(surf.period_u()) {
        for dv in turns(surf.period_v()) {
            let q = Vec3::new((u + du) / scale.0, (v + dv) / scale.1, 0.0);
            let t = (q - o).dot(dir) / dir.dot(dir);
            let d = (o + dir * t - q).length();
            if d < best.0 - 1e-9 {
                best = (d, t);
            }
        }
    }
    best.1
}

/// The 3D curve of the curve `c2` of the parameter plane of `surf` (`scale`: our parameters
/// per file parameter), for an edge from `s` to `t`; its parameter rises with `c2`'s.
pub(super) fn lift_curve(
    surf: &Surface,
    c2: &Curve,
    scale: (f64, f64),
    s: Vec3,
    t: Vec3,
) -> R<Curve> {
    if let Surface::Plane(f) = surf {
        return plane_curve(f, c2);
    }
    let (su, sv) = scale;
    let at = |x: f64| {
        let q = c2.point(x);
        surf.point(q.x * su, q.y * sv)
    };
    if let Curve::Line { o, dir } = c2 {
        let (du, dv) = (dir.x * su, dir.y * sv);
        let (u0, v0) = (o.x * su, o.y * sv);
        let size = du.hypot(dv);
        if size <= 0.0 {
            return Err("parameter line without a direction".into());
        }
        let p0 = surf.point(u0, v0);
        // v constant: a circle about the axis the surface turns round
        if dv.abs() <= 1e-12 * size {
            if let Some((origin, axis)) = turning_axis(surf) {
                let c = origin + axis * (p0 - origin).dot(axis);
                let radius = (p0 - c).length();
                if radius <= 1e-12 * (1.0 + c.length()) {
                    return Err("parameter line at a pole".into());
                }
                let z = if du > 0.0 { axis } else { axis * -1.0 };
                return Ok(Curve::Circle {
                    frame: Frame::new(c, z, p0 - c),
                    radius,
                });
            }
        }
        // u constant: a line of the cylinder, cone or extrusion, a meridian of sphere or torus
        if du.abs() <= 1e-12 * size {
            let radial = |f: &Frame| f.x * u0.cos() + f.y * u0.sin();
            let meridian = |c: Vec3, x: Vec3, up: Vec3, radius: f64| {
                let y = if dv > 0.0 { up } else { up * -1.0 };
                Curve::Circle {
                    frame: Frame {
                        o: c,
                        x,
                        y,
                        z: x.cross(y),
                    },
                    radius,
                }
            };
            match surf {
                Surface::Cylinder { frame, .. } => {
                    return Ok(Curve::Line {
                        o: p0,
                        dir: frame.z * dv,
                    })
                }
                Surface::Cone {
                    frame, semi_angle, ..
                } => {
                    return Ok(Curve::Line {
                        o: p0,
                        dir: (frame.z + radial(frame) * semi_angle.tan()) * dv,
                    })
                }
                Surface::Extrusion { dir: d, .. } => {
                    return Ok(Curve::Line {
                        o: p0,
                        dir: *d * dv,
                    })
                }
                Surface::Sphere { frame, radius } => {
                    // the circle's angle is v itself: its x the radial direction at v = 0
                    let c = meridian(frame.o, radial(frame), frame.z, *radius);
                    return Ok(c);
                }
                Surface::Torus {
                    frame,
                    major,
                    minor,
                } => {
                    let x = radial(frame);
                    return Ok(meridian(frame.o + x * *major, x, frame.z, *minor));
                }
                _ => {}
            }
        }
    }
    // the rest: through points of the surface, as many as it takes
    let (a, b) = match c2 {
        Curve::Nurbs(c) => c.domain(),
        Curve::Polyline(p) => (0.0, (p.len() - 1) as f64),
        Curve::Line { o, dir } => {
            let (ta, tb) = (
                line_param(surf, *o, *dir, scale, s),
                line_param(surf, *o, *dir, scale, t),
            );
            (ta.min(tb), ta.max(tb))
        }
        Curve::Circle { .. } | Curve::Ellipse { .. } => {
            return Err("a conic in the parameter plane of a curved surface".into())
        }
    };
    if b - a <= 1e-14 * (1.0 + a.abs() + b.abs()) {
        return Err("parameter curve without length".into());
    }
    let mut n = 16usize;
    loop {
        let params: Vec<f64> = (0..=n).map(|k| k as f64 / n as f64).collect();
        let pts: Vec<Vec3> = params.iter().map(|x| at(a + (b - a) * x)).collect();
        let size = pts.iter().map(|p| p.length()).fold(1.0, f64::max);
        let c = interpolate_curve_at(&pts, &params, 3.min(n)).map_err(|e| e.to_string())?;
        let off = (0..n)
            .map(|k| {
                let x = (k as f64 + 0.5) / n as f64;
                (c.point_at(x) - at(a + (b - a) * x)).length()
            })
            .fold(0.0, f64::max);
        if off <= 1e-7 * size || n >= 512 {
            return Ok(Curve::Nurbs(Arc::new(c)));
        }
        n *= 2;
    }
}

impl Reader<'_> {
    /// The 3D curve of `PCURVE` `id` for an edge from `s` to `t`, and whether its direction is
    /// the entity's own.
    fn lift(&mut self, id: u64, s: Vec3, t: Vec3) -> R<(Curve, bool)> {
        let r = self.rec(id, "PCURVE")?;
        let surf = self.surface(refp(&r.params, 1)?)?;
        let rep = self.ent(refp(&r.params, 2)?)?;
        let rr = rep
            .record("DEFINITIONAL_REPRESENTATION")
            .or_else(|| rep.record("REPRESENTATION"))
            .ok_or("parameter curve without a representation")?;
        let item = list(&rr.params, 1)?
            .first()
            .and_then(Param::reference)
            .ok_or("parameter curve without a curve")?;
        let (c2, agree) = self.curve(item)?;
        let scale = uv_scale(&surf, self.angle_scale);
        Ok((lift_curve(&surf, &c2, scale, s, t)?, agree))
    }

    /// The parameter curves of edge geometry `id`: itself, or those of a surface curve.
    fn pcurves_of(&self, id: u64) -> Vec<u64> {
        let Ok(e) = self.ent(id) else {
            return Vec::new();
        };
        if e.has("PCURVE") {
            return vec![id];
        }
        let name = e.primary_name();
        let Some(items) = e.record(name).and_then(|r| r.params.get(2)?.list()) else {
            return Vec::new();
        };
        items
            .iter()
            .filter_map(Param::reference)
            .filter(|p| self.ent(*p).is_ok_and(|e| e.has("PCURVE")))
            .collect()
    }

    /// The curve of edge geometry `id` from its parameter curves, for an edge from `s` to
    /// `t`: the first that gives one.
    pub(super) fn curve_from_pcurves(&mut self, id: u64, s: Vec3, t: Vec3) -> R<(Curve, bool)> {
        let mut why = String::from("no parameter curve");
        for p in self.pcurves_of(id) {
            match self.lift(p, s, t) {
                Ok(c) => return Ok(c),
                Err(e) => why = e,
            }
        }
        Err(why)
    }

    /// Every edge with a 3D curve and parameter curves: the curves made from the parameter
    /// curves measured against the 3D curve (what tells whether the surfaces here are
    /// parametrised as the file's).
    pub fn check_pcurves(&mut self) -> PcurveCheck {
        let mut out = PcurveCheck::default();
        let ids: Vec<u64> = self.file().order.clone();
        for id in ids {
            let Some(r) = self.file().entities[&id].record("EDGE_CURVE") else {
                continue;
            };
            let (Ok(a), Ok(b), Ok(g)) =
                (refp(&r.params, 1), refp(&r.params, 2), refp(&r.params, 3))
            else {
                continue;
            };
            let same = r.params.get(4).and_then(Param::bool).unwrap_or(true);
            let pcs = self.pcurves_of(g);
            if pcs.is_empty() || pcs == [g] {
                continue;
            }
            let (Ok(s), Ok(t), Ok((c3, _))) = (self.vertex(a), self.vertex(b), self.curve(g))
            else {
                continue;
            };
            for p in pcs {
                out.pcurves += 1;
                match self.lift(p, s, t) {
                    Ok((c, agree)) => {
                        out.lifted += 1;
                        let e = Edge::new(c, s, t, same == agree);
                        let (ta, tb) = e.range();
                        for k in 0..=8 {
                            let q = e.curve.point(ta + (tb - ta) * k as f64 / 8.0);
                            let d = (c3.point(c3.inverse(q)) - q).length();
                            if d > out.worst {
                                out.worst = d;
                            }
                        }
                    }
                    Err(e) => {
                        if out.failures.len() < 8 {
                            out.failures.push(format!("#{p}: {e}"));
                        }
                    }
                }
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::PI;

    fn line2(o: (f64, f64), d: (f64, f64)) -> Curve {
        Curve::Line {
            o: Vec3::new(o.0, o.1, 0.0),
            dir: Vec3::new(d.0, d.1, 0.0),
        }
    }

    /// The curve made agrees with the surface along the parameter curve.
    fn follows(surf: &Surface, c2: &Curve, scale: (f64, f64), c: &Curve, a: f64, b: f64) {
        let e = {
            let p = |x: f64| {
                let q = c2.point(x);
                surf.point(q.x * scale.0, q.y * scale.1)
            };
            (p(a), p(b))
        };
        let edge = Edge::new(c.clone(), e.0, e.1, true);
        let (ta, tb) = edge.range();
        for k in 0..=16 {
            let x = k as f64 / 16.0;
            let q = c2.point(a + (b - a) * x);
            let want = surf.point(q.x * scale.0, q.y * scale.1);
            let got = c.point(ta + (tb - ta) * x);
            assert!((got - want).length() < 1e-6, "{k}: {got:?} {want:?}");
        }
    }

    #[test]
    fn parameter_lines_of_elementary_surfaces_come_out_exact() {
        let f = Frame::new(
            Vec3::new(1.0, 2.0, 3.0),
            Vec3::new(0.0, 1.0, 1.0),
            Vec3::new(1.0, 0.0, 0.0),
        );
        let ends = (Vec3::ZERO, Vec3::ZERO);
        let cyl = Surface::Cylinder {
            frame: f,
            radius: 4.0,
        };
        // degrees in the file
        let deg = (PI / 180.0, 1.0);
        let around = line2((30.0, 5.0), (-1.0, 0.0));
        let c = lift_curve(&cyl, &around, deg, ends.0, ends.1).unwrap();
        assert!(matches!(c, Curve::Circle { radius, .. } if (radius - 4.0).abs() < 1e-12));
        follows(&cyl, &around, deg, &c, 0.0, 90.0);
        let along = line2((30.0, 5.0), (0.0, -2.0));
        let c = lift_curve(&cyl, &along, deg, ends.0, ends.1).unwrap();
        assert!(matches!(c, Curve::Line { .. }));
        follows(&cyl, &along, deg, &c, 0.0, 3.0);

        let rad = (1.0, 1.0);
        let cone = Surface::Cone {
            frame: f,
            radius: 2.0,
            semi_angle: 0.4,
        };
        let c = lift_curve(&cone, &line2((1.0, 0.5), (0.0, 1.0)), rad, ends.0, ends.1).unwrap();
        assert!(matches!(c, Curve::Line { .. }));
        follows(&cone, &line2((1.0, 0.5), (0.0, 1.0)), rad, &c, 0.0, 2.0);
        let c = lift_curve(&cone, &line2((1.0, 0.5), (2.0, 0.0)), rad, ends.0, ends.1).unwrap();
        assert!(matches!(c, Curve::Circle { .. }));

        let sphere = Surface::Sphere {
            frame: f,
            radius: 3.0,
        };
        for d in [1.0, -1.0] {
            let m = line2((0.7, 0.1), (0.0, d));
            let c = lift_curve(&sphere, &m, rad, ends.0, ends.1).unwrap();
            assert!(matches!(c, Curve::Circle { radius, .. } if (radius - 3.0).abs() < 1e-12));
            follows(&sphere, &m, rad, &c, 0.0, 1.0);
        }
        let torus = Surface::Torus {
            frame: f,
            major: 5.0,
            minor: 1.0,
        };
        let m = line2((2.0, 0.3), (0.0, 1.0));
        let c = lift_curve(&torus, &m, rad, ends.0, ends.1).unwrap();
        assert!(matches!(c, Curve::Circle { radius, .. } if (radius - 1.0).abs() < 1e-12));
        follows(&torus, &m, rad, &c, 0.0, 2.0);
        let p = line2((2.0, 0.3), (1.0, 0.0));
        let c = lift_curve(&torus, &p, rad, ends.0, ends.1).unwrap();
        let want = 5.0 + 0.3f64.cos();
        assert!(matches!(c, Curve::Circle { radius, .. } if (radius - want).abs() < 1e-12));
        follows(&torus, &p, rad, &c, 0.0, 2.0);

        // a circle of a plane's parameters is that circle in the plane
        let circle2 = Curve::Circle {
            frame: Frame::new(
                Vec3::new(2.0, 1.0, 0.0),
                Vec3::new(0.0, 0.0, 1.0),
                Vec3::new(0.0, 1.0, 0.0),
            ),
            radius: 1.5,
        };
        let plane = Surface::Plane(f);
        let c = lift_curve(&plane, &circle2, rad, ends.0, ends.1).unwrap();
        let Curve::Circle { frame, radius } = &c else {
            panic!("{c:?}");
        };
        assert!((radius - 1.5).abs() < 1e-12 && (frame.z - f.z).length() < 1e-12);
        assert!(
            (c.point(0.3) - plane.point(2.0 - 1.5 * 0.3f64.sin(), 1.0 + 1.5 * 0.3f64.cos()))
                .length()
                < 1e-12
        );
    }

    #[test]
    fn a_slanted_parameter_line_of_a_cylinder_is_a_helix_through_its_ends() {
        let cyl = Surface::Cylinder {
            frame: Frame::world(),
            radius: 2.0,
        };
        // one and a half turns, rising 6
        let line = line2((0.5, 1.0), (1.0, 2.0 / PI));
        let at = |x: f64| cyl.point(0.5 + x, 1.0 + 2.0 / PI * x);
        let (s, t) = (at(0.0), at(3.0 * PI));
        let c = lift_curve(&cyl, &line, (1.0, 1.0), s, t).unwrap();
        let Curve::Nurbs(n) = &c else {
            panic!("{c:?}");
        };
        let (a, b) = n.domain();
        assert!((n.point_at(a) - s).length() < 1e-9 && (n.point_at(b) - t).length() < 1e-9);
        for k in 0..=200 {
            let x = k as f64 / 200.0;
            let p = n.point_at(a + (b - a) * x);
            assert!((p.x.hypot(p.y) - 2.0).abs() < 1e-6, "{k}: off the cylinder");
            assert!((p - at(3.0 * PI * x)).length() < 1e-6, "{k}: off the helix");
        }
        // given backwards, the same curve (the parameter still rises with the line's)
        let back = lift_curve(&cyl, &line, (1.0, 1.0), t, s).unwrap();
        assert!((back.point(a) - s).length() < 1e-9);
    }
}
