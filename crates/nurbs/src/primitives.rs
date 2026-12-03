//! Exact rational representations of conics (The NURBS Book, Chapter 7).

use crate::curve::NurbsCurve;
use crate::math::Vec3;
use crate::Error;

/// Full circle in the XY plane, centred at `center`: 9 control points, degree 2.
pub fn make_circle(center: Vec3, radius: f64) -> Result<NurbsCurve, Error> {
    if radius <= 0.0 {
        return Err(Error::Invalid("radius must be positive"));
    }
    let w = std::f64::consts::FRAC_1_SQRT_2;
    let unit = [
        (1.0, 0.0, 1.0),
        (1.0, 1.0, w),
        (0.0, 1.0, 1.0),
        (-1.0, 1.0, w),
        (-1.0, 0.0, 1.0),
        (-1.0, -1.0, w),
        (0.0, -1.0, 1.0),
        (1.0, -1.0, w),
        (1.0, 0.0, 1.0),
    ];
    let pts: Vec<Vec3> = unit
        .iter()
        .map(|&(x, y, _)| center + Vec3::new(x, y, 0.0) * radius)
        .collect();
    let wts: Vec<f64> = unit.iter().map(|&(_, _, w)| w).collect();
    let knots = vec![
        0.0, 0.0, 0.0, 0.25, 0.25, 0.5, 0.5, 0.75, 0.75, 1.0, 1.0, 1.0,
    ];
    NurbsCurve::new(2, knots, &pts, &wts)
}

use crate::surface::NurbsSurface;

/// Ruled surface between two compatible curves (same degree and knot vector).
/// `u` follows the curves, `v ∈ [0,1]` blends from `c0` to `c1`.
pub fn make_ruled_surface(c0: &NurbsCurve, c1: &NurbsCurve) -> Result<NurbsSurface, Error> {
    if c0.degree() != c1.degree()
        || c0.knots() != c1.knots()
        || c0.control_points().len() != c1.control_points().len()
    {
        return Err(Error::Invalid("curves must share degree and knot vector"));
    }
    let ctrl = c0
        .control_points()
        .iter()
        .zip(c1.control_points())
        .flat_map(|(&a, &b)| [a, b])
        .collect::<Vec<_>>();
    let n = c0.control_points().len();
    NurbsSurface::from_homogeneous(
        (c0.degree(), 1),
        (c0.knots().to_vec(), vec![0.0, 0.0, 1.0, 1.0]),
        (n, 2),
        ctrl,
    )
}

/// Linear extrusion of a curve along `dir`; `v ∈ [0,1]` runs along the extrusion.
pub fn make_extrusion(curve: &NurbsCurve, dir: Vec3) -> Result<NurbsSurface, Error> {
    let moved = NurbsCurve::from_homogeneous(
        curve.degree(),
        curve.knots().to_vec(),
        curve
            .control_points()
            .iter()
            .map(|c| crate::Vec4::new(c.x + dir.x * c.w, c.y + dir.y * c.w, c.z + dir.z * c.w, c.w))
            .collect(),
    )?;
    make_ruled_surface(curve, &moved)
}

fn arc_count(theta: f64) -> usize {
    let t = theta.to_degrees();
    if t <= 90.0 + 1e-9 {
        1
    } else if t <= 180.0 + 1e-9 {
        2
    } else if t <= 270.0 + 1e-9 {
        3
    } else {
        4
    }
}

fn arc_knots(narcs: usize) -> Vec<f64> {
    let mut k = vec![0.0; 3];
    for i in 1..narcs {
        let v = i as f64 / narcs as f64;
        k.push(v);
        k.push(v);
    }
    k.extend([1.0; 3]);
    k
}

/// A7.1 — circular arc from angle `start` to `end` (radians, counter-clockwise)
/// in the plane spanned by orthonormal `x_axis`, `y_axis` through `center`.
pub fn make_arc(
    center: Vec3,
    x_axis: Vec3,
    y_axis: Vec3,
    radius: f64,
    start: f64,
    end: f64,
) -> Result<NurbsCurve, Error> {
    if radius <= 0.0 {
        return Err(Error::Invalid("radius must be positive"));
    }
    let mut theta = end - start;
    if theta < 0.0 {
        theta += std::f64::consts::TAU;
    }
    if theta <= 0.0 || theta > std::f64::consts::TAU + 1e-12 {
        return Err(Error::Invalid("arc angle must be in (0, 2π]"));
    }
    let narcs = arc_count(theta);
    let dtheta = theta / narcs as f64;
    let w1 = (dtheta / 2.0).cos();
    let at = |a: f64, r: f64| center + (x_axis * a.cos() + y_axis * a.sin()) * r;
    let mut pts = vec![at(start, radius)];
    let mut wts = vec![1.0];
    for i in 1..=narcs {
        let a = start + dtheta * i as f64;
        pts.push(at(a - dtheta / 2.0, radius / w1));
        wts.push(w1);
        pts.push(at(a, radius));
        wts.push(1.0);
    }
    NurbsCurve::new(2, arc_knots(narcs), &pts, &wts)
}

/// A8.1 — surface of revolution of `profile` about the axis through `origin`
/// with unit direction `axis`, sweeping `angle` radians (up to 2π).
/// `u` runs around the axis, `v` along the profile.
pub fn make_revolved_surface(
    profile: &NurbsCurve,
    origin: Vec3,
    axis: Vec3,
    angle: f64,
) -> Result<NurbsSurface, Error> {
    if angle <= 0.0 || angle > std::f64::consts::TAU + 1e-12 {
        return Err(Error::Invalid("angle must be in (0, 2π]"));
    }
    let len = axis.length();
    if len < 1e-12 {
        return Err(Error::Invalid("axis must be non-zero"));
    }
    let t = axis / len;
    let narcs = arc_count(angle);
    let dtheta = angle / narcs as f64;
    let wm = (dtheta / 2.0).cos();
    let nu = 2 * narcs + 1;
    let nv = profile.control_points().len();
    let mut ctrl = vec![crate::Vec4::ZERO; nu * nv];
    for (j, c) in profile.control_points().iter().enumerate() {
        let (p, w) = (c.project(), c.w);
        let o = origin + t * (p - origin).dot(t);
        let xv = p - o;
        let r = xv.length();
        let (x, y) = if r < 1e-14 {
            (Vec3::ZERO, Vec3::ZERO)
        } else {
            let x = xv / r;
            (x, t.cross(x))
        };
        let at = |a: f64, rr: f64| o + (x * a.cos() + y * a.sin()) * rr;
        ctrl[j] = crate::Vec4::from_point(p, w);
        for i in 1..=narcs {
            let a = dtheta * i as f64;
            ctrl[(2 * i - 1) * nv + j] =
                crate::Vec4::from_point(at(a - dtheta / 2.0, r / wm), w * wm);
            ctrl[(2 * i) * nv + j] = crate::Vec4::from_point(at(a, r), w);
        }
    }
    NurbsSurface::from_homogeneous(
        (2, profile.degree()),
        (arc_knots(narcs), profile.knots().to_vec()),
        (nu, nv),
        ctrl,
    )
}
