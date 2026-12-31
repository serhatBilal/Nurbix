//! Analytic and NURBS curves/surfaces with a uniform parametric interface.
//!
//! Parameterisations follow ISO 10303-42 so STEP entities map directly:
//! * Plane      `P = o + u·x + v·y`
//! * Cylinder   `P = o + r(cos u·x + sin u·y) + v·z`
//! * Cone       `P = o + (r + v·tan a)(cos u·x + sin u·y) + v·z`
//! * Sphere     `P = c + R(cos v(cos u·x + sin u·y) + sin v·z)`, v ∈ [-π/2, π/2]
//! * Torus      `P = c + (R + r cos v)(cos u·x + sin u·y) + r sin v·z`

use nurbix_nurbs::{NurbsCurve, NurbsSurface, Vec3};
use std::cell::RefCell;
use std::f64::consts::TAU;
use std::sync::Arc;

/// Right-handed orthonormal frame.
#[derive(Clone, Copy, Debug)]
pub struct Frame {
    pub o: Vec3,
    pub x: Vec3,
    pub y: Vec3,
    pub z: Vec3,
}

fn unit(v: Vec3) -> Vec3 {
    let l = v.length();
    if l > 0.0 {
        v / l
    } else {
        v
    }
}

impl Frame {
    /// Build from origin, axis (z) and a reference direction (x hint).
    pub fn new(o: Vec3, axis: Vec3, ref_dir: Vec3) -> Frame {
        let z = unit(axis);
        let mut x = ref_dir - z * ref_dir.dot(z);
        if x.length() < 1e-12 {
            let helper = if z.x.abs() < 0.9 {
                Vec3::new(1.0, 0.0, 0.0)
            } else {
                Vec3::new(0.0, 1.0, 0.0)
            };
            x = helper - z * helper.dot(z);
        }
        let x = unit(x);
        Frame {
            o,
            x,
            y: z.cross(x),
            z,
        }
    }

    pub fn world() -> Frame {
        Frame::new(
            Vec3::ZERO,
            Vec3::new(0.0, 0.0, 1.0),
            Vec3::new(1.0, 0.0, 0.0),
        )
    }

    /// Coordinates of `p` in this frame.
    pub fn local(&self, p: Vec3) -> Vec3 {
        let d = p - self.o;
        Vec3::new(d.dot(self.x), d.dot(self.y), d.dot(self.z))
    }

    pub fn at(&self, x: f64, y: f64, z: f64) -> Vec3 {
        self.o + self.x * x + self.y * y + self.z * z
    }
}

/// Rotate `p` about the axis through `o` with unit direction `d` by `a` radians (Rodrigues).
pub fn rotate_about(p: Vec3, o: Vec3, d: Vec3, a: f64) -> Vec3 {
    o + rotate_dir(p - o, d, a)
}

pub fn rotate_dir(v: Vec3, d: Vec3, a: f64) -> Vec3 {
    let (s, c) = a.sin_cos();
    v * c + d.cross(v) * s + d * (d.dot(v) * (1.0 - c))
}

/// Shift `a` by multiples of `period` so it is as close as possible to `hint`.
pub fn unwrap_near(a: f64, hint: f64, period: f64) -> f64 {
    a + ((hint - a) / period).round() * period
}

/// A NURBS surface plus the closure of its parameter domain. A patch that closes on itself
/// (e.g. a B-spline cylinder) behaves like a periodic surface: parameters are unwrapped
/// along boundaries and wrapped back into the domain for evaluation.
#[derive(Clone)]
pub struct NurbsPatch {
    surf: Arc<NurbsSurface>,
    closed_u: bool,
    closed_v: bool,
    /// Distance at which a closest point found from a hint is trusted without a global search.
    near: f64,
    /// The box round the control points: all of the surface lies in it.
    hull: (Vec3, Vec3),
    /// The boxes of faces on it, once they were asked for (shared with the clones).
    pub(crate) boxes: Arc<std::sync::Mutex<Vec<crate::extent::FaceBox>>>,
    /// The points of the coarse grid that seeds a global closest-point search, evaluated the
    /// first time one is needed (and shared with the clones: they are of the same surface).
    grid: Arc<std::sync::OnceLock<SeedGrid>>,
    /// Which of its sides are drawn together in a point (the first and last `u`, the first and
    /// last `v`), once that was asked.
    points: Arc<std::sync::OnceLock<[bool; 4]>>,
    /// What it really is, once it was asked (shared with the clones).
    pub(crate) form: Arc<std::sync::OnceLock<crate::recognize::form::Form>>,
}

/// Points of a surface over a grid of its parameters, in tiles, so that the nearest are found
/// without looking at each.
struct SeedGrid {
    points: Vec<Vec3>,
    tiles: Vec<Tile>,
}

/// A few neighbouring points of a [`SeedGrid`]: a ball round them, and which they are.
struct Tile {
    middle: Vec3,
    radius: f64,
    points: Vec<u32>,
}

impl SeedGrid {
    /// Of `rows` rows, one after the other.
    fn new(points: Vec<Vec3>, rows: usize) -> Self {
        const SIDE: usize = 8;
        let across = points.len() / rows;
        let mut tiles = Vec::new();
        for i in (0..rows).step_by(SIDE) {
            for j in (0..across).step_by(SIDE) {
                let of_row = |r: usize| (j..(j + SIDE).min(across)).map(move |c| r * across + c);
                let own: Vec<u32> = (i..(i + SIDE).min(rows))
                    .flat_map(of_row)
                    .map(|k| k as u32)
                    .collect();
                let sum = (own.iter()).fold(Vec3::ZERO, |s, k| s + points[*k as usize]);
                let middle = sum * (1.0 / own.len() as f64);
                let off = |k: &u32| (points[*k as usize] - middle).length();
                let radius = own.iter().map(off).fold(0.0, f64::max);
                tiles.push(Tile {
                    middle,
                    radius,
                    points: own,
                });
            }
        }
        Self { points, tiles }
    }

    /// The four points nearest to `p`, nearest first (of two as near, the earlier one first):
    /// how far, and which.
    fn nearest(&self, p: Vec3) -> Vec<(f64, usize)> {
        let mut found: Vec<(f64, usize)> = Vec::with_capacity(5);
        let mut tiles: Vec<(f64, &Tile)> = (self.tiles.iter())
            .map(|t| {
                let d = (t.middle - p).length();
                // (rounding must not hide one)
                (d - t.radius - 1e-12 * (d + t.radius), t)
            })
            .collect();
        tiles.sort_unstable_by(|a, b| a.0.total_cmp(&b.0));
        for (least, t) in tiles {
            if found.len() == 4 && least > found[3].0 {
                break;
            }
            for &k in &t.points {
                let new = ((self.points[k as usize] - p).length(), k as usize);
                if found.len() < 4 || new < found[3] {
                    let at = found.partition_point(|f| *f < new);
                    found.insert(at, new);
                    found.truncate(4);
                }
            }
        }
        found
    }
}

// the grid is a cache, no part of the surface: it stays out (fingerprints of parts read this)
impl std::fmt::Debug for NurbsPatch {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("NurbsPatch")
            .field("surf", &self.surf)
            .field("closed_u", &self.closed_u)
            .field("closed_v", &self.closed_v)
            .field("near", &self.near)
            .finish()
    }
}

impl NurbsPatch {
    /// Where its surface lies in memory: patches of one address are of one surface.
    pub(crate) fn address(&self) -> usize {
        Arc::as_ptr(&self.surf) as usize
    }

    /// The underlying NURBS surface.
    pub fn inner(&self) -> &NurbsSurface {
        &self.surf
    }

    pub fn new(surf: Arc<NurbsSurface>) -> Self {
        let ((u0, u1), (v0, v1)) = (surf.domain_u(), surf.domain_v());
        let scale = {
            let (a, b) = (surf.point_at(u0, v0), surf.point_at(u1, v1));
            (b - a).length().max(1.0)
        };
        // refitted (offset) surfaces close only to the fit accuracy
        let tol = 5e-5 * scale;
        let n = 9;
        let closed_u = (0..=n).all(|i| {
            let v = v0 + (v1 - v0) * i as f64 / n as f64;
            surf.point_at(u0, v).distance(surf.point_at(u1, v)) < tol
        });
        let closed_v = (0..=n).all(|i| {
            let u = u0 + (u1 - u0) * i as f64 / n as f64;
            surf.point_at(u, v0).distance(surf.point_at(u, v1)) < tol
        });
        // collapsed boundaries (all points equal) are poles, not closure; the whole boundary
        // must collapse (on a torus the corners meet although no side is a pole)
        let collapsed = |p: &dyn Fn(f64) -> Vec3| {
            let a = p(0.0);
            (1..=n).all(|i| p(i as f64 / n as f64).distance(a) < tol)
        };
        let closed_u = closed_u && !collapsed(&|t| surf.point_at(u0, v0 + (v1 - v0) * t));
        let closed_v = closed_v && !collapsed(&|t| surf.point_at(u0 + (u1 - u0) * t, v0));
        let (mut lo, mut hi) = (
            Vec3::new(f64::MAX, f64::MAX, f64::MAX),
            Vec3::new(f64::MIN, f64::MIN, f64::MIN),
        );
        for c in surf.control_points() {
            let q = c.project();
            lo = Vec3::new(lo.x.min(q.x), lo.y.min(q.y), lo.z.min(q.z));
            hi = Vec3::new(hi.x.max(q.x), hi.y.max(q.y), hi.z.max(q.z));
        }
        let near = 1e-6 * (hi - lo).length().max(1e-9);
        Self {
            surf,
            closed_u,
            closed_v,
            near,
            hull: (lo, hi),
            boxes: Default::default(),
            grid: Default::default(),
            points: Default::default(),
            form: Default::default(),
        }
    }

    /// A box all of the surface lies in.
    pub fn hull(&self) -> (Vec3, Vec3) {
        self.hull
    }

    pub fn closed(&self) -> (bool, bool) {
        (self.closed_u, self.closed_v)
    }

    /// Which of its sides are drawn together in a point: the first and last `u`, the first and
    /// last `v`.
    fn points(&self) -> &[bool; 4] {
        self.points.get_or_init(|| {
            let ((u0, u1), (v0, v1)) = (self.surf.domain_u(), self.surf.domain_v());
            let tiny = 1e-9 * (self.hull.1 - self.hull.0).length();
            let one = |at: &dyn Fn(f64) -> Vec3| {
                let a = at(0.0);
                (1..=5).all(|k| (at(f64::from(k) / 5.0) - a).length() < tiny)
            };
            [
                one(&|x| self.surf.point_at(u0, v0 + (v1 - v0) * x)),
                one(&|x| self.surf.point_at(u1, v0 + (v1 - v0) * x)),
                one(&|x| self.surf.point_at(u0 + (u1 - u0) * x, v0)),
                one(&|x| self.surf.point_at(u0 + (u1 - u0) * x, v1)),
            ]
        })
    }

    /// The parameters of the same point on a side drawn together in one, on the line that leaves
    /// it most nearly towards `p`; `None` where `(u, v)` lies on no such side.
    fn turned_to(&self, p: Vec3, (u, v): (f64, f64)) -> Option<(f64, f64)> {
        const LINES: usize = 32;
        let ((u0, u1), (v0, v1)) = (self.surf.domain_u(), self.surf.domain_v());
        let beside = |x: f64, end: f64, span: f64| (x - end).abs() < 1e-12 * span;
        let on = [
            beside(u, u0, u1 - u0),
            beside(u, u1, u1 - u0),
            beside(v, v0, v1 - v0),
            beside(v, v1, v1 - v0),
        ];
        let side = (0..4).find(|k| on[*k] && self.points()[*k])?;
        let way = if side % 2 == 0 { 1.0 } else { -1.0 };
        let line = |k: usize| {
            let x = k as f64 / LINES as f64;
            let at = match side < 2 {
                true => (u, v0 + (v1 - v0) * x),
                false => (u0 + (u1 - u0) * x, v),
            };
            let d = self.surf.partials(at.0, at.1, 1);
            let out = if side < 2 { d[1][0] } else { d[0][1] } * way;
            let towards = (p - d[0][0]).dot(out) / out.length().max(1e-300);
            (towards, at)
        };
        let best = (0..=LINES).map(line).max_by(|a, b| a.0.total_cmp(&b.0))?;
        Some(best.1)
    }

    /// The parameters (the first and last `u`, the first and last `v`) with `margin` of the
    /// domain more on every open side. None is past a side drawn together in a point: what the
    /// polynomials go on to there lies across it, turned over.
    fn over(&self, margin: f64) -> [f64; 4] {
        let ((u0, u1), (v0, v1)) = (self.surf.domain_u(), self.surf.domain_v());
        if margin <= 0.0 {
            return [u0, u1, v0, v1];
        }
        let points = self.points();
        let more = |k: usize, closed: bool, span: f64| match closed || points[k] {
            true => 0.0,
            false => margin * span,
        };
        [
            u0 - more(0, self.closed_u, u1 - u0),
            u1 + more(1, self.closed_u, u1 - u0),
            v0 - more(2, self.closed_v, v1 - v0),
            v1 + more(3, self.closed_v, v1 - v0),
        ]
    }

    pub fn wrap(&self, u: f64, v: f64) -> (f64, f64) {
        let wrap1 = |x: f64, (lo, hi): (f64, f64), closed: bool| {
            if closed && (x < lo || x > hi) {
                lo + (x - lo).rem_euclid(hi - lo)
            } else {
                x
            }
        };
        (
            wrap1(u, self.surf.domain_u(), self.closed_u),
            wrap1(v, self.surf.domain_v(), self.closed_v),
        )
    }
}

impl std::ops::Deref for NurbsPatch {
    type Target = NurbsSurface;
    fn deref(&self) -> &NurbsSurface {
        &self.surf
    }
}

/// A surface given by triangles, for a face whose shape no exact surface carries (the strip
/// that closes a cavity where it would be thinner than the grid it was found on). The face's
/// border runs along the triangles' outer edges and its tessellation is the triangles
/// themselves. Parameters: `u` = twice the triangle's index plus the weight of its second
/// corner, `v` = the weight of its third (point and inverse agree; the parameters jump between
/// triangles).
#[derive(Debug)]
pub struct MeshSurface {
    pub points: Vec<Vec3>,
    /// Corner indices, turning counterclockwise seen from the side the normal points to.
    pub tris: Vec<[u32; 3]>,
}

impl MeshSurface {
    fn corners(&self, k: usize) -> [Vec3; 3] {
        self.tris[k].map(|i| self.points[i as usize])
    }

    fn triangle(&self, u: f64) -> usize {
        ((u * 0.5).floor().max(0.0) as usize).min(self.tris.len().saturating_sub(1))
    }

    pub fn point(&self, u: f64, v: f64) -> Vec3 {
        let k = self.triangle(u);
        let b1 = (u - 2.0 * k as f64).clamp(0.0, 1.0);
        let b2 = v.clamp(0.0, 1.0 - b1);
        let [a, b, c] = self.corners(k);
        a + (b - a) * b1 + (c - a) * b2
    }

    pub fn normal(&self, u: f64) -> Vec3 {
        let [a, b, c] = self.corners(self.triangle(u));
        unit((b - a).cross(c - a))
    }

    /// Parameters of the point of the triangles nearest to `p`.
    pub fn inverse(&self, p: Vec3) -> (f64, f64) {
        let mut best = (f64::MAX, 0.0, 0.0);
        for k in 0..self.tris.len() {
            let [a, b, c] = self.corners(k);
            let (b1, b2) = closest_weights(a, b, c, p);
            let q = a + (b - a) * b1 + (c - a) * b2;
            let d = (q - p).length();
            if d < best.0 {
                best = (d, 2.0 * k as f64 + b1, b2);
            }
        }
        (best.1, best.2)
    }
}

/// Weights of corners `b` and `c` of the point of triangle `abc` closest to `p`.
fn closest_weights(a: Vec3, b: Vec3, c: Vec3, p: Vec3) -> (f64, f64) {
    let (ab, ac, ap) = (b - a, c - a, p - a);
    let (d1, d2) = (ab.dot(ap), ac.dot(ap));
    if d1 <= 0.0 && d2 <= 0.0 {
        return (0.0, 0.0);
    }
    let bp = p - b;
    let (d3, d4) = (ab.dot(bp), ac.dot(bp));
    if d3 >= 0.0 && d4 <= d3 {
        return (1.0, 0.0);
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        return (d1 / (d1 - d3), 0.0);
    }
    let cp = p - c;
    let (d5, d6) = (ab.dot(cp), ac.dot(cp));
    if d6 >= 0.0 && d5 <= d6 {
        return (0.0, 1.0);
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        return (0.0, d2 / (d2 - d6));
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return (1.0 - w, w);
    }
    let den = 1.0 / (va + vb + vc);
    (vb * den, vc * den)
}

#[derive(Clone, Debug)]
pub enum Surface {
    Plane(Frame),
    Cylinder {
        frame: Frame,
        radius: f64,
    },
    Cone {
        frame: Frame,
        radius: f64,
        semi_angle: f64,
    },
    Sphere {
        frame: Frame,
        radius: f64,
    },
    Torus {
        frame: Frame,
        major: f64,
        minor: f64,
    },
    Nurbs(NurbsPatch),
    /// Triangles standing in where no exact surface fits (see [`MeshSurface`]).
    Mesh(Arc<MeshSurface>),
    /// `P(u, v) = rotate(C(v), axis, u)` — `u` is the rotation angle, `v` the curve parameter.
    Revolution {
        curve: Arc<Curve>,
        origin: Vec3,
        axis: Vec3,
    },
    /// `P(u, v) = rotate(C(v), axis, u) + axis · pitch · u / 2π` — a screw motion of the curve:
    /// `u` is the rotation angle (not periodic), `pitch` the advance along `axis` per turn.
    Screw {
        curve: Arc<Curve>,
        origin: Vec3,
        axis: Vec3,
        pitch: f64,
    },
    /// `P(u, v) = C(u) + v·dir` with unit `dir`.
    Extrusion {
        curve: Arc<Curve>,
        dir: Vec3,
    },
    /// The parallel surface of `base` at signed distance `d` along its unit normal:
    /// `P(u, v) = B(u, v) + d·N(u, v)` (exact, same parameters as `base`).
    Offset {
        base: Arc<Surface>,
        d: f64,
    },
}

/// The height over `o` along the unit `axis` of a curve that lies in one plane square to it.
fn level_of(curve: &Curve, o: Vec3, axis: Vec3) -> Option<f64> {
    let high = |p: Vec3| (p - o).dot(axis);
    match curve {
        Curve::Circle { frame, .. } | Curve::Ellipse { frame, .. } => {
            (frame.z.cross(axis).length() < 1e-12).then(|| high(frame.o))
        }
        Curve::Line { o, dir } => (dir.dot(axis).abs() < 1e-12 * dir.length()).then(|| high(*o)),
        Curve::Nurbs(c) => {
            let mut all = c
                .control_points()
                .iter()
                .map(|p| high(Vec3::new(p.x, p.y, p.z) * (1.0 / p.w)));
            let first = all.next()?;
            all.all(|h| (h - first).abs() < 1e-11 * (1.0 + first.abs()))
                .then_some(first)
        }
        _ => None,
    }
}

/// The cosine and the sine over `[a, b]` (radians) as one quintic B-spline `(cos, sin, u)`, off by
/// less than 2e-9.
fn turning(a: f64, b: f64) -> Option<nurbix_nurbs::NurbsCurve> {
    let n = (((b - a).abs() / 0.15).ceil() as usize).max(8);
    let us: Vec<f64> = (0..=n).map(|k| k as f64 / n as f64).collect();
    let points = us.iter().map(|u| {
        let t = a + (b - a) * u;
        Vec3::new(t.cos(), t.sin(), t)
    });
    nurbix_nurbs::fit::interpolate_curve_at(&points.collect::<Vec<_>>(), &us, 5).ok()
}

/// The way of `p` on a screw about the axis through `o` along the unit `axis`, `pitch` its
/// advance in a turn, over the angle `turn`: a quintic B-spline.
pub fn screw_curve(
    p: Vec3,
    o: Vec3,
    axis: Vec3,
    pitch: f64,
    turn: f64,
) -> Option<nurbix_nurbs::NurbsCurve> {
    let c = turning(0.0, turn)?;
    let along = axis * (p - o).dot(axis);
    let x = p - o - along;
    let y = axis.cross(x);
    let mut all: Vec<Vec3> = (c.control_points().iter())
        .map(|q| o + along + x * q.x + y * q.y + axis * (pitch * q.z / TAU))
        .collect();
    all[0] = p;
    nurbix_nurbs::NurbsCurve::new_bspline(c.degree(), c.knots().to_vec(), &all).ok()
}

impl Surface {
    pub fn nurbs(s: NurbsSurface) -> Surface {
        Surface::Nurbs(NurbsPatch::new(Arc::new(s)))
    }

    /// A screw surface over the turn `u` and the stretch `v` of its curve as a B-spline: every
    /// control point of the curve goes round with the angle's own spline, so that it is off by
    /// less than 1e-8 of the distance from the axis.
    pub fn screw_nurbs(&self, u: [f64; 2], v: [f64; 2]) -> Option<NurbsSurface> {
        let Surface::Screw {
            curve,
            origin,
            axis,
            pitch,
        } = self
        else {
            return None;
        };
        let c = curve.nurbs_between(v[0], v[1])?;
        let t = turning(u[0], u[1])?;
        let mut net = Vec::new();
        for q in t.control_points() {
            for h in c.control_points() {
                let p = Vec3::new(h.x, h.y, h.z) * (1.0 / h.w) - *origin;
                let along = *axis * p.dot(*axis);
                let x = p - along;
                let p =
                    *origin + along + x * q.x + axis.cross(x) * q.y + *axis * (pitch * q.z / TAU);
                net.push(nurbix_nurbs::Vec4::new(
                    p.x * h.w,
                    p.y * h.w,
                    p.z * h.w,
                    h.w,
                ));
            }
        }
        let size = (t.control_points().len(), c.control_points().len());
        let knots = (t.knots().to_vec(), c.knots().to_vec());
        NurbsSurface::from_homogeneous((t.degree(), c.degree()), knots, size, net).ok()
    }

    /// The surface over a wider stretch of its parameters, about `d` more in space on every
    /// side where it ends (no more than a fifth of it): a B-spline goes on there as its
    /// outermost polynomials do, and no farther than until they have turned by 60 degrees (one of
    /// high degree soon curls up out there, back over the surface itself). `None` where it has no
    /// such side (an elementary surface goes on by itself, a closed one comes round).
    pub fn run_on(&self, d: f64) -> Option<Surface> {
        self.run_on_within(d, 0.2)
    }

    /// [`Surface::run_on`], by no more than the share `most` of the surface.
    pub fn run_on_within(&self, d: f64, most: f64) -> Option<Surface> {
        // the part of the way up to where a direction seen at the border has turned too far, or
        // the parameters run much slower or faster than there
        let steady = |at: &dyn Fn(f64) -> Vec<Vec3>| -> f64 {
            let border = at(0.0);
            let holds = |x: f64| {
                at(x).iter().zip(&border).all(|(a, b)| {
                    let (la, lb) = (a.length(), b.length());
                    lb <= 0.0 || a.dot(*b) > 0.5 * la * lb && la > 0.2 * lb && la < 5.0 * lb
                })
            };
            let steps = 12;
            let held = (1..=steps).take_while(|&i| holds(i as f64 / steps as f64));
            held.count() as f64 / steps as f64
        };
        let along = |c: &Arc<Curve>| -> Option<Arc<Curve>> {
            let Curve::Nurbs(n) = &**c else {
                return None;
            };
            if closed_span(c).is_some() {
                return None;
            }
            let (a, b) = n.domain();
            let by = |t: f64| (d / c.tangent(t).length().max(1e-300)).min(most * (b - a));
            let far = [by(a), by(b)];
            let long = nurbix_nurbs::ops::run_on_curve(n, far)?;
            let on = [(a, -far[0]), (b, far[1])]
                .map(|(t, way)| way.abs() * steady(&|x| vec![long.derivs_at(t + way * x, 1)[1]]));
            if on == [0.0; 2] {
                return None;
            }
            let long = if on == far {
                long
            } else {
                nurbix_nurbs::ops::run_on_curve(n, on)?
            };
            Some(Arc::new(Curve::Nurbs(Arc::new(long))))
        };
        match self {
            Surface::Nurbs(n) => {
                let ((u0, u1), (v0, v1)) = (n.domain_u(), n.domain_v());
                let (cu, cv) = n.closed();
                // (none past a side drawn together in a point)
                let by = |at: &dyn Fn(f64) -> [Vec3; 2], span: f64| -> f64 {
                    let ends = [0.0, 0.25, 0.5, 0.75, 1.0].map(at);
                    let wide: f64 = ends.windows(2).map(|w| (w[1][0] - w[0][0]).length()).sum();
                    let slow = ends.iter().map(|e| e[1].length()).fold(f64::MAX, f64::min);
                    if wide < 1e-9 * d || slow <= 0.0 {
                        return 0.0;
                    }
                    (d / slow).min(most * span)
                };
                let along_u = |u: f64| {
                    let at = |x: f64| {
                        let p = n.partials(u, v0 + (v1 - v0) * x, 1);
                        [p[0][0], p[1][0]]
                    };
                    by(&at, u1 - u0)
                };
                let along_v = |v: f64| {
                    let at = |x: f64| {
                        let p = n.partials(u0 + (u1 - u0) * x, v, 1);
                        [p[0][0], p[0][1]]
                    };
                    by(&at, v1 - v0)
                };
                let by_u = if cu {
                    [0.0; 2]
                } else {
                    [along_u(u0), along_u(u1)]
                };
                let by_v = if cv {
                    [0.0; 2]
                } else {
                    [along_v(v0), along_v(v1)]
                };
                if by_u == [0.0; 2] && by_v == [0.0; 2] {
                    return None;
                }
                let wide = nurbix_nurbs::ops::run_on_surface(n, by_u, by_v)?;
                // (seen across each side: the way out and the normal)
                let kept = |by: [f64; 2], along_u: bool| -> [f64; 2] {
                    let ends = if along_u { [u0, u1] } else { [v0, v1] };
                    [(ends[0], -by[0]), (ends[1], by[1])].map(|(t, way)| {
                        if way == 0.0 {
                            return 0.0;
                        }
                        let seen = |x: f64| -> Vec<Vec3> {
                            let across = [0.0, 0.25, 0.5, 0.75, 1.0];
                            let at = across.map(|y| {
                                let t = t + way * x;
                                let (u, v) = if along_u {
                                    (t, v0 + (v1 - v0) * y)
                                } else {
                                    (u0 + (u1 - u0) * y, t)
                                };
                                let p = wide.partials(u, v, 1);
                                [
                                    if along_u { p[1][0] } else { p[0][1] },
                                    p[1][0].cross(p[0][1]),
                                ]
                            });
                            at.concat()
                        };
                        way.abs() * steady(&seen)
                    })
                };
                let (on_u, on_v) = (kept(by_u, true), kept(by_v, false));
                if on_u == [0.0; 2] && on_v == [0.0; 2] {
                    return None;
                }
                if (on_u, on_v) == (by_u, by_v) {
                    return Some(Surface::nurbs(wide));
                }
                nurbix_nurbs::ops::run_on_surface(n, on_u, on_v).map(Surface::nurbs)
            }
            Surface::Extrusion { curve, dir } => Some(Surface::Extrusion {
                curve: along(curve)?,
                dir: *dir,
            }),
            Surface::Revolution {
                curve,
                origin,
                axis,
            } => Some(Surface::Revolution {
                curve: along(curve)?,
                origin: *origin,
                axis: *axis,
            }),
            Surface::Offset { base, d: off } => Some(Surface::Offset {
                base: Arc::new(base.run_on_within(d, most)?),
                d: *off,
            }),
            _ => None,
        }
    }

    pub fn period_u(&self) -> Option<f64> {
        match self {
            Surface::Plane(_) | Surface::Screw { .. } => None,
            Surface::Offset { base, .. } => base.period_u(),
            Surface::Nurbs(n) => {
                let (a, b) = n.domain_u();
                n.closed().0.then_some(b - a)
            }
            Surface::Extrusion { curve, .. } => curve.period().or(closed_span(curve).map(|s| s.1)),
            Surface::Mesh(_) => None,
            _ => Some(TAU),
        }
    }

    pub fn period_v(&self) -> Option<f64> {
        match self {
            Surface::Torus { .. } => Some(TAU),
            Surface::Offset { base, .. } => base.period_v(),
            Surface::Nurbs(n) => {
                let (a, b) = n.domain_v();
                n.closed().1.then_some(b - a)
            }
            Surface::Revolution { curve, .. } | Surface::Screw { curve, .. } => curve.period(),
            _ => None,
        }
    }

    pub fn point(&self, u: f64, v: f64) -> Vec3 {
        let (c, s) = (u.cos(), u.sin());
        match self {
            Surface::Plane(f) => f.at(u, v, 0.0),
            Surface::Cylinder { frame, radius } => frame.at(radius * c, radius * s, v),
            Surface::Cone {
                frame,
                radius,
                semi_angle,
            } => {
                let rho = radius + v * semi_angle.tan();
                frame.at(rho * c, rho * s, v)
            }
            Surface::Sphere { frame, radius } => {
                frame.at(radius * v.cos() * c, radius * v.cos() * s, radius * v.sin())
            }
            Surface::Torus {
                frame,
                major,
                minor,
            } => {
                let rho = major + minor * v.cos();
                frame.at(rho * c, rho * s, minor * v.sin())
            }
            Surface::Nurbs(n) => {
                let (u, v) = n.wrap(u, v);
                n.point_at(u, v)
            }
            Surface::Revolution {
                curve,
                origin,
                axis,
            } => rotate_about(curve.point(v), *origin, *axis, u),
            Surface::Screw {
                curve,
                origin,
                axis,
                pitch,
            } => rotate_about(curve.point(v), *origin, *axis, u) + *axis * (pitch * u / TAU),
            Surface::Extrusion { curve, dir } => curve.point(wrap_along(curve, u)) + *dir * v,
            Surface::Offset { base, d } => base.point(u, v) + base.normal(u, v) * *d,
            Surface::Mesh(m) => m.point(u, v),
        }
    }

    /// Unit surface normal `Su × Sv` (limit value at poles / apex).
    pub fn normal(&self, u: f64, v: f64) -> Vec3 {
        let (c, s) = (u.cos(), u.sin());
        let radial = |f: &Frame| f.x * c + f.y * s;
        match self {
            Surface::Plane(f) => f.z,
            Surface::Cylinder { frame, .. } => radial(frame),
            Surface::Cone {
                frame,
                radius,
                semi_angle,
            } => {
                let n = unit(radial(frame) - frame.z * semi_angle.tan());
                // past the apex the radius is negative and Su × Sv turns round
                if past_axis(radius + v * semi_angle.tan(), radius.abs() + v.abs()) {
                    -n
                } else {
                    n
                }
            }
            Surface::Sphere { frame, .. } => radial(frame) * v.cos() + frame.z * v.sin(),
            Surface::Torus {
                frame,
                major,
                minor,
            } => {
                let n = radial(frame) * v.cos() + frame.z * v.sin();
                // the part of a spindle torus across the axis faces the other way
                if past_axis(major + minor * v.cos(), major + minor) {
                    -n
                } else {
                    n
                }
            }
            Surface::Revolution {
                curve,
                origin,
                axis,
            } => {
                let c = curve.point(v);
                let radial = c - *origin - *axis * (c - *origin).dot(*axis);
                let su = axis.cross(rotate_dir(radial, *axis, u));
                let sv = rotate_dir(curve.tangent(v), *axis, u);
                unit(su.cross(sv))
            }
            Surface::Screw {
                curve,
                origin,
                axis,
                pitch,
            } => {
                let c = curve.point(v);
                let radial = c - *origin - *axis * (c - *origin).dot(*axis);
                let su = axis.cross(rotate_dir(radial, *axis, u)) + *axis * (pitch / TAU);
                let sv = rotate_dir(curve.tangent(v), *axis, u);
                unit(su.cross(sv))
            }
            Surface::Extrusion { curve, dir } => {
                unit(curve.tangent(wrap_along(curve, u)).cross(*dir))
            }
            Surface::Offset { base, .. } => base.normal(u, v),
            Surface::Mesh(m) => m.normal(u),
            Surface::Nurbs(n) => n
                .normal_at(n.wrap(u, v).0, n.wrap(u, v).1)
                .unwrap_or_else(|| {
                    let ((u0, u1), (v0, v1)) = (n.domain_u(), n.domain_v());
                    let (eu, ev) = ((u1 - u0) * 1e-4, (v1 - v0) * 1e-4);
                    let nu = if u - u0 < u1 - u { u + eu } else { u - eu };
                    let nv = if v - v0 < v1 - v { v + ev } else { v - ev };
                    n.normal_at(nu, nv).unwrap_or(Vec3::new(0.0, 0.0, 1.0))
                }),
        }
    }

    /// The point and its derivatives up to second order at `(u, v)`:
    /// `[P, Su, Sv, Suu, Suv, Svv]` (exact for analytic and B-spline surfaces, central
    /// differences for offsets and triangles).
    pub fn derivs2(&self, u: f64, v: f64) -> [Vec3; 6] {
        let (c, s) = (u.cos(), u.sin());
        let z = Vec3::ZERO;
        match self {
            Surface::Plane(f) => [f.at(u, v, 0.0), f.x, f.y, z, z, z],
            Surface::Cylinder { frame, radius } => {
                let (rad, tan) = (frame.x * c + frame.y * s, frame.y * c - frame.x * s);
                [
                    self.point(u, v),
                    tan * *radius,
                    frame.z,
                    rad * -*radius,
                    z,
                    z,
                ]
            }
            Surface::Cone {
                frame,
                radius,
                semi_angle,
            } => {
                let (rad, tan) = (frame.x * c + frame.y * s, frame.y * c - frame.x * s);
                let k = semi_angle.tan();
                let rho = radius + v * k;
                [
                    self.point(u, v),
                    tan * rho,
                    rad * k + frame.z,
                    rad * -rho,
                    tan * k,
                    z,
                ]
            }
            Surface::Sphere { frame, radius } => {
                let (rad, tan) = (frame.x * c + frame.y * s, frame.y * c - frame.x * s);
                let (cv, sv) = (v.cos(), v.sin());
                let r = *radius;
                [
                    self.point(u, v),
                    tan * (r * cv),
                    (rad * -sv + frame.z * cv) * r,
                    rad * (-r * cv),
                    tan * (-r * sv),
                    (rad * cv + frame.z * sv) * -r,
                ]
            }
            Surface::Torus {
                frame,
                major,
                minor,
            } => {
                let (rad, tan) = (frame.x * c + frame.y * s, frame.y * c - frame.x * s);
                let (cv, sv) = (v.cos(), v.sin());
                let rho = major + minor * cv;
                [
                    self.point(u, v),
                    tan * rho,
                    (rad * -sv + frame.z * cv) * *minor,
                    rad * -rho,
                    tan * (-minor * sv),
                    (rad * cv + frame.z * sv) * -*minor,
                ]
            }
            Surface::Nurbs(n) => {
                let (u, v) = n.wrap(u, v);
                let d = n.partials(u, v, 2);
                [d[0][0], d[1][0], d[0][1], d[2][0], d[1][1], d[0][2]]
            }
            Surface::Revolution {
                curve,
                origin,
                axis,
            } => {
                let p = self.point(u, v);
                let su = axis.cross(p - *origin);
                let sv = rotate_dir(curve.tangent(v), *axis, u);
                let svv = rotate_dir(curve.second_derivative(v), *axis, u);
                [p, su, sv, axis.cross(su), axis.cross(sv), svv]
            }
            Surface::Screw {
                curve,
                origin,
                axis,
                pitch,
            } => {
                let p = self.point(u, v);
                let turned = p - *axis * (pitch * u / TAU);
                let r = axis.cross(turned - *origin);
                let sv = rotate_dir(curve.tangent(v), *axis, u);
                let svv = rotate_dir(curve.second_derivative(v), *axis, u);
                [
                    p,
                    r + *axis * (pitch / TAU),
                    sv,
                    axis.cross(r),
                    axis.cross(sv),
                    svv,
                ]
            }
            Surface::Extrusion { curve, dir } => [
                self.point(u, v),
                curve.tangent(wrap_along(curve, u)),
                *dir,
                curve.second_derivative(wrap_along(curve, u)),
                z,
                z,
            ],
            Surface::Offset { .. } | Surface::Mesh(_) => {
                // central differences, with a step a small fraction of the local scale
                let h = 1e-4;
                let p = |a: f64, b: f64| self.point(a, b);
                let p0 = p(u, v);
                let (pu1, pu0) = (p(u + h, v), p(u - h, v));
                let (pv1, pv0) = (p(u, v + h), p(u, v - h));
                let inv = 1.0 / (2.0 * h);
                [
                    p0,
                    (pu1 - pu0) * inv,
                    (pv1 - pv0) * inv,
                    (pu1 + pu0 - p0 * 2.0) * (1.0 / (h * h)),
                    (p(u + h, v + h) - p(u + h, v - h) - p(u - h, v + h) + p(u - h, v - h))
                        * (1.0 / (4.0 * h * h)),
                    (pv1 + pv0 - p0 * 2.0) * (1.0 / (h * h)),
                ]
            }
        }
    }

    /// The place `(u, v)`, or where it is on a side of a B-spline patch that is drawn together to
    /// a point one a hair inside: at the point itself the derivatives tell nothing.
    fn off_pole(&self, u: f64, v: f64) -> (f64, f64) {
        let Surface::Nurbs(n) = self else {
            return (u, v);
        };
        let [_, su, sv, ..] = self.derivs2(u, v);
        let ((a, b), (c, d)) = (n.domain_u(), n.domain_v());
        let (su, sv) = (su.length() * (b - a), sv.length() * (d - c));
        let inside = |x: f64, lo: f64, hi: f64| {
            let e = (hi - lo) * 1e-4;
            x.clamp(lo + e, hi - e)
        };
        if su < 1e-6 * sv {
            (u, inside(v, c, d))
        } else if sv < 1e-6 * su {
            (inside(u, a, b), v)
        } else {
            (u, v)
        }
    }

    /// Normal curvature in the tangent direction `d` (projected onto the tangent plane),
    /// signed against [`Surface::normal`]: positive where the surface bends towards the normal.
    pub fn normal_curvature(&self, u: f64, v: f64, d: Vec3) -> f64 {
        let (u, v) = self.off_pole(u, v);
        let [_, su, sv, suu, suv, svv] = self.derivs2(u, v);
        let n = self.normal(u, v);
        let d = d - n * d.dot(n);
        let (e, f, g) = (su.dot(su), su.dot(sv), sv.dot(sv));
        let det = e * g - f * f;
        if det.abs() < 1e-300 || d.length() < 1e-300 {
            return 0.0;
        }
        // d = a Su + b Sv
        let (du, dv) = (d.dot(su), d.dot(sv));
        let a = (g * du - f * dv) / det;
        let b = (e * dv - f * du) / det;
        let second = a * a * n.dot(suu) + 2.0 * a * b * n.dot(suv) + b * b * n.dot(svv);
        let first = a * a * e + 2.0 * a * b * f + b * b * g;
        if first <= 0.0 {
            0.0
        } else {
            second / first
        }
    }

    /// The third derivative at 0 of `t → S(u + a t, v + b t)`: exact for B-spline, swept and
    /// turned surfaces, by differences of the second derivatives for the others.
    fn third_along(&self, u: f64, v: f64, a: f64, b: f64) -> Vec3 {
        // of c(v + b t) turned about `axis` by a t, its point `r` from the axis' origin
        let turned = |curve: &Curve, axis: Vec3, r: Vec3| {
            let turn = |d: Vec3| rotate_dir(d, axis, u);
            let w = |d: Vec3| axis.cross(d);
            w(w(w(r))) * (a * a * a)
                + w(w(turn(curve.tangent(v)))) * (3.0 * a * a * b)
                + w(turn(curve.second_derivative(v))) * (3.0 * a * b * b)
                + turn(curve.third_derivative(v)) * (b * b * b)
        };
        match self {
            Surface::Plane(_) => Vec3::ZERO,
            Surface::Nurbs(n) => {
                let (u, v) = n.wrap(u, v);
                let d = n.derivs_at(u, v, 3);
                d[3][0] * (a * a * a)
                    + d[2][1] * (3.0 * a * a * b)
                    + d[1][2] * (3.0 * a * b * b)
                    + d[0][3] * (b * b * b)
            }
            Surface::Extrusion { curve, .. } => {
                curve.third_derivative(wrap_along(curve, u)) * (a * a * a)
            }
            Surface::Revolution {
                curve,
                origin,
                axis,
            } => turned(curve, *axis, self.point(u, v) - *origin),
            Surface::Screw {
                curve,
                origin,
                axis,
                ..
            } => turned(curve, *axis, self.point(u, v) - *origin),
            _ => {
                let second = |t: f64| {
                    let [.., suu, suv, svv] = self.derivs2(u + a * t, v + b * t);
                    suu * (a * a) + suv * (2.0 * a * b) + svv * (b * b)
                };
                let h = 1e-2 / a.abs().max(b.abs()).max(1e-300);
                let slope = |h: f64| (second(h) - second(-h)) * (0.5 / h);
                (slope(0.5 * h) * 4.0 - slope(h)) * (1.0 / 3.0)
            }
        }
    }

    /// How the normal section in the tangent direction `d` goes on bending at `(u, v)`: the
    /// normal part of the third derivative of a curve on the surface that leaves with the
    /// derivative `d` and the second derivative `d2` (its tangential part), signed against
    /// [`Surface::normal`]. For a `d` of length 1 and `d2` zero, the change of the normal
    /// curvature along `d` per unit length.
    pub fn normal_third(&self, u: f64, v: f64, d: Vec3, d2: Vec3) -> f64 {
        let [_, su, sv, suu, suv, svv] = self.derivs2(u, v);
        let n = self.normal(u, v);
        let (e, f, g) = (su.dot(su), su.dot(sv), sv.dot(sv));
        let det = e * g - f * f;
        if det.abs() < 1e-300 {
            return 0.0;
        }
        let (du, dv) = (d.dot(su), d.dot(sv));
        let (a, b) = ((g * du - f * dv) / det, (e * dv - f * du) / det);
        // the curve S(u + a t, v + b t) has a second derivative of its own in the plane
        let own = suu * (a * a) + suv * (2.0 * a * b) + svv * (b * b);
        n.dot(self.third_along(u, v, a, b)) + 3.0 * self.bend((u, v), d, d2 - own)
    }

    /// The second fundamental form at `(u, v)` for the tangent parts of `x` and `y`, signed
    /// against [`Surface::normal`]: the normal curvature for one and the same unit vector.
    pub fn bend(&self, (u, v): (f64, f64), x: Vec3, y: Vec3) -> f64 {
        let [_, su, sv, suu, suv, svv] = self.derivs2(u, v);
        let n = self.normal(u, v);
        let (e, f, g) = (su.dot(su), su.dot(sv), sv.dot(sv));
        let det = e * g - f * f;
        if det.abs() < 1e-300 {
            return 0.0;
        }
        let flat = |d: Vec3| {
            let (du, dv) = (d.dot(su), d.dot(sv));
            ((g * du - f * dv) / det, (e * dv - f * du) / det)
        };
        let ((a, b), (c, d)) = (flat(x), flat(y));
        a * c * n.dot(suu) + (a * d + b * c) * n.dot(suv) + b * d * n.dot(svv)
    }

    /// [`Surface::inverse`] on the surface extended a little beyond its parameter domain
    /// (B-spline patches continue their end spans); offset faces reach past the face they come
    /// from, and their parameters must keep following the surface there.
    pub fn inverse_extended(&self, p: Vec3, hint: Option<(f64, f64)>) -> (f64, f64) {
        self.inverse_extended_at(p, hint, 0.0)
    }

    /// [`Surface::inverse_extended`] for a point expected `dist` away from the surface (on an
    /// offset of it): from a hint, a local search that lands that far away is trusted.
    fn inverse_extended_at(&self, p: Vec3, hint: Option<(f64, f64)>, dist: f64) -> (f64, f64) {
        match self {
            Surface::Nurbs(n) => {
                let (mut u, mut v) = nurbs_surface_inverse_in(n, p, hint, 0.2, dist);
                if let Some((hu, hv)) = hint {
                    if let Some(pu) = self.period_u() {
                        u = unwrap_near(u, hu, pu);
                    }
                    if let Some(pv) = self.period_v() {
                        v = unwrap_near(v, hv, pv);
                    }
                }
                (u, v)
            }
            Surface::Offset { base, d } => base.inverse_extended_at(p, hint, d.abs()),
            // a B-spline generator continues its end spans too
            Surface::Extrusion { curve, dir } => match &**curve {
                Curve::Nurbs(_) => {
                    let u = ruling_near(curve, *dir, p, 0.2);
                    (u, (p - curve.point(u)).dot(*dir))
                }
                _ => self.inverse(p, hint),
            },
            _ => self.inverse(p, hint),
        }
    }

    /// [`Surface::inverse`] for a point next to the one `hint` was found for, both within
    /// `reach` of the surface: what a search from there comes to is taken where it is that near
    /// (an edge a hair beside a B-spline surface has it searched all over at every point
    /// otherwise).
    pub fn inverse_beside(&self, p: Vec3, hint: Option<(f64, f64)>, reach: f64) -> (f64, f64) {
        if let (Surface::Nurbs(n), Some(h)) = (self, hint) {
            let (mut u, mut v) = nurbs_surface_newton(n, p, h, 0.0);
            if (n.point_at(u, v) - p).length() <= reach {
                if let Some(per) = self.period_u() {
                    u = unwrap_near(u, h.0, per);
                }
                if let Some(per) = self.period_v() {
                    v = unwrap_near(v, h.1, per);
                }
                return (u, v);
            }
        }
        self.inverse(p, hint)
    }

    /// Parameters of the point on the surface closest to `p`.
    /// `hint` is the previous (u, v) along a boundary; periodic parameters are
    /// unwrapped to be continuous with it, and `u` at a pole keeps the hint's `u`.
    pub fn inverse(&self, p: Vec3, hint: Option<(f64, f64)>) -> (f64, f64) {
        let polar = |f: &Frame, rho_tiny: f64| {
            let l = f.local(p);
            if l.x.hypot(l.y) < rho_tiny {
                hint.map_or(0.0, |h| h.0)
            } else {
                l.y.atan2(l.x)
            }
        };
        let (mut u, mut v) = match self {
            Surface::Plane(f) => {
                let l = f.local(p);
                (l.x, l.y)
            }
            Surface::Cylinder { frame, .. } => (polar(frame, 1e-12), frame.local(p).z),
            Surface::Cone {
                frame,
                radius,
                semi_angle,
            } => {
                // in the half plane through the axis and `p` the double cone is two half lines
                // from the apex: the generator here, and the one half a turn round (past the
                // apex, where the radius turns negative) mirrored; the foot is on the nearer.
                // (The height alone, as before, is that only on the surface: off it a flat
                // cone's foot went far astray.)
                let l = frame.local(p);
                let (rho, z) = (l.x.hypot(l.y), l.z);
                let u = polar(frame, 1e-12);
                let (tan, cos2) = (semi_angle.tan(), semi_angle.cos().powi(2));
                let apex = -radius / tan;
                let past = |v: f64| past_axis(radius + v * tan, radius.abs() + v.abs());
                // on this generator, radius + v·tan; on the mirrored one, -(radius + v·tan)
                let near = ((rho - radius) * tan + z) * cos2;
                let far = (z - (rho + radius) * tan) * cos2;
                let off = |v: f64, sign: f64| (sign * (radius + v * tan) - rho).hypot(v - z);
                let near = if past(near) { apex } else { near };
                let far = if past(far) { far } else { apex };
                if past(far) && off(far, -1.0) < off(near, 1.0) {
                    (u + std::f64::consts::PI, far)
                } else {
                    (u, near)
                }
            }
            Surface::Sphere { frame, .. } => {
                let l = frame.local(p);
                (
                    polar(frame, 1e-9 * l.length().max(1.0)),
                    l.z.atan2(l.x.hypot(l.y)),
                )
            }
            Surface::Torus {
                frame,
                major,
                minor,
            } => {
                let l = frame.local(p);
                let rho = l.x.hypot(l.y);
                let ring = (polar(frame, 1e-12), l.z.atan2(rho - major));
                // a spindle torus (tube wider than its spine circle) also passes across the
                // axis: there a point lies on the tube about the spine point opposite it
                let across = (ring.0 + std::f64::consts::PI, l.z.atan2(-(rho + major)));
                let off = |q: (f64, f64)| (self.point(q.0, q.1) - p).length();
                if minor <= major {
                    ring
                } else {
                    let (a, b) = (off(ring), off(across));
                    let tie = (a - b).abs() <= 1e-9 * minor.max(1.0);
                    // where both fit (at the apexes) the one nearer the boundary so far wins
                    let near_hint = |q: (f64, f64)| {
                        hint.map_or(0.0, |(hu, hv)| {
                            let d = |x: f64, y: f64| {
                                ((x - y + TAU / 2.0).rem_euclid(TAU) - TAU / 2.0).abs()
                            };
                            d(q.0, hu) + d(q.1, hv)
                        })
                    };
                    if (tie && near_hint(across) < near_hint(ring)) || (!tie && b < a) {
                        across
                    } else {
                        ring
                    }
                }
            }
            Surface::Nurbs(n) => nurbs_surface_inverse(n, p, hint),
            Surface::Mesh(m) => return m.inverse(p),
            // the normal line of the base through `p` meets the offset at the same parameters
            Surface::Offset { base, d } => return base.inverse_extended_at(p, hint, d.abs()),
            Surface::Revolution {
                curve,
                origin,
                axis,
            } => {
                let radial = |q: Vec3| (q - *origin) - *axis * (q - *origin).dot(*axis);
                // alternate between "rotate p back onto the generating curve" and "project it
                // onto the curve" until both parameters settle (one pass is only exact when the
                // curve already passes close to p)
                let ep = radial(p);
                // start in the curve's own half plane: `p` turned back by its angle from the
                // curve's farthest point off the axis (projected as it is, a point far round a
                // ball lands on the pole, where the angle tells nothing)
                let turn_of = |e0: Vec3| axis.dot(e0.cross(ep)).atan2(e0.dot(ep));
                let curve = Projector::new(curve);
                let far = {
                    let pts: Vec<Vec3> = match &curve.seeds {
                        Some(seeds) => seeds.points.clone(),
                        None => [0.0, 0.25, 0.5, 0.75, 1.0, 2.0, 4.0]
                            .iter()
                            .map(|t| curve.point(*t))
                            .collect(),
                    };
                    pts.into_iter()
                        .map(radial)
                        .max_by(|a, b| a.length().total_cmp(&b.length()))
                        .unwrap_or(Vec3::ZERO)
                };
                let mut u = if far.length() > 1e-12 && ep.length() > 1e-12 {
                    turn_of(far)
                } else {
                    0.0
                };
                let mut v = curve.inverse(rotate_about(p, *origin, *axis, -u));
                for _ in 0..40 {
                    let e0 = radial(curve.point(v));
                    u = if e0.length() < 1e-12 || ep.length() < 1e-12 {
                        hint.map_or(0.0, |h| h.0)
                    } else {
                        axis.dot(e0.cross(ep)).atan2(e0.dot(ep))
                    };
                    let nv = curve.inverse(rotate_about(p, *origin, *axis, -u));
                    let done = (nv - v).abs() < 1e-14 * (1.0 + v.abs());
                    v = nv;
                    if done {
                        break;
                    }
                }
                (u, v)
            }
            Surface::Screw {
                curve,
                origin,
                axis,
                pitch,
            } => {
                // alternate between undoing the screw motion for the current `u` and projecting
                // onto the curve; `u` is unwrapped against the hint so multi-turn surfaces stay
                // continuous along a boundary
                // (a curve in one plane square to the axis, as a gear's outline: how high the point
                // is tells how far it was turned)
                if let Some(h) = level_of(curve, *origin, *axis).filter(|_| pitch.abs() > 1e-12) {
                    let up = (p - *origin).dot(*axis) - h;
                    let u = TAU * up / pitch;
                    let own = rotate_about(p - *axis * up, *origin, *axis, -u);
                    let v = curve.inverse(own);
                    return match (hint, curve.period()) {
                        (Some((_, hv)), Some(per)) => (u, v + ((hv - v) / per).round() * per),
                        _ => (u, v),
                    };
                }
                let radial = |q: Vec3| (q - *origin) - *axis * (q - *origin).dot(*axis);
                let ep = radial(p);
                let mut u = hint.map_or(0.0, |h| h.0);
                let home = match &**curve {
                    Curve::Circle { .. } | Curve::Ellipse { .. } => Some((0.0, TAU)),
                    Curve::Line { .. } => Some((0.0, 1.0)),
                    Curve::Nurbs(c) => Some(c.domain()),
                    Curve::Polyline(pts) => Some((0.0, (pts.len().max(2) - 1) as f64)),
                };
                let curve = Projector::new(curve);
                let mut v = match (hint, home) {
                    // with no hint, from the middle of the curve's own range (projecting `p`
                    // undone by no turn may land far along a sloping generator, across the
                    // axis, where the iteration settles on the wrong turn)
                    (None, Some((t0, t1))) => 0.5 * (t0 + t1),
                    _ => curve.inverse(rotate_about(
                        p - *axis * (pitch * u / TAU),
                        *origin,
                        *axis,
                        -u,
                    )),
                };
                for _ in 0..60 {
                    let e0 = radial(curve.point(v));
                    let base = if e0.length() < 1e-12 || ep.length() < 1e-12 {
                        u
                    } else {
                        axis.dot(e0.cross(ep)).atan2(e0.dot(ep))
                    };
                    // the infinite screw surface is multi-valued: take the turn closest to the
                    // previous boundary point (or the first turn without a hint)
                    let nu = match hint {
                        Some((hu, _)) => base + ((hu - base) / TAU).round() * TAU,
                        // the generating curve spans a known axial range over its own
                        // parameters (a whole turn of a closed one, a profile segment's 0 to
                        // 1, a spline's domain): pick the turn whose advance puts the point
                        // inside it
                        None if home.is_some() && pitch.abs() > 1e-12 => {
                            let (t0, t1) = home.unwrap_or((0.0, 1.0));
                            let (mut lo, mut hi) = (f64::MAX, f64::MIN);
                            for i in 0..=64 {
                                let t = t0 + (t1 - t0) * i as f64 / 64.0;
                                let h = (curve.point(t) - *origin).dot(*axis);
                                lo = lo.min(h);
                                hi = hi.max(h);
                            }
                            let h_p = (p - *origin).dot(*axis);
                            let k = ((h_p - 0.5 * (lo + hi)) / pitch - base / TAU).round();
                            base + k * TAU
                        }
                        None => base,
                    };
                    let back = rotate_about(p - *axis * (pitch * nu / TAU), *origin, *axis, -nu);
                    let nv = curve.inverse(back);
                    let done = (nv - v).abs() < 1e-14 * (1.0 + v.abs()) && (nu - u).abs() < 1e-13;
                    u = nu;
                    v = nv;
                    if done {
                        break;
                    }
                }
                (u, v)
            }
            Surface::Extrusion { curve, dir } => {
                // a planar generator (a circle or ellipse, perhaps swept at a slant): `p` slid
                // along the sweep into its plane, found there, and `v` what is left along it
                let plane = match &**curve {
                    Curve::Circle { frame, .. } | Curve::Ellipse { frame, .. } => Some(*frame),
                    _ => None,
                };
                let dd = dir.dot(*dir).max(1e-300);
                if let Some(f) = plane.filter(|f| unit(f.z).dot(unit(*dir)).abs() > 1e-6) {
                    let n = unit(f.z);
                    let q = p - *dir * ((p - f.o).dot(n) / dir.dot(n));
                    let u = curve.inverse(q);
                    (u, (p - curve.point(u)).dot(*dir) / dd)
                } else {
                    let u = ruling_near(curve, *dir, p, 0.0);
                    (u, (p - curve.point(u)).dot(*dir) / dd)
                }
            }
        };
        if let Some((hu, hv)) = hint {
            if let Some(pu) = self.period_u() {
                u = unwrap_near(u, hu, pu);
            }
            if let Some(pv) = self.period_v() {
                v = unwrap_near(v, hv, pv);
            }
        }
        (u, v)
    }
}

/// A B-spline curve that closes on itself (its ends meet): its domain's start and length. A
/// surface swept along it closes round it too (an extrusion of a closed profile).
fn closed_span(c: &Curve) -> Option<(f64, f64)> {
    let Curve::Nurbs(n) = c else {
        return None;
    };
    let (a, b) = n.domain();
    let (pa, pb) = (n.point_at(a), n.point_at(b));
    let size = n
        .control_points()
        .iter()
        .map(|q| (q.project() - pa).length())
        .fold(0.0, f64::max)
        .max(1e-12);
    ((pa - pb).length() < 1e-9 * size && b > a).then_some((a, b - a))
}

/// The parameter of `c` whose line along `dir` passes nearest to `p`: seen along that way, where
/// each of these lines is one point. A B-spline goes on past its ends by `margin` of its domain.
fn ruling_near(c: &Curve, dir: Vec3, p: Vec3, margin: f64) -> f64 {
    let dd = dir.dot(dir).max(1e-300);
    let flat = |q: Vec3| q - dir * (q.dot(dir) / dd);
    match c {
        Curve::Line { o, dir } => {
            let (o, dir) = (flat(*o), flat(*dir));
            Curve::Line { o, dir }.inverse(flat(p))
        }
        Curve::Polyline(pts) => {
            let seen = pts.iter().map(|q| flat(*q)).collect();
            Curve::Polyline(Arc::new(seen)).inverse(flat(p))
        }
        Curve::Nurbs(n) => {
            let ctrl = n.control_points().iter().map(|q| {
                let r = flat(Vec3::new(q.x, q.y, q.z));
                nurbix_nurbs::Vec4 {
                    x: r.x,
                    y: r.y,
                    z: r.z,
                    w: q.w,
                }
            });
            let seen = NurbsCurve::from_homogeneous(n.degree(), n.knots().to_vec(), ctrl.collect());
            let c = seen.as_ref().unwrap_or(n);
            nurbs_curve_inverse_in(c, flat(p), &CurveSeeds::new(c), margin)
        }
        Curve::Circle { .. } | Curve::Ellipse { .. } => c.inverse(p),
    }
}

/// `t` brought into a closed B-spline's domain (other curves take it as it is).
fn wrap_along(c: &Curve, t: f64) -> f64 {
    match closed_span(c) {
        Some((a, per)) if t < a || t > a + per => a + (t - a).rem_euclid(per),
        _ => t,
    }
}

/// Whether a signed radius of a cone or torus (`scale` the size of its terms) is clearly
/// negative: the surface is across its axis there, not just at the apex.
fn past_axis(radius: f64, scale: f64) -> bool {
    radius < -1e-9 * scale.max(1e-300)
}

fn nurbs_surface_inverse(patch: &NurbsPatch, p: Vec3, hint: Option<(f64, f64)>) -> (f64, f64) {
    nurbs_surface_inverse_in(patch, p, hint, 0.0, 0.0)
}

/// Newton steps towards the point of the patch closest to `p` from `start`, the parameters
/// kept within the domain grown by `margin` of it in the open directions. No step leads
/// further off.
fn nurbs_surface_newton(patch: &NurbsPatch, p: Vec3, start: (f64, f64), margin: f64) -> (f64, f64) {
    let s: &NurbsSurface = patch;
    let ((u0, u1), (v0, v1)) = (s.domain_u(), s.domain_v());
    let (cu, cv) = patch.closed();
    let [lo_u, hi_u, lo_v, hi_v] = patch.over(margin);
    let (mut u, mut v) = start;
    // (steps told by the slopes alone shrink by as much as `p` lies off the surface in its radii:
    // where they do so slowly the way it bends is taken into account too)
    let (mut bends, mut last) = (false, f64::MAX);
    let mut turned = false;
    let mut d = s.partials(u, v, 1);
    let tiny = 1e-14 * (1.0 + p.x.abs().max(p.y.abs()).max(p.z.abs()));
    for round in 0..40 {
        let (su, sv, r) = (d[1][0], d[0][1], d[0][0] - p);
        let (a, b, c) = (su.dot(su), su.dot(sv), sv.dot(sv));
        let det = a * c - b * b;
        let (g1, g2) = (-r.dot(su), -r.dot(sv));
        // (only towards a nearest point, and not where the surface all but bends round `p`)
        let bent = [r.dot(d[2][0]), r.dot(d[1][1]), r.dot(d[0][2])];
        let (x, y, z) = (a + bent[0], b + bent[1], c + bent[2]);
        let full = x * z - y * y;
        let told = bends && x > 1e-2 * a && z > 1e-2 * c && full > 1e-2 * det;
        let (a2, b2, c2, det2) = match told {
            true => (x, y, z, full),
            false => (a, b, c, det),
        };
        let flat = det.abs() < 1e-18;
        // (from a side that is a single point: along the line that leaves it towards `p`)
        if flat && !turned {
            turned = true;
            if let Some(at) = patch.turned_to(p, (u, v)) {
                (u, v) = at;
                d = s.partials(u, v, if bends { 2 } else { 1 });
                continue;
            }
        }
        let (mut du, mut dv) = if flat {
            // one parameter moves nothing here (a collapsed row: a pole, the point a strip
            // closes in): a step along the other alone leads off it, and the search goes on
            // from there with both (it used to stop, and a search begun on such a row never
            // left it)
            if a > 1e-30 && c <= 1e-12 * a {
                (g1 / a, 0.0)
            } else if c > 1e-30 && a <= 1e-12 * c {
                (0.0, g2 / c)
            } else {
                break;
            }
        } else {
            ((g1 * c2 - g2 * b2) / det2, (a2 * g2 - b2 * g1) / det2)
        };
        // (held at a border it would leave: along that alone)
        let leaves = |x: f64, dx: f64, lo: f64, hi: f64| x <= lo && dx < 0.0 || x >= hi && dx > 0.0;
        if !flat {
            if !cu && leaves(u, du, lo_u, hi_u) {
                (du, dv) = (0.0, g2 / c2);
            } else if !cv && leaves(v, dv, lo_v, hi_v) {
                (du, dv) = (g1 / a2, 0.0);
            }
        }
        let was = r.length();
        let mut next = None;
        for _ in 0..8 {
            // across the seam of a closed direction the iteration wraps around
            let (nu, nv) = patch.wrap(u + du, v + dv);
            let (nu, nv) = (nu.clamp(lo_u, hi_u), nv.clamp(lo_v, hi_v));
            let there = s.partials(nu, nv, if bends { 2 } else { 1 });
            if flat || (there[0][0] - p).length() <= was + tiny {
                next = Some((nu, nv, there));
                break;
            }
            (du, dv) = (0.5 * du, 0.5 * dv);
        }
        let Some((nu, nv, there)) = next else {
            break;
        };
        let step = ((nu - u).abs() / (u1 - u0)).max((nv - v).abs() / (v1 - v0));
        (u, v, d) = (nu, nv, there);
        // (or no more than rounding is left of it)
        if step < 1e-14 || step < 1e-11 && step > 0.3 * last {
            break;
        }
        // (once near: a step from afar can lead elsewhere; or where the steps go to and fro
        // over the place, as long each time: the surface bends towards `p` more than it lies off)
        let to_and_fro = round > 5 && step > 0.5 * last;
        if !bends && (step < 1e-2 && step > 1e-3 * last || to_and_fro) {
            bends = true;
            d = s.partials(u, v, 2);
        }
        last = step;
    }
    (u, v)
}

/// Closest point on the patch; with `margin > 0` the parameters may leave the domain by that
/// fraction of it in the open directions, where the end spans continue as polynomials (the
/// natural extension of the surface). From a hint, a Newton search alone is trusted when it
/// lands `dist` away from `p` (the point is on the surface, or on its offset by `dist`): no
/// other point of the surface can be nearer then. Otherwise a coarse grid seeds the search.
fn nurbs_surface_inverse_in(
    patch: &NurbsPatch,
    p: Vec3,
    hint: Option<(f64, f64)>,
    margin: f64,
    dist: f64,
) -> (f64, f64) {
    let s: &NurbsSurface = patch;
    let ((u0, u1), (v0, v1)) = (s.domain_u(), s.domain_v());
    let [lo_u, hi_u, lo_v, hi_v] = patch.over(margin);
    let newton = |start: (f64, f64)| nurbs_surface_newton(patch, p, start, margin);
    if let Some((hu, hv)) = hint {
        let (u, v) = newton((hu.clamp(lo_u, hi_u), hv.clamp(lo_v, hi_v)));
        if ((s.point_at(u, v) - p).length() - dist).abs() <= patch.near {
            return (u, v);
        }
    }
    // seeds: at least four per knot span each way (a profile of many spans swept has as many
    // valleys; 24 alone let a point on the surface settle in the wrong one)
    let spans = |k: &[f64]| k.windows(2).filter(|w| w[1] > w[0]).count();
    let (nu, nv) = (
        (4 * spans(s.knots_u())).clamp(24, 200),
        (4 * spans(s.knots_v())).clamp(24, 200),
    );
    let at = |i: usize, j: usize| {
        (
            u0 + (u1 - u0) * i as f64 / nu as f64,
            v0 + (v1 - v0) * j as f64 / nv as f64,
        )
    };
    let grid = patch.grid.get_or_init(|| {
        let points = (0..=nu)
            .flat_map(|i| (0..=nv).map(move |j| at(i, j)))
            .map(|(u, v)| s.point_at(u, v))
            .collect();
        SeedGrid::new(points, nu + 1)
    });
    // the nearest seeds, nearest first
    let mut seeds: Vec<(f64, (f64, f64))> = (grid.nearest(p).into_iter())
        .map(|(d, k)| (d, at(k / (nv + 1), k % (nv + 1))))
        .collect();
    if let Some((hu, hv)) = hint {
        let (u, v) = (hu.clamp(lo_u, hi_u), hv.clamp(lo_v, hi_v));
        let d = (s.point_at(u, v) - p).length();
        let at = seeds.partition_point(|s| s.0 <= d);
        seeds.insert(at, (d, (u, v)));
        seeds.truncate(4);
    }
    let Some(&(d0, start)) = seeds.first() else {
        return newton((u0, v0));
    };
    let found = newton(start);
    // Newton ending farther than the seed it began from went astray (across a kink of the
    // surface): the next seeds are tried, the nearest landing kept
    let far = |uv: (f64, f64)| (s.point_at(uv.0, uv.1) - p).length();
    let f0 = far(found);
    // (a surface straight between its control points one way, a polyline swept, kinks at
    // every knot: there Newton stops at the first kink, however near the seed; ruled in one
    // span it has none)
    let kinks = [
        s.degrees().0 == 1 && spans(s.knots_u()) > 1,
        s.degrees().1 == 1 && spans(s.knots_v()) > 1,
    ];
    let kinked = kinks[0] || kinks[1];
    if f0 <= d0 && !(kinked && f0 > patch.near + dist) {
        return found;
    }
    let mut best = (f0, found);
    for &(_, st) in seeds.iter().skip(1) {
        let r = newton(st);
        let fr = far(r);
        if fr < best.0 {
            best = (fr, r);
        }
    }
    // still off: it stopped at a kink with the nearest point in a span no seed fell in (a
    // short side of the profile): from the middles of the spans beside, kink by kink
    if kinked && best.0 > patch.near + dist {
        let middles = |k: &[f64], x: f64| -> Vec<f64> {
            let mut b: Vec<f64> = k.to_vec();
            b.dedup_by(|a, c| (*a - *c).abs() < 1e-15);
            let i = b.partition_point(|&t| t <= x).clamp(1, b.len().max(2) - 1);
            (i.saturating_sub(2)..(i + 1).min(b.len() - 1))
                .map(|j| 0.5 * (b[j] + b[j + 1]))
                .collect()
        };
        for _ in 0..16 {
            let (u, v) = best.1;
            let mut tries = Vec::new();
            if kinks[0] {
                tries.extend(middles(s.knots_u(), u).into_iter().map(|m| (m, v)));
            }
            if kinks[1] {
                tries.extend(middles(s.knots_v(), v).into_iter().map(|m| (u, m)));
            }
            let mut better = false;
            for st in tries {
                let r = newton(st);
                let fr = far(r);
                if fr < best.0 - 1e-15 {
                    best = (fr, r);
                    better = true;
                }
            }
            if !better || best.0 <= patch.near + dist {
                break;
            }
        }
    }
    if best.0 < d0.min(f0) || (best.0 < f0 && kinked) {
        best.1
    } else if f0 <= d0 {
        found
    } else {
        start
    }
}

#[derive(Clone, Debug)]
pub enum Curve {
    /// `P = o + t·dir` (dir need not be unit; STEP vectors carry magnitude).
    Line {
        o: Vec3,
        dir: Vec3,
    },
    Circle {
        frame: Frame,
        radius: f64,
    },
    Ellipse {
        frame: Frame,
        a: f64,
        b: f64,
    },
    Nurbs(Arc<NurbsCurve>),
    /// Piecewise-linear curve through the given points; parameter `t ∈ [0, n-1]` is the
    /// (fractional) point index. Used for edges that come from tessellated intersections.
    Polyline(Arc<Vec<Vec3>>),
}

impl Curve {
    /// The stretch `from ..= to` (either way round) of the hyperbola `a·cosh t` along the x of
    /// `frame`, `b·sinh t` along its y, exactly, with those as the ends of its parameters.
    pub fn hyperbola(frame: &Frame, a: f64, b: f64, from: f64, to: f64) -> Option<Curve> {
        let (lo, hi) = (from.min(to), from.max(to));
        let on = |t: f64, k: f64| frame.at(a * t.cosh() * k, b * t.sinh() * k, 0.0);
        // (pieces short enough for an even parameter)
        let n = ((hi - lo) / 0.5).ceil().clamp(1.0, 256.0) as usize;
        let step = (hi - lo) / n as f64;
        let w = (0.5 * step).cosh();
        let (mut points, mut weights) = (vec![on(lo, 1.0)], vec![1.0]);
        let mut knots = vec![lo; 3];
        for k in 0..n {
            let at = lo + step * k as f64;
            let next = if k + 1 == n { hi } else { at + step };
            points.extend([on(at + 0.5 * step, 1.0 / w), on(next, 1.0)]);
            weights.extend([w, 1.0]);
            knots.extend([next; 2]);
        }
        knots.push(hi);
        let c = nurbix_nurbs::NurbsCurve::new(2, knots, &points, &weights).ok()?;
        (hi > lo && w.is_finite()).then(|| Curve::Nurbs(Arc::new(c)))
    }

    /// The stretch `from ..= to` (either way round) of the parabola `focal·t²` along the x of
    /// `frame`, `2·focal·t` along its y, exactly, with those as the ends of its parameters.
    pub fn parabola(frame: &Frame, focal: f64, from: f64, to: f64) -> Option<Curve> {
        let (lo, hi) = (from.min(to), from.max(to));
        // (the tangents at both ends meet at the middle control point)
        let pole = |s: f64, t: f64| frame.at(focal * s * t, focal * (s + t), 0.0);
        let knots = vec![lo, lo, lo, hi, hi, hi];
        let points = [pole(lo, lo), pole(lo, hi), pole(hi, hi)];
        let c = nurbix_nurbs::NurbsCurve::new_bspline(2, knots, &points).ok()?;
        (hi > lo).then(|| Curve::Nurbs(Arc::new(c)))
    }

    pub fn period(&self) -> Option<f64> {
        matches!(self, Curve::Circle { .. } | Curve::Ellipse { .. }).then_some(TAU)
    }

    /// The curve over `[lo, hi]` (rising) as one NURBS curve.
    pub fn nurbs_between(&self, lo: f64, hi: f64) -> Option<nurbix_nurbs::NurbsCurve> {
        use nurbix_nurbs::primitives::make_arc;
        use nurbix_nurbs::NurbsCurve;
        let curve = self;
        if hi - lo < 1e-14 * (1.0 + lo.abs()) {
            return None;
        }
        Some(match curve {
            Curve::Line { o, dir } => {
                NurbsCurve::new_bspline(1, vec![lo, lo, hi, hi], &[*o + *dir * lo, *o + *dir * hi])
                    .ok()?
            }
            Curve::Polyline(p) => {
                let n = p.len() - 1;
                let q = |t: f64| curve.point(t);
                let mut pts = vec![q(lo)];
                let mut knots = vec![lo, lo];
                for i in 1..n {
                    let t = i as f64;
                    if t > lo && t < hi {
                        pts.push(p[i]);
                        knots.push(t);
                    }
                }
                pts.push(q(hi));
                knots.extend([hi, hi]);
                NurbsCurve::new_bspline(1, knots, &pts).ok()?
            }
            Curve::Circle { frame, radius } => make_arc(
                frame.o,
                frame.x,
                frame.y,
                *radius,
                lo,
                hi.min(lo + std::f64::consts::TAU),
            )
            .ok()?,
            Curve::Ellipse { frame, a, b } => {
                let unit = make_arc(
                    Vec3::ZERO,
                    Vec3::new(1.0, 0.0, 0.0),
                    Vec3::new(0.0, 1.0, 0.0),
                    1.0,
                    lo,
                    hi.min(lo + std::f64::consts::TAU),
                )
                .ok()?;
                let pts: Vec<Vec3> = unit
                    .control_points()
                    .iter()
                    .map(|h| {
                        let q = h.project();
                        frame.o + frame.x * (q.x * a) + frame.y * (q.y * b)
                    })
                    .collect();
                let w: Vec<f64> = unit.control_points().iter().map(|h| h.w).collect();
                NurbsCurve::new(2, unit.knots().to_vec(), &pts, &w).ok()?
            }
            Curve::Nurbs(n) => {
                let (a, b) = n.domain();
                if lo <= a + 1e-12 && hi >= b - 1e-12 {
                    (**n).clone()
                } else {
                    nurbix_nurbs::ops::sub_curve(n, lo.max(a), hi.min(b))
                }
            }
        })
    }

    pub fn point(&self, t: f64) -> Vec3 {
        match self {
            Curve::Line { o, dir } => *o + *dir * t,
            Curve::Circle { frame, radius } => frame.at(radius * t.cos(), radius * t.sin(), 0.0),
            Curve::Ellipse { frame, a, b } => frame.at(a * t.cos(), b * t.sin(), 0.0),
            Curve::Nurbs(c) => c.point_at(t),
            Curve::Polyline(p) => {
                let t = t.clamp(0.0, (p.len() - 1) as f64);
                let i = (t.floor() as usize).min(p.len() - 2);
                p[i] + (p[i + 1] - p[i]) * (t - i as f64)
            }
        }
    }

    /// First derivative `dC/dt`.
    pub fn tangent(&self, t: f64) -> Vec3 {
        match self {
            Curve::Line { dir, .. } => *dir,
            Curve::Circle { frame, radius } => {
                frame.x * (-radius * t.sin()) + frame.y * (radius * t.cos())
            }
            Curve::Ellipse { frame, a, b } => frame.x * (-a * t.sin()) + frame.y * (b * t.cos()),
            Curve::Nurbs(c) => c.tangent_at(t)[1],
            Curve::Polyline(p) => {
                let i = (t.floor().max(0.0) as usize).min(p.len() - 2);
                p[i + 1] - p[i]
            }
        }
    }

    /// Second derivative `d²C/dt²` (zero on lines and between polyline points).
    pub fn second_derivative(&self, t: f64) -> Vec3 {
        match self {
            Curve::Line { .. } | Curve::Polyline(_) => Vec3::ZERO,
            Curve::Circle { frame, radius } => (frame.x * t.cos() + frame.y * t.sin()) * -*radius,
            Curve::Ellipse { frame, a, b } => frame.x * (-a * t.cos()) + frame.y * (-b * t.sin()),
            Curve::Nurbs(c) => c.two_derivs_at(t)[2],
        }
    }

    /// Third derivative `d³C/dt³`.
    pub fn third_derivative(&self, t: f64) -> Vec3 {
        match self {
            Curve::Line { .. } | Curve::Polyline(_) => Vec3::ZERO,
            Curve::Circle { .. } | Curve::Ellipse { .. } => self.tangent(t) * -1.0,
            Curve::Nurbs(c) => c.derivs_at(t, 3)[3],
        }
    }

    /// Parameter of the point on the curve closest to `p` (in `[0, 2π)` for periodic curves).
    pub fn inverse(&self, p: Vec3) -> f64 {
        match self {
            Curve::Line { o, dir } => (p - *o).dot(*dir) / dir.dot(*dir),
            Curve::Circle { frame, .. } => {
                let l = frame.local(p);
                l.y.atan2(l.x)
            }
            Curve::Ellipse { frame, a, b } => {
                let l = frame.local(p);
                (l.y / b).atan2(l.x / a)
            }
            Curve::Nurbs(c) => nurbs_curve_inverse(c, p),
            Curve::Polyline(pts) => {
                let mut best = (f64::MAX, 0.0);
                for (i, w) in pts.windows(2).enumerate() {
                    let d = w[1] - w[0];
                    let l2 = d.dot(d);
                    let u = if l2 > 0.0 {
                        ((p - w[0]).dot(d) / l2).clamp(0.0, 1.0)
                    } else {
                        0.0
                    };
                    let dist = (p - (w[0] + d * u)).length();
                    if dist < best.0 {
                        best = (dist, i as f64 + u);
                    }
                }
                best.1
            }
        }
    }
}

fn nurbs_curve_inverse(c: &Arc<NurbsCurve>, p: Vec3) -> f64 {
    nurbs_curve_inverse_from(c, p, &kept_seeds(c))
}

/// The samples of a NURBS curve that seed a closest-point search on it, evenly over its domain:
/// in runs, so that the nearest is found without looking at each (the curves two surfaces meet
/// in have hundreds of control points, and sixteen times as many samples).
struct CurveSeeds {
    domain: (f64, f64),
    points: Vec<Vec3>,
    /// A ball round each [`CurveSeeds::RUN`] samples that follow each other.
    runs: Vec<(Vec3, f64)>,
}

impl CurveSeeds {
    const RUN: usize = 32;

    fn new(c: &NurbsCurve) -> CurveSeeds {
        let domain = c.domain();
        let mut out = CurveSeeds {
            domain,
            points: Vec::new(),
            runs: Vec::new(),
        };
        let n = 16 * c.control_points().len();
        out.points = (0..=n).map(|i| c.point_at(out.at(i, n))).collect();
        let ball = |run: &[Vec3]| {
            let sum = run.iter().fold(Vec3::ZERO, |s, q| s + *q);
            let middle = sum * (1.0 / run.len() as f64);
            let off = |q: &Vec3| (*q - middle).length();
            (middle, run.iter().map(off).fold(0.0, f64::max))
        };
        out.runs = out.points.chunks(Self::RUN).map(ball).collect();
        out
    }

    /// The parameter of sample `i`, `n` the last one.
    fn at(&self, i: usize, n: usize) -> f64 {
        let (a, b) = self.domain;
        a + (b - a) * i as f64 / n as f64
    }

    /// The parameter of the sample nearest to `p` (of several as near, the first).
    fn nearest(&self, p: Vec3) -> Option<f64> {
        let mut best = (f64::MAX, usize::MAX);
        let mut look = |k: usize| {
            let first = k * Self::RUN;
            let last = (first + Self::RUN).min(self.points.len());
            for (i, q) in self.points[first..last].iter().enumerate() {
                best = match ((*q - p).length(), first + i) {
                    new if new < best => new,
                    _ => best,
                };
            }
            best.0
        };
        // (rounding must not hide one)
        let least = |(middle, radius): &(Vec3, f64)| {
            let d = (*middle - p).length();
            d - radius - 1e-12 * (d + radius)
        };
        match self.runs.len() {
            0 => {}
            1 => {
                look(0);
            }
            _ => {
                let far: Vec<f64> = self.runs.iter().map(least).collect();
                let first = (0..far.len()).min_by(|a, b| far[*a].total_cmp(&far[*b]))?;
                let mut near = look(first);
                for (k, least) in far.iter().enumerate() {
                    if k != first && *least <= near {
                        near = look(k);
                    }
                }
            }
        }
        (best.0 < f64::MAX).then(|| self.at(best.1, self.points.len() - 1))
    }

    /// Whether the curve ends where it begins.
    fn closed(&self) -> bool {
        match (self.points.first(), self.points.last()) {
            (Some(s), Some(e)) => (*s - *e).length() <= 1e-9 * (1.0 + s.length()),
            _ => false,
        }
    }
}

/// Curves and their samples, each at the place its address leads to, and how many samples in all.
#[derive(Default)]
struct KeptSeeds {
    slots: Vec<Option<(Arc<NurbsCurve>, Arc<CurveSeeds>)>>,
    samples: usize,
}

impl KeptSeeds {
    fn get(&self, c: &Arc<NurbsCurve>, at: usize) -> Option<Arc<CurveSeeds>> {
        // (a curve kept here stays alive, so its address is no other one's)
        match self.slots.get(at % self.slots.len().max(1)) {
            Some(Some((of, seeds))) if Arc::ptr_eq(of, c) => Some(seeds.clone()),
            _ => None,
        }
    }

    /// Keeps them, in one of `slots` places and with at most `most` samples in all.
    fn put(
        &mut self,
        (c, seeds): (&Arc<NurbsCurve>, &Arc<CurveSeeds>),
        at: usize,
        slots: usize,
        most: usize,
    ) {
        let new = seeds.points.len();
        if new > most {
            return;
        }
        if self.slots.is_empty() || self.samples + new > most {
            self.slots.clear();
            self.slots.resize_with(slots, || None);
            self.samples = 0;
        }
        let old = self.slots[at % slots].replace((c.clone(), seeds.clone()));
        self.samples += new;
        self.samples -= old.map_or(0, |(_, s)| s.points.len());
    }
}

/// The [`CurveSeeds`] of a curve, kept for the curves last asked for: one is searched for the
/// points nearest to many others, one after the other, and by several threads. (Each has a few
/// at hand, so that they do not wait for each other.)
fn kept_seeds(c: &Arc<NurbsCurve>) -> Arc<CurveSeeds> {
    // (samples of 24 bytes: some 2 MB a thread, 50 MB for all)
    const OWN: (usize, usize) = (256, 80_000);
    const ALL: (usize, usize) = (4096, 2_000_000);
    thread_local! {
        static SEEDS: RefCell<KeptSeeds> = RefCell::new(KeptSeeds::default());
    }
    static SHARED: std::sync::RwLock<Option<KeptSeeds>> = std::sync::RwLock::new(None);
    let at = (Arc::as_ptr(c) as usize >> 4).wrapping_mul(0x9E37_79B9_7F4A_7C15_u64 as usize);
    let at = at >> (usize::BITS / 2);
    if let Some(seeds) = SEEDS.with(|own| own.borrow().get(c, at)) {
        return seeds;
    }
    let known = {
        let shared = SHARED.read().unwrap_or_else(|e| e.into_inner());
        shared.as_ref().and_then(|s| s.get(c, at))
    };
    let seeds = known.unwrap_or_else(|| {
        let seeds = Arc::new(CurveSeeds::new(c));
        let mut shared = SHARED.write().unwrap_or_else(|e| e.into_inner());
        let shared = shared.get_or_insert_with(KeptSeeds::default);
        shared.put((c, &seeds), at, ALL.0, ALL.1);
        seeds
    });
    SEEDS.with(|own| own.borrow_mut().put((c, &seeds), at, OWN.0, OWN.1));
    seeds
}

/// Closest point on a NURBS curve, by Newton from the nearest of its `seeds`.
fn nurbs_curve_inverse_from(c: &NurbsCurve, p: Vec3, seeds: &CurveSeeds) -> f64 {
    nurbs_curve_inverse_in(c, p, seeds, 0.0)
}

/// [`nurbs_curve_inverse_from`] on the curve continued past its ends (its end spans) by
/// `margin` of its domain.
fn nurbs_curve_inverse_in(c: &NurbsCurve, p: Vec3, seeds: &CurveSeeds, margin: f64) -> f64 {
    let (a0, b0) = c.domain();
    let (a, b) = (a0 - margin * (b0 - a0), b0 + margin * (b0 - a0));
    // a closed curve goes on past its end from its start (the nearest sample may be the
    // start when the point lies just before the end)
    let closed = margin == 0.0 && seeds.closed();
    let mut t = seeds.nearest(p).unwrap_or(a);
    for _ in 0..40 {
        let d = c.two_derivs_at(t);
        let r = d[0] - p;
        let den = d[1].dot(d[1]) + r.dot(d[2]);
        if den.abs() < 1e-18 {
            break;
        }
        let raw = t - r.dot(d[1]) / den;
        let nt = if closed && raw < a && raw > a - (b - a) {
            raw + (b - a)
        } else if closed && raw > b && raw < b + (b - a) {
            raw - (b - a)
        } else {
            raw.clamp(a, b)
        };
        if (nt - t).abs() < 1e-14 * (b0 - a0) {
            t = nt;
            break;
        }
        t = nt;
    }
    t
}

/// Repeated closest-point searches on one curve (a surface's generator, projected onto again
/// and again until the parameters settle): a NURBS curve's seeds are evaluated once.
struct Projector<'a> {
    curve: &'a Curve,
    seeds: Option<CurveSeeds>,
}

impl std::ops::Deref for Projector<'_> {
    type Target = Curve;

    fn deref(&self) -> &Curve {
        self.curve
    }
}

impl<'a> Projector<'a> {
    fn new(curve: &'a Curve) -> Self {
        let seeds = match curve {
            Curve::Nurbs(c) => Some(CurveSeeds::new(c)),
            _ => None,
        };
        Self { curve, seeds }
    }

    fn inverse(&self, p: Vec3) -> f64 {
        match (self.curve, &self.seeds) {
            (Curve::Nurbs(c), Some(seeds)) => nurbs_curve_inverse_from(c, p, seeds),
            (other, _) => other.inverse(p),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The nearest sample of a curve is the one that looking at every one finds (of several as
    /// near, the first), and no point of the run it is in is passed over.
    #[test]
    fn stretches_of_hyperbolas_and_parabolas_are_exact() {
        let f = Frame::new(
            Vec3::new(1.0, 2.0, 3.0),
            Vec3::new(0.3, -0.5, 0.8),
            Vec3::new(1.0, 0.2, 0.1),
        );
        let points = |c: &Curve, lo: f64, hi: f64| -> Vec<Vec3> {
            (0..=60)
                .map(|k| f.local(c.point(lo + (hi - lo) * k as f64 / 60.0)))
                .collect()
        };
        for (from, to) in [(-0.2f64, 0.1f64), (3.0, -1.5), (0.0, 7.0)] {
            let (lo, hi) = (from.min(to), from.max(to));
            let c = Curve::hyperbola(&f, 3.0, 2.0, from, to).unwrap();
            for p in points(&c, lo, hi) {
                let off = (p.x / 3.0).powi(2) - (p.y / 2.0).powi(2) - 1.0;
                assert!(
                    off.abs() < 1e-9 * (p.x * p.x).max(1.0) && p.z.abs() < 1e-9,
                    "{p:?}"
                );
            }
            let end = f.at(3.0 * hi.cosh(), 2.0 * hi.sinh(), 0.0);
            assert!((c.point(hi) - end).length() < 1e-9 * end.length());
            let c = Curve::parabola(&f, 1.5, from, to).unwrap();
            for p in points(&c, lo, hi) {
                assert!(
                    (p.y * p.y - 6.0 * p.x).abs() < 1e-9 * (p.x * 6.0).max(1.0),
                    "{p:?}"
                );
            }
            let start = f.at(1.5 * lo * lo, 3.0 * lo, 0.0);
            assert!((c.point(lo) - start).length() < 1e-9);
        }
        assert!(Curve::hyperbola(&f, 3.0, 2.0, 1.0, 1.0).is_none());
    }

    #[test]
    fn the_nearest_sample_of_a_curve_is_found_by_its_runs() {
        let at = |k: usize| {
            let t = 0.21 * k as f64;
            Vec3::new((3.0 + t.sin()) * t.cos(), 3.0 * t.sin(), 0.1 * t)
        };
        for n in [4, 30, 400] {
            let pts: Vec<Vec3> = (0..n).map(at).collect();
            let c = nurbix_nurbs::fit::interpolate_curve(&pts, 3).unwrap();
            let seeds = CurveSeeds::new(&c);
            let last = seeds.points.len() - 1;
            let (a, b) = c.domain();
            for k in 0..300 {
                let p = match k % 3 {
                    0 => pts[k % n],
                    1 => at(k) * 1.1 + Vec3::new(0.3, -0.2, 0.1),
                    _ => Vec3::new(0.0, 0.0, 0.02 * k as f64),
                };
                let mut best = (f64::MAX, a);
                for (i, q) in seeds.points.iter().enumerate() {
                    let d = (*q - p).length();
                    if d < best.0 {
                        best = (d, a + (b - a) * i as f64 / last as f64);
                    }
                }
                assert_eq!(seeds.nearest(p), Some(best.1), "{n} {k}");
            }
        }
    }

    /// The nearest point of a swept surface, also where the curve swept runs aslant to the
    /// sweep: the line there from any point off the surface is square to it.
    #[test]
    fn the_foot_on_a_slanted_extrusion_is_square_to_it() {
        let pts = [
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(4.0, 1.0, 6.0),
            Vec3::new(9.0, -1.0, 11.0),
            Vec3::new(13.0, 2.0, 20.0),
        ];
        let c = nurbix_nurbs::fit::interpolate_curve(&pts, 3).unwrap();
        let dir = Vec3::new(0.0, 0.0, 1.0);
        for curve in [
            Curve::Nurbs(Arc::new(c)),
            Curve::Line {
                o: pts[0],
                dir: pts[3] - pts[0],
            },
        ] {
            let s = Surface::Extrusion {
                curve: Arc::new(curve),
                dir,
            };
            for k in 1..20 {
                let (u, v) = (k as f64 / 20.0, 3.0 - k as f64);
                let (q, n) = (s.point(u, v), s.normal(u, v));
                for off in [0.0, 0.3, -0.3] {
                    let (a, b) = s.inverse(q + n * off, None);
                    let miss = (s.point(a, b) - q).length();
                    assert!(miss < 1e-9, "{k}: {miss:e}");
                }
            }
        }
    }

    /// The tiles only save time: the nearest seeds are the ones a look at every point finds,
    /// in the same order, also where several are as near (a closed surface's seam).
    #[test]
    fn seeds_by_tiles_are_the_nearest() {
        let (rows, across) = (41, 25);
        let points: Vec<Vec3> = (0..rows)
            .flat_map(|i| (0..across).map(move |j| (i as f64, j as f64)))
            .map(|(i, j)| {
                let (u, v) = (i / 40.0 * TAU, j / 24.0 * TAU);
                let r = 5.0 + 2.0 * v.cos();
                Vec3::new(r * u.cos(), r * u.sin(), 2.0 * v.sin())
            })
            .map(|p| Vec3::new((p.x * 1e6).round() / 1e6, (p.y * 1e6).round() / 1e6, p.z))
            .collect();
        let grid = SeedGrid::new(points.clone(), rows);
        assert_eq!(
            grid.tiles.iter().map(|t| t.points.len()).sum::<usize>(),
            points.len()
        );
        for k in 0..2000 {
            let f = |a: f64| (k as f64 * a).fract() * 2.0 - 1.0;
            let p = match k % 3 {
                0 => points[k % points.len()],
                _ => Vec3::new(9.0 * f(0.618), 9.0 * f(0.414), 4.0 * f(0.732)),
            };
            let mut all: Vec<(f64, usize)> = (points.iter().enumerate())
                .map(|(i, q)| ((*q - p).length(), i))
                .collect();
            all.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
            assert_eq!(grid.nearest(p), all[..4], "nearest to {p:?}");
        }
    }

    fn frame() -> Frame {
        Frame::new(
            Vec3::new(1.0, -2.0, 0.5),
            Vec3::new(0.3, 0.5, 1.0),
            Vec3::new(1.0, 0.2, 0.0),
        )
    }

    #[test]
    fn a_point_near_a_collapsed_row_is_found_from_that_row() {
        // a strip that closes in a point: rows of five points, the last row all at the tip
        let rows = 6;
        let mut grid = Vec::new();
        for i in 0..rows {
            let s = i as f64 / (rows - 1) as f64;
            for j in 0..5 {
                let t = j as f64 / 4.0 - 0.5;
                // (narrowing to nothing at s = 1, bulging a little across)
                let w = 4.0 * (1.0 - s);
                grid.push(Vec3::new(10.0 * s, w * t, 0.5 * w * (0.25 - t * t)));
            }
        }
        let surf = nurbix_nurbs::fit::interpolate_surface(&grid, rows, 5, 3, 3).unwrap();
        let s = Surface::nurbs(surf);
        let (u, v) = (0.985, 0.8);
        let p = s.point(u, v);
        // from the tip itself (any parameter across), and with no hint (the nearest sample
        // of the search grid may be on the collapsed row): the point, not the tip
        for hint in [Some((1.0, 0.3)), Some((1.0, 0.9)), None] {
            let (a, b) = s.inverse(p, hint);
            assert!((s.point(a, b) - p).length() < 1e-9, "{hint:?}: {a} {b}");
        }
    }

    #[test]
    fn frame_is_orthonormal_right_handed() {
        let f = frame();
        assert!(
            f.x.dot(f.y).abs() < 1e-14 && f.x.dot(f.z).abs() < 1e-14 && f.y.dot(f.z).abs() < 1e-14
        );
        assert!((f.x.cross(f.y) - f.z).length() < 1e-14);
        assert!((f.x.length() - 1.0).abs() < 1e-14);
    }

    #[test]
    fn a_flat_cone_inverts_points_off_it_to_their_nearest() {
        // a cone 20° off the plane of its base (a chamfered hub's rim): a point a little off
        // it maps to its foot along the normal, not to the cone's point at its height
        let cone = Surface::Cone {
            frame: Frame::world(),
            radius: 20.0,
            semi_angle: 70f64.to_radians(),
        };
        // the last two past the apex (v below -7.28), on the far nappe
        for (u, v) in [
            (0.3, 0.0),
            (2.0, -1.5),
            (4.0, 3.0),
            (1.0, -9.0),
            (5.5, -30.0),
        ] {
            let p = cone.point(u, v);
            let n = cone.normal(u, v);
            for off in [-0.4, 0.4] {
                let (uq, vq) = cone.inverse(p + n * off, None);
                let q = cone.point(uq, vq);
                assert!((q - p).length() < 1e-9, "{u} {v} {off}: {q:?} vs {p:?}");
            }
        }
    }

    #[test]
    fn inverse_roundtrip_and_normals_match_derivatives() {
        let f = frame();
        let surfaces = [
            Surface::Plane(f),
            Surface::Cylinder {
                frame: f,
                radius: 1.3,
            },
            Surface::Cone {
                frame: f,
                radius: 1.0,
                semi_angle: 0.4,
            },
            Surface::Sphere {
                frame: f,
                radius: 2.0,
            },
            Surface::Torus {
                frame: f,
                major: 3.0,
                minor: 0.7,
            },
        ];
        let h = 1e-6;
        for s in &surfaces {
            for &(u, v) in &[(0.4, 0.3), (2.0, -0.4), (5.5, 0.9)] {
                let p = s.point(u, v);
                let (iu, iv) = s.inverse(p, Some((u, v)));
                assert!((s.point(iu, iv) - p).length() < 1e-9, "{s:?}");
                let su = (s.point(u + h, v) - s.point(u - h, v)) / (2.0 * h);
                let sv = (s.point(u, v + h) - s.point(u, v - h)) / (2.0 * h);
                let n = su.cross(sv);
                let n = n / n.length();
                assert!(
                    (s.normal(u, v) - n).length() < 1e-5,
                    "{s:?} normal at {u},{v}"
                );
            }
        }
    }

    #[test]
    fn swept_surfaces_roundtrip_and_normals() {
        let axis = Vec3::new(0.2, 0.3, 1.0);
        let axis = axis / axis.length();
        let o = Vec3::new(1.0, -1.0, 0.5);
        // a meridian curve in a plane containing the axis
        let f = Frame::new(o, axis, Vec3::new(1.0, 0.0, 0.0));
        let line = Curve::Line {
            o: f.at(2.0, 0.0, 0.0),
            dir: f.at(0.0, 0.0, 1.0) - f.at(-1.0, 0.0, 0.0),
        };
        let arc = Curve::Circle {
            frame: Frame::new(f.at(3.0, 0.0, 0.0), f.y, f.x),
            radius: 0.8,
        };
        let ell = Curve::Ellipse {
            frame: f,
            a: 2.0,
            b: 1.0,
        };
        let surfaces = [
            Surface::Revolution {
                curve: Arc::new(line.clone()),
                origin: o,
                axis,
            },
            Surface::Revolution {
                curve: Arc::new(arc),
                origin: o,
                axis,
            },
            Surface::Extrusion {
                curve: Arc::new(ell),
                dir: f.z,
            },
            Surface::Extrusion {
                curve: Arc::new(line),
                dir: f.y,
            },
        ];
        let h = 1e-6;
        for (k, s) in surfaces.iter().enumerate() {
            for &(u, v) in &[(0.4, 0.3), (1.7, 0.6), (4.0, 0.2)] {
                let p = s.point(u, v);
                let (iu, iv) = s.inverse(p, Some((u, v)));
                assert!(
                    (s.point(iu, iv) - p).length() < 1e-8,
                    "surface {k} roundtrip at {u},{v}"
                );
                let su = (s.point(u + h, v) - s.point(u - h, v)) / (2.0 * h);
                let sv = (s.point(u, v + h) - s.point(u, v - h)) / (2.0 * h);
                let n = su.cross(sv);
                let n = n / n.length();
                assert!(
                    (s.normal(u, v) - n).length() < 1e-5,
                    "surface {k} normal at {u},{v}"
                );
            }
        }
    }

    #[test]
    fn periodic_inverse_is_continuous_with_hint() {
        let s = Surface::Cylinder {
            frame: Frame::world(),
            radius: 1.0,
        };
        let p = s.point(6.5, 0.0); // u beyond 2π
        let (u, _) = s.inverse(p, Some((6.4, 0.0)));
        assert!((u - 6.5).abs() < 1e-12);
    }

    #[test]
    fn nurbs_surface_and_curve_inverse() {
        use nurbix_nurbs::primitives::{make_arc, make_revolved_surface};
        let prof = make_arc(
            Vec3::ZERO,
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 0.0, 1.0),
            1.0,
            -1.0,
            1.0,
        )
        .unwrap();
        let s = make_revolved_surface(&prof, Vec3::ZERO, Vec3::new(0.0, 0.0, 1.0), 4.0).unwrap();
        let surf = Surface::nurbs(s);
        for &(u, v) in &[(0.3, 0.2), (0.7, 0.8), (0.9, 0.5)] {
            let p = surf.point(u, v);
            let (iu, iv) = surf.inverse(p, None);
            assert!((surf.point(iu, iv) - p).length() < 1e-9);
        }
        let curve = Curve::Nurbs(Arc::new(prof));
        let p = curve.point(0.37);
        assert!((curve.point(curve.inverse(p)) - p).length() < 1e-9);
        let circ = Curve::Circle {
            frame: frame(),
            radius: 2.0,
        };
        let p = circ.point(1.1);
        assert!((circ.inverse(p) - 1.1).abs() < 1e-12);
    }

    /// A patch that bends towards a point about as far off it as three of its radii: steps told by
    /// the slopes alone go to and fro over the nearest place there and come no nearer.
    #[test]
    fn a_search_that_goes_to_and_fro_still_ends_in_the_nearest_place() {
        let bow = 0.5523;
        let arc = [(1.0, 0.0), (1.0, bow), (bow, 1.0), (0.0, 1.0)];
        let net: Vec<Vec3> = (0..4)
            .flat_map(|k| arc.map(|(x, y)| Vec3::new(x, y, f64::from(k))))
            .collect();
        let knots = vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0];
        let s = nurbix_nurbs::NurbsSurface::new(3, 3, knots.clone(), knots, 4, 4, &net, &[1.0; 16]);
        let s = Surface::nurbs(s.unwrap());
        for (k, off) in (0..40).flat_map(|k| [2.8, 2.9, 2.95, 3.0, 3.1, 3.5].map(|o| (k, o))) {
            let (u, v) = (0.4, 0.05 + 0.9 * f64::from(k) / 39.0);
            let q = s.point(u, v);
            let n = s.normal(u, v);
            let out = n * n.dot(Vec3::new(q.x, q.y, 0.0)).signum();
            let p = q + out * off;
            for hint in [None, Some((0.5, 0.5)), Some((0.5, 0.1))] {
                let (a, b) = s.inverse(p, hint);
                let miss = (s.point(a, b) - q).length();
                assert!(miss < 1e-9, "{v} {off} {hint:?}: {miss:e}");
            }
        }
    }

    #[test]
    fn a_nurbs_patch_reads_the_same_once_its_search_grid_is_made() {
        // parts are told apart by how their surfaces print (shell results are kept by that):
        // the grid a closest-point search leaves behind must not show
        use nurbix_nurbs::primitives::{make_arc, make_revolved_surface};
        let prof = make_arc(
            Vec3::ZERO,
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 0.0, 1.0),
            1.0,
            -1.0,
            1.0,
        )
        .unwrap();
        let s = make_revolved_surface(&prof, Vec3::ZERO, Vec3::new(0.0, 0.0, 1.0), 4.0).unwrap();
        let surf = Surface::nurbs(s);
        let twin = surf.clone();
        let before = format!("{surf:?}");
        let p = surf.point(0.3, 0.6) * 1.2;
        let found = surf.inverse(p, None);
        assert_eq!(format!("{surf:?}"), before);
        // the clone shares the grid and finds the same point
        assert_eq!(twin.inverse(p, None), found);
    }

    #[test]
    fn screw_surface_inverse_is_continuous_over_many_turns() {
        let line = Curve::Line {
            o: Vec3::new(5.0, 0.0, 0.0),
            dir: Vec3::new(2.0, 1.0, 0.0),
        };
        let s = Surface::Screw {
            curve: Arc::new(line),
            origin: Vec3::ZERO,
            axis: Vec3::new(0.0, 1.0, 0.0),
            pitch: 3.0,
        };
        let mut hint = None;
        for k in 0..=80 {
            let (u, v) = (k as f64 * 0.2, 0.3 + 0.004 * k as f64);
            let p = s.point(u, v);
            let (iu, iv) = s.inverse(p, hint);
            hint = Some((iu, iv));
            assert!(
                (iu - u).abs() < 1e-7 && (iv - v).abs() < 1e-7,
                "{u} {v} -> {iu} {iv}"
            );
        }
        // the normal is unit and orthogonal to both tangents
        let (u, v) = (2.3, 0.4);
        let n = s.normal(u, v);
        assert!((n.length() - 1.0).abs() < 1e-12);
        let h = 1e-6;
        let (du, dv) = (
            (s.point(u + h, v) - s.point(u - h, v)) * (0.5 / h),
            (s.point(u, v + h) - s.point(u, v - h)) * (0.5 / h),
        );
        assert!(n.dot(du).abs() < 1e-5 && n.dot(dv).abs() < 1e-5);
    }
}
