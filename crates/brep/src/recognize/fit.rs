//! Planes, cylinders, cones, spheres and tori through points that lie on them: the corners of a
//! mesh made from a CAD solid lie on the solid's surfaces, so that the right surface is not the
//! best of many but the one that goes through them all.

use crate::geom::{Frame, Surface};
use nurbix_nurbs::Vec3;

/// A surface a group of triangles lies on.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum Kind {
    Plane {
        n: Vec3,
        o: Vec3,
    },
    Cylinder {
        o: Vec3,
        axis: Vec3,
        r: f64,
    },
    /// A point of the axis, the axis (the way the radius grows), the radius there, the half
    /// angle.
    Cone {
        o: Vec3,
        axis: Vec3,
        r: f64,
        semi: f64,
    },
    Sphere {
        c: Vec3,
        r: f64,
    },
    /// The centre, the axis, the radius of the middle circle and of the tube.
    Torus {
        c: Vec3,
        axis: Vec3,
        major: f64,
        minor: f64,
    },
}

pub(super) fn unit(v: Vec3) -> Vec3 {
    v * (1.0 / v.length().max(1e-300))
}

/// Two directions square to `axis` and to each other.
pub(super) fn across(axis: Vec3) -> (Vec3, Vec3) {
    let x = match axis.x.abs() < 0.9 {
        true => Vec3::new(1.0, 0.0, 0.0),
        false => Vec3::new(0.0, 1.0, 0.0),
    };
    let ex = unit(x - axis * x.dot(axis));
    (ex, axis.cross(ex))
}

pub(super) fn mean(points: &[Vec3]) -> Vec3 {
    let sum = points.iter().fold(Vec3::ZERO, |s, p| s + *p);
    sum * (1.0 / points.len().max(1) as f64)
}

/// The distance along `axis` from `o` to the foot of `p`, that from the axis, and the way out.
fn turned(o: Vec3, axis: Vec3, p: Vec3) -> (f64, f64, Vec3) {
    let rel = p - o;
    let z = rel.dot(axis);
    let out = rel - axis * z;
    let far = out.length();
    (z, far, out * (1.0 / far.max(1e-300)))
}

impl Kind {
    /// How far `p` is from the surface, more outside it (on the side its normal points to).
    pub(super) fn off(&self, p: Vec3) -> f64 {
        match *self {
            Kind::Plane { n, o } => (p - o).dot(n),
            Kind::Cylinder { o, axis, r } => turned(o, axis, p).1 - r,
            Kind::Cone { o, axis, r, semi } => {
                let (z, far, _) = turned(o, axis, p);
                (far - r) * semi.cos() - z * semi.sin()
            }
            Kind::Sphere { c, r } => (p - c).length() - r,
            Kind::Torus {
                c,
                axis,
                major,
                minor,
            } => {
                let (z, far, _) = turned(c, axis, p);
                (far - major).hypot(z) - minor
            }
        }
    }

    /// The surface's outward normal at the foot of `p`.
    pub(super) fn normal(&self, p: Vec3) -> Vec3 {
        match *self {
            Kind::Plane { n, .. } => n,
            Kind::Cylinder { o, axis, .. } => turned(o, axis, p).2,
            Kind::Cone { o, axis, semi, .. } => {
                turned(o, axis, p).2 * semi.cos() - axis * semi.sin()
            }
            Kind::Sphere { c, .. } => unit(p - c),
            Kind::Torus { c, axis, major, .. } => {
                let (z, far, out) = turned(c, axis, p);
                unit(out * (far - major) + axis * z)
            }
        }
    }

    /// The size of its section at `p` where that is not the same all over (on a cone), else 1.
    pub(super) fn girth(&self, p: Vec3) -> f64 {
        match *self {
            Kind::Cone { o, axis, .. } => turned(o, axis, p).1.max(1e-9),
            _ => 1.0,
        }
    }

    /// The axis it turns about: a point of it and its direction.
    pub(super) fn axis(&self) -> Option<(Vec3, Vec3)> {
        match *self {
            Kind::Cylinder { o, axis, .. } | Kind::Cone { o, axis, .. } => Some((o, axis)),
            Kind::Torus { c, axis, .. } => Some((c, axis)),
            _ => None,
        }
    }

    pub(super) fn is_plane(&self) -> bool {
        matches!(self, Kind::Plane { .. })
    }

    /// How many numbers tell it, and how simple it is among those that tell a face as well.
    pub(super) fn freedom(&self) -> usize {
        match self {
            Kind::Plane { .. } => 3,
            Kind::Cylinder { .. } => 5,
            Kind::Cone { .. } => 6,
            Kind::Sphere { .. } => 4,
            Kind::Torus { .. } => 7,
        }
    }

    /// The surface, its frame's x towards `x`; a ball's poles along `pole`.
    pub(super) fn surface(&self, x: Vec3, pole: Vec3) -> Surface {
        match *self {
            Kind::Plane { n, o } => Surface::Plane(Frame::new(o, n, x)),
            Kind::Cylinder { o, axis, r } => Surface::Cylinder {
                frame: Frame::new(o, axis, x),
                radius: r,
            },
            Kind::Cone { o, axis, r, semi } => Surface::Cone {
                frame: Frame::new(o, axis, x),
                radius: r,
                semi_angle: semi,
            },
            Kind::Sphere { c, r } => Surface::Sphere {
                frame: Frame::new(c, pole, x),
                radius: r,
            },
            Kind::Torus {
                c,
                axis,
                major,
                minor,
            } => Surface::Torus {
                frame: Frame::new(c, axis, x),
                major,
                minor,
            },
        }
    }

    /// The largest distance of any of `points` from it.
    pub(super) fn worst(&self, points: &[Vec3]) -> f64 {
        let off = points.iter().map(|p| self.off(*p).abs());
        off.fold(0.0, |a, b| if b.is_nan() { f64::MAX } else { a.max(b) })
    }

    /// The same surface told from the place on its axis beside `p`.
    fn beside(self, p: Vec3) -> Kind {
        match self {
            Kind::Plane { n, o } => Kind::Plane {
                n,
                o: p - n * (p - o).dot(n),
            },
            Kind::Cylinder { o, axis, r } => Kind::Cylinder {
                o: o + axis * (p - o).dot(axis),
                axis,
                r,
            },
            Kind::Cone { o, axis, r, semi } => {
                let z = (p - o).dot(axis);
                Kind::Cone {
                    o: o + axis * z,
                    axis,
                    r: r + z * semi.tan(),
                    semi,
                }
            }
            other => other,
        }
    }

    /// The surface moved by `x`, in the order [`Kind::slopes`] tells: lengths, and angles times
    /// `size`.
    fn moved(self, x: &[f64; 7], size: f64) -> Kind {
        let turn = |axis: Vec3, a: f64, b: f64| {
            let (e1, e2) = across(axis);
            unit(axis + (e1 * a + e2 * b).cross(axis) * (1.0 / size))
        };
        let slide = |axis: Vec3, a: f64, b: f64| {
            let (e1, e2) = across(axis);
            e1 * a + e2 * b
        };
        match self {
            Kind::Plane { n, o } => Kind::Plane {
                n: turn(n, x[1], x[2]),
                o: o + n * x[0],
            },
            Kind::Cylinder { o, axis, r } => Kind::Cylinder {
                o: o + slide(axis, x[0], x[1]),
                axis: turn(axis, x[2], x[3]),
                r: r + x[4],
            },
            Kind::Cone { o, axis, r, semi } => Kind::Cone {
                o: o + slide(axis, x[0], x[1]),
                axis: turn(axis, x[2], x[3]),
                r: r + x[4],
                semi: semi + x[5] / size,
            },
            Kind::Sphere { c, r } => Kind::Sphere {
                c: c + Vec3::new(x[0], x[1], x[2]),
                r: r + x[3],
            },
            Kind::Torus {
                c,
                axis,
                major,
                minor,
            } => Kind::Torus {
                c: c + slide(axis, x[0], x[1]) + axis * x[6],
                axis: turn(axis, x[2], x[3]),
                major: major + x[4],
                minor: minor + x[5],
            },
        }
    }

    /// How the distance of `p` changes with each of the numbers [`Kind::moved`] takes.
    fn slopes(&self, p: Vec3, size: f64) -> [f64; 7] {
        let n = self.normal(p);
        let mut row = [0.0; 7];
        let about = |o: Vec3, axis: Vec3, row: &mut [f64; 7], at: usize| {
            let (e1, e2) = across(axis);
            let arm = (p - o).cross(n) * (-1.0 / size);
            (row[at], row[at + 1]) = (arm.dot(e1), arm.dot(e2));
            (-n.dot(e1), -n.dot(e2))
        };
        match *self {
            Kind::Plane { n: axis, o } => {
                about(o, axis, &mut row, 1);
                row[0] = -1.0;
            }
            Kind::Cylinder { o, axis, .. } => {
                (row[0], row[1]) = about(o, axis, &mut row, 2);
                row[4] = -1.0;
            }
            Kind::Cone { o, axis, r, semi } => {
                (row[0], row[1]) = about(o, axis, &mut row, 2);
                let (z, far, _) = turned(o, axis, p);
                row[4] = -semi.cos();
                row[5] = (-(far - r) * semi.sin() - z * semi.cos()) / size;
            }
            Kind::Sphere { .. } => {
                (row[0], row[1], row[2]) = (-n.x, -n.y, -n.z);
                row[3] = -1.0;
            }
            Kind::Torus { c, axis, major, .. } => {
                (row[0], row[1]) = about(c, axis, &mut row, 2);
                let (z, far, _) = turned(c, axis, p);
                row[4] = -(far - major) / (far - major).hypot(z).max(1e-300);
                row[5] = -1.0;
                row[6] = -n.dot(axis);
            }
        }
        row
    }

    /// Whether it is a surface at all, and one that `size` of it is not all but flat.
    fn sound(&self, size: f64) -> bool {
        let far = 1e4 * size;
        let small = 1e-6 * size;
        match *self {
            Kind::Plane { n, .. } => n.length() > 0.5,
            Kind::Cylinder { r, .. } | Kind::Sphere { r, .. } => r > small && r < far,
            Kind::Cone { r, semi, .. } => {
                r.is_finite() && semi.abs() > 1e-5 && semi.abs() < 1.5706 && r.abs() < far
            }
            Kind::Torus { major, minor, .. } => {
                minor > small && minor < far && major > small && major < far
            }
        }
    }
}

/// The surface of revolution `kind` fitted to `points` with its axis along `axis`, through
/// `on` where that is given.
pub(super) fn with_axis(
    kind: Kind,
    points: &[Vec3],
    axis: Vec3,
    on: Option<Vec3>,
    tol: f64,
) -> Option<Kind> {
    let (_, was) = kind.axis()?;
    let axis = if was.dot(axis) < 0.0 { -axis } else { axis };
    let m = mean(points);
    let at = |o: Vec3| match on {
        Some(q) => q + axis * (o - q).dot(axis),
        None => o,
    };
    let start = match kind.beside(m) {
        Kind::Cylinder { o, r, .. } => Kind::Cylinder { o: at(o), axis, r },
        Kind::Cone { o, r, semi, .. } => Kind::Cone {
            o: at(o),
            axis,
            r,
            semi,
        },
        Kind::Torus {
            c, major, minor, ..
        } => Kind::Torus {
            c: at(c),
            axis,
            major,
            minor,
        },
        _ => return None,
    };
    let held: &[usize] = if on.is_some() { &[0, 1, 2, 3] } else { &[2, 3] };
    refined_but(start, points, tol, held)
}

/// `a x = b` for the first `n` numbers, by elimination with pivoting.
fn solved(mut a: [[f64; 7]; 7], mut b: [f64; 7], n: usize) -> Option<[f64; 7]> {
    for c in 0..n {
        let p = (c..n).max_by(|&i, &j| a[i][c].abs().total_cmp(&a[j][c].abs()))?;
        if a[p][c].abs() < 1e-300 {
            return None;
        }
        a.swap(c, p);
        b.swap(c, p);
        for r in c + 1..n {
            let f = a[r][c] / a[c][c];
            let pivot = a[c];
            for (x, y) in a[r].iter_mut().zip(pivot).skip(c) {
                *x -= f * y;
            }
            b[r] -= f * b[c];
        }
    }
    let mut x = [0.0; 7];
    for r in (0..n).rev() {
        let s: f64 = (r + 1..n).map(|k| a[r][k] * x[k]).sum();
        x[r] = (b[r] - s) / a[r][r];
    }
    x.iter().all(|v| v.is_finite()).then_some(x)
}

/// The surface of the kind of `start` that goes through `points` best (least squares, Levenberg
/// and Marquardt's steps from `start`). Given up where a few steps do not bring it near `tol`:
/// from a start near a surface that does go through them every step squares the error.
pub(super) fn refined(start: Kind, points: &[Vec3], tol: f64) -> Option<Kind> {
    refined_but(start, points, tol, &[])
}

/// As [`refined`], the numbers `held` (see [`Kind::moved`]) left as they are.
fn refined_but(start: Kind, points: &[Vec3], tol: f64, held: &[usize]) -> Option<Kind> {
    let m = mean(points);
    let size = points.iter().map(|p| (*p - m).length()).fold(0.0, f64::max);
    if size <= 0.0 || points.len() + held.len() < start.freedom() {
        return None;
    }
    let n = start.freedom();
    let sum = |k: &Kind| points.iter().map(|p| k.off(*p).powi(2)).sum::<f64>();
    let mut at = start.beside(m);
    let mut now = sum(&at);
    let floor = points.len() as f64 * (1e-15 * (size + m.length())).powi(2);
    let (mut damp, mut slow) = (1e-4, 0);
    let far = points.len() as f64 * (20.0 * tol).powi(2);
    for turn in 0..40 {
        if !now.is_finite() || turn == 6 && now > 100.0 * far || turn == 10 && now > far {
            return None;
        }
        if now <= floor {
            break;
        }
        let (mut a, mut b) = ([[0.0; 7]; 7], [0.0; 7]);
        for p in points {
            let (row, off) = (at.slopes(*p, size), at.off(*p));
            for i in 0..n {
                for j in 0..n {
                    a[i][j] += row[i] * row[j];
                }
                b[i] -= row[i] * off;
            }
        }
        for &i in held {
            a[i] = [0.0; 7];
            a.iter_mut().for_each(|row| row[i] = 0.0);
            b[i] = 0.0;
        }
        let largest = (0..n).map(|i| a[i][i]).fold(0.0, f64::max);
        let mut better = None;
        while damp < 1e6 {
            let mut damped = a;
            for (i, row) in damped.iter_mut().enumerate().take(n) {
                row[i] +=
                    damp * (a[i][i] + 1e-9 * largest) + f64::from(held.contains(&i)) * largest;
            }
            if let Some(x) = solved(damped, b, n) {
                let next = at.moved(&x, size).beside(m);
                let then = sum(&next);
                if then < now {
                    better = Some((next, then));
                    break;
                }
            }
            damp *= 8.0;
        }
        let Some((next, then)) = better else {
            break;
        };
        let little = now - then < 1e-6 * now;
        slow = if then > 0.5 * now { slow + 1 } else { 0 };
        if slow > 2 && then > far {
            return None;
        }
        (at, now) = (next, then);
        damp = (damp * 0.1).max(1e-14);
        if little {
            break;
        }
    }
    // (an axis the way the radius grows, a torus' radii as lengths)
    let at = match at {
        Kind::Cone { o, axis, r, semi } if semi < 0.0 => Kind::Cone {
            o,
            axis: -axis,
            r,
            semi: -semi,
        },
        other => other,
    };
    at.sound(size).then_some(at)
}

/// The circle best through `pts` (Kåsa: least squares of x² + y² + D x + E y + F): centre
/// and radius.
pub(super) fn circle_through(pts: &[[f64; 2]]) -> Option<([f64; 2], f64)> {
    let n = pts.len() as f64;
    let mid = pts.iter().fold([0.0; 2], |s, p| [s[0] + p[0], s[1] + p[1]]);
    let mid = [mid[0] / n, mid[1] / n];
    let (mut a, mut b) = ([[0.0; 7]; 7], [0.0; 7]);
    for p in pts {
        let (x, y) = (p[0] - mid[0], p[1] - mid[1]);
        let row = [x, y, 1.0];
        for i in 0..3 {
            for j in 0..3 {
                a[i][j] += row[i] * row[j];
            }
            b[i] -= row[i] * (x * x + y * y);
        }
    }
    let scale = a[0][0].max(a[1][1]);
    let x = solved(a, b, 3).filter(|_| scale > 0.0)?;
    let c = [-0.5 * x[0], -0.5 * x[1]];
    let r2 = c[0] * c[0] + c[1] * c[1] - x[2];
    (r2 > 0.0 && r2.is_finite()).then(|| ([c[0] + mid[0], c[1] + mid[1]], r2.sqrt()))
}

/// The sphere best through `pts`, likewise.
fn sphere_through(pts: &[Vec3]) -> Option<Kind> {
    let m = mean(pts);
    let (mut a, mut b) = ([[0.0; 7]; 7], [0.0; 7]);
    for p in pts {
        let q = *p - m;
        let row = [q.x, q.y, q.z, 1.0];
        for i in 0..4 {
            for j in 0..4 {
                a[i][j] += row[i] * row[j];
            }
            b[i] -= row[i] * q.dot(q);
        }
    }
    let x = solved(a, b, 4)?;
    let c = Vec3::new(x[0], x[1], x[2]) * -0.5;
    let r2 = c.dot(c) - x[3];
    (r2 > 0.0 && r2.is_finite()).then(|| Kind::Sphere {
        c: c + m,
        r: r2.sqrt(),
    })
}

/// The eigenvectors of the symmetric `m`, that of the smallest eigenvalue first, and the
/// eigenvalues (Jacobi's rotations).
pub(super) fn eigen<const N: usize>(mut a: [[f64; N]; N]) -> ([[f64; N]; N], [f64; N]) {
    let mut v = [[0.0; N]; N];
    for (i, row) in v.iter_mut().enumerate() {
        row[i] = 1.0;
    }
    let scale = a.iter().flatten().fold(1e-300f64, |m, x| m.max(x.abs()));
    for _ in 0..60 {
        let mut done = true;
        for p in 0..N {
            for q in p + 1..N {
                if a[p][q].abs() <= 1e-16 * scale {
                    continue;
                }
                done = false;
                let theta = 0.5 * (2.0 * a[p][q]).atan2(a[q][q] - a[p][p]);
                let (s, c) = theta.sin_cos();
                for row in &mut a {
                    let (x, y) = (row[p], row[q]);
                    (row[p], row[q]) = (c * x - s * y, s * x + c * y);
                }
                let (x, y) = (a[p], a[q]);
                for k in 0..N {
                    (a[p][k], a[q][k]) = (c * x[k] - s * y[k], s * x[k] + c * y[k]);
                }
                for row in &mut v {
                    let (x, y) = (row[p], row[q]);
                    (row[p], row[q]) = (c * x - s * y, s * x + c * y);
                }
            }
        }
        if done {
            break;
        }
    }
    let mut order: [usize; N] = std::array::from_fn(|i| i);
    order.sort_by(|&i, &j| a[i][i].total_cmp(&a[j][j]));
    (
        order.map(|k| std::array::from_fn(|i| v[i][k])),
        order.map(|k| a[k][k]),
    )
}

/// A triangle as the fits see it: its middle, its normal, its area.
#[derive(Clone, Copy)]
pub(super) struct Facet {
    pub(super) mid: Vec3,
    pub(super) n: Vec3,
    pub(super) area: f64,
}

/// The surface of revolution about `axis` through `q` whose outline is a line or a circle
/// through `points`.
fn about_axis(q: Vec3, axis: Vec3, points: &[Vec3]) -> [Option<Kind>; 2] {
    let outline: Vec<[f64; 2]> = (points.iter())
        .map(|p| turned(q, axis, *p))
        .map(|(z, far, _)| [z, far])
        .collect();
    let m = outline.len() as f64;
    let sum = (outline.iter()).fold([0.0; 2], |s, p| [s[0] + p[0], s[1] + p[1]]);
    let (mz, mr) = (sum[0] / m, sum[1] / m);
    let (mut szz, mut szr) = (0.0, 0.0);
    for [z, r] in &outline {
        szz += (z - mz) * (z - mz);
        szr += (z - mz) * (r - mr);
    }
    let cone = (szz > 0.0).then(|| Kind::Cone {
        o: q + axis * mz,
        axis,
        r: mr,
        semi: (szr / szz).atan(),
    });
    let torus = circle_through(&outline)
        .filter(|(c, _)| c[1] > 0.0)
        .map(|(c, r)| Kind::Torus {
            c: q + axis * c[0],
            axis,
            major: c[1],
            minor: r,
        });
    [cone, torus]
}

/// The cone about `axis` through `q` nearest to `points`.
pub(super) fn cone_about(q: Vec3, axis: Vec3, points: &[Vec3]) -> Option<Kind> {
    about_axis(q, axis, points)[0].map(|k| match k {
        Kind::Cone { o, axis, r, semi } if semi < 0.0 => Kind::Cone {
            o,
            axis: -axis,
            r,
            semi: -semi,
        },
        other => other,
    })
}

/// The point the normal lines of `facets` pass nearest to, seen along `axis`.
fn centre_along(facets: &[Facet], axis: Vec3) -> Option<Vec3> {
    let (e1, e2) = across(axis);
    let m = facets.iter().fold(Vec3::ZERO, |s, f| s + f.mid) * (1.0 / facets.len() as f64);
    let (mut a, mut b) = ([[0.0; 7]; 7], [0.0; 7]);
    for f in facets {
        let (n1, n2) = (f.n.dot(e1), f.n.dot(e2));
        let l = n1.hypot(n2);
        if l < 1e-6 {
            continue;
        }
        // (square to the line)
        let (s, t) = (-n2 / l, n1 / l);
        let rel = f.mid - m;
        let d = rel.dot(e1) * s + rel.dot(e2) * t;
        let row = [s, t];
        for i in 0..2 {
            for j in 0..2 {
                a[i][j] += f.area * row[i] * row[j];
            }
            b[i] += f.area * row[i] * d;
        }
    }
    let x = solved(a, b, 2)?;
    Some(m + e1 * x[0] + e2 * x[1])
}

fn vec(v: [f64; 3]) -> Vec3 {
    Vec3::new(v[0], v[1], v[2])
}

/// The simple surfaces (not tori) near those through `points`, the corners of `facets`: where
/// to start the fits from.
pub(super) fn simple_starts(facets: &[Facet], points: &[Vec3]) -> Vec<Kind> {
    let mut out = Vec::new();
    let total: f64 = facets.iter().map(|f| f.area).sum();
    let middle = facets.iter().fold(Vec3::ZERO, |s, f| s + f.n * f.area) * (1.0 / total);
    let moment = |about: Vec3| {
        let mut m = [[0.0; 3]; 3];
        for f in facets {
            let d = f.n - about;
            let d = [d.x, d.y, d.z];
            for i in 0..3 {
                for j in 0..3 {
                    m[i][j] += f.area * d[i] * d[j];
                }
            }
        }
        m
    };
    let axis = vec(eigen(moment(Vec3::ZERO)).0[0]);
    let (e1, e2) = across(axis);
    let flat: Vec<[f64; 2]> = points.iter().map(|p| [p.dot(e1), p.dot(e2)]).collect();
    if let Some((c, r)) = circle_through(&flat) {
        out.push(Kind::Cylinder {
            o: e1 * c[0] + e2 * c[1],
            axis,
            r,
        });
    }
    out.extend(sphere_through(points));
    let axis = vec(eigen(moment(middle)).0[0]);
    let cone = centre_along(facets, axis).and_then(|q| about_axis(q, axis, points)[0]);
    let off = |k: &Kind| points.iter().map(|p| k.off(*p).powi(2)).sum::<f64>();
    let cones = cone.into_iter().chain(cone_from_tip(facets, points));
    out.extend(cones.min_by(|a, b| off(a).total_cmp(&off(b))));
    out
}

/// A cone through `points` whose tip is where the planes of the `facets` meet: a flat from one
/// line of a cone to another goes through its tip, however wide it is.
fn cone_from_tip(facets: &[Facet], points: &[Vec3]) -> Option<Kind> {
    let m = mean(points);
    let (mut a, mut b) = ([[0.0; 7]; 7], [0.0; 7]);
    for f in facets {
        let n = [f.n.x, f.n.y, f.n.z];
        let at = f.n.dot(f.mid - m);
        for i in 0..3 {
            for j in 0..3 {
                a[i][j] += n[i] * n[j];
            }
            b[i] += n[i] * at;
        }
    }
    let x = solved(a, b, 3)?;
    let tip = m + Vec3::new(x[0], x[1], x[2]);
    // the lines from there to the corners are at one angle to the axis
    let lines: Vec<Vec3> = points.iter().map(|p| *p - tip).collect();
    if lines.iter().any(|l| l.length() <= 0.0) {
        return None;
    }
    let lines: Vec<Vec3> = lines.into_iter().map(unit).collect();
    let middle = mean(&lines);
    let mut moment = [[0.0; 3]; 3];
    for l in &lines {
        let d = [l.x - middle.x, l.y - middle.y, l.z - middle.z];
        for i in 0..3 {
            for j in 0..3 {
                moment[i][j] += d[i] * d[j];
            }
        }
    }
    let axis = vec(eigen(moment).0[0]);
    let axis = if axis.dot(middle) < 0.0 { -axis } else { axis };
    let semi = axis.dot(middle).clamp(-1.0, 1.0).acos();
    let o = tip + axis * (m - tip).dot(axis);
    (semi > 1e-4 && semi < 1.56).then(|| Kind::Cone {
        o,
        axis,
        r: (m - tip).dot(axis) * semi.tan(),
        semi,
    })
}

/// The tori near one through `points`, the corners of `facets`, the likeliest first.
pub(super) fn torus_starts(facets: &[Facet], points: &[Vec3]) -> Vec<Kind> {
    let mut out: Vec<Kind> = Vec::new();
    let m = mean(points);
    let size = points.iter().map(|p| (*p - m).length()).fold(0.0, f64::max);
    if size <= 0.0 {
        return out;
    }
    // the axis every normal line meets (H. Pottmann's line geometry: the line (d, w) meets the
    // line through p along n when d · (p × n) + w · n = 0)
    let mut a = [[0.0; 6]; 6];
    for f in facets {
        let p = (f.mid - m) * (1.0 / size);
        let arm = p.cross(f.n);
        let row = [arm.x, arm.y, arm.z, f.n.x, f.n.y, f.n.z];
        for i in 0..6 {
            for j in 0..6 {
                a[i][j] += f.area * row[i] * row[j];
            }
        }
    }
    let (ways, _) = eigen(a);
    for w in &ways[..2] {
        let (d, t) = (
            Vec3::new(w[0], w[1], w[2]),
            Vec3::new(w[3], w[4], w[5]) * size,
        );
        let l = d.length();
        if l > 1e-6 {
            let (d, t) = (d * (1.0 / l), t * (1.0 / l));
            out.extend(about_axis(m + d.cross(t), d, points)[1]);
        }
    }
    // from how the normals turn: the tube's circle lies in the plane of the normal and one of
    // the two directions of curvature, and the axis passes where the other's radius ends
    let total: f64 = facets.iter().map(|f| f.area).sum();
    let n = unit(facets.iter().fold(Vec3::ZERO, |s, f| s + f.n * f.area));
    let mid = facets.iter().fold(Vec3::ZERO, |s, f| s + f.mid * f.area) * (1.0 / total);
    let (e1, e2) = across(n);
    let (mut a, mut b) = ([[0.0; 7]; 7], [0.0; 7]);
    for f in facets {
        let (p, d) = (f.mid - mid, f.n * (1.0 / f.n.dot(n).max(0.1)));
        let (x, y) = (p.dot(e1), p.dot(e2));
        for (row, v) in [([x, y, 0.0], d.dot(e1)), ([0.0, x, y], d.dot(e2))] {
            for i in 0..3 {
                for j in 0..3 {
                    a[i][j] += f.area * row[i] * row[j];
                }
                b[i] += f.area * row[i] * v;
            }
        }
    }
    let Some(s) = solved(a, b, 3) else {
        return out;
    };
    let (ways, bends) = eigen([[s[0], s[1]], [s[1], s[2]]]);
    let ways = ways.map(|w| e1 * w[0] + e2 * w[1]);
    for (tube, round) in [(0, 1), (1, 0)] {
        if bends[tube].abs() * size < 1e-4 || bends[round].abs() * size < 1e-6 {
            continue;
        }
        let on_axis = mid - n * (1.0 / bends[round]);
        for lean in [0.0f64, 0.6, -0.6, 1.2, -1.2] {
            let axis = ways[tube] * lean.cos() + n * lean.sin();
            out.extend(about_axis(on_axis, axis, points)[1]);
        }
    }
    let mut out: Vec<(f64, Kind)> = (out.into_iter())
        .map(|k| (points.iter().map(|p| k.off(*p).powi(2)).sum(), k))
        .collect();
    out.sort_by(|a, b| a.0.total_cmp(&b.0));
    out.into_iter().map(|k| k.1).take(5).collect()
}
