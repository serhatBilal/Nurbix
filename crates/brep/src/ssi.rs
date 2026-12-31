//! Curves in which two surfaces meet, traced on the surfaces themselves (no triangles).
//!
//! Start points are found where one surface, sampled on a grid of its parameters, passes
//! from one side of the other to the other side; each is put on both surfaces by Newton
//! steps. From a start point the curve is marched both ways: a step along the direction
//! both surfaces share there (the cross product of their normals), then Newton steps back
//! onto both surfaces at that distance along. The step shortens where the curve turns and
//! lengthens where it runs straight, so the points lie within a chord tolerance of the
//! curve. A branch ends where it leaves one of the two parameter ranges (its last point on
//! that boundary), where it comes back to its start (a closed curve), or where the surfaces
//! touch (their normals in line: no direction to follow).
//!
//! The traced points are then given a curve: the exact line, circle or ellipse where a
//! plane cuts an analytic surface in one, else a cubic B-spline through the points, with as
//! few control points as keep it within the tolerance.

use crate::geom::{unwrap_near, Curve, Frame, Surface};
use crate::topo::{Edge, Face, Part};
use nurbix_nurbs::fit::{
    approximate_curve_within, interpolate_curve, interpolate_curve_ends, interpolate_curve_local,
};
use nurbix_nurbs::Vec3;
use std::f64::consts::{PI, TAU};
use std::sync::Arc;

/// A surface within a range of its parameters: `[u0, u1, v0, v1]`.
#[derive(Clone, Copy)]
pub struct Patch<'a> {
    pub surface: &'a Surface,
    pub range: [f64; 4],
}

/// A curve in which two surfaces meet.
#[derive(Clone, Debug)]
pub struct SsiCurve {
    /// The curve: an exact line, circle or ellipse where it is one, else a B-spline within
    /// the tolerance of the true curve.
    pub curve: Curve,
    /// Points of the true curve in order (within the chord tolerance of each other's
    /// chords), each on both surfaces.
    pub points: Vec<Vec3>,
    /// The stretch of `curve` the points cover: the parameters of the first and of the last
    /// (rising; a whole turn on for a closed circle or ellipse).
    pub range: (f64, f64),
    /// The parameters of each point on the first and on the second surface.
    pub uv_a: Vec<(f64, f64)>,
    pub uv_b: Vec<(f64, f64)>,
    /// Whether it comes back to its start.
    pub closed: bool,
    /// Whether an end is where the surfaces touch (their normals in line), with no way
    /// found on from there.
    pub singular: bool,
}

fn unit(v: Vec3) -> Vec3 {
    v * (1.0 / v.length().max(1e-300))
}

/// The solution of the `n × n` system `a x = b` (rows of `a`), or `None` when singular.
fn solve<const N: usize>(mut a: [[f64; N]; N], mut b: [f64; N]) -> Option<[f64; N]> {
    for col in 0..N {
        let pivot = (col..N).max_by(|&i, &j| a[i][col].abs().total_cmp(&a[j][col].abs()))?;
        if a[pivot][col].abs() < 1e-300 {
            return None;
        }
        a.swap(col, pivot);
        b.swap(col, pivot);
        let (top, below) = a.split_at_mut(col + 1);
        let pivot_row = &top[col];
        for (off, row) in below.iter_mut().enumerate() {
            let f = row[col] / pivot_row[col];
            for (x, p) in row.iter_mut().zip(pivot_row).skip(col) {
                *x -= f * p;
            }
            b[col + 1 + off] -= f * b[col];
        }
    }
    let mut x = [0.0; N];
    for row in (0..N).rev() {
        let s: f64 = (row + 1..N).map(|k| a[row][k] * x[k]).sum();
        x[row] = (b[row] - s) / a[row][row];
    }
    x.iter().all(|v| v.is_finite()).then_some(x)
}

/// A point of the curve: its place and its parameters on both surfaces.
#[derive(Clone, Copy, Debug)]
struct Hit {
    p: Vec3,
    a: (f64, f64),
    b: (f64, f64),
}

struct Tracer<'a> {
    a: Patch<'a>,
    b: Patch<'a>,
    /// How near both surfaces a point must lie.
    fine: f64,
    /// How far the chords of the traced points may stray from the curve.
    chord: f64,
    size: f64,
}

/// A parameter brought into its range when the surface is periodic that way (the range's
/// start to a period on).
fn into_range(x: f64, lo: f64, period: Option<f64>) -> f64 {
    match period {
        Some(p) => lo + (x - lo).rem_euclid(p),
        None => x,
    }
}

impl Tracer<'_> {
    /// Whether the parameters lie within the patch's range, with a slack of `slack` times
    /// its sides. A direction that is periodic and covered whole has no ends.
    fn within(patch: &Patch, (u, v): (f64, f64), slack: f64) -> bool {
        let [u0, u1, v0, v1] = patch.range;
        let whole = |per: Option<f64>, lo: f64, hi: f64| per.is_some_and(|p| hi - lo >= p - 1e-9);
        let (su, sv) = (slack * (u1 - u0), slack * (v1 - v0));
        (whole(patch.surface.period_u(), u0, u1) || (u >= u0 - su && u <= u1 + su))
            && (whole(patch.surface.period_v(), v0, v1) || (v >= v0 - sv && v <= v1 + sv))
    }

    /// Which of the points `place`, `n + 1` rows of as many on another patch, can end a stretch
    /// of the grid's lines that crosses `patch`: the distance to a plain surface changes by no
    /// more than the way gone, so that a few of them tell of most of the others.
    fn worth_asking(patch: &Patch, place: &[Vec3], n: usize) -> Vec<bool> {
        let far = |p: Vec3| match patch.surface {
            Surface::Plane(f) => (p - f.o).dot(f.z).abs(),
            Surface::Cylinder { frame, radius } => {
                let q = frame.local(p);
                (q.x.hypot(q.y) - radius).abs()
            }
            Surface::Sphere { frame, radius } => ((p - frame.o).length() - radius).abs(),
            Surface::Torus {
                frame,
                major,
                minor,
            } => {
                let q = frame.local(p);
                let off = |to: f64| ((q.x.hypot(q.y) - to).hypot(q.z) - minor).abs();
                // (a barrel's side is the tube seen from across the axis)
                off(*major).min(off(-major))
            }
            _ => 0.0,
        };
        let plain = matches!(
            patch.surface,
            Surface::Plane(_)
                | Surface::Cylinder { .. }
                | Surface::Sphere { .. }
                | Surface::Torus { .. }
        );
        if !plain {
            return vec![true; place.len()];
        }
        const STEP: usize = 4;
        let at = |i: usize, j: usize| i * (n + 1) + j;
        // (the last row and column stand for those left over)
        let coarse = |i: usize| (i / STEP * STEP).min(n);
        let known: Vec<f64> = (0..place.len())
            .map(|k| {
                let (i, j) = (k / (n + 1), k % (n + 1));
                match (coarse(i), coarse(j)) == (i, j) {
                    true => far(place[k]),
                    false => 0.0,
                }
            })
            .collect();
        // no nearer than this, and on the side that corner of its block is on
        let least: Vec<f64> = (0..place.len())
            .map(|k| {
                let (i, j) = (coarse(k / (n + 1)), coarse(k % (n + 1)));
                let c = at(i, j);
                known[c] - (place[k] - place[c]).length()
            })
            .collect();
        let mut asked = vec![false; place.len()];
        for i in 0..=n {
            for j in 0..=n {
                for (i2, j2) in [(i + 1, j), (i, j + 1)] {
                    if i2 > n || j2 > n {
                        continue;
                    }
                    let (k, l) = (at(i, j), at(i2, j2));
                    // (neither can be zero between them: they are on one side too)
                    let way = 1.6 * (place[l] - place[k]).length();
                    if least[k].min(least[l]) <= way {
                        (asked[k], asked[l]) = (true, true);
                    }
                }
            }
        }
        asked
    }

    /// The parameters as the patch has them: a periodic direction counted from the range's
    /// start.
    fn wrapped(patch: &Patch, (u, v): (f64, f64)) -> (f64, f64) {
        let [u0, _, v0, _] = patch.range;
        (
            into_range(u, u0, patch.surface.period_u()),
            into_range(v, v0, patch.surface.period_v()),
        )
    }

    /// Newton onto both surfaces from near them: the smallest change of the four parameters
    /// that brings the two points together.
    fn onto_both(&self, mut a: (f64, f64), mut b: (f64, f64)) -> Option<Hit> {
        for _ in 0..40 {
            let da = self.a.surface.derivs2(a.0, a.1);
            let db = self.b.surface.derivs2(b.0, b.1);
            let f = da[0] - db[0];
            if f.length() <= self.fine {
                return Some(Hit {
                    p: (da[0] + db[0]) * 0.5,
                    a,
                    b,
                });
            }
            // J = [Au Av −Bs −Bt]; the step is −Jᵀ (J Jᵀ)⁻¹ F
            let cols = [da[1], da[2], db[1] * -1.0, db[2] * -1.0];
            let mut jjt = [[0.0; 3]; 3];
            let comp = |v: Vec3, k: usize| [v.x, v.y, v.z][k];
            for (r, row) in jjt.iter_mut().enumerate() {
                for (c, e) in row.iter_mut().enumerate() {
                    *e = cols.iter().map(|col| comp(*col, r) * comp(*col, c)).sum();
                }
                row[r] += 1e-14 * (1.0 + row[r]);
            }
            let y = solve(jjt, [-f.x, -f.y, -f.z])?;
            let yv = Vec3::new(y[0], y[1], y[2]);
            let d: Vec<f64> = cols.iter().map(|col| col.dot(yv)).collect();
            a = (a.0 + d[0], a.1 + d[1]);
            b = (b.0 + d[2], b.1 + d[3]);
            if ![a.0, a.1, b.0, b.1].iter().all(|x| x.is_finite()) {
                return None;
            }
        }
        None
    }

    /// The direction both surfaces share at a point of the curve, and how firmly they cross
    /// there (the sine of the angle between their normals).
    fn tangent(&self, h: &Hit) -> (Vec3, f64) {
        let t = self
            .a
            .surface
            .normal(h.a.0, h.a.1)
            .cross(self.b.surface.normal(h.b.0, h.b.1));
        (unit(t), t.length())
    }

    /// The point of the curve the distance `step` along `dir` from `from`: Newton on the two
    /// surfaces meeting and the point lying that far along.
    fn step(&self, from: &Hit, dir: Vec3, step: f64) -> Option<Hit> {
        let target = from.p + dir * step;
        // first guess: each surface's parameters moved along its tangent plane
        let guess = |s: &Surface, (u, v): (f64, f64)| {
            let d = s.derivs2(u, v);
            let (e, f, g) = (d[1].dot(d[1]), d[1].dot(d[2]), d[2].dot(d[2]));
            let (r1, r2) = (d[1].dot(dir * step), d[2].dot(dir * step));
            let det = e * g - f * f;
            if det.abs() < 1e-300 {
                return (u, v);
            }
            (u + (g * r1 - f * r2) / det, v + (e * r2 - f * r1) / det)
        };
        let (mut a, mut b) = (guess(self.a.surface, from.a), guess(self.b.surface, from.b));
        for _ in 0..30 {
            let da = self.a.surface.derivs2(a.0, a.1);
            let db = self.b.surface.derivs2(b.0, b.1);
            let f = da[0] - db[0];
            let along = (da[0] - target).dot(dir);
            if f.length() <= self.fine && along.abs() <= self.fine {
                return Some(Hit {
                    p: (da[0] + db[0]) * 0.5,
                    a,
                    b,
                });
            }
            let m = [
                [da[1].x, da[2].x, -db[1].x, -db[2].x],
                [da[1].y, da[2].y, -db[1].y, -db[2].y],
                [da[1].z, da[2].z, -db[1].z, -db[2].z],
                [da[1].dot(dir), da[2].dot(dir), 0.0, 0.0],
            ];
            let d = solve(m, [-f.x, -f.y, -f.z, -along])?;
            a = (a.0 + d[0], a.1 + d[1]);
            b = (b.0 + d[2], b.1 + d[3]);
            if ![a.0, a.1, b.0, b.1].iter().all(|x| x.is_finite()) {
                return None;
            }
        }
        None
    }

    /// March from `start` along `sign` times the shared direction. Gives the points after
    /// the start, and how it ended.
    fn march(&self, start: &Hit, sign: f64) -> (Vec<Hit>, End) {
        let mut out: Vec<Hit> = Vec::new();
        let mut at = *start;
        let (mut dir, firm) = self.tangent(&at);
        if firm < 1e-7 {
            return (out, End::Touch);
        }
        dir = dir * sign;
        let (h_max, h_min) = (self.size / 24.0, self.size * 1e-7);
        let h0 = self.size / 200.0;
        let mut h = h0;
        let mut jumps = 0;
        for _ in 0..200_000 {
            nurbix_nurbs::work::checkpoint();
            let (next, jumped) = match self.step(&at, dir, h) {
                Some(next) => (next, false),
                None => {
                    h *= 0.5;
                    if h >= h_min {
                        continue;
                    }
                    // no way on by small steps: the surfaces touch just ahead. The curve
                    // may go on beyond (two curves crossing there): a longer step straight
                    // over, taken when it lands on a curve that runs the same way.
                    let over = [0.5, 1.0, 2.0, 4.0].into_iter().find_map(|k| {
                        let hit = self.step(&at, dir, k * h0)?;
                        let (t, firm) = self.tangent(&hit);
                        (firm > 1e-6 && t.dot(dir).abs() > 0.95).then_some(hit)
                    });
                    match over {
                        Some(hit) if jumps < 8 => {
                            jumps += 1;
                            h = 0.25 * h0;
                            (hit, true)
                        }
                        _ => return (out, End::Touch),
                    }
                }
            };
            let (t, firm) = self.tangent(&next);
            let t = if t.dot(dir) >= 0.0 { t } else { t * -1.0 };
            // the chord's distance from the curve is about h × turn / 8
            let turn = t.cross(dir).length().asin().abs();
            if !jumped && (turn > 0.25 || h * turn / 8.0 > self.chord) && h > h_min * 4.0 {
                h *= 0.5;
                continue;
            }
            // out of a range: the last point is on that boundary
            let inside =
                |hit: &Hit| Self::within(&self.a, hit.a, 0.0) && Self::within(&self.b, hit.b, 0.0);
            if !inside(&next) {
                let (mut lo, mut hi) = (0.0, h);
                let mut edge = None;
                for _ in 0..50 {
                    let mid = 0.5 * (lo + hi);
                    match self.step(&at, dir, mid) {
                        Some(m) if inside(&m) => {
                            lo = mid;
                            edge = Some(m);
                        }
                        _ => hi = mid,
                    }
                    if hi - lo < self.fine {
                        break;
                    }
                }
                if let Some(e) = edge {
                    if (e.p - at.p).length() > self.fine {
                        out.push(e);
                    }
                }
                return (out, End::Boundary);
            }
            // the start lies on this step: back where it began, closed
            if !out.is_empty() {
                let d = next.p - at.p;
                let along = (start.p - at.p).dot(d) / d.dot(d).max(1e-300);
                let off = (start.p - (at.p + d * along)).length();
                if along > 0.0 && along <= 1.0 && off <= 4.0 * self.chord + 1e-9 * self.size {
                    return (out, End::Closed);
                }
            }
            out.push(next);
            if firm < 1e-7 {
                return (out, End::Touch);
            }
            at = next;
            dir = t;
            if turn < 0.08 && h * turn / 8.0 < 0.25 * self.chord {
                h = (h * 1.6).min(h_max);
            }
        }
        (out, End::Boundary)
    }
}

#[derive(Clone, Copy, PartialEq, Debug)]
enum End {
    Boundary,
    Closed,
    Touch,
}

/// The distance from `q` to the polyline `pts`.
fn distance_to(pts: &[Vec3], q: Vec3) -> f64 {
    pts.windows(2)
        .map(|w| {
            let d = w[1] - w[0];
            let t = ((q - w[0]).dot(d) / d.dot(d).max(1e-300)).clamp(0.0, 1.0);
            (q - (w[0] + d * t)).length()
        })
        .fold(f64::MAX, f64::min)
}

/// Open branches that run over each other for a stretch, the one ending and the other beginning on
/// it, made one (followed from two points, where the surfaces all but touch each stopped short).
/// `near`: how near counts as on it; `least`: the least such stretch.
fn joined(mut curves: Vec<Branch>, near: f64, least: f64) -> Vec<Branch> {
    let line = |b: &Branch| -> Vec<Vec3> { b.0.iter().map(|h| h.p).collect() };
    // how much of `x` at its start is left before `y` begins, the rest of it all on `y`
    let before = |x: &[Vec3], y: &[Vec3]| -> Option<usize> {
        let on = x.iter().rev().take_while(|p| distance_to(y, **p) <= near);
        let kept = x.len() - on.count();
        let over: f64 = (x[kept..].windows(2).map(|w| (w[1] - w[0]).length())).sum();
        // (there and not further on, from where it would run back)
        let begins = || kept > 0 && distance_to(&x[kept - 1..=kept], y[0]) <= near;
        (over > least && begins()).then_some(kept)
    };
    let pair = |curves: &[Branch]| -> Option<(usize, usize, Branch)> {
        for i in 0..curves.len() {
            for j in (0..curves.len()).filter(|j| *j != i) {
                let (a, b) = (&curves[i], &curves[j]);
                if a.1 || b.1 {
                    continue;
                }
                for (back_a, back_b) in [(false, false), (false, true), (true, false)] {
                    let turned = |c: &Branch, back: bool| {
                        let mut c = c.clone();
                        if back {
                            c.0.reverse();
                        }
                        c
                    };
                    let (mut x, y) = (turned(a, back_a), turned(b, back_b));
                    let Some(kept) = before(&line(&x), &line(&y)) else {
                        continue;
                    };
                    x.0.truncate(kept);
                    x.0.extend(y.0);
                    return Some((i, j, (x.0, false, x.2 || y.2)));
                }
            }
        }
        None
    };
    while let Some((i, j, one)) = pair(&curves) {
        curves[i] = one;
        curves.remove(j);
    }
    curves
}

/// The planes the crossing of two curved surfaces may lie in: square to the axis where both
/// turn about one, for two cylinders of one radius whose axes meet, the two planes that
/// halve the angles between them (where the pipes cross in ellipses), and for two cylinders
/// side by side or two spheres the plane they share across the line of their centres (they
/// cross in lines, or in a circle).
fn flats(pts: &[Vec3], a: &Surface, b: &Surface, tol: f64) -> Vec<Frame> {
    let axis = |s: &Surface| match s {
        Surface::Cylinder { frame, .. }
        | Surface::Cone { frame, .. }
        | Surface::Torus { frame, .. } => Some((frame.o, unit(frame.z))),
        _ => None,
    };
    // a frame's origin off the line through `o` along `d`
    let from = |p: Vec3, o: Vec3, d: Vec3| (p - o).cross(d).length();
    let square = |o: Vec3, z: Vec3| Frame::new(pts[0], z, pts[0] - o);
    // across the way from one centre to the other, where the two circles cross
    let shared = |o: Vec3, q: f64, p: Vec3, r: f64| {
        let d = p - o;
        let l = d.length();
        if l <= 1e-9 * (q + r) {
            return Vec::new();
        }
        let x = (l * l + q * q - r * r) / (2.0 * l);
        let z = d * (1.0 / l);
        vec![Frame::new(o + z * x, z, pts[0] - o)]
    };
    match (a, b, axis(a), axis(b)) {
        (
            Surface::Sphere {
                frame: f,
                radius: q,
            },
            Surface::Sphere {
                frame: g,
                radius: r,
            },
            ..,
        ) => shared(f.o, *q, g.o, *r),
        (Surface::Sphere { frame, .. }, _, None, Some((o, d)))
        | (_, Surface::Sphere { frame, .. }, Some((o, d)), None) => {
            match from(frame.o, o, d) <= 1e-9 * (1.0 + (frame.o - o).length()) {
                true => vec![square(o, d)],
                false => Vec::new(),
            }
        }
        (_, _, Some((o, d)), Some((p, e))) => {
            let across = d.cross(e);
            if across.length() < 1e-9 {
                return match from(p, o, d) <= 1e-9 * (1.0 + (p - o).length()) {
                    true => vec![square(o, d)],
                    false => match (a, b) {
                        (
                            Surface::Cylinder { radius: q, .. },
                            Surface::Cylinder { radius: r, .. },
                        ) => shared(o, *q, p - d * (p - o).dot(d), *r),
                        _ => Vec::new(),
                    },
                };
            }
            let (Surface::Cylinder { radius: q, .. }, Surface::Cylinder { radius: r, .. }) = (a, b)
            else {
                return Vec::new();
            };
            if (q - r).abs() > tol || (p - o).dot(unit(across)).abs() > tol {
                return Vec::new();
            }
            // where the axes meet
            let t = (p - o).cross(e).dot(across) / across.dot(across);
            let c = o + d * t;
            [d + e, d - e]
                .into_iter()
                .map(|z| Frame::new(c, unit(z), across))
                .collect()
        }
        _ => Vec::new(),
    }
}

/// The exact line, circle or ellipse through the traced points, when the surfaces meet in
/// one: two equal cylinders whose axes meet, two cylinders side by side, two spheres, two
/// surfaces about one axis, two planes, a plane with a sphere or a cylinder, a plane square to the axis of a
/// cone or a torus, a plane through the axis of a torus.
fn conic(pts: &[Vec3], a: &Surface, b: &Surface, tol: f64) -> Option<Curve> {
    let (plane, other) = match (a, b) {
        (Surface::Plane(f), o) | (o, Surface::Plane(f)) => (f, o),
        _ => {
            let on = |f: Frame| conic(pts, &Surface::Plane(f), a, tol);
            return flats(pts, a, b, tol).into_iter().find_map(on);
        }
    };
    let n = unit(plane.z);
    let fits = |c: &Curve| {
        pts.iter()
            .all(|p| (c.point(c.inverse(*p)) - *p).length() <= tol)
    };
    let (first, last) = (pts[0], pts[pts.len() - 1]);
    // the plane's normal, or against it: the way the points run round `c`, all of them together
    // (the first two may lie next to each other, the first moved to a vertex past the second)
    let turning = |c: Vec3| {
        let angle: f64 = pts
            .windows(2)
            .map(|w| {
                let (p, q) = (w[0] - c, w[1] - c);
                p.cross(q).dot(n).atan2(p.dot(q))
            })
            .sum();
        if angle >= 0.0 {
            n
        } else {
            n * -1.0
        }
    };
    let made = match other {
        Surface::Plane(g) => {
            let d = n.cross(unit(g.z));
            (d.length() > 1e-9).then(|| {
                let d = unit(d);
                Curve::Line {
                    o: first,
                    dir: if (last - first).dot(d) >= 0.0 {
                        d
                    } else {
                        d * -1.0
                    },
                }
            })?
        }
        Surface::Sphere { frame, radius } => {
            let h = (frame.o - plane.o).dot(n);
            let r2 = radius * radius - h * h;
            if r2 <= 0.0 {
                return None;
            }
            let c = frame.o - n * h;
            let z = turning(c);
            Curve::Circle {
                frame: Frame::new(c, z, first - c),
                radius: r2.sqrt(),
            }
        }
        Surface::Cylinder { frame, radius } => {
            let axis = unit(frame.z);
            let cos = n.dot(axis);
            if cos.abs() < 1e-9 {
                // along the axis: a line of the cylinder
                Curve::Line {
                    o: first,
                    dir: if (last - first).dot(axis) >= 0.0 {
                        axis
                    } else {
                        axis * -1.0
                    },
                }
            } else {
                // where the axis meets the plane; square to the axis a circle, else an
                // ellipse whose long axis lies down the slope
                let c = frame.o + axis * ((plane.o - frame.o).dot(n) / cos);
                let z = turning(c);
                let down = axis - n * cos;
                if down.length() < 1e-9 {
                    Curve::Circle {
                        frame: Frame::new(c, z, first - c),
                        radius: *radius,
                    }
                } else {
                    Curve::Ellipse {
                        frame: Frame::new(c, z, down),
                        a: radius / cos.abs(),
                        b: *radius,
                    }
                }
            }
        }
        Surface::Cone { frame, .. } => {
            // square to the axis: a circle about it
            let axis = unit(frame.z);
            let cos = n.dot(axis);
            if n.cross(axis).length() > 1e-9 {
                return None;
            }
            let c = frame.o + axis * ((plane.o - frame.o).dot(n) / cos);
            let radius = (first - c).length();
            if radius < tol {
                return None;
            }
            Curve::Circle {
                frame: Frame::new(c, turning(c), first - c),
                radius,
            }
        }
        Surface::Torus {
            frame,
            major,
            minor,
        } => {
            let axis = unit(frame.z);
            let (c, radius) = if n.cross(axis).length() <= 1e-9 {
                // square to the axis at the height h: the circles R ± √(r² − h²), of which
                // the one the points lie on
                let h = (plane.o - frame.o).dot(axis);
                let w2 = minor * minor - h * h;
                if w2 <= 0.0 {
                    return None;
                }
                let c = frame.o + axis * h;
                let at = (first - c).length();
                let radius = [major - w2.sqrt(), major + w2.sqrt()]
                    .into_iter()
                    .min_by(|x, y| (x - at).abs().total_cmp(&(y - at).abs()))?;
                (c, radius)
            } else if n.dot(axis).abs() <= 1e-9 && (frame.o - plane.o).dot(n).abs() <= tol {
                // through the axis: the tube's circle on the points' side
                let out = unit(n.cross(axis));
                let side = if (first - frame.o).dot(out) >= 0.0 {
                    1.0
                } else {
                    -1.0
                };
                (frame.o + out * (major * side), *minor)
            } else {
                return None;
            };
            if radius < tol {
                return None;
            }
            Curve::Circle {
                frame: Frame::new(c, turning(c), first - c),
                radius,
            }
        }
        _ => return None,
    };
    fits(&made).then_some(made)
}

/// A tracer for the patches `a` and `b`, with the chord tolerance `tol`.
fn tracer<'a>(a: Patch<'a>, b: Patch<'a>, tol: f64) -> Tracer<'a> {
    let corners = |p: &Patch| {
        let [u0, u1, v0, v1] = p.range;
        [
            (u0, v0),
            (u1, v0),
            (u0, v1),
            (u1, v1),
            (0.5 * (u0 + u1), 0.5 * (v0 + v1)),
        ]
        .map(|(u, v)| p.surface.point(u, v))
    };
    let pts: Vec<Vec3> = corners(&a).into_iter().chain(corners(&b)).collect();
    let size = pts
        .iter()
        .flat_map(|p| pts.iter().map(move |q| (*p - *q).length()))
        .fold(0.0, f64::max)
        .max(1e-9);
    Tracer {
        a,
        b,
        fine: (tol * 1e-6).max(1e-12 * size),
        chord: tol,
        size,
    }
}

/// A traced branch: its points in order, whether it comes back to its start (the last
/// point then the first again), whether it ends where the surfaces touch.
type Branch = (Vec<Hit>, bool, bool);

impl Tracer<'_> {
    /// Every branch of the curves in which the patches meet, the patches sampled `grid`
    /// times each way for start points.
    fn trace(&self, grid: usize) -> Vec<Branch> {
        let tr = self;
        // start points: where one patch's grid passes through the other surface
        let mut seeds: Vec<Hit> = Vec::new();
        let n = grid.max(4);
        for (own, other, swapped) in [(&tr.a, &tr.b, false), (&tr.b, &tr.a, true)] {
            let [u0, u1, v0, v1] = own.range;
            let at = |i: usize, j: usize| {
                (
                    u0 + (u1 - u0) * i as f64 / n as f64,
                    v0 + (v1 - v0) * j as f64 / n as f64,
                )
            };
            // a point's side of the other surface (how far it is from it), its foot there, and
            // how fast that distance changes with each parameter
            type Side = (f64, (f64, f64), [f64; 2]);
            let side_at = |(u, v): (f64, f64), hint: Option<(f64, f64)>| -> Side {
                let d = own.surface.derivs2(u, v);
                let foot = Tracer::wrapped(other, other.surface.inverse(d[0], hint));
                let q = other.surface.point(foot.0, foot.1);
                let m = other.surface.normal(foot.0, foot.1);
                ((d[0] - q).dot(m), foot, [d[1].dot(m), d[2].dot(m)])
            };
            let place: Vec<Vec3> = (0..(n + 1) * (n + 1))
                .map(|k| at(k / (n + 1), k % (n + 1)))
                .map(|(u, v)| own.surface.point(u, v))
                .collect();
            let asked = Tracer::worth_asking(other, &place, n);
            let mut side: Vec<Option<Side>> = Vec::with_capacity((n + 1) * (n + 1));
            for i in 0..=n {
                let mut hint = None;
                for j in 0..=n {
                    if !asked[i * (n + 1) + j] {
                        side.push(None);
                        continue;
                    }
                    let here = side_at(at(i, j), hint);
                    hint = Some(here.1);
                    // (a foot far outside the other patch says nothing of its side)
                    side.push(Tracer::within(other, here.1, 0.5).then_some(here));
                }
            }
            for i in 0..=n {
                for j in 0..=n {
                    for (i2, j2) in [(i + 1, j), (i, j + 1)] {
                        if i2 > n || j2 > n {
                            continue;
                        }
                        let (k, k2) = (i * (n + 1) + j, i2 * (n + 1) + j2);
                        let (Some(s0), Some(s1)) = (side[k], side[k2]) else {
                            continue;
                        };
                        let ((ua, va), (ub, vb)) = (at(i, j), at(i2, j2));
                        let on_own = |t: f64| (ua + (ub - ua) * t, va + (vb - va) * t);
                        let slope = |s: &Side| s.2[0] * (ub - ua) + s.2[1] * (vb - va);
                        // the stretches of the grid line with one crossing each
                        let mut spans: Vec<((f64, Side), (f64, Side))> = Vec::new();
                        if (s0.0 > 0.0) != (s1.0 > 0.0) {
                            spans.push(((0.0, s0), (1.0, s1)));
                        } else {
                            // both ends on one side, and nearer to the other surface between
                            // them: it may reach through there and back (a thin body across
                            // a long one, between two points of the grid). The distance
                            // changes by no more than the way gone.
                            let sign = if s0.0 > 0.0 { 1.0 } else { -1.0 };
                            let way = 1.6 * (place[k2] - place[k]).length();
                            if s0.0.abs() + s1.0.abs() < way
                                && slope(&s0) * sign < 0.0
                                && slope(&s1) * sign > 0.0
                            {
                                let (mut lo, mut hi, mut hint) = (0.0, 1.0, s0.1);
                                for _ in 0..24 {
                                    let mid = 0.5 * (lo + hi);
                                    let m = side_at(on_own(mid), Some(hint));
                                    hint = m.1;
                                    if (m.0 > 0.0) != (s0.0 > 0.0) {
                                        spans.push(((0.0, s0), (mid, m)));
                                        spans.push(((mid, m), (1.0, s1)));
                                        break;
                                    }
                                    if slope(&m) * sign < 0.0 {
                                        lo = mid;
                                    } else {
                                        hi = mid;
                                    }
                                }
                            }
                        }
                        // the crossing itself: guessed in a straight line between points far
                        // apart, it can lie nearer to another curve than its own
                        let crossing =
                            |((mut ta, mut a), (mut tb, mut b)): ((f64, Side), (f64, Side)),
                             near: f64|
                             -> Option<Hit> {
                                let span = (a.0 - b.0).abs();
                                let mut t = ta + (tb - ta) * a.0 / (a.0 - b.0);
                                let mut foot = a.1;
                                for k in 0..80 {
                                    let m = side_at(on_own(t), Some(foot));
                                    foot = m.1;
                                    if m.0.abs() <= near * span {
                                        break;
                                    }
                                    if (m.0 > 0.0) == (a.0 > 0.0) {
                                        (ta, a) = (t, m);
                                    } else {
                                        (tb, b) = (t, m);
                                    }
                                    // (every other time halved: it closes in from both ends)
                                    t = if k % 2 == 0 {
                                        0.5 * (ta + tb)
                                    } else {
                                        ta + (tb - ta) * a.0 / (a.0 - b.0)
                                    };
                                }
                                let own_uv = on_own(t);
                                let mut h = if swapped {
                                    tr.onto_both(foot, own_uv)
                                } else {
                                    tr.onto_both(own_uv, foot)
                                }?;
                                h.a = Tracer::wrapped(&tr.a, h.a);
                                h.b = Tracer::wrapped(&tr.b, h.b);
                                Some(h)
                            };
                        let within = |h: &Hit, slack: f64| {
                            Tracer::within(&tr.a, h.a, slack) && Tracer::within(&tr.b, h.b, slack)
                        };
                        // (on a patch's own border the point is taken right there: from beside it
                        // the curve may be met just outside, and a short one across the patch's
                        // corner has no other)
                        for span in spans {
                            let hit = crossing(span, 1e-3).filter(|h| within(h, 0.01));
                            seeds.extend(match hit {
                                Some(h) if !within(&h, 1e-9) => {
                                    crossing(span, 1e-12).filter(|h| within(h, 1e-9))
                                }
                                hit => hit,
                            });
                        }
                    }
                }
            }
        }
        tr.follow(seeds)
    }

    /// The branches through the points `at` (near the curves), and no others.
    fn through(&self, at: &[Vec3]) -> Vec<Branch> {
        let foot = |patch: &Patch, p: Vec3| Tracer::wrapped(patch, patch.surface.inverse(p, None));
        let hit = |p: &Vec3| self.onto_both(foot(&self.a, *p), foot(&self.b, *p));
        self.follow(at.iter().filter_map(hit).collect())
    }

    /// The branches through the points `seeds` of the curves, each once.
    fn follow(&self, seeds: Vec<Hit>) -> Vec<Branch> {
        let tr = self;
        let (tol, size) = (self.chord, self.size);
        let mut curves: Vec<Branch> = Vec::new();
        let mut lines: Vec<Vec<Vec3>> = Vec::new();
        for seed in seeds {
            nurbix_nurbs::work::checkpoint();
            // on a curve traced already
            if lines
                .iter()
                .any(|l| distance_to(l, seed.p) <= 8.0 * tol + 1e-9 * size)
            {
                continue;
            }
            let (ahead, end) = tr.march(&seed, 1.0);
            let mut hits: Vec<Hit> = Vec::new();
            let mut singular = end == End::Touch;
            let closed = end == End::Closed;
            if !closed {
                let (behind, end) = tr.march(&seed, -1.0);
                singular |= end == End::Touch;
                hits.extend(behind.into_iter().rev());
            }
            hits.push(seed);
            hits.extend(ahead);
            if closed {
                // the last point is less than a step short of the start: the start ends the
                // curve (in place of a last point that all but reached it)
                let n = hits.len();
                if n > 2
                    && (hits[n - 1].p - hits[0].p).length()
                        < 0.1 * (hits[n - 1].p - hits[n - 2].p).length()
                {
                    hits.pop();
                }
                hits.push(hits[0]);
            }
            if hits.len() < 2 {
                continue;
            }
            // a curve traced already, again (from a start just past where that one left the
            // patch, within the patch's range but not its face): all but a sliver of it on
            // that curve
            let on_earlier = |p: Vec3| {
                lines
                    .iter()
                    .any(|l| distance_to(l, p) <= 8.0 * tol + 1e-9 * size)
            };
            let on: Vec<bool> = hits.iter().map(|h| on_earlier(h.p)).collect();
            let (mut length, mut off) = (0.0, 0.0);
            for w in 0..hits.len() - 1 {
                let d = (hits[w + 1].p - hits[w].p).length();
                length += d;
                if !(on[w] && on[w + 1]) {
                    off += d;
                }
            }
            if off <= 0.05 * length {
                continue;
            }
            let line: Vec<Vec3> = hits.iter().map(|h| h.p).collect();
            // and the other way round: earlier ones that are stretches of this one (they
            // stopped where the surfaces touch, this one came through)
            let mut k = 0;
            while k < lines.len() {
                if lines[k]
                    .iter()
                    .all(|p| distance_to(&line, *p) <= 8.0 * tol + 1e-9 * size)
                {
                    lines.remove(k);
                    curves.remove(k);
                } else {
                    k += 1;
                }
            }
            lines.push(line);
            curves.push((hits, closed, singular));
        }
        joined(
            curves,
            8.0 * tol + 1e-9 * size,
            (1e-4 * size).max(100.0 * tol),
        )
    }

    /// The curve of a run of traced points.
    fn finish(&self, hits: &[Hit], closed: bool, singular: bool) -> Option<SsiCurve> {
        let (tr, tol, size) = (self, self.chord, self.size);
        if hits.len() < 2 {
            return None;
        }
        let points: Vec<Vec3> = hits.iter().map(|h| h.p).collect();
        let length: f64 = points.windows(2).map(|w| (w[1] - w[0]).length()).sum();
        if length <= 4.0 * tol {
            return None;
        }
        let (curve, range) = curve_through(&points, closed, tr.a.surface, tr.b.surface, tol, size);
        // parameters run on along the curve (no jump at a seam)
        let unwrap = |patch: &Patch, list: Vec<(f64, f64)>| -> Vec<(f64, f64)> {
            let mut out: Vec<(f64, f64)> = Vec::with_capacity(list.len());
            for (u, v) in list {
                let near = |x: f64, prev: Option<f64>, per: Option<f64>| match (prev, per) {
                    (Some(p), Some(per)) => unwrap_near(x, p, per),
                    _ => x,
                };
                let prev = out.last().copied();
                out.push((
                    near(u, prev.map(|p| p.0), patch.surface.period_u()),
                    near(v, prev.map(|p| p.1), patch.surface.period_v()),
                ));
            }
            out
        };
        Some(SsiCurve {
            curve,
            range,
            uv_a: unwrap(&tr.a, hits.iter().map(|h| h.a).collect()),
            uv_b: unwrap(&tr.b, hits.iter().map(|h| h.b).collect()),
            points,
            closed,
            singular,
        })
    }
}

/// The curve through points traced in order along the meeting of the surfaces `a` and `b`
/// (the exact line, circle or ellipse where they meet in one, else a cubic B-spline within
/// `tol` of the points), and the stretch of it the points cover (rising).
pub(crate) fn curve_through(
    points: &[Vec3],
    closed: bool,
    a: &Surface,
    b: &Surface,
    tol: f64,
    size: f64,
) -> (Curve, (f64, f64)) {
    let spline = |pts: &[Vec3]| {
        let fit = if pts.len() > 8 {
            approximate_curve_within(pts, 3, tol).ok()
        } else {
            None
        };
        fit.or_else(|| interpolate_curve(pts, 3.min(pts.len() - 1)).ok())
            .map(|c| Curve::Nurbs(Arc::new(c)))
    };
    let fine = tol.max(1e-9 * size);
    let brought = |pts: &[Vec3]| brought_onto(pts, a, b, tol, size);
    let (known, points) = match conic(points, a, b, fine) {
        Some(c) => (Some(c), points.to_vec()),
        None => match brought(points) {
            Some(pts) => (conic(&pts, a, b, fine), pts),
            None => (None, points.to_vec()),
        },
    };
    let points = points.as_slice();
    let curve = match known {
        Some(c) => Some(c),
        None => {
            // A spline passes within `tol` of the points, but between them nothing holds it:
            // where the tracer strode out (the curve running straight) it may swing away from
            // the surfaces (a hook at an end, off the face). So it is checked between its
            // points against the surfaces themselves, and where it strays a point of the true
            // curve is put there and the spline fitted again.
            let mut pts = points.to_vec();
            // the curve's direction at an end: the one both surfaces share there
            let along = |q: Vec3, toward: Vec3| -> Option<Vec3> {
                let (u, v) = a.inverse(q, None);
                let (s, t) = b.inverse(q, None);
                let d = a.normal(u, v).cross(b.normal(s, t));
                (d.length() > 1e-6).then(|| unit(d) * d.dot(toward).signum())
            };
            let ended = |pts: &[Vec3]| -> Option<Curve> {
                let n = pts.len();
                let len: f64 = pts.windows(2).map(|w| (w[1] - w[0]).length()).sum();
                let t0 = along(pts[0], pts[1] - pts[0])?;
                let t1 = along(pts[n - 1], pts[n - 1] - pts[n - 2])?;
                interpolate_curve_ends(pts, 3, &[t0 * len], &[t1 * len])
                    .ok()
                    .map(|c| Curve::Nurbs(Arc::new(c)))
            };
            let local = |pts: &[Vec3]| {
                interpolate_curve_local(pts)
                    .ok()
                    .map(|c| Curve::Nurbs(Arc::new(c)))
            };
            let ways: [&Fit; 3] = [&spline, &ended, &local];
            let mut fitted = None;
            'ways: for way in ways {
                let mut tried = way(&pts);
                for _ in 0..4 {
                    nurbix_nurbs::work::checkpoint();
                    let Some(c) = &tried else { break };
                    let (extra, strays) = stray_points(c, &pts, a, b, tol, size);
                    if !strays {
                        fitted = tried;
                        break 'ways;
                    }
                    if extra.is_empty() {
                        // nothing to put where it strays: the next way
                        break;
                    }
                    for (i, q) in extra.into_iter().rev() {
                        pts.insert(i + 1, q);
                    }
                    tried = way(&pts);
                }
                // (the last way's best when none comes clean)
                if fitted.is_none() || tried.is_some() {
                    fitted = tried.or(fitted);
                }
            }
            fitted
        }
    }
    .unwrap_or_else(|| Curve::Polyline(Arc::new(points.to_vec())));
    let range = covered(&curve, points, closed);
    (curve, range)
}

/// Points in order along the meeting of the surfaces `a` and `b`, those that lie off it (below a
/// file's edge that strays from its own faces) brought onto it: no smooth curve runs through
/// them and lies on the surfaces between them too. The ends stay. `None` where all lie on it, or
/// where some would come to lie past the next.
fn brought_onto(pts: &[Vec3], a: &Surface, b: &Surface, tol: f64, size: f64) -> Option<Vec<Vec3>> {
    let limit = (4.0 * tol).max(1e-9 * size);
    let mut feet = (None, None);
    let mut off = |q: Vec3| {
        let ((u, v), (s, t)) = (a.inverse(q, feet.0), b.inverse(q, feet.1));
        feet = (Some((u, v)), Some((s, t)));
        (a.point(u, v) - q)
            .length()
            .max((b.point(s, t) - q).length())
    };
    let mut out = pts.to_vec();
    let mut any = false;
    for q in &mut out[1..pts.len() - 1] {
        if off(*q) > limit {
            *q = onto_both(*q, a, b, tol)?;
            any = true;
        }
    }
    let steps = out.windows(2).zip(pts.windows(2));
    let on = steps.fold(true, |on, (n, o)| {
        on && (n[1] - n[0]).dot(o[1] - o[0]) > 0.0
    });
    (any && on).then_some(out)
}

/// The stretch of `curve` that points in order along it cover: its parameters rise along them.
fn covered(curve: &Curve, points: &[Vec3], closed: bool) -> (f64, f64) {
    let (first, last) = (points[0], points[points.len() - 1]);
    match curve {
        Curve::Nurbs(c) => c.domain(),
        Curve::Polyline(p) => (0.0, (p.len() - 1) as f64),
        Curve::Line { .. } => (curve.inverse(first), curve.inverse(last)),
        Curve::Circle { .. } | Curve::Ellipse { .. } => {
            let t0 = curve.inverse(first);
            if closed {
                (t0, t0 + TAU)
            } else {
                // as far as the points turn, from each to the next (an arc may be more than
                // half a turn; each step is less)
                let mut at = t0;
                let mut far = 0.0;
                for p in &points[1..] {
                    let t = curve.inverse(*p);
                    far += (t - at + PI).rem_euclid(TAU) - PI;
                    at = t;
                }
                if far <= 0.0 {
                    far = (at - t0).rem_euclid(TAU);
                }
                (t0, t0 + far)
            }
        }
    }
}

/// A way of fitting a curve through points.
type Fit<'a> = dyn Fn(&[Vec3]) -> Option<Curve> + 'a;

/// Where the spline `c` through `pts` strays from the surfaces `a` and `b` between two of its
/// points by more than a few times `tol`: the index of the first of the two and a point of
/// the true curve there (the stray point brought onto both surfaces), at most one an interval;
/// and whether it strays anywhere at all (also where no point of the true curve is found to
/// put there: a hook past an end, off the face).
fn stray_points(
    c: &Curve,
    pts: &[Vec3],
    a: &Surface,
    b: &Surface,
    tol: f64,
    size: f64,
) -> (Vec<(usize, Vec3)>, bool) {
    let limit = (4.0 * tol).max(1e-9 * size);
    // (looked for from the place before: a search that does not land on the surface from there
    // is made anew over all of it)
    let feet = std::cell::Cell::new((None, None));
    let off = |q: Vec3| {
        let (at_a, at_b) = feet.get();
        let ((u, v), (s, t)) = (a.inverse(q, at_a), b.inverse(q, at_b));
        feet.set((Some((u, v)), Some((s, t))));
        (a.point(u, v) - q)
            .length()
            .max((b.point(s, t) - q).length())
    };
    let Curve::Nurbs(n) = c else {
        return (Vec::new(), false);
    };
    let (d0, d1) = n.domain();
    let ts: Vec<f64> = pts.iter().map(|q| c.inverse(*q).clamp(d0, d1)).collect();
    let mut out = Vec::new();
    let mut strays = false;
    for i in 0..pts.len() - 1 {
        let (t0, t1) = (ts[i], ts[i + 1]);
        if t1 <= t0 {
            continue;
        }
        // (close to the points too: a hook at a clamped end is short)
        let worst = [0.01, 0.05, 0.25, 0.5, 0.75, 0.95, 0.99]
            .iter()
            .map(|f| {
                let q = c.point(t0 + (t1 - t0) * f);
                (off(q), q)
            })
            .max_by(|x, y| x.0.total_cmp(&y.0));
        if let Some((_, q)) = worst.filter(|w| w.0 > limit) {
            strays = true;
            if let Some(on) = onto_both(q, a, b, tol) {
                // only a point that lies between its neighbours along their chord (a point
                // behind one of them would fold the curve back on itself)
                let chord = pts[i + 1] - pts[i];
                let along = (on - pts[i]).dot(chord) / chord.dot(chord).max(1e-300);
                if (0.05..=0.95).contains(&along) {
                    out.push((i, on));
                }
            }
        }
    }
    (out, strays)
}

/// The point of the meeting of the surfaces `a` and `b` near `q`, within a tenth of `tol` of
/// both. Where they cross, the line their tangent planes at its feet share is gone to, again
/// and again; where they all but touch (or that does not close in), `q` is projected onto each
/// in turn until the two agree; `None` if that does not settle.
pub(crate) fn onto_both(at: Vec3, a: &Surface, b: &Surface, tol: f64) -> Option<Vec3> {
    let mut q = at;
    let mut feet = (None, None);
    let mut last = f64::MAX;
    for _ in 0..12 {
        let (u, v) = a.inverse(q, feet.0);
        let (s, t) = b.inverse(q, feet.1);
        feet = (Some((u, v)), Some((s, t)));
        let (pa, pb) = (a.point(u, v), b.point(s, t));
        let off = (q - pa).length().max((q - pb).length());
        if off <= 0.1 * tol {
            return Some(q);
        }
        let (na, nb) = (a.normal(u, v), b.normal(s, t));
        let c = na.dot(nb);
        let det = 1.0 - c * c;
        // (each step at least halves what is left, or this is not its way)
        if det < 4e-4 || off > 0.5 * last {
            break;
        }
        last = off;
        let (da, db) = ((q - pa).dot(na), (q - pb).dot(nb));
        q = q + na * ((c * db - da) / det) + nb * ((c * da - db) / det);
    }
    let mut q = at;
    for _ in 0..60 {
        let (u, v) = a.inverse(q, None);
        let qa = a.point(u, v);
        let (s, t) = b.inverse(qa, None);
        let qb = b.point(s, t);
        if (qa - qb).length() <= 0.1 * tol {
            return Some((qa + qb) * 0.5);
        }
        q = (qa + qb) * 0.5;
    }
    None
}

/// The curves in which the patches `a` and `b` meet, their points within `tol` of the true
/// curves' chords. `grid` is how finely the patches are sampled for start points (a curve
/// smaller than a cell of both grids can be missed, and so is one along which the surfaces
/// touch without crossing).
pub fn intersect(a: Patch, b: Patch, tol: f64, grid: usize) -> Vec<SsiCurve> {
    let tr = tracer(a, b, tol);
    tr.trace(grid)
        .into_iter()
        .filter_map(|(hits, closed, singular)| tr.finish(&hits, closed, singular))
        .collect()
}

/// A traced meeting of two surfaces with no spline fitted to it.
pub(crate) struct Trace {
    pub points: Vec<Vec3>,
    pub closed: bool,
    /// The exact line, circle or ellipse it is, and the stretch of it the points cover.
    pub exact: Option<(Curve, (f64, f64))>,
}

/// The meetings of the patches `a` and `b` as [`intersect`] finds them, as points only
/// (fitting splines takes most of the time where a free-form surface is met).
pub(crate) fn traces(a: Patch, b: Patch, tol: f64, grid: usize) -> Vec<Trace> {
    let tr = tracer(a, b, tol);
    let (chord, size) = (tr.chord, tr.size);
    let trace = |(hits, closed, _): (Vec<Hit>, bool, bool)| {
        let points: Vec<Vec3> = hits.iter().map(|h| h.p).collect();
        let length: f64 = points.windows(2).map(|w| (w[1] - w[0]).length()).sum();
        if points.len() < 2 || length <= 4.0 * chord {
            return None;
        }
        let (a, b) = (tr.a.surface, tr.b.surface);
        let exact = conic(&points, a, b, chord.max(1e-9 * size)).map(|c| {
            let range = covered(&c, &points, closed);
            (c, range)
        });
        Some(Trace {
            points,
            closed,
            exact,
        })
    };
    tr.trace(grid).into_iter().filter_map(trace).collect()
}

/// The parameter range a face covers on its surface: the box of its outline laid out in
/// the surface's parameters as for tessellation (with the pole of a cap of a sphere or
/// the apex of a cone its outline goes round; a periodic direction the outline goes right
/// round is covered whole).
pub fn face_range(face: &Face) -> [f64; 4] {
    let s = &face.surface;
    let (mut lo, mut hi) = ([f64::MAX; 2], [f64::MIN; 2]);
    let mut prev: Option<(f64, f64)> = None;
    let mut space = [Vec3::new(f64::MAX, f64::MAX, f64::MAX); 2];
    space[1] = space[0] * -1.0;
    for l in &face.loops {
        for ce in &l.coedges {
            let (ta, tb) = ce.edge.range();
            for k in 0..=24 {
                let t = if ce.forward {
                    ta + (tb - ta) * k as f64 / 24.0
                } else {
                    tb + (ta - tb) * k as f64 / 24.0
                };
                let p = ce.edge.curve.point(t);
                space = [
                    Vec3::new(
                        space[0].x.min(p.x),
                        space[0].y.min(p.y),
                        space[0].z.min(p.z),
                    ),
                    Vec3::new(
                        space[1].x.max(p.x),
                        space[1].y.max(p.y),
                        space[1].z.max(p.z),
                    ),
                ];
                let (mut u, mut v) = s.inverse(p, prev);
                if let (Some(p), Some(per)) = (prev, s.period_u()) {
                    u = unwrap_near(u, p.0, per);
                }
                if let (Some(p), Some(per)) = (prev, s.period_v()) {
                    v = unwrap_near(v, p.1, per);
                }
                prev = Some((u, v));
                lo = [lo[0].min(u), lo[1].min(v)];
                hi = [hi[0].max(u), hi[1].max(v)];
            }
        }
    }
    let size = (space[1] - space[0]).length();
    // (laid out finely: the box of a coarse outline falls short of a curved boundary by the
    // sagitta of its chords, and a curve traced in it stops short of the boundary - a cut
    // across a cylinder's rim ended 2.5e-4 of the size inside the circle)
    if let Some(outline) = crate::tess::face_outline(face, (1e-5 * size).max(1e-9)) {
        let all = || outline.iter().flatten();
        if all().next().is_some() {
            lo = all().fold([f64::MAX; 2], |m, q| [m[0].min(q[0]), m[1].min(q[1])]);
            hi = all().fold([f64::MIN; 2], |m, q| [m[0].max(q[0]), m[1].max(q[1])]);
        }
    }
    let whole = |per: Option<f64>, lo: f64, hi: f64| match per {
        Some(p) if hi - lo >= p - 1e-6 => (lo, lo + p),
        _ => (lo, hi),
    };
    let (u, v) = (
        whole(s.period_u(), lo[0], hi[0]),
        whole(s.period_v(), lo[1], hi[1]),
    );
    [u.0, u.1, v.0, v.1]
}

/// The curves in which two faces meet: those of their surfaces, cut to what lies within
/// both faces' outlines (an end on an outline is found to a hundredth of `tol`). A stretch
/// that enters and leaves a face between two traced points is missed.
pub fn intersect_faces(a: &Face, b: &Face, tol: f64) -> Vec<SsiCurve> {
    faces_meet(a, b, tol, None)
}

/// Those of the curves of [`intersect_faces`] that lie on a branch through one of the points
/// `at` (places where the faces are known to meet): a short one across a corner of a face may
/// lie between all the points looked at for the rest.
pub(crate) fn intersect_faces_at(a: &Face, b: &Face, tol: f64, at: &[Vec3]) -> Vec<SsiCurve> {
    faces_meet(a, b, tol, Some(at))
}

fn faces_meet(a: &Face, b: &Face, tol: f64, at: Option<&[Vec3]>) -> Vec<SsiCurve> {
    // a sphere whose pole lies on the other surface, or near it, is followed turned, whole (the
    // curves are cut to the face below in any case)
    let turned = [(a, b), (b, a)].map(|(f, other)| {
        let whole = [
            0.0,
            std::f64::consts::TAU,
            -std::f64::consts::FRAC_PI_2,
            std::f64::consts::FRAC_PI_2,
        ];
        crate::tess::turned_sphere(&f.surface, &[], Some(&other.surface)).map(|s| (s, whole))
    });
    let patch = |k: usize, f: &'_ Face| match &turned[k] {
        Some((_, range)) => *range,
        None => face_range(f),
    };
    // (from a point on a face's border the curve may set out beside the range)
    let wider = |f: &Face, [u0, u1, v0, v1]: [f64; 4]| {
        // (round a surface no further than to where the range begins again)
        let by = |on: bool, lo: f64, hi: f64, turn: Option<f64>| match (on, turn) {
            (true, None) => 0.05 * (hi - lo),
            (_, Some(turn)) => (0.05 * (hi - lo)).min(0.5 * (turn - (hi - lo))).max(0.0),
            _ => 0.0,
        };
        let plane = matches!(f.surface, Surface::Plane(_));
        let tube = matches!(f.surface, Surface::Cylinder { .. });
        let round = |per: Option<f64>| match f.surface {
            Surface::Cylinder { .. }
            | Surface::Cone { .. }
            | Surface::Sphere { .. }
            | Surface::Torus { .. } => per,
            _ => None,
        };
        let (du, dv) = (
            by(plane, u0, u1, round(f.surface.period_u())),
            by(plane || tube, v0, v1, round(f.surface.period_v())),
        );
        match at {
            Some(_) => [u0 - du, u1 + du, v0 - dv, v1 + dv],
            None => [u0, u1, v0, v1],
        }
    };
    let (ra, rb) = (wider(a, patch(0, a)), wider(b, patch(1, b)));
    let tr = tracer(
        Patch {
            surface: turned[0].as_ref().map_or(&a.surface, |t| &t.0),
            range: ra,
        },
        Patch {
            surface: turned[1].as_ref().map_or(&b.surface, |t| &t.0),
            range: rb,
        },
        tol,
    );
    // the faces as their outlines are laid out: a sphere's away from its poles
    let placed = [crate::tess::well_placed(a), crate::tess::well_placed(b)];
    let own = [a, b];
    let (a, b) = (
        placed[0].as_ref().unwrap_or(a),
        placed[1].as_ref().unwrap_or(b),
    );
    let moved = [0, 1].map(|k| turned[k].is_some() || placed[k].is_some());
    let outlines = [
        crate::tess::face_outline(a, tol.max(1e-6 * tr.size)),
        crate::tess::face_outline(b, tol.max(1e-6 * tr.size)),
    ];
    let inside = |h: &Hit| {
        [a, b].iter().zip(&outlines).all(|(f, o)| match o {
            Some(o) => crate::tess::outline_contains(f, o, h.p),
            None => true,
        })
    };
    // within a hair of the border of each face that is not under it
    let beside = |h: &Hit| {
        [a, b].iter().zip(&outlines).all(|(f, o)| {
            let on_border = |e: &Edge| {
                let t = crate::exact::param_on(e, h.p);
                (e.curve.point(t) - h.p).length() <= 2.0 * tol
            };
            let mut border = f.loops.iter().flat_map(|l| &l.coedges);
            o.as_ref()
                .is_none_or(|o| crate::tess::outline_contains(f, o, h.p))
                || border.any(|c| on_border(&c.edge))
        })
    };
    // the last point within both faces from `from` (within) towards `to` (without)
    let edge = |from: &Hit, to: &Hit| -> Hit {
        let d = to.p - from.p;
        let (len, dir) = (d.length(), unit(d));
        let (mut lo, mut hi, mut best) = (0.0, len, *from);
        while hi - lo > 0.01 * tol {
            let mid = 0.5 * (lo + hi);
            match tr.step(from, dir, mid) {
                Some(m) if inside(&m) => {
                    lo = mid;
                    best = m;
                }
                _ => hi = mid,
            }
        }
        best
    };
    // whether the chord between two traced points crosses a face's boundary in its
    // parameters: the tracer strides out where the curve runs straight, past a small hole
    // the curve crosses (no point of it inside the hole)
    let crosses = |h0: &Hit, h1: &Hit| -> bool {
        [(a, 0usize), (b, 1)]
            .iter()
            .zip(&outlines)
            .any(|((f, k), o)| {
                let Some(o) = o else { return false };
                let (p0, mut p1) = if moved[*k] {
                    let at = |h: &Hit| f.surface.inverse(h.p, None);
                    (at(h0), at(h1))
                } else if *k == 0 {
                    (h0.a, h1.a)
                } else {
                    (h0.b, h1.b)
                };
                let (pu, pv) = (f.surface.period_u(), f.surface.period_v());
                if let Some(t) = pu {
                    p1.0 = unwrap_near(p1.0, p0.0, t);
                }
                if let Some(t) = pv {
                    p1.1 = unwrap_near(p1.1, p0.1, t);
                }
                let shifts = |period: Option<f64>| match period {
                    Some(t) => vec![0.0, -t, t, -2.0 * t, 2.0 * t],
                    None => vec![0.0],
                };
                shifts(pu).iter().any(|du| {
                    shifts(pv)
                        .iter()
                        .any(|dv| o.crossed([p0.0 + du, p0.1 + dv], [p1.0 + du, p1.1 + dv]))
                })
            })
    };
    // more points of the curve where its chord crosses a boundary, until the crossing lies
    // between two of them a little apart
    fn densify(
        tr: &Tracer,
        h0: &Hit,
        h1: &Hit,
        depth: usize,
        crosses: &dyn Fn(&Hit, &Hit) -> bool,
        out: &mut Vec<Hit>,
    ) {
        let d = h1.p - h0.p;
        let len = d.length();
        if depth >= 14 || len <= 4.0 * tr.chord || !crosses(h0, h1) {
            return;
        }
        let Some(m) = tr.step(h0, unit(d), 0.5 * len) else {
            return;
        };
        densify(tr, h0, &m, depth + 1, crosses, out);
        out.push(m);
        densify(tr, &m, h1, depth + 1, crosses, out);
    }
    let mut out = Vec::new();
    let branches = match at {
        Some(at) => tr.through(at),
        None => tr.trace(32),
    };
    for (hits, closed, singular) in branches {
        let mut hits = {
            let mut dense = Vec::with_capacity(hits.len());
            dense.push(hits[0]);
            for w in hits.windows(2) {
                densify(&tr, &w[0], &w[1], 0, &crosses, &mut dense);
                dense.push(w[1]);
            }
            dense
        };
        let mut within: Vec<bool> = hits.iter().map(&inside).collect();
        if !closed {
            run_out(&hits, &mut within, &beside, 0.01 * tr.size);
        }
        run_on(
            &hits,
            &mut within,
            &beside,
            [500.0 * tol, 0.02 * tr.size],
            closed,
        );
        if within.iter().all(|w| *w) {
            out.extend(tr.finish(&hits, closed, singular));
            continue;
        }
        if closed {
            // begun at a point outside, a run within does not straddle the start
            let k = within.iter().position(|w| !*w).unwrap_or(0);
            hits.pop();
            hits.rotate_left(k);
            hits.push(hits[0]);
            within.pop();
            within.rotate_left(k);
            within.push(within[0]);
        }
        let n = hits.len();
        let mut i = 0;
        while i < n {
            if !within[i] {
                i += 1;
                continue;
            }
            let mut j = i;
            while j + 1 < n && within[j + 1] {
                j += 1;
            }
            let mut run: Vec<Hit> = Vec::with_capacity(j - i + 3);
            if i > 0 {
                run.push(edge(&hits[i], &hits[i - 1]));
            }
            run.extend_from_slice(&hits[i..=j]);
            if j + 1 < n {
                run.push(edge(&hits[j], &hits[j + 1]));
            }
            run.dedup_by(|x, y| (x.p - y.p).length() <= 0.01 * tol);
            let ends = !closed && (i == 0 || j + 1 == n);
            out.extend(tr.finish(&run, false, singular && ends));
            i = j + 1;
        }
    }
    // the parameters on the faces' own surfaces
    for c in &mut out {
        for k in 0..2 {
            if turned[k].is_none() {
                continue;
            }
            let s = &own[k].surface;
            let mut uv: Vec<(f64, f64)> = Vec::with_capacity(c.points.len());
            for p in &c.points {
                let mut q = s.inverse(*p, uv.last().copied());
                if let (Some(l), Some(per)) = (uv.last(), s.period_u()) {
                    q.0 = unwrap_near(q.0, l.0, per);
                }
                uv.push(q);
            }
            *(if k == 0 { &mut c.uv_a } else { &mut c.uv_b }) = uv;
        }
    }
    out
}

/// The ends of an open branch that runs out along a face's border, touching it there (a round
/// that begins at a bored hole's rim: the two cuts leave the rim's corner in one direction):
/// where it leaves the face lies open to a hundred times the tolerance, but where it ends does
/// not. So a last stretch no longer than `most` and all `beside` the border counts as within.
fn run_out(hits: &[Hit], within: &mut [bool], beside: &dyn Fn(&Hit) -> bool, most: f64) {
    let n = hits.len();
    let (Some(first), Some(last)) = (
        within.iter().position(|w| *w),
        within.iter().rposition(|w| *w),
    ) else {
        return;
    };
    let long = |r: std::ops::Range<usize>| -> f64 {
        r.map(|i| (hits[i + 1].p - hits[i].p).length()).sum()
    };
    let own = long(first..last);
    let most = most.min(0.5 * own);
    if first > 0 && long(0..first) <= most && hits[..first].iter().all(beside) {
        within[..first].fill(true);
    }
    if last + 1 < n && long(last..n - 1) <= most && hits[last + 1..].iter().all(beside) {
        within[last + 1..].fill(true);
    }
}

/// The gaps of a branch that runs beside a face's border, nearer than the border is drawn (a
/// drill's cut that leaves a corner along an edge there): it comes and goes over the drawn line,
/// and would fall into bits. A gap no longer than `most`, all of it `beside`, counts as within;
/// not on a branch that comes from elsewhere and is within for less than `least` (two surfaces that
/// only touch there).
fn run_on(
    hits: &[Hit],
    within: &mut [bool],
    beside: &dyn Fn(&Hit) -> bool,
    [least, most]: [f64; 2],
    closed: bool,
) {
    let n = hits.len();
    let own = hits.windows(2).zip(within.windows(2));
    let own = own.filter(|(_, w)| w[0] && w[1]);
    let own: f64 = own.map(|(h, _)| (h[1].p - h[0].p).length()).sum();
    if own < least && (0..n).any(|k| !within[k] && !beside(&hits[k])) {
        return;
    }
    let Some(first) = within.iter().position(|w| *w) else {
        return;
    };
    // (a closed branch's last point is its first again)
    let count = if closed { n - 1 } else { n };
    let at = |i: usize| i % count;
    let mut i = first;
    let stop = if closed { first + count } else { n };
    while i < stop {
        if within[at(i)] {
            i += 1;
            continue;
        }
        let mut j = i;
        while j < stop && !within[at(j)] {
            j += 1;
        }
        let whole = closed || j < n;
        let long: f64 = (i..j.min(stop))
            .map(|k| (hits[at(k)].p - hits[at(k - 1)].p).length())
            .sum();
        if whole && long <= most && (i..j).all(|k| beside(&hits[at(k)])) {
            (i..j).for_each(|k| within[at(k)] = true);
        }
        i = j;
    }
    if closed {
        within[n - 1] = within[0];
    }
}

/// A curve in which a face of one part meets a face of another.
#[derive(Clone, Debug)]
pub struct PartCurve {
    /// The faces' indices in the first and in the second part.
    pub faces: (usize, usize),
    pub curve: SsiCurve,
}

/// The curves in which the faces of two parts meet: [`intersect_faces`] of every pair of
/// faces whose boxes come within `tol` of each other.
pub fn intersect_parts(a: &Part, b: &Part, tol: f64) -> Vec<PartCurve> {
    // a face's box: of its outline's points and of points over its parameter range
    let bounds = |f: &Face| -> [Vec3; 2] {
        let [u0, u1, v0, v1] = face_range(f);
        let mut lo = Vec3::new(f64::MAX, f64::MAX, f64::MAX);
        let mut hi = lo * -1.0;
        let mut add = |p: Vec3| {
            lo = Vec3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z));
            hi = Vec3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z));
        };
        for i in 0..=8 {
            for j in 0..=8 {
                add(f.surface.point(
                    u0 + (u1 - u0) * i as f64 / 8.0,
                    v0 + (v1 - v0) * j as f64 / 8.0,
                ));
            }
        }
        // (a curved face bulges past its samples by a little)
        let pad = (hi - lo).length() * 0.02 + tol;
        let pad = Vec3::new(pad, pad, pad);
        [lo - pad, hi + pad]
    };
    let (ba, bb): (Vec<_>, Vec<_>) = (
        a.faces.iter().map(bounds).collect(),
        b.faces.iter().map(bounds).collect(),
    );
    let mut out = Vec::new();
    for (i, fa) in a.faces.iter().enumerate() {
        for (j, fb) in b.faces.iter().enumerate() {
            let ([la, ha], [lb, hb]) = (ba[i], bb[j]);
            let apart = la.x > hb.x
                || lb.x > ha.x
                || la.y > hb.y
                || lb.y > ha.y
                || la.z > hb.z
                || lb.z > ha.z;
            if apart {
                continue;
            }
            out.extend(
                intersect_faces(fa, fb, tol)
                    .into_iter()
                    .map(|curve| PartCurve {
                        faces: (i, j),
                        curve,
                    }),
            );
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn world(o: Vec3, z: Vec3, x: Vec3) -> Frame {
        Frame::new(o, z, x)
    }

    const X: Vec3 = Vec3::new(1.0, 0.0, 0.0);
    const Y: Vec3 = Vec3::new(0.0, 1.0, 0.0);
    const Z: Vec3 = Vec3::new(0.0, 0.0, 1.0);

    #[test]
    fn a_point_beside_two_surfaces_is_brought_onto_both() {
        // a ring cut by a plane beside its axis, near where it lies flattest to the plane
        let ring = Surface::Torus {
            frame: world(Vec3::ZERO, X, Z),
            major: 5.5,
            minor: 1.0,
        };
        for (y, off) in [(4.0, 0.01), (4.4, 0.003), (4.49, 1e-4)] {
            let wall = Surface::Plane(world(Vec3::new(0.0, y, 0.0), Y, X));
            let z = (4.5f64 * 4.5 - y * y).sqrt();
            for d in [Y, Z, X, (Y + Z) * -1.0] {
                let p = onto_both(Vec3::new(0.0, y, z) + d * off, &ring, &wall, 1e-7).unwrap();
                let (u, v) = ring.inverse(p, None);
                assert!((ring.point(u, v) - p).length() < 1e-8, "{y}");
                assert!((p.y - y).abs() < 1e-8, "{y}");
                assert!(
                    (p - Vec3::new(0.0, y, z)).length() < 8.0 * off,
                    "{y}: {p:?}"
                );
            }
        }
        // apart: nothing
        let wall = Surface::Plane(world(Vec3::new(0.0, 7.0, 0.0), Y, X));
        assert!(onto_both(Vec3::new(0.0, 6.6, 0.0), &ring, &wall, 1e-7).is_none());
    }

    /// Every point lies on both surfaces, and the chords stay within the tolerance.
    fn check(c: &SsiCurve, a: &Surface, b: &Surface, tol: f64) {
        for ((p, ua), ub) in c.points.iter().zip(&c.uv_a).zip(&c.uv_b) {
            assert!((a.point(ua.0, ua.1) - *p).length() < 1e-6 * tol.max(1e-3));
            assert!((b.point(ub.0, ub.1) - *p).length() < 1e-6 * tol.max(1e-3));
        }
        // the curve given: between its points too, on both surfaces within the tolerance
        let on = |s: &Surface, p: Vec3| {
            let (u, v) = s.inverse(p, None);
            (s.point(u, v) - p).length()
        };
        for w in c.points.windows(2) {
            let m = (w[0] + w[1]) * 0.5;
            let q = c.curve.point(c.curve.inverse(m));
            assert!(
                on(a, q) <= 2.0 * tol && on(b, q) <= 2.0 * tol,
                "{} {}",
                on(a, q),
                on(b, q)
            );
            assert!(
                (q - m).length() <= 2.0 * tol,
                "a chord strays {}",
                (q - m).length()
            );
        }
    }

    #[test]
    fn two_cylinders_of_different_radii_meet_in_two_closed_curves() {
        let big = Surface::Cylinder {
            frame: world(Vec3::ZERO, Z, X),
            radius: 1.0,
        };
        let small = Surface::Cylinder {
            frame: world(Vec3::ZERO, X, Y),
            radius: 0.6,
        };
        let tol = 1e-4;
        let curves = intersect(
            Patch {
                surface: &big,
                range: [0.0, TAU, -2.0, 2.0],
            },
            Patch {
                surface: &small,
                range: [0.0, TAU, -2.0, 2.0],
            },
            tol,
            32,
        );
        assert_eq!(
            curves.len(),
            2,
            "{:?}",
            curves.iter().map(|c| c.points.len()).collect::<Vec<_>>()
        );
        for c in &curves {
            assert!(c.closed && !c.singular);
            assert!((c.points[0] - c.points[c.points.len() - 1]).length() < 1e-12);
            check(c, &big, &small, tol);
            // on both cylinders by their equations
            for p in &c.points {
                assert!((p.x.hypot(p.y) - 1.0).abs() < 1e-7 && (p.y.hypot(p.z) - 0.6).abs() < 1e-7);
            }
            assert!(matches!(c.curve, Curve::Nurbs(_)));
        }
        // one on each side of the big cylinder
        let side = |c: &SsiCurve| c.points.iter().map(|p| p.x).sum::<f64>().signum();
        assert_eq!(side(&curves[0]) * side(&curves[1]), -1.0);
        // its length: 4 ∫ sqrt(...) by the points against a fine quadrature of the curve
        // x = sqrt(1 − 0.36 cos²t), y = 0.6 cos t, z = 0.6 sin t
        let exact: f64 = {
            let n = 200_000;
            let p = |t: f64| {
                let (y, z) = (0.6 * t.cos(), 0.6 * t.sin());
                Vec3::new((1.0 - y * y).sqrt(), y, z)
            };
            (0..n)
                .map(|k| {
                    (p(TAU * (k + 1) as f64 / n as f64) - p(TAU * k as f64 / n as f64)).length()
                })
                .sum()
        };
        let got: f64 = curves[0]
            .points
            .windows(2)
            .map(|w| (w[1] - w[0]).length())
            .sum();
        assert!((got - exact).abs() < 2e-3 * exact, "{got} {exact}");
    }

    /// Cylinders side by side meet in lines, two spheres in a circle, none of them fitted.
    #[test]
    fn parallel_cylinders_and_two_spheres_meet_in_exact_curves() {
        use crate::primitives::{cylinder_part, sphere_part};
        use crate::Xform;
        let moved = |p: Part, x: f64| p.transformed(&Xform::translation(Vec3::new(x, 0.0, 0.0)));
        let of = |a: &Part, b: &Part| -> Vec<Curve> {
            let found = intersect_parts(a, b, 1e-5);
            found.into_iter().map(|c| c.curve.curve).collect()
        };
        let rods = of(
            &cylinder_part(5.0, 10.0),
            &moved(cylinder_part(4.0, 12.0), 6.0),
        );
        let lines = rods
            .iter()
            .filter(|c| matches!(c, Curve::Line { .. }))
            .count();
        assert_eq!(lines, 2, "{rods:?}");
        assert!(
            !rods.iter().any(|c| matches!(c, Curve::Nurbs(_))),
            "{rods:?}"
        );
        // x = (25 - 16 + 36) / 12, so the circle is of the radius sqrt(25 - x^2)
        let want = (25.0f64 - 3.75 * 3.75).sqrt();
        let balls = of(&sphere_part(5.0), &moved(sphere_part(4.0), 6.0));
        assert!(!balls.is_empty());
        for c in &balls {
            assert!(
                matches!(c, Curve::Circle { radius, .. } if (radius - want).abs() < 1e-9),
                "{c:?}"
            );
        }
    }

    #[test]
    fn planes_cut_analytic_surfaces_in_exact_curves() {
        let tol = 1e-5;
        // two planes: a line, ending on the ranges
        let (p1, p2) = (
            Surface::Plane(world(Vec3::ZERO, Z, X)),
            Surface::Plane(world(Vec3::new(0.0, 1.0, 0.0), Y, X)),
        );
        let box4 = [-5.0, 5.0, -5.0, 5.0];
        let c = intersect(
            Patch {
                surface: &p1,
                range: box4,
            },
            Patch {
                surface: &p2,
                range: box4,
            },
            tol,
            16,
        );
        assert_eq!(c.len(), 1);
        assert!(matches!(c[0].curve, Curve::Line { .. }) && !c[0].closed);
        let (a, b) = (c[0].points[0], c[0].points[c[0].points.len() - 1]);
        assert!(((b - a).length() - 10.0).abs() < 1e-6 && a.y == 1.0 && a.z.abs() < 1e-9);
        // a plane through a sphere: a circle of its radius
        let ball = Surface::Sphere {
            frame: world(Vec3::ZERO, Z, X),
            radius: 2.0,
        };
        let cut = Surface::Plane(world(Vec3::new(0.0, 0.0, 1.2), Z, X));
        let c = intersect(
            Patch {
                surface: &ball,
                range: [0.0, TAU, -PI / 2.0, PI / 2.0],
            },
            Patch {
                surface: &cut,
                range: box4,
            },
            tol,
            24,
        );
        assert_eq!(c.len(), 1);
        let Curve::Circle { radius, frame } = &c[0].curve else {
            panic!("{:?}", c[0].curve)
        };
        assert!((radius - 1.6).abs() < 1e-9 && (frame.o.z - 1.2).abs() < 1e-9 && c[0].closed);
        check(&c[0], &ball, &cut, tol);
        // a plane slanted through a cylinder: an ellipse; square to it: a circle
        let tube = Surface::Cylinder {
            frame: world(Vec3::ZERO, Z, X),
            radius: 1.0,
        };
        let slant = Surface::Plane(world(Vec3::ZERO, Vec3::new(1.0, 0.0, 1.0), Y));
        let c = intersect(
            Patch {
                surface: &tube,
                range: [0.0, TAU, -3.0, 3.0],
            },
            Patch {
                surface: &slant,
                range: box4,
            },
            tol,
            24,
        );
        assert_eq!(c.len(), 1);
        let Curve::Ellipse { a, b, .. } = &c[0].curve else {
            panic!("{:?}", c[0].curve)
        };
        assert!((a - 2f64.sqrt()).abs() < 1e-9 && (b - 1.0).abs() < 1e-9 && c[0].closed);
        check(&c[0], &tube, &slant, tol);
        // half the tube only: an open arc from boundary to boundary
        let c = intersect(
            Patch {
                surface: &tube,
                range: [0.0, PI, -3.0, 3.0],
            },
            Patch {
                surface: &cut,
                range: box4,
            },
            tol,
            24,
        );
        assert_eq!(c.len(), 1);
        assert!(!c[0].closed && matches!(c[0].curve, Curve::Circle { .. }));
        let (a, b) = (c[0].points[0], c[0].points[c[0].points.len() - 1]);
        assert!(a.y.abs() < 1e-6 && b.y.abs() < 1e-6 && (a - b).length() > 1.99);
        // surfaces that do not meet
        let far = Surface::Plane(world(Vec3::new(0.0, 0.0, 9.0), Z, X));
        assert!(intersect(
            Patch {
                surface: &ball,
                range: [0.0, TAU, -PI / 2.0, PI / 2.0]
            },
            Patch {
                surface: &far,
                range: box4
            },
            tol,
            24,
        )
        .is_empty());
    }

    #[test]
    fn a_free_form_surface_meets_a_sphere_and_a_plane() {
        // a saddle z = 0.04 (x² − y²) over [0, 10]², as a B-spline surface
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
        let s = nurbix_nurbs::NurbsSurface::new(2, 2, k.clone(), k, 3, 3, &pts, &[1.0; 9]).unwrap();
        let saddle = Surface::nurbs(s);
        let tol = 1e-4;
        // a sphere sitting in it: one closed curve, every point on both
        let ball = Surface::Sphere {
            frame: world(Vec3::new(5.0, 5.0, 1.0), Z, X),
            radius: 3.0,
        };
        let c = intersect(
            Patch {
                surface: &saddle,
                range: [0.0, 1.0, 0.0, 1.0],
            },
            Patch {
                surface: &ball,
                range: [0.0, TAU, -PI / 2.0, PI / 2.0],
            },
            tol,
            32,
        );
        assert_eq!(c.len(), 1);
        assert!(c[0].closed);
        check(&c[0], &saddle, &ball, tol);
        for p in &c[0].points {
            assert!((p.z - 0.04 * (p.x * p.x - p.y * p.y)).abs() < 1e-7);
            assert!(((*p - Vec3::new(5.0, 5.0, 1.0)).length() - 3.0).abs() < 1e-7);
        }
        // few control points carry it
        let Curve::Nurbs(n) = &c[0].curve else {
            panic!()
        };
        assert!(n.control_points().len() < c[0].points.len());
        // a level plane: the hyperbola x² − y² = 25, from boundary to boundary
        let level = Surface::Plane(world(Vec3::new(0.0, 0.0, 1.0), Z, X));
        let c = intersect(
            Patch {
                surface: &saddle,
                range: [0.0, 1.0, 0.0, 1.0],
            },
            Patch {
                surface: &level,
                range: [-20.0, 20.0, -20.0, 20.0],
            },
            tol,
            32,
        );
        assert_eq!(c.len(), 1);
        assert!(!c[0].closed);
        for p in &c[0].points {
            assert!((p.x * p.x - p.y * p.y - 25.0).abs() < 1e-6 && (p.z - 1.0).abs() < 1e-9);
        }
        let ends = [c[0].points[0], c[0].points[c[0].points.len() - 1]];
        assert!(
            ends.iter().any(|p| p.y.abs() < 1e-6) && ends.iter().any(|p| (p.x - 10.0).abs() < 1e-6)
        );
    }

    #[test]
    fn equal_cylinders_meet_in_two_ellipses_that_cross() {
        // two cylinders of one radius square to each other meet in two ellipses that cross
        // at (0, ±1, 0), where the cylinders touch
        let c1 = Surface::Cylinder {
            frame: world(Vec3::ZERO, Z, X),
            radius: 1.0,
        };
        let c2 = Surface::Cylinder {
            frame: world(Vec3::ZERO, X, Y),
            radius: 1.0,
        };
        let tol = 1e-4;
        let range = [0.0, TAU, -3.0, 3.0];
        let curves = intersect(
            Patch {
                surface: &c1,
                range,
            },
            Patch {
                surface: &c2,
                range,
            },
            tol,
            32,
        );
        // each ellipse is traced whole, straight over the two points where they cross
        assert_eq!(curves.len(), 2);
        let mut total = 0.0;
        for c in &curves {
            assert!(c.closed);
            let side = (c.points[0].z * c.points[0].x).signum();
            for p in &c.points {
                assert!((p.x.hypot(p.y) - 1.0).abs() < 1e-7 && (p.y.hypot(p.z) - 1.0).abs() < 1e-7);
                assert!((p.z - side * p.x).abs() < 1e-5, "{p:?}");
            }
            total += c
                .points
                .windows(2)
                .map(|w| (w[1] - w[0]).length())
                .sum::<f64>();
        }
        assert!(
            curves[0].points[0].z
                * curves[0].points[0].x
                * curves[1].points[0].z
                * curves[1].points[0].x
                < 0.0
        );
        // two ellipses of half axes √2 and 1
        let exact: f64 = {
            let n = 100_000;
            let p = |t: f64| Vec3::new(2f64.sqrt() * t.cos(), t.sin(), 0.0);
            2.0 * (0..n)
                .map(|k| {
                    (p(TAU * (k + 1) as f64 / n as f64) - p(TAU * k as f64 / n as f64)).length()
                })
                .sum::<f64>()
        };
        assert!((total - exact).abs() < 2e-3, "{total} {exact}");
        // surfaces that touch without crossing give no curve: a ball resting on a plane
        let ball = Surface::Sphere {
            frame: world(Vec3::new(0.0, 0.0, 1.0), Z, X),
            radius: 1.0,
        };
        let floor = Surface::Plane(world(Vec3::ZERO, Z, X));
        assert!(intersect(
            Patch {
                surface: &ball,
                range: [0.0, TAU, -PI / 2.0, PI / 2.0]
            },
            Patch {
                surface: &floor,
                range: [-3.0, 3.0, -3.0, 3.0]
            },
            tol,
            24,
        )
        .is_empty());
    }

    #[test]
    fn a_torus_is_cut_by_a_cylinder_through_its_tube() {
        let tol = 1e-4;
        // a torus cut by a cylinder through its tube: two closed curves
        let ring = Surface::Torus {
            frame: world(Vec3::ZERO, Z, X),
            major: 3.0,
            minor: 1.0,
        };
        let drill = Surface::Cylinder {
            frame: world(Vec3::new(3.0, 0.0, 0.0), Z, X),
            radius: 0.5,
        };
        let curves = intersect(
            Patch {
                surface: &ring,
                range: [0.0, TAU, 0.0, TAU],
            },
            Patch {
                surface: &drill,
                range: [0.0, TAU, -2.0, 2.0],
            },
            tol,
            32,
        );
        assert_eq!(curves.len(), 2);
        for c in &curves {
            assert!(c.closed);
            check(c, &ring, &drill, tol);
        }
        assert!(curves[0].points[0].z * curves[1].points[0].z < 0.0);
    }

    #[test]
    fn faces_of_two_parts_meet_within_their_outlines() {
        use crate::primitives::{box_part, cylinder_part_in};
        let tol = 1e-4;
        let cube = box_part(10.0, 10.0, 10.0);
        let (lo, hi) = (Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0));
        let mid = (lo + hi) * 0.5;
        // a cylinder right through the middle, standing out above and below: a circle in
        // the top and in the bottom face
        let pin = cylinder_part_in(
            world(Vec3::new(mid.x, mid.y, lo.z - 2.0), Z, X),
            3.0,
            hi.z - lo.z + 4.0,
        );
        let curves = intersect_parts(&cube, &pin, tol);
        assert_eq!(
            curves.len(),
            2,
            "{:?}",
            curves.iter().map(|c| c.faces).collect::<Vec<_>>()
        );
        for c in &curves {
            let Curve::Circle { radius, .. } = &c.curve.curve else {
                panic!("{:?}", c.curve.curve)
            };
            assert!((radius - 3.0).abs() < 1e-9 && c.curve.closed);
            assert!((c.curve.range.1 - c.curve.range.0 - TAU).abs() < 1e-12);
        }
        // moved over an edge of the cube: an arc in the top face ending on the edge, and
        // two lines down the side where the cylinder comes out of it
        let pin = cylinder_part_in(
            world(Vec3::new(hi.x, mid.y, lo.z - 2.0), Z, X),
            3.0,
            hi.z - lo.z + 4.0,
        );
        let curves = intersect_parts(&cube, &pin, tol);
        let arcs: Vec<_> = curves
            .iter()
            .filter(|c| matches!(c.curve.curve, Curve::Circle { .. }))
            .collect();
        let lines: Vec<_> = curves
            .iter()
            .filter(|c| matches!(c.curve.curve, Curve::Line { .. }))
            .collect();
        assert_eq!((arcs.len(), lines.len(), curves.len()), (2, 2, 4));
        for c in &arcs {
            // half the circle, its ends on the cube's edge
            let (t0, t1) = c.curve.range;
            assert!((t1 - t0 - PI).abs() < 1e-3, "{}", t1 - t0);
            let pts = &c.curve.points;
            for end in [pts[0], pts[pts.len() - 1]] {
                assert!((end.x - hi.x).abs() < 1e-5 && ((end.y - mid.y).abs() - 3.0).abs() < 1e-5);
            }
            assert!(pts.iter().all(|p| p.x <= hi.x + 1e-9));
            // the range gives the same ends on the curve
            assert!((c.curve.curve.point(t0) - pts[0]).length() < 1e-6);
            assert!((c.curve.curve.point(t1) - pts[pts.len() - 1]).length() < 1e-6);
        }
        for c in &lines {
            let pts = &c.curve.points;
            let len = (pts[pts.len() - 1] - pts[0]).length();
            assert!((len - (hi.z - lo.z)).abs() < 1e-3, "{len}");
            assert!(pts.iter().all(|p| (p.x - hi.x).abs() < 1e-7));
            let (t0, t1) = c.curve.range;
            assert!((t1 - t0 - len).abs() < 1e-9);
        }
        // parts apart: nothing
        let far = cylinder_part_in(world(Vec3::new(40.0, 0.0, 0.0), Z, X), 3.0, 5.0);
        assert!(intersect_parts(&cube, &far, tol).is_empty());
    }

    #[test]
    fn faces_that_hold_a_pole_or_an_apex_are_cut_whole() {
        use crate::primitives::{box_part, cone_part, sphere_part, torus_part};
        use crate::xform::Xform;
        let tol = 1e-4;
        let moved = |p: Part, x: f64, y: f64, z: f64| {
            p.transformed(&Xform::translation(Vec3::new(x, y, z)))
        };
        // a ball in the tube of a ring: its two halves each meet the ring in two arcs, which
        // join end to end on the ball's equator into two closed curves
        let ring = torus_part(22.0, 9.0);
        let ball = moved(sphere_part(14.0), 22.0, 0.0, 2.0);
        let curves = intersect_parts(&ring, &ball, tol);
        assert_eq!(curves.len(), 4);
        let ends: Vec<Vec3> = curves
            .iter()
            .flat_map(|c| [c.curve.points[0], c.curve.points[c.curve.points.len() - 1]])
            .collect();
        for (i, e) in ends.iter().enumerate() {
            let mates = ends
                .iter()
                .enumerate()
                .filter(|(j, o)| *j != i && (**o - *e).length() < 1e-3)
                .count();
            assert_eq!(mates, 1, "an arc's end stands alone: {e:?}");
            assert!((e.z - 2.0).abs() < 1e-3);
        }
        for c in &curves {
            for p in &c.curve.points {
                assert!(((*p - Vec3::new(22.0, 0.0, 2.0)).length() - 14.0).abs() < 1e-6);
                let ring_dist = ((p.x.hypot(p.y) - 22.0).powi(2) + p.z * p.z).sqrt();
                assert!((ring_dist - 9.0).abs() < 1e-6);
            }
        }
        // a cube's top through a cone below its apex and through a ball's upper half: a
        // circle each, round the apex and round the pole
        let cube = moved(box_part(100.0, 100.0, 10.0), -50.0, -50.0, 0.0);
        let cone = cone_part(20.0, 40.0);
        let on_top: Vec<_> = intersect_parts(&cube, &cone, tol)
            .into_iter()
            .filter(|c| c.curve.points.iter().all(|p| (p.z - 10.0).abs() < 1e-6))
            .collect();
        assert_eq!(on_top.len(), 1);
        assert!(on_top[0].curve.closed);
        for p in &on_top[0].curve.points {
            assert!((p.x.hypot(p.y) - 15.0).abs() < 1e-6, "{p:?}");
        }
        let ball = moved(sphere_part(14.0), 0.0, 0.0, 2.0);
        let on_top: Vec<_> = intersect_parts(&cube, &ball, tol)
            .into_iter()
            .filter(|c| c.curve.points.iter().all(|p| (p.z - 10.0).abs() < 1e-6))
            .collect();
        assert_eq!(on_top.len(), 1);
        let Curve::Circle { radius, .. } = &on_top[0].curve.curve else {
            panic!("{:?}", on_top[0].curve.curve)
        };
        assert!((radius - (14.0f64 * 14.0 - 64.0).sqrt()).abs() < 1e-9);
    }

    /// A pin square to a face that leaves no more than a crumb of its very corner: the arc there
    /// is shorter than the steps it is looked for with.
    #[test]
    fn a_curve_across_the_very_corner_of_a_face_is_found() {
        let axis = |x: f64, y: f64, z: f64| Vec3::new(x, y, z);
        let face = Surface::Plane(world(Vec3::ZERO, axis(0.0, 0.0, 1.0), axis(1.0, 0.0, 0.0)));
        let mut missed = Vec::new();
        for i in 0..400 {
            let (turn, depth) = (0.2 + 0.0029 * i as f64, 0.002 + 0.0005 * (i % 24) as f64);
            let out = axis(turn.cos(), turn.sin(), 0.0);
            let pin = Surface::Cylinder {
                frame: world(
                    out * (0.4334 + depth) - axis(0.0, 0.0, 7.3),
                    axis(0.0, 0.0, 1.0),
                    axis(-1.0, 0.0, 0.0),
                ),
                radius: 0.4334,
            };
            let patch = |surface, range| Patch { surface, range };
            let found = intersect(
                patch(&face, [0.0, 3.3, 0.0, 2.9]),
                patch(&pin, [0.0, TAU, 0.0, 16.1]),
                4e-5,
                32,
            );
            // (the crumb's, and the rest of the circle: from one border of the face to the other)
            let whole = |c: &SsiCurve| {
                let ends = [c.points[0], c.points[c.points.len() - 1]];
                let on = |k: usize| ends.iter().any(|p| [p.x, p.y][k].abs() < 1e-6);
                on(0) && on(1)
            };
            if !(found.len() == 2 && found.iter().all(whole)) {
                missed.push(i);
            }
        }
        assert!(missed.is_empty(), "{} missed: {missed:?}", missed.len());
    }

    /// A file's border can stray from its faces towards its ends (a twentieth of a millimetre
    /// on a ball of 7 mm): the curve below it goes where the moved surfaces meet, and forward.
    /// Where a cut runs over the last hundredth of a round before the edge that ends it, and lies
    /// on the border of the other round too, that bit of curve is found from its own ends, which
    /// lie a hair without.
    #[test]
    fn a_short_curve_is_followed_from_the_borders_of_round_faces() {
        let v = Vec3::new;
        // the piece of a cylinder between the corners `c`: two arcs and two lines
        let face = |frame: Frame, radius: f64, c: [Vec3; 4], same: [bool; 4]| {
            let side = |k: usize| {
                let (p, q) = (c[k], c[(k + 1) % 4]);
                let curve = if k.is_multiple_of(2) {
                    let o = frame.o + frame.z * (p - frame.o).dot(frame.z);
                    let frame = Frame { o, ..frame };
                    Curve::Circle { frame, radius }
                } else {
                    let dir = unit(q - p);
                    Curve::Line { o: p, dir }
                };
                crate::CoEdge {
                    edge: std::sync::Arc::new(Edge::new(curve, p, q, same[k])),
                    forward: true,
                }
            };
            let coedges = (0..4).map(side).collect();
            Face {
                surface: Surface::Cylinder { frame, radius },
                same_sense: true,
                loops: vec![crate::Loop { coedges }],
            }
        };
        let (o, x) = (
            v(22.94427190999916, 24.0, 37.5),
            v(-0.6666666666666652, -0.7453559924999312, 0.0),
        );
        let (sharp, low, high) = (
            [21.950463919999255, 23.88888888888889],
            -36.5,
            -6.9282032302755,
        );
        let corners = [
            v(sharp[0], sharp[1], low),
            v(o.x, 23.0, low),
            v(o.x, 23.0, high),
            v(sharp[0], sharp[1], high),
        ];
        let sides = [true, true, false, true];
        let a = face(Frame::new(o, v(0.0, 0.0, 1.0), x), 1.0, corners, sides);
        let (o, z) = (v(12.929829, 23.878449, -17.672931), v(1.0, 0.0, 0.0));
        let corners = [
            v(30.429829, o.y, o.z - 2.0),
            v(30.429829, o.y + 2.0, o.z),
            v(-43.570171, o.y + 2.0, o.z),
            v(-43.570171, o.y, o.z - 2.0),
        ];
        let b = face(Frame::new(o, z, v(0.0, 1.0, -1.0)), 2.0, corners, sides);
        let ends = [
            v(21.9504639199983, 23.888888888897434, -19.67290375199434),
            v(21.951686722525224, 23.878448999973784, -19.672931),
        ];
        for tol in [3.852e-4, 3.852e-5] {
            let got = intersect_faces_at(&a, &b, tol, &ends);
            assert_eq!(got.len(), 1, "{tol}");
            let mut found = [got[0].points[0], *got[0].points.last().unwrap()];
            found.sort_by(|p, q| q.y.total_cmp(&p.y));
            let off = |k: usize| (found[k] - ends[k]).length();
            assert!(off(0).max(off(1)) < 0.05 * tol, "{tol}: {found:?}");
        }
    }

    #[test]
    fn a_curve_through_points_off_the_surfaces_does_not_turn_back() {
        let r = 6.9;
        let ball = Surface::Sphere {
            frame: world(Vec3::ZERO, X, Y),
            radius: r,
        };
        // (the plane x = 0, but given in free form)
        let (lo, hi) = (-10.0, 10.0);
        let corners = [(lo, lo), (lo, hi), (hi, lo), (hi, hi)];
        let corners = corners.map(|(y, z)| Vec3::new(0.0, y, z));
        let ends = vec![0.0, 0.0, 1.0, 1.0];
        let wall =
            nurbix_nurbs::NurbsSurface::new(1, 1, ends.clone(), ends, 2, 2, &corners, &[1.0; 4]);
        let wall = Surface::nurbs(wall.unwrap());
        let points: Vec<Vec3> = (0..=128)
            .map(|k| {
                let x = f64::from(k) / 128.0;
                let (sin, cos) = (0.5 * PI * x).sin_cos();
                let bump = |d: f64| if d < 0.15 { (PI * d / 0.15).sin() } else { 0.0 };
                let r = r - 0.05 * bump(x).max(bump(1.0 - x));
                Vec3::new(0.0, r * cos, r * sin)
            })
            .collect();
        let tol = 2e-3;
        let (curve, (t0, t1)) = curve_through(&points, false, &ball, &wall, tol, 100.0);
        let at = |k: i32| curve.point(t0 + (t1 - t0) * f64::from(k) / 500.0);
        let mut turned = 0.0;
        for k in 0..500 {
            let (p, q) = (at(k), at(k + 1));
            assert!((p.length() - r).abs() < 4.0 * tol, "{p:?}");
            let step = q.z.atan2(q.y) - p.z.atan2(p.y);
            assert!(step > 0.0, "back at {p:?}");
            turned += step;
        }
        assert!((turned - 0.5 * PI).abs() < 1e-6);
        assert!(
            (at(0) - points[0])
                .length()
                .max((at(500) - points[128]).length())
                < 1e-6
        );
    }
}
