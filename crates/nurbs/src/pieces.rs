//! Splines put together from polynomial pieces: a B-spline with as few knots as its smoothness
//! allows from Bézier pieces, Hermite pieces of degree five, closed cubic interpolation, and
//! functions of one number that rise through given values.

use crate::fit::solve;
use crate::math::{Vec3, Vec4};
use crate::surface::NurbsSurface;
use crate::Error;

/// The blossom of the Bézier piece `b` over `[a, a + h]` at `ts` (as many as its degree).
fn blossom(b: &[Vec3], a: f64, h: f64, ts: &[f64]) -> Vec3 {
    let mut p = b.to_vec();
    for (k, t) in ts.iter().enumerate() {
        let x = (t - a) / h;
        for i in 0..p.len() - 1 - k {
            p[i] = p[i] * (1.0 - x) + p[i + 1] * x;
        }
    }
    p[0]
}

/// The clamped knots of a spline of degree `p` over `breaks` (rising) with every inner break
/// `mult` times.
pub fn knots_of(p: usize, breaks: &[f64], mult: &[usize]) -> Vec<f64> {
    let last = breaks.len() - 1;
    let mut u = vec![breaks[0]; p + 1];
    for i in 1..last {
        u.extend(std::iter::repeat_n(breaks[i], mult[i]));
    }
    u.extend(std::iter::repeat_n(breaks[last], p + 1));
    u
}

/// The control points of the spline of degree `p` made of the Bézier `pieces` between the
/// `breaks`, with the knots of [`knots_of`]: the pieces must join at each break as smoothly
/// as its multiplicity says (`p - mult` times).
pub fn controls_of(p: usize, breaks: &[f64], mult: &[usize], pieces: &[Vec<Vec3>]) -> Vec<Vec3> {
    let u = knots_of(p, breaks, mult);
    let n = u.len() - p - 1;
    // the piece starting at each knot that has one after it
    let mut piece = vec![0; u.len()];
    let mut k = 0;
    for i in 0..u.len() {
        while k + 2 < breaks.len() && breaks[k + 1] <= u[i] {
            k += 1;
        }
        piece[i] = k;
    }
    (0..n)
        .map(|i| {
            // of the pieces the control point acts on the longest (looked at from a short one
            // far away, rounding grows)
            let (first, last) = (piece[i], piece[i + p + 1]);
            let end = last + usize::from(u[i + p + 1] > breaks[last]);
            let long = |k: &usize| breaks[k + 1] - breaks[*k];
            let by = |a: &usize, b: &usize| long(a).total_cmp(&long(b));
            let k = (first..end.max(first + 1)).max_by(by).unwrap_or(first);
            blossom(
                &pieces[k],
                breaks[k],
                breaks[k + 1] - breaks[k],
                &u[i + 1..=i + p],
            )
        })
        .collect()
}

/// The Bézier piece of degree five over a span of length `h` with the given place, first and
/// second derivative at both ends.
pub fn quintic(h: f64, a: [Vec3; 3], b: [Vec3; 3]) -> Vec<Vec3> {
    let hh = h * h / 20.0;
    vec![
        a[0],
        a[0] + a[1] * (h / 5.0),
        a[0] + a[1] * (0.4 * h) + a[2] * hh,
        b[0] - b[1] * (0.4 * h) + b[2] * hh,
        b[0] - b[1] * (h / 5.0),
        b[0],
    ]
}

/// The slopes of the C2 cubic spline through values at `x` (rising): `rows[i * m + c]` is value
/// `c` at `x[i]`. Closed, the last value is the first again and the spline runs on smoothly
/// through it; open, it has no curvature at its ends.
fn slopes(x: &[f64], rows: &[Vec3], m: usize, closed: bool) -> Result<Vec<Vec3>, Error> {
    let k = x.len();
    let n = if closed { k - 1 } else { k };
    let h: Vec<f64> = x.windows(2).map(|w| w[1] - w[0]).collect();
    if h.iter().any(|h| *h <= 0.0) {
        return Err(Error::Invalid("the parameters do not rise"));
    }
    let chord = |i: usize, c: usize| (rows[(i + 1) * m + c] - rows[i * m + c]) * (1.0 / h[i]);
    let mut a = vec![0.0; n * n];
    let mut rhs = vec![Vec3::ZERO; n * m];
    for i in 0..n {
        let (before, after) = if closed {
            (Some((i + n - 1) % n), Some(i))
        } else {
            (i.checked_sub(1), (i + 1 < n).then_some(i))
        };
        // the second derivatives of the two pieces at the place are one (or none at an end)
        if let Some(j) = before {
            a[i * n + (i + n - 1) % n] += 1.0 / h[j];
            a[i * n + i] += 2.0 / h[j];
        }
        if let Some(j) = after {
            a[i * n + i] += 2.0 / h[j];
            a[i * n + (i + 1) % n] += 1.0 / h[j];
        }
        for c in 0..m {
            let mut sum = Vec3::ZERO;
            for j in [before, after].into_iter().flatten() {
                sum += chord(j, c) * (3.0 / h[j]);
            }
            rhs[i * m + c] = sum;
        }
    }
    solve(a, n, &mut rhs, m)?;
    if closed {
        rhs.extend_from_within(0..m);
    }
    Ok(rhs)
}

/// The knots and the control points of the closed cubic splines through the values at
/// `params` (from 0 to 1): `rows[i * m + c]` is value `c` at `params[i]`, the last row the
/// first again. Where they close they run on as smoothly as elsewhere (C2).
pub fn closed_cubic(
    params: &[f64],
    rows: &[Vec3],
    m: usize,
) -> Result<(Vec<f64>, Vec<Vec3>), Error> {
    let k = params.len();
    if k < 4 || rows.len() != k * m {
        return Err(Error::Invalid("too few places for a closed curve"));
    }
    let d = slopes(params, rows, m, true)?;
    let mult = vec![1; k];
    let mut out = vec![Vec3::ZERO; (k + 2) * m];
    for c in 0..m {
        let at = |i: usize| (rows[i * m + c], d[i * m + c]);
        let pieces: Vec<Vec<Vec3>> = (0..k - 1)
            .map(|i| {
                let (h, (p, s), (q, t)) = (params[i + 1] - params[i], at(i), at(i + 1));
                vec![p, p + s * (h / 3.0), q - t * (h / 3.0), q]
            })
            .collect();
        for (j, p) in controls_of(3, params, &mult, &pieces)
            .into_iter()
            .enumerate()
        {
            out[j * m + c] = p;
        }
    }
    Ok((knots_of(3, params, &mult), out))
}

/// The knots and the control points of the cubic splines through the values at `params`
/// (rising) that leave the first and arrive at the last with the slopes `ends`: `rows[i * m +
/// c]` is value `c` at `params[i]`, and so are the control points ordered.
pub fn clamped_cubic(
    params: &[f64],
    rows: &[Vec4],
    m: usize,
    ends: &[Vec<Vec4>; 2],
) -> Result<(Vec<f64>, Vec<Vec4>), Error> {
    let k = params.len();
    if k < 2 || rows.len() != k * m || ends.iter().any(|e| e.len() != m) {
        return Err(Error::Invalid("too few places for a curve"));
    }
    let h: Vec<f64> = params.windows(2).map(|w| w[1] - w[0]).collect();
    if h.iter().any(|h| h.is_nan() || *h <= 0.0) {
        return Err(Error::Invalid("the parameters do not rise"));
    }
    // the slopes that give one second derivative at every place between: a tridiagonal system
    let mut over = vec![0.0; k];
    let mut d = vec![Vec4::ZERO; k * m];
    d[..m].copy_from_slice(&ends[0]);
    d[(k - 1) * m..].copy_from_slice(&ends[1]);
    for i in 1..k - 1 {
        let (a, b) = (1.0 / h[i - 1], 1.0 / h[i]);
        let pivot = 2.0 * (a + b) - a * over[i - 1];
        over[i] = b / pivot;
        for c in 0..m {
            let (p, q, r) = (
                rows[(i - 1) * m + c],
                rows[i * m + c],
                rows[(i + 1) * m + c],
            );
            let rhs = (q - p) * (3.0 * a * a) + (r - q) * (3.0 * b * b);
            d[i * m + c] = (rhs - d[(i - 1) * m + c] * a) * (1.0 / pivot);
        }
    }
    for i in (1..k - 1).rev() {
        for c in 0..m {
            let next = d[(i + 1) * m + c];
            d[i * m + c] = d[i * m + c] - next * over[i];
        }
    }
    let mut out = Vec::with_capacity((k + 2) * m);
    out.extend_from_slice(&rows[..m]);
    for i in 0..k {
        let before = if i > 0 { h[i - 1] } else { 0.0 };
        let after = if i + 1 < k { h[i] } else { 0.0 };
        for c in 0..m {
            let (p, s) = (rows[i * m + c], d[i * m + c]);
            // the blossom of the piece at the place and the ones beside it
            let mut x = p + s * ((after - before) / 3.0);
            if before > 0.0 && after > 0.0 {
                let chord = (rows[(i + 1) * m + c] - p) * (6.0 / after);
                let bend = (chord - s * 4.0 - d[(i + 1) * m + c] * 2.0) * (1.0 / after);
                x = x - bend * (before * after / 6.0);
            }
            out.push(x);
        }
    }
    out.extend_from_slice(&rows[(k - 1) * m..]);
    Ok((knots_of(3, params, &vec![1; k]), out))
}

/// The surface through the rows of control points `rows` (each `n` long, over the knots
/// `knots_u` of degree `p`) at `params`, closed across them: the last row is the first again.
pub fn skin_closed(
    p: usize,
    knots_u: &[f64],
    rows: &[Vec3],
    params: &[f64],
) -> Result<NurbsSurface, Error> {
    let n = knots_u.len() - p - 1;
    let (knots_v, ctrl) = closed_cubic(params, rows, n)?;
    let nv = ctrl.len() / n;
    let net = (0..n * nv).map(|k| Vec4::from_point(ctrl[(k % nv) * n + k / nv], 1.0));
    NurbsSurface::from_homogeneous((p, 3), (knots_u.to_vec(), knots_v), (n, nv), net.collect())
}

/// A function that rises through given values: smooth to the second derivative where such a
/// spline rises all along, else to the first.
#[derive(Clone, Debug)]
pub struct Rising {
    x: Vec<f64>,
    y: Vec<f64>,
    slope: Vec<f64>,
}

impl Rising {
    /// Through `y` at `x` (both rising). `closed`: running on after the last as after the
    /// first, by the whole of `y` further.
    pub fn new(x: Vec<f64>, y: Vec<f64>, closed: bool) -> Result<Rising, Error> {
        if x.len() < 2 || x.len() != y.len() {
            return Err(Error::Invalid("too few values"));
        }
        if x.windows(2).chain(y.windows(2)).any(|w| w[1] <= w[0]) {
            return Err(Error::Invalid("the values do not rise"));
        }
        let n = x.len();
        // (what it is more than straight closes on itself)
        let straight = (y[n - 1] - y[0]) / (x[n - 1] - x[0]);
        let one = |v: f64| Vec3::new(v, 0.0, 0.0);
        let rows: Vec<Vec3> = (0..n)
            .map(|i| one(y[i] - y[0] - straight * (x[i] - x[0])))
            .collect();
        let slope: Vec<f64> = if n == 2 {
            vec![straight; 2]
        } else {
            let s = slopes(&x, &rows, 1, closed)?;
            s.iter().map(|s| s.x + straight).collect()
        };
        let mut r = Rising { x, y, slope };
        let chord = |i: usize| (r.y[i + 1] - r.y[i]) / (r.x[i + 1] - r.x[i]);
        // (enough for each cubic to rise all along)
        let fine = |i: usize, s: f64| s > 0.0 && s < 2.9 * chord(i);
        let good = (0..n - 1).all(|i| fine(i, r.slope[i]) && fine(i, r.slope[i + 1]));
        if !good {
            // slopes between those of the two sides (the weighted harmonic mean)
            let mid = |i: usize, j: usize| {
                let (hi, hj) = (r.x[i + 1] - r.x[i], r.x[j + 1] - r.x[j]);
                let (wi, wj) = (2.0 * hj + hi, hj + 2.0 * hi);
                (wi + wj) / (wi / chord(i) + wj / chord(j))
            };
            let slope = (0..n)
                .map(|i| match (i, closed) {
                    (0, true) => mid(n - 2, 0),
                    (0, false) => chord(0),
                    (i, true) if i == n - 1 => mid(n - 2, 0),
                    (i, false) if i == n - 1 => chord(n - 2),
                    (i, _) => mid(i - 1, i),
                })
                .collect();
            r.slope = slope;
        }
        Ok(r)
    }

    /// Value, first and second derivative at `x` (within the ends); at one of the given
    /// places those of the piece `after` it, or of the one before.
    pub fn at(&self, x: f64, after: bool) -> [f64; 3] {
        let last = self.x.len() - 2;
        let k = self
            .x
            .partition_point(|&a| if after { a <= x } else { a < x });
        let k = k.saturating_sub(1).min(last);
        let h = self.x[k + 1] - self.x[k];
        let t = (x - self.x[k]) / h;
        let (y0, y1) = (self.y[k], self.y[k + 1]);
        let (a, b) = (self.slope[k] * h, self.slope[k + 1] * h);
        // y0 + a t + c t² + d t³
        let c = 3.0 * (y1 - y0) - 2.0 * a - b;
        let d = 2.0 * (y0 - y1) + a + b;
        [
            y0 + t * (a + t * (c + t * d)),
            (a + t * (2.0 * c + 3.0 * t * d)) / h,
            (2.0 * c + 6.0 * t * d) / (h * h),
        ]
    }

    /// Where the function has the value `y`.
    pub fn inverse(&self, y: f64) -> f64 {
        let (mut lo, mut hi) = (self.x[0], self.x[self.x.len() - 1]);
        for _ in 0..80 {
            let mid = 0.5 * (lo + hi);
            if self.at(mid, true)[0] < y {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        0.5 * (lo + hi)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::NurbsCurve;

    #[test]
    fn a_clamped_spline_gives_a_cubic_back() {
        let f = |x: f64| Vec4::new(x * x * x - x, 2.0 * x * x, 1.0 - x, 1.0);
        let d = |x: f64| Vec4::new(3.0 * x * x - 1.0, 4.0 * x, -1.0, 0.0);
        let x = [0.0, 0.1, 0.35, 0.5, 0.9, 1.0];
        let rows: Vec<Vec4> = x.iter().map(|x| f(*x)).collect();
        let (knots, ctrl) = clamped_cubic(&x, &rows, 1, &[vec![d(0.0)], vec![d(1.0)]]).unwrap();
        let c = nurbs_curve(knots, ctrl);
        for k in 0..=20 {
            let t = k as f64 / 20.0;
            assert!((c.point_at(t) - f(t).project()).length() < 1e-12);
        }
    }

    fn nurbs_curve(knots: Vec<f64>, ctrl: Vec<Vec4>) -> crate::NurbsCurve {
        crate::NurbsCurve::from_homogeneous(3, knots, ctrl).unwrap()
    }

    #[test]
    fn pieces_that_join_smoothly_become_one_spline() {
        // a polynomial of degree 5 cut in uneven pieces is that polynomial with any knots
        let f = |t: f64| {
            Vec3::new(
                t.powi(5) - 2.0 * t * t,
                3.0 * t.powi(4) - t,
                1.0 + t.powi(3),
            )
        };
        let d = |t: f64| {
            Vec3::new(
                5.0 * t.powi(4) - 4.0 * t,
                12.0 * t.powi(3) - 1.0,
                3.0 * t * t,
            )
        };
        let dd = |t: f64| Vec3::new(20.0 * t.powi(3) - 4.0, 36.0 * t * t, 6.0 * t);
        let breaks = [0.0, 0.1, 0.5, 0.55, 1.0];
        let pieces: Vec<Vec<Vec3>> = breaks
            .windows(2)
            .map(|w| {
                let e = |t: f64| [f(t), d(t), dd(t)];
                quintic(w[1] - w[0], e(w[0]), e(w[1]))
            })
            .collect();
        for mult in [[0, 1, 1, 1, 0], [0, 3, 3, 3, 0], [0, 5, 3, 4, 0]] {
            let ctrl = controls_of(5, &breaks, &mult, &pieces);
            let c = NurbsCurve::new_bspline(5, knots_of(5, &breaks, &mult), &ctrl).unwrap();
            for k in 0..=50 {
                let t = k as f64 / 50.0;
                assert!((c.point_at(t) - f(t)).length() < 1e-12, "{mult:?} {t}");
            }
        }
    }

    #[test]
    fn a_closed_cubic_goes_through_its_points_and_runs_on_where_it_closes() {
        let n = 12;
        let round = |k: usize| {
            let a = std::f64::consts::TAU * k as f64 / n as f64;
            Vec3::new(10.0 * a.cos(), 6.0 * a.sin(), (2.0 * a).sin())
        };
        let mut pts: Vec<Vec3> = (0..n).map(round).collect();
        pts.push(pts[0]);
        // (places not even)
        let params: Vec<f64> = (0..=n)
            .map(|k| {
                let t = k as f64 / n as f64;
                t + 0.02 * (std::f64::consts::TAU * t).sin()
            })
            .collect();
        let (knots, ctrl) = closed_cubic(&params, &pts, 1).unwrap();
        let c = NurbsCurve::new_bspline(3, knots, &ctrl).unwrap();
        for (p, t) in pts.iter().zip(&params) {
            assert!((c.point_at(*t) - *p).length() < 1e-12);
        }
        let (a, b) = (c.derivs_at(0.0, 2), c.derivs_at(1.0, 2));
        for k in 0..3 {
            assert!((a[k] - b[k]).length() < 1e-9 * (1.0 + a[k].length()), "{k}");
        }
    }

    #[test]
    fn rising_functions_rise() {
        let r = Rising::new(vec![0.0, 0.3, 1.0], vec![0.0, 0.4, 1.0], false).unwrap();
        assert!((r.at(0.3, true)[0] - 0.4).abs() < 1e-14);
        assert!((r.at(0.3, true)[2] - r.at(0.3, false)[2]).abs() < 1e-9);
        assert!((r.at(r.inverse(0.7), true)[0] - 0.7).abs() < 1e-12);
        // values that would make a smooth spline turn back
        let r = Rising::new(vec![0.0, 0.1, 0.2, 1.0], vec![0.0, 0.01, 0.9, 1.0], true).unwrap();
        let mut last = -1.0;
        for k in 0..=1000 {
            let [y, d, _] = r.at(k as f64 / 1000.0, true);
            assert!(y > last && d >= 0.0);
            last = y;
        }
        let (a, b) = (r.at(0.0, true), r.at(1.0, false));
        assert!((a[1] - b[1]).abs() < 1e-12);
    }
}
