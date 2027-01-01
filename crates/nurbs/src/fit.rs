//! Interpolation of points by B-spline curves and surfaces, global and local, least-squares
//! approximation, and offset surfaces (The NURBS Book, Chapter 9).

use crate::basis::{basis_funs, find_span};
use crate::curve::NurbsCurve;
use crate::math::Vec3;
use crate::surface::NurbsSurface;
use crate::Error;

/// Chord-length parameters of a point sequence in `[0, 1]`.
fn chord_params(pts: &[Vec3]) -> Result<Vec<f64>, Error> {
    let mut d = vec![0.0];
    for w in pts.windows(2) {
        d.push(d.last().copied().unwrap_or(0.0) + (w[1] - w[0]).length());
    }
    let total = *d.last().ok_or(Error::Invalid("no points"))?;
    if total < 1e-14 {
        return Err(Error::Invalid("coincident points"));
    }
    Ok(d.iter().map(|x| x / total).collect())
}

/// Knot vector by averaging the parameters (eq. 9.8).
pub(crate) fn averaged_knots(params: &[f64], p: usize) -> Vec<f64> {
    let n = params.len() - 1;
    let mut u = vec![0.0; p + 1];
    for j in 1..=n - p {
        u.push(params[j..j + p].iter().sum::<f64>() / p as f64);
    }
    u.extend(std::iter::repeat_n(1.0, p + 1));
    u
}

/// Solve `A x = b` for several right-hand sides at once (`rhs[k * m + c]`, dense, pivoting).
pub(crate) fn solve(mut a: Vec<f64>, n: usize, rhs: &mut [Vec3], m: usize) -> Result<(), Error> {
    for col in 0..n {
        let piv = (col..n)
            .max_by(|&i, &j| a[i * n + col].abs().total_cmp(&a[j * n + col].abs()))
            .ok_or(Error::Invalid("empty system"))?;
        if a[piv * n + col].abs() < 1e-14 {
            return Err(Error::Invalid("singular interpolation system"));
        }
        if piv != col {
            for k in 0..n {
                a.swap(piv * n + k, col * n + k);
            }
            for c in 0..m {
                rhs.swap(piv * m + c, col * m + c);
            }
        }
        let d = a[col * n + col];
        for r in col + 1..n {
            let f = a[r * n + col] / d;
            if f == 0.0 {
                continue;
            }
            for k in col..n {
                a[r * n + k] -= f * a[col * n + k];
            }
            for c in 0..m {
                rhs[r * m + c] = rhs[r * m + c] - rhs[col * m + c] * f;
            }
        }
    }
    for r in (0..n).rev() {
        for c in 0..m {
            let mut v = rhs[r * m + c];
            for k in r + 1..n {
                v = v - rhs[k * m + c] * a[r * n + k];
            }
            rhs[r * m + c] = v * (1.0 / a[r * n + r]);
        }
    }
    Ok(())
}

/// Collocation matrix `N_j(params_k)`.
pub(crate) fn collocation(params: &[f64], knots: &[f64], p: usize) -> Vec<f64> {
    let n = params.len();
    let mut a = vec![0.0; n * n];
    for (k, &u) in params.iter().enumerate() {
        let span = find_span(n - 1, p, u, knots);
        let b = basis_funs(span, u, p, knots);
        for (j, v) in b.iter().enumerate() {
            a[k * n + span - p + j] = *v;
        }
    }
    a
}

/// The least-squares curve of degree `p` with `n` control points through the first and last of
/// `points` (A9.7, Eq. 9.63–9.67): parameters by chord length, the knots spread so every span
/// holds data (Eq. 9.68–9.69), the inner control points those making the sum of squared
/// distances at the parameters least. With as many control points as points, it interpolates.
pub fn approximate_curve(points: &[Vec3], p: usize, n: usize) -> Result<NurbsCurve, Error> {
    let m = points.len();
    if p == 0 || n <= p || n > m {
        return Err(Error::Invalid("need degree < control points <= points"));
    }
    if n == m {
        return interpolate_curve(points, p);
    }
    let params = chord_params(points)?;
    Ok(fit_with(points, &params, p, n)?.0)
}

/// The least-squares curve of `n` control points at `params` (as [`approximate_curve`]), and its
/// largest distance from a point at the point's own parameter.
fn fit_with(
    points: &[Vec3],
    params: &[f64],
    p: usize,
    n: usize,
) -> Result<(NurbsCurve, f64), Error> {
    let m = points.len();
    let mut knots = vec![params[0]; p + 1];
    let d = m as f64 / (n - p) as f64;
    for j in 1..n - p {
        let x = j as f64 * d;
        let i = (x.floor() as usize).clamp(1, m - 1);
        let alpha = x - i as f64;
        knots.push((1.0 - alpha) * params[i - 1] + alpha * params[i]);
    }
    knots.extend(std::iter::repeat_n(params[m - 1], p + 1));
    let ctrl = least_squares_controls(params, points, p, &knots, Some((points[0], points[m - 1])))?;
    let c = NurbsCurve::new_bspline(p, knots, &ctrl)?;
    let err = params
        .iter()
        .zip(points)
        .map(|(&u, &q)| (c.point_at(u) - q).length())
        .fold(0.0, f64::max);
    Ok((c, err))
}

/// The least-squares curve of degree `p` (as [`approximate_curve`]) with the fewest control
/// points that passes within `tol` of every point, measured at the point's own parameter (an
/// upper bound of its distance from the curve); at worst the interpolating curve.
pub fn approximate_curve_within(points: &[Vec3], p: usize, tol: f64) -> Result<NurbsCurve, Error> {
    let m = points.len();
    if p == 0 || m <= p {
        return Err(Error::Invalid("too few points for degree"));
    }
    let params = chord_params(points)?;
    let fits = |n: usize| -> Option<NurbsCurve> {
        if n >= m {
            return interpolate_curve(points, p).ok();
        }
        fit_with(points, &params, p, n)
            .ok()
            .filter(|(_, e)| *e <= tol)
            .map(|(c, _)| c)
    };
    // doubling to a count that fits, then halving the gap to the fewest
    let (mut bad, mut n) = (p, p + 1);
    let mut good = loop {
        match fits(n) {
            Some(c) => break (n, c),
            None if n >= m => return interpolate_curve(points, p),
            None => {
                bad = n;
                n = (2 * n).min(m);
            }
        }
    };
    while good.0 - bad > 1 {
        let mid = (good.0 + bad) / 2;
        match fits(mid) {
            Some(c) => good = (mid, c),
            None => bad = mid,
        }
    }
    Ok(good.1)
}

/// Least-squares control points of a degree-`p` B-spline with the given `knots` for the
/// samples `values` at `params`; with `ends`, the first and last control points are those
/// (a clamped curve then starts and ends exactly there). A tiny second-difference smoothing
/// keeps spans without samples well defined.
pub fn least_squares_controls(
    params: &[f64],
    values: &[Vec3],
    p: usize,
    knots: &[f64],
    ends: Option<(Vec3, Vec3)>,
) -> Result<Vec<Vec3>, Error> {
    let n = knots
        .len()
        .checked_sub(p + 1)
        .ok_or(Error::Invalid("knot vector too short"))?;
    if n < 2 || params.len() != values.len() {
        return Err(Error::Invalid("bad least-squares input"));
    }
    let (first, m) = if ends.is_some() {
        (1, n.saturating_sub(2))
    } else {
        (0, n)
    };
    if m == 0 {
        let (a, b) = ends.ok_or(Error::Invalid("no unknowns"))?;
        return Ok(vec![a, b]);
    }
    let mut ata = vec![0.0; m * m];
    let mut atb = vec![Vec3::ZERO; m];
    let (lo, hi) = (knots[p], knots[n]);
    for (&u, &x) in params.iter().zip(values) {
        let u = u.clamp(lo, hi);
        let span = crate::basis::find_span(n - 1, p, u, knots);
        let b = crate::basis::basis_funs(span, u, p, knots);
        let mut rhs = x;
        let mut row: Vec<(usize, f64)> = Vec::with_capacity(p + 1);
        for (k, &w) in b.iter().enumerate() {
            let j = span - p + k;
            match ends {
                Some((a, _)) if j == 0 => rhs = rhs - a * w,
                Some((_, z)) if j == n - 1 => rhs = rhs - z * w,
                _ => row.push((j - first, w)),
            }
        }
        for &(i, wi) in &row {
            atb[i] += rhs * wi;
            for &(j, wj) in &row {
                ata[i * m + j] += wi * wj;
            }
        }
    }
    let trace = (0..m).map(|i| ata[i * m + i]).sum::<f64>().max(1e-300);
    let lambda = 1e-10 * trace / m as f64;
    // second differences of the unknowns (fixed ends take part through the right-hand side)
    for i in 0..m.saturating_sub(2) {
        let d = [(i, 1.0), (i + 1, -2.0), (i + 2, 1.0)];
        for &(a, wa) in &d {
            for &(b, wb) in &d {
                ata[a * m + b] += lambda * wa * wb;
            }
        }
    }
    if m < 3 {
        for i in 0..m {
            ata[i * m + i] += lambda;
        }
    }
    solve(ata, m, &mut atb, 1)?;
    Ok(match ends {
        Some((a, z)) => std::iter::once(a)
            .chain(atb)
            .chain(std::iter::once(z))
            .collect(),
        None => atb,
    })
}

/// Global interpolation of `points` at the rising parameters `params` (in `[0, 1]`, first 0 and
/// last 1) by a degree-`p` B-spline curve with averaged knots: curves interpolated at the same
/// parameters share their knot vector.
pub fn interpolate_curve_at(
    points: &[Vec3],
    params: &[f64],
    p: usize,
) -> Result<NurbsCurve, Error> {
    if p == 0 || points.len() <= p || params.len() != points.len() {
        return Err(Error::Invalid("too few points for degree"));
    }
    let knots = averaged_knots(params, p);
    let a = collocation(params, &knots, p);
    let mut rhs = points.to_vec();
    solve(a, points.len(), &mut rhs, 1)?;
    NurbsCurve::new_bspline(p, knots, &rhs)
}

/// Global interpolation of `points` by a degree-`p` B-spline curve (chord-length parameters).
pub fn interpolate_curve(points: &[Vec3], p: usize) -> Result<NurbsCurve, Error> {
    if p == 0 || points.len() <= p {
        return Err(Error::Invalid("too few points for degree"));
    }
    let params = chord_params(points)?;
    let knots = averaged_knots(&params, p);
    let a = collocation(&params, &knots, p);
    let mut rhs = points.to_vec();
    solve(a, points.len(), &mut rhs, 1)?;
    NurbsCurve::new_bspline(p, knots, &rhs)
}

/// Global interpolation of `points` (chord-length parameters in `[0, 1]`) by a B-spline
/// curve of degree at most `p` that also takes the derivatives `start` at its start (the
/// first, then the second, as many as given) and `end` at its end, with respect to that
/// parameter (The NURBS Book 9.2.2, generalised): each derivative adds a control point, the
/// knots averaged over the parameters with the ends repeated once for each.
pub fn interpolate_curve_ends(
    points: &[Vec3],
    p: usize,
    start: &[Vec3],
    end: &[Vec3],
) -> Result<NurbsCurve, Error> {
    if points.len() < 2 {
        return Err(Error::Invalid("too few points"));
    }
    interpolate_curve_ends_at(points, &chord_params(points)?, p, start, end)
}

/// The same at the rising parameters `params` (in `[0, 1]`, first 0 and last 1): curves
/// interpolated at the same parameters share their knot vector.
pub fn interpolate_curve_ends_at(
    points: &[Vec3],
    params: &[f64],
    p: usize,
    start: &[Vec3],
    end: &[Vec3],
) -> Result<NurbsCurve, Error> {
    if start.len() > 2 || end.len() > 2 {
        return Err(Error::Invalid(
            "only first and second derivatives at the ends",
        ));
    }
    if points.len() < 2 || params.len() != points.len() {
        return Err(Error::Invalid("too few points"));
    }
    let n = points.len() + start.len() + end.len();
    let p = p.min(n - 1);
    if p == 0 {
        return Err(Error::Invalid("too few points for degree"));
    }
    let mut aug = vec![0.0; start.len()];
    aug.extend_from_slice(params);
    aug.extend(std::iter::repeat_n(1.0, end.len()));
    let knots = averaged_knots(&aug, p);
    let mut a = vec![0.0; n * n];
    let mut rhs: Vec<Vec3> = Vec::with_capacity(n);
    let mut row = 0;
    let put = |a: &mut Vec<f64>, row: usize, u: f64, d: usize| {
        let span = find_span(n - 1, p, u, &knots);
        let ders = crate::basis::ders_basis_funs(span, u, p, d, &knots);
        for (j, v) in ders[d].iter().enumerate() {
            a[row * n + span - p + j] = *v;
        }
    };
    for (k, &u) in params.iter().enumerate() {
        put(&mut a, row, u, 0);
        rhs.push(points[k]);
        row += 1;
        // the end derivatives next to their ends, keeping the matrix banded
        if k == 0 {
            for (d, v) in start.iter().enumerate() {
                put(&mut a, row, 0.0, d + 1);
                rhs.push(*v);
                row += 1;
            }
        }
        if k + 2 == params.len() {
            for (d, v) in end.iter().enumerate().rev() {
                put(&mut a, row, 1.0, d + 1);
                rhs.push(*v);
                row += 1;
            }
        }
    }
    solve(a, n, &mut rhs, 1)?;
    NurbsCurve::new_bspline(p, knots, &rhs)
}

/// Global tensor-product interpolation of a `nu × nv` grid (`grid[i * nv + j]`) by a surface of
/// degrees `(pu, pv)`.
pub fn interpolate_surface(
    grid: &[Vec3],
    nu: usize,
    nv: usize,
    pu: usize,
    pv: usize,
) -> Result<NurbsSurface, Error> {
    if grid.len() != nu * nv || nu <= pu || nv <= pv {
        return Err(Error::Invalid("grid too small for degrees"));
    }
    // parameters: average of the chord-length parameters over all rows / columns; a row or
    // column collapsed to one point (a pole) has none and is left out
    let average = |lines: Vec<Vec<Vec3>>, n: usize| -> Result<Vec<f64>, Error> {
        let params: Vec<Vec<f64>> = lines.iter().filter_map(|l| chord_params(l).ok()).collect();
        if params.is_empty() {
            return Err(Error::Invalid("coincident points"));
        }
        let mut avg = vec![0.0; n];
        for t in &params {
            for (k, t) in t.iter().enumerate() {
                avg[k] += t / params.len() as f64;
            }
        }
        Ok(avg)
    };
    let ub = average(
        (0..nv)
            .map(|j| (0..nu).map(|i| grid[i * nv + j]).collect())
            .collect(),
        nu,
    )?;
    let vb = average(
        (0..nu)
            .map(|i| grid[i * nv..(i + 1) * nv].to_vec())
            .collect(),
        nv,
    )?;
    let ku = averaged_knots(&ub, pu);
    let kv = averaged_knots(&vb, pv);
    // along u for every column (rhs rows = u index, columns = v index)
    let mut q = grid.to_vec();
    solve(collocation(&ub, &ku, pu), nu, &mut q, nv)?;
    // along v for every row: transpose, solve, transpose back
    let mut t: Vec<Vec3> = (0..nv)
        .flat_map(|j| (0..nu).map(move |i| (i, j)))
        .map(|(i, j)| q[i * nv + j])
        .collect();
    solve(collocation(&vb, &kv, pv), nv, &mut t, nu)?;
    let ctrl: Vec<Vec3> = (0..nu)
        .flat_map(|i| (0..nv).map(move |j| (i, j)))
        .map(|(i, j)| t[j * nu + i])
        .collect();
    NurbsSurface::new(pu, pv, ku, kv, nu, nv, &ctrl, &vec![1.0; nu * nv])
}

/// Unit tangents at `points` for local interpolation (The NURBS Book Eq. 9.29–9.31, Akima's
/// rule in 3D): the tangent at an inner Q_k blends the chords q_k = Q_k − Q_(k−1) and q_(k+1)
/// by how much the chords turn on their far sides, so a straight run keeps its direction into a
/// bend and a corner between straight runs is split evenly; the weights near the ends use two
/// chords extrapolated past each end (q_0 = 2q_1 − q_2, q_(−1) = 2q_0 − q_1, likewise at the far
/// end). The end tangents are those of the parabola through the first (last) three points at
/// chord-length spacing: the same as the book's rule for evenly spaced points, but that one
/// turns back where the first chord is much shorter than the second (2q_1 − q_2 points
/// backwards). Fails on coincident points and where the points turn straight back.
fn local_tangents(points: &[Vec3]) -> Result<Vec<Vec3>, Error> {
    let n = points.len() - 1;
    let total: f64 = points.windows(2).map(|w| (w[1] - w[0]).length()).sum();
    // q[k + 1] holds the chord q_k, k = -1..=n + 2
    let mut q = vec![Vec3::ZERO; n + 4];
    for k in 1..=n {
        let c = points[k] - points[k - 1];
        if c.length() <= 1e-12 * total || c.length().is_nan() {
            return Err(Error::Invalid("coincident points"));
        }
        q[k + 1] = c;
    }
    if n == 1 {
        q = vec![q[2]; 5];
    } else {
        q[1] = q[2] * 2.0 - q[3];
        q[0] = q[1] * 2.0 - q[2];
        q[n + 2] = q[n + 1] * 2.0 - q[n];
        q[n + 3] = q[n + 2] * 2.0 - q[n + 1];
    }
    // the derivative at the first end of the parabola through three points `near`, `far` chords
    // in (Bessel's end condition)
    let parabola = |near: Vec3, far: Vec3| -> Vec3 {
        let (h1, h2) = (near.length(), far.length());
        let (s1, s2) = (near / h1, far / h2);
        let f = h1 / (h1 + h2);
        s1 * (1.0 + f) - s2 * f
    };
    (0..=n)
        .map(|k| {
            // the chords q_(k-1), q_k, q_(k+1), q_(k+2)
            let (a, b, c, d) = (q[k], q[k + 1], q[k + 2], q[k + 3]);
            let (v, scale) = if n >= 2 && k == 0 {
                (parabola(c, d), 1.0)
            } else if n >= 2 && k == n {
                (parabola(b * -1.0, a * -1.0) * -1.0, 1.0)
            } else {
                let near = a.cross(b).length();
                let far = c.cross(d).length();
                let size = a.length() * b.length() + c.length() * d.length();
                let alpha = if near + far <= 1e-12 * size {
                    0.5
                } else {
                    near / (near + far)
                };
                (b * (1.0 - alpha) + c * alpha, b.length() + c.length())
            };
            let len = v.length();
            if len > 1e-9 * scale {
                Ok(v / len)
            } else {
                Err(Error::Invalid("points turn back"))
            }
        })
        .collect()
}

/// Knots of a C1 cubic made of Bézier pieces with the given parameter spans, mapped onto
/// `[0, 1]`: four at each end, every inner join twice.
fn double_knots(spans: &[f64]) -> Vec<f64> {
    let total: f64 = spans.iter().sum();
    let mut knots = vec![0.0; 4];
    let mut at = 0.0;
    for s in &spans[..spans.len() - 1] {
        at += s;
        knots.extend([at / total; 2]);
    }
    knots.extend([1.0; 4]);
    knots
}

/// Local cubic interpolation (The NURBS Book §9.3.4): a C1 cubic B-spline through `points`
/// built one segment at a time. The tangents come from the neighbouring chords
/// ([`local_tangents`]); each segment is the Bézier cubic whose inner points lie `α / 3` along
/// the end tangents, `α` chosen so the speed is the same at both ends and the middle
/// (Eq. 9.47–9.50); the parameter spans are the `α`s (nearly arc length) and the data points
/// between segments drop out (double knots). A segment depends only on the points up to two
/// either side of it, so moving one point leaves the shape away from it as it was (the knots
/// are spread over the new length).
pub fn interpolate_curve_local(points: &[Vec3]) -> Result<NurbsCurve, Error> {
    if points.len() < 2 {
        return Err(Error::Invalid("need two points"));
    }
    let t = local_tangents(points)?;
    let n = points.len() - 1;
    let mut ctrl = Vec::with_capacity(2 * n + 2);
    let mut spans = Vec::with_capacity(n);
    ctrl.push(points[0]);
    for k in 0..n {
        let (a, b) = (points[k], points[k + 1]);
        let s = t[k] + t[k + 1];
        // a α² + b α + c = 0 with a >= 12 and c < 0: one positive root, taken without
        // cancellation
        let (qa, qb, qc) = (
            16.0 - s.dot(s),
            12.0 * (b - a).dot(s),
            -36.0 * (b - a).dot(b - a),
        );
        let root = (qb * qb - 4.0 * qa * qc).sqrt();
        let alpha = if qb >= 0.0 {
            -2.0 * qc / (qb + root)
        } else {
            (root - qb) / (2.0 * qa)
        };
        ctrl.push(a + t[k] * (alpha / 3.0));
        ctrl.push(b - t[k + 1] * (alpha / 3.0));
        spans.push(alpha);
    }
    ctrl.push(points[n]);
    NurbsCurve::new_bspline(3, double_knots(&spans), &ctrl)
}

/// Local bicubic interpolation of a `nu × nv` grid (`grid[i * nv + j]`; A9.5): a C1 bicubic
/// surface of Bézier patches through every point. The `u` steps are the chords along `u` summed
/// over all rows (likewise `v`); the derivatives at a point are the local tangents of its row
/// and column ([`local_tangents`]) times that row's or column's whole chord length; the twist is
/// the mean of the two cross differences of those derivatives (each the slope of the parabola
/// through the point and its two neighbours, one-sided at the borders). Each patch's points are
/// its corners' Hermite data in Bézier form and the inner grid points drop out (double knots).
/// The tangents are local, but the parameter steps and the derivative lengths come from whole
/// rows and columns, so moving a point also shifts the rest of its row and column a little. On
/// smooth data it is less exact than [`interpolate_surface`] (its tangents are first order on
/// uneven grids). Rows or columns collapsed to a point are refused.
pub fn interpolate_surface_local(
    grid: &[Vec3],
    nu: usize,
    nv: usize,
) -> Result<NurbsSurface, Error> {
    if nu < 2 || nv < 2 || grid.len() != nu * nv {
        return Err(Error::Invalid("need a grid of at least 2 x 2 points"));
    }
    let at = |i: usize, j: usize| grid[i * nv + j];
    let rows: Vec<Vec<Vec3>> = (0..nv)
        .map(|j| (0..nu).map(|i| at(i, j)).collect())
        .collect();
    let cols: Vec<Vec<Vec3>> = (0..nu)
        .map(|i| grid[i * nv..(i + 1) * nv].to_vec())
        .collect();
    let length = |l: &[Vec3]| -> f64 { l.windows(2).map(|w| (w[1] - w[0]).length()).sum() };
    // parameter steps: chords at each step over all lines / all chords
    let steps = |lines: &[Vec<Vec3>], n: usize| -> Result<Vec<f64>, Error> {
        let total: f64 = lines.iter().map(|l| length(l)).sum();
        if total <= 1e-14 || total.is_nan() {
            return Err(Error::Invalid("coincident points"));
        }
        Ok((0..n - 1)
            .map(|k| {
                lines
                    .iter()
                    .map(|l| (l[k + 1] - l[k]).length())
                    .sum::<f64>()
                    / total
            })
            .collect())
    };
    let (hu, hv) = (steps(&rows, nu)?, steps(&cols, nv)?);
    let mut du = vec![Vec3::ZERO; nu * nv];
    for (j, r) in rows.iter().enumerate() {
        for (i, t) in local_tangents(r)?.into_iter().enumerate() {
            du[i * nv + j] = t * length(r);
        }
    }
    let mut dv = vec![Vec3::ZERO; nu * nv];
    for (i, c) in cols.iter().enumerate() {
        for (j, t) in local_tangents(c)?.into_iter().enumerate() {
            dv[i * nv + j] = t * length(c);
        }
    }
    // slope at point k of values f(0..=n) spaced by h
    let slope = |f: &dyn Fn(usize) -> Vec3, k: usize, h: &[f64]| -> Vec3 {
        let n = h.len();
        if k == 0 {
            (f(1) - f(0)) / h[0]
        } else if k == n {
            (f(n) - f(n - 1)) / h[n - 1]
        } else {
            let (a, b) = (h[k - 1], h[k]);
            ((f(k) - f(k - 1)) * (b / a) + (f(k + 1) - f(k)) * (a / b)) / (a + b)
        }
    };
    let twist = |i: usize, j: usize| -> Vec3 {
        let along_u = slope(&|k| dv[k * nv + j], i, &hu);
        let along_v = slope(&|l| du[i * nv + l], j, &hv);
        (along_u + along_v) * 0.5
    };
    // net index -> (grid index, signed offset): the corner, then a third of the step along the
    // derivative into each neighbouring patch
    let place = |idx: usize, h: &[f64]| -> (usize, f64) {
        let n = h.len();
        if idx == 0 {
            (0, 0.0)
        } else if idx == 2 * n + 1 {
            (n, 0.0)
        } else {
            let s = (idx - 1) / 2;
            if (idx - 1).is_multiple_of(2) {
                (s, h[s] / 3.0)
            } else {
                (s + 1, -h[s] / 3.0)
            }
        }
    };
    let (mu, mv) = (2 * nu, 2 * nv);
    let mut ctrl = Vec::with_capacity(mu * mv);
    for a in 0..mu {
        let (i, x) = place(a, &hu);
        for b in 0..mv {
            let (j, y) = place(b, &hv);
            let g = i * nv + j;
            ctrl.push(grid[g] + du[g] * x + dv[g] * y + twist(i, j) * (x * y));
        }
    }
    NurbsSurface::new(
        3,
        3,
        double_knots(&hu),
        double_knots(&hv),
        mu,
        mv,
        &ctrl,
        &vec![1.0; mu * mv],
    )
}

/// Approximate offset of `s` by `dist` along its normal: the surface is sampled on an
/// `nu × nv` parameter grid, moved along the unit normal and interpolated with the given
/// degrees. Fails at degenerate points (poles).
pub fn offset_surface(
    s: &NurbsSurface,
    dist: f64,
    nu: usize,
    nv: usize,
    pu: usize,
    pv: usize,
) -> Result<NurbsSurface, Error> {
    let (u0, u1) = s.domain_u();
    let (v0, v1) = s.domain_v();
    let mut grid = Vec::with_capacity(nu * nv);
    for i in 0..nu {
        let u = u0 + (u1 - u0) * i as f64 / (nu - 1) as f64;
        for j in 0..nv {
            let v = v0 + (v1 - v0) * j as f64 / (nv - 1) as f64;
            let n = s
                .normal_at(u, v)
                .ok_or(Error::Invalid("degenerate normal"))?;
            grid.push(s.point_at(u, v) + n * dist);
        }
    }
    interpolate_surface(&grid, nu, nv, pu, pv)
}

#[cfg(test)]
mod tests {

    #[test]
    fn interpolation_takes_the_end_derivatives_asked_for() {
        let pts = [
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(3.0, 2.0, 0.0),
            Vec3::new(6.0, -1.0, 0.0),
            Vec3::new(9.0, 1.0, 0.0),
        ];
        let d0 = Vec3::new(10.0, 0.0, 0.0);
        let e0 = Vec3::new(0.0, 25.0, 0.0);
        let d1 = Vec3::new(0.0, -12.0, 0.0);
        for (start, end) in [
            (vec![d0], vec![]),
            (vec![d0, e0], vec![d1]),
            (vec![], vec![d1, Vec3::ZERO]),
        ] {
            let c = interpolate_curve_ends(&pts, 3, &start, &end).unwrap();
            let (u0, u1) = c.domain();
            // through every point, at its chord-length parameter
            for (q, t) in pts.iter().zip(chord_params(&pts).unwrap()) {
                let at = c.point_at(u0 + (u1 - u0) * t);
                assert!((at - *q).length() < 1e-9, "{q:?} {at:?}");
            }
            assert!((c.point_at(u0) - pts[0]).length() < 1e-9);
            assert!((c.point_at(u1) - pts[3]).length() < 1e-9);
            let a = c.derivs_at(u0, 2);
            for (d, v) in start.iter().enumerate() {
                assert!((a[d + 1] - *v).length() < 1e-7, "{:?} vs {v:?}", a[d + 1]);
            }
            let b = c.derivs_at(u1, 2);
            for (d, v) in end.iter().enumerate() {
                assert!((b[d + 1] - *v).length() < 1e-7, "{:?} vs {v:?}", b[d + 1]);
            }
        }
    }
    use super::*;
    use crate::primitives::{make_arc, make_extrusion};

    #[test]
    fn surface_interpolation_takes_a_row_collapsed_to_a_pole() {
        // a fan closing to a point at its first row (the strip of a fillet that ends in one)
        let (nu, nv) = (6, 5);
        let grid: Vec<Vec3> = (0..nu)
            .flat_map(|i| {
                (0..nv).map(move |j| {
                    let (s, t) = (i as f64 / (nu - 1) as f64, j as f64 / (nv - 1) as f64);
                    Vec3::new(s, s * (t - 0.5), s * s * t)
                })
            })
            .collect();
        let s = interpolate_surface(&grid, nu, nv, 3, 3).unwrap();
        let ((u0, u1), (v0, v1)) = (s.domain_u(), s.domain_v());
        for j in 0..=8 {
            let v = v0 + (v1 - v0) * j as f64 / 8.0;
            assert!(s.point_at(u0, v).length() < 1e-12);
        }
        let far = s.point_at(u1, v1);
        assert!((far - Vec3::new(1.0, 0.5, 1.0)).length() < 1e-9, "{far:?}");
    }

    #[test]
    fn curve_interpolation_passes_through_the_points() {
        let pts: Vec<Vec3> = (0..9)
            .map(|i| {
                let t = i as f64 * 0.4;
                Vec3::new(t, t.sin(), 0.1 * t * t)
            })
            .collect();
        let c = interpolate_curve(&pts, 3).unwrap();
        // the curve reaches the first and last point and stays near the samples
        assert!((c.point_at(0.0) - pts[0]).length() < 1e-9);
        assert!((c.point_at(1.0) - pts[8]).length() < 1e-9);
        let near = |p: Vec3| {
            (0..2000)
                .map(|k| (c.point_at(k as f64 / 1999.0) - p).length())
                .fold(f64::MAX, f64::min)
        };
        assert!(pts.iter().all(|&p| near(p) < 1e-3));
    }

    #[test]
    fn offset_of_a_cylinder_patch_is_a_cylinder_of_other_radius() {
        let arc = make_arc(
            Vec3::ZERO,
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
            5.0,
            0.0,
            std::f64::consts::FRAC_PI_2,
        )
        .unwrap();
        let s = make_extrusion(&arc, Vec3::new(0.0, 0.0, 4.0)).unwrap();
        let off = offset_surface(&s, 1.0, 12, 5, 3, 3).unwrap();
        let (u0, u1) = off.domain_u();
        let (v0, v1) = off.domain_v();
        let mut worst = 0.0_f64;
        for i in 0..=20 {
            for j in 0..=10 {
                let p = off.point_at(
                    u0 + (u1 - u0) * i as f64 / 20.0,
                    v0 + (v1 - v0) * j as f64 / 10.0,
                );
                worst = worst.max(
                    (p.x.hypot(p.y) - 6.0)
                        .abs()
                        .min((p.x.hypot(p.y) - 4.0).abs()),
                );
            }
        }
        assert!(worst < 2e-3, "{worst}");
    }

    #[test]
    fn least_squares_follows_points_with_few_control_points() {
        // on a line: exact with any count
        let line: Vec<Vec3> = (0..50)
            .map(|i| Vec3::new(i as f64, 2.0 * i as f64, -0.5 * i as f64))
            .collect();
        let c = approximate_curve(&line, 3, 6).unwrap();
        assert_eq!(c.control_points().len(), 6);
        let dir = Vec3::new(1.0, 2.0, -0.5) * (1.0 / 1.0f64.hypot(2.0).hypot(0.5));
        for k in 0..=100 {
            let q = c.point_at(k as f64 / 100.0);
            assert!((q - dir * q.dot(dir)).length() < 1e-9, "{k}: {q:?}");
        }
        // the ends are kept
        let wave: Vec<Vec3> = (0..200)
            .map(|i| {
                let t = i as f64 / 199.0 * std::f64::consts::TAU;
                Vec3::new(10.0 * t, 5.0 * t.sin(), 0.0)
            })
            .collect();
        let c = approximate_curve(&wave, 3, 12).unwrap();
        let (u0, u1) = c.domain();
        assert!((c.point_at(u0) - wave[0]).length() < 1e-12);
        assert!((c.point_at(u1) - wave[199]).length() < 1e-12);
        // within a tolerance with the fewest control points, more for a tighter one
        let loose = approximate_curve_within(&wave, 3, 1e-2).unwrap();
        let tight = approximate_curve_within(&wave, 3, 1e-5).unwrap();
        let (nl, nt) = (loose.control_points().len(), tight.control_points().len());
        assert!(nl < nt && nt < 200, "{nl} {nt}");
        // the distance to the curve (not only at the parameters) stays under the tolerance
        for (c, tol) in [(&loose, 1e-2), (&tight, 1e-5)] {
            for q in &wave {
                // the nearest of 2000 samples, then narrowed down between its neighbours
                let (a, b) = c.domain();
                let at = |k: f64| a + (b - a) * k / 2000.0;
                let dist = |u: f64| (c.point_at(u) - *q).length();
                let k = (0..=2000)
                    .min_by(|&i, &j| dist(at(i as f64)).total_cmp(&dist(at(j as f64))))
                    .unwrap() as f64;
                let (mut lo, mut hi) = (at((k - 1.0).max(0.0)), at((k + 1.0).min(2000.0)));
                for _ in 0..60 {
                    let (m1, m2) = (lo + (hi - lo) / 3.0, hi - (hi - lo) / 3.0);
                    if dist(m1) < dist(m2) {
                        hi = m2;
                    } else {
                        lo = m1;
                    }
                }
                let d = dist(0.5 * (lo + hi));
                assert!(d <= tol, "{d} > {tol}");
            }
        }
        // one control point fewer would not do
        let params = chord_params(&wave).unwrap();
        assert!(fit_with(&wave, &params, 3, nl - 1).unwrap().1 > 1e-2);
    }

    /// Unevenly spaced points along a twisting space curve.
    fn twisting_points(n: usize) -> Vec<Vec3> {
        (0..n)
            .map(|k| {
                let t = k as f64 * 0.45 + 0.08 * (k as f64 * 1.7).sin();
                Vec3::new(
                    4.0 * t.cos(),
                    3.0 * t.sin(),
                    0.6 * t + 0.4 * (2.0 * t).sin(),
                )
            })
            .collect()
    }

    #[test]
    fn local_cubic_interpolation_runs_through_the_points_along_their_tangents() {
        let pts = twisting_points(12);
        let c = interpolate_curve_local(&pts).unwrap();
        let n = pts.len() - 1;
        assert_eq!(c.degree(), 3);
        assert_eq!(c.control_points().len(), 2 * n + 2);
        // the data points sit at the double knots (and the ends), the curve heading along the
        // local tangents there
        let k = c.knots();
        let tangents = local_tangents(&pts).unwrap();
        for (i, q) in pts.iter().enumerate() {
            let u = match i {
                0 => 0.0,
                i if i == n => 1.0,
                i => {
                    assert_eq!(k[2 + 2 * i], k[3 + 2 * i]);
                    k[2 + 2 * i]
                }
            };
            let d = c.derivs_at(u, 1);
            assert!((d[0] - *q).length() < 1e-12, "point {i}");
            let dir = d[1] / d[1].length();
            assert!((dir - tangents[i]).length() < 1e-12, "tangent {i}");
            // the same speed from both sides (C1, not only G1)
            if i > 0 && i < n {
                let left = c.derivs_at(u - 1e-9, 1)[1];
                assert!((left - d[1]).length() < 1e-6 * d[1].length(), "join {i}");
            }
        }
        // the parameter is close to arc length: the speed varies little along the curve
        let speeds: Vec<f64> = (0..=200)
            .map(|i| c.derivs_at(i as f64 / 200.0, 1)[1].length())
            .collect();
        let (lo, hi) = speeds
            .iter()
            .fold((f64::MAX, 0.0f64), |(a, b), &s| (a.min(s), b.max(s)));
        assert!(hi / lo < 1.2, "speed {lo} .. {hi}");
    }

    #[test]
    fn local_cubic_interpolation_changes_only_near_a_moved_point() {
        let pts = twisting_points(14);
        let before = interpolate_curve_local(&pts).unwrap();
        let j = 7;
        let mut moved = pts.clone();
        moved[j] += Vec3::new(0.3, -0.2, 0.5);
        let after = interpolate_curve_local(&moved).unwrap();
        // control points 2k+1, 2k+2 belong to segment k (from Q_k to Q_(k+1)); its tangents
        // see the points Q_(k-2) ..= Q_(k+3)
        let (a, b) = (before.control_points(), after.control_points());
        for k in 0..pts.len() - 1 {
            let near = k + 3 >= j && k <= j + 2;
            for i in [2 * k + 1, 2 * k + 2] {
                let same = (a[i] - b[i]).xyz().length() == 0.0;
                assert_eq!(same, !near, "segment {k}");
            }
        }
    }

    #[test]
    fn local_cubic_interpolation_of_points_in_a_line_is_the_line() {
        let dir = Vec3::new(1.0, 2.0, -2.0) / 3.0;
        let along = [0.0, 0.5, 2.0, 2.3, 5.0, 9.0];
        let pts: Vec<Vec3> = along
            .iter()
            .map(|&s| Vec3::new(1.0, 1.0, 1.0) + dir * s)
            .collect();
        let c = interpolate_curve_local(&pts).unwrap();
        let mut last = -1.0;
        for i in 0..=100 {
            let p = c.point_at(i as f64 / 100.0) - Vec3::new(1.0, 1.0, 1.0);
            let s = p.dot(dir);
            assert!((p - dir * s).length() < 1e-12);
            assert!(s > last, "runs forward");
            last = s;
        }
        // two points make the straight segment between them
        let two = interpolate_curve_local(&pts[1..3]).unwrap();
        assert!((two.point_at(0.5) - (pts[1] + pts[2]) * 0.5).length() < 1e-12);
    }

    #[test]
    fn local_cubic_interpolation_follows_a_circle_closely() {
        // three quarters of a circle of radius 10 through 13 points
        let pts: Vec<Vec3> = (0..13)
            .map(|k| {
                let a = k as f64 * std::f64::consts::PI / 8.0;
                Vec3::new(10.0 * a.cos(), 10.0 * a.sin(), 0.0)
            })
            .collect();
        let c = interpolate_curve_local(&pts).unwrap();
        let k = c.knots();
        let off = |a: f64, b: f64| {
            (0..=100)
                .map(|i| (c.point_at(a + (b - a) * i as f64 / 100.0).length() - 10.0).abs())
                .fold(0.0, f64::max)
        };
        // inside, the tangents are exact and only the cubic's own error is left (handles of
        // a third of the arc length against the best 4/3 tan(θ/4) R: 6e-4 at 22.5 degrees);
        // the end tangents come from three points
        let (inner, whole) = (off(k[6], k[k.len() - 7]), off(0.0, 1.0));
        assert!(inner < 7e-4, "{inner}");
        assert!(whole < 1e-2, "{whole}");
    }

    #[test]
    fn local_cubic_interpolation_refuses_what_has_no_tangent() {
        let p = |x: f64| Vec3::new(x, 0.0, 0.0);
        assert!(interpolate_curve_local(&[p(0.0)]).is_err());
        assert!(interpolate_curve_local(&[p(0.0), p(1.0), p(1.0), p(2.0)]).is_err());
        assert!(interpolate_curve_local(&[p(0.0), p(1.0), p(0.0)]).is_err());
    }

    #[test]
    fn local_bicubic_interpolation_runs_through_the_grid() {
        // an uneven grid on a wavy surface
        let xs = [0.0, 0.3, 0.7, 1.2, 1.4, 2.0, 2.5];
        let ys = [0.0, 0.4, 0.6, 1.1, 1.7, 2.0];
        let f = |x: f64, y: f64| x.sin() * y.cos() + 0.2 * x * y;
        let (nu, nv) = (xs.len(), ys.len());
        let grid: Vec<Vec3> = xs
            .iter()
            .flat_map(|&x| ys.iter().map(move |&y| Vec3::new(x, y, f(x, y))))
            .collect();
        let s = interpolate_surface_local(&grid, nu, nv).unwrap();
        assert_eq!(s.degrees(), (3, 3));
        assert_eq!(s.net_size(), (2 * nu, 2 * nv));
        // the grid point (i, j) is where the i-th and j-th joins (or ends) meet
        let param = |k: &[f64], i: usize, n: usize| match i {
            0 => 0.0,
            i if i == n - 1 => 1.0,
            i => k[2 + 2 * i],
        };
        for i in 0..nu {
            for j in 0..nv {
                let (u, v) = (param(s.knots_u(), i, nu), param(s.knots_v(), j, nv));
                let d = (s.point_at(u, v) - grid[i * nv + j]).length();
                assert!(d < 1e-12, "({i}, {j}) off by {d}");
            }
        }
        // in between it stays near the surface sampled (the local tangents are first order on
        // so uneven a grid: 2.4e-2 here, global interpolation 4.6e-3; 4.8e-3 against 2.2e-3 on
        // an even grid of the same size)
        let worst = (0..=60)
            .flat_map(|a| (0..=60).map(move |b| (a as f64 / 60.0, b as f64 / 60.0)))
            .map(|(u, v)| {
                let p = s.point_at(u, v);
                (p.z - f(p.x, p.y)).abs()
            })
            .fold(0.0, f64::max);
        assert!(worst < 3e-2, "{worst}");
        // smooth across the joins: Su and Sv the same from both sides
        for i in 1..nu - 1 {
            let u = param(s.knots_u(), i, nu);
            for v in [0.1, 0.45, 0.8] {
                let (l, r) = (s.derivs_at(u - 1e-9, v, 1), s.derivs_at(u, v, 1));
                assert!((l[1][0] - r[1][0]).length() < 1e-6 * r[1][0].length());
                assert!((l[0][1] - r[0][1]).length() < 1e-6 * r[0][1].length());
            }
        }
    }

    #[test]
    fn local_bicubic_interpolation_of_a_plane_is_the_plane() {
        let n = Vec3::new(0.2, -0.3, 1.0);
        let xs = [0.0, 1.0, 1.5, 4.0];
        let ys = [-1.0, 0.0, 2.0, 2.5, 3.0];
        let grid: Vec<Vec3> = xs
            .iter()
            .flat_map(|&x| {
                ys.iter()
                    .map(move |&y| Vec3::new(x, y, 1.0 - 0.2 * x + 0.3 * y))
            })
            .collect();
        let s = interpolate_surface_local(&grid, xs.len(), ys.len()).unwrap();
        for c in s.control_points() {
            let off = (c.project() - Vec3::new(0.0, 0.0, 1.0)).dot(n);
            assert!(off.abs() < 1e-12, "{off}");
        }
        assert!(interpolate_surface_local(&grid, xs.len(), ys.len() + 1).is_err());
        assert!(interpolate_surface_local(&grid[..5], 1, 5).is_err());
    }
}
