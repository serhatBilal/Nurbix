//! Surfaces from curves (The NURBS Book, §10.3–10.5): skinning through sections, Gordon
//! surfaces through a network of curves, and Coons patches from four boundary curves.

use crate::basis::{basis_funs, ders_basis_funs, find_span};
use crate::curve::NurbsCurve;
use crate::fit::{averaged_knots, collocation, interpolate_curve_at, solve};
use crate::math::{Vec3, Vec4};
use crate::ops::{compatible, elevate, map_u, reversed, transposed};
use crate::surface::NurbsSurface;
use crate::Error;

/// Skin compatible sections (same degree and knots) at the rising parameters `params`:
/// `u` follows the sections, `v` (degree `q`) runs across them.
fn skin_with(cs: &[NurbsCurve], params: &[f64], q: usize) -> Result<NurbsSurface, Error> {
    let k = cs.len();
    let n = cs[0].control_points().len();
    let knots_v = averaged_knots(params, q);
    let a = collocation(params, &knots_v, q);
    // every control point index is one interpolation (columns of the right-hand side)
    let mut xyz: Vec<Vec3> = Vec::with_capacity(k * n);
    let mut w: Vec<Vec3> = Vec::with_capacity(k * n);
    for c in cs {
        for h in c.control_points() {
            xyz.push(h.xyz());
            w.push(Vec3::new(h.w, 0.0, 0.0));
        }
    }
    solve(a.clone(), k, &mut xyz, n)?;
    solve(a, k, &mut w, n)?;
    let mut ctrl = vec![Vec4::ZERO; n * k];
    for j in 0..k {
        for i in 0..n {
            let (p, wt) = (xyz[j * n + i], w[j * n + i].x);
            if wt <= 0.0 {
                return Err(Error::Invalid(
                    "skinning rational sections gave a negative weight",
                ));
            }
            ctrl[i * k + j] = Vec4::new(p.x, p.y, p.z, wt);
        }
    }
    NurbsSurface::from_homogeneous(
        (cs[0].degree(), q),
        (cs[0].knots().to_vec(), knots_v),
        (n, k),
        ctrl,
    )
}

/// Surface through the section curves in order (`u` along the sections, `v` across them, of
/// degree `q` or less when there are few sections). Sections are made compatible exactly
/// (rational ones stay rational); `v` parameters follow the mean distance between sections.
pub fn skin(curves: &[NurbsCurve], q: usize) -> Result<NurbsSurface, Error> {
    if curves.len() < 2 {
        return Err(Error::Invalid("skinning needs two sections or more"));
    }
    let cs = compatible(curves).ok_or(Error::Invalid("sections cannot be made compatible"))?;
    let samples = 16;
    let mut d = vec![0.0];
    for i in 1..cs.len() {
        let gap = (0..=samples)
            .map(|j| {
                let t = j as f64 / samples as f64;
                (cs[i].point_at(t) - cs[i - 1].point_at(t)).length()
            })
            .sum::<f64>()
            / (samples + 1) as f64;
        d.push(d[i - 1] + gap);
    }
    let total = d[d.len() - 1];
    if total < 1e-14 {
        return Err(Error::Invalid("coincident sections"));
    }
    let params: Vec<f64> = d.iter().map(|x| x / total).collect();
    skin_with(&cs, &params, q.clamp(1, cs.len() - 1))
}

/// The way a skinned surface leaves its first section or arrives at its last.
#[derive(Clone, Copy)]
pub enum Way<'a> {
    /// The same all along.
    All(Vec3),
    /// By the share of the section run and the point there.
    Each(&'a dyn Fn(f64, Vec3) -> Vec3),
}

/// How near the ways between the points they are asked at come to those asked for, as a share
/// of their length.
const WAY: f64 = 1e-6;

/// The curve's points at `us` (between 0 and 1) and the matrix of its rational functions there.
fn functions_at(c: &NurbsCurve, us: &[f64]) -> Vec<f64> {
    let (n, p) = (c.control_points().len(), c.degree());
    let mut a = vec![0.0; us.len() * n];
    for (r, &u) in us.iter().enumerate() {
        let span = find_span(n - 1, p, u, c.knots());
        let row = basis_funs(span, u, p, c.knots());
        let w = |j: usize| c.control_points()[span - p + j].w;
        let sum: f64 = row.iter().enumerate().map(|(j, v)| v * w(j)).sum();
        for (j, v) in row.iter().enumerate() {
            a[r * n + span - p + j] = v * w(j) / sum;
        }
    }
    a
}

/// The control vectors of the ways `f` along `c`, and how far off they are between.
fn ways_along(c: &NurbsCurve, f: &dyn Fn(f64, Vec3) -> Vec3) -> Result<(Vec<Vec3>, f64), Error> {
    let (n, p, k) = (c.control_points().len(), c.degree(), c.knots());
    let us: Vec<f64> = (0..n)
        .map(|i| k[i + 1..=i + p].iter().sum::<f64>() / p as f64)
        .collect();
    let want = |us: &[f64]| -> Vec<Vec3> { us.iter().map(|u| f(*u, c.point_at(*u))).collect() };
    let mut d = want(&us);
    solve(functions_at(c, &us), n, &mut d, 1)?;
    let mids: Vec<f64> = us.windows(2).map(|w| 0.5 * (w[0] + w[1])).collect();
    let a = functions_at(c, &mids);
    let off = want(&mids).into_iter().enumerate().map(|(r, w)| {
        let got = (0..n).fold(Vec3::ZERO, |s, j| s + d[j] * a[r * n + j]);
        (got - w).length() / w.length().max(1e-300)
    });
    let off = off.fold(0.0, f64::max);
    Ok((d, off))
}

/// Surface through the section curves at the rising parameters `params` (first 0, last 1), of
/// degree `q` or less across them, that leaves the first section along `start` and arrives at
/// the last along `end` where given: the length of these times as fast as each point runs
/// straight to its place on the next section (so the outside of a bend keeps its distance
/// from the inside). The weights stand still there, so the direction is exact on rational
/// sections too.
/// Curves skinned at the same parameters share their knots across: two whose ends meet on
/// every section meet all along.
pub fn skin_through(
    curves: &[NurbsCurve],
    params: &[f64],
    q: usize,
    start: Option<Way>,
    end: Option<Way>,
) -> Result<NurbsSurface, Error> {
    let k = curves.len();
    if k < 2 || params.len() != k {
        return Err(Error::Invalid("skinning needs two sections or more"));
    }
    let mut cs = compatible(curves).ok_or(Error::Invalid("sections cannot be made compatible"))?;
    // the ways as control vectors, each as long as it is to the section `j`, on as many
    // control points as they need (the way and its length together: apart, their product
    // would leave the ways asked for)
    let ways = |cs: &[NurbsCurve], way: Option<Way>, i: usize, j: usize| {
        let step = (params[j] - params[i]).abs().max(1e-300);
        match way {
            None => Ok((Vec::new(), 0.0)),
            Some(Way::All(d)) => {
                let ends = cs[i].control_points().iter().zip(cs[j].control_points());
                let far = ends.map(|(p, q)| d * ((q.project() - p.project()).length() / step));
                Ok((far.collect(), 0.0))
            }
            Some(Way::Each(f)) => {
                let far = |u: f64, p: Vec3| f(u, p) * ((cs[j].point_at(u) - p).length() / step);
                ways_along(&cs[i], &far)
            }
        }
    };
    let (first, last) = loop {
        let (a, b) = (ways(&cs, start, 0, 1)?, ways(&cs, end, k - 1, k - 2)?);
        let n = cs[0].control_points().len();
        if a.1.max(b.1) <= WAY || n > 150 {
            break (a.0, b.0);
        }
        let knots = cs[0].knots();
        let mids: Vec<f64> = knots
            .windows(2)
            .filter(|w| w[1] - w[0] > 1e-9)
            .map(|w| 0.5 * (w[0] + w[1]))
            .collect();
        cs = cs
            .iter()
            .map(|c| c.refine_knots(&mids))
            .collect::<Result<_, _>>()?;
    };
    let rows = k + usize::from(start.is_some()) + usize::from(end.is_some());
    let q = q.clamp(1, rows - 1);
    let mut at = params.to_vec();
    if start.is_some() {
        at.insert(0, 0.0);
    }
    if end.is_some() {
        at.push(1.0);
    }
    let knots_v = averaged_knots(&at, q);
    let n = cs[0].control_points().len();
    let along = |d: &[Vec3], i: usize| -> Vec<Vec3> {
        let of = cs[i].control_points().iter().zip(d);
        of.map(|(p, d)| *d * p.w).collect()
    };
    let mut a = vec![0.0; rows * rows];
    let (mut xyz, mut w) = (Vec::new(), Vec::new());
    let mut row = 0;
    let mut put = |u: f64, d: usize| {
        let span = find_span(rows - 1, q, u, &knots_v);
        let ders = ders_basis_funs(span, u, q, d, &knots_v);
        for (j, v) in ders[d].iter().enumerate() {
            a[row * rows + span - q + j] = *v;
        }
        row += 1;
    };
    for (i, c) in cs.iter().enumerate() {
        // the derivatives next to their ends keep the matrix banded
        if i + 1 == k && end.is_some() {
            put(1.0, 1);
            xyz.extend(along(&last, i));
            w.extend(std::iter::repeat_n(Vec3::ZERO, n));
        }
        put(params[i], 0);
        xyz.extend(c.control_points().iter().map(|h| h.xyz()));
        w.extend(c.control_points().iter().map(|h| Vec3::new(h.w, 0.0, 0.0)));
        if i == 0 && start.is_some() {
            put(0.0, 1);
            xyz.extend(along(&first, 0));
            w.extend(std::iter::repeat_n(Vec3::ZERO, n));
        }
    }
    solve(a.clone(), rows, &mut xyz, n)?;
    solve(a, rows, &mut w, n)?;
    let mut ctrl = vec![Vec4::ZERO; n * rows];
    for j in 0..rows {
        for i in 0..n {
            let (p, wt) = (xyz[j * n + i], w[j * n + i].x);
            if wt <= 0.0 {
                return Err(Error::Invalid(
                    "skinning rational sections gave a negative weight",
                ));
            }
            ctrl[i * rows + j] = Vec4::new(p.x, p.y, p.z, wt);
        }
    }
    NurbsSurface::from_homogeneous(
        (cs[0].degree(), q),
        (cs[0].knots().to_vec(), knots_v),
        (n, rows),
        ctrl,
    )
}

/// Parameters on `c` and `d` of their closest points, and the distance there.
fn closest(c: &NurbsCurve, d: &NurbsCurve) -> (f64, f64, f64) {
    let ((a0, a1), (b0, b1)) = (c.domain(), d.domain());
    let n = 64;
    let pc: Vec<Vec3> = (0..=n)
        .map(|i| c.point_at(a0 + (a1 - a0) * i as f64 / n as f64))
        .collect();
    let pd: Vec<Vec3> = (0..=n)
        .map(|i| d.point_at(b0 + (b1 - b0) * i as f64 / n as f64))
        .collect();
    let mut best = (f64::MAX, 0, 0);
    for (i, p) in pc.iter().enumerate() {
        for (j, q) in pd.iter().enumerate() {
            let e = (*p - *q).length();
            if e < best.0 {
                best = (e, i, j);
            }
        }
    }
    let mut s = a0 + (a1 - a0) * best.1 as f64 / n as f64;
    let mut t = b0 + (b1 - b0) * best.2 as f64 / n as f64;
    // Gauss-Newton on |C(s) - D(t)|²
    for _ in 0..20 {
        let (dc, dd) = (c.derivs_at(s, 1), d.derivs_at(t, 1));
        let r = dc[0] - dd[0];
        let (cu, dv) = (dc[1], dd[1]);
        let (a, b, e) = (cu.dot(cu), -cu.dot(dv), dv.dot(dv));
        let (g1, g2) = (cu.dot(r), -dv.dot(r));
        let det = a * e - b * b;
        if det.abs() < 1e-300 {
            break;
        }
        let ds = -(e * g1 - b * g2) / det;
        let dt = -(a * g2 - b * g1) / det;
        s = (s + ds).clamp(a0, a1);
        t = (t + dt).clamp(b0, b1);
        if ds.abs() < 1e-14 && dt.abs() < 1e-14 {
            break;
        }
    }
    (s, t, (c.point_at(s) - d.point_at(t)).length())
}

/// Interior knots of a clamped knot vector of degree `p`.
fn interior(k: &[f64], p: usize) -> Vec<f64> {
    k[p + 1..k.len() - p - 1].to_vec()
}

/// The knots of `want` that `have` lacks (as a multiset, equal within 1e-10).
fn missing(have: &[f64], want: &[f64]) -> Vec<f64> {
    let mut used = vec![false; have.len()];
    let mut out = Vec::new();
    for &w in want {
        match (0..have.len()).find(|&i| !used[i] && (have[i] - w).abs() < 1e-10) {
            Some(i) => used[i] = true,
            None => out.push(w),
        }
    }
    out.sort_by(f64::total_cmp);
    out
}

/// Non-rational surfaces brought to common degrees and knots, then added with the given signs.
pub fn combine(parts: &[(&NurbsSurface, f64)]) -> Result<NurbsSurface, Error> {
    let bad = Error::Invalid("surfaces of the network cannot be combined");
    let pu = parts
        .iter()
        .map(|(s, _)| s.degrees().0)
        .max()
        .ok_or(bad.clone())?;
    let pv = parts
        .iter()
        .map(|(s, _)| s.degrees().1)
        .max()
        .ok_or(bad.clone())?;
    // degrees first, in both directions
    let mut ss = Vec::new();
    for (s, _) in parts {
        let a = map_u(s, &|c| elevate(c, pu)).ok_or(bad.clone())?;
        let b = map_u(&transposed(&a), &|c| elevate(c, pv)).ok_or(bad.clone())?;
        ss.push(transposed(&b));
    }
    // then the union of the knots, direction by direction
    for dir in 0..2 {
        let deg = if dir == 0 { pu } else { pv };
        let knots_of = |s: &NurbsSurface| {
            if dir == 0 {
                s.knots_u().to_vec()
            } else {
                s.knots_v().to_vec()
            }
        };
        let mut union: Vec<f64> = Vec::new();
        for s in &ss {
            let add = missing(&union, &interior(&knots_of(s), deg));
            union.extend(add);
        }
        union.sort_by(f64::total_cmp);
        let mut out = Vec::new();
        for s in &ss {
            let add = missing(&interior(&knots_of(s), deg), &union);
            let t = if dir == 0 { s.clone() } else { transposed(s) };
            let r = map_u(&t, &|c| c.refine_knots(&add).ok()).ok_or(bad.clone())?;
            out.push(if dir == 0 { r } else { transposed(&r) });
        }
        ss = out;
    }
    let (nu, nv) = ss[0].net_size();
    if ss.iter().any(|s| s.net_size() != (nu, nv)) {
        return Err(bad);
    }
    let mut ctrl = vec![Vec4::ZERO; nu * nv];
    for (s, (_, sign)) in ss.iter().zip(parts) {
        for (c, h) in ctrl.iter_mut().zip(s.control_points()) {
            let p = h.project() * *sign;
            *c = Vec4::new(c.x + p.x, c.y + p.y, c.z + p.z, 1.0);
        }
    }
    NurbsSurface::from_homogeneous(
        (pu, pv),
        (ss[0].knots_u().to_vec(), ss[0].knots_v().to_vec()),
        (nu, nv),
        ctrl,
    )
}

/// Normalised chord-length positions of points along a sequence, averaged over sequences.
fn mean_positions(rows: &[Vec<Vec3>]) -> Result<Vec<f64>, Error> {
    let n = rows[0].len();
    let mut acc = vec![0.0; n];
    for r in rows {
        let mut d = vec![0.0];
        for w in r.windows(2) {
            d.push(d[d.len() - 1] + (w[1] - w[0]).length());
        }
        let total = d[n - 1];
        if total < 1e-14 {
            return Err(Error::Invalid("curves of the network meet in one point"));
        }
        for (a, x) in acc.iter_mut().zip(&d) {
            *a += x / total / rows.len() as f64;
        }
    }
    acc[0] = 0.0;
    acc[n - 1] = 1.0;
    Ok(acc)
}

/// Each curve refitted (degree 3) through samples taken span by span between its parameters
/// `at[i]` (where it meets the other family), placed at the common parameters `common`: the
/// results share their knots and meet the other family at `common`.
fn refit(
    curves: &[NurbsCurve],
    at: &[Vec<f64>],
    common: &[f64],
) -> Result<(Vec<NurbsCurve>, Vec<f64>), Error> {
    let per_span = 8;
    let mut params = vec![0.0];
    for w in common.windows(2) {
        for i in 1..=per_span {
            params.push(w[0] + (w[1] - w[0]) * i as f64 / per_span as f64);
        }
    }
    let mut out = Vec::with_capacity(curves.len());
    for (c, s) in curves.iter().zip(at) {
        let mut pts = vec![c.point_at(s[0])];
        for w in s.windows(2) {
            for i in 1..=per_span {
                pts.push(c.point_at(w[0] + (w[1] - w[0]) * i as f64 / per_span as f64));
            }
        }
        out.push(interpolate_curve_at(&pts, &params, 3)?);
    }
    Ok((out, params))
}

/// Gordon surface through a network: curves of one family (`u_curves`, running along `u`) each
/// cross every curve of the other family (`v_curves`) within `tol`. The curves may come in any
/// order and direction; they are sorted along each other. The result is a non-rational
/// bicubic surface (curves are refitted span by span between their crossings, 8 samples per
/// span), bounded by the outermost curves.
pub fn gordon(
    u_curves: &[NurbsCurve],
    v_curves: &[NurbsCurve],
    tol: f64,
) -> Result<NurbsSurface, Error> {
    if u_curves.len() < 2 || v_curves.len() < 2 {
        return Err(Error::Invalid(
            "a network needs two curves in each direction",
        ));
    }
    let mut us: Vec<NurbsCurve> = u_curves.to_vec();
    let mut vs: Vec<NurbsCurve> = v_curves.to_vec();
    let crossings = |us: &[NurbsCurve], vs: &[NurbsCurve]| -> Result<Vec<Vec<(f64, f64)>>, Error> {
        let mut x = vec![vec![(0.0, 0.0); vs.len()]; us.len()];
        for (k, c) in us.iter().enumerate() {
            for (l, d) in vs.iter().enumerate() {
                let (s, t, dist) = closest(c, d);
                if dist > tol {
                    return Err(Error::Invalid("two curves of the network do not meet"));
                }
                x[k][l] = (s, t);
            }
        }
        Ok(x)
    };
    // order the v curves along the first u curve and the u curves along the first v curve,
    // then turn every curve to run the same way
    let x = crossings(&us, &vs)?;
    let mut lo: Vec<usize> = (0..vs.len()).collect();
    lo.sort_by(|&a, &b| x[0][a].0.total_cmp(&x[0][b].0));
    let mut ko: Vec<usize> = (0..us.len()).collect();
    ko.sort_by(|&a, &b| x[a][lo[0]].1.total_cmp(&x[b][lo[0]].1));
    us = ko.iter().map(|&k| us[k].clone()).collect();
    vs = lo.iter().map(|&l| vs[l].clone()).collect();
    let x = crossings(&us, &vs)?;
    for (k, c) in us.iter_mut().enumerate() {
        if x[k][0].0 > x[k][vs.len() - 1].0 {
            *c = reversed(c);
        }
    }
    let x = crossings(&us, &vs)?;
    for (l, d) in vs.iter_mut().enumerate() {
        if x[0][l].1 > x[us.len() - 1][l].1 {
            *d = reversed(d);
        }
    }
    let x = crossings(&us, &vs)?;
    let (nk, nl) = (us.len(), vs.len());
    for k in 0..nk {
        if (1..nl).any(|l| x[k][l].0 <= x[k][l - 1].0) {
            return Err(Error::Invalid("the curves do not form a grid"));
        }
    }
    for l in 0..nl {
        if (1..nk).any(|k| x[k][l].1 <= x[k - 1][l].1) {
            return Err(Error::Invalid("the curves do not form a grid"));
        }
    }
    // crossing points, and where they sit along each family on average
    let grid: Vec<Vec<Vec3>> = (0..nk)
        .map(|k| {
            (0..nl)
                .map(|l| (us[k].point_at(x[k][l].0) + vs[l].point_at(x[k][l].1)) * 0.5)
                .collect()
        })
        .collect();
    let u_at = mean_positions(&grid)?;
    let cols: Vec<Vec<Vec3>> = (0..nl)
        .map(|l| (0..nk).map(|k| grid[k][l]).collect())
        .collect();
    let v_at = mean_positions(&cols)?;
    let s_at: Vec<Vec<f64>> = (0..nk)
        .map(|k| (0..nl).map(|l| x[k][l].0).collect())
        .collect();
    let t_at: Vec<Vec<f64>> = (0..nl)
        .map(|l| (0..nk).map(|k| x[k][l].1).collect())
        .collect();
    let (uf, _) = refit(&us, &s_at, &u_at)?;
    let (vf, _) = refit(&vs, &t_at, &v_at)?;
    let (qu, qv) = ((nl - 1).min(3), (nk - 1).min(3));
    let su = skin_with(&uf, &v_at, qv)?;
    let sv = transposed(&skin_with(&vf, &u_at, qu)?);
    // the tensor product surface through the crossings
    let rows: Vec<NurbsCurve> = grid
        .iter()
        .map(|r| interpolate_curve_at(r, &u_at, qu))
        .collect::<Result<_, _>>()?;
    let t = skin_with(&rows, &v_at, qv)?;
    combine(&[(&su, 1.0), (&sv, 1.0), (&t, -1.0)])
}

/// Coons patch bounded by four curves that meet end to end (in any order and direction).
pub fn coons(curves: [&NurbsCurve; 4], tol: f64) -> Result<NurbsSurface, Error> {
    // opposite sides do not touch: pair each curve with the one it shares no end with
    let ends = |c: &NurbsCurve| {
        let (a, b) = c.domain();
        (c.point_at(a), c.point_at(b))
    };
    let touch = |i: usize, j: usize| {
        let ((a, b), (c, d)) = (ends(curves[i]), ends(curves[j]));
        [a, b]
            .iter()
            .any(|p| (*p - c).length() < tol || (*p - d).length() < tol)
    };
    let opposite = (1..4)
        .find(|&j| !touch(0, j))
        .ok_or(Error::Invalid("the four curves do not form a loop"))?;
    let others: Vec<usize> = (1..4).filter(|&j| j != opposite).collect();
    gordon(
        &[curves[0].clone(), curves[opposite].clone()],
        &[curves[others[0]].clone(), curves[others[1]].clone()],
        tol,
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::primitives::make_arc;
    use std::f64::consts::PI;

    fn line(a: Vec3, b: Vec3) -> NurbsCurve {
        NurbsCurve::new_bspline(1, vec![0.0, 0.0, 1.0, 1.0], &[a, b]).unwrap()
    }

    #[test]
    fn skinning_circles_gives_a_cylinder() {
        let x = Vec3::new(1.0, 0.0, 0.0);
        let y = Vec3::new(0.0, 1.0, 0.0);
        let rings: Vec<NurbsCurve> = (0..4)
            .map(|k| make_arc(Vec3::new(0.0, 0.0, k as f64), x, y, 2.0, 0.0, 2.0 * PI).unwrap())
            .collect();
        let s = skin(&rings, 3).unwrap();
        for i in 0..=10 {
            for j in 0..=10 {
                let p = s.point_at(i as f64 / 10.0, j as f64 / 10.0);
                assert!(((p.x * p.x + p.y * p.y).sqrt() - 2.0).abs() < 1e-9, "{p:?}");
            }
        }
        // the sections themselves lie on the surface
        assert!((s.point_at(0.3, 1.0 / 3.0).z - 1.0).abs() < 1e-9);
    }

    #[test]
    fn coons_of_straight_sides_is_bilinear() {
        let p = [
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(2.0, 0.0, 1.0),
            Vec3::new(2.0, 3.0, 0.0),
            Vec3::new(0.0, 3.0, 2.0),
        ];
        // sides in mixed order and direction
        let (a, b, c, d) = (
            line(p[0], p[1]),
            line(p[2], p[3]),
            line(p[3], p[0]),
            line(p[1], p[2]),
        );
        let s = coons([&a, &c, &b, &d], 1e-9).unwrap();
        let ((u0, u1), (v0, v1)) = (s.domain_u(), s.domain_v());
        let corners = [
            s.point_at(u0, v0),
            s.point_at(u1, v0),
            s.point_at(u1, v1),
            s.point_at(u0, v1),
        ];
        for q in &p {
            assert!(
                corners.iter().any(|c| (*c - *q).length() < 1e-9),
                "{q:?} not a corner"
            );
        }
        // a bilinear patch: the middle is the mean of the corners
        let m = s.point_at(0.5 * (u0 + u1), 0.5 * (v0 + v1));
        let mean = (p[0] + p[1] + p[2] + p[3]) * 0.25;
        assert!((m - mean).length() < 1e-6, "{m:?} vs {mean:?}");
    }

    #[test]
    fn gordon_reproduces_a_saddle() {
        // z = x² - y²: three curves along x, four along y
        let f = |x: f64, y: f64| Vec3::new(x, y, x * x - y * y);
        let curve = |pts: Vec<Vec3>| crate::fit::interpolate_curve(&pts, 3).unwrap();
        let along_x: Vec<NurbsCurve> = [-1.0, 0.2, 1.0]
            .iter()
            .map(|&y| curve((0..=20).map(|i| f(-1.0 + 0.1 * i as f64, y)).collect()))
            .collect();
        let along_y: Vec<NurbsCurve> = [1.0, -1.0, 0.0, 0.5]
            .iter()
            .map(|&x| curve((0..=20).map(|i| f(x, 1.0 - 0.1 * i as f64)).collect()))
            .collect();
        let s = gordon(&along_x, &along_y, 1e-6).unwrap();
        let mut worst: f64 = 0.0;
        for i in 0..=20 {
            for j in 0..=20 {
                let p = s.point_at(i as f64 / 20.0, j as f64 / 20.0);
                worst = worst.max((p.z - (p.x * p.x - p.y * p.y)).abs());
            }
        }
        assert!(worst < 2e-3, "off the saddle by {worst}");
        // and it passes through the network curves
        for c in along_x.iter().chain(&along_y) {
            let (a, b) = c.domain();
            for i in 0..=10 {
                let q = c.point_at(a + (b - a) * i as f64 / 10.0);
                let near = (0..=100)
                    .flat_map(|u| (0..=100).map(move |v| (u, v)))
                    .map(|(u, v)| (s.point_at(u as f64 / 100.0, v as f64 / 100.0) - q).length())
                    .fold(f64::MAX, f64::min);
                assert!(near < 0.02, "curve point {q:?} off the surface by {near}");
            }
        }
    }
}
