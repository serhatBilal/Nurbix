//! Curve operations: pieces of a curve, reversal, reparametrisation, degree elevation and
//! reduction, knot removal, curves brought to one degree and knot vector, and curves joined end
//! to end; surfaces row by row (knot refinement and removal, transposition).

use crate::curve::NurbsCurve;
use crate::math::Vec4;
use crate::surface::NurbsSurface;
use crate::Error;

/// Insert `u` once (Boehm), also at the ends of the domain.
fn insert(c: &NurbsCurve, u: f64) -> Option<NurbsCurve> {
    let p = c.degree();
    let k = c.knots();
    let pts = c.control_points();
    let n = pts.len();
    let span = (p..n).rev().find(|&i| k[i] <= u && k[i] < k[i + 1])?;
    let mut q = Vec::with_capacity(n + 1);
    for i in 0..=n {
        q.push(if i + p <= span {
            pts[i]
        } else if i > span {
            pts[i - 1]
        } else {
            let den = k[i + p] - k[i];
            let a = if den > 0.0 { (u - k[i]) / den } else { 0.0 };
            pts[i] * a + pts[i - 1] * (1.0 - a)
        });
    }
    let mut knots = k.to_vec();
    knots.insert(span + 1, u);
    NurbsCurve::from_homogeneous(p, knots, q).ok()
}

fn with_multiplicity(mut c: NurbsCurve, u: f64) -> Option<NurbsCurve> {
    while c.knots().iter().filter(|&&x| x == u).count() < c.degree() {
        c = insert(&c, u)?;
    }
    Some(c)
}

/// The knots and the points of a row (degree `p`) taken on by `d` before its domain: the
/// polynomial of its first span goes on there.
fn before(p: usize, knots: &[f64], row: &[Vec4], d: f64) -> (Vec<f64>, Vec<Vec4>) {
    let start = knots[p];
    let mut wide = knots.to_vec();
    wide[..=p].fill(start - d);
    // the first `p` points are the first span's blossom at the knots after them
    let mut ctrl = row.to_vec();
    for (i, point) in ctrl.iter_mut().enumerate().take(p) {
        let mut b = row[..=p].to_vec();
        for r in 1..=p {
            let x = wide[i + r];
            for j in (r..=p).rev() {
                let (lo, hi) = (knots[j], knots[j + p + 1 - r]);
                let a = (x - lo) / (hi - lo);
                b[j] = b[j - 1] * (1.0 - a) + b[j] * a;
            }
        }
        *point = b[p];
    }
    (wide, ctrl)
}

/// A row taken on by `lo` before its domain and by `hi` past it.
fn taken_on(p: usize, knots: &[f64], row: &[Vec4], [lo, hi]: [f64; 2]) -> (Vec<f64>, Vec<Vec4>) {
    let (mut knots, mut row) = (knots.to_vec(), row.to_vec());
    if lo > 0.0 {
        (knots, row) = before(p, &knots, &row, lo);
    }
    if hi > 0.0 {
        let back: Vec<f64> = knots.iter().rev().map(|k| -k).collect();
        row.reverse();
        (knots, row) = before(p, &back, &row, hi);
        knots = knots.iter().rev().map(|k| -k).collect();
        row.reverse();
    }
    (knots, row)
}

/// `c` over its domain taken on by `lo` before it and `hi` past it: the same curve, its first
/// and last polynomials going on. `None` where a weight would not stay positive.
pub fn run_on_curve(c: &NurbsCurve, by: [f64; 2]) -> Option<NurbsCurve> {
    let (knots, ctrl) = taken_on(c.degree(), c.knots(), c.control_points(), by);
    if !ctrl.iter().all(|q| q.w > 0.0) {
        return None;
    }
    NurbsCurve::from_homogeneous(c.degree(), knots, ctrl).ok()
}

/// `s` over its domain taken on by `by_u` before and past it along `u` and by `by_v` along `v`:
/// the same surface, its outermost polynomials going on. `None` where a weight would not stay
/// positive.
pub fn run_on_surface(s: &NurbsSurface, by_u: [f64; 2], by_v: [f64; 2]) -> Option<NurbsSurface> {
    let ((pu, pv), (nu, nv)) = (s.degrees(), s.net_size());
    let mut net = s.control_points().to_vec();
    let mut knots_v = s.knots_v().to_vec();
    for i in 0..nu {
        let (knots, row) = taken_on(pv, s.knots_v(), &net[i * nv..(i + 1) * nv], by_v);
        net[i * nv..(i + 1) * nv].copy_from_slice(&row);
        knots_v = knots;
    }
    let mut knots_u = s.knots_u().to_vec();
    for j in 0..nv {
        let column: Vec<Vec4> = (0..nu).map(|i| net[i * nv + j]).collect();
        let (knots, column) = taken_on(pu, s.knots_u(), &column, by_u);
        for (i, q) in column.into_iter().enumerate() {
            net[i * nv + j] = q;
        }
        knots_u = knots;
    }
    if !net.iter().all(|q| q.w > 0.0) {
        return None;
    }
    NurbsSurface::from_homogeneous((pu, pv), (knots_u, knots_v), (nu, nv), net).ok()
}

/// The part of `c` over `[a, b]`, clamped.
pub fn sub_curve(c: &NurbsCurve, a: f64, b: f64) -> NurbsCurve {
    let try_cut = || {
        let p = c.degree();
        let c2 = with_multiplicity(with_multiplicity(c.clone(), a)?, b)?;
        let k = c2.knots();
        let last_a = k.iter().rposition(|&x| x == a)?;
        let first_b = k.iter().position(|&x| x == b)?;
        let (s, t) = (last_a + 1 - p, first_b);
        if t < s + p {
            return None;
        }
        let ctrl = c2.control_points()[s - 1..t].to_vec();
        let mut knots = vec![a; p + 1];
        knots.extend_from_slice(&k[s + p..t]);
        knots.extend(std::iter::repeat_n(b, p + 1));
        NurbsCurve::from_homogeneous(p, knots, ctrl).ok()
    };
    try_cut().unwrap_or_else(|| c.clone())
}

/// The part of `s` over `[u0, u1]` and `[v0, v1]`, clamped.
pub fn sub_surface(s: &NurbsSurface, [u0, u1, v0, v1]: [f64; 4]) -> Option<NurbsSurface> {
    let (pu, pv) = s.degrees();
    let nv = s.control_points().len() / (s.knots_u().len() - pu - 1);
    let part = |p: usize, knots: &[f64], points: Vec<Vec4>, a: f64, b: f64| {
        let c = NurbsCurve::from_homogeneous(p, knots.to_vec(), points).ok()?;
        let c = sub_curve(&c, a, b);
        (c.domain() == (a, b)).then_some(c)
    };
    let rows = s.control_points().chunks(nv);
    let rows: Vec<NurbsCurve> = rows
        .map(|row| part(pv, s.knots_v(), row.to_vec(), v0, v1))
        .collect::<Option<_>>()?;
    let wide = rows[0].control_points().len();
    let columns: Vec<NurbsCurve> = (0..wide)
        .map(|j| {
            let column = rows.iter().map(|r| r.control_points()[j]).collect();
            part(pu, s.knots_u(), column, u0, u1)
        })
        .collect::<Option<_>>()?;
    let long = columns[0].control_points().len();
    let net = (0..long)
        .flat_map(|i| columns.iter().map(move |c| c.control_points()[i]))
        .collect();
    let knots = (columns[0].knots().to_vec(), rows[0].knots().to_vec());
    NurbsSurface::from_homogeneous((pu, pv), knots, (long, wide), net).ok()
}

/// `c` run backwards over the mirrored parameter range.
pub fn reversed(c: &NurbsCurve) -> NurbsCurve {
    let k = c.knots();
    let (a, b) = (k[0], k[k.len() - 1]);
    let knots: Vec<f64> = k.iter().rev().map(|&x| a + b - x).collect();
    let ctrl: Vec<Vec4> = c.control_points().iter().rev().copied().collect();
    NurbsCurve::from_homogeneous(c.degree(), knots, ctrl).unwrap_or_else(|_| c.clone())
}

/// `c` with its knots mapped onto `[0, 1]`.
pub fn normalize(c: &mut NurbsCurve) {
    let (a, b) = c.domain();
    if b <= a {
        return;
    }
    let knots = c.knots().iter().map(|&x| (x - a) / (b - a)).collect();
    if let Ok(n) = NurbsCurve::from_homogeneous(c.degree(), knots, c.control_points().to_vec()) {
        *c = n;
    }
}

/// `c` raised to degree `to` (clamped first).
pub fn elevate(c: &NurbsCurve, to: usize) -> Option<NurbsCurve> {
    let p = c.degree();
    if to <= p {
        return Some(c.clone());
    }
    let (a, b) = c.domain();
    let c = sub_curve(c, a, b);
    let segs = c.decompose_bezier().ok()?;
    let mut ctrl: Vec<Vec4> = Vec::new();
    let mut knots = vec![a; to + 1];
    for (s, seg) in segs.iter().enumerate() {
        let mut q: Vec<Vec4> = seg.control_points().to_vec();
        for d in p..to {
            // one step: degree d to d + 1
            let mut r = vec![q[0]];
            for i in 1..=d {
                let t = i as f64 / (d + 1) as f64;
                r.push(q[i - 1] * t + q[i] * (1.0 - t));
            }
            r.push(q[d]);
            q = r;
        }
        if s == 0 {
            ctrl.extend(q);
        } else {
            ctrl.extend(q.into_iter().skip(1));
        }
        let end = seg.knots()[seg.knots().len() - 1];
        if s + 1 < segs.len() {
            knots.extend(std::iter::repeat_n(end, to));
        }
    }
    knots.extend(std::iter::repeat_n(b, to + 1));
    NurbsCurve::from_homogeneous(to, knots, ctrl).ok()
}

/// Curves brought to one degree and one knot vector, all mapped onto `[0, 1]` (knots of
/// different curves within 1e-10 of each other count as the same).
pub fn compatible(curves: &[NurbsCurve]) -> Option<Vec<NurbsCurve>> {
    let deg = curves.iter().map(NurbsCurve::degree).max()?;
    let mut cs = Vec::with_capacity(curves.len());
    for c in curves {
        let mut e = elevate(c, deg)?;
        normalize(&mut e);
        cs.push(e);
    }
    let interior = |c: &NurbsCurve| -> Vec<f64> {
        let k = c.knots();
        k[deg + 1..k.len() - deg - 1].to_vec()
    };
    // `have` matched against `want`: the knots of `want` that `have` lacks
    let missing = |have: &[f64], want: &[f64]| -> Vec<f64> {
        let mut used = vec![false; have.len()];
        let mut out = Vec::new();
        for &w in want {
            match (0..have.len()).find(|&i| !used[i] && (have[i] - w).abs() < 1e-10) {
                Some(i) => used[i] = true,
                None => out.push(w),
            }
        }
        out
    };
    let mut union: Vec<f64> = Vec::new();
    for c in &cs {
        let add = missing(&union, &interior(c));
        union.extend(add);
    }
    union.sort_by(f64::total_cmp);
    let mut knots = vec![0.0; deg + 1];
    knots.extend_from_slice(&union);
    knots.extend(std::iter::repeat_n(1.0, deg + 1));
    let mut out = Vec::with_capacity(cs.len());
    for c in cs {
        let mut add = missing(&interior(&c), &union);
        add.sort_by(f64::total_cmp);
        let r = c.refine_knots(&add).ok()?;
        // snap the near-equal knots so every curve has exactly the same vector
        out.push(
            NurbsCurve::from_homogeneous(deg, knots.clone(), r.control_points().to_vec()).ok()?,
        );
    }
    Some(out)
}

/// Two curves with the same degree and knots (both mapped onto `[0, 1]`), for ruled surfaces.
pub fn compatible_pair(c1: &NurbsCurve, c2: &NurbsCurve) -> Option<(NurbsCurve, NurbsCurve)> {
    let mut v = compatible(&[c1.clone(), c2.clone()])?;
    let b = v.pop()?;
    Some((v.pop()?, b))
}

/// Curves end to end as one curve (each piece takes a parameter span of its rough length).
pub fn join(parts: &[NurbsCurve]) -> Option<NurbsCurve> {
    let deg = parts.iter().map(NurbsCurve::degree).max()?;
    let mut ctrl: Vec<Vec4> = Vec::new();
    let mut knots: Vec<f64> = Vec::new();
    let mut at = 0.0;
    for (i, c) in parts.iter().enumerate() {
        let (a, b) = c.domain();
        let c = elevate(&sub_curve(c, a, b), deg)?;
        let pts = c.control_points();
        let len: f64 = pts
            .windows(2)
            .map(|w| (w[1].project() - w[0].project()).length())
            .sum::<f64>()
            .max(1e-9);
        let map = |x: f64| at + (x - a) / (b - a) * len;
        let k = c.knots();
        if i == 0 {
            knots.extend(k[..k.len() - 1].iter().map(|&x| map(x)));
            ctrl.extend_from_slice(pts);
        } else {
            // the joint keeps the first piece's point; the weights of this piece are scaled
            // to agree there
            let s = ctrl.last()?.w / pts[0].w;
            knots.extend(k[deg + 1..k.len() - 1].iter().map(|&x| map(x)));
            ctrl.extend(pts[1..].iter().map(|q| *q * s));
        }
        at += len;
        if i + 1 == parts.len() {
            knots.push(at);
        }
    }
    NurbsCurve::from_homogeneous(deg, knots, ctrl).ok()
}

/// `f` applied to every row of control points along `u` (each row a curve with the `u` knots)
/// of a surface (each a curve with the `u` knots).
pub fn map_u(
    s: &NurbsSurface,
    f: &dyn Fn(&NurbsCurve) -> Option<NurbsCurve>,
) -> Option<NurbsSurface> {
    let (nu, nv) = s.net_size();
    let (pu, pv) = s.degrees();
    let c = s.control_points();
    let mut rows = Vec::with_capacity(nv);
    for j in 0..nv {
        let row: Vec<Vec4> = (0..nu).map(|i| c[i * nv + j]).collect();
        rows.push(f(&NurbsCurve::from_homogeneous(
            pu,
            s.knots_u().to_vec(),
            row,
        )
        .ok()?)?);
    }
    let nu2 = rows[0].control_points().len();
    let mut ctrl = vec![Vec4::ZERO; nu2 * nv];
    for (j, r) in rows.iter().enumerate() {
        for (i, h) in r.control_points().iter().enumerate() {
            ctrl[i * nv + j] = *h;
        }
    }
    NurbsSurface::from_homogeneous(
        (rows[0].degree(), pv),
        (rows[0].knots().to_vec(), s.knots_v().to_vec()),
        (nu2, nv),
        ctrl,
    )
    .ok()
}

pub fn transposed(s: &NurbsSurface) -> NurbsSurface {
    let (nu, nv) = s.net_size();
    let (pu, pv) = s.degrees();
    let c = s.control_points();
    let ctrl: Vec<Vec4> = (0..nv)
        .flat_map(|j| (0..nu).map(move |i| c[i * nv + j]))
        .collect();
    NurbsSurface::from_homogeneous(
        (pv, pu),
        (s.knots_v().to_vec(), s.knots_u().to_vec()),
        (nv, nu),
        ctrl,
    )
    .unwrap_or_else(|_| s.clone())
}

/// `s` with `v` running the other way (the same points; the normal turns over).
pub fn reversed_v(s: &NurbsSurface) -> NurbsSurface {
    transposed(&map_u(&transposed(s), &|c| Some(reversed(c))).unwrap_or_else(|| transposed(s)))
}

/// A5.5 — `s` with the sorted knots `x` inserted into its `u` knot vector, the surface itself
/// unchanged: the curve refinement (A5.4) of every row of control points along `u`.
pub fn refine_u(s: &NurbsSurface, x: &[f64]) -> Result<NurbsSurface, Error> {
    let failed = std::cell::Cell::new(None);
    map_u(s, &|c| {
        c.refine_knots(x).map_err(|e| failed.set(Some(e))).ok()
    })
    .ok_or_else(|| {
        failed
            .take()
            .unwrap_or(Error::Invalid("refined net is not a surface"))
    })
}

/// A5.5 in the `v` direction: [`refine_u`] of the transposed surface.
pub fn refine_v(s: &NurbsSurface, x: &[f64]) -> Result<NurbsSurface, Error> {
    Ok(transposed(&refine_u(&transposed(s), x)?))
}

/// The distance between homogeneous points.
fn dist4(a: Vec4, b: Vec4) -> f64 {
    let d = a - b;
    (d.x * d.x + d.y * d.y + d.z * d.z + d.w * d.w).sqrt()
}

/// The tolerance in homogeneous space that keeps a curve within `d` of where it was when its
/// control points move by no more (Eq. 5.30): `d` times the smallest weight over one plus the
/// farthest control point's distance from the origin; `d` itself for a curve with no weights.
fn homogeneous_tol(pts: &[Vec4], d: f64) -> f64 {
    // not rational: the control points are the points themselves
    if pts.iter().all(|p| p.w == 1.0) {
        return d;
    }
    let wmin = pts.iter().map(|p| p.w).fold(f64::MAX, f64::min);
    let pmax = pts.iter().map(|p| p.project().length()).fold(0.0, f64::max);
    d * wmin / (1.0 + pmax)
}

/// Knot `u` of `c` removed up to `num` times (A5.8 RemoveCurveKnot) where the curve moves by no
/// more than `tol`: the curve, and how many times it was removed.
pub fn remove_knot(c: &NurbsCurve, u: f64, num: usize, tol: f64) -> (NurbsCurve, usize) {
    let p = c.degree();
    let knots = c.knots();
    let (u0, u1) = c.domain();
    if !(u > u0 && u < u1) || num == 0 {
        return (c.clone(), 0);
    }
    // r: the last index of u, s: its multiplicity
    let Some(r) = (0..knots.len()).rev().find(|&i| knots[i] == u) else {
        return (c.clone(), 0);
    };
    let s = knots.iter().filter(|&&k| k == u).count();
    let num = num.min(s);
    let mut pw = c.control_points().to_vec();
    let mut uk = knots.to_vec();
    let n = pw.len() - 1;
    let m = n + p + 1;
    let ord = p + 1;
    let htol = homogeneous_tol(&pw, tol);
    // indices as in the book; signed where they may run below zero
    let fout = (2 * r as isize - s as isize - p as isize) / 2;
    let (mut first, mut last) = (r as isize - p as isize, r as isize - s as isize);
    let mut t = 0usize;
    let mut temp = vec![Vec4::ZERO; 2 * p + 1];
    while t < num {
        // Eq. (5.28): new control points from both ends inwards
        let off = first - 1;
        if off < 0 || last + 1 > n as isize {
            break;
        }
        let at = |k: isize| (k - off) as usize;
        temp[0] = pw[off as usize];
        temp[at(last + 1)] = pw[(last + 1) as usize];
        let (mut i, mut j) = (first, last);
        let (mut ii, mut jj) = (1usize, at(last));
        while j - i > t as isize {
            let (iu, ju) = (i as usize, j as usize);
            let alfi = (u - uk[iu]) / (uk[iu + ord + t] - uk[iu]);
            let alfj = (u - uk[ju - t]) / (uk[ju + ord] - uk[ju - t]);
            temp[ii] = (pw[iu] - temp[ii - 1] * (1.0 - alfi)) * (1.0 / alfi);
            temp[jj] = (pw[ju] - temp[jj + 1] * alfj) * (1.0 / (1.0 - alfj));
            i += 1;
            ii += 1;
            j -= 1;
            jj -= 1;
        }
        // removable when the two ends meet (Eq. 5.29)
        let removable = if j - i < t as isize {
            dist4(temp[ii - 1], temp[jj + 1]) <= htol
        } else {
            let iu = i as usize;
            let alfi = (u - uk[iu]) / (uk[iu + ord + t] - uk[iu]);
            dist4(
                pw[iu],
                temp[ii + t + 1] * alfi + temp[ii - 1] * (1.0 - alfi),
            ) <= htol
        };
        if !removable {
            break;
        }
        let (mut i, mut j) = (first, last);
        while j - i > t as isize {
            pw[i as usize] = temp[at(i)];
            pw[j as usize] = temp[at(j)];
            i += 1;
            j -= 1;
        }
        first -= 1;
        last += 1;
        t += 1;
    }
    if t == 0 {
        return (c.clone(), 0);
    }
    // the knots and control points shifted down over those removed
    for k in r + 1..=m {
        uk[k - t] = uk[k];
    }
    uk.truncate(m + 1 - t);
    let (mut j, mut i) = (fout, fout);
    for k in 1..t {
        if k % 2 == 1 {
            i += 1;
        } else {
            j -= 1;
        }
    }
    for k in (i + 1) as usize..=n {
        pw[j as usize] = pw[k];
        j += 1;
    }
    pw.truncate(n + 1 - t);
    match NurbsCurve::from_homogeneous(p, uk, pw) {
        Ok(out) => (out, t),
        Err(_) => (c.clone(), 0),
    }
}

/// `s` with the knots of its `u` direction removed as often as every row of control points
/// allows while staying within `tol` (the surface then moves by no more): a surface given as
/// Bézier patches that join smoothly becomes the smooth B-spline surface it is.
pub fn remove_knots_u(s: &NurbsSurface, tol: f64) -> NurbsSurface {
    let (a, b) = s.domain_u();
    let mut interior: Vec<f64> = s
        .knots_u()
        .iter()
        .copied()
        .filter(|k| *k > a && *k < b)
        .collect();
    interior.dedup();
    let mut out = s.clone();
    for u in interior {
        let (nu, nv) = out.net_size();
        let c = out.control_points();
        let rows: Vec<NurbsCurve> = (0..nv)
            .filter_map(|j| {
                let row: Vec<Vec4> = (0..nu).map(|i| c[i * nv + j]).collect();
                NurbsCurve::from_homogeneous(out.degrees().0, out.knots_u().to_vec(), row).ok()
            })
            .collect();
        if rows.len() != nv {
            return out;
        }
        let have = out.knots_u().iter().filter(|&&k| k == u).count();
        let times = rows
            .iter()
            .map(|r| remove_knot(r, u, have, tol).1)
            .min()
            .unwrap_or(0);
        if times == 0 {
            continue;
        }
        if let Some(next) = map_u(&out, &|c| {
            let (r, t) = remove_knot(c, u, times, tol);
            (t == times).then_some(r)
        }) {
            out = next;
        }
    }
    out
}

/// [`remove_knots_u`] in both directions.
pub fn remove_knots(s: &NurbsSurface, tol: f64) -> NurbsSurface {
    transposed(&remove_knots_u(&transposed(&remove_knots_u(s, tol)), tol))
}

/// A Bézier curve of degree `p` (its `p + 1` homogeneous control points) as one of degree
/// `p − 1`: its end points kept, the rest from both ends inwards (Eq. 5.41–5.42), the middle
/// one of an odd degree the mean of the two that meet there.
fn reduce_bezier(q: &[Vec4]) -> Vec<Vec4> {
    let p = q.len() - 1;
    let r = (p - 1) / 2;
    let alpha = |i: usize| i as f64 / p as f64;
    let mut out = vec![Vec4::ZERO; p];
    out[0] = q[0];
    out[p - 1] = q[p];
    for i in 1..=r {
        out[i] = (q[i] - out[i - 1] * alpha(i)) * (1.0 / (1.0 - alpha(i)));
    }
    for i in (r + 1..=p.saturating_sub(2)).rev() {
        out[i] = (q[i + 1] - out[i + 1] * (1.0 - alpha(i + 1))) * (1.0 / alpha(i + 1));
    }
    if p % 2 == 1 && r >= 1 {
        let left = (q[r] - out[r - 1] * alpha(r)) * (1.0 / (1.0 - alpha(r)));
        let right = (q[r + 1] - out[r + 1] * (1.0 - alpha(r + 1))) * (1.0 / alpha(r + 1));
        out[r] = (left + right) * 0.5;
    }
    out
}

/// The largest distance between two curves over `[a, b]`, sampled.
fn deviation(c: &NurbsCurve, d: &NurbsCurve, a: f64, b: f64) -> f64 {
    (0..=64)
        .map(|k| {
            let u = a + (b - a) * k as f64 / 64.0;
            (c.point_at(u) - d.point_at(u)).length()
        })
        .fold(0.0, f64::max)
}

/// `c` one degree lower (A5.11 DegreeReduceCurve) if that keeps it within `tol` of itself:
/// each Bézier piece reduced, the pieces joined, and their joins made as smooth as the curve's
/// were by removing knots within what is left of the tolerance.
pub fn reduce_degree(c: &NurbsCurve, tol: f64) -> Option<NurbsCurve> {
    let p = c.degree();
    if p < 2 {
        return None;
    }
    let pieces = c.decompose_bezier().ok()?;
    let mut ctrl: Vec<Vec4> = Vec::new();
    let mut knots = Vec::new();
    let mut worst: f64 = 0.0;
    for (k, piece) in pieces.iter().enumerate() {
        let reduced = reduce_bezier(piece.control_points());
        let (a, b) = piece.domain();
        let mut kn = vec![a; p];
        kn.extend(std::iter::repeat_n(b, p));
        let r = NurbsCurve::from_homogeneous(p - 1, kn, reduced.clone()).ok()?;
        worst = worst.max(deviation(piece, &r, a, b));
        if worst > tol {
            return None;
        }
        if k == 0 {
            knots.extend(std::iter::repeat_n(a, p));
            ctrl.extend(reduced);
        } else {
            ctrl.extend_from_slice(&reduced[1..]);
        }
        knots.extend(std::iter::repeat_n(b, p - 1));
    }
    // the last knot ends the curve
    knots.push(*knots.last()?);
    let joined = NurbsCurve::from_homogeneous(p - 1, knots, ctrl).ok()?;
    // the joins as smooth as what is left of the tolerance allows, each knot taken out as
    // often as it will go; kept only if the whole stays within the tolerance
    let left = tol - worst;
    let (u0, u1) = c.domain();
    let mut interior: Vec<f64> = c
        .knots()
        .iter()
        .copied()
        .filter(|&k| k > u0 && k < u1)
        .collect();
    interior.dedup();
    let mut out = joined.clone();
    for &u in &interior {
        let now = out.knots().iter().filter(|&&k| k == u).count();
        out = remove_knot(&out, u, now, left / interior.len().max(1) as f64).0;
    }
    let pieces_far = pieces
        .iter()
        .map(|piece| {
            let (a, b) = piece.domain();
            deviation(piece, &out, a, b)
        })
        .fold(0.0, f64::max);
    Some(if pieces_far <= tol { out } else { joined })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Vec3;
    use crate::primitives::make_arc;
    use std::f64::consts::PI;

    fn close(a: Vec3, b: Vec3) -> bool {
        (a - b).length() < 1e-9
    }

    #[test]
    fn cut_reverse_elevate_join() {
        let arc = make_arc(
            Vec3::ZERO,
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
            2.0,
            0.0,
            PI,
        )
        .unwrap();
        let (a, b) = arc.domain();
        let part = sub_curve(&arc, a + 0.2 * (b - a), a + 0.7 * (b - a));
        assert!(close(
            part.point_at(part.domain().0),
            arc.point_at(a + 0.2 * (b - a))
        ));
        assert!(close(
            part.point_at(part.domain().1),
            arc.point_at(a + 0.7 * (b - a))
        ));
        let mid = part.point_at(0.5 * (part.domain().0 + part.domain().1));
        assert!((mid.length() - 2.0).abs() < 1e-9);
        let r = reversed(&arc);
        assert!(close(r.point_at(r.domain().0), arc.point_at(b)));
        let e = elevate(&arc, 4).unwrap();
        for i in 0..=10 {
            let t = a + (b - a) * i as f64 / 10.0;
            assert!(close(e.point_at(t), arc.point_at(t)));
        }
        let line = NurbsCurve::new_bspline(
            1,
            vec![0.0, 0.0, 1.0, 1.0],
            &[Vec3::new(-2.0, 0.0, 0.0), Vec3::new(-2.0, -3.0, 0.0)],
        )
        .unwrap();
        let j = join(&[arc.clone(), line]).unwrap();
        assert_eq!(j.degree(), 2);
        assert!(close(j.point_at(j.domain().0), Vec3::new(2.0, 0.0, 0.0)));
        assert!(close(j.point_at(j.domain().1), Vec3::new(-2.0, -3.0, 0.0)));
        // the arc part keeps its shape
        let t = j.domain().0 + 0.1 * (j.domain().1 - j.domain().0);
        let q = j.point_at(t);
        assert!(q.y < 0.0 || (q.length() - 2.0).abs() < 1e-9);
        let (c1, c2) = compatible_pair(&arc, &part).unwrap();
        assert_eq!(c1.knots(), c2.knots());
        assert!(close(c2.point_at(0.0), part.point_at(part.domain().0)));
    }

    /// A cubic B-spline on an S of seven control points, rising unevenly (no knot of it comes
    /// out without moving it).
    fn wave() -> NurbsCurve {
        let pts: Vec<Vec3> = [
            [0.0, 0.0],
            [1.0, 2.0],
            [2.5, 2.5],
            [4.0, 0.0],
            [5.5, -2.5],
            [7.0, -2.0],
            [8.0, 0.0],
        ]
        .iter()
        .map(|p| Vec3::new(p[0], p[1], 0.3 * p[0] * p[0]))
        .collect();
        let knots = vec![0.0, 0.0, 0.0, 0.0, 0.25, 0.5, 0.75, 1.0, 1.0, 1.0, 1.0];
        NurbsCurve::new_bspline(3, knots, &pts).unwrap()
    }

    fn worst(a: &NurbsCurve, b: &NurbsCurve) -> f64 {
        let (u0, u1) = a.domain();
        deviation(a, b, u0, u1)
    }

    #[test]
    fn an_inserted_knot_comes_out_again_and_a_corner_stays() {
        let c = wave();
        let twice = c.insert_knot(0.4, 2).unwrap();
        assert_eq!(twice.control_points().len(), 9);
        let (back, t) = remove_knot(&twice, 0.4, 2, 1e-9);
        assert_eq!(t, 2);
        assert_eq!(back.knots(), c.knots());
        for (a, b) in back.control_points().iter().zip(c.control_points()) {
            assert!(dist4(*a, *b) < 1e-9, "{a:?} {b:?}");
        }
        // an existing interior knot: removing it would move the curve
        let (same, t) = remove_knot(&c, 0.5, 1, 1e-6);
        assert_eq!((t, same.control_points().len()), (0, 7));
        // a knot that nearly comes out: within a tolerance above how far it is off
        let mut near = twice.control_points().to_vec();
        near[4].x += 1e-5;
        let near = NurbsCurve::from_homogeneous(3, twice.knots().to_vec(), near).unwrap();
        assert_eq!(remove_knot(&near, 0.4, 1, 1e-7).1, 0);
        let (out, t) = remove_knot(&near, 0.4, 1, 1e-3);
        assert_eq!(t, 1);
        assert!(worst(&out, &near) < 1e-3);
    }

    #[test]
    fn a_curve_raised_a_degree_comes_down_again() {
        // a quadratic, raised to cubic, is a cubic that reduces exactly
        let q = NurbsCurve::new_bspline(
            2,
            vec![0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0],
            &[
                Vec3::new(0.0, 0.0, 0.0),
                Vec3::new(1.0, 2.0, 0.0),
                Vec3::new(3.0, 2.0, 1.0),
                Vec3::new(4.0, 0.0, 1.0),
            ],
        )
        .unwrap();
        let cubic = elevate(&q, 3).unwrap();
        let down = reduce_degree(&cubic, 1e-9).expect("exactly a quadratic");
        assert_eq!(down.degree(), 2);
        assert!(worst(&down, &q) < 1e-9);
        // as smooth as it was: one knot inside, not a C0 join
        assert_eq!(down.control_points().len(), 4, "{:?}", down.knots());
        // a rational arc likewise
        let arc = make_arc(
            Vec3::ZERO,
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
            2.0,
            0.0,
            PI / 2.0,
        )
        .unwrap();
        let up = elevate(&arc, 3).unwrap();
        let back = reduce_degree(&up, 1e-9).expect("the arc again");
        assert!(worst(&back, &arc) < 1e-9);
        // a true cubic: not within a tight tolerance, within a loose one
        let w = wave();
        assert!(reduce_degree(&w, 1e-4).is_none());
        let loose = reduce_degree(&w, 0.5).expect("within 0.5");
        assert_eq!(loose.degree(), 2);
        assert!(worst(&loose, &w) <= 0.5);
    }
}
