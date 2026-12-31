//! Curves told by a law: the splines that run along a point worked out for every value of `t`
//! (an equation), cut where the law has a corner, with lines and circles as what they are.

use crate::geom::{Curve, Frame};
use crate::topo::Edge;
use nurbix_nurbs::{fit::interpolate_curve_at, ops::sub_curve, NurbsCurve, Vec3};

/// Why a law gives no curve.
#[derive(Clone, Debug, PartialEq)]
pub enum AlongError {
    /// The law says nothing at this `t`, and why.
    Undefined(f64, String),
    /// The curve jumps from one place to another at this `t`.
    Jumps(f64),
    /// It bends more sharply round this `t` than can be followed, or has too many corners.
    Wild(f64),
    /// It stays where it is.
    Still,
    /// From and to are the same.
    NoRange,
}

impl std::fmt::Display for AlongError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            AlongError::Undefined(t, why) => write!(f, "no point at t = {t:.4}: {why}"),
            AlongError::Jumps(t) => write!(f, "the curve jumps at t = {t:.4}"),
            AlongError::Wild(t) => write!(f, "the curve is too wild round t = {t:.4}"),
            AlongError::Still => f.write_str("the curve stays in one point"),
            AlongError::NoRange => f.write_str("the curve needs a stretch of t to run over"),
        }
    }
}

impl std::error::Error for AlongError {}

type Law<'a> = &'a dyn Fn(f64) -> Result<Vec3, String>;

/// How near the splines come to the law, against the size of the curve.
const NEAR: f64 = 1e-7;
/// The most corners a curve is cut at.
const CORNERS: usize = 256;

/// The edges along `law` for `t` from `from` to `to`, one after the other, each beginning
/// exactly where the one before it ends; they meet in the law's corners. A closed smooth curve
/// is one edge, as smooth where it closes as elsewhere.
pub fn along(law: Law, from: f64, to: f64) -> Result<Vec<Edge>, AlongError> {
    if !(from.is_finite() && to.is_finite()) || (to - from).abs() <= 1e-12 * from.abs().max(1.0) {
        return Err(AlongError::NoRange);
    }
    let at = |t: f64| match law(t) {
        Ok(p) if p.x.is_finite() && p.y.is_finite() && p.z.is_finite() => Ok(p),
        Ok(_) => Err(AlongError::Undefined(t, "not a finite number".into())),
        Err(why) => Err(AlongError::Undefined(t, why)),
    };
    // the size, by which everything else is measured
    let first: Vec<Vec3> = (0..=256)
        .map(|k| at(from + (to - from) * k as f64 / 256.0))
        .collect::<Result<_, _>>()?;
    let size = first
        .iter()
        .map(|p| (*p - first[0]).length())
        .fold(0.0, f64::max);
    if size <= 1e-9 {
        return Err(AlongError::Still);
    }
    let tol = (NEAR * size).max(1e-9);
    let round = (first[256] - first[0]).length() <= tol;
    if round {
        if let Some(c) = closed(&at, from, to, tol)? {
            return Ok(vec![edge(c, size)]);
        }
    }
    let mut ends = vec![(from, to)];
    let mut done: Vec<(f64, NurbsCurve)> = Vec::new();
    let mut cuts = 0;
    while let Some((a, b)) = ends.pop() {
        match smooth(&at, a, b, tol)? {
            Ok(c) => done.push((a, c)),
            Err(t) => {
                cuts += 1;
                let least = 1e-9 * (to - from).abs();
                if cuts > CORNERS || (t - a).abs() < least || (b - t).abs() < least {
                    return Err(AlongError::Wild(t));
                }
                ends.push((t, b));
                ends.push((a, t));
            }
        }
    }
    done.sort_by(|p, q| ((p.0 - from) / (to - from)).total_cmp(&((q.0 - from) / (to - from))));
    let mut out: Vec<Edge> = done.into_iter().map(|(_, c)| edge(c, size)).collect();
    // (told to the last bit once, for both)
    for k in 1..out.len() {
        out[k].start = out[k - 1].end;
    }
    let last = out.len() - 1;
    if round && last > 0 {
        out[last].end = out[0].start;
    }
    Ok(out)
}

/// How many spans the splines are tried with.
const SPANS: [usize; 9] = [6, 12, 24, 48, 96, 192, 384, 768, 1536];

/// The spline along the law from `a` to `b`, or where the law has to be cut for one.
fn smooth(
    at: &dyn Fn(f64) -> Result<Vec3, AlongError>,
    a: f64,
    b: f64,
    tol: f64,
) -> Result<Result<NurbsCurve, f64>, AlongError> {
    let t = |s: f64| a + (b - a) * s;
    let mut before = f64::INFINITY;
    let mut worst = 0.5;
    for n in SPANS {
        let s: Vec<f64> = (0..=n).map(|k| k as f64 / n as f64).collect();
        let pts: Vec<Vec3> = s.iter().map(|s| at(t(*s))).collect::<Result<_, _>>()?;
        let Ok(c) = interpolate_curve_at(&pts, &s, 5) else {
            return Err(AlongError::Wild(t(0.5)));
        };
        let mut off = 0.0;
        for k in 0..n {
            for part in [0.5, 0.21] {
                let s = (k as f64 + part) / n as f64;
                let d = (at(t(s))? - c.point_at(s)).length();
                if d > off {
                    (off, worst) = (d, (k as f64 + 0.5) / n as f64);
                }
            }
        }
        if off <= tol {
            return Ok(match cusp(&c) {
                Some(s) => Err(t(s)),
                None => Ok(c),
            });
        }
        // twice the spans bring a smooth law 64 times nearer; a corner not even four times
        if n >= 96 && off > before / 4.0 {
            let h = 1.5 / n as f64;
            return Ok(Err(corner(at, t(worst - h), t(worst + h), (a, b), tol)?));
        }
        before = off;
    }
    Ok(Err(corner(
        at,
        t(worst - 1e-3),
        t(worst + 1e-3),
        (a, b),
        tol,
    )?))
}

/// The closed spline along a law that comes back to where it began, as smooth there as it is
/// elsewhere; none where the law is not smooth all round.
fn closed(
    at: &dyn Fn(f64) -> Result<Vec3, AlongError>,
    a: f64,
    b: f64,
    tol: f64,
) -> Result<Option<NurbsCurve>, AlongError> {
    let mut before = f64::INFINITY;
    for n in SPANS {
        // (run on past both ends by a few spans, as if round again)
        const PAST: usize = 6;
        let all = n + 2 * PAST;
        let share = |k: usize| k as f64 / all as f64;
        let ring: Vec<Vec3> = (0..n)
            .map(|k| at(a + (b - a) * k as f64 / n as f64))
            .collect::<Result<_, _>>()?;
        let pts: Vec<Vec3> = (0..=all).map(|k| ring[(k + n - PAST) % n]).collect();
        let s: Vec<f64> = (0..=all).map(share).collect();
        let Ok(c) = interpolate_curve_at(&pts, &s, 5) else {
            return Ok(None);
        };
        let mut off: f64 = 0.0;
        for k in 0..n {
            for part in [0.5, 0.21] {
                let on = at(a + (b - a) * (k as f64 + part) / n as f64)?;
                let is = c.point_at((k as f64 + PAST as f64 + part) / all as f64);
                off = off.max((on - is).length());
            }
        }
        if off <= tol {
            // (cut at the knots there, not a hair beside them)
            let knot = |s: f64| {
                let on = c.knots().iter().find(|k| (*k - s).abs() < 1e-9);
                on.copied().unwrap_or(s)
            };
            let c = sub_curve(&c, knot(share(PAST)), knot(share(PAST + n)));
            return Ok(cusp(&c).is_none().then_some(c));
        }
        if n >= 96 && off > before / 4.0 {
            return Ok(None);
        }
        before = off;
    }
    Ok(None)
}

/// Where the curve stops and turns back on itself, away from its ends.
fn cusp(c: &NurbsCurve) -> Option<f64> {
    let (a, b) = c.domain();
    let n = 8 * c.control_points().len();
    let at = |k: usize| a + (b - a) * k as f64 / n as f64;
    let fast = |t: f64| c.derivs_at(t, 1)[1].length();
    let speed: Vec<f64> = (0..=n).map(|k| fast(at(k))).collect();
    let most = speed.iter().copied().fold(0.0, f64::max);
    let mut found: Option<(f64, f64)> = None;
    for k in 1..n {
        if speed[k] > speed[k - 1] || speed[k] > speed[k + 1] || speed[k] > 0.05 * most {
            continue;
        }
        // (thirds, down to where it is slowest)
        let (mut lo, mut hi) = (at(k - 1), at(k + 1));
        for _ in 0..80 {
            let (p, q) = (lo + (hi - lo) / 3.0, hi - (hi - lo) / 3.0);
            if fast(p) < fast(q) {
                hi = q;
            } else {
                lo = p;
            }
        }
        let t = 0.5 * (lo + hi);
        let end = 1e-3 * (b - a);
        if fast(t) < 1e-4 * most && t - a > end && b - t > end {
            // it turns: the ways before and after are not one
            let h = 1e-3 * (b - a);
            let way = |t: f64| c.derivs_at(t, 1)[1];
            let (p, q) = (way(t - h), way(t + h));
            let turns = p.dot(q) < 0.9 * p.length() * q.length();
            if turns && found.is_none_or(|f| fast(t) < f.0) {
                found = Some((fast(t), (t - a) / (b - a)));
            }
        }
    }
    found.map(|f| f.1)
}

/// The `t` between `lo` and `hi` where the law has its corner, or an error where it jumps.
fn corner(
    at: &dyn Fn(f64) -> Result<Vec3, AlongError>,
    lo: f64,
    hi: f64,
    (a, b): (f64, f64),
    tol: f64,
) -> Result<f64, AlongError> {
    let inside = |t: f64| t.clamp(a.min(b), a.max(b));
    let (mut lo, mut hi) = (inside(lo.min(hi)), inside(lo.max(hi)));
    let bend = |l: f64, r: f64| -> Result<f64, AlongError> {
        // (more places than the middle: a corner there would hide)
        let mut most: f64 = 0.0;
        for part in [0.5, 0.31, 0.69] {
            let m = l + (r - l) * part;
            let on = at(l)? * (1.0 - part) + at(r)? * part;
            most = most.max((at(m)? - on).length());
        }
        Ok(most)
    };
    for _ in 0..200 {
        let m = 0.5 * (lo + hi);
        if m <= lo || m >= hi || hi - lo < 1e-13 * (b - a).abs() {
            break;
        }
        let q = 0.25 * (hi - lo);
        // the half with the corner, or the middle one of the same length
        let parts = [(lo, m), (lo + q, hi - q), (m, hi)];
        let mut best = (f64::NEG_INFINITY, (lo, m));
        for p in parts {
            let v = bend(p.0, p.1)?;
            if v > best.0 {
                best = (v, p);
            }
        }
        (lo, hi) = best.1;
    }
    if (at(hi)? - at(lo)?).length() > tol {
        return Err(AlongError::Jumps(0.5 * (lo + hi)));
    }
    Ok(0.5 * (lo + hi))
}

/// The spline as an edge: as a line or a circle where it is one.
fn edge(c: NurbsCurve, size: f64) -> Edge {
    let (t0, t1) = c.domain();
    let n = (2 * c.control_points().len()).max(16);
    let pts: Vec<Vec3> = (0..=n)
        .map(|k| c.point_at(t0 + (t1 - t0) * k as f64 / n as f64))
        .collect();
    let (a, b) = (pts[0], pts[n]);
    straight(&pts, size)
        .or_else(|| circular(&pts, size))
        .unwrap_or_else(|| Edge::spanning(Curve::Nurbs(std::sync::Arc::new(c)), a, b, t0, t1))
}

fn straight(pts: &[Vec3], size: f64) -> Option<Edge> {
    let (a, b) = (pts[0], pts[pts.len() - 1]);
    let l = (b - a).length();
    if l < 1e-6 * size {
        return None;
    }
    let dir = (b - a) * (1.0 / l);
    let mut run = 0.0;
    for p in pts {
        let s = (*p - a).dot(dir);
        if ((*p - a) - dir * s).length() > 1e-9 * size || s < run - 1e-9 * size {
            return None;
        }
        run = s;
    }
    Some(Edge::spanning(Curve::Line { o: a, dir }, a, b, 0.0, l))
}

fn circular(pts: &[Vec3], size: f64) -> Option<Edge> {
    // the circle through three points a good way apart
    let n = pts.len() - 1;
    let (a, b, c) = (pts[0], pts[n / 3], pts[2 * n / 3]);
    let (u, v) = (b - a, c - a);
    let w = u.cross(v);
    let ww = w.dot(w);
    if ww.sqrt() < 1e-6 * size * size {
        return None;
    }
    let o = a + (w.cross(u) * v.dot(v) + v.cross(w) * u.dot(u)) * (0.5 / ww);
    let radius = (a - o).length();
    let x = (a - o) * (1.0 / radius);
    let mut z = w * (1.0 / ww.sqrt());
    if x.cross(pts[1] - a).dot(z) < 0.0 {
        z = z * -1.0;
    }
    let frame = Frame {
        o,
        x,
        y: z.cross(x),
        z,
    };
    // on it, and round it one way, once at the most
    let tol = 2.0 * NEAR * size;
    let mut turned = 0.0;
    for two in pts.windows(2) {
        let d = two[1] - o;
        if (d.length() - radius).abs() > tol || d.dot(z).abs() > tol {
            return None;
        }
        let e = two[0] - o;
        let step = e.cross(d).dot(z).atan2(e.dot(d));
        if step <= 0.0 {
            return None;
        }
        turned += step;
    }
    if turned > std::f64::consts::TAU + 1e-6 || radius > 1e4 * size {
        return None;
    }
    let whole = (pts[n] - pts[0]).length() <= tol && turned > 6.0;
    let turned = if whole { std::f64::consts::TAU } else { turned };
    let end = if whole { pts[0] } else { pts[n] };
    let curve = Curve::Circle { frame, radius };
    Some(Edge::spanning(curve, pts[0], end, 0.0, turned))
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::{PI, TAU};

    fn v(x: f64, y: f64, z: f64) -> Vec3 {
        Vec3::new(x, y, z)
    }

    /// The edges run along the law, one after the other.
    fn follow(law: &dyn Fn(f64) -> Vec3, from: f64, to: f64, edges: usize) -> Vec<Edge> {
        let made = along(&|t| Ok(law(t)), from, to).unwrap();
        assert_eq!(made.len(), edges);
        assert!((made[0].start - law(from)).length() < 1e-5);
        assert!((made[edges - 1].end - law(to)).length() < 1e-5);
        for w in made.windows(2) {
            assert_eq!(w[0].end, w[1].start);
        }
        let mut all = Vec::new();
        for e in &made {
            let (a, b) = e.range();
            let n = 4000 / edges;
            all.extend((0..=n).map(|k| e.curve.point(a + (b - a) * k as f64 / n as f64)));
            assert!((e.curve.point(a) - e.start).length() < 1e-5);
            assert!((e.curve.point(b) - e.end).length() < 1e-5);
        }
        for k in 0..=300 {
            let p = law(from + (to - from) * k as f64 / 300.0);
            // (to the chords between the points taken)
            let near = all.windows(2).map(|w| {
                let d = w[1] - w[0];
                let s = ((p - w[0]).dot(d) / d.dot(d).max(1e-300)).clamp(0.0, 1.0);
                (w[0] + d * s - p).length()
            });
            let near = near.fold(f64::INFINITY, f64::min);
            assert!(near < 2e-3, "{near} at {k}");
        }
        made
    }

    #[test]
    fn a_helix_and_a_knot_are_one_smooth_edge() {
        let helix = |t: f64| v(10.0 * t.cos(), 10.0 * t.sin(), 1.5 * t);
        let e = follow(&helix, 0.0, 12.0 * PI, 1);
        let long = crate::wire::length(&[std::sync::Arc::new(e[0].clone())]);
        let want = 12.0 * PI * (100.0f64 + 2.25).sqrt();
        assert!((long - want).abs() < 1e-3 * want, "{long} {want}");
        // a trefoil knot comes back to where it began, as smoothly as it runs elsewhere
        let knot = |t: f64| {
            let r = 10.0 + 4.0 * (3.0 * t).cos();
            v(
                r * (2.0 * t).cos(),
                r * (2.0 * t).sin(),
                4.0 * (3.0 * t).sin(),
            )
        };
        let e = &follow(&knot, 0.0, TAU, 1)[0];
        assert!((e.start - e.end).length() < 1e-9);
        let Curve::Nurbs(c) = &e.curve else { panic!() };
        let (a, b) = c.domain();
        let (p, q) = (c.derivs_at(a, 2), c.derivs_at(b, 2));
        for k in 1..3 {
            let d = (p[k] - q[k]).length() / p[k].length();
            assert!(d < 1e-4, "{k}: {d}");
        }
    }

    #[test]
    fn lines_and_circles_are_what_they_are() {
        let e = follow(&|t| v(t * t, 2.0 * t * t, 1.0), 0.0, 3.0, 1);
        assert!(matches!(e[0].curve, Curve::Line { .. }));
        let ring = |t: f64| v(5.0 * t.cos(), 1.0, 5.0 * t.sin() + 2.0);
        let e = follow(&ring, 0.3, 0.3 + TAU, 1);
        assert!(matches!(e[0].curve, Curve::Circle { radius, .. } if (radius - 5.0).abs() < 1e-6));
        assert!((e[0].range().1 - TAU).abs() < 1e-12);
        let e = follow(&ring, 2.0, -1.0, 1);
        assert!(matches!(e[0].curve, Curve::Circle { .. }));
        // twice round is no circle's edge
        let e = follow(&ring, 0.0, 2.0 * TAU, 1);
        assert!(matches!(e[0].curve, Curve::Nurbs(_)));
    }

    #[test]
    fn a_law_with_corners_is_cut_there() {
        let e = follow(&|t| v(t, (t - 1.234).abs(), 0.0), 0.0, 3.0, 2);
        assert!(e.iter().all(|e| matches!(e.curve, Curve::Line { .. })));
        assert!((e[0].end - v(1.234, 0.0, 0.0)).length() < 1e-6);
        follow(&|t| v(t, t.sin().abs(), 0.0), 1.0, 10.0, 4);
        // three arches of a cycloid stand on two cusps
        let e = follow(
            &|t| v(2.0 * (t - t.sin()), 2.0 * (1.0 - t.cos()), 0.0),
            0.0,
            3.0 * TAU,
            3,
        );
        assert!((e[0].end - v(2.0 * TAU, 0.0, 0.0)).length() < 1e-4);
        // a closed one with corners: a square's outline
        let square = |t: f64| {
            let (c, s) = (t.cos(), t.sin());
            let k = 1.0 / c.abs().max(s.abs());
            v(c * k, s * k, 0.0)
        };
        let e = follow(&square, 0.0, TAU, 5);
        assert_eq!(e[4].end, e[0].start);
    }

    #[test]
    fn what_is_no_curve_is_refused() {
        let no = |law: &dyn Fn(f64) -> Vec3, a, b| along(&|t| Ok(law(t)), a, b).unwrap_err();
        assert_eq!(no(&|_| v(1.0, 2.0, 3.0), 0.0, 1.0), AlongError::Still);
        assert_eq!(no(&|t| v(t, 0.0, 0.0), 1.0, 1.0), AlongError::NoRange);
        match no(&|t| v(t, t.floor(), 0.0), 0.25, 1.7) {
            AlongError::Jumps(t) => assert!((t - 1.0).abs() < 1e-6),
            e => panic!("{e}"),
        }
        let e = no(&|t| v(t, 1.0 / t, 0.0), 0.0, 1.0);
        assert!(matches!(e, AlongError::Undefined(t, _) if t == 0.0));
        let e = no(&|t| v(t, (1.0 / t).sin(), 0.0), 1e-9, 1.0);
        assert!(
            matches!(e, AlongError::Wild(_) | AlongError::Jumps(_)),
            "{e}"
        );
        let e = no(&|t| v(t, 1.0 / (t - 0.3337), 0.0), 0.0, 1.0);
        assert!(!matches!(e, AlongError::Still), "{e}");
    }
}
