//! Constructive start for the solver (Owen 1991; the propagation step of Fudos and Hoffmann
//! 1997), after solidcraft's `crates/sketch/src/construct.rs` (MIT or Apache-2.0).
//!
//! Before Levenberg–Marquardt runs, every point that two constraints pin down relative to
//! points already placed goes to where they put it: the intersection of two loci (a point,
//! a circle, a line, a ray). It starts from the fixed points (or, with none, from the first
//! constrained point where it is: nothing decides where the sketch lies) and repeats until
//! nothing more is placed. A point with only one locus on placed points keeps its place.
//!
//! Of two mirror-image intersections the one keeping the orientation the points had before
//! the solve is taken: a dimension edit keeps each triangle turning the way it did and each
//! point on its side of a line, instead of the iteration falling into a mirrored solution.
//! The placed points' coordinates (and the radii their dimensions set) are then held while
//! LM solves the rest; when it cannot, the solve starts again from the placed points with
//! nothing held, and then from where the points were.
//!
//! What the loci are read from: coincident points, fixed points, distances, horizontal and
//! vertical points and their distances, points on lines and on circles of known radius,
//! midpoints, symmetric points, concentric circles, distances from lines, lines parallel or
//! perpendicular to placed lines, lines at an angle to placed lines (a ray: the angle has a
//! sign), equal lengths, arc radii and arcs' equal radii. Tangencies and anything else are left
//! to LM. Rigid structures no point-by-point order reaches are placed by merging clusters
//! ([`crate::cluster`]) once propagation stops, and propagation goes on from them.

use crate::{Constraint as K, Pt, Sketch};

type P = [f64; 2];

fn sub(a: P, b: P) -> P {
    [a[0] - b[0], a[1] - b[1]]
}

fn add(a: P, b: P) -> P {
    [a[0] + b[0], a[1] + b[1]]
}

fn mul(a: P, k: f64) -> P {
    [a[0] * k, a[1] * k]
}

fn dot(a: P, b: P) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}

fn cross(a: P, b: P) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}

fn norm(a: P) -> f64 {
    a[0].hypot(a[1])
}

fn unit(a: P) -> Option<P> {
    let l = norm(a);
    (l > 1e-12).then(|| [a[0] / l, a[1] / l])
}

fn rot(a: P, t: f64) -> P {
    let (s, c) = t.sin_cos();
    [a[0] * c - a[1] * s, a[0] * s + a[1] * c]
}

/// Where a constraint puts a point, given the points placed.
#[derive(Clone, Copy, Debug)]
enum Locus {
    At(P),
    /// About `c` (where it was before: `old`), radius `r`.
    Circle {
        c: P,
        old: P,
        r: f64,
    },
    /// Through `p` along unit `d`.
    Line {
        p: P,
        d: P,
    },
    /// From `p` along unit `d` (not back).
    Ray {
        p: P,
        d: P,
    },
}

/// The start for the solve: the unknowns with the placed points in, and which are held.
pub(crate) struct Seed {
    pub x: Vec<f64>,
    pub held: Vec<bool>,
}

/// A point placed: where, and whether it rests on a guess (a free sketch's first direction).
#[derive(Clone, Copy)]
struct Placed {
    at: P,
    guess: bool,
}

pub(crate) fn seed(s: &Sketch) -> Seed {
    let n = s.points.len();
    let old: Vec<P> = (0..n).map(|i| s.point(Pt(i))).collect();
    let mut placed: Vec<Option<Placed>> = vec![None; n];
    let mut x = s.x.clone();
    let mut held = vec![false; x.len()];
    // radii their dimensions set
    let mut radius: Vec<Option<f64>> = vec![None; s.circles.len()];
    for c in &s.constraints {
        if let K::Radius(ci, v) = *c {
            if v.is_finite() && v > 0.0 {
                radius[ci.0] = Some(v);
            }
        }
    }
    // the constraints touching each point
    let mut touching: Vec<Vec<usize>> = vec![Vec::new(); n];
    for (k, c) in s.constraints.iter().enumerate() {
        for p in points_of(s, c) {
            if p.0 < n && !touching[p.0].contains(&k) {
                touching[p.0].push(k);
            }
        }
    }
    let mut any_fixed = false;
    for c in &s.constraints {
        if let K::Fixed(p, t) = *c {
            if p.0 < n && t.iter().all(|v| v.is_finite()) {
                placed[p.0] = Some(Placed {
                    at: t,
                    guess: false,
                });
                any_fixed = true;
            }
        }
    }
    if !any_fixed {
        // nothing says where the sketch is: it stays where its first constrained point is
        match (0..n).find(|&i| !touching[i].is_empty()) {
            Some(i) => {
                placed[i] = Some(Placed {
                    at: old[i],
                    guess: false,
                })
            }
            None => return Seed { x, held },
        }
    }
    let mut floated = false;
    loop {
        let mut changed = true;
        while changed {
            changed = false;
            for p in 0..n {
                if placed[p].is_some() {
                    continue;
                }
                if let Some(pl) = place(s, p, &touching[p], &placed, &old, &radius) {
                    placed[p] = Some(pl);
                    changed = true;
                }
            }
            if !changed {
                // a rigid structure no point reaches alone: its clusters merged
                // ([`crate::cluster`]); resting on a guess if anything placed does
                let at: Vec<Option<P>> = placed.iter().map(|q| q.map(|q| q.at)).collect();
                let guess = placed.iter().any(|q| q.is_some_and(|q| q.guess));
                for (p, q) in crate::cluster::place(s, &at, &old) {
                    placed[p] = Some(Placed { at: q, guess });
                    changed = true;
                }
            }
        }
        // a sketch with nothing fixed may also turn freely: once, a point at a distance from
        // the placed one keeps its direction (a guess the solve may move)
        if any_fixed || floated {
            break;
        }
        floated = true;
        let mut float = None;
        'find: for p in 0..n {
            if placed[p].is_some() {
                continue;
            }
            for &k in &touching[p] {
                if let K::Distance(a, b, d) = s.constraints[k] {
                    let q = if a.0 == p { b } else { a };
                    if let (Some(Some(pq)), true) = (placed.get(q.0), d > 0.0) {
                        if let Some(u) = unit(sub(old[p], old[q.0])) {
                            float = Some((p, add(pq.at, mul(u, d))));
                            break 'find;
                        }
                    }
                }
            }
        }
        match float {
            Some((p, at)) => placed[p] = Some(Placed { at, guess: true }),
            None => break,
        }
    }
    for (i, pl) in placed.iter().enumerate() {
        if let Some(pl) = pl {
            let [ix, iy] = s.points[i];
            x[ix] = pl.at[0];
            x[iy] = pl.at[1];
            if !pl.guess {
                held[ix] = true;
                held[iy] = true;
            }
        }
    }
    for (ci, r) in radius.iter().enumerate() {
        if let Some(r) = r {
            let v = s.circles[ci].1;
            x[v] = *r;
            held[v] = true;
        }
    }
    Seed { x, held }
}

/// The points a constraint reads (lines and circles by their points).
fn points_of(s: &Sketch, c: &K) -> Vec<Pt> {
    let line = |l: crate::Line| {
        let (a, b) = s.lines[l.0];
        [a, b]
    };
    let centre = |c: crate::Circle| s.circles[c.0].0;
    let arc = |a: crate::ArcId| {
        let (c, st, en) = s.arcs[a.0];
        [c, st, en]
    };
    match *c {
        K::Coincident(a, b)
        | K::Horizontal(a, b)
        | K::Vertical(a, b)
        | K::Distance(a, b, _)
        | K::HorizontalDistance(a, b, _)
        | K::VerticalDistance(a, b, _) => vec![a, b],
        K::Fixed(a, _) => vec![a],
        K::PointOnLine(p, l) | K::Midpoint(p, l) | K::PointLineDistance(p, l, _) => {
            let mut v = vec![p];
            v.extend(line(l));
            v
        }
        K::PointOnCircle(p, c) => vec![p, centre(c)],
        K::Parallel(l1, l2)
        | K::Perpendicular(l1, l2)
        | K::EqualLength(l1, l2)
        | K::Angle(l1, l2, _)
        | K::Collinear(l1, l2) => {
            let mut v = line(l1).to_vec();
            v.extend(line(l2));
            v
        }
        K::Radius(c, _) => vec![centre(c)],
        K::EqualRadius(c1, c2) | K::Concentric(c1, c2) | K::TangentCircles(c1, c2, _) => {
            vec![centre(c1), centre(c2)]
        }
        K::Tangent(l, c) => {
            let mut v = line(l).to_vec();
            v.push(centre(c));
            v
        }
        K::Symmetric(p, q, l) => {
            let mut v = vec![p, q];
            v.extend(line(l));
            v
        }
        K::ArcRadius(a, _) | K::ArcLength(a, _) => arc(a).to_vec(),
        K::TangentArcLine(l, a) => {
            let mut v = line(l).to_vec();
            v.extend(arc(a));
            v
        }
    }
}

/// Where the constraints put point `p`, if two loci on placed points (or one exact point) do.
fn place(
    s: &Sketch,
    p: usize,
    touching: &[usize],
    placed: &[Option<Placed>],
    old: &[P],
    radius: &[Option<f64>],
) -> Option<Placed> {
    let mut loci: Vec<(Locus, bool)> = Vec::new();
    for &k in touching {
        loci_of(s, &s.constraints[k], p, placed, old, radius, &mut loci);
    }
    // the arcs' own rule: both ends as far from the centre
    for &(c, st, en) in &s.arcs {
        let ends = [(st, en), (en, st)];
        for (me, other) in ends {
            if me.0 == p {
                if let (Some(pc), Some(po)) = (placed[c.0], placed[other.0]) {
                    let r = norm(sub(po.at, pc.at));
                    loci.push((
                        Locus::Circle {
                            c: pc.at,
                            old: old[c.0],
                            r,
                        },
                        pc.guess || po.guess,
                    ));
                }
            }
        }
    }
    if loci.is_empty() {
        return None;
    }
    if let Some(&(Locus::At(at), guess)) = loci.iter().find(|(l, _)| matches!(l, Locus::At(_))) {
        return Some(Placed { at, guess });
    }
    let scale = loci
        .iter()
        .map(|(l, _)| match l {
            Locus::At(a) | Locus::Line { p: a, .. } | Locus::Ray { p: a, .. } => norm(*a),
            Locus::Circle { c, r, .. } => norm(*c) + r,
        })
        .fold(1.0, f64::max);
    let tol = 1e-9 * scale;
    for i in 0..loci.len() {
        for j in i + 1..loci.len() {
            let (a, b) = (loci[i], loci[j]);
            let Some(at) = meet(a.0, b.0, old[p], tol) else {
                continue;
            };
            // every other locus must agree
            if loci.iter().all(|(l, _)| off(*l, at) < 1e-7 * scale) {
                return Some(Placed {
                    at,
                    guess: a.1 || b.1,
                });
            }
        }
    }
    None
}

/// How far `q` lies from the locus.
fn off(l: Locus, q: P) -> f64 {
    match l {
        Locus::At(a) => norm(sub(q, a)),
        Locus::Circle { c, r, .. } => (norm(sub(q, c)) - r).abs(),
        Locus::Line { p, d } => cross(d, sub(q, p)).abs(),
        Locus::Ray { p, d } => {
            let t = dot(sub(q, p), d);
            if t < -1e-9 * norm(p).max(1.0) {
                norm(sub(q, p))
            } else {
                cross(d, sub(q, p)).abs()
            }
        }
    }
}

/// Where two loci cross, the branch the point was on before (`was`); `None` where they
/// do not cross, or only touch.
fn meet(a: Locus, b: Locus, was: P, tol: f64) -> Option<P> {
    use Locus::*;
    let line_of = |l: Locus| match l {
        Line { p, d } => Some((p, d, false)),
        Ray { p, d } => Some((p, d, true)),
        _ => None,
    };
    match (a, b) {
        (Circle { .. }, Line { .. } | Ray { .. }) => meet(b, a, was, tol),
        (Line { .. } | Ray { .. }, Line { .. } | Ray { .. }) => {
            let ((p1, d1, r1), (p2, d2, r2)) = (line_of(a)?, line_of(b)?);
            let den = cross(d1, d2);
            if den.abs() < 1e-9 {
                return None;
            }
            let w = sub(p2, p1);
            let (t, u) = (cross(w, d2) / den, cross(w, d1) / den);
            if (r1 && t < -tol) || (r2 && u < -tol) {
                return None;
            }
            Some(add(p1, mul(d1, t)))
        }
        (Line { p, d } | Ray { p, d }, Circle { c, old, r }) => {
            let ray = matches!(a, Ray { .. });
            // the foot of the centre on the line, and half the chord
            let t0 = dot(sub(c, p), d);
            let foot = add(p, mul(d, t0));
            let h2 = r * r - norm(sub(foot, c)).powi(2);
            if h2 <= tol * r.max(1.0) {
                return None;
            }
            let h = h2.sqrt();
            let cands = [t0 + h, t0 - h];
            let ok: Vec<f64> = cands.into_iter().filter(|t| !ray || *t >= -tol).collect();
            match ok.len() {
                0 => None,
                1 => Some(add(p, mul(d, ok[0]))),
                _ => {
                    // the side of the centre it was on, along the line
                    let side = dot(d, sub(was, old));
                    let t = if side >= 0.0 { t0 + h } else { t0 - h };
                    Some(add(p, mul(d, t)))
                }
            }
        }
        (
            Circle {
                c: c1,
                old: o1,
                r: r1,
            },
            Circle {
                c: c2,
                old: o2,
                r: r2,
            },
        ) => {
            let dv = sub(c2, c1);
            let dd = norm(dv);
            if dd < 1e-12 {
                return None;
            }
            let a = (r1 * r1 - r2 * r2 + dd * dd) / (2.0 * dd);
            let h2 = r1 * r1 - a * a;
            if h2 <= tol * r1.max(1.0) {
                return None;
            }
            let h = h2.sqrt();
            let e = mul(dv, 1.0 / dd);
            let mid = add(c1, mul(e, a));
            let left = [-e[1], e[0]];
            // the side of the line between the centres it was on
            let side = cross(sub(o2, o1), sub(was, o1));
            let sign = if side >= 0.0 { 1.0 } else { -1.0 };
            Some(add(mid, mul(left, h * sign)))
        }
        _ => None,
    }
}

/// The loci constraint `c` gives point `p` with the points placed, each with whether it rests
/// on a guess.
fn loci_of(
    s: &Sketch,
    c: &K,
    p: usize,
    placed: &[Option<Placed>],
    old: &[P],
    radius: &[Option<f64>],
    out: &mut Vec<(Locus, bool)>,
) {
    let got = |q: Pt| placed.get(q.0).copied().flatten();
    let line = |l: crate::Line| s.lines[l.0];
    // the other end of line `l` when `p` is one end, and whether `p` is its first point
    let other_end = |l: crate::Line| {
        let (a, b) = line(l);
        if a.0 == p && b.0 != p {
            Some((b, true))
        } else if b.0 == p && a.0 != p {
            Some((a, false))
        } else {
            None
        }
    };
    // a placed line: its start and direction (first to second point)
    let placed_line = |l: crate::Line| {
        let (a, b) = line(l);
        if a.0 == p || b.0 == p {
            return None;
        }
        let (pa, pb) = (got(a)?, got(b)?);
        Some((pa.at, sub(pb.at, pa.at), pa.guess || pb.guess))
    };
    match *c {
        K::Coincident(a, b) => {
            let q = if a.0 == p { b } else { a };
            if let Some(pq) = got(q) {
                out.push((Locus::At(pq.at), pq.guess));
            }
        }
        K::Distance(a, b, d) if d > 0.0 => {
            let q = if a.0 == p { b } else { a };
            if q.0 != p {
                if let Some(pq) = got(q) {
                    out.push((
                        Locus::Circle {
                            c: pq.at,
                            old: old[q.0],
                            r: d,
                        },
                        pq.guess,
                    ));
                }
            }
        }
        K::Horizontal(a, b) | K::Vertical(a, b) => {
            let q = if a.0 == p { b } else { a };
            if let Some(pq) = got(q) {
                let d = if matches!(c, K::Horizontal(..)) {
                    [1.0, 0.0]
                } else {
                    [0.0, 1.0]
                };
                out.push((Locus::Line { p: pq.at, d }, pq.guess));
            }
        }
        K::HorizontalDistance(a, b, d) | K::VerticalDistance(a, b, d) => {
            // b - a = d along the axis
            let horizontal = matches!(c, K::HorizontalDistance(..));
            let (q, shift) = if b.0 == p { (a, d) } else { (b, -d) };
            if let Some(pq) = got(q) {
                let (at, dir) = if horizontal {
                    ([pq.at[0] + shift, pq.at[1]], [0.0, 1.0])
                } else {
                    ([pq.at[0], pq.at[1] + shift], [1.0, 0.0])
                };
                out.push((Locus::Line { p: at, d: dir }, pq.guess));
            }
        }
        K::PointOnLine(q, l) if q.0 == p => {
            if let Some((o, d, g)) = placed_line(l) {
                if let Some(d) = unit(d) {
                    out.push((Locus::Line { p: o, d }, g));
                }
            }
        }
        K::PointOnCircle(q, ci) => {
            let (centre, _) = s.circles[ci.0];
            let Some(r) = radius[ci.0] else { return };
            let other = if q.0 == p {
                centre
            } else if centre.0 == p {
                q
            } else {
                return;
            };
            if let Some(po) = got(other) {
                out.push((
                    Locus::Circle {
                        c: po.at,
                        old: old[other.0],
                        r,
                    },
                    po.guess,
                ));
            }
        }
        K::Midpoint(q, l) => {
            let (a, b) = line(l);
            if q.0 == p {
                if let (Some(pa), Some(pb)) = (got(a), got(b)) {
                    out.push((Locus::At(mul(add(pa.at, pb.at), 0.5)), pa.guess || pb.guess));
                }
            } else if let Some(pq) = got(q) {
                let other = if a.0 == p { b } else { a };
                if let Some(po) = got(other) {
                    out.push((Locus::At(sub(mul(pq.at, 2.0), po.at)), pq.guess || po.guess));
                }
            }
        }
        K::Symmetric(a, b, l) => {
            let q = if a.0 == p {
                b
            } else if b.0 == p {
                a
            } else {
                return;
            };
            if let (Some(pq), Some((o, d, g))) = (got(q), placed_line(l)) {
                if let Some(d) = unit(d) {
                    let w = sub(pq.at, o);
                    let foot = add(o, mul(d, dot(w, d)));
                    out.push((Locus::At(sub(mul(foot, 2.0), pq.at)), pq.guess || g));
                }
            }
        }
        K::Concentric(c1, c2) => {
            let (a, b) = (s.circles[c1.0].0, s.circles[c2.0].0);
            let q = if a.0 == p { b } else { a };
            if let Some(pq) = got(q) {
                out.push((Locus::At(pq.at), pq.guess));
            }
        }
        K::PointLineDistance(q, l, d) if q.0 == p => {
            if let Some((o, dir, g)) = placed_line(l) {
                if let Some(u) = unit(dir) {
                    // the residual: cross(dir, q - o) / |dir| = d: to the left of the line by d
                    let left = [-u[1], u[0]];
                    out.push((
                        Locus::Line {
                            p: add(o, mul(left, d)),
                            d: u,
                        },
                        g,
                    ));
                }
            }
        }
        K::Parallel(l1, l2) | K::Perpendicular(l1, l2) | K::Collinear(l1, l2) => {
            let turn = matches!(c, K::Perpendicular(..));
            for (mine, theirs) in [(l1, l2), (l2, l1)] {
                let (Some((q, _)), Some((o, d, g))) = (other_end(mine), placed_line(theirs)) else {
                    continue;
                };
                let Some(pq) = got(q) else { continue };
                let Some(u) = unit(d) else { continue };
                let u = if turn { [-u[1], u[0]] } else { u };
                if matches!(c, K::Collinear(..)) {
                    // collinear: on the placed line itself
                    out.push((Locus::Line { p: o, d: u }, g));
                } else {
                    out.push((Locus::Line { p: pq.at, d: u }, pq.guess || g));
                }
            }
        }
        K::Angle(l1, l2, th) => {
            // the angle from l1's direction to l2's is `th`
            for (mine, theirs, turn) in [(l2, l1, th), (l1, l2, -th)] {
                let (Some((q, first)), Some((_, d, g))) = (other_end(mine), placed_line(theirs))
                else {
                    continue;
                };
                let Some(pq) = got(q) else { continue };
                let Some(u) = unit(d) else { continue };
                let along = rot(u, turn);
                // p is the line's first point: it lies back from the second
                let d = if first { mul(along, -1.0) } else { along };
                out.push((Locus::Ray { p: pq.at, d }, pq.guess || g));
            }
        }
        K::EqualLength(l1, l2) => {
            for (mine, theirs) in [(l1, l2), (l2, l1)] {
                let (Some((q, _)), Some((_, d, g))) = (other_end(mine), placed_line(theirs)) else {
                    continue;
                };
                let Some(pq) = got(q) else { continue };
                let r = norm(d);
                if r > 1e-12 {
                    out.push((
                        Locus::Circle {
                            c: pq.at,
                            old: old[q.0],
                            r,
                        },
                        pq.guess || g,
                    ));
                }
            }
        }
        K::ArcRadius(a, r) if r > 0.0 => {
            let (centre, st, en) = s.arcs[a.0];
            if st.0 == p || en.0 == p {
                if let Some(pc) = got(centre) {
                    out.push((
                        Locus::Circle {
                            c: pc.at,
                            old: old[centre.0],
                            r,
                        },
                        pc.guess,
                    ));
                }
            } else if centre.0 == p {
                if let Some(ps) = got(st) {
                    out.push((
                        Locus::Circle {
                            c: ps.at,
                            old: old[st.0],
                            r,
                        },
                        ps.guess,
                    ));
                }
            }
        }
        _ => {}
    }
}
