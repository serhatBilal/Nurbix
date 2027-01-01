//! The shape a hose or a bundle of wires takes: a rod that bends but does not stretch, held at
//! its ends and led through points, of a given length, hanging by its weight or not. It lies
//! where its bending and its weight together are least.
//!
//! The rod is a chain of equal links. Its corners are found by Newton's method for the least of
//! the energy under the links' lengths (a banded system of four unknowns a node: its place and
//! the pull in the link before it), the energy made convex where it is not.

use nurbix_nurbs::Vec3;
use rayon::prelude::*;

/// What holds a rod.
#[derive(Clone, Debug, PartialEq)]
pub struct Held {
    /// Where it begins, goes through and ends; two at the least.
    pub through: Vec<Vec3>,
    /// The ways it leaves the first of them and arrives at the last, where those are given.
    pub out: Option<Vec3>,
    pub into: Option<Vec3>,
    /// How far it is straight at both ends.
    pub straight: [f64; 2],
}

/// How heavy it is for its stiffness: the share of bending and weight, `w / B` (1/mm³), and the
/// way down.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Weight {
    pub per_stiffness: f64,
    pub down: Vec3,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RodError {
    /// A value is no number, or two points are one.
    Points,
    /// It is too short to reach from point to point.
    TooShort,
    /// No resting shape was found.
    NoRest,
}

impl std::fmt::Display for RodError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            RodError::Points => "two points of a line are one, or a value is no number",
            RodError::TooShort => "it is too short to reach from point to point",
            RodError::NoRest => "no shape was found in which it rests",
        })
    }
}

impl std::error::Error for RodError {}

/// A rod at rest.
#[derive(Clone, Debug)]
pub struct Rod {
    /// Its middle line, evenly spaced from point to point.
    pub points: Vec<Vec3>,
    /// The ways along it at its ends.
    pub ways: [Vec3; 2],
    /// The places it is clamped at, each with the next free one.
    held: Vec<[usize; 2]>,
    /// Which of the points are those it is led through.
    pub at: Vec<usize>,
    pub length: f64,
    /// How long a smooth line through the same points is, with no thought of its bends.
    pub smooth: f64,
    /// How what it is longer than the chords is shared out to its stretches.
    pub share: Vec<f64>,
    /// How long it is at the least.
    least: f64,
}

fn unit(v: Vec3) -> Vec3 {
    v * (1.0 / v.length().max(1e-300))
}

/// A matrix with `k` places beside its diagonal on both sides, and `k` more for what the
/// exchange of rows fills.
struct Band {
    n: usize,
    k: usize,
    a: Vec<f64>,
}

impl Band {
    fn new(n: usize, k: usize) -> Band {
        Band {
            n,
            k,
            a: vec![0.0; n * (3 * k + 1)],
        }
    }

    fn at(&mut self, i: usize, j: usize) -> &mut f64 {
        let w = 3 * self.k + 1;
        &mut self.a[i * w + j + self.k - i]
    }

    /// The solution, or nothing where the system is singular.
    fn solve(mut self, mut b: Vec<f64>) -> Option<Vec<f64>> {
        let (n, k) = (self.n, self.k);
        for c in 0..n {
            let last = (c + k).min(n - 1);
            let p = (c..=last).max_by(|x, y| {
                let (a, b) = (self.at(*x, c).abs(), self.at(*y, c).abs());
                a.total_cmp(&b)
            })?;
            let right = (c + 2 * k).min(n - 1);
            if p != c {
                for j in c..=right {
                    let t = *self.at(p, j);
                    *self.at(p, j) = *self.at(c, j);
                    *self.at(c, j) = t;
                }
                b.swap(p, c);
            }
            let d = *self.at(c, c);
            if d.abs() < 1e-300 || !d.is_finite() {
                return None;
            }
            for r in c + 1..=last {
                let f = *self.at(r, c) / d;
                if f == 0.0 {
                    continue;
                }
                for j in c..=right {
                    let t = *self.at(c, j);
                    *self.at(r, j) -= f * t;
                }
                b[r] -= f * b[c];
            }
        }
        for c in (0..n).rev() {
            let right = (c + 2 * k).min(n - 1);
            let known: f64 = (c + 1..=right).map(|j| *self.at(c, j) * b[j]).sum();
            b[c] = (b[c] - known) / *self.at(c, c);
        }
        b.iter().all(|v| v.is_finite()).then_some(b)
    }
}

/// The chain between two held places: how many links, how long each.
struct Span {
    links: usize,
    h: f64,
}

/// A place of a span between `a` and `b` at `u`, leaving along `out` and arriving along `into`
/// with `m` times the chord as speed, and pushed `bulge` to the side.
fn hermite(a: Vec3, b: Vec3, ways: [Vec3; 2], m: f64, bulge: Vec3, u: f64) -> Vec3 {
    let (u2, u3) = (u * u, u * u * u);
    let c = (b - a).length() * m;
    let side = (std::f64::consts::PI * u).sin().powi(2);
    a * (2.0 * u3 - 3.0 * u2 + 1.0)
        + ways[0] * (c * (u3 - 2.0 * u2 + u))
        + b * (3.0 * u2 - 2.0 * u3)
        + ways[1] * (c * (u3 - u2))
        + bulge * side
}

/// The place on a line of points nearest to `p`: how far along it, and where.
pub fn nearest_on(line: &[Vec3], p: Vec3) -> (f64, Vec3) {
    let mut best = (f64::INFINITY, 0.0, line.first().copied().unwrap_or(p));
    let mut at = 0.0;
    for w in line.windows(2) {
        let d = w[1] - w[0];
        let l = d.length();
        let t = ((p - w[0]).dot(d) / (l * l).max(1e-300)).clamp(0.0, 1.0);
        let q = w[0] + d * t;
        let off = (p - q).length();
        if off < best.0 {
            best = (off, at + t * l, q);
        }
        at += l;
    }
    (best.1, best.2)
}

/// A smooth line through the places a rod is held at, with no thought of its bends.
pub fn smooth(held: &Held) -> Vec<Vec3> {
    let mut through = held.through.clone();
    let last = through.len().saturating_sub(1);
    if last == 0 {
        return through;
    }
    let ends = [through[0], through[last]];
    if let Some(w) = held.out {
        through[0] += unit(w) * held.straight[0];
    }
    if let Some(w) = held.into {
        through[last] = through[last] - unit(w) * held.straight[1];
    }
    let ways = ways_at(&through, held.out, held.into);
    let mut line = vec![ends[0]];
    for i in 0..last {
        let of = [ways[i], ways[i + 1]];
        let at = |k: i32| {
            let u = f64::from(k) / 24.0;
            hermite(through[i], through[i + 1], of, 1.0, Vec3::ZERO, u)
        };
        line.extend((i32::from(i > 0)..=24).map(at));
    }
    line.push(ends[1]);
    line.dedup_by(|a, b| (*a - *b).length() < 1e-9);
    line
}

/// The ways of a smooth line through the points at each of them.
fn ways_at(through: &[Vec3], out: Option<Vec3>, into: Option<Vec3>) -> Vec<Vec3> {
    let n = through.len();
    (0..n)
        .map(|i| match (i, out, into) {
            (0, Some(w), _) => unit(w),
            (i, _, Some(w)) if i == n - 1 => unit(w),
            (0, ..) => unit(through[1] - through[0]),
            (i, ..) if i == n - 1 => unit(through[i] - through[i - 1]),
            _ => unit(unit(through[i + 1] - through[i]) + unit(through[i] - through[i - 1])),
        })
        .collect()
}

/// A line between two points as long as is asked, by `n` equal links: where the search begins.
/// What it is longer than a smooth line goes to the side given, else to that both ends look to,
/// else down.
fn guess([a, b]: [Vec3; 2], ways: [Vec3; 2], to: Option<Vec3>, long: f64, n: usize) -> Vec<Vec3> {
    let chord = b - a;
    let line = |m: f64, bulge: Vec3| -> Vec<Vec3> {
        let k = 8 * n;
        (0..=k)
            .map(|i| hermite(a, b, ways, m, bulge, i as f64 / k as f64))
            .collect()
    };
    let length = |l: &[Vec3]| l.windows(2).map(|w| (w[1] - w[0]).length()).sum::<f64>();
    let bisect = |f: &dyn Fn(f64) -> Vec<Vec3>, mut hi: f64| {
        let mut lo = 0.0;
        for _ in 0..40 {
            if length(&f(hi)) >= long {
                break;
            }
            (lo, hi) = (hi, 2.0 * hi);
        }
        for _ in 0..40 {
            let mid = 0.5 * (lo + hi);
            match length(&f(mid)) < long {
                true => lo = mid,
                false => hi = mid,
            }
        }
        f(hi)
    };
    let free = length(&line(1.0, Vec3::ZERO));
    let dense = if free >= long {
        bisect(&|m| line(m, Vec3::ZERO), 1.0)
    } else {
        let along = unit(chord);
        let across = |v: Vec3| v - along * v.dot(along);
        let sides = [
            to.unwrap_or(Vec3::ZERO),
            ways[0] - ways[1],
            Vec3::new(0.0, 0.0, -1.0),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
        ];
        let mut sides = sides.into_iter().map(across);
        let side = sides.find(|v| v.length() > 1e-3);
        let side = side.unwrap_or(Vec3::new(1.0, 0.0, 0.0));
        let side = unit(side);
        bisect(
            &|k| line(1.0, side * k),
            0.1 * chord.length().max(1e-3 * long),
        )
    };
    // evenly along it
    let total = length(&dense);
    let mut out = vec![a];
    let (mut at, mut i) = (0.0, 0);
    for k in 1..n {
        let want = total * k as f64 / n as f64;
        while i + 2 < dense.len() && at + (dense[i + 1] - dense[i]).length() < want {
            at += (dense[i + 1] - dense[i]).length();
            i += 1;
        }
        let d = dense[i + 1] - dense[i];
        out.push(dense[i] + d * ((want - at) / d.length().max(1e-300)).min(1.0));
    }
    out.push(b);
    out
}

/// The shape a rod `length` long takes, by links no longer than `fine`.
pub fn rest(held: &Held, length: f64, weight: Option<Weight>, fine: f64) -> Result<Rod, RodError> {
    rest_shared(held, length, None, weight, fine)
}

/// The same with what it is longer than the chords from point to point shared out to the
/// stretches as `share` has it.
pub fn rest_shared(
    held: &Held,
    length: f64,
    share: Option<&[f64]>,
    weight: Option<Weight>,
    fine: f64,
) -> Result<Rod, RodError> {
    let several = weight.is_some() || held.through.len() > 2;
    settle(held, length, share, weight, fine, several)
}

/// A rod may come to rest in several shapes, over its points or below them, to one side of a
/// clip and the other: with `several` they are looked for, and it takes the one that lies
/// lowest in energy.
fn settle(
    held: &Held,
    length: f64,
    share: Option<&[f64]>,
    weight: Option<Weight>,
    fine: f64,
    several: bool,
) -> Result<Rod, RodError> {
    let finite = |v: &Vec3| (v.x + v.y + v.z).is_finite();
    let pts = &held.through;
    let straight = held.straight;
    let known = pts.len() >= 2
        && pts.iter().chain(&held.out).chain(&held.into).all(finite)
        && length.is_finite()
        && fine > 0.0
        && straight.iter().all(|s| s.is_finite() && *s >= 0.0);
    if !known || pts.windows(2).any(|w| (w[1] - w[0]).length() < 1e-6) {
        return Err(RodError::Points);
    }
    // the places it is held at, its straight ends apart
    let mut through = pts.clone();
    let last = through.len() - 1;
    let mut ends = [0.0; 2];
    if let Some(w) = held.out {
        ends[0] = straight[0];
        through[0] += unit(w) * ends[0];
    }
    if let Some(w) = held.into {
        ends[1] = straight[1];
        through[last] = through[last] - unit(w) * ends[1];
    }
    if through.windows(2).any(|w| (w[1] - w[0]).length() < 1e-6) {
        return Err(RodError::Points);
    }
    let ways = ways_at(&through, held.out, held.into);
    let chords: Vec<f64> = through.windows(2).map(|w| (w[1] - w[0]).length()).collect();
    let free = length - ends[0] - ends[1];
    let least: f64 = chords.iter().sum();
    if free < least * (1.0 + 1e-6) {
        return Err(RodError::TooShort);
    }
    // what there is more than the chords goes to the stretches as a smooth line would have it
    let smooth: Vec<f64> = (0..chords.len())
        .map(|i| {
            let at = |u: f64| {
                let w = [ways[i], ways[i + 1]];
                hermite(through[i], through[i + 1], w, 1.0, Vec3::ZERO, u)
            };
            let l = |k: i32| (at(f64::from(k + 1) / 64.0) - at(f64::from(k) / 64.0)).length();
            (0..64).map(l).sum()
        })
        .collect();
    let more: Vec<f64> = (smooth.iter().zip(&chords))
        .map(|(s, c)| (s - c).max(1e-3 * c))
        .collect();
    let more = match share.filter(|s| s.len() == more.len() && s.iter().sum::<f64>() > 0.0) {
        Some(s) => s.to_vec(),
        None => more,
    };
    let all: f64 = more.iter().sum();
    let long = |i: usize| chords[i] + more[i] / all * (free - least);
    let down = weight.map_or(Vec3::new(0.0, 0.0, -1.0), |w| w.down);

    let (mut x, mut spans, mut at) = (Vec::new(), Vec::<Span>::new(), Vec::new());
    let mut held_nodes: Vec<bool> = Vec::new();
    let links = |l: f64, least: usize| ((l / fine).ceil() as usize).clamp(least, 600);
    let line = |a: Vec3, b: Vec3, x: &mut Vec<Vec3>, spans: &mut Vec<Span>| {
        let l = (b - a).length();
        let n = links(l, 2);
        (0..n).for_each(|k| x.push(a + (b - a) * (k as f64 / n as f64)));
        spans.push(Span {
            links: n,
            h: l / n as f64,
        });
    };
    at.push(0);
    if ends[0] > 1e-9 {
        line(pts[0], through[0], &mut x, &mut spans);
    }
    held_nodes.resize(x.len(), true);
    // (all of it hanging; then one stretch up, the next one down, and the other way round)
    let many = match (several, chords.len()) {
        (false, _) => 0,
        (true, 1) => 1,
        _ => 3,
    };
    let mut others: Vec<Vec<(usize, Vec<Vec3>)>> = vec![Vec::new(); many];
    for i in 0..chords.len() {
        let n = links(long(i), 12);
        if i > 0 {
            at.push(x.len());
        }
        let guess = |to: Option<Vec3>| {
            let of = [through[i], through[i + 1]];
            guess(of, [ways[i], ways[i + 1]], to, long(i), n)
        };
        for (k, other) in others.iter_mut().enumerate() {
            let up = k > 0 && (i + k) % 2 == 0;
            let side = down * if up { -1.0 } else { 1.0 };
            other.push((x.len(), guess(Some(side))));
        }
        x.extend(&guess(None)[..n]);
        held_nodes.push(true);
        held_nodes.resize(x.len(), false);
        spans.push(Span {
            links: n,
            h: long(i) / n as f64,
        });
    }
    if ends[1] > 1e-9 {
        line(through[last], pts[last], &mut x, &mut spans);
    }
    held_nodes.resize(x.len(), true);
    x.push(pts[last]);
    held_nodes.push(true);
    at.push(x.len() - 1);
    let h: Vec<f64> = (spans.iter())
        .flat_map(|s| std::iter::repeat_n(s.h, s.links))
        .collect();
    // (where a held stretch ends or the rod leaves its end, the first free link turns away from
    // the way given)
    let n = x.len() - 1;
    let mut clamps = Vec::new();
    if let Some(w) = held.out {
        let first = held_nodes.iter().take_while(|h| **h).count();
        clamps.push((first - 1, first, unit(w)));
    }
    if let Some(w) = held.into {
        let first = held_nodes.iter().rev().take_while(|h| **h).count();
        clamps.push((n + 1 - first, n - first, unit(w)));
    }
    let chain = Chain {
        h,
        held: held_nodes,
        clamps,
        weight: weight.map_or(Vec3::ZERO, |w| unit(w.down) * w.per_stiffness),
    };
    let mut starts = vec![x];
    for other in &others {
        let mut x = starts[0].clone();
        for (from, l) in other {
            x[*from..from + l.len()].copy_from_slice(l);
        }
        starts.push(x);
    }
    let all: Vec<Option<(f64, Vec<Vec3>)>> = (starts.into_par_iter())
        .map(|mut x| {
            chain.settle(&mut x).ok()?;
            Some((chain.energy(&x), x))
        })
        .collect();
    let mut best: Option<(f64, Vec<Vec3>)> = None;
    for (e, x) in all.into_iter().flatten() {
        if best.as_ref().is_none_or(|b| e < b.0 - 1e-6 * b.0.abs()) {
            best = Some((e, x));
        }
    }
    let (_, x) = best.ok_or(RodError::NoRest)?;
    let ways = [unit(x[1] - x[0]), unit(x[n] - x[n - 1])];
    Ok(Rod {
        points: x,
        ways: [
            held.out.map_or(ways[0], unit),
            held.into.map_or(ways[1], unit),
        ],
        held: chain.clamps.iter().map(|c| [c.0, c.1]).collect(),
        at,
        length,
        smooth: ends[0] + ends[1] + smooth.iter().sum::<f64>(),
        share: more,
        least: least + ends[0] + ends[1],
    })
}

/// A chain of links, `h` long, some of its places held.
struct Chain {
    h: Vec<f64>,
    held: Vec<bool>,
    /// A held place, the free one beside it, and the way the rod goes at the held one.
    clamps: Vec<(usize, usize, Vec3)>,
    /// The weight of a unit of length for a unit of stiffness, downwards.
    weight: Vec3,
}

impl Chain {
    /// Where it bends: places with their shares in the difference of two ways, what the ways
    /// given bring to it, and one over the length the bend takes up.
    fn bends(&self) -> impl Iterator<Item = ([(usize, f64); 3], Vec3, f64)> + '_ {
        let inner = (1..self.held.len() - 1).filter_map(|i| {
            // (a clamp has its own)
            let still = self.held[i - 1] && self.held[i] || self.held[i] && self.held[i + 1];
            let (a, b) = (1.0 / self.h[i - 1], 1.0 / self.h[i]);
            let w = 2.0 / (self.h[i - 1] + self.h[i]);
            (!still).then_some(([(i - 1, a), (i, -a - b), (i + 1, b)], Vec3::ZERO, w))
        });
        let clamps = self.clamps.iter().map(|&(at, next, way)| {
            let h = self.h[at.min(next)];
            let sign = if next > at { 1.0 } else { -1.0 };
            let c = [(at, -sign / h), (next, sign / h), (at, 0.0)];
            (c, way * -1.0, 2.0 / h)
        });
        inner.chain(clamps)
    }

    fn energy(&self, x: &[Vec3]) -> f64 {
        let bent: f64 = (self.bends())
            .map(|(c, way, w)| {
                let d = c.iter().fold(way, |d, c| d + x[c.0] * c.1);
                0.5 * w * d.dot(d)
            })
            .sum();
        let hung: f64 = (self.h.iter().enumerate())
            .map(|(i, h)| -0.5 * h * self.weight.dot(x[i] + x[i + 1]))
            .sum();
        bent + hung
    }

    /// By how much each link is too long.
    fn over(&self, x: &[Vec3]) -> Vec<f64> {
        (self.h.iter().enumerate())
            .map(|(i, h)| {
                let d = x[i + 1] - x[i];
                (d.dot(d) - h * h) / (2.0 * h)
            })
            .collect()
    }

    /// A step towards rest and the pulls in the links at its end. Of links that are pressed
    /// together the part `press` of what makes the energy bend the wrong way is taken.
    fn step(&self, x: &[Vec3], pull: &[f64], press: f64) -> Option<(Vec<Vec3>, Vec<f64>)> {
        let n = x.len();
        let mut m = Band::new(4 * n, 11);
        let mut b = vec![0.0; 4 * n];
        let parts = |v: Vec3| [v.x, v.y, v.z];
        let free = |i: usize| !self.held[i];
        for (c, way, w) in self.bends() {
            let d = c.iter().fold(way, |d, c| d + x[c.0] * c.1);
            for (r, cp) in c.into_iter().filter(|c| free(c.0)) {
                for (k, v) in parts(d).into_iter().enumerate() {
                    b[4 * r + k] -= w * cp * v;
                }
                for (s, cq) in c.into_iter().filter(|c| free(c.0)) {
                    (0..3).for_each(|k| *m.at(4 * r + k, 4 * s + k) += w * cp * cq);
                }
            }
        }
        for (i, h) in self.h.iter().enumerate() {
            let (p, q) = (i, i + 1);
            for r in [p, q].into_iter().filter(|r| free(*r)) {
                for (k, v) in parts(self.weight).into_iter().enumerate() {
                    b[4 * r + k] += 0.5 * h * v;
                }
            }
            // the link's pull stands at its later place
            let row = 4 * q + 3;
            let d = (x[q] - x[p]) * (1.0 / h);
            let both_held = !free(p) && !free(q);
            if both_held {
                *m.at(row, row) = 1.0;
                continue;
            }
            b[row] = -(d.dot(d) - 1.0) * h * 0.5;
            let t = if pull[i] < 0.0 {
                press * pull[i]
            } else {
                pull[i]
            } / h;
            for (k, v) in parts(d).into_iter().enumerate() {
                for (r, sign) in [(p, -1.0), (q, 1.0)] {
                    if free(r) {
                        *m.at(row, 4 * r + k) += sign * v;
                        *m.at(4 * r + k, row) += sign * v;
                        *m.at(4 * r + k, 4 * r + k) += t;
                    }
                }
                if free(p) && free(q) {
                    *m.at(4 * p + k, 4 * q + k) -= t;
                    *m.at(4 * q + k, 4 * p + k) -= t;
                }
            }
        }
        *m.at(3, 3) = 1.0;
        for i in (0..n).filter(|i| !free(*i)) {
            (0..3).for_each(|k| *m.at(4 * i + k, 4 * i + k) = 1.0);
        }
        let s = m.solve(b)?;
        let by = (0..n).map(|i| Vec3::new(s[4 * i], s[4 * i + 1], s[4 * i + 2]));
        Some((by.collect(), (1..n).map(|i| s[4 * i + 3]).collect()))
    }

    /// The size of what still pulls at the free places, for the links' pulls given.
    fn unrest(&self, x: &[Vec3], pull: &[f64]) -> f64 {
        let mut f = vec![Vec3::ZERO; x.len()];
        for (c, way, w) in self.bends() {
            let d = c.iter().fold(way, |d, c| d + x[c.0] * c.1) * w;
            c.iter().for_each(|c| f[c.0] += d * c.1);
        }
        for (i, h) in self.h.iter().enumerate() {
            let d = (x[i + 1] - x[i]) * (pull[i] / h);
            f[i] = f[i] - d - self.weight * (0.5 * h);
            f[i + 1] = f[i + 1] + d - self.weight * (0.5 * h);
        }
        let free = f.iter().zip(&self.held).filter(|f| !f.1);
        free.map(|f| f.0.length()).fold(0.0, f64::max)
    }

    /// The places moved as little as it takes for every link to have its length.
    fn taut(&self, mut x: Vec<Vec3>) -> Option<Vec<Vec3>> {
        let size: f64 = self.h.iter().sum();
        let links = self.h.len();
        let free = |i: usize| f64::from(u8::from(!self.held[i]));
        for _ in 0..30 {
            let over = self.over(&x);
            let worst = over.iter().fold(0.0f64, |m, c| m.max(c.abs()));
            if worst < 1e-12 * size {
                return Some(x);
            }
            if !worst.is_finite() || worst > size {
                return None;
            }
            let d: Vec<Vec3> = (0..links)
                .map(|i| (x[i + 1] - x[i]) * (1.0 / self.h[i]))
                .collect();
            // (three in a row: a link and its neighbours)
            let mut a: Vec<[f64; 3]> = (0..links)
                .map(|i| {
                    let own = d[i].dot(d[i]) * (free(i) + free(i + 1));
                    let before = if i > 0 {
                        -d[i].dot(d[i - 1]) * free(i)
                    } else {
                        0.0
                    };
                    let after = match i + 1 < links {
                        true => -d[i].dot(d[i + 1]) * free(i + 1),
                        false => 0.0,
                    };
                    // (a link held at both its places has its length)
                    [before, if own > 0.0 { own } else { 1.0 }, after]
                })
                .collect();
            let mut b = over;
            for i in 1..links {
                if a[i - 1][1].abs() < 1e-12 {
                    return None;
                }
                let f = a[i][0] / a[i - 1][1];
                a[i][1] -= f * a[i - 1][2];
                b[i] -= f * b[i - 1];
            }
            for i in (0..links).rev() {
                let after = if i + 1 < links {
                    a[i][2] * b[i + 1]
                } else {
                    0.0
                };
                b[i] = (b[i] - after) / a[i][1];
            }
            for i in 0..links {
                x[i] += d[i] * (b[i] * free(i));
                x[i + 1] = x[i + 1] - d[i] * (b[i] * free(i + 1));
            }
        }
        None
    }

    /// Brings the chain to rest: every step goes down in energy, the links as long as they are.
    fn settle(&self, x: &mut Vec<Vec3>) -> Result<(), RodError> {
        let size: f64 = self.h.iter().sum();
        *x = self.taut(std::mem::take(x)).ok_or(RodError::NoRest)?;
        let mut pull = vec![0.0; self.h.len()];
        let mut now = self.energy(x);
        for _ in 0..200 {
            nurbix_nurbs::work::checkpoint();
            let mut best: Option<(f64, Vec<Vec3>, Vec<f64>)> = None;
            let mut still = false;
            // (the whole curving first, which is quick near rest; else only what is sure to lead
            // down)
            for press in [1.0, 0.6, 0.0] {
                let Some((by, next)) = self.step(x, &pull, press) else {
                    continue;
                };
                let far = by.iter().map(|d| d.length()).fold(0.0, f64::max);
                if !far.is_finite() {
                    continue;
                }
                if far < 1e-8 * size {
                    still = true;
                    break;
                }
                let mut t = (0.25 * size / far).min(1.0);
                for _ in 0..14 {
                    let y = x.iter().zip(&by).map(|(p, d)| *p + *d * t).collect();
                    let then = self.taut(y).map(|y| (self.energy(&y), y));
                    if let Some((e, y)) = then.filter(|(e, _)| *e < now - 1e-13 * now.abs()) {
                        if best.as_ref().is_none_or(|b| e < b.0) {
                            best = Some((e, y, next.clone()));
                        }
                        break;
                    }
                    t *= 0.4;
                }
                if best.is_some() && t > 0.3 {
                    break;
                }
            }
            match best {
                _ if still => return Ok(()),
                Some((e, y, next)) => (now, *x, pull) = (e, y, next),
                // nothing leads down: it lies as it lies, to rounding
                None => {
                    let (_, next) = self.step(x, &pull, 0.0).ok_or(RodError::NoRest)?;
                    let force = now.abs().max(1.0 / size) / size;
                    return match self.unrest(x, &next) < 1e-3 * force.max(self.weight.length()) {
                        true => Ok(()),
                        false => Err(RodError::NoRest),
                    };
                }
            }
        }
        Err(RodError::NoRest)
    }
}

impl Rod {
    /// Its tightest bend: the radius, and where; infinite where it is straight.
    pub fn tightest(&self) -> (f64, Vec3) {
        let (r, at) = self.tight();
        (r, self.points[at])
    }

    /// The tightest bend between the places `span` along it.
    pub fn tightest_in(&self, span: [f64; 2]) -> (f64, Vec3) {
        let (r, at) = self.tight_in(span);
        (r, self.points[at])
    }

    /// The same by the number of the point.
    fn tight(&self) -> (f64, usize) {
        self.tight_in([0.0, self.length])
    }

    fn tight_in(&self, span: [f64; 2]) -> (f64, usize) {
        let p = &self.points;
        let mut best = (f64::INFINITY, 0);
        let mut s = vec![0.0];
        for w in p.windows(2) {
            s.push(s[s.len() - 1] + (w[1] - w[0]).length());
        }
        let within = |i: usize| span[0] - 1e-6 <= s[i] && s[i] <= span[1] + 1e-6;
        for i in (1..p.len() - 1).filter(|i| within(*i)) {
            let (a, b) = (p[i] - p[i - 1], p[i + 1] - p[i]);
            let turn = a.cross(b).length().atan2(a.dot(b));
            let r = 0.25 * (a.length() + b.length()) / (0.5 * turn).tan().max(1e-12);
            // (beside a clamp there is half a link to bend in)
            let clamped = self.held.iter().any(|c| c[0] == i);
            if r < best.0 && !clamped {
                best = (r, i);
            }
        }
        for c in self.held.iter().filter(|c| within(c[0])) {
            let way = match c[1] > c[0] {
                true => self.ways[0],
                false => self.ways[1] * -1.0,
            };
            let d = p[c[1]] - p[c[0]];
            let turn = way.cross(d).length().atan2(way.dot(d));
            let r = 0.25 * d.length() / (0.5 * turn).tan().max(1e-12);
            if r < best.0 {
                best = (r, c[0]);
            }
        }
        best
    }

    /// The place nearest to `p`: how far along it, and where.
    pub fn nearest(&self, p: Vec3) -> (f64, Vec3) {
        nearest_on(&self.points, p)
    }

    /// The way it goes at the place `s` along it, smooth from link to link.
    pub fn way(&self, s: f64) -> Vec3 {
        let p = &self.points;
        let n = p.len() - 1;
        let mid = |i: usize| unit(p[i + 1] - p[i]);
        // the ways of its links stand at their middles, those given at its ends
        let mut before = (0.0, self.ways[0]);
        let mut at = 0.0;
        for i in 0..n {
            let l = (p[i + 1] - p[i]).length();
            let here = (at + 0.5 * l, mid(i));
            if s <= here.0 {
                let t = ((s - before.0) / (here.0 - before.0).max(1e-300)).clamp(0.0, 1.0);
                return unit(before.1 * (1.0 - t) + here.1 * t);
            }
            (before, at) = (here, at + l);
        }
        let t = ((s - before.0) / (at - before.0).max(1e-300)).clamp(0.0, 1.0);
        unit(before.1 * (1.0 - t) + self.ways[1] * t)
    }

    /// The place `s` along it from its beginning, and the way there.
    pub fn along(&self, s: f64) -> (Vec3, Vec3) {
        let mut left = s.max(0.0);
        let p = &self.points;
        for w in p.windows(2) {
            let d = w[1] - w[0];
            let l = d.length();
            if left <= l {
                return (w[0] + d * (left / l), unit(d));
            }
            left -= l;
        }
        let n = p.len() - 1;
        (p[n], self.ways[1])
    }
}

/// The shortest rod whose bends are nowhere tighter than `radius`: with it whether there is one,
/// for of some ways of holding it none is.
pub fn shortest(held: &Held, radius: f64, weight: Option<Weight>) -> Result<(Rod, bool), RodError> {
    if let Some(r) = weight.and_then(|w| weighed(held, radius, w)) {
        return Ok((r, true));
    }
    if held.through.len() < 3 {
        return lengthened(held, radius, weight);
    }
    // (each stretch as much longer as it must be, or all of them alike)
    let (each, alike) = rayon::join(
        || stretch_by_stretch(held, radius, weight),
        || lengthened(held, radius, weight),
    );
    match (each, alike) {
        (Some(r), Ok((a, good))) => Ok(match good && a.length <= r.length {
            true => (a, good),
            false => (r, true),
        }),
        (Some(r), Err(_)) => Ok((r, true)),
        (None, alike) => alike,
    }
}

/// The shortest rod that weighs something, looked for near the one that weighs nothing.
fn weighed(held: &Held, radius: f64, weight: Weight) -> Option<Rod> {
    let (light, good) = shortest(held, radius, None).ok()?;
    let more = light.length - light.least;
    let at = |k: f64| {
        let l = light.least + k * more;
        let fine = (0.125 * radius).max(l / 400.0);
        rest_shared(held, l, Some(&light.share), Some(weight), fine).ok()
    };
    let steps = [0.8, 0.9, 1.0, 1.02, 1.06, 1.15, 1.3, 1.5];
    let mut all = steps.into_iter().filter(|_| good).filter_map(at);
    all.find(|r| r.tightest().0 >= radius)
}

/// How long a rod is at the least.
fn least_of(held: &Held) -> f64 {
    // (its straight ends lead it nearer to the next place, or away from there)
    let mut through = held.through.clone();
    let mut straight = 0.0;
    if let (Some(w), Some(p)) = (held.out, through.first_mut()) {
        *p += unit(w) * held.straight[0];
        straight += held.straight[0];
    }
    if let (Some(w), Some(p)) = (held.into, through.last_mut()) {
        *p = *p - unit(w) * held.straight[1];
        straight += held.straight[1];
    }
    let gaps = through.windows(2).map(|w| (w[1] - w[0]).length());
    straight + gaps.sum::<f64>()
}

/// The shortest rod for a radius, the stretch with the tightest bend made longer until there is
/// none too tight.
fn stretch_by_stretch(held: &Held, radius: f64, weight: Option<Weight>) -> Option<Rod> {
    let (rough, most) = (0.25 * radius, 40.0 * radius + 2.0 * least_of(held));
    // (the chords between its straight ends are not those of the points: what a rod is longer
    // than them tells how long they are)
    let first = 1.05 * least_of(held) + 0.1 * radius;
    let begin = settle(held, first, None, weight, rough, false).ok()?;
    let least = begin.least;
    let try_it = |share: &[f64], fine: f64| {
        let l = least + share.iter().sum::<f64>();
        let fine = fine.max(l / 400.0);
        settle(held, l, Some(share), weight, fine, weight.is_some()).ok()
    };
    let good = |r: &Rod| r.tightest().0 >= radius;
    let all: f64 = begin.share.iter().sum();
    let mut share: Vec<f64> = (begin.share.iter())
        .map(|s| 0.01 * least.min(20.0 * radius) * s / all)
        .collect();
    let mut before = 0.0;
    loop {
        let found = try_it(&share, rough);
        if found.as_ref().is_some_and(good) {
            break;
        }
        if share.iter().sum::<f64>() > most {
            return None;
        }
        let (tight, place) = found.as_ref().map_or((0.0, 0), Rod::tight);
        let on = |i: usize| {
            found.as_ref().is_none_or(|r| {
                // (at a point between two stretches both of them bend)
                r.at[i] <= place + 2 && place <= r.at[i + 1] + 2
            })
        };
        // where that made its bend tighter still the others have a share in it
        let worse = tight <= before;
        for (i, s) in share.iter_mut().enumerate() {
            if on(i) {
                *s = 1.35 * *s + 0.01 * radius;
            } else if worse {
                *s = 1.15 * *s + 0.005 * radius;
            }
        }
        before = tight;
    }
    // then each of them as short as it goes, by less and less
    for by in [0.3, 0.15, 0.075, 0.04] {
        for i in 0..share.len() {
            let mut less = share.clone();
            less[i] *= 1.0 - by;
            if try_it(&less, rough).as_ref().is_some_and(good) {
                share = less;
            }
        }
    }
    for _ in 0..12 {
        let r = try_it(&share, 0.5 * rough);
        if r.as_ref().is_some_and(good) {
            return r;
        }
        (share.iter_mut()).for_each(|s| *s = 1.03 * *s + 1e-3 * radius);
    }
    None
}

/// The shortest rod for a radius, all its stretches made longer alike.
fn lengthened(held: &Held, radius: f64, weight: Option<Weight>) -> Result<(Rod, bool), RodError> {
    let least = least_of(held);
    let try_it = |l: f64, fine: f64| {
        let fine = fine.max(l / 400.0);
        settle(held, l, None, weight, fine, weight.is_some()).ok()
    };
    let good = |r: &Rod| r.tightest().0 >= radius;
    // by long links first, then by short ones from there on
    let rough = 0.25 * radius;
    let (mut lo, mut best): (f64, Option<Rod>) = (least, None);
    let mut more = 0.002 * least.min(20.0 * radius);
    let mut hi = None;
    while more < 40.0 * radius + 2.0 * least {
        let l = least + more;
        if let Some(r) = try_it(l, rough) {
            if good(&r) {
                hi = Some(l);
                break;
            }
            let wider = best.as_ref().map(|b| r.tightest().0 > b.tightest().0);
            if wider != Some(false) {
                best = Some(r);
            }
        }
        lo = l;
        more *= 1.5;
    }
    let Some(mut hi) = hi else {
        let l = best.ok_or(RodError::NoRest)?.length;
        let r = try_it(l, 0.5 * rough).ok_or(RodError::NoRest)?;
        return Ok((r, false));
    };
    let (from, mut step) = (lo, hi - lo);
    while step > 4e-4 * hi {
        step *= 0.5;
        match try_it(hi - step, rough).is_some_and(|r| good(&r)) {
            true => hi -= step,
            false => lo = hi - step,
        }
    }
    // (the two differ by little, and mostly not by a tenth of what there is beyond the least)
    let mut by = 4e-4 * hi;
    let mut last = None;
    for _ in 0..14 {
        let r = try_it(hi, 0.5 * rough);
        if r.as_ref().is_some_and(good) {
            last = r;
            break;
        }
        (lo, hi) = (hi, hi + by);
        by *= 1.7;
    }
    let mut rod = last.ok_or(RodError::NoRest)?;
    for _ in 0..3 {
        let mid = 0.5 * (lo.max(from) + hi);
        match try_it(mid, 0.5 * rough).filter(good) {
            Some(r) => (hi, rod) = (mid, r),
            None => lo = mid,
        }
    }
    Ok((rod, true))
}

/// The share of weight and stiffness (1/mm³) of a hose of which a piece `length` long, held
/// level at one end, droops by `droop` at the other.
pub fn per_stiffness(length: f64, droop: f64) -> f64 {
    // of a rod for which the share is one, from its free end, `end` below level there, to where
    // it is level: how long it is, and how deep its end lies
    let from = |end: f64| {
        let (mut turn, mut bend, mut s, mut deep) = (end, 0.0f64, 0.0f64, 0.0f64);
        let ds = 1e-3 * end.max(1e-9).powf(1.0 / 3.0);
        while turn > 0.0 && s < 50.0 {
            let (t1, b1) = (turn - 0.5 * ds * bend, bend + 0.5 * ds * s * turn.cos());
            deep += ds * t1.sin();
            turn -= ds * b1;
            bend += ds * (s + 0.5 * ds) * t1.cos();
            s += ds;
        }
        (s, deep)
    };
    let want = (droop / length).clamp(0.0, 0.95);
    if want < 1e-9 {
        return 0.0;
    }
    let (mut lo, mut hi) = (0.0, std::f64::consts::FRAC_PI_2 * (1.0 - 1e-9));
    for _ in 0..50 {
        let mid = 0.5 * (lo + hi);
        let (l, d) = from(mid);
        match d / l < want {
            true => lo = mid,
            false => hi = mid,
        }
    }
    (from(0.5 * (lo + hi)).0 / length).powi(3)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::PI;

    fn v(x: f64, y: f64, z: f64) -> Vec3 {
        Vec3::new(x, y, z)
    }

    fn held(through: Vec<Vec3>, out: Vec3, into: Vec3) -> Held {
        Held {
            through,
            out: Some(out),
            into: Some(into),
            straight: [0.0; 2],
        }
    }

    #[test]
    fn a_straight_one_is_no_longer_than_its_way() {
        let mut h = held(
            vec![v(0.0, 0.0, 0.0), v(600.0, 0.0, 0.0)],
            v(1.0, 0.0, 0.0),
            v(1.0, 0.0, 0.0),
        );
        h.straight = [30.0; 2];
        let r = shortest(&h, 30.0, None).unwrap().0;
        assert!((600.0..602.0).contains(&r.length), "{}", r.length);
        h.through.insert(1, v(200.0, 0.0, 0.0));
        let r = shortest(&h, 30.0, None).unwrap().0;
        assert!((600.0..603.0).contains(&r.length), "{}", r.length);
    }

    #[test]
    fn places_ways_and_bends_of_a_stretch() {
        let h = held(
            vec![v(0.0, 0.0, 0.0), v(200.0, 0.0, 0.0)],
            v(0.0, 0.0, 1.0),
            v(0.0, 0.0, -1.0),
        );
        let r = rest(&h, 100.0 * PI, None, 4.0).unwrap();
        // the top of half a circle
        let (s, top) = r.nearest(v(100.0, 0.0, 300.0));
        assert!((s - 50.0 * PI).abs() < 1.5 && (top.z - 100.0).abs() < 0.5);
        assert!((r.way(s) - v(1.0, 0.0, 0.0)).length() < 2e-2);
        assert!((r.way(0.0) - v(0.0, 0.0, 1.0)).length() < 1e-9);
        assert!((r.way(r.length) - v(0.0, 0.0, -1.0)).length() < 1e-9);
        // a line with a bend only in its second half
        let h = Held {
            through: vec![v(0.0, 0.0, 0.0), v(300.0, 0.0, 0.0), v(400.0, 0.0, 120.0)],
            out: Some(v(1.0, 0.0, 0.0)),
            into: Some(v(0.0, 0.0, 1.0)),
            straight: [0.0; 2],
        };
        let r = shortest(&h, 30.0, None).unwrap().0;
        let (first, second) = (
            r.tightest_in([0.0, 200.0]).0,
            r.tightest_in([250.0, r.length]).0,
        );
        assert!(first > second && (second - r.tightest().0).abs() < 1e-9);
        // roughly the same way without thinking of it
        let rough = smooth(&h);
        let long: f64 = rough.windows(2).map(|w| (w[1] - w[0]).length()).sum();
        assert!((long - r.length).abs() < 0.1 * long, "{long} {}", r.length);
    }

    #[test]
    fn half_a_circle_between_two_ends_that_look_one_way() {
        let h = held(
            vec![v(0.0, 0.0, 0.0), v(200.0, 0.0, 0.0)],
            v(0.0, 0.0, 1.0),
            v(0.0, 0.0, -1.0),
        );
        let r = rest(&h, 100.0 * PI, None, 4.0).unwrap();
        for p in &r.points {
            let off = (*p - v(100.0, 0.0, 0.0)).length() - 100.0;
            assert!(off.abs() < 1.5 && p.y.abs() < 1e-9, "{p:?} {off}");
        }
        let (tight, _) = r.tightest();
        assert!((tight - 100.0).abs() < 3.0, "{tight}");
        // longer, its bends are as an elastica's: wider at the top than the ends are apart
        let long = rest(&h, 700.0, None, 4.0).unwrap();
        let wide = long.points.iter().map(|p| p.x).fold(0.0, f64::max);
        assert!(wide > 205.0, "{wide}");
        // the shortest for a radius
        let (s, good) = shortest(&h, 80.0, None).unwrap();
        assert!(
            good && s.tightest().0 >= 80.0 && s.length < 100.0 * PI,
            "{}",
            s.length
        );
        let (s, good) = shortest(&h, 130.0, None).unwrap();
        assert!(
            good && s.tightest().0 >= 130.0 && s.length > 400.0,
            "{}",
            s.length
        );
    }

    #[test]
    fn a_soft_one_hangs_as_a_chain_does() {
        let h = Held {
            through: vec![v(0.0, 0.0, 0.0), v(1000.0, 0.0, 0.0)],
            out: None,
            into: None,
            straight: [0.0; 2],
        };
        let down = Weight {
            per_stiffness: 1e-4,
            down: v(0.0, 0.0, -1.0),
        };
        let r = rest(&h, 1200.0, Some(down), 10.0).unwrap();
        // a catenary: 2 a sinh(500 / a) = 1200
        let (mut lo, mut hi) = (100.0, 5000.0);
        for _ in 0..80 {
            let a = 0.5 * (lo + hi);
            if 2.0 * a * f64::sinh(500.0 / a) > 1200.0 {
                lo = a
            } else {
                hi = a
            }
        }
        let sag = lo * (f64::cosh(500.0 / lo) - 1.0);
        let deep = r.points.iter().map(|p| -p.z).fold(0.0, f64::max);
        assert!((deep - sag).abs() < 0.01 * sag, "{deep} {sag}");
        let long: f64 = r.points.windows(2).map(|w| (w[1] - w[0]).length()).sum();
        assert!((long - 1200.0).abs() < 1e-5, "{long}");
    }

    #[test]
    fn led_through_points_with_straight_ends() {
        let mut h = held(
            vec![v(0.0, 0.0, 0.0), v(300.0, 200.0, 250.0), v(800.0, 0.0, 0.0)],
            v(0.0, 0.0, 1.0),
            v(0.0, 0.0, -1.0),
        );
        h.straight = [40.0, 25.0];
        let (r, good) = shortest(&h, 100.0, None).unwrap();
        assert!(good && r.at.len() == 3, "{}", r.tightest().0);
        for (k, p) in r.at.iter().zip(&h.through) {
            assert!((r.points[*k] - *p).length() < 1e-9);
        }
        assert!((r.along(40.0).0 - v(0.0, 0.0, 40.0)).length() < 1e-6);
        // level ends opposite one another and too much length: to the side, or down
        let level = held(
            vec![v(0.0, 0.0, 0.0), v(500.0, 0.0, 0.0)],
            v(1.0, 0.0, 0.0),
            v(1.0, 0.0, 0.0),
        );
        let r = rest(&level, 560.0, None, 8.0).unwrap();
        assert!(r.points.iter().map(|p| p.z.abs()).fold(0.0, f64::max) > 50.0);
        assert_eq!(
            rest(&level, 499.0, None, 8.0).unwrap_err(),
            RodError::TooShort
        );
    }

    #[test]
    fn the_droop_of_a_level_piece_gives_its_stiffness() {
        // small: w L⁴ / 8 B
        let small = per_stiffness(1000.0, 5.0);
        assert!((small / (8.0 * 5.0 / 1e12) - 1.0).abs() < 1e-2, "{small}");
        let deep = per_stiffness(1000.0, 600.0) * 1e9 / 4.8;
        assert!((1.3..1.6).contains(&deep), "{deep}");
    }

    #[test]
    fn many_ways_of_holding_it_come_to_rest() {
        let mut seed = 7u64;
        let mut rnd = || {
            seed = seed
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            ((seed >> 33) as f64 / (1u64 << 31) as f64) * 2.0 - 1.0
        };
        let mut bad = Vec::new();
        for i in 0..200 {
            let mut p = || v(rnd(), rnd(), rnd());
            let n = 2 + i % 3;
            let through: Vec<Vec3> = (0..n).map(|_| p() * 500.0).collect();
            let h = held(through, p(), p());
            let weight = (i % 2 == 1).then_some(Weight {
                per_stiffness: 1e-8 * f64::from(1 + i % 7),
                down: v(0.0, 0.0, -1.0),
            });
            let least: f64 = h.through.windows(2).map(|w| (w[1] - w[0]).length()).sum();
            let l = least * (1.02 + 0.5 * (i as f64 / 200.0));
            if let Err(e) = rest(&h, l, weight, 10.0) {
                bad.push((i, e));
            }
        }
        assert!(bad.is_empty(), "{} {bad:?}", bad.len());
    }

    #[test]
    fn of_several_shapes_the_one_lying_lowest() {
        // through a point between: over it on one side and under it on the other, for both
        // over it need a bend more
        let h = Held {
            through: vec![
                v(0.0, 0.0, 300.0),
                v(400.0, 0.0, 350.0),
                v(900.0, 0.0, 300.0),
            ],
            out: None,
            into: None,
            straight: [0.0; 2],
        };
        let r = rest(&h, 1100.0, None, 15.0).unwrap();
        let top = r.points.iter().map(|p| p.z).fold(0.0, f64::max);
        let low = r.points.iter().map(|p| p.z).fold(1e9, f64::min);
        assert!(top > 420.0 && low < 200.0, "{top} {low}");
    }

    #[test]
    fn a_stretch_is_as_long_as_it_must_be() {
        // up through a clip, then over and down with more to turn there
        let mut h = held(
            vec![
                v(60.0, 0.0, 100.0),
                v(330.0, 0.0, 560.0),
                v(600.0, 0.0, 310.0),
            ],
            v(0.0, 0.0, 1.0),
            v(0.0, 0.0, -1.0),
        );
        h.straight = [90.0; 2];
        let (each, good) = shortest(&h, 180.0, None).unwrap();
        let (alike, _) = lengthened(&h, 180.0, None).unwrap();
        assert!(good && each.tightest().0 >= 180.0);
        assert!(
            each.length < 0.7 * alike.length,
            "{} {}",
            each.length,
            alike.length
        );
        // the same length given, shared out as it was, is the same shape
        let l = each.length;
        let again = rest_shared(&h, l, Some(&each.share), None, 22.0).unwrap();
        assert!((again.tightest().0 - each.tightest().0).abs() < 5.0);
        // with some weight it is not much longer
        let down = Weight {
            per_stiffness: per_stiffness(1000.0, 120.0),
            down: v(0.0, 0.0, -1.0),
        };
        let (heavy, good) = shortest(&h, 180.0, Some(down)).unwrap();
        assert!(good && heavy.length < 1.3 * each.length, "{}", heavy.length);
    }
}
