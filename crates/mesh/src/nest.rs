//! Parts laid out on sheets by their true outlines: small ones beside and inside large ones, as
//! close as the cut allows, turned as the material lets them, on as little of the sheets as is
//! found in the time given.
//!
//! Parts are placed one after the other, each as far to the left as it goes. Where it might go is
//! asked of a grid of bits, all places of a row at once (the grid's rows are kept smeared by 1, 2,
//! 4, … cells, so that a run of any length is two look-ups); where it then stands is worked out
//! from the outlines themselves: pushed along a line, an edge comes nearer to another than the gap
//! over one interval, and the first place outside all of them is free. So parts that just fit do
//! fit. The orders in which they are placed grow out of each other, the best going on.

use rayon::prelude::*;
use std::time::{Duration, Instant};

type P = [f64; 2];

/// What is laid out.
#[derive(Clone, Debug, PartialEq)]
pub struct Item {
    /// Its closed outlines: the outside and the holes, in any order and direction.
    pub loops: Vec<Vec<P>>,
    pub count: usize,
    pub turns: Turns,
    /// It may lie on its other side.
    pub flips: bool,
}

/// How a part may be turned on the sheet.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Turns {
    /// As it is: the grain runs one way.
    None,
    /// End for end.
    Half,
    #[default]
    Quarters,
    /// Any way: those that lay a side of it straight are tried, and every 45° between.
    Any,
}

/// A size of sheet.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sheet {
    /// Along X and Y (mm).
    pub size: P,
    /// How many there are (0: as many as it takes).
    pub count: usize,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Rules {
    /// Between parts, and along the sheet's edges (mm).
    pub gap: f64,
    pub margin: f64,
    /// Small parts may lie in the holes of large ones.
    pub inside: bool,
    /// How long better layouts are looked for (s).
    pub seconds: f64,
}

/// A part on a sheet: a point `p` of it lies at `turn · (flip) p + at`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Placed {
    pub item: usize,
    /// Which of the layout's sheets.
    pub sheet: usize,
    pub at: P,
    /// Degrees.
    pub turn: f64,
    /// Mirrored in X before it is turned.
    pub flipped: bool,
}

impl Placed {
    pub fn point(&self, p: P) -> P {
        let (s, c) = self.turn.to_radians().sin_cos();
        // (quarter turns to the last digit)
        let whole = |v: f64| match (v - v.round()).abs() < 1e-12 {
            true => v.round(),
            false => v,
        };
        let (s, c) = (whole(s), whole(c));
        let x = if self.flipped { -p[0] } else { p[0] };
        [c * x - s * p[1] + self.at[0], s * x + c * p[1] + self.at[1]]
    }

    /// Where a point of the sheet lies on the part as it was given.
    pub fn back(&self, p: P) -> P {
        let (s, c) = self.turn.to_radians().sin_cos();
        let d = [p[0] - self.at[0], p[1] - self.at[1]];
        let x = c * d[0] + s * d[1];
        [if self.flipped { -x } else { x }, c * d[1] - s * d[0]]
    }

    pub fn loops(&self, item: &Item) -> Vec<Vec<P>> {
        let all = |l: &Vec<P>| l.iter().map(|p| self.point(*p)).collect();
        item.loops.iter().map(all).collect()
    }
}

/// A layout.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Nest {
    pub placed: Vec<Placed>,
    /// For each sheet used, which size it is.
    pub sheets: Vec<usize>,
    /// How many of each item found no place.
    pub left: Vec<usize>,
    /// How far along X each sheet is used (mm), and the share of that which the parts cover.
    pub long: Vec<f64>,
    pub full: Vec<f64>,
    /// How many layouts were tried.
    pub tried: usize,
}

fn area(l: &[P]) -> f64 {
    let n = l.len();
    let sum: f64 = (0..n)
        .map(|i| l[i][0] * l[(i + 1) % n][1] - l[(i + 1) % n][0] * l[i][1])
        .sum();
    0.5 * sum
}

/// What a part covers (mm²): inside of an odd number of its outlines.
pub fn covers(loops: &[Vec<P>]) -> f64 {
    let depth = |k: usize| {
        let p = loops[k][0];
        let others = loops.iter().enumerate().filter(|(j, _)| *j != k);
        others
            .filter(|(_, l)| odd(std::slice::from_ref(l), p))
            .count()
    };
    (0..loops.len())
        .filter(|k| !loops[*k].is_empty())
        .map(|k| match depth(k) % 2 {
            0 => area(&loops[k]).abs(),
            _ => -area(&loops[k]).abs(),
        })
        .sum()
}

/// Whether a point is inside of an odd number of loops.
fn odd(loops: &[Vec<P>], p: P) -> bool {
    let mut inside = false;
    for l in loops {
        for i in 0..l.len() {
            let (a, b) = (l[i], l[(i + 1) % l.len()]);
            if (a[1] <= p[1]) != (b[1] <= p[1]) {
                let x = a[0] + (p[1] - a[1]) * (b[0] - a[0]) / (b[1] - a[1]);
                inside ^= x > p[0];
            }
        }
    }
    inside
}

/// The outlines with fewer points, none of them farther from what it was than `most`, and how far
/// the farthest is.
fn plain(loops: &[Vec<P>], most: f64) -> (Vec<Vec<P>>, f64) {
    let mut off = 0.0f64;
    let mut one = |l: &Vec<P>| {
        let n = l.len();
        let far = |a: usize, b: usize| {
            let (p, q) = (l[a], l[b % n]);
            let d = [q[0] - p[0], q[1] - p[1]];
            let long = (d[0] * d[0] + d[1] * d[1]).max(1e-300);
            let to = move |v: P| {
                let t = ((v[0] - p[0]) * d[0] + (v[1] - p[1]) * d[1]) / long;
                let t = t.clamp(0.0, 1.0);
                (v[0] - p[0] - t * d[0]).hypot(v[1] - p[1] - t * d[1])
            };
            (a + 1..b)
                .map(|k| (k, to(l[k])))
                .max_by(|x, y| x.1.total_cmp(&y.1))
        };
        // from two points far apart, what is off the line between them stays
        let across = |k: usize| (l[k][0] - l[0][0]).hypot(l[k][1] - l[0][1]);
        let other = (1..n).max_by(|a, b| across(*a).total_cmp(&across(*b)));
        let Some(other) = other else { return l.clone() };
        let mut stay = vec![false; n];
        (stay[0], stay[other]) = (true, true);
        let mut todo = vec![(0, other), (other, n)];
        while let Some((a, b)) = todo.pop() {
            let Some((k, d)) = far(a, b) else { continue };
            if d > most {
                stay[k] = true;
                todo.extend([(a, k), (k, b)]);
            } else {
                off = off.max(d);
            }
        }
        let kept: Vec<P> = (0..n).filter(|k| stay[*k]).map(|k| l[k]).collect();
        match kept.len() {
            0..3 => l.clone(),
            _ => kept,
        }
    };
    let out = loops.iter().map(&mut one).collect();
    (out, off)
}

/// The outlines drawn in by [`SKIN`], so that what touches does not cross.
fn drawn_in(loops: &[Vec<P>]) -> Vec<Vec<P>> {
    let within = |k: usize| {
        let others = loops.iter().enumerate().filter(|(j, _)| *j != k);
        others
            .filter(|(_, l)| odd(std::slice::from_ref(l), loops[k][0]))
            .count()
    };
    let one = |(k, l): (usize, &Vec<P>)| {
        let mut l: Vec<P> = l.clone();
        l.dedup_by(|a, b| (a[0] - b[0]).hypot(a[1] - b[1]) < 4.0 * SKIN);
        let n = l.len();
        // (what is solid lies to the left of a way round against the clock, and of a hole's with it)
        let side = area(&l).signum() * if within(k) % 2 == 0 { 1.0 } else { -1.0 };
        let normal = |a: P, b: P| {
            let d = [b[0] - a[0], b[1] - a[1]];
            let s = side / d[0].hypot(d[1]).max(1e-12);
            [-d[1] * s, d[0] * s]
        };
        (0..n)
            .map(|i| {
                let (a, p, b) = (l[(i + n - 1) % n], l[i], l[(i + 1) % n]);
                let (u, v) = (normal(a, p), normal(p, b));
                let by = SKIN / (1.0 + u[0] * v[0] + u[1] * v[1]).max(0.1);
                [p[0] + by * (u[0] + v[0]), p[1] + by * (u[1] + v[1])]
            })
            .collect()
    };
    loops.iter().enumerate().map(one).collect()
}

fn bounds(loops: &[Vec<P>]) -> [P; 2] {
    let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
    for p in loops.iter().flatten() {
        for k in 0..2 {
            lo[k] = lo[k].min(p[k]);
            hi[k] = hi[k].max(p[k]);
        }
    }
    [lo, hi]
}

// --- outlines pushed past each other ----------------------------------------------------------

/// What two places differ by that are not the same (mm); what one has to be better by; how much nearer to each other, or over
/// the edge, things may be that just fit; how much the outlines are drawn in for that.
const HAIR: f64 = 1e-6;
const ALIKE: f64 = 0.01;
const SLACK: f64 = 1e-3;
const SKIN: f64 = 0.5 * SLACK;

/// Where the line at height `y` is within `r` of the segment `a b`.
fn near(a: P, b: P, r: f64, y: f64) -> Option<P> {
    let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
    let mut take = |x: f64| (lo, hi) = (lo.min(x), hi.max(x));
    for c in [a, b] {
        let h = r * r - (y - c[1]) * (y - c[1]);
        if h >= 0.0 {
            take(c[0] - h.sqrt());
            take(c[0] + h.sqrt());
        }
    }
    let d = [b[0] - a[0], b[1] - a[1]];
    let l = d[0].hypot(d[1]);
    if l > 1e-12 && d[1].abs() > 1e-12 {
        // the long sides of the strip round it
        for s in [-r / l, r / l] {
            let o = [a[0] - d[1] * s, a[1] + d[0] * s];
            let t = (y - o[1]) / d[1];
            if (0.0..=1.0).contains(&t) {
                take(o[0] + t * d[0]);
            }
        }
    }
    (lo <= hi).then_some([lo, hi])
}

/// A shape's edges, each with its lowest and highest `Y`, and which of them cross each of
/// `bands` of its height.
#[derive(Clone, Debug, Default)]
struct Edges {
    all: Vec<[P; 2]>,
    span: Vec<P>,
    band: f64,
    bands: Vec<Vec<u32>>,
}

impl Edges {
    /// Whether they go round a point.
    fn around(&self, p: P) -> bool {
        let band = ((p[1] / self.band).max(0.0) as usize).min(self.bands.len() - 1);
        let right = |k: &&u32| {
            let [a, b] = self.all[**k as usize];
            (a[1] <= p[1]) != (b[1] <= p[1])
                && a[0] + (p[1] - a[1]) * (b[0] - a[0]) / (b[1] - a[1]) > p[0]
        };
        self.bands[band].iter().filter(right).count() % 2 == 1
    }

    /// Of a shape whose lowest point is at 0.
    fn of(loops: &[Vec<P>], high: f64) -> Edges {
        let all: Vec<[P; 2]> = loops
            .iter()
            .flat_map(|l| (0..l.len()).map(move |i| [l[i], l[(i + 1) % l.len()]]))
            .collect();
        let span: Vec<P> = all
            .iter()
            .map(|[a, b]| [a[1].min(b[1]), a[1].max(b[1])])
            .collect();
        let n = (all.len() / 4).clamp(1, 64);
        let band = (high / n as f64).max(1e-9);
        let mut bands = vec![Vec::new(); n];
        for (k, s) in span.iter().enumerate() {
            let at = |y: f64| ((y / band).max(0.0) as usize).min(n - 1);
            (at(s[0])..=at(s[1])).for_each(|b| bands[b].push(k as u32));
        }
        Edges {
            all,
            span,
            band,
            bands,
        }
    }
}

/// The places `t` along X, between those of `of`, at which `a`, its corner at height `y`, comes
/// nearer than `r` to `b`, whose corner is at `at`.
fn blocked(a: &Edges, y: f64, b: &Edges, at: P, r: f64, of: P, out: &mut Vec<P>) {
    let down = y - at[1];
    let of = of.map(|t| t - at[0]);
    for ([p, q], s) in a.all.iter().zip(&a.span) {
        let ends = [p[0].min(q[0]) - r + of[0], p[0].max(q[0]) + r + of[1]];
        // (seen from `b`)
        let (p, q) = ([p[0], p[1] + down], [q[0], q[1] + down]);
        let (lo, hi) = (s[0] + down - r, s[1] + down + r);
        let n = b.bands.len();
        if hi < 0.0 || lo > b.band * n as f64 {
            continue;
        }
        let band = |y: f64| ((y / b.band).max(0.0) as usize).min(n - 1);
        let first = band(lo);
        for k in first..=band(hi) {
            for &e in &b.bands[k] {
                let (e, sp) = (e as usize, b.span[e as usize]);
                // (an edge in several bands counts in the first of them that is looked at)
                if sp[1] < lo || sp[0] > hi || (k > first && band(sp[0]) < k) {
                    continue;
                }
                let [u, v] = b.all[e];
                if u[0].max(v[0]) < ends[0] || u[0].min(v[0]) > ends[1] {
                    continue;
                }
                // the two come near each other where an end of one comes near the other, and at
                // every place between
                let (mut from, mut to) = (f64::INFINITY, f64::NEG_INFINITY);
                for c in [p, q] {
                    if let Some(x) = near(u, v, r, c[1]) {
                        (from, to) = (from.min(x[0] - c[0]), to.max(x[1] - c[0]));
                    }
                }
                for c in [u, v] {
                    if let Some(x) = near(p, q, r, c[1]) {
                        (from, to) = (from.min(c[0] - x[1]), to.max(c[0] - x[0]));
                    }
                }
                if from <= to {
                    out.push([from + at[0], to + at[0]]);
                }
            }
        }
    }
}

/// The cells of a shape: for each row the runs `[from, length]`.
#[derive(Clone, Debug, PartialEq)]
struct Cells {
    wide: usize,
    rows: Vec<Vec<[u32; 2]>>,
}

/// The cells of side `cell`, the first with its corner at `origin`, that are near a shape: with
/// `r` above 0 those whose middle is no farther from it than that, below 0 those whose middle
/// lies so deep in it.
fn cells(edges: &Edges, r: f64, cell: f64, origin: P, [wide, high]: [usize; 2]) -> Cells {
    let mut rows = Vec::with_capacity(high);
    let (mut spans, mut cross): (Vec<P>, Vec<f64>) = (Vec::new(), Vec::new());
    for j in 0..high {
        let y = origin[1] + (j as f64 + 0.5) * cell;
        spans.clear();
        cross.clear();
        for ([a, b], s) in edges.all.iter().zip(&edges.span) {
            if y < s[0] - r.abs() || y > s[1] + r.abs() {
                continue;
            }
            spans.extend(near(*a, *b, r.abs(), y));
            if (a[1] <= y) != (b[1] <= y) {
                cross.push(a[0] + (y - a[1]) * (b[0] - a[0]) / (b[1] - a[1]));
            }
        }
        cross.sort_by(f64::total_cmp);
        let within = cross.chunks_exact(2).map(|c| [c[0], c[1]]);
        if r >= 0.0 {
            spans.extend(within);
        } else {
            // what is inside less what is near its edge
            spans.sort_by(|a, b| a[0].total_cmp(&b[0]));
            let mut deep = Vec::new();
            for [mut a, b] in within {
                for s in &spans {
                    if s[1] <= a || s[0] >= b {
                        continue;
                    }
                    if s[0] > a {
                        deep.push([a, s[0]]);
                    }
                    a = a.max(s[1]);
                }
                if a < b {
                    deep.push([a, b]);
                }
            }
            spans.clone_from(&deep);
        }
        // the cells whose middles lie in a span
        let at = |x: f64| (x - origin[0]) / cell - 0.5;
        let mut found: Vec<[i64; 2]> = spans
            .iter()
            .map(|s| {
                [
                    (at(s[0]).ceil() as i64).max(0),
                    (at(s[1]).floor() as i64).min(wide as i64 - 1),
                ]
            })
            .filter(|c| c[0] <= c[1])
            .collect();
        found.sort_unstable();
        let mut runs: Vec<[u32; 2]> = Vec::new();
        for [a, b] in found {
            let (a, b) = (a as u32, b as u32);
            match runs.last_mut() {
                Some(l) if a <= l[0] + l[1] => l[1] = l[1].max(b + 1 - l[0]),
                _ => runs.push([a, b + 1 - a]),
            }
        }
        rows.push(runs);
    }
    Cells { wide, rows }
}

// --- the grid ---------------------------------------------------------------------------------

/// The sheet's rows, smeared to the left by 1, 2, 4, … cells: bit `x` of level `k` is set when
/// any of the cells `x .. x + 2^k` is taken.
struct Grid {
    wide: usize,
    high: usize,
    words: usize,
    levels: Vec<Vec<u64>>,
}

/// `row` moved to the left by `by` bits, or'd into `out`.
fn or_moved(out: &mut [u64], row: &[u64], by: usize) {
    let (w, b) = (by / 64, by % 64);
    if w >= row.len() {
        return;
    }
    let row = &row[w..];
    let n = out.len().min(row.len());
    if b == 0 {
        out[..n].iter_mut().zip(row).for_each(|(o, v)| *o |= v);
        return;
    }
    for k in 0..n {
        let next = row.get(k + 1).copied().unwrap_or(0);
        out[k] |= (row[k] >> b) | (next << (64 - b));
    }
}

impl Grid {
    fn new(wide: usize, high: usize, longest: usize) -> Grid {
        // (bits beyond the sheet stand for nothing: a part never reaches there)
        let words = wide.div_ceil(64) + 1;
        let levels = longest.max(1).ilog2() as usize + 1;
        Grid {
            wide,
            high,
            words,
            levels: vec![vec![0; words * high]; levels],
        }
    }

    fn take(&mut self, c: &Cells, x: usize, y: usize) {
        let n = self.words;
        for (j, runs) in c.rows.iter().enumerate() {
            let row = (y + j) * n;
            if runs.is_empty() || y + j >= self.high {
                continue;
            }
            for [a, l] in runs {
                let (a, b) = (x + *a as usize, (x + (*a + *l) as usize).min(self.wide));
                for w in a / 64..b.div_ceil(64) {
                    let from = a.saturating_sub(w * 64);
                    let to = (b - w * 64).min(64);
                    self.levels[0][row + w] |= (u64::MAX >> (64 - to)) & (u64::MAX << from);
                }
            }
            for k in 1..self.levels.len() {
                let (below, here) = self.levels.split_at_mut(k);
                let below = &below[k - 1][row..row + n];
                let here = &mut here[0][row..row + n];
                here.copy_from_slice(below);
                or_moved(here, below, 1 << (k - 1));
            }
        }
    }

    /// The bits of the columns in which row `j` of a shape meets something taken, its first row at
    /// `y`; of the words from `w0` on.
    fn meet(&self, full: &mut [u64], runs: &[[u32; 2]], row: usize, w0: usize) {
        let at = row * self.words;
        for [a, l] in runs {
            let k = l.ilog2() as usize;
            let bits = &self.levels[k][at + w0..at + self.words];
            or_moved(full, bits, *a as usize);
            let more = *l as usize - (1 << k);
            if more > 0 {
                or_moved(full, bits, *a as usize + more);
            }
        }
    }

    /// The first free column of `x[0] .. x[1]` for a shape whose first row is at `y`.
    fn free(&self, s: &Scan, y: usize, x: [usize; 2], full: &mut Vec<u64>) -> Option<usize> {
        if x[0] >= x[1] {
            return None;
        }
        let (w0, w1) = (x[0] / 64, (x[1] - 1) / 64);
        full.clear();
        full.resize(w1 - w0 + 1, 0);
        full[0] = (1u64 << (x[0] % 64)) - 1;
        for (n, j) in s.order.iter().enumerate() {
            self.meet(full, &s.cells.rows[*j], y + j, w0);
            if n % 4 == 3 && full.iter().all(|w| *w == u64::MAX) {
                return None;
            }
        }
        let k = full.iter().position(|w| *w != u64::MAX)?;
        let at = (w0 + k) * 64 + (!full[k]).trailing_zeros() as usize;
        (at < x[1]).then_some(at)
    }
}

/// Cells to be looked for in a grid, and the order of their rows: those that stop most first,
/// not all of one place.
struct Scan {
    cells: Cells,
    order: Vec<usize>,
}

impl Scan {
    fn new(cells: Cells) -> Scan {
        let mut rows: Vec<usize> = (0..cells.rows.len())
            .filter(|j| !cells.rows[*j].is_empty())
            .collect();
        let much = |j: &usize| cells.rows[*j].iter().map(|r| r[1]).sum::<u32>();
        rows.sort_by_key(|j| std::cmp::Reverse(much(j)));
        let order = (0..8)
            .flat_map(|k| rows.iter().copied().skip(k).step_by(8))
            .collect();
        Scan { cells, order }
    }
}

// --- a part, turned ---------------------------------------------------------------------------

/// A part turned one way, its lowest corner at 0.
struct Pose {
    turn: f64,
    flipped: bool,
    /// Where its corner comes to lie by the turn alone, and its size.
    lo: P,
    size: P,
    loops: Vec<Vec<P>>,
    /// The holes another part may lie in: where they begin and end.
    holes: Vec<[P; 2]>,
    /// How far its outlines as they are laid out are off at most.
    off: f64,
    /// Its edges, drawn in, and the same with X and Y changed about.
    edges: [Edges; 2],
    /// The same as they are.
    sharp: [Edges; 2],
    /// The cells that anything not farther from it than the gap touches, beginning `reach` cells
    /// before it; those that lie wholly within.
    may: Scan,
    must: Scan,
    reach: usize,
}

/// The angles a part is tried at.
fn angles(item: &Item) -> Vec<f64> {
    match item.turns {
        Turns::None => vec![0.0],
        Turns::Half => vec![0.0, 180.0],
        Turns::Quarters => vec![0.0, 90.0, 180.0, 270.0],
        Turns::Any => {
            let mut out: Vec<f64> = (0..8).map(|k| 45.0 * f64::from(k)).collect();
            // the longest sides of the outline laid along the sheet
            let mut sides: Vec<[f64; 2]> = Vec::new();
            for l in &item.loops {
                for i in 0..l.len() {
                    let (a, b) = (l[i], l[(i + 1) % l.len()]);
                    let d = [b[0] - a[0], b[1] - a[1]];
                    let way = d[1].atan2(d[0]).to_degrees().rem_euclid(90.0);
                    match sides.iter_mut().find(|s| (s[0] - way).abs() < 0.05) {
                        Some(s) => s[1] += d[0].hypot(d[1]),
                        None => sides.push([way, d[0].hypot(d[1])]),
                    }
                }
            }
            sides.sort_by(|a, b| b[1].total_cmp(&a[1]));
            for [way, _] in sides.iter().take(3) {
                out.extend((0..4).map(|q| (90.0 * f64::from(q) - way).rem_euclid(360.0)));
            }
            out.sort_by(f64::total_cmp);
            out.dedup_by(|a, b| (*a - *b).abs() < 0.05);
            out
        }
    }
}

/// The ways a part is tried in.
fn poses(item: &Item, rules: &Rules, cell: f64) -> Vec<Pose> {
    let mut out: Vec<Pose> = Vec::new();
    // (without parts inside of others a part's holes are of no matter)
    let most = item
        .loops
        .iter()
        .max_by(|a, b| area(a).abs().total_cmp(&area(b).abs()));
    let item = Item {
        loops: match rules.inside {
            true => item.loops.clone(),
            false => most.cloned().into_iter().collect(),
        },
        ..item.clone()
    };
    for flipped in [false, true] {
        if flipped && !item.flips {
            continue;
        }
        for turn in angles(&item) {
            let p = Placed {
                item: 0,
                sheet: 0,
                at: [0.0; 2],
                turn,
                flipped,
            };
            let [lo, hi] = bounds(&p.loops(&item));
            let size = [hi[0] - lo[0], hi[1] - lo[1]];
            let at = [-lo[0], -lo[1]];
            let loops = Placed { at, ..p }.loops(&item);
            let both = |loops: &[Vec<P>]| {
                let other: Vec<Vec<P>> = (loops.iter())
                    .map(|l| l.iter().map(|p| [p[1], p[0]]).collect())
                    .collect();
                [Edges::of(loops, size[1]), Edges::of(&other, size[0])]
            };
            let (few, off) = plain(&loops, (0.05 * rules.gap).clamp(0.02, 0.2));
            let (edges, sharp) = (both(&drawn_in(&few)), both(&few));
            let boxes = loops.iter().map(|l| bounds(std::slice::from_ref(l)));
            let whole = |b: &[P; 2]| b[1][0] - b[0][0] < size[0] - SLACK;
            let holes = boxes.filter(whole).collect();
            let reach = ((rules.gap + off) / cell).ceil() as usize + 1;
            let back = -(reach as f64) * cell;
            let n = size.map(|s| (s / cell).ceil() as usize + 2 * reach);
            let half = cell * std::f64::consts::FRAC_1_SQRT_2;
            let grown = |r: f64| cells(&edges[0], rules.gap + r, cell, [back; 2], n);
            let (may, must) = (grown(half + off), grown(-half - 2.0 * SLACK));
            // (one that looks the same is the same)
            let twin = |q: &Pose| same(&q.loops, &loops);
            if out.iter().any(twin) {
                continue;
            }
            out.push(Pose {
                turn,
                flipped,
                lo,
                size,
                loops,
                holes,
                off,
                edges,
                sharp,
                may: Scan::new(may),
                must: Scan::new(must),
                reach,
            });
        }
    }
    out
}

/// Whether two outlines are the same, wherever they begin.
fn same(a: &[Vec<P>], b: &[Vec<P>]) -> bool {
    let points = |l: &[Vec<P>]| {
        let mut all: Vec<[i64; 2]> = (l.iter().flatten())
            .map(|p| p.map(|v| (v * 1e4).round() as i64))
            .collect();
        all.sort_unstable();
        all
    };
    let (a, b) = (points(a), points(b));
    let close = |p: &[i64; 2], q: &[i64; 2]| (p[0] - q[0]).abs() <= 1 && (p[1] - q[1]).abs() <= 1;
    a.len() == b.len() && a.iter().zip(&b).all(|(p, q)| close(p, q))
}

// --- the layout -------------------------------------------------------------------------------

/// A part that lies on the sheet: which, how, and where its corner is.
struct Lies<'a> {
    pose: &'a Pose,
    at: P,
}

/// A sheet being filled.
struct Board<'a> {
    size: P,
    rules: &'a Rules,
    cell: f64,
    round: usize,
    lies: Vec<Lies<'a>>,
    /// The cells anything touches; those wholly covered.
    touched: Grid,
    covered: Grid,
}

/// What does not change from one layout to the next.
struct Shop<'a> {
    items: &'a [Item],
    sheets: &'a [Sheet],
    rules: &'a Rules,
    cell: f64,
    poses: Vec<Vec<Pose>>,
    covers: Vec<f64>,
    longest: usize,
    /// The cells round the sheet: a part's gap reaches over its edge.
    round: usize,
}

impl<'a> Board<'a> {
    fn new(shop: &'a Shop, size: P) -> Board<'a> {
        let n = size.map(|s| (s / shop.cell).ceil() as usize + 2 * shop.round + 2);
        Board {
            size,
            rules: shop.rules,
            cell: shop.cell,
            round: shop.round,
            lies: Vec::new(),
            touched: Grid::new(n[0], n[1], shop.longest),
            covered: Grid::new(n[0], n[1], shop.longest),
        }
    }

    /// From where to where a part's corner may lie.
    fn room(&self, p: &Pose) -> Option<[P; 2]> {
        let m = self.rules.margin;
        let most = [0, 1].map(|k| self.size[k] - m - p.size[k]);
        let fits = most.iter().all(|v| *v >= m - SLACK);
        fits.then(|| [[m; 2], most.map(|v| v + SLACK)])
    }

    /// The first place from `from` on, no farther than `to`, along X (`axis` 0) or Y for a part
    /// whose other coordinate is `other`: by the outlines themselves.
    fn first(
        &self,
        p: &Pose,
        axis: usize,
        other: f64,
        [from, to]: P,
        work: &mut Work,
    ) -> Option<f64> {
        // (by the outlines as drawn in: what just fits has a little room)
        let gap = self.rules.gap + SKIN;
        let (long, high) = (p.size[axis], p.size[1 - axis]);
        let spans = &mut work.spans;
        spans.clear();
        work.beside.clear();
        for (k, l) in self.lies.iter().enumerate() {
            let (a, b) = (l.at[1 - axis], l.at[1 - axis] + l.pose.size[1 - axis]);
            let before = l.at[axis] + l.pose.size[axis] + gap < from;
            let after = l.at[axis] - gap > to + long;
            if a - gap > other + high || b + gap < other || before || after {
                continue;
            }
            work.beside.push(k);
            let at = [l.at[axis], l.at[1 - axis]];
            let r = gap + p.off + l.pose.off;
            blocked(
                &p.edges[axis],
                other,
                &l.pose.edges[axis],
                at,
                r,
                [from, to],
                spans,
            );
        }
        spans.sort_by(|a, b| a[0].total_cmp(&b[0]));
        let mut t = from;
        let mut next = 0;
        loop {
            while next < spans.len() && spans[next][0] <= t {
                if spans[next][1] >= t {
                    t = spans[next][1] + HAIR;
                }
                next += 1;
            }
            if t > to {
                return None;
            }
            // no edge is near: it is free unless one of them lies wholly in the other
            let mut at = [t, other];
            if axis == 1 {
                at.swap(0, 1);
            }
            let buried = work.beside.iter().any(|k| {
                let l = &self.lies[*k];
                let d = [at[0] - l.at[0], at[1] - l.at[1]];
                let (a, b) = (&p.edges[0], &l.pose.edges[0]);
                let (here, there) = (a.all[0][0], b.all[0][0]);
                b.around([here[0] + d[0], here[1] + d[1]])
                    || a.around([there[0] - d[0], there[1] - d[1]])
            });
            if !buried {
                return Some(t);
            }
            // (it stays so until the next edge comes near)
            t = spans.get(next)?[0];
        }
    }

    /// The place farthest to the left for a part, and the lowest there: its corner no farther to
    /// the left than `from`, before `before`.
    fn place(&self, p: &Pose, from: f64, before: f64, work: &mut Work) -> Option<P> {
        let [lo, hi] = self.room(p)?;
        let from = from.max(lo[0]);
        let mut best: Option<P> = None;
        let mut limit = before.min(hi[0] + HAIR);
        if from > limit {
            return None;
        }
        let column = |x: f64| (x / self.cell) as usize + self.round - p.reach;
        let high = |y: f64| (y / self.cell) as usize;
        // where the cells say it surely can, its corner on one of theirs
        let after = |x: f64| (x / self.cell - 1e-9).ceil() as usize + self.round - p.reach;
        for y in high(lo[1])..=high(hi[1]) {
            let here = y as f64 * self.cell;
            if here < lo[1] || here > hi[1] {
                continue;
            }
            let columns = [after(from), after(limit)];
            let row = y + self.round - p.reach;
            if let Some(x) = self.touched.free(&p.may, row, columns, &mut work.full) {
                let x = (x + p.reach - self.round) as f64 * self.cell;
                if x < limit && x <= hi[0] {
                    (best, limit) = (Some([x, here]), x);
                }
            }
        }
        // where its box touches another's, or the sheet's edges: there what just fits does fit
        let gap = self.rules.gap;
        let mut heights = std::mem::take(&mut work.heights);
        heights.clear();
        heights.extend([lo[1], hi[1]]);
        heights.extend(best.map(|b| b[1]));
        for l in &self.lies {
            // (one too far off to be touched says nothing)
            if l.at[0] + l.pose.size[0] + gap < from || l.at[0] - gap - p.size[0] > limit {
                continue;
            }
            let (a, b) = (l.at[1], l.at[1] + l.pose.size[1]);
            heights.extend([a - gap - p.size[1], b + gap, a, b - p.size[1]]);
            for [a, b] in &l.pose.holes {
                let (a, b) = (l.at[1] + a[1] + gap, l.at[1] + b[1] - gap - p.size[1]);
                if a < b + SLACK {
                    heights.extend([a, b, 0.5 * (a + b)]);
                }
            }
        }
        heights.retain(|y| *y >= lo[1] && *y <= hi[1]);
        heights.sort_by(f64::total_cmp);
        heights.dedup_by(|a, b| (*a - *b).abs() < 0.5 * HAIR);
        // (the one that lets it farthest to the left first: most others need no closer look then)
        let mut chances = std::mem::take(&mut work.chances);
        chances.clear();
        for &y in &heights {
            let row = high(y.max(0.0)) + self.round - p.reach;
            let columns = [column(from), column(limit) + 1];
            if let Some(x) = self.covered.free(&p.must, row, columns, &mut work.full) {
                let x = (x + p.reach - self.round) as f64 * self.cell;
                chances.push([x.max(from), y]);
            }
        }
        chances.sort_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
        for &[x, y] in &chances {
            if x > limit {
                break;
            }
            // (a place no farther to the left is no better, unless it is lower)
            let Some(x) = self.first(p, 0, y, [x, limit], work) else {
                continue;
            };
            let better =
                best.is_none_or(|b| x < b[0] - ALIKE || (x < b[0] + ALIKE && y < b[1] - HAIR));
            if better {
                (best, limit) = (Some([x, y]), (x + ALIKE).min(limit));
            }
        }
        work.chances = chances;
        work.heights = heights;
        best
    }

    /// A place found, moved down and to the left as far as there is room, to where the outlines
    /// touch (drawn in they let it come a hair too near, and a hundred hairs are much).
    fn settle(&self, p: &Pose, mut at: P, work: &mut Work) -> P {
        let m = self.rules.margin;
        for _ in 0..3 {
            let was = at;
            for axis in [1, 0] {
                // (not over what lies before it: that was looked at)
                let back = (at[axis] - p.size[axis]).max(m);
                let found = self.first(p, axis, at[1 - axis], [back, at[axis]], work);
                let to = found.map_or(at[axis], |t| t.min(at[axis]));
                at[axis] = self.touch(p, axis, at[1 - axis], to, work);
            }
            if was[0] - at[0] < ALIKE && was[1] - at[1] < ALIKE {
                break;
            }
        }
        at
    }

    /// Where the outlines touch if that is as good as where they are, at `t`.
    fn touch(&self, p: &Pose, axis: usize, other: f64, t: f64, work: &mut Work) -> f64 {
        let mut spans = Vec::new();
        let gap = self.rules.gap;
        for l in &self.lies {
            let at = [l.at[axis], l.at[1 - axis]];
            let size = [l.pose.size[axis], l.pose.size[1 - axis]];
            let far = t - ALIKE > at[0] + size[0] + gap
                || t + p.size[axis] + ALIKE < at[0] - gap
                || other > at[1] + size[1] + gap
                || other + p.size[1 - axis] < at[1] - gap;
            if far {
                continue;
            }
            let (a, b) = (&p.sharp[axis], &l.pose.sharp[axis]);
            let r = gap + p.off + l.pose.off;
            blocked(a, other, b, at, r, [t - ALIKE, t + ALIKE], &mut spans);
        }
        let near = |s: &&P| s[0] < t + HAIR && s[1] > t && s[1] < t + ALIKE;
        let to = spans.iter().filter(near).map(|s| s[1]).fold(t, f64::max);
        let most = self.room(p).map_or(t, |r| r[1][axis]);
        match self.first(p, axis, other, [to, to], work) {
            Some(at) if at <= to + HAIR && to <= most => to,
            _ => t,
        }
    }

    fn put(&mut self, pose: &'a Pose, at: P) {
        // the cells of the sheet, seen from the part's corner
        let first = at.map(|v| (v / self.cell) as usize);
        let origin = [0, 1].map(|k| first[k] as f64 * self.cell - at[k]);
        let n = pose.size.map(|s| (s / self.cell).ceil() as usize + 1);
        let half = self.cell * std::f64::consts::FRAC_1_SQRT_2;
        let [x, y] = first.map(|f| f + self.round);
        let of = |r: f64| cells(&pose.edges[0], r, self.cell, origin, n);
        self.touched.take(&of(half + pose.off), x, y);
        self.covered.take(&of(-half - 2.0 * SLACK), x, y);
        self.lies.push(Lies { pose, at });
    }
}

/// Room to work in, used again and again.
#[derive(Default)]
struct Work {
    spans: Vec<P>,
    beside: Vec<usize>,
    heights: Vec<f64>,
    chances: Vec<P>,
    full: Vec<u64>,
}

/// One layout, and how good it is: parts without a place, and the sheets' area used up.
#[derive(Clone)]
struct Layout {
    score: [f64; 2],
    /// Which way it goes: how far to the left everything lies.
    drift: f64,
    nest: Nest,
}

impl Layout {
    fn beats(&self, other: &Layout) -> bool {
        let [a, b] = [self.score, other.score];
        a[0] < b[0] || (a[0] == b[0] && a[1] < b[1] - ALIKE)
    }
}

/// In what order parts are placed, and how much it counts that one turned some way is short: of
/// the ways it is the one that ends farthest to the left (1), or begins there (0), or between.
#[derive(Clone, PartialEq)]
struct Plan {
    order: Vec<usize>,
    lean: f64,
}

impl Shop<'_> {
    fn lay(&self, plan: &Plan) -> Layout {
        let mut nest = Nest {
            left: vec![0; self.items.len()],
            ..Nest::default()
        };
        let mut todo: Vec<usize> = plan.order.clone();
        let lean = plan.lean;
        let mut work = Work::default();
        let (mut used, mut drift) = (0.0, 0.0);
        let mut size = 0;
        let mut taken = 0;
        while !todo.is_empty() && size < self.sheets.len() {
            let sheet = self.sheets[size];
            if sheet.count > 0 && taken >= sheet.count {
                (size, taken) = (size + 1, 0);
                continue;
            }
            let mut board = Board::new(self, sheet.size);
            let here = nest.sheets.len();
            // (what found no place finds none later, and none farther to the left than it did)
            let mut from: Vec<Vec<Option<f64>>> = (self.poses.iter())
                .map(|p| vec![Some(0.0); p.len()])
                .collect();
            let mut rest = Vec::new();
            let (mut long, mut covered) = (0.0f64, 0.0);
            for &i in &todo {
                let mut best: Option<([f64; 2], usize, P)> = None;
                for (k, p) in self.poses[i].iter().enumerate() {
                    let Some(start) = from[i][k] else { continue };
                    let before = best.map_or(f64::INFINITY, |b| b.0[0] - lean * p.size[0] + ALIKE);
                    let Some(at) = board.place(p, start, before, &mut work) else {
                        from[i][k] = before.is_finite().then(|| start.max(before));
                        continue;
                    };
                    from[i][k] = Some(at[0]);
                    let key = [at[0] + lean * p.size[0], at[1]];
                    let less = |b: P| {
                        key[0] < b[0] - ALIKE || (key[0] < b[0] + ALIKE && key[1] < b[1] - ALIKE)
                    };
                    if best.is_none_or(|b| less(b.0)) {
                        best = Some((key, k, at));
                    }
                }
                let Some((_, k, at)) = best else {
                    rest.push(i);
                    continue;
                };
                let p = &self.poses[i][k];
                let at = board.settle(p, at, &mut work);
                board.put(p, at);
                nest.placed.push(Placed {
                    item: i,
                    sheet: here,
                    at: [at[0] - p.lo[0], at[1] - p.lo[1]],
                    turn: p.turn,
                    flipped: p.flipped,
                });
                long = long.max(at[0] + p.size[0]);
                covered += self.covers[i];
                drift += self.covers[i] * (at[0] + 0.5 * p.size[0]);
            }
            if rest.len() == todo.len() {
                // nothing that is left goes on this size
                (size, taken) = (size + 1, 0);
                continue;
            }
            taken += 1;
            todo = rest;
            nest.sheets.push(size);
            nest.long.push(long);
            nest.full.push(covered / (long * sheet.size[1]).max(1e-9));
            // (of the last one what is left is kept)
            used += sheet.size[1]
                * match todo.is_empty() {
                    true => long,
                    false => sheet.size[0],
                };
        }
        todo.iter().for_each(|i| nest.left[*i] += 1);
        Layout {
            score: [todo.len() as f64, used],
            drift,
            nest,
        }
    }
}

/// Numbers that look random, the same every time.
struct Dice(u64);

impl Dice {
    fn next(&mut self, n: usize) -> usize {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 % n.max(1) as u64) as usize
    }
}

/// Lays the items out. `stop` is asked now and then whether to come to an end with the best there
/// is, and told how good it is: the parts without a place and the sheets used.
pub fn nest(
    items: &[Item],
    sheets: &[Sheet],
    rules: &Rules,
    stop: &(dyn Fn(&Nest) -> bool + Sync),
) -> Result<Nest, String> {
    let rules = &Rules {
        gap: rules.gap.max(0.0),
        margin: rules.margin.max(0.0),
        ..*rules
    };
    let begun = Instant::now();
    if sheets.is_empty() || sheets.iter().any(|s| !s.size.iter().all(|v| *v > 1e-3)) {
        return Err("a sheet needs a length and a width".into());
    }
    for i in items {
        let whole = i.loops.iter().all(|l| l.len() >= 3) && !i.loops.is_empty();
        if !whole || !i.loops.iter().flatten().flatten().all(|v| v.is_finite()) {
            return Err("a part has no closed outline".into());
        }
    }
    let count: usize = items.iter().map(|i| i.count).sum();
    if count == 0 {
        return Err("there is nothing to lay out".into());
    }
    // cells fine enough for the small parts, and not too many
    let small = |i: &Item| {
        let [lo, hi] = bounds(&i.loops);
        (hi[0] - lo[0]).min(hi[1] - lo[1])
    };
    let least = (items.iter().filter(|i| i.count > 0))
        .map(small)
        .fold(f64::INFINITY, f64::min);
    let widest = sheets.iter().flat_map(|s| s.size).fold(0.0, f64::max);
    let largest = sheets
        .iter()
        .map(|s| s.size[0] * s.size[1])
        .fold(0.0, f64::max);
    let cell = (least / 10.0)
        .min(widest / 100.0)
        .max((largest / 4e5).sqrt())
        .max(widest / 4000.0);
    let poses: Vec<Vec<Pose>> = items.par_iter().map(|i| poses(i, rules, cell)).collect();
    let runs = poses.iter().flatten().flat_map(|p| [&p.may, &p.must]);
    let longest = runs
        .flat_map(|s| s.cells.rows.iter().flatten())
        .map(|r| r[1] as usize)
        .max()
        .unwrap_or(1);
    let shop = Shop {
        items,
        sheets,
        rules,
        cell,
        covers: items.iter().map(|i| covers(&i.loops)).collect(),
        longest,
        round: poses.iter().flatten().map(|p| p.reach).max().unwrap_or(0) + 1,
        poses,
    };
    // the large ones first: by area, by length, by height, by width
    let all: Vec<usize> = (0..items.len())
        .flat_map(|i| std::iter::repeat_n(i, items[i].count))
        .collect();
    let by = |f: &dyn Fn(usize) -> f64| {
        let mut o = all.clone();
        o.sort_by(|a, b| f(*b).total_cmp(&f(*a)).then(a.cmp(b)));
        o
    };
    let size = |i: usize| {
        let [lo, hi] = bounds(&items[i].loops);
        [hi[0] - lo[0], hi[1] - lo[1]]
    };
    let firsts = [
        by(&|i| size(i)[0] * size(i)[1]),
        by(&|i| size(i)[0].max(size(i)[1])),
        by(&|i| shop.covers[i]),
        by(&|i| size(i)[1]),
        by(&|i| size(i)[0]),
        by(&|i| size(i)[0].min(size(i)[1])),
    ];
    let mut best: Option<(Layout, Plan)> = None;
    let mut tried = 0;
    let mut plans: Vec<Plan> = Vec::new();
    for lean in [1.0, 0.5] {
        for order in firsts.clone() {
            let p = Plan { order, lean };
            if !plans.contains(&p) {
                plans.push(p);
            }
        }
    }
    let limit = Duration::from_secs_f64(rules.seconds.clamp(0.0, 3600.0));
    let mut dice = Dice(0x9E37_79B9_7F4A_7C15);
    // (with all parts alike there is one order)
    let varied = all.iter().any(|i| *i != all[0]);
    let whole: f64 = all.iter().map(|i| shop.covers[*i]).sum();
    // what the search goes by: the sheet used, and how far to the left everything lies; a little
    // worse is gone along with at first, so as not to be caught where no small change helps
    let energy = |l: &Layout| l.score[0] * 1e12 + l.score[1] + l.drift / whole * sheets[0].size[1];
    const HEAT: f64 = 0.004;
    let mut now: Option<(Layout, Plan)> = None;
    loop {
        tried += plans.len();
        let work = |p: Plan| (shop.lay(&p), p);
        let found: Vec<(Layout, Plan)> = plans.into_par_iter().map(work).collect();
        let left = 1.0 - begun.elapsed().as_secs_f64() / limit.as_secs_f64().max(1e-9);
        let mut next: Option<(Layout, Plan)> = None;
        for f in found {
            if best.as_ref().is_none_or(|b| f.0.beats(&b.0)) {
                best = Some(f.clone());
            }
            if next.as_ref().is_none_or(|b| energy(&f.0) < energy(&b.0)) {
                next = Some(f);
            }
        }
        let Some(next) = next else { break };
        let bar = now.as_ref().map_or(f64::INFINITY, |n| energy(&n.0));
        if energy(&next.0) < bar + HEAT * left.max(0.0) * bar.min(1e11) {
            now = Some(next);
        }
        let Some((_, plan)) = &now else { break };
        if best.as_ref().is_some_and(|b| stop(&b.0.nest)) || begun.elapsed() >= limit || !varied {
            break;
        }
        // the best one changed about a little: two exchanged, one moved, a stretch turned round
        let n = plan.order.len();
        plans = (0..rayon::current_num_threads().max(4))
            .map(|_| {
                let mut p = plan.clone();
                if dice.next(4) == 0 {
                    p.lean = [1.0, 0.75, 0.5, 0.25, 0.0][dice.next(5)];
                }
                let o = &mut p.order;
                for _ in 0..=dice.next(3) {
                    let (a, b) = (dice.next(n), dice.next(n));
                    let (a, b) = (a.min(b), a.max(b));
                    match dice.next(3) {
                        0 => o.swap(a, b),
                        1 => {
                            let x = o.remove(b);
                            o.insert(a, x);
                        }
                        _ => o[a..=b].reverse(),
                    }
                }
                p
            })
            .collect();
    }
    let (layout, _) = best.ok_or("there is nothing to lay out")?;
    let mut nest = layout.nest;
    nest.tried = tried;
    check(items, sheets, rules, &nest)?;
    Ok(nest)
}

/// Whether nothing lies nearer to another than it may, or over the edge: looked at once more,
/// from the outlines as they are placed.
fn check(items: &[Item], sheets: &[Sheet], rules: &Rules, n: &Nest) -> Result<(), String> {
    let outlines: Vec<Vec<Vec<P>>> = n.placed.iter().map(|p| p.loops(&items[p.item])).collect();
    let boxes: Vec<[P; 2]> = outlines.iter().map(|l| bounds(l)).collect();
    let wrong = (0..outlines.len()).into_par_iter().any(|i| {
        let size = sheets[n.sheets[n.placed[i].sheet]].size;
        let [lo, hi] = boxes[i];
        let out = (0..2).any(|k| {
            lo[k] < rules.margin - 2.0 * SLACK || hi[k] > size[k] - rules.margin + 2.0 * SLACK
        });
        out || (i + 1..outlines.len()).any(|j| {
            let far = (0..2)
                .any(|k| boxes[j][0][k] > hi[k] + rules.gap || boxes[j][1][k] < lo[k] - rules.gap);
            if n.placed[i].sheet != n.placed[j].sheet || far {
                return false;
            }
            apart(&outlines[i], &outlines[j]) < rules.gap - 10.0 * SLACK
        })
    });
    match wrong {
        true => Err("the layout came out wrong: parts too near each other".into()),
        false => Ok(()),
    }
}

/// How far two shapes are from each other (negative: one is in the other, or they cross).
fn apart(a: &[Vec<P>], b: &[Vec<P>]) -> f64 {
    // (a hair within, where they may touch)
    if odd(a, drawn_in(b)[0][0]) || odd(b, drawn_in(a)[0][0]) {
        return -1.0;
    }
    let edges = |l: &[Vec<P>]| -> Vec<[P; 2]> {
        l.iter()
            .flat_map(|l| (0..l.len()).map(move |i| [l[i], l[(i + 1) % l.len()]]))
            .collect()
    };
    let side = |a: P, b: P, c: P| (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
    let to = |p: P, [a, b]: [P; 2]| {
        let d = [b[0] - a[0], b[1] - a[1]];
        let l = d[0] * d[0] + d[1] * d[1];
        let t = ((p[0] - a[0]) * d[0] + (p[1] - a[1]) * d[1]) / l.max(1e-300);
        let t = t.clamp(0.0, 1.0);
        (p[0] - a[0] - t * d[0]).hypot(p[1] - a[1] - t * d[1])
    };
    let mut least = f64::INFINITY;
    for e in edges(a) {
        for f in edges(b) {
            let near = to(e[0], f)
                .min(to(e[1], f))
                .min(to(f[0], e))
                .min(to(f[1], e));
            least = least.min(near);
            let (p, q) = (side(f[0], f[1], e[0]), side(f[0], f[1], e[1]));
            let (u, v) = (side(e[0], e[1], f[0]), side(e[0], e[1], f[1]));
            // (crossing by more than a hair)
            if p * q < 0.0 && u * v < 0.0 && near > SLACK {
                return -1.0;
            }
        }
    }
    least
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rect(w: f64, h: f64, count: usize) -> Item {
        Item {
            loops: vec![vec![[0.0, 0.0], [w, 0.0], [w, h], [0.0, h]]],
            count,
            turns: Turns::None,
            flips: false,
        }
    }

    fn round(r: f64, n: usize) -> Vec<P> {
        (0..n)
            .map(|k| {
                let a = std::f64::consts::TAU * k as f64 / n as f64;
                [r * a.cos(), r * a.sin()]
            })
            .collect()
    }

    fn rules(gap: f64, margin: f64, seconds: f64) -> Rules {
        Rules {
            gap,
            margin,
            inside: true,
            seconds,
        }
    }

    fn sheet(w: f64, h: f64, count: usize) -> Sheet {
        Sheet {
            size: [w, h],
            count,
        }
    }

    fn go(items: &[Item], sheets: &[Sheet], r: Rules) -> Nest {
        nest(items, sheets, &r, &|_| false).unwrap()
    }

    #[test]
    fn what_just_fits_fits() {
        // ten by ten on a sheet, with no room to spare: without a gap, with one, with a margin
        for (gap, margin) in [(0.0, 0.0), (4.3, 0.0), (3.7, 6.1)] {
            let w = 10.0 * 31.7 + 9.0 * gap + 2.0 * margin;
            let h = 10.0 * 23.9 + 9.0 * gap + 2.0 * margin;
            let n = go(
                &[rect(31.7, 23.9, 100)],
                &[sheet(w, h, 1)],
                rules(gap, margin, 0.0),
            );
            assert_eq!((n.left[0], n.placed.len()), (0, 100), "gap {gap}");
            assert!((n.full[0] * n.long[0] * h - 100.0 * 31.7 * 23.9).abs() < 1.0);
            // and one more does not
            let n = go(
                &[rect(31.7, 23.9, 101)],
                &[sheet(w, h, 1)],
                rules(gap, margin, 0.0),
            );
            assert_eq!(n.left[0], 1);
        }
    }

    #[test]
    fn triangles_lie_head_to_tail() {
        let t = Item {
            loops: vec![vec![[0.0, 0.0], [60.0, 0.0], [0.0, 40.0]]],
            count: 12,
            turns: Turns::Half,
            flips: false,
        };
        // two make a rectangle of 60 by 40
        let n = go(&[t], &[sheet(1000.0, 80.0, 1)], rules(0.0, 0.0, 0.0));
        assert!(n.long[0] < 3.0 * 60.0 + 0.1, "{n:?}");
        assert!(n.full[0] > 0.999);
    }

    #[test]
    fn small_ones_lie_in_the_holes_of_large_ones() {
        let ring = Item {
            loops: vec![round(50.0, 96), round(40.0, 96)],
            count: 1,
            turns: Turns::None,
            flips: false,
        };
        let disc = Item {
            loops: vec![round(37.5, 96)],
            ..ring.clone()
        };
        let items = [ring, disc];
        let n = go(&items, &[sheet(100.0, 100.0, 0)], rules(2.0, 0.0, 0.0));
        assert_eq!((n.sheets.len(), n.placed.len()), (1, 2), "{n:?}");
        let out = Rules {
            inside: false,
            ..rules(2.0, 0.0, 0.0)
        };
        let n = go(&items, &[sheet(100.0, 100.0, 0)], out);
        assert_eq!(n.sheets.len(), 2);
    }

    #[test]
    fn leftovers_come_before_whole_sheets() {
        let sheets = [
            sheet(120.0, 60.0, 1),
            sheet(30.0, 30.0, 2),
            sheet(500.0, 300.0, 0),
        ];
        let n = go(&[rect(50.0, 50.0, 40)], &sheets, rules(2.0, 1.0, 0.0));
        // (two on the first, none on the small ones, the rest on two large ones: 9 by 5 each)
        assert_eq!(n.sheets, [0, 2], "{n:?}");
        assert_eq!(n.left, [0]);
        let on = |k: usize| n.placed.iter().filter(|p| p.sheet == k).count();
        assert_eq!([on(0), on(1)], [2, 38]);
    }

    #[test]
    fn mixed_parts_are_packed_better_with_time() {
        let mut items = Vec::new();
        let l = vec![
            [0.0, 0.0],
            [90.0, 0.0],
            [90.0, 25.0],
            [25.0, 25.0],
            [25.0, 70.0],
            [0.0, 70.0],
        ];
        items.push(Item {
            loops: vec![l],
            count: 10,
            turns: Turns::Quarters,
            flips: false,
        });
        items.push(Item {
            loops: vec![round(22.0, 48)],
            count: 12,
            turns: Turns::None,
            flips: false,
        });
        items.push(Item {
            turns: Turns::Quarters,
            ..rect(64.0, 18.0, 14)
        });
        let star: Vec<P> = (0..10)
            .map(|k| {
                let (a, r) = (
                    std::f64::consts::TAU * k as f64 / 10.0,
                    if k % 2 == 0 { 38.0 } else { 16.0 },
                );
                [r * a.cos(), r * a.sin()]
            })
            .collect();
        items.push(Item {
            loops: vec![star],
            count: 8,
            turns: Turns::Any,
            flips: true,
        });
        let on = [sheet(2000.0, 300.0, 0)];
        let first = go(&items, &on, rules(3.0, 5.0, 0.0));
        let more = go(&items, &on, rules(3.0, 5.0, 0.4));
        assert!(first.left.iter().all(|l| *l == 0) && first.full[0] > 0.5);
        assert!(more.long[0] <= first.long[0]);
    }

    #[test]
    fn what_cannot_be_laid_out_is_said() {
        let n = go(
            &[rect(50.0, 50.0, 3), rect(10.0, 10.0, 1)],
            &[sheet(60.0, 40.0, 0)],
            rules(0.0, 0.0, 0.1),
        );
        assert_eq!((n.left.as_slice(), n.placed.len()), ([3, 0].as_slice(), 1));
        let r = rules(1.0, 1.0, 0.1);
        let bad = |i: &[Item], s: &[Sheet]| nest(i, s, &r, &|_| false).is_err();
        assert!(bad(&[], &[sheet(10.0, 10.0, 0)]));
        assert!(bad(&[rect(1.0, 1.0, 1)], &[]));
        assert!(bad(&[rect(1.0, 1.0, 1)], &[sheet(0.0, 10.0, 0)]));
        let open = Item {
            loops: vec![vec![[0.0, 0.0], [1.0, 0.0]]],
            ..rect(1.0, 1.0, 1)
        };
        assert!(bad(&[open], &[sheet(10.0, 10.0, 0)]));
    }
}
