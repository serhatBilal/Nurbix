//! Toolpaths for a tool that leans: along a surface with the tool square to it or as upright as
//! it can stay ([`follow`]), along walls with the tool's side ([`side`]), round an axis with the
//! tool pointing at it ([`round`]), and into holes from any side ([`holes`]).
//!
//! Along a surface the lines are where a value given over its triangles stays the same (a
//! coordinate, or one of a face's own parameters), as many as keep them a set distance apart on
//! the surface. At every place on them the tool leans the way asked for, or the nearest way to
//! it in which neither its end cuts into the part nor its shank and holder come near anything.
//! Which of the free ways is taken is chosen for a whole line at once: what is far from the way
//! asked for costs, and so does turning quickly, so the tool begins to lean before it has to.
//!
//! Every place is checked by the tool's own shape against the part ([`Keep`]), and moved off by
//! as much as it would cut in: a ball that does not fit a corner rests against both its sides.

use crate::cutter::{angle, slerp, square, unit, Body, Drum, Keep, Pose};
use crate::finish::{Cutter, DropCutter};
use crate::post::{Move, Program};
use crate::stock::Tool;
use crate::TriMesh;
use nurbix_nurbs::Vec3;
use rayon::prelude::*;
use std::collections::HashMap;

/// A place on a surface and the way out of the part there.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Touch {
    pub at: Vec3,
    pub n: Vec3,
}

/// A triangle of a surface to be followed: its corners, the way out at each, and the value whose
/// equal places are the lines.
#[derive(Clone, Copy, Debug)]
pub struct Facet {
    pub v: [Vec3; 3],
    pub n: [Vec3; 3],
    pub f: [f64; 3],
    /// Which face it is of.
    pub face: u32,
}

/// How the tool stands to the surface.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Stand {
    /// Square to it, leaning this far on the way it goes, and to its left (degrees).
    Square { lead: f64, tilt: f64 },
    /// Along the setup's own direction, and from there only as far as it has to.
    Upright,
}

/// What is asked of the paths.
#[derive(Clone, Debug)]
pub struct Ask {
    pub tool: Tool,
    pub stand: Stand,
    /// The setup's direction towards the spindle, and how far from it the tool may lean
    /// (degrees).
    pub up: Vec3,
    pub most: f64,
    /// A machine with one rotary axis: the tool stays square to this direction.
    pub hinge: Option<Vec3>,
    pub tolerance: f64,
    /// How near the shank and the holder may come to anything.
    pub room: f64,
    /// Rapid moves this far off everything.
    pub clearance: f64,
    pub feed: f64,
    pub plunge: f64,
    pub spindle: f64,
}

/// What the tool must not touch: the part, what holds it, and the material as it stands (for
/// moves that do not cut).
pub struct Around {
    pub part: Keep,
    pub held: Keep,
    pub now: Keep,
    /// A ball round all of it.
    pub mid: Vec3,
    pub radius: f64,
}

/// Paths, and how much of what was asked for no way of leaning reaches (mm of lines).
pub struct Paths {
    pub runs: Vec<Vec<Pose>>,
    pub missed: f64,
}

/// Where a level crosses a triangle: its number, the edges it goes in and out by, and where.
type Bit = (usize, [(u32, u32); 2], [Vec3; 2]);

/// The places where the facets' value is each of a row of levels, `apart` on the surface at
/// most, as runs of facets' numbers and places in them: `(level, run)`.
pub fn lines(facets: &[Facet], apart: f64) -> Vec<(f64, Vec<(usize, Vec3)>)> {
    let (mut lo, mut hi) = (f64::MAX, f64::MIN);
    for v in facets.iter().flat_map(|t| t.f) {
        lo = lo.min(v);
        hi = hi.max(v);
    }
    let span = hi - lo;
    if span.is_nan() || span <= 0.0 || apart.is_nan() || apart <= 0.0 {
        return Vec::new();
    }
    // how much the value grows over a millimetre of each facet
    let slope = |t: &Facet| {
        let (a, b) = (t.v[1] - t.v[0], t.v[2] - t.v[0]);
        let n = a.cross(b);
        let l2 = n.dot(n);
        if l2 < 1e-20 {
            return None;
        }
        let g = (b.cross(n) * (t.f[1] - t.f[0]) + n.cross(a) * (t.f[2] - t.f[0])) / l2;
        Some(g.length())
    };
    const BINS: usize = 1024;
    let bin = |v: f64| (((v - lo) / span * BINS as f64) as usize).min(BINS - 1);
    let slopes: Vec<Option<f64>> = facets.iter().map(slope).collect();
    let steepest = slopes.iter().flatten().fold(0.0f64, |a, b| a.max(*b));
    let mut least = vec![f64::MAX; BINS];
    for (t, s) in facets.iter().zip(&slopes) {
        let Some(s) = s else { continue };
        let (a, b) = (
            t.f.iter().copied().fold(f64::MAX, f64::min),
            t.f.iter().copied().fold(f64::MIN, f64::max),
        );
        for l in &mut least[bin(a)..=bin(b)] {
            // (a facet that lies along the levels itself would need endless ones)
            *l = l.min(s.max(0.1 * steepest));
        }
    }
    let mut levels = Vec::new();
    let mut at = lo;
    while at < hi {
        levels.push(at);
        let mut step = f64::MAX;
        for (k, l) in least.iter().enumerate().skip(bin(at)) {
            if lo + k as f64 / BINS as f64 * span > at + step {
                break;
            }
            if *l < f64::MAX {
                step = step.min(apart * l);
            }
        }
        at += step.min(span).max(1e-6 * span);
    }
    // (evenly, so that the last one is the edge)
    levels.push(hi);
    if let [.., a, b, _] = levels[..] {
        let n = levels.len();
        levels[n - 2] = 0.5 * (a.max(levels[n - 3]) + levels[n - 1]).max(b.min(levels[n - 1]));
    }
    // corners at one place are one corner, whatever face they are of
    let mut ids: HashMap<[i64; 3], u32> = HashMap::new();
    let corner: Vec<[u32; 3]> = (facets.iter())
        .map(|t| {
            t.v.map(|p| {
                let key = [p.x, p.y, p.z].map(|v| (v * 1e4).round() as i64);
                let n = ids.len() as u32;
                *ids.entry(key).or_insert(n)
            })
        })
        .collect();
    levels
        .into_par_iter()
        .flat_map_iter(|level| {
            // (never through a corner)
            let l = level.clamp(lo + 1e-7 * span, hi - 1e-7 * span) + 1.3e-9 * span;
            let mut bits: Vec<Bit> = Vec::new();
            for (k, t) in facets.iter().enumerate() {
                let over = t.f.map(|v| v > l);
                if over == [true; 3] || over == [false; 3] {
                    continue;
                }
                let mut ends = Vec::with_capacity(2);
                for (a, b) in [(0, 1), (1, 2), (2, 0)] {
                    if over[a] != over[b] {
                        let f = (l - t.f[a]) / (t.f[b] - t.f[a]);
                        let (p, q) = (corner[k][a], corner[k][b]);
                        ends.push(((p.min(q), p.max(q)), t.v[a] + (t.v[b] - t.v[a]) * f));
                    }
                }
                if let [a, b] = ends[..] {
                    bits.push((k, [a.0, b.0], [a.1, b.1]));
                }
            }
            let mut on: HashMap<(u32, u32), Vec<usize>> = HashMap::new();
            for (k, b) in bits.iter().enumerate() {
                on.entry(b.1[0]).or_default().push(k);
                on.entry(b.1[1]).or_default().push(k);
            }
            let mut used = vec![false; bits.len()];
            let mut out = Vec::new();
            // open runs from their ends first, then what closes
            let ends = |k: &usize| bits[*k].1.iter().any(|e| on[e].len() != 2);
            let first: Vec<usize> = (0..bits.len()).filter(ends).collect();
            for s in first.into_iter().chain(0..bits.len()) {
                if used[s] {
                    continue;
                }
                let enter =
                    usize::from(on[&bits[s].1[0]].len() == 2 && on[&bits[s].1[1]].len() != 2);
                let (mut k, mut from) = (s, enter);
                let mut run = vec![(s, bits[s].2[enter])];
                loop {
                    used[k] = true;
                    let edge = bits[k].1[1 - from];
                    run.push((k, bits[k].2[1 - from]));
                    let next = on[&edge].iter().find(|n| !used[**n]);
                    let Some(&n) = next.filter(|_| on[&edge].len() == 2) else {
                        break;
                    };
                    from = usize::from(bits[n].1[0] != edge);
                    k = n;
                }
                // (a place where one face ends and the next begins is a place of both)
                let mut row: Vec<(usize, Vec3)> = Vec::with_capacity(run.len() + 2);
                for (b, p) in run {
                    let facet = bits[b].0;
                    if let Some(l) = row.last().copied() {
                        if facets[l.0].face != facets[facet].face {
                            row.push((facet, l.1));
                        }
                    }
                    row.push((facet, p));
                }
                out.push((level, row));
            }
            out
        })
        .collect()
}

/// The tool touching the surface at `t`, pointing along `axis` and going along `way`.
pub fn place(body: &Drum, t: &Touch, axis: Vec3, way: Vec3) -> Pose {
    let (r, c) = (body.radius, body.corner);
    let flat = t.n - axis * t.n.dot(axis);
    // which side of the tool's end touches
    let side = if flat.length() > 1e-6 {
        unit(flat) * -1.0
    } else {
        let w = way - axis * way.dot(axis);
        if w.length() > 1e-9 {
            unit(w)
        } else {
            square(axis)
        }
    };
    Pose {
        at: t.at + t.n * c - side * (r - c) - axis * c,
        axis,
    }
}

impl Ask {
    /// The tool drawn off the part by as much as it cuts in; `None` where it does not come free
    /// within its own radius.
    fn rest(&self, body: &Body, keep: &Keep, mut pose: Pose) -> Option<Pose> {
        let bite = 0.3 * self.tolerance;
        let from = pose.at;
        for _ in 0..24 {
            let Some((off, p)) = keep.nearest(&body.cuts, &pose, -bite, false) else {
                return Some(pose);
            };
            let v = p - pose.at;
            let h = v.dot(pose.axis);
            let out = v - pose.axis * h;
            let r = out.length();
            let (_, g) = body.cuts.off(r, h);
            let dir = if r > 1e-9 {
                out * (g[0] / r)
            } else {
                Vec3::ZERO
            } + pose.axis * g[1];
            pose.at += dir * (off - 0.2 * bite);
            if (pose.at - from).length() > 1.5 * body.cuts.radius {
                return None;
            }
        }
        None
    }

    /// Whether the shank and the holder stand clear at `pose`.
    fn clear(&self, body: &Body, all: &Around, pose: &Pose) -> bool {
        let near = |keep: &Keep, d: &Option<Drum>| {
            d.is_some_and(|d| keep.nearest(&d, pose, self.room, true).is_some())
        };
        let cuts = Some(body.cuts);
        !near(&all.part, &body.holder)
            && !near(&all.part, &body.shank)
            && !near(&all.held, &body.holder)
            && !near(&all.held, &body.shank)
            && !near(&all.held, &cuts)
    }

    /// A run with places put in where the way between two of its own would cut into the part.
    fn mended(&self, body: &Body, all: &Around, run: Vec<Pose>) -> Vec<Pose> {
        let bite = 0.6 * self.tolerance;
        let mut out: Vec<Pose> = Vec::with_capacity(run.len());
        for b in run {
            if let Some(a) = out.last().copied() {
                let mut todo = vec![(a, b, 0)];
                while let Some((a, b, deep)) = todo.pop() {
                    let mid = a.between(&b, 0.5);
                    let cuts =
                        deep < 5 && all.part.nearest(&body.cuts, &mid, -bite, true).is_some();
                    match cuts.then(|| self.rest(body, &all.part, mid)).flatten() {
                        Some(m) => todo.extend([(m, b, deep + 1), (a, m, deep + 1)]),
                        None => out.push(b),
                    }
                }
            } else {
                out.push(b);
            }
        }
        out
    }

    fn may(&self, axis: Vec3) -> bool {
        angle(axis, self.up).to_degrees() <= self.most + 1e-6
    }

    /// The way asked for at `t` on the way along `way`: within what the machine leans.
    fn wish(&self, t: &Touch, way: Vec3) -> Vec3 {
        let mut a = match self.stand {
            Stand::Upright => self.up,
            Stand::Square { lead, tilt } => {
                let left = t.n.cross(way);
                unit(t.n + way * lead.to_radians().tan() + left * tilt.to_radians().tan())
            }
        };
        if let Some(h) = self.hinge {
            let flat = a - h * a.dot(h);
            a = if flat.length() > 1e-6 {
                unit(flat)
            } else {
                self.up
            };
        }
        let lean = angle(a, self.up).to_degrees();
        if lean > self.most {
            a = slerp(self.up, a, self.most / lean);
        }
        a
    }

    /// The ways round `wish` in the order of how far from it: the same places in a frame that
    /// goes with it, so that a way and the next place's way of the same number are near.
    fn ways(&self, wish: Vec3, way: Vec3) -> Vec<Vec3> {
        const RINGS: [f64; 12] = [
            3.0, 6.0, 10.0, 15.0, 21.0, 28.0, 36.0, 45.0, 55.0, 66.0, 78.0, 90.0,
        ];
        let mut out = vec![wish];
        if let Some(h) = self.hinge {
            let across = h.cross(wish);
            for r in RINGS {
                let (s, c) = r.to_radians().sin_cos();
                out.extend([1.0, -1.0].map(|k| wish * c + across * (s * k)));
            }
        } else {
            let e = match self.stand {
                Stand::Upright => Vec3::new(1.0, 0.0, 0.0),
                Stand::Square { .. } => way,
            };
            let e = e - wish * e.dot(wish);
            let e = if e.length() > 1e-3 {
                unit(e)
            } else {
                square(wish)
            };
            let f = wish.cross(e);
            for r in RINGS {
                let (s, c) = r.to_radians().sin_cos();
                let n = if r < 5.0 { 6 } else { 16 };
                out.extend((0..n).map(|k| {
                    let t = std::f64::consts::TAU * k as f64 / n as f64;
                    unit(wish * c + (e * t.cos() + f * t.sin()) * s)
                }));
            }
        }
        out.retain(|a| self.may(*a));
        out
    }
}

/// How far along a line the tool's lean evens out (mm).
const EVEN: f64 = 8.0;

/// Paths along `rows` of touches (each row a run; rows of one level or side by side follow each
/// other).
pub fn follow(rows: &[Vec<Touch>], ask: &Ask, all: &Around) -> Paths {
    let body = Body::new(&ask.tool);
    let done: Vec<(Vec<Vec<Pose>>, f64)> = (rows.par_iter())
        .map(|row| {
            nurbix_nurbs::work::checkpoint();
            one(row, ask, &body, all)
        })
        .collect();
    let missed = done.iter().map(|d| d.1).sum();
    Paths {
        runs: done
            .into_iter()
            .flat_map(|d| d.0)
            .filter(|r| r.len() > 1)
            .collect(),
        missed,
    }
}

/// More touches between two where the way of the tool's end bends, or its lean could: no
/// farther apart than `long`, no more than a few degrees between their ways out.
///
/// `run` is one of [`lines`]; `exact` puts a place near a facet onto the surface itself.
pub fn dense(
    run: &[(usize, Vec3)],
    facets: &[Facet],
    tool: &Tool,
    tol: f64,
    exact: &(dyn Fn(usize, Vec3) -> Option<Touch> + Sync),
) -> Vec<Touch> {
    // (without the surface itself: its triangles and the ways out at their corners)
    let rough = |f: usize, p: Vec3| {
        let t = &facets[f];
        let (a, b) = (t.v[1] - t.v[0], t.v[2] - t.v[0]);
        let n = a.cross(b);
        let l2 = n.dot(n).max(1e-30);
        let d = p - t.v[0];
        let (u, v) = (d.cross(b).dot(n) / l2, a.cross(d).dot(n) / l2);
        Touch {
            at: p,
            n: unit(t.n[0] * (1.0 - u - v) + t.n[1] * u + t.n[2] * v),
        }
    };
    let exact = |f: usize, p: Vec3| exact(f, p).unwrap_or_else(|| rough(f, p));
    let r = 0.5 * tool.diameter;
    let long = (0.4 * r).clamp(0.2, 2.0);
    let mut out = Vec::new();
    let Some(first) = run.first() else {
        return out;
    };
    out.push(exact(first.0, first.1));
    for w in run.windows(2) {
        let of = w[1].0;
        let b = exact(of, w[1].1);
        let a = out[out.len() - 1];
        let mut todo = vec![(a, b, 0)];
        while let Some((a, b, deep)) = todo.pop() {
            let gap = (b.at - a.at).length();
            let turn = angle(a.n, b.n);
            let mid = Touch {
                at: (a.at + b.at) * 0.5,
                n: slerp(a.n, b.n, 0.5),
            };
            let split = if deep >= 10 || gap < 1e-4 && turn < 0.05 {
                None
            } else if gap > long || turn > 0.12 {
                // (over an edge the tool's end rolls: the same place, the way between)
                Some(if turn > 0.12 && gap < 0.02 {
                    mid
                } else {
                    exact(of, mid.at)
                })
            } else if gap > 0.02 {
                let m = exact(of, mid.at);
                let centre = |t: &Touch| t.at + t.n * r;
                let (p, q, c) = (centre(&a), centre(&b), centre(&m));
                let d = q - p;
                let t = ((c - p).dot(d) / d.dot(d).max(1e-18)).clamp(0.0, 1.0);
                ((c - (p + d * t)).length() > 0.5 * tol).then_some(m)
            } else {
                None
            };
            match split {
                Some(m) => todo.extend([(m, b, deep + 1), (a, m, deep + 1)]),
                None => out.push(b),
            }
        }
    }
    out
}

/// One row: the runs of it the tool can follow, and how much of it it cannot.
fn one(row: &[Touch], ask: &Ask, body: &Body, all: &Around) -> (Vec<Vec<Pose>>, f64) {
    /// The ways kept at a place.
    const KEPT: usize = 20;
    let n = row.len();
    let way = |k: usize| {
        let (a, b) = (row[k.saturating_sub(1)], row[(k + 1).min(n - 1)]);
        let d = b.at - a.at;
        let flat = d - row[k].n * d.dot(row[k].n);
        if flat.length() > 1e-9 {
            unit(flat)
        } else {
            square(row[k].n)
        }
    };
    if n < 2 {
        return (Vec::new(), 0.0);
    }
    let stands = |k: usize, axis: Vec3| -> Option<Pose> {
        let p = place(&body.cuts, &row[k], axis, way(k));
        if !ask.clear(body, all, &p) {
            return None;
        }
        let q = ask.rest(body, &all.part, p)?;
        ((q.at - p.at).length() < 1e-9 || ask.clear(body, all, &q)).then_some(q)
    };
    // the free ways at every place, the nearest to the one asked for first
    let wishes: Vec<Vec3> = (0..n).map(|k| ask.wish(&row[k], way(k))).collect();
    let free: Vec<Vec<(Pose, f64)>> = (0..n)
        .map(|k| {
            let mut out: Vec<(Pose, f64)> = Vec::new();
            for a in ask.ways(wishes[k], way(k)) {
                if let Some(p) = stands(k, a) {
                    out.push((p, angle(a, wishes[k])));
                    if out.len() >= KEPT {
                        break;
                    }
                }
            }
            out
        })
        .collect();
    let gap: Vec<f64> = (0..n)
        .map(|k| {
            if k == 0 {
                0.0
            } else {
                (row[k].at - row[k - 1].at).length()
            }
        })
        .collect();
    let mut runs = Vec::new();
    let mut missed = 0.0;
    let mut k = 0;
    while k < n {
        if free[k].is_empty() {
            missed += gap[k];
            k += 1;
            continue;
        }
        let end = (k..n).find(|j| free[*j].is_empty()).unwrap_or(n);
        // the row of ways that leans and turns least in all
        let mut cost: Vec<Vec<(f64, usize)>> =
            vec![free[k].iter().map(|f| (f.1 * f.1, 0)).collect()];
        for j in k + 1..end {
            let ds = gap[j].max(0.05);
            // (the ways are some degrees apart: such a step is spread out over some way)
            let over = ds.max(0.5 * EVEN);
            let last = &cost[j - 1 - k];
            let step = |f: &(Pose, f64)| {
                let (best, from) = (free[j - 1].iter().zip(last))
                    .enumerate()
                    .map(|(i, (g, c))| {
                        let t = angle(g.0.axis, f.0.axis);
                        (c.0 + t * t * EVEN * EVEN / over, i)
                    })
                    .min_by(|a, b| a.0.total_cmp(&b.0))
                    .unwrap_or((0.0, 0));
                (best + f.1 * f.1 * ds, from)
            };
            cost.push(free[j].iter().map(step).collect());
        }
        let last = &cost[end - 1 - k];
        let mut at = (0..last.len())
            .min_by(|a, b| last[*a].0.total_cmp(&last[*b].0))
            .unwrap_or(0);
        let mut run = vec![free[end - 1][at].0; end - k];
        for j in (k..end).rev() {
            run[j - k] = free[j][at].0;
            at = cost[j - k][at].1;
        }
        // the steps between the ways smoothed out, over long stretches first, as far as the
        // tool stays free
        let along: Vec<f64> = (gap[k..end].iter())
            .scan(0.0, |s, g| {
                *s += g.max(0.01);
                Some(*s)
            })
            .collect();
        for stride in [32usize, 16, 8, 4, 2, 1] {
            for _ in 0..8 {
                let mut moved = false;
                for i in 0..run.len() {
                    let j = k + i;
                    let mut sum = Vec3::ZERO;
                    let mut span = 0.0;
                    let mut touch = |o: usize| {
                        let ds = (along[i] - along[o]).abs().max(0.01);
                        sum += run[o].axis * (EVEN * EVEN / ds);
                        span += 0.5 * ds;
                    };
                    if i > 0 {
                        touch(i.saturating_sub(stride));
                    }
                    if i + 1 < run.len() {
                        touch((i + stride).min(run.len() - 1));
                    }
                    let to = unit(sum + wishes[j] * span);
                    if angle(to, run[i].axis) < 1e-3 || !ask.may(to) {
                        continue;
                    }
                    if let Some(p) = stands(j, to) {
                        run[i] = p;
                        moved = true;
                    }
                }
                if !moved {
                    break;
                }
            }
        }
        runs.push(ask.mended(body, all, run));
        k = end;
    }
    (runs, missed)
}

/// The runs in the order that goes the shortest way between them, each either way round where
/// `turn` allows.
pub fn order(mut runs: Vec<Vec<Pose>>, turn: bool) -> Vec<Vec<Pose>> {
    let mut out: Vec<Vec<Pose>> = Vec::new();
    let mut left: Vec<usize> = (0..runs.len()).collect();
    while !left.is_empty() {
        let at = out.last().and_then(|r| r.last()).copied();
        let far = |p: &Pose| {
            at.map_or(0.0, |a| {
                (p.at - a.at).length() + 5.0 * angle(p.axis, a.axis)
            })
        };
        let (mut best, mut pick, mut back) = (f64::MAX, 0, false);
        for (i, r) in left.iter().enumerate() {
            let (a, b) = (&runs[*r][0], &runs[*r][runs[*r].len() - 1]);
            if far(a) < best {
                (best, pick, back) = (far(a), i, false);
            }
            if turn && far(b) < best {
                (best, pick, back) = (far(b), i, true);
            }
            if at.is_none() {
                break;
            }
        }
        let r = left.remove(pick);
        let mut run = std::mem::take(&mut runs[r]);
        if back {
            run.reverse();
        }
        out.push(run);
    }
    out
}

/// The runs joined to one program: over the part where the next one begins close by, else out
/// along the tool, across clear of everything, and in again.
pub fn program(
    runs: &[Vec<Pose>],
    ask: &Ask,
    all: &Around,
    near: f64,
    notes: Vec<String>,
) -> Result<Program, String> {
    let body = Body::new(&ask.tool);
    let mut moves: Vec<Move> = Vec::new();
    let put = |moves: &mut Vec<Move>, p: &Pose, feed: Option<f64>| {
        moves.push(Move::Lean {
            at: [p.at.x, p.at.y, p.at.z],
            axis: [p.axis.x, p.axis.y, p.axis.z],
            feed,
        });
    };
    // clear of the part, of what holds it and of the material as it was
    let free = |p: &Pose, room: f64| {
        let drums = [Some(body.cuts), body.shank, body.holder];
        let near = |d: &Drum| {
            [&all.now, &all.part, &all.held]
                .iter()
                .any(|k| k.nearest(d, p, room, true).is_some())
        };
        !drums.iter().flatten().any(near)
    };
    let room = ask.clearance.clamp(0.1, 2.0);
    // the least way out along the tool from which it stands free
    let out_of = |p: &Pose| -> Option<f64> {
        let far = away(p, all, ask);
        let mut s = room;
        while s < far {
            if free(&p.up(s), room) {
                return Some(s);
            }
            s *= 1.5;
        }
        free(&p.up(far), 0.0).then_some(far)
    };
    let across = |a: &Pose, b: &Pose, room: f64| {
        let n = (a.apart(b, body.long()) / 1.0).ceil().max(1.0) as usize;
        (0..=n).all(|k| free(&a.between(b, k as f64 / n as f64), room))
    };
    let mut at: Option<(Pose, f64)> = None;
    for run in runs {
        let (Some(first), Some(last)) = (run.first(), run.last()) else {
            continue;
        };
        nurbix_nurbs::work::checkpoint();
        if let Some((was, up)) = at {
            let gap = (first.at - was.at).length();
            // straight on over the part
            let direct = gap <= near && {
                let n = ((was.apart(first, body.long()) / 0.3).ceil() as usize).max(1);
                let way: Option<Vec<Pose>> = (1..n)
                    .map(|k| {
                        let p = was.between(first, k as f64 / n as f64);
                        let q = ask.rest(&body, &all.part, p)?;
                        ask.clear(&body, all, &q).then_some(q)
                    })
                    .collect();
                way.is_some_and(|way| {
                    way.iter().for_each(|p| put(&mut moves, p, Some(ask.feed)));
                    put(&mut moves, first, Some(ask.feed));
                    true
                })
            };
            if !direct {
                let down = out_of(first).ok_or("the tool cannot come to where it should cut")?;
                let (a, b) = (was.up(up), first.up(down));
                put(&mut moves, &a, None);
                if across(&a, &b, 0.5 * room) {
                    put(&mut moves, &b, None);
                } else {
                    for p in about(&was, first, all, ask) {
                        put(&mut moves, &p, None);
                    }
                    put(&mut moves, &b, None);
                }
                put(&mut moves, first, Some(ask.plunge));
            }
        } else {
            let down = out_of(first).ok_or("the tool cannot come to where it should cut")?;
            put(&mut moves, &first.up(over_all(first, all, ask)), None);
            put(&mut moves, &first.up(down), None);
            put(&mut moves, first, Some(ask.plunge));
        }
        for p in &run[1..] {
            put(&mut moves, p, Some(ask.feed));
        }
        let up = out_of(last).ok_or("the tool cannot get out from where it cuts")?;
        at = Some((*last, up));
    }
    let Some((last, _)) = at else {
        return Err("nothing to cut".into());
    };
    put(&mut moves, &last.up(over_all(&last, all, ask)), None);
    Ok(Program {
        notes,
        spindle: ask.spindle,
        moves,
    })
}

/// How far out of everything stands a ball the tool is clear of.
fn ball(all: &Around, ask: &Ask) -> f64 {
    all.radius + 0.5 * ask.tool.holder.max(ask.tool.diameter) + ask.clearance
}

/// How far the tool goes back along itself to be out of that ball.
fn away(p: &Pose, all: &Around, ask: &Ask) -> f64 {
    let r = ball(all, ask);
    let o = p.at - all.mid;
    let along = o.dot(p.axis);
    let off = (r * r - (o.dot(o) - along * along)).max(0.0).sqrt();
    (off - along).max(0.0)
}

/// How far back along itself the tool is over everything: out of the half of space that ball is
/// in, seen along the tool. From there it may go sideways as it stands.
fn over_all(p: &Pose, all: &Around, ask: &Ask) -> f64 {
    (ball(all, ask) - (p.at - all.mid).dot(p.axis)).max(0.0)
}

/// The way from over `a` to over `b` round everything: back along the tool, sideways over the
/// middle, round it with the tool always pointing at it, and the same way in again.
fn about(a: &Pose, b: &Pose, all: &Around, ask: &Ask) -> Vec<Pose> {
    let (p, q) = (a.up(over_all(a, all, ask)), b.up(over_all(b, all, ask)));
    let turn = angle(p.axis, q.axis);
    let r = ball(all, ask);
    let mut out = vec![p];
    if turn > 1e-6 {
        let n = ((turn / 0.1).ceil() as usize).max(1);
        // (a machine with one axis turns about that one, whatever the two ends are)
        let own = ask
            .hinge
            .map(|h| (h, p.axis.cross(q.axis).dot(h).atan2(p.axis.dot(q.axis))));
        out.extend((0..=n).map(|k| {
            let f = k as f64 / n as f64;
            let axis = match own {
                Some((h, t)) => {
                    let (s, c) = (t * f).sin_cos();
                    unit(p.axis * c + h.cross(p.axis) * s + h * (h.dot(p.axis) * (1.0 - c)))
                }
                None => slerp(p.axis, q.axis, f),
            };
            // (the chord between two of them stays out of the ball too)
            let r = if k == 0 || k == n { r } else { 1.002 * r };
            Pose {
                at: all.mid + axis * r,
                axis,
            }
        }));
    }
    out.push(q);
    out
}

/// The cutter a drop onto the part is worked out with.
pub fn cutter(tool: &Tool) -> Option<(Cutter, f64)> {
    match tool.shape {
        crate::stock::Shape::Flat => Some((Cutter::Flat, 0.0)),
        crate::stock::Shape::Ball => Some((Cutter::Ball, 0.0)),
        crate::stock::Shape::Bull(c) => Some((Cutter::Bull, c)),
        crate::stock::Shape::Point(_) => None,
    }
}

/// An axis the work turns about: a place on it, its direction, and the direction the tool
/// points along with the work unturned.
#[derive(Clone, Copy, Debug)]
pub struct Spin {
    pub o: Vec3,
    pub along: Vec3,
    pub zero: Vec3,
}

impl Spin {
    fn out(&self, t: f64) -> Vec3 {
        let across = self.along.cross(self.zero);
        self.zero * t.cos() + across * t.sin()
    }

    fn pose(&self, s: f64, t: f64, r: f64) -> Pose {
        let axis = self.out(t);
        Pose {
            at: self.o + self.along * s + axis * r,
            axis,
        }
    }

    /// How far along the axis a mesh reaches, and how far from it.
    pub fn reach(&self, m: &TriMesh) -> Option<([f64; 2], f64)> {
        let mut out = None::<([f64; 2], f64)>;
        for t in &m.triangles {
            for k in t {
                let v = m.vertices[*k as usize] - self.o;
                let s = v.dot(self.along);
                let r = (v - self.along * s).length();
                let (l, q) = out.unwrap_or(([s, s], r));
                out = Some(([l[0].min(s), l[1].max(s)], q.max(r)));
            }
        }
        out
    }
}

/// How the tool goes round.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Going {
    /// Lines along the axis, the work turned between them.
    Along,
    /// Round and round, a little farther along with every turn.
    Round,
}

/// What is asked of a round path.
#[derive(Clone, Copy, Debug)]
pub struct Turns {
    pub going: Going,
    /// From where to where along the axis.
    pub from: f64,
    pub to: f64,
    /// No nearer to the axis than this.
    pub core: f64,
    /// Lines this far apart (mm), at the outside.
    pub apart: f64,
    /// Down in steps this deep until the part, this much left on it; `None`: once, along the
    /// part.
    pub depth: Option<(f64, f64)>,
}

/// The lowest the tool's tip comes to the axis over a mesh that is turned under it.
struct Under {
    drops: Vec<Option<DropCutter>>,
    core: f64,
    more: f64,
}

impl Under {
    /// The mesh at each of the turns `at`; the tool wider by `more` all round.
    fn new(
        m: &TriMesh,
        spin: &Spin,
        tool: &Tool,
        at: &[f64],
        core: f64,
        more: f64,
    ) -> Option<Under> {
        let (cutter, corner) = cutter(tool)?;
        let r = 0.5 * tool.diameter + more;
        let local: Vec<[f64; 3]> = (m.vertices.iter())
            .map(|v| {
                let v = *v - spin.o;
                let across = spin.along.cross(spin.zero);
                [v.dot(spin.along), v.dot(across), v.dot(spin.zero)]
            })
            .collect();
        let drops = (at.par_iter())
            .map(|t| {
                let (s, c) = t.sin_cos();
                // (the work turned so that the tool comes straight down)
                let turned: Vec<Vec3> = (local.iter())
                    .map(|p| Vec3::new(p[0], p[1] * c - p[2] * s, p[1] * s + p[2] * c))
                    .collect();
                let mut strip = TriMesh::default();
                for t in &m.triangles {
                    let v = t.map(|k| turned[k as usize]);
                    let (lo, hi) = v
                        .iter()
                        .fold((f64::MAX, f64::MIN), |a, p| (a.0.min(p.y), a.1.max(p.y)));
                    let top = v.iter().map(|p| p.z).fold(f64::MIN, f64::max);
                    if lo > r || hi < -r || top < core {
                        continue;
                    }
                    let n = strip.vertices.len() as u32;
                    strip.vertices.extend(v);
                    strip.triangles.push([n, n + 1, n + 2]);
                }
                if strip.triangles.is_empty() {
                    return None;
                }
                let mut d = DropCutter::new(&strip, cutter, r).with_corner(corner + more);
                d.floor = core - more;
                Some(d)
            })
            .collect();
        Some(Under { drops, core, more })
    }

    /// The least radius of the tip at the turn number `k` and the place `s`.
    fn at(&self, k: usize, s: f64) -> f64 {
        let h = self.drops[k]
            .as_ref()
            .map_or(self.core, |d| d.height(s, 0.0) + self.more);
        h.max(self.core)
    }
}

/// Paths round an axis, the tool always pointing at it.
/// `exact` gives the place of the part's own surface next to one of its triangles.
pub fn round(
    (part, exact): (&TriMesh, &(dyn Fn(Vec3) -> Option<Touch> + Sync)),
    now: &TriMesh,
    spin: &Spin,
    turns: &Turns,
    ask: &Ask,
    all: &Around,
) -> Result<Vec<Vec<Pose>>, String> {
    use std::f64::consts::TAU;
    let body = Body::new(&ask.tool);
    let mill = "the tool does not mill";
    let (_, wide) = spin
        .reach(now)
        .ok_or("there is no material round the axis")?;
    let (_, own) = spin.reach(part).ok_or("nothing to machine")?;
    let r = 0.5 * ask.tool.diameter;
    let (from, to) = (turns.from.min(turns.to), turns.from.max(turns.to));
    let long = to - from;
    if long.is_nan() || long <= 1e-6 {
        return Err("there is nothing between the two ends".into());
    }
    let tol = ask.tolerance;
    let mut runs: Vec<Vec<Pose>> = Vec::new();
    if let Some((down, leave)) = turns.depth {
        let step = turns.apart.clamp(0.02 * r, 2.0 * r);
        let n = ((TAU * wide / step).ceil() as usize).clamp(18, 3600);
        let at: Vec<f64> = (0..n).map(|k| TAU * k as f64 / n as f64).collect();
        let m = ((long / (0.25 * r).clamp(0.2, 2.0)).ceil() as usize).clamp(1, 20_000);
        let s = |i: usize| from + long * i as f64 / m as f64;
        let least = Under::new(part, spin, &ask.tool, &at, turns.core, leave).ok_or(mill)?;
        let stands = Under::new(now, spin, &ask.tool, &at, turns.core, 0.0).ok_or(mill)?;
        let table = |u: &Under| -> Vec<Vec<f64>> {
            (0..n)
                .into_par_iter()
                .map(|k| (0..=m).map(|i| u.at(k, s(i))).collect())
                .collect()
        };
        let (least, stands) = (table(&least), table(&stands));
        let bottom = least.iter().flatten().copied().fold(f64::MAX, f64::min);
        let down = down.max(0.01);
        let mut level = wide;
        while level > bottom + 1e-6 {
            let above = level;
            level = (level - down).max(bottom);
            // lines as far apart at this depth as at the outside
            let every = ((wide / above.max(1e-3)).floor() as usize).clamp(1, (n / 18).max(1));
            let mut way = false;
            for k in (0..n).step_by(every) {
                let tip = |i: usize| least[k][i].max(level);
                // (what the levels before this one left)
                let need = |i: usize| tip(i) < stands[k][i].min(least[k][i].max(above)) - 0.02;
                let mut i = 0;
                let mut rows = Vec::new();
                while i <= m {
                    if !need(i) {
                        i += 1;
                        continue;
                    }
                    let end = (i..=m).find(|j| !need(*j)).unwrap_or(m + 1);
                    let (a, b) = (i.saturating_sub(1), end.min(m));
                    rows.push(
                        (a..=b)
                            .map(|i| spin.pose(s(i), at[k], tip(i)))
                            .collect::<Vec<_>>(),
                    );
                    i = end;
                }
                if way {
                    rows.reverse();
                    rows.iter_mut().for_each(|r| r.reverse());
                }
                way = !way;
                runs.extend(rows);
            }
        }
    } else {
        let apart = turns.apart.max(0.005);
        match turns.going {
            Going::Along => {
                let n = ((TAU * own.max(turns.core).max(1e-3) / apart).ceil() as usize)
                    .clamp(6, 20_000);
                let at: Vec<f64> = (0..n).map(|k| TAU * k as f64 / n as f64).collect();
                let least = Under::new(part, spin, &ask.tool, &at, turns.core, 0.0).ok_or(mill)?;
                let m = ((long / (0.25 * r).clamp(0.1, 2.0)).ceil() as usize).clamp(1, 20_000);
                let rows: Vec<Vec<Pose>> = (0..n)
                    .into_par_iter()
                    .map(|k| {
                        let s = |i: usize| from + long * i as f64 / m as f64;
                        let mut row: Vec<Pose> = (0..=m)
                            .map(|i| spin.pose(s(i), at[k], least.at(k, s(i))))
                            .collect();
                        if k % 2 == 1 {
                            row.reverse();
                        }
                        row
                    })
                    .collect();
                runs.extend(rows);
            }
            Going::Round => {
                // so many places a turn that a chord is next to nothing: what goes round evenly is
                // one line of the machine's then
                let fine = (0.4 * tol / own.max(1e-3))
                    .sqrt()
                    .min(0.5 * r / own.max(1e-3));
                let n = ((TAU / fine).ceil() as usize).clamp(36, 7200);
                let at: Vec<f64> = (0..n).map(|k| TAU * k as f64 / n as f64).collect();
                let least = Under::new(part, spin, &ask.tool, &at, turns.core, 0.0).ok_or(mill)?;
                let rounds = (long / apart).ceil().max(1.0);
                // a whole turn at either end, the screw between them
                let steps = ((rounds + 2.0) * n as f64) as usize;
                let run: Vec<Pose> = (0..=steps)
                    .into_par_iter()
                    .map(|i| {
                        let t = i as f64 / n as f64 - 1.0;
                        let s = from + long * (t / rounds).clamp(0.0, 1.0);
                        spin.pose(s, TAU * (i as f64 / n as f64), least.at(i % n, s))
                    })
                    .collect();
                runs.push(run);
            }
        }
    }
    // where the tool touches a triangle it is to touch the surface the triangle stands for
    let onto = |p: Pose| -> Pose {
        let mut p = p;
        for _ in 0..3 {
            let Some((off, at)) = all.part.nearest(&body.cuts, &p, 0.05, false) else {
                break;
            };
            let Some(t) = exact(at).filter(|t| t.n.dot(p.axis) > 0.3) else {
                break;
            };
            let up = ((t.at - at).dot(t.n) - off) / t.n.dot(p.axis);
            if up.abs() > 0.05 {
                break;
            }
            p = p.up(up);
            if up.abs() < 1e-4 {
                break;
            }
        }
        p
    };
    let finish = turns.depth.is_none();
    // between two places the part may stand higher: over it
    let runs: Vec<Vec<Pose>> = (runs.into_par_iter())
        .map(|run| {
            nurbix_nurbs::work::checkpoint();
            let mut out: Vec<Pose> = Vec::with_capacity(run.len());
            for p in run {
                let p = if finish { onto(p) } else { p };
                if let Some(a) = out.last().copied() {
                    over(&body, &all.part, (a, p), tol, 0, &mut out);
                }
                out.push(p);
            }
            thin(out, if finish { 0.04 * tol } else { 0.2 * tol })
        })
        .collect();
    if runs.is_empty() {
        return Err("no material is left to cut".into());
    }
    Ok(runs)
}

/// Places between two at which the tool would cut into the part, lifted off it along the tool.
fn over(
    body: &Body,
    keep: &Keep,
    (a, b): (Pose, Pose),
    tol: f64,
    deep: usize,
    out: &mut Vec<Pose>,
) {
    if deep > 7 || a.apart(&b, 0.0) < 0.2 * tol {
        return;
    }
    let mut mid = a.between(&b, 0.5);
    let mut lifted = false;
    for _ in 0..60 {
        let Some((off, _)) = keep.nearest(&body.cuts, &mid, -tol, false) else {
            break;
        };
        mid = mid.up(-off);
        lifted = true;
    }
    if lifted || deep < 1 {
        over(body, keep, (a, mid), tol, deep + 1, out);
        if lifted {
            out.push(mid);
        }
        over(body, keep, (mid, b), tol, deep + 1, out);
    }
}

/// A run without the places the way between their neighbours goes through anyway.
pub fn thin(run: Vec<Pose>, tol: f64) -> Vec<Pose> {
    if run.len() < 3 {
        return run;
    }
    let mut out = vec![run[0]];
    let mut a = 0;
    while a + 1 < run.len() {
        // as far as every place left out lies on the way
        let fits = |b: usize| {
            (a + 1..b).all(|k| {
                let d = run[b].at - run[a].at;
                let l2 = d.dot(d);
                let f = if l2 > 1e-18 {
                    ((run[k].at - run[a].at).dot(d) / l2).clamp(0.0, 1.0)
                } else {
                    (k - a) as f64 / (b - a) as f64
                };
                let p = run[a].between(&run[b], f);
                (p.at - run[k].at).length() <= tol && angle(p.axis, run[k].axis) < 1e-3
            })
        };
        let mut b = a + 1;
        let mut step = 1;
        while b + step < run.len() && step <= 64 && fits(b + step) {
            b += step;
            step *= 2;
        }
        while step > 1 {
            step /= 2;
            if b + step < run.len() && fits(b + step) {
                b += step;
            }
        }
        out.push(run[b]);
        a = b;
    }
    out
}

/// A straight line of a wall from its lower to its upper edge, and the ways out at both.
#[derive(Clone, Copy, Debug)]
pub struct Ruling {
    pub low: Touch,
    pub high: Touch,
}

/// The tool's side along walls made of straight lines: `walls` are runs of them, one after
/// another round the part; `past` how far the tip goes below the lower edge, `leave` what stays
/// on the wall, `down` how deep a pass goes (0: the whole wall at once).
pub fn side(
    walls: &[Vec<Ruling>],
    (past, leave, down): (f64, f64, f64),
    ask: &Ask,
    all: &Around,
) -> Paths {
    let body = Body::new(&ask.tool);
    let (r, c) = (body.cuts.radius + leave, body.cuts.corner);
    // walls whose ends meet are one run
    let mut left: Vec<Vec<Ruling>> = walls.iter().filter(|w| w.len() > 1).cloned().collect();
    let mut chains: Vec<Vec<Ruling>> = Vec::new();
    while let Some(mut run) = left.pop() {
        loop {
            let near = |a: &Ruling, b: &Ruling| {
                (a.low.at - b.low.at)
                    .length()
                    .min((a.high.at - b.high.at).length())
                    < 0.05
            };
            let (first, last) = (run[0], run[run.len() - 1]);
            let Some((k, how)) = left.iter().enumerate().find_map(|(k, w)| {
                let (a, b) = (&w[0], &w[w.len() - 1]);
                let how = [
                    near(&last, a),
                    near(&last, b),
                    near(&first, b),
                    near(&first, a),
                ];
                how.iter().position(|h| *h).map(|h| (k, h))
            }) else {
                break;
            };
            let mut w = left.swap_remove(k);
            if how == 1 || how == 3 {
                w.reverse();
            }
            if how < 2 {
                run.extend(w);
            } else {
                w.extend(run);
                run = w;
            }
        }
        chains.push(run);
    }
    let stand = |q: &Ruling| {
        let (a, b) = (q.low.at + q.low.n * r, q.high.at + q.high.n * r);
        let d = b - a;
        let axis = if d.length() > 1e-6 { unit(d) } else { ask.up };
        Pose {
            at: a - axis * (c + past),
            axis,
        }
    };
    let done: Vec<(Vec<Vec<Pose>>, f64)> = (chains.par_iter())
        .map(|chain| {
            // more places between, round the corners too
            let mut row: Vec<Ruling> = vec![chain[0]];
            let mix = |a: &Touch, b: &Touch| Touch {
                at: (a.at + b.at) * 0.5,
                n: slerp(a.n, b.n, 0.5),
            };
            for q in &chain[1..] {
                let mut todo = vec![(row[row.len() - 1], *q, 0)];
                while let Some((a, b, deep)) = todo.pop() {
                    let (p, s) = (stand(&a), stand(&b));
                    let far = p.apart(&s, body.long());
                    let turn = angle(a.low.n, b.low.n).max(angle(a.high.n, b.high.n));
                    if deep < 10 && (far > 2.0 || turn > 0.12) {
                        let m = Ruling {
                            low: mix(&a.low, &b.low),
                            high: mix(&a.high, &b.high),
                        };
                        todo.extend([(m, b, deep + 1), (a, m, deep + 1)]);
                    } else {
                        row.push(b);
                    }
                }
            }
            // the part to the right of the way: the tool cuts downwards into the material
            let mid = row.len() / 2;
            let (p, q) = (stand(&row[mid.saturating_sub(1)]), stand(&row[mid]));
            if p.axis.cross(q.at - p.at).dot(row[mid].low.n) < 0.0 {
                row.reverse();
            }
            let tall = (row.iter())
                .map(|q| (q.high.at - q.low.at).length())
                .fold(0.0, f64::max);
            let passes = if down > 0.0 {
                (tall / down).ceil().max(1.0) as usize
            } else {
                1
            };
            let mut runs = Vec::new();
            let mut missed = 0.0;
            for k in (0..passes).rev() {
                let mut run: Vec<Pose> = Vec::new();
                let mut was = None::<Vec3>;
                for q in &row {
                    let p = stand(q).up(k as f64 * down.max(0.0));
                    let free = (ask.may(p.axis))
                        .then(|| ask.rest(&body, &all.part, p))
                        .flatten()
                        .filter(|p| ask.clear(&body, all, p));
                    match free {
                        // (in a corner the tool stands still while its wall goes on)
                        Some(p) => {
                            if run.last().is_none_or(|l| l.apart(&p, body.long()) > 1e-3) {
                                run.push(p);
                            }
                        }
                        None => {
                            missed += was.map_or(0.0, |w| (q.low.at - w).length());
                            runs.push(std::mem::take(&mut run));
                        }
                    }
                    was = Some(q.low.at);
                }
                runs.push(run);
            }
            let whole = runs.into_iter().filter(|r| r.len() > 1);
            (whole.map(|r| ask.mended(&body, all, r)).collect(), missed)
        })
        .collect();
    Paths {
        missed: done.iter().map(|d| d.1).sum(),
        runs: done.into_iter().flat_map(|d| d.0).collect(),
    }
}

/// A hole to be drilled from outside: where it begins, the way out of it, how deep the tip goes.
#[derive(Clone, Copy, Debug)]
pub struct Bore {
    pub mouth: Vec3,
    pub out: Vec3,
    pub deep: f64,
}

/// Holes drilled one after another, each along its own direction: in from `above` over its
/// mouth, `peck` at a time (0: at once).
pub fn holes(
    bores: &[Bore],
    (above, peck, dwell): (f64, f64, f64),
    ask: &Ask,
    all: &Around,
    notes: Vec<String>,
) -> Result<Program, String> {
    let body = Body::new(&ask.tool);
    let mut moves = Vec::new();
    let mut left: Vec<Bore> = bores.to_vec();
    let mut at = None::<Pose>;
    while !left.is_empty() {
        let pose = |b: &Bore| Pose {
            at: b.mouth,
            axis: b.out,
        };
        let far = |b: &Bore| {
            at.map_or(0.0, |a: Pose| {
                (b.mouth - a.at).length() + 30.0 * angle(a.axis, b.out)
            })
        };
        let next = (0..left.len()).min_by(|a, b| far(&left[*a]).total_cmp(&far(&left[*b])));
        let b = left.swap_remove(next.unwrap_or(0));
        let p = pose(&b);
        let bottom = p.up(-b.deep);
        if !ask.may(b.out) {
            return Err("a hole leans farther than the tool may".into());
        }
        if !ask.clear(&body, all, &bottom) {
            return Err(
                "the holder does not come near enough to a hole: the tool has to stick out farther"
                    .into(),
            );
        }
        let mut put = |p: &Pose, feed: Option<f64>| {
            moves.push(Move::Lean {
                at: [p.at.x, p.at.y, p.at.z],
                axis: [p.axis.x, p.axis.y, p.axis.z],
                feed,
            });
        };
        match &at {
            Some(a) => about(a, &p, all, ask).iter().for_each(|p| put(p, None)),
            None => put(&p.up(over_all(&p, all, ask)), None),
        }
        // (what stands over the hole still is drilled through)
        let above = above.max(0.1);
        let mut over = 0.0;
        let far = away(&p, all, ask);
        while over + above < far
            && (all
                .now
                .nearest(&body.cuts, &p.up(over + above), 0.5 * above, true))
            .is_some()
        {
            over += 0.5 * above;
        }
        let start = p.up(over + above);
        put(&start, None);
        if peck > 0.0 {
            let mut deep = -over;
            let mut fresh = true;
            while deep < b.deep - 1e-6 {
                let to = (deep + peck).min(b.deep);
                if !std::mem::take(&mut fresh) {
                    put(&p.up(0.5 - deep), None);
                }
                put(&p.up(-to), Some(ask.feed));
                deep = to;
                if deep < b.deep - 1e-6 {
                    put(&start, None);
                }
            }
        } else {
            put(&bottom, Some(ask.feed));
        }
        if dwell > 0.0 {
            moves.push(Move::Dwell(dwell));
        }
        moves.push(Move::Lean {
            at: [start.at.x, start.at.y, start.at.z],
            axis: [p.axis.x, p.axis.y, p.axis.z],
            feed: None,
        });
        at = Some(start);
    }
    if let Some(a) = at {
        let end = a.up(over_all(&a, all, ask));
        moves.push(Move::Lean {
            at: [end.at.x, end.at.y, end.at.z],
            axis: [end.axis.x, end.axis.y, end.axis.z],
            feed: None,
        });
    }
    if moves.is_empty() {
        return Err("no hole to drill".into());
    }
    Ok(Program {
        notes,
        spindle: ask.spindle,
        moves,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::carve::{material, Bed, Carve};
    use crate::setup::Side;
    use crate::shapes::cuboid;
    use crate::stock::{Report, Shape, Stock};

    fn tool(shape: Shape, diameter: f64) -> Tool {
        Tool {
            shape,
            diameter,
            flute: 3.0 * diameter,
            reach: 5.0 * diameter,
            holder: 4.0 * diameter,
        }
    }

    fn ask(tool: Tool, stand: Stand) -> Ask {
        Ask {
            tool,
            stand,
            up: Vec3::new(0.0, 0.0, 1.0),
            most: 110.0,
            hinge: None,
            tolerance: 0.01,
            room: 0.5,
            clearance: 2.0,
            feed: 800.0,
            plunge: 300.0,
            spindle: 8000.0,
        }
    }

    fn around(part: &TriMesh, now: &TriMesh) -> Around {
        let (lo, hi) = now.bounds().unwrap();
        Around {
            part: Keep::new(part),
            held: Keep::new(&TriMesh::default()),
            now: Keep::new(now),
            mid: (lo + hi) * 0.5,
            radius: 0.5 * (hi - lo).length(),
        }
    }

    /// A dome: half a ball of radius `r` on a cylinder's end at the height `h`.
    fn dome(r: f64, h: f64) -> (TriMesh, usize) {
        let (n, m) = (96, 24);
        let mut t = TriMesh::default();
        let at = |i: usize, j: usize| (j * n + i % n) as u32;
        for j in 0..m {
            let up = std::f64::consts::FRAC_PI_2 * j as f64 / m as f64;
            for i in 0..n {
                let a = std::f64::consts::TAU * i as f64 / n as f64;
                let (c, z) = (r * up.cos(), h + r * up.sin());
                t.vertices.push(Vec3::new(c * a.cos(), c * a.sin(), z));
            }
        }
        let top = t.vertices.len() as u32;
        t.vertices.push(Vec3::new(0.0, 0.0, h + r));
        for j in 0..m - 1 {
            for i in 0..n {
                t.triangles.push([at(i, j), at(i + 1, j), at(i + 1, j + 1)]);
                t.triangles.push([at(i, j), at(i + 1, j + 1), at(i, j + 1)]);
            }
        }
        for i in 0..n {
            t.triangles.push([at(i, m - 1), at(i + 1, m - 1), top]);
        }
        let own = t.triangles.len();
        // down to the floor and closed
        let low = t.vertices.len() as u32;
        for i in 0..n {
            let v = t.vertices[i];
            t.vertices.push(Vec3::new(v.x, v.y, 0.0));
        }
        let mid = t.vertices.len() as u32;
        t.vertices.push(Vec3::ZERO);
        for i in 0..n as u32 {
            let k = (i + 1) % n as u32;
            t.triangles.push([low + i, low + k, k]);
            t.triangles.push([low + i, k, i]);
            t.triangles.push([low + k, low + i, mid]);
        }
        (t, own)
    }

    fn facets(
        m: &TriMesh,
        n: usize,
        f: impl Fn(Vec3) -> f64,
        out: impl Fn(Vec3) -> Vec3,
    ) -> Vec<Facet> {
        (0..n)
            .map(|t| {
                let v = m.triangle_vertices(t);
                Facet {
                    v,
                    n: v.map(&out),
                    f: v.map(&f),
                    face: 0,
                }
            })
            .collect()
    }

    fn grid(blank: &TriMesh, cell: f64) -> Carve {
        let (lo, hi) = blank.bounds().unwrap();
        let mut s = Stock::block(
            [lo.x - 1.0, lo.y - 1.0],
            [hi.x + 1.0, hi.y + 1.0],
            lo.z,
            hi.z,
            0.25,
        );
        s.z = s.tops(blank, lo.z);
        let side = Side::new(
            Vec3::ZERO,
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 0.0, 1.0),
        )
        .unwrap();
        material(&side, &s, None, &[], &[], (cell, 6_000_000)).unwrap()
    }

    fn clean(r: &Report) -> bool {
        r.gouges + r.rapid_hits + r.shank_hits + r.holder_hits + r.fixture_hits == 0
    }

    #[test]
    fn a_dome_is_followed_with_the_tool_square_to_it() {
        let (part, own) = dome(20.0, 6.0);
        let mut blank = dome(20.6, 6.0).0;
        blank.vertices.iter_mut().for_each(|v| v.z = v.z.max(0.0));
        let c = Vec3::new(0.0, 0.0, 6.0);
        let f = facets(&part, own, |p| p.z, |p| unit(p - c));
        let rows = lines(&f, 1.0);
        // every level a closed ring, no two more than 1 apart on the dome
        assert!(rows.len() > 28 && rows.len() < 40, "{}", rows.len());
        let exact = |_: usize, p: Vec3| {
            let n = unit(p - c);
            Some(Touch {
                at: c + n * 20.0,
                n,
            })
        };
        for (shape, stand) in [
            (
                Shape::Ball,
                Stand::Square {
                    lead: 0.0,
                    tilt: 0.0,
                },
            ),
            (Shape::Ball, Stand::Upright),
            (
                Shape::Bull(1.0),
                Stand::Square {
                    lead: 5.0,
                    tilt: 0.0,
                },
            ),
        ] {
            let ask = ask(tool(shape, 6.0), stand);
            let rows: Vec<Vec<Touch>> = (rows.iter())
                .map(|r| dense(&r.1, &f, &ask.tool, 0.01, &exact))
                .collect();
            let mut now = grid(&blank, 0.4);
            let all = around(&part, &now.mesh());
            let paths = follow(&rows, &ask, &all);
            assert!(
                paths.missed < 1.0,
                "{shape:?} {stand:?} missed {}",
                paths.missed
            );
            let prog = program(&order(paths.runs, true), &ask, &all, 3.0, Vec::new()).unwrap();
            let bed = Bed::new(&part, &TriMesh::default());
            let r = bed.run(&mut now, &prog, &ask.tool, 0.02);
            assert!(clean(&r), "{shape:?} {stand:?} {r:?}");
            // what is left over the dome: a line's scallop and the grid's own coarseness
            let worst = (0..400)
                .map(|k| {
                    let (a, b) = (k as f64 * 2.4, 0.15 + 1.35 * (k as f64 / 400.0));
                    let n = Vec3::new(b.cos() * a.cos(), b.cos() * a.sin(), b.sin());
                    -now.at(c + n * 20.0)
                })
                .fold(f64::MIN, f64::max);
            assert!(worst < 0.12, "{shape:?} {stand:?}: {worst} stands over it");
        }
    }

    #[test]
    fn the_tool_leans_away_from_a_wall_its_holder_would_hit() {
        // a floor beside a wall 40 high: a short tool upright would drive its holder into it
        let mut part = cuboid(40.0, 40.0, 5.0);
        let mut wall = cuboid(10.0, 40.0, 45.0);
        wall.vertices.iter_mut().for_each(|v| v.x -= 10.0);
        part.append(&wall);
        let up = Vec3::new(0.0, 0.0, 1.0);
        let row: Vec<Touch> = (0..60)
            .map(|k| Touch {
                at: Vec3::new(36.0 - 0.55 * k as f64, 20.0, 5.0),
                n: up,
            })
            .collect();
        let ask = ask(tool(Shape::Ball, 6.0), Stand::Upright);
        let all = around(&part, &part);
        let paths = follow(&[row], &ask, &all);
        assert!(
            paths.missed == 0.0 && paths.runs.len() == 1,
            "{}",
            paths.missed
        );
        let run = &paths.runs[0];
        let body = Body::new(&ask.tool);
        let lean = |p: &Pose| angle(p.axis, up).to_degrees();
        // far off upright, near the wall leaning from it, little by little
        assert!(
            lean(&run[0]) < 1.0 && lean(&run[run.len() - 1]) > 10.0,
            "{}",
            lean(&run[run.len() - 1])
        );
        assert!(run[run.len() - 1].axis.x > 0.1);
        for w in run.windows(2) {
            assert!(angle(w[0].axis, w[1].axis).to_degrees() < 4.0);
            assert!(all.part.free(&body, &w[1], 0.01, 0.4), "{:?}", w[1]);
        }
    }

    #[test]
    fn a_square_bar_is_turned_out_of_a_round_one() {
        // the axis along X; the part 14 square and 30 long, the bar 24 thick
        let mut part = cuboid(30.0, 14.0, 14.0);
        part.vertices
            .iter_mut()
            .for_each(|v| *v += Vec3::new(5.0, -7.0, -7.0));
        let n = 64;
        let mut bar = TriMesh::default();
        for x in [0.0, 40.0] {
            for k in 0..n {
                let a = std::f64::consts::TAU * k as f64 / n as f64;
                bar.vertices
                    .push(Vec3::new(x, 12.0 * a.cos(), 12.0 * a.sin()));
            }
        }
        bar.vertices.extend([Vec3::ZERO, Vec3::new(40.0, 0.0, 0.0)]);
        for k in 0..n as u32 {
            let l = (k + 1) % n as u32;
            let m = n as u32;
            bar.triangles.extend([[k, l, m + l], [k, m + l, m + k]]);
            bar.triangles
                .extend([[l, k, 2 * m], [m + k, m + l, 2 * m + 1]]);
        }
        let mut now = grid(&bar, 0.4);
        // (the grid's material from above has a flat underside: the bar's own is known here)
        let r2 = |p: Vec3| (p.y * p.y + p.z * p.z).sqrt();
        assert!(now.at(Vec3::new(20.0, 0.0, 11.0)) < 0.0 && r2(Vec3::ZERO) == 0.0);
        let spin = Spin {
            o: Vec3::ZERO,
            along: Vec3::new(1.0, 0.0, 0.0),
            zero: Vec3::new(0.0, 0.0, 1.0),
        };
        let turns = Turns {
            going: Going::Along,
            from: 5.0,
            to: 35.0,
            core: 2.0,
            apart: 3.0,
            depth: Some((2.0, 0.3)),
        };
        let bed = Bed::new(&part, &TriMesh::default());
        let mill = ask(
            Tool {
                flute: 24.0,
                reach: 60.0,
                ..tool(Shape::Flat, 8.0)
            },
            Stand::Upright,
        );
        let all = around(&part, &now.mesh());
        let runs = round((&part, &|_| None), &now.mesh(), &spin, &turns, &mill, &all).unwrap();
        let prog = program(&runs, &mill, &all, 6.0, Vec::new()).unwrap();
        let r = bed.run(&mut now, &prog, &mill.tool, 0.02);
        assert!(clean(&r), "{r:?}");
        // the top's middle: 0.3 left on it
        let top = |x: f64, y: f64| now.top(x, y).unwrap();
        assert!((top(20.0, 0.0) - 7.3).abs() < 0.12, "{}", top(20.0, 0.0));
        for going in [Going::Along, Going::Round] {
            let turns = Turns {
                going,
                apart: 1.0,
                depth: None,
                ..turns
            };
            let mut now = now.clone();
            let all = around(&part, &now.mesh());
            let ball = ask(tool(Shape::Ball, 8.0), Stand::Upright);
            let runs = round((&part, &|_| None), &now.mesh(), &spin, &turns, &ball, &all).unwrap();
            let prog = program(&runs, &ball, &all, 3.0, Vec::new()).unwrap();
            let r = bed.run(&mut now, &prog, &ball.tool, 0.02);
            assert!(clean(&r), "{going:?} {r:?}");
            let t = now.top(20.0, 1.0).unwrap();
            assert!((t - 7.0).abs() < 0.1, "{going:?} {t}");
        }
    }

    #[test]
    fn the_tools_side_follows_leaning_walls() {
        // a frustum: 30 square below, 20 above, 15 high
        let mut part = TriMesh::default();
        for (z, h) in [(0.0, 15.0), (15.0, 10.0)] {
            for (x, y) in [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
                part.vertices.push(Vec3::new(x * h, y * h, z));
            }
        }
        part.triangles = vec![[0, 2, 1], [0, 3, 2], [4, 5, 6], [4, 6, 7]];
        let mut walls = Vec::new();
        for k in 0..4u32 {
            let l = (k + 1) % 4;
            part.triangles.extend([[k, l, 4 + l], [k, 4 + l, 4 + k]]);
            let v = |i: u32| part.vertices[i as usize];
            let n = unit((v(l) - v(k)).cross(v(4 + k) - v(k)));
            let t = |at: Vec3| Touch { at, n };
            walls.push(vec![
                Ruling {
                    low: t(v(k)),
                    high: t(v(4 + k)),
                },
                Ruling {
                    low: t(v(l)),
                    high: t(v(4 + l)),
                },
            ]);
        }
        let mut ask = ask(tool(Shape::Flat, 8.0), Stand::Upright);
        ask.tool.flute = 20.0;
        ask.tool.reach = 34.0;
        let mut blank = cuboid(32.0, 32.0, 15.0);
        blank
            .vertices
            .iter_mut()
            .for_each(|v| *v += Vec3::new(-16.0, -16.0, 0.0));
        let mut now = grid(&blank, 0.4);
        let all = around(&part, &now.mesh());
        let paths = side(&walls, (0.5, 0.0, 0.0), &ask, &all);
        assert!(
            paths.missed == 0.0 && paths.runs.len() == 1,
            "{} {}",
            paths.missed,
            paths.runs.len()
        );
        let prog = program(&paths.runs, &ask, &all, 1.0, Vec::new()).unwrap();
        let bed = Bed::new(&part, &TriMesh::default());
        let r = bed.run(&mut now, &prog, &ask.tool, 0.02);
        assert!(clean(&r), "{r:?}");
        // the walls' middles are done
        for (x, y) in [(12.5, 0.0), (-12.5, 3.0), (0.0, 12.5), (4.0, -12.5)] {
            let d = now.at(Vec3::new(x, y, 7.5));
            assert!(d.abs() < 0.05, "{x} {y}: {d}");
        }
    }

    #[test]
    fn holes_are_drilled_from_every_side() {
        let part = cuboid(40.0, 40.0, 20.0);
        let ask = Ask {
            most: 100.0,
            ..ask(tool(Shape::Point(118.0), 5.0), Stand::Upright)
        };
        let bore = |mouth: Vec3, out: Vec3| Bore {
            mouth,
            out: unit(out),
            deep: 10.0,
        };
        let bores = [
            bore(Vec3::new(20.0, 20.0, 20.0), Vec3::new(0.0, 0.0, 1.0)),
            bore(Vec3::new(40.0, 20.0, 10.0), Vec3::new(1.0, 0.0, 0.0)),
            bore(Vec3::new(20.0, 0.0, 10.0), Vec3::new(0.0, -1.0, 0.0)),
        ];
        let mut now = grid(&part, 0.4);
        let all = around(&part, &now.mesh());
        let prog = holes(&bores, (2.0, 3.0, 0.0), &ask, &all, Vec::new()).unwrap();
        let bed = Bed::new(&part, &TriMesh::default());
        let before = now.volume();
        let r = bed.run(&mut now, &prog, &ask.tool, 0.02);
        assert_eq!(
            (r.rapid_hits, r.shank_hits, r.holder_hits),
            (0, 0, 0),
            "{r:?}"
        );
        let point = 2.5 / 59f64.to_radians().tan();
        let one = std::f64::consts::PI * 6.25 * (10.0 - point + point / 3.0);
        assert!((before - now.volume() - 3.0 * one).abs() < 0.05 * 3.0 * one);
    }
}
