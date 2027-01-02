//! The closed surface a cloud of points lies on: the field that is one half inside and minus
//! one half outside, whose slope is the points' normals smeared over the grid (the screened
//! Poisson equation, after Kazhdan and Hoppe). It is solved on a coarse grid of the whole box
//! first and then on ever finer ones, which are there only near the surface: blocks of 8×8×8
//! places, each level held at its border by the one before.

use super::cubes::cut_cubes;
use super::{Sample, Scan};
use crate::TriMesh;
use nurbix_nurbs::{work::checkpoint, Vec3};
use rayon::prelude::*;

/// A block's side in places, and its places.
pub(super) const B: usize = 8;
pub(super) const ALL: usize = B * B * B;
pub(super) type Block = [f32; ALL];

/// Blocks of places at one fineness.
pub(super) struct Level {
    pub from: Vec3,
    pub cell: f64,
    /// Blocks along X, Y, Z, and which of them are there, by one more than their number.
    pub n: [usize; 3],
    pub index: Vec<u32>,
    pub blocks: Vec<[u16; 3]>,
    pub f: Vec<Block>,
}

impl Level {
    fn slot(&self, b: [usize; 3]) -> usize {
        b[0] + self.n[0] * (b[1] + self.n[1] * b[2])
    }

    /// The number of the block at `b`, if it is there.
    pub fn block(&self, b: [isize; 3]) -> Option<usize> {
        let inside = (0..3).all(|k| b[k] >= 0 && (b[k] as usize) < self.n[k]);
        if !inside {
            return None;
        }
        (self.index[self.slot(b.map(|v| v as usize))] as usize).checked_sub(1)
    }

    /// A place by its block's number and its own in it.
    fn place(&self, at: [isize; 3]) -> Option<(usize, usize)> {
        let b = self.block(at.map(|v| v.div_euclid(B as isize)))?;
        let [i, j, k] = at.map(|v| v.rem_euclid(B as isize) as usize);
        Some((b, i + B * (j + B * k)))
    }

    /// The cube a point is in, and where in it.
    fn within(&self, p: Vec3) -> ([isize; 3], [f64; 3]) {
        let d = (p - self.from) * (1.0 / self.cell);
        let d = [d.x, d.y, d.z];
        (d.map(|v| v.floor() as isize), d.map(|v| v - v.floor()))
    }
}

/// The field at a place of level `l`, taken from the coarser ones where it is not there.
fn value(levels: &[Level], l: usize, at: [isize; 3]) -> f32 {
    if let Some((b, i)) = levels[l].place(at) {
        return levels[l].f[b][i];
    }
    if l == 0 {
        return -0.5;
    }
    let (lo, odd) = (at.map(|v| v.div_euclid(2)), at.map(|v| v.rem_euclid(2)));
    let (mut sum, mut n) = (0.0, 0.0);
    for c in 0..8 {
        let d = [c & 1, c >> 1 & 1, c >> 2];
        if (0..3).all(|k| d[k] <= odd[k]) {
            sum += value(levels, l - 1, [0, 1, 2].map(|k| lo[k] + d[k]));
            n += 1.0;
        }
    }
    sum / n
}

/// How wide a sample is smeared, in cells.
fn width(s: &Sample, cell: f64) -> f64 {
    (s.area.sqrt() / cell).clamp(1.0, 4.0)
}

/// The quadratic B-spline of width 3, its sum over whole steps one.
fn bump(t: f64) -> f64 {
    let t = t.abs();
    match t {
        _ if t < 0.5 => 0.75 - t * t,
        _ if t < 1.5 => 0.5 * (1.5 - t) * (1.5 - t),
        _ => 0.0,
    }
}

/// The places of a box that are in a block, with their number there.
fn places(lo: [isize; 3], hi: [isize; 3], b: [u16; 3], mut put: impl FnMut([isize; 3], usize)) {
    let from = b.map(|v| v as isize * B as isize);
    let a: [isize; 3] = std::array::from_fn(|k| lo[k].max(from[k]));
    let z: [isize; 3] = std::array::from_fn(|k| hi[k].min(from[k] + B as isize - 1));
    for k in a[2]..=z[2] {
        for j in a[1]..=z[1] {
            for i in a[0]..=z[0] {
                let own = [i - from[0], j - from[1], k - from[2]].map(|v| v as usize);
                put([i, j, k], own[0] + B * (own[1] + B * own[2]));
            }
        }
    }
}

/// The blocks a box of places reaches into, in slots of the whole.
fn reached(n: [usize; 3], lo: [isize; 3], hi: [isize; 3], out: &mut Vec<u32>) {
    let side = B as isize;
    let a: [usize; 3] = std::array::from_fn(|k| lo[k].div_euclid(side).max(0) as usize);
    let z: [isize; 3] = std::array::from_fn(|k| hi[k].div_euclid(side).min(n[k] as isize - 1));
    for k in a[2] as isize..=z[2] {
        for j in a[1] as isize..=z[1] {
            for i in a[0] as isize..=z[0] {
                out.push((i as usize + n[0] * (j as usize + n[1] * k as usize)) as u32);
            }
        }
    }
}

/// What is to be solved on a level.
struct Task {
    /// The six blocks beside each.
    beside: Vec<[Option<u32>; 6]>,
    right: Vec<Block>,
    /// One over the diagonal.
    ease: Vec<Block>,
    /// For each sample the eight places round it and their shares, and its pull.
    held: Vec<([u32; 8], [f32; 8], f32)>,
    /// The same by blocks: the sample, the place, the share with its pull.
    by: Vec<Vec<(u32, u16, f32)>>,
}

impl Task {
    /// The field the task's left side makes of `x`, and the sum of its products with it.
    fn apply(&self, x: &[Block], out: &mut [Block]) -> f64 {
        let at: Vec<f32> = (self.held.par_iter())
            .with_min_len(4096)
            .map(|(w, s, _)| {
                let v = |k: usize| x[w[k] as usize / ALL][w[k] as usize % ALL] * s[k];
                (0..8).map(v).sum()
            })
            .collect();
        let parts: Vec<f64> = (out.par_iter_mut().enumerate())
            .with_min_len(16)
            .map(|(b, out)| {
                laplace(x, &self.beside[b], b, out);
                for (s, i, w) in &self.by[b] {
                    out[*i as usize] += w * at[*s as usize];
                }
                dot(out, &x[b])
            })
            .collect();
        // (one after another: the same whatever the number of threads)
        parts.iter().sum()
    }
}

type Row = [f32; B];

fn row(x: &Block, j: usize, k: usize) -> &Row {
    let at = B * (j + B * k);
    (&x[at..at + B]).try_into().expect("a row")
}

/// Six times a place less the six round it (nothing where no block is).
fn laplace(x: &[Block], beside: &[Option<u32>; 6], b: usize, out: &mut Block) {
    static NONE: Block = [0.0; ALL];
    let own = &x[b];
    let [x0, x1, y0, y1, z0, z1] = beside.map(|o| o.map_or(&NONE, |o| &x[o as usize]));
    for k in 0..B {
        for j in 0..B {
            let c = row(own, j, k);
            let down = if j > 0 {
                row(own, j - 1, k)
            } else {
                row(y0, B - 1, k)
            };
            let up = if j < B - 1 {
                row(own, j + 1, k)
            } else {
                row(y1, 0, k)
            };
            let under = if k > 0 {
                row(own, j, k - 1)
            } else {
                row(z0, j, B - 1)
            };
            let over = if k < B - 1 {
                row(own, j, k + 1)
            } else {
                row(z1, j, 0)
            };
            let mut left: Row = [0.0; B];
            left[1..].copy_from_slice(&c[..B - 1]);
            left[0] = row(x0, j, k)[B - 1];
            let mut right: Row = [0.0; B];
            right[..B - 1].copy_from_slice(&c[1..]);
            right[B - 1] = row(x1, j, k)[0];
            let at = B * (j + B * k);
            let to = &mut out[at..at + B];
            for i in 0..B {
                to[i] =
                    6.0 * c[i] - (left[i] + right[i]) - (down[i] + up[i]) - (under[i] + over[i]);
            }
        }
    }
}

fn dot(a: &Block, b: &Block) -> f64 {
    let mut sum: Row = [0.0; B];
    for (x, y) in a.chunks_exact(B).zip(b.chunks_exact(B)) {
        for i in 0..B {
            sum[i] += x[i] * y[i];
        }
    }
    sum.iter().map(|v| f64::from(*v)).sum()
}

/// Solved by conjugate gradients from what is there, until what is left is `small` of the
/// right side or the steps are used up.
fn solve(task: &Task, f: &mut [Block], steps: usize, small: f64) {
    let none = || vec![[0.0f32; ALL]; f.len()];
    let (mut left, mut way, mut through) = (none(), none(), none());
    task.apply(f, &mut left);
    let whole: Vec<f64> = task.right.par_iter().map(|r| dot(r, r)).collect();
    let goal = small * small * whole.iter().sum::<f64>().max(1e-30);
    (left.par_iter_mut().zip(&task.right)).for_each(|(l, r)| {
        l.iter_mut().zip(r).for_each(|(l, r)| *l = r - *l);
    });
    // (what is left, and the same eased by the diagonal)
    let sums = |parts: Vec<[f64; 2]>| {
        let add = |s: [f64; 2], p: &[f64; 2]| [s[0] + p[0], s[1] + p[1]];
        parts.iter().fold([0.0; 2], add)
    };
    let eased = |l: &Block, e: &Block| {
        let mut z = [0.0; ALL];
        (z.iter_mut().zip(l).zip(e)).for_each(|((z, l), e)| *z = l * e);
        z
    };
    let size = |l: &Block, e: &Block| [dot(l, l), dot(l, &eased(l, e))];
    let first = left.par_iter().zip(&task.ease);
    let mut is = sums(first.map(|(l, e)| size(l, e)).collect());
    let mut keep = 0.0f32;
    for _ in 0..steps {
        checkpoint();
        if is[0] <= goal {
            break;
        }
        (way.par_iter_mut().zip(&left).zip(&task.ease)).for_each(|((w, l), e)| {
            (w.iter_mut().zip(l).zip(e)).for_each(|((w, l), e)| *w = l * e + keep * *w);
        });
        let bend = task.apply(&way, &mut through);
        if bend <= 0.0 {
            break;
        }
        let t = (is[1] / bend) as f32;
        let each = (f.par_iter_mut().zip(&mut left)).zip(way.par_iter().zip(&through));
        let next = each.zip(&task.ease).map(|(((f, l), (w, g)), e)| {
            f.iter_mut().zip(w).for_each(|(f, w)| *f += t * w);
            l.iter_mut().zip(g).for_each(|(l, g)| *l -= t * g);
            size(l, e)
        });
        let next = sums(next.collect());
        keep = (next[1] / is[1]) as f32;
        is = next;
    }
}

/// Pairs of a block's number and a thing, as lists by block.
fn sorted<T: Send + Copy + Ord>(mut all: Vec<(u32, T)>, n: usize) -> Vec<Vec<T>> {
    all.par_sort_unstable();
    let mut out: Vec<Vec<T>> = vec![Vec::new(); n];
    for run in all.chunk_by(|a, b| a.0 == b.0) {
        out[run[0].0 as usize] = run.iter().map(|r| r.1).collect();
    }
    out
}

fn prepare(levels: &[Level], samples: &[Sample], hold: f64) -> Task {
    let l = levels.len() - 1;
    let level = &levels[l];
    let (n, h) = (level.blocks.len(), level.cell);
    let beside: Vec<[Option<u32>; 6]> = (level.blocks.par_iter())
        .map(|b| {
            std::array::from_fn(|k| {
                let mut at = b.map(|v| v as isize);
                at[k / 2] += if k % 2 == 0 { -1 } else { 1 };
                level.block(at).map(|b| b as u32)
            })
        })
        .collect();
    // the normals smeared over the places
    let reach = |s: &Sample| {
        let w = 1.5 * width(s, h);
        let d = (s.at - level.from) * (1.0 / h);
        let d = [d.x, d.y, d.z];
        (
            d,
            d.map(|v| (v - w).ceil() as isize),
            d.map(|v| (v + w).floor() as isize),
        )
    };
    let touch: Vec<(u32, u32)> = (samples.par_iter().enumerate())
        .map_init(Vec::new, |got, (i, s)| {
            let (_, lo, hi) = reach(s);
            got.clear();
            reached(level.n, lo, hi, got);
            let own = got
                .iter()
                .filter_map(|slot| level.index[*slot as usize].checked_sub(1));
            own.map(|b| (b, i as u32)).collect::<Vec<_>>()
        })
        .flatten_iter()
        .collect();
    let touch = sorted(touch, n);
    checkpoint();
    let pull: Vec<[Block; 3]> = (touch.par_iter().zip(&level.blocks))
        .map(|(own, b)| {
            let mut v = [[0.0f32; ALL]; 3];
            for s in own {
                let s = &samples[*s as usize];
                let (d, lo, hi) = reach(s);
                let w = width(s, h);
                let share = s.area / (h * h * w * w * w);
                places(lo, hi, *b, |at, i| {
                    let k: f64 = (0..3).map(|a| bump((at[a] as f64 - d[a]) / w)).product();
                    let k = k * share;
                    v[0][i] -= (k * s.way.x) as f32;
                    v[1][i] -= (k * s.way.y) as f32;
                    v[2][i] -= (k * s.way.z) as f32;
                });
            }
            v
        })
        .collect();
    drop(touch);
    checkpoint();
    // what the slope asks of each place, and the coarser level at the border
    let right: Vec<Block> = (0..n)
        .into_par_iter()
        .map(|b| {
            let from = level.blocks[b].map(|v| v as isize * B as isize);
            let mut out = [0.0f32; ALL];
            for (at, out) in out.iter_mut().enumerate() {
                let c = [at % B, at / B % B, at / (B * B)];
                for a in 0..3 {
                    for (way, side) in [(-1isize, 0), (1, 1)] {
                        let to = c[a] as isize + way;
                        let step = [1, B, B * B][a];
                        if (0..B as isize).contains(&to) {
                            let other = (at as isize + way * step as isize) as usize;
                            *out -= 0.5 * way as f32 * pull[b][a][other];
                        } else if let Some(o) = beside[b][2 * a + side] {
                            let other = (at as isize - 7 * way * step as isize) as usize;
                            *out -= 0.5 * way as f32 * pull[o as usize][a][other];
                        } else {
                            let mut p: [isize; 3] =
                                std::array::from_fn(|k| from[k] + c[k] as isize);
                            p[a] += way;
                            *out += value(levels, l, p);
                        }
                    }
                }
            }
            out
        })
        .collect();
    drop(pull);
    // the samples hold the field at the middle where they are
    let held: Vec<([u32; 8], [f32; 8], f32)> = (samples.par_iter())
        .filter_map(|s| {
            let (at, t) = level.within(s.at);
            let mut which = [0u32; 8];
            let mut share = [0.0f32; 8];
            for c in 0..8 {
                let d = [c & 1, c >> 1 & 1, c >> 2];
                let (b, i) = level.place([0, 1, 2].map(|k| at[k] + d[k] as isize))?;
                which[c] = (b * ALL + i) as u32;
                let part = (0..3).map(|k| if d[k] == 1 { t[k] } else { 1.0 - t[k] });
                share[c] = part.product::<f64>() as f32;
            }
            Some((
                which,
                share,
                (hold * s.area / (h * h)).min(8.0 * hold) as f32,
            ))
        })
        .collect();
    let mut by: Vec<Vec<(u32, u16, f32)>> = vec![Vec::new(); n];
    for (s, (which, share, pull)) in held.iter().enumerate() {
        for (w, k) in which.iter().zip(share) {
            by[*w as usize / ALL].push((s as u32, (*w as usize % ALL) as u16, k * pull));
        }
    }
    let ease = (by.par_iter())
        .map(|own| {
            let mut d = [6.0f32; ALL];
            for (s, i, w) in own {
                let (_, _, pull) = held[*s as usize];
                d[*i as usize] += w * w / pull.max(1e-30);
            }
            d.map(|v| 1.0 / v)
        })
        .collect();
    Task {
        beside,
        right,
        ease,
        held,
        by,
    }
}

/// The blocks of the next level: those near the samples and near where the field passes its
/// middle.
fn near_blocks(levels: &[Level], n: [usize; 3], cell: f64, samples: &[Sample]) -> Vec<u32> {
    const ROUND: isize = 3;
    let Some(last) = levels.last() else {
        return (0..(n[0] * n[1] * n[2]) as u32).collect();
    };
    let mut want: Vec<u32> = (samples.par_iter())
        .map_init(Vec::new, |got, s| {
            got.clear();
            let d = (s.at - last.from) * (1.0 / cell);
            let w = ROUND + (1.5 * width(s, cell)).ceil() as isize;
            let d = [d.x, d.y, d.z].map(|v| v.round() as isize);
            reached(n, d.map(|v| v - w), d.map(|v| v + w), got);
            got.clone()
        })
        .flatten_iter()
        .collect();
    want.par_sort_unstable();
    want.dedup();
    let through: Vec<u32> = (0..last.blocks.len())
        .into_par_iter()
        .map_init(Vec::new, |got, b| {
            got.clear();
            let from = last.blocks[b].map(|v| v as isize * B as isize);
            for (at, v) in last.f[b].iter().enumerate() {
                let c = [at % B, at / B % B, at / (B * B)].map(|v| v as isize);
                let passes = (0..3).any(|a| {
                    let other = match c[a] < B as isize - 1 {
                        true => last.f[b][at + [1, B, B * B][a]],
                        false => {
                            let mut p: [isize; 3] = std::array::from_fn(|k| from[k] + c[k]);
                            p[a] += 1;
                            value(levels, levels.len() - 1, p)
                        }
                    };
                    (*v > 0.0) != (other > 0.0)
                });
                if passes {
                    let p: [isize; 3] = std::array::from_fn(|k| 2 * (from[k] + c[k]));
                    reached(n, p.map(|v| v - ROUND), p.map(|v| v + 2 + ROUND), got);
                }
            }
            got.sort_unstable();
            got.dedup();
            got.clone()
        })
        .flatten_iter()
        .collect();
    want.extend(through);
    want.par_sort_unstable();
    want.dedup();
    want
}

/// Samples in one cube of side `step` made one: their areas added, their places and ways
/// weighed by them.
pub(super) fn merged(samples: &[Sample], from: Vec3, step: f64) -> Vec<Sample> {
    let mut order: Vec<([u32; 3], u32)> = (samples.par_iter().enumerate())
        .map(|(i, s)| {
            let d = (s.at - from) * (1.0 / step);
            ([d.x, d.y, d.z].map(|v| v as u32), i as u32)
        })
        .collect();
    order.par_sort_unstable();
    let runs: Vec<&[([u32; 3], u32)]> = order.chunk_by(|a, b| a.0 == b.0).collect();
    (runs.par_iter())
        .map(|run| {
            let own = || run.iter().map(|r| &samples[r.1 as usize]);
            let area: f64 = own().map(|s| s.area).sum();
            let sum = |of: fn(&Sample) -> Vec3| {
                own().fold(Vec3::ZERO, |m, s| m + of(s) * s.area) * (1.0 / area.max(1e-300))
            };
            // (ways against one another cancel out, as the two sides of a thin wall do)
            Sample {
                at: sum(|s| s.at),
                way: sum(|s| s.way),
                area,
            }
        })
        .collect()
}

/// The surface through the samples in cells of `cell`, closed; `hold` is how hard the samples
/// pull it to themselves.
pub(super) fn skin(samples: &[Sample], cell: f64, hold: f64) -> TriMesh {
    let Some((lo, hi)) = Scan::around(samples.iter().map(|s| s.at)) else {
        return TriMesh::default();
    };
    let size = hi - lo;
    let long = size.x.max(size.y).max(size.z);
    let room = (0.12 * long).max(6.0 * cell);
    let whole = (long + 2.0 * room) / cell;
    let fine = (whole / 72.0).log2().ceil().clamp(0.0, 6.0) as usize;
    let coarse = cell * (1u32 << fine) as f64;
    let count = [size.x, size.y, size.z]
        .map(|s| (((s + 2.0 * room) / (coarse * B as f64)).ceil() as usize).max(1));
    // (the model in the middle of the blocks)
    let from: [f64; 3] = std::array::from_fn(|k| {
        let (a, b) = [(lo.x, hi.x), (lo.y, hi.y), (lo.z, hi.z)][k];
        0.5 * (a + b) - 0.5 * count[k] as f64 * coarse * B as f64
    });
    let from = Vec3::new(from[0], from[1], from[2]);
    let mut levels: Vec<Level> = Vec::new();
    for l in 0..=fine {
        checkpoint();
        let cell = coarse / (1u32 << l) as f64;
        let n = count.map(|c| c << l);
        let own = merged(samples, from, cell);
        let slots = near_blocks(&levels, n, cell, &own);
        let mut index = vec![0u32; n[0] * n[1] * n[2]];
        for (k, s) in slots.iter().enumerate() {
            index[*s as usize] = k as u32 + 1;
        }
        let blocks: Vec<[u16; 3]> = (slots.iter())
            .map(|s| {
                let s = *s as usize;
                [s % n[0], s / n[0] % n[1], s / (n[0] * n[1])].map(|v| v as u16)
            })
            .collect();
        // (begun from the level before)
        levels.push(Level {
            from,
            cell,
            n,
            index,
            f: Vec::new(),
            blocks,
        });
        let f: Vec<Block> = match l {
            0 => vec![[-0.5; ALL]; levels[0].blocks.len()],
            _ => (levels[l].blocks.par_iter())
                .map(|b| {
                    let from = b.map(|v| v as isize * B as isize);
                    let mut out = [0.0; ALL];
                    for (at, out) in out.iter_mut().enumerate() {
                        let c = [at % B, at / B % B, at / (B * B)];
                        let p: [isize; 3] = std::array::from_fn(|k| from[k] + c[k] as isize);
                        *out = before(&levels, l, p);
                    }
                    out
                })
                .collect(),
        };
        let mut f = f;
        let task = prepare(&levels, &own, hold);
        let steps = if l == 0 { 300 } else { 60 };
        solve(&task, &mut f, steps, 1e-3);
        levels[l].f = f;
    }
    cut_cubes(levels.last().expect("one level at least"))
}

/// The field of the levels before `l` at a place of `l`.
fn before(levels: &[Level], l: usize, at: [isize; 3]) -> f32 {
    let (lo, odd) = (at.map(|v| v.div_euclid(2)), at.map(|v| v.rem_euclid(2)));
    let (mut sum, mut n) = (0.0, 0.0);
    for c in 0..8 {
        let d = [c & 1, c >> 1 & 1, c >> 2];
        if (0..3).all(|k| d[k] <= odd[k]) {
            sum += value(levels, l - 1, [0, 1, 2].map(|k| lo[k] + d[k]));
            n += 1.0;
        }
    }
    sum / n
}
