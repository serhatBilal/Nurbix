//! A preconditioner for elasticity of several levels: nodes that hold on to each other are
//! taken together, each such group moving as a rigid body, smoothed by the stiffness itself;
//! those groups again, until few enough are left to be solved outright. What varies from node
//! to node is damped on every level by a polynomial of the stiffness; what varies slowly over
//! the part, which that barely touches, is carried by the levels below. The steps a solution
//! takes hardly grow with the nodes, nor with elements of very different sizes. (Smoothed
//! aggregation, after Vaněk, Mandel and Brezina.)
//!
//! The levels are kept in single precision: they only have to point the right way.

use crate::hold::{extent, rigid};
use crate::solve::Bsr;
use nurbix_nurbs::Vec3;
use rayon::prelude::*;

const NONE: u32 = u32::MAX;
/// Motions a group has.
const M: usize = 6;
/// Steps of the damping polynomial.
const STEPS: usize = 2;

type Block<const R: usize, const C: usize> = [[f64; C]; R];
type Small<const R: usize, const C: usize> = [[f32; C]; R];

/// Blocks by rows.
struct Rows<const R: usize, const C: usize> {
    row: Vec<usize>,
    col: Vec<u32>,
    val: Vec<Small<R, C>>,
}

fn small<const R: usize, const C: usize>(b: &Block<R, C>) -> Small<R, C> {
    b.map(|r| r.map(|v| v as f32))
}

/// `a += b · c`.
fn add<const R: usize, const K: usize, const C: usize>(
    a: &mut Block<R, C>,
    b: &Block<R, K>,
    c: &Block<K, C>,
) {
    for i in 0..R {
        for k in 0..K {
            let v = b[i][k];
            for j in 0..C {
                a[i][j] += v * c[k][j];
            }
        }
    }
}

/// `a += bᵀ · c`.
fn add_turned<const R: usize, const K: usize, const C: usize>(
    a: &mut Block<R, C>,
    b: &Block<K, R>,
    c: &Block<K, C>,
) {
    for k in 0..K {
        for i in 0..R {
            let v = b[k][i];
            for j in 0..C {
                a[i][j] += v * c[k][j];
            }
        }
    }
}

/// The inverse of a symmetric positive block; directions without stiffness are left out.
fn invert<const B: usize>(m: &Block<B, B>) -> Block<B, B> {
    // L Lᵀ, a direction that has next to nothing of its own left out
    let top = (0..B).map(|k| m[k][k]).fold(0.0, f64::max);
    let mut l = [[0.0; B]; B];
    let mut good = [false; B];
    for j in 0..B {
        let d = m[j][j] - (0..j).map(|k| l[j][k] * l[j][k]).sum::<f64>();
        if d <= 1e-10 * top || m[j][j] <= 0.0 {
            continue;
        }
        good[j] = true;
        l[j][j] = d.sqrt();
        for i in j + 1..B {
            l[i][j] = (m[i][j] - (0..j).map(|k| l[i][k] * l[j][k]).sum::<f64>()) / l[j][j];
        }
    }
    let mut out = [[0.0; B]; B];
    for c in (0..B).filter(|c| good[*c]) {
        let mut x = [0.0; B];
        for i in (0..B).filter(|i| good[*i]) {
            let s: f64 = (0..i).map(|k| l[i][k] * x[k]).sum();
            x[i] = (if i == c { 1.0 } else { 0.0 } - s) / l[i][i];
        }
        for i in (0..B).rev().filter(|i| good[*i]) {
            let s: f64 = (i + 1..B).map(|k| l[k][i] * x[k]).sum();
            x[i] = (x[i] - s) / l[i][i];
        }
        for i in 0..B {
            out[i][c] = x[i];
        }
    }
    out
}

struct Level<const B: usize> {
    a: Rows<B, B>,
    /// The inverse of every diagonal block, and the largest stretch of it times the matrix.
    inv: Vec<Small<B, B>>,
    top: f32,
    /// From the groups below, and where in it each group's rows are.
    down: Rows<B, M>,
    turned: (Vec<usize>, Vec<(u32, u32)>),
}

impl<const B: usize> Level<B> {
    /// `r - A x`, for `many` vectors at once (one after another at every node, here and in all
    /// that follows): the matrix is read once for all of them.
    fn left(&self, r: &[[f32; B]], x: &[[f32; B]], many: usize) -> Vec<[f32; B]> {
        let mut out = r.to_vec();
        out.par_chunks_mut(many)
            .enumerate()
            .with_min_len(256 / many + 1)
            .for_each(|(i, out)| {
                for k in self.a.row[i]..self.a.row[i + 1] {
                    let (m, at) = (&self.a.val[k], self.a.col[k] as usize * many);
                    for (s, v) in out.iter_mut().zip(&x[at..at + many]) {
                        for p in 0..B {
                            for q in 0..B {
                                s[p] -= m[p][q] * v[q];
                            }
                        }
                    }
                }
            });
        out
    }

    /// Steps of the polynomial towards `A x = r` from `x` (from nothing when there is none).
    fn damp(&self, r: &[[f32; B]], x: Option<Vec<[f32; B]>>, many: usize) -> Vec<[f32; B]> {
        let (hi, lo) = (1.1 * self.top, 0.12 * self.top);
        let (mid, half) = (0.5 * (hi + lo), 0.5 * (hi - lo));
        let sigma = mid / half;
        let mut rho = 1.0 / sigma;
        let mut rest = match &x {
            Some(x) => self.left(r, x, many),
            None => r.to_vec(),
        };
        let mut x = x.unwrap_or_else(|| vec![[0.0; B]; r.len()]);
        let mut d = vec![[0.0f32; B]; r.len()];
        for step in 0..STEPS {
            let (keep, by) = if step == 0 {
                (0.0, 1.0 / mid)
            } else {
                let next = 1.0 / (2.0 * sigma - rho);
                let own = (next * rho, 2.0 * next / half);
                rho = next;
                own
            };
            let rows = d
                .par_chunks_mut(many)
                .zip(x.par_chunks_mut(many))
                .zip(rest.par_chunks(many));
            rows.zip(&self.inv)
                .with_min_len(1024 / many + 1)
                .for_each(|(((d, x), r), m)| {
                    for ((d, x), r) in d.iter_mut().zip(x).zip(r) {
                        for p in 0..B {
                            let s: f32 = (0..B).map(|q| m[p][q] * r[q]).sum();
                            d[p] = keep * d[p] + by * s;
                        }
                        (0..B).for_each(|p| x[p] += d[p]);
                    }
                });
            if step + 1 < STEPS {
                rest = self.left(r, &x, many);
            }
        }
        x
    }

    fn gather(&self, r: &[[f32; B]], many: usize) -> Vec<[f32; M]> {
        let (row, at) = &self.turned;
        let mut out = vec![[0.0f32; M]; (row.len() - 1) * many];
        out.par_chunks_mut(many)
            .enumerate()
            .with_min_len(64 / many + 1)
            .for_each(|(g, out)| {
                for (i, k) in &at[row[g]..row[g + 1]] {
                    let (m, i) = (&self.down.val[*k as usize], *i as usize * many);
                    for (s, v) in out.iter_mut().zip(&r[i..i + many]) {
                        for p in 0..B {
                            for q in 0..M {
                                s[q] += m[p][q] * v[p];
                            }
                        }
                    }
                }
            });
        out
    }

    fn spread(&self, y: &[[f32; M]], x: &mut [[f32; B]], many: usize) {
        x.par_chunks_mut(many)
            .enumerate()
            .with_min_len(256 / many + 1)
            .for_each(|(i, x)| {
                for k in self.down.row[i]..self.down.row[i + 1] {
                    let (m, at) = (&self.down.val[k], self.down.col[k] as usize * many);
                    for (x, v) in x.iter_mut().zip(&y[at..at + many]) {
                        for p in 0..B {
                            for q in 0..M {
                                x[p] += m[p][q] * v[q];
                            }
                        }
                    }
                }
            });
    }
}

/// A matrix on its way to being a level.
struct Made<const B: usize> {
    row: Vec<usize>,
    col: Vec<u32>,
    val: Vec<Block<B, B>>,
    /// The rigid motions of every node or group.
    rigid: Vec<Block<B, M>>,
}

pub(crate) struct Levels {
    fine: Level<3>,
    groups: Vec<Level<M>>,
    /// The last level's Cholesky factor (dense, lower, by rows).
    chol: Vec<f64>,
    size: usize,
    /// What the finest matrix stretches most, to begin with when it has changed.
    high: Vec<[f32; 3]>,
}

impl Levels {
    /// Takes the finest level from `k`, whose pattern is that of the matrix this was made for:
    /// enough where `k` changed at some nodes only, for a small part of what all levels take.
    pub(crate) fn renew(&mut self, k: &Bsr, free: &[bool]) {
        let Level { a, inv, top, .. } = &mut self.fine;
        let mut rest: &mut [Small<3, 3>] = &mut a.val;
        let mut own = Vec::with_capacity(inv.len());
        for w in a.row.windows(2) {
            let (now, after) = rest.split_at_mut(w[1] - w[0]);
            own.push(now);
            rest = after;
        }
        (own.into_par_iter().zip(inv.par_iter_mut()).enumerate())
            .with_min_len(256)
            .filter(|(i, _)| free[*i])
            .for_each(|(i, (own, inv))| {
                let all = (k.row[i]..k.row[i + 1]).filter(|at| free[k.col[*at] as usize]);
                for (to, at) in own.iter_mut().zip(all) {
                    *to = small(&k.val[at]);
                    if k.col[at] as usize == i {
                        *inv = small(&invert(&k.val[at]));
                    }
                }
            });
        let rounds = if self.high.is_empty() { 15 } else { 4 };
        if self.high.is_empty() {
            self.high = (0..inv.len())
                .map(|i| std::array::from_fn(|c| ((i * 7919 + c * 104_729) % 1009) as f32 - 504.0))
                .collect();
        }
        let long = |v: &[[f32; 3]]| -> f32 {
            let of = |r: &[f32; 3]| r.iter().map(|c| f64::from(*c).powi(2)).sum::<f64>();
            v.par_iter().map(of).sum::<f64>().sqrt() as f32
        };
        let mut most = 0.0f32;
        for _ in 0..rounds {
            let size = long(&self.high).max(1e-30);
            let (a, inv, high) = (&*a, &*inv, &self.high);
            let next: Vec<[f32; 3]> = (0..inv.len())
                .into_par_iter()
                .with_min_len(256)
                .map(|i| {
                    let mut s = [0.0f32; 3];
                    for k in a.row[i]..a.row[i + 1] {
                        let (b, v) = (&a.val[k], &high[a.col[k] as usize]);
                        for p in 0..3 {
                            s[p] += (0..3).map(|q| b[p][q] * v[q]).sum::<f32>() / size;
                        }
                    }
                    std::array::from_fn(|p| (0..3).map(|q| inv[i][p][q] * s[q]).sum())
                })
                .collect();
            self.high = next;
            most = long(&self.high);
        }
        // (never less than a little under what it was: so few rounds may miss some)
        *top = most.max(0.9 * *top);
    }

    /// For `K + shift · M` (`mass`: one number for every node pair in K's pattern), held nodes
    /// left out. `None` when the last level cannot be factored.
    pub(crate) fn new(
        k: &Bsr,
        mass: Option<(&[f64], f64)>,
        nodes: &[Vec3],
        free: &[bool],
    ) -> Option<Levels> {
        let nn = nodes.len();
        let (centre, size) = extent(nodes);
        let mut row = Vec::with_capacity(nn + 1);
        row.push(0);
        for i in 0..nn {
            let own = if free[i] {
                k.row[i]..k.row[i + 1]
            } else {
                0..0
            };
            row.push(row[i] + own.filter(|at| free[k.col[*at] as usize]).count());
        }
        let own: Vec<Vec<(u32, Block<3, 3>)>> = (0..nn)
            .into_par_iter()
            .map(|i| {
                let own = if free[i] {
                    k.row[i]..k.row[i + 1]
                } else {
                    0..0
                };
                own.filter(|at| free[k.col[*at] as usize])
                    .map(|at| {
                        let mut b = k.val[at];
                        if let Some((m, s)) = mass {
                            (0..3).for_each(|c| b[c][c] += s * m[at]);
                        }
                        (k.col[at], b)
                    })
                    .collect()
            })
            .collect();
        let motions = (0..nn)
            .into_par_iter()
            .map(|i| {
                let d = (nodes[i] - centre) / size;
                let mut out = [[0.0; M]; 3];
                for m in 0..M {
                    // (a node that slides moves along what is left to it only)
                    let v = rigid(m, d);
                    (out[0][m], out[1][m], out[2][m]) = (v.x, v.y, v.z);
                }
                match free[i] {
                    true => left_to(&own[i], i as u32, out),
                    false => [[0.0; M]; 3],
                }
            })
            .collect();
        let made = Made {
            row,
            col: own.iter().flatten().map(|e| e.0).collect(),
            val: own.iter().flatten().map(|e| e.1).collect(),
            rigid: motions,
        };
        drop(own);
        let (fine, mut next) = level(made)?;
        let mut groups = Vec::new();
        while next.row.len() - 1 > 160 && groups.len() < 12 {
            let was = next.row.len();
            let (l, below) = level(next)?;
            groups.push(l);
            next = below;
            if next.row.len() * 10 > was * 9 {
                break;
            }
        }
        if next.row.len() - 1 > 700 {
            return None;
        }
        let (chol, size) = factor(&next)?;
        Some(Levels {
            fine,
            groups,
            chol,
            size,
            high: Vec::new(),
        })
    }

    pub(crate) fn apply(&self, r: &[Vec3]) -> Vec<Vec3> {
        self.apply_all(&[r]).pop().unwrap_or_default()
    }

    /// For several at once, which takes far less than one after another.
    pub(crate) fn apply_all(&self, r: &[&[Vec3]]) -> Vec<Vec<Vec3>> {
        let (many, n) = (r.len(), r.first().map_or(0, |r| r.len()));
        // (single precision holds no very small numbers)
        let size = |r: &&[Vec3]| {
            r.par_iter()
                .map(|v| v.x.abs().max(v.y.abs()).max(v.z.abs()))
                .reduce(|| 0.0, f64::max)
        };
        let top: Vec<f64> = r
            .iter()
            .map(size)
            .map(|v| if v > 0.0 { v } else { 1.0 })
            .collect();
        let mut own = vec![[0.0f32; 3]; n * many];
        own.par_chunks_mut(many.max(1))
            .enumerate()
            .with_min_len(1024)
            .for_each(|(i, own)| {
                for ((o, r), top) in own.iter_mut().zip(r).zip(&top) {
                    *o = [r[i].x, r[i].y, r[i].z].map(|c| (c / top) as f32);
                }
            });
        let mut x = self.fine.damp(&own, None, many);
        let y = self.below(
            0,
            &self.fine.gather(&self.fine.left(&own, &x, many), many),
            many,
        );
        self.fine.spread(&y, &mut x, many);
        let x = self.fine.damp(&own, Some(x), many);
        (top.par_iter().enumerate())
            .map(|(k, top)| {
                let of = |v: &[f32; 3]| Vec3::new(v[0] as f64, v[1] as f64, v[2] as f64) * *top;
                x[k.min(x.len())..].iter().step_by(many).map(of).collect()
            })
            .collect()
    }

    fn below(&self, k: usize, r: &[[f32; M]], many: usize) -> Vec<[f32; M]> {
        let Some(l) = self.groups.get(k) else {
            return self.last(r, many);
        };
        let mut x = l.damp(r, None, many);
        let y = self.below(k + 1, &l.gather(&l.left(r, &x, many), many), many);
        l.spread(&y, &mut x, many);
        l.damp(r, Some(x), many)
    }

    fn last(&self, r: &[[f32; M]], many: usize) -> Vec<[f32; M]> {
        let (l, n) = (&self.chol, self.size);
        let one = |v: usize| -> Vec<[f32; M]> {
            let mut y: Vec<f64> = r[v..]
                .iter()
                .step_by(many)
                .flatten()
                .map(|v| *v as f64)
                .collect();
            for i in 0..n {
                let s: f64 = l[i * n..i * n + i].iter().zip(&y).map(|(a, b)| a * b).sum();
                y[i] = (y[i] - s) / l[i * n + i];
            }
            for i in (0..n).rev() {
                y[i] /= l[i * n + i];
                let v = y[i];
                for (k, l) in l[i * n..i * n + i].iter().enumerate() {
                    y[k] -= l * v;
                }
            }
            y.chunks_exact(M)
                .map(|c| std::array::from_fn(|k| c[k] as f32))
                .collect()
        };
        let all: Vec<Vec<[f32; M]>> = (0..many).into_par_iter().map(one).collect();
        (0..r.len()).map(|i| all[i % many][i / many]).collect()
    }
}

/// The motions of a node without those along a direction nothing beside it pulls it in: there
/// it is held.
fn left_to(own: &[(u32, Block<3, 3>)], i: u32, motions: Block<3, M>) -> Block<3, M> {
    let mut g = [[0.0; 3]; 3];
    for (_, b) in own.iter().filter(|e| e.0 != i) {
        for r in 0..3 {
            for c in 0..3 {
                g[r][c] += (0..3).map(|k| b[r][k] * b[c][k]).sum::<f64>();
            }
        }
    }
    let top = (0..3).map(|k| g[k][k]).fold(0.0, f64::max);
    if top <= 0.0 {
        return motions;
    }
    // directions it is pulled in, the strongest first
    let mut ways: Vec<Vec3> = Vec::new();
    for _ in 0..3 {
        let k = (0..3)
            .max_by(|a, b| g[*a][*a].total_cmp(&g[*b][*b]))
            .unwrap_or(0);
        let d = g[k][k];
        if d <= 1e-14 * top {
            break;
        }
        let v = [0, 1, 2].map(|r| g[r][k] / d.sqrt());
        for r in 0..3 {
            for c in 0..3 {
                g[r][c] -= v[r] * v[c];
            }
        }
        let mut v = Vec3::new(v[0], v[1], v[2]);
        for w in &ways {
            v = v - *w * v.dot(*w);
        }
        if v.length() > 0.0 {
            ways.push(v / v.length());
        }
    }
    if ways.len() == 3 {
        return motions;
    }
    let mut out = [[0.0; M]; 3];
    for m in 0..M {
        let v = Vec3::new(motions[0][m], motions[1][m], motions[2][m]);
        let w = ways.iter().fold(Vec3::ZERO, |a, w| a + *w * v.dot(*w));
        (out[0][m], out[1][m], out[2][m]) = (w.x, w.y, w.z);
    }
    out
}

fn strength<const B: usize>(b: &Block<B, B>) -> f64 {
    b.iter().flatten().map(|v| v * v).sum::<f64>().sqrt()
}

/// Nodes that hold on to each other strongly, as groups: the number of each node's
/// (`NONE` for one without stiffness), and how many there are.
fn grouped<const B: usize>(m: &Made<B>) -> (Vec<u32>, usize) {
    let n = m.row.len() - 1;
    let own: Vec<f64> = (0..n)
        .into_par_iter()
        .map(|i| {
            let k = (m.row[i]..m.row[i + 1]).find(|k| m.col[*k] as usize == i);
            k.map_or(0.0, |k| strength(&m.val[k]))
        })
        .collect();
    let strong: Vec<Vec<u32>> = (0..n)
        .into_par_iter()
        .map(|i| {
            let all = (m.row[i]..m.row[i + 1]).filter(|k| m.col[*k] as usize != i);
            let much =
                |k: &usize| strength(&m.val[*k]) > 0.03 * (own[i] * own[m.col[*k] as usize]).sqrt();
            all.filter(much).map(|k| m.col[k]).collect()
        })
        .collect();
    let mut to = vec![NONE; n];
    let mut count = 0u32;
    // whole neighbourhoods first
    for i in 0..n {
        if own[i] > 0.0
            && to[i] == NONE
            && strong[i].iter().all(|j| to[*j as usize] == NONE)
            && !strong[i].is_empty()
        {
            to[i] = count;
            strong[i].iter().for_each(|j| to[*j as usize] = count);
            count += 1;
        }
    }
    // the rest to the group they hold on to most
    let was = to.clone();
    for i in 0..n {
        if own[i] > 0.0 && to[i] == NONE {
            let near = (m.row[i]..m.row[i + 1]).filter(|k| was[m.col[*k] as usize] != NONE);
            let best = near.max_by(|a, b| strength(&m.val[*a]).total_cmp(&strength(&m.val[*b])));
            if let Some(k) = best {
                to[i] = was[m.col[k] as usize];
            }
        }
    }
    // and what is left among themselves
    for i in 0..n {
        if own[i] > 0.0 && to[i] == NONE {
            to[i] = count;
            strong[i].iter().for_each(|j| {
                if to[*j as usize] == NONE {
                    to[*j as usize] = count;
                }
            });
            count += 1;
        }
    }
    (to, count as usize)
}

/// Rows of blocks made one after another in `f`, in parallel.
#[allow(clippy::type_complexity)]
fn rows<T: Send + Sync + Copy>(
    n: usize,
    f: impl Fn(usize) -> Vec<(u32, T)> + Sync + Send,
) -> (Vec<usize>, Vec<u32>, Vec<T>) {
    let all: Vec<Vec<(u32, T)>> = (0..n).into_par_iter().with_min_len(32).map(f).collect();
    let mut row = Vec::with_capacity(n + 1);
    row.push(0);
    all.iter()
        .for_each(|r| row.push(row[row.len() - 1] + r.len()));
    let many = row[n];
    let (mut col, mut val) = (Vec::with_capacity(many), Vec::with_capacity(many));
    for r in all {
        for (c, v) in r {
            col.push(c);
            val.push(v);
        }
    }
    (row, col, val)
}

fn at<T: Copy>(all: &mut Vec<(u32, T)>, c: u32, none: T) -> &mut T {
    let k = match all.iter().position(|e| e.0 == c) {
        Some(k) => k,
        None => {
            all.push((c, none));
            all.len() - 1
        }
    };
    &mut all[k].1
}

/// A matrix as a level, and the matrix of the level below it.
fn level<const B: usize>(m: Made<B>) -> Option<(Level<B>, Made<M>)> {
    let n = m.row.len() - 1;
    let inv: Vec<Block<B, B>> = (0..n)
        .into_par_iter()
        .map(|i| {
            let k = (m.row[i]..m.row[i + 1]).find(|k| m.col[*k] as usize == i);
            k.map_or([[0.0; B]; B], |k| invert(&m.val[k]))
        })
        .collect();
    let (to, count) = grouped(&m);
    if count == 0 {
        return None;
    }
    // each group's motions made square to each other: what the nodes do for each, and what
    // the group's own motions are in those
    let mut of: Vec<Vec<u32>> = vec![Vec::new(); count];
    for (i, g) in to.iter().enumerate().filter(|g| *g.1 != NONE) {
        of[*g as usize].push(i as u32);
    }
    let square: Vec<(Vec<Block<B, M>>, Block<M, M>)> = of
        .par_iter()
        .map(|own| {
            let mut q: Vec<Block<B, M>> = own.iter().map(|i| m.rigid[*i as usize]).collect();
            let mut r = [[0.0; M]; M];
            let dot = |q: &[Block<B, M>], a: usize, b: usize| -> f64 {
                q.iter().flatten().map(|row| row[a] * row[b]).sum()
            };
            for c in 0..M {
                let was = dot(&q, c, c);
                for _ in 0..2 {
                    for p in 0..c {
                        let s = dot(&q, p, c);
                        r[p][c] += s;
                        q.iter_mut().flatten().for_each(|row| row[c] -= s * row[p]);
                    }
                }
                let l = dot(&q, c, c);
                // (a motion that is one of those before, for so few nodes)
                if l <= 1e-12 * was || l <= 0.0 {
                    q.iter_mut().flatten().for_each(|row| row[c] = 0.0);
                    continue;
                }
                let l = l.sqrt();
                r[c][c] = l;
                q.iter_mut().flatten().for_each(|row| row[c] /= l);
            }
            (q, r)
        })
        .collect();
    let mut plain = vec![[[0.0; M]; B]; n];
    for (own, (q, _)) in of.iter().zip(&square) {
        own.iter().zip(q).for_each(|(i, q)| plain[*i as usize] = *q);
    }
    let top = stretch(&m, &inv);
    // smoothed: (1 - ω D⁻¹ A) of that
    let by = 4.0 / 3.0 / top;
    let (prow, pcol, pval) = rows(n, |i| {
        let mut sums: Vec<(u32, Block<B, M>)> = Vec::with_capacity(8);
        for k in m.row[i]..m.row[i + 1] {
            let j = m.col[k] as usize;
            if to[j] != NONE {
                add(at(&mut sums, to[j], [[0.0; M]; B]), &m.val[k], &plain[j]);
            }
        }
        for (g, s) in &mut sums {
            let mut out = if to[i] == *g { plain[i] } else { [[0.0; M]; B] };
            let mut less = [[0.0; M]; B];
            add(&mut less, &inv[i], s);
            for p in 0..B {
                (0..M).for_each(|q| out[p][q] -= by * less[p][q]);
            }
            *s = out;
        }
        sums.sort_unstable_by_key(|s| s.0);
        sums
    });
    // whose rows each group is in
    let mut trow = vec![0usize; count + 1];
    pcol.iter().for_each(|g| trow[*g as usize + 1] += 1);
    (0..count).for_each(|g| trow[g + 1] += trow[g]);
    let mut fill = trow.clone();
    let mut tat = vec![(0u32, 0u32); pcol.len()];
    for i in 0..n {
        for k in prow[i]..prow[i + 1] {
            let g = pcol[k] as usize;
            tat[fill[g]] = (i as u32, k as u32);
            fill[g] += 1;
        }
    }
    // the groups' stiffness, some groups at a time so that what they share is made once
    let chunk = 48;
    let parts: Vec<Vec<Vec<(u32, Block<M, M>)>>> = (0..count.div_ceil(chunk))
        .into_par_iter()
        .map(|c| {
            let mut made: std::collections::HashMap<
                u32,
                Vec<(u32, Block<B, M>)>,
                crate::skin::Quick,
            > = Default::default();
            (c * chunk..((c + 1) * chunk).min(count))
                .map(|g| {
                    let mut out: Vec<(u32, Block<M, M>)> = Vec::with_capacity(40);
                    for (i, k) in &tat[trow[g]..trow[g + 1]] {
                        let own = made.entry(*i).or_insert_with(|| {
                            let i = *i as usize;
                            let mut sums = Vec::with_capacity(16);
                            for k in m.row[i]..m.row[i + 1] {
                                let j = m.col[k] as usize;
                                for l in prow[j]..prow[j + 1] {
                                    add(at(&mut sums, pcol[l], [[0.0; M]; B]), &m.val[k], &pval[l]);
                                }
                            }
                            sums
                        });
                        for (h, b) in own {
                            add_turned(at(&mut out, *h, [[0.0; M]; M]), &pval[*k as usize], b);
                        }
                    }
                    out.sort_unstable_by_key(|e| e.0);
                    // motions the group does not have
                    if let Some(own) = out.iter_mut().find(|e| e.0 as usize == g) {
                        for q in 0..M {
                            if square[g].1[q][q] == 0.0 {
                                own.1[q] = [0.0; M];
                                own.1.iter_mut().for_each(|r| r[q] = 0.0);
                            }
                        }
                    }
                    out
                })
                .collect()
        })
        .collect();
    let mut row = vec![0];
    let (mut col, mut val) = (Vec::new(), Vec::new());
    for r in parts.into_iter().flatten() {
        for (c, v) in r {
            col.push(c);
            val.push(v);
        }
        row.push(col.len());
    }
    let below = Made {
        row,
        col,
        val,
        rigid: square.iter().map(|s| s.1).collect(),
    };
    let own = Level {
        a: Rows {
            row: m.row,
            col: m.col,
            val: m.val.par_iter().map(small).collect(),
        },
        inv: inv.par_iter().map(small).collect(),
        top: top as f32,
        down: Rows {
            row: prow,
            col: pcol,
            val: pval.par_iter().map(small).collect(),
        },
        turned: (trow, tat),
    };
    Some((own, below))
}

/// About the largest number `D⁻¹ A` stretches anything by.
fn stretch<const B: usize>(m: &Made<B>, inv: &[Block<B, B>]) -> f64 {
    let n = inv.len();
    // (numbers without a pattern, the same every time)
    let mut seed = 0x2545_F491_4F6C_DD1Du64;
    let mut x: Vec<[f64; B]> = (0..n)
        .map(|_| {
            std::array::from_fn(|_| {
                seed ^= seed << 13;
                seed ^= seed >> 7;
                seed ^= seed << 17;
                (seed >> 11) as f64 / (1u64 << 53) as f64 - 0.5
            })
        })
        .collect();
    let mut top = 1.0;
    for _ in 0..15 {
        let y: Vec<[f64; B]> = (0..n)
            .into_par_iter()
            .with_min_len(256)
            .map(|i| {
                let mut s = [0.0; B];
                for k in m.row[i]..m.row[i + 1] {
                    let (b, v) = (&m.val[k], &x[m.col[k] as usize]);
                    for p in 0..B {
                        s[p] += (0..B).map(|q| b[p][q] * v[q]).sum::<f64>();
                    }
                }
                std::array::from_fn(|p| (0..B).map(|q| inv[i][p][q] * s[q]).sum())
            })
            .collect();
        let long = |v: &[[f64; B]]| {
            v.par_iter()
                .map(|r| r.iter().map(|c| c * c).sum::<f64>())
                .sum::<f64>()
                .sqrt()
        };
        let (was, now) = (long(&x), long(&y));
        if now <= 0.0 {
            return 1.0;
        }
        top = now / was.max(1e-300);
        x = y;
        x.par_iter_mut()
            .for_each(|r| r.iter_mut().for_each(|c| *c /= now));
    }
    // (it is come to from below)
    1.1 * top
}

/// The Cholesky factor of the last level, and its size.
fn factor(m: &Made<M>) -> Option<(Vec<f64>, usize)> {
    let n = M * (m.row.len() - 1);
    let mut a = vec![0.0; n * n];
    for i in 0..m.row.len() - 1 {
        for k in m.row[i]..m.row[i + 1] {
            let j = m.col[k] as usize;
            for p in 0..M {
                for q in 0..M {
                    a[(M * i + p) * n + M * j + q] = m.val[k][p][q];
                }
            }
        }
    }
    let mean = (0..n).map(|d| a[d * n + d]).sum::<f64>() / n as f64;
    for d in 0..n {
        if a[d * n + d] <= 1e-13 * mean {
            for e in 0..n {
                a[d * n + e] = 0.0;
                a[e * n + d] = 0.0;
            }
            a[d * n + d] = mean;
        }
    }
    for j in 0..n {
        let s = a[j * n + j] - a[j * n..j * n + j].iter().map(|v| v * v).sum::<f64>();
        if s.is_nan() || s <= 0.0 {
            return None;
        }
        let d = s.sqrt();
        a[j * n + j] = d;
        let (head, tail) = a.split_at_mut((j + 1) * n);
        let own = &head[j * n..j * n + j];
        tail.par_chunks_mut(n).with_min_len(16).for_each(|row| {
            let s: f64 = row[..j].iter().zip(own).map(|(a, b)| a * b).sum();
            row[j] = (row[j] - s) / d;
        });
    }
    Some((a, n))
}
