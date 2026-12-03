//! A two-level preconditioner for elasticity: the inverse of every node's own block, plus a
//! coarse correction on the rigid motions (three shifts, three turns) of aggregates of nodes
//! close together. The node blocks damp what varies from node to node; the coarse level
//! carries what varies slowly across the part, which point smoothers barely touch.

use crate::solve::{inv3, mul3, Bsr};
use nurbix_nurbs::Vec3;
use rayon::prelude::*;

pub(crate) struct TwoLevel {
    /// Inverse diagonal blocks (zero at held nodes).
    jacobi: Vec<[[f64; 3]; 3]>,
    /// Aggregate of every free node (`u32::MAX` for a held one).
    agg: Vec<u32>,
    centre: Vec<Vec3>,
    scale: Vec<f64>,
    /// Cholesky factor of the coarse matrix (dense, lower, row-major).
    chol: Vec<f64>,
    nc: usize,
    nodes: Vec<Vec3>,
}

/// The rigid motion `k` (0..3 shifts along x, y, z; 3..6 turns about them) of an aggregate at
/// offset `d` from its centre, in units of its size.
fn rigid(k: usize, d: Vec3) -> Vec3 {
    match k {
        0 => Vec3::new(1.0, 0.0, 0.0),
        1 => Vec3::new(0.0, 1.0, 0.0),
        2 => Vec3::new(0.0, 0.0, 1.0),
        3 => Vec3::new(0.0, -d.z, d.y),
        4 => Vec3::new(d.z, 0.0, -d.x),
        _ => Vec3::new(-d.y, d.x, 0.0),
    }
}

impl TwoLevel {
    /// For `K + shift · M` (`mass`: one number per node pair in K's pattern), held nodes left
    /// out, with about `target` aggregates. `None` when the coarse matrix cannot be factored.
    pub(crate) fn new(
        k: &Bsr,
        mass: Option<(&[f64], f64)>,
        nodes: &[Vec3],
        free: &[bool],
        target: usize,
    ) -> Option<TwoLevel> {
        let nn = nodes.len();
        let block = |at: usize| {
            let mut b = k.val[at];
            if let Some((m, s)) = mass {
                for c in 0..3 {
                    b[c][c] += s * m[at];
                }
            }
            b
        };
        let jacobi: Vec<[[f64; 3]; 3]> = (0..nn)
            .map(|i| {
                if free[i] {
                    inv3(&block(k.find(i as u32, i as u32)))
                } else {
                    [[0.0; 3]; 3]
                }
            })
            .collect();
        // aggregates: the free nodes binned by a grid of cubes, about `target` of them filled
        let pts: Vec<Vec3> = (0..nn).filter(|&i| free[i]).map(|i| nodes[i]).collect();
        if pts.is_empty() {
            return None;
        }
        let (lo, hi) = pts.iter().fold(
            (
                Vec3::new(f64::MAX, f64::MAX, f64::MAX),
                Vec3::new(f64::MIN, f64::MIN, f64::MIN),
            ),
            |(lo, hi), p| {
                (
                    Vec3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z)),
                    Vec3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z)),
                )
            },
        );
        let ext = hi - lo;
        let bin = |cell: f64| -> std::collections::HashMap<(i64, i64, i64), u32> {
            let mut ids = std::collections::HashMap::new();
            for p in &pts {
                let key = (
                    ((p.x - lo.x) / cell) as i64,
                    ((p.y - lo.y) / cell) as i64,
                    ((p.z - lo.z) / cell) as i64,
                );
                let next = ids.len() as u32;
                ids.entry(key).or_insert(next);
            }
            ids
        };
        // the cell size that fills about `target` cells (the part may be hollow or thin)
        let vol = (ext.x.max(1e-9) * ext.y.max(1e-9) * ext.z.max(1e-9)).max(1e-300);
        let mut cell = (vol / target.max(1) as f64).cbrt();
        for _ in 0..12 {
            let n = bin(cell).len();
            if n as f64 > 1.5 * target as f64 {
                cell *= 1.25;
            } else if (n as f64) < 0.6 * target as f64 {
                cell *= 0.8;
            } else {
                break;
            }
        }
        let ids = bin(cell);
        let na = ids.len();
        let mut agg = vec![u32::MAX; nn];
        let mut centre = vec![Vec3::ZERO; na];
        let mut count = vec![0usize; na];
        for i in 0..nn {
            if !free[i] {
                continue;
            }
            let p = nodes[i];
            let key = (
                ((p.x - lo.x) / cell) as i64,
                ((p.y - lo.y) / cell) as i64,
                ((p.z - lo.z) / cell) as i64,
            );
            let a = ids[&key];
            agg[i] = a;
            centre[a as usize] += p;
            count[a as usize] += 1;
        }
        for a in 0..na {
            centre[a] = centre[a] * (1.0 / count[a].max(1) as f64);
        }
        let scale = vec![cell; na];
        // the coarse matrix Pᵀ A P, one pass over the blocks of A
        let nc = 6 * na;
        let mut ac = vec![0.0; nc * nc];
        for i in 0..nn {
            let a = agg[i];
            if a == u32::MAX {
                continue;
            }
            let di = (nodes[i] - centre[a as usize]) * (1.0 / scale[a as usize]);
            let pi: [Vec3; 6] = std::array::from_fn(|r| rigid(r, di));
            for at in k.row[i]..k.row[i + 1] {
                let j = k.col[at] as usize;
                let b = agg[j];
                if b == u32::MAX {
                    continue;
                }
                let dj = (nodes[j] - centre[b as usize]) * (1.0 / scale[b as usize]);
                let blk = block(at);
                for s in 0..6 {
                    let pj = mul3(&blk, rigid(s, dj));
                    for (r, pr) in pi.iter().enumerate() {
                        ac[(6 * a as usize + r) * nc + 6 * b as usize + s] += pr.dot(pj);
                    }
                }
            }
        }
        // motions that move nothing (an aggregate along a line cannot turn about it) are cut
        let mean = (0..nc).map(|d| ac[d * nc + d]).sum::<f64>() / nc as f64;
        for d in 0..nc {
            if ac[d * nc + d] <= 1e-10 * mean {
                for e in 0..nc {
                    ac[d * nc + e] = 0.0;
                    ac[e * nc + d] = 0.0;
                }
                ac[d * nc + d] = 1.0;
            }
        }
        // dense Cholesky, rows in parallel
        for j in 0..nc {
            let s = ac[j * nc + j] - (0..j).map(|k| ac[j * nc + k] * ac[j * nc + k]).sum::<f64>();
            if s.is_nan() || s <= 0.0 {
                return None;
            }
            let d = s.sqrt();
            ac[j * nc + j] = d;
            let (head, tail) = ac.split_at_mut((j + 1) * nc);
            let row_j = &head[j * nc..j * nc + j];
            tail.par_chunks_mut(nc).for_each(|row| {
                let s: f64 = (0..j).map(|k| row[k] * row_j[k]).sum();
                row[j] = (row[j] - s) / d;
            });
        }
        Some(TwoLevel {
            jacobi,
            agg,
            centre,
            scale,
            chol: ac,
            nc,
            nodes: nodes.to_vec(),
        })
    }

    /// `B r`: the node blocks' inverses plus the coarse correction.
    pub(crate) fn apply(&self, r: &[Vec3]) -> Vec<Vec3> {
        let nc = self.nc;
        let offset = |i: usize| {
            let a = self.agg[i] as usize;
            (self.nodes[i] - self.centre[a]) * (1.0 / self.scale[a])
        };
        // Pᵀ r
        let mut y = vec![0.0; nc];
        for (i, ri) in r.iter().enumerate() {
            let a = self.agg[i];
            if a == u32::MAX {
                continue;
            }
            let d = offset(i);
            for s in 0..6 {
                y[6 * a as usize + s] += rigid(s, d).dot(*ri);
            }
        }
        // the coarse solve: L Lᵀ y = Pᵀ r
        let l = &self.chol;
        for i in 0..nc {
            let s: f64 = (0..i).map(|k| l[i * nc + k] * y[k]).sum();
            y[i] = (y[i] - s) / l[i * nc + i];
        }
        for i in (0..nc).rev() {
            let s: f64 = (i + 1..nc).map(|k| l[k * nc + i] * y[k]).sum();
            y[i] = (y[i] - s) / l[i * nc + i];
        }
        // the node blocks, plus P y
        (0..r.len())
            .into_par_iter()
            .map(|i| {
                let a = self.agg[i];
                if a == u32::MAX {
                    return Vec3::ZERO;
                }
                let d = offset(i);
                let mut z = mul3(&self.jacobi[i], r[i]);
                for s in 0..6 {
                    z += rigid(s, d) * y[6 * a as usize + s];
                }
                z
            })
            .collect()
    }
}
