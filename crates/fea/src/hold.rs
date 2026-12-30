//! What holds a part: nodes held in every direction, and nodes that may slide but not leave
//! along given directions (a face on a slide, a bore on its pin).

use crate::solve::Bsr;
use nurbix_nurbs::Vec3;
use rayon::prelude::*;
use std::collections::HashMap;

type M3 = [[f64; 3]; 3];

/// The supports of a mesh, node by node.
#[derive(Clone)]
pub(crate) struct Hold {
    /// Nodes that can move in some direction.
    pub(crate) free: Vec<bool>,
    /// Those of them that cannot in all: the projection onto the directions left.
    part: HashMap<u32, M3>,
}

impl Hold {
    /// `slides`: nodes with a direction they cannot move along (a node may have several).
    pub(crate) fn new(nn: usize, fixed: &[u32], slides: &[(u32, Vec3)]) -> Hold {
        let mut free = vec![true; nn];
        for &i in fixed {
            free[i as usize] = false;
        }
        let mut held: HashMap<u32, Vec<Vec3>> = HashMap::new();
        for &(i, n) in slides {
            if !free[i as usize] || n.length() == 0.0 {
                continue;
            }
            let own = held.entry(i).or_default();
            let mut r = n / n.length();
            for o in own.iter() {
                r = r - *o * r.dot(*o);
            }
            // (nearly the same direction, as on a round face's facets, holds nothing more)
            if r.length() > 0.05 {
                own.push(r / r.length());
            }
        }
        let mut part = HashMap::new();
        for (i, own) in held {
            if own.len() == 3 {
                free[i as usize] = false;
                continue;
            }
            let mut p = [[0.0; 3]; 3];
            for (r, row) in p.iter_mut().enumerate() {
                for (c, v) in row.iter_mut().enumerate() {
                    *v = if r == c { 1.0 } else { 0.0 };
                    for o in &own {
                        *v -= axis(*o, r) * axis(*o, c);
                    }
                }
            }
            part.insert(i, p);
        }
        Hold { free, part }
    }

    /// The movements the supports leave.
    pub(crate) fn mask(&self, v: &mut [Vec3]) {
        v.par_iter_mut().zip(&self.free).for_each(|(x, &f)| {
            if !f {
                *x = Vec3::ZERO;
            }
        });
        for (i, p) in &self.part {
            let x = &mut v[*i as usize];
            *x = crate::solve::mul3(p, *x);
        }
    }

    /// The stiffness seen by the movements that are left; along the held directions of a node
    /// that slides it is that of the node itself, which keeps the matrix definite.
    pub(crate) fn fit(&self, k: &mut Bsr) {
        if self.part.is_empty() {
            return;
        }
        let (row, col) = (&k.row, &k.col);
        let mut rest: &mut [M3] = &mut k.val;
        let mut rows = Vec::with_capacity(row.len());
        for i in 0..row.len() - 1 {
            let (a, b) = rest.split_at_mut(row[i + 1] - row[i]);
            rows.push(a);
            rest = b;
        }
        rows.into_par_iter().enumerate().for_each(|(i, vals)| {
            let own = self.part.get(&(i as u32));
            for (at, v) in (row[i]..row[i + 1]).zip(vals) {
                let j = col[at];
                let other = self.part.get(&j);
                if own.is_none() && other.is_none() {
                    continue;
                }
                let stiff = (v[0][0] + v[1][1] + v[2][2]) / 3.0;
                if let Some(p) = own {
                    *v = times(p, v);
                }
                if let Some(p) = other {
                    *v = times(v, p);
                }
                if let (Some(p), true) = (own, j as usize == i) {
                    for r in 0..3 {
                        for c in 0..3 {
                            v[r][c] += stiff * (if r == c { 1.0 } else { 0.0 } - p[r][c]);
                        }
                    }
                }
            }
        });
    }

    /// Whether each node is held in every direction.
    pub(crate) fn fixed(&self) -> Vec<bool> {
        self.free.iter().map(|f| !f).collect()
    }

    /// Whether a node is held in some direction.
    pub(crate) fn holds(&self, i: usize) -> bool {
        !self.free[i] || self.part.contains_key(&(i as u32))
    }

    /// The motions of the whole (three shifts, three turns about the middle of the nodes in
    /// units of their extent) that nothing holds, each as the shares of the six.
    pub(crate) fn loose(&self, nodes: &[Vec3]) -> Vec<[f64; 6]> {
        let (c, size) = extent(nodes);
        let mut a = [[0.0; 6]; 6];
        let mut count = 0.0f64;
        let mut hold = |i: usize, n: Vec3| {
            let d = (nodes[i] - c) / size;
            let m = d.cross(n);
            let g = [n.x, n.y, n.z, m.x, m.y, m.z];
            for r in 0..6 {
                for k in 0..6 {
                    a[r][k] += g[r] * g[k];
                }
            }
            count += 1.0;
        };
        for (i, f) in self.free.iter().enumerate() {
            if !f {
                for k in 0..3 {
                    hold(i, rigid(k, Vec3::ZERO));
                }
            }
        }
        for (i, p) in &self.part {
            for k in 0..3 {
                let e = rigid(k, Vec3::ZERO);
                hold(*i as usize, e - crate::solve::mul3(p, e));
            }
        }
        let (values, vectors) = eigen6(a);
        let none = 1e-7 * count.max(1.0);
        (0..6)
            .filter(|&k| values[k] <= none)
            .map(|k| std::array::from_fn(|r| vectors[r][k]))
            .collect()
    }
}

/// The middle and the extent of the nodes.
pub(crate) fn extent(nodes: &[Vec3]) -> (Vec3, f64) {
    let c = nodes.iter().fold(Vec3::ZERO, |a, p| a + *p) * (1.0 / nodes.len().max(1) as f64);
    let size = nodes.iter().map(|p| (*p - c).length()).fold(0.0, f64::max);
    (c, size.max(1e-300))
}

/// The motion `k` of a rigid body at `d` from its middle.
pub(crate) fn rigid(k: usize, d: Vec3) -> Vec3 {
    match k {
        0 => Vec3::new(1.0, 0.0, 0.0),
        1 => Vec3::new(0.0, 1.0, 0.0),
        2 => Vec3::new(0.0, 0.0, 1.0),
        3 => Vec3::new(0.0, -d.z, d.y),
        4 => Vec3::new(d.z, 0.0, -d.x),
        _ => Vec3::new(-d.y, d.x, 0.0),
    }
}

fn axis(v: Vec3, k: usize) -> f64 {
    [v.x, v.y, v.z][k]
}

fn times(a: &M3, b: &M3) -> M3 {
    std::array::from_fn(|r| std::array::from_fn(|c| (0..3).map(|k| a[r][k] * b[k][c]).sum()))
}

/// The eigenvalues of a symmetric 6 × 6 matrix and its eigenvectors (columns), by Jacobi's
/// rotations.
fn eigen6(mut a: [[f64; 6]; 6]) -> ([f64; 6], [[f64; 6]; 6]) {
    let mut v = [[0.0; 6]; 6];
    for (k, row) in v.iter_mut().enumerate() {
        row[k] = 1.0;
    }
    for _ in 0..60 {
        let off: f64 = (0..6)
            .flat_map(|r| (0..r).map(move |c| (r, c)))
            .map(|(r, c)| a[r][c] * a[r][c])
            .sum();
        let size: f64 = (0..6).map(|k| a[k][k] * a[k][k]).sum();
        if off <= 1e-30 * size {
            break;
        }
        for p in 0..6 {
            for q in p + 1..6 {
                if a[p][q] == 0.0 {
                    continue;
                }
                let t = (a[q][q] - a[p][p]) / (2.0 * a[p][q]);
                let t = if t >= 0.0 { 1.0 } else { -1.0 } / (t.abs() + (t * t + 1.0).sqrt());
                let c = 1.0 / (t * t + 1.0).sqrt();
                let s = t * c;
                for k in 0..6 {
                    let (x, y) = (a[k][p], a[k][q]);
                    (a[k][p], a[k][q]) = (c * x - s * y, s * x + c * y);
                }
                for k in 0..6 {
                    let (x, y) = (a[p][k], a[q][k]);
                    (a[p][k], a[q][k]) = (c * x - s * y, s * x + c * y);
                }
                for row in &mut v {
                    let (x, y) = (row[p], row[q]);
                    (row[p], row[q]) = (c * x - s * y, s * x + c * y);
                }
            }
        }
    }
    (std::array::from_fn(|k| a[k][k]), v)
}
