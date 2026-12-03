//! Linear buckling: the factors λ by which a reference load can be multiplied before the part
//! buckles, where the stiffness less the geometric stiffness of the stresses the load causes
//! turns singular: K φ = −λ K_G(σ) φ. They are found as the largest μ = 1/λ of the pencil
//! −K_G φ = μ K φ (K positive definite once held) by subspace iteration: every step solves with K
//! (preconditioned conjugate gradients) for a block of vectors, then a Rayleigh–Ritz step on
//! the block.

use crate::mesh::{gauss4, shape_derivs, Tet10Mesh};
use crate::precond::TwoLevel;
use crate::solve::{coarse_size, inv3, mul3, solve, stiffness, Bsr, Problem, Solution};
use nurbix_nurbs::Vec3;
use rayon::prelude::*;

/// One buckling mode.
#[derive(Clone, Debug, Default)]
pub struct BucklingMode {
    /// The load factor: the reference load times this buckles the part.
    pub factor: f64,
    /// Displacement of every node, scaled so the largest is 1 long.
    pub shape: Vec<Vec3>,
}

#[derive(Clone, Debug, Default)]
pub struct Buckling {
    /// The lowest positive load factors, ascending.
    pub modes: Vec<BucklingMode>,
    /// The static solution under the reference load.
    pub reference: Solution,
    pub iterations: usize,
}

/// Spatial derivatives of the shape functions at `l` and the Jacobian determinant.
fn derivs(x: &[Vec3; 10], l: [f64; 4]) -> Option<([Vec3; 10], f64)> {
    let d = shape_derivs(l);
    let mut j = [Vec3::ZERO; 3];
    for n in 0..10 {
        for k in 0..3 {
            j[k] += x[n] * d[n][k];
        }
    }
    let det = j[0].cross(j[1]).dot(j[2]);
    if det <= 0.0 {
        return None;
    }
    let inv = [
        j[1].cross(j[2]) * (1.0 / det),
        j[2].cross(j[0]) * (1.0 / det),
        j[0].cross(j[1]) * (1.0 / det),
    ];
    let mut g = [Vec3::ZERO; 10];
    for n in 0..10 {
        g[n] = inv[0] * d[n][0] + inv[1] * d[n][1] + inv[2] * d[n][2];
    }
    Some((g, det))
}

/// The geometric stiffness of the stresses from displacements `u`, in K's pattern: each node
/// pair's block is ∫ ∇N_a · σ ∇N_b dV times the identity.
fn geometric(mesh: &Tet10Mesh, k: &Bsr, d: &[[f64; 6]; 6], u: &[Vec3]) -> Result<Bsr, String> {
    let mut kg = Bsr {
        row: k.row.clone(),
        col: k.col.clone(),
        val: vec![[[0.0; 3]; 3]; k.val.len()],
    };
    for e in &mesh.elems {
        let x = e.map(|i| mesh.nodes[i as usize]);
        let ue = e.map(|i| u[i as usize]);
        for (l, w) in gauss4() {
            let (g, det) = derivs(&x, l).ok_or("an element is turned inside out")?;
            // strain (Voigt, engineering shears), then stress
            let mut eps = [0.0; 6];
            for n in 0..10 {
                let (dn, v) = (g[n], ue[n]);
                eps[0] += dn.x * v.x;
                eps[1] += dn.y * v.y;
                eps[2] += dn.z * v.z;
                eps[3] += dn.y * v.x + dn.x * v.y;
                eps[4] += dn.z * v.y + dn.y * v.z;
                eps[5] += dn.z * v.x + dn.x * v.z;
            }
            let s: Vec<f64> = (0..6)
                .map(|i| (0..6).map(|m| d[i][m] * eps[m]).sum())
                .collect();
            let sig = [[s[0], s[3], s[5]], [s[3], s[1], s[4]], [s[5], s[4], s[2]]];
            let wd = w * det;
            for a in 0..10 {
                let ga = [g[a].x, g[a].y, g[a].z];
                // σ ∇N_a
                let sa: Vec<f64> = (0..3)
                    .map(|i| (0..3).map(|j| sig[i][j] * ga[j]).sum())
                    .collect();
                for b in 0..10 {
                    let v = wd * (sa[0] * g[b].x + sa[1] * g[b].y + sa[2] * g[b].z);
                    let blk = &mut kg.val[k.find(e[a], e[b])];
                    for c in 0..3 {
                        blk[c][c] += v;
                    }
                }
            }
        }
    }
    Ok(kg)
}

fn dot(a: &[Vec3], b: &[Vec3]) -> f64 {
    a.par_iter().zip(b).map(|(x, y)| x.dot(*y)).sum()
}

/// The lowest `count` positive load factors of the problem's loads and the part held at its
/// fixed nodes, to a relative change of `tol` between iterations.
pub fn buckling(p: &Problem, count: usize, tol: f64) -> Result<Buckling, String> {
    let mesh = p.mesh;
    let nn = mesh.nodes.len();
    if count == 0 {
        return Err("nothing to find".into());
    }
    let reference = solve(p, 1e-10)?;
    let k = stiffness(mesh, &p.material)?;
    let kg = geometric(mesh, &k, &p.material.d(), &reference.displacement)?;
    let mut free = vec![true; nn];
    for &i in &p.fixed {
        free[i as usize] = false;
    }
    let mask = |v: &mut [Vec3]| {
        for (x, f) in v.iter_mut().zip(&free) {
            if !f {
                *x = Vec3::ZERO;
            }
        }
    };
    let two = TwoLevel::new(&k, None, &mesh.nodes, &free, coarse_size(nn));
    let pre: Vec<[[f64; 3]; 3]> = (0..nn)
        .map(|i| {
            if free[i] {
                inv3(&k.val[k.find(i as u32, i as u32)])
            } else {
                [[0.0; 3]; 3]
            }
        })
        .collect();
    let precondition = |r: &[Vec3]| -> Vec<Vec3> {
        match &two {
            Some(t) => t.apply(r),
            None => r.par_iter().zip(&pre).map(|(ri, m)| mul3(m, *ri)).collect(),
        }
    };
    // K x = b on the free nodes
    let solve_k = |b: &[Vec3]| -> Result<Vec<Vec3>, String> {
        let mut r = b.to_vec();
        mask(&mut r);
        let bn = dot(&r, &r).sqrt();
        let mut x = vec![Vec3::ZERO; nn];
        if bn == 0.0 {
            return Ok(x);
        }
        let mut z = precondition(&r);
        let mut dir = z.clone();
        let mut rz = dot(&r, &z);
        let mut q = vec![Vec3::ZERO; nn];
        for _ in 0..20_000 {
            k.mul(&dir, &mut q);
            mask(&mut q);
            let pq = dot(&dir, &q);
            if pq <= 0.0 {
                return Err("the stiffness is singular: the part is not held well enough".into());
            }
            let alpha = rz / pq;
            x.par_iter_mut()
                .zip(&dir)
                .for_each(|(xi, di)| *xi += *di * alpha);
            r.par_iter_mut()
                .zip(&q)
                .for_each(|(ri, qi)| *ri = *ri - *qi * alpha);
            if dot(&r, &r).sqrt() < 1e-10 * bn {
                return Ok(x);
            }
            z = precondition(&r);
            let rz_new = dot(&r, &z);
            let beta = rz_new / rz;
            rz = rz_new;
            dir.par_iter_mut()
                .zip(&z)
                .for_each(|(di, zi)| *di = *zi + *di * beta);
        }
        Err("the solver did not converge".into())
    };
    let apply = |m: &Bsr, x: &[Vec3]| -> Vec<Vec3> {
        let mut y = vec![Vec3::ZERO; nn];
        m.mul(x, &mut y);
        mask(&mut y);
        y
    };
    // the block: a few more vectors than asked for, started from noise
    let width = (count + 4).max(2 * count);
    let mut block: Vec<Vec<Vec3>> = (0..width)
        .map(|v| {
            let mut x: Vec<Vec3> = (0..nn)
                .map(|i| {
                    Vec3::new(
                        crate::modal::noise(i, 0, v),
                        crate::modal::noise(i, 1, v),
                        crate::modal::noise(i, 2, v),
                    )
                })
                .collect();
            mask(&mut x);
            x
        })
        .collect();
    let mut last: Vec<f64> = Vec::new();
    let mut iterations = 0;
    let mut values = Vec::new();
    for it in 0..300 {
        iterations = it + 1;
        // Y = K⁻¹ (−K_G) X
        let y: Vec<Vec<Vec3>> = block
            .iter()
            .map(|x| {
                let g: Vec<Vec3> = apply(&kg, x).into_iter().map(|v| v * -1.0).collect();
                solve_k(&g)
            })
            .collect::<Result<_, _>>()?;
        // Rayleigh–Ritz of (−K_G, K) on span Y
        let ky: Vec<Vec<Vec3>> = y.iter().map(|v| apply(&k, v)).collect();
        let gy: Vec<Vec<Vec3>> = y
            .iter()
            .map(|v| apply(&kg, v).into_iter().map(|w| w * -1.0).collect())
            .collect();
        let n = y.len();
        let ga: Vec<Vec<f64>> = (0..n)
            .map(|i| (0..n).map(|j| dot(&y[i], &gy[j])).collect())
            .collect();
        let gb: Vec<Vec<f64>> = (0..n)
            .map(|i| (0..n).map(|j| dot(&y[i], &ky[j])).collect())
            .collect();
        let sym = |m: Vec<Vec<f64>>| -> Vec<Vec<f64>> {
            (0..n)
                .map(|i| (0..n).map(|j| 0.5 * (m[i][j] + m[j][i])).collect())
                .collect()
        };
        let (mu, c) =
            crate::modal::ritz(sym(ga), sym(gb)).ok_or("the subspace lost its independence")?;
        // largest first
        let order: Vec<usize> = (0..n).rev().collect();
        block = order
            .iter()
            .map(|&col| {
                let mut v = vec![Vec3::ZERO; nn];
                for (i, yi) in y.iter().enumerate() {
                    let a = c[i][col];
                    v.par_iter_mut().zip(yi).for_each(|(vi, w)| *vi += *w * a);
                }
                v
            })
            .collect();
        values = order.iter().map(|&i| mu[i]).collect::<Vec<f64>>();
        // settled when the largest `count` (of either sign: under tension there are no positive
        // ones) stop moving, against the largest of them
        let wanted: Vec<f64> = values.iter().copied().take(count).collect();
        let scale = wanted
            .iter()
            .map(|m| m.abs())
            .fold(0.0, f64::max)
            .max(1e-300);
        let settled = last.len() == count
            && wanted
                .iter()
                .zip(&last)
                .all(|(a, b)| (a - b).abs() <= tol * scale);
        last = wanted;
        if settled {
            break;
        }
    }
    let modes: Vec<BucklingMode> = values
        .iter()
        .zip(&block)
        .filter(|(m, _)| **m > 0.0)
        .take(count)
        .map(|(m, v)| {
            let big = v.iter().map(|w| w.length()).fold(0.0, f64::max).max(1e-300);
            BucklingMode {
                factor: 1.0 / m,
                shape: v.iter().map(|w| *w / big).collect(),
            }
        })
        .collect();
    if modes.is_empty() {
        return Err("the load does not buckle the part (no compression)".into());
    }
    Ok(Buckling {
        modes,
        reference,
        iterations,
    })
}
