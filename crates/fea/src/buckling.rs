//! Linear buckling: the factors λ by which a reference load can be multiplied before the part
//! buckles, where the stiffness less the geometric stiffness of the stresses the load causes
//! turns singular: K φ = −λ K_G(σ) φ. They are found as the largest μ = 1/λ of the pencil
//! −K_G φ = μ K φ (K positive definite once held) by subspace iteration: every step solves with K
//! (preconditioned conjugate gradients) for a block of vectors, then a Rayleigh–Ritz step on
//! the block.

use crate::mesh::{gauss4, shape_derivs, Tet10Mesh};
use crate::modal::{lowest, Near, Ops, Until};
use crate::precond::Levels;
use crate::solve::{inv3, solve, stiffness, Bsr, Problem, Solution};
use nurbix_nurbs::Vec3;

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
fn geometric(
    mesh: &Tet10Mesh,
    k: &Bsr,
    d: &[[f64; 6]; 6],
    u: &[Vec3],
    bulk: &crate::Bulk,
) -> Result<Bsr, String> {
    let mut kg = Bsr {
        row: k.row.clone(),
        col: k.col.clone(),
        val: vec![[[0.0; 3]; 3]; k.val.len()],
        ranks: Vec::new(),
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
            let grown = bulk.grown(e, l);
            (0..3).for_each(|k| eps[k] -= grown);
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

/// The lowest `count` positive load factors of the problem's loads and the part held at its
/// fixed nodes, to a relative error of about `tol`.
pub fn buckling(p: &Problem, count: usize, tol: f64) -> Result<Buckling, String> {
    let mesh = p.mesh;
    let nn = mesh.nodes.len();
    if count == 0 {
        return Err("nothing to find".into());
    }
    let reference = solve(p, 1e-10)?;
    let mut k = stiffness(mesh, &p.material)?;
    let kg = geometric(mesh, &k, &p.material.d(), &reference.displacement, &p.bulk)?;
    let hold = crate::solve::held(p)?;
    hold.fit(&mut k);
    let free = &hold.free;
    let pre: Vec<[[f64; 3]; 3]> = (0..nn)
        .map(|i| match free[i] {
            true => inv3(&k.val[k.find(i as u32, i as u32)]),
            false => [[0.0; 3]; 3],
        })
        .collect();
    let times = |x: &[&[Vec3]]| k.mul_all(x);
    let near = Near {
        k: &times,
        hold: &hold,
        pre,
        two: Levels::new(&k, None, &mesh.nodes, free),
    };
    // K_G x = -(1/λ) K x: the lowest of those are the loads the part buckles at first
    let ops = Ops {
        k: &|x| kg.mul_all(x),
        m: &times,
        hold: &hold,
        near: &|r| near.of(r, 2),
    };
    let found = lowest(&ops, count, &[], Until::Work(tol.sqrt().min(0.01)))?;
    let size = found.values.iter().fold(0.0f64, |a, v| a.max(v.abs()));
    let modes: Vec<BucklingMode> = found
        .values
        .iter()
        .zip(&found.vectors)
        .map(|(l, v)| (-l, v))
        .filter(|(m, _)| *m > 1e-9 * size && *m > 0.0)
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
        iterations: found.rounds,
    })
}
