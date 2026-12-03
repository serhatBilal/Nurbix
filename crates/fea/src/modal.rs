//! Natural frequencies and mode shapes: the lowest eigenpairs of K φ = ω² M φ with the
//! consistent mass of the quadratic tetrahedra, found by LOBPCG (block locally optimal
//! preconditioned conjugate gradients; the preconditioner a few conjugate gradient steps on
//! the stiffness).

use crate::mesh::{jacobian_det, Tet10Mesh, EDGES};
use crate::precond::TwoLevel;
use crate::solve::{coarse_size, inv3, mul3, stiffness, Bsr, Material};
use nurbix_nurbs::Vec3;
use rayon::prelude::*;

/// One mode of vibration.
#[derive(Clone, Debug, Default)]
pub struct Mode {
    /// Natural frequency (Hz, with millimetres, MPa and t/mm³).
    pub frequency: f64,
    /// Displacement of every node, scaled so the largest is 1 long.
    pub shape: Vec<Vec3>,
    /// Effective mass along x, y and z as fractions of the part's mass: how much of the part
    /// moves with this mode when the supports shake along that axis.
    pub mass_fraction: [f64; 3],
}

#[derive(Clone, Debug, Default)]
pub struct Modes {
    /// The lowest modes, by frequency.
    pub modes: Vec<Mode>,
    /// The part's mass (t with millimetres).
    pub mass: f64,
    /// Rigid-body modes of a part held nowhere (at zero frequency), left out of `modes`.
    pub rigid: usize,
    pub iterations: usize,
}

/// The 14-point rule on the tetrahedron, exact to degree 5: barycentric points and weights
/// (summing to the reference volume 1/6).
pub fn gauss14() -> Vec<([f64; 4], f64)> {
    let mut out = Vec::with_capacity(14);
    for (a, w) in [
        (0.092_735_250_310_891_23, 0.012_248_840_519_393_658),
        (0.310_885_919_263_300_6, 0.018_781_320_953_002_642),
    ] {
        for k in 0..4 {
            let mut l = [a; 4];
            l[k] = 1.0 - 3.0 * a;
            out.push((l, w));
        }
    }
    let (c, w) = (0.045_503_704_125_649_65, 0.007_091_003_462_846_911);
    for [i, j] in EDGES {
        let mut l = [c; 4];
        l[i] = 0.5 - c;
        l[j] = 0.5 - c;
        out.push((l, w));
    }
    out
}

/// The ten shape functions at the barycentric point `l`.
fn shape(l: [f64; 4]) -> [f64; 10] {
    let mut n = [0.0; 10];
    for i in 0..4 {
        n[i] = l[i] * (2.0 * l[i] - 1.0);
    }
    for (m, [a, b]) in EDGES.iter().enumerate() {
        n[4 + m] = 4.0 * l[*a] * l[*b];
    }
    n
}

/// Consistent mass in the stiffness's pattern: one number per node pair, the same along x, y
/// and z.
struct Mass {
    val: Vec<f64>,
}

impl Mass {
    fn new(mesh: &Tet10Mesh, k: &Bsr, density: f64) -> Mass {
        let rule = gauss14();
        let elems: Vec<[f64; 100]> = mesh
            .elems
            .par_iter()
            .map(|e| {
                let x = e.map(|i| mesh.nodes[i as usize]);
                let mut m = [0.0; 100];
                for (l, w) in &rule {
                    let n = shape(*l);
                    let wd = w * jacobian_det(&x, *l) * density;
                    for a in 0..10 {
                        for b in 0..10 {
                            m[a * 10 + b] += wd * n[a] * n[b];
                        }
                    }
                }
                m
            })
            .collect();
        let mut val = vec![0.0; k.col.len()];
        for (e, m) in mesh.elems.iter().zip(&elems) {
            for a in 0..10 {
                for b in 0..10 {
                    val[k.find(e[a], e[b])] += m[a * 10 + b];
                }
            }
        }
        Mass { val }
    }

    fn mul(&self, k: &Bsr, x: &[Vec3], y: &mut [Vec3]) {
        y.par_iter_mut().enumerate().for_each(|(i, yi)| {
            let mut s = Vec3::ZERO;
            for at in k.row[i]..k.row[i + 1] {
                s += x[k.col[at] as usize] * self.val[at];
            }
            *yi = s;
        });
    }
}

fn dot(a: &[Vec3], b: &[Vec3]) -> f64 {
    a.par_iter().zip(b).map(|(x, y)| x.dot(*y)).sum()
}

fn axpy(y: &mut [Vec3], a: f64, x: &[Vec3]) {
    y.par_iter_mut().zip(x).for_each(|(yi, xi)| *yi += *xi * a);
}

/// A vector with its products by the stiffness and the mass.
#[derive(Clone)]
struct Trio {
    v: Vec<Vec3>,
    kv: Vec<Vec3>,
    mv: Vec<Vec3>,
}

/// The operators on the free nodes (the held ones kept at zero).
struct Ops<'a> {
    k: &'a Bsr,
    m: &'a Mass,
    free: &'a [bool],
    /// The inverse of every node's diagonal block of K + σ M, for the preconditioner, and the
    /// two-level preconditioner when it could be set up.
    pre: Vec<[[f64; 3]; 3]>,
    two: Option<TwoLevel>,
    shift: f64,
}

impl Ops<'_> {
    fn mask(&self, v: &mut [Vec3]) {
        v.par_iter_mut().zip(self.free).for_each(|(x, &f)| {
            if !f {
                *x = Vec3::ZERO;
            }
        });
    }

    fn trio(&self, mut v: Vec<Vec3>) -> Trio {
        self.mask(&mut v);
        let mut kv = vec![Vec3::ZERO; v.len()];
        let mut mv = vec![Vec3::ZERO; v.len()];
        self.k.mul(&v, &mut kv);
        self.mask(&mut kv);
        self.m.mul(self.k, &v, &mut mv);
        self.mask(&mut mv);
        Trio { v, kv, mv }
    }

    /// Roughly (K + σ M)⁻¹ r: a few preconditioned conjugate gradient steps from zero.
    fn precondition(&self, r: &[Vec3], steps: usize) -> Vec<Vec3> {
        let n = r.len();
        let apply = |x: &[Vec3], out: &mut Vec<Vec3>| {
            self.k.mul(x, out);
            if self.shift != 0.0 {
                let mut mx = vec![Vec3::ZERO; n];
                self.m.mul(self.k, x, &mut mx);
                axpy(out, self.shift, &mx);
            }
            self.mask(out);
        };
        let mut x = vec![Vec3::ZERO; n];
        let mut res = r.to_vec();
        self.mask(&mut res);
        let b = dot(&res, &res).sqrt();
        if b == 0.0 {
            return x;
        }
        let jacobi = |res: &[Vec3]| -> Vec<Vec3> {
            match &self.two {
                Some(t) => t.apply(res),
                None => res
                    .par_iter()
                    .zip(&self.pre)
                    .map(|(v, m)| mul3(m, *v))
                    .collect(),
            }
        };
        let mut z = jacobi(&res);
        let mut d = z.clone();
        let mut rz = dot(&res, &z);
        let mut q = vec![Vec3::ZERO; n];
        for _ in 0..steps {
            apply(&d, &mut q);
            let dq = dot(&d, &q);
            if dq <= 0.0 {
                break;
            }
            let alpha = rz / dq;
            axpy(&mut x, alpha, &d);
            axpy(&mut res, -alpha, &q);
            if dot(&res, &res).sqrt() < 1e-2 * b {
                break;
            }
            z = jacobi(&res);
            let rz_new = dot(&res, &z);
            let beta = rz_new / rz;
            rz = rz_new;
            d.par_iter_mut()
                .zip(&z)
                .for_each(|(di, zi)| *di = *zi + *di * beta);
        }
        x
    }
}

/// An M-orthonormal basis from candidate vectors, in order: each made M-orthogonal to the
/// `outside` vectors (M-orthonormal, kept out of the search) and to those kept (twice over,
/// for round-off), and dropped when (nearly) a combination of them; the products by K and M
/// of what is kept are worked out afresh, not carried along (carried products lose what
/// cancels when residuals get small).
fn basis(ops: &Ops, cands: Vec<Vec<Vec3>>, outside: &[Trio]) -> Vec<Trio> {
    let mut out: Vec<Trio> = Vec::with_capacity(cands.len());
    let n = ops.free.len();
    let mut mv = vec![Vec3::ZERO; n];
    for mut v in cands {
        ops.mask(&mut v);
        ops.m.mul(ops.k, &v, &mut mv);
        let n0 = dot(&v, &mv).max(0.0).sqrt();
        if n0.is_nan() || n0 <= 0.0 {
            continue;
        }
        for _ in 0..2 {
            for o in outside.iter().chain(&out) {
                let c = dot(&o.mv, &v);
                axpy(&mut v, -c, &o.v);
            }
        }
        let t = ops.trio(v);
        let norm = dot(&t.v, &t.mv).max(0.0).sqrt();
        if norm < 1e-10 * n0 {
            continue;
        }
        let k = 1.0 / norm;
        let scale = |w: Vec<Vec3>| -> Vec<Vec3> { w.into_iter().map(|x| x * k).collect() };
        out.push(Trio {
            v: scale(t.v),
            kv: scale(t.kv),
            mv: scale(t.mv),
        });
    }
    out
}

/// The Ritz values (ascending) and vectors (columns of coefficients) of K on a basis whose
/// mass Gram matrix `gm` is the identity up to round-off: through its Cholesky factor.
pub(crate) fn ritz(gk: Vec<Vec<f64>>, gm: Vec<Vec<f64>>) -> Option<(Vec<f64>, Vec<Vec<f64>>)> {
    let n = gk.len();
    // gm = L Lᵀ
    let mut l = vec![vec![0.0; n]; n];
    for i in 0..n {
        for j in 0..=i {
            let s: f64 = gm[i][j] - (0..j).map(|k| l[i][k] * l[j][k]).sum::<f64>();
            if i == j {
                if s <= 0.0 {
                    return None;
                }
                l[i][i] = s.sqrt();
            } else {
                l[i][j] = s / l[j][j];
            }
        }
    }
    // L⁻¹ gk L⁻ᵀ: solve column by column, then row by row
    let solve_lower = |b: &[f64]| -> Vec<f64> {
        let mut x = vec![0.0; n];
        for i in 0..n {
            x[i] = (b[i] - (0..i).map(|k| l[i][k] * x[k]).sum::<f64>()) / l[i][i];
        }
        x
    };
    let cols: Vec<Vec<f64>> = (0..n)
        .map(|j| solve_lower(&(0..n).map(|i| gk[i][j]).collect::<Vec<_>>()))
        .collect();
    // cols[j] = L⁻¹ gk[:, j]; the reduced matrix is L⁻¹ (L⁻¹ gk)ᵀ by symmetry
    let mut a = vec![vec![0.0; n]; n];
    for i in 0..n {
        let row: Vec<f64> = (0..n).map(|j| cols[j][i]).collect();
        let x = solve_lower(&row);
        for j in 0..n {
            a[j][i] = x[j];
        }
    }
    let a: Vec<Vec<f64>> = (0..n)
        .map(|i| (0..n).map(|j| 0.5 * (a[i][j] + a[j][i])).collect())
        .collect();
    let (vals, y) = sym_eigen(a);
    // back to coefficients on the basis: c = L⁻ᵀ y
    let mut c = vec![vec![0.0; n]; n];
    for col in 0..n {
        for i in (0..n).rev() {
            let s: f64 = y[i][col] - (i + 1..n).map(|k| l[k][i] * c[k][col]).sum::<f64>();
            c[i][col] = s / l[i][i];
        }
    }
    Some((vals, c))
}

/// Eigenvalues (ascending) and eigenvectors (columns, `vecs[row][col]`) of a small symmetric
/// matrix, by cyclic Jacobi rotations.
pub(crate) fn sym_eigen(mut a: Vec<Vec<f64>>) -> (Vec<f64>, Vec<Vec<f64>>) {
    let n = a.len();
    let mut v = vec![vec![0.0; n]; n];
    for (i, row) in v.iter_mut().enumerate() {
        row[i] = 1.0;
    }
    for _sweep in 0..100 {
        let off: f64 = (0..n)
            .flat_map(|i| (0..n).filter(move |&j| j != i).map(move |j| (i, j)))
            .map(|(i, j)| a[i][j] * a[i][j])
            .sum();
        let scale: f64 = (0..n).map(|i| a[i][i] * a[i][i]).sum::<f64>() + off;
        if off <= 1e-30 * scale.max(1e-300) {
            break;
        }
        for p in 0..n {
            for q in p + 1..n {
                if a[p][q].abs() < 1e-300 {
                    continue;
                }
                let theta = (a[q][q] - a[p][p]) / (2.0 * a[p][q]);
                let t = theta.signum() / (theta.abs() + (theta * theta + 1.0).sqrt());
                let t = if theta == 0.0 { 1.0 } else { t };
                let c = 1.0 / (t * t + 1.0).sqrt();
                let s = t * c;
                for k in 0..n {
                    let (akp, akq) = (a[k][p], a[k][q]);
                    a[k][p] = c * akp - s * akq;
                    a[k][q] = s * akp + c * akq;
                }
                for k in 0..n {
                    let (apk, aqk) = (a[p][k], a[q][k]);
                    a[p][k] = c * apk - s * aqk;
                    a[q][k] = s * apk + c * aqk;
                }
                for row in v.iter_mut() {
                    let (vp, vq) = (row[p], row[q]);
                    row[p] = c * vp - s * vq;
                    row[q] = s * vp + c * vq;
                }
            }
        }
    }
    let mut order: Vec<usize> = (0..n).collect();
    order.sort_by(|&i, &j| a[i][i].total_cmp(&a[j][j]));
    let vals = order.iter().map(|&i| a[i][i]).collect();
    let vecs = (0..n)
        .map(|r| order.iter().map(|&c| v[r][c]).collect())
        .collect();
    (vals, vecs)
}

/// The vectors `Σ_j s[j] · c[j][col]` for the first `cols` columns of `c`, with their
/// products.
fn combine(s: &[Trio], c: &[Vec<f64>], cols: usize) -> Vec<Trio> {
    let n = s[0].v.len();
    (0..cols)
        .map(|col| {
            let mut t = Trio {
                v: vec![Vec3::ZERO; n],
                kv: vec![Vec3::ZERO; n],
                mv: vec![Vec3::ZERO; n],
            };
            for (j, sj) in s.iter().enumerate() {
                let w = c[j][col];
                axpy(&mut t.v, w, &sj.v);
                axpy(&mut t.kv, w, &sj.kv);
                axpy(&mut t.mv, w, &sj.mv);
            }
            t
        })
        .collect()
}

/// A repeatable pseudo-random number in [-1, 1) for a node, axis and vector.
pub(crate) fn noise(i: usize, axis: usize, k: usize) -> f64 {
    let mut h = (i as u64)
        .wrapping_mul(0x9E37_79B9_7F4A_7C15)
        .wrapping_add((axis as u64 + 1).wrapping_mul(0xBF58_476D_1CE4_E5B9))
        .wrapping_add((k as u64 + 1).wrapping_mul(0x94D0_49BB_1331_11EB));
    h ^= h >> 31;
    h = h.wrapping_mul(0xD6E8_FEB8_6659_FD93);
    h ^= h >> 32;
    (h >> 11) as f64 / (1u64 << 52) as f64 - 1.0
}

/// The `count` lowest modes of `mesh` held at the `fixed` nodes (none: a free part, whose six
/// rigid-body modes are found too and left out), to a relative residual of `tol`.
pub fn modes(
    mesh: &Tet10Mesh,
    material: Material,
    fixed: &[u32],
    count: usize,
    tol: f64,
) -> Result<Modes, String> {
    let nn = mesh.nodes.len();
    if count == 0 || nn == 0 {
        return Err("nothing to find".into());
    }
    if material.density <= 0.0 {
        return Err("the material needs a density".into());
    }
    let k = stiffness(mesh, &material)?;
    let m = Mass::new(mesh, &k, material.density);
    let mut free = vec![true; nn];
    for &i in fixed {
        free[i as usize] = false;
    }
    let dofs = 3 * free.iter().filter(|&&f| f).count();
    // a part held nowhere moves as a whole at zero frequency: those six motions are known and
    // kept out of the search
    let rigid = if fixed.is_empty() { 6 } else { 0 };
    let want = count;
    // a few more vectors than wanted speed up the last of them
    let block = (want + want.clamp(3, 6)).min(dofs);
    if block < want {
        return Err("the mesh has too few free nodes for that many modes".into());
    }
    // a part held nowhere has a singular stiffness: precondition with a little mass added
    // (about the stiffest element's frequency squared, scaled down)
    let ratio = (0..nn)
        .map(|i| {
            let d = k.val[k.find(i as u32, i as u32)];
            (d[0][0] + d[1][1] + d[2][2]) / (3.0 * m.val[k.find(i as u32, i as u32)]).max(1e-300)
        })
        .sum::<f64>()
        / nn as f64;
    // the preconditioner inverts K + σ M: a little mass keeps it definite where the part is
    // held nowhere (or not well enough)
    let shift = 1e-5 * ratio;
    let pre: Vec<[[f64; 3]; 3]> = (0..nn)
        .map(|i| {
            if !free[i] {
                return [[0.0; 3]; 3];
            }
            let at = k.find(i as u32, i as u32);
            let mut d = k.val[at];
            for c in 0..3 {
                d[c][c] += shift * m.val[at];
            }
            inv3(&d)
        })
        .collect();
    let two = TwoLevel::new(
        &k,
        (shift > 0.0).then_some((m.val.as_slice(), shift)),
        &mesh.nodes,
        &free,
        coarse_size(nn),
    );
    let ops = Ops {
        k: &k,
        m: &m,
        free: &free,
        pre,
        two,
        shift,
    };
    // inner conjugate gradient steps per preconditioning
    let steps = 25;
    // start from smoothed noise
    let start: Vec<Vec<Vec3>> = (0..block)
        .into_par_iter()
        .map(|c| {
            let r: Vec<Vec3> = (0..nn)
                .map(|i| Vec3::new(noise(i, 0, c), noise(i, 1, c), noise(i, 2, c)))
                .collect();
            ops.precondition(&r, steps)
        })
        .collect();
    let outside = if rigid > 0 {
        let c = mesh.nodes.iter().fold(Vec3::ZERO, |a, p| a + *p) * (1.0 / nn as f64);
        let size = mesh
            .nodes
            .iter()
            .map(|p| (*p - c).length())
            .fold(0.0, f64::max)
            .max(1e-300);
        let motions: Vec<Vec<Vec3>> = (0..6)
            .map(|k| {
                mesh.nodes
                    .iter()
                    .map(|p| {
                        let d = (*p - c) * (1.0 / size);
                        match k {
                            0 => Vec3::new(1.0, 0.0, 0.0),
                            1 => Vec3::new(0.0, 1.0, 0.0),
                            2 => Vec3::new(0.0, 0.0, 1.0),
                            3 => Vec3::new(0.0, -d.z, d.y),
                            4 => Vec3::new(d.z, 0.0, -d.x),
                            _ => Vec3::new(-d.y, d.x, 0.0),
                        }
                    })
                    .collect()
            })
            .collect();
        basis(&ops, motions, &[])
    } else {
        Vec::new()
    };
    let mut x = basis(&ops, start, &outside);
    if x.len() < want {
        return Err("could not start the eigenvalue search".into());
    }
    // the last step of each vector (none at first)
    let mut steps_taken: Vec<Option<Vec<Vec3>>> = vec![None; x.len()];
    let mut lambda: Vec<f64> = vec![0.0; x.len()];
    let floor = 1e-9 * ratio;
    let mut iterations = 0;
    let max_iter = 500;
    let mut converged = false;
    for it in 0..max_iter {
        iterations = it + 1;
        // Rayleigh–Ritz on the current vectors, the preconditioned residuals of those not yet
        // converged and their last steps (a converged vector's own directions are left out)
        let mut cands: Vec<Vec<Vec3>> = x.iter().map(|t| t.v.clone()).collect();
        if it > 0 {
            let mut open = Vec::new();
            let mut worst: f64 = 0.0;
            for (i, xi) in x.iter().enumerate() {
                let mut r = xi.kv.clone();
                axpy(&mut r, -lambda[i], &xi.mv);
                let rel = dot(&r, &r).sqrt()
                    / (lambda[i].abs().max(floor) * dot(&xi.mv, &xi.mv).sqrt()).max(1e-300);
                if i < want {
                    worst = worst.max(rel);
                }
                if rel > tol {
                    open.push((i, r));
                }
            }
            if std::env::var_os("NURBIX_MODAL_TRACE").is_some() {
                let f: Vec<String> = lambda
                    .iter()
                    .take(want)
                    .map(|l| format!("{:.2}", l.max(0.0).sqrt() / std::f64::consts::TAU))
                    .collect();
                eprintln!(
                    "it {it}: open {} worst {worst:.2e} f {}",
                    open.len(),
                    f.join(" ")
                );
            }
            if worst <= tol {
                converged = true;
                break;
            }
            // the residuals preconditioned side by side (each solve is mostly sequential work)
            let w: Vec<Vec<Vec3>> = open
                .par_iter()
                .map(|(_, r)| ops.precondition(r, steps))
                .collect();
            cands.extend(w);
            for (i, _) in &open {
                if let Some(p) = &steps_taken[*i] {
                    cands.push(p.clone());
                }
            }
        }
        let s = basis(&ops, cands, &outside);
        let n = s.len();
        let gram = |f: &dyn Fn(&Trio) -> &Vec<Vec3>| -> Vec<Vec<f64>> {
            (0..n)
                .map(|i| (0..n).map(|j| dot(&s[i].v, f(&s[j]))).collect())
                .collect()
        };
        let Some((vals, c)) = ritz(gram(&|t| &t.kv), gram(&|t| &t.mv)) else {
            return Err("the eigenvalue search lost its basis".into());
        };
        let cols = block.min(n);
        let next = combine(&s, &c, cols);
        // the step each vector took: its new self less what lay along the old vectors
        steps_taken = next
            .iter()
            .map(|t| {
                let mut d = t.v.clone();
                for o in &x {
                    let k = dot(&o.mv, &t.v);
                    axpy(&mut d, -k, &o.v);
                }
                let mut md = vec![Vec3::ZERO; nn];
                m.mul(&k, &d, &mut md);
                (dot(&d, &md).max(0.0).sqrt() > 1e-12).then_some(d)
            })
            .collect();
        x = next;
        lambda = vals[..cols].to_vec();
    }
    if !converged {
        return Err("the eigenvalue search did not converge".into());
    }
    // the mass, and the inertia of a rigid shake along each axis (the supports moving too)
    let axes = [
        Vec3::new(1.0, 0.0, 0.0),
        Vec3::new(0.0, 1.0, 0.0),
        Vec3::new(0.0, 0.0, 1.0),
    ];
    let shake: Vec<Vec<Vec3>> = axes
        .iter()
        .map(|a| {
            let mut mr = vec![Vec3::ZERO; nn];
            m.mul(&k, &vec![*a; nn], &mut mr);
            mr
        })
        .collect();
    let mass = dot(&vec![axes[0]; nn], &shake[0]);
    let out = x
        .iter()
        .zip(&lambda)
        .take(count)
        .map(|(t, &l)| {
            // the mode is M-normalised: its participation is φᵀ M r
            let share = |d: usize| {
                let gamma = dot(&t.v, &shake[d]);
                gamma * gamma / mass.max(1e-300)
            };
            let fractions = [share(0), share(1), share(2)];
            let big =
                t.v.iter()
                    .map(|v| v.length())
                    .fold(0.0, f64::max)
                    .max(1e-300);
            Mode {
                frequency: l.max(0.0).sqrt() / std::f64::consts::TAU,
                shape: t.v.iter().map(|v| *v * (1.0 / big)).collect(),
                mass_fraction: fractions,
            }
        })
        .collect();
    Ok(Modes {
        modes: out,
        mass,
        rigid,
        iterations,
    })
}
