//! Natural frequencies and mode shapes: the lowest eigenpairs of K φ = ω² M φ with the
//! consistent mass of the quadratic tetrahedra, found by LOBPCG (block locally optimal
//! preconditioned conjugate gradients; the preconditioner a few conjugate gradient steps on
//! the stiffness).

use crate::hold::Hold;
use crate::mesh::{jacobian_det, Tet10Mesh, EDGES};
use crate::precond::Levels;
use crate::solve::{dot, inv3, mul3, mul_all, stiffness, Bsr, Material};
use nurbix_nurbs::Vec3;
use rayon::prelude::*;

/// One mode of vibration.
#[derive(Clone, Debug, Default)]
pub struct Mode {
    /// Natural frequency (Hz, with millimetres, MPa and t/mm³).
    pub frequency: f64,
    /// Displacement of every node, scaled so the largest is 1 long.
    pub shape: Vec<Vec3>,
    /// The shape this many times as large swings as a mass of 1 (φᵀ M φ = 1).
    pub norm: f64,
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
pub(crate) fn shape(l: [f64; 4]) -> [f64; 10] {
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

    fn mul(&self, k: &Bsr, x: &[&[Vec3]]) -> Vec<Vec<Vec3>> {
        mul_all(k, x, |at, v| v * self.val[at])
    }
}

fn axpy(y: &mut [Vec3], a: f64, x: &[Vec3]) {
    y.par_iter_mut().zip(x).for_each(|(yi, xi)| *yi += *xi * a);
}

/// A vector with its products by the two matrices.
#[derive(Clone)]
struct Trio {
    v: Vec<Vec3>,
    kv: Vec<Vec3>,
    mv: Vec<Vec3>,
}

/// Several vectors at once, by a matrix.
type Times<'a> = &'a (dyn Fn(&[&[Vec3]]) -> Vec<Vec<Vec3>> + Sync);

/// What the lowest `λ` of `K x = λ M x` are looked for with (K and M standing for any two
/// matrices, the second definite).
pub(crate) struct Ops<'a> {
    pub(crate) k: Times<'a>,
    pub(crate) m: Times<'a>,
    /// What the supports leave of a vector.
    pub(crate) hold: &'a Hold,
    /// Roughly the inverse of `K + σ M`, or of `M` when that is the stiffness.
    pub(crate) near: Times<'a>,
}

impl Ops<'_> {
    fn trios(&self, v: Vec<Vec<Vec3>>) -> Vec<Trio> {
        let (mut kv, mut mv) = ((self.k)(&views(&v)), (self.m)(&views(&v)));
        kv.par_iter_mut()
            .chain(&mut mv)
            .for_each(|v| self.hold.mask(v));
        (v.into_iter().zip(kv).zip(mv))
            .map(|((v, kv), mv)| Trio { v, kv, mv })
            .collect()
    }
}

/// Roughly the inverse of a stiffness: a few conjugate gradient steps from zero.
pub(crate) struct Near<'a> {
    pub(crate) k: Times<'a>,
    pub(crate) hold: &'a Hold,
    /// The inverse of every node's own block, and the levels when they could be set up.
    pub(crate) pre: Vec<[[f64; 3]; 3]>,
    pub(crate) two: Option<Levels>,
}

impl Near<'_> {
    fn level(&self, r: &[&[Vec3]]) -> Vec<Vec<Vec3>> {
        let one = |r: &&[Vec3]| r.iter().zip(&self.pre).map(|(v, m)| mul3(m, *v)).collect();
        let mut z = match &self.two {
            Some(t) => t.apply_all(r),
            None => r.par_iter().map(one).collect(),
        };
        z.par_iter_mut().for_each(|z| self.hold.mask(z));
        z
    }

    pub(crate) fn of(&self, r: &[&[Vec3]], steps: usize) -> Vec<Vec<Vec3>> {
        let dots = |a: &[Vec<Vec3>], b: &[Vec<Vec3>]| -> Vec<f64> {
            a.par_iter().zip(b).map(|(a, b)| dot(a, b)).collect()
        };
        let mut res: Vec<Vec<Vec3>> = r.iter().map(|r| r.to_vec()).collect();
        res.par_iter_mut().for_each(|r| self.hold.mask(r));
        let mut x: Vec<Vec<Vec3>> = r.iter().map(|r| vec![Vec3::ZERO; r.len()]).collect();
        let mut d = self.level(&views(&res));
        let mut rz = dots(&res, &d);
        for step in 0..steps {
            let mut q = (self.k)(&views(&d));
            q.par_iter_mut().for_each(|q| self.hold.mask(q));
            // (one that has come to nothing stays as it is)
            let by: Vec<f64> = (dots(&d, &q).iter().zip(&rz))
                .map(|(dq, rz)| if *dq > 0.0 { rz / dq } else { 0.0 })
                .collect();
            x.par_iter_mut()
                .zip(&d)
                .zip(&by)
                .for_each(|((x, d), by)| axpy(x, *by, d));
            if step + 1 == steps {
                break;
            }
            res.par_iter_mut()
                .zip(&q)
                .zip(&by)
                .for_each(|((r, q), by)| axpy(r, -by, q));
            let z = self.level(&views(&res));
            let next = dots(&res, &z);
            d.par_iter_mut()
                .zip(&z)
                .zip(next.par_iter().zip(&rz))
                .for_each(|((d, z), (next, was))| {
                    let beta = if *was > 0.0 { next / was } else { 0.0 };
                    d.iter_mut().zip(z).for_each(|(d, z)| *d = *z + *d * beta);
                });
            rz = next;
        }
        x
    }
}

/// What [`lowest`] found: the values, their vectors (M-normalised) and the rounds taken.
pub(crate) struct Found {
    pub(crate) values: Vec<f64>,
    pub(crate) vectors: Vec<Vec<Vec3>>,
    pub(crate) rounds: usize,
}

/// How far the vectors have to come.
pub(crate) enum Until {
    /// What is left over against `λ M x`, for no `λ` counted smaller than the second number.
    Left(f64, f64),
    /// That in the measure of the search itself, against the largest of the `λ`: the values
    /// are then right to the square of it.
    Work(f64),
}

/// The `want` lowest `λ` of `K x = λ M x` and their vectors (locally optimal block
/// preconditioned conjugate gradients, after Knyazev), square to the `outside` vectors.
pub(crate) fn lowest(
    ops: &Ops,
    want: usize,
    outside: &[Vec<Vec3>],
    until: Until,
) -> Result<Found, String> {
    let nn = ops.hold.free.len();
    let dofs = 3 * ops.hold.free.iter().filter(|&&f| f).count();
    // a few more vectors than wanted speed up the last of them
    let block = (want + want.clamp(3, 6)).min(dofs);
    if block < want {
        return Err("the mesh has too few free nodes for that many modes".into());
    }
    // start from smoothed noise
    let rough: Vec<Vec<Vec3>> = (0..block)
        .into_par_iter()
        .map(|c| {
            (0..nn)
                .map(|i| Vec3::new(noise(i, 0, c), noise(i, 1, c), noise(i, 2, c)))
                .collect()
        })
        .collect();
    let start = (ops.near)(&views(&rough));
    drop(rough);
    let outside = basis(ops, outside.to_vec(), &[]);
    let mut x = basis(ops, start, &outside);
    if x.len() < want {
        return Err("could not start the eigenvalue search".into());
    }
    // the last step of each vector (none at first)
    let mut steps_taken: Vec<Option<Vec<Vec3>>> = vec![None; x.len()];
    let mut lambda: Vec<f64> = vec![0.0; x.len()];
    for it in 0..500 {
        // Rayleigh–Ritz on the current vectors, the preconditioned residuals of those not yet
        // converged and their last steps (a converged vector's own directions are left out)
        let mut cands: Vec<Vec<Vec3>> = x.iter().map(|t| t.v.clone()).collect();
        if it > 0 {
            let most = lambda.iter().fold(1e-300f64, |a, l| a.max(l.abs()));
            let rest: Vec<Vec<Vec3>> = (x.par_iter().zip(&lambda))
                .map(|(x, l)| x.kv.iter().zip(&x.mv).map(|(k, m)| *k - *m * *l).collect())
                .collect();
            let left: Vec<(f64, Vec<Vec3>)> = match until {
                Until::Left(tol, floor) => {
                    let far = |((r, x), l): ((&Vec<Vec3>, &Trio), &f64)| {
                        let own = l.abs().max(floor) * dot(&x.mv, &x.mv).sqrt();
                        dot(r, r).sqrt() / own.max(1e-300) / tol
                    };
                    let rel: Vec<f64> = rest.iter().zip(&x).zip(&lambda).map(far).collect();
                    let open = rest
                        .iter()
                        .zip(&rel)
                        .filter(|r| *r.1 > 1.0)
                        .map(|r| &r.0[..]);
                    let mut w = match rel.iter().take(want).any(|r| *r > 1.0) {
                        true => (ops.near)(&open.collect::<Vec<_>>()),
                        false => Vec::new(),
                    }
                    .into_iter();
                    let one = |r: f64| {
                        (
                            r,
                            if r > 1.0 {
                                w.next().unwrap_or_default()
                            } else {
                                Vec::new()
                            },
                        )
                    };
                    rel.into_iter().map(one).collect()
                }
                Until::Work(tol) => {
                    let w = (ops.near)(&views(&rest));
                    let far = |(r, w): (&Vec<Vec3>, Vec<Vec3>)| {
                        (dot(r, &w).max(0.0).sqrt() / most / tol, w)
                    };
                    rest.iter().zip(w).map(far).collect()
                }
            };
            let worst = left.iter().take(want).fold(0.0f64, |a, l| a.max(l.0));
            if worst <= 1.0 {
                x.truncate(want);
                lambda.truncate(want);
                return Ok(Found {
                    values: lambda,
                    vectors: x.into_iter().map(|t| t.v).collect(),
                    rounds: it + 1,
                });
            }
            let mut last = Vec::new();
            for ((rel, w), step) in left.into_iter().zip(&mut steps_taken) {
                if rel > 1.0 {
                    cands.push(w);
                    last.extend(step.take());
                }
            }
            cands.extend(last);
        }
        let s = basis(ops, cands, &outside);
        let n = s.len();
        let own: Vec<&[Vec3]> = s.iter().map(|t| &t.v[..]).collect();
        let by = |f: fn(&Trio) -> &[Vec3]| gram(&own, &s.iter().map(f).collect::<Vec<_>>());
        let Some((vals, c)) = ritz(by(|t| &t.kv), by(|t| &t.mv)) else {
            return Err("the eigenvalue search lost its basis".into());
        };
        let cols = block.min(n);
        let next = combine(&s, &c, cols);
        // the step each vector took: its new self less what lay along the old vectors
        let (old, by): (Vec<&[Vec3]>, Vec<&[Vec3]>) =
            x.iter().map(|o| (&o.v[..], &o.mv[..])).unzip();
        let along = gram(&by, &next.iter().map(|t| &t.v[..]).collect::<Vec<_>>());
        let mut steps: Vec<Vec<Vec3>> = next.iter().map(|t| t.v.clone()).collect();
        mix(&mut steps, &old, &|i, j| -along[i][j]);
        steps_taken = steps
            .into_iter()
            .enumerate()
            // (the vectors being square and of size one, so is what is left of them)
            .map(|(j, d)| {
                (along.iter().map(|r| r[j] * r[j]).sum::<f64>() < 1.0 - 1e-15).then_some(d)
            })
            .collect();
        x = next;
        lambda = vals[..cols].to_vec();
    }
    Err("the eigenvalue search did not converge".into())
}

/// Nodes taken at a time where every vector is held against every other: what they have there
/// stays in the processor's own memory meanwhile.
const PIECE: usize = 512;

/// Every one of `a` times every one of `b`.
fn gram(a: &[&[Vec3]], b: &[&[Vec3]]) -> Vec<Vec<f64>> {
    let none = || vec![vec![0.0; b.len()]; a.len()];
    let size = a.first().map_or(0, |v| v.len());
    // (the same stretches whatever threads take them, so that the last digits are the same
    // every time)
    const STRETCH: usize = 16 * PIECE;
    let stretch = |from: usize| {
        let mut out = none();
        let end = (from + STRETCH).min(size);
        for at in (from..end).step_by(PIECE) {
            let own = at..(at + PIECE).min(end);
            for (row, a) in out.iter_mut().zip(a) {
                for (s, b) in row.iter_mut().zip(b) {
                    *s += a[own.clone()]
                        .iter()
                        .zip(&b[own.clone()])
                        .map(|(x, y)| x.dot(*y))
                        .sum::<f64>();
                }
            }
        }
        out
    };
    let all: Vec<usize> = (0..size).step_by(STRETCH).collect();
    let all: Vec<Vec<Vec<f64>>> = all.into_par_iter().map(stretch).collect();
    all.into_iter().fold(none(), |mut a, b| {
        a.iter_mut()
            .flatten()
            .zip(b.iter().flatten())
            .for_each(|(a, b)| *a += b);
        a
    })
}

/// Adds `c(i, j)` of every `a[i]` to the j-th of `to`.
fn mix(to: &mut [Vec<Vec3>], a: &[&[Vec3]], c: &(dyn Fn(usize, usize) -> f64 + Sync)) {
    let size = to.first().map_or(0, |v| v.len());
    let mut parts: Vec<Vec<&mut [Vec3]>> = (0..size.div_ceil(PIECE))
        .map(|_| Vec::with_capacity(to.len()))
        .collect();
    for t in to.iter_mut() {
        t.chunks_mut(PIECE)
            .zip(&mut parts)
            .for_each(|(c, p)| p.push(c));
    }
    parts.into_par_iter().enumerate().for_each(|(k, mut own)| {
        for (j, t) in own.iter_mut().enumerate() {
            for (i, a) in a.iter().enumerate() {
                let c = c(i, j);
                if c != 0.0 {
                    t.iter_mut()
                        .zip(&a[k * PIECE..])
                        .for_each(|(t, a)| *t += *a * c);
                }
            }
        }
    });
}

fn views(of: &[Vec<Vec3>]) -> Vec<&[Vec3]> {
    of.iter().map(|v| v.as_slice()).collect()
}

/// An M-orthonormal basis from candidate vectors, in order: each made M-orthogonal to the
/// `outside` vectors (M-orthonormal, kept out of the search) and to those kept, and dropped
/// when (nearly) a combination of them; all of it twice over, for round-off. The products by K
/// and M of what is kept are worked out afresh, not carried along (carried products lose what
/// cancels when residuals get small).
fn basis(ops: &Ops, mut v: Vec<Vec<Vec3>>, outside: &[Trio]) -> Vec<Trio> {
    v.par_iter_mut().for_each(|v| ops.hold.mask(v));
    for _ in 0..2 {
        if !outside.is_empty() {
            let (own, by): (Vec<&[Vec3]>, Vec<&[Vec3]>) =
                outside.iter().map(|o| (&o.v[..], &o.mv[..])).unzip();
            let c = gram(&by, &views(&v));
            mix(&mut v, &own, &|i, j| -c[i][j]);
        }
        let g = gram(&views(&v), &views(&(ops.m)(&views(&v))));
        // G = L Lᵀ of the vectors at their own size, without those that have nothing of their
        // own; the new ones are V L⁻ᵀ
        let size: Vec<f64> = (0..v.len()).map(|i| g[i][i].max(0.0).sqrt()).collect();
        let mut kept: Vec<usize> = Vec::new();
        let mut low: Vec<Vec<f64>> = Vec::new();
        for i in (0..v.len()).filter(|i| size[*i] > 0.0) {
            let mut row: Vec<f64> = Vec::with_capacity(kept.len() + 1);
            for (k, j) in kept.iter().enumerate() {
                let s: f64 = row.iter().zip(&low[k]).map(|(a, b)| a * b).sum();
                row.push((0.5 * (g[i][*j] + g[*j][i]) / (size[i] * size[*j]) - s) / low[k][k]);
            }
            let left = 1.0 - row.iter().map(|v| v * v).sum::<f64>();
            if left > 1e-13 {
                row.push(left.sqrt());
                low.push(row);
                kept.push(i);
            }
        }
        let n = kept.len();
        let mut up = vec![vec![0.0; n]; n];
        for j in 0..n {
            // the column of L⁻ᵀ: Lᵀ x = e_j
            up[j][j] = 1.0 / low[j][j];
            for i in (0..j).rev() {
                let s: f64 = (i + 1..=j).map(|k| low[k][i] * up[k][j]).sum();
                up[i][j] = -s / low[i][i];
            }
        }
        let own: Vec<&[Vec3]> = kept.iter().map(|i| &v[*i][..]).collect();
        let mut next = vec![vec![Vec3::ZERO; ops.hold.free.len()]; n];
        mix(&mut next, &own, &|i, j| up[i][j] / size[kept[i]]);
        v = next;
    }
    ops.trios(v)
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
    let of = |f: fn(&Trio) -> &[Vec3]| {
        let mut out = vec![vec![Vec3::ZERO; n]; cols];
        mix(&mut out, &s.iter().map(f).collect::<Vec<_>>(), &|i, j| {
            c[i][j]
        });
        out
    };
    let (v, kv, mv) = (of(|t| &t.v), of(|t| &t.kv), of(|t| &t.mv));
    (v.into_iter().zip(kv).zip(mv))
        .map(|((v, kv), mv)| Trio { v, kv, mv })
        .collect()
}

type Apply<'a> = &'a (dyn Fn(&[f64]) -> Vec<f64> + Sync);

/// The largest `count` of `m` with `G x = m K x`, and their `x`: `times` by `G`, `solve` by `K`,
/// for systems small enough to have their factor (frames, thin parts).
pub(crate) fn largest(
    size: usize,
    count: usize,
    times: Apply,
    solve: Apply,
) -> Result<Vec<(f64, Vec<f64>)>, String> {
    let dot = |a: &[f64], b: &[f64]| -> f64 { a.iter().zip(b).map(|(a, b)| a * b).sum() };
    let n = (2 * count + 4).min(size);
    let mut block: Vec<Vec<f64>> = (0..n)
        .map(|v| (0..size).map(|i| noise(i, v % 3, v)).collect())
        .collect();
    let mut last: Vec<f64> = Vec::new();
    for _ in 0..400 {
        // Y = K⁻¹ G X, and K Y = G X
        let ky: Vec<Vec<f64>> = block.par_iter().map(|x| times(x)).collect();
        let y: Vec<Vec<f64>> = ky.par_iter().map(|b| solve(b)).collect();
        let gy: Vec<Vec<f64>> = y.par_iter().map(|x| times(x)).collect();
        let of = |right: &[Vec<f64>]| -> Vec<Vec<f64>> {
            let row = |a: &Vec<f64>| -> Vec<f64> { right.iter().map(|b| dot(a, b)).collect() };
            let raw: Vec<Vec<f64>> = y.par_iter().map(row).collect();
            let even = |i: usize| (0..n).map(|j| 0.5 * (raw[i][j] + raw[j][i])).collect();
            (0..n).map(even).collect()
        };
        let Some((m, c)) = ritz(of(&gy), of(&ky)) else {
            return Err("the subspace lost its independence".into());
        };
        let mix = |col: usize| -> Vec<f64> {
            let mut v = vec![0.0; size];
            for (yi, row) in y.iter().zip(&c) {
                v.iter_mut().zip(yi).for_each(|(a, b)| *a += b * row[col]);
            }
            v
        };
        block = (0..n).into_par_iter().rev().map(mix).collect();
        let values: Vec<f64> = m.iter().rev().copied().collect();
        let most = values.iter().fold(1e-300f64, |a, v| a.max(v.abs()));
        let same = last.len() == n
            && (0..count.min(n)).all(|k| (values[k] - last[k]).abs() <= 1e-10 * most);
        last = values;
        if same {
            break;
        }
    }
    Ok(last.into_iter().zip(block).take(count).collect())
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

/// The `count` lowest modes of `mesh` held at the `fixed` nodes and sliding at the `slides`
/// (each with a direction it cannot move along), to a relative residual of `tol`. What the
/// supports leave of the six motions of the whole is known and left out.
pub fn modes(
    mesh: &Tet10Mesh,
    material: Material,
    fixed: &[u32],
    slides: &[(u32, Vec3)],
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
    let mut k = stiffness(mesh, &material)?;
    let m = Mass::new(mesh, &k, material.density);
    let hold = Hold::new(nn, fixed, slides);
    hold.fit(&mut k);
    let free = &hold.free;
    // a part held nowhere, or not in all directions, moves as a whole at zero frequency: those
    // motions are known and kept out of the search
    let loose = hold.loose(&mesh.nodes);
    let rigid = loose.len();
    // the preconditioner inverts K + σ M: a little mass (about the stiffest element's frequency
    // squared, scaled down) keeps it definite where the part is held nowhere (or not well enough)
    let ratio = (0..nn)
        .map(|i| {
            let d = k.val[k.find(i as u32, i as u32)];
            (d[0][0] + d[1][1] + d[2][2]) / (3.0 * m.val[k.find(i as u32, i as u32)]).max(1e-300)
        })
        .sum::<f64>()
        / nn as f64;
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
    let shifted =
        |x: &[&[Vec3]]| mul_all(&k, x, |at, v| mul3(&k.val[at], v) + v * (shift * m.val[at]));
    let near = Near {
        k: &shifted,
        hold: &hold,
        pre,
        two: Levels::new(&k, Some((m.val.as_slice(), shift)), &mesh.nodes, free),
    };
    let ops = Ops {
        k: &|x| k.mul_all(x),
        m: &|x| m.mul(&k, x),
        hold: &hold,
        near: &|r| near.of(r, 5),
    };
    let (c, size) = crate::hold::extent(&mesh.nodes);
    let motions: Vec<Vec<Vec3>> = (loose.iter())
        .map(|share| {
            let of = |p: &Vec3| {
                let d = (*p - c) * (1.0 / size);
                (0..6).fold(Vec3::ZERO, |a, k| a + crate::hold::rigid(k, d) * share[k])
            };
            mesh.nodes.iter().map(of).collect()
        })
        .collect();
    let found = lowest(&ops, count, &motions, Until::Left(tol, 1e-9 * ratio))?;
    // the mass, and the inertia of a rigid shake along each axis (the supports moving too)
    let axes = [
        Vec3::new(1.0, 0.0, 0.0),
        Vec3::new(0.0, 1.0, 0.0),
        Vec3::new(0.0, 0.0, 1.0),
    ];
    let shake: Vec<Vec<Vec3>> = axes
        .iter()
        .map(|a| m.mul(&k, &[&vec![*a; nn]]).pop().unwrap_or_default())
        .collect();
    let mass = dot(&vec![axes[0]; nn], &shake[0]);
    let out = found
        .vectors
        .iter()
        .zip(&found.values)
        .map(|(v, &l)| {
            // the mode is M-normalised: its participation is φᵀ M r
            let share = |d: usize| {
                let gamma = dot(v, &shake[d]);
                gamma * gamma / mass.max(1e-300)
            };
            let fractions = [share(0), share(1), share(2)];
            let big = v.iter().map(|v| v.length()).fold(1e-300, f64::max);
            Mode {
                frequency: l.max(0.0).sqrt() / std::f64::consts::TAU,
                shape: v.iter().map(|v| *v * (1.0 / big)).collect(),
                norm: big,
                mass_fraction: fractions,
            }
        })
        .collect();
    Ok(Modes {
        modes: out,
        mass,
        rigid,
        iterations: found.rounds,
    })
}
