//! Small dense linear algebra helpers (row-major `Vec<Vec<f64>>`).
#![allow(clippy::needless_range_loop)]

/// Solve `A x = b` for symmetric positive (semi)definite `A` by Gaussian elimination with
/// partial pivoting. Returns `None` if `A` is numerically singular.
pub fn solve_spd(mut a: Vec<Vec<f64>>, mut b: Vec<f64>) -> Option<Vec<f64>> {
    let n = b.len();
    for c in 0..n {
        let p = (c..n).max_by(|&i, &j| a[i][c].abs().total_cmp(&a[j][c].abs()))?;
        if a[p][c].abs() < 1e-300 {
            return None;
        }
        a.swap(c, p);
        b.swap(c, p);
        for r in c + 1..n {
            let f = a[r][c] / a[c][c];
            if f != 0.0 {
                for k in c..n {
                    a[r][k] -= f * a[c][k];
                }
                b[r] -= f * b[c];
            }
        }
    }
    let mut x = vec![0.0; n];
    for r in (0..n).rev() {
        let s: f64 = (r + 1..n).map(|k| a[r][k] * x[k]).sum();
        x[r] = (b[r] - s) / a[r][r];
    }
    x.iter().all(|v| v.is_finite()).then_some(x)
}

/// The rows of `a` taken in `order`, each kept if it is independent of those kept before it
/// (rows scaled to unit length, so that equations of any units compare): the kept rows, an
/// orthonormal basis of their span, and each row left out as a combination of the kept rows
/// (`(kept row, coefficient)`, the coefficients of the unit rows above `tol`).
pub struct RowBasis {
    pub kept: Vec<usize>,
    pub q: Vec<Vec<f64>>,
    pub dependent: Vec<(usize, Vec<(usize, f64)>)>,
}

/// See [`RowBasis`]: modified Gram–Schmidt, orthogonalised twice. A row is dependent when
/// what is left of it off the kept rows is shorter than `tol` (of its own unit length).
pub fn row_basis(a: &[Vec<f64>], order: &[usize], tol: f64) -> RowBasis {
    let dot = |u: &[f64], v: &[f64]| u.iter().zip(v).map(|(x, y)| x * y).sum::<f64>();
    let mut kept: Vec<usize> = Vec::new();
    let mut q: Vec<Vec<f64>> = Vec::new();
    // t[k]: the basis vector q[k] as a combination of the kept rows (unit scaled)
    let mut t: Vec<Vec<f64>> = Vec::new();
    let mut dependent = Vec::new();
    for &i in order {
        let norm = dot(&a[i], &a[i]).sqrt();
        if norm <= 1e-300 {
            // an equation no unknown moves: it holds or not whatever is done
            dependent.push((i, Vec::new()));
            continue;
        }
        let row: Vec<f64> = a[i].iter().map(|v| v / norm).collect();
        let mut v = row.clone();
        let mut proj = vec![0.0; q.len()];
        for _ in 0..2 {
            for (k, qk) in q.iter().enumerate() {
                let c = dot(&v, qk);
                proj[k] += c;
                for (x, y) in v.iter_mut().zip(qk) {
                    *x -= c * y;
                }
            }
        }
        let left = dot(&v, &v).sqrt();
        if left > tol {
            // q_new = (row - Σ proj_k q_k) / left, in kept rows
            let mut tn = vec![0.0; kept.len() + 1];
            tn[kept.len()] = 1.0 / left;
            for (k, pk) in proj.iter().enumerate() {
                for (j, tk) in t[k].iter().enumerate() {
                    tn[j] -= pk * tk / left;
                }
            }
            for tk in t.iter_mut() {
                tk.push(0.0);
            }
            kept.push(i);
            q.push(v.iter().map(|x| x / left).collect());
            t.push(tn);
        } else {
            // row ≈ Σ proj_k q_k = Σ_j (Σ_k proj_k t[k][j]) row_j
            let mut c = vec![0.0; kept.len()];
            for (k, pk) in proj.iter().enumerate() {
                for (j, tk) in t[k].iter().enumerate() {
                    c[j] += pk * tk;
                }
            }
            let terms = c
                .iter()
                .enumerate()
                .filter(|(_, v)| v.abs() > 1e-6)
                .map(|(j, v)| (kept[j], *v))
                .collect();
            dependent.push((i, terms));
        }
    }
    RowBasis { kept, q, dependent }
}
