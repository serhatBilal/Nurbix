//! B-spline basis functions (The NURBS Book, Chapter 2).

/// A2.1 — index of the knot span containing `u`.
///
/// `n` is the index of the last control point (`ctrl.len() - 1`), `p` the degree.
/// Returns `i` with `knots[i] <= u < knots[i+1]`; for `u == knots[n+1]` returns `n`.
pub fn find_span(n: usize, p: usize, u: f64, knots: &[f64]) -> usize {
    if u >= knots[n + 1] {
        return n;
    }
    if u <= knots[p] {
        return p;
    }
    let (mut low, mut high) = (p, n + 1);
    let mut mid = (low + high) / 2;
    while u < knots[mid] || u >= knots[mid + 1] {
        if u < knots[mid] {
            high = mid;
        } else {
            low = mid;
        }
        mid = (low + high) / 2;
    }
    mid
}

/// A2.2 — the `p+1` non-vanishing basis functions `N[i-p..=i]` at `u`.
pub fn basis_funs(span: usize, u: f64, p: usize, knots: &[f64]) -> Vec<f64> {
    let mut n = vec![0.0; p + 1];
    let mut left = vec![0.0; p + 1];
    let mut right = vec![0.0; p + 1];
    n[0] = 1.0;
    for j in 1..=p {
        left[j] = u - knots[span + 1 - j];
        right[j] = knots[span + j] - u;
        let mut saved = 0.0;
        for r in 0..j {
            let temp = n[r] / (right[r + 1] + left[j - r]);
            n[r] = saved + right[r + 1] * temp;
            saved = left[j - r] * temp;
        }
        n[j] = saved;
    }
    n
}

/// A2.3 — non-vanishing basis functions and their derivatives up to order `nd`.
///
/// Result `ders[k][j]` is the k-th derivative of `N[span-p+j, p]`.
/// Rows above the degree are zero.
pub fn ders_basis_funs(span: usize, u: f64, p: usize, nd: usize, knots: &[f64]) -> Vec<Vec<f64>> {
    let mut ndu = vec![vec![0.0; p + 1]; p + 1];
    let mut left = vec![0.0; p + 1];
    let mut right = vec![0.0; p + 1];
    ndu[0][0] = 1.0;
    for j in 1..=p {
        left[j] = u - knots[span + 1 - j];
        right[j] = knots[span + j] - u;
        let mut saved = 0.0;
        for r in 0..j {
            ndu[j][r] = right[r + 1] + left[j - r];
            let temp = ndu[r][j - 1] / ndu[j][r];
            ndu[r][j] = saved + right[r + 1] * temp;
            saved = left[j - r] * temp;
        }
        ndu[j][j] = saved;
    }

    let mut ders = vec![vec![0.0; p + 1]; nd + 1];
    for j in 0..=p {
        ders[0][j] = ndu[j][p];
    }

    let n = nd.min(p);
    let mut a = [vec![0.0; p + 1], vec![0.0; p + 1]];
    for r in 0..=p as isize {
        let (mut s1, mut s2) = (0usize, 1usize);
        a[0][0] = 1.0;
        for k in 1..=n as isize {
            let mut d = 0.0;
            let rk = r - k;
            let pk = p as isize - k;
            if r >= k {
                a[s2][0] = a[s1][0] / ndu[(pk + 1) as usize][rk as usize];
                d = a[s2][0] * ndu[rk as usize][pk as usize];
            }
            let j1 = if rk >= -1 { 1 } else { -rk };
            let j2 = if r - 1 <= pk { k - 1 } else { p as isize - r };
            for j in j1..=j2 {
                let (ju, rj) = (j as usize, (rk + j) as usize);
                a[s2][ju] = (a[s1][ju] - a[s1][ju - 1]) / ndu[(pk + 1) as usize][rj];
                d += a[s2][ju] * ndu[rj][pk as usize];
            }
            if r <= pk {
                a[s2][k as usize] = -a[s1][(k - 1) as usize] / ndu[(pk + 1) as usize][r as usize];
                d += a[s2][k as usize] * ndu[r as usize][pk as usize];
            }
            ders[k as usize][r as usize] = d;
            std::mem::swap(&mut s1, &mut s2);
        }
    }

    let mut fac = p as f64;
    for k in 1..=n {
        for j in 0..=p {
            ders[k][j] *= fac;
        }
        fac *= (p - k) as f64;
    }
    ders
}

/// The highest degree [`small_ders`] and [`small_basis`] take.
pub const SMALL: usize = 9;

/// [`basis_funs`] without a memory allocation, for degrees up to [`SMALL`].
pub(crate) fn small_basis(span: usize, u: f64, p: usize, knots: &[f64]) -> [f64; SMALL + 1] {
    let mut n = [0.0; SMALL + 1];
    let mut left = [0.0; SMALL + 1];
    let mut right = [0.0; SMALL + 1];
    n[0] = 1.0;
    for j in 1..=p {
        left[j] = u - knots[span + 1 - j];
        right[j] = knots[span + j] - u;
        let mut saved = 0.0;
        for r in 0..j {
            let temp = n[r] / (right[r + 1] + left[j - r]);
            n[r] = saved + right[r + 1] * temp;
            saved = left[j - r] * temp;
        }
        n[j] = saved;
    }
    n
}

/// [`ders_basis_funs`] without a memory allocation, for degrees up to [`SMALL`] and
/// derivatives up to the second (`nd`, no more than the degree): the same sums in the same
/// order, so the same numbers.
pub(crate) fn small_ders(
    span: usize,
    u: f64,
    p: usize,
    nd: usize,
    knots: &[f64],
) -> [[f64; SMALL + 1]; 3] {
    let mut ndu = [[0.0; SMALL + 1]; SMALL + 1];
    let mut left = [0.0; SMALL + 1];
    let mut right = [0.0; SMALL + 1];
    ndu[0][0] = 1.0;
    for j in 1..=p {
        left[j] = u - knots[span + 1 - j];
        right[j] = knots[span + j] - u;
        let mut saved = 0.0;
        for r in 0..j {
            ndu[j][r] = right[r + 1] + left[j - r];
            let temp = ndu[r][j - 1] / ndu[j][r];
            ndu[r][j] = saved + right[r + 1] * temp;
            saved = left[j - r] * temp;
        }
        ndu[j][j] = saved;
    }
    let mut ders = [[0.0; SMALL + 1]; 3];
    for j in 0..=p {
        ders[0][j] = ndu[j][p];
    }
    // the triangle of A2.3 written out for the first and the second derivative
    if nd >= 1 {
        for r in 0..=p {
            let before = if r >= 1 { 1.0 / ndu[p][r - 1] } else { 0.0 };
            let after = if r < p { -1.0 / ndu[p][r] } else { 0.0 };
            let mut d = 0.0;
            if r >= 1 {
                d = before * ndu[r - 1][p - 1];
            }
            if r < p {
                d += after * ndu[r][p - 1];
            }
            ders[1][r] = d;
            if nd < 2 {
                continue;
            }
            let row = p - 1;
            let mut d = 0.0;
            if r >= 2 {
                d = before / ndu[row][r - 2] * ndu[r - 2][p - 2];
            }
            if r >= 1 && r < p {
                d += (after - before) / ndu[row][r - 1] * ndu[r - 1][p - 2];
            }
            if r + 2 <= p {
                d += -after / ndu[row][r] * ndu[r][p - 2];
            }
            ders[2][r] = d;
        }
    }
    let mut fac = p as f64;
    for (k, row) in ders.iter_mut().enumerate().skip(1).take(nd) {
        for x in &mut row[..=p] {
            *x *= fac;
        }
        fac *= (p - k) as f64;
    }
    ders
}

/// A2.4 — a single basis function `N[i, p](u)`.
pub fn one_basis_fun(p: usize, knots: &[f64], i: usize, u: f64) -> f64 {
    let m = knots.len() - 1;
    if (i == 0 && u == knots[0]) || (i == m - p - 1 && u == knots[m]) {
        return 1.0;
    }
    if u < knots[i] || u >= knots[i + p + 1] {
        return 0.0;
    }
    let mut n = vec![0.0; p + 1];
    for (j, nj) in n.iter_mut().enumerate() {
        if u >= knots[i + j] && u < knots[i + j + 1] {
            *nj = 1.0;
        }
    }
    for k in 1..=p {
        let mut saved = if n[0] == 0.0 {
            0.0
        } else {
            (u - knots[i]) * n[0] / (knots[i + k] - knots[i])
        };
        for j in 0..(p - k + 1) {
            let (ul, ur) = (knots[i + j + 1], knots[i + j + k + 1]);
            if n[j + 1] == 0.0 {
                n[j] = saved;
                saved = 0.0;
            } else {
                let temp = n[j + 1] / (ur - ul);
                n[j] = saved + (ur - u) * temp;
                saved = (u - ul) * temp;
            }
        }
    }
    n[0]
}
