//! NURBS curves (The NURBS Book, Chapters 3–5).

use crate::basis::{basis_funs, ders_basis_funs, find_span, small_basis, small_ders, SMALL};
use crate::math::{binomial, Vec3, Vec4};
use crate::Error;

/// Rational B-spline curve stored in homogeneous coordinates.
#[derive(Clone, Debug, PartialEq)]
pub struct NurbsCurve {
    degree: usize,
    knots: Vec<f64>,
    ctrl: Vec<Vec4>,
}

impl NurbsCurve {
    /// Build a curve from Cartesian control points and weights.
    pub fn new(
        degree: usize,
        knots: Vec<f64>,
        points: &[Vec3],
        weights: &[f64],
    ) -> Result<Self, Error> {
        if points.len() != weights.len() {
            return Err(Error::Invalid("points/weights length mismatch"));
        }
        if weights.iter().any(|&w| w <= 0.0) {
            return Err(Error::Invalid("weights must be positive"));
        }
        let ctrl = points
            .iter()
            .zip(weights)
            .map(|(&p, &w)| Vec4::from_point(p, w))
            .collect();
        Self::from_homogeneous(degree, knots, ctrl)
    }

    /// Non-rational convenience constructor (all weights 1).
    pub fn new_bspline(degree: usize, knots: Vec<f64>, points: &[Vec3]) -> Result<Self, Error> {
        Self::new(degree, knots, points, &vec![1.0; points.len()])
    }

    pub fn from_homogeneous(
        degree: usize,
        knots: Vec<f64>,
        ctrl: Vec<Vec4>,
    ) -> Result<Self, Error> {
        if degree == 0 {
            return Err(Error::Invalid("degree must be >= 1"));
        }
        if ctrl.len() <= degree {
            return Err(Error::Invalid("need at least degree+1 control points"));
        }
        if knots.len() != ctrl.len() + degree + 1 {
            return Err(Error::Invalid(
                "knots.len() must equal ctrl.len() + degree + 1",
            ));
        }
        if knots.windows(2).any(|w| w[0] > w[1]) {
            return Err(Error::Invalid("knot vector must be non-decreasing"));
        }
        if knots[degree] >= knots[ctrl.len()] {
            return Err(Error::Invalid("empty parameter domain"));
        }
        Ok(Self {
            degree,
            knots,
            ctrl,
        })
    }

    pub fn degree(&self) -> usize {
        self.degree
    }
    pub fn knots(&self) -> &[f64] {
        &self.knots
    }
    pub fn control_points(&self) -> &[Vec4] {
        &self.ctrl
    }
    /// Valid parameter interval `[u_p, u_{n+1}]`.
    pub fn domain(&self) -> (f64, f64) {
        (self.knots[self.degree], self.knots[self.ctrl.len()])
    }

    fn n(&self) -> usize {
        self.ctrl.len() - 1
    }

    /// A3.1 / A4.1 — point on the curve.
    pub fn point_at(&self, u: f64) -> Vec3 {
        let p = self.degree;
        let span = find_span(self.n(), p, u, &self.knots);
        let sum = |nb: &[f64]| {
            let mut cw = Vec4::ZERO;
            for (j, &nj) in nb.iter().enumerate() {
                cw += self.ctrl[span - p + j] * nj;
            }
            cw.project()
        };
        if p <= SMALL {
            return sum(&small_basis(span, u, p, &self.knots)[..=p]);
        }
        sum(&basis_funs(span, u, p, &self.knots))
    }

    /// A3.2 / A4.2 — point and derivatives up to order `d`; `result[k]` is C^(k)(u).
    pub fn derivs_at(&self, u: f64, d: usize) -> Vec<Vec3> {
        if d <= 2 && self.degree <= SMALL {
            return self.few_derivs(u, d)[..=d].to_vec();
        }
        self.derivs_any(u, d)
    }

    fn derivs_any(&self, u: f64, d: usize) -> Vec<Vec3> {
        let p = self.degree;
        let du = d.min(p);
        let span = find_span(self.n(), p, u, &self.knots);
        let nders = ders_basis_funs(span, u, p, du, &self.knots);
        let mut cw = vec![Vec4::ZERO; d + 1];
        for k in 0..=du {
            for j in 0..=p {
                cw[k] += self.ctrl[span - p + j] * nders[k][j];
            }
        }
        unweighted(&cw)
    }

    /// The point and the first two derivatives (zero past the degree).
    pub fn two_derivs_at(&self, u: f64) -> [Vec3; 3] {
        if self.degree <= SMALL {
            return self.few_derivs(u, 2);
        }
        let d = self.derivs_any(u, 2);
        [d[0], d[1], d[2]]
    }

    /// The point and the first derivative.
    pub fn tangent_at(&self, u: f64) -> [Vec3; 2] {
        if self.degree <= SMALL {
            let [point, first, _] = self.few_derivs(u, 1);
            return [point, first];
        }
        let d = self.derivs_any(u, 1);
        [d[0], d[1]]
    }

    /// [`NurbsCurve::derivs_any`] up to the second derivative without a memory allocation (for
    /// degrees up to [`SMALL`]; those past `d` are zero): the same sums in the same order, so
    /// the same numbers.
    fn few_derivs(&self, u: f64, d: usize) -> [Vec3; 3] {
        let p = self.degree;
        let du = d.min(p);
        let span = find_span(self.n(), p, u, &self.knots);
        let nders = small_ders(span, u, p, du, &self.knots);
        let mut cw = [Vec4::ZERO; 3];
        for (row, sum) in nders.iter().zip(&mut cw).take(du + 1) {
            for (j, x) in row[..=p].iter().enumerate() {
                *sum += self.ctrl[span - p + j] * *x;
            }
        }
        let mut out = unweighted_two(cw);
        out.iter_mut().skip(d + 1).for_each(|x| *x = Vec3::ZERO);
        out
    }

    /// A3.3 — control points of the derivative curves up to order `d` (at most the degree):
    /// `result[k][i]` is the `i`-th control point of C_w^(k), the k-th derivative of the curve in
    /// homogeneous coordinates, a curve of degree `p − k` on the knots without the first and last
    /// `k` (`result[0]` is the control net itself). For a curve whose weights are all 1 these are
    /// the derivative curves of the curve itself (their weight components are 0).
    pub fn deriv_ctrl(&self, d: usize) -> Vec<Vec<Vec4>> {
        self.deriv_ctrl_in(d, 0, self.n())
    }

    /// A3.3 over the control points `r1..=r2` (at least `p + 1` of them).
    fn deriv_ctrl_in(&self, d: usize, r1: usize, r2: usize) -> Vec<Vec<Vec4>> {
        let p = self.degree;
        let r = r2 - r1;
        let u = &self.knots;
        let mut pk = vec![self.ctrl[r1..=r2].to_vec()];
        for k in 1..=d.min(p) {
            let tmp = (p - k + 1) as f64;
            let prev = &pk[k - 1];
            let row = (0..=r - k)
                .map(|i| {
                    // zero where the derivative's basis function is (a knot of multiplicity
                    // above p - k leaves the span empty)
                    let span = u[r1 + i + p + 1] - u[r1 + i + k];
                    if span > 0.0 {
                        (prev[i + 1] - prev[i]) * (tmp / span)
                    } else {
                        Vec4::ZERO
                    }
                })
                .collect();
            pk.push(row);
        }
        pk
    }

    /// A3.4 — point and derivatives up to order `d` from the control points of the derivative
    /// curves (A3.3 over the `p + 1` points of the span): the same values as [`Self::derivs_at`].
    pub fn derivs_by_ctrl(&self, u: f64, d: usize) -> Vec<Vec3> {
        let p = self.degree;
        let span = find_span(self.n(), p, u, &self.knots);
        let pk = self.deriv_ctrl_in(d, span - p, span);
        let mut cw = vec![Vec4::ZERO; d + 1];
        for (k, row) in pk.iter().enumerate() {
            let nb = basis_funs(span, u, p - k, &self.knots);
            for (c, b) in row.iter().zip(&nb) {
                cw[k] += *c * *b;
            }
        }
        unweighted(&cw)
    }

    /// The first derivative of a curve with equal weights as a curve of degree `p − 1` on the
    /// knots without the first and last (the hodograph); `None` for a rational or degree-1 curve.
    pub fn hodograph(&self) -> Option<NurbsCurve> {
        let w = self.ctrl[0].w;
        if self.degree < 2 || self.ctrl.iter().any(|c| c.w != w) {
            return None;
        }
        let pts: Vec<Vec3> = self.deriv_ctrl(1)[1].iter().map(|c| c.xyz() / w).collect();
        let knots = self.knots[1..self.knots.len() - 1].to_vec();
        NurbsCurve::new_bspline(self.degree - 1, knots, &pts).ok()
    }

    /// A5.1 — insert knot `u` `r` times, leaving the geometry unchanged.
    pub fn insert_knot(&self, u: f64, r: usize) -> Result<NurbsCurve, Error> {
        let p = self.degree;
        let n = self.n();
        let (u0, u1) = self.domain();
        if !(u > u0 && u < u1) {
            return Err(Error::Invalid("knot must lie strictly inside the domain"));
        }
        if r == 0 {
            return Ok(self.clone());
        }
        let k = find_span(n, p, u, &self.knots);
        let s = self.knots.iter().filter(|&&x| x == u).count();
        if r + s > p {
            return Err(Error::Invalid("multiplicity would exceed degree"));
        }
        let m = n + p + 1;
        let up = &self.knots;
        let pw = &self.ctrl;

        let mut uq = Vec::with_capacity(m + r + 1);
        uq.extend_from_slice(&up[..=k]);
        uq.extend(std::iter::repeat_n(u, r));
        uq.extend_from_slice(&up[k + 1..=m]);

        let mut qw = vec![Vec4::ZERO; n + 1 + r];
        qw[..=(k - p)].copy_from_slice(&pw[..=(k - p)]);
        for i in (k - s)..=n {
            qw[i + r] = pw[i];
        }
        let mut rw: Vec<Vec4> = (0..=(p - s)).map(|i| pw[k - p + i]).collect();

        let mut l = 0;
        for j in 1..=r {
            l = k - p + j;
            for i in 0..=(p - j - s) {
                let alpha = (u - up[l + i]) / (up[i + k + 1] - up[l + i]);
                rw[i] = rw[i + 1] * alpha + rw[i] * (1.0 - alpha);
            }
            qw[l] = rw[0];
            qw[k + r - j - s] = rw[p - j - s];
        }
        for i in (l + 1)..(k - s) {
            qw[i] = rw[i - l];
        }
        NurbsCurve::from_homogeneous(p, uq, qw)
    }

    /// A5.4 — insert a sorted list of knots `x` at once, leaving the geometry unchanged.
    pub fn refine_knots(&self, x: &[f64]) -> Result<NurbsCurve, Error> {
        if x.is_empty() {
            return Ok(self.clone());
        }
        let p = self.degree;
        let n = self.n();
        let (u0, u1) = self.domain();
        if x.windows(2).any(|w| w[0] > w[1]) {
            return Err(Error::Invalid("knots to insert must be sorted"));
        }
        if x.iter().any(|&v| !(v > u0 && v < u1)) {
            return Err(Error::Invalid("knot must lie strictly inside the domain"));
        }
        let count = |v: f64, s: &[f64]| s.iter().filter(|&&k| k == v).count();
        if x.iter().any(|&v| count(v, &self.knots) + count(v, x) > p) {
            return Err(Error::Invalid("multiplicity would exceed degree"));
        }

        let m = n + p + 1;
        let r = x.len() - 1;
        let (u, pw) = (&self.knots, &self.ctrl);
        let a = find_span(n, p, x[0], u);
        let b = find_span(n, p, x[r], u) + 1;

        let mut qw = vec![Vec4::ZERO; n + r + 2];
        let mut ubar = vec![0.0; m + r + 2];
        qw[..=(a - p)].copy_from_slice(&pw[..=(a - p)]);
        for j in (b - 1)..=n {
            qw[j + r + 1] = pw[j];
        }
        ubar[..=a].copy_from_slice(&u[..=a]);
        for j in (b + p)..=m {
            ubar[j + r + 1] = u[j];
        }

        let (mut i, mut k) = (b + p - 1, b + p + r);
        for j in (0..=r).rev() {
            while x[j] <= u[i] && i > a {
                qw[k - p - 1] = pw[i - p - 1];
                ubar[k] = u[i];
                k -= 1;
                i -= 1;
            }
            qw[k - p - 1] = qw[k - p];
            for l in 1..=p {
                let ind = k - p + l;
                let alfa = ubar[k + l] - x[j];
                if alfa == 0.0 {
                    qw[ind - 1] = qw[ind];
                } else {
                    let alfa = alfa / (ubar[k + l] - u[i + l - p]);
                    qw[ind - 1] = qw[ind - 1] * alfa + qw[ind] * (1.0 - alfa);
                }
            }
            ubar[k] = x[j];
            k -= 1;
        }
        NurbsCurve::from_homogeneous(p, ubar, qw)
    }

    /// Split into Bézier segments (each degree `p`, `p+1` control points).
    pub fn decompose_bezier(&self) -> Result<Vec<NurbsCurve>, Error> {
        let p = self.degree;
        let (u0, u1) = self.domain();
        let mut extra = Vec::new();
        let mut i = 0;
        while i < self.knots.len() {
            let v = self.knots[i];
            let mult = self.knots[i..].iter().take_while(|&&k| k == v).count();
            if v > u0 && v < u1 {
                extra.extend(std::iter::repeat_n(v, p - mult));
            }
            i += mult;
        }
        let refined = self.refine_knots(&extra)?;
        let (rk, rc) = (&refined.knots, &refined.ctrl);
        let nseg = (rc.len() - 1) / p;
        (0..nseg)
            .map(|s| {
                let (a, b) = (rk[s * p + p], rk[s * p + p + 1]);
                let mut kn = vec![a; p + 1];
                kn.extend(std::iter::repeat_n(b, p + 1));
                NurbsCurve::from_homogeneous(p, kn, rc[s * p..=s * p + p].to_vec())
            })
            .collect()
    }
}

/// [`unweighted`] of the point and the first two derivatives.
fn unweighted_two(cw: [Vec4; 3]) -> [Vec3; 3] {
    let w = cw[0].w;
    let point = cw[0].xyz() / w;
    let first = (cw[1].xyz() - point * cw[1].w) / w;
    let second = (cw[2].xyz() - first * (2.0 * cw[1].w) - point * cw[2].w) / w;
    [point, first, second]
}

/// A4.2's last step: the Cartesian derivatives of a curve from those of its homogeneous form
/// (`cw[k]` = C_w^(k)), the weight function's contribution removed.
fn unweighted(cw: &[Vec4]) -> Vec<Vec3> {
    let mut ck: Vec<Vec3> = Vec::with_capacity(cw.len());
    for k in 0..cw.len() {
        let mut v = cw[k].xyz();
        for i in 1..=k {
            v = v - ck[k - i] * (binomial(k, i) * cw[i].w);
        }
        ck.push(v / cw[0].w);
    }
    ck
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn two_derivatives_without_allocation_are_the_same_numbers() {
        for degree in 1..=11usize {
            let n = degree + 4;
            let point =
                |i: usize| Vec3::new(i as f64, (1.7 * i as f64).sin(), 0.3 * (i * i) as f64);
            let points: Vec<Vec3> = (0..n).map(point).collect();
            let weights: Vec<f64> = (0..n).map(|i| 1.0 + 0.4 * (i as f64).cos()).collect();
            let mut knots = vec![0.0; degree + 1];
            knots.extend([0.2, 0.55, 0.7]);
            knots.extend(vec![1.0; degree + 1]);
            let c = NurbsCurve::new(degree, knots, &points, &weights).unwrap();
            for k in 0..=40 {
                let u = k as f64 / 40.0;
                assert_eq!(
                    c.derivs_at(u, 2),
                    c.two_derivs_at(u),
                    "degree {degree} at {u}"
                );
            }
        }
    }
}
