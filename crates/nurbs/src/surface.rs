//! NURBS surfaces (The NURBS Book, Chapters 3–4).

use crate::basis::{basis_funs, ders_basis_funs, find_span, small_basis, small_ders, SMALL};
use crate::math::{binomial, Vec3, Vec4};
use crate::Error;

/// Tensor-product rational B-spline surface. Control net is row-major:
/// `ctrl[i * nv + j]` with `i` along `u` and `j` along `v`.
#[derive(Clone, Debug)]
pub struct NurbsSurface {
    degree_u: usize,
    degree_v: usize,
    knots_u: Vec<f64>,
    knots_v: Vec<f64>,
    nu: usize,
    nv: usize,
    ctrl: Vec<Vec4>,
}

impl NurbsSurface {
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        degree_u: usize,
        degree_v: usize,
        knots_u: Vec<f64>,
        knots_v: Vec<f64>,
        nu: usize,
        nv: usize,
        points: &[Vec3],
        weights: &[f64],
    ) -> Result<Self, Error> {
        if degree_u == 0 || degree_v == 0 {
            return Err(Error::Invalid("degree must be >= 1"));
        }
        if points.len() != nu * nv || weights.len() != points.len() {
            return Err(Error::Invalid("control net size mismatch"));
        }
        if nu <= degree_u || nv <= degree_v {
            return Err(Error::Invalid("too few control points for degree"));
        }
        if knots_u.len() != nu + degree_u + 1 || knots_v.len() != nv + degree_v + 1 {
            return Err(Error::Invalid("knot vector length mismatch"));
        }
        if knots_u
            .windows(2)
            .chain(knots_v.windows(2))
            .any(|w| w[0] > w[1])
        {
            return Err(Error::Invalid("knot vector must be non-decreasing"));
        }
        if weights.iter().any(|&w| w <= 0.0) {
            return Err(Error::Invalid("weights must be positive"));
        }
        let ctrl = points
            .iter()
            .zip(weights)
            .map(|(&p, &w)| Vec4::from_point(p, w))
            .collect();
        Ok(Self {
            degree_u,
            degree_v,
            knots_u,
            knots_v,
            nu,
            nv,
            ctrl,
        })
    }

    /// Build from a homogeneous control net (row-major, `ctrl[i * nv + j]`).
    pub fn from_homogeneous(
        degree: (usize, usize),
        knots: (Vec<f64>, Vec<f64>),
        size: (usize, usize),
        ctrl: Vec<Vec4>,
    ) -> Result<Self, Error> {
        let pts: Vec<Vec3> = ctrl.iter().map(|c| c.project()).collect();
        let w: Vec<f64> = ctrl.iter().map(|c| c.w).collect();
        Self::new(
            degree.0, degree.1, knots.0, knots.1, size.0, size.1, &pts, &w,
        )
    }

    pub fn knots_u(&self) -> &[f64] {
        &self.knots_u
    }
    pub fn knots_v(&self) -> &[f64] {
        &self.knots_v
    }
    /// Number of control points along (u, v).
    pub fn net_size(&self) -> (usize, usize) {
        (self.nu, self.nv)
    }

    pub fn degrees(&self) -> (usize, usize) {
        (self.degree_u, self.degree_v)
    }
    pub fn control_points(&self) -> &[Vec4] {
        &self.ctrl
    }

    pub fn domain_u(&self) -> (f64, f64) {
        (self.knots_u[self.degree_u], self.knots_u[self.nu])
    }
    pub fn domain_v(&self) -> (f64, f64) {
        (self.knots_v[self.degree_v], self.knots_v[self.nv])
    }

    /// A4.3 — point on the surface.
    pub fn point_at(&self, u: f64, v: f64) -> Vec3 {
        let (p, q) = (self.degree_u, self.degree_v);
        let uspan = find_span(self.nu - 1, p, u, &self.knots_u);
        let vspan = find_span(self.nv - 1, q, v, &self.knots_v);
        if p <= SMALL && q <= SMALL {
            let nu_b = small_basis(uspan, u, p, &self.knots_u);
            let nv_b = small_basis(vspan, v, q, &self.knots_v);
            return self.blend(uspan, vspan, &nu_b[..=p], &nv_b[..=q]).project();
        }
        let nu_b = basis_funs(uspan, u, p, &self.knots_u);
        let nv_b = basis_funs(vspan, v, q, &self.knots_v);
        self.blend(uspan, vspan, &nu_b, &nv_b).project()
    }

    /// The control points round the spans, weighed by the two directions' functions.
    fn blend(&self, uspan: usize, vspan: usize, nu_b: &[f64], nv_b: &[f64]) -> Vec4 {
        let (p, q) = (self.degree_u, self.degree_v);
        let mut sw = Vec4::ZERO;
        for (l, &nvl) in nv_b.iter().enumerate() {
            let mut temp = Vec4::ZERO;
            for (k, &nuk) in nu_b.iter().enumerate() {
                temp += self.ctrl[(uspan - p + k) * self.nv + (vspan - q + l)] * nuk;
            }
            sw += temp * nvl;
        }
        sw
    }

    /// [`Self::derivs_at`] for `d` 1 or 2, without a memory allocation: what searches on a
    /// surface ask for again and again.
    pub fn partials(&self, u: f64, v: f64, d: usize) -> [[Vec3; 3]; 3] {
        let (p, q) = (self.degree_u, self.degree_v);
        let d = d.min(2);
        let mut skl = [[Vec3::ZERO; 3]; 3];
        if p > SMALL || q > SMALL {
            let all = self.derivs_at(u, v, d);
            for (to, from) in skl.iter_mut().zip(&all) {
                to[..=d].copy_from_slice(from);
            }
            return skl;
        }
        let (du, dv) = (d.min(p), d.min(q));
        let uspan = find_span(self.nu - 1, p, u, &self.knots_u);
        let vspan = find_span(self.nv - 1, q, v, &self.knots_v);
        let nu_d = small_ders(uspan, u, p, du, &self.knots_u);
        let nv_d = small_ders(vspan, v, q, dv, &self.knots_v);
        let mut aw = [[Vec4::ZERO; 3]; 3];
        for k in 0..=du {
            let mut temp = [Vec4::ZERO; SMALL + 1];
            for (r, w) in nu_d[k][..=p].iter().enumerate() {
                let row = (uspan - p + r) * self.nv + vspan - q;
                for (t, c) in temp.iter_mut().zip(&self.ctrl[row..=row + q]) {
                    *t += *c * *w;
                }
            }
            for l in 0..=(d - k).min(dv) {
                for (t, w) in temp[..=q].iter().zip(&nv_d[l]) {
                    aw[k][l] += *t * *w;
                }
            }
        }
        let w = |k: usize, l: usize| aw[k][l].w;
        let w00 = w(0, 0);
        let s00 = aw[0][0].xyz() / w00;
        skl[0][0] = s00;
        skl[0][1] = (aw[0][1].xyz() - s00 * w(0, 1)) / w00;
        skl[1][0] = (aw[1][0].xyz() - s00 * w(1, 0)) / w00;
        if d == 2 {
            let (su, sv) = (skl[1][0], skl[0][1]);
            skl[0][2] = (aw[0][2].xyz() - sv * (2.0 * w(0, 1)) - s00 * w(0, 2)) / w00;
            skl[2][0] = (aw[2][0].xyz() - su * (2.0 * w(1, 0)) - s00 * w(2, 0)) / w00;
            skl[1][1] = (aw[1][1].xyz() - su * w(0, 1) - sv * w(1, 0) - s00 * w(1, 1)) / w00;
        }
        skl
    }

    /// A3.6 / A4.4 — point and partial derivatives up to total order `d`.
    /// `result[k][l]` is ∂^(k+l)S / ∂u^k ∂v^l (zero when `k + l > d`).
    pub fn derivs_at(&self, u: f64, v: f64, d: usize) -> Vec<Vec<Vec3>> {
        let (p, q) = (self.degree_u, self.degree_v);
        let (du, dv) = (d.min(p), d.min(q));
        let uspan = find_span(self.nu - 1, p, u, &self.knots_u);
        let vspan = find_span(self.nv - 1, q, v, &self.knots_v);
        let nu_d = ders_basis_funs(uspan, u, p, du, &self.knots_u);
        let nv_d = ders_basis_funs(vspan, v, q, dv, &self.knots_v);

        let mut aw = vec![vec![Vec4::ZERO; d + 1]; d + 1];
        for k in 0..=du {
            let mut temp = vec![Vec4::ZERO; q + 1];
            for (s, t) in temp.iter_mut().enumerate() {
                for r in 0..=p {
                    *t += self.ctrl[(uspan - p + r) * self.nv + (vspan - q + s)] * nu_d[k][r];
                }
            }
            for l in 0..=(d - k).min(dv) {
                for (s, t) in temp.iter().enumerate() {
                    aw[k][l] += *t * nv_d[l][s];
                }
            }
        }

        let w00 = aw[0][0].w;
        let mut skl = vec![vec![Vec3::ZERO; d + 1]; d + 1];
        for k in 0..=d {
            for l in 0..=(d - k) {
                let mut val = aw[k][l].xyz();
                for j in 1..=l {
                    val = val - skl[k][l - j] * (binomial(l, j) * aw[0][j].w);
                }
                for i in 1..=k {
                    val = val - skl[k - i][l] * (binomial(k, i) * aw[i][0].w);
                    let mut v2 = Vec3::ZERO;
                    for j in 1..=l {
                        v2 += skl[k - i][l - j] * (binomial(l, j) * aw[i][j].w);
                    }
                    val = val - v2 * binomial(k, i);
                }
                skl[k][l] = val / w00;
            }
        }
        skl
    }

    /// Unit surface normal `Su × Sv` at `(u, v)`; on a side that is a single point (a pole) what
    /// it comes to beside it. `None` where there is none.
    pub fn normal_at(&self, u: f64, v: f64) -> Option<Vec3> {
        let one = |n: Vec3, least: f64| {
            let len = n.length();
            (len > least).then(|| n / len)
        };
        let ((u0, u1), (v0, v1)) = (self.domain_u(), self.domain_v());
        let d = self.partials(u, v, 1);
        let (su, sv) = (d[1][0], d[0][1]);
        let (along_u, along_v) = (su.length() * (u1 - u0), sv.length() * (v1 - v0));
        // (only a side has all of the surface on its one hand)
        let side = |x: f64, lo: f64, hi: f64| (x - lo).min(hi - x) <= 1e-6 * (hi - lo);
        let on_side = match along_v < along_u {
            true => side(u, u0, u1),
            false => side(v, v0, v1),
        };
        // (points that coincide but for rounding lie in no direction from each other)
        if !on_side || along_u.min(along_v) > 1e-9 * along_u.max(along_v) {
            return one(su.cross(sv), 1e-14);
        }
        let suv = self.partials(u, v, 2)[1][1];
        let twist = suv.length() * (u1 - u0) * (v1 - v0);
        if twist < 1e-9 * along_u.max(along_v) {
            return None;
        }
        let way = |x: f64, lo: f64, hi: f64| if x - lo < hi - x { 1.0 } else { -1.0 };
        match along_v < along_u {
            true => one(su.cross(suv) * way(u, u0, u1), 1e-14),
            false => one(suv.cross(sv) * way(v, v0, v1), 1e-14),
        }
    }
}
