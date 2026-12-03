//! Steady heat conduction with the 10-node tetrahedra: isotropic conductivity, faces held at a
//! temperature, heat flowing in through faces, convection from faces to the surroundings, and
//! heat made in the volume. The conductance is a scalar sparse matrix solved by conjugate
//! gradients with a Jacobi preconditioner.
//!
//! Units follow the model's millimetres: conductivity in W/(mm·K) (steel's 50 W/(m·K) is
//! 0.05), film coefficients in W/(mm²·K) (25 W/(m²·K) is 2.5e-5), heat made in W/mm³;
//! temperatures in any one scale (°C or K).

use crate::mesh::{gauss4, shape_derivs, BoundaryFace, Tet10Mesh, EDGES};
use crate::solve::face_six;
use nurbix_nurbs::Vec3;

/// What holds on a set of boundary faces.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ThermalBc {
    /// The faces kept at this temperature.
    Temperature(f64),
    /// This much heat (W) flowing in through the faces, spread evenly over their area.
    Heat(f64),
    /// Convection to surroundings at `ambient` with film coefficient `film` (W/(mm²·K)).
    Convection { film: f64, ambient: f64 },
}

pub struct ThermalProblem<'a> {
    pub mesh: &'a Tet10Mesh,
    /// W/(mm·K).
    pub conductivity: f64,
    pub faces: Vec<(Vec<BoundaryFace>, ThermalBc)>,
    /// Heat made in the volume (W/mm³).
    pub source: f64,
}

#[derive(Clone, Debug, Default)]
pub struct ThermalSolution {
    pub temperature: Vec<f64>,
    /// Heat flux −k ∇T at every node (W/mm², averaged over its elements).
    pub flux: Vec<Vec3>,
    pub min: f64,
    pub max: f64,
    /// Heat flowing in through each set of faces (W, negative where it leaves), in the order
    /// of the problem's faces; with the heat made inside they add up to zero.
    pub heat_in: Vec<f64>,
    /// Heat made inside (W).
    pub made: f64,
    pub iterations: usize,
    pub residual: f64,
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

/// Spatial gradients of the shape functions at `l` and the Jacobian determinant.
fn gradients(x: &[Vec3; 10], l: [f64; 4]) -> Option<([Vec3; 10], f64)> {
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

/// Degree-4 rule on the reference triangle (ξ, η, weight; weights summing to 1/2).
fn tri_rule() -> [(f64, f64, f64); 6] {
    let (a1, w1) = (0.445_948_490_915_965, 0.223_381_589_678_011 / 2.0);
    let (a2, w2) = (0.091_576_213_509_771, 0.109_951_743_655_322 / 2.0);
    [
        (a1, a1, w1),
        (1.0 - 2.0 * a1, a1, w1),
        (a1, 1.0 - 2.0 * a1, w1),
        (a2, a2, w2),
        (1.0 - 2.0 * a2, a2, w2),
        (a2, 1.0 - 2.0 * a2, w2),
    ]
}

/// The 6-node triangle's shape functions (corners, then mid-sides 01, 12, 20) and the area
/// element at (ξ, η) of the face through `x`.
fn tri6(x: &[Vec3; 6], xi: f64, eta: f64) -> ([f64; 6], f64) {
    let (l1, l2, l3) = (1.0 - xi - eta, xi, eta);
    let n = [
        l1 * (2.0 * l1 - 1.0),
        l2 * (2.0 * l2 - 1.0),
        l3 * (2.0 * l3 - 1.0),
        4.0 * l1 * l2,
        4.0 * l2 * l3,
        4.0 * l3 * l1,
    ];
    let d = [
        [-(4.0 * l1 - 1.0), -(4.0 * l1 - 1.0)],
        [4.0 * l2 - 1.0, 0.0],
        [0.0, 4.0 * l3 - 1.0],
        [4.0 * (l1 - l2), -4.0 * l2],
        [4.0 * l3, 4.0 * l2],
        [-4.0 * l3, 4.0 * (l1 - l3)],
    ];
    let (mut tx, mut ty) = (Vec3::ZERO, Vec3::ZERO);
    for k in 0..6 {
        tx += x[k] * d[k][0];
        ty += x[k] * d[k][1];
    }
    (n, tx.cross(ty).length())
}

/// A symmetric sparse matrix in rows (columns sorted).
struct Csr {
    row: Vec<usize>,
    col: Vec<u32>,
    val: Vec<f64>,
}

impl Csr {
    /// The pattern of the mesh: node pairs sharing an element.
    fn pattern(mesh: &Tet10Mesh) -> Csr {
        let n = mesh.nodes.len();
        let mut adj: Vec<Vec<u32>> = vec![Vec::new(); n];
        for e in &mesh.elems {
            for &a in e {
                adj[a as usize].extend_from_slice(e);
            }
        }
        let mut row = vec![0];
        let mut col = Vec::new();
        for a in adj.iter_mut() {
            a.sort_unstable();
            a.dedup();
            col.extend_from_slice(a);
            row.push(col.len());
        }
        let val = vec![0.0; col.len()];
        Csr { row, col, val }
    }

    fn at(&mut self, i: u32, j: u32) -> &mut f64 {
        let (a, b) = (self.row[i as usize], self.row[i as usize + 1]);
        let k = a + self.col[a..b]
            .binary_search(&j)
            .expect("node pair in the pattern");
        &mut self.val[k]
    }

    fn mul(&self, x: &[f64], y: &mut [f64]) {
        for (i, yi) in y.iter_mut().enumerate() {
            *yi = (self.row[i]..self.row[i + 1])
                .map(|k| self.val[k] * x[self.col[k] as usize])
                .sum();
        }
    }
}

/// The temperature field of `p`, solved to the relative residual `tol`.
pub fn solve_thermal(p: &ThermalProblem, tol: f64) -> Result<ThermalSolution, String> {
    let mesh = p.mesh;
    let n = mesh.nodes.len();
    if n == 0 || mesh.elems.is_empty() {
        return Err("empty mesh".into());
    }
    if p.conductivity <= 0.0 {
        return Err("the conductivity must be positive".into());
    }
    let mut k = Csr::pattern(mesh);
    let mut f = vec![0.0; n];
    // conduction and heat made inside
    let mut made = 0.0;
    for e in &mesh.elems {
        let x = e.map(|i| mesh.nodes[i as usize]);
        for (l, w) in gauss4() {
            let (g, det) = gradients(&x, l).ok_or("an element is turned inside out")?;
            let wd = w * det;
            for a in 0..10 {
                for b in 0..10 {
                    *k.at(e[a], e[b]) += wd * p.conductivity * g[a].dot(g[b]);
                }
            }
            if p.source != 0.0 {
                let nl = shape(l);
                for a in 0..10 {
                    f[e[a] as usize] += wd * p.source * nl[a];
                }
                made += wd * p.source;
            }
        }
    }
    // the faces: heat in, convection, and the nodes held at a temperature (the first set a
    // node is on decides)
    let mut held: Vec<Option<(usize, f64)>> = vec![None; n];
    for (set, (faces, bc)) in p.faces.iter().enumerate() {
        let area: f64 = faces
            .iter()
            .map(|fc| {
                let x = face_six(mesh, fc).map(|i| mesh.nodes[i as usize]);
                tri_rule()
                    .iter()
                    .map(|&(xi, eta, w)| tri6(&x, xi, eta).1 * w)
                    .sum::<f64>()
            })
            .sum();
        for fc in faces {
            let ids = face_six(mesh, fc);
            let x = ids.map(|i| mesh.nodes[i as usize]);
            match *bc {
                ThermalBc::Temperature(t) => {
                    for &i in &ids {
                        if held[i as usize].is_none() {
                            held[i as usize] = Some((set, t));
                        }
                    }
                }
                ThermalBc::Heat(q) if area > 0.0 => {
                    for (xi, eta, w) in tri_rule() {
                        let (nn, da) = tri6(&x, xi, eta);
                        for a in 0..6 {
                            f[ids[a] as usize] += q / area * nn[a] * da * w;
                        }
                    }
                }
                ThermalBc::Heat(_) => {}
                ThermalBc::Convection { film, ambient } => {
                    for (xi, eta, w) in tri_rule() {
                        let (nn, da) = tri6(&x, xi, eta);
                        for a in 0..6 {
                            f[ids[a] as usize] += film * ambient * nn[a] * da * w;
                            for b in 0..6 {
                                *k.at(ids[a], ids[b]) += film * nn[a] * nn[b] * da * w;
                            }
                        }
                    }
                }
            }
        }
    }
    let convects = p.faces.iter().any(|(fs, bc)| {
        !fs.is_empty() && matches!(bc, ThermalBc::Convection { film, .. } if *film > 0.0)
    });
    if held.iter().all(|h| h.is_none()) && !convects {
        return Err("a temperature or convection is needed somewhere".into());
    }
    // free nodes: K_ff T_f = f_f − K_fh T_h
    let mut t: Vec<f64> = held.iter().map(|h| h.map_or(0.0, |(_, v)| v)).collect();
    let free: Vec<bool> = held.iter().map(|h| h.is_none()).collect();
    let mut b = f.clone();
    for i in 0..n {
        if free[i] {
            for kk in k.row[i]..k.row[i + 1] {
                let j = k.col[kk] as usize;
                if !free[j] {
                    b[i] -= k.val[kk] * t[j];
                }
            }
        }
    }
    // the matrix restricted to the free nodes (held rows and columns act as the identity)
    let mut kf = Csr {
        row: k.row.clone(),
        col: k.col.clone(),
        val: k.val.clone(),
    };
    for i in 0..n {
        for kk in kf.row[i]..kf.row[i + 1] {
            let j = kf.col[kk] as usize;
            if !free[i] || !free[j] {
                kf.val[kk] = if i == j { 1.0 } else { 0.0 };
            }
        }
        if !free[i] {
            b[i] = t[i];
        }
    }
    // conjugate gradients, Jacobi preconditioned
    let diag: Vec<f64> = (0..n)
        .map(|i| {
            (kf.row[i]..kf.row[i + 1])
                .find(|&kk| kf.col[kk] as usize == i)
                .map_or(1.0, |kk| kf.val[kk])
        })
        .collect();
    let mut r = vec![0.0; n];
    kf.mul(&t, &mut r);
    for i in 0..n {
        r[i] = b[i] - r[i];
    }
    let norm_b = b.iter().map(|v| v * v).sum::<f64>().sqrt().max(1e-300);
    let mut z: Vec<f64> = (0..n).map(|i| r[i] / diag[i]).collect();
    let mut d = z.clone();
    let mut rz: f64 = (0..n).map(|i| r[i] * z[i]).sum();
    let mut q = vec![0.0; n];
    let (mut iterations, mut residual) = (0, 1.0);
    for it in 0..20 * n.max(100) {
        residual = r.iter().map(|v| v * v).sum::<f64>().sqrt() / norm_b;
        iterations = it;
        if residual <= tol {
            break;
        }
        kf.mul(&d, &mut q);
        let dq: f64 = (0..n).map(|i| d[i] * q[i]).sum();
        if dq.abs() < 1e-300 {
            break;
        }
        let alpha = rz / dq;
        for i in 0..n {
            t[i] += alpha * d[i];
            r[i] -= alpha * q[i];
        }
        for i in 0..n {
            z[i] = r[i] / diag[i];
        }
        let rz_new: f64 = (0..n).map(|i| r[i] * z[i]).sum();
        let beta = rz_new / rz;
        rz = rz_new;
        for i in 0..n {
            d[i] = z[i] + beta * d[i];
        }
    }
    if residual > tol.max(1e-6) * 10.0 {
        return Err(format!(
            "conjugate gradients stalled at residual {residual:.2e}"
        ));
    }
    // heat through each set: held nodes take what the equations leave over (K T − f), heat
    // given in is as given, convection is h (T∞ − T) over the faces
    let mut heat_in = vec![0.0; p.faces.len()];
    let mut kt = vec![0.0; n];
    k.mul(&t, &mut kt);
    for i in 0..n {
        if let Some((set, _)) = held[i] {
            heat_in[set] += kt[i] - f[i];
        }
    }
    for (set, (faces, bc)) in p.faces.iter().enumerate() {
        match *bc {
            ThermalBc::Heat(q) if !faces.is_empty() => heat_in[set] = q,
            ThermalBc::Convection { film, ambient } => {
                for fc in faces {
                    let ids = face_six(mesh, fc);
                    let x = ids.map(|i| mesh.nodes[i as usize]);
                    for (xi, eta, w) in tri_rule() {
                        let (nn, da) = tri6(&x, xi, eta);
                        let tx: f64 = (0..6).map(|a| nn[a] * t[ids[a] as usize]).sum();
                        heat_in[set] += film * (ambient - tx) * da * w;
                    }
                }
            }
            _ => {}
        }
    }
    // nodal heat flux, averaged over the elements at each node
    let mut flux = vec![Vec3::ZERO; n];
    let mut count = vec![0u32; n];
    let nodes_l: Vec<[f64; 4]> = (0..10)
        .map(|m| {
            let mut l = [0.0; 4];
            if m < 4 {
                l[m] = 1.0;
            } else {
                let [a, b] = EDGES[m - 4];
                l[a] = 0.5;
                l[b] = 0.5;
            }
            l
        })
        .collect();
    for e in &mesh.elems {
        let x = e.map(|i| mesh.nodes[i as usize]);
        for (m, &l) in nodes_l.iter().enumerate() {
            if let Some((g, _)) = gradients(&x, l) {
                let grad = (0..10).fold(Vec3::ZERO, |s, a| s + g[a] * t[e[a] as usize]);
                flux[e[m] as usize] += grad * -p.conductivity;
                count[e[m] as usize] += 1;
            }
        }
    }
    for (q, c) in flux.iter_mut().zip(&count) {
        if *c > 0 {
            *q = *q / *c as f64;
        }
    }
    let (min, max) = t
        .iter()
        .fold((f64::MAX, f64::MIN), |(a, b), &v| (a.min(v), b.max(v)));
    Ok(ThermalSolution {
        temperature: t,
        flux,
        min,
        max,
        heat_in,
        made,
        iterations,
        residual,
    })
}
