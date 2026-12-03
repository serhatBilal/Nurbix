//! Linear static analysis with 10-node tetrahedra: isotropic elasticity, fixed boundary faces,
//! forces and pressures on boundary faces; stiffness in block-sparse form, solved by conjugate
//! gradients with a block-Jacobi preconditioner.

use crate::mesh::{gauss4, shape_derivs, BoundaryFace, Tet10Mesh, ABAQUS_FACES, EDGES};
use nurbix_nurbs::Vec3;
use rayon::prelude::*;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Material {
    /// Young's modulus (MPa = N/mm² with millimetres).
    pub young: f64,
    pub poisson: f64,
    /// Density (t/mm³ with millimetres and MPa), for mass only.
    pub density: f64,
}

impl Material {
    pub const STEEL: Material = Material {
        young: 210_000.0,
        poisson: 0.3,
        density: 7.85e-9,
    };
    pub const ALUMINIUM: Material = Material {
        young: 70_000.0,
        poisson: 0.33,
        density: 2.7e-9,
    };

    /// The 6 × 6 elasticity matrix (Voigt order xx, yy, zz, xy, yz, zx; engineering shears).
    pub(crate) fn d(&self) -> [[f64; 6]; 6] {
        let (e, nu) = (self.young, self.poisson);
        let lam = e * nu / ((1.0 + nu) * (1.0 - 2.0 * nu));
        let mu = e / (2.0 * (1.0 + nu));
        let mut d = [[0.0; 6]; 6];
        for i in 0..3 {
            for j in 0..3 {
                d[i][j] = lam;
            }
            d[i][i] = lam + 2.0 * mu;
            d[i + 3][i + 3] = mu;
        }
        d
    }
}

/// What acts on a set of boundary faces.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Load {
    /// A total force spread evenly over the faces' area (N).
    Force(Vec3),
    /// A pressure pushing into the faces (MPa).
    Pressure(f64),
}

pub struct Problem<'a> {
    pub mesh: &'a Tet10Mesh,
    pub material: Material,
    /// Nodes held in place.
    pub fixed: Vec<u32>,
    pub loads: Vec<(Vec<BoundaryFace>, Load)>,
}

#[derive(Clone, Debug, Default)]
pub struct Solution {
    pub displacement: Vec<Vec3>,
    /// Von Mises stress at every node (averaged over its elements).
    pub von_mises: Vec<f64>,
    pub max_displacement: f64,
    pub max_von_mises: f64,
    pub iterations: usize,
    /// Relative residual reached.
    pub residual: f64,
    /// Total applied force and the reaction at the fixed nodes (they balance).
    pub applied: Vec3,
    pub reaction: Vec3,
}

/// Stiffness in 3 × 3 blocks, one row of blocks per node.
#[derive(Clone)]
pub(crate) struct Bsr {
    pub(crate) row: Vec<usize>,
    pub(crate) col: Vec<u32>,
    pub(crate) val: Vec<[[f64; 3]; 3]>,
}

impl Bsr {
    pub(crate) fn find(&self, i: u32, j: u32) -> usize {
        let (a, b) = (self.row[i as usize], self.row[i as usize + 1]);
        a + self.col[a..b]
            .binary_search(&j)
            .expect("node pair in the pattern")
    }

    pub(crate) fn mul(&self, x: &[Vec3], y: &mut [Vec3]) {
        y.par_iter_mut().enumerate().for_each(|(i, yi)| {
            let mut s = Vec3::ZERO;
            for k in self.row[i]..self.row[i + 1] {
                let (b, xj) = (&self.val[k], x[self.col[k] as usize]);
                s += Vec3::new(
                    b[0][0] * xj.x + b[0][1] * xj.y + b[0][2] * xj.z,
                    b[1][0] * xj.x + b[1][1] * xj.y + b[1][2] * xj.z,
                    b[2][0] * xj.x + b[2][1] * xj.y + b[2][2] * xj.z,
                );
            }
            *yi = s;
        });
    }
}

/// Derivatives of the shape functions in space at `l`, and the Jacobian determinant.
fn space_derivs(x: &[Vec3; 10], l: [f64; 4]) -> Option<([[f64; 3]; 10], f64)> {
    let d = shape_derivs(l);
    // J[k] = dx/dξ_k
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
    // rows of J⁻¹ (∂ξ_k/∂x): the reciprocal frame
    let inv = [
        j[1].cross(j[2]) * (1.0 / det),
        j[2].cross(j[0]) * (1.0 / det),
        j[0].cross(j[1]) * (1.0 / det),
    ];
    let mut out = [[0.0; 3]; 10];
    for n in 0..10 {
        let g = inv[0] * d[n][0] + inv[1] * d[n][1] + inv[2] * d[n][2];
        out[n] = [g.x, g.y, g.z];
    }
    Some((out, det))
}

/// Strain (Voigt) from nodal displacements, given spatial shape derivatives.
fn strain(dn: &[[f64; 3]; 10], u: &[Vec3; 10]) -> [f64; 6] {
    let mut e = [0.0; 6];
    for n in 0..10 {
        let [dx, dy, dz] = dn[n];
        let v = u[n];
        e[0] += dx * v.x;
        e[1] += dy * v.y;
        e[2] += dz * v.z;
        e[3] += dy * v.x + dx * v.y;
        e[4] += dz * v.y + dy * v.z;
        e[5] += dz * v.x + dx * v.z;
    }
    e
}

/// Element stiffness: 10 × 10 blocks of 3 × 3.
fn element_stiffness(x: &[Vec3; 10], d: &[[f64; 6]; 6]) -> Option<Vec<[[f64; 3]; 3]>> {
    let mut k = vec![[[0.0; 3]; 3]; 100];
    for (l, w) in gauss4() {
        let (dn, det) = space_derivs(x, l)?;
        let wd = w * det;
        // B_a (6 × 3) for every node
        let b = |a: usize| -> [[f64; 3]; 6] {
            let [dx, dy, dz] = dn[a];
            [
                [dx, 0.0, 0.0],
                [0.0, dy, 0.0],
                [0.0, 0.0, dz],
                [dy, dx, 0.0],
                [0.0, dz, dy],
                [dz, 0.0, dx],
            ]
        };
        let bs: Vec<[[f64; 3]; 6]> = (0..10).map(b).collect();
        // D B_b
        let db: Vec<[[f64; 3]; 6]> = bs
            .iter()
            .map(|bb| {
                let mut r = [[0.0; 3]; 6];
                for i in 0..6 {
                    for c in 0..3 {
                        r[i][c] = (0..6).map(|m| d[i][m] * bb[m][c]).sum();
                    }
                }
                r
            })
            .collect();
        for a in 0..10 {
            for bi in 0..10 {
                let blk = &mut k[a * 10 + bi];
                for r in 0..3 {
                    for c in 0..3 {
                        blk[r][c] += wd * (0..6).map(|m| bs[a][m][r] * db[bi][m][c]).sum::<f64>();
                    }
                }
            }
        }
    }
    Some(k)
}

/// Local indices of a face's corners (outward) and of the mid-side nodes between them.
pub fn face_nodes(face: usize) -> ([usize; 3], [usize; 3]) {
    let c = ABAQUS_FACES[face];
    let mid = |a: usize, b: usize| {
        4 + EDGES
            .iter()
            .position(|e| (e[0] == a && e[1] == b) || (e[0] == b && e[1] == a))
            .expect("an edge of the tetrahedron")
    };
    (c, [mid(c[0], c[1]), mid(c[1], c[2]), mid(c[2], c[0])])
}

/// Degree-4 rule on the reference triangle (Dunavant): (ξ, η, weight), weights summing to 1/2.
pub(crate) fn tri_rule() -> [(f64, f64, f64); 6] {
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

/// Shape functions of the 6-node triangle (corners, then mid-sides 01, 12, 20) and their
/// derivatives in ξ, η.
pub(crate) fn tri6(xi: f64, eta: f64) -> ([f64; 6], [[f64; 2]; 6]) {
    let (l1, l2, l3) = (1.0 - xi - eta, xi, eta);
    let n = [
        l1 * (2.0 * l1 - 1.0),
        l2 * (2.0 * l2 - 1.0),
        l3 * (2.0 * l3 - 1.0),
        4.0 * l1 * l2,
        4.0 * l2 * l3,
        4.0 * l3 * l1,
    ];
    // dL1 = (-1, -1), dL2 = (1, 0), dL3 = (0, 1)
    let d = [
        [-(4.0 * l1 - 1.0), -(4.0 * l1 - 1.0)],
        [4.0 * l2 - 1.0, 0.0],
        [0.0, 4.0 * l3 - 1.0],
        [4.0 * (l1 - l2), -4.0 * l2],
        [4.0 * l3, 4.0 * l2],
        [-4.0 * l3, 4.0 * (l1 - l3)],
    ];
    (n, d)
}

/// The six nodes of a boundary face (corners outward, then mid-sides).
pub fn face_six(mesh: &Tet10Mesh, f: &BoundaryFace) -> [u32; 6] {
    let e = &mesh.elems[f.elem as usize];
    let (c, m) = face_nodes(f.face as usize);
    [e[c[0]], e[c[1]], e[c[2]], e[m[0]], e[m[1]], e[m[2]]]
}

/// ∫ N_i dA and ∫ N_i n dA over a (curved) 6-node face, n the outward unit normal.
fn face_integrals(x: &[Vec3; 6]) -> ([f64; 6], [Vec3; 6]) {
    let mut area = [0.0; 6];
    let mut normal = [Vec3::ZERO; 6];
    for (xi, eta, w) in tri_rule() {
        let (n, d) = tri6(xi, eta);
        let (mut tx, mut ty) = (Vec3::ZERO, Vec3::ZERO);
        for k in 0..6 {
            tx += x[k] * d[k][0];
            ty += x[k] * d[k][1];
        }
        let da = tx.cross(ty);
        for k in 0..6 {
            area[k] += n[k] * da.length() * w;
            normal[k] += da * (n[k] * w);
        }
    }
    (area, normal)
}

/// Area of a set of boundary faces.
pub fn faces_area(mesh: &Tet10Mesh, faces: &[BoundaryFace]) -> f64 {
    faces
        .iter()
        .map(|f| {
            let x = face_six(mesh, f).map(|i| mesh.nodes[i as usize]);
            face_integrals(&x).0.iter().sum::<f64>()
        })
        .sum()
}

/// Nodal forces of the loads (consistent with the quadratic faces).
pub fn nodal_loads(mesh: &Tet10Mesh, loads: &[(Vec<BoundaryFace>, Load)]) -> Vec<Vec3> {
    let mut f = vec![Vec3::ZERO; mesh.nodes.len()];
    for (faces, load) in loads {
        let total_area = faces_area(mesh, faces);
        for face in faces {
            let ids = face_six(mesh, face);
            let x = ids.map(|i| mesh.nodes[i as usize]);
            let (area, normal) = face_integrals(&x);
            for k in 0..6 {
                f[ids[k] as usize] += match *load {
                    Load::Force(t) if total_area > 0.0 => t * (area[k] / total_area),
                    Load::Force(_) => Vec3::ZERO,
                    Load::Pressure(p) => normal[k] * -p,
                };
            }
        }
    }
    f
}

fn von_mises(s: &[f64; 6]) -> f64 {
    let (a, b, c) = (s[0] - s[1], s[1] - s[2], s[2] - s[0]);
    (0.5 * (a * a + b * b + c * c) + 3.0 * (s[3] * s[3] + s[4] * s[4] + s[5] * s[5])).sqrt()
}

pub(crate) fn inv3(m: &[[f64; 3]; 3]) -> [[f64; 3]; 3] {
    let det = m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
        - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
        + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
    if det.abs() < 1e-300 {
        return [[0.0; 3]; 3];
    }
    let i = 1.0 / det;
    [
        [
            (m[1][1] * m[2][2] - m[1][2] * m[2][1]) * i,
            (m[0][2] * m[2][1] - m[0][1] * m[2][2]) * i,
            (m[0][1] * m[1][2] - m[0][2] * m[1][1]) * i,
        ],
        [
            (m[1][2] * m[2][0] - m[1][0] * m[2][2]) * i,
            (m[0][0] * m[2][2] - m[0][2] * m[2][0]) * i,
            (m[0][2] * m[1][0] - m[0][0] * m[1][2]) * i,
        ],
        [
            (m[1][0] * m[2][1] - m[1][1] * m[2][0]) * i,
            (m[0][1] * m[2][0] - m[0][0] * m[2][1]) * i,
            (m[0][0] * m[1][1] - m[0][1] * m[1][0]) * i,
        ],
    ]
}

pub(crate) fn mul3(m: &[[f64; 3]; 3], v: Vec3) -> Vec3 {
    Vec3::new(
        m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z,
        m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z,
        m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z,
    )
}

/// How many aggregates the coarse level of the preconditioner has for `nn` nodes (its dense
/// matrix stays small enough to factor quickly).
pub(crate) fn coarse_size(nn: usize) -> usize {
    (nn / 60).clamp(1, 220)
}

/// The assembled stiffness of a mesh (blocks for every node and the nodes of its elements).
pub(crate) fn stiffness(mesh: &Tet10Mesh, material: &Material) -> Result<Bsr, String> {
    let d = material.d();
    stiffness_of(mesh, &|_| d, &[])
}

/// The stiffness of a mesh whose element `e` has the elasticity matrix `d(e)`, its pattern
/// also holding the node pairs `extra` (both ways).
pub(crate) fn stiffness_of(
    mesh: &Tet10Mesh,
    d: &(dyn Fn(usize) -> [[f64; 6]; 6] + Sync),
    extra: &[(u32, u32)],
) -> Result<Bsr, String> {
    let nn = mesh.nodes.len();
    // the pattern: every node with the nodes of its elements
    let mut adj: Vec<Vec<u32>> = vec![Vec::new(); nn];
    for e in &mesh.elems {
        for &a in e {
            adj[a as usize].extend_from_slice(e);
        }
    }
    for &(a, b) in extra {
        adj[a as usize].push(b);
        adj[b as usize].push(a);
        adj[a as usize].push(a);
        adj[b as usize].push(b);
    }
    let mut row = vec![0usize; nn + 1];
    for (i, a) in adj.iter_mut().enumerate() {
        a.sort_unstable();
        a.dedup();
        row[i + 1] = row[i] + a.len();
    }
    let col: Vec<u32> = adj.into_iter().flatten().collect();
    let mut k = Bsr {
        val: vec![[[0.0; 3]; 3]; col.len()],
        row,
        col,
    };
    let blocks: Vec<Option<Vec<[[f64; 3]; 3]>>> = mesh
        .elems
        .par_iter()
        .enumerate()
        .map(|(i, e)| element_stiffness(&e.map(|i| mesh.nodes[i as usize]), &d(i)))
        .collect();
    for (e, ke) in mesh.elems.iter().zip(blocks) {
        let ke = ke.ok_or("an element is turned inside out (mesh too coarse for the curvature)")?;
        for a in 0..10 {
            for b in 0..10 {
                let at = k.find(e[a], e[b]);
                let src = &ke[a * 10 + b];
                let dst = &mut k.val[at];
                for r in 0..3 {
                    for c in 0..3 {
                        dst[r][c] += src[r][c];
                    }
                }
            }
        }
    }
    Ok(k)
}

/// Solve the problem: displacements to a relative residual of `tol`.
pub fn solve(p: &Problem, tol: f64) -> Result<Solution, String> {
    let mesh = p.mesh;
    let nn = mesh.nodes.len();
    if p.fixed.is_empty() {
        return Err("nothing holds the part: fix at least one face".into());
    }
    let k = stiffness(mesh, &p.material)?;
    let d = p.material.d();
    let mut fixed = vec![false; nn];
    for &i in &p.fixed {
        fixed[i as usize] = true;
    }
    let f = nodal_loads(mesh, &p.loads);
    let (x, iterations, res) = pcg(&k, &f, &fixed, &mesh.nodes, tol)?;
    let applied = f.iter().fold(Vec3::ZERO, |a, &b| a + b);
    // reactions: the unmasked K u at the fixed nodes
    let mut ku = vec![Vec3::ZERO; nn];
    k.mul(&x, &mut ku);
    let reaction = (0..nn)
        .filter(|&i| fixed[i])
        .fold(Vec3::ZERO, |a, i| a + ku[i] - f[i]);
    let von = nodal_von_mises(mesh, &x, &|_| d);
    Ok(Solution {
        max_displacement: x.iter().map(|v| v.length()).fold(0.0, f64::max),
        max_von_mises: von.iter().copied().fold(0.0, f64::max),
        displacement: x,
        von_mises: von,
        iterations,
        residual: res,
        applied,
        reaction,
    })
}

/// K x = f with the `fixed` nodes held, by conjugate gradients to a relative residual of
/// `tol`: the displacements, the iterations and the residual reached.
pub(crate) fn pcg(
    k: &Bsr,
    f: &[Vec3],
    fixed: &[bool],
    nodes: &[Vec3],
    tol: f64,
) -> Result<(Vec<Vec3>, usize, f64), String> {
    pcg_from(k, f, fixed, nodes, tol, None)
}

/// [`pcg`] starting from `start` (zero when `None`); the residual stays relative to `f`.
pub(crate) fn pcg_from(
    k: &Bsr,
    f: &[Vec3],
    fixed: &[bool],
    nodes: &[Vec3],
    tol: f64,
    start: Option<&[Vec3]>,
) -> Result<(Vec<Vec3>, usize, f64), String> {
    let nn = nodes.len();
    let mask = |v: &mut [Vec3]| {
        for (x, &fx) in v.iter_mut().zip(fixed) {
            if fx {
                *x = Vec3::ZERO;
            }
        }
    };
    // preconditioner: the inverse of every node's own block, with a coarse correction on the
    // rigid motions of aggregates of nodes when that can be set up
    let free: Vec<bool> = fixed.iter().map(|f| !f).collect();
    let two = if std::env::var_os("NURBIX_FEA_JACOBI").is_some() {
        None
    } else {
        crate::precond::TwoLevel::new(k, None, nodes, &free, coarse_size(nn))
    };
    let pre: Vec<[[f64; 3]; 3]> = (0..nn)
        .map(|i| {
            if fixed[i] {
                [[0.0; 3]; 3]
            } else {
                inv3(&k.val[k.find(i as u32, i as u32)])
            }
        })
        .collect();
    let precondition = |r: &[Vec3], z: &mut Vec<Vec3>| match &two {
        Some(t) => *z = t.apply(r),
        None => z
            .par_iter_mut()
            .zip(r)
            .zip(&pre)
            .for_each(|((zi, ri), m)| *zi = mul3(m, *ri)),
    };
    let dot = |a: &[Vec3], b: &[Vec3]| -> f64 { a.par_iter().zip(b).map(|(x, y)| x.dot(*y)).sum() };
    let mut r = f.to_vec();
    mask(&mut r);
    let bnorm = dot(&r, &r).sqrt();
    if bnorm == 0.0 {
        return Err("no load acts on the part".into());
    }
    let mut x = match start {
        Some(s) => {
            let mut x = s.to_vec();
            mask(&mut x);
            let mut kx = vec![Vec3::ZERO; nn];
            k.mul(&x, &mut kx);
            mask(&mut kx);
            for (ri, ki) in r.iter_mut().zip(&kx) {
                *ri = *ri - *ki;
            }
            x
        }
        None => vec![Vec3::ZERO; nn],
    };
    if dot(&r, &r).sqrt() / bnorm < tol {
        return Ok((x, 0, dot(&r, &r).sqrt() / bnorm));
    }
    let mut z: Vec<Vec3> = vec![Vec3::ZERO; nn];
    precondition(&r, &mut z);
    let mut dir = z.clone();
    let mut rz = dot(&r, &z);
    let mut q = vec![Vec3::ZERO; nn];
    let max_iter = 20_000.max(10 * (nn as f64).sqrt() as usize);
    let mut iterations = 0;
    let mut res = 1.0;
    for it in 0..max_iter {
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
        res = dot(&r, &r).sqrt() / bnorm;
        iterations = it + 1;
        if res < tol {
            break;
        }
        precondition(&r, &mut z);
        let rz_new = dot(&r, &z);
        let beta = rz_new / rz;
        rz = rz_new;
        dir.par_iter_mut()
            .zip(&z)
            .for_each(|(di, zi)| *di = *zi + *di * beta);
    }
    if res > tol * 100.0 {
        return Err(format!("the solver did not converge (residual {res:.1e})"));
    }
    Ok((x, iterations, res))
}

/// Von Mises stress at every node from displacements `x` (element `e` with elasticity `d(e)`):
/// at the Gauss points, extrapolated linearly to the corners of each element (mid-side nodes
/// take the mean of their two corners), then averaged over the elements at every node.
pub(crate) fn nodal_von_mises(
    mesh: &Tet10Mesh,
    x: &[Vec3],
    d: &(dyn Fn(usize) -> [[f64; 6]; 6] + Sync),
) -> Vec<f64> {
    let nn = mesh.nodes.len();
    let (ga, gb) = (0.585_410_196_624_968_5, 0.138_196_601_125_010_5);
    let elem_stress: Vec<[[f64; 6]; 10]> = mesh
        .elems
        .par_iter()
        .enumerate()
        .map(|(ei, e)| {
            let d = d(ei);
            let xe = e.map(|i| mesh.nodes[i as usize]);
            let ue = e.map(|i| x[i as usize]);
            let mut at_gauss = [[0.0; 6]; 4];
            for (g, (l, _)) in gauss4().iter().enumerate() {
                if let Some((dn, _)) = space_derivs(&xe, *l) {
                    let eps = strain(&dn, &ue);
                    for i in 0..6 {
                        at_gauss[g][i] = (0..6).map(|m| d[i][m] * eps[m]).sum::<f64>();
                    }
                }
            }
            let mut out = [[0.0; 6]; 10];
            for i in 0..6 {
                let total: f64 = (0..4).map(|g| at_gauss[g][i]).sum();
                for c in 0..4 {
                    out[c][i] = (at_gauss[c][i] - gb * total) / (ga - gb);
                }
                for (m, [a, b]) in EDGES.iter().enumerate() {
                    out[4 + m][i] = 0.5 * (out[*a][i] + out[*b][i]);
                }
            }
            out
        })
        .collect();
    let mut acc = vec![([0.0; 6], 0u32); nn];
    for (e, s) in mesh.elems.iter().zip(&elem_stress) {
        for (k, &i) in e.iter().enumerate() {
            let a = &mut acc[i as usize];
            for c in 0..6 {
                a.0[c] += s[k][c];
            }
            a.1 += 1;
        }
    }
    acc.iter()
        .map(|(s, n)| {
            if *n == 0 {
                0.0
            } else {
                von_mises(&s.map(|v| v / *n as f64))
            }
        })
        .collect()
}
