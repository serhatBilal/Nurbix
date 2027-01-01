//! Linear static analysis with 10-node tetrahedra: isotropic elasticity, fixed boundary faces,
//! forces and pressures on boundary faces; stiffness in block-sparse form, solved by conjugate
//! gradients with a block-Jacobi preconditioner.

use crate::hold::Hold;
use crate::mesh::{gauss4, shape_derivs, BoundaryFace, Tet10Mesh, ABAQUS_FACES, EDGES};
use nurbix_nurbs::Vec3;
use rayon::prelude::*;

/// The sum of `of` over `all`, added up in the same pieces whatever threads do it: the last digits
/// are the same every time, and so is what a long way of steps makes of them.
pub(crate) fn total<T: Sync>(all: &[T], of: impl Fn(&T) -> f64 + Sync) -> f64 {
    let own = all.par_chunks(1024).map(|c| c.iter().map(&of).sum());
    own.collect::<Vec<f64>>().iter().sum()
}

pub(crate) fn dot(a: &[Vec3], b: &[Vec3]) -> f64 {
    let own = (a.par_chunks(1024).zip(b.par_chunks(1024)))
        .map(|(a, b)| a.iter().zip(b).map(|(x, y)| x.dot(*y)).sum());
    own.collect::<Vec<f64>>().iter().sum()
}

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
    /// A moment (N·mm, right-handed) about an axis, as shear growing with the distance from it.
    Torque { at: Vec3, axis: Vec3, moment: f64 },
    /// The force (N) of a pin in a bore or a bearing on a shaft: pressure on the half of the
    /// round face it leans on, most in the middle. The force goes across the face's axis.
    Bearing(Vec3),
}

/// What acts on every bit of a part.
#[derive(Clone, Debug, Default)]
pub struct Bulk {
    /// The acceleration of gravity, or of what the part stands on turned about (mm/s²).
    pub gravity: Vec3,
    /// A turning part: a point of the axis, its direction and the speed (rad/s).
    pub spin: Option<(Vec3, Vec3, f64)>,
    /// How much warmer every node is than where the part is free of stress, and how much the
    /// material grows for each degree (1/K).
    pub warm: Option<(Vec<f64>, f64)>,
}

pub struct Problem<'a> {
    pub mesh: &'a Tet10Mesh,
    pub material: Material,
    /// Nodes held in place.
    pub fixed: Vec<u32>,
    /// Nodes that slide but do not leave: each with a direction it cannot move along.
    pub slides: Vec<(u32, Vec3)>,
    pub loads: Vec<(Vec<BoundaryFace>, Load)>,
    pub bulk: Bulk,
}

#[derive(Clone, Debug, Default)]
pub struct Solution {
    pub displacement: Vec<Vec3>,
    /// The stress at every node (averaged over its elements): xx, yy, zz, xy, yz, zx.
    pub stress: Vec<[f64; 6]>,
    /// Von Mises stress at every node.
    pub von_mises: Vec<f64>,
    pub max_displacement: f64,
    pub max_von_mises: f64,
    pub iterations: usize,
    /// Relative residual reached.
    pub residual: f64,
    /// Total applied force and the reaction at the fixed nodes (they balance).
    pub applied: Vec3,
    pub reaction: Vec3,
    /// The force of what holds the part, node by node (none where it is not worked out).
    pub holds: Vec<Vec3>,
    /// The ways to move as a whole that nothing holds: what acts balances along them, and the
    /// displacements are told without a motion of the whole that way.
    pub floats: usize,
}

/// Stiffness in 3 × 3 blocks, one row of blocks per node.
#[derive(Clone)]
pub(crate) struct Bsr {
    pub(crate) row: Vec<usize>,
    pub(crate) col: Vec<u32>,
    pub(crate) val: Vec<[[f64; 3]; 3]>,
    /// Springs between many nodes at once: how stiff, and how far every node stretches them.
    pub(crate) ranks: Vec<(f64, Vec<(u32, Vec3)>)>,
}

impl Bsr {
    pub(crate) fn find(&self, i: u32, j: u32) -> usize {
        let (a, b) = (self.row[i as usize], self.row[i as usize + 1]);
        a + self.col[a..b]
            .binary_search(&j)
            .expect("node pair in the pattern")
    }

    pub(crate) fn mul_all(&self, x: &[&[Vec3]]) -> Vec<Vec<Vec3>> {
        mul_all(self, x, |at, v| mul3(&self.val[at], v))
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
        for (k, way) in &self.ranks {
            let far: f64 = way.iter().map(|(n, w)| x[*n as usize].dot(*w)).sum();
            way.iter()
                .for_each(|(n, w)| y[*n as usize] += *w * (k * far));
        }
    }
}

/// Products of several vectors at once by a matrix of this pattern whose blocks `add` puts in:
/// it is read once for all of them.
pub(crate) fn mul_all(
    k: &Bsr,
    x: &[&[Vec3]],
    add: impl Fn(usize, Vec3) -> Vec3 + Sync,
) -> Vec<Vec<Vec3>> {
    const PIECE: usize = 256;
    let n = k.row.len() - 1;
    let mut out = vec![vec![Vec3::ZERO; n]; x.len()];
    let mut parts: Vec<Vec<&mut [Vec3]>> = (0..n.div_ceil(PIECE))
        .map(|_| Vec::with_capacity(x.len()))
        .collect();
    for y in &mut out {
        y.chunks_mut(PIECE)
            .zip(&mut parts)
            .for_each(|(c, p)| p.push(c));
    }
    parts.into_par_iter().enumerate().for_each(|(p, mut own)| {
        for i in p * PIECE..((p + 1) * PIECE).min(n) {
            for at in k.row[i]..k.row[i + 1] {
                let j = k.col[at] as usize;
                for (y, x) in own.iter_mut().zip(x) {
                    y[i - p * PIECE] += add(at, x[j]);
                }
            }
        }
    });
    out
}

/// Derivatives of the shape functions in space at `l`, and the Jacobian determinant.
pub(crate) fn space_derivs(x: &[Vec3; 10], l: [f64; 4]) -> Option<([[f64; 3]; 10], f64)> {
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
pub(crate) fn strain(dn: &[[f64; 3]; 10], u: &[Vec3; 10]) -> [f64; 6] {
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

/// ∫ g(point, outward unit normal) dA over a 6-node face.
fn over_face(x: &[Vec3; 6], g: impl Fn(Vec3, Vec3) -> f64) -> f64 {
    let mut sum = 0.0;
    for (xi, eta, w) in tri_rule() {
        let (p, da, _) = face_point(x, xi, eta);
        sum += g(p, da / da.length().max(1e-300)) * da.length() * w;
    }
    sum
}

/// The point of a 6-node face at (ξ, η), its area vector there and the shape functions.
pub(crate) fn face_point(x: &[Vec3; 6], xi: f64, eta: f64) -> (Vec3, Vec3, [f64; 6]) {
    let (n, d) = tri6(xi, eta);
    let (mut p, mut tx, mut ty) = (Vec3::ZERO, Vec3::ZERO, Vec3::ZERO);
    for k in 0..6 {
        p += x[k] * n[k];
        tx += x[k] * d[k][0];
        ty += x[k] * d[k][1];
    }
    (p, tx.cross(ty), n)
}

/// The forces at a face's nodes of a load that is not the same all over it, for a share of 1.
fn shared(x: &[Vec3; 6], load: &Load) -> [Vec3; 6] {
    let mut out = [Vec3::ZERO; 6];
    for (xi, eta, w) in tri_rule() {
        let (p, da, n) = face_point(x, xi, eta);
        let pull = match *load {
            Load::Torque { at, axis, .. } => {
                (axis / axis.length().max(1e-300)).cross(p - at) * da.length()
            }
            Load::Bearing(force) => {
                let e = force / force.length().max(1e-300);
                let lean = (-da.dot(e)).max(0.0) / da.length().max(1e-300);
                da * -lean
            }
            _ => Vec3::ZERO,
        };
        for k in 0..6 {
            out[k] += pull * (n[k] * w);
        }
    }
    out
}

/// Nodal forces of what acts on every bit of the part; the warmth's apart, as what it does
/// to a part held nowhere adds up to nothing.
pub(crate) fn bulk_loads(mesh: &Tet10Mesh, m: &Material, bulk: &Bulk) -> (Vec<Vec3>, Vec<Vec3>) {
    let nn = mesh.nodes.len();
    let (mut f, mut g) = (vec![Vec3::ZERO; nn], vec![Vec3::ZERO; nn]);
    let pulls = |p: Vec3| bulk.pull(p) * m.density;
    if bulk.gravity != Vec3::ZERO || bulk.spin.is_some() {
        let rule = crate::modal::gauss14();
        let own: Vec<[Vec3; 10]> = (mesh.elems.par_iter())
            .map(|e| {
                let x = e.map(|i| mesh.nodes[i as usize]);
                let mut out = [Vec3::ZERO; 10];
                for (l, w) in &rule {
                    let n = crate::modal::shape(*l);
                    let p = (0..10).fold(Vec3::ZERO, |a, k| a + x[k] * n[k]);
                    let a = pulls(p) * (w * crate::mesh::jacobian_det(&x, *l));
                    (0..10).for_each(|k| out[k] += a * n[k]);
                }
                out
            })
            .collect();
        for (e, o) in mesh.elems.iter().zip(&own) {
            (0..10).for_each(|k| f[e[k] as usize] += o[k]);
        }
    }
    if bulk.warm.is_some() {
        let d = m.d();
        for e in &mesh.elems {
            let x = e.map(|i| mesh.nodes[i as usize]);
            for (l, w) in gauss4() {
                let Some((dn, det)) = space_derivs(&x, l) else {
                    continue;
                };
                let grown = bulk.grown(e, l);
                // (the same all ways: the stress it takes to undo it)
                let s = (d[0][0] + 2.0 * d[0][1]) * grown * w * det;
                for k in 0..10 {
                    g[e[k] as usize] += Vec3::new(dn[k][0], dn[k][1], dn[k][2]) * s;
                }
            }
        }
    }
    (f, g)
}

impl Bulk {
    /// What pulls at a point, for a mass of 1.
    pub(crate) fn pull(&self, p: Vec3) -> Vec3 {
        let mut a = self.gravity;
        if let Some((at, axis, speed)) = self.spin {
            let n = axis / axis.length().max(1e-300);
            let r = p - at;
            a += (r - n * r.dot(n)) * (speed * speed);
        }
        a
    }

    /// How much the warmth stretches the material at `l` of an element.
    pub(crate) fn grown(&self, e: &[u32; 10], l: [f64; 4]) -> f64 {
        let Some((warm, by)) = &self.warm else {
            return 0.0;
        };
        let n = crate::modal::shape(l);
        by * (0..10).map(|k| n[k] * warm[e[k] as usize]).sum::<f64>()
    }
}

/// Which way a pin has to lean for its pressure on the part of a round face there is to add up
/// to `force`, and how much: the pressure is that share of how squarely a bit faces it.
/// `facing` sums n nᵀ over the area whose way out `n` is against the way given. None where no
/// pressure on the face makes that force.
pub(crate) fn leaning(force: Vec3, facing: &dyn Fn(Vec3) -> [[f64; 3]; 3]) -> Option<Vec3> {
    let mut g = force;
    for _ in 0..60 {
        let mut a = facing(g);
        let by = 1e-9 * (a[0][0] + a[1][1] + a[2][2]);
        if by.is_nan() || by <= 0.0 {
            return None;
        }
        (0..3).for_each(|k| a[k][k] += by);
        let next = mul3(&inv3(&a), force);
        let moved = (next - g).length();
        // (halfway: which bits it touches changes with the way it leans)
        g = if moved < 1e-3 * next.length() {
            next
        } else {
            (g * (next.length() / g.length().max(1e-300)) + next) * 0.5
        };
        if moved <= 1e-12 * g.length() {
            break;
        }
    }
    let gives = mul3(&facing(g), g);
    ((gives - force).length() < 1e-6 * force.length())
        .then(|| g * (force.dot(force) / gives.dot(force)))
}

/// A moment or a pin's force as it is to be shared out over the faces, and the share: a moment
/// turns about the middle of the faces, so that no force is left over where they do not go all
/// the way round, and a pin leans so that its force is the one wanted.
fn aimed(mesh: &Tet10Mesh, faces: &[BoundaryFace], load: &Load) -> (Load, f64) {
    let over = |g: &dyn Fn(Vec3, Vec3) -> f64| -> f64 {
        let six = |f| face_six(mesh, f).map(|i| mesh.nodes[i as usize]);
        faces.iter().map(|f| over_face(&six(f), g)).sum()
    };
    let part = |v: Vec3, k: usize| [v.x, v.y, v.z][k];
    let or_none = |share: f64| if share.is_finite() { share } else { 0.0 };
    match *load {
        Load::Torque { axis, moment, .. } => {
            let n = axis / axis.length().max(1e-300);
            let all = over(&|_, _| 1.0);
            let mid = |k: usize| over(&|p, _| part(p, k)) / all;
            let at = Vec3::new(mid(0), mid(1), mid(2));
            let whole = over(&|p, _| n.cross(p - at).dot(n.cross(p - at)));
            let turns = Load::Torque { at, axis, moment };
            (turns, or_none(moment / whole))
        }
        Load::Bearing(force) => {
            let facing = |g: Vec3| {
                std::array::from_fn(|r| {
                    std::array::from_fn(|c| {
                        over(&|_, n| {
                            if n.dot(g) < 0.0 {
                                part(n, r) * part(n, c)
                            } else {
                                0.0
                            }
                        })
                    })
                })
            };
            if let Some(g) = leaning(force, &facing) {
                return (Load::Bearing(g), g.length());
            }
            let e = force / force.length().max(1e-300);
            let whole = over(&|_, n| (-n.dot(e)).max(0.0).powi(2));
            (Load::Bearing(force), or_none(force.length() / whole))
        }
        _ => (*load, 1.0),
    }
}

/// Nodal forces of the loads (consistent with the quadratic faces).
pub fn nodal_loads(mesh: &Tet10Mesh, loads: &[(Vec<BoundaryFace>, Load)]) -> Vec<Vec3> {
    let mut f = vec![Vec3::ZERO; mesh.nodes.len()];
    for (faces, load) in loads {
        let total_area = faces_area(mesh, faces);
        let (load, share) = &aimed(mesh, faces, load);
        for face in faces {
            let ids = face_six(mesh, face);
            let x = ids.map(|i| mesh.nodes[i as usize]);
            if let Load::Torque { .. } | Load::Bearing(_) = load {
                for (k, v) in shared(&x, load).into_iter().enumerate() {
                    f[ids[k] as usize] += v * *share;
                }
                continue;
            }
            let (area, normal) = face_integrals(&x);
            for k in 0..6 {
                f[ids[k] as usize] += match *load {
                    Load::Force(t) if total_area > 0.0 => t * (area[k] / total_area),
                    Load::Force(_) => Vec3::ZERO,
                    Load::Pressure(p) => normal[k] * -p,
                    Load::Torque { .. } | Load::Bearing(_) => Vec3::ZERO,
                };
            }
        }
    }
    f
}

pub fn von_mises(s: &[f64; 6]) -> f64 {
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

#[inline(always)]
pub(crate) fn mul3(m: &[[f64; 3]; 3], v: Vec3) -> Vec3 {
    Vec3::new(
        m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z,
        m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z,
        m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z,
    )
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
        ranks: Vec::new(),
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

/// The supports of the parts of an assembly, their nodes counted on from part to part.
pub(crate) fn held_parts(bodies: &[crate::Body], offset: &[u32], nn: usize) -> Hold {
    let (mut fixed, mut slides) = (Vec::new(), Vec::new());
    for (b, o) in bodies.iter().zip(offset) {
        fixed.extend(b.fixed.iter().map(|i| i + o));
        slides.extend(b.slides.iter().map(|(i, n)| (i + o, *n)));
    }
    Hold::new(nn, &fixed, &slides)
}

/// The supports of a problem; an error when they leave it a way to move as a whole.
pub(crate) fn held(p: &Problem) -> Result<Hold, String> {
    if p.fixed.is_empty() && p.slides.is_empty() {
        return Err("nothing holds the part: fix at least one face".into());
    }
    let hold = Hold::new(p.mesh.nodes.len(), &p.fixed, &p.slides);
    if !hold.loose(&p.mesh.nodes).is_empty() {
        return Err("the part can still move as a whole: hold it in more directions".into());
    }
    Ok(hold)
}

/// The supports of a problem and the motions of the whole they leave (as [`Hold::loose`] tells
/// them), if what acts at the nodes, `f`, balances along each of those: then a hold at a point
/// for every one of them, which bears nothing, makes the problem one with an answer.
fn held_or_balanced(p: &Problem, f: &[Vec3]) -> Result<(Hold, Vec<[f64; 6]>), String> {
    let nodes = &p.mesh.nodes;
    let hold = Hold::new(nodes.len(), &p.fixed, &p.slides);
    let loose = hold.loose(nodes);
    if loose.is_empty() {
        return Ok((hold, loose));
    }
    let (c, size) = crate::hold::extent(nodes);
    let moved = |m: &[f64; 6], x: Vec3| {
        let d = (x - c) / size;
        (0..6).fold(Vec3::ZERO, |a, k| a + crate::hold::rigid(k, d) * m[k])
    };
    for m in &loose {
        let (mut work, mut all) = (0.0, 0.0);
        for (x, f) in nodes.iter().zip(f) {
            let w = moved(m, *x).dot(*f);
            work += w;
            all += w.abs();
        }
        let over = 100.0 * work.abs() / all.max(f64::MIN_POSITIVE);
        if over > 50.0 {
            return held(p).map(|h| (h, Vec::new()));
        }
        if over > 0.01 {
            return Err(format!(
                "nothing holds the part against moving as a whole some way, and what acts on it does not balance that way: {over:.2} % is left over"
            ));
        }
    }
    // a node and a direction for each: every time where most of what is left of them shows
    let mut left = loose.clone();
    let mut slides = p.slides.clone();
    while !left.is_empty() {
        let mut best = (0.0, 0, Vec3::ZERO);
        for (i, x) in nodes.iter().enumerate().filter(|(i, _)| !hold.holds(*i)) {
            for k in 0..3 {
                let e = crate::hold::rigid(k, Vec3::ZERO);
                let g: f64 = left.iter().map(|m| moved(m, *x).dot(e).powi(2)).sum();
                if g > best.0 * (1.0 + 1e-9) {
                    best = (g, i, e);
                }
            }
        }
        let (g, i, e) = best;
        if g <= 0.0 {
            return held(p).map(|h| (h, Vec::new()));
        }
        slides.push((i as u32, e));
        // the motions that do not move it that way are left
        let a: Vec<f64> = (left.iter()).map(|m| moved(m, nodes[i]).dot(e)).collect();
        let most = (0..a.len()).max_by(|&i, &j| a[i].abs().total_cmp(&a[j].abs()));
        let most = most.unwrap_or(0);
        let by = left.swap_remove(most);
        let own = a[most];
        let mut a = a;
        a.swap_remove(most);
        for (m, a) in left.iter_mut().zip(&a) {
            (0..6).for_each(|k| m[k] -= by[k] * a / own);
            let l = m.iter().map(|v| v * v).sum::<f64>().sqrt();
            m.iter_mut().for_each(|v| *v /= l);
        }
    }
    let pinned = Hold::new(nodes.len(), &p.fixed, &slides);
    if !pinned.loose(nodes).is_empty() {
        return held(p).map(|h| (h, Vec::new()));
    }
    Ok((pinned, loose))
}

/// Takes the motions `loose` of the whole out of the displacements `x`.
fn settle(nodes: &[Vec3], loose: &[[f64; 6]], x: &mut [Vec3]) {
    let (c, size) = crate::hold::extent(nodes);
    let mut ways: Vec<Vec<Vec3>> = Vec::new();
    let dot = |a: &[Vec3], b: &[Vec3]| a.iter().zip(b).map(|(a, b)| a.dot(*b)).sum::<f64>();
    for m in loose {
        let at = |p: &Vec3| {
            let d = (*p - c) / size;
            (0..6).fold(Vec3::ZERO, |a, k| a + crate::hold::rigid(k, d) * m[k])
        };
        let mut w: Vec<Vec3> = nodes.iter().map(at).collect();
        for o in &ways {
            let s = dot(&w, o);
            w.iter_mut().zip(o).for_each(|(a, b)| *a = *a - *b * s);
        }
        let l = dot(&w, &w).sqrt();
        if l > 0.0 {
            w.iter_mut().for_each(|a| *a = *a / l);
            ways.push(w);
        }
    }
    for w in &ways {
        let s = dot(x, w);
        x.iter_mut().zip(w).for_each(|(a, b)| *a = *a - *b * s);
    }
}

/// The forces at the nodes of everything that acts on a problem, and what is applied in all.
pub(crate) fn all_loads(p: &Problem) -> (Vec<Vec3>, Vec3) {
    loads_of(p.mesh, &p.material, &p.loads, &p.bulk)
}

pub(crate) fn loads_of(
    mesh: &Tet10Mesh,
    material: &Material,
    loads: &[(Vec<BoundaryFace>, Load)],
    bulk: &Bulk,
) -> (Vec<Vec3>, Vec3) {
    let mut f = nodal_loads(mesh, loads);
    let (pulls, warm) = bulk_loads(mesh, material, bulk);
    f.iter_mut().zip(&pulls).for_each(|(a, b)| *a += *b);
    let applied = f.iter().fold(Vec3::ZERO, |a, &b| a + b);
    f.iter_mut().zip(&warm).for_each(|(a, b)| *a += *b);
    (f, applied)
}

/// Solve the problem: displacements to a relative residual of `tol`.
pub fn solve(p: &Problem, tol: f64) -> Result<Solution, String> {
    let mesh = p.mesh;
    let nn = mesh.nodes.len();
    let (f, applied) = all_loads(p);
    let (hold, loose) = held_or_balanced(p, &f)?;
    let k = stiffness(mesh, &p.material)?;
    let d = p.material.d();
    let mut fitted = k.clone();
    hold.fit(&mut fitted);
    let mut left = f.clone();
    hold.mask(&mut left);
    let (mut x, iterations, res) = pcg(&fitted, &left, &hold.fixed(), &mesh.nodes, tol)?;
    hold.mask(&mut x);
    // reactions: what K u is short of the loads where the part is held
    let mut ku = vec![Vec3::ZERO; nn];
    k.mul(&x, &mut ku);
    let holds: Vec<Vec3> = (0..nn)
        .map(|i| {
            if hold.holds(i) {
                ku[i] - f[i]
            } else {
                Vec3::ZERO
            }
        })
        .collect();
    settle(&mesh.nodes, &loose, &mut x);
    Ok(Solution {
        floats: loose.len(),
        iterations,
        residual: res,
        applied,
        reaction: holds.iter().fold(Vec3::ZERO, |a, v| a + *v),
        holds,
        ..Solution::of(mesh, d, &p.bulk, x)
    })
}

impl Solution {
    /// What the displacements `x` of a mesh make of its stress (elasticity `d`).
    pub(crate) fn of(mesh: &Tet10Mesh, d: [[f64; 6]; 6], bulk: &Bulk, x: Vec<Vec3>) -> Solution {
        let stress = nodal_stress(mesh, &x, &|_| d, bulk);
        let von: Vec<f64> = stress.iter().map(von_mises).collect();
        Solution {
            max_displacement: x.iter().map(|v| v.length()).fold(0.0, f64::max),
            max_von_mises: von.iter().copied().fold(0.0, f64::max),
            displacement: x,
            stress,
            von_mises: von,
            ..Solution::default()
        }
    }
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
    pcg_with(k, f, fixed, nodes, tol, start, None)
}

/// [`pcg_from`] with a preconditioner made before, for a matrix near this one.
pub(crate) fn pcg_with(
    k: &Bsr,
    f: &[Vec3],
    fixed: &[bool],
    nodes: &[Vec3],
    tol: f64,
    start: Option<&[Vec3]>,
    made: Option<&crate::precond::Levels>,
) -> Result<(Vec<Vec3>, usize, f64), String> {
    let most = 20_000.max(10 * (nodes.len() as f64).sqrt() as usize);
    let until = Until {
        tol,
        less: 0.0,
        most,
    };
    let (x, steps, res) = pcg_until(k, f, fixed, nodes, until, start, made)?;
    if res > tol * 100.0 {
        return Err(format!("the solver did not converge (residual {res:.1e})"));
    }
    Ok((x, steps, res))
}

/// When a solution is taken as it is: at a residual `tol` times the load, at one `less` times
/// the first, or after `most` steps.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Until {
    pub tol: f64,
    pub less: f64,
    pub most: usize,
}

/// [`pcg_with`] that gives what it has when it is told to end.
pub(crate) fn pcg_until(
    k: &Bsr,
    f: &[Vec3],
    fixed: &[bool],
    nodes: &[Vec3],
    until: Until,
    start: Option<&[Vec3]>,
    made: Option<&crate::precond::Levels>,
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
    let own = if made.is_some() || std::env::var_os("NURBIX_FEA_JACOBI").is_some() {
        None
    } else {
        crate::precond::Levels::new(k, None, nodes, &free)
    };
    let two = made.or(own.as_ref());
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
    let first = dot(&r, &r).sqrt() / bnorm;
    if first < until.tol {
        return Ok((x, 0, first));
    }
    let tol = until.tol.max(until.less * first);
    let mut z: Vec<Vec3> = vec![Vec3::ZERO; nn];
    precondition(&r, &mut z);
    let mut dir = z.clone();
    let mut rz = dot(&r, &z);
    let mut q = vec![Vec3::ZERO; nn];
    let mut iterations = 0;
    let mut res = 1.0;
    for it in 0..until.most {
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
    Ok((x, iterations, res))
}

/// The stress at every node from displacements `x`: at the Gauss points, brought to the nodes.
pub(crate) fn nodal_stress(
    mesh: &Tet10Mesh,
    x: &[Vec3],
    d: &(dyn Fn(usize) -> [[f64; 6]; 6] + Sync),
    bulk: &Bulk,
) -> Vec<[f64; 6]> {
    let at_gauss: Vec<[[f64; 6]; 4]> = (mesh.elems.par_iter().enumerate())
        .map(|(ei, e)| {
            let d = d(ei);
            let xe = e.map(|i| mesh.nodes[i as usize]);
            let ue = e.map(|i| x[i as usize]);
            let mut out = [[0.0; 6]; 4];
            for (g, (l, _)) in gauss4().iter().enumerate() {
                if let Some((dn, _)) = space_derivs(&xe, *l) {
                    let mut eps = strain(&dn, &ue);
                    let grown = bulk.grown(e, *l);
                    (0..3).for_each(|k| eps[k] -= grown);
                    for i in 0..6 {
                        out[g][i] = (0..6).map(|m| d[i][m] * eps[m]).sum::<f64>();
                    }
                }
            }
            out
        })
        .collect();
    to_nodes(mesh, &at_gauss)
}

/// Values at the four Gauss points of every element brought to the nodes: extrapolated
/// linearly to the corners of each element (mid-side nodes take the mean of their two
/// corners), then averaged over the elements at every node.
pub(crate) fn to_nodes<const N: usize>(
    mesh: &Tet10Mesh,
    at_gauss: &[[[f64; N]; 4]],
) -> Vec<[f64; N]> {
    let (ga, gb) = (0.585_410_196_624_968_5, 0.138_196_601_125_010_5);
    let mut acc = vec![([0.0; N], 0u32); mesh.nodes.len()];
    for (e, at) in mesh.elems.iter().zip(at_gauss) {
        let mut out = [[0.0; N]; 10];
        for i in 0..N {
            let total: f64 = (0..4).map(|g| at[g][i]).sum();
            for c in 0..4 {
                out[c][i] = (at[c][i] - gb * total) / (ga - gb);
            }
            for (m, [a, b]) in EDGES.iter().enumerate() {
                out[4 + m][i] = 0.5 * (out[*a][i] + out[*b][i]);
            }
        }
        for (k, &i) in e.iter().enumerate() {
            let a = &mut acc[i as usize];
            (0..N).for_each(|c| a.0[c] += out[k][c]);
            a.1 += 1;
        }
    }
    acc.iter()
        .map(|(s, n)| s.map(|v| v / (*n).max(1) as f64))
        .collect()
}
