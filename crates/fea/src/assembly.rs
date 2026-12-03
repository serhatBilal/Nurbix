//! Assemblies of bonded parts: each part meshed on its own, with its own material, and tied to
//! the others where they touch. Every node on a part's boundary that lies on another part's
//! boundary (within the tie distance) is held to the point it touches there: its displacement
//! equals the face's, through the face's quadratic shape functions. The ties are stiff
//! springs (a penalty a thousand times a node's own stiffness), so the meshes need not match.

use crate::bvh::Bvh;
use crate::mesh::{BoundaryFace, Tet10Mesh};
use crate::solve::{
    face_six, nodal_loads, nodal_von_mises, pcg, stiffness_of, tri6, Load, Material, Solution,
};
use nurbix_nurbs::Vec3;

/// One part of an assembly.
pub struct Body<'a> {
    pub mesh: &'a Tet10Mesh,
    pub material: Material,
    /// Its boundary faces (where it may touch the others).
    pub boundary: Vec<BoundaryFace>,
    /// Its nodes held in place.
    pub fixed: Vec<u32>,
    pub loads: Vec<(Vec<BoundaryFace>, Load)>,
}

#[derive(Clone, Debug, Default)]
pub struct AssemblySolution {
    /// Every part's displacements and von Mises stress (its own nodes).
    pub parts: Vec<Solution>,
    /// Nodes tied to another part.
    pub ties: usize,
    pub max_displacement: f64,
    pub max_von_mises: f64,
    pub iterations: usize,
    pub residual: f64,
}

/// A node of one part held to a point of another's face: the node, the face's six nodes and
/// their weights there (all as indices into the joined mesh).
struct Tie {
    node: u32,
    face: [u32; 6],
    weights: [f64; 6],
}

/// The parts' meshes joined (node indices offset), each part's node offset, and the part of
/// every element.
pub(crate) fn join(bodies: &[Body]) -> (Tet10Mesh, Vec<u32>, Vec<usize>) {
    let mut offset = Vec::with_capacity(bodies.len());
    let mut joined = Tet10Mesh {
        nodes: Vec::new(),
        elems: Vec::new(),
        corners: 0,
    };
    let mut material_of = Vec::new();
    for (k, b) in bodies.iter().enumerate() {
        let o = joined.nodes.len() as u32;
        offset.push(o);
        joined.nodes.extend_from_slice(&b.mesh.nodes);
        joined
            .elems
            .extend(b.mesh.elems.iter().map(|e| e.map(|i| i + o)));
        material_of.extend(std::iter::repeat_n(k, b.mesh.elems.len()));
    }
    (joined, offset, material_of)
}

/// Solve the bonded assembly: parts tied where their boundaries come within `tie` of each
/// other, displacements to a relative residual of `tol`.
pub fn solve_assembly(bodies: &[Body], tie: f64, tol: f64) -> Result<AssemblySolution, String> {
    if bodies.is_empty() {
        return Err("no parts".into());
    }
    if bodies.iter().all(|b| b.fixed.is_empty()) {
        return Err("nothing holds the assembly: fix at least one face".into());
    }
    let (joined, offset, material_of) = join(bodies);
    let nn = joined.nodes.len();
    // ties: the boundary nodes of each later part onto the faces of each earlier one
    let mut ties: Vec<Tie> = Vec::new();
    let mut size_sum = (0.0, 0usize);
    for (a, ba) in bodies.iter().enumerate() {
        let tris: Vec<[Vec3; 3]> = ba
            .boundary
            .iter()
            .map(|f| f.nodes.map(|n| ba.mesh.nodes[n as usize]))
            .collect();
        for t in &tris {
            size_sum.0 += (t[1] - t[0]).length() + (t[2] - t[1]).length() + (t[0] - t[2]).length();
            size_sum.1 += 3;
        }
        if tris.is_empty() {
            continue;
        }
        let bvh = Bvh::new(tris.clone());
        for (b, bb) in bodies.iter().enumerate().skip(a + 1) {
            let mut seen = std::collections::HashSet::new();
            for f in &bb.boundary {
                for n in face_six(bb.mesh, f) {
                    if !seen.insert(n) {
                        continue;
                    }
                    let p = bb.mesh.nodes[n as usize];
                    let Some((q, t)) = bvh.nearest(p) else {
                        continue;
                    };
                    if (q - p).length() > tie {
                        continue;
                    }
                    // the point's place on the face: barycentric on its corners
                    let [c0, c1, c2] = tris[t as usize];
                    let (v0, v1, v2) = (c1 - c0, c2 - c0, q - c0);
                    let (d00, d01, d11) = (v0.dot(v0), v0.dot(v1), v1.dot(v1));
                    let (d20, d21) = (v2.dot(v0), v2.dot(v1));
                    let den = d00 * d11 - d01 * d01;
                    if den.abs() < 1e-300 {
                        continue;
                    }
                    let xi = (d11 * d20 - d01 * d21) / den;
                    let eta = (d00 * d21 - d01 * d20) / den;
                    let (weights, _) = tri6(xi.clamp(0.0, 1.0), eta.clamp(0.0, 1.0));
                    let face = face_six(ba.mesh, &ba.boundary[t as usize]).map(|i| i + offset[a]);
                    ties.push(Tie {
                        node: n + offset[b],
                        face,
                        weights,
                    });
                }
            }
        }
    }
    // the stiffness, with the ties' node pairs in its pattern
    let extra: Vec<(u32, u32)> = ties
        .iter()
        .flat_map(|t| t.face.iter().map(move |&m| (t.node, m)))
        .collect();
    let ds: Vec<[[f64; 6]; 6]> = bodies.iter().map(|b| b.material.d()).collect();
    let mut k = stiffness_of(&joined, &|e| ds[material_of[e]], &extra)?;
    // penalty: a thousand times the stiffness of a node, E h
    let h = if size_sum.1 > 0 {
        size_sum.0 / size_sum.1 as f64
    } else {
        1.0
    };
    let e_max = bodies.iter().map(|b| b.material.young).fold(0.0, f64::max);
    let penalty = 1e3 * e_max * h;
    for t in &ties {
        let nodes: Vec<u32> = std::iter::once(t.node).chain(t.face).collect();
        let w: Vec<f64> = std::iter::once(1.0)
            .chain(t.weights.iter().map(|v| -v))
            .collect();
        for (i, &a) in nodes.iter().enumerate() {
            for (j, &b) in nodes.iter().enumerate() {
                let at = k.find(a, b);
                for c in 0..3 {
                    k.val[at][c][c] += penalty * w[i] * w[j];
                }
            }
        }
    }
    let mut fixed = vec![false; nn];
    let mut f = vec![Vec3::ZERO; nn];
    for (b, body) in bodies.iter().enumerate() {
        for &i in &body.fixed {
            fixed[(i + offset[b]) as usize] = true;
        }
        for (i, v) in nodal_loads(body.mesh, &body.loads).into_iter().enumerate() {
            f[i + offset[b] as usize] += v;
        }
    }
    let (x, iterations, residual) = pcg(&k, &f, &fixed, &joined.nodes, tol)?;
    let von = nodal_von_mises(&joined, &x, &|e| ds[material_of[e]]);
    let parts: Vec<Solution> = bodies
        .iter()
        .enumerate()
        .map(|(b, body)| {
            let o = offset[b] as usize;
            let n = body.mesh.nodes.len();
            let u = x[o..o + n].to_vec();
            let v = von[o..o + n].to_vec();
            Solution {
                max_displacement: u.iter().map(|w| w.length()).fold(0.0, f64::max),
                max_von_mises: v.iter().copied().fold(0.0, f64::max),
                displacement: u,
                von_mises: v,
                iterations,
                residual,
                ..Solution::default()
            }
        })
        .collect();
    Ok(AssemblySolution {
        max_displacement: parts.iter().map(|p| p.max_displacement).fold(0.0, f64::max),
        max_von_mises: parts.iter().map(|p| p.max_von_mises).fold(0.0, f64::max),
        ties: ties.len(),
        parts,
        iterations,
        residual,
    })
}
