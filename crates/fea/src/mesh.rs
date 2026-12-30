//! Tetrahedral meshes: boundary faces, quality, conformity, and quadratic (10-node) elements.

use crate::stuff::TetMesh;
use nurbix_nurbs::Vec3;
use std::collections::HashMap;

/// Faces of a positively oriented tetrahedron `[0, 1, 2, 3]` opposite each corner, ordered so
/// that their normals point out of it.
pub const OUT_FACES: [[usize; 3]; 4] = [[1, 2, 3], [0, 3, 2], [0, 1, 3], [0, 2, 1]];

/// The faces of the 10-node tetrahedron as Abaqus / CalculiX number them (S1..S4): corner
/// nodes, outward.
pub const ABAQUS_FACES: [[usize; 3]; 4] = [[0, 2, 1], [0, 1, 3], [1, 2, 3], [0, 3, 2]];

/// Edges of a tetrahedron in the order of the 10-node element's mid-side nodes 5..10.
pub const EDGES: [[usize; 2]; 6] = [[0, 1], [1, 2], [2, 0], [0, 3], [1, 3], [2, 3]];

pub fn tet_volume(a: Vec3, b: Vec3, c: Vec3, d: Vec3) -> f64 {
    (b - a).cross(c - a).dot(d - a) / 6.0
}

/// A face of the mesh's boundary: element, Abaqus face number (0..4) and corner nodes facing
/// out.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BoundaryFace {
    pub elem: u32,
    pub face: u8,
    pub nodes: [u32; 3],
}

impl TetMesh {
    pub fn volume(&self) -> f64 {
        self.tets
            .iter()
            .map(|t| {
                let [a, b, c, d] = t.map(|i| self.nodes[i as usize]);
                tet_volume(a, b, c, d)
            })
            .sum()
    }

    /// Faces used by one element only, facing out of the mesh.
    pub fn boundary(&self) -> Vec<BoundaryFace> {
        let mut count: HashMap<[u32; 3], u32> = HashMap::new();
        for t in &self.tets {
            for f in ABAQUS_FACES {
                let mut k = f.map(|i| t[i]);
                k.sort_unstable();
                *count.entry(k).or_default() += 1;
            }
        }
        let mut out = Vec::new();
        for (e, t) in self.tets.iter().enumerate() {
            for (fi, f) in ABAQUS_FACES.iter().enumerate() {
                let nodes = f.map(|i| t[i]);
                let mut k = nodes;
                k.sort_unstable();
                if count[&k] == 1 {
                    out.push(BoundaryFace {
                        elem: e as u32,
                        face: fi as u8,
                        nodes,
                    });
                }
            }
        }
        out
    }

    /// The smallest and largest dihedral angles of the elements (degrees).
    pub fn dihedral_range(&self) -> (f64, f64) {
        let mut range = (180.0f64, 0.0f64);
        for t in &self.tets {
            let p = t.map(|i| self.nodes[i as usize]);
            for [i, j] in EDGES {
                // the two faces along edge ij: through the other two corners
                let others: Vec<usize> = (0..4).filter(|&k| k != i && k != j).collect();
                let e = p[j] - p[i];
                let n1 = e.cross(p[others[0]] - p[i]);
                let n2 = e.cross(p[others[1]] - p[i]);
                let (l1, l2) = (n1.length(), n2.length());
                if l1 <= 0.0 || l2 <= 0.0 {
                    range.0 = 0.0;
                    continue;
                }
                let ang = (n1.dot(n2) / (l1 * l2))
                    .clamp(-1.0, 1.0)
                    .acos()
                    .to_degrees();
                range = (range.0.min(ang), range.1.max(ang));
            }
        }
        range
    }

    /// Whether every inner face is shared by exactly two elements and the boundary closes up
    /// (each boundary edge shared by two boundary faces, once each way).
    pub fn conforming(&self) -> bool {
        let mut count: HashMap<[u32; 3], u32> = HashMap::new();
        for t in &self.tets {
            for f in ABAQUS_FACES {
                let mut k = f.map(|i| t[i]);
                k.sort_unstable();
                *count.entry(k).or_default() += 1;
            }
        }
        if count.values().any(|&c| c > 2) {
            return false;
        }
        let mut edges: HashMap<(u32, u32), i32> = HashMap::new();
        for b in self.boundary() {
            for k in 0..3 {
                let (u, v) = (b.nodes[k], b.nodes[(k + 1) % 3]);
                *edges.entry((u.min(v), u.max(v))).or_default() += if u < v { 1 } else { -1 };
            }
        }
        edges.values().all(|&c| c == 0)
    }
}

/// Quadratic tetrahedra (CalculiX / Abaqus C3D10 node order: corners, then the mid-side nodes
/// of edges 1-2, 2-3, 3-1, 1-4, 2-4, 3-4).
#[derive(Clone, Debug, Default)]
pub struct Tet10Mesh {
    pub nodes: Vec<Vec3>,
    pub elems: Vec<[u32; 10]>,
    /// How many of the nodes are corner nodes (they come first).
    pub corners: usize,
}

/// Derivatives of the ten shape functions with respect to the natural coordinates at the
/// barycentric point `l` (`l[0] = 1 - ξ - η - ζ`, `l[1..] = ξ, η, ζ`).
pub fn shape_derivs(l: [f64; 4]) -> [[f64; 3]; 10] {
    // dN/dL for each node, then dL/d(ξ, η, ζ): L1 → (-1, -1, -1), L2 → x, L3 → y, L4 → z
    let mut dn_dl = [[0.0f64; 4]; 10];
    for i in 0..4 {
        dn_dl[i][i] = 4.0 * l[i] - 1.0;
    }
    for (m, [a, b]) in EDGES.iter().enumerate() {
        dn_dl[4 + m][*a] = 4.0 * l[*b];
        dn_dl[4 + m][*b] = 4.0 * l[*a];
    }
    let mut out = [[0.0f64; 3]; 10];
    for (n, d) in dn_dl.iter().enumerate() {
        for k in 0..3 {
            out[n][k] = -d[0] + d[k + 1];
        }
    }
    out
}

/// Jacobian determinant of a 10-node element at the barycentric point `l`.
pub fn jacobian_det(x: &[Vec3; 10], l: [f64; 4]) -> f64 {
    let d = shape_derivs(l);
    let mut j = [Vec3::ZERO; 3];
    for n in 0..10 {
        for k in 0..3 {
            j[k] += x[n] * d[n][k];
        }
    }
    j[0].cross(j[1]).dot(j[2])
}

impl Tet10Mesh {
    /// Mid-side nodes added to `mesh`; those on the boundary are moved onto the surface by
    /// `project` (curved boundary faces) unless that would fold an element.
    pub fn from_linear(mesh: &TetMesh, project: &dyn Fn(Vec3) -> Vec3) -> Tet10Mesh {
        let at = |n: u32| mesh.nodes[n as usize];
        Tet10Mesh::bent(mesh, &|a, b, outside| {
            outside.then(|| project((at(a) + at(b)) * 0.5))
        })
    }

    /// [`Tet10Mesh::from_linear`], the middle of a side given by its two ends and whether it is
    /// on the outside.
    pub fn bent(mesh: &TetMesh, middle: &dyn Fn(u32, u32, bool) -> Option<Vec3>) -> Tet10Mesh {
        let mut nodes = mesh.nodes.clone();
        let corners = nodes.len();
        let boundary: std::collections::HashSet<(u32, u32)> = mesh
            .boundary()
            .iter()
            .flat_map(|b| {
                (0..3).map(move |k| {
                    let (u, v) = (b.nodes[k], b.nodes[(k + 1) % 3]);
                    (u.min(v), u.max(v))
                })
            })
            .collect();
        let mut mid: HashMap<(u32, u32), u32> = HashMap::new();
        let mut moved: Vec<(u32, (u32, u32))> = Vec::new();
        let mut elems = Vec::with_capacity(mesh.tets.len());
        for t in &mesh.tets {
            let mut e = [0u32; 10];
            e[..4].copy_from_slice(t);
            for (m, [a, b]) in EDGES.iter().enumerate() {
                let (u, v) = (t[*a], t[*b]);
                let key = (u.min(v), u.max(v));
                e[4 + m] = *mid.entry(key).or_insert_with(|| {
                    nodes.push((nodes[u as usize] + nodes[v as usize]) * 0.5);
                    let id = (nodes.len() - 1) as u32;
                    moved.push((id, key));
                    id
                });
            }
            elems.push(e);
        }
        let straight = nodes.clone();
        for &(id, (a, b)) in &moved {
            if let Some(p) = middle(a, b, boundary.contains(&(a, b))) {
                nodes[id as usize] = p;
            }
        }
        let mut out = Tet10Mesh {
            nodes,
            elems,
            corners,
        };
        // an element folded by its curved sides keeps them straight
        let mut probes = vec![[0.25; 4]];
        for k in 0..4 {
            for v in [1.0, 0.585_410_196_624_968_5] {
                let mut l = [(1.0 - v) / 3.0; 4];
                l[k] = v;
                probes.push(l);
            }
        }
        let mut look: Vec<usize> = (0..out.elems.len()).collect();
        while !look.is_empty() {
            let mut fix: std::collections::HashSet<u32> = Default::default();
            for e in look.iter().map(|k| &out.elems[*k]) {
                let x = e.map(|i| out.nodes[i as usize]);
                let v0 = tet_volume(x[0], x[1], x[2], x[3]) * 6.0;
                if probes.iter().any(|&l| jacobian_det(&x, l) < 0.2 * v0) {
                    let bent = |i: &u32| out.nodes[*i as usize] != straight[*i as usize];
                    fix.extend(e[4..].iter().copied().filter(bent));
                }
            }
            for i in &fix {
                out.nodes[*i as usize] = straight[*i as usize];
            }
            let near = |k: &usize| out.elems[*k][4..].iter().any(|i| fix.contains(i));
            look = (0..out.elems.len()).filter(near).collect();
        }
        out
    }

    pub fn volume(&self) -> f64 {
        let gauss = gauss4();
        self.elems
            .iter()
            .map(|e| {
                let x = e.map(|i| self.nodes[i as usize]);
                gauss
                    .iter()
                    .map(|(l, w)| jacobian_det(&x, *l) * w)
                    .sum::<f64>()
            })
            .sum()
    }
}

/// The 4-point rule on the tetrahedron (exact for quadratics): barycentric points and weights
/// (summing to the reference volume 1/6).
pub fn gauss4() -> [([f64; 4], f64); 4] {
    let (a, b) = (0.585_410_196_624_968_5, 0.138_196_601_125_010_5);
    let w = 1.0 / 24.0;
    [
        ([a, b, b, b], w),
        ([b, a, b, b], w),
        ([b, b, a, b], w),
        ([b, b, b, a], w),
    ]
}

/// Smallest dihedral angle of a tetrahedron (degrees); 0 for a flat or inverted one.
pub fn min_dihedral(p: [Vec3; 4]) -> f64 {
    if tet_volume(p[0], p[1], p[2], p[3]) <= 0.0 {
        return 0.0;
    }
    let mut least = 180.0f64;
    for [i, j] in EDGES {
        let others: Vec<usize> = (0..4).filter(|&k| k != i && k != j).collect();
        let e = p[j] - p[i];
        let n1 = e.cross(p[others[0]] - p[i]);
        let n2 = e.cross(p[others[1]] - p[i]);
        let (l1, l2) = (n1.length(), n2.length());
        if l1 <= 0.0 || l2 <= 0.0 {
            return 0.0;
        }
        least = least.min(
            (n1.dot(n2) / (l1 * l2))
                .clamp(-1.0, 1.0)
                .acos()
                .to_degrees(),
        );
    }
    least
}

fn closest_on_segment(p: Vec3, a: Vec3, b: Vec3) -> Vec3 {
    let d = b - a;
    let l2 = d.dot(d);
    if l2 <= 0.0 {
        return a;
    }
    a + d * ((p - a).dot(d) / l2).clamp(0.0, 1.0)
}

impl TetMesh {
    /// Sharp features put back: lattice meshes round off a solid's edges and corners at the
    /// scale of the elements. Boundary nodes are moved onto the corners and onto the sharp edges
    /// (polylines) nearest to them, keeping every element they touch well shaped (dihedral
    /// angles at least `min_angle` degrees) and the nodes on an edge apart. Returns how many
    /// nodes moved.
    pub fn snap_features(
        &mut self,
        corners: &[Vec3],
        edges: &[Vec<Vec3>],
        h: f64,
        min_angle: f64,
    ) -> usize {
        self.snap_features_with(corners, edges, h, min_angle, 0.35)
    }

    /// [`TetMesh::snap_features`] with the least spacing of nodes on an edge (times `h`).
    pub fn snap_features_with(
        &mut self,
        corners: &[Vec3],
        edges: &[Vec<Vec3>],
        h: f64,
        min_angle: f64,
        spacing: f64,
    ) -> usize {
        let boundary: std::collections::BTreeSet<u32> =
            self.boundary().iter().flat_map(|b| b.nodes).collect();
        let mut around: HashMap<u32, Vec<u32>> = HashMap::new();
        for (t, tet) in self.tets.iter().enumerate() {
            for &v in tet {
                if boundary.contains(&v) {
                    around.entry(v).or_default().push(t as u32);
                }
            }
        }
        let mut snapped: HashMap<u32, Vec3> = HashMap::new();
        let mut moved = 0;
        // a move is kept when the elements around stay well shaped
        let try_move = |mesh: &mut TetMesh, v: u32, to: Vec3| -> bool {
            let from = mesh.nodes[v as usize];
            mesh.nodes[v as usize] = to;
            let ok = around[&v].iter().all(|&t| {
                let p = mesh.tets[t as usize].map(|i| mesh.nodes[i as usize]);
                min_dihedral(p) >= min_angle
            });
            if !ok {
                mesh.nodes[v as usize] = from;
            }
            ok
        };
        // corners first: the nearest boundary node that can go there
        for &c in corners {
            let mut near: Vec<(f64, u32)> = boundary
                .iter()
                .filter(|v| !snapped.contains_key(v))
                .map(|&v| ((self.nodes[v as usize] - c).length(), v))
                .filter(|(d, _)| *d < 0.75 * h)
                .collect();
            near.sort_by(|a, b| a.0.total_cmp(&b.0));
            for (_, v) in near {
                if try_move(self, v, c) {
                    snapped.insert(v, c);
                    moved += 1;
                    break;
                }
            }
        }
        // then the edges, nearest nodes first, keeping snapped nodes apart
        let segs: Vec<(Vec3, Vec3)> = edges
            .iter()
            .flat_map(|e| e.windows(2).map(|w| (w[0], w[1])))
            .collect();
        let mut cand: Vec<(f64, u32, Vec3)> = boundary
            .iter()
            .filter(|v| !snapped.contains_key(v))
            .filter_map(|&v| {
                let p = self.nodes[v as usize];
                segs.iter()
                    .map(|&(a, b)| closest_on_segment(p, a, b))
                    .map(|q| ((q - p).length(), q))
                    .min_by(|a, b| a.0.total_cmp(&b.0))
                    .filter(|(d, _)| *d < 0.5 * h && *d > 0.0)
                    .map(|(d, q)| (d, v, q))
            })
            .collect();
        cand.sort_by(|a, b| a.0.total_cmp(&b.0));
        for (_, v, q) in cand {
            if snapped.values().any(|s| (*s - q).length() < spacing * h) {
                continue;
            }
            if try_move(self, v, q) {
                snapped.insert(v, q);
                moved += 1;
            }
        }
        moved
    }
}
