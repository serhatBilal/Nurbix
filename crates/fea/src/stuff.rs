//! Tetrahedral meshing of a closed triangle surface by isosurface stuffing (Labelle &
//! Shewchuk, "Isosurface Stuffing: Fast Tetrahedral Meshes with Good Dihedral Angles", 2007).
//!
//! A body-centred cubic lattice (cube corners and cube centres) is laid over the solid; its
//! tetrahedra (two adjacent cube centres and an edge of the face between them) are all alike
//! and well shaped. Lattice vertices are classified inside or outside by casting rays along
//! the lattice lines; lattice edges that leave the solid are cut where they cross the surface.
//! A vertex lying very near a cut point is moved ("warped") onto it, so that no tetrahedron is
//! cut into a sliver; then every lattice tetrahedron is cut by a fixed stencil, keeping the
//! part inside the solid. Prisms and pyramids are split along the diagonal from the
//! quadrilateral's smallest vertex, so that neighbouring cells agree (Dompierre et al., 1999).

use crate::bvh::Bvh;
use nurbix_mesh::TriMesh;
use nurbix_nurbs::Vec3;
use rayon::prelude::*;
use std::collections::HashMap;

/// Linear tetrahedra, positively oriented.
#[derive(Clone, Debug, Default)]
pub struct TetMesh {
    pub nodes: Vec<Vec3>,
    pub tets: Vec<[u32; 4]>,
}

/// Warping thresholds of the paper (fractions of an edge's length from its end) for the long
/// (axis-parallel) and short (diagonal) lattice edges.
const ALPHA_LONG: f64 = 0.24999;
const ALPHA_SHORT: f64 = 0.41189;

#[derive(Debug, Clone, PartialEq)]
pub enum StuffError {
    EmptySurface,
    TooFine,
}

impl std::fmt::Display for StuffError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            StuffError::EmptySurface => write!(f, "no surface to mesh"),
            StuffError::TooFine => write!(f, "the element size is too small for the part"),
        }
    }
}

struct Lattice {
    o: Vec3,
    h: f64,
    /// Cubes along each axis.
    n: [usize; 3],
}

impl Lattice {
    fn nb(&self) -> usize {
        (self.n[0] + 1) * (self.n[1] + 1) * (self.n[2] + 1)
    }

    fn nr(&self) -> usize {
        self.n[0] * self.n[1] * self.n[2]
    }

    fn black(&self, i: usize, j: usize, k: usize) -> u32 {
        (i + (self.n[0] + 1) * (j + (self.n[1] + 1) * k)) as u32
    }

    fn red(&self, i: usize, j: usize, k: usize) -> u32 {
        (self.nb() + i + self.n[0] * (j + self.n[1] * k)) as u32
    }

    fn pos(&self, id: u32) -> Vec3 {
        let id = id as usize;
        let nb = self.nb();
        if id < nb {
            let (a, b) = (self.n[0] + 1, self.n[1] + 1);
            let (i, j, k) = (id % a, (id / a) % b, id / (a * b));
            self.o + Vec3::new(i as f64, j as f64, k as f64) * self.h
        } else {
            let r = id - nb;
            let (a, b) = (self.n[0], self.n[1]);
            let (i, j, k) = (r % a, (r / a) % b, r / (a * b));
            self.o + Vec3::new(i as f64 + 0.5, j as f64 + 0.5, k as f64 + 0.5) * self.h
        }
    }
}

/// Triangles binned by their extent across `y` and `z`, for rays along `x`.
struct RayGrid {
    lo: [f64; 2],
    cell: f64,
    n: [usize; 2],
    bins: Vec<Vec<u32>>,
}

impl RayGrid {
    fn new(tris: &[[Vec3; 3]], lo: [f64; 2], hi: [f64; 2], cell: f64) -> RayGrid {
        let n = [
            (((hi[0] - lo[0]) / cell).ceil() as usize).max(1),
            (((hi[1] - lo[1]) / cell).ceil() as usize).max(1),
        ];
        let mut bins = vec![Vec::new(); n[0] * n[1]];
        let idx =
            |v: f64, o: f64, m: usize| (((v - o) / cell).floor().max(0.0) as usize).min(m - 1);
        for (t, tri) in tris.iter().enumerate() {
            let (ylo, yhi) = (
                tri.iter().map(|p| p.y).fold(f64::MAX, f64::min),
                tri.iter().map(|p| p.y).fold(f64::MIN, f64::max),
            );
            let (zlo, zhi) = (
                tri.iter().map(|p| p.z).fold(f64::MAX, f64::min),
                tri.iter().map(|p| p.z).fold(f64::MIN, f64::max),
            );
            if yhi < lo[0] || zhi < lo[1] || ylo > hi[0] || zlo > hi[1] {
                continue;
            }
            for a in idx(ylo, lo[0], n[0])..=idx(yhi, lo[0], n[0]) {
                for b in idx(zlo, lo[1], n[1])..=idx(zhi, lo[1], n[1]) {
                    bins[b * n[0] + a].push(t as u32);
                }
            }
        }
        RayGrid { lo, cell, n, bins }
    }

    /// The `x` where the line along `x` through `(y, z)` crosses the triangles, sorted; `None`
    /// when it grazes an edge or a corner (the caller moves the line a little).
    fn crossings(&self, tris: &[[Vec3; 3]], y: f64, z: f64) -> Option<Vec<f64>> {
        let a = ((y - self.lo[0]) / self.cell).floor();
        let b = ((z - self.lo[1]) / self.cell).floor();
        let mut xs = Vec::new();
        if a < 0.0 || b < 0.0 || a >= self.n[0] as f64 || b >= self.n[1] as f64 {
            return Some(xs);
        }
        for &t in &self.bins[b as usize * self.n[0] + a as usize] {
            let [p0, p1, p2] = tris[t as usize];
            let cross = |u: Vec3, v: Vec3| (v.y - u.y) * (z - u.z) - (v.z - u.z) * (y - u.y);
            let (e0, e1, e2) = (cross(p0, p1), cross(p1, p2), cross(p2, p0));
            let inside = (e0 > 0.0 && e1 > 0.0 && e2 > 0.0) || (e0 < 0.0 && e1 < 0.0 && e2 < 0.0);
            if !inside {
                // on an edge of the triangle, within its span: ambiguous
                let zero = [e0, e1, e2].iter().filter(|e| **e == 0.0).count();
                let pos = [e0, e1, e2].iter().filter(|e| **e > 0.0).count();
                let neg = [e0, e1, e2].iter().filter(|e| **e < 0.0).count();
                if zero > 0 && (pos == 0 || neg == 0) {
                    return None;
                }
                continue;
            }
            let area = e0 + e1 + e2;
            if area == 0.0 {
                continue;
            }
            xs.push((p0.x * e1 + p1.x * e2 + p2.x * e0) / area);
        }
        xs.sort_by(f64::total_cmp);
        Some(xs)
    }

    /// Crossings along the line, moved slightly off edges and corners when it grazes one.
    fn crossings_robust(&self, tris: &[[Vec3; 3]], y: f64, z: f64) -> Vec<f64> {
        for attempt in 0..8 {
            let e = attempt as f64 * 1e-9 * self.cell;
            if let Some(xs) = self.crossings(tris, y + e, z + 1.37 * e) {
                return xs;
            }
        }
        Vec::new()
    }
}

/// Whether `x` lies inside: an odd number of crossings before it.
fn inside_at(xs: &[f64], x: f64) -> bool {
    xs.partition_point(|&c| c < x) % 2 == 1
}

/// Dompierre et al.: the vertex order that brings the smallest vertex of a prism to the
/// front of its bottom triangle, keeping the prism's structure.
const PRISM_ROT: [[usize; 6]; 6] = [
    [0, 1, 2, 3, 4, 5],
    [1, 2, 0, 4, 5, 3],
    [2, 0, 1, 5, 3, 4],
    [3, 5, 4, 0, 2, 1],
    [4, 3, 5, 1, 0, 2],
    [5, 4, 3, 2, 1, 0],
];

/// A prism (bottom `v[0..3]`, top `v[3..6]`, `v[i + 3]` above `v[i]`) as three tetrahedra whose
/// quadrilateral faces are split from their smallest vertex.
fn split_prism(v: [u32; 6], out: &mut Vec<[u32; 4]>) {
    let m = (0..6).min_by_key(|&i| v[i]).unwrap_or(0);
    let r = PRISM_ROT[m].map(|i| v[i]);
    if r[1].min(r[5]) < r[2].min(r[4]) {
        out.push([r[0], r[1], r[2], r[5]]);
        out.push([r[0], r[1], r[5], r[4]]);
        out.push([r[0], r[4], r[5], r[3]]);
    } else {
        out.push([r[0], r[1], r[2], r[4]]);
        out.push([r[0], r[4], r[2], r[5]]);
        out.push([r[0], r[4], r[5], r[3]]);
    }
}

/// A pyramid (quadrilateral `q` in order around, apex `a`) as two tetrahedra, split along the
/// diagonal from the quadrilateral's smallest vertex.
fn split_pyramid(q: [u32; 4], a: u32, out: &mut Vec<[u32; 4]>) {
    let m = (0..4).min_by_key(|&i| q[i]).unwrap_or(0);
    let r = [q[m], q[(m + 1) % 4], q[(m + 2) % 4], q[(m + 3) % 4]];
    out.push([r[0], r[1], r[2], a]);
    out.push([r[0], r[2], r[3], a]);
}

/// Mesh the solid bounded by `surface` (closed, consistently oriented) with lattice spacing
/// `h` (the long lattice edge; tetrahedra come out with edges between `0.87 h` and `h`, smaller
/// near the surface).
pub fn stuff(surface: &TriMesh, h: f64) -> Result<TetMesh, StuffError> {
    let (lo, hi) = surface.bounds().ok_or(StuffError::EmptySurface)?;
    if h <= 0.0 || !h.is_finite() {
        return Err(StuffError::TooFine);
    }
    let ext = hi - lo;
    // an offset that keeps lattice lines off the axis-aligned planes of typical parts
    let shift = Vec3::new(0.137_438_9, 0.271_856_4, 0.389_241_7) * h;
    let o = lo - Vec3::new(h, h, h) - shift;
    let n = [ext.x, ext.y, ext.z].map(|e| ((e / h).ceil() as usize) + 3);
    if (n[0] as u64) * (n[1] as u64) * (n[2] as u64) > 30_000_000 {
        return Err(StuffError::TooFine);
    }
    let lat = Lattice { o, h, n };
    let tris: Vec<[Vec3; 3]> = (0..surface.triangles.len())
        .map(|t| surface.triangle_vertices(t))
        .filter(|[a, b, c]| (*b - *a).cross(*c - *a).length() > 0.0)
        .collect();
    if tris.is_empty() {
        return Err(StuffError::EmptySurface);
    }
    let grid = RayGrid::new(
        &tris,
        [o.y, o.z],
        [o.y + (n[1] + 1) as f64 * h, o.z + (n[2] + 1) as f64 * h],
        h,
    );

    // inside (-1) or outside (+1), by rays along the lattice lines
    let nb = lat.nb();
    let mut sign = vec![1i8; nb + lat.nr()];
    {
        let black: Vec<(usize, usize, Vec<f64>)> = (0..=n[2])
            .into_par_iter()
            .flat_map_iter(|k| (0..=n[1]).map(move |j| (j, k)))
            .map(|(j, k)| {
                let (y, z) = (o.y + j as f64 * h, o.z + k as f64 * h);
                (j, k, grid.crossings_robust(&tris, y, z))
            })
            .collect();
        for (j, k, xs) in black {
            for i in 0..=n[0] {
                if inside_at(&xs, o.x + i as f64 * h) {
                    sign[lat.black(i, j, k) as usize] = -1;
                }
            }
        }
        let red: Vec<(usize, usize, Vec<f64>)> = (0..n[2])
            .into_par_iter()
            .flat_map_iter(|k| (0..n[1]).map(move |j| (j, k)))
            .map(|(j, k)| {
                let (y, z) = (o.y + (j as f64 + 0.5) * h, o.z + (k as f64 + 0.5) * h);
                (j, k, grid.crossings_robust(&tris, y, z))
            })
            .collect();
        for (j, k, xs) in red {
            for i in 0..n[0] {
                if inside_at(&xs, o.x + (i as f64 + 0.5) * h) {
                    sign[lat.red(i, j, k) as usize] = -1;
                }
            }
        }
    }

    // lattice edges crossing the surface: (a, b, long?)
    let mut cut_edges: Vec<(u32, u32, bool)> = Vec::new();
    {
        let mut add = |a: u32, b: u32, long: bool| {
            if sign[a as usize] != sign[b as usize] {
                cut_edges.push((a.min(b), a.max(b), long));
            }
        };
        for k in 0..=n[2] {
            for j in 0..=n[1] {
                for i in 0..=n[0] {
                    let v = lat.black(i, j, k);
                    if i < n[0] {
                        add(v, lat.black(i + 1, j, k), true);
                    }
                    if j < n[1] {
                        add(v, lat.black(i, j + 1, k), true);
                    }
                    if k < n[2] {
                        add(v, lat.black(i, j, k + 1), true);
                    }
                }
            }
        }
        for k in 0..n[2] {
            for j in 0..n[1] {
                for i in 0..n[0] {
                    let c = lat.red(i, j, k);
                    if i + 1 < n[0] {
                        add(c, lat.red(i + 1, j, k), true);
                    }
                    if j + 1 < n[1] {
                        add(c, lat.red(i, j + 1, k), true);
                    }
                    if k + 1 < n[2] {
                        add(c, lat.red(i, j, k + 1), true);
                    }
                    for d in 0..8 {
                        add(
                            c,
                            lat.black(i + (d & 1), j + ((d >> 1) & 1), k + ((d >> 2) & 1)),
                            false,
                        );
                    }
                }
            }
        }
    }
    // where each crosses the surface: the crossing nearest the middle (exactly one for a
    // simple crossing)
    let bvh = Bvh::new(tris.clone());
    let cut_at: Vec<f64> = cut_edges
        .par_iter()
        .map(|&(a, b, _)| {
            let (pa, pb) = (lat.pos(a), lat.pos(b));
            bvh.crossings(pa, pb)
                .into_iter()
                .min_by(|x, y| (x - 0.5).abs().total_cmp(&(y - 0.5).abs()))
                .unwrap_or(0.5)
        })
        .collect();
    let cut_pos: Vec<Vec3> = cut_edges
        .iter()
        .zip(&cut_at)
        .map(|(&(a, b, _), &t)| lat.pos(a) + (lat.pos(b) - lat.pos(a)) * t)
        .collect();

    // warping: a vertex nearer to a cut point than the threshold moves onto the nearest such
    // point and lies on the surface; the cut points of its edges are no longer needed
    let mut violators: HashMap<u32, Vec<(f64, usize)>> = HashMap::new();
    let mut cuts_at: HashMap<u32, Vec<usize>> = HashMap::new();
    for (ci, (&(a, b, long), &t)) in cut_edges.iter().zip(&cut_at).enumerate() {
        let alpha = if long { ALPHA_LONG } else { ALPHA_SHORT };
        if t < alpha {
            violators.entry(a).or_default().push((t, ci));
        }
        if 1.0 - t < alpha {
            violators.entry(b).or_default().push((1.0 - t, ci));
        }
        cuts_at.entry(a).or_default().push(ci);
        cuts_at.entry(b).or_default().push(ci);
    }
    let mut alive = vec![true; cut_edges.len()];
    let mut warped: HashMap<u32, Vec3> = HashMap::new();
    let mut order: Vec<u32> = violators.keys().copied().collect();
    order.sort_unstable();
    for v in order {
        let best = violators[&v]
            .iter()
            .filter(|(_, ci)| alive[*ci])
            .min_by(|x, y| x.0.total_cmp(&y.0))
            .map(|&(_, ci)| ci);
        let Some(ci) = best else { continue };
        warped.insert(v, cut_pos[ci]);
        sign[v as usize] = 0;
        for &cj in &cuts_at[&v] {
            alive[cj] = false;
        }
    }
    let cut_index: HashMap<(u32, u32), usize> = cut_edges
        .iter()
        .enumerate()
        .filter(|(ci, _)| alive[*ci])
        .map(|(ci, &(a, b, _))| ((a, b), ci))
        .collect();
    let first_cut = (nb + lat.nr()) as u32;
    let cut_id = |a: u32, b: u32| -> u32 { first_cut + cut_index[&(a.min(b), a.max(b))] as u32 };
    let position = |id: u32| -> Vec3 {
        if id >= first_cut {
            cut_pos[(id - first_cut) as usize]
        } else {
            warped.get(&id).copied().unwrap_or_else(|| lat.pos(id))
        }
    };
    let inside_point = |p: Vec3| -> bool {
        let xs = grid.crossings_robust(&tris, p.y, p.z);
        inside_at(&xs, p.x)
    };

    // the lattice tetrahedra, cut by the stencils
    let slabs: Vec<Vec<[u32; 4]>> = (0..n[2])
        .into_par_iter()
        .map(|k| {
            let mut out = Vec::new();
            for j in 0..n[1] {
                for i in 0..n[0] {
                    let c1 = lat.red(i, j, k);
                    for axis in 0..3 {
                        let (ni, nj, nk) = match axis {
                            0 => (i + 1, j, k),
                            1 => (i, j + 1, k),
                            _ => (i, j, k + 1),
                        };
                        if ni >= n[0] || nj >= n[1] || nk >= n[2] {
                            continue;
                        }
                        let c2 = lat.red(ni, nj, nk);
                        let f = match axis {
                            0 => [
                                lat.black(i + 1, j, k),
                                lat.black(i + 1, j + 1, k),
                                lat.black(i + 1, j + 1, k + 1),
                                lat.black(i + 1, j, k + 1),
                            ],
                            1 => [
                                lat.black(i, j + 1, k),
                                lat.black(i + 1, j + 1, k),
                                lat.black(i + 1, j + 1, k + 1),
                                lat.black(i, j + 1, k + 1),
                            ],
                            _ => [
                                lat.black(i, j, k + 1),
                                lat.black(i + 1, j, k + 1),
                                lat.black(i + 1, j + 1, k + 1),
                                lat.black(i, j + 1, k + 1),
                            ],
                        };
                        for m in 0..4 {
                            let t = [c1, c2, f[m], f[(m + 1) % 4]];
                            stencil(t, &sign, &cut_id, &position, &inside_point, &mut out);
                        }
                    }
                }
            }
            out
        })
        .collect();

    // keep the nodes used, oriented positively
    let mut remap: HashMap<u32, u32> = HashMap::new();
    let mut nodes: Vec<Vec3> = Vec::new();
    let mut tets: Vec<[u32; 4]> = Vec::new();
    for t in slabs.into_iter().flatten() {
        let mut ids = t.map(|v| {
            *remap.entry(v).or_insert_with(|| {
                nodes.push(position(v));
                (nodes.len() - 1) as u32
            })
        });
        let [a, b, c, d] = ids.map(|i| nodes[i as usize]);
        if (b - a).cross(c - a).dot(d - a) < 0.0 {
            ids.swap(2, 3);
        }
        tets.push(ids);
    }
    Ok(TetMesh { nodes, tets })
}

/// The part of lattice tetrahedron `t` inside the solid (signs: -1 inside, 0 on the surface,
/// +1 outside), as tetrahedra of lattice vertices and cut points.
fn stencil(
    t: [u32; 4],
    sign: &[i8],
    cut: &dyn Fn(u32, u32) -> u32,
    position: &dyn Fn(u32) -> Vec3,
    inside: &dyn Fn(Vec3) -> bool,
    out: &mut Vec<[u32; 4]>,
) {
    let s = t.map(|v| sign[v as usize]);
    let neg: Vec<u32> = (0..4).filter(|&i| s[i] < 0).map(|i| t[i]).collect();
    let zero: Vec<u32> = (0..4).filter(|&i| s[i] == 0).map(|i| t[i]).collect();
    let pos: Vec<u32> = (0..4).filter(|&i| s[i] > 0).map(|i| t[i]).collect();
    match (neg.len(), zero.len(), pos.len()) {
        (0, 4, 0) => {
            // all on the surface: inside when its middle is
            let c = t.iter().fold(Vec3::ZERO, |a, &v| a + position(v)) / 4.0;
            if inside(c) {
                out.push(t);
            }
        }
        (0, _, _) => {}
        (_, _, 0) => out.push(t),
        (1, 0, 3) => out.push([
            neg[0],
            cut(neg[0], pos[0]),
            cut(neg[0], pos[1]),
            cut(neg[0], pos[2]),
        ]),
        (1, 1, 2) => out.push([neg[0], zero[0], cut(neg[0], pos[0]), cut(neg[0], pos[1])]),
        (1, 2, 1) => out.push([neg[0], zero[0], zero[1], cut(neg[0], pos[0])]),
        (2, 0, 2) => {
            let (a, b, p, q) = (neg[0], neg[1], pos[0], pos[1]);
            split_prism([a, cut(a, p), cut(a, q), b, cut(b, p), cut(b, q)], out);
        }
        (2, 1, 1) => {
            let (a, b, z, p) = (neg[0], neg[1], zero[0], pos[0]);
            split_pyramid([a, b, cut(b, p), cut(a, p)], z, out);
        }
        (3, 0, 1) => {
            let p = pos[0];
            split_prism(
                [
                    neg[0],
                    neg[1],
                    neg[2],
                    cut(neg[0], p),
                    cut(neg[1], p),
                    cut(neg[2], p),
                ],
                out,
            );
        }
        _ => {}
    }
}
