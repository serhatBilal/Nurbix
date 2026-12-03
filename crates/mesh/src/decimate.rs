//! Mesh simplification by edge collapses ordered by quadric error (Garland–Heckbert).

use crate::TriMesh;
use nurbix_nurbs::Vec3;
use std::cmp::Reverse;
use std::collections::{BinaryHeap, HashMap};

/// The symmetric 4×4 matrix of a sum of squared plane distances, upper triangle.
#[derive(Clone, Copy, Default)]
struct Quadric([f64; 10]);

impl Quadric {
    fn plane(n: Vec3, d: f64, w: f64) -> Quadric {
        let (a, b, c) = (n.x, n.y, n.z);
        Quadric([
            w * a * a,
            w * a * b,
            w * a * c,
            w * a * d,
            w * b * b,
            w * b * c,
            w * b * d,
            w * c * c,
            w * c * d,
            w * d * d,
        ])
    }

    fn add(self, o: Quadric) -> Quadric {
        let mut q = self.0;
        for (x, y) in q.iter_mut().zip(o.0) {
            *x += y;
        }
        Quadric(q)
    }

    /// Weighted sum of squared distances of `p` to the planes.
    fn error(&self, p: Vec3) -> f64 {
        let q = &self.0;
        let (x, y, z) = (p.x, p.y, p.z);
        q[0] * x * x
            + 2.0 * q[1] * x * y
            + 2.0 * q[2] * x * z
            + 2.0 * q[3] * x
            + q[4] * y * y
            + 2.0 * q[5] * y * z
            + 2.0 * q[6] * y
            + q[7] * z * z
            + 2.0 * q[8] * z
            + q[9]
    }
}

impl TriMesh {
    /// The mesh with edges collapsed while every vertex stays within `tolerance` of the planes
    /// of the triangles it stands for (and of the original surface near them). Collapses that
    /// would make the surface non-manifold, fold a triangle over or squash one to a sliver are
    /// left out; a closed manifold mesh stays closed and manifold.
    pub fn decimate(&self, tolerance: f64) -> TriMesh {
        self.decimate_keeping(tolerance, &[])
    }

    /// [`TriMesh::decimate`] with the vertices marked in `keep` left exactly where they are
    /// (the border of an open piece that must keep meeting its neighbours point for point):
    /// a kept vertex and one that is not collapse onto the kept one, two kept ones never.
    pub fn decimate_keeping(&self, tolerance: f64, keep: &[bool]) -> TriMesh {
        let nv = self.vertices.len();
        let mut fixed: Vec<bool> = (0..nv)
            .map(|v| keep.get(v).copied().unwrap_or(false))
            .collect();
        let mut pos = self.vertices.clone();
        let mut tris: Vec<Option<[u32; 3]>> = self.triangles.iter().map(|&t| Some(t)).collect();
        let mut around: Vec<Vec<usize>> = vec![Vec::new(); nv];
        let mut quad = vec![Quadric::default(); nv];
        for (i, t) in self.triangles.iter().enumerate() {
            let [a, b, c] = t.map(|k| pos[k as usize]);
            let n = (b - a).cross(c - a);
            let area = n.length();
            for &k in t {
                around[k as usize].push(i);
            }
            if area > 0.0 {
                let n = n / area;
                let q = Quadric::plane(n, -n.dot(a), 1.0);
                for &k in t {
                    quad[k as usize] = quad[k as usize].add(q);
                }
            }
        }
        let limit = tolerance * tolerance;
        // candidate end positions of a collapse: either end or the midpoint
        let best =
            |a: usize, b: usize, pos: &[Vec3], quad: &[Quadric], fixed: &[bool]| -> (f64, Vec3) {
                let q = quad[a].add(quad[b]);
                let candidates: &[Vec3] = match (fixed[a], fixed[b]) {
                    (true, true) => return (f64::MAX, pos[a]),
                    (true, false) => &[pos[a]],
                    (false, true) => &[pos[b]],
                    (false, false) => &[pos[a], pos[b], (pos[a] + pos[b]) * 0.5],
                };
                candidates
                    .iter()
                    .map(|&p| (q.error(p).max(0.0), p))
                    .min_by(|x, y| x.0.total_cmp(&y.0))
                    .unwrap_or((f64::MAX, pos[a]))
            };
        let mut stamp = vec![0u32; nv];
        let mut heap: BinaryHeap<(Reverse<u64>, u32, u32, u32, u32)> = BinaryHeap::new();
        let key = |e: f64| Reverse((e.max(0.0) * 1e30).min(u64::MAX as f64 / 2.0) as u64);
        let mut edges: Vec<(u32, u32)> = self
            .triangles
            .iter()
            .flat_map(|t| (0..3).map(move |k| (t[k].min(t[(k + 1) % 3]), t[k].max(t[(k + 1) % 3]))))
            .collect();
        edges.sort_unstable();
        edges.dedup();
        for (a, b) in edges {
            let (e, _) = best(a as usize, b as usize, &pos, &quad, &fixed);
            if e <= limit {
                heap.push((key(e), a, b, 0, 0));
            }
        }
        // the vertices next to `v`, sorted, into `out`
        let neighbours =
            |v: usize, tris: &[Option<[u32; 3]>], around: &[Vec<usize>], out: &mut Vec<u32>| {
                out.clear();
                for &i in &around[v] {
                    if let Some(t) = tris[i] {
                        out.extend(t.into_iter().filter(|&w| w as usize != v));
                    }
                }
                out.sort_unstable();
                out.dedup();
            };
        let (mut na, mut nb) = (Vec::new(), Vec::new());
        let mut alive = vec![true; nv];
        while let Some((_, a, b, sa, sb)) = heap.pop() {
            let (a, b) = (a as usize, b as usize);
            if !alive[a] || !alive[b] || stamp[a] != sa || stamp[b] != sb {
                continue;
            }
            let (e, target) = best(a, b, &pos, &quad, &fixed);
            if e > limit {
                continue;
            }
            let mut on_edge = [0usize; 2];
            let mut m = 0;
            for &i in &around[a] {
                if tris[i].is_some_and(|t| t.contains(&(b as u32))) {
                    if m < 2 {
                        on_edge[m] = i;
                    }
                    m += 1;
                }
            }
            if m != 2 {
                continue;
            }
            // the triangles that stay must keep their facing and some shape
            let ok = around[a].iter().chain(&around[b]).all(|&i| {
                let Some(t) = tris[i] else { return true };
                if on_edge.contains(&i) {
                    return true;
                }
                let old = t.map(|k| pos[k as usize]);
                let new = t.map(|k| {
                    if k as usize == a || k as usize == b {
                        target
                    } else {
                        pos[k as usize]
                    }
                });
                let n0 = (old[1] - old[0]).cross(old[2] - old[0]);
                let n1 = (new[1] - new[0]).cross(new[2] - new[0]);
                let longest = (0..3)
                    .map(|j| (new[(j + 1) % 3] - new[j]).length())
                    .fold(0.0, f64::max);
                n0.dot(n1) > 0.2 * n0.length() * n1.length()
                    && n1.length() > 0.01 * longest * longest
            });
            if !ok {
                continue;
            }
            // link condition: the corners next to both ends are just the two across the edge
            let third = |i: usize| {
                tris[i].map_or(u32::MAX, |t| {
                    t.into_iter()
                        .find(|&w| w as usize != a && w as usize != b)
                        .unwrap_or(u32::MAX)
                })
            };
            let across = if third(on_edge[0]) == third(on_edge[1]) {
                1
            } else {
                2
            };
            neighbours(a, &tris, &around, &mut na);
            neighbours(b, &tris, &around, &mut nb);
            let (mut i, mut j, mut common) = (0, 0, 0);
            while i < na.len() && j < nb.len() {
                match na[i].cmp(&nb[j]) {
                    std::cmp::Ordering::Less => i += 1,
                    std::cmp::Ordering::Greater => j += 1,
                    std::cmp::Ordering::Equal => {
                        common += 1;
                        i += 1;
                        j += 1;
                    }
                }
            }
            if common != across {
                continue;
            }
            for i in on_edge {
                tris[i] = None;
            }
            let moved: Vec<usize> = std::mem::take(&mut around[b]);
            for i in moved {
                if let Some(t) = tris[i].as_mut() {
                    for k in t.iter_mut() {
                        if *k as usize == b {
                            *k = a as u32;
                        }
                    }
                    around[a].push(i);
                }
            }
            around[a].retain(|&i| tris[i].is_some());
            around[a].sort_unstable();
            around[a].dedup();
            alive[b] = false;
            // (a kept end stays where it was: the survivor takes its place and its mark)
            fixed[a] = fixed[a] || fixed[b];
            pos[a] = target;
            quad[a] = quad[a].add(quad[b]);
            stamp[a] += 1;
            neighbours(a, &tris, &around, &mut na);
            for &w in &na {
                let w = w as usize;
                let (x, y) = (a.min(w), a.max(w));
                let (e, _) = best(x, y, &pos, &quad, &fixed);
                if e <= limit {
                    heap.push((key(e), x as u32, y as u32, stamp[x], stamp[y]));
                }
            }
        }
        // the vertices left, in their order
        let mut index: HashMap<u32, u32> = HashMap::new();
        let mut vertices = Vec::new();
        let triangles: Vec<[u32; 3]> = tris
            .into_iter()
            .flatten()
            .map(|t| {
                t.map(|k| {
                    *index.entry(k).or_insert_with(|| {
                        vertices.push(pos[k as usize]);
                        (vertices.len() - 1) as u32
                    })
                })
            })
            .collect();
        TriMesh {
            vertices,
            normals: Vec::new(),
            triangles,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A flat square of `n × n` cells, its triangles facing +z.
    fn sheet(n: usize) -> TriMesh {
        let mut vertices = Vec::new();
        for j in 0..=n {
            for i in 0..=n {
                vertices.push(Vec3::new(i as f64, j as f64, 0.0));
            }
        }
        let at = |i: usize, j: usize| (j * (n + 1) + i) as u32;
        let mut triangles = Vec::new();
        for j in 0..n {
            for i in 0..n {
                triangles.push([at(i, j), at(i + 1, j), at(i + 1, j + 1)]);
                triangles.push([at(i, j), at(i + 1, j + 1), at(i, j + 1)]);
            }
        }
        TriMesh {
            vertices,
            normals: Vec::new(),
            triangles,
        }
    }

    #[test]
    fn kept_vertices_stay_where_they_are() {
        let m = sheet(12);
        // the border of the open sheet: every vertex on an edge used once
        let mut uses: HashMap<(u32, u32), usize> = HashMap::new();
        for t in &m.triangles {
            for k in 0..3 {
                let (a, b) = (t[k], t[(k + 1) % 3]);
                *uses.entry((a.min(b), a.max(b))).or_default() += 1;
            }
        }
        let mut keep = vec![false; m.vertices.len()];
        for ((a, b), n) in &uses {
            if *n == 1 {
                keep[*a as usize] = true;
                keep[*b as usize] = true;
            }
        }
        let border: Vec<Vec3> = (0..m.vertices.len())
            .filter(|&v| keep[v])
            .map(|v| m.vertices[v])
            .collect();
        let out = m.decimate_keeping(1e-6, &keep);
        // far fewer triangles, the same area, every border point still there exactly
        assert!(
            out.triangles.len() < m.triangles.len() / 3,
            "{}",
            out.triangles.len()
        );
        let area: f64 = (0..out.triangles.len())
            .map(|t| {
                let [a, b, c] = out.triangle_vertices(t);
                0.5 * (b - a).cross(c - a).length()
            })
            .sum();
        assert!((area - 144.0).abs() < 1e-9, "{area}");
        for p in &border {
            assert!(out.vertices.iter().any(|q| q == p), "{p:?} moved");
        }
        // and facing as they did
        for t in 0..out.triangles.len() {
            let [a, b, c] = out.triangle_vertices(t);
            assert!((b - a).cross(c - a).z > 0.0);
        }
        // nothing kept: the border may go too
        let free = m.decimate(1e-6);
        assert!(free.triangles.len() <= out.triangles.len());
    }
}
