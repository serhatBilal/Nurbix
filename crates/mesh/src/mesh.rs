use crate::weld::{QuickMap, Welder};
use nurbix_nurbs::Vec3;
use std::collections::HashMap;

/// Indexed triangle mesh. `normals` is empty or one per vertex.
#[derive(Clone, Debug, Default)]
pub struct TriMesh {
    pub vertices: Vec<Vec3>,
    pub normals: Vec<Vec3>,
    pub triangles: Vec<[u32; 3]>,
}

/// The principal moments of an inertia tensor, ascending.
pub fn principal(mut inertia: [[f64; 3]; 3]) -> [f64; 3] {
    let tr = inertia[0][0] + inertia[1][1] + inertia[2][2];
    // Jacobi sweeps for the symmetric 3x3 eigenvalues
    for _ in 0..30 {
        let (mut pi, mut qi, mut big) = (0, 1, 0.0);
        for (i, j) in [(0, 1), (0, 2), (1, 2)] {
            if inertia[i][j].abs() > big {
                (pi, qi, big) = (i, j, inertia[i][j].abs());
            }
        }
        if big < 1e-14 * (tr.abs() + 1e-300) {
            break;
        }
        let theta = (inertia[qi][qi] - inertia[pi][pi]) / (2.0 * inertia[pi][qi]);
        let sign = if theta >= 0.0 { 1.0 } else { -1.0 };
        let t = sign / (theta.abs() + (theta * theta + 1.0).sqrt());
        let (co, si) = (1.0 / (t * t + 1.0).sqrt(), t / (t * t + 1.0).sqrt());
        for row in &mut inertia {
            let (x, y) = (row[pi], row[qi]);
            row[pi] = co * x - si * y;
            row[qi] = si * x + co * y;
        }
        let (rp, rq) = (inertia[pi], inertia[qi]);
        for k in 0..3 {
            inertia[pi][k] = co * rp[k] - si * rq[k];
            inertia[qi][k] = si * rp[k] + co * rq[k];
        }
    }
    let mut w = [inertia[0][0], inertia[1][1], inertia[2][2]];
    w.sort_by(f64::total_cmp);
    w
}

impl TriMesh {
    pub fn triangle_vertices(&self, t: usize) -> [Vec3; 3] {
        let [a, b, c] = self.triangles[t];
        [
            self.vertices[a as usize],
            self.vertices[b as usize],
            self.vertices[c as usize],
        ]
    }

    /// Discrete curvature at every vertex as `(gaussian, mean)`: the angle defect over a third
    /// of the surrounding area and the cotangent Laplacian projected on the vertex normal
    /// (positive on a convex surface seen from outside). Vertices at the same position (the
    /// seams between faces) are treated as one; vertices on an open border get `NaN`.
    pub fn vertex_curvature(&self) -> Vec<(f64, f64)> {
        let size = self
            .bounds()
            .map_or(1.0, |(a, b)| (b - a).length())
            .max(1e-12);
        let cell = 1e-7 * size;
        let key = |p: Vec3| [p.x, p.y, p.z].map(|x| (x / cell).round() as i64);
        let mut ids: HashMap<[i64; 3], usize> = HashMap::new();
        let weld: Vec<usize> = self
            .vertices
            .iter()
            .map(|&p| {
                let n = ids.len();
                *ids.entry(key(p)).or_insert(n)
            })
            .collect();
        let n = ids.len();
        let mut pos = vec![Vec3::ZERO; n];
        for (v, &w) in self.vertices.iter().zip(&weld) {
            pos[w] = *v;
        }
        let (mut area, mut angle) = (vec![0.0; n], vec![0.0; n]);
        let mut lap = vec![Vec3::ZERO; n];
        let mut normal = vec![Vec3::ZERO; n];
        let mut edge_use: HashMap<(usize, usize), u32> = HashMap::new();
        for t in &self.triangles {
            let w = t.map(|i| weld[i as usize]);
            if w[0] == w[1] || w[1] == w[2] || w[0] == w[2] {
                continue;
            }
            let p = w.map(|i| pos[i]);
            let fn_ = (p[1] - p[0]).cross(p[2] - p[0]);
            let a = 0.5 * fn_.length();
            if a <= 0.0 {
                continue;
            }
            for k in 0..3 {
                let (i, j, l) = (w[k], w[(k + 1) % 3], w[(k + 2) % 3]);
                let (e1, e2) = (pos[j] - pos[i], pos[l] - pos[i]);
                let theta = (e1.dot(e2) / (e1.length() * e2.length()).max(1e-300))
                    .clamp(-1.0, 1.0)
                    .acos();
                angle[i] += theta;
                area[i] += a / 3.0;
                normal[i] += fn_;
                // the angle at i is opposite the edge (j, l)
                let cot = e1.dot(e2) / e1.cross(e2).length().max(1e-300);
                lap[j] += (pos[l] - pos[j]) * cot;
                lap[l] += (pos[j] - pos[l]) * cot;
                let edge = if j < l { (j, l) } else { (l, j) };
                *edge_use.entry(edge).or_insert(0) += 1;
            }
        }
        let mut border = vec![false; n];
        for (&(a, b), &c) in &edge_use {
            // every triangle counts an edge once from each of its two ends
            if c < 2 {
                border[a] = true;
                border[b] = true;
            }
        }
        self.vertices
            .iter()
            .zip(&weld)
            .map(|(_, &w)| {
                if border[w] || area[w] <= 0.0 {
                    return (f64::NAN, f64::NAN);
                }
                let nl = normal[w].length();
                let nrm = normal[w] / nl.max(1e-300);
                let k = (std::f64::consts::TAU - angle[w]) / area[w];
                let h = -lap[w].dot(nrm) / (4.0 * area[w]);
                (k, h)
            })
            .collect()
    }

    /// Geometric (face) normal of triangle `t`, `None` if degenerate.
    pub fn face_normal(&self, t: usize) -> Option<Vec3> {
        let [a, b, c] = self.triangle_vertices(t);
        let n = (b - a).cross(c - a);
        let l = n.length();
        (l > 0.0).then(|| n / l)
    }

    pub fn bounds(&self) -> Option<(Vec3, Vec3)> {
        let first = *self.vertices.first()?;
        Some(self.vertices.iter().fold((first, first), |(lo, hi), v| {
            (
                Vec3::new(lo.x.min(v.x), lo.y.min(v.y), lo.z.min(v.z)),
                Vec3::new(hi.x.max(v.x), hi.y.max(v.y), hi.z.max(v.z)),
            )
        }))
    }

    pub fn surface_area(&self) -> f64 {
        (0..self.triangles.len())
            .map(|t| {
                let [a, b, c] = self.triangle_vertices(t);
                0.5 * (b - a).cross(c - a).length()
            })
            .sum()
    }

    /// Signed volume (positive for outward-oriented closed meshes).
    pub fn signed_volume(&self) -> f64 {
        (0..self.triangles.len())
            .map(|t| {
                let [a, b, c] = self.triangle_vertices(t);
                a.dot(b.cross(c)) / 6.0
            })
            .sum()
    }

    /// Centre of mass of the enclosed volume (uniform density); `None` if the volume vanishes.
    pub fn centroid(&self) -> Option<Vec3> {
        let (mut vol, mut acc) = (0.0, Vec3::ZERO);
        for t in 0..self.triangles.len() {
            let [a, b, c] = self.triangle_vertices(t);
            let v = a.dot(b.cross(c)) / 6.0;
            vol += v;
            acc += (a + b + c) * (v / 4.0);
        }
        (vol.abs() > 1e-12).then(|| acc / vol)
    }

    /// Inertia tensor about the centre of mass in the mesh axes (uniform density 1);
    /// `None` if the volume vanishes.
    pub fn inertia_tensor(&self) -> Option<[[f64; 3]; 3]> {
        let c = self.centroid()?;
        // second moments  C = ∫ x xᵀ dV  from the tetrahedra (origin, a, b, c)
        let mut m = [[0.0f64; 3]; 3];
        let mut vol = 0.0;
        for t in 0..self.triangles.len() {
            let [a, b, d] = self.triangle_vertices(t);
            let v = a.dot(b.cross(d)) / 6.0;
            vol += v;
            let s = a + b + d;
            let (p, q) = ([a.x, a.y, a.z], [b.x, b.y, b.z]);
            let (r, sm) = ([d.x, d.y, d.z], [s.x, s.y, s.z]);
            for i in 0..3 {
                for j in 0..3 {
                    m[i][j] += v / 20.0 * (p[i] * p[j] + q[i] * q[j] + r[i] * r[j] + sm[i] * sm[j]);
                }
            }
        }
        let cc = [c.x, c.y, c.z];
        for i in 0..3 {
            for j in 0..3 {
                m[i][j] -= vol * cc[i] * cc[j];
            }
        }
        let tr = m[0][0] + m[1][1] + m[2][2];
        let mut inertia = m.map(|row| row.map(|x| -x));
        for (i, row) in inertia.iter_mut().enumerate() {
            row[i] += tr;
        }
        Some(inertia)
    }

    /// Principal moments of inertia about the centre of mass (uniform density 1), ascending;
    /// `None` if the volume vanishes.
    pub fn principal_moments(&self) -> Option<[f64; 3]> {
        self.inertia_tensor().map(principal)
    }

    /// Area of the cross-section of the closed mesh with the plane `n·x = offset` (`n` a unit
    /// vector); `map` carries the mesh vertices to the space the plane lives in. Several loops
    /// and holes are handled by the signed loop areas (holes count negative).
    pub fn section_area(&self, n: Vec3, offset: f64, map: impl Fn(Vec3) -> Vec3) -> f64 {
        let mut twice = 0.0;
        for t in 0..self.triangles.len() {
            let [a, b, c] = self.triangle_vertices(t).map(&map);
            let v = [a, b, c];
            let d = v.map(|p| n.dot(p) - offset);
            // crossings of the edges i -> i+1 that change sides; the segment runs from the
            // upward crossing to the downward one, which orients all loops alike
            let (mut up, mut down) = (None, None);
            for i in 0..3 {
                let j = (i + 1) % 3;
                if (d[i] <= 0.0) == (d[j] <= 0.0) {
                    continue;
                }
                let p = v[i] + (v[j] - v[i]) * (d[i] / (d[i] - d[j]));
                if d[i] <= 0.0 {
                    up = Some(p);
                } else {
                    down = Some(p);
                }
            }
            if let (Some(p), Some(q)) = (up, down) {
                twice += n.dot(p.cross(q));
            }
        }
        (twice * 0.5).abs()
    }

    /// The cross-section with the plane `n·x = offset` as closed polylines (chained from the
    /// oriented segments; ends within `1e-6` of the size are the same point). Open chains —
    /// from a mesh that is not closed — are returned as they are, without repeating the first
    /// point at the end; closed loops repeat it.
    pub fn section_loops(
        &self,
        n: Vec3,
        offset: f64,
        map: impl Fn(Vec3) -> Vec3,
    ) -> Vec<Vec<Vec3>> {
        let mut segs: Vec<(Vec3, Vec3)> = Vec::new();
        let mut scale = 0.0f64;
        for t in 0..self.triangles.len() {
            let v = self.triangle_vertices(t).map(&map);
            let d = v.map(|p| n.dot(p) - offset);
            let (mut up, mut down) = (None, None);
            for i in 0..3 {
                let j = (i + 1) % 3;
                if (d[i] <= 0.0) == (d[j] <= 0.0) {
                    continue;
                }
                let p = v[i] + (v[j] - v[i]) * (d[i] / (d[i] - d[j]));
                if d[i] <= 0.0 {
                    up = Some(p);
                } else {
                    down = Some(p);
                }
            }
            if let (Some(p), Some(q)) = (up, down) {
                scale = scale.max(p.x.abs()).max(p.y.abs()).max(p.z.abs());
                segs.push((p, q));
            }
        }
        let cell = 1e-6 * scale.max(1e-9);
        let key = |p: Vec3| {
            [
                (p.x / cell).round() as i64,
                (p.y / cell).round() as i64,
                (p.z / cell).round() as i64,
            ]
        };
        let mut by_start: std::collections::HashMap<[i64; 3], Vec<usize>> = Default::default();
        for (i, (p, _)) in segs.iter().enumerate() {
            by_start.entry(key(*p)).or_default().push(i);
        }
        let mut used = vec![false; segs.len()];
        let mut loops = Vec::new();
        for first in 0..segs.len() {
            if used[first] {
                continue;
            }
            used[first] = true;
            let mut poly = vec![segs[first].0, segs[first].1];
            let start = segs[first].0;
            let closed = |p: Vec3| key(p) == key(start) || (p - start).length() <= cell;
            while !closed(poly[poly.len() - 1]) {
                let end = poly[poly.len() - 1];
                let free = |c: &Vec<usize>| c.iter().copied().find(|&i| !used[i]);
                let next = by_start.get(&key(end)).and_then(free).or_else(|| {
                    // the same point may round to the cell beside
                    let k = key(end);
                    (0..27)
                        .filter_map(|n| {
                            let at = [k[0] + n % 3 - 1, k[1] + n / 3 % 3 - 1, k[2] + n / 9 - 1];
                            by_start.get(&at)
                        })
                        .flatten()
                        .copied()
                        .filter(|&i| !used[i])
                        .map(|i| (i, (segs[i].0 - end).length()))
                        .filter(|(_, d)| *d <= cell)
                        .min_by(|a, b| a.1.total_cmp(&b.1))
                        .map(|(i, _)| i)
                });
                let Some(i) = next else { break };
                used[i] = true;
                poly.push(segs[i].1);
            }
            // a closed one ends in the very point it starts from
            let n = poly.len() - 1;
            if closed(poly[n]) {
                poly[n] = start;
            }
            if poly.len() >= 3 {
                loops.push(poly);
            }
        }
        loops
    }

    /// Mirror image across the plane through the origin with unit normal `n`
    /// (the winding is reversed so the volume stays positive).
    pub fn mirrored(&self, n: Vec3) -> TriMesh {
        let refl = |v: Vec3| v - n * (2.0 * v.dot(n));
        TriMesh {
            vertices: self.vertices.iter().map(|&v| refl(v)).collect(),
            normals: self.normals.iter().map(|&v| refl(v)).collect(),
            triangles: self.triangles.iter().map(|t| [t[0], t[2], t[1]]).collect(),
        }
    }

    pub fn flip(&mut self) {
        for t in &mut self.triangles {
            t.swap(1, 2);
        }
        for n in &mut self.normals {
            *n = -*n;
        }
    }

    pub fn append(&mut self, other: &TriMesh) {
        let off = self.vertices.len() as u32;
        let keep_normals = self.normals.len() == self.vertices.len()
            && other.normals.len() == other.vertices.len();
        if !keep_normals {
            self.normals.clear();
        } else {
            self.normals.extend_from_slice(&other.normals);
        }
        self.vertices.extend_from_slice(&other.vertices);
        self.triangles.extend(
            other
                .triangles
                .iter()
                .map(|t| [t[0] + off, t[1] + off, t[2] + off]),
        );
    }

    /// Merge vertices closer than `tol` and drop degenerate triangles.
    /// Neighbouring grid cells are searched, so coincident points are always merged
    /// even when they straddle a cell boundary. Normals are dropped.
    pub fn weld(&mut self, tol: f64) {
        let mut welder = Welder::new(tol);
        let remap: Vec<u32> = self.vertices.iter().map(|v| welder.place(*v)).collect();
        self.vertices = welder.into_points();
        self.normals.clear();
        self.triangles = self
            .triangles
            .iter()
            .map(|t| {
                [
                    remap[t[0] as usize],
                    remap[t[1] as usize],
                    remap[t[2] as usize],
                ]
            })
            .filter(|t| t[0] != t[1] && t[1] != t[2] && t[0] != t[2])
            .collect();
    }

    /// Area-weighted smooth vertex normals.
    pub fn compute_normals(&mut self) {
        let mut acc = vec![Vec3::ZERO; self.vertices.len()];
        for t in &self.triangles {
            let [a, b, c] = t.map(|i| self.vertices[i as usize]);
            let n = (b - a).cross(c - a);
            for &i in t {
                acc[i as usize] += n;
            }
        }
        self.normals = acc
            .into_iter()
            .map(|n| {
                let l = n.length();
                if l > 0.0 {
                    n / l
                } else {
                    n
                }
            })
            .collect();
    }

    /// The mesh with every side `long` tells of halved, over and over until none is left; the
    /// triangles beside a side are cut alike, so that it stays as closed as it was. None where
    /// that takes millions of them.
    pub fn finer(&self, long: impl Fn(Vec3, Vec3) -> bool) -> Option<TriMesh> {
        let mut out = TriMesh {
            vertices: self.vertices.clone(),
            triangles: self.triangles.clone(),
            ..Default::default()
        };
        loop {
            // the middle of each side to halve
            let mut middle: QuickMap<(u32, u32), Option<u32>> = QuickMap::default();
            let mut next: Vec<[u32; 3]> = Vec::with_capacity(out.triangles.len());
            let mut cut = false;
            for i in 0..out.triangles.len() {
                let t = out.triangles[i];
                let vertices = &mut out.vertices;
                let halves = [0, 1, 2].map(|k| {
                    let (a, b) = (t[k], t[(k + 1) % 3]);
                    *middle.entry((a.min(b), a.max(b))).or_insert_with(|| {
                        // (asked the same way from both sides)
                        let (a, b) = (a.min(b), a.max(b));
                        let (p, q) = (vertices[a as usize], vertices[b as usize]);
                        long(p, q).then(|| {
                            vertices.push((p + q) * 0.5);
                            vertices.len() as u32 - 1
                        })
                    })
                });
                // the corners in order, those between that are there
                cut |= halves.iter().any(Option::is_some);
                match halves {
                    [None, None, None] => next.push(t),
                    [Some(a), Some(b), Some(c)] => {
                        next.extend([[t[0], a, c], [a, t[1], b], [c, b, t[2]], [a, b, c]]);
                    }
                    _ => {
                        let k = (0..3)
                            .find(|k| halves[*k].is_some() && halves[(k + 2) % 3].is_none())
                            .unwrap_or(0);
                        let [p, q, r] = [t[k], t[(k + 1) % 3], t[(k + 2) % 3]];
                        let Some(m) = halves[k] else { continue };
                        match halves[(k + 1) % 3] {
                            None => next.extend([[p, m, r], [m, q, r]]),
                            Some(n) => next.extend([[p, m, r], [m, q, n], [m, n, r]]),
                        }
                    }
                }
            }
            out.triangles = next;
            if !cut {
                return Some(out);
            }
            if out.triangles.len() > 4_000_000 {
                return None;
            }
        }
    }

    /// Lets go of the corners no triangle has.
    pub fn used_only(&mut self) {
        let mut names = vec![u32::MAX; self.vertices.len()];
        for v in self.triangles.iter().flatten() {
            names[*v as usize] = 0;
        }
        let keep: Vec<bool> = names.iter().map(|n| *n == 0).collect();
        let kept = names.iter_mut().zip(&keep).filter(|(_, k)| **k);
        kept.zip(0..).for_each(|((name, _), n)| *name = n);
        let whole = self.normals.len() == self.vertices.len();
        let mut at = 0..;
        self.vertices.retain(|_| keep[at.next().unwrap_or(0)]);
        if whole {
            let mut at = 0..;
            self.normals.retain(|_| keep[at.next().unwrap_or(0)]);
        }
        for v in self.triangles.iter_mut().flatten() {
            *v = names[*v as usize];
        }
    }

    /// Edge-manifold, closed check: every undirected edge used by exactly two
    /// triangles with opposite orientation. Meshes must be welded first.
    pub fn is_watertight(&self) -> bool {
        let mut edges: QuickMap<(u32, u32), i32> = QuickMap::default();
        for t in &self.triangles {
            for k in 0..3 {
                let (a, b) = (t[k], t[(k + 1) % 3]);
                *edges.entry((a, b)).or_insert(0) += 1;
            }
        }
        edges
            .iter()
            .all(|(&(a, b), &c)| c == 1 && edges.get(&(b, a)) == Some(&1))
    }

    /// Whether it bounds a volume: every edge walked as often one way as the other. Unlike
    /// [`is_watertight`](Self::is_watertight) this takes bodies that touch themselves along an
    /// edge. Meshes must be welded first.
    pub fn is_closed(&self) -> bool {
        let mut edges: QuickMap<(u32, u32), i32> = QuickMap::default();
        for t in &self.triangles {
            for k in 0..3 {
                let (a, b) = (t[k], t[(k + 1) % 3]);
                *edges.entry((a.min(b), a.max(b))).or_insert(0) += if a < b { 1 } else { -1 };
            }
        }
        edges.values().all(|&n| n == 0)
    }

    /// Sharp or open edges: boundary, non-manifold, or dihedral angle above `angle_deg`.
    /// Works on a welded copy so tessellation seams are not reported.
    pub fn feature_edges(&self, angle_deg: f64, weld_tol: f64) -> Vec<[Vec3; 2]> {
        self.edges_by_angle(angle_deg, weld_tol, true)
    }

    /// Like [`feature_edges`](Self::feature_edges) but only creases between exactly two
    /// triangles; open and non-manifold edges (e.g. T-junction cracks) are ignored.
    pub fn crease_edges(&self, angle_deg: f64, weld_tol: f64) -> Vec<[Vec3; 2]> {
        self.edges_by_angle(angle_deg, weld_tol, false)
    }

    fn edges_by_angle(&self, angle_deg: f64, weld_tol: f64, include_open: bool) -> Vec<[Vec3; 2]> {
        let mut w = TriMesh {
            vertices: self.vertices.clone(),
            normals: Vec::new(),
            triangles: self.triangles.clone(),
        };
        w.weld(weld_tol);
        let cos_limit = angle_deg.to_radians().cos();
        let normals: Vec<Option<Vec3>> = (0..w.triangles.len()).map(|t| w.face_normal(t)).collect();
        let mut adj: QuickMap<(u32, u32), Vec<u32>> = QuickMap::default();
        for (ti, t) in w.triangles.iter().enumerate() {
            for k in 0..3 {
                let (a, b) = (t[k], t[(k + 1) % 3]);
                adj.entry((a.min(b), a.max(b))).or_default().push(ti as u32);
            }
        }
        let mut out = Vec::new();
        for ((a, b), tris) in adj {
            let sharp = match tris.as_slice() {
                [t0, t1] => match (normals[*t0 as usize], normals[*t1 as usize]) {
                    (Some(n0), Some(n1)) => n0.dot(n1) < cos_limit,
                    _ => false,
                },
                _ => include_open,
            };
            if sharp {
                out.push([w.vertices[a as usize], w.vertices[b as usize]]);
            }
        }
        out
    }
}
