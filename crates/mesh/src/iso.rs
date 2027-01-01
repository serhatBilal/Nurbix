//! The surface where a field on a grid passes a level, closed and without edges shared by more
//! than two triangles whatever the field: every cube of the grid in six tetrahedra along its
//! diagonal, which cut without doubt.

use crate::TriMesh;
use nurbix_nurbs::Vec3;
use rayon::prelude::*;
use std::collections::HashMap;

/// A field's values at the points of a grid, X running fastest.
pub struct Field {
    pub from: Vec3,
    pub cell: f64,
    /// How many points along X, Y, Z.
    pub n: [usize; 3],
    pub value: Vec<f32>,
}

/// The ways along a cube's axes from its first corner to its last.
const WAYS: [[usize; 3]; 6] = [
    [0, 1, 2],
    [0, 2, 1],
    [1, 0, 2],
    [1, 2, 0],
    [2, 0, 1],
    [2, 1, 0],
];

impl Field {
    pub fn at(&self, i: usize, j: usize, k: usize) -> usize {
        i + self.n[0] * (j + self.n[1] * k)
    }

    pub fn point(&self, at: usize) -> Vec3 {
        let [x, y, _] = self.n;
        let p = [at % x, at / x % y, at / (x * y)].map(|v| v as f64 * self.cell);
        self.from + Vec3::new(p[0], p[1], p[2])
    }

    /// The surface round all that is above `level`, seen from outside; what reaches the grid's
    /// border is left open there.
    pub fn surface(&self, level: f32) -> TriMesh {
        let [nx, ny, nz] = self.n;
        let mut out = TriMesh::default();
        if nx < 2 || ny < 2 || nz < 2 {
            return out;
        }
        let over = |at: usize| self.value[at] > level;
        let step = [1, nx, nx * ny];
        // the triangles by the grid's edges their corners lie on
        let cut: Vec<[[u32; 2]; 3]> = (0..nz - 1)
            .into_par_iter()
            .flat_map_iter(|k| {
                let mut own = Vec::new();
                for j in 0..ny - 1 {
                    for i in 0..nx - 1 {
                        let first = self.at(i, j, k);
                        let all = (0..8usize).map(|c| {
                            over(first + (0..3).map(|a| (c >> a & 1) * step[a]).sum::<usize>())
                        });
                        let n = all.filter(|o| *o).count();
                        if n == 0 || n == 8 {
                            continue;
                        }
                        for w in WAYS {
                            let b = first + step[w[0]];
                            let c = b + step[w[1]];
                            self.tetrahedron([first, b, c, c + step[w[2]]], &over, &mut own);
                        }
                    }
                }
                own
            })
            .collect();
        let mut names: HashMap<[u32; 2], u32> = HashMap::new();
        for t in cut {
            let t = t.map(|e| {
                *names.entry(e).or_insert_with(|| {
                    let [a, b] = e.map(|v| v as usize);
                    let (va, vb) = (self.value[a], self.value[b]);
                    // (not quite at an end: no triangle without an area)
                    let t = f64::from((level - va) / (vb - va)).clamp(0.05, 0.95);
                    let (pa, pb) = (self.point(a), self.point(b));
                    out.vertices.push(pa + (pb - pa) * t);
                    out.vertices.len() as u32 - 1
                })
            });
            out.triangles.push(t);
        }
        out
    }

    fn tetrahedron(
        &self,
        t: [usize; 4],
        over: &dyn Fn(usize) -> bool,
        out: &mut Vec<[[u32; 2]; 3]>,
    ) {
        let mut ins = [0; 4];
        let mut outs = [0; 4];
        let (mut ni, mut no) = (0, 0);
        for v in t {
            if over(v) {
                ins[ni] = v;
                ni += 1;
            } else {
                outs[no] = v;
                no += 1;
            }
        }
        if ni == 0 || no == 0 {
            return;
        }
        let edge = |a: usize, b: usize| [a.min(b) as u32, a.max(b) as u32];
        let middle = |e: [u32; 2]| self.point(e[0] as usize) + self.point(e[1] as usize);
        let way = self.point(outs[0]) - self.point(ins[0]);
        let mut put = |a: [u32; 2], b: [u32; 2], c: [u32; 2]| {
            let (pa, pb, pc) = (middle(a), middle(b), middle(c));
            match (pb - pa).cross(pc - pa).dot(way) > 0.0 {
                true => out.push([a, b, c]),
                false => out.push([a, c, b]),
            }
        };
        match (ni, no) {
            (1, _) => put(
                edge(ins[0], outs[0]),
                edge(ins[0], outs[1]),
                edge(ins[0], outs[2]),
            ),
            (_, 1) => put(
                edge(ins[0], outs[0]),
                edge(ins[1], outs[0]),
                edge(ins[2], outs[0]),
            ),
            _ => {
                let q = [
                    edge(ins[0], outs[0]),
                    edge(ins[0], outs[1]),
                    edge(ins[1], outs[1]),
                    edge(ins[1], outs[0]),
                ];
                put(q[0], q[1], q[2]);
                put(q[0], q[2], q[3]);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn field(n: usize, f: impl Fn(Vec3) -> f64) -> Field {
        let mut out = Field {
            from: Vec3::new(-1.0, -1.0, -1.0),
            cell: 2.0 / (n - 1) as f64,
            n: [n; 3],
            value: vec![0.0; n * n * n],
        };
        for at in 0..out.value.len() {
            out.value[at] = f(out.point(at)) as f32;
        }
        out
    }

    fn closed(m: &TriMesh) -> bool {
        let mut edges: HashMap<(u32, u32), i32> = HashMap::new();
        for t in &m.triangles {
            for k in 0..3 {
                *edges.entry((t[k], t[(k + 1) % 3])).or_default() += 1;
            }
        }
        edges
            .iter()
            .all(|((a, b), n)| *n == 1 && edges.get(&(*b, *a)) == Some(&1))
    }

    #[test]
    fn a_ball_comes_out_closed_and_of_its_volume() {
        let ball = field(41, |p| 0.8 - p.length()).surface(0.0);
        assert!(closed(&ball));
        let want = 4.0 / 3.0 * std::f64::consts::PI * 0.8f64.powi(3);
        let is = ball.signed_volume();
        assert!((is / want - 1.0).abs() < 0.01, "{is} for {want}");
    }

    #[test]
    fn whatever_the_field_the_surface_is_closed() {
        let mut seed = 7u64;
        let mut noise = field(14, |_| 0.0);
        let n = noise.n[0];
        for at in 0..noise.value.len() {
            seed = seed
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            let edge = [at % n, at / n % n, at / (n * n)]
                .iter()
                .any(|v| *v == 0 || *v == n - 1);
            noise.value[at] = if edge {
                -1.0
            } else {
                (seed >> 40) as f32 / 2f32.powi(23) - 1.0
            };
        }
        assert!(closed(&noise.surface(0.0)));
    }
}
