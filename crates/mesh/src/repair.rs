//! Mesh conforming: weld coincident vertices and split triangle edges at vertices that lie on
//! them (T-junctions), so that a BSP boolean result becomes an edge-manifold mesh.

use crate::TriMesh;
use nurbix_nurbs::Vec3;
use std::collections::HashMap;

type Cell = (i64, i64, i64);

struct Grid {
    h: f64,
    cells: HashMap<Cell, Vec<u32>>,
}

impl Grid {
    fn cell(&self, p: Vec3) -> Cell {
        (
            (p.x / self.h).floor() as i64,
            (p.y / self.h).floor() as i64,
            (p.z / self.h).floor() as i64,
        )
    }

    fn insert(&mut self, id: u32, p: Vec3) {
        let c = self.cell(p);
        self.cells.entry(c).or_default().push(id);
    }

    fn query(&self, lo: Vec3, hi: Vec3, mut f: impl FnMut(u32)) {
        let (a, b) = (self.cell(lo), self.cell(hi));
        for x in a.0..=b.0 {
            for y in a.1..=b.1 {
                for z in a.2..=b.2 {
                    if let Some(v) = self.cells.get(&(x, y, z)) {
                        v.iter().for_each(|&i| f(i));
                    }
                }
            }
        }
    }

    /// The points of the cells round the segment `a`–`b` grown by `pad` (at most an eighth of
    /// a cell). A long slanted segment's box holds cells by the cube of its length (the
    /// slivers of a shattered cut: minutes), so there only the cells along it and their
    /// neighbours are visited — every point within `pad` of it is among them.
    fn query_along(&self, a: Vec3, b: Vec3, pad: f64, mut f: impl FnMut(u32)) {
        let p = Vec3::new(pad, pad, pad);
        let lo = Vec3::new(a.x.min(b.x), a.y.min(b.y), a.z.min(b.z)) - p;
        let hi = Vec3::new(a.x.max(b.x), a.y.max(b.y), a.z.max(b.z)) + p;
        let (c0, c1) = (self.cell(lo), self.cell(hi));
        let in_box = (c1.0 - c0.0 + 1) * (c1.1 - c0.1 + 1) * (c1.2 - c0.2 + 1);
        // samples half a cell apart: a point within `pad` of the segment is closer than a cell
        // to one of them in every axis
        let n = ((b - a).length() / (0.5 * self.h)).ceil().max(1.0) as usize;
        if in_box <= 27 * (n as i64 + 1) {
            return self.query(lo, hi, f);
        }
        let mut near: Vec<Cell> = Vec::with_capacity(27 * (n + 1));
        for k in 0..=n {
            let c = self.cell(a + (b - a) * (k as f64 / n as f64));
            for dx in -1..=1 {
                for dy in -1..=1 {
                    for dz in -1..=1 {
                        near.push((c.0 + dx, c.1 + dy, c.2 + dz));
                    }
                }
            }
        }
        near.sort_unstable();
        near.dedup();
        for key in near {
            if let Some(v) = self.cells.get(&key) {
                v.iter().for_each(|&i| f(i));
            }
        }
    }
}

/// Weld vertices closer than `tol`, split T-junctions and drop degenerate triangles.
/// `tags` (one per triangle) is kept aligned with the triangles. Normals are discarded.
pub fn conform(mesh: &mut TriMesh, tags: &mut Vec<u32>, tol: f64) {
    assert_eq!(mesh.triangles.len(), tags.len());
    // ---- weld ----
    let mut grid = Grid {
        h: (tol * 4.0).max(1e-12),
        cells: HashMap::new(),
    };
    let mut verts: Vec<Vec3> = Vec::new();
    let remap: Vec<u32> = mesh
        .vertices
        .iter()
        .map(|&v| {
            let c = grid.cell(v);
            for dx in -1..=1 {
                for dy in -1..=1 {
                    for dz in -1..=1 {
                        if let Some(list) = grid.cells.get(&(c.0 + dx, c.1 + dy, c.2 + dz)) {
                            if let Some(&i) =
                                list.iter().find(|&&i| verts[i as usize].distance(v) <= tol)
                            {
                                return i;
                            }
                        }
                    }
                }
            }
            verts.push(v);
            let id = (verts.len() - 1) as u32;
            grid.insert(id, v);
            id
        })
        .collect();
    let mut tris: Vec<[u32; 3]> = Vec::with_capacity(mesh.triangles.len());
    let mut new_tags: Vec<u32> = Vec::with_capacity(tags.len());
    for (t, &tag) in mesh.triangles.iter().zip(tags.iter()) {
        let t = [
            remap[t[0] as usize],
            remap[t[1] as usize],
            remap[t[2] as usize],
        ];
        if t[0] != t[1] && t[1] != t[2] && t[0] != t[2] {
            tris.push(t);
            new_tags.push(tag);
        }
    }

    // ---- T-junctions ----
    let avg_edge = if tris.is_empty() {
        1.0
    } else {
        tris.iter()
            .map(|t| verts[t[0] as usize].distance(verts[t[1] as usize]))
            .sum::<f64>()
            / tris.len() as f64
    };
    let mut vgrid = Grid {
        h: avg_edge.max(tol * 8.0),
        cells: HashMap::new(),
    };
    for (i, v) in verts.iter().enumerate() {
        vgrid.insert(i as u32, *v);
    }
    let mut out_tris: Vec<[u32; 3]> = Vec::with_capacity(tris.len());
    let mut out_tags: Vec<u32> = Vec::with_capacity(tris.len());
    for (t, &tag) in tris.iter().zip(&new_tags) {
        // points lying strictly inside each edge, ordered along it
        let mut ring: Vec<u32> = Vec::new();
        let mut split = false;
        for k in 0..3 {
            let (a, b) = (t[k], t[(k + 1) % 3]);
            ring.push(a);
            let (pa, pb) = (verts[a as usize], verts[b as usize]);
            let d = pb - pa;
            let len2 = d.dot(d);
            let mut on: Vec<(f64, u32)> = Vec::new();
            vgrid.query_along(pa, pb, tol, |v| {
                if v == a || v == b {
                    return;
                }
                let p = verts[v as usize];
                let u = (p - pa).dot(d) / len2;
                if u > 0.0 && u < 1.0 && (p - (pa + d * u)).length() <= tol {
                    on.push((u, v));
                }
            });
            if !on.is_empty() {
                on.sort_by(|x, y| x.0.total_cmp(&y.0));
                on.dedup_by_key(|x| x.1);
                ring.extend(on.into_iter().map(|(_, v)| v));
                split = true;
            }
        }
        if !split {
            out_tris.push(*t);
            out_tags.push(tag);
            continue;
        }
        // fan from the centroid keeps every sub-triangle valid for any edge subdivision
        let c = (verts[t[0] as usize] + verts[t[1] as usize] + verts[t[2] as usize]) / 3.0;
        verts.push(c);
        let ci = (verts.len() - 1) as u32;
        for k in 0..ring.len() {
            out_tris.push([ci, ring[k], ring[(k + 1) % ring.len()]]);
            out_tags.push(tag);
        }
    }
    // final degenerate clean-up (zero-area slivers created by collinear fans)
    let mut keep_tris = Vec::with_capacity(out_tris.len());
    let mut keep_tags = Vec::with_capacity(out_tris.len());
    for (t, tag) in out_tris.into_iter().zip(out_tags) {
        let [a, b, c] = t.map(|i| verts[i as usize]);
        if (b - a).cross(c - a).length() > tol * tol * 1e-3 {
            keep_tris.push(t);
            keep_tags.push(tag);
        }
    }
    mesh.vertices = verts;
    mesh.normals.clear();
    mesh.triangles = keep_tris;
    *tags = keep_tags;
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::csg::{boolean, BoolOp};
    use crate::shapes::{cuboid, cylinder};

    fn moved(mut m: TriMesh, d: Vec3) -> TriMesh {
        for v in &mut m.vertices {
            *v += d;
        }
        m
    }

    #[test]
    fn repairs_a_simple_t_junction() {
        // two squares of a "wall" where the left one is split in half on the right edge's side
        let mut m = TriMesh {
            vertices: vec![
                Vec3::new(0.0, 0.0, 0.0),
                Vec3::new(2.0, 0.0, 0.0),
                Vec3::new(2.0, 2.0, 0.0),
                Vec3::new(0.0, 2.0, 0.0),
                Vec3::new(2.0, 1.0, 0.0), // lies on the edge 1→2
                Vec3::new(4.0, 0.0, 0.0),
                Vec3::new(4.0, 1.0, 0.0),
            ],
            normals: vec![],
            triangles: vec![[0, 1, 2], [0, 2, 3], [1, 5, 4], [5, 6, 4]],
        };
        let mut tags = vec![0, 0, 1, 1];
        conform(&mut m, &mut tags, 1e-9);
        assert_eq!(m.triangles.len(), tags.len());
        // vertex 4 now belongs to the triangle that used the long edge 1→2
        let uses4 = m.triangles.iter().filter(|t| t.contains(&4)).count();
        assert!(uses4 >= 3, "split triangles reference the T vertex");
    }

    #[test]
    fn a_t_junction_on_a_long_slanted_edge_is_found() {
        // a sliver whose long edge runs slanted across a hundred grid cells (cells as small as
        // the many tiny triangles beside it), a T vertex in its middle
        let (a, b) = (Vec3::new(0.0, 0.0, 0.0), Vec3::new(100.0, 100.0, 100.0));
        let mid = (a + b) * 0.5;
        let mut m = TriMesh {
            vertices: vec![
                a,
                b,
                Vec3::new(50.0, 50.0, 51.0),
                mid,
                Vec3::new(50.0, 51.0, 50.0),
            ],
            normals: vec![],
            triangles: vec![[0, 1, 2], [1, 3, 4], [3, 0, 4]],
        };
        for k in 0..400 {
            let o = Vec3::new(200.0 + k as f64, 0.0, 0.0);
            let base = m.vertices.len() as u32;
            m.vertices.extend([
                o,
                o + Vec3::new(0.5, 0.0, 0.0),
                o + Vec3::new(0.0, 0.5, 0.0),
            ]);
            m.triangles.push([base, base + 1, base + 2]);
        }
        let mut tags = vec![0; m.triangles.len()];
        conform(&mut m, &mut tags, 1e-9);
        let uses = m.triangles.iter().filter(|t| t.contains(&3)).count();
        assert!(uses >= 4, "the long edge is split at the T vertex ({uses})");
    }

    #[test]
    fn boolean_result_becomes_watertight_and_keeps_tags() {
        let a = cuboid(4.0, 4.0, 4.0);
        let b = moved(cuboid(4.0, 4.0, 4.0), Vec3::new(2.0, 2.0, 2.0));
        let mut m = boolean(&a, &b, BoolOp::Union);
        let vol = m.signed_volume();
        let mut tags = vec![7u32; m.triangles.len()];
        conform(&mut m, &mut tags, 1e-9);
        assert!(
            m.is_watertight(),
            "union of two cubes must close after conforming"
        );
        assert!((m.signed_volume() - vol).abs() < 1e-9 * vol.abs());
        assert!(tags.iter().all(|&t| t == 7));

        let plate = cuboid(10.0, 10.0, 2.0);
        let pin = moved(cylinder(2.0, 4.0, 48), Vec3::new(5.0, 5.0, -1.0));
        let mut hole = boolean(&plate, &pin, BoolOp::Subtract);
        let mut tags = vec![0u32; hole.triangles.len()];
        conform(&mut hole, &mut tags, 1e-7);
        assert!(
            hole.is_watertight(),
            "plate with a hole must close after conforming"
        );
    }
}
