//! Coarse copies of meshes for drawing them small (level of detail): vertex clustering on a
//! grid, linear in the mesh's size, so a viewer can make one for every mesh it loads.

use crate::TriMesh;
use nurbix_nurbs::Vec3;
use std::collections::HashMap;

/// `mesh` with its vertices merged per cell of a grid `cells` cells across the diagonal of its
/// bounding box: each cell's vertices become one at their mean (normal: their normals' mean),
/// triangles whose corners fall in fewer than three cells are dropped, and so are duplicates.
/// Also gives, for every new vertex, one of the vertices it stands for (to carry colours).
pub fn clustered(mesh: &TriMesh, cells: f64) -> (TriMesh, Vec<u32>) {
    let Some((lo, hi)) = mesh.bounds() else {
        return (TriMesh::default(), Vec::new());
    };
    let size = ((hi - lo).length() / cells.max(1.0)).max(1e-12);
    let key = |v: Vec3| {
        let c = (v - lo) / size;
        (c.x.floor() as i64, c.y.floor() as i64, c.z.floor() as i64)
    };
    let mut index: HashMap<(i64, i64, i64), u32> = HashMap::new();
    let mut sum: Vec<(Vec3, Vec3, f64)> = Vec::new();
    let mut source: Vec<u32> = Vec::new();
    let has_normals = mesh.normals.len() == mesh.vertices.len();
    let remap: Vec<u32> = mesh
        .vertices
        .iter()
        .enumerate()
        .map(|(i, &v)| {
            let k = *index.entry(key(v)).or_insert_with(|| {
                sum.push((Vec3::ZERO, Vec3::ZERO, 0.0));
                source.push(i as u32);
                (sum.len() - 1) as u32
            });
            let s = &mut sum[k as usize];
            s.0 += v;
            if has_normals {
                s.1 += mesh.normals[i];
            }
            s.2 += 1.0;
            k
        })
        .collect();
    let mut seen = std::collections::HashSet::new();
    let triangles: Vec<[u32; 3]> = mesh
        .triangles
        .iter()
        .map(|t| t.map(|i| remap[i as usize]))
        .filter(|t| t[0] != t[1] && t[1] != t[2] && t[0] != t[2])
        .filter(|t| {
            // the same three cells in the same turn
            let r = (0..3).min_by_key(|&i| t[i]).unwrap_or(0);
            seen.insert([t[r], t[(r + 1) % 3], t[(r + 2) % 3]])
        })
        .collect();
    let vertices = sum.iter().map(|s| s.0 / s.2).collect();
    let normals = if has_normals {
        sum.iter()
            .map(|s| {
                let l = s.1.length();
                if l > 1e-300 {
                    s.1 / l
                } else {
                    Vec3::new(0.0, 0.0, 1.0)
                }
            })
            .collect()
    } else {
        Vec::new()
    };
    (
        TriMesh {
            vertices,
            normals,
            triangles,
        },
        source,
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::shapes::sphere;

    #[test]
    fn a_fine_sphere_drawn_small_keeps_its_shape_with_few_triangles() {
        let mut m = sphere(10.0, 96);
        m.compute_normals();
        let (c, source) = clustered(&m, 16.0);
        assert!(
            c.triangles.len() * 5 < m.triangles.len(),
            "{} of {}",
            c.triangles.len(),
            m.triangles.len()
        );
        assert_eq!(source.len(), c.vertices.len());
        assert_eq!(c.normals.len(), c.vertices.len());
        // every vertex stays near the sphere, every normal points out
        let cell = 20.0 * 3f64.sqrt() / 16.0;
        for (v, n) in c.vertices.iter().zip(&c.normals) {
            assert!((v.length() - 10.0).abs() < cell, "{}", v.length());
            assert!(n.dot(*v) > 0.0);
        }
        // no triangle with a repeated corner, none twice
        for t in &c.triangles {
            assert!(t[0] != t[1] && t[1] != t[2] && t[0] != t[2]);
        }
        let (lo, hi) = c.bounds().unwrap();
        assert!((hi - lo).length() > 0.8 * 20.0 * 3f64.sqrt());
        // its sources are vertices of the fine mesh in the same cell
        for (k, &s) in source.iter().enumerate() {
            assert!((m.vertices[s as usize] - c.vertices[k]).length() < 2.0 * cell);
        }
        assert!(clustered(&TriMesh::default(), 16.0).0.triangles.is_empty());
    }
}
