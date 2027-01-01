//! Normals to shade a mesh by that was cut out of others: smooth but for its sharp edges.

use crate::TriMesh;
use nurbix_nurbs::Vec3;

impl TriMesh {
    /// The mesh with normals to shade it by: smooth where its triangles meet at less than
    /// `angle_deg`, each side of a sharper edge with points of its own. The triangles stay in
    /// their order; the points of this mesh are taken to be welded.
    pub fn shaded(&self, angle_deg: f64) -> TriMesh {
        let most = angle_deg.to_radians().cos();
        let normals: Vec<Vec3> = (self.triangles.iter())
            .map(|t| {
                let [a, b, c] = t.map(|i| self.vertices[i as usize]);
                (b - a).cross(c - a)
            })
            .collect();
        let unit: Vec<Vec3> = normals
            .iter()
            .map(|n| *n / n.length().max(f64::MIN_POSITIVE))
            .collect();
        // the corners at each point, one after the other
        let mut from = vec![0u32; self.vertices.len() + 1];
        for i in self.triangles.iter().flatten() {
            from[*i as usize + 1] += 1;
        }
        for i in 1..from.len() {
            from[i] += from[i - 1];
        }
        let mut corners = vec![(0u32, 0u8); 3 * self.triangles.len()];
        let mut next = from.clone();
        for (t, tri) in self.triangles.iter().enumerate() {
            for (k, i) in tri.iter().enumerate() {
                let at = &mut next[*i as usize];
                corners[*at as usize] = (t as u32, k as u8);
                *at += 1;
            }
        }
        let mut out = TriMesh {
            triangles: self.triangles.clone(),
            ..TriMesh::default()
        };
        let mut own: Vec<(Vec3, u32)> = Vec::new();
        for (i, p) in self.vertices.iter().enumerate() {
            own.clear();
            let here = &corners[from[i] as usize..from[i + 1] as usize];
            for (t, k) in here {
                let mine = unit[*t as usize];
                let like = (here.iter()).filter(|o| unit[o.0 as usize].dot(mine) >= most);
                let sum = like.fold(Vec3::ZERO, |s, o| s + normals[o.0 as usize]);
                let n = match sum.length() {
                    l if l > 0.0 => sum / l,
                    _ => mine,
                };
                let known = own.iter().find(|o| (o.0 - n).length() < 1e-3);
                let at = known.map_or(out.vertices.len() as u32, |o| o.1);
                if known.is_none() {
                    out.vertices.push(*p);
                    out.normals.push(n);
                    own.push((n, at));
                }
                out.triangles[*t as usize][*k as usize] = at;
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use crate::shapes;

    #[test]
    fn sharp_edges_stay_sharp() {
        let mut cube = shapes::cuboid(2.0, 3.0, 4.0);
        cube.weld(1e-9);
        assert_eq!(cube.vertices.len(), 8);
        let m = cube.shaded(30.0);
        assert_eq!((m.vertices.len(), m.normals.len()), (24, 24));
        for (t, tri) in m.triangles.iter().enumerate() {
            let n = m.face_normal(t).unwrap();
            assert!(tri
                .iter()
                .all(|i| (m.normals[*i as usize] - n).length() < 1e-12));
            let same = |i: u32, j: u32| m.vertices[i as usize] == cube.vertices[j as usize];
            assert!((0..3).all(|k| same(tri[k], cube.triangles[t][k])));
        }
        assert_eq!(cube.shaded(120.0).vertices.len(), 8);
    }
}
