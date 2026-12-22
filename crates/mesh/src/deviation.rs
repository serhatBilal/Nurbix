//! How far measured points (a scan, a mesh) lie from a reference part: each point's signed
//! distance to the part's surface (positive outside, negative inside), and a summary (the
//! range, mean, RMS, how many within a tolerance), for a colour map as FreeCAD's Inspection
//! workbench draws one.
//!
//! The nearest point on the reference mesh is searched over a grid of its triangles, ring by
//! ring out from the point's cell. The sign is taken from the angle-weighted pseudo-normal
//! of the nearest feature (the triangle's normal inside it, the mean of the two triangles'
//! along an edge, the angle-weighted mean round a corner; J. A. Bærentzen and H. Aanæs, 2005),
//! which tells inside from outside wherever the nearest point falls.

use crate::TriMesh;
use nurbix_nurbs::Vec3;
use std::collections::HashMap;

/// A summary of distances.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Summary {
    pub count: usize,
    pub min: f64,
    pub max: f64,
    pub mean: f64,
    pub rms: f64,
    /// How many are within the tolerance either way.
    pub within: usize,
}

/// The nearest-point search over a closed reference mesh.
pub struct Reference {
    m: TriMesh,
    tri_n: Vec<Vec3>,
    /// Pseudo-normals of each vertex and of each edge (by its ordered pair).
    vert_n: Vec<Vec3>,
    edge_n: HashMap<(u32, u32), Vec3>,
    lo: Vec3,
    cell: f64,
    dims: [i64; 3],
    grid: HashMap<[i64; 3], Vec<u32>>,
}

/// The nearest point on triangle `t` to `p`, and which feature of it is nearest: 0 inside,
/// 1–3 an edge (from corner k − 1 to k), 4–6 a corner (k − 4).
pub fn closest_on_triangle(p: Vec3, a: Vec3, b: Vec3, c: Vec3) -> (Vec3, u8) {
    // Ericson, Real-Time Collision Detection, 5.1.5
    let (ab, ac, ap) = (b - a, c - a, p - a);
    let (d1, d2) = (ab.dot(ap), ac.dot(ap));
    if d1 <= 0.0 && d2 <= 0.0 {
        return (a, 4);
    }
    let bp = p - b;
    let (d3, d4) = (ab.dot(bp), ac.dot(bp));
    if d3 >= 0.0 && d4 <= d3 {
        return (b, 5);
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let v = d1 / (d1 - d3);
        return (a + ab * v, 1);
    }
    let cp = p - c;
    let (d5, d6) = (ab.dot(cp), ac.dot(cp));
    if d6 >= 0.0 && d5 <= d6 {
        return (c, 6);
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let w = d2 / (d2 - d6);
        return (a + ac * w, 3);
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return (b + (c - b) * w, 2);
    }
    let denom = 1.0 / (va + vb + vc);
    let (v, w) = (vb * denom, vc * denom);
    (a + ab * v + ac * w, 0)
}

impl Reference {
    /// The search over `m` (closed, its triangles outward; welded).
    pub fn new(m: &TriMesh) -> Reference {
        let m = m.clone();
        let nv = m.vertices.len();
        let mut tri_n = Vec::with_capacity(m.triangles.len());
        let mut vert_n = vec![Vec3::ZERO; nv];
        let mut edge_n: HashMap<(u32, u32), Vec3> = HashMap::new();
        for t in &m.triangles {
            let [a, b, c] = t.map(|i| m.vertices[i as usize]);
            let n = (b - a).cross(c - a);
            let n = n * (1.0 / n.length().max(1e-300));
            tri_n.push(n);
            // the angle each corner makes, for its weight
            let p = [a, b, c];
            for k in 0..3 {
                let (u, w) = (p[(k + 1) % 3] - p[k], p[(k + 2) % 3] - p[k]);
                let ang = (u.dot(w) / (u.length() * w.length()).max(1e-300))
                    .clamp(-1.0, 1.0)
                    .acos();
                vert_n[t[k] as usize] += n * ang;
                let (i, j) = (t[k], t[(k + 1) % 3]);
                *edge_n.entry((i.min(j), i.max(j))).or_insert(Vec3::ZERO) += n;
            }
        }
        let (lo, hi) = m.bounds().unwrap_or((Vec3::ZERO, Vec3::new(1.0, 1.0, 1.0)));
        let ext = hi - lo;
        let k = (m.triangles.len() as f64).cbrt().ceil().clamp(1.0, 200.0);
        let cell = (ext.x.max(ext.y).max(ext.z) / k).max(1e-9);
        let dims = [
            (ext.x / cell).floor() as i64 + 1,
            (ext.y / cell).floor() as i64 + 1,
            (ext.z / cell).floor() as i64 + 1,
        ];
        let key = |p: Vec3| {
            [
                (((p.x - lo.x) / cell).floor() as i64).clamp(0, dims[0] - 1),
                (((p.y - lo.y) / cell).floor() as i64).clamp(0, dims[1] - 1),
                (((p.z - lo.z) / cell).floor() as i64).clamp(0, dims[2] - 1),
            ]
        };
        let mut grid: HashMap<[i64; 3], Vec<u32>> = HashMap::new();
        for (i, t) in m.triangles.iter().enumerate() {
            let v = t.map(|k| m.vertices[k as usize]);
            let a = key(Vec3::new(
                v[0].x.min(v[1].x).min(v[2].x),
                v[0].y.min(v[1].y).min(v[2].y),
                v[0].z.min(v[1].z).min(v[2].z),
            ));
            let b = key(Vec3::new(
                v[0].x.max(v[1].x).max(v[2].x),
                v[0].y.max(v[1].y).max(v[2].y),
                v[0].z.max(v[1].z).max(v[2].z),
            ));
            for x in a[0]..=b[0] {
                for y in a[1]..=b[1] {
                    for z in a[2]..=b[2] {
                        grid.entry([x, y, z]).or_default().push(i as u32);
                    }
                }
            }
        }
        Reference {
            m,
            tri_n,
            vert_n,
            edge_n,
            lo,
            cell,
            dims,
            grid,
        }
    }

    /// The signed distance from `p` to the surface (positive outside).
    pub fn distance(&self, p: Vec3) -> f64 {
        self.nearest(p).0
    }

    /// Every triangle met over rings of cells out from the one of `p`, until the nearest found
    /// is nearer by `slack` than the next ring can be: `see` is told the distance, the
    /// triangle, its point nearest to `p` and which feature of it that is.
    fn search(&self, p: Vec3, slack: f64, mut see: impl FnMut(f64, u32, Vec3, u8)) {
        nurbix_nurbs::work::checkpoint();
        let c = [
            ((p.x - self.lo.x) / self.cell).floor() as i64,
            ((p.y - self.lo.y) / self.cell).floor() as i64,
            ((p.z - self.lo.z) / self.cell).floor() as i64,
        ];
        let mut least = f64::MAX;
        let reach = self.dims.iter().copied().max().unwrap_or(1)
            + c.iter().map(|v| v.abs()).max().unwrap_or(0);
        for ring in 0..=reach {
            if least < f64::MAX && least + slack < (ring as f64 - 1.0).max(0.0) * self.cell {
                break;
            }
            for x in c[0] - ring..=c[0] + ring {
                for y in c[1] - ring..=c[1] + ring {
                    for z in c[2] - ring..=c[2] + ring {
                        let on_ring = (x - c[0]).abs() == ring
                            || (y - c[1]).abs() == ring
                            || (z - c[2]).abs() == ring;
                        if !on_ring {
                            continue;
                        }
                        let Some(list) = self.grid.get(&[x, y, z]) else {
                            continue;
                        };
                        for &t in list {
                            let tri = self.m.triangles[t as usize];
                            let [a, b, cc] = tri.map(|i| self.m.vertices[i as usize]);
                            let (q, feature) = closest_on_triangle(p, a, b, cc);
                            let d = (p - q).length();
                            least = least.min(d);
                            see(d, t, q, feature);
                        }
                    }
                }
            }
        }
    }

    /// The signed distance from `p` to the surface (positive outside) and the surface's
    /// outward normal (unit) at the nearest point.
    pub fn nearest(&self, p: Vec3) -> (f64, Vec3) {
        let mut best: Option<(f64, u32, Vec3, u8)> = None;
        self.search(p, 0.0, |d, t, q, feature| {
            if best.is_none_or(|b| d < b.0) {
                best = Some((d, t, q, feature));
            }
        });
        let Some((d, t, q, feature)) = best else {
            return (f64::NAN, Vec3::ZERO);
        };
        let tri = self.m.triangles[t as usize];
        let n = match feature {
            0 => self.tri_n[t as usize],
            1..=3 => {
                let k = (feature - 1) as usize;
                let (i, j) = (tri[k], tri[(k + 1) % 3]);
                self.edge_n[&(i.min(j), i.max(j))]
            }
            _ => self.vert_n[tri[(feature - 4) as usize] as usize],
        };
        let n = n * (1.0 / n.length().max(1e-300));
        (if (p - q).dot(n) < 0.0 { -d } else { d }, n)
    }

    /// The triangles no farther from `p` than the nearest one and `slack`, each with its point
    /// nearest to `p`, the nearest first.
    pub fn near(&self, p: Vec3, slack: f64) -> Vec<(u32, Vec3)> {
        let mut seen: Vec<(f64, u32, Vec3)> = Vec::new();
        let mut least = f64::MAX;
        self.search(p, slack, |d, t, q, _| {
            least = least.min(d);
            if d <= least + slack {
                seen.push((d, t, q));
            }
        });
        seen.retain(|s| s.0 <= least + slack);
        seen.sort_by(|x, y| x.0.total_cmp(&y.0).then(x.1.cmp(&y.1)));
        seen.dedup_by_key(|s| s.1);
        seen.into_iter().map(|(_, t, q)| (t, q)).collect()
    }
}

/// The signed distance of each of `points` to `reference` (closed, outward, welded).
pub fn distances(reference: &TriMesh, points: &[Vec3]) -> Vec<f64> {
    use rayon::prelude::*;
    let r = Reference::new(reference);
    points.par_iter().map(|p| r.distance(*p)).collect()
}

/// The signed distance of each of `points` to `reference` (closed, outward, welded) and the
/// reference's outward normal nearest each.
pub fn distances_normals(reference: &TriMesh, points: &[Vec3]) -> (Vec<f64>, Vec<Vec3>) {
    use rayon::prelude::*;
    let r = Reference::new(reference);
    points.par_iter().map(|p| r.nearest(*p)).unzip()
}

/// The summary of `d`, `tol` the tolerance either way.
pub fn summary(d: &[f64], tol: f64) -> Summary {
    let v: Vec<f64> = d.iter().copied().filter(|x| x.is_finite()).collect();
    if v.is_empty() {
        return Summary::default();
    }
    let n = v.len() as f64;
    Summary {
        count: v.len(),
        min: v.iter().copied().fold(f64::MAX, f64::min),
        max: v.iter().copied().fold(f64::MIN, f64::max),
        mean: v.iter().sum::<f64>() / n,
        rms: (v.iter().map(|x| x * x).sum::<f64>() / n).sqrt(),
        within: v.iter().filter(|x| x.abs() <= tol).count(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::shapes::cuboid;

    #[test]
    fn points_about_a_box_are_as_far_as_they_are_and_signed() {
        let mut b = cuboid(10.0, 10.0, 10.0);
        b.weld(1e-9);
        let pts = [
            Vec3::new(5.0, 5.0, 12.0),   // above a face: +2
            Vec3::new(5.0, 5.0, 9.0),    // under it, inside: -1
            Vec3::new(13.0, 14.0, 5.0),  // beyond an edge: √(9 + 16) = 5
            Vec3::new(11.0, 11.0, 11.0), // beyond a corner: √3
            Vec3::new(5.0, 5.0, 5.0),    // the middle: -5
        ];
        let d = distances(&b, &pts);
        let want = [2.0, -1.0, 5.0, 3f64.sqrt(), -5.0];
        for (got, w) in d.iter().zip(want) {
            assert!((got - w).abs() < 1e-9, "{d:?}");
        }
        // the normal nearest the point above the top face is the top's
        let (_, n) = distances_normals(&b, &pts[..1]);
        assert!((n[0] - Vec3::new(0.0, 0.0, 1.0)).length() < 1e-9, "{n:?}");
        let s = summary(&d, 1.5);
        assert_eq!((s.count, s.within), (5, 1));
        assert!((s.max - 5.0).abs() < 1e-9 && (s.min + 5.0).abs() < 1e-9);
    }

    #[test]
    fn a_scan_of_a_ball_against_a_finer_ball() {
        // the reference finely, the "scan" a coarser ball 0.2 larger: about +0.2 everywhere
        let reference = crate::shapes::sphere(10.0, 64);
        let mut scan = crate::shapes::sphere(10.2, 24);
        scan.weld(1e-9);
        let d = distances(&reference, &scan.vertices);
        let s = summary(&d, 0.25);
        assert_eq!(s.within, s.count, "{s:?}");
        assert!((s.mean - 0.2).abs() < 0.03, "{s:?}");
    }
}
