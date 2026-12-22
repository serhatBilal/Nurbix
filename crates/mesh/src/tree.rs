//! Rays through a mesh and the nearest triangles to a point, by a tree of boxes: quick also
//! where the point is far off (a search over a grid of cells is not).

use crate::deviation::closest_on_triangle;
use crate::render::{Bvh, Tri};
use crate::TriMesh;
use nurbix_nurbs::Vec3;

pub struct Tree(Bvh);

impl Tree {
    pub fn new(m: &TriMesh) -> Tree {
        let tris = (0..m.triangles.len()).map(|t| Tri {
            v: m.triangle_vertices(t),
            n: None,
            obj: t as u32,
        });
        Tree(Bvh::new(tris.collect()))
    }

    /// The first triangle the ray from `o` along the unit `d` meets, nearer than `far`: how
    /// far off, and its number.
    pub fn first(&self, o: Vec3, d: Vec3, far: f64) -> Option<(f64, usize)> {
        let (t, k, ..) = self.0.hit(o, d, far)?;
        Some((t, self.0.tris[k].obj as usize))
    }

    /// The triangles no farther from `p` than the nearest one and `slack`, none beyond
    /// `within`: how far off, the triangle's number, its point nearest to `p`. The nearest
    /// first.
    pub fn near(&self, p: Vec3, slack: f64, within: f64) -> Vec<(f64, usize, Vec3)> {
        let mut out: Vec<(f64, usize, Vec3)> = Vec::new();
        let mut reach = within;
        let mut stack = vec![(0.0, 0u32)];
        if self.0.nodes.is_empty() {
            return out;
        }
        while let Some((off, i)) = stack.pop() {
            if off > reach {
                continue;
            }
            let n = &self.0.nodes[i as usize];
            if n.count & 0x8000_0000 != 0 {
                let (l, r) = (n.left, n.count & 0x7fff_ffff);
                let to = |k: u32| self.0.nodes[k as usize].bound.off(p);
                let (dl, dr) = (to(l), to(r));
                // (the nearer one is looked into first)
                if dl < dr {
                    stack.extend([(dr, r), (dl, l)]);
                } else {
                    stack.extend([(dl, l), (dr, r)]);
                }
                continue;
            }
            for t in &self.0.tris[n.left as usize..(n.left + n.count) as usize] {
                let (q, _) = closest_on_triangle(p, t.v[0], t.v[1], t.v[2]);
                let d = (p - q).length();
                if d <= reach {
                    reach = reach.min(d + slack);
                    out.push((d, t.obj as usize, q));
                }
            }
        }
        out.retain(|x| x.0 <= reach);
        out.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
        out
    }

    /// Whether `p` is inside the closed mesh (odd crossings on most of three skew rays).
    pub fn inside(&self, p: Vec3) -> bool {
        let rays = [
            Vec3::new(0.5773, 0.5774, 0.5776),
            Vec3::new(-0.6123, 0.3122, 0.7263),
            Vec3::new(0.2871, -0.8136, 0.5054),
        ];
        let odd = |d: &Vec3| {
            let d = *d * (1.0 / d.length());
            let (mut o, mut n) = (p, 0);
            while let Some((t, _)) = self.first(o, d, f64::MAX) {
                n += 1;
                o += d * (t * (1.0 + 1e-12) + 1e-9);
                if n > 100_000 {
                    break;
                }
            }
            n % 2 == 1
        };
        rays.iter().filter(|d| odd(d)).count() >= 2
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_nearest_triangles_and_the_first_on_a_ray_are_those_of_a_plain_search() {
        // a bumpy sheet
        let n = 24;
        let mut m = TriMesh::default();
        for j in 0..=n {
            for i in 0..=n {
                let (x, y) = (i as f64, j as f64);
                m.vertices
                    .push(Vec3::new(x, y, (x * 0.7).sin() + (y * 0.9).cos()));
            }
        }
        let at = |i: usize, j: usize| (j * (n + 1) + i) as u32;
        for j in 0..n {
            for i in 0..n {
                m.triangles.push([at(i, j), at(i + 1, j), at(i + 1, j + 1)]);
                m.triangles.push([at(i, j), at(i + 1, j + 1), at(i, j + 1)]);
            }
        }
        let tree = Tree::new(&m);
        for k in 0..200 {
            let f = |a: f64| (k as f64 * a).sin() * 0.5 + 0.5;
            let p = Vec3::new(
                f(1.3) * 60.0 - 20.0,
                f(2.1) * 60.0 - 20.0,
                f(0.7) * 40.0 - 20.0,
            );
            let plain = (0..m.triangles.len())
                .map(|t| {
                    let [a, b, c] = m.triangle_vertices(t);
                    (closest_on_triangle(p, a, b, c).0 - p).length()
                })
                .fold(f64::MAX, f64::min);
            let near = tree.near(p, 0.5, f64::MAX);
            assert!((near[0].0 - plain).abs() < 1e-12, "{k}");
            assert!(near.iter().all(|x| x.0 <= plain + 0.5));
            assert!(tree.near(p, 0.0, plain * 0.99).is_empty());
            let down = Vec3::new(p.x, p.y, 10.0);
            let hit = tree.first(down, Vec3::new(0.0, 0.0, -1.0), f64::MAX);
            let over = p.x > 0.0 && p.y > 0.0 && p.x < n as f64 && p.y < n as f64;
            assert_eq!(hit.is_some(), over, "{k}");
        }
    }
}
