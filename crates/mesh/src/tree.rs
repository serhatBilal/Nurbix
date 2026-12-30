//! Rays through a mesh and the nearest triangles to a point, by a tree of boxes: quick also
//! where the point is far off (a search over a grid of cells is not).

use crate::deviation::closest_on_triangle;
use crate::render::{Bvh, Tri};
use crate::TriMesh;
use nurbix_nurbs::Vec3;

pub struct Tree(Bvh, bool);

impl Tree {
    pub fn new(m: &TriMesh) -> Tree {
        let tris = (0..m.triangles.len()).map(|t| Tri {
            v: m.triangle_vertices(t),
            n: None,
            obj: t as u32,
        });
        Tree(Bvh::new(tris.collect()), false)
    }

    /// [`Tree::new`] of a solid's skin: where it is closed and its triangles all face out,
    /// [`Tree::side`] is told by the nearest of them.
    pub fn of_solid(m: &TriMesh) -> Tree {
        let mut tree = Tree::new(m);
        // (corners a rounding apart are one)
        let mut one = TriMesh {
            vertices: m.vertices.clone(),
            triangles: m.triangles.clone(),
            ..Default::default()
        };
        let size = m.bounds().map_or(0.0, |(lo, hi)| (hi - lo).length());
        one.weld(1e-7 * size);
        tree.1 = one.is_watertight() && one.signed_volume() > 0.0;
        tree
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
        let mut out = self.about(p, slack, within);
        for x in &mut out {
            x.1 = self.0.tris[x.1].obj as usize;
        }
        out.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
        out
    }

    /// [`Tree::near`] in no order, and with each triangle's place in the tree.
    fn about(&self, p: Vec3, slack: f64, within: f64) -> Vec<(f64, usize, Vec3)> {
        let mut out: Vec<(f64, usize, Vec3)> = Vec::with_capacity(16);
        if self.0.nodes.is_empty() {
            return out;
        }
        let mut reach = within;
        // (how far off each box is, squared; halved at every node, the tree is never deeper than
        // the bits of a triangle's number)
        let mut stack = [(0.0, 0u32); 64];
        let mut left = 1;
        while left > 0 {
            left -= 1;
            let (off, i) = stack[left];
            if off > reach * reach {
                continue;
            }
            let n = &self.0.nodes[i as usize];
            if n.count & 0x8000_0000 != 0 {
                let (l, r) = (n.left, n.count & 0x7fff_ffff);
                let to = |k: u32| self.0.nodes[k as usize].bound.off_squared(p);
                let (dl, dr) = (to(l), to(r));
                // (the nearer one is looked into first)
                (stack[left], stack[left + 1]) = if dl < dr {
                    ((dr, r), (dl, l))
                } else {
                    ((dl, l), (dr, r))
                };
                left += 2;
                continue;
            }
            for k in n.left as usize..(n.left + n.count) as usize {
                let v = &self.0.tris[k].v;
                let (q, _) = closest_on_triangle(p, v[0], v[1], v[2]);
                let d = (p - q).length();
                if d <= reach {
                    reach = reach.min(d + slack);
                    if out.len() == out.capacity() {
                        out.retain(|x| x.0 <= reach);
                    }
                    out.push((d, k, q));
                }
            }
        }
        out.retain(|x| x.0 <= reach);
        out
    }

    /// Whether `p` is inside the closed mesh (odd crossings on most of three skew rays).
    pub fn inside(&self, p: Vec3) -> bool {
        let rays = [
            Vec3::new(0.5773, 0.5774, 0.5776),
            Vec3::new(-0.6123, 0.3122, 0.7263),
            Vec3::new(0.2871, -0.8136, 0.5054),
        ];
        let mut met = Vec::new();
        let mut odd = |d: Vec3| {
            let d = d * (1.0 / d.length());
            met.clear();
            self.0.crossings(p, d, &mut met);
            met.sort_by(f64::total_cmp);
            // (two triangles met in the edge they share are one crossing)
            let (mut n, mut last) = (0, f64::MIN);
            for t in &met {
                if n == 0 || *t > last * (1.0 + 1e-12) + 2e-9 {
                    n += 1;
                    last = *t;
                }
            }
            n % 2 == 1
        };
        let (a, b) = (odd(rays[0]), odd(rays[1]));
        if a == b {
            a
        } else {
            odd(rays[2])
        }
    }
}

impl Tree {
    /// Whether `p` is inside the closed mesh, and how far its skin is from it: told by the
    /// triangles nearest to `p` where all of them show it the same side (in a tree made by
    /// [`Tree::of_solid`]), else by [`Tree::inside`].
    pub fn side(&self, p: Vec3) -> (bool, f64) {
        let Some(root) = self.0.nodes.first() else {
            return (false, f64::MAX);
        };
        let slack = 1e-9 * (root.bound.hi - root.bound.lo).length();
        let near = self.about(p, slack, f64::MAX);
        let off = near.iter().fold(f64::MAX, |m, x| m.min(x.0));
        let (mut out, mut within) = (0, 0);
        for (_, k, q) in &near {
            let [a, b, c] = self.0.tris[*k].v;
            let n = (b - a).cross(c - a);
            let h = (p - *q).dot(n);
            // (a triangle seen nearly from its edge, or one with no width, tells nothing)
            let sure = 1e-3 * n.length() * off;
            out += usize::from(h > sure);
            within += usize::from(h < -sure);
        }
        let told = self.1 && off > 1e3 * slack && (out == near.len() || within == near.len());
        (if told { within > 0 } else { self.inside(p) }, off)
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

    #[test]
    fn the_nearest_triangles_tell_the_side_the_rays_tell() {
        use crate::{corefine::boolean, csg::BoolOp};
        // a block with a ball taken out of a corner, and a slot that leaves a thin wall
        let at = |mut m: TriMesh, x: f64, y: f64, z: f64| {
            (m.vertices.iter_mut()).for_each(|v| *v += Vec3::new(x, y, z));
            m
        };
        let block = crate::shapes::cuboid(20.0, 12.0, 8.0);
        let ball = at(crate::shapes::sphere(5.0, 24), 19.013, 11.027, 7.031);
        let slot = at(crate::shapes::cuboid(12.0, 5.0, 9.0), 2.013, 0.317, 3.111);
        let m = boolean(&block, &ball, BoolOp::Subtract).unwrap();
        let m = boolean(&m, &slot, BoolOp::Subtract).unwrap();
        let tree = Tree::of_solid(&m);
        assert!(tree.1);
        let (mut inside, mut far) = (0, 0);
        for k in 0..6000 {
            let f = |a: f64| (k as f64 * a).sin() * 0.5 + 0.5;
            let p = Vec3::new(
                f(1.3) * 24.0 - 2.0,
                f(2.1) * 16.0 - 2.0,
                f(0.7) * 12.0 - 2.0,
            );
            let (within, off) = tree.side(p);
            assert!((off - tree.near(p, 0.0, f64::MAX)[0].0).abs() < 1e-12);
            if off > 1e-6 {
                assert_eq!(within, tree.inside(p), "{p:?}");
                far += 1;
                inside += usize::from(within);
            }
        }
        assert!(
            far > 5900 && inside > 500 && inside < 5500,
            "{far} {inside}"
        );
    }
}
