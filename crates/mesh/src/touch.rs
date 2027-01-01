//! Whether two solids run into each other, told by their triangles: quick enough to ask while
//! one of them is being dragged.

use crate::render::{Aabb, Bvh, Tri};
use crate::TriMesh;
use nurbix_nurbs::Vec3;
use std::collections::HashMap;

/// What takes one solid's coordinates into another's: a turn, a scale with it, and a shift.
#[derive(Clone, Copy, Debug)]
pub struct Place {
    pub r: [[f64; 3]; 3],
    pub t: Vec3,
}

impl Place {
    fn dir(&self, p: Vec3) -> Vec3 {
        let row = |k: usize| self.r[k][0] * p.x + self.r[k][1] * p.y + self.r[k][2] * p.z;
        Vec3::new(row(0), row(1), row(2))
    }

    fn point(&self, p: Vec3) -> Vec3 {
        self.dir(p) + self.t
    }

    /// How much larger things get.
    fn scale(&self) -> f64 {
        self.r[0].iter().map(|x| x * x).sum::<f64>().sqrt()
    }

    /// The box round a box taken along.
    fn bound(&self, b: &Aabb) -> Aabb {
        let (mid, half) = ((b.lo + b.hi) * 0.5, (b.hi - b.lo) * 0.5);
        let c = self.point(mid);
        let row = |k: usize| {
            self.r[k][0].abs() * half.x + self.r[k][1].abs() * half.y + self.r[k][2].abs() * half.z
        };
        let h = Vec3::new(row(0), row(1), row(2));
        Aabb {
            lo: c - h,
            hi: c + h,
        }
    }
}

/// Where two skins go through each other.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Crossing {
    pub at: Vec3,
    /// The unit normal of the face met there (of either solid, pointing either way).
    pub normal: Vec3,
}

/// The skin of a solid, in its own coordinates.
pub struct Skin {
    tree: Bvh,
    /// How far each triangle may be from the face it stands for (0: it lies in it).
    sag: Vec<f64>,
    /// The middle of each flat face with its outward normal, for what stands exactly in line:
    /// no edge goes through a face there. None where the skin is not closed.
    probes: Vec<(Vec3, Vec3)>,
}

const LEAF: u32 = 0x8000_0000;
/// So many flat faces are looked at, no more.
const MOST: usize = 256;

impl Skin {
    /// `face` names the face each triangle is of, `sag` how far that may be off.
    pub fn new(m: &TriMesh, face: impl Fn(usize) -> u32, sag: impl Fn(usize) -> f64) -> Skin {
        let n = m.triangles.len();
        let sag: Vec<f64> = (0..n).map(sag).collect();
        let mut best: HashMap<u32, (f64, Vec3, Vec3)> = HashMap::new();
        for t in (0..n).filter(|t| sag[*t] == 0.0) {
            let v = m.triangle_vertices(t);
            let wide = (v[1] - v[0]).cross(v[2] - v[0]);
            let size = wide.length();
            let at = best.entry(face(t)).or_insert((0.0, Vec3::ZERO, Vec3::ZERO));
            if size > at.0 {
                *at = (size, (v[0] + v[1] + v[2]) / 3.0, wide * (1.0 / size));
            }
        }
        // (corners a rounding apart are one)
        let mut one = TriMesh {
            vertices: m.vertices.clone(),
            triangles: m.triangles.clone(),
            ..Default::default()
        };
        let size = m.bounds().map_or(0.0, |(lo, hi)| (hi - lo).length());
        one.weld(1e-7 * size);
        let mut probes: Vec<(u32, (f64, Vec3, Vec3))> = match one.is_watertight() {
            true => best.into_iter().filter(|b| b.1 .0 > 0.0).collect(),
            false => Vec::new(),
        };
        let out = if one.signed_volume() < 0.0 { -1.0 } else { 1.0 };
        // (of a mesh of many facets the widest)
        probes.sort_by(|a, b| b.1 .0.total_cmp(&a.1 .0).then(a.0.cmp(&b.0)));
        probes.truncate(MOST);
        let tris = (0..n).map(|t| Tri {
            v: m.triangle_vertices(t),
            n: None,
            obj: t as u32,
        });
        Skin {
            tree: Bvh::new(tris.collect()),
            sag,
            probes: probes.into_iter().map(|p| (p.1 .1, p.1 .2 * out)).collect(),
        }
    }

    /// Whether `p` is in the solid; a closed one.
    fn holds(&self, p: Vec3) -> bool {
        // (ways no edge of a drawn part runs along; where they do not agree it is on the skin)
        let ways = [
            Vec3::new(0.577_31, 0.211_37, 0.788_71),
            Vec3::new(-0.317_93, 0.871_19, -0.374_11),
        ];
        ways.iter().all(|d| {
            let mut hits = Vec::new();
            self.tree.crossings(p, *d, &mut hits);
            hits.iter().filter(|t| **t > 0.0).count() % 2 == 1
        })
    }

    /// Where the skin `other`, put to `at`, goes through this one by more than `deep` (and what
    /// the triangles are off) to both sides; faces that only touch or slide on each other do
    /// not.
    pub fn crossed(&self, other: &Skin, at: &Place, deep: f64) -> Option<Crossing> {
        let (a, b) = (&self.tree, &other.tree);
        if a.nodes.is_empty() || b.nodes.is_empty() {
            return None;
        }
        let scale = at.scale();
        let mut todo = vec![(0u32, 0u32)];
        while let Some((i, j)) = todo.pop() {
            let (m, n) = (&a.nodes[i as usize], &b.nodes[j as usize]);
            let bound = at.bound(&n.bound);
            if !m.bound.meets(&bound) {
                continue;
            }
            let (whole_m, whole_n) = (m.count & LEAF == 0, n.count & LEAF == 0);
            let size = |b: &Aabb| (b.hi - b.lo).dot(b.hi - b.lo);
            if whole_m && whole_n {
                for tb in &b.tris[n.left as usize..(n.left + n.count) as usize] {
                    let t = tb.v.map(|p| at.point(p));
                    let box_t = Aabb::of(&t);
                    for s in &a.tris[m.left as usize..(m.left + m.count) as usize] {
                        if !Aabb::of(&s.v).meets(&box_t) {
                            continue;
                        }
                        let deep =
                            deep + self.sag[s.obj as usize] + other.sag[tb.obj as usize] * scale;
                        let hit = pierced(&s.v, &t, deep).or_else(|| pierced(&t, &s.v, deep));
                        if hit.is_some() {
                            return hit;
                        }
                    }
                }
            } else if whole_n || (!whole_m && size(&m.bound) >= size(&bound)) {
                todo.extend([(m.left, j), (m.count & !LEAF, j)]);
            } else {
                todo.extend([(i, n.left), (i, n.count & !LEAF)]);
            }
        }
        // what goes in squarely, its sides in line with the other's
        if self.probes.is_empty() || other.probes.is_empty() {
            return None;
        }
        let bound = at.bound(&b.nodes[0].bound);
        let inside = other.probes.iter().find_map(|(p, n)| {
            let n = at.dir(*n) * (1.0 / scale);
            let p = at.point(*p) - n * (2.0 * deep);
            let there = Aabb::of(&[p; 3]).meets(&a.nodes[0].bound) && self.holds(p);
            there.then_some(Crossing { at: p, normal: n })
        });
        inside.or_else(|| {
            self.probes.iter().find_map(|(p, n)| {
                let p = *p - *n * (2.0 * deep);
                if !Aabb::of(&[p; 3]).meets(&bound) {
                    return None;
                }
                // (back into the other's coordinates: a turn's rows are its columns the other
                // way)
                let q = p - at.t;
                let col = |k: usize| at.r[0][k] * q.x + at.r[1][k] * q.y + at.r[2][k] * q.z;
                let q = Vec3::new(col(0), col(1), col(2)) * (1.0 / (scale * scale));
                other.holds(q).then_some(Crossing { at: p, normal: *n })
            })
        })
    }
}

/// Where an edge of `e` goes through the triangle `t`, reaching farther than `deep` to both
/// sides of it.
fn pierced(t: &[Vec3; 3], e: &[Vec3; 3], deep: f64) -> Option<Crossing> {
    let n = (t[1] - t[0]).cross(t[2] - t[0]);
    let long = n.length();
    if long <= 1e-300 {
        return None;
    }
    let n = n * (1.0 / long);
    let d = e.map(|p| (p - t[0]).dot(n));
    for (a, b) in [(0, 1), (1, 2), (2, 0)] {
        if d[a].signum() == d[b].signum() || d[a].abs().min(d[b].abs()) <= deep {
            continue;
        }
        let p = e[a] + (e[b] - e[a]) * (d[a] / (d[a] - d[b]));
        let inside = [(0, 1), (1, 2), (2, 0)].iter().all(|&(i, j)| {
            let side = t[j] - t[i];
            // (by more than a hair: an edge that runs along an edge goes through nothing)
            side.cross(p - t[i]).dot(n) > 1e-6 * deep * side.length()
        });
        if inside {
            return Some(Crossing { at: p, normal: n });
        }
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::shapes::cuboid;

    const HERE: Place = Place {
        r: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
        t: Vec3::ZERO,
    };

    fn skin(x: f64, y: f64, z: f64) -> Skin {
        let m = cuboid(x, y, z);
        // (twelve triangles, two to a side, by the way they look)
        let face = |t: usize| {
            let v = m.triangle_vertices(t);
            let n = (v[1] - v[0]).cross(v[2] - v[0]);
            let way = [n.x, n.y, n.z].map(|x| i32::from(x > 1e-9) - i32::from(x < -1e-9));
            (way[0] * 9 + way[1] * 3 + way[2] + 13) as u32
        };
        Skin::new(&m, face, |_| 0.0)
    }

    fn at(x: f64, y: f64, z: f64) -> Place {
        Place {
            t: Vec3::new(x, y, z),
            ..HERE
        }
    }

    #[test]
    fn blocks_touch_slide_and_run_into_each_other() {
        // (from corner to corner, whatever the cuboid's own place is)
        let (a, b) = (skin(10.0, 10.0, 10.0), skin(4.0, 4.0, 4.0));
        let (la, lb) = (
            cuboid(10.0, 10.0, 10.0).bounds().unwrap().0,
            cuboid(4.0, 4.0, 4.0).bounds().unwrap().0,
        );
        let at = |x: f64, y: f64, z: f64| at(x + la.x - lb.x, y + la.y - lb.y, z + la.z - lb.z);
        // on top, slid about, and apart
        for p in [
            at(3.0, 3.0, 10.0),
            at(8.5, 1.0, 10.0),
            at(3.0, 3.0, 11.0),
            at(-4.0, 0.0, 0.0),
        ] {
            assert!(a.crossed(&b, &p, 1e-3).is_none(), "{p:?}");
        }
        // a hair in is still touching, more is not
        assert!(a.crossed(&b, &at(3.0, 3.0, 9.9995), 1e-3).is_none());
        for p in [at(3.0, 3.0, 9.99), at(8.5, 1.0, 9.0), at(-3.9, 1.0, 1.0)] {
            assert!(a.crossed(&b, &p, 1e-3).is_some(), "{p:?}");
        }
    }

    #[test]
    fn what_stands_in_line_is_not_missed() {
        let (a, b) = (skin(10.0, 10.0, 10.0), skin(10.0, 10.0, 10.0));
        for (x, hits) in [
            (10.0, false),
            (9.999, false),
            (9.9, true),
            (5.0, true),
            (-9.9, true),
        ] {
            let met = a.crossed(&b, &at(x, 0.0, 0.0), 1e-3);
            assert_eq!(met.is_some(), hits, "{x}");
            if let Some(m) = met {
                assert!(m.normal.x.abs() > 0.99, "{m:?}");
            }
        }
        // a slimmer one as high
        let c = skin(10.0, 4.0, 10.0);
        assert!(a.crossed(&c, &at(9.9, 0.0, 0.0), 1e-3).is_some());
        assert!(a.crossed(&c, &at(10.0, 0.0, 0.0), 1e-3).is_none());
    }

    #[test]
    fn a_turned_and_grown_one_reaches_farther() {
        let (a, b) = (skin(10.0, 10.0, 10.0), skin(4.0, 4.0, 4.0));
        let mid = |x: f64, y: f64, z: f64| {
            let (lo, hi) = cuboid(x, y, z).bounds().unwrap();
            (lo + hi) * 0.5
        };
        let (ma, mb) = (mid(10.0, 10.0, 10.0), mid(4.0, 4.0, 4.0));
        let c = std::f64::consts::FRAC_1_SQRT_2;
        for s in [1.0, 2.0] {
            let r = [[c * s, -c * s, 0.0], [c * s, c * s, 0.0], [0.0, 0.0, s]];
            let put = |x: f64| {
                let p = Place { r, t: Vec3::ZERO };
                Place {
                    r,
                    t: ma + Vec3::new(x, 0.0, 0.0) - p.dir(mb),
                }
            };
            let reach = 5.0 + 4.0 * c * s;
            assert!(a.crossed(&b, &put(reach + 0.01), 1e-3).is_none());
            assert!(a.crossed(&b, &put(reach - 0.1), 1e-3).is_some());
        }
    }
}
