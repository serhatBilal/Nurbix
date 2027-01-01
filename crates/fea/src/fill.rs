//! Tetrahedra that fill a closed surface. Its own triangles stay the outside of the mesh, so
//! edges are as sharp and faces as flat as the body's, and small features have small elements
//! beside large ones: the surface's nodes and a graded lattice inside go into a Delaunay
//! mesh; triangles of the surface missing in it are turned or halved until none is; and what is
//! flat among the tetrahedra is turned, eased or drawn together away.

use crate::bvh::Bvh;
use crate::mesh::{tet_volume, OUT_FACES};
use crate::skin::{key, Lines, On, Shape, Skin};
use crate::stuff::TetMesh;
use nurbix_nurbs::Vec3;
use rayon::prelude::*;
use robust::Coord3D;
use std::collections::{HashMap, HashSet};

const NONE: u32 = u32::MAX;

/// A filled surface: its triangles by the nodes of the mesh.
pub struct Filled {
    pub mesh: TetMesh,
    pub skin: Skin,
    lines: Lines,
    shape: Shape,
}

impl Filled {
    /// The faces on both sides of every side of the surface's triangles.
    fn beside(&self) -> HashMap<(u32, u32), [u32; 2]> {
        let mut out: HashMap<(u32, u32), [u32; 2]> = HashMap::new();
        for (t, f) in self.skin.tris.iter().zip(&self.skin.face) {
            for i in 0..3 {
                let both = out.entry(key(t[i], t[(i + 1) % 3])).or_insert([*f; 2]);
                both[1] = *f;
            }
        }
        out
    }

    /// With nodes in the middle of the sides, those outside on the surface.
    pub fn quadratic(&self) -> crate::Tet10Mesh {
        self.quadratic_on(&|_, _| None, 0.0)
    }

    /// [`Filled::quadratic`] with the nodes of the outside put where the body's own faces are,
    /// not the triangles it was given as: `on` tells the point of a face nearest to another,
    /// where it is no further than `reach`.
    pub fn quadratic_on(
        &self,
        on: &(dyn Fn(u32, Vec3) -> Option<Vec3> + Sync),
        reach: f64,
    ) -> crate::Tet10Mesh {
        // (on an edge: on both of its faces)
        let settle = |faces: &[u32], p: Vec3| -> Vec3 {
            let mut q = p;
            for _ in 0..40 {
                let was = q;
                for f in faces {
                    q = on(*f, q).unwrap_or(q);
                }
                if faces.len() < 2 || (q - was).length() < 1e-6 * reach {
                    break;
                }
            }
            if (q - p).length() <= reach {
                q
            } else {
                p
            }
        };
        let beside = self.beside();
        let outer = self.skin.nodes.len() as u32;
        let mut face = vec![0; outer as usize];
        for (t, f) in self.skin.tris.iter().zip(&self.skin.face) {
            t.iter().for_each(|n| face[*n as usize] = *f);
        }
        let mut across = vec![None; outer as usize];
        for (side, both) in &beside {
            if self.lines.has(side.0, side.1) {
                across[side.0 as usize] = Some(*both);
                across[side.1 as usize] = Some(*both);
            }
        }
        let mut mesh = self.mesh.clone();
        if reach > 0.0 {
            let own = self.mesh.nodes[..outer as usize].par_iter().enumerate();
            let put: Vec<Vec3> = own
                .map(|(n, p)| match (self.lines.on[n], across[n]) {
                    (On::Face, _) => settle(&[face[n]], *p),
                    (On::Line, Some([a, b])) if a != b => settle(&[a, b], *p),
                    (On::Line, Some([a, _])) => settle(&[a], *p),
                    _ => *p,
                })
                .collect();
            mesh.nodes[..outer as usize].copy_from_slice(&put);
            // (not where an element would be pressed flat)
            loop {
                let six = |nodes: &[Vec3], t: &[u32; 4]| {
                    let [a, b, c, d] = t.map(|n| nodes[n as usize]);
                    tet_volume(a, b, c, d)
                };
                let flat = |t: &&[u32; 4]| {
                    six(&mesh.nodes, t) < 0.5 * six(&self.mesh.nodes, t)
                        && t.iter()
                            .any(|n| mesh.nodes[*n as usize] != self.mesh.nodes[*n as usize])
                };
                let back: Vec<u32> = (mesh.tets.iter().filter(flat).flatten().copied()).collect();
                if back.is_empty() {
                    break;
                }
                for n in back {
                    mesh.nodes[n as usize] = self.mesh.nodes[n as usize];
                }
            }
        }
        let at = |n: u32| mesh.nodes[n as usize];
        // (a side through a round wall bends as the wall does)
        let through = |a: u32, b: u32| {
            let ends = [a, b]
                .into_iter()
                .filter(|n| self.lines.on[*n as usize] == On::Face);
            let sags: Vec<Vec3> = ends
                .map(|n| self.shape.sag(face[n as usize], at(n), at(b) - at(a)))
                .collect();
            let sum = sags.iter().fold(Vec3::ZERO, |a, b| a + *b);
            (!sags.is_empty()).then(|| (at(a) + at(b)) * 0.5 + sum / sags.len() as f64)
        };
        // the middles of the outside's sides
        let sides: Vec<_> = beside.iter().collect();
        let middles: HashMap<(u32, u32), Vec3> = (sides.par_iter())
            .map(|((a, b), [f, g])| {
                let mid = (at(*a) + at(*b)) * 0.5;
                let line = self.lines.has(*a, *b);
                let near = match line {
                    true => self.shape.on_line(mid),
                    false => self.shape.on_face(*g, mid),
                };
                let put = match reach > 0.0 {
                    true if line && f != g => settle(&[*f, *g], near),
                    true => settle(&[*g], near),
                    false => near,
                };
                ((*a, *b), put)
            })
            .collect();
        crate::Tet10Mesh::bent(&mesh, &|a, b, outside| match outside {
            true => middles.get(&key(a, b)).copied(),
            false if a < outer && b < outer => through(a, b),
            false => None,
        })
    }

    /// The surface's face of each of `outside`, the faces on the outside of the mesh.
    pub fn faces_of(&self, outside: &[crate::BoundaryFace]) -> Vec<u32> {
        let own = self.skin.tris.iter().zip(&self.skin.face);
        let own: HashMap<[u32; 3], u32> = own.map(|(t, f)| (sorted(*t), *f)).collect();
        outside
            .iter()
            .map(|b| own.get(&sorted(b.nodes)).copied().unwrap_or(NONE))
            .collect()
    }
}

/// Fills the closed surface `s` with tetrahedra of about the size `size` gives for each of its
/// faces, at bends down to the share `fine` of it, growing inwards to at most `most`.
pub fn fill(s: &Skin, size: &dyn Fn(u32) -> f64, fine: f64, most: f64) -> Result<Filled, String> {
    let (skin, lines, shape) = crate::skin::even_on(s, size, fine, Some(&walls(s)));
    if skin.tris.is_empty() || !skin.border().is_empty() {
        return Err("the surface is not closed".into());
    }
    let mut own = Surface { skin, lines, shape };
    let inner = lattice(&own.skin, most);
    let count = own.skin.nodes.len();
    let mut net = Net::new(own.skin.nodes.iter().chain(&inner).copied().collect());
    let (outer, whole) = net.recover(&mut own)?;
    let mut body = Body::of(&net, own, count, inner.len(), (&outer, whole))?;
    body.settle(count as u32);
    body.better();
    body.out()
}

/// How far it is from each triangle through the body to the other side.
fn walls(s: &Skin) -> Vec<f64> {
    let all: Vec<[Vec3; 3]> = s
        .tris
        .iter()
        .map(|t| t.map(|n| s.nodes[n as usize]))
        .collect();
    let (lo, hi) = all
        .iter()
        .flatten()
        .fold(([f64::MAX; 3], [f64::MIN; 3]), |(lo, hi), p| {
            let p = [p.x, p.y, p.z];
            (
                std::array::from_fn(|k| lo[k].min(p[k])),
                std::array::from_fn(|k| hi[k].max(p[k])),
            )
        });
    let long = 2.0 * (0..3).map(|k| (hi[k] - lo[k]).powi(2)).sum::<f64>().sqrt();
    let bvh = Bvh::new(all.clone());
    (all.par_iter())
        .map(|[a, b, c]| {
            let n = (*b - *a).cross(*c - *a);
            let mid = (*a + *b + *c) / 3.0;
            let way = n * (-1.0 / n.length().max(1e-300));
            let hits = bvh.crossings(mid, mid + way * long);
            hits.into_iter()
                .map(|t| t * long)
                .find(|d| *d > 1e-7 * long)
                .unwrap_or(f64::MAX)
        })
        .collect()
}

struct Surface {
    skin: Skin,
    lines: Lines,
    shape: Shape,
}

fn sorted(mut t: [u32; 3]) -> [u32; 3] {
    t.sort_unstable();
    t
}

fn c(p: Vec3) -> Coord3D<f64> {
    Coord3D {
        x: p.x,
        y: p.y,
        z: p.z,
    }
}

/// The sign of the volume of `a b c d`, exactly.
fn side(p: [Vec3; 4]) -> f64 {
    -robust::orient3d(c(p[0]), c(p[1]), c(p[2]), c(p[3]))
}

/// Whether `p` is inside the sphere through the corners of `t` (of positive volume), exactly.
fn within(t: [Vec3; 4], p: Vec3) -> bool {
    robust::insphere(c(t[1]), c(t[0]), c(t[2]), c(t[3]), c(p)) > 0.0
}

/// The mean length of the sides at every node.
fn node_sizes(s: &Skin) -> Vec<f64> {
    let mut near = vec![(0.0, 0u32); s.nodes.len()];
    for t in &s.tris {
        for i in 0..3 {
            let (a, b) = (t[i] as usize, t[(i + 1) % 3] as usize);
            let l = (s.nodes[a] - s.nodes[b]).length();
            for n in [a, b] {
                near[n] = (near[n].0 + l, near[n].1 + 1);
            }
        }
    }
    near.into_iter().map(|(l, n)| l / n.max(1) as f64).collect()
}

/// Whether points are inside of closed triangles: by the crossings of three rays.
struct Inside {
    bvh: Bvh,
    long: f64,
}

impl Inside {
    fn new(s: &Skin) -> Inside {
        let bvh = Bvh::new(
            s.tris
                .iter()
                .map(|t| t.map(|n| s.nodes[n as usize]))
                .collect(),
        );
        let (lo, hi) = bounds(&s.nodes);
        Inside {
            bvh,
            long: 4.0 * (hi - lo).length() + 1.0,
        }
    }

    fn has(&self, p: Vec3) -> bool {
        const WAYS: [Vec3; 3] = [
            Vec3::new(0.8017, 0.2673, 0.5345),
            Vec3::new(-0.3713, 0.8291, 0.4179),
            Vec3::new(0.1933, -0.5449, 0.8159),
        ];
        let odd = |w: &&Vec3| self.bvh.crossings(p, p + **w * self.long).len() % 2 == 1;
        WAYS.iter().filter(odd).count() >= 2
    }
}

fn bounds(points: &[Vec3]) -> (Vec3, Vec3) {
    points.iter().fold((points[0], points[0]), |(lo, hi), p| {
        (
            Vec3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z)),
            Vec3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z)),
        )
    })
}

/// A cube of the lattice: its first corner and how wide it is, in the smallest steps.
type Cube = ([i64; 3], i64);

/// Points inside the surface as the corners and middles of cubes, small near small triangles.
fn lattice(s: &Skin, most: f64) -> Vec<Vec3> {
    let node = node_sizes(s);
    let node = |n: u32| node[n as usize];
    let own: Vec<f64> = s
        .tris
        .iter()
        .map(|t| (node(t[0]) + node(t[1]) + node(t[2])) / 3.0)
        .collect();
    let shut = Inside::new(s);
    let bvh = &shut.bvh;
    // (how far the surface is from a point, and the size wanted there)
    let about = |p: Vec3| {
        bvh.nearest(p).map_or((f64::MAX, most), |(q, t)| {
            let far = (q - p).length();
            (far, (own[t as usize] + 0.5 * far).min(most))
        })
    };
    let (lo, hi) = bounds(&s.nodes);
    // cubes of the largest size over the body, each halved while it is too large for its place
    let least = own
        .iter()
        .copied()
        .fold(f64::MAX, f64::min)
        .max(1e-6 * most);
    let deep = ((most * 1.12 / least).log2().ceil()).clamp(0.0, 12.0) as u32;
    let a = most * 1.12;
    let n = [hi.x - lo.x, hi.y - lo.y, hi.z - lo.z].map(|d| (d / a).ceil().max(1.0) as i64);
    let mid = (lo + hi) * 0.5;
    let o = mid - Vec3::new(n[0] as f64, n[1] as f64, n[2] as f64) * (0.5 * a);
    let fine = 1i64 << (deep + 1);
    let unit = a / fine as f64;
    let mut cubes: Vec<([i64; 3], i64)> = Vec::new();
    for x in 0..n[0] {
        for y in 0..n[1] {
            for z in 0..n[2] {
                cubes.push(([x * fine, y * fine, z * fine], fine));
            }
        }
    }
    let at = |k: [i64; 3]| o + Vec3::new(k[0] as f64, k[1] as f64, k[2] as f64) * unit;
    let mut points: HashSet<[i64; 3]> = HashSet::new();
    while !cubes.is_empty() {
        let kept: Vec<(bool, Vec<Cube>, [i64; 3], i64)> = (cubes.par_iter())
            .map(|(k, w)| {
                let m = k.map(|c| c + w / 2);
                let (far, wants) = about(at(m));
                let wide = *w as f64 * unit;
                let half = 0.87 * wide;
                // (as small as wanted anywhere in it, and not all outside)
                let here = (wants - 0.5 * half).max(least).min(wants);
                if *w > 2 && wide > 1.13 * here.max(0.6 * wants) && far < half + 4.0 * wide {
                    let part = |i: i64| {
                        (
                            [
                                k[0] + (i & 1) * w / 2,
                                k[1] + (i >> 1 & 1) * w / 2,
                                k[2] + (i >> 2) * w / 2,
                            ],
                            w / 2,
                        )
                    };
                    return (false, (0..8).map(part).collect(), *k, *w);
                }
                (true, Vec::new(), *k, *w)
            })
            .collect();
        cubes.clear();
        for (leaf, parts, k, w) in kept {
            if !leaf {
                cubes.extend(parts);
                continue;
            }
            points.insert(k.map(|c| c + w / 2));
            for i in 0..8 {
                points.insert([
                    k[0] + (i & 1) * w,
                    k[1] + (i >> 1 & 1) * w,
                    k[2] + (i >> 2) * w,
                ]);
            }
        }
    }
    let mut points: Vec<[i64; 3]> = points.into_iter().collect();
    points.sort_unstable();
    (points.par_iter())
        .map(|k| at(*k))
        .filter(|p| {
            let (far, wants) = about(*p);
            far > 0.6 * wants && shut.has(*p)
        })
        .collect()
}

/// A Delaunay mesh of points, in a tetrahedron far around them.
struct Net {
    at: Vec<Vec3>,
    tets: Vec<[u32; 4]>,
    /// The tetrahedron across the face opposite each corner.
    near: Vec<[u32; 4]>,
    free: Vec<u32>,
    last: u32,
    mark: Vec<u32>,
    stamp: u32,
    /// The first of the four corners far around.
    far: u32,
}

impl Net {
    fn new(points: Vec<Vec3>) -> Net {
        let (lo, hi) = points
            .iter()
            .fold(([f64::MAX; 3], [f64::MIN; 3]), |(lo, hi), p| {
                let p = [p.x, p.y, p.z];
                (
                    std::array::from_fn(|k| lo[k].min(p[k])),
                    std::array::from_fn(|k| hi[k].max(p[k])),
                )
            });
        let mid = Vec3::new(lo[0] + hi[0], lo[1] + hi[1], lo[2] + hi[2]) * 0.5;
        let r = 40.0 * (0..3).map(|k| hi[k] - lo[k]).fold(1e-9, f64::max);
        // in the order of their place, so that each is near the one before
        let cell = |p: Vec3| {
            let k = [p.x - lo[0], p.y - lo[1], p.z - lo[2]].map(|c| (c / r * 40.0 * 1023.0) as u64);
            (0..10).fold(0u64, |a, b| {
                a | (0..3).fold(0, |a, i| a | (k[i] >> b & 1) << (3 * b + i))
            })
        };
        let mut order: Vec<(u64, u32)> =
            points.iter().zip(0..).map(|(p, i)| (cell(*p), i)).collect();
        order.sort_unstable();
        let far = points.len() as u32;
        let mut at = points;
        for w in [
            [1.0, 1.0, 1.0],
            [1.0, -1.0, -1.0],
            [-1.0, 1.0, -1.0],
            [-1.0, -1.0, 1.0],
        ] {
            at.push(mid + Vec3::new(w[0], w[1], w[2]) * r);
        }
        let mut first = [far, far + 1, far + 2, far + 3];
        if side(first.map(|n| at[n as usize])) < 0.0 {
            first.swap(2, 3);
        }
        let mut out = Net {
            at,
            tets: vec![first],
            near: vec![[NONE; 4]],
            free: Vec::new(),
            last: 0,
            mark: vec![0],
            stamp: 0,
            far,
        };
        for (_, i) in order {
            out.insert(i);
        }
        out
    }

    fn corners(&self, t: u32) -> [Vec3; 4] {
        self.tets[t as usize].map(|n| self.at[n as usize])
    }

    /// The tetrahedron `p` is in.
    fn find(&self, p: Vec3) -> u32 {
        let mut t = self.last;
        let mut turn = 0;
        loop {
            let q = self.corners(t);
            let out = (0..4).map(|k| (k + turn) % 4).find(|k| {
                let [a, b, c] = OUT_FACES[*k].map(|i| q[i]);
                side([a, b, c, p]) > 0.0
            });
            match out.map(|k| self.near[t as usize][k]) {
                Some(n) if n != NONE => t = n,
                _ => return t,
            }
            turn = (turn + 1) % 4;
        }
    }

    /// Whether the node was put in; one on another is not.
    fn insert(&mut self, n: u32) -> bool {
        let p = self.at[n as usize];
        let first = self.find(p);
        if self.corners(first).contains(&p) {
            return false;
        }
        self.stamp += 1;
        let stamp = self.stamp;
        self.mark[first as usize] = stamp;
        let mut gone = vec![first];
        // the faces around what goes: their corners, and what is beyond
        let mut round: Vec<([u32; 3], u32, usize)> = Vec::new();
        let mut k = 0;
        while k < gone.len() {
            let t = gone[k];
            k += 1;
            for i in 0..4 {
                let o = self.near[t as usize][i];
                if o != NONE {
                    if self.mark[o as usize] == stamp {
                        continue;
                    }
                    if within(self.corners(o), p) {
                        self.mark[o as usize] = stamp;
                        gone.push(o);
                        continue;
                    }
                }
                let face = OUT_FACES[i].map(|c| self.tets[t as usize][c]);
                let back = match o {
                    NONE => 0,
                    _ => self.near[o as usize]
                        .iter()
                        .position(|x| *x == t)
                        .unwrap_or(0),
                };
                round.push((face, o, back));
            }
        }
        self.free.extend(gone);
        let mut sides: Vec<((u32, u32), u32, usize)> = Vec::with_capacity(3 * round.len());
        for ([a, b, c], o, back) in round {
            let own = [a, c, b, n];
            let t = match self.free.pop() {
                Some(t) => {
                    self.tets[t as usize] = own;
                    t
                }
                None => {
                    self.tets.push(own);
                    self.near.push([NONE; 4]);
                    self.mark.push(0);
                    self.tets.len() as u32 - 1
                }
            };
            self.near[t as usize] = [NONE, NONE, NONE, o];
            self.mark[t as usize] = 0;
            if o != NONE {
                self.near[o as usize][back] = t;
            }
            sides.extend([(key(c, b), t, 0), (key(a, b), t, 1), (key(a, c), t, 2)]);
            self.last = t;
        }
        sides.sort_unstable();
        for w in sides.chunks_exact(2) {
            let ((_, t, i), (_, u, j)) = (w[0], w[1]);
            self.near[t as usize][i] = u;
            self.near[u as usize][j] = t;
        }
        for t in &self.free {
            self.tets[*t as usize][0] = NONE;
        }
        true
    }

    /// The triangles of the surface made faces of the mesh, all but some in places too tight
    /// for it; the mesh's number of every node of the surface, and whether all are.
    fn recover(&mut self, own: &mut Surface) -> Result<(Vec<u32>, bool), String> {
        // (the mesh's number of every node of the surface)
        let mut to: Vec<u32> = (0..own.skin.nodes.len() as u32).collect();
        // how long the sides at every node are: none is halved to less than a third of it
        let mut sizes = node_sizes(&own.skin);
        let first = own.skin.tris.len();
        for round in 0..16 {
            let mut faces: HashSet<[u32; 3]> = HashSet::with_capacity(2 * self.tets.len());
            let mut edges: HashSet<(u32, u32)> = HashSet::with_capacity(2 * self.tets.len());
            for t in self.tets.iter().filter(|t| t[0] != NONE) {
                for f in OUT_FACES {
                    let f = sorted(f.map(|i| t[i]));
                    if f[2] < self.far || f[2] >= self.far + 4 {
                        faces.insert(f);
                    }
                }
                for [a, b] in crate::mesh::EDGES {
                    edges.insert(key(t[a], t[b]));
                }
            }
            let skin = &mut own.skin;
            let here = |t: [u32; 3]| t.map(|n| to[n as usize]);
            let lost: Vec<u32> = (0..skin.tris.len() as u32)
                .filter(|t| !faces.contains(&sorted(here(skin.tris[*t as usize]))))
                .collect();
            if lost.is_empty() {
                return Ok((to, true));
            }
            if round > 2 && lost.len() > first / 8 {
                return Err(
                    "walls of the body lie too near to each other for elements of this size".into(),
                );
            }
            let on = skin.edges();
            let mut done = vec![false; skin.tris.len()];
            let mut halve: Vec<(u32, u32)> = Vec::new();
            let mut any = false;
            for t in lost {
                if done[t as usize] {
                    continue;
                }
                let own_t = skin.tris[t as usize];
                let sides: Vec<(u32, u32)> =
                    (0..3).map(|i| key(own_t[i], own_t[(i + 1) % 3])).collect();
                let has = |e: &(u32, u32)| edges.contains(&key(to[e.0 as usize], to[e.1 as usize]));
                let long =
                    |e: &(u32, u32)| (skin.nodes[e.0 as usize] - skin.nodes[e.1 as usize]).length();
                let missing = sides
                    .iter()
                    .filter(|e| !has(e))
                    .max_by(|a, b| long(a).total_cmp(&long(b)));
                // the other way round, if the mesh has it so
                let mut turned = false;
                for e in &sides {
                    let [p, q] = on[e][..] else { continue };
                    let u = if p == t { q } else { p };
                    if own.lines.has(e.0, e.1) || done[u as usize] {
                        continue;
                    }
                    let Some([m, n]) = skin.turned(t, u, e.0, e.1) else {
                        continue;
                    };
                    if faces.contains(&sorted(here(m))) && faces.contains(&sorted(here(n))) {
                        (skin.tris[t as usize], skin.tris[u as usize]) = (m, n);
                        (done[t as usize], done[u as usize]) = (true, true);
                        (turned, any) = (true, true);
                        break;
                    }
                }
                if turned {
                    continue;
                }
                let Some(e) = missing.or(sides.iter().max_by(|a, b| long(a).total_cmp(&long(b))))
                else {
                    continue;
                };
                if long(e) < sizes[e.0 as usize].min(sizes[e.1 as usize]) / 3.0 {
                    continue;
                }
                if on[e].iter().all(|t| !done[*t as usize]) {
                    on[e].iter().for_each(|t| done[*t as usize] = true);
                    halve.push(*e);
                }
            }
            if halve.is_empty() && !any {
                break;
            }
            for (a, b) in halve {
                let faces = on[&(a, b)];
                // (on the triangles as they are, which do not cross each other; onto the surface
                // it goes later, where there is room)
                let mid = (own.skin.nodes[a as usize] + own.skin.nodes[b as usize]) * 0.5;
                let n = self.at.len() as u32;
                self.at.push(mid);
                if !self.insert(n) {
                    // (a node is there already: the surface touches itself)
                    self.at.pop();
                    continue;
                }
                crate::skin::halve(&mut own.skin, &mut own.lines, (a, b), &faces, mid);
                to.push(n);
                sizes.push(0.5 * (sizes[a as usize] + sizes[b as usize]));
            }
        }
        Ok((to, false))
    }
}

/// 1 for a tetrahedron of even sides, 0 for a flat one, less for one turned inside out.
fn worth(p: [Vec3; 4]) -> f64 {
    let mut l = 0.0;
    for [a, b] in crate::mesh::EDGES {
        let d = p[a] - p[b];
        l += d.dot(d);
    }
    let l = (l / 6.0).sqrt();
    match l > 0.0 {
        true => 6.0 * 2f64.sqrt() * tet_volume(p[0], p[1], p[2], p[3]) / (l * l * l),
        false => 0.0,
    }
}

/// What is inside of the surface, being made better.
struct Body {
    at: Vec<Vec3>,
    tets: Vec<[u32; 4]>,
    worth: Vec<f64>,
    about: Vec<Vec<u32>>,
    /// The nodes of the surface come first.
    outer: u32,
    skin: HashMap<[u32; 3], ([u32; 3], u32)>,
    /// A face each of them is on.
    face: Vec<u32>,
    lines: Lines,
    shape: Shape,
}

impl Body {
    fn of(
        net: &Net,
        own: Surface,
        count: usize,
        inner: usize,
        (to, whole): (&[u32], bool),
    ) -> Result<Body, String> {
        // parts of space the surface divides, and on which side of it each is
        let facing: HashMap<[u32; 3], [u32; 3]> = own
            .skin
            .tris
            .iter()
            .map(|t| t.map(|n| to[n as usize]))
            .map(|t| (sorted(t), t))
            .collect();
        let mut part = vec![NONE; net.tets.len()];
        let mut votes: Vec<[usize; 2]> = Vec::new();
        for first in 0..net.tets.len() {
            if net.tets[first][0] == NONE || part[first] != NONE {
                continue;
            }
            let id = votes.len() as u32;
            votes.push([0; 2]);
            part[first] = id;
            let mut stack = vec![first as u32];
            while let Some(t) = stack.pop() {
                let own = net.tets[t as usize];
                for i in 0..4 {
                    let f = OUT_FACES[i].map(|k| own[k]);
                    if let Some(s) = facing.get(&sorted(f)) {
                        // (the same way round: it looks out of this one as it does out of the body)
                        let j = f.iter().position(|n| *n == s[0]).unwrap_or(0);
                        let same = f[(j + 1) % 3] == s[1];
                        let told = &mut votes[id as usize][same as usize];
                        *told = told.saturating_add(1);
                        continue;
                    }
                    let o = net.near[t as usize][i];
                    if o == NONE {
                        // (the end of space: outside, whatever else is told)
                        votes[id as usize][0] = usize::MAX / 2;
                    } else if part[o as usize] == NONE {
                        part[o as usize] = id;
                        stack.push(o);
                    }
                }
            }
        }
        let mut inside: Vec<bool> = part
            .iter()
            .map(|p| *p != NONE && votes[*p as usize][1] > 0)
            .collect();
        // where triangles are missing, inside and outside are one: each told by itself there
        let mixed = |p: u32| p != NONE && votes[p as usize][0] > 0 && votes[p as usize][1] > 0;
        if !whole {
            let shut = Inside::new(&own.skin);
            (inside.par_iter_mut().enumerate())
                .filter(|(t, _)| mixed(part[*t]))
                .for_each(|(t, on)| {
                    let own = net.tets[t];
                    let far = own.iter().any(|n| (net.far..net.far + 4).contains(n));
                    let p = net.corners(t as u32);
                    *on = !far && shut.has((p[0] + p[1] + p[2] + p[3]) * 0.25);
                });
            // (one that sticks out by three of its faces, or in, is not told by its middle)
            for _ in 0..4 {
                let other: Vec<usize> = (0..net.tets.len())
                    .filter(|t| mixed(part[*t]) && net.tets[*t][0] != NONE)
                    .filter(|t| {
                        let apart = |i: &usize| {
                            let o = net.near[*t][*i];
                            let f = sorted(OUT_FACES[*i].map(|k| net.tets[*t][k]));
                            o != NONE
                                && inside[o as usize] != inside[*t]
                                && !facing.contains_key(&f)
                        };
                        (0..4).filter(apart).count() >= 3
                    })
                    .collect();
                if other.is_empty() {
                    break;
                }
                other.iter().for_each(|t| inside[*t] = !inside[*t]);
            }
        }
        // the surface's nodes first, then those inside
        let outer = to.len() as u32;
        let mut new = vec![NONE; net.at.len()];
        let mut at = Vec::with_capacity(to.len() + inner);
        for (k, n) in to.iter().enumerate() {
            new[*n as usize] = k as u32;
            at.push(net.at[*n as usize]);
        }
        for n in count..count + inner {
            new[n] = at.len() as u32;
            at.push(net.at[n]);
        }
        let mut face = vec![0; to.len()];
        for (t, f) in own.skin.tris.iter().zip(&own.skin.face) {
            t.iter().for_each(|n| face[*n as usize] = *f);
        }
        let mut out = Body {
            about: vec![Vec::new(); at.len()],
            at,
            tets: Vec::new(),
            worth: Vec::new(),
            outer,
            skin: (own.skin.tris.iter().zip(&own.skin.face))
                .map(|(t, f)| (sorted(*t), (*t, *f)))
                .collect(),
            face,
            lines: own.lines,
            shape: own.shape,
        };
        for (t, _) in net.tets.iter().zip(&inside).filter(|t| *t.1) {
            out.put(t.map(|n| new[n as usize]));
        }
        if !whole {
            out.close(net, &inside, &new);
        }
        match out.tets.is_empty() {
            true => Err("the surface has no inside".into()),
            false => Ok(out),
        }
    }

    /// The outside as it is now, where triangles of the surface are missing.
    fn close(&mut self, net: &Net, inside: &[bool], new: &[u32]) {
        let was = std::mem::take(&mut self.skin);
        let mut near: HashMap<u32, Vec<u32>> = HashMap::new();
        for (t, f) in was.values() {
            t.iter().for_each(|n| near.entry(*n).or_default().push(*f));
        }
        for t in (0..net.tets.len()).filter(|t| inside[*t]) {
            for i in 0..4 {
                let o = net.near[t][i];
                if o != NONE && inside[o as usize] {
                    continue;
                }
                let f = OUT_FACES[i].map(|k| new[net.tets[t][k] as usize]);
                // (a new one is of the face most of its corners are on)
                let face = was.get(&sorted(f)).map(|w| w.1).or_else(|| {
                    let all: Vec<u32> = f
                        .iter()
                        .filter_map(|n| near.get(n))
                        .flatten()
                        .copied()
                        .collect();
                    let on = |face: &u32| {
                        f.iter()
                            .filter(|n| near.get(n).is_some_and(|o| o.contains(face)))
                            .count()
                    };
                    all.into_iter().max_by_key(|face| (on(face), *face))
                });
                self.skin.insert(sorted(f), (f, face.unwrap_or(0)));
            }
        }
    }

    fn worth_of(&self, t: [u32; 4]) -> f64 {
        worth(t.map(|n| self.at[n as usize]))
    }

    fn put(&mut self, t: [u32; 4]) {
        let id = self.tets.len() as u32;
        self.tets.push(t);
        self.worth.push(self.worth_of(t));
        t.iter().for_each(|n| self.about[*n as usize].push(id));
    }

    fn drop(&mut self, t: u32) {
        for n in self.tets[t as usize] {
            self.about[n as usize].retain(|x| *x != t);
        }
        self.tets[t as usize] = [NONE; 4];
        self.worth[t as usize] = f64::MAX;
    }

    fn is(&self, t: u32) -> bool {
        self.tets[t as usize][0] != NONE
    }

    /// The tetrahedra round the side `a`–`b` replaced by better ones without it.
    fn side_out(&mut self, a: u32, b: u32) -> bool {
        let own: Vec<u32> = (self.about[a as usize].iter().copied())
            .filter(|t| self.tets[*t as usize].contains(&b))
            .collect();
        let n = own.len();
        if !(3..=9).contains(&n) {
            return false;
        }
        // the ring round it, the way that makes (a, b, one, next) positive
        let mut next: [(u32, u32); 9] = [(NONE, NONE); 9];
        for (k, t) in own.iter().enumerate() {
            let t = self.tets[*t as usize];
            let mut rest = [0; 2];
            let mut m = 0;
            for x in t {
                if x != a && x != b {
                    rest[m] = x;
                    m += 1;
                }
            }
            // even: as (a, b, c, d) is turned into t
            let place = |x: u32| t.iter().position(|y| *y == x).unwrap_or(0);
            let p = [place(a), place(b), place(rest[0]), place(rest[1])];
            let odd = (0..4)
                .flat_map(|i| (i + 1..4).map(move |j| (i, j)))
                .filter(|(i, j)| p[*i] > p[*j])
                .count()
                % 2
                == 1;
            next[k] = if odd {
                (rest[1], rest[0])
            } else {
                (rest[0], rest[1])
            };
        }
        let mut ring = [0u32; 9];
        ring[0] = next[0].0;
        for k in 1..n {
            let Some(e) = next[..n].iter().find(|e| e.0 == ring[k - 1]) else {
                return false;
            };
            ring[k] = e.1;
        }
        if !next[..n].contains(&(ring[n - 1], ring[0])) {
            return false;
        }
        let was = own
            .iter()
            .map(|t| self.worth[*t as usize])
            .fold(f64::MAX, f64::min);
        // the best way to put triangles in the ring
        let mut best = [[(f64::MAX, 0usize); 9]; 9];
        for w in 2..n {
            for i in 0..n - w {
                let j = i + w;
                let mut top = (f64::MIN, 0);
                for k in i + 1..j {
                    let mut v = best[i][k].0.min(best[k][j].0);
                    if v <= top.0.max(was) {
                        continue;
                    }
                    v = v.min(self.worth_of([ring[i], ring[k], ring[j], b]));
                    v = v.min(self.worth_of([ring[i], ring[j], ring[k], a]));
                    if v > top.0 {
                        top = (v, k);
                    }
                }
                best[i][j] = top;
            }
        }
        if best[0][n - 1].0 <= (was + 1e-3).max(1e-6) {
            return false;
        }
        own.iter().for_each(|t| self.drop(*t));
        let mut todo = vec![(0, n - 1)];
        while let Some((i, j)) = todo.pop() {
            if j - i < 2 {
                continue;
            }
            let k = best[i][j].1;
            self.put([ring[i], ring[k], ring[j], b]);
            self.put([ring[i], ring[j], ring[k], a]);
            todo.extend([(i, k), (k, j)]);
        }
        true
    }

    /// The two tetrahedra on a face replaced by three round the line between their tips.
    fn face_out(&mut self, t: u32, i: usize) -> bool {
        let own = self.tets[t as usize];
        let f = OUT_FACES[i].map(|k| own[k]);
        let d = own[i];
        let beyond = (self.about[f[0] as usize].iter())
            .find(|u| **u != t && f.iter().all(|n| self.tets[**u as usize].contains(n)));
        let Some(&u) = beyond else { return false };
        let Some(e) = self.tets[u as usize].into_iter().find(|n| !f.contains(n)) else {
            return false;
        };
        let was = self.worth[t as usize].min(self.worth[u as usize]);
        let new = [[d, e, f[0], f[1]], [d, e, f[1], f[2]], [d, e, f[2], f[0]]];
        let least = new
            .iter()
            .map(|t| self.worth_of(*t))
            .fold(f64::MAX, f64::min);
        if least <= (was + 1e-3).max(1e-6) {
            return false;
        }
        self.drop(t);
        self.drop(u);
        new.into_iter().for_each(|t| self.put(t));
        true
    }

    fn least_about(&self, n: u32, at: Vec3) -> f64 {
        let own = |t: &u32| {
            worth(self.tets[*t as usize].map(|k| if k == n { at } else { self.at[k as usize] }))
        };
        self.about[n as usize]
            .iter()
            .map(own)
            .fold(f64::MAX, f64::min)
    }

    /// Where a node may go nearest to `q`: one of the surface stays on its face or line.
    fn place(&self, n: u32, q: Vec3) -> Vec3 {
        if n >= self.outer {
            return q;
        }
        match self.lines.on[n as usize] {
            On::Face => self.shape.on_face(self.face[n as usize], q),
            On::Line => self.shape.on_line(q),
            On::Corner => self.at[n as usize],
        }
    }

    /// A node moved to where the worst of what is round it is better.
    fn ease(&mut self, n: u32, hard: bool) -> bool {
        let own = &self.about[n as usize];
        if own.is_empty() || n < self.outer && (!hard || self.lines.on[n as usize] == On::Corner) {
            return false;
        }
        let p = self.at[n as usize];
        let mut best = (self.least_about(n, p), p);
        let was = best.0;
        let (mut sum, mut count, mut long) = (Vec3::ZERO, 0.0, 0.0);
        for k in own
            .iter()
            .flat_map(|t| self.tets[*t as usize])
            .filter(|k| *k != n)
        {
            sum += self.at[k as usize];
            long += (self.at[k as usize] - p).length();
            count += 1.0;
        }
        let mid = sum / count;
        for by in [1.0, 0.5] {
            let q = self.place(n, p + (mid - p) * by);
            let v = self.least_about(n, q);
            if v > best.0 {
                best = (v, q);
                break;
            }
        }
        if hard {
            let mut step = 0.15 * long / count;
            let ways = [
                Vec3::new(1.0, 0.0, 0.0),
                Vec3::new(0.0, 1.0, 0.0),
                Vec3::new(0.0, 0.0, 1.0),
            ];
            let mut missed = 0;
            for _ in 0..14 {
                if missed > 3 {
                    break;
                }
                // up the way the worst gets better
                let e = 1e-3 * step;
                let up = ways.map(|w| self.least_about(n, best.1 + w * e) - best.0);
                let g = Vec3::new(up[0], up[1], up[2]);
                let l = g.length();
                let q = if l > 0.0 {
                    best.1 + g * (step / l)
                } else {
                    best.1
                };
                let q = self.place(n, q);
                let v = self.least_about(n, q);
                if v > best.0 {
                    (best, missed) = ((v, q), 0);
                } else {
                    (step, missed) = (0.4 * step, missed + 1);
                }
            }
        }
        if best.0 <= was + 1e-4 {
            return false;
        }
        self.at[n as usize] = best.1;
        for t in self.about[n as usize].clone() {
            self.worth[t as usize] = self.worth_of(self.tets[t as usize]);
        }
        true
    }

    /// A node inside drawn onto one beside it, where that leaves nothing worse.
    fn join(&mut self, n: u32) -> bool {
        if n < self.outer {
            return false;
        }
        let own = self.about[n as usize].clone();
        let was = own
            .iter()
            .map(|t| self.worth[*t as usize])
            .fold(f64::MAX, f64::min);
        let mut beside: Vec<u32> = own
            .iter()
            .flat_map(|t| self.tets[*t as usize])
            .filter(|k| *k != n)
            .collect();
        beside.sort_unstable();
        beside.dedup();
        let mut best = (was + 0.02, NONE);
        for to in beside {
            let left = own
                .iter()
                .filter(|t| !self.tets[**t as usize].contains(&to));
            let mut least = f64::MAX;
            for t in left {
                least = least.min(self.worth_of(self.tets[*t as usize].map(|k| {
                    if k == n {
                        to
                    } else {
                        k
                    }
                })));
                if least <= best.0 {
                    break;
                }
            }
            if least > best.0 && least < f64::MAX {
                best = (least, to);
            }
        }
        let to = best.1;
        if to == NONE {
            return false;
        }
        for t in own {
            let was = self.tets[t as usize];
            self.drop(t);
            if !was.contains(&to) {
                self.put(was.map(|k| if k == n { to } else { k }));
            }
        }
        true
    }

    /// A flat tetrahedron lying on the surface taken off it: the two triangles on it turned.
    fn peel(&mut self, t: u32) -> bool {
        let own = self.tets[t as usize];
        let faces = OUT_FACES.map(|f| f.map(|k| own[k]));
        let on: Vec<usize> = (0..4)
            .filter(|i| self.skin.contains_key(&sorted(faces[*i])))
            .collect();
        let [i, j] = on[..] else { return false };
        // (the faces opposite i and j share the side of the other two)
        let (c, d) = (own[i], own[j]);
        let rest: Vec<u32> = own.iter().copied().filter(|n| *n != c && *n != d).collect();
        let [a, b] = rest[..] else { return false };
        let of = |i: usize| self.skin[&sorted(faces[i])].1;
        if of(i) != of(j) || self.lines.has(a, b) {
            return false;
        }
        let normal = |f: [u32; 3]| {
            let [a, b, c] = f.map(|n| self.at[n as usize]);
            (b - a).cross(c - a)
        };
        let (m, n) = (normal(faces[i]), normal(faces[j]));
        let flat = m.dot(n) / (m.length() * n.length()).max(1e-300);
        if flat
            < if self.worth[t as usize] < 0.05 {
                0.9
            } else {
                0.985
            }
        {
            return false;
        }
        // (the new side must not be on the surface already)
        let beside = |t: &u32| {
            let t = self.tets[*t as usize];
            t.contains(&d)
                && OUT_FACES
                    .iter()
                    .map(|f| f.map(|k| t[k]))
                    .any(|f| f.contains(&c) && f.contains(&d) && self.skin.contains_key(&sorted(f)))
        };
        if self.about[c as usize].iter().any(beside) {
            return false;
        }
        let new: Vec<[u32; 3]> = (0..4)
            .filter(|k| *k != i && *k != j)
            .map(|k| faces[k])
            .map(|[a, b, c]| [a, c, b])
            .collect();
        // (nor may they stand on edge)
        if new
            .iter()
            .any(|f| normal(*f).dot(m + n) <= 0.2 * normal(*f).length() * (m + n).length())
        {
            return false;
        }
        let face = of(i);
        self.skin.remove(&sorted(faces[i]));
        self.skin.remove(&sorted(faces[j]));
        for f in new {
            self.skin.insert(sorted(f), (f, face));
        }
        self.drop(t);
        true
    }

    /// The nodes of the surface from `first` on, put on its flat triangles, moved onto itself.
    fn settle(&mut self, first: u32) {
        for n in first..self.outer {
            let p = self.at[n as usize];
            let q = self.place(n, p);
            let was = self.least_about(n, p);
            let good = [1.0, 0.5].into_iter().map(|by| p + (q - p) * by);
            let to = good
                .into_iter()
                .find(|q| self.least_about(n, *q) > (0.7 * was).clamp(1e-3, 0.2));
            if let Some(to) = to {
                self.at[n as usize] = to;
                for t in self.about[n as usize].clone() {
                    self.worth[t as usize] = self.worth_of(self.tets[t as usize]);
                }
            }
        }
    }

    fn better(&mut self) {
        // (in thin walls none is as good as in the open)
        let mut all: Vec<f64> = self.worth.clone();
        let mid = all.len() / 2;
        let usual = *all.select_nth_unstable_by(mid, f64::total_cmp).1;
        // the nodes something changed about in the last round
        let mut fresh = vec![true; self.at.len()];
        for round in 0..10 {
            let aim = [0.2, 0.3, 0.4, 0.45, 0.45, 0.45, 0.4, 0.4, 0.4, 0.4][round];
            let aim = f64::min(aim, 0.6 * usual);
            let was = std::mem::replace(&mut fresh, vec![false; self.at.len()]);
            let mut did = 0;
            let mut bad: Vec<(f64, u32)> = (self.worth.iter().zip(0..))
                .filter(|(w, _)| **w < aim)
                .map(|(w, t)| (*w, t))
                .collect();
            bad.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
            for (_, t) in bad {
                if !self.is(t) {
                    continue;
                }
                let own = self.tets[t as usize];
                if round > 3 && !own.iter().any(|n| was[*n as usize]) {
                    continue;
                }
                let before = did;
                let sides = crate::mesh::EDGES;
                if self.worth[t as usize] < 0.25 && self.peel(t)
                    || sides.iter().any(|[a, b]| self.side_out(own[*a], own[*b]))
                    || (0..4).any(|i| self.face_out(t, i))
                    || own.iter().any(|n| self.ease(*n, round > 0))
                    || round > 1
                        && self.worth[t as usize] < 0.3
                        && own.iter().any(|n| self.join(*n))
                {
                    did += 1;
                }
                if did > before {
                    own.iter().for_each(|n| fresh[*n as usize] = true);
                }
            }
            if round < 4 {
                for n in self.outer..self.at.len() as u32 {
                    did += self.ease(n, false) as usize;
                }
            }
            if did == 0 {
                break;
            }
        }
    }

    fn out(self) -> Result<Filled, String> {
        let least = self.worth.iter().copied().fold(f64::MAX, f64::min);
        if least <= 1e-4 {
            return Err("some elements came out flat".into());
        }
        // nodes nothing is on dropped, the surface's kept where they are
        let mut new = vec![NONE; self.at.len()];
        let mut nodes = Vec::with_capacity(self.at.len());
        for n in 0..self.at.len() {
            if !self.about[n].is_empty() || n < self.outer as usize {
                new[n] = nodes.len() as u32;
                nodes.push(self.at[n]);
            }
        }
        let tets = self
            .tets
            .iter()
            .filter(|t| t[0] != NONE)
            .map(|t| t.map(|n| new[n as usize]))
            .collect();
        let mut tris: Vec<([u32; 3], u32)> = self.skin.into_values().collect();
        tris.sort_unstable();
        let skin = Skin {
            nodes: nodes[..self.outer as usize].to_vec(),
            face: tris.iter().map(|t| t.1).collect(),
            tris: tris.into_iter().map(|t| t.0).collect(),
            ..Skin::default()
        };
        Ok(Filled {
            mesh: TetMesh { nodes, tets },
            skin,
            lines: self.lines,
            shape: self.shape,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A box with a face for each side.
    fn block(x: f64, y: f64, z: f64) -> Skin {
        let p: Vec<Vec3> = (0..8)
            .map(|i| {
                Vec3::new(
                    (i & 1) as f64 * x,
                    (i >> 1 & 1) as f64 * y,
                    (i >> 2) as f64 * z,
                )
            })
            .collect();
        let quads = [
            [0, 2, 3, 1],
            [4, 5, 7, 6],
            [0, 1, 5, 4],
            [2, 6, 7, 3],
            [0, 4, 6, 2],
            [1, 3, 7, 5],
        ];
        let mut s = Skin {
            nodes: p,
            ..Skin::default()
        };
        for (f, q) in quads.iter().enumerate() {
            s.tris.extend([[q[0], q[1], q[2]], [q[0], q[2], q[3]]]);
            s.face.extend([f as u32; 2]);
        }
        s
    }

    /// A tube along z, or a bar without a bore.
    fn tube(r: f64, bore: f64, h: f64, n: u32) -> Skin {
        let mut s = Skin::default();
        let ring = |s: &mut Skin, r: f64, z: f64| {
            let first = s.nodes.len() as u32;
            for k in 0..n {
                let a = std::f64::consts::TAU * k as f64 / n as f64;
                s.nodes.push(Vec3::new(r * a.cos(), r * a.sin(), z));
            }
            first
        };
        let join = |s: &mut Skin, a: u32, b: u32, f: u32| {
            for k in 0..n {
                let l = (k + 1) % n;
                s.tris
                    .extend([[a + k, a + l, b + l], [a + k, b + l, b + k]]);
                s.face.extend([f; 2]);
            }
        };
        let (a, b) = (ring(&mut s, r, 0.0), ring(&mut s, r, h));
        join(&mut s, a, b, 0);
        if bore > 0.0 {
            let (c, d) = (ring(&mut s, bore, 0.0), ring(&mut s, bore, h));
            join(&mut s, d, c, 1);
            join(&mut s, c, a, 2);
            join(&mut s, b, d, 3);
        } else {
            for (first, z, f) in [(a, 0.0, 2), (b, h, 3)] {
                let m = s.nodes.len() as u32;
                s.nodes.push(Vec3::new(0.0, 0.0, z));
                for k in 0..n {
                    let l = (k + 1) % n;
                    s.tris.push(if f == 2 {
                        [m, first + l, first + k]
                    } else {
                        [m, first + k, first + l]
                    });
                    s.face.push(f);
                }
            }
        }
        s
    }

    fn look(name: &str, s: &Skin, h: f64) -> Filled {
        let t = std::time::Instant::now();
        let f = fill(s, &|_| h, crate::skin::FINE, h).unwrap_or_else(|e| panic!("{name}: {e}"));
        let q: Vec<f64> = f
            .mesh
            .tets
            .iter()
            .map(|t| worth(t.map(|n| f.mesh.nodes[n as usize])))
            .collect();
        let least = q.iter().copied().fold(1.0, f64::min);
        let mean = q.iter().sum::<f64>() / q.len() as f64;
        let low = q.iter().filter(|q| **q < 0.3).count();
        let (a, b) = f.mesh.dihedral_range();
        eprintln!(
            "{name}: {} nodes {} tets, worth least {least:.3} mean {mean:.3}, {low} under 0.3, angles {a:.1}..{b:.1}, {:.2} s",
            f.mesh.nodes.len(),
            q.len(),
            t.elapsed().as_secs_f64()
        );
        assert!(f.mesh.conforming(), "{name}");
        assert_eq!(f.mesh.boundary().len(), f.skin.tris.len(), "{name}");
        assert!(
            f.faces_of(&f.mesh.boundary()).iter().all(|f| *f != NONE),
            "{name}"
        );
        assert!(least > 0.3 * mean, "{name}: {least}");
        f
    }

    #[test]
    fn a_block_is_filled_to_its_edges() {
        for (d, h) in [
            ([100.0, 20.0, 10.0], 5.0),
            ([100.0, 20.0, 10.0], 3.0),
            ([30.0, 30.0, 30.0], 2.0),
            ([60.0, 40.0, 1.0], 4.0),
        ] {
            let f = look("block", &block(d[0], d[1], d[2]), h);
            let v = d[0] * d[1] * d[2];
            assert!((f.mesh.volume() - v).abs() < 1e-9 * v);
        }
    }

    #[test]
    fn round_and_hollow_ones_are_filled() {
        for (r, bore, h, size) in [
            (10.0, 0.0, 40.0, 3.0),
            (10.0, 6.0, 40.0, 2.0),
            (20.0, 19.0, 60.0, 4.0),
            (50.0, 1.0, 10.0, 5.0),
            (5.0, 4.8, 200.0, 4.0),
        ] {
            let s = tube(r, bore, h, 96);
            let f = look(&format!("tube {r} {bore}"), &s, size);
            let area = 48.0 * (std::f64::consts::TAU / 96.0).sin() * (r * r - bore * bore);
            let v = f.quadratic().volume();
            assert!((v - area * h).abs() < 4e-3 * area * h, "{v} {}", area * h);
        }
        // a void inside stays one
        let mut s = block(30.0, 30.0, 30.0);
        let inner = block(10.0, 10.0, 10.0);
        s.nodes
            .extend(inner.nodes.iter().map(|p| *p + Vec3::new(10.0, 10.0, 10.0)));
        s.tris
            .extend(inner.tris.iter().map(|t| [t[0] + 8, t[2] + 8, t[1] + 8]));
        s.face.extend(inner.face.iter().map(|f| f + 6));
        let f = look("void", &s, 4.0);
        assert!((f.mesh.volume() - 26_000.0).abs() < 1e-6);
    }

    /// A tube 10 outside, 5 inside, held between two walls, 30 of pressure in it, given as so
    /// many `sides` and (`exact`) meshed as the round one it is: the least, usual and most pull
    /// round the bore's skin.
    fn pulled(sides: u32, size: f64, exact: bool) -> [f64; 3] {
        let s = tube(10.0, 5.0, 8.0, sides);
        let f = fill(&s, &|_| size, crate::skin::FINE, size).unwrap();
        let round = |face: u32, p: Vec3| {
            let r = [10.0, 5.0].get(face as usize)? / p.x.hypot(p.y);
            Some(Vec3::new(p.x * r, p.y * r, p.z))
        };
        let mesh = match exact {
            true => f.quadratic_on(&round, 0.1),
            false => f.quadratic(),
        };
        let outside = f.mesh.boundary();
        let face_of = f.faces_of(&outside);
        let on = |k: u32| -> Vec<crate::BoundaryFace> {
            outside
                .iter()
                .zip(&face_of)
                .filter(|f| *f.1 == k)
                .map(|f| *f.0)
                .collect()
        };
        let nodes = |k: u32| {
            let mut all: Vec<u32> = on(k)
                .iter()
                .flat_map(|b| crate::solve::face_six(&mesh, b))
                .collect();
            all.sort_unstable();
            all.dedup();
            all
        };
        let mut slides: Vec<(u32, Vec3)> = Vec::new();
        for k in [2, 3] {
            slides.extend(nodes(k).into_iter().map(|n| (n, Vec3::new(0.0, 0.0, 1.0))));
        }
        // (and it neither goes nor turns, by three nodes of the outer edge)
        let (x, y) = (Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 1.0, 0.0));
        for (way, up) in [(x, y), (x * -1.0, y), (y, x)] {
            let far = |n: &u32| (mesh.nodes[*n as usize] - way * 10.0).length();
            let n = nodes(0)
                .into_iter()
                .min_by(|a, b| far(a).total_cmp(&far(b)))
                .unwrap();
            assert!(far(&n) < 1.2);
            slides.push((n, up));
        }
        let p = crate::Problem {
            mesh: &mesh,
            material: crate::Material {
                young: 210e3,
                poisson: 0.3,
                density: 7.85e-9,
            },
            fixed: Vec::new(),
            slides,
            loads: vec![(on(1), crate::Load::Pressure(30.0))],
            bulk: Default::default(),
        };
        let out = crate::solve(&p, 1e-9).unwrap();
        let bore = nodes(1);
        let hoop = bore.iter().map(|n| {
            let q = mesh.nodes[*n as usize];
            let r = q.x.hypot(q.y);
            let (c, s) = (-q.y / r, q.x / r);
            let t = out.stress[*n as usize];
            t[0] * c * c + t[1] * s * s + 2.0 * t[3] * s * c
        });
        assert!(out.iterations < 60, "{} steps", out.iterations);
        let hoop: Vec<f64> = hoop.collect();
        let end = |to: fn(f64, f64) -> f64| hoop.iter().copied().reduce(to).unwrap();
        let usual = hoop.iter().sum::<f64>() / hoop.len() as f64;
        [end(f64::min), usual, end(f64::max)]
    }

    #[test]
    fn a_tube_under_pressure_is_as_lame_has_it() {
        // the bore's skin is pulled round it by p (b² + a²) / (b² - a²)
        let [_, usual, _] = pulled(160, 2.0, false);
        assert!((usual - 50.0).abs() < 1.0, "{usual}");
    }

    #[test]
    fn a_round_wall_is_meshed_as_round_as_it_is() {
        // everywhere, though the body was given by flat triangles a hundredth off
        let [least, usual, most] = pulled(48, 1.0, true);
        println!("{least} {usual} {most}, flat {:?}", pulled(48, 1.0, false));
        assert!((usual - 50.0).abs() < 0.2, "{usual}");
        assert!(least > 49.0 && most < 51.0, "{least} {most}");
    }
}
