//! Cages of freeform bodies (see [`crate::subd`]): those to begin with, and what is done to
//! them: faces drawn out, rings of edges put in, holes closed, faces joined by tubes.

use crate::subd::{pair, Cage, Sides};
use crate::topo::Part;
use crate::{Curve, Surface};
use nurbix_nurbs::Vec3;
use std::collections::{BTreeMap, BTreeSet, HashMap};

/// An edge of a cage by its two points, the lower one first.
pub type Side = [u32; 2];

/// What is done to points of a cage at a pull.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Pull {
    Move(Vec3),
    /// By an angle about a unit axis.
    Turn(Vec3, f64),
    Scale([f64; 3]),
}

impl Pull {
    /// Where the point `p` goes, turned and scaled about `c`.
    pub fn on(self, p: Vec3, c: Vec3) -> Vec3 {
        match self {
            Pull::Move(d) => p + d,
            Pull::Turn(a, by) => {
                let (d, (s, k)) = (p - c, by.sin_cos());
                c + d * k + a.cross(d) * s + a * (a.dot(d) * (1.0 - k))
            }
            Pull::Scale(k) => {
                let d = p - c;
                c + Vec3::new(d.x * k[0], d.y * k[1], d.z * k[2])
            }
        }
    }
}

/// The planes through the origin a point is mirrored in, and the number of each point's image.
pub type Across = ([bool; 3], Vec<Option<u32>>);

impl Cage {
    fn at(&self, p: u32) -> Vec3 {
        self.points[p as usize]
    }

    /// A sheet of points in rows, `[i][j]`, closed into a tube (round i) or a ring where asked.
    fn grid(points: Vec<Vec3>, n: [usize; 2], round: [bool; 2]) -> Cage {
        let rows = n.map(|n| n.max(1));
        let many = [0, 1].map(|k| rows[k] + usize::from(!round[k]));
        let at = |i: usize, j: usize| (i % many[0] * many[1] + j % many[1]) as u32;
        let faces = (0..rows[0]).flat_map(|i| {
            (0..rows[1]).map(move |j| vec![at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1)])
        });
        Cage {
            faces: faces.collect(),
            points,
            ..Cage::default()
        }
    }

    /// A flat sheet in the plane z = 0 about the origin.
    pub fn sheet(size: [f64; 2], n: [usize; 2]) -> Cage {
        let n = n.map(|n| n.max(1));
        let part = |k: usize, i: usize| size[k] * (i as f64 / n[k] as f64 - 0.5);
        let points = (0..=n[0])
            .flat_map(|i| (0..=n[1]).map(move |j| Vec3::new(part(0, i), part(1, j), 0.0)));
        Cage::grid(points.collect(), n, [false; 2])
    }

    /// A box about the origin, its faces parted `n` times along x, y and z.
    pub fn block(size: [f64; 3], n: [usize; 3]) -> Cage {
        let n = n.map(|n| n.max(1));
        let mut out = Cage::default();
        let mut known: HashMap<[usize; 3], u32> = HashMap::new();
        // (each pair of sides: the way they look and the two ways along them)
        for (w, u, v) in [(0, 1, 2), (1, 2, 0), (2, 0, 1)] {
            for end in [0, n[w]] {
                for i in 0..n[u] {
                    for j in 0..n[v] {
                        let mut c: Vec<u32> = [(0, 0), (1, 0), (1, 1), (0, 1)]
                            .map(|(a, b)| {
                                let mut k = [0; 3];
                                (k[w], k[u], k[v]) = (end, i + a, j + b);
                                *known.entry(k).or_insert_with(|| {
                                    let p: [f64; 3] = std::array::from_fn(|d| {
                                        size[d] * (k[d] as f64 / n[d] as f64 - 0.5)
                                    });
                                    out.points.push(Vec3::new(p[0], p[1], p[2]));
                                    out.points.len() as u32 - 1
                                })
                            })
                            .to_vec();
                        if end == 0 {
                            c.reverse();
                        }
                        out.faces.push(c);
                    }
                }
            }
        }
        out
    }

    /// A ball of six times four faces: its surface is as far from the middle as asked where it
    /// goes by the points of the net.
    pub fn ball(radius: f64) -> Cage {
        let mut out = Cage::block([2.0 * radius; 3], [2; 3]);
        // (the surface lies inside its net: the points go out by as much as it falls short)
        for _ in 0..40 {
            let on = out.limits().unwrap_or_default();
            for (p, l) in out.points.iter_mut().zip(on) {
                *p = *p * (radius / l.length().max(1e-300));
            }
        }
        out
    }

    /// A tube of `n[0]` faces round and `n[1]` high, standing on z = 0 and closed by a face at
    /// each end where `closed`; its surface is as large as asked.
    pub fn tube(radius: f64, height: f64, n: [usize; 2], closed: bool) -> Cage {
        let n = [n[0].max(3), n[1].max(1)];
        let step = std::f64::consts::TAU / n[0] as f64;
        let r = radius * 3.0 / (2.0 + step.cos());
        let points = (0..n[0]).flat_map(|i| {
            (0..=n[1]).map(move |j| {
                let a = step * i as f64;
                Vec3::new(r * a.cos(), r * a.sin(), height * j as f64 / n[1] as f64)
            })
        });
        let mut out = Cage::grid(points.collect(), n, [true, false]);
        if closed {
            let end = |j: usize| (0..n[0]).map(move |i| (i * (n[1] + 1) + j) as u32);
            out.faces.push(end(0).rev().collect());
            out.faces.push(end(n[1]).collect());
        }
        out
    }

    /// A ring about z, `n[0]` faces the long way round and `n[1]` the short way.
    pub fn ring(major: f64, minor: f64, n: [usize; 2]) -> Cage {
        let n = n.map(|n| n.max(3));
        let step = n.map(|n| std::f64::consts::TAU / n as f64);
        let k = step.map(|s| 3.0 / (2.0 + s.cos()));
        let points = (0..n[0]).flat_map(|i| {
            (0..n[1]).map(move |j| {
                let (a, b) = (step[0] * i as f64, step[1] * j as f64);
                let r = (major + k[1] * minor * b.cos()) * k[0];
                Vec3::new(r * a.cos(), r * a.sin(), k[1] * minor * b.sin())
            })
        });
        Cage::grid(points.collect(), n, [true; 2])
    }

    /// The outlines of a body of flat faces as a cage, each face one of it; all edges sharp
    /// where `sharp`, so that it stays what it is until they are let go.
    pub fn of_part(part: &Part, sharp: bool) -> Result<Cage, String> {
        let mut out = Cage::default();
        let size = part.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
        let mut known: BTreeMap<[i64; 3], u32> = BTreeMap::new();
        for f in &part.faces {
            if !matches!(f.surface, Surface::Plane(_)) {
                return Err("a cage is made of a body of flat faces only".into());
            }
            let [l] = &f.loops[..] else {
                return Err("a face with a hole in it makes no cage: split it first".into());
            };
            let mut corners = Vec::with_capacity(l.coedges.len());
            for ce in &l.coedges {
                if !matches!(ce.edge.curve, Curve::Line { .. }) {
                    return Err("a cage is made of a body with straight edges only".into());
                }
                let p = if ce.forward {
                    ce.edge.start
                } else {
                    ce.edge.end
                };
                let key = [p.x, p.y, p.z].map(|v| (v / (1e-7 * size)).round() as i64);
                // (within a step of the grid either way it is the same point)
                let near = (-1..=1).flat_map(|a| {
                    (-1..=1).flat_map(move |b| {
                        (-1..=1).map(move |c| [key[0] + a, key[1] + b, key[2] + c])
                    })
                });
                let has = near.into_iter().find_map(|k| known.get(&k).copied());
                corners.push(has.unwrap_or_else(|| {
                    out.points.push(p);
                    known.insert(key, out.points.len() as u32 - 1);
                    out.points.len() as u32 - 1
                }));
            }
            out.faces.push(corners);
        }
        if sharp {
            out.sharp = out.edges();
        }
        out.sides()?;
        Ok(out)
    }

    /// The edges on the border of some faces, walked with the faces on their left.
    fn rim(&self, faces: &BTreeSet<u32>) -> Vec<Side> {
        let mut all: BTreeSet<Side> = BTreeSet::new();
        for &f in faces {
            let c = &self.faces[f as usize];
            all.extend((0..c.len()).map(|k| [c[k], c[(k + 1) % c.len()]]));
        }
        all.iter()
            .filter(|[a, b]| !all.contains(&[*b, *a]))
            .copied()
            .collect()
    }

    /// The points of some faces.
    pub fn points_of(&self, faces: &BTreeSet<u32>) -> BTreeSet<u32> {
        faces
            .iter()
            .flat_map(|&f| self.faces[f as usize].iter().copied())
            .collect()
    }

    /// The middle of a face and the way it looks.
    pub fn looks(&self, f: u32) -> (Vec3, Vec3) {
        let c = &self.faces[f as usize];
        let mid = c.iter().fold(Vec3::ZERO, |s, &p| s + self.at(p)) * (1.0 / c.len() as f64);
        let n = (0..c.len()).fold(Vec3::ZERO, |s, k| {
            s + (self.at(c[k]) - mid).cross(self.at(c[(k + 1) % c.len()]) - mid)
        });
        (mid, n * (1.0 / n.length().max(1e-300)))
    }

    /// How long its edges are on the mean.
    pub fn mean_edge(&self) -> f64 {
        let all = self.edges();
        let sum: f64 = all
            .iter()
            .map(|e| (self.at(e[0]) - self.at(e[1])).length())
            .sum();
        sum / all.len().max(1) as f64
    }

    /// Draws faces out by `by`, each group of them with walls round it; the faces keep their
    /// numbers. Sharp edges on their rim go along with them.
    pub fn draw_out(&mut self, faces: &BTreeSet<u32>, by: f64) -> Result<(), String> {
        self.walled(faces)?;
        let mut way: BTreeMap<u32, Vec3> = BTreeMap::new();
        for &f in faces {
            let n = self.looks(f).1;
            for &p in &self.faces[f as usize] {
                let w = way.entry(p).or_insert(Vec3::ZERO);
                *w += n;
            }
        }
        for (p, w) in way {
            self.points[p as usize] = self.at(p) + w * (by / w.length().max(1e-300));
        }
        Ok(())
    }

    /// Draws faces into themselves: each group of them a smaller one, its outline the share
    /// `by` of the way to its middle, with faces round it.
    pub fn inset(&mut self, faces: &BTreeSet<u32>, by: f64) -> Result<(), String> {
        self.walled(faces)?;
        let sides = self.sides()?;
        let mut left = faces.clone();
        while let Some(f) = left.pop_first() {
            let (mut group, mut open) = (BTreeSet::from([f]), vec![f]);
            while let Some(f) = open.pop() {
                for g in self.grown(&BTreeSet::from([f]), &sides) {
                    if left.remove(&g) {
                        group.insert(g);
                        open.push(g);
                    }
                }
            }
            let points = self.points_of(&group);
            let c = self.middle(&points);
            for p in points {
                self.points[p as usize] = self.at(p) + (c - self.at(p)) * by;
            }
        }
        Ok(())
    }

    /// Walls of no height round each group of faces, which then stand on points of their own.
    fn walled(&mut self, faces: &BTreeSet<u32>) -> Result<(), String> {
        if faces.is_empty() || faces.iter().any(|&f| f as usize >= self.faces.len()) {
            return Err("pick faces of the cage first".into());
        }
        let rim = self.rim(faces);
        // (a whole closed cage has nothing to draw it out of)
        if rim.is_empty() {
            return Err("all faces of a closed cage cannot be drawn out together".into());
        }
        let sides = self.sides()?;
        let on_rim: BTreeSet<u32> = rim.iter().flatten().copied().collect();
        // a point where two groups touch gets one new point for each: by the faces round it
        let mut new: HashMap<(u32, u32), u32> = HashMap::new();
        for &p in &on_rim {
            let round: Vec<u32> = faces
                .iter()
                .copied()
                .filter(|&f| self.faces[f as usize].contains(&p))
                .collect();
            let mut left: BTreeSet<u32> = round.into_iter().collect();
            while let Some(f) = left.pop_first() {
                let here = self.points.len() as u32;
                self.points.push(self.at(p));
                if self.corners.contains(&p) {
                    self.corners.insert(here);
                }
                let mut open = vec![f];
                while let Some(f) = open.pop() {
                    new.insert((f, p), here);
                    let c = &self.faces[f as usize];
                    for k in 0..c.len() {
                        let (a, b) = (c[k], c[(k + 1) % c.len()]);
                        if a == p || b == p {
                            if let Some((g, _)) = sides.get(&[b, a]) {
                                if left.remove(g) {
                                    open.push(*g);
                                }
                            }
                        }
                    }
                }
            }
        }
        on_rim.iter().for_each(|p| {
            self.corners.remove(p);
        });
        // the edges within the faces go along
        let mut sharp = Vec::new();
        for &f in faces {
            let c = self.faces[f as usize].clone();
            let now: Vec<u32> = c
                .iter()
                .map(|&p| new.get(&(f, p)).copied().unwrap_or(p))
                .collect();
            for k in 0..c.len() {
                let (a, b) = (c[k], c[(k + 1) % c.len()]);
                let l = (k + 1) % c.len();
                if self.sharp.contains(&pair(a, b)) {
                    sharp.push(pair(now[k], now[l]));
                }
            }
            self.faces[f as usize] = now;
        }
        let mut walls = Vec::with_capacity(rim.len());
        for [a, b] in &rim {
            let (f, _) = sides[&[*a, *b]];
            walls.push(vec![*a, *b, new[&(f, *b)], new[&(f, *a)]]);
            self.sharp.remove(&pair(*a, *b));
        }
        self.faces.extend(walls);
        self.sharp.extend(sharp);
        self.tidy();
        Ok(())
    }

    /// Draws border edges out by `by` into faces that go on as those beside them; gives the new
    /// edges.
    pub fn draw_out_edges(
        &mut self,
        edges: &BTreeSet<Side>,
        by: f64,
    ) -> Result<BTreeSet<Side>, String> {
        let sides = self.sides()?;
        let mut way: BTreeMap<u32, Vec3> = BTreeMap::new();
        let mut new: HashMap<u32, u32> = HashMap::new();
        let mut out = BTreeSet::new();
        let mut walls = Vec::new();
        for &[a, b] in edges {
            // (walked with its face on the left)
            let [a, b] = match (sides.contains_key(&[a, b]), sides.contains_key(&[b, a])) {
                (true, false) => [a, b],
                (false, true) => [b, a],
                _ => return Err("only edges on the border of a cage can be drawn out".into()),
            };
            let (f, _) = sides[&[a, b]];
            let out_of = (self.at(b) - self.at(a)).cross(self.looks(f).1);
            let [c, d] = [a, b].map(|p| {
                let w = way.entry(p).or_insert(Vec3::ZERO);
                *w += out_of * (1.0 / out_of.length().max(1e-300));
                *new.entry(p).or_insert_with(|| {
                    self.points.push(self.points[p as usize]);
                    self.points.len() as u32 - 1
                })
            });
            walls.push(vec![b, a, c, d]);
            out.insert(pair(c, d));
        }
        if out.is_empty() {
            return Err("pick edges of the cage first".into());
        }
        for (p, q) in &new {
            let w = way[p];
            self.points[*q as usize] = self.at(*p) + w * (by / w.length().max(1e-300));
        }
        let was = self.faces.len();
        self.faces.extend(walls);
        if let Err(e) = self.sides() {
            self.faces.truncate(was);
            self.tidy();
            return Err(e);
        }
        Ok(out)
    }

    /// The edges beside an edge across the faces of four sides, both ways on: each walked the
    /// same way as the first.
    pub fn ring_of(&self, edge: Side) -> Vec<Side> {
        let Ok(sides) = self.sides() else {
            return Vec::new();
        };
        let over = |[a, b]: Side| -> Option<Side> {
            let (f, k) = *sides.get(&[a, b])?;
            let c = &self.faces[f as usize];
            let k = k as usize;
            (c.len() == 4).then(|| [c[(k + 3) % 4], c[(k + 2) % 4]])
        };
        let mut out = vec![edge];
        let mut e = edge;
        while let Some(n) = over(e) {
            if n == edge {
                return out;
            }
            out.push(n);
            e = n;
            if out.len() > self.faces.len() + 1 {
                break;
            }
        }
        let mut back = edge;
        while let Some([b, a]) = over([back[1], back[0]]) {
            back = [a, b];
            if out.contains(&back) {
                break;
            }
            out.insert(0, back);
        }
        out
    }

    /// The edges on from an edge, end to end through points of four faces (or along the
    /// border).
    pub fn line_of(&self, edge: Side) -> BTreeSet<Side> {
        let mut out = BTreeSet::from([pair(edge[0], edge[1])]);
        let Ok(sides) = self.sides() else {
            return out;
        };
        let border = |a: u32, b: u32| sides.contains_key(&[a, b]) != sides.contains_key(&[b, a]);
        let edges = self.edges();
        let mut beside: HashMap<u32, Vec<u32>> = HashMap::new();
        for [a, b] in &edges {
            beside.entry(*a).or_default().push(*b);
            beside.entry(*b).or_default().push(*a);
        }
        let on_border = border(edge[0], edge[1]);
        for [mut a, mut b] in [edge, [edge[1], edge[0]]] {
            while let Some(next) = beside.get(&b) {
                let c = if on_border {
                    next.iter().copied().find(|&c| c != a && border(b, c))
                } else if next.len() == 4 {
                    // the one that shares no face with the edge it came by
                    let faces =
                        |p: u32, q: u32| [[p, q], [q, p]].map(|e| sides.get(&e).map(|s| s.0));
                    let here = faces(a, b);
                    next.iter().copied().find(|&c| {
                        c != a
                            && faces(b, c)
                                .iter()
                                .flatten()
                                .all(|f| !here.contains(&Some(*f)))
                    })
                } else {
                    None
                };
                let Some(c) = c else { break };
                if !out.insert(pair(b, c)) {
                    break;
                }
                (a, b) = (b, c);
            }
        }
        out
    }

    /// Puts a ring of edges in across an edge, at the share `t` of it, as far round as the
    /// faces have four sides; gives the new edges.
    pub fn put_ring(&mut self, edge: Side, t: f64) -> Result<BTreeSet<Side>, String> {
        let t = t.clamp(0.02, 0.98);
        let sides = self.sides()?;
        let edge = if sides.contains_key(&edge) {
            edge
        } else {
            [edge[1], edge[0]]
        };
        if !sides.contains_key(&edge) {
            return Err("an edge of the cage is no longer found".into());
        }
        let ring = self.ring_of(edge);
        let mut mid: HashMap<Side, u32> = HashMap::new();
        for &[a, b] in &ring {
            self.points.push(self.at(a) * (1.0 - t) + self.at(b) * t);
            let m = self.points.len() as u32 - 1;
            mid.insert(pair(a, b), m);
            if self.sharp.remove(&pair(a, b)) {
                self.sharp.extend([pair(a, m), pair(m, b)]);
            }
        }
        let mut new = BTreeSet::new();
        let mut more = Vec::new();
        for f in 0..self.faces.len() {
            let c = self.faces[f].clone();
            let n = c.len();
            let cut: Vec<usize> = (0..n)
                .filter(|&k| mid.contains_key(&pair(c[k], c[(k + 1) % n])))
                .collect();
            let at = |k: usize| mid[&pair(c[k % n], c[(k + 1) % n])];
            match cut[..] {
                [] => {}
                // parted in two
                [i, j] if n == 4 && j == i + 2 => {
                    self.faces[f] = vec![at(i), c[(i + 1) % 4], c[(i + 2) % 4], at(j)];
                    more.push(vec![at(j), c[(j + 1) % 4], c[i], at(i)]);
                    new.insert(pair(at(i), at(j)));
                }
                // one corner more where the ring ends
                _ => {
                    let all = (0..n).flat_map(|k| {
                        let extra = cut.contains(&k).then(|| at(k));
                        std::iter::once(c[k]).chain(extra)
                    });
                    self.faces[f] = all.collect();
                }
            }
        }
        self.faces.extend(more);
        if new.is_empty() {
            return Err("no face of four sides lies beside that edge".into());
        }
        Ok(new)
    }

    /// Takes faces out, and the points then left alone.
    pub fn take_out(&mut self, faces: &BTreeSet<u32>) -> Result<(), String> {
        if faces.len() >= self.faces.len() {
            return Err("something has to be left of the cage".into());
        }
        let was = self.clone();
        let mut k = 0;
        self.faces.retain(|_| {
            k += 1;
            !faces.contains(&(k - 1))
        });
        self.tidy();
        self.or_back(was)
    }

    /// Makes two faces one across each of some edges.
    pub fn dissolve(&mut self, edges: &BTreeSet<Side>) -> Result<(), String> {
        let was = self.clone();
        for &[a, b] in edges {
            let sides = self.sides()?;
            let (Some(&(f, i)), Some(&(g, j))) = (sides.get(&[a, b]), sides.get(&[b, a])) else {
                *self = was;
                return Err("an edge on the border parts no faces".into());
            };
            if f == g {
                continue;
            }
            // (from the end of the edge round each face to its start)
            let walk = |f: u32, k: usize| {
                let c = &self.faces[f as usize];
                (1..c.len())
                    .map(|s| c[(k + s) % c.len()])
                    .collect::<Vec<u32>>()
            };
            let mut c = walk(f, i as usize);
            c.extend(walk(g, j as usize));
            // (points the two had between them and nothing else has drop out)
            self.sharp.remove(&pair(a, b));
            self.faces[f as usize] = c;
            self.faces[g as usize].clear();
        }
        self.faces.retain(|c| !c.is_empty());
        self.straighten();
        self.tidy();
        self.or_back(was)
    }

    /// Lets go of points only two edges meet at, both of the same two faces, and of edges
    /// walked there and back.
    fn straighten(&mut self) {
        for c in &mut self.faces {
            loop {
                let n = c.len();
                let Some(k) = (0..n).find(|&k| n > 2 && c[(k + n - 1) % n] == c[(k + 1) % n])
                else {
                    break;
                };
                // there and back: the tip goes, and one of the two that are then the same
                let l = (k + 1) % n;
                let (hi, lo) = (k.max(l), k.min(l));
                c.remove(hi);
                c.remove(lo);
            }
        }
        let mut of: BTreeMap<u32, usize> = BTreeMap::new();
        self.edges()
            .iter()
            .flatten()
            .for_each(|p| *of.entry(*p).or_default() += 1);
        let gone: BTreeSet<u32> = of.iter().filter(|e| *e.1 == 2).map(|e| *e.0).collect();
        // (a corner of a face on the border stays one)
        let border: BTreeSet<u32> = {
            let mut all: BTreeSet<Side> = BTreeSet::new();
            for c in &self.faces {
                all.extend((0..c.len()).map(|k| [c[k], c[(k + 1) % c.len()]]));
            }
            all.iter()
                .filter(|[a, b]| !all.contains(&[*b, *a]))
                .flatten()
                .copied()
                .collect()
        };
        for c in &mut self.faces {
            let many = c
                .iter()
                .filter(|p| !gone.contains(p) || border.contains(p))
                .count();
            if many >= 3 {
                c.retain(|p| !gone.contains(p) || border.contains(p));
            }
        }
    }

    /// Closes the hole an edge lies on with one face, which it gives.
    pub fn close(&mut self, edge: Side) -> Result<u32, String> {
        let rim = self.hole(edge)?;
        // (the other way round than the faces there)
        self.faces.push(rim.into_iter().rev().collect());
        self.sides()?;
        Ok(self.faces.len() as u32 - 1)
    }

    /// The points round the hole an edge lies on, in the order its faces walk them.
    fn hole(&self, edge: Side) -> Result<Vec<u32>, String> {
        let sides = self.sides()?;
        let next: HashMap<u32, u32> = sides
            .keys()
            .filter(|[a, b]| !sides.contains_key(&[*b, *a]))
            .map(|e| (e[0], e[1]))
            .collect();
        let start = [edge, [edge[1], edge[0]]]
            .into_iter()
            .find(|e| next.get(&e[0]) == Some(&e[1]))
            .ok_or("that edge lies on no hole")?;
        let mut out = vec![start[0]];
        let mut p = start[1];
        while p != start[0] {
            out.push(p);
            p = *next.get(&p).ok_or("that edge lies on no hole")?;
            if out.len() > next.len() {
                return Err("that edge lies on no hole".into());
            }
        }
        Ok(out)
    }

    /// Joins two faces, or the holes two edges lie on, by a tube of `steps` faces along: both
    /// have to have as many corners.
    pub fn join(&mut self, ends: Ends, steps: usize) -> Result<(), String> {
        let was = self.clone();
        let (a, b) = match ends {
            Ends::Faces(f, g) => {
                let many = self.faces.len() as u32;
                if f == g || f >= many || g >= many {
                    return Err("pick two faces of the cage".into());
                }
                let (a, b) = (
                    self.faces[f as usize].clone(),
                    self.faces[g as usize].clone(),
                );
                if a.iter().any(|p| b.contains(p)) {
                    return Err("the two faces share a point".into());
                }
                (a, b)
            }
            Ends::Holes(e, g) => {
                let (mut a, mut b) = (self.hole(e)?, self.hole(g)?);
                if a.iter().any(|p| b.contains(p)) {
                    return Err("both edges lie on the same hole".into());
                }
                // (as a face that closed it would go)
                a.reverse();
                b.reverse();
                (a, b)
            }
        };
        if a.len() != b.len() {
            return Err("the two ends have not as many corners as each other".into());
        }
        let n = a.len();
        // the second is walked backwards, from the corner that makes the tube shortest
        let back = |k: usize, s: usize| b[(s + n - k % n) % n];
        let long = |s: usize| -> f64 {
            (0..n)
                .map(|k| {
                    (self.at(a[k]) - self.at(back(k, s))).dot(self.at(a[k]) - self.at(back(k, s)))
                })
                .sum()
        };
        let s = (0..n)
            .min_by(|x, y| long(*x).total_cmp(&long(*y)))
            .unwrap_or(0);
        let b: Vec<u32> = (0..n).map(|k| back(k, s)).collect();
        if let Ends::Faces(f, g) = ends {
            let gone = BTreeSet::from([f, g]);
            let mut k = 0;
            self.faces.retain(|_| {
                k += 1;
                !gone.contains(&(k - 1))
            });
        }
        let steps = steps.clamp(1, 50);
        let mut last = a.clone();
        for i in 1..=steps {
            let next: Vec<u32> = if i == steps {
                b.clone()
            } else {
                let t = i as f64 / steps as f64;
                (0..n)
                    .map(|k| {
                        self.points
                            .push(self.at(a[k]) * (1.0 - t) + self.at(b[k]) * t);
                        self.points.len() as u32 - 1
                    })
                    .collect()
            };
            for k in 0..n {
                let l = (k + 1) % n;
                self.faces.push(vec![last[k], last[l], next[l], next[k]]);
            }
            last = next;
        }
        self.tidy();
        self.or_back(was)
    }

    /// Puts an edge in between two corners of one face.
    pub fn part_face(&mut self, a: u32, b: u32) -> Result<(), String> {
        for f in 0..self.faces.len() {
            let c = self.faces[f].clone();
            let n = c.len();
            let (Some(i), Some(j)) = (
                c.iter().position(|p| *p == a),
                c.iter().position(|p| *p == b),
            ) else {
                continue;
            };
            let (i, j) = (i.min(j), i.max(j));
            if j - i < 2 || i + n - j < 2 {
                continue;
            }
            self.faces[f] = c[i..=j].to_vec();
            let more = (j..=i + n).map(|k| c[k % n]).collect();
            self.faces.push(more);
            return Ok(());
        }
        Err("the two points are not across a face from each other".into())
    }

    /// Makes points one, in the middle of them; faces left with fewer than three corners go.
    pub fn weld(&mut self, points: &BTreeSet<u32>) -> Result<u32, String> {
        let Some(&first) = points.first().filter(|_| points.len() > 1) else {
            return Err("pick two points or more".into());
        };
        let was = self.clone();
        let sum = points.iter().fold(Vec3::ZERO, |s, &p| s + self.at(p));
        self.points[first as usize] = sum * (1.0 / points.len() as f64);
        self.rename(|p| if points.contains(&p) { first } else { p });
        self.tidy();
        // (the numbers may have changed)
        let at = was.middle(points);
        self.or_back(was)?;
        let near = (0..self.points.len()).min_by(|a, b| {
            (self.points[*a] - at)
                .length()
                .total_cmp(&(self.points[*b] - at).length())
        });
        Ok(near.unwrap_or(0) as u32)
    }

    pub fn middle(&self, points: &BTreeSet<u32>) -> Vec3 {
        let sum = points.iter().fold(Vec3::ZERO, |s, &p| s + self.at(p));
        sum * (1.0 / points.len().max(1) as f64)
    }

    /// Gives the points other numbers, and lets go of what falls into nothing.
    fn rename(&mut self, to: impl Fn(u32) -> u32) {
        for c in &mut self.faces {
            c.iter_mut().for_each(|p| *p = to(*p));
            c.dedup();
            while c.len() > 1 && c.first() == c.last() {
                c.pop();
            }
        }
        self.faces.retain(|c| c.len() >= 3);
        self.sharp = self
            .sharp
            .iter()
            .map(|[a, b]| pair(to(*a), to(*b)))
            .filter(|[a, b]| a != b)
            .collect();
        self.corners = self.corners.iter().map(|&p| to(p)).collect();
    }

    /// Lets go of points no face has and of sharp edges that are none; faces keep their order.
    pub fn tidy(&mut self) {
        let used: BTreeSet<u32> = self.faces.iter().flatten().copied().collect();
        if used.len() < self.points.len() {
            let new: HashMap<u32, u32> = used
                .iter()
                .enumerate()
                .map(|(k, p)| (*p, k as u32))
                .collect();
            self.points = used.iter().map(|&p| self.points[p as usize]).collect();
            self.faces.iter_mut().flatten().for_each(|p| *p = new[p]);
            let both = |[a, b]: &Side| Some(pair(*new.get(a)?, *new.get(b)?));
            self.sharp = self.sharp.iter().filter_map(both).collect();
            self.corners = self
                .corners
                .iter()
                .filter_map(|p| new.get(p).copied())
                .collect();
        }
        let edges = self.edges();
        self.sharp.retain(|e| edges.contains(e));
    }

    /// Keeps what was done where a surface can follow it still, else has it undone.
    fn or_back(&mut self, was: Cage) -> Result<(), String> {
        let sound = self.sides().map(drop);
        if sound.is_err() {
            *self = was;
        }
        sound
    }

    /// One half made the other's mirror image across the plane where the coordinate `axis` is
    /// 0: what lies on the side `up` (positive) stays. Points near the plane are put on it.
    pub fn mirrored(&mut self, axis: usize, up: bool) -> Result<(), String> {
        let was = self.clone();
        let size = self
            .points
            .iter()
            .fold(0.0f64, |m, p| m.max(p.length()))
            .max(1e-9);
        let part = |p: Vec3| [p.x, p.y, p.z][axis] * if up { 1.0 } else { -1.0 };
        let near = 1e-4 * size;
        // an edge across the plane is parted there first
        let mut cut: HashMap<Side, u32> = HashMap::new();
        for e in self.edges() {
            let (a, b) = (part(self.at(e[0])), part(self.at(e[1])));
            if a.min(b) < -near && a.max(b) > near {
                let t = a / (a - b);
                self.points
                    .push(self.at(e[0]) * (1.0 - t) + self.at(e[1]) * t);
                let m = self.points.len() as u32 - 1;
                cut.insert(e, m);
                if self.sharp.remove(&e) {
                    self.sharp.extend([pair(e[0], m), pair(m, e[1])]);
                }
            }
        }
        let mut kept = Vec::new();
        for c in &self.faces {
            let n = c.len();
            let mut all = Vec::with_capacity(n + 2);
            for k in 0..n {
                all.push(c[k]);
                all.extend(cut.get(&pair(c[k], c[(k + 1) % n])));
            }
            // what lies on this side of it, where it is one piece
            let inside = |p: u32| part(self.points[p as usize]) >= -near;
            let own: Vec<u32> = all.iter().copied().filter(|&p| inside(p)).collect();
            let full = own.iter().any(|&p| part(self.points[p as usize]) > near);
            if full && own.len() >= 3 {
                let turns = (0..all.len())
                    .filter(|&k| inside(all[k]) != inside(all[(k + 1) % all.len()]))
                    .count();
                if turns > 2 {
                    *self = was;
                    return Err("a face of the cage crosses the plane more than once".into());
                }
                kept.push(own);
            }
        }
        if kept.is_empty() {
            *self = was;
            return Err("nothing of the cage lies on that side".into());
        }
        self.faces = kept;
        self.tidy();
        let flat = |p: &mut Vec3| match axis {
            0 => p.x = 0.0,
            1 => p.y = 0.0,
            _ => p.z = 0.0,
        };
        let many = self.points.len() as u32;
        let mut image: Vec<u32> = Vec::with_capacity(many as usize);
        for p in 0..many {
            let at = self.at(p);
            if part(at).abs() <= near {
                flat(&mut self.points[p as usize]);
                image.push(p);
            } else {
                let mut q = at;
                match axis {
                    0 => q.x = -q.x,
                    1 => q.y = -q.y,
                    _ => q.z = -q.z,
                }
                self.points.push(q);
                image.push(self.points.len() as u32 - 1);
            }
        }
        let other: Vec<Vec<u32>> = self
            .faces
            .iter()
            .map(|c| c.iter().rev().map(|&p| image[p as usize]).collect())
            .collect();
        self.faces.extend(other);
        let sharp: Vec<Side> = self
            .sharp
            .iter()
            .map(|[a, b]| pair(image[*a as usize], image[*b as usize]))
            .collect();
        self.sharp.extend(sharp);
        let corners: Vec<u32> = self.corners.iter().map(|&p| image[p as usize]).collect();
        self.corners.extend(corners);
        self.tidy();
        self.or_back(was)
    }

    /// For each point the one across the plane of symmetry `axis`, where there is one.
    pub fn images(&self, axis: usize) -> Vec<Option<u32>> {
        let size = self
            .points
            .iter()
            .fold(0.0f64, |m, p| m.max(p.length()))
            .max(1e-9);
        let step = 1e-5 * size;
        let key = |p: Vec3| [p.x, p.y, p.z].map(|v| (v / step).round() as i64);
        let all: HashMap<[i64; 3], u32> = self
            .points
            .iter()
            .enumerate()
            .map(|(k, p)| (key(*p), k as u32))
            .collect();
        let find = |p: &Vec3| {
            let mut q = [p.x, p.y, p.z];
            q[axis] = -q[axis];
            let k = key(Vec3::new(q[0], q[1], q[2]));
            (-1..=1)
                .flat_map(|a| (-1..=1).flat_map(move |b| (-1..=1).map(move |c| [a, b, c])))
                .find_map(|d| all.get(&std::array::from_fn(|i| k[i] + d[i])).copied())
        };
        self.points.iter().map(find).collect()
    }

    /// The mirror images points go along with where the cage is to be the same on both sides of
    /// the planes x, y, z = 0 told by `same`: every combination of them (the first: none).
    pub fn across(&self, same: [bool; 3]) -> Vec<Across> {
        let n = self.points.len() as u32;
        let one: [Option<Vec<Option<u32>>>; 3] =
            std::array::from_fn(|k| same[k].then(|| self.images(k)));
        (0..8u8)
            .map(|m| [0, 1, 2].map(|k| m >> k & 1 == 1))
            .filter(|m| (0..3).all(|k| !m[k] || same[k]))
            .map(|m| {
                let to = (0..n).map(|p| {
                    (0..3)
                        .filter(|k| m[*k])
                        .try_fold(p, |p, k| one[k].as_ref()?[p as usize])
                });
                (m, to.collect())
            })
            .collect()
    }

    /// The cage with some points moved, and with them those across the planes of symmetry
    /// `same`; a point on a plane stays on it.
    pub fn moved(
        &self,
        points: &BTreeSet<u32>,
        same: [bool; 3],
        to: impl Fn(Vec3) -> Vec3,
    ) -> Cage {
        let mut sum = vec![(Vec3::ZERO, 0.0f64); self.points.len()];
        for (m, image) in self.across(same) {
            for &p in points {
                if let Some(q) = image[p as usize] {
                    let v = to(self.at(p));
                    let turn = |v: f64, k: usize| if m[k] { -v } else { v };
                    let s = &mut sum[q as usize];
                    s.0 += Vec3::new(turn(v.x, 0), turn(v.y, 1), turn(v.z, 2));
                    s.1 += 1.0;
                }
            }
        }
        let mut out = self.clone();
        for (p, (s, n)) in out.points.iter_mut().zip(sum) {
            if n > 0.0 {
                *p = s * (1.0 / n);
            }
        }
        out
    }

    /// Faces and those across the planes of symmetry `same`.
    pub fn both_faces(&self, faces: &BTreeSet<u32>, same: [bool; 3]) -> BTreeSet<u32> {
        let own = |c: &[u32]| c.iter().copied().collect::<BTreeSet<u32>>();
        let all: HashMap<BTreeSet<u32>, u32> = (self.faces.iter().enumerate())
            .map(|(k, c)| (own(c), k as u32))
            .collect();
        let mut out = faces.clone();
        for (_, image) in self.across(same) {
            for &f in faces {
                let c: Option<BTreeSet<u32>> = (self.faces[f as usize].iter())
                    .map(|&p| image[p as usize])
                    .collect();
                out.extend(c.and_then(|c| all.get(&c)));
            }
        }
        out
    }

    /// Edges and those across the planes of symmetry `same`.
    pub fn both_edges(&self, edges: &BTreeSet<Side>, same: [bool; 3]) -> BTreeSet<Side> {
        let all = self.edges();
        let mut out = edges.clone();
        for (_, image) in self.across(same) {
            for e in edges {
                if let (Some(a), Some(b)) = (image[e[0] as usize], image[e[1] as usize]) {
                    out.extend(Some(pair(a, b)).filter(|e| all.contains(e)));
                }
            }
        }
        out
    }

    /// The edges round faces: those with only one of them beside.
    pub fn round(&self, faces: &BTreeSet<u32>) -> BTreeSet<Side> {
        let mut out = BTreeSet::new();
        for c in faces.iter().map(|&f| &self.faces[f as usize]) {
            for k in 0..c.len() {
                let e = pair(c[k], c[(k + 1) % c.len()]);
                if !out.remove(&e) {
                    out.insert(e);
                }
            }
        }
        out
    }

    /// Evens points out: each goes the share `by` of the way to the middle of those joined to
    /// it; those on the border only along it.
    pub fn even_out(&mut self, points: &BTreeSet<u32>, by: f64) {
        let mut count: HashMap<Side, u32> = HashMap::new();
        for c in &self.faces {
            for k in 0..c.len() {
                *count.entry(pair(c[k], c[(k + 1) % c.len()])).or_default() += 1;
            }
        }
        let mut beside: BTreeMap<u32, (Vec3, f64, bool)> = BTreeMap::new();
        for (on_border, pass) in [(true, 1), (false, 2)] {
            for (e, _) in count.iter().filter(|e| *e.1 == pass) {
                for (p, q) in [(e[0], e[1]), (e[1], e[0])] {
                    let b = beside.entry(p).or_insert((Vec3::ZERO, 0.0, on_border));
                    if b.2 == on_border {
                        *b = (b.0 + self.at(q), b.1 + 1.0, b.2);
                    }
                }
            }
        }
        for p in points {
            if let Some((sum, n, _)) = beside.get(p) {
                let at = self.at(*p);
                self.points[*p as usize] = at + (*sum * (1.0 / n) - at) * by;
            }
        }
    }

    /// Puts points on the plane that passes nearest to them all.
    pub fn flatten(&mut self, points: &BTreeSet<u32>) -> Result<(), String> {
        if points.len() < 4 {
            return Err("pick four points or more".into());
        }
        let c = self.middle(points);
        let mut m = [[0.0; 3]; 3];
        for &p in points {
            let d = self.at(p) - c;
            let d = [d.x, d.y, d.z];
            for (i, row) in m.iter_mut().enumerate() {
                for (j, v) in row.iter_mut().enumerate() {
                    *v += d[i] * d[j];
                }
            }
        }
        let n = least_axis(m);
        for &p in points {
            let d = self.at(p) - c;
            self.points[p as usize] = self.at(p) - n * d.dot(n);
        }
        Ok(())
    }

    /// Makes edges sharp, or lets them go.
    pub fn sharpen(&mut self, edges: &BTreeSet<Side>, on: bool) {
        let all = self.edges();
        for e in edges.iter().filter(|e| all.contains(*e)) {
            match on {
                true => self.sharp.insert(*e),
                false => self.sharp.remove(e),
            };
        }
    }

    /// All faces turned to look the other way.
    pub fn turn_over(&mut self) {
        self.faces.iter_mut().for_each(|c| c.reverse());
    }

    /// How much the net holds, for a closed one: negative where its faces look inwards.
    pub fn holds(&self) -> f64 {
        let each = self.faces.iter().map(|c| {
            (1..c.len() - 1)
                .map(|k| self.at(c[0]).dot(self.at(c[k]).cross(self.at(c[k + 1]))))
                .sum::<f64>()
        });
        each.sum::<f64>() / 6.0
    }

    /// The faces with no faces beside them but those among `faces`, taken on one step.
    pub fn grown(&self, faces: &BTreeSet<u32>, sides: &Sides) -> BTreeSet<u32> {
        let mut out = faces.clone();
        for &f in faces {
            let c = &self.faces[f as usize];
            for k in 0..c.len() {
                out.extend(sides.get(&[c[(k + 1) % c.len()], c[k]]).map(|s| s.0));
            }
        }
        out
    }
}

/// What a tube joins.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Ends {
    Faces(u32, u32),
    /// The holes two border edges lie on.
    Holes(Side, Side),
}

/// The direction a symmetric matrix stretches least.
fn least_axis(m: [[f64; 3]; 3]) -> Vec3 {
    // (by Jacobi's turns)
    let (mut a, mut v) = (m, [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]);
    for _ in 0..30 {
        for (p, q) in [(0, 1), (0, 2), (1, 2)] {
            if a[p][q].abs() < 1e-300 {
                continue;
            }
            let t = 0.5 * (a[q][q] - a[p][p]) / a[p][q];
            let t = t.signum() / (t.abs() + (t * t + 1.0).sqrt());
            let c = 1.0 / (t * t + 1.0).sqrt();
            let s = t * c;
            for row in &mut a {
                (row[p], row[q]) = (c * row[p] - s * row[q], s * row[p] + c * row[q]);
            }
            let (x, y) = (a[p], a[q]);
            for k in 0..3 {
                (a[p][k], a[q][k]) = (c * x[k] - s * y[k], s * x[k] + c * y[k]);
            }
            for row in &mut v {
                (row[p], row[q]) = (c * row[p] - s * row[q], s * row[p] + c * row[q]);
            }
        }
    }
    let k = (0..3)
        .min_by(|i, j| a[*i][*i].total_cmp(&a[*j][*j]))
        .unwrap_or(2);
    Vec3::new(v[0][k], v[1][k], v[2][k])
}
