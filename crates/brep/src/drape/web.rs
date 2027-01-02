//! A net of triangles that can be changed one edge at a time: drawn together, parted, turned.
//! Lines in it (sharp edges and borders) stay lines, and it stays one sheet at every point.

use nurbix_mesh::tree::Tree;
use nurbix_mesh::TriMesh;
use nurbix_nurbs::{work::checkpoint, Vec3};
use rayon::prelude::*;
use std::collections::{HashMap, HashSet};

pub(super) const NONE: u32 = u32::MAX;

#[derive(Clone, Default)]
pub(super) struct Web {
    pub at: Vec<Vec3>,
    /// The triangles; a dead one has `NONE` for its corners.
    pub tri: Vec<[u32; 3]>,
    /// The triangles at each point.
    pub of: Vec<Vec<u32>>,
    /// The points each point is joined to by a line.
    pub lines: HashMap<u32, Vec<u32>>,
    /// Points of lines that are corners of them.
    pub corners: HashSet<u32>,
}

pub(super) fn unit(v: Vec3) -> Vec3 {
    v * (1.0 / v.length().max(1e-300))
}

impl Web {
    /// The mesh (its corners welded) with the lines given; its borders are lines too.
    pub fn new(
        mesh: &TriMesh,
        lines: &HashSet<[u32; 2]>,
        corners: &HashSet<u32>,
    ) -> Result<Web, String> {
        let mut w = Web {
            at: mesh.vertices.clone(),
            tri: mesh.triangles.clone(),
            of: vec![Vec::new(); mesh.vertices.len()],
            lines: HashMap::new(),
            corners: corners.clone(),
        };
        let mut ways: HashMap<[u32; 2], u32> = HashMap::with_capacity(3 * w.tri.len());
        for (t, c) in w.tri.iter().enumerate() {
            for k in 0..3 {
                w.of[c[k] as usize].push(t as u32);
                *ways.entry([c[k], c[(k + 1) % 3]]).or_default() += 1;
            }
        }
        let unsound = "the mesh is not sound: repair it first";
        if ways.values().any(|n| *n > 1) || w.tri.iter().any(|c| c[0] == c[1] || c[1] == c[2]) {
            return Err(unsound.into());
        }
        for p in 0..w.at.len() as u32 {
            if w.of[p as usize].len() > 1 && !w.one_sheet(p) {
                return Err(unsound.into());
            }
        }
        let borders = ways.keys().filter(|e| !ways.contains_key(&[e[1], e[0]]));
        let mut all: Vec<[u32; 2]> = (borders.map(|e| [e[0].min(e[1]), e[0].max(e[1])]))
            .chain(lines.iter().copied())
            .collect();
        all.sort_unstable();
        all.dedup();
        for [a, b] in all {
            w.lines.entry(a).or_default().push(b);
            w.lines.entry(b).or_default().push(a);
        }
        Ok(w)
    }

    fn one_sheet(&self, p: u32) -> bool {
        let here = &self.of[p as usize];
        let mut left: Vec<u32> = here[1..].to_vec();
        let mut line = vec![here[0]];
        while let Some(t) = line.pop() {
            let others = self.tri[t as usize];
            left.retain(|s| {
                let c = self.tri[*s as usize];
                let shared = c.iter().filter(|q| others.contains(q)).count();
                if shared > 1 {
                    line.push(*s);
                }
                shared < 2
            });
        }
        left.is_empty()
    }

    /// The points joined to `p`.
    pub fn round(&self, p: u32) -> Vec<u32> {
        let mut out = Vec::with_capacity(8);
        for t in &self.of[p as usize] {
            for q in self.tri[*t as usize] {
                if q != p && !out.contains(&q) {
                    out.push(q);
                }
            }
        }
        out
    }

    /// The triangles on the edge, and the corner of each across from it.
    pub fn on(&self, a: u32, b: u32) -> Vec<(u32, u32)> {
        let here = self.of[a as usize].iter();
        here.filter_map(|t| {
            let c = self.tri[*t as usize];
            c.contains(&b).then(|| {
                let far = c.iter().find(|q| **q != a && **q != b);
                (*t, far.copied().unwrap_or(NONE))
            })
        })
        .collect()
    }

    pub fn is_line(&self, a: u32, b: u32) -> bool {
        self.lines.get(&a).is_some_and(|l| l.contains(&b))
    }

    /// How firmly a point is held: free, on a line, or where lines end or meet.
    pub fn hold(&self, p: u32) -> u8 {
        match self.lines.get(&p).map_or(0, |l| l.len()) {
            0 => 0,
            2 if !self.corners.contains(&p) => 1,
            _ => 2,
        }
    }

    pub fn area(&self, t: u32) -> Vec3 {
        let [a, b, c] = self.tri[t as usize].map(|i| self.at[i as usize]);
        (b - a).cross(c - a) * 0.5
    }

    /// The way the net faces at each point.
    pub fn ways(&self) -> Vec<Vec3> {
        let mut n = vec![Vec3::ZERO; self.at.len()];
        for t in 0..self.tri.len() as u32 {
            let a = self.area(t);
            for p in self.tri[t as usize] {
                n[p as usize] += a;
            }
        }
        n.into_iter().map(unit).collect()
    }

    /// The edges, each once, the lower point first.
    pub fn edges(&self) -> Vec<[u32; 2]> {
        let mut out = Vec::with_capacity(self.tri.len() * 3 / 2);
        for c in &self.tri {
            if c[0] == NONE {
                continue;
            }
            for k in 0..3 {
                let (a, b) = (c[k], c[(k + 1) % 3]);
                out.push([a.min(b), a.max(b)]);
            }
        }
        out.par_sort_unstable();
        out.dedup();
        out
    }

    /// Whether `b` may be drawn into `a` without the sheet or its lines changing their kind.
    pub fn may_join(&self, a: u32, b: u32) -> bool {
        let on = self.on(a, b);
        if on.is_empty() {
            return false;
        }
        let (ha, hb) = (self.hold(a), self.hold(b));
        if hb > ha || (hb > 0 && !self.is_line(a, b)) || hb == 2 {
            return false;
        }
        let (ra, rb) = (self.round(a), self.round(b));
        if ra.iter().filter(|q| rb.contains(q)).count() != on.len() {
            return false;
        }
        // (a line may not close on itself in fewer than three points)
        if hb == 1 {
            let other = self.lines[&b].iter().find(|q| **q != a);
            if other.is_some_and(|q| self.is_line(a, *q)) {
                return false;
            }
        }
        // (nor a point be left with two triangles only, or a line with a free edge beside it)
        on.iter().all(|(_, far)| {
            let open = self.of[*far as usize].len() != self.round(*far).len();
            self.of[*far as usize].len() > if open { 1 } else { 3 }
        })
    }

    /// Whether the triangles round `a` and `b` keep facing as they do when both are at `to`.
    pub fn keeps_facing(&self, a: u32, b: u32, to: Vec3, least: f64) -> bool {
        [(a, b), (b, a)].iter().all(|(p, q)| {
            self.of[*p as usize].iter().all(|t| {
                let c = self.tri[*t as usize];
                if c.contains(q) {
                    return true;
                }
                let was = unit(self.area(*t));
                let [x, y, z] = c.map(|i| if i == *p { to } else { self.at[i as usize] });
                let n = (y - x).cross(z - x);
                let long = (y - x).length().max((z - x).length()).max((z - y).length());
                n.length() > 1e-3 * long * long && unit(n).dot(was) > least
            })
        })
    }

    /// `b` drawn into `a`, which goes to `to`.
    pub fn join(&mut self, a: u32, b: u32, to: Vec3) {
        for t in std::mem::take(&mut self.of[b as usize]) {
            let c = self.tri[t as usize];
            if c.contains(&a) {
                for q in c {
                    self.of[q as usize].retain(|s| *s != t);
                }
                self.tri[t as usize] = [NONE; 3];
            } else {
                self.tri[t as usize] = c.map(|q| if q == b { a } else { q });
                self.of[a as usize].push(t);
            }
        }
        if let Some(l) = self.lines.remove(&b) {
            for q in l {
                if let Some(back) = self.lines.get_mut(&q) {
                    back.retain(|r| *r != b);
                    if q != a {
                        back.push(a);
                    }
                }
                if q != a {
                    self.lines.entry(a).or_default().push(q);
                }
            }
        }
        self.at[a as usize] = to;
    }

    /// The edge parted at `to`; the new point.
    pub fn part(&mut self, a: u32, b: u32, to: Vec3) -> u32 {
        let new = self.at.len() as u32;
        self.at.push(to);
        self.of.push(Vec::new());
        for (t, _) in self.on(a, b) {
            let c = self.tri[t as usize];
            let other = self.tri.len() as u32;
            self.tri[t as usize] = c.map(|q| if q == b { new } else { q });
            self.tri.push(c.map(|q| if q == a { new } else { q }));
            self.of[b as usize].retain(|s| *s != t);
            self.of[new as usize].extend([t, other]);
            for q in c {
                if q != a {
                    self.of[q as usize].push(other);
                }
            }
        }
        if self.is_line(a, b) {
            for (p, q) in [(a, b), (b, a)] {
                if let Some(l) = self.lines.get_mut(&p) {
                    l.iter_mut().filter(|r| **r == q).for_each(|r| *r = new);
                }
            }
            self.lines.insert(new, vec![a, b]);
        }
        new
    }

    /// The edge turned to join the two corners across from it, where that is possible.
    pub fn turn(&mut self, a: u32, b: u32) -> bool {
        let on = self.on(a, b);
        let [(t, c), (s, d)] = on[..] else {
            return false;
        };
        if self.is_line(a, b) || c == d || !self.on(c, d).is_empty() {
            return false;
        }
        // (`t` is walked a → b: a, b, c; the other b → a: b, a, d)
        let ct = self.tri[t as usize];
        let k = ct.iter().position(|q| *q == a).unwrap_or(0);
        let (t, c, s, d) = if ct[(k + 1) % 3] == b {
            (t, c, s, d)
        } else {
            (s, d, t, c)
        };
        self.tri[t as usize] = [c, a, d];
        self.tri[s as usize] = [c, d, b];
        self.of[b as usize].retain(|x| *x != t);
        self.of[a as usize].retain(|x| *x != s);
        self.of[c as usize].push(s);
        self.of[d as usize].push(t);
        true
    }

    /// Whether turning the edge leaves both triangles facing as the two do now.
    pub fn turns_well(&self, a: u32, b: u32, c: u32, d: u32) -> bool {
        let [pa, pb, pc, pd] = [a, b, c, d].map(|i| self.at[i as usize]);
        let was = (pb - pa).cross(pc - pa) + (pa - pb).cross(pd - pb);
        let was = if self.runs(a, b, c) { was } else { was * -1.0 };
        let (x, y) = ((pa - pc).cross(pd - pc), (pd - pc).cross(pb - pc));
        let (x, y) = if self.runs(a, b, c) {
            (x, y)
        } else {
            (x * -1.0, y * -1.0)
        };
        let n = unit(was);
        let long = (pc - pd).length();
        x.dot(n) > 0.05 * long * long && y.dot(n) > 0.05 * long * long
    }

    /// Whether the triangle of these corners is walked a → b → c.
    fn runs(&self, a: u32, b: u32, c: u32) -> bool {
        self.of[a as usize].iter().any(|t| {
            let t = self.tri[*t as usize];
            let k = t.iter().position(|q| *q == a).unwrap_or(0);
            t[(k + 1) % 3] == b && t[(k + 2) % 3] == c
        })
    }

    /// The net made one of edges about `long`, on the surface of `tree`.
    pub fn evened(&mut self, long: f64, tree: &Tree, rounds: usize) {
        // drawn together first, for as long as much is
        for _ in 0..40 {
            checkpoint();
            let done = self.draw_together(0.8 * long, 1.34 * long);
            if 50 * done < self.tri.len() {
                break;
            }
        }
        self.packed();
        for _ in 0..rounds {
            checkpoint();
            for _ in 0..8 {
                let longer: Vec<[u32; 2]> = (self.edges().into_iter())
                    .filter(|e| self.long(*e) > 1.34 * long)
                    .collect();
                if longer.is_empty() {
                    break;
                }
                for [a, b] in longer {
                    let to = (self.at[a as usize] + self.at[b as usize]) * 0.5;
                    self.part(a, b, to);
                }
            }
            self.draw_together(0.8 * long, 1.34 * long);
            self.six_round();
            self.relaxed(tree, long);
        }
        self.packed();
    }

    pub fn long(&self, [a, b]: [u32; 2]) -> f64 {
        (self.at[a as usize] - self.at[b as usize]).length()
    }

    fn draw_together(&mut self, short: f64, most: f64) -> usize {
        let mut list: Vec<(f64, [u32; 2])> = (self.edges().into_iter())
            .map(|e| (self.long(e), e))
            .filter(|e| e.0 < short)
            .collect();
        list.par_sort_by(|x, y| x.0.total_cmp(&y.0).then(x.1.cmp(&y.1)));
        let mut done = 0;
        for (_, [a, b]) in list {
            if self.of[a as usize].is_empty()
                || self.of[b as usize].is_empty()
                || self.on(a, b).is_empty()
                || self.long([a, b]) >= short
            {
                continue;
            }
            let (a, b) = match self.hold(a) >= self.hold(b) {
                true => (a, b),
                false => (b, a),
            };
            let to = match self.hold(a) == self.hold(b) {
                true => (self.at[a as usize] + self.at[b as usize]) * 0.5,
                false => self.at[a as usize],
            };
            let reach = (self.round(a).into_iter().chain(self.round(b)))
                .all(|q| (self.at[q as usize] - to).length() < most);
            if reach && self.may_join(a, b) && self.keeps_facing(a, b, to, 0.2) {
                self.join(a, b, to);
                done += 1;
            }
        }
        done
    }

    /// Edges turned where six come closer to meeting at every point.
    fn six_round(&mut self) {
        let want = |w: &Web, p: u32| {
            let n = w.round(p).len() as i32;
            let fair = match w.lines.get(&p) {
                Some(_) if w.of[p as usize].len() != n as usize => 4,
                _ => 6,
            };
            (n, fair)
        };
        for [a, b] in self.edges() {
            let on = self.on(a, b);
            let [(_, c), (_, d)] = on[..] else {
                continue;
            };
            if self.is_line(a, b) {
                continue;
            }
            let off = |p: u32, by: i32| {
                let (n, fair) = want(self, p);
                (n + by - fair).pow(2)
            };
            let was = off(a, 0) + off(b, 0) + off(c, 0) + off(d, 0);
            let now = off(a, -1) + off(b, -1) + off(c, 1) + off(d, 1);
            if now < was && self.round(a).len() > 3 && self.round(b).len() > 3 {
                let faces = {
                    let (x, y) = (unit(self.area(on[0].0)), unit(self.area(on[1].0)));
                    x.dot(y) > 0.7
                };
                if faces && self.turns_well(a, b, c, d) {
                    self.turn(a, b);
                }
            }
        }
    }

    /// Every free point moved to the middle of those round it, and back on the surface.
    fn relaxed(&mut self, tree: &Tree, long: f64) {
        let new: Vec<Vec3> = (0..self.at.len() as u32)
            .into_par_iter()
            .map(|p| {
                let was = self.at[p as usize];
                if self.of[p as usize].is_empty() {
                    return was;
                }
                match self.hold(p) {
                    0 => {
                        let n = unit(
                            (self.of[p as usize].iter()).fold(Vec3::ZERO, |s, t| s + self.area(*t)),
                        );
                        let round = self.round(p);
                        let mid = (round.iter()).fold(Vec3::ZERO, |s, q| s + self.at[*q as usize])
                            * (1.0 / round.len() as f64);
                        let by = mid - was;
                        seated(tree, was + by - n * by.dot(n), n, long).unwrap_or(was)
                    }
                    1 => {
                        // (along the line: to the middle between its neighbours)
                        let l = &self.lines[&p];
                        let (x, y) = (self.at[l[0] as usize], self.at[l[1] as usize]);
                        let (a, b) = ((x - was).length(), (y - was).length());
                        let by = 0.25 * (b - a).abs();
                        let to = if b > a { y } else { x };
                        let d = (to - was).length();
                        was + (to - was) * (by / d.max(1e-300)).min(0.5)
                    }
                    _ => was,
                }
            })
            .collect();
        self.at = new;
    }

    /// The dead left out.
    pub fn packed(&mut self) {
        let mut new = vec![NONE; self.at.len()];
        let mut at = Vec::new();
        for (p, here) in self.of.iter().enumerate() {
            if !here.is_empty() {
                new[p] = at.len() as u32;
                at.push(self.at[p]);
            }
        }
        self.tri.retain(|t| t[0] != NONE);
        for t in &mut self.tri {
            *t = t.map(|p| new[p as usize]);
        }
        self.of = vec![Vec::new(); at.len()];
        for (t, c) in self.tri.iter().enumerate() {
            c.iter().for_each(|p| self.of[*p as usize].push(t as u32));
        }
        self.at = at;
        self.corners = (self.corners.iter())
            .map(|p| new[*p as usize])
            .filter(|p| *p != NONE)
            .collect();
        self.lines = (std::mem::take(&mut self.lines).into_iter())
            .filter(|(p, _)| new[*p as usize] != NONE)
            .map(|(p, l)| {
                let l = l.into_iter().map(|q| new[q as usize]).collect();
                (new[p as usize], l)
            })
            .collect();
    }
}

/// The place of the surface nearest to `p` that faces about as `n` does.
pub(super) fn seated(tree: &Tree, p: Vec3, n: Vec3, within: f64) -> Option<Vec3> {
    let near = tree.near(p, 0.0, within);
    near.first()
        .map(|f| f.2)
        .filter(|f| (*f - p).length() <= within)
        .filter(|_| n.length() > 0.0)
}
