//! Even triangles over a surface that comes as a fine but uneven triangulation: edges halved
//! where they are long, drawn together where they are short, turned where the other way round is
//! better, and the nodes eased, always back onto the surface. The lines between the surface's
//! faces, its folds and its borders stay where they are.

use crate::bvh::Bvh;
use nurbix_nurbs::Vec3;
use rayon::prelude::*;
use std::collections::{HashMap, HashSet};

/// Triangles on a surface, each with the face it is on.
#[derive(Clone, Debug, Default)]
pub struct Skin {
    pub nodes: Vec<Vec3>,
    pub tris: Vec<[u32; 3]>,
    pub face: Vec<u32>,
    /// From this one on faces are uneven by themselves (a shape found in cubes): their small
    /// bends ask for no small triangles.
    pub rough: Option<u32>,
}

/// A node on a line of the surface, by the line it is on; one where lines meet or end stays.
#[derive(Clone, Copy, PartialEq, Debug)]
pub(crate) enum On {
    Face,
    Line,
    Corner,
}

/// The triangles on one edge: two on a closed surface, more where bodies touch along it.
#[derive(Clone, Copy, Debug, Default)]
pub struct Beside {
    own: [u32; 6],
    count: u8,
}

impl Beside {
    fn push(&mut self, t: u32) {
        if let Some(o) = self.own.get_mut(self.count as usize) {
            *o = t;
            self.count += 1;
        }
    }
}

impl std::ops::Deref for Beside {
    type Target = [u32];
    fn deref(&self) -> &[u32] {
        &self.own[..self.count as usize]
    }
}

/// A quick mixing of node numbers, which nobody chooses to collide.
#[derive(Default)]
pub struct Mix(u64);

impl std::hash::Hasher for Mix {
    fn finish(&self) -> u64 {
        self.0 ^ (self.0 >> 29)
    }

    fn write(&mut self, bytes: &[u8]) {
        bytes.iter().for_each(|b| self.write_u32(*b as u32));
    }

    fn write_u32(&mut self, n: u32) {
        self.0 = (self.0.rotate_left(23) ^ n as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15);
    }
}

pub(crate) type Quick = std::hash::BuildHasherDefault<Mix>;
pub type Edges = HashMap<(u32, u32), Beside, Quick>;

pub(crate) fn key(a: u32, b: u32) -> (u32, u32) {
    (a.min(b), a.max(b))
}

/// Points nearer to each other than `tol` made one, triangles left without an area by it
/// dropped.
pub fn weld(points: &[Vec3], tris: &[[u32; 3]], face: &[u32], tol: f64) -> Skin {
    let cell = |v: Vec3| [v.x, v.y, v.z].map(|c| (c / tol).round() as i64);
    let mut at: HashMap<[i64; 3], u32> = HashMap::new();
    let mut nodes: Vec<Vec3> = Vec::new();
    let to: Vec<u32> = (points.iter())
        .map(|p| {
            let c = cell(*p);
            let near = |d: [i64; 3]| at.get(&[c[0] + d[0], c[1] + d[1], c[2] + d[2]]).copied();
            let found = (0..27).find_map(|k| near([k / 9 - 1, k / 3 % 3 - 1, k % 3 - 1]));
            found.unwrap_or_else(|| {
                at.insert(c, nodes.len() as u32);
                nodes.push(*p);
                nodes.len() as u32 - 1
            })
        })
        .collect();
    let mut out = Skin {
        nodes,
        ..Skin::default()
    };
    for (t, f) in tris.iter().zip(face) {
        let t = t.map(|n| to[n as usize]);
        if t[0] != t[1] && t[1] != t[2] && t[2] != t[0] {
            out.tris.push(t);
            out.face.push(*f);
        }
    }
    out
}

impl Skin {
    fn is_rough(&self, face: u32) -> bool {
        self.rough.is_some_and(|r| face >= r)
    }

    fn normal(&self, t: [u32; 3]) -> Vec3 {
        let [a, b, c] = t.map(|n| self.nodes[n as usize]);
        (b - a).cross(c - a)
    }

    fn long(&self, a: u32, b: u32) -> f64 {
        (self.nodes[a as usize] - self.nodes[b as usize]).length()
    }

    /// The triangles on every edge.
    pub fn edges(&self) -> Edges {
        let mut out = Edges::with_capacity_and_hasher(self.tris.len() * 3 / 2, Quick::default());
        for (k, t) in self.tris.iter().enumerate() {
            for i in 0..3 {
                out.entry(key(t[i], t[(i + 1) % 3]))
                    .or_default()
                    .push(k as u32);
            }
        }
        out
    }

    /// The edges only one triangle is on, as it has them.
    pub fn border(&self) -> Vec<([u32; 2], u32)> {
        let edges = self.edges();
        let mut out = Vec::new();
        for (k, t) in self.tris.iter().enumerate() {
            for i in 0..3 {
                let e = [t[i], t[(i + 1) % 3]];
                if edges[&key(e[0], e[1])].len() == 1 {
                    out.push((e, k as u32));
                }
            }
        }
        out
    }

    /// The smallest and the average of the triangles' quality (1: even sides, 0: none).
    pub fn quality(&self) -> (f64, f64) {
        let one = |t: &[u32; 3]| quality(t.map(|n| self.nodes[n as usize]));
        let all: Vec<f64> = self.tris.iter().map(one).collect();
        let least = all.iter().copied().fold(1.0, f64::min);
        (least, all.iter().sum::<f64>() / all.len().max(1) as f64)
    }

    /// The two triangles on `a`–`b` turned to have their other two corners' side in common,
    /// if they lie flat enough for it.
    pub(crate) fn turned(&self, t: u32, o: u32, a: u32, b: u32) -> Option<[[u32; 3]; 2]> {
        let (mine, other) = (self.tris[t as usize], self.tris[o as usize]);
        let third = |t: [u32; 3]| t.into_iter().find(|n| *n != a && *n != b);
        let (c, d) = (third(mine)?, third(other)?);
        let i = mine.iter().position(|n| *n == c)?;
        let (a, b) = (mine[(i + 1) % 3], mine[(i + 2) % 3]);
        let new = [[c, a, d], [c, d, b]];
        let n = self.normal(mine) + self.normal(other);
        let q = |t: [u32; 3]| quality(t.map(|n| self.nodes[n as usize]));
        let least = (0.25f64).min(2.0 * q(mine).min(q(other)));
        let good = |t: [u32; 3]| {
            let m = self.normal(t);
            m.dot(n) > 0.9 * m.length() * n.length() && q(t) > least
        };
        (c != d && good(new[0]) && good(new[1])).then_some(new)
    }

    /// The new number of every node, `u32::MAX` for those dropped.
    fn drop_unused(&mut self) -> Vec<u32> {
        let mut to = vec![u32::MAX; self.nodes.len()];
        let mut nodes = Vec::new();
        for t in &mut self.tris {
            for n in t {
                if to[*n as usize] == u32::MAX {
                    to[*n as usize] = nodes.len() as u32;
                    nodes.push(self.nodes[*n as usize]);
                }
                *n = to[*n as usize];
            }
        }
        self.nodes = nodes;
        to
    }
}

fn quality(p: [Vec3; 3]) -> f64 {
    let (a, b, c) = (p[1] - p[0], p[2] - p[1], p[0] - p[2]);
    let l = a.dot(a) + b.dot(b) + c.dot(c);
    match l > 0.0 {
        true => 2.0 * 3f64.sqrt() * a.cross(b).length() / l,
        false => 0.0,
    }
}

/// The lines of the surface that stay: pairs of nodes.
pub(crate) struct Lines {
    edges: HashSet<(u32, u32)>,
    pub(crate) on: Vec<On>,
}

impl Lines {
    fn find(s: &Skin, was: Option<&[Vec3]>) -> Lines {
        let mut edges = HashSet::new();
        let fold = [30.0, 70.0].map(|a: f64| a.to_radians().cos());
        for (e, on) in s.edges() {
            let stays = match on[..] {
                [a, b] => {
                    let (m, n) = (s.normal(s.tris[a as usize]), s.normal(s.tris[b as usize]));
                    let fold = fold[usize::from(s.is_rough(s.face[a as usize]))];
                    s.face[a as usize] != s.face[b as usize]
                        || (was.is_none() && m.dot(n) < fold * m.length() * n.length())
                }
                _ => true,
            };
            if stays {
                edges.insert(e);
            }
        }
        let mut next: Vec<Vec<u32>> = vec![Vec::new(); s.nodes.len()];
        for (a, b) in &edges {
            next[*a as usize].push(*b);
            next[*b as usize].push(*a);
        }
        let on = (next.iter().enumerate())
            .map(|(i, n)| {
                let p = s.nodes[i];
                match n[..] {
                    [] => On::Face,
                    [a, b] => {
                        let (u, v) = (s.nodes[a as usize] - p, s.nodes[b as usize] - p);
                        match u.dot(v) > -(35f64.to_radians().cos()) * u.length() * v.length() {
                            true => On::Corner,
                            false => On::Line,
                        }
                    }
                    _ => On::Corner,
                }
            })
            .collect();
        Lines { edges, on }
    }

    pub(crate) fn has(&self, a: u32, b: u32) -> bool {
        self.edges.contains(&key(a, b))
    }
}

/// The surface as it came, to go back to.
pub(crate) struct Shape {
    bvh: HashMap<u32, Bvh>,
    /// The size the bend of the face asks for at each of its triangles.
    round: HashMap<u32, Vec<f64>>,
    /// The pieces of the lines that stay, and the size their bend asks for.
    lines: Bvh,
    bend: Vec<f64>,
}

impl Shape {
    fn new(s: &Skin, lines: &Lines, walls: Option<&[f64]>) -> Shape {
        let mut own: HashMap<u32, Vec<[Vec3; 3]>> = HashMap::new();
        let mut round: HashMap<u32, Vec<f64>> = HashMap::new();
        let mut bends = bends(s, lines);
        for (b, w) in bends
            .iter_mut()
            .zip(walls.unwrap_or(&[]))
            .filter(|b| *b.0 < f64::MAX)
        {
            // (a side leaves the round by a quarter of the wall)
            *b = b.min((2.0 * *b / 0.6 * w).sqrt());
        }
        for ((t, f), b) in s.tris.iter().zip(&s.face).zip(bends) {
            own.entry(*f)
                .or_default()
                .push(t.map(|n| s.nodes[n as usize]));
            round.entry(*f).or_default().push(b);
        }
        let mut pieces: Vec<(u32, u32)> = lines.edges.iter().copied().collect();
        pieces.sort_unstable();
        let at = |n: u32| s.nodes[n as usize];
        // twelve sides round a circle, at a node by the turn from piece to piece
        let mut next: HashMap<u32, Vec<u32>> = HashMap::new();
        for (a, b) in &pieces {
            next.entry(*a).or_default().push(*b);
            next.entry(*b).or_default().push(*a);
        }
        let turns = |n: u32| match (lines.on[n as usize], &next[&n][..]) {
            (On::Line, [a, b]) => {
                let (u, v) = (at(n) - at(*a), at(*b) - at(n));
                let turn = u.cross(v).length().atan2(u.dot(v));
                match turn > 1e-3 {
                    // (the longer of the two is that of a straight side beside the bend)
                    true => 0.52 * u.length().min(v.length()) / turn,
                    false => f64::MAX,
                }
            }
            _ => f64::MAX,
        };
        Shape {
            bend: pieces.iter().map(|e| turns(e.0).min(turns(e.1))).collect(),
            bvh: own.into_iter().map(|(f, t)| (f, Bvh::new(t))).collect(),
            round,
            lines: Bvh::new(pieces.iter().map(|e| [at(e.0), at(e.1), at(e.1)]).collect()),
        }
    }

    pub(crate) fn on_face(&self, face: u32, p: Vec3) -> Vec3 {
        self.bvh
            .get(&face)
            .and_then(|b| b.nearest(p))
            .map_or(p, |n| n.0)
    }

    /// Whether the third corner of a triangle stays clear of where the bent line its side is
    /// on really goes, for each side `on` a line.
    fn roomy(&self, t: [Vec3; 3], on: [bool; 3]) -> bool {
        (0..3).filter(|i| on[*i]).all(|i| {
            let (a, b, c) = (t[i], t[(i + 1) % 3], t[(i + 2) % 3]);
            let (mid, way) = ((a + b) * 0.5, b - a);
            let up = (c - mid) - way * ((c - mid).dot(way) / way.dot(way).max(1e-300));
            (self.on_line(mid) - mid).dot(up) <= 0.4 * up.dot(up)
        })
    }

    /// Whether a triangle faces the way the surface does there.
    fn faces_so(&self, face: u32, [a, b, c]: [Vec3; 3]) -> bool {
        let near = self
            .bvh
            .get(&face)
            .and_then(|own| Some(own.tris[own.nearest((a + b + c) / 3.0)?.1 as usize]));
        // (needles look anywhere)
        near.is_none_or(|[p, q, r]| {
            if quality([p, q, r]) < 1e-6 {
                return true;
            }
            let (m, n) = ((b - a).cross(c - a), (q - p).cross(r - p));
            m.dot(n) >= 0.3 * m.length() * n.length()
        })
    }

    /// How far the face leaves its tangent plane at `p` half of `way` on, on the mean of both
    /// ways: what the middle of an arc over `way` stands off its chord.
    pub(crate) fn sag(&self, face: u32, p: Vec3, way: Vec3) -> Vec3 {
        let Some(bvh) = self.bvh.get(&face) else {
            return Vec3::ZERO;
        };
        let Some([a, b, c]) = bvh.nearest(p).map(|n| bvh.tris[n.1 as usize]) else {
            return Vec3::ZERO;
        };
        let n = (b - a).cross(c - a);
        let n = n / n.length().max(1e-300);
        let half = (way - n * way.dot(n)) * 0.5;
        let off = |q: Vec3| bvh.nearest(q).map_or(0.0, |m| (m.0 - q).dot(n));
        n * (-0.5 * (off(p + half) + off(p - half)))
    }

    pub(crate) fn on_line(&self, p: Vec3) -> Vec3 {
        self.lines.nearest(p).map_or(p, |n| n.0)
    }
}

/// The size every triangle's bend towards those beside it asks for: ten sides round a circle.
fn bends(s: &Skin, lines: &Lines) -> Vec<f64> {
    let mut out = vec![f64::MAX; s.tris.len()];
    for ((a, b), on) in s.edges() {
        let ([t, o], false) = (&on[..], lines.has(a, b)) else {
            continue;
        };
        let (m, n) = (s.normal(s.tris[*t as usize]), s.normal(s.tris[*o as usize]));
        let long = s.long(a, b);
        // (how high the two stand on their side; needles say nothing)
        let (g, h) = (m.length() / long, n.length() / long);
        if g.min(h) < 1e-2 * long.min(g.max(h)) {
            continue;
        }
        let turn = m.cross(n).length().atan2(m.dot(n));
        if turn > 1e-3 {
            let by = 0.6 * 0.5 * (g + h) / turn;
            for t in [*t, *o] {
                out[t as usize] = out[t as usize].min(by);
            }
        }
    }
    out
}

/// How small triangles get at bends, as a share of the size wanted, unless told otherwise.
pub const FINE: f64 = 0.2;

/// The size at a bend that asks for `bend` where `size` is wanted: no less than its share
/// `fine`, but not so large that the bend is lost.
fn bent_size(bend: f64, size: f64, fine: f64) -> f64 {
    size.min(bend.max((fine * size).min(3.0 * bend)))
}

/// [`bent_size`] of a face that is uneven by itself.
fn rough_size(bend: f64, size: f64) -> f64 {
    size.min(bend.max(0.6 * size))
}

/// About how many triangles [`even`] makes of a surface for elements inside of it.
pub fn count(s: &Skin, size: &dyn Fn(u32) -> f64, fine: f64) -> f64 {
    let lines = Lines::find(s, None);
    let bends = bends(s, &lines);
    let own = s.tris.iter().zip(&s.face).zip(bends);
    own.map(|((t, f), b)| {
        let h = match s.is_rough(*f) {
            true => rough_size(b, size(*f)),
            false => bent_size(b, size(*f), fine),
        };
        0.5 * s.normal(*t).length() / (0.4 * h * h)
    })
    .sum()
}

/// Even triangles of about the size `size` gives for a face (never larger near one that needs
/// them smaller) over the surface `s`.
pub fn even(s: &Skin, size: &dyn Fn(u32) -> f64) -> Skin {
    even_on(s, size, FINE, None).0
}

/// [`even`], with the lines that stayed and the surface as it came. `walls` tells how thick
/// what is behind each triangle is: a round wall gets triangles that stay well inside of it.
pub(crate) fn even_on(
    s: &Skin,
    size: &dyn Fn(u32) -> f64,
    fine: f64,
    walls: Option<&[f64]>,
) -> (Skin, Lines, Shape) {
    let mut s = s.clone();
    s.drop_unused();
    let mut lines = Lines::find(&s, None);
    let shape = Shape::new(&s, &lines, walls);
    // folds inside a face are lines from here on: told apart by giving their sides other faces
    // would lose the face, so they are carried along as edges
    let sizes: HashMap<u32, f64> = (s.face.iter().copied().collect::<HashSet<_>>().into_iter())
        .map(|f| (f, size(f)))
        .collect();
    for round in 0..10 {
        let want = wanted(&s, &sizes, fine, &lines, &shape);
        if round == 0 {
            // (halved as they come, the needles of a fine triangulation make far too many)
            draw_together(&mut s, &mut lines, &want, &shape);
        }
        split(
            &mut s,
            &mut lines,
            want,
            &shape,
            if round < 6 { 2 } else { 12 },
        );
        flip(&mut s, &lines, &shape);
        let want = wanted(&s, &sizes, fine, &lines, &shape);
        draw_together(&mut s, &mut lines, &want, &shape);
        flip(&mut s, &lines, &shape);
        flat_out(&mut s, &mut lines, &shape);
        for _ in 0..if round == 9 { 4 } else { 2 } {
            ease(&mut s, &lines, &shape);
        }
    }
    flip(&mut s, &lines, &shape);
    flat_out(&mut s, &mut lines, &shape);
    let to = s.drop_unused();
    let new = |n: u32| to[n as usize];
    let mut on = vec![On::Face; s.nodes.len()];
    for (k, o) in lines
        .on
        .iter()
        .enumerate()
        .filter(|(k, _)| to[*k] != u32::MAX)
    {
        on[to[k] as usize] = *o;
    }
    let edges = lines.edges.iter().map(|(a, b)| (new(*a), new(*b)));
    let edges = edges
        .filter(|e| e.0 != u32::MAX && e.1 != u32::MAX)
        .map(|e| key(e.0, e.1))
        .collect();
    (s, Lines { edges, on }, shape)
}

/// The side `(a, b)` of the triangles `on` halved at `mid`.
pub(crate) fn halve(s: &mut Skin, lines: &mut Lines, (a, b): (u32, u32), on: &[u32], mid: Vec3) {
    let line = lines.has(a, b);
    let m = s.nodes.len() as u32;
    s.nodes.push(mid);
    lines.on.push(if line { On::Line } else { On::Face });
    if line {
        lines.edges.remove(&key(a, b));
        lines.edges.extend([key(a, m), key(b, m)]);
    }
    for &t in on {
        let own = s.tris[t as usize];
        s.tris[t as usize] = own.map(|n| if n == b { m } else { n });
        s.tris.push(own.map(|n| if n == a { m } else { n }));
        s.face.push(s.face[t as usize]);
    }
}

/// The size wanted at every node: that of its faces, growing by half of the way from there.
fn wanted(
    s: &Skin,
    sizes: &HashMap<u32, f64>,
    fine: f64,
    lines: &Lines,
    shape: &Shape,
) -> Vec<f64> {
    let mut out = vec![f64::MAX; s.nodes.len()];
    let bent: Vec<f64> = (s.tris.par_iter().zip(&s.face))
        .map(|(t, f)| {
            let [a, b, c] = t.map(|n| s.nodes[n as usize]);
            let near = shape
                .bvh
                .get(f)
                .and_then(|b_| b_.nearest((a + b + c) / 3.0));
            let by = near.map_or(f64::MAX, |n| shape.round[f][n.1 as usize]);
            match s.is_rough(*f) {
                true => rough_size(by, sizes[f]),
                false => bent_size(by, sizes[f], fine),
            }
        })
        .collect();
    let mut rough = vec![false; s.nodes.len()];
    for ((t, f), w) in s.tris.iter().zip(&s.face).zip(&bent) {
        for n in t {
            out[*n as usize] = out[*n as usize].min(*w);
            rough[*n as usize] |= s.is_rough(*f);
        }
    }
    out.par_iter_mut().enumerate().for_each(|(i, w)| {
        if lines.on[i] == On::Line {
            let bend = shape
                .lines
                .nearest(s.nodes[i])
                .map_or(f64::MAX, |n| shape.bend[n.1 as usize]);
            *w = match rough[i] {
                true => rough_size(bend, *w),
                false => bent_size(bend, *w, fine),
            };
        }
    });
    for _ in 0..12 {
        let mut same = true;
        for t in &s.tris {
            for i in 0..3 {
                let (a, b) = (t[i], t[(i + 1) % 3]);
                let far = 0.5 * s.long(a, b);
                for (a, b) in [(a as usize, b as usize), (b as usize, a as usize)] {
                    if out[a] > out[b] + far {
                        out[a] = out[b] + far;
                        same = false;
                    }
                }
            }
        }
        if same {
            break;
        }
    }
    out
}

fn split(s: &mut Skin, lines: &mut Lines, mut want: Vec<f64>, shape: &Shape, sweeps: usize) {
    // (needles halved all the way at once make far too many: a few halvings, then the rest is
    // turned and drawn together)
    for round in 0..sweeps {
        let edges = s.edges();
        let mut long: Vec<(f64, (u32, u32))> = (edges.keys())
            .filter_map(|&(a, b)| {
                let by = s.long(a, b) / want[a as usize].min(want[b as usize]);
                (by > 4.0 / 3.0).then_some((by, (a, b)))
            })
            .collect();
        if long.is_empty() {
            return;
        }
        if round > 2 && long.len() < edges.len() / 500 {
            return;
        }
        long.sort_by(|a, b| b.0.total_cmp(&a.0).then(a.1.cmp(&b.1)));
        let mut done = vec![false; s.tris.len()];
        for (_, (a, b)) in long {
            let on = &edges[&(a, b)];
            if on.iter().any(|t| done[*t as usize]) {
                continue;
            }
            let chord = (s.nodes[a as usize] + s.nodes[b as usize]) * 0.5;
            let mid = match lines.has(a, b) {
                true => shape.on_line(chord),
                false => shape.on_face(s.face[on[0] as usize], chord),
            };
            // (where a corner is in the way of the bend, for now on the straight side)
            let fits = on.iter().all(|t| {
                let own = s.tris[*t as usize];
                let least = 0.3 * quality(own.map(|m| s.nodes[m as usize]));
                [a, b].into_iter().all(|n| {
                    let p = own.map(|m| if m == n { mid } else { s.nodes[m as usize] });
                    quality(p) > least && shape.faces_so(s.face[*t as usize], p)
                })
            });
            let mid = if fits { mid } else { chord };
            want.push(0.5 * (want[a as usize] + want[b as usize]));
            halve(s, lines, (a, b), on, mid);
            on.iter().for_each(|t| done[*t as usize] = true);
            done.resize(s.tris.len(), true);
        }
    }
}

fn draw_together(s: &mut Skin, lines: &mut Lines, want: &[f64], shape: &Shape) {
    for _ in 0..12 {
        let mut about: Vec<Vec<u32>> = vec![Vec::new(); s.nodes.len()];
        for (k, t) in s.tris.iter().enumerate() {
            t.iter().for_each(|n| about[*n as usize].push(k as u32));
        }
        let edges = s.edges();
        let mut short: Vec<(f64, (u32, u32))> = (edges.keys())
            .filter_map(|&(a, b)| {
                let by = s.long(a, b) / want[a as usize].min(want[b as usize]);
                (by < 0.8).then_some((by, (a, b)))
            })
            .collect();
        short.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
        let mut done = vec![false; s.tris.len()];
        let mut gone = vec![false; s.tris.len()];
        let mut any = false;
        for (_, (a, b)) in short {
            let near = || about[a as usize].iter().chain(&about[b as usize]);
            if near().any(|t| done[*t as usize]) {
                continue;
            }
            // which of the two goes to the other, and where the one left stands
            let line = lines.has(a, b);
            let free = |n: u32| match lines.on[n as usize] {
                On::Face => true,
                On::Line => line,
                On::Corner => false,
            };
            let (from, to, at) = match (free(a), free(b)) {
                (false, false) => continue,
                (true, false) => (a, b, s.nodes[b as usize]),
                (false, true) => (b, a, s.nodes[a as usize]),
                (true, true) if lines.on[a as usize] == lines.on[b as usize] => {
                    // (a line may bend: the middle would leave it)
                    match line {
                        true => (b, a, s.nodes[a as usize]),
                        false => (b, a, (s.nodes[a as usize] + s.nodes[b as usize]) * 0.5),
                    }
                }
                (true, true) => match lines.on[a as usize] {
                    On::Line => (b, a, s.nodes[a as usize]),
                    _ => (a, b, s.nodes[b as usize]),
                },
            };
            if !may_join(s, lines, &about, &edges, shape, from, to, at, want) {
                continue;
            }
            for &t in near() {
                done[t as usize] = true;
            }
            for &t in &about[from as usize] {
                let own = s.tris[t as usize];
                match own.contains(&to) {
                    true => gone[t as usize] = true,
                    false => s.tris[t as usize] = own.map(|n| if n == from { to } else { n }),
                }
            }
            let mine: Vec<u32> = (about[from as usize].iter())
                .flat_map(|t| s.tris[*t as usize])
                .filter(|n| *n != to && lines.has(from, *n))
                .collect();
            for n in mine {
                lines.edges.remove(&key(from, n));
                lines.edges.insert(key(to, n));
            }
            lines.edges.remove(&key(from, to));
            s.nodes[to as usize] = at;
            any = true;
        }
        let mut k = 0;
        s.tris.retain(|_| {
            k += 1;
            !gone[k - 1]
        });
        k = 0;
        s.face.retain(|_| {
            k += 1;
            !gone[k - 1]
        });
        if !any {
            return;
        }
    }
}

/// Whether `from` may be drawn onto `to` standing at `at`: no triangle turned over or made
/// worse than thin, no side grown long, and the surface still one surface.
#[allow(clippy::too_many_arguments)]
fn may_join(
    s: &Skin,
    lines: &Lines,
    about: &[Vec<u32>],
    edges: &Edges,
    shape: &Shape,
    from: u32,
    to: u32,
    at: Vec3,
    want: &[f64],
) -> bool {
    let ring = |n: u32| -> HashSet<u32> {
        let all = about[n as usize].iter().flat_map(|t| s.tris[*t as usize]);
        all.filter(|m| *m != n).collect()
    };
    let (a, b) = (ring(from), ring(to));
    let both: Vec<u32> = a.intersection(&b).copied().collect();
    let on = &edges[&key(from, to)];
    if both.len() != on.len() {
        return false;
    }
    // two lines are never made one, and a node inside a face not put on a line's far side
    if both
        .iter()
        .any(|n| lines.has(from, *n) || (lines.has(to, *n) && lines.has(from, to)))
    {
        return false;
    }
    if lines.on[from as usize] == On::Line {
        let far = a.iter().filter(|n| **n != to && lines.has(from, **n));
        for n in far {
            // (the line straightened there must not leave its curve by much)
            let (p, q, r) = (at, s.nodes[from as usize], s.nodes[*n as usize]);
            let way = r - p;
            let off = (q - p).cross(way).length() / way.length().max(1e-300);
            if off > 0.08 * way.length() || b.contains(n) {
                return false;
            }
        }
    }
    for n in &a {
        // (one long already may stay as long)
        let long = (s.nodes[*n as usize] - at).length();
        if *n != to
            && long
                > (4.0 / 3.0 * want[*n as usize].min(want[to as usize]))
                    .max(1.02 * s.long(from, *n))
        {
            return false;
        }
    }
    for (n, other) in [(from, to), (to, from)] {
        for &t in &about[n as usize] {
            let own = s.tris[t as usize];
            if own.contains(&other) {
                continue;
            }
            let was = own.map(|m| s.nodes[m as usize]);
            let now = own.map(|m| if m == n { at } else { s.nodes[m as usize] });
            let (m, k) = (
                (was[1] - was[0]).cross(was[2] - was[0]),
                (now[1] - now[0]).cross(now[2] - now[0]),
            );
            let (had, has) = (quality(was), quality(now));
            if m.dot(k) <= 0.7 * m.length() * k.length()
                || has < 0.25 * had.min(0.4)
                || has < 0.9 * had.min(0.06)
            {
                return false;
            }
            // (a line drawn along comes with the node on it)
            let line = |i: usize| {
                let (p, q) = (own[i], own[(i + 1) % 3]);
                lines.has(p, q)
            };
            if !shape.faces_so(s.face[t as usize], now)
                || !shape.roomy(now, [line(0), line(1), line(2)])
            {
                return false;
            }
        }
    }
    true
}

fn flip(s: &mut Skin, lines: &Lines, shape: &Shape) {
    for _ in 0..12 {
        let edges = s.edges();
        let mut order: Vec<(u32, u32)> = edges.keys().copied().collect();
        order.sort_unstable();
        let mut done = vec![false; s.tris.len()];
        let mut made: HashSet<(u32, u32)> = HashSet::new();
        let mut any = false;
        for (a, b) in order {
            let [t, o] = edges[&(a, b)][..] else { continue };
            if done[t as usize] || done[o as usize] || lines.has(a, b) {
                continue;
            }
            let (t, o) = (t as usize, o as usize);
            let mine_at = t;
            let (mine, other) = (s.tris[t], s.tris[o]);
            let third = |t: [u32; 3]| t.into_iter().find(|n| *n != a && *n != b).unwrap_or(a);
            let (c, d) = (third(mine), third(other));
            if c == d || edges.contains_key(&key(c, d)) || made.contains(&key(c, d)) {
                continue;
            }
            // (a, b as the first triangle has them)
            let i = mine.iter().position(|n| *n == c).unwrap_or(0);
            let (a, b) = (mine[(i + 1) % 3], mine[(i + 2) % 3]);
            let new = [[c, a, d], [c, d, b]];
            let q = |t: [u32; 3]| quality(t.map(|n| s.nodes[n as usize]));
            let (was, now) = (q(mine).min(q(other)), q(new[0]).min(q(new[1])));
            if now <= was + 1e-6 {
                continue;
            }
            let n = s.normal(mine) + s.normal(other);
            let flat = |t: [u32; 3]| {
                let m = s.normal(t);
                m.dot(n) > 0.9 * m.length() * n.length()
            };
            // (triangles that already lie badly may turn if they lie better after it)
            if !(flat(new[0]) && flat(new[1])) {
                continue;
            }
            let good = |t: [u32; 3]| {
                let p = t.map(|n| s.nodes[n as usize]);
                shape.faces_so(s.face[mine_at], p)
                    && shape.roomy(p, [0, 1, 2].map(|i| lines.has(t[i], t[(i + 1) % 3])))
            };
            if !(good(new[0]) && good(new[1])) {
                continue;
            }
            (s.tris[t], s.tris[o]) = (new[0], new[1]);
            (done[t], done[o]) = (true, true);
            made.insert(key(c, d));
            any = true;
        }
        if !any {
            return;
        }
    }
}

/// Triangles without a height, their third corner on their longest side, taken out: across a
/// line of the surface the one beyond is parted there instead.
fn flat_out(s: &mut Skin, lines: &mut Lines, shape: &Shape) {
    for _ in 0..6 {
        let edges = s.edges();
        let mut done = vec![false; s.tris.len()];
        let mut gone: Vec<usize> = Vec::new();
        for t in 0..s.tris.len() {
            let own = s.tris[t];
            if done[t] || quality(own.map(|n| s.nodes[n as usize])) > 0.02 {
                continue;
            }
            let long = |i: usize| s.long(own[i], own[(i + 1) % 3]);
            let i = (0..3)
                .max_by(|a, b| long(*a).total_cmp(&long(*b)))
                .unwrap_or(0);
            let (a, b, c) = (own[i], own[(i + 1) % 3], own[(i + 2) % 3]);
            // (a needle has a short side instead: that is for drawing together)
            if long((i + 1) % 3).min(long((i + 2) % 3)) < 0.02 * long(i) {
                continue;
            }
            let [p, q] = edges[&key(a, b)][..] else {
                continue;
            };
            let o = if p as usize == t {
                q as usize
            } else {
                p as usize
            };
            let Some(d) = s.tris[o].into_iter().find(|n| *n != a && *n != b) else {
                continue;
            };
            if done[o] || d == c || edges.contains_key(&key(c, d)) {
                continue;
            }
            // (parting a line, the corner comes to be on it: only one free to go there may)
            let line = lines.has(a, b);
            let was = s.nodes[c as usize];
            if line {
                if lines.on[c as usize] != On::Face {
                    continue;
                }
                s.nodes[c as usize] = shape.on_line(was);
            }
            let beyond = s.normal(s.tris[o]);
            let good = |f: u32, t: [u32; 3]| {
                let p = t.map(|n| s.nodes[n as usize]);
                let on = [0, 1, 2].map(|i| (t[i], t[(i + 1) % 3])).map(|(p, q)| {
                    lines.has(p, q) || line && [(a, c), (c, b), (c, a), (b, c)].contains(&(p, q))
                });
                let m = s.normal(t);
                quality(p) > 1e-3
                    && (f != s.face[o] || m.dot(beyond) > 0.3 * m.length() * beyond.length())
                    && shape.faces_so(f, p)
                    && shape.roomy(p, on)
            };
            let about = (0..s.tris.len()).filter(|k| line && *k != t && s.tris[*k].contains(&c));
            let fits = good(s.face[o], [b, c, d])
                && good(s.face[o], [c, a, d])
                && about.into_iter().all(|k| good(s.face[k], s.tris[k]));
            if !fits {
                s.nodes[c as usize] = was;
                continue;
            }
            // the one beyond, (b, a, d), in two at c
            s.tris[o] = [b, c, d];
            s.tris[t] = [c, a, d];
            if line {
                lines.edges.remove(&key(a, b));
                lines.edges.extend([key(a, c), key(c, b)]);
                lines.on[c as usize] = On::Line;
            }
            s.face[t] = s.face[o];
            (done[t], done[o]) = (true, true);
            gone.push(t);
        }
        if gone.is_empty() {
            return;
        }
    }
}

fn ease(s: &mut Skin, lines: &Lines, shape: &Shape) {
    let mut about: Vec<Vec<u32>> = vec![Vec::new(); s.nodes.len()];
    for (k, t) in s.tris.iter().enumerate() {
        t.iter().for_each(|n| about[*n as usize].push(k as u32));
    }
    let moved: Vec<Option<Vec3>> = (0..s.nodes.len())
        .into_par_iter()
        .map(|i| {
            let (p, own) = (s.nodes[i], &about[i]);
            if own.is_empty() || lines.on[i] == On::Corner {
                return None;
            }
            let to = if lines.on[i] == On::Line {
                let mut ends: Vec<u32> = (own.iter())
                    .flat_map(|t| s.tris[*t as usize])
                    .filter(|n| *n != i as u32 && lines.has(i as u32, *n))
                    .collect();
                ends.sort_unstable();
                ends.dedup();
                let [a, b] = ends[..] else { return None };
                shape.on_line(p * 0.5 + (s.nodes[a as usize] + s.nodes[b as usize]) * 0.25)
            } else {
                // the middles of the triangles about it, by their area
                let (mut sum, mut all) = (Vec3::ZERO, 0.0);
                for t in own {
                    let t = s.tris[*t as usize];
                    let w = s.normal(t).length();
                    let c = t.iter().fold(Vec3::ZERO, |a, n| a + s.nodes[*n as usize]) / 3.0;
                    sum += c * w;
                    all += w;
                }
                if all <= 0.0 {
                    return None;
                }
                shape.on_face(s.face[own[0] as usize], p + (sum / all - p) * 0.8)
            };
            Some(to)
        })
        .collect();
    // one after another, each only when it does no harm where the others now are
    for (i, to) in moved.into_iter().enumerate() {
        let Some(to) = to else { continue };
        let was = s.nodes[i];
        let state = |s: &Skin| {
            let all = about[i].iter().map(|t| s.tris[*t as usize]);
            all.map(|t| (quality(t.map(|n| s.nodes[n as usize])), s.normal(t)))
                .collect::<Vec<_>>()
        };
        let before = state(s);
        s.nodes[i] = to;
        let after = state(s);
        let least = |v: &[(f64, Vec3)]| v.iter().map(|q| q.0).fold(1.0, f64::min);
        let turned = (before.iter().zip(&after))
            .any(|(a, b)| a.0 > 1e-3 && a.1.dot(b.1) <= 0.5 * a.1.length() * b.1.length());
        let wrong = || {
            let all = about[i]
                .iter()
                .map(|t| (s.face[*t as usize], s.tris[*t as usize]));
            let faces = |(f, t): (u32, [u32; 3])| {
                let p = t.map(|n| s.nodes[n as usize]);
                shape.faces_so(f, p)
                    && shape.roomy(p, [0, 1, 2].map(|i| lines.has(t[i], t[(i + 1) % 3])))
            };
            !all.into_iter().all(faces)
        };
        // (looked up only where one has begun to turn)
        let leans = (before.iter().zip(&after))
            .any(|(a, b)| a.1.dot(b.1) <= 0.98 * a.1.length() * b.1.length());
        let look = leans || lines.on[i] != On::Face || least(&after) < 0.3;
        if turned || least(&after) < 0.9 * least(&before).min(0.6) || look && wrong() {
            s.nodes[i] = was;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::TAU;

    fn area(s: &Skin, face: u32) -> f64 {
        let own = s.tris.iter().zip(&s.face).filter(|t| *t.1 == face);
        own.map(|t| 0.5 * s.normal(*t.0).length()).sum()
    }

    /// Every edge with its two triangles, but the border's.
    fn whole(s: &Skin, border: f64) {
        for (e, on) in s.edges() {
            assert!(on.len() <= 2, "{e:?} is on {} triangles", on.len());
        }
        let long: f64 = s.border().iter().map(|e| s.long(e.0[0], e.0[1])).sum();
        assert!(
            (long - border).abs() <= 2e-3 * border.max(1e-9),
            "border {long} for {border}"
        );
    }

    #[test]
    fn a_plate_with_two_faces_and_a_hole_gets_even_triangles() {
        // 100 × 60, a hole of 20 in it, the face on the right its own
        let n = 48;
        let mut s = Skin::default();
        for (r, corner) in [(10.0, false), (0.0, true)] {
            for k in 0..n {
                let a = TAU * k as f64 / n as f64;
                let (c, d) = (a.cos(), a.sin());
                s.nodes.push(match corner {
                    false => Vec3::new(30.0 + r * c, 30.0 + r * d, 0.0),
                    true => {
                        let by = 30.0 / c.abs().max(d.abs());
                        Vec3::new(30.0 + by * c, 30.0 + by * d, 0.0)
                    }
                });
            }
        }
        for k in 0..n {
            let j = (k + 1) % n;
            s.tris.extend([[k, n + k, n + j], [k, n + j, j]]);
            s.face.extend([0, 0]);
        }
        let b = s.nodes.len() as u32;
        s.nodes.extend(
            [[60.0, 0.0], [100.0, 0.0], [100.0, 60.0], [60.0, 60.0]]
                .map(|p| Vec3::new(p[0], p[1], 0.0)),
        );
        // (a fan along the shared side, so that its nodes are met)
        let side: Vec<u32> = (0..n)
            .filter(|k| (s.nodes[(n + k) as usize].x - 60.0).abs() < 1e-9)
            .map(|k| n + k)
            .collect();
        let mut side = side;
        side.sort_by(|a, b| s.nodes[*a as usize].y.total_cmp(&s.nodes[*b as usize].y));
        for w in side.windows(2) {
            s.tris.push([w[0], b + 1, w[1]]);
            s.face.push(1);
        }
        s.tris.push([b + 3, b + 1, b + 2]);
        s.face.push(1);
        let s = weld(&s.nodes, &s.tris, &s.face, 1e-6);
        let e = even(&s, &|_| 5.0);
        whole(&e, 320.0 + TAU * 10.0);
        assert!((area(&e, 1) - 2400.0).abs() < 1e-6, "{}", area(&e, 1));
        // (twelve sides round the hole at the least)
        assert!(
            (area(&e, 0) - (3600.0 - 314.16)).abs() < 14.5,
            "{}",
            area(&e, 0)
        );
        let small = even(&s, &|_| 25.0);
        assert!(
            (area(&small, 0) - (3600.0 - 314.16)).abs() < 14.5,
            "{}",
            area(&small, 0)
        );
        let (least, usual) = e.quality();
        eprintln!(
            "plate: {} triangles, quality {least:.2} at least, {usual:.2} on average",
            e.tris.len()
        );
        assert!(least > 0.35 && usual > 0.9, "{least} {usual}");
        assert!((e.tris.len() as f64) < 2.4 * 5686.0 / (0.433 * 25.0));
        assert!(e.tris.iter().all(|t| e.normal(*t).z > 0.0));
    }

    #[test]
    fn a_fine_bend_between_two_plates_keeps_its_shape() {
        // two walls 60 × 40 joined by a bend of radius 5, meshed as a CAD tessellation is
        let cuts = 24;
        let mut s = Skin::default();
        let mut line = vec![Vec3::new(-60.0, 0.0, 0.0)];
        line.extend((0..=cuts).map(|k| {
            let a = TAU / 4.0 * k as f64 / cuts as f64;
            Vec3::new(5.0 * a.sin(), 0.0, 5.0 - 5.0 * a.cos())
        }));
        line.push(Vec3::new(5.0, 0.0, 65.0));
        for p in &line {
            s.nodes.extend([*p, *p + Vec3::new(0.0, 40.0, 0.0)]);
        }
        for k in 0..line.len() as u32 - 1 {
            let [a, b, c, d] = [2 * k, 2 * k + 2, 2 * k + 3, 2 * k + 1];
            s.tris.extend([[a, b, c], [a, c, d]]);
            let f = [0, 1, 2][usize::from(k > 0) + usize::from(k as usize == line.len() - 2)];
            s.face.extend([f, f]);
        }
        let e = even(&s, &|f| if f == 1 { 2.0 } else { 6.0 });
        whole(&e, 2.0 * (120.0 + 5.0 * TAU / 4.0) + 80.0);
        assert!((area(&e, 0) - 2400.0).abs() < 1e-6);
        let bend = 40.0 * 5.0 * TAU / 4.0;
        assert!(
            (area(&e, 1) - bend).abs() < 0.01 * bend,
            "{} for {bend}",
            area(&e, 1)
        );
        let (least, usual) = e.quality();
        eprintln!(
            "bend: {} triangles, quality {least:.2} at least, {usual:.2} on average",
            e.tris.len()
        );
        assert!(least > 0.3 && usual > 0.85, "{least} {usual}");
        for t in 0..e.tris.len() {
            if e.face[t] == 1 {
                for n in e.tris[t] {
                    let p = e.nodes[n as usize];
                    assert!((p.x.hypot(p.z - 5.0) - 5.0).abs() < 0.02, "{p:?}");
                }
            }
        }
    }
}
