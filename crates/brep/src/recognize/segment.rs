//! The triangles of a mesh sorted by the surface they lie on.
//!
//! A curved face is grown from the triangles round one of its edges: a surface through all their
//! corners is looked for, then every neighbour whose corners lie on it too is taken in, the
//! surface being fitted again as the patch grows (a small one tells the surface badly). Corners
//! of a mesh made from a CAD solid lie on its surfaces but for the rounding of the numbers in
//! the file, so this is done with that tolerance first, and with the one asked for afterwards,
//! for files that are not so exact.

use super::fit::{
    cone_about, mean, refined, simple_starts, torus_starts, unit, with_axis, Facet, Kind,
};
use nurbix_nurbs::Vec3;
use rayon::prelude::*;
use std::collections::{BTreeMap, VecDeque};

/// Neighbouring facets of one curved face turn by less than this (a circle of ten sides or
/// more: those of a small round are often no more).
const SHARP: f64 = 0.654;
pub(super) const NONE: u32 = u32::MAX;

/// A mesh with its triangles' neighbours.
pub(crate) struct Mesh<'a> {
    pub(crate) v: &'a [Vec3],
    pub(crate) t: Vec<[u32; 3]>,
    pub(crate) facets: Vec<Facet>,
    /// The least height of each triangle.
    low: Vec<f64>,
    /// The triangle across the edge from corner k to the next, and how far it is turned.
    next: Vec<[u32; 3]>,
    bend: Vec<[f64; 3]>,
    /// The triangles at each vertex.
    start: Vec<u32>,
    star: Vec<u32>,
}

impl<'a> Mesh<'a> {
    pub(crate) fn new(v: &'a [Vec3], triangles: &[[u32; 3]]) -> Mesh<'a> {
        let turned = |t: &[u32; 3]| {
            let [a, b, c] = t.map(|i| v[i as usize]);
            (a, b, c, (b - a).cross(c - a))
        };
        // (one without an area stays where its corners are three: it closes the mesh)
        let t: Vec<[u32; 3]> = (triangles.iter().copied())
            .filter(|t| t[0] != t[1] && t[1] != t[2] && t[2] != t[0])
            .collect();
        let facets: Vec<Facet> = (t.iter().map(turned))
            .map(|(a, b, c, n)| Facet {
                mid: (a + b + c) * (1.0 / 3.0),
                n: match n.length() > 1e-9 * (b - a).dot(b - a).max((c - a).dot(c - a)) {
                    true => unit(n),
                    false => Vec3::ZERO,
                },
                area: 0.5 * n.length(),
            })
            .collect();
        let low = (t.iter().zip(&facets))
            .map(|(t, f)| {
                let (a, b, c, _) = turned(t);
                let long = [b - a, c - b, a - c].map(|e| e.length());
                2.0 * f.area / long.into_iter().fold(1e-300, f64::max)
            })
            .collect();
        let mut edges: Vec<(u32, u32, u32, u8)> = Vec::with_capacity(3 * t.len());
        for (i, tri) in t.iter().enumerate() {
            for k in 0..3 {
                let (a, b) = (tri[k], tri[(k + 1) % 3]);
                edges.push((a.min(b), a.max(b), i as u32, k as u8));
            }
        }
        edges.sort_unstable();
        let mut next = vec![[NONE; 3]; t.len()];
        let mut bend = vec![[std::f64::consts::PI; 3]; t.len()];
        for pair in edges.chunk_by(|x, y| (x.0, x.1) == (y.0, y.1)) {
            if let [(_, _, i, k), (_, _, j, l)] = *pair {
                let (n, m) = (facets[i as usize].n, facets[j as usize].n);
                let by = n.cross(m).length().atan2(n.dot(m));
                (next[i as usize][k as usize], next[j as usize][l as usize]) = (j, i);
                (bend[i as usize][k as usize], bend[j as usize][l as usize]) = (by, by);
            }
        }
        let mut start = vec![0u32; v.len() + 1];
        for &c in t.iter().flatten() {
            start[c as usize + 1] += 1;
        }
        for i in 0..v.len() {
            start[i + 1] += start[i];
        }
        let mut at = start.clone();
        let mut star = vec![0; 3 * t.len()];
        for (i, tri) in t.iter().enumerate() {
            for &c in tri {
                star[at[c as usize] as usize] = i as u32;
                at[c as usize] += 1;
            }
        }
        Mesh {
            v,
            t,
            facets,
            low,
            next,
            bend,
            start,
            star,
        }
    }

    pub(crate) fn star(&self, v: u32) -> &[u32] {
        &self.star[self.start[v as usize] as usize..self.start[v as usize + 1] as usize]
    }

    fn corners(&self, t: u32) -> [Vec3; 3] {
        self.t[t as usize].map(|i| self.v[i as usize])
    }

    /// The corners of `tris`, each once.
    pub(super) fn points(&self, tris: &[u32]) -> Vec<Vec3> {
        let mut all: Vec<u32> = tris.iter().flat_map(|&t| self.t[t as usize]).collect();
        all.sort_unstable();
        all.dedup();
        all.into_iter().map(|i| self.v[i as usize]).collect()
    }

    fn across(&self, t: u32) -> impl Iterator<Item = (u32, f64)> + '_ {
        let (next, bend) = (self.next[t as usize], self.bend[t as usize]);
        (0..3)
            .map(move |k| (next[k], bend[k]))
            .filter(|x| x.0 != NONE)
    }

    /// Whether the triangle `t` is but a line.
    pub(super) fn thin(&self, t: u32) -> bool {
        self.facets[t as usize].n == Vec3::ZERO
    }

    /// The triangles that are but lines given the tag of a neighbour, that along the longest
    /// side if it can be.
    pub(super) fn thin_ones_with_others(&self, tags: &mut [u32]) {
        let mut left: Vec<u32> = (0..self.t.len() as u32).filter(|t| self.thin(*t)).collect();
        for t in &left {
            tags[*t as usize] = NONE;
        }
        for _ in 0..left.len() {
            let before = left.len();
            left.retain(|&t| {
                let p = self.corners(t);
                let of = |k: usize| (p[(k + 1) % 3] - p[k]).length();
                let known = (0..3).filter(|&k| {
                    let s = self.next[t as usize][k];
                    s != NONE && tags[s as usize] != NONE
                });
                let Some(k) = known.max_by(|&i, &j| of(i).total_cmp(&of(j))) else {
                    return true;
                };
                tags[t as usize] = tags[self.next[t as usize][k] as usize];
                false
            });
            if left.is_empty() || left.len() == before {
                break;
            }
        }
        // (a clump of nothing else: any tag will do)
        for t in left {
            tags[t as usize] = 0;
        }
    }

    /// Whether the triangle `t`, its corners on the surface `kind`, is part of a flat there (that
    /// of a shaft has its corners on the shaft, a disc in the hollow of a ring its on the ring):
    /// it goes on level over a side that is farther off the surface than `usual`.
    fn flat_on(&self, kind: &Kind, t: u32, usual: (f64, f64)) -> bool {
        let p = self.corners(t);
        (0..3).any(|k| {
            self.next[t as usize][k] != NONE
                && self.bend[t as usize][k] < 2e-3
                && self.coarse(kind, (p[k] + p[(k + 1) % 3]) * 0.5, usual) > 1.0
        })
    }

    /// Whether the triangle `t` is as fine on the surface `kind` as those there usually are, or
    /// one of the coarser ones at an edge.
    fn as_fine(&self, kind: &Kind, t: u32, usual: (f64, f64)) -> bool {
        let coarse = self.coarse(kind, self.facets[t as usize].mid, usual);
        coarse <= 1.0 || coarse <= 4.0 && !self.flat_on(kind, t, usual)
    }

    /// The longest side of the triangle `t`.
    fn long(&self, t: u32) -> f64 {
        2.0 * self.facets[t as usize].area / self.low[t as usize].max(1e-300)
    }

    /// How far the middle of the triangle `t` is from the surface its corners are on.
    fn sag(&self, kind: &Kind, t: u32) -> f64 {
        kind.off(self.facets[t as usize].mid).abs()
    }

    /// How far the point `p` in the middle of a triangle or a side is off the surface `kind`,
    /// measured by what is `usual` there: a length, or a share of the size of a section where
    /// that changes (on a cone), whichever makes it less.
    fn coarse(&self, kind: &Kind, p: Vec3, usual: (f64, f64)) -> f64 {
        let off = kind.off(p).abs();
        (off / usual.0).min(off / kind.girth(p) / usual.1)
    }

    /// The triangles beside `t`, and whether it goes on into them smoothly.
    pub(crate) fn beside(&self, t: u32) -> impl Iterator<Item = (u32, bool)> + '_ {
        self.across(t)
            .map(move |(s, bend)| (s, bend < SHARP || self.thin(s) || self.thin(t)))
    }
}

/// The triangles' surfaces: a tag for each triangle, a surface for each tag, and whether that is
/// but a facet of a curved face that was not known.
pub(super) struct Segments {
    pub(super) tags: Vec<u32>,
    pub(super) kinds: Vec<Kind>,
    pub(super) facet: Vec<bool>,
}

/// What makes a surface through some corners the one they lie on.
#[derive(Clone, Copy)]
struct Ask {
    /// How near the corners are.
    tol: f64,
    /// Whether the corners are as inexact as that: more of them are asked for.
    wide: bool,
    /// Whether faces beside that go on smoothly count.
    beside: bool,
}

struct Search<'m> {
    m: &'m Mesh<'m>,
    tags: Vec<u32>,
    kinds: Vec<Kind>,
    /// The groups made with the wide tolerance on few corners: checked again at the end.
    weak: Vec<bool>,
}

/// What a trial on the mesh writes down.
struct Notes {
    /// Marks of its walks over the mesh, told apart by a number.
    mark: Vec<u32>,
    walk: u32,
    /// The free triangles the outcome hangs on.
    seen: Vec<u32>,
}

impl Notes {
    fn new(n: usize) -> Notes {
        Notes {
            mark: vec![0; n],
            walk: 0,
            seen: Vec::new(),
        }
    }
}

/// What came of a trial at an edge.
struct Trial {
    /// The triangles next to the edge, and those of surfaces found that are not told by them.
    vain: Vec<u32>,
    /// The surface found, and its triangles.
    best: Option<(Kind, Vec<u32>)>,
    /// The free triangles it hangs on.
    seen: Vec<u32>,
}

/// `values` (positions along a line, or round a circle `round` long) told apart when `gap`
/// apart.
fn distinct(mut values: Vec<f64>, gap: f64, round: f64) -> usize {
    values.sort_by(f64::total_cmp);
    let (Some(first), Some(last)) = (values.first(), values.last()) else {
        return 0;
    };
    let joined = values.len() > 1 && first + round - last <= gap;
    let gaps = values.windows(2).filter(|w| w[1] - w[0] > gap).count();
    (gaps + 1 - usize::from(joined && gaps > 0)).max(1)
}

/// The plane best through `points`, and how far the farthest of them is off it.
pub(super) fn plane_through(points: &[Vec3], facing: Vec3) -> (Kind, f64) {
    let o = mean(points);
    let mut m = [[0.0; 3]; 3];
    for p in points {
        let d = *p - o;
        let d = [d.x, d.y, d.z];
        for i in 0..3 {
            for j in 0..3 {
                m[i][j] += d[i] * d[j];
            }
        }
    }
    let n = super::fit::eigen(m).0[0];
    let n = unit(Vec3::new(n[0], n[1], n[2]));
    let kind = Kind::Plane {
        n: if n.dot(facing) < 0.0 { -n } else { n },
        o,
    };
    (kind, kind.worst(points))
}

/// At most about `most` of `points`, taken evenly.
fn some(points: &[Vec3], most: usize) -> Vec<Vec3> {
    let stride = points.len().div_ceil(most).max(1);
    points.iter().step_by(stride).copied().collect()
}

/// Whether the surfaces `a` and `b`, one going on into the other over `side`, are nearly the
/// same but about axes apart, or parted by no circle about the one they share.
fn drifted(a: &Kind, b: &Kind, side: [Vec3; 2], tol: f64) -> bool {
    let p = (side[0] + side[1]) * 0.5;
    let near = |x: f64, y: f64, by: f64| (x - y).abs() < by * x.abs().max(y.abs());
    let level = a.normal(p).cross(b.normal(p)).length() < 0.12;
    let like = match (*a, *b) {
        (Kind::Cylinder { r, .. }, Kind::Cylinder { r: s, .. }) => near(r, s, 0.05),
        (Kind::Cone { semi, .. }, Kind::Cone { semi: other, .. }) => {
            near(a.girth(p), b.girth(p), 0.2) && (semi - other).abs() < 0.1
        }
        (Kind::Sphere { r, .. }, Kind::Sphere { r: s, .. }) => near(r, s, 0.05),
        // (the bends of a tube are rings like that, each a face)
        _ => false,
    };
    let Some(((o, x), (q, y))) = a.axis().zip(b.axis()) else {
        // (balls have none)
        return level && like;
    };
    let apart = (q - o) - x * (q - o).dot(x);
    let turned = x.cross(y).length();
    let own = turned * (p - o).length() < 10.0 * tol && apart.length() < 10.0 * tol;
    let round = (side[1] - side[0]).dot(x).abs() < 10.0 * tol;
    // (two arcs of a wave have axes far apart)
    let far = ((p - o) - x * (p - o).dot(x)).length();
    let close = apart.length() < 0.3 * far;
    level && like && !(own && round) && turned < 0.2 && close
}

fn fitted(kind: Kind, points: &[Vec3], tol: f64) -> Option<Kind> {
    let mut kind = kind;
    if points.len() > 80 {
        // (what does not go through some of them does not go through all)
        let few = some(points, 40);
        kind = refined(kind, &few, tol)?;
        let off: f64 = few.iter().map(|p| kind.off(*p).powi(2)).sum();
        if off > few.len() as f64 * (1.5 * tol).powi(2) {
            return None;
        }
    }
    let kind = refined(kind, &some(points, 600), tol)?;
    (kind.worst(points) <= tol).then_some(kind)
}

impl Search<'_> {
    fn free(&self, t: u32) -> bool {
        self.tags[t as usize] == NONE
    }

    /// The free triangles round the edge between `t` and its neighbour `u` that hang together
    /// with `t` over no edges much sharper than that; with `wide` those round all their corners
    /// too.
    fn patch(&self, t: u32, u: u32, wide: bool, notes: &mut Notes) -> Vec<u32> {
        // (turns as great as the greatest are those of a coarse face, else of a chamfer beside)
        let bend = self.m.across(t).find(|x| x.0 == u).map_or(SHARP, |x| x.1);
        let sharp = (2.0 * bend).clamp(0.54, SHARP);
        let mut about: Vec<u32> = (self.m.t[t as usize].iter().copied())
            .filter(|c| self.m.t[u as usize].contains(c))
            .collect();
        for _ in 0..=usize::from(wide) {
            notes.walk += 1;
            for &c in &about {
                for &s in self.m.star(c) {
                    if self.free(s) {
                        notes.mark[s as usize] = notes.walk;
                    }
                }
            }
            let mut found = vec![t];
            notes.mark[t as usize] = 0;
            let mut k = 0;
            while k < found.len() && found.len() < 600 {
                for (s, bend) in self.m.across(found[k]) {
                    if bend < sharp && notes.mark[s as usize] == notes.walk {
                        notes.mark[s as usize] = 0;
                        found.push(s);
                    }
                }
                k += 1;
            }
            notes.seen.extend(&found);
            if !wide || about.len() > 2 {
                return found;
            }
            about = found.iter().flat_map(|&s| self.m.t[s as usize]).collect();
            about.sort_unstable();
            about.dedup();
            if about.len() <= 2 {
                return found;
            }
        }
        Vec::new()
    }

    /// The free triangles on `kind`, from `core` over neighbours: their corners within `tol` of
    /// it, facing as it does, none of them a flat on it (see [`Mesh::flat_on`]); up to `most` of
    /// them.
    fn grow(
        &self,
        kind: &Kind,
        core: u32,
        tol: f64,
        usual: (f64, f64),
        most: usize,
        notes: &mut Notes,
    ) -> Vec<u32> {
        let m = self.m;
        let side = m.facets[core as usize]
            .n
            .dot(kind.normal(m.facets[core as usize].mid));
        let as_fine = |t: u32| m.as_fine(kind, t, usual);
        let fits = |t: u32| {
            let p = m.corners(t);
            if p.iter().any(|p| kind.off(*p).abs() > tol) {
                return false;
            }
            // (a sliver's normal says nothing)
            let n = p.iter().fold(Vec3::ZERO, |s, p| s + kind.normal(*p));
            let faces = unit(n).dot(m.facets[t as usize].n) * side.signum();
            (faces > 0.7 || m.low[t as usize] < 4.0 * tol && faces > -0.1) && as_fine(t)
        };
        if !fits(core) {
            return Vec::new();
        }
        notes.walk += 1;
        let mut found = vec![core];
        notes.mark[core as usize] = notes.walk;
        let mut k = 0;
        while k < found.len() && found.len() < most {
            for (s, _) in m.across(found[k]) {
                if notes.mark[s as usize] == notes.walk || !self.free(s) {
                    continue;
                }
                notes.mark[s as usize] = notes.walk;
                if fits(s) {
                    found.push(s);
                }
            }
            k += 1;
        }
        notes.seen.extend(&found);
        found
    }

    /// How far off the surface `kind` the middles of triangles may be for such as are like
    /// `tris`: see [`Mesh::coarse`].
    fn usual(&self, kind: &Kind, tris: &[u32], tol: f64) -> (f64, f64) {
        let middle = |of: &dyn Fn(u32) -> f64| {
            let mut all: Vec<f64> = tris.iter().map(|&t| of(t)).collect();
            all.sort_by(f64::total_cmp);
            all[all.len() / 2]
        };
        let girth = |t: u32| kind.girth(self.m.facets[t as usize].mid);
        let off = middle(&|t| self.m.sag(kind, t));
        let share = middle(&|t| self.m.sag(kind, t) / girth(t));
        (4.0 * off + tol, 4.0 * share + tol / middle(&girth))
    }

    /// The whole stretch of free triangles on the surface `kind`, found on `patch` round
    /// `core`, and the surface fitted to them all.
    fn spread(
        &self,
        kind: Kind,
        core: u32,
        patch: &[u32],
        tol: f64,
        notes: &mut Notes,
    ) -> Option<(Kind, Vec<u32>)> {
        let usual = self.usual(&kind, patch, tol);
        let (mut kind, mut size) = (kind, patch.len());
        loop {
            let most = 4 * size.max(16);
            let next = self.grow(&kind, core, 4.0 * tol, usual, most, notes);
            if next.len() <= size {
                break;
            }
            let Some(better) = fitted(kind, &self.m.points(&next), tol) else {
                break;
            };
            (kind, size) = (better, next.len());
        }
        let mut last = 0;
        for _ in 0..4 {
            let all = self.grow(&kind, core, tol, usual, usize::MAX, notes);
            if all.is_empty() {
                return None;
            }
            if all.len() == last {
                return Some((kind, all));
            }
            last = all.len();
            kind = fitted(kind, &self.m.points(&all), tol)?;
        }
        let all = self.grow(&kind, core, tol, usual, usize::MAX, notes);
        (!all.is_empty()).then_some((kind, all))
    }

    /// How many different places round `kind` (as `at` tells them, `gap` apart, `round` in all)
    /// the triangles `tris` go on smoothly at into faces beside them.
    fn smooth_ends(
        &self,
        kind: &Kind,
        tris: &[u32],
        at: &dyn Fn(&Vec3) -> f64,
        gap: f64,
        round: f64,
    ) -> usize {
        let mut own: Vec<u32> = tris.to_vec();
        own.sort_unstable();
        let mut places = Vec::new();
        for &t in tris {
            let p = self.m.corners(t);
            for k in 0..3 {
                let s = self.m.next[t as usize][k];
                if s == NONE || own.binary_search(&s).is_ok() {
                    continue;
                }
                let ends = [p[k], p[(k + 1) % 3]];
                let smooth = ends.iter().all(|q| {
                    let out = match self.tags[s as usize] {
                        NONE => self.m.facets[s as usize].n,
                        h => self.kinds[h as usize].normal(*q),
                    };
                    out.cross(kind.normal(*q)).length() < 0.01
                });
                if smooth && (at(&ends[0]) - at(&ends[1])).abs() <= gap {
                    places.push(at(&ends[0]));
                }
            }
        }
        match places.is_empty() {
            true => 0,
            false => distinct(places, gap, round),
        }
    }

    /// The triangles `tris` without the flats among them that only happen to have their corners
    /// on the surface `kind`: any disc has its edge on a ball, any ring its two, and three
    /// flats alike on both sides have their four edges on a cylinder. A mesh of a curved face
    /// has more than two flats of the coarsest kind there.
    fn even(&self, kind: &Kind, mut tris: Vec<u32>, tol: f64) -> Vec<u32> {
        let m = self.m;
        if kind.is_plane() {
            return tris;
        }
        tris.sort_unstable();
        // the triangles level with each other though the surface turns between them
        let mut flat = vec![usize::MAX; tris.len()];
        let mut flats: Vec<(f64, usize)> = Vec::new();
        for first in 0..tris.len() {
            if flat[first] != usize::MAX {
                continue;
            }
            let own = flats.len();
            flat[first] = own;
            let (mut all, mut sag, mut n) = (vec![first], 0f64, 0);
            while let Some(i) = all.pop() {
                let t = tris[i];
                let (p, mid) = (m.corners(t), m.facets[t as usize].mid);
                sag = sag.max(kind.off(mid).abs() / kind.girth(mid));
                n += 1;
                for k in 0..3 {
                    let s = m.next[t as usize][k];
                    let Ok(j) = tris.binary_search(&s) else {
                        continue;
                    };
                    let there = m.facets[s as usize].mid;
                    let turn = kind.normal(mid).cross(kind.normal(there)).length();
                    if m.bend[t as usize][k] > 0.25 * turn {
                        continue;
                    }
                    let side = (p[k] + p[(k + 1) % 3]) * 0.5;
                    sag = sag.max(kind.off(side).abs() / kind.girth(side));
                    if flat[j] == usize::MAX {
                        flat[j] = own;
                        all.push(j);
                    }
                }
            }
            flats.push((sag, n));
        }
        let slack = tol / kind.girth(m.facets[tris[0] as usize].mid);
        let mut order: Vec<usize> = (0..flats.len()).collect();
        order.sort_by(|a, b| flats[*b].0.total_cmp(&flats[*a].0));
        let mut drop = 0;
        while drop < order.len() {
            let left = &order[drop..];
            let (most, n) = flats[left[0]];
            let usual = flats[left[left.len() / 2]].0;
            let alike = left.iter().take_while(|&&f| flats[f].0 >= 0.5 * most);
            let odd = left.len() < 8 || n > 1 && most > 4.0 * usual;
            if most <= 4.0 * slack || !odd || alike.count() > 2 {
                break;
            }
            drop += 1;
        }
        if drop > 0 {
            let gone = &order[..drop];
            let mut k = 0;
            tris.retain(|_| {
                k += 1;
                !gone.contains(&flat[k - 1])
            });
        }
        tris
    }

    /// The two planes the corners of the triangles `tris` are on but for fewer than `least`: any
    /// two circles about an axis are on a ball.
    fn two_circles(&self, tris: &[u32], tol: f64, least: usize) -> Option<[(Vec3, Vec3); 2]> {
        let mut own: Vec<u32> = tris.iter().flat_map(|&t| self.m.t[t as usize]).collect();
        own.sort_unstable();
        own.dedup();
        let every = |of: &[u32], most: usize| -> Vec<u32> {
            let stride = of.len().div_ceil(most).max(1);
            of.iter().step_by(stride).copied().collect()
        };
        let at = |v: u32| self.m.v[v as usize];
        // the planes through some corners and two corners beside each
        let mut planes: Vec<(Vec3, Vec3)> = Vec::new();
        for v in every(&own, 12) {
            let star = self.m.star(v).iter().flat_map(|&s| self.m.t[s as usize]);
            let mut near: Vec<u32> = star.filter(|w| own.binary_search(w).is_ok()).collect();
            near.sort_unstable();
            near.dedup();
            near.retain(|&w| w != v);
            let near = every(&near, 12);
            for (i, &a) in near.iter().enumerate() {
                for &b in &near[..i] {
                    let (a, b) = (at(a) - at(v), at(b) - at(v));
                    let n = a.cross(b);
                    if n.length() > 1e-3 * a.length() * b.length() {
                        planes.push((at(v), n * (1.0 / n.length())));
                    }
                }
            }
        }
        let mut left: Vec<Vec3> = every(&own, 200).into_iter().map(at).collect();
        let mut found = [(Vec3::ZERO, Vec3::ZERO); 2];
        for plane in &mut found {
            let on = |(o, n): &(Vec3, Vec3), p: &Vec3| (*p - *o).dot(*n).abs() <= 4.0 * tol;
            let holds = |plane: &&(Vec3, Vec3)| left.iter().filter(|p| on(plane, p)).count();
            let most = planes.iter().max_by_key(holds).copied()?;
            let held: Vec<Vec3> = left.iter().copied().filter(|p| on(&most, p)).collect();
            *plane = match plane_through(&held, most.1).0 {
                Kind::Plane { n, o } if held.len() > 3 => (o, n),
                _ => most,
            };
            left.retain(|p| !on(&most, p));
        }
        (left.len() < least).then_some(found)
    }

    /// The cone through the two circles that all corners of the triangles `tris`, on the ball
    /// `kind`, are on.
    fn band(&self, kind: &Kind, tris: &[u32], ask: Ask) -> Option<Kind> {
        let Kind::Sphere { c, .. } = *kind else {
            return None;
        };
        let [(_, n), (_, m)] = self.two_circles(tris, ask.tol, 4)?;
        let m = if n.dot(m) < 0.0 { -m } else { m };
        if n.cross(m).length() > 1e-2 {
            return None;
        }
        cone_about(c, unit(n + m), &self.m.points(tris))
    }

    /// Whether the triangles `tris` tell the surface `kind` they lie on rather than happen to
    /// lie on one: more corners than any such surface goes through, all round its section; or,
    /// with `beside`, as many, the faces beside them going on smoothly at both ends.
    fn told(&self, kind: &Kind, tris: &[u32], ask: Ask) -> bool {
        let Ask { tol, wide, beside } = ask;
        let points = self.m.points(tris);
        let spare = match (beside, wide) {
            (true, _) => 1,
            (_, true) => kind.freedom() + 4,
            _ => 3,
        };
        if points.len() < kind.freedom() + spare {
            return false;
        }
        let (_, bulge) = plane_through(&points, Vec3::ZERO);
        if bulge < if wide { 20.0 } else { 10.0 } * tol {
            return false;
        }
        let turn = std::f64::consts::TAU;
        // (places in lengths round the axis, or round the tube)
        let about = |o: Vec3, axis: Vec3, r: f64| {
            let (e1, e2) = super::fit::across(axis);
            move |p: &Vec3| (*p - o).dot(e2).atan2((*p - o).dot(e1)) * r
        };
        let gap = |r: f64| (5.0 * tol).max(1e-3 * r);
        let count = |at: &dyn Fn(&Vec3) -> f64, r: f64| {
            distinct(points.iter().map(at).collect(), gap(r), turn * r)
        };
        let least = if wide { 5 } else { 4 };
        let enough = |at: &dyn Fn(&Vec3) -> f64, r: f64| {
            let n = count(at, r);
            n >= least
                || beside && n >= 3 && self.smooth_ends(kind, tris, at, gap(r), turn * r) >= 2
        };
        match *kind {
            Kind::Plane { .. } => true,
            Kind::Cylinder { o, axis, r } => enough(&about(o, axis, r), r),
            Kind::Cone { o, axis, .. } => {
                let far = |p: &Vec3| ((*p - o) - axis * (*p - o).dot(axis)).length();
                let r = points.iter().map(far).fold(0.0, f64::max);
                enough(&about(o, axis, r), r)
            }
            Kind::Sphere { .. } => {
                points.len() >= 2 * least + 2 && self.two_circles(tris, tol, least).is_none()
            }
            Kind::Torus {
                c,
                axis,
                major,
                minor,
            } => {
                let tube = |p: &Vec3| {
                    let z = (*p - c).dot(axis);
                    let far = ((*p - c) - axis * z).length();
                    z.atan2(far - major) * minor
                };
                // (two whole circles of the tube are as good as many pieces of it)
                let round = count(&about(c, axis, major + minor), major + minor);
                // (four circles alike on both sides are on a ring, too: not one step of the tube
                // but some are the longest)
                let mut steps: Vec<(f64, f64)> = Vec::new();
                for &t in tris {
                    let [a, b, c] = self.m.corners(t).map(|p| tube(&p));
                    let from = |x: f64| x - (x / (turn * minor)).round() * turn * minor;
                    let (b, c) = (from(b - a), from(c - a));
                    let (lo, hi) = (b.min(c).min(0.0), b.max(c).max(0.0));
                    steps.push((hi - lo, from(a + 0.5 * (lo + hi))));
                }
                let longest = steps.iter().fold(0.0, |l: f64, s| l.max(s.0));
                let long = steps.iter().filter(|s| s.0 > 0.7 * longest);
                let long = distinct(long.map(|s| s.1).collect(), gap(minor), turn * minor);
                let some = long > 2;
                round >= least && (some || beside) && enough(&tube, minor)
                    || round >= 2 && some && count(&tube, minor) >= 2 * least
            }
        }
    }

    /// The curved surfaces through the corners of `patch` within `tol`.
    fn through(&self, patch: &[u32], tol: f64) -> Vec<Kind> {
        let points = self.m.points(patch);
        if patch.len() < 3 || plane_through(&points, Vec3::ZERO).1 <= 3.0 * tol {
            return Vec::new();
        }
        let facets: Vec<Facet> = patch.iter().map(|&t| self.m.facets[t as usize]).collect();
        let enough = |k: &Kind| points.len() > k.freedom();
        let mut kinds: Vec<Kind> = (simple_starts(&facets, &points).into_iter())
            .filter(enough)
            .filter_map(|k| fitted(k, &points, tol))
            .collect();
        if kinds.is_empty() {
            let mut tori = torus_starts(&facets, &points).into_iter().filter(enough);
            kinds.extend(tori.find_map(|k| fitted(k, &points, tol)));
        }
        kinds
    }

    /// The largest curved face through the triangles about the edge between `t` and `u`.
    fn trial(&self, t: u32, u: u32, ask: Ask, notes: &mut Notes) -> Trial {
        let tol = ask.tol;
        notes.seen.clear();
        // (what the triangles next to the edge do not lie on, those farther do not either)
        let near = self.patch(t, u, false, notes);
        let mut vain = near.clone();
        let kinds = self.through(&near, tol);
        let mut best: Option<(f64, Kind, Vec<u32>)> = None;
        if !kinds.is_empty() {
            let far = self.patch(t, u, true, notes);
            let wider = self.through(&far, tol);
            for (patch, kinds) in [(&far, wider), (&near, kinds)] {
                let mut kinds = VecDeque::from(kinds);
                while let Some(kind) = kinds.pop_front() {
                    let Some((kind, all)) = self.spread(kind, t, patch, tol, notes) else {
                        continue;
                    };
                    let even = self.even(&kind, all.clone(), tol);
                    if even.is_empty() || !self.told(&kind, &even, ask) {
                        kinds.extend(self.band(&kind, &even, ask));
                        vain.extend(all);
                        continue;
                    }
                    let all = even;
                    let area = |t: &u32| self.m.facets[*t as usize].area;
                    let area: f64 = all.iter().map(area).sum();
                    let simple = |k: &Kind| match k {
                        Kind::Cylinder { .. } => 0,
                        Kind::Cone { .. } => 1,
                        Kind::Sphere { .. } => 2,
                        _ => 3,
                    };
                    let better = best.as_ref().is_none_or(|(a, k, _)| {
                        area > 1.001 * a || area > 0.999 * a && simple(&kind) < simple(k)
                    });
                    if better {
                        best = Some((area, kind, all));
                    }
                }
                if best.is_some() {
                    break;
                }
            }
        }
        vain.sort_unstable();
        vain.dedup();
        Trial {
            vain,
            best: best.map(|(_, kind, all)| (kind, all)),
            seen: std::mem::take(&mut notes.seen),
        }
    }

    /// Curved faces among the free triangles, their corners on them within `tol`.
    fn curved(&mut self, ask: Ask) {
        let m = self.m;
        let mut seeds: Vec<(f64, u32, u32)> = Vec::new();
        for t in 0..m.t.len() as u32 {
            for (u, bend) in m.across(t) {
                if t < u && self.free(t) && self.free(u) && bend > 1e-3 && bend < SHARP {
                    let area = |t: u32| m.facets[t as usize].area;
                    seeds.push((area(t).min(area(u)), t, u));
                }
            }
        }
        seeds.sort_by(|a, b| b.0.total_cmp(&a.0).then((a.1, a.2).cmp(&(b.1, b.2))));
        let mut tried = vec![0u8; m.t.len()];
        // Many edges are tried at the same time, but come in one by one: what hangs on
        // triangles taken in the meantime is tried again.
        let (mut next, mut many) = (0, 16);
        while next < seeds.len() {
            let open = |s: &Self, tried: &[u8], (_, t, u): (f64, u32, u32)| {
                s.free(t) && s.free(u) && (tried[t as usize] < 2 || tried[u as usize] < 2)
            };
            let mut batch: Vec<usize> = Vec::new();
            let mut end = next;
            while end < seeds.len() && batch.len() < many {
                if open(self, &tried, seeds[end]) {
                    batch.push(end);
                }
                end += 1;
            }
            let trials: Vec<Trial> = (batch.par_iter().with_min_len(4))
                .map_init(
                    || Notes::new(m.t.len()),
                    |notes, &k| self.trial(seeds[k].1, seeds[k].2, ask, notes),
                )
                .collect();
            next = end;
            many = (2 * many).min(512);
            let mut taken = false;
            for (k, trial) in batch.into_iter().zip(trials) {
                if !open(self, &tried, seeds[k]) {
                    continue;
                }
                if taken && (ask.beside || !trial.seen.iter().all(|&t| self.free(t))) {
                    (next, many) = (k, 16);
                    break;
                }
                let Some((kind, all)) = trial.best else {
                    for t in trial.vain {
                        tried[t as usize] = tried[t as usize].saturating_add(1);
                    }
                    continue;
                };
                taken = true;
                for &t in &all {
                    self.tags[t as usize] = self.kinds.len() as u32;
                }
                self.kinds.push(kind);
                self.weak.push(ask.wide && m.points(&all).len() < 80);
            }
        }
    }

    /// The free triangles sorted into planes, the largest first.
    fn planes(&self, tol: f64) -> Vec<(Kind, Vec<u32>)> {
        let m = self.m;
        let mut order: Vec<u32> = (0..m.t.len() as u32).filter(|&t| self.free(t)).collect();
        let area = |t: u32| m.facets[t as usize].area;
        order.sort_by(|a, b| area(*b).total_cmp(&area(*a)).then(a.cmp(b)));
        let mut taken = vec![false; m.t.len()];
        let mut out = Vec::new();
        let level = 0.3f64.to_radians().cos();
        for seed in order {
            if taken[seed as usize] || m.thin(seed) {
                continue;
            }
            let facet = m.facets[seed as usize];
            let mut plane = Kind::Plane {
                n: facet.n,
                o: facet.mid,
            };
            let mut all = vec![seed];
            taken[seed as usize] = true;
            let (mut k, mut next) = (0, 8);
            while k < all.len() {
                for (s, _) in m.across(all[k]) {
                    if taken[s as usize] || !self.free(s) {
                        continue;
                    }
                    let faces = plane.normal(Vec3::ZERO).dot(m.facets[s as usize].n);
                    let lies = !m.thin(s)
                        && (faces > level || m.low[s as usize] < 4.0 * tol && faces > -0.1)
                        && m.corners(s).iter().all(|p| plane.off(*p).abs() <= tol);
                    if lies {
                        taken[s as usize] = true;
                        all.push(s);
                    }
                }
                k += 1;
                // (a small triangle tells the plane badly far away)
                if all.len() >= next {
                    let (better, off) = plane_through(&m.points(&all), facet.n);
                    if off <= tol {
                        plane = better;
                    }
                    next *= 4;
                }
            }
            let (better, off) = plane_through(&m.points(&all), facet.n);
            out.push((if off <= tol { better } else { plane }, all));
        }
        out
    }

    /// Which of `groups`, planes among the free triangles, are planes of the solid rather than
    /// facets of a curved face: a facet goes on smoothly into two others or more that are not
    /// much smaller, or into a curved face over a side that is not on that face.
    fn real(&self, groups: &[(Kind, Vec<u32>)], tol: f64) -> Vec<bool> {
        let m = self.m;
        let mut own = vec![NONE; m.t.len()];
        for (g, (_, all)) in groups.iter().enumerate() {
            for &t in all {
                own[t as usize] = g as u32;
            }
        }
        let area = |all: &[u32]| all.iter().map(|&t| m.facets[t as usize].area).sum::<f64>();
        let areas: Vec<f64> = groups.iter().map(|g| area(&g.1)).collect();
        let mut nears: Vec<Vec<u32>> = Vec::new();
        let mut real: Vec<bool> = (groups.iter().enumerate())
            .map(|(g, (_, all))| {
                let mut beside: Vec<u32> = Vec::new();
                let few = all.len() <= 4;
                for &t in all {
                    let p = m.corners(t);
                    for k in 0..3 {
                        let (s, bend) = (m.next[t as usize][k], m.bend[t as usize][k]);
                        if s == NONE {
                            continue;
                        }
                        if few && !self.free(s) && bend < SHARP {
                            let kind = &self.kinds[self.tags[s as usize] as usize];
                            let mid = (p[k] + p[(k + 1) % 3]) * 0.5;
                            if !kind.is_plane() && kind.off(mid).abs() > 2.0 * tol {
                                nears.push(Vec::new());
                                return false;
                            }
                        }
                        let h = own[s as usize];
                        let smooth = (few || bend > 3.5e-3) && bend < SHARP;
                        if h != NONE && h != g as u32 && smooth && !beside.contains(&h) {
                            beside.push(h);
                        }
                    }
                }
                let most = beside
                    .iter()
                    .map(|&h| areas[h as usize])
                    .fold(0.0, f64::max);
                let real = beside.len() < 2 || areas[g] > 10.0 * most;
                nears.push(beside);
                real
            })
            .collect();
        // (the last triangle in a corner of a free-form face has but one beside it)
        for g in 0..groups.len() {
            let alike = |h: &u32| !real[*h as usize] && areas[g] < 3.0 * areas[*h as usize];
            if real[g] && groups[g].1.len() < 3 && nears[g].iter().any(alike) {
                real[g] = false;
            }
        }
        real
    }

    /// The faces found, the largest first, spread over the free triangles beside them whose
    /// corners lie on their surfaces but within `tol`: the corners along the edges of a solid
    /// are often less exact than those inside its faces.
    fn loosened(&mut self, tol: f64) {
        let m = self.m;
        let groups = self.groups();
        let area = |g: usize| -> f64 { groups[g].iter().map(|&t| m.facets[t as usize].area).sum() };
        let mut order: Vec<(f64, usize)> = (0..groups.len())
            .filter(|&g| !groups[g].is_empty())
            .map(|g| (area(g), g))
            .collect();
        order.sort_by(|a, b| b.0.total_cmp(&a.0).then(a.1.cmp(&b.1)));
        let level = 1f64.to_radians().cos();
        for (_, g) in order {
            let kind = self.kinds[g];
            let first = m.facets[groups[g][0] as usize];
            let side = first.n.dot(kind.normal(first.mid)).signum();
            let usual = self.usual(&kind, &groups[g], tol);
            let mut all = groups[g].clone();
            let mut k = 0;
            while k < all.len() {
                for (s, _) in m.across(all[k]) {
                    if !self.free(s) {
                        continue;
                    }
                    let f = m.facets[s as usize];
                    let faces = kind.normal(f.mid).dot(f.n) * side;
                    let turned = match kind.is_plane() {
                        true => faces < level && m.low[s as usize] > 0.1 * m.long(s),
                        false => faces < 0.7,
                    };
                    let sliver = m.low[s as usize] < 4.0 * tol && faces > -0.1;
                    let on = (!turned || sliver)
                        && m.as_fine(&kind, s, usual)
                        && m.corners(s).iter().all(|p| kind.off(*p).abs() <= tol);
                    if on {
                        self.tags[s as usize] = g as u32;
                        all.push(s);
                    }
                }
                k += 1;
            }
            if all.len() > groups[g].len() {
                let even = self.even(&kind, all.clone(), tol);
                for t in all[groups[g].len()..].iter() {
                    if even.binary_search(t).is_err() {
                        self.tags[*t as usize] = NONE;
                    }
                }
            }
        }
    }

    /// Triangles that lie on two surfaces going on smoothly into each other, near their border,
    /// given to the one they are nearer to; or, as near to both, so that the border is short.
    fn settled(&mut self, tol: f64, fine: f64) {
        let m = self.m;
        for _ in 0..8 {
            let mut moves: Vec<(u32, u32)> = Vec::new();
            for t in 0..m.t.len() as u32 {
                let g = self.tags[t as usize];
                if g == NONE || m.thin(t) {
                    continue;
                }
                let p = m.corners(t);
                let mut beside: Vec<(u32, f64)> = Vec::new();
                let mut own = 0.0;
                for k in 0..3 {
                    let s = m.next[t as usize][k];
                    if s == NONE || self.tags[s as usize] == NONE {
                        continue;
                    }
                    let (h, long) = (self.tags[s as usize], (p[(k + 1) % 3] - p[k]).length());
                    if h == g {
                        own += long;
                    } else if m.bend[t as usize][k] < SHARP {
                        match beside.iter_mut().find(|b| b.0 == h) {
                            Some(b) => b.1 += long,
                            None => beside.push((h, long)),
                        }
                    }
                }
                let far = |k: &Kind| p.iter().map(|q| k.off(*q).abs()).fold(fine, f64::max);
                let here = far(&self.kinds[g as usize]);
                let n = m.facets[t as usize].n;
                let to = beside.iter().filter_map(|&(h, long)| {
                    let kind = &self.kinds[h as usize];
                    let there = far(kind);
                    let faces = kind.normal(m.facets[t as usize].mid).dot(n).abs() > 0.9;
                    let sag = m.sag(kind, t) <= 1.5 * m.sag(&self.kinds[g as usize], t) + tol;
                    let better = there < 0.4 * here || there < 1.5 * here && long > 1.001 * own;
                    (there <= tol && faces && sag && better).then_some((there, h))
                });
                if let Some((_, h)) = to.min_by(|a, b| a.0.total_cmp(&b.0)) {
                    moves.push((t, h));
                }
            }
            if moves.is_empty() {
                break;
            }
            for (t, h) in moves {
                self.tags[t as usize] = h;
            }
        }
    }

    /// Whether the triangles `all` of the group `g` go on smoothly into others over borders that
    /// are no lines of its surface, neither circles nor lines about its axis: a face of a solid
    /// ends there or at an edge, a patch that happens to be near a free-form face anywhere.
    fn astray(&self, g: u32, all: &[u32], tol: f64) -> bool {
        let m = self.m;
        let kind = self.kinds[g as usize];
        // (a small ring is near most surfaces)
        let Kind::Torus { c: o, axis, .. } = kind else {
            return false;
        };
        if all.len() >= 60 {
            return false;
        }
        let (e1, e2) = super::fit::across(axis);
        let (mut whole, mut smooth, mut along) = (0.0, 0.0, 0.0);
        for &t in all {
            let p = m.corners(t);
            for k in 0..3 {
                let s = m.next[t as usize][k];
                if s != NONE && self.tags[s as usize] == g {
                    continue;
                }
                let (a, b) = (p[k] - o, p[(k + 1) % 3] - o);
                let long = (b - a).length();
                whole += long;
                if s == NONE || m.bend[t as usize][k] > SHARP {
                    continue;
                }
                // (an edge need not be sharp)
                let mid = (p[k] + p[(k + 1) % 3]) * 0.5;
                let level = |h: u32| {
                    let n = self.kinds[h as usize].normal(mid);
                    n.cross(kind.normal(mid)).length() < 0.05
                };
                let h = self.tags[s as usize];
                if h != NONE && !level(h) {
                    continue;
                }
                smooth += long;
                let round = |p: Vec3| p.dot(e2).atan2(p.dot(e1));
                let far = |p: Vec3| (p - axis * p.dot(axis)).length();
                let turned = (round(b) - round(a)).sin().abs() * far(a).max(far(b));
                let level = (b - a).dot(axis).abs() + (far(b) - far(a)).abs();
                if turned.min(level) <= 8.0 * tol {
                    along += long;
                }
            }
        }
        smooth > 0.3 * whole && along < 0.5 * smooth
    }

    /// Gives up the pieces a free-form face is cut into where it is like one surface here and
    /// like nearly the same a little farther (the flanks of a thread): faces that go on smoothly
    /// into others of nearly their own axis and size, but not theirs. A much larger one is what
    /// it is, and turned faces share their axis.
    fn drop_drifting(&mut self, tol: f64) {
        let m = self.m;
        let mut areas = vec![0.0; self.kinds.len()];
        for (f, &g) in m.facets.iter().zip(&self.tags) {
            if g != NONE {
                areas[g as usize] += f.area;
            }
        }
        let mut gone = vec![false; self.kinds.len()];
        for t in 0..m.t.len() as u32 {
            let g = self.tags[t as usize];
            if g == NONE || gone[g as usize] || self.kinds[g as usize].is_plane() {
                continue;
            }
            let p = m.corners(t);
            for k in 0..3 {
                let s = m.next[t as usize][k];
                if s == NONE || m.bend[t as usize][k] > SHARP {
                    continue;
                }
                let h = self.tags[s as usize];
                if h == NONE || h == g || areas[g as usize] > 5.0 * areas[h as usize] {
                    continue;
                }
                let side = [p[k], p[(k + 1) % 3]];
                if drifted(&self.kinds[g as usize], &self.kinds[h as usize], side, tol) {
                    gone[g as usize] = true;
                }
            }
        }
        for g in &mut self.tags {
            if *g != NONE && gone[*g as usize] {
                *g = NONE;
            }
        }
    }

    /// Curved faces whose border runs in a zigzag along the triangles over which the surface goes
    /// on smoothly, given up: a face of a CAD solid ends along a curve, a patch of a free-form
    /// face that happens to lie on a simple surface ends anywhere.
    fn drop_ragged(&mut self, tol: f64) {
        let m = self.m;
        loop {
            let mut gone = false;
            for (g, all) in self.groups().into_iter().enumerate() {
                if all.is_empty() || self.kinds[g].is_plane() {
                    continue;
                }
                // the border's sides from corner to corner, and whether it goes on over them
                let mut next: BTreeMap<u32, (u32, bool)> = BTreeMap::new();
                for &t in &all {
                    for k in 0..3 {
                        let s = m.next[t as usize][k];
                        if s != NONE && self.tags[s as usize] == g as u32 {
                            continue;
                        }
                        let tri = m.t[t as usize];
                        let flat = |s: u32| {
                            let h = self.tags[s as usize];
                            h != NONE && self.kinds[h as usize].is_plane()
                        };
                        let on = s != NONE && m.bend[t as usize][k] < SHARP && !flat(s);
                        next.insert(tri[k], (tri[(k + 1) % 3], on));
                    }
                }
                let (mut turns, mut whole) = (0, 0);
                for (&a, &(b, on)) in &next {
                    let Some(&(c, then)) = next.get(&b) else {
                        continue;
                    };
                    if !on || !then {
                        continue;
                    }
                    let [a, b, c] = [a, b, c].map(|i| m.v[i as usize]);
                    let (u, v) = (b - a, c - b);
                    whole += 1;
                    turns += usize::from(u.cross(v).length().atan2(u.dot(v)) > 0.6);
                }
                if turns > 6 && 4 * turns > whole || self.astray(g as u32, &all, tol) {
                    if super::traced() {
                        let kind = format!("{:.3?}", self.kinds[g]);
                        let n = all.len();
                        let of = borders(m, &self.tags);
                        let beside: Vec<String> = (of.iter().filter(|b| b.0 .0 == g as u32))
                            .map(|(b, l)| match b.1 {
                                NONE => format!("free {l:.3}"),
                                h => {
                                    let k = format!("{:?}", self.kinds[h as usize]);
                                    format!("{:.5} {l:.3}", k)
                                }
                            })
                            .collect();
                        eprintln!(
                            "recognize: ragged {n} {turns} of {whole}/{} {kind} {beside:?}",
                            next.len()
                        );
                    }
                    for t in all {
                        self.tags[t as usize] = NONE;
                    }
                    gone = true;
                }
            }
            if !gone {
                break;
            }
        }
    }

    /// The axes of the curved faces put along those of others and the normals of planes, and on
    /// the same line, where their corners do not tell the difference: what is meant to be
    /// square or round one axis comes out so, and faces that meet in a circle meet in one.
    fn aligned(&mut self, tol: f64, fine: f64) {
        let groups = self.groups();
        let area = |g: usize| -> f64 {
            let all = groups[g].iter();
            all.map(|&t| self.m.facets[t as usize].area).sum()
        };
        let mut order: Vec<(f64, usize)> = (0..groups.len())
            .filter(|&g| !groups[g].is_empty())
            .map(|g| (area(g), g))
            .collect();
        order.sort_by(|a, b| b.0.total_cmp(&a.0).then(a.1.cmp(&b.1)));
        let mut ways: Vec<Vec3> = Vec::new();
        let add = |ways: &mut Vec<Vec3>, n: Vec3| {
            if ways.len() < 400 && ways.iter().all(|w| w.cross(n).length() > 1e-9) {
                ways.push(n);
            }
        };
        for &(_, g) in &order {
            if let Kind::Plane { n, .. } = self.kinds[g] {
                add(&mut ways, n);
            }
        }
        let mut lines: Vec<(Vec3, Vec3)> = Vec::new();
        // (those told best first)
        order.sort_by_key(|&(_, g)| std::cmp::Reverse(groups[g].len()));
        for &(_, g) in &order {
            let mut kind = self.kinds[g];
            if kind.axis().is_none() {
                continue;
            }
            let points = self.m.points(&groups[g]);
            let m = mean(&points);
            let size = points.iter().map(|p| (*p - m).length()).fold(0.0, f64::max);
            let most = if kind.worst(&points) <= fine {
                fine
            } else {
                tol
            };
            let few = some(&points, 200);
            let better = |way: Vec3, on: Option<Vec3>, kind: &mut Kind| {
                let Some((o, axis)) = kind.axis() else {
                    return false;
                };
                // (as far as the corners can be wrong about the axis at all)
                let aside = |q: Vec3| ((o - q) - way * (o - q).dot(way)).length();
                if axis.cross(way).length() > 0.05 || on.is_some_and(|q| aside(q) > 0.05 * size) {
                    return false;
                }
                let made =
                    with_axis(*kind, &few, way, on, most).filter(|k| k.worst(&points) <= most);
                if let Some(k) = made {
                    *kind = k;
                }
                made.is_some()
            };
            let mut known = false;
            for &(q, way) in &lines {
                if better(way, Some(q), &mut kind) {
                    known = true;
                    break;
                }
            }
            if !known {
                for &way in &ways {
                    if better(way, None, &mut kind) {
                        break;
                    }
                }
                if let Some((o, axis)) = kind.axis() {
                    add(&mut ways, axis);
                    if lines.len() < 400 {
                        lines.push((o, axis));
                    }
                }
            }
            self.kinds[g] = kind;
        }
    }

    /// The triangles of each tag.
    fn groups(&self) -> Vec<Vec<u32>> {
        let mut out = vec![Vec::new(); self.kinds.len()];
        for (t, &g) in self.tags.iter().enumerate() {
            if g != NONE {
                out[g as usize].push(t as u32);
            }
        }
        out
    }

    /// Curved faces of the wide tolerance on few corners that end amid facets that go on
    /// smoothly: patches of a free-form face that happen to lie on one, given up.
    fn drop_patches(&mut self) {
        for (g, all) in self.groups().into_iter().enumerate() {
            if !self.weak[g] {
                continue;
            }
            let (mut whole, mut open) = (0.0, 0.0);
            for &t in &all {
                for k in 0..3 {
                    let s = self.m.next[t as usize][k];
                    if s == NONE || self.tags[s as usize] == g as u32 {
                        continue;
                    }
                    let p = self.m.corners(t);
                    let long = (p[(k + 1) % 3] - p[k]).length();
                    whole += long;
                    if self.free(s) && self.m.bend[t as usize][k] < SHARP {
                        open += long;
                    }
                }
            }
            if open > 0.3 * whole {
                for t in all {
                    self.tags[t as usize] = NONE;
                }
            }
        }
    }

    /// Groups that a larger curved face beside them holds as well given to it: slivers between
    /// its triangles, facing anywhere, and strips between two of its rings (which lie on a cone
    /// as well as they do on a ball or a ring).
    fn swallowed(&mut self, tol: f64) {
        let m = self.m;
        for _ in 0..4 {
            let groups = self.groups();
            let area =
                |g: usize| -> f64 { groups[g].iter().map(|&t| m.facets[t as usize].area).sum() };
            let areas: Vec<f64> = (0..groups.len()).map(area).collect();
            let mut sags = vec![None; groups.len()];
            let mut order: Vec<usize> = (0..groups.len()).collect();
            order.retain(|&g| !groups[g].is_empty());
            order.sort_by(|&g, &h| areas[g].total_cmp(&areas[h]).then(g.cmp(&h)));
            let mut into = vec![NONE; groups.len()];
            for g in order {
                let all = &groups[g];
                let flat = self.kinds[g].is_plane();
                // (a flat of more than a few triangles is one)
                if flat && all.len() > 8 {
                    continue;
                }
                let mut beside: Vec<(f64, u32)> = Vec::new();
                let mut plain = false;
                for &t in all {
                    let p = m.corners(t);
                    for k in 0..3 {
                        let s = m.next[t as usize][k];
                        let h = if s == NONE {
                            NONE
                        } else {
                            self.tags[s as usize]
                        };
                        if h == NONE || h == g as u32 {
                            continue;
                        }
                        plain |= self.kinds[h as usize].is_plane() && groups[h as usize].len() > 8;
                        let long = (p[(k + 1) % 3] - p[k]).length();
                        match beside.iter_mut().find(|b| b.1 == h) {
                            Some(b) => b.0 += long,
                            None => beside.push((long, h)),
                        }
                    }
                }
                beside.sort_by(|a, b| b.0.total_cmp(&a.0).then(a.1.cmp(&b.1)));
                let taker = beside.iter().map(|b| b.1).find(|&h| {
                    let kind = self.kinds[h as usize];
                    if kind.is_plane() || into[h as usize] != NONE || areas[h as usize] < areas[g] {
                        return false;
                    }
                    let most = *sags[h as usize].get_or_insert_with(|| {
                        let own = groups[h as usize].iter().map(|&t| m.sag(&kind, t));
                        own.fold(0.0, f64::max)
                    });
                    let faces = |t: u32| {
                        let f = m.facets[t as usize];
                        let own = groups[h as usize][0] as usize;
                        let side = m.facets[own].n.dot(kind.normal(m.facets[own].mid));
                        f.n.dot(kind.normal(f.mid)) * side.signum()
                    };
                    all.iter().all(|&t| {
                        // (one that faces elsewhere is a sliver within the face, not an end
                        // of it)
                        let turned = faces(t) < 0.7;
                        m.corners(t).iter().all(|p| kind.off(*p).abs() <= tol)
                            && m.sag(&kind, t) <= 1.5 * most + tol
                            && !(turned && (plain || !flat))
                    })
                });
                if let Some(h) = taker {
                    into[g] = h;
                }
            }
            if into.iter().all(|h| *h == NONE) {
                break;
            }
            for t in &mut self.tags {
                if *t != NONE && into[*t as usize] != NONE {
                    *t = into[*t as usize];
                }
            }
        }
    }

    /// Curved faces found on one surface in pieces: one tag for them all, its surface the one
    /// through all their corners.
    fn joined(&mut self, tol: f64) {
        let groups = self.groups();
        let points: Vec<Vec<Vec3>> = groups.iter().map(|g| self.m.points(g)).collect();
        let mut order: Vec<usize> = (0..groups.len())
            .filter(|&g| !groups[g].is_empty() && !self.kinds[g].is_plane())
            .collect();
        order.sort_by_key(|&g| std::cmp::Reverse(points[g].len()));
        let mut done = vec![false; groups.len()];
        for (i, &g) in order.iter().enumerate() {
            if done[g] {
                continue;
            }
            let mut all = points[g].clone();
            let mut kind = self.kinds[g];
            let mut with = vec![g];
            for &h in &order[i + 1..] {
                let alike = std::mem::discriminant(&kind) == std::mem::discriminant(&self.kinds[h]);
                if done[h] || !alike || kind.off(points[h][0]).abs() > 10.0 * tol {
                    continue;
                }
                if kind.worst(&some(&points[h], 60)) > 10.0 * tol {
                    continue;
                }
                let mut both = all.clone();
                both.extend(&points[h]);
                if let Some(k) = fitted(kind, &both, tol) {
                    (kind, all) = (k, both);
                    with.push(h);
                }
            }
            for h in with {
                done[h] = true;
                for &t in &groups[h] {
                    self.tags[t as usize] = g as u32;
                }
            }
            self.kinds[g] = kind;
        }
    }
}

/// The surfaces the triangles of `m` lie on within `tol`; those told by the corners being on
/// them within `fine` first.
pub(super) fn segments(m: &Mesh, tol: f64, fine: f64) -> Segments {
    let mut s = Search {
        m,
        tags: vec![NONE; m.t.len()],
        kinds: Vec::new(),
        weak: Vec::new(),
    };
    let began = std::time::Instant::now();
    let told = |what: &str| {
        if super::traced() {
            eprintln!("recognize: {what} after {:.2?}", began.elapsed());
        }
    };
    let ask = |tol: f64, wide: bool, beside: bool| Ask { tol, wide, beside };
    s.curved(ask(fine, false, false));
    s.joined(fine);
    told("curved faces");
    let groups = s.planes(fine);
    let real = s.real(&groups, fine);
    for ((kind, all), _) in groups.into_iter().zip(real).filter(|x| x.1) {
        for t in all {
            s.tags[t as usize] = s.kinds.len() as u32;
        }
        s.kinds.push(kind);
        s.weak.push(false);
    }
    if tol > 2.0 * fine {
        s.loosened(tol);
        s.curved(ask((tol * fine).sqrt(), true, false));
        s.curved(ask(tol, true, false));
        s.joined(fine);
        s.drop_patches();
        told("those less exact");
    }
    s.settled(tol, fine);
    s.drop_ragged(tol);
    s.drop_drifting(tol);
    s.curved(ask(fine, false, true));
    if tol > 2.0 * fine {
        s.curved(ask(tol, true, true));
    }
    s.settled(tol, fine);
    s.drop_ragged(tol);
    s.drop_drifting(tol);
    told("those between others");
    s.joined(fine);
    s.aligned(tol, fine);
    s.joined(fine);
    let groups = s.planes(tol);
    let real = s.real(&groups, fine);
    let mut facet = vec![false; s.kinds.len()];
    for ((kind, all), real) in groups.into_iter().zip(real) {
        for t in all {
            s.tags[t as usize] = s.kinds.len() as u32;
        }
        s.kinds.push(kind);
        facet.push(!real);
    }
    m.thin_ones_with_others(&mut s.tags);
    s.swallowed(tol);
    told("planes");
    Segments {
        tags: s.tags,
        kinds: s.kinds,
        facet,
    }
}

/// How the borders between the tags run: for each pair of tags side by side the length of the
/// border between them.
pub(super) fn borders(m: &Mesh, tags: &[u32]) -> BTreeMap<(u32, u32), f64> {
    let mut out = BTreeMap::new();
    for t in 0..m.t.len() {
        for k in 0..3 {
            let s = m.next[t][k];
            if s != NONE && tags[s as usize] != tags[t] {
                let p = m.corners(t as u32);
                let long = (p[(k + 1) % 3] - p[k]).length();
                *out.entry((tags[t], tags[s as usize])).or_insert(0.0) += long;
            }
        }
    }
    out
}
