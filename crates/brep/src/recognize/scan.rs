//! A mesh made of a scan sorted into the planes, cylinders, cones, spheres and tori of the part
//! that was measured: unlike in a mesh a CAD system wrote ([`super::segment`]) no corner lies
//! on its surface exactly, and the edges are rounded off.
//!
//! From a small patch in the middle of what is left a surface of each kind is fitted and grown
//! over the mesh as far as it lies within the noise, fitted anew and grown again; the simplest
//! kind that covers as much as any other is the one. Then the faces deal out the triangles
//! between them, and what goes on evenly but is none of these is freeform.

mod cut;
mod even;
pub mod round;
pub(crate) mod solid;
#[cfg(test)]
mod tests;

pub use cut::{Outline, Piece};
pub use even::Ties;
pub use solid::Made;

use super::fit::{refined, simple_starts, solved, torus_starts, unit, Facet, Kind};
use super::segment::{plane_through, Mesh, NONE};
use nurbix_mesh::TriMesh;
use nurbix_nurbs::work::checkpoint;
use nurbix_nurbs::Vec3;
use rayon::prelude::*;
use std::collections::{BTreeMap, BTreeSet, BinaryHeap};

/// How the faces are looked for.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Seek {
    /// How far a point may lie from the surface it was measured on; by the mesh's noise
    /// without it.
    pub tol: Option<f64>,
    /// The smallest face, by its width; some triangles without it.
    pub least: Option<f64>,
}

/// A face of the part as its scan shows it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Region {
    /// Freeform without one.
    pub shape: Option<Kind>,
    /// How far its points lie from the surface, as their root mean square.
    pub rms: f64,
    /// Ninety-five of a hundred points lie within this of it.
    pub most: f64,
    pub area: f64,
    /// How far it lies off on the average of places some triangles wide: where that is much,
    /// the surface is not quite the face's.
    pub bias: f64,
    /// It is the inside of a hole or a hollow.
    pub hollow: bool,
}

/// A scan's mesh sorted into faces.
#[derive(Clone, Debug, Default)]
pub struct Regions {
    /// The mesh, its long triangles split.
    pub mesh: TriMesh,
    /// The face of each triangle.
    pub of: Vec<u32>,
    pub faces: Vec<Region>,
    /// How rough the mesh is, and how far a point might lie from its surface.
    pub noise: f64,
    pub tol: f64,
    /// The usual length of the mesh's sides.
    pub side: f64,
    /// Some of each face's points, not those at its edges.
    on: Vec<Vec<Vec3>>,
}

/// Faces of a flat kind first: what tells a face with fewer numbers is the likelier.
fn rank(k: &Kind) -> usize {
    match k {
        Kind::Plane { .. } => 0,
        Kind::Cylinder { .. } => 1,
        Kind::Sphere { .. } => 2,
        Kind::Cone { .. } => 3,
        Kind::Torus { .. } => 4,
    }
}

/// The mesh with no side longer than `long`, each longer one split in its middle.
pub(crate) fn split_long(mesh: &TriMesh, long: f64) -> TriMesh {
    let mut v = mesh.vertices.clone();
    let mut t = mesh.triangles.clone();
    for _ in 0..12 {
        let mut mids: std::collections::HashMap<(u32, u32), u32> = Default::default();
        let mut next = Vec::with_capacity(t.len());
        for tri in &t {
            let mut at = [NONE; 3];
            for k in 0..3 {
                let (a, b) = (tri[k], tri[(k + 1) % 3]);
                if (v[a as usize] - v[b as usize]).length() > long {
                    at[k] = *mids.entry((a.min(b), a.max(b))).or_insert_with(|| {
                        v.push((v[a as usize] + v[b as usize]) * 0.5);
                        v.len() as u32 - 1
                    });
                }
            }
            let cut = at.iter().filter(|a| **a != NONE).count();
            match cut {
                0 => next.push(*tri),
                3 => {
                    let ([a, b, c], [x, y, z]) = (*tri, at);
                    next.extend([[a, x, z], [x, b, y], [z, y, c], [x, y, z]]);
                }
                1 => {
                    let k = (0..3).find(|k| at[*k] != NONE).unwrap_or(0);
                    let [a, b, c] = [0, 1, 2].map(|i| tri[(k + i) % 3]);
                    next.extend([[a, at[k], c], [at[k], b, c]]);
                }
                _ => {
                    // (the side without a middle from a to b)
                    let k = (0..3).find(|k| at[*k] == NONE).unwrap_or(0);
                    let [a, b, c] = [0, 1, 2].map(|i| tri[(k + i) % 3]);
                    let (y, z) = (at[(k + 1) % 3], at[(k + 2) % 3]);
                    next.push([z, y, c]);
                    let way = |p: u32, q: u32| (v[p as usize] - v[q as usize]).length();
                    match way(a, y) < way(b, z) {
                        true => next.extend([[a, b, y], [a, y, z]]),
                        false => next.extend([[a, b, z], [b, y, z]]),
                    }
                }
            }
        }
        let same = mids.is_empty();
        t = next;
        if same {
            break;
        }
    }
    TriMesh {
        vertices: v,
        triangles: t,
        ..Default::default()
    }
}

struct Sorter<'a> {
    m: &'a Mesh<'a>,
    /// The way out at each triangle, evened with its neighbours.
    n: Vec<Vec3>,
    /// The usual length of a side.
    side: f64,
    tol: f64,
    least: f64,
    of: Vec<u32>,
    kinds: Vec<(Kind, f64)>,
    /// Where a face was looked for in vain.
    tried: Vec<bool>,
}

/// A surface grown over the mesh.
struct Grown {
    kind: Kind,
    /// 1 where its way out is the part's, −1 in a hole.
    out: f64,
    tris: Vec<u32>,
    area: f64,
    rms: f64,
}

/// The cosine of how far the mesh may lean from the surface.
const LEAN: f64 = 0.94;

/// How far, as a share of the limit, the mesh may lie off its surface on the average of a place.
const WAVE: f64 = 0.2;

/// How far, as a share of the limit, the mesh lies off a surface at its border where that is not
/// where the face ends.
const PATCH: f64 = 0.3;

impl Sorter<'_> {
    /// How far the triangle is off the surface as it is met there, 1 at the limits; `None`
    /// where it faces another way.
    fn cost(&self, kind: &Kind, out: f64, t: u32) -> Option<f64> {
        let p = self.m.facets[t as usize].mid;
        let way = kind.normal(p).dot(self.n[t as usize]) * out;
        let off = kind.off(p).abs() / self.tol;
        (way > 0.5).then(|| off.max((1.0 - way) / (1.0 - LEAN)))
    }

    fn lies(&self, kind: &Kind, out: f64, t: u32) -> bool {
        self.cost(kind, out, t).is_some_and(|c| c < 1.0)
    }

    /// The free triangles within `reach` of `seed`, over sides where the mesh goes on evenly.
    fn patch(&self, seed: u32, reach: f64, seen: &mut Seen) -> Vec<u32> {
        let at = self.m.facets[seed as usize].mid;
        seen.anew();
        seen.mark(seed);
        let mut all = vec![seed];
        let mut k = 0;
        while k < all.len() && all.len() < 1500 {
            let t = all[k];
            for (s, _) in self.m.beside(t) {
                let near = (self.m.facets[s as usize].mid - at).length() < reach;
                let even = self.n[s as usize].dot(self.n[t as usize]) > 0.9;
                if near && even && self.of[s as usize] == NONE && seen.mark(s) {
                    all.push(s);
                }
            }
            k += 1;
        }
        all
    }

    /// The free triangles that lie on the surface and hang together with those of `from`.
    fn spread(&self, kind: &Kind, out: f64, from: &[u32], seen: &mut Seen) -> Vec<u32> {
        seen.anew();
        let mut all: Vec<u32> = Vec::new();
        for t in from {
            if self.lies(kind, out, *t) && seen.mark(*t) {
                all.push(*t);
            }
        }
        let mut k = 0;
        while k < all.len() {
            for (s, _) in self.m.beside(all[k]) {
                if self.of[s as usize] == NONE && !seen.has(s) && self.lies(kind, out, s) {
                    seen.mark(s);
                    all.push(s);
                }
            }
            k += 1;
        }
        all
    }

    /// Some of the corners of those of `tris` with all their neighbours among them.
    fn inner(&self, tris: &[u32], seen: &mut Seen, most: usize) -> Vec<Vec3> {
        seen.anew();
        tris.iter().for_each(|t| {
            seen.mark(*t);
        });
        let whole = |t: &&u32| self.m.beside(**t).all(|(s, _)| seen.has(s));
        let inside: Vec<u32> = tris.iter().filter(whole).copied().collect();
        let of = if inside.len() * 4 > tris.len() {
            &inside[..]
        } else {
            tris
        };
        let step = of.len().div_ceil(most).max(1);
        (of.iter().step_by(step))
            .map(|t| self.m.v[self.m.t[*t as usize][0] as usize])
            .collect()
    }

    /// The surface of the kind of `start` best through `points`, those far off left out.
    fn fitted(&self, start: Kind, points: &[Vec3]) -> Option<(Kind, f64)> {
        let fit = |start: Kind, points: &[Vec3]| match start {
            Kind::Plane { n, .. } => (points.len() > 2).then(|| plane_through(points, n).0),
            other => refined(other, points, self.tol),
        };
        let rms = |k: &Kind, points: &[Vec3]| {
            let sum: f64 = points.iter().map(|p| k.off(*p).powi(2)).sum();
            (sum / points.len().max(1) as f64).sqrt()
        };
        let first = fit(start, points)?;
        let far = 2.5 * rms(&first, points).max(0.1 * self.tol);
        let near: Vec<Vec3> = (points.iter().copied())
            .filter(|p| first.off(*p).abs() < far)
            .collect();
        let best = if near.len() * 2 > points.len() {
            fit(first, &near).unwrap_or(first)
        } else {
            first
        };
        let r = rms(&best, &near);
        Some((best, r))
    }

    /// The surface that starts as `kind` on `patch`, grown as far as it goes.
    fn grown(&self, kind: Kind, patch: &[u32], seen: &mut Seen) -> Option<Grown> {
        let side: f64 = (patch.iter())
            .map(|t| {
                let f = &self.m.facets[*t as usize];
                f.area * kind.normal(f.mid).dot(self.n[*t as usize])
            })
            .sum();
        let out = side.signum();
        let mut kind = kind;
        let (mut tris, mut rms) = (Vec::new(), 0.0);
        let mut area = 0.0;
        for turn in 0..14 {
            let next = self.spread(&kind, out, patch, seen);
            if next.len() * 2 < patch.len() && turn == 0 || next.is_empty() {
                return None;
            }
            let now: f64 = next.iter().map(|t| self.m.facets[*t as usize].area).sum();
            let done = turn > 1 && now < 1.01 * area;
            if turn > 1 && now < 0.9 * area {
                break;
            }
            (tris, area) = (next, now);
            if done {
                break;
            }
            let points = self.inner(&tris, seen, if turn < 6 { 400 } else { 1500 });
            let Some((k, r)) = self.fitted(kind, &points) else {
                break;
            };
            (kind, rms) = (k, r);
        }
        Some(Grown {
            kind,
            out,
            tris,
            area,
            rms,
        })
    }

    /// The face round the triangle `seed`.
    fn face(&self, seed: u32, seen: &mut Seen) -> Option<Grown> {
        let mut best: Option<Grown> = None;
        for reach in [5.0, 9.0, 3.0] {
            let patch = self.patch(seed, reach * self.side, seen);
            if patch.len() < 14 {
                continue;
            }
            let facets: Vec<Facet> = (patch.iter())
                .map(|t| Facet {
                    n: self.n[*t as usize],
                    ..self.m.facets[*t as usize]
                })
                .collect();
            let points: Vec<Vec3> = (patch.iter())
                .map(|t| self.m.v[self.m.t[*t as usize][0] as usize])
                .collect();
            let facing = self.n[seed as usize];
            let mut starts = vec![plane_through(&points, facing).0];
            starts.extend(simple_starts(&facets, &points));
            starts.extend(torus_starts(&facets, &points).into_iter().take(2));
            let mut all: Vec<Grown> = (starts.into_iter())
                .filter_map(|s| {
                    let kind = self.fitted(s, &points)?.0;
                    self.grown(kind, &patch, seen)
                })
                .collect();
            all.retain(|g| self.enough(g));
            let Some(widest) = all.iter().map(|g| g.area).max_by(f64::total_cmp) else {
                continue;
            };
            let wide = |g: &&Grown| g.area > 0.92 * widest;
            let even = (all.iter().filter(wide).map(|g| g.rms)).fold(f64::INFINITY, f64::min);
            all.sort_by_key(|g| rank(&g.kind));
            let good = all
                .into_iter()
                .find(|g| g.area > 0.92 * widest && g.rms < 1.2 * even + 0.1 * self.tol);
            if let Some(g) = good {
                if best.as_ref().is_none_or(|b| g.area > 1.1 * b.area) {
                    best = Some(g);
                }
            }
            // (a wide face is the same from any patch)
            if best
                .as_ref()
                .is_some_and(|b| b.tris.len() > 6 * patch.len())
            {
                break;
            }
        }
        best
    }

    /// Whether there is enough of it to be told from chance.
    fn enough(&self, g: &Grown) -> bool {
        let wide = self.least.max(3.0 * self.side);
        g.tris.len() >= 24 && g.area > wide * wide && g.rms < 0.6 * self.tol
    }

    /// All faces, the evenest places first.
    fn sort(&mut self) {
        let count = self.m.t.len();
        // how much the mesh turns round each triangle
        let turn: Vec<f32> = (0..count as u32)
            .into_par_iter()
            .map(|t| {
                let n = self.n[t as usize];
                let mut least: f64 = 1.0;
                for (s, _) in self.m.beside(t) {
                    for (r, _) in self.m.beside(s) {
                        least = least.min(n.dot(self.n[r as usize]));
                    }
                }
                least as f32
            })
            .collect();
        let mut order: Vec<u32> = (0..count as u32).collect();
        // (alike ones in no order: places far apart are tried in turn)
        let mixed = |t: u32| t.wrapping_mul(2654435761);
        let step = |t: u32| ((1.0 - turn[t as usize]) * 200.0) as u32;
        order.par_sort_unstable_by_key(|t| (step(*t), mixed(*t)));
        let mut tried = std::mem::take(&mut self.tried);
        let mut seen = Seen::new(count);
        let mut at = 0;
        while at < order.len() {
            checkpoint();
            // (several places at once; what lies on one found before is tried again)
            let mut seeds: Vec<u32> = Vec::new();
            while at < order.len() && seeds.len() < 12 {
                let t = order[at];
                at += 1;
                if self.of[t as usize] != NONE || tried[t as usize] {
                    continue;
                }
                // (and none beside another)
                for s in self.patch(t, 2.0 * self.side, &mut seen) {
                    tried[s as usize] = true;
                }
                seeds.push(t);
            }
            let mut got: Vec<Grown> = (seeds.par_iter())
                .map_init(|| Seen::new(count), |seen, t| self.face(*t, seen))
                .flatten()
                .collect();
            got.sort_by(|a, b| b.area.total_cmp(&a.area));
            for g in got {
                let free = g
                    .tris
                    .iter()
                    .filter(|t| self.of[**t as usize] == NONE)
                    .count();
                if free * 10 < g.tris.len() * 9 {
                    // (most of it is one found a moment before)
                    for t in &g.tris {
                        if self.of[*t as usize] == NONE {
                            tried[*t as usize] = false;
                        }
                    }
                    continue;
                }
                let tag = self.kinds.len() as u32;
                for t in &g.tris {
                    if self.of[*t as usize] == NONE {
                        self.of[*t as usize] = tag;
                    }
                }
                self.kinds.push((g.kind, g.out));
            }
        }
        self.tried = tried;
    }

    /// The faces' triangles, by face.
    fn lists(&self) -> Vec<Vec<u32>> {
        let mut out = vec![Vec::new(); self.kinds.len()];
        for (t, g) in self.of.iter().enumerate() {
            // (the freeform ones are numbered after them)
            if (*g as usize) < out.len() {
                out[*g as usize].push(t as u32);
            }
        }
        out
    }

    /// The triangles at the borders given to the face they lie on best, and each surface
    /// fitted to its own again.
    fn dealt_out(&mut self, rounds: usize) {
        for _ in 0..rounds {
            checkpoint();
            let next: Vec<u32> = (0..self.m.t.len() as u32)
                .into_par_iter()
                .map(|t| {
                    let own = self.of[t as usize];
                    let cost = |g: u32, t: u32| {
                        let (k, out) = &self.kinds[g as usize];
                        self.cost(k, *out, t).unwrap_or(f64::INFINITY)
                    };
                    let now = match own {
                        NONE => 1.5,
                        g => cost(g, t) - 0.1,
                    };
                    let mut best = (now, own);
                    for (s, _) in self.m.beside(t) {
                        let g = self.of[s as usize];
                        if g != own && g != NONE {
                            let c = cost(g, t);
                            if c < best.0 {
                                best = (c, g);
                            }
                        }
                    }
                    best.1
                })
                .collect();
            let same = next == self.of;
            self.of = next;
            if same {
                break;
            }
        }
    }

    fn fitted_again(&mut self) {
        let lists = self.lists();
        let count = self.m.t.len();
        self.kinds = (lists.par_iter().zip(&self.kinds))
            .map_init(
                || Seen::new(count),
                |seen, (tris, (k, out))| {
                    if tris.len() < 12 {
                        return (*k, *out);
                    }
                    let points = self.inner(tris, seen, 3000);
                    let fit = self.fitted(*k, &points).map_or(*k, |f| f.0);
                    // (its way out stays the same)
                    let p = self.m.facets[tris[0] as usize].mid;
                    let out = match k.normal(p).dot(fit.normal(p)) < 0.0 {
                        true => -out,
                        false => *out,
                    };
                    (fit, out)
                },
            )
            .collect();
    }

    /// Each face's surface chosen anew among all kinds, now that the face is whole: the one
    /// with the fewest numbers that tells it about as well as any. A cone that hardly opens is
    /// a cylinder, a ball as large as the world a plane.
    fn chosen_again(&mut self) {
        let lists = self.lists();
        let count = self.m.t.len();
        self.kinds = (lists.par_iter().zip(&self.kinds))
            .map_init(
                || Seen::new(count),
                |seen, (tris, (k, out))| {
                    if tris.len() < 12 {
                        return (*k, *out);
                    }
                    let points = self.inner(tris, seen, 1500);
                    let facets: Vec<Facet> = (tris.iter())
                        .step_by(tris.len().div_ceil(600))
                        .map(|t| Facet {
                            n: self.n[*t as usize],
                            ..self.m.facets[*t as usize]
                        })
                        .collect();
                    let p = self.m.facets[tris[0] as usize].mid;
                    let mut ways = vec![*k, plane_through(&points, k.normal(p) * *out).0];
                    ways.extend(simple_starts(&facets, &points));
                    ways.extend(torus_starts(&facets, &points).into_iter().take(3));
                    ways.extend(k.axis().map(|(o, axis)| {
                        let far = |p: &Vec3| ((*p - o).cross(axis)).length();
                        let r = points.iter().map(far).sum::<f64>() / points.len() as f64;
                        Kind::Cylinder { o, axis, r }
                    }));
                    let mut fits: Vec<(Kind, f64)> = (ways.into_iter())
                        .filter_map(|w| self.fitted(w, &points))
                        .collect();
                    let even = fits.iter().map(|f| f.1).fold(f64::INFINITY, f64::min);
                    fits.sort_by(|a, b| rank(&a.0).cmp(&rank(&b.0)).then(a.1.total_cmp(&b.1)));
                    let good = |f: &(Kind, f64)| f.1 <= 1.2 * even + 0.06 * self.tol;
                    let Some((w, _)) = fits.into_iter().find(good) else {
                        return (*k, *out);
                    };
                    let side: f64 = (facets.iter())
                        .map(|f| f.area * f.n.dot(w.normal(f.mid)))
                        .sum();
                    (w, side.signum())
                },
            )
            .collect();
    }

    /// How far the mesh lies off the surface on the average of places some triangles wide: noise
    /// is evened out there, and what is left is that the surface is not the face's.
    fn bias(&self, kind: &Kind, tris: &[u32], seen: &mut Seen) -> f64 {
        // (not at the edges, which the mesh rounds)
        let mut own = tris.to_vec();
        for _ in 0..3 {
            seen.anew();
            own.iter().for_each(|t| {
                seen.mark(*t);
            });
            let inside = |t: &u32| self.m.beside(*t).all(|(s, _)| seen.has(s));
            let next: Vec<u32> = own.iter().filter(|t| inside(t)).copied().collect();
            if next.len() < 60 {
                break;
            }
            own = next;
        }
        let cell = 7.0 * self.side;
        let mut at: BTreeMap<[i64; 3], (f64, usize)> = BTreeMap::new();
        for t in &own {
            let p = self.m.facets[*t as usize].mid;
            let c = at
                .entry([p.x, p.y, p.z].map(|x| (x / cell).floor() as i64))
                .or_default();
            *c = (c.0 + kind.off(p), c.1 + 1);
        }
        let (mut sum, mut count) = (0.0, 0);
        for (off, n) in at.values().filter(|c| c.1 >= 25) {
            sum += off * off / *n as f64;
            count += n;
        }
        (sum / count.max(1) as f64).sqrt()
    }

    /// Faces whose triangles do not lie on their surface after all.
    fn astray(&self) -> Vec<u32> {
        let lists = self.lists();
        let count = self.m.t.len();
        (0..self.kinds.len())
            .into_par_iter()
            .map_init(
                || Seen::new(count),
                |seen, g| {
                    let points = self.inner(&lists[g], seen, 1000);
                    let k = &self.kinds[g].0;
                    let sum: f64 = points.iter().map(|p| k.off(*p).powi(2)).sum();
                    let rms = (sum / points.len().max(1) as f64).sqrt();
                    (rms > 0.6 * self.tol).then_some(g as u32)
                },
            )
            .flatten()
            .collect()
    }

    /// Faces that are but the rounding of an edge in the mesh: bent as tightly as it can show,
    /// or no wider than some triangles.
    fn roundings(&self) -> Vec<u32> {
        let lists = self.lists();
        let mut border = vec![0u32; self.kinds.len()];
        for t in 0..self.m.t.len() as u32 {
            let g = self.of[t as usize];
            if g != NONE {
                let out = self.m.beside(t).filter(|(s, _)| self.of[*s as usize] != g);
                border[g as usize] += out.count() as u32;
            }
        }
        (0..self.kinds.len())
            .filter(|g| {
                let tight = match self.kinds[*g].0 {
                    Kind::Plane { .. } | Kind::Cone { .. } => f64::INFINITY,
                    Kind::Cylinder { r, .. } | Kind::Sphere { r, .. } => r,
                    Kind::Torus { minor, .. } => minor,
                };
                let area: f64 = (lists[*g].iter())
                    .map(|t| self.m.facets[*t as usize].area)
                    .sum();
                // (a border of triangles' sides is longer than the line it follows)
                let wide = 2.0 * area / (0.75 * self.side * f64::from(border[*g]).max(1.0));
                let least = self.least.max(match self.kinds[*g].0.is_plane() {
                    true => 2.0 * self.side,
                    false => 3.0 * self.side,
                });
                tight < 2.2 * self.side || wide < least
            })
            .map(|g| g as u32)
            .collect()
    }

    /// Faces side by side on one surface made one.
    fn joined(&mut self) {
        let mut lists = self.lists();
        let mut pairs: BTreeSet<(u32, u32)> = BTreeSet::new();
        for t in 0..self.m.t.len() as u32 {
            let g = self.of[t as usize];
            for (s, _) in self.m.beside(t) {
                let h = self.of[s as usize];
                if g < h && h != NONE {
                    pairs.insert((g, h));
                }
            }
        }
        let mut seen = Seen::new(self.m.t.len());
        let mut name: Vec<u32> = (0..self.kinds.len() as u32).collect();
        for (g, h) in pairs {
            let (g, h) = (name[g as usize], name[h as usize]);
            if g == h {
                continue;
            }
            let (a, b) = match lists[g as usize].len() >= lists[h as usize].len() {
                true => (g, h),
                false => (h, g),
            };
            let (kind, out) = self.kinds[a as usize];
            let small = &lists[b as usize];
            let on = small.iter().filter(|t| self.lies(&kind, out, **t)).count();
            if on * 10 <= small.len() * 8 {
                continue;
            }
            // (one that is off all over is another, if only by a little)
            if small.len() > 200 {
                let points = self.inner(small, &mut seen, 1500);
                let all: Vec<u32> = [&lists[a as usize][..], small].concat();
                let both = self.inner(&all, &mut seen, 1500);
                let Some((k, _)) = self.fitted(kind, &both) else {
                    continue;
                };
                let off = points.iter().map(|p| k.off(*p)).sum::<f64>() / points.len() as f64;
                if off.abs() > WAVE * self.tol || self.bias(&k, &all, &mut seen) > WAVE * self.tol {
                    continue;
                }
                self.kinds[a as usize].0 = k;
            }
            let more = std::mem::take(&mut lists[b as usize]);
            lists[a as usize].extend(more);
            name.iter_mut().filter(|n| **n == b).for_each(|n| *n = a);
        }
        for g in &mut self.of {
            if *g != NONE {
                *g = name[*g as usize];
            }
        }
    }

    /// Of the border of each face with each other (or with what is none yet), how many of the
    /// mesh's sides it has, and how many of those the mesh goes on evenly over while lying off
    /// the face's surface: where a true face ends, the mesh is on it up to the end or turns
    /// away.
    fn patched(&self) -> BTreeMap<(u32, u32), (usize, usize)> {
        let sides: Vec<((u32, u32), bool)> = (0..self.m.t.len() as u32)
            .into_par_iter()
            .flat_map_iter(|t| {
                let g = self.of[t as usize];
                let own =
                    (self.m.beside(t)).filter(move |(s, _)| g != NONE && self.of[*s as usize] != g);
                own.map(move |(s, _)| ((g, self.of[s as usize]), self.passes(t, s)))
            })
            .collect();
        let mut all: BTreeMap<(u32, u32), (usize, usize)> = BTreeMap::new();
        for (pair, passes) in sides {
            let n = all.entry(pair).or_default();
            *n = (n.0 + 1, n.1 + usize::from(passes));
        }
        all
    }

    /// Whether the mesh goes on evenly from `t` into `s` of another face while off the surface
    /// of the first.
    fn passes(&self, t: u32, s: u32) -> bool {
        let g = self.of[t as usize];
        let k = &self.kinds[g as usize].0;
        let mut near = vec![t, s];
        for (r, _) in self.m.beside(t).chain(self.m.beside(s)) {
            near.push(r);
            near.extend(self.m.beside(r).map(|q| q.0));
        }
        near.sort_unstable();
        near.dedup();
        // (over the border as it runs there, not over this one side of it)
        let mut mid = [(Vec3::ZERO, 0.0); 2];
        let mut off = 0.0;
        for r in &near {
            let p = self.m.facets[*r as usize].mid;
            let m = &mut mid[usize::from(self.of[*r as usize] != g)];
            *m = (m.0 + p, m.1 + 1.0);
            off += k.off(p);
        }
        let way = mid[1].0 * (1.0 / mid[1].1) - mid[0].0 * (1.0 / mid[0].1);
        // (the mean of some round it: the noise is not meant)
        let off = (off / near.len() as f64).abs() > PATCH * self.tol;
        (off || self.of[s as usize] == NONE) && self.even_over(t, s, way)
    }

    /// The faces that are but pieces of a freeform surface that happen to lie on something
    /// simpler: the mesh goes on evenly from them, and more of it lies on their surface the
    /// more is allowed.
    fn pieces(&self) -> BTreeSet<u32> {
        let mut whole = vec![(0usize, 0usize); self.kinds.len()];
        for ((g, _), (n, over)) in &self.patched() {
            let w = &mut whole[*g as usize];
            *w = (w.0 + n, w.1 + over);
        }
        let lists = self.lists();
        let count = self.m.t.len();
        (0..lists.len())
            .into_par_iter()
            .map_init(
                || Seen::new(count),
                |seen, g| {
                    let (n, over) = whole[g];
                    let share = over as f64 / n.max(1) as f64;
                    let free = share > 0.6 || share > 0.2 && self.grows(g, &lists[g], seen) > 1.16;
                    free.then_some(g as u32)
                },
            )
            .flatten()
            .collect()
    }

    /// How much more of the mesh, all else aside, lies on a face's surface when twice as much
    /// is allowed: no more where the face ends at its edges, and much more of a freeform
    /// surface.
    fn grows(&self, g: usize, tris: &[u32], seen: &mut Seen) -> f64 {
        let (kind, out) = self.kinds[g];
        let mut area = [0.0; 2];
        for (wide, area) in [1.0, 2.0].into_iter().zip(&mut area) {
            let on = |t: u32| {
                let p = self.m.facets[t as usize].mid;
                let way = kind.normal(p).dot(self.n[t as usize]) * out;
                kind.off(p).abs() < wide * self.tol && way > LEAN
            };
            seen.anew();
            let mut all: Vec<u32> = Vec::new();
            for t in tris {
                if on(*t) && seen.mark(*t) {
                    all.push(*t);
                }
            }
            let mut k = 0;
            while k < all.len() {
                for (s, _) in self.m.beside(all[k]) {
                    if !seen.has(s) && on(s) {
                        seen.mark(s);
                        all.push(s);
                    }
                }
                k += 1;
            }
            *area = all.iter().map(|t| self.m.facets[*t as usize].area).sum();
        }
        area[1] / area[0].max(1e-300)
    }

    /// Whether the mesh turns but little from some triangles before the side between `t` and
    /// `s` to some after it, going the way `way`.
    fn even_over(&self, t: u32, s: u32, way: Vec3) -> bool {
        let go = |from: u32, way: Vec3| {
            let mut at = from;
            for _ in 0..8 {
                let along = |r: u32| {
                    (self.m.facets[r as usize].mid - self.m.facets[at as usize].mid).dot(way)
                };
                let next = self.m.beside(at).map(|r| r.0);
                match next.max_by(|a, b| along(*a).total_cmp(&along(*b))) {
                    Some(r) if along(r) > 0.0 => at = r,
                    _ => break,
                }
            }
            at
        };
        let (a, b) = (go(t, -way), go(s, way));
        self.n[a as usize].dot(self.n[b as usize]) > 0.9
    }

    /// Only the faces some triangle still has, numbered by their size.
    fn named_anew(&mut self) {
        let lists = self.lists();
        let size = |g: usize| -> f64 {
            (lists[g].iter())
                .map(|t| self.m.facets[*t as usize].area)
                .sum()
        };
        let sizes: Vec<f64> = (0..lists.len()).map(size).collect();
        let mut order: Vec<usize> = (0..lists.len()).filter(|g| !lists[*g].is_empty()).collect();
        order.sort_by(|a, b| sizes[*b].total_cmp(&sizes[*a]).then(a.cmp(b)));
        let mut name = vec![NONE; lists.len()];
        for (new, old) in order.iter().enumerate() {
            name[*old] = new as u32;
        }
        for g in &mut self.of {
            if *g != NONE {
                *g = name[*g as usize];
            }
        }
        self.kinds = order.iter().map(|g| self.kinds[*g]).collect();
    }

    /// What is on no face: the roundings of the edges dealt out to the faces beside them by how
    /// far they lie off, and the rest as freeform faces.
    fn rest(&mut self) -> Vec<Vec<u32>> {
        let count = self.m.t.len();
        let first = self.kinds.len() as u32;
        let key = |v: f64| std::cmp::Reverse((v * 1e9 / self.side.max(1e-300)) as u64);
        // a flood from the faces, where it lies nearest to one first
        let flood = |of: &mut Vec<u32>, most: f64| {
            let off = |g: u32, t: u32| -> f64 {
                let p = self.m.facets[t as usize].mid;
                match self.kinds.get(g as usize) {
                    Some((k, out)) => {
                        let way = k.normal(p).dot(self.n[t as usize]) * out;
                        k.off(p).abs() + 0.5 * self.side * (1.0 - way)
                    }
                    None => 0.3 * self.side,
                }
            };
            let mut heap = BinaryHeap::new();
            let reach = |of: &Vec<u32>, heap: &mut BinaryHeap<_>, t: u32| {
                let g = of[t as usize];
                for (s, _) in self.m.beside(t) {
                    if of[s as usize] == NONE {
                        let d = off(g, s);
                        if d < most {
                            heap.push((key(d), std::cmp::Reverse((s, g))));
                        }
                    }
                }
            };
            for t in 0..count as u32 {
                if of[t as usize] != NONE {
                    reach(of, &mut heap, t);
                }
            }
            while let Some((_, std::cmp::Reverse((t, g)))) = heap.pop() {
                if of[t as usize] == NONE {
                    of[t as usize] = g;
                    reach(of, &mut heap, t);
                }
            }
        };
        let mut of = std::mem::take(&mut self.of);
        flood(&mut of, 1.3 * self.side + self.tol);
        // what hangs together of the rest, large enough to be something
        let mut done = vec![false; count];
        let mut many = 0;
        for t in 0..count as u32 {
            if of[t as usize] != NONE || done[t as usize] {
                continue;
            }
            done[t as usize] = true;
            let mut own = vec![t];
            let mut k = 0;
            while k < own.len() {
                for (s, _) in self.m.beside(own[k]) {
                    if of[s as usize] == NONE && !done[s as usize] {
                        done[s as usize] = true;
                        own.push(s);
                    }
                }
                k += 1;
            }
            if own.len() >= 30 || first == 0 {
                own.iter().for_each(|t| of[*t as usize] = first + many);
                many += 1;
            }
        }
        flood(&mut of, f64::INFINITY);
        self.of = of;
        let mut free = vec![Vec::new(); many as usize];
        for (t, g) in self.of.iter().enumerate() {
            if let Some(own) = (*g).checked_sub(first).filter(|_| *g != NONE) {
                free[own as usize].push(t as u32);
            }
        }
        free
    }
}

/// Which triangles were met on a walk; quick to begin anew.
struct Seen {
    at: Vec<u32>,
    now: u32,
}

impl Seen {
    fn new(n: usize) -> Seen {
        Seen {
            at: vec![0; n],
            now: 0,
        }
    }

    fn anew(&mut self) {
        self.now += 1;
    }

    /// Whether it was not met before.
    fn mark(&mut self, t: u32) -> bool {
        let new = self.at[t as usize] != self.now;
        self.at[t as usize] = self.now;
        new
    }

    fn has(&self, t: u32) -> bool {
        self.at[t as usize] == self.now
    }
}

/// How far the corners of the mesh usually lie from an even surface through those round them.
fn noise(m: &Mesh, n: &[Vec3], side: f64) -> f64 {
    let count = m.t.len();
    let step = count.div_ceil(2000).max(1);
    let mut all: Vec<f64> = (0..count)
        .into_par_iter()
        .step_by(step)
        .filter_map(|seed| {
            let at = m.facets[seed].mid;
            let mut own = BTreeSet::from([seed as u32]);
            let mut line = vec![seed as u32];
            let mut k = 0;
            while k < line.len() && line.len() < 120 {
                for (s, _) in m.beside(line[k]) {
                    let near = (m.facets[s as usize].mid - at).length() < 3.5 * side;
                    if near && own.insert(s) {
                        line.push(s);
                    }
                }
                k += 1;
            }
            let points = m.points(&line);
            let (x, y) = super::fit::across(n[seed]);
            let rows: Vec<([f64; 6], f64)> = (points.iter())
                .map(|p| {
                    let d = (*p - at) * (1.0 / side);
                    let (u, v) = (d.dot(x), d.dot(y));
                    ([1.0, u, v, u * u, u * v, v * v], d.dot(n[seed]))
                })
                .collect();
            if rows.len() < 14 {
                return None;
            }
            let (mut a, mut b) = ([[0.0; 7]; 7], [0.0; 7]);
            for (r, z) in &rows {
                for i in 0..6 {
                    for j in 0..6 {
                        a[i][j] += r[i] * r[j];
                    }
                    b[i] += r[i] * z;
                }
            }
            let c = solved(a, b, 6)?;
            let off = |(r, z): &([f64; 6], f64)| {
                let on: f64 = r.iter().zip(c).map(|(r, c)| r * c).sum();
                (on - z).powi(2)
            };
            let sum: f64 = rows.iter().map(off).sum();
            Some((sum / (rows.len() - 6) as f64).sqrt() * side)
        })
        .collect();
    all.sort_by(f64::total_cmp);
    // (where the triangles are too large for the part's small faces, only the calmest places
    // show the noise)
    let at = |tenths: usize| all.get(all.len() * tenths / 10).copied().unwrap_or(0.0);
    at(4).min(2.5 * at(1))
}

/// The faces of the part a scan's mesh shows (its corners welded).
pub fn scan_faces(mesh: &TriMesh, how: Seek) -> Result<Regions, String> {
    let size = (mesh.bounds()).map_or(0.0, |(lo, hi)| (hi - lo).length());
    if mesh.triangles.len() < 50 || size <= 0.0 {
        return Err("too few triangles to find faces in".into());
    }
    let mut sides: Vec<f64> = (mesh.triangles.iter())
        .flat_map(|t| {
            let p = t.map(|i| mesh.vertices[i as usize]);
            [0, 1, 2].map(|k| (p[(k + 1) % 3] - p[k]).length())
        })
        .collect();
    sides.par_sort_unstable_by(f64::total_cmp);
    // (where the mesh is coarse on flat faces, its usual side is that of the rest)
    let (few, mid) = (sides[sides.len() / 4], sides[sides.len() / 2]);
    let side = if mid > 2.0 * few { 1.5 * few } else { mid };
    let side = side.max(size / 1500.0);
    let even = split_long(mesh, 2.5 * side);
    checkpoint();
    let m = Mesh::new(&even.vertices, &even.triangles);
    // the ways out, evened twice over the corners
    let mut n: Vec<Vec3> = m.facets.iter().map(|f| f.n * f.area).collect();
    for _ in 0..2 {
        let mut at = vec![Vec3::ZERO; m.v.len()];
        for (t, n) in m.t.iter().zip(&n) {
            t.iter().for_each(|c| at[*c as usize] += *n);
        }
        n = (m.t.par_iter().zip(&m.facets))
            .map(|(t, f)| {
                let sum = t.iter().fold(Vec3::ZERO, |s, c| {
                    let a = at[*c as usize];
                    s + a * (1.0 / a.length().max(1e-300))
                });
                sum * (f.area.max(1e-12 * side * side) / sum.length().max(1e-300))
            })
            .collect();
    }
    n.iter_mut()
        .for_each(|n| *n = if n.length() > 0.0 { unit(*n) } else { *n });
    let noise = noise(&m, &n, side);
    // (never so much that the two sides of a low step would be one face)
    let tol = how
        .tol
        .unwrap_or((5.0 * noise + 0.04 * side).min(0.65 * side));
    checkpoint();
    let count = m.t.len();
    let mut s = Sorter {
        m: &m,
        n,
        side,
        tol,
        least: how.least.unwrap_or(0.0),
        of: vec![NONE; count],
        kinds: Vec::new(),
        tried: vec![false; count],
    };
    s.sort();
    for turn in 0..12 {
        s.dealt_out(6);
        s.fitted_again();
        s.chosen_again();
        s.joined();
        s.fitted_again();
        // (pieces of a freeform surface, where there is no other face to look for)
        let pieces = s.pieces();
        let mut bad: BTreeSet<u32> = s.roundings().into_iter().collect();
        bad.extend(s.astray());
        for (g, tried) in s.of.iter_mut().zip(&mut s.tried) {
            if pieces.contains(g) {
                (*g, *tried) = (NONE, true);
            } else if bad.contains(g) {
                (*g, *tried) = (NONE, turn > 0);
            }
        }
        bad.extend(pieces);
        s.named_anew();
        if bad.is_empty() {
            break;
        }
        if turn < 2 {
            // (the ground they give up may be another's)
            s.sort();
        }
    }
    let lists = s.lists();
    let free = s.rest();
    checkpoint();
    let all = s.lists();
    let mut on: Vec<Vec<Vec3>> = (lists.par_iter())
        .map_init(|| Seen::new(count), |seen, tris| s.inner(tris, seen, 1000))
        .collect();
    on.resize(lists.len() + free.len(), Vec::new());
    let mut faces: Vec<Region> = (lists.par_iter().zip(&all).zip(&s.kinds))
        .map_init(
            || Seen::new(count),
            |seen, ((tris, all), (k, out))| {
                let points = s.inner(tris, seen, 4000);
                let mut off: Vec<f64> = points.iter().map(|p| k.off(*p).abs()).collect();
                off.sort_by(f64::total_cmp);
                let sum: f64 = off.iter().map(|d| d * d).sum();
                Region {
                    shape: Some(*k),
                    rms: (sum / off.len().max(1) as f64).sqrt(),
                    most: off.get(off.len() * 95 / 100).copied().unwrap_or(0.0),
                    area: all.iter().map(|t| m.facets[*t as usize].area).sum(),
                    bias: s.bias(k, tris, seen),
                    hollow: *out < 0.0 && !k.is_plane(),
                }
            },
        )
        .collect();
    faces.extend(free.iter().map(|tris| Region {
        shape: None,
        rms: 0.0,
        most: 0.0,
        area: tris.iter().map(|t| m.facets[*t as usize].area).sum(),
        bias: 0.0,
        hollow: false,
    }));
    let of = s.of;
    Ok(Regions {
        of,
        faces,
        noise,
        tol,
        on,
        side,
        mesh: TriMesh {
            triangles: m.t.clone(),
            vertices: even.vertices.clone(),
            ..Default::default()
        },
    })
}
