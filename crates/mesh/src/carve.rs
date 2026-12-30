//! Material that a tool cuts from any direction: a grid of points that each know how far they
//! are from its surface, up to a few cells ([`Carve`]). Between the points that distance runs
//! straight, so a smooth surface lies far truer than a cell is wide; an edge is rounded by about
//! half a cell. Taking the tool away is a comparison at each point, whatever way it leans.
//!
//! What the tool must not cut into is not read off the grid: the part, and what holds it, are
//! measured against the tool itself ([`crate::cutter::Keep`]).

use crate::cutter::{Body, Drum, Keep, Pose};
use crate::post::{Move, Program};
use crate::setup::Side;
use crate::stock::{Report, Stock, Tool};
use crate::tree::Tree;
use crate::TriMesh;
use nurbix_nurbs::Vec3;
use rayon::prelude::*;

/// How many cells from the surface the distance is known.
const FAR: f64 = 3.0;
/// The points are worked on in blocks this many wide and deep, and this many high.
const TILE: usize = 8;
const HIGH: usize = 4;

/// How deep in a drum a row of points lies (under 0: outside), the first at `v` from the
/// tool's tip, the next ones `cell` on along x.
#[inline]
fn row(d: &Drum, axis: [f32; 3], v: [f32; 3], cell: f32) -> [f32; TILE] {
    let (from, to, radius, c) = (d.from as f32, d.to as f32, d.radius as f32, d.corner as f32);
    let yz = v[1] * v[1] + v[2] * v[2];
    let up = v[1] * axis[1] + v[2] * axis[2];
    let mut r = [0f32; TILE];
    let mut h = [0f32; TILE];
    for i in 0..TILE {
        let x = v[0] + i as f32 * cell;
        h[i] = x * axis[0] + up;
        r[i] = (x * x + yz - h[i] * h[i]).max(0.0).sqrt();
    }
    let mut out = [0f32; TILE];
    if d.point > 0.0 {
        let (s, k) = (d.point.sin() as f32, d.point.cos() as f32);
        for i in 0..TILE {
            let low = (r[i] - radius).max(r[i] * k - (h[i] - from) * s);
            out[i] = -low.max(h[i] - to);
        }
        return out;
    }
    let flat = radius - c;
    for i in 0..TILE {
        let (a, b) = (r[i] - flat, from + c - h[i]);
        let round = (a * a + b * b).sqrt();
        let low = if a > 0.0 && b > 0.0 { round } else { a.max(b) };
        out[i] = -(low - c).max(h[i] - to);
    }
    out
}

#[derive(Clone, Debug)]
pub struct Carve {
    pub lo: Vec3,
    pub cell: f64,
    pub n: [usize; 3],
    /// How far each point lies outside the material (under 0: in it).
    d: Vec<f32>,
}

/// The lowest and the highest of a height map round each of its cells, `k` cells every way.
fn round(s: &Stock, h: &[f64], k: usize) -> (Vec<f64>, Vec<f64>) {
    let run = |a: &[f64], pick: fn(f64, f64) -> f64, along: bool| -> Vec<f64> {
        (0..a.len())
            .into_par_iter()
            .map(|c| {
                let (i, j) = (c % s.nx, c / s.nx);
                let (at, n) = if along { (i, s.nx) } else { (j, s.ny) };
                (at.saturating_sub(k)..(at + k + 1).min(n))
                    .map(|m| a[if along { j * s.nx + m } else { m * s.nx + i }])
                    .fold(a[c], pick)
            })
            .collect()
    };
    let low = run(&run(h, f64::min, true), f64::min, false);
    let high = run(&run(h, f64::max, true), f64::max, false);
    (low, high)
}

impl Carve {
    /// All material between two corners, in cells about `cell` wide, no more than `most` of them.
    pub fn full(lo: Vec3, hi: Vec3, cell: f64, most: usize) -> Carve {
        let size = hi - lo;
        let volume = size.x.max(1e-9) * size.y.max(1e-9) * size.z.max(1e-9);
        let cell = cell.max((volume / most.max(1) as f64).cbrt());
        let n = [size.x, size.y, size.z].map(|w| (w / cell).ceil() as usize + 1);
        Carve {
            lo,
            cell,
            n,
            d: vec![(-FAR * cell) as f32; n[0] * n[1] * n[2]],
        }
    }

    fn far(&self) -> f64 {
        FAR * self.cell
    }

    pub fn point(&self, i: usize, j: usize, k: usize) -> Vec3 {
        self.lo + Vec3::new(i as f64, j as f64, k as f64) * self.cell
    }

    /// How far `p` lies outside the material (under 0: in it), as far as a few cells.
    pub fn at(&self, p: Vec3) -> f64 {
        let q = (p - self.lo) / self.cell;
        let mut c = [0usize; 3];
        let mut f = [0.0; 3];
        for (a, v) in [q.x, q.y, q.z].into_iter().enumerate() {
            if v.is_nan() || v < 0.0 || v > (self.n[a] - 1) as f64 {
                return self.far();
            }
            c[a] = (v as usize).min(self.n[a].saturating_sub(2));
            f[a] = v - c[a] as f64;
        }
        let [nx, ny, _] = self.n;
        let k0 = (c[2] * ny + c[1]) * nx + c[0];
        let (dx, dy) = (1.min(self.n[0] - 1), nx * 1.min(self.n[1] - 1));
        let dz = nx * ny * 1.min(self.n[2] - 1);
        let v = |o: usize| f64::from(self.d[k0 + o]);
        let mix = |a: f64, b: f64, t: f64| a + (b - a) * t;
        let row = |o: usize| mix(v(o), v(o + dx), f[0]);
        let flat = |o: usize| mix(row(o), row(o + dy), f[1]);
        mix(flat(0), flat(dz), f[2])
    }

    /// The same material in no more than about `cells` cells.
    pub fn coarser(&self, cells: usize) -> Carve {
        let all = self.n.iter().product::<usize>();
        if all <= cells {
            return self.clone();
        }
        let hi = self.point(self.n[0] - 1, self.n[1] - 1, self.n[2] - 1);
        let mut out = Carve::full(self.lo, hi, self.cell, cells);
        out.less(|p| self.at(p));
        out
    }

    /// Which way out of the material is at `p`.
    pub fn out(&self, p: Vec3) -> Vec3 {
        let h = 0.5 * self.cell;
        let e = |x: f64, y: f64, z: f64| Vec3::new(x * h, y * h, z * h);
        let g = |a: Vec3| self.at(p + a) - self.at(p - a);
        crate::cutter::unit(Vec3::new(
            g(e(1.0, 0.0, 0.0)),
            g(e(0.0, 1.0, 0.0)),
            g(e(0.0, 0.0, 1.0)),
        ))
    }

    /// Air wherever `air` is over 0: how far from the material a place is.
    pub fn less(&mut self, air: impl Fn(Vec3) -> f64 + Sync) {
        let [nx, ny, _] = self.n;
        let (lo, cell, far) = (self.lo, self.cell, self.far());
        self.d
            .par_chunks_mut(nx * ny)
            .enumerate()
            .for_each(|(k, layer)| {
                for (c, d) in layer.iter_mut().enumerate() {
                    let p = lo + Vec3::new((c % nx) as f64, (c / nx) as f64, k as f64) * cell;
                    let v = air(p).clamp(-far, far) as f32;
                    *d = d.max(v);
                }
            });
    }

    /// Air over a height map that `to` leads to from here; where the map does not reach, or
    /// has no material down to its bottom, `open` says there is none.
    pub fn under(&mut self, s: &Stock, open: bool, to: impl Fn(Vec3) -> Vec3 + Sync) {
        let far = self.far();
        // (a cell nothing was cut in is as high as can be, one without material as low)
        let h: Vec<f64> = (s.z.iter())
            .map(|z| match open && *z <= s.bottom {
                true => -1e9,
                false => z.min(1e9),
            })
            .collect();
        let k = (far / s.cell).ceil() as usize + 1;
        let (low, high) = round(s, &h, k);
        // a slope up to about 60 degrees is one surface, a steeper step a wall
        const STEEP: f64 = 1.75;
        let off = |q: Vec3| -> f64 {
            let (x, y) = ((q.x - s.lo[0]) / s.cell, (q.y - s.lo[1]) / s.cell);
            if !(x >= 0.0 && y >= 0.0 && x < s.nx as f64 && y < s.ny as f64) {
                return if open { far } else { -far };
            }
            let (i, j) = (x as usize, y as usize);
            let me = j * s.nx + i;
            if q.z > high[me] + far {
                return far;
            }
            if q.z < low[me] - far {
                return -far;
            }
            // the slope between the four cells round it
            let (a, b) = ((x - 0.5).max(0.0) as usize, (y - 0.5).max(0.0) as usize);
            let (a, b) = (a.min(s.nx - 2), b.min(s.ny - 2));
            let (u, v) = (x - 0.5 - a as f64, y - 0.5 - b as f64);
            let four = [(0, 0), (1, 0), (0, 1), (1, 1)].map(|(p, q)| h[(b + q) * s.nx + a + p]);
            let span = four.iter().fold(f64::MIN, |m, v| m.max(*v))
                - four.iter().fold(f64::MAX, |m, v| m.min(*v));
            let plane = (span <= STEEP * 1.5 * s.cell).then(|| {
                let [p, q, r, t] = four;
                let at =
                    p * (1.0 - u) * (1.0 - v) + q * u * (1.0 - v) + r * (1.0 - u) * v + t * u * v;
                let gx = ((q - p) * (1.0 - v) + (t - r) * v) / s.cell;
                let gy = ((r - p) * (1.0 - u) + (t - q) * u) / s.cell;
                (at, gx, gy)
            });
            let above = match plane {
                Some((at, gx, gy)) => (q.z - at) / (1.0 + gx * gx + gy * gy).sqrt(),
                None => q.z - h[me],
            };
            // the steps round it: the nearest place on the other side of the surface
            let mut near = if plane.is_some() {
                above.abs().min(far)
            } else {
                far
            };
            for n in j.saturating_sub(k)..(j + k + 1).min(s.ny) {
                let dy = (n as f64 - y).max(y - n as f64 - 1.0).max(0.0);
                for m in i.saturating_sub(k)..(i + k + 1).min(s.nx) {
                    let top = h[n * s.nx + m];
                    let dx = (m as f64 - x).max(x - m as f64 - 1.0).max(0.0);
                    let flat = dx.hypot(dy) * s.cell;
                    if flat >= near {
                        continue;
                    }
                    if let Some((at, gx, gy)) = plane {
                        let (ex, ey) = (m as f64 + 0.5 - x, n as f64 + 0.5 - y);
                        let on = at + (gx * ex + gy * ey) * s.cell;
                        if (top - on).abs() <= STEEP * s.cell * (1.0 + ex.hypot(ey)) {
                            continue;
                        }
                    }
                    let up = if above > 0.0 { q.z - top } else { top - q.z };
                    near = near.min(flat.hypot(up.max(0.0)));
                }
            }
            if above > 0.0 {
                near
            } else {
                -near
            }
        };
        let [nx, ny, _] = self.n;
        let (lo, cell) = (self.lo, self.cell);
        self.d
            .par_chunks_mut(nx * ny)
            .enumerate()
            .for_each(|(k, layer)| {
                for (c, d) in layer.iter_mut().enumerate() {
                    if f64::from(*d) >= far {
                        continue;
                    }
                    let p = lo + Vec3::new((c % nx) as f64, (c / nx) as f64, k as f64) * cell;
                    *d = d.max(off(to(p)) as f32);
                }
            });
    }

    pub fn volume(&self) -> f64 {
        let h = self.cell;
        let part = |d: &f32| (0.5 - f64::from(*d) / h).clamp(0.0, 1.0);
        self.d.par_iter().map(part).sum::<f64>() * h * h * h
    }

    /// The highest material over (`x`, `y`).
    pub fn top(&self, x: f64, y: f64) -> Option<f64> {
        let mut above = None::<(f64, f64)>;
        for k in (0..2 * self.n[2] - 1).rev() {
            let z = self.lo.z + 0.5 * k as f64 * self.cell;
            let d = self.at(Vec3::new(x, y, z));
            if d < 0.0 {
                return Some(match above {
                    Some((za, da)) => z + (za - z) * d / (d - da),
                    None => z,
                });
            }
            above = Some((z, d));
        }
        None
    }

    /// The height map `s` (seen down this grid's z) lowered wherever this grid's top is lower
    /// than it was in `before`.
    pub fn lower(&self, before: &Carve, s: &Stock) -> Stock {
        let mut out = s.clone();
        let (nx, center) = (s.nx, |k: usize| s.center(k % s.nx, k / s.nx));
        debug_assert!(nx > 0);
        out.z.par_iter_mut().enumerate().for_each(|(k, z)| {
            if *z <= s.bottom {
                return;
            }
            let [x, y] = center(k);
            let was = before.top(x, y);
            let now = self.top(x, y);
            match (was, now) {
                (Some(_), None) => *z = s.bottom,
                (Some(a), Some(b)) if b < a - 1e-6 => *z = z.min(b).max(s.bottom),
                _ => {}
            }
        });
        out
    }

    /// The surface as triangles with its normals.
    pub fn mesh(&self) -> TriMesh {
        let [nx, ny, nz] = self.n;
        let mut out = TriMesh::default();
        if nx < 2 || ny < 2 || nz < 2 {
            return out;
        }
        let at = |i: usize, j: usize, k: usize| f64::from(self.d[(k * ny + j) * nx + i]);
        const NONE: u32 = u32::MAX;
        // a vertex in every cell the surface runs through, in the middle of its crossings
        let cells = (nx - 1) * (ny - 1);
        let layers: Vec<Vec<(usize, Vec3)>> = (0..nz - 1)
            .into_par_iter()
            .map(|k| {
                let mut found = Vec::new();
                for c in 0..cells {
                    let (i, j) = (c % (nx - 1), c / (nx - 1));
                    let v = |q: usize| at(i + (q & 1), j + (q >> 1 & 1), k + (q >> 2));
                    let all: [f64; 8] = std::array::from_fn(v);
                    let inside = all.iter().filter(|d| **d < 0.0).count();
                    if inside == 0 || inside == 8 {
                        continue;
                    }
                    let (mut sum, mut n) = (Vec3::ZERO, 0.0);
                    for a in 0..8usize {
                        for bit in [1usize, 2, 4] {
                            let b = a | bit;
                            if a & bit != 0 || (all[a] < 0.0) == (all[b] < 0.0) {
                                continue;
                            }
                            let t = all[a] / (all[a] - all[b]);
                            let p = |q: usize| {
                                Vec3::new((q & 1) as f64, (q >> 1 & 1) as f64, (q >> 2) as f64)
                            };
                            sum += p(a) + (p(b) - p(a)) * t;
                            n += 1.0;
                        }
                    }
                    found.push((c, self.point(i, j, k) + sum * (self.cell / n)));
                }
                found
            })
            .collect();
        let mut below: Vec<u32> = vec![NONE; cells];
        for (k, layer) in layers.iter().enumerate() {
            let mut here = vec![NONE; cells];
            for (c, p) in layer {
                here[*c] = out.vertices.len() as u32;
                out.vertices.push(*p);
            }
            let cell = |i: usize, j: usize| j * (nx - 1) + i;
            // the four cells round every edge the surface crosses
            let mut quad = |q: [u32; 4], turn: bool| {
                if q.contains(&NONE) {
                    return;
                }
                let [a, b, c, d] = if turn { [q[3], q[2], q[1], q[0]] } else { q };
                out.triangles.extend([[a, b, c], [a, c, d]]);
            };
            for (c, _) in layer {
                let (i, j) = (c % (nx - 1), c / (nx - 1));
                let v = at(i, j, k) < 0.0;
                if i > 0 && j > 0 && v != (at(i, j, k + 1) < 0.0) {
                    let q = [(i - 1, j - 1), (i, j - 1), (i, j), (i - 1, j)];
                    quad(q.map(|(i, j)| here[cell(i, j)]), !v);
                }
                if k > 0 && j > 0 && v != (at(i + 1, j, k) < 0.0) {
                    let q = [
                        below[cell(i, j - 1)],
                        below[*c],
                        here[*c],
                        here[cell(i, j - 1)],
                    ];
                    quad(q, !v);
                }
                if k > 0 && i > 0 && v != (at(i, j + 1, k) < 0.0) {
                    let q = [
                        below[cell(i - 1, j)],
                        here[cell(i - 1, j)],
                        here[*c],
                        below[*c],
                    ];
                    quad(q, !v);
                }
            }
            below = here;
        }
        out.normals = out.vertices.par_iter().map(|p| self.out(*p)).collect();
        out
    }

    /// Takes away what the tool cuts as it stands at each of `poses` in turn. Returned are the
    /// poses where it met material it must not: `(which, how, where)`.
    pub fn cut(&mut self, body: &Body, poses: &[(Pose, bool)]) -> Vec<(usize, Met, Vec3)> {
        let [nx, ny, nz] = self.n;
        let (lo, cell, far) = (self.lo, self.cell, self.far());
        // half a cell deep in the material and in the tool counts as met
        let deep = 0.5 * cell;
        let mut drums: Vec<(Drum, Option<Met>)> = vec![(body.cuts, None)];
        drums.extend(body.shank.map(|d| (d, Some(Met::Shank))));
        drums.extend(body.holder.map(|d| (d, Some(Met::Holder))));
        let (tx, ty) = (nx.div_ceil(TILE), ny.div_ceil(TILE));
        let half = 0.5 * (TILE - 1) as f64 * cell;
        let tall = 0.5 * (HIGH - 1) as f64 * cell;
        let round = (2.0 * half * half + tall * tall).sqrt();
        let run = |(slab, d): (usize, &mut [f32])| {
            let mut met: Vec<(usize, Met, Vec3)> = Vec::new();
            let layers = d.len() / (nx * ny);
            // the deepest any point of each tile lies in the material
            let mut deepest = vec![f32::MAX; tx * ty];
            for (c, v) in d.iter().enumerate() {
                let (i, j) = (c % nx, (c / nx) % ny);
                let t = &mut deepest[(j / TILE) * tx + i / TILE];
                *t = t.min(*v);
            }
            let z0 = lo.z + (slab * HIGH) as f64 * cell;
            let z1 = z0 + (layers - 1) as f64 * cell;
            for (which, (pose, cuts)) in poses.iter().enumerate() {
                for (drum, sort) in &drums {
                    let reach = if sort.is_none() {
                        drum.radius + far
                    } else {
                        drum.radius
                    };
                    let ends = [drum.from, drum.to].map(|h| pose.at + pose.axis * h);
                    let (a, b) = (ends[0], ends[1]);
                    if a.z.min(b.z) - reach > z1 || a.z.max(b.z) + reach < z0 {
                        continue;
                    }
                    let tiles = |a: f64, b: f64, lo: f64, n: usize| {
                        let t = |v: f64| ((v - lo) / cell / TILE as f64).floor();
                        let (p, q) = (t(a.min(b) - reach), t(a.max(b) + reach));
                        (p.max(0.0) as usize, (q + 1.0).clamp(0.0, n as f64) as usize)
                    };
                    let (i0, i1) = tiles(a.x, b.x, lo.x, tx);
                    let (j0, j1) = tiles(a.y, b.y, lo.y, ty);
                    let off = |p: Vec3| {
                        let v = p - pose.at;
                        let h = v.dot(pose.axis);
                        let r = (v.dot(v) - h * h).max(0.0).sqrt();
                        drum.off(r, h).0
                    };
                    for tj in j0..j1 {
                        for ti in i0..i1 {
                            let t = tj * tx + ti;
                            let low = f64::from(deepest[t]);
                            let mid = Vec3::new(
                                lo.x + (ti * TILE) as f64 * cell + half,
                                lo.y + (tj * TILE) as f64 * cell + half,
                                z0 + tall,
                            );
                            // (how deep in the tool any point of the tile can be)
                            let most = round - off(mid);
                            let nothing = match sort {
                                None => most <= low,
                                Some(_) => most < deep || low > -deep,
                            };
                            if nothing {
                                continue;
                            }
                            let mut now = f32::MAX;
                            let mut hit = None::<Vec3>;
                            let axis = [pose.axis.x, pose.axis.y, pose.axis.z].map(|v| v as f32);
                            let (cell32, far32, deep32) = (cell as f32, far as f32, deep as f32);
                            let i0 = ti * TILE;
                            let wide = TILE.min(nx - i0);
                            let x = lo.x + i0 as f64 * cell;
                            for k in 0..layers {
                                let z = z0 + k as f64 * cell;
                                for j in tj * TILE..((tj + 1) * TILE).min(ny) {
                                    let y = lo.y + j as f64 * cell;
                                    let v = Vec3::new(x, y, z) - pose.at;
                                    let f = row(
                                        drum,
                                        axis,
                                        [v.x as f32, v.y as f32, v.z as f32],
                                        cell32,
                                    );
                                    let at = (k * ny + j) * nx + i0;
                                    let d = &mut d[at..at + wide];
                                    // (a move takes no more off at a time than it goes)
                                    if sort.is_some() || !cuts {
                                        for (i, (f, was)) in f.iter().zip(d.iter()).enumerate() {
                                            let into = match sort {
                                                Some(_) => *f > deep32 && *was < -deep32,
                                                None => {
                                                    *f > 0.0
                                                        && *was < -0.05 * cell32
                                                        && f - was > 0.3 * cell32
                                                }
                                            };
                                            if into && hit.is_none() {
                                                hit = Some(Vec3::new(x + i as f64 * cell, y, z));
                                            }
                                        }
                                    }
                                    if sort.is_none() {
                                        for (f, d) in f.iter().zip(d.iter_mut()) {
                                            *d = d.max(f.min(far32));
                                        }
                                    }
                                    now = d.iter().fold(now, |a, b| a.min(*b));
                                }
                            }
                            deepest[t] = now;
                            if let Some(p) = hit {
                                let how = sort.unwrap_or(Met::Rapid);
                                if met.last().is_none_or(|m| (m.0, m.1) != (which, how)) {
                                    met.push((which, how, p));
                                }
                            }
                        }
                    }
                }
            }
            met
        };
        let slabs = self.d.par_chunks_mut(nx * ny * HIGH).enumerate();
        let mut met: Vec<(usize, Met, Vec3)> = slabs.flat_map_iter(run).collect();
        debug_assert!(nz > 0);
        met.sort_by_key(|m| (m.0, m.1));
        met.dedup_by_key(|m| (m.0, m.1));
        met
    }
}

/// What of the tool met the material: moving at rapid, above its flutes, or its holder.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Met {
    Rapid,
    Shank,
    Holder,
}

/// Where the tool stands on its way through a program, no point of it farther from one place to
/// the next than `step`, and whether it cuts on the way there. Moves whose beginning is not
/// known are left out.
pub fn poses(prog: &Program, long: f64, step: f64) -> Vec<(Pose, bool)> {
    let up = Vec3::new(0.0, 0.0, 1.0);
    let mut out: Vec<(Pose, bool)> = Vec::new();
    let mut at = [f64::NAN; 3];
    let mut axis = up;
    let mut go = |at: &mut [f64; 3], axis: &mut Vec3, to: [f64; 3], turned: Vec3, cuts: bool| {
        let known = |p: &[f64; 3]| p.iter().all(|v| v.is_finite());
        let v = |p: [f64; 3]| Vec3::new(p[0], p[1], p[2]);
        if known(&to) {
            let b = Pose {
                at: v(to),
                axis: turned,
            };
            if known(at) {
                let a = Pose {
                    at: v(*at),
                    axis: *axis,
                };
                let n = ((a.apart(&b, long) / step).ceil() as usize).clamp(1, 1_000_000);
                out.extend((1..=n).map(|k| (a.between(&b, k as f64 / n as f64), cuts)));
            } else {
                out.push((b, cuts));
            }
        }
        (*at, *axis) = (to, turned);
    };
    for m in &prog.moves {
        let or = |x: Option<f64>, y: Option<f64>, z: Option<f64>, at: [f64; 3]| {
            [x.unwrap_or(at[0]), y.unwrap_or(at[1]), z.unwrap_or(at[2])]
        };
        match *m {
            Move::Lean {
                at: to,
                axis: a,
                feed,
            } => {
                let a = Vec3::new(a[0], a[1], a[2]);
                go(&mut at, &mut axis, to, a, feed.is_some());
            }
            Move::Rapid { x, y, z } => {
                let to = or(x, y, z, at);
                go(&mut at, &mut axis, to, up, false);
            }
            Move::Cut { x, y, z, .. } => {
                let to = or(x, y, z, at);
                go(&mut at, &mut axis, to, up, true);
            }
            Move::Arc { .. } => {
                for to in crate::arcfit::chords(at, m, 0.02 * step) {
                    go(&mut at, &mut axis, to, up, true);
                }
            }
            Move::Drill {
                x,
                y,
                bottom,
                retract,
                ..
            } => {
                let level = at[2];
                go(&mut at, &mut axis, [x, y, level], up, false);
                go(&mut at, &mut axis, [x, y, retract], up, false);
                go(&mut at, &mut axis, [x, y, bottom], up, true);
                let back = if level.is_nan() { retract } else { level };
                go(&mut at, &mut axis, [x, y, back], up, false);
            }
            _ => {}
        }
    }
    out
}

/// The part and what holds it, as a program is measured against them.
pub struct Bed {
    pub part: TriMesh,
    pub keep: Keep,
    pub held: Keep,
    tree: Tree,
    volume: f64,
}

impl Bed {
    pub fn new(part: &TriMesh, held: &TriMesh) -> Bed {
        Bed {
            keep: Keep::new(part),
            held: Keep::new(held),
            tree: Tree::new(part),
            volume: ((0..part.triangles.len()).map(|t| part.triangle_vertices(t)))
                .map(|[a, b, c]| a.dot(b.cross(c)) / 6.0)
                .sum::<f64>()
                .abs(),
            part: part.clone(),
        }
    }

    /// `prog` run with one tool on the material: what it cuts, leaves and runs into. Cuts into
    /// the part up to `tol` are not counted.
    pub fn run(&self, now: &mut Carve, prog: &Program, tool: &Tool, tol: f64) -> Report {
        let body = Body::new(tool);
        let before = now.volume();
        let way = poses(prog, body.long(), 0.7 * now.cell);
        let met = now.cut(&body, &way);
        let mut out = Report::default();
        let put = |p: Vec3| [p.x, p.y, p.z];
        for (_, how, p) in &met {
            let (n, at) = match how {
                Met::Rapid => (&mut out.rapid_hits, &mut out.rapid_at),
                Met::Shank => (&mut out.shank_hits, &mut out.shank_at),
                Met::Holder => (&mut out.holder_hits, &mut out.holder_at),
            };
            if *n == 0 {
                *at = put(*p);
            }
            *n += 1;
        }
        // the part and what holds it, by the tool's own shape
        let drums = [Some(body.cuts), body.shank, body.holder];
        let found: Vec<(usize, u8, f64, Vec3)> = (way.par_iter().enumerate())
            .flat_map_iter(|(k, (pose, _))| {
                let into = self.keep.nearest(&body.cuts, pose, -tol, false);
                let beside = |keep: &Keep, all: bool| {
                    let d = if all { &drums[..] } else { &drums[1..] };
                    (d.iter().flatten()).find_map(|d| keep.nearest(d, pose, -tol, true))
                };
                [
                    into.map(|(d, p)| (k, 0, -d, p)),
                    beside(&self.keep, false).map(|(d, p)| (k, 1, -d, p)),
                    beside(&self.held, true).map(|(d, p)| (k, 2, -d, p)),
                ]
                .into_iter()
                .flatten()
                .collect::<Vec<_>>()
            })
            .collect();
        for (_, sort, deep, p) in found {
            match sort {
                0 => {
                    out.gouges += 1;
                    if deep > out.deepest_gouge {
                        (out.deepest_gouge, out.gouge_at) = (deep, put(p));
                    }
                }
                1 => {
                    if out.holder_hits == 0 {
                        out.holder_at = put(p);
                    }
                    out.holder_hits += 1;
                }
                _ => {
                    if out.fixture_hits == 0 {
                        out.fixture_at = put(p);
                    }
                    out.fixture_hits += 1;
                }
            }
        }
        let left = self.left(now);
        out.removed = (before - now.volume()).max(0.0);
        (out.left, out.thickest, out.thickest_at) = (left.left, left.thickest, left.thickest_at);
        out
    }

    /// What stands over the part.
    pub fn left(&self, now: &Carve) -> Report {
        let (thickest, thickest_at) = self.thickest(now);
        Report {
            left: (now.volume() - self.volume).max(0.0),
            thickest,
            thickest_at,
            ..Report::default()
        }
    }

    /// How far from the part the material still reaches, and where.
    pub fn thickest(&self, now: &Carve) -> (f64, [f64; 3]) {
        let skin = now.mesh();
        let far = |p: &Vec3| {
            let near = self.tree.near(*p, 0.0, 1e4);
            near.iter().map(|n| n.0).fold(f64::MAX, f64::min)
        };
        let mut all: Vec<(f64, usize)> = (skin.vertices.par_iter().enumerate())
            .map(|(k, p)| (far(p), k))
            .collect();
        all.par_sort_unstable_by(|a, b| b.0.total_cmp(&a.0));
        // (what was cut out of the part is as far from it on the other side)
        let place = |k: usize| skin.vertices[k];
        let left = all
            .iter()
            .find(|(d, k)| *d < 1e4 && !self.tree.inside(place(*k)));
        left.map_or((0.0, [0.0; 3]), |(d, k)| {
            let p = place(*k);
            (*d, [p.x, p.y, p.z])
        })
    }
}

/// What was cut with the tool leaning: the material before and after it, in the axes of a side.
#[derive(Clone, Debug)]
pub struct Carved {
    pub side: Side,
    pub before: std::sync::Arc<Carve>,
    pub after: std::sync::Arc<Carve>,
}

impl Carved {
    /// How deep a place (in the side's axes) lies in what was cut away; under 0 where nothing
    /// was.
    pub fn air(&self, p: Vec3) -> f64 {
        let now = self.after.at(p);
        if now > self.before.at(p) + 1e-4 {
            now
        } else {
            -self.after.far()
        }
    }
}

/// The material in a setup as a grid to cut from any side: what stands seen from the setup's
/// side (`now`) and from below, what every earlier side cut, what was carved before.
pub fn material(
    side: &Side,
    now: &Stock,
    below: Option<&Stock>,
    cuts: &[(Side, Stock)],
    carved: &[Carved],
    (cell, most): (f64, usize),
) -> Option<Carve> {
    // the box of what stands, and air round it
    let (mut lo, mut hi) = ([f64::MAX; 2], [f64::MIN; 2]);
    let mut top = f64::MIN;
    for (k, z) in now.z.iter().enumerate() {
        if *z > now.bottom {
            let c = now.center(k % now.nx, k / now.nx);
            for a in 0..2 {
                lo[a] = lo[a].min(c[a]);
                hi[a] = hi[a].max(c[a]);
            }
            top = top.max(*z);
        }
    }
    if top == f64::MIN {
        return None;
    }
    let room = 2.5 * cell + now.cell;
    let a = Vec3::new(lo[0] - room, lo[1] - room, now.bottom - room);
    let b = Vec3::new(hi[0] + room, hi[1] + room, top + room);
    let mut out = Carve::full(a, b, cell, most);
    out.under(now, true, |p| p);
    if let Some(s) = below {
        out.under(s, true, |p| Vec3::new(-p.x, p.y, -p.z));
    }
    // (below the bottom there is none)
    let far = out.far();
    let [nx, ny, _] = out.n;
    let (z0, h) = (out.lo.z, out.cell);
    for (k, layer) in out.d.chunks_mut(nx * ny).enumerate() {
        let d = (now.bottom - (z0 + k as f64 * h)).clamp(-far, far) as f32;
        layer.iter_mut().for_each(|v| *v = v.max(d));
    }
    for (s, stock) in cuts {
        out.under(stock, false, |p| s.to(side.from(p)));
    }
    for c in carved {
        out.less(|p| c.air(c.side.to(side.from(p))));
    }
    Some(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cutter::unit;
    use crate::shapes::cuboid;
    use crate::stock::Shape;

    fn ball() -> Tool {
        Tool {
            shape: Shape::Ball,
            diameter: 6.0,
            flute: 20.0,
            reach: 30.0,
            holder: 24.0,
        }
    }

    fn block() -> Stock {
        Stock::block([-4.0, -4.0], [44.0, 34.0], 0.0, 10.0, 0.25)
    }

    /// A 40 × 30 × 10 block in a grid of cells half a millimetre wide.
    fn grid() -> (Stock, Carve) {
        let mut s = block();
        for k in 0..s.z.len() {
            let c = s.center(k % s.nx, k / s.nx);
            if c[0] < 0.0 || c[0] > 40.0 || c[1] < 0.0 || c[1] > 30.0 {
                s.z[k] = 0.0;
            }
        }
        let side = Side::new(
            Vec3::ZERO,
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 0.0, 1.0),
        );
        let g = material(&side.unwrap(), &s, None, &[], &[], (0.5, 8_000_000)).unwrap();
        (s, g)
    }

    fn solid_volume(m: &TriMesh) -> f64 {
        (0..m.triangles.len())
            .map(|t| m.triangle_vertices(t))
            .map(|[a, b, c]| a.dot(b.cross(c)) / 6.0)
            .sum()
    }

    #[test]
    fn a_height_map_becomes_the_same_material() {
        let (_, g) = grid();
        assert!((g.volume() - 12_000.0).abs() < 40.0, "{}", g.volume());
        let m = g.mesh();
        assert!(
            (solid_volume(&m) - 12_000.0).abs() < 120.0,
            "{}",
            solid_volume(&m)
        );
        for (p, d) in [
            (Vec3::new(20.0, 15.0, 10.6), 0.6),
            (Vec3::new(20.0, 15.0, 9.3), -0.7),
            (Vec3::new(41.0, 15.0, 5.0), 1.0),
            (Vec3::new(20.0, 0.8, 5.0), -0.8),
            (Vec3::new(20.0, 15.0, -0.7), 0.7),
        ] {
            assert!((g.at(p) - d).abs() < 0.03, "{p:?} {} {d}", g.at(p));
        }
        // a slope of 45° is no staircase
        let mut s = block();
        for k in 0..s.z.len() {
            let c = s.center(k % s.nx, k / s.nx);
            s.z[k] = (c[0] * 0.5 + 1.0).clamp(1.0, 21.0);
        }
        let mut g = Carve::full(
            Vec3::new(5.0, 5.0, 0.0),
            Vec3::new(35.0, 25.0, 20.0),
            0.4,
            1 << 23,
        );
        g.under(&s, true, |p| p);
        for k in 0..200 {
            let f = |a: f64| 0.5 + 0.5 * (k as f64 * a).sin();
            let (x, y, off) = (9.0 + 20.0 * f(1.3), 8.0 + 14.0 * f(2.2), 1.6 * f(0.7) - 0.8);
            let p = Vec3::new(x, y, x * 0.5 + 1.0 + off);
            let want = off / 1.25f64.sqrt();
            assert!((g.at(p) - want).abs() < 0.01, "{p:?} {} {want}", g.at(p));
        }
    }

    #[test]
    fn a_leaning_ball_leaves_the_groove_it_should() {
        let (s, mut g) = grid();
        let before = g.clone();
        let axis = unit(Vec3::new(0.0, 0.8, 1.0));
        // along X, its centre 1 over the top: 2 deep
        let tip = |x: f64| {
            let p = Vec3::new(x, 15.0, 11.0) - axis * 3.0;
            [p.x, p.y, p.z]
        };
        let a = [axis.x, axis.y, axis.z];
        let lean = |x: f64, feed: Option<f64>| Move::Lean {
            at: tip(x),
            axis: a,
            feed,
        };
        let prog = Program {
            moves: vec![lean(-6.0, None), lean(46.0, Some(500.0))],
            ..Program::default()
        };
        let part = {
            let mut m = cuboid(40.0, 30.0, 10.0);
            m.vertices.iter_mut().for_each(|v| v.z -= 2.5);
            m
        };
        let bed = Bed::new(&part, &TriMesh::default());
        let r = bed.run(&mut g, &prog, &ball(), 0.01);
        // a circle's segment 2 deep of radius 3, 40 long
        let (rad, h) = (3.0f64, 2.0f64);
        let area =
            rad * rad * ((rad - h) / rad).acos() - (rad - h) * (2.0 * rad * h - h * h).sqrt();
        assert!(
            (r.removed - area * 40.0).abs() < 0.03 * area * 40.0,
            "{} {}",
            r.removed,
            area * 40.0
        );
        assert_eq!((r.gouges, r.rapid_hits, r.shank_hits), (0, 0, 0), "{r:?}");
        // 2.5 is left beside it
        assert!((r.thickest - 2.5).abs() < 0.05, "{r:?}");
        for x in [5.0, 20.0, 33.3] {
            for y in [13.0, 15.0, 16.5] {
                let z = 11.0 - (9.0f64 - (y - 15.0) * (y - 15.0)).sqrt();
                let top = g.top(x, y).unwrap();
                assert!((top - z).abs() < 0.03, "{x} {y}: {top} {z}");
            }
        }
        let low = g.lower(&before, &s);
        let at = |x: f64, y: f64| low.height(x, y).unwrap();
        assert!((at(20.1, 15.1) - 8.0).abs() < 0.03 && at(20.0, 25.0) == 10.0);
    }

    #[test]
    fn what_the_tool_runs_into_is_told() {
        let part = {
            let mut m = cuboid(40.0, 30.0, 10.0);
            m.vertices.iter_mut().for_each(|v| v.z -= 1.0);
            m
        };
        let bed = Bed::new(&part, &TriMesh::default());
        let up = [0.0, 0.0, 1.0];
        let go = |at: [f64; 3], axis: [f64; 3], feed: Option<f64>| Move::Lean { at, axis, feed };
        let run = |moves: Vec<Move>| {
            let (_, mut g) = grid();
            let prog = Program {
                moves,
                ..Program::default()
            };
            bed.run(&mut g, &prog, &ball(), 0.01)
        };
        // half a millimetre into the part
        let r = run(vec![
            go([20.0, 15.0, 12.0], up, None),
            go([20.0, 15.0, 8.5], up, Some(1.0)),
        ]);
        assert!(
            (r.deepest_gouge - 0.5).abs() < 2e-3 && r.gouges > 0,
            "{r:?}"
        );
        // at rapid through the corner of the block
        let r = run(vec![
            go([-8.0, 5.0, 9.0], up, None),
            go([20.0, 5.0, 9.0], up, None),
        ]);
        assert!(r.rapid_hits > 5 && r.gouges == 0, "{r:?}");
        // lying down over the top: the holder is wider than the tool
        let flat = unit(Vec3::new(1.0, 0.0, 0.02));
        let lying = [flat.x, flat.y, flat.z];
        let r = run(vec![
            go([-8.0, 5.0, 14.0], lying, Some(1.0)),
            go([-7.0, 5.0, 14.0], lying, Some(1.0)),
        ]);
        assert!(r.holder_hits > 0 && r.gouges == 0, "{r:?}");
    }
}
