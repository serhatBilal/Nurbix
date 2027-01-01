//! 2.5-axis roughing with a flat end mill: at every depth the tool may go wherever no material
//! lies at or above that depth, kept a tool radius away. Paths are the contours of the exact
//! distance to that material (and to the edge of the stock) at the radius and then every
//! stepover beyond it: offset pocketing that clears around islands and inside pockets alike,
//! ending with a pass that follows the part. Written as G-code.

mod adaptive;
mod blank;
mod exact;
pub use adaptive::adaptive;
pub(crate) use blank::stretches;
pub use blank::{face, rough_blank, Blank};

use crate::post::{write, Move, Post, Program};
use crate::TriMesh;
use nurbix_nurbs::Vec3;
use rayon::prelude::*;
use std::collections::HashMap;

#[derive(Clone, Debug)]
pub struct CamParams {
    pub tool_diameter: f64,
    /// Fraction of the diameter between neighbouring passes (0..1].
    pub stepover: f64,
    pub stepdown: f64,
    /// Material left on the part.
    pub allowance: f64,
    /// Stock beyond the part's outline on every side.
    pub stock_margin: f64,
    /// Rapid moves this high above the top of the part.
    pub clearance: f64,
    pub feed: f64,
    pub plunge_feed: f64,
    pub spindle: f64,
    /// Entry into a new depth: 0 plunges straight down; a positive angle (degrees) ramps down
    /// along the path itself from the depth above (a helix on a round path), at the plunge
    /// feed, falling back to a plunge where the path is too short for it. Rest roughing always
    /// plunges.
    pub ramp_angle: f64,
    /// Roughing by adaptive clearing (the load held at the stepover all the way, see
    /// [`adaptive`]) instead of offset paths.
    pub adaptive: bool,
}

impl Default for CamParams {
    fn default() -> Self {
        CamParams {
            tool_diameter: 6.0,
            stepover: 0.4,
            stepdown: 2.0,
            allowance: 0.0,
            stock_margin: 2.0,
            clearance: 5.0,
            feed: 800.0,
            plunge_feed: 200.0,
            spindle: 12000.0,
            ramp_angle: 0.0,
            adaptive: false,
        }
    }
}

/// The tool centre paths of one depth, in machining order. `linked[i]` tells whether the
/// tool may stay down from the end of path `i - 1` to the start of path `i`; `open[i]` that
/// path `i` ends where it ends (adaptive clearing's), not back at its start (missing: closed).
#[derive(Clone, Debug, Default)]
pub struct Pass {
    pub z: f64,
    pub paths: Vec<Vec<[f64; 2]>>,
    pub linked: Vec<bool>,
    pub open: Vec<bool>,
    /// How far down the way to the start of path `i` is known to be free of material (missing:
    /// not known).
    pub free: Vec<f64>,
}

impl Pass {
    /// Whether path `i` is open.
    pub fn is_open(&self, i: usize) -> bool {
        self.open.get(i).copied().unwrap_or(false)
    }
}

#[derive(Clone, Debug, Default)]
pub struct Toolpath {
    pub passes: Vec<Pass>,
    /// Top of the part (rapids run `clearance` above it).
    pub top: f64,
    /// Cut length and the distance travelled in rapids.
    pub cut_length: f64,
    pub rapid_length: f64,
    /// For rest roughing, the diameter of the tool that roughed before.
    pub rest_after: Option<f64>,
    /// Wall and floor finishing (no allowance) instead of roughing.
    pub finishing: bool,
}

impl Toolpath {
    /// The tool, `diameter` wide, comes down at rapid to just over what stands in `now` at each
    /// path's start, and goes from path to path above all of it.
    pub fn mind(&mut self, now: &crate::stock::Stock, diameter: f64) {
        for pass in &mut self.passes {
            pass.free = (pass.paths.iter())
                .map(|p| now.highest(p[0][0], p[0][1], 0.5 * diameter) + now.blur)
                .collect();
        }
        self.top = now.z.iter().copied().fold(self.top, f64::max);
    }

    /// Only the ways that lead through `blank` (its tops): where nothing of it stands over the
    /// depth of a pass under the tool, there is nothing to cut. What is left begins and ends
    /// half a tool's width before and after that.
    pub fn only_through(&mut self, blank: &crate::stock::Stock, diameter: f64) {
        let r = (0.5 * diameter - 2.0 * blank.cell).max(0.25 * diameter);
        let step = blank.cell.max(0.05 * diameter);
        let more = (0.5 * diameter / step).ceil() as usize;
        for pass in &mut self.passes {
            let z = pass.z + 0.01;
            let (mut paths, mut linked, mut open) = (Vec::new(), Vec::new(), Vec::new());
            let mut whole = true;
            for (i, p) in pass.paths.iter().enumerate() {
                let closed = !pass.is_open(i);
                let mut way: Vec<[f64; 2]> = Vec::new();
                for (k, a) in p.iter().enumerate() {
                    way.push(*a);
                    let b = match p.get(k + 1) {
                        Some(b) => *b,
                        None if closed => p[0],
                        None => break,
                    };
                    let n = ((b[0] - a[0]).hypot(b[1] - a[1]) / step).ceil() as usize;
                    way.extend((1..n).map(|m| {
                        let t = m as f64 / n as f64;
                        [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t]
                    }));
                }
                let n = way.len();
                let cuts: Vec<bool> = way
                    .iter()
                    .map(|q| blank.highest(q[0], q[1], r) > z)
                    .collect();
                if cuts.iter().all(|c| *c) {
                    linked.push(whole && pass.linked.get(i).copied().unwrap_or(false));
                    open.push(!closed);
                    paths.push(p.clone());
                    whole = true;
                    continue;
                }
                whole = false;
                // (the same a little farther both ways)
                let near = |k: usize| {
                    (0..=2 * more).any(|m| {
                        let at = k as isize + m as isize - more as isize;
                        let at = match closed {
                            true => at.rem_euclid(n as isize),
                            false => at,
                        };
                        (0..n as isize).contains(&at) && cuts[at as usize]
                    })
                };
                let keep: Vec<bool> = (0..n).map(near).collect();
                if keep.iter().all(|k| *k) {
                    linked.push(false);
                    open.push(!closed);
                    paths.push(p.clone());
                    continue;
                }
                // (a closed one is begun where it is left out, so that no piece is cut in two)
                let first = match closed {
                    true => keep.iter().position(|k| !k).unwrap_or(0),
                    false => 0,
                };
                let mut piece: Vec<[f64; 2]> = Vec::new();
                for k in 0..=n {
                    let at = (first + k) % n;
                    if k < n && keep[at] {
                        piece.push(way[at]);
                        continue;
                    }
                    let done = std::mem::take(&mut piece);
                    if done.len() > 1 {
                        linked.push(false);
                        open.push(true);
                        paths.push(simplify(&done, 1e-6));
                    }
                }
            }
            (pass.paths, pass.linked, pass.open) = (paths, linked, open);
            pass.free.clear();
        }
        self.passes.retain(|p| !p.paths.is_empty());
    }
}

pub(crate) struct Grid {
    pub(crate) lo: [f64; 2],
    pub(crate) cell: f64,
    pub(crate) nx: usize,
    pub(crate) ny: usize,
}

impl Grid {
    pub(crate) fn center(&self, i: usize, j: usize) -> [f64; 2] {
        [
            self.lo[0] + (i as f64 + 0.5) * self.cell,
            self.lo[1] + (j as f64 + 0.5) * self.cell,
        ]
    }
}

/// Mark the cells inside the section of `mesh` at height `z` (even-odd scanlines over the
/// section segments, so the loops need not be linked).
fn fill_section(mesh: &TriMesh, z: f64, g: &Grid, mask: &mut [bool]) {
    let mut rows: Vec<Vec<f64>> = vec![Vec::new(); g.ny];
    for t in 0..mesh.triangles.len() {
        let v = mesh.triangle_vertices(t);
        let mut pts = Vec::with_capacity(2);
        for k in 0..3 {
            let (a, b) = (v[k], v[(k + 1) % 3]);
            if (a.z <= z) != (b.z <= z) {
                let s = (z - a.z) / (b.z - a.z);
                pts.push([a.x + (b.x - a.x) * s, a.y + (b.y - a.y) * s]);
            }
        }
        let [p, q] = pts[..] else { continue };
        if p[1] == q[1] {
            continue;
        }
        let (ylo, yhi) = (p[1].min(q[1]), p[1].max(q[1]));
        let j0 = (((ylo - g.lo[1]) / g.cell - 0.5).ceil().max(0.0)) as usize;
        let mut j = j0;
        while j < g.ny {
            let y = g.lo[1] + (j as f64 + 0.5) * g.cell;
            // half-open: a row through a vertex counts once
            if y >= yhi {
                break;
            }
            if y >= ylo {
                rows[j].push(p[0] + (q[0] - p[0]) * (y - p[1]) / (q[1] - p[1]));
            }
            j += 1;
        }
    }
    for (j, xs) in rows.iter_mut().enumerate() {
        xs.sort_by(f64::total_cmp);
        for pair in xs.chunks(2) {
            let [a, b] = pair[..] else { continue };
            let i0 = (((a - g.lo[0]) / g.cell - 0.5).ceil().max(0.0)) as usize;
            let i1 = (((b - g.lo[0]) / g.cell - 0.5).floor()).min(g.nx as f64 - 1.0);
            if i1 < 0.0 {
                continue;
            }
            for i in i0..=i1 as usize {
                mask[j * g.nx + i] = true;
            }
        }
    }
}

/// Squared Euclidean distance transform of one line (Felzenszwalb & Huttenlocher).
fn edt_1d(f: &[f64], out: &mut [f64], v: &mut [usize], zz: &mut [f64]) {
    let n = f.len();
    let mut k = 0;
    v[0] = 0;
    zz[0] = f64::NEG_INFINITY;
    zz[1] = f64::INFINITY;
    for q in 1..n {
        let mut s;
        loop {
            let p = v[k];
            s = ((f[q] + (q * q) as f64) - (f[p] + (p * p) as f64)) / (2.0 * (q as f64 - p as f64));
            // zz[0] is -inf, so k never drops below 0
            if s <= zz[k] {
                k -= 1;
            } else {
                break;
            }
        }
        k += 1;
        v[k] = q;
        zz[k] = s;
        zz[k + 1] = f64::INFINITY;
    }
    k = 0;
    for (q, o) in out.iter_mut().enumerate() {
        while zz[k + 1] < q as f64 {
            k += 1;
        }
        let d = q as f64 - v[k] as f64;
        *o = d * d + f[v[k]];
    }
}

/// Distance (in model units) from every cell to the nearest blocked cell.
pub(crate) fn distance(blocked: &[bool], g: &Grid) -> Vec<f64> {
    nurbix_nurbs::work::checkpoint();
    let big = 1e20;
    let (nx, ny) = (g.nx, g.ny);
    if nx * ny == 0 {
        return Vec::new();
    }
    // (a line's values, and what its envelope needs)
    let room = |n: usize| (vec![0.0; n], vec![0usize; n], vec![0.0; n + 1]);
    // along the rows, then along the columns (kept one after the other)
    let mut d = vec![0.0; nx * ny];
    d.par_chunks_mut(nx)
        .zip(blocked.par_chunks(nx))
        .for_each_init(
            || room(nx),
            |(f, v, zz), (row, blocked)| {
                for (f, &b) in f.iter_mut().zip(blocked) {
                    *f = if b { 0.0 } else { big };
                }
                edt_1d(f, row, v, zz);
            },
        );
    let mut turned = vec![0.0; nx * ny];
    turned.par_chunks_mut(ny).enumerate().for_each_init(
        || room(ny),
        |(f, v, zz), (i, column)| {
            for (j, f) in f.iter_mut().enumerate() {
                *f = d[j * nx + i];
            }
            edt_1d(f, column, v, zz);
        },
    );
    d.par_chunks_mut(nx).enumerate().for_each(|(j, row)| {
        for (i, d) in row.iter_mut().enumerate() {
            *d = turned[i * ny + j].sqrt() * g.cell;
        }
    });
    d
}

/// Closed contours of `field` at `level` (marching squares on cell centres; the field must be
/// below the level on the grid border so every contour closes).
pub(crate) fn contours(field: &[f64], g: &Grid, level: f64) -> Vec<Vec<[f64; 2]>> {
    let (nx, ny) = (g.nx, g.ny);
    let at = |i: usize, j: usize| field[j * nx + i];
    // an edge of the cell lattice: (i, j, 0) from (i, j) to (i + 1, j), (i, j, 1) to (i, j + 1)
    let point = |e: (usize, usize, u8)| {
        let (i, j, d) = e;
        let (i2, j2) = if d == 0 { (i + 1, j) } else { (i, j + 1) };
        let (a, b) = (at(i, j), at(i2, j2));
        let t = ((level - a) / (b - a)).clamp(0.0, 1.0);
        let (p, q) = (g.center(i, j), g.center(i2, j2));
        [p[0] + (q[0] - p[0]) * t, p[1] + (q[1] - p[1]) * t]
    };
    // segments directed with the inside (above the level) on the left
    let mut next: HashMap<(usize, usize, u8), (usize, usize, u8)> = HashMap::new();
    for j in 0..ny - 1 {
        for i in 0..nx - 1 {
            let c = [at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1)];
            let inside = c.map(|v| v >= level);
            let idx = inside
                .iter()
                .enumerate()
                .fold(0, |m, (k, &b)| m | ((b as usize) << k));
            if idx == 0 || idx == 15 {
                continue;
            }
            // the square's sides: bottom, right, top, left
            let side = [(i, j, 0u8), (i + 1, j, 1u8), (i, j + 1, 0u8), (i, j, 1u8)];
            let mut seg = |a: usize, b: usize| {
                next.insert(side[a], side[b]);
            };
            match idx {
                1 => seg(3, 0),
                2 => seg(0, 1),
                3 => seg(3, 1),
                4 => seg(1, 2),
                6 => seg(0, 2),
                7 => seg(3, 2),
                8 => seg(2, 3),
                9 => seg(2, 0),
                11 => seg(2, 1),
                12 => seg(1, 3),
                13 => seg(1, 0),
                14 => seg(0, 3),
                5 | 10 => {
                    let center = c.iter().sum::<f64>() / 4.0 >= level;
                    match (idx, center) {
                        (5, true) => {
                            seg(3, 2);
                            seg(1, 0);
                        }
                        (5, false) => {
                            seg(3, 0);
                            seg(1, 2);
                        }
                        (10, true) => {
                            seg(0, 3);
                            seg(2, 1);
                        }
                        _ => {
                            seg(0, 1);
                            seg(2, 3);
                        }
                    }
                }
                _ => {}
            }
        }
    }
    let mut out = Vec::new();
    let mut keys: Vec<_> = next.keys().copied().collect();
    keys.sort_unstable();
    let mut used = std::collections::HashSet::new();
    for start in keys {
        if used.contains(&start) {
            continue;
        }
        let mut poly = Vec::new();
        let mut e = start;
        loop {
            if !used.insert(e) {
                break;
            }
            poly.push(point(e));
            match next.get(&e) {
                Some(&n) => e = n,
                None => break,
            }
        }
        if poly.len() >= 3 {
            out.push(poly);
        }
    }
    out
}

/// Douglas-Peucker on a closed polyline.
pub(crate) fn simplify(poly: &[[f64; 2]], tol: f64) -> Vec<[f64; 2]> {
    fn rec(p: &[[f64; 2]], a: usize, b: usize, tol: f64, keep: &mut [bool]) {
        let (pa, pb) = (p[a], p[b]);
        let (dx, dy) = (pb[0] - pa[0], pb[1] - pa[1]);
        let l = dx.hypot(dy).max(1e-300);
        let mut best = (0.0, a);
        for (k, q) in p.iter().enumerate().take(b).skip(a + 1) {
            let d = ((q[0] - pa[0]) * dy - (q[1] - pa[1]) * dx).abs() / l;
            if d > best.0 {
                best = (d, k);
            }
        }
        if best.0 > tol {
            keep[best.1] = true;
            rec(p, a, best.1, tol, keep);
            rec(p, best.1, b, tol, keep);
        }
    }
    let n = poly.len();
    if n < 4 {
        return poly.to_vec();
    }
    // split at the point farthest from the first so both halves are open chains
    let far = (1..n)
        .max_by(|&x, &y| {
            let d = |k: usize| (poly[k][0] - poly[0][0]).hypot(poly[k][1] - poly[0][1]);
            d(x).total_cmp(&d(y))
        })
        .unwrap_or(n / 2);
    let mut ring = poly.to_vec();
    ring.push(poly[0]);
    let mut keep = vec![false; ring.len()];
    keep[0] = true;
    keep[far] = true;
    rec(&ring, 0, far, tol, &mut keep);
    rec(&ring, far, n, tol, &mut keep);
    (0..n).filter(|&k| keep[k]).map(|k| poly[k]).collect()
}

fn path_length(p: &[[f64; 2]]) -> f64 {
    let n = p.len();
    (0..n)
        .map(|k| {
            let (a, b) = (p[k], p[(k + 1) % n]);
            (a[0] - b[0]).hypot(a[1] - b[1])
        })
        .sum()
}

/// The stock over the grid both roughing and rest roughing work on: the part's bounds, the
/// stock's outline, and the grid (fine enough for a tool of radius `fine`, with room `wide`
/// around the stock).
struct Stock {
    lo: Vec3,
    hi: Vec3,
    s_lo: [f64; 2],
    s_hi: [f64; 2],
    /// Where cutting starts and where it ends.
    top: f64,
    low: f64,
    g: Grid,
}

impl Stock {
    fn new(mesh: &TriMesh, prm: &CamParams, fine: f64, wide: f64) -> Result<Stock, String> {
        let (lo, hi) = mesh.bounds().ok_or("nothing to machine")?;
        let s_lo = [lo.x - prm.stock_margin, lo.y - prm.stock_margin];
        let s_hi = [hi.x + prm.stock_margin, hi.y + prm.stock_margin];
        // (the last depth a hair over the bottom, whose own section would be empty)
        let low = lo.z + (hi - lo).length().max(1e-9) * 1e-6;
        Ok(Stock::on((lo, hi), (s_lo, s_hi), (hi.z, low), fine, wide))
    }

    /// The same of the material `blank`, whatever its outline, down to its bottom.
    fn of(
        mesh: &TriMesh,
        prm: &CamParams,
        fine: f64,
        wide: f64,
        blank: &Blank,
    ) -> Result<Stock, String> {
        let (lo, hi) = mesh.bounds().ok_or("nothing to machine")?;
        let s = blank.now;
        let far = [s.nx as f64 * s.cell, s.ny as f64 * s.cell];
        let s_lo = [lo.x.min(s.lo[0]), lo.y.min(s.lo[1])];
        let s_hi = [hi.x.max(s.lo[0] + far[0]), hi.y.max(s.lo[1] + far[1])];
        let least = (hi - lo).length().max(1e-9) * 1e-6;
        let low = blank.bottom.map_or(lo.z + least, |b| b.max(s.bottom));
        let top = s.z.iter().copied().fold(f64::MIN, f64::max);
        if top <= low + 0.01 * prm.stepdown {
            return Err("nothing is left to cut above the lowest depth".into());
        }
        Ok(Stock::on((lo, hi), (s_lo, s_hi), (top, low), fine, wide))
    }

    fn on(
        (lo, hi): (Vec3, Vec3),
        (s_lo, s_hi): ([f64; 2], [f64; 2]),
        (top, low): (f64, f64),
        fine: f64,
        wide: f64,
    ) -> Stock {
        let extent = (s_hi[0] - s_lo[0]).max(s_hi[1] - s_lo[1]) + 2.0 * wide;
        let cell = (extent / 1000.0).min(fine / 4.0).max(extent / 4000.0);
        let pad = wide + cell;
        let g = Grid {
            lo: [s_lo[0] - pad, s_lo[1] - pad],
            cell,
            nx: ((s_hi[0] - s_lo[0] + 2.0 * pad) / cell).ceil() as usize + 1,
            ny: ((s_hi[1] - s_lo[1] + 2.0 * pad) / cell).ceil() as usize + 1,
        };
        Stock {
            lo,
            hi,
            s_lo,
            s_hi,
            top,
            low,
            g,
        }
    }

    /// How far beyond the stock's outline the space the tool keeps off starts, for a tool of
    /// radius `r` keeping `keep` off the part: a radius, so the outermost pass runs on the
    /// outline; farther when the margin is too narrow for the tool between part and outline,
    /// so the pass round the part still has room (a quarter radius each side), out through the
    /// air beyond the stock.
    fn reach(prm: &CamParams, r: f64, keep: f64) -> f64 {
        r.max(2.0 * (keep + 0.25 * r) - prm.stock_margin)
    }

    /// The cells standing for the space beyond the stock, starting `b` out from its outline.
    fn border(&self, b: f64) -> Vec<bool> {
        let g = &self.g;
        let mut border = vec![false; g.nx * g.ny];
        for j in 0..g.ny {
            for i in 0..g.nx {
                let c = g.center(i, j);
                let out = c[0] < self.s_lo[0] - b
                    || c[0] > self.s_hi[0] + b
                    || c[1] < self.s_lo[1] - b
                    || c[1] > self.s_hi[1] + b;
                border[j * g.nx + i] = out || i == 0 || j == 0 || i + 1 == g.nx || j + 1 == g.ny;
            }
        }
        border
    }

    /// How far a point lies outside the stock's outline (0 inside).
    fn outside(&self, p: [f64; 2]) -> f64 {
        let dx = (self.s_lo[0] - p[0]).max(p[0] - self.s_hi[0]).max(0.0);
        let dy = (self.s_lo[1] - p[1]).max(p[1] - self.s_hi[1]).max(0.0);
        dx.hypot(dy)
    }

    /// Whether a cell lies within the stock's outline.
    fn inside(&self, k: usize) -> bool {
        let c = self.g.center(k % self.g.nx, k / self.g.nx);
        (self.s_lo[0]..=self.s_hi[0]).contains(&c[0])
            && (self.s_lo[1]..=self.s_hi[1]).contains(&c[1])
    }

    /// The depths a tool cuts at with this stepdown, from the top down to the bottom.
    fn depths(&self, stepdown: f64) -> Vec<f64> {
        let size = (self.hi - self.lo).length().max(1e-9);
        let mut levels = Vec::new();
        let mut z = self.top - stepdown;
        while z > self.low - size * 1e-6 + size * 1e-9 {
            levels.push(z);
            z -= stepdown;
        }
        levels.push(self.low);
        levels
    }

    /// The distance from every cell to the material in `mask` or to `border`.
    fn clearance(&self, mask: &[bool], border: &[bool]) -> Vec<f64> {
        let blocked: Vec<bool> = mask.iter().zip(border).map(|(a, b)| *a || *b).collect();
        distance(&blocked, &self.g)
    }

    /// The cell holding `p` (clamped to the grid).
    fn cell_of(&self, p: [f64; 2]) -> usize {
        let g = &self.g;
        let i = ((p[0] - g.lo[0]) / g.cell - 0.5)
            .round()
            .clamp(0.0, g.nx as f64 - 1.0) as usize;
        let j = ((p[1] - g.lo[1]) / g.cell - 0.5)
            .round()
            .clamp(0.0, g.ny as f64 - 1.0) as usize;
        j * g.nx + i
    }
}

/// The material at or above a depth, gathered going down (sections every quarter stepdown
/// between the depths, so slopes and steps between them count).
struct Material {
    mask: Vec<bool>,
    above: f64,
    stepdown: f64,
}

impl Material {
    fn new(st: &Stock, stepdown: f64) -> Material {
        Material {
            mask: vec![false; st.g.nx * st.g.ny],
            above: st.hi.z.max(st.top),
            stepdown,
        }
    }

    fn down_to(&mut self, mesh: &TriMesh, st: &Stock, z: f64) {
        if z >= self.above {
            return;
        }
        let n = (((self.above - z) / (self.stepdown / 4.0)).ceil() as usize).max(1);
        for k in 0..=n {
            let h = self.above + (z - self.above) * k as f64 / n as f64;
            if h < st.hi.z {
                fill_section(mesh, h.max(z), &st.g, &mut self.mask);
            }
        }
        self.above = z;
    }
}

/// Closed paths along the contours of `field` at `base` and every `step` above it (below the
/// field's top), innermost first.
fn offset_paths(field: &[f64], g: &Grid, base: f64, step: f64) -> Vec<Vec<[f64; 2]>> {
    let top = field.iter().copied().fold(f64::MIN, f64::max);
    let mut paths = Vec::new();
    let mut k = ((top - base) / step).floor().max(0.0) as usize;
    loop {
        let level = base + k as f64 * step;
        if level < top {
            nurbix_nurbs::work::checkpoint();
            for c in contours(field, g, level) {
                let p = simplify(&c, g.cell * 0.5);
                if p.len() >= 3 && path_length(&p) > g.cell * 4.0 {
                    paths.push(p);
                }
            }
        }
        if k == 0 {
            break;
        }
        k -= 1;
    }
    paths
}

/// Add the paths of one depth to the toolpath in order, each started at its point nearest to
/// where the tool is; the tool stays down between paths no farther apart than `reach` when
/// `clear` says the straight move keeps off the part.
fn add_pass(
    tp: &mut Toolpath,
    z: f64,
    paths: Vec<Vec<[f64; 2]>>,
    reach: f64,
    clear: impl Fn([f64; 2], [f64; 2]) -> bool,
) {
    let mut pass = Pass {
        z,
        ..Pass::default()
    };
    let mut at: Option<[f64; 2]> = None;
    for mut p in paths {
        if let Some(a) = at {
            let k = (0..p.len())
                .min_by(|&x, &y| {
                    let d = |q: [f64; 2]| (q[0] - a[0]).hypot(q[1] - a[1]);
                    d(p[x]).total_cmp(&d(p[y]))
                })
                .unwrap_or(0);
            p.rotate_left(k);
        }
        let linked =
            at.is_some_and(|a| (a[0] - p[0][0]).hypot(a[1] - p[0][1]) <= reach && clear(a, p[0]));
        if let Some(a) = at {
            let d = (a[0] - p[0][0]).hypot(a[1] - p[0][1]);
            if linked {
                tp.cut_length += d;
            } else {
                tp.rapid_length += d;
            }
        }
        tp.cut_length += path_length(&p);
        at = Some(p[0]);
        pass.linked.push(linked);
        pass.paths.push(p);
    }
    if !pass.paths.is_empty() {
        tp.passes.push(pass);
    }
}

/// Whether the straight move from `a` to `b` keeps `field` at least `keep` (to within a cell).
fn clear_move(st: &Stock, field: &[f64], keep: f64, a: [f64; 2], b: [f64; 2]) -> bool {
    let cell = st.g.cell;
    let n = ((a[0] - b[0]).hypot(a[1] - b[1]) / cell).ceil().max(1.0) as usize;
    (0..=n).all(|s| {
        let t = s as f64 / n as f64;
        let p = [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t];
        field[st.cell_of(p)] >= keep - cell
    })
}

fn check(prm: &CamParams) -> Result<f64, String> {
    let r = prm.tool_diameter * 0.5;
    if r <= 0.0 || prm.stepdown <= 0.0 || !(prm.stepover > 0.0 && prm.stepover <= 1.0) {
        return Err("tool diameter, stepdown and stepover (0..1] must be positive".into());
    }
    Ok(r)
}

/// Roughing paths for `mesh` (a closed part, z up, the tool coming from above): offset paths,
/// or adaptive clearing when `prm.adaptive` asks for it.
pub fn rough(mesh: &TriMesh, prm: &CamParams) -> Result<Toolpath, String> {
    if prm.adaptive {
        return adaptive(mesh, prm);
    }
    let r = check(prm)?;
    let keep = r + prm.allowance.max(0.0);
    let b = Stock::reach(prm, r, keep);
    let st = Stock::new(mesh, prm, r, b)?;
    let border = st.border(b);
    let mut material = Material::new(&st, prm.stepdown);
    let mut tp = Toolpath {
        top: st.hi.z,
        ..Toolpath::default()
    };
    let step = r * 2.0 * prm.stepover;
    for z in st.depths(prm.stepdown) {
        material.down_to(mesh, &st, z);
        let field = st.clearance(&material.mask, &border);
        // innermost passes first, the one along the part last; a pass the margin pushed out
        // where the tool no longer touches the stock is left out
        let mut paths = offset_paths(&field, &st.g, keep, step);
        paths.retain(|p| p.iter().any(|q| st.outside(*q) < r));
        add_pass(&mut tp, z, paths, 2.0 * step, |a, b| {
            clear_move(&st, &field, keep, a, b)
        });
    }
    if tp.passes.is_empty() {
        return Err("the tool fits nowhere around the part".into());
    }
    exact::true_up(&mut tp, mesh, (keep, prm.allowance.max(0.0)), st.g.cell);
    Ok(tp)
}

/// Mark the cells whose centres lie in the triangles `tris` (seen from above).
pub(crate) fn fill_triangles(tris: &[[Vec3; 3]], g: &Grid, mask: &mut [bool]) {
    for t in tris {
        let (x0, x1) = (
            t.iter().map(|v| v.x).fold(f64::MAX, f64::min),
            t.iter().map(|v| v.x).fold(f64::MIN, f64::max),
        );
        let (y0, y1) = (
            t.iter().map(|v| v.y).fold(f64::MAX, f64::min),
            t.iter().map(|v| v.y).fold(f64::MIN, f64::max),
        );
        let i0 = (((x0 - g.lo[0]) / g.cell - 0.5).ceil().max(0.0)) as usize;
        let i1 = (((x1 - g.lo[0]) / g.cell - 0.5).floor()).min(g.nx as f64 - 1.0);
        let j0 = (((y0 - g.lo[1]) / g.cell - 0.5).ceil().max(0.0)) as usize;
        let j1 = (((y1 - g.lo[1]) / g.cell - 0.5).floor()).min(g.ny as f64 - 1.0);
        if i1 < 0.0 || j1 < 0.0 {
            continue;
        }
        let side =
            |a: Vec3, b: Vec3, p: [f64; 2]| (b.x - a.x) * (p[1] - a.y) - (b.y - a.y) * (p[0] - a.x);
        for j in j0..=j1 as usize {
            for i in i0..=i1 as usize {
                let c = g.center(i, j);
                let s = [
                    side(t[0], t[1], c),
                    side(t[1], t[2], c),
                    side(t[2], t[0], c),
                ];
                if s.iter().all(|v| *v >= 0.0) || s.iter().all(|v| *v <= 0.0) {
                    mask[j * g.nx + i] = true;
                }
            }
        }
    }
}

/// 2.5D finishing with a flat end mill, no allowance: `walls` runs a pass a tool radius off
/// the part at every stepdown and at every floor's height (so the walls are finished down to
/// the floors); `floors` pockets every floor (an upward horizontal face below the part's top)
/// over where the tool can stand at its height and still touch it, from the inside out. With
/// both, the floor's outermost loop along the walls is the wall pass.
pub fn finish_walls_floors(
    mesh: &TriMesh,
    prm: &CamParams,
    walls: bool,
    floors: bool,
) -> Result<Toolpath, String> {
    walls_floors_to(mesh, prm, walls, floors, None)
}

/// [`finish_walls_floors`] no deeper than `bottom` (`None`: the part's bottom).
pub fn walls_floors_to(
    mesh: &TriMesh,
    prm: &CamParams,
    walls: bool,
    floors: bool,
    bottom: Option<f64>,
) -> Result<Toolpath, String> {
    let r = check(prm)?;
    if !walls && !floors {
        return Err("nothing to finish: neither walls nor floors".into());
    }
    let keep = r;
    let b = Stock::reach(prm, r, keep);
    let mut st = Stock::new(mesh, prm, r, b)?;
    if let Some(bottom) = bottom {
        if bottom >= st.top {
            return Err("nothing to finish above the lowest depth".into());
        }
        // (deeper than the part: its walls run through)
        st.low = bottom;
    }
    let st = st;
    let border = st.border(b);
    let size = (st.hi - st.lo).length().max(1e-9);
    let eps = size * 1e-6;
    // the floors: upward horizontal triangles below the top, by height
    let mut flat: Vec<(f64, Vec<[Vec3; 3]>)> = Vec::new();
    for t in 0..mesh.triangles.len() {
        let v = mesh.triangle_vertices(t);
        let n = (v[1] - v[0]).cross(v[2] - v[0]);
        let l = n.length();
        let depth = v[0].z;
        if l <= 0.0 || n.z / l < 1.0 - 1e-6 || depth > st.hi.z - 10.0 * eps {
            continue;
        }
        if depth < st.low - 10.0 * eps {
            continue;
        }
        match flat.iter_mut().find(|f| (f.0 - v[0].z).abs() < 10.0 * eps) {
            Some(f) => f.1.push(v),
            None => flat.push((v[0].z, vec![v])),
        }
    }
    // the levels, top down: every stepdown for the walls, every floor just above it
    let mut levels: Vec<(f64, Option<usize>)> = flat
        .iter()
        .enumerate()
        .map(|(i, f)| (f.0 + eps, Some(i)))
        .collect();
    if walls {
        for z in st.depths(prm.stepdown) {
            // a level just over a floor adds nothing the floor's own does not
            if !levels
                .iter()
                .any(|(l, f)| f.is_some() && z >= *l - eps && z - *l < 0.1 * prm.stepdown)
            {
                levels.push((z, None));
            }
        }
    }
    levels.sort_by(|a, b| b.0.total_cmp(&a.0));
    let mut material = Material::new(&st, prm.stepdown);
    let mut tp = Toolpath {
        top: st.hi.z,
        finishing: true,
        ..Toolpath::default()
    };
    let step = r * 2.0 * prm.stepover;
    for (z, floor) in levels {
        // the material is taken just over a floor (its section at the floor's own height would
        // be the solid under it); the tool runs at the floor's height
        material.down_to(mesh, &st, z);
        let z = match floor {
            Some(f) => flat[f].0,
            None => z,
        };
        let field = st.clearance(&material.mask, &border);
        let mut paths = Vec::new();
        if let (true, Some(f)) = (floors, floor) {
            // where the tool stands clear at this height and still reaches the floor
            let mut under = vec![false; field.len()];
            fill_triangles(&flat[f].1, &st.g, &mut under);
            // signed: outside the floor its distance, inside less the depth into it, so the
            // region grows inwards and the loops reach the middle
            let to_floor = distance(&under, &st.g);
            let off: Vec<bool> = under.iter().map(|u| !u).collect();
            let into = distance(&off, &st.g);
            let region: Vec<f64> = (0..field.len())
                .map(|k| (field[k] - keep).min(r - (to_floor[k] - into[k])))
                .collect();
            paths.extend(offset_paths(
                &region,
                &st.g,
                if walls { step } else { 0.0 },
                step,
            ));
        }
        if walls {
            // a tool radius off the material (the stock's border is no wall)
            let to_part = distance(&material.mask, &st.g);
            for c in contours(&to_part, &st.g, keep) {
                let p = simplify(&c, st.g.cell * 0.5);
                if p.len() >= 3 && path_length(&p) > st.g.cell * 4.0 {
                    paths.push(p);
                }
            }
        }
        add_pass(&mut tp, z, paths, 2.0 * step, |a, b| {
            clear_move(&st, &field, keep, a, b)
        });
    }
    if tp.passes.is_empty() {
        return Err("nothing to finish: no walls or floors the tool reaches".into());
    }
    exact::true_up(&mut tp, mesh, (keep, 0.0), st.g.cell);
    Ok(tp)
}

/// The larger tool that roughed before a rest pass.
#[derive(Clone, Debug)]
pub struct PreviousTool {
    pub tool_diameter: f64,
    pub stepdown: f64,
    pub allowance: f64,
}

/// Rest roughing: passes of a smaller tool (`prm`) through the material a previous, larger
/// roughing (`prev`) left: corners and slots its radius could not reach, and the steps its
/// stepdown left on slopes. At each depth, what the previous tool cleared is where its centre
/// could go grown by its radius, taken at its own deepest cut not below this depth; the rest is
/// what the smaller tool can clear beyond that. The smaller tool pockets only the centres that
/// reach the rest (offset loops, the outermost along the part where the rest touches it).
pub fn rest_rough(
    mesh: &TriMesh,
    prm: &CamParams,
    prev: &PreviousTool,
) -> Result<Toolpath, String> {
    let r = check(prm)?;
    let r1 = prev.tool_diameter * 0.5;
    if r1 < r || prev.stepdown <= 0.0 {
        return Err("the previous tool must be at least as large, with a positive stepdown".into());
    }
    let (keep, keep1) = (r + prm.allowance.max(0.0), r1 + prev.allowance.max(0.0));
    let (b, b1) = (Stock::reach(prm, r, keep), Stock::reach(prm, r1, keep1));
    let st = Stock::new(mesh, prm, r, b.max(b1))?;
    let (border, border1) = (st.border(b), st.border(b1));
    let cell = st.g.cell;
    let earlier = st.depths(prev.stepdown);
    let (mut material, mut material1) = (
        Material::new(&st, prm.stepdown),
        Material::new(&st, prev.stepdown),
    );
    // what the previous tool cleared, at its depth last worked out
    let mut cleared: Option<(f64, Vec<bool>)> = None;
    let mut tp = Toolpath {
        top: st.hi.z,
        rest_after: Some(prev.tool_diameter),
        ..Toolpath::default()
    };
    let step = r * 2.0 * prm.stepover;
    let reached =
        |field: &[f64], keep: f64| -> Vec<bool> { field.iter().map(|d| *d >= keep).collect() };
    for z in st.depths(prm.stepdown) {
        // the previous tool's deepest cut not below this depth (the last one is the bottom)
        let z1 = earlier
            .iter()
            .copied()
            .filter(|&e| e <= z + 1e-9)
            .fold(f64::NEG_INFINITY, f64::max);
        let z1 = if z1.is_finite() {
            z1
        } else {
            earlier[earlier.len() - 1]
        };
        if cleared.as_ref().is_none_or(|c| c.0 != z1) {
            material1.down_to(mesh, &st, z1);
            let field1 = st.clearance(&material1.mask, &border1);
            let reach1 = distance(&reached(&field1, keep1), &st.g);
            // a cell's worth more counts as cleared: the grid's own error, not rest material
            cleared = Some((z1, reach1.iter().map(|e| *e <= r1 + cell).collect()));
        }
        let Some((_, done)) = &cleared else { continue };
        material.down_to(mesh, &st, z);
        let field = st.clearance(&material.mask, &border);
        let can = reached(&field, keep);
        let reach = distance(&can, &st.g);
        let rest: Vec<bool> = (0..field.len())
            .map(|k| reach[k] <= r && !done[k] && !material.mask[k] && st.inside(k))
            .collect();
        if !rest.iter().any(|&b| b) {
            continue;
        }
        // centres that reach the rest, as a field positive inside their region
        let to_rest = distance(&rest, &st.g);
        let region: Vec<f64> = field
            .iter()
            .zip(&to_rest)
            .map(|(d, e)| (d - keep).min(r - e))
            .collect();
        let paths = offset_paths(&region, &st.g, 0.0, step);
        add_pass(&mut tp, z, paths, 2.0 * step, |a, b| {
            clear_move(&st, &field, keep, a, b)
        });
    }
    if tp.passes.is_empty() {
        return Err("no rest material: the previous tool reached everywhere this one does".into());
    }
    exact::true_up(&mut tp, mesh, (keep, prm.allowance.max(0.0)), st.g.cell);
    Ok(tp)
}

pub(crate) fn num(v: f64) -> String {
    let s = format!("{:.4}", v);
    let s = s.trim_end_matches('0').trim_end_matches('.');
    if s == "-0" {
        "0".into()
    } else {
        s.into()
    }
}

/// How far above the depth already cut a ramp starts.
pub const RAMP_GAP: f64 = 0.5;

/// A ramp down to the start of the closed path `p` at depth `z` from height `from`: points
/// of the path walked back from its start for the ramp's length (around it again when it is
/// shorter), with their heights, in the order the tool runs them, ending at `p[0]` at `z`.
/// Every point is on the path, where the tool may be at depth `z` and so at any height above.
/// `None` for a plunge: no ramp asked for, nothing to descend, or a path shorter than the tool
/// diameter or so short that the ramp would go round it more than twenty times.
pub fn ramp(p: &[[f64; 2]], from: f64, z: f64, prm: &CamParams) -> Option<Vec<([f64; 2], f64)>> {
    if prm.ramp_angle <= 0.0 || from <= z || p.len() < 2 {
        return None;
    }
    let len = (from - z) / prm.ramp_angle.clamp(0.1, 89.0).to_radians().tan();
    let n = p.len();
    let perimeter: f64 = (0..n)
        .map(|i| {
            let (a, b) = (p[i], p[(i + 1) % n]);
            (b[0] - a[0]).hypot(b[1] - a[1])
        })
        .sum();
    if perimeter < prm.tool_diameter || len > 20.0 * perimeter {
        return None;
    }
    // back along the path from its start
    let mut back = vec![(p[0], 0.0)];
    let (mut at, mut walked) = (0usize, 0.0);
    while walked < len {
        let prev = (at + n - 1) % n;
        let (a, b) = (p[at], p[prev]);
        let seg = (b[0] - a[0]).hypot(b[1] - a[1]);
        if walked + seg >= len {
            let t = if seg > 0.0 { (len - walked) / seg } else { 0.0 };
            back.push(([a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t], len));
            break;
        }
        walked += seg;
        back.push((b, walked));
        at = prev;
    }
    back.reverse();
    // straight descent with the length run
    Some(
        back.into_iter()
            .map(|(q, d)| (q, z + (from - z) * d / len))
            .collect(),
    )
}

/// The toolpath as machine moves for a post-processor ([`crate::post`]).
pub fn program(tp: &Toolpath, prm: &CamParams, title: &str) -> Program {
    let safe = tp.top + prm.clearance;
    let notes = vec![
        match (tp.finishing, tp.rest_after) {
            (true, _) => format!("Nurbix 2.5D finishing, walls and floors: {title}"),
            (false, Some(d)) => format!("Nurbix 2.5D rest roughing after D{}: {title}", num(d)),
            (false, None) => format!("Nurbix 2.5D roughing: {title}"),
        },
        format!(
            "tool: flat end mill D{} mm, stepover {}%, stepdown {} mm, allowance {} mm",
            num(prm.tool_diameter),
            num(prm.stepover * 100.0),
            num(prm.stepdown),
            num(if tp.finishing { 0.0 } else { prm.allowance })
        ),
    ];
    let up = Move::Rapid {
        x: None,
        y: None,
        z: Some(safe),
    };
    let cut = |q: [f64; 2], restate: bool| Move::Cut {
        x: Some(q[0]),
        y: Some(q[1]),
        z: None,
        feed: prm.feed,
        restate,
    };
    let mut moves = vec![up.clone()];
    for (k, pass) in tp.passes.iter().enumerate() {
        moves.push(Move::Note(format!("depth Z{}", num(pass.z))));
        // the material over this depth starts at the depth above (or the top)
        let above = if k == 0 { tp.top } else { tp.passes[k - 1].z };
        for (i, (p, &linked)) in pass.paths.iter().zip(&pass.linked).enumerate() {
            let start = p[0];
            let open = pass.is_open(i);
            if linked {
                moves.push(cut(start, true));
            } else if let Some(&free) = pass.free.get(i) {
                // down at rapid to just over what is there, then along the path or straight
                let over = free.max(pass.z) + RAMP_GAP;
                let ramp = (ramp(p, over, pass.z, prm))
                    .filter(|_| !open && free > pass.z && !tp.finishing);
                let at = ramp.as_ref().map_or(start, |r| r[0].0);
                moves.push(up.clone());
                moves.push(Move::Rapid {
                    x: Some(at[0]),
                    y: Some(at[1]),
                    z: None,
                });
                moves.push(Move::Rapid {
                    x: None,
                    y: None,
                    z: Some(over.min(safe)),
                });
                match ramp {
                    Some(ramp) => {
                        for (i, (q, z)) in ramp.iter().enumerate().skip(1) {
                            moves.push(Move::Cut {
                                x: Some(q[0]),
                                y: Some(q[1]),
                                z: Some(*z),
                                feed: prm.plunge_feed,
                                restate: i == 1,
                            });
                        }
                    }
                    None => moves.push(Move::Cut {
                        x: None,
                        y: None,
                        z: Some(pass.z),
                        feed: prm.plunge_feed,
                        restate: true,
                    }),
                }
            } else if let Some(ramp) = ramp(p, above + RAMP_GAP, pass.z, prm)
                // an open path starts in the air beyond the stock: straight down there
                .filter(|_| !open)
                // rest roughing and finishing plunge: what the larger tool (or the roughing's
                // allowance) left above a depth is not tracked, so the way down to a ramp's
                // start is not known to be clear
                .filter(|_| tp.rest_after.is_none() && !tp.finishing)
            {
                moves.push(up.clone());
                let (s, _) = ramp[0];
                moves.push(Move::Rapid {
                    x: Some(s[0]),
                    y: Some(s[1]),
                    z: None,
                });
                moves.push(Move::Rapid {
                    x: None,
                    y: None,
                    z: Some(above + RAMP_GAP),
                });
                for (i, (q, z)) in ramp.iter().enumerate().skip(1) {
                    moves.push(Move::Cut {
                        x: Some(q[0]),
                        y: Some(q[1]),
                        z: Some(*z),
                        feed: prm.plunge_feed,
                        restate: i == 1,
                    });
                }
            } else {
                moves.push(up.clone());
                moves.push(Move::Rapid {
                    x: Some(start[0]),
                    y: Some(start[1]),
                    z: None,
                });
                moves.push(Move::Cut {
                    x: None,
                    y: None,
                    z: Some(pass.z),
                    feed: prm.plunge_feed,
                    restate: true,
                });
            }
            let back = (!open).then_some(&start);
            for (k, q) in p.iter().skip(1).chain(back).enumerate() {
                moves.push(cut(*q, k == 0));
            }
        }
        moves.push(up.clone());
    }
    Program {
        notes,
        spindle: prm.spindle,
        moves,
    }
}

/// G-code (metric, absolute) for a toolpath, in Nurbix's plain dialect; [`program`] and
/// [`crate::post::write`] give the other controllers'.
pub fn gcode(tp: &Toolpath, prm: &CamParams, title: &str) -> String {
    write(&program(tp, prm, title), &Post::default())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::csg::{boolean, BoolOp};
    use crate::shapes::cuboid;
    use nurbix_nurbs::Vec3;

    fn moved(mut m: TriMesh, d: Vec3) -> TriMesh {
        for v in &mut m.vertices {
            *v += d;
        }
        m
    }

    /// Distance from a point to the box `[lo, hi]` in xy.
    fn to_box(p: [f64; 2], lo: [f64; 2], hi: [f64; 2]) -> f64 {
        let dx = (lo[0] - p[0]).max(p[0] - hi[0]).max(0.0);
        let dy = (lo[1] - p[1]).max(p[1] - hi[1]).max(0.0);
        dx.hypot(dy)
    }

    #[test]
    fn edt_matches_brute_force() {
        let g = Grid {
            lo: [0.0, 0.0],
            cell: 1.0,
            nx: 13,
            ny: 9,
        };
        let blocked: Vec<bool> = (0..g.nx * g.ny).map(|k| k % 17 == 3 || k == 50).collect();
        let d = distance(&blocked, &g);
        for j in 0..g.ny {
            for i in 0..g.nx {
                let mut best = f64::MAX;
                for (k, &b) in blocked.iter().enumerate() {
                    if b {
                        let (bi, bj) = (k % g.nx, k / g.nx);
                        best = best.min((i as f64 - bi as f64).hypot(j as f64 - bj as f64));
                    }
                }
                assert!(
                    (d[j * g.nx + i] - best).abs() < 1e-9,
                    "{i},{j}: {} vs {best}",
                    d[j * g.nx + i]
                );
            }
        }
    }

    #[test]
    fn roughing_a_box_with_a_pocket() {
        // a 40 × 30 × 10 block with a 16 × 12 pocket 6 deep in the middle of its top
        let block = cuboid(40.0, 30.0, 10.0);
        let cutter = moved(cuboid(16.0, 12.0, 8.0), Vec3::new(12.0, 9.0, 4.0));
        let part = boolean(&block, &cutter, BoolOp::Subtract);
        let prm = CamParams {
            tool_diameter: 4.0,
            stepover: 0.5,
            stepdown: 2.0,
            stock_margin: 3.0,
            ..CamParams::default()
        };
        let tp = rough(&part, &prm).unwrap();
        assert_eq!(tp.passes.len(), 5);
        let (outer_lo, outer_hi) = ([0.0, 0.0], [40.0, 30.0]);
        let (pk_lo, pk_hi) = ([12.0, 9.0], [28.0, 21.0]);
        let tol = 0.1;
        for pass in &tp.passes {
            let in_pocket_depth = pass.z > 4.0 - 1e-6;
            let mut pocket_paths = 0;
            for p in &pass.paths {
                for q in p {
                    let inside_block = to_box(*q, outer_lo, outer_hi) == 0.0;
                    if inside_block {
                        // only in the pocket, and only while above its floor, a radius off its walls
                        assert!(in_pocket_depth, "path inside the block at z {}", pass.z);
                        let wall = (q[0] - pk_lo[0])
                            .min(pk_hi[0] - q[0])
                            .min(q[1] - pk_lo[1])
                            .min(pk_hi[1] - q[1]);
                        assert!(
                            wall > 2.0 - tol,
                            "pocket wall gouged at {q:?}, z {}",
                            pass.z
                        );
                    } else {
                        assert!(
                            to_box(*q, outer_lo, outer_hi) > 2.0 - tol,
                            "outside wall gouged at {q:?}"
                        );
                    }
                }
                if p.iter().all(|q| to_box(*q, outer_lo, outer_hi) == 0.0) {
                    pocket_paths += 1;
                }
            }
            if in_pocket_depth {
                assert!(pocket_paths >= 2, "pocket not cleared at z {}", pass.z);
            }
            // the pass along the outside wall is there, a radius off it
            let hug = pass
                .paths
                .iter()
                .flatten()
                .filter(|q| (to_box(**q, outer_lo, outer_hi) - 2.0).abs() < tol)
                .count();
            assert!(
                hug > 10,
                "no finishing pass along the outside at z {}",
                pass.z
            );
        }
        let g = gcode(&tp, &prm, "pocket");
        assert!(g.starts_with("(Nurbix") && g.trim_end().ends_with("M30"));
        assert!(g.lines().filter(|l| l.starts_with("G1 Z")).count() >= tp.passes.len());
    }

    /// Where a flat tool of radius `r` can be at height `z` over `p` without cutting the part,
    /// to within `tol` sideways.
    fn clear_of(part: &TriMesh, r: f64, tol: f64) -> impl Fn([f64; 2], f64) -> bool + '_ {
        let dc = crate::finish::DropCutter::new(part, crate::finish::Cutter::Flat, r - tol);
        move |p, z| dc.height(p[0], p[1]) <= z + 1e-6
    }

    /// How near the paths at each depth come to `mesh`'s edges seen from above, and how far
    /// from `keep` the places following a wall are at most.
    fn off_walls(tp: &Toolpath, edges: &[[[f64; 2]; 2]], keep: f64) -> (f64, f64) {
        let far = |p: [f64; 2]| {
            edges.iter().fold(f64::MAX, |m, [a, b]| {
                let d = [b[0] - a[0], b[1] - a[1]];
                let l = d[0] * d[0] + d[1] * d[1];
                let f = (((p[0] - a[0]) * d[0] + (p[1] - a[1]) * d[1]) / l).clamp(0.0, 1.0);
                m.min((p[0] - a[0] - d[0] * f).hypot(p[1] - a[1] - d[1] * f))
            })
        };
        let (mut least, mut off) = (f64::MAX, 0.0f64);
        for pass in &tp.passes {
            for (n, p) in pass.paths.iter().enumerate() {
                let ways = p.len() - usize::from(pass.is_open(n));
                for (i, a) in p.iter().enumerate().take(ways) {
                    let b = p[(i + 1) % p.len()];
                    for k in 0..200 {
                        let f = k as f64 / 200.0;
                        let d = far([a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f]);
                        least = least.min(d);
                        if d < keep + 0.3 {
                            off = off.max((d - keep).abs());
                        }
                    }
                }
            }
        }
        (least, off)
    }

    #[test]
    fn walls_are_followed_exactly() {
        // an L turned askew on a plate far larger: sharp corners out and one in
        let (s, c) = 0.3f64.sin_cos();
        let turn = |p: [f64; 2]| [p[0] * c - p[1] * s + 120.0, p[0] * s + p[1] * c + 60.0];
        let l = [
            [0.0, 0.0],
            [40.0, 0.0],
            [40.0, 15.0],
            [18.0, 15.0],
            [18.0, 35.0],
            [0.0, 35.0],
        ];
        let l = l.map(turn);
        let mut mesh = cuboid(240.0, 160.0, 5.0);
        mesh.vertices.iter_mut().for_each(|v| v.z -= 5.0);
        let mut wall = TriMesh::default();
        for z in [0.0, 12.0] {
            wall.vertices
                .extend(l.iter().map(|p| Vec3::new(p[0], p[1], z)));
        }
        for k in 0..6u32 {
            let n = (k + 1) % 6;
            wall.triangles.extend([[k, n, n + 6], [k, n + 6, k + 6]]);
        }
        for t in [[0u32, 1, 2], [0, 2, 3], [0, 3, 4], [0, 4, 5]] {
            wall.triangles.push(t.map(|k| k + 6));
        }
        mesh.append(&wall);
        let edges: Vec<[[f64; 2]; 2]> = (0..6).map(|k| [l[k], l[(k + 1) % 6]]).collect();
        let prm = CamParams {
            tool_diameter: 8.0,
            stepdown: 4.0,
            ..CamParams::default()
        };
        let tp = finish_walls_floors(&mesh, &prm, true, false).unwrap();
        let mut own = tp.clone();
        own.passes.retain(|p| p.z > -0.01);
        let (least, off) = off_walls(&own, &edges, 4.0);
        assert!(least > 3.995 && off < 0.005, "{least} {off}");
        // roughing leaves the same all along the walls
        for adaptive in [false, true] {
            let prm = CamParams {
                allowance: 0.5,
                adaptive,
                ..prm.clone()
            };
            let mut tp = rough(&mesh, &prm).unwrap();
            tp.passes.retain(|p| p.z > -0.01);
            let (least, _) = off_walls(&tp, &edges, 4.5);
            assert!((least - 4.5).abs() < 0.005, "{adaptive} {least}");
        }
    }

    #[test]
    fn finishing_runs_the_walls_down_to_the_floors_and_clears_the_floors() {
        // the 40 × 30 × 10 block with a 16 × 12 pocket 6 deep
        let block = cuboid(40.0, 30.0, 10.0);
        let cutter = moved(cuboid(16.0, 12.0, 8.0), Vec3::new(12.0, 9.0, 4.0));
        let part = boolean(&block, &cutter, BoolOp::Subtract);
        let prm = CamParams {
            tool_diameter: 4.0,
            stepover: 0.4,
            stepdown: 2.5,
            stock_margin: 3.0,
            ..CamParams::default()
        };
        let tp = finish_walls_floors(&part, &prm, true, true).unwrap();
        assert!(tp.finishing);
        let ok = clear_of(&part, 2.0, 0.1);
        for pass in &tp.passes {
            for q in pass.paths.iter().flatten() {
                assert!(ok(*q, pass.z), "into the part at {q:?}, z {}", pass.z);
            }
        }
        // a level at the pocket's floor, and at the bottom for the outside walls
        let zs: Vec<f64> = tp.passes.iter().map(|p| p.z).collect();
        assert!(zs.iter().any(|z| (z - 4.0).abs() < 1e-3), "{zs:?}");
        assert!(zs.iter().any(|z| z.abs() < 1e-3), "{zs:?}");
        assert!(
            !zs.iter().any(|z| *z > 10.0 - 1e-3),
            "the top is not cut: {zs:?}"
        );
        // every wall is run a radius off at every level: points 2 off the pocket's walls
        // and the block's outside
        // distance from (x, y) to the closed paths
        let dist = |paths: &[&Vec<[f64; 2]>], x: f64, y: f64| {
            paths
                .iter()
                .flat_map(|p| (0..p.len()).map(move |i| (p[i], p[(i + 1) % p.len()])))
                .map(|(a, b)| {
                    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
                    let t = (((x - a[0]) * dx + (y - a[1]) * dy) / (dx * dx + dy * dy).max(1e-300))
                        .clamp(0.0, 1.0);
                    (a[0] + dx * t - x).hypot(a[1] + dy * t - y)
                })
                .fold(f64::MAX, f64::min)
        };
        for pass in &tp.passes {
            let paths: Vec<&Vec<[f64; 2]>> = pass.paths.iter().collect();
            let near = |x: f64, y: f64| dist(&paths, x, y) < 0.1;
            assert!(
                near(-2.0, 15.0) && near(42.0, 15.0) && near(20.0, -2.0),
                "z {}",
                pass.z
            );
            if pass.z > 4.0 - 1e-3 {
                assert!(
                    near(14.0, 15.0) && near(26.0, 15.0),
                    "pocket walls at z {}",
                    pass.z
                );
            }
        }
        // the whole pocket floor is under the tool at the floor's level
        let floor: Vec<&Vec<[f64; 2]>> = tp
            .passes
            .iter()
            .filter(|p| (p.z - 4.0).abs() < 1e-3)
            .flat_map(|p| &p.paths)
            .collect();
        let to_paths = |x: f64, y: f64| dist(&floor, x, y);
        // (all of it a round tool reaches: the centres keep 2 off the walls, so the corners'
        // last bits stay)
        let mut checked = 0;
        for i in 0..=32 {
            for j in 0..=24 {
                let (x, y) = (12.0 + 16.0 * i as f64 / 32.0, 9.0 + 12.0 * j as f64 / 24.0);
                if to_box([x, y], [14.0, 11.0], [26.0, 19.0]) > 2.0 - 1e-9 {
                    continue;
                }
                checked += 1;
                assert!(to_paths(x, y) <= 2.0 + 0.05, "floor left at {x}, {y}");
            }
        }
        assert!(checked > 700, "{checked}");
        // the program says what it is and keeps to plunges
        let g = gcode(&tp, &prm, "pocket");
        assert!(g.starts_with("(Nurbix 2.5D finishing"));
    }

    #[test]
    fn floors_alone_are_pocketed_only_at_their_heights() {
        // a block with a step: 40 × 30 × 10, its x > 25 half cut down to z = 6
        let block = cuboid(40.0, 30.0, 10.0);
        let cutter = moved(cuboid(20.0, 40.0, 10.0), Vec3::new(25.0, -5.0, 6.0));
        let part = boolean(&block, &cutter, BoolOp::Subtract);
        let prm = CamParams {
            tool_diameter: 6.0,
            stepover: 0.5,
            stepdown: 2.0,
            stock_margin: 2.0,
            ..CamParams::default()
        };
        let tp = finish_walls_floors(&part, &prm, false, true).unwrap();
        assert_eq!(
            tp.passes.len(),
            1,
            "{:?}",
            tp.passes.iter().map(|p| p.z).collect::<Vec<_>>()
        );
        let pass = &tp.passes[0];
        assert!((pass.z - 6.0).abs() < 1e-3);
        let ok = clear_of(&part, 3.0, 0.1);
        for q in pass.paths.iter().flatten() {
            assert!(ok(*q, pass.z), "into the step's wall at {q:?}");
            // over the step only (a radius around it at most)
            assert!(q[0] > 25.0 - 3.0 - 0.1, "{q:?}");
        }
        assert!(finish_walls_floors(&part, &prm, false, false).is_err());
    }

    #[test]
    fn ramps_run_down_the_paths_without_touching_the_part() {
        use crate::finish::{Cutter, DropCutter};
        // the pocketed block of the test above, roughed with ramps of 3 degrees
        let block = cuboid(40.0, 30.0, 10.0);
        let cutter = moved(cuboid(16.0, 12.0, 8.0), Vec3::new(12.0, 9.0, 4.0));
        let part = boolean(&block, &cutter, BoolOp::Subtract);
        let prm = CamParams {
            tool_diameter: 4.0,
            stepover: 0.5,
            stepdown: 2.0,
            stock_margin: 3.0,
            ramp_angle: 3.0,
            ..CamParams::default()
        };
        let tp = rough(&part, &prm).unwrap();
        let prog = program(&tp, &prm, "ramps");
        // the paths keep a radius off the part within the grid's 0.1 mm (as the test above
        // allows), so a tool 0.1 mm narrower must clear it at every ramp point
        let dc = DropCutter::new(&part, Cutter::Flat, 0.5 * prm.tool_diameter - 0.1);
        let slope = prm.ramp_angle.to_radians().tan();
        let (mut ramps, mut last, mut deepest) = (0, None::<[f64; 3]>, f64::MAX);
        for m in &prog.moves {
            match *m {
                Move::Rapid { x, y, z } => {
                    let l = last.unwrap_or([0.0; 3]);
                    last = Some([x.unwrap_or(l[0]), y.unwrap_or(l[1]), z.unwrap_or(l[2])]);
                }
                Move::Cut {
                    x: Some(x),
                    y: Some(y),
                    z: Some(z),
                    feed,
                    ..
                } => {
                    // a ramp step: at the plunge feed, no steeper than the angle, never
                    // where the tool would cut into the part
                    let l = last.unwrap();
                    assert_eq!(feed, prm.plunge_feed);
                    let run = (x - l[0]).hypot(y - l[1]);
                    assert!(l[2] - z <= run * slope + 1e-9, "too steep at {x}, {y}");
                    assert!(
                        dc.height(x, y) <= z + 1e-9,
                        "into the part at {x}, {y}, {z}"
                    );
                    ramps += 1;
                    deepest = deepest.min(z);
                    last = Some([x, y, z]);
                }
                Move::Cut { x, y, z, .. } => {
                    let l = last.unwrap_or([0.0; 3]);
                    last = Some([x.unwrap_or(l[0]), y.unwrap_or(l[1]), z.unwrap_or(l[2])]);
                }
                _ => {}
            }
        }
        assert!(ramps >= 2 * tp.passes.len(), "{ramps} ramp steps");
        assert!((deepest - tp.passes.last().unwrap().z).abs() < 1e-9);
        // nothing plunges straight: every move along Z alone goes up, or down at rapid to
        // just above the depth already cut
        let g = write(&prog, &Post::default());
        assert_eq!(
            g.lines().filter(|l| l.starts_with("G1 Z")).count(),
            0,
            "{g}"
        );
    }

    #[test]
    fn a_ramp_gives_way_to_a_plunge_where_it_has_no_room() {
        let square = |s: f64| vec![[0.0, 0.0], [s, 0.0], [s, s], [0.0, s]];
        let prm = CamParams {
            tool_diameter: 6.0,
            ramp_angle: 5.0,
            ..CamParams::default()
        };
        // a 20 mm square, 2 mm down: 22.9 mm of ramp, round the corner before the start
        let r = ramp(&square(20.0), 2.0, 0.0, &prm).unwrap();
        let (s, top) = r[0];
        let (end, bottom) = *r.last().unwrap();
        assert_eq!((end, bottom), ([0.0, 0.0], 0.0));
        assert!((top - 2.0).abs() < 1e-12);
        let len = 2.0 / 5f64.to_radians().tan();
        assert!(
            (s[0] - (len - 20.0)).abs() < 1e-9 && (s[1] - 20.0).abs() < 1e-9,
            "{s:?}"
        );
        // heights fall with the length run
        for w in r.windows(2) {
            assert!(w[1].1 < w[0].1);
        }
        // a path shorter than the tool's diameter, no angle, nothing to go down: plunges
        assert!(ramp(&square(1.0), 2.0, 0.0, &prm).is_none());
        let flat = CamParams {
            ramp_angle: 0.0,
            ..prm.clone()
        };
        assert!(ramp(&square(20.0), 2.0, 0.0, &flat).is_none());
        assert!(ramp(&square(20.0), 0.0, 0.0, &prm).is_none());
        // so steep a way down that the ramp would wind round more than twenty times
        assert!(ramp(&square(2.0), 200.0, 0.0, &prm).is_none());
    }

    #[test]
    fn roughing_runs_round_the_part_where_the_margin_is_narrower_than_the_tool() {
        // the default 6 mm tool with a 2 mm margin: no room on the outline, so the pass round
        // the part runs a radius out, beyond the stock, at every depth down to the bottom
        let block = cuboid(40.0, 30.0, 10.0);
        let prm = CamParams {
            stepdown: 2.5,
            ..CamParams::default()
        };
        let tp = rough(&block, &prm).unwrap();
        assert_eq!(tp.passes.len(), 4);
        for pass in &tp.passes {
            let off: Vec<f64> = pass
                .paths
                .iter()
                .flatten()
                .map(|q| to_box(*q, [0.0, 0.0], [40.0, 30.0]))
                .collect();
            assert!(
                off.iter().all(|d| *d > 3.0 - 0.1),
                "block gouged at z {}",
                pass.z
            );
            // one pass a radius off every side, not pieces of one
            let hug: Vec<[f64; 2]> = pass
                .paths
                .iter()
                .flatten()
                .copied()
                .filter(|q| (to_box(*q, [0.0, 0.0], [40.0, 30.0]) - 3.0).abs() < 0.1)
                .collect();
            // how far along a side the pass runs straight (from its first to its last point there)
            let span = |on: &dyn Fn(&[f64; 2]) -> bool, along: usize| {
                let v: Vec<f64> = hug.iter().filter(|q| on(q)).map(|q| q[along]).collect();
                v.iter().copied().fold(f64::MIN, f64::max)
                    - v.iter().copied().fold(f64::MAX, f64::min)
            };
            for (name, run) in [
                ("left", span(&|q| (q[0] + 3.0).abs() < 0.1, 1)),
                ("right", span(&|q| (q[0] - 43.0).abs() < 0.1, 1)),
                ("front", span(&|q| (q[1] + 3.0).abs() < 0.1, 0)),
                ("back", span(&|q| (q[1] - 33.0).abs() < 0.1, 0)),
            ] {
                assert!(run > 29.0, "{name} side only {run} at z {}", pass.z);
            }
            let round = pass.paths.iter().filter(|p| {
                p.iter()
                    .any(|q| (to_box(*q, [0.0, 0.0], [40.0, 30.0]) - 3.0).abs() < 0.1)
            });
            assert_eq!(
                round.count(),
                1,
                "the pass round the block in pieces at z {}",
                pass.z
            );
        }
    }

    #[test]
    fn rest_roughing_reaches_only_into_the_corners_the_larger_tool_left() {
        // the pocketed block above, roughed with an 8 mm tool, then a 3 mm one after it
        let block = cuboid(40.0, 30.0, 10.0);
        let cutter = moved(cuboid(16.0, 12.0, 8.0), Vec3::new(12.0, 9.0, 4.0));
        let part = boolean(&block, &cutter, BoolOp::Subtract);
        let prm = CamParams {
            tool_diameter: 3.0,
            stepover: 0.5,
            stepdown: 2.0,
            stock_margin: 3.0,
            ..CamParams::default()
        };
        let prev = PreviousTool {
            tool_diameter: 8.0,
            stepdown: 2.0,
            allowance: 0.0,
        };
        let tp = rest_rough(&part, &prm, &prev).unwrap();
        let corners = [[12.0, 9.0], [28.0, 9.0], [28.0, 21.0], [12.0, 21.0]];
        let (pk_lo, pk_hi) = ([12.0, 9.0], [28.0, 21.0]);
        let tol = 0.1;
        let mut nearest = [f64::MAX; 4];
        for pass in &tp.passes {
            assert!(
                pass.z > 4.0 - 1e-6,
                "rest below the pocket floor, z {}",
                pass.z
            );
            for q in pass.paths.iter().flatten() {
                let wall = (q[0] - pk_lo[0])
                    .min(pk_hi[0] - q[0])
                    .min(q[1] - pk_lo[1])
                    .min(pk_hi[1] - q[1]);
                assert!(
                    wall > 1.5 - tol,
                    "pocket wall gouged at {q:?}, z {}",
                    pass.z
                );
                // the rest lies in a corner's square the larger tool could not round; the
                // smaller tool's centre keeps within its radius of that
                let (k, far) = corners
                    .iter()
                    .map(|c| (q[0] - c[0]).abs().max((q[1] - c[1]).abs()))
                    .enumerate()
                    .min_by(|a, b| a.1.total_cmp(&b.1))
                    .unwrap();
                assert!(
                    far < 4.0 + 1.5 + tol,
                    "a pass away from the corners at {q:?}"
                );
                let d = (q[0] - corners[k][0]).hypot(q[1] - corners[k][1]);
                nearest[k] = nearest[k].min(d);
            }
        }
        // every corner is cut as deep as the smaller tool goes: its centre a radius off both walls
        for d in nearest {
            assert!(d < 1.5 * 2f64.sqrt() + 0.2, "a corner not reached: {d}");
        }
        assert!(gcode(&tp, &prm, "rest").starts_with("(Nurbix 2.5D rest roughing after D8: rest)"));
    }

    #[test]
    fn rest_roughing_takes_the_step_a_coarser_stepdown_left() {
        // a 40 × 30 base 5.5 high under a 20 × 15 block up to 10: roughed 3 mm at a time (at 7
        // and 4) the base keeps a layer from 5.5 up to 7; the same tool 1 mm at a time takes it
        let base = cuboid(40.0, 30.0, 5.5);
        let top = moved(cuboid(20.0, 15.0, 4.5), Vec3::new(10.0, 7.5, 5.5));
        let part = boolean(&base, &top, BoolOp::Union);
        let prm = CamParams {
            tool_diameter: 6.0,
            stepover: 0.5,
            stepdown: 1.0,
            stock_margin: 3.0,
            ..CamParams::default()
        };
        let prev = PreviousTool {
            tool_diameter: 6.0,
            stepdown: 3.0,
            allowance: 0.0,
        };
        let tp = rest_rough(&part, &prm, &prev).unwrap();
        let depths: Vec<f64> = tp.passes.iter().map(|p| p.z).collect();
        assert_eq!(depths, [6.0], "the step's layer only");
        let tol = 0.1;
        for q in tp.passes[0].paths.iter().flatten() {
            // over the base, a radius off the block standing on it
            assert!(
                to_box(*q, [10.0, 7.5], [30.0, 22.5]) > 3.0 - tol,
                "block gouged at {q:?}"
            );
            assert!(
                to_box(*q, [0.0, 0.0], [40.0, 30.0]) < 3.0 + tol,
                "{q:?} off the base"
            );
        }
    }
}
