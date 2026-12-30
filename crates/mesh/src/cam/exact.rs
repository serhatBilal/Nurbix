//! Paths along the part put exactly their distance off it. They are found on a grid, a cell of
//! it off here and there and cut short round corners; here every place of theirs near the part
//! is measured against the part's own edges as they are seen from above.

use super::Toolpath;
use crate::TriMesh;
use nurbix_nurbs::Vec3;
use rayon::prelude::*;
use std::collections::HashMap;

/// A path is this near to where it should be (mm).
const NEAR: f64 = 0.002;

/// What stands over a depth, seen from above: the pieces of its edges over a grid as wide as
/// they are asked for.
struct Edges {
    wide: f64,
    at: HashMap<(i32, i32), Vec<[f64; 4]>>,
}

impl Edges {
    /// Of `mesh` above `z`; only what lies within `wide` of one of `near` is found.
    fn over(mesh: &TriMesh, z: f64, wide: f64, near: &HashMap<(i32, i32), ()>) -> Edges {
        let mut out = Edges {
            wide,
            at: HashMap::new(),
        };
        let mut put = |a: Vec3, b: Vec3| {
            let s = [a.x, a.y, b.x, b.y];
            let ix = |v: f64| (v / wide).floor() as i32;
            // (the cells the piece runs through, those of its box where it is short)
            let (x0, x1) = (ix(a.x.min(b.x)), ix(a.x.max(b.x)));
            for i in x0..=x1 {
                let (mut lo, mut hi) = (a.y.min(b.y), a.y.max(b.y));
                if x1 > x0 {
                    let y = |x: f64| a.y + (b.y - a.y) * ((x - a.x) / (b.x - a.x)).clamp(0.0, 1.0);
                    let (p, q) = (y(i as f64 * wide), y((i + 1) as f64 * wide));
                    (lo, hi) = (p.min(q), p.max(q));
                }
                for j in ix(lo)..=ix(hi) {
                    if near.contains_key(&(i, j)) {
                        out.at.entry((i, j)).or_default().push(s);
                    }
                }
            }
        };
        for t in 0..mesh.triangles.len() {
            let v = mesh.triangle_vertices(t);
            if v.iter().all(|p| p.z < z) {
                continue;
            }
            let mut cut: Vec<Vec3> = Vec::with_capacity(2);
            for k in 0..3 {
                let (a, b) = (v[k], v[(k + 1) % 3]);
                let on = |a: Vec3, b: Vec3| a + (b - a) * ((z - a.z) / (b.z - a.z));
                match (a.z >= z, b.z >= z) {
                    (true, true) => put(a, b),
                    (true, false) => {
                        let m = on(a, b);
                        put(a, m);
                        cut.push(m);
                    }
                    (false, true) => {
                        let m = on(a, b);
                        put(m, b);
                        cut.push(m);
                    }
                    (false, false) => {}
                }
            }
            if let [a, b] = cut[..] {
                put(a, b);
            }
        }
        for s in out.at.values_mut() {
            // (upright walls lie on each other)
            s.sort_by(|a, b| {
                (0..4).fold(std::cmp::Ordering::Equal, |o, k| {
                    o.then(a[k].total_cmp(&b[k]))
                })
            });
            s.dedup();
        }
        out
    }

    /// The nearest place of them to `p` and how far off it is, none beyond `wide`.
    fn nearest(&self, p: [f64; 2]) -> Option<(f64, [f64; 2])> {
        let (i, j) = cell(p, self.wide);
        let mut best = None::<(f64, [f64; 2])>;
        for (di, dj) in (-1..=1).flat_map(|i| (-1..=1).map(move |j| (i, j))) {
            for s in self.at.get(&(i + di, j + dj)).into_iter().flatten() {
                let d = [s[2] - s[0], s[3] - s[1]];
                let l = d[0] * d[0] + d[1] * d[1];
                let f = match l > 0.0 {
                    true => (((p[0] - s[0]) * d[0] + (p[1] - s[1]) * d[1]) / l).clamp(0.0, 1.0),
                    false => 0.0,
                };
                let q = [s[0] + d[0] * f, s[1] + d[1] * f];
                let off = (p[0] - q[0]).hypot(p[1] - q[1]);
                if best.is_none_or(|b| off < b.0) {
                    best = Some((off, q));
                }
            }
        }
        best.filter(|b| b.0 <= self.wide)
    }
}

fn cell(p: [f64; 2], wide: f64) -> (i32, i32) {
    ((p[0] / wide).floor() as i32, (p[1] / wide).floor() as i32)
}

/// How paths are to run: `keep` off the edges wherever they are no more than `band` from that.
struct Rule {
    edges: Edges,
    keep: f64,
    band: f64,
}

impl Rule {
    /// `p` put where it should be, if it is one of the places that follow the part.
    fn put(&self, p: [f64; 2]) -> Option<[f64; 2]> {
        let mut q = p;
        for _ in 0..12 {
            let (d, on) = self.edges.nearest(q)?;
            if (d - self.keep).abs() < 0.2 * NEAR {
                break;
            }
            if d > self.keep + self.band || d < 1e-6 {
                return None;
            }
            let f = self.keep / d;
            q = [on[0] + (q[0] - on[0]) * f, on[1] + (q[1] - on[1]) * f];
        }
        let near = (q[0] - p[0]).hypot(q[1] - p[1]) <= 3.0 * self.band;
        // (between two walls no wider apart than the tool there is no such place)
        let clear = |q: [f64; 2]| self.edges.nearest(q).is_none_or(|n| n.0 > self.keep - NEAR);
        (near && clear(q)).then_some(q)
    }

    /// The way from `a` to `b` with places added where a straight line leaves it.
    fn between(&self, a: [f64; 2], b: [f64; 2], deep: usize, out: &mut Vec<[f64; 2]>) {
        let l = (b[0] - a[0]).hypot(b[1] - a[1]);
        if deep == 0 || l < 2.0 * NEAR {
            return;
        }
        let m = [0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1])];
        let long = l > 0.5 * self.keep;
        let off = match self.edges.nearest(m) {
            None => f64::MAX,
            Some((d, _)) => d - self.keep,
        };
        let q = if off.abs() > NEAR && off < self.band {
            self.put(m).unwrap_or(m)
        } else {
            m
        };
        if q == m && !long {
            return;
        }
        self.between(a, q, deep - 1, out);
        out.push(q);
        self.between(q, b, deep - 1, out);
    }

    fn path(&self, p: &[[f64; 2]], open: bool) -> Vec<[f64; 2]> {
        let on: Vec<[f64; 2]> = p.iter().map(|q| self.put(*q).unwrap_or(*q)).collect();
        let mut out = Vec::with_capacity(2 * on.len());
        for (k, a) in on.iter().enumerate() {
            out.push(*a);
            if k + 1 < on.len() || !open {
                self.between(*a, on[(k + 1) % on.len()], 16, &mut out);
            }
        }
        if open {
            return super::adaptive::simplify_open(&out, 0.5 * NEAR);
        }
        // (its first place stays the first)
        out.push(out[0]);
        let mut out = super::adaptive::simplify_open(&out, 0.5 * NEAR);
        out.pop();
        if out.len() < 3 {
            return p.to_vec();
        }
        out
    }

    /// Whether the straight way from `a` to `b` stays off the part.
    fn clear(&self, a: [f64; 2], b: [f64; 2], least: f64) -> bool {
        let n = ((b[0] - a[0]).hypot(b[1] - a[1]) / (0.1 * self.keep))
            .ceil()
            .max(1.0) as usize;
        (0..=n).all(|k| {
            let f = k as f64 / n as f64;
            let p = [a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f];
            self.edges.nearest(p).is_none_or(|(d, _)| d >= least)
        })
    }
}

/// The paths of `tp` that follow the part, found on a grid of `cell`, put exactly `keep` off
/// it (`allowance` of that being material to leave); where the tool would touch the part on a
/// straight way from one path to the next it goes up instead.
pub(super) fn true_up(
    tp: &mut Toolpath,
    mesh: &TriMesh,
    (keep, allowance): (f64, f64),
    cell_: f64,
) {
    let band = 2.5 * cell_;
    let wide = keep + band + NEAR;
    // (what is level with the depth is a floor, not a wall)
    let size = mesh.bounds().map_or(1.0, |(a, b)| (b - a).length());
    let over = 1e-4_f64.max(4e-6 * size);
    let top = tp.top;
    tp.passes.par_iter_mut().for_each(|pass| {
        let mut near: HashMap<(i32, i32), ()> = HashMap::new();
        for p in &pass.paths {
            for (k, a) in p.iter().enumerate() {
                let b = p[(k + 1) % p.len()];
                let n = ((b[0] - a[0]).hypot(b[1] - a[1]) / (0.5 * wide))
                    .ceil()
                    .max(1.0) as usize;
                for s in 0..=n {
                    let f = s as f64 / n as f64;
                    let q = [a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f];
                    let (i, j) = cell(q, wide);
                    for (di, dj) in (-2..=2).flat_map(|i| (-2..=2).map(move |j| (i, j))) {
                        near.insert((i + di, j + dj), ());
                    }
                }
            }
        }
        let rule = Rule {
            edges: Edges::over(mesh, pass.z + over, wide, &near),
            keep,
            band,
        };
        let open: Vec<bool> = (0..pass.paths.len()).map(|k| pass.is_open(k)).collect();
        for (p, open) in pass.paths.iter_mut().zip(&open) {
            *p = rule.path(p, *open);
        }
        for k in 1..pass.paths.len() {
            let (was, now) = (&pass.paths[k - 1], &pass.paths[k]);
            let from = if open[k - 1] {
                was[was.len() - 1]
            } else {
                was[0]
            };
            let least = keep - 0.5 * allowance - 2.0 * NEAR;
            if pass.linked.get(k) == Some(&true) && !rule.clear(from, now[0], least) {
                pass.linked[k] = false;
                // (what stands on the way down there was not looked at)
                if let Some(f) = pass.free.get_mut(k) {
                    *f = f.max(top);
                }
            }
        }
    });
}
