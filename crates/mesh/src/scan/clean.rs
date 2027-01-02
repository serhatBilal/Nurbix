//! A cloud made ready: how close its points lie, points that are alone taken away, points made
//! fewer, and the way the surface faces at each.

use super::near::{axes, spread, Near};
use super::Scan;
use nurbix_nurbs::{work::checkpoint, Vec3};
use rayon::prelude::*;

/// Neighbours looked at round a point.
const ROUND: usize = 16;

/// How far the points lie from their neighbours, mostly: the middle of the distances of some
/// thousand points to their sixth neighbour, by the area six points take.
pub fn spacing(near: &Near, points: &[Vec3]) -> f64 {
    let step = (points.len() / 4000).max(1);
    let mut d: Vec<f64> = (0..points.len())
        .into_par_iter()
        .step_by(step)
        .map_init(Vec::new, |got, i| {
            near.nearest(points[i], 7, got);
            got.last()
                .map_or(0.0, |g| (g.0 * std::f64::consts::PI / 6.0).sqrt())
        })
        .collect();
    d.sort_by(f64::total_cmp);
    d.get(d.len() / 2).copied().unwrap_or(0.0)
}

/// Which points belong to the surface: not those far from their neighbours, more than `times`
/// the usual, nor small heaps apart from the rest.
pub fn kept(near: &Near, points: &[Vec3], times: f64) -> Vec<bool> {
    let far: Vec<f64> = points
        .par_iter()
        .map_init(Vec::new, |got, p| {
            near.nearest(*p, ROUND + 1, got);
            let n = got.len().saturating_sub(1).max(1) as f64;
            got.iter().skip(1).map(|g| g.0.sqrt()).sum::<f64>() / n
        })
        .collect();
    let mut all = far.clone();
    let middle = all.len() / 2;
    if all.is_empty() {
        return Vec::new();
    }
    all.select_nth_unstable_by(middle, f64::total_cmp);
    let usual = all[middle];
    let mut keep: Vec<bool> = far.iter().map(|d| *d <= times * usual).collect();
    checkpoint();
    // heaps of points that reach one another
    let reach = 2.0 * times * usual;
    let mut heap = Heaps::new(points.len());
    let pairs: Vec<Vec<u32>> = (points.par_iter().enumerate())
        .map_init(Vec::new, |got, (i, p)| {
            if !keep[i] {
                return Vec::new();
            }
            near.nearest(*p, 9, got);
            let own = got
                .iter()
                .filter(|g| g.0 <= reach * reach && g.1 as usize != i);
            own.filter(|g| keep[g.1 as usize]).map(|g| g.1).collect()
        })
        .collect();
    for (i, with) in pairs.iter().enumerate() {
        for j in with {
            heap.join(i, *j as usize);
        }
    }
    let mut size = vec![0usize; points.len()];
    for (i, on) in keep.iter().enumerate() {
        size[heap.root(i)] += usize::from(*on);
    }
    let most = size.iter().copied().max().unwrap_or(0);
    let least = (most / 200).clamp(1, 500);
    for (i, on) in keep.iter_mut().enumerate() {
        *on &= size[heap.root(i)] >= least;
    }
    keep
}

/// Things joined into heaps.
pub(crate) struct Heaps(Vec<u32>);

impl Heaps {
    pub fn new(n: usize) -> Heaps {
        Heaps((0..n as u32).collect())
    }

    pub fn root(&mut self, mut i: usize) -> usize {
        while self.0[i] as usize != i {
            self.0[i] = self.0[self.0[i] as usize];
            i = self.0[i] as usize;
        }
        i
    }

    /// Whether the two were apart.
    pub fn join(&mut self, a: usize, b: usize) -> bool {
        let (a, b) = (self.root(a), self.root(b));
        self.0[a.max(b)] = a.min(b) as u32;
        a != b
    }
}

/// One point for each cube of side `step` that holds some: their mean, and the mean of their
/// normals.
pub fn thinned(scan: &Scan, step: f64) -> Scan {
    let Some((lo, _)) = scan.bounds().filter(|_| step > 0.0) else {
        return scan.clone();
    };
    let cell = |p: Vec3| {
        let d = (p - lo) * (1.0 / step);
        [d.x, d.y, d.z].map(|v| v as u32)
    };
    let mut order: Vec<([u32; 3], u32)> = (scan.points.par_iter().enumerate())
        .map(|(i, p)| (cell(*p), i as u32))
        .collect();
    order.par_sort_unstable();
    let mut out = Scan::default();
    for run in order.chunk_by(|a, b| a.0 == b.0) {
        let mean = |of: &[Vec3]| run.iter().fold(Vec3::ZERO, |s, r| s + of[r.1 as usize]);
        out.points
            .push(mean(&scan.points) * (1.0 / run.len() as f64));
        if let Some(n) = &scan.normals {
            let m = mean(n);
            let own = match m.length() > 1e-9 {
                true => m * (1.0 / m.length()),
                false => n[run[0].1 as usize],
            };
            out.normals.get_or_insert_default().push(own);
        }
    }
    out
}

/// The way the surface is turned at each point, by its neighbours, either way out; and how
/// much area of the surface the point stands for.
pub fn turned(near: &Near, points: &[Vec3]) -> Vec<(Vec3, f64)> {
    points
        .par_iter()
        .map_init(Vec::new, |got, p| {
            near.nearest(*p, ROUND + 1, got);
            let (_, m) = spread(got.iter().map(|g| points[g.1 as usize]));
            let n = axes(m).0[0];
            let k = got.len().saturating_sub(1).clamp(1, 8);
            let reach = got.get(k).map_or(0.0, |g| g.0);
            (n, std::f64::consts::PI * reach / k as f64)
        })
        .collect()
}

/// Boxes of space with points in them, to look through.
struct Filled {
    from: Vec3,
    cell: f64,
    n: [usize; 3],
    bits: Vec<u64>,
}

impl Filled {
    fn new(points: &[Vec3], cell: f64) -> Filled {
        let (lo, hi) = Scan::around(points.iter().copied()).unwrap_or_default();
        let cell = cell.max((hi - lo).length() / 400.0).max(1e-300);
        let from = lo - Vec3::new(cell, cell, cell);
        let n = [hi.x - lo.x, hi.y - lo.y, hi.z - lo.z].map(|d| (d / cell) as usize + 3);
        let mut out = Filled {
            from,
            cell,
            n,
            bits: vec![0; n[0] * n[1] * n[2] / 64 + 1],
        };
        for p in points {
            if let Some(at) = out.slot(*p) {
                out.bits[at / 64] |= 1 << (at % 64);
            }
        }
        out
    }

    fn slot(&self, p: Vec3) -> Option<usize> {
        let d = (p - self.from) * (1.0 / self.cell);
        let d = [d.x, d.y, d.z];
        let inside = (0..3).all(|k| d[k] >= 0.0 && d[k] < self.n[k] as f64);
        inside.then(|| {
            let [i, j, k] = d.map(|v| v as usize);
            i + self.n[0] * (j + self.n[1] * k)
        })
    }

    /// Whether one sees out of the box from `p` along `way`.
    fn free(&self, p: Vec3, way: Vec3) -> bool {
        let step = way * (0.7 * self.cell);
        let mut at = p;
        while let Some(s) = self.slot(at) {
            if self.bits[s / 64] >> (s % 64) & 1 == 1 {
                return false;
            }
            at += step;
        }
        true
    }

    /// How much more is seen of the outside on the side `n` of `p` than on the other, −1 to 1.
    fn seen(&self, p: Vec3, n: Vec3) -> f64 {
        const RAYS: usize = 14;
        let u = match n.x.abs() < 0.6 {
            true => n.cross(Vec3::new(1.0, 0.0, 0.0)),
            false => n.cross(Vec3::new(0.0, 1.0, 0.0)),
        };
        let u = u * (1.0 / u.length().max(1e-300));
        let v = n.cross(u);
        let mut sum = 0.0;
        for side in [1.0, -1.0] {
            let from = p + n * (side * 2.0 * self.cell);
            for k in 0..RAYS {
                // (evenly over the half ball, more of them straight out)
                let up = ((k as f64 + 0.5) / RAYS as f64).sqrt().max(0.25);
                let round = k as f64 * 2.399963;
                let flat = (1.0 - up * up).max(0.0).sqrt();
                let way = n * (side * up) + (u * round.cos() + v * round.sin()) * flat;
                sum += side * f64::from(u8::from(self.free(from, way)));
            }
        }
        sum / RAYS as f64
    }
}

/// The normals all turned to the outside. Where the surface goes on evenly the way is carried
/// from point to neighbour; each such patch is turned to the side from which more of the
/// outside is seen, and where that says little, as the patches beside it are.
pub fn outward(near: &Near, points: &[Vec3], normals: &mut [Vec3]) {
    const WITH: usize = 10;
    const EVEN: f32 = 0.12;
    let mut edges: Vec<(f32, u32, u32)> = (points.par_iter().enumerate())
        .map_init(Vec::new, |got, (i, p)| {
            near.nearest(*p, WITH + 1, got);
            let own = got.iter().filter(|g| g.1 as usize != i);
            own.map(|g| {
                let j = g.1 as usize;
                let d = (points[j] - *p) * (1.0 / g.0.sqrt().max(1e-300));
                let (a, b) = (normals[i], normals[j]);
                let w = 1.0 - a.dot(b).abs() + a.dot(d).abs().max(b.dot(d).abs());
                (w as f32, (i.min(j)) as u32, i.max(j) as u32)
            })
            .collect::<Vec<_>>()
        })
        .flatten_iter()
        .collect();
    edges.par_sort_unstable_by(|a, b| (a.0.total_cmp(&b.0)).then((a.1, a.2).cmp(&(b.1, b.2))));
    checkpoint();
    // whether two neighbours are turned alike, as the surface would bend from one to the other
    let alike = |normals: &[Vec3], i: usize, j: usize| {
        let d = points[j] - points[i];
        let long = d.dot(d);
        let a = match long > 0.0 {
            true => normals[i] - d * (2.0 * normals[i].dot(d) / long),
            false => normals[i],
        };
        a.dot(normals[j]) >= 0.0
    };
    let n = points.len();
    let mut heap = Heaps::new(n);
    let mut with: Vec<Vec<u32>> = vec![Vec::new(); n];
    let even = edges.partition_point(|e| e.0 < EVEN);
    for (_, a, b) in &edges[..even] {
        if heap.join(*a as usize, *b as usize) {
            with[*a as usize].push(*b);
            with[*b as usize].push(*a);
        }
    }
    let mut patch = vec![u32::MAX; n];
    let mut patches: Vec<Vec<u32>> = Vec::new();
    for start in 0..n {
        if patch[start] != u32::MAX {
            continue;
        }
        patch[start] = patches.len() as u32;
        let mut own = vec![start as u32];
        let mut at = 0;
        while at < own.len() {
            let i = own[at] as usize;
            at += 1;
            for &j in &with[i] {
                if patch[j as usize] == u32::MAX {
                    patch[j as usize] = patches.len() as u32;
                    if !alike(normals, i, j as usize) {
                        normals[j as usize] = -normals[j as usize];
                    }
                    own.push(j);
                }
            }
        }
        patches.push(own);
    }
    checkpoint();
    let boxes = Filled::new(points, 1.8 * spacing(near, points));
    let votes: Vec<f64> = (patches.par_iter())
        .map(|own| {
            let step = (own.len() / 400).max(1);
            let some = own.iter().step_by(step).map(|i| *i as usize);
            let votes = some.map(|i| boxes.seen(points[i], normals[i]));
            votes.sum::<f64>() / own.len().div_ceil(step) as f64
        })
        .collect();
    // the patches by how sure they are, the unsure ones after those beside them
    const SURE: f64 = 0.5;
    let mut turn: Vec<Option<bool>> = (votes.iter().zip(&patches))
        .map(|(v, own)| (v.abs() > SURE && own.len() >= 12).then_some(*v < 0.0))
        .collect();
    let mut beside: std::collections::HashMap<(u32, u32), i32> = Default::default();
    for (_, a, b) in &edges[even..] {
        let (p, q) = (patch[*a as usize], patch[*b as usize]);
        if p != q {
            let like = alike(normals, *a as usize, *b as usize);
            *beside.entry((p.min(q), p.max(q))).or_default() += if like { 1 } else { -1 };
        }
    }
    let mut by: Vec<Vec<(i32, u32, bool)>> = vec![Vec::new(); patches.len()];
    for ((p, q), like) in beside {
        if like != 0 {
            by[p as usize].push((like.abs(), q, like < 0));
            by[q as usize].push((like.abs(), p, like < 0));
        }
    }
    // (the surest ties first; by their numbers where alike, for the same answer each time)
    let mut ties = std::collections::BinaryHeap::new();
    let tell = |ties: &mut std::collections::BinaryHeap<_>, k: usize, t: bool| {
        ties.extend(
            by[k]
                .iter()
                .map(|(w, o, other)| (*w, std::cmp::Reverse(*o), t != *other)),
        );
    };
    for (k, t) in turn.iter().enumerate() {
        if let Some(t) = t {
            tell(&mut ties, k, *t);
        }
    }
    let mut rest: Vec<usize> = (0..turn.len()).filter(|k| turn[*k].is_none()).collect();
    rest.sort_by(|a, b| votes[*a].abs().total_cmp(&votes[*b].abs()));
    loop {
        let (k, t) = match ties.pop() {
            Some((_, std::cmp::Reverse(k), t)) => (k as usize, t),
            // (nothing known beside it: what little is seen)
            None => match rest.pop() {
                Some(k) => (k, votes[k] < 0.0),
                None => break,
            },
        };
        if turn[k].is_none() {
            turn[k] = Some(t);
            tell(&mut ties, k, t);
        }
    }
    for (own, turn) in patches.iter().zip(&turn) {
        if *turn == Some(true) {
            own.iter()
                .for_each(|i| normals[*i as usize] = -normals[*i as usize]);
        }
    }
}
