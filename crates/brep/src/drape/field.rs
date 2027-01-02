//! Which way the quads of a net are to run at every point of a surface, and where the net's
//! points are to lie (after W. Jakob, M. Tarini, D. Panozzo and O. Sorkine-Hornung, "Instant
//! Field-Aligned Meshes", 2015): every point takes on a cross and a grid that go with those of
//! its neighbours, on a coarse graph of the points first and on ever finer ones then.

use super::web::{unit, Web, NONE};
use nurbix_nurbs::{work::checkpoint, Vec3};

/// The points of one fineness, and what is beside each.
struct Level {
    at: Vec<Vec3>,
    n: Vec<Vec3>,
    area: Vec<f64>,
    /// Neighbours with their weights, one list after another, and where each starts.
    near: Vec<(u32, f64)>,
    from: Vec<u32>,
    /// The way of the line a point is on, and whether it may not move at all.
    line: Vec<Option<Vec3>>,
    fixed: Vec<bool>,
    /// The point of the next coarser level each belongs to.
    up: Vec<u32>,
}

impl Level {
    fn near(&self, p: usize) -> &[(u32, f64)] {
        &self.near[self.from[p] as usize..self.from[p + 1] as usize]
    }

    fn coarser(&mut self) -> Option<Level> {
        let n = self.at.len();
        let mut pairs: Vec<(f64, u32, u32)> = Vec::with_capacity(self.near.len() / 2);
        for p in 0..n {
            for (q, _) in self.near(p) {
                let q = *q as usize;
                if p < q {
                    let (a, b) = (self.area[p], self.area[q]);
                    let fair = self.n[p].dot(self.n[q]) * (a / b).min(b / a);
                    pairs.push((fair, p as u32, q as u32));
                }
            }
        }
        pairs.sort_by(|a, b| b.0.total_cmp(&a.0).then((a.1, a.2).cmp(&(b.1, b.2))));
        let mut up = vec![NONE; n];
        let mut out = Level {
            at: Vec::new(),
            n: Vec::new(),
            area: Vec::new(),
            near: Vec::new(),
            from: vec![0],
            line: Vec::new(),
            fixed: Vec::new(),
            up: Vec::new(),
        };
        let mut add = |up: &mut Vec<u32>, all: &[u32]| {
            let new = out.at.len() as u32;
            let (mut at, mut way, mut area) = (Vec3::ZERO, Vec3::ZERO, 0.0);
            let (mut line, mut fixed): (Option<Vec3>, bool) = (None, false);
            for p in all {
                let p = *p as usize;
                up[p] = new;
                at += self.at[p] * self.area[p];
                way += self.n[p] * self.area[p];
                area += self.area[p];
                line = line.or(self.line[p]);
                fixed |= self.fixed[p];
            }
            // (a point of a line stays on it)
            let held = all
                .iter()
                .find(|p| self.fixed[**p as usize])
                .or_else(|| all.iter().find(|p| self.line[**p as usize].is_some()));
            out.at.push(match held {
                Some(p) => self.at[*p as usize],
                None => at * (1.0 / area.max(1e-300)),
            });
            let way = unit(way);
            out.n.push(way);
            out.area.push(area);
            out.line.push(line.map(|l| unit(l - way * l.dot(way))));
            out.fixed.push(fixed);
        };
        for (_, p, q) in &pairs {
            if up[*p as usize] == NONE && up[*q as usize] == NONE {
                add(&mut up, &[*p, *q]);
            }
        }
        for p in 0..n as u32 {
            if up[p as usize] == NONE {
                add(&mut up, &[p]);
            }
        }
        let many = out.at.len();
        if many as f64 > 0.95 * n as f64 {
            return None;
        }
        let mut each: Vec<Vec<(u32, f64)>> = vec![Vec::new(); many];
        for p in 0..n {
            for (q, w) in self.near(p) {
                let (a, b) = (up[p], up[*q as usize]);
                if a == b {
                    continue;
                }
                let list = &mut each[a as usize];
                match list.iter_mut().find(|x| x.0 == b) {
                    Some(x) => x.1 += w,
                    None => list.push((b, *w)),
                }
            }
        }
        for l in each {
            out.near.extend(l);
            out.from.push(out.near.len() as u32);
        }
        self.up = up;
        Some(out)
    }
}

/// The cross and the grid's nearest point at each point of the net, and the way it faces.
pub(super) struct Field {
    pub n: Vec<Vec3>,
    /// One arm of the cross.
    pub o: Vec<Vec3>,
    /// The point of the grid nearest to the point.
    pub p: Vec<Vec3>,
}

/// The two arms of two crosses that run most alike, both the same way round.
pub(super) fn alike(q0: Vec3, n0: Vec3, q1: Vec3, n1: Vec3) -> (Vec3, Vec3) {
    let a = [q0, n0.cross(q0)];
    let b = [q1, n1.cross(q1)];
    let (mut best, mut at) = (-1.0, (0, 0));
    for (i, x) in a.iter().enumerate() {
        for (j, y) in b.iter().enumerate() {
            let s = x.dot(*y).abs();
            if s > best + 1e-12 {
                (best, at) = (s, (i, j));
            }
        }
    }
    let (x, y) = (a[at.0], b[at.1]);
    (x, if x.dot(y) < 0.0 { y * -1.0 } else { y })
}

/// A point in the planes of both points, about midway.
fn between(p0: Vec3, n0: Vec3, p1: Vec3, n1: Vec3) -> Vec3 {
    let (a, b) = (n0.dot(p0), n1.dot(p1));
    let (c, d) = (n0.dot(p1), n1.dot(p0));
    let e = n0.dot(n1);
    let f = 1.0 / (1.0 - e * e + 1e-4);
    let l0 = 2.0 * (a - c - e * (b - d)) * f;
    let l1 = 2.0 * (b - d - e * (a - c)) * f;
    (p0 + p1) * 0.5 - (n0 * l0 + n1 * l1) * 0.25
}

/// The grid of `p` with the arms `o` and `t`, `by` apart: its point below `at`, or nearest it.
fn cell(p: Vec3, o: Vec3, t: Vec3, at: Vec3, by: f64, round: bool) -> Vec3 {
    let d = at - p;
    let step = |x: f64| match round {
        true => (x / by + 0.5).floor() * by,
        false => (x / by).floor() * by,
    };
    p + o * step(d.dot(o)) + t * step(d.dot(t))
}

pub(super) struct Spot {
    pub at: Vec3,
    pub n: Vec3,
    pub o: Vec3,
    pub p: Vec3,
}

/// The points of both grids that lie closest together between the two.
pub(super) fn together(a: &Spot, b: &Spot, by: f64) -> (Vec3, Vec3) {
    let (ta, tb) = (a.n.cross(a.o), b.n.cross(b.o));
    let mid = between(a.at, a.n, b.at, b.n);
    let pa = cell(a.p, a.o, ta, mid, by, false);
    let pb = cell(b.p, b.o, tb, mid, by, false);
    let mut best = (f64::MAX, pa, pb);
    for i in 0..4 {
        let x = pa + (a.o * (i & 1) as f64 + ta * (i >> 1) as f64) * by;
        for j in 0..4 {
            let y = pb + (b.o * (j & 1) as f64 + tb * (j >> 1) as f64) * by;
            let d = (x - y).dot(x - y);
            if d < best.0 * (1.0 - 1e-12) {
                best = (d, x, y);
            }
        }
    }
    (best.1, best.2)
}

impl Field {
    /// For quads about `by` wide.
    pub fn of(w: &Web, by: f64) -> Field {
        let count = w.at.len();
        let mut n = vec![Vec3::ZERO; count];
        let mut area = vec![0.0; count];
        for t in 0..w.tri.len() as u32 {
            let a = w.area(t);
            for p in w.tri[t as usize] {
                n[p as usize] += a;
                area[p as usize] += a.length() / 3.0;
            }
        }
        n.iter_mut().for_each(|n| *n = unit(*n));
        let (mut near, mut from) = (Vec::new(), vec![0]);
        for p in 0..count as u32 {
            near.extend(w.round(p).into_iter().map(|q| (q, 1.0)));
            from.push(near.len() as u32);
        }
        let line = (0..count as u32)
            .map(|p| {
                let l = w.lines.get(&p).filter(|_| w.hold(p) == 1)?;
                let d = w.at[l[1] as usize] - w.at[l[0] as usize];
                let n = n[p as usize];
                Some(unit(d - n * d.dot(n)))
            })
            .collect();
        let fixed = (0..count as u32).map(|p| w.hold(p) == 2).collect();
        let mut levels = vec![Level {
            at: w.at.clone(),
            n,
            area,
            near,
            from,
            line,
            fixed,
            up: Vec::new(),
        }];
        while let Some(last) = levels.last_mut() {
            checkpoint();
            if last.at.len() < 12 {
                break;
            }
            match last.coarser() {
                Some(next) => levels.push(next),
                None => break,
            }
        }
        // the crosses, along the axes to begin with
        let top = levels.len() - 1;
        let start = |n: Vec3| {
            let axes = [
                Vec3::new(1.0, 0.0, 0.0),
                Vec3::new(0.0, 1.0, 0.0),
                Vec3::new(0.0, 0.0, 1.0),
            ];
            let flat = axes.map(|a| a - n * a.dot(n));
            let best = (0..3).fold(0, |b, k| {
                if flat[k].length() > flat[b].length() + 1e-9 {
                    k
                } else {
                    b
                }
            });
            unit(flat[best])
        };
        let mut o: Vec<Vec3> = levels[top].n.iter().map(|n| start(*n)).collect();
        for k in (0..=top).rev() {
            checkpoint();
            let l = &levels[k];
            if k < top {
                o = (0..l.at.len())
                    .map(|p| {
                        let (up, n) = (o[l.up[p] as usize], l.n[p]);
                        unit(up - n * up.dot(n))
                    })
                    .collect();
            }
            for _ in 0..if k == top { 40 } else { 8 } {
                for p in 0..l.at.len() {
                    if let Some(way) = l.line[p] {
                        o[p] = way;
                        continue;
                    }
                    let n = l.n[p];
                    let (mut sum, mut all) = (o[p], 0.0);
                    for (q, w) in l.near(p) {
                        let (a, b) = alike(sum, n, o[*q as usize], l.n[*q as usize]);
                        let s = a * all + b * *w;
                        let s = s - n * s.dot(n);
                        all += w;
                        if s.length() > 1e-9 {
                            sum = unit(s);
                        }
                    }
                    o[p] = sum;
                }
            }
        }
        // the grids: the crosses of every level are those of the finest
        let mut ways = vec![o];
        for k in 0..top {
            let (l, next) = (&levels[k], &levels[k + 1]);
            let fine = &ways[k];
            let mut sum: Vec<(Vec3, f64)> = vec![(Vec3::ZERO, 0.0); next.at.len()];
            for (p, way) in fine.iter().enumerate() {
                let u = l.up[p] as usize;
                let (s, all) = sum[u];
                if all == 0.0 {
                    sum[u] = (*way, l.area[p]);
                } else {
                    let (a, b) = alike(unit(s), next.n[u], *way, l.n[p]);
                    sum[u] = (a * all + b * l.area[p], all + l.area[p]);
                }
            }
            ways.push(
                (sum.iter().zip(&next.n))
                    .map(|((s, _), n)| unit(*s - *n * s.dot(*n)))
                    .collect(),
            );
        }
        let mut g: Vec<Vec3> = levels[top].at.clone();
        for k in (0..=top).rev() {
            checkpoint();
            let (l, o) = (&levels[k], &ways[k]);
            if k < top {
                g = (0..l.at.len())
                    .map(|p| {
                        let (up, n) = (g[l.up[p] as usize], l.n[p]);
                        up - n * (up - l.at[p]).dot(n)
                    })
                    .collect();
            }
            for _ in 0..if k == top { 40 } else { 8 } {
                for p in 0..l.at.len() {
                    if l.fixed[p] {
                        g[p] = l.at[p];
                        continue;
                    }
                    let n = l.n[p];
                    let (mut sum, mut all) = (g[p], 0.0);
                    for (q, w) in l.near(p) {
                        let q = *q as usize;
                        let a = Spot {
                            at: l.at[p],
                            n,
                            o: o[p],
                            p: sum,
                        };
                        let b = Spot {
                            at: l.at[q],
                            n: l.n[q],
                            o: o[q],
                            p: g[q],
                        };
                        let (x, y) = together(&a, &b, by);
                        sum = (x * all + y * *w) * (1.0 / (all + w));
                        all += w;
                        sum = sum - n * (sum - l.at[p]).dot(n);
                    }
                    if let Some(way) = l.line[p] {
                        // (a grid's line runs along the line of the net)
                        sum = l.at[p] + way * (sum - l.at[p]).dot(way);
                    }
                    g[p] = cell(sum, o[p], n.cross(o[p]), l.at[p], by, true);
                }
            }
        }
        let n = std::mem::take(&mut levels[0].n);
        let o = ways.swap_remove(0);
        Field { n, o, p: g }
    }
}
