//! Scans brought to where they belong: onto one another or onto a part. A first place is
//! found by what the surface looks like round some points of each (fast point feature
//! histograms, after Rusu) and by the axes of the whole; then the points slide on the surface
//! until they are nearest to it all together (point to plane, far pairs let go).

use super::clean;
use super::near::{axes, spread, Near};
use super::Scan;
use nurbix_nurbs::{work::checkpoint, Vec3};
use rayon::prelude::*;

/// A turn and a shift.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Place {
    pub r: [[f64; 3]; 3],
    pub t: Vec3,
}

impl Default for Place {
    fn default() -> Place {
        Place {
            r: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            t: Vec3::ZERO,
        }
    }
}

fn mul(r: &[[f64; 3]; 3], v: Vec3) -> Vec3 {
    let w = r.map(|r| r[0] * v.x + r[1] * v.y + r[2] * v.z);
    Vec3::new(w[0], w[1], w[2])
}

impl Place {
    pub fn point(&self, p: Vec3) -> Vec3 {
        mul(&self.r, p) + self.t
    }

    pub fn dir(&self, d: Vec3) -> Vec3 {
        mul(&self.r, d)
    }

    /// The place told by a quaternion and a shift.
    pub fn turned(w: f64, v: [f64; 3], t: [f64; 3]) -> Place {
        let size = (w * w + v.iter().map(|v| v * v).sum::<f64>()).sqrt();
        let [w, x, y, z] = match size > 1e-9 {
            true => [w, v[0], v[1], v[2]].map(|v| v / size),
            false => [1.0, 0.0, 0.0, 0.0],
        };
        Place {
            r: [
                [
                    1.0 - 2.0 * (y * y + z * z),
                    2.0 * (x * y - w * z),
                    2.0 * (x * z + w * y),
                ],
                [
                    2.0 * (x * y + w * z),
                    1.0 - 2.0 * (x * x + z * z),
                    2.0 * (y * z - w * x),
                ],
                [
                    2.0 * (x * z - w * y),
                    2.0 * (y * z + w * x),
                    1.0 - 2.0 * (x * x + y * y),
                ],
            ],
            t: Vec3::new(t[0], t[1], t[2]),
        }
    }

    /// This place, then `next`.
    pub fn then(&self, next: &Place) -> Place {
        let r = std::array::from_fn(|i| {
            std::array::from_fn(|j| (0..3).map(|k| next.r[i][k] * self.r[k][j]).sum())
        });
        Place {
            r,
            t: next.point(self.t),
        }
    }

    pub fn inverse(&self) -> Place {
        let r = std::array::from_fn(|i| std::array::from_fn(|j| self.r[j][i]));
        Place {
            r,
            t: -mul(&r, self.t),
        }
    }

    /// Turned by `w` (its length the angle) round `mid`, then shifted.
    fn step(mid: Vec3, w: Vec3, t: Vec3) -> Place {
        let a = w.length();
        let mut r = Place::default().r;
        if a > 0.0 {
            let u = w * (1.0 / a);
            let (s, c) = a.sin_cos();
            let u = [u.x, u.y, u.z];
            let cross = [[0.0, -u[2], u[1]], [u[2], 0.0, -u[0]], [-u[1], u[0], 0.0]];
            r = std::array::from_fn(|i| {
                std::array::from_fn(|j| {
                    let one = if i == j { c } else { 0.0 };
                    one + (1.0 - c) * u[i] * u[j] + s * cross[i][j]
                })
            });
        }
        Place {
            r,
            t: mid + t - mul(&r, mid),
        }
    }

    /// The axes `a` turned to the axes `b`, the point `pa` put on `pb`.
    fn between(a: [Vec3; 3], b: [Vec3; 3], pa: Vec3, pb: Vec3) -> Place {
        let of = |v: Vec3| [v.x, v.y, v.z];
        let (a, b) = (a.map(of), b.map(of));
        let r: [[f64; 3]; 3] = std::array::from_fn(|i| {
            std::array::from_fn(|j| (0..3).map(|k| b[k][i] * a[k][j]).sum())
        });
        Place {
            r,
            t: pb - mul(&r, pa),
        }
    }

    /// The place that brings `from` to `to` best, pair by pair (Horn's quaternion); nothing
    /// for fewer than three pairs or pairs on one line.
    pub fn of_pairs(from: &[Vec3], to: &[Vec3]) -> Option<Place> {
        let n = from.len().min(to.len());
        if n < 3 {
            return None;
        }
        let mean = |v: &[Vec3]| v[..n].iter().fold(Vec3::ZERO, |s, p| s + *p) * (1.0 / n as f64);
        let (a, b) = (mean(from), mean(to));
        for all in [&from[..n], &to[..n]] {
            let e = axes(spread(all.iter().copied()).1).1;
            if e[1] <= 1e-8 * e[2] || e[2] <= 0.0 {
                return None;
            }
        }
        let mut s = [[0.0; 3]; 3];
        for (p, q) in from.iter().zip(to) {
            let (p, q) = (*p - a, *q - b);
            for (row, x) in s.iter_mut().zip([p.x, p.y, p.z]) {
                for (cell, y) in row.iter_mut().zip([q.x, q.y, q.z]) {
                    *cell += x * y;
                }
            }
        }
        // the largest eigenvector of Horn's matrix, by powers of it made positive
        let m = [
            [
                s[0][0] + s[1][1] + s[2][2],
                s[1][2] - s[2][1],
                s[2][0] - s[0][2],
                s[0][1] - s[1][0],
            ],
            [
                s[1][2] - s[2][1],
                s[0][0] - s[1][1] - s[2][2],
                s[0][1] + s[1][0],
                s[2][0] + s[0][2],
            ],
            [
                s[2][0] - s[0][2],
                s[0][1] + s[1][0],
                s[1][1] - s[0][0] - s[2][2],
                s[1][2] + s[2][1],
            ],
            [
                s[0][1] - s[1][0],
                s[2][0] + s[0][2],
                s[1][2] + s[2][1],
                s[2][2] - s[0][0] - s[1][1],
            ],
        ];
        let size = m.iter().flatten().map(|v| v * v).sum::<f64>().sqrt();
        let mut p: [[f64; 4]; 4] = std::array::from_fn(|i| {
            std::array::from_fn(|j| m[i][j] + if i == j { size } else { 0.0 })
        });
        for _ in 0..40 {
            let q: [[f64; 4]; 4] = std::array::from_fn(|i| {
                std::array::from_fn(|j| (0..4).map(|k| p[i][k] * p[k][j]).sum())
            });
            let size = q.iter().flatten().map(|v| v * v).sum::<f64>().sqrt();
            p = q.map(|r| r.map(|v| v / size));
        }
        let col = (0..4).max_by(|i, j| p[*i][*i].total_cmp(&p[*j][*j]))?;
        let q = p[col];
        let r = Place::turned(q[0], [q[1], q[2], q[3]], [0.0; 3]).r;
        Some(Place {
            r,
            t: b - mul(&r, a),
        })
    }
}

/// How well a scan lies where it was put.
#[derive(Clone, Copy, Debug)]
pub struct Fit {
    pub place: Place,
    /// The root of the mean square of the distances of the points that found their surface.
    pub rms: f64,
    /// The part of the points that did.
    pub share: f64,
    /// The same of the next best place, elsewhere, when it was looked for.
    pub next: f64,
    /// How much was in the way of what was seen.
    pub clash: f64,
    /// The part of the points that lie close to the surface but not on it.
    pub odd: f64,
    /// The other one was the whole surface of a part.
    pub whole: bool,
}

impl Fit {
    /// Whether nothing speaks against the place: few points lie right over or under the other
    /// scan without lying on it, and little is in the way of what was seen.
    fn fits(&self) -> bool {
        self.odd < 0.006 && self.clash < 0.008 && self.share > 0.2
    }

    /// Whether the place can be trusted.
    pub fn sure(&self) -> bool {
        match self.whole {
            true => self.share > 0.6 && self.clash < 0.04,
            false => self.fits() && (self.share > 0.6 || !self.either()),
        }
    }

    /// Whether another place would do as well: the part is the same there, or what makes the
    /// difference was not seen.
    pub fn either(&self) -> bool {
        match self.whole {
            true => self.next > self.share - 0.05,
            false => self.next > 0.6 * self.share,
        }
    }
}

/// Where a point with its normal finds the surface: how far outside of it the point is and
/// which way is out there. Nothing where the surface is not.
pub trait Onto: Sync {
    fn at(&self, p: Vec3, way: Vec3, far: f64) -> Option<(f64, Vec3)>;
}

/// A scan others are brought onto.
pub struct Cloud {
    near: Near,
    scan: Scan,
}

impl Cloud {
    pub fn new(scan: &Scan) -> Cloud {
        let scan = scan.with_normals();
        Cloud {
            near: Near::new(&scan.points),
            scan,
        }
    }

    fn ways(&self) -> &[Vec3] {
        self.scan.normals.as_deref().unwrap_or_default()
    }
}

impl Onto for Cloud {
    fn at(&self, p: Vec3, way: Vec3, far: f64) -> Option<(f64, Vec3)> {
        let (_, i) = self.near.first(p, far)?;
        let n = self.ways()[i as usize];
        (n.dot(way) > 0.5).then(|| ((p - self.scan.points[i as usize]).dot(n), n))
    }
}

/// The six equations' answer, by halves (Cholesky); the ways nothing holds stay put.
fn solved(mut a: [[f64; 6]; 6], b: [f64; 6]) -> [f64; 6] {
    let most = (0..6).map(|k| a[k][k]).fold(0.0, f64::max);
    for (k, row) in a.iter_mut().enumerate() {
        row[k] += 1e-9 * most + 1e-300;
    }
    let mut l = [[0.0f64; 6]; 6];
    for i in 0..6 {
        for j in 0..=i {
            let s: f64 = (0..j).map(|k| l[i][k] * l[j][k]).sum();
            l[i][j] = match i == j {
                true => (a[i][i] - s).max(1e-300).sqrt(),
                false => (a[i][j] - s) / l[j][j],
            };
        }
    }
    let mut y = [0.0; 6];
    for i in 0..6 {
        y[i] = (b[i] - (0..i).map(|k| l[i][k] * y[k]).sum::<f64>()) / l[i][i];
    }
    let mut x = [0.0; 6];
    for i in (0..6).rev() {
        x[i] = (y[i] - (i + 1..6).map(|k| l[k][i] * x[k]).sum::<f64>()) / l[i][i];
    }
    x
}

/// The points (with their normals) slid onto the surface from `start`: pairs farther than
/// `far` are let go, and ever nearer ones, down to `least`.
pub fn slide(
    points: &[(Vec3, Vec3)],
    onto: &dyn Onto,
    start: Place,
    far: f64,
    least: f64,
    steps: usize,
) -> Fit {
    let mut place = start;
    let mut gate = far.max(least);
    let (mid, m) = spread(points.iter().map(|p| p.0));
    let size = ((m[0][0] + m[1][1] + m[2][2]) / points.len().max(1) as f64)
        .sqrt()
        .max(1e-300);
    let meet = |place: &Place, gate: f64| -> Vec<(Vec3, f64, Vec3)> {
        (points.par_iter())
            .with_min_len(256)
            .filter_map(|(p, n)| {
                let p = place.point(*p);
                onto.at(p, place.dir(*n), gate).map(|(d, n)| (p, d, n))
            })
            .collect()
    };
    for _ in 0..steps {
        checkpoint();
        let pairs = meet(&place, gate);
        if pairs.len() < 6 {
            break;
        }
        let rms = (pairs.iter().map(|p| p.1 * p.1).sum::<f64>() / pairs.len() as f64).sqrt();
        let c = (3.0 * rms).max(1e-12 * size);
        let at = place.point(mid);
        let mut a = [[0.0; 6]; 6];
        let mut b = [0.0; 6];
        for (p, d, n) in &pairs {
            // (the farther out of the usual, the less it pulls)
            let w = (1.0 - (d / c).powi(2)).max(0.0).powi(2);
            let arm = (*p - at) * (1.0 / size);
            let m = arm.cross(*n);
            let row = [m.x, m.y, m.z, n.x, n.y, n.z];
            for i in 0..6 {
                for j in 0..6 {
                    a[i][j] += w * row[i] * row[j];
                }
                b[i] -= w * row[i] * d;
            }
        }
        let x = solved(a, b);
        let turn = Vec3::new(x[0], x[1], x[2]) * (1.0 / size);
        // (no turn of more than some degrees at once)
        let turn = turn * (0.3 / turn.length().max(0.3));
        let shift = Vec3::new(x[3], x[4], x[5]);
        place = place.then(&Place::step(at, turn, shift));
        let moved = shift.length() + turn.length() * size;
        let next = (4.0 * rms).clamp(least, gate);
        if moved < 1e-7 * size && next >= 0.99 * gate {
            break;
        }
        gate = gate.min(next.max(0.7 * gate));
    }
    let pairs = meet(&place, gate);
    let n = pairs.len().max(1) as f64;
    Fit {
        place,
        rms: (pairs.iter().map(|p| p.1 * p.1).sum::<f64>() / n).sqrt(),
        share: pairs.len() as f64 / points.len().max(1) as f64,
        next: 0.0,
        clash: 0.0,
        odd: 0.0,
        whole: false,
    }
}

const BINS: usize = 11;
type Look = [f32; 3 * BINS];

/// What the surface looks like round each point: how the normals of its neighbours turn from
/// its own, in eleven steps of three angles.
fn looks(points: &[Vec3], ways: &[Vec3], far: f64) -> Vec<Look> {
    let near = Near::new(points);
    let simple: Vec<(Look, Vec<(f64, u32)>)> = (points.par_iter().enumerate())
        .map_init(Vec::new, |got, (i, p)| {
            near.nearest(*p, 60, got);
            let own: Vec<(f64, u32)> = (got.iter().copied())
                .filter(|g| g.1 as usize != i && g.0 <= far * far && g.0 > 0.0)
                .collect();
            let mut h = [0.0f32; 3 * BINS];
            for (d, j) in &own {
                let (q, n) = (points[*j as usize], ways[*j as usize]);
                let d = (q - *p) * (1.0 / d.sqrt());
                let u = ways[i];
                let v = u.cross(d);
                let long = v.length();
                if long < 1e-9 {
                    continue;
                }
                let v = v * (1.0 / long);
                let w = u.cross(v);
                let turn = w.dot(n).atan2(u.dot(n)) / std::f64::consts::PI;
                for (k, x) in [v.dot(n), u.dot(d), turn].into_iter().enumerate() {
                    let b = ((0.5 * (x + 1.0) * BINS as f64) as usize).min(BINS - 1);
                    h[k * BINS + b] += 100.0 / own.len() as f32;
                }
            }
            (h, own)
        })
        .collect();
    (simple.par_iter())
        .map(|(own, with)| {
            let mut h = [0.0f32; 3 * BINS];
            for (d, j) in with {
                let w = 1.0 / d.sqrt() as f32;
                (h.iter_mut().zip(&simple[*j as usize].0)).for_each(|(a, b)| *a += w * b);
            }
            for k in 0..3 {
                let part = &mut h[k * BINS..(k + 1) * BINS];
                let sum: f32 = part.iter().sum::<f32>().max(1e-12);
                part.iter_mut().for_each(|v| *v *= 100.0 / sum);
            }
            std::array::from_fn(|k| h[k] + own[k])
        })
        .collect()
}

/// Numbers that look thrown, the same each time.
struct Dice(u64);

impl Dice {
    fn below(&mut self, n: usize) -> usize {
        self.0 = (self.0.wrapping_mul(6364136223846793005)).wrapping_add(1442695040888963407);
        (self.0 >> 33) as usize % n.max(1)
    }
}

/// The ways many of the normals point, the most first: the flat faces of a part.
fn peaks(ways: &[Vec3]) -> Vec<Vec3> {
    let mut left: Vec<Vec3> = ways
        .iter()
        .step_by(ways.len().div_ceil(2000))
        .copied()
        .collect();
    let least = left.len() / 60;
    let mut out = Vec::new();
    while out.len() < 10 && left.len() > least.max(3) {
        let near: Vec<usize> = (left.par_iter())
            .map(|n| left.iter().filter(|m| m.dot(*n) > 0.995).count())
            .collect();
        let best = (0..near.len()).max_by_key(|k| (near[*k], std::cmp::Reverse(*k)));
        let Some(best) = best.filter(|k| near[*k] > least) else {
            break;
        };
        let own = left.iter().filter(|m| m.dot(left[best]) > 0.995);
        let sum = own.fold(Vec3::ZERO, |s, n| s + *n);
        let mean = sum * (1.0 / sum.length());
        out.push(mean);
        left.retain(|m| m.dot(mean) < 0.97);
    }
    out
}

/// The turns that bring two flat faces of the one parallel to two of the other, those alike
/// once.
fn turns(a: &[Vec3], b: &[Vec3]) -> Vec<Place> {
    let (pa, pb) = (peaks(a), peaks(b));
    let frame = |u: Vec3, v: Vec3| {
        let w = u.cross(v);
        let w = w * (1.0 / w.length());
        [u, w, w.cross(u)]
    };
    let mut out: Vec<Place> = Vec::new();
    for (i, u) in pa.iter().enumerate() {
        for v in &pa[i + 1..] {
            let c = u.dot(*v);
            if c.abs() > 0.94 {
                continue;
            }
            for x in &pb {
                for y in &pb {
                    if (x.dot(*y) - c).abs() > 0.06 {
                        continue;
                    }
                    let p = Place::between(frame(*u, *v), frame(*x, *y), Vec3::ZERO, Vec3::ZERO);
                    let like = |o: &Place| {
                        let t: f64 = (0..3)
                            .map(|i| (0..3).map(|j| o.r[i][j] * p.r[i][j]).sum::<f64>())
                            .sum();
                        // (less than six degrees apart)
                        t > 1.0 + 2.0 * 0.9945
                    };
                    if out.len() < 120 && !out.iter().any(like) {
                        out.push(p);
                    }
                }
            }
        }
    }
    out
}

/// Where the points `a` turned by `turn` may lie on `b`: every pair of points that face one way
/// votes for the shift between them, the fewer face that way the stronger.
fn shifts(a: &[(Vec3, Vec3)], b: &[(Vec3, Vec3)], turn: &Place, cell: f64) -> Vec<Place> {
    let a: Vec<(Vec3, Vec3)> = a
        .iter()
        .map(|(p, n)| (turn.point(*p), turn.dir(*n)))
        .collect();
    let like = |all: &[(Vec3, Vec3)], n: Vec3| all.iter().filter(|o| o.1.dot(n) > 0.95).count();
    let bounds = |all: &[(Vec3, Vec3)]| Scan::around(all.iter().map(|p| p.0)).unwrap_or_default();
    let ((la, ha), (lb, hb)) = (bounds(&a), bounds(b));
    let (lo, hi) = (lb - ha, hb - la);
    let n = [hi.x - lo.x, hi.y - lo.y, hi.z - lo.z].map(|d| (d / cell) as usize + 2);
    let mut votes = vec![0.0f32; n[0] * n[1] * n[2]];
    for (p, m) in &a {
        let mine = like(&a, *m).max(1) as f64;
        for (q, o) in b {
            if m.dot(*o) < 0.95 {
                continue;
            }
            let d = (*q - *p - lo) * (1.0 / cell);
            let [i, j, k] = [d.x, d.y, d.z].map(|v| v as usize);
            votes[i + n[0] * (j + n[1] * k)] += (1.0 / mine) as f32;
        }
    }
    // (a peak may lie on the border of two cells)
    let sum = |i: usize, j: usize, k: usize| {
        let c = (0..8).map(|c| [i + (c & 1), j + (c >> 1 & 1), k + (c >> 2)]);
        c.map(|[i, j, k]| votes[i + n[0] * (j + n[1] * k)])
            .sum::<f32>()
    };
    let mut best: Vec<(f32, [usize; 3])> = Vec::new();
    for k in 0..n[2] - 1 {
        for j in 0..n[1] - 1 {
            for i in 0..n[0] - 1 {
                let v = sum(i, j, k);
                if v <= 0.0 || (best.len() == 6 && v <= best[5].0) {
                    continue;
                }
                let near =
                    |o: &[usize; 3]| [i, j, k].iter().zip(o).all(|(a, b)| a.abs_diff(*b) <= 2);
                match best.iter().position(|b| near(&b.1)) {
                    Some(x) if best[x].0 >= v => continue,
                    Some(x) => best[x] = (v, [i, j, k]),
                    None => best.push((v, [i, j, k])),
                }
                best.sort_by(|a, b| b.0.total_cmp(&a.0));
                best.truncate(6);
            }
        }
    }
    (best.into_iter())
        .map(|(_, c)| {
            let c = c.map(|v| (v as f64 + 1.0) * cell);
            Place {
                t: lo + Vec3::new(c[0], c[1], c[2]),
                ..*turn
            }
        })
        .collect()
}

/// A few hundred to some thousand points of a scan, evenly, with normals.
fn few(scan: &Scan, step: f64) -> (Vec<Vec3>, Vec<Vec3>) {
    let s = scan.thinned(step).with_normals();
    let n = s.normals.unwrap_or_default();
    (s.points, n)
}

/// Where `scan` lies on `part`, without a first guess: `part` is the other scan, or points on
/// the faces of a part, and may be larger than what the scan shows of it. Whether it can be
/// trusted says [`Fit::sure`].
///
/// `clash` says of a place how much of the one would have been in the way of what the scanner
/// saw of the other there (see [`super::view::View`]), 0 to 1. `whole` says that `part` is the
/// whole surface of a part, which the scanned one need not be exactly like.
pub fn find(
    scan: &Scan,
    part: &Scan,
    whole: bool,
    clash: &(dyn Fn(&Place) -> f64 + Sync),
) -> Option<Fit> {
    let long = |s: &Scan| s.bounds().map_or(0.0, |(lo, hi)| (hi - lo).length());
    let size = long(scan).min(long(part));
    if size <= 0.0 {
        return None;
    }
    let step = size / 45.0;
    let (a, na) = few(scan, step);
    let (b, nb) = few(part, step);
    if a.len() < 10 || b.len() < 10 {
        return None;
    }
    checkpoint();
    let mut starts = vec![Place::default()];
    // the axes of the two, each way round
    let (ma, sa) = spread(a.iter().copied());
    let (mb, sb) = spread(b.iter().copied());
    let right = |v: [Vec3; 3]| [v[0], v[1], v[0].cross(v[1])];
    let (va, vb) = (right(axes(sa).0), right(axes(sb).0));
    for [i, j, k] in [
        [0, 1, 2],
        [1, 0, 2],
        [0, 2, 1],
        [2, 1, 0],
        [1, 2, 0],
        [2, 0, 1],
    ] {
        for c in 0..4 {
            let s = [1.0 - 2.0 * (c & 1) as f64, 1.0 - 2.0 * (c >> 1) as f64];
            let to = right([vb[i] * s[0], vb[j] * s[1], vb[k]]);
            starts.push(Place::between(va, to, ma, mb));
        }
    }
    let axes_end = starts.len();
    // the places that look alike
    let (la, lb) = (looks(&a, &na, 5.0 * step), looks(&b, &nb, 5.0 * step));
    checkpoint();
    let apart = |x: &Look, y: &Look| x.iter().zip(y).map(|(a, b)| (a - b) * (a - b)).sum::<f32>();
    // (the three most alike of each; and those that are most alike both ways)
    let best = |x: &Look, of: &[Look]| {
        let mut out = [(f32::INFINITY, 0u32); 3];
        for (y, i) in of.iter().zip(0..) {
            let d = apart(x, y);
            if d < out[2].0 {
                out[2] = (d, i);
                out.sort_by(|a, b| a.0.total_cmp(&b.0));
            }
        }
        out.map(|o| o.1 as usize)
    };
    let to: Vec<[usize; 3]> = la.par_iter().map(|x| best(x, &lb)).collect();
    let back: Vec<[usize; 3]> = lb.par_iter().map(|x| best(x, &la)).collect();
    let all: Vec<(usize, usize)> = (to.iter().enumerate())
        .flat_map(|(i, j)| j.map(|j| (i, j)))
        .collect();
    let both: Vec<(usize, usize)> = (all.iter().copied())
        .filter(|(i, j)| back[*j].contains(i))
        .collect();
    checkpoint();
    let mut found: Vec<(usize, Place)> = (0..96u64)
        .into_par_iter()
        .filter_map(|run| {
            let mut dice = Dice(run * 7919 + 13);
            let pairs = if run % 2 == 0 && both.len() >= 30 {
                &both
            } else {
                &all
            };
            let mut best: Option<(usize, Place)> = None;
            for _ in 0..3000 {
                let t: [(usize, usize); 3] =
                    std::array::from_fn(|_| pairs[dice.below(pairs.len())]);
                let side = |v: &[Vec3], of: fn(&(usize, usize)) -> usize| {
                    let p = t.each_ref().map(|t| v[of(t)]);
                    [p[1] - p[0], p[2] - p[1], p[0] - p[2]].map(|d| d.length())
                };
                let (x, y) = (side(&a, |t| t.0), side(&b, |t| t.1));
                let like = x
                    .iter()
                    .zip(y)
                    .all(|(x, y)| (x - y).abs() < 1.5 * step && *x > 5.0 * step);
                if !like {
                    continue;
                }
                let of =
                    |v: &[Vec3], of: fn(&(usize, usize)) -> usize| t.each_ref().map(|t| v[of(t)]);
                let Some(place) = Place::of_pairs(&of(&a, |t| t.0), &of(&b, |t| t.1)) else {
                    continue;
                };
                if (t.iter()).any(|(i, j)| place.dir(na[*i]).dot(nb[*j]) < 0.8) {
                    continue;
                }
                let n = (pairs.iter())
                    .filter(|(i, j)| (place.point(a[*i]) - b[*j]).length() < 2.0 * step)
                    .count();
                if best.as_ref().is_none_or(|b| n > b.0) {
                    best = Some((n, place));
                }
            }
            best
        })
        .collect();
    found.sort_by_key(|f| std::cmp::Reverse(f.0));
    starts.extend(found.into_iter().take(40).map(|f| f.1));
    checkpoint();
    // each tried, first roughly, the best ones well
    let onto = Cloud {
        near: Near::new(&b),
        scan: Scan {
            points: b,
            normals: Some(nb),
        },
    };
    let own: Vec<(Vec3, Vec3)> = a.into_iter().zip(na).collect();
    // flat faces on flat faces, and where they lie then
    {
        let to: Vec<(Vec3, Vec3)> = (onto.scan.points.iter().copied())
            .zip(onto.ways().iter().copied())
            .collect();
        let some = |all: &[(Vec3, Vec3)]| -> Vec<(Vec3, Vec3)> {
            all.iter()
                .step_by(all.len().div_ceil(1000))
                .copied()
                .collect()
        };
        let (x, y) = (some(&own), some(&to));
        let way = |all: &[(Vec3, Vec3)]| all.iter().map(|p| p.1).collect::<Vec<_>>();
        let quick = |p: &Place| {
            let on = |(q, n): &&(Vec3, Vec3)| onto.at(p.point(*q), p.dir(*n), 2.0 * step);
            let n = x
                .iter()
                .filter(|q| on(q).is_some_and(|d| d.0.abs() < 1.5 * step))
                .count();
            n as f64 / x.len() as f64 - 10.0 * (clash(p) - 0.02).max(0.0)
        };
        let places: Vec<Place> = (turns(&way(&own), &way(&to)).par_iter())
            .flat_map_iter(|t| shifts(&x, &y, t, 2.0 * step))
            .collect();
        checkpoint();
        let mut told: Vec<(f64, Place)> = places.par_iter().map(|p| (quick(p), *p)).collect();
        told.sort_by(|a, b| b.0.total_cmp(&a.0));
        starts.extend(told.into_iter().take(150).map(|p| p.1));
    }
    checkpoint();
    // (each place once)
    let corners: Vec<Vec3> = own
        .iter()
        .step_by(own.len().div_ceil(40))
        .map(|p| p.0)
        .collect();
    let far = |a: &Place, b: &Place| {
        let d = corners.iter().map(|p| (a.point(*p) - b.point(*p)).length());
        d.fold(0.0, f64::max)
    };
    let mut once: Vec<Place> = Vec::new();
    for s in starts {
        if once.iter().all(|o| far(o, &s) > 1.5 * step) {
            once.push(s);
        }
    }
    let starts = once;
    // (a little is in the way where the scans are rough)
    let against = |f: &Fit| 20.0 * (f.clash - 0.01).max(0.0);
    let good = |f: &Fit| f.share - 0.3 * f.rms / step - against(f);
    let judged = |f: Fit| Fit {
        clash: clash(&f.place),
        ..f
    };
    // (with few points first)
    let fewer: Vec<(Vec3, Vec3)> = (own.iter())
        .step_by((own.len() / 1500).max(1))
        .copied()
        .collect();
    let mut tried: Vec<Fit> = (starts.par_iter().enumerate())
        .map(|(k, s)| {
            let far = if k < axes_end { 6.0 } else { 3.0 };
            judged(slide(&fewer, &onto, *s, far * step, 1.5 * step, 20))
        })
        .collect();
    tried.sort_by(|a, b| good(b).total_cmp(&good(a)));
    tried.truncate(60);
    checkpoint();
    let mut tried: Vec<Fit> = (tried.par_iter())
        .map(|f| judged(slide(&own, &onto, f.place, 1.5 * step, 1.5 * step, 15)))
        .collect();
    tried.sort_by(|a, b| good(b).total_cmp(&good(a)));
    // the best ones looked at closely: a part that is almost the same turned round differs in
    // small things only, and a wrong place shows in points that lie close by but not on
    let mut left: Vec<Fit> = Vec::new();
    for f in tried.iter().take_while(|f| good(f) > 0.05) {
        if left.len() < 12 && left.iter().all(|o| far(&f.place, &o.place) > 1.5 * step) {
            left.push(*f);
        }
    }
    let gap = |s: &Scan| clean::spacing(&Near::new(&s.points), &s.points);
    let space = gap(scan).max(gap(part));
    let fine = Cloud::new(part);
    let some = scan.clone().with_normals();
    let every = some.points.len().div_ceil(8000).max(1);
    let own: Vec<(Vec3, Vec3)> = (some.points.iter().copied())
        .zip(some.normals.iter().flatten().copied())
        .step_by(every)
        .collect();
    let closely = |f: &Fit, every: usize, times: usize| {
        checkpoint();
        let own: Vec<(Vec3, Vec3)> = own.iter().step_by(every).copied().collect();
        let f = judged(slide(&own, &fine, f.place, 1.5 * step, 1.5 * space, times));
        Fit {
            odd: odd(&own, &fine, &f.place, space),
            ..f
        }
    };
    // (few points tell which are far from it)
    let few = |f: &Fit| closely(f, 4, 25);
    let mut close: Vec<Fit> = left.iter().map(few).collect();
    let can = |f: &Fit| whole || (f.odd < 0.02 && f.clash < 0.02);
    let most = close.iter().filter(|f| can(f)).map(|f| f.share);
    let most = most.fold(0.0, f64::max);
    close.retain(|f| can(f) && f.share > 0.5 * most);
    let mut close: Vec<Fit> = close.iter().map(|f| closely(f, 1, 25)).collect();
    let well = |f: &Fit| match whole {
        true => f.share - 3.0 * f.odd,
        false => f.share + if f.fits() { 1.0 } else { 0.0 },
    };
    close.sort_by(|a, b| well(b).total_cmp(&well(a)));
    let first = *close.first()?;
    // (one beside it too: then it may be slid along)
    let others = close
        .iter()
        .filter(|f| far(&f.place, &first.place) > 5.0 * space);
    let next = others.filter(|f| whole || f.fits()).map(|f| f.share);
    Some(Fit {
        next: next.fold(0.0, f64::max),
        whole,
        ..first
    })
}

/// The part of the points at `place` that lie right over or under the surface, but not on it.
fn odd(own: &[(Vec3, Vec3)], onto: &Cloud, place: &Place, space: f64) -> f64 {
    let (mut near, mut off) = (0i32, 0i32);
    for (p, n) in own {
        let (p, n) = (place.point(*p), place.dir(*n));
        let Some((far, i)) = onto.near.first(p, 6.0 * space) else {
            continue;
        };
        let m = onto.ways()[i as usize];
        let d = (p - onto.scan.points[i as usize]).dot(m);
        if n.dot(m) > 0.7 && far * far - d * d < 2.0 * space * space {
            near += 1;
            off += i32::from(d.abs() > space);
        }
    }
    f64::from(off) / f64::from(near.max(1))
}

/// `scan` brought onto the surface from `start`, as well as its points allow: twenty thousand
/// of them are used.
pub fn settle(scan: &Scan, onto: &dyn Onto, start: Place, far: f64, least: f64) -> Fit {
    let scan = match scan.points.len() > 20_000 {
        true => {
            let step = clean::spacing(&Near::new(&scan.points), &scan.points);
            scan.thinned(step * (scan.points.len() as f64 / 20_000.0).sqrt() * 1.2)
        }
        false => scan.clone(),
    };
    let scan = scan.with_normals();
    let ways = scan.normals.unwrap_or_default();
    // (at an edge the way out is a mean of two faces, and pulls aside)
    let near = Near::new(&scan.points);
    let even: Vec<bool> = (scan.points.par_iter().zip(&ways))
        .map_init(Vec::new, |got, (p, n)| {
            near.nearest(*p, 9, got);
            got.iter().all(|g| ways[g.1 as usize].dot(*n) > 0.95)
        })
        .collect();
    let all = scan.points.iter().copied().zip(ways.iter().copied());
    let flat: Vec<(Vec3, Vec3)> = (all.clone().zip(&even))
        .filter_map(|(p, e)| e.then_some(p))
        .collect();
    let all: Vec<(Vec3, Vec3)> = all.collect();
    if flat.len() < all.len() / 4 {
        return slide(&all, onto, start, far, least, 80);
    }
    let fit = slide(&flat, onto, start, far, least, 80);
    Fit {
        place: fit.place,
        ..slide(&all, onto, fit.place, least, least, 0)
    }
}
