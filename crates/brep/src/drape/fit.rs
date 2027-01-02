//! The points of a cage moved until its surface lies on what was measured: least squares over
//! the distances square to the surface, with a little evenness of the net beside them.

use crate::subd::{Cage, Mixed};
use nurbix_mesh::tree::Tree;
use nurbix_mesh::TriMesh;
use nurbix_nurbs::{work::checkpoint, Vec3};
use rayon::prelude::*;

/// Shares of the cage's points, by their numbers.
#[derive(Clone, Debug)]
struct Shares(Vec<(u32, f64)>);

impl std::ops::Add for Shares {
    type Output = Shares;
    fn add(self, o: Shares) -> Shares {
        if self.0.is_empty() {
            return o;
        }
        let mut out = Vec::with_capacity(self.0.len() + o.0.len());
        let (mut a, mut b) = (self.0.into_iter().peekable(), o.0.into_iter().peekable());
        loop {
            match (a.peek(), b.peek()) {
                (Some(x), Some(y)) if x.0 == y.0 => {
                    out.push((x.0, x.1 + y.1));
                    a.next();
                    b.next();
                }
                (Some(x), Some(y)) => out.extend(if x.0 < y.0 { a.next() } else { b.next() }),
                (Some(_), None) => out.extend(a.by_ref()),
                (None, Some(_)) => out.extend(b.by_ref()),
                (None, None) => return Shares(out),
            }
        }
    }
}

impl std::ops::Mul<f64> for Shares {
    type Output = Shares;
    fn mul(mut self, by: f64) -> Shares {
        self.0.iter_mut().for_each(|s| s.1 *= by);
        self
    }
}

impl Mixed for Shares {
    const NONE: Shares = Shares(Vec::new());
}

/// What was measured: a point, and the way the surface faces there.
pub(super) struct Seen {
    pub at: Vec3,
    pub n: Vec3,
}

/// A piece of a sharp line: a point of it, and the way it goes there.
pub(super) struct Edge {
    pub at: Vec3,
    pub way: Vec3,
}

/// All a surface is laid on.
pub(super) struct Scan {
    pub seen: Vec<Seen>,
    pub edges: Vec<Edge>,
}

/// How the surface of a cage is asked for, whatever its points.
struct Surface {
    shares: Vec<Shares>,
    triangles: Vec<[u32; 3]>,
    smooth: Vec<bool>,
    sharp: Vec<[u32; 2]>,
}

/// Where a point of a sharp line is on those of the surface.
#[derive(Clone, Copy)]
struct Hold {
    of: [u32; 2],
    by: [f64; 2],
    way: Vec3,
    off: Vec3,
}

/// Where a measured point is on the surface: the corners round it and their shares, the way
/// the surface faces there, how far it stands over the flat triangle, and how far off it is.
#[derive(Clone, Copy)]
struct Foot {
    of: [u32; 3],
    by: [f64; 3],
    n: Vec3,
    off: f64,
    weight: f64,
}

impl Surface {
    fn new(cage: &Cage, times: usize) -> Result<Surface, String> {
        let each: Vec<Shares> = (0..cage.points.len() as u32)
            .map(|p| Shares(vec![(p, 1.0)]))
            .collect();
        let s = cage.spread(&each, times)?;
        let triangles = s
            .faces
            .iter()
            .flat_map(|c| [[c[0], c[1], c[2]], [c[0], c[2], c[3]]])
            .collect();
        Ok(Surface {
            shares: s.points,
            triangles,
            smooth: s.smooth,
            sharp: s.sharp,
        })
    }

    fn points(&self, of: &[Vec3]) -> Vec<Vec3> {
        (self.shares.par_iter())
            .map(|s| {
                s.0.iter()
                    .fold(Vec3::ZERO, |a, (p, w)| a + of[*p as usize] * *w)
            })
            .collect()
    }

    /// The feet of the points of sharp lines on the surface's own.
    fn holds(&self, of: &[Vec3], edges: &[Edge], reach: f64) -> Vec<Hold> {
        if edges.is_empty() || self.sharp.is_empty() {
            return Vec::new();
        }
        let v = self.points(of);
        // (as triangles without a width, for the tree)
        let mesh = TriMesh {
            triangles: self.sharp.iter().map(|[a, b]| [*a, *b, *b]).collect(),
            vertices: v,
            ..Default::default()
        };
        let v = &mesh.vertices;
        let tree = Tree::new(&mesh);
        (edges.par_iter())
            .filter_map(|e| {
                let near = tree.near(e.at, 0.2 * reach, reach);
                near.iter().find_map(|(_, t, q)| {
                    let [a, b] = self.sharp[*t];
                    let d = v[b as usize] - v[a as usize];
                    let long = d.length().max(1e-300);
                    if (d * (1.0 / long)).dot(e.way).abs() < 0.7 {
                        return None;
                    }
                    let t = ((*q - v[a as usize]).dot(d) / (long * long)).clamp(0.0, 1.0);
                    let off = e.at - *q;
                    Some(Hold {
                        of: [a, b],
                        by: [1.0 - t, t],
                        way: e.way,
                        off: off - e.way * off.dot(e.way),
                    })
                })
            })
            .collect()
    }

    /// The feet of all measured points, those within `reach`.
    fn feet(&self, of: &[Vec3], seen: &[Seen], reach: f64) -> Vec<Option<Foot>> {
        let mesh = TriMesh {
            vertices: self.points(of),
            triangles: self.triangles.clone(),
            ..Default::default()
        };
        let v = &mesh.vertices;
        let mut n = vec![Vec3::ZERO; v.len()];
        let mut own = Vec::with_capacity(mesh.triangles.len());
        for t in &mesh.triangles {
            let [a, b, c] = t.map(|i| v[i as usize]);
            let a = (b - a).cross(c - a);
            own.push(a);
            t.iter().for_each(|i| n[*i as usize] += a);
        }
        let unit = |v: Vec3| v * (1.0 / v.length().max(1e-300));
        let tree = Tree::new(&mesh);
        (seen.par_iter())
            .map(|s| {
                let near = tree.near(s.at, 0.0, reach);
                let (_, t, q) = *near.first()?;
                let of = mesh.triangles[t];
                let [a, b, c] = of.map(|i| v[i as usize]);
                let flat = own[t];
                let all = flat.dot(flat).max(1e-300);
                let by = [
                    (c - b).cross(q - b).dot(flat) / all,
                    (a - c).cross(q - c).dot(flat) / all,
                    (b - a).cross(q - a).dot(flat) / all,
                ];
                let flat = unit(flat);
                let on = [0, 1, 2].map(|k| {
                    let i = of[k] as usize;
                    match self.smooth[i] {
                        true => unit(n[i]),
                        false => flat,
                    }
                });
                let way = unit((0..3).fold(Vec3::ZERO, |s, k| s + on[k] * by[k]));
                // (the surface bulges over its triangle as its ways at the corners tell)
                let p = [a, b, c];
                let rise: f64 = (0..3)
                    .map(|k| {
                        let l = (k + 1) % 3;
                        by[k] * by[l] * 0.5 * (p[l] - p[k]).dot(on[l] - on[k])
                    })
                    .sum();
                let off = (s.at - q).dot(way) - rise;
                let faces = way.dot(s.n);
                Some(Foot {
                    of,
                    by,
                    n: way,
                    off,
                    weight: if faces > 0.5 { 1.0 } else { 0.0 },
                })
            })
            .collect()
    }
}

/// `r` by the inverse of the symmetric matrix `w` (its diagonal, then xy, yz, zx).
fn divided(w: &[f64; 6], r: Vec3) -> Vec3 {
    let [x, y, z, xy, yz, zx] = *w;
    let (a, b, c) = (
        Vec3::new(x, xy, zx),
        Vec3::new(xy, y, yz),
        Vec3::new(zx, yz, z),
    );
    let det = a.dot(b.cross(c));
    if det.abs() <= 1e-18 * (x + y + z).powi(3) {
        return r * (3.0 / (x + y + z).max(1e-300));
    }
    (b.cross(c) * r.x + c.cross(a) * r.y + a.cross(b) * r.z) * (1.0 / det)
}

/// The points round each point of the cage, and their shares in the middle of them.
fn beside(cage: &Cage) -> Vec<Shares> {
    let mut of: Vec<Vec<u32>> = vec![Vec::new(); cage.points.len()];
    for c in &cage.faces {
        for k in 0..c.len() {
            let (a, b) = (c[k], c[(k + 1) % c.len()]);
            for (p, q) in [(a, b), (b, a)] {
                if !of[p as usize].contains(&q) {
                    of[p as usize].push(q);
                }
            }
        }
    }
    of.into_iter()
        .enumerate()
        .map(|(p, mut round)| {
            round.sort_unstable();
            let each = 1.0 / round.len().max(1) as f64;
            let mid = Shares(round.into_iter().map(|q| (q, each)).collect());
            mid + Shares(vec![(p as u32, -1.0)])
        })
        .collect()
}

/// How far the measured points lie from the surface: root mean square, ninety-five of a
/// hundred at most, and the farthest.
pub(super) fn off(cage: &Cage, scan: &Scan, times: usize) -> Result<[f64; 3], String> {
    let s = Surface::new(cage, times)?;
    let feet = s.feet(&cage.points, &scan.seen, f64::MAX);
    let mut all: Vec<f64> = feet.iter().flatten().map(|f| f.off.abs()).collect();
    all.sort_by(f64::total_cmp);
    let n = all.len().max(1);
    let rms = (all.iter().map(|d| d * d).sum::<f64>() / n as f64).sqrt();
    let at = |f: f64| {
        let i = ((n as f64 * f) as usize).min(n - 1);
        all.get(i).copied().unwrap_or(0.0)
    };
    Ok([rms, at(0.95), at(1.0)])
}

/// The cage's points moved until its surface lies on the points seen.
pub(super) fn fitted(
    cage: &mut Cage,
    scan: &Scan,
    times: usize,
    even: f64,
    turns: usize,
) -> Result<(), String> {
    let s = Surface::new(cage, times)?;
    let round = beside(cage);
    let reach = 4.0 * cage.mean_edge();
    let count = cage.points.len();
    // what each point of the cage has a share in, of the surface and of the evenness
    let turned = |of: &[Shares]| {
        let mut out: Vec<Vec<(u32, f64)>> = vec![Vec::new(); count];
        for (k, s) in of.iter().enumerate() {
            s.0.iter()
                .for_each(|(p, w)| out[*p as usize].push((k as u32, *w)));
        }
        out
    };
    let (fine_of, round_of) = (turned(&s.shares), turned(&round));
    let corners: Vec<(usize, Vec3)> = (cage.corners.iter())
        .map(|p| (*p as usize, cage.points[*p as usize]))
        .collect();
    let mut best = (f64::MAX, cage.points.clone());
    for turn in 0..=turns {
        checkpoint();
        let at = cage.points.clone();
        let feet = s.feet(&at, &scan.seen, reach);
        let holds = s.holds(&at, &scan.edges, reach);
        let all: f64 = feet.iter().flatten().map(|f| f.weight).sum();
        if all < 10.0 {
            return Err("the surface could not be laid over the scan".into());
        }
        let off: f64 = (feet.iter().flatten())
            .map(|f| f.weight * f.off * f.off)
            .sum::<f64>()
            / all;
        let goes_on = off < 0.98 * best.0;
        if off < best.0 {
            best = (off, at.clone());
        }
        if !goes_on || turn == turns {
            break;
        }
        // (evenness, weighed against as many points as each of the cage's has)
        let share = all / count as f64;
        let (along, over) = (0.03 * share, even * share);
        // (a stretch of a sharp line counts as much as the points about a point of the cage)
        let lines = cage.sharp.len().max(1) as f64 * share / holds.len().max(1) as f64;
        // the way the cage faces at its points
        let mut n = vec![Vec3::ZERO; count];
        for c in &cage.faces {
            let m = c.len();
            for k in 0..m {
                let [a, b, d] = [c[(k + m - 1) % m], c[k], c[(k + 1) % m]].map(|p| at[p as usize]);
                n[c[k] as usize] += (d - b).cross(a - b);
            }
        }
        n.iter_mut()
            .for_each(|n| *n = *n * (1.0 / n.length().max(1e-300)));
        // what a change `d` of the points does to everything squared, and back
        let even_of = |d: &[Vec3]| -> Vec<Vec3> {
            (round.iter().zip(&n))
                .map(|(r, n)| {
                    let l =
                        r.0.iter()
                            .fold(Vec3::ZERO, |a, (p, w)| a + d[*p as usize] * *w);
                    let up = *n * l.dot(*n);
                    (l - up) * along + up * over
                })
                .collect()
        };
        let back = |fine: &[Vec3], evens: &[Vec3]| -> Vec<Vec3> {
            (fine_of.par_iter().zip(&round_of))
                .map(|(f, r)| {
                    let sum = |l: &[(u32, f64)], of: &[Vec3]| {
                        (l.iter()).fold(Vec3::ZERO, |a, (k, w)| a + of[*k as usize] * *w)
                    };
                    sum(f, fine) + sum(r, evens)
                })
                .collect()
        };
        let normal = |d: &[Vec3]| -> Vec<Vec3> {
            let fine = s.points(d);
            let mut up = vec![Vec3::ZERO; fine.len()];
            for f in feet.iter().flatten() {
                let on = (0..3).fold(0.0, |a, k| a + fine[f.of[k] as usize].dot(f.n) * f.by[k]);
                for k in 0..3 {
                    up[f.of[k] as usize] += f.n * (f.weight * on * f.by[k]);
                }
            }
            for h in &holds {
                let on = fine[h.of[0] as usize] * h.by[0] + fine[h.of[1] as usize] * h.by[1];
                let on = (on - h.way * on.dot(h.way)) * lines;
                up[h.of[0] as usize] += on * h.by[0];
                up[h.of[1] as usize] += on * h.by[1];
            }
            let mut out = back(&up, &even_of(d));
            for (p, _) in &corners {
                out[*p] += d[*p] * (10.0 * share);
            }
            out
        };
        let mut up = vec![Vec3::ZERO; s.shares.len()];
        for f in feet.iter().flatten() {
            for k in 0..3 {
                up[f.of[k] as usize] += f.n * (f.weight * f.off * f.by[k]);
            }
        }
        for h in &holds {
            up[h.of[0] as usize] += h.off * (lines * h.by[0]);
            up[h.of[1] as usize] += h.off * (lines * h.by[1]);
        }
        let evens: Vec<Vec3> = even_of(&at).into_iter().map(|e| e * -1.0).collect();
        let mut want = back(&up, &evens);
        for (p, to) in &corners {
            want[*p] += (*to - at[*p]) * (10.0 * share);
        }
        // what a point's own change does to itself, about: for the way down to be a short one
        let mut weigh = vec![[0.0; 6]; s.shares.len()];
        let add = |w: &mut [f64; 6], n: Vec3, by: f64| {
            for (k, v) in [
                n.x * n.x,
                n.y * n.y,
                n.z * n.z,
                n.x * n.y,
                n.y * n.z,
                n.z * n.x,
            ]
            .into_iter()
            .enumerate()
            {
                w[k] += by * v;
            }
        };
        for f in feet.iter().flatten().filter(|f| f.weight > 0.0) {
            (0..3).for_each(|k| add(&mut weigh[f.of[k] as usize], f.n, f.by[k] * f.weight));
        }
        for h in &holds {
            for k in 0..2 {
                let w = &mut weigh[h.of[k] as usize];
                (0..3).for_each(|i| w[i] += lines * h.by[k]);
                add(w, h.way, -lines * h.by[k]);
            }
        }
        let mut own: Vec<[f64; 6]> = (0..count)
            .into_par_iter()
            .map(|p| {
                let mut w = [0.0; 6];
                for (k, by) in &fine_of[p] {
                    (0..6).for_each(|i| w[i] += weigh[*k as usize][i] * by * by);
                }
                for (k, by) in &round_of[p] {
                    (0..3).for_each(|i| w[i] += along * by * by);
                    add(&mut w, n[*k as usize], (over - along) * by * by);
                }
                w
            })
            .collect();
        for (p, _) in &corners {
            (0..3).for_each(|i| own[*p][i] += 10.0 * share);
        }
        let eased = |r: &[Vec3]| -> Vec<Vec3> {
            let each = own.iter().zip(r);
            each.map(|(w, r)| divided(w, *r)).collect()
        };
        // (by conjugate gradients)
        let dot = |a: &[Vec3], b: &[Vec3]| a.iter().zip(b).map(|(a, b)| a.dot(*b)).sum::<f64>();
        let mut d = vec![Vec3::ZERO; count];
        let mut r = want;
        let mut z = eased(&r);
        let mut p = z.clone();
        let mut rz = dot(&r, &z);
        let goal = rz * 1e-4;
        for _ in 0..40 {
            if rz <= goal || rz == 0.0 {
                break;
            }
            let q = normal(&p);
            let a = rz / dot(&p, &q).max(1e-300);
            for i in 0..count {
                d[i] += p[i] * a;
                r[i] = r[i] - q[i] * a;
            }
            z = eased(&r);
            let new = dot(&r, &z);
            let b = new / rz;
            rz = new;
            for i in 0..count {
                p[i] = z[i] + p[i] * b;
            }
        }
        for (c, d) in cage.points.iter_mut().zip(&d) {
            *c += *d;
        }
    }
    cage.points = best.1;
    Ok(())
}
