//! Cluster merging for the constructive start (the reduction of Fudos and Hoffmann 1997, as
//! solidcraft's `crates/sketch/src/decompose.rs`, MIT or Apache-2.0, does it; much reduced:
//! distances between points only).
//!
//! Propagation ([`crate::construct`]) places a point once two of its constraints pin it down
//! relative to points already placed. A rigid structure in which no point has two placed
//! neighbours (a triangle hung between two fixed points by three single bars) is never
//! reached that way, though square roots alone solve it. Here:
//!
//! - a **cluster** is a set of points whose relative positions are known, in the cluster's
//!   own frame. Each distance between two points starts as a two-point cluster; the points
//!   placed so far are the *ground*, in the sketch's frame;
//! - three clusters that pairwise share one point know the three distances between the shared
//!   points: that triangle is built (circle ∩ circle, on the side its points were before the
//!   solve) and the three move onto it rigidly, becoming one;
//! - a cluster sharing two points (or more, at consistent distances) with another moves onto
//!   it rigidly;
//! - a cluster is never reflected when it moves (it was built the way its points turned).
//!
//! What joins the ground is placed, and propagation goes on from there. Coincident points are
//! one point here. Clusters that never reach the ground are left to the numerical solve.

use crate::{Constraint as K, Pt, Sketch};
use std::collections::BTreeMap;

type P = [f64; 2];

/// More starting clusters than this and nothing is tried (the merge search is cubic).
const MAX_CLUSTERS: usize = 400;
/// Bound on the pair and triple tests of one call (a sketch dragged solves on every frame):
/// what has joined the ground by then is placed, the rest left to the numerical solve.
const MAX_WORK: usize = 3_000_000;

#[derive(Clone, Debug)]
struct Cluster {
    /// Point (its representative) to position in the cluster's frame.
    at: BTreeMap<usize, P>,
    ground: bool,
}

fn sub(a: P, b: P) -> P {
    [a[0] - b[0], a[1] - b[1]]
}

fn norm(a: P) -> f64 {
    a[0].hypot(a[1])
}

fn cross(a: P, b: P) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}

/// The rigid motion (rotation and translation, never a reflection) taking `a0`, `a1` onto
/// `b0`, `b1`, if their lengths agree within `tol`.
fn motion(a0: P, a1: P, b0: P, b1: P, tol: f64) -> Option<impl Fn(P) -> P> {
    let (da, db) = (sub(a1, a0), sub(b1, b0));
    let (la, lb) = (norm(da), norm(db));
    if la < tol || (la - lb).abs() > tol {
        return None;
    }
    let (c, s) = (
        (da[0] * db[0] + da[1] * db[1]) / (la * lb),
        cross(da, db) / (la * lb),
    );
    Some(move |p: P| {
        let q = sub(p, a0);
        [b0[0] + c * q[0] - s * q[1], b0[1] + s * q[0] + c * q[1]]
    })
}

/// The point `da` from `a` and `db` from `b` on the side `side` gives (the sign of the cross
/// product of `b - a` and it), if the two circles cross clearly and the side is told.
fn apex(a: P, b: P, da: f64, db: f64, side: f64) -> Option<P> {
    let d = sub(b, a);
    let l = norm(d);
    if l <= 0.0 {
        return None;
    }
    let along = (da * da - db * db + l * l) / (2.0 * l);
    let h2 = da * da - along * along;
    // near-tangent circles pin nothing down well; an unknown side is not guessed
    if h2 < (1e-6 * l) * (1e-6 * l) || side.abs() < 1e-12 * l * l {
        return None;
    }
    let (u, w) = ([d[0] / l, d[1] / l], [-d[1] / l, d[0] / l]);
    let h = h2.sqrt() * side.signum();
    Some([
        a[0] + u[0] * along + w[0] * h,
        a[1] + u[1] * along + w[1] * h,
    ])
}

/// Union-find root of `i`.
fn root(up: &mut [usize], mut i: usize) -> usize {
    while up[i] != i {
        up[i] = up[up[i]];
        i = up[i];
    }
    i
}

/// Points that cluster merging pins down relative to those `placed` (in the sketch's frame),
/// each with where it goes; `old` holds where every point was before the solve.
pub(crate) fn place(s: &Sketch, placed: &[Option<P>], old: &[P]) -> Vec<(usize, P)> {
    let n = placed.len();
    let size = old
        .iter()
        .flat_map(|p| p.iter())
        .fold(0.0f64, |m, v| m.max(v.abs()))
        .max(1.0);
    let tol = 1e-9 * size;
    // coincident points are one
    let mut up: Vec<usize> = (0..n).collect();
    for c in &s.constraints {
        if let K::Coincident(a, b) = *c {
            if a.0 < n && b.0 < n {
                let (ra, rb) = (root(&mut up, a.0), root(&mut up, b.0));
                if ra != rb {
                    up[ra.max(rb)] = ra.min(rb);
                }
            }
        }
    }
    let rep: Vec<usize> = (0..n).map(|i| root(&mut up, i)).collect();
    let mut ground: BTreeMap<usize, P> = BTreeMap::new();
    for i in 0..n {
        if let Some(p) = placed[i] {
            ground.insert(rep[i], p);
        }
    }
    let mut clusters: Vec<Cluster> = vec![Cluster {
        at: ground.clone(),
        ground: true,
    }];
    for c in &s.constraints {
        if let K::Distance(Pt(a), Pt(b), d) = *c {
            if a >= n || b >= n || d.is_nan() || d <= tol {
                continue;
            }
            let (a, b) = (rep[a], rep[b]);
            if a == b || (ground.contains_key(&a) && ground.contains_key(&b)) {
                continue;
            }
            clusters.push(Cluster {
                at: BTreeMap::from([(a, [0.0, 0.0]), (b, [d, 0.0])]),
                ground: false,
            });
        }
    }
    if clusters.len() < 3 || clusters.len() > MAX_CLUSTERS {
        return Vec::new();
    }
    // where each representative was
    let was = |i: usize| old[i];
    let mut work = 0usize;
    'merging: loop {
        let mut merged = false;
        // a cluster sharing two points with another moves onto it
        'pairs: for i in 0..clusters.len() {
            for j in 0..clusters.len() {
                work += 1;
                if work > MAX_WORK {
                    break 'merging;
                }
                if i == j || clusters[j].ground {
                    continue;
                }
                let shared: Vec<usize> = clusters[j]
                    .at
                    .keys()
                    .copied()
                    .filter(|k| clusters[i].at.contains_key(k))
                    .collect();
                if shared.len() < 2 {
                    continue;
                }
                let (k0, k1) = (shared[0], shared[1]);
                let (ci, cj) = (&clusters[i], &clusters[j]);
                let Some(m) = motion(cj.at[&k0], cj.at[&k1], ci.at[&k0], ci.at[&k1], tol * 1e3)
                else {
                    continue;
                };
                let moved: Vec<(usize, P)> = cj.at.iter().map(|(&k, &p)| (k, m(p))).collect();
                // the other shared points must land where the cluster has them
                if moved
                    .iter()
                    .any(|(k, p)| ci.at.get(k).is_some_and(|q| norm(sub(*p, *q)) > tol * 1e3))
                {
                    continue;
                }
                for (k, p) in moved {
                    clusters[i].at.entry(k).or_insert(p);
                }
                clusters.remove(j);
                merged = true;
                break 'pairs;
            }
        }
        if merged {
            continue;
        }
        // three clusters pairwise sharing one point: their triangle
        let m = clusters.len();
        'triples: for i in 0..m {
            for j in i + 1..m {
                let one = |a: &Cluster, b: &Cluster| -> Option<usize> {
                    let mut it = a.at.keys().filter(|k| b.at.contains_key(k));
                    let first = *it.next()?;
                    it.next().is_none().then_some(first)
                };
                let Some(p) = one(&clusters[i], &clusters[j]) else {
                    continue;
                };
                for k in j + 1..m {
                    work += 1;
                    if work > MAX_WORK {
                        break 'merging;
                    }
                    let (Some(q), Some(r)) = (
                        one(&clusters[j], &clusters[k]),
                        one(&clusters[k], &clusters[i]),
                    ) else {
                        continue;
                    };
                    if p == q || q == r || r == p {
                        continue;
                    }
                    // the sides: p–r in i, p–q in j, q–r in k
                    let (ci, cj, ck) = (&clusters[i], &clusters[j], &clusters[k]);
                    let pr = norm(sub(ci.at[&p], ci.at[&r]));
                    let pq = norm(sub(cj.at[&p], cj.at[&q]));
                    let qr = norm(sub(ck.at[&q], ck.at[&r]));
                    if pr < tol || pq < tol || qr < tol {
                        continue;
                    }
                    // built in the frame of the cluster holding two corners (the ground if it is
                    // one); the third corner on the side it was before the solve
                    let (base, b1, b2) = if cj.ground {
                        (j, k, i)
                    } else if ck.ground {
                        (k, i, j)
                    } else {
                        (i, j, k)
                    };
                    // the base's two corners, the third, and its distances from them
                    let (x0, x1, y, d0, d1) = match base {
                        b if b == i => (p, r, q, pq, qr),
                        b if b == j => (p, q, r, pr, qr),
                        _ => (q, r, p, pq, pr),
                    };
                    let bc = &clusters[base];
                    let (a0, a1) = (bc.at[&x0], bc.at[&x1]);
                    let side = cross(sub(was(x1), was(x0)), sub(was(y), was(x0)));
                    let Some(apex) = apex(a0, a1, d0, d1, side) else {
                        continue;
                    };
                    let corners: BTreeMap<usize, P> =
                        BTreeMap::from([(x0, a0), (x1, a1), (y, apex)]);
                    // the other two clusters move onto their sides of the triangle
                    let mut joined = clusters[base].at.clone();
                    let mut ok = true;
                    for other in [b1, b2] {
                        let c = &clusters[other];
                        let two: Vec<usize> =
                            c.at.keys()
                                .copied()
                                .filter(|x| corners.contains_key(x))
                                .collect();
                        let Some(mv) = (two.len() == 2)
                            .then(|| {
                                motion(
                                    c.at[&two[0]],
                                    c.at[&two[1]],
                                    corners[&two[0]],
                                    corners[&two[1]],
                                    tol * 1e3,
                                )
                            })
                            .flatten()
                        else {
                            ok = false;
                            break;
                        };
                        for (&x, &pt) in &c.at {
                            let to = mv(pt);
                            if let Some(have) = joined.get(&x) {
                                if norm(sub(*have, to)) > tol * 1e3 {
                                    ok = false;
                                }
                            } else {
                                joined.insert(x, to);
                            }
                        }
                    }
                    if !ok {
                        continue;
                    }
                    let ground = clusters[base].ground;
                    let mut keep: Vec<Cluster> = clusters
                        .iter()
                        .enumerate()
                        .filter(|(x, _)| ![i, j, k].contains(x))
                        .map(|(_, c)| c.clone())
                        .collect();
                    keep.insert(0, Cluster { at: joined, ground });
                    clusters = keep;
                    merged = true;
                    break 'triples;
                }
            }
        }
        if !merged {
            break;
        }
    }
    // what joined the ground
    let Some(g) = clusters.iter().find(|c| c.ground) else {
        return Vec::new();
    };
    (0..n)
        .filter(|&i| placed[i].is_none())
        .filter_map(|i| g.at.get(&rep[i]).map(|p| (i, *p)))
        .collect()
}
