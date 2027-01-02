//! The surface where a field passes its middle, cube by cube (marching cubes). The cases are
//! worked out, not listed: on each side of a cube every run of inner corners is cut off by
//! itself, whichever of the two cubes looks at it, so the surface is closed whatever the field,
//! and no edge belongs to more than two triangles.

use super::skin::{Level, ALL, B};
use crate::TriMesh;
use nurbix_nurbs::Vec3;
use rayon::prelude::*;
use std::sync::OnceLock;

/// The edges of a cube by their first corner and their way: four along each of X, Y, Z.
/// Corner `c` lies at its bits.
const EDGES: [(usize, usize); 12] = [
    (0, 0),
    (2, 0),
    (4, 0),
    (6, 0),
    (0, 1),
    (1, 1),
    (4, 1),
    (5, 1),
    (0, 2),
    (1, 2),
    (2, 2),
    (3, 2),
];

fn edge(a: usize, b: usize) -> usize {
    let (lo, way) = (a & b, (a ^ b).trailing_zeros() as usize);
    EDGES
        .iter()
        .position(|e| *e == (lo, way))
        .expect("two corners side by side")
}

/// The sides of a cube an edge lies in, as bits.
fn sides(e: usize) -> u8 {
    let (c, way) = EDGES[e];
    (0..3)
        .filter(|a| *a != way)
        .map(|a| 1 << (2 * a + (c >> a & 1)))
        .sum()
}

/// A ring of edges cut into triangles, with as few cuts that lie in a side as can be.
fn cut(ring: &[usize]) -> (usize, Vec<[u8; 3]>) {
    if ring.len() < 3 {
        return (0, Vec::new());
    }
    let last = ring.len() - 1;
    let bad = |a: usize, b: usize| usize::from(sides(ring[a]) & sides(ring[b]) != 0);
    (1..last)
        .map(|m| {
            let (mut n, mut all) = cut(&ring[..=m]);
            let (k, more) = cut(&ring[m..]);
            n += k;
            n += if m > 1 { bad(0, m) } else { 0 };
            n += if m < last - 1 { bad(m, last) } else { 0 };
            all.extend(more);
            all.push([ring[0], ring[m], ring[last]].map(|e| e as u8));
            (n, all)
        })
        .min_by_key(|(n, _)| *n)
        .expect("a ring of three at least")
}

/// The triangles of each case, by the cube's edges, seen from outside the inner corners.
fn cases() -> &'static [Vec<[u8; 3]>] {
    static ALL: OnceLock<Vec<Vec<[u8; 3]>>> = OnceLock::new();
    ALL.get_or_init(|| {
        (0..256usize)
            .map(|case| {
                let inner = |c: usize| case >> c & 1 == 1;
                let mut next = [usize::MAX; 12];
                for a in 0..3 {
                    let (u, v) = (1 << ((a + 1) % 3), 1 << ((a + 2) % 3));
                    for far in 0..2 {
                        let o = far << a;
                        // (round the side as seen from outside the cube)
                        let mut c = [o, o | u, o | u | v, o | v];
                        if far == 0 {
                            c.reverse();
                        }
                        for s in 0..4 {
                            if inner(c[s]) || !inner(c[(s + 1) % 4]) {
                                continue;
                            }
                            let mut e = s + 1;
                            while inner(c[(e + 1) % 4]) {
                                e += 1;
                            }
                            let into = edge(c[s], c[(s + 1) % 4]);
                            next[into] = edge(c[e % 4], c[(e + 1) % 4]);
                        }
                    }
                }
                let mut out = Vec::new();
                for start in 0..12 {
                    let mut ring = Vec::new();
                    let mut at = start;
                    while next[at] != usize::MAX {
                        ring.push(at);
                        at = std::mem::replace(&mut next[at], usize::MAX);
                    }
                    out.extend(cut(&ring).1);
                }
                out
            })
            .collect()
    })
}

/// Of a block: the numbers of its edges' corners, the corners, and the triangles.
type Cut = (Vec<u32>, Vec<Vec3>, Vec<[u32; 3]>);

pub(super) fn cut_cubes(level: &Level) -> TriMesh {
    const P: usize = B + 1;
    // the corners: one on each edge the field passes along, by the edge's first place
    let corners: Vec<Cut> = (0..level.blocks.len())
        .into_par_iter()
        .map(|b| {
            let own = level.blocks[b].map(|v| v as isize);
            let beside: [Option<usize>; 8] = std::array::from_fn(|c| {
                level.block([0, 1, 2].map(|k| own[k] + (c >> k & 1) as isize))
            });
            let mut v = [f32::NAN; P * P * P];
            for (c, other) in beside.iter().enumerate() {
                let Some(other) = other else { continue };
                let run = |k: usize| if c >> k & 1 == 1 { B..P } else { 0..B };
                for k in run(2) {
                    for j in run(1) {
                        for i in run(0) {
                            v[i + P * (j + P * k)] =
                                level.f[*other][i % B + B * (j % B + B * (k % B))];
                        }
                    }
                }
            }
            if v.iter().all(|v| *v > 0.0 || v.is_nan()) || !v.iter().any(|v| *v > 0.0) {
                return (Vec::new(), Vec::new(), Vec::new());
            }
            let step = [1, P, P * P];
            let mut names = vec![u32::MAX; 3 * ALL];
            let mut points = Vec::new();
            let mut tris = Vec::new();
            for k in 0..B {
                for j in 0..B {
                    for i in 0..B {
                        let at = i + P * (j + P * k);
                        for a in 0..3 {
                            let (x, y) = (v[at], v[at + step[a]]);
                            if x.is_nan() || y.is_nan() || (x > 0.0) == (y > 0.0) {
                                continue;
                            }
                            // (not quite at an end: no triangle without an area)
                            let t = f64::from(x / (x - y)).clamp(0.01, 0.99);
                            let mut c = [i, j, k].map(|v| v as f64);
                            c[a] += t;
                            let p: [f64; 3] = std::array::from_fn(|k| {
                                (own[k] as f64 * B as f64 + c[k]) * level.cell
                            });
                            names[3 * (i + B * (j + B * k)) + a] = points.len() as u32;
                            points.push(level.from + Vec3::new(p[0], p[1], p[2]));
                        }
                        let mut case = 0;
                        let mut there = true;
                        for c in 0..8 {
                            let w = v[at + (0..3).map(|a| (c >> a & 1) * step[a]).sum::<usize>()];
                            there &= !w.is_nan();
                            case |= usize::from(w > 0.0) << c;
                        }
                        if !there {
                            continue;
                        }
                        for t in &cases()[case] {
                            // (each edge by the block its first place is in)
                            tris.push(t.map(|e| {
                                let (c, way) = EDGES[e as usize];
                                let p: [usize; 3] =
                                    std::array::from_fn(|a| [i, j, k][a] + (c >> a & 1));
                                let which = (0..3).map(|a| (p[a] / B) << a).sum::<usize>();
                                let own = p.map(|v| v % B);
                                let name = 3 * (own[0] + B * (own[1] + B * own[2])) + way;
                                (which * 3 * ALL + name) as u32
                            }));
                        }
                    }
                }
            }
            (names, points, tris)
        })
        .collect();
    let mut first = Vec::with_capacity(corners.len());
    let mut n = 0u32;
    for (_, p, _) in &corners {
        first.push(n);
        n += p.len() as u32;
    }
    let triangles: Vec<[u32; 3]> = (corners.par_iter().enumerate())
        .flat_map_iter(|(b, (_, _, tris))| {
            let own = level.blocks[b].map(|v| v as isize);
            let beside: [Option<usize>; 8] = std::array::from_fn(|c| {
                level.block([0, 1, 2].map(|k| own[k] + (c >> k & 1) as isize))
            });
            let (corners, first) = (&corners, &first);
            tris.iter().map(move |t| {
                t.map(|e| {
                    let (which, name) = (e as usize / (3 * ALL), e as usize % (3 * ALL));
                    let o = beside[which].expect("a block that was there");
                    first[o] + corners[o].0[name]
                })
            })
        })
        .collect();
    let mut out = TriMesh {
        vertices: corners.into_iter().flat_map(|c| c.1).collect(),
        normals: Vec::new(),
        triangles,
    };
    out.used_only();
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn no_cut_of_a_case_lies_in_a_side_of_the_cube() {
        for case in cases() {
            for t in case {
                for k in 0..3 {
                    let (a, b) = (t[k], t[(k + 1) % 3]);
                    let twice = case.iter().flatten().count() > 3
                        && case
                            .iter()
                            .any(|o| (0..3).any(|j| o[j] == b && o[(j + 1) % 3] == a));
                    // (an edge with another triangle of the cube at it is a cut)
                    assert!(
                        !twice || sides(a as usize) & sides(b as usize) == 0,
                        "{case:?}"
                    );
                }
            }
        }
    }
}
