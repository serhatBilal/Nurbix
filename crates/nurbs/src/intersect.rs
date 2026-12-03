//! Intersection of a NURBS surface with a plane: marching squares on a parameter grid, every
//! crossing refined by bisection on the true surface, segments linked into chains.

use crate::math::Vec3;
use crate::surface::NurbsSurface;
use std::collections::HashMap;

/// A point of an intersection curve: parameters on the surface and the 3D position.
#[derive(Clone, Copy, Debug)]
pub struct IsoPoint {
    pub u: f64,
    pub v: f64,
    pub p: Vec3,
}

/// One connected piece of the intersection; `closed` when it returns to its first point.
#[derive(Clone, Debug)]
pub struct IsoChain {
    pub points: Vec<IsoPoint>,
    pub closed: bool,
}

/// Curves where `s` meets the plane through `o` with normal `n`, found on a `grid × grid`
/// parameter lattice (features smaller than a cell can be missed).
pub fn plane_intersection(s: &NurbsSurface, o: Vec3, n: Vec3, grid: usize) -> Vec<IsoChain> {
    let (u0, u1) = s.domain_u();
    let (v0, v1) = s.domain_v();
    let g = grid.max(2);
    let par = |i: usize, j: usize| {
        (
            u0 + (u1 - u0) * i as f64 / g as f64,
            v0 + (v1 - v0) * j as f64 / g as f64,
        )
    };
    let f = |u: f64, v: f64| n.dot(s.point_at(u, v) - o);
    let vals: Vec<f64> = (0..=g)
        .flat_map(|i| (0..=g).map(move |j| (i, j)))
        .map(|(i, j)| {
            let (u, v) = par(i, j);
            f(u, v)
        })
        .collect();
    let val = |i: usize, j: usize| vals[i * (g + 1) + j];
    // crossing on a lattice edge: key (kind, i, j), kind 0 = along u, 1 = along v
    let mut crossings: HashMap<(u8, usize, usize), IsoPoint> = HashMap::new();
    let mut cross = |kind: u8, i: usize, j: usize| -> Option<(u8, usize, usize)> {
        let (a, b) = if kind == 0 {
            ((i, j), (i + 1, j))
        } else {
            ((i, j), (i, j + 1))
        };
        let (fa, fb) = (val(a.0, a.1), val(b.0, b.1));
        if (fa < 0.0) == (fb < 0.0) {
            return None;
        }
        let key = (kind, i, j);
        crossings.entry(key).or_insert_with(|| {
            let (pa, pb) = (par(a.0, a.1), par(b.0, b.1));
            let (mut lo, mut hi, mut flo) = (0.0, 1.0, fa);
            for _ in 0..50 {
                let m = 0.5 * (lo + hi);
                let fm = f(pa.0 + (pb.0 - pa.0) * m, pa.1 + (pb.1 - pa.1) * m);
                if (fm < 0.0) == (flo < 0.0) {
                    lo = m;
                    flo = fm;
                } else {
                    hi = m;
                }
            }
            let t = 0.5 * (lo + hi);
            let (u, v) = (pa.0 + (pb.0 - pa.0) * t, pa.1 + (pb.1 - pa.1) * t);
            IsoPoint {
                u,
                v,
                p: s.point_at(u, v),
            }
        });
        Some(key)
    };
    // segments between the crossings of each cell
    let mut segs: Vec<[(u8, usize, usize); 2]> = Vec::new();
    for i in 0..g {
        for j in 0..g {
            let e = [
                cross(0, i, j),
                cross(1, i + 1, j),
                cross(0, i, j + 1),
                cross(1, i, j),
            ];
            let hit: Vec<_> = e.iter().flatten().copied().collect();
            match hit.len() {
                2 => segs.push([hit[0], hit[1]]),
                4 => {
                    // saddle: join by the sign at the cell centre
                    let (uc, vc) = {
                        let (ua, va) = par(i, j);
                        let (ub, vb) = par(i + 1, j + 1);
                        (0.5 * (ua + ub), 0.5 * (va + vb))
                    };
                    if (f(uc, vc) < 0.0) == (val(i, j) < 0.0) {
                        segs.push([hit[0], hit[3]]);
                        segs.push([hit[1], hit[2]]);
                    } else {
                        segs.push([hit[0], hit[1]]);
                        segs.push([hit[2], hit[3]]);
                    }
                }
                _ => {}
            }
        }
    }
    // link segments through shared crossings
    let mut at: HashMap<(u8, usize, usize), Vec<usize>> = HashMap::new();
    for (k, sg) in segs.iter().enumerate() {
        at.entry(sg[0]).or_default().push(k);
        at.entry(sg[1]).or_default().push(k);
    }
    let mut used = vec![false; segs.len()];
    let mut chains = Vec::new();
    // open chains start at crossings with a single segment, then closed loops
    let mut starts: Vec<usize> = (0..segs.len())
        .filter(|&k| segs[k].iter().any(|e| at[e].len() == 1))
        .collect();
    starts.extend(0..segs.len());
    for start in starts {
        if used[start] {
            continue;
        }
        used[start] = true;
        let mut keys = vec![segs[start][0], segs[start][1]];
        for dir in 0..2 {
            loop {
                let tip = if dir == 0 {
                    *keys.last().unwrap_or(&segs[start][1])
                } else {
                    keys[0]
                };
                let Some(&k) = at[&tip].iter().find(|&&k| !used[k]) else {
                    break;
                };
                used[k] = true;
                let other = if segs[k][0] == tip {
                    segs[k][1]
                } else {
                    segs[k][0]
                };
                if dir == 0 {
                    keys.push(other);
                } else {
                    keys.insert(0, other);
                }
            }
        }
        let mut points: Vec<IsoPoint> = keys.iter().map(|k| crossings[k]).collect();
        // a surface closed in one direction meets the plane on its seam twice: the chain then
        // ends where it started
        let closed = keys.len() > 2
            && (keys[0] == keys[keys.len() - 1]
                || (points[0].p - points[points.len() - 1].p).length() < 1e-7);
        if closed {
            points.pop();
        }
        chains.push(IsoChain { points, closed });
    }
    chains
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::primitives::{make_arc, make_extrusion};

    #[test]
    fn plane_cuts_a_cylinder_patch_in_a_planar_arc() {
        let arc = make_arc(
            Vec3::ZERO,
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
            5.0,
            0.0,
            std::f64::consts::FRAC_PI_2,
        )
        .unwrap();
        let s = make_extrusion(&arc, Vec3::new(0.0, 0.0, 4.0)).unwrap();
        // tilted plane through (0,0,2)
        let n = Vec3::new(0.0, 0.5, 1.0);
        let chains = plane_intersection(&s, Vec3::new(0.0, 0.0, 2.0), n, 24);
        assert_eq!(chains.len(), 1);
        let c = &chains[0];
        assert!(!c.closed && c.points.len() > 10);
        for q in &c.points {
            assert!(n.dot(q.p - Vec3::new(0.0, 0.0, 2.0)).abs() < 1e-9);
            assert!((q.p.x.hypot(q.p.y) - 5.0).abs() < 1e-6);
        }
    }

    #[test]
    fn closed_curve_on_a_full_cylinder_is_one_loop() {
        let circ = crate::primitives::make_circle(Vec3::ZERO, 3.0).unwrap();
        let s = make_extrusion(&circ, Vec3::new(0.0, 0.0, 4.0)).unwrap();
        let chains = plane_intersection(&s, Vec3::new(0.0, 0.0, 1.5), Vec3::new(0.0, 0.0, 1.0), 20);
        assert_eq!(chains.len(), 1);
        assert!(chains[0].closed);
    }
}
