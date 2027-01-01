//! What a cross-section of any shape does against twisting and shear: its torsion constant,
//! the stress a torque makes in it and the areas that carry shear, by the warping of the
//! section over a mesh of triangles.

use crate::frame::{Section, Skyline};
use spade::{AngleLimit, Point2, RefinementParameters, Triangulation};

/// A section in six-node triangles, by its main axes.
struct Flat {
    at: Vec<[f64; 2]>,
    tris: Vec<[usize; 6]>,
}

/// A place in a triangle: what each node has of a value there, and of its slopes.
struct Spot {
    weight: f64,
    at: [f64; 2],
    n: [f64; 6],
    d: [[f64; 2]; 6],
}

/// The places a triangle is summed up at (exact for powers up to the fourth).
const PLACES: [([f64; 3], f64); 6] = {
    const A: f64 = 0.445_948_490_915_965;
    const B: f64 = 0.091_576_213_509_771;
    const U: f64 = 0.223_381_589_678_011;
    const V: f64 = 0.109_951_743_655_322;
    [
        ([A, A, 1.0 - 2.0 * A], U),
        ([A, 1.0 - 2.0 * A, A], U),
        ([1.0 - 2.0 * A, A, A], U),
        ([B, B, 1.0 - 2.0 * B], V),
        ([B, 1.0 - 2.0 * B, B], V),
        ([1.0 - 2.0 * B, B, B], V),
    ]
};

impl Flat {
    /// The inside of the outlines, in triangles of up to `area`.
    fn of(rings: &[Vec<[f64; 2]>], area: f64) -> Option<Flat> {
        type Cdt = spade::ConstrainedDelaunayTriangulation<Point2<f64>>;
        let mesh = || {
            let mut cdt = Cdt::new();
            for r in rings {
                let all = r.iter().map(|p| Point2::new(p[0], p[1]));
                cdt.add_constraint_edges(all, true).ok()?;
            }
            let how = RefinementParameters::<f64>::new()
                .with_max_allowed_area(area)
                .with_angle_limit(AngleLimit::from_deg(25.0))
                .with_max_additional_vertices(12_000)
                .exclude_outer_faces(true);
            let out: std::collections::HashSet<usize> = (cdt.refine(how).excluded_faces)
                .into_iter()
                .map(|f| f.index())
                .collect();
            let at: Vec<[f64; 2]> = cdt
                .vertices()
                .map(|v| [v.position().x, v.position().y])
                .collect();
            let tris: Vec<[usize; 3]> = (cdt.inner_faces())
                .filter(|f| !out.contains(&f.fix().index()))
                .map(|f| f.vertices().map(|v| v.fix().index()))
                .collect();
            Some((at, tris))
        };
        // (the mesher gives up on some outlines by a panic)
        let (corners, tris) = std::panic::catch_unwind(std::panic::AssertUnwindSafe(mesh))
            .ok()
            .flatten()?;
        let mut at = Vec::with_capacity(4 * corners.len());
        let mut number = vec![usize::MAX; corners.len()];
        let mut mids = std::collections::HashMap::new();
        let mut out = Vec::with_capacity(tris.len());
        for t in &tris {
            for &c in t {
                if number[c] == usize::MAX {
                    number[c] = at.len();
                    at.push(corners[c]);
                }
            }
            // (the node between corners i and i + 1 is number 3 + i)
            let mid: [usize; 3] = std::array::from_fn(|i| {
                let (a, b) = (t[i], t[(i + 1) % 3]);
                *mids.entry((a.min(b), a.max(b))).or_insert_with(|| {
                    let (p, q) = (corners[a], corners[b]);
                    at.push([0.5 * (p[0] + q[0]), 0.5 * (p[1] + q[1])]);
                    at.len() - 1
                })
            });
            let c = t.map(|c| number[c]);
            out.push([c[0], c[1], c[2], mid[0], mid[1], mid[2]]);
        }
        (!out.is_empty()).then_some(Flat { at, tris: out })
    }

    /// The place `l` of the triangle `t`, `part` of its area belonging to it.
    fn spot(&self, t: &[usize; 6], l: [f64; 3], part: f64) -> Spot {
        let [a, b, c] = [t[0], t[1], t[2]].map(|k| self.at[k]);
        let twice = (b[0] - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (b[1] - a[1]);
        // the slopes of the three shares
        let g =
            [[b, c], [c, a], [a, b]].map(|[p, q]| [(p[1] - q[1]) / twice, (q[0] - p[0]) / twice]);
        let mut n = [0.0; 6];
        let mut d = [[0.0; 2]; 6];
        for i in 0..3 {
            let j = (i + 1) % 3;
            n[i] = l[i] * (2.0 * l[i] - 1.0);
            n[3 + i] = 4.0 * l[i] * l[j];
            for k in 0..2 {
                d[i][k] = (4.0 * l[i] - 1.0) * g[i][k];
                d[3 + i][k] = 4.0 * (l[i] * g[j][k] + l[j] * g[i][k]);
            }
        }
        Spot {
            weight: 0.5 * twice.abs() * part,
            at: [0, 1].map(|k| l[0] * a[k] + l[1] * b[k] + l[2] * c[k]),
            n,
            d,
        }
    }

    /// Sums over the section.
    fn sum(&self, mut each: impl FnMut(&[usize; 6], &Spot)) {
        for t in &self.tris {
            for (l, part) in PLACES {
                each(t, &self.spot(t, l, part));
            }
        }
    }

    /// The nodes in an order that keeps neighbours close.
    fn order(&self) -> Vec<usize> {
        let mut on: Vec<Vec<usize>> = vec![Vec::new(); self.at.len()];
        for t in &self.tris {
            for &a in t {
                on[a].extend(t.iter().filter(|b| **b != a));
            }
        }
        for o in &mut on {
            o.sort_unstable();
            o.dedup();
        }
        // (from a node at the far end of where a first walk leads)
        let walk = |from: usize| {
            let mut seen = vec![false; on.len()];
            let mut out = vec![from];
            seen[from] = true;
            let mut at = 0;
            while at < out.len() {
                for &n in &on[out[at]] {
                    if !std::mem::replace(&mut seen[n], true) {
                        out.push(n);
                    }
                }
                at += 1;
            }
            out
        };
        let far = walk(0).last().copied().unwrap_or(0);
        walk(far)
    }
}

/// The section drawn by closed outlines, those of holes the other way round than the outside,
/// with all a beam needs to know of it; nothing where the outlines do not close an area in one
/// piece.
pub fn section(outlines: &[Vec<[f64; 2]>]) -> Option<Section> {
    let mut s = Section::of(outlines, [1.0; 2], [1.0; 2])?;
    let round: f64 = (s.rings.iter().flat_map(|r| {
        let next = r.iter().cycle().skip(1);
        r.iter()
            .zip(next)
            .map(|(a, b)| (b[0] - a[0]).hypot(b[1] - a[1]))
    }))
    .sum();
    // (about as thick as its walls are)
    let thick = 2.0 * s.area / round;
    let fine = (0.35 * thick * thick).clamp(s.area / 6000.0, s.area / 400.0);
    let m = Flat::of(&s.rings, fine)?;
    let order = m.order();
    if order.len() < m.at.len() {
        return None;
    }
    // the first is held: only slopes count
    let mut number = vec![None; m.at.len()];
    (order.iter().enumerate().skip(1)).for_each(|(k, n)| number[*n] = Some(k - 1));
    let count = order.len() - 1;
    let mut first: Vec<usize> = (0..count).collect();
    for t in &m.tris {
        let own = || t.iter().filter_map(|n| number[*n]);
        let low = own().min().unwrap_or(0);
        own().for_each(|k| first[k] = first[k].min(low));
    }
    let mut k = Skyline::new(first);
    let mut b = vec![vec![0.0; count]; 3];
    m.sum(|t, p| {
        for i in 0..6 {
            let Some(r) = number[t[i]] else { continue };
            for j in 0..6 {
                if let Some(c) = number[t[j]].filter(|c| *c <= r) {
                    let v = p.d[i][0] * p.d[j][0] + p.d[i][1] * p.d[j][1];
                    k.add(r, c, p.weight * v);
                }
            }
            // twisted; sheared along its two axes
            b[0][r] += p.weight * (p.d[i][0] * p.at[1] - p.d[i][1] * p.at[0]);
            b[1][r] += p.weight * p.n[i] * p.at[0] / s.bend[1];
            b[2][r] += p.weight * p.n[i] * p.at[1] / s.bend[0];
        }
    });
    let low = k.factor()?;
    let x: Vec<Vec<f64>> = (b.iter())
        .map(|b| {
            let x = low.solve(b);
            (0..m.at.len())
                .map(|n| number[n].map_or(0.0, |k| x[k]))
                .collect()
        })
        .collect();
    let slope = |x: &[f64], t: &[usize; 6], p: &Spot| {
        [0, 1].map(|k| (0..6).map(|i| p.d[i][k] * x[t[i]]).sum::<f64>())
    };
    let mut all = [0.0; 3];
    m.sum(|t, p| {
        let w = slope(&x[0], t, p);
        all[0] += p.weight * ((w[0] - p.at[1]).powi(2) + (w[1] + p.at[0]).powi(2));
        for k in 1..3 {
            let w = slope(&x[k], t, p);
            all[k] += p.weight * (w[0] * w[0] + w[1] * w[1]);
        }
    });
    // the stress at the corners of the triangles, evened out between those that share one
    let mut at = vec![([0.0; 2], 0.0); m.at.len()];
    for t in &m.tris {
        for i in 0..3 {
            let p = m.spot(t, std::array::from_fn(|k| f64::from(u8::from(k == i))), 1.0);
            let w = slope(&x[0], t, &p);
            let v = [w[0] - p.at[1], w[1] + p.at[0]];
            let to = &mut at[t[i]];
            to.0 = [0, 1].map(|k| to.0[k] + p.weight * v[k]);
            to.1 += p.weight;
        }
    }
    let most = (at.iter().filter(|a| a.1 > 0.0))
        .map(|(v, w)| v[0].hypot(v[1]) / w)
        .fold(0.0, f64::max);
    if !(all.iter().all(|v| *v > 0.0 && v.is_finite())) {
        return None;
    }
    s.twist = [all[0], most / all[0]];
    s.shear = [1.0 / all[1], 1.0 / all[2]];
    Some(s)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::PI;

    fn rect(w: f64, h: f64, way: bool) -> Vec<[f64; 2]> {
        let mut r = vec![[0.0, 0.0], [w, 0.0], [w, h], [0.0, h]];
        r.iter_mut()
            .for_each(|p| *p = [p[0] - 0.5 * w, p[1] - 0.5 * h]);
        if !way {
            r.reverse();
        }
        r
    }

    fn ring(d: f64, way: f64) -> Vec<[f64; 2]> {
        let n = 96;
        (0..n)
            .map(|k| way * 2.0 * PI * k as f64 / n as f64)
            .map(|a| [0.5 * d * a.cos(), 0.5 * d * a.sin()])
            .collect()
    }

    fn near(a: f64, b: f64, tol: f64) {
        assert!((a - b).abs() < tol * b.abs(), "{a} is not {b}");
    }

    #[test]
    fn bars_twist_as_they_should() {
        // twice as wide as high: 0.2287 a b³, the largest stress T / (0.2459 a b²)
        let s = section(&[rect(20.0, 10.0, true)]).unwrap();
        near(s.twist[0], 0.22868 * 20.0 * 1000.0, 1e-3);
        near(s.twist[1], 1.0 / (0.2459 * 20.0 * 100.0), 2e-2);
        near(s.shear[0], 200.0 / 1.2, 1e-3);
        near(s.shear[1], 200.0 / 1.2, 1e-3);
        let s = section(&[ring(30.0, 1.0)]).unwrap();
        near(s.twist[0], PI / 32.0 * 30f64.powi(4), 4e-3);
        near(s.twist[1], 16.0 / (PI * 30f64.powi(3)), 1e-2);
        near(s.shear[0], s.area * 6.0 / 7.0, 2e-3);
    }

    #[test]
    fn tubes_twist_as_they_should() {
        let s = section(&[ring(60.3, 1.0), ring(54.3, -1.0)]).unwrap();
        near(
            s.twist[0],
            PI / 32.0 * (60.3f64.powi(4) - 54.3f64.powi(4)),
            4e-3,
        );
        // a thin square one: by the flow round its wall
        let s = section(&[rect(100.0, 100.0, true), rect(96.0, 96.0, false)]).unwrap();
        near(s.twist[0], 98f64.powi(3) * 2.0, 1e-2);
        // open: no flow round it, a strip of 2 as long as the walls are
        let c = vec![
            [0.0, 0.0],
            [60.0, 0.0],
            [60.0, 2.0],
            [2.0, 2.0],
            [2.0, 98.0],
            [60.0, 98.0],
            [60.0, 100.0],
            [0.0, 100.0],
        ];
        let s = section(&[c]).unwrap();
        near(s.twist[0], 216.0 * 8.0 / 3.0, 2e-2);
    }

    #[test]
    fn two_pieces_are_no_section() {
        let mut far = rect(10.0, 10.0, true);
        far.iter_mut().for_each(|p| p[0] += 50.0);
        assert!(section(&[rect(10.0, 10.0, true), far]).is_none());
    }
}
