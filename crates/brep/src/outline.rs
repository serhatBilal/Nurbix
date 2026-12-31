//! The boundary of a face laid out in its surface's parameters, and whether a point is within
//! it. The question is asked thousands of times of one face (where walls run, what hides what
//! in a drawing), so the sides are kept in short stretches with the box of each: those whose box is
//! not beside the point are passed over in one look.

use crate::topo::Face;
use nurbix_nurbs::Vec3;
use std::sync::OnceLock;

/// The loops of a face in its surface's parameters.
#[derive(Clone, Debug)]
pub(crate) struct Outline {
    loops: Vec<Vec<[f64; 2]>>,
    /// The least and the greatest `u`, and `v`, of all.
    wide: [(f64, f64); 2],
    /// The sides, put together when the first point is asked for.
    sides: OnceLock<Vec<Stretch>>,
}

/// A stretch of sixteen sides of a loop, one after another (so all near each other), and the
/// box they lie in.
#[derive(Clone, Debug)]
struct Stretch {
    sides: Vec<[[f64; 2]; 2]>,
    lo: [f64; 2],
    hi: [f64; 2],
}

impl Stretch {
    fn new(sides: &[[[f64; 2]; 2]]) -> Stretch {
        let (mut lo, mut hi) = ([f64::MAX; 2], [f64::MIN; 2]);
        for q in sides.iter().flatten() {
            for k in 0..2 {
                lo[k] = lo[k].min(q[k]);
                hi[k] = hi[k].max(q[k]);
            }
        }
        Stretch {
            sides: sides.to_vec(),
            lo,
            hi,
        }
    }
}

impl std::ops::Deref for Outline {
    type Target = [Vec<[f64; 2]>];

    fn deref(&self) -> &Self::Target {
        &self.loops
    }
}

impl From<Vec<Vec<[f64; 2]>>> for Outline {
    fn from(loops: Vec<Vec<[f64; 2]>>) -> Outline {
        let mut wide = [(f64::MAX, f64::MIN); 2];
        for q in loops.iter().flatten() {
            for (w, x) in wide.iter_mut().zip(q) {
                *w = (w.0.min(*x), w.1.max(*x));
            }
        }
        Outline {
            loops,
            wide,
            sides: OnceLock::new(),
        }
    }
}

impl Outline {
    fn sides(&self) -> &[Stretch] {
        self.sides.get_or_init(|| {
            let mut out = Vec::new();
            for l in &self.loops {
                let around = |i: usize| [l[i], l[(i + l.len() - 1) % l.len()]];
                let sides: Vec<[[f64; 2]; 2]> = (0..l.len()).map(around).collect();
                out.extend(sides.chunks(16).map(Stretch::new));
            }
            out
        })
    }

    /// Whether the parameters `x`, `y`, laid out as the loops are, lie within them.
    pub(crate) fn holds(&self, x: f64, y: f64) -> bool {
        let (lo, hi) = self.wide[1];
        if !(y >= lo && y <= hi) {
            return false;
        }
        let mut inside = false;
        for run in self.sides() {
            // (a side counts whose lower end is not above the point, and whose upper one is)
            if run.lo[1] > y || run.hi[1] <= y || run.hi[0] < x {
                continue;
            }
            for [a, b] in &run.sides {
                if (a[1] > y) != (b[1] > y) && x < (b[0] - a[0]) * (y - a[1]) / (b[1] - a[1]) + a[0]
                {
                    inside = !inside;
                }
            }
        }
        inside
    }

    /// Whether the stretch from `x0` to `x1`, laid out as the loops are, crosses one of their
    /// sides (touching at an end counts).
    pub(crate) fn crossed(&self, x0: [f64; 2], x1: [f64; 2]) -> bool {
        let lo = [x0[0].min(x1[0]), x0[1].min(x1[1])];
        let hi = [x0[0].max(x1[0]), x0[1].max(x1[1])];
        let apart = |l: [f64; 2], h: [f64; 2]| (0..2).any(|k| hi[k] < l[k] || lo[k] > h[k]);
        if apart(self.wide.map(|w| w.0), self.wide.map(|w| w.1)) {
            return false;
        }
        self.sides()
            .iter()
            .filter(|run| !apart(run.lo, run.hi))
            .flat_map(|run| &run.sides)
            .any(|[a, b]| segments_cross(x0, x1, *b, *a))
    }

    /// Whether the point `q` of `face`'s surface lies within its outline (whole periods on).
    pub(crate) fn contains(&self, face: &Face, q: Vec3) -> bool {
        let (u, v) = face.surface.inverse(q, None);
        let periods = [face.surface.period_u(), face.surface.period_v()];
        // the turns that bring `x` where the outline is (a groove wound round the face takes
        // its outline as many turns on)
        let turned = |axis: usize, x: f64| {
            let (lo, hi) = self.wide[axis];
            let slack = 1e-6 * (hi - lo);
            let period = periods[axis].filter(|t| *t > 0.0);
            let (first, last) = period.map_or((0.0, 0.0), |t| {
                (
                    ((lo - slack - x) / t).ceil(),
                    ((hi + slack - x) / t).floor(),
                )
            });
            (first as i64..=last as i64)
                .map(move |k| x + k as f64 * period.unwrap_or(0.0))
                .filter(move |x| *x >= lo - slack && *x <= hi + slack)
        };
        let inside = |u: f64, v: f64| turned(0, u).any(|u| turned(1, v).any(|v| self.holds(u, v)));
        // (a point on the seam a band's outline is cut open along, which is no edge of the face,
        // counts as on whichever side: nudged across it, where the outline spans the period)
        let nudges = |axis: usize| {
            let (lo, hi) = self.wide[axis];
            let round = periods[axis].filter(|t| hi - lo >= t * (1.0 - 1e-9));
            [0.0, -1e-9, 1e-9]
                .into_iter()
                .take(if round.is_some() { 3 } else { 1 })
                .map(move |k| k * round.unwrap_or(0.0))
        };
        nudges(0).any(|du| nudges(1).any(|dv| inside(u + du, v + dv)))
    }
}

/// Whether the segments a0-a1 and b0-b1 of the plane cross (touching at an end counts).
fn segments_cross(a0: [f64; 2], a1: [f64; 2], b0: [f64; 2], b1: [f64; 2]) -> bool {
    let cross = |o: [f64; 2], p: [f64; 2], q: [f64; 2]| {
        (p[0] - o[0]) * (q[1] - o[1]) - (p[1] - o[1]) * (q[0] - o[0])
    };
    let (d1, d2) = (cross(b0, b1, a0), cross(b0, b1, a1));
    let (d3, d4) = (cross(a0, a1, b0), cross(a0, a1, b1));
    (d1 > 0.0) != (d2 > 0.0) && (d3 > 0.0) != (d4 > 0.0)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Every side asked, as it is without the stretches.
    fn plainly(loops: &[Vec<[f64; 2]>], x: f64, y: f64) -> bool {
        let mut inside = false;
        for l in loops {
            for i in 0..l.len() {
                let (a, b) = (l[i], l[(i + l.len() - 1) % l.len()]);
                let beside = (a[1] > y) != (b[1] > y);
                if beside && x < (b[0] - a[0]) * (y - a[1]) / (b[1] - a[1]) + a[0] {
                    inside = !inside;
                }
            }
        }
        inside
    }

    #[test]
    fn no_side_beside_a_point_is_left_out() {
        // a star with a round hole, and a sliver all of whose points are nearly at one height
        let ring = |n: usize, r: &dyn Fn(usize) -> f64, flat: f64| -> Vec<[f64; 2]> {
            let at = |k: usize| (std::f64::consts::TAU * k as f64 / n as f64, r(k));
            let point = |(a, r): (f64, f64)| [r * f64::cos(a), flat * r * f64::sin(a)];
            (0..n).map(|k| point(at(k))).collect()
        };
        let star = |k: usize| if k.is_multiple_of(2) { 3.0 } else { 1.7 };
        for (n, flat) in [(7, 1.0), (300, 1.0), (4000, 1.0), (300, 1e-9)] {
            let loops = vec![ring(2 * n, &star, flat), ring(n, &|_| 1.0, flat)];
            let outline = Outline::from(loops.clone());
            let mut within = 0;
            for i in 0..=80 {
                for j in 0..=80 {
                    // (many of them exactly as high as a corner)
                    let y = match j % 2 {
                        0 => loops[0][(j * 37) % (2 * n)][1],
                        _ => flat * (0.08 * j as f64 - 3.2),
                    };
                    let x = 0.08 * i as f64 - 3.2;
                    let want = plainly(&loops, x, y);
                    assert_eq!(outline.holds(x, y), want, "{x} {y} of {n}");
                    within += usize::from(want);
                }
            }
            assert!(within > 100);
            // stretches of all lengths, some along a side or ending in a corner
            let mut met = [0; 2];
            for i in 0..4000usize {
                let f = |a: f64| (i as f64 * a).sin();
                let from = match i % 5 {
                    0 => loops[0][(i * 31) % (2 * n)],
                    _ => [3.4 * f(1.3), flat * 3.4 * f(2.1)],
                };
                let to = match i % 7 {
                    0 => loops[0][(i * 31 + 1) % (2 * n)],
                    1 => [from[0], flat * 3.4 * f(0.9)],
                    _ => {
                        let long = 10f64.powi(-((i % 4) as i32));
                        [from[0] + long * f(1.7), from[1] + flat * long * f(0.7)]
                    }
                };
                let want = loops.iter().any(|l| {
                    (0..l.len()).any(|i| segments_cross(from, to, l[i], l[(i + 1) % l.len()]))
                });
                assert_eq!(outline.crossed(from, to), want, "{from:?} {to:?} of {n}");
                met[usize::from(want)] += 1;
            }
            assert!(met[0] > 100 && met[1] > 100, "{met:?}");
        }
    }
}
