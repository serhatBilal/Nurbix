//! The boundary of a face laid out in its surface's parameters, and whether a point is within
//! it. The question is asked thousands of times of one face (where walls run, what hides what
//! in a drawing), so the sides are sorted into bands across `v`: only those of the point's own
//! band can lie beside it.

use crate::topo::Face;
use nurbix_nurbs::Vec3;
use std::sync::OnceLock;

/// The loops of a face in its surface's parameters.
#[derive(Clone, Debug)]
pub(crate) struct Outline {
    loops: Vec<Vec<[f64; 2]>>,
    /// The least and the greatest `u`, and `v`, of all.
    wide: [(f64, f64); 2],
    /// The sides (loop, end) that reach into each band across `v`, put together when the first
    /// point is asked for.
    bands: OnceLock<Vec<Vec<[[f64; 2]; 2]>>>,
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
            bands: OnceLock::new(),
        }
    }
}

impl Outline {
    /// The band `v` is in, of `many`. (Rises with `v`: a side reaches into all from that of its
    /// lower end to that of its upper one.)
    fn band(&self, v: f64, many: usize) -> usize {
        let (lo, hi) = self.wide[1];
        let part = (v - lo) / (hi - lo) * many as f64;
        (part.max(0.0) as usize).min(many - 1)
    }

    fn bands(&self) -> &[Vec<[[f64; 2]; 2]>] {
        self.bands.get_or_init(|| {
            let sides: usize = self.loops.iter().map(Vec::len).sum();
            let many = (sides / 8).clamp(1, 128);
            let mut out = vec![Vec::new(); many];
            for l in &self.loops {
                for i in 0..l.len() {
                    let (a, b) = (l[i], l[(i + l.len() - 1) % l.len()]);
                    let (from, to) = (
                        self.band(a[1].min(b[1]), many),
                        self.band(a[1].max(b[1]), many),
                    );
                    for band in &mut out[from..=to] {
                        band.push([a, b]);
                    }
                }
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
        let bands = self.bands();
        let mut inside = false;
        for [a, b] in &bands[self.band(y, bands.len())] {
            if (a[1] > y) != (b[1] > y) && x < (b[0] - a[0]) * (y - a[1]) / (b[1] - a[1]) + a[0] {
                inside = !inside;
            }
        }
        inside
    }

    /// Whether the point `q` of `face`'s surface lies within its outline (a period either way).
    pub(crate) fn contains(&self, face: &Face, q: Vec3) -> bool {
        let (u, v) = face.surface.inverse(q, None);
        let periods = [face.surface.period_u(), face.surface.period_v()];
        // the turns that bring `x` where the outline is
        let turned = |axis: usize, x: f64| {
            let (lo, hi) = self.wide[axis];
            let slack = 1e-6 * (hi - lo);
            let period = periods[axis].unwrap_or(0.0);
            [0.0, -1.0, 1.0, -2.0, 2.0]
                .into_iter()
                .take(if periods[axis].is_some() { 5 } else { 1 })
                .map(move |k| x + k * period)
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

#[cfg(test)]
mod tests {
    use super::*;

    /// Every side asked, as it is without the bands.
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
    fn the_bands_leave_out_no_side_beside_a_point() {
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
        }
    }
}
