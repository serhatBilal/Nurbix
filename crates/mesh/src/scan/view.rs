//! What a scan saw from where: nothing can lie between the scanner and the surface it saw.
//! That tells places apart in which two scans only happen to lie flat on one another.

use super::near::spread;
use super::Scan;
use nurbix_nurbs::Vec3;
use rayon::prelude::*;

/// A scan's picture by distance, from where the scanner stood.
#[derive(Clone, Debug)]
pub struct View {
    eye: Vec3,
    /// To the right, up, and straight ahead.
    axes: [Vec3; 3],
    /// A side of a cell, by the distance of one ahead.
    cell: f64,
    from: [f64; 2],
    n: [usize; 2],
    /// How far ahead the nearest point seen in each cell is.
    depth: Vec<f32>,
    /// How much nearer something has to be to be in the way.
    slack: f64,
}

/// Cells along a side at most.
const MOST: usize = 400;

impl View {
    /// The picture of a scan whose scanner stood at `eye`, `step` the distance of its points.
    pub fn new(scan: &Scan, eye: Vec3, step: f64) -> Option<View> {
        let (lo, hi) = scan.bounds()?;
        let ahead = (lo + hi) * 0.5 - eye;
        let far = ahead.length();
        let size = (hi - lo).length();
        if far < 0.1 * size || size <= 0.0 {
            return None;
        }
        let z = ahead * (1.0 / far);
        let side = match z.x.abs() < 0.7 {
            true => Vec3::new(1.0, 0.0, 0.0),
            false => Vec3::new(0.0, 1.0, 0.0),
        };
        let x = z.cross(side);
        let x = x * (1.0 / x.length());
        let mut out = View {
            eye,
            axes: [x, z.cross(x), z],
            cell: 1.0,
            from: [0.0; 2],
            n: [0; 2],
            depth: Vec::new(),
            slack: 0.0,
        };
        let seen: Vec<([f64; 2], f64)> = scan.points.iter().filter_map(|p| out.at(*p)).collect();
        if seen.len() < scan.points.len() * 9 / 10 {
            return None;
        }
        let mut b = [[f64::INFINITY; 2], [f64::NEG_INFINITY; 2]];
        for (p, _) in &seen {
            for k in 0..2 {
                b[0][k] = b[0][k].min(p[k]);
                b[1][k] = b[1][k].max(p[k]);
            }
        }
        let wide = (b[1][0] - b[0][0]).max(b[1][1] - b[0][1]);
        let step = (2.0 * step).max(wide * far / MOST as f64);
        out.cell = step / far;
        out.from = b[0];
        out.n = [0, 1].map(|k| ((b[1][k] - b[0][k]) / out.cell) as usize + 1);
        out.slack = 3.0 * step;
        out.depth = vec![f32::INFINITY; out.n[0] * out.n[1]];
        for (p, d) in seen {
            if let Some([i, j]) = out.cell_of(p) {
                let c = &mut out.depth[i + out.n[0] * j];
                *c = c.min(d as f32);
            }
        }
        Some(out)
    }

    /// Where `p` is in the picture, and how far ahead.
    fn at(&self, p: Vec3) -> Option<([f64; 2], f64)> {
        let d = p - self.eye;
        let far = d.dot(self.axes[2]);
        let ahead = far > 0.05 * d.length() && far > 0.0;
        ahead.then(|| ([d.dot(self.axes[0]) / far, d.dot(self.axes[1]) / far], far))
    }

    fn cell_of(&self, p: [f64; 2]) -> Option<[usize; 2]> {
        let c = [0, 1].map(|k| (p[k] - self.from[k]) / self.cell);
        let inside = (0..2).all(|k| c[k] >= 0.0 && c[k] < self.n[k] as f64);
        inside.then(|| c.map(|v| v as usize))
    }

    /// Whether `p` would have been in the way of what was seen; nothing where the picture is
    /// empty or ends.
    pub fn hides(&self, p: Vec3) -> Option<bool> {
        let (at, far) = self.at(p)?;
        let [i, j] = self.cell_of(at)?;
        if i == 0 || j == 0 || i + 1 >= self.n[0] || j + 1 >= self.n[1] {
            return None;
        }
        let mut least = f32::INFINITY;
        for b in j - 1..=j + 1 {
            for a in i - 1..=i + 1 {
                let d = self.depth[a + self.n[0] * b];
                if d.is_infinite() {
                    return None;
                }
                least = least.min(d);
            }
        }
        Some(far < f64::from(least) - self.slack)
    }

    /// The picture of a scan taken from one side, from where there is nothing in its own way,
    /// when there is such a side: the scanner is taken to have stood far away there.
    pub fn guessed(scan: &Scan, step: f64) -> Option<View> {
        let ways = scan.normals.as_deref()?;
        let (lo, hi) = scan.bounds()?;
        let size = (hi - lo).length();
        let (mid, _) = spread([lo, hi].into_iter());
        let mean = ways.iter().fold(Vec3::ZERO, |s, n| s + *n);
        if mean.length() < 0.2 * ways.len() as f64 {
            return None;
        }
        let mean = mean * (1.0 / mean.length());
        let few = scan.points.len().div_ceil(20_000);
        let some = || scan.points.iter().zip(ways).step_by(few);
        let mut best: Option<(f64, View)> = None;
        for k in 0..60 {
            // (more and more aside of the mean way out)
            let up = 1.0 - 0.75 * (k as f64 / 60.0);
            let round = k as f64 * 2.399963;
            let u = match mean.x.abs() < 0.7 {
                true => mean.cross(Vec3::new(1.0, 0.0, 0.0)),
                false => mean.cross(Vec3::new(0.0, 1.0, 0.0)),
            };
            let u = u * (1.0 / u.length());
            let v = mean.cross(u);
            let flat = (1.0 - up * up).sqrt();
            let way = mean * up + (u * round.cos() + v * round.sin()) * flat;
            // (what is seen from there faces there)
            let away = some().filter(|(_, n)| n.dot(way) < -0.05).count();
            let n = some().count().max(1) as f64;
            if away as f64 > 0.02 * n {
                continue;
            }
            let Some(view) = View::new(scan, mid + way * (200.0 * size), step) else {
                continue;
            };
            let behind = some().filter(|(p, _)| view.behind(**p)).count();
            let wrong = (away + behind) as f64 / n;
            if best.as_ref().is_none_or(|b| wrong < b.0) {
                best = Some((wrong, view));
            }
        }
        best.filter(|b| b.0 < 0.02).map(|b| b.1)
    }

    /// Where the scanner of a scan from one place stood, when its points lie in one layer seen
    /// from some side; on that end of the way the normals tell more of.
    pub fn from_where(scan: &Scan, step: f64) -> Option<Vec3> {
        let ways = scan.normals.as_deref()?;
        let (lo, hi) = scan.bounds()?;
        let (mid, size) = ((lo + hi) * 0.5, (hi - lo).length());
        let few = scan.points.len().div_ceil(20_000);
        let some = || scan.points.iter().zip(ways).step_by(few);
        let n = some().count().max(1) as f64;
        let wrong = |way: Vec3| -> f64 {
            // (what was seen is hardly seen from aside)
            let aside = some().filter(|(_, n)| n.dot(way).abs() < 0.08).count();
            let Some(view) = View::new(scan, mid + way * (200.0 * size), step) else {
                return 1.0;
            };
            let behind = some().filter(|(p, _)| view.behind(**p)).count();
            (aside + behind) as f64 / n
        };
        const WAYS: usize = 300;
        let all: Vec<(f64, Vec3)> = (0..WAYS)
            .into_par_iter()
            .map(|k| {
                let up = (k as f64 + 0.5) / WAYS as f64;
                let round = k as f64 * 2.399963;
                let flat = (1.0 - up * up).sqrt();
                let way = Vec3::new(flat * round.cos(), flat * round.sin(), up);
                (wrong(way), way)
            })
            .collect();
        let best = all.iter().min_by(|a, b| a.0.total_cmp(&b.0))?;
        if best.0 > 0.02 {
            return None;
        }
        // (the middle of those as good)
        let like = all.iter().filter(|a| a.0 < best.0 + 0.005);
        let near = like.filter(|a| a.1.dot(best.1) > 0.9);
        let way = near.fold(Vec3::ZERO, |s, a| s + a.1);
        let way = way * (1.0 / way.length());
        let way = if wrong(way) <= 0.02 { way } else { best.1 };
        let side: f64 = some().map(|(_, n)| n.dot(way).signum()).sum();
        Some(mid + way * (200.0 * size).copysign(side))
    }

    /// Whether `p` lies well behind all that was seen round where it is.
    fn behind(&self, p: Vec3) -> bool {
        let Some((at, far)) = self.at(p) else {
            return false;
        };
        let Some([i, j]) = self.cell_of(at) else {
            return false;
        };
        let (a, b) = (
            i.saturating_sub(1)..(i + 2).min(self.n[0]),
            j.saturating_sub(1)..(j + 2).min(self.n[1]),
        );
        let most = b.flat_map(|b| a.clone().map(move |a| (a, b)));
        let most = most.map(|(a, b)| self.depth[a + self.n[0] * b]);
        let most = most.filter(|d| d.is_finite()).fold(0.0, f32::max);
        far > f64::from(most) + self.slack
    }
}
