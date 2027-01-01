//! How a part answers to loads that change: loads swinging at a range of frequencies, loads or
//! shaken supports that run any way in time, and shakes known only by their spectrum. All of
//! them are sums of the part's modes. What the modes left out would add is taken as following
//! at once (the static correction), so slow loads give the static answer whatever the number
//! of modes.

use crate::modal::Modes;
use crate::solve::{nodal_stress, solve, von_mises, Bulk, Problem};
use nurbix_nurbs::Vec3;
use rayon::prelude::*;
use std::f64::consts::TAU;

/// What moves the part.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Drive {
    /// The loads on its faces, all of them by one course.
    Loads,
    /// What holds it, shaken along a direction with this acceleration (mm/s²); movements are
    /// told relative to what holds it.
    Shake(Vec3),
}

/// A part reduced to its modes, at some of its nodes.
pub struct Reduced {
    /// The natural frequencies (rad/s).
    omega: Vec<f64>,
    /// What the drive gives into every mode.
    share: Vec<f64>,
    /// Movement and stress of every mode at the nodes, and last of what the modes leave out.
    shape: Vec<Vec<Vec3>>,
    stress: Vec<Vec<[f64; 6]>>,
    /// The damping of every mode as a share of the critical one.
    damping: f64,
}

/// The answer to a drive swinging at one frequency: `re cos ωt − im sin ωt`.
#[derive(Clone, Debug, Default)]
pub struct Steady {
    pub frequency: f64,
    pub re: Vec<Vec3>,
    pub im: Vec<Vec3>,
    /// The farthest every node moves in a swing, and its largest von Mises stress.
    pub moved: Vec<f64>,
    pub von_mises: Vec<f64>,
}

/// The answer to a drive that runs its course in time.
#[derive(Clone, Debug, Default)]
pub struct Run {
    /// Time (s), the largest movement and the largest von Mises stress then.
    pub curve: Vec<[f64; 3]>,
    /// The most at any time, node by node.
    pub moved: Vec<f64>,
    pub von_mises: Vec<f64>,
    /// The movements at evenly spread times.
    pub frames: Vec<(f64, Vec<Vec3>)>,
    /// The time between two looks, as a share of the shortest period among the modes.
    pub step: f64,
}

/// The answer to a shake known by its spectrum: root mean squares.
#[derive(Clone, Debug, Default)]
pub struct Noise {
    pub moved: Vec<f64>,
    pub von_mises: Vec<f64>,
}

/// The square of the von Mises stress is a quadratic form: this is its bilinear part.
fn von2(a: &[f64; 6], b: &[f64; 6]) -> f64 {
    let along = a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    let mixed = a[0] * b[1] + a[1] * b[0] + a[1] * b[2] + a[2] * b[1] + a[2] * b[0] + a[0] * b[2];
    along - 0.5 * mixed + 3.0 * (a[3] * b[3] + a[4] * b[4] + a[5] * b[5])
}

/// The most of a quadratic form over `re cos − im sin`, from its values on both and between.
fn most(rr: f64, ii: f64, ri: f64) -> f64 {
    let half = 0.5 * (rr - ii);
    (0.5 * (rr + ii) + half.hypot(ri)).max(0.0).sqrt()
}

fn most_of(all: &[f64]) -> f64 {
    all.iter().copied().fold(0.0, f64::max)
}

impl Reduced {
    /// The part of `p` by its `modes`, driven by `drive`, looked at `nodes` only. Of the
    /// problem the loads on faces count for [`Drive::Loads`]; what acts on every bit does not.
    pub fn new(
        p: &Problem,
        modes: &Modes,
        drive: Drive,
        damping: f64,
        nodes: &[u32],
    ) -> Result<Reduced, String> {
        if !(damping > 0.0 && damping < 1.0) {
            return Err("the damping has to be more than nothing and less than critical".into());
        }
        if modes.rigid > 0 {
            return Err("it is not held against moving as a whole: hold it".into());
        }
        if modes.modes.is_empty() {
            return Err("nothing to find".into());
        }
        let driven = Problem {
            mesh: p.mesh,
            material: p.material,
            fixed: p.fixed.clone(),
            slides: p.slides.clone(),
            loads: match drive {
                Drive::Loads => p.loads.clone(),
                Drive::Shake(_) => Vec::new(),
            },
            bulk: Bulk {
                gravity: match drive {
                    Drive::Loads => Vec3::ZERO,
                    Drive::Shake(a) => a * -1.0,
                },
                ..Bulk::default()
            },
        };
        let (force, _) = crate::solve::all_loads(&driven);
        let still = solve(&driven, 1e-9)?.displacement;
        let d = p.material.d();
        let at = |x: &[Vec3]| nodes.iter().map(|n| x[*n as usize]).collect::<Vec<_>>();
        let stress_of = |x: &[Vec3]| -> Vec<[f64; 6]> {
            let all = nodal_stress(p.mesh, x, &|_| d, &Bulk::default());
            nodes.iter().map(|n| all[*n as usize]).collect()
        };
        let mut out = Reduced {
            omega: Vec::new(),
            share: Vec::new(),
            shape: Vec::new(),
            stress: Vec::new(),
            damping,
        };
        let mut rest = still;
        for m in &modes.modes {
            let omega = TAU * m.frequency;
            let own: Vec<Vec3> = m.shape.iter().map(|v| *v * m.norm).collect();
            let share: f64 = own.par_iter().zip(&force).map(|(a, b)| a.dot(*b)).sum();
            let by = share / (omega * omega);
            (rest.par_iter_mut().zip(&own)).for_each(|(r, v)| *r = *r - *v * by);
            out.omega.push(omega);
            out.share.push(share);
            out.shape.push(at(&own));
            out.stress.push(stress_of(&own));
        }
        out.shape.push(at(&rest));
        out.stress.push(stress_of(&rest));
        Ok(out)
    }

    /// The highest frequency among the modes (Hz).
    pub fn highest(&self) -> f64 {
        self.omega.iter().copied().fold(0.0, f64::max) / TAU
    }

    /// How much every mode, and what they leave out, takes part in a swing at `hz`.
    fn parts(&self, hz: f64) -> Vec<[f64; 2]> {
        let w = TAU * hz;
        let mut out: Vec<[f64; 2]> = (self.omega.iter().zip(&self.share))
            .map(|(o, q)| {
                let (a, b) = (o * o - w * w, 2.0 * self.damping * o * w);
                let n = a * a + b * b;
                [q * a / n, -q * b / n]
            })
            .collect();
        out.push([1.0, 0.0]);
        out
    }

    fn moved(&self, k: usize, by: impl Fn(usize) -> f64) -> Vec3 {
        (self.shape.iter().enumerate()).fold(Vec3::ZERO, |a, (m, s)| a + s[k] * by(m))
    }

    fn strained(&self, k: usize, by: impl Fn(usize) -> f64) -> [f64; 6] {
        let mut out = [0.0; 6];
        for (m, s) in self.stress.iter().enumerate() {
            let by = by(m);
            (out.iter_mut().zip(&s[k])).for_each(|(o, v)| *o += v * by);
        }
        out
    }

    fn nodes(&self) -> usize {
        self.shape.last().map_or(0, |s| s.len())
    }

    /// The answer at one frequency (Hz) of the drive at full.
    pub fn at(&self, hz: f64) -> Steady {
        let c = self.parts(hz);
        let of = |k: usize| {
            let (re, im) = (self.moved(k, |m| c[m][0]), self.moved(k, |m| c[m][1]));
            let (sr, si) = (self.strained(k, |m| c[m][0]), self.strained(k, |m| c[m][1]));
            let moved = most(re.dot(re), im.dot(im), re.dot(im));
            let von = most(von2(&sr, &sr), von2(&si, &si), von2(&sr, &si));
            (re, im, moved, von)
        };
        let all: Vec<_> = (0..self.nodes()).into_par_iter().map(of).collect();
        Steady {
            frequency: hz,
            re: all.iter().map(|a| a.0).collect(),
            im: all.iter().map(|a| a.1).collect(),
            moved: all.iter().map(|a| a.2).collect(),
            von_mises: all.iter().map(|a| a.3).collect(),
        }
    }

    /// Frequencies from `from` to `to`: `steps` evenly apart and closer round the natural ones.
    fn frequencies(&self, from: f64, to: f64, steps: usize) -> Vec<f64> {
        let steps = steps.max(2);
        let mut out: Vec<f64> = (0..=steps)
            .map(|k| from + (to - from) * k as f64 / steps as f64)
            .collect();
        for o in &self.omega {
            let f = o / TAU;
            for k in -12i32..=12 {
                // (as far apart as the peak is wide, farther and farther from it)
                let by = f64::from(k) * 0.25 * (1.0 + 0.15 * f64::from(k.abs()));
                out.push(f * (1.0 + by * self.damping));
            }
        }
        out.retain(|f| *f >= from && *f <= to);
        out.sort_by(f64::total_cmp);
        out.dedup_by(|a, b| (*a - *b).abs() < 1e-9 * to);
        out
    }

    /// The largest movement and the largest stress anywhere over a range of frequencies (Hz).
    pub fn sweep(&self, from: f64, to: f64, steps: usize) -> Vec<[f64; 3]> {
        let one = |f: f64| {
            let s = self.at(f);
            [f, most_of(&s.moved), most_of(&s.von_mises)]
        };
        let mut out: Vec<[f64; 3]> = (self.frequencies(from, to, steps).into_iter())
            .map(one)
            .collect();
        // the top of the curve itself, between the frequencies looked at
        let Some(k) = (0..out.len()).max_by(|a, b| out[*a][1].total_cmp(&out[*b][1])) else {
            return out;
        };
        let (mut a, mut b) = (
            out[k.saturating_sub(1)][0],
            out[(k + 1).min(out.len() - 1)][0],
        );
        for _ in 0..12 {
            let (p, q) = (a + 0.382 * (b - a), b - 0.382 * (b - a));
            let (fp, fq) = (one(p), one(q));
            if fp[1] > fq[1] {
                b = q;
            } else {
                a = p;
            }
            out.extend([fp, fq]);
        }
        out.sort_by(|a, b| a[0].total_cmp(&b[0]));
        out.dedup_by(|a, b| (a[0] - b[0]).abs() < 1e-9 * to);
        out
    }

    /// The answer to a drive whose share runs through `course` (seconds, share; straight
    /// between, and as at the last one after it) from rest until `until`, with the movements
    /// at `frames` times.
    pub fn run(&self, course: &[[f64; 2]], until: f64, frames: usize) -> Result<Run, String> {
        if course.is_empty() || course.windows(2).any(|w| w[1][0] < w[0][0]) {
            return Err("the times of the course have to go on".into());
        }
        if !(until > 0.0 && until.is_finite()) {
            return Err("say how long it is looked at".into());
        }
        let shortest = TAU / self.omega.iter().copied().fold(1e-300, f64::max);
        let steps = (until / (shortest / 16.0)).ceil().clamp(240.0, 6000.0) as usize;
        let mut times: Vec<f64> = (0..=steps)
            .map(|k| until * k as f64 / steps as f64)
            .collect();
        // (the corners of the course are looked at too: between them the answer is exact)
        times.extend((course.iter().map(|c| c[0])).filter(|t| *t > 0.0 && *t < until));
        times.sort_by(f64::total_cmp);
        times.dedup_by(|a, b| (*a - *b).abs() < 1e-12 * until);
        // how much of the drive is there just before and just after a time (a course may jump)
        let share = |t: f64, after: bool| -> f64 {
            let next = match after {
                true => course.iter().position(|c| c[0] > t),
                false => course.iter().position(|c| c[0] >= t),
            };
            match next {
                None => course[course.len() - 1][1],
                Some(0) => match course[0][0] == t {
                    true => course[0][1],
                    false => 0.0,
                },
                Some(k) => {
                    let (a, b) = (course[k - 1], course[k]);
                    match b[0] - a[0] {
                        w if w > 0.0 => a[1] + (b[1] - a[1]) * (t - a[0]) / w,
                        _ => b[1],
                    }
                }
            }
        };
        let n = self.omega.len();
        let mut state = vec![[0.0f64; 2]; n];
        // the share of every mode at every time, and of what they leave out
        let mut parts: Vec<Vec<f64>> = Vec::with_capacity(times.len());
        let first = share(0.0, true);
        parts.push((0..n).map(|_| 0.0).chain([first]).collect());
        for w in times.windows(2) {
            let (h, p0, p1) = (w[1] - w[0], share(w[0], true), share(w[1], false));
            for (k, y) in state.iter_mut().enumerate() {
                *y = self.step(k, *y, h, p0, p1);
            }
            let after = share(w[1], true);
            parts.push(state.iter().map(|y| y[0]).chain([after]).collect());
        }
        let one = |k: usize| -> (Vec<[f64; 2]>, [f64; 2]) {
            let mut top = [0.0f64; 2];
            let all = (parts.iter())
                .map(|c| {
                    let m = self.moved(k, |m| c[m]).length();
                    let s = von_mises(&self.strained(k, |m| c[m]));
                    top = [top[0].max(m), top[1].max(s)];
                    [m, s]
                })
                .collect();
            (all, top)
        };
        let none = || (vec![[0.0f64; 2]; parts.len()], Vec::new());
        // (every worker keeps the largest of all nodes time by time)
        let (curve, mut tops) = (0..self.nodes())
            .into_par_iter()
            .fold(none, |(mut curve, mut tops), k| {
                let (all, top) = one(k);
                for (c, v) in curve.iter_mut().zip(&all) {
                    *c = [c[0].max(v[0]), c[1].max(v[1])];
                }
                tops.push((k, top));
                (curve, tops)
            })
            .reduce(none, |(mut a, mut ta), (b, tb)| {
                for (c, v) in a.iter_mut().zip(&b) {
                    *c = [c[0].max(v[0]), c[1].max(v[1])];
                }
                ta.extend(tb);
                (a, ta)
            });
        tops.sort_by_key(|t| t.0);
        let frames = frames.clamp(2, 400);
        // (the picture nearest to the worst moment is taken at it)
        let worst = (0..curve.len()).fold(0, |a, b| if curve[b][1] > curve[a][1] { b } else { a });
        let beat = until / (frames - 1) as f64;
        let nearest = (times[worst] / beat).round() as usize;
        let shown = (0..frames).map(|f| {
            let t = beat * f as f64;
            let (t, at) = match f == nearest {
                true => (times[worst], worst),
                false => (t, times.partition_point(|x| *x < t - 1e-12 * until)),
            };
            let c = &parts[at.min(parts.len() - 1)];
            let all = (0..self.nodes()).into_par_iter();
            (t, all.map(|k| self.moved(k, |m| c[m])).collect())
        });
        Ok(Run {
            frames: shown.collect(),
            curve: (times.iter().zip(curve))
                .map(|(t, c)| [*t, c[0], c[1]])
                .collect(),
            moved: tops.iter().map(|t| t.1[0]).collect(),
            von_mises: tops.iter().map(|t| t.1[1]).collect(),
            step: until / steps as f64 / shortest,
        })
    }

    /// One mode's place and speed after `h` seconds of a share going straight from `p0` to
    /// `p1`: the exact solution.
    fn step(&self, k: usize, [y, v]: [f64; 2], h: f64, p0: f64, p1: f64) -> [f64; 2] {
        let (w, z) = (self.omega[k], self.damping);
        let (p0, p1) = (p0 * self.share[k], p1 * self.share[k]);
        let wd = w * (1.0 - z * z).sqrt();
        let b = (p1 - p0) / (h * w * w);
        let a = p0 / (w * w) - 2.0 * z * b / w;
        let c0 = y - a;
        let s0 = (v - b + z * w * c0) / wd;
        let (sin, cos) = (wd * h).sin_cos();
        let e = (-z * w * h).exp();
        let swing = c0 * cos + s0 * sin;
        [
            a + b * h + e * swing,
            b + e * (wd * (s0 * cos - c0 * sin) - z * w * swing),
        ]
    }

    /// Root mean squares for a drive whose share has the `spectrum` (Hz, share² per Hz;
    /// straight between on double logarithmic paper, nothing outside).
    pub fn noise(&self, spectrum: &[[f64; 2]]) -> Result<Noise, String> {
        let wrong = spectrum.len() < 2
            || spectrum.windows(2).any(|w| w[1][0] <= w[0][0])
            || spectrum.iter().any(|s| !(s[0] > 0.0 && s[1] > 0.0));
        if wrong {
            return Err("a spectrum is frequencies going up, each with a level above zero".into());
        }
        let (from, to) = (spectrum[0][0], spectrum[spectrum.len() - 1][0]);
        let level = |f: f64| -> f64 {
            let k = spectrum
                .partition_point(|s| s[0] < f)
                .clamp(1, spectrum.len() - 1);
            let (a, b) = (spectrum[k - 1], spectrum[k]);
            let t = (f / a[0]).ln() / (b[0] / a[0]).ln();
            (a[1].ln() + (b[1] / a[1]).ln() * t.clamp(0.0, 1.0)).exp()
        };
        let mut at = self.frequencies(from, to, 400);
        at.extend(spectrum.iter().map(|s| s[0]));
        // (low frequencies matter as much as high ones where the levels fall steeply)
        at.extend((0..=200).map(|k| from * (to / from).powf(k as f64 / 200.0)));
        at.retain(|f| *f >= from && *f <= to);
        at.sort_by(f64::total_cmp);
        at.dedup_by(|a, b| (*a - *b).abs() < 1e-9 * to);
        // ∫ H_i H_j* S df, real part: what is between two modes over all frequencies
        let n = self.omega.len() + 1;
        let mut with = vec![vec![0.0; n]; n];
        let of = |f: f64| (self.parts(f), level(f));
        // Simpson's rule on every stretch
        for w in at.windows(2) {
            let mid = 0.5 * (w[0] + w[1]);
            for (f, by) in [(w[0], 1.0), (mid, 4.0), (w[1], 1.0)] {
                let (c, s) = of(f);
                let by = by * s * (w[1] - w[0]) / 6.0;
                for i in 0..n {
                    for j in 0..n {
                        with[i][j] += by * (c[i][0] * c[j][0] + c[i][1] * c[j][1]);
                    }
                }
            }
        }
        let one = |k: usize| {
            let (mut m, mut s) = (0.0, 0.0);
            for i in 0..n {
                for j in 0..n {
                    m += with[i][j] * self.shape[i][k].dot(self.shape[j][k]);
                    s += with[i][j] * von2(&self.stress[i][k], &self.stress[j][k]);
                }
            }
            (f64::max(m, 0.0).sqrt(), f64::max(s, 0.0).sqrt())
        };
        let all: Vec<(f64, f64)> = (0..self.nodes()).into_par_iter().map(one).collect();
        Ok(Noise {
            moved: all.iter().map(|a| a.0).collect(),
            von_mises: all.iter().map(|a| a.1).collect(),
        })
    }
}
