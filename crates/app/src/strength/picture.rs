//! An outcome drawn without a screen: its skins seen from a side, painted by a measure, with
//! the scale of the colours beside them.

use super::*;
use nurbix_mesh::render::{png, Image};
use rayon::prelude::*;

/// Blue – cyan – green – yellow – red for `t` in 0..1.
pub fn colour(t: f64) -> [f32; 3] {
    let t = if t.is_finite() {
        t.clamp(0.0, 1.0) as f32
    } else {
        0.0
    };
    let stops: [[f32; 3]; 5] = [
        [0.15, 0.25, 0.9],
        [0.1, 0.75, 0.9],
        [0.2, 0.8, 0.25],
        [0.95, 0.85, 0.15],
        [0.9, 0.15, 0.1],
    ];
    let k = (t * 4.0).floor().min(3.0);
    let (a, b, f) = (stops[k as usize], stops[k as usize + 1], t * 4.0 - k);
    std::array::from_fn(|i| a[i] + (b[i] - a[i]) * f)
}

/// The ends of a measure's scale, and where a value is on it (red: what to look at).
pub struct Scale {
    pub low: f64,
    pub high: f64,
    pub measure: Measure,
}

impl Scale {
    pub fn of(o: &Outcome, m: Measure) -> Option<Scale> {
        let [lo, hi] = o.range(m)?;
        let (low, high) = match m {
            Measure::Stress | Measure::Moved | Measure::Yielded | Measure::Left => (0.0, hi.0),
            // (what is safe ten times over is all one)
            Measure::Safety => (lo.0, hi.0.min(10f64.max(2.0 * lo.0))),
            _ => (lo.0, hi.0),
        };
        Some(Scale {
            low,
            high: if high > low {
                high
            } else {
                low + 1e-9_f64.max(1e-9 * low.abs())
            },
            measure: m,
        })
    }

    pub fn at(&self, v: f64) -> f64 {
        match self.measure {
            Measure::Life => 1.0 - (v / self.low).ln() / (self.high / self.low).ln(),
            Measure::Safety => 1.0 - (v - self.low) / (self.high - self.low),
            _ => (v - self.low) / (self.high - self.low),
        }
    }

    /// The value at `t` of the scale's height.
    pub fn value(&self, t: f64) -> f64 {
        match self.measure {
            Measure::Life => self.low * (self.high / self.low).powf(1.0 - t),
            Measure::Safety => self.low + (self.high - self.low) * (1.0 - t),
            _ => self.low + (self.high - self.low) * t,
        }
    }
}

/// How much larger than it is a movement is drawn, a round figure: so that the farthest goes a
/// twelfth of the part's size.
pub fn larger(o: &Outcome) -> f64 {
    let far = match o.range(Measure::Moved) {
        Some([_, most]) => most.0,
        None => o.farthest(0),
    };
    let size = size(o);
    if far.is_nan() || far <= 0.0 {
        return 0.0;
    }
    let v = 0.08 * size / far;
    if !o.modes.is_empty() {
        return v;
    }
    let by = 10f64.powf(v.log10().floor());
    let round = [5.0, 2.0, 1.0].into_iter().find(|r| v >= r * by);
    (round.unwrap_or(1.0) * by).max(1.0)
}

/// From corner to corner.
pub fn size(o: &Outcome) -> f64 {
    let all = o.skins.iter().flat_map(|s| &s.at);
    let (lo, hi) = all.fold(([f64::MAX; 3], [f64::MIN; 3]), |(lo, hi), p| {
        let p = [p.x, p.y, p.z];
        (
            std::array::from_fn(|k| lo[k].min(p[k])),
            std::array::from_fn(|k| hi[k].max(p[k])),
        )
    });
    (v3(hi) - v3(lo)).length()
}

/// What is drawn.
pub struct Shot<'a> {
    pub outcome: &'a Outcome,
    /// What it is painted by; `None`: plain.
    pub measure: Option<Measure>,
    /// Which of the movements it is drawn bent by, and how many times as far.
    pub moved: Option<(usize, f64)>,
    /// Where the eye is from the middle.
    pub from: Vec3,
    pub size: [usize; 2],
}

/// A picture, and how places in the world come to lie on it.
pub struct Drawn {
    pub png: Vec<u8>,
    middle: Vec3,
    axes: [Vec3; 3],
    by: f64,
    size: [usize; 2],
    depth: Vec<f32>,
}

/// Pixels drawn for every one shown, each way.
const FINE: usize = 2;
const NOTHING: f32 = f32::NEG_INFINITY;

/// How near what is drawn in a place is, its colour and the way it faces.
type Dot = (f32, [f32; 3], [f32; 3]);

impl Drawn {
    /// The pixel a point is on, and how near it is to the eye.
    fn to(&self, p: Vec3) -> [f64; 3] {
        let d = p - self.middle;
        [
            0.5 * self.size[0] as f64 + self.by * d.dot(self.axes[0]),
            0.5 * self.size[1] as f64 - self.by * d.dot(self.axes[1]),
            self.by * d.dot(self.axes[2]),
        ]
    }

    pub fn at(&self, p: Vec3) -> [f64; 2] {
        let [x, y, _] = self.to(p);
        [x, y]
    }

    /// Whether nothing stands before a point.
    pub fn sees(&self, p: Vec3) -> bool {
        let [x, y, z] = self.to(p);
        let f = FINE as f64;
        let (i, j) = ((x * f) as usize, (y * f) as usize);
        let wide = self.size[0] * FINE;
        let at = self.depth.get(j * wide + i);
        i < wide && at.is_some_and(|d| f64::from(*d) < f * (z + 0.01 * self.size[0] as f64))
    }
}

pub fn draw(s: &Shot) -> Drawn {
    let o = s.outcome;
    let back = s.from / s.from.length().max(1e-300);
    let up = match back.z.abs() > 0.99 {
        true => Vec3::new(0.0, 1.0, 0.0),
        false => Vec3::new(0.0, 0.0, 1.0),
    };
    let right = up.cross(back);
    let right = right / right.length().max(1e-300);
    let axes = [right, back.cross(right), back];
    // the corners as they are drawn
    let places: Vec<Vec<Vec3>> = (o.skins.iter())
        .map(
            |k| match s.moved.and_then(|(n, by)| Some((k.moves.get(n)?, by))) {
                Some((m, by)) => k.at.iter().zip(m).map(|(p, d)| *p + *d * by).collect(),
                None => k.at.clone(),
            },
        )
        .collect();
    let (mut lo, mut hi) = ([f64::MAX; 3], [f64::MIN; 3]);
    for p in places.iter().flatten() {
        for k in 0..3 {
            let v = p.dot(axes[k]);
            (lo[k], hi[k]) = (lo[k].min(v), hi[k].max(v));
        }
    }
    let middle = (0..3).fold(Vec3::ZERO, |a, k| a + axes[k] * (0.5 * (lo[k] + hi[k])));
    let room = |k: usize| 0.84 * s.size[k] as f64 / (hi[k] - lo[k]).max(1e-9);
    let mut out = Drawn {
        png: Vec::new(),
        middle,
        axes,
        by: room(0).min(room(1)),
        size: s.size,
        depth: Vec::new(),
    };
    let scale = s.measure.and_then(|m| Scale::of(o, m));
    let (w, h) = (s.size[0] * FINE, s.size[1] * FINE);
    // every triangle: its corners on the picture, their values and normals
    struct Tri {
        p: [[f64; 3]; 3],
        t: [f64; 3],
        n: [Vec3; 3],
    }
    let mut tris: Vec<Tri> = Vec::new();
    for (k, at) in o.skins.iter().zip(&places) {
        let field = s.measure.and_then(|m| k.fields.iter().find(|f| f.0 == m));
        let normal = |t: &[u32; 3]| {
            let [a, b, c] = t.map(|i| at[i as usize]);
            let n = (b - a).cross(c - a);
            (n, n.length())
        };
        let own: Vec<(Vec3, f64)> = k.tris.iter().map(normal).collect();
        let mut round = vec![Vec::new(); at.len()];
        for (t, c) in k.tris.iter().enumerate() {
            c.iter().for_each(|i| round[*i as usize].push(t as u32));
        }
        for (t, c) in k.tris.iter().enumerate() {
            let (n, long) = own[t];
            if long <= 0.0 {
                continue;
            }
            // (smooth where the surface goes on, sharp at its edges)
            let of = |i: u32| {
                let near = round[i as usize].iter().map(|o| own[*o as usize]);
                let near = near.filter(|(m, l)| m.dot(n) > 0.8 * l * long);
                let sum = near.fold(Vec3::ZERO, |a, (m, _)| a + m);
                sum / sum.length().max(1e-300)
            };
            let f = FINE as f64;
            tris.push(Tri {
                p: c.map(|i| out.to(at[i as usize]).map(|v| v * f)),
                t: c.map(|i| match (field, &scale) {
                    (Some((_, v)), Some(s)) => s.at(v[i as usize]),
                    _ => f64::NAN,
                }),
                n: c.map(of),
            });
        }
    }
    // row bands drawn side by side
    let band = 64;
    let light = {
        let l = axes[2] * 0.8 + axes[1] * 0.5 + axes[0] * 0.35;
        l / l.length()
    };
    let bands: Vec<Vec<Dot>> = (0..h.div_ceil(band))
        .into_par_iter()
        .map(|b| {
            let (from, to) = (b * band, ((b + 1) * band).min(h));
            let mut own = vec![(NOTHING, [1.0f32; 3], [0.0f32; 3]); w * (to - from)];
            for t in &tris {
                let [a, b, c] = t.p;
                let low = a[1].min(b[1]).min(c[1]).max(from as f64).ceil() as usize;
                let high = a[1].max(b[1]).max(c[1]).min(to as f64 - 1.0);
                let area = (b[0] - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (b[1] - a[1]);
                if high < 0.0 || area == 0.0 {
                    continue;
                }
                let left = a[0].min(b[0]).min(c[0]).max(0.0).ceil() as usize;
                let right = a[0].max(b[0]).max(c[0]).min(w as f64 - 1.0);
                if right < 0.0 {
                    continue;
                }
                for y in low..=high as usize {
                    for x in left..=right as usize {
                        let (px, py) = (x as f64, y as f64);
                        let side = |p: [f64; 3], q: [f64; 3]| {
                            ((q[0] - p[0]) * (py - p[1]) - (px - p[0]) * (q[1] - p[1])) / area
                        };
                        let l = [side(b, c), side(c, a), side(a, b)];
                        if l.iter().any(|v| *v < 0.0) {
                            continue;
                        }
                        let z = (l[0] * a[2] + l[1] * b[2] + l[2] * c[2]) as f32;
                        let at = &mut own[(y - from) * w + x];
                        if z <= at.0 {
                            continue;
                        }
                        let n = t.n[0] * l[0] + t.n[1] * l[1] + t.n[2] * l[2];
                        let n = n / n.length().max(1e-300);
                        let v = t.t[0] * l[0] + t.t[1] * l[1] + t.t[2] * l[2];
                        let c = if v.is_nan() {
                            [0.72, 0.75, 0.8]
                        } else {
                            colour(v)
                        };
                        let lit = (0.5 + 0.5 * n.dot(light).abs()) as f32;
                        let turn = [n.dot(axes[0]), n.dot(axes[1]), n.dot(axes[2])];
                        *at = (z, c.map(|c| c * lit), turn.map(|v| v as f32));
                    }
                }
            }
            own
        })
        .collect();
    let all: Vec<Dot> = bands.into_iter().flatten().collect();
    // lines where the surface turns or ends
    let edge = |x: usize, y: usize| {
        let (z, _, n) = all[y * w + x];
        let beside = [(x + 1, y), (x, y + 1)];
        beside.into_iter().any(|(i, j)| {
            if i >= w || j >= h {
                return false;
            }
            let (q, _, m) = all[j * w + i];
            let turned = (0..3).map(|k| n[k] * m[k]).sum::<f32>() < 0.8;
            match (z == NOTHING, q == NOTHING) {
                (true, true) => false,
                (false, false) => turned || (z - q).abs() > 12.0 * FINE as f32,
                _ => true,
            }
        })
    };
    let many = (FINE * FINE) as f32;
    let rgb: Vec<u8> = (0..s.size[1])
        .into_par_iter()
        .flat_map_iter(|y| {
            let mut row = Vec::with_capacity(3 * s.size[0]);
            for x in 0..s.size[0] {
                let mut sum = [0.0f32; 3];
                for j in 0..FINE {
                    for i in 0..FINE {
                        let (i, j) = (x * FINE + i, y * FINE + j);
                        let by = if edge(i, j) { 0.35 } else { 1.0 };
                        let c = all[j * w + i].1;
                        (0..3).for_each(|k| sum[k] += by * c[k] / many);
                    }
                }
                row.extend(sum.map(|v| (255.0 * v.clamp(0.0, 1.0)).round() as u8));
            }
            row
        })
        .collect();
    out.depth = all.iter().map(|a| a.0).collect();
    out.png = png(&Image {
        width: s.size[0],
        height: s.size[1],
        rgb,
        alpha: Vec::new(),
    });
    out
}
