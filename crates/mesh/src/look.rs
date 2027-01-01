//! How surfaces look beyond their colour: a finish (metal, roughness, see-through, light of
//! its own), a pattern or a picture laid over them in its true size, and pictures stuck on
//! them. One [`Skin`] is the look of one face; the renderer asks it for the material and the
//! normal at a point.

use crate::render::Material;
use nurbix_nurbs::Vec3;
use std::f64::consts::{PI, TAU};
use std::sync::{Arc, OnceLock};

/// A picture as points: red, green, blue as shown, and cover (for a pattern: how high it
/// stands there).
#[derive(Clone, Debug, PartialEq)]
pub struct Picture {
    pub size: [usize; 2],
    pub rgba: Vec<u8>,
}

impl Picture {
    fn point(&self, x: i64, y: i64, tiled: bool) -> [f64; 4] {
        let [w, h] = self.size.map(|s| s as i64);
        let (x, y) = match tiled {
            true => (x.rem_euclid(w), y.rem_euclid(h)),
            false => (x.clamp(0, w - 1), y.clamp(0, h - 1)),
        };
        let k = 4 * (y * w + x) as usize;
        [0, 1, 2, 3].map(|i| self.rgba[k + i] as f64 / 255.0)
    }

    /// What it is at `u` to the right and `v` upward, each 0 to 1 across it, between its points
    /// too; `tiled`: it goes on beyond.
    pub fn at(&self, u: f64, v: f64, tiled: bool) -> [f64; 4] {
        if self.rgba.is_empty() {
            return [1.0; 4];
        }
        let x = u * self.size[0] as f64 - 0.5;
        let y = (1.0 - v) * self.size[1] as f64 - 0.5;
        let (fx, fy) = (x - x.floor(), y - y.floor());
        let (i, j) = (x.floor() as i64, y.floor() as i64);
        let mut out = [0.0; 4];
        for (dx, dy, k) in [
            (0, 0, (1.0 - fx) * (1.0 - fy)),
            (1, 0, fx * (1.0 - fy)),
            (0, 1, (1.0 - fx) * fy),
            (1, 1, fx * fy),
        ] {
            let p = self.point(i + dx, j + dy, tiled);
            (0..4).for_each(|c| out[c] += k * p[c]);
        }
        out
    }
}

/// A pattern made by the program, in a tile that goes on into itself.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Pattern {
    /// Fine lines one way, as a brush or a grinding belt leaves them.
    Brushed,
    /// As cast, blasted or moulded in an eroded tool.
    Grained,
    /// Small pyramids, as a knurling tool rolls them.
    Knurled,
    /// Floor plate with its raised bars.
    Tread,
    /// Fibre cloth, two over and two under.
    Cloth,
    Wood,
    Concrete,
    /// Slabs with joints between them.
    Slabs,
}

/// Points across a pattern's tile.
const ACROSS: usize = 512;

impl Pattern {
    pub const ALL: [Pattern; 8] = [
        Pattern::Brushed,
        Pattern::Grained,
        Pattern::Knurled,
        Pattern::Tread,
        Pattern::Cloth,
        Pattern::Wood,
        Pattern::Concrete,
        Pattern::Slabs,
    ];

    /// Its name, in lists and files.
    pub fn name(self) -> &'static str {
        match self {
            Pattern::Brushed => "brushed",
            Pattern::Grained => "grained",
            Pattern::Knurled => "knurled",
            Pattern::Tread => "tread plate",
            Pattern::Cloth => "fibre cloth",
            Pattern::Wood => "wood",
            Pattern::Concrete => "concrete",
            Pattern::Slabs => "slabs",
        }
    }

    pub fn named(name: &str) -> Option<Pattern> {
        Pattern::ALL.into_iter().find(|p| p.name() == name)
    }

    /// How far apart its marks usually are, and how high they stand (mm).
    pub fn usual(self) -> (f64, f64) {
        match self {
            Pattern::Brushed => (40.0, 0.03),
            Pattern::Grained => (12.0, 0.12),
            Pattern::Knurled => (1.5, 0.4),
            Pattern::Tread => (30.0, 1.5),
            Pattern::Cloth => (4.0, 0.15),
            Pattern::Wood => (250.0, 0.2),
            Pattern::Concrete => (400.0, 0.8),
            Pattern::Slabs => (300.0, 1.5),
        }
    }

    /// How many of its marks a tile holds each way.
    pub fn marks(self) -> f64 {
        match self {
            Pattern::Knurled | Pattern::Cloth => 8.0,
            Pattern::Tread => 4.0,
            Pattern::Slabs => 2.0,
            _ => 1.0,
        }
    }

    /// Its tile: how much lighter or darker than the surface's colour it is (half is that
    /// colour), and how high it stands.
    pub fn tile(self) -> Arc<Picture> {
        static MADE: [OnceLock<Arc<Picture>>; 8] = [const { OnceLock::new() }; 8];
        MADE[self as usize]
            .get_or_init(|| Arc::new(self.made()))
            .clone()
    }

    fn made(self) -> Picture {
        let n = ACROSS;
        let mut rgba = Vec::with_capacity(4 * n * n);
        for j in 0..n {
            for i in 0..n {
                let (u, v) = ((i as f64 + 0.5) / n as f64, (j as f64 + 0.5) / n as f64);
                let (shade, high) = self.mark(u, v);
                let [r, g, b] = shade.map(|s| (127.5 * s).clamp(0.0, 255.0) as u8);
                rgba.extend([r, g, b, (255.0 * high).clamp(0.0, 255.0) as u8]);
            }
        }
        Picture { size: [n, n], rgba }
    }

    /// The factor on the colour and the height (0 to 1) at a place of the tile.
    fn mark(self, u: f64, v: f64) -> ([f64; 3], f64) {
        let even = |s: f64| [s; 3];
        match self {
            Pattern::Brushed => {
                // (long along u, fine across it)
                let a = noise(u, v, [3, 256], 1);
                let b = noise(u, v, [6, 128], 2);
                let c = noise(u, v, [2, 40], 3);
                let h = 0.5 * a + 0.3 * b + 0.2 * c;
                (even(0.86 + 0.28 * h), h)
            }
            Pattern::Grained => {
                let h = clouds(u, v, [24, 24], 3, 4);
                let h = ((h - 0.5) * 1.8 + 0.5).clamp(0.0, 1.0);
                (even(0.94 + 0.12 * h), h)
            }
            Pattern::Knurled => {
                let n = self.marks();
                let (a, b) = (n * (u + v), n * (u - v));
                let ridge = |t: f64| 1.0 - (2.0 * (t - t.floor()) - 1.0).abs();
                let h = ridge(a).min(ridge(b));
                (even(0.7 + 0.5 * h), h)
            }
            Pattern::Tread => {
                let n = self.marks();
                let (x, y) = (n * u, n * v);
                let (i, j) = (x.floor(), y.floor());
                let (x, y) = (x - i - 0.5, y - j - 0.5);
                let s = if (i + j) as i64 % 2 == 0 { 1.0 } else { -1.0 };
                let k = std::f64::consts::FRAC_1_SQRT_2;
                let (a, b) = ((x + s * y) * k, (x - s * y) * k);
                // (a bar pointed at both ends)
                let r = (a / 0.46).powi(2) + (b / 0.13).abs().powf(1.6);
                let h = (2.5 * (1.0 - r)).clamp(0.0, 1.0);
                (even(0.96 + 0.1 * h), h)
            }
            Pattern::Cloth => {
                let n = self.marks();
                let (x, y) = (n * u, n * v);
                let (i, j) = (x.floor() as i64, y.floor() as i64);
                let (fx, fy) = (x - x.floor(), y - y.floor());
                // two over, two under, a step on in every row
                let warp = (i + j).rem_euclid(4) < 2;
                let (along, across, k) = match warp {
                    true => (y, fx, (i + j).rem_euclid(4) as f64 + fy),
                    false => (x, fy, (i + j).rem_euclid(4) as f64 - 2.0 + fx),
                };
                let round = (PI * across).sin().max(0.0).sqrt();
                let over = (PI * (k * 0.5).clamp(0.0, 1.0)).sin().max(0.0).powf(0.3);
                let _ = along;
                let yarn = noise(u, v, if warp { [256, 8] } else { [8, 256] }, 5);
                let h = round * (0.35 + 0.65 * over);
                let lit = if warp { 1.25 } else { 0.8 };
                (even(lit * (0.35 + 0.65 * h) * (0.9 + 0.2 * yarn)), h)
            }
            Pattern::Wood => {
                // rings cut lengthwise: lines along u that wander
                let wave = clouds(u, v, [2, 3], 3, 7);
                let t = (v * 9.0 + 2.6 * wave).fract();
                let ring = (t * (1.0 - t).powf(0.35) * 1.45).min(1.0);
                let pores = noise(u, v, [20, 256], 8);
                let pores = ((pores - 0.62) * 5.0).clamp(0.0, 1.0);
                let broad = clouds(u, v, [2, 5], 2, 9);
                let dark = 0.28 * ring + 0.22 * pores + 0.18 * (broad - 0.5);
                let c = [1.12 - 0.9 * dark, 1.1 - 1.15 * dark, 1.08 - 1.4 * dark];
                (c, (1.0 - 0.8 * pores - 0.15 * ring).clamp(0.0, 1.0))
            }
            Pattern::Concrete => {
                let broad = clouds(u, v, [3, 3], 4, 11);
                let fine = clouds(u, v, [64, 64], 2, 12);
                let holes = noise(u, v, [40, 40], 13);
                let hole = ((holes - 0.86) * 12.0).clamp(0.0, 1.0);
                let s = 0.84 + 0.22 * broad + 0.1 * fine - 0.35 * hole;
                (even(s), (0.55 + 0.35 * fine - 0.5 * hole).clamp(0.0, 1.0))
            }
            Pattern::Slabs => {
                let n = self.marks();
                let (x, y) = (n * u, n * v);
                let (i, j) = (x.floor(), y.floor());
                let edge = |t: f64| (t - t.floor()).min(1.0 - (t - t.floor()));
                let d = edge(x).min(edge(y));
                let h = ((d - 0.008) / 0.012).clamp(0.0, 1.0);
                let own = 0.94 + 0.1 * hash(i as u64, j as u64, 14);
                let fine = clouds(u, v, [32, 32], 3, 15);
                (even((own + 0.06 * (fine - 0.5)) * (0.55 + 0.45 * h)), h)
            }
        }
    }
}

fn hash(x: u64, y: u64, seed: u64) -> f64 {
    let mut h = x
        .wrapping_mul(0x9E37_79B9_7F4A_7C15)
        .wrapping_add(y.wrapping_mul(0xC2B2_AE3D_27D4_EB4F))
        .wrapping_add(seed.wrapping_mul(0x1656_67B1_9E37_79F9));
    h ^= h >> 29;
    h = h.wrapping_mul(0xBF58_476D_1CE4_E5B9);
    h ^= h >> 32;
    (h >> 11) as f64 / (1u64 << 53) as f64
}

/// Smooth noise, 0 to 1, of `cells` across a tile each way, going on into itself.
fn noise(u: f64, v: f64, cells: [u64; 2], seed: u64) -> f64 {
    let (x, y) = (u * cells[0] as f64, v * cells[1] as f64);
    let (i, j) = (x.floor(), y.floor());
    let ease = |t: f64| t * t * (3.0 - 2.0 * t);
    let (fx, fy) = (ease(x - i), ease(y - j));
    let at = |di: u64, dj: u64| hash((i as u64 + di) % cells[0], (j as u64 + dj) % cells[1], seed);
    let low = at(0, 0) * (1.0 - fx) + at(1, 0) * fx;
    let high = at(0, 1) * (1.0 - fx) + at(1, 1) * fx;
    low * (1.0 - fy) + high * fy
}

/// Noise in `n` finenesses, each half as strong as the one before.
fn clouds(u: f64, v: f64, cells: [u64; 2], n: u32, seed: u64) -> f64 {
    let (mut sum, mut all) = (0.0, 0.0);
    for k in 0..n {
        let w = 0.5f64.powi(k as i32);
        sum += w * noise(u, v, cells.map(|c| c << k), seed + 100 * k as u64);
        all += w;
    }
    sum / all
}

/// How a flat picture is laid on a surface: what of it is at a point, in lengths.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Lay {
    /// Straight onto a plane.
    Flat,
    /// Rolled on a cylinder of this radius about the frame's z.
    Round(f64),
    /// From the side the surface faces most, along the frame's axes.
    Box,
}

/// [`Lay`] and its frame: `x` to the right and `y` upward on a plane; for a round one the
/// angle counts from `x` towards `y` and `z` is upward.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Mapping {
    pub lay: Lay,
    pub o: Vec3,
    pub x: Vec3,
    pub y: Vec3,
    pub z: Vec3,
}

impl Mapping {
    /// The body's own axes, from the side each place faces.
    pub fn boxed() -> Mapping {
        Mapping {
            lay: Lay::Box,
            o: Vec3::ZERO,
            x: Vec3::new(1.0, 0.0, 0.0),
            y: Vec3::new(0.0, 1.0, 0.0),
            z: Vec3::new(0.0, 0.0, 1.0),
        }
    }

    /// Onto a plane facing `n`, upright as near to `up` as it goes.
    pub fn flat(o: Vec3, n: Vec3, up: Vec3) -> Mapping {
        let n = n / n.length().max(1e-300);
        let side = up.cross(n);
        let x = match side.length() > 1e-6 {
            true => side / side.length(),
            false => {
                let a = if n.x.abs() < 0.9 {
                    Vec3::new(1.0, 0.0, 0.0)
                } else {
                    Vec3::new(0.0, 1.0, 0.0)
                };
                let s = a - n * a.dot(n);
                s / s.length()
            }
        };
        Mapping {
            lay: Lay::Flat,
            o,
            x,
            y: n.cross(x),
            z: n,
        }
    }

    /// Where `p`, whose surface faces `n`, is on the picture, and which ways to the right and
    /// upward are there.
    pub fn place(&self, p: Vec3, n: Vec3) -> ([f64; 2], Vec3, Vec3) {
        let d = p - self.o;
        match self.lay {
            Lay::Flat => ([d.dot(self.x), d.dot(self.y)], self.x, self.y),
            Lay::Round(r) => {
                let (a, b) = (d.dot(self.x), d.dot(self.y));
                let t = b.atan2(a);
                let right = self.y * t.cos() - self.x * t.sin();
                ([r * t, d.dot(self.z)], right, self.z)
            }
            Lay::Box => {
                let c = [n.dot(self.x), n.dot(self.y), n.dot(self.z)];
                let most = (0..3).max_by(|i, j| c[*i].abs().total_cmp(&c[*j].abs()));
                self.side(d, most.unwrap_or(2), c)
            }
        }
    }

    /// [`Lay::Box`] as seen along axis `k`, a surface that faces `c`.
    fn side(&self, d: Vec3, k: usize, c: [f64; 3]) -> ([f64; 2], Vec3, Vec3) {
        let s = if c[k] < 0.0 { -1.0 } else { 1.0 };
        let (right, up) = match k {
            0 => (self.y * s, self.z),
            1 => (self.x * -s, self.z),
            _ => (self.x * s, self.y),
        };
        ([d.dot(right), d.dot(up)], right, up)
    }

    /// The sides of [`Lay::Box`] a place that faces `n` is seen from, and how much of each
    /// shows (they go over into one another where it turns); one for the others.
    fn sides(&self, p: Vec3, n: Vec3) -> Vec<(f64, [f64; 2], Vec3, Vec3)> {
        if self.lay != Lay::Box {
            let (q, r, u) = self.place(p, n);
            return vec![(1.0, q, r, u)];
        }
        let c = [n.dot(self.x), n.dot(self.y), n.dot(self.z)];
        let w = box_weights(c);
        let all: f64 = w.iter().sum();
        (0..3)
            .filter(|k| w[*k] > 0.0)
            .map(|k| {
                let (q, r, u) = self.side(p - self.o, k, c);
                (w[k] / all, q, r, u)
            })
            .collect()
    }

    /// The length round a cylinder; `None` for what does not close.
    pub fn round(&self) -> Option<f64> {
        match self.lay {
            Lay::Round(r) => Some(TAU * r),
            _ => None,
        }
    }
}

/// How much each side of [`Lay::Box`] shows of a surface that faces `c`.
pub fn box_weights(c: [f64; 3]) -> [f64; 3] {
    c.map(|v| (v.abs() - 0.45).max(0.0).powi(3))
}

/// A tile laid over a face again and again.
#[derive(Clone, Debug, PartialEq)]
pub struct Texture {
    pub picture: Arc<Picture>,
    /// How long and high a tile is.
    pub size: [f64; 2],
    /// Degrees against the clock.
    pub turn: f64,
    /// How high the highest of a pattern stands.
    pub depth: f64,
    /// It has the colours itself; else it makes the surface's lighter and darker.
    pub own: bool,
}

/// A picture stuck on a face.
#[derive(Clone, Debug, PartialEq)]
pub struct Decal {
    pub picture: Arc<Picture>,
    pub map: Mapping,
    /// Its middle on the map.
    pub at: [f64; 2],
    /// Its width and height.
    pub size: [f64; 2],
    pub turn: f64,
    /// How strongly it covers what is under it, 0 to 1.
    pub strength: f64,
    /// A flat one covers only what is this near to its plane; all where it is 0.
    pub reach: f64,
}

impl Decal {
    /// Where on it (0 to 1 each way) the point `q` of its map is; `None` beside it.
    fn on(&self, q: [f64; 2]) -> Option<[f64; 2]> {
        let mut u = q[0] - self.at[0];
        if let Some(round) = self.map.round() {
            u -= (u / round).round() * round;
        }
        let v = q[1] - self.at[1];
        let (s, c) = self.turn.to_radians().sin_cos();
        let (a, b) = (c * u + s * v, c * v - s * u);
        let t = [a / self.size[0] + 0.5, b / self.size[1] + 0.5];
        t.iter().all(|k| (0.0..=1.0).contains(k)).then_some(t)
    }

    /// Where on it the point `p` of a surface that faces `n` is; `None` where it does not lie.
    fn here(&self, p: Vec3, n: Vec3) -> Option<[f64; 2]> {
        if self.map.lay == Lay::Flat {
            let off = (p - self.map.o).dot(self.map.z).abs();
            if n.dot(self.map.z) < 0.2 || (self.reach > 0.0 && off > self.reach) {
                return None;
            }
        }
        self.on(self.map.place(p, n).0)
    }

    pub fn covers(&self, p: Vec3, n: Vec3) -> bool {
        self.here(p, n).is_some()
    }

    /// Its outline, closed, on the plane or the cylinder it lies on.
    pub fn rim(&self) -> Vec<Vec3> {
        let (s, c) = self.turn.to_radians().sin_cos();
        let [w, h] = self.size.map(|v| 0.5 * v);
        let corners = [[-w, -h], [w, -h], [w, h], [-w, h], [-w, -h]];
        let m = &self.map;
        let put = |[a, b]: [f64; 2]| {
            let (u, v) = (self.at[0] + c * a - s * b, self.at[1] + s * a + c * b);
            match m.lay {
                Lay::Round(r) => {
                    let t = u / r;
                    m.o + m.x * (r * t.cos()) + m.y * (r * t.sin()) + m.z * v
                }
                _ => m.o + m.x * u + m.y * v,
            }
        };
        let side = |k: [[f64; 2]; 2]| {
            (0..24).map(move |i| [0, 1].map(|j| k[0][j] + (k[1][j] - k[0][j]) * i as f64 / 24.0))
        };
        let pts = corners.windows(2).flat_map(|k| side([k[0], k[1]]));
        pts.chain([corners[0]]).map(put).collect()
    }
}

/// The look of one face.
#[derive(Clone, Debug, PartialEq)]
pub struct Skin {
    pub material: Material,
    pub map: Mapping,
    pub texture: Option<Texture>,
    pub decals: Vec<Decal>,
}

/// A colour as shown to light, as the materials have it.
pub fn light_of(c: f64) -> f64 {
    c.max(0.0).powf(2.2)
}

impl Skin {
    /// The length of a tile along the face: a whole number of them goes round a cylinder.
    pub fn tile(&self) -> Option<[f64; 2]> {
        let t = self.texture.as_ref()?;
        let [mut w, h] = t.size;
        if let (Some(round), true) = (self.map.round(), t.turn == 0.0) {
            w = round / (round / w).round().max(1.0);
        }
        Some([w, h])
    }

    /// The material at the point `p` of a surface that faces `n`, and the normal there with the
    /// pattern's unevenness.
    pub fn at(&self, p: Vec3, n: Vec3) -> (Material, Vec3) {
        let mut m = self.material;
        let mut normal = n;
        if let (Some(t), Some([w, h])) = (&self.texture, self.tile()) {
            let (s, c) = t.turn.to_radians().sin_cos();
            let mut shade = [0.0; 3];
            let mut tilt = Vec3::ZERO;
            for (k, [a, b], right, up) in self.map.sides(p, n) {
                let (u, v) = ((c * a + s * b) / w, (c * b - s * a) / h);
                let here = t.picture.at(u, v, true);
                (0..3).for_each(|i| shade[i] += k * here[i]);
                if t.depth > 0.0 {
                    let [e, f] = t.picture.size.map(|s| 1.0 / s as f64);
                    let high = |u: f64, v: f64| t.picture.at(u, v, true)[3];
                    let du = (high(u + e, v) - high(u - e, v)) / (2.0 * e * w);
                    let dv = (high(u, v + f) - high(u, v - f)) / (2.0 * f * h);
                    let (da, db) = (c * du - s * dv, s * du + c * dv);
                    tilt += (right * da + up * db) * (k * t.depth);
                }
            }
            for (c, by) in m.color.iter_mut().zip(shade) {
                *c = match t.own {
                    true => light_of(by),
                    false => (*c * light_of(2.0 * by)).min(1.0),
                };
            }
            let out = n - tilt;
            normal = out / out.length().max(1e-300);
        }
        for d in &self.decals {
            let Some([u, v]) = d.here(p, n) else {
                continue;
            };
            let c = d.picture.at(u, v, false);
            let k = c[3] * d.strength;
            for (was, now) in m.color.iter_mut().zip(c) {
                *was += (light_of(now) - *was) * k;
            }
            m.metallic *= 1.0 - k;
            m.clear *= 1.0 - k;
            m.glow *= 1.0 - k;
            m.roughness += (0.45 - m.roughness) * k;
        }
        (m, normal)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn skin(texture: Option<Texture>, map: Mapping) -> Skin {
        Skin {
            material: Material {
                color: [0.5; 3],
                ..Material::default()
            },
            map,
            texture,
            decals: Vec::new(),
        }
    }

    /// Four points: red, green over blue, white.
    fn four() -> Arc<Picture> {
        let c = [[255, 0, 0], [0, 255, 0], [0, 0, 255], [255, 255, 255]];
        Arc::new(Picture {
            size: [2, 2],
            rgba: c.iter().flat_map(|c| [c[0], c[1], c[2], 255]).collect(),
        })
    }

    #[test]
    fn tiles_go_on_into_themselves() {
        for p in Pattern::ALL {
            let t = p.tile();
            let n = ACROSS;
            let at = |x: usize, y: usize| t.rgba[4 * (y * n + x)] as i32;
            // what the last column is to the first is no more than columns beside one another
            let jump = |a: usize, b: usize| -> f64 {
                (0..n)
                    .map(|y| (at(a, y) - at(b, y)).abs() as f64)
                    .sum::<f64>()
                    / n as f64
            };
            let most = (0..n - 1).map(|x| jump(x, x + 1)).fold(0.0, f64::max);
            assert!(jump(n - 1, 0) <= most + 1.0, "{p:?}");
            let high: Vec<u8> = t.rgba.iter().skip(3).step_by(4).copied().collect();
            let (lo, hi) = (high.iter().min().unwrap(), high.iter().max().unwrap());
            assert!(hi - lo > 100, "{p:?} {lo} {hi}");
            assert_eq!(Pattern::named(p.name()), Some(p));
        }
    }

    #[test]
    fn a_picture_reads_from_left_to_right_from_outside() {
        let v = Vec3::new;
        let up = v(0.0, 0.0, 1.0);
        // on the front (facing -y) to the right is +x; on the top, with y upward, as well
        let front = Mapping::flat(Vec3::ZERO, v(0.0, -1.0, 0.0), up);
        assert!((front.x - v(1.0, 0.0, 0.0)).length() < 1e-12);
        assert!((front.y - up).length() < 1e-12);
        let top = Mapping::flat(Vec3::ZERO, up, v(0.0, 1.0, 0.0));
        assert!((top.x - v(1.0, 0.0, 0.0)).length() < 1e-12);
        // from every side of a box too: right, up and outward are a right-handed frame
        let b = Mapping::boxed();
        for n in [
            v(1.0, 0.0, 0.0),
            v(-1.0, 0.0, 0.0),
            v(0.0, 1.0, 0.0),
            v(0.0, -1.0, 0.0),
            v(0.0, 0.0, 1.0),
            v(0.0, 0.0, -1.0),
        ] {
            let (_, r, u) = b.place(v(1.0, 2.0, 3.0), n);
            assert!((r.cross(u) - n).length() < 1e-12, "{n:?}");
        }
        // round a pin: seen from the front the angle grows to the right
        let pin = Mapping {
            lay: Lay::Round(5.0),
            ..b
        };
        let (q, r, _) = pin.place(v(0.0, -5.0, 2.0), v(0.0, -1.0, 0.0));
        assert!((q[0] + 5.0 * PI / 2.0).abs() < 1e-9 && (q[1] - 2.0).abs() < 1e-12);
        assert!((r - v(1.0, 0.0, 0.0)).length() < 1e-12);
    }

    #[test]
    fn a_decal_lies_where_it_is_put_and_nowhere_else() {
        let v = Vec3::new;
        let map = Mapping::flat(Vec3::ZERO, v(0.0, 0.0, 1.0), v(0.0, 1.0, 0.0));
        let mut s = skin(None, map);
        s.decals.push(Decal {
            picture: four(),
            map,
            at: [10.0, 0.0],
            size: [4.0, 2.0],
            turn: 0.0,
            strength: 1.0,
            reach: 0.0,
        });
        let n = v(0.0, 0.0, 1.0);
        let at = |s: &Skin, x: f64, y: f64| s.at(v(x, y, 0.0), n).0.color;
        // its upper left is red, its lower left blue; beside it is the surface
        assert!(at(&s, 8.1, 0.9)[0] > 0.9 && at(&s, 8.1, 0.9)[2] < 0.1);
        assert!(at(&s, 8.1, -0.9)[2] > 0.9 && at(&s, 8.1, -0.9)[0] < 0.1);
        assert_eq!(at(&s, 7.9, 0.0), [0.5; 3]);
        // turned a quarter against the clock its upper left comes to the lower left
        s.decals[0].turn = 90.0;
        assert!(at(&s, 9.1, -1.9)[0] > 0.9, "{:?}", at(&s, 9.1, -1.9));
        // (not on the other side)
        let back = s.at(v(10.0, 0.0, 0.0), v(0.0, 0.0, -1.0)).0.color;
        assert_eq!(back, [0.5; 3]);
    }

    #[test]
    fn a_decal_goes_over_the_seam_of_a_pin() {
        let v = Vec3::new;
        let map = Mapping {
            lay: Lay::Round(10.0),
            ..Mapping::boxed()
        };
        let mut s = skin(None, map);
        s.decals.push(Decal {
            picture: four(),
            map,
            at: [10.0 * PI, 0.0],
            size: [8.0, 8.0],
            turn: 0.0,
            strength: 1.0,
            reach: 0.0,
        });
        let at = |t: f64| {
            let n = v(t.cos(), t.sin(), 0.0);
            s.at(n * 10.0 + v(0.0, 0.0, 1.9), n).0.color
        };
        assert!(at(PI - 0.3)[0] > 0.9 && at(PI - 0.3)[1] < 0.1);
        assert!(at(-PI + 0.3)[1] > 0.9 && at(-PI + 0.3)[0] < 0.1);
        assert_eq!(at(0.0), [0.5; 3]);
    }

    #[test]
    fn a_pattern_tilts_the_normal_and_closes_round_a_pin() {
        let v = Vec3::new;
        let tile = |p: Pattern| Texture {
            picture: p.tile(),
            size: [p.usual().0 * p.marks(); 2],
            turn: 0.0,
            depth: p.usual().1,
            own: false,
        };
        let n = v(0.0, 0.0, 1.0);
        let s = skin(Some(tile(Pattern::Knurled)), Mapping::boxed());
        let (mut most, mut mean) = (0.0f64, Vec3::ZERO);
        for k in 0..400 {
            let t = k as f64;
            let (_, m) = s.at(v(0.173 * t, 0.061 * t, 0.0), n);
            most = most.max(m.cross(n).length());
            mean += m * (1.0 / 400.0);
        }
        assert!(most > 0.3, "{most}");
        // (as much one way as the other)
        assert!(mean.cross(n).length() < 0.05, "{mean:?}");
        let pin = Mapping {
            lay: Lay::Round(7.0),
            ..Mapping::boxed()
        };
        let s = skin(Some(tile(Pattern::Knurled)), pin);
        let w = s.tile().unwrap()[0];
        let round = TAU * 7.0 / w;
        assert!((round - round.round()).abs() < 1e-9 && (w - 12.0).abs() < 2.0);
    }
}
