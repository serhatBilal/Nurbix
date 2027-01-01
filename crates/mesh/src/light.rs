//! The light round a scene: a map of it in every direction, read from a Radiance `.hdr`
//! picture or painted by the program as the lamps of a photo studio, and drawn from so that
//! its bright places are found.

use nurbix_nurbs::Vec3;
use std::f64::consts::PI;

/// Light from every direction: an equirectangular picture, its top row straight above, its
/// middle column along +X, its columns going round clockwise seen from above.
#[derive(Clone, Debug, PartialEq)]
pub struct Env {
    pub size: [usize; 2],
    pub rgb: Vec<[f32; 3]>,
}

fn lum(c: [f64; 3]) -> f64 {
    0.2126 * c[0] + 0.7152 * c[1] + 0.0722 * c[2]
}

impl Env {
    /// Where direction `d` (of unit length) is on the picture, 0 to 1 each way.
    pub fn place(d: Vec3) -> [f64; 2] {
        let u = 0.5 - d.y.atan2(d.x) / (2.0 * PI);
        let v = d.z.clamp(-1.0, 1.0).acos() / PI;
        [u, v]
    }

    /// The direction of a place on the picture.
    pub fn way([u, v]: [f64; 2]) -> Vec3 {
        let (phi, t) = ((0.5 - u) * 2.0 * PI, v * PI);
        Vec3::new(t.sin() * phi.cos(), t.sin() * phi.sin(), t.cos())
    }

    /// Painted: what comes from each direction.
    pub fn painted(size: [usize; 2], of: impl Fn(Vec3) -> [f64; 3]) -> Env {
        let [w, h] = size;
        let at = |k: usize| {
            let (x, y) = (k % w, k / w);
            let d = Env::way([(x as f64 + 0.5) / w as f64, (y as f64 + 0.5) / h as f64]);
            of(d).map(|c| c as f32)
        };
        Env {
            size,
            rgb: (0..w * h).map(at).collect(),
        }
    }

    fn cell(&self, x: usize, y: usize) -> [f64; 3] {
        self.rgb[y * self.size[0] + x].map(f64::from)
    }

    /// What comes from direction `d`, by the point of the picture it is in.
    pub fn plain(&self, d: Vec3) -> [f64; 3] {
        let [w, h] = self.size;
        let [u, v] = Env::place(d);
        let x = ((u * w as f64) as usize).min(w - 1);
        let y = ((v * h as f64) as usize).min(h - 1);
        self.cell(x, y)
    }

    /// The same, smooth from point to point: for the eye.
    pub fn smooth(&self, d: Vec3) -> [f64; 3] {
        let [w, h] = self.size;
        let [u, v] = Env::place(d);
        let (x, y) = (u * w as f64 - 0.5, (v * h as f64 - 0.5).max(0.0));
        let (fx, fy) = (x - x.floor(), y - y.floor());
        let x0 = x.floor().rem_euclid(w as f64) as usize % w;
        let y0 = (y as usize).min(h - 1);
        let (x1, y1) = ((x0 + 1) % w, (y0 + 1).min(h - 1));
        let [a, b, c, d] = [(x0, y0), (x1, y0), (x0, y1), (x1, y1)].map(|(x, y)| self.cell(x, y));
        std::array::from_fn(|k| {
            (a[k] * (1.0 - fx) + b[k] * fx) * (1.0 - fy) + (c[k] * (1.0 - fx) + d[k] * fx) * fy
        })
    }

    /// How much light falls on a table in it (its brightness).
    pub fn on_table(&self) -> f64 {
        let [w, h] = self.size;
        let row = |y: usize| {
            // (the cosine times the solid angle over the row, as far as it is above)
            let at = |y: usize| (y as f64 / h as f64 * PI).min(0.5 * PI).sin().powi(2);
            let k = (at(y + 1) - at(y)) * PI / w as f64;
            let sum = |y: usize| (0..w).map(|x| lum(self.cell(x, y))).sum::<f64>();
            if k > 0.0 {
                k * sum(y)
            } else {
                0.0
            }
        };
        (0..h).map(row).sum()
    }

    /// The same light so strong that a table in it is as bright as in daylight, whatever the
    /// picture was taken with.
    pub fn evened(mut self) -> Env {
        let by = (3.3 / self.on_table().max(1e-6)) as f32;
        self.rgb.iter_mut().flatten().for_each(|c| *c *= by);
        self
    }

    /// From a Radiance picture (`.hdr`, `.pic`).
    pub fn read_hdr(data: &[u8]) -> Result<Env, String> {
        let bad = || "not a Radiance picture (.hdr), or not all of one".to_string();
        if !(data.starts_with(b"#?")) {
            return Err(bad());
        }
        // the header: lines up to an empty one, then the size
        let mut at = 0;
        let mut line = || -> Option<&[u8]> {
            let rest = data.get(at..)?;
            let n = rest.iter().take(4096).position(|b| *b == b'\n')?;
            at += n + 1;
            Some(rest[..n].strip_suffix(b"\r").unwrap_or(&rest[..n]))
        };
        let mut exposure = 1.0f64;
        loop {
            let l = line().ok_or_else(bad)?;
            if l.is_empty() {
                break;
            }
            let l = String::from_utf8_lossy(l);
            if let Some(f) = l.strip_prefix("FORMAT=") {
                if f.trim() != "32-bit_rle_rgbe" {
                    return Err(bad());
                }
            } else if let Some(e) = l.strip_prefix("EXPOSURE=") {
                let e: f64 = e.trim().parse().map_err(|_| bad())?;
                if e.is_finite() && e > 0.0 {
                    exposure *= e;
                }
            }
        }
        let size = line().ok_or_else(bad)?;
        let size = String::from_utf8_lossy(size).to_string();
        let words: Vec<&str> = size.split_whitespace().collect();
        let [ya, h, xa, w] = words[..] else {
            return Err(bad());
        };
        if !matches!(ya, "-Y" | "+Y") || !matches!(xa, "+X" | "-X") {
            return Err(bad());
        }
        let side = |s: &str| s.parse().ok().filter(|n: &usize| (1..=32768).contains(n));
        let (Some(w), Some(h)) = (side(w), side(h)) else {
            return Err(bad());
        };
        if w * h > 1 << 26 {
            return Err("the picture is too large: take one of at most 8192 × 4096 points".into());
        }
        let mut rest = &data[at..];
        // (room is taken row by row: a short file may tell of a large picture)
        let mut rgb = Vec::new();
        let mut row = vec![[0u8; 4]; w];
        for _ in 0..h {
            rest = scanline(rest, &mut row).ok_or_else(bad)?;
            rgb.extend(row.iter().map(|[r, g, b, e]| {
                if *e == 0 {
                    return [0.0; 3];
                }
                let k = 2f64.powi(i32::from(*e) - 136) / exposure;
                [*r, *g, *b].map(|c| ((f64::from(c) + 0.5) * k) as f32)
            }));
        }
        if ya == "+Y" {
            rgb = rgb.chunks(w).rev().flatten().copied().collect();
        }
        if xa == "-X" {
            rgb.chunks_mut(w).for_each(<[_]>::reverse);
        }
        Ok(Env { size: [w, h], rgb })
    }

    /// As a Radiance picture, its rows one after another as they are.
    pub fn write_hdr(&self) -> Vec<u8> {
        let [w, h] = self.size;
        let mut out = format!("#?RADIANCE\nFORMAT=32-bit_rle_rgbe\n\n-Y {h} +X {w}\n").into_bytes();
        for c in &self.rgb {
            let most = c.iter().fold(0f32, |a, b| a.max(*b));
            if most < 1e-32 {
                out.extend([0; 4]);
                continue;
            }
            // most = f · 2^e, f from a half to one
            let mut e = most.log2().floor() as i32 + 1;
            if most / 2f32.powi(e) >= 1.0 {
                e += 1;
            }
            let k = 2f32.powi(8 - e);
            out.extend(c.map(|x| (x * k).clamp(0.0, 255.0) as u8));
            out.push((e + 128).clamp(0, 255) as u8);
        }
        out
    }
}

/// One row of a Radiance picture; what is left of the file.
fn scanline<'a>(data: &'a [u8], row: &mut [[u8; 4]]) -> Option<&'a [u8]> {
    let w = row.len();
    let head: [u8; 4] = data.get(..4)?.try_into().ok()?;
    let mut at = 0;
    if (8..32768).contains(&w) && head[0] == 2 && head[1] == 2 && head[2] < 128 {
        // the four parts one after another, each in runs
        if usize::from(head[2]) << 8 | usize::from(head[3]) != w {
            return None;
        }
        at = 4;
        for k in 0..4 {
            let mut x = 0;
            while x < w {
                let n = usize::from(*data.get(at)?);
                at += 1;
                if n > 128 {
                    let n = n - 128;
                    let v = *data.get(at)?;
                    at += 1;
                    for p in row.get_mut(x..x + n)? {
                        p[k] = v;
                    }
                    x += n;
                } else {
                    let of = data.get(at..at + n)?;
                    at += n;
                    for (p, v) in row.get_mut(x..x + n)?.iter_mut().zip(of) {
                        p[k] = *v;
                    }
                    x += n;
                    if n == 0 {
                        return None;
                    }
                }
            }
        }
        return Some(&data[at..]);
    }
    // points as they are, or the older runs of the point before
    let (mut x, mut shift) = (0, 0);
    while x < w {
        let p: [u8; 4] = data.get(at..at + 4)?.try_into().ok()?;
        at += 4;
        if p[..3] == [1, 1, 1] {
            let n = usize::from(p[3]).checked_shl(shift)?;
            let was = *row.get(x.checked_sub(1)?)?;
            row.get_mut(x..x.checked_add(n)?)?.fill(was);
            x += n;
            shift += 8;
            if shift > 16 {
                return None;
            }
        } else {
            row[x] = p;
            x += 1;
            shift = 0;
        }
    }
    Some(&data[at..])
}

/// Where light comes from, to draw directions by: the brighter a place, the more often.
#[derive(Clone, Debug)]
pub struct Shares {
    size: [usize; 2],
    /// The share of the rows up to each one, and in each row that of its points.
    rows: Vec<f32>,
    cells: Vec<f32>,
}

impl Shares {
    /// Of light that is `of(x, y)` strong in cell `x`, `y` of `size`.
    pub fn new(size: [usize; 2], of: impl Fn(usize, usize) -> f64) -> Shares {
        let [w, h] = size;
        let mut cells = Vec::with_capacity(w * h);
        let mut sums = Vec::with_capacity(h);
        for y in 0..h {
            // (rows near the poles are short)
            let (a, b) = (y as f64 / h as f64 * PI, (y + 1) as f64 / h as f64 * PI);
            let band = a.cos() - b.cos();
            let from = cells.len();
            let mut sum = 0.0;
            for x in 0..w {
                sum += of(x, y).max(0.0);
                cells.push(sum as f32);
            }
            for (k, c) in cells[from..].iter_mut().enumerate() {
                *c = match sum > 0.0 {
                    true => (f64::from(*c) / sum) as f32,
                    false => (k + 1) as f32 / w as f32,
                };
            }
            cells[from + w - 1] = 1.0;
            sums.push(sum * band);
        }
        let all: f64 = sums.iter().sum();
        let mut up = 0.0;
        let mut rows: Vec<f32> = (sums.iter().enumerate())
            .map(|(y, s)| {
                up += s;
                match all > 0.0 {
                    true => (up / all) as f32,
                    false => (y + 1) as f32 / h as f32,
                }
            })
            .collect();
        rows[h - 1] = 1.0;
        Shares { size, rows, cells }
    }

    /// Of a map's light.
    pub fn of(e: &Env) -> Shares {
        Shares::new(e.size, |x, y| lum(e.cell(x, y)))
    }

    /// The share of cell `k` of a list of sums, and that before it.
    fn step(sums: &[f32], k: usize) -> (f64, f64) {
        let before = k.checked_sub(1).map_or(0.0, |k| f64::from(sums[k]));
        (before, f64::from(sums[k]) - before)
    }

    /// How close directions are drawn in cell `x`, `y`: per unit of solid angle.
    fn density(&self, x: usize, y: usize) -> f64 {
        let [w, h] = self.size;
        let (_, row) = Shares::step(&self.rows, y);
        let (_, cell) = Shares::step(&self.cells[y * w..(y + 1) * w], x);
        let (a, b) = (y as f64 / h as f64 * PI, (y + 1) as f64 / h as f64 * PI);
        let angle = (a.cos() - b.cos()) * 2.0 * PI / w as f64;
        row * cell / angle
    }

    /// The same of direction `d`.
    pub fn density_of(&self, d: Vec3) -> f64 {
        let [w, h] = self.size;
        let [u, v] = Env::place(d);
        let x = ((u * w as f64) as usize).min(w - 1);
        let y = ((v * h as f64) as usize).min(h - 1);
        self.density(x, y)
    }

    /// A direction drawn by two numbers from 0 to 1, and how close they are drawn there.
    pub fn draw(&self, u: f64, v: f64) -> (Vec3, f64) {
        let [w, h] = self.size;
        let pick = |sums: &[f32], u: f64| {
            let k = sums.partition_point(|s| f64::from(*s) <= u);
            let k = k.min(sums.len() - 1);
            let (before, share) = Shares::step(sums, k);
            let part = match share > 0.0 {
                true => ((u - before) / share).clamp(0.0, 1.0),
                false => 0.5,
            };
            (k, part)
        };
        let (y, fy) = pick(&self.rows, v);
        let (x, fx) = pick(&self.cells[y * w..(y + 1) * w], u);
        // (even in solid angle within a cell)
        let (a, b) = (y as f64 / h as f64 * PI, (y + 1) as f64 / h as f64 * PI);
        let z = a.cos() + (b.cos() - a.cos()) * fy;
        let phi = (0.5 - (x as f64 + fx) / w as f64) * 2.0 * PI;
        let r = (1.0 - z * z).max(0.0).sqrt();
        let d = Vec3::new(r * phi.cos(), r * phi.sin(), z);
        (d, self.density(x, y))
    }
}

/// A lamp with a flat face far away: a soft box.
struct Lamp {
    /// Round from the middle of the map, and up, in degrees.
    at: [f64; 2],
    /// Half of its width and height, as seen from the model (tangents).
    half: [f64; 2],
    light: [f64; 3],
    /// How far its edge fades, as a share of its size.
    soft: f64,
}

impl Lamp {
    fn lit(&self, d: Vec3) -> f64 {
        let [a, e] = self.at.map(f64::to_radians);
        let to = Vec3::new(e.cos() * a.cos(), e.cos() * a.sin(), e.sin());
        let right = Vec3::new(-a.sin(), a.cos(), 0.0);
        let up = to.cross(right);
        let k = d.dot(to);
        if k <= 0.0 {
            return 0.0;
        }
        let edge = |x: f64, half: f64| {
            let t = ((1.0 - x.abs() / half) / self.soft.max(1e-3)).clamp(0.0, 1.0);
            t * t * (3.0 - 2.0 * t)
        };
        edge(d.dot(right) / k, self.half[0]) * edge(d.dot(up) / k, self.half[1])
    }
}

/// The light the program brings along.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Studio {
    Daylight,
    Overcast,
    Evening,
    Softboxes,
    White,
    Dark,
}

impl Studio {
    pub const ALL: [Studio; 6] = [
        Studio::Daylight,
        Studio::Overcast,
        Studio::Evening,
        Studio::Softboxes,
        Studio::White,
        Studio::Dark,
    ];

    pub fn name(self) -> &'static str {
        match self {
            Studio::Daylight => "Daylight",
            Studio::Overcast => "Overcast",
            Studio::Evening => "Evening sun",
            Studio::Softboxes => "Studio, soft lamps",
            Studio::White => "Studio, white",
            Studio::Dark => "Studio, dark",
        }
    }

    pub fn named(name: &str) -> Option<Studio> {
        Studio::ALL.into_iter().find(|s| s.name() == name)
    }

    /// Whether its lamps are set up round the one who looks, as in a studio, and not round the
    /// model as the sky is.
    pub fn follows(self) -> bool {
        matches!(self, Studio::Softboxes | Studio::White | Studio::Dark)
    }

    /// The sun in it: how strong, how high (degrees), its colour; none in a studio.
    pub fn sun(self) -> Option<(f64, f64, [f64; 3])> {
        match self {
            Studio::Daylight => Some((3.0, 45.0, [1.0; 3])),
            Studio::Evening => Some((3.2, 12.0, [1.0, 0.62, 0.32])),
            _ => None,
        }
    }

    /// Its map, for one looking along −X at the model (from the middle of the map).
    pub fn map(self) -> Env {
        let white = |k: f64| [k; 3];
        let size = [512, 256];
        let room = |lamps: Vec<Lamp>, walls: fn(Vec3) -> [f64; 3]| {
            Env::painted(size, move |d| {
                let mut c = walls(d);
                for l in &lamps {
                    let k = l.lit(d);
                    c = std::array::from_fn(|i| c[i] * (1.0 - k) + l.light[i] * k);
                }
                c
            })
        };
        let between = |a: [f64; 3], b: [f64; 3], t: f64| -> [f64; 3] {
            std::array::from_fn(|k| a[k] + (b[k] - a[k]) * t)
        };
        let lamp = |at, half, light, soft| Lamp {
            at,
            half,
            light,
            soft,
        };
        match self {
            Studio::Daylight => Env::painted(size, |d| crate::render::sky(0.6, d)),
            // (three times as bright above as at the horizon, as a covered sky is)
            Studio::Overcast => Env::painted(size, |d| match d.z < 0.0 {
                true => [0.22, 0.22, 0.21],
                false => {
                    let k = 1.25 * (1.0 + 2.0 * d.z) / 3.0;
                    [0.95 * k, 0.98 * k, 1.03 * k]
                }
            }),
            Studio::Evening => Env::painted(size, |d| {
                if d.z < 0.0 {
                    return [0.13, 0.10, 0.09];
                }
                let t = d.z.sqrt();
                let sky = between([0.95, 0.55, 0.33], [0.14, 0.21, 0.42], t.powf(0.7));
                // (brighter towards the sun, which is at the middle of the map)
                let near = (d.dot(Vec3::new(0.98, 0.0, 0.2))).max(0.0).powi(6);
                between(sky, [1.9, 1.05, 0.5], 0.6 * near * (1.0 - 0.6 * t))
            }),
            Studio::Softboxes => room(
                vec![
                    lamp([48.0, 42.0], [0.52, 0.52], white(4.6), 0.25),
                    lamp([-62.0, 22.0], [0.34, 0.62], white(1.5), 0.35),
                    lamp([172.0, 38.0], [0.8, 0.18], white(3.2), 0.3),
                ],
                |d| [0.20 + 0.10 * d.z; 3],
            ),
            Studio::White => room(
                vec![
                    lamp([20.0, 78.0], [1.0, 1.0], white(1.7), 0.5),
                    lamp([75.0, 20.0], [0.45, 0.8], white(1.5), 0.5),
                    lamp([-115.0, 15.0], [0.25, 0.9], white(0.2), 0.6),
                ],
                |d| [0.72 + 0.10 * d.z; 3],
            ),
            Studio::Dark => room(
                vec![
                    lamp([112.0, 28.0], [0.20, 1.1], white(5.5), 0.2),
                    lamp([-118.0, 24.0], [0.16, 1.1], [3.8, 4.3, 5.2], 0.2),
                    lamp([8.0, 74.0], [0.9, 0.22], white(1.7), 0.3),
                ],
                |d| [0.020 + 0.010 * d.z; 3],
            ),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn places_on_the_map_and_directions_go_both_ways() {
        for k in 0..200 {
            let at = [
                (k as f64 * 0.137) % 1.0,
                0.01 + 0.98 * ((k as f64 * 0.311) % 1.0),
            ];
            let back = Env::place(Env::way(at));
            assert!((at[0] - back[0]).abs() < 1e-9 && (at[1] - back[1]).abs() < 1e-9);
        }
        // the middle is ahead, what is right of it is to the right of one who looks that way
        assert!((Env::way([0.5, 0.5]) - Vec3::new(1.0, 0.0, 0.0)).length() < 1e-12);
        assert!(Env::way([0.6, 0.5]).y < 0.0);
        assert!(Env::way([0.5, 0.1]).z > 0.9);
    }

    /// A map with a small bright lamp.
    fn lamp() -> Env {
        Env::painted([64, 32], |d| match d.dot(Vec3::new(0.6, 0.0, 0.8)) > 0.97 {
            true => [50.0, 40.0, 30.0],
            false => [0.1, 0.2, 0.3],
        })
    }

    #[test]
    fn directions_are_drawn_as_close_as_told_and_give_the_light_there_is() {
        let e = lamp();
        let s = Shares::of(&e);
        // the densities add up to one over all directions
        let [w, h] = e.size;
        let n = 4;
        let mut sum = 0.0;
        for y in 0..h * n {
            for x in 0..w * n {
                let d = Env::way([
                    (x as f64 + 0.5) / (w * n) as f64,
                    (y as f64 + 0.5) / (h * n) as f64,
                ]);
                let angle =
                    (1.0 - d.z * d.z).sqrt() * PI / (h * n) as f64 * 2.0 * PI / (w * n) as f64;
                sum += s.density_of(d) * angle;
            }
        }
        assert!((sum - 1.0).abs() < 1e-3, "{sum}");
        // the light on a table, by drawn directions and by adding up the map
        let mut by_cells = 0.0;
        for y in 0..h {
            let (a, b) = (y as f64 / h as f64 * PI, (y + 1) as f64 / h as f64 * PI);
            let angle = (a.cos() - b.cos()) * 2.0 * PI / w as f64;
            for x in 0..w {
                let z = (0.5 * (a.cos() + b.cos())).max(0.0);
                by_cells += lum(e.cell(x, y)) * angle * z;
            }
        }
        let m = 4096;
        let mut drawn = 0.0;
        for k in 0..m {
            let (u, v) = (
                (k as f64 + 0.5) / m as f64,
                (k as f64 * 0.618_033_988_75) % 1.0,
            );
            let (d, close) = s.draw(u, v);
            assert!((close / s.density_of(d) - 1.0).abs() < 1e-6);
            drawn += lum(e.plain(d)) * d.z.max(0.0) / close / m as f64;
        }
        assert!((drawn / by_cells - 1.0).abs() < 0.01, "{drawn} {by_cells}");
        assert!((drawn / e.on_table() - 1.0).abs() < 0.01);
        assert!((e.evened().on_table() - 3.3).abs() < 1e-3);
    }

    #[test]
    fn a_dark_map_is_drawn_from_evenly() {
        let s = Shares::of(&Env::painted([8, 4], |_| [0.0; 3]));
        for (u, v) in [(0.0, 0.0), (0.3, 0.6), (0.999, 0.999)] {
            let (d, close) = s.draw(u, v);
            assert!(d.length().is_finite() && close.is_finite());
        }
    }

    #[test]
    fn radiance_pictures_are_read() {
        let e = lamp();
        let close = |a: &Env, b: &Env| {
            assert_eq!(a.size, b.size);
            for (p, q) in a.rgb.iter().zip(&b.rgb) {
                let most = p.iter().fold(0f32, |m, x| m.max(*x));
                for k in 0..3 {
                    assert!((p[k] - q[k]).abs() <= most / 120.0, "{p:?} {q:?}");
                }
            }
        };
        let flat = e.write_hdr();
        close(&e, &Env::read_hdr(&flat).unwrap());

        // the same with its rows in runs
        let [w, h] = e.size;
        let body = flat.len() - w * h * 4;
        let mut runs = flat[..body].to_vec();
        for row in flat[body..].chunks(w * 4) {
            runs.extend([2, 2, 0, w as u8]);
            for k in 0..4 {
                let part: Vec<u8> = row.iter().skip(k).step_by(4).copied().collect();
                let mut x = 0;
                while x < w {
                    let n = part[x..].iter().take_while(|v| **v == part[x]).count();
                    if n > 2 {
                        runs.extend([128 + n as u8, part[x]]);
                        x += n;
                    } else {
                        runs.extend([1, part[x]]);
                        x += 1;
                    }
                }
            }
        }
        assert!(runs.len() < flat.len() / 2);
        close(&e, &Env::read_hdr(&runs).unwrap());

        // the older runs: a point, and how often it goes on
        let old = b"#?RGBE\r\nEXPOSURE=2\r\n\r\n-Y 1 +X 6\r\n\x80\x40\x20\x81\x01\x01\x01\x04\x10\x10\x10\x80";
        let old = Env::read_hdr(old).unwrap();
        assert_eq!(old.size, [6, 1]);
        assert!(old.rgb[..5].iter().all(|c| *c == old.rgb[0]));
        assert!((old.rgb[0][0] - 0.5).abs() < 0.01, "{:?}", old.rgb[0]);

        // upside down and mirrored
        let text = String::from_utf8_lossy(&flat[..body]).to_string();
        let turned = text.replace("-Y", "+Y").replace("+X", "-X");
        let mut other = turned.into_bytes();
        other.extend(&flat[body..]);
        let other = Env::read_hdr(&other).unwrap();
        let back: Vec<[f32; 3]> = other.rgb.iter().rev().copied().collect();
        close(
            &e,
            &Env {
                size: e.size,
                rgb: back,
            },
        );

        // what is no such picture, or cut off, is said
        for n in [0, 5, 30, body, body + 7, runs.len() - 3] {
            assert!(Env::read_hdr(&runs[..n.min(runs.len())]).is_err(), "{n}");
        }
        for wrong in [
            &b"#?RADIANCE\n\n-Y 100000 +X 100000\n"[..],
            b"#?RADIANCE\n\n-Y 30000 +X 30000\n0000",
            b"#?RADIANCE\n\n-Y 0 +X 4\n",
            b"#?RADIANCE\nFORMAT=32-bit_rle_xyze\n\n-Y 1 +X 1\n0000",
            b"#?RADIANCE\n\n+X 4 -Y 4\n",
            b"#?RADIANCE\n\n-Y 1 +X 4\n\x01\x01\x01\x04",
            b"\x89PNG",
        ] {
            assert!(Env::read_hdr(wrong).is_err());
        }
    }

    #[test]
    fn every_studio_lights_a_table() {
        for s in Studio::ALL {
            let e = s.map();
            assert!(e.rgb.iter().flatten().all(|c| c.is_finite() && *c >= 0.0));
            let of = Shares::of(&e);
            let n = 2048;
            let light: f64 = (0..n)
                .map(|k| {
                    let (u, v) = ((k as f64 + 0.5) / n as f64, (k as f64 * 0.618_034) % 1.0);
                    let (d, close) = of.draw(u, v);
                    lum(e.plain(d)) * d.z.max(0.0) / close / n as f64
                })
                .sum();
            let sun = s.sun().map_or(0.0, |(k, up, _)| k * up.to_radians().sin());
            // (as bright as a grey card should come out, more or less)
            let light = light + sun;
            assert!((0.5..7.0).contains(&light), "{s:?}: {light}");
            println!("{s:?} {light:.2}");
            assert_eq!(Studio::named(s.name()), Some(s));
        }
    }
}
