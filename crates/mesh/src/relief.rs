//! Relief solids from a height map: a grey image or a table of numbers (OpenSCAD's
//! `surface()`), its heights on top, a flat base under them and walls round; a lithophane is
//! the same turned over in tone (dark thick, light thin) so that held to the light it shows the
//! picture.

use crate::TriMesh;
use nurbix_nurbs::Vec3;

/// Heights on a grid: `z[r * w + i]`, row 0 the top of the picture (the far side, largest y),
/// and the range the values are measured in (`lo` the lowest a value can be, `hi` the highest).
#[derive(Clone, Debug, PartialEq)]
pub struct HeightMap {
    pub w: usize,
    pub h: usize,
    pub z: Vec<f64>,
    pub lo: f64,
    pub hi: f64,
}

impl HeightMap {
    /// A grey image (`gray[r * w + i]`, 0 black to 255 white), measured 0 to 255.
    pub fn from_gray(w: usize, h: usize, gray: &[u8]) -> Option<HeightMap> {
        (w >= 2 && h >= 2 && gray.len() == w * h).then(|| HeightMap {
            w,
            h,
            z: gray.iter().map(|&g| g as f64).collect(),
            lo: 0.0,
            hi: 255.0,
        })
    }

    /// A table of numbers as OpenSCAD's `surface()` reads it: a row a line, the numbers
    /// separated by spaces, tabs, commas or semicolons, `#` starting a comment; every row as
    /// long as the first. Measured from its smallest number to its largest.
    pub fn read_table(text: &str) -> Result<HeightMap, String> {
        let mut rows: Vec<Vec<f64>> = Vec::new();
        for (n, line) in text.lines().enumerate() {
            let line = line.split('#').next().unwrap_or("").trim();
            if line.is_empty() {
                continue;
            }
            let row = line
                .split(|c: char| c.is_whitespace() || c == ',' || c == ';')
                .filter(|w| !w.is_empty())
                .map(|w| {
                    w.parse::<f64>()
                        .ok()
                        .filter(|v| v.is_finite())
                        .ok_or_else(|| format!("line {}: '{w}' is not a number", n + 1))
                })
                .collect::<Result<Vec<f64>, String>>()?;
            if let Some(first) = rows.first() {
                if row.len() != first.len() {
                    return Err(format!(
                        "line {}: {} numbers where the first row has {}",
                        n + 1,
                        row.len(),
                        first.len()
                    ));
                }
            }
            rows.push(row);
        }
        let (h, w) = (rows.len(), rows.first().map_or(0, |r| r.len()));
        if w < 2 || h < 2 {
            return Err("a table needs at least two rows of two numbers".into());
        }
        let z: Vec<f64> = rows.into_iter().flatten().collect();
        let lo = z.iter().copied().fold(f64::MAX, f64::min);
        let hi = z.iter().copied().fold(f64::MIN, f64::max);
        Ok(HeightMap { w, h, z, lo, hi })
    }

    /// The map at most `side` samples along its longer side: each new sample the mean of the
    /// old ones its cell covers (as they are when it is small enough).
    pub fn resampled(&self, side: usize) -> HeightMap {
        let side = side.max(2);
        if self.w.max(self.h) <= side {
            return self.clone();
        }
        let k = self.w.max(self.h) as f64 / side as f64;
        let (w, h) = (
            ((self.w as f64 / k).round() as usize).max(2),
            ((self.h as f64 / k).round() as usize).max(2),
        );
        let mut z = Vec::with_capacity(w * h);
        for r in 0..h {
            let (r0, r1) = (
                r * self.h / h,
                ((r + 1) * self.h / h).max(r * self.h / h + 1),
            );
            for i in 0..w {
                let (i0, i1) = (
                    i * self.w / w,
                    ((i + 1) * self.w / w).max(i * self.w / w + 1),
                );
                let mut sum = 0.0;
                for rr in r0..r1 {
                    for ii in i0..i1 {
                        sum += self.z[rr * self.w + ii];
                    }
                }
                z.push(sum / ((r1 - r0) * (i1 - i0)) as f64);
            }
        }
        HeightMap {
            w,
            h,
            z,
            lo: self.lo,
            hi: self.hi,
        }
    }
}

/// How a height map is made a solid.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ReliefParams {
    /// The solid's size along x (along y as the map's sides are).
    pub width: f64,
    /// The thickness under the lowest value.
    pub base: f64,
    /// How much higher the highest value stands than the lowest.
    pub height: f64,
    /// Turned over in tone: the lowest value highest (a lithophane of a picture: dark thick).
    pub invert: bool,
}

impl Default for ReliefParams {
    fn default() -> Self {
        ReliefParams {
            width: 100.0,
            base: 1.0,
            height: 3.0,
            invert: false,
        }
    }
}

/// The relief of `map`: a sample of value `v` at `base + height · (v − lo) / (hi − lo)` (the
/// other way when inverted), the samples spread over `width` from the origin, the far row of
/// the map at the largest y; each cell split along its flatter diagonal; a flat base at z = 0
/// and walls round the sides.
pub fn relief(map: &HeightMap, p: &ReliefParams) -> TriMesh {
    let (w, h) = (map.w, map.h);
    let d = p.width / (w - 1).max(1) as f64;
    let span = (map.hi - map.lo).max(1e-300);
    let top = |i: usize, r: usize| {
        // r counts rows from the bottom (the map's last row)
        let v = map.z[(h - 1 - r) * w + i];
        let t = ((v - map.lo) / span).clamp(0.0, 1.0);
        p.base + p.height * if p.invert { 1.0 - t } else { t }
    };
    let mut m = TriMesh::default();
    for r in 0..h {
        for i in 0..w {
            m.vertices
                .push(Vec3::new(i as f64 * d, r as f64 * d, top(i, r)));
        }
    }
    let at = |i: usize, r: usize| (r * w + i) as u32;
    for r in 0..h - 1 {
        for i in 0..w - 1 {
            let (a, b, c, e) = (at(i, r), at(i + 1, r), at(i + 1, r + 1), at(i, r + 1));
            let z = |k: u32| m.vertices[k as usize].z;
            if (z(a) - z(c)).abs() <= (z(b) - z(e)).abs() {
                m.triangles.push([a, b, c]);
                m.triangles.push([a, c, e]);
            } else {
                m.triangles.push([a, b, e]);
                m.triangles.push([b, c, e]);
            }
        }
    }
    // the rim counterclockwise seen from above, and the base's points under it
    let mut rim: Vec<(usize, usize)> = Vec::new();
    rim.extend((0..w - 1).map(|i| (i, 0)));
    rim.extend((0..h - 1).map(|r| (w - 1, r)));
    rim.extend((1..w).rev().map(|i| (i, h - 1)));
    rim.extend((1..h).rev().map(|r| (0, r)));
    let base0 = m.vertices.len() as u32;
    for &(i, r) in &rim {
        m.vertices.push(Vec3::new(i as f64 * d, r as f64 * d, 0.0));
    }
    let n = rim.len() as u32;
    // the walls, outward
    for k in 0..n {
        let k1 = (k + 1) % n;
        let (t0, t1) = (
            at(rim[k as usize].0, rim[k as usize].1),
            at(rim[k1 as usize].0, rim[k1 as usize].1),
        );
        let (b0, b1) = (base0 + k, base0 + k1);
        m.triangles.push([b0, b1, t1]);
        m.triangles.push([b0, t1, t0]);
    }
    // the base, facing down: a fan from its middle
    let c = m.vertices.len() as u32;
    m.vertices.push(Vec3::new(
        0.5 * (w - 1) as f64 * d,
        0.5 * (h - 1) as f64 * d,
        0.0,
    ));
    for k in 0..n {
        m.triangles.push([c, base0 + (k + 1) % n, base0 + k]);
    }
    m
}

#[cfg(test)]
mod tests {
    use super::*;

    fn closed(m: &TriMesh) -> bool {
        let mut m = m.clone();
        m.weld(1e-9);
        m.is_watertight()
    }

    #[test]
    fn a_table_is_read_with_comments_and_ragged_rows_refused() {
        let t = HeightMap::read_table("# heights\n1 2 3\n4,5,6 # end\n\n7;8;9\n").unwrap();
        assert_eq!((t.w, t.h, t.lo, t.hi), (3, 3, 1.0, 9.0));
        assert_eq!(t.z[3..6], [4.0, 5.0, 6.0]);
        assert!(HeightMap::read_table("1 2 3\n4 5\n").is_err());
        assert!(HeightMap::read_table("1 x\n2 3\n").is_err());
        assert!(HeightMap::read_table("1 2\n").is_err());
    }

    #[test]
    fn a_ramp_makes_a_closed_wedge_of_the_volume_it_should() {
        // from 0 at the left to 255 at the right (51 a step), 6 × 4 samples, 50 wide: 30 deep
        let (w, h) = (6, 4);
        let gray: Vec<u8> = (0..h)
            .flat_map(|_| (0..w).map(|i| (i * 255 / (w - 1)) as u8))
            .collect();
        let map = HeightMap::from_gray(w, h, &gray).unwrap();
        let p = ReliefParams {
            width: 50.0,
            base: 1.0,
            height: 4.0,
            invert: false,
        };
        let m = relief(&map, &p);
        assert!(closed(&m));
        assert!(
            (m.signed_volume() - 50.0 * 30.0 * (1.0 + 2.0)).abs() < 1e-6,
            "{}",
            m.signed_volume()
        );
        let (lo, hi) = m.bounds().unwrap();
        assert!((hi.x - 50.0).abs() < 1e-9 && (hi.y - 30.0).abs() < 1e-9 && lo.z == 0.0);
        assert!((hi.z - 5.0).abs() < 1e-9);
        // as a lithophane: the white side thin, the black side thick
        let lith = relief(&map, &ReliefParams { invert: true, ..p });
        assert!(closed(&lith));
        let z_at = |m: &TriMesh, x: f64| {
            m.vertices
                .iter()
                .filter(|v| (v.x - x).abs() < 1e-9 && v.z > 0.0)
                .map(|v| v.z)
                .fold(0.0, f64::max)
        };
        assert!((z_at(&lith, 0.0) - 5.0).abs() < 1e-9 && (z_at(&lith, 50.0) - 1.0).abs() < 1e-9);
    }

    #[test]
    fn the_first_row_is_the_far_side_and_resampling_averages() {
        // a bump in the first row: it stands at the largest y
        let map = HeightMap::read_table("0 9 0\n0 0 0\n0 0 0\n").unwrap();
        let m = relief(
            &map,
            &ReliefParams {
                width: 2.0,
                ..ReliefParams::default()
            },
        );
        let peak = m
            .vertices
            .iter()
            .fold(m.vertices[0], |a, v| if v.z > a.z { *v } else { a });
        assert_eq!((peak.x, peak.y), (1.0, 2.0));
        // 4 × 4 halved: each new sample the mean of four
        let big = HeightMap::read_table("0 0 4 4\n0 0 4 4\n8 8 2 2\n8 8 2 6\n").unwrap();
        let half = big.resampled(2);
        assert_eq!((half.w, half.h), (2, 2));
        assert_eq!(half.z, vec![0.0, 4.0, 8.0, 3.0]);
        assert_eq!((half.lo, half.hi), (0.0, 8.0));
    }
}
