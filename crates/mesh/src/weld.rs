//! Points that are one place: [`Welder`] tells of each point whether one within a tolerance
//! was there before it. Meshes are welded all the time (every check whether a body is closed
//! starts with it), so this looks at as few places as it can: the points are kept in cells
//! several tolerances wide, and a point asks a second cell only where it lies next to it.

use nurbix_nurbs::Vec3;
use std::collections::HashMap;
use std::hash::{BuildHasherDefault, Hasher};

/// A hasher for small whole numbers (cells, vertex indices): one multiplication each. Not for
/// keys somebody else chooses.
#[derive(Clone, Copy, Default)]
pub struct Quick(u64);

impl Quick {
    fn add(&mut self, x: u64) {
        self.0 = (self.0.rotate_left(26) ^ x).wrapping_mul(0x9E37_79B9_7F4A_7C15);
    }
}

impl Hasher for Quick {
    fn finish(&self) -> u64 {
        self.0 ^ (self.0 >> 29)
    }
    fn write(&mut self, bytes: &[u8]) {
        for b in bytes {
            self.add(u64::from(*b));
        }
    }
    fn write_u32(&mut self, x: u32) {
        self.add(u64::from(x));
    }
    fn write_u64(&mut self, x: u64) {
        self.add(x);
    }
    fn write_i64(&mut self, x: i64) {
        self.add(x as u64);
    }
    fn write_usize(&mut self, x: usize) {
        self.add(x as u64);
    }
}

/// A map hashed by [`Quick`].
pub type QuickMap<K, V> = HashMap<K, V, BuildHasherDefault<Quick>>;

type Cell = (i64, i64, i64);

const NONE: u32 = u32::MAX;

/// How many tolerances wide the cells are that the points are kept in.
const WIDE: f64 = 8.0;

/// Gives each point the number of the first one within a tolerance of it.
#[derive(Clone, Debug, Default)]
pub struct Welder {
    tol: f64,
    points: Vec<Vec3>,
    /// The last point put into each cell, and for each point the one put into its cell before.
    last: QuickMap<Cell, u32>,
    before: Vec<u32>,
}

impl Welder {
    pub fn new(tol: f64) -> Welder {
        Welder {
            tol,
            ..Welder::default()
        }
    }

    /// The places so far: those no other was near when they came.
    pub fn points(&self) -> &[Vec3] {
        &self.points
    }

    /// The places so far.
    pub fn into_points(self) -> Vec<Vec3> {
        self.points
    }

    /// The number of the place `v` is: that of one within the tolerance (of several the one in
    /// the lowest cell of a grid one tolerance wide, the first of those there), or a new one.
    pub fn place(&mut self, v: Vec3) -> u32 {
        let wide = WIDE * self.tol;
        // (a hair more than the tolerance: `v - tol` is rounded)
        let near = 1.01 * self.tol;
        let span = |x: f64| {
            let at = |x: f64| (x / wide).floor() as i64;
            at(x - near)..=at(x + near)
        };
        let fine = |v: Vec3| [v.x, v.y, v.z].map(|x| (x / self.tol).floor() as i64);
        let here = fine(v);
        let mut best: Option<([i64; 3], u32)> = None;
        for x in span(v.x) {
            for y in span(v.y) {
                for z in span(v.z) {
                    let mut k = self.last.get(&(x, y, z)).copied().unwrap_or(NONE);
                    while k != NONE {
                        let p = self.points[k as usize];
                        if p.distance(v) <= self.tol {
                            let there = fine(p);
                            let next: [i64; 3] =
                                std::array::from_fn(|i| there[i].saturating_sub(here[i]));
                            let beside = next.iter().all(|d| (-1..=1).contains(d));
                            if beside && best.is_none_or(|b| (next, k) < b) {
                                best = Some((next, k));
                            }
                        }
                        k = self.before[k as usize];
                    }
                }
            }
        }
        if let Some((_, k)) = best {
            return k;
        }
        let k = self.points.len() as u32;
        self.points.push(v);
        let cell = [v.x, v.y, v.z].map(|x| (x / wide).floor() as i64);
        let last = self.last.insert((cell[0], cell[1], cell[2]), k);
        self.before.push(last.unwrap_or(NONE));
        k
    }

    /// Takes the places after the first `n` away again.
    pub fn back_to(&mut self, n: usize) {
        let wide = WIDE * self.tol;
        while self.points.len() > n {
            let (Some(v), Some(before)) = (self.points.pop(), self.before.pop()) else {
                return;
            };
            let cell = [v.x, v.y, v.z].map(|x| (x / wide).floor() as i64);
            let cell = (cell[0], cell[1], cell[2]);
            match before {
                NONE => self.last.remove(&cell),
                k => self.last.insert(cell, k),
            };
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// What [`Welder::place`] stands for, looked up in every neighbouring cell.
    fn slowly(points: &[Vec3], tol: f64) -> Vec<u32> {
        let cell = |v: Vec3| [v.x, v.y, v.z].map(|x| (x / tol).floor() as i64);
        let mut grid: HashMap<[i64; 3], Vec<u32>> = HashMap::new();
        let mut own: Vec<Vec3> = Vec::new();
        let mut out = Vec::new();
        for &v in points {
            let c = cell(v);
            let mut found = None;
            for k in 0..27 {
                let at = [c[0] + k / 9 - 1, c[1] + k / 3 % 3 - 1, c[2] + k % 3 - 1];
                let list = grid.get(&at).map_or(&[][..], |l| &l[..]);
                let mut list = list.iter().copied();
                found = found.or_else(|| list.find(|i| own[*i as usize].distance(v) <= tol));
            }
            out.push(found.unwrap_or_else(|| {
                own.push(v);
                grid.entry(c).or_default().push(own.len() as u32 - 1);
                own.len() as u32 - 1
            }));
        }
        out
    }

    #[test]
    fn a_point_is_given_the_place_the_grid_of_cells_gives_it() {
        let mut seed = 7u64;
        let mut next = |by: f64| {
            seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1);
            ((seed >> 33) as f64 / (1u64 << 31) as f64 - 0.5) * by
        };
        // from points hardly ever near each other to such that nearly all have several beside them
        for (tol, size) in [(1e-6, 100.0), (0.5, 60.0), (0.5, 12.0), (0.5, 4.0)] {
            let mut points: Vec<Vec3> = (0..3000)
                .map(|_| Vec3::new(next(size), next(size), next(size)))
                .collect();
            // (the same again, and a hair beside: as faces share the points of an edge)
            let again = points.clone();
            points.extend(
                again
                    .iter()
                    .map(|p| *p + Vec3::new(next(tol), 0.0, next(tol))),
            );
            points.extend(again);
            let want = slowly(&points, tol);
            let mut welder = Welder::new(tol);
            let got: Vec<u32> = points.iter().map(|p| welder.place(*p)).collect();
            assert!(got == want, "tolerance {tol}, size {size}");
            // taken back and done over
            welder.back_to(100);
            assert_eq!(welder.points().len(), 100);
            let seen = want.iter().position(|k| *k == 100).unwrap();
            let rest: Vec<u32> = points[seen..].iter().map(|p| welder.place(*p)).collect();
            assert!(rest == want[seen..], "after going back, tolerance {tol}");
        }
    }
}
