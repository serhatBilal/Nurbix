//! The points of a cloud nearest a place: a tree of halves (k-d tree), each half parted across
//! its longest side.

use nurbix_nurbs::Vec3;

const LEAF: usize = 10;

fn square(d: Vec3) -> f64 {
    d.dot(d)
}

/// A cloud's points in the order of the tree: a run of them is parted at its middle point.
pub struct Near {
    at: Vec<(Vec3, u32)>,
    /// The side each middle point parts its run across.
    side: Vec<u8>,
}

fn axis(p: Vec3, side: u8) -> f64 {
    match side {
        0 => p.x,
        1 => p.y,
        _ => p.z,
    }
}

fn part(at: &mut [(Vec3, u32)], side: &mut [u8]) {
    let n = at.len();
    if n <= LEAF {
        return;
    }
    let (mut lo, mut hi) = (at[0].0, at[0].0);
    for (p, _) in at.iter() {
        lo = Vec3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z));
        hi = Vec3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z));
    }
    let d = hi - lo;
    let s = match (d.x >= d.y && d.x >= d.z, d.y >= d.z) {
        (true, _) => 0,
        (_, true) => 1,
        _ => 2,
    };
    let m = n / 2;
    // (points alike in their order, so that the tree is the same each time)
    at.select_nth_unstable_by(m, |a, b| {
        (axis(a.0, s).total_cmp(&axis(b.0, s))).then(a.1.cmp(&b.1))
    });
    side[m] = s;
    let (a, b) = at.split_at_mut(m);
    let (sa, sb) = side.split_at_mut(m);
    if n > 20_000 {
        rayon::join(|| part(a, sa), || part(&mut b[1..], &mut sb[1..]));
    } else {
        part(a, sa);
        part(&mut b[1..], &mut sb[1..]);
    }
}

impl Near {
    pub fn new(points: &[Vec3]) -> Near {
        let mut at: Vec<(Vec3, u32)> = points.iter().copied().zip(0..).collect();
        let mut side = vec![0; at.len()];
        part(&mut at, &mut side);
        Near { at, side }
    }

    /// The `k` points nearest `p` (itself too, when it is one of them), the nearest first:
    /// the square of the distance and the point's number.
    pub fn nearest(&self, p: Vec3, k: usize, out: &mut Vec<(f64, u32)>) {
        out.clear();
        if k > 0 {
            self.seek(p, k, f64::INFINITY, 0, self.at.len(), out);
        }
    }

    /// The nearest point no farther than `far`.
    pub fn first(&self, p: Vec3, far: f64) -> Option<(f64, u32)> {
        let mut out = Vec::with_capacity(2);
        self.seek(p, 1, far * far, 0, self.at.len(), &mut out);
        out.first().map(|(d, i)| (d.sqrt(), *i))
    }

    fn seek(&self, p: Vec3, k: usize, far: f64, a: usize, b: usize, out: &mut Vec<(f64, u32)>) {
        let put = |q: &(Vec3, u32), out: &mut Vec<(f64, u32)>| {
            let d = square(q.0 - p);
            let worst = if out.len() == k { out[k - 1].0 } else { far };
            if d < worst || (out.len() < k && d <= far) {
                let at = out.partition_point(|o| (o.0, o.1) < (d, q.1));
                if out.len() == k {
                    out.pop();
                }
                out.insert(at, (d, q.1));
            }
        };
        if b - a <= LEAF {
            self.at[a..b].iter().for_each(|q| put(q, out));
            return;
        }
        let m = a + (b - a) / 2;
        let s = self.side[m];
        let way = axis(p, s) - axis(self.at[m].0, s);
        let (one, other) = match way < 0.0 {
            true => ((a, m), (m + 1, b)),
            false => ((m + 1, b), (a, m)),
        };
        self.seek(p, k, far, one.0, one.1, out);
        put(&self.at[m], out);
        let worst = if out.len() == k { out[k - 1].0 } else { far };
        if way * way <= worst {
            self.seek(p, k, far, other.0, other.1, out);
        }
    }

    /// The numbers of the points no farther than `far` from `p`, in no order that matters.
    pub fn within(&self, p: Vec3, far: f64, out: &mut Vec<u32>) {
        out.clear();
        let mut left = vec![(0, self.at.len())];
        while let Some((a, b)) = left.pop() {
            if b - a <= LEAF {
                let near = self.at[a..b].iter();
                out.extend(near.filter(|q| square(q.0 - p) <= far * far).map(|q| q.1));
                continue;
            }
            let m = a + (b - a) / 2;
            let way = axis(p, self.side[m]) - axis(self.at[m].0, self.side[m]);
            if square(self.at[m].0 - p) <= far * far {
                out.push(self.at[m].1);
            }
            if way <= far {
                left.push((a, m));
            }
            if way >= -far {
                left.push((m + 1, b));
            }
        }
    }
}

/// The principal axes of a symmetric 3×3 matrix and its values, the smallest first (Jacobi's
/// turns).
pub fn axes(mut a: [[f64; 3]; 3]) -> ([Vec3; 3], [f64; 3]) {
    let mut v = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    let size: f64 = a.iter().flatten().map(|x| x * x).sum::<f64>().sqrt();
    for _ in 0..30 {
        let off = a[0][1].abs() + a[0][2].abs() + a[1][2].abs();
        if off <= 1e-15 * size {
            break;
        }
        for (p, q) in [(0, 1), (0, 2), (1, 2)] {
            if a[p][q].abs() <= 1e-300 {
                continue;
            }
            let t = (a[q][q] - a[p][p]) / (2.0 * a[p][q]);
            let t = t.signum() / (t.abs() + (t * t + 1.0).sqrt());
            let t = if t == 0.0 { 1.0 } else { t };
            let c = 1.0 / (t * t + 1.0).sqrt();
            let s = t * c;
            for row in a.iter_mut() {
                let (x, y) = (row[p], row[q]);
                (row[p], row[q]) = (c * x - s * y, s * x + c * y);
            }
            let (x, y) = (a[p], a[q]);
            a[p] = [0, 1, 2].map(|k| c * x[k] - s * y[k]);
            a[q] = [0, 1, 2].map(|k| s * x[k] + c * y[k]);
            for row in v.iter_mut() {
                let (x, y) = (row[p], row[q]);
                (row[p], row[q]) = (c * x - s * y, s * x + c * y);
            }
        }
    }
    let mut by = [0, 1, 2];
    by.sort_by(|i, j| a[*i][*i].total_cmp(&a[*j][*j]));
    (
        by.map(|k| Vec3::new(v[0][k], v[1][k], v[2][k])),
        by.map(|k| a[k][k]),
    )
}

/// The middle of points and how they are spread round it.
pub fn spread(points: impl Iterator<Item = Vec3> + Clone) -> (Vec3, [[f64; 3]; 3]) {
    let (mut sum, mut n) = (Vec3::ZERO, 0.0);
    for p in points.clone() {
        sum += p;
        n += 1.0;
    }
    let mid = sum * (1.0 / f64::max(n, 1.0));
    let mut m = [[0.0; 3]; 3];
    for p in points {
        let d = p - mid;
        let d = [d.x, d.y, d.z];
        for (row, x) in m.iter_mut().zip(d) {
            for (cell, y) in row.iter_mut().zip(d) {
                *cell += x * y;
            }
        }
    }
    (mid, m)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_tree_finds_what_looking_at_all_finds() {
        let mut seed = 5u64;
        let mut next = || {
            seed = (seed.wrapping_mul(6364136223846793005)).wrapping_add(1442695040888963407);
            (seed >> 40) as f64 / (1u64 << 24) as f64
        };
        let mut all: Vec<Vec3> = (0..3000)
            .map(|_| Vec3::new(next(), next(), 0.1 * next()))
            .collect();
        // (and some on one another)
        all.extend_from_within(0..40);
        let tree = Near::new(&all);
        let (mut got, mut near) = (Vec::new(), Vec::new());
        for _ in 0..200 {
            let p = Vec3::new(next() * 1.4 - 0.2, next(), 0.1 * next());
            let mut want: Vec<(f64, u32)> = (all.iter().zip(0..))
                .map(|(q, i)| (square(*q - p), i))
                .collect();
            want.sort_by(|a, b| a.0.total_cmp(&b.0));
            tree.nearest(p, 7, &mut got);
            assert_eq!(got.len(), 7);
            for (a, b) in got.iter().zip(&want) {
                assert_eq!(a.0, b.0);
            }
            assert_eq!(tree.first(p, 9.0).unwrap().0, want[0].0.sqrt());
            tree.within(p, 0.05, &mut near);
            assert_eq!(near.len(), want.iter().filter(|w| w.0 <= 0.0025).count());
        }
    }

    #[test]
    fn the_axes_of_a_matrix() {
        let (v, e) = axes([[4.0, 1.0, 0.5], [1.0, 3.0, -0.2], [0.5, -0.2, 1.0]]);
        let m = [[4.0, 1.0, 0.5], [1.0, 3.0, -0.2], [0.5, -0.2, 1.0]];
        for (v, e) in v.iter().zip(e) {
            let w = m.map(|r: [f64; 3]| r[0] * v.x + r[1] * v.y + r[2] * v.z);
            assert!((Vec3::new(w[0], w[1], w[2]) - *v * e).length() < 1e-12);
        }
        assert!(e[0] < e[1] && e[1] < e[2]);
    }
}
