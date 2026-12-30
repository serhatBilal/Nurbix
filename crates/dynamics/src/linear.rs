//! The forces that make the joints hold: the symmetric system `J M⁻¹ Jᵀ x = b`, which is
//! singular where joints hold a thing twice. Of all its solutions the smallest is taken.

use nurbix_nurbs::Vec3;

/// A row of `J`: what it takes of the speed and the turning speed of each solid.
#[derive(Clone, Debug, Default)]
pub struct Terms(pub Vec<(usize, Vec3, Vec3)>);

/// One solid's inverse mass and inverse inertia (in the world's axes).
pub type Light = (f64, [[f64; 3]; 3]);

pub fn times(m: &[[f64; 3]; 3], v: Vec3) -> Vec3 {
    let r = |k: usize| m[k][0] * v.x + m[k][1] * v.y + m[k][2] * v.z;
    Vec3::new(r(0), r(1), r(2))
}

pub fn inverse(m: &[[f64; 3]; 3]) -> Option<[[f64; 3]; 3]> {
    let c = |i: usize, j: usize| {
        let (a, b) = ((i + 1) % 3, (i + 2) % 3);
        let (c, d) = ((j + 1) % 3, (j + 2) % 3);
        m[a][c] * m[b][d] - m[a][d] * m[b][c]
    };
    let det = (0..3).map(|j| m[0][j] * c(0, j)).sum::<f64>();
    let size = m.iter().flatten().fold(0.0f64, |a, v| a.max(v.abs()));
    if det.abs() <= 1e-14 * size.powi(3) || !det.is_finite() {
        return None;
    }
    let mut out = [[0.0; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            out[j][i] = c(i, j) / det;
        }
    }
    Some(out)
}

/// The system, taken apart.
pub struct Held {
    /// The rows in the order they are solved in.
    order: Vec<usize>,
    /// `J M⁻¹ Jᵀ` with ones on its diagonal, each row from its first entry on; and its factor.
    whole: Vec<Vec<f64>>,
    low: Vec<Vec<f64>>,
    first: Vec<usize>,
    /// What each row was scaled by.
    scale: Vec<f64>,
    /// `M⁻¹ Jᵀ`.
    pub moves: Vec<Terms>,
}

/// So much is added to the diagonal, and taken back by going over the solution again.
const EASE: f64 = 1e-9;

impl Held {
    pub fn new(rows: &[Terms], light: &[Light]) -> Held {
        let moves: Vec<Terms> = rows
            .iter()
            .map(|r| {
                let t = r.0.iter();
                Terms(
                    t.map(|(u, f, t)| (*u, *f * light[*u].0, times(&light[*u].1, *t)))
                        .collect(),
                )
            })
            .collect();
        let order = arranged(rows, light.len());
        let n = rows.len();
        // the rows each solid is in, by their new numbers
        let mut on: Vec<Vec<usize>> = vec![Vec::new(); light.len()];
        for (k, &r) in order.iter().enumerate() {
            for t in &rows[r].0 {
                on[t.0].push(k);
            }
        }
        let first: Vec<usize> = (0..n)
            .map(|k| {
                let t = rows[order[k]].0.iter();
                t.map(|t| on[t.0][0]).min().unwrap_or(k).min(k)
            })
            .collect();
        let mut whole: Vec<Vec<f64>> = (0..n).map(|k| vec![0.0; k + 1 - first[k]]).collect();
        for k in 0..n {
            for (u, f, t) in &moves[order[k]].0 {
                for &j in on[*u].iter().take_while(|j| **j <= k) {
                    let other = rows[order[j]].0.iter().filter(|o| o.0 == *u);
                    let part: f64 = other.map(|o| o.1.dot(*f) + o.2.dot(*t)).sum();
                    whole[k][j - first[k]] += part;
                }
            }
        }
        // (a solid named twice in a row counts once: rows are put together without)
        let scale: Vec<f64> = (0..n)
            .map(|k| {
                let d = whole[k][k - first[k]];
                if d > 0.0 {
                    1.0 / d.sqrt()
                } else {
                    0.0
                }
            })
            .collect();
        for k in 0..n {
            for j in first[k]..=k {
                whole[k][j - first[k]] *= scale[k] * scale[j];
            }
        }
        let mut low = whole.clone();
        for k in 0..n {
            for j in first[k]..=k {
                let from = first[k].max(first[j]);
                let (a, b) = (&low[k][from - first[k]..], &low[j][from - first[j]..]);
                let sum: f64 = a[..j - from]
                    .iter()
                    .zip(&b[..j - from])
                    .map(|(a, b)| a * b)
                    .sum();
                let v = low[k][j - first[k]] - sum;
                low[k][j - first[k]] = if j == k {
                    (v + EASE).max(0.5 * EASE).sqrt()
                } else {
                    v / low[j][j - first[j]]
                };
            }
        }
        Held {
            order,
            whole,
            low,
            first,
            scale,
            moves,
        }
    }

    /// The smallest solution, and the most any row is still off by.
    pub fn solve(&self, b: &[f64]) -> (Vec<f64>, f64) {
        let n = self.order.len();
        let want: Vec<f64> = (0..n).map(|k| b[self.order[k]] * self.scale[k]).collect();
        let mut x = vec![0.0; n];
        let mut left = want.clone();
        let size = |v: &[f64]| v.iter().fold(0.0f64, |a, v| a.max(v.abs()));
        let mut best = (size(&left), x.clone(), left.clone());
        for _ in 0..8 {
            let more = self.once(&left);
            for (x, m) in x.iter_mut().zip(&more) {
                *x += m;
            }
            left = self.off(&x, &want);
            let now = size(&left);
            if now >= 0.5 * best.0 {
                if now < best.0 {
                    best = (now, x.clone(), left.clone());
                }
                break;
            }
            best = (now, x.clone(), left.clone());
            if now <= 1e-15 * size(&want) {
                break;
            }
        }
        let (_, x, left) = best;
        let mut out = vec![0.0; n];
        let mut off = 0.0f64;
        for k in 0..n {
            out[self.order[k]] = x[k] * self.scale[k];
            if self.scale[k] > 0.0 {
                off = off.max((left[k] / self.scale[k]).abs());
            } else {
                off = off.max(b[self.order[k]].abs());
            }
        }
        (out, off)
    }

    /// How many of the rows say what others say already.
    pub fn twice(&self) -> usize {
        let last = self.low.iter().filter_map(|r| r.last());
        last.filter(|v| **v * **v < 1e-6).count()
    }

    fn off(&self, x: &[f64], want: &[f64]) -> Vec<f64> {
        let mut out = want.to_vec();
        for (k, row) in self.whole.iter().enumerate() {
            let from = self.first[k];
            let mut sum = 0.0;
            for (j, v) in row.iter().enumerate() {
                sum += v * x[from + j];
                if from + j < k {
                    out[from + j] -= v * x[k];
                }
            }
            out[k] -= sum;
        }
        out
    }

    fn once(&self, b: &[f64]) -> Vec<f64> {
        let mut x = b.to_vec();
        for (k, row) in self.low.iter().enumerate() {
            let from = self.first[k];
            let sum: f64 = row[..k - from]
                .iter()
                .zip(&x[from..k])
                .map(|(a, b)| a * b)
                .sum();
            x[k] = (x[k] - sum) / row[k - from];
        }
        for k in (0..x.len()).rev() {
            let row = &self.low[k];
            let from = self.first[k];
            x[k] /= row[k - from];
            let v = x[k];
            for (j, a) in row[..k - from].iter().enumerate() {
                x[from + j] -= a * v;
            }
        }
        x
    }
}

/// The rows in an order that keeps those of one solid close together.
fn arranged(rows: &[Terms], solids: usize) -> Vec<usize> {
    let mut beside: Vec<Vec<usize>> = vec![Vec::new(); solids];
    for r in rows {
        for a in &r.0 {
            for b in &r.0 {
                if a.0 != b.0 && !beside[a.0].contains(&b.0) {
                    beside[a.0].push(b.0);
                }
            }
        }
    }
    let mut place = vec![usize::MAX; solids];
    let mut count = 0;
    let mut starts: Vec<usize> = (0..solids).collect();
    starts.sort_by_key(|&s| beside[s].len());
    for s in starts {
        if place[s] != usize::MAX {
            continue;
        }
        let mut line = std::collections::VecDeque::from([s]);
        place[s] = count;
        count += 1;
        while let Some(u) = line.pop_front() {
            let mut next: Vec<usize> = beside[u].clone();
            next.sort_by_key(|&v| beside[v].len());
            for v in next {
                if place[v] == usize::MAX {
                    place[v] = count;
                    count += 1;
                    line.push_back(v);
                }
            }
        }
    }
    let mut order: Vec<usize> = (0..rows.len()).collect();
    order.sort_by_key(|&r| {
        let of = rows[r].0.iter().map(|t| place[t.0]);
        (of.clone().max().unwrap_or(0), of.min().unwrap_or(0), r)
    });
    order
}
