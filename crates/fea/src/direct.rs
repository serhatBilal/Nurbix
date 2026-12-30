//! The factor `L Lᵀ` of a sparse stiffness, for thin parts, whose systems are far too badly
//! conditioned to be solved by steps. The nodes are taken in an order found by cutting the part
//! in two again and again (nested dissection), and each cut is factored as one dense front, the
//! two sides of a cut at the same time.

use crate::solve::Bsr;
use nurbix_nurbs::Vec3;
use rayon::prelude::*;

/// Pieces with no more groups than this are not cut any further.
const LEAF: usize = 24;
/// Columns taken off a front in one go.
const STRIP: usize = 48;

/// Rows of numbers: a front's are `wide` long.
struct Front {
    /// The rows of the matrix it takes out, and those left over that it touches.
    own: Vec<u32>,
    rest: Vec<u32>,
    /// The factor: for every row, one after another, its entries in the columns of `own`.
    low: Vec<f64>,
}

pub(crate) struct Direct {
    /// Children before what they hang on.
    fronts: Vec<Front>,
    size: usize,
}

/// A cut: the groups on it, and what is on its two sides.
struct Cut {
    own: Vec<u32>,
    sides: Vec<Cut>,
}

fn axis(v: Vec3, k: usize) -> f64 {
    [v.x, v.y, v.z][k]
}

/// `groups` cut in two where they are longest.
fn dissect(mut groups: Vec<u32>, at: &[Vec3], next: &[Vec<u32>]) -> Cut {
    if groups.len() <= LEAF {
        return Cut {
            own: groups,
            sides: Vec::new(),
        };
    }
    let ends = |k: usize| {
        let v = groups.iter().map(|g| axis(at[*g as usize], k));
        v.fold((f64::MAX, f64::MIN), |a, v| (a.0.min(v), a.1.max(v)))
    };
    let long = |k: usize| ends(k).1 - ends(k).0;
    let k = (0..3)
        .max_by(|a, b| long(*a).total_cmp(&long(*b)))
        .unwrap_or(0);
    let half = groups.len() / 2;
    let by = |a: &u32, b: &u32| {
        let v = axis(at[*a as usize], k).total_cmp(&axis(at[*b as usize], k));
        v.then(a.cmp(b))
    };
    groups.select_nth_unstable_by(half, by);
    let far: std::collections::HashSet<u32> = groups[half..].iter().copied().collect();
    let (mut own, mut near) = (Vec::new(), Vec::new());
    for g in &groups[..half] {
        match next[*g as usize].iter().any(|n| far.contains(n)) {
            true => own.push(*g),
            false => near.push(*g),
        }
    }
    let far = groups.split_off(half);
    let (a, b) = match groups.len() > 2000 {
        true => rayon::join(|| dissect(near, at, next), || dissect(far, at, next)),
        false => (dissect(near, at, next), dissect(far, at, next)),
    };
    Cut {
        own,
        sides: vec![a, b],
    }
}

/// `a · b`, eight at a time.
fn dot(a: &[f64], b: &[f64]) -> f64 {
    let mut s = [0.0f64; 8];
    let (x, y) = (a.chunks_exact(8), b.chunks_exact(8));
    let rest: f64 = x
        .remainder()
        .iter()
        .zip(y.remainder())
        .map(|(a, b)| a * b)
        .sum();
    for (x, y) in x.zip(y) {
        for k in 0..8 {
            s[k] += x[k] * y[k];
        }
    }
    rest + s.iter().sum::<f64>()
}

/// Takes the first `own` columns out of the symmetric matrix `a` (its lower half, rows `n`
/// long); `false` when it is not definite.
fn eliminate(a: &mut [f64], n: usize, own: usize) -> bool {
    let sizes: Vec<f64> = (0..own).map(|k| a[k * n + k]).collect();
    for from in (0..own).step_by(STRIP) {
        let to = (from + STRIP).min(own);
        // the strip's own square
        for j in from..to {
            let (above, row) = a.split_at_mut(j * n);
            let row = &mut row[..n];
            for k in from..j {
                let done = &above[k * n..k * n + n];
                row[k] = (row[k] - dot(&row[from..k], &done[from..k])) / done[k];
            }
            let v = row[j] - dot(&row[from..j], &row[from..j]);
            if v.is_nan() || v <= 1e-12 * sizes[j].abs() || sizes[j] <= 0.0 {
                return false;
            }
            row[j] = v.sqrt();
        }
        // the rows under it, then all that is left
        let (done, below) = a.split_at_mut(to * n);
        let many = (n - to) * (to - from) > 20_000;
        let under = |row: &mut [f64]| {
            for k in from..to {
                let of = &done[k * n..k * n + n];
                row[k] = (row[k] - dot(&row[from..k], &of[from..k])) / of[k];
            }
        };
        match many {
            true => below.par_chunks_mut(n).for_each(under),
            false => below.chunks_mut(n).for_each(under),
        }
        let strip: Vec<f64> = (below.chunks(n))
            .flat_map(|r| r[from..to].iter().copied())
            .collect();
        let w = to - from;
        let left = |(i, row): (usize, &mut [f64])| {
            let own = &strip[i * w..(i + 1) * w];
            for j in 0..=i {
                row[to + j] -= dot(own, &strip[j * w..(j + 1) * w]);
            }
        };
        match many {
            true => below.par_chunks_mut(n).enumerate().for_each(left),
            false => below.chunks_mut(n).enumerate().for_each(left),
        }
    }
    true
}

impl Direct {
    /// The factor of `k`, whose rows go together `per` at a time (those of one node), the
    /// nodes at `at`. `None` when something can move without a force.
    pub(crate) fn new(k: &Bsr, at: &[Vec3], per: usize) -> Option<Direct> {
        let next: Vec<Vec<u32>> = (0..at.len())
            .map(|g| {
                let r = k.row[g * per]..k.row[g * per + 1];
                let mut own: Vec<u32> = k.col[r].iter().map(|c| c / per as u32).collect();
                own.dedup();
                own
            })
            .collect();
        let cut = dissect((0..at.len() as u32).collect(), at, &next);
        // the order each row is taken out in
        fn number(c: &Cut, per: usize, place: &mut [u32], count: &mut u32) {
            c.sides.iter().for_each(|s| number(s, per, place, count));
            for g in &c.own {
                for k in 0..per {
                    place[*g as usize * per + k] = *count;
                    *count += 1;
                }
            }
        }
        let mut place = vec![0; at.len() * per];
        number(&cut, per, &mut place, &mut 0);
        let mut fronts = Vec::new();
        make(&cut, k, per, &place, &mut fronts)?;
        Some(Direct {
            fronts,
            size: at.len() * per,
        })
    }

    pub(crate) fn solve(&self, b: &[Vec3]) -> Vec<Vec3> {
        let mut x: Vec<f64> = b.iter().flat_map(|v| [v.x, v.y, v.z]).collect();
        debug_assert_eq!(b.len(), self.size);
        let put = |f: &Front, x: &[f64]| -> Vec<f64> {
            let all = f.own.iter().chain(&f.rest);
            all.flat_map(|r| (0..3).map(|c| x[3 * *r as usize + c]))
                .collect()
        };
        for f in &self.fronts {
            let n = 3 * f.own.len();
            let mut v = put(f, &x);
            let (own, rest) = v.split_at_mut(n);
            for (i, row) in f.low.chunks(n.max(1)).enumerate() {
                match i < n {
                    true => own[i] = (own[i] - dot(&row[..i], &own[..i])) / row[i],
                    false => rest[i - n] -= dot(row, own),
                }
            }
            for (r, v) in f.own.iter().chain(&f.rest).zip(v.chunks(3)) {
                x[3 * *r as usize..3 * *r as usize + 3].copy_from_slice(v);
            }
        }
        for f in self.fronts.iter().rev() {
            let n = 3 * f.own.len();
            let mut v = put(f, &x);
            for i in (0..v.len()).rev() {
                let row = &f.low[i * n..(i + 1) * n];
                if i < n {
                    v[i] /= row[i];
                }
                let by = v[i];
                v[..i.min(n)]
                    .iter_mut()
                    .zip(row)
                    .for_each(|(v, l)| *v -= l * by);
            }
            for (r, v) in f.own.iter().zip(v.chunks(3)) {
                x[3 * *r as usize..3 * *r as usize + 3].copy_from_slice(v);
            }
        }
        x.chunks(3).map(|v| Vec3::new(v[0], v[1], v[2])).collect()
    }
}

/// What a front leaves to those above it: rows, and their matrix.
type Left = (Vec<u32>, Vec<f64>);

fn make(c: &Cut, k: &Bsr, per: usize, place: &[u32], out: &mut Vec<Front>) -> Option<Left> {
    let below: Vec<Left> = match &c.sides[..] {
        [a, b] => {
            let (mut fa, mut fb) = (Vec::new(), Vec::new());
            let (x, y) = rayon::join(
                || make(a, k, per, place, &mut fa),
                || make(b, k, per, place, &mut fb),
            );
            out.append(&mut fa);
            out.append(&mut fb);
            vec![x?, y?]
        }
        _ => Vec::new(),
    };
    let mut own: Vec<u32> = (c.own.iter())
        .flat_map(|g| (0..per as u32).map(move |i| g * per as u32 + i))
        .collect();
    own.sort_unstable_by_key(|r| place[*r as usize]);
    // rows taken out later that this front touches
    let first = own.first().map_or(0, |r| place[*r as usize]);
    let end = first + own.len() as u32;
    let mut rest: Vec<u32> = (below.iter()).flat_map(|b| b.0.iter().copied()).collect();
    for &r in &own {
        rest.extend(&k.col[k.row[r as usize]..k.row[r as usize + 1]]);
    }
    if own.is_empty() {
        // (two sides that do not touch: what they leave is put together all the same)
        rest.sort_unstable_by_key(|r| place[*r as usize]);
    } else {
        rest.retain(|r| place[*r as usize] >= end);
        rest.sort_unstable_by_key(|r| place[*r as usize]);
    }
    rest.dedup();
    let mut at = std::collections::HashMap::with_capacity(own.len() + rest.len());
    for (i, r) in own.iter().chain(&rest).enumerate() {
        at.insert(*r, i);
    }
    let n = 3 * at.len();
    let mut a = vec![0.0; n * n];
    for (i, &r) in own.iter().enumerate() {
        for e in k.row[r as usize]..k.row[r as usize + 1] {
            // (what is not here was taken out before)
            let Some(&j) = at.get(&k.col[e]) else {
                continue;
            };
            if j < i {
                continue;
            }
            for p in 0..3 {
                for q in 0..3 {
                    let (x, y) = (3 * i + p, 3 * j + q);
                    if y >= x {
                        a[y * n + x] += k.val[e][p][q];
                    }
                }
            }
        }
    }
    for (rows, m) in below {
        let to: Vec<usize> = rows.iter().map(|r| at[r]).collect();
        let w = 3 * rows.len();
        for i in 0..w {
            let y = 3 * to[i / 3] + i % 3;
            for j in 0..=i {
                // (both lists go by the same order)
                a[y * n + 3 * to[j / 3] + j % 3] += m[i * w + j];
            }
        }
    }
    let m = 3 * own.len();
    if !eliminate(&mut a, n, m) {
        return None;
    }
    let low: Vec<f64> = match m {
        0 => Vec::new(),
        _ => a.chunks(n).flat_map(|r| r[..m].iter().copied()).collect(),
    };
    let left: Vec<f64> = match n > m {
        true => a[m * n..]
            .chunks(n)
            .flat_map(|r| r[m..].iter().copied())
            .collect(),
        false => Vec::new(),
    };
    out.push(Front {
        own,
        rest: rest.clone(),
        low,
    });
    Some((rest, left))
}
