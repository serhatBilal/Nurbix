//! Cutting plans: which pieces are sawn from which bar of the stock, so that little is left.

use crate::frames::CutRow;
use serde::{Deserialize, Serialize};
use std::time::{Duration, Instant};

/// The bars there are to cut from.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Stock {
    /// The lengths they come in (mm).
    pub lengths: Vec<f64>,
    /// What a cut takes.
    pub kerf: f64,
    /// Cut off at the beginning of every bar, to have it square.
    pub trim: f64,
}

impl Default for Stock {
    fn default() -> Self {
        Stock {
            lengths: vec![6000.0],
            kerf: 3.0,
            trim: 0.0,
        }
    }
}

impl Stock {
    pub fn usual(&self) -> bool {
        *self == Stock::default()
    }
}

/// So many pieces of one section and length.
#[derive(Clone, Debug, PartialEq)]
pub struct Piece {
    pub size: String,
    pub length: f64,
    pub count: usize,
}

impl Piece {
    /// Those of a cut list, drawn `scale` times as large.
    pub fn of(rows: &[CutRow], scale: f64) -> Vec<Piece> {
        let one = |r: &CutRow| Piece {
            size: r.size.clone(),
            length: r.length * scale,
            count: r.members.len(),
        };
        rows.iter().map(one).collect()
    }
}

/// How the pieces of one section are cut.
#[derive(Clone, Debug, PartialEq)]
pub struct Planned {
    pub size: String,
    /// (length, how many), the longest first.
    pub pieces: Vec<(f64, usize)>,
    pub plan: Plan,
}

/// The pieces sorted by section, each with its plan.
pub fn plans(pieces: &[Piece], stock: &Stock) -> Vec<Planned> {
    let mut sizes: Vec<&str> = pieces.iter().map(|p| p.size.as_str()).collect();
    sizes.sort_unstable();
    sizes.dedup();
    let of = |size: &str| {
        let mut own: Vec<(f64, usize)> = Vec::new();
        for p in pieces.iter().filter(|p| p.size == size) {
            match own.iter_mut().find(|o| (o.0 - p.length).abs() < 0.05) {
                Some(o) => o.1 += p.count,
                None => own.push((p.length, p.count)),
            }
        }
        own.sort_by(|a, b| b.0.total_cmp(&a.0));
        Planned {
            size: size.to_string(),
            plan: plan(&own, stock),
            pieces: own,
        }
    };
    sizes.into_iter().map(of).collect()
}

/// A length in tenths of a millimetre at the most.
pub fn short(v: f64) -> String {
    let v = (v * 10.0).round() / 10.0;
    format!("{v}")
}

/// The plans as CSV text.
pub fn plan_csv(all: &[Planned]) -> String {
    use crate::i18n::tr;
    let head = ["Section", "Bars", "Length (mm)", "Pieces (mm)", "Left (mm)"].map(tr);
    let mut out = format!("{}\n", head.join(","));
    for p in all {
        for b in &p.plan.bars {
            let pieces: Vec<String> = b.pieces.iter().map(|k| short(p.pieces[*k].0)).collect();
            out += &format!(
                "\"{}\",{},{},\"{}\",{}\n",
                p.size.replace('"', "\"\""),
                b.count,
                short(b.stock),
                pieces.join(" + "),
                short(b.left)
            );
        }
    }
    out
}

/// Bars cut alike.
#[derive(Clone, Debug, PartialEq)]
pub struct Cutting {
    pub stock: f64,
    /// How many of them.
    pub count: usize,
    /// The pieces from its beginning, as numbers of those asked for.
    pub pieces: Vec<usize>,
    /// What is left of each, and what a cut took.
    pub left: f64,
    pub cut: f64,
}

impl Cutting {
    /// Its pieces written out: `2×950 + 669`.
    pub fn said(&self, pieces: &[(f64, usize)]) -> String {
        let mut all: Vec<(usize, usize)> = Vec::new();
        for k in &self.pieces {
            match all.last_mut().filter(|l| l.0 == *k) {
                Some(l) => l.1 += 1,
                None => all.push((*k, 1)),
            }
        }
        let one = |(k, n): (usize, usize)| match n {
            1 => short(pieces[k].0),
            _ => format!("{n}×{}", short(pieces[k].0)),
        };
        all.into_iter().map(one).collect::<Vec<_>>().join(" + ")
    }

    /// How long the pieces on a bar are with the cuts between them and behind the last.
    pub fn used(&self, pieces: &[(f64, usize)]) -> f64 {
        let long: f64 = self.pieces.iter().map(|k| pieces[*k].0 + self.cut).sum();
        long - if self.left > 0.0 { 0.0 } else { self.cut }
    }
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Plan {
    pub bars: Vec<Cutting>,
    /// Pieces longer than any bar.
    pub over: Vec<usize>,
    /// No plan takes less of the stock than this one.
    pub best: bool,
}

impl Plan {
    /// The length of all bars together, and that of what is left of them.
    pub fn sums(&self) -> [f64; 2] {
        let sum = |f: fn(&Cutting) -> f64| self.bars.iter().map(|b| b.count as f64 * f(b)).sum();
        [sum(|b| b.stock), sum(|b| b.left)]
    }

    pub fn count(&self) -> usize {
        self.bars.iter().map(|b| b.count).sum()
    }
}

/// Tenths of a millimetre, as whole numbers.
fn tenths(v: f64) -> usize {
    (v * 10.0).round().max(0.0) as usize
}

/// The pieces of one section, as (length, how many), cut from the stock. Each takes its length
/// and a cut; the last one on a bar needs no cut when it ends where the bar does.
pub fn plan(pieces: &[(f64, usize)], stock: &Stock) -> Plan {
    let kerf = tenths(stock.kerf);
    // (room on a bar, what it costs, its length; a cut more, for the last piece)
    let mut bars: Vec<(usize, usize, f64)> = (stock.lengths.iter())
        .filter(|l| **l > stock.trim)
        .map(|l| (tenths(*l - stock.trim) + kerf, tenths(*l), *l))
        .collect();
    bars.sort_by_key(|b| b.0);
    bars.dedup();
    let most = bars.last().map_or(0, |b| b.0);
    let size: Vec<usize> = pieces.iter().map(|p| tenths(p.0).max(1) + kerf).collect();
    let over: Vec<usize> = (0..pieces.len())
        .filter(|k| size[*k] > most && pieces[*k].1 > 0)
        .collect();
    let mut wanted: Vec<usize> = (0..pieces.len())
        .filter(|k| size[*k] <= most)
        .flat_map(|k| std::iter::repeat_n(k, pieces[k].1))
        .collect();
    wanted.sort_by_key(|k| std::cmp::Reverse(size[*k]));
    if wanted.is_empty() {
        return Plan {
            over,
            best: true,
            ..Plan::default()
        };
    }
    let taken = |of: &Bars| -> usize { of.iter().map(|b| bars[b.0].1).sum() };
    // the bar that is the shortest for what lies on it
    let shortest = |own: &[usize]| {
        let sum: usize = own.iter().map(|k| size[*k]).sum();
        (0..bars.len()).find(|b| bars[*b].0 >= sum)
    };
    let mut all: Vec<Bars> = Vec::new();
    for (b, &(room, ..)) in bars.iter().enumerate() {
        if size[wanted[0]] > room {
            continue;
        }
        // every piece where it fits the closest, the longest first
        let mut out: Vec<(usize, Vec<usize>)> = Vec::new();
        for &k in &wanted {
            let fit = (out.iter_mut())
                .filter(|o| o.0 + size[k] <= room)
                .max_by_key(|o| o.0);
            match fit {
                Some(o) => {
                    o.0 += size[k];
                    o.1.push(k);
                }
                None => out.push((size[k], vec![k])),
            }
        }
        let close = out.into_iter().map(|o| o.1).collect::<Vec<_>>();
        // bar by bar, each filled as well as it can be with the longest that is left on it
        let mut rest = wanted.clone();
        let mut full = Vec::new();
        while !rest.is_empty() {
            let first = rest.remove(0);
            full.push(filled(vec![first], &mut rest, &size, room));
        }
        for way in [close, full] {
            let of = way
                .into_iter()
                .map(|own| (shortest(&own).unwrap_or(b), own));
            all.push(of.collect());
        }
    }
    // no plan takes less than the pieces are long, or has two that are over half on one bar
    let costs: Vec<(usize, usize)> = bars.iter().map(|b| (b.0, b.1)).collect();
    let step = costs.iter().fold(0, |a, b| shared(a, b.1));
    let whole = |v: f64| ((v / step as f64 - 1e-6).ceil().max(0.0) as usize) * step;
    let sum: usize = wanted.iter().map(|k| size[*k]).sum();
    let mut least = (costs.iter().map(|b| b.1 as f64 / b.0 as f64)).fold(f64::MAX, f64::min);
    least *= sum as f64;
    if let [one] = costs.as_slice() {
        let half = wanted.iter().filter(|k| 2 * size[**k] > one.0).count();
        least = least.max((half * one.1) as f64);
    }
    let best_yet = |all: &[Bars]| all.iter().map(taken).min().unwrap_or(usize::MAX);
    if best_yet(&all) > whole(least) {
        let until = Instant::now() + Duration::from_millis(1500);
        let mut chance = 0x9E37_79B9_7F4A_7C15u64;
        for turn in 0..400 {
            let (made, bound) = dived(&wanted, &size, &costs, until, turn, &mut chance);
            least = least.max(bound);
            all.extend(made);
            if best_yet(&all) <= whole(least) || Instant::now() > until {
                break;
            }
        }
    }
    let found = (all.into_iter())
        .min_by_key(|a| (taken(a), a.len()))
        .unwrap_or_default();
    let best = taken(&found) <= whole(least);
    let mut out: Vec<Cutting> = Vec::new();
    for (b, own) in found {
        let used: usize = own.iter().map(|k| size[*k]).sum();
        // (the last cut falls past the end when the piece ends there)
        let left = (bars[b].0 - used).saturating_sub(kerf) as f64 / 10.0;
        match (out.iter_mut()).find(|o| o.stock == bars[b].2 && o.pieces == own) {
            Some(o) => o.count += 1,
            None => out.push(Cutting {
                stock: bars[b].2,
                count: 1,
                pieces: own,
                left,
                cut: stock.kerf,
            }),
        }
    }
    out.sort_by(|a, b| (b.count.cmp(&a.count)).then(a.left.total_cmp(&b.left)));
    Plan {
        bars: out,
        over,
        best,
    }
}

/// The largest number both can be divided by.
fn shared(a: usize, b: usize) -> usize {
    match b {
        0 => a,
        _ => shared(b, a % b),
    }
}

/// Puts those of the pieces `rest` to the ones in `own` that fill a bar with so much `room`
/// best, and takes them out of `rest`.
fn filled(mut own: Vec<usize>, rest: &mut Vec<usize>, size: &[usize], room: usize) -> Vec<usize> {
    let used: usize = own.iter().map(|k| size[*k]).sum();
    let room = room.saturating_sub(used);
    // the sums that can be reached, and the last piece of each (by its place in `rest`)
    let mut by: Vec<u32> = vec![u32::MAX; room + 1];
    let mut full = 0;
    for (i, &k) in rest.iter().enumerate() {
        let s = size[k];
        if s > room {
            continue;
        }
        for at in (s..=(full + s).min(room)).rev() {
            if by[at] == u32::MAX && (at == s || by[at - s] != u32::MAX) {
                by[at] = i as u32;
                full = full.max(at);
            }
        }
        if full == room {
            break;
        }
    }
    let mut out = Vec::new();
    while full > 0 {
        let i = by[full] as usize;
        out.push(i);
        full -= size[rest[i]];
    }
    out.sort_unstable_by(|a, b| b.cmp(a));
    own.extend(out.into_iter().map(|i| rest.remove(i)));
    own.sort_by_key(|k| (std::cmp::Reverse(size[*k]), *k));
    own
}

/// Bars of the stock by their numbers, with the pieces on each.
type Bars = Vec<(usize, Vec<usize>)>;

/// A way to fill a bar: which, how many of every kind of piece, and how often it is wanted.
type Filling = (usize, Vec<usize>, f64);

/// The pieces `wanted` laid out by the fillings that would be the best if bars could be cut in
/// parts: whole ones of them are taken, then the same again for what is left (after Gilmore and
/// Gomory). Also how much stock no plan can do without. After the first `turn` which of them are
/// taken is left to chance.
fn dived(
    wanted: &[usize],
    size: &[usize],
    bars: &[(usize, usize)],
    until: Instant,
    turn: usize,
    chance: &mut u64,
) -> (Option<Bars>, f64) {
    let mut rest = wanted.to_vec();
    let mut out: Bars = Vec::new();
    let mut bound = None;
    while !rest.is_empty() {
        // (pieces as long as each other are of one kind)
        let mut kinds: Vec<(usize, usize)> = Vec::new();
        for k in &rest {
            match kinds.last_mut() {
                Some(l) if l.0 == size[*k] => l.1 += 1,
                _ => kinds.push((size[*k], 1)),
            }
        }
        let Some((cost, all)) = relaxed(&kinds, bars, until) else {
            return (None, bound.unwrap_or(0.0));
        };
        bound.get_or_insert(cost);
        let mut take: Vec<(usize, &Vec<usize>, usize)> = (all.iter())
            .map(|f| (f.0, &f.1, (f.2 + 1e-7).floor() as usize))
            .filter(|f| f.2 > 0)
            .collect();
        if take.is_empty() {
            let mut luck = || {
                *chance ^= *chance << 13;
                *chance ^= *chance >> 7;
                *chance ^= *chance << 17;
                (*chance >> 11) as f64 / (1u64 << 53) as f64
            };
            let most = (all.iter())
                .map(|f| (f.2 * if turn == 0 { 1.0 } else { 0.2 + luck() }, f))
                .max_by(|a, b| a.0.total_cmp(&b.0));
            take.extend(most.map(|(_, f)| (f.0, &f.1, 1)));
        }
        let before = rest.len();
        for (b, of, n) in take {
            for _ in 0..n {
                let mut own = Vec::new();
                for (kind, many) in kinds.iter().zip(of) {
                    for _ in 0..*many {
                        if let Some(i) = rest.iter().position(|k| size[*k] == kind.0) {
                            own.push(rest.remove(i));
                        }
                    }
                }
                let own = filled(own, &mut rest, size, bars[b].0);
                if !own.is_empty() {
                    out.push((b, own));
                }
            }
        }
        if rest.len() == before {
            return (None, bound.unwrap_or(0.0));
        }
    }
    // (a last bar may do with a shorter one)
    for (b, own) in &mut out {
        let sum: usize = own.iter().map(|k| size[*k]).sum();
        let fits = (0..bars.len()).filter(|k| bars[*k].0 >= sum);
        *b = fits.min_by_key(|k| bars[*k].1).unwrap_or(*b);
    }
    (Some(out), bound.unwrap_or(0.0))
}

/// How many of every kind (size, worth, how many there are; the one worth the most for its size
/// first) fill a bar
/// with so much `room` to be worth the most.
fn worthiest(kinds: &[(usize, f64, usize)], room: usize) -> (f64, Vec<usize>) {
    fn go(
        kinds: &[(usize, f64, usize)],
        k: usize,
        room: usize,
        worth: f64,
        own: &mut Vec<usize>,
        best: &mut (f64, Vec<usize>),
        left: &mut usize,
    ) {
        if worth > best.0 + 1e-9 {
            *best = (worth, own.clone());
        }
        let Some(&(size, each, many)) = kinds.get(k) else {
            return;
        };
        for n in (0..=many.min(room / size)).rev() {
            let now = worth + n as f64 * each;
            let rest = room - n * size;
            let next = kinds.get(k + 1).map_or(0.0, |k| k.1 / k.0 as f64);
            // (with fewer of this one it gets no better)
            if now + rest as f64 * next <= best.0 + 1e-9 || *left == 0 {
                break;
            }
            *left -= 1;
            own[k] = n;
            go(kinds, k + 1, rest, now, own, best, left);
            own[k] = 0;
        }
    }
    let mut best = (0.0, vec![0; kinds.len()]);
    let mut own = vec![0; kinds.len()];
    go(kinds, 0, room, 0.0, &mut own, &mut best, &mut 2_000_000);
    best
}

/// The least cost of bars, parts of bars allowed, for the `kinds` of pieces (size, how many),
/// and the fillings it is reached with.
fn relaxed(
    kinds: &[(usize, usize)],
    bars: &[(usize, usize)],
    until: Instant,
) -> Option<(f64, Vec<Filling>)> {
    let m = kinds.len();
    // to begin with every filling has one kind
    let mut basis: Vec<(usize, Vec<usize>)> = Vec::with_capacity(m);
    let mut inv = vec![vec![0.0; m]; m];
    for (i, k) in kinds.iter().enumerate() {
        let fit = |b: usize| (bars[b].0 / k.0).min(k.1);
        let per = |b: &usize| bars[*b].1 as f64 / fit(*b) as f64;
        let b = (0..bars.len())
            .filter(|b| bars[*b].0 >= k.0)
            .min_by(|a, b| per(a).total_cmp(&per(b)))?;
        let mut of = vec![0; m];
        of[i] = fit(b);
        inv[i][i] = 1.0 / of[i] as f64;
        basis.push((b, of));
    }
    loop {
        if Instant::now() > until {
            return None;
        }
        // what a piece of every kind costs now
        let price: Vec<f64> = (0..m)
            .map(|i| (0..m).map(|r| bars[basis[r].0].1 as f64 * inv[r][i]).sum())
            .collect();
        // the filling worth the most more than it costs
        let mut order: Vec<usize> = (0..m).filter(|i| price[*i] > 0.0).collect();
        let per = |i: &usize| price[*i] / kinds[*i].0 as f64;
        order.sort_by(|a, b| per(b).total_cmp(&per(a)));
        let sorted: Vec<(usize, f64, usize)> = (order.iter())
            .map(|i| (kinds[*i].0, price[*i], kinds[*i].1))
            .collect();
        let (gain, b, own) = (bars.iter().enumerate())
            .map(|(b, bar)| {
                let (worth, own) = worthiest(&sorted, bar.0);
                ((worth - bar.1 as f64) / bar.1 as f64, b, own)
            })
            .max_by(|a, b| a.0.total_cmp(&b.0))?;
        if gain <= 1e-7 {
            let all: Vec<Filling> = (0..m)
                .map(|r| {
                    let n = (0..m).map(|i| inv[r][i] * kinds[i].1 as f64).sum();
                    (basis[r].0, basis[r].1.clone(), n)
                })
                .collect();
            let cost = (all.iter()).map(|f| bars[f.0].1 as f64 * f.2).sum();
            return Some((cost, all));
        }
        let mut of = vec![0; m];
        (order.iter().zip(own)).for_each(|(i, n)| of[*i] = n);
        // it takes the place of the filling that runs out first
        let way: Vec<f64> = (0..m)
            .map(|r| (0..m).map(|i| inv[r][i] * of[i] as f64).sum())
            .collect();
        let has = |r: usize| (0..m).map(|i| inv[r][i] * kinds[i].1 as f64).sum::<f64>();
        let out = (0..m)
            .filter(|r| way[*r] > 1e-9)
            .min_by(|a, b| (has(*a) / way[*a]).total_cmp(&(has(*b) / way[*b])))?;
        let own: Vec<f64> = inv[out].iter().map(|v| v / way[out]).collect();
        for r in 0..m {
            if r != out {
                (0..m).for_each(|i| inv[r][i] -= way[r] * own[i]);
            }
        }
        inv[out] = own;
        basis[out] = (b, of);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn stock(lengths: &[f64], kerf: f64, trim: f64) -> Stock {
        Stock {
            lengths: lengths.to_vec(),
            kerf,
            trim,
        }
    }

    /// Everything asked for is cut once, and no bar is longer than it is.
    fn checked(pieces: &[(f64, usize)], s: &Stock) -> Plan {
        let p = plan(pieces, s);
        for (k, (_, n)) in pieces.iter().enumerate() {
            let on = |b: &Cutting| b.count * b.pieces.iter().filter(|i| **i == k).count();
            let made: usize = p.bars.iter().map(on).sum();
            assert_eq!(made, if p.over.contains(&k) { 0 } else { *n });
        }
        for b in &p.bars {
            let long: f64 = b.pieces.iter().map(|k| pieces[*k].0).sum();
            let cuts = s.kerf * (b.pieces.len() - 1) as f64;
            let over = b.stock - s.trim - long - cuts;
            assert!(over > -0.06 * b.pieces.len() as f64, "{b:?}");
            assert!((b.left - (over - s.kerf).max(0.0)).abs() < 0.06 * b.pieces.len() as f64);
        }
        p
    }

    #[test]
    fn bars_are_filled() {
        // two of each make a bar to the last cut
        let p = checked(&[(1997.0, 6), (997.0, 6)], &stock(&[6000.0], 3.0, 0.0));
        assert!(p.best && p.count() == 3, "{p:?}");
        assert!(p.sums()[1] < 1e-9);
        // three that are just a half each do not share one
        let p = checked(&[(3000.0, 3)], &stock(&[6000.0], 3.0, 0.0));
        assert!(p.best && p.count() == 3);
        let p = checked(&[(3000.0, 3)], &stock(&[6010.0], 3.0, 7.0));
        assert!(p.best && p.count() == 2);
        // where the longest first does not do: 6 + 3 + 3, 5 + 5 + 2 of 12
        let s = stock(&[12.0], 0.0, 0.0);
        let p = checked(&[(6.0, 1), (5.0, 2), (3.0, 2), (2.0, 1)], &s);
        assert!(p.best && p.count() == 2, "{p:?}");
    }

    #[test]
    fn the_shorter_bar_is_taken_where_it_does() {
        let s = stock(&[6000.0, 3000.0], 0.0, 0.0);
        let p = checked(&[(2900.0, 1), (5800.0, 1)], &s);
        assert!(p.best && p.sums()[0] == 9000.0, "{p:?}");
        let p = checked(&[(7000.0, 1), (500.0, 2)], &s);
        assert_eq!((p.over.as_slice(), p.sums()[0]), (&[0][..], 3000.0));
        assert!(plan(&[], &s).bars.is_empty());
    }

    #[test]
    fn many_pieces_leave_little() {
        let mut seed = 7u64;
        let mut next = |n: u64| {
            seed = seed
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            (seed >> 33) % n
        };
        for _ in 0..8 {
            let all: Vec<(f64, usize)> = (0..12)
                .map(|_| (200.0 + next(20000) as f64 / 10.0, 1 + next(9) as usize))
                .collect();
            let p = checked(&all, &stock(&[6000.0], 3.0, 10.0));
            let [long, left] = p.sums();
            assert!(p.best, "{left} of {long}");
            let p = checked(&all, &stock(&[6000.0, 12000.0, 4000.0], 2.5, 10.0));
            let [long, left] = p.sums();
            println!("{} {left} of {long}", p.best);
        }
    }
}
