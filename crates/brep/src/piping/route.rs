//! Ways for pipes from one opening to another along the axes, with as few corners as can be.

use nurbix_nurbs::Vec3;
use std::cmp::Ordering;
use std::collections::BinaryHeap;

/// A place the way leads through: an opening, which it leaves (or comes to) against `out`, the
/// way the opening looks, or a point.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Stop {
    pub at: Vec3,
    pub out: Option<Vec3>,
}

#[derive(Clone, Debug)]
pub struct Want<'a> {
    /// How far it goes straight on from the first opening before it may turn, and before the
    /// last.
    pub lead: [f64; 2],
    /// The least length between two corners.
    pub least: f64,
    /// More places along each axis it may turn at.
    pub more: [&'a [f64]; 3],
}

fn axis(k: usize) -> Vec3 {
    let d = [Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 1.0, 0.0)];
    let z = Vec3::new(0.0, 0.0, 1.0);
    let v = d.get(k / 2).copied().unwrap_or(z);
    if k.is_multiple_of(2) {
        v
    } else {
        v * -1.0
    }
}

fn of(v: Vec3, k: usize) -> f64 {
    [v.x, v.y, v.z][k]
}

#[derive(Clone, Copy, PartialEq)]
struct Next {
    cost: f64,
    state: usize,
}

impl Eq for Next {}

impl Ord for Next {
    fn cmp(&self, o: &Next) -> Ordering {
        (o.cost.total_cmp(&self.cost)).then(o.state.cmp(&self.state))
    }
}

impl PartialOrd for Next {
    fn partial_cmp(&self, o: &Next) -> Option<Ordering> {
        Some(self.cmp(o))
    }
}

/// The corners of a way through all of `stops` in turn, its two ends with them. `free` tells
/// whether a straight stretch may be there. None: there is no such way.
pub fn square(stops: &[Stop], want: &Want, free: &dyn Fn(Vec3, Vec3) -> bool) -> Option<Vec<Vec3>> {
    let (first, last) = (stops.first()?, stops.last()?);
    if stops.len() < 2 {
        return None;
    }
    // where the way may first turn, and where it last may
    let led = |s: &Stop, k: usize| s.out.map_or(s.at, |o| s.at + o * want.lead[k]);
    let mut through: Vec<Vec3> = stops.iter().map(|s| s.at).collect();
    *through.first_mut()? = led(first, 0);
    *through.last_mut()? = led(last, 1);
    for (s, p) in [(first, through[0]), (last, *through.last()?)] {
        if s.out.is_some() && !free(s.at, p) {
            return None;
        }
    }
    // the ways it may come from: six, and one of an opening that looks another way
    let mut dirs: Vec<Vec3> = (0..6).map(axis).collect();
    let begins: Vec<usize> = match first.out {
        Some(o) => {
            let k = dirs.iter().position(|d| d.dot(o) > 1.0 - 1e-9);
            vec![k.unwrap_or_else(|| {
                dirs.push(o);
                6
            })]
        }
        None => (0..6).collect(),
    };
    let bend = 1e3
        + 100.0
            * (through.windows(2))
                .map(|w| (w[1] - w[0]).length())
                .sum::<f64>();
    // the best way to each stop by the direction it comes in
    let mut best: Vec<(usize, f64, Vec<Vec3>)> =
        begins.iter().map(|d| (*d, 0.0, vec![through[0]])).collect();
    for (k, w) in through.windows(2).enumerate() {
        let ends = k + 2 == through.len();
        let into = last.out.filter(|_| ends);
        best = reach(
            w[0],
            w[1],
            &best,
            &dirs,
            into,
            want,
            bend,
            free,
            [k == 0, ends],
        );
        if best.is_empty() {
            return None;
        }
    }
    let (_, _, way) = best.into_iter().min_by(|a, b| a.1.total_cmp(&b.1))?;
    let mut out: Vec<Vec3> = Vec::new();
    let ended = first.out.map(|_| first.at).into_iter().chain(way);
    for p in ended.chain(last.out.map(|_| last.at)) {
        // a point on the way straight on is no corner
        if let [.., a, b] = out[..] {
            let (d, e) = (b - a, p - b);
            if d.cross(e).length() <= 1e-9 * d.length() * e.length().max(1e-12) && d.dot(e) >= 0.0 {
                out.pop();
            }
        }
        if out.last().is_none_or(|q| (*q - p).length() > 1e-9) {
            out.push(p);
        }
    }
    Some(out)
}

/// The ways from `a` to `b`, each from one of those that come to `a`.
#[allow(clippy::too_many_arguments)]
fn reach(
    a: Vec3,
    b: Vec3,
    from: &[(usize, f64, Vec<Vec3>)],
    dirs: &[Vec3],
    into: Option<Vec3>,
    want: &Want,
    bend: f64,
    free: &dyn Fn(Vec3, Vec3) -> bool,
    [begins, ends]: [bool; 2],
) -> Vec<(usize, f64, Vec<Vec3>)> {
    // where it may turn along each axis, those asked for before those that only help
    let lines: [Vec<(f64, f64)>; 3] = std::array::from_fn(|k| {
        let (p, q) = (of(a, k), of(b, k));
        let l = want.least;
        let mut all = vec![(p, 0.0), (q, 0.0), (0.5 * (p + q), 1.0)];
        for v in [p, q] {
            all.extend([
                (v - l, 2.0),
                (v + l, 2.0),
                (v - 2.0 * l, 3.0),
                (v + 2.0 * l, 3.0),
            ]);
        }
        all.extend(want.more[k].iter().map(|v| (*v, 2.0)));
        let mut out: Vec<(f64, f64)> = Vec::new();
        for (v, rank) in all {
            if out.iter().all(|o| (o.0 - v).abs() > 1e-6) {
                out.push((v, rank));
            }
        }
        out
    });
    let n = lines.each_ref().map(Vec::len);
    let count = n[0] * n[1] * n[2];
    let at = |i: usize| {
        let (x, y, z) = (i % n[0], i / n[0] % n[1], i / n[0] / n[1]);
        [x, y, z]
    };
    let place = |i: [usize; 3]| Vec3::new(lines[0][i[0]].0, lines[1][i[1]].0, lines[2][i[2]].0);
    let index = |i: [usize; 3]| i[0] + n[0] * (i[1] + n[1] * i[2]);
    let d = dirs.len();
    let mut cost = vec![f64::MAX; count * d];
    let mut before = vec![usize::MAX; count * d];
    let mut heap = BinaryHeap::new();
    for (k, c, _) in from {
        let s = index([0, 0, 0]) * d + k;
        cost[s] = *c;
        heap.push(Next { cost: *c, state: s });
    }
    let goal: [usize; 3] = std::array::from_fn(|k| {
        let found = lines[k].iter().position(|v| (v.0 - of(b, k)).abs() <= 1e-6);
        found.unwrap_or(0)
    });
    let goal = index(goal);
    let mut out: Vec<(usize, f64, Vec<Vec3>)> = Vec::new();
    if (a - b).length() < 1e-9 {
        return from.to_vec();
    }
    while let Some(Next { cost: c, state }) = heap.pop() {
        if c > cost[state] {
            continue;
        }
        let (i, came) = (state / d, state % d);
        if i == goal {
            // (into an opening it may turn once more by a right angle at the most)
            let turn = into.map_or(1.0, |o| -dirs[came].dot(o));
            if turn < -1e-6 {
                continue;
            }
            let more = if turn < 1.0 - 1e-9 { bend } else { 0.0 };
            let mut way = vec![place(at(i))];
            let mut s = state;
            while before[s] != usize::MAX {
                s = before[s];
                way.push(place(at(s / d)));
            }
            way.reverse();
            let Some(start) = from.iter().find(|f| f.0 == s % d) else {
                continue;
            };
            let mut all = start.2.clone();
            all.extend(way.into_iter().skip(1));
            out.push((came, c + more, all));
            continue;
        }
        let here = at(i);
        let p = place(here);
        for (to, way) in dirs.iter().enumerate().take(6) {
            let turn = dirs[came].dot(*way);
            if turn < -1e-6 {
                continue;
            }
            let on = turn > 1.0 - 1e-9;
            // (straight on only from where it starts: else the longer move was there before)
            if on && i != index([0, 0, 0]) {
                continue;
            }
            let k = to / 2;
            for (j, (v, rank)) in lines[k].iter().enumerate() {
                let along = (v - p_of(p, k)) * if to % 2 == 0 { 1.0 } else { -1.0 };
                if along <= 1e-9 {
                    continue;
                }
                let mut there = here;
                there[k] = j;
                let q = index(there);
                // room for the corners at its two ends (at a point between it may turn); where it
                // goes straight on from an opening, or into one, the way led there has room for one
                let free_start = begins && from.len() > 1 && i == 0;
                let into_it = q == goal && into.is_some_and(|o| -way.dot(o) > 1.0 - 1e-9);
                let out_of_it = on && begins && from.len() == 1;
                let corners = f64::from(u8::from(!on && !free_start))
                    + f64::from(u8::from(q != goal || !ends || (into.is_some() && !into_it)));
                let led = f64::from(u8::from(into_it)) + f64::from(u8::from(out_of_it));
                if along < 0.5 * want.least * (corners - led) - 1e-9 {
                    continue;
                }
                let turned = if on || free_start { 0.0 } else { bend };
                // (of ways alike that which goes along x first, then y: it does not jump to
                // another when an end is moved a little)
                let late = (k + 1..3).filter(|j| here[*j] != 0).count() as f64;
                let least_of_all = 1e-6 * along * (rank + late) + 1e-3 * rank;
                let c = c + along + least_of_all + turned;
                let s = q * d + to;
                if c < cost[s] && free(p, place(there)) {
                    cost[s] = c;
                    before[s] = state;
                    heap.push(Next { cost: c, state: s });
                }
            }
        }
    }
    out
}

fn p_of(p: Vec3, k: usize) -> f64 {
    of(p, k)
}
