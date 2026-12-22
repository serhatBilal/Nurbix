//! Lofts that guide curves lead between their sections, and lofts closed to a ring.
//!
//! Every section is taken by the length run along it, in pieces between the corners the loft
//! keeps, as a spline of degree five that has its places, directions and curvatures. The
//! smooth surface through the pieces is then pulled onto the guides: by how far each is from
//! it, less and less towards the guides beside it. What is smooth in the sections stays so
//! across a guide.

use super::*;
use nurbix_nurbs::construct::combine;
use nurbix_nurbs::fit::interpolate_curve_at;
use nurbix_nurbs::pieces::{closed_cubic, controls_of, knots_of, quintic, skin_closed, Rising};
use nurbix_nurbs::Vec4;

/// How near the splines come to the sections and the guides, by the size of it all.
const NEAR: f64 = 1e-7;
/// How far a guide may pass a section by, by the size of it all.
const MEET: f64 = 1e-3;

/// Place, direction and curvature of a curve by the length run along it.
pub(super) type At = [Vec3; 3];

/// A curve that leads the loft: its edges end to end.
#[derive(Clone, Debug)]
pub struct Guide {
    pub edges: Vec<Edge>,
}

impl Outline {
    /// Place, direction and curvature at the length `s`; at a joint those `after` it, or
    /// before it. `closed`: any length, round and round.
    pub(super) fn runs_at(&self, s: f64, after: bool, closed: bool) -> At {
        let (n, near) = (self.edges.len(), 1e-9 * self.len());
        let s = if closed {
            s.rem_euclid(self.len())
        } else {
            s.clamp(0.0, self.len())
        };
        let joint = (0..=n).find(|&i| (self.at[i] - s).abs() < near);
        let (i, t) = match joint {
            Some(j) if after && (j < n || closed) => (j % n, self.edges[j % n].range().0),
            Some(j) if j > 0 || closed => ((j + n - 1) % n, self.edges[(j + n - 1) % n].range().1),
            Some(_) => (0, self.edges[0].range().0),
            None => {
                let i = (0..n).rfind(|&i| self.at[i] <= s).unwrap_or(0);
                (i, self.param(i, s - self.at[i]))
            }
        };
        let e = &self.edges[i];
        let (ta, tb) = e.range();
        let way = if tb >= ta { 1.0 } else { -1.0 };
        // (the derivatives of the side asked for, where a spline has a joint of its own)
        let side = 1e-9 * (tb - ta) * if after { 1.0 } else { -1.0 };
        let (lo, hi) = (ta.min(tb), ta.max(tb));
        let td = (t + side).clamp(lo, hi);
        let (d, dd) = (e.curve.tangent(td), e.curve.second_derivative(td));
        let speed = d.length().max(1e-300);
        let along = d * (1.0 / speed);
        let bend = (dd - along * along.dot(dd)) * (1.0 / (speed * speed));
        let p = match joint {
            Some(j) if j < n => self.edges[j].start,
            Some(_) => self.edges[n - 1].end,
            None => e.curve.point(t),
        };
        [p, along * way, bend]
    }

    /// The lengths at which it may bend or turn at once: its joints, and those within its
    /// splines.
    pub(super) fn joints(&self) -> Vec<f64> {
        let mut out = self.at.clone();
        for (i, e) in self.edges.iter().enumerate() {
            let Curve::Nurbs(c) = &e.curve else {
                continue;
            };
            let (ta, tb) = e.range();
            let (lo, hi) = (ta.min(tb), ta.max(tb));
            let (p, k) = (c.degree(), c.knots());
            let near = 1e-9 * (hi - lo);
            for j in p + 1..k.len().saturating_sub(p + 1) {
                let first = k[j] - k[j - 1] > near;
                let many = k[j..].iter().take_while(|x| **x - k[j] <= near).count();
                if first && many + 1 >= p && k[j] > lo + near && k[j] < hi - near {
                    out.push(self.at[i] + self.run_to(i, k[j]));
                }
            }
        }
        out.sort_by(f64::total_cmp);
        out
    }

    /// The length run along edge `i` to its parameter `t`.
    fn run_to(&self, i: usize, t: f64) -> f64 {
        let (r, (ta, tb)) = (&self.runs[i], self.edges[i].range());
        let steps = r.len() - 1;
        let x = ((t - ta) / (tb - ta) * steps as f64).clamp(0.0, steps as f64);
        let k = (x as usize).min(steps - 1);
        let from = ta + (tb - ta) * k as f64 / steps as f64;
        r[k] + length(&self.edges[i].curve, from, t)
    }

    /// The length at which it comes nearest to `p`, and how near.
    fn nearest(&self, p: Vec3, closed: bool) -> (f64, f64) {
        let n = 64 * self.edges.len().min(32);
        let whole = self.len();
        let step = whole / n as f64;
        let off = |s: f64| (self.runs_at(s, true, closed)[0] - p).length();
        let best = (0..=n)
            .map(|k| k as f64 * step)
            .min_by(|a, b| off(*a).total_cmp(&off(*b)))
            .unwrap_or(0.0);
        let (mut lo, mut hi) = (best - step, best + step);
        if !closed {
            (lo, hi) = (lo.max(0.0), hi.min(whole));
        }
        for _ in 0..90 {
            let (x, y) = (lo + (hi - lo) / 3.0, hi - (hi - lo) / 3.0);
            if off(x) < off(y) {
                hi = y;
            } else {
                lo = x;
            }
        }
        // (a joint is met itself)
        let s = 0.5 * (lo + hi);
        let joint = self
            .at
            .iter()
            .copied()
            .find(|j| (j - s).abs() < 1e-5 * whole);
        let s = joint
            .filter(|j| off(*j) <= off(s) + 1e-7 * whole)
            .unwrap_or(s);
        (if closed { s.rem_euclid(whole) } else { s }, off(s))
    }
}

/// A piece of every section between two corners the loft keeps.
struct Piece {
    /// Where it starts and ends on each section, the end after the start.
    ends: Vec<(f64, f64)>,
    /// The guides that meet it: which, and where on each section.
    met: Vec<(usize, Vec<f64>)>,
    /// The whole of outlines without a corner, that runs on where it closes.
    round: bool,
}

/// The points along `b` between `b0` and `b1` that the points `pts` of another section between
/// its own ends go to: its corners `corners` each to one of them, in order, the rest by the
/// length run. `runs`: how far the points are along the other's piece (0 to 1).
fn between(pts: &[Vec3], runs: &[f64], corners: &[(f64, Vec3)], (b0, b1): (f64, f64)) -> Vec<f64> {
    let (m, k) = (pts.len(), corners.len());
    let mut held: Vec<Option<f64>> = vec![None; m];
    if k > 0 && k <= m {
        let cost = |j: usize, i: usize| {
            let d = corners[j].1 - pts[i];
            d.dot(d)
        };
        // least[j][i]: corners 0..=j placed, j at point i
        let mut least = vec![vec![f64::MAX; m]; k];
        let mut from = vec![vec![0usize; m]; k];
        least[0] = (0..m).map(|i| cost(0, i)).collect();
        for j in 1..k {
            let (mut low, mut who) = (f64::MAX, 0);
            for i in j..m {
                if least[j - 1][i - 1] < low {
                    (low, who) = (least[j - 1][i - 1], i - 1);
                }
                least[j][i] = low + cost(j, i);
                from[j][i] = who;
            }
        }
        let mut i = (k - 1..m)
            .min_by(|a, b| least[k - 1][*a].total_cmp(&least[k - 1][*b]))
            .unwrap_or(m - 1);
        for j in (0..k).rev() {
            held[i] = Some(corners[j].0);
            i = from[j][i];
        }
    }
    let mut out = Vec::with_capacity(m);
    let mut last = (0.0, b0);
    for i in 0..m {
        if let Some(s) = held[i] {
            out.push(s);
            last = (runs[i], s);
            continue;
        }
        let next = (i + 1..m).find_map(|j| held[j].map(|s| (runs[j], s)));
        let (r1, s1) = next.unwrap_or((1.0, b1));
        out.push(last.1 + (s1 - last.1) * (runs[i] - last.0) / (r1 - last.0));
    }
    out
}

/// The pieces the loft is made of by the outlines `of` (one of every section), whose ways
/// through are `ways`; `hits[g][i]`: where guide `g` meets section `i`.
fn pieces(of: &[&Outline], ways: &[Vec3], hits: &[Vec<f64>]) -> Result<Vec<Piece>, SectionsError> {
    let n = of.len();
    let sharp: Vec<Vec<f64>> = of.iter().map(|o| o.turns()).collect();
    let count = hits.len();
    // the guides in order round the first section, and so round every other
    let mut order: Vec<usize> = (0..count).collect();
    order.sort_by(|a, b| hits[*a][0].total_cmp(&hits[*b][0]));
    let mut at: Vec<Vec<f64>> = vec![Vec::new(); n];
    for i in 0..n {
        let first = order.first().map_or(0.0, |g| hits[*g][i]);
        let whole = of[i].len();
        let mut last = first - whole;
        for &g in &order {
            let s = first + (hits[g][i] - first).rem_euclid(whole);
            if s - last < 1e-6 * whole || s > first + whole * (1.0 - 1e-6) {
                return Err(SectionsError::Guide("two guides meet or cross".into()));
            }
            at[i].push(s);
            last = s;
        }
        at[i].push(first + whole);
    }
    // the corners in each stretch from guide to guide (the whole round where there is none)
    let near = |i: usize| 1e-6 * of[i].len();
    let is_sharp = |i: usize, s: f64| {
        let whole = of[i].len();
        sharp[i].iter().any(|c| {
            let d = (c - s).rem_euclid(whole);
            d.min(whole - d) < near(i)
        })
    };
    // leads[k]: a place on every section, whether it is a corner, and the guide that meets it
    let mut leads: Vec<(Vec<f64>, bool, Option<usize>)> = Vec::new();
    if count == 0 {
        let lead = (0..n).rev().max_by_key(|&i| sharp[i].len()).unwrap_or(0);
        let mut all: Vec<Vec<f64>> = vec![Vec::new(); n];
        all[lead] = if sharp[lead].is_empty() {
            vec![0.0]
        } else {
            sharp[lead].clone()
        };
        let mut step = |from: usize, to: usize| {
            all[to] = led(of[from], &all[from], ways[from], of[to], ways[to]);
        };
        (0..lead).rev().for_each(|i| step(i + 1, i));
        (lead + 1..n).for_each(|i| step(i - 1, i));
        for k in 0..all[lead].len() {
            let place = all.iter().map(|a| a[k]).collect();
            leads.push((place, !sharp[lead].is_empty(), None));
        }
    }
    for j in 0..count {
        let place: Vec<f64> = (0..n).map(|i| at[i][j]).collect();
        let corner = (0..n).any(|i| is_sharp(i, place[i]));
        leads.push((place, corner, Some(order[j])));
        let inside = |i: usize| -> Vec<f64> {
            let (a, b, whole) = (at[i][j], at[i][j + 1], of[i].len());
            let mut c: Vec<f64> = sharp[i]
                .iter()
                .map(|c| a + (c - a).rem_euclid(whole))
                .filter(|c| *c > a + near(i) && *c < b - near(i))
                .collect();
            c.sort_by(f64::total_cmp);
            c
        };
        let its: Vec<Vec<f64>> = (0..n).map(inside).collect();
        let lead = (0..n).rev().max_by_key(|&i| its[i].len()).unwrap_or(0);
        if its[lead].is_empty() {
            continue;
        }
        // each seen about its middle, of size one, its way through turned onto the lead's
        let see = |i: usize| {
            let (mid, size) = of[i].middle();
            Beside {
                mid,
                size,
                from: ways[i],
                to: ways[lead],
            }
        };
        let mut all: Vec<Vec<f64>> = vec![Vec::new(); n];
        all[lead] = its[lead].clone();
        let mut step = |from: usize, to: usize| {
            let (a, b) = (see(from), see(to));
            let pts: Vec<Vec3> = all[from].iter().map(|&s| a.at(of[from].point(s))).collect();
            let run = |s: &f64| (s - at[from][j]) / (at[from][j + 1] - at[from][j]);
            let runs: Vec<f64> = all[from].iter().map(run).collect();
            let corners: Vec<(f64, Vec3)> = its[to]
                .iter()
                .map(|&s| (s, b.at(of[to].point(s))))
                .collect();
            all[to] = between(&pts, &runs, &corners, (at[to][j], at[to][j + 1]));
        };
        (0..lead).rev().for_each(|i| step(i + 1, i));
        (lead + 1..n).for_each(|i| step(i - 1, i));
        for k in 0..its[lead].len() {
            leads.push((all.iter().map(|a| a[k]).collect(), true, None));
        }
    }
    // from corner to corner, with the guides between
    let m = leads.len();
    let first = leads.iter().position(|l| l.1);
    let round = first.is_none();
    let first = first.unwrap_or(0);
    let turn = |k: usize| -> Vec<f64> {
        // (one round further for those past the end)
        let laps = ((first + k) / m) as f64;
        let place = &leads[(first + k) % m].0;
        (0..n).map(|i| place[i] + laps * of[i].len()).collect()
    };
    let mut out = Vec::new();
    let mut start = 0;
    for k in 1..=m {
        if k < m && !leads[(first + k) % m].1 {
            continue;
        }
        let (a, b) = (turn(start), turn(k));
        let met = (start..=k).filter_map(|x| {
            if round && x == k {
                return None;
            }
            leads[(first + x) % m].2.map(|g| (g, turn(x)))
        });
        out.push(Piece {
            met: met.collect(),
            ends: a.into_iter().zip(b).collect(),
            round,
        });
        start = k;
    }
    let flat = |p: &Piece| (0..n).any(|i| p.ends[i].1 - p.ends[i].0 < near(i));
    if out.iter().any(flat) {
        return Err(SectionsError::Side("two of its edges run together".into()));
    }
    Ok(out)
}

/// Knots, the control points section after section, and where the guides meet the piece.
type Splines = (Vec<f64>, Vec<Vec<Vec3>>, Vec<f64>);

/// The splines of degree five of a piece on all sections, over the same knots: the degree-five
/// knots, and the control points section after section. `nodes`: where the guides meet it.
fn splines(of: &[&Outline], piece: &Piece, size: f64) -> Result<Splines, SectionsError> {
    let n = of.len();
    let failed = |why: &str| SectionsError::Side(why.into());
    // where each guide meets it, the mean over the sections
    let share = |i: usize, s: f64| (s - piece.ends[i].0) / (piece.ends[i].1 - piece.ends[i].0);
    let nodes: Vec<f64> = piece
        .met
        .iter()
        .map(|(_, s)| (0..n).map(|i| share(i, s[i])).sum::<f64>() / n as f64)
        .map(|x| if x < 1e-9 { 0.0 } else { x.min(1.0) })
        .map(|x| if x > 1.0 - 1e-9 { 1.0 } else { x })
        .collect();
    // the length run on every section by the parameter all share
    let mut run = Vec::with_capacity(n);
    for i in 0..n {
        let (mut x, mut y) = (vec![0.0], vec![piece.ends[i].0]);
        for ((_, s), u) in piece.met.iter().zip(&nodes) {
            if *u > 0.0 && *u < 1.0 {
                x.push(*u);
                y.push(s[i]);
            }
        }
        x.push(1.0);
        y.push(piece.ends[i].1);
        run.push(Rising::new(x, y, piece.round).map_err(|e| SectionsError::Side(e.to_string()))?);
    }
    let at = |i: usize, u: f64, after: bool| -> At {
        let [s, d, dd] = run[i].at(u, after);
        let [p, t, k] = of[i].runs_at(s, after, true);
        [p, t * d, k * (d * d) + t * dd]
    };
    // breaks where any section has a joint, then as many as it takes
    let mut breaks = vec![0.0, 1.0];
    breaks.extend(nodes.iter().copied());
    for i in 0..n {
        let (a, b) = piece.ends[i];
        let whole = of[i].len();
        for j in of[i].joints() {
            for lap in 0..3 {
                let s = j + lap as f64 * whole;
                if s > a + 1e-7 * whole && s < b - 1e-7 * whole {
                    breaks.push(run[i].inverse(s));
                }
            }
        }
    }
    breaks.sort_by(f64::total_cmp);
    let mut some: Vec<f64> = Vec::with_capacity(breaks.len());
    for b in breaks {
        // (the same joint on two sections, or the end, may differ by rounding)
        if some.last().is_none_or(|l| b - l > 1e-7) {
            some.push(b);
        }
    }
    *some.last_mut().expect("two") = 1.0;
    let mut breaks = vec![0.0];
    let mut stack: Vec<(f64, f64, usize)> = some.windows(2).map(|w| (w[0], w[1], 0)).collect();
    stack.reverse();
    let mut spans: Vec<Vec<Vec<Vec3>>> = vec![Vec::new(); n];
    while let Some((a, b, depth)) = stack.pop() {
        let h = b - a;
        let made: Vec<Vec<Vec3>> = (0..n)
            .map(|i| quintic(h, at(i, a, true), at(i, b, false)))
            .collect();
        let off = |i: usize| {
            [0.25, 0.5, 0.75]
                .iter()
                .map(|&t| {
                    let c: &[Vec3] = &made[i];
                    let mut p = c.to_vec();
                    for k in 1..6 {
                        for j in 0..6 - k {
                            p[j] = p[j] * (1.0 - t) + p[j + 1] * t;
                        }
                    }
                    (p[0] - at(i, a + h * t, true)[0]).length()
                })
                .fold(0.0, f64::max)
        };
        if depth < 10 && (0..n).any(|i| off(i) > NEAR * size) {
            let mid = 0.5 * (a + b);
            stack.push((mid, b, depth + 1));
            stack.push((a, mid, depth + 1));
            continue;
        }
        breaks.push(b);
        for (all, m) in spans.iter_mut().zip(made) {
            all.push(m);
        }
        if breaks.len() > 2000 {
            return Err(failed("its sections take too many pieces"));
        }
    }
    // as smooth at each break as all sections are
    let mut mult = vec![0; breaks.len()];
    for (k, m) in mult.iter_mut().enumerate().take(breaks.len() - 1).skip(1) {
        *m = 3;
        for i in 0..n {
            let (a, b) = (at(i, breaks[k], false), at(i, breaks[k], true));
            let whole = piece.ends[i].1 - piece.ends[i].0;
            if (a[1] - b[1]).length() > 1e-9 * whole {
                *m = 5;
            } else if (a[2] - b[2]).length() > 1e-6 * whole {
                *m = (*m).max(4);
            }
        }
    }
    let knots = knots_of(5, &breaks, &mult);
    let rows = spans
        .iter()
        .map(|s| controls_of(5, &breaks, &mult, s))
        .collect();
    Ok((knots, rows, nodes))
}

/// A guide as the loft follows it.
struct Led {
    run: Outline,
    closed: bool,
    /// Which outline of the sections it meets, and where on each.
    outline: usize,
    hits: Vec<f64>,
    /// The length run along it by the parameter across the sections.
    along: Rising,
}

/// Where guide `g` meets the sections.
fn follow(
    guide: &Guide,
    placed: &[Placed],
    params: &[f64],
    ring: bool,
    size: f64,
) -> Result<Led, SectionsError> {
    let refused = |why: String| SectionsError::Guide(why);
    let mut edges = guide.edges.clone();
    let (first, last) = match (edges.first(), edges.last()) {
        (Some(a), Some(b)) => (a.start, b.end),
        _ => return Err(refused("a guide has no curve".into())),
    };
    let closed = (first - last).length() < 1e-6 * size;
    if ring && !closed {
        return Err(refused(
            "a guide of a closed loft must be closed itself".into(),
        ));
    }
    for back in [false, true] {
        if back {
            let turned = edges.iter().rev().map(|e| {
                let (ta, tb) = e.range();
                Edge::spanning(e.curve.clone(), e.end, e.start, tb, ta)
            });
            edges = turned.collect();
        }
        let run = Outline::chain(edges.clone());
        let whole = run.len();
        for w in 0..edges.len() {
            let next = (w + 1) % edges.len();
            if next == 0 && !closed {
                continue;
            }
            let turn = edges[w]
                .end_tangents()
                .1
                .cross(edges[next].end_tangents().0);
            if turn.length() > SMOOTH {
                return Err(refused("a guide has a corner: it must run smoothly".into()));
            }
        }
        // where it comes through the plane of each section, nearest to an outline there
        let steps = 64 * edges.len().clamp(4, 64);
        let mut met: Vec<(f64, usize, f64, f64)> = Vec::new();
        for (i, p) in placed.iter().enumerate() {
            let off = |s: f64| (run.runs_at(s, true, closed)[0] - p.o).dot(p.n);
            let at = |k: usize| whole * k as f64 / steps as f64;
            let mut found: Vec<f64> = Vec::new();
            if !closed {
                found.extend([0.0, whole].iter().filter(|s| off(**s).abs() < MEET * size));
            }
            for k in 0..steps {
                let (mut a, mut b) = (at(k), at(k + 1));
                let (fa, fb) = (off(a), off(b.min(whole * (1.0 - 1e-15))));
                if fa * fb > 0.0 {
                    continue;
                }
                for _ in 0..80 {
                    let mid = 0.5 * (a + b);
                    if off(mid) * fa > 0.0 {
                        a = mid;
                    } else {
                        b = mid;
                    }
                }
                found.push(0.5 * (a + b));
            }
            let near = found.iter().flat_map(|&s| {
                let q = run.runs_at(s, true, closed)[0];
                p.outlines.iter().enumerate().map(move |(l, o)| {
                    let (h, d) = o.nearest(q, true);
                    (s, l, h, d)
                })
            });
            let best = near.min_by(|a, b| a.3.total_cmp(&b.3));
            match best {
                Some(m) if m.3 <= MEET * size => met.push(m),
                Some(m) => {
                    return Err(refused(format!(
                        "a guide passes section {} by {:.3}: it must meet every section's outline",
                        i + 1,
                        m.3
                    )))
                }
                None => return Err(refused(format!("a guide does not reach section {}", i + 1))),
            }
        }
        if met.iter().any(|m| m.1 != met[0].1) {
            return Err(refused(
                "a guide goes from the outline of a section to a hole of another".into(),
            ));
        }
        let mut s: Vec<f64> = met.iter().map(|m| m.0).collect();
        if closed {
            for k in 1..s.len() {
                s[k] = s[0] + (s[k] - s[0]).rem_euclid(whole);
            }
        }
        if ring {
            s.push(s[0] + whole);
        }
        if s.windows(2).any(|w| w[1] <= w[0]) {
            continue;
        }
        let along = Rising::new(params.to_vec(), s, ring)
            .map_err(|e| SectionsError::Side(e.to_string()))?;
        return Ok(Led {
            outline: met[0].1,
            hits: met.iter().map(|m| m.2).collect(),
            run,
            closed,
            along,
        });
    }
    Err(refused(
        "a guide does not meet the sections one after another".into(),
    ))
}

/// The surface `skin` of a piece pulled onto the guides that meet it.
fn pulled(
    skin: NurbsSurface,
    piece: &Piece,
    nodes: &[f64],
    guides: &[&Led],
    params: &[f64],
    ring: bool,
    size: f64,
) -> Result<NurbsSurface, SectionsError> {
    if piece.met.is_empty() {
        return Ok(skin);
    }
    let bad = |e: nurbix_nurbs::Error| SectionsError::Side(e.to_string());
    // how much each guide counts along the piece: all at its own place, none at another's or
    // at a corner without one
    let mut x: Vec<f64> = nodes.to_vec();
    if piece.round {
        if x.len() < 3 {
            // (between them, half way round from one another, none)
            let more: Vec<f64> = match x[..] {
                [_] => vec![1.0 / 3.0, 2.0 / 3.0],
                [_, b] => vec![0.5 * b, 0.5 * (1.0 + b)],
                _ => Vec::new(),
            };
            x.extend(more);
        }
        x.push(1.0);
    } else {
        x.extend([0.0, 1.0].iter().filter(|e| !nodes.contains(e)));
    }
    x.sort_by(f64::total_cmp);
    let count = nodes.len();
    // rows of values of every guide's share at `x`; with two more places between two guides
    // the shares there are what a smooth way between them has
    let value = |g: usize, u: f64| -> f64 {
        let own = nodes[g];
        let same = |a: f64| (a - u).abs() < 1e-12 || (piece.round && (a - u).abs() > 1.0 - 1e-12);
        if same(own) {
            return 1.0;
        }
        if !piece.round || nodes.iter().any(|n| same(*n)) || count > 2 {
            return 0.0;
        }
        match count {
            1 => 0.25,
            _ => 0.5,
        }
    };
    let k = x.len();
    let mut rows = vec![Vec3::ZERO; k * count];
    for (i, u) in x.iter().enumerate() {
        for g in 0..count {
            rows[i * count + g] = Vec3::new(value(g, *u), 0.0, 0.0);
        }
    }
    let (deg_u, knots_u, shares) = if piece.round {
        let (knots, c) = closed_cubic(&x, &rows, count).map_err(bad)?;
        (3, knots, c)
    } else {
        let deg = (k - 1).min(3);
        let mut c = Vec::new();
        let mut knots = Vec::new();
        for g in 0..count {
            let v: Vec<Vec3> = (0..k).map(|i| rows[i * count + g]).collect();
            let s = interpolate_curve_at(&v, &x, deg).map_err(bad)?;
            knots = s.knots().to_vec();
            c.push(s.control_points().iter().map(|h| h.x).collect::<Vec<f64>>());
        }
        let n = c[0].len();
        let c = (0..n * count).map(|i| Vec3::new(c[i % count][i / count], 0.0, 0.0));
        (deg, knots, c.collect())
    };
    // how far each guide is from the surface
    let way = |g: usize, v: f64| {
        let led = guides[piece.met[g].0];
        let s = led.along.at(v, true)[0];
        led.run.runs_at(s, true, led.closed)[0] - skin.point_at(nodes[g], v)
    };
    // (where it does not quite meet a section, the section stays)
    let miss: Vec<Vec<Vec3>> = (0..count)
        .map(|g| params.iter().map(|&v| way(g, v)).collect())
        .collect();
    let spread = |g: usize, v: f64| {
        let k = params
            .partition_point(|&p| p <= v)
            .clamp(1, params.len() - 1);
        let t = (v - params[k - 1]) / (params[k] - params[k - 1]);
        let t = t * t * t * (10.0 - 15.0 * t + 6.0 * t * t);
        miss[g][k - 1] * (1.0 - t) + miss[g][k] * t
    };
    let mut per = 8;
    let (knots_v, pulls) = loop {
        let mut at = vec![0.0];
        for w in params.windows(2) {
            at.extend((1..=per).map(|k| w[0] + (w[1] - w[0]) * k as f64 / per as f64));
        }
        let rows: Vec<Vec3> = at
            .iter()
            .flat_map(|&v| (0..count).map(move |g| (g, v)))
            .map(|(g, v)| way(g, v) - spread(g, v))
            .collect();
        let curve = |knots: &[f64], c: &[Vec3], g: usize| {
            let own: Vec<Vec3> = c.iter().skip(g).step_by(count).copied().collect();
            NurbsCurve::new_bspline(3, knots.to_vec(), &own).map_err(bad)
        };
        let (knots, c) = if ring {
            closed_cubic(&at, &rows, count).map_err(bad)?
        } else {
            let mut all = Vec::new();
            let mut knots = Vec::new();
            for g in 0..count {
                let own: Vec<Vec3> = rows.iter().skip(g).step_by(count).copied().collect();
                let c = interpolate_curve_at(&own, &at, 3).map_err(bad)?;
                knots = c.knots().to_vec();
                all.push(
                    c.control_points()
                        .iter()
                        .map(|h| h.project())
                        .collect::<Vec<_>>(),
                );
            }
            let n = all[0].len();
            (
                knots,
                (0..n * count).map(|i| all[i % count][i / count]).collect(),
            )
        };
        let mut off: f64 = 0.0;
        for g in 0..count {
            let c = curve(&knots, &c, g)?;
            for w in at.windows(2) {
                let v = 0.5 * (w[0] + w[1]);
                off = off.max((c.point_at(v) - (way(g, v) - spread(g, v))).length());
            }
        }
        if off <= NEAR * size || per >= 64 {
            break (knots, c);
        }
        per *= 2;
    };
    let (nu, nv) = (shares.len() / count, pulls.len() / count);
    let mut net = Vec::with_capacity(nu * nv);
    for i in 0..nu {
        for j in 0..nv {
            let mut p = Vec3::ZERO;
            for g in 0..count {
                p += pulls[j * count + g] * shares[i * count + g].x;
            }
            net.push(Vec4::from_point(p, 1.0));
        }
    }
    let pull = NurbsSurface::from_homogeneous((deg_u, 3), (knots_u, knots_v), (nu, nv), net)
        .map_err(bad)?;
    combine(&[(&skin, 1.0), (&pull, 1.0)]).map_err(bad)
}

/// The control points of a side of `s`: along `u` at the start of `v`, or along `v` at an end
/// of `u`.
fn border(s: &NurbsSurface, along_u: bool, end: bool) -> Result<NurbsCurve, SectionsError> {
    let (nu, nv) = s.net_size();
    let c = s.control_points();
    let (p, knots, row): (usize, &[f64], Vec<Vec4>) = if along_u {
        let j = if end { nv - 1 } else { 0 };
        (
            s.degrees().0,
            s.knots_u(),
            (0..nu).map(|i| c[i * nv + j]).collect(),
        )
    } else {
        let i = if end { nu - 1 } else { 0 };
        (s.degrees().1, s.knots_v(), c[i * nv..(i + 1) * nv].to_vec())
    };
    NurbsCurve::from_homogeneous(p, knots.to_vec(), row)
        .map_err(|e| SectionsError::Side(e.to_string()))
}

/// The loft through `sections` led by `guides`, or closed to a ring.
pub(super) fn loft_guided(
    sections: &[Section],
    how: &LoftHow,
    guides: &[Guide],
) -> Result<Part, SectionsError> {
    let ring = how.ring;
    if how.ruled {
        return Err(SectionsError::Side(
            "a ruled loft goes straight: it takes no guides and closes to no ring".into(),
        ));
    }
    if ring && sections.len() < 3 {
        return Err(SectionsError::Ring);
    }
    let placed = placed(sections, ring)?;
    let n = placed.len();
    let mids: Vec<Vec3> = placed.iter().map(|p| p.outlines[0].middle().0).collect();
    let mut run = vec![0.0];
    for i in 1..n + usize::from(ring) {
        run.push(run[i - 1] + (mids[i % n] - mids[i - 1]).length());
    }
    let long = run[run.len() - 1];
    if long.is_nan() || long <= 0.0 {
        return Err(SectionsError::Crossing);
    }
    let params: Vec<f64> = run.iter().map(|r| r / long).collect();
    let far = placed
        .iter()
        .map(|p| p.outlines[0].len())
        .fold(0.0, f64::max);
    let size = long.max(far);
    let led: Vec<Led> = guides
        .iter()
        .map(|g| follow(g, &placed, &params, ring, size))
        .collect::<Result<_, _>>()?;
    let ways: Vec<Vec3> = placed.iter().map(|p| p.n).collect();
    let mut sides = Vec::new();
    let (mut first_cap, mut last_cap) = (Vec::new(), Vec::new());
    for l in 0..placed[0].outlines.len() {
        let of: Vec<&Outline> = placed.iter().map(|p| &p.outlines[l]).collect();
        let its: Vec<&Led> = led.iter().filter(|g| g.outline == l).collect();
        let hits: Vec<Vec<f64>> = its.iter().map(|g| g.hits.clone()).collect();
        let pieces = pieces(&of, &ways, &hits)?;
        let m = pieces.len();
        let mut made: Vec<NurbsSurface> = Vec::with_capacity(m);
        for piece in &pieces {
            let (knots, rows, nodes) = splines(&of, piece, size)?;
            let bad = |e: nurbix_nurbs::Error| SectionsError::Side(e.to_string());
            let skin = if ring {
                let mut all: Vec<Vec3> = rows.iter().flatten().copied().collect();
                all.extend(&rows[0]);
                skin_closed(5, &knots, &all, &params).map_err(bad)?
            } else {
                let curves: Vec<NurbsCurve> = rows
                    .iter()
                    .map(|r| NurbsCurve::new_bspline(5, knots.clone(), r))
                    .collect::<Result<_, _>>()
                    .map_err(bad)?;
                let end = |k: usize, i: usize| {
                    let next = if k == 0 { i + 1 } else { i - 1 };
                    let turn = placed[i].n.dot(placed[next].n).clamp(-1.0, 1.0).acos();
                    how.square[k].map(|w| Way::All(placed[i].n * (w / (turn / 4.0).cos().powi(2))))
                };
                skin_through(&curves, &params, 3, end(0, 0), end(1, n - 1)).map_err(bad)?
            };
            made.push(pulled(skin, piece, &nodes, &its, &params, ring, size)?);
        }
        let edge = |c: NurbsCurve| {
            let ends = (c.point_at(c.domain().0), c.point_at(c.domain().1));
            (Arc::new(c), ends)
        };
        let shared: Vec<[Vec<Arc<Edge>>; 2]> = pieces
            .iter()
            .zip(&made)
            .map(|(p, s)| -> Result<[Vec<Arc<Edge>>; 2], SectionsError> {
                if ring {
                    // (the surface's own line where it closes)
                    let (c, (a, b)) = edge(border(s, true, false)?);
                    let e = Arc::new(Edge::spanning(Curve::Nurbs(c), a, b, 0.0, 1.0));
                    return Ok([vec![e.clone()], vec![e]]);
                }
                Ok([0, n - 1].map(|i| {
                    let e = of[i].between(p.ends[i].0, p.ends[i].1);
                    e.into_iter().map(Arc::new).collect()
                }))
            })
            .collect::<Result<_, _>>()?;
        let rungs: Vec<Arc<Edge>> = (0..m)
            .map(|k| -> Result<Arc<Edge>, SectionsError> {
                let (c, _) = edge(border(&made[k], false, false)?);
                let (p, q) = (shared[k][0][0].start, shared[k][1][0].start);
                Ok(Arc::new(Edge::spanning(Curve::Nurbs(c), p, q, 0.0, 1.0)))
            })
            .collect::<Result<_, _>>()?;
        for (k, s) in made.into_iter().enumerate() {
            let (surface, same_sense) = flat(&s, long)
                .map(|s| (s, true))
                .unwrap_or_else(|| (Surface::nurbs(s), true));
            let mut coedges: Vec<_> = shared[k][0].iter().map(|e| co(e, true)).collect();
            coedges.push(co(&rungs[(k + 1) % m], true));
            coedges.extend(shared[k][1].iter().rev().map(|e| co(e, false)));
            coedges.push(co(&rungs[k], false));
            sides.push(Face {
                surface,
                same_sense,
                loops: vec![Loop { coedges }],
            });
        }
        let round = |i: usize| shared.iter().flat_map(move |s| &s[i]);
        let back: Vec<_> = round(0).map(|e| co(e, false)).collect();
        first_cap.push(Loop {
            coedges: back.into_iter().rev().collect(),
        });
        last_cap.push(Loop {
            coedges: round(1).map(|e| co(e, true)).collect(),
        });
    }
    let mut faces = Vec::new();
    if !ring {
        faces.push(cap(&placed[0], &sections[0], -1.0, first_cap));
        faces.push(cap(&placed[n - 1], &sections[n - 1], 1.0, last_cap));
    }
    faces.extend(sides);
    Ok(Part {
        name: "loft".into(),
        faces,
        ..Default::default()
    })
}

#[cfg(test)]
mod tests {
    use super::super::tests::{circle, on, plane, rect, slab, up, volume};
    use super::*;
    use nurbix_nurbs::fit::interpolate_curve;
    use std::f64::consts::{PI, TAU};

    fn spline(pts: &[[f64; 3]]) -> Guide {
        let pts: Vec<Vec3> = pts.iter().map(|p| Vec3::new(p[0], p[1], p[2])).collect();
        let c = interpolate_curve(&pts, 3.min(pts.len() - 1)).unwrap();
        Guide {
            edges: vec![Edge::spanning(
                Curve::Nurbs(Arc::new(c)),
                pts[0],
                pts[pts.len() - 1],
                0.0,
                1.0,
            )],
        }
    }

    /// How far the farthest of the points of `g` is from the sides of `p`.
    fn off(p: &Part, g: &Guide) -> f64 {
        let near = |q: Vec3| {
            let sides = p
                .faces
                .iter()
                .filter(|f| matches!(f.surface, Surface::Nurbs(_)));
            sides
                .map(|f| {
                    let (u, v) = f.surface.inverse(q, None);
                    (f.surface.point(u, v) - q).length()
                })
                .fold(f64::MAX, f64::min)
        };
        g.edges
            .iter()
            .flat_map(|e| {
                (0..=40).map(move |k| {
                    e.curve
                        .point(e.range().0 + (e.range().1 - e.range().0) * k as f64 / 40.0)
                })
            })
            .map(near)
            .fold(0.0, f64::max)
    }

    fn round(r: [f64; 3]) -> Vec<Section> {
        let at = |i: usize| on(circle([0.0; 2], r[i], 0.0), vec![], up(20.0 * i as f64));
        (0..3).map(at).collect()
    }

    #[test]
    fn guides_lead_the_sides_and_leave_the_sections() {
        let s = round([10.0, 10.0, 10.0]);
        // one bulges out, one stays straight
        let out = spline(&[
            [10.0, 0.0, 0.0],
            [13.0, 0.0, 10.0],
            [10.0, 0.0, 20.0],
            [8.5, 0.0, 30.0],
            [10.0, 0.0, 40.0],
        ]);
        let straight = spline(&[[-10.0, 0.0, 0.0], [-10.0, 0.0, 20.0], [-10.0, 0.0, 40.0]]);
        for guides in [vec![out.clone()], vec![out.clone(), straight.clone()]] {
            let p = loft_sections(&s, &LoftHow::default(), &guides).unwrap();
            for g in &guides {
                assert!(off(&p, g) < 1e-4, "{}", off(&p, g));
            }
            // the middle section is still in it
            let mid = Guide {
                edges: s[1].loops[0].clone(),
            };
            assert!(off(&p, &mid) < 1e-4, "{}", off(&p, &mid));
            assert!(volume(&p) > 0.95 * PI * 100.0 * 40.0);
            // smooth all round, also across the guides and where the side closes
            assert_eq!(p.faces.len(), 3);
            let Surface::Nurbs(n) = &p.faces[2].surface else {
                panic!("a spline side")
            };
            for v in [0.13, 0.4, 0.77] {
                let (a, b) = (n.partials(0.0, v, 2), n.partials(1.0, v, 2));
                for k in 0..3 {
                    let d = (a[k][0] - b[k][0]).length();
                    assert!(d < 1e-3 * (1.0 + a[k][0].length()), "{k} {d}");
                }
            }
        }
    }

    #[test]
    fn a_guide_on_the_surface_changes_nothing() {
        let s = round([10.0, 10.0, 10.0]);
        let g = spline(&[[0.0, 10.0, 0.0], [0.0, 10.0, 15.0], [0.0, 10.0, 40.0]]);
        let p = loft_sections(&s, &LoftHow::default(), &[g]).unwrap();
        let v = volume(&p);
        assert!((v - PI * 100.0 * 40.0).abs() < 1.0, "{v}");
    }

    #[test]
    fn corners_follow_guides_and_the_others_stay_straight() {
        let s = [
            on(rect(20.0, 20.0), vec![], up(0.0)),
            on(rect(20.0, 20.0), vec![], up(30.0)),
        ];
        let g = spline(&[[10.0, 10.0, 0.0], [14.0, 14.0, 15.0], [10.0, 10.0, 30.0]]);
        let p = loft_sections(&s, &LoftHow::default(), std::slice::from_ref(&g)).unwrap();
        assert_eq!(p.faces.len(), 6);
        assert!(off(&p, &g) < 1e-4);
        // (the two sides away from it stay planes)
        let flat = p
            .faces
            .iter()
            .filter(|f| matches!(f.surface, Surface::Plane(_)));
        assert_eq!(flat.count(), 4);
        assert!(volume(&p) > 12_000.0);
    }

    #[test]
    fn a_ring_of_circles_is_a_torus() {
        let n = 12;
        let s: Vec<Section> = (0..n)
            .map(|k| {
                let a = TAU * k as f64 / n as f64;
                let (x, y) = (a.cos(), a.sin());
                let f = plane([30.0 * x, 30.0 * y, 0.0], [-y, x, 0.0], [x, y, 0.0]);
                on(circle([0.0; 2], 6.0, 0.0), vec![], f)
            })
            .collect();
        let ring = LoftHow {
            ring: true,
            ..Default::default()
        };
        let p = loft_sections(&s, &ring, &[]).unwrap();
        assert_eq!(p.faces.len(), 1);
        let v = volume(&p);
        let want = 2.0 * PI * PI * 30.0 * 36.0;
        assert!((v - want).abs() < 2e-3 * want, "{v} {want}");
        assert_eq!(
            loft_sections(&s[..2], &ring, &[]).unwrap_err(),
            SectionsError::Ring
        );
    }

    #[test]
    fn guides_that_cannot_lead_are_refused_with_the_reason() {
        let s = round([10.0, 8.0, 10.0]);
        let why = |g: Guide| match loft_sections(&s, &LoftHow::default(), &[g]) {
            Err(SectionsError::Guide(w)) => w,
            other => panic!("{other:?}"),
        };
        let past = spline(&[[10.0, 0.0, 0.0], [10.0, 0.0, 20.0], [10.0, 0.0, 40.0]]);
        assert!(why(past).contains("passes section 2 by 2.000"));
        let short = spline(&[[10.0, 0.0, 0.0], [8.0, 0.0, 20.0], [8.0, 0.0, 30.0]]);
        assert!(why(short).contains("does not reach section 3"));
        let line = |a: [f64; 3], b: [f64; 3]| {
            let (a, b) = (Vec3::new(a[0], a[1], a[2]), Vec3::new(b[0], b[1], b[2]));
            Edge::new(Curve::Line { o: a, dir: b - a }, a, b, true)
        };
        let bent = Guide {
            edges: vec![
                line([10.0, 0.0, 0.0], [8.0, 0.0, 20.0]),
                line([8.0, 0.0, 20.0], [10.0, 0.0, 40.0]),
            ],
        };
        assert!(why(bent).contains("corner"));
    }

    #[test]
    fn random_guides_are_followed_and_the_solids_are_sound() {
        let bad: Vec<String> = (0..60u64)
            .filter_map(|seed| {
                let mut state = seed.wrapping_mul(0x9e37_79b9_7f4a_7c15) | 1;
                let mut next = || {
                    state ^= state << 13;
                    state ^= state >> 7;
                    state ^= state << 17;
                    (state >> 11) as f64 / (1u64 << 53) as f64
                };
                let n = 2 + (next() * 3.0) as usize;
                let sections: Vec<Section> = (0..n)
                    .map(|i| {
                        let o = [3.0 * next(), 3.0 * next(), 25.0 * i as f64];
                        let z = [0.3 * (next() - 0.5), 0.3 * (next() - 0.5), 1.0];
                        let (w, h) = (16.0 + 6.0 * next(), 14.0 + 6.0 * next());
                        let shape = match (next() * 3.0) as usize {
                            0 => rect(w, h),
                            1 => slab(w, h, 3.0),
                            _ => circle([0.0; 2], 0.5 * w, 0.0),
                        };
                        on(shape, vec![], plane(o, z, [1.0, 0.0, 0.0]))
                    })
                    .collect();
                // guides at angles round the sections, bulging a little between them
                let count = 1 + (next() * 4.0) as usize;
                let turn = TAU * next();
                let guides: Vec<Guide> = (0..count)
                    .map(|g| {
                        let a = turn + TAU * (g as f64 + 0.3 * next()) / count as f64;
                        let met: Vec<Vec3> = sections
                            .iter()
                            .map(|s| {
                                let far = s.plane.at(40.0 * a.cos(), 40.0 * a.sin(), 0.0);
                                let o = Outline::new(s.loops[0].clone(), 100.0).unwrap();
                                o.runs_at(o.nearest(far, true).0, true, true)[0]
                            })
                            .collect();
                        let mut pts = vec![met[0]];
                        for w in met.windows(2) {
                            let out = Vec3::new(a.cos(), a.sin(), 0.0) * (3.0 * (next() - 0.4));
                            pts.push((w[0] + w[1]) * 0.5 + out);
                            pts.push(w[1]);
                        }
                        let pts: Vec<[f64; 3]> = pts.iter().map(|p| [p.x, p.y, p.z]).collect();
                        spline(&pts)
                    })
                    .collect();
                let p = match loft_sections(&sections, &LoftHow::default(), &guides) {
                    Ok(p) => p,
                    Err(e) => return Some(format!("{seed}: {e}")),
                };
                let run = || {
                    let v = volume(&p);
                    let off = guides.iter().map(|g| off(&p, g)).fold(0.0, f64::max);
                    (v, off)
                };
                match std::panic::catch_unwind(std::panic::AssertUnwindSafe(run)) {
                    Err(_) => Some(format!("{seed}: not closed")),
                    Ok((v, _)) if v <= 0.0 => Some(format!("{seed}: volume {v}")),
                    Ok((_, o)) if o > 1e-3 => Some(format!("{seed}: off by {o:.5}")),
                    Ok(_) => None,
                }
            })
            .collect();
        assert!(bad.is_empty(), "{} of 60: {bad:#?}", bad.len());
    }
}
