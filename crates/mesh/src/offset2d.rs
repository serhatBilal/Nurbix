//! Offsets of regions in the plane: the material bounded by closed loops (even-odd nesting:
//! an outline, holes in it, islands in the holes), grown or shrunk by a distance, its corners
//! rounded where it grows. What a cutter of radius `d` leaves as its centre's path round a part
//! (grown by `d`), or how far into a pocket it reaches (shrunk).
//!
//! Each loop is offset on its own, a line beside each edge at the distance on the side away
//! from the material and an arc round each corner from one line to the next (the short way:
//! a true round corner where the edges turn away, a loop back where they turn in). These raw
//! loops cross themselves and one another wherever the result is not simply them; they are cut
//! where they cross, and a piece is kept only where it lies the full distance from every edge
//! and on the right side of the material (outside it when growing, inside when shrinking).
//! The pieces kept join end to end into the result's loops. So corners turning in, gaps
//! narrower than twice the distance, holes too small for it and parts that grow together are
//! all one rule; the method is the classic one of offset by raw curves and trimming by
//! distance (as in CAM systems' contour offsetting), written here for Nurbix.
//!
//! Loops come out with the material on their left (outlines anticlockwise, holes clockwise),
//! arcs as points on the circle no more than `tol` apart in sag. Every point is the distance
//! from the edges to within `tol`, and to within a few times it where an arc meets an edge's
//! line almost tangentially (the chords between samples cross a little early).

/// A point in the plane.
pub type P2 = [f64; 2];

/// The region bounded by `loops` (even-odd), grown by `d` (shrunk when `d` is negative), its
/// arcs within `tol` of true circles. Loops with the material on their left.
pub fn offset(loops: &[Vec<P2>], d: f64, tol: f64) -> Vec<Vec<P2>> {
    let src = oriented(loops);
    if src.is_empty() {
        return Vec::new();
    }
    if d == 0.0 {
        return src;
    }
    let tol = tol.max(1e-9);
    let raw: Vec<Vec<P2>> = src.iter().map(|l| raw_offset(l, d, tol)).collect();
    let edges = Edges::new(&src, d.abs());
    // the raw loops cut where they cross, into pieces
    let pieces = split(&raw);
    let kept: Vec<Vec<P2>> = pieces
        .into_iter()
        .filter(|p| {
            let (q, chord) = probe(p);
            // a point between samples of an arc sags inward by up to `tol`; the samples and
            // the lines' ends lie the distance off exactly (a loop back round a corner turning
            // in falls short of it by d (1 - cos(turn / 2)), however small the turn)
            let slack = if chord { 2.0 * tol } else { 0.0 } + 1e-9 * edges.scale;
            edges.distance(q) >= d.abs() - slack && inside(&src, q) == (d < 0.0)
        })
        .collect();
    let mut out = chain(kept, 1e-9 * edges.scale.max(1.0));
    // what is left of loops that vanished (a sliver between two cuts)
    out.retain(|l| l.len() >= 3 && area(l).abs() > tol * tol);
    for l in &mut out {
        tidy(l, 1e-12 * edges.scale.max(1.0));
    }
    out
}

/// Signed area (positive anticlockwise).
pub fn area(l: &[P2]) -> f64 {
    let n = l.len();
    (0..n)
        .map(|i| {
            let (a, b) = (l[i], l[(i + 1) % n]);
            a[0] * b[1] - b[0] * a[1]
        })
        .sum::<f64>()
        * 0.5
}

/// The distance from `p` to the nearest edge of `loops`.
pub fn distance(loops: &[Vec<P2>], p: P2) -> f64 {
    loops
        .iter()
        .flat_map(|l| (0..l.len()).map(move |i| (l[i], l[(i + 1) % l.len()])))
        .map(|s| seg_distance(p, s))
        .fold(f64::MAX, f64::min)
}

/// Whether `p` lies in the region of `loops` (even-odd).
pub fn inside(loops: &[Vec<P2>], p: P2) -> bool {
    let mut c = false;
    for l in loops {
        let n = l.len();
        for i in 0..n {
            let (a, b) = (l[i], l[(i + 1) % n]);
            if (a[1] > p[1]) != (b[1] > p[1])
                && p[0] < (b[0] - a[0]) * (p[1] - a[1]) / (b[1] - a[1]) + a[0]
            {
                c = !c;
            }
        }
    }
    c
}

/// How deep each loop lies in the others (0 for an outline, 1 for a hole in it, ...).
pub fn depths(loops: &[Vec<P2>]) -> Vec<usize> {
    (0..loops.len())
        .map(|i| {
            let p = loops[i][0];
            (0..loops.len())
                .filter(|&j| j != i && inside(std::slice::from_ref(&loops[j]), p))
                .count()
        })
        .collect()
}

/// `loops` without repeated points, each turned to have the material on its left: an
/// outline (even depth) anticlockwise, a hole (odd depth) clockwise.
pub fn oriented(loops: &[Vec<P2>]) -> Vec<Vec<P2>> {
    let mut ls: Vec<Vec<P2>> = loops
        .iter()
        .map(|l| {
            let mut l = l.clone();
            tidy(&mut l, 0.0);
            l
        })
        .filter(|l| l.len() >= 3 && area(l) != 0.0)
        .collect();
    let dep = depths(&ls);
    for (l, k) in ls.iter_mut().zip(dep) {
        if (area(l) > 0.0) != (k % 2 == 0) {
            l.reverse();
        }
    }
    ls
}

/// Drops repeated points (closer than `eps`), the closing point too.
fn tidy(l: &mut Vec<P2>, eps: f64) {
    l.dedup_by(|a, b| (a[0] - b[0]).hypot(a[1] - b[1]) <= eps);
    while l.len() > 1 && {
        let (a, b) = (l[0], l[l.len() - 1]);
        (a[0] - b[0]).hypot(a[1] - b[1]) <= eps
    } {
        l.pop();
    }
}

/// The raw offset of a loop with the material on its left: each edge moved `d` to its right
/// (away from the material), an arc round each corner between them, the short way.
fn raw_offset(l: &[P2], d: f64, tol: f64) -> Vec<P2> {
    let n = l.len();
    let normal = |i: usize| {
        let (a, b) = (l[i], l[(i + 1) % n]);
        let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
        let len = dx.hypot(dy);
        [dy / len * d, -dx / len * d]
    };
    let r = d.abs();
    // the angle between samples on an arc of radius r sagging no more than tol
    let step = if tol >= r {
        std::f64::consts::FRAC_PI_2
    } else {
        2.0 * (1.0 - tol / r).acos()
    }
    .max(1e-3);
    let mut out = Vec::with_capacity(2 * n);
    for (i, &p) in l.iter().enumerate() {
        let (prev, next) = (normal((i + n - 1) % n), normal(i));
        // round the corner from the previous edge's line to this one's
        let a0 = prev[1].atan2(prev[0]);
        let mut turn = next[1].atan2(next[0]) - a0;
        if turn > std::f64::consts::PI {
            turn -= 2.0 * std::f64::consts::PI;
        } else if turn < -std::f64::consts::PI {
            turn += 2.0 * std::f64::consts::PI;
        }
        out.push([p[0] + prev[0], p[1] + prev[1]]);
        let k = (turn.abs() / step).ceil() as usize;
        for s in 1..k {
            let a = a0 + turn * s as f64 / k as f64;
            out.push([p[0] + r * a.cos(), p[1] + r * a.sin()]);
        }
        out.push([p[0] + next[0], p[1] + next[1]]);
    }
    out
}

/// A point well inside a piece, and whether it lies between two samples (on a chord): the
/// vertex halfway along it, or the middle of a piece that is one segment.
fn probe(p: &[P2]) -> (P2, bool) {
    if p.len() < 3 {
        let j = p.len() - 1;
        return ([0.5 * (p[0][0] + p[j][0]), 0.5 * (p[0][1] + p[j][1])], true);
    }
    let seg = |i: usize| (p[i + 1][0] - p[i][0]).hypot(p[i + 1][1] - p[i][1]);
    let total: f64 = (0..p.len() - 1).map(seg).sum();
    let mut s = 0.0;
    let mut best = (f64::MAX, 1);
    for i in 1..p.len() - 1 {
        s += seg(i - 1);
        let off = (s - 0.5 * total).abs();
        if off < best.0 {
            best = (off, i);
        }
    }
    (p[best.1], false)
}

/// The source edges, bucketed to find the nearest within reach quickly.
struct Edges {
    segs: Vec<(P2, P2)>,
    cell: f64,
    grid: std::collections::HashMap<(i64, i64), Vec<usize>>,
    scale: f64,
}

impl Edges {
    fn new(loops: &[Vec<P2>], reach: f64) -> Edges {
        let mut segs = Vec::new();
        let (mut lo, mut hi) = ([f64::MAX; 2], [f64::MIN; 2]);
        for l in loops {
            for i in 0..l.len() {
                segs.push((l[i], l[(i + 1) % l.len()]));
                for k in 0..2 {
                    lo[k] = lo[k].min(l[i][k]);
                    hi[k] = hi[k].max(l[i][k]);
                }
            }
        }
        let scale = (hi[0] - lo[0]).hypot(hi[1] - lo[1]);
        let avg = segs
            .iter()
            .map(|(a, b)| (b[0] - a[0]).hypot(b[1] - a[1]))
            .sum::<f64>()
            / segs.len().max(1) as f64;
        // cells about as big as the reach, but not so small that long edges fill thousands
        let cell = reach.max(avg).max(scale / 512.0).max(1e-9);
        let mut grid: std::collections::HashMap<(i64, i64), Vec<usize>> = Default::default();
        for (s, (a, b)) in segs.iter().enumerate() {
            let (x0, x1) = (a[0].min(b[0]), a[0].max(b[0]));
            let (y0, y1) = (a[1].min(b[1]), a[1].max(b[1]));
            for x in (x0 / cell).floor() as i64..=(x1 / cell).floor() as i64 {
                for y in (y0 / cell).floor() as i64..=(y1 / cell).floor() as i64 {
                    grid.entry((x, y)).or_default().push(s);
                }
            }
        }
        Edges {
            segs,
            cell,
            grid,
            scale,
        }
    }

    /// The distance from `p` to the nearest edge, looked for within the reach the edges were
    /// bucketed for and a cell more (farther counts as that far).
    fn distance(&self, p: P2) -> f64 {
        let (cx, cy) = (
            (p[0] / self.cell).floor() as i64,
            (p[1] / self.cell).floor() as i64,
        );
        let mut best = f64::MAX;
        for x in cx - 2..=cx + 2 {
            for y in cy - 2..=cy + 2 {
                if let Some(l) = self.grid.get(&(x, y)) {
                    for &s in l {
                        best = best.min(seg_distance(p, self.segs[s]));
                    }
                }
            }
        }
        best
    }
}

fn seg_distance(p: P2, (a, b): (P2, P2)) -> f64 {
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let l2 = dx * dx + dy * dy;
    let t = if l2 > 0.0 {
        (((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / l2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    (p[0] - a[0] - dx * t).hypot(p[1] - a[1] - dy * t)
}

/// The loops cut at every point where two of their segments cross: the pieces between those
/// points, each from one crossing to the next along its loop (a loop crossed nowhere is one
/// closed piece, its first point repeated at its end). A crossing point is computed once and
/// shared by the pieces meeting there.
fn split(loops: &[Vec<P2>]) -> Vec<Vec<P2>> {
    // segments: (loop, index)
    let segs: Vec<(usize, usize)> = loops
        .iter()
        .enumerate()
        .flat_map(|(k, l)| (0..l.len()).map(move |i| (k, i)))
        .collect();
    let end = |(k, i): (usize, usize)| {
        let l = &loops[k];
        (l[i], l[(i + 1) % l.len()])
    };
    let (mut lo, mut hi) = ([f64::MAX; 2], [f64::MIN; 2]);
    for l in loops {
        for p in l {
            for k in 0..2 {
                lo[k] = lo[k].min(p[k]);
                hi[k] = hi[k].max(p[k]);
            }
        }
    }
    let n = (segs.len() as f64).sqrt().ceil().clamp(1.0, 1024.0);
    let cell = ((hi[0] - lo[0]).max(hi[1] - lo[1]) / n).max(1e-12);
    let mut grid: std::collections::HashMap<(i64, i64), Vec<usize>> = Default::default();
    for (s, &g) in segs.iter().enumerate() {
        let (a, b) = end(g);
        for x in ((a[0].min(b[0]) - lo[0]) / cell).floor() as i64
            ..=((a[0].max(b[0]) - lo[0]) / cell).floor() as i64
        {
            for y in ((a[1].min(b[1]) - lo[1]) / cell).floor() as i64
                ..=((a[1].max(b[1]) - lo[1]) / cell).floor() as i64
            {
                grid.entry((x, y)).or_default().push(s);
            }
        }
    }
    // per segment, the crossings along it: (parameter, point id)
    let mut cuts: Vec<Vec<(f64, usize)>> = vec![Vec::new(); segs.len()];
    let mut points: Vec<P2> = Vec::new();
    let mut seen = std::collections::HashSet::new();
    for list in grid.values() {
        for x in 0..list.len() {
            for y in x + 1..list.len() {
                let (s, t) = (list[x].min(list[y]), list[x].max(list[y]));
                if !seen.insert((s, t)) {
                    continue;
                }
                let (gs, gt) = (segs[s], segs[t]);
                // neighbours along one loop meet at their shared point
                if gs.0 == gt.0 {
                    let len = loops[gs.0].len();
                    if (gs.1 + 1) % len == gt.1 || (gt.1 + 1) % len == gs.1 {
                        continue;
                    }
                }
                let ((a, b), (c, d)) = (end(gs), end(gt));
                if let Some((u, v)) = crossing(a, b, c, d) {
                    let id = points.len();
                    points.push([a[0] + (b[0] - a[0]) * u, a[1] + (b[1] - a[1]) * u]);
                    cuts[s].push((u, id));
                    cuts[t].push((v, id));
                }
            }
        }
    }
    // walk each loop, starting a piece at each crossing
    let mut pieces = Vec::new();
    let mut s0 = 0;
    for l in loops {
        let m = l.len();
        let mine = &mut cuts[s0..s0 + m];
        for c in mine.iter_mut() {
            c.sort_by(|a, b| a.0.total_cmp(&b.0));
        }
        let first = (0..m).find(|&i| !mine[i].is_empty());
        match first {
            None => {
                let mut p = l.clone();
                p.push(l[0]);
                pieces.push(p);
            }
            Some(f) => {
                // from the first crossing of segment f round to it again
                let mut cur: Vec<P2> = vec![points[mine[f][0].1]];
                let mut i = f;
                let mut skip = 1;
                loop {
                    for &(_, id) in &mine[i][skip..] {
                        let q = points[id];
                        cur.push(q);
                        pieces.push(std::mem::replace(&mut cur, vec![q]));
                    }
                    skip = 0;
                    i = (i + 1) % m;
                    cur.push(l[i]);
                    if i == f {
                        // back on the first segment: up to its first crossing
                        let q = points[mine[f][0].1];
                        cur.push(q);
                        pieces.push(cur);
                        break;
                    }
                }
            }
        }
        s0 += m;
    }
    pieces.retain(|p| p.len() >= 2);
    pieces
}

/// Where segments `a b` and `c d` cross, as parameters along each (ends included, so that a
/// loop running through a point of another is cut there too; parallel ones never cross).
fn crossing(a: P2, b: P2, c: P2, d: P2) -> Option<(f64, f64)> {
    let r = [b[0] - a[0], b[1] - a[1]];
    let s = [d[0] - c[0], d[1] - c[1]];
    let den = r[0] * s[1] - r[1] * s[0];
    let scale = (r[0].abs() + r[1].abs()) * (s[0].abs() + s[1].abs());
    if den.abs() <= 1e-14 * scale {
        return None;
    }
    let q = [c[0] - a[0], c[1] - a[1]];
    let u = (q[0] * s[1] - q[1] * s[0]) / den;
    let v = (q[0] * r[1] - q[1] * r[0]) / den;
    // (a crossing exactly at a segment's start belongs to the segment before it)
    let ok = |t: f64| t > 0.0 && t <= 1.0;
    (ok(u) && ok(v)).then_some((u, v))
}

/// Pieces joined end to end into closed loops (a piece's end meets the next one's start).
fn chain(pieces: Vec<Vec<P2>>, eps: f64) -> Vec<Vec<P2>> {
    let key = |p: P2| ((p[0] / eps).round() as i64, (p[1] / eps).round() as i64);
    let mut starts: std::collections::HashMap<(i64, i64), Vec<usize>> = Default::default();
    for (i, p) in pieces.iter().enumerate() {
        starts.entry(key(p[0])).or_default().push(i);
    }
    let mut used = vec![false; pieces.len()];
    let mut out = Vec::new();
    for i in 0..pieces.len() {
        if used[i] {
            continue;
        }
        used[i] = true;
        let mut l: Vec<P2> = pieces[i].clone();
        let begin = key(l[0]);
        loop {
            let e = key(l[l.len() - 1]);
            if e == begin {
                l.pop();
                out.push(l);
                break;
            }
            let next = starts
                .get(&e)
                .and_then(|c| c.iter().copied().find(|&j| !used[j]));
            match next {
                Some(j) => {
                    used[j] = true;
                    l.extend_from_slice(&pieces[j][1..]);
                }
                // an open chain: the result is not closed there (should not happen)
                None => break,
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::PI;

    fn square(x: f64, y: f64, s: f64) -> Vec<P2> {
        vec![[x, y], [x + s, y], [x + s, y + s], [x, y + s]]
    }

    fn total(ls: &[Vec<P2>]) -> f64 {
        ls.iter().map(|l| area(l)).sum()
    }

    /// Every point of the result is `d` from the source's edges, to `tol`.
    fn on_offset(src: &[Vec<P2>], out: &[Vec<P2>], d: f64, tol: f64) {
        let e = Edges::new(&oriented(src), d.abs());
        for l in out {
            for p in l {
                let dist = (0..e.segs.len())
                    .map(|s| seg_distance(*p, e.segs[s]))
                    .fold(f64::MAX, f64::min);
                assert!((dist - d.abs()).abs() <= tol + 1e-9, "{p:?}: {dist}");
            }
        }
    }

    #[test]
    fn a_square_grows_round_cornered_and_shrinks_square() {
        let src = vec![square(0.0, 0.0, 10.0)];
        let g = offset(&src, 2.0, 1e-4);
        assert_eq!(g.len(), 1);
        let want = 100.0 + 4.0 * 10.0 * 2.0 + PI * 4.0;
        assert!((total(&g) - want).abs() < 0.01, "{} vs {want}", total(&g));
        on_offset(&src, &g, 2.0, 1e-4);
        let s = offset(&src, -2.0, 1e-4);
        assert_eq!(s.len(), 1);
        assert!((total(&s) - 36.0).abs() < 1e-9, "{}", total(&s));
        assert_eq!(s[0].len(), 4, "{:?}", s[0]);
        on_offset(&src, &s, 2.0, 1e-4);
        // either way in, the result anticlockwise (material on the left)
        let cw: Vec<Vec<P2>> = src
            .iter()
            .map(|l| l.iter().rev().copied().collect())
            .collect();
        assert!((total(&offset(&cw, 2.0, 1e-4)) - want).abs() < 0.01);
    }

    #[test]
    fn an_l_shapes_inner_corner_stays_sharp_growing_and_rounds_shrinking() {
        // an L: 10 × 10 less its top right 6 × 6
        let src = vec![vec![
            [0.0, 0.0],
            [10.0, 0.0],
            [10.0, 4.0],
            [4.0, 4.0],
            [4.0, 10.0],
            [0.0, 10.0],
        ]];
        let g = offset(&src, 1.0, 1e-4);
        assert_eq!(g.len(), 1);
        // the inner corner of the grown L is the point (5, 5)
        assert!(g[0]
            .iter()
            .any(|p| (p[0] - 5.0).abs() < 1e-9 && (p[1] - 5.0).abs() < 1e-9));
        // area: the L (64) plus a band of 1 along its 40 of outline, corners: five round
        // (quarter discs) out, one in (a square of 1 counted twice)
        let want = 64.0 + 40.0 - 1.0 + 5.0 * PI / 4.0;
        assert!((total(&g) - want).abs() < 0.01, "{} vs {want}", total(&g));
        on_offset(&src, &g, 1.0, 1e-4);
        let s = offset(&src, -1.0, 1e-4);
        assert_eq!(s.len(), 1);
        on_offset(&src, &s, 1.0, 1e-4);
        // shrunk: an L of arms 2 wide; its inner corner a quarter circle of radius 1 round (4, 4)
        let want = 8.0 * 2.0 + 2.0 * 6.0 + (1.0 - PI / 4.0);
        assert!((total(&s) - want).abs() < 0.01, "{} vs {want}", total(&s));
    }

    #[test]
    fn parts_closer_than_twice_the_distance_grow_into_one() {
        let src = vec![square(0.0, 0.0, 10.0), square(13.0, 0.0, 10.0)];
        // 3 apart: grown by 1 they stay two, by 2 they are one
        let a = offset(&src, 1.0, 1e-4);
        assert_eq!(a.len(), 2);
        let b = offset(&src, 2.0, 1e-4);
        assert_eq!(b.len(), 1, "{}", b.len());
        on_offset(&src, &b, 2.0, 1e-4);
        assert!(total(&b) > 2.0 * (100.0 + 80.0) - 2.0 * 4.0 * 10.0 / 2.0);
    }

    #[test]
    fn a_hole_too_small_for_the_distance_closes() {
        // a plate with a hole of 3 and one of 8 across: grown by 2 (a cutter of 4 round the
        // part) only the big hole is left, smaller by 2 all round
        let mut plate = square(0.0, 0.0, 40.0);
        plate.reverse();
        let src = vec![plate, square(5.0, 5.0, 3.0), square(20.0, 20.0, 8.0)];
        let g = offset(&src, 2.0, 1e-4);
        assert_eq!(g.len(), 2, "{g:?}");
        let holes: Vec<&Vec<P2>> = g.iter().filter(|l| area(l) < 0.0).collect();
        assert_eq!(holes.len(), 1);
        assert!((area(holes[0]) + 16.0).abs() < 1e-9, "{}", area(holes[0]));
    }

    #[test]
    fn a_waist_narrower_than_twice_the_distance_shrinks_into_two() {
        // two squares joined by a strip 1 wide
        let src = vec![vec![
            [0.0, 0.0],
            [10.0, 0.0],
            [10.0, 4.5],
            [20.0, 4.5],
            [20.0, 0.0],
            [30.0, 0.0],
            [30.0, 10.0],
            [20.0, 10.0],
            [20.0, 5.5],
            [10.0, 5.5],
            [10.0, 10.0],
            [0.0, 10.0],
        ]];
        let s = offset(&src, -1.0, 1e-4);
        assert_eq!(s.len(), 2, "{s:?}");
        // each the square shrunk to 8 × 8, with a little bump where the strip left it (the
        // points a full 1 from both ends of the opening, out to x = 10 - √0.75)
        for l in &s {
            assert!(area(l) > 64.0 && area(l) < 64.1, "{}", area(l));
        }
        assert!((area(&s[0]) - area(&s[1])).abs() < 1e-6);
        on_offset(&src, &s, 1.0, 1e-4);
    }

    #[test]
    fn a_circle_grows_and_shrinks_by_its_radius() {
        let n = 360;
        let c: Vec<P2> = (0..n)
            .map(|k| {
                let t = 2.0 * PI * k as f64 / n as f64;
                [10.0 * t.cos(), 10.0 * t.sin()]
            })
            .collect();
        let g = offset(std::slice::from_ref(&c), 3.0, 1e-4);
        let poly = |r: f64| 0.5 * n as f64 * r * r * (2.0 * PI / n as f64).sin();
        assert_eq!(g.len(), 1);
        assert!(
            (total(&g) - poly(13.0)).abs() / poly(13.0) < 1e-3,
            "{}",
            total(&g)
        );
        let s = offset(std::slice::from_ref(&c), -3.0, 1e-4);
        assert_eq!(s.len(), 1);
        assert!(
            (total(&s) - poly(7.0)).abs() / poly(7.0) < 1e-3,
            "{}",
            total(&s)
        );
        // shrunk past its radius it is gone
        assert!(offset(std::slice::from_ref(&c), -10.5, 1e-4).is_empty());
    }

    #[test]
    fn a_star_shrinks_and_grows_consistently() {
        // a star of 7 points: every point of the results the distance from its edges
        let star: Vec<P2> = (0..14)
            .map(|k| {
                let t = PI * k as f64 / 7.0;
                let r = if k % 2 == 0 { 20.0 } else { 8.0 };
                [r * t.cos(), r * t.sin()]
            })
            .collect();
        for d in [-2.0, -0.5, 0.7, 3.0] {
            let o = offset(std::slice::from_ref(&star), d, 1e-4);
            assert!(!o.is_empty(), "{d}");
            on_offset(std::slice::from_ref(&star), &o, d, 1e-4);
            for l in &o {
                assert!(area(l) > 0.0, "{d}");
            }
        }
    }

    #[test]
    fn random_shapes_offset_to_what_the_definition_says() {
        // a fixed pseudo-random sequence of jagged outlines, some with jagged holes
        let mut seed = 99u64;
        let mut rand = || {
            seed = seed
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            (seed >> 11) as f64 / (1u64 << 53) as f64
        };
        let jagged = |cx: f64, cy: f64, r: f64, n: usize, rand: &mut dyn FnMut() -> f64| {
            (0..n)
                .map(|k| {
                    let t = 2.0 * PI * k as f64 / n as f64;
                    let rr = r * (0.45 + 0.55 * rand());
                    [cx + rr * t.cos(), cy + rr * t.sin()]
                })
                .collect::<Vec<P2>>()
        };
        for case in 0..12 {
            let mut src = vec![jagged(0.0, 0.0, 20.0, 9 + case * 3, &mut rand)];
            if case % 3 == 0 {
                src.push(jagged(0.0, 0.0, 6.0, 7, &mut rand));
            }
            for d in [-2.5, -0.8, 0.6, 3.0] {
                let out = offset(&src, d, 1e-4);
                on_offset(&src, &out, d, 3e-4);
                // the loops cross neither themselves nor one another
                let all: Vec<(P2, P2)> = out
                    .iter()
                    .flat_map(|l| (0..l.len()).map(move |i| (l[i], l[(i + 1) % l.len()])))
                    .collect();
                for a in 0..all.len() {
                    for b in a + 1..all.len() {
                        let ((p, q), (r, t)) = (all[a], all[b]);
                        let share = [p, q].iter().any(|x| [r, t].iter().any(|y| x == y));
                        if !share {
                            assert!(crossing(p, q, r, t).is_none(), "case {case} d {d}");
                        }
                    }
                }
                // the area against a count on a grid of the definition
                let ori = oriented(&src);
                let edges = Edges::new(&ori, d.abs());
                let step = 0.25;
                let mut count = 0usize;
                let mut y = -26.0;
                while y < 26.0 {
                    let mut x = -26.0;
                    while x < 26.0 {
                        let p = [x + 0.5 * step, y + 0.5 * step];
                        let near = edges.distance(p) < d.abs();
                        let inn = inside(&ori, p);
                        if (d > 0.0 && (inn || near)) || (d < 0.0 && inn && !near) {
                            count += 1;
                        }
                        x += step;
                    }
                    y += step;
                }
                let grid = count as f64 * step * step;
                let got = total(&out);
                // the grid's error: about its step times the boundary's length
                let perimeter: f64 = out
                    .iter()
                    .map(|l| {
                        (0..l.len())
                            .map(|i| {
                                let (a, b) = (l[i], l[(i + 1) % l.len()]);
                                (b[0] - a[0]).hypot(b[1] - a[1])
                            })
                            .sum::<f64>()
                    })
                    .sum();
                assert!(
                    (got - grid).abs() <= 0.5 * step * perimeter.max(1.0),
                    "case {case} d {d}: {got} vs {grid}"
                );
            }
        }
    }
}
