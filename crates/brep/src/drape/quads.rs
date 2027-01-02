//! A net of quads from the triangles and the grid that lies over them: points that share a
//! point of the grid are drawn together one edge at a time, so that the sheet stays one, and
//! what is left are the grid's cells with a diagonal in each, which goes out.

use super::field::{alike, together, Field, Spot};
use super::web::{seated, unit, Web, NONE};
use crate::subd::{pair, Cage};
use nurbix_mesh::tree::Tree;
use nurbix_nurbs::{work::checkpoint, Vec3};
use std::collections::{BTreeSet, HashMap};

/// The net of quads about `by` wide over the surface of `tree`, of which `w` is a fine net.
pub(super) fn woven(mut w: Web, by: f64, tree: &Tree) -> Cage {
    let f = Field::of(&w, by);
    let at = w.at.clone();
    let spot = |p: u32| Spot {
        at: at[p as usize],
        n: f.n[p as usize],
        o: f.o[p as usize],
        p: f.p[p as usize],
    };
    // the edges whose ends share a point of the grid, those that agree best first
    let mut same: Vec<(f64, [u32; 2])> = Vec::new();
    for [a, b] in w.edges() {
        let (x, y) = (spot(a), spot(b));
        let (gx, gy) = together(&x, &y, by);
        // (each one's own grid point, counted from the pair that lies together, along the arms
        // that go with one another)
        let (ox, oy) = alike(x.o, x.n, y.o, y.n);
        let step = |d: Vec3, o: Vec3, n: Vec3| {
            let t = n.cross(o);
            [d.dot(o), d.dot(t)].map(|d| (d / by).round() as i64)
        };
        let (i, j) = (step(x.p - gx, ox, x.n), step(y.p - gy, oy, y.n));
        if i == j {
            same.push(((x.p - y.p).length(), [a, b]));
        }
    }
    same.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
    w.at = f.p.clone();
    let mut into: Vec<u32> = (0..w.at.len() as u32).collect();
    let mut many = vec![1.0; w.at.len()];
    let find = |into: &mut Vec<u32>, mut p: u32| {
        while into[p as usize] != p {
            into[p as usize] = into[into[p as usize] as usize];
            p = into[p as usize];
        }
        p
    };
    for _ in 0..12 {
        checkpoint();
        let mut done = 0;
        same.retain(|(_, [a, b])| {
            let (a, b) = (find(&mut into, *a), find(&mut into, *b));
            if a == b {
                return false;
            }
            let (a, b) = match w.hold(a) >= w.hold(b) {
                true => (a, b),
                false => (b, a),
            };
            if w.may_join(a, b) {
                let (ma, mb) = (many[a as usize], many[b as usize]);
                let to = match w.hold(a) == w.hold(b) {
                    true => (w.at[a as usize] * ma + w.at[b as usize] * mb) * (1.0 / (ma + mb)),
                    false => w.at[a as usize],
                };
                w.join(a, b, to);
                many[a as usize] = ma + mb;
                into[b as usize] = a;
                done += 1;
                return false;
            }
            true
        });
        if done == 0 {
            break;
        }
    }
    // on the surface, and the way each point faces
    let mut n = f.n;
    for (p, way) in n.iter().enumerate() {
        if !w.of[p].is_empty() && w.hold(p as u32) < 2 {
            if let Some(q) = seated(tree, w.at[p], *way, by) {
                w.at[p] = q;
            }
        }
    }
    settled(&mut w, &mut n, by, tree);
    w.packed();
    paired(&w)
}

/// What the grid leaves crooked put right: long edges turned or parted, short ones drawn
/// together.
fn settled(w: &mut Web, n: &mut Vec<Vec3>, by: f64, tree: &Tree) {
    for _ in 0..12 {
        checkpoint();
        let mut changed = 0;
        let mut list: Vec<(f64, [u32; 2])> =
            w.edges().into_iter().map(|e| (w.long(e), e)).collect();
        // the longest first
        list.sort_by(|a, b| b.0.total_cmp(&a.0).then(a.1.cmp(&b.1)));
        for (_, [a, b]) in &list {
            let (a, b) = (*a, *b);
            let on = w.on(a, b);
            let long = w.long([a, b]);
            if long < 1.5 * by || on.is_empty() {
                continue;
            }
            if let [(_, c), (_, d)] = on[..] {
                if w.long([c, d]) < 0.95 * long && w.turns_well(a, b, c, d) && w.turn(a, b) {
                    changed += 1;
                    continue;
                }
            }
            if long > 1.8 * by {
                let mid = (w.at[a as usize] + w.at[b as usize]) * 0.5;
                let way = unit(n[a as usize] + n[b as usize]);
                let to = seated(tree, mid, way, by).unwrap_or(mid);
                w.part(a, b, to);
                n.push(way);
                changed += 1;
            }
        }
        for (_, [a, b]) in list.iter().rev() {
            let (a, b) = (*a, *b);
            if w.of[a as usize].is_empty()
                || w.of[b as usize].is_empty()
                || w.on(a, b).is_empty()
                || w.long([a, b]) > 0.5 * by
            {
                continue;
            }
            let (a, b) = match w.hold(a) >= w.hold(b) {
                true => (a, b),
                false => (b, a),
            };
            let to = match w.hold(a) == w.hold(b) {
                true => (w.at[a as usize] + w.at[b as usize]) * 0.5,
                false => w.at[a as usize],
            };
            if w.may_join(a, b) && w.keeps_facing(a, b, to, 0.1) {
                w.join(a, b, to);
                changed += 1;
            }
        }
        if changed == 0 {
            break;
        }
    }
}

/// How far a four-sided face's corners are from square ones at most, as their cosine; above
/// one where it is folded.
fn crooked(q: [Vec3; 4]) -> f64 {
    let n = (q[2] - q[0]).cross(q[3] - q[1]);
    (0..4)
        .map(|k| {
            let (a, b) = (q[(k + 1) % 4] - q[k], q[(k + 3) % 4] - q[k]);
            let turn = a.cross(b).dot(n);
            let c = a.dot(b).abs() / (a.length() * b.length()).max(1e-300);
            if turn > 0.0 {
                c
            } else {
                2.0 - c
            }
        })
        .fold(0.0, f64::max)
}

/// The triangles joined two by two, and what comes of it tidied.
fn paired(w: &Web) -> Cage {
    let mut list: Vec<(f64, [u32; 2], [u32; 2])> = Vec::new();
    for [a, b] in w.edges() {
        if w.is_line(a, b) {
            continue;
        }
        let [(t, c), (s, d)] = w.on(a, b)[..] else {
            continue;
        };
        let q = [a, c, b, d].map(|p| w.at[p as usize]);
        let way = [w.area(t), w.area(s)].map(unit);
        if way[0].dot(way[1]) < 0.2 {
            continue;
        }
        let bad = crooked(q);
        if bad < 0.93 {
            list.push((bad, [t, s], [a, b]));
        }
    }
    list.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
    let mut mate = vec![NONE; w.tri.len()];
    for (_, [t, s], _) in &list {
        if mate[*t as usize] == NONE && mate[*s as usize] == NONE {
            mate[*t as usize] = *s;
            mate[*s as usize] = *t;
        }
    }
    let mut faces: Vec<Vec<u32>> = Vec::new();
    for (t, s) in mate.iter().copied().enumerate() {
        let c = w.tri[t];
        if s == NONE {
            faces.push(c.to_vec());
        } else if (t as u32) < s {
            let other = w.tri[s as usize];
            // (the corner of this one the other has not comes first)
            let k = (0..3).find(|k| !other.contains(&c[*k])).unwrap_or(0);
            let far = other.iter().find(|q| !c.contains(q)).copied();
            let (a, b, e) = (c[k], c[(k + 1) % 3], c[(k + 2) % 3]);
            faces.push(vec![a, b, far.unwrap_or(NONE), e]);
        }
    }
    let mut sharp = BTreeSet::new();
    let mut corners = BTreeSet::new();
    for (p, l) in &w.lines {
        for q in l {
            // (a border is sharp of itself)
            if w.on(*p, *q).len() > 1 {
                sharp.insert(pair(*p, *q));
            }
        }
        if w.hold(*p) == 2 {
            corners.insert(*p);
        }
    }
    let mut cage = Cage {
        points: w.at.clone(),
        faces,
        sharp,
        corners,
    };
    tidied(&mut cage);
    closed_up(&mut cage);
    tidied(&mut cage);
    cage
}

/// Rows of quads that begin and end in a triangle closed up, the short ones first: with the
/// row both triangles go, and the points beside them where five edges meet.
fn closed_up(cage: &mut Cage) {
    let mut never: BTreeSet<[u32; 2]> = BTreeSet::new();
    for _ in 0..400 {
        checkpoint();
        let sides: HashMap<[u32; 2], (usize, usize)> = (cage.faces.iter().enumerate())
            .flat_map(|(f, c)| {
                let n = c.len();
                (0..n).map(move |k| ([c[k], c[(k + 1) % n]], (f, k)))
            })
            .collect();
        let most = (0.3 * (cage.faces.len() as f64).sqrt()).max(4.0) as usize;
        let mut rows: Vec<(usize, Vec<[u32; 2]>)> = Vec::new();
        for (f, c) in cage.faces.iter().enumerate() {
            if c.len() != 3 {
                continue;
            }
            for k in 0..3 {
                // from rung to rung, each as the face behind it walks it
                let mut rungs = vec![[c[k], c[(k + 1) % 3]]];
                let mut seen = BTreeSet::from([f]);
                let end = loop {
                    let [a, b] = rungs[rungs.len() - 1];
                    let Some(&(g, i)) = sides.get(&[b, a]) else {
                        break false;
                    };
                    if !seen.insert(g) || rungs.len() > most {
                        break false;
                    }
                    let d = &cage.faces[g];
                    match d.len() {
                        3 => break true,
                        4 => rungs.push([d[(i + 2) % 4], d[(i + 3) % 4]]),
                        _ => break false,
                    }
                };
                if end {
                    rows.push((rungs.len(), rungs));
                }
            }
        }
        rows.sort();
        // (only where the net becomes more even by it: the points of a rung become one with four
        // faces fewer than both had, the far corner of each triangle has one fewer)
        let mut at: Vec<Vec<u32>> = vec![Vec::new(); cage.points.len()];
        for (f, c) in cage.faces.iter().enumerate() {
            c.iter().for_each(|p| at[*p as usize].push(f as u32));
        }
        let of: Vec<i64> = at.iter().map(|l| l.len() as i64).collect();
        let helps = |rungs: &[[u32; 2]]| {
            let mut by = -2;
            for [a, b] in rungs {
                let (a, b) = (of[*a as usize], of[*b as usize]);
                by += (a + b - 8).abs() - (a - 4).abs() - (b - 4).abs();
            }
            let ends = [rungs[0], rungs[rungs.len() - 1]];
            for (k, [a, b]) in ends.into_iter().enumerate() {
                let side = if k == 0 { [a, b] } else { [b, a] };
                if let Some((f, i)) = sides.get(&side) {
                    let c = &cage.faces[*f];
                    let n = of[c[(i + 2) % c.len()] as usize];
                    by += (n - 5).abs() - (n - 4).abs();
                }
            }
            by <= -3
        };
        let rows: Vec<Vec<[u32; 2]>> = (rows.into_iter().map(|r| r.1))
            .filter(|r| !never.contains(&r[0]) && helps(r))
            .collect();
        // as many at once as have nothing to do with each other
        let mut busy: BTreeSet<u32> = BTreeSet::new();
        let mut apart = Vec::new();
        for r in &rows {
            let on: BTreeSet<u32> = r.iter().flatten().copied().collect();
            if on.is_disjoint(&busy) {
                let near = on.iter().flat_map(|p| &at[*p as usize]);
                busy.extend(near.flat_map(|f| cage.faces[*f as usize].iter().copied()));
                apart.push(r.clone());
            }
        }
        if apart.is_empty() {
            break;
        }
        let was = cage.clone();
        let sound = |cage: &Cage| cage.sides().is_ok();
        if closed_rows(cage, &apart) && sound(cage) {
            continue;
        }
        *cage = was;
        for r in apart {
            let was = cage.clone();
            if !(closed_rows(cage, std::slice::from_ref(&r)) && sound(cage)) {
                *cage = was;
                never.insert(r[0]);
            }
        }
    }
}

/// The ends of every rung of the rows drawn together, where that can be. Whether it could
/// anywhere.
fn closed_rows(cage: &mut Cage, rows: &[Vec<[u32; 2]>]) -> bool {
    let mut of: HashMap<u32, usize> = HashMap::new();
    cage.faces
        .iter()
        .flatten()
        .for_each(|p| *of.entry(*p).or_default() += 1);
    let line: BTreeSet<u32> = cage.sharp.iter().flatten().copied().collect();
    let sides: std::collections::HashSet<[u32; 2]> = (cage.faces.iter())
        .flat_map(|c| (0..c.len()).map(move |k| [c[k], c[(k + 1) % c.len()]]))
        .collect();
    let border: BTreeSet<u32> = (sides.iter())
        .filter(|e| !sides.contains(&[e[1], e[0]]))
        .flatten()
        .copied()
        .collect();
    let hold = |p: &u32| {
        if cage.corners.contains(p) {
            2
        } else {
            u8::from(line.contains(p) || border.contains(p))
        }
    };
    let other = |p: &u32| of.get(p).copied().unwrap_or(0);
    let mut into: HashMap<u32, u32> = HashMap::new();
    for rungs in rows {
        let mut seen: BTreeSet<u32> = BTreeSet::new();
        let fits = rungs.iter().all(|[a, b]| {
            let (ha, hb) = (hold(a), hold(b));
            let along = cage.sharp.contains(&pair(*a, *b))
                || (!sides.contains(&[*a, *b]) || !sides.contains(&[*b, *a]));
            seen.insert(*a)
                && seen.insert(*b)
                && !(ha > 0 && hb > 0 && !along)
                && !(ha == 2 && hb == 2)
                // (no point is to have more than five faces round it)
                && other(a) + other(b) < 10
        });
        if !fits {
            continue;
        }
        for [a, b] in rungs {
            let (a, b) = match hold(a) >= hold(b) {
                true => (*a, *b),
                false => (*b, *a),
            };
            if hold(&a) == hold(&b) {
                cage.points[a as usize] = (cage.points[a as usize] + cage.points[b as usize]) * 0.5;
            }
            into.insert(b, a);
        }
    }
    if into.is_empty() {
        return false;
    }
    for c in &mut cage.faces {
        for p in c.iter_mut() {
            if let Some(q) = into.get(p) {
                *p = *q;
            }
        }
        c.dedup();
        if c.len() > 1 && c[0] == c[c.len() - 1] {
            c.pop();
        }
    }
    cage.faces.retain(|c| c.len() > 2);
    let to = |p: u32| into.get(&p).copied().unwrap_or(p);
    cage.sharp = (cage.sharp.iter())
        .map(|[a, b]| pair(to(*a), to(*b)))
        .filter(|[a, b]| a != b)
        .collect();
    cage.corners = cage.corners.iter().map(|p| to(*p)).collect();
    true
}

/// Points between two faces only taken out of them, and quads with three faces at both of two
/// corners across drawn together: neither has a place in an even net.
fn tidied(cage: &mut Cage) {
    for _ in 0..8 {
        let mut of: HashMap<u32, Vec<usize>> = HashMap::new();
        for (f, c) in cage.faces.iter().enumerate() {
            c.iter().for_each(|p| of.entry(*p).or_default().push(f));
        }
        let held: BTreeSet<u32> = (cage.sharp.iter().flatten().copied())
            .chain(cage.corners.iter().copied())
            .collect();
        let sides: std::collections::HashSet<[u32; 2]> = (cage.faces.iter())
            .flat_map(|c| (0..c.len()).map(move |k| [c[k], c[(k + 1) % c.len()]]))
            .collect();
        let border: BTreeSet<u32> = (sides.iter())
            .filter(|e| !sides.contains(&[e[1], e[0]]))
            .flatten()
            .copied()
            .collect();
        let free = |p: u32| !held.contains(&p) && !border.contains(&p);
        let mut busy: BTreeSet<usize> = BTreeSet::new();
        let mut gone = vec![false; cage.faces.len()];
        let mut changed = false;
        let mut points: Vec<u32> = of.keys().copied().collect();
        points.sort_unstable();
        for p in points {
            let here = &of[&p];
            if here.len() != 2 || !free(p) || here.iter().any(|f| busy.contains(f)) {
                continue;
            }
            let [f, g] = [here[0], here[1]];
            let cut = |c: &[u32]| {
                let k = c.iter().position(|q| *q == p).unwrap_or(0);
                (1..c.len())
                    .map(|i| c[(k + i) % c.len()])
                    .collect::<Vec<u32>>()
            };
            let (x, y) = (cut(&cage.faces[f]), cut(&cage.faces[g]));
            // (x runs from the one neighbour to the other, y back)
            let mut all = x.clone();
            all.extend(&y[1..y.len() - 1]);
            let several: BTreeSet<u32> = all.iter().copied().collect();
            if several.len() != all.len() || all.len() < 3 {
                continue;
            }
            busy.extend([f, g]);
            cage.faces[f] = all;
            gone[g] = true;
            changed = true;
        }
        let mut joined: HashMap<u32, u32> = HashMap::new();
        for (f, gone) in gone.iter_mut().enumerate() {
            let c = cage.faces[f].clone();
            if c.len() != 4 || *gone || busy.contains(&f) {
                continue;
            }
            for k in 0..2 {
                let (a, b) = (c[k], c[k + 2]);
                if !free(a) || !free(b) || of[&a].len() != 3 || of[&b].len() != 3 {
                    continue;
                }
                let round: BTreeSet<usize> = of[&a].iter().chain(&of[&b]).copied().collect();
                if round
                    .iter()
                    .any(|g| busy.contains(g) || cage.faces[*g].len() != 4)
                    || round.len() != 5
                {
                    continue;
                }
                // (the points beside both are only the quad's own)
                let beside = |p: u32| -> BTreeSet<u32> {
                    (of[&p].iter().flat_map(|g| cage.faces[*g].iter().copied()))
                        .filter(|q| *q != p)
                        .collect()
                };
                let both = beside(a).intersection(&beside(b)).count();
                if both != 2 {
                    continue;
                }
                cage.points[a as usize] = (cage.points[a as usize] + cage.points[b as usize]) * 0.5;
                joined.insert(b, a);
                busy.extend(round);
                *gone = true;
                changed = true;
                break;
            }
        }
        for c in &mut cage.faces {
            for p in c.iter_mut() {
                if let Some(q) = joined.get(p) {
                    *p = *q;
                }
            }
        }
        let mut at = 0;
        cage.faces.retain(|_| {
            at += 1;
            !gone[at - 1]
        });
        if !changed {
            break;
        }
    }
    cage.tidy();
}
