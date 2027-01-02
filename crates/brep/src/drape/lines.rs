//! The sharp edges of a scanned part. A scan rounds them by a triangle or two: the faces on
//! both sides are told by their ways first (each triangle's evened out with those round it
//! that face alike), and the border between two that meet at an angle goes to where they meet.

use super::web::unit;
use crate::recognize::scan::solid::tidied;
use crate::recognize::Mesh;
use nurbix_mesh::TriMesh;
use nurbix_nurbs::{work::checkpoint, Vec3};
use rayon::prelude::*;
use std::collections::{BTreeMap, BTreeSet, BinaryHeap, HashMap, HashSet, VecDeque};

/// The sharp edges of a mesh, whose corners on them have gone to where they truly are.
#[derive(Default)]
pub(super) struct Lines {
    pub edges: HashSet<[u32; 2]>,
    /// Where a line turns a corner.
    pub corners: HashSet<u32>,
    /// Corners of the mesh that lie on the rounding beside a line and not on the surface.
    pub off: Vec<bool>,
}

/// The triangles in faces: those beside each other that turn by less than `bend` are of one.
/// At a few places that is so across a sharp edge too, its turn spread over some triangles, and
/// one such would do to make both sides one: so small faces that turn by next to nothing are
/// made first, and these joined where most of their border turns by less, the small to the
/// large.
fn alike(m: &Mesh, n: &[Vec3], bend: f64) -> Vec<u32> {
    let of = flat(m, n, (0.3 * bend).min(0.14));
    let count = of.iter().max().map_or(0, |g| *g as usize + 1);
    let mut size = vec![0u32; count];
    // along each border, how much turns by less and how much there is
    let mut beside: Vec<BTreeMap<u32, [f64; 2]>> = vec![BTreeMap::new(); count];
    let most = bend.cos();
    for t in 0..m.t.len() {
        let g = of[t];
        size[g as usize] += 1;
        for (s, _) in m.beside(t as u32) {
            let h = of[s as usize];
            if h == g {
                continue;
            }
            let c = m.t[t];
            let mut both = c.iter().filter(|p| m.t[s as usize].contains(p));
            let (Some(a), Some(b)) = (both.next(), both.next()) else {
                continue;
            };
            let long = (m.v[*a as usize] - m.v[*b as usize]).length();
            let e = beside[g as usize].entry(h).or_default();
            e[1] += long;
            if n[t].dot(n[s as usize]) > most {
                e[0] += long;
            }
        }
    }
    let mut line: BTreeSet<(u32, u32)> = size.iter().copied().zip(0..).collect();
    let mut to: Vec<u32> = (0..count as u32).collect();
    while let Some((was, g)) = line.pop_first() {
        let best = (beside[g as usize].iter())
            .filter(|(_, e)| e[0] > 0.5 * e[1])
            .max_by(|a, b| a.1[0].total_cmp(&b.1[0]).then(b.0.cmp(a.0)))
            .map(|(h, _)| *h);
        let Some(h) = best else {
            continue;
        };
        // (it may have been left alone before)
        line.remove(&(size[h as usize], h));
        to[g as usize] = h;
        for (k, e) in std::mem::take(&mut beside[g as usize]) {
            beside[k as usize].remove(&g);
            if k != h {
                for (x, y) in [(h, k), (k, h)] {
                    let f = beside[x as usize].entry(y).or_default();
                    *f = [f[0] + e[0], f[1] + e[1]];
                }
            }
        }
        size[h as usize] += was;
        line.insert((size[h as usize], h));
    }
    let end = |mut g: u32| {
        while to[g as usize] != g {
            g = to[g as usize];
        }
        g
    };
    of.iter().map(|g| end(*g)).collect()
}

/// The triangles in faces within which each turns from the one beside it by less than `bend`.
fn flat(m: &Mesh, n: &[Vec3], bend: f64) -> Vec<u32> {
    let least = bend.cos();
    let mut of = vec![u32::MAX; m.t.len()];
    let mut next = 0;
    for seed in 0..m.t.len() {
        if of[seed] != u32::MAX {
            continue;
        }
        of[seed] = next;
        let mut line = vec![seed as u32];
        while let Some(t) = line.pop() {
            for (s, _) in m.beside(t) {
                if of[s as usize] == u32::MAX && n[t as usize].dot(n[s as usize]) > least {
                    of[s as usize] = next;
                    line.push(s);
                }
            }
        }
        next += 1;
    }
    of
}

/// The ways the triangles face, evened out over those round them that face alike.
fn evened(m: &Mesh, side: f64, rounds: usize) -> Vec<Vec3> {
    let mut n: Vec<Vec3> = m.facets.iter().map(|f| f.n).collect();
    for k in 0..rounds {
        checkpoint();
        // (wide at first, for the noise; then narrower, for the edges to come out)
        let wide = if k < rounds / 3 { 0.5 } else { 0.3 };
        n = (0..m.t.len() as u32)
            .into_par_iter()
            .map(|t| {
                let (own, at) = (n[t as usize], m.facets[t as usize].mid);
                let mut sum = Vec3::ZERO;
                for c in m.t[t as usize] {
                    for s in m.star(c) {
                        let f = &m.facets[*s as usize];
                        let d = (f.mid - at).length() / (1.5 * side);
                        let turn = (n[*s as usize] - own).length() / wide;
                        let by = f.area * (-0.5 * (d * d + turn * turn)).exp();
                        sum += n[*s as usize] * by;
                    }
                }
                unit(sum)
            })
            .collect();
    }
    n
}

/// Faces narrower than `least` given to those beside them, each triangle to the one that it
/// faces most alike.
fn without_narrow(m: &Mesh, n: &[Vec3], of: &mut [u32], least: f64) {
    for _ in 0..6 {
        checkpoint();
        let mut size: HashMap<u32, (f64, f64)> = HashMap::new();
        for (t, g) in of.iter().enumerate() {
            let e = size.entry(*g).or_default();
            e.0 += m.facets[t].area;
            let c = m.t[t].map(|i| m.v[i as usize]);
            let round = (0..3)
                .map(|k| (c[(k + 1) % 3] - c[k]).length())
                .sum::<f64>()
                / 3.0;
            e.1 += round
                * m.beside(t as u32)
                    .filter(|s| of[s.0 as usize] != *g)
                    .count() as f64;
        }
        // (a strip's width is twice its area by its border)
        let narrow = |g: u32| {
            let (area, border) = size[&g];
            border > 0.0 && (2.0 * area < least * border || area < least * least)
        };
        let mut left: BTreeSet<u32> = (0..of.len() as u32)
            .filter(|t| narrow(of[*t as usize]))
            .collect();
        if left.is_empty() || left.len() == of.len() {
            return;
        }
        while !left.is_empty() {
            let mut now: Vec<(u32, u32)> = Vec::new();
            for t in &left {
                let best = (m.beside(*t).filter(|s| !left.contains(&s.0)))
                    .map(|s| (n[*t as usize].dot(n[s.0 as usize]), of[s.0 as usize]))
                    .max_by(|a, b| a.0.total_cmp(&b.0).then(b.1.cmp(&a.1)));
                if let Some((_, g)) = best {
                    now.push((*t, g));
                }
            }
            if now.is_empty() {
                return;
            }
            for (t, g) in now {
                of[t as usize] = g;
                left.remove(&t);
            }
        }
    }
}

/// The sharp edges of the mesh, those that turn by `bend` or more, its triangles being about
/// `side` wide; faces narrower than `least` have none of their own.
pub(super) fn sharp_lines(mesh: &mut TriMesh, side: f64, least: f64, bend: f64) -> Lines {
    let moved = {
        let m = Mesh::new(&mesh.vertices, &mesh.triangles);
        if m.t.len() != mesh.triangles.len() {
            return Lines::default();
        }
        let n = evened(&m, side, 14);
        let mut of = alike(&m, &n, 0.7 * bend);
        without_narrow(&m, &n, &mut of, least);
        let of = tidied(&m, &of);
        checkpoint();
        found(&m, &n, &of, [side, least, bend])
    };
    let (lines, at) = moved;
    for (p, to) in at {
        mesh.vertices[p as usize] = to;
    }
    lines
}

/// A face beside a place: which, the way it faces there and a point of it.
type Plane = (u32, Vec3, Vec3);

fn found(
    m: &Mesh,
    n: &[Vec3],
    of: &[u32],
    [side, least, bend]: [f64; 3],
) -> (Lines, Vec<(u32, Vec3)>) {
    // the corners of the mesh where faces meet, and which
    let mut at: BTreeMap<u32, Vec<u32>> = BTreeMap::new();
    for p in 0..m.v.len() as u32 {
        let mut here: Vec<u32> = m.star(p).iter().map(|t| of[*t as usize]).collect();
        here.sort_unstable();
        here.dedup();
        if here.len() > 1 {
            at.insert(p, here);
        }
    }
    // how far each triangle is from a border, in steps
    let mut deep = vec![u32::MAX; m.t.len()];
    let mut line: VecDeque<u32> = VecDeque::new();
    for p in at.keys() {
        for t in m.star(*p) {
            if deep[*t as usize] == u32::MAX {
                deep[*t as usize] = 0;
                line.push_back(*t);
            }
        }
    }
    while let Some(t) = line.pop_front() {
        for (s, _) in m.beside(t) {
            if deep[s as usize] == u32::MAX {
                deep[s as usize] = deep[t as usize] + 1;
                line.push_back(s);
            }
        }
    }
    // the plane each face lies in beside each such corner, past the rounding
    let planes: Vec<(u32, Vec<Plane>)> = (at.par_iter())
        .map(|(p, tags)| {
            let here = m.v[*p as usize];
            let mut seen: HashSet<u32> = m.star(*p).iter().copied().collect();
            let mut line: Vec<u32> = m.star(*p).to_vec();
            let mut k = 0;
            while k < line.len() && line.len() < 400 {
                for (s, _) in m.beside(line[k]) {
                    if (m.facets[s as usize].mid - here).length() < 5.0 * side && seen.insert(s) {
                        line.push(s);
                    }
                }
                k += 1;
            }
            let each = tags.iter().filter_map(|g| {
                let own = || line.iter().filter(|t| of[**t as usize] == *g);
                let most = own().map(|t| deep[*t as usize]).max()?;
                let from = most.min(3);
                let (mut way, mut mid, mut all) = (Vec3::ZERO, Vec3::ZERO, 0.0);
                for t in own().filter(|t| deep[**t as usize] >= from) {
                    let f = &m.facets[*t as usize];
                    let by = f.area / (1.0 + ((f.mid - here).length() / (2.0 * side)).powi(2));
                    way += n[*t as usize] * by;
                    mid += f.mid * by;
                    all += by;
                }
                (all > 0.0).then(|| (*g, unit(way), mid * (1.0 / all)))
            });
            (*p, each.collect())
        })
        .collect();
    let planes: HashMap<u32, Vec<Plane>> = planes.into_iter().collect();
    // the pairs of faces that meet at an angle: how much they turn, and how round it is there,
    // by how far the mesh stays from where their planes meet
    let mut turns: BTreeMap<(u32, u32), [Vec<f64>; 2]> = BTreeMap::new();
    for (p, list) in &planes {
        let here = m.v[*p as usize];
        for (i, (g, a, at_a)) in list.iter().enumerate() {
            for (h, b, at_b) in &list[i + 1..] {
                let c = a.dot(*b).clamp(-1.0, 1.0);
                let turn = a.cross(*b).length().atan2(c);
                let (x, y) = ((here - *at_a).dot(*a), (here - *at_b).dot(*b));
                let far = ((x * x + y * y - 2.0 * x * y * c) / (1.0 - c * c).max(1e-9)).sqrt();
                let round = far / (1.0 / (0.5 * turn).cos().max(0.02) - 1.0).max(0.05);
                let e = turns.entry((*g, *h)).or_default();
                e[0].push(turn);
                e[1].push(round);
            }
        }
    }
    let middle = |mut all: Vec<f64>| {
        let k = all.len() / 2;
        *all.select_nth_unstable_by(k, f64::total_cmp).1
    };
    let mut sharp: HashSet<(u32, u32)> = HashSet::new();
    for (pair, [turn, round]) in turns {
        let (turn, round) = (middle(turn), middle(round) / side);
        // (a scan runs round a sharp edge in a triangle's width or so; what is much rounder is
        // round, and so is the lip of a cup, whose sides all but face away from each other)
        if turn > 0.8 * bend && turn < 2.27 && round < (least / side).max(2.5) {
            sharp.insert(pair);
        }
    }
    let mut lines = Lines {
        off: vec![false; m.v.len()],
        ..Default::default()
    };
    let mut joined: BTreeMap<u32, Vec<u32>> = BTreeMap::new();
    for (t, c) in m.t.iter().enumerate() {
        for (s, _) in m.beside(t as u32) {
            let (g, h) = (of[t], of[s as usize]);
            if g >= h || !sharp.contains(&(g, h)) {
                continue;
            }
            let d = m.t[s as usize];
            let both: Vec<u32> = c.iter().copied().filter(|p| d.contains(p)).collect();
            if let [a, b] = both[..] {
                if lines.edges.insert([a.min(b), a.max(b)]) {
                    joined.entry(a).or_default().push(b);
                    joined.entry(b).or_default().push(a);
                }
            }
        }
    }
    // each corner on a line to where its faces meet, as near to where it was as they let it
    let mut to: Vec<(u32, Vec3)> = Vec::new();
    for p in joined.keys() {
        let was = m.v[*p as usize];
        let list = &planes[p];
        let (mut a, mut b) = ([[0.0; 3]; 3], [0.0; 3]);
        let mut add = |n: Vec3, off: f64, by: f64| {
            let n = [n.x, n.y, n.z];
            for i in 0..3 {
                for j in 0..3 {
                    a[i][j] += by * n[i] * n[j];
                }
                b[i] += by * n[i] * off;
            }
        };
        for (_, way, mid) in list {
            add(*way, way.dot(*mid - was), 1.0);
        }
        for e in [
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
            Vec3::new(0.0, 0.0, 1.0),
        ] {
            add(e, 0.0, 0.01);
        }
        let by = solved(a, b);
        // (where they do not meet near by, it stays)
        let far = by.length();
        to.push((
            *p,
            if far < 2.5 * side {
                was + by
            } else {
                was + by * (0.5 * side / far)
            },
        ));
    }
    // (the teeth left in the lines drawn flat)
    let mut now: BTreeMap<u32, Vec3> = to.into_iter().collect();
    for _ in 0..3 {
        let next = now.iter().map(|(p, at)| {
            let l = &joined[p];
            let [a, b] = l[..] else {
                return (*p, *at);
            };
            let (x, y) = (now[&a], now[&b]);
            if unit(x - *at).dot(unit(y - *at)) > -0.5 {
                return (*p, *at);
            }
            (*p, *at * 0.5 + (x + y) * 0.25)
        });
        now = next.collect();
    }
    lines.corners = corners(&now, &joined, side);
    // what lies on the rounding
    let mut far: HashMap<u32, f64> = joined.keys().map(|p| (*p, 0.0)).collect();
    let mut heap: BinaryHeap<(std::cmp::Reverse<u64>, u32)> =
        joined.keys().map(|p| (std::cmp::Reverse(0), *p)).collect();
    let reach = 1.8 * side;
    while let Some((std::cmp::Reverse(d), p)) = heap.pop() {
        let d = d as f64 * 1e-6 * side;
        if d > far[&p] + 1e-5 * side {
            continue;
        }
        lines.off[p as usize] = true;
        for t in m.star(p) {
            for q in m.t[*t as usize] {
                let e = d + (m.v[q as usize] - m.v[p as usize]).length();
                if e < reach && far.get(&q).is_none_or(|f| e < *f) {
                    far.insert(q, e);
                    heap.push((std::cmp::Reverse((e / side * 1e6) as u64), q));
                }
            }
        }
    }
    (lines, now.into_iter().collect())
}

/// Where a line that goes on turns a corner.
fn corners(at: &BTreeMap<u32, Vec3>, joined: &BTreeMap<u32, Vec<u32>>, side: f64) -> HashSet<u32> {
    // (the way the line goes, as seen from some way off)
    let ahead = |from: u32, mut to: u32| {
        let mut was = from;
        let here = at[&from];
        while (at[&to] - here).length() < 3.0 * side && joined[&to].len() == 2 {
            let next = joined[&to].iter().copied().find(|q| *q != was);
            let Some(next) = next.filter(|n| *n != from) else {
                break;
            };
            was = to;
            to = next;
        }
        unit(at[&to] - here)
    };
    let mut turns: Vec<(f64, u32)> = (joined.iter())
        .filter(|(_, l)| l.len() == 2)
        .map(|(p, l)| (ahead(*p, l[0]).dot(ahead(*p, l[1])), *p))
        .filter(|t| t.0 > -0.64)
        .collect();
    // (of several side by side, where it turns most)
    turns.sort_by(|a, b| b.0.total_cmp(&a.0).then(a.1.cmp(&b.1)));
    let mut out: Vec<u32> = Vec::new();
    for (_, p) in turns {
        if out.iter().all(|q| (at[q] - at[&p]).length() > 3.0 * side) {
            out.push(p);
        }
    }
    out.into_iter().collect()
}

fn solved(a: [[f64; 3]; 3], b: [f64; 3]) -> Vec3 {
    let r = a.map(|r| Vec3::new(r[0], r[1], r[2]));
    let b = Vec3::new(b[0], b[1], b[2]);
    let det = r[0].dot(r[1].cross(r[2]));
    if det.abs() < 1e-12 {
        return Vec3::ZERO;
    }
    (r[1].cross(r[2]) * b.x + r[2].cross(r[0]) * b.y + r[0].cross(r[1]) * b.z) * (1.0 / det)
}
