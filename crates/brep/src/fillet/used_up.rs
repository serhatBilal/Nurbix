//! Faces that a round or a bevel leaves nothing of, all over or along a stretch: the top of a wall
//! whose two rims are rounded by half its thickness, the side of a step as high as the rounds at
//! its foot and its top, the floor of a slot. There the round's border on the face lies on another
//! edge of it, and the face between the two has no width. The two edges are made one there, what
//! is left of the face is told anew, and a face nothing is left of goes.

use super::diag_of;
use crate::geom::{unwrap_near, Curve, Surface};
use crate::sew::pieces;
use crate::topo::{CoEdge, Edge, Face, Loop, Part};
use nurbix_nurbs::Vec3;
use std::collections::{HashMap, HashSet};
use std::f64::consts::TAU;
use std::sync::Arc;

/// Where on `a` the edge `b` lies along it: stretches of its parameter, in order along the curve.
/// Lines and circles in part, any other curve all of it or not at all.
fn shared(a: &Edge, b: &Edge, tol: f64) -> Vec<[f64; 2]> {
    let (ta, tb) = a.range();
    let (lo, hi) = (ta.min(tb), ta.max(tb));
    let on = |p: Vec3| (a.curve.point(a.curve.inverse(p)) - p).length() < tol;
    match (&a.curve, &b.curve) {
        (Curve::Line { .. }, Curve::Line { .. }) => {
            if !on(b.start) || !on(b.end) {
                return Vec::new();
            }
            let (s, t) = (a.curve.inverse(b.start), a.curve.inverse(b.end));
            let (from, to) = (lo.max(s.min(t)), hi.min(s.max(t)));
            let long = (a.curve.point(to) - a.curve.point(from)).length();
            match to > from && long > 10.0 * tol {
                true => vec![[from, to]],
                false => Vec::new(),
            }
        }
        (
            Curve::Circle { frame, radius },
            Curve::Circle {
                frame: g,
                radius: rho,
            },
        ) => {
            let away = (g.o - frame.o).length() + (rho - radius).abs();
            if away > tol || frame.z.cross(g.z).length() * radius > tol {
                return Vec::new();
            }
            // (its middle tells which way round it goes, and which turn is nearest)
            let (sa, sb) = b.range();
            let mid = a.curve.inverse(b.curve.point(0.5 * (sa + sb)));
            let mid = unwrap_near(mid, 0.5 * (lo + hi), TAU);
            let half = 0.5 * (sb - sa).abs();
            let mut out = Vec::new();
            for k in [-1.0, 0.0, 1.0] {
                let (from, to) = (lo.max(mid - half + k * TAU), hi.min(mid + half + k * TAU));
                if (to - from) * radius > 10.0 * tol {
                    out.push([from, to]);
                }
            }
            out
        }
        // (a rolled ball's border on a line or a circle, told by points: good to a little less)
        (Curve::Line { .. } | Curve::Circle { .. }, Curve::Nurbs(_)) => {
            let near = |p: Vec3| (a.curve.point(a.curve.inverse(p)) - p).length() < 10.0 * tol;
            let (sa, sb) = b.range();
            let at: Vec<Vec3> = (0..=8)
                .map(|i| b.curve.point(sa + (sb - sa) * i as f64 / 8.0))
                .collect();
            if !at.iter().all(|&p| near(p)) {
                return Vec::new();
            }
            let turn = a.curve.period();
            let mut run: Vec<f64> = Vec::with_capacity(at.len());
            for &p in &at {
                let t = a.curve.inverse(p);
                let from = run.last().copied().unwrap_or(0.5 * (lo + hi));
                run.push(turn.map_or(t, |per| unwrap_near(t, from, per)));
            }
            // (one way along it, all the way)
            let way = (run[8] - run[0]).signum();
            if run.windows(2).any(|w| (w[1] - w[0]) * way <= 0.0) {
                return Vec::new();
            }
            let (from, to) = (run[0].min(run[8]), run[0].max(run[8]));
            let turns: &[f64] = match turn {
                Some(_) => &[-1.0, 0.0, 1.0],
                None => &[0.0],
            };
            let per = turn.unwrap_or(0.0);
            (turns.iter())
                .map(|k| [lo.max(from + k * per), hi.min(to + k * per)])
                .filter(|&[s, t]| {
                    t > s && (a.curve.point(t) - a.curve.point(s)).length() > 100.0 * tol
                })
                .collect()
        }
        _ => {
            // (a free curve is a rolled ball's border, good to a little less)
            let near = |p: Vec3, q: Vec3| (p - q).length() < 10.0 * tol;
            let on = |p: Vec3| near(a.curve.point(a.curve.inverse(p)), p);
            let ends = near(a.start, b.start) && near(a.end, b.end)
                || near(a.start, b.end) && near(a.end, b.start);
            let (sa, sb) = b.range();
            let along = |i: usize| on(b.curve.point(sa + (sb - sa) * i as f64 / 8.0));
            match ends && !near(a.start, a.end) && (1..8).all(along) {
                true => vec![[lo, hi]],
                false => Vec::new(),
            }
        }
    }
}

/// Whether `a` and `b` lie along each other on some stretch.
pub(super) fn lies_along(a: &Edge, b: &Edge, tol: f64) -> bool {
    match plainer_first(a, b) {
        true => !shared(a, b, tol).is_empty(),
        false => !shared(b, a, tol).is_empty(),
    }
}

/// Whether `a` tells better than `b` what they share: a line or a circle beside a free curve.
fn plainer_first(a: &Edge, b: &Edge) -> bool {
    !matches!(a.curve, Curve::Nurbs(_)) || matches!(b.curve, Curve::Nurbs(_))
}

/// Whether two edges that lie along each other run the same way.
fn one_way(a: &Edge, b: &Edge) -> bool {
    let along = |e: &Edge, t: f64| {
        let (from, to) = e.range();
        e.curve.tangent(t) * (to - from).signum()
    };
    let (from, to) = a.range();
    let mid = 0.5 * (from + to);
    along(a, mid).dot(along(b, b.curve.inverse(a.curve.point(mid)))) > 0.0
}

/// The part with every edge in `split` in its pieces, wherever it is used.
fn in_pieces(part: &mut Part, split: &HashMap<*const Edge, Vec<Arc<Edge>>>) {
    for l in part.faces.iter_mut().flat_map(|f| &mut f.loops) {
        if !(l.coedges.iter()).any(|c| split.contains_key(&Arc::as_ptr(&c.edge))) {
            continue;
        }
        let mut out = Vec::with_capacity(l.coedges.len() + 2);
        for c in l.coedges.drain(..) {
            let Some(own) = split.get(&Arc::as_ptr(&c.edge)) else {
                out.push(c);
                continue;
            };
            let forward = c.forward;
            let one = |edge: &Arc<Edge>| CoEdge {
                edge: edge.clone(),
                forward,
            };
            match forward {
                true => out.extend(own.iter().map(one)),
                false => out.extend(own.iter().rev().map(one)),
            }
        }
        l.coedges = out;
    }
}

/// Where a coedge starts and ends.
fn way(c: &CoEdge) -> [Vec3; 2] {
    match c.forward {
        true => [c.edge.start, c.edge.end],
        false => [c.edge.end, c.edge.start],
    }
}

/// `made`, that `was` before some of its edges were rounded or bevelled, without the faces (and
/// the stretches of faces) nothing is left of. Whether there were any is told too. `None` where
/// what is left of a face cannot be told.
pub(super) fn without_used_up(was: &Part, mut made: Part) -> Option<(Part, bool)> {
    let tol = 1e-7 * diag_of(was).max(1.0);
    let old: HashSet<*const Edge> = was.edges().iter().map(Arc::as_ptr).collect();
    let mut new: HashSet<*const Edge> = (made.edges().iter().map(Arc::as_ptr))
        .filter(|e| !old.contains(e))
        .collect();
    let mut gone: Vec<usize> = Vec::new();
    let mut any = false;
    for f in 0..made.faces.len() {
        // (an outline all of whose borders came together in one point)
        if made.faces[f].loops.iter().any(|l| l.coedges.is_empty()) {
            any = true;
            made.faces[f].loops.retain(|l| !l.coedges.is_empty());
            if made.faces[f].loops.is_empty() {
                gone.push(f);
                continue;
            }
        }
        let own = |part: &Part| -> Vec<Arc<Edge>> {
            let mut seen = HashSet::new();
            (part.faces[f].loops.iter().flat_map(|l| &l.coedges))
                .filter(|c| seen.insert(Arc::as_ptr(&c.edge)))
                .map(|c| c.edge.clone())
                .collect()
        };
        // where its edges lie along each other
        let edges = own(&made);
        let mut cuts: HashMap<usize, Vec<(f64, Vec3)>> = HashMap::new();
        let mut met = false;
        for i in 0..edges.len() {
            for j in i + 1..edges.len() {
                let (i, j) = match plainer_first(&edges[i], &edges[j]) {
                    true => (i, j),
                    false => (j, i),
                };
                let (a, b) = (&edges[i], &edges[j]);
                if !new.contains(&Arc::as_ptr(a)) && !new.contains(&Arc::as_ptr(b)) {
                    continue;
                }
                for [from, to] in shared(a, b, tol) {
                    met = true;
                    for t in [from, to] {
                        // (a vertex of the one or the other: that one)
                        let p = a.curve.point(t);
                        let ends = [a.start, a.end, b.start, b.end];
                        let p = ends.into_iter().find(|q| (*q - p).length() < 10.0 * tol)?;
                        for (k, e) in [(i, a), (j, b)] {
                            let near = |q: Vec3| (q - p).length() < 10.0 * tol;
                            let own = cuts.entry(k).or_default();
                            if near(e.start) || near(e.end) || own.iter().any(|c| near(c.1)) {
                                continue;
                            }
                            let (s0, s1) = e.range();
                            let mut s = e.curve.inverse(p);
                            if let Some(per) = e.curve.period() {
                                s = unwrap_near(s, 0.5 * (s0 + s1), per);
                            }
                            own.push((s, p));
                        }
                    }
                }
            }
        }
        if !met {
            continue;
        }
        any = true;
        let mut split = HashMap::new();
        for (k, mut at) in cuts.into_iter().filter(|c| !c.1.is_empty()) {
            let e = &edges[k];
            let (s0, s1) = e.range();
            at.sort_by(|a, b| ((a.0 - s0) * (s1 - s0)).total_cmp(&((b.0 - s0) * (s1 - s0))));
            let own = pieces(e, &at);
            if new.contains(&Arc::as_ptr(e)) {
                new.extend(own.iter().map(Arc::as_ptr));
            }
            split.insert(Arc::as_ptr(e), own);
        }
        in_pieces(&mut made, &split);
        // (the pieces, and those they were split from, stay alive: pointers tell them)
        let edges = own(&made);
        let mut same: Vec<(Arc<Edge>, Arc<Edge>, bool)> = Vec::new();
        for i in 0..edges.len() {
            for j in i + 1..edges.len() {
                let (a, b) = match plainer_first(&edges[i], &edges[j]) {
                    true => (&edges[i], &edges[j]),
                    false => (&edges[j], &edges[i]),
                };
                let either = new.contains(&Arc::as_ptr(a)) || new.contains(&Arc::as_ptr(b));
                if !either || shared(a, b, tol).is_empty() {
                    continue;
                }
                let near = |p: Vec3, q: Vec3| (p - q).length() < 10.0 * tol;
                let alike = one_way(a, b);
                let ends = match alike {
                    true => [b.start, b.end],
                    false => [b.end, b.start],
                };
                if !(near(a.start, ends[0]) && near(a.end, ends[1])) {
                    return None;
                }
                // (three on one another leave no telling)
                let known = |e: &Arc<Edge>| {
                    let own = |s: &(Arc<Edge>, Arc<Edge>, bool)| {
                        Arc::ptr_eq(&s.0, e) || Arc::ptr_eq(&s.1, e)
                    };
                    same.iter().any(own)
                };
                if known(a) || known(b) {
                    return None;
                }
                same.push((a.clone(), b.clone(), alike));
            }
        }
        let paired =
            |e: &Arc<Edge>| (same.iter()).find(|s| Arc::ptr_eq(&s.0, e) || Arc::ptr_eq(&s.1, e));
        // the face's border runs along the one and back along the other
        let runs = |e: &Arc<Edge>| -> Vec<bool> {
            let all = made.faces[f].loops.iter().flat_map(|l| &l.coedges);
            let own = all.filter(|c| Arc::ptr_eq(&c.edge, e));
            own.map(|c| c.forward).collect()
        };
        for (a, b, alike) in &same {
            match (&runs(a)[..], &runs(b)[..]) {
                ([p], [q]) if (p == q) != *alike => {}
                _ => return None,
            }
        }
        let face = &mut made.faces[f];
        let (changed, mut loops): (Vec<Loop>, Vec<Loop>) = std::mem::take(&mut face.loops)
            .into_iter()
            .partition(|l| l.coedges.iter().any(|c| paired(&c.edge).is_some()));
        let mut left: Vec<CoEdge> = (changed.into_iter().flat_map(|l| l.coedges))
            .filter(|c| paired(&c.edge).is_none())
            .collect();
        while let Some(first) = left.pop() {
            let [from, mut at] = way(&first);
            let mut ring = vec![first];
            while (at - from).length() > 10.0 * tol {
                let mut on =
                    (0..left.len()).filter(|&i| (way(&left[i])[0] - at).length() < 10.0 * tol);
                let (Some(next), None) = (on.next(), on.next()) else {
                    return None;
                };
                let next = left.remove(next);
                at = way(&next)[1];
                ring.push(next);
            }
            loops.push(Loop { coedges: ring });
        }
        // (the one in the other's place on the other side)
        for c in made
            .faces
            .iter_mut()
            .flat_map(|f| &mut f.loops)
            .flat_map(|l| &mut l.coedges)
        {
            if let Some((a, _, alike)) = same.iter().find(|s| Arc::ptr_eq(&s.1, &c.edge)) {
                *c = CoEdge {
                    edge: a.clone(),
                    forward: c.forward == *alike,
                };
            }
        }
        let mut rest = apart(&made.faces[f].surface, loops)?.into_iter();
        match rest.next() {
            Some(loops) => made.faces[f].loops = loops,
            None => gone.push(f),
        }
        for loops in rest {
            let face = Face {
                loops,
                ..made.faces[f].clone()
            };
            let colour = made.face_colors.get(f).copied();
            made.faces.push(face);
            if let Some(colour) = colour {
                made.face_colors.resize(made.faces.len() - 1, None);
                made.face_colors.push(colour);
            }
        }
    }
    for &f in gone.iter().rev() {
        made.faces.remove(f);
        if f < made.face_colors.len() {
            made.face_colors.remove(f);
        }
    }
    if any {
        made.names.clear();
    }
    Some((made, any))
}

/// [`without_used_up`], where the result closes up and no border of a round crosses another edge
/// of its face.
pub(super) fn settled(was: &Part, made: Part) -> Option<Part> {
    let (made, _) = without_used_up(was, made)?;
    (!rims_cross(was, &made) && super::rim_result_is_sound(&made)).then_some(made)
}

/// Whether an edge of a flat face of `made` that `was` did not have crosses another edge of that
/// face: the round reaches past what bounds the face there (the foot of a boss close by), by less
/// than a mesh shows.
pub(super) fn rims_cross(was: &Part, made: &Part) -> bool {
    let old: HashSet<*const Edge> = was.edges().iter().map(Arc::as_ptr).collect();
    let fine = 2e-7 * diag_of(was);
    made.faces.iter().any(|f| {
        let Surface::Plane(frame) = &f.surface else {
            return false;
        };
        let edges: Vec<&Arc<Edge>> = (f.loops.iter())
            .flat_map(|l| l.coedges.iter().map(|c| &c.edge))
            .collect();
        let new: Vec<bool> = (edges.iter())
            .map(|e| !old.contains(&Arc::as_ptr(e)))
            .collect();
        if !new.contains(&true) {
            return false;
        }
        let near = |a: Vec3, b: Vec3| (a - b).length() < 100.0 * fine;
        let meet = |a: &Edge, b: &Edge| {
            [a.start, a.end]
                .iter()
                .any(|p| near(*p, b.start) || near(*p, b.end))
        };
        let boxes: Vec<(Vec3, Vec3)> = edges.iter().map(|e| e.extent()).collect();
        let clear = |a: usize, b: usize| {
            let ((la, ha), (lb, hb)) = (boxes[a], boxes[b]);
            let gap = |l: f64, h: f64, m: f64, k: f64| l > k + fine || m > h + fine;
            gap(la.x, ha.x, lb.x, hb.x)
                || gap(la.y, ha.y, lb.y, hb.y)
                || gap(la.z, ha.z, lb.z, hb.z)
        };
        let flat = |e: &Edge| -> Vec<[f64; 2]> {
            let line = e.polyline(fine);
            let flat = line.iter().map(|p| frame.local(*p));
            flat.map(|q| [q.x, q.y]).collect()
        };
        let mut lines: HashMap<usize, Vec<[f64; 2]>> = HashMap::new();
        for a in (0..edges.len()).filter(|&a| new[a]) {
            for b in (0..edges.len()).filter(|&b| b != a && !(new[b] && b < a)) {
                if Arc::ptr_eq(edges[a], edges[b]) || meet(edges[a], edges[b]) || clear(a, b) {
                    continue;
                }
                for k in [a, b] {
                    lines.entry(k).or_insert_with(|| flat(edges[k]));
                }
                if super::net::crossing(&lines[&a], &lines[&b], 1.5 * fine) {
                    if super::trace() {
                        eprintln!("fillet: a round's border crosses another edge of its face");
                    }
                    return true;
                }
            }
        }
        false
    })
}

/// The loops left of a face, those of each piece of it for itself: a loop round a piece, and
/// after it those round the holes in it. `None` where a round face is left in several.
fn apart(surface: &Surface, loops: Vec<Loop>) -> Option<Vec<Vec<Loop>>> {
    if loops.len() < 2 {
        return Some(loops.into_iter().map(|l| vec![l]).collect());
    }
    let Surface::Plane(frame) = surface else {
        return None;
    };
    let flat = |l: &Loop| -> Vec<[f64; 2]> {
        let long: f64 = (l.coedges.iter())
            .map(|c| (c.edge.end - c.edge.start).length())
            .sum();
        let line = l.polyline(1e-3 * long.max(1e-6));
        let flat = line.iter().map(|p| frame.local(*p));
        flat.map(|q| [q.x, q.y]).collect()
    };
    let lines: Vec<Vec<[f64; 2]>> = loops.iter().map(flat).collect();
    let within = |p: [f64; 2], ring: &[[f64; 2]]| {
        let n = ring.len();
        let crossed = (0..n).filter(|&i| {
            let (a, b) = (ring[i], ring[(i + 1) % n]);
            (a[1] > p[1]) != (b[1] > p[1])
                && p[0] < a[0] + (b[0] - a[0]) * (p[1] - a[1]) / (b[1] - a[1])
        });
        crossed.count() % 2 == 1
    };
    // (two may meet in a point: most of its points tell)
    let inside = |a: usize, b: usize| {
        let on = lines[a].iter().filter(|p| within(**p, &lines[b])).count();
        2 * on > lines[a].len()
    };
    let n = loops.len();
    let depth: Vec<usize> = (0..n)
        .map(|a| (0..n).filter(|&b| b != a && inside(a, b)).count())
        .collect();
    let mut out: Vec<(usize, Vec<Loop>)> = Vec::new();
    for a in (0..n).filter(|&a| depth[a].is_multiple_of(2)) {
        out.push((a, vec![loops[a].clone()]));
    }
    for a in (0..n).filter(|&a| !depth[a].is_multiple_of(2)) {
        let round = |o: &&mut (usize, Vec<Loop>)| depth[o.0] + 1 == depth[a] && inside(a, o.0);
        out.iter_mut().find(round)?.1.push(loops[a].clone());
    }
    Some(out.into_iter().map(|o| o.1).collect())
}
