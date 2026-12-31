//! Faces on one surface merged, and edges on one curve (OCCT's UnifySameDomain): a boolean
//! leaves the tops of two blocks set side by side as two faces split by an edge, and the sides
//! of two stacked cylinders as two bands; [`unify`] makes each one face again.
//!
//! Two faces are merged when they share an edge, lie on the same plane, cylinder or cone
//! ([`crate::naming::same_surface`]) and face the same way there (spheres and tori are left:
//! their pieces merged can leave a face round a pole that does not mesh against its
//! neighbours). Their other coedges are
//! chained into loops: on a plane the outer loop is the one turning positively about the
//! normal; on a curved surface the merge is kept only when they make one loop (a band with its
//! seam, as the faces of a cylinder are) or loops each face had whole (a band between two
//! circles), so a face is never left with loops it cannot order.
//! Then two edges are made one where they meet at a vertex no other edge uses and lie on the
//! same line or circle.

use crate::geom::{Curve, Surface};
use crate::naming::same_surface;
use crate::topo::{CoEdge, Edge, Face, Loop, Part};
use nurbix_nurbs::Vec3;
use std::collections::{HashMap, HashSet, VecDeque};
use std::sync::Arc;

/// `part` with its faces on one surface and its edges on one curve merged.
pub fn unify(part: &Part) -> Part {
    unify_with(part, false)
}

/// [`unify`], merging the faces of one sphere or torus too when `curved` (the caller checks
/// the result meshes: pieces merged round a pole can fail to, NIST FTC-06).
pub fn unify_with(part: &Part, curved: bool) -> Part {
    let size = part
        .bounds()
        .map_or(1.0, |(lo, hi)| (hi - lo).length().max(1e-9));
    let tol = 1e-7 * size;
    let mut out = part.clone();
    drop_slits(&mut out, tol);
    merge_faces(&mut out, size, tol, curved);
    merge_edges(&mut out, tol);
    out
}

/// Loops that bound nothing are dropped: a seam run there and back as a loop of its own (a
/// boolean leaves one on a band between two circles), or two straight edges between the same
/// two points, used by no other loop. A face keeps at least one loop.
fn drop_slits(part: &mut Part, tol: f64) {
    let mut uses: HashMap<*const Edge, usize> = HashMap::new();
    for c in part
        .faces
        .iter()
        .flat_map(|f| &f.loops)
        .flat_map(|l| &l.coedges)
    {
        *uses.entry(Arc::as_ptr(&c.edge)).or_default() += 1;
    }
    let slit = |l: &crate::topo::Loop| -> bool {
        let mut here: HashMap<*const Edge, usize> = HashMap::new();
        for c in &l.coedges {
            *here.entry(Arc::as_ptr(&c.edge)).or_default() += 1;
        }
        // nothing of it is used elsewhere
        if here.iter().any(|(e, n)| uses[e] != *n) {
            return false;
        }
        match l.coedges.as_slice() {
            [a, b] if Arc::ptr_eq(&a.edge, &b.edge) => a.forward != b.forward,
            [a, b] => {
                let line = |e: &Edge| matches!(e.curve, Curve::Line { .. });
                let (ea, eb) = (&a.edge, &b.edge);
                line(ea)
                    && line(eb)
                    && (((ea.start - eb.end).length() < tol && (ea.end - eb.start).length() < tol)
                        || ((ea.start - eb.start).length() < tol
                            && (ea.end - eb.end).length() < tol))
            }
            _ => false,
        }
    };
    for f in &mut part.faces {
        if f.loops.len() > 1 && f.loops.iter().any(&slit) {
            let keep: Vec<_> = f.loops.iter().filter(|l| !slit(l)).cloned().collect();
            if !keep.is_empty() {
                f.loops = keep;
            }
        }
    }
}

/// The outward normal of `f` at the point `p` on it.
fn normal_at(f: &Face, p: Vec3) -> Vec3 {
    let (u, v) = f.surface.inverse(p, None);
    f.surface.normal(u, v) * if f.same_sense { 1.0 } else { -1.0 }
}

fn merge_faces(part: &mut Part, size: f64, tol: f64, curved: bool) {
    // planes, cylinders and cones: a sphere's or torus' pieces merged can leave a face round a
    // pole that does not mesh against its neighbours (NIST FTC-06); those only when asked
    let mergeable = |f: &Face| {
        matches!(
            f.surface,
            Surface::Plane(_) | Surface::Cylinder { .. } | Surface::Cone { .. }
        ) || (curved && matches!(f.surface, Surface::Sphere { .. } | Surface::Torus { .. }))
    };
    let key = |e: &Arc<Edge>| Arc::as_ptr(e) as usize;
    let mut faces: Vec<Option<Face>> = part.faces.drain(..).map(Some).collect();
    // the faces using each edge
    let mut users: HashMap<usize, Vec<usize>> = HashMap::new();
    for (i, f) in faces.iter().enumerate() {
        for c in f
            .iter()
            .flat_map(|f| f.loops.iter())
            .flat_map(|l| l.coedges.iter())
        {
            let u = users.entry(key(&c.edge)).or_default();
            if !u.contains(&i) {
                u.push(i);
            }
        }
    }
    let mut queue: VecDeque<usize> = (0..faces.len()).collect();
    let mut refused: HashSet<(usize, usize)> = HashSet::new();
    while let Some(a) = queue.pop_front() {
        let Some(fa) = faces[a].as_ref() else {
            continue;
        };
        if !mergeable(fa) {
            continue;
        }
        let mut nbrs: Vec<usize> = fa
            .loops
            .iter()
            .flat_map(|l| l.coedges.iter())
            .flat_map(|c| users.get(&key(&c.edge)).into_iter().flatten().copied())
            .filter(|b| *b != a)
            .collect();
        nbrs.sort_unstable();
        nbrs.dedup();
        for b in nbrs {
            if refused.contains(&(a.min(b), a.max(b))) {
                continue;
            }
            let (Some(fa), Some(fb)) = (faces[a].as_ref(), faces[b].as_ref()) else {
                continue;
            };
            if !mergeable(fb) || !same_surface(&fa.surface, &fb.surface, size) {
                continue;
            }
            let shared: Vec<Arc<Edge>> = fb
                .loops
                .iter()
                .flat_map(|l| l.coedges.iter())
                .filter(|c| users.get(&key(&c.edge)).is_some_and(|u| u.contains(&a)))
                .map(|c| c.edge.clone())
                .collect();
            let Some(e) = shared.first() else {
                continue;
            };
            // (two faces on purpose)
            if shared.iter().any(|e| e.parting) {
                refused.insert((a.min(b), a.max(b)));
                continue;
            }
            // facing the same way where they meet
            let (t0, t1) = e.range();
            let mid = e.curve.point(0.5 * (t0 + t1));
            if normal_at(fa, mid).dot(normal_at(fb, mid)) < 0.99 {
                refused.insert((a.min(b), a.max(b)));
                continue;
            }
            match joined(fa, fb, &shared, mid, tol) {
                Some(face) => {
                    // b's edges are a's now
                    let fb = faces[b].take().expect("there");
                    for c in fb.loops.iter().flat_map(|l| l.coedges.iter()) {
                        if let Some(u) = users.get_mut(&key(&c.edge)) {
                            u.retain(|x| *x != b);
                            if !u.contains(&a) {
                                u.push(a);
                            }
                        }
                    }
                    faces[a] = Some(face);
                    // a changed: what it was refused with may join now
                    refused.retain(|p| p.0 != a && p.1 != a);
                    queue.push_back(a);
                    break;
                }
                None => {
                    refused.insert((a.min(b), a.max(b)));
                }
            }
        }
    }
    part.faces = faces.into_iter().flatten().collect();
}

/// One face over `a` and `b`, which meet along the edges `shared` (at the point `at`): their
/// other coedges chained into loops, the outer one first.
fn joined(a: &Face, b: &Face, shared: &[Arc<Edge>], at: Vec3, tol: f64) -> Option<Face> {
    // an edge both faces use once each goes; one a face uses twice (a seam) stays
    let count = |f: &Face, e: &Arc<Edge>| {
        f.loops
            .iter()
            .flat_map(|l| l.coedges.iter())
            .filter(|c| Arc::ptr_eq(&c.edge, e))
            .count()
    };
    let gone: Vec<&Arc<Edge>> = shared
        .iter()
        .filter(|e| count(a, e) == 1 && count(b, e) == 1)
        .collect();
    if gone.is_empty() {
        return None;
    }
    let mut rest: Vec<CoEdge> = a
        .loops
        .iter()
        .chain(&b.loops)
        .flat_map(|l| l.coedges.iter())
        .filter(|c| !gone.iter().any(|e| Arc::ptr_eq(e, &c.edge)))
        .cloned()
        .collect();
    // a closed surface left without any boundary (two hemispheres) is no face to mesh
    if rest.is_empty() {
        return None;
    }
    let head = |c: &CoEdge| if c.forward { c.edge.start } else { c.edge.end };
    let tail = |c: &CoEdge| if c.forward { c.edge.end } else { c.edge.start };
    let mut loops: Vec<Vec<CoEdge>> = Vec::new();
    while !rest.is_empty() {
        let mut coedges = vec![rest.remove(0)];
        loop {
            let end = tail(coedges.last().expect("one"));
            if (end - head(&coedges[0])).length() < tol {
                break;
            }
            let next: Vec<usize> = (0..rest.len())
                .filter(|&i| (head(&rest[i]) - end).length() < tol)
                .collect();
            // a seam traversed both ways leaves two ways on at its ends: take the one that is
            // not the seam coming back
            let pick = match next.as_slice() {
                [i] => *i,
                [] => return None,
                many => {
                    let last = coedges.last().expect("one");
                    let back: Vec<usize> = many
                        .iter()
                        .copied()
                        .filter(|&i| !Arc::ptr_eq(&rest[i].edge, &last.edge))
                        .collect();
                    match back.as_slice() {
                        [i] => *i,
                        _ => return None,
                    }
                }
            };
            coedges.push(rest.remove(pick));
            if coedges.len() > 1 << 16 {
                return None;
            }
        }
        loops.push(coedges);
    }
    let loops = match &a.surface {
        Surface::Plane(_) => {
            let n = normal_at(a, at);
            // signed area about the normal: positive for the outer boundary
            let mut scored: Vec<(f64, Vec<CoEdge>)> = loops
                .into_iter()
                .map(|coedges| {
                    let pts: Vec<Vec3> = coedges
                        .iter()
                        .flat_map(|c| {
                            let mut p = c
                                .edge
                                .polyline(1e-3 * (c.edge.end - c.edge.start).length().max(tol));
                            if !c.forward {
                                p.reverse();
                            }
                            p
                        })
                        .collect();
                    let mut area = Vec3::ZERO;
                    for w in pts.windows(2) {
                        area += w[0].cross(w[1]);
                    }
                    (area.dot(n) * 0.5, coedges)
                })
                .collect();
            if scored.iter().filter(|(s, _)| *s > 0.0).count() != 1 {
                return None;
            }
            scored.sort_by(|x, y| y.0.total_cmp(&x.0));
            scored.into_iter().map(|(_, l)| l).collect()
        }
        // a curved face: a single loop, or loops each of them one of the faces had whole (a
        // band bounded by two circles), are sure to be ordered as the face needs
        _ if loops.len() == 1 => loops,
        // a band of a cylinder or cone: two loops each going round the axis once (and holes
        // that do not), as a boolean leaves the side of a drilled block
        Surface::Cylinder { frame, .. } | Surface::Cone { frame, .. }
            if {
                let turns: Vec<i64> = loops
                    .iter()
                    .map(|l| winding(l, frame.o, frame.z, tol))
                    .collect();
                turns.iter().filter(|w| w.abs() == 1).count() == 2
                    && turns.iter().all(|w| w.abs() <= 1)
            } =>
        {
            // the loops round the axis first
            let mut loops = loops;
            loops.sort_by_key(|l| winding(l, frame.o, frame.z, tol).abs() != 1);
            loops
        }
        _ => {
            let whole = |l: &Vec<CoEdge>| {
                a.loops.iter().chain(&b.loops).any(|o| {
                    o.coedges.len() == l.len()
                        && l.iter()
                            .all(|c| o.coedges.iter().any(|d| Arc::ptr_eq(&c.edge, &d.edge)))
                })
            };
            if !loops.iter().all(whole) {
                return None;
            }
            loops
        }
    };
    Some(Face {
        surface: a.surface.clone(),
        same_sense: a.same_sense,
        loops: loops.into_iter().map(|coedges| Loop { coedges }).collect(),
    })
}

/// How many times the loop `coedges` goes round the axis through `o` along `z`.
fn winding(coedges: &[CoEdge], o: Vec3, z: Vec3, tol: f64) -> i64 {
    let z = z * (1.0 / z.length().max(1e-300));
    let pts: Vec<Vec3> = coedges
        .iter()
        .flat_map(|c| {
            let mut p = c
                .edge
                .polyline(1e-3 * (c.edge.end - c.edge.start).length().max(tol));
            if !c.forward {
                p.reverse();
            }
            p
        })
        .collect();
    let flat = |p: Vec3| {
        let r = p - o;
        r - z * r.dot(z)
    };
    let mut total = 0.0;
    for w in pts.windows(2) {
        let (a, b) = (flat(w[0]), flat(w[1]));
        total += z.dot(a.cross(b)).atan2(a.dot(b));
    }
    if let (Some(first), Some(last)) = (pts.first(), pts.last()) {
        let (a, b) = (flat(*last), flat(*first));
        total += z.dot(a.cross(b)).atan2(a.dot(b));
    }
    (total / std::f64::consts::TAU).round() as i64
}

/// Edges `a` and `b` meeting at `v` as one edge from `a`'s other end to `b`'s, when they lie on
/// one line or one circle.
fn joined_edge(a: &Edge, b: &Edge, v: Vec3, tol: f64) -> Option<Edge> {
    let far = |e: &Edge| {
        if (e.start - v).length() < tol {
            e.end
        } else {
            e.start
        }
    };
    let (p, q) = (far(a), far(b));
    if (p - v).length() < tol || (q - v).length() < tol || (p - q).length() < tol {
        return None;
    }
    match (&a.curve, &b.curve) {
        (Curve::Line { .. }, Curve::Line { .. }) => {
            let (d1, d2) = (v - p, q - v);
            let (l1, l2) = (d1.length(), d2.length());
            // straight on through `v`
            if d1.cross(d2).length() > 1e-9 * l1 * l2 || d1.dot(d2) <= 0.0 {
                return None;
            }
            let d = q - p;
            Some(Edge::new(Curve::Line { o: p, dir: d }, p, q, true))
        }
        (
            Curve::Circle {
                frame: f,
                radius: r,
            },
            Curve::Circle {
                frame: g,
                radius: s,
            },
        ) => {
            let unit = |x: Vec3| x * (1.0 / x.length());
            if (r - s).abs() > tol
                || (f.o - g.o).length() > tol
                || unit(f.z).cross(unit(g.z)).length() > 1e-9
            {
                return None;
            }
            // the arc from p through v to q, along the circle the way it runs there
            let turn = |x: Vec3| unit(f.z).dot((x - f.o).cross(v - x));
            let ccw = turn(p) > 0.0;
            let sweep = |x: Vec3, y: Vec3| {
                let (ux, uy) = (unit(x - f.o), unit(y - f.o));
                let ang = unit(f.z).dot(ux.cross(uy)).atan2(ux.dot(uy));
                if ccw {
                    ang.rem_euclid(std::f64::consts::TAU)
                } else {
                    (-ang).rem_euclid(std::f64::consts::TAU)
                }
            };
            // the two arcs must not overlap or close the circle beyond one turn; and an arc
            // is kept to half a turn at most (a longer one is laid out on a periodic face the
            // short way round between its ends, and the face then fails to close)
            if sweep(p, v) + sweep(v, q) > std::f64::consts::PI + 1e-9 {
                return None;
            }
            // the circle runs counter-clockwise about its frame's z
            Some(Edge::new(a.curve.clone(), p, q, ccw))
        }
        _ => None,
    }
}

/// The vertices on a grid of the tolerance, each with the edges ending there.
type VertexGrid = HashMap<(i64, i64, i64), Vec<(Vec3, Vec<usize>)>>;

fn merge_edges(part: &mut Part, tol: f64) {
    let key = |e: &Arc<Edge>| Arc::as_ptr(e) as usize;
    let cell = |v: Vec3| {
        (
            (v.x / tol).round() as i64,
            (v.y / tol).round() as i64,
            (v.z / tol).round() as i64,
        )
    };
    for _ in 0..64 {
        let edges = part.edges();
        // the faces using each edge, and the edges at each vertex (on a grid of the tolerance)
        let mut users: HashMap<usize, Vec<usize>> = HashMap::new();
        for (i, f) in part.faces.iter().enumerate() {
            for c in f.loops.iter().flat_map(|l| l.coedges.iter()) {
                let u = users.entry(key(&c.edge)).or_default();
                if !u.contains(&i) {
                    u.push(i);
                }
            }
        }
        let mut grid: VertexGrid = HashMap::new();
        for (i, e) in edges.iter().enumerate() {
            if (e.start - e.end).length() < tol {
                continue;
            }
            for v in [e.start, e.end] {
                let (cx, cy, cz) = cell(v);
                let mut found = false;
                'near: for dx in -1..=1 {
                    for dy in -1..=1 {
                        for dz in -1..=1 {
                            if let Some(list) = grid.get_mut(&(cx + dx, cy + dy, cz + dz)) {
                                if let Some((_, es)) =
                                    list.iter_mut().find(|(w, _)| (*w - v).length() < tol)
                                {
                                    es.push(i);
                                    found = true;
                                    break 'near;
                                }
                            }
                        }
                    }
                }
                if !found {
                    grid.entry((cx, cy, cz)).or_default().push((v, vec![i]));
                }
            }
        }
        // join where it can be done, each edge once in this pass
        let mut touched: HashSet<usize> = HashSet::new();
        let mut joins = 0;
        for (v, list) in grid.values().flatten() {
            let [i, j] = list.as_slice() else {
                continue;
            };
            if touched.contains(i) || touched.contains(j) {
                continue;
            }
            let (a, b) = (&edges[*i], &edges[*j]);
            // the same faces on both
            let (fa, fb) = (users.get(&key(a)), users.get(&key(b)));
            let (Some(fa), Some(fb)) = (fa, fb) else {
                continue;
            };
            let (mut fa, mut fb) = (fa.clone(), fb.clone());
            fa.sort_unstable();
            fb.sort_unstable();
            if fa != fb {
                continue;
            }
            if a.parting != b.parting {
                continue;
            }
            let Some(joined) = joined_edge(a, b, *v, tol).map(|e| e.like(a)) else {
                continue;
            };
            // every loop that uses either edge must have the two one after the other: checked
            // in all the faces first, so that a join is made everywhere or nowhere (a join
            // made in one face and not its neighbour leaves the part open)
            let adjacent = fa.iter().all(|&f| {
                part.faces[f].loops.iter().all(|l| {
                    let n = l.coedges.len();
                    let uses = l
                        .coedges
                        .iter()
                        .any(|c| Arc::ptr_eq(&c.edge, a) || Arc::ptr_eq(&c.edge, b));
                    !uses
                        || (0..n).any(|k| {
                            let (c, d) = (&l.coedges[k], &l.coedges[(k + 1) % n]);
                            (Arc::ptr_eq(&c.edge, a) && Arc::ptr_eq(&d.edge, b))
                                || (Arc::ptr_eq(&c.edge, b) && Arc::ptr_eq(&d.edge, a))
                        })
                })
            });
            if !adjacent {
                continue;
            }
            let joined = Arc::new(joined);
            let mut ok = true;
            for &f in &fa {
                for l in &mut part.faces[f].loops {
                    let n = l.coedges.len();
                    let Some(k) = (0..n).find(|&k| {
                        let (c, d) = (&l.coedges[k], &l.coedges[(k + 1) % n]);
                        (Arc::ptr_eq(&c.edge, a) && Arc::ptr_eq(&d.edge, b))
                            || (Arc::ptr_eq(&c.edge, b) && Arc::ptr_eq(&d.edge, a))
                    }) else {
                        if l.coedges
                            .iter()
                            .any(|c| Arc::ptr_eq(&c.edge, a) || Arc::ptr_eq(&c.edge, b))
                        {
                            ok = false;
                        }
                        continue;
                    };
                    let first = &l.coedges[k];
                    let start = if first.forward {
                        first.edge.start
                    } else {
                        first.edge.end
                    };
                    let forward = (joined.start - start).length() < tol;
                    let c = CoEdge {
                        edge: joined.clone(),
                        forward,
                    };
                    if k + 1 < n {
                        l.coedges.splice(k..k + 2, [c]);
                    } else {
                        l.coedges.remove(k);
                        l.coedges[0] = c;
                    }
                }
            }
            if !ok {
                // (cannot happen with both edges in the same faces; give up rather than mangle)
                return;
            }
            touched.insert(*i);
            touched.insert(*j);
            joins += 1;
        }
        if joins == 0 {
            break;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::boolean;
    use crate::primitives::{box_part, cylinder_part};
    use crate::tess::{tessellate_part, TessParams};
    use crate::xform::Xform;
    use nurbix_mesh::csg::BoolOp;

    fn closed_volume(p: &Part) -> f64 {
        let (mut m, rep) = tessellate_part(p, &TessParams::for_part(p));
        assert_eq!(rep.failed_faces, 0, "{:?}", rep.failures);
        let v = m.signed_volume();
        m.weld(1e-6);
        assert!(m.is_watertight());
        v
    }

    fn moved(p: Part, x: f64, y: f64, z: f64) -> Part {
        p.transformed(&Xform::translation(Vec3::new(x, y, z)))
    }

    #[test]
    fn two_blocks_side_by_side_become_one_box() {
        let a = box_part(10.0, 10.0, 10.0);
        let b = moved(box_part(10.0, 10.0, 10.0), 10.0, 0.0, 0.0);
        let u = boolean(&a, &b, BoolOp::Union).unwrap();
        assert_eq!(u.faces.len(), 10);
        let w = unify(&u);
        assert_eq!((w.faces.len(), w.edges().len()), (6, 12));
        assert!((closed_volume(&w) - 2000.0).abs() < 1e-6);
    }

    #[test]
    fn overlapping_blocks_keep_their_steps_and_lose_their_splits() {
        let a = box_part(10.0, 10.0, 10.0);
        let c = moved(box_part(10.0, 10.0, 10.0), 5.0, 5.0, 0.0);
        let u = boolean(&a, &c, BoolOp::Union).unwrap();
        let w = unify(&u);
        // top, bottom and the eight sides of the outline
        assert_eq!(w.faces.len(), 10);
        assert!((closed_volume(&w) - 1750.0).abs() < 1e-6);
        // a hole through the merged top: the loops stay outer + hole
        let hole = moved(cylinder_part(1.0, 30.0), 7.5, 7.5, -10.0);
        let h = unify(&boolean(&w, &hole, BoolOp::Subtract).unwrap());
        assert_eq!(h.faces.len(), 11);
        let holed = h
            .faces
            .iter()
            .filter(|f| matches!(f.surface, Surface::Plane(_)) && f.loops.len() == 2)
            .count();
        assert_eq!(holed, 2, "the top and the bottom, each with the hole");
        assert!((closed_volume(&h) - (1750.0 - std::f64::consts::PI * 10.0)).abs() < 0.5);
    }

    #[test]
    fn stacked_cylinders_become_one_band() {
        let e = cylinder_part(3.0, 10.0);
        let d = moved(cylinder_part(3.0, 10.0), 0.0, 0.0, 10.0);
        let u = boolean(&e, &d, BoolOp::Union).unwrap();
        let w = unify(&u);
        assert_eq!(
            w.faces.len(),
            3,
            "{:?}",
            w.faces.iter().map(|f| f.loops.len()).collect::<Vec<_>>()
        );
        let v = std::f64::consts::PI * 9.0 * 20.0;
        assert!((closed_volume(&w) - v).abs() / v < 1e-2);
        // the circle between the bands is gone: the bottom and top circles are left
        let circles: Vec<f64> = w
            .edges()
            .iter()
            .filter(|e| matches!(e.curve, Curve::Circle { .. }))
            .map(|e| e.start.z)
            .collect();
        assert_eq!(circles.len(), 2, "{circles:?}");
        assert!(circles
            .iter()
            .all(|z| z.abs() < 1e-9 || (z - 20.0).abs() < 1e-9));
    }

    #[test]
    fn faces_facing_apart_or_on_other_surfaces_stay() {
        let b = box_part(10.0, 10.0, 10.0);
        let w = unify(&b);
        assert_eq!((w.faces.len(), w.edges().len()), (6, 12));
        let c = cylinder_part(2.0, 5.0);
        assert_eq!(unify(&c).faces.len(), c.faces.len());
        // two hemispheres would leave a sphere without a boundary
        let s = crate::primitives::sphere_part(3.0);
        assert_eq!(unify(&s).faces.len(), s.faces.len());
    }
}
