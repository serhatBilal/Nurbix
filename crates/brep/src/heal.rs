//! Surfaces put right: faces that nearly meet made to meet.
//!
//! [`crate::sew`] makes the borders of two faces one edge where they lie within a tolerance,
//! which joins the faces but leaves the edge on one of them only: the other's surface passes
//! it by the gap there was. A finely sewn file needs no more; a coarse one does, for whatever
//! is built on it afterwards (a round, a cut, a parallel surface) asks the surfaces where they
//! meet. So [`heal`] goes on from there:
//!
//! - faces narrower than the tolerance and edges shorter than it are taken out first, so that
//!   what lies beside them can meet;
//! - the corners are put where all the surfaces round them meet, and an edge between two
//!   surfaces that cross is made the exact curve they cross in;
//! - where two surfaces run on into each other and do not cross, a B-spline surface whose own
//!   side the edge is has that side moved onto its neighbour, its far side left as it is;
//! - loops of free edges shorter than asked for are closed: by a plane, or by a fill.
//!
//! What it did, and the largest gap before and after, is reported ([`Healed`]).

use crate::continuity::{match_side, side_of, Continuity, FaceEdge};
use crate::geom::{Curve, Frame, Surface};
use crate::sew::sew;
use crate::topo::{CoEdge, Edge, Face, Loop, Part};
use crate::{ssi, wire};
use nurbix_nurbs::Vec3;
use std::collections::{HashMap, HashSet};
use std::sync::Arc;

type Key = *const Edge;

/// What was done to some faces to make them meet.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Healed {
    /// Borders made one edge with another face's.
    pub joined: usize,
    /// The furthest an edge lay off one of its two faces once joined, and in the end.
    pub gap: f64,
    pub left: f64,
    /// Pairs of faces whose edge was made the curve their surfaces cross in.
    pub crossed: usize,
    /// Surfaces whose side was moved onto their neighbour.
    pub bent: usize,
    /// Faces narrower and edges shorter than the tolerance taken out.
    pub slivers: usize,
    /// Holes closed.
    pub filled: usize,
    /// Edges only one face uses in the end.
    pub free: usize,
}

fn unit(v: Vec3) -> Vec3 {
    v * (1.0 / v.length().max(1e-300))
}

/// Points of the edge from its start to its end, `n` stretches of it.
fn along(e: &Edge, n: usize) -> Vec<Vec3> {
    let (ta, tb) = e.range();
    let mut out: Vec<Vec3> = (0..=n)
        .map(|k| e.curve.point(ta + (tb - ta) * k as f64 / n as f64))
        .collect();
    (out[0], out[n]) = (e.start, e.end);
    out
}

fn length(e: &Edge) -> f64 {
    along(e, 16)
        .windows(2)
        .map(|w| (w[1] - w[0]).length())
        .sum()
}

/// How far `p` is off the surface, and the surface's point and normal there.
fn onto(s: &Surface, p: Vec3) -> (f64, Vec3, Vec3) {
    let (u, v) = s.inverse(p, None);
    let q = s.point(u, v);
    ((q - p).length(), q, s.normal(u, v))
}

/// How far the edge goes off the surface.
fn off(e: &Edge, s: &Surface) -> f64 {
    let far = along(e, 16).into_iter().map(|p| onto(s, p).0);
    far.fold(0.0, f64::max)
}

/// The edges by the faces that use them.
fn uses(faces: &[Face]) -> Vec<(Arc<Edge>, Vec<usize>)> {
    let mut at: HashMap<Key, usize> = HashMap::new();
    let mut out: Vec<(Arc<Edge>, Vec<usize>)> = Vec::new();
    for (i, f) in faces.iter().enumerate() {
        for ce in f.loops.iter().flat_map(|l| &l.coedges) {
            let k = *at.entry(Arc::as_ptr(&ce.edge)).or_insert_with(|| {
                out.push((ce.edge.clone(), Vec::new()));
                out.len() - 1
            });
            out[k].1.push(i);
        }
    }
    out
}

/// The edges only one face uses, once.
fn free_edges(faces: &[Face]) -> Vec<Arc<Edge>> {
    let of = uses(faces).into_iter();
    of.filter(|(e, u)| u.len() == 1 && (!e.is_degenerate() || length(e) > 1e-9))
        .map(|(e, _)| e)
        .collect()
}

/// The edges between two faces, how far each goes off either.
fn gaps(faces: &[Face]) -> Vec<(Arc<Edge>, [usize; 2], [f64; 2])> {
    use rayon::prelude::*;
    uses(faces)
        .into_par_iter()
        .filter_map(|(e, u)| match u[..] {
            [f, g] if f != g && !e.is_degenerate() => {
                let d = [off(&e, &faces[f].surface), off(&e, &faces[g].surface)];
                Some((e, [f, g], d))
            }
            _ => None,
        })
        .collect()
}

fn largest(gaps: &[(Arc<Edge>, [usize; 2], [f64; 2])]) -> f64 {
    gaps.iter().map(|g| g.2[0].max(g.2[1])).fold(0.0, f64::max)
}

/// Every edge that `new` has another for put in its place.
fn replace(faces: &mut [Face], new: &HashMap<Key, Arc<Edge>>) {
    for ce in faces
        .iter_mut()
        .flat_map(|f| &mut f.loops)
        .flat_map(|l| &mut l.coedges)
    {
        if let Some(e) = new.get(&Arc::as_ptr(&ce.edge)) {
            ce.edge = e.clone();
        }
    }
}

/// Faces narrower than `tol` and edges shorter than it taken out; how many.
fn without_slivers(faces: &mut Vec<Face>, from: &mut Vec<Option<usize>>, tol: f64) -> usize {
    let before = faces.len();
    if before > 1 {
        let wide = |f: &Face| {
            let round: f64 = f
                .loops
                .iter()
                .flat_map(|l| &l.coedges)
                .map(|c| length(&c.edge))
                .sum();
            // (a strip is as wide as twice its area over its border's length)
            let p = crate::tess::TessParams {
                deflection: 0.1 * tol,
                max_angle: 0.2,
                refine: false,
            };
            let Some(m) = crate::tess::tessellate_face(f, &p) else {
                return true;
            };
            let area: f64 = (0..m.triangles.len())
                .map(|t| {
                    let [a, b, c] = m.triangle_vertices(t);
                    0.5 * (b - a).cross(c - a).length()
                })
                .sum();
            2.0 * area >= tol * round
        };
        let keep: Vec<bool> = faces.iter().map(wide).collect();
        let mut k = keep.iter();
        faces.retain(|_| *k.next().unwrap_or(&true));
        let mut k = keep.iter();
        from.retain(|_| *k.next().unwrap_or(&true));
    }
    let mut out = before - faces.len();
    let mut gone: HashSet<Key> = HashSet::new();
    for l in faces.iter_mut().flat_map(|f| &mut f.loops) {
        // (a pole's edge is a point and stays)
        let short = |ce: &CoEdge| (1e-9..tol).contains(&length(&ce.edge));
        if l.coedges.iter().filter(|ce| !short(ce)).count() < 2 {
            continue;
        }
        l.coedges.retain(|ce| {
            let short = short(ce);
            if short && gone.insert(Arc::as_ptr(&ce.edge)) {
                out += 1;
            }
            !short
        });
    }
    out
}

/// The point nearest `p` on all the surfaces at once, by Newton's steps of least length;
/// `None` when they do not meet within `reach` of it.
fn corner(p: Vec3, on: &[&Surface], reach: f64, fine: f64) -> Option<Vec3> {
    let mut q = p;
    for _ in 0..40 {
        // (NᵀN + λ) dx = Nᵀ d
        let (mut a, mut b, mut worst) = ([[0.0f64; 3]; 3], [0.0f64; 3], 0.0f64);
        for s in on {
            let (d, at, n) = onto(s, q);
            worst = worst.max(d);
            let (n, h) = ([n.x, n.y, n.z], (at - q).dot(n));
            for i in 0..3 {
                b[i] += n[i] * h;
                for j in 0..3 {
                    a[i][j] += n[i] * n[j];
                }
            }
        }
        if worst <= fine {
            return ((q - p).length() <= reach).then_some(q);
        }
        for (i, row) in a.iter_mut().enumerate() {
            row[i] += 1e-9;
        }
        let det = |m: &[[f64; 3]; 3]| {
            m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
                - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
                + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
        };
        let whole = det(&a);
        let part = |c: usize| {
            let mut m = a;
            for (row, b) in m.iter_mut().zip(b) {
                row[c] = b;
            }
            det(&m) / whole
        };
        let step = Vec3::new(part(0), part(1), part(2));
        if !step.length().is_finite() || (q + step - p).length() > 2.0 * reach {
            return None;
        }
        q += step;
    }
    None
}

/// The corners put where all the surfaces round them meet, their edges' ends with them.
fn corners(faces: &mut [Face], reach: f64, fine: f64, size: f64) {
    let all = uses(faces);
    let mut at: Vec<(Vec3, Vec<usize>)> = Vec::new();
    let near = 1e-9 * size;
    // (ends that are one corner were given the very same place by the sewing)
    let mut known: HashMap<[u64; 3], usize> = HashMap::new();
    let mut find = |at: &mut Vec<(Vec3, Vec<usize>)>, p: Vec3| -> usize {
        let key = [p.x.to_bits(), p.y.to_bits(), p.z.to_bits()];
        *known.entry(key).or_insert_with(|| {
            at.iter()
                .position(|c| (c.0 - p).length() <= near)
                .unwrap_or_else(|| {
                    at.push((p, Vec::new()));
                    at.len() - 1
                })
        })
    };
    let mut ends: Vec<[usize; 2]> = Vec::with_capacity(all.len());
    for (e, u) in &all {
        let two = [find(&mut at, e.start), find(&mut at, e.end)];
        for c in two {
            for f in u {
                if !at[c].1.contains(f) {
                    at[c].1.push(*f);
                }
            }
        }
        ends.push(two);
    }
    let moved: Vec<Option<Vec3>> = at
        .iter()
        .map(|(p, of)| {
            let on: Vec<&Surface> = of.iter().map(|f| &faces[*f].surface).collect();
            let worst = on.iter().map(|s| onto(s, *p).0).fold(0.0, f64::max);
            match worst > fine {
                true => corner(*p, &on, reach, fine),
                false => None,
            }
        })
        .collect();
    let mut new: HashMap<Key, Arc<Edge>> = HashMap::new();
    for ((e, _), [a, b]) in all.iter().zip(ends) {
        if moved[a].is_some() || moved[b].is_some() {
            let (p, q) = (moved[a].unwrap_or(e.start), moved[b].unwrap_or(e.end));
            let e2 = Edge::new(e.curve.clone(), p, q, e.same_sense());
            new.insert(Arc::as_ptr(e), Arc::new(e2));
        }
    }
    replace(faces, &new);
}

/// The curve the two surfaces cross in along `e`, between its ends; `None` where they do not
/// cross all along it, or its ends are not on both.
fn crossing(e: &Edge, a: &Surface, b: &Surface, reach: f64, fine: f64, size: f64) -> Option<Edge> {
    let n = 32;
    let mut pts = along(e, n);
    let was = pts.clone();
    // (two equal pipes run into each other at one end of their edge: some of it may be flat)
    let mut flat = 0;
    for (k, p) in pts.iter_mut().enumerate() {
        let ((da, _, na), (db, _, nb)) = (onto(a, *p), onto(b, *p));
        if na.cross(nb).length() < 0.05 {
            flat += 1;
            if 3 * flat > n {
                return None;
            }
        }
        if k == 0 || k == n {
            if da.max(db) > 10.0 * fine {
                return None;
            }
            continue;
        }
        *p = corner(*p, &[a, b], reach, 1e-3 * fine)?;
    }
    // (no point slid past the next)
    let on = |k: usize| (pts[k + 1] - pts[k]).dot(was[k + 1] - was[k]) > 0.0;
    if !(0..n).all(on) {
        return None;
    }
    // where the surfaces are nearly flat to each other a point on both is no sure point of
    // the crossing: the others carry the curve through there
    let mut k = 0;
    pts.retain(|p| {
        k += 1;
        let across = onto(a, *p).2.cross(onto(b, *p).2).length();
        k == 1 || k == n + 1 || across >= 0.05
    });
    let closed = (e.start - e.end).length() < 1e-9 * size;
    let (curve, range) = ssi::curve_through(&pts, closed, a, b, fine.max(1e-7 * size), size);
    if closed && curve.period().is_none() {
        return None;
    }
    let new = Edge::spanning(curve, e.start, e.end, range.0, range.1);
    // (the same edge as before, not one the other way round a circle)
    let mid = along(&new, 2)[1];
    let was = along(e, 64);
    let near = was
        .iter()
        .map(|p| (*p - mid).length())
        .fold(f64::MAX, f64::min);
    let far = |e: &Edge| off(e, a).max(off(e, b));
    (near < 4.0 * reach + length(e) / 32.0 && far(&new) < far(e)).then_some(new)
}

/// The surface of face `g` with the side that `e` (which `was` another edge) is moved onto the
/// edge, which lies on face `f`; `None` where `e` is no whole side of a B-spline surface.
fn bent(
    faces: &[Face],
    [was, e]: [&Arc<Edge>; 2],
    f: usize,
    g: usize,
    tol: f64,
    met: f64,
) -> Option<Surface> {
    let Surface::Nurbs(patch) = &faces[g].surface else {
        return None;
    };
    let s = patch.inner();
    let side = side_of(s, e, 4.0 * tol)?;
    // the edge runs the whole length of the side
    let ((u0, u1), (v0, v1)) = (s.domain_u(), s.domain_v());
    use crate::continuity::Side;
    let (p, q) = match side {
        Side::U0 => ((u0, v0), (u0, v1)),
        Side::U1 => ((u1, v0), (u1, v1)),
        Side::V0 => ((u0, v0), (u1, v0)),
        Side::V1 => ((u0, v1), (u1, v1)),
    };
    let (p, q) = (s.point_at(p.0, p.1), s.point_at(q.0, q.1));
    let gap = |a: Vec3, b: Vec3| (a - e.start).length().max((b - e.end).length());
    if gap(p, q).min(gap(q, p)) > 4.0 * tol {
        return None;
    }
    // (seen as an edge of the other face, which it is about to become)
    let mut own = vec![faces[f].clone()];
    replace(&mut own, &HashMap::from([(Arc::as_ptr(was), e.clone())]));
    let part = Part {
        faces: own,
        ..Default::default()
    };
    let target = FaceEdge::of(&part, e).into_iter().next()?;
    let (s, report) = match_side(s, side, &target, Continuity::G0, true, 0.5 * met).ok()?;
    (report.gap <= met).then(|| Surface::nurbs(s))
}

/// The edge laid onto the surface, its ends too.
fn laid(e: &Edge, s: &Surface) -> Option<Edge> {
    let mut pts = along(e, 48);
    for p in &mut pts {
        *p = onto(s, *p).1;
    }
    let (a, b) = (pts[0], pts[pts.len() - 1]);
    let c = nurbix_nurbs::fit::interpolate_curve(&pts, 3).ok()?;
    let (ta, tb) = c.domain();
    let curve = Curve::Nurbs(Arc::new(c));
    Some(Edge::spanning(curve, a, b, ta, tb))
}

/// The surface of face `g` bent to meet face `f` along `e`, which is laid onto `f`; the
/// corners at its ends go with it, and so do the free edges of `g`. Whether it could be.
fn bend(faces: &mut [Face], e: &Arc<Edge>, f: usize, g: usize, tol: f64, met: f64) -> bool {
    let Some(edge) = laid(e, &faces[f].surface).map(Arc::new) else {
        return false;
    };
    let Some(surface) = bent(faces, [e, &edge], f, g, tol, met) else {
        return false;
    };
    faces[g].surface = surface;
    let mut new: HashMap<Key, Arc<Edge>> = HashMap::new();
    for (o, u) in uses(faces) {
        if Arc::ptr_eq(&o, e) {
            continue;
        }
        let mut ends = [o.start, o.end];
        for p in &mut ends {
            for (was, now) in [(e.start, edge.start), (e.end, edge.end)] {
                if *p == was {
                    *p = now;
                }
            }
        }
        // (a border of the bent face goes where that went)
        let own = u[..] == [g];
        let moved = ends != [o.start, o.end];
        if !own && !moved {
            continue;
        }
        let curve = match own && off(&o, &faces[g].surface) > 0.1 * met {
            true => laid(&o, &faces[g].surface),
            false => None,
        };
        let next = match curve {
            Some(l) => {
                let (ta, tb) = l.range();
                Edge::spanning(l.curve.clone(), ends[0], ends[1], ta, tb)
            }
            None if moved => Edge::new(o.curve.clone(), ends[0], ends[1], o.same_sense()),
            None => continue,
        };
        new.insert(Arc::as_ptr(&o), Arc::new(next));
    }
    new.insert(Arc::as_ptr(e), edge);
    replace(faces, &new);
    true
}

/// A plane face inside the loop of edges, where they lie in a plane within `within`.
fn lid(edges: &[Edge], within: f64) -> Option<Face> {
    let pts: Vec<Vec3> = edges.iter().flat_map(|e| along(e, 16)).collect();
    let o = pts.iter().fold(Vec3::ZERO, |a, b| a + *b) * (1.0 / pts.len() as f64);
    // (Newell's normal: the loop runs round it to the left)
    let sum = |a: Vec3, w: &[Vec3]| a + (w[0] - o).cross(w[1] - o);
    let n = pts.windows(2).fold(Vec3::ZERO, sum);
    let z = unit(n);
    if n.length() < 1e-12 || pts.iter().any(|p| (*p - o).dot(z).abs() > within) {
        return None;
    }
    Some(Face {
        surface: Surface::Plane(Frame::new(o, z, pts[0] - o)),
        same_sense: true,
        loops: vec![Loop {
            coedges: edges
                .iter()
                .map(|e| CoEdge {
                    edge: Arc::new(e.clone()),
                    forward: true,
                })
                .collect(),
        }],
    })
}

/// Loops of free edges shorter than `most` closed with new faces; how many.
fn fill_holes(faces: &mut Vec<Face>, most: f64, tol: f64) -> usize {
    let free = free_edges(faces);
    if free.is_empty() || most <= 0.0 {
        return 0;
    }
    let mut n = 0;
    for ring in wire::chains(&free) {
        let ends = (ring[0].start - ring[ring.len() - 1].end).length();
        if ends > tol || ring.iter().map(length).sum::<f64>() > most {
            continue;
        }
        // (flat within the tolerance: a plane, which its neighbours are then made to meet)
        if let Some(face) = lid(&ring, tol) {
            faces.push(face);
            n += 1;
            continue;
        }
        let curves: Option<Vec<_>> = ring.iter().map(|e| e.to_nurbs()).collect();
        if let Some(part) = curves.and_then(|c| crate::fill::fill(&c, 0.0).ok()) {
            faces.extend(part.faces);
            n += 1;
        }
    }
    if n > 0 {
        sew(faces, tol);
    }
    n
}

/// Makes the faces meet where they lie within `tol` of each other (see the module), and
/// closes holes whose border is no longer than `holes`. Which way the faces look is left as
/// it is ([`crate::sew::orient`] sets that right). Also gives the number each face had (none:
/// it is new).
pub fn heal(faces: &mut Vec<Face>, tol: f64, holes: f64) -> (Healed, Vec<Option<usize>>) {
    let mut said = Healed::default();
    let whole = Part {
        faces: faces.clone(),
        ..Default::default()
    };
    let size = whole
        .bounds()
        .map_or(1.0, |(lo, hi)| (hi - lo).length())
        .max(1e-9);
    // what corners are worked out to, and what counts as met (as the booleans see it)
    let (fine, met) = (1e-8 * size, 2e-6 * size);
    let mut from: Vec<Option<usize>> = (0..faces.len()).map(Some).collect();
    said.slivers = without_slivers(faces, &mut from, tol);
    said.joined = sew(faces, tol);
    said.gap = largest(&gaps(faces));
    said.filled = fill_holes(faces, holes, tol);
    from.resize(faces.len(), None);
    let reach = 10.0 * tol;
    let mut crossed: HashSet<[usize; 2]> = HashSet::new();
    let mut bends: HashSet<usize> = HashSet::new();
    for _ in 0..8 {
        nurbix_nurbs::work::checkpoint();
        corners(faces, reach, fine, size);
        let open: Vec<_> = gaps(faces)
            .into_iter()
            .filter(|(_, _, d)| d[0].max(d[1]) > met)
            .collect();
        if open.is_empty() {
            break;
        }
        let mut changed = false;
        // surfaces that cross
        let mut new: HashMap<Key, Arc<Edge>> = HashMap::new();
        let mut rest = Vec::new();
        for (e, [f, g], d) in open {
            let (a, b) = (&faces[f].surface, &faces[g].surface);
            match crossing(&e, a, b, reach, fine, size) {
                Some(c) => {
                    crossed.insert([f, g]);
                    new.insert(Arc::as_ptr(&e), Arc::new(c));
                    changed = true;
                }
                None => rest.push((e, [f, g], d)),
            }
        }
        replace(faces, &new);
        // surfaces that run on into each other: the one the edge is further off is bent, or
        // where it cannot be the other (one that was bent just now waits for the next round)
        let mut busy: HashSet<usize> = HashSet::new();
        for (e, [f, g], d) in rest {
            if busy.contains(&f) || busy.contains(&g) {
                changed = true;
                continue;
            }
            let (f, g) = if d[0] <= d[1] { (f, g) } else { (g, f) };
            for (f, g) in [(f, g), (g, f)] {
                if bend(faces, &e, f, g, tol, met) {
                    bends.insert(g);
                    busy.extend([f, g]);
                    changed = true;
                    break;
                }
            }
        }
        if !changed {
            break;
        }
    }
    said.crossed = crossed.len();
    said.bent = bends.len();
    said.left = largest(&gaps(faces));
    said.free = free_edges(faces).len();
    (said, from)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::primitives::{box_part, surface_part};
    use crate::sew::orient;
    use crate::tess::{tessellate_part_tagged, TessParams};
    use crate::xform::Xform;

    fn v(x: f64, y: f64, z: f64) -> Vec3 {
        Vec3::new(x, y, z)
    }

    fn part(faces: &[Face]) -> Part {
        let mut p = Part {
            faces: faces.to_vec(),
            ..Default::default()
        };
        orient(&mut p);
        p
    }

    /// The volume through the surfaces, of a part that closes.
    fn volume(p: &Part) -> f64 {
        let (m, tags, rep) = tessellate_part_tagged(p, &TessParams::for_part(p));
        assert_eq!(rep.failed_faces, 0, "{:?}", rep.failures);
        let v = crate::massprops::mass_props(p, &m, &tags).volume;
        let mut m = m;
        m.weld(1e-7);
        assert!(m.is_watertight());
        v
    }

    /// Every face on its own, moved a little its own way.
    fn shaken(p: &Part, by: f64) -> Vec<Face> {
        let way = |i: usize, k: f64| ((i as f64 + 1.0) * k).sin() * by;
        p.faces
            .iter()
            .enumerate()
            .map(|(i, f)| {
                let one = Part {
                    faces: vec![f.clone()],
                    ..Default::default()
                };
                let d = v(way(i, 12.9), way(i, 78.2), way(i, 37.7));
                one.transformed(&Xform::translation(d)).faces.remove(0)
            })
            .collect()
    }

    #[test]
    fn a_block_shaken_apart_meets_again_in_its_planes() {
        let mut faces = shaken(&box_part(40.0, 30.0, 20.0), 0.02);
        let (said, _) = heal(&mut faces, 0.1, 0.0);
        assert_eq!((said.joined, said.free, said.bent), (12, 0, 0), "{said:?}");
        assert_eq!(said.crossed, 12);
        assert!(said.gap > 5e-3 && said.left < 1e-6, "{said:?}");
        let p = part(&faces);
        let vol = volume(&p);
        assert!((vol - 24000.0).abs() < 0.04 * 2600.0, "{vol}");
        // sewn alone, the edges stay off one of their faces
        let mut sewn = shaken(&box_part(40.0, 30.0, 20.0), 0.02);
        sew(&mut sewn, 0.1);
        assert!(largest(&gaps(&sewn)) > 5e-3);
    }

    #[test]
    fn a_cylinder_meets_its_ends_again() {
        let mut faces = shaken(&crate::primitives::cylinder_part(10.0, 30.0), 0.01);
        let (said, _) = heal(&mut faces, 0.05, 0.0);
        assert_eq!(said.free, 0, "{said:?}");
        assert!(said.left < 1e-4, "{said:?}");
        let vol = volume(&part(&faces));
        assert!(
            (vol / (3000.0 * std::f64::consts::PI) - 1.0).abs() < 3e-3,
            "{vol}"
        );
    }

    #[test]
    fn pipes_of_one_width_meet_exactly_though_flat_at_an_end() {
        // the edge between two quarter pipes, which run on into each other at its end, traced
        // a little off both
        let pipe = |z: Vec3| Surface::Cylinder {
            frame: Frame::new(Vec3::ZERO, z, v(0.0, 0.0, 1.0)),
            radius: 5.0,
        };
        let (a, b) = (pipe(v(1.0, 0.0, 0.0)), pipe(v(0.0, 1.0, 0.0)));
        let at = |k: usize, off: f64| {
            let t = 0.5 * std::f64::consts::PI * k as f64 / 12.0;
            let r = 5.0 + off * (2.0 * t).sin();
            v(r * t.cos(), r * t.cos(), r * t.sin())
        };
        let pts: Vec<Vec3> = (0..=12).map(|k| at(k, 0.01)).collect();
        let c = nurbix_nurbs::fit::interpolate_curve(&pts, 3).unwrap();
        let (ta, tb) = c.domain();
        let e = Edge::spanning(Curve::Nurbs(Arc::new(c)), pts[0], pts[12], ta, tb);
        assert!(off(&e, &a) > 5e-3);
        let new = crossing(&e, &a, &b, 0.1, 1e-7, 10.0).unwrap();
        let left = off(&new, &a).max(off(&new, &b));
        assert!(left < 1e-5, "{left}");
    }

    /// A free-form patch over [x, x + 20] × [0, 20] of one wide surface.
    fn patch(x0: f64, lift: f64) -> Part {
        let mut pts = Vec::new();
        for i in 0..7 {
            for j in 0..7 {
                let (x, y) = (x0 + 20.0 * i as f64 / 6.0, 20.0 * j as f64 / 6.0);
                pts.push(v(x, y, 3.0 * (0.1 * x).sin() * (0.08 * y).cos() + lift));
            }
        }
        let s = nurbix_nurbs::fit::interpolate_surface(&pts, 7, 7, 3, 3).unwrap();
        surface_part(s, "patch")
    }

    #[test]
    fn a_patch_a_step_off_its_neighbour_is_bent_onto_it() {
        let mut faces = patch(0.0, 0.0).faces;
        faces.extend(patch(20.0, 0.03).faces);
        let far = {
            let Surface::Nurbs(s) = &faces[1].surface else {
                unreachable!()
            };
            s.inner().point_at(s.inner().domain_u().1, 0.4)
        };
        let (said, _) = heal(&mut faces, 0.1, 0.0);
        assert_eq!((said.joined, said.bent, said.free), (1, 1, 6), "{said:?}");
        assert!(said.gap > 0.02 && said.left < 1e-4, "{said:?}");
        // the far side stays where it was
        let near = faces
            .iter()
            .map(|f| onto(&f.surface, far).0)
            .fold(f64::MAX, f64::min);
        assert!(near < 1e-9, "{near}");
    }

    #[test]
    fn a_missing_face_a_strip_and_a_step_are_put_right() {
        // without its top
        let b = box_part(10.0, 10.0, 10.0);
        let up = |f: &Face| f.loops[0].coedges.iter().all(|c| c.edge.start.z > 9.9);
        let mut faces: Vec<Face> = b.faces.iter().filter(|f| !up(f)).cloned().collect();
        let mut kept = faces.clone();
        let (said, _) = heal(&mut kept, 1e-3, 30.0);
        assert_eq!(
            (said.filled, said.free),
            (0, 4),
            "too long a border: {said:?}"
        );
        let (said, _) = heal(&mut faces, 1e-3, 50.0);
        assert_eq!((said.filled, said.free), (1, 0), "{said:?}");
        assert!((volume(&part(&faces)) - 1000.0).abs() < 1e-6);
        // two boxes' tops with a strip a hundredth wide between them
        let sheet = |x: f64, w: f64| -> Face {
            let b = box_part(w, 10.0, 1.0).transformed(&Xform::translation(v(x, 0.0, 0.0)));
            let up = |f: &&Face| f.loops[0].coedges.iter().all(|c| c.edge.start.z > 0.9);
            b.faces.iter().find(up).unwrap().clone()
        };
        let mut faces = vec![sheet(0.0, 5.0), sheet(5.0, 0.01), sheet(5.01, 5.0)];
        let (said, _) = heal(&mut faces, 0.05, 0.0);
        assert_eq!(
            (said.slivers, said.joined, faces.len()),
            (1, 1, 2),
            "{said:?}"
        );
        assert_eq!(said.free, 6);
    }
}
