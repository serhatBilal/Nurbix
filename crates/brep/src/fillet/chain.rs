//! Rounding a tangent chain: the edges that run on smoothly from a picked one, all with one size.
//!
//! A chain that is the outline of a plane whose walls keep one angle to it all along (the top or
//! foot outline of an extruded shape, the rim or floor of a pocket) is rounded by editing the
//! B-Rep: both faces are trimmed to exact contact lines and circles and the fillet takes the
//! chain's place as cylinders along its lines and tori around its arcs (planes and cones for a
//! bevel), meeting the walls tangentially without any intersection. Where such an outline turns in
//! a sharp corner, its pieces meet there in a mitre ([`outline`]). Where an end of the chain
//! does not allow that, one section swept along the whole chain cuts it with a single boolean.
//! A chain between curved faces (the rim of a keyway milled into a shaft: its sides and the
//! intersection curves of its round ends) is rounded in one piece too, by one family of rolling
//! balls edited into the B-Rep; failing all of these, edge after edge.

use super::free::Across;
use super::uneven::Legs;
use super::{
    clip_half_space, diag_of, faces_of, fillet_edge, planar_section, rim_result_is_sound,
    third_face_normal, Cutter, EdgeRef, FilletError,
};
use crate::boolean::{boolean, boolean_told};
use crate::geom::{Curve, Frame, Surface};
use crate::loft::co;
use crate::profile::Seg2;
use crate::topo::{CoEdge, Edge, Face, Loop, Part};
use nurbix_mesh::csg::BoolOp;
use nurbix_nurbs::Vec3;
use std::f64::consts::{PI, TAU};
use std::sync::Arc;

/// The edges that run on smoothly from `edge` (indices into [`Part::edges`], in order along the
/// chain): at an end, the one edge that leaves it in the direction the chain arrives (within two
/// degrees) between faces turned as those of the edge before it there. Edges between faces that
/// meet smoothly (the pieces of one split face) are passed over; followed both ways, a closed
/// chain ends where it began.
pub fn tangent_chain(part: &Part, edge: usize) -> Vec<usize> {
    chain_of(part, edge, false)
}

/// The edges [`fillet_chain`] rounds together from `edge`: its [`tangent_chain`], run on across
/// small kinks (up to twelve degrees) where the chain could not end — its last edge would only
/// graze the next face (the face's normal within about eleven degrees of square to the travel).
/// There the next edge shares one face with the last one, the other faces turn alike, and the
/// corner's third edge parts those two.
pub fn fillet_chain_edges(part: &Part, edge: usize) -> Vec<usize> {
    chain_of(part, edge, true)
}

/// [`tangent_chain`], or with `kinks` [`fillet_chain_edges`].
fn chain_of(part: &Part, edge: usize, kinks: bool) -> Vec<usize> {
    let edges = part.edges();
    if edge >= edges.len() {
        return Vec::new();
    }
    let tol = 1e-6 * diag_of(part);
    // the faces and end tangents of an edge, found when first asked for (only the edges at the
    // chain's vertices are)
    let uses_of: Vec<std::cell::OnceCell<Vec<usize>>> =
        (0..edges.len()).map(|_| Default::default()).collect();
    let uses = |i: usize| -> Vec<usize> {
        uses_of[i]
            .get_or_init(|| {
                faces_of(part, &edges[i])
                    .into_iter()
                    .map(|(f, _)| f)
                    .collect()
            })
            .clone()
    };
    // a polyline (from intersecting curved faces) turns at its ends by up to half a step
    // between samples: where its faces cross, the exact direction is that of their crossing
    let tangents_of: Vec<std::cell::OnceCell<(Vec3, Vec3)>> =
        (0..edges.len()).map(|_| Default::default()).collect();
    let tangents = |i: usize| -> (Vec3, Vec3) {
        *tangents_of[i].get_or_init(|| {
            let e = &edges[i];
            let (t0, t1) = e.end_tangents();
            if !matches!(e.curve, Curve::Polyline(_)) {
                return (t0, t1);
            }
            let exact = |p: Vec3, approx: Vec3| match uses(i).as_slice() {
                [a, b] if a != b => {
                    let t = outward_at(part, *a, p).cross(outward_at(part, *b, p));
                    let l = t.length();
                    if l > 0.05 {
                        t * (approx.dot(t).signum() / l)
                    } else {
                        approx
                    }
                }
                _ => approx,
            };
            (exact(e.start, t0), exact(e.end, t1))
        })
    };
    let closed = |i: usize| (edges[i].start - edges[i].end).length() < tol;
    let smooth = 2f64.to_radians().cos();
    // the outward normals of an edge's two faces at its end `v`
    let normals = |i: usize, v: Vec3| match uses(i).as_slice() {
        [a, b] if a != b => Some([outward_at(part, *a, v), outward_at(part, *b, v)]),
        _ => None,
    };
    let alike = |a: [Vec3; 2], b: [Vec3; 2]| {
        (a[0].dot(b[0]) > smooth && a[1].dot(b[1]) > smooth)
            || (a[0].dot(b[1]) > smooth && a[1].dot(b[0]) > smooth)
    };
    // from edge `i` out of its end (or its start): the next edge and whether it is left by its end
    let step = |i: usize, at_end: bool| -> Option<(usize, bool)> {
        let e = &edges[i];
        let (v, d) = if at_end {
            (e.end, tangents(i).1)
        } else {
            (e.start, -tangents(i).0)
        };
        let here = normals(i, v)?;
        let mut found = None;
        for (j, f) in edges.iter().enumerate() {
            if j == i || closed(j) {
                continue;
            }
            let (leaving, out_at_end) = if (f.start - v).length() < tol {
                (tangents(j).0, true)
            } else if (f.end - v).length() < tol {
                (-tangents(j).1, false)
            } else {
                continue;
            };
            if leaving.dot(d) < smooth {
                continue;
            }
            let Some(there) = normals(j, v) else {
                continue;
            };
            if there[0].dot(there[1]) > smooth || !alike(here, there) {
                continue;
            }
            if found.is_some() {
                // two ways on: no single chain
                return None;
            }
            found = Some((j, out_at_end));
        }
        if found.is_some() || !kinks {
            return found;
        }
        // across a small kink into a face the chain's end would only graze
        let kink = 12f64.to_radians().cos();
        let at_v: Vec<(usize, Vec3, bool)> = (0..edges.len())
            .filter(|&j| j != i)
            .filter_map(|j| {
                let f = &edges[j];
                if (f.start - v).length() < tol {
                    Some((j, tangents(j).0, true))
                } else if (f.end - v).length() < tol {
                    Some((j, -tangents(j).1, false))
                } else {
                    None
                }
            })
            .collect();
        let [(j, leaving, out_at_end), (corner, _, _)] = match at_v.as_slice() {
            [a, b] if a.1.dot(d) >= b.1.dot(d) => [*a, *b],
            [a, b] => [*b, *a],
            _ => return None,
        };
        if closed(j) || leaving.dot(d) < kink {
            return None;
        }
        let (ui, uj, uc) = (uses(i), uses(j), uses(corner));
        let shared: Vec<usize> = ui.iter().filter(|f| uj.contains(f)).copied().collect();
        let [a] = shared.as_slice() else {
            return None;
        };
        let b = *ui.iter().find(|&&f| f != *a)?;
        let c = *uj.iter().find(|&&f| f != *a)?;
        let (nb, nc) = (outward_at(part, b, v), outward_at(part, c, v));
        (b != c
            && uc.contains(&b)
            && uc.contains(&c)
            && nb.dot(nc) >= kink
            && nc.dot(d).abs() < 0.2)
            .then_some((j, out_at_end))
    };
    // a closed edge is a chain of its own, and an edge between smoothly meeting faces none (one
    // that runs out into such a face, as where two rounds of other edges meet, is of its chain)
    let flat = |v: Vec3| normals(edge, v).is_none_or(|n| n[0].dot(n[1]) > smooth);
    if closed(edge) || flat(edges[edge].start) && flat(edges[edge].end) {
        return vec![edge];
    }
    let mut ahead = Vec::new();
    let (mut i, mut at_end) = (edge, true);
    while let Some((j, out)) = step(i, at_end) {
        if j == edge || ahead.contains(&j) {
            // round: the chain closes on itself
            return std::iter::once(edge).chain(ahead).collect();
        }
        ahead.push(j);
        (i, at_end) = (j, out);
    }
    let mut behind = Vec::new();
    let (mut i, mut at_end) = (edge, false);
    while let Some((j, out)) = step(i, at_end) {
        if j == edge || behind.contains(&j) || ahead.contains(&j) {
            break;
        }
        behind.push(j);
        (i, at_end) = (j, out);
    }
    behind.reverse();
    behind
        .into_iter()
        .chain(std::iter::once(edge))
        .chain(ahead)
        .collect()
}

/// `part` with every planar face along `chain` merged with the faces of the same plane it shares
/// edges with (a boolean leaves the tops of two united blocks as two faces), so that the faces
/// along a chain are whole. Two of different colours stay two.
pub(super) fn merged_planes(part: &Part, chain: &[Arc<Edge>]) -> Part {
    let tol = 1e-7 * diag_of(part).max(1.0);
    let plane_of = |f: &Face| match &f.surface {
        Surface::Plane(fr) => Some((fr.z * if f.same_sense { 1.0 } else { -1.0 }, fr.o)),
        _ => None,
    };
    let has = |f: &Face, e: &Arc<Edge>| {
        f.loops
            .iter()
            .any(|l| l.coedges.iter().any(|c| Arc::ptr_eq(&c.edge, e)))
    };
    let mut out = part.clone();
    let mut refused: Vec<(usize, usize)> = Vec::new();
    'merge: loop {
        for a in 0..out.faces.len() {
            let Some((na, oa)) = plane_of(&out.faces[a]) else {
                continue;
            };
            if !chain.iter().any(|e| has(&out.faces[a], e)) {
                continue;
            }
            for b in 0..out.faces.len() {
                if a == b || refused.contains(&(a, b)) {
                    continue;
                }
                let Some((nb, ob)) = plane_of(&out.faces[b]) else {
                    continue;
                };
                if na.dot(nb) < 1.0 - 1e-12 || na.dot(ob - oa).abs() > tol {
                    continue;
                }
                let colour = |k: usize| out.face_colors.get(k).copied().flatten();
                if colour(a) != colour(b) {
                    continue;
                }
                let shared: Vec<Arc<Edge>> = out.faces[b]
                    .loops
                    .iter()
                    .flat_map(|l| l.coedges.iter())
                    .filter(|c| has(&out.faces[a], &c.edge))
                    .map(|c| c.edge.clone())
                    .collect();
                if shared.is_empty() {
                    continue;
                }
                match joined(&out.faces[a], &out.faces[b], &shared, na, tol) {
                    Some(face) => {
                        out.faces[a] = face;
                        out.faces.remove(b);
                        if b < out.face_colors.len() {
                            out.face_colors.remove(b);
                        }
                        if b < out.names.len() {
                            out.names.remove(b);
                        }
                        refused.clear();
                        continue 'merge;
                    }
                    None => refused.push((a, b)),
                }
            }
        }
        break;
    }
    out
}

/// One face of the plane of `a` covering `a` and `b`, which meet along the edges `shared`
/// (outward normal `n`): their other coedges chained into loops, the outer one first.
fn joined(a: &Face, b: &Face, shared: &[Arc<Edge>], n: Vec3, tol: f64) -> Option<Face> {
    let mut rest: Vec<CoEdge> = a
        .loops
        .iter()
        .chain(&b.loops)
        .flat_map(|l| l.coedges.iter())
        .filter(|c| !shared.iter().any(|e| Arc::ptr_eq(e, &c.edge)))
        .cloned()
        .collect();
    let head = |c: &CoEdge| if c.forward { c.edge.start } else { c.edge.end };
    let tail = |c: &CoEdge| if c.forward { c.edge.end } else { c.edge.start };
    let mut loops: Vec<(f64, Loop)> = Vec::new();
    while let Some(first) = rest.pop() {
        let mut coedges = vec![first];
        loop {
            let end = tail(coedges.last().expect("one"));
            if (end - head(&coedges[0])).length() < tol {
                break;
            }
            let next: Vec<usize> = (0..rest.len())
                .filter(|&i| (head(&rest[i]) - end).length() < tol)
                .collect();
            let [i] = next.as_slice() else {
                return None;
            };
            coedges.push(rest.remove(*i));
        }
        // signed area about the normal: positive for the outer boundary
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
        loops.push((area.dot(n) * 0.5, Loop { coedges }));
    }
    if loops.iter().filter(|(s, _)| *s > 0.0).count() != 1 {
        return None;
    }
    loops.sort_by(|x, y| y.0.total_cmp(&x.0));
    Some(Face {
        surface: a.surface.clone(),
        same_sense: a.same_sense,
        loops: loops.into_iter().map(|(_, l)| l).collect(),
    })
}

/// A point halfway along `e` and the direction of `e` there.
fn edge_middle(e: &Edge, defl: f64) -> (Vec3, Vec3) {
    let pts = e.polyline(defl);
    let total: f64 = pts.windows(2).map(|w| (w[1] - w[0]).length()).sum();
    let mut left = 0.5 * total;
    for w in pts.windows(2) {
        let l = (w[1] - w[0]).length();
        if left <= l && l > 0.0 {
            let d = (w[1] - w[0]) / l;
            let p = w[0] + d * left;
            // the curve itself, not the chord
            let q = e.curve.point(e.curve.inverse(p));
            return (if (q - p).length() < 10.0 * defl { q } else { p }, d);
        }
        left -= l;
    }
    (
        pts[0],
        (e.end - e.start) / (e.end - e.start).length().max(1e-300),
    )
}

/// The edge of `part` that passes through `p` running along `d`: an edge of a chain after its
/// neighbours were rounded (they trim its ends, not its middle).
fn edge_through(part: &Part, p: Vec3, d: Vec3) -> Option<usize> {
    let diag = part
        .bounds()
        .map_or(1.0, |(lo, hi)| (hi - lo).length().max(1e-9));
    let defl = 1e-4 * diag;
    let mut best: Option<(f64, usize)> = None;
    for (i, e) in part.edges().iter().enumerate() {
        let pts = e.polyline(defl);
        for w in pts.windows(2) {
            let seg = w[1] - w[0];
            let l2 = seg.dot(seg);
            if l2 <= 0.0 {
                continue;
            }
            let u = ((p - w[0]).dot(seg) / l2).clamp(0.0, 1.0);
            let dist = (w[0] + seg * u - p).length();
            let along = seg.dot(d).abs() / l2.sqrt();
            if dist < 3.0 * defl && along > 0.99 && best.is_none_or(|b| dist < b.0) {
                best = Some((dist, i));
            }
        }
    }
    best.map(|b| b.1)
}

/// The chain's edges in order of travel: whether each runs start → end that way, and whether the
/// chain closes on itself. A lone edge runs its own way.
fn travel(edges: &[Arc<Edge>], chain: &[usize], tol: f64) -> Option<(Vec<bool>, bool)> {
    let near = |a: Vec3, b: Vec3| (a - b).length() < tol;
    let first = &edges[chain[0]];
    let Some(&next) = chain.get(1) else {
        return Some((vec![true], near(first.start, first.end)));
    };
    let second = &edges[next];
    let mut forward = vec![near(first.end, second.start) || near(first.end, second.end)];
    let mut at = if forward[0] { first.end } else { first.start };
    for &i in &chain[1..] {
        let e = &edges[i];
        let fw = if near(e.start, at) {
            true
        } else if near(e.end, at) {
            false
        } else {
            return None;
        };
        at = if fw { e.end } else { e.start };
        forward.push(fw);
    }
    let start = if forward[0] { first.start } else { first.end };
    Some((forward, near(at, start)))
}

/// Outward unit normal of face `fi` at its point `p`.
pub(super) fn outward_at(part: &Part, fi: usize, p: Vec3) -> Vec3 {
    let f = &part.faces[fi];
    let (u, v) = f.surface.inverse(p, None);
    let n = f.surface.normal(u, v);
    n * (if f.same_sense { 1.0 } else { -1.0 } / n.length())
}

fn unit(v: Vec3) -> Vec3 {
    v / v.length()
}

/// A chain in one plane whose two faces keep one section all along.
struct PlaneChain {
    /// The edges in travel order, and whether each runs start → end that way.
    edges: Vec<Arc<Edge>>,
    forward: Vec<bool>,
    closed: bool,
    normal: Vec3,
    /// Per edge its two faces, in the roles the first edge's faces have, with their coedge
    /// senses.
    roles: Vec<[(usize, bool); 2]>,
    /// The faces' outward normals and the directions into them away from the chain, in section
    /// axes: left of the travel, and the normal.
    n: [[f64; 2]; 2],
    u: [[f64; 2]; 2],
    convex: bool,
    /// Where a chamfer is not alike on both faces: how wide it is on each.
    legs: Option<Legs>,
}

impl PlaneChain {
    /// Start and end of edge `k` and the unit tangents there, in the direction of travel.
    fn ends(&self, k: usize) -> (Vec3, Vec3, Vec3, Vec3) {
        let e = &self.edges[k];
        let (ts, te) = e.end_tangents();
        if self.forward[k] {
            (e.start, e.end, ts, te)
        } else {
            (e.end, e.start, -te, -ts)
        }
    }

    /// The vector with section coordinates `v` where the travel runs along `t`.
    fn at(&self, t: Vec3, v: [f64; 2]) -> Vec3 {
        self.normal.cross(t) * v[0] + self.normal * v[1]
    }

    /// The angle between the two faces, how far the contact points of a round or a chamfer
    /// `size` wide lie from the edge, and those points in section axes.
    fn feet(&self, size: f64, chamfer: bool) -> (f64, f64, [[f64; 2]; 2]) {
        let [u0, u1] = self.u;
        let phi = (u0[0] * u1[0] + u0[1] * u1[1]).clamp(-1.0, 1.0).acos();
        let reach = match chamfer {
            true => size,
            false => size / (phi / 2.0).tan(),
        };
        let shares = self.legs.and_then(|l| l.shares(phi)).unwrap_or([1.0; 2]);
        let feet = [0, 1].map(|i| self.u[i].map(|x| x * reach * shares[i]));
        (phi, reach, feet)
    }

    /// The place `s` of the way over the section `sec` (its contact points and the centre, in
    /// section axes) of a round or a chamfer, from its first contact point (0) to the second (1).
    fn place(sec: [[f64; 2]; 3], size: f64, chamfer: bool, s: f64) -> [f64; 2] {
        let [a, b, c] = sec;
        if chamfer {
            return [0, 1].map(|x| a[x] + (b[x] - a[x]) * s);
        }
        let ways = [a, b].map(|p| [p[0] - c[0], p[1] - c[1]]);
        let all = (ways[0][0] * ways[1][0] + ways[0][1] * ways[1][1]) / (size * size);
        let all = all.clamp(-1.0, 1.0).acos();
        let of = |x: f64| (x * all).sin() / all.sin();
        [0, 1].map(|x| c[x] + of(1.0 - s) * ways[0][x] + of(s) * ways[1][x])
    }

    /// Where the section `sec` of a round or a chamfer too wide for the arc edge `k` on its
    /// inner side runs through the arc's axis: that side, and the place in section axes. `None`
    /// for an edge it is not too wide for, or too wide on both sides.
    fn spent(
        &self,
        k: usize,
        sec: [[f64; 2]; 3],
        size: f64,
        chamfer: bool,
        tol: f64,
    ) -> Option<(usize, [f64; 2])> {
        let (_, radius, sense, _) = self.arc(k)?;
        let over = |i: usize| radius - sense * sec[i][0] < -tol;
        let side = (0..2).find(|&i| over(i)).filter(|&i| !over(1 - i))?;
        let ([a, b, c], x) = (sec, sense * radius);
        if chamfer {
            let s = (x - a[0]) / (b[0] - a[0]);
            return Some((side, [x, a[1] + (b[1] - a[1]) * s]));
        }
        // (of the circle's two places there the one towards the edge)
        let rise = (size * size - (x - c[0]).powi(2)).sqrt();
        let up = if c[1] > 0.0 { -rise } else { rise };
        (rise > 0.0).then_some((side, [x, c[1] + up]))
    }

    /// The surface of the round (or chamfer) with the section `sec` along the edge `k`, from its
    /// vertex `v` where the travel runs along `t`; `straight`: as it goes on from there along the
    /// tangent.
    fn piece(
        &self,
        k: usize,
        (v, t): (Vec3, Vec3),
        sec: [[f64; 2]; 3],
        size: f64,
        chamfer: bool,
        straight: bool,
    ) -> Surface {
        let [a, b, o] = sec.map(|p| v + self.at(t, p));
        match self.arc(k).filter(|_| !straight) {
            None if chamfer => Surface::Plane(Frame::new(a, t.cross(b - a), t)),
            None => Surface::Cylinder {
                frame: Frame::new(o, t, self.normal.cross(t)),
                radius: size,
            },
            Some((centre, _, _, mid)) => {
                let line = square_section([a, b, o], size, chamfer);
                crate::sweep::revolved(&line, centre, self.normal, mid)
            }
        }
    }

    /// Whether an arc of the chain is narrower than a round or a chamfer `size` wide on its
    /// inner side: no ball that large runs along it.
    fn too_tight(&self, size: f64, chamfer: bool, tol: f64) -> bool {
        let (_, _, p) = self.feet(size, chamfer);
        (0..self.edges.len()).any(|k| {
            let arc = self.arc(k);
            arc.is_some_and(|(_, radius, sense, _)| p.iter().any(|p| radius - sense * p[0] < -tol))
        })
    }

    /// Unit tangent of travel at the point `p` of edge `k`.
    fn tangent_at(&self, k: usize, p: Vec3) -> Vec3 {
        let (s, _, ts, _) = self.ends(k);
        match &self.edges[k].curve {
            Curve::Circle { frame, .. } => {
                let r = p - frame.o;
                let sense = (s - frame.o).cross(ts).dot(self.normal).signum();
                unit(self.normal.cross(r - self.normal * r.dot(self.normal)) * sense)
            }
            _ => ts,
        }
    }

    /// Where the edges `last` and `first`, which meet in a corner of the chain (or would, but for
    /// an arc between them), meet when both are moved by the section vector `by`; with
    /// `straight`, both taken on from the corner along their tangents, whatever they are.
    fn corner_at(&self, [last, first]: [usize; 2], by: [f64; 2], straight: bool) -> Option<Vec3> {
        let n = self.normal;
        let (_, v, _, te) = self.ends(last);
        let (w, _, ts, _) = self.ends(first);
        let left = [n.cross(te), n.cross(ts)];
        let turn = te.cross(ts).dot(n);
        if turn.abs() < 1e-3 {
            return None;
        }
        // (from the vertex, in the plane: a point and the direction, or a centre and the radius)
        let arcs = [last, first].map(|k| self.arc(k).filter(|_| !straight));
        let radii = arcs.map(|a| a.map(|(o, r, sense, _)| (o - v, r - sense * by[0])));
        if radii.iter().flatten().any(|(_, r)| *r <= 0.0) {
            return None;
        }
        let on_line = |k: usize| ([Vec3::ZERO, w - v][k] + left[k] * by[0], [te, ts][k]);
        let q = match radii {
            [None, None] => {
                let ((p, d), (q, e)) = (on_line(0), on_line(1));
                p + d * ((q - p).cross(e).dot(n) / d.cross(e).dot(n))
            }
            [Some((o, r)), None] | [None, Some((o, r))] => {
                let k = if radii[0].is_none() { 0 } else { 1 };
                let (p, d) = on_line(k);
                let mid = p + d * (o - p).dot(d);
                let rest = r * r - (mid - o).dot(mid - o);
                if rest <= 0.0 {
                    return None;
                }
                let (a, b) = (mid - d * rest.sqrt(), mid + d * rest.sqrt());
                self.same_turn([a, b], &arcs, v, [te, ts], turn)?
            }
            [Some((o, r)), Some((c, q))] => {
                let d = c - o;
                let far = d.length();
                if far < 1e-9 * r.max(q) {
                    return None;
                }
                let along = (far * far + r * r - q * q) / (2.0 * far);
                let rest = r * r - along * along;
                if rest <= 0.0 {
                    return None;
                }
                let (mid, side) = (o + d * (along / far), n.cross(d / far) * rest.sqrt());
                self.same_turn([mid - side, mid + side], &arcs, v, [te, ts], turn)?
            }
        };
        Some(v + q + n * by[1])
    }

    /// The one of two crossings (from the corner `v`, in the plane) at which the last edge and
    /// the first one turn as they do at the corner itself.
    fn same_turn(
        &self,
        at: [Vec3; 2],
        arcs: &[Option<(Vec3, f64, f64, Vec3)>; 2],
        v: Vec3,
        own: [Vec3; 2],
        turn: f64,
    ) -> Option<Vec3> {
        let n = self.normal;
        let heading = |k: usize, q: Vec3| match arcs[k] {
            Some((o, _, sense, _)) => n.cross(unit(q - (o - v))) * sense,
            None => own[k],
        };
        let turns = |q: &Vec3| heading(0, *q).cross(heading(1, *q)).dot(n) * turn > 0.0;
        at.into_iter().find(turns)
    }

    /// For an arc edge `k`: its centre, radius, sense of travel about the normal and the radial
    /// direction halfway along it.
    fn arc(&self, k: usize) -> Option<(Vec3, f64, f64, Vec3)> {
        let Curve::Circle { frame, radius } = &self.edges[k].curve else {
            return None;
        };
        let (s, e, ts, _) = self.ends(k);
        let n = self.normal;
        let sense = (s - frame.o).cross(ts).dot(n).signum();
        let (r0, r1) = (unit(s - frame.o), unit(e - frame.o));
        let mut span = (r0.cross(r1).dot(n) * sense).atan2(r0.dot(r1));
        if span <= 0.0 {
            span += TAU;
        }
        let mid = r0 * (0.5 * span).cos() + n.cross(r0) * (sense * (0.5 * span).sin());
        Some((frame.o, *radius, sense, mid))
    }
}

/// Whether the face's surface goes on straight from its point `p` along the unit `d`.
fn leaves_straight(face: &Face, p: Vec3, d: Vec3, diag: f64) -> bool {
    let near = match &face.surface {
        Surface::Plane(_) => return true,
        Surface::Cylinder { .. }
        | Surface::Cone { .. }
        | Surface::Sphere { .. }
        | Surface::Torus { .. } => 2e-7 * diag,
        _ => 1e-6 * diag,
    };
    let q = p + d * (2e-3 * diag);
    let (u, v) = face.surface.inverse(q, None);
    (face.surface.point(u, v) - q).length() < near
}

/// The part with stretches of the chain on one line or circle, between the same two faces and
/// parted by a vertex nothing else meets at, made one edge each; and the chain's edges in it.
pub(super) fn joined_stretches(part: &Part, chain: &[Arc<Edge>]) -> Option<(Part, Vec<Arc<Edge>>)> {
    joined_of(part, chain, false)
}

/// [`joined_stretches`], and with `free` those of one free curve too.
fn joined_of(part: &Part, chain: &[Arc<Edge>], free: bool) -> Option<(Part, Vec<Arc<Edge>>)> {
    let tol = 1e-7 * diag_of(part).max(1.0);
    let mut out = part.clone();
    let mut chain = chain.to_vec();
    let mut any = false;
    'again: loop {
        for k in 0..chain.len() {
            let next = (k + 1) % chain.len();
            if chain.len() < 2 {
                break;
            }
            let (a, b) = (chain[k].clone(), chain[next].clone());
            let freely = || free.then(|| one_free_stretch(&out, &a, &b, tol)).flatten();
            let Some((whole, v)) = one_stretch(&a, &b, tol).or_else(freely) else {
                continue;
            };
            let faces = |e: &Arc<Edge>| {
                let mut f: Vec<usize> = faces_of(&out, e).iter().map(|u| u.0).collect();
                f.sort_unstable();
                f
            };
            if faces(&a) != faces(&b) || edges_at(&out, v, tol).len() != 2 {
                continue;
            }
            let whole = Arc::new(whole);
            let mut next_part = out.clone();
            let mut done = 0;
            for l in next_part.faces.iter_mut().flat_map(|f| &mut f.loops) {
                let n = l.coedges.len();
                let is = |i: usize, e: &Arc<Edge>| Arc::ptr_eq(&l.coedges[i % n].edge, e);
                let Some((i, forward)) = (0..n).find_map(|i| {
                    let (ab, ba) = (is(i, &a) && is(i + 1, &b), is(i, &b) && is(i + 1, &a));
                    (n > 1 && (ab || ba)).then_some((i, ab))
                }) else {
                    continue;
                };
                l.coedges[i] = co(&whole, forward);
                l.coedges.remove((i + 1) % n);
                done += 1;
            }
            // (in both faces, or not at all)
            if done != 2 {
                continue;
            }
            out = next_part;
            chain[k] = whole;
            chain.remove(next);
            any = true;
            continue 'again;
        }
        break;
    }
    any.then_some((out, chain))
}

/// The part with `edge` and what goes on from it on its line or circle, between the same two
/// faces (or others in their planes, which are made one with them), made one edge
/// ([`joined_stretches`]), and that edge. `None` where it is whole.
pub(super) fn whole_stretch(part: &Part, edge: usize) -> Option<(Part, usize)> {
    let chain = tangent_chain(part, edge);
    if chain.len() < 2 {
        return None;
    }
    let all = part.edges();
    let (p, _) = edge_middle(&all[edge], 1e-4 * diag_of(part));
    let edges: Vec<Arc<Edge>> = chain.iter().map(|&i| all[i].clone()).collect();
    let (out, joined) = joined_of(&merged_planes(part, &edges), &edges, true)?;
    let own = joined.iter().find(|e| {
        let line = e.polyline(1e-4 * diag_of(part));
        let near = |w: &[Vec3]| {
            let d = w[1] - w[0];
            let u = ((p - w[0]).dot(d) / d.dot(d).max(1e-300)).clamp(0.0, 1.0);
            (w[0] + d * u - p).length() < 2e-4 * diag_of(part)
        };
        line.windows(2).any(near)
    })?;
    let at = out.edges().iter().position(|e| Arc::ptr_eq(e, own))?;
    Some((out, at))
}

/// The two edges as one from the first's far end to the second's, where one goes on into the
/// other on the same line or circle; and the point they met at.
fn one_stretch(a: &Edge, b: &Edge, tol: f64) -> Option<(Edge, Vec3)> {
    let near = |p: Vec3, q: Vec3| (p - q).length() < tol;
    let ends = [(a.end, true), (a.start, false)];
    let (v, ahead) = *ends
        .iter()
        .find(|(v, _)| near(*v, b.start) || near(*v, b.end))?;
    let p = if ahead { a.start } else { a.end };
    let q = if near(v, b.start) { b.end } else { b.start };
    if near(p, q) || near(p, v) || near(q, v) {
        return None;
    }
    match (&a.curve, &b.curve) {
        (Curve::Line { .. }, Curve::Line { .. }) => {
            let (d, e) = (v - p, q - v);
            let straight = d.cross(e).length() < 1e-9 * d.length() * e.length() && d.dot(e) > 0.0;
            let line = Curve::Line { o: p, dir: q - p };
            straight.then(|| (Edge::new(line, p, q, true), v))
        }
        (
            Curve::Circle { frame, radius },
            Curve::Circle {
                frame: g,
                radius: s,
            },
        ) => {
            let same = (radius - s).abs() < tol
                && near(frame.o, g.o)
                && unit(frame.z).cross(unit(g.z)).length() < 1e-9;
            let ((ta, tb), (sa, sb)) = (a.range(), b.range());
            let (from, to) = if ahead { (ta, tb) } else { (tb, ta) };
            let whole = (to - from) + (to - from).signum() * (sb - sa).abs();
            // (on, not back over the first)
            let ((start_a, end_a), (start_b, end_b)) = (a.end_tangents(), b.end_tangents());
            let into = if ahead { end_a } else { -start_a };
            let onward = if near(v, b.start) { start_b } else { -end_b };
            if !same || into.dot(onward) < 0.5 || whole.abs() > TAU - 1e-6 {
                return None;
            }
            let curve = a.curve.clone();
            Some((Edge::spanning(curve, p, q, from, from + whole), v))
        }
        _ => None,
    }
}

/// [`one_stretch`] for two pieces of the curve two faces meet in, one of them free-form at
/// least: what an earlier round has added to an edge where its face went on past a corner.
fn one_free_stretch(part: &Part, a: &Arc<Edge>, b: &Arc<Edge>, tol: f64) -> Option<(Edge, Vec3)> {
    if ![a, b].iter().any(|e| matches!(e.curve, Curve::Nurbs(_))) {
        return None;
    }
    let near = |p: Vec3, q: Vec3| (p - q).length() < tol;
    let ends = [(a.end, true), (a.start, false)];
    let (v, ahead) = *(ends.iter()).find(|(v, _)| near(*v, b.start) || near(*v, b.end))?;
    let uses = faces_of(part, a);
    let [(f, _), (g, _)] = uses.as_slice() else {
        return None;
    };
    let surfaces = [*f, *g].map(|k| &part.faces[k].surface);
    let run = |e: &Edge, forward: bool, n: usize| -> Vec<Vec3> {
        let (ta, tb) = e.range();
        let (from, to) = if forward { (ta, tb) } else { (tb, ta) };
        let at = |k: usize| e.curve.point(from + (to - from) * k as f64 / n as f64);
        (0..=n).map(at).collect()
    };
    // (as dense on the one as on the other: a curve through points crowded at one end swings)
    let long = |e: &Edge| {
        let points = run(e, true, 48);
        points
            .windows(2)
            .map(|w| (w[1] - w[0]).length())
            .sum::<f64>()
    };
    let share = long(a) / (long(a) + long(b)).max(1e-300);
    let n = ((96.0 * share).round() as usize).clamp(3, 93);
    let (first, second) = (run(a, ahead, n), run(b, near(v, b.start), 96 - n));
    // (the ways the two leave the vertex they share)
    let leaves = |e: &Edge| {
        let (ta, tb) = e.range();
        let at_start = near(v, e.start);
        let way = e.curve.tangent(if at_start { ta } else { tb });
        unit(way) * if at_start == (tb > ta) { 1.0 } else { -1.0 }
    };
    let (back, onward) = (leaves(a), leaves(b));
    if back.cross(onward).length() > 1e-3 || back.dot(onward) > 0.0 {
        return None;
    }
    let points: Vec<Vec3> = first
        .into_iter()
        .chain(second.into_iter().skip(1))
        .collect();
    let on_surfaces = |p: Vec3| {
        surfaces.iter().all(|s| {
            let (u, v) = s.inverse(p, None);
            (s.point(u, v) - p).length() < 10.0 * tol
        })
    };
    // (its far ends first: a surface that stops where the two meet is told by them)
    if !on_surfaces(points[0]) || !on_surfaces(points[96]) {
        return None;
    }
    let size = diag_of(part).max(1.0);
    let (curve, range) =
        crate::ssi::curve_through(&points, false, surfaces[0], surfaces[1], tol, size);
    let whole = Edge::spanning(curve, points[0], points[96], range.0, range.1);
    let on_both = (0..=64).all(|k| {
        let t = range.0 + (range.1 - range.0) * k as f64 / 64.0;
        on_surfaces(whole.curve.point(t))
    });
    on_both.then_some((whole, v))
}

/// The chain as one of [`PlaneChain`]'s kind: lines and arcs in one plane (or a straight run),
/// each between two faces whose normals, seen from the travel, are those at its start.
fn plane_chain(part: &Part, chain: &[usize]) -> Option<PlaneChain> {
    let diag = diag_of(part);
    let tol = 1e-6 * diag;
    let all = part.edges();
    let (forward, closed) = travel(&all, chain, tol)?;
    let edges: Vec<Arc<Edge>> = chain.iter().map(|&i| all[i].clone()).collect();
    let two_faces = |e: &Arc<Edge>| match faces_of(part, e).as_slice() {
        [(f1, fw1), (f2, fw2)] if f1 != f2 => Some([(*f1, *fw1), (*f2, *fw2)]),
        _ => None,
    };
    let first = two_faces(&edges[0])?;
    // the plane of the chain: the axis of its arcs, or for a straight run a planar face's normal
    let mut normal = None;
    for e in &edges {
        match &e.curve {
            Curve::Circle { frame, .. } => match normal {
                None => normal = Some(frame.z),
                Some(n) if n.cross(frame.z).length() > 1e-9 => return None,
                _ => {}
            },
            Curve::Line { .. } => {}
            _ => return None,
        }
    }
    let normal = match normal {
        Some(n) => n,
        None => first
            .iter()
            .find_map(|&(f, _)| match &part.faces[f].surface {
                Surface::Plane(fr) => Some(fr.z),
                _ => None,
            })?,
    };
    let mut pc = PlaneChain {
        edges,
        forward,
        closed,
        normal: unit(normal),
        roles: Vec::new(),
        n: [[0.0; 2]; 2],
        u: [[0.0; 2]; 2],
        convex: true,
        legs: None,
    };
    let normal = pc.normal;
    let (s0, _, t0, _) = pc.ends(0);
    let in_plane = |p: Vec3| (p - s0).dot(normal).abs() < tol;
    for e in &pc.edges {
        let flat = match &e.curve {
            Curve::Line { dir, .. } => dir.dot(normal).abs() < 1e-9 * dir.length(),
            Curve::Circle { frame, .. } => in_plane(frame.o),
            _ => false,
        };
        if !flat || !in_plane(e.start) || !in_plane(e.end) {
            return None;
        }
    }
    // the section at the start
    let own = if pc.forward[0] { t0 } else { -t0 };
    let [(f1, fw1), (f2, fw2)] = first;
    let (n1, n2) = (outward_at(part, f1, s0), outward_at(part, f2, s0));
    let (e1, e2) = (if fw1 { own } else { -own }, if fw2 { own } else { -own });
    pc.convex = n1.cross(n2).dot(e1) > 0.0;
    let (u1, u2) = (unit(n1.cross(e1)), unit(n2.cross(e2)));
    let phi = u1.dot(u2).clamp(-1.0, 1.0).acos();
    if !(0.02..=PI - 0.02).contains(&phi) {
        return None;
    }
    let local = |v: Vec3, t: Vec3| [v.dot(normal.cross(t)), v.dot(normal)];
    pc.n = [local(n1, t0), local(n2, t0)];
    pc.u = [local(u1, t0), local(u2, t0)];
    // every edge keeps that section; its faces take the roles by their normals
    for k in 0..pc.edges.len() {
        let uses = two_faces(&pc.edges[k])?;
        let samples = pc.edges[k].polyline(1e-3 * diag);
        let step = (samples.len() / 4).max(1);
        let mut role: Option<[(usize, bool); 2]> = None;
        for p in samples.iter().step_by(step).chain(samples.last()) {
            let t = pc.tangent_at(k, *p);
            let is = |f: usize, w: [f64; 2]| {
                let n = local(outward_at(part, f, *p), t);
                (n[0] - w[0]).hypot(n[1] - w[1]) < 1e-6
            };
            let r = if is(uses[0].0, pc.n[0]) && is(uses[1].0, pc.n[1]) {
                uses
            } else if is(uses[1].0, pc.n[0]) && is(uses[0].0, pc.n[1]) {
                [uses[1], uses[0]]
            } else {
                return None;
            };
            if role.is_some_and(|q| q != r) {
                return None;
            }
            role = Some(r);
            // (the faces leave the edge straight: a ball in a dimple, or by an earlier round,
            // touches elsewhere than on their tangent planes)
            if (0..2).any(|i| !leaves_straight(&part.faces[r[i].0], *p, pc.at(t, pc.u[i]), diag)) {
                return None;
            }
        }
        pc.roles.push(role?);
    }
    Some(pc)
}

/// Edges of the part with an end at `v`.
fn edges_at(part: &Part, v: Vec3, tol: f64) -> Vec<Arc<Edge>> {
    let mut out: Vec<Arc<Edge>> = Vec::new();
    for e in part.edges() {
        if (e.start - v).length() < tol || (e.end - v).length() < tol {
            out.push(e);
        }
    }
    out
}

/// The straight edge `e`, which has an end at `v`, ending at the point `to` of its line there
/// instead, shorter or (with `longer`) past `v`: `None` when it is not straight, `to` is not on
/// its line or no piece would be left.
fn trimmed(e: &Arc<Edge>, v: Vec3, to: Vec3, longer: bool, tol: f64) -> Option<Arc<Edge>> {
    if !matches!(e.curve, Curve::Line { .. }) {
        return None;
    }
    let at_start = (e.start - v).length() < tol;
    let far = if at_start { e.end } else { e.start };
    let d = unit(far - v);
    let along = (to - v).dot(d);
    if (to - v - d * along).length() > 10.0 * tol
        || along.abs() <= tol
        || (along < 0.0 && !longer)
        || along >= (far - v).length() - tol
    {
        return None;
    }
    let (s, t) = if at_start { (to, e.end) } else { (e.start, to) };
    Some(Arc::new(Edge::new(e.curve.clone(), s, t, e.same_sense())))
}

/// The edge `e`, which has an end at `v`, ending at its point `to` instead, shorter: `Some(None)`
/// when that is its other end and nothing of it is left, `None` when `to` is not on it.
fn cut_back(e: &Arc<Edge>, v: Vec3, to: Vec3, tol: f64) -> Option<Option<Arc<Edge>>> {
    let at_start = (e.start - v).length() < tol;
    let far = if at_start { e.end } else { e.start };
    if (to - far).length() < 10.0 * tol {
        return Some(None);
    }
    if matches!(e.curve, Curve::Line { .. }) {
        return trimmed(e, v, to, false, tol).map(Some);
    }
    let (a, b) = e.range();
    let (low, high) = (a.min(b), a.max(b));
    let t = e.curve.inverse(to);
    let t = match e.curve.period() {
        Some(period) => low + (t - low).rem_euclid(period),
        None => t,
    };
    if t <= low || t >= high || (e.curve.point(t) - to).length() > 10.0 * tol {
        return None;
    }
    let curve = e.curve.clone();
    Some(Some(Arc::new(match at_start {
        true => Edge::spanning(curve, to, e.end, t, b),
        false => Edge::spanning(curve, e.start, to, a, t),
    })))
}

/// The end of a lone edge under what is left of the corner over it: see [`Under::of`].
struct Under {
    /// The contact points of the edge's round, gone on to the faces over it.
    ends: [Vec3; 2],
    /// Where the round meets those faces, from the first contact to the second: the face, and
    /// the curve on it.
    pieces: Vec<(usize, Arc<Edge>)>,
    /// The edges there that are cut back or taken on (or gone).
    cuts: Vec<(Arc<Edge>, Option<Arc<Edge>>)>,
    /// Another edge there that it may reach.
    beside: Option<Arc<Edge>>,
    /// How far past the edge's end it all goes.
    height: f64,
}

/// A face over the end `v` of an edge that goes on there along `out`.
enum Roof {
    /// An earlier round, tangent at the end to one of the edge's faces.
    Round {
        /// The outward normal of that face.
        n: Vec3,
        radius: f64,
        /// The way square to the round's axis on that face, onwards, and how much of `out` goes
        /// that way.
        ahead: Vec3,
        share: f64,
    },
    /// A plane: a point of it and its normal.
    Flat(Vec3, Vec3),
    /// Any other round: a point of its axis, the axis, the radius, and whether the way on enters
    /// it there (or leaves it).
    Behind(Vec3, Vec3, f64, bool),
}

impl Roof {
    fn of(face: &Face, v: Vec3, out: Vec3, convex: bool, tol: f64) -> Option<Roof> {
        match &face.surface {
            Surface::Plane(fr) => (fr.z.dot(out).abs() > 0.05).then_some(Roof::Flat(fr.o, fr.z)),
            Surface::Cylinder { frame, radius } => {
                let square = |d: Vec3| d - frame.z * d.dot(frame.z);
                let (off, ahead) = (square(v - frame.o), square(out));
                let (s, t) = face.surface.inverse(v, None);
                let outward = face.surface.normal(s, t) * if face.same_sense { 1.0 } else { -1.0 };
                let share = ahead.length();
                let tangent =
                    share > 0.2 && off.dot(out).abs() < tol && (off.length() - radius).abs() < tol;
                (tangent && (outward.dot(off) > 0.0) == convex).then(|| Roof::Round {
                    n: unit(off),
                    radius: *radius,
                    ahead: ahead / share,
                    share,
                })
            }
            _ => None,
        }
    }

    /// `face` where another one lies between it and the edge's end.
    fn behind(face: &Face, out: Vec3, convex: bool) -> Option<Roof> {
        match &face.surface {
            Surface::Plane(fr) => (fr.z.dot(out).abs() > 0.05).then_some(Roof::Flat(fr.o, fr.z)),
            Surface::Cylinder { frame, radius } => {
                let away = face
                    .surface
                    .normal(0.0, 0.0)
                    .dot(face.surface.point(0.0, 0.0) - frame.o);
                let sharp = (away > 0.0) == face.same_sense;
                (sharp == convex && frame.z.cross(out).length() > 0.05)
                    .then_some(Roof::Behind(frame.o, frame.z, *radius, false))
            }
            _ => None,
        }
    }

    /// How far past the end `v`, along `out`, the face lies over the point `q` of the section
    /// there. `None` where it does not (past a round, or outside of it).
    fn height(&self, v: Vec3, out: Vec3, q: Vec3, tol: f64) -> Option<f64> {
        match self {
            Roof::Flat(o, n) => Some((*o - q).dot(*n) / out.dot(*n)),
            Roof::Behind(o, axis, r, enters) => {
                // (one that only touches it does so there)
                let square = |d: Vec3| d - *axis * d.dot(*axis);
                let (off, way) = (square(q - *o), square(out));
                let (a, b) = (way.dot(way), off.dot(way));
                let under = b * b - a * (off.dot(off) - r * r);
                let touches = under.abs() < a * tol * r;
                (touches || under > 0.0).then(|| {
                    let root = if touches { 0.0 } else { under.sqrt() };
                    (if *enters { -root } else { root } - b) / a
                })
            }
            Roof::Round {
                n,
                radius: r,
                ahead,
                share,
            } => {
                // (a contact point on the tangent face, or straight over the round's axis)
                let bent = match (v - q).dot(*n) {
                    d if d.abs() < tol => 0.0,
                    d if (d - r).abs() < tol => *r,
                    d if d < 0.0 || d > 2.0 * r => return None,
                    d => (d * (2.0 * r - d)).sqrt(),
                };
                Some((bent - (q - v).dot(*ahead)) / share)
            }
        }
    }
}

/// The section of a round (or a chamfer) square to its edge: its contact points, the centre and
/// the radius.
struct Section {
    ends: [Vec3; 2],
    centre: Vec3,
    round: Option<f64>,
}

impl Section {
    fn new([a, b, centre]: [Vec3; 3], round: Option<f64>) -> Section {
        Section {
            ends: [a, b],
            centre,
            round,
        }
    }

    /// The angle of its arc.
    fn angle(&self) -> f64 {
        let [x, y] = self.ends.map(|p| unit(p - self.centre));
        x.dot(y).clamp(-1.0, 1.0).acos()
    }

    /// Its point `s` of the way from the first contact point (0) to the second (1).
    fn at(&self, s: f64) -> Vec3 {
        let [a, b] = self.ends;
        match (self.round, s) {
            (_, 0.0) => a,
            (_, 1.0) => b,
            (None, s) => a + (b - a) * s,
            (Some(r), s) => {
                let all = self.angle();
                let [x, y] = self.ends.map(|p| unit(p - self.centre));
                self.centre + (x * ((1.0 - s) * all).sin() + y * (s * all).sin()) * (r / all.sin())
            }
        }
    }

    /// The curves in which the round, gone on from `v` along `out`, meets the faces `roofs` in
    /// turn, from each of `stops` to the next (where on the section, and the point), traced
    /// point for point over the section.
    fn meets(
        &self,
        part: &Part,
        roofs: &[(usize, Roof)],
        stops: &[(f64, Vec3)],
        (v, out): (Vec3, Vec3),
        tol: f64,
    ) -> Option<Vec<(usize, Arc<Edge>)>> {
        let [a, b] = self.ends;
        let own = match self.round {
            None => Surface::Plane(Frame::new(a, out.cross(b - a), out)),
            Some(r) => Surface::Cylinder {
                frame: Frame::new(self.centre, out, unit(a - self.centre)),
                radius: r,
            },
        };
        let mut pieces = Vec::new();
        for ((f, roof), w) in roofs.iter().zip(stops.windows(2)) {
            let ((s0, p), (s1, q)) = (w[0], w[1]);
            if (q - p).length() < 100.0 * tol {
                return None;
            }
            let n = 32;
            let mut line = vec![p];
            for i in 1..n {
                // (closer at the ends, where a round's height changes fast)
                let c = 0.5 - 0.5 * (PI * i as f64 / n as f64).cos();
                let from = self.at(s0 + (s1 - s0) * c);
                line.push(from + out * roof.height(v, out, from, tol)?);
            }
            line.push(q);
            let face = &part.faces[*f].surface;
            let (curve, range) =
                crate::ssi::curve_through(&line, false, &own, face, tol, (q - p).length());
            let e = Edge::spanning(curve, p, q, range.0, range.1);
            pieces.push((*f, Arc::new(e)));
        }
        Some(pieces)
    }
}

/// The faces over a section in turn, the contact points gone on to them, and where along the
/// section (and at which point) one gives way to the next.
type Over = (Vec<(usize, Roof)>, [Vec3; 2], Option<(f64, Vec3)>);

impl Under {
    /// The end `v` of the edge `edge` (sharp if `convex`) between the faces `own`, going on there along
    /// `out`, where an earlier round has cut it short: made along another edge of the corner,
    /// that one is tangent to one of the two faces there and bends in over the edge. The round
    /// (or chamfer) of the edge goes on straight until it meets it, as if the two had been made
    /// the other way round. `sec` is its section at `v`: the contact points and the centre.
    ///
    /// Over the section lies that one round, or behind it the face it ends at, or two faces (one
    /// beside each of the edge's) with their seam. In a hollow corner it is all the same, solid and
    /// empty changed over. `None` for any other end.
    fn of(
        part: &Part,
        edge: &Arc<Edge>,
        own: [usize; 2],
        (v, out): (Vec3, Vec3),
        sec: [Vec3; 3],
        (round, convex): (Option<f64>, bool),
        tol: f64,
    ) -> Option<Under> {
        let uses =
            |e: &Arc<Edge>| -> Vec<usize> { faces_of(part, e).iter().map(|u| u.0).collect() };
        // the edges at a corner between two faces of a kind
        let between = |at: &[Arc<Edge>], f: usize, g: usize| -> Option<Arc<Edge>> {
            let mut both = at.iter().filter(|e| {
                let u = uses(e);
                u.len() == 2 && u.contains(&f) && u.contains(&g)
            });
            both.next().filter(|_| both.next().is_none()).cloned()
        };
        let here: Vec<Arc<Edge>> = (edges_at(part, v, tol).into_iter())
            .filter(|e| !Arc::ptr_eq(e, edge))
            .collect();
        let mut over: Vec<usize> = here.iter().flat_map(&uses).collect();
        over.retain(|f| !own.contains(f));
        over.sort_unstable();
        over.dedup();
        let roof = |f: usize| Roof::of(&part.faces[f], v, out, convex, tol).map(|r| (f, r));
        let tangent_to = |r: &Roof, k: usize| match r {
            Roof::Round { n, .. } => (v - sec[k]).dot(*n).abs() < tol,
            _ => false,
        };
        let section = Section::new(sec, round);
        let (all, at) = (section.angle(), |s: f64| section.at(s));
        // where it goes from under `f` to under `g`
        let crossing = |f: &Roof, g: &Roof| -> Option<f64> {
            let lower = |s: f64| {
                let (hf, hg) = (f.height(v, out, at(s), tol), g.height(v, out, at(s), tol));
                hf.is_some_and(|hf| hg.is_none_or(|hg| hf < hg))
            };
            if !lower(0.0) || lower(1.0) {
                return None;
            }
            let (mut lo, mut hi) = (0.0, 1.0);
            for _ in 0..60 {
                let mid = 0.5 * (lo + hi);
                if lower(mid) {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            Some(hi)
        };
        let mut cuts: Vec<(Arc<Edge>, Option<Arc<Edge>>)> = Vec::new();
        let mut cut = |e: Arc<Edge>, from: Vec3, to: Vec3| -> Option<()> {
            let rest = cut_back(&e, from, to, tol)?;
            cuts.push((e, rest));
            Some(())
        };
        let up = |r: &Roof, s: f64| Some(at(s) + out * r.height(v, out, at(s), tol)?);
        let (roofs, ends, change): Over;
        match over[..] {
            [f] if here.len() == 2 => {
                let first = roof(f)?;
                // whether its edge with each of the edge's faces goes on to the contact there
                let sides = [between(&here, own[0], f)?, between(&here, own[1], f)?];
                let over_it: Vec<Option<Vec3>> = (0..2)
                    .map(|k| {
                        let to = up(&first.1, k as f64)?;
                        cut(sides[k].clone(), v, to).map(|()| to)
                    })
                    .collect();
                if let [Some(a), Some(b)] = over_it[..] {
                    let whole =
                        |k: usize, to: Vec3| (to - far_end(&sides[k], v)).length() < 10.0 * tol;
                    if matches!(first.1, Roof::Flat(..)) && !whole(0, a) && !whole(1, b) {
                        // (a flat face like any other, its edges cut back)
                        return None;
                    }
                    (roofs, ends, change) = (vec![first], [a, b], None);
                } else {
                    let (k, beside) = match over_it[..] {
                        [Some(a), None] => (0, a),
                        [None, Some(b)] => (1, b),
                        _ => return None,
                    };
                    let deep = 1 - k;
                    let (arc, s) = (sides[deep].clone(), deep as f64);
                    // one of them ends first, at another face
                    let w = far_end(&arc, v);
                    let there = edges_at(part, w, tol);
                    let mut next: Vec<usize> = there.iter().flat_map(&uses).collect();
                    next.retain(|g| *g != f && *g != own[deep]);
                    next.sort_unstable();
                    next.dedup();
                    let [g] = next[..] else {
                        return None;
                    };
                    let second = (g, Roof::behind(&part.faces[g], out, convex)?);
                    let (side, seam) = (between(&there, own[deep], g)?, between(&there, f, g)?);
                    let to = up(&second.1, s)?;
                    // (mostly along the round's own axis, where the two may go over smoothly:
                    // all as deep under the face it is tangent to as the arc's end)
                    let swap = |s: f64| if k == 0 { s } else { 1.0 - s };
                    let level = match (&first.1, &part.faces[f].surface, &seam.curve) {
                        (
                            Roof::Round { n, .. },
                            Surface::Cylinder { frame, .. },
                            Curve::Line { dir, .. },
                        ) if tangent_to(&first.1, k)
                            && unit(*dir).cross(frame.z).length() < 1e-9 =>
                        {
                            let down = (v - w).dot(*n);
                            Some(match round {
                                None => down / (v - sec[deep]).dot(*n),
                                Some(own) => (1.0 - down / own).clamp(-1.0, 1.0).acos() / all,
                            })
                        }
                        _ => None,
                    };
                    let s = match level {
                        Some(s) if s < 1.0 => swap(s),
                        Some(_) => return None,
                        None if k == 0 => crossing(&first.1, &second.1)?,
                        None => crossing(&second.1, &first.1)?,
                    };
                    let x = up(&second.1, s)?;
                    cuts.push((arc, None));
                    let mut cut = |e: Arc<Edge>, to: Vec3| -> Option<()> {
                        let rest = cut_back(&e, w, to, tol)?;
                        cuts.push((e, rest));
                        Some(())
                    };
                    cut(side, to)?;
                    cut(seam, x)?;
                    ends = if k == 0 { [beside, to] } else { [to, beside] };
                    roofs = match k {
                        0 => vec![first, second],
                        _ => vec![second, first],
                    };
                    change = Some((s, x));
                }
            }
            [f, g] if here.len() == 3 => {
                // two faces, one beside each of the edge's, that meet in a seam
                let (f, g) = match between(&here, own[0], f) {
                    Some(_) => (f, g),
                    None => (g, f),
                };
                let (first, second) = (roof(f)?, roof(g)?);
                let s = crossing(&first.1, &second.1)?;
                let (to_a, to_b, x) = (up(&first.1, 0.0)?, up(&second.1, 1.0)?, up(&first.1, s)?);
                cut(between(&here, own[0], f)?, v, to_a)?;
                cut(between(&here, own[1], g)?, v, to_b)?;
                cut(between(&here, f, g)?, v, x)?;
                (roofs, ends, change) = (vec![first, second], [to_a, to_b], Some((s, x)));
            }
            _ => return None,
        }
        let stops: Vec<(f64, Vec3)> = std::iter::once((0.0, ends[0]))
            .chain(change)
            .chain([(1.0, ends[1])])
            .collect();
        let pieces = section.meets(part, &roofs, &stops, (v, out), tol)?;
        let height = (pieces.iter())
            .flat_map(|(_, e)| [e.start, e.end])
            .map(|p| (p - v).dot(out))
            .fold(0.0, f64::max);
        Some(Under {
            ends,
            pieces,
            cuts,
            beside: None,
            height,
        })
    }

    /// The end `v` of the edge `edge` in a corner that turns the other way (the rim of a pocket
    /// in the pocket's corner), where the corner's other edge of that kind has been rounded (or
    /// bevelled) already. That round has ended flat, on the plane of the face `edge` lies in,
    /// which took the edge on past the corner's vertex. The two are to meet in a mitre: beyond
    /// both of the corner's faces only that is taken off which both of them take off.
    ///
    /// Arguments as for [`Under::of`]. `None` for any other end.
    fn mitre(
        part: &Part,
        edge: &Arc<Edge>,
        own: [usize; 2],
        (v, out): (Vec3, Vec3),
        sec: [Vec3; 3],
        round: Option<f64>,
        tol: f64,
    ) -> Option<Under> {
        let uses =
            |e: &Arc<Edge>| -> Vec<usize> { faces_of(part, e).iter().map(|u| u.0).collect() };
        let between = |at: &[Arc<Edge>], f: usize, g: usize| -> Option<Arc<Edge>> {
            let mut both = at.iter().filter(|e| {
                let u = uses(e);
                u.len() == 2 && u.contains(&f) && u.contains(&g)
            });
            both.next().filter(|_| both.next().is_none()).cloned()
        };
        let other = |at: &[Arc<Edge>], known: &[usize]| -> Option<usize> {
            let mut over: Vec<usize> = at.iter().flat_map(&uses).collect();
            over.retain(|f| !known.contains(f));
            over.sort_unstable();
            over.dedup();
            <[usize; 1]>::try_from(over).ok().map(|[f]| f)
        };
        // the piece past the vertex may be an edge of its own
        let mut here = edges_at(part, v, tol);
        here.retain(|e| !Arc::ptr_eq(e, edge));
        let mut w = v;
        let mut on = None;
        if let [e] = &here[..] {
            let d = far_end(e, v) - v;
            let ahead = matches!(e.curve, Curve::Line { .. })
                && d.cross(out).length() < 1e-9 * d.length()
                && d.dot(out) > 0.0;
            if !ahead || between(&here, own[0], own[1]).is_none() {
                return None;
            }
            (w, on) = (far_end(e, v), Some(e.clone()));
            here = edges_at(part, w, tol);
            here.retain(|e| on.as_ref().is_none_or(|on| !Arc::ptr_eq(e, on)));
        }
        if here.len() != 2 {
            return None;
        }
        // there the earlier round begins: with the common face it goes on away from this edge,
        // with the other one it goes back, down to the vertex' third edge
        let f = other(&here, &own)?;
        let sides = [between(&here, own[0], f)?, between(&here, own[1], f)?];
        let to_far = [0, 1].map(|k| far_end(&sides[k], w) - w);
        let into = [0, 1].map(|k| sec[k] - v);
        let k = (0..2).find(|&k| {
            to_far[k].dot(into[k]) < -tol * into[k].length()
                && to_far[1 - k].dot(into[1 - k]) > 0.0
                && to_far[1 - k].dot(out) < -tol
        })?;
        let (top, end) = (sides[k].clone(), sides[1 - k].clone());
        let x = far_end(&end, w);
        let mut there = edges_at(part, x, tol);
        there.retain(|e| !Arc::ptr_eq(e, &end));
        if there.len() != 2 {
            return None;
        }
        let wall = other(&there, &[own[1 - k], f])?;
        let (third, low) = (
            between(&there, own[1 - k], wall)?,
            between(&there, f, wall)?,
        );
        let Surface::Plane(plane) = &part.faces[wall].surface else {
            return None;
        };
        let lines = [&top, &third, &low];
        let lines = lines.map(|e| matches!(e.curve, Curve::Line { .. }));
        if lines != [true; 3] || plane.z.dot(out).abs() < 0.05 {
            return None;
        }
        // the vertex as it was
        let corner = w + out * ((plane.o - w).dot(plane.z) / out.dot(plane.z));
        if (w - corner).dot(out) < 10.0 * tol {
            return None;
        }
        let earlier = match &part.faces[f].surface {
            Surface::Plane(fr) => (fr.z.dot(out).abs() > 0.05).then_some(Roof::Flat(fr.o, fr.z))?,
            Surface::Cylinder { frame, radius } => {
                let (a, b) = end.range();
                let off = end.curve.point(0.5 * (a + b)) - frame.o;
                let off = off - frame.z * off.dot(frame.z);
                Roof::Behind(frame.o, frame.z, *radius, off.dot(out) < 0.0)
            }
            _ => return None,
        };
        let flat = Roof::Flat(plane.o, plane.z);
        let section = Section::new(sec.map(|p| p + (corner - v)), round);
        let up = |r: &Roof, s: f64| {
            let q = section.at(s);
            Some(q + out * r.height(corner, out, q, tol)?)
        };
        // how far over the earlier round's lower border it lies on the third face
        let along = unit(far_end(&low, x) - x);
        let rise = (corner - x) - along * (corner - x).dot(along);
        let over = |s: f64| Some((up(&flat, s)? - x).dot(unit(rise)));
        let (s_top, s_end) = (k as f64, 1.0 - k as f64);
        let turn = up(&earlier, s_top)?;
        let mut cuts = vec![(top.clone(), Some(trimmed(&top, w, turn, true, tol)?))];
        cuts.extend(on.map(|e| (e, None)));
        let deep = over(s_end)?;
        let mut change = None;
        let foot = if deep.abs() < 10.0 * tol {
            // as deep as the earlier one: from vertex to vertex
            cuts.push((end, None));
            x
        } else if deep > 0.0 {
            let to = up(&earlier, s_end)?;
            cuts.push((end.clone(), cut_back(&end, w, to, tol)?));
            to
        } else {
            // deeper: under the earlier one it ends on the third face
            let to = up(&flat, s_end)?;
            let (mut lo, mut hi) = (s_top, s_end);
            for _ in 0..60 {
                let mid = 0.5 * (lo + hi);
                if over(mid)? > 0.0 {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            let at = up(&flat, hi)?;
            cuts.push((end, None));
            cuts.push((low.clone(), Some(trimmed(&low, x, at, true, tol)?)));
            cuts.push((third.clone(), cut_back(&third, x, to, tol)?));
            change = Some((hi, at));
            to
        };
        let mut roofs = vec![(f, earlier)];
        roofs.extend(change.map(|_| (wall, flat)));
        let mut stops: Vec<(f64, Vec3)> = std::iter::once((s_top, turn))
            .chain(change)
            .chain([(s_end, foot)])
            .collect();
        if k == 1 {
            roofs.reverse();
            stops.reverse();
        }
        let pieces = section.meets(part, &roofs, &stops, (corner, out), tol)?;
        let height = (pieces.iter())
            .flat_map(|(_, e)| [e.start, e.end])
            .map(|p| (p - v).dot(out))
            .fold(0.0, f64::max);
        Some(Under {
            ends: [stops[0].1, stops[stops.len() - 1].1],
            pieces,
            cuts,
            beside: Some(third),
            height,
        })
    }
}

/// The curve of a round's (or a chamfer's) section with these contact points and centre.
fn square_section([a, b, o]: [Vec3; 3], size: f64, chamfer: bool) -> Curve {
    match chamfer {
        true => Curve::Line { o: a, dir: b - a },
        false => Curve::Circle {
            frame: Frame::new(o, unit((a - o).cross(b - o)), a - o),
            radius: size,
        },
    }
}

/// A corner two edges of a chain meet in: the pieces of the round (or chamfer) along them meet
/// there in a mitre.
struct Mitre {
    /// From the contact with the first of the chain's faces to that with the second.
    curve: Arc<Edge>,
    /// Where the two (arcs) would not meet past an outer corner: which of the chain's faces they
    /// share. There both go on straight, each in a piece of its own, from the section square to
    /// it to the mitre.
    straight_on: Option<usize>,
    /// The third edge of the corner, and what is left of it (nothing, where the mitre ends in
    /// that edge's other end).
    third: Arc<Edge>,
    rest: Option<Arc<Edge>>,
}

impl Mitre {
    /// Between the edges `before` and `after` of the chain; `sec` is the section: the contact
    /// points and the centre, in section axes. `None` where the corner has other edges than
    /// these two and one between the two faces they do not share, or that one ends before the
    /// mitre.
    fn of(
        part: &Part,
        pc: &PlaneChain,
        [before, after]: [usize; 2],
        sec: [[f64; 2]; 3],
        size: f64,
        chamfer: bool,
        tol: f64,
    ) -> Option<Mitre> {
        let between = [before, after];
        let v = pc.ends(after).0;
        let (first, end) = (pc.roles[after], pc.roles[before]);
        // the face the two edges share, and the two they do not
        let common = (0..2).find(|&i| first[i].0 == end[i].0)?;
        let walls = [first[1 - common].0, end[1 - common].0];
        if walls[0] == walls[1] {
            return None;
        }
        let mut here = edges_at(part, v, tol);
        here.retain(|e| !between.iter().any(|&k| Arc::ptr_eq(e, &pc.edges[k])));
        let [third] = &here[..] else {
            return None;
        };
        let uses: Vec<usize> = faces_of(part, third).iter().map(|u| u.0).collect();
        if uses.len() != 2 || !walls.iter().all(|w| uses.contains(w)) {
            return None;
        }
        // at every place of the section the two pieces run on in the plane, as far from the
        // edge the one as the other: they meet where these two lines or circles cross
        let place = |s: f64| PlaneChain::place(sec, size, chamfer, s);
        let n = 32;
        let points = |straight: bool| -> Option<Vec<Vec3>> {
            let at = |i: usize| pc.corner_at(between, place(i as f64 / n as f64), straight);
            (0..=n).map(at).collect()
        };
        let straight = || {
            // (an outer corner, both of its walls square to the plane)
            let turn = pc.ends(before).3.cross(pc.ends(after).2).dot(pc.normal);
            let outer = turn * sec[common][0] < 0.0 && sec[1 - common][0].abs() < tol;
            let points = points(true).filter(|_| outer)?;
            // (no spike)
            let far = (points[if common == 0 { 0 } else { n }] - v).length();
            (far < 4.0 * sec[common][0].abs()).then_some(points)
        };
        let (points, straight_on) = match points(false) {
            Some(points) => (points, None),
            None => (straight()?, Some(common)),
        };
        let (from, to) = (points[0], points[n]);
        let deep = if common == 0 { to } else { from };
        let rest = cut_back(third, v, deep, tol)?;
        let own = |k: usize| -> Surface {
            let (_, _, ts, te) = pc.ends(k);
            let t = if k == after { ts } else { te };
            pc.piece(k, (v, t), sec, size, chamfer, straight_on.is_some())
        };
        let (one, two) = (own(after), own(before));
        let long = (to - from).length();
        let (curve, range) = crate::ssi::curve_through(&points, false, &one, &two, tol, long);
        Some(Mitre {
            curve: Arc::new(Edge::spanning(curve, from, to, range.0, range.1)),
            straight_on,
            third: third.clone(),
            rest,
        })
    }
}

/// An arc of a chain narrower than the round (or chamfer) on its inner side: the round's piece
/// along it runs out in a point on the arc's axis (the tip of a cone, or of the lemon a torus
/// makes whose tube is wider than its ring), and from there on the pieces before and after it
/// meet in a mitre, as they would in a sharp corner.
struct Spent {
    /// The arc, and the edges of the chain before and after it.
    arc: usize,
    between: [usize; 2],
    /// On which of the chain's faces its contact is gone.
    side: usize,
    /// The point, and the mitre's end on that face.
    point: Vec3,
    end: Vec3,
    /// The mitre, from the contact with the first of the chain's faces towards that with the
    /// second.
    mitre: Arc<Edge>,
}

impl Spent {
    /// `None` where the two pieces beside it do not meet so.
    fn of(
        pc: &PlaneChain,
        arc: usize,
        (side, at): (usize, [f64; 2]),
        sec: [[f64; 2]; 3],
        size: f64,
        chamfer: bool,
        tol: f64,
    ) -> Option<Spent> {
        let m = pc.edges.len();
        if m < 3 || !pc.closed && (arc == 0 || arc + 1 == m) {
            return None;
        }
        let between = [(arc + m - 1) % m, (arc + 1) % m];
        let (centre, ..) = pc.arc(arc)?;
        let point = centre + pc.normal * at[1];
        // (the section from the point on)
        let mut rest = sec;
        rest[1 - side] = at;
        let n = 32;
        let place = |i: usize| PlaneChain::place(rest, size, chamfer, i as f64 / n as f64);
        let points = (0..=n).map(|i| pc.corner_at(between, place(i), false));
        let mut points = points.collect::<Option<Vec<Vec3>>>()?;
        let (from, end) = match side {
            1 => (0, points[n]),
            _ => (n, points[0]),
        };
        if (points[from] - point).length() > 10.0 * tol || (end - point).length() < 10.0 * tol {
            return None;
        }
        points[from] = point;
        // (no spike)
        let (start, stop, ..) = pc.ends(arc);
        let near = (end - start).length().min((end - stop).length());
        if near > 4.0 * sec[side][0].abs() {
            return None;
        }
        let ([before, after], long) = (between, (end - point).length());
        let own = |k: usize| {
            let (v, w, ts, te) = pc.ends(k);
            let at = if k == after { (v, ts) } else { (w, te) };
            pc.piece(k, at, sec, size, chamfer, false)
        };
        let (one, two) = (own(after), own(before));
        let (curve, range) = crate::ssi::curve_through(&points, false, &one, &two, tol, long);
        let mitre = Edge::spanning(curve, points[0], points[n], range.0, range.1);
        Some(Spent {
            arc,
            between,
            side,
            point,
            end,
            mitre: Arc::new(mitre),
        })
    }
}

/// The end of `e` that is not at `v`.
fn far_end(e: &Edge, v: Vec3) -> Vec3 {
    match (e.start - v).length() < (e.end - v).length() {
        true => e.end,
        false => e.start,
    }
}

/// The corners of the line through `points` on this side of the plane through `v` across `out`,
/// and where it runs through that plane.
fn up_to(points: &[Vec3], v: Vec3, out: Vec3) -> Vec<Vec3> {
    let past = |p: Vec3| (p - v).dot(out);
    let mut line = Vec::with_capacity(points.len());
    for (i, &p) in points.iter().enumerate() {
        if let Some(&q) = i.checked_sub(1).and_then(|i| points.get(i)) {
            let (a, b) = (past(q), past(p));
            if a * b < 0.0 {
                line.push(q + (p - q) * (a / (a - b)));
            }
        }
        if past(p) <= 0.0 {
            line.push(p);
        }
    }
    line
}

/// Least distance between two point sets.
fn gap(a: &[Vec3], b: &[Vec3]) -> f64 {
    let mut best = f64::MAX;
    for p in a {
        for q in b {
            best = best.min((*p - *q).length());
        }
    }
    best
}

/// How near the points of `e` come to the `edges`.
pub(super) fn nearest(e: &Edge, edges: &[Arc<Edge>], fine: f64) -> f64 {
    let line = e.polyline(fine);
    let points = line
        .windows(2)
        .flat_map(|w| (0..=8).map(|i| w[0] + (w[1] - w[0]) * (i as f64 / 8.0)));
    let lines: Vec<Vec<Vec3>> = edges.iter().map(|x| x.polyline(fine)).collect();
    let to = |p: Vec3, w: &[Vec3]| {
        let d = w[1] - w[0];
        let t = ((p - w[0]).dot(d) / d.dot(d).max(1e-300)).clamp(0.0, 1.0);
        (w[0] + d * t - p).length()
    };
    let to = &to;
    points
        .flat_map(|p| {
            lines
                .iter()
                .flat_map(move |l| l.windows(2).map(move |w| to(p, w)))
        })
        .fold(f64::MAX, f64::min)
}

/// A vertex of a [`PlaneChain`] as one or both of its edges there see it.
struct Vertex {
    v: Vec3,
    /// The travel there.
    t: Vec3,
    /// The edge that ends there, and the one that starts.
    prev: Option<usize>,
    next: Option<usize>,
    /// The corner of the chain it is one side of.
    corner: Option<usize>,
    /// The [`Spent`] arc whose end it is one side of.
    spent: Option<usize>,
}

impl Vertex {
    /// Whether the chain ends there.
    fn is_end(&self) -> bool {
        self.corner.is_none()
            && self.spent.is_none()
            && (self.prev.is_none() || self.next.is_none())
    }

    /// Its only edge (the one that ends there, where there are two).
    fn edge(&self) -> Option<usize> {
        self.prev.or(self.next)
    }

    /// The way on past an end.
    fn out(&self) -> Vec3 {
        if self.prev.is_none() {
            -self.t
        } else {
            self.t
        }
    }
}

/// Whether two of the contact curves on one face cross, or come within `tol` of each other
/// other than where one goes on into the next.
fn contacts_cross(
    pc: &PlaneChain,
    contact: &[Vec<Option<Arc<Edge>>>; 2],
    fine: f64,
    tol: f64,
) -> bool {
    let x = unit(pc.ends(0).2);
    let y = pc.normal.cross(x);
    (0..2).any(|i| {
        let lines: Vec<(usize, Vec<[f64; 2]>)> = (contact[i].iter().enumerate())
            .filter_map(|(k, e)| {
                let points = e.as_ref()?.polyline(fine);
                let flat = points.iter().map(|p| [p.dot(x), p.dot(y)]);
                Some((pc.roles[k][i].0, flat.collect()))
            })
            .collect();
        (0..lines.len()).any(|a| {
            (a + 1..lines.len())
                .filter(|&b| lines[a].0 == lines[b].0)
                .any(|b| super::net::crossing(&lines[a].1, &lines[b].1, tol))
        })
    })
}

/// Round (or bevel) a [`PlaneChain`] by editing the B-Rep, see the module docs. Where two of its
/// edges meet at an angle, the round's pieces meet in a mitre ([`Mitre`]). The chain's other
/// inner vertices may only carry seams between the faces on one side, straight along the
/// section; an open chain must end on planes (square to it where it ends in an arc) whose
/// edges with the chain's faces are straight. The fillet must fit inside both faces. `None`
/// otherwise, or when the result is not a closed solid.
///
/// On the inner side of an arc no wider than the fillet nothing is left of the contact curve but
/// a point, on the arc's axis: a round is a piece of a ball there, a chamfer a cone's tip. Where
/// the arc is narrower still, the pieces beside it meet beyond that point ([`Spent`]).
///
/// A chain that is `alone` (its neighbours stay as they are) may also end under an earlier
/// round ([`Under`]), which has cut its last edge short.
fn chain_direct(
    part: &Part,
    pc: &PlaneChain,
    size: f64,
    chamfer: bool,
    alone: bool,
) -> Option<Part> {
    let diag = diag_of(part);
    let tol = 1e-7 * diag.max(1.0);
    let m = pc.edges.len();
    // the section: contact points on both faces, and the ball centre
    let [u0, u1] = pc.u;
    let (phi, reach, p) = pc.feet(size, chamfer);
    let bis = [u0[0] + u1[0], u0[1] + u1[1]];
    let lb = bis[0].hypot(bis[1]);
    let cd = size / (phi / 2.0).sin();
    let c = [bis[0] / lb * cd, bis[1] / lb * cd];
    // the arcs it is too wide for on their inner side
    let mut spent: Vec<Spent> = Vec::new();
    for k in 0..m {
        if let Some(at) = pc.spent(k, [p[0], p[1], c], size, chamfer, tol) {
            spent.push(Spent::of(pc, k, at, [p[0], p[1], c], size, chamfer, tol)?);
        }
    }
    let narrow = |k: usize| spent.iter().position(|x| x.arc == k);
    // the chain's vertices: one where two edges run on into each other, and two (the end of the
    // one and the start of the other) where they meet in a corner, or where one is too narrow
    let mut vert: Vec<Vertex> = Vec::with_capacity(m + 1);
    let (mut from, mut to) = (vec![0; m], vec![0; m]);
    let mut corners: Vec<[usize; 2]> = Vec::new();
    for (k, from) in from.iter_mut().enumerate() {
        let (v, _, t, _) = pc.ends(k);
        let before = if k > 0 {
            Some(k - 1)
        } else {
            pc.closed.then_some(m - 1)
        };
        let smooth = before.is_some_and(|b| pc.ends(b).3.dot(t) >= 1.0 - 1e-9);
        let beside = narrow(k).or(before.and_then(narrow));
        if beside.is_some() && !smooth {
            return None;
        }
        *from = vert.len();
        vert.push(Vertex {
            v,
            t,
            prev: before.filter(|_| smooth && beside.is_none()),
            next: Some(k),
            corner: before.filter(|_| !smooth).map(|_| corners.len()),
            spent: beside,
        });
        if let Some(b) = before.filter(|_| !smooth) {
            corners.push([b, k]);
        }
    }
    for (k, to) in to.iter_mut().enumerate() {
        let after = if k + 1 < m {
            Some(k + 1)
        } else {
            pc.closed.then_some(0)
        };
        *to = match after.filter(|&a| vert[from[a]].prev == Some(k)) {
            Some(a) => from[a],
            None => {
                let (_, v, _, t) = pc.ends(k);
                vert.push(Vertex {
                    v,
                    t,
                    prev: Some(k),
                    next: None,
                    corner: after.and_then(|a| vert[from[a]].corner),
                    spent: after.and_then(|a| vert[from[a]].spent),
                });
                vert.len() - 1
            }
        };
    }
    let count = vert.len();
    // the square sections at the vertices
    let mut sec: Vec<[Vec3; 3]> = vert
        .iter()
        .map(|x| [p[0], p[1], c].map(|q| x.v + pc.at(x.t, q)))
        .collect();
    // the arcs whose contact on a side is a point: that point, the same at both ends
    let mut tip: Vec<[Option<Vec3>; 2]> = vec![[None; 2]; m];
    for (k, tip) in tip.iter_mut().enumerate() {
        let Some((centre, radius, sense, _)) = pc.arc(k) else {
            continue;
        };
        for i in 0..2 {
            if (radius - sense * p[i][0]).abs() < tol {
                let at = centre + pc.normal * p[i][1];
                (sec[from[k]][i], sec[to[k]][i]) = (at, at);
                tip[i] = Some(at);
            }
        }
    }
    for x in &spent {
        let (k, i) = (x.arc, x.side);
        (sec[from[k]][i], sec[to[k]][i]) = (x.point, x.point);
        tip[k][i] = Some(x.point);
    }

    // the other edges at every vertex, by the side whose faces they part (or close)
    let chain_faces: Vec<usize> = pc.roles.iter().flat_map(|r| [r[0].0, r[1].0]).collect();
    let mut others: Vec<Vec<(Arc<Edge>, usize)>> = Vec::with_capacity(count);
    let mut third: Vec<Option<usize>> = vec![None; count];
    let mut under: Vec<Option<Under>> = (0..count).map(|_| None).collect();
    for (j, x) in vert.iter().enumerate() {
        let v = x.v;
        if x.corner.is_some() {
            others.push(Vec::new());
            continue;
        }
        let (prev, next) = match (x.prev, x.next) {
            // (at the ends of an arc that runs out: by the edge beside it)
            _ if x.edge().is_some_and(|k| narrow(k).is_some()) => {
                others.push(Vec::new());
                continue;
            }
            (Some(a), None) if x.spent.is_some() => (a, (a + 1) % m),
            (None, Some(a)) if x.spent.is_some() => ((a + m - 1) % m, a),
            (Some(a), Some(b)) => (a, b),
            (Some(a), None) | (None, Some(a)) => (a, a),
            (None, None) => return None,
        };
        let open_end = x.is_end();
        if open_end && alone && pc.arc(prev).is_none() {
            let (edge, own) = (&pc.edges[prev], pc.roles[prev].map(|r| r.0));
            let (out, round) = (x.out(), (!chamfer).then_some(size));
            under[j] = Under::mitre(part, edge, own, (v, out), sec[j], round, tol).or_else(|| {
                let kind = (round, pc.convex);
                Under::of(part, edge, own, (v, out), sec[j], kind, tol)
            });
            if under[j].is_some() {
                others.push(Vec::new());
                continue;
            }
        }
        let mut here = Vec::new();
        let mut sides = [false, false];
        for e in edges_at(part, v, tol) {
            if Arc::ptr_eq(&e, &pc.edges[prev]) || Arc::ptr_eq(&e, &pc.edges[next]) {
                continue;
            }
            let uses: Vec<usize> = faces_of(part, &e).iter().map(|u| u.0).collect();
            if uses.len() != 2 {
                return None;
            }
            let role = (0..2).find(|&i| {
                if open_end {
                    uses.contains(&pc.roles[prev][i].0)
                } else {
                    let (a, b) = (pc.roles[prev][i].0, pc.roles[next][i].0);
                    a != b && uses.contains(&a) && uses.contains(&b)
                }
            })?;
            if sides[role] || x.spent.is_some_and(|k| spent[k].side == role) {
                return None;
            }
            sides[role] = true;
            if open_end {
                let other = *uses.iter().find(|&&f| f != pc.roles[prev][role].0)?;
                if chain_faces.contains(&other) || third[j].is_some_and(|x| x != other) {
                    return None;
                }
                third[j] = Some(other);
            }
            here.push((e, role));
        }
        if open_end && sides != [true, true] {
            return None;
        }
        others.push(here);
    }
    // the boundary points: the sections, at an open end on its face (along a straight piece)
    let mut pts = sec.clone();
    let mut slant: Vec<Option<Vec3>> = vec![None; count];
    for (j, end) in third.iter().enumerate() {
        let Some(f) = *end else {
            continue;
        };
        let (v, t) = (vert[j].v, vert[j].t);
        let Surface::Plane(fr) = &part.faces[f].surface else {
            return None;
        };
        let nt = fr.z.dot(t);
        if nt.abs() > 1.0 - 1e-9 {
            continue;
        }
        if vert[j].edge().is_none_or(|k| pc.arc(k).is_some()) || nt.abs() < 0.2 {
            return None;
        }
        for q in &mut pts[j] {
            *q = *q - t * (fr.z.dot(*q - v) / nt);
        }
        slant[j] = Some(fr.z);
    }
    for (j, end) in under.iter().enumerate() {
        if let Some(end) = end {
            (pts[j][0], pts[j][1]) = (end.ends[0], end.ends[1]);
        }
    }
    for x in &spent {
        let [before, after] = x.between;
        (pts[to[before]][x.side], pts[from[after]][x.side]) = (x.end, x.end);
    }
    let mitres = (corners.iter())
        .map(|&between| Mitre::of(part, pc, between, [p[0], p[1], c], size, chamfer, tol))
        .collect::<Option<Vec<Mitre>>>()?;
    // (the mitre at a vertex, where the chain's own piece runs to it: not where it is an arc
    // that goes on straight)
    let meets = |j: usize| {
        let arc = || vert[j].edge().is_some_and(|k| pc.arc(k).is_some());
        let mitre = &mitres[vert[j].corner?];
        (mitre.straight_on.is_none() || !arc()).then_some(mitre)
    };
    for (j, pts) in pts.iter_mut().enumerate() {
        if let Some(mitre) = meets(j) {
            (pts[0], pts[1]) = (mitre.curve.start, mitre.curve.end);
        }
    }
    // (of an imported part a face and its edges may lie a little apart: the edges are what the
    // faces meet in)
    for (j, here) in others.iter().enumerate() {
        let loose = third[j].map_or(0.0, |f| super::apart(part, f));
        for (e, role) in here {
            let (Curve::Line { .. }, q) = (&e.curve, pts[j][*role]) else {
                continue;
            };
            let d = unit(e.end - e.start);
            let on = e.start + d * (q - e.start).dot(d);
            let off = (q - on).length();
            if off > tol && off < (2.0 * loose).min(0.05 * size) {
                pts[j][*role] = on;
            }
        }
    }
    // every piece keeps a length
    for k in 0..m {
        let (_, _, ts, _) = pc.ends(k);
        let (a, b) = (&pts[from[k]], &pts[to[k]]);
        if pc.arc(k).is_none() {
            for i in 0..2 {
                if (b[i] - a[i]).length() < 10.0 * tol {
                    // (but where the mitres at both its ends meet in one point)
                    tip[k][i] = Some(a[i]);
                } else if (b[i] - a[i]).dot(ts) < 1e-6 * diag {
                    return None;
                }
            }
            if tip[k].iter().all(|t| t.is_some()) {
                return None;
            }
        }
        // (an arc is cut back at a corner, or taken on there)
        let cut = |j: usize| meets(j).is_some() || vert[j].spent.is_some();
        let to_mitre = narrow(k).is_none() && (cut(from[k]) || cut(to[k]));
        if let (Some((centre, _, sense, _)), true) = (pc.arc(k), to_mitre) {
            let (from, to, ..) = pc.ends(k);
            let turned = |a: Vec3, b: Vec3| {
                let flat = |q: Vec3| q - centre - pc.normal * (q - centre).dot(pc.normal);
                let (a, b) = (flat(a), flat(b));
                (sense * a.cross(b).dot(pc.normal)).atan2(a.dot(b))
            };
            let whole = turned(from, to).rem_euclid(TAU);
            let kept = |i: usize| {
                let left = whole - turned(from, a[i]) + turned(to, b[i]);
                let radius = (a[i] - centre - pc.normal * p[i][1]).length();
                tip[k][i].is_some() || left * radius > 1e-6 * diag && left < TAU - 1e-3
            };
            if !kept(0) || !kept(1) {
                return None;
            }
        }
    }
    // seams and end edges, shortened (or taken on)
    let mut cuts: Vec<(Arc<Edge>, Arc<Edge>)> = Vec::new();
    let mut gone: Vec<Arc<Edge>> = Vec::new();
    for (j, here) in others.iter().enumerate() {
        // where a face goes on round the end's corner (the slab about the foot of a tower) its
        // edge with the end face lies the other way, and is taken on to the contact
        let longer = third[j].is_some();
        for (e, role) in here {
            let (v, to) = (vert[j].v, pts[j][*role]);
            // (one between both ends of the chain is changed at each)
            let known = cuts.iter().position(|(old, _)| Arc::ptr_eq(old, e));
            let now = known.map_or(e, |k| &cuts[k].1);
            if (far_end(now, v) - to).length() < 10.0 * tol {
                // (nothing is left of it)
                if let Some(k) = known {
                    cuts.remove(k);
                }
                gone.push(e.clone());
                continue;
            }
            let new = trimmed(now, v, to, longer, tol)?;
            match known {
                Some(k) => cuts[k].1 = new,
                None => cuts.push((e.clone(), new)),
            }
        }
    }

    for Mitre { third, rest, .. } in &mitres {
        if cuts.iter().any(|(old, _)| Arc::ptr_eq(old, third)) {
            // (one between two of its vertices)
            return None;
        }
        match rest {
            Some(rest) => cuts.push((third.clone(), rest.clone())),
            None => gone.push(third.clone()),
        }
    }
    for (e, rest) in under.iter().flatten().flat_map(|u| &u.cuts) {
        if cuts.iter().any(|(old, _)| Arc::ptr_eq(old, e)) {
            // (one between both ends)
            return None;
        }
        match rest {
            Some(rest) => cuts.push((e.clone(), rest.clone())),
            None => gone.push(e.clone()),
        }
    }

    // the contact curves on both faces, along the travel
    let mut contact: [Vec<Option<Arc<Edge>>>; 2] = [Vec::new(), Vec::new()];
    for k in 0..m {
        for (i, side) in contact.iter_mut().enumerate() {
            if tip[k][i].is_some() {
                side.push(None);
                continue;
            }
            let (a, b) = (pts[from[k]][i], pts[to[k]][i]);
            let e = match pc.arc(k) {
                None => Edge::new(Curve::Line { o: a, dir: b - a }, a, b, true),
                Some((centre, radius, sense, _)) => {
                    let o = centre + pc.normal * p[i][1];
                    let rho = radius - sense * p[i][0];
                    if rho < 1e-6 * diag {
                        return None;
                    }
                    let frame = Frame::new(o, pc.normal * sense, a - o);
                    Edge::new(Curve::Circle { frame, radius: rho }, a, b, true)
                }
            };
            side.push(Some(Arc::new(e)));
        }
    }
    // (nor may two of them cross: one stretch of the chain too close to another)
    if contacts_cross(pc, &contact, 1e-3 * reach.min(diag), tol) {
        return None;
    }
    // the sections where the pieces meet and the ends close, from face 0 to face 1
    let mut junction: Vec<Vec<Arc<Edge>>> = Vec::with_capacity(count);
    for j in 0..count {
        if let Some(end) = &under[j] {
            junction.push(end.pieces.iter().map(|(_, e)| e.clone()).collect());
            continue;
        }
        if let Some(mitre) = meets(j) {
            junction.push(vec![mitre.curve.clone()]);
            continue;
        }
        let [a, b, centre] = pts[j];
        let e = if chamfer {
            Edge::new(Curve::Line { o: a, dir: b - a }, a, b, true)
        } else if let Some(n) = slant[j] {
            // a slanted end cuts the fillet's cylinder in an ellipse
            let t = vert[j].t;
            let along = unit(t - n * n.dot(t));
            let z = unit((a - centre).cross(b - centre));
            let frame = Frame::new(centre, z, along);
            let ellipse = Curve::Ellipse {
                frame,
                a: size / n.dot(t).abs(),
                b: size,
            };
            Edge::new(ellipse, a, b, true)
        } else {
            let z = unit((a - centre).cross(b - centre));
            let frame = Frame::new(centre, z, a - centre);
            Edge::new(
                Curve::Circle {
                    frame,
                    radius: size,
                },
                a,
                b,
                true,
            )
        };
        junction.push(vec![Arc::new(e)]);
    }
    // (beside an arc that runs out: its own section up to the point, and on along the mitre)
    for x in &spent {
        let [before, after] = x.between;
        for (own, beside) in [(from[x.arc], to[before]), (to[x.arc], from[after])] {
            let own = junction[own].clone();
            let mitre = vec![x.mitre.clone()];
            junction[beside] = match x.side {
                1 => [own, mitre].concat(),
                _ => [mitre, own].concat(),
            };
        }
    }

    // the faces in role 0 must all run along the travel, or all against it
    let along = pc.roles[0][0].1 == pc.forward[0];
    if (0..m).any(|k| (pc.roles[k][0].1 == pc.forward[k]) != along) {
        return None;
    }
    // the fillet must fit inside both faces: their other edges stay clear of it
    let fine = 1e-3 * reach.min(diag);
    let chain_pts: Vec<Vec3> = pc.edges.iter().flat_map(|e| e.polyline(fine)).collect();
    // (and out to a mitre, where it tapers to a point: how far it reaches beside each place)
    let mut tips: Vec<([Vec3; 1], f64)> = Vec::new();
    for (mitre, &[_, k]) in mitres.iter().zip(&corners) {
        let v = vert[from[k]].v;
        for s in (1..=8).map(|i| i as f64 / 8.0) {
            let far = [mitre.curve.start, mitre.curve.end];
            tips.extend(far.map(|q| ([v + (q - v) * s], (1.02 - s) * 1.05 * reach)));
        }
    }
    for x in &spent {
        let (centre, radius, _, mid) = pc.arc(x.arc)?;
        let v = centre + mid * radius;
        let way = |s: f64| ([v + (x.end - v) * s], (1.02 - s) * 1.05 * reach);
        tips.extend((1..=8).map(|i| way(i as f64 / 8.0)));
    }
    // (at an end where the border stays short of the edge's own, past a corner that turns in, it
    // reaches nothing that lies beyond that end)
    let mut short: Vec<(usize, Vec3, Vec3)> = Vec::new();
    for (j, x) in vert.iter().enumerate().filter(|(_, x)| x.is_end()) {
        let (k, out) = (x.edge()?, x.out());
        for (role, q) in pc.roles[k].iter().zip(&pts[j]) {
            let to = *q - x.v;
            if pc.arc(k).is_none() && to.dot(out) < tol && to.length() > tol {
                // (it ends along the line from the edge's end to the border's)
                let across = out - to * (to.dot(out) / to.dot(to));
                short.extend([(role.0, x.v, out), (role.0, x.v, across)]);
            }
        }
    }
    let beside = under.iter().flatten().filter_map(|u| u.beside.as_ref());
    let mut uses_up = false;
    let mut faces_seen = chain_faces.clone();
    faces_seen.sort_unstable();
    faces_seen.dedup();
    for &f in &faces_seen {
        for l in &part.faces[f].loops {
            for ce in &l.coedges {
                let e = &ce.edge;
                if pc.edges.iter().any(|x| Arc::ptr_eq(x, e))
                    || cuts.iter().any(|(x, _)| Arc::ptr_eq(x, e))
                    || gone.iter().any(|x| Arc::ptr_eq(x, e))
                    || beside.clone().any(|x| Arc::ptr_eq(x, e))
                {
                    continue;
                }
                // (one the contact lies along: nothing is left of the face between the two)
                let touched = (contact.iter().enumerate()).any(|(i, side)| {
                    let own = |k: usize| pc.roles[k][i].0 == f;
                    let own = (side.iter().enumerate()).filter(|(k, _)| own(*k));
                    let mut own = own.filter_map(|(_, c)| c.as_ref());
                    own.any(|c| super::used_up::lies_along(c, e, tol))
                });
                if touched {
                    if nearest(e, &pc.edges, fine) < reach - 3.0 * fine {
                        return None;
                    }
                    uses_up = true;
                    continue;
                }
                let ends = short.iter().filter(|s| s.0 == f);
                let line = ends.fold(e.polyline(fine), |line, (_, v, out)| up_to(&line, *v, *out));
                if gap(&line, &chain_pts) < 1.05 * reach
                    || tips.iter().any(|(p, by)| gap(&line, p) < *by)
                {
                    return None;
                }
            }
        }
    }

    // and what it takes off past an end holds nothing else
    for (j, end) in under.iter().enumerate() {
        let Some(end) = end else {
            continue;
        };
        let (v, t, out) = (vert[j].v, vert[j].t, vert[j].out());
        let [a, b, centre] = sec[j];
        let inward = t.cross(b - a);
        let inward = unit(inward * inward.dot(centre - v).signum());
        let last = vert[j].edge()?;
        let own = pc.roles[last].map(|r| r.0);
        let near: Vec<usize> = own
            .into_iter()
            .chain(end.pieces.iter().map(|p| p.0))
            .collect();
        for ce in near
            .iter()
            .flat_map(|&f| &part.faces[f].loops)
            .flat_map(|l| &l.coedges)
        {
            let e = &ce.edge;
            if Arc::ptr_eq(&pc.edges[last], e) || end.cuts.iter().any(|(x, _)| Arc::ptr_eq(x, e)) {
                continue;
            }
            let within = |p: &Vec3| {
                let h = (*p - v).dot(out);
                h > tol && h < end.height + tol && (*p - a).dot(inward) < -10.0 * tol
            };
            if e.polyline(fine).iter().any(within) {
                return None;
            }
        }
    }

    let mut out = part.clone();
    // 1. the shortened seams and end edges wherever they occur
    for f in &mut out.faces {
        for l in &mut f.loops {
            l.coedges
                .retain(|ce| !gone.iter().any(|x| Arc::ptr_eq(x, &ce.edge)));
            for ce in &mut l.coedges {
                if let Some((_, new)) = cuts.iter().find(|(old, _)| Arc::ptr_eq(old, &ce.edge)) {
                    ce.edge = new.clone();
                }
            }
        }
    }
    // 2. both faces of every edge switch to their contact curves
    for k in 0..m {
        for (i, side) in contact.iter().enumerate() {
            for l in &mut out.faces[pc.roles[k][i].0].loops {
                let Some(new) = &side[k] else {
                    l.coedges.retain(|ce| !Arc::ptr_eq(&ce.edge, &pc.edges[k]));
                    continue;
                };
                for ce in &mut l.coedges {
                    if Arc::ptr_eq(&ce.edge, &pc.edges[k]) {
                        *ce = co(new, ce.forward == pc.forward[k]);
                    }
                }
            }
        }
    }
    // (and the face two edges share at a corner to the lines in which arcs go on to the mitre)
    let mut goes_on: Vec<(usize, Arc<Edge>)> = Vec::new();
    for (mitre, &[k, next]) in mitres.iter().zip(&corners) {
        let Some(i) = mitre.straight_on else {
            continue;
        };
        let far = [mitre.curve.start, mitre.curve.end][i];
        let mut lines = Vec::new();
        for (j, a, b) in [
            (to[k], pts[to[k]][i], far),
            (from[next], far, pts[from[next]][i]),
        ] {
            if meets(j).is_none() {
                let line = Curve::Line { o: a, dir: b - a };
                lines.push((j, Arc::new(Edge::new(line, a, b, true))));
            }
        }
        let last = contact[i][k].as_ref()?;
        let whole = |l: &&mut Loop| l.coedges.iter().any(|ce| Arc::ptr_eq(&ce.edge, last));
        let l = out.faces[pc.roles[k][i].0].loops.iter_mut().find(whole)?;
        let at = l
            .coedges
            .iter()
            .position(|ce| Arc::ptr_eq(&ce.edge, last))?;
        let edges = lines.iter().map(|(_, e)| e);
        match l.coedges[at].forward {
            true => drop(l.coedges.splice(at + 1..at + 1, edges.map(|e| co(e, true)))),
            false => drop(l.coedges.splice(at..at, edges.rev().map(|e| co(e, false)))),
        }
        goes_on.extend(lines);
    }
    // 3. an end face loses its corner to the end section, used against the fillet's sense
    for (j, sections) in junction.iter().enumerate() {
        let want = if vert[j].prev.is_none() {
            !along
        } else {
            along
        };
        let faces: Vec<usize> = match (&under[j], third[j]) {
            (Some(end), _) => end.pieces.iter().map(|p| p.0).collect(),
            (None, Some(f)) => vec![f],
            (None, None) => continue,
        };
        for (f, section) in faces.into_iter().zip(sections) {
            let (p0, p1) = (section.start, section.end);
            let mut done = false;
            for l in &mut out.faces[f].loops {
                let n = l.coedges.len();
                for i in 0..n {
                    let a = &l.coedges[i];
                    let tail = if a.forward { a.edge.end } else { a.edge.start };
                    let b = &l.coedges[(i + 1) % n];
                    let head = if b.forward { b.edge.start } else { b.edge.end };
                    let forward = (tail - p0).length() < tol && (head - p1).length() < tol;
                    let backward = (tail - p1).length() < tol && (head - p0).length() < tol;
                    if forward || backward {
                        if forward != want {
                            return None;
                        }
                        l.coedges.insert(i + 1, co(section, forward));
                        done = true;
                        break;
                    }
                }
                if done {
                    break;
                }
            }
            if !done {
                return None;
            }
        }
    }
    // 4. the fillet: one face per edge between its contact curves and end sections
    let made = |surface: Surface, [a, b, centre]: [Vec3; 3], corner: Vec3, contact, ends| -> Face {
        // outward at the middle of the start section: away from the material
        let (mid, out_dir) = if chamfer {
            let mid = (a + b) * 0.5;
            (mid, corner - mid)
        } else {
            let mid = centre + unit(unit(a - centre) + unit(b - centre)) * size;
            (mid, mid - centre)
        };
        let (u, v) = surface.inverse(mid, None);
        let same_sense = (surface.normal(u, v).dot(out_dir) > 0.0) == pc.convex;
        let [q0, q1]: [Option<&Arc<Edge>>; 2] = contact;
        let [j0, j1]: [&[Arc<Edge>]; 2] = ends;
        let there = |j: &[Arc<Edge>]| -> Vec<CoEdge> { j.iter().map(|e| co(e, true)).collect() };
        let back = |j: &[Arc<Edge>]| j.iter().rev().map(|e| co(e, false)).collect();
        let (first, second): (_, Vec<CoEdge>) = match along {
            true => (there(j0), back(j1)),
            false => (there(j1), back(j0)),
        };
        let coedges = (q0.map(|q| co(q, !along)).into_iter())
            .chain(first)
            .chain(q1.map(|q| co(q, along)))
            .chain(second)
            .collect();
        Face {
            surface,
            same_sense,
            loops: vec![Loop { coedges }],
        }
    };
    let straight = |[a, b, centre]: [Vec3; 3], t: Vec3| match chamfer {
        true => Surface::Plane(Frame::new(a, t.cross(b - a), t)),
        false => Surface::Cylinder {
            frame: Frame::new(centre, t, pc.normal.cross(t)),
            radius: size,
        },
    };
    for k in 0..m {
        let (_, _, ts, _) = pc.ends(k);
        let surface = match pc.arc(k) {
            // (its poles aside, square to the arc's middle)
            Some((_, _, _, mid))
                if !chamfer && narrow(k).is_none() && tip[k].iter().any(|t| t.is_some()) =>
            {
                let o = sec[from[k]][2];
                if (sec[to[k]][2] - o).length() > tol {
                    return None;
                }
                Surface::Sphere {
                    frame: Frame::new(o, pc.normal.cross(mid), mid),
                    radius: size,
                }
            }
            Some((centre, _, _, mid)) => {
                // (a line from its wide end, which tells the cone)
                let [a, b, o] = sec[from[k]];
                let line = match (&junction[from[k]][0].curve, tip[k][0]) {
                    // (where it starts in a corner, the section square to it)
                    _ if meets(from[k]).is_some()
                        || vert[from[k]].spent.is_some() && narrow(k).is_none() =>
                    {
                        square_section([a, b, o], size, chamfer)
                    }
                    (Curve::Line { dir, .. }, Some(_)) => Curve::Line { o: b, dir: -*dir },
                    (curve, _) => curve.clone(),
                };
                // (what lies across the axis from the tube's middle is on the other side of it)
                let across = !chamfer && narrow(k).is_some();
                let mid = if across { -mid } else { mid };
                crate::sweep::revolved(&line, centre, pc.normal, mid)
            }
            None => straight(sec[from[k]], ts),
        };
        let contacts = [contact[0][k].as_ref(), contact[1][k].as_ref()];
        let ends = [&junction[from[k]][..], &junction[to[k]][..]];
        let start = &vert[from[k]];
        out.faces
            .push(made(surface, sec[from[k]], start.v, contacts, ends));
    }
    // (and one for each arc that goes on straight to the mitre)
    for (j, line) in &goes_on {
        let x = &vert[*j];
        let mitre = &mitres[x.corner?];
        let curve = std::slice::from_ref(&mitre.curve);
        let contacts = [0, 1].map(|i| (mitre.straight_on == Some(i)).then_some(line));
        let ends = match x.next {
            Some(_) => [curve, &junction[*j][..]],
            None => [&junction[*j][..], curve],
        };
        out.faces
            .push(made(straight(sec[*j], x.t), sec[*j], x.v, contacts, ends));
    }
    // 5. where nothing is left of a face between the contact and another edge of it
    let (out, met) = super::used_up::without_used_up(part, out)?;
    (met || !uses_up).then_some(())?;
    rim_result_is_sound(&out).then_some(out)
}

/// [`chain_direct`] for the edge `edge` alone: a line or an arc between its two faces, ending on
/// planes, or (`alone`, not one of a chain's rounded one by one) under an earlier round.
pub(super) fn edge_direct(
    part: &Part,
    edge: usize,
    size: f64,
    chamfer: bool,
    alone: bool,
) -> Option<Part> {
    if edge >= part.edges().len() || !(size > 0.0 && size.is_finite()) {
        return None;
    }
    chain_direct(part, &plane_chain(part, &[edge])?, size, chamfer, alone)
}

/// The edges `own` in order along the line they make (its index in `own` for each): `None` where
/// they do not all hang together so, or three of them meet.
pub(super) fn in_a_line(edges: &[Arc<Edge>], own: &[usize], tol: f64) -> Option<Vec<usize>> {
    let ends = |i: usize| [edges[i].start, edges[i].end];
    let at = |i: usize, v: Vec3| ends(i).iter().any(|w| (*w - v).length() < tol);
    let here = |v: Vec3| -> Vec<usize> { own.iter().copied().filter(|&i| at(i, v)).collect() };
    let open = |i: usize| ends(i).into_iter().find(|&v| here(v).len() == 1);
    // (from an end, where it has one)
    let first = own.iter().copied().find(|&i| open(i).is_some());
    let first = first.or(own.first().copied())?;
    let from = open(first).unwrap_or(edges[first].start);
    let (mut line, mut v) = (vec![first], from);
    loop {
        let i = *line.last()?;
        v = ends(i).into_iter().find(|w| (*w - v).length() >= tol)?;
        match here(v)[..] {
            [_] => break,
            [a, b] => {
                let next = if a == i { b } else { a };
                if next == first {
                    break;
                }
                line.push(next);
            }
            _ => return None,
        }
    }
    (line.len() == own.len()).then_some(line)
}

/// The edges `own` of `part`, an outline (or a stretch of one) in one plane that turns in
/// corners, rounded or bevelled in one piece, with mitres in those corners: see
/// [`chain_direct`]. `None` for any others.
pub(super) fn outline(part: &Part, own: &[usize], size: f64, chamfer: bool) -> Option<Part> {
    if own.len() < 2 || !(size > 0.0 && size.is_finite()) {
        return None;
    }
    let line = in_a_line(&part.edges(), own, 1e-6 * diag_of(part))?;
    let pc = plane_chain(part, &line)?;
    let out = chain_direct(part, &pc, size, chamfer, true)?;
    super::made_by("an outline's edit");
    Some(out)
}

/// The edges `own` of `part`, a line of them in one plane that may turn in corners, bevelled
/// with a chamfer not alike on both faces, whose shares `legs` tells at an edge.
pub(super) fn uneven_line(
    part: &Part,
    own: &[Arc<Edge>],
    size: f64,
    legs: &dyn Fn(&Part, &Arc<Edge>) -> Option<Legs>,
) -> Option<Part> {
    let healed = merged_planes(part, own);
    let (healed, own) = joined_stretches(&healed, own).unwrap_or((healed, own.to_vec()));
    let all = healed.edges();
    let place = |e: &Arc<Edge>| all.iter().position(|x| Arc::ptr_eq(x, e));
    let at = own.iter().map(place).collect::<Option<Vec<usize>>>()?;
    let line = match at[..] {
        [_] => at,
        _ => in_a_line(&all, &at, 1e-6 * diag_of(part))?,
    };
    let mut pc = plane_chain(&healed, &line)?;
    pc.legs = Some(legs(&healed, &all[line[0]])?);
    if let Some(made) = chain_direct(&healed, &pc, size, true, true) {
        super::made_by("an uneven chamfer's edit");
        return Some(made);
    }
    // (one sweep along edges that run on smoothly)
    if line.len() < 2 || tangent_chain(&healed, line[0]).len() < line.len() {
        return None;
    }
    let of = |e: &Arc<Edge>| legs(&healed, e);
    super::free::serves(&healed, &pc.edges, size, true, &of).ok()?;
    [1.0, 0.4, 2.0].into_iter().find_map(|factor| {
        let cutter = chain_cutter(&healed, &pc, size, true, factor).ok()??;
        let op = match cutter.add {
            true => BoolOp::Union,
            false => BoolOp::Subtract,
        };
        let made = boolean(&healed, &cutter.part, op).ok();
        super::made_by("an uneven chamfer's sweep");
        made.filter(rim_result_is_sound)
    })
}

/// Those of the edges `picked` (each with the edges that run on smoothly from it) that make
/// outlines turning in corners, done as [`outline`] does them, and the picked ones left over.
pub(super) fn outlines(
    part: &Part,
    picked: &[usize],
    size: f64,
    chamfer: bool,
) -> (Part, Vec<usize>) {
    let all = part.edges();
    let tol = 1e-6 * diag_of(part);
    let meet = |a: &Edge, b: &Edge| {
        let near = |v: Vec3| (b.start - v).length() < tol || (b.end - v).length() < tol;
        near(a.start) || near(a.end)
    };
    let mut groups: Vec<Vec<usize>> = Vec::new();
    for &i in picked {
        let mut own = tangent_chain(part, i);
        let (with, others): (Vec<_>, Vec<_>) = groups.into_iter().partition(|g| {
            let mut pairs = g.iter().flat_map(|&a| own.iter().map(move |&b| (a, b)));
            pairs.any(|(a, b)| a == b || meet(&all[a], &all[b]))
        });
        own.extend(with.into_iter().flatten());
        own.sort_unstable();
        own.dedup();
        groups = others;
        groups.push(own);
    }
    let (mut out, mut done) = (part.clone(), Vec::new());
    for own in groups {
        if tangent_chain(part, own[0]).len() >= own.len() {
            // (one chain)
            continue;
        }
        let edges: Vec<Arc<Edge>> = own.iter().map(|&i| all[i].clone()).collect();
        let healed = merged_planes(&out, &edges);
        let (healed, edges) = joined_stretches(&healed, &edges).unwrap_or((healed, edges));
        let now = healed.edges();
        let place = |e: &Arc<Edge>| now.iter().position(|x| Arc::ptr_eq(x, e));
        let Some(at) = edges.iter().map(place).collect::<Option<Vec<usize>>>() else {
            continue;
        };
        if let Some(mut made) = outline(&healed, &at, size, chamfer) {
            made.name = part.name.clone();
            made.color = part.color;
            out = made;
            done.extend(own);
        }
    }
    let left = picked.iter().copied().filter(|i| !done.contains(i));
    (out, left.collect())
}

/// The cutter for a [`PlaneChain`]: its section swept along the whole chain, so that the
/// pieces (cylinders along lines, tori around arcs) meet exactly where the edges do. Open ends
/// overhang (removed material) or stay flush (added), as for a single edge.
fn chain_cutter(
    part: &Part,
    pc: &PlaneChain,
    size: f64,
    chamfer: bool,
    leg_factor: f64,
) -> Result<Option<Cutter>, FilletError> {
    let diag = diag_of(part);
    let m = pc.edges.len();
    let lift = |v: [f64; 2]| Vec3::new(v[0], v[1], 0.0);
    let pm = 0.1 * leg_factor * size;
    let profile = planar_section(
        [lift(pc.n[0]), lift(pc.n[1])],
        [lift(pc.u[0]), lift(pc.u[1])],
        pc.convex,
        size,
        chamfer,
        pc.legs,
        pm,
        &|v: Vec3| [v.x, v.y],
    )?;
    // the path in the chain's plane
    let (s0, _, t0, _) = pc.ends(0);
    let plane = Frame::new(s0, pc.normal, t0);
    let flat = |p: Vec3| [(p - s0).dot(plane.x), (p - s0).dot(plane.y)];
    let mut path: Vec<Seg2> = (0..m)
        .map(|k| {
            let (s, e, _, _) = pc.ends(k);
            match pc.arc(k) {
                Some((centre, r, sense, _)) => {
                    let c = flat(centre);
                    let ang = |p: Vec3| {
                        let q = flat(p);
                        (q[1] - c[1]).atan2(q[0] - c[0])
                    };
                    let (a0, ae) = (ang(s), ang(e));
                    let a1 = if sense > 0.0 {
                        a0 + (ae - a0).rem_euclid(TAU)
                    } else {
                        a0 - (a0 - ae).rem_euclid(TAU)
                    };
                    Seg2::Arc {
                        center: c,
                        r,
                        a0,
                        a1,
                    }
                }
                None => Seg2::Line {
                    a: flat(s),
                    b: flat(e),
                },
            }
        })
        .collect();
    let margin = if pc.convex && !pc.closed { pm } else { 0.0 };
    if margin > 0.0 {
        for (k, back) in [(0, true), (m - 1, false)] {
            path[k] = match path[k] {
                Seg2::Line { a, b } => {
                    let l = (b[0] - a[0]).hypot(b[1] - a[1]).max(1e-300);
                    let d = [(b[0] - a[0]) / l * margin, (b[1] - a[1]) / l * margin];
                    if back {
                        Seg2::Line {
                            a: [a[0] - d[0], a[1] - d[1]],
                            b,
                        }
                    } else {
                        Seg2::Line {
                            a,
                            b: [b[0] + d[0], b[1] + d[1]],
                        }
                    }
                }
                Seg2::Arc { center, r, a0, a1 } => {
                    let da = (a1 - a0).signum() * margin / r;
                    if back {
                        Seg2::Arc {
                            center,
                            r,
                            a0: a0 - da,
                            a1,
                        }
                    } else {
                        Seg2::Arc {
                            center,
                            r,
                            a0,
                            a1: a1 + da,
                        }
                    }
                }
            };
        }
    }
    let Ok(mut cutter) = crate::sweep::sweep(&path, &profile, &plane) else {
        return Ok(None);
    };
    if margin > 0.0 {
        // ends on faces that are not square to the chain: as for a single edge
        let (s, _, ts, _) = pc.ends(0);
        let (_, e, _, te) = pc.ends(m - 1);
        let faces = |k: usize| [pc.roles[k][0].0, pc.roles[k][1].0];
        for (v, outward, faces) in [(s, -ts, faces(0)), (e, te, faces(m - 1))] {
            if let Some(n3) = third_face_normal(part, v, outward, faces) {
                if n3.dot(outward).abs() < 1.0 - 1e-6 && n3.dot(outward) > 1e-6 {
                    cutter = clip_half_space(&cutter, v, n3, margin, diag)?;
                } else if n3.dot(outward) < -1e-6 {
                    cutter = clip_half_space(&cutter, v, n3 * -1.0, 0.0, diag)?;
                }
            }
        }
    }
    Ok(Some(Cutter {
        part: cutter,
        add: !pc.convex,
    }))
}

/// Round or bevel `edge` (index into [`Part::edges`]) together with every edge that runs on
/// smoothly from it ([`tangent_chain`]), all with the same size; see the module docs.
///
/// A chain that cannot be made at this size but can at a smaller one is refused as too
/// large ([`FilletError::BadSize`]), whatever stopped it (a ball that does not fit a narrow
/// tongue or a tight arc fails in many ways). Where that took long to find out, the smaller
/// sizes are not tried and the reason is given as it was.
pub fn fillet_chain(
    part: &Part,
    edge: usize,
    size: f64,
    chamfer: bool,
) -> Result<Part, FilletError> {
    // (the clock only settles how the refusal is worded)
    let started = std::time::Instant::now();
    fillet_chain_or_taper(part, edge, size, chamfer).map_err(|e| {
        let known = matches!(e, FilletError::BadSize);
        let smaller = !known
            && [0.5, 0.2].iter().any(|k| {
                started.elapsed().as_secs_f64() < 2.0
                    && fillet_chain_or_taper(part, edge, size * k, chamfer).is_ok()
            });
        if smaller {
            FilletError::BadSize
        } else {
            e
        }
    })
}

/// [`fillet_chain_at`]; a chamfer that cannot be as wide up to an end where one of the faces
/// runs into a cusp, or the edge on between other faces, tapers off there.
fn fillet_chain_or_taper(
    part: &Part,
    edge: usize,
    size: f64,
    chamfer: bool,
) -> Result<Part, FilletError> {
    fillet_chain_at(part, edge, size, chamfer).or_else(|e| {
        if chamfer && size > 0.0 && size.is_finite() {
            let circled = crate::circles::exact_circles(part);
            let part = circled.as_ref().unwrap_or(part);
            let chain = tangent_chain(part, edge);
            if let Some(out) = rolled(part, &chain, size, Across::ChamferTapering) {
                super::made_by("a chain's strips, tapering off");
                return Ok(out);
            }
        }
        if !chamfer {
            if let Some(mut out) = super::direct_free::linked(part, &[edge], size) {
                super::made_by("a chain's links");
                out.name = part.name.clone();
                out.color = part.color;
                return Ok(out);
            }
        }
        Err(e)
    })
}

/// [`fillet_chain`] at this size alone.
fn fillet_chain_at(
    part: &Part,
    edge: usize,
    size: f64,
    chamfer: bool,
) -> Result<Part, FilletError> {
    if size <= 0.0 || !size.is_finite() {
        return Err(FilletError::BadSize);
    }
    // flat faces and circles written as NURBS made planes and circles again (edge indices stay)
    let planed = crate::circles::exact_planes(part);
    let part = planed.as_ref().unwrap_or(part);
    let circled = crate::circles::exact_circles(part);
    let part = circled.as_ref().unwrap_or(part);
    let chain = tangent_chain(part, edge);
    // run on across small kinks (where the chain could not end): one family of rolling balls
    // along it all, crossing each kink at the ball on the seam between the two faces there
    // (on the walls' bisector: off the exact mitre by the ball's size times an eighth of the
    // kink's square)
    let kinked = fillet_chain_edges(part, edge);
    if kinked.len() > chain.len() && !chamfer {
        if let Some(out) = rolled(part, &kinked, size, Across::Round) {
            return Ok(out);
        }
    }
    if chain.len() < 2 {
        return fillet_edge(part, edge, size, chamfer);
    }
    // whole faces along the chain (its edges stay the same objects)
    let picked: Vec<Arc<Edge>> = {
        let edges = part.edges();
        chain.iter().map(|&i| edges[i].clone()).collect()
    };
    let healed = merged_planes(part, &picked);
    let found: Option<Vec<usize>> = {
        let edges = healed.edges();
        picked
            .iter()
            .map(|e| edges.iter().position(|h| Arc::ptr_eq(h, e)))
            .collect()
    };
    let (part, chain) = match found {
        Some(chain) => (&healed, chain),
        None => (part, chain),
    };
    // stretches of one line or circle as one edge: what is known of a lone edge serves them
    let stretched = {
        let all = part.edges();
        let picked: Vec<Arc<Edge>> = chain.iter().map(|&i| all[i].clone()).collect();
        joined_stretches(part, &picked)
    };
    let stretched = stretched.and_then(|(p, picked)| {
        let all = p.edges();
        let at = |e: &Arc<Edge>| all.iter().position(|h| Arc::ptr_eq(h, e));
        let chain: Option<Vec<usize>> = picked.iter().map(at).collect();
        Some((p, chain?))
    });
    let (part, chain) = match &stretched {
        Some((p, chain)) => (p, chain.clone()),
        None => (part, chain),
    };
    if let [only] = chain[..] {
        return fillet_edge(part, only, size, chamfer);
    }
    let named = |mut out: Part| {
        out.name = part.name.clone();
        out.color = part.color;
        out
    };
    let mut last = None;
    let planar = plane_chain(part, &chain);
    if let Some(pc) = &planar {
        if let Some(out) = chain_direct(part, pc, size, chamfer, true) {
            super::made_by("a flat chain's edit");
            return Ok(named(out));
        }
        if pc.too_tight(size, chamfer, 1e-7 * diag_of(part)) {
            return Err(FilletError::BadSize);
        }
    }
    // between curved faces, or where the direct edit cannot be made: one family of rolling balls
    // along the whole chain, edited into the B-Rep — exact, so before a cutter (whose boolean
    // rebuilds every face of the part from its mesh)
    let all = part.edges();
    let edges: Vec<Arc<Edge>> = chain.iter().map(|&i| all[i].clone()).collect();
    let strips = match travel(&all, &chain, 1e-6 * diag_of(part)) {
        Some((forward, closed)) => {
            let across = match chamfer {
                true => Across::Chamfer,
                false => Across::Round,
            };
            super::free::chain_free_fillet(part, &edges, &forward, closed, size, across)?
        }
        None => None,
    };
    if let Some(out) = strips.and_then(|s| super::used_up::settled(part, s)) {
        // (where the chain comes back to a sharp corner its two ends cross, which one family of
        // strips tells only so well)
        let off = super::direct_free::strayed(part, &out);
        if super::trace() {
            eprintln!(
                "fillet: strips' edges off their faces by {:.1e} of the size",
                off / size
            );
        }
        if off > 1e-3 * size && !chamfer {
            if let Some(better) = super::direct_free::linked(part, &chain, size) {
                super::made_by("a chain's links");
                return Ok(named(better));
            }
        }
        super::made_by("a chain's strips");
        return Ok(named(out));
    }
    // (the links of any other chain are looked at one by one)
    let cutter = planar.as_ref().map(|pc| {
        let serves = super::free::cutter_serves(part, &pc.edges, size, chamfer);
        serves.map(|()| pc)
    });
    if let Some(Err(FilletError::BadSize)) = cutter {
        return Err(FilletError::BadSize);
    }
    if let Some(Ok(pc)) = cutter {
        let mut effort = 0.0;
        for factor in [1.0, 0.4, 2.0, 0.15, 3.5] {
            // a failing boolean on a heavy part is slow: do not multiply the wait
            if effort > 2500.0 {
                break;
            }
            let Some(cutter) = chain_cutter(part, pc, size, chamfer, factor)? else {
                break;
            };
            let op = if cutter.add {
                BoolOp::Union
            } else {
                BoolOp::Subtract
            };
            match boolean_told(part, &cutter.part, op, &mut effort) {
                Ok(out)
                    if rim_result_is_sound(&out)
                        && super::free::cutter_served(part, &out, &pc.edges, size, chamfer) =>
                {
                    super::made_by("a chain's cutter");
                    return Ok(named(out));
                }
                Ok(_) => last = Some(FilletError::Degenerate),
                Err(e) => last = Some(FilletError::Boolean(e)),
            }
        }
    }
    // edge after edge, each found again by its middle (its neighbours trim only its ends)
    let diag = diag_of(part);
    let edges = part.edges();
    let marks: Vec<(Vec3, Vec3)> = chain
        .iter()
        .map(|&i| edge_middle(&edges[i], 1e-4 * diag))
        .collect();
    let mut cur = part.clone();
    for (p, d) in marks {
        let found = edge_through(&cur, p, d).ok_or(FilletError::NoSuchEdge);
        match found.and_then(|i| super::fillet_chain_link(&cur, i, size, chamfer)) {
            Ok(next) => cur = next,
            Err(e) => return Err(last.unwrap_or(e)),
        }
    }
    let own: Vec<Arc<Edge>> = chain.iter().map(|&i| edges[i].clone()).collect();
    if rim_result_is_sound(&cur) && (own.len() < 2 || super::free::one_way(part, &cur, &own, size))
    {
        Ok(cur)
    } else {
        Err(last.unwrap_or(FilletError::Degenerate))
    }
}

/// `chain` (in order) rounded by one family of rolling balls (or chamfered by such strips), its
/// planar faces merged first; `None` where that cannot be made or is not a sound solid.
pub(super) fn rolled(part: &Part, chain: &[usize], size: f64, across: Across) -> Option<Part> {
    let picked: Vec<Arc<Edge>> = {
        let edges = part.edges();
        chain.iter().map(|&i| edges[i].clone()).collect()
    };
    let healed = merged_planes(part, &picked);
    let all = healed.edges();
    let chain: Vec<usize> = picked
        .iter()
        .map(|e| all.iter().position(|h| Arc::ptr_eq(h, e)))
        .collect::<Option<_>>()?;
    let (forward, closed) = travel(&all, &chain, 1e-6 * diag_of(&healed))?;
    let mut out =
        super::free::chain_free_fillet(&healed, &picked, &forward, closed, size, across).ok()??;
    out.name = part.name.clone();
    out.color = part.color;
    rim_result_is_sound(&out).then_some(out)
}

/// [`fillet_chain`] for an edge given by reference.
pub fn fillet_ref_chain(
    part: &Part,
    edge: &EdgeRef,
    size: f64,
    chamfer: bool,
) -> Result<Part, FilletError> {
    let index = edge.resolve(part).ok_or(FilletError::NoSuchEdge)?;
    fillet_chain(part, index, size, chamfer)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::boolean::boolean;
    use crate::primitives::box_part;
    use crate::profile::{extrude, Loop2, Profile, Seg2};
    use crate::tess::tessellate_part;
    use crate::xform::Xform;

    /// Spandrel area of a unit quarter round, and how far its centroid lies from the edge.
    const K: f64 = 1.0 - PI / 4.0;
    const XBAR: f64 = (10.0 - 3.0 * PI) / (3.0 * (4.0 - PI));

    /// A boolean that leaves the cut out for some of the way is told from one that made it.
    #[test]
    fn a_cut_that_was_not_made_is_noticed() {
        let block = box_part(20.0, 10.0, 6.0);
        let top = edge_where(&block, |p| p.y < 1e-9 && p.z > 5.9);
        let edge = [block.edges()[top].clone()];
        let served = |p: &Part, size: f64, chamfer: bool| {
            super::super::free::cutter_served(&block, p, &edge, size, chamfer)
        };
        for chamfer in [false, true] {
            let whole = fillet_edge(&block, top, 1.0, chamfer).unwrap();
            assert!(served(&whole, 1.0, chamfer));
            assert!(!served(&block, 1.0, chamfer));
            // (cut along the first 12 of 20 only)
            let rest = box_part(8.0, 10.0, 6.0)
                .transformed(&Xform::translation(Vec3::new(12.0, 0.0, 0.0)));
            let half = boolean(&whole, &rest, BoolOp::Union).unwrap();
            assert!(!served(&half, 1.0, chamfer));
        }
    }

    /// A cut that also leaves material where there was none is told from one that does not.
    #[test]
    fn a_flap_beside_a_cut_is_noticed() {
        let block = box_part(20.0, 10.0, 6.0);
        let top = edge_where(&block, |p| p.y < 1e-9 && p.z > 5.9);
        let edge = [block.edges()[top].clone()];
        let one_way = |p: &Part| super::super::free::one_way(&block, p, &edge, 1.0);
        for chamfer in [false, true] {
            let cut = fillet_edge(&block, top, 1.0, chamfer).unwrap();
            assert!(one_way(&cut));
            let flap = box_part(1.0, 0.2, 1.0)
                .transformed(&Xform::translation(Vec3::new(15.0, -0.15, 3.9)));
            let wrong = boolean(&cut, &flap, BoolOp::Union).unwrap();
            assert!(!one_way(&wrong));
        }
    }

    fn edge_where(p: &Part, f: impl Fn(Vec3) -> bool) -> usize {
        p.edges()
            .iter()
            .position(|e| f(e.start) && f(e.end))
            .expect("edge")
    }

    /// Volume, closedness and failed faces of a finely tessellated part.
    fn solid(p: &Part) -> (f64, bool, usize) {
        let (mut m, rep) = tessellate_part(p, &super::super::tests::fine(p));
        let vol = m.signed_volume();
        m.weld(1e-6);
        (vol, m.is_watertight(), rep.failed_faces)
    }

    /// The part with the chain of `edge` rounded, and the volume that adds.
    fn rounded(p: &Part, edge: usize, size: f64, chamfer: bool) -> (Part, f64) {
        let out = fillet_chain(p, edge, size, chamfer).unwrap();
        let (v0, _, _) = solid(p);
        let (v1, closed, failed) = solid(&out);
        assert_eq!(failed, 0);
        assert!(closed, "closed solid");
        (out, v1 - v0)
    }

    fn count(p: &Part, f: impl Fn(&Surface) -> bool) -> usize {
        p.faces.iter().filter(|x| f(&x.surface)).count()
    }

    /// Index in `q` (`p` moved by `x`) of edge `i` of `p`.
    fn only_plain(p: &Part) {
        assert_eq!(count(p, |s| matches!(s, Surface::Nurbs(_))), 0);
    }

    fn only_curves(p: &Part) {
        let chords = |e: &Arc<Edge>| matches!(e.curve, Curve::Polyline(_));
        assert_eq!(p.edges().iter().filter(|e| chords(e)).count(), 0);
    }

    /// Between the points a border is made of, too.
    fn borders_lie_on_their_faces(p: &Part) {
        for f in &p.faces {
            for ce in f.loops.iter().flat_map(|l| &l.coedges) {
                for w in ce.edge.polyline(1e-3).windows(2) {
                    let t = ce.edge.curve.inverse((w[0] + w[1]) * 0.5);
                    let q = ce.edge.curve.point(t);
                    let (u, v) = f.surface.inverse(q, None);
                    let off = (f.surface.point(u, v) - q).length();
                    assert!(off < 1e-5, "{q:?}: {off} off its face");
                }
            }
        }
    }

    fn moved(p: &Part, q: &Part, i: usize, x: &Xform) -> usize {
        let e = &p.edges()[i];
        let (a, b) = (x.point(e.start), x.point(e.end));
        q.edges()
            .iter()
            .position(|e| (e.start - a).length() < 1e-6 && (e.end - b).length() < 1e-6)
            .expect("moved edge")
    }

    /// A shaft (radius 20 along z, 60 long) with a keyway: a slot with round ends 8 wide and
    /// 30 long (with `run_out` it runs out over the shaft's end instead), milled 6 deep from
    /// the side; with `key` a key that size stands on the shaft instead.
    fn keyway(key: bool, run_out: bool) -> Part {
        use crate::primitives::cylinder_part_in;
        let (r, half) = (4.0, 15.0);
        let stadium = Profile {
            outer: Loop2 {
                segs: vec![
                    Seg2::Line {
                        a: [-r, -half],
                        b: [-r, half],
                    },
                    Seg2::Arc {
                        center: [0.0, half],
                        r,
                        a0: PI,
                        a1: 0.0,
                    },
                    Seg2::Line {
                        a: [r, half],
                        b: [r, -half],
                    },
                    Seg2::Arc {
                        center: [0.0, -half],
                        r,
                        a0: 0.0,
                        a1: -PI,
                    },
                ],
            },
            holes: Vec::new(),
        };
        let plane = Frame::new(
            Vec3::new(14.0, 0.0, if run_out { 55.0 } else { 30.0 }),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
        );
        let shaft = cylinder_part_in(Frame::world(), 20.0, 60.0);
        let tool = extrude(&stadium, &plane, if key { 10.0 } else { 20.0 }).unwrap();
        let op = if key { BoolOp::Union } else { BoolOp::Subtract };
        boolean(&shaft, &tool, op).unwrap()
    }

    /// The edge where the keyway meets the shaft at its straight side y = 4 (the boolean puts
    /// its ends on the shaft's triangles, a few hundredths inside).
    fn rim_edge(p: &Part) -> usize {
        edge_where(p, |q| {
            (q.y - 4.0).abs() < 1e-9 && (q.x.hypot(q.y) - 20.0).abs() < 0.1
        })
    }

    /// The largest angle (degrees) between the two faces along the edges of the faces from
    /// `first` on, sampled along them: zero where they meet tangentially. Edges on the plane
    /// `z = end` (where an open chain's strips stop on a face across them) are left out.
    fn largest_kink(p: &Part, first: usize, end: f64) -> f64 {
        let mut worst: f64 = 0.0;
        for fi in first..p.faces.len() {
            for l in &p.faces[fi].loops {
                for ce in &l.coedges {
                    let uses = faces_of(p, &ce.edge);
                    let [(a, _), (b, _)] = uses.as_slice() else {
                        panic!("edge not between two faces");
                    };
                    let pts = ce.edge.polyline(1e-3);
                    if pts.iter().all(|q| (q.z - end).abs() < 1e-6) {
                        continue;
                    }
                    for q in &pts[1..pts.len() - 1] {
                        let d = outward_at(p, *a, *q).dot(outward_at(p, *b, *q));
                        worst = worst.max(d.clamp(-1.0, 1.0).acos().to_degrees());
                    }
                }
            }
        }
        worst
    }

    #[test]
    fn an_edge_runs_on_into_the_crease_of_two_rounds_and_ends_against_two_bevels() {
        // a 20 mm cube whose two bottom edges at the corner x = y = 20 are rounded (r 4) and
        // whose two top edges there are bevelled (3): the upright edge between them starts
        // where the two rounds meet in a crease that fades out on the bottom (both faces give
        // way there to rounds tangent to them), and ends in a vertex of four edges against
        // the two bevels
        let cube = box_part(20.0, 20.0, 20.0);
        let on = |x: Option<f64>, y: Option<f64>, z: Option<f64>| {
            move |p: Vec3| {
                x.is_none_or(|x| (p.x - x).abs() < 1e-9)
                    && y.is_none_or(|y| (p.y - y).abs() < 1e-9)
                    && z.is_none_or(|z| (p.z - z).abs() < 1e-9)
            }
        };
        let mut part = cube;
        for (x, y, z, size, chamfer) in [
            (None, Some(20.0), Some(0.0), 4.0, false),
            (Some(20.0), None, Some(0.0), 4.0, false),
            (None, Some(20.0), Some(20.0), 3.0, true),
            (Some(20.0), None, Some(20.0), 3.0, true),
        ] {
            let i = edge_where(&part, on(x, y, z));
            part = fillet_edge(&part, i, size, chamfer).unwrap();
        }
        let (v0, closed, failed) = solid(&part);
        assert!(closed && failed == 0);
        let upright = part
            .edges()
            .iter()
            .position(|e| {
                on(Some(20.0), Some(20.0), None)(e.start)
                    && on(Some(20.0), Some(20.0), None)(e.end)
                    && (e.start - e.end).length() > 1.0
            })
            .expect("the upright edge");
        // the two rounds meet in a mitre: their crease lies in the plane x = y (in one piece
        // or more, as the exact boolean cuts it)
        let chain = tangent_chain(&part, upright);
        let edges = part.edges();
        assert!(
            chain.len() >= 2 && chain.contains(&upright),
            "the upright edge and the crease below it"
        );
        for &k in &chain {
            let e = &edges[k];
            let (ta, tb) = e.range();
            for i in 0..=4 {
                let p = e.curve.point(ta + (tb - ta) * i as f64 / 4.0);
                assert!(
                    (p.x - p.y).abs() < 1e-6,
                    "chain edge {k} off the mitre plane at {p:?}"
                );
            }
        }
        for r in [0.5, 1.0] {
            let out = fillet_chain(&part, upright, r, false).unwrap();
            let (v, closed, failed) = solid(&out);
            assert!(closed && failed == 0, "r {r}");
            // a strip along each edge of the chain
            assert_eq!(out.faces.len(), part.faces.len() + chain.len(), "r {r}");
            // the upright edge is 13 long between the rounds and the bevels: a quarter round
            // off it, and a little more along the crease and less at the bevelled end
            let line = (1.0 - PI / 4.0) * r * r * 13.0;
            assert!(
                v < v0 && v0 - v > 0.7 * line && v0 - v < 1.6 * line,
                "r {r}: {}",
                v0 - v
            );
        }
    }

    #[test]
    fn a_keyway_rim_is_rounded_in_one_piece() {
        // the rim runs line - curve - line - curve over the shaft: its curves come from the
        // intersection (polylines), found to run on by the crossing of their faces
        for (key, run_out, links, dv) in [
            // removed: about 1.35 mm² of section (the walls meet the shaft at 78.5°) along the
            // straight sides, less on the ends, more on the curved shaft: measured 134.2
            (false, false, 4, -134.2),
            // added in the 101.5° corner where a key stands on the shaft: measured 46.1
            (true, false, 4, 46.1),
            // running out over the shaft's end: one end, two shorter sides, open
            (false, true, 3, -84.2),
        ] {
            let part = keyway(key, run_out);
            let edge = rim_edge(&part);
            let chain = tangent_chain(&part, edge);
            assert_eq!(chain.len(), links, "{chain:?}");
            let (out, added) = rounded(&part, edge, 2.0, false);
            assert!(
                (added - dv).abs() < 0.05 * dv.abs(),
                "key {key} run out {run_out}: volume {added:+.2}, expected {dv:+.1}"
            );
            // one strip of the ball surface per edge of the chain, tangent to the shaft, to the
            // walls and to each other
            assert_eq!(out.faces.len(), part.faces.len() + links);
            let kink = largest_kink(&out, part.faces.len(), 60.0);
            eprintln!(
                "keyway (key {key}, run out {run_out}): {links} strips, volume {added:+.2}, largest kink {kink:.4}°"
            );
            assert!(kink < 1.0, "kink of {kink:.3}° along the fillet");
            // (between a point and the next, too: no chords)
            only_curves(&out);
            borders_lie_on_their_faces(&out);
        }
    }

    #[test]
    fn strips_that_meet_at_a_seam_have_the_ball_there_exactly() {
        // two dimples that run into each other, the edge between them rounded: the rim of both
        // runs over that round. Its strips between the top and the dimples are tori, the one
        // along the round a spline through the ball's true arcs
        let ball = |x: f64, r: f64| {
            let at = Vec3::new(x, 20.0, 20.0);
            crate::primitives::sphere_part(r).transformed(&Xform::translation(at))
        };
        let mut part = box_part(44.0, 40.0, 20.0);
        for b in [ball(18.0, 8.0), ball(28.0, 6.0)] {
            part = crate::boolean(&part, &b, nurbix_mesh::csg::BoolOp::Subtract).unwrap();
        }
        // (the edge the point lies on)
        let at = |p: &Part, q: Vec3| {
            let near = |e: &Arc<Edge>| (e.curve.point(e.curve.inverse(q)) - q).length() < 1e-6;
            p.edges().iter().position(near).expect("edge")
        };
        let down = Vec3::new(24.4, 20.0, 20.0 - 4.8);
        let part = crate::fillet_edge(&part, at(&part, down), 1.0, false).unwrap();
        let rim = at(&part, Vec3::new(10.0, 20.0, 20.0));
        assert_eq!(tangent_chain(&part, rim).len(), 4);
        let (out, change) = rounded(&part, rim, 0.5, false);
        assert!(change < 0.0);
        only_curves(&out);
        borders_lie_on_their_faces(&out);
        let tori = |p: &Part| count(p, |s| matches!(s, Surface::Torus { .. }));
        assert_eq!(tori(&out), tori(&part) + 2);
    }

    fn turn() -> Xform {
        Xform::rotation_about(Vec3::new(1.0, 2.0, 3.0) * (1.0 / 14f64.sqrt()), 0.7)
    }

    /// 20 x 20 x 10 box with its vertical edge at x = 20, y = 0 rounded (R 3), and the edge
    /// along the front of its top: the top outline runs line - arc - line from there.
    fn rounded_box() -> (Part, usize) {
        let b = box_part(20.0, 20.0, 10.0);
        let vertical = edge_where(&b, |p| (p.x - 20.0).abs() < 1e-9 && p.y.abs() < 1e-9);
        let r = crate::fillet::fillet_edge(&b, vertical, 3.0, false).unwrap();
        let top = edge_where(&r, |p| p.y.abs() < 1e-9 && (p.z - 10.0).abs() < 1e-9);
        (r, top)
    }

    #[test]
    fn a_line_arc_line_chain_is_found_and_rounded_together() {
        let (part, top) = rounded_box();
        let chain = tangent_chain(&part, top);
        assert_eq!(chain.len(), 3, "{chain:?}");
        let edges = part.edges();
        let arcs = chain
            .iter()
            .filter(|&&i| matches!(edges[i].curve, Curve::Circle { .. }))
            .count();
        assert_eq!(arcs, 1);
        // the same chain from its middle
        let mut again = tangent_chain(&part, chain[1]);
        again.sort_unstable();
        let mut sorted = chain.clone();
        sorted.sort_unstable();
        assert_eq!(again, sorted);
        // removed: the spandrel along both lines and around the quarter arc (Pappus)
        let want = -K * (2.0 * 17.0 + (3.0 - XBAR) * PI / 2.0);
        let (out, change) = rounded(&part, top, 1.0, false);
        assert!((change - want).abs() < 0.02, "{change} vs {want}");
        // two cylinders and a torus take the three edges' places, nothing else is added
        assert_eq!(out.faces.len(), part.faces.len() + 3);
        assert_eq!(count(&out, |s| matches!(s, Surface::Torus { .. })), 1);
        // the same on a turned copy, and as a bevel (a cone around the arc)
        let x = turn();
        let turned = part.transformed(&x);
        let (out, change) = rounded(&turned, moved(&part, &turned, top, &x), 1.0, false);
        assert!((change - want).abs() < 0.02, "{change} vs {want}");
        assert_eq!(out.faces.len(), part.faces.len() + 3);
        let (out, change) = rounded(&part, top, 1.0, true);
        let want = -0.5 * (34.0 + (3.0 - 1.0 / 3.0) * PI / 2.0);
        assert!((change - want).abs() < 0.02, "{change} vs {want}");
        assert_eq!(count(&out, |s| matches!(s, Surface::Cone { .. })), 1);
        // the swept cutter (the way for ends the B-Rep edit cannot close) cuts the same
        let pc = plane_chain(&part, &chain).unwrap();
        let cutter = chain_cutter(&part, &pc, 1.0, false, 1.0).unwrap().unwrap();
        assert!(!cutter.add);
        let cut = boolean(&part, &cutter.part, BoolOp::Subtract).unwrap();
        let (v0, _, _) = solid(&part);
        let (v1, closed, _) = solid(&cut);
        assert!(closed);
        let want = -K * (2.0 * 17.0 + (3.0 - XBAR) * PI / 2.0);
        assert!((v1 - v0 - want).abs() < 0.03, "{} vs {want}", v1 - v0);
    }

    #[test]
    fn a_sharp_corner_ends_a_chain() {
        let b = box_part(4.0, 4.0, 4.0);
        let e = edge_where(&b, |p| p.y.abs() < 1e-9 && (p.z - 4.0).abs() < 1e-9);
        assert_eq!(tangent_chain(&b, e), vec![e]);
        // a single edge is rounded as such
        let out = fillet_chain(&b, e, 1.0, false).unwrap();
        assert_eq!(out.faces.len(), 7);
    }

    #[test]
    fn outlines_of_a_boss_and_a_pocket_round_exactly() {
        let up = Vec3::new(0.0, 0.0, 1.0);
        let ex = Vec3::new(1.0, 0.0, 0.0);
        // 20 x 12 rounded rectangle (corner radius 3): 40 of straight sides, four quarter arcs
        let rr = Profile::rounded_rectangle(20.0, 12.0, 3.0);
        let plate = box_part(30.0, 24.0, 4.0);
        let boss = extrude(&rr, &Frame::new(Vec3::new(5.0, 6.0, 4.0), up, ex), 6.0).unwrap();
        let bossy = crate::boolean(&plate, &boss, BoolOp::Union).unwrap();
        let block = box_part(30.0, 24.0, 8.0);
        let cut = extrude(&rr, &Frame::new(Vec3::new(5.0, 6.0, 3.0), up, ex), 6.0).unwrap();
        let pocket = crate::boolean(&block, &cut, BoolOp::Subtract).unwrap();
        // an edge on the front side of the outline at height z
        let front = |z: f64| {
            move |p: Vec3| {
                (p.z - z).abs() < 1e-9 && (p.y - 6.0).abs() < 1e-9 && p.x > 7.0 && p.x < 23.0
            }
        };
        let around = |inside: bool| 40.0 + 2.0 * PI * (3.0 + if inside { -XBAR } else { XBAR });
        let cases = [
            (&bossy, 4.0, K * around(false)),
            (&bossy, 10.0, -K * around(true)),
            (&pocket, 8.0, -K * around(false)),
            (&pocket, 3.0, K * around(true)),
        ];
        for (part, z, want) in cases {
            let e = edge_where(part, front(z));
            assert_eq!(tangent_chain(part, e).len(), 8);
            let (out, change) = rounded(part, e, 1.0, false);
            assert!((change - want).abs() < 0.02, "z {z}: {change} vs {want}");
            assert_eq!(out.faces.len(), part.faces.len() + 8, "z {z}");
            assert_eq!(count(&out, |s| matches!(s, Surface::Torus { .. })), 4);
        }
        let top = edge_where(&bossy, front(10.0));
        let (_, change) = rounded(&bossy, top, 1.0, true);
        let want = -0.5 * (40.0 + 2.0 * PI * (3.0 - 1.0 / 3.0));
        assert!((change - want).abs() < 0.02, "{change} vs {want}");
        // a radius over half the corner radius: the tori are spindle tori (only their outer
        // part is used)
        let (out, change) = rounded(&bossy, top, 2.0, false);
        let want = -K * 4.0 * (40.0 + 2.0 * PI * (3.0 - 2.0 * XBAR));
        assert!((change - want).abs() < 0.05, "{change} vs {want}");
        assert_eq!(count(&out, |s| matches!(s, Surface::Torus { .. })), 4);
        // turned out of the axes the result is the same
        let x = turn();
        let turned = bossy.transformed(&x);
        let (out, change) = rounded(&turned, moved(&bossy, &turned, top, &x), 1.0, false);
        assert!((change + K * around(true)).abs() < 0.02, "{change}");
        assert_eq!(out.faces.len(), bossy.faces.len() + 8);
    }

    #[test]
    fn the_top_loop_of_a_slot_is_one_closed_chain() {
        // a slot boss (half circles of radius 3, 10 between their centres) on a plate, turned
        let up = Vec3::new(0.0, 0.0, 1.0);
        let slot = extrude(
            &Profile::slot(16.0, 6.0),
            &Frame::new(Vec3::new(5.0, 6.0, 4.0), up, Vec3::new(1.0, 0.0, 0.0)),
            6.0,
        )
        .unwrap();
        let part = crate::boolean(&box_part(30.0, 24.0, 4.0), &slot, BoolOp::Union).unwrap();
        let x = turn();
        let turned = part.transformed(&x);
        for (z, want) in [
            (10.0, -K * (20.0 + 2.0 * PI * (3.0 - XBAR))),
            (4.0, K * (20.0 + 2.0 * PI * (3.0 + XBAR))),
        ] {
            let e = edge_where(&part, |p| {
                (p.z - z).abs() < 1e-9 && (p.y - 6.0).abs() < 1e-9
            });
            let e = moved(&part, &turned, e, &x);
            let chain = tangent_chain(&turned, e);
            assert_eq!(chain.len(), 4, "{chain:?}");
            let (out, change) = rounded(&turned, e, 1.0, false);
            assert!((change - want).abs() < 0.02, "z {z}: {change} vs {want}");
            // one torus around each half circle
            assert_eq!(out.faces.len(), turned.faces.len() + 4);
            assert_eq!(count(&out, |s| matches!(s, Surface::Torus { .. })), 2);
        }
    }

    #[test]
    fn a_chain_ending_on_a_slanted_face_closes_in_an_ellipse() {
        // the box of `rounded_box` with its left side slanted: (0,0) (20,0) (20,20) (5,20)
        let corners = [[0.0, 0.0], [20.0, 0.0], [20.0, 20.0], [5.0, 20.0]];
        let quad = Profile {
            outer: Loop2 {
                segs: (0..4)
                    .map(|i| Seg2::Line {
                        a: corners[i],
                        b: corners[(i + 1) % 4],
                    })
                    .collect(),
            },
            holes: vec![],
        };
        let wedge = extrude(&quad, &Frame::world(), 10.0).unwrap();
        let v = edge_where(&wedge, |p| (p.x - 20.0).abs() < 1e-9 && p.y.abs() < 1e-9);
        let part = crate::fillet::fillet_edge(&wedge, v, 3.0, false).unwrap();
        let top = edge_where(&part, |p| p.y.abs() < 1e-9 && (p.z - 10.0).abs() < 1e-9);
        // the slanted plane x = y / 4 starts the front fillet a little later on its far side
        let want = -K * (17.0 - XBAR / 4.0 + 17.0 + (3.0 - XBAR) * PI / 2.0);
        let (out, change) = rounded(&part, top, 1.0, false);
        assert!((change - want).abs() < 0.02, "{change} vs {want}");
        assert_eq!(out.faces.len(), part.faces.len() + 3);
        assert!(out
            .edges()
            .iter()
            .any(|e| matches!(e.curve, Curve::Ellipse { .. })));
    }

    #[test]
    fn an_edge_running_into_a_cusp_rounds_down_to_a_point_short_of_it() {
        // a block whose top face ends in a cusp at (2, 0): its far side, a quarter circle,
        // leaves the front edge tangentially there. The front top edge rounds as one strip from
        // the full quarter round at the end plane x = 0 down to nothing where the ball would
        // begin to spill over the circle; from there the edge stays sharp into the cusp
        let profile = Profile {
            outer: Loop2 {
                segs: vec![
                    Seg2::Line {
                        a: [0.0, 0.0],
                        b: [2.0, 0.0],
                    },
                    Seg2::Arc {
                        center: [2.0, 1.0],
                        r: 1.0,
                        a0: -PI / 2.0,
                        a1: -PI,
                    },
                    Seg2::Line {
                        a: [1.0, 1.0],
                        b: [0.0, 1.0],
                    },
                    Seg2::Line {
                        a: [0.0, 1.0],
                        b: [0.0, 0.0],
                    },
                ],
            },
            holes: vec![],
        };
        let block = extrude(&profile, &Frame::world(), 1.0).unwrap();
        let top = edge_where(&block, |p| p.y.abs() < 1e-9 && (p.z - 1.0).abs() < 1e-9);
        let size = 0.2;
        let (out, change) = rounded(&block, top, size, false);
        assert_eq!(out.faces.len(), block.faces.len() + 1);
        // less than the full round all along, more than its first fifth
        let full = K * size * size * 2.0;
        assert!(change < -0.2 * full && change > -full, "{change} vs {full}");
        let strip = out.faces.last().unwrap();
        let cusp = Vec3::new(2.0, 0.0, 1.0);
        let rest = out
            .edges()
            .into_iter()
            .find(|e| {
                matches!(e.curve, Curve::Line { .. })
                    && (e.start - cusp).length().min((e.end - cusp).length()) < 1e-9
                    && (e.start.y.abs() + e.end.y.abs()) < 1e-9
                    && ((e.start.z - 1.0).abs() + (e.end.z - 1.0).abs()) < 1e-9
            })
            .expect("sharp rest of the edge");
        let point = if (rest.start - cusp).length() < 1e-9 {
            rest.end
        } else {
            rest.start
        };
        assert!(point.x > 0.5 && point.x < 1.9, "{point:?}");
        assert!(strip.loops[0].coedges.iter().any(
            |c| (c.edge.start - point).length() < 1e-9 || (c.edge.end - point).length() < 1e-9
        ));
        // tangent to its two faces all along, down to the point (its end arc lies in the end
        // plane, across it)
        let normal = |f: &Face, p: Vec3| {
            let (u, v) = f.surface.inverse(p, None);
            f.surface.normal(u, v) * if f.same_sense { 1.0 } else { -1.0 }
        };
        for c in &strip.loops[0].coedges {
            let beside = out
                .faces
                .iter()
                .find(|f| {
                    !std::ptr::eq(*f, strip)
                        && f.loops
                            .iter()
                            .any(|l| l.coedges.iter().any(|d| Arc::ptr_eq(&d.edge, &c.edge)))
                })
                .expect("face beside the strip");
            let pts = c.edge.polyline(1e-3);
            if pts.iter().all(|p| p.x.abs() < 1e-9) {
                continue;
            }
            for p in &pts[1..pts.len() - 1] {
                let a = normal(strip, *p)
                    .dot(normal(beside, *p))
                    .clamp(-1.0, 1.0)
                    .acos();
                assert!(a < 1f64.to_radians(), "{:.2}° at {p:?}", a.to_degrees());
            }
        }
    }

    #[test]
    fn a_sharp_rest_runs_on_past_a_vertex_that_only_splits_the_edge() {
        // the cusp block again, its front top edge split in two at x = 1.9 (both faces run along
        // the two pieces): the ball spills over the circle along all of the short piece, so the
        // rest takes it whole and stops short on the long one, where the unsplit edge stops
        let profile = Profile {
            outer: Loop2 {
                segs: vec![
                    Seg2::Line {
                        a: [0.0, 0.0],
                        b: [2.0, 0.0],
                    },
                    Seg2::Arc {
                        center: [2.0, 1.0],
                        r: 1.0,
                        a0: -PI / 2.0,
                        a1: -PI,
                    },
                    Seg2::Line {
                        a: [1.0, 1.0],
                        b: [0.0, 1.0],
                    },
                    Seg2::Line {
                        a: [0.0, 1.0],
                        b: [0.0, 0.0],
                    },
                ],
            },
            holes: vec![],
        };
        let block = extrude(&profile, &Frame::world(), 1.0).unwrap();
        let front = |p: Vec3| p.y.abs() < 1e-9 && (p.z - 1.0).abs() < 1e-9;
        let top = edge_where(&block, front);
        let old = block.edges()[top].clone();
        let at = Vec3::new(1.9, 0.0, 1.0);
        let piece =
            |a: Vec3, b: Vec3| Arc::new(Edge::new(Curve::Line { o: a, dir: b - a }, a, b, true));
        let (near, far) = (piece(old.start, at), piece(at, old.end));
        let mut split = block.clone();
        for f in &mut split.faces {
            for l in &mut f.loops {
                if let Some(k) = l.coedges.iter().position(|c| Arc::ptr_eq(&c.edge, &old)) {
                    let co = |edge: &Arc<Edge>, forward: bool| CoEdge {
                        edge: edge.clone(),
                        forward,
                    };
                    let pieces = if l.coedges[k].forward {
                        vec![co(&near, true), co(&far, true)]
                    } else {
                        vec![co(&far, false), co(&near, false)]
                    };
                    l.coedges.splice(k..k + 1, pieces);
                }
            }
        }
        let size = 0.2;
        let (whole, change) = rounded(&block, top, size, false);
        let first = edge_where(&split, |p| front(p) && p.x < 1.9 + 1e-9);
        // (a chain on one line is rounded as that line)
        let (joined, joined_change) = rounded(&split, first, size, false);
        assert_eq!(joined.faces.len(), whole.faces.len());
        assert!((joined_change - change).abs() < 1e-9 * change.abs());
        // the strips along the two pieces as they are
        let all = split.edges();
        let chain = tangent_chain(&split, first);
        let (forward, closed) = travel(&all, &chain, 1e-6 * diag_of(&split)).unwrap();
        let edges: Vec<Arc<Edge>> = chain.iter().map(|&i| all[i].clone()).collect();
        assert_eq!(edges.len(), 2);
        let out = super::super::free::chain_free_fillet(
            &split,
            &edges,
            &forward,
            closed,
            size,
            Across::Round,
        )
        .unwrap()
        .expect("rolled");
        let split_change = solid(&out).0 - solid(&split).0;
        assert_eq!(out.faces.len(), whole.faces.len());
        assert!(
            (split_change - change).abs() < 1e-5 * change.abs(),
            "{split_change} vs {change}"
        );
        // where the sharp rest begins: short of the split, as on the whole edge
        let stop = |p: &Part| {
            p.edges()
                .iter()
                .filter(|e| front(e.start) && front(e.end))
                .map(|e| e.start.x.min(e.end.x))
                .fold(f64::MAX, f64::min)
        };
        assert!(stop(&out) < 1.8, "{}", stop(&out));
        assert!((stop(&out) - stop(&whole)).abs() < 1e-9);
        // and the short piece is left as it was
        assert!(out.edges().iter().any(|e| Arc::ptr_eq(e, &far)));
    }

    #[test]
    fn a_seam_between_faces_of_one_cylinder_is_crossed_where_the_ball_shrinks() {
        // a block whose front is a cylinder (radius 5 about (0, 5)) running into a cusp at its
        // angle -30 degrees, where an arc of radius 1 inside it turns back; with `split` the
        // cylinder is two faces, the seam 0.85 short of the cusp, where the ball already
        // shrinks towards it: the strip goes on across the seam as along the whole face
        let profile = |split: bool| {
            let (a0, a1) = (-PI / 2.0, -PI / 6.0);
            let at = a1 - 0.85 / 5.0;
            let mut segs = if split {
                vec![
                    Seg2::Arc {
                        center: [0.0, 5.0],
                        r: 5.0,
                        a0,
                        a1: at,
                    },
                    Seg2::Arc {
                        center: [0.0, 5.0],
                        r: 5.0,
                        a0: at,
                        a1,
                    },
                ]
            } else {
                vec![Seg2::Arc {
                    center: [0.0, 5.0],
                    r: 5.0,
                    a0,
                    a1,
                }]
            };
            // the cusp: inside the cylinder, tangent to it there, turning back
            let c = [5.0 * a1.cos() - a1.cos(), 5.0 + 5.0 * a1.sin() - a1.sin()];
            let end = [
                c[0] + (-2.0 * PI / 3.0).cos(),
                c[1] + (-2.0 * PI / 3.0).sin(),
            ];
            segs.extend([
                Seg2::Arc {
                    center: c,
                    r: 1.0,
                    a0: a1,
                    a1: -2.0 * PI / 3.0,
                },
                Seg2::Line {
                    a: end,
                    b: [0.0, end[1]],
                },
                Seg2::Line {
                    a: [0.0, end[1]],
                    b: [0.0, 0.0],
                },
            ]);
            Profile {
                outer: Loop2 { segs },
                holes: vec![],
            }
        };
        let rim = |p: &Part| {
            p.edges()
                .iter()
                .position(|e| {
                    matches!(e.curve, Curve::Circle { radius, .. } if (radius - 5.0).abs() < 1e-9)
                        && (e.start.z - 1.0).abs() < 1e-9
                        && e.start.x.min(e.end.x) < 1e-9
                })
                .expect("rim")
        };
        let size = 0.2;
        let whole = extrude(&profile(false), &Frame::world(), 1.0).unwrap();
        let (round, change) = rounded(&whole, rim(&whole), size, false);
        let split = extrude(&profile(true), &Frame::world(), 1.0).unwrap();
        assert_eq!(split.faces.len(), whole.faces.len() + 1);
        let (out, split_change) = rounded(&split, rim(&split), size, false);
        // a strip along each edge, and the same round
        assert_eq!(round.faces.len(), whole.faces.len() + 1);
        assert_eq!(out.faces.len(), split.faces.len() + 2);
        assert!(
            (split_change - change).abs() < 1e-2 * change.abs(),
            "{split_change} vs {change}"
        );
    }

    #[test]
    fn a_lone_straight_edge_is_edited_directly() {
        // where the cutter's boolean cannot rebuild the result, a box edge between planes
        // ending in box corners is rounded (or bevelled) by editing the B-Rep
        let b = box_part(20.0, 10.0, 6.0);
        let e = edge_where(&b, |p| p.y.abs() < 1e-9 && (p.z - 6.0).abs() < 1e-9);
        let (v0, _, _) = solid(&b);
        for (chamfer, want) in [(false, -K * 20.0), (true, -0.5 * 20.0)] {
            let out = edge_direct(&b, e, 1.0, chamfer, true).expect("edited");
            let (v1, closed, failed) = solid(&out);
            assert!(closed && failed == 0, "chamfer {chamfer}");
            assert!((v1 - v0 - want).abs() < 0.02, "{} vs {want}", v1 - v0);
            assert_eq!(out.faces.len(), 7);
            let round = count(&out, |s| matches!(s, Surface::Cylinder { .. }));
            assert_eq!(round, usize::from(!chamfer), "chamfer {chamfer}");
        }
    }

    #[test]
    fn a_rolled_chain_ends_where_a_slanted_plane_cuts_its_round() {
        // the chain of `a_chain_ending_on_a_slanted_face_closes_in_an_ellipse`, rolled: its
        // front edge runs straight between planes into the slanted side x = y / s, which cuts
        // the round where it crosses it (the front fillet starts later on its far side), the
        // end arc lying in that plane
        let fine = |p: &Part| {
            let mut t = super::super::tests::fine(p);
            t.deflection *= 0.1;
            t
        };
        let volume = |p: &Part| {
            let (mut m, rep) = tessellate_part(p, &fine(p));
            assert_eq!(rep.failed_faces, 0);
            let v = m.signed_volume();
            m.weld(1e-6);
            assert!(m.is_watertight(), "closed solid");
            v
        };
        for s in [4.0, 2.0] {
            let corners = [[0.0, 0.0], [20.0, 0.0], [20.0, 20.0], [20.0 / s, 20.0]];
            let quad = Profile {
                outer: Loop2 {
                    segs: (0..4)
                        .map(|i| Seg2::Line {
                            a: corners[i],
                            b: corners[(i + 1) % 4],
                        })
                        .collect(),
                },
                holes: vec![],
            };
            let wedge = extrude(&quad, &Frame::world(), 10.0).unwrap();
            let v = edge_where(&wedge, |p| (p.x - 20.0).abs() < 1e-9 && p.y.abs() < 1e-9);
            let part = crate::fillet::fillet_edge(&wedge, v, 3.0, false).unwrap();
            let top = edge_where(&part, |p| p.y.abs() < 1e-9 && (p.z - 10.0).abs() < 1e-9);
            let chain = tangent_chain(&part, top);
            let all = part.edges();
            let (forward, closed) = travel(&all, &chain, 1e-6 * diag_of(&part)).unwrap();
            let edges: Vec<Arc<Edge>> = chain.iter().map(|&i| all[i].clone()).collect();
            let out = super::super::free::chain_free_fillet(
                &part,
                &edges,
                &forward,
                closed,
                1.0,
                Across::Round,
            )
            .unwrap()
            .expect("rolled");
            let want = -K * (17.0 - XBAR / s + 17.0 + (3.0 - XBAR) * PI / 2.0);
            let change = volume(&out) - volume(&part);
            assert!((change - want).abs() < 0.01, "s {s}: {change} vs {want}");
            assert_eq!(out.faces.len(), part.faces.len() + 3);
            // the slanted side keeps all its edges in its plane
            let n = unit(Vec3::new(s, -1.0, 0.0));
            let side = out
                .faces
                .iter()
                .find(|f| matches!(&f.surface, Surface::Plane(fr) if fr.z.cross(n).length() < 1e-9))
                .expect("slanted side");
            for ce in side.loops.iter().flat_map(|l| &l.coedges) {
                for p in ce.edge.polyline(1e-3) {
                    assert!(p.dot(n).abs() < 1e-9, "s {s}: {p:?} off the plane");
                }
            }
        }
    }

    #[test]
    fn a_rolled_strip_along_a_line_is_meshed_across_its_curve() {
        // the chain of `rounded_box` rolled instead of edited exactly: the NURBS strips along
        // its lines are straight but for their fit's noise, which once left a single cell along
        // them and no lattice at all (chords across the round); meshed like the cylinders they
        // are, the volume removed matches the exact one
        let (part, top) = rounded_box();
        let chain = tangent_chain(&part, top);
        let all = part.edges();
        let (forward, closed) = travel(&all, &chain, 1e-6 * diag_of(&part)).unwrap();
        let edges: Vec<Arc<Edge>> = chain.iter().map(|&i| all[i].clone()).collect();
        let out = super::super::free::chain_free_fillet(
            &part,
            &edges,
            &forward,
            closed,
            1.0,
            Across::Round,
        )
        .unwrap()
        .expect("rolled");
        let (v0, _, _) = solid(&part);
        let (v1, closed, failed) = solid(&out);
        assert!(closed && failed == 0);
        let want = -K * (2.0 * 17.0 + (3.0 - XBAR) * PI / 2.0);
        assert!((v1 - v0 - want).abs() < 0.02, "{} vs {want}", v1 - v0);
    }

    #[test]
    fn a_rolled_round_ends_where_a_curved_face_cuts_it() {
        // a 20 x 20 x 10 block notched at its corner (20, 0) by a hollow of radius 5: its front
        // top edge, straight between planes, runs from the left side into the hollow, which cuts
        // the round where it crosses it (deeper in from the front, a little farther on)
        let segs = vec![
            Seg2::Line {
                a: [0.0, 0.0],
                b: [15.0, 0.0],
            },
            Seg2::Arc {
                center: [20.0, 0.0],
                r: 5.0,
                a0: PI,
                a1: PI / 2.0,
            },
            Seg2::Line {
                a: [20.0, 5.0],
                b: [20.0, 20.0],
            },
            Seg2::Line {
                a: [20.0, 20.0],
                b: [0.0, 20.0],
            },
            Seg2::Line {
                a: [0.0, 20.0],
                b: [0.0, 0.0],
            },
        ];
        let profile = Profile {
            outer: Loop2 { segs },
            holes: vec![],
        };
        let part = extrude(&profile, &Frame::world(), 10.0).unwrap();
        let top = edge_where(&part, |p| p.y.abs() < 1e-9 && (p.z - 10.0).abs() < 1e-9);
        assert_eq!(tangent_chain(&part, top), vec![top]);
        let edge = part.edges()[top].clone();
        let along = edge.start.x < edge.end.x;
        let out = super::super::free::chain_free_fillet(
            &part,
            &[edge],
            &[along],
            false,
            1.0,
            Across::Round,
        )
        .unwrap()
        .expect("rolled");
        // removed: the spandrel's points (y in from the front, w down from the top) each run
        // from the left side to the hollow
        let n = 2000;
        let h = 1.0 / n as f64;
        let mut want = 0.0;
        for i in 0..n {
            for j in 0..n {
                let (y, w) = ((i as f64 + 0.5) * h, (j as f64 + 0.5) * h);
                if (y - 1.0).powi(2) + (w - 1.0).powi(2) > 1.0 {
                    want -= (20.0 - (25.0 - y * y).sqrt()) * h * h;
                }
            }
        }
        let fine = |p: &Part| {
            let mut t = super::super::tests::fine(p);
            t.deflection *= 0.1;
            t
        };
        let volume = |p: &Part| {
            let (mut m, rep) = tessellate_part(p, &fine(p));
            assert_eq!(rep.failed_faces, 0);
            let v = m.signed_volume();
            m.weld(1e-6);
            assert!(m.is_watertight(), "closed solid");
            v
        };
        let change = volume(&out) - volume(&part);
        assert!((change - want).abs() < 0.01, "{change} vs {want}");
        assert_eq!(out.faces.len(), part.faces.len() + 1);
        // the hollow keeps all its edges on its cylinder
        let hollow = out
            .faces
            .iter()
            .find(|f| matches!(f.surface, Surface::Cylinder { .. }))
            .expect("hollow");
        for ce in hollow.loops.iter().flat_map(|l| &l.coedges) {
            for p in ce.edge.polyline(1e-3) {
                let r = (p.x - 20.0).hypot(p.y);
                assert!((r - 5.0).abs() < 1e-6, "{p:?} off the cylinder");
            }
        }
        // the round is a cylinder about the edge's line, and all of its border lies on it
        only_plain(&out);
        borders_lie_on_their_faces(&out);
    }

    #[test]
    fn a_rolled_arc_ends_where_a_slanted_plane_cuts_its_round() {
        // a block 10 high whose top outline runs along its front (y = 0), round a quarter arc
        // (radius 10 about (20, 10)) and into a side slanted at 45 degrees (x + y = 40): the
        // arc meets that plane across the travel, and each point of the round's section runs
        // on round the cylinder (deeper ones farther) until the plane cuts it
        let segs = vec![
            Seg2::Line {
                a: [0.0, 0.0],
                b: [20.0, 0.0],
            },
            Seg2::Arc {
                center: [20.0, 10.0],
                r: 10.0,
                a0: -PI / 2.0,
                a1: 0.0,
            },
            Seg2::Line {
                a: [30.0, 10.0],
                b: [20.0, 20.0],
            },
            Seg2::Line {
                a: [20.0, 20.0],
                b: [0.0, 20.0],
            },
            Seg2::Line {
                a: [0.0, 20.0],
                b: [0.0, 0.0],
            },
        ];
        let profile = Profile {
            outer: Loop2 { segs },
            holes: vec![],
        };
        let part = extrude(&profile, &Frame::world(), 10.0).unwrap();
        let top = edge_where(&part, |p| p.y.abs() < 1e-9 && (p.z - 10.0).abs() < 1e-9);
        let chain = tangent_chain(&part, top);
        assert_eq!(chain.len(), 2, "{chain:?}");
        let fine = |p: &Part| {
            let mut t = super::super::tests::fine(p);
            t.deflection *= 0.1;
            t
        };
        let volume = |p: &Part| {
            let (mut m, rep) = tessellate_part(p, &fine(p));
            assert_eq!(rep.failed_faces, 0);
            let v = m.signed_volume();
            m.weld(1e-6);
            assert!(m.is_watertight(), "closed solid");
            v
        };
        let (out, _) = rounded(&part, top, 1.0, false);
        assert_eq!(out.faces.len(), part.faces.len() + 2);
        let change = volume(&out) - volume(&part);
        // removed: the spandrel along the front, and round the axis from the arc's start to
        // the plane (radius rho, w down from the top)
        let n = 2000;
        let h = 1.0 / n as f64;
        let mut want = -K * 20.0;
        for i in 0..n {
            for j in 0..n {
                let (rho, w) = (9.0 + (i as f64 + 0.5) * h, (j as f64 + 0.5) * h);
                if (rho - 9.0).hypot(w - 1.0) > 1.0 {
                    let end = (10.0 / (rho * 2f64.sqrt())).asin() - PI / 4.0;
                    want -= (end + PI / 2.0) * rho * h * h;
                }
            }
        }
        assert!((change - want).abs() < 0.01, "{change} vs {want}");
        // the slanted side keeps all its edges in its plane
        let side = out
            .faces
            .iter()
            .find(|f| {
                matches!(&f.surface, Surface::Plane(fr) if (fr.z.x.abs() - fr.z.y.abs()).abs() < 1e-9 && fr.z.x.abs() > 0.5)
            })
            .expect("slanted side");
        for ce in side.loops.iter().flat_map(|l| &l.coedges) {
            for p in ce.edge.polyline(1e-3) {
                assert!((p.x + p.y - 40.0).abs() < 1e-6, "{p:?} off the plane");
            }
        }
        // a cylinder and a torus, with all of their borders on them
        only_plain(&out);
        assert_eq!(count(&out, |s| matches!(s, Surface::Torus { .. })), 1);
        borders_lie_on_their_faces(&out);
        // so a chamfer: a plane and a cone
        let (out, _) = rounded(&part, top, 1.0, true);
        only_plain(&out);
        assert_eq!(count(&out, |s| matches!(s, Surface::Cone { .. })), 1);
        borders_lie_on_their_faces(&out);
    }

    #[test]
    fn a_chamfer_as_wide_as_an_arc_of_its_chain_is_tight_closes() {
        // the block of the test above with an arc of radius 1: chamfered by 1, the border on the
        // top shrinks to a point there
        let line = |a, b| Seg2::Line { a, b };
        let segs = vec![
            line([0.0, 0.0], [20.0, 0.0]),
            Seg2::Arc {
                center: [20.0, 1.0],
                r: 1.0,
                a0: -PI / 2.0,
                a1: 0.0,
            },
            line([21.0, 1.0], [21.0, 20.0]),
            line([21.0, 20.0], [0.0, 25.0]),
            line([0.0, 25.0], [0.0, 0.0]),
        ];
        let outer = Loop2 { segs };
        let holes = vec![];
        let part = extrude(&Profile { outer, holes }, &Frame::world(), 10.0).unwrap();
        let top = edge_where(&part, |p| p.y.abs() < 1e-9 && (p.z - 10.0).abs() < 1e-9);
        let (out, _) = rounded(&part, top, 1.0, true);
        borders_lie_on_their_faces(&out);
        let edge = part.edges()[top].clone();
        let chain: Vec<Arc<Edge>> = tangent_chain(&part, top)
            .iter()
            .map(|&i| part.edges()[i].clone())
            .collect();
        assert_eq!(chain.len(), 3);
        assert!(chain.iter().any(|e| Arc::ptr_eq(e, &edge)));
        // rolled in strips too
        let all: Vec<usize> = tangent_chain(&part, top);
        if let Some(rolled) = super::rolled(&part, &all, 1.0, Across::Chamfer) {
            let (v, closed, failed) = solid(&rolled);
            assert!(closed && failed == 0, "{v}");
        }
    }

    /// The outline (0, 0) - (20, 0) - kinked by `deg` degrees - 20 on - square to that 20 up -
    /// back to the y axis: its first two sides meet at a small kink, square to their far ends.
    fn kinked_outline(deg: f64) -> Profile {
        let a = deg.to_radians();
        let p1 = [20.0, 0.0];
        let p2 = [p1[0] + 20.0 * a.cos(), p1[1] + 20.0 * a.sin()];
        let p3 = [p2[0] - 20.0 * a.sin(), p2[1] + 20.0 * a.cos()];
        let corners = [[0.0, 0.0], p1, p2, p3, [0.0, p3[1]]];
        Profile {
            outer: Loop2 {
                segs: (0..5)
                    .map(|i| Seg2::Line {
                        a: corners[i],
                        b: corners[(i + 1) % 5],
                    })
                    .collect(),
            },
            holes: vec![],
        }
    }

    #[test]
    fn a_chain_runs_on_across_a_small_kink_its_end_would_graze() {
        // the top edges along the front of a block whose front turns by 5 degrees half way:
        // the tangent chain stops at the kink, where its end would only graze the next face;
        // the fillet runs on across it (the two cylinders meet at the walls' bisector)
        let block = extrude(&kinked_outline(5.0), &Frame::world(), 10.0).unwrap();
        let front = edge_where(&block, |p| p.y.abs() < 1e-9 && (p.z - 10.0).abs() < 1e-9);
        assert_eq!(tangent_chain(&block, front), vec![front]);
        assert_eq!(fillet_chain_edges(&block, front).len(), 2);
        let fine = |p: &Part| {
            let mut t = super::super::tests::fine(p);
            t.deflection *= 0.1;
            t
        };
        let volume = |p: &Part| {
            let (mut m, rep) = tessellate_part(p, &fine(p));
            assert_eq!(rep.failed_faces, 0);
            let v = m.signed_volume();
            m.weld(1e-6);
            assert!(m.is_watertight(), "closed solid");
            v
        };
        let out = fillet_chain(&block, front, 1.0, false).unwrap();
        assert_eq!(out.faces.len(), block.faces.len() + 2);
        // removed: the spandrel along both edges, each cut at the mitre (shorter on the inside
        // of the turn by its centroid's offset times the half kink's tangent)
        let want = -K * (40.0 - 2.0 * XBAR * 2.5f64.to_radians().tan());
        let change = volume(&out) - volume(&block);
        assert!((change - want).abs() < 0.01, "{change} vs {want}");
        // a pocket of that outline: its floor edges round inwards, adding about as much
        let pocket = crate::boolean(
            &box_part(60.0, 40.0, 10.0)
                .transformed(&Xform::translation(Vec3::new(-10.0, -10.0, 0.0))),
            &extrude(
                &kinked_outline(5.0),
                &Frame::new(
                    Vec3::new(0.0, 0.0, 5.0),
                    Vec3::new(0.0, 0.0, 1.0),
                    Vec3::new(1.0, 0.0, 0.0),
                ),
                10.0,
            )
            .unwrap(),
            BoolOp::Subtract,
        )
        .unwrap();
        let floor = edge_where(&pocket, |p| {
            p.y.abs() < 1e-6 && (p.z - 5.0).abs() < 1e-6 && p.x > -1.0 && p.x < 21.0
        });
        assert_eq!(fillet_chain_edges(&pocket, floor).len(), 2);
        let out = fillet_chain(&pocket, floor, 1.0, false).unwrap();
        assert_eq!(out.faces.len(), pocket.faces.len() + 2);
        let change = volume(&out) - volume(&pocket);
        assert!((change - K * 40.0).abs() < 0.02, "{change} vs {}", K * 40.0);
    }

    #[test]
    fn a_dimple_parted_by_a_seam_from_rim_to_rim_is_rounded_in_one_piece() {
        // a ball of radius 5 turned on its side, sunk to its centre into a plate: the dimple is
        // two faces of one sphere parted by its equator, a seam running from the rim down
        // through the bottom and up to the rim again (a polyline, as the mesh boolean rebuilds it);
        // the chain crosses it at both of its ends, where it is shortened twice
        let plate = box_part(40.0, 40.0, 10.0);
        let ball = crate::primitives::sphere_part(5.0)
            .transformed(&Xform::rotation_about(Vec3::new(0.0, 1.0, 0.0), PI / 2.0))
            .transformed(&Xform::translation(Vec3::new(20.0, 20.0, 10.0)));
        let part = crate::boolean::boolean_mesh(&plate, &ball, BoolOp::Subtract).unwrap();
        let on_rim = |p: Vec3| {
            (p.z - 10.0).abs() < 1e-6 && ((p.x - 20.0).hypot(p.y - 20.0) - 5.0).abs() < 0.05
        };
        let rim = part
            .edges()
            .iter()
            .position(|e| {
                on_rim(e.start)
                    && on_rim(e.end)
                    && faces_of(&part, e)
                        .iter()
                        .any(|f| matches!(part.faces[f.0].surface, Surface::Plane(_)))
            })
            .expect("rim");
        assert_eq!(tangent_chain(&part, rim).len(), 2);
        let (out, change) = rounded(&part, rim, 1.0, false);
        assert_eq!(out.faces.len(), part.faces.len() + 2);
        // removed, round the axis: the section (radius rho, height h from the plate) between
        // the plate, the sphere and the ball, whose contacts lie on the rays from its centre up
        // and towards the sphere's centre
        let c = [(6.0f64 * 6.0 - 1.0).sqrt(), -1.0];
        let to_sphere = (c[0] / 6.0 * 5.0 - c[0]).atan2(c[1] / 6.0 * 5.0 - c[1]);
        let n = 2000;
        let (r0, r1) = (4.5, c[0]);
        let (dr, dh) = ((r1 - r0) / n as f64, 1.0 / n as f64);
        let mut want = 0.0;
        for i in 0..n {
            for j in 0..n {
                let (rho, h) = (r0 + (i as f64 + 0.5) * dr, -(j as f64 + 0.5) * dh);
                let (x, y) = (rho - c[0], h - c[1]);
                let turn = x.atan2(y);
                if rho.hypot(h) >= 5.0 && x.hypot(y) >= 1.0 && turn <= 0.0 && turn >= to_sphere {
                    want -= 2.0 * PI * rho * dr * dh;
                }
            }
        }
        assert!((change - want).abs() < 0.03, "{change} vs {want}");
    }

    #[test]
    fn faces_split_along_a_chain_are_merged_first() {
        // L block from two united boxes (its top stays two faces), the inner vertical edge
        // filled (R 3, its top cap a third face): the top outline turns about an arc whose
        // centre lies outside the material
        let l = crate::boolean(
            &box_part(20.0, 8.0, 10.0),
            &box_part(8.0, 20.0, 10.0),
            BoolOp::Union,
        )
        .unwrap();
        let inner = edge_where(&l, |p| (p.x - 8.0).abs() < 1e-9 && (p.y - 8.0).abs() < 1e-9);
        let part = crate::fillet::fillet_edge(&l, inner, 3.0, false).unwrap();
        let e = edge_where(&part, |p| {
            (p.y - 8.0).abs() < 1e-9 && (p.z - 10.0).abs() < 1e-9 && p.x > 10.0
        });
        // the seams between the pieces of the top are no part of the chain
        let chain = tangent_chain(&part, e);
        assert_eq!(chain.len(), 3, "{chain:?}");
        let want = -K * (9.0 + 9.0 + (3.0 + XBAR) * PI / 2.0);
        let (out, change) = rounded(&part, e, 1.0, false);
        assert!((change - want).abs() < 0.02, "{change} vs {want}");
        assert_eq!(count(&out, |s| matches!(s, Surface::Torus { .. })), 1);
    }

    /// The solid `kind` of an outline within 20 x 14: a plate of it (0), a pocket (1, 2) or a
    /// boss (3) on a block; the edges of the outline (the plate's top, the pocket's rim, its
    /// floor, the boss's foot), how it moves there with the depth (inwards 1, outwards -1) and
    /// what a round does (takes off -1, fills 1).
    fn of_an_outline(
        plate: impl Fn(f64, f64) -> Part,
        kind: usize,
    ) -> (Part, Vec<usize>, f64, f64) {
        let big = box_part(60.0, 50.0, 10.0)
            .transformed(&Xform::translation(Vec3::new(-20.0, -18.0, 0.0)));
        let on_it = |b: Part, op| boolean(&big, &b, op).unwrap();
        let (part, z, side, sign) = match kind {
            0 => (plate(0.0, 6.0), 6.0, 1.0, -1.0),
            1 => (on_it(plate(5.0, 12.0), BoolOp::Subtract), 10.0, -1.0, -1.0),
            2 => (on_it(plate(5.0, 12.0), BoolOp::Subtract), 5.0, 1.0, 1.0),
            _ => (on_it(plate(5.0, 16.0), BoolOp::Union), 10.0, -1.0, 1.0),
        };
        let on = |p: Vec3| {
            (p.z - z).abs() < 1e-9 && p.x > -1.0 && p.x < 21.0 && p.y > -1.0 && p.y < 15.0
        };
        let edges = part.edges();
        let rim = (0..edges.len()).filter(|&i| on(edges[i].start) && on(edges[i].end));
        let rim = rim.collect();
        (part, rim, side, sign)
    }

    /// What a round (or a chamfer) of `size` takes along an outline whose area is `area(l)` when
    /// moved in by `l`: slice by slice over the depth.
    fn taken(area: impl Fn(f64) -> f64, side: f64, size: f64, chamfer: bool) -> f64 {
        let n = 2000;
        let slice = |i: usize| {
            let up = (i as f64 + 0.5) / n as f64;
            let l = match chamfer {
                true => size * up,
                false => size * (1.0 - (1.0 - (1.0 - up) * (1.0 - up)).sqrt()),
            };
            (area(0.0) - area(side * l)).abs() * size / n as f64
        };
        (0..n).map(slice).sum()
    }

    /// Frame of the plane `z = at`.
    fn level(at: f64) -> Frame {
        let (up, ex) = (Vec3::new(0.0, 0.0, 1.0), Vec3::new(1.0, 0.0, 0.0));
        Frame::new(Vec3::new(0.0, 0.0, at), up, ex)
    }

    /// A plate whose upright corners are rounded, but one: the chain along its top runs all
    /// round and ends where it began, in a mitre (it was left open there, with a gap or a burr,
    /// or refused). So too a pocket of that outline, its floor, and the foot of a boss.
    #[test]
    fn a_chain_all_round_closes_in_a_mitre_at_its_one_sharp_corner() {
        let (w, h, r) = (20.0, 14.0, 2.0);
        let arc = |x: f64, y: f64, a: f64| Seg2::Arc {
            center: [x, y],
            r,
            a0: a * PI / 2.0,
            a1: (a + 1.0) * PI / 2.0,
        };
        let line = |a: [f64; 2], b: [f64; 2]| Seg2::Line { a, b };
        let outer = Loop2 {
            segs: vec![
                line([0.0, 0.0], [w - r, 0.0]),
                arc(w - r, r, 3.0),
                line([w, r], [w, h - r]),
                arc(w - r, h - r, 0.0),
                line([w - r, h], [r, h]),
                arc(r, h - r, 1.0),
                line([0.0, h - r], [0.0, 0.0]),
            ],
        };
        let profile = Profile {
            outer,
            holes: vec![],
        };
        let plate = |a: f64, b: f64| extrude(&profile, &level(a), b - a).unwrap();
        // the outline's area, moved in by `l` (by more than the arcs' radius: sharp corners)
        let area = |l: f64| {
            (w - 2.0 * l) * (h - 2.0 * l) - 3.0 * (r - l).max(0.0).powi(2) * (1.0 - PI / 4.0)
        };
        for kind in 0..4 {
            let (part, rim, side, sign) = of_an_outline(plate, kind);
            assert_eq!(tangent_chain(&part, rim[0]).len(), 7);
            let sizes = [0.4, 1.5, 2.0, 2.2, 3.5];
            for (size, chamfer) in sizes.iter().flat_map(|s| [(*s, false), (*s, true)]) {
                let (out, change) = rounded(&part, rim[0], size, chamfer);
                let want = sign * taken(area, side, size, chamfer);
                let what = format!("{kind} {size} {chamfer}: {change} for {want}");
                assert!(
                    (change - want).abs() < 0.0015 * want.abs() + 0.003,
                    "{what}"
                );
                assert_eq!(out.faces.len(), part.faces.len() + 7, "{what}");
                only_curves(&out);
                only_plain(&out);
                borders_lie_on_their_faces(&out);
            }
        }
    }

    /// All edges of an outline that turns in corners where arcs end: half a disc and a lens (the
    /// corners stayed open or kept a burr, chamfers were refused).
    #[test]
    fn outlines_with_arcs_and_corners_are_rounded_whole() {
        let whole = |segs: Vec<Seg2>| Profile {
            outer: Loop2 { segs },
            holes: vec![],
        };
        let half = whole(vec![
            Seg2::Line {
                a: [4.0, 14.0],
                b: [4.0, 0.0],
            },
            Seg2::Arc {
                center: [4.0, 7.0],
                r: 7.0,
                a0: -PI / 2.0,
                a1: PI / 2.0,
            },
        ]);
        let t = 0.5f64.acos();
        let side = |x: f64, a: f64| Seg2::Arc {
            center: [x, 7.0],
            r: 8.0,
            a0: a - t,
            a1: a + t,
        };
        let lens = whole(vec![side(6.0, 0.0), side(14.0, PI)]);
        // (a circle's piece past a chord `d` from its centre)
        let cap = |r: f64, d: f64| r * r * (d / r).acos() - d * (r * r - d * d).sqrt();
        let half_area = |l: f64| cap(7.0 - l, l);
        let lens_area = |l: f64| 2.0 * cap(8.0 - l, 4.0);
        let shapes: [(&Profile, &dyn Fn(f64) -> f64); 2] =
            [(&half, &half_area), (&lens, &lens_area)];
        for (n, (profile, area)) in shapes.into_iter().enumerate() {
            let plate = |a: f64, b: f64| extrude(profile, &level(a), b - a).unwrap();
            for kind in 0..4 {
                let (part, rim, side, sign) = of_an_outline(plate, kind);
                assert_eq!(rim.len(), 2);
                for (size, chamfer) in [(0.4, false), (1.4, false), (0.4, true), (1.4, true)] {
                    let made = match chamfer {
                        true => crate::fillet::chamfer_edges(&part, &rim, size),
                        false => crate::fillet::fillet_edges(&part, &rim, size),
                    };
                    let out = made.unwrap();
                    let volume = |p: &Part| {
                        let mut fine = super::super::tests::fine(p);
                        fine.deflection = 5e-4;
                        let (mut m, rep) = tessellate_part(p, &fine);
                        m.weld(1e-6);
                        assert!(m.is_watertight() && rep.failed_faces == 0);
                        m.signed_volume()
                    };
                    let (v0, v1) = (volume(&part), volume(&out));
                    let want = sign * taken(area, side, size, chamfer);
                    let what = format!("{n} {kind} {size} {chamfer}: {} for {want}", v1 - v0);
                    assert!(
                        (v1 - v0 - want).abs() < 0.0015 * want.abs() + 0.003,
                        "{what}"
                    );
                    assert_eq!(out.faces.len(), part.faces.len() + 2, "{what}");
                    only_curves(&out);
                    borders_lie_on_their_faces(&out);
                }
            }
        }
    }

    /// Half a disc whose two corners are rounded narrower than the round (or the bevel) along
    /// its rim: past the point the rim's piece at the corner runs out in, the flat side's and
    /// the disc's meet in a mitre.
    #[test]
    fn a_rim_runs_past_narrow_corners_between_a_line_and_an_arc() {
        let (big, r) = (7.0f64, 0.8f64);
        // the small arcs' centres, from the disc's
        let up = ((big - r) * (big - r) - r * r).sqrt();
        let turn = up.atan2(r);
        let small = |up: f64, a0: f64, a1: f64| Seg2::Arc {
            center: [4.0 + r, 7.0 + up],
            r,
            a0,
            a1,
        };
        let outer = Loop2 {
            segs: vec![
                Seg2::Line {
                    a: [4.0, 7.0 + up],
                    b: [4.0, 7.0 - up],
                },
                small(-up, PI, TAU - turn),
                Seg2::Arc {
                    center: [4.0, 7.0],
                    r: big,
                    a0: -turn,
                    a1: turn,
                },
                small(up, turn, PI),
            ],
        };
        let profile = Profile {
            outer,
            holes: vec![],
        };
        // moved in by `l`: point by point round the upper half, or half a disc's piece
        let area = |l: f64| {
            if l >= r {
                let at = big - l;
                return at * at * (l / at).acos() - l * (at * at - l * l).sqrt();
            }
            let n = 2000;
            let arc = |x: f64, y: f64, r: f64, a: f64, b: f64| {
                (0..=n).map(move |i| {
                    let t = a + (b - a) * i as f64 / n as f64;
                    [x + r * t.cos(), y + r * t.sin()]
                })
            };
            let mut line: Vec<[f64; 2]> = arc(0.0, 0.0, big - l, 0.0, turn).collect();
            line.extend(arc(r, up, r - l, turn, PI));
            line.push([l, 0.0]);
            let next = line.iter().cycle().skip(1);
            let doubled = line
                .iter()
                .zip(next)
                .map(|(a, b)| a[0] * b[1] - b[0] * a[1]);
            doubled.sum::<f64>()
        };
        let plate = |a: f64, b: f64| extrude(&profile, &level(a), b - a).unwrap();
        for kind in 0..4 {
            let (part, rim, side, sign) = of_an_outline(plate, kind);
            for (size, chamfer) in [(0.5, false), (1.4, false), (1.4, true), (2.5, true)] {
                let (out, change) = rounded(&part, rim[0], size, chamfer);
                let want = sign * taken(area, side, size, chamfer);
                let what = format!("{kind} {size} {chamfer}: {change} for {want}");
                assert!(
                    (change - want).abs() < 0.0015 * want.abs() + 0.003,
                    "{what}"
                );
                assert_eq!(out.faces.len(), part.faces.len() + 4, "{what}");
                only_curves(&out);
                borders_lie_on_their_faces(&out);
            }
        }
    }

    /// The top rim of a plate with leaning walls, its corners pieces of cones, narrower and wider
    /// than the round (or the bevel).
    #[test]
    fn a_rim_above_leaning_walls_runs_past_narrow_corners() {
        let (w, h, r, high) = (20.0, 14.0, 2.0, 6.0);
        let arc = |x: f64, y: f64, a: f64| Seg2::Arc {
            center: [x, y],
            r,
            a0: a * PI / 2.0,
            a1: (a + 1.0) * PI / 2.0,
        };
        let line = |a: [f64; 2], b: [f64; 2]| Seg2::Line { a, b };
        let outer = Loop2 {
            segs: vec![
                line([r, 0.0], [w - r, 0.0]),
                arc(w - r, r, 3.0),
                line([w, r], [w, h - r]),
                arc(w - r, h - r, 0.0),
                line([w - r, h], [r, h]),
                arc(r, h - r, 1.0),
                line([0.0, h - r], [0.0, r]),
                arc(r, r, 2.0),
            ],
        };
        let profile = Profile {
            outer,
            holes: vec![],
        };
        for lean in [0.15f64, -0.1] {
            let part = crate::loft::draft_extrude(&profile, &level(0.0), high, lean).unwrap();
            let top = high * lean.tan();
            // the area of the top's outline, moved in by `l`
            let area = |l: f64| {
                let l = l + top;
                (w - 2.0 * l) * (h - 2.0 * l) - 4.0 * (r - l).max(0.0).powi(2) * (1.0 - PI / 4.0)
            };
            let rim = edge_where(&part, |p| (p.z - high).abs() < 1e-9);
            for (size, chamfer) in [(0.6, false), (0.6, true), (2.8, false), (2.8, true)] {
                let (out, change) = rounded(&part, rim, size, chamfer);
                // how deep it goes, and how far in it is `d` below the top
                let (deep, middle) = match chamfer {
                    true => (size * lean.cos(), 0.0),
                    false => (
                        size * (1.0 - lean.sin()),
                        size * (1.0 / lean.cos() - lean.tan()),
                    ),
                };
                let inside = |d: f64| match chamfer {
                    true => size - size * (1.0 + lean.sin()) * d / deep,
                    false => middle - (size * size - (size - d) * (size - d)).sqrt(),
                };
                let n = 4000;
                let slice = |i: usize| {
                    let d = deep * (i as f64 + 0.5) / n as f64;
                    (area(-d * lean.tan()) - area(inside(d))) * deep / n as f64
                };
                let want: f64 = -(0..n).map(slice).sum::<f64>();
                let what = format!("{lean} {size} {chamfer}: {change} for {want}");
                assert!((change - want).abs() < 0.0015 * want.abs(), "{what}");
                assert_eq!(out.faces.len(), part.faces.len() + 8, "{what}");
                only_curves(&out);
                borders_lie_on_their_faces(&out);
            }
        }
    }

    /// Two stretches of an outline too close for their rounds to pass each other (a neck narrower
    /// than both together, though every arc is wide enough): refused.
    #[test]
    fn rounds_that_would_cross_in_a_neck_are_refused() {
        // two discs of radius 5, their centres 12 apart, joined by a bar 2 wide with its inner
        // corners rounded
        let bar =
            box_part(12.0, 2.0, 6.0).transformed(&Xform::translation(Vec3::new(4.0, 6.0, 0.0)));
        let disc = |x: f64| {
            crate::primitives::cylinder_part(5.0, 6.0)
                .transformed(&Xform::translation(Vec3::new(x, 7.0, 0.0)))
        };
        let two = boolean(&disc(4.0), &disc(16.0), BoolOp::Union).unwrap();
        let mut part = boolean(&two, &bar, BoolOp::Union).unwrap();
        for _ in 0..4 {
            let inner = |p: Vec3| p.x > 6.0 && p.x < 14.0 && (p.y - 7.0).abs() < 1.0 + 1e-6;
            let edges = part.edges();
            let up = edges.iter().position(|e| {
                inner(e.start) && inner(e.end) && (e.start.z - e.end.z).abs() > 5.0 && {
                    let x = e.start.x;
                    ((x - 4.0).hypot(1.0) - 5.0).abs() < 1e-6
                        || ((x - 16.0).hypot(1.0) - 5.0).abs() < 1e-6
                }
            });
            part = fillet_edge(&part, up.expect("corner"), 0.6, false).unwrap();
        }
        let top = edge_where(&part, |p| p.z > 5.9 && p.x > 6.0 && p.x < 14.0);
        for chamfer in [false, true] {
            assert!(fillet_chain(&part, top, 0.9, chamfer).is_ok());
            assert!(fillet_chain(&part, top, 1.2, chamfer).is_err());
        }
    }

    /// A chain that runs all round and ends in a corner where arcs meet. Round the outside of a corner they may
    /// bend away before they meet: there the round goes on straight to the mitre.
    #[test]
    fn a_chain_all_round_closes_where_arcs_end_in_its_corner() {
        // a disc of radius 8 about (10, 7) with a bite of radius `bite` out of its side
        for (bite, kind, size, chamfer, straight) in [
            (2.0, 0, 0.5, false, 0),
            (2.0, 1, 0.5, true, 0),
            (3.0, 2, 0.5, false, 0),
            (2.15, 3, 0.7, false, 0),
            (2.15, 1, 1.4, true, 2),
            (2.15, 3, 1.9, false, 2),
        ] {
            let tall = |r: f64, x: f64, a: f64, b: f64| {
                crate::primitives::cylinder_part(r, b - a)
                    .transformed(&Xform::translation(Vec3::new(x, 7.0, a)))
            };
            let plate = |a: f64, b: f64| {
                let bitten = boolean(
                    &tall(8.0, 10.0, a, b),
                    &tall(bite, 18.0, a - 1.0, b + 1.0),
                    BoolOp::Subtract,
                )
                .unwrap();
                let up = edge_where(&bitten, |p| {
                    (p.x - 18.0).hypot(p.y - 7.0) < bite + 1e-6 && p.y > 7.0 && p.z > a - 1e-9
                });
                fillet_edge(&bitten, up, 0.6, false).unwrap()
            };
            let (part, rim, _, sign) = of_an_outline(plate, kind);
            let chain = tangent_chain(&part, rim[0]);
            let (out, change) = rounded(&part, rim[0], size, chamfer);
            assert!(change * sign > 0.0);
            let what = format!("{bite} {kind} {size} {chamfer}");
            let more = out.faces.len() - part.faces.len();
            assert_eq!(more, chain.len() + straight, "{what}");
            only_curves(&out);
            borders_lie_on_their_faces(&out);
            // nothing is left of the corner
            let (e0, e1) = (&part.edges()[chain[0]], &part.edges()[chain[1]]);
            let on = |p: Vec3| (p - e1.start).length() < 1e-6 || (p - e1.end).length() < 1e-6;
            let corner = if on(e0.start) { e0.end } else { e0.start };
            let near = |p: Vec3| (p - corner).length() < 0.9 * size;
            assert!(
                out.edges().iter().all(|e| !near(e.start) && !near(e.end)),
                "{what}"
            );
        }
    }
}
