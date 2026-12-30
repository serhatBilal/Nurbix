//! Repairs for bodies read from files.
//!
//! [`orient_faces`]: a face's sense (whether its outward side is its surface's normal side) is
//! checked against its own boundary: seen from outside, a face lies to the left of each of its
//! edges as its loops run. Where most of a face's edges say otherwise its sense is turned. A
//! file that gives one face of a ball joint the wrong sense leaves the triangles of that face
//! turned against its neighbours' (the mesh does not close); turned back, it closes.
//!
//! [`orient_consistently`]: two faces meeting at an edge run it opposite ways when they face
//! alike. From each face not yet reached out over shared edges, a face running an edge the same
//! way as its neighbour is turned whole (its sense and its loops); the solid is turned inside
//! out at the end if its volume came out negative.
//!
//! Where a face's loops do not tell its sense (a half ball bounded by its equator alone), the
//! faces along the edges its triangles leave open are tried turned, one at a time, and a turn
//! is kept when fewer edges stay open.
//!
//! [`turn_loops`]: a face whose loops alone run the wrong way (every neighbour says so, and the
//! face has no inside as it is) gets them turned.
//!
//! [`repair_orientation`] runs the first two on a body whose triangles do not close and keeps the
//! result only when they then do. On the STEP corpus (185 solids) it closes 10 of the 28 that
//! stay open. The other 18 are open because the tessellator itself leaves gaps between faces,
//! not because the file has errors.

use crate::tess::{face_outline, outline_contains};
use crate::topo::Part;
use nurbix_mesh::weld::{QuickMap, Welder};
use nurbix_mesh::TriMesh;
use rayon::prelude::*;

/// `part` with the faces whose sense disagrees with their loops turned, and how many.
pub fn orient_faces(part: &Part) -> (Part, usize) {
    let mut out = part.clone();
    let mut turned = 0;
    for f in &mut out.faces {
        if let Some(false) = sense_agrees(f) {
            f.same_sense = !f.same_sense;
            turned += 1;
        }
    }
    (out, turned)
}

/// The faces whose loops run round the wrong side of them turned back, and how many: every edge
/// of such a face runs the way its neighbour there runs it, which agrees with all its other
/// neighbours, and with its loops turned the face has an inside where it had none. (FreeCAD
/// writes the rounds of some holes so.)
pub fn turn_loops(part: &mut Part) -> usize {
    turn_loops_where(part, |was, now| !was && now)
}

/// [`turn_loops`] of the faces for which `turn` says so: whether the face has an inside as it
/// is, and whether it has one with its loops turned.
fn turn_loops_where(part: &mut Part, turn: fn(bool, bool) -> bool) -> usize {
    use std::collections::HashMap;
    use std::sync::Arc;
    let mut uses: HashMap<*const crate::topo::Edge, Vec<(usize, bool)>> = HashMap::new();
    for (i, f) in part.faces.iter().enumerate() {
        for c in f.loops.iter().flat_map(|l| &l.coedges) {
            let at = uses.entry(Arc::as_ptr(&c.edge)).or_default();
            at.push((i, c.forward));
        }
    }
    // how many of a face's edges run the way its neighbours run them, and how many the other,
    // those shared with `but` left out
    let ways = |i: usize, but: usize| {
        let (mut same, mut other) = (0, 0);
        for c in part.faces[i].loops.iter().flat_map(|l| &l.coedges) {
            if let [a, b] = uses[&Arc::as_ptr(&c.edge)][..] {
                let next = if a.0 == i { b.0 } else { a.0 };
                match (next == i || next == but, a.1 == b.1) {
                    (true, _) => {}
                    (false, true) => same += 1,
                    (false, false) => other += 1,
                }
            }
        }
        (same, other)
    };
    let wrong = |i: &usize| {
        let i = *i;
        let edges = part.faces[i].loops.iter().flat_map(|l| &l.coedges);
        let beside = edges.flat_map(|c| uses[&Arc::as_ptr(&c.edge)].iter().map(|u| u.0));
        matches!(ways(i, i), (1.., 0)) && beside.filter(|k| *k != i).all(|k| ways(k, i).0 == 0)
    };
    let found: Vec<usize> = (0..part.faces.len()).filter(wrong).collect();
    if found.is_empty() {
        return 0;
    }
    let p = crate::tess::TessParams::for_part(part);
    let mut turned = 0;
    for i in found {
        let mut f = part.faces[i].clone();
        for l in &mut f.loops {
            l.coedges.reverse();
            l.coedges.iter_mut().for_each(|c| c.forward = !c.forward);
        }
        let has_inside = |f| crate::tess::tessellate_face(f, &p).is_some();
        if turn(has_inside(&part.faces[i]), has_inside(&f)) {
            part.faces[i] = f;
            turned += 1;
        }
    }
    turned
}

/// Whether `part`'s tessellation closes up.
fn closes(part: &Part) -> bool {
    let (mut m, rep) = crate::tess::tessellate_part(part, &crate::tess::TessParams::for_part(part));
    let diag = part.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
    m.weld(1e-6 * diag);
    rep.failed_faces == 0 && m.is_watertight()
}

/// A body read from a file whose triangles do not close up, with the faces it gives twice kept
/// once ([`drop_twin_faces`]) and its faces' senses repaired ([`orient_faces`], then
/// [`orient_consistently`]) when that makes them close, and how many faces were dropped or
/// turned; `None` when it closed already or the repair does not help.
pub fn repair_orientation(part: &Part) -> Option<(Part, usize)> {
    if closes(part) {
        return None;
    }
    // (a ring of a torus or a tube has an inside either way: the ring, or all the rest)
    let mut back = part.clone();
    let n = turn_loops_where(&mut back, |_, now| now);
    if n > 0 && closes(&back) {
        return Some((back, n));
    }
    // faces the file gives twice kept once (which copy: the files give the copies opposite
    // senses, one of them right, so each choice is tried, at most 64), the senses then
    // repaired on what is left
    let pairs = twin_pairs(part);
    if !pairs.is_empty() {
        let k = pairs.len().min(6);
        for choice in 0..(1usize << k) {
            let gone: Vec<usize> = pairs
                .iter()
                .enumerate()
                .map(|(b, &(i, j))| if b < k && choice >> b & 1 == 1 { i } else { j })
                .collect();
            let single = without(part, &gone);
            if closes(&single) {
                return Some((single, gone.len()));
            }
        }
        let single = without(part, &pairs.iter().map(|p| p.1).collect::<Vec<_>>());
        return repair_orientation(&single).map(|(p, n)| (p, n + pairs.len()));
    }
    // faces whose outward side changed (a face turned twice, or the whole body turned back
    // after its faces were, is not counted)
    let turned = |b: &Part| {
        part.faces
            .iter()
            .zip(&b.faces)
            .filter(|(x, y)| x.same_sense != y.same_sense)
            .count()
    };
    // the loops' verdict can be wrong for a face whose loops do not tell (and turn a sound one),
    // so the steps are tried from where each leaves off, the first that closes kept: the
    // loops, the shared edges and the open edges; the shared edges and the open edges; the
    // open edges alone
    let starts: [fn(&Part) -> Part; 3] = [
        |p| orient_consistently(&orient_faces(p).0).0,
        |p| orient_consistently(p).0,
        Part::clone,
    ];
    let tried = |start: fn(&Part) -> Part| -> Option<(Part, usize)> {
        let mut b = start(part);
        let mut shut = closes(&b);
        if !shut && turn_open_faces(&mut b) > 0 {
            outward(&mut b);
            // (as it was it does not close: that need not be asked again)
            shut = turned(&b) > 0 && closes(&b);
        }
        let n = turned(&b);
        (n > 0 && shut).then_some((b, n))
    };
    // (all at once, the first of them that closes taken)
    starts.into_par_iter().find_map_first(tried)
}

/// The boundary of face `f` as points along its loops, each with the way its loop runs there.
fn rim_samples(f: &crate::topo::Face, defl: f64) -> Vec<(nurbix_nurbs::Vec3, nurbix_nurbs::Vec3)> {
    let mut out = Vec::new();
    for l in &f.loops {
        for c in &l.coedges {
            let mut pts = c.edge.polyline(defl);
            if !c.forward {
                pts.reverse();
            }
            for w in pts.windows(2) {
                let d = w[1] - w[0];
                let len = d.length();
                if len > 0.0 {
                    out.push(((w[0] + w[1]) * 0.5, d * (1.0 / len)));
                }
            }
        }
    }
    out
}

/// Whether faces `fa` and `fb` (boundaries sampled as `a` and `b`) lie on one another: each
/// one's boundary within `tol` of the other's, and the same surface between (a point of `fa`'s
/// surface amid its boundary on `fb`'s). Two faces sharing a boundary as the sides of a lens
/// are different surfaces there. Which way the copies face is not asked: the files that give a
/// face twice give the copies' senses and loops at odds with each other, and the senses are
/// set right afterwards from the neighbours.
fn twins(
    fa: &crate::topo::Face,
    fb: &crate::topo::Face,
    a: &[(nurbix_nurbs::Vec3, nurbix_nurbs::Vec3)],
    b: &[(nurbix_nurbs::Vec3, nurbix_nurbs::Vec3)],
    tol: f64,
) -> bool {
    let near = |x: &[(nurbix_nurbs::Vec3, nurbix_nurbs::Vec3)],
                y: &[(nurbix_nurbs::Vec3, nurbix_nurbs::Vec3)]| {
        x.iter()
            .all(|(p, _)| y.iter().any(|(q, _)| (*q - *p).length() <= tol))
    };
    if a.is_empty() || b.is_empty() || !near(a, b) || !near(b, a) {
        return false;
    }
    // the same region, not only the same surface (the halves of a ball share their rim and
    // their sphere): points inside `fa` on `fb`'s triangles
    let p = crate::tess::TessParams {
        deflection: tol,
        max_angle: 0.3,
        refine: false,
    };
    let (Some(ma), Some(mb)) = (
        crate::tess::tessellate_face(fa, &p),
        crate::tess::tessellate_face(fb, &p),
    ) else {
        return false;
    };
    let step = (ma.triangles.len() / 8).max(1);
    (0..ma.triangles.len()).step_by(step).all(|t| {
        let [x, y, z] = ma.triangle_vertices(t);
        let c = (x + y + z) * (1.0 / 3.0);
        (0..mb.triangles.len()).any(|u| {
            let [a, b, d] = mb.triangle_vertices(u);
            point_triangle_distance(c, a, b, d) <= tol
        })
    })
}

/// The distance from `p` to the triangle `a b c`.
fn point_triangle_distance(
    p: nurbix_nurbs::Vec3,
    a: nurbix_nurbs::Vec3,
    b: nurbix_nurbs::Vec3,
    c: nurbix_nurbs::Vec3,
) -> f64 {
    let n = (b - a).cross(c - a);
    let nl = n.length();
    let seg = |p: nurbix_nurbs::Vec3, a: nurbix_nurbs::Vec3, b: nurbix_nurbs::Vec3| {
        let d = b - a;
        let t = ((p - a).dot(d) / d.dot(d).max(1e-300)).clamp(0.0, 1.0);
        (p - (a + d * t)).length()
    };
    if nl > 0.0 {
        let n = n * (1.0 / nl);
        let q = p - n * (p - a).dot(n);
        let inside = [(a, b), (b, c), (c, a)]
            .iter()
            .all(|(u, v)| (*v - *u).cross(q - *u).dot(n) >= 0.0);
        if inside {
            return (p - q).length();
        }
    }
    seg(p, a, b).min(seg(p, b, c)).min(seg(p, c, a))
}

/// `part` with each face the file gives twice (lying on another the same way: the same
/// boundary in space, run the same way round) kept once, and how many were dropped. A solid
/// whose skin is doubled there does not close: each edge of the doubled face is run the same
/// way by both copies.
pub fn drop_twin_faces(part: &Part) -> (Part, usize) {
    let pairs = twin_pairs(part);
    let gone: Vec<usize> = pairs.iter().map(|p| p.1).collect();
    (without(part, &gone), gone.len())
}

/// `part` without the faces `gone`.
fn without(part: &Part, gone: &[usize]) -> Part {
    let mut out = part.clone();
    out.faces = part
        .faces
        .iter()
        .enumerate()
        .filter(|(i, _)| !gone.contains(i))
        .map(|(_, f)| f.clone())
        .collect();
    out
}

/// The pairs of faces lying on one another (see [`drop_twin_faces`]), the first of each the
/// earlier.
fn twin_pairs(part: &Part) -> Vec<(usize, usize)> {
    let diag = part.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
    // the boundary sampled finely enough that a rim's chords stray less than the tolerance
    let (defl, tol) = (1e-5 * diag, 1e-4 * diag);
    let boxes: Vec<Option<(nurbix_nurbs::Vec3, nurbix_nurbs::Vec3)>> = part
        .faces
        .iter()
        .map(|f| {
            let pts: Vec<nurbix_nurbs::Vec3> = f
                .loops
                .iter()
                .flat_map(|l| &l.coedges)
                .flat_map(|c| [c.edge.start, c.edge.end])
                .collect();
            let first = *pts.first()?;
            Some(pts.iter().fold((first, first), |(lo, hi), p| {
                (
                    nurbix_nurbs::Vec3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z)),
                    nurbix_nurbs::Vec3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z)),
                )
            }))
        })
        .collect();
    let mut rims: std::collections::HashMap<usize, Vec<(nurbix_nurbs::Vec3, nurbix_nurbs::Vec3)>> =
        std::collections::HashMap::new();
    let mut dropped = vec![false; part.faces.len()];
    let mut pairs: Vec<(usize, usize)> = Vec::new();
    for i in 0..part.faces.len() {
        if dropped[i] {
            continue;
        }
        let Some((lo, hi)) = boxes[i] else { continue };
        for j in i + 1..part.faces.len() {
            if dropped[j] {
                continue;
            }
            let Some((lo2, hi2)) = boxes[j] else { continue };
            if (lo - lo2).length() > tol || (hi - hi2).length() > tol {
                continue;
            }
            let a = rims
                .entry(i)
                .or_insert_with(|| rim_samples(&part.faces[i], defl))
                .clone();
            let b = rims
                .entry(j)
                .or_insert_with(|| rim_samples(&part.faces[j], defl))
                .clone();
            if twins(&part.faces[i], &part.faces[j], &a, &b, tol) {
                dropped[j] = true;
                pairs.push((i, j));
            }
        }
    }
    pairs
}

/// `part` with its faces turned to agree with each other across their shared edges (and the
/// whole outward), and how many were turned.
pub fn orient_consistently(part: &Part) -> (Part, usize) {
    use std::collections::{HashMap, VecDeque};
    use std::sync::Arc;
    let n = part.faces.len();
    // per edge its uses: face, way
    let mut uses: HashMap<*const crate::topo::Edge, Vec<(usize, bool)>> = HashMap::new();
    for (fi, f) in part.faces.iter().enumerate() {
        for ce in f.loops.iter().flat_map(|l| &l.coedges) {
            uses.entry(Arc::as_ptr(&ce.edge))
                .or_default()
                .push((fi, ce.forward));
        }
    }
    let mut flip: Vec<Option<bool>> = vec![None; n];
    let mut turned = 0;
    for start in 0..n {
        if flip[start].is_some() {
            continue;
        }
        flip[start] = Some(false);
        let mut queue = VecDeque::from([start]);
        while let Some(fi) = queue.pop_front() {
            let mine = flip[fi].unwrap_or(false);
            for ce in part.faces[fi].loops.iter().flat_map(|l| &l.coedges) {
                let list = &uses[&Arc::as_ptr(&ce.edge)];
                if list.len() != 2 || list[0].0 == list[1].0 {
                    continue;
                }
                let (other, way) = if list[0].0 == fi { list[1] } else { list[0] };
                // the ways once each face is turned as decided
                let my_way = ce.forward != mine;
                let want = !my_way;
                let theirs = match flip[other] {
                    Some(_) => continue,
                    None => way != want,
                };
                flip[other] = Some(theirs);
                queue.push_back(other);
            }
        }
    }
    let mut out = part.clone();
    for (f, fl) in out.faces.iter_mut().zip(&flip) {
        if fl.unwrap_or(false) {
            turn(f, true);
            turned += 1;
        }
    }
    if outward(&mut out) {
        turned = n - turned;
    }
    (out, turned)
}

/// Turn a solid of negative volume whole (its faces' senses and loops); whether it was.
fn outward(part: &mut Part) -> bool {
    let (m, _) = crate::tess::tessellate_part(part, &crate::tess::TessParams::for_part(part));
    if m.signed_volume() >= 0.0 {
        return false;
    }
    for f in &mut part.faces {
        turn(f, true);
    }
    true
}

/// The directed edges of the faces' triangles (welded together) and how many of them have no
/// reverse, kept up as single faces change: asking it of all the triangles again for each
/// change took most of the time a file with open bodies needs to open.
struct OpenEdges {
    welder: Welder,
    /// Each face's edges, and how often each edge is there in all.
    of: Vec<Vec<(u32, u32)>>,
    many: QuickMap<(u32, u32), usize>,
    open: usize,
}

impl OpenEdges {
    fn new(meshes: &[TriMesh], tol: f64) -> OpenEdges {
        let mut out = OpenEdges {
            welder: Welder::new(tol),
            of: vec![Vec::new(); meshes.len()],
            many: QuickMap::default(),
            open: 0,
        };
        for (i, m) in meshes.iter().enumerate() {
            out.put(i, m);
        }
        out
    }

    /// How many of the edges `e` and its reverse are open, being there as often as that.
    fn odd(a: usize, b: usize) -> usize {
        if a == b {
            0
        } else {
            a + b
        }
    }

    /// One more of the edge `e`, or one less.
    fn count(&mut self, e: (u32, u32), more: bool) {
        let back = self.many.get(&(e.1, e.0)).copied().unwrap_or(0);
        let own = self.many.entry(e).or_default();
        self.open -= Self::odd(*own, back);
        *own = if more { *own + 1 } else { *own - 1 };
        self.open += Self::odd(*own, back);
    }

    /// Face `i` drawn as `m`; its edges before.
    fn put(&mut self, i: usize, m: &TriMesh) -> Vec<(u32, u32)> {
        let map: Vec<u32> = m.vertices.iter().map(|v| self.welder.place(*v)).collect();
        let mut edges = Vec::with_capacity(3 * m.triangles.len());
        for t in &m.triangles {
            let t = t.map(|k| map[k as usize]);
            let around = [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])];
            edges.extend(around.into_iter().filter(|e| e.0 != e.1));
        }
        self.put_edges(i, edges)
    }

    fn put_edges(&mut self, i: usize, edges: Vec<(u32, u32)>) -> Vec<(u32, u32)> {
        let old = std::mem::replace(&mut self.of[i], edges);
        for e in &old {
            self.count(*e, false);
        }
        for k in 0..self.of[i].len() {
            self.count(self.of[i][k], true);
        }
        old
    }

    /// The faces with open edges, the one with the most first.
    fn worst(&self) -> Vec<usize> {
        let open = |e: &&(u32, u32)| self.many[*e] != self.many.get(&(e.1, e.0)).map_or(0, |n| *n);
        let mut all: Vec<(usize, usize)> = (self.of.iter().enumerate())
            .map(|(i, edges)| (edges.iter().filter(open).count(), i))
            .filter(|x| x.0 > 0)
            .collect();
        all.sort_by_key(|x| std::cmp::Reverse(x.0));
        all.into_iter().map(|x| x.1).collect()
    }
}

/// Turn a face: its sense, and with `whole` its loops too.
fn turn(f: &mut crate::topo::Face, whole: bool) {
    f.same_sense = !f.same_sense;
    if whole {
        for l in &mut f.loops {
            l.coedges.reverse();
            for c in &mut l.coedges {
                c.forward = !c.forward;
            }
        }
    }
}

/// Faces next to edges the triangles leave open, turned one at a time where that leaves fewer
/// open edges (for faces whose loops do not tell their sense, such as a half ball bounded by
/// its equator alone); how many were turned.
fn turn_open_faces(part: &mut Part) -> usize {
    let p = crate::tess::TessParams::for_part(part);
    let diag = part.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
    let tol = 1e-6 * diag;
    let Some(meshes) = part
        .faces
        .par_iter()
        .map(|f| crate::tess::tessellate_face(f, &p))
        .collect::<Option<Vec<_>>>()
    else {
        return 0;
    };
    let mut edges = OpenEdges::new(&meshes, tol);
    let mut turned = 0;
    let mut tries = 0;
    while edges.open > 0 && tries < 32 {
        let mut better = false;
        'faces: for i in edges.worst().into_iter().take(8) {
            // its sense alone, or the face turned whole (sense and loops)
            for whole in [false, true] {
                tries += 1;
                let before = part.faces[i].clone();
                turn(&mut part.faces[i], whole);
                let Some(m) = crate::tess::tessellate_face(&part.faces[i], &p) else {
                    part.faces[i] = before;
                    continue;
                };
                let (open, places) = (edges.open, edges.welder.points().len());
                let old = edges.put(i, &m);
                if edges.open < open {
                    turned += 1;
                    better = true;
                    break 'faces;
                }
                edges.put_edges(i, old);
                edges.welder.back_to(places);
                part.faces[i] = before;
            }
        }
        if !better {
            break;
        }
    }
    turned
}

/// Whether the face's sense agrees with its loops (`None`: they do not tell).
fn sense_agrees(f: &crate::topo::Face) -> Option<bool> {
    let pts: Vec<_> = f.loops.iter().flat_map(|l| l.polyline(1.0)).collect();
    let (lo, hi) = pts.iter().fold(
        (
            nurbix_nurbs::Vec3::new(f64::MAX, f64::MAX, f64::MAX),
            nurbix_nurbs::Vec3::new(f64::MIN, f64::MIN, f64::MIN),
        ),
        |(a, b), p| {
            (
                nurbix_nurbs::Vec3::new(a.x.min(p.x), a.y.min(p.y), a.z.min(p.z)),
                nurbix_nurbs::Vec3::new(b.x.max(p.x), b.y.max(p.y), b.z.max(p.z)),
            )
        },
    );
    let size = (hi - lo).length();
    if size.is_nan() || size <= 0.0 {
        return None;
    }
    let outline = face_outline(f, 1e-3 * size)?;
    let (mut yes, mut no) = (0, 0);
    let coedges: Vec<_> = f.loops.iter().flat_map(|l| &l.coedges).collect();
    let step = (coedges.len() / 8).max(1);
    for ce in coedges.iter().step_by(step) {
        let e = &ce.edge;
        if (e.end - e.start).length() < 1e-9 * size
            && !matches!(e.curve, crate::geom::Curve::Circle { .. })
        {
            continue;
        }
        let (ta, tb) = e.range();
        for s in [0.3, 0.6] {
            let t = ta + (tb - ta) * s;
            let p = e.curve.point(t);
            let along = e.curve.tangent(t) * if (tb >= ta) == ce.forward { 1.0 } else { -1.0 };
            let (u, v) = f.surface.inverse(p, None);
            let n = f.surface.normal(u, v) * if f.same_sense { 1.0 } else { -1.0 };
            let left = n.cross(along);
            if left.length() < 1e-12 {
                continue;
            }
            let left = left * (1.0 / left.length());
            let eps = 2e-3 * size;
            let onto = |q: nurbix_nurbs::Vec3| {
                let (u, v) = f.surface.inverse(q, Some((u, v)));
                f.surface.point(u, v)
            };
            let (l, r) = (onto(p + left * eps), onto(p - left * eps));
            match (
                outline_contains(f, &outline, l),
                outline_contains(f, &outline, r),
            ) {
                (true, false) => yes += 1,
                (false, true) => no += 1,
                _ => {}
            }
        }
    }
    if yes + no < 2 {
        return mesh_agrees(f, size);
    }
    Some(no <= yes)
}

/// The same from the face's own triangles (turned by its sense): a boundary edge of them runs
/// the way the face's loop does there when the two agree.
fn mesh_agrees(f: &crate::topo::Face, size: f64) -> Option<bool> {
    use std::collections::HashSet;
    let params = crate::tess::TessParams {
        deflection: 1e-3 * size,
        max_angle: 0.3,
        refine: false,
    };
    let m = crate::tess::tessellate_face(f, &params)?;
    let mut w = m.clone();
    w.weld(1e-9 * size);
    let dir: HashSet<(u32, u32)> = w
        .triangles
        .iter()
        .flat_map(|t| (0..3).map(move |k| (t[k], t[(k + 1) % 3])))
        .collect();
    let boundary: Vec<(u32, u32)> = dir
        .iter()
        .copied()
        .filter(|(a, b)| !dir.contains(&(*b, *a)))
        .collect();
    let (mut yes, mut no) = (0, 0);
    for ce in f.loops.iter().flat_map(|l| &l.coedges) {
        let e = &ce.edge;
        let (ta, tb) = e.range();
        let t = ta + (tb - ta) * 0.5;
        let p = e.curve.point(t);
        let along = e.curve.tangent(t) * if (tb >= ta) == ce.forward { 1.0 } else { -1.0 };
        // the boundary edge of the triangles nearest the coedge's middle
        let near = boundary.iter().min_by(|x, y| {
            let d = |(a, b): &(u32, u32)| {
                let (pa, pb) = (w.vertices[*a as usize], w.vertices[*b as usize]);
                let d = pb - pa;
                let s = ((p - pa).dot(d) / d.dot(d).max(1e-300)).clamp(0.0, 1.0);
                (pa + d * s - p).length()
            };
            d(x).total_cmp(&d(y))
        });
        if let Some((a, b)) = near {
            let d = w.vertices[*b as usize] - w.vertices[*a as usize];
            if d.dot(along) > 0.0 {
                yes += 1;
            } else {
                no += 1;
            }
        }
    }
    (yes + no > 0).then_some(no <= yes)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::primitives::{box_part, cylinder_part, sphere_part};
    use crate::topo::CoEdge;
    use std::sync::Arc;

    #[test]
    fn loops_that_run_the_wrong_way_alone_are_turned() {
        // a drum with its rims rounded, one of the rounds' loops turned (as FreeCAD writes some)
        let drum = cylinder_part(5.0, 8.0);
        let rims: Vec<usize> = (0..drum.edges().len())
            .filter(|&i| matches!(drum.edges()[i].curve, crate::geom::Curve::Circle { .. }))
            .collect();
        let sound = crate::fillet::fillet_edges(&drum, &rims, 1.0).unwrap();
        assert!(closes(&sound));
        assert_eq!(turn_loops(&mut sound.clone()), 0);
        let round = (0..sound.faces.len())
            .find(|&i| matches!(sound.faces[i].surface, crate::geom::Surface::Torus { .. }))
            .unwrap();
        let turned = |f: &mut crate::topo::Face| {
            for l in &mut f.loops {
                l.coedges.reverse();
                l.coedges.iter_mut().for_each(|c| c.forward = !c.forward);
            }
        };
        // bounded by its two rims alone: the rest of the torus lies between them too, and only
        // the whole tells which it is
        let mut part = sound.clone();
        assert_eq!(part.faces[round].loops.len(), 2);
        turned(&mut part.faces[round]);
        assert!(!closes(&part));
        let (back, n) = repair_orientation(&part).unwrap();
        assert!(n == 1 && closes(&back));
        // bounded by one loop, there and back along a seam: no inside the wrong way
        let mut part = sound.clone();
        let f = &mut part.faces[round];
        let rims: Vec<CoEdge> = f.loops.iter().map(|l| l.coedges[0].clone()).collect();
        let (from, to) = (rims[0].edge.start, rims[1].edge.start);
        let crate::geom::Surface::Torus {
            frame,
            major,
            minor,
        } = f.surface.clone()
        else {
            unreachable!()
        };
        let out = (from - frame.o) - frame.z * (from - frame.o).dot(frame.z);
        let out = out * (1.0 / out.length());
        let o = frame.o + out * major;
        let (a, b) = ((from - o) * (1.0 / minor), (to - o) * (1.0 / minor));
        let circle = crate::geom::Curve::Circle {
            frame: crate::geom::Frame::new(o, a.cross(b), a),
            radius: minor,
        };
        let seam = Arc::new(crate::topo::Edge::new(circle, from, to, true));
        let along = |forward| CoEdge {
            edge: seam.clone(),
            forward,
        };
        f.loops = vec![crate::topo::Loop {
            coedges: vec![rims[0].clone(), along(true), rims[1].clone(), along(false)],
        }];
        assert!(closes(&part));
        assert_eq!(turn_loops(&mut part.clone()), 0);
        turned(&mut part.faces[round]);
        assert!(!closes(&part));
        assert_eq!(turn_loops(&mut part), 1);
        assert!(closes(&part));
        let same = part.faces[round].same_sense == sound.faces[round].same_sense;
        assert!(same, "only its loops were wrong");
    }

    #[test]
    fn a_face_given_twice_is_kept_once() {
        // a box whose top the file gives twice, the copy's sense and loops turned the other
        // way (as files that do it give them)
        let mut b = box_part(4.0, 3.0, 2.0);
        assert!(closes(&b));
        let top = (0..b.faces.len())
            .find(|&i| {
                let f = &b.faces[i];
                let (lo, hi) = rim_samples(f, 0.1)
                    .iter()
                    .fold((f64::MAX, f64::MIN), |(l, h), (p, _)| {
                        (l.min(p.z), h.max(p.z))
                    });
                lo > 1.999 && hi < 2.001
            })
            .unwrap();
        let mut copy = b.faces[top].clone();
        copy.same_sense = !copy.same_sense;
        for l in &mut copy.loops {
            l.coedges.reverse();
            for c in &mut l.coedges {
                c.forward = !c.forward;
            }
        }
        b.faces.push(copy);
        assert!(!closes(&b));
        assert_eq!(twin_pairs(&b), vec![(top, b.faces.len() - 1)]);
        let (fixed, n) = repair_orientation(&b).unwrap();
        assert_eq!((fixed.faces.len(), n), (6, 1));
        assert!(closes(&fixed));
        // the sides of a lens share a rim but are other surfaces: no twins
        let ball = sphere_part(2.0);
        assert!(twin_pairs(&ball).is_empty());
    }

    fn turned(mut p: Part, faces: &[usize], whole: bool) -> Part {
        for &i in faces {
            let f = &mut p.faces[i];
            f.same_sense = !f.same_sense;
            if whole {
                for l in &mut f.loops {
                    l.coedges.reverse();
                    for c in &mut l.coedges {
                        c.forward = !c.forward;
                    }
                }
            }
        }
        p
    }

    fn volume(p: &Part) -> f64 {
        crate::tess::tessellate_part(p, &crate::tess::TessParams::for_part(p))
            .0
            .signed_volume()
    }

    #[test]
    fn faces_given_the_wrong_sense_or_turned_whole_are_turned_back() {
        // the sense alone wrong (what a file gets wrong), and a face turned whole (its loops too)
        for (good, bad, whole) in [
            (box_part(10.0, 20.0, 30.0), vec![2], false),
            (box_part(10.0, 20.0, 30.0), vec![0, 3, 5], false),
            (cylinder_part(5.0, 12.0), vec![0], false),
            (box_part(10.0, 20.0, 30.0), vec![1, 4], true),
            (cylinder_part(5.0, 12.0), vec![2], true),
            (sphere_part(4.0), vec![0], true),
        ] {
            assert!(closes(&good));
            assert!(
                repair_orientation(&good).is_none(),
                "a closed body is left alone"
            );
            let wrong = turned(good.clone(), &bad, whole);
            assert!(!closes(&wrong), "{bad:?}");
            let (fixed, n) = repair_orientation(&wrong).expect("repaired");
            assert_eq!(n, bad.len(), "{bad:?}");
            assert!(closes(&fixed));
            let (a, b) = (volume(&fixed), volume(&good));
            assert!((a - b).abs() < 1e-6 * b.abs(), "{a} vs {b}");
        }
    }
}
