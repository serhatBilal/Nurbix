//! Loose faces (trimmed surfaces) to bodies: matching boundary edges of neighbouring faces
//! become one shared edge, faces are turned to agree with their neighbours (and outwards when
//! they close a volume), loops run with the face on their left, and the faces fall apart into
//! connected bodies.

use crate::{tess, CoEdge, Curve, Edge, Face, Part};
use nurbix_nurbs::Vec3;
use std::collections::HashMap;
use std::sync::Arc;

struct Dsu(Vec<usize>);

impl Dsu {
    fn new(n: usize) -> Self {
        Dsu((0..n).collect())
    }
    fn find(&mut self, mut i: usize) -> usize {
        while self.0[i] != i {
            self.0[i] = self.0[self.0[i]];
            i = self.0[i];
        }
        i
    }
    fn union(&mut self, a: usize, b: usize) {
        let (a, b) = (self.find(a), self.find(b));
        if a != b {
            self.0[a] = b;
        }
    }
}

type Cell = [i64; 3];

fn cell(p: Vec3, size: f64) -> Cell {
    [
        (p.x / size).floor() as i64,
        (p.y / size).floor() as i64,
        (p.z / size).floor() as i64,
    ]
}

/// Distance from `q` to a polyline, and how far along it (0..1) the nearest point lies.
fn nearest_on(poly: &[Vec3], q: Vec3) -> (f64, f64) {
    let total: f64 = poly.windows(2).map(|w| (w[1] - w[0]).length()).sum();
    let mut best = (f64::MAX, 0.0);
    let mut run = 0.0;
    for w in poly.windows(2) {
        let d = w[1] - w[0];
        let l2 = d.dot(d);
        let t = if l2 > 0.0 {
            ((q - w[0]).dot(d) / l2).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let dist = (q - (w[0] + d * t)).length();
        if dist < best.0 {
            best = (dist, (run + t * l2.sqrt()) / total.max(1e-300));
        }
        run += l2.sqrt();
    }
    best
}

/// Points of `e` at the fractions `fs` of its parameter range.
fn at_fractions(e: &Edge, fs: &[f64]) -> Vec<Vec3> {
    let (ta, tb) = e.range();
    fs.iter()
        .map(|f| e.curve.point(ta + (tb - ta) * f))
        .collect()
}

/// The parameter of `e`'s curve at `p`, when `p` lies on the edge within `tol` and away from
/// its ends.
fn inside(e: &Edge, p: Vec3, tol: f64) -> Option<f64> {
    if (p - e.start).length() <= tol || (p - e.end).length() <= tol {
        return None;
    }
    let (ta, tb) = e.range();
    let (lo, hi) = (ta.min(tb), ta.max(tb));
    let mut t = e.curve.inverse(p);
    if let Some(per) = e.curve.period() {
        t = lo + (t - lo).rem_euclid(per);
    }
    let q = e.curve.point(t);
    ((q - p).length() <= tol && t > lo && t < hi).then_some(t)
}

/// The pieces of `e` between the points `cuts` (curve parameters with their points, in the
/// order they lie along the edge).
pub(crate) fn pieces(e: &Edge, cuts: &[(f64, Vec3)]) -> Vec<Arc<Edge>> {
    let (ta, tb) = e.range();
    let mut stops = vec![(ta, e.start)];
    stops.extend_from_slice(cuts);
    stops.push((tb, e.end));
    stops
        .windows(2)
        .map(|w| {
            let ((t0, a), (t1, b)) = (w[0], w[1]);
            let curve = match &e.curve {
                // a polyline's edge is all of it: each piece gets its own points
                Curve::Polyline(pts) => {
                    let (lo, hi) = (t0.min(t1), t0.max(t1));
                    let mut part = vec![e.curve.point(lo)];
                    part.extend(
                        (lo.floor() as usize + 1..pts.len())
                            .take_while(|&k| (k as f64) < hi)
                            .map(|k| pts[k]),
                    );
                    part.push(e.curve.point(hi));
                    Curve::Polyline(Arc::new(part))
                }
                c => c.clone(),
            };
            Arc::new(Edge::new(curve, a, b, e.same_sense()).like(e))
        })
        .collect()
}

/// Split the free edges (those one face alone uses) that vertices of other free edges lie
/// inside (T-junctions: one face's edge running along the edges of two others), at those
/// vertices, so the pieces can be shared. Returns the number of edges split.
pub fn split_at_vertices(faces: &mut [Face], tol: f64) -> usize {
    let mut uses: HashMap<*const Edge, (Arc<Edge>, usize)> = HashMap::new();
    let mut order: Vec<*const Edge> = Vec::new();
    for ce in faces.iter().flat_map(|f| &f.loops).flat_map(|l| &l.coedges) {
        uses.entry(Arc::as_ptr(&ce.edge))
            .or_insert_with(|| {
                order.push(Arc::as_ptr(&ce.edge));
                (ce.edge.clone(), 0)
            })
            .1 += 1;
    }
    let edges: Vec<Arc<Edge>> = order
        .iter()
        .filter(|k| uses[*k].1 == 1)
        .map(|k| uses[k].0.clone())
        .collect();
    // the vertices, by x, to find those in an edge's box
    let mut verts: Vec<Vec3> = edges.iter().flat_map(|e| [e.start, e.end]).collect();
    verts.sort_by(|a, b| a.x.total_cmp(&b.x));
    let mut split: HashMap<*const Edge, Vec<Arc<Edge>>> = HashMap::new();
    for e in &edges {
        let poly = e.polyline(tol);
        let (mut lo, mut hi) = (poly[0], poly[0]);
        for q in &poly {
            lo = Vec3::new(lo.x.min(q.x), lo.y.min(q.y), lo.z.min(q.z));
            hi = Vec3::new(hi.x.max(q.x), hi.y.max(q.y), hi.z.max(q.z));
        }
        let from = verts.partition_point(|v| v.x < lo.x - tol);
        let mut cuts: Vec<(f64, Vec3)> = Vec::new();
        for v in verts[from..].iter().take_while(|v| v.x <= hi.x + tol) {
            if v.y < lo.y - tol || v.y > hi.y + tol || v.z < lo.z - tol || v.z > hi.z + tol {
                continue;
            }
            if cuts.iter().any(|c| (c.1 - *v).length() <= tol) {
                continue;
            }
            if let Some(t) = inside(e, *v, tol) {
                cuts.push((t, *v));
            }
        }
        if cuts.is_empty() {
            continue;
        }
        let (ta, tb) = e.range();
        cuts.sort_by(|a, b| {
            if tb >= ta {
                a.0.total_cmp(&b.0)
            } else {
                b.0.total_cmp(&a.0)
            }
        });
        split.insert(Arc::as_ptr(e), pieces(e, &cuts));
    }
    if split.is_empty() {
        return 0;
    }
    for lp in faces.iter_mut().flat_map(|f| &mut f.loops) {
        let mut out = Vec::with_capacity(lp.coedges.len());
        for ce in lp.coedges.drain(..) {
            match split.get(&Arc::as_ptr(&ce.edge)) {
                None => out.push(ce),
                Some(parts) => {
                    let run = |edge: &Arc<Edge>| CoEdge {
                        edge: edge.clone(),
                        forward: ce.forward,
                    };
                    if ce.forward {
                        out.extend(parts.iter().map(run));
                    } else {
                        out.extend(parts.iter().rev().map(run));
                    }
                }
            }
        }
        lp.coedges = out;
    }
    split.len()
}

/// Share the boundary edges that two faces have in common (within `tol`); edges left free
/// that run along several edges of other faces are then split where those end, and their
/// pieces shared. Returns the number of edges shared.
pub fn sew(faces: &mut [Face], tol: f64) -> usize {
    let shared = sew_once(faces, tol);
    if split_at_vertices(faces, tol) == 0 {
        return shared;
    }
    shared + sew_once(faces, tol)
}

/// One pass of [`sew`]: edges with the same ends that lie along each other become one.
fn sew_once(faces: &mut [Face], tol: f64) -> usize {
    // every coedge, and its end points clustered into vertices
    let mut refs = Vec::new();
    for (f, face) in faces.iter().enumerate() {
        for (l, lp) in face.loops.iter().enumerate() {
            for c in 0..lp.coedges.len() {
                refs.push((f, l, c));
            }
        }
    }
    let edge_of =
        |faces: &[Face], r: (usize, usize, usize)| faces[r.0].loops[r.1].coedges[r.2].edge.clone();
    let mut pts = Vec::with_capacity(refs.len() * 2);
    // which coedge (before sharing) each edge came with: its end points are `pts[2k..]`
    let mut owner: HashMap<*const Edge, usize> = HashMap::new();
    for (k, &r) in refs.iter().enumerate() {
        let e = edge_of(faces, r);
        pts.push(e.start);
        pts.push(e.end);
        owner.entry(Arc::as_ptr(&e)).or_insert(k);
    }
    let mut grid: HashMap<Cell, Vec<usize>> = HashMap::new();
    for (i, p) in pts.iter().enumerate() {
        grid.entry(cell(*p, tol)).or_default().push(i);
    }
    let mut dsu = Dsu::new(pts.len());
    for (i, p) in pts.iter().enumerate() {
        let c = cell(*p, tol);
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    if let Some(list) = grid.get(&[c[0] + dx, c[1] + dy, c[2] + dz]) {
                        for &j in list {
                            if j < i && (pts[j] - *p).length() <= tol {
                                dsu.union(i, j);
                            }
                        }
                    }
                }
            }
        }
    }
    let mut by_ends: HashMap<(usize, usize), Vec<usize>> = HashMap::new();
    for k in 0..refs.len() {
        let (a, b) = (dsu.find(2 * k), dsu.find(2 * k + 1));
        by_ends.entry((a.min(b), a.max(b))).or_default().push(k);
    }
    let mut shared = 0;
    let mut matched = vec![false; refs.len()];
    let mut keys: Vec<_> = by_ends.keys().copied().collect();
    keys.sort_unstable();
    for key in keys {
        let list = &by_ends[&key];
        for (x, &i) in list.iter().enumerate() {
            if matched[i] {
                continue;
            }
            let ei = edge_of(faces, refs[i]);
            let len = ei
                .polyline(tol)
                .windows(2)
                .map(|w| (w[1] - w[0]).length())
                .sum::<f64>();
            let near = tol.max(len * 1e-3);
            let probes = at_fractions(&ei, &[0.25, 0.5, 0.75]);
            for &j in &list[x + 1..] {
                if matched[j] || refs[j].0 == refs[i].0 {
                    continue;
                }
                let ej = edge_of(faces, refs[j]);
                if Arc::ptr_eq(&ei, &ej) {
                    continue;
                }
                let poly = ej.polyline(tol.min(len * 1e-3).max(1e-12));
                let hits: Vec<(f64, f64)> = probes.iter().map(|q| nearest_on(&poly, *q)).collect();
                if hits.iter().any(|h| h.0 > near) {
                    continue;
                }
                // do they run the same way?
                let same = if key.0 == key.1 {
                    hits[0].1 < hits[2].1
                } else {
                    dsu.find(2 * i) == dsu.find(2 * j)
                };
                let (f, l, c) = refs[j];
                let ce = &mut faces[f].loops[l].coedges[c];
                *ce = CoEdge {
                    edge: ei.clone(),
                    forward: if same { ce.forward } else { !ce.forward },
                };
                matched[i] = true;
                matched[j] = true;
                shared += 1;
                break;
            }
        }
    }
    // one point per vertex: edge ends move to the mean of their cluster, so neighbouring faces
    // meet at exactly the same corners (senders keep them apart by up to their tolerance)
    let mut sum: HashMap<usize, (Vec3, f64)> = HashMap::new();
    for (i, p) in pts.iter().enumerate() {
        let e = sum.entry(dsu.find(i)).or_insert((Vec3::ZERO, 0.0));
        *e = (e.0 + *p, e.1 + 1.0);
    }
    let mut rebuilt: HashMap<*const Edge, Arc<Edge>> = HashMap::new();
    for &(f, l, c) in &refs {
        let ce = &mut faces[f].loops[l].coedges[c];
        let key = Arc::as_ptr(&ce.edge);
        let Some(&k) = owner.get(&key) else {
            continue;
        };
        let edge = rebuilt.entry(key).or_insert_with(|| {
            let mean = |i: usize, dsu: &mut Dsu| {
                let (s, n) = sum[&dsu.find(i)];
                s / n
            };
            let (s, t) = (mean(2 * k, &mut dsu), mean(2 * k + 1, &mut dsu));
            let e = &ce.edge;
            Arc::new(Edge::new(e.curve.clone(), s, t, e.same_sense()))
        });
        ce.edge = edge.clone();
    }
    shared
}

/// Groups of faces joined through shared edges.
pub fn components(faces: &[Face]) -> Vec<Vec<usize>> {
    let mut dsu = Dsu::new(faces.len());
    let mut owner: HashMap<*const Edge, usize> = HashMap::new();
    for (f, face) in faces.iter().enumerate() {
        for ce in face.loops.iter().flat_map(|l| &l.coedges) {
            match owner.get(&Arc::as_ptr(&ce.edge)) {
                Some(&g) => dsu.union(f, g),
                None => {
                    owner.insert(Arc::as_ptr(&ce.edge), f);
                }
            }
        }
    }
    let mut groups: HashMap<usize, Vec<usize>> = HashMap::new();
    for f in 0..faces.len() {
        let r = dsu.find(f);
        groups.entry(r).or_default().push(f);
    }
    let mut out: Vec<Vec<usize>> = groups.into_values().collect();
    out.sort_by_key(|g| g[0]);
    out
}

fn reverse_loop(l: &mut crate::Loop) {
    l.coedges.reverse();
    for c in &mut l.coedges {
        c.forward = !c.forward;
    }
}

/// Turn the faces of one body to agree with each other (through their tessellation, so it
/// works whatever their loops say), outwards when they close a volume, and run every loop with
/// its face on the left.
pub fn orient(part: &mut Part) {
    let params = tess::TessParams::for_part(part);
    let (mesh, tags, _) = tess::tessellate_part_tagged(part, &params);
    if mesh.triangles.is_empty() {
        return;
    }
    let diag = mesh
        .bounds()
        .map_or(1.0, |(lo, hi)| (hi - lo).length())
        .max(1e-9);
    let q = diag * 1e-9;
    let key = |p: Vec3| {
        [
            (p.x / q).round() as i64,
            (p.y / q).round() as i64,
            (p.z / q).round() as i64,
        ]
    };
    let mut ids: HashMap<[i64; 3], u32> = HashMap::new();
    let vid: Vec<u32> = mesh
        .vertices
        .iter()
        .map(|p| {
            let n = ids.len() as u32;
            *ids.entry(key(*p)).or_insert(n)
        })
        .collect();
    // mesh edges: which faces use them, in which direction
    let mut uses: HashMap<(u32, u32), Vec<(usize, bool)>> = HashMap::new();
    for (t, tri) in mesh.triangles.iter().enumerate() {
        let f = tags[t] as usize;
        for k in 0..3 {
            let (a, b) = (vid[tri[k] as usize], vid[tri[(k + 1) % 3] as usize]);
            if a != b {
                uses.entry((a.min(b), a.max(b)))
                    .or_default()
                    .push((f, a < b));
            }
        }
    }
    let n = part.faces.len();
    let mut votes: HashMap<(usize, usize), i64> = HashMap::new();
    for u in uses.values() {
        if let [(f, df), (g, dg)] = u[..] {
            if f != g {
                let v = if df == dg { -1 } else { 1 };
                *votes.entry((f.min(g), f.max(g))).or_default() += v;
            }
        }
    }
    let mut nbrs: Vec<Vec<(usize, i64)>> = vec![Vec::new(); n];
    for (&(f, g), &v) in &votes {
        if v != 0 {
            nbrs[f].push((g, v));
            nbrs[g].push((f, v));
        }
    }
    let mut size = vec![0usize; n];
    for &t in &tags {
        size[t as usize] += 1;
    }
    // grow from the largest face, always across the strongest agreement next (a maximum
    // spanning tree), so a few contradicting triangles never outvote a long shared edge
    let mut flip: Vec<Option<bool>> = vec![None; n];
    let mut order: Vec<usize> = (0..n).collect();
    order.sort_by_key(|&f| (std::cmp::Reverse(size[f]), f));
    for &seed in &order {
        if flip[seed].is_some() {
            continue;
        }
        flip[seed] = Some(false);
        let mut heap = std::collections::BinaryHeap::new();
        let push = |heap: &mut std::collections::BinaryHeap<_>, f: usize, nb: &[(usize, i64)]| {
            for &(g, v) in nb {
                heap.push((v.abs(), std::cmp::Reverse(g), f, v < 0));
            }
        };
        push(&mut heap, seed, &nbrs[seed]);
        while let Some((_, std::cmp::Reverse(g), f, against)) = heap.pop() {
            if flip[g].is_none() {
                flip[g] = Some(flip[f].unwrap_or(false) ^ against);
                push(&mut heap, g, &nbrs[g]);
            }
        }
    }
    let flipped = |f: usize| flip[f].unwrap_or(false);
    // a closed body points outwards: its volume comes out positive
    let mut vol = 0.0;
    for (t, tri) in mesh.triangles.iter().enumerate() {
        let [a, b, c] = tri.map(|i| mesh.vertices[i as usize]);
        let v = a.dot(b.cross(c)) / 6.0;
        vol += if flipped(tags[t] as usize) { -v } else { v };
    }
    let open = uses.values().filter(|u| u.len() == 1).count();
    let closed = open * 200 < uses.len();
    let all = closed && vol < 0.0;
    for (f, face) in part.faces.iter_mut().enumerate() {
        if flipped(f) ^ all {
            face.same_sense = !face.same_sense;
        }
    }
    // loops: the triangles of a face run along its boundary with the face on their left
    let mut directed: HashMap<(u32, u32), usize> = HashMap::new();
    for (t, tri) in mesh.triangles.iter().enumerate() {
        for k in 0..3 {
            let (a, b) = (vid[tri[k] as usize], vid[tri[(k + 1) % 3] as usize]);
            directed.insert((a, b), tags[t] as usize);
        }
    }
    for (f, face) in part.faces.iter_mut().enumerate() {
        let turned = flipped(f) ^ all;
        for l in &mut face.loops {
            let mut score = 0i64;
            for ce in &l.coedges {
                let mut pts = ce.edge.polyline(params.deflection);
                if !ce.forward {
                    pts.reverse();
                }
                for w in pts.windows(2) {
                    let (Some(&a), Some(&b)) = (ids.get(&key(w[0])), ids.get(&key(w[1]))) else {
                        continue;
                    };
                    if directed.get(&(a, b)) == Some(&f) {
                        score += 1;
                    } else if directed.get(&(b, a)) == Some(&f) {
                        score -= 1;
                    }
                }
            }
            // the triangles were made before the face turned
            let score = if turned { -score } else { score };
            if score < 0 {
                reverse_loop(l);
            }
        }
    }
}
