//! The straight skeleton of a polygon with holes, and the roof over it.
//!
//! Every edge moves inward at unit speed, parallel to itself; the polygon's corners trace the
//! skeleton's arcs as the wavefront shrinks. Two events change the wavefront: an edge shrinks
//! to nothing (its two corners meet), or a reflex corner runs into an edge across the polygon
//! and splits it. They are taken in time order from a queue (P. Felkel and Š. Obdržálek,
//! "Straight Skeleton Implementation", 1998), each checked when it comes up against the
//! wavefront as it stands then. Each input edge sweeps one face of the skeleton; lifting each
//! node by the time the wavefront reaches it times a slope gives the roof (OpenSCAD's `roof`),
//! every face a plane leaning at the same angle.

use crate::TriMesh;
use nurbix_nurbs::Vec3;
use spade::{ConstrainedDelaunayTriangulation, Point2, Triangulation};
use std::cmp::Ordering;
use std::collections::{BinaryHeap, HashMap};

/// A straight skeleton.
#[derive(Clone, Debug, Default)]
pub struct Skeleton {
    /// The nodes: where they are and the time (inward distance) the wavefront reaches them.
    /// The polygon's own corners come first, at time 0, in the order given (the outline
    /// counterclockwise, the holes clockwise).
    pub nodes: Vec<([f64; 2], f64)>,
    /// Arcs between nodes, with the two input edges whose faces they part.
    pub arcs: Vec<([usize; 2], [usize; 2])>,
    /// Per input edge (the outline's, then each hole's, in order), the face it sweeps: its
    /// nodes in order round it, starting with the edge's own two ends.
    pub faces: Vec<Vec<usize>>,
}

#[derive(Clone, Copy)]
struct Edge {
    a: [f64; 2],
    d: [f64; 2],
    /// Inward unit normal.
    n: [f64; 2],
}

#[derive(Clone, Copy)]
struct Vert {
    /// Where it would have been at time 0: at time t it is at `o + v t`.
    o: [f64; 2],
    v: [f64; 2],
    node: usize,
    left: usize,
    right: usize,
    prev: usize,
    next: usize,
    active: bool,
    reflex: bool,
}

impl Vert {
    fn at(&self, t: f64) -> [f64; 2] {
        [self.o[0] + self.v[0] * t, self.o[1] + self.v[1] * t]
    }
}

fn dot(a: [f64; 2], b: [f64; 2]) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}

fn sub(a: [f64; 2], b: [f64; 2]) -> [f64; 2] {
    [a[0] - b[0], a[1] - b[1]]
}

fn cross(a: [f64; 2], b: [f64; 2]) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}

#[derive(Clone, Copy, Debug)]
enum Kind {
    /// The edge between two neighbouring corners shrinks to nothing.
    Edge(usize, usize),
    /// A reflex corner reaches an edge.
    Split(usize, usize),
}

#[derive(Clone, Copy, Debug)]
struct Event {
    t: f64,
    seq: usize,
    kind: Kind,
}

impl PartialEq for Event {
    fn eq(&self, o: &Self) -> bool {
        self.cmp(o) == Ordering::Equal
    }
}
impl Eq for Event {}
impl PartialOrd for Event {
    fn partial_cmp(&self, o: &Self) -> Option<Ordering> {
        Some(self.cmp(o))
    }
}
impl Ord for Event {
    // (reversed: the heap gives the earliest first; edge events before splits at one time)
    fn cmp(&self, o: &Self) -> Ordering {
        o.t.total_cmp(&self.t)
            .then_with(|| {
                let rank = |k: &Kind| matches!(k, Kind::Split(..)) as u8;
                rank(&o.kind).cmp(&rank(&self.kind))
            })
            .then_with(|| o.seq.cmp(&self.seq))
    }
}

struct Run {
    edges: Vec<Edge>,
    verts: Vec<Vert>,
    nodes: Vec<([f64; 2], f64)>,
    arcs: Vec<([usize; 2], [usize; 2])>,
    queue: BinaryHeap<Event>,
    seq: usize,
    now: f64,
    /// A length for the comparisons, from the polygon's size.
    eps: f64,
}

impl Run {
    /// The velocity of a corner between edges `l` (before it) and `r` (after it): moving
    /// with both at unit speed.
    fn velocity(&self, l: usize, r: usize) -> [f64; 2] {
        let (n1, n2) = (self.edges[l].n, self.edges[r].n);
        let det = cross(n1, n2);
        if det.abs() > 1e-12 {
            [(n2[1] - n1[1]) / det, (n1[0] - n2[0]) / det]
        } else if dot(n1, n2) > 0.0 {
            n1
        } else {
            // edges facing each other: the wavefront is a sliver here, the corner stays
            [0.0, 0.0]
        }
    }

    fn push(&mut self, t: f64, kind: Kind) {
        self.seq += 1;
        self.queue.push(Event {
            t,
            seq: self.seq,
            kind,
        });
    }

    /// When the edge between corners `a` and its next `b` shrinks to nothing.
    fn edge_time(&self, a: usize, b: usize) -> Option<f64> {
        let (va, vb) = (&self.verts[a], &self.verts[b]);
        let d = self.edges[va.right].d;
        let den = dot(sub(va.v, vb.v), d);
        if den <= 1e-12 {
            return None;
        }
        let t = dot(sub(vb.o, va.o), d) / den;
        (t >= self.now - self.eps).then_some(t.max(self.now))
    }

    /// The events of corner `i`: its edges with its neighbours, and if it is reflex where it
    /// meets each other edge's line.
    fn events_of(&mut self, i: usize) {
        let v = self.verts[i];
        if !v.active {
            return;
        }
        if let Some(t) = self.edge_time(v.prev, i) {
            self.push(t, Kind::Edge(v.prev, i));
        }
        if let Some(t) = self.edge_time(i, v.next) {
            self.push(t, Kind::Edge(i, v.next));
        }
        if !v.reflex {
            return;
        }
        for e in 0..self.edges.len() {
            if e == v.left || e == v.right {
                continue;
            }
            let ed = self.edges[e];
            let closing = 1.0 - dot(v.v, ed.n);
            if closing <= 1e-12 {
                continue;
            }
            let t = dot(sub(v.o, ed.a), ed.n) / closing;
            if t >= self.now - self.eps {
                self.push(t.max(self.now), Kind::Split(i, e));
            }
        }
    }

    fn node(&mut self, p: [f64; 2], t: f64) -> usize {
        self.nodes.push((p, t));
        self.nodes.len() - 1
    }

    /// A new corner at node `node` (at `p`, time `t`) between edges `l` and `r`.
    fn corner(&mut self, node: usize, p: [f64; 2], t: f64, l: usize, r: usize) -> usize {
        let v = self.velocity(l, r);
        self.verts.push(Vert {
            o: [p[0] - v[0] * t, p[1] - v[1] * t],
            v,
            node,
            left: l,
            right: r,
            prev: usize::MAX,
            next: usize::MAX,
            active: true,
            reflex: cross(self.edges[l].d, self.edges[r].d) < 0.0,
        });
        self.verts.len() - 1
    }

    fn arc(&mut self, from: usize, to: usize, vert: usize) {
        let v = self.verts[vert];
        self.arcs.push(([from, to], [v.left, v.right]));
    }

    /// A wavefront loop of two corners left: the ridge between them.
    fn close_pair(&mut self, i: usize) {
        let j = self.verts[i].next;
        if !self.verts[i].active || self.verts[j].next != i || i == j {
            return;
        }
        let (ni, nj) = (self.verts[i].node, self.verts[j].node);
        self.arcs
            .push(([ni, nj], [self.verts[i].left, self.verts[i].right]));
        self.verts[i].active = false;
        self.verts[j].active = false;
    }

    fn edge_event(&mut self, a: usize, b: usize, t: f64) {
        let (va, vb) = (self.verts[a], self.verts[b]);
        if !va.active || !vb.active || va.next != b {
            return;
        }
        let (pa, pb) = (va.at(t), vb.at(t));
        let p = [0.5 * (pa[0] + pb[0]), 0.5 * (pa[1] + pb[1])];
        let n = self.node(p, t);
        self.arc(va.node, n, a);
        self.arc(vb.node, n, b);
        self.verts[a].active = false;
        self.verts[b].active = false;
        if va.prev == vb.next {
            // the last three meet
            let c = va.prev;
            if self.verts[c].active {
                self.arc(self.verts[c].node, n, c);
                self.verts[c].active = false;
            }
            return;
        }
        let w = self.corner(n, p, t, va.left, vb.right);
        self.verts[w].prev = va.prev;
        self.verts[w].next = vb.next;
        self.verts[va.prev].next = w;
        self.verts[vb.next].prev = w;
        if self.verts[self.verts[w].next].next == w {
            self.close_pair(w);
            return;
        }
        self.events_of(w);
    }

    fn split_event(&mut self, i: usize, e: usize, t: f64) {
        let v = self.verts[i];
        if !v.active {
            return;
        }
        let x = v.at(t);
        let d = self.edges[e].d;
        let sx = dot(x, d);
        // the piece of edge `e` that is there at that time and holds the point
        let piece = (0..self.verts.len()).find(|&u| {
            let vu = &self.verts[u];
            if !vu.active || vu.right != e || u == i || vu.next == i {
                return false;
            }
            let w = &self.verts[vu.next];
            if w.left != e {
                return false;
            }
            let (su, sw) = (dot(vu.at(t), d), dot(w.at(t), d));
            su - self.eps <= sx && sx <= sw + self.eps
        });
        let Some(u) = piece else {
            return;
        };
        let w = self.verts[u].next;
        let n = self.node(x, t);
        self.arc(v.node, n, i);
        self.verts[i].active = false;
        let v1 = self.corner(n, x, t, v.left, e);
        let v2 = self.corner(n, x, t, e, v.right);
        // v.prev … v1 → w … u → v2 … v.next
        self.verts[v1].prev = v.prev;
        self.verts[v1].next = w;
        self.verts[v.prev].next = v1;
        self.verts[w].prev = v1;
        self.verts[v2].prev = u;
        self.verts[v2].next = v.next;
        self.verts[u].next = v2;
        self.verts[v.next].prev = v2;
        for k in [v1, v2] {
            if self.verts[self.verts[k].next].next == k {
                self.close_pair(k);
            }
        }
        for k in [v1, v2] {
            self.events_of(k);
        }
    }
}

/// The signed area of a ring (positive counterclockwise).
fn ring_area(r: &[[f64; 2]]) -> f64 {
    (0..r.len())
        .map(|i| cross(r[i], r[(i + 1) % r.len()]))
        .sum::<f64>()
        * 0.5
}

/// The straight skeleton of the polygon `outer` with `holes` (either way round each; no
/// repeated last point); `None` when it has fewer than three corners, an edge of no length,
/// or a face does not close (a polygon crossing itself).
pub fn skeleton(outer: &[[f64; 2]], holes: &[Vec<[f64; 2]>]) -> Option<Skeleton> {
    // the outline counterclockwise, the holes clockwise: the inside on every edge's left
    let mut rings: Vec<Vec<[f64; 2]>> = Vec::new();
    for (k, r) in std::iter::once(outer)
        .chain(holes.iter().map(|h| h.as_slice()))
        .enumerate()
    {
        if r.len() < 3 {
            return None;
        }
        let mut r = r.to_vec();
        if (ring_area(&r) > 0.0) != (k == 0) {
            r.reverse();
        }
        rings.push(r);
    }
    let size = rings
        .iter()
        .flatten()
        .fold(0.0f64, |m, p| m.max(p[0].abs()).max(p[1].abs()))
        .max(1e-12);
    let mut run = Run {
        edges: Vec::new(),
        verts: Vec::new(),
        nodes: Vec::new(),
        arcs: Vec::new(),
        queue: BinaryHeap::new(),
        seq: 0,
        now: 0.0,
        eps: size * 1e-9,
    };
    // edges and corners, ring by ring (edge k runs from corner k to the next)
    for r in &rings {
        let base = run.edges.len();
        for i in 0..r.len() {
            let (a, b) = (r[i], r[(i + 1) % r.len()]);
            let l = dot(sub(b, a), sub(b, a)).sqrt();
            if l <= size * 1e-12 {
                return None;
            }
            let d = [(b[0] - a[0]) / l, (b[1] - a[1]) / l];
            run.edges.push(Edge {
                a,
                d,
                n: [-d[1], d[0]],
            });
        }
        let m = r.len();
        for (i, &p) in r.iter().enumerate() {
            let node = run.node(p, 0.0);
            let (l, rr) = (base + (i + m - 1) % m, base + i);
            let v = run.corner(node, p, 0.0, l, rr);
            debug_assert_eq!(v, base + i);
        }
        for i in 0..m {
            run.verts[base + i].prev = base + (i + m - 1) % m;
            run.verts[base + i].next = base + (i + 1) % m;
        }
    }
    for i in 0..run.verts.len() {
        run.events_of(i);
    }
    let mut guard = 0usize;
    while let Some(ev) = run.queue.pop() {
        guard += 1;
        if guard > 4_000_000 {
            return None;
        }
        run.now = run.now.max(ev.t);
        match ev.kind {
            Kind::Edge(a, b) => run.edge_event(a, b, ev.t),
            Kind::Split(i, e) => run.split_event(i, e, ev.t),
        }
    }
    // nodes where others are are one: events at one place and time, taken one after another,
    // leave arcs of no length between them (whose faces say nothing)
    let tol = size * 1e-9;
    let key = |p: [f64; 2]| ((p[0] / tol).round() as i64, (p[1] / tol).round() as i64);
    let mut at: HashMap<(i64, i64), Vec<usize>> = HashMap::new();
    let mut canon: Vec<usize> = Vec::with_capacity(run.nodes.len());
    let mut nodes: Vec<([f64; 2], f64)> = Vec::new();
    for &(p, t) in &run.nodes {
        let (kx, ky) = key(p);
        let found = (-1..=1)
            .flat_map(|dx| (-1..=1).map(move |dy| (kx + dx, ky + dy)))
            .filter_map(|k| at.get(&k))
            .flatten()
            .copied()
            .find(|&j| {
                let q = nodes[j].0;
                (p[0] - q[0]).abs() <= tol && (p[1] - q[1]).abs() <= tol
            });
        let id = found.unwrap_or_else(|| {
            nodes.push((p, t));
            at.entry((kx, ky)).or_default().push(nodes.len() - 1);
            nodes.len() - 1
        });
        canon.push(id);
    }
    let mut arcs: Vec<([usize; 2], [usize; 2])> = Vec::new();
    for &([p, q], f) in &run.arcs {
        let (p, q) = (canon[p], canon[q]);
        if p != q {
            arcs.push(([p, q], f));
        }
    }
    // each edge's face: from its end round to its start along the arcs that border it
    let n_edges = run.edges.len();
    let mut by_face: Vec<Vec<usize>> = vec![Vec::new(); n_edges];
    for (k, (_, f)) in arcs.iter().enumerate() {
        by_face[f[0]].push(k);
        if f[1] != f[0] {
            by_face[f[1]].push(k);
        }
    }
    let mut ring_of = Vec::new();
    for r in &rings {
        let base = ring_of.len();
        for i in 0..r.len() {
            ring_of.push((base + i, base + (i + 1) % r.len()));
        }
    }
    let mut faces = Vec::with_capacity(n_edges);
    for (e, &(s, end)) in ring_of.iter().enumerate() {
        let (s, end) = (canon[s], canon[end]);
        let mut lp = vec![s, end];
        let mut used = vec![false; by_face[e].len()];
        let mut at = end;
        while at != s {
            let next = by_face[e].iter().enumerate().find_map(|(k, &a)| {
                let [p, q] = arcs[a].0;
                if used[k] {
                    None
                } else if p == at {
                    Some((k, q))
                } else if q == at {
                    Some((k, p))
                } else {
                    None
                }
            });
            let (k, to) = next?;
            used[k] = true;
            if to != s {
                lp.push(to);
            }
            at = to;
            if lp.len() > nodes.len() + 2 {
                return None;
            }
        }
        faces.push(lp);
    }
    Some(Skeleton { nodes, arcs, faces })
}

/// The constrained Delaunay triangles of the polygon `loops` (node indices into `pts`;
/// holes among them, by the even-odd rule), turned counterclockwise.
fn triangulate(pts: &[[f64; 2]], loops: &[Vec<usize>]) -> Option<Vec<[usize; 3]>> {
    let mut cdt = ConstrainedDelaunayTriangulation::<Point2<f64>>::new();
    let mut handle: HashMap<usize, spade::handles::FixedVertexHandle> = HashMap::new();
    let mut node_of: HashMap<usize, usize> = HashMap::new();
    for l in loops {
        for &i in l {
            if handle.contains_key(&i) {
                continue;
            }
            let before = cdt.num_vertices();
            let h = cdt.insert(Point2::new(pts[i][0], pts[i][1])).ok()?;
            if cdt.num_vertices() == before {
                // a node where another is: they share the vertex
                node_of.entry(h.index()).or_insert(i);
            } else {
                node_of.insert(h.index(), i);
            }
            handle.insert(i, h);
        }
    }
    for l in loops {
        for k in 0..l.len() {
            let (a, b) = (handle[&l[k]], handle[&l[(k + 1) % l.len()]]);
            if a != b && !cdt.exists_constraint(a, b) {
                if !cdt.can_add_constraint(a, b) {
                    return None;
                }
                cdt.add_constraint(a, b);
            }
        }
    }
    let polys: Vec<Vec<[f64; 2]>> = loops
        .iter()
        .map(|l| {
            let mut v: Vec<[f64; 2]> = l.iter().map(|&i| pts[i]).collect();
            v.push(v[0]);
            v
        })
        .collect();
    let mut out = Vec::new();
    for f in cdt.inner_faces() {
        let vs = f.vertices().map(|v| node_of[&v.fix().index()]);
        let [a, b, c] = vs.map(|i| pts[i]);
        let area = cross(sub(b, a), sub(c, a));
        if area.abs() <= 1e-300 {
            continue;
        }
        let q = [(a[0] + b[0] + c[0]) / 3.0, (a[1] + b[1] + c[1]) / 3.0];
        if !crate::drawing::inside(&polys, q) {
            continue;
        }
        out.push(if area > 0.0 {
            vs
        } else {
            [vs[0], vs[2], vs[1]]
        });
    }
    Some(out)
}

/// The triangles filling the closed outlines `loops` (holes among them, by the even-odd rule);
/// `None` when they cross.
pub fn fill(loops: &[Vec<[f64; 2]>]) -> Option<Vec<[[f64; 2]; 3]>> {
    let mut pts = Vec::new();
    let mut rings = Vec::new();
    for l in loops.iter().filter(|l| l.len() >= 3) {
        let first = pts.len();
        pts.extend(l.iter().copied());
        rings.push((first..pts.len()).collect::<Vec<usize>>());
    }
    let tris = triangulate(&pts, &rings)?;
    Some(tris.into_iter().map(|t| t.map(|i| pts[i])).collect())
}

/// The roof over the polygon `outer` with `holes`: each face of its straight skeleton lifted
/// to lean at `angle` degrees (a node `t` in from the outline stands `t · tan(angle)` high),
/// closed underneath by the polygon itself; `None` when the skeleton cannot be made.
pub fn roof(outer: &[[f64; 2]], holes: &[Vec<[f64; 2]>], angle: f64) -> Option<TriMesh> {
    let sk = skeleton(outer, holes)?;
    let slope = angle.clamp(1.0, 89.0).to_radians().tan();
    let pts: Vec<[f64; 2]> = sk.nodes.iter().map(|n| n.0).collect();
    let mut mesh = TriMesh {
        vertices: sk
            .nodes
            .iter()
            .map(|(p, t)| Vec3::new(p[0], p[1], t * slope))
            .collect(),
        ..TriMesh::default()
    };
    for f in &sk.faces {
        mesh.triangles.extend(
            triangulate(&pts, std::slice::from_ref(f))?
                .into_iter()
                .map(|t| t.map(|i| i as u32)),
        );
    }
    // underneath: the polygon's corners (each face's first node), facing down
    let mut loops = Vec::new();
    let mut first = 0;
    for r in std::iter::once(outer.len()).chain(holes.iter().map(|h| h.len())) {
        loops.push(
            sk.faces[first..first + r]
                .iter()
                .map(|f| f[0])
                .collect::<Vec<usize>>(),
        );
        first += r;
    }
    mesh.triangles.extend(
        triangulate(&pts, &loops)?
            .into_iter()
            .map(|[a, b, c]| [a as u32, c as u32, b as u32]),
    );
    Some(mesh)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn closed(m: &TriMesh) -> bool {
        let mut m = m.clone();
        m.weld(1e-9);
        m.is_watertight()
    }

    /// Every node of each face as far from its edge's line as its time: each face a plane
    /// leaning at the one angle over its edge.
    fn faces_lean_alike(sk: &Skeleton, rings: &[Vec<[f64; 2]>]) {
        let mut edges = Vec::new();
        for (k, r) in rings.iter().enumerate() {
            let mut r = r.clone();
            if (ring_area(&r) > 0.0) != (k == 0) {
                r.reverse();
            }
            for i in 0..r.len() {
                edges.push((r[i], r[(i + 1) % r.len()]));
            }
        }
        assert_eq!(sk.faces.len(), edges.len());
        for (f, (a, b)) in sk.faces.iter().zip(&edges) {
            let d = sub(*b, *a);
            let l = dot(d, d).sqrt();
            let n = [-d[1] / l, d[0] / l];
            for &i in f {
                let (p, t) = sk.nodes[i];
                assert!(
                    (dot(sub(p, *a), n) - t).abs() < 1e-7,
                    "node {i} {p:?} t {t}"
                );
            }
        }
    }

    #[test]
    fn the_roof_of_a_convex_polygon_stands_at_its_distance_from_the_outline() {
        let hexagon = [
            [0.0, 0.0],
            [12.0, -1.0],
            [17.0, 6.0],
            [14.0, 13.0],
            [3.0, 14.0],
            [-3.0, 7.0],
        ];
        let sk = skeleton(&hexagon, &[]).unwrap();
        faces_lean_alike(&sk, &[hexagon.to_vec()]);
        let m = roof(&hexagon, &[], 45.0).unwrap();
        assert!(closed(&m));
        // the volume under the distance from the outline, summed over a fine grid
        let dist = |p: [f64; 2]| {
            (0..6)
                .map(|k| {
                    let (a, b) = (hexagon[k], hexagon[(k + 1) % 6]);
                    let d = sub(b, a);
                    cross(d, sub(p, a)) / dot(d, d).sqrt()
                })
                .fold(f64::MAX, f64::min)
        };
        let h = 0.05;
        let mut vol = 0.0;
        for i in 0..((20.0 / h) as usize) {
            for j in 0..((15.0 / h) as usize) {
                let p = [-3.0 + (i as f64 + 0.5) * h, -1.0 + (j as f64 + 0.5) * h];
                vol += dist(p).max(0.0) * h * h;
            }
        }
        assert!(
            (m.signed_volume() - vol).abs() < 1e-3 * vol,
            "{} vs {vol}",
            m.signed_volume()
        );
    }

    #[test]
    fn a_rectangle_has_a_ridge_and_a_hipped_roof() {
        let rect = [[0.0, 0.0], [20.0, 0.0], [20.0, 10.0], [0.0, 10.0]];
        let sk = skeleton(&rect, &[]).unwrap();
        // the ridge from (5, 5) to (15, 5), at time 5
        let ridge = sk.arcs.iter().find(|(n, _)| {
            let (a, b) = (sk.nodes[n[0]], sk.nodes[n[1]]);
            a.1 > 0.0 && b.1 > 0.0 && (a.0[0] - b.0[0]).abs() > 1.0
        });
        let ([a, b], _) = ridge.unwrap();
        let (pa, pb) = (sk.nodes[*a].0, sk.nodes[*b].0);
        let xs = (pa[0].min(pb[0]), pa[0].max(pb[0]));
        assert!(
            (xs.0 - 5.0).abs() < 1e-9 && (xs.1 - 15.0).abs() < 1e-9,
            "{xs:?}"
        );
        assert!((pa[1] - 5.0).abs() < 1e-9 && (pb[1] - 5.0).abs() < 1e-9);
        // two trapezoids and two triangles
        let mut sizes: Vec<usize> = sk.faces.iter().map(|f| f.len()).collect();
        sizes.sort_unstable();
        assert_eq!(sizes, vec![3, 3, 4, 4]);
        // at 45°, 5 high; volume of a hipped roof: the box 20 × 10 × 5 less the slopes
        let m = roof(&rect, &[], 45.0).unwrap();
        assert!(closed(&m));
        let top = m.vertices.iter().map(|v| v.z).fold(0.0, f64::max);
        assert!((top - 5.0).abs() < 1e-9);
        // (a prism of the triangle 10 wide 5 high along the 10 long ridge, and a pyramid of
        // the two ends together: 10 × 10 base, 5 high)
        let want = 0.5 * 10.0 * 5.0 * 10.0 + 10.0 * 10.0 * 5.0 / 3.0;
        assert!(
            (m.signed_volume() - want).abs() < 1e-6,
            "{}",
            m.signed_volume()
        );
    }

    #[test]
    fn a_square_comes_to_a_point_and_an_l_splits_at_its_reflex_corner() {
        let sq = [[0.0, 0.0], [4.0, 0.0], [4.0, 4.0], [0.0, 4.0]];
        let m = roof(&sq, &[], 45.0).unwrap();
        assert!(closed(&m));
        assert!((m.signed_volume() - 16.0 * 2.0 / 3.0).abs() < 1e-9);
        // an L: six faces, every node no farther in than the L's arms allow
        let l = [
            [0.0, 0.0],
            [30.0, 0.0],
            [30.0, 10.0],
            [10.0, 10.0],
            [10.0, 30.0],
            [0.0, 30.0],
        ];
        let sk = skeleton(&l, &[]).unwrap();
        assert_eq!(sk.faces.len(), 6);
        faces_lean_alike(&sk, &[l.to_vec()]);
        assert!(sk.nodes.iter().all(|n| n.1 <= 5.0 + 1e-9));
        let m = roof(&l, &[], 45.0).unwrap();
        assert!(closed(&m));
        // its roof: every point as high as its distance in from the outline (at 45°)
        let seg = |p: [f64; 2], a: [f64; 2], b: [f64; 2]| {
            let ab = sub(b, a);
            let t = (dot(sub(p, a), ab) / dot(ab, ab)).clamp(0.0, 1.0);
            let q = [a[0] + ab[0] * t, a[1] + ab[1] * t];
            dot(sub(p, q), sub(p, q)).sqrt()
        };
        for v in &m.vertices {
            let d = (0..6)
                .map(|k| seg([v.x, v.y], l[k], l[(k + 1) % 6]))
                .fold(f64::MAX, f64::min);
            assert!((v.z - d).abs() < 1e-9, "{v:?} vs {d}");
        }
    }

    #[test]
    fn a_frame_round_a_hole_and_a_star_with_reflex_corners() {
        // a square ring 20 wide round a 10 hole: the wavefront from both sides meets 2.5 in
        let outer = [[0.0, 0.0], [20.0, 0.0], [20.0, 20.0], [0.0, 20.0]];
        let hole = vec![[5.0, 5.0], [15.0, 5.0], [15.0, 15.0], [5.0, 15.0]];
        let sk = skeleton(&outer, std::slice::from_ref(&hole)).unwrap();
        assert_eq!(sk.faces.len(), 8);
        faces_lean_alike(&sk, &[outer.to_vec(), hole.clone()]);
        let deepest = sk.nodes.iter().map(|n| n.1).fold(0.0, f64::max);
        assert!((deepest - 2.5).abs() < 1e-9, "{deepest}");
        let m = roof(&outer, &[hole], 45.0).unwrap();
        assert!(closed(&m));
        // a ridge 2.5 high all round the middle of the frame: a frame 5 wide, 2.5 high,
        // 60 long along its middle line (its corners' hips as long as their mitres)
        assert!(
            (m.signed_volume() - 0.5 * 5.0 * 2.5 * 60.0).abs() < 1e-6,
            "{}",
            m.signed_volume()
        );
        // a five-pointed star: five reflex corners each splitting an edge
        let star: Vec<[f64; 2]> = (0..10)
            .map(|k| {
                let a = std::f64::consts::TAU * k as f64 / 10.0 + 0.3;
                let r = if k % 2 == 0 { 10.0 } else { 4.0 };
                [r * a.cos(), r * a.sin()]
            })
            .collect();
        faces_lean_alike(&skeleton(&star, &[]).unwrap(), std::slice::from_ref(&star));
        let m = roof(&star, &[], 30.0).unwrap();
        assert!(closed(&m));
        assert!(m.signed_volume() > 0.0);
        // an irregular polygon with reflex corners and a hole off the middle
        let blob = vec![
            [0.0, 0.0],
            [9.0, 1.0],
            [11.0, 6.0],
            [16.0, 4.0],
            [19.0, 12.0],
            [12.0, 17.0],
            [7.0, 11.0],
            [2.0, 15.0],
            [-2.0, 8.0],
        ];
        let hole = vec![[2.0, 4.0], [5.0, 3.5], [5.5, 7.0], [2.5, 7.5]];
        let sk = skeleton(&blob, std::slice::from_ref(&hole)).unwrap();
        faces_lean_alike(&sk, &[blob.clone(), hole.clone()]);
        // the faces tile the polygon: each counterclockwise, their areas adding up to it
        let face_area = |f: &Vec<usize>| {
            let r: Vec<[f64; 2]> = f.iter().map(|&i| sk.nodes[i].0).collect();
            ring_area(&r)
        };
        assert!(sk.faces.iter().all(|f| face_area(f) > 0.0));
        let total: f64 = sk.faces.iter().map(face_area).sum();
        let want = ring_area(&blob).abs() - ring_area(&hole).abs();
        assert!((total - want).abs() < 1e-9 * want, "{total} vs {want}");
        let m = roof(&blob, &[hole], 45.0).unwrap();
        assert!(closed(&m));
        assert!(m.signed_volume() > 0.0);
    }
}
