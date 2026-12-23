//! What a boolean through triangles leaves a chord's sag off the faces, put back on them.
//!
//! The mesh's borders follow the chords of its triangles: a corner is where two planes of
//! triangles cross, a tenth of a millimetre off in a part half a metre long, and an edge no cut
//! came near is a row of straight bits. Which faces meet where is known, though, and so is what
//! they were: a corner goes where its faces (or an edge of an operand and a face) cross, an edge
//! of an operand is taken as it was, and any other edge is walked anew on its two surfaces.

use super::{analytic_conic, tri_area, weld_tagged};
use crate::geom::{Curve, Surface};
use crate::topo::{CoEdge, Edge, Face, Loop, Part};
use nurbix_nurbs::Vec3;
use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};
use std::sync::Arc;

type Key = [u64; 3];

fn key(p: Vec3) -> Key {
    [p.x, p.y, p.z].map(|x| (x + 0.0).to_bits())
}

fn unit(v: Vec3) -> Vec3 {
    v * (1.0 / v.length().max(1e-300))
}

/// The foot of `q` on `s` and the normal there; `h` keeps the parameters from call to call.
fn foot(s: &Surface, q: Vec3, h: &mut Option<(f64, f64)>) -> (Vec3, Vec3) {
    let (u, v) = s.inverse(q, *h);
    *h = Some((u, v));
    (s.point(u, v), s.normal(u, v))
}

/// Where the curve crosses the surface next to `p`.
fn piercing(c: &Curve, s: &Surface, p: Vec3, eps: f64) -> Option<Vec3> {
    let mut h = None;
    let mut q = c.point(c.inverse(p));
    for _ in 0..20 {
        let (f, n) = foot(s, q, &mut h);
        let off = (q - f).dot(n);
        if (q - f).length() <= eps {
            return Some(q);
        }
        let t = unit(c.tangent(c.inverse(q)));
        let steep = t.dot(n);
        if steep.abs() < 0.02 {
            return None;
        }
        q = c.point(c.inverse(q - t * (off / steep)));
    }
    None
}

/// Where three surfaces meet next to `p`.
fn corner(s: [&Surface; 3], p: Vec3, eps: f64) -> Option<Vec3> {
    let mut h = [None; 3];
    let mut q = p;
    for _ in 0..20 {
        let f: Vec<(Vec3, Vec3)> = (0..3).map(|k| foot(s[k], q, &mut h[k])).collect();
        if f.iter().all(|(o, _)| (q - *o).length() <= eps) {
            return Some(q);
        }
        let [a, b, c] = [f[0].1, f[1].1, f[2].1];
        let det = a.dot(b.cross(c));
        if det.abs() < 0.02 {
            return None;
        }
        let d = |k: usize| (f[k].0 - q).dot(f[k].1);
        q += (b.cross(c) * d(0) + c.cross(a) * d(1) + a.cross(b) * d(2)) * (1.0 / det);
    }
    None
}

/// The point next to `p` on both surfaces.
fn on_both(s: [&Surface; 2], p: Vec3, h: &mut [Option<(f64, f64)>; 2], eps: f64) -> Option<Vec3> {
    let mut q = p;
    for _ in 0..12 {
        let ((pa, na), (pb, nb)) = (foot(s[0], q, &mut h[0]), foot(s[1], q, &mut h[1]));
        if (q - pa).length() <= eps && (q - pb).length() <= eps {
            return Some(q);
        }
        let c = na.dot(nb);
        let det = 1.0 - c * c;
        if det < 4e-4 {
            return None;
        }
        let (da, db) = ((q - pa).dot(na), (q - pb).dot(nb));
        q = q + na * ((c * db - da) / det) + nb * ((c * da - db) / det);
    }
    None
}

/// How far `p` is from the row of straight bits `pts`.
fn beside(p: Vec3, pts: &[Vec3]) -> f64 {
    pts.windows(2)
        .map(|w| {
            let d = w[1] - w[0];
            let t = ((p - w[0]).dot(d) / d.dot(d).max(1e-300)).clamp(0.0, 1.0);
            (p - (w[0] + d * t)).length()
        })
        .fold(f64::MAX, f64::min)
}

struct Source {
    surfaces: Vec<Surface>,
    /// The operands' edges between two faces (by their tags).
    edges: HashMap<(u32, u32), Vec<Arc<Edge>>>,
    vertices: Vec<Vec3>,
}

impl Source {
    fn new(a: &Part, b: &Part) -> Source {
        let faces: Vec<&Face> = a.faces.iter().chain(&b.faces).collect();
        let mut uses: BTreeMap<*const Edge, (Arc<Edge>, Vec<u32>)> = BTreeMap::new();
        for (t, f) in faces.iter().enumerate() {
            for c in f.loops.iter().flat_map(|l| &l.coedges) {
                let of = uses.entry(Arc::as_ptr(&c.edge));
                of.or_insert_with(|| (c.edge.clone(), Vec::new()))
                    .1
                    .push(t as u32);
            }
        }
        let mut edges: HashMap<(u32, u32), Vec<Arc<Edge>>> = HashMap::new();
        let mut vertices = Vec::new();
        for (e, tags) in uses.into_values() {
            vertices.extend([e.start, e.end]);
            if let [s, t] = tags[..] {
                if s != t {
                    edges.entry((s.min(t), s.max(t))).or_default().push(e);
                }
            }
        }
        Source {
            surfaces: faces.iter().map(|f| f.surface.clone()).collect(),
            edges,
            vertices,
        }
    }

    /// The operands' edge that the row of points `pts` between two faces follows.
    fn edge(&self, tags: [u32; 2], pts: &[Vec3], sag: f64) -> Option<Arc<Edge>> {
        let key = (tags[0].min(tags[1]), tags[0].max(tags[1]));
        let far = |e: &Arc<Edge>| {
            let off = |p: &Vec3| (e.curve.point(e.curve.inverse(*p)) - *p).length();
            pts.iter().map(off).fold(0.0, f64::max)
        };
        let all = self.edges.get(&key)?.iter().map(|e| (far(e), e));
        let (off, e) = all.min_by(|x, y| x.0.total_cmp(&y.0))?;
        (off <= sag).then(|| e.clone())
    }
}

/// `out`, whose faces came from `tags` (the faces of `a`, then those of `b`), with its corners
/// and edges on its faces. Faces that do not close that way keep their borders as they were;
/// `None` where that does not help either.
pub(super) fn settled(out: &Part, tags: &[u32], a: &Part, b: &Part, diag: f64) -> Option<Part> {
    let src = Source::new(a, b);
    let (eps, sag, reach) = (1e-8 * diag, 1e-3 * diag, 4e-3 * diag);
    // the edges, and the faces each is between
    let mut index: HashMap<*const Edge, usize> = HashMap::new();
    let mut edges: Vec<(Arc<Edge>, Vec<u32>)> = Vec::new();
    for (f, &t) in out.faces.iter().zip(tags) {
        for c in f.loops.iter().flat_map(|l| &l.coedges) {
            let k = *index.entry(Arc::as_ptr(&c.edge)).or_insert_with(|| {
                edges.push((c.edge.clone(), Vec::new()));
                edges.len() - 1
            });
            edges[k].1.push(t);
        }
    }
    let pair = |k: usize| match edges[k].1[..] {
        [s, t] if s != t => Some([s, t]),
        _ => None,
    };
    let mesh = |t: u32| matches!(src.surfaces[t as usize], Surface::Mesh(_));
    let rows: Vec<Vec<Vec3>> = (edges.iter())
        .map(|(e, _)| match &e.curve {
            Curve::Polyline(p) => p.to_vec(),
            _ => e.polyline(0.1 * sag),
        })
        .collect();
    let from: Vec<Option<Arc<Edge>>> = (0..edges.len())
        .map(|k| pair(k).and_then(|t| src.edge(t, &rows[k], sag)))
        .collect();

    // the corners
    #[derive(Default)]
    struct Corner {
        tags: BTreeSet<u32>,
        edges: Vec<usize>,
    }
    let mut corners: BTreeMap<Key, (Vec3, Corner)> = BTreeMap::new();
    for (k, (e, t)) in edges.iter().enumerate() {
        for v in [e.start, e.end] {
            let c = &mut corners.entry(key(v)).or_insert((v, Corner::default())).1;
            c.tags.extend(t);
            c.edges.push(k);
        }
    }
    let mut settles: HashMap<Key, Vec3> = HashMap::new();
    for (k, (p, c)) in &corners {
        let surface = |t: u32| &src.surfaces[t as usize];
        if c.tags.iter().any(|&t| mesh(t)) {
            continue;
        }
        let near = src.vertices.iter().map(|v| ((*v - *p).length(), *v));
        let near = near.min_by(|x, y| x.0.total_cmp(&y.0));
        if let Some((_, v)) = near.filter(|n| n.0 <= 100.0 * eps) {
            settles.insert(*k, v);
            continue;
        }
        let on_all = |q: &Vec3| {
            c.tags
                .iter()
                .all(|&t| (foot(surface(t), *q, &mut None).0 - *q).length() <= 100.0 * eps)
        };
        // an edge of an operand cut off by a face, or the corner of three faces
        let cut = c.edges.iter().find_map(|&e| {
            let (e, own) = (from[e].as_ref()?, pair(e)?);
            let other = c.tags.iter().find(|t| !own.contains(t))?;
            piercing(&e.curve, surface(*other), *p, eps)
        });
        let t: Vec<u32> = c.tags.iter().copied().collect();
        let q = cut.or_else(|| match t[..] {
            [s, t] => on_both([surface(s), surface(t)], *p, &mut [None; 2], eps),
            [s, t, u, ..] => corner([surface(s), surface(t), surface(u)], *p, eps),
            _ => None,
        });
        if let Some(q) = q.filter(|q| (*q - *p).length() <= reach && on_all(q)) {
            settles.insert(*k, q);
        }
    }

    // an edge, its corners moved so; `None` where nothing is left of it
    let edge = |k: usize, moved: &HashMap<Key, Vec3>, stay: &HashSet<usize>| {
        let e = &edges[k].0;
        let (Some(tags), row) = (pair(k), &rows[k]) else {
            return Some(e.clone());
        };
        let to = |p: Vec3| moved.get(&key(p)).copied().unwrap_or(p);
        let (s, t) = (to(e.start), to(e.end));
        let closed = key(e.start) == key(e.end);
        if !closed && (s - t).length() < 100.0 * eps {
            return None;
        }
        if tags.iter().any(|&t| mesh(t)) || stay.contains(&k) {
            return Some(e.clone());
        }
        let on = tags.map(|t| &src.surfaces[t as usize]);
        let follows = |n: &Edge| {
            let pts = n.polyline(0.1 * sag);
            row.iter().all(|p| beside(*p, &pts) <= 2.0 * sag)
                && pts.iter().all(|p| beside(*p, row) <= 2.0 * sag)
        };
        let same_way = |n: &Edge| {
            let pts = n.polyline(0.1 * sag);
            let at = |pts: &[Vec3], p: Vec3| {
                let d = |q: &Vec3| (*q - p).length();
                (0..pts.len()).min_by(|&i, &j| d(&pts[i]).total_cmp(&d(&pts[j])))
            };
            let (i, j) = (row.len() / 3, 2 * row.len() / 3);
            i < j && at(&pts, row[i]) < at(&pts, row[j])
        };
        if let Some(o) = &from[k] {
            let whole = |x: Vec3, y: Vec3| (x - s).length() + (y - t).length() < eps;
            let reversed = || {
                let (ta, tb) = o.range();
                Edge::spanning(o.curve.clone(), o.end, o.start, tb, ta)
            };
            let ring = corners[&key(e.start)].1.edges.iter().all(|&x| x == k);
            let round = (o.start - o.end).length() < eps;
            if closed && round && ring {
                // (nothing else ends on it: it may begin where it did)
                for n in [(**o).clone(), reversed()] {
                    if same_way(&n) && follows(&n) {
                        return Some(Arc::new(n));
                    }
                }
            }
            if !closed && whole(o.start, o.end) && follows(o) {
                return Some(o.clone());
            }
            if !closed && whole(o.end, o.start) && follows(&reversed()) {
                return Some(Arc::new(reversed()));
            }
            let on = |p: Vec3| (o.curve.point(o.curve.inverse(p)) - p).length() < 100.0 * eps;
            if !closed && on(s) && on(t) {
                for sense in [true, false] {
                    let n = Edge::new(o.curve.clone(), s, t, sense);
                    if n.same_sense() == sense && follows(&n) {
                        return Some(Arc::new(n));
                    }
                }
            }
        }
        // walked anew on the two surfaces
        let mut h = [None; 2];
        let mut pts = vec![s];
        for p in &row[1..row.len() - 1] {
            let q = on_both(on, *p, &mut h, eps).filter(|q| (*q - *p).length() <= reach);
            pts.push(q.unwrap_or(*p));
        }
        pts.push(t);
        let mut fine = vec![s];
        for w in pts.windows(2) {
            split(on, w[0], w[1], 1e-5 * diag, eps, 6, &mut h, &mut fine);
        }
        let d = t - s;
        let straight = |p: &Vec3| {
            let x = ((*p - s).dot(d) / d.dot(d).max(1e-300)).clamp(0.0, 1.0);
            (*p - (s + d * x)).length() <= 100.0 * eps
        };
        if !closed && fine.iter().all(straight) {
            return Some(Arc::new(Edge::new(
                Curve::Line { o: s, dir: d },
                s,
                t,
                true,
            )));
        }
        let forward = fine.windows(3).all(|w| {
            let (a, b) = (w[1] - w[0], w[2] - w[1]);
            a.length() > eps && b.length() > eps && a.dot(b) > 0.0
        });
        if !forward {
            // (as it was, between its corners)
            let mut row = row.clone();
            let last = row.len() - 1;
            (row[0], row[last]) = (s, t);
            return Some(Arc::new(Edge::new(
                Curve::Polyline(Arc::new(row)),
                s,
                t,
                true,
            )));
        }
        let conic = analytic_conic(&fine, on[0], on[1], true).filter(|c| {
            let off = |p: &Vec3| (c.point(c.inverse(*p)) - *p).length();
            fine.iter().all(|p| off(p) <= 100.0 * eps)
        });
        let curve = conic.unwrap_or_else(|| Curve::Polyline(Arc::new(fine)));
        Some(Arc::new(Edge::new(curve, s, t, true)))
    };

    let mut stay: HashSet<usize> = HashSet::new();
    for _ in 0..5 {
        let made: Vec<Option<Arc<Edge>>> =
            (0..edges.len()).map(|k| edge(k, &settles, &stay)).collect();
        let mut bad: BTreeSet<usize> = (0..edges.len()).filter(|&k| made[k].is_none()).collect();
        if bad.is_empty() {
            let done = with_edges(out, |e| made[index[&Arc::as_ptr(e)]].clone().expect("made"));
            let open = open_faces(&done);
            if open.is_empty() {
                return as_large(out, &done, sag).then_some(done);
            }
            for f in open {
                let own = out.faces[f].loops.iter().flat_map(|l| &l.coedges);
                bad.extend(own.map(|c| index[&Arc::as_ptr(&c.edge)]));
            }
        }
        if bad.iter().all(|k| stay.contains(k)) {
            return None;
        }
        for k in bad {
            stay.insert(k);
            for v in [edges[k].0.start, edges[k].0.end] {
                settles.remove(&key(v));
            }
        }
    }
    None
}

/// The part with each edge exchanged.
fn with_edges(part: &Part, new: impl Fn(&Arc<Edge>) -> Arc<Edge>) -> Part {
    let faces = part.faces.iter().map(|f| Face {
        surface: f.surface.clone(),
        same_sense: f.same_sense,
        loops: (f.loops.iter())
            .map(|l| Loop {
                coedges: (l.coedges.iter())
                    .map(|c| CoEdge {
                        edge: new(&c.edge),
                        forward: c.forward,
                    })
                    .collect(),
            })
            .collect(),
    });
    Part {
        faces: faces.collect(),
        ..part.clone()
    }
}

/// The faces that do not close with their neighbours when tessellated as the program draws them
/// (see [`shown_closed`](super::shown_closed)), or have no triangles.
fn open_faces(part: &Part) -> BTreeSet<usize> {
    let size = part.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
    let params = crate::tess::TessParams::for_part(part);
    let (mesh, tags, _) = crate::tess::tessellate_part_tagged(part, &params);
    let (mesh, tags) = weld_tagged(&mesh, &tags, 1e-7 * size.max(1e-9));
    let mut walks: HashMap<(u32, u32), (i64, Vec<u32>)> = HashMap::new();
    let mut open: BTreeSet<usize> = (0..part.faces.len()).collect();
    for (t, tag) in mesh.triangles.iter().zip(&tags) {
        open.remove(&(*tag as usize));
        for k in 0..3 {
            let (a, b) = (t[k], t[(k + 1) % 3]);
            if a != b {
                let w = walks.entry((a.min(b), a.max(b))).or_default();
                w.0 += if a < b { 1 } else { -1 };
                w.1.push(*tag);
            }
        }
    }
    let loose = walks.values().filter(|w| w.0 != 0);
    open.extend(loose.flat_map(|w| w.1.iter().map(|t| *t as usize)));
    open
}

/// Whether the solid is what it was but for the sag of its triangles.
fn as_large(before: &Part, after: &Part, sag: f64) -> bool {
    let of = |p: &Part| {
        let (m, rep) = crate::tess::tessellate_part(p, &crate::tess::TessParams::for_part(p));
        let area: f64 = m.triangles.iter().map(|t| tri_area(&m, *t)).sum();
        (m.signed_volume(), area, rep.failed_faces)
    };
    let ((v, area, _), (w, new, failed)) = (of(before), of(after));
    failed == 0 && (v - w).abs() <= 0.5 * sag * area && (area - new).abs() <= 0.02 * area
}

/// The points after `a` up to `b`, on both surfaces, so close that the chords between them are
/// `fine` off.
#[allow(clippy::too_many_arguments)]
fn split(
    on: [&Surface; 2],
    a: Vec3,
    b: Vec3,
    fine: f64,
    eps: f64,
    depth: usize,
    h: &mut [Option<(f64, f64)>; 2],
    out: &mut Vec<Vec3>,
) {
    let mid = (a + b) * 0.5;
    let long = (b - a).length();
    if depth > 0 && long > 4.0 * fine {
        if let Some(q) = on_both(on, mid, h, eps).filter(|q| (*q - mid).length() < 0.5 * long) {
            if (q - mid).length() > fine {
                split(on, a, q, fine, eps, depth - 1, h, out);
                split(on, q, b, fine, eps, depth - 1, h, out);
                return;
            }
        }
    }
    out.push(b);
}

#[cfg(test)]
mod tests {
    use super::super::boolean_mesh;
    use super::*;
    use crate::primitives::{box_part, cylinder_part, sphere_part, torus_part};
    use crate::xform::Xform;
    use nurbix_mesh::csg::BoolOp;
    use std::f64::consts::PI;

    fn at(p: Part, x: f64, y: f64, z: f64) -> Part {
        p.transformed(&Xform::translation(Vec3::new(x, y, z)))
    }

    fn volume(p: &Part) -> f64 {
        let t = crate::tess::TessParams {
            deflection: 1e-3,
            ..crate::tess::TessParams::for_part(p)
        };
        let (mut m, rep) = crate::tess::tessellate_part(p, &t);
        m.weld(1e-6);
        assert!(m.is_watertight() && rep.failed_faces == 0);
        m.signed_volume()
    }

    /// The farthest any edge is from the surfaces of its two faces.
    fn off(p: &Part) -> f64 {
        let mut far = 0.0_f64;
        for f in &p.faces {
            for c in f.loops.iter().flat_map(|l| &l.coedges) {
                for q in c.edge.polyline(1e-3) {
                    far = far.max((foot(&f.surface, q, &mut None).0 - q).length());
                }
            }
        }
        far
    }

    /// Through triangles, and yet the borders are the curves the faces meet in: a slanted bore
    /// (ellipses), a cross bore (curves of the fourth degree) and a ball cut into an edge.
    #[test]
    fn borders_cut_through_triangles_lie_on_their_faces() {
        let axis = Vec3::new(1.0, 0.0, 0.0);
        let slanted = cylinder_part(4.0, 80.0).transformed(&Xform::rotation_about(axis, 0.5));
        let block = box_part(60.0, 40.0, 20.0);
        let bored = boolean_mesh(&block, &at(slanted, 30.0, 30.0, -20.0), BoolOp::Subtract);
        let bored = bored.unwrap();
        let ellipses = bored.edges();
        let ellipses = ellipses
            .iter()
            .filter(|e| matches!(e.curve, Curve::Ellipse { .. }));
        assert_eq!(ellipses.count(), 2);
        let want = 48000.0 - PI * 16.0 * 20.0 / 0.5_f64.cos();
        assert!((volume(&bored) - want).abs() < 0.5, "{}", volume(&bored));

        let across = cylinder_part(3.0, 60.0).transformed(&Xform::rotation_about(axis, PI / 2.0));
        let rod = cylinder_part(8.0, 50.0);
        let cross = boolean_mesh(&rod, &at(across, 0.0, 30.0, 25.0), BoolOp::Subtract).unwrap();
        let ball = at(sphere_part(6.0), 60.0, 40.0, 13.0);
        let bitten = boolean_mesh(&block, &ball, BoolOp::Subtract).unwrap();
        for (what, p) in [("bored", &bored), ("cross", &cross), ("bitten", &bitten)] {
            assert!(off(p) < 2e-6, "{what}: {}", off(p));
        }
    }

    /// Balls and rings that the other solid does not touch have no borders: they stay all the
    /// same, a hollow inside a solid too.
    #[test]
    fn whole_faces_are_not_lost() {
        let block = box_part(40.0, 40.0, 40.0);
        let ball = 4.0 / 3.0 * PI * 1000.0;
        let near = |got: f64, want: f64, what: &str| {
            assert!((got / want - 1.0).abs() < 1e-3, "{what}: {got}, not {want}");
        };
        let two = boolean_mesh(
            &block,
            &at(sphere_part(10.0), 60.0, 0.0, 0.0),
            BoolOp::Union,
        );
        near(volume(&two.unwrap()), 64000.0 + ball, "a ball apart");
        let ring = at(torus_part(10.0, 3.0), 70.0, 0.0, 0.0);
        let two = boolean_mesh(&block, &ring, BoolOp::Union);
        let round = 2.0 * PI * PI * 90.0;
        near(volume(&two.unwrap()), 64000.0 + round, "a ring apart");
        let inside = at(sphere_part(10.0), 20.0, 20.0, 20.0);
        let hollow = boolean_mesh(&block, &inside, BoolOp::Subtract).unwrap();
        near(volume(&hollow), 64000.0 - ball, "a hollow");
        let cut = boolean_mesh(
            &hollow,
            &at(box_part(9.0, 50.0, 50.0), -5.0, -5.0, -5.0),
            BoolOp::Subtract,
        );
        near(
            volume(&cut.unwrap()),
            36.0 * 1600.0 - ball,
            "a hollow, then a cut",
        );
    }
}
