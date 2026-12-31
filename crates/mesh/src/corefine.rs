//! Boolean operations on closed triangle meshes by corefinement: the two surfaces are cut along
//! the curves where they cross and put together again, with every crossing point shared by the
//! triangles on both sides of it, so the result is closed and has no T-junctions.
//!
//! - Which triangles cross, and where an edge of one goes through a triangle of the other, is
//!   decided with exact orientation predicates (Shewchuk's adaptive `orient3d`), never from
//!   computed points. A crossing point is named by what makes it, an edge of one mesh and a
//!   triangle of the other, so every triangle that has it uses the same one.
//! - A cut triangle is triangulated again in its plane with its crossing segments as
//!   constraints (a constrained Delaunay triangulation).
//! - The cut surfaces fall apart into patches along the crossing curves; each patch is inside
//!   or outside the other mesh by the winding number at a point of it.
//!
//! Inputs in special position (a vertex on the other mesh's surface, coplanar triangles, an
//! edge through an edge) are refused ([`CorefineError::Degenerate`]): callers fall back to the
//! BSP of [`crate::csg`]. After the approach of csgrs's exact surface-arrangement Booleans
//! (`hypermesh`, MIT), much reduced.

use crate::csg::BoolOp;
use crate::TriMesh;
use nurbix_nurbs::Vec3;
use robust::{orient3d, Coord3D};
use spade::{ConstrainedDelaunayTriangulation, Point2, Triangulation};
use std::collections::HashMap;

#[derive(Debug, PartialEq)]
pub enum CorefineError {
    /// An input is not a closed, consistently oriented surface.
    NotClosed,
    /// The inputs touch in special position (see the module's description).
    Degenerate,
    /// The result did not come out closed.
    Broken,
}

/// A mesh welded by exact positions: its vertices and triangles.
struct Welded {
    pts: Vec<Vec3>,
    tris: Vec<[usize; 3]>,
    tags: Vec<u32>,
}

/// The mesh welded: points within a ten-billionth of its size are one (a seam's or a pole's
/// copies computed a rounding apart).
fn weld(m: &TriMesh, tags: &[u32]) -> Welded {
    let size = m
        .bounds()
        .map_or(1.0, |(lo, hi)| (hi - lo).length())
        .max(1e-300);
    let q = 1e-10 * size;
    let mut index: HashMap<[i64; 3], usize> = HashMap::new();
    let mut pts = Vec::new();
    let id: Vec<usize> = m
        .vertices
        .iter()
        .map(|p| {
            let k = [
                (p.x / q).round() as i64,
                (p.y / q).round() as i64,
                (p.z / q).round() as i64,
            ];
            *index.entry(k).or_insert_with(|| {
                pts.push(*p);
                pts.len() - 1
            })
        })
        .collect();
    let mut tris = Vec::new();
    let mut out_tags = Vec::new();
    for (t, tri) in m.triangles.iter().enumerate() {
        let v = tri.map(|i| id[i as usize]);
        if v[0] != v[1] && v[1] != v[2] && v[2] != v[0] {
            tris.push(v);
            out_tags.push(tags.get(t).copied().unwrap_or(0));
        }
    }
    Welded {
        pts,
        tris,
        tags: out_tags,
    }
}

/// Whether every edge is used twice, once each way.
fn closed(tris: &[[usize; 3]]) -> bool {
    let mut e: HashMap<(usize, usize), i32> = HashMap::new();
    for t in tris {
        for k in 0..3 {
            let (a, b) = (t[k], t[(k + 1) % 3]);
            *e.entry((a.min(b), a.max(b))).or_default() += if a < b { 1 } else { -1 };
        }
    }
    let mut count: HashMap<(usize, usize), u32> = HashMap::new();
    for t in tris {
        for k in 0..3 {
            let (a, b) = (t[k], t[(k + 1) % 3]);
            *count.entry((a.min(b), a.max(b))).or_default() += 1;
        }
    }
    e.values().all(|v| *v == 0) && count.values().all(|c| *c == 2)
}

fn c3(p: Vec3) -> Coord3D<f64> {
    Coord3D {
        x: p.x,
        y: p.y,
        z: p.z,
    }
}

fn orient(a: Vec3, b: Vec3, c: Vec3, d: Vec3) -> f64 {
    orient3d(c3(a), c3(b), c3(c), c3(d))
}

/// A crossing point: an edge of one mesh (its two vertices, low first) through a triangle of
/// the other. `0` is mesh A, `1` mesh B.
#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug)]
struct Key {
    edge_of: u8,
    edge: (usize, usize),
    tri: usize,
}

/// A vertex of the result: of a mesh, or a crossing point.
#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug)]
enum Vid {
    Of(u8, usize),
    Cross(Key),
}

/// Whether the segment `p q` (its ends on either side of the triangle's plane) goes through
/// the triangle's inside; `None` when it meets an edge or a vertex.
fn through(p: Vec3, q: Vec3, t: [Vec3; 3]) -> Option<bool> {
    let s = [
        orient(p, q, t[0], t[1]),
        orient(p, q, t[1], t[2]),
        orient(p, q, t[2], t[0]),
    ];
    if s.contains(&0.0) {
        return None;
    }
    Some((s[0] > 0.0) == (s[1] > 0.0) && (s[1] > 0.0) == (s[2] > 0.0))
}

fn bounds_of(t: [Vec3; 3]) -> (Vec3, Vec3) {
    let lo = Vec3::new(
        t[0].x.min(t[1].x).min(t[2].x),
        t[0].y.min(t[1].y).min(t[2].y),
        t[0].z.min(t[1].z).min(t[2].z),
    );
    let hi = Vec3::new(
        t[0].x.max(t[1].x).max(t[2].x),
        t[0].y.max(t[1].y).max(t[2].y),
        t[0].z.max(t[1].z).max(t[2].z),
    );
    (lo, hi)
}

/// Whether the two meshes' surfaces pass through each other: an edge of one goes through the
/// inside of a triangle of the other with both its ends more than `depth` off that triangle's
/// plane. Surfaces that only touch (along a line, at a point, tangent, lying on each other) do
/// not, nor do crossings shallower than `depth` (chords of surfaces that touch).
pub fn surfaces_pierce(a: &TriMesh, b: &TriMesh, depth: f64) -> bool {
    let tri = |m: &TriMesh, t: usize| m.triangle_vertices(t);
    let pts = a.vertices.iter().chain(&b.vertices);
    let (lo, hi) = pts.fold(
        (
            Vec3::new(f64::MAX, f64::MAX, f64::MAX),
            Vec3::new(f64::MIN, f64::MIN, f64::MIN),
        ),
        |(l, h), p| {
            (
                Vec3::new(l.x.min(p.x), l.y.min(p.y), l.z.min(p.z)),
                Vec3::new(h.x.max(p.x), h.y.max(p.y), h.z.max(p.z)),
            )
        },
    );
    if b.triangles.is_empty() || a.triangles.is_empty() {
        return false;
    }
    let n = ((b.triangles.len() as f64).cbrt().ceil() as usize).clamp(1, 128);
    let span = (hi - lo) * (1.0 / n as f64);
    let cell = |p: Vec3| {
        let f = |v: f64, o: f64, s: f64| {
            (((v - o) / s.max(1e-300)).floor().max(0.0) as usize).min(n - 1)
        };
        [
            f(p.x, lo.x, span.x),
            f(p.y, lo.y, span.y),
            f(p.z, lo.z, span.z),
        ]
    };
    let mut grid: HashMap<[usize; 3], Vec<usize>> = HashMap::new();
    for t in 0..b.triangles.len() {
        let (l, h) = bounds_of(tri(b, t));
        let (cl, ch) = (cell(l), cell(h));
        for i in cl[0]..=ch[0] {
            for j in cl[1]..=ch[1] {
                for k in cl[2]..=ch[2] {
                    grid.entry([i, j, k]).or_default().push(t);
                }
            }
        }
    }
    // an edge of `e` deeply through triangle `t`
    let deep = |e: [Vec3; 3], t: [Vec3; 3]| {
        let nrm = (t[1] - t[0]).cross(t[2] - t[0]);
        let len = nrm.length();
        if len <= 0.0 {
            return false;
        }
        let nrm = nrm * (1.0 / len);
        (0..3).any(|k| {
            let (p, q) = (e[k], e[(k + 1) % 3]);
            let (dp, dq) = ((p - t[0]).dot(nrm), (q - t[0]).dot(nrm));
            dp.abs() > depth
                && dq.abs() > depth
                && (dp > 0.0) != (dq > 0.0)
                && through(p, q, t) == Some(true)
        })
    };
    for ta in 0..a.triangles.len() {
        nurbix_nurbs::work::checkpoint();
        let pa = tri(a, ta);
        let (l, h) = bounds_of(pa);
        let (cl, ch) = (cell(l), cell(h));
        let mut cands = Vec::new();
        for i in cl[0]..=ch[0] {
            for j in cl[1]..=ch[1] {
                for k in cl[2]..=ch[2] {
                    if let Some(v) = grid.get(&[i, j, k]) {
                        cands.extend(v.iter().copied());
                    }
                }
            }
        }
        cands.sort_unstable();
        cands.dedup();
        for tb in cands {
            let pb = tri(b, tb);
            let (bl, bh) = bounds_of(pb);
            if bl.x > h.x || bl.y > h.y || bl.z > h.z || l.x > bh.x || l.y > bh.y || l.z > bh.z {
                continue;
            }
            if deep(pa, pb) || deep(pb, pa) {
                return true;
            }
        }
    }
    false
}

/// The generalized winding number of the closed mesh about `q` (1 inside, 0 outside).
fn winding(m: &Welded, q: Vec3) -> f64 {
    let mut sum = 0.0;
    nurbix_nurbs::work::checkpoint();
    for t in &m.tris {
        let (a, b, c) = (m.pts[t[0]] - q, m.pts[t[1]] - q, m.pts[t[2]] - q);
        let (la, lb, lc) = (a.length(), b.length(), c.length());
        let num = a.dot(b.cross(c));
        let den = la * lb * lc + a.dot(b) * lc + b.dot(c) * la + c.dot(a) * lb;
        sum += 2.0 * num.atan2(den);
    }
    sum / (4.0 * std::f64::consts::PI)
}

/// `a op b` with each result triangle carrying its source triangle's tag (`tags_a`, `tags_b`).
pub fn boolean_tagged(
    a: &TriMesh,
    tags_a: &[u32],
    b: &TriMesh,
    tags_b: &[u32],
    op: BoolOp,
) -> Result<(TriMesh, Vec<u32>), CorefineError> {
    let meshes = [weld(a, tags_a), weld(b, tags_b)];
    if meshes.iter().any(|m| m.tris.is_empty() || !closed(&m.tris)) {
        return Err(CorefineError::NotClosed);
    }
    let tri3 = |w: usize, t: usize| meshes[w].tris[t].map(|i| meshes[w].pts[i]);
    // candidate pairs from a grid over B's triangles
    let all: Vec<Vec3> = meshes.iter().flat_map(|m| m.pts.iter().copied()).collect();
    let (lo, hi) = all.iter().fold(
        (
            Vec3::new(f64::MAX, f64::MAX, f64::MAX),
            Vec3::new(f64::MIN, f64::MIN, f64::MIN),
        ),
        |(l, h), p| {
            (
                Vec3::new(l.x.min(p.x), l.y.min(p.y), l.z.min(p.z)),
                Vec3::new(h.x.max(p.x), h.y.max(p.y), h.z.max(p.z)),
            )
        },
    );
    let n = ((meshes[1].tris.len() as f64).cbrt().ceil() as usize).clamp(1, 128);
    let span = (hi - lo) * (1.0 / n as f64);
    let cell = |p: Vec3| {
        let f = |v: f64, o: f64, s: f64| {
            (((v - o) / s.max(1e-300)).floor().max(0.0) as usize).min(n - 1)
        };
        [
            f(p.x, lo.x, span.x),
            f(p.y, lo.y, span.y),
            f(p.z, lo.z, span.z),
        ]
    };
    let mut grid: HashMap<[usize; 3], Vec<usize>> = HashMap::new();
    for t in 0..meshes[1].tris.len() {
        let (l, h) = bounds_of(tri3(1, t));
        let (cl, ch) = (cell(l), cell(h));
        for i in cl[0]..=ch[0] {
            for j in cl[1]..=ch[1] {
                for k in cl[2]..=ch[2] {
                    grid.entry([i, j, k]).or_default().push(t);
                }
            }
        }
    }
    // the crossings: per triangle of each mesh its segments; per edge of each its points
    let mut segs: [HashMap<usize, Vec<(Vid, Vid)>>; 2] = [HashMap::new(), HashMap::new()];
    let mut on_edge: [HashMap<(usize, usize), Vec<Key>>; 2] = [HashMap::new(), HashMap::new()];
    let mut inside_pts: [HashMap<usize, Vec<Key>>; 2] = [HashMap::new(), HashMap::new()];
    let mut points: HashMap<Key, Vec3> = HashMap::new();
    let mut seen = std::collections::HashSet::new();
    for ta in 0..meshes[0].tris.len() {
        nurbix_nurbs::work::checkpoint();
        let pa = tri3(0, ta);
        let (l, h) = bounds_of(pa);
        let (cl, ch) = (cell(l), cell(h));
        let mut cands = Vec::new();
        for i in cl[0]..=ch[0] {
            for j in cl[1]..=ch[1] {
                for k in cl[2]..=ch[2] {
                    if let Some(v) = grid.get(&[i, j, k]) {
                        cands.extend(v.iter().copied());
                    }
                }
            }
        }
        cands.sort_unstable();
        cands.dedup();
        for tb in cands {
            if !seen.insert((ta, tb)) {
                continue;
            }
            let pb = tri3(1, tb);
            let (bl, bh) = bounds_of(pb);
            if bl.x > h.x || bl.y > h.y || bl.z > h.z || l.x > bh.x || l.y > bh.y || l.z > bh.z {
                continue;
            }
            let sb = pb.map(|q| orient(pa[0], pa[1], pa[2], q));
            if sb.iter().all(|s| *s > 0.0) || sb.iter().all(|s| *s < 0.0) {
                continue;
            }
            let sa = pa.map(|q| orient(pb[0], pb[1], pb[2], q));
            if sa.iter().all(|s| *s > 0.0) || sa.iter().all(|s| *s < 0.0) {
                continue;
            }
            if sb.contains(&0.0) || sa.contains(&0.0) {
                return Err(CorefineError::Degenerate);
            }
            let mut found: Vec<Key> = Vec::new();
            for (w, (pt, st, other, ti, to)) in [(pa, sa, pb, ta, tb), (pb, sb, pa, tb, ta)]
                .into_iter()
                .enumerate()
            {
                let vids = meshes[w].tris[ti];
                for k in 0..3 {
                    let (i, j) = (k, (k + 1) % 3);
                    if (st[i] > 0.0) == (st[j] > 0.0) {
                        continue;
                    }
                    match through(pt[i], pt[j], other) {
                        None => return Err(CorefineError::Degenerate),
                        Some(false) => {}
                        Some(true) => {
                            let (u, v) = (vids[i], vids[j]);
                            let key = Key {
                                edge_of: w as u8,
                                edge: (u.min(v), u.max(v)),
                                tri: to,
                            };
                            points.entry(key).or_insert_with(|| {
                                // where the edge meets the plane (the plane's side values)
                                let (p, q) = (meshes[w].pts[key.edge.0], meshes[w].pts[key.edge.1]);
                                let nrm = (other[1] - other[0]).cross(other[2] - other[0]);
                                let (dp, dq) = ((p - other[0]).dot(nrm), (q - other[0]).dot(nrm));
                                p + (q - p) * (dp / (dp - dq))
                            });
                            found.push(key);
                        }
                    }
                }
            }
            if found.is_empty() {
                continue;
            }
            if found.len() != 2 {
                return Err(CorefineError::Degenerate);
            }
            let seg = (Vid::Cross(found[0]), Vid::Cross(found[1]));
            segs[0].entry(ta).or_default().push(seg);
            segs[1].entry(tb).or_default().push(seg);
            for key in found {
                let w = key.edge_of as usize;
                let list = on_edge[w].entry(key.edge).or_default();
                if !list.contains(&key) {
                    list.push(key);
                }
                // in the other mesh's triangle
                let list = inside_pts[1 - w].entry(key.tri).or_default();
                if !list.contains(&key) {
                    list.push(key);
                }
            }
        }
    }
    let pos = |v: Vid| match v {
        Vid::Of(w, i) => meshes[w as usize].pts[i],
        Vid::Cross(k) => points[&k],
    };
    // each mesh's triangles, cut ones triangulated again
    let mut pieces: [Vec<([Vid; 3], u32)>; 2] = [Vec::new(), Vec::new()];
    for w in 0..2 {
        let m = &meshes[w];
        for (t, tri) in m.tris.iter().enumerate() {
            nurbix_nurbs::work::checkpoint();
            let tag = m.tags[t];
            let corner = tri.map(|i| Vid::Of(w as u8, i));
            let cuts = segs[w].get(&t);
            let on_sides: Vec<Vec<Key>> = (0..3)
                .map(|k| {
                    let (u, v) = (tri[k], tri[(k + 1) % 3]);
                    on_edge[w]
                        .get(&(u.min(v), u.max(v)))
                        .cloned()
                        .unwrap_or_default()
                })
                .collect();
            if cuts.is_none() && on_sides.iter().all(|s| s.is_empty()) {
                pieces[w].push((corner, tag));
                continue;
            }
            let p3 = tri.map(|i| m.pts[i]);
            let nrm = (p3[1] - p3[0]).cross(p3[2] - p3[0]);
            // the plane's coordinates: drop the normal's largest axis
            let axis = if nrm.x.abs() >= nrm.y.abs() && nrm.x.abs() >= nrm.z.abs() {
                0
            } else if nrm.y.abs() >= nrm.z.abs() {
                1
            } else {
                2
            };
            let flat = |p: Vec3| match axis {
                0 => [p.y, p.z],
                1 => [p.z, p.x],
                _ => [p.x, p.y],
            };
            let mut cdt = ConstrainedDelaunayTriangulation::<Point2<f64>>::new();
            let mut vid_of: HashMap<usize, Vid> = HashMap::new();
            // the sides of the triangle each point lies on (a bit each)
            let mut sides: HashMap<Vid, u8> = HashMap::new();
            let mut handle_of: HashMap<Vid, spade::handles::FixedVertexHandle> = HashMap::new();
            let mut add = |cdt: &mut ConstrainedDelaunayTriangulation<Point2<f64>>,
                           v: Vid|
             -> Result<spade::handles::FixedVertexHandle, CorefineError> {
                if let Some(h) = handle_of.get(&v) {
                    return Ok(*h);
                }
                let f = flat(pos(v));
                let before = cdt.num_vertices();
                let h = cdt
                    .insert(Point2::new(f[0], f[1]))
                    .map_err(|_| CorefineError::Degenerate)?;
                if cdt.num_vertices() == before {
                    // two points too close to tell apart
                    return Err(CorefineError::Degenerate);
                }
                vid_of.insert(h.index(), v);
                handle_of.insert(v, h);
                Ok(h)
            };
            // the sides, each with its crossing points in order
            for k in 0..3 {
                let (u, v) = (tri[k], tri[(k + 1) % 3]);
                let (pu, pv) = (m.pts[u], m.pts[v]);
                let mut along: Vec<(f64, Vid)> = on_sides[k]
                    .iter()
                    .map(|key| ((points[key] - pu).dot(pv - pu), Vid::Cross(*key)))
                    .collect();
                along.sort_by(|x, y| x.0.total_cmp(&y.0));
                let mut chain = vec![corner[k]];
                chain.extend(along.into_iter().map(|(_, v)| v));
                chain.push(corner[(k + 1) % 3]);
                for v in &chain {
                    *sides.entry(*v).or_default() |= 1 << k;
                }
                let hs: Vec<_> = chain
                    .iter()
                    .map(|v| add(&mut cdt, *v))
                    .collect::<Result<_, _>>()?;
                for p in hs.windows(2) {
                    if p[0] != p[1] && cdt.can_add_constraint(p[0], p[1]) {
                        cdt.add_constraint(p[0], p[1]);
                    } else if p[0] != p[1] {
                        return Err(CorefineError::Degenerate);
                    }
                }
            }
            for key in inside_pts[w].get(&t).into_iter().flatten() {
                add(&mut cdt, Vid::Cross(*key))?;
            }
            for (s, e) in cuts.into_iter().flatten() {
                let (hs, he) = (add(&mut cdt, *s)?, add(&mut cdt, *e)?);
                if hs != he && !cdt.exists_constraint(hs, he) {
                    if !cdt.can_add_constraint(hs, he) {
                        return Err(CorefineError::Degenerate);
                    }
                    cdt.add_constraint(hs, he);
                }
            }
            // the triangles inside the original one, turned as it is
            let c2 = p3.map(flat);
            let det = (c2[1][0] - c2[0][0]) * (c2[2][1] - c2[0][1])
                - (c2[2][0] - c2[0][0]) * (c2[1][1] - c2[0][1]);
            for f in cdt.inner_faces() {
                let vs = f.vertices().map(|v| v.fix().index());
                let Some(ids) = vs
                    .iter()
                    .map(|i| vid_of.get(i).copied())
                    .collect::<Option<Vec<Vid>>>()
                else {
                    continue;
                };
                // three points of one side: a sliver along it, no part of the triangle
                let side = |v: &Vid| sides.get(v).copied().unwrap_or(0);
                if side(&ids[0]) & side(&ids[1]) & side(&ids[2]) != 0 {
                    continue;
                }
                // its centre within the original triangle (barycentric, a hair of slack)
                let q = vs.iter().fold([0.0, 0.0], |acc, i| {
                    let p = flat(pos(vid_of[i]));
                    [acc[0] + p[0] / 3.0, acc[1] + p[1] / 3.0]
                });
                let bary = |a: [f64; 2], b: [f64; 2]| {
                    ((b[0] - a[0]) * (q[1] - a[1]) - (q[0] - a[0]) * (b[1] - a[1])) / det
                };
                if bary(c2[0], c2[1]) < -1e-12
                    || bary(c2[1], c2[2]) < -1e-12
                    || bary(c2[2], c2[0]) < -1e-12
                {
                    continue;
                }
                let mut t3 = [ids[0], ids[1], ids[2]];
                let n3 = (pos(t3[1]) - pos(t3[0])).cross(pos(t3[2]) - pos(t3[0]));
                if n3.dot(nrm) < 0.0 {
                    t3.swap(1, 2);
                }
                pieces[w].push((t3, tag));
            }
        }
    }
    // patches: pieces joined across edges that are not crossing curves
    let crossing: std::collections::HashSet<(Vid, Vid)> = segs[0]
        .values()
        .flatten()
        .flat_map(|(a, b)| [(*a, *b), (*b, *a)])
        .collect();
    let mut keep: [Vec<bool>; 2] = [Vec::new(), Vec::new()];
    for w in 0..2 {
        let p = &pieces[w];
        let mut parent: Vec<usize> = (0..p.len()).collect();
        fn find(parent: &mut [usize], i: usize) -> usize {
            let mut r = i;
            while parent[r] != r {
                r = parent[r];
            }
            let mut i = i;
            while parent[i] != r {
                let next = parent[i];
                parent[i] = r;
                i = next;
            }
            r
        }
        let mut by_edge: HashMap<(Vid, Vid), usize> = HashMap::new();
        for (i, (t, _)) in p.iter().enumerate() {
            for k in 0..3 {
                let (a, b) = (t[k], t[(k + 1) % 3]);
                if crossing.contains(&(a, b)) {
                    continue;
                }
                // the neighbour runs the edge the other way
                if let Some(&j) = by_edge.get(&(b, a)) {
                    let (ri, rj) = (find(&mut parent, i), find(&mut parent, j));
                    parent[ri] = rj;
                } else {
                    by_edge.insert((a, b), i);
                }
            }
        }
        // each patch by its largest piece's centre against the other mesh
        let mut best: HashMap<usize, (f64, usize)> = HashMap::new();
        for (i, (t, _)) in p.iter().enumerate() {
            let r = find(&mut parent, i);
            let area = (pos(t[1]) - pos(t[0]))
                .cross(pos(t[2]) - pos(t[0]))
                .length();
            let e = best.entry(r).or_insert((area, i));
            if area > e.0 {
                *e = (area, i);
            }
        }
        let inside: HashMap<usize, bool> = best
            .iter()
            .map(|(r, (_, i))| {
                let t = p[*i].0;
                let c = (pos(t[0]) + pos(t[1]) + pos(t[2])) * (1.0 / 3.0);
                (*r, winding(&meshes[1 - w], c) > 0.5)
            })
            .collect();
        let want_inside = match (op, w) {
            (BoolOp::Union, _) => false,
            (BoolOp::Intersect, _) => true,
            (BoolOp::Subtract, 0) => false,
            (BoolOp::Subtract, _) => true,
            (BoolOp::Imprint, w) => {
                keep[w] = vec![w == 0; p.len()];
                continue;
            }
        };
        keep[w] = (0..p.len())
            .map(|i| inside[&find(&mut parent, i)] == want_inside)
            .collect();
    }
    // the result: kept pieces (B's turned inside out for a difference), vertices shared
    let mut out = TriMesh::default();
    let mut tags = Vec::new();
    let mut index: HashMap<Vid, u32> = HashMap::new();
    for w in 0..2 {
        let flip = w == 1 && op == BoolOp::Subtract;
        for (i, (t, tag)) in pieces[w].iter().enumerate() {
            if !keep[w][i] {
                continue;
            }
            let mut ids = t.map(|v| {
                *index.entry(v).or_insert_with(|| {
                    out.vertices.push(pos(v));
                    (out.vertices.len() - 1) as u32
                })
            });
            if flip {
                ids.swap(1, 2);
            }
            out.triangles.push(ids);
            tags.push(*tag);
        }
    }
    let tris: Vec<[usize; 3]> = out
        .triangles
        .iter()
        .map(|t| t.map(|i| i as usize))
        .collect();
    if !tris.is_empty() && !closed(&tris) {
        if std::env::var_os("COREFINE_DEBUG").is_some() {
            let mut count: HashMap<(usize, usize), i32> = HashMap::new();
            for t in &tris {
                for k in 0..3 {
                    let (a, b) = (t[k], t[(k + 1) % 3]);
                    *count.entry((a.min(b), a.max(b))).or_default() += 1;
                }
            }
            let back: HashMap<u32, Vid> = index.iter().map(|(v, i)| (*i, *v)).collect();
            let bad: Vec<_> = count.iter().filter(|(_, c)| **c != 2).take(8).collect();
            for ((a, b), c) in bad {
                eprintln!(
                    "COREFINE open edge {:?} - {:?} used {c}",
                    back[&(*a as u32)],
                    back[&(*b as u32)]
                );
            }
            for w in 0..2 {
                eprintln!(
                    "COREFINE mesh {w}: pieces {} kept {}",
                    pieces[w].len(),
                    keep[w].iter().filter(|k| **k).count()
                );
            }
        }
        return Err(CorefineError::Broken);
    }
    Ok((out, tags))
}

/// `a op b` (see [`boolean_tagged`]).
pub fn boolean(a: &TriMesh, b: &TriMesh, op: BoolOp) -> Result<TriMesh, CorefineError> {
    boolean_tagged(a, &[], b, &[], op).map(|r| r.0)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::shapes::{cuboid, cylinder, sphere};

    fn moved(mut m: TriMesh, d: Vec3) -> TriMesh {
        for v in &mut m.vertices {
            *v += d;
        }
        m
    }

    fn check(m: &TriMesh) -> f64 {
        let tris: Vec<[usize; 3]> = m.triangles.iter().map(|t| t.map(|i| i as usize)).collect();
        assert!(closed(&tris), "not closed");
        m.signed_volume()
    }

    #[test]
    fn two_boxes_overlapping_in_general_position() {
        let a = cuboid(2.0, 2.0, 2.0);
        let b = moved(
            cuboid(2.0, 2.0, 2.0),
            Vec3::new(1.0 + 1e-3, 0.7 + 2e-3, 0.4 + 3e-3),
        );
        let ov = (2.0 - 1.001) * (2.0 - 0.702) * (2.0 - 0.403);
        let u = boolean(&a, &b, BoolOp::Union).unwrap();
        assert!((check(&u) - (16.0 - ov)).abs() < 1e-9, "{}", check(&u));
        let i = boolean(&a, &b, BoolOp::Intersect).unwrap();
        assert!((check(&i) - ov).abs() < 1e-9);
        let d = boolean(&a, &b, BoolOp::Subtract).unwrap();
        assert!((check(&d) - (8.0 - ov)).abs() < 1e-9);
    }

    #[test]
    fn a_cylinder_through_a_ball_and_disjoint_and_nested_bodies() {
        let ball = sphere(10.0, 32);
        let rod = moved(cylinder(3.0, 40.0, 24), Vec3::new(0.3, 0.2, -20.1));
        let vb = ball.signed_volume();
        let d = boolean(&ball, &rod, BoolOp::Subtract).unwrap();
        let i = boolean(&ball, &rod, BoolOp::Intersect).unwrap();
        // the two halves make the ball again
        assert!((check(&d) + check(&i) - vb).abs() < 1e-6 * vb);
        let u = boolean(&ball, &rod, BoolOp::Union).unwrap();
        let vr = rod.signed_volume();
        assert!((check(&u) - (vb + vr - check(&i))).abs() < 1e-6 * vb);
        // apart: the union is both, the intersection nothing
        let far = moved(cuboid(1.0, 1.0, 1.0), Vec3::new(50.0, 0.0, 0.0));
        assert!((check(&boolean(&ball, &far, BoolOp::Union).unwrap()) - vb - 1.0).abs() < 1e-9);
        assert!(boolean(&ball, &far, BoolOp::Intersect)
            .unwrap()
            .triangles
            .is_empty());
        // one inside the other
        let small = moved(cuboid(1.0, 1.0, 1.0), Vec3::new(0.1, 0.2, 0.3));
        assert!(
            (check(&boolean(&ball, &small, BoolOp::Subtract).unwrap()) - (vb - 1.0)).abs() < 1e-9
        );
    }

    #[test]
    fn two_finely_meshed_balls_unite_closed_and_fast() {
        // 16 384 triangles each: the BSP took 36 s here and left T-junctions
        let a = sphere(10.0, 64);
        let b = moved(sphere(8.0, 64), Vec3::new(7.3, 1.1, 0.7));
        let t = std::time::Instant::now();
        let u = boolean(&a, &b, BoolOp::Union).unwrap();
        assert!(check(&u) > a.signed_volume());
        assert!(t.elapsed().as_secs_f64() < 20.0, "{:?}", t.elapsed());
    }

    #[test]
    fn touching_faces_are_left_to_the_bsp() {
        let a = cuboid(2.0, 2.0, 2.0);
        let b = moved(cuboid(2.0, 2.0, 2.0), Vec3::new(2.0, 0.5, 0.5));
        assert_eq!(
            boolean(&a, &b, BoolOp::Union).err(),
            Some(CorefineError::Degenerate)
        );
        let open = TriMesh {
            vertices: a.vertices.clone(),
            normals: Vec::new(),
            triangles: a.triangles[..10].to_vec(),
        };
        assert_eq!(
            boolean(&open, &b, BoolOp::Union).err(),
            Some(CorefineError::NotClosed)
        );
    }
}
