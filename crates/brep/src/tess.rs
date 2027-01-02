//! Tessellation of trimmed faces: boundaries are sampled in 3D, mapped to the
//! surface's UV space, triangulated with a constrained Delaunay triangulation
//! (plus interior Steiner points on curved surfaces) and lifted back to 3D.

use crate::geom::{Curve, Surface};
use crate::outline::Outline;
use crate::topo::{Edge, Face, Part};
use nurbix_mesh::TriMesh;
use nurbix_nurbs::Vec3;
use spade::{ConstrainedDelaunayTriangulation, Point2, Triangulation};
use std::sync::Arc;

#[derive(Clone, Copy, Debug)]
pub struct TessParams {
    /// Maximum chord error (model units).
    pub deflection: f64,
    /// Maximum turning angle of the normal between neighbouring samples (radians).
    pub max_angle: f64,
    /// Split free edges whose chord strays from the surface by more than `deflection`.
    pub refine: bool,
}

impl TessParams {
    /// As fine as a part of this size is shown. (The size of its edges' box: what bulges out
    /// past them is all the finer.)
    pub fn for_part(part: &Part) -> Self {
        let diag = part
            .edge_bounds()
            .map_or(1.0, |(lo, hi)| (hi - lo).length())
            .max(1e-6);
        TessParams {
            deflection: diag * 5e-4,
            max_angle: 0.2,
            refine: std::env::var_os("NURBIX_NO_REFINE").is_none(),
        }
    }
}

#[derive(Debug, Default, Clone)]
pub struct TessReport {
    pub faces: usize,
    pub failed_faces: usize,
    /// `(face index, reason)` for each failed face.
    pub failures: Vec<(usize, &'static str)>,
    /// Vertex index range of each face in the combined mesh (empty for failed faces).
    pub face_vertices: Vec<std::ops::Range<u32>>,
}

pub fn tessellate_part(part: &Part, p: &TessParams) -> (TriMesh, TessReport) {
    let (mesh, _, report) = tessellate_part_tagged(part, p);
    (mesh, report)
}

/// A face's mesh, and whether its boundary crossed itself on the way.
pub(crate) type FaceMesh = (Result<TriMesh, &'static str>, bool);

/// Like [`tessellate_part`], also returning the index of the source face of every triangle.
pub fn tessellate_part_tagged(part: &Part, p: &TessParams) -> (TriMesh, Vec<u32>, TessReport) {
    tessellate_part_with(part, p, [false; 2])
}

/// Like [`tessellate_part_tagged`], the faces' meshes also mended where they meet at
/// T-junctions (see `heal_t_junctions`): what is shown and written out. The checks that judge
/// a construction by its tessellation (shells, booleans, repairs) take the faces as they mesh
/// alone, unmended.
pub fn tessellate_part_healed(part: &Part, p: &TessParams) -> (TriMesh, Vec<u32>, TessReport) {
    tessellate_part_with(part, p, [true; 2])
}

/// Like [`tessellate_part_tagged`], but what its faces are a hair off at a corner is laid as it
/// is: an edge that ends to the wrong side of the next one, a face no more than a chord wide.
/// Elsewhere such a face tells of a construction that went wrong: this is for one that is
/// checked in other ways too.
pub(crate) fn tessellate_part_laid(part: &Part, p: &TessParams) -> (TriMesh, Vec<u32>, TessReport) {
    tessellate_part_with(part, p, [true, false])
}

fn tessellate_part_with(
    part: &Part,
    p: &TessParams,
    [laid, heal]: [bool; 2],
) -> (TriMesh, Vec<u32>, TessReport) {
    use rayon::prelude::*;
    use std::collections::{HashMap, HashSet};
    let mesh_with = |f: &Face, as_is: bool| -> FaceMesh {
        crate::drawn::drawn(f, (*p, as_is), || {
            CROSSED.with(|c| c.set(false));
            AS_IS.with(|c| c.set(as_is));
            let r = nurbix_nurbs::work::catch(|| try_tessellate_face(f, p))
                .unwrap_or(Err("triangulation failed"));
            AS_IS.with(|c| c.set(false));
            (r, CROSSED.with(|c| c.get()))
        })
    };
    let mesh_face = |f: &Face| mesh_with(f, false);
    let mut results: Vec<FaceMesh> = part.faces.par_iter().map(mesh_face).collect();
    // A face whose boundary crosses itself in its parameters (a hole a sliver wide, its sides
    // nearer each other than their chords' sag): the edges crossing are sampled finer, a third
    // of the deflection each round, and every face along them meshed again, so that the faces
    // either side keep sharing the edges' points (OCCT's BRepMesh_ModelHealer::amplifyEdges
    // does the same, up to five rounds)
    let bits = |q: &Vec3| [q.x.to_bits(), q.y.to_bits(), q.z.to_bits()];
    let ptr = |e: &Arc<Edge>| Arc::as_ptr(e);
    // per original edge: its deflection and its finer copy
    let mut finer: HashMap<*const Edge, (f64, Arc<Edge>)> = HashMap::new();
    // edges that leave a corner of a crossed face side by side: no deflection keeps their chords
    // apart there, the same places on both do
    let mut twins: Vec<[Arc<Edge>; 2]> = Vec::new();
    let mut changed: HashMap<usize, Face> = HashMap::new();
    // the faces' first meshes, for those meshed again
    let mut first: HashMap<usize, FaceMesh> = HashMap::new();
    for _ in 0..5 {
        let crossed: Vec<usize> = (0..results.len()).filter(|&i| results[i].1).collect();
        if crossed.is_empty() {
            break;
        }
        let mut marked: HashSet<*const Edge> = HashSet::new();
        for &i in &crossed {
            let face = changed.get(&i).unwrap_or(&part.faces[i]);
            let at: HashSet<[u64; 3]> = boundary_crossings(face, p).iter().map(bits).collect();
            if at.is_empty() {
                continue;
            }
            let originals = part.faces[i].loops.iter().flat_map(|l| &l.coedges);
            let mut here: Vec<Arc<Edge>> = Vec::new();
            for (ce, o) in face.loops.iter().flat_map(|l| &l.coedges).zip(originals) {
                if ce
                    .edge
                    .polyline(p.deflection)
                    .iter()
                    .any(|q| at.contains(&bits(q)))
                {
                    marked.insert(ptr(&o.edge));
                    here.push(o.edge.clone());
                }
            }
            for (k, a) in here.iter().enumerate() {
                for b in &here[k + 1..] {
                    let known = |t: &[Arc<Edge>; 2]| {
                        t.iter().all(|x| Arc::ptr_eq(x, a) || Arc::ptr_eq(x, b))
                    };
                    if !Arc::ptr_eq(a, b)
                        && !shared_ends(a, b, p.deflection).is_empty()
                        && !twins.iter().any(known)
                    {
                        twins.push([a.clone(), b.clone()]);
                    }
                }
            }
        }
        // (a twin with the other)
        loop {
            let before = marked.len();
            for t in &twins {
                if t.iter().any(|e| marked.contains(&ptr(e))) {
                    marked.extend(t.iter().map(ptr));
                }
            }
            if marked.len() == before {
                break;
            }
        }
        if std::env::var_os("NURBIX_TESS_TRACE").is_some() {
            eprintln!(
                "tess: crossed faces {crossed:?}, {} edges marked",
                marked.len()
            );
        }
        if marked.is_empty() {
            break;
        }
        let mut originals: HashMap<*const Edge, Arc<Edge>> = HashMap::new();
        for c in part
            .faces
            .iter()
            .flat_map(|f| &f.loops)
            .flat_map(|l| &l.coedges)
        {
            if marked.contains(&ptr(&c.edge)) {
                originals
                    .entry(ptr(&c.edge))
                    .or_insert_with(|| c.edge.clone());
            }
        }
        let mut drawn: HashMap<*const Edge, (f64, Vec<Vec3>)> = HashMap::new();
        for (k, e) in &originals {
            let twin = twins.iter().flatten().any(|t| Arc::ptr_eq(t, e));
            let d = match finer.get(k) {
                Some((d, _)) => d / 3.0,
                None if twin => p.deflection,
                None => p.deflection / 3.0,
            };
            drawn.insert(*k, (d, e.polyline(d)));
        }
        for [a, b] in &twins {
            let (Some((da, pa)), Some((db, pb))) = (drawn.get(&ptr(a)), drawn.get(&ptr(b))) else {
                continue;
            };
            let (da, db) = (*da, *db);
            let [pa, pb] = side_by_side([a, b], [pa.clone(), pb.clone()], da.max(db));
            drawn.insert(ptr(a), (da, pa));
            drawn.insert(ptr(b), (db, pb));
        }
        for (k, (d, pts)) in drawn {
            let e = &originals[&k];
            let copy = Edge::new(Curve::Polyline(Arc::new(pts)), e.start, e.end, true);
            finer.insert(k, (d, Arc::new(copy)));
        }
        let redo: Vec<usize> = (0..part.faces.len())
            .filter(|&i| {
                part.faces[i]
                    .loops
                    .iter()
                    .flat_map(|l| &l.coedges)
                    .any(|c| marked.contains(&ptr(&c.edge)))
            })
            .collect();
        for &i in &redo {
            let mut g = part.faces[i].clone();
            for c in g.loops.iter_mut().flat_map(|l| l.coedges.iter_mut()) {
                if let Some((_, r)) = finer.get(&ptr(&c.edge)) {
                    c.edge = r.clone();
                }
            }
            changed.insert(i, g);
        }
        let again: Vec<(usize, FaceMesh)> = redo
            .par_iter()
            .map(|&i| (i, mesh_face(&changed[&i])))
            .collect();
        for (i, r) in again {
            let was = std::mem::replace(&mut results[i], r);
            first.entry(i).or_insert(was);
        }
    }
    let open = |meshes: Vec<&FaceMesh>| {
        let diag = part.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
        let mut m = TriMesh::default();
        for t in meshes.iter().filter_map(|r| r.0.as_ref().ok()) {
            m.append(t);
        }
        m.weld(1e-6 * diag);
        let mut dir: HashSet<(u32, u32)> = HashSet::new();
        for t in &m.triangles {
            for k in 0..3 {
                dir.insert((t[k], t[(k + 1) % 3]));
            }
        }
        let failed = meshes.iter().filter(|r| r.0.is_err()).count();
        (
            failed,
            dir.iter().filter(|(a, b)| !dir.contains(&(*b, *a))).count(),
        )
    };
    // finer edges that left the faces along them less closed (crossings of the face's
    // own, not of the chords' sag, that splitting meets as well): the first meshes are kept
    if !first.is_empty() {
        let now = open(first.keys().map(|&i| &results[i]).collect());
        let before = open(first.values().collect());
        if std::env::var_os("NURBIX_TESS_TRACE").is_some() {
            eprintln!(
                "tess: faces meshed again {}: (failed, open) {before:?} -> {now:?}",
                first.len()
            );
        }
        if now > before {
            for (i, r) in first {
                results[i] = r;
                changed.remove(&i);
            }
        }
    }
    // a boundary that crosses itself however fine it is drawn (an edge that ends a hair to the
    // wrong side of the next one), a face no more than a chord wide: laid as they are, where
    // that closes better
    let off = |r: &FaceMesh| r.1 || (r.0.as_ref()).map_or(true, |m| m.triangles.is_empty());
    let still = (0..results.len()).filter(|&i| laid && off(&results[i]));
    let still: Vec<usize> = still.collect();
    if !still.is_empty() {
        let before = open(results.iter().collect());
        let again: Vec<FaceMesh> = (still.par_iter())
            .map(|i| mesh_with(changed.get(i).unwrap_or(&part.faces[*i]), true))
            .collect();
        let swap = |results: &mut Vec<FaceMesh>, new: Vec<FaceMesh>| -> Vec<FaceMesh> {
            let new = still.iter().zip(new);
            new.map(|(i, r)| std::mem::replace(&mut results[*i], r))
                .collect()
        };
        let was = swap(&mut results, again);
        if open(results.iter().collect()) >= before {
            swap(&mut results, was);
        }
    }
    if heal {
        // (a fiftieth of the chords' sag at the default deflection: the points moved or added
        // stay on the surfaces to well within what the triangles keep anyway)
        let diag = part.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
        heal_t_junctions(&mut results, 1e-5 * diag, p.deflection);
    }
    let mut mesh = TriMesh::default();
    let mut tags: Vec<u32> = Vec::new();
    let mut report = TessReport {
        faces: part.faces.len(),
        ..Default::default()
    };
    for (i, (r, _)) in results.into_iter().enumerate() {
        match r {
            Ok(m) => {
                let start = mesh.vertices.len() as u32;
                mesh.append(&m);
                tags.extend(std::iter::repeat_n(i as u32, m.triangles.len()));
                report.face_vertices.push(start..mesh.vertices.len() as u32);
            }
            Err(why) => {
                report.failed_faces += 1;
                report.failures.push((i, why));
                let at = mesh.vertices.len() as u32;
                report.face_vertices.push(at..at);
            }
        }
    }
    drop_fins(&mut mesh, &mut tags, p.deflection);
    (mesh, tags, report)
}

/// The ends two edges share and leave in one direction, all but: for each, whether it is the
/// first's end (not its start), and the second's.
fn shared_ends(a: &Edge, b: &Edge, deflection: f64) -> Vec<[bool; 2]> {
    let out = |e: &Edge, end: bool| {
        let (ta, tb) = e.range();
        let way = e.curve.tangent(if end { tb } else { ta }) * (tb - ta).signum();
        let way = if end { way * -1.0 } else { way };
        (
            if end { e.end } else { e.start },
            way * (1.0 / way.length().max(1e-300)),
        )
    };
    let all = [[false, false], [false, true], [true, false], [true, true]];
    all.into_iter()
        .filter(|[x, y]| {
            let ((p, u), (q, v)) = (out(a, *x), out(b, *y));
            (p - q).length() < 1e-3 * deflection && u.dot(v) > 0.98
        })
        .collect()
}

/// Two edges' points, those near an end both leave side by side put at the same places of both:
/// chords that begin and end elsewhere would cross there however short they are.
fn side_by_side(edges: [&Edge; 2], mut points: [Vec<Vec3>; 2], deflection: f64) -> [Vec<Vec3>; 2] {
    let foot = |k: usize, q: Vec3| edges[k].curve.point(crate::exact::param_on(edges[k], q));
    for ends in shared_ends(edges[0], edges[1], deflection) {
        let turn = |points: &mut [Vec<Vec3>; 2]| {
            for k in 0..2 {
                if ends[k] {
                    points[k].reverse();
                }
            }
        };
        turn(&mut points);
        // how far the two run nearer each other than their chords could tell
        let near = |k: usize| {
            let own = &points[k];
            let inner = own[1..own.len() - 1].iter();
            inner
                .take_while(|q| (foot(1 - k, **q) - **q).length() < 3.0 * deflection)
                .count()
        };
        let near = [near(0), near(1)];
        // the places, as points of the first with how far along it they lie
        let from = points[0][0];
        let mut along = vec![0.0];
        for w in points[0].windows(2) {
            along.push(along[along.len() - 1] + (w[1] - w[0]).length());
        }
        let far = |q: Vec3| {
            let on = |i: usize| {
                let (a, b) = (points[0][i], points[0][i + 1]);
                let t = ((q - a).dot(b - a) / (b - a).dot(b - a).max(1e-300)).clamp(0.0, 1.0);
                (
                    (a + (b - a) * t - q).length(),
                    along[i] + (along[i + 1] - along[i]) * t,
                )
            };
            (0..points[0].len() - 1)
                .map(on)
                .min_by(|x, y| x.0.total_cmp(&y.0))
                .map_or(0.0, |x| x.1)
        };
        let own = points[0][1..=near[0]].iter().copied();
        let others = points[1][1..=near[1]].iter().map(|q| foot(0, *q));
        let mut places: Vec<(f64, Vec3)> = own.chain(others).map(|q| (far(q), q)).collect();
        if places.is_empty() {
            turn(&mut points);
            continue;
        }
        places.sort_by(|x, y| x.0.total_cmp(&y.0));
        let last = places[places.len() - 1].0;
        let least = 0.2 * last / near[0].max(near[1]).max(1) as f64;
        let mut kept: Vec<Vec3> = Vec::new();
        let mut at = 0.0;
        for (s, q) in places {
            if s - at > least {
                kept.push(q);
                at = s;
            }
        }
        let twins = kept.iter().map(|q| foot(1, *q)).collect::<Vec<_>>();
        for (k, near_end) in [(0, kept), (1, twins)] {
            let own = &points[k];
            let Some(end) = near_end.last().copied() else {
                continue;
            };
            // (what goes on after them: not a point hard by the last of them)
            let mut rest = near[k] + 1;
            while rest + 1 < own.len() && (own[rest] - end).length() < least {
                rest += 1;
            }
            let mut all = vec![if k == 0 { from } else { own[0] }];
            all.extend(near_end);
            all.extend_from_slice(&own[rest..]);
            points[k] = all;
        }
        turn(&mut points);
    }
    points
}

/// The open boundary edges (used by one triangle) of a face's mesh: (triangle, side).
fn boundary_sides(m: &TriMesh) -> Vec<(usize, usize)> {
    use std::collections::HashMap;
    let mut uses: HashMap<(u32, u32), usize> = HashMap::new();
    for t in &m.triangles {
        for k in 0..3 {
            let (a, b) = (t[k], t[(k + 1) % 3]);
            *uses.entry((a.min(b), a.max(b))).or_default() += 1;
        }
    }
    let mut out = Vec::new();
    for (i, t) in m.triangles.iter().enumerate() {
        for k in 0..3 {
            let (a, b) = (t[k], t[(k + 1) % 3]);
            if uses[&(a.min(b), a.max(b))] == 1 {
                out.push((i, k));
            }
        }
    }
    out
}

/// The faces' meshes with every rim point (on a side used by one triangle) moved onto the first
/// rim point met within `tol` of it, of whichever face.
fn snap_rims(meshes: &[Option<TriMesh>], tol: f64) -> Vec<Option<TriMesh>> {
    use std::collections::{HashMap, HashSet};
    let mut out = meshes.to_vec();
    let cell = (2.0 * tol).max(1e-300);
    let key = |p: Vec3| {
        [
            (p.x / cell).floor() as i64,
            (p.y / cell).floor() as i64,
            (p.z / cell).floor() as i64,
        ]
    };
    let mut canon: HashMap<[i64; 3], Vec<Vec3>> = HashMap::new();
    for m in out.iter_mut().flatten() {
        let mut rim: Vec<u32> = Vec::new();
        let mut seen: HashSet<u32> = HashSet::new();
        for (t, k) in boundary_sides(m) {
            let tri = m.triangles[t];
            for v in [tri[k], tri[(k + 1) % 3]] {
                if seen.insert(v) {
                    rim.push(v);
                }
            }
        }
        for v in rim {
            let p = m.vertices[v as usize];
            let c = key(p);
            let found = (-1..=1)
                .flat_map(|x| {
                    (-1..=1)
                        .flat_map(move |y| (-1..=1).map(move |z| [c[0] + x, c[1] + y, c[2] + z]))
                })
                .filter_map(|k| canon.get(&k))
                .flatten()
                .copied()
                .find(|q| (*q - p).length() <= tol);
            match found {
                Some(q) => m.vertices[v as usize] = q,
                None => canon.entry(c).or_default().push(p),
            }
        }
    }
    out
}

/// Faces meeting along edges that are one in space but not in the file (a long edge on one
/// side, two on the other, apart by its tolerance) sample them differently: a point of one
/// face's rim lies on a side of the other's, a T-junction, and the mesh does not close there.
/// Each such side is split at the points lying on it (within `tol`), its triangle fanned from
/// its third corner through them; kept only when the faces are left less open.
fn heal_t_junctions(results: &mut [FaceMesh], tol: f64, deflection: f64) {
    use std::collections::{HashMap, HashSet};
    let original: Vec<Option<TriMesh>> =
        results.iter().map(|r| r.0.as_ref().ok().cloned()).collect();
    // the faces' rim points within the tolerance of one another made one first (a corner the
    // two faces reach by different ways, a hair apart), so that the faces can share points
    let snapped = snap_rims(&original, tol);
    let meshes: Vec<Option<&TriMesh>> = snapped.iter().map(|m| m.as_ref()).collect();
    // every face's rim points, binned
    let sides: Vec<Vec<(usize, usize)>> = meshes
        .iter()
        .map(|m| m.map(boundary_sides).unwrap_or_default())
        .collect();
    let mut lens = Vec::new();
    let mut rim: Vec<(usize, Vec3)> = Vec::new();
    for (f, m) in meshes.iter().enumerate() {
        let Some(m) = m else { continue };
        let mut seen: HashSet<u32> = HashSet::new();
        for &(t, k) in &sides[f] {
            let tri = m.triangles[t];
            let (a, b) = (tri[k], tri[(k + 1) % 3]);
            lens.push((m.vertices[a as usize] - m.vertices[b as usize]).length());
            for v in [a, b] {
                if seen.insert(v) {
                    rim.push((f, m.vertices[v as usize]));
                }
            }
        }
    }
    if rim.is_empty() {
        return;
    }
    lens.sort_by(f64::total_cmp);
    let cell = lens[lens.len() / 2].max(100.0 * tol);
    let key = |p: Vec3| {
        [
            (p.x / cell).floor() as i64,
            (p.y / cell).floor() as i64,
            (p.z / cell).floor() as i64,
        ]
    };
    let mut bins: HashMap<[i64; 3], Vec<usize>> = HashMap::new();
    for (i, (_, p)) in rim.iter().enumerate() {
        bins.entry(key(*p)).or_default().push(i);
    }
    // the open sides of all faces, to tell whether a change closes more than it opens: points
    // one only if equal (the faces' points on a shared edge are the edge's own, and a point
    // put on a side is the other face's own), so that a crack below a weld's tolerance counts
    let open_count = |meshes: &[Option<TriMesh>]| -> usize {
        let bitsk = |q: Vec3| [q.x.to_bits(), q.y.to_bits(), q.z.to_bits()];
        let mut dir: HashSet<([u64; 3], [u64; 3])> = HashSet::new();
        for m in meshes.iter().flatten() {
            for t in &m.triangles {
                for k in 0..3 {
                    let (a, b) = (
                        m.vertices[t[k] as usize],
                        m.vertices[t[(k + 1) % 3] as usize],
                    );
                    dir.insert((bitsk(a), bitsk(b)));
                }
            }
        }
        dir.iter()
            .filter(|(a, b)| a != b && !dir.contains(&(*b, *a)))
            .count()
    };
    let mut healed: Vec<Option<TriMesh>> = meshes.iter().map(|m| m.cloned()).collect();
    for (f, m) in meshes.iter().enumerate() {
        let Some(m) = m else { continue };
        let mut out = (*m).clone();
        // per triangle, the points to put on each of its open sides
        let mut splits: HashMap<usize, Vec<(usize, Vec<Vec3>)>> = HashMap::new();
        for &(t, k) in &sides[f] {
            let tri = m.triangles[t];
            let (a, b) = (
                m.vertices[tri[k] as usize],
                m.vertices[tri[(k + 1) % 3] as usize],
            );
            let d = b - a;
            let dd = d.dot(d);
            if dd <= 0.0 {
                continue;
            }
            let (lo, hi) = (
                key(Vec3::new(
                    a.x.min(b.x) - tol,
                    a.y.min(b.y) - tol,
                    a.z.min(b.z) - tol,
                )),
                key(Vec3::new(
                    a.x.max(b.x) + tol,
                    a.y.max(b.y) + tol,
                    a.z.max(b.z) + tol,
                )),
            );
            let mut on: Vec<(f64, Vec3)> = Vec::new();
            for x in lo[0]..=hi[0] {
                for y in lo[1]..=hi[1] {
                    for z in lo[2]..=hi[2] {
                        for &i in bins.get(&[x, y, z]).map_or(&[][..], |v| v.as_slice()) {
                            let (g, p) = rim[i];
                            if g == f {
                                continue;
                            }
                            let s = (p - a).dot(d) / dd;
                            if s <= 0.0 || s >= 1.0 {
                                continue;
                            }
                            let q = a + d * s;
                            // (a point near an end but not on it splits too: the faces
                            // must share the very points to meet)
                            if (p - q).length() <= tol
                                && p != a
                                && p != b
                                && !on.iter().any(|(_, o)| *o == p)
                            {
                                on.push((s, p));
                            }
                        }
                    }
                }
            }
            if !on.is_empty() {
                on.sort_by(|x, y| x.0.total_cmp(&y.0));
                splits
                    .entry(t)
                    .or_default()
                    .push((k, on.into_iter().map(|x| x.1).collect()));
            }
        }
        if splits.is_empty() {
            continue;
        }
        // each split triangle fanned: its corners and the points on its sides, in order round
        // it, from a corner on no split side (else its centre)
        let mut keep: Vec<[u32; 3]> = Vec::new();
        let has_normals = m.normals.len() == m.vertices.len();
        let blend = |ns: &[(Vec3, f64)]| {
            let n = ns.iter().fold(Vec3::ZERO, |acc, (v, w)| acc + *v * *w);
            n * (1.0 / n.length().max(1e-300))
        };
        for (t, tri) in m.triangles.iter().enumerate() {
            let Some(list) = splits.get(&t) else {
                keep.push(*tri);
                continue;
            };
            let mut ring: Vec<u32> = Vec::new();
            for k in 0..3 {
                ring.push(tri[k]);
                if let Some((_, pts)) = list.iter().find(|(kk, _)| *kk == k) {
                    let (ia, ib) = (tri[k] as usize, tri[(k + 1) % 3] as usize);
                    let (a, b) = (m.vertices[ia], m.vertices[ib]);
                    for p in pts {
                        out.vertices.push(*p);
                        if has_normals {
                            let s = ((*p - a).dot(b - a) / (b - a).dot(b - a)).clamp(0.0, 1.0);
                            out.normals
                                .push(blend(&[(m.normals[ia], 1.0 - s), (m.normals[ib], s)]));
                        }
                        ring.push((out.vertices.len() - 1) as u32);
                    }
                }
            }
            let split_corner = |k: usize| list.iter().any(|(kk, _)| *kk == k || (*kk + 1) % 3 == k);
            match (0..3).find(|&k| !split_corner(k)) {
                Some(k) => {
                    let start = ring.iter().position(|&v| v == tri[k]).unwrap_or(0);
                    ring.rotate_left(start);
                    for w in 1..ring.len() - 1 {
                        keep.push([ring[0], ring[w], ring[w + 1]]);
                    }
                }
                None => {
                    let c = (out.vertices[tri[0] as usize]
                        + out.vertices[tri[1] as usize]
                        + out.vertices[tri[2] as usize])
                        * (1.0 / 3.0);
                    out.vertices.push(c);
                    if has_normals {
                        let w: Vec<(Vec3, f64)> =
                            tri.iter().map(|&v| (m.normals[v as usize], 1.0)).collect();
                        out.normals.push(blend(&w));
                    }
                    let ci = (out.vertices.len() - 1) as u32;
                    for w in 0..ring.len() {
                        keep.push([ring[w], ring[(w + 1) % ring.len()], ci]);
                    }
                }
            }
        }
        out.triangles = keep;
        if !has_normals {
            out.normals.clear();
        }
        healed[f] = Some(out);
    }
    if open_count(&healed) < open_count(&original) {
        // (faces that close but for rounding have nothing to split: where sides a tolerance
        // apart were taken for one, as at a sliver of a face, the mending itself opens them.
        // Their points are made one at the most. Fins go afterwards, and open nothing)
        let closed = |meshes: &[Option<TriMesh>]| {
            let mut all = TriMesh::default();
            let mut tags: Vec<u32> = Vec::new();
            for (f, m) in meshes.iter().enumerate() {
                let Some(m) = m else { continue };
                all.append(m);
                tags.resize(all.triangles.len(), f as u32);
            }
            drop_fins(&mut all, &mut tags, deflection);
            all.weld(1e-2 * tol);
            all.is_watertight()
        };
        if !closed(&healed) && closed(&original) {
            if !closed(&snapped) {
                return;
            }
            healed = snapped;
        }
        for (r, h) in results.iter_mut().zip(healed) {
            if let (Ok(m), Some(h)) = (r.0.as_mut(), h) {
                *m = h;
            }
        }
    }
}

/// Drops the pairs of triangles of two faces that lie on the same three points turned opposite
/// ways. A face takes three consecutive points of a boundary curve as a triangle (an ear
/// between the points and their chord) where the curve bends away from it in its parameters;
/// when the face across the curve sees it bend away too (two equal cylinders meeting at a
/// mitre, as the rounded corners of NIST CTC-05 and FTC-07 do), the two ears lie on each other:
/// a fin of no volume, its chord used by four triangles. Without them the faces meet along the
/// chord.
pub(crate) fn drop_fins(mesh: &mut TriMesh, tags: &mut Vec<u32>, deflection: f64) {
    use rayon::prelude::*;
    let corners = |t: &[u32; 3]| t.map(|i| mesh.vertices[i as usize]);
    // the corners' bits, turned to start at the least: the same for the same turn
    let key = |t: &[u32; 3]| -> Option<[[u64; 3]; 3]> {
        let k = corners(t).map(|p| [p.x.to_bits(), p.y.to_bits(), p.z.to_bits()]);
        if k[0] == k[1] || k[1] == k[2] || k[2] == k[0] {
            return None;
        }
        let m = (0..3).min_by_key(|&j| k[j]).unwrap_or(0);
        Some([k[m], k[(m + 1) % 3], k[(m + 2) % 3]])
    };
    // the same for both turns (the least corner, then the other two in order)
    let mix = |k: &[[u64; 3]; 3]| {
        let (b, c) = if k[1] < k[2] {
            (k[1], k[2])
        } else {
            (k[2], k[1])
        };
        [k[0], b, c]
            .iter()
            .flatten()
            .fold(0x9e37_79b9_7f4a_7c15u64, |h, &w| {
                let x = (h ^ w).wrapping_mul(0xbf58_476d_1ce4_e5b9);
                x ^ (x >> 31)
            })
    };
    // an ear lies within the sagitta of its curve's chord over two steps (four times that of
    // one, which the deflection bounds): only such flat triangles can be one
    let mut flat: Vec<(u64, usize)> = mesh
        .triangles
        .par_iter()
        .enumerate()
        .filter_map(|(i, t)| {
            let p = corners(t);
            let longest = (0..3)
                .map(|k| (p[(k + 1) % 3] - p[k]).length())
                .fold(0.0, f64::max);
            let flat = longest > 0.0
                && (p[1] - p[0]).cross(p[2] - p[0]).length() <= 4.0 * deflection * longest;
            flat.then(|| key(t).map(|k| (mix(&k), i))).flatten()
        })
        .collect();
    flat.par_sort_unstable();
    let mut dropped = vec![false; mesh.triangles.len()];
    let mut any = false;
    for run in flat.chunk_by(|a, b| a.0 == b.0) {
        for (x, &(_, i)) in run.iter().enumerate() {
            if dropped[i] {
                continue;
            }
            let Some(k) = key(&mesh.triangles[i]) else {
                continue;
            };
            let turned = [k[0], k[2], k[1]];
            let pair = run[x + 1..].iter().find(|&&(_, j)| {
                !dropped[j] && tags[j] != tags[i] && key(&mesh.triangles[j]) == Some(turned)
            });
            if let Some(&(_, j)) = pair {
                dropped[i] = true;
                dropped[j] = true;
                any = true;
            }
        }
    }
    if !any {
        return;
    }
    let mut k = 0;
    mesh.triangles.retain(|_| {
        k += 1;
        !dropped[k - 1]
    });
    let mut k = 0;
    tags.retain(|_| {
        k += 1;
        !dropped[k - 1]
    });
}

type Uv = (f64, f64);

thread_local! {
    /// Set when a face's boundary segments crossed one another as they went into its
    /// triangulation (see [`tessellate_part_tagged`]).
    static CROSSED: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
    /// Set where a face a hair off at a corner is laid as it is (see [`tessellate_part_laid`]).
    static AS_IS: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

/// The 3D points at the ends of a face's boundary segments that cross one another in its
/// parameters (strictly: segments meeting at a point or touching are not counted).
fn boundary_crossings(face: &Face, p: &TessParams) -> Vec<Vec3> {
    let turned = well_placed(face);
    let face = turned.as_ref().unwrap_or(face);
    let Some(polys) = boundary_polygons(face, p) else {
        return Vec::new();
    };
    // segments: (poly, index of the first point)
    let segs: Vec<(usize, usize)> = polys
        .iter()
        .enumerate()
        .flat_map(|(k, pl)| (0..pl.uv.len()).map(move |i| (k, i)))
        .collect();
    if segs.len() < 4 {
        return Vec::new();
    }
    let end = |(k, i): (usize, usize)| {
        let pl = &polys[k].uv;
        (pl[i], pl[(i + 1) % pl.len()])
    };
    let (mut lo, mut hi) = ((f64::MAX, f64::MAX), (f64::MIN, f64::MIN));
    for pl in &polys {
        for q in &pl.uv {
            lo = (lo.0.min(q.0), lo.1.min(q.1));
            hi = (hi.0.max(q.0), hi.1.max(q.1));
        }
    }
    let n = (segs.len() as f64).sqrt().ceil().clamp(1.0, 512.0) as i64;
    let (cu, cv) = (
        ((hi.0 - lo.0) / n as f64).max(1e-300),
        ((hi.1 - lo.1) / n as f64).max(1e-300),
    );
    let cell = |q: Uv| {
        (
            (((q.0 - lo.0) / cu) as i64).clamp(0, n - 1),
            (((q.1 - lo.1) / cv) as i64).clamp(0, n - 1),
        )
    };
    let mut grid: std::collections::HashMap<(i64, i64), Vec<usize>> = Default::default();
    for (s, &g) in segs.iter().enumerate() {
        let (a, b) = end(g);
        let (ca, cb) = (cell(a), cell(b));
        if (cb.0 - ca.0).abs() * (cb.1 - ca.1).abs() > 4096 {
            continue;
        }
        for x in ca.0.min(cb.0)..=ca.0.max(cb.0) {
            for y in ca.1.min(cb.1)..=ca.1.max(cb.1) {
                grid.entry((x, y)).or_default().push(s);
            }
        }
    }
    let orient = |a: Uv, b: Uv, c: Uv| (b.0 - a.0) * (c.1 - a.1) - (b.1 - a.1) * (c.0 - a.0);
    let mut out = Vec::new();
    let mut seen = std::collections::HashSet::new();
    for list in grid.values() {
        for x in 0..list.len() {
            for y in x + 1..list.len() {
                let (s, t) = (list[x].min(list[y]), list[x].max(list[y]));
                if !seen.insert((s, t)) {
                    continue;
                }
                let ((a, b), (c, d)) = (end(segs[s]), end(segs[t]));
                // each end clearly to one side of the other segment's line (two segments on
                // one line, a slit walked back, only seem to cross by rounding)
                let side = |a: Uv, b: Uv, c: Uv| {
                    let l = (b.0 - a.0).hypot(b.1 - a.1);
                    let o = orient(a, b, c);
                    if o.abs() <= 1e-12 * l * (l + (c.0 - a.0).hypot(c.1 - a.1)) {
                        0.0
                    } else {
                        o
                    }
                };
                let crosses =
                    side(a, b, c) * side(a, b, d) < 0.0 && side(c, d, a) * side(c, d, b) < 0.0;
                if crosses {
                    for (k, i) in [segs[s], segs[t]] {
                        let pl = &polys[k];
                        out.extend(pl.p3[i]);
                        out.extend(pl.p3[(i + 1) % pl.uv.len()]);
                    }
                }
            }
        }
    }
    out
}

#[derive(Clone)]
struct Poly {
    uv: Vec<Uv>,
    /// Exact 3D position for boundary vertices (`None` ⇒ evaluate the surface).
    p3: Vec<Option<Vec3>>,
}

struct LoopUv {
    poly: Poly,
    wu: i32,
    wv: i32,
}

fn at(q: Uv, axis: usize) -> f64 {
    if axis == 0 {
        q.0
    } else {
        q.1
    }
}

fn shift(q: &mut Uv, axis: usize, d: f64) {
    if axis == 0 {
        q.0 += d;
    } else {
        q.1 += d;
    }
}

/// Unroll a loop into UV coordinates edge by edge.
///
/// * parameters are kept continuous along the loop (periodic unwrapping),
/// * an edge that immediately retraces an earlier one in the opposite direction at the same
///   UV position (a seam meeting a pole/apex) is moved to the other side of the seam,
/// * degenerate edges (poles) disappear, leaving a traversal of the pole line between
///   the neighbouring edges.
fn loop_to_uv(face: &Face, l: &crate::topo::Loop, defl: f64) -> Option<LoopUv> {
    let surface = &face.surface;
    let sense = if face.same_sense { 1.0 } else { -1.0 };
    let mut uv: Vec<Uv> = Vec::new();
    let mut p3: Vec<Option<Vec3>> = Vec::new();
    let mut hint: Option<Uv> = None;
    let mut used: Vec<(*const crate::topo::Edge, bool, Vec<Uv>)> = Vec::new();
    let same = |a: Vec3, b: Vec3| (a - b).length() <= 1e-12 * (1.0 + a.length());
    // two parameters of the point `p` the same but for rounding, which grows with them (a
    // length along a ten metre cylinder in millimetres) and with how far out `p` lies
    let even = |x: f64, y: f64, p: Vec3| {
        (x - y).abs() <= 1e-12 * (1.0 + x.abs().max(y.abs()) + 1e-3 * p.length())
    };
    // where one coedge ends and the next begins: the same point, unless the parameters jump
    // (a seam). Edges taken from different sources meet only to their own tolerance; a gap far
    // below the deflection left in the boundary makes near-coincident constraint points.
    let joined = |a: Vec3, b: Vec3, qa: Uv, qb: Uv| {
        let near_uv = |x: f64, y: f64| (x - y).abs() <= 1e-3 * (1.0 + x.abs());
        (same(a, b) && even(qa.0, qb.0, a) && even(qa.1, qb.1, a))
            || ((a - b).length() <= 1e-2 * defl && near_uv(qa.0, qb.0) && near_uv(qa.1, qb.1))
    };

    // a loop is walked from a vertex off any pole or apex: there the parameter along the
    // collapsed direction means nothing, and the first point has no neighbour yet to take it from
    let poles = poles(surface);
    let pole_at = |p: Vec3| {
        poles
            .iter()
            .find(|(q, _)| (p - *q).length() <= 1e-2 * defl)
            .map(|&(_, axis)| axis)
    };
    let collapsed = |p: Vec3| pole_at(p).is_some();
    let begin = |ce: &crate::topo::CoEdge| {
        if ce.forward {
            ce.edge.start
        } else {
            ce.edge.end
        }
    };
    let first = (0..l.coedges.len())
        .find(|&k| !collapsed(begin(&l.coedges[k])))
        .unwrap_or(0);
    let order = l.coedges[first..].iter().chain(&l.coedges[..first]);
    // where the walk leaves a pole along the next edge (its first point off the pole), and
    // whether it crossed a seam going back along it (the face then goes once round)
    let mut crossings: Vec<usize> = Vec::new();
    let mut seam = false;
    for ce in order {
        if collapsed(begin(ce)) {
            crossings.push(uv.len());
        }
        let mut pts = ce.edge.polyline(defl);
        if !ce.forward {
            pts.reverse();
        }
        let mut seg: Vec<Uv> = Vec::with_capacity(pts.len());
        for p in &pts {
            let mut q = surface.inverse(*p, hint);
            // at a pole the collapsed parameter stays where the walk came from
            if let (Some(axis), Some(h)) = (pole_at(*p), hint) {
                if axis == 0 {
                    q.0 = h.0;
                } else {
                    q.1 = h.1;
                }
            }
            hint = Some(q);
            seg.push(q);
        }
        // ... except where an edge leaves a pole: there it is the edge's own, so the loop runs
        // along the pole line from the last edge to this one (as the face's image does)
        if seg.len() >= 2 {
            if let Some(axis) = pole_at(pts[0]) {
                if pole_at(pts[1]).is_none() {
                    if axis == 0 {
                        seg[0].0 = seg[1].0;
                    } else {
                        seg[0].1 = seg[1].1;
                    }
                }
            }
        }
        // a pole inside the edge (a boolean rebuilds the two meridians meeting there as one
        // chain): the walk arrives with the parameter it came with and leaves with the next
        // point's, as it does between two edges
        let mut leaves: Vec<usize> = Vec::new();
        let mut k = 1;
        while k + 1 < pts.len() {
            if let Some(axis) = pole_at(pts[k]).filter(|_| pole_at(pts[k + 1]).is_none()) {
                let mut q = seg[k];
                if axis == 0 {
                    q.0 = seg[k + 1].0;
                } else {
                    q.1 = seg[k + 1].1;
                }
                pts.insert(k + 1, pts[k]);
                seg.insert(k + 1, q);
                leaves.push(k + 1);
                k += 1;
            }
            k += 1;
        }
        let key = Arc::as_ptr(&ce.edge);
        if seg.len() >= 2 {
            let retrace = used.iter().any(|(k, fwd, prev)| {
                *k == key
                    && *fwd != ce.forward
                    && prev.len() == seg.len()
                    && prev.iter().rev().zip(&seg).all(|(a, b)| {
                        let near = |x: f64, y: f64| (x - y).abs() < 1e-9 * (1.0 + x.abs());
                        near(a.0, b.0) && near(a.1, b.1)
                    })
            });
            if retrace {
                let dv = seg[seg.len() - 1].1 - seg[0].1;
                // seam traversed down ⇒ interior lies at smaller u (for a face with its own sense)
                let dir = if dv < 0.0 { -1.0 } else { 1.0 };
                let axis = if surface.period_u().is_some() { 0 } else { 1 };
                let period = if axis == 0 {
                    surface.period_u()
                } else {
                    surface.period_v()
                };
                // on a non-periodic surface a retraced edge is a genuine slit: keep it in place
                if let Some(period) = period {
                    for q in &mut seg {
                        shift(q, axis, dir * sense * period);
                    }
                    hint = seg.last().copied();
                    seam = true;
                }
            } else {
                // a slit walked back not quite where it went (its points off the surface by
                // the model's slack, found again from other hints): it goes back where it
                // went, or its two sides cross each other
                let reach = seg
                    .iter()
                    .map(|q| (q.0 - seg[0].0).abs().max((q.1 - seg[0].1).abs()))
                    .fold(0.0f64, f64::max);
                // (each parameter by its own measure: beside a length of thirty metres a whole
                // turn round is little, and yet the other side of the face)
                let near = |x: f64, y: f64, period: Option<f64>| {
                    (x - y).abs() <= 1e-3 * reach.min(period.unwrap_or(f64::MAX))
                };
                let back = used.iter().find(|(k, fwd, prev)| {
                    *k == key
                        && *fwd != ce.forward
                        && prev.len() == seg.len()
                        && prev.iter().rev().zip(&seg).all(|(a, b)| {
                            near(a.0, b.0, surface.period_u()) && near(a.1, b.1, surface.period_v())
                        })
                });
                if let Some((_, _, prev)) = back {
                    seg = prev.iter().rev().copied().collect();
                    hint = seg.last().copied();
                }
            }
        }
        used.push((key, ce.forward, seg.clone()));

        for (k, (p, q)) in pts.iter().zip(seg).enumerate() {
            if k == 0 {
                if let (Some(lq), Some(Some(lp))) = (uv.last(), p3.last()) {
                    if joined(*lp, *p, *lq, q) {
                        continue;
                    }
                }
            }
            if leaves.contains(&k) {
                crossings.push(uv.len());
            }
            uv.push(q);
            p3.push(Some(*p));
        }
    }
    // closed loop: the last point repeats the first (where the loop winds round, a whole
    // number of periods on: kept, it would come twice once the loop is closed a period on)
    let periods_on = |a: Vec3, b: Vec3, qa: Uv, qb: Uv| {
        let whole = |x: f64, y: f64, per: Option<f64>| match per {
            Some(t) => ((x - y) / t - ((x - y) / t).round()).abs() < 1e-9,
            None => even(x, y, a),
        };
        (a - b).length() <= 1e-2 * defl
            && (qa != qb)
            && whole(qb.0, qa.0, surface.period_u())
            && whole(qb.1, qa.1, surface.period_v())
    };
    let close = |uv: &mut Vec<Uv>, p3: &mut Vec<Option<Vec3>>| {
        while uv.len() > 1 {
            let (f, e) = (uv[0], uv[uv.len() - 1]);
            let (pf, pe) = (p3[0].unwrap(), p3[p3.len() - 1].unwrap());
            if joined(pf, pe, f, e) || periods_on(pf, pe, f, e) {
                uv.pop();
                p3.pop();
            } else {
                break;
            }
        }
    };
    close(&mut uv, &mut p3);
    if uv.len() < 3 {
        return None;
    }
    let first3 = p3[0].unwrap();
    let (mut cu, cv) = surface.inverse(first3, hint);
    // (at a pole its own parameter means nothing: the walk came back there with this one)
    if let (Some(0), Some(h), Some(period)) = (pole_at(first3), hint, surface.period_u()) {
        cu = uv[0].0 + ((h.0 - uv[0].0) / period).round() * period;
    }
    let wind = |d: f64, per: Option<f64>| per.map_or(0, |p| (d / p).round() as i32);
    let mut wu = wind(cu - uv[0].0, surface.period_u());
    let mut wv = wind(cv - uv[0].1, surface.period_v());
    // a loop through a pole between two edges does not wind round it: they meet there at an
    // angle the nearest turn misjudges from half a turn up, so it goes round the pole the other
    // way (a seam walked there and back does go round, and stays so)
    let last_crossing = crossings.iter().rev().find(|&&k| k > 0 && k < uv.len());
    if let Some(&k) = last_crossing.filter(|_| !seam) {
        for (axis, w, period) in [
            (0, &mut wu, surface.period_u()),
            (1, &mut wv, surface.period_v()),
        ] {
            if let (Some(period), true) = (period, *w != 0) {
                for q in &mut uv[k..] {
                    shift(q, axis, -(*w as f64) * period);
                }
                *w = 0;
            }
        }
        // the last point may now repeat the first
        close(&mut uv, &mut p3);
        if uv.len() < 3 {
            return None;
        }
    }
    // from pole to pole and back the nearest turn is no better a guess: the face lies on the
    // left of its loop, or it is the rest of the turn between the two
    if let (&[a, b], Some(period), false) = (&crossings[..], surface.period_u(), seam) {
        let n = uv.len();
        let area: f64 = (0..n)
            .map(|i| {
                let (p, q) = (uv[i], uv[(i + 1) % n]);
                p.0 * q.1 - q.0 * p.1
            })
            .sum();
        if area * sense < 0.0 && a < b && b < n {
            let mean = |r: &[Uv]| r.iter().map(|q| q.0).sum::<f64>() / r.len() as f64;
            let rest = mean(&[&uv[..a], &uv[b..]].concat());
            let way = if mean(&uv[a..b]) > rest { -1.0 } else { 1.0 };
            for q in &mut uv[a..b] {
                q.0 += way * period;
            }
        }
    }
    Some(LoopUv {
        poly: Poly { uv, p3 },
        wu,
        wv,
    })
}

/// A sphere turned so that its poles, where the parameters mean nothing, lie well away from
/// the points `keep` and (`off`) from another surface, if they do not already. A ball looks the
/// same whichever way its poles lie: a boundary or a curve that runs through one, or close by,
/// is followed in the turned one's parameters instead.
pub(crate) fn turned_sphere(
    surface: &Surface,
    keep: &[Vec3],
    off: Option<&Surface>,
) -> Option<Surface> {
    let Surface::Sphere { frame, radius } = surface else {
        return None;
    };
    let clear = |dir: Vec3| -> f64 {
        [1.0, -1.0]
            .into_iter()
            .map(|s| {
                let q = frame.o + dir * (s * radius);
                let far = keep
                    .iter()
                    .map(|p| (*p - q).length())
                    .fold(f64::MAX, f64::min);
                far.min(off.map_or(f64::MAX, |o| {
                    let (u, v) = o.inverse(q, None);
                    (o.point(u, v) - q).length()
                }))
            })
            .fold(f64::MAX, f64::min)
    };
    if clear(frame.z) > 0.05 * radius {
        return None;
    }
    // directions spread evenly over a half ball (a golden spiral)
    const N: usize = 64;
    let mut best = (0.0, frame.z);
    for i in 0..N {
        let z = (i as f64 + 0.5) / N as f64;
        let a = i as f64 * 2.399_963_229_728_653;
        let r = (1.0 - z * z).sqrt();
        let dir = frame.x * (r * a.cos()) + frame.y * (r * a.sin()) + frame.z * z;
        let c = clear(dir);
        if c > best.0 {
            best = (c, dir);
        }
    }
    let z = best.1;
    let x = if z.dot(frame.x).abs() < 0.8 {
        frame.x
    } else {
        frame.y
    };
    (best.0 > 0.01 * radius).then(|| Surface::Sphere {
        frame: crate::geom::Frame::new(frame.o, z, x),
        radius: *radius,
    })
}

/// A face on a sphere whose boundary runs through a pole, or close by one, on the same sphere
/// turned ([`turned_sphere`]). `None` where the face does well as it is, or has a seam (an edge
/// it runs along both ways: a line of the parameters, which the turned sphere has elsewhere)
/// or a border of long chords, which stray from the parameters' straight lines.
pub(crate) fn well_placed(face: &Face) -> Option<Face> {
    let Surface::Sphere { radius, .. } = face.surface else {
        return None;
    };
    let mut seen = std::collections::HashSet::new();
    let mut keep = Vec::new();
    // (where the points of each ring start among them)
    let mut starts = Vec::new();
    for (k, ce) in (face.loops.iter()).flat_map(|l| l.coedges.iter().enumerate()) {
        if k == 0 {
            starts.push(keep.len());
        }
        if !seen.insert(Arc::as_ptr(&ce.edge)) {
            return None;
        }
        if let crate::geom::Curve::Polyline(pts) = &ce.edge.curve {
            if pts
                .windows(2)
                .any(|w| (w[1] - w[0]).length() > 0.25 * radius)
            {
                return None;
            }
        }
        let (ta, tb) = ce.edge.range();
        keep.extend((0..=64).map(|k| ce.edge.curve.point(ta + (tb - ta) * k as f64 / 64.0)));
    }
    let border = keep.clone();
    // (nor in the middle of the face, where it is a small one)
    if let Surface::Sphere { frame, .. } = &face.surface {
        let mean = keep.iter().fold(Vec3::ZERO, |m, p| m + (*p - frame.o)) / keep.len() as f64;
        if mean.length() > 0.2 * radius {
            keep.push(frame.o + mean * (radius / mean.length()));
        }
    }
    let on = |surface: Surface| Face {
        surface,
        same_sense: face.same_sense,
        loops: face.loops.clone(),
    };
    let placed = turned_sphere(&face.surface, &keep, None).map(on);
    if starts.len() < 2 {
        return placed;
    }
    // several rings that leave no meridian free between them: a pole in the middle of one of
    // them, round which it then runs
    let coarse = TessParams {
        deflection: 0.01 * radius,
        max_angle: 0.3,
        refine: false,
    };
    let lies = |f: &Face| boundary_polygons(f, &coarse).is_some();
    if lies(placed.as_ref().unwrap_or(face)) {
        return placed;
    }
    let Surface::Sphere { frame, .. } = &face.surface else {
        return placed;
    };
    let ends = starts.iter().skip(1).copied().chain([border.len()]);
    let turned = starts.iter().zip(ends).find_map(|(&a, b)| {
        let ring = &border[a..b];
        let mean = ring.iter().fold(Vec3::ZERO, |m, p| m + (*p - frame.o));
        if mean.length() < 1e-3 * radius * ring.len() as f64 {
            return None;
        }
        let z = mean / mean.length();
        let near = |s: f64| {
            let pole = frame.o + z * (s * radius);
            let far = border.iter().map(|p| (*p - pole).length());
            far.fold(f64::MAX, f64::min) < 0.02 * radius
        };
        if near(1.0) || near(-1.0) {
            return None;
        }
        let x = if z.dot(frame.x).abs() < 0.8 {
            frame.x
        } else {
            frame.y
        };
        let turned = on(Surface::Sphere {
            frame: crate::geom::Frame::new(frame.o, z, x),
            radius,
        });
        lies(&turned).then_some(turned)
    });
    turned.or(placed)
}

/// Points where one parameter of the surface loses its meaning, with that parameter (0: `u`,
/// 1: `v`): the poles of a sphere, the apex of a cone, the axis points of a spindle torus, the
/// ends on the axis of a curve revolved, the sides of a B-spline patch (or of one moved)
/// collapsed to a point.
pub(crate) fn poles(surface: &Surface) -> Vec<(Vec3, usize)> {
    match surface {
        Surface::Sphere { frame, radius } => {
            vec![
                (frame.at(0.0, 0.0, *radius), 0),
                (frame.at(0.0, 0.0, -radius), 0),
            ]
        }
        Surface::Cone {
            frame,
            radius,
            semi_angle,
        } if semi_angle.tan().abs() > 1e-12 => {
            vec![(frame.at(0.0, 0.0, -radius / semi_angle.tan()), 0)]
        }
        Surface::Torus {
            frame,
            major,
            minor,
        } if minor > major => {
            let h = (minor * minor - major * major).sqrt();
            vec![(frame.at(0.0, 0.0, h), 0), (frame.at(0.0, 0.0, -h), 0)]
        }
        Surface::Revolution {
            curve,
            origin,
            axis,
        } => {
            let crate::geom::Curve::Nurbs(c) = curve.as_ref() else {
                return Vec::new();
            };
            let (t0, t1) = c.domain();
            [curve.point(t0), curve.point(t1)]
                .into_iter()
                .filter(|&q| {
                    let r = (q - *origin) - *axis * (q - *origin).dot(*axis);
                    r.length() <= 1e-9 * (1.0 + (q - *origin).length())
                })
                .map(|q| (q, 0))
                .collect()
        }
        Surface::Nurbs(n) => {
            let s = n.inner();
            let (nu, nv) = s.net_size();
            let c = s.control_points();
            let at = |i: usize, j: usize| c[i * nv + j].project();
            let corners = [at(0, 0), at(nu - 1, 0), at(0, nv - 1), at(nu - 1, nv - 1)];
            let size = corners
                .iter()
                .flat_map(|a| corners.iter().map(move |b| (*a - *b).length()))
                .fold(0.0, f64::max);
            let tol = 1e-9 * size;
            let mut out = Vec::new();
            // a side of constant u collapsed: `v` means nothing there, and the other way round
            for i in [0, nu - 1] {
                if (1..nv).all(|j| (at(i, j) - at(i, 0)).length() <= tol) {
                    out.push((at(i, 0), 1));
                }
            }
            for j in [0, nv - 1] {
                if (1..nu).all(|i| (at(i, j) - at(0, j)).length() <= tol) {
                    out.push((at(0, j), 0));
                }
            }
            out
        }
        // (a patch's side that is a point stays one where the patch is smooth there)
        Surface::Offset { base, .. } => {
            let Surface::Nurbs(n) = base.as_ref() else {
                return Vec::new();
            };
            let (us, vs) = (n.domain_u(), n.domain_v());
            let [a, b] = [(us.0, vs.0), (us.1, vs.1)].map(|(u, v)| base.point(u, v));
            let tol = 1e-7 * (a - b).length();
            let mut out = Vec::new();
            for (q, axis) in poles(base) {
                let (ends, (lo, hi)) = if axis == 1 { (us, vs) } else { (vs, us) };
                for end in [ends.0, ends.1] {
                    let side = |of: &Surface, x: f64| match (axis, lo + (hi - lo) * x) {
                        (1, v) => of.point(end, v),
                        (_, u) => of.point(u, end),
                    };
                    let one = side(surface, 0.5);
                    let point = |x: &f64| {
                        (side(base, *x) - q).length() <= tol
                            && (side(surface, *x) - one).length() <= tol
                    };
                    if [0.0, 0.25, 0.75, 1.0].iter().all(point) {
                        out.push((one, axis));
                    }
                }
            }
            out
        }
        _ => Vec::new(),
    }
}

/// Close a loop that winds once around the period along `axis` into a sequence
/// running from its start to `start + period` (reversed if it wound the other way).
fn winding_sequence(l: &LoopUv, axis: usize, period: f64) -> Poly {
    let w = if axis == 0 { l.wu } else { l.wv };
    let mut uv = l.poly.uv.clone();
    let mut p3 = l.poly.p3.clone();
    let mut closing = uv[0];
    shift(&mut closing, axis, w as f64 * period);
    uv.push(closing);
    p3.push(p3[0]);
    if w < 0 {
        uv.reverse();
        p3.reverse();
    }
    Poly { uv, p3 }
}

/// Restart a winding loop at vertex `i` (the part before it moves to the end, one winding on).
fn rotate_loop(l: &mut LoopUv, i: usize, axis: usize, period: f64) {
    let w = if axis == 0 { l.wu } else { l.wv };
    l.poly.uv.rotate_left(i);
    l.poly.p3.rotate_left(i);
    let n = l.poly.uv.len();
    for q in &mut l.poly.uv[n - i..] {
        shift(q, axis, w as f64 * period);
    }
}

/// Rotate a winding sequence (as returned by [`winding_sequence`], ascending along `axis`) so
/// that it starts at the vertex closest to `target` (modulo the period). Two circles joined by
/// vertical rather than sheared seams triangulate without long diagonal triangles.
/// Of vertices as close along `axis`, the one nearest `near` across it is taken (a rim
/// stepping at the seam has two there).
fn align_start(seq: Poly, axis: usize, period: f64, target: f64, near: f64) -> Poly {
    let (mut uv, mut p3) = (seq.uv, seq.p3);
    // the closing point (the first, a period on) goes, but not a vertex a period on at another
    // height: a loop whose edge runs straight across the seam has both its ends there
    let other = 1 - axis;
    let same_height =
        |a: Uv, b: Uv| (at(a, other) - at(b, other)).abs() < 1e-12 * (1.0 + at(b, other).abs());
    while uv.len() > 2
        && (at(uv[uv.len() - 1], axis) - at(uv[0], axis) - period).abs() < 1e-9 * period.max(1.0)
        && same_height(uv[uv.len() - 1], uv[0])
    {
        uv.pop();
        p3.pop();
    }
    while uv.len() > 2
        && (at(uv[uv.len() - 1], axis) - at(uv[0], axis)).abs() < 1e-12
        && same_height(uv[uv.len() - 1], uv[0])
    {
        uv.pop();
        p3.pop();
    }
    let n = uv.len();
    let dist = |q: &Uv| {
        let d = (at(*q, axis) - target) / period;
        (d - d.round()).abs()
    };
    let across = |q: &Uv| (at(*q, other) - near).abs();
    let mut order: Vec<usize> = (0..n).collect();
    order.sort_by(|&i, &j| dist(&uv[i]).total_cmp(&dist(&uv[j])));
    // (those as near as makes no difference, a run at a time: "about equal" is no order to sort by)
    let mut from = 0;
    while from < n {
        let d = dist(&uv[order[from]]);
        let run = order[from..]
            .iter()
            .take_while(|&&i| dist(&uv[i]) - d < 1e-9);
        let to = from + run.count().max(1);
        order[from..to].sort_by(|&i, &j| across(&uv[i]).total_cmp(&across(&uv[j])));
        from = to;
    }
    // the seam to the vertex taken runs straight from (target, near): of the nearest, the
    // first whose seam keeps clear of the loop itself (a loop that comes back over the same
    // stretch of the period, as a rim notched there, has two vertices across from the
    // target; the seam to the further one would cut through the notch)
    let flat = |q: Uv| [q.0, q.1];
    let from = if axis == 0 {
        [target, near]
    } else {
        [near, target]
    };
    let turns = turns_over(&uv, axis, period);
    let clear = |i: usize| {
        let mut to = uv[i];
        let k = ((target - at(to, axis)) / period).round();
        shift(&mut to, axis, k * period);
        let to = flat(to);
        (0..n).all(|j| {
            let j1 = (j + 1) % n;
            if j == i || j1 == i {
                return true;
            }
            turns.iter().all(|d| {
                let (mut q0, mut q1) = (uv[j], uv[j1]);
                shift(&mut q0, axis, k * period + d);
                // (the side closing the loop runs on into the next period)
                let wrap = if j1 == 0 { period } else { 0.0 };
                shift(&mut q1, axis, k * period + d + wrap);
                !segments_cross(from, to, flat(q0), flat(q1))
            })
        })
    };
    let r = order
        .iter()
        .take(64)
        .copied()
        .find(|&i| clear(i))
        .unwrap_or_else(|| order.first().copied().unwrap_or(0));
    let (mut nuv, mut np3) = (Vec::with_capacity(n + 1), Vec::with_capacity(n + 1));
    for i in 0..n {
        let idx = (r + i) % n;
        let mut q = uv[idx];
        if r + i >= n {
            shift(&mut q, axis, period);
        }
        nuv.push(q);
        np3.push(p3[idx]);
    }
    let mut closing = nuv[0];
    shift(&mut closing, axis, period);
    nuv.push(closing);
    np3.push(np3[0]);
    Poly { uv: nuv, p3: np3 }
}

/// The `v` of the two poles of a surface that closes in a point at both ends of `v`: a sphere, a
/// curve turned from axis to axis, a B-spline patch closed in `u` with both rows collapsed.
fn pole_span(surface: &Surface) -> Option<(f64, f64)> {
    let ends = match surface {
        Surface::Sphere { .. } => {
            return Some((-std::f64::consts::FRAC_PI_2, std::f64::consts::FRAC_PI_2))
        }
        Surface::Revolution { curve, .. } => match curve.as_ref() {
            crate::geom::Curve::Nurbs(c) => c.domain(),
            _ => return None,
        },
        Surface::Nurbs(n) if surface.period_u().is_some() => n.domain_v(),
        _ => return None,
    };
    let found = poles(surface).iter().filter(|p| p.1 == 0).count();
    (found == 2).then_some(ends)
}

/// The `v` of the pole, apex or point on the axis that a loop once round it (`loop_v`, the way
/// `w_positive`) closes the face `face` towards.
fn pole_v(surface: &Surface, face: &Face, w_positive: bool, loop_v: &[Uv]) -> Option<f64> {
    match surface {
        // a spindle torus (tube wider than its spine) closes on its axis where the tube's
        // circle crosses it, above and below: the next of these, on the inner part of it as on
        // the outer
        Surface::Torus { major, minor, .. } if major.abs() < *minor => {
            let v = (-major / minor).acos();
            let (lo, hi) = loop_v.iter().fold((f64::MAX, f64::MIN), |(lo, hi), q| {
                (lo.min(q.1), hi.max(q.1))
            });
            let turn = std::f64::consts::TAU;
            // (one the loop itself runs to is met to rounding)
            let slack = 1e-6;
            Some(if w_positive == face.same_sense {
                let next = |v: f64| v + ((hi - slack - v) / turn).ceil() * turn;
                next(v).min(next(-v))
            } else {
                let last = |v: f64| v + ((lo + slack - v) / turn).floor() * turn;
                last(v).max(last(-v))
            })
        }
        Surface::Sphere { .. } => {
            let up = w_positive == face.same_sense;
            Some(if up {
                std::f64::consts::FRAC_PI_2
            } else {
                -std::f64::consts::FRAC_PI_2
            })
        }
        Surface::Cone {
            radius, semi_angle, ..
        } => {
            let t = semi_angle.tan();
            (t.abs() > 1e-12).then(|| -radius / t)
        }
        // a curve turned whose end lies on the axis
        Surface::Revolution { curve, .. } => {
            let ends = match curve.as_ref() {
                crate::geom::Curve::Nurbs(c) => c.domain(),
                _ => return None,
            };
            let on_axis = |v: f64| {
                let p = curve.point(v);
                poles(surface)
                    .iter()
                    .any(|(q, _)| (*q - p).length() < 1e-12 * (1.0 + p.length()))
            };
            match (on_axis(ends.0), on_axis(ends.1)) {
                (true, true) if w_positive == face.same_sense => Some(ends.1),
                (true, _) => Some(ends.0),
                (false, true) => Some(ends.1),
                _ => None,
            }
        }
        // a B-spline patch closed in u whose v boundary collapses to a point
        Surface::Nurbs(n) => {
            let ((u0, u1), (v0, v1)) = (n.domain_u(), n.domain_v());
            let size = n
                .control_points()
                .iter()
                .map(|c| c.project().length())
                .fold(0.0, f64::max)
                .max(1e-9);
            let pole = |v: f64| {
                let a = n.point_at(u0, v);
                (1..=8).all(|i| {
                    n.point_at(u0 + (u1 - u0) * i as f64 / 8.0, v).distance(a) < 1e-9 * size
                })
            };
            match (pole(v0), pole(v1)) {
                // the face lies on the left of its loop: towards rising v when the loop runs
                // along rising u on the face's own side
                (true, true) => Some(if w_positive == face.same_sense {
                    v1
                } else {
                    v0
                }),
                (true, false) => Some(v0),
                (false, true) => Some(v1),
                _ => None,
            }
        }
        _ => None,
    }
}

/// For a direction `dir` along which a B-spline surface is piecewise linear (degree 1, as the
/// side faces of a sweep along a polyline), the knots inside `(lo, hi)` that rows of vertices
/// belong on: it creases there and runs straight in between, so rows go on those creases where
/// it has turned enough since the last row (by `p`'s angle and sag, sampled across `across`)
/// and nowhere else. `None` for other surfaces and directions. (At most 249 rows.)
fn crease_rows(
    surface: &Surface,
    dir: usize,
    (lo, hi): (f64, f64),
    across: (f64, f64),
    p: &TessParams,
) -> Option<Vec<f64>> {
    let Surface::Nurbs(n) = surface else {
        return None;
    };
    let s: &nurbix_nurbs::NurbsSurface = n;
    let (deg, knots, (d0, d1), closed) = if dir == 0 {
        (s.degrees().0, s.knots_u(), s.domain_u(), n.closed().0)
    } else {
        (s.degrees().1, s.knots_v(), s.domain_v(), n.closed().1)
    };
    if deg != 1 {
        return None;
    }
    if hi <= lo {
        return Some(Vec::new());
    }
    let eps = 1e-9 * (d1 - d0).max(hi - lo);
    // a closed direction repeats its knots every period
    let period = d1 - d0;
    let shifts: Vec<f64> = if closed {
        let k0 = ((lo - d1) / period).floor() as i64;
        let k1 = ((hi - d0) / period).ceil() as i64;
        (k0..=k1).map(|k| k as f64 * period).collect()
    } else {
        vec![0.0]
    };
    let mut creases: Vec<f64> = shifts
        .iter()
        .flat_map(|sh| knots.iter().map(move |k| k + sh))
        .filter(|k| *k > lo + eps && *k < hi - eps)
        .collect();
    creases.sort_by(f64::total_cmp);
    creases.dedup_by(|a, b| (*a - *b).abs() < eps);
    // a row where the surface has turned more than a step allows since the last one: the
    // normal's turn, sampled at a few places across, against the angle and the sag over the
    // stretch
    let at = |t: f64, w: f64| if dir == 0 { (t, w) } else { (w, t) };
    let ws: Vec<f64> = (0..5)
        .map(|k| across.0 + (across.1 - across.0) * (k as f64 + 0.5) / 5.0)
        .collect();
    let mut rows = Vec::new();
    let mut last = lo;
    for (i, &k) in creases.iter().enumerate() {
        let next = creases.get(i + 1).copied().unwrap_or(hi);
        // from just past the last row to just past this crease
        let (from, to) = (last + 0.01 * (k - last), k + 0.01 * (next - k));
        let (mut turn, mut len) = (0.0f64, 0.0f64);
        for &w in &ws {
            let (a, b) = (at(from, w), at(to, w));
            let ang = surface
                .normal(a.0, a.1)
                .dot(surface.normal(b.0, b.1))
                .clamp(-1.0, 1.0)
                .acos();
            turn = turn.max(ang);
            len = len.max((surface.point(b.0, b.1) - surface.point(a.0, a.1)).length());
        }
        if turn > p.max_angle.min(8.0 * p.deflection / len.max(1e-300)) {
            rows.push(k);
            last = k;
        }
    }
    // Between two rows the lines along `dir` are straight, but the surface may still twist
    // about them (a ruled face between two skew lines, a twisted loft's side: a hyperbolic
    // paraboloid): its normal turns along the line. Two triangles over a twisted cell a × b
    // miss its middle by k·a·b/4 (z = k·x·y), and the normal turns by θ = k·a along a side; so
    // a span whose lines turn by θ, with the face b wide across, needs m rows each way with
    // θ·b / (4·m²) within the deflection, and no row turning more than the angle allows.
    let mut ends = Vec::with_capacity(rows.len() + 2);
    ends.push(lo);
    ends.extend(rows.iter().copied());
    ends.push(hi);
    let mut twisted = Vec::new();
    for w in ends.windows(2) {
        let (a, b) = (w[0], w[1]);
        let (from, to) = (a + 0.01 * (b - a), b - 0.01 * (b - a));
        let (mut turn, mut wide) = (0.0f64, 0.0f64);
        for &w in &ws {
            let (x, y) = (at(from, w), at(to, w));
            turn = turn.max(
                surface
                    .normal(x.0, x.1)
                    .dot(surface.normal(y.0, y.1))
                    .clamp(-1.0, 1.0)
                    .acos(),
            );
        }
        if turn < 1e-9 {
            continue;
        }
        // how wide the face is across, in the middle of the span
        let mid = 0.5 * (a + b);
        for k in 0..ws.len() - 1 {
            let (x, y) = (at(mid, ws[k]), at(mid, ws[k + 1]));
            wide += (surface.point(y.0, y.1) - surface.point(x.0, x.1)).length();
        }
        // the samples across start and end half a step in
        wide *= ws.len() as f64 / (ws.len() - 1) as f64;
        let turn = turn / 0.98;
        let m = (turn / p.max_angle)
            .ceil()
            .max((turn * wide / (4.0 * p.deflection)).sqrt().ceil()) as usize;
        twisted.extend((1..m.min(250)).map(|i| a + (b - a) * i as f64 / m as f64));
    }
    if !twisted.is_empty() {
        rows.extend(twisted);
        rows.sort_by(f64::total_cmp);
    }
    if rows.len() > 249 {
        let n = rows.len();
        rows = (1..250).map(|i| rows[i * n / 250]).collect();
    }
    Some(rows)
}

/// Points strictly between `a` and `b`: where `creases` (coordinates along `dir`) lie between
/// them, else spaced so that a UV step of `step` is not exceeded.
fn between_creases(a: Uv, b: Uv, step: f64, creases: Option<&[f64]>, dir: usize) -> Vec<Uv> {
    let Some(creases) = creases else {
        return between(a, b, step);
    };
    let (ta, tb) = (at(a, dir), at(b, dir));
    if (tb - ta).abs() < 1e-300 {
        return between(a, b, step);
    }
    let mut ts: Vec<f64> = creases
        .iter()
        .map(|c| (c - ta) / (tb - ta))
        .filter(|t| *t > 1e-9 && *t < 1.0 - 1e-9)
        .collect();
    ts.sort_by(f64::total_cmp);
    ts.iter()
        .map(|t| (a.0 + (b.0 - a.0) * t, a.1 + (b.1 - a.1) * t))
        .collect()
}

/// Collect the closed UV polygons that bound the face region.
/// Points strictly between `a` and `b`, spaced so that a UV step of `step` is not exceeded.
fn between(a: Uv, b: Uv, step: f64) -> Vec<Uv> {
    let len = (b.0 - a.0).hypot(b.1 - a.1);
    let n = if step.is_finite() && step > 0.0 {
        ((len / step).ceil() as usize).clamp(1, 400)
    } else {
        1
    };
    (1..n)
        .map(|i| {
            let t = i as f64 / n as f64;
            (a.0 + (b.0 - a.0) * t, a.1 + (b.1 - a.1) * t)
        })
        .collect()
}

fn boundary_polygons(face: &Face, p: &TessParams) -> Option<Vec<Poly>> {
    let defl = p.deflection;
    let surface = &face.surface;
    let mut flat = Vec::new();
    let mut winding = Vec::new();
    for l in &face.loops {
        let Some(lu) = loop_to_uv(face, l, defl) else {
            continue;
        };
        if lu.wu == 0 && lu.wv == 0 {
            flat.push(lu.poly);
        } else if lu.wv == 0 && surface.period_u().is_some() && lu.wu.abs() == 1 {
            winding.push((lu, 0usize));
        } else if lu.wu == 0 && surface.period_v().is_some() && lu.wv.abs() == 1 {
            winding.push((lu, 1usize));
        } else {
            return None;
        }
    }
    let axis = winding.first().map_or(0, |w| w.1);
    if winding.iter().any(|w| w.1 != axis) {
        return None;
    }
    let period = if axis == 0 {
        surface.period_u()
    } else {
        surface.period_v()
    }
    .unwrap_or(0.0);
    match winding.len() {
        0 => {
            if let Some(whole) = whole_surface(face, p, &flat)? {
                flat.push(whole);
            }
        }
        1 if axis == 0 => {
            // the seams to the pole never run across a hole: the loop is cut where it is
            // furthest along the axis from any hole's span (a hole straddling the start of the
            // parameters would be cut through, its sides crossing the seams)
            let spans: Vec<(f64, f64)> = flat
                .iter()
                .map(|h| {
                    let (lo, hi) = h.uv.iter().fold((f64::MAX, f64::MIN), |acc, q| {
                        (acc.0.min(q.0), acc.1.max(q.0))
                    });
                    (0.5 * (lo + hi), 0.5 * (hi - lo))
                })
                .collect();
            let (first, _) = &winding[0];
            let pv = pole_v(surface, face, first.wu > 0, &first.poly.uv)?;
            // (a loop that runs through that pole itself: it closes along the pole line)
            let there = |q: &Uv| (q.1 - pv).abs() < 1e-6 && period > 0.0;
            if let Some(start) = first.poly.uv.iter().position(there) {
                if start > 0 {
                    rotate_loop(&mut winding[0].0, start, 0, period);
                }
                let (l, _) = &winding[0];
                flat.push(winding_sequence(l, 0, period));
                nest_loops(&mut flat, surface);
                return Some(flat);
            }
            if period > 0.0 {
                let clear = |u: f64| {
                    spans
                        .iter()
                        .map(|&(c, half)| {
                            let d = (u - c).rem_euclid(period);
                            d.min(period - d) - half
                        })
                        .fold(f64::MAX, f64::min)
                };
                let uv = winding[0].0.poly.uv.clone();
                let n = uv.len();
                let w = winding[0].0.wu as f64 * period;
                // the seam from the loop's vertex `i` straight to the pole must not cross the
                // loop itself (a loop round the pole that turns back on itself, as a cut can
                // leave it) nor a hole: such a crossing is cut at a vertex the neighbouring face
                // does not have, and the part opens there
                let seam_clear = |i: usize| -> bool {
                    let (a0, a1) = ([uv[i].0, uv[i].1], [uv[i].0, pv]);
                    let shifts = turns_over(&uv, 0, period);
                    // nor run along a side of the loop that points at the pole itself (another
                    // vertex on its way)
                    let on_way = (0..n).any(|k| {
                        let d = (uv[k].0 - a0[0]) / period;
                        k != i
                            && (d - d.round()).abs() < 1e-9
                            && (uv[k].1 - a0[1]) * (a1[1] - a0[1]) > 0.0
                            && (uv[k].1 - a0[1]).abs() < (a1[1] - a0[1]).abs()
                    });
                    if on_way {
                        return false;
                    }
                    let loop_ok = (0..n).all(|k| {
                        let k1 = (k + 1) % n;
                        if k == i || k1 == i {
                            return true;
                        }
                        let (mut b0, mut b1) = ([uv[k].0, uv[k].1], [uv[k1].0, uv[k1].1]);
                        if k1 == 0 {
                            b1[0] += w;
                        }
                        shifts.iter().all(|s| {
                            b0[0] += s;
                            b1[0] += s;
                            let ok = !segments_cross(a0, a1, b0, b1);
                            b0[0] -= s;
                            b1[0] -= s;
                            ok
                        })
                    });
                    let holes_ok = flat.iter().all(|h| {
                        let m = h.uv.len();
                        (0..m).all(|k| {
                            let (q0, q1) = (h.uv[k], h.uv[(k + 1) % m]);
                            shifts.iter().all(|s| {
                                !segments_cross(a0, a1, [q0.0 + s, q0.1], [q1.0 + s, q1.1])
                            })
                        })
                    });
                    loop_ok && holes_ok
                };
                // the furthest from any hole's span first (a hole straddling the start of the
                // parameters would be cut through), the loop's own start when there are none
                let mut order: Vec<usize> = (0..n).collect();
                if !spans.is_empty() {
                    order.sort_by(|&i, &j| clear(uv[j].0).total_cmp(&clear(uv[i].0)));
                }
                let chosen = if spans.is_empty() && seam_clear(0) {
                    Some(0)
                } else {
                    order.iter().copied().find(|&i| seam_clear(i))
                };
                let best = chosen.unwrap_or_else(|| order.first().copied().unwrap_or(0));
                let keep_start = chosen.is_none() && (spans.is_empty() || clear(uv[0].0) > 0.0);
                if best > 0 && !keep_start {
                    rotate_loop(&mut winding[0].0, best, 0, period);
                }
            }
            let (l, _) = &winding[0];
            let mut seq = winding_sequence(l, 0, period);
            let (first, last) = (seq.uv[0], seq.uv[seq.uv.len() - 1]);
            let (lo, hi) = bbox_of(&seq.uv, pv);
            let (_, dv) = grid_steps(surface, lo, hi, p);
            // the closing seams run along the surface; keep them as dense as the interior
            for q in between(last, (last.0, pv), dv) {
                seq.uv.push(q);
                seq.p3.push(None);
            }
            seq.uv.push((last.0, pv));
            seq.p3.push(None);
            seq.uv.push((first.0, pv));
            seq.p3.push(None);
            for q in between((first.0, pv), first, dv) {
                seq.uv.push(q);
                seq.p3.push(None);
            }
            // `seq` closes implicitly from its last point back to its first
            flat.push(seq);
        }
        2 => {
            let band = band_poly(face, p, &mut winding, &flat, axis, period);
            flat.push(band);
        }
        // more rings round the period (a tube cut across in several places): bands between
        // rings next to each other along the other direction, each run against its partner
        // (the face lies left of its loops, so a sound face has them in such pairs)
        n if n % 2 == 0 && n >= 4 => {
            let other = 1 - axis;
            let other_periodic = if other == 0 {
                surface.period_u()
            } else {
                surface.period_v()
            };
            if other_periodic.is_some() {
                return None;
            }
            let mean = |l: &LoopUv| {
                l.poly.uv.iter().map(|q| at(*q, other)).sum::<f64>() / l.poly.uv.len().max(1) as f64
            };
            winding.sort_by(|x, y| mean(&x.0).total_cmp(&mean(&y.0)));
            let turns = |l: &LoopUv| if axis == 0 { l.wu } else { l.wv };
            // the face lies left of the lowest ring: rising u has rising v on its left,
            // rising v falling u
            let sense = if face.same_sense { 1 } else { -1 };
            let left = turns(&winding[0].0) * if axis == 0 { 1 } else { -1 } * sense;
            if left <= 0 {
                return None;
            }
            let mut bands = Vec::new();
            for pair in winding.chunks_mut(2) {
                if turns(&pair[0].0) != -turns(&pair[1].0) {
                    return None;
                }
                bands.push(band_poly(face, p, pair, &flat, axis, period));
            }
            flat.extend(bands);
        }
        _ => return None,
    }
    nest_loops(&mut flat, surface);
    (!flat.is_empty()).then_some(flat)
}

/// A surface that closes on itself (a torus, a sphere) with every ring of the face running
/// round what is *not* the face: the face is all the rest of the surface. The outline of the
/// whole surface then, cut open where no ring lies; `Some(None)` where the rings bound the
/// face themselves, `None` where they leave no place for the cut.
fn whole_surface(face: &Face, p: &TessParams, rings: &[Poly]) -> Option<Option<Poly>> {
    let surface = &face.surface;
    let (pu, pv) = match (surface, surface.period_u(), surface.period_v()) {
        (Surface::Torus { major, minor, .. }, Some(pu), _) if minor >= major => (pu, None),
        (_, Some(pu), _) if pole_span(surface).is_some() => (pu, None),
        (_, Some(pu), Some(pv)) => (pu, Some(pv)),
        _ => return Some(None),
    };
    let sense = if face.same_sense { 1.0 } else { -1.0 };
    let area = |uv: &[Uv]| -> f64 {
        let n = uv.len();
        (0..n)
            .map(|i| {
                let (a, b) = (uv[i], uv[(i + 1) % n]);
                0.5 * (a.0 * b.1 - b.0 * a.1)
            })
            .sum()
    };
    if rings.is_empty() || rings.iter().any(|r| area(&r.uv) * sense >= 0.0) {
        return Some(None);
    }
    // (an outline of the whole surface already, whichever way it runs: files do not all keep
    // to the rule)
    let spans_all = |r: &Poly| {
        [Some(pu), pv].into_iter().enumerate().all(|(axis, per)| {
            let of = r.uv.iter().map(|q| at(*q, axis));
            let (lo, hi) = of.fold((f64::MAX, f64::MIN), |(l, h), x| (l.min(x), h.max(x)));
            per.is_none_or(|t| hi - lo > (1.0 - 1e-6) * t)
        })
    };
    if pv.is_some() && rings.iter().any(spans_all) {
        return Some(None);
    }
    // the middle of the widest stretch of the period no ring covers
    let gap = |axis: usize, period: f64| -> Option<f64> {
        let spans: Vec<(f64, f64)> = (rings.iter())
            .map(|r| {
                let (lo, hi) = r.uv.iter().fold((f64::MAX, f64::MIN), |acc, q| {
                    (acc.0.min(at(*q, axis)), acc.1.max(at(*q, axis)))
                });
                (0.5 * (lo + hi), 0.5 * (hi - lo))
            })
            .collect();
        widest_gap(&spans, period)
    };
    let u0 = gap(0, pu)?;
    let (v0, v1) = match pv {
        Some(pv) => {
            let v0 = gap(1, pv)?;
            (v0, v0 + pv)
        }
        None => match surface {
            // the inner or the outer part of one that runs through its axis, as the rings lie
            Surface::Torus { major, minor, .. } => {
                let tip = (-major / minor).max(-1.0).acos();
                // (one ring tells: another may be counted a turn on)
                let of = rings[0].uv.iter();
                let (sum, n) = of.fold((0.0, 0.0), |(s, n), q| (s + q.1, n + 1.0));
                let turn = std::f64::consts::TAU;
                let half = std::f64::consts::PI;
                let v = sum / n;
                let to = |middle: f64| middle + ((v - middle) / turn).round() * turn;
                let (outer, inner) = (to(0.0), to(half));
                match (v - outer).abs() <= tip {
                    true => (outer - tip, outer + tip),
                    false => (inner - half + tip, inner + half - tip),
                }
            }
            _ => pole_span(surface)?,
        },
    };
    let u1 = u0 + pu;
    let (du, dv) = grid_steps(surface, (u0, v0), (u1, v1), p);
    let corners = [(u0, v0), (u1, v0), (u1, v1), (u0, v1)];
    let mut uv = Vec::new();
    for k in 0..4 {
        let (a, b) = (corners[k], corners[(k + 1) % 4]);
        uv.push(a);
        // (a sphere's top and bottom are its poles, a point each, a spindle's its tips)
        if k % 2 == 1 {
            uv.extend(between(a, b, dv));
        } else if pv.is_some() {
            uv.extend(between(a, b, du));
        }
    }
    if !face.same_sense {
        uv.reverse();
    }
    let p3 = vec![None; uv.len()];
    Some(Some(Poly { uv, p3 }))
}

/// The whole periods that can bring one side of a loop over another: one either way, and as many
/// as the loop is long (a groove wound round the face takes its outline that far).
fn turns_over(uv: &[Uv], axis: usize, period: f64) -> Vec<f64> {
    let (lo, hi) = uv.iter().fold((f64::MAX, f64::MIN), |acc, q| {
        (acc.0.min(at(*q, axis)), acc.1.max(at(*q, axis)))
    });
    let n = ((hi - lo) / period).ceil().clamp(1.0, 1e4) as i64;
    (-n..=n).map(|k| k as f64 * period).collect()
}

/// The polygon of a band of `face` between two rings round its period (`winding`: the two,
/// run against each other), joined by two seams across; `holes_in` are the face's rings that
/// do not go round (the seams keep clear of them).
fn band_poly(
    face: &Face,
    p: &TessParams,
    winding: &mut [(LoopUv, usize)],
    holes_in: &[Poly],
    axis: usize,
    period: f64,
) -> Poly {
    let surface = &face.surface;
    // the seams joining the two loops never run inside the span of a hole: they would
    // cut it in two
    let holes: Vec<(f64, f64)> = holes_in
        .iter()
        .map(|h| {
            let (lo, hi) = h.uv.iter().fold((f64::MAX, f64::MIN), |acc, q| {
                (acc.0.min(at(*q, axis)), acc.1.max(at(*q, axis)))
            });
            (0.5 * (lo + hi), 0.5 * (hi - lo))
        })
        .collect();
    let in_hole = |u: f64| {
        holes.iter().any(|&(c, half)| {
            let d = (u - c).rem_euclid(period);
            let d = d.min(period - d);
            d < half * 1.05 + 1e-9
        })
    };
    // the two loops are joined where they come nearest each other in space (off the span
    // of a hole): there the joining seams are short and clear of both loops (a seam
    // joined at the loops' extremes along the axis can run along an edge of a rim
    // stepping there)
    let point = |l: &LoopUv, i: usize| {
        l.poly.p3[i].unwrap_or_else(|| surface.point(l.poly.uv[i].0, l.poly.uv[i].1))
    };
    let free = |l: &LoopUv| -> Vec<usize> {
        let n = l.poly.uv.len();
        (0..n)
            .filter(|&i| !in_hole(at(l.poly.uv[i], axis)))
            .collect()
    };
    let (mut fa, mut fb) = (free(&winding[0].0), free(&winding[1].0));
    let other = 1 - axis;
    let other_period = if other == 0 {
        surface.period_u()
    } else {
        surface.period_v()
    };
    // a hole that reaches almost all the way round (two bores of nearly one size crossing)
    // leaves a neck too narrow for a point of either ring: the seams set out from the points
    // nearest it then, and bend to go through its middle
    let mut neck = None;
    if fa.is_empty() || fb.is_empty() {
        neck = widest_gap(&holes, period).filter(|_| other_period.is_none());
        let start = |l: &LoopUv, free: Vec<usize>| -> Vec<usize> {
            let all = 0..l.poly.uv.len();
            let Some(mid) = neck else {
                return if free.is_empty() { all.collect() } else { free };
            };
            let off = |i: usize| {
                let d = (at(l.poly.uv[i], axis) - mid).rem_euclid(period);
                d.min(period - d)
            };
            (all.min_by(|&i, &j| off(i).total_cmp(&off(j))))
                .into_iter()
                .collect()
        };
        (fa, fb) = (start(&winding[0].0, fa), start(&winding[1].0, fb));
    }
    // long loops are searched on a stride, then about the best pair found
    let stride = ((fa.len() * fb.len()) as f64 / 4e6).sqrt().ceil().max(1.0) as usize;
    let pa: Vec<Vec3> = fa.iter().map(|&i| point(&winding[0].0, i)).collect();
    let pb: Vec<Vec3> = fb.iter().map(|&j| point(&winding[1].0, j)).collect();
    let nearest = |ia: &mut dyn Iterator<Item = usize>, jb: &dyn Fn() -> Vec<usize>| {
        let mut best = (f64::MAX, 0, 0);
        for x in ia {
            for y in jb() {
                let d = (pa[x] - pb[y]).length();
                if d < best.0 * (1.0 - 1e-9) {
                    best = (d, x, y);
                }
            }
        }
        best
    };
    let mut best = nearest(&mut (0..pa.len()).step_by(stride), &|| {
        (0..pb.len()).step_by(stride).collect()
    });
    if stride > 1 {
        let (x0, y0) = (best.1, best.2);
        let near = |c: usize, n: usize| -> Vec<usize> {
            (c.saturating_sub(stride)..(c + stride + 1).min(n)).collect()
        };
        let ys = near(y0, pb.len());
        best = nearest(&mut near(x0, pa.len()).into_iter(), &|| ys.clone());
    }
    let (ia, ib) = (fa[best.1], fb[best.2]);
    let b_near = winding[1].0.poly.uv[ib];
    let gap = best.0;
    if ia > 0 {
        rotate_loop(&mut winding[0].0, ia, axis, period);
    }
    let a = winding_sequence(&winding[0].0, axis, period);
    let b = winding_sequence(&winding[1].0, axis, period);
    // `b` starts across from `a` (seams square to the loops triangulate without long
    // diagonal triangles), at its vertex there nearest `a`, unless that is much further
    // than its vertex nearest `a` in space (the seam would run along a step of a rim)
    let square = align_start(
        b.clone(),
        axis,
        period,
        at(a.uv[0], axis),
        at(a.uv[0], 1 - axis),
    );
    let start = |q: &Poly| q.p3[0].unwrap_or_else(|| surface.point(q.uv[0].0, q.uv[0].1));
    let a0 = a.p3[0].unwrap_or_else(|| surface.point(a.uv[0].0, a.uv[0].1));
    let mut b = if (start(&square) - a0).length() <= 1.5 * gap + 1e-9 {
        square
    } else {
        align_start(b, axis, period, at(b_near, axis), at(b_near, 1 - axis))
    };
    let k = ((at(a.uv[0], axis) - at(b.uv[0], axis)) / period).round();
    for q in &mut b.uv {
        shift(q, axis, k * period);
    }
    // across the strip the other coordinate may be periodic too (a toroidal fillet
    // between two rings). The face lies left of its loops seen from outside, so with
    // the two run against each other, as on a sound face, `b` lies on that side of `a`
    // (a band more than half way round, too); otherwise take the short way round
    if let Some(op) = other_period {
        let d = at(b.uv[0], other) - at(a.uv[0], other);
        let (wa, wb) = if axis == 0 {
            (winding[0].0.wu, winding[1].0.wu)
        } else {
            (winding[0].0.wv, winding[1].0.wv)
        };
        // rising u has rising v on its left, rising v falling u
        let left = if axis == 0 { wa } else { -wa } * if face.same_sense { 1 } else { -1 };
        let k2 = if wa != -wb {
            (d / op).round()
        } else if left > 0 {
            (d / op).floor()
        } else {
            (d / op).ceil()
        };
        if k2 != 0.0 {
            for q in &mut b.uv {
                shift(q, other, -k2 * op);
            }
        }
    }
    let mut uv = a.uv;
    let mut p3 = a.p3;
    let b_rev: Vec<Uv> = b.uv.iter().rev().copied().collect();
    let (lo, hi) = bbox_of(
        &uv.iter().chain(&b_rev).copied().collect::<Vec<_>>(),
        uv[0].1,
    );
    let (du, dv) = grid_steps(surface, lo, hi, p);
    let step = if axis == 0 { dv } else { du };
    // seams joining the two circles (on the creases where they cross a piecewise-linear
    // direction: the probes of the steps miss those)
    let creases = crease_rows(
        surface,
        other,
        (at(lo, other), at(hi, other)),
        (at(lo, axis), at(hi, axis)),
        p,
    );
    let (a_end, b_first) = (uv[uv.len() - 1], b_rev[0]);
    let (b_last, a_first) = (b_rev[b_rev.len() - 1], uv[0]);
    // (where the seam that sets out at `from` on the first ring bends)
    let bends = |from: Uv| -> Vec<Uv> {
        let Some(mid) = neck else {
            return Vec::new();
        };
        let mid = mid + ((at(from, axis) - mid) / period).round() * period;
        let across = (holes_in.iter()).flat_map(|h| h.uv.iter().map(|q| at(*q, other)));
        let (lo, hi) = across.fold((f64::MAX, f64::MIN), |r, x| (r.0.min(x), r.1.max(x)));
        let (start, end) = (at(a_first, other), at(b_last, other));
        let (near, far) = if start < end { (lo, hi) } else { (hi, lo) };
        // (room between the rings and the holes for the bends)
        if (near - start) * (end - start) <= 0.0 || (end - far) * (end - start) <= 0.0 {
            return Vec::new();
        }
        let put = |x: f64| if axis == 0 { (mid, x) } else { (x, mid) };
        vec![put(0.5 * (start + near)), put(0.5 * (far + end))]
    };
    let seam = |from: Uv, bends: Vec<Uv>, to: Uv| -> Vec<Uv> {
        let mut out = Vec::new();
        let mut at = from;
        for bend in bends {
            out.extend(between_creases(at, bend, step, creases.as_deref(), other));
            out.push(bend);
            at = bend;
        }
        out.extend(between_creases(at, to, step, creases.as_deref(), other));
        out
    };
    let there = seam(a_end, bends(a_end), b_first);
    let mut back = bends(a_first);
    back.reverse();
    let back = seam(b_last, back, a_first);
    p3.extend(there.iter().map(|_| None));
    uv.extend(there);
    uv.extend(b_rev.iter().copied());
    p3.extend(b.p3.into_iter().rev());
    p3.extend(back.iter().map(|_| None));
    uv.extend(back);
    Poly { uv, p3 }
}

/// The middle of the widest stretch of a period that none of the spans (middle, half width)
/// covers.
fn widest_gap(spans: &[(f64, f64)], period: f64) -> Option<f64> {
    let mut ends: Vec<(f64, f64)> = spans
        .iter()
        .map(|&(c, half)| {
            let start = (c - half).rem_euclid(period);
            (start, start + 2.0 * half)
        })
        .collect();
    ends.sort_by(|a, b| a.0.total_cmp(&b.0));
    // (spans running over the period's end cover its beginning)
    let mut reach = ends.iter().map(|s| s.1 - period).fold(f64::MIN, f64::max);
    let mut best = (0.0, 0.0);
    for (lo, hi) in ends {
        if lo - reach > best.0 {
            best = (lo - reach, 0.5 * (lo + reach));
        }
        reach = reach.max(hi);
    }
    (best.0 > 1e-6 * period).then_some(best.1)
}

/// Whether the segments a0-a1 and b0-b1 of the plane cross each other inside both.
pub(crate) fn segments_cross(a0: [f64; 2], a1: [f64; 2], b0: [f64; 2], b1: [f64; 2]) -> bool {
    let cross = |o: [f64; 2], p: [f64; 2], q: [f64; 2]| {
        (p[0] - o[0]) * (q[1] - o[1]) - (p[1] - o[1]) * (q[0] - o[0])
    };
    let (d1, d2) = (cross(b0, b1, a0), cross(b0, b1, a1));
    let (d3, d4) = (cross(a0, a1, b0), cross(a0, a1, b1));
    d1 * d2 < 0.0 && d3 * d4 < 0.0
}

/// Loops that do not wind around a period are unwrapped independently, so a hole may land one
/// period away from the loop that contains it: move each loop by whole periods until it lies
/// inside a larger one, the larger ones first (an island in a hole lies round the hole's middle
/// as well as the hole does round its own: each found in the other, both would stay where they
/// are, a period beside the band they lie in).
fn nest_loops(flat: &mut [Poly], surface: &Surface) {
    if flat.len() < 2 || (surface.period_u().is_none() && surface.period_v().is_none()) {
        return;
    }
    let inside = |poly: &Poly, x: f64, y: f64| {
        let n = poly.uv.len();
        let mut inside = false;
        let mut j = n - 1;
        for i in 0..n {
            let (a, b) = (poly.uv[i], poly.uv[j]);
            if (a.1 > y) != (b.1 > y) && x < (b.0 - a.0) * (y - a.1) / (b.1 - a.1) + a.0 {
                inside = !inside;
            }
            j = i;
        }
        inside
    };
    let area = |poly: &Poly| -> f64 {
        let n = poly.uv.len();
        let part = |i: usize| {
            let (a, b) = (poly.uv[i], poly.uv[(i + 1) % n]);
            a.0 * b.1 - b.0 * a.1
        };
        (0..n).map(part).sum::<f64>().abs()
    };
    let areas: Vec<f64> = flat.iter().map(area).collect();
    let mut order: Vec<usize> = (0..flat.len()).collect();
    order.sort_by(|a, b| areas[*b].total_cmp(&areas[*a]));
    for (placed, &i) in order.iter().enumerate().skip(1) {
        let larger = &order[..placed];
        let n = flat[i].uv.len() as f64;
        let probe = flat[i]
            .uv
            .iter()
            .fold((0.0, 0.0), |acc, q| (acc.0 + q.0 / n, acc.1 + q.1 / n));
        let ks_u: Vec<i32> = if surface.period_u().is_some() {
            vec![0, -1, 1]
        } else {
            vec![0]
        };
        let ks_v: Vec<i32> = if surface.period_v().is_some() {
            vec![0, -1, 1]
        } else {
            vec![0]
        };
        let mut shifts: Vec<(i32, i32)> = ks_u
            .iter()
            .flat_map(|&ku| ks_v.iter().map(move |&kv| (ku, kv)))
            .collect();
        // a loop winding the wrong way round is unwrapped a period further on each restart, so
        // the loop holding this one may lie several periods away: its box says how many
        for other in larger.iter().map(|j| &flat[*j]) {
            let (lo, hi) = bbox_of(&other.uv, other.uv[0].1);
            let reach = |x: f64, lo: f64, hi: f64, period: Option<f64>| match period {
                Some(per) if per > 0.0 => {
                    (((lo - x) / per).ceil() as i32)..=(((hi - x) / per).floor() as i32)
                }
                _ => 0..=0,
            };
            for ku in reach(probe.0, lo.0, hi.0, surface.period_u()).take(4) {
                for kv in reach(probe.1, lo.1, hi.1, surface.period_v()).take(4) {
                    if !shifts.contains(&(ku, kv)) {
                        shifts.push((ku, kv));
                    }
                }
            }
        }
        let found = shifts.into_iter().find(|&(ku, kv)| {
            let x = probe.0 + ku as f64 * surface.period_u().unwrap_or(0.0);
            let y = probe.1 + kv as f64 * surface.period_v().unwrap_or(0.0);
            larger.iter().any(|j| inside(&flat[*j], x, y))
        });
        if let Some((ku, kv)) = found {
            let (du, dv) = (
                ku as f64 * surface.period_u().unwrap_or(0.0),
                kv as f64 * surface.period_v().unwrap_or(0.0),
            );
            for q in &mut flat[i].uv {
                q.0 += du;
                q.1 += dv;
            }
        }
    }
}

/// The signed area a loop of a face bounds in its surface's parameters (laid out with
/// `deflection`, the sign by the way it runs); `None` where it goes round the surface or cannot
/// be laid out.
pub(crate) fn loop_uv_area(face: &Face, l: &crate::topo::Loop, deflection: f64) -> Option<f64> {
    let lu = loop_to_uv(face, l, deflection)?;
    if lu.wu != 0 || lu.wv != 0 {
        return None;
    }
    let uv = &lu.poly.uv;
    let n = uv.len();
    Some(
        0.5 * (0..n)
            .map(|i| {
                let (a, b) = (uv[i], uv[(i + 1) % n]);
                a.0 * b.1 - b.0 * a.1
            })
            .sum::<f64>(),
    )
}

/// A face's boundary laid out in its surface's parameters as for tessellation (with
/// `deflection`), for [`outline_contains`]; `None` where it cannot be laid out.
pub(crate) fn face_outline(face: &Face, deflection: f64) -> Option<Outline> {
    let p = TessParams {
        deflection,
        max_angle: 0.2,
        refine: false,
    };
    let loops: Vec<Vec<[f64; 2]>> = boundary_polygons(face, &p)?
        .into_iter()
        .map(|poly| poly.uv.iter().map(|&(u, v)| [u, v]).collect())
        .collect();
    Some(loops.into())
}

/// Whether the point `q` of a face's surface lies within its [`face_outline`] (whole
/// periods on).
pub(crate) fn outline_contains(face: &Face, outline: &Outline, q: Vec3) -> bool {
    outline.contains(face, q)
}

/// Whether the parameters `u`, `v`, laid out as a face's [`face_outline`] is, lie within that.
pub(crate) fn outline_holds(outline: &Outline, u: f64, v: f64) -> bool {
    outline.holds(u, v)
}

fn point_in_polys(polys: &[Vec<[f64; 2]>], x: f64, y: f64) -> bool {
    let mut inside = false;
    for poly in polys {
        let n = poly.len();
        let mut j = n - 1;
        for i in 0..n {
            let (a, b) = (poly[i], poly[j]);
            if (a[1] > y) != (b[1] > y) && x < (b[0] - a[0]) * (y - a[1]) / (b[1] - a[1]) + a[0] {
                inside = !inside;
            }
            j = i;
        }
    }
    inside
}

fn dist_to_polys(polys: &[Vec<[f64; 2]>], x: f64, y: f64) -> f64 {
    let mut best = f64::MAX;
    for poly in polys {
        let n = poly.len();
        for i in 0..n {
            let (a, b) = (poly[i], poly[(i + 1) % n]);
            let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
            let l2 = dx * dx + dy * dy;
            let t = if l2 > 0.0 {
                (((x - a[0]) * dx + (y - a[1]) * dy) / l2).clamp(0.0, 1.0)
            } else {
                0.0
            };
            best = best.min((x - a[0] - t * dx).hypot(y - a[1] - t * dy));
        }
    }
    best
}

/// Which points of the lattice of `xs` and `ys` (row by row of an `x`) lie inside the polygons
/// and further than `keep` from them: what [`point_in_polys`] and [`dist_to_polys`] say of each,
/// told by looking at a side only where it matters.
fn lattice_inside(polys: &[Vec<[f64; 2]>], xs: &[f64], ys: &[f64], keep: f64) -> Vec<bool> {
    let rises = |v: &[f64]| v.windows(2).all(|w| w[0] <= w[1]);
    if !rises(xs) || !rises(ys) {
        let all = xs.iter().flat_map(|&x| ys.iter().map(move |&y| (x, y)));
        return all
            .map(|(x, y)| point_in_polys(polys, x, y) && dist_to_polys(polys, x, y) > keep)
            .collect();
    }
    let n = ys.len();
    let mut near = vec![false; xs.len() * n];
    // where each row of a `y` crosses the sides
    let mut rows: Vec<Vec<f64>> = vec![Vec::new(); n];
    let spare = keep * (1.0 + 1e-9);
    let within = |v: &[f64], lo: f64, hi: f64| {
        let from = v.partition_point(|x| *x < lo);
        from..from + v[from..].partition_point(|x| *x <= hi)
    };
    for poly in polys {
        for (k, &a) in poly.iter().enumerate() {
            let b = poly[(k + 1) % poly.len()];
            let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
            let l2 = dx * dx + dy * dy;
            let tall = within(ys, a[1].min(b[1]) - spare, a[1].max(b[1]) + spare);
            for i in within(xs, a[0].min(b[0]) - spare, a[0].max(b[0]) + spare) {
                for j in tall.clone() {
                    if near[i * n + j] {
                        continue;
                    }
                    let (x, y) = (xs[i], ys[j]);
                    let t = if l2 > 0.0 {
                        (((x - a[0]) * dx + (y - a[1]) * dy) / l2).clamp(0.0, 1.0)
                    } else {
                        0.0
                    };
                    near[i * n + j] = (x - a[0] - t * dx).hypot(y - a[1] - t * dy) <= keep;
                }
            }
            // (from the side's end, as `point_in_polys` has it)
            let (a, b) = (b, a);
            let from = ys.partition_point(|y| *y < a[1].min(b[1]));
            let to = ys.partition_point(|y| *y < a[1].max(b[1]));
            for j in from..to {
                rows[j].push((b[0] - a[0]) * (ys[j] - a[1]) / (b[1] - a[1]) + a[0]);
            }
        }
    }
    for row in &mut rows {
        row.sort_unstable_by(f64::total_cmp);
    }
    for (i, x) in xs.iter().enumerate() {
        for (j, row) in rows.iter().enumerate() {
            let past = row.len() - row.partition_point(|c| c <= x);
            near[i * n + j] = !near[i * n + j] && past % 2 == 1;
        }
    }
    near
}

fn bbox_of(pts: &[Uv], extra_v: f64) -> (Uv, Uv) {
    let mut lo = (f64::MAX, f64::MAX.min(extra_v));
    let mut hi = (f64::MIN, f64::MIN.max(extra_v));
    for &(u, v) in pts {
        lo = (lo.0.min(u), lo.1.min(v));
        hi = (hi.0.max(u), hi.1.max(v));
    }
    (lo, hi)
}

/// Inside/outside flag per triangulation face (indexed by `FixedFaceHandle::index`): starting
/// outside the hull, every boundary segment crossed an odd number of times toggles the state.
fn classify_faces(
    cdt: &ConstrainedDelaunayTriangulation<Point2<f64>>,
    uses: &std::collections::HashMap<(usize, usize), u32>,
) -> Vec<bool> {
    let mut state: Vec<Option<bool>> = vec![None; cdt.num_all_faces()];
    let mut queue = std::collections::VecDeque::new();
    let flips =
        |e: spade::handles::DirectedEdgeHandle<'_, Point2<f64>, (), spade::CdtEdge<()>, ()>| {
            let (ia, ib) = (e.from().fix().index(), e.to().fix().index());
            e.is_constraint_edge()
                && uses.get(&(ia.min(ib), ia.max(ib))).copied().unwrap_or(1) % 2 == 1
        };
    // seed with the faces touching the hull from outside
    for e in cdt.convex_hull() {
        let inner = e.face().as_inner().or_else(|| e.rev().face().as_inner());
        if let Some(f) = inner {
            let idx = f.fix().index();
            if state[idx].is_none() {
                state[idx] = Some(flips(e));
                queue.push_back(f.fix());
            }
        }
    }
    while let Some(fix) = queue.pop_front() {
        let cur = state[fix.index()].unwrap_or(false);
        let f = cdt.face(fix);
        for e in f.adjacent_edges() {
            let Some(g) = e.rev().face().as_inner() else {
                continue;
            };
            let gi = g.fix().index();
            if state[gi].is_some() {
                continue;
            }
            state[gi] = Some(if flips(e) { !cur } else { cur });
            queue.push_back(g.fix());
        }
    }
    state.into_iter().map(|s| s.unwrap_or(false)).collect()
}

/// Whether the surface is a spline, or lies beside one.
fn is_spline(s: &Surface) -> bool {
    match s {
        Surface::Nurbs(_) => true,
        Surface::Offset { base, .. } => matches!(**base, Surface::Nurbs(_)),
        _ => false,
    }
}

/// Parameter steps (du, dv) so that normal turning ≤ `max_angle` and sag ≤ `defl`.
fn grid_steps(s: &Surface, lo: Uv, hi: Uv, p: &TessParams) -> (f64, f64) {
    let (mut du, mut dv) = (f64::INFINITY, f64::INFINITY);
    // (what a spline does within half of what can be seen is no reason to make it all so fine)
    let least = if is_spline(s) { 0.4 } else { 0.05 };
    steps_at(s, lo, hi, p, 6, least, |_, by| {
        du = du.min(by[0]);
        dv = dv.min(by[1]);
    });
    (du, dv)
}

/// The rows of a face's inner grid, close together only where the surface turns sharply there:
/// for one with a tight spot on it, all of which would else be meshed as fine as that.
fn local_rows(s: &Surface, lo: Uv, hi: Uv, p: &TessParams) -> [Vec<f64>; 2] {
    const N: usize = 16;
    let mut steps = [[f64::INFINITY; N + 1]; 2];
    steps_at(s, lo, hi, p, N, 0.4, |at, by| {
        for k in 0..2 {
            steps[k][at[k]] = steps[k][at[k]].min(by[k]);
        }
    });
    [0, 1].map(|k| {
        let (lo, hi) = [(lo.0, hi.0), (lo.1, hi.1)][k];
        let wide = (hi - lo) / N as f64;
        let mut out = Vec::new();
        for i in 0..N {
            let step = steps[k][i].min(steps[k][i + 1]);
            let many = (wide / step).ceil().clamp(1.0, 64.0) as usize;
            let from = lo + wide * i as f64;
            out.extend((0..many).map(|j| from + wide * j as f64 / many as f64));
        }
        // (the sides themselves are the boundary's)
        out.remove(0);
        out
    })
}

/// How far a step may go along u and along v at `n + 1` by `n + 1` points of a face; `least`
/// is the part of the deflection below which turning counts for nothing.
fn steps_at(
    s: &Surface,
    lo: Uv,
    hi: Uv,
    p: &TessParams,
    n: usize,
    least: f64,
    mut found: impl FnMut([usize; 2], [f64; 2]),
) {
    let (eu, ev) = ((hi.0 - lo.0) / 64.0, (hi.1 - lo.1) / 64.0);
    for i in 0..=n {
        for j in 0..=n {
            let u = lo.0 + (hi.0 - lo.0) * i as f64 / n as f64;
            let v = lo.1 + (hi.1 - lo.1) * j as f64 / n as f64;
            let (p0, n0) = (s.point(u, v), s.normal(u, v));
            let (mut du, mut dv) = (f64::INFINITY, f64::INFINITY);
            let step = |q: Vec3, nq: Vec3, e: f64, out: &mut f64| {
                let ang = n0.dot(nq).clamp(-1.0, 1.0).acos();
                if ang > 1e-9 && e > 0.0 {
                    let rate = ang / e;
                    let speed = (q - p0).length() / e;
                    let by_sag = (8.0 * p.deflection / (rate * speed.max(1e-12))).sqrt();
                    // (a surface pinched at a point turns there within less than can be seen:
                    // no reason to make all of it that fine)
                    let least = least * p.deflection / speed.max(1e-12);
                    *out = out.min((p.max_angle / rate).min(by_sag).max(least));
                }
            };
            // probe inwards on the last row and column: past a B-spline's domain end the surface
            // is not defined
            let pu = if i == n { u - eu } else { u + eu };
            let pv = if j == n { v - ev } else { v + ev };
            let (qu, qv) = (s.point(pu, v), s.point(u, pv));
            // at a pole (a step that does not move) the normal means nothing
            let still = p.deflection * 1e-3;
            if (qu - p0).length() < still || (qv - p0).length() < still {
                continue;
            }
            step(qu, s.normal(pu, v), eu, &mut du);
            step(qv, s.normal(u, pv), ev, &mut dv);
            found([i, j], [du, dv]);
        }
    }
}

pub fn tessellate_face(face: &Face, p: &TessParams) -> Option<TriMesh> {
    try_tessellate_face(face, p).ok()
}

pub fn try_tessellate_face(face: &Face, p: &TessParams) -> Result<TriMesh, &'static str> {
    nurbix_nurbs::work::checkpoint();
    tessellate_face_uv(face, p).map(|(m, _)| m)
}

/// [`try_tessellate_face`] that also gives the surface parameters of every vertex.
pub(crate) fn tessellate_face_uv(
    face: &Face,
    p: &TessParams,
) -> Result<(TriMesh, Vec<Uv>), &'static str> {
    if let Some(turned) = well_placed(face) {
        let (mesh, _) = tessellate_face_metric(&turned, p, true, true)?;
        let uvs = mesh
            .vertices
            .iter()
            .map(|q| face.surface.inverse(*q, None))
            .collect();
        return Ok((mesh, uvs));
    }
    tessellate_face_metric(face, p, true, true)
}

/// A closed boundary without what of it runs back over itself (a border that goes to and fro
/// along a line, as far as the numbers tell): points where it turns straight back go. A slit
/// walked there and back, through the same points, stays.
fn run_on(poly: &mut Poly, scale: &dyn Fn(Uv) -> [f64; 2]) {
    let mut at: Vec<[f64; 2]> = poly.uv.iter().map(|q| scale(*q)).collect();
    let wide = |k: usize| {
        let all = at.iter().map(|q| q[k]);
        all.clone().fold(f64::MIN, f64::max) - all.fold(f64::MAX, f64::min)
    };
    let little = 1e-9 * wide(0).hypot(wide(1));
    let mut k = 0;
    // (how many in a row are known to stay)
    let mut stay = 0;
    while at.len() > 3 && stay < at.len() {
        let n = at.len();
        let (p, q, r) = (at[(k + n - 1) % n], at[k], at[(k + 1) % n]);
        let (a, b) = ([q[0] - p[0], q[1] - p[1]], [r[0] - q[0], r[1] - q[1]]);
        let (la, lb) = (a[0].hypot(a[1]), b[0].hypot(b[1]));
        let flat = (1e-7 * la * lb).max(little * la.max(lb));
        let back = a[0] * b[0] + a[1] * b[1] < 0.0 && (a[0] * b[1] - a[1] * b[0]).abs() <= flat;
        if back && p != r {
            at.remove(k);
            poly.uv.remove(k);
            poly.p3.remove(k);
            // (the one before may turn back now)
            k = (k + n - 2) % (n - 1);
            stay = 0;
        } else {
            k = (k + 1) % n;
            stay += 1;
        }
    }
}

/// A corner of a boundary that two edges come to a little off the surface was placed on it from
/// either: where the edges cross before they get to the two places it is taken as one.
fn corners_once(poly: &mut Poly, scale: &dyn Fn(Uv) -> [f64; 2]) {
    let mut k = 0;
    while k < poly.uv.len() && poly.uv.len() > 4 {
        let n = poly.uv.len();
        let [p, a, b, q] = [n - 1, 0, 1, 2].map(|i| (k + i) % n);
        k += 1;
        if poly.p3[a].is_none() || poly.p3[a] != poly.p3[b] || poly.uv[a] == poly.uv[b] {
            continue;
        }
        let [p, sa, sb, q] = [p, a, b, q].map(|i| scale(poly.uv[i]));
        if cross([p, sa], [sb, q]) {
            let ((ua, va), (ub, vb)) = (poly.uv[a], poly.uv[b]);
            poly.uv[a] = (0.5 * (ua + ub), 0.5 * (va + vb));
            poly.uv.remove(b);
            poly.p3.remove(b);
        }
    }
}

/// A face so slight that its chords all lie in line in the parameters, if it is one: they need not
/// in space (a sliver of a cylinder on an arc of its circle), and the faces across have them, so
/// it is laid as a fan of triangles over them.
fn lined_up(face: &Face, poly: &Poly, by: (f64, f64)) -> Option<(TriMesh, Vec<Uv>)> {
    let n = poly.uv.len();
    let at = |i: usize| {
        let (q, o) = (poly.uv[i % n], poly.uv[0]);
        [(q.0 - o.0) * by.0, (q.1 - o.1) * by.1]
    };
    let part = |i: usize| at(i)[0] * at(i + 1)[1] - at(i)[1] * at(i + 1)[0];
    let long = (0..n).map(|i| at(i)[0].hypot(at(i)[1]));
    let long = long.fold(0.0, f64::max);
    if n < 3 || (0..n).map(part).sum::<f64>().abs() > 1e-9 * long * long {
        return None;
    }
    let sign = if face.same_sense { 1.0 } else { -1.0 };
    let mut mesh = TriMesh::default();
    for (&(u, v), p) in poly.uv.iter().zip(&poly.p3) {
        mesh.vertices
            .push(p.unwrap_or_else(|| face.surface.point(u, v)));
        mesh.normals.push(face.surface.normal(u, v) * sign);
    }
    mesh.triangles = (1..n as u32 - 1).map(|i| [0, i, i + 1]).collect();
    Some((mesh, poly.uv.clone()))
}

/// Whether two segments of the plane cross.
fn cross(a: [[f64; 2]; 2], b: [[f64; 2]; 2]) -> bool {
    let side = |[o, p]: [[f64; 2]; 2], q: [f64; 2]| {
        (p[0] - o[0]) * (q[1] - o[1]) - (p[1] - o[1]) * (q[0] - o[0])
    };
    side(a, b[0]) * side(a, b[1]) < 0.0 && side(b, a[0]) * side(b, a[1]) < 0.0
}

/// Where a boundary crosses itself beside a corner (an edge that ends a hair to the wrong side
/// of the next one), the triangle turned over there, cut off: the faces across have all of its
/// sides, so it is laid as it is. No deeper than `little`.
fn turned_over(
    poly: &mut Poly,
    scale: &dyn Fn(Uv) -> [f64; 2],
    point: &dyn Fn(Uv) -> Vec3,
    little: f64,
) -> Vec<[(Uv, Vec3); 3]> {
    let mut out = Vec::new();
    let mut k = 0;
    while k < poly.uv.len() && poly.uv.len() > 4 {
        let n = poly.uv.len();
        let four = [0, 1, 2, 3].map(|i| (k + i) % n);
        k += 1;
        let [a, b, c, d] = four.map(|i| scale(poly.uv[i]));
        if !cross([a, b], [c, d]) {
            continue;
        }
        let at = four.map(|i| (poly.uv[i], poly.p3[i].unwrap_or_else(|| point(poly.uv[i]))));
        let deep = |[p, q, r]: [usize; 3]| {
            let [p, q, r] = [p, q, r].map(|i| at[i].1);
            let long = (q - p).length().max((r - q).length()).max((p - r).length());
            (q - p).cross(r - p).length() / long.max(1e-300)
        };
        let (first, last) = ([0, 1, 2], [1, 2, 3]);
        let ear = if deep(first) < deep(last) {
            first
        } else {
            last
        };
        if deep(ear) < little {
            out.push(ear.map(|i| at[i]));
            poly.uv.remove(four[ear[1]]);
            poly.p3.remove(four[ear[1]]);
            k = 0;
        }
    }
    out
}

/// [`tessellate_face_uv`]; `square` lets the CDT see stretched lattice cells as squares, `whole`
/// takes the boundary as it is, also where it runs back over itself (see `run_on`).
fn tessellate_face_metric(
    face: &Face,
    p: &TessParams,
    square: bool,
    whole: bool,
) -> Result<(TriMesh, Vec<Uv>), &'static str> {
    let surface = &face.surface;
    if let Surface::Mesh(m) = surface {
        // a face given by triangles is its own tessellation
        let mut mesh = TriMesh {
            vertices: m.points.clone(),
            normals: Vec::new(),
            triangles: m
                .tris
                .iter()
                .map(|&[a, b, c]| {
                    if face.same_sense {
                        [a, b, c]
                    } else {
                        [a, c, b]
                    }
                })
                .collect(),
        };
        mesh.compute_normals();
        let mut uvs = vec![(0.0, 0.0); m.points.len()];
        for (k, t) in m.tris.iter().enumerate() {
            for (corner, &i) in t.iter().enumerate() {
                let w = [(0.0, 0.0), (1.0, 0.0), (0.0, 1.0)][corner];
                uvs[i as usize] = (2.0 * k as f64 + w.0, w.1);
            }
        }
        return Ok((mesh, uvs));
    }
    // (between two edges so short that one chord does for either there is nothing: the faces
    // across share that chord)
    let as_is = AS_IS.with(|c| c.get());
    if let [l] = face.loops.as_slice() {
        let chord = |c: &crate::topo::CoEdge| c.edge.polyline(p.deflection).len() == 2;
        if as_is && l.coedges.len() == 2 && l.coedges.iter().all(chord) {
            return Ok((TriMesh::default(), Vec::new()));
        }
    }
    let mut polys = boundary_polygons(face, p).ok_or("unsupported boundary topology")?;

    // UV bounding box and metric scale (so the CDT sees roughly isometric coordinates).
    let (mut lo, mut hi) = ((f64::MAX, f64::MAX), (f64::MIN, f64::MIN));
    for poly in &polys {
        for &(u, v) in &poly.uv {
            lo = (lo.0.min(u), lo.1.min(v));
            hi = (hi.0.max(u), hi.1.max(v));
        }
    }
    let mid = (0.5 * (lo.0 + hi.0), 0.5 * (lo.1 + hi.1));
    let h = 1e-4;
    let m0 = surface.point(mid.0, mid.1);
    let su = ((surface.point(mid.0 + h, mid.1) - m0).length() / h).max(1e-9);
    let sv = ((surface.point(mid.0, mid.1 + h) - m0).length() / h).max(1e-9);
    if let ([poly], true) = (polys.as_slice(), as_is) {
        if let Some(fan) = lined_up(face, poly, (su, sv)) {
            return Ok(fan);
        }
    }

    // The interior lattice (curved faces): `(nu, nv)` cells of `(cu, cv)`.
    let mut lattice = None;
    // whether the metric squares stretched cells of a face curved both ways
    let mut squared = false;
    // a B-spline surface straight along a direction (degree 1): a ruled strip, maybe creased
    let ruled = matches!(surface, Surface::Nurbs(n) if {
        let s: &nurbix_nurbs::NurbsSurface = n;
        s.degrees().0 == 1 || s.degrees().1 == 1
    });
    // The CDT's metric: isometric, except along the straight direction of a ruled strip
    // (cylinders, extrusions), whose rows lie farther apart than its columns: there it is
    // compressed until the cells look square, so that Delaunay joins neighbouring rows rather
    // than far-apart points of one row around a hole (wide chords across the curved direction).
    let (mut ku, mut kv) = (su, sv);
    if !matches!(surface, Surface::Plane(_)) {
        let (mut du, mut dv) = grid_steps(surface, lo, hi, p);
        // a piecewise-linear direction runs straight between its creases, which its probes may
        // straddle (a huge rate) or miss (none): its rows go on the creases instead
        let creases = [
            crease_rows(surface, 0, (lo.0, hi.0), (lo.1, hi.1), p),
            crease_rows(surface, 1, (lo.1, hi.1), (lo.0, hi.0), p),
        ];
        if creases[0].is_some() {
            du = f64::INFINITY;
        }
        if creases[1].is_some() {
            dv = f64::INFINITY;
        }
        // a direction one step spans while the other needs several is straight as far as the
        // deflection goes (a strip fitted along a line turns its normal by the fit's noise
        // only): a single cell there would leave no lattice at all, not even across
        if p.refine {
            let (wide_u, wide_v) = (du >= hi.0 - lo.0, dv >= hi.1 - lo.1);
            if wide_u && !wide_v {
                du = f64::INFINITY;
            } else if wide_v && !wide_u {
                dv = f64::INFINITY;
            }
        }
        let curved = square && p.refine && du.is_finite() && dv.is_finite();
        // the normal does not change in one direction: keep the rows within a bounded aspect
        // ratio of the columns (and at most 24 of them)
        let mut straight = None;
        if !p.refine {
            // boolean operands stay as coarse as possible
        } else if du.is_finite() && sv > 0.0 {
            let cap = ((du * su / sv) * 8.0).max((hi.1 - lo.1) / 24.0);
            if dv > cap {
                (dv, straight) = (cap, Some(1));
            }
        } else if dv.is_finite() && su > 0.0 {
            let cap = ((dv * sv / su) * 8.0).max((hi.0 - lo.0) / 24.0);
            if du > cap {
                (du, straight) = (cap, Some(0));
            }
        }
        let cells = |c: &Option<Vec<f64>>, n: f64| c.as_ref().map_or(n, |r| r.len() as f64 + 1.0);
        // at most 2000 cells a direction and 250 000 in all: past that both directions are
        // thinned alike (crease rows stay where they are). A face of up to 250 a direction
        // is never thinned.
        let (mut fu, mut fv) = (
            cells(&creases[0], ((hi.0 - lo.0) / du).ceil()).clamp(1.0, 2000.0),
            cells(&creases[1], ((hi.1 - lo.1) / dv).ceil()).clamp(1.0, 2000.0),
        );
        const CELLS: f64 = 250_000.0;
        // (a spline face, or one beside it, with a tight spot: fine there only)
        let free = is_spline(surface);
        let mut own: Option<[Vec<f64>; 2]> = None;
        if free && fu * fv > 2_000.0 && straight.is_none() && creases.iter().all(Option::is_none) {
            let rows = local_rows(surface, lo, hi, p);
            let many = [0, 1].map(|k| rows[k].len() as f64 + 1.0);
            if many[0] * many[1] < 0.7 * fu * fv {
                ([fu, fv], own) = (many, Some(rows));
            }
        }
        if own.is_none() && fu * fv > CELLS {
            let k = (CELLS / (fu * fv)).sqrt();
            if creases[0].is_none() {
                fu = (fu * k).ceil().max(1.0);
            }
            if creases[1].is_none() {
                fv = (fv * k).ceil().max(1.0);
            }
        }
        let (nu, nv) = (fu as usize, fv as usize);
        let (cu, cv) = ((hi.0 - lo.0) / nu as f64, (hi.1 - lo.1) / nv as f64);
        let (wu, wv) = (cu * su, cv * sv);
        match straight {
            Some(1) if wv > wu && wu > 0.0 => kv = sv * wu / wv,
            Some(0) if wu > wv && wv > 0.0 => ku = su * wv / wu,
            // cells far longer one way than the other on a face curved both ways (a torus' tube,
            // a fillet strip: rows close together round the tight curvature): in true
            // proportions Delaunay joins points far apart across the rows (chords cutting
            // through the tube) rather than neighbours, so the cells are made to look square
            // too. Not for boolean operands (unrefined): where a cut meets other faces,
            // triangles that long make it fragile
            _ if curved && wv > 2.0 * wu && wu > 0.0 => (kv, squared) = (sv * wu / wv, true),
            _ if curved && wu > 2.0 * wv && wv > 0.0 => (ku, squared) = (su * wv / wu, true),
            _ => {}
        }
        let rows = |c: &Option<Vec<f64>>, n: usize, lo: f64, step: f64| {
            c.clone()
                .unwrap_or_else(|| (1..n).map(|i| lo + step * i as f64).collect())
        };
        let [us, vs] = own.unwrap_or_else(|| {
            [
                rows(&creases[0], nu, lo.0, cu),
                rows(&creases[1], nv, lo.1, cv),
            ]
        });
        lattice = Some((us, vs, cu, cv));
    }
    // spade rejects non-zero magnitudes below ~1e-19, so flush noise to zero
    let snap = |x: f64| if x.abs() < 1e-14 { 0.0 } else { x };
    let scale = |(u, v): Uv| [snap(u * ku), snap(v * kv)];

    polys.iter_mut().for_each(|poly| corners_once(poly, &scale));
    let forwards = {
        let area = |poly: &Poly| -> f64 {
            let n = poly.uv.len();
            let at = |i: usize| scale(poly.uv[i % n]);
            let part = |i: usize| at(i)[0] * at(i + 1)[1] - at(i)[1] * at(i + 1)[0];
            (0..n).map(part).sum()
        };
        let areas = polys.iter().map(area);
        let most = areas.fold(0.0, |a: f64, b| if b.abs() > a.abs() { b } else { a });
        (most > 0.0) == face.same_sense
    };
    let point = |(u, v): Uv| surface.point(u, v);
    let crossing = polys.iter_mut().filter(|_| as_is);
    let ears: Vec<[(Uv, Vec3); 3]> = crossing
        .flat_map(|poly| turned_over(poly, &scale, &point, 0.2 * p.deflection))
        .collect();
    if !whole {
        polys.iter_mut().for_each(|poly| run_on(poly, &scale));
    }
    let scaled: Vec<Vec<[f64; 2]>> = polys
        .iter()
        .map(|poly| poly.uv.iter().map(|&q| scale(q)).collect())
        .collect();

    let mut cdt = ConstrainedDelaunayTriangulation::<Point2<f64>>::new();
    // how often each boundary segment was added (a slit is used twice and does not separate regions)
    let mut uses: std::collections::HashMap<(usize, usize), u32> = Default::default();
    // per spade vertex index: (uv, exact 3D if boundary)
    let mut info: Vec<(Uv, Option<Vec3>)> = Vec::new();
    fn insert(
        cdt: &mut ConstrainedDelaunayTriangulation<Point2<f64>>,
        info: &mut Vec<(Uv, Option<Vec3>)>,
        scale: &dyn Fn(Uv) -> [f64; 2],
        uv: Uv,
        p3: Option<Vec3>,
    ) -> Option<spade::handles::FixedVertexHandle> {
        let s = scale(uv);
        let n_before = cdt.num_vertices();
        let hnd = cdt.insert(Point2::new(s[0], s[1])).ok()?;
        if cdt.num_vertices() > n_before {
            info.push((uv, p3));
        }
        Some(hnd)
    }

    for poly in &polys {
        let mut handles = Vec::with_capacity(poly.uv.len());
        for (uv, p3) in poly.uv.iter().zip(&poly.p3) {
            handles
                .push(insert(&mut cdt, &mut info, &scale, *uv, *p3).ok_or("CDT insertion failed")?);
        }
        for i in 0..handles.len() {
            let (a, b) = (handles[i], handles[(i + 1) % handles.len()]);
            if a != b && cdt.exists_constraint(a, b) {
                // a slit walked back along itself (one not counted is a piece of a segment that a
                // later point has parted)
                let key = (a.index().min(b.index()), a.index().max(b.index()));
                *uses.entry(key).or_insert(1) += 1;
            } else if a != b && cdt.can_add_constraint(a, b) {
                cdt.add_constraint(a, b);
                if cdt.exists_constraint(a, b) {
                    let key = (a.index().min(b.index()), a.index().max(b.index()));
                    *uses.entry(key).or_default() += 1;
                    continue;
                }
                // it runs right through points already in (a corner whose two edges end a hair
                // apart, the one's end on the other): piece by piece, for one of them may be
                // walked back along
                for e in cdt.add_constraint_and_split(a, b, |q| q) {
                    let e = cdt.directed_edge(e);
                    let (x, y) = (e.from().fix().index(), e.to().fix().index());
                    *uses.entry((x.min(y), x.max(y))).or_default() += 1;
                }
            } else if a != b && !squared {
                // (one that runs back over itself: where the two cross means nothing, and the
                // splitting may go round for ever)
                let [pa, pb] = [a, b].map(|h| cdt.vertex(h).position());
                let (dx, dy) = (pb.x - pa.x, pb.y - pa.y);
                let back = |e: spade::handles::DirectedEdgeHandle<'_, _, _, _, _>| {
                    let [q, r]: [Point2<f64>; 2] = e.positions();
                    let (ex, ey) = (r.x - q.x, r.y - q.y);
                    (dx * ey - dy * ex).abs() <= 1e-7 * dx.hypot(dy) * ex.hypot(ey)
                };
                if (cdt.get_conflicting_edges_between_vertices(a, b)).any(back) {
                    return match whole {
                        true => tessellate_face_metric(face, p, square, false),
                        false => Err("a boundary that runs back over itself"),
                    };
                }
                CROSSED.with(|c| c.set(true));
                if std::env::var_os("NURBIX_TESS_TRACE").is_some() {
                    let (pa, pb) = (cdt.vertex(a).position(), cdt.vertex(b).position());
                    eprintln!(
                        "tess: constraint {i} of {} crosses one in: ({:.9}, {:.9})-({:.9}, {:.9})",
                        handles.len(),
                        pa.x,
                        pa.y,
                        pb.x,
                        pb.y
                    );
                }
                // it crosses a segment already in (a sliver of a hole, its two sides closer
                // than the numbers tell apart): split both where they cross, rather than leave
                // the boundary open and its region spilling out
                let before = cdt.num_vertices();
                let parted: Vec<_> = (cdt.get_conflicting_edges_between_vertices(a, b))
                    .map(|e| [e.from().fix(), e.to().fix()])
                    .collect();
                let pieces = cdt.add_constraint_and_split(a, b, |q| q);
                for k in before..cdt.num_vertices() {
                    let q = cdt
                        .vertex(spade::handles::FixedVertexHandle::from_index(k))
                        .position();
                    info.push(((q.x / ku, q.y / kv), None));
                }
                // (those it parted count on in their pieces. One of them may be in already: a
                // corner whose two edges end a hair apart, the outline going there and back)
                let mut on: Vec<_> = (pieces.iter())
                    .map(|e| cdt.directed_edge(*e).to().fix())
                    .collect();
                on.push(a);
                for [x, y] in parted
                    .into_iter()
                    .filter(|c| !cdt.exists_constraint(c[0], c[1]))
                {
                    let both = |m: &spade::handles::FixedVertexHandle| {
                        cdt.exists_constraint(x, *m) && cdt.exists_constraint(*m, y)
                    };
                    let Some(m) = on.iter().copied().find(both) else {
                        continue;
                    };
                    let key = |i: usize, j: usize| (i.min(j), i.max(j));
                    let count = uses.remove(&key(x.index(), y.index())).unwrap_or(1);
                    for end in [x, y] {
                        *uses.entry(key(end.index(), m.index())).or_default() += count;
                    }
                }
                for e in pieces {
                    let e = cdt.directed_edge(e);
                    let (x, y) = (e.from().fix().index(), e.to().fix().index());
                    *uses.entry((x.min(y), x.max(y))).or_default() += 1;
                }
            } else if a != b && squared {
                // squeezed that much, two segments of an intricate boundary are taken to
                // cross: the face is met in true proportions instead
                return tessellate_face_metric(face, p, false, whole);
            }
        }
    }

    if let Some((us, vs, cu, cv)) = lattice.filter(|l| !l.0.is_empty() && !l.1.is_empty()) {
        let keep = 0.35 * (cu * ku).min(cv * kv);
        let xs: Vec<f64> = us.iter().map(|&u| scale((u, 0.0))[0]).collect();
        let ys: Vec<f64> = vs.iter().map(|&v| scale((0.0, v))[1]).collect();
        let inside = lattice_inside(&scaled, &xs, &ys, keep);
        let nodes = us.iter().flat_map(|&u| vs.iter().map(move |&v| (u, v)));
        for (uv, _) in nodes.zip(inside).filter(|x| x.1) {
            insert(&mut cdt, &mut info, &scale, uv, None).ok_or("CDT insertion failed")?;
        }
    }

    // Adaptive refinement: split free edges whose chord strays from the surface by more than
    // the deflection (long triangles spanning a curved region, e.g. between boundary vertices).
    // (Without refinement only those of round faces that go more than a third of the way round:
    // across a pipe one that all but closes the turn joins two neighbouring points of the
    // boundary by way of the inside, a second edge between them; and on cylinders and cones those
    // that stray at all far: a round that runs from mitre to mitre became a bevel, its ends cut off
    // in ears the round across the mitre has too, past what [`drop_fins`] knows them by.)
    let periods = [surface.period_u(), surface.period_v()];
    let straight = matches!(surface, Surface::Cylinder { .. } | Surface::Cone { .. });
    if (p.refine || periods.iter().any(Option::is_some)) && !matches!(surface, Surface::Plane(_)) {
        let mut budget = 4_000usize;
        // (the surface at the points so far, and the edges known to be near enough to it: most
        // are still there the next time round)
        let mut on: Vec<Option<Vec3>> = Vec::new();
        let mut near = std::collections::HashSet::new();
        for _ in 0..6 {
            let mut adds: Vec<(f64, Uv)> = Vec::new();
            let mut seen = std::collections::HashSet::new();
            on.resize(info.len(), None);
            let inside = classify_faces(&cdt, &uses);
            for f in cdt.inner_faces() {
                if !inside[f.fix().index()] {
                    continue;
                }
                for e in f.adjacent_edges() {
                    if e.is_constraint_edge() {
                        continue;
                    }
                    let (ia, ib) = (e.from().fix().index(), e.to().fix().index());
                    let key = (ia.min(ib), ia.max(ib));
                    if near.contains(&key) || !seen.insert(key) {
                        continue;
                    }
                    // the surface's own sag: a boundary point off the surface (the model's
                    // slack) is no reason to split, and splitting towards it never ends
                    let (ua, ub) = (info[ia].0, info[ib].0);
                    let [pa, pb] = [(ia, ua), (ib, ub)]
                        .map(|(i, u)| *on[i].get_or_insert_with(|| surface.point(u.0, u.1)));
                    let um = (0.5 * (ua.0 + ub.0), 0.5 * (ua.1 + ub.1));
                    let round =
                        |way: f64, period: Option<f64>| period.is_some_and(|x| way.abs() > x / 3.0);
                    let most = match p.refine
                        || round(ua.0 - ub.0, periods[0])
                        || round(ua.1 - ub.1, periods[1])
                    {
                        true => 3.0,
                        false if straight => 2.5,
                        false => f64::INFINITY,
                    };
                    // ... and on a ruled strip only across the surface: where its ends are
                    // sampled at different parameters (a circle against an ellipse) the
                    // parameter midpoint lies beside the chord's along the surface, which is
                    // no sag, and splitting there only tangles the strip
                    let d = surface.point(um.0, um.1) - (pa + pb) * 0.5;
                    let n = if ruled {
                        surface.normal(um.0, um.1)
                    } else {
                        Vec3::ZERO
                    };
                    let off = if n.length() > 0.5 {
                        d.dot(n).abs()
                    } else {
                        d.length()
                    };
                    if off > most * p.deflection {
                        adds.push((off, um));
                    } else {
                        near.insert(key);
                    }
                }
            }
            if adds.is_empty() || budget == 0 {
                break;
            }
            // the worst first when there are more than the budget allows
            if adds.len() > budget {
                adds.sort_by(|a, b| b.0.total_cmp(&a.0));
                adds.truncate(budget);
            }
            budget -= adds.len();
            for (_, um) in adds {
                // a point exactly on the boundary would split it, and the face beside would
                // not share the new vertex
                let s = scale(um);
                if let spade::PositionInTriangulation::OnEdge(e) =
                    cdt.locate(Point2::new(s[0], s[1]))
                {
                    if cdt.is_constraint_edge(e.as_undirected()) {
                        continue;
                    }
                }
                insert(&mut cdt, &mut info, &scale, um, None).ok_or("CDT insertion failed")?;
            }
        }
    }

    let extent = ((hi.0 - lo.0) * ku).hypot((hi.1 - lo.1) * kv);
    let sliver_eps = 1e-12 * extent * extent;
    let mut mesh = TriMesh::default();
    let mut uvs: Vec<Uv> = Vec::new();
    let mut remap = vec![u32::MAX; cdt.num_vertices()];
    let sign = if face.same_sense { 1.0 } else { -1.0 };
    let inside = classify_faces(&cdt, &uses);
    for f in cdt.inner_faces() {
        let vs = f.vertices();
        if !inside[f.fix().index()] {
            continue;
        }
        // zero-area slivers along collinear boundary runs can pass the centroid test
        let q: Vec<_> = vs.iter().map(|v| v.position()).collect();
        let area2 =
            ((q[1].x - q[0].x) * (q[2].y - q[0].y) - (q[2].x - q[0].x) * (q[1].y - q[0].y)).abs();
        if area2 <= sliver_eps {
            continue;
        }
        // two corners on one point of space (the two ends of a pole line): no area in space
        let at = |k: usize| {
            let ((u, v), p3) = info[vs[k].fix().index()];
            p3.unwrap_or_else(|| surface.point(u, v))
        };
        let (a, b, c) = (at(0), at(1), at(2));
        let same = |x: Vec3, y: Vec3| (x - y).length() <= 1e-12 * (1.0 + x.length());
        if same(a, b) || same(b, c) || same(c, a) {
            continue;
        }
        let mut tri = [0u32; 3];
        for (k, v) in vs.iter().enumerate() {
            let idx = v.fix().index();
            if remap[idx] == u32::MAX {
                let ((u, vv), p3) = info[idx];
                mesh.vertices
                    .push(p3.unwrap_or_else(|| surface.point(u, vv)));
                mesh.normals.push(surface.normal(u, vv) * sign);
                uvs.push((u, vv));
                remap[idx] = (mesh.vertices.len() - 1) as u32;
            }
            tri[k] = remap[idx];
        }
        if !face.same_sense {
            tri.swap(1, 2);
        }
        mesh.triangles.push(tri);
    }
    for ear in ears {
        let first = mesh.vertices.len() as u32;
        for ((u, v), p) in ear {
            mesh.vertices.push(p);
            mesh.normals.push(surface.normal(u, v) * sign);
            uvs.push((u, v));
        }
        mesh.triangles.push(match forwards {
            true => [first, first + 1, first + 2],
            false => [first, first + 2, first + 1],
        });
    }
    // two triangles on the same three points of space, facing opposite ways, are a fold (two
    // copies of a pole meeting one point inside): together they cover nothing
    let mut folded = vec![false; mesh.triangles.len()];
    if !poles(surface).is_empty() {
        let mut seen: std::collections::HashMap<[[u64; 3]; 3], (usize, bool)> = Default::default();
        for (i, t) in mesh.triangles.iter().enumerate() {
            let mut corners = t.map(|k| {
                let p = mesh.vertices[k as usize];
                [p.x.to_bits(), p.y.to_bits(), p.z.to_bits()]
            });
            // the order of the corners up to rotation tells the facing
            let turned = {
                let (a, b, c) = (corners[0], corners[1], corners[2]);
                !((a < b && b < c) || (b < c && c < a) || (c < a && a < b))
            };
            corners.sort();
            match seen.get(&corners) {
                Some(&(j, facing)) if facing != turned && !folded[j] => {
                    folded[i] = true;
                    folded[j] = true;
                }
                _ => {
                    seen.insert(corners, (i, turned));
                }
            }
        }
    }
    if folded.iter().any(|&f| f) {
        let mut keep = folded.iter().map(|&f| !f);
        mesh.triangles.retain(|_| keep.next().unwrap_or(true));
    }
    if mesh.triangles.is_empty() {
        // a face thinner than the tolerance (a sliver) legitimately has no area to mesh
        let small = polys.iter().all(|poly| {
            let pts: Vec<Vec3> = poly
                .uv
                .iter()
                .zip(&poly.p3)
                .map(|(&(u, v), p3)| p3.unwrap_or_else(|| surface.point(u, v)))
                .collect();
            let (mut lo, mut hi) = (pts[0], pts[0]);
            for q in &pts {
                lo = Vec3::new(lo.x.min(q.x), lo.y.min(q.y), lo.z.min(q.z));
                hi = Vec3::new(hi.x.max(q.x), hi.y.max(q.y), hi.z.max(q.z));
            }
            (hi - lo).length() < 50.0 * p.deflection && pts.len() <= 6
        });
        if small {
            Ok((mesh, uvs))
        } else {
            Err("no triangles inside boundary")
        }
    } else {
        Ok((mesh, uvs))
    }
}

/// Per-loop `(points, wind_u, wind_v)` — diagnostic helper for boundary-topology failures.
pub fn diagnose_loops(face: &Face, defl: f64) -> Vec<(usize, i32, i32)> {
    face.loops
        .iter()
        .map(|l| match loop_to_uv(face, l, defl) {
            Some(lu) => (lu.poly.uv.len(), lu.wu, lu.wv),
            None => (0, 0, 0),
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::TAU;

    #[test]
    fn the_lattice_within_outlines_is_what_each_point_says() {
        // round and jagged outlines with corners on the lattice's own rows and columns
        let ring = |n: usize, r: f64, jag: f64, o: [f64; 2]| -> Vec<[f64; 2]> {
            let at = |k: usize| {
                let r = r * (1.0 + jag * f64::from(k as u32 % 3) * 0.5);
                let a = TAU * k as f64 / n as f64;
                [o[0] + r * a.cos(), o[1] + r * a.sin()]
            };
            (0..n).map(at).collect()
        };
        let square = |s: f64| vec![[-s, -s], [s, -s], [s, s], [-s, s]];
        let grid = |n: i32, step: f64| -> Vec<f64> { (-n..=n).map(|k| k as f64 * step).collect() };
        for polys in [
            vec![square(4.0), square(1.0)],
            vec![
                ring(60, 5.0, 0.3, [0.1, 0.0]),
                ring(17, 1.5, 0.0, [1.0, 0.5]),
            ],
            vec![
                ring(7, 5.0, 0.9, [0.0, 0.0]),
                ring(200, 0.8, 0.0, [-1.0, -1.0]),
            ],
        ] {
            for (xs, ys, keep) in [
                (grid(20, 0.25), grid(12, 0.5), 0.0875),
                (grid(9, 1.0), grid(40, 0.2), 0.3),
            ] {
                let got = lattice_inside(&polys, &xs, &ys, keep);
                let all = xs.iter().flat_map(|&x| ys.iter().map(move |&y| (x, y)));
                for ((x, y), got) in all.zip(&got) {
                    let want = point_in_polys(&polys, x, y) && dist_to_polys(&polys, x, y) > keep;
                    assert_eq!(*got, want, "({x}, {y})");
                }
                assert!(got.contains(&true) && got.contains(&false));
            }
        }
    }

    #[test]
    fn faces_meeting_at_a_t_junction_are_split_to_close() {
        // a unit cube of facet faces, the bottom's front side split at its middle point
        // (two edges there) while the front face's side is one edge: a T-junction
        let v = vec![
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(1.0, 1.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
            Vec3::new(0.0, 0.0, 1.0),
            Vec3::new(1.0, 0.0, 1.0),
            Vec3::new(1.0, 1.0, 1.0),
            Vec3::new(0.0, 1.0, 1.0),
            Vec3::new(0.5, 0.0, 0.0),
        ];
        let tris: Vec<[u32; 3]> = vec![
            // bottom, through the middle point 8 of its front side
            [0, 3, 8],
            [8, 3, 2],
            [8, 2, 1],
            // front (y = 0), its bottom side 0–1 whole
            [0, 1, 5],
            [0, 5, 4],
            // the rest
            [3, 7, 6],
            [3, 6, 2],
            [4, 5, 6],
            [4, 6, 7],
            [1, 2, 6],
            [1, 6, 5],
            [0, 4, 7],
            [0, 7, 3],
        ];
        let part = crate::primitives::faceted_part(&v, &tris, "t");
        let p = TessParams::for_part(&part);
        // the faces as they mesh alone leave the crack; mended, they close
        let (mut plain, _) = tessellate_part(&part, &p);
        plain.weld(1e-9);
        assert!(!plain.is_watertight());
        let (mut m, _, rep) = tessellate_part_healed(&part, &p);
        assert_eq!(rep.failed_faces, 0);
        m.weld(1e-9);
        assert!(m.is_watertight());
        assert!((m.signed_volume() - 1.0).abs() < 1e-12);
    }

    #[test]
    fn a_cone_to_its_apex_is_cut_clear_of_a_hole_across_its_seam() {
        // a cone from a circle to its apex with a hole straddling u = 0, where the circle's
        // samples start, and a face filling the hole: the seams to the apex go elsewhere,
        // not through the hole (cut there, its sides would be split where the seams cross
        // them, at points the face filling it does not have)
        use crate::geom::{Curve, Frame};
        use crate::topo::{CoEdge, Edge, Loop};
        use std::f64::consts::TAU;
        use std::sync::Arc;
        let a = 0.5f64;
        let surface = Surface::Cone {
            frame: Frame::world(),
            radius: 1.0,
            semi_angle: a,
        };
        let edge = |pts: Vec<Vec3>| {
            let (s0, s1) = (pts[0], pts[pts.len() - 1]);
            Arc::new(Edge::new(Curve::Polyline(Arc::new(pts)), s0, s1, true))
        };
        let lp = |e: &Arc<Edge>, forward: bool| Loop {
            coedges: vec![CoEdge {
                edge: e.clone(),
                forward,
            }],
        };
        let n = 200;
        let circle = edge(
            (0..=n)
                .map(|k| surface.point(TAU * k as f64 / n as f64, 0.0))
                .collect(),
        );
        let hole = edge(
            (0..=n)
                .map(|k| {
                    let t = -TAU * k as f64 / n as f64;
                    surface.point(0.3 * t.cos(), -0.8 + 0.1 * t.sin())
                })
                .collect(),
        );
        let face = |loops: Vec<Loop>| Face {
            surface: surface.clone(),
            same_sense: true,
            loops,
        };
        let part = Part {
            faces: vec![
                face(vec![lp(&circle, true), lp(&hole, true)]),
                face(vec![lp(&hole, false)]),
            ],
            ..Default::default()
        };
        let params = TessParams {
            deflection: 0.001,
            max_angle: 0.2,
            refine: true,
        };
        let (mut m, rep) = tessellate_part(&part, &params);
        assert_eq!(rep.failed_faces, 0);
        let area: f64 = (0..m.triangles.len())
            .map(|t| {
                let [p, q, r] = m.triangle_vertices(t);
                0.5 * (q - p).cross(r - p).length()
            })
            .sum();
        let side = std::f64::consts::PI / a.sin();
        assert!((area - side).abs() < 0.01 * side, "{area} vs {side}");
        m.weld(1e-9);
        let mut dir = std::collections::HashSet::new();
        for t in &m.triangles {
            for k in 0..3 {
                dir.insert((t[k], t[(k + 1) % 3]));
            }
        }
        // the only open edges are the circle's
        let open: Vec<f64> = dir
            .iter()
            .filter(|(p, q)| !dir.contains(&(*q, *p)))
            .map(|(p, q)| {
                m.vertices[*p as usize]
                    .z
                    .abs()
                    .max(m.vertices[*q as usize].z.abs())
            })
            .filter(|z| *z > 1e-9)
            .collect();
        assert!(open.is_empty(), "{} open off the circle", open.len());
    }

    #[test]
    fn a_sliver_holes_sides_are_sampled_finer_on_both_faces() {
        // a hole a sliver wide between two arcs that nearly coincide (0.0005 apart, far less
        // than their chords' sag): their chords cross in the face round it, so the arcs are
        // sampled finer until they no longer do, and the face filling the hole takes the same
        // points: the two meet without a T-junction
        use crate::geom::{Curve, Frame};
        use crate::topo::{CoEdge, Edge, Loop};
        use std::sync::Arc;
        let p = |x: f64, y: f64| Vec3::new(x, y, 0.0);
        let line =
            |a: Vec3, b: Vec3| Arc::new(Edge::new(Curve::Line { o: a, dir: b - a }, a, b, true));
        let (a, b) = (p(40.0, 50.0), p(60.0, 50.0));
        let arc = |cy: f64, from: Vec3, to: Vec3| {
            let frame = Frame::new(
                p(50.0, cy),
                Vec3::new(0.0, 0.0, 1.0),
                Vec3::new(1.0, 0.0, 0.0),
            );
            let radius = (p(50.0, cy) - b).length();
            Arc::new(Edge::new(Curve::Circle { frame, radius }, from, to, true))
        };
        // the low side in two pieces, its samples off the high side's
        let r = (p(50.0, 49.9995) - b).length();
        let m = p(50.0 + r * 1.1f64.cos(), 49.9995 + r * 1.1f64.sin());
        let high = arc(50.0, b, a);
        let (low1, low2) = (arc(49.9995, b, m), arc(49.9995, m, a));
        let co = |e: &Arc<Edge>, forward: bool| CoEdge {
            edge: e.clone(),
            forward,
        };
        let corners = [p(0.0, 0.0), p(100.0, 0.0), p(100.0, 100.0), p(0.0, 100.0)];
        let outer = Loop {
            coedges: (0..4)
                .map(|i| co(&line(corners[i], corners[(i + 1) % 4]), true))
                .collect(),
        };
        let plane = |loops: Vec<Loop>| Face {
            surface: Surface::Plane(Frame::world()),
            same_sense: true,
            loops,
        };
        let around = plane(vec![
            outer,
            Loop {
                coedges: vec![co(&high, true), co(&low2, false), co(&low1, false)],
            },
        ]);
        let inside = plane(vec![Loop {
            coedges: vec![co(&low1, true), co(&low2, true), co(&high, false)],
        }]);
        let part = Part {
            faces: vec![around, inside],
            ..Default::default()
        };
        let params = TessParams {
            deflection: 0.01,
            max_angle: 0.3,
            refine: false,
        };
        let (mut m, rep) = tessellate_part(&part, &params);
        assert_eq!(rep.failed_faces, 0);
        let area: f64 = (0..m.triangles.len())
            .map(|t| {
                let [a, b, c] = m.triangle_vertices(t);
                0.5 * (b - a).cross(c - a).length()
            })
            .sum();
        assert!((area - 10000.0).abs() < 0.1, "{area}");
        m.weld(1e-9);
        // the only edges without a twin are the square's
        let mut dir = std::collections::HashSet::new();
        for t in &m.triangles {
            for k in 0..3 {
                dir.insert((t[k], t[(k + 1) % 3]));
            }
        }
        let alone: Vec<_> = dir
            .iter()
            .filter(|(a, b)| !dir.contains(&(*b, *a)))
            .collect();
        let on_square = |i: u32| {
            let q = m.vertices[i as usize];
            q.x.abs() < 1e-9
                || q.y.abs() < 1e-9
                || (q.x - 100.0).abs() < 1e-9
                || (q.y - 100.0).abs() < 1e-9
        };
        assert!(
            alone.iter().all(|(a, b)| on_square(*a) && on_square(*b)),
            "{} alone",
            alone.len()
        );
        // and every point along the sliver is one of the arcs' own (not where two chords cross,
        // which the face beside, curved some other way, would not have)
        let off: Vec<f64> = m
            .vertices
            .iter()
            .filter(|q| q.y > 49.99 && ((**q - p(50.0, 50.0)).length() - 10.0).abs() < 0.05)
            .map(|q| {
                let to = |cy: f64| ((*q - p(50.0, cy)).length() - (p(50.0, cy) - b).length()).abs();
                to(50.0).min(to(49.9995))
            })
            .filter(|d| *d > 1e-9)
            .collect();
        assert!(off.is_empty(), "{off:?}");
    }

    #[test]
    fn a_band_on_a_closed_b_spline_is_covered_all_round() {
        // a ruled band on part of a periodic cubic B-spline (knots running past [0, 1], as a
        // KR600 part gives it), its rims closed B-splines starting half way round. Each rim's
        // last point lies a period on from its first and goes as its closing point; on the
        // KR600 part it came twice, and the triangles left a stretch of the band empty (that
        // case is measured on the corpus; this band triangulated whole either way)
        use crate::geom::Curve;
        use crate::topo::{CoEdge, Edge, Loop};
        use nurbix_nurbs::{NurbsCurve, NurbsSurface};
        use std::sync::Arc;
        let n = 8;
        let ring = |k: usize, z: f64| {
            let a = TAU * k as f64 / n as f64;
            let r = 10.0 + 1.5 * (2.0 * a).cos();
            Vec3::new(r * a.cos(), r * a.sin(), z + 0.5 * a.sin())
        };
        // control points round the ring, the first three repeated at the end
        let row = |z: f64, from: usize| -> Vec<Vec3> {
            (0..n + 3).map(|k| ring((k + from) % n, z)).collect()
        };
        let knots = |shift: f64| -> Vec<f64> {
            (0..n + 7)
                .map(|k| (k as f64 - 3.0) / n as f64 + shift)
                .collect()
        };
        let mut pts = row(0.0, 0);
        pts.extend(row(4.0, 0));
        let surf = NurbsSurface::new(
            1,
            3,
            vec![0.0, 0.0, 1.0, 1.0],
            knots(0.0),
            2,
            n + 3,
            &pts,
            &vec![1.0; pts.len()],
        )
        .unwrap();
        let surface = Surface::nurbs(surf.clone());
        assert!(surface.period_v().is_some());
        // a rim: the same curve as the surface's edge, started half way round
        let rim = |z: f64| {
            let c = NurbsCurve::new_bspline(3, knots(0.5), &row(z, n / 2)).unwrap();
            let p = c.point_at(0.5);
            Arc::new(Edge::new(Curve::Nurbs(Arc::new(c)), p, p, true))
        };
        // the area by a fine midpoint rule
        let k = 400;
        let mut want = 0.0;
        for i in 0..k {
            for j in 0..k {
                let (u, v) = (
                    0.45 * (i as f64 + 0.5) / k as f64,
                    (j as f64 + 0.5) / k as f64,
                );
                let d = surf.partials(u, v, 1);
                want += 0.45 * d[1][0].cross(d[0][1]).length() / (k * k) as f64;
            }
        }
        let p = TessParams {
            deflection: 0.01,
            max_angle: 0.3,
            refine: false,
        };
        for same_sense in [true, false] {
            let face = Face {
                surface: surface.clone(),
                same_sense,
                loops: vec![
                    Loop {
                        coedges: vec![CoEdge {
                            edge: rim(0.0),
                            forward: same_sense,
                        }],
                    },
                    Loop {
                        coedges: vec![CoEdge {
                            edge: rim(0.45 * 4.0),
                            forward: !same_sense,
                        }],
                    },
                ],
            };
            let m = try_tessellate_face(&face, &p).unwrap();
            let area: f64 = (0..m.triangles.len())
                .map(|t| {
                    let [a, b, c] = m.triangle_vertices(t);
                    0.5 * (b - a).cross(c - a).length()
                })
                .sum();
            assert!(
                (area - want).abs() < 2e-3 * want,
                "{same_sense}: {area} vs {want}"
            );
        }
    }

    #[test]
    fn a_band_keeps_the_corner_of_a_step_just_off_its_seam() {
        // a band round a cylinder whose lower rim rises 2 mm just past the seam (as on a
        // KR600 part): the step's lower corner lies a period on from its upper one, at
        // another height, and was dropped as the rim's closing point, leaving a crack
        use crate::geom::{Curve, Frame};
        use crate::topo::{CoEdge, Edge, Loop};
        use std::sync::Arc;
        let w = Frame::world();
        let r = 10.0;
        let at = |a: f64, z: f64| Vec3::new(r * a.cos(), r * a.sin(), z);
        let circle = |z: f64| Curve::Circle {
            frame: Frame {
                o: Vec3::new(0.0, 0.0, z),
                ..w
            },
            radius: r,
        };
        let line =
            |p: Vec3, q: Vec3| Arc::new(Edge::new(Curve::Line { o: p, dir: q - p }, p, q, true));
        let (a0, a1) = (-std::f64::consts::PI + 0.006, -std::f64::consts::PI + 0.08);
        let top = Arc::new(Edge::new(circle(10.0), at(0.0, 10.0), at(0.0, 10.0), true));
        let short = Arc::new(Edge::new(circle(2.0), at(a0, 2.0), at(a1, 2.0), true));
        let long = Arc::new(Edge::new(circle(0.0), at(a1, 0.0), at(a0, 0.0), true));
        let down = line(at(a1, 2.0), at(a1, 0.0));
        let up = line(at(a0, 0.0), at(a0, 2.0));
        let co = |e: &Arc<Edge>, forward| CoEdge {
            edge: e.clone(),
            forward,
        };
        let face = Face {
            surface: Surface::Cylinder {
                frame: w,
                radius: r,
            },
            same_sense: true,
            loops: vec![
                Loop {
                    coedges: vec![co(&top, false)],
                },
                Loop {
                    coedges: vec![
                        co(&short, true),
                        co(&down, true),
                        co(&long, true),
                        co(&up, true),
                    ],
                },
            ],
        };
        let p = TessParams {
            deflection: 0.01,
            max_angle: 0.3,
            refine: false,
        };
        let m = try_tessellate_face(&face, &p).unwrap();
        for q in [at(a0, 0.0), at(a0, 2.0), at(a1, 2.0), at(a1, 0.0)] {
            let near = m
                .vertices
                .iter()
                .map(|v| v.distance(q))
                .fold(f64::MAX, f64::min);
            assert!(near < 1e-9, "no vertex at the corner {q:?} ({near})");
        }
        // the area: the band 10 high less the rise
        let area: f64 = (0..m.triangles.len())
            .map(|t| {
                let [a, b, c] = m.triangle_vertices(t);
                0.5 * (b - a).cross(c - a).length()
            })
            .sum();
        let want = TAU * r * 10.0 - (a1 - a0) * r * 2.0;
        assert!((area - want).abs() < 2e-3 * want, "{area} vs {want}");
    }

    #[test]
    fn a_hole_finds_the_band_round_it_periods_away() {
        // a band once round a cylinder whose rims wound backwards, so restarting them moved
        // it two periods on, and a hole unwrapped near zero
        let surface = Surface::Cylinder {
            frame: crate::geom::Frame::world(),
            radius: 1.0,
        };
        let poly = |uv: Vec<Uv>| Poly {
            p3: vec![None; uv.len()],
            uv,
        };
        let u0 = -2.1 - 2.0 * TAU;
        let mut flat = vec![
            poly(vec![(-0.2, 4.0), (-0.2, 6.0), (0.2, 6.0), (0.2, 4.0)]),
            poly(vec![
                (u0, 0.0),
                (u0 + TAU, 0.0),
                (u0 + TAU, 10.0),
                (u0, 10.0),
            ]),
        ];
        nest_loops(&mut flat, &surface);
        let u = flat[0].uv[0].0;
        assert!((u - (-0.2 - 2.0 * TAU)).abs() < 1e-9, "{u}");
        assert_eq!(flat[1].uv[0].0, u0, "the band stays");
    }

    #[test]
    fn a_polyline_over_a_pole_runs_along_the_pole_line() {
        // a quarter of the unit sphere (x and z positive): half the equator out, back over the
        // north pole along one polyline, as a boolean rebuilds the two meridians meeting there
        use crate::geom::{Curve, Frame};
        use crate::topo::{CoEdge, Edge, Loop};
        use std::f64::consts::PI;
        let (a, b) = (Vec3::new(0.0, -1.0, 0.0), Vec3::new(0.0, 1.0, 0.0));
        let equator = Edge::new(
            Curve::Circle {
                frame: Frame::world(),
                radius: 1.0,
            },
            a,
            b,
            true,
        );
        let over: Vec<Vec3> = (0..=8)
            .map(|k| {
                let t = PI * k as f64 / 8.0;
                Vec3::new(0.0, t.cos(), t.sin())
            })
            .collect();
        let meridian = Edge::new(Curve::Polyline(std::sync::Arc::new(over)), b, a, true);
        let face = Face {
            surface: Surface::Sphere {
                frame: Frame::world(),
                radius: 1.0,
            },
            same_sense: true,
            loops: vec![Loop {
                coedges: [equator, meridian]
                    .into_iter()
                    .map(|e| CoEdge {
                        edge: std::sync::Arc::new(e),
                        forward: true,
                    })
                    .collect(),
            }],
        };
        let p = TessParams {
            deflection: 1e-3,
            max_angle: 0.1,
            refine: true,
        };
        let m = try_tessellate_face(&face, &p).unwrap();
        let area: f64 = m
            .triangles
            .iter()
            .map(|t| {
                let [p, q, r] = t.map(|i| m.vertices[i as usize]);
                (q - p).cross(r - p).length() * 0.5
            })
            .sum();
        assert!((area - PI).abs() < 1e-2 * PI, "{area} vs {PI}");
        assert!(m.vertices.iter().all(|v| v.x >= -1e-9 && v.z >= -1e-9));
    }

    /// A loop going once round a period, rising and falling (a helix's rim): its band's seam
    /// starts at its vertex across from the target, the side closing the loop (from its last
    /// vertex on to its first a period on) no side the seam would cross.
    #[test]
    fn a_winding_loops_seam_starts_across_from_the_target() {
        let n = 48;
        let uv: Vec<Uv> = (0..=n)
            .map(|k| {
                let u = TAU * k as f64 / n as f64;
                (u, 1.0 + 0.4 * u.sin())
            })
            .collect();
        let p3 = vec![None; uv.len()];
        for target in [0.3, 1.7, 3.1, 4.4, 6.0] {
            let got = align_start(
                Poly {
                    uv: uv.clone(),
                    p3: p3.clone(),
                },
                0,
                TAU,
                target,
                -2.0,
            );
            let d = ((got.uv[0].0 - target) / TAU).rem_euclid(1.0);
            let d = d.min(1.0 - d) * TAU;
            assert!(
                d <= 0.5 * TAU / n as f64 + 1e-12,
                "target {target}: starts at {:?}",
                got.uv[0]
            );
        }
    }

    /// A cylinder's side, a band all round: points on its seam, the line its outline is cut
    /// open along (no edge of it), lie within it.
    #[test]
    fn a_point_on_a_bands_seam_is_within_it() {
        let part = crate::primitives::cylinder_part(8.0, 16.0);
        let face = part
            .faces
            .iter()
            .find(|f| matches!(f.surface, Surface::Cylinder { .. }))
            .unwrap();
        let outline = face_outline(face, 1e-4 * 16.0).unwrap();
        for k in 1..40 {
            let z = 16.0 * k as f64 / 40.0;
            for y in [0.0, -2.2e-16, 2.2e-16, -1e-13, 1e-13, -1e-10, 1e-10] {
                let q = Vec3::new(8.0, y, z);
                let (u, v) = face.surface.inverse(q, None);
                assert!(outline_contains(face, &outline, q), "{q:?} ({u}, {v})");
            }
        }
    }

    #[test]
    fn an_outline_run_on_goes_forward_and_keeps_its_slits() {
        let uv = [
            (0.0, 0.0),
            (3.0, 1e-12),
            (2.0, 0.0),
            (2.5, -1e-12),
            (1.0, 1e-12),
            (6.0, 0.0),
            // (past the corner, and back to it)
            (11.0, 0.0),
            (10.0, 0.0),
            // (a slit from the side: there and back through the same points)
            (10.0, 5.0),
            (7.0, 5.0),
            (5.0, 5.0),
            (7.0, 5.0),
            (10.0, 5.0),
            (10.0, 10.0),
            (0.0, 10.0),
        ];
        let mut poly = Poly {
            p3: vec![None; uv.len()],
            uv: uv.to_vec(),
        };
        run_on(&mut poly, &|(u, v)| [u, v]);
        assert_eq!(poly.uv.len(), poly.p3.len());
        let below: Vec<f64> = (poly.uv.iter().filter(|q| q.1 < 1.0).map(|q| q.0)).collect();
        assert!(below.windows(2).all(|w| w[1] > w[0]), "{below:?}");
        assert_eq!([below[0], below[below.len() - 1]], [0.0, 10.0]);
        assert_eq!(poly.uv[below.len()..], uv[8..]);
    }

    /// What is left of a cylinder below its cap by a cut that all but touches it there: no more
    /// than two chords wide, all in line in the parameters though not in space.
    #[test]
    fn a_sliver_all_in_line_in_its_parameters_closes_with_the_faces_across() {
        use crate::geom::Frame;
        use crate::topo::{CoEdge, Loop};
        let (r, half) = (10.0, 0.6_f64);
        let (up, x) = (Vec3::new(0.0, 0.0, 1.0), Vec3::new(1.0, 0.0, 0.0));
        let frame = Frame::new(Vec3::ZERO, up, x);
        let ends = [-half, half].map(|a| Vec3::new(r * a.cos(), r * a.sin(), 0.0));
        let far = ends[0].x;
        // (the cut: a plane through the chord that leans down to `deep` where it is widest)
        for deep in [1e-3, 1e-5] {
            let below: Vec<Vec3> = (0..=40)
                .map(|k| {
                    let a = half * (f64::from(k) / 20.0 - 1.0);
                    let out = r * a.cos();
                    Vec3::new(out, r * a.sin(), -deep * (out - far) / (r - far))
                })
                .collect();
            let circle = Curve::Circle { frame, radius: r };
            let rim = Arc::new(Edge::spanning(circle, ends[0], ends[1], -half, half));
            let lower = Curve::Polyline(Arc::new(below));
            let lower = Arc::new(Edge::spanning(lower, ends[0], ends[1], 0.0, 40.0));
            let (o, dir) = (ends[0], Vec3::new(0.0, 1.0, 0.0));
            let chord = Arc::new(Edge::new(Curve::Line { o, dir }, ends[0], ends[1], true));
            let face = |surface: Surface, same_sense: bool, by: [(&Arc<Edge>, bool); 2]| Face {
                surface,
                same_sense,
                loops: vec![Loop {
                    coedges: by
                        .map(|(edge, forward)| CoEdge {
                            edge: edge.clone(),
                            forward,
                        })
                        .to_vec(),
                }],
            };
            let side = Surface::Cylinder { frame, radius: r };
            let lean = Vec3::new(-deep, 0.0, -(r - far));
            let slope = Surface::Plane(Frame::new(ends[0], lean, dir));
            let part = Part {
                faces: vec![
                    face(side, true, [(&lower, true), (&rim, false)]),
                    face(Surface::Plane(frame), true, [(&rim, true), (&chord, false)]),
                    face(slope, true, [(&chord, true), (&lower, false)]),
                ],
                ..Default::default()
            };
            for deflection in [3.0, 1.0, 0.3, 0.03] {
                let p = TessParams {
                    deflection,
                    max_angle: 2.0,
                    refine: false,
                };
                let (mut mesh, _, rep) = tessellate_part_laid(&part, &p);
                assert_eq!(
                    rep.failed_faces, 0,
                    "{deep} {deflection}: {:?}",
                    rep.failures
                );
                mesh.weld(1e-9);
                assert!(mesh.is_watertight(), "{deep} deep, by {deflection}");
            }
        }
    }

    /// A border that runs to and fro over itself (it looks straight): the triangulation could go
    /// round in it for ever. The face is what lies inside, each part of it once.
    #[test]
    fn a_boundary_that_runs_back_over_itself_is_run_through_once() {
        use crate::geom::Frame;
        use crate::topo::{CoEdge, Loop};
        for (mut seed, aside) in (0..40u64).flat_map(|k| [(k, 7e-10), (k, 1e-12)]) {
            let mut noise = || {
                seed = seed.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1);
                (seed >> 40) as f64 / (1u64 << 24) as f64 - 0.5
            };
            let mut below: Vec<Vec3> = (1..86)
                .map(|k| {
                    let x = 10.8 * f64::from(k) / 86.0 + 0.3 * noise();
                    Vec3::new(x, aside * noise(), 0.0)
                })
                .collect();
            below.insert(0, Vec3::ZERO);
            below.push(Vec3::new(10.8, 0.0, 0.0));
            let (a, b) = (below[0], below[86]);
            let (c, d) = (Vec3::new(10.8, 65.0, 0.0), Vec3::new(0.0, 65.0, 0.0));
            let side = |p: Vec3, q: Vec3| {
                let dir = (q - p) / (q - p).length();
                Edge::new(Curve::Line { o: p, dir }, p, q, true)
            };
            let zigzag = Edge::spanning(Curve::Polyline(Arc::new(below)), a, b, 0.0, 86.0);
            let coedge = |edge: Edge| CoEdge {
                edge: Arc::new(edge),
                forward: true,
            };
            let around = [zigzag, side(b, c), side(c, d), side(d, a)];
            let frame = Frame::new(
                Vec3::ZERO,
                Vec3::new(0.0, 0.0, 1.0),
                Vec3::new(1.0, 0.0, 0.0),
            );
            let face = Face {
                surface: Surface::Plane(frame),
                same_sense: true,
                loops: vec![Loop {
                    coedges: around.map(coedge).to_vec(),
                }],
            };
            let mut part = Part::default();
            part.faces.push(face);
            let fine = TessParams {
                deflection: 1e-3,
                max_angle: 0.15,
                refine: true,
            };
            let (mesh, report) = tessellate_part(&part, &fine);
            assert_eq!(report.failures, []);
            let area = |k| {
                let [a, b, c] = mesh.triangle_vertices(k);
                0.5 * (b - a).cross(c - a).z
            };
            let areas: Vec<f64> = (0..mesh.triangles.len()).map(area).collect();
            assert!(areas.iter().all(|a| *a > -1e-9));
            assert!((areas.iter().sum::<f64>() - 10.8 * 65.0).abs() < 1e-6);
        }
    }
}
