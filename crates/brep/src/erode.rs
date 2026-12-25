//! Hollowing by erosion: the cavity of a shell is the part of the solid that lies at least the
//! wall thickness `t` away from its boundary (the open faces do not count as boundary there).
//!
//! Unlike the face-by-face offset in [`crate::shell`], this copes with any change of topology on
//! the way in: features thinner than twice the wall (ribs, blades) stay solid, faces whose offset
//! vanishes leave no trace, and the offsets of faces that were never neighbours meet along new
//! edges.
//!
//! The cavity boundary is the level set `distance = t` of the distance to the solid's boundary.
//! It is traced by marching tetrahedra on a sparse grid around it (distances measured on a fine
//! tessellation), every vertex is then moved exactly onto the offset of the boundary element it
//! lies nearest to (a face, a concave edge or a concave vertex), and every triangle is split
//! along the curves where that element changes. Each connected set of triangles with the same
//! element becomes a B-Rep face on that element's exact offset: the face surface moved in, a
//! pipe of radius `t` around the edge, a ball of radius `t` around the vertex.
#![allow(clippy::needless_range_loop)]

use crate::boolean::{rebuild_tagged, Along, Refine};
use crate::geom::{Curve, Frame, Surface};
use crate::shell::{Offsetable, ShellError};
use crate::tess::{tessellate_face_uv, tessellate_part, TessParams};
use crate::topo::{Edge, Face, Loop, Part};
use nurbix_nurbs::Vec3;
use rayon::prelude::*;
use std::collections::{HashMap, HashSet};
use std::sync::Arc;

/// Counters of the polygon splitting (for tracing): triple points found, triple points that
/// failed, centre splits, give-ups.
static SPLITS: [std::sync::atomic::AtomicUsize; 4] = [
    std::sync::atomic::AtomicUsize::new(0),
    std::sync::atomic::AtomicUsize::new(0),
    std::sync::atomic::AtomicUsize::new(0),
    std::sync::atomic::AtomicUsize::new(0),
];

/// Outcomes of placing chain points (tracing aid): no border, flat crossing, not settled, too
/// far, placed, dropped as a fold.
static PLACED: [std::sync::atomic::AtomicUsize; 6] = [
    std::sync::atomic::AtomicUsize::new(0),
    std::sync::atomic::AtomicUsize::new(0),
    std::sync::atomic::AtomicUsize::new(0),
    std::sync::atomic::AtomicUsize::new(0),
    std::sync::atomic::AtomicUsize::new(0),
    std::sync::atomic::AtomicUsize::new(0),
];

fn placed(k: usize) {
    PLACED[k].fetch_add(1, std::sync::atomic::Ordering::Relaxed);
}

/// Why points of three were not found (with the trace on): the system singular, the step past
/// the reach, the point found off one of the three.
static TRIPLE_MISS: [std::sync::atomic::AtomicUsize; 3] = [
    std::sync::atomic::AtomicUsize::new(0),
    std::sync::atomic::AtomicUsize::new(0),
    std::sync::atomic::AtomicUsize::new(0),
];

fn triple_miss(k: usize) {
    if trace_on() {
        TRIPLE_MISS[k].fetch_add(1, std::sync::atomic::Ordering::Relaxed);
    }
}

/// The pairs whose chain points did not settle or landed too far (with the trace on).
static CHAIN_MISS: std::sync::Mutex<Vec<(String, usize)>> = std::sync::Mutex::new(Vec::new());

fn chain_miss(ga: Gen, gb: Gen, smooth: bool) {
    if !trace_on() {
        return;
    }
    let k = |g: Gen| match g {
        Gen::Face(_) => 'F',
        Gen::Edge(_) => 'E',
        Gen::Vert(_) => 'V',
        Gen::Cap(_) => 'C',
    };
    let mut pair = [k(ga), k(gb)];
    pair.sort();
    let key = format!(
        "{}{}{}",
        pair[0],
        pair[1],
        if smooth { " neighbours" } else { " apart" }
    );
    if let Ok(mut m) = CHAIN_MISS.lock() {
        match m.iter_mut().find(|e| e.0 == key) {
            Some(e) => e.1 += 1,
            None => m.push((key, 1)),
        }
    }
}

fn trace_on() -> bool {
    std::env::var_os("NURBIX_ERODE_TRACE").is_some()
}

fn count(k: usize) {
    SPLITS[k].fetch_add(1, std::sync::atomic::Ordering::Relaxed);
}

/// Concave edges sharper than this dihedral angle (radians) get a pipe around them in the
/// cavity; flatter ones are treated as smooth (the offsets of their faces meet directly).
const PIPE_ANGLE: f64 = 0.05;
/// Grid cells per side of a block of the sparse grid.
const BLOCK: usize = 8;
/// Places where the exact cavity faces cannot be found (points of three elements, give-ups of
/// the splitting) from which an exact cavity is not attempted further: it would not close.
const HOPELESS: usize = 64;

fn comp(v: Vec3, k: usize) -> f64 {
    match k {
        0 => v.x,
        1 => v.y,
        _ => v.z,
    }
}

fn vmin(a: Vec3, b: Vec3) -> Vec3 {
    Vec3::new(a.x.min(b.x), a.y.min(b.y), a.z.min(b.z))
}

fn vmax(a: Vec3, b: Vec3) -> Vec3 {
    Vec3::new(a.x.max(b.x), a.y.max(b.y), a.z.max(b.z))
}

fn unit(v: Vec3) -> Vec3 {
    let l = v.length();
    if l > 0.0 {
        v / l
    } else {
        v
    }
}

fn ekey(a: u32, b: u32) -> (u32, u32) {
    if a < b {
        (a, b)
    } else {
        (b, a)
    }
}

/// The boundary element a point of the cavity boundary lies nearest to; its offset carries the
/// point. `Cap` is the part of an open face that the cavity cuts out.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
enum Gen {
    Face(u32),
    Edge(u32),
    Vert(u32),
    Cap(u32),
}

/// The B-Rep element a vertex of the tessellation lies on.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Feat {
    Face(u32),
    Edge(u32),
    Vert(u32),
}

/// Where on a triangle the closest point lies: inside, on edge `k` (from corner `k` to the next)
/// or at corner `k`.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Region {
    Inside,
    Edge(u8),
    Corner(u8),
}

#[derive(Clone, Copy, Debug)]
struct Hit {
    q: Vec3,
    d2: f64,
    tri: u32,
    region: Region,
}

/// Which triangles a closest-point query looks at.
#[derive(Clone, Copy, PartialEq)]
enum Among {
    All,
    /// Faces that push the cavity away (all but the open ones).
    Walls,
    /// The open faces only.
    Open,
    /// One face only.
    Face(u32),
}

/// A segment of a B-Rep edge between two walls, with the triangles of the two faces along it.
#[derive(Clone, Copy)]
struct Seam {
    e: u32,
    /// Index of the segment in the edge's polyline.
    k: u32,
    a: Vec3,
    b: Vec3,
    tri_a: u32,
    tri_b: u32,
}

#[derive(Clone, Copy)]
struct Node {
    lo: Vec3,
    hi: Vec3,
    /// Inner node: the two children; leaf: `order[a..a + b]`.
    a: u32,
    b: u32,
    leaf: bool,
}

/// Closest point of triangle `abc` to `p` (Ericson, Real-Time Collision Detection 5.1.5).
fn closest_on_triangle(p: Vec3, a: Vec3, b: Vec3, c: Vec3) -> (Vec3, Region) {
    let (ab, ac, ap) = (b - a, c - a, p - a);
    let (d1, d2) = (ab.dot(ap), ac.dot(ap));
    if d1 <= 0.0 && d2 <= 0.0 {
        return (a, Region::Corner(0));
    }
    let bp = p - b;
    let (d3, d4) = (ab.dot(bp), ac.dot(bp));
    if d3 >= 0.0 && d4 <= d3 {
        return (b, Region::Corner(1));
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let v = d1 / (d1 - d3);
        return (a + ab * v, Region::Edge(0));
    }
    let cp = p - c;
    let (d5, d6) = (ab.dot(cp), ac.dot(cp));
    if d6 >= 0.0 && d5 <= d6 {
        return (c, Region::Corner(2));
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let w = d2 / (d2 - d6);
        return (a + ac * w, Region::Edge(2));
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return (b + (c - b) * w, Region::Edge(1));
    }
    let denom = 1.0 / (va + vb + vc);
    let (v, w) = (vb * denom, vc * denom);
    (a + ab * v + ac * w, Region::Inside)
}

fn box_d2(p: Vec3, lo: Vec3, hi: Vec3) -> f64 {
    let mut d = 0.0;
    for k in 0..3 {
        let (x, l, h) = (comp(p, k), comp(lo, k), comp(hi, k));
        let e = if x < l {
            l - x
        } else if x > h {
            x - h
        } else {
            0.0
        };
        d += e * e;
    }
    d
}

/// Branch-and-bound over a BVH: `visit(item, best)` measures an item and returns its squared
/// distance when that beats `best` (keeping whatever else it needs itself).
fn bvh_search(
    nodes: &[Node],
    order: &[u32],
    p: Vec3,
    mut visit: impl FnMut(u32, f64) -> Option<f64>,
) {
    let mut best = f64::INFINITY;
    let mut stack = [0u32; 96];
    let mut top = 1;
    while top > 0 {
        top -= 1;
        let node = nodes[stack[top] as usize];
        if box_d2(p, node.lo, node.hi) >= best {
            continue;
        }
        if node.leaf {
            for &i in &order[node.a as usize..(node.a + node.b) as usize] {
                if let Some(d2) = visit(i, best) {
                    best = d2;
                }
            }
        } else {
            let (l, r) = (nodes[node.a as usize], nodes[node.b as usize]);
            let (dl, dr) = (box_d2(p, l.lo, l.hi), box_d2(p, r.lo, r.hi));
            if top + 2 > stack.len() {
                continue;
            }
            if dl < dr {
                stack[top] = node.b;
                stack[top + 1] = node.a;
            } else {
                stack[top] = node.a;
                stack[top + 1] = node.b;
            }
            top += 2;
        }
    }
}

/// Every item of a BVH whose box comes within `sqrt(r2)` of `p`.
fn bvh_within(nodes: &[Node], order: &[u32], p: Vec3, r2: f64, mut visit: impl FnMut(u32)) {
    let mut stack = [0u32; 96];
    let mut top = 1;
    while top > 0 {
        top -= 1;
        let node = nodes[stack[top] as usize];
        if box_d2(p, node.lo, node.hi) > r2 {
            continue;
        }
        if node.leaf {
            for &i in &order[node.a as usize..(node.a + node.b) as usize] {
                visit(i);
            }
        } else if top + 2 <= stack.len() {
            stack[top] = node.a;
            stack[top + 1] = node.b;
            top += 2;
        }
    }
}

/// Closest point on a polyline.
fn closest_on_polyline(pts: &[Vec3], p: Vec3) -> Vec3 {
    let mut best = (f64::MAX, pts.first().copied().unwrap_or(p));
    for w in pts.windows(2) {
        let d = w[1] - w[0];
        let l2 = d.dot(d);
        let u = if l2 > 0.0 {
            ((p - w[0]).dot(d) / l2).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let q = w[0] + d * u;
        let dist = (p - q).length();
        if dist < best.0 {
            best = (dist, q);
        }
    }
    best.1
}

/// Solution of the 3 × 3 system with rows `m` and right-hand side `r` (Cramer's rule).
fn solve3(m: [Vec3; 3], r: [f64; 3]) -> Option<Vec3> {
    let det = m[0].dot(m[1].cross(m[2]));
    if det.abs() < 1e-14 {
        return None;
    }
    // columns of the inverse are the cross products of the rows
    let (c0, c1, c2) = (m[1].cross(m[2]), m[2].cross(m[0]), m[0].cross(m[1]));
    Some((c0 * r[0] + c1 * r[1] + c2 * r[2]) / det)
}

/// The distance field of a solid: closest-point queries on its welded, face-tagged
/// tessellation, with every tessellation feature traced back to the B-Rep element it lies on.
struct Field<'a> {
    part: &'a Part,
    t: f64,
    diag: f64,
    /// Grid spacing of the level-set extraction.
    h: f64,
    /// Chord error of the tessellation.
    defl: f64,
    /// Parameter box of every face (from its tessellation).
    uv_box: Vec<((f64, f64), (f64, f64))>,
    /// Pairs of faces that share an edge (smaller face first).
    adjacent: HashSet<(u32, u32)>,
    /// The adjacent pairs that meet tangentially all along their edges (a fillet and its
    /// faces, two pieces of one smooth surface): their offsets touch along the offset of the
    /// edge instead of crossing.
    smooth: HashSet<(u32, u32)>,
    /// How far the solid's edges stray from their faces (the model's own accuracy: a few
    /// hundredths in some exports): the equations of elements that meet agree no better.
    slack: f64,
    /// The pipe edges between two faces.
    pair_pipes: HashMap<(u32, u32), Vec<u32>>,
    verts: Vec<Vec3>,
    tris: Vec<[u32; 3]>,
    tags: Vec<u32>,
    /// Surface parameters of every triangle corner (on its face).
    tri_uv: Vec<[(f64, f64); 3]>,
    /// Faces on free-form surfaces (closest points by Newton from the tessellation).
    free: Vec<bool>,
    /// Finite-difference steps in the parameters of every face.
    uv_step: Vec<(f64, f64)>,
    normals: Vec<Vec3>,
    vert_normals: Vec<Vec3>,
    edge_tris: HashMap<(u32, u32), [u32; 2]>,
    vert_tris: Vec<Vec<u32>>,
    vert_feat: Vec<Feat>,
    /// Tessellation edges between two faces → the B-Rep edge they lie on.
    edge_feat: HashMap<(u32, u32), u32>,
    nodes: Vec<Node>,
    order: Vec<u32>,
    seams: Vec<Seam>,
    seam_nodes: Vec<Node>,
    seam_order: Vec<u32>,
    edges: Vec<Arc<Edge>>,
    edge_faces: Vec<Vec<u32>>,
    edge_lines: Vec<Vec<Vec3>>,
    /// Curve parameters of the polyline points of free-form edges.
    edge_params: Vec<Vec<f64>>,
    brep_verts: Vec<Vec3>,
    /// Concave edges that get a pipe in the cavity.
    pipe: Vec<bool>,
    /// Vertices with a pipe edge: the cavity may have a ball around them.
    ball: Vec<bool>,
    /// Vertices where two pipe edges run on smoothly into each other (the floor of a slot
    /// where its straight side meets its round end): the pipes join along a common circle, the
    /// vertex has no ball, and a point nearest to it lies on either pipe. The two edges.
    joint: HashMap<u32, [u32; 2]>,
    offs: Vec<Offsetable>,
    /// Faces that keep the cavity away (all but the open ones).
    wall: Vec<bool>,
    has_open: bool,
    /// How far the cavity reaches past the open faces, out of the solid (0: not at all).
    beyond: f64,
}

impl<'a> Field<'a> {
    fn new(part: &'a Part, t: f64, open: &[usize]) -> Result<Field<'a>, ShellError> {
        let diag = part
            .bounds()
            .map_or(1.0, |(lo, hi)| (hi - lo).length().max(1e-9));
        let defl = (t / 8.0).clamp(diag * 5e-5, diag * 5e-4);
        let coarse = TessParams {
            deflection: defl,
            max_angle: 0.15,
            refine: false,
        };
        let fine = TessParams {
            refine: true,
            ..coarse
        };
        // every face with the parameters of its vertices, then welded into one closed mesh.
        // Distances are measured on these triangles: a face whose coarse triangles stray from
        // it (a wide one across a cylinder with a hole in it stands well inside the solid) is
        // tessellated again, refined
        type FaceMesh = Result<(nurbix_mesh::TriMesh, Vec<(f64, f64)>), &'static str>;
        let pieces: Vec<FaceMesh> = part
            .faces
            .par_iter()
            .map(|f| {
                nurbix_nurbs::work::catch(|| {
                    let piece = tessellate_face_uv(f, &coarse)?;
                    if strays(f, &piece, 3.0 * defl) {
                        tessellate_face_uv(f, &fine)
                    } else {
                        Ok(piece)
                    }
                })
                .unwrap_or(Err("triangulation failed"))
            })
            .collect();
        let tol = diag * 1e-7;
        let cell = |v: Vec3| {
            (
                (v.x / tol).floor() as i64,
                (v.y / tol).floor() as i64,
                (v.z / tol).floor() as i64,
            )
        };
        let mut grid: HashMap<(i64, i64, i64), Vec<u32>> = HashMap::new();
        let mut verts: Vec<Vec3> = Vec::new();
        // triangle, face, parameters of the corners
        type Raw = ([u32; 3], u32, [(f64, f64); 3]);
        let mut raw: Vec<Raw> = Vec::new();
        for (fi, piece) in pieces.into_iter().enumerate() {
            let (m, uvs) = piece.map_err(|_| ShellError::NotConvexPlanar)?;
            let ids: Vec<u32> = m
                .vertices
                .iter()
                .map(|&v| {
                    let (cx, cy, cz) = cell(v);
                    for dx in -1..=1 {
                        for dy in -1..=1 {
                            for dz in -1..=1 {
                                if let Some(list) = grid.get(&(cx + dx, cy + dy, cz + dz)) {
                                    if let Some(&i) =
                                        list.iter().find(|&&i| verts[i as usize].distance(v) <= tol)
                                    {
                                        return i;
                                    }
                                }
                            }
                        }
                    }
                    verts.push(v);
                    let i = (verts.len() - 1) as u32;
                    grid.entry((cx, cy, cz)).or_default().push(i);
                    i
                })
                .collect();
            for t3 in &m.triangles {
                let n = t3.map(|i| ids[i as usize]);
                if n[0] != n[1] && n[1] != n[2] && n[0] != n[2] {
                    raw.push((n, fi as u32, t3.map(|i| uvs[i as usize])));
                }
            }
        }
        {
            let mut uses: HashMap<(u32, u32), i32> = HashMap::new();
            for (t3, _, _) in &raw {
                for k in 0..3 {
                    let (a, b) = (t3[k], t3[(k + 1) % 3]);
                    *uses.entry(ekey(a, b)).or_default() += if a < b { 1 } else { -1 };
                }
            }
            // closed and consistently oriented: every edge used once each way
            if uses.values().any(|&c| c != 0) {
                return Err(ShellError::NotConvexPlanar);
            }
        }
        let offs: Vec<Offsetable> = part
            .faces
            .iter()
            .map(|f| Offsetable::of(f).ok_or(ShellError::NotConvexPlanar))
            .collect::<Result<_, _>>()?;
        let wall: Vec<bool> = (0..part.faces.len()).map(|f| !open.contains(&f)).collect();

        // triangles with an area (slivers carry no distance information)
        let mut tris = Vec::new();
        let mut ttags = Vec::new();
        let mut tri_uv = Vec::new();
        let mut normals = Vec::new();
        for (t3, tag, uv) in raw {
            let [a, b, c] = t3.map(|i| verts[i as usize]);
            let n = (b - a).cross(c - a);
            if n.length() > 1e-14 * diag * diag {
                tris.push(t3);
                ttags.push(tag);
                tri_uv.push(uv);
                normals.push(unit(n));
            }
        }
        let free: Vec<bool> = part
            .faces
            .iter()
            .map(|f| {
                !matches!(
                    f.surface,
                    Surface::Plane(_)
                        | Surface::Cylinder { .. }
                        | Surface::Cone { .. }
                        | Surface::Sphere { .. }
                        | Surface::Torus { .. }
                )
            })
            .collect();
        let mut uv_lo = vec![(f64::MAX, f64::MAX); part.faces.len()];
        let mut uv_hi = vec![(f64::MIN, f64::MIN); part.faces.len()];
        for (uv, &f) in tri_uv.iter().zip(&ttags) {
            for &(u, v) in uv {
                let (lo, hi) = (&mut uv_lo[f as usize], &mut uv_hi[f as usize]);
                *lo = (lo.0.min(u), lo.1.min(v));
                *hi = (hi.0.max(u), hi.1.max(v));
            }
        }
        let uv_step: Vec<(f64, f64)> = uv_lo
            .iter()
            .zip(&uv_hi)
            .map(|(lo, hi)| {
                (
                    1e-6 * (hi.0 - lo.0).abs().clamp(1e-9, 1e9),
                    1e-6 * (hi.1 - lo.1).abs().clamp(1e-9, 1e9),
                )
            })
            .collect();
        let mut edge_tris: HashMap<(u32, u32), [u32; 2]> = HashMap::new();
        let mut edge_count: HashMap<(u32, u32), u32> = HashMap::new();
        let mut vert_tris: Vec<Vec<u32>> = vec![Vec::new(); verts.len()];
        let mut vert_normals = vec![Vec3::ZERO; verts.len()];
        for (ti, t3) in tris.iter().enumerate() {
            for k in 0..3 {
                let (a, b) = (t3[k], t3[(k + 1) % 3]);
                let key = ekey(a, b);
                let c = edge_count.entry(key).or_default();
                match *c {
                    0 => {
                        edge_tris.insert(key, [ti as u32, ti as u32]);
                    }
                    1 => {
                        if let Some(e) = edge_tris.get_mut(&key) {
                            e[1] = ti as u32;
                        }
                    }
                    _ => {}
                }
                *c += 1;
                vert_tris[t3[k] as usize].push(ti as u32);
                // angle-weighted pseudo-normal
                let p = verts[t3[k] as usize];
                let (u, w) = (
                    unit(verts[t3[(k + 1) % 3] as usize] - p),
                    unit(verts[t3[(k + 2) % 3] as usize] - p),
                );
                let ang = u.dot(w).clamp(-1.0, 1.0).acos();
                vert_normals[t3[k] as usize] += normals[ti] * ang;
            }
        }

        // B-Rep edges, their faces and vertices
        let edges = part.edges();
        let index: HashMap<*const Edge, usize> = edges
            .iter()
            .enumerate()
            .map(|(i, e)| (Arc::as_ptr(e), i))
            .collect();
        let mut edge_faces: Vec<Vec<u32>> = vec![Vec::new(); edges.len()];
        for (fi, f) in part.faces.iter().enumerate() {
            for l in &f.loops {
                for ce in &l.coedges {
                    let e = index[&Arc::as_ptr(&ce.edge)];
                    if !edge_faces[e].contains(&(fi as u32)) {
                        edge_faces[e].push(fi as u32);
                    }
                }
            }
        }
        let edge_lines: Vec<Vec<Vec3>> = edges.iter().map(|e| e.polyline(defl)).collect();
        let edge_params: Vec<Vec<f64>> = edges
            .iter()
            .zip(&edge_lines)
            .map(|(e, line)| match &e.curve {
                Curve::Nurbs(_) => line.iter().map(|&p| e.curve.inverse(p)).collect(),
                _ => Vec::new(),
            })
            .collect();
        let vtol = diag * 1e-6;
        let mut brep_verts: Vec<Vec3> = Vec::new();
        let mut vid = |p: Vec3| -> u32 {
            if let Some(i) = brep_verts.iter().position(|q| (*q - p).length() <= vtol) {
                return i as u32;
            }
            brep_verts.push(p);
            (brep_verts.len() - 1) as u32
        };
        let edge_verts: Vec<[u32; 2]> = edges.iter().map(|e| [vid(e.start), vid(e.end)]).collect();
        let mut pair_edges: HashMap<(u32, u32), Vec<u32>> = HashMap::new();
        for (e, fs) in edge_faces.iter().enumerate() {
            if let [a, b] = fs[..] {
                pair_edges.entry(ekey(a, b)).or_default().push(e as u32);
            }
        }
        let nearest_edge = |a: u32, b: u32, p: Vec3| -> Option<u32> {
            pair_edges
                .get(&ekey(a, b))?
                .iter()
                .copied()
                .min_by(|&x, &y| {
                    let dx = (closest_on_polyline(&edge_lines[x as usize], p) - p).length();
                    let dy = (closest_on_polyline(&edge_lines[y as usize], p) - p).length();
                    dx.total_cmp(&dy)
                })
        };
        // B-Rep element of every tessellation vertex
        let vert_feat: Vec<Feat> = (0..verts.len())
            .map(|w| {
                let mut ts: Vec<u32> = vert_tris[w].iter().map(|&t| ttags[t as usize]).collect();
                ts.sort_unstable();
                ts.dedup();
                match ts[..] {
                    [] => Feat::Face(0),
                    [f] => Feat::Face(f),
                    [a, b] => nearest_edge(a, b, verts[w]).map_or(Feat::Face(a), Feat::Edge),
                    _ => {
                        let p = verts[w];
                        let best = brep_verts
                            .iter()
                            .enumerate()
                            .min_by(|x, y| (*x.1 - p).length().total_cmp(&(*y.1 - p).length()));
                        match best {
                            Some((i, q)) if (*q - p).length() <= 1e-4 * diag => {
                                Feat::Vert(i as u32)
                            }
                            _ => Feat::Face(ts[0]),
                        }
                    }
                }
            })
            .collect();
        // tessellation edges between two faces: their B-Rep edge, and whether it is concave
        let mut edge_feat: HashMap<(u32, u32), u32> = HashMap::new();
        let mut concave_len = vec![0.0; edges.len()];
        let mut total_len = vec![0.0; edges.len()];
        for (key, &[x, y]) in &edge_tris {
            let (tx, ty) = (ttags[x as usize], ttags[y as usize]);
            if tx == ty || x == y {
                continue;
            }
            let (a, b) = *key;
            let mid = (verts[a as usize] + verts[b as usize]) * 0.5;
            let e = match (vert_feat[a as usize], vert_feat[b as usize]) {
                (Feat::Edge(e), _) | (_, Feat::Edge(e)) => Some(e),
                _ => nearest_edge(tx, ty, mid),
            };
            let Some(e) = e else { continue };
            edge_feat.insert(*key, e);
            if !(wall[tx as usize] && wall[ty as usize]) {
                continue;
            }
            // orient a → b as triangle x runs it
            let t3 = tris[x as usize];
            let forward = (0..3).any(|k| t3[k] == a && t3[(k + 1) % 3] == b);
            let along = if forward {
                verts[b as usize] - verts[a as usize]
            } else {
                verts[a as usize] - verts[b as usize]
            };
            // the true normals of the two faces there (the tessellation's own are off by the
            // chord angle, which makes every edge of a curved surface look like a corner)
            let exact = |tri: u32| {
                let t3 = tris[tri as usize];
                let [pa, pb, pc] = t3.map(|i| verts[i as usize]);
                let (v0, v1, v2) = (pb - pa, pc - pa, mid - pa);
                let (d00, d01, d11) = (v0.dot(v0), v0.dot(v1), v1.dot(v1));
                let (d20, d21) = (v2.dot(v0), v2.dot(v1));
                let den = d00 * d11 - d01 * d01;
                let (l1, l2) = if den.abs() > 0.0 {
                    ((d11 * d20 - d01 * d21) / den, (d00 * d21 - d01 * d20) / den)
                } else {
                    (0.0, 0.0)
                };
                let uv = tri_uv[tri as usize];
                let l0 = 1.0 - l1 - l2;
                let (u, v) = (
                    uv[0].0 * l0 + uv[1].0 * l1 + uv[2].0 * l2,
                    uv[0].1 * l0 + uv[1].1 * l1 + uv[2].1 * l2,
                );
                let face = &part.faces[ttags[tri as usize] as usize];
                let n = face.surface.normal(u, v) * if face.same_sense { 1.0 } else { -1.0 };
                // a degenerate normal (a pole) falls back on the triangle's
                if n.length() > 0.5 {
                    unit(n)
                } else {
                    normals[tri as usize]
                }
            };
            let (n1, n2) = (exact(x), exact(y));
            let concave = n1.cross(n2).dot(along) < 0.0;
            let angle = n1.dot(n2).clamp(-1.0, 1.0).acos();
            let len = along.length();
            total_len[e as usize] += len;
            if concave && angle > PIPE_ANGLE {
                concave_len[e as usize] += len;
            }
        }
        let pipe: Vec<bool> = (0..edges.len())
            .map(|e| total_len[e] > 0.0 && concave_len[e] > 0.5 * total_len[e])
            .collect();
        let mut ball = vec![false; brep_verts.len()];
        let mut pipes_at: Vec<Vec<(u32, Vec3)>> = vec![Vec::new(); brep_verts.len()];
        for (e, ends) in edge_verts.iter().enumerate() {
            if pipe[e] {
                let (ts, te) = edges[e].end_tangents();
                for (&v, away) in ends.iter().zip([ts, -te]) {
                    ball[v as usize] = true;
                    pipes_at[v as usize].push((e as u32, away));
                }
            }
        }
        // two pipe edges running on into each other within two degrees: no corner there
        let smooth = 2f64.to_radians().cos();
        let mut joint: HashMap<u32, [u32; 2]> = HashMap::new();
        for (v, at) in pipes_at.iter().enumerate() {
            if let [(e1, a1), (e2, a2)] = at[..] {
                if e1 != e2 && a1.dot(a2) < -smooth {
                    ball[v] = false;
                    joint.insert(v as u32, [e1, e2]);
                }
            }
        }

        // the B-Rep edges between two walls, segment by segment, with the triangles on either
        // side: which face a point near such an edge belongs to is decided on the edge itself
        // (near a smooth seam the tessellation alone is too coarse to tell)
        let find_vertex = |p: Vec3| -> Option<u32> {
            let (cx, cy, cz) = cell(p);
            for dx in -1..=1 {
                for dy in -1..=1 {
                    for dz in -1..=1 {
                        if let Some(list) = grid.get(&(cx + dx, cy + dy, cz + dz)) {
                            if let Some(&i) =
                                list.iter().find(|&&i| verts[i as usize].distance(p) <= tol)
                            {
                                return Some(i);
                            }
                        }
                    }
                }
            }
            None
        };
        let mut seams: Vec<Seam> = Vec::new();
        for (e, fs) in edge_faces.iter().enumerate() {
            let [fa, fb] = fs[..] else { continue };
            if fa == fb || !wall[fa as usize] || !wall[fb as usize] {
                continue;
            }
            let line = &edge_lines[e];
            let ids: Vec<Option<u32>> = line.iter().map(|&p| find_vertex(p)).collect();
            for k in 0..line.len().saturating_sub(1) {
                let (Some(a), Some(b)) = (ids[k], ids[k + 1]) else {
                    continue;
                };
                let Some(&[x, y]) = edge_tris.get(&ekey(a, b)) else {
                    continue;
                };
                let (tx, ty) = (ttags[x as usize], ttags[y as usize]);
                let (tri_a, tri_b) = if tx == fa && ty == fb {
                    (x, y)
                } else if tx == fb && ty == fa {
                    (y, x)
                } else {
                    continue;
                };
                seams.push(Seam {
                    e: e as u32,
                    k: k as u32,
                    a: verts[a as usize],
                    b: verts[b as usize],
                    tri_a,
                    tri_b,
                });
            }
        }
        let seam_boxes: Vec<(Vec3, Vec3)> = seams
            .iter()
            .map(|s| (vmin(s.a, s.b), vmax(s.a, s.b)))
            .collect();
        let (seam_nodes, seam_order) = build_bvh(&seam_boxes);
        let tri_boxes: Vec<(Vec3, Vec3)> = tris
            .iter()
            .map(|t3| {
                let [a, b, c] = t3.map(|i| verts[i as usize]);
                (vmin(vmin(a, b), c), vmax(vmax(a, b), c))
            })
            .collect();
        let (nodes, order) = build_bvh(&tri_boxes);
        let h = (0.5 * t).clamp(diag / 400.0, diag / 80.0);
        let uv_box: Vec<((f64, f64), (f64, f64))> =
            uv_lo.iter().zip(&uv_hi).map(|(l, h)| (*l, *h)).collect();
        let adjacent: HashSet<(u32, u32)> = seams
            .iter()
            .map(|s| ekey(ttags[s.tri_a as usize], ttags[s.tri_b as usize]))
            .collect();
        let mut pair_pipes: HashMap<(u32, u32), Vec<u32>> = HashMap::new();
        for (e, fs) in edge_faces.iter().enumerate() {
            if let (&[a, b], true) = (&fs[..], pipe[e]) {
                pair_pipes.entry(ekey(a, b)).or_default().push(e as u32);
            }
        }
        let mut field = Field {
            part,
            t,
            diag,
            h,
            defl,
            uv_box,
            adjacent,
            pair_pipes,
            verts,
            tris,
            tags: ttags,
            tri_uv,
            free,
            uv_step,
            normals,
            vert_normals,
            edge_tris,
            vert_tris,
            vert_feat,
            edge_feat,
            nodes,
            order,
            seams,
            seam_nodes,
            seam_order,
            edges,
            edge_faces,
            edge_lines,
            edge_params,
            brep_verts,
            pipe,
            ball,
            joint,
            offs,
            wall,
            has_open: !open.is_empty(),
            beyond: 0.0,
            smooth: HashSet::new(),
            slack: 0.0,
        };
        field.smooth = field.smooth_pairs();
        field.slack = field.model_slack();
        if std::env::var_os("NURBIX_ERODE_TRACE").is_some() {
            eprintln!(
                "erode:   model slack {:.2e}, {} smooth pairs, {} smooth pipe joints",
                field.slack,
                field.smooth.len(),
                field.joint.len()
            );
        }
        Ok(field)
    }

    /// The largest distance of the edges' sample points from the surfaces of their faces.
    fn model_slack(&self) -> f64 {
        (0..self.edges.len())
            .into_par_iter()
            .map(|e| {
                let mut worst: f64 = 0.0;
                for &f in &self.edge_faces[e] {
                    let s = &self.part.faces[f as usize].surface;
                    let mut hint = None;
                    for q in &self.edge_lines[e] {
                        let (u, v) = s.inverse(*q, hint);
                        hint = Some((u, v));
                        worst = worst.max((s.point(u, v) - *q).length());
                    }
                }
                worst
            })
            .reduce(|| 0.0, f64::max)
    }

    /// The adjacent face pairs whose exact normals agree within two degrees at the middle of
    /// every seam segment between them.
    fn smooth_pairs(&self) -> HashSet<(u32, u32)> {
        let limit = 2f64.to_radians().cos();
        let mut worst: HashMap<(u32, u32), f64> = HashMap::new();
        let found: Vec<((u32, u32), f64)> = self
            .seams
            .par_iter()
            .map(|sm| {
                let (fa, fb) = (self.tags[sm.tri_a as usize], self.tags[sm.tri_b as usize]);
                let c = (sm.a + sm.b) * 0.5;
                let na = self.face_normal(fa, c, sm.tri_a);
                let nb = self.face_normal(fb, c, sm.tri_b);
                (ekey(fa, fb), na.dot(nb))
            })
            .collect();
        for (k, d) in found {
            let w = worst.entry(k).or_insert(1.0);
            *w = w.min(d);
        }
        worst
            .into_iter()
            .filter(|&((a, b), d)| a != b && d > limit)
            .map(|(k, _)| k)
            .collect()
    }

    fn nearest(&self, p: Vec3, among: Among) -> Hit {
        nurbix_nurbs::work::checkpoint();
        let mut best = Hit {
            q: p,
            d2: f64::INFINITY,
            tri: u32::MAX,
            region: Region::Inside,
        };
        bvh_search(&self.nodes, &self.order, p, |ti, limit| {
            let wall = self.wall[self.tags[ti as usize] as usize];
            let skip = match among {
                Among::All => false,
                Among::Walls => !wall,
                Among::Open => wall,
                Among::Face(f) => self.tags[ti as usize] != f,
            };
            if skip {
                return None;
            }
            let [a, b, c] = self.tris[ti as usize].map(|i| self.verts[i as usize]);
            let (q, region) = closest_on_triangle(p, a, b, c);
            let d2 = (p - q).dot(p - q);
            (d2 < limit).then(|| {
                best = Hit {
                    q,
                    d2,
                    tri: ti,
                    region,
                };
                d2
            })
        });
        best
    }

    fn pseudo_normal(&self, h: &Hit) -> Vec3 {
        let t3 = self.tris[h.tri as usize];
        match h.region {
            Region::Inside => self.normals[h.tri as usize],
            Region::Edge(k) => {
                let (a, b) = (t3[k as usize], t3[(k as usize + 1) % 3]);
                match self.edge_tris.get(&ekey(a, b)) {
                    Some(&[x, y]) => self.normals[x as usize] + self.normals[y as usize],
                    None => self.normals[h.tri as usize],
                }
            }
            Region::Corner(k) => self.vert_normals[t3[k as usize] as usize],
        }
    }

    /// Whether `p` lies inside the solid, from its closest point `h` on the tessellation: by the
    /// angle-weighted pseudo-normal there, or, where that is ill-conditioned (a knife edge whose
    /// two faces almost face each other), by the parity of crossings along three rays.
    fn inside(&self, p: Vec3, h: &Hit) -> bool {
        let n = self.pseudo_normal(h);
        let size = match h.region {
            Region::Inside => 1.0,
            Region::Edge(_) => 2.0,
            Region::Corner(_) => std::f64::consts::TAU,
        };
        // directions aligned with nothing (a ray through an edge or vertex counts twice)
        let dirs = [
            Vec3::new(0.387100849687298, 0.813401785418879, 0.434200953072138),
            Vec3::new(-0.721352159253630, 0.238117217687910, 0.650347025041780),
            Vec3::new(0.193684290904221, -0.571753626943902, 0.797235338863891),
        ];
        let ray = |k: usize| self.crossings(p, dirs[k]) % 2 == 1;
        // a well-conditioned normal confirmed by one ray settles it; otherwise three rays vote
        if n.length() > 0.2 * size {
            let by_normal = (p - h.q).dot(n) <= 0.0;
            let first = ray(0);
            if first == by_normal {
                return by_normal;
            }
            return [first, ray(1), ray(2)].iter().filter(|&&x| x).count() >= 2;
        }
        (0..3).filter(|&k| ray(k)).count() >= 2
    }

    /// Number of triangles the ray from `p` along `d` (unit) crosses.
    fn crossings(&self, o: Vec3, d: Vec3) -> usize {
        let inv = Vec3::new(1.0 / d.x, 1.0 / d.y, 1.0 / d.z);
        let mut count = 0;
        let mut stack = [0u32; 96];
        let mut top = 1;
        while top > 0 {
            top -= 1;
            let node = self.nodes[stack[top] as usize];
            let mut t0: f64 = 0.0;
            let mut t1 = f64::INFINITY;
            let mut hit = true;
            for k in 0..3 {
                let (a, b) = (
                    (comp(node.lo, k) - comp(o, k)) * comp(inv, k),
                    (comp(node.hi, k) - comp(o, k)) * comp(inv, k),
                );
                let (a, b) = if a <= b { (a, b) } else { (b, a) };
                t0 = if a > t0 { a } else { t0 };
                t1 = if b < t1 { b } else { t1 };
                if t0 > t1 {
                    hit = false;
                    break;
                }
            }
            if !hit {
                continue;
            }
            if node.leaf {
                for &ti in &self.order[node.a as usize..(node.a + node.b) as usize] {
                    let [a, b, c] = self.tris[ti as usize].map(|i| self.verts[i as usize]);
                    let (e1, e2) = (b - a, c - a);
                    let pv = d.cross(e2);
                    let det = e1.dot(pv);
                    if det.abs() < 1e-300 {
                        continue;
                    }
                    let inv_det = 1.0 / det;
                    let tv = o - a;
                    let u = tv.dot(pv) * inv_det;
                    if !(0.0..=1.0).contains(&u) {
                        continue;
                    }
                    let qv = tv.cross(e1);
                    let v = d.dot(qv) * inv_det;
                    if v < 0.0 || u + v > 1.0 {
                        continue;
                    }
                    if e2.dot(qv) * inv_det > 0.0 {
                        count += 1;
                    }
                }
            } else if top + 2 <= stack.len() {
                stack[top] = node.a;
                stack[top + 1] = node.b;
                top += 2;
            }
        }
        count
    }

    /// The level-set function: distance to the walls minus `t` inside the solid (positive in
    /// the cavity), minus the distance minus `t` outside.
    fn phi(&self, p: Vec3) -> f64 {
        let h = self.nearest(p, Among::All);
        let d = h.d2.sqrt();
        if h.tri == u32::MAX {
            return -self.t;
        }
        if !self.inside(p, &h) {
            // past an open face the cavity may go on a little, closing `beyond` out
            if self.beyond > 0.0
                && d < self.beyond
                && !self.wall[self.tags[h.tri as usize] as usize]
            {
                let walls = self.nearest(p, Among::Walls).d2.sqrt();
                return (walls - self.t).min(self.beyond - d);
            }
            return -d - self.t;
        }
        if !self.has_open {
            return d - self.t;
        }
        self.nearest(p, Among::Walls).d2.sqrt() - self.t
    }

    /// [`Field::phi`] at a corner of the grid, where cavity thinner than the grid is closed: a
    /// sliver whose two sides lie closer than the spacing (inside a blade just thicker than two
    /// walls, say) cannot be traced, so the solid stays solid there (the wall only gets thicker).
    fn phi_grid(&self, p: Vec3) -> f64 {
        let v = self.phi(p);
        if v <= 0.0 || v >= self.h {
            return v;
        }
        let near = self.nearest(p, Among::Walls);
        let d = near.d2.sqrt();
        if near.tri == u32::MAX || d <= 0.0 {
            return v;
        }
        // across the cavity: from the nearest wall point through `p` to the other side. Where
        // the cavity is thinner than a cell between walls that face each other it closes (a
        // wedge between walls at an open angle ends in a sharp edge of the cavity instead); the
        // value falls smoothly with the thickness so that the closing runs along a smooth line,
        // not cell by cell
        let u = (p - near.q) / d;
        let room = 2.0 * self.t + 3.0 * self.h - d;
        match self.ray_hit(p, u, room) {
            Some((hit, tri)) => {
                // how squarely the wall across faces this one: closed fully from 30° down,
                // not at all from 45° up, in between partly (a sharp cut-off would let the
                // closing jump from cell to cell along a curved wall)
                let facing = self.normals[tri as usize].dot(u);
                let w = ((facing - 0.7) / (0.87 - 0.7)).clamp(0.0, 1.0);
                let w = w * w * (3.0 - 2.0 * w);
                let closed = v.min(0.5 * (v + hit - self.t - self.h));
                v + w * (closed - v)
            }
            None => v,
        }
    }

    /// The vertices of a level-set mesh off the level set (on the closing of parts thinner than
    /// a cell, which no wall fixes) moved a few times to the middle of their neighbours: the
    /// grid leaves that closing in steps.
    fn smooth_closing(&self, points: &mut [Vec3], tris: &[[u32; 3]]) {
        let off: Vec<bool> = points
            .par_iter()
            .map(|&p| self.phi(p) > 0.05 * self.h)
            .collect();
        let mut next: Vec<Vec<u32>> = vec![Vec::new(); points.len()];
        for t in tris {
            for k in 0..3 {
                let (a, b) = (t[k], t[(k + 1) % 3]);
                if off[a as usize] && !next[a as usize].contains(&b) {
                    next[a as usize].push(b);
                }
                if off[b as usize] && !next[b as usize].contains(&a) {
                    next[b as usize].push(a);
                }
            }
        }
        for _ in 0..8 {
            let moved: Vec<(usize, Vec3)> = (0..points.len())
                .into_par_iter()
                .filter(|&i| off[i] && !next[i].is_empty())
                .map(|i| {
                    let c = next[i]
                        .iter()
                        .fold(Vec3::ZERO, |a, &j| a + points[j as usize])
                        / next[i].len() as f64;
                    (i, (points[i] + c) * 0.5)
                })
                .collect();
            for (i, p) in moved {
                points[i] = p;
            }
        }
        // then the whole surface a little (Taubin: a step in, a slightly longer one out, so it
        // keeps its size): the grid's steps along thin wedges go, the shape stays
        let mut all: Vec<Vec<u32>> = vec![Vec::new(); points.len()];
        for t in tris {
            for k in 0..3 {
                let (a, b) = (t[k], t[(k + 1) % 3]);
                if !all[a as usize].contains(&b) {
                    all[a as usize].push(b);
                    all[b as usize].push(a);
                }
            }
        }
        for step in 0..6 {
            let f = if step % 2 == 0 { 0.5 } else { -0.53 };
            let moved: Vec<Vec3> = (0..points.len())
                .into_par_iter()
                .map(|i| {
                    if all[i].is_empty() {
                        return points[i];
                    }
                    let c = all[i]
                        .iter()
                        .fold(Vec3::ZERO, |a, &j| a + points[j as usize])
                        / all[i].len() as f64;
                    points[i] + (c - points[i]) * f
                })
                .collect();
            points.copy_from_slice(&moved);
        }
    }

    /// Distance along the ray `o + s·d` (`d` unit) to the first wall triangle, up to `max`, and
    /// that triangle.
    fn ray_hit(&self, o: Vec3, d: Vec3, max: f64) -> Option<(f64, u32)> {
        let inv = Vec3::new(1.0 / d.x, 1.0 / d.y, 1.0 / d.z);
        let slab = |lo: Vec3, hi: Vec3, limit: f64| -> bool {
            let mut t0: f64 = 0.0;
            let mut t1 = limit;
            for k in 0..3 {
                let (a, b) = (
                    (comp(lo, k) - comp(o, k)) * comp(inv, k),
                    (comp(hi, k) - comp(o, k)) * comp(inv, k),
                );
                let (a, b) = if a <= b { (a, b) } else { (b, a) };
                // a NaN (ray along the slab's face) leaves the bounds as they are
                t0 = if a > t0 { a } else { t0 };
                t1 = if b < t1 { b } else { t1 };
                if t0 > t1 {
                    return false;
                }
            }
            true
        };
        let mut best = max;
        let mut found: Option<u32> = None;
        let mut stack = [0u32; 96];
        let mut top = 1;
        while top > 0 {
            top -= 1;
            let node = self.nodes[stack[top] as usize];
            if !slab(node.lo, node.hi, best) {
                continue;
            }
            if node.leaf {
                for &ti in &self.order[node.a as usize..(node.a + node.b) as usize] {
                    if !self.wall[self.tags[ti as usize] as usize] {
                        continue;
                    }
                    let [a, b, c] = self.tris[ti as usize].map(|i| self.verts[i as usize]);
                    // Möller–Trumbore
                    let (e1, e2) = (b - a, c - a);
                    let pv = d.cross(e2);
                    let det = e1.dot(pv);
                    if det.abs() < 1e-300 {
                        continue;
                    }
                    let inv_det = 1.0 / det;
                    let tv = o - a;
                    let u = tv.dot(pv) * inv_det;
                    if !(0.0..=1.0).contains(&u) {
                        continue;
                    }
                    let qv = tv.cross(e1);
                    let v = d.dot(qv) * inv_det;
                    if v < 0.0 || u + v > 1.0 {
                        continue;
                    }
                    let s = e2.dot(qv) * inv_det;
                    if s > 1e-9 * self.diag && s < best {
                        best = s;
                        found = Some(ti);
                    }
                }
            } else if top + 2 <= stack.len() {
                stack[top] = node.a;
                stack[top + 1] = node.b;
                top += 2;
            }
        }
        found.map(|ti| (best, ti))
    }

    /// The wall element nearest to `p` (inside the solid), from the closest point `h` on the
    /// walls, and a triangle of it near the closest point (to start Newton from).
    ///
    /// The tessellation lies off the surfaces by up to its chord error, which near a border
    /// between two elements decides wrongly. So every wall face whose tessellation comes within
    /// that error of the nearest one competes: two faces that share an edge by the side of the
    /// edge `p` is on (the pipe between them for a concave edge), other pairs by their exact
    /// distances.
    fn label(&self, p: Vec3, h: &Hit) -> (Gen, u32) {
        let (g, tri, _) = self.ranked(p, h)[0];
        (g, tri)
    }

    /// The elements competing for `p`, nearest first (see [`Field::label`]), each with a
    /// triangle and a point of the tessellation near its foot.
    fn ranked(&self, p: Vec3, h: &Hit) -> Vec<(Gen, u32, Vec3)> {
        let base = self.label_mesh(p, h);
        let base3 = (base.0, base.1, h.q);
        let reach = h.d2.sqrt() + 3.0 * self.defl;
        // the nearest triangle of every wall face within reach
        let mut near: Vec<(u32, u32, Vec3, f64)> = Vec::new();
        bvh_within(&self.nodes, &self.order, p, reach * reach, |ti| {
            let f = self.tags[ti as usize];
            if !self.wall[f as usize] {
                return;
            }
            let [a, b, c] = self.tris[ti as usize].map(|i| self.verts[i as usize]);
            let (q, _) = closest_on_triangle(p, a, b, c);
            let d2 = (p - q).dot(p - q);
            if d2 > reach * reach {
                return;
            }
            match near.iter_mut().find(|n| n.0 == f) {
                Some(n) => {
                    if d2 < n.3 {
                        *n = (f, ti, q, d2);
                    }
                }
                None => near.push((f, ti, q, d2)),
            }
        });
        if near.len() <= 1 && matches!(base.0, Gen::Face(_)) {
            return vec![base3];
        }
        // exact distances: faces whose foot lies on them, pipes whose foot lies on their edge,
        // and the element of the nearest tessellation feature
        let mut cands: Vec<(Gen, u32, Vec3, f64)> = Vec::new();
        for n in &near {
            if let Some(d) = self.face_distance(n.0, p, n.1, n.2) {
                cands.push((Gen::Face(n.0), n.1, n.2, d));
            }
        }
        for i in 0..near.len() {
            for j in i + 1..near.len() {
                for &e in self
                    .pair_pipes
                    .get(&ekey(near[i].0, near[j].0))
                    .into_iter()
                    .flatten()
                {
                    if let Some(d) = self.pipe_distance(e, p) {
                        cands.push((Gen::Edge(e), near[i].1, near[i].2, d));
                    }
                }
            }
        }
        match base.0 {
            Gen::Edge(e) if !cands.iter().any(|c| c.0 == base.0) => {
                if let Some(d) = self.pipe_distance(e, p) {
                    cands.push((base.0, base.1, h.q, d));
                }
            }
            Gen::Vert(v) => cands.push((
                base.0,
                base.1,
                h.q,
                (p - self.brep_verts[v as usize]).length(),
            )),
            _ => {}
        }
        if cands.is_empty() {
            return vec![base3];
        }
        cands.sort_by(|x, y| x.3.total_cmp(&y.3));
        let mut out: Vec<(Gen, u32, Vec3)> = cands.iter().map(|c| (c.0, c.1, c.2)).collect();
        // two faces meeting smoothly are equally far near their edge: its side decides
        if cands.len() > 1 && cands[1].3 - cands[0].3 < 1e-6 * self.diag {
            if let (Gen::Face(fa), Gen::Face(fb)) = (cands[0].0, cands[1].0) {
                if self.adjacent.contains(&ekey(fa, fb)) {
                    if let Some(side) = self.side(fa, fb, p) {
                        let q = cands.iter().find(|c| c.0 == side.0).map_or(h.q, |c| c.2);
                        out.retain(|c| c.0 != side.0);
                        out.insert(0, (side.0, side.1, q));
                    }
                }
            }
        }
        out
    }

    /// Distance from `p` to the pipe of edge `e` when its foot lies inside the edge.
    fn pipe_distance(&self, e: u32, p: Vec3) -> Option<f64> {
        let line = &self.edge_lines[e as usize];
        let q = closest_on_polyline(line, p);
        let ends = [line[0], line[line.len() - 1]];
        if let Some(&x) = ends.iter().find(|&&x| (x - q).length() < 1e-9 * self.diag) {
            // at an end the pipe goes on only where another pipe takes over smoothly
            let at_joint = self.joint.iter().any(|(&v, es)| {
                es.contains(&e) && (self.brep_verts[v as usize] - x).length() < 1e-6 * self.diag
            });
            return at_joint.then(|| (p - x).length());
        }
        Some((p - self.edge_point(e, p, None).0).length())
    }

    /// Exact distance from `p` (inside the solid) to face `f`, given the closest point `q` of
    /// its tessellation (on triangle `tri`), when the foot on the surface lies on the face
    /// (otherwise a border of the face is nearer: an edge, its pipe or a neighbour decides).
    fn face_distance(&self, f: u32, p: Vec3, tri: u32, q: Vec3) -> Option<f64> {
        let foot = if self.free[f as usize] {
            self.surface_near(f, p, Some((tri, q))).0
        } else {
            let (v, g) = self.offs[f as usize].eval(p);
            p - g * v
        };
        if (foot - q).length() > 3.0 * self.defl {
            return None;
        }
        // near its border the tessellation cannot tell: measure against the nearest edge
        if self.inside_face(f, foot) == Some(false) {
            return None;
        }
        Some((p - foot).length())
    }

    /// Whether `x` (on face `f`'s surface) lies inside the face, measured against the nearest
    /// edge between `f` and another wall; `None` when no such edge is near.
    fn inside_face(&self, f: u32, x: Vec3) -> Option<bool> {
        let mut best: Option<(u32, f64)> = None;
        bvh_search(&self.seam_nodes, &self.seam_order, x, |i, limit| {
            let s = &self.seams[i as usize];
            if self.tags[s.tri_a as usize] != f && self.tags[s.tri_b as usize] != f {
                return None;
            }
            let q = closest_on_polyline(&[s.a, s.b], x);
            let d2 = (x - q).dot(x - q);
            (d2 < limit).then(|| {
                best = Some((i, d2));
                d2
            })
        });
        let (i, d2) = best?;
        if d2.sqrt() > 3.0 * self.defl {
            return None;
        }
        let s = &self.seams[i as usize];
        let tri = if self.tags[s.tri_a as usize] == f {
            s.tri_a
        } else {
            s.tri_b
        };
        let (c, tau) = self.edge_point(s.e, x, Some(s.k));
        let n = self.face_normal(f, c, tri);
        let t3 = self.tris[tri as usize];
        let g = t3
            .iter()
            .fold(Vec3::ZERO, |a, &k| a + self.verts[k as usize])
            / 3.0;
        let m = unit(n.cross(tau));
        let m = if m.dot(g - c) >= 0.0 { m } else { -m };
        Some((x - c).dot(m) >= -1e-9 * self.diag)
    }

    /// Which side of the edge between faces `fa` and `fb` (its part nearest to `p`) `p` is on:
    /// one of the two faces, or the pipe between them.
    fn side(&self, fa: u32, fb: u32, p: Vec3) -> Option<(Gen, u32)> {
        let mut best: Option<u32> = None;
        bvh_search(&self.seam_nodes, &self.seam_order, p, |i, limit| {
            let s = &self.seams[i as usize];
            let (ta, tb) = (self.tags[s.tri_a as usize], self.tags[s.tri_b as usize]);
            if !((ta == fa && tb == fb) || (ta == fb && tb == fa)) {
                return None;
            }
            let q = closest_on_polyline(&[s.a, s.b], p);
            let d2 = (p - q).dot(p - q);
            (d2 < limit).then(|| {
                best = Some(i);
                d2
            })
        });
        let s = self.seams[best? as usize];
        self.seam_decide(&s, p)
    }

    /// Near a B-Rep edge between two walls, the side of the edge `p` is on, measured exactly:
    /// against the bisector of the two faces (convex or smooth edge), or against the normal
    /// planes of the two faces (concave edge with a pipe between them).
    fn seam_label(&self, p: Vec3, base: (Gen, u32)) -> Option<(Gen, u32)> {
        // the nearest edge of the element found so far
        let related = |s: &Seam| match base.0 {
            Gen::Face(f) => self.tags[s.tri_a as usize] == f || self.tags[s.tri_b as usize] == f,
            Gen::Edge(e) => s.e == e,
            _ => false,
        };
        let mut best: Option<(u32, Vec3, f64)> = None;
        bvh_search(&self.seam_nodes, &self.seam_order, p, |i, limit| {
            let s = &self.seams[i as usize];
            if !related(s) {
                return None;
            }
            let d = s.b - s.a;
            let l2 = d.dot(d);
            let u = if l2 > 0.0 {
                ((p - s.a).dot(d) / l2).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let c = s.a + d * u;
            let d2 = (p - c).dot(p - c);
            (d2 < limit).then(|| {
                best = Some((i, c, u));
                d2
            })
        });
        let (i, c, _) = best?;
        if (p - c).length() > self.t + 3.0 * self.h {
            return None;
        }
        let s = self.seams[i as usize];
        self.seam_decide(&s, p)
    }

    /// The side of seam segment `s` that `p` is on (see [`Field::seam_label`]).
    fn seam_decide(&self, s: &Seam, p: Vec3) -> Option<(Gen, u32)> {
        // on the true edge, not its chord
        let (c, tau) = self.edge_point(s.e, p, Some(s.k));
        let (fa, fb) = (self.tags[s.tri_a as usize], self.tags[s.tri_b as usize]);
        let normal = |tri: u32, f: u32| self.face_normal(f, c, tri);
        let into = |tri: u32, n: Vec3| {
            let t3 = self.tris[tri as usize];
            let g = t3
                .iter()
                .fold(Vec3::ZERO, |a, &k| a + self.verts[k as usize])
                / 3.0;
            let m = unit(n.cross(tau));
            if m.dot(g - c) >= 0.0 {
                m
            } else {
                -m
            }
        };
        let (na, nb) = (normal(s.tri_a, fa), normal(s.tri_b, fb));
        let (ma, mb) = (into(s.tri_a, na), into(s.tri_b, nb));
        let r = p - c;
        let face_a = (Gen::Face(fa), s.tri_a);
        let face_b = (Gen::Face(fb), s.tri_b);
        if self.pipe[s.e as usize] {
            return Some(if r.dot(ma) > 0.0 {
                face_a
            } else if r.dot(mb) > 0.0 {
                face_b
            } else {
                (Gen::Edge(s.e), s.tri_a)
            });
        }
        let bisector = -(na + nb);
        if bisector.length() < 1e-9 {
            return None;
        }
        let w = unit(bisector.cross(tau));
        let w = if w.dot(ma) >= 0.0 { w } else { -w };
        Some(if r.dot(w) > 0.0 { face_a } else { face_b })
    }

    /// [`Field::label`] from the tessellation alone.
    fn label_mesh(&self, p: Vec3, h: &Hit) -> (Gen, u32) {
        let t3 = self.tris[h.tri as usize];
        let dir = p - h.q;
        // of the triangles around a feature that is not a pipe or a ball: the one whose inward
        // normal points most along `dir` (the side of the bisector `p` is on)
        let aligned = |cands: &[u32]| -> (Gen, u32) {
            let best = cands
                .iter()
                .copied()
                .filter(|&c| self.wall[self.tags[c as usize] as usize])
                .max_by(|&x, &y| {
                    (-self.normals[x as usize])
                        .dot(dir)
                        .total_cmp(&(-self.normals[y as usize]).dot(dir))
                })
                .unwrap_or(h.tri);
            (Gen::Face(self.tags[best as usize]), best)
        };
        let own = (Gen::Face(self.tags[h.tri as usize]), h.tri);
        match h.region {
            Region::Inside => own,
            Region::Edge(k) => {
                let (a, b) = (t3[k as usize], t3[(k as usize + 1) % 3]);
                match self.edge_tris.get(&ekey(a, b)) {
                    Some(&[x, y]) if self.tags[x as usize] != self.tags[y as usize] => {
                        match self.edge_feat.get(&ekey(a, b)) {
                            Some(&e) if self.pipe[e as usize] => (Gen::Edge(e), h.tri),
                            _ => aligned(&[x, y]),
                        }
                    }
                    _ => own,
                }
            }
            Region::Corner(k) => {
                let w = t3[k as usize] as usize;
                match self.vert_feat[w] {
                    Feat::Face(f) if self.wall[f as usize] => own,
                    Feat::Edge(e) if self.pipe[e as usize] => (Gen::Edge(e), h.tri),
                    Feat::Vert(v) if self.ball[v as usize] => (Gen::Vert(v), h.tri),
                    Feat::Vert(v) if self.joint.contains_key(&v) => {
                        // the pipe whose edge leaves the joint towards the point
                        let c = self.brep_verts[v as usize];
                        let es = self.joint[&v];
                        let reach = |e: u32| (self.edge_point(e, p, None).0 - c).length();
                        let e = if reach(es[0]) >= reach(es[1]) {
                            es[0]
                        } else {
                            es[1]
                        };
                        (Gen::Edge(e), h.tri)
                    }
                    _ => aligned(&self.vert_tris[w]),
                }
            }
        }
    }

    /// Surface parameters of the point `q` of triangle `tri` (barycentric).
    fn uv_at(&self, tri: u32, q: Vec3) -> (f64, f64) {
        let [a, b, c] = self.tris[tri as usize].map(|i| self.verts[i as usize]);
        let (v0, v1, v2) = (b - a, c - a, q - a);
        let (d00, d01, d11) = (v0.dot(v0), v0.dot(v1), v1.dot(v1));
        let (d20, d21) = (v2.dot(v0), v2.dot(v1));
        let den = d00 * d11 - d01 * d01;
        let (l1, l2) = if den.abs() > 0.0 {
            ((d11 * d20 - d01 * d21) / den, (d00 * d21 - d01 * d20) / den)
        } else {
            (0.0, 0.0)
        };
        let l0 = 1.0 - l1 - l2;
        let uv = self.tri_uv[tri as usize];
        (
            uv[0].0 * l0 + uv[1].0 * l1 + uv[2].0 * l2,
            uv[0].1 * l0 + uv[1].1 * l1 + uv[2].1 * l2,
        )
    }

    /// Parameters of the point of face `f`'s surface closest to `p`: Gauss-Newton from the
    /// tessellation (`seed`, a triangle and a point on it, when it belongs to `f`; otherwise the
    /// nearest triangle of `f`).
    fn foot(&self, f: u32, p: Vec3, seed: Option<(u32, Vec3)>) -> (f64, f64) {
        let start = match seed {
            Some((tri, q)) if self.tags[tri as usize] == f => Some((tri, q)),
            _ => {
                let h = self.nearest(p, Among::Face(f));
                (h.tri != u32::MAX).then_some((h.tri, h.q))
            }
        };
        match start {
            Some((tri, q)) => self.foot_from(f, p, self.uv_at(tri, q)),
            None => self.part.faces[f as usize]
                .surface
                .inverse_extended(p, None),
        }
    }

    /// [`Field::foot`] by Newton from parameters `(u, v)` near the foot. The full Hessian of
    /// the squared distance, with the surface's second derivatives: without them the iteration
    /// diverges a wall away from a face curved tighter than the wall is thick (a small fillet
    /// seen from the cavity converges at the rate thickness / radius). Damped (Levenberg–
    /// Marquardt) where the Hessian is not positive definite or a step would not come nearer.
    fn foot_from(&self, f: u32, p: Vec3, (mut u, mut v): (f64, f64)) -> (f64, f64) {
        let s = &self.part.faces[f as usize].surface;
        let (du, dv) = self.uv_step[f as usize];
        // stay near the face: within its parameter box widened by a quarter, a quarter of the
        // box per step at most
        let ((u0, v0), (u1, v1)) = self.uv_box[f as usize];
        let (su_span, sv_span) = ((u1 - u0).max(1e3 * du), (v1 - v0).max(1e3 * dv));
        let (ulo, uhi) = (u0 - 0.25 * su_span, u1 + 0.25 * su_span);
        let (vlo, vhi) = (v0 - 0.25 * sv_span, v1 + 0.25 * sv_span);
        u = u.clamp(ulo, uhi);
        v = v.clamp(vlo, vhi);
        let dist2 = |u: f64, v: f64| {
            let r = s.point(u, v) - p;
            r.dot(r)
        };
        let mut damp = 0.0;
        for _ in 0..40 {
            let [x, su, sv, suu, suv, svv] = s.derivs2(u, v);
            let r = x - p;
            let here = r.dot(r);
            let (g1, g2) = (r.dot(su), r.dot(sv));
            let (haa, hab, hbb) = (
                su.dot(su) + r.dot(suu),
                su.dot(sv) + r.dot(suv),
                sv.dot(sv) + r.dot(svv),
            );
            let (da, db) = (su.dot(su).max(1e-300), sv.dot(sv).max(1e-300));
            let mut step = None;
            for _ in 0..16 {
                let (a, c) = (haa + damp * da, hbb + damp * db);
                let det = a * c - hab * hab;
                if det > 0.0 && a > 0.0 {
                    let (eu, ev) = (-(g1 * c - g2 * hab) / det, -(a * g2 - hab * g1) / det);
                    let (eu, ev) = (
                        eu.clamp(-0.25 * su_span, 0.25 * su_span),
                        ev.clamp(-0.25 * sv_span, 0.25 * sv_span),
                    );
                    let (nu, nv) = ((u + eu).clamp(ulo, uhi), (v + ev).clamp(vlo, vhi));
                    if dist2(nu, nv) <= here * (1.0 + 1e-12) {
                        step = Some((nu, nv));
                        damp *= 0.25;
                        break;
                    }
                }
                damp = (damp * 4.0).max(1e-4);
            }
            let Some((nu, nv)) = step else { break };
            let (mu, mv) = (nu - u, nv - v);
            (u, v) = (nu, nv);
            if mu.abs() < du * 1e-7 && mv.abs() < dv * 1e-7 {
                break;
            }
        }
        (u, v)
    }

    /// Point and outward unit normal of face `f`'s surface nearest to `p`.
    fn surface_near(&self, f: u32, p: Vec3, seed: Option<(u32, Vec3)>) -> (Vec3, Vec3) {
        let face = &self.part.faces[f as usize];
        let (u, v) = self.foot(f, p, seed);
        let sense = if face.same_sense { 1.0 } else { -1.0 };
        (face.surface.point(u, v), face.surface.normal(u, v) * sense)
    }

    fn closest_on_edge(&self, e: u32, p: Vec3) -> Vec3 {
        self.edge_point(e, p, None).0
    }

    /// The point of edge `e` closest to `p` and the unit tangent there; `seg` is a polyline
    /// segment near it when known.
    fn edge_point(&self, e: u32, p: Vec3, seg: Option<u32>) -> (Vec3, Vec3) {
        let edge = &self.edges[e as usize];
        let line = &self.edge_lines[e as usize];
        let nearest_seg = || -> usize {
            let mut best = (f64::MAX, 0);
            for (k, w) in line.windows(2).enumerate() {
                let d = (closest_on_polyline(w, p) - p).length();
                if d < best.0 {
                    best = (d, k);
                }
            }
            best.1
        };
        match &edge.curve {
            Curve::Line { o, dir } => {
                (*o + *dir * ((p - *o).dot(*dir) / dir.dot(*dir)), unit(*dir))
            }
            Curve::Circle { frame, radius } => {
                let l = frame.local(p);
                let a = l.y.atan2(l.x);
                (
                    frame.at(radius * a.cos(), radius * a.sin(), 0.0),
                    unit(frame.x * (-a.sin()) + frame.y * a.cos()),
                )
            }
            Curve::Nurbs(c) => {
                let params = &self.edge_params[e as usize];
                let k = seg
                    .map_or_else(nearest_seg, |k| k as usize)
                    .min(params.len().saturating_sub(2));
                let (lo, hi) = (params[k].min(params[k + 1]), params[k].max(params[k + 1]));
                let span = (hi - lo).max(1e-12);
                let (lo, hi) = (lo - span, hi + span);
                let (d0, d1) = c.domain();
                let (lo, hi) = (lo.max(d0.min(d1)), hi.min(d0.max(d1)));
                let mut t = 0.5 * (params[k] + params[k + 1]);
                for _ in 0..20 {
                    let d = c.derivs_at(t, 2);
                    let r = d[0] - p;
                    let den = d[1].dot(d[1]) + r.dot(d[2]);
                    if den.abs() < 1e-300 {
                        break;
                    }
                    let nt = (t - r.dot(d[1]) / den).clamp(lo, hi);
                    let done = (nt - t).abs() < 1e-14 * span;
                    t = nt;
                    if done {
                        break;
                    }
                }
                let d = c.derivs_at(t, 1);
                (d[0], unit(d[1]))
            }
            _ => {
                let k = seg
                    .map_or_else(nearest_seg, |k| k as usize)
                    .min(line.len().saturating_sub(2));
                let w = &line[k..k + 2];
                (closest_on_polyline(w, p), unit(w[1] - w[0]))
            }
        }
    }

    /// Outward unit normal of face `f` at its point `c` (`tri`: a triangle of `f` near `c`).
    fn face_normal(&self, f: u32, c: Vec3, tri: u32) -> Vec3 {
        if self.free[f as usize] {
            self.surface_near(f, c, Some((tri, c))).1
        } else {
            self.offs[f as usize].eval(c).1
        }
    }

    /// Value and unit gradient of the equation that holds on the offset of `g`.
    fn residual(&self, g: Gen, x: Vec3) -> (f64, Vec3) {
        self.residual_at(g, x, &mut None)
    }

    /// [`Field::residual`] that keeps the surface parameters of a free-form face's foot in `uv`
    /// (Newton iterations move a little each step and start from the last foot).
    fn residual_at(&self, g: Gen, x: Vec3, uv: &mut Option<(f64, f64)>) -> (f64, Vec3) {
        let radial = |c: Vec3| {
            let d = x - c;
            let l = d.length().max(1e-300);
            (l - self.t, d / l)
        };
        let mut plane_dist = |f: u32| {
            if self.free[f as usize] {
                let foot = match *uv {
                    Some(start) => self.foot_from(f, x, start),
                    None => self.foot(f, x, None),
                };
                *uv = Some(foot);
                let face = &self.part.faces[f as usize];
                let sense = if face.same_sense { 1.0 } else { -1.0 };
                let (q, n) = (
                    face.surface.point(foot.0, foot.1),
                    face.surface.normal(foot.0, foot.1) * sense,
                );
                ((x - q).dot(n), n)
            } else {
                self.offs[f as usize].eval(x)
            }
        };
        match g {
            Gen::Face(f) => {
                let (v, gr) = plane_dist(f);
                (v + self.t, gr)
            }
            Gen::Cap(f) => plane_dist(f),
            Gen::Edge(e) => radial(self.closest_on_edge(e, x)),
            Gen::Vert(v) => radial(self.brep_verts[v as usize]),
        }
    }

    /// `p` moved onto the offset of `g` (`seed`: a triangle and point near the foot of `p`). A
    /// move much longer than the distance of `p` from the level set means the foot search went
    /// astray: the tessellation's estimate (the seed point moved in along its triangle's normal)
    /// stands in.
    fn project(&self, g: Gen, p: Vec3, seed: Option<(u32, Vec3)>) -> Vec3 {
        let x = self.project_exact(g, p, seed);
        let limit = 2.0 * (self.t + self.h);
        if (x - p).length() <= limit && x.length().is_finite() {
            return x;
        }
        match (g, seed) {
            (Gen::Face(_), Some((tri, q))) => q - self.normals[tri as usize] * self.t,
            (Gen::Cap(_), Some((_, q))) => q,
            _ => p,
        }
    }

    fn project_exact(&self, g: Gen, p: Vec3, seed: Option<(u32, Vec3)>) -> Vec3 {
        match g {
            Gen::Face(f) | Gen::Cap(f) if self.free[f as usize] => {
                let (q, n) = self.surface_near(f, p, seed);
                let depth = if matches!(g, Gen::Face(_)) {
                    self.t
                } else {
                    0.0
                };
                q - n * depth
            }
            Gen::Face(_) | Gen::Cap(_) => {
                let mut x = p;
                for _ in 0..12 {
                    let (r, grad) = self.residual(g, x);
                    x = x - grad * r;
                    if r.abs() < 1e-12 * self.diag {
                        break;
                    }
                }
                x
            }
            Gen::Edge(e) => {
                let c = self.closest_on_edge(e, p);
                let d = p - c;
                let l = d.length();
                if l > 1e-300 {
                    c + d * (self.t / l)
                } else {
                    p
                }
            }
            Gen::Vert(v) => {
                let c = self.brep_verts[v as usize];
                let d = p - c;
                let l = d.length();
                if l > 1e-300 {
                    c + d * (self.t / l)
                } else {
                    p
                }
            }
        }
    }

    /// The element nearest to `x`, with a triangle and a point of the tessellation near its
    /// foot.
    fn classify(&self, x: Vec3) -> (Gen, Option<(u32, Vec3)>) {
        nurbix_nurbs::work::checkpoint();
        let h = self.nearest(x, Among::Walls);
        if h.tri == u32::MAX {
            return (Gen::Face(0), None);
        }
        let (g, tri) = self.label(x, &h);
        if self.has_open {
            // the cavity ends on an open face where that face is nearer than the level set
            let o = self.nearest(x, Among::Open);
            if o.tri != u32::MAX && o.d2.sqrt() < (h.d2.sqrt() - self.t).abs() {
                return (Gen::Cap(self.tags[o.tri as usize]), Some((o.tri, o.q)));
            }
        }
        (g, Some((tri, h.q)))
    }

    /// The element nearest to `p` and `p` moved onto its offset (once more if the move changes
    /// the element).
    fn on_level(&self, p: Vec3) -> (Vec3, Gen) {
        self.on_level_from(p, self.classify(p))
    }

    /// [`Field::on_level`] for a point already classified.
    fn on_level_from(&self, p: Vec3, (g, seed): (Gen, Option<(u32, Vec3)>)) -> (Vec3, Gen) {
        let classify = |x: Vec3| self.classify(x);
        let x = self.project(g, p, seed);
        let (g2, seed2) = classify(x);
        if g2 == g {
            return (x, g);
        }
        // the nearest element's offset point belongs to another element: of the competitors,
        // the one whose offset point stays its own and lies nearest to `p` (the point of the
        // level set nearest to `p`; a narrow element between two others is not skipped)
        if !matches!(g, Gen::Cap(_)) {
            let h = self.nearest(p, Among::Walls);
            if h.tri != u32::MAX {
                let mut best: Option<(f64, Vec3, Gen)> = None;
                for (c, tri, q) in self.ranked(p, &h).into_iter().take(4) {
                    let y = self.project(c, p, Some((tri, q)));
                    if classify(y).0 == c {
                        let d = (y - p).length();
                        if best.is_none_or(|b| d < b.0) {
                            best = Some((d, y, c));
                        }
                    }
                }
                if let Some((_, y, c)) = best {
                    return (y, c);
                }
            }
        }
        (self.project(g2, x, seed2), g2)
    }

    /// Points between `a` and `b` (on the level set, nearest to `ga` and `gb`) where the
    /// nearest element changes, in order from `a`, each with the element that follows it.
    fn switches(&self, a: Vec3, ga: Gen, b: Vec3, gb: Gen, depth: u32, out: &mut Vec<(Vec3, Gen)>) {
        if ga == gb {
            return;
        }
        let eps = 1e-6 * self.diag;
        let (mut a, mut b) = (a, b);
        let mut steps = 0;
        let mut stalled = 0;
        for _ in 0..60 {
            steps += 1;
            let gap = (b - a).length();
            if gap <= eps {
                break;
            }
            let (m, gm) = self.on_level((a + b) * 0.5);
            if gm == ga {
                a = m;
            } else if gm == gb {
                b = m;
            } else if depth < 8 {
                // a third element in between
                self.switches(a, ga, m, gm, depth + 1, out);
                self.switches(m, gm, b, gb, depth + 1, out);
                return;
            } else {
                if trace_on() {
                    eprintln!(
                        "erode:     switch search stuck between {ga:?} and {gb:?} (found {gm:?}) at {m:.4?}, gap {:.2e}",
                        (b - a).length()
                    );
                }
                break;
            }
            // two sheets of the level set that do not meet here (across a thin part of the
            // cavity): the interval stops shrinking
            if (b - a).length() > 0.75 * gap {
                stalled += 1;
                if stalled >= 3 {
                    break;
                }
            } else {
                stalled = 0;
            }
        }
        if (b - a).length() > 100.0 * eps {
            // the change lies where the two offsets cross (the edge of the thin part)
            if let Some(x) = self.onto_border(ga, gb, (a + b) * 0.5, 4.0 * self.h) {
                out.push((x, gb));
                return;
            }
        }
        if trace_on() && (b - a).length() > 100.0 * eps {
            eprintln!(
                "erode:     switch {ga:?} → {gb:?} left a gap {:.3e} after {steps} steps: a {a:.5?} b {b:.5?}",
                (b - a).length()
            );
        }
        out.push(((a + b) * 0.5, gb));
    }

    /// The plane through the edge between faces `fa` and `fb` (nearest to `x`) that divides
    /// the points nearest to one from those nearest to the other: value and unit normal.
    fn divide(&self, fa: u32, fb: u32, x: Vec3) -> Option<(f64, Vec3)> {
        let mut best: Option<(u32, Vec3)> = None;
        bvh_search(&self.seam_nodes, &self.seam_order, x, |i, limit| {
            let s = &self.seams[i as usize];
            let (ta, tb) = (self.tags[s.tri_a as usize], self.tags[s.tri_b as usize]);
            if !((ta == fa && tb == fb) || (ta == fb && tb == fa)) {
                return None;
            }
            let d = s.b - s.a;
            let l2 = d.dot(d);
            let u = if l2 > 0.0 {
                ((x - s.a).dot(d) / l2).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let c = s.a + d * u;
            let d2 = (x - c).dot(x - c);
            (d2 < limit).then(|| {
                best = Some((i, c));
                d2
            })
        });
        let (i, _) = best?;
        let s = &self.seams[i as usize];
        let (c, tau) = self.edge_point(s.e, x, Some(s.k));
        let normal = |tri: u32| self.face_normal(self.tags[tri as usize], c, tri);
        let w = unit((-(normal(s.tri_a) + normal(s.tri_b))).cross(tau));
        (w.length() > 0.5).then(|| ((x - c).dot(w), w))
    }

    /// The border between the offsets of two faces meeting smoothly at `x`: their common edge
    /// moved in by the wall along its normal (OCCT's offsets bind this image of a tangent edge
    /// to both faces, `BRepOffset_MakeOffset`): the point of the edge nearest `x`, pushed in.
    fn smooth_border(&self, fa: u32, fb: u32, x: Vec3) -> Option<Vec3> {
        let mut best: Option<u32> = None;
        bvh_search(&self.seam_nodes, &self.seam_order, x, |i, limit| {
            let s = &self.seams[i as usize];
            let (ta, tb) = (self.tags[s.tri_a as usize], self.tags[s.tri_b as usize]);
            if !((ta == fa && tb == fb) || (ta == fb && tb == fa)) {
                return None;
            }
            let q = closest_on_polyline(&[s.a, s.b], x);
            let d2 = (x - q).dot(x - q);
            (d2 < limit).then(|| {
                best = Some(i);
                d2
            })
        });
        let s = &self.seams[best? as usize];
        let (c, _) = self.edge_point(s.e, x, Some(s.k));
        let n = self.face_normal(self.tags[s.tri_a as usize], c, s.tri_a)
            + self.face_normal(self.tags[s.tri_b as usize], c, s.tri_b);
        (n.length() > 1e-9).then(|| c - unit(n) * self.t)
    }

    /// The border between a face's offset and the pipe of one of its edges at `x`: the edge
    /// moved in along the face's normal (the pipe touches the offset there); between a pipe and
    /// its end's ball, the circle of the wall's radius about the end, across the edge.
    fn touching_border(&self, ga: Gen, gb: Gen, x: Vec3) -> Option<Vec3> {
        match (ga, gb) {
            (Gen::Face(a), Gen::Face(b)) if self.smooth.contains(&ekey(a, b)) => {
                self.smooth_border(a, b, x)
            }
            (Gen::Face(f), Gen::Edge(e)) | (Gen::Edge(e), Gen::Face(f))
                if self.edge_faces[e as usize].contains(&f) =>
            {
                let mut best: Option<u32> = None;
                bvh_search(&self.seam_nodes, &self.seam_order, x, |i, limit| {
                    let s = &self.seams[i as usize];
                    if s.e != e {
                        return None;
                    }
                    let q = closest_on_polyline(&[s.a, s.b], x);
                    let d2 = (x - q).dot(x - q);
                    (d2 < limit).then(|| {
                        best = Some(i);
                        d2
                    })
                });
                let s = &self.seams[best? as usize];
                let tri = if self.tags[s.tri_a as usize] == f {
                    s.tri_a
                } else {
                    s.tri_b
                };
                let (c, _) = self.edge_point(e, x, Some(s.k));
                let n = self.face_normal(f, c, tri);
                (n.length() > 1e-9).then(|| c - unit(n) * self.t)
            }
            (Gen::Edge(e), Gen::Vert(v)) | (Gen::Vert(v), Gen::Edge(e)) => {
                let c = self.brep_verts[v as usize];
                let (_, tau) = self.edge_point(e, c, None);
                let q = x - tau * (x - c).dot(tau);
                let r = q - c;
                (r.length() > 1e-9 * self.diag).then(|| c + unit(r) * self.t)
            }
            _ => None,
        }
    }

    /// Where the offsets of `ga` and `gb` touch instead of crossing (two faces meeting smoothly,
    /// a face and the pipe it runs into, a pipe and its end ball), the surface that divides
    /// the points nearest to one from those nearest to the other: value and unit normal at `x`.
    fn border_eq(&self, ga: Gen, gb: Gen, x: Vec3) -> Option<(f64, Vec3)> {
        match (ga, gb) {
            (Gen::Face(fa), Gen::Face(fb)) => self.divide(fa, fb, x),
            (Gen::Face(f), Gen::Edge(e)) | (Gen::Edge(e), Gen::Face(f)) => {
                // the normal plane of the face along the edge
                let mut best: Option<u32> = None;
                bvh_search(&self.seam_nodes, &self.seam_order, x, |i, limit| {
                    let s = &self.seams[i as usize];
                    if s.e != e {
                        return None;
                    }
                    let q = closest_on_polyline(&[s.a, s.b], x);
                    let d2 = (x - q).dot(x - q);
                    (d2 < limit).then(|| {
                        best = Some(i);
                        d2
                    })
                });
                let s = &self.seams[best? as usize];
                let tri = if self.tags[s.tri_a as usize] == f {
                    s.tri_a
                } else {
                    s.tri_b
                };
                let (c, tau) = self.edge_point(e, x, Some(s.k));
                let n = self.face_normal(f, c, tri);
                let t3 = self.tris[tri as usize];
                let g = t3
                    .iter()
                    .fold(Vec3::ZERO, |a, &k| a + self.verts[k as usize])
                    / 3.0;
                let m = unit(n.cross(tau));
                let m = if m.dot(g - c) >= 0.0 { m } else { -m };
                Some(((x - c).dot(m), m))
            }
            (Gen::Edge(e), Gen::Vert(v)) | (Gen::Vert(v), Gen::Edge(e)) => {
                // the plane across the edge at its end
                let c = self.brep_verts[v as usize];
                let (_, tau) = self.edge_point(e, c, None);
                Some(((x - c).dot(tau), tau))
            }
            _ => None,
        }
    }

    /// Whether the offsets of `ga` and `gb` can touch instead of crossing: elements that meet
    /// along a common edge or end (faces of one edge, a face and its edge's pipe, a pipe and its
    /// end's ball). Others only ever cross, however flatly.
    fn touching(&self, ga: Gen, gb: Gen) -> bool {
        match (ga, gb) {
            (Gen::Face(a), Gen::Face(b)) => self.adjacent.contains(&ekey(a, b)),
            (Gen::Face(f), Gen::Edge(e)) | (Gen::Edge(e), Gen::Face(f)) => {
                self.edge_faces[e as usize].contains(&f)
            }
            (Gen::Edge(_), Gen::Vert(_)) | (Gen::Vert(_), Gen::Edge(_)) => true,
            _ => false,
        }
    }

    /// Whether the offsets of `ga` and `gb` touch wherever they meet: faces meeting smoothly
    /// all along their edges, a face and the pipe of its edge, a pipe and its end's ball. Their
    /// border is then their dividing surface whatever the normals at a point nearby.
    fn always_touching(&self, ga: Gen, gb: Gen) -> bool {
        match (ga, gb) {
            (Gen::Face(a), Gen::Face(b)) => self.smooth.contains(&ekey(a, b)),
            (Gen::Face(f), Gen::Edge(e)) | (Gen::Edge(e), Gen::Face(f)) => {
                self.edge_faces[e as usize].contains(&f)
            }
            (Gen::Edge(_), Gen::Vert(_)) | (Gen::Vert(_), Gen::Edge(_)) => true,
            _ => false,
        }
    }

    /// The two equations of the border between `ga` and `gb` at `x`: both offsets, or one and
    /// the dividing surface where they touch.
    fn border(
        &self,
        ga: Gen,
        gb: Gen,
        x: Vec3,
        uv: &mut [Option<(f64, f64)>; 2],
    ) -> Option<[(f64, Vec3); 2]> {
        let ra = self.residual_at(ga, x, &mut uv[0]);
        let rb = self.residual_at(gb, x, &mut uv[1]);
        if self.always_touching(ga, gb)
            || (ra.1.cross(rb.1).length() < 0.1 && self.touching(ga, gb))
        {
            return Some([ra, self.border_eq(ga, gb, x)?]);
        }
        Some([ra, rb])
    }

    /// The point of the border between `ga` and `gb` nearest to `x0` (minimum-norm Newton on
    /// its two equations), when it is within `reach`.
    fn onto_border(&self, ga: Gen, gb: Gen, x0: Vec3, reach: f64) -> Option<Vec3> {
        let mut x = x0;
        let mut uv = [None, None];
        for _ in 0..30 {
            let r = self.border(ga, gb, x, &mut uv)?;
            let (g1, g2) = (r[0].1, r[1].1);
            let (a, b, c) = (g1.dot(g1), g1.dot(g2), g2.dot(g2));
            let det = a * c - b * b;
            if det.abs() < 1e-12 {
                return None;
            }
            let (f1, f2) = (-r[0].0, -r[1].0);
            let (y1, y2) = ((c * f1 - b * f2) / det, (a * f2 - b * f1) / det);
            let mut step = g1 * y1 + g2 * y2;
            if step.length() > self.h {
                step = step * (self.h / step.length());
            }
            x += step;
            if step.length() < 1e-13 * self.diag {
                break;
            }
        }
        let r = self.border(ga, gb, x, &mut uv)?;
        let tol = (1e-8 * self.diag).max(3.0 * self.slack);
        let fits = r.iter().all(|e| e.0.abs() < tol);
        (fits && (x - x0).length() < reach).then_some(x)
    }

    /// A chain of the border between `ga` and `gb` moved onto the exact border: every inner
    /// point Newton-solved onto the border in the plane across it there. Points that would
    /// step back along the border (a fold near a corner) are dropped, and points where the
    /// border cannot be found stay where they are.
    fn place_chain(&self, pts: &[Vec3], ga: Gen, gb: Gen) -> Vec<Vec3> {
        self.place_chain_or(pts, ga, gb, false)
    }

    /// [`Field::place_chain`]; with `drop`, a point for which the border is not found is
    /// left out instead of staying where it is (a chain along triangle edges, a cell wide
    /// of the border: its points that stay would zigzag between those that are moved), and
    /// the chain is then cleared of steps much shorter than a cell and of teeth.
    fn place_chain_or(&self, pts: &[Vec3], ga: Gen, gb: Gen, drop: bool) -> Vec<Vec3> {
        let n = pts.len();
        if n <= 2 {
            return pts.to_vec();
        }
        let reach = 2.0 * self.h;
        let end = pts[n - 1];
        let mut out = vec![pts[0]];
        // offsets that touch (two faces meeting smoothly, a face and its edge's pipe, a pipe and
        // its end's ball): their border is in closed form, no search needed
        let touching = self.always_touching(ga, gb);
        for k in 1..n - 1 {
            let p = pts[k];
            if let Some(x) = touching.then(|| self.touching_border(ga, gb, p)).flatten() {
                let prev = out[out.len() - 1];
                // (near an end of the edge another element takes over: there the point is
                // searched for as before)
                let tol = (1e-7 * self.diag).max(3.0 * self.slack);
                let fits = [ga, gb].iter().all(|&g| self.residual(g, x).0.abs() < tol);
                if fits && (x - p).length() <= reach && (x - prev).length() > 1e-9 * self.diag {
                    placed(4);
                    out.push(x);
                    continue;
                }
            }
            let mut uv = [None, None];
            let Some(r0) = self.border(ga, gb, p, &mut uv) else {
                placed(0);
                if !drop {
                    out.push(p);
                }
                continue;
            };
            let mut tau = unit(r0[0].1.cross(r0[1].1));
            if tau.length() < 0.5 {
                placed(1);
                if !drop {
                    out.push(p);
                }
                continue;
            }
            if tau.dot(pts[k + 1] - pts[k - 1]) < 0.0 {
                tau = -tau;
            }
            let mut x = p;
            let mut settled = false;
            for _ in 0..20 {
                let Some(r) = self.border(ga, gb, x, &mut uv) else {
                    break;
                };
                let Some(step) =
                    solve3([r[0].1, r[1].1, tau], [-r[0].0, -r[1].0, -(x - p).dot(tau)])
                else {
                    break;
                };
                let step = if step.length() > self.h {
                    step * (self.h / step.length())
                } else {
                    step
                };
                x += step;
                if step.length() < 1e-12 * self.diag {
                    settled = true;
                    break;
                }
            }
            if !settled {
                chain_miss(
                    ga,
                    gb,
                    self.always_touching(ga, gb) || self.touching(ga, gb),
                );
                placed(2);
                if drop {
                    continue;
                }
                x = p;
            } else if (x - p).length() > reach {
                chain_miss(
                    ga,
                    gb,
                    self.always_touching(ga, gb) || self.touching(ga, gb),
                );
                placed(3);
                if drop {
                    continue;
                }
                x = p;
            } else {
                placed(4);
            }
            let prev = out[out.len() - 1];
            if (x - prev).dot(tau) > 1e-9 * self.diag && (end - x).dot(tau) > 0.0 {
                out.push(x);
            } else {
                placed(5);
            }
        }
        out.push(end);
        if drop {
            loop {
                let before = out.len();
                let mut k = 1;
                while k + 1 < out.len() {
                    let (a, b) = (out[k] - out[k - 1], out[k + 1] - out[k]);
                    let short = a.length() < 0.25 * self.h || b.length() < 0.25 * self.h;
                    let back = a.dot(b) < -0.2 * a.length() * b.length();
                    if short || back {
                        out.remove(k);
                    } else {
                        k += 1;
                    }
                }
                if out.len() == before {
                    break;
                }
            }
        }
        out
    }

    /// The point where the offsets of three elements meet, near `x0`. Where two of them touch
    /// instead of crossing, the surface dividing them stands in for one of the two.
    fn triple(&self, gs: [Gen; 3], x0: Vec3, reach: f64) -> Option<Vec3> {
        // pairs whose offsets touch: their dividing surface takes the place of the second
        // one's offset (with all three touching, two dividing surfaces and one offset)
        let mut touching: Vec<usize> = (0..3)
            .filter(|&k| {
                let (a, b) = (gs[k], gs[(k + 1) % 3]);
                self.always_touching(a, b) || {
                    let (na, nb) = (self.residual(a, x0).1, self.residual(b, x0).1);
                    na.cross(nb).length() < 0.1 && self.touching(a, b)
                }
            })
            .collect();
        touching.truncate(2);
        let mut x = x0;
        let mut uv = [None, None, None];
        for _ in 0..30 {
            let mut r = [0, 1, 2].map(|i| self.residual_at(gs[i], x, &mut uv[i]));
            for &k in &touching {
                r[(k + 1) % 3] = self.border_eq(gs[k], gs[(k + 1) % 3], x)?;
            }
            let Some(step) = solve3([r[0].1, r[1].1, r[2].1], [-r[0].0, -r[1].0, -r[2].0]) else {
                triple_miss(0);
                return None;
            };
            let step = if step.length() > reach {
                step * (reach / step.length())
            } else {
                step
            };
            x += step;
            if step.length() < 1e-13 * self.diag {
                break;
            }
        }
        let tol = (1e-7 * self.diag).max(3.0 * self.slack);
        let fits = gs.iter().all(|&g| self.residual(g, x).0.abs() < tol);
        if !fits {
            triple_miss(2);
        } else if (x - x0).length() >= reach {
            triple_miss(1);
            if trace_on() && std::env::var_os("NURBIX_ERODE_TRIPLE_FAR").is_some() {
                let kind = |g: Gen| match g {
                    Gen::Face(f) => format!("F{f}"),
                    Gen::Edge(e) => format!("E{e}"),
                    Gen::Vert(v) => format!("V{v}"),
                    other => format!("{other:?}"),
                };
                let smooth = [(0, 1), (1, 2), (2, 0)]
                    .iter()
                    .filter(|(i, j)| self.always_touching(gs[*i], gs[*j]))
                    .count();
                eprintln!(
                    "erode:     far triple: {:.2} reaches off; kinds {} {} {} touching {} smooth {smooth}",
                    (x - x0).length() / reach,
                    kind(gs[0]),
                    kind(gs[1]),
                    kind(gs[2]),
                    touching.len()
                );
            }
        }
        (fits && (x - x0).length() < reach).then_some(x)
    }

    /// Marching tetrahedra on the sparse grid: vertices (on grid edges) and triangles facing
    /// into the cavity.
    /// `apart`: no grid corner within a fiftieth of a cell of the level set, so that no two
    /// vertices bunch up at a corner (for a cavity that keeps the triangles themselves).
    fn level_set(&self, apart: bool) -> (Vec<Vec3>, Vec<[u32; 3]>) {
        let Some((lo, hi)) = self.part.bounds() else {
            return (Vec::new(), Vec::new());
        };
        let h = self.h;
        let pad = Vec3::new(2.0 * h, 2.0 * h, 2.0 * h);
        let (lo, hi) = (lo - pad, hi + pad);
        let n: [usize; 3] = [0, 1, 2].map(|k| ((comp(hi, k) - comp(lo, k)) / h).ceil() as usize);
        let nb: [usize; 3] = n.map(|c| c.div_ceil(BLOCK));
        let pos =
            |i: usize, j: usize, k: usize| lo + Vec3::new(i as f64 * h, j as f64 * h, k as f64 * h);
        let cid = |i: usize, j: usize, k: usize| -> u64 {
            i as u64 + (n[0] as u64 + 1) * (j as u64 + (n[1] as u64 + 1) * k as u64)
        };
        let blocks: Vec<[usize; 3]> = (0..nb[2])
            .flat_map(|k| (0..nb[1]).flat_map(move |j| (0..nb[0]).map(move |i| [i, j, k])))
            .collect();
        let radius = BLOCK as f64 * h * 3f64.sqrt() * 0.5;
        // the distance is 1-Lipschitz: a block whose centre is farther from the level set than
        // its radius holds none of it (near an open face the cavity ends abruptly: keep those)
        let busy: Vec<[usize; 3]> = blocks
            .into_par_iter()
            .filter(|b| {
                let c = pos(
                    b[0] * BLOCK + BLOCK / 2,
                    b[1] * BLOCK + BLOCK / 2,
                    b[2] * BLOCK + BLOCK / 2,
                );
                if std::env::var_os("NURBIX_ERODE_ALL_BLOCKS").is_some()
                    || self.phi(c).abs() <= radius + h
                {
                    return true;
                }
                self.has_open && self.nearest(c, Among::Open).d2.sqrt() <= radius + h + self.beyond
            })
            .collect();
        const TETS: [[usize; 4]; 6] = [
            [0, 1, 3, 7],
            [0, 3, 2, 7],
            [0, 2, 6, 7],
            [0, 6, 4, 7],
            [0, 4, 5, 7],
            [0, 5, 1, 7],
        ];
        let pieces: Vec<BlockMesh> = busy
            .par_iter()
            .map(|b| {
                let (i0, j0, k0) = (b[0] * BLOCK, b[1] * BLOCK, b[2] * BLOCK);
                let (ni, nj, nk) = (
                    BLOCK.min(n[0] - i0),
                    BLOCK.min(n[1] - j0),
                    BLOCK.min(n[2] - k0),
                );
                let at = |di: usize, dj: usize, dk: usize| di + (ni + 1) * (dj + (nj + 1) * dk);
                let mut vals = vec![0.0; (ni + 1) * (nj + 1) * (nk + 1)];
                for dk in 0..=nk {
                    for dj in 0..=nj {
                        for di in 0..=ni {
                            let v = self.phi_grid(pos(i0 + di, j0 + dj, k0 + dk));
                            // no corner exactly on the level set
                            let least = if apart { 0.02 * self.h } else { 1e-300 };
                            vals[at(di, dj, dk)] = if v.abs() >= least {
                                v
                            } else if v > 0.0 {
                                least
                            } else {
                                -least
                            };
                        }
                    }
                }
                let mut vs: Vec<(Key, Vec3)> = Vec::new();
                let mut ts: Vec<[Key; 3]> = Vec::new();
                for dk in 0..nk {
                    for dj in 0..nj {
                        for di in 0..ni {
                            let corner = |c: usize| {
                                let (x, y, z) =
                                    (di + (c & 1), dj + ((c >> 1) & 1), dk + ((c >> 2) & 1));
                                (
                                    cid(i0 + x, j0 + y, k0 + z),
                                    pos(i0 + x, j0 + y, k0 + z),
                                    vals[at(x, y, z)],
                                )
                            };
                            let cs: [(u64, Vec3, f64); 8] = std::array::from_fn(corner);
                            let pos_count = cs.iter().filter(|c| c.2 > 0.0).count();
                            if pos_count == 0 || pos_count == 8 {
                                continue;
                            }
                            for tet in TETS {
                                march_tet(tet.map(|c| cs[c]), &mut vs, &mut ts);
                            }
                        }
                    }
                }
                // each point once in the block (a corner is in up to 24 of its tetrahedra)
                let mut index: HashMap<Key, u32> = HashMap::with_capacity(vs.len() / 4);
                let mut own: Vec<(Key, Vec3)> = Vec::with_capacity(vs.len() / 4);
                for (k, p) in vs {
                    index.entry(k).or_insert_with(|| {
                        own.push((k, p));
                        (own.len() - 1) as u32
                    });
                }
                let ts = ts.into_iter().map(|t3| t3.map(|k| index[&k])).collect();
                (own, ts)
            })
            .collect();
        let mut index: HashMap<Key, u32> = HashMap::new();
        let mut verts: Vec<Vec3> = Vec::new();
        let mut tris: Vec<[u32; 3]> = Vec::new();
        for (vs, ts) in pieces {
            let all: Vec<u32> = vs
                .into_iter()
                .map(|(k, p)| {
                    *index.entry(k).or_insert_with(|| {
                        verts.push(p);
                        (verts.len() - 1) as u32
                    })
                })
                .collect();
            tris.extend(ts.into_iter().map(|t3| t3.map(|k| all[k as usize])));
        }
        (verts, tris)
    }
}

/// Whether a triangle of a face's tessellation (with the parameters of its vertices) stands
/// off the face by more than `tol` at its centre.
fn strays(f: &Face, (m, uvs): &(nurbix_mesh::TriMesh, Vec<(f64, f64)>), tol: f64) -> bool {
    if matches!(f.surface, Surface::Plane(_) | Surface::Mesh(_)) {
        return false;
    }
    m.triangles.iter().any(|t3| {
        let c = t3
            .iter()
            .fold(Vec3::ZERO, |a, &i| a + m.vertices[i as usize])
            / 3.0;
        let (u, v) = t3.iter().fold((0.0, 0.0), |a, &i| {
            let q = uvs[i as usize];
            (a.0 + q.0 / 3.0, a.1 + q.1 / 3.0)
        });
        (f.surface.point(u, v) - c).length() > tol
    })
}

/// Points where three or more elements meet that lie within `tol` of each other and share two
/// of their elements are one point: four elements meeting at a point (two smooth seams
/// crossing) come out as two triples a hair apart, joined by a border between two offsets
/// that only touch there (and so wander off between them). That border collapses into the
/// point, as does a border edge shorter than `tol` at such a point. The triangles there are
/// rewritten in place (those that collapse dropped); nothing changes when the result would not
/// stay a closed manifold. Gives the count of points merged away.
fn merge_junctions(
    verts: &[Vec3],
    tris: &mut Vec<[u32; 3]>,
    gens: &mut Vec<Gen>,
    tol: f64,
) -> usize {
    // most vertices see one element: only those on a border between two (numbered in `bid`,
    // back in `bverts`) get a list, and only edges between two of them can be borders
    let mut first: Vec<Option<Gen>> = vec![None; verts.len()];
    let mut bid = vec![u32::MAX; verts.len()];
    let mut bverts: Vec<u32> = Vec::new();
    for (t3, &g) in tris.iter().zip(gens.iter()) {
        for &v in t3 {
            match first[v as usize] {
                None => first[v as usize] = Some(g),
                Some(f) if f != g && bid[v as usize] == u32::MAX => {
                    bid[v as usize] = bverts.len() as u32;
                    bverts.push(v);
                }
                _ => {}
            }
        }
    }
    let mut labels: Vec<Vec<Gen>> = vec![Vec::new(); bverts.len()];
    // per edge between two border points: how often used, and by which (first two) triangles
    let mut users: HashMap<(u32, u32), (u32, [u32; 2])> = HashMap::new();
    for (i, (t3, &g)) in tris.iter().zip(gens.iter()).enumerate() {
        for k in 0..3 {
            let (a, b) = (t3[k], t3[(k + 1) % 3]);
            let ia = bid[a as usize];
            if ia == u32::MAX {
                continue;
            }
            let l = &mut labels[ia as usize];
            if !l.contains(&g) {
                l.push(g);
            }
            if bid[b as usize] != u32::MAX {
                let e = users.entry(ekey(a, b)).or_insert((0, [0; 2]));
                if e.0 < 2 {
                    e.1[e.0 as usize] = i as u32;
                }
                e.0 += 1;
            }
        }
    }
    let junction = |v: u32| labels[bid[v as usize] as usize].len() >= 3;
    // the elements on either side of a border edge, in order
    let sides = |&(c, [x, y]): &(u32, [u32; 2])| {
        let (gx, gy) = (gens[x as usize], gens[y as usize]);
        (c == 2 && gx != gy).then(|| (gx.min(gy), gx.max(gy)))
    };
    type Pair = (Gen, Gen);
    let mut border_adj: Vec<Vec<(u32, Pair)>> = vec![Vec::new(); bverts.len()];
    for (&(a, b), u) in &users {
        if let Some(pair) = sides(u) {
            border_adj[bid[a as usize] as usize].push((b, pair));
            border_adj[bid[b as usize] as usize].push((a, pair));
        }
    }
    // union–find over the border points
    let mut parent: Vec<u32> = (0..bverts.len() as u32).collect();
    fn find(parent: &mut [u32], mut v: u32) -> u32 {
        while parent[v as usize] != v {
            parent[v as usize] = parent[parent[v as usize] as usize];
            v = parent[v as usize];
        }
        v
    }
    let unite = |parent: &mut Vec<u32>, a: u32, b: u32| {
        let (ra, rb) = (find(parent, bid[a as usize]), find(parent, bid[b as usize]));
        if ra != rb {
            parent[ra as usize] = rb;
        }
    };
    let js: Vec<u32> = bverts.iter().copied().filter(|&v| junction(v)).collect();
    let cell = tol.max(1e-300);
    let key = |p: Vec3| {
        (
            (p.x / cell).floor() as i64,
            (p.y / cell).floor() as i64,
            (p.z / cell).floor() as i64,
        )
    };
    let mut grid: HashMap<(i64, i64, i64), Vec<u32>> = HashMap::new();
    for &v in &js {
        grid.entry(key(verts[v as usize])).or_default().push(v);
    }
    for &a in &js {
        let k = key(verts[a as usize]);
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    let Some(near) = grid.get(&(k.0 + dx, k.1 + dy, k.2 + dz)) else {
                        continue;
                    };
                    for &b in near {
                        if b <= a || (verts[a as usize] - verts[b as usize]).length() >= tol {
                            continue;
                        }
                        let (la, lb) = (
                            &labels[bid[a as usize] as usize],
                            &labels[bid[b as usize] as usize],
                        );
                        let common: Vec<Gen> =
                            la.iter().copied().filter(|g| lb.contains(g)).collect();
                        if common.len() < 2 {
                            continue;
                        }
                        // the border between two of the shared elements from one to the other
                        for i in 0..common.len() {
                            for j in i + 1..common.len() {
                                let pair = (common[i].min(common[j]), common[i].max(common[j]));
                                let mut prev: HashMap<u32, u32> = HashMap::new();
                                let mut front = vec![a];
                                prev.insert(a, a);
                                for _ in 0..12 {
                                    let mut next = Vec::new();
                                    for &v in &front {
                                        for &(w, p) in &border_adj[bid[v as usize] as usize] {
                                            if p == pair && !prev.contains_key(&w) {
                                                prev.insert(w, v);
                                                next.push(w);
                                            }
                                        }
                                    }
                                    if prev.contains_key(&b) || next.is_empty() {
                                        break;
                                    }
                                    front = next;
                                }
                                if prev.contains_key(&b) {
                                    let mut v = b;
                                    while v != a {
                                        let u = prev[&v];
                                        unite(&mut parent, u, v);
                                        v = u;
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
    }
    for (&(a, b), u) in &users {
        // a short border edge with a junction at an end
        if sides(u).is_some()
            && (junction(a) || junction(b))
            && (verts[a as usize] - verts[b as usize]).length() < tol
        {
            unite(&mut parent, a, b);
        }
    }
    // each group becomes its junction with the most elements around it
    let mut groups: HashMap<u32, Vec<u32>> = HashMap::new();
    for i in 0..bverts.len() as u32 {
        let r = find(&mut parent, i);
        if r != i {
            groups.entry(r).or_insert_with(|| vec![r]).push(i);
        }
    }
    if groups.is_empty() {
        return 0;
    }
    let mut map: Vec<u32> = (0..verts.len() as u32).collect();
    let mut touched = vec![false; verts.len()];
    let mut merged = 0;
    for members in groups.values() {
        let keep = members
            .iter()
            .map(|&i| bverts[i as usize])
            .max_by_key(|&v| labels[bid[v as usize] as usize].len())
            .expect("group");
        touched[keep as usize] = true;
        for &i in members {
            let v = bverts[i as usize];
            if v != keep {
                map[v as usize] = keep;
                touched[v as usize] = true;
                merged += 1;
            }
        }
    }
    // only the edges at merged points change: still each used once each way?
    let at: Vec<usize> = (0..tris.len())
        .filter(|&i| tris[i].iter().any(|&v| touched[v as usize]))
        .collect();
    let flat = |t3: &[u32; 3]| t3[0] == t3[1] || t3[1] == t3[2] || t3[0] == t3[2];
    let mut uses: HashMap<(u32, u32), (u32, i32)> = HashMap::new();
    for &i in &at {
        let m = tris[i].map(|v| map[v as usize]);
        if flat(&m) {
            continue;
        }
        for k in 0..3 {
            let (a, b) = (m[k], m[(k + 1) % 3]);
            if touched[a as usize] || touched[b as usize] {
                let e = uses.entry(ekey(a, b)).or_default();
                e.0 += 1;
                e.1 += if a < b { 1 } else { -1 };
            }
        }
    }
    if uses.values().any(|&(c, d)| c != 2 || d != 0) {
        return 0;
    }
    for &i in &at {
        tris[i] = tris[i].map(|v| map[v as usize]);
    }
    let mut w = 0;
    for r in 0..tris.len() {
        if !flat(&tris[r]) {
            tris[w] = tris[r];
            gens[w] = gens[r];
            w += 1;
        }
    }
    tris.truncate(w);
    gens.truncate(w);
    merged
}

/// A level-set vertex: the grid edge (its two corners) it lies on.
type Key = (u64, u64);

/// The level set in one block of the grid: vertices and triangles by grid edge.
type BlockMesh = (Vec<(Key, Vec3)>, Vec<[u32; 3]>);

/// One triangle of the level set split along element changes: the new vertices inside it and
/// the pieces with their elements.
type SplitTriangle = (Vec<Vec3>, Vec<([Vref; 3], Gen)>);

/// One tetrahedron of marching tetrahedra: the triangles of the level set inside it, as keys of
/// the grid edges their vertices lie on, facing towards the positive side. The facing comes from
/// the tetrahedron's corners alone (the cut points may coincide).
fn march_tet(
    c: [(u64, Vec3, f64); 4],
    vs: &mut Vec<((u64, u64), Vec3)>,
    ts: &mut Vec<[(u64, u64); 3]>,
) {
    let inside: Vec<usize> = (0..4).filter(|&i| c[i].2 > 0.0).collect();
    let outside: Vec<usize> = (0..4).filter(|&i| c[i].2 <= 0.0).collect();
    if inside.is_empty() || outside.is_empty() {
        return;
    }
    let point = |a: usize, b: usize| -> ((u64, u64), Vec3) {
        let (ka, kb) = (c[a].0, c[b].0);
        let key = if ka < kb { (ka, kb) } else { (kb, ka) };
        let s = c[a].2 / (c[a].2 - c[b].2);
        (key, c[a].1 + (c[b].1 - c[a].1) * s)
    };
    let mut push = |p: [((u64, u64), Vec3); 3]| {
        vs.extend_from_slice(&p);
        ts.push([p[0].0, p[1].0, p[2].0]);
    };
    if inside.len() == 2 {
        let (i1, i2, o1, o2) = (inside[0], inside[1], outside[0], outside[1]);
        let q = [point(i1, o1), point(i1, o2), point(i2, o2), point(i2, o1)];
        // the facing of the cycle, measured on the cut through the edge midpoints
        let mid = |a: usize, b: usize| (c[a].1 + c[b].1) * 0.5;
        let m = [mid(i1, o1), mid(i1, o2), mid(i2, o2), mid(i2, o1)];
        let n = (m[2] - m[0]).cross(m[3] - m[1]);
        let towards = (c[i1].1 + c[i2].1) * 0.5 - (c[o1].1 + c[o2].1) * 0.5;
        if n.dot(towards) >= 0.0 {
            push([q[0], q[1], q[2]]);
            push([q[0], q[2], q[3]]);
        } else {
            push([q[0], q[2], q[1]]);
            push([q[0], q[3], q[2]]);
        }
        return;
    }
    // one corner alone on its side: the cut around it faces away from it when (j, k, l) turn
    // positively seen from it
    // towards the positive side: away from a lone negative corner, towards a lone positive one
    let want_away = inside.len() == 3;
    let (lone, others) = if inside.len() == 1 {
        (inside[0], outside)
    } else {
        (outside[0], inside)
    };
    let (j, k, l) = (others[0], others[1], others[2]);
    let o = c[lone].1;
    let away = (c[j].1 - o).dot((c[k].1 - o).cross(c[l].1 - o)) > 0.0;
    if away == want_away {
        push([point(lone, j), point(lone, k), point(lone, l)]);
    } else {
        push([point(lone, j), point(lone, l), point(lone, k)]);
    }
}

/// Bounding volume hierarchy over items with the given boxes (leaves of up to four).
fn build_bvh(boxes: &[(Vec3, Vec3)]) -> (Vec<Node>, Vec<u32>) {
    let centres: Vec<Vec3> = boxes.iter().map(|(l, h)| (*l + *h) * 0.5).collect();
    let mut order: Vec<u32> = (0..boxes.len() as u32).collect();
    let mut nodes: Vec<Node> = Vec::with_capacity(boxes.len() / 2 + 1);
    fn rec(
        order: &mut [u32],
        offset: usize,
        boxes: &[(Vec3, Vec3)],
        centres: &[Vec3],
        nodes: &mut Vec<Node>,
    ) -> u32 {
        let (mut lo, mut hi) = (
            Vec3::new(f64::MAX, f64::MAX, f64::MAX),
            Vec3::new(f64::MIN, f64::MIN, f64::MIN),
        );
        let (mut clo, mut chi) = (lo, hi);
        for &t in order.iter() {
            let (l, h) = boxes[t as usize];
            lo = vmin(lo, l);
            hi = vmax(hi, h);
            clo = vmin(clo, centres[t as usize]);
            chi = vmax(chi, centres[t as usize]);
        }
        let me = nodes.len() as u32;
        nodes.push(Node {
            lo,
            hi,
            a: offset as u32,
            b: order.len() as u32,
            leaf: true,
        });
        if order.len() <= 4 {
            return me;
        }
        let ext = chi - clo;
        let axis = if ext.x >= ext.y && ext.x >= ext.z {
            0
        } else if ext.y >= ext.z {
            1
        } else {
            2
        };
        let mid = order.len() / 2;
        order.select_nth_unstable_by(mid, |&x, &y| {
            comp(centres[x as usize], axis).total_cmp(&comp(centres[y as usize], axis))
        });
        let (l, r) = order.split_at_mut(mid);
        let a = rec(l, offset, boxes, centres, nodes);
        let b = rec(r, offset + mid, boxes, centres, nodes);
        nodes[me as usize] = Node {
            lo,
            hi,
            a,
            b,
            leaf: false,
        };
        me
    }
    if !boxes.is_empty() {
        rec(&mut order, 0, boxes, &centres, &mut nodes);
    } else {
        nodes.push(Node {
            lo: Vec3::ZERO,
            hi: Vec3::ZERO,
            a: 0,
            b: 0,
            leaf: true,
        });
    }
    (nodes, order)
}

/// A vertex of the split mesh: one of the level-set vertices or one made while splitting a
/// triangle (local to that triangle).
#[derive(Clone, Copy, Debug, PartialEq)]
enum Vref {
    Global(u32),
    Local(u32),
}

/// A polygon corner and the element of the side that starts at it.
type Corner = (Vref, Vec3, Gen);

impl Field<'_> {
    /// Split a convex polygon on the level set into triangles that each lie on one element.
    fn split_polygon(
        &self,
        poly: Vec<Corner>,
        depth: u32,
        locals: &mut Vec<Vec3>,
        out: &mut Vec<([Vref; 3], Gen)>,
        gave_up: &std::sync::atomic::AtomicUsize,
    ) {
        let n = poly.len();
        let fan = |pts: &[Corner], g: Gen, out: &mut Vec<([Vref; 3], Gen)>| {
            for k in 1..pts.len().saturating_sub(1) {
                out.push(([pts[0].0, pts[k].0, pts[k + 1].0], g));
            }
        };
        let mut labels: Vec<Gen> = poly.iter().map(|c| c.2).collect();
        labels.sort_unstable();
        labels.dedup();
        if labels.len() == 1 {
            fan(&poly, labels[0], out);
            return;
        }
        // corners where the side element changes
        let sw: Vec<usize> = (0..n)
            .filter(|&i| poly[(i + n - 1) % n].2 != poly[i].2)
            .collect();
        if labels.len() == 2 && sw.len() == 2 {
            let (i, j) = (sw[0], sw[1]);
            let first: Vec<Corner> = poly[i..=j].to_vec();
            let mut second: Vec<Corner> = poly[j..].to_vec();
            second.extend_from_slice(&poly[..=i]);
            fan(&first, poly[i].2, out);
            fan(&second, poly[j].2, out);
            return;
        }
        // a stretch of the boundary whose element is flanked by one same element on both sides
        // is a cap of that element: cut it off along the chord between its two ends (the
        // shortest such cap first) and split the rest
        if sw.len() >= 4 {
            let m = sw.len();
            let mut best: Option<(f64, usize)> = None;
            for k in 0..m {
                let own = poly[sw[k]].2;
                let (before, after) = (poly[sw[(k + m - 1) % m]].2, poly[sw[(k + 1) % m]].2);
                if before == after && before != own {
                    let d = (poly[sw[k]].1 - poly[sw[(k + 1) % m]].1).length();
                    if best.is_none_or(|b| d < b.0) {
                        best = Some((d, k));
                    }
                }
            }
            if let Some((_, k)) = best {
                let (i, j) = (sw[k], sw[(k + 1) % m]);
                let mut cap: Vec<Corner> = Vec::new();
                let mut x = i;
                loop {
                    cap.push(poly[x]);
                    if x == j {
                        break;
                    }
                    x = (x + 1) % n;
                }
                fan(&cap, poly[i].2, out);
                let mut rest: Vec<Corner> = Vec::new();
                let mut x = j;
                loop {
                    rest.push(poly[x]);
                    if x == i {
                        break;
                    }
                    x = (x + 1) % n;
                }
                // the chord back to the first corner belongs to the flanking element
                if let Some(last) = rest.last_mut() {
                    last.2 = poly[sw[(k + m - 1) % m]].2;
                }
                self.split_polygon(rest, depth, locals, out, gave_up);
                return;
            }
        }
        let centroid = poly.iter().fold(Vec3::ZERO, |s, c| s + c.1) / n as f64;
        let size = poly
            .iter()
            .map(|c| (c.1 - centroid).length())
            .fold(0.0, f64::max);
        let add_local = |p: Vec3, locals: &mut Vec<Vec3>| {
            locals.push(p);
            Vref::Local((locals.len() - 1) as u32)
        };
        if labels.len() == 3 && sw.len() == 3 {
            let gs = [poly[sw[0]].2, poly[sw[1]].2, poly[sw[2]].2];
            let found = self.triple(gs, centroid, 2.0 * size + 1e-9 * self.diag);
            count(if found.is_some() { 0 } else { 1 });
            if trace_on() && found.is_none() {
                eprintln!(
                    "erode:     no triple point for {gs:?} near {centroid:.4?} (size {size:.4})"
                );
            }
            if let Some(x) = found {
                let xr = add_local(x, locals);
                for k in 0..3 {
                    let (s, e) = (sw[k], sw[(k + 1) % 3]);
                    let mut piece: Vec<Corner> = vec![(xr, x, poly[s].2)];
                    let mut i = s;
                    loop {
                        piece.push(poly[i]);
                        if i == e {
                            break;
                        }
                        i = (i + 1) % n;
                    }
                    fan(&piece, poly[s].2, out);
                }
                return;
            }
        }
        let (cp, cg) = self.on_level(centroid);
        let cr = add_local(cp, locals);
        count(2);
        if depth >= 1 {
            count(3);
            gave_up.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
            if trace_on() {
                eprintln!(
                    "erode:     gave up splitting near {centroid:.4?}: {:?}",
                    poly.iter().map(|c| c.2).collect::<Vec<_>>()
                );
            }
            // give up refining: each side's element takes the triangle on it
            for i in 0..n {
                out.push(([cr, poly[i].0, poly[(i + 1) % n].0], poly[i].2));
            }
            return;
        }
        // spokes from the centre to every corner, with the element changes along them
        let spokes: Vec<Vec<Corner>> = poly
            .iter()
            .map(|c| {
                let near = self.on_level(c.1 + (cp - c.1) * 1e-3).1;
                let mut sw = Vec::new();
                self.switches(cp, cg, c.1, near, 0, &mut sw);
                // a spoke along a border flips back and forth: keep the net changes only
                // (A → B → A is no change), or the pieces on its two sides overlap
                let mut kept: Vec<(Vec3, Gen, Gen)> = Vec::new();
                let mut g = cg;
                for (p, next) in sw {
                    if next == g {
                        continue;
                    }
                    match kept.last() {
                        Some(&(_, before, _)) if before == next => {
                            kept.pop();
                        }
                        _ => kept.push((p, g, next)),
                    }
                    g = next;
                }
                let mut out: Vec<Corner> = Vec::with_capacity(kept.len() + 1);
                out.push((cr, cp, cg));
                for (p, _, next) in kept {
                    let r = add_local(p, locals);
                    out.push((r, p, next));
                }
                out
            })
            .collect();
        for i in 0..n {
            let j = (i + 1) % n;
            // centre → spoke i → corner i → corner j → spoke j back to the centre
            let mut piece: Vec<Corner> = spokes[i].clone();
            piece.push(poly[i]);
            let back = &spokes[j];
            let mut tail: Vec<Corner> = Vec::with_capacity(back.len());
            // corner j's side runs back along spoke j: each point takes the element of the
            // stretch between it and the next point towards the centre
            let mut pj = poly[j];
            pj.2 = back.last().map_or(pj.2, |c| c.2);
            tail.push(pj);
            for k in (1..back.len()).rev() {
                tail.push((back[k].0, back[k].1, back[k - 1].2));
            }
            piece.extend(tail);
            self.split_polygon(piece, depth + 1, locals, out, gave_up);
        }
    }
}

/// The cavity surface: vertices, triangles (facing into the cavity) and the element of each
/// triangle.
type Labelled = (Vec<Vec3>, Vec<[u32; 3]>, Vec<Gen>);

impl Field<'_> {
    /// The cavity surface without splitting any triangle: the level set's triangles, each
    /// given the element nearest its middle. The borders between elements then run along the triangles' edges, within a
    /// cell of where they are (a strip of an element thinner than a cell is not seen);
    /// they are moved onto the exact borders when the faces are rebuilt.
    fn cavity_mesh_labelled(&self) -> Labelled {
        // (the vertices stay where the level set has them, no two bunched up at a grid
        // corner: moved onto the offsets they would fold thin triangles over each other,
        // and the faces that stay triangles are these triangles)
        let (verts, tris) = self.level_set(true);
        let mut gens: Vec<Gen> = tris
            .par_iter()
            .map(|t3| {
                let [a, b, c] = t3.map(|v| verts[v as usize]);
                self.on_level((a + b + c) / 3.0).1
            })
            .collect();
        // a triangle two of whose neighbours agree on another element takes theirs: the
        // borders lose their single-triangle teeth (which fold back on themselves once
        // moved onto the exact border)
        let along = Along::new(verts.len(), &tris);
        for _ in 0..8 {
            let mut changed = 0;
            for (i, t3) in tris.iter().enumerate() {
                let mut around: Vec<Gen> = Vec::with_capacity(3);
                for k in 0..3 {
                    let (a, b) = (t3[k], t3[(k + 1) % 3]);
                    for o in along.from(a, b).chain(along.from(b, a)) {
                        if o as usize != i {
                            around.push(gens[o as usize]);
                        }
                    }
                }
                if around.iter().filter(|g| **g == gens[i]).count() >= 2 {
                    continue;
                }
                let other = around
                    .iter()
                    .find(|g| **g != gens[i] && around.iter().filter(|x| x == g).count() >= 2);
                if let Some(g) = other {
                    gens[i] = *g;
                    changed += 1;
                }
            }
            if changed == 0 {
                break;
            }
        }
        (verts, tris, gens)
    }

    /// The corners of a labelled cavity (vertices where three or more elements meet) moved from
    /// where the grid has them, up to a cell off, to where the elements' offsets meet: a face
    /// drawn through a corner off its surface leans over all of the triangles there. Corners
    /// that are one then (four elements at a point come out of the grid as two corners) are
    /// made one, and any that still falls on another vertex stays where it was. Gives the
    /// places the moved corners had before, by vertex.
    fn place_corners(
        &self,
        verts: &mut [Vec3],
        tris: &mut Vec<[u32; 3]>,
        gens: &mut Vec<Gen>,
    ) -> HashMap<u32, Vec3> {
        let mut around: Vec<Vec<Gen>> = vec![Vec::new(); verts.len()];
        for (t3, g) in tris.iter().zip(gens.iter()) {
            for &v in t3 {
                if !around[v as usize].contains(g) {
                    around[v as usize].push(*g);
                }
            }
        }
        let reach = 2.0 * self.h;
        let tol = (1e-6 * self.diag).max(3.0 * self.slack);
        let found: Vec<(usize, Option<Vec3>)> = around
            .par_iter()
            .enumerate()
            .filter(|(_, gs)| gs.len() >= 3)
            .map(|(v, gs)| {
                let p = verts[v];
                let n = gs.len().min(6);
                let mut best: Option<Vec3> = None;
                for i in 0..n {
                    for j in i + 1..n {
                        for k in j + 1..n {
                            let Some(q) = self.triple([gs[i], gs[j], gs[k]], p, reach) else {
                                continue;
                            };
                            let all = gs.iter().all(|&g| self.residual(g, q).0.abs() < tol);
                            let nearer = best.is_none_or(|b| (q - p).length() < (b - p).length());
                            if all && nearer {
                                best = Some(q);
                            }
                        }
                    }
                }
                (v, best)
            })
            .collect();
        let mut before: HashMap<u32, Vec3> = HashMap::new();
        for (v, q) in &found {
            if let Some(q) = q {
                before.insert(*v as u32, std::mem::replace(&mut verts[*v], *q));
            }
        }
        let merged = merge_junctions(verts, tris, gens, 0.01 * self.t);
        let used: HashSet<u32> = tris.iter().flatten().copied().collect();
        before.retain(|v, _| used.contains(v));
        let cell = 1e-4 * self.t;
        let key = |p: Vec3| [p.x, p.y, p.z].map(|x| (x / cell).round() as i64);
        let mut at: HashMap<[i64; 3], Vec<u32>> = HashMap::new();
        for &v in &used {
            at.entry(key(verts[v as usize])).or_default().push(v);
        }
        for v in at.values().filter(|l| l.len() > 1).flatten() {
            if let Some(p) = before.remove(v) {
                verts[*v as usize] = p;
            }
        }
        if trace_on() {
            eprintln!(
                "erode: labelled cavity: {} corners, {} placed, {merged} merged",
                found.len(),
                before.len()
            );
        }
        before
    }

    /// `None` when the exact faces will not close up: most points where three elements meet
    /// cannot be found (thin walls meeting in many small features), seen before the costly
    /// splitting, or the splitting gave up in many places.
    fn cavity_mesh(&self) -> Option<Labelled> {
        let trace = std::env::var_os("NURBIX_ERODE_TRACE").is_some();
        let clock = std::time::Instant::now();
        let (raw, tris) = self.level_set(false);
        if trace {
            eprintln!(
                "erode:   level set {} vertices at {:.2?}",
                raw.len(),
                clock.elapsed()
            );
            let mut count: HashMap<(u32, u32), i32> = HashMap::new();
            let mut dir: HashMap<(u32, u32), i32> = HashMap::new();
            for t3 in &tris {
                for k in 0..3 {
                    let (a, b) = (t3[k], t3[(k + 1) % 3]);
                    *count.entry(ekey(a, b)).or_default() += 1;
                    *dir.entry(ekey(a, b)).or_default() += if a < b { 1 } else { -1 };
                }
            }
            eprintln!(
                "erode:   level set check: {} open, {} shared by 3+, {} one-way",
                count.values().filter(|&&c| c == 1).count(),
                count.values().filter(|&&c| c > 2).count(),
                dir.values().filter(|&&c| c != 0).count()
            );
            for (k, _) in count.iter().filter(|(_, &c)| c == 1).take(6) {
                let (a, b) = (raw[k.0 as usize], raw[k.1 as usize]);
                eprintln!(
                    "erode:     open level-set edge {a:.4?} - {b:.4?}: phi {:.3e} / {:.3e}, grid phi {:.3e} / {:.3e}",
                    self.phi(a),
                    self.phi(b),
                    self.phi_grid(a),
                    self.phi_grid(b)
                );
            }
        }
        // the nearest element of every vertex
        let first: Vec<(Gen, Option<(u32, Vec3)>)> =
            raw.par_iter().map(|&p| self.classify(p)).collect();
        // look ahead: a triangle whose corners lie on three elements needs the point where the
        // three meet; when most of those cannot be found the faces will not close up
        let corners: Vec<([Gen; 3], Vec3, f64)> = tris
            .iter()
            .filter_map(|t3| {
                let g = t3.map(|v| first[v as usize].0);
                if g[0] == g[1] || g[1] == g[2] || g[0] == g[2] {
                    return None;
                }
                let p = t3.map(|v| raw[v as usize]);
                let c = (p[0] + p[1] + p[2]) / 3.0;
                let size = p.iter().map(|q| (*q - c).length()).fold(0.0, f64::max);
                Some((g, c, size))
            })
            .collect();
        let missing = corners
            .par_iter()
            .filter(|(g, c, size)| self.triple(*g, *c, 2.0 * size + 1e-9 * self.diag).is_none())
            .count();
        if trace {
            eprintln!(
                "erode:   look-ahead: {missing} of {} points of three not found at {:.2?} (singular {}, too far {}, off {})",
                corners.len(),
                clock.elapsed(),
                TRIPLE_MISS[0].load(std::sync::atomic::Ordering::Relaxed),
                TRIPLE_MISS[1].load(std::sync::atomic::Ordering::Relaxed),
                TRIPLE_MISS[2].load(std::sync::atomic::Ordering::Relaxed)
            );
        }
        if missing >= HOPELESS && 4 * missing > corners.len() {
            return None;
        }
        // every vertex onto the offset of its element
        let placed: Vec<(Vec3, Gen)> = raw
            .par_iter()
            .zip(first)
            .map(|(&p, c)| self.on_level_from(p, c))
            .collect();
        if trace {
            eprintln!("erode:   placed at {:.2?}", clock.elapsed());
        }
        let mut verts: Vec<Vec3> = placed.iter().map(|p| p.0).collect();
        let gen: Vec<Gen> = placed.iter().map(|p| p.1).collect();
        let n_raw = verts.len();
        // element changes along every edge between differently labelled vertices
        let mut need: Vec<(u32, u32)> = Vec::new();
        {
            let mut seen: HashSet<(u32, u32)> = HashSet::new();
            for t3 in &tris {
                for k in 0..3 {
                    let (a, b) = (t3[k], t3[(k + 1) % 3]);
                    if gen[a as usize] != gen[b as usize] && seen.insert(ekey(a, b)) {
                        need.push(ekey(a, b));
                    }
                }
            }
        }
        let found: Vec<Vec<(Vec3, Gen)>> = need
            .par_iter()
            .map(|&(a, b)| {
                let mut out = Vec::new();
                self.switches(
                    verts[a as usize],
                    gen[a as usize],
                    verts[b as usize],
                    gen[b as usize],
                    0,
                    &mut out,
                );
                out
            })
            .collect();
        if trace {
            eprintln!(
                "erode:   {} label changes at {:.2?}",
                need.len(),
                clock.elapsed()
            );
        }
        // switch vertices and side elements per edge, from the smaller vertex index
        let mut on_edge: HashMap<(u32, u32), (Vec<u32>, Vec<Gen>)> = HashMap::new();
        for (key, sw) in need.iter().zip(found) {
            // an element that dips across the edge for less than half a cell (A → B → A) is
            // left out: which side of the edge it belongs to cannot be told from the two
            // triangles, and the slight dip is not worth a separate piece
            let mut sw = sw;
            loop {
                let mut before = gen[key.0 as usize];
                let dip = (1..sw.len()).find(|&k| {
                    let found =
                        sw[k].1 == before && (sw[k].0 - sw[k - 1].0).length() < 0.5 * self.h;
                    before = sw[k - 1].1;
                    found
                });
                match dip {
                    Some(k) => {
                        sw.drain(k - 1..=k);
                    }
                    None => break,
                }
            }
            // two changes at one point (a narrow element ending at a point of three) are one
            let mut merged: Vec<(Vec3, Gen)> = Vec::with_capacity(sw.len());
            for (p, g) in sw {
                match merged.last_mut() {
                    Some(last) if (last.0 - p).length() <= 1e-5 * self.diag => last.1 = g,
                    _ => merged.push((p, g)),
                }
            }
            let mut ids = Vec::with_capacity(merged.len());
            let mut sides = vec![gen[key.0 as usize]];
            for (p, g) in merged {
                verts.push(p);
                ids.push((verts.len() - 1) as u32);
                sides.push(g);
            }
            if let Some(last) = sides.last_mut() {
                *last = gen[key.1 as usize];
            }
            on_edge.insert(*key, (ids, sides));
        }
        let gave_up = std::sync::atomic::AtomicUsize::new(0);
        let pieces: Vec<SplitTriangle> = tris
            .par_iter()
            .map(|t3| {
                let check = |out: &Vec<([Vref; 3], Gen)>, locals: &Vec<Vec3>, poly: &Vec<Corner>| {
                    if !trace {
                        return;
                    }
                    for (tv, g) in out {
                        for v in tv {
                            let p = match v {
                                Vref::Global(i) => verts[*i as usize],
                                Vref::Local(i) => locals[*i as usize],
                            };
                            let r = self.residual(*g, p).0.abs();
                            if r > 1e-3 * self.t {
                                let kind = match v {
                                    Vref::Global(i) if (*i as usize) < n_raw => {
                                        format!("level-set vertex {i} labelled {:?}", gen[*i as usize])
                                    }
                                    Vref::Global(i) => format!("switch vertex {i}"),
                                    Vref::Local(i) => format!("local vertex {i}"),
                                };
                                eprintln!(
                                    "erode:     off {g:?} by {r:.4} at {p:.4?} ({kind}); triangle {:?} labels {:?}; polygon {:?}",
                                    t3,
                                    t3.map(|v| gen[v as usize]),
                                    poly.iter().map(|c| (c.0, c.2)).collect::<Vec<_>>()
                                );
                                return;
                            }
                        }
                    }
                };
                let g = t3.map(|v| gen[v as usize]);
                let mut out = Vec::new();
                let mut locals = Vec::new();
                if g[0] == g[1] && g[1] == g[2] {
                    out.push((t3.map(Vref::Global), g[0]));
                    return (locals, out);
                }
                let mut poly: Vec<Corner> = Vec::new();
                for k in 0..3 {
                    let (a, b) = (t3[k], t3[(k + 1) % 3]);
                    match on_edge.get(&ekey(a, b)) {
                        Some((ids, sides)) => {
                            let fwd = a < b;
                            let m = ids.len();
                            poly.push((Vref::Global(a), verts[a as usize], if fwd { sides[0] } else { sides[m] }));
                            for s in 0..m {
                                let (id, side) = if fwd {
                                    (ids[s], sides[s + 1])
                                } else {
                                    (ids[m - 1 - s], sides[m - 1 - s])
                                };
                                poly.push((Vref::Global(id), verts[id as usize], side));
                            }
                        }
                        None => poly.push((Vref::Global(a), verts[a as usize], g[k])),
                    }
                }
                let kept = if trace { poly.clone() } else { Vec::new() };
                self.split_polygon(poly, 0, &mut locals, &mut out, &gave_up);
                check(&out, &locals, &kept);
                if trace {
                    // the pieces must tile the polygon: its sides once, inner edges both ways
                    let key = |v: Vref| match v {
                        Vref::Global(i) => (0u8, i),
                        Vref::Local(i) => (1u8, i),
                    };
                    type Side = ((u8, u32), (u8, u32));
                    let mut uses: HashMap<Side, i32> = HashMap::new();
                    for (t, _) in &out {
                        for k in 0..3 {
                            let (a, b) = (key(t[k]), key(t[(k + 1) % 3]));
                            *uses.entry((a, b)).or_default() += 1;
                        }
                    }
                    let n = kept.len();
                    let mut bad = Vec::new();
                    for k in 0..n {
                        let (a, b) = (key(kept[k].0), key(kept[(k + 1) % n].0));
                        if uses.get(&(a, b)).copied().unwrap_or(0) != 1 {
                            bad.push(format!("side {k} used {:?}", uses.get(&(a, b))));
                        }
                    }
                    for ((a, b), c) in &uses {
                        let on_side = (0..n).any(|k| {
                            key(kept[k].0) == *a && key(kept[(k + 1) % n].0) == *b
                        });
                        if !on_side && (*c != 1 || uses.get(&(*b, *a)).copied().unwrap_or(0) != 1)
                        {
                            bad.push(format!("inner {a:?}->{b:?} x{c}"));
                        }
                    }
                    if !bad.is_empty() {
                        eprintln!(
                            "erode:     bad split of {:?}: {:?}; polygon {:?}; pieces {:?}",
                            t3,
                            &bad[..bad.len().min(4)],
                            kept.iter().map(|c| (c.0, c.2)).collect::<Vec<_>>(),
                            out
                        );
                    }
                }
                (locals, out)
            })
            .collect();
        let gave_up = gave_up.into_inner();
        if trace {
            eprintln!(
                "erode:   split at {:.2?}, gave up in {gave_up} places",
                clock.elapsed()
            );
        }
        if gave_up >= HOPELESS {
            return None;
        }
        let mut out_tris: Vec<[u32; 3]> = Vec::new();
        let mut out_gen: Vec<Gen> = Vec::new();
        let mut source: Vec<usize> = Vec::new();
        for (mc, (locals, ts)) in pieces.into_iter().enumerate() {
            let base = verts.len() as u32;
            verts.extend(locals);
            for (t3, g) in ts {
                let ids = t3.map(|v| match v {
                    Vref::Global(i) => i,
                    Vref::Local(i) => base + i,
                });
                if ids[0] != ids[1] && ids[1] != ids[2] && ids[0] != ids[2] {
                    out_tris.push(ids);
                    out_gen.push(g);
                    source.push(mc);
                }
            }
        }
        if trace {
            let mut users: HashMap<(u32, u32), Vec<usize>> = HashMap::new();
            for (i, t3) in out_tris.iter().enumerate() {
                for k in 0..3 {
                    users
                        .entry(ekey(t3[k], t3[(k + 1) % 3]))
                        .or_default()
                        .push(i);
                }
            }
            for (e, us) in users.iter().filter(|(_, u)| u.len() > 2).take(3) {
                eprintln!(
                    "erode:     edge {e:?} ({:.4?} - {:.4?}) used by {:?}",
                    verts[e.0 as usize],
                    verts[e.1 as usize],
                    us.iter()
                        .map(|&i| (out_tris[i], out_gen[i], source[i], tris[source[i]]))
                        .collect::<Vec<_>>()
                );
            }
        }
        let merged = merge_junctions(&verts, &mut out_tris, &mut out_gen, 0.01 * self.t);
        if trace {
            eprintln!("erode:   {merged} junction points merged into others");
        }
        Some((verts, out_tris, out_gen))
    }

    /// The exact surface of the cavity faces nearest to `g`.
    fn surface_of(&self, g: Gen) -> Option<Surface> {
        let t = self.t;
        match g {
            Gen::Face(f) => self.offs[f as usize].moved(&self.part.faces[f as usize], t),
            Gen::Cap(f) => Some(self.part.faces[f as usize].surface.clone()),
            Gen::Vert(v) => Some(Surface::Sphere {
                frame: Frame::new(
                    self.brep_verts[v as usize],
                    Vec3::new(0.0, 0.0, 1.0),
                    Vec3::new(1.0, 0.0, 0.0),
                ),
                radius: t,
            }),
            Gen::Edge(e) => {
                let edge = &self.edges[e as usize];
                match &edge.curve {
                    Curve::Line { o, dir } => Some(Surface::Cylinder {
                        frame: Frame::new(*o, *dir, Vec3::new(1.0, 0.0, 0.0)),
                        radius: t,
                    }),
                    Curve::Circle { frame, radius } if *radius > t => Some(Surface::Torus {
                        frame: *frame,
                        major: *radius,
                        minor: t,
                    }),
                    _ => self.pipe_patch(e),
                }
            }
        }
    }

    /// A free-form pipe of radius `t` around edge `e`, over the angles between the inward normals
    /// of its two faces (with a margin).
    fn pipe_patch(&self, e: u32) -> Option<Surface> {
        let line = &self.edge_lines[e as usize];
        let faces = &self.edge_faces[e as usize];
        let [fa, fb] = faces[..] else { return None };
        let total: f64 = line.windows(2).map(|w| (w[1] - w[0]).length()).sum();
        if total <= 0.0 {
            return None;
        }
        let stations = ((total / (0.5 * self.t)).ceil() as usize).clamp(6, 40);
        let at = |s: f64| -> (Vec3, Vec3) {
            let mut left = s * total;
            for w in line.windows(2) {
                let l = (w[1] - w[0]).length();
                if left <= l || l == 0.0 {
                    let u = if l > 0.0 { left / l } else { 0.0 };
                    return (w[0] + (w[1] - w[0]) * u, unit(w[1] - w[0]));
                }
                left -= l;
            }
            let k = line.len() - 1;
            (line[k], unit(line[k] - line[k - 1]))
        };
        let m = 7;
        let mut grid = Vec::with_capacity(stations * m);
        for i in 0..stations {
            let s = i as f64 / (stations - 1) as f64;
            let (c, tan) = at(s);
            let inward = |f: u32| {
                let n = -self.offs[f as usize].eval(c).1;
                unit(n - tan * n.dot(tan))
            };
            let (da, db) = (inward(fa), inward(fb));
            let ang = da.dot(db).clamp(-1.0, 1.0).acos();
            let axis = unit(da.cross(db));
            let bi = axis.cross(da);
            for j in 0..m {
                let a = -0.25 * ang + 1.5 * ang * j as f64 / (m - 1) as f64;
                grid.push(c + (da * a.cos() + bi * a.sin()) * self.t);
            }
        }
        let s = nurbix_nurbs::fit::interpolate_surface(&grid, stations, m, 3, 3).ok()?;
        Some(Surface::nurbs(s))
    }
}

/// Hollow `part` with walls `thickness` thick by erosion (see the module documentation). The
/// faces in `open` do not get a wall: the cavity cuts through them. Fails when nothing of the
/// solid lies deeper than the wall. Where the exact faces of the cavity cannot all be found
/// (thin walls meeting in many small features), a closed solid gets its cavity as one face of
/// triangles instead.
pub fn shell_erode(part: &Part, thickness: f64, open: &[usize]) -> Result<Part, ShellError> {
    if thickness <= 0.0 || !thickness.is_finite() {
        return Err(ShellError::TooThick);
    }
    if open.iter().any(|&f| f >= part.faces.len()) {
        return Err(ShellError::NoSuchFace);
    }
    // one distance field serves the exact try and, should that fail, the cavity of triangles
    let clock = std::time::Instant::now();
    let mut field = Field::new(part, thickness, open)?;
    if std::env::var_os("NURBIX_ERODE_TRACE").is_some() {
        eprintln!("erode: distance field in {:.2?}", clock.elapsed());
    }
    match shell_exact(&field) {
        Err(ShellError::TooThick) => {}
        other => return other,
    }
    // the exact faces could not be split out of the level set: every triangle by the element
    // nearest it, exact faces where they close up and faces of triangles where they do not
    if std::env::var_os("NURBIX_ERODE_NO_LABELLED").is_none() {
        if let Ok(part) = shell_labelled(&field) {
            return Ok(part);
        }
    }
    if open.is_empty() {
        shell_triangles(&field)
    } else {
        shell_triangles_open(&mut field, open)
    }
}

/// [`shell_erode`] from the level set's triangles as they are, each given the element
/// nearest it ([`Field::cavity_mesh_labelled`]): every connected set of triangles of one
/// element becomes a face on that element's exact offset, its borders moved onto the exact
/// borders. Where the faces so made do not close up (thin fins of the cavity between walls
/// that face each other, where the borders cannot be placed), the exact face at fault is
/// given up to triangles, and the faces are made again — until the solid closes: exact
/// faces wherever they hold, faces of triangles (thinned out, their borders kept) in
/// between. `Err` where it does not close within a few rounds.
/// The share of the cavity's area (the faces after the solid's own) on exact faces.
fn exact_share(part: &Part, outer: usize) -> f64 {
    let p = TessParams::for_part(part);
    let mut area = [0.0f64; 2];
    for f in part.faces.iter().skip(outer) {
        if let Some(m) = crate::tess::tessellate_face(f, &p) {
            let a: f64 = (0..m.triangles.len())
                .map(|t| {
                    let [a, b, c] = m.triangle_vertices(t);
                    0.5 * (b - a).cross(c - a).length()
                })
                .sum();
            area[matches!(f.surface, Surface::Mesh(_)) as usize] += a;
        }
    }
    area[0] / (area[0] + area[1]).max(1e-300)
}

/// The labelled cavity (see [`shell_labelled_with`]); when less than half of it comes out
/// exact, again with the necks left to triangles from the start, the better kept (necks
/// started as triangles cost the faces near them where the rounds would have kept them, so
/// only a cavity that lost most of its faces is tried so). The corners are moved to where the
/// faces meet; where that does not close or costs many faces they are left on the grid.
fn shell_labelled(field: &Field) -> Result<Part, ShellError> {
    let outer = field.part.faces.len();
    let share =
        |made: &Result<Part, ShellError>| made.as_ref().map_or(0.0, |p| exact_share(p, outer));
    // (closed as it is shown, where the solid itself is)
    let closed = crate::shell::is_sound(field.part);
    let sound = |made: &Result<Part, ShellError>| {
        (made.as_ref()).is_ok_and(|p| !closed || crate::shell::is_sound(p))
    };
    let mut first = shell_labelled_with(field, false, true);
    let mut a = share(&first);
    let whole = sound(&first);
    if a < 0.9 || !whole {
        let plain = shell_labelled_with(field, false, false);
        let b = share(&plain);
        if !whole && sound(&plain) || b > a + 0.05 && (!whole || sound(&plain)) {
            (first, a) = (plain, b);
        }
    }
    if a >= 0.5 {
        return first;
    }
    match shell_labelled_with(field, true, false) {
        Ok(p) if exact_share(&p, outer) > a + 0.05 => Ok(p),
        _ => first,
    }
}

/// The cavity's level set, each triangle labelled by its nearest element, made faces: exact
/// where they close up, triangles where they do not (see the module). With `necks`, the
/// places where two facing walls' border cannot be placed start as triangles; with `corners`,
/// the points where three faces meet are moved to where they do (see [`Field::place_corners`]).
fn shell_labelled_with(field: &Field, necks: bool, corners: bool) -> Result<Part, ShellError> {
    let part = field.part;
    let diag = field.diag;
    let trace = std::env::var_os("NURBIX_ERODE_TRACE").is_some();
    let clock = std::time::Instant::now();
    let (mut verts, mut tris, mut gens) = field.cavity_mesh_labelled();
    if tris.is_empty() {
        return Err(ShellError::TooThick);
    }
    let mut placed_corners = match corners {
        true => field.place_corners(&mut verts, &mut tris, &mut gens),
        false => HashMap::new(),
    };
    let mut ids: HashMap<Gen, u32> = HashMap::new();
    let mut tag_gen: Vec<Gen> = Vec::new();
    let mut tags: Vec<u32> = Vec::with_capacity(gens.len());
    for g in &gens {
        let id = *ids.entry(*g).or_insert_with(|| {
            tag_gen.push(*g);
            (tag_gen.len() - 1) as u32
        });
        tags.push(id);
    }
    // all the labels given up to triangles share one tag: borders between them vanish
    let facets = tag_gen.len() as u32;
    let gen_of = |tag: u32| tag_gen.get(tag as usize).copied();
    let exact: Vec<Option<Surface>> = tag_gen.iter().map(|g| field.surface_of(*g)).collect();
    let marker = || {
        Surface::Mesh(Arc::new(crate::geom::MeshSurface {
            points: Vec::new(),
            tris: Vec::new(),
        }))
    };
    // (an element whose offset does not exist is triangles from the start; a cap, the hole
    // the cavity makes in an open face, never is)
    let mut faceted: HashSet<u32> = (0..facets)
        .filter(|&i| exact[i as usize].is_none() && !matches!(tag_gen[i as usize], Gen::Cap(_)))
        .collect();
    if (0..facets)
        .any(|i| exact[i as usize].is_none() && matches!(tag_gen[i as usize], Gen::Cap(_)))
    {
        return Err(ShellError::TooThick);
    }
    let mut mesh = nurbix_mesh::TriMesh {
        vertices: verts,
        normals: Vec::new(),
        triangles: tris,
    };
    let tri_area = |a: Vec3, b: Vec3, c: Vec3| 0.5 * (b - a).cross(c - a).length();
    let mut label_area = vec![0.0; tag_gen.len() + 1];
    for (t3, &tag) in mesh.triangles.iter().zip(&tags) {
        let [a, b, c] = t3.map(|v| mesh.vertices[v as usize]);
        label_area[tag as usize] += tri_area(a, b, c);
    }
    // necks: where two labels whose offsets cross meet but their border cannot be placed
    // (facing walls drawing together until the gap is about two walls: the cavity narrows
    // there to less than the grid), the triangles about the place start as triangles, so
    // that the two exact faces keep the rest of their regions instead of being given up whole
    if necks {
        let mut edge_tris: HashMap<(u32, u32), Vec<usize>> = HashMap::new();
        for (t, t3) in mesh.triangles.iter().enumerate() {
            for k in 0..3 {
                let (a, b) = (t3[k], t3[(k + 1) % 3]);
                edge_tris.entry((a.min(b), a.max(b))).or_default().push(t);
            }
        }
        let mut neck = vec![false; mesh.triangles.len()];
        for ((va, vb), ts) in &edge_tris {
            let [ta, tb] = ts[..] else { continue };
            let (a, b) = (tags[ta], tags[tb]);
            if a == b || a >= facets || b >= facets || faceted.contains(&a) || faceted.contains(&b)
            {
                continue;
            }
            let (ga, gb) = (tag_gen[a as usize], tag_gen[b as usize]);
            if matches!(ga, Gen::Cap(_)) || matches!(gb, Gen::Cap(_)) || field.touching(ga, gb) {
                continue;
            }
            let p = (mesh.vertices[*va as usize] + mesh.vertices[*vb as usize]) * 0.5;
            // facing walls: their offsets' normals nearly opposed there
            let (na, nb) = (field.residual(ga, p).1, field.residual(gb, p).1);
            let facing = unit(na).dot(unit(nb)) < -0.8;
            if facing && field.onto_border(ga, gb, p, 2.0 * field.h).is_none() {
                neck[ta] = true;
                neck[tb] = true;
            }
        }
        // and a ring round them
        let mut at_vertex = vec![false; mesh.vertices.len()];
        for (t, t3) in mesh.triangles.iter().enumerate() {
            if neck[t] {
                for &v in t3 {
                    at_vertex[v as usize] = true;
                }
            }
        }
        let mut n = 0;
        for (t, t3) in mesh.triangles.iter().enumerate() {
            if t3.iter().any(|&v| at_vertex[v as usize]) {
                let [a, b, c] = t3.map(|v| mesh.vertices[v as usize]);
                let area = tri_area(a, b, c);
                label_area[tags[t] as usize] -= area;
                label_area[facets as usize] += area;
                tags[t] = facets;
                n += 1;
            }
        }
        if trace {
            eprintln!("erode: labelled cavity: {n} triangles about necks start as triangles");
        }
    }
    let (m0, _) = tessellate_part(part, &TessParams::for_part(part));
    let solid = m0.signed_volume();
    // the volume the result should have: the solid's less what the level set encloses (not
    // with open faces: the cavity runs out through them, past where the level set ends)
    let expected =
        (!field.has_open && mesh.is_watertight()).then(|| solid - mesh.signed_volume().abs());
    let outer = part.faces.len();
    // whether faces close up: every edge of their triangles walked once each way, nothing
    // that would not mesh, and a volume the level set allows. Gives the volume, and the
    // edges walked otherwise with the faces whose triangles walk them.
    type Check = (
        f64,
        Vec<usize>,
        Vec<((u32, u32), Vec<u32>)>,
        nurbix_mesh::TriMesh,
    );
    let check = |out: &Part| -> Check {
        let (mut m, face_of, rep) =
            crate::tess::tessellate_part_tagged(out, &TessParams::for_part(out));
        let vol = m.signed_volume();
        m.weld(diag * 1e-5);
        let mut uses: HashMap<(u32, u32), (Vec<u32>, i32)> = HashMap::new();
        for (ti, t3) in m.triangles.iter().enumerate() {
            for k in 0..3 {
                let (a, b) = (t3[k], t3[(k + 1) % 3]);
                let e = uses.entry(ekey(a, b)).or_default();
                e.0.push(face_of[ti]);
                e.1 += if a < b { 1 } else { -1 };
            }
        }
        let bad = uses
            .into_iter()
            .filter(|(_, (who, d))| who.len() != 2 || *d != 0)
            .map(|(k, (who, _))| (k, who))
            .collect();
        let failed: Vec<usize> = rep.failures.iter().map(|f| f.0).collect();
        (vol, failed, bad, m)
    };
    // (the level set cuts the cavity's edges and corners off at the grid's size, where the
    // exact faces reach into them: a small cavity with many corners differs by more than a
    // few percent. Faces turned over show in the edges anyway)
    let cavity_area: f64 = label_area.iter().sum();
    let slack = |e: f64| 0.03 * (solid - e) + 0.05 * field.h * cavity_area;
    let sound = |vol: f64, failed: usize, bad: usize| {
        failed == 0
            && bad == 0
            && vol > 0.0
            && vol < solid
            && expected.is_none_or(|e| (vol - e).abs() <= slack(e))
    };
    for round in 0..18 {
        let round_tags: Vec<u32> = tags
            .iter()
            .map(|t| if faceted.contains(t) { facets } else { *t })
            .collect();
        let surf_list: Vec<Surface> = (0..=facets as usize)
            .map(|i| match exact.get(i) {
                Some(Some(s)) if !faceted.contains(&(i as u32)) => s.clone(),
                _ => marker(),
            })
            .collect();
        let place = |pts: &[Vec3], ta: u32, tb: u32| match (gen_of(ta), gen_of(tb)) {
            (Some(ga), Some(gb)) => field.place_chain_or(pts, ga, gb, true),
            _ => pts.to_vec(),
        };
        // a vertex between the faces of triangles and one exact face moves onto that face's
        // surface: the exact face's border lies on it (as its own surface must hold its
        // edges), and the triangles beside follow; with a third face between, onto the border
        // of the two exact ones
        let mut round_mesh = mesh.clone();
        {
            let mut around: Vec<[u32; 3]> = vec![[u32::MAX; 3]; mesh.vertices.len()];
            let mut crowded = vec![false; mesh.vertices.len()];
            for (t3, &tag) in mesh.triangles.iter().zip(&round_tags) {
                for &v in t3 {
                    let slot = &mut around[v as usize];
                    if slot.contains(&tag) {
                        continue;
                    }
                    match slot.iter().position(|x| *x == u32::MAX) {
                        Some(i) => slot[i] = tag,
                        None => crowded[v as usize] = true,
                    }
                }
            }
            let moved: Vec<(usize, Vec3)> = (0..mesh.vertices.len())
                .into_par_iter()
                .filter_map(|v| {
                    let tags = around[v];
                    if crowded[v] {
                        return None;
                    }
                    if tags[2] != u32::MAX {
                        let p = mesh.vertices[v];
                        let gs: Vec<Gen> = tags.iter().filter_map(|t| gen_of(*t)).collect();
                        let [a, b] = gs[..] else { return None };
                        let q = field.onto_border(a, b, p, 2.0 * field.h);
                        return q.map(|q| (v, q));
                    }
                    if !tags[..2].contains(&facets) {
                        return None;
                    }
                    let other = if tags[0] == facets { tags[1] } else { tags[0] };
                    let g = gen_of(other)?;
                    let p = mesh.vertices[v];
                    let q = field.project(g, p, None);
                    ((q - p).length() < 2.0 * field.h).then_some((v, q))
                })
                .collect();
            for (v, q) in moved {
                round_mesh.vertices[v] = q;
            }
        }
        let Ok((rebuilt, rebuilt_tags)) = rebuild_tagged(
            &round_mesh,
            &round_tags,
            &surf_list,
            diag * 1e-6,
            diag,
            Refine::With(&place),
            4.0 * field.h * field.h,
            None,
        ) else {
            return Err(ShellError::TooThick);
        };
        // caps become holes in their open faces, the rest is the inside of the wall
        let mut holes: HashMap<u32, Vec<Loop>> = HashMap::new();
        let mut inner: Vec<Face> = Vec::new();
        let mut inner_tag: Vec<u32> = Vec::new();
        for (face, tag) in rebuilt.into_iter().zip(rebuilt_tags) {
            match gen_of(tag) {
                Some(Gen::Cap(f)) => holes.entry(f).or_default().extend(face.loops),
                _ => {
                    inner.push(face);
                    inner_tag.push(tag);
                }
            }
        }
        if inner.is_empty() {
            return Err(ShellError::TooThick);
        }
        let mut faces: Vec<Face> = Vec::with_capacity(outer + inner.len());
        for (fi, f) in part.faces.iter().enumerate() {
            let mut f = f.clone();
            if let Some(ls) = holes.get(&(fi as u32)) {
                f.loops.extend(ls.iter().cloned());
            }
            faces.push(f);
        }
        faces.extend(inner);
        let face_colors = if part.face_colors.is_empty() {
            Vec::new()
        } else {
            let mut c = part.face_colors.clone();
            c.resize(faces.len(), None);
            c
        };
        let out = Part {
            name: part.name.clone(),
            faces,
            color: part.color,
            face_colors,
            names: Vec::new(),
            wires: Vec::new(),
        };
        let (vol, failed, bad, m) = check(&out);
        if trace {
            eprintln!(
                "erode: labelled cavity, round {round}: {} cavity faces ({} of triangles), {} failed, {} edges not walked once each way, volume {vol:.3} (expected {}) at {:.2?}",
                inner_tag.len(),
                inner_tag.iter().filter(|t| **t == facets).count(),
                failed.len(),
                bad.len(),
                expected.map_or("-".into(), |e| format!("{e:.3}")),
                clock.elapsed()
            );
            let c = |k: usize| PLACED[k].swap(0, std::sync::atomic::Ordering::Relaxed);
            if let Ok(mut m) = CHAIN_MISS.lock() {
                eprintln!("erode:   chain misses by pair: {:?}", *m);
                m.clear();
            }
            eprintln!(
                "erode:   chain points this round: no border {}, flat {}, unsettled {}, too far {}, placed {}, folds dropped {}",
                c(0), c(1), c(2), c(3), c(4), c(5)
            );
        }
        if sound(vol, failed.len(), bad.len()) {
            let out = thinned(field, out, &check, &sound, trace);
            if trace {
                let (m, face_of, _) =
                    crate::tess::tessellate_part_tagged(&out, &TessParams::for_part(&out));
                let mut area = [0.0f64; 2];
                for (t3, &f) in m.triangles.iter().zip(&face_of) {
                    if (f as usize) >= outer {
                        let [a, b, c] = t3.map(|v| m.vertices[v as usize]);
                        let facet = matches!(out.faces[f as usize].surface, Surface::Mesh(_));
                        area[facet as usize] += tri_area(a, b, c);
                    }
                }
                eprintln!(
                    "erode: labelled cavity closed: {:.1} % of its area on exact faces at {:.2?}",
                    100.0 * area[0] / (area[0] + area[1]).max(1e-300),
                    clock.elapsed()
                );
            }
            return Ok(out);
        }
        if clock.elapsed().as_secs_f64() > 120.0 {
            break;
        }
        // corners moved to where their faces meet that stand by what does not close go back
        // first: at a corner the grid does not tell (faces all but touching) it puts faces'
        // corners in another order than they have
        let back: Vec<u32> = {
            let ends: Vec<Vec3> = bad
                .iter()
                .flat_map(|((a, b), _)| [m.vertices[*a as usize], m.vertices[*b as usize]])
                .collect();
            let lost: HashSet<u32> = failed
                .iter()
                .filter(|f| **f >= outer)
                .map(|f| inner_tag[*f - outer])
                .collect();
            let of_lost: HashSet<u32> = (mesh.triangles.iter().zip(&round_tags))
                .filter(|(_, t)| lost.contains(t))
                .flat_map(|(t3, _)| *t3)
                .collect();
            let near = |p: Vec3| ends.iter().any(|q| (*q - p).length() < 2.0 * field.h);
            (placed_corners.iter())
                .filter(|(v, was)| {
                    of_lost.contains(v) || near(**was) || near(mesh.vertices[**v as usize])
                })
                .map(|(v, _)| *v)
                .collect()
        };
        if !back.is_empty() {
            if trace {
                eprintln!("erode: labelled cavity: {} corners put back", back.len());
            }
            for v in back {
                if let Some(p) = placed_corners.remove(&v) {
                    mesh.vertices[v as usize] = p;
                }
            }
            continue;
        }
        // every face that could not be meshed is given up to triangles, and at each bad
        // edge the exact face at fault: one whose boundary runs there but whose triangles do
        // not reach it (its loops did not come out as its region), else the smallest of
        // those whose triangles meet there
        let before = faceted.len();
        if trace && std::env::var_os("NURBIX_ERODE_VICTIMS").is_some() {
            // the bad edges by the kinds of faces about them
            let mut kinds: HashMap<String, usize> = HashMap::new();
            for (_, who) in &bad {
                let k: Vec<&str> = who
                    .iter()
                    .map(|f| {
                        let fi = *f as usize;
                        if fi < outer {
                            "outer"
                        } else if inner_tag[fi - outer] == facets {
                            "facets"
                        } else {
                            "exact"
                        }
                    })
                    .collect();
                let mut k = k;
                k.sort();
                *kinds.entry(format!("{k:?}")).or_default() += 1;
            }
            eprintln!("erode:   round {round} bad edges by faces about them: {kinds:?}");
        }
        let exact_tag = |f: u32| -> Option<u32> {
            ((f as usize) >= outer)
                .then(|| inner_tag[f as usize - outer])
                .filter(|t| *t != facets && !matches!(gen_of(*t), Some(Gen::Cap(_))))
        };
        for fi in &failed {
            if let Some(t) = exact_tag(*fi as u32) {
                faceted.insert(t);
            }
        }
        let bits = |p: Vec3| [p.x.to_bits(), p.y.to_bits(), p.z.to_bits()];
        let mut along: HashMap<([u64; 3], [u64; 3]), Vec<u32>> = HashMap::new();
        let defl = TessParams::for_part(&out).deflection;
        for (fi, f) in out.faces.iter().enumerate().skip(outer) {
            for ce in f.loops.iter().flat_map(|l| &l.coedges) {
                for w in ce.edge.polyline(defl).windows(2) {
                    let (a, b) = (bits(w[0]), bits(w[1]));
                    along
                        .entry((a.min(b), a.max(b)))
                        .or_default()
                        .push(fi as u32);
                }
            }
        }
        for ((a, b), who) in &bad {
            let (pa, pb) = (bits(m.vertices[*a as usize]), bits(m.vertices[*b as usize]));
            let missing: Vec<u32> = along
                .get(&(pa.min(pb), pa.max(pb)))
                .into_iter()
                .flatten()
                .filter(|f| !who.contains(f))
                .filter_map(|f| exact_tag(*f))
                .collect();
            if trace && round == 0 && std::env::var_os("NURBIX_ERODE_VICTIMS").is_some() {
                for f in along
                    .get(&(pa.min(pb), pa.max(pb)))
                    .into_iter()
                    .flatten()
                    .filter(|f| !who.contains(f))
                {
                    let face = &out.faces[*f as usize];
                    let defl = TessParams::for_part(&out).deflection;
                    let mut prev = None;
                    let mut worst = (0.0f64, Vec3::ZERO);
                    for q in face.loops.iter().flat_map(|l| l.polyline(defl)) {
                        let uv = face.surface.inverse(q, prev);
                        prev = Some(uv);
                        let m = (face.surface.point(uv.0, uv.1) - q).length();
                        if m > worst.0 {
                            worst = (m, q);
                        }
                    }
                    let miss = worst.0;
                    let kind = match &face.surface {
                        Surface::Offset { base, .. } => {
                            format!("offset of {:?}", std::mem::discriminant(&**base))
                        }
                        s => format!("{:?}", std::mem::discriminant(s)),
                    };
                    eprintln!(
                        "erode:     not reaching its edge: face {f} ({kind}), {} loops {:?}, periods {:?} {:?}, border off its surface by {miss:.3e} (h {:.3})",
                        face.loops.len(),
                        crate::tess::diagnose_loops(face, defl),
                        face.surface.period_u(),
                        face.surface.period_v(),
                        field.h
                    );
                }
            }
            let victims: Vec<u32> = if missing.is_empty() {
                who.iter()
                    .filter_map(|f| exact_tag(*f))
                    .min_by(|x, y| label_area[*x as usize].total_cmp(&label_area[*y as usize]))
                    .into_iter()
                    .collect()
            } else {
                missing
            };
            faceted.extend(victims);
        }
        if trace && std::env::var_os("NURBIX_ERODE_VICTIMS").is_some() {
            let mut kinds: HashMap<String, usize> = HashMap::new();
            for t in faceted.iter().filter(|t| **t != facets) {
                let Some(f) = inner_tag
                    .iter()
                    .position(|x| x == t)
                    .map(|i| &out.faces[outer + i])
                else {
                    continue;
                };
                let why = match crate::tess::try_tessellate_face(f, &TessParams::for_part(&out)) {
                    Ok(_) => "meshes".to_string(),
                    Err(e) => e.to_string(),
                };
                let kind = match &f.surface {
                    Surface::Offset { base, .. } => {
                        format!("offset of {:?}", std::mem::discriminant(&**base))
                    }
                    s => format!("{:?}", std::mem::discriminant(s)),
                };
                *kinds.entry(format!("{kind}: {why}")).or_default() += 1;
            }
            eprintln!("erode:   round {round} faceted so far: {kinds:?}");
        }
        if faceted.len() == before {
            break;
        }
    }
    Err(ShellError::TooThick)
}

/// The faces of triangles of a closed hybrid cavity thinned out (as few triangles as keep
/// within a twentieth of the wall), their borders kept point for point. Where the cavity
/// pinches, two sheets of its triangles lie closer than that: the thinned result then no
/// longer closes soundly, and a finer tolerance is tried; the result as it was where none
/// does.
fn thinned<C>(
    field: &Field,
    out: Part,
    check: &C,
    sound: &dyn Fn(f64, usize, usize) -> bool,
    trace: bool,
) -> Part
where
    C: Fn(
        &Part,
    ) -> (
        f64,
        Vec<usize>,
        Vec<((u32, u32), Vec<u32>)>,
        nurbix_mesh::TriMesh,
    ),
{
    let outer = field.part.faces.len();
    // each face of triangles with its border marked
    let pieces: Vec<(usize, nurbix_mesh::TriMesh, Vec<bool>)> = out
        .faces
        .iter()
        .enumerate()
        .skip(outer)
        .filter_map(|(fi, f)| {
            let Surface::Mesh(ms) = &f.surface else {
                return None;
            };
            let m = nurbix_mesh::TriMesh {
                vertices: ms.points.clone(),
                normals: Vec::new(),
                triangles: ms.tris.clone(),
            };
            let mut uses: HashMap<(u32, u32), usize> = HashMap::new();
            for t3 in &m.triangles {
                for k in 0..3 {
                    *uses.entry(ekey(t3[k], t3[(k + 1) % 3])).or_default() += 1;
                }
            }
            let mut keep = vec![false; m.vertices.len()];
            for ((a, b), n) in uses {
                if n != 2 {
                    keep[a as usize] = true;
                    keep[b as usize] = true;
                }
            }
            Some((fi, m, keep))
        })
        .collect();
    if pieces.is_empty() {
        return out;
    }
    let before: usize = pieces.iter().map(|p| p.1.triangles.len()).sum();
    // places where a thinned result did not close: the triangles near them stay as they are
    let mut pinches: Vec<Vec3> = Vec::new();
    let reach = 3.0 * field.h;
    let mut attempts = vec![0.05; 4];
    attempts.extend([0.01, 0.002]);
    for share in attempts {
        let mut lean = out.clone();
        let mut after = 0;
        for (fi, m, keep) in &pieces {
            let keep: Vec<bool> = keep
                .iter()
                .zip(&m.vertices)
                .map(|(k, p)| *k || pinches.iter().any(|q| (*q - *p).length() < reach))
                .collect();
            let thin = m.decimate_keeping(share * field.t, &keep);
            after += thin.triangles.len();
            lean.faces[*fi].surface = Surface::Mesh(Arc::new(crate::geom::MeshSurface {
                points: thin.vertices,
                tris: thin.triangles,
            }));
        }
        let (vol, failed, bad, m) = check(&lean);
        let ok = sound(vol, failed.len(), bad.len());
        if trace {
            eprintln!(
                "erode: labelled cavity: faces of triangles thinned within {share} of the wall ({} places kept): {before} -> {after} triangles, {}",
                pinches.len(),
                if ok { "kept" } else { "not sound" }
            );
        }
        if ok {
            return lean;
        }
        pinches.extend(
            bad.iter()
                .map(|((a, b), _)| (m.vertices[*a as usize] + m.vertices[*b as usize]) * 0.5),
        );
    }
    out
}

/// [`shell_erode`] with a cavity of triangles: the level set at the wall thickness (closed
/// where thinner than a cell) as one face. For a solid whose cavity the exact faces cannot
/// be found for: still hollow, with walls as thick as asked, its inside faceted.
fn shell_triangles(field: &Field) -> Result<Part, ShellError> {
    let (part, thickness) = (field.part, field.t);
    let trace = std::env::var_os("NURBIX_ERODE_TRACE").is_some();
    let clock = std::time::Instant::now();
    let (mut points, tris) = field.level_set(true);
    if tris.is_empty() {
        return Err(ShellError::TooThick);
    }
    field.smooth_closing(&mut points, &tris);
    // as few triangles as keep the surface within a twentieth of the wall
    let full = nurbix_mesh::TriMesh {
        vertices: points,
        normals: Vec::new(),
        triangles: tris,
    };
    let lean = full.decimate(0.05 * thickness);
    if trace {
        eprintln!(
            "erode: triangle cavity: {} triangles, {} after simplifying at {:.2?}",
            full.triangles.len(),
            lean.triangles.len(),
            clock.elapsed()
        );
    }
    let (points, tris) = (lean.vertices, lean.triangles);
    let mut faces = part.faces.clone();
    faces.push(Face {
        surface: Surface::Mesh(Arc::new(crate::geom::MeshSurface { points, tris })),
        same_sense: true,
        loops: Vec::new(),
    });
    let face_colors = if part.face_colors.is_empty() {
        Vec::new()
    } else {
        let mut c = part.face_colors.clone();
        c.resize(faces.len(), None);
        c
    };
    let out = Part {
        name: part.name.clone(),
        faces,
        color: part.color,
        face_colors,
        names: Vec::new(),
        wires: Vec::new(),
    };
    let (mut m, rep) = tessellate_part(&out, &TessParams::for_part(&out));
    let vol = m.signed_volume();
    m.weld(field.diag * 1e-5);
    let (m0, _) = tessellate_part(part, &TessParams::for_part(part));
    if trace {
        eprintln!(
            "erode: triangle cavity: failed faces {}, watertight {}, volume {vol:.3} of {:.3} at {:.2?}",
            rep.failed_faces,
            m.is_watertight(),
            m0.signed_volume(),
            clock.elapsed()
        );
    }
    if rep.failed_faces > 0 || !m.is_watertight() || vol <= 0.0 || vol >= m0.signed_volume() {
        return Err(ShellError::TooThick);
    }
    Ok(out)
}

/// [`shell_triangles`] with faces left open: the cavity of triangles reaches through the open
/// faces and a little past them; cut where it leaves the solid, its border runs along the open
/// faces, which get their holes there.
fn shell_triangles_open(field: &mut Field, open: &[usize]) -> Result<Part, ShellError> {
    let (part, thickness) = (field.part, field.t);
    let trace = std::env::var_os("NURBIX_ERODE_TRACE").is_some();
    field.beyond = 3.0 * field.h;
    let (mut points, tris) = field.level_set(true);
    if tris.is_empty() {
        return Err(ShellError::TooThick);
    }
    field.smooth_closing(&mut points, &tris);
    let full = nurbix_mesh::TriMesh {
        vertices: points,
        normals: Vec::new(),
        triangles: tris,
    };
    let lean = full.decimate(0.05 * thickness);
    if trace {
        eprintln!(
            "erode: open cavity of triangles: {} triangles, {} after simplifying",
            full.triangles.len(),
            lean.triangles.len()
        );
    }
    // which corners lie in the solid; where an edge leaves it, the point of the open face
    let inside = |p: Vec3| {
        let h = field.nearest(p, Among::All);
        h.tri != u32::MAX && field.inside(p, &h)
    };
    let ins: Vec<bool> = lean.vertices.par_iter().map(|&p| inside(p)).collect();
    let mut crossing_edges: Vec<(u32, u32)> = Vec::new();
    {
        let mut seen: HashSet<(u32, u32)> = HashSet::new();
        for t in &lean.triangles {
            for k in 0..3 {
                let (a, b) = (t[k], t[(k + 1) % 3]);
                if ins[a as usize] != ins[b as usize] && seen.insert(ekey(a, b)) {
                    crossing_edges.push(ekey(a, b));
                }
            }
        }
    }
    let found: Vec<(Vec3, u32)> = crossing_edges
        .par_iter()
        .map(|&(a, b)| {
            let (mut p_in, mut p_out) = (lean.vertices[a as usize], lean.vertices[b as usize]);
            if !ins[a as usize] {
                std::mem::swap(&mut p_in, &mut p_out);
            }
            for _ in 0..40 {
                let m = (p_in + p_out) * 0.5;
                if inside(m) {
                    p_in = m;
                } else {
                    p_out = m;
                }
            }
            let q = (p_in + p_out) * 0.5;
            let h = field.nearest(q, Among::All);
            let f = field.tags[h.tri as usize];
            let face = &part.faces[f as usize];
            let (u, v) = face.surface.inverse(q, None);
            (face.surface.point(u, v), f)
        })
        .collect();
    let mut points = lean.vertices.clone();
    let mut on_face: HashMap<u32, u32> = HashMap::new();
    let mut cut: HashMap<(u32, u32), u32> = HashMap::new();
    for (&key, (p, f)) in crossing_edges.iter().zip(found) {
        points.push(p);
        let i = (points.len() - 1) as u32;
        cut.insert(key, i);
        on_face.insert(i, f);
    }
    // the triangles in the solid, cut ones trimmed; the cuts in order around each hole
    let mut kept: Vec<[u32; 3]> = Vec::new();
    let mut next: HashMap<u32, u32> = HashMap::new();
    for t in &lean.triangles {
        let n_in = t.iter().filter(|&&v| ins[v as usize]).count();
        if n_in == 3 {
            kept.push(*t);
            continue;
        }
        if n_in == 0 {
            continue;
        }
        // start the corners at the first one of the side with the single corner
        let lone_in = n_in == 1;
        let r = (0..3).find(|&k| ins[t[k] as usize] == lone_in).unwrap_or(0);
        let (a, b, c) = (t[r], t[(r + 1) % 3], t[(r + 2) % 3]);
        let (pab, pca) = (cut[&ekey(a, b)], cut[&ekey(c, a)]);
        if lone_in {
            kept.push([a, pab, pca]);
            next.insert(pab, pca);
        } else {
            kept.push([b, c, pca]);
            kept.push([b, pca, pab]);
            next.insert(pca, pab);
        }
    }
    let mut loops_pts: Vec<Vec<u32>> = Vec::new();
    let mut used: HashSet<u32> = HashSet::new();
    let mut starts: Vec<u32> = next.keys().copied().collect();
    starts.sort_unstable();
    for s in starts {
        if used.contains(&s) {
            continue;
        }
        let mut ring = vec![s];
        used.insert(s);
        let mut cur = s;
        loop {
            let Some(&n) = next.get(&cur) else {
                return Err(ShellError::TooThick);
            };
            if n == s {
                break;
            }
            if !used.insert(n) {
                return Err(ShellError::TooThick);
            }
            ring.push(n);
            cur = n;
        }
        loops_pts.push(ring);
    }
    // the cavity: its own corners only
    let mut index: HashMap<u32, u32> = HashMap::new();
    let mut own: Vec<Vec3> = Vec::new();
    let tris: Vec<[u32; 3]> = kept
        .iter()
        .map(|t| {
            t.map(|v| {
                *index.entry(v).or_insert_with(|| {
                    own.push(points[v as usize]);
                    (own.len() - 1) as u32
                })
            })
        })
        .collect();
    let mut faces = part.faces.clone();
    let mut cavity_loops = Vec::new();
    for ring in &loops_pts {
        let mut pts: Vec<Vec3> = ring.iter().map(|&i| points[i as usize]).collect();
        pts.push(pts[0]);
        let edge = Arc::new(Edge::new(
            Curve::Polyline(Arc::new(pts.clone())),
            pts[0],
            pts[0],
            true,
        ));
        cavity_loops.push(Loop {
            coedges: vec![crate::topo::CoEdge {
                edge: edge.clone(),
                forward: true,
            }],
        });
        // the hole goes into the open face most of the ring lies on
        let mut votes: HashMap<u32, usize> = HashMap::new();
        for i in ring {
            *votes.entry(on_face[i]).or_default() += 1;
        }
        let f = votes
            .into_iter()
            .max_by_key(|&(f, n)| (n, std::cmp::Reverse(f)))
            .map_or(0, |(f, _)| f);
        faces[f as usize].loops.push(Loop {
            coedges: vec![crate::topo::CoEdge {
                edge,
                forward: false,
            }],
        });
    }
    // an open face the holes cut in two (a ring cut by a ring) becomes a face per piece
    let mut colors: Vec<Option<[f32; 3]>> = Vec::with_capacity(faces.len() + 1);
    let mut pieces: Vec<Face> = Vec::with_capacity(faces.len() + 1);
    for (fi, f) in faces.into_iter().enumerate() {
        let color = part.face_colors.get(fi).copied().flatten();
        let split = if open.contains(&fi) {
            plane_regions(&f)
        } else {
            vec![f]
        };
        for piece in split {
            pieces.push(piece);
            colors.push(color);
        }
    }
    pieces.push(Face {
        surface: Surface::Mesh(Arc::new(crate::geom::MeshSurface { points: own, tris })),
        same_sense: true,
        loops: cavity_loops,
    });
    colors.push(None);
    let out = Part {
        name: part.name.clone(),
        faces: pieces,
        color: part.color,
        face_colors: if part.face_colors.is_empty() {
            Vec::new()
        } else {
            colors
        },
        names: Vec::new(),
        wires: Vec::new(),
    };
    let (mut m, rep) = tessellate_part(&out, &TessParams::for_part(&out));
    let vol = m.signed_volume();
    m.weld(field.diag * 1e-5);
    let (m0, _) = tessellate_part(part, &TessParams::for_part(part));
    if trace {
        eprintln!(
            "erode: open cavity: {} holes, failed faces {}, watertight {}, volume {vol:.3} of {:.3}",
            loops_pts.len(),
            rep.failed_faces,
            m.is_watertight(),
            m0.signed_volume()
        );
    }
    if rep.failed_faces > 0 || !m.is_watertight() || vol <= 0.0 || vol >= m0.signed_volume() {
        return Err(ShellError::TooThick);
    }
    Ok(out)
}

/// A plane face whose loops bound several separate pieces, as one face per piece (each outer
/// loop with the holes it holds most closely); any other face as it is.
fn plane_regions(face: &Face) -> Vec<Face> {
    let Surface::Plane(frame) = &face.surface else {
        return vec![face.clone()];
    };
    let sense = if face.same_sense { 1.0 } else { -1.0 };
    let flat: Vec<Vec<(f64, f64)>> = face
        .loops
        .iter()
        .map(|l| {
            l.coedges
                .iter()
                .flat_map(|ce| {
                    let mut pts = ce.edge.polyline(f64::INFINITY);
                    if !ce.forward {
                        pts.reverse();
                    }
                    pts.pop();
                    pts
                })
                .map(|p| {
                    let q = frame.local(p);
                    (q.x, q.y)
                })
                .collect()
        })
        .collect();
    let area = |pts: &[(f64, f64)]| {
        (0..pts.len())
            .map(|i| {
                let (a, b) = (pts[i], pts[(i + 1) % pts.len()]);
                a.0 * b.1 - b.0 * a.1
            })
            .sum::<f64>()
            * 0.5
            * sense
    };
    let within = |p: (f64, f64), poly: &[(f64, f64)]| {
        let mut odd = false;
        for i in 0..poly.len() {
            let (a, b) = (poly[i], poly[(i + 1) % poly.len()]);
            if (a.1 > p.1) != (b.1 > p.1) && p.0 < a.0 + (p.1 - a.1) / (b.1 - a.1) * (b.0 - a.0) {
                odd = !odd;
            }
        }
        odd
    };
    let areas: Vec<f64> = flat.iter().map(|l| area(l)).collect();
    let outer: Vec<usize> = (0..flat.len()).filter(|&i| areas[i] > 0.0).collect();
    if outer.len() < 2 || flat.iter().any(|l| l.len() < 3) {
        return vec![face.clone()];
    }
    let mut pieces: Vec<Vec<usize>> = outer.iter().map(|&o| vec![o]).collect();
    for h in (0..flat.len()).filter(|&i| areas[i] <= 0.0) {
        let home = outer
            .iter()
            .enumerate()
            .filter(|(_, &o)| within(flat[h][0], &flat[o]))
            .min_by(|(_, &x), (_, &y)| areas[x].total_cmp(&areas[y]));
        match home {
            Some((k, _)) => pieces[k].push(h),
            None => return vec![face.clone()],
        }
    }
    pieces
        .into_iter()
        .map(|ls| Face {
            surface: face.surface.clone(),
            same_sense: face.same_sense,
            loops: ls.into_iter().map(|i| face.loops[i].clone()).collect(),
        })
        .collect()
}

/// [`shell_erode`] with exact faces (offsets of the solid's faces, pipes, balls, and the strips
/// that close thin parts).
fn shell_exact(field: &Field) -> Result<Part, ShellError> {
    let part = field.part;
    // NURBIX_ERODE_TRACE prints the time of every stage
    let trace = std::env::var_os("NURBIX_ERODE_TRACE").is_some();
    let clock = std::time::Instant::now();
    let stage = |what: &str| {
        if trace {
            eprintln!("erode: {what} at {:.2?}", clock.elapsed());
        }
    };
    let Some((verts, tris, gens)) = field.cavity_mesh() else {
        stage("cavity mesh: the exact faces will not close up");
        return Err(ShellError::TooThick);
    };
    stage(&format!(
        "cavity mesh, {} triangles; triple points {} found {} failed, centre splits {}, give-ups {}",
        tris.len(),
        SPLITS[0].load(std::sync::atomic::Ordering::Relaxed),
        SPLITS[1].load(std::sync::atomic::Ordering::Relaxed),
        SPLITS[2].load(std::sync::atomic::Ordering::Relaxed),
        SPLITS[3].load(std::sync::atomic::Ordering::Relaxed)
    ));
    if tris.is_empty() {
        return Err(ShellError::TooThick);
    }
    // labels → tags with surfaces; an element whose offset does not exist lends its triangles
    // to the elements next to it
    let mut gens = gens;
    let mut surfaces: HashMap<Gen, Option<Surface>> = HashMap::new();
    for g in &gens {
        surfaces.entry(*g).or_insert_with(|| field.surface_of(*g));
    }
    for _ in 0..4 {
        let bad: Vec<usize> = (0..gens.len())
            .filter(|&i| surfaces[&gens[i]].is_none())
            .collect();
        if bad.is_empty() {
            break;
        }
        let mut by_edge: HashMap<(u32, u32), Vec<usize>> = HashMap::new();
        for (i, t3) in tris.iter().enumerate() {
            for k in 0..3 {
                by_edge
                    .entry(ekey(t3[k], t3[(k + 1) % 3]))
                    .or_default()
                    .push(i);
            }
        }
        for i in bad {
            let t3 = tris[i];
            let good = (0..3)
                .flat_map(|k| by_edge[&ekey(t3[k], t3[(k + 1) % 3])].iter().copied())
                .find(|&o| o != i && surfaces[&gens[o]].is_some());
            if let Some(o) = good {
                gens[i] = gens[o];
            }
        }
    }
    let mut ids: HashMap<Gen, u32> = HashMap::new();
    let mut tag_gen: Vec<Gen> = Vec::new();
    let mut surf_list: Vec<Surface> = Vec::new();
    let mut tags: Vec<u32> = Vec::with_capacity(gens.len());
    for g in &gens {
        let id = *ids.entry(*g).or_insert_with(|| {
            tag_gen.push(*g);
            surf_list.push(
                surfaces[g]
                    .clone()
                    .unwrap_or_else(|| Surface::Plane(Frame::world())),
            );
            (tag_gen.len() - 1) as u32
        });
        tags.push(id);
    }
    let mesh = nurbix_mesh::TriMesh {
        vertices: verts,
        normals: Vec::new(),
        triangles: tris,
    };
    let diag = field.diag;
    if let Some(path) = std::env::var_os("NURBIX_ERODE_DUMP") {
        // labelled triangles as text: tag, then the three corners
        let mut text = String::new();
        for (t3, tag) in mesh.triangles.iter().zip(&tags) {
            let [a, b, c] = t3.map(|i| mesh.vertices[i as usize]);
            text += &format!(
                "{tag} {} {} {} {} {} {} {} {} {}\n",
                a.x, a.y, a.z, b.x, b.y, b.z, c.x, c.y, c.z
            );
        }
        let _ = std::fs::write(path, text);
    }
    stage("labels");
    if trace {
        // every edge used once each way, and how the labelled regions meet
        let mut uses: HashMap<(u32, u32), i32> = HashMap::new();
        for t3 in &mesh.triangles {
            for k in 0..3 {
                let (a, b) = (t3[k], t3[(k + 1) % 3]);
                *uses.entry(ekey(a, b)).or_default() += if a < b { 1 } else { -1 };
            }
        }
        let mut count: HashMap<(u32, u32), u32> = HashMap::new();
        for t3 in &mesh.triangles {
            for k in 0..3 {
                *count.entry(ekey(t3[k], t3[(k + 1) % 3])).or_default() += 1;
            }
        }
        let open_edges = count.values().filter(|&&c| c == 1).count();
        let over = count.values().filter(|&&c| c > 2).count();
        for (k, _) in count.iter().filter(|(_, &c)| c > 2).take(8) {
            let users: Vec<Gen> = mesh
                .triangles
                .iter()
                .zip(&tags)
                .filter(|(t3, _)| (0..3).any(|j| ekey(t3[j], t3[(j + 1) % 3]) == *k))
                .map(|(_, &t)| tag_gen[t as usize])
                .collect();
            eprintln!(
                "erode:     edge shared by 3+ at {:.4?} - {:.4?}: {users:?}",
                mesh.vertices[k.0 as usize], mesh.vertices[k.1 as usize]
            );
        }
        let flipped = uses.values().filter(|&&c| c != 0).count();
        eprintln!(
            "erode:   mesh check: {} edges, {open_edges} open, {over} shared by 3+, {flipped} not used both ways; {} labels",
            count.len(),
            tag_gen.len()
        );
        for (i, g) in tag_gen.iter().enumerate() {
            let n = tags.iter().filter(|&&t| t == i as u32).count();
            eprintln!(
                "erode:     label {i} {g:?}: {n} triangles, surface {:?}",
                std::mem::discriminant(&surf_list[i])
            );
        }
    }
    let (rebuilt, rebuilt_tags) = {
        let place = |pts: &[Vec3], ta: u32, tb: u32| {
            field.place_chain(pts, tag_gen[ta as usize], tag_gen[tb as usize])
        };
        rebuild_tagged(
            &mesh,
            &tags,
            &surf_list,
            diag * 1e-6,
            diag,
            Refine::With(&place),
            4.0 * field.h * field.h,
            None,
        )
        .map_err(ShellError::Boolean)?
    };
    stage(&format!(
        "rebuilt {} faces; chain points: no border {}, flat {}, unsettled {}, too far {}, placed {}, folds dropped {}",
        rebuilt.len(),
        PLACED[0].load(std::sync::atomic::Ordering::Relaxed),
        PLACED[1].load(std::sync::atomic::Ordering::Relaxed),
        PLACED[2].load(std::sync::atomic::Ordering::Relaxed),
        PLACED[3].load(std::sync::atomic::Ordering::Relaxed),
        PLACED[4].load(std::sync::atomic::Ordering::Relaxed),
        PLACED[5].load(std::sync::atomic::Ordering::Relaxed)
    ));
    if trace {
        for (f, t) in rebuilt.iter().zip(&rebuilt_tags) {
            let pts: Vec<Vec3> = f
                .loops
                .iter()
                .flat_map(|l| l.polyline(diag * 1e-3))
                .collect();
            let lo = pts
                .iter()
                .fold(Vec3::new(f64::MAX, f64::MAX, f64::MAX), |a, &b| vmin(a, b));
            let hi = pts
                .iter()
                .fold(Vec3::new(f64::MIN, f64::MIN, f64::MIN), |a, &b| vmax(a, b));
            eprintln!(
                "erode:     face from label {t}: loops {:?}, same_sense {}, box {:.3?} .. {:.3?}",
                f.loops.iter().map(|l| l.coedges.len()).collect::<Vec<_>>(),
                f.same_sense,
                [lo.x, lo.y, lo.z],
                [hi.x, hi.y, hi.z]
            );
        }
    }
    if let Ok(near) = std::env::var("NURBIX_ERODE_NEAR") {
        // the rebuilt edges ending near a point, with their polylines
        let c: Vec<f64> = near
            .split(',')
            .filter_map(|v| v.trim().parse().ok())
            .collect();
        if let [x, y, z] = c[..] {
            let at = Vec3::new(x, y, z);
            for (fi, f) in rebuilt.iter().enumerate() {
                for l in &f.loops {
                    for ce in &l.coedges {
                        let e = &ce.edge;
                        if (e.start - at).length() < 0.5 || (e.end - at).length() < 0.5 {
                            let kind = match &e.curve {
                                Curve::Line { .. } => "line",
                                Curve::Circle { .. } => "circle",
                                Curve::Polyline(_) => "polyline",
                                _ => "other",
                            };
                            eprintln!(
                                "erode:     face {fi} (label {}) {kind} fwd {}: {:.4?}",
                                rebuilt_tags[fi],
                                ce.forward,
                                e.polyline(diag * 1e-3)
                            );
                        }
                    }
                }
            }
        }
    }
    // faces of no area (two borders that came out as the same straight edge, a ring that
    // shrank to a point) carry no triangles: leave them out
    let (rebuilt, rebuilt_tags): (Vec<Face>, Vec<u32>) = rebuilt
        .into_iter()
        .zip(rebuilt_tags)
        .filter(|(f, _)| {
            let area: f64 = f
                .loops
                .iter()
                .map(|l| {
                    let pts = l.polyline(diag * 1e-4);
                    let c = pts.iter().fold(Vec3::ZERO, |a, &b| a + b) / pts.len().max(1) as f64;
                    (0..pts.len())
                        .fold(Vec3::ZERO, |a, k| {
                            a + (pts[k] - c).cross(pts[(k + 1) % pts.len()] - c)
                        })
                        .length()
                        * 0.5
                })
                .sum();
            area > 1e-10 * diag * diag
        })
        .unzip();
    // caps become holes in their open faces, the rest is the inside of the wall
    let mut holes: HashMap<u32, Vec<Loop>> = HashMap::new();
    let mut inner: Vec<Face> = Vec::new();
    for (face, tag) in rebuilt.into_iter().zip(rebuilt_tags) {
        match tag_gen[tag as usize] {
            Gen::Cap(f) => holes.entry(f).or_default().extend(face.loops),
            g => {
                if trace {
                    eprintln!(
                        "erode:     cavity face {}: {g:?}",
                        part.faces.len() + inner.len()
                    );
                }
                inner.push(face)
            }
        }
    }
    let mut faces: Vec<Face> = Vec::with_capacity(part.faces.len() + inner.len());
    for (fi, f) in part.faces.iter().enumerate() {
        let mut f = f.clone();
        if let Some(ls) = holes.get(&(fi as u32)) {
            f.loops.extend(ls.iter().cloned());
        }
        faces.push(f);
    }
    let n_inner = inner.len();
    faces.extend(inner);
    let face_colors = if part.face_colors.is_empty() {
        Vec::new()
    } else {
        let mut c = part.face_colors.clone();
        c.resize(faces.len(), None);
        c
    };
    let out = Part {
        name: part.name.clone(),
        faces,
        color: part.color,
        face_colors,
        names: Vec::new(),
        wires: Vec::new(),
    };
    if n_inner == 0 {
        return Err(ShellError::TooThick);
    }
    // sanity: the result tessellates, closes up and keeps a positive volume below the solid's
    let params = {
        let fine = TessParams::for_part(&out);
        TessParams {
            deflection: fine.deflection * 2.0,
            max_angle: fine.max_angle.max(0.3),
            refine: false,
        }
    };
    let (mut m, rep) = tessellate_part(&out, &params);
    if trace && rep.failed_faces > 0 {
        let mut why: HashMap<String, usize> = HashMap::new();
        for f in &rep.failures {
            *why.entry(
                format!("{f:?}")
                    .chars()
                    .filter(|c| !c.is_ascii_digit())
                    .collect(),
            )
            .or_default() += 1;
        }
        eprintln!("erode:   tessellation failures: {why:?}");
        for (fi, _) in rep.failures.iter().take(12) {
            let f = &out.faces[*fi];
            let kind = match &f.surface {
                Surface::Plane(_) => "plane",
                Surface::Cylinder { .. } => "cylinder",
                Surface::Cone { .. } => "cone",
                Surface::Sphere { .. } => "sphere",
                Surface::Torus { .. } => "torus",
                Surface::Nurbs(_) => "nurbs",
                Surface::Offset { .. } => "offset",
                _ => "swept",
            };
            let pts: Vec<Vec3> = f
                .loops
                .iter()
                .flat_map(|l| l.polyline(diag * 1e-3))
                .collect();
            let lo = pts
                .iter()
                .fold(Vec3::new(f64::MAX, f64::MAX, f64::MAX), |a, &b| vmin(a, b));
            let hi = pts
                .iter()
                .fold(Vec3::new(f64::MIN, f64::MIN, f64::MIN), |a, &b| vmax(a, b));
            eprintln!(
                "erode:     failed face {fi}: {kind}, loops {:?}, size {:.3}, near {:.2?}, windings {:?}, periods {:?}",
                f.loops.iter().map(|l| l.coedges.len()).collect::<Vec<_>>(),
                (hi - lo).length(),
                (lo + hi) * 0.5,
                crate::tess::diagnose_loops(f, params.deflection),
                (f.surface.period_u(), f.surface.period_v())
            );
        }
        // sizes of the rebuilt cavity faces
        let mut small = 0;
        for f in &out.faces[part.faces.len()..] {
            let pts: Vec<Vec3> = f
                .loops
                .iter()
                .flat_map(|l| l.polyline(diag * 1e-3))
                .collect();
            let lo = pts
                .iter()
                .fold(Vec3::new(f64::MAX, f64::MAX, f64::MAX), |a, &b| vmin(a, b));
            let hi = pts
                .iter()
                .fold(Vec3::new(f64::MIN, f64::MIN, f64::MIN), |a, &b| vmax(a, b));
            if (hi - lo).length() < 2.0 * field.h {
                small += 1;
            }
        }
        eprintln!("erode:   {small} cavity faces smaller than two cells");
    }
    let vol = m.signed_volume();
    m.weld(diag * 1e-5);
    let (m0, _) = tessellate_part(part, &TessParams::for_part(part));
    if trace && !m.is_watertight() {
        let mut count: HashMap<(u32, u32), u32> = HashMap::new();
        for t3 in &m.triangles {
            for k in 0..3 {
                *count.entry(ekey(t3[k], t3[(k + 1) % 3])).or_default() += 1;
            }
        }
        let open: Vec<(u32, u32)> = count
            .iter()
            .filter(|(_, &c)| c != 2)
            .map(|(k, _)| *k)
            .collect();
        eprintln!("erode:   {} edges not shared by two triangles", open.len());
        for (a, b) in open.iter().take(12) {
            eprintln!(
                "erode:     {:.4?} - {:.4?}",
                m.vertices[*a as usize], m.vertices[*b as usize]
            );
        }
    }
    stage(&format!(
        "checked: failed faces {}, watertight {}, volume {vol:.3} of {:.3}",
        rep.failed_faces,
        m.is_watertight(),
        m0.signed_volume()
    ));
    if rep.failed_faces > 0 || !m.is_watertight() || vol <= 0.0 || vol >= m0.signed_volume() {
        return Err(ShellError::TooThick);
    }
    Ok(out)
}

/// Labels of sample points (debugging aid): the element each point is nearest to and the
/// point moved onto its offset.
#[doc(hidden)]
pub fn debug_labels(part: &Part, thickness: f64, points: &[Vec3]) -> Vec<String> {
    let Ok(field) = Field::new(part, thickness, &[]) else {
        return vec!["no field".into()];
    };
    points
        .iter()
        .map(|&p| {
            let h = field.nearest(p, Among::Walls);
            let base = field.label_mesh(p, &h);
            let seam = field.seam_label(p, base);
            let (q, g) = field.on_level(p);
            let mut detail = String::new();
            let mut best: Option<(u32, Vec3)> = None;
            bvh_search(&field.seam_nodes, &field.seam_order, p, |i, limit| {
                let s = &field.seams[i as usize];
                let d = s.b - s.a;
                let u = ((p - s.a).dot(d) / d.dot(d)).clamp(0.0, 1.0);
                let c = s.a + d * u;
                let d2 = (p - c).dot(p - c);
                (d2 < limit).then(|| {
                    best = Some((i, c));
                    d2
                })
            });
            if let Some((i, c)) = best {
                let s = &field.seams[i as usize];
                let (fa, fb) = (field.tags[s.tri_a as usize], field.tags[s.tri_b as usize]);
                let tau = unit(s.b - s.a);
                let normal = |tri: u32, f: u32| {
                    let (u, v) = field.uv_at(tri, c);
                    let face = &field.part.faces[f as usize];
                    (
                        face.surface.normal(u, v) * if face.same_sense { 1.0 } else { -1.0 },
                        (u, v),
                    )
                };
                detail = format!(
                    " | seam e{} faces {fa}/{fb} c {c:.3?} tau {tau:.3?} na {:.3?} nb {:.3?}",
                    s.e,
                    normal(s.tri_a, fa),
                    normal(s.tri_b, fb)
                );
            }
            format!(
                "{p:.3?}: mesh {:?} (tri face {}, {:?}), seam {:?}, final {g:?} at {q:.3?}{detail}",
                base.0,
                field.tags[h.tri as usize],
                h.region,
                seam.map(|s| s.0)
            )
        })
        .collect()
}

/// The steps of the search for the element change between two points (debugging aid).
#[doc(hidden)]
pub fn debug_switch(part: &Part, thickness: f64, a: Vec3, b: Vec3) -> Vec<String> {
    let Ok(field) = Field::new(part, thickness, &[]) else {
        return vec!["no field".into()];
    };
    let (mut a, ga) = field.on_level(a);
    let (mut b, gb) = field.on_level(b);
    let mut out = vec![format!("a {a:.5?} {ga:?}, b {b:.5?} {gb:?}")];
    for k in 0..12 {
        let mid = (a + b) * 0.5;
        let h = field.nearest(mid, Among::Walls);
        let base = field.label_mesh(mid, &h);
        let seam = field.seam_label(mid, base);
        let (m, gm) = field.on_level(mid);
        out.push(format!(
            "{k}: mid {mid:.5?} mesh {:?} seam {:?} → {gm:?} at {m:.5?}",
            base.0,
            seam.map(|s| s.0)
        ));
        if gm == ga {
            a = m;
        } else if gm == gb {
            b = m;
        } else {
            break;
        }
    }
    let mid = (a + b) * 0.5;
    let mut uv = [None, None];
    out.push(format!(
        "border equations at mid: {:?}; touching {}",
        field
            .border(ga, gb, mid, &mut uv)
            .map(|r| (r[0].0, r[1].0, r[0].1.dot(r[1].1))),
        field.touching(ga, gb)
    ));
    let mut x = mid;
    let mut uv = [None, None];
    for k in 0..10 {
        let Some(r) = field.border(ga, gb, x, &mut uv) else {
            out.push(format!("newton {k}: no equations"));
            break;
        };
        let (g1, g2) = (r[0].1, r[1].1);
        let (aa, bb, cc) = (g1.dot(g1), g1.dot(g2), g2.dot(g2));
        let det = aa * cc - bb * bb;
        let (f1, f2) = (-r[0].0, -r[1].0);
        let (y1, y2) = ((cc * f1 - bb * f2) / det, (aa * f2 - bb * f1) / det);
        let step = g1 * y1 + g2 * y2;
        out.push(format!(
            "newton {k}: x {x:.5?} residuals {:.2e} {:.2e} det {det:.2e} step {:.3e}",
            r[0].0,
            r[1].0,
            step.length()
        ));
        x += step;
    }
    out.push(format!(
        "onto_border: {:?}",
        field.onto_border(ga, gb, mid, 4.0 * field.h)
    ));
    out
}

/// How the inside/outside sign of the distance comes out at sample points (debugging aid).
#[doc(hidden)]
pub fn debug_sign(part: &Part, thickness: f64, points: &[Vec3]) -> Vec<String> {
    let Ok(field) = Field::new(part, thickness, &[]) else {
        return vec!["no field".into()];
    };
    points
        .iter()
        .map(|&p| {
            let h = field.nearest(p, Among::All);
            let t3 = field.tris[h.tri as usize];
            let around = match h.region {
                Region::Inside => "inside tri".to_string(),
                Region::Edge(k) => {
                    let (a, b) = (t3[k as usize], t3[(k as usize + 1) % 3]);
                    format!(
                        "edge, tris {:?}",
                        field.edge_tris.get(&ekey(a, b))
                    )
                }
                Region::Corner(k) => format!(
                    "corner, {} tris around",
                    field.vert_tris[t3[k as usize] as usize].len()
                ),
            };
            format!(
                "{p:.3?}: d {:.3} q {:.3?} tri {} face {} {around}; tri normal {:.3?} pseudo {:.3?} (p-q)·pseudo {:.3e} phi {:.3}",
                h.d2.sqrt(),
                h.q,
                h.tri,
                field.tags[h.tri as usize],
                field.normals[h.tri as usize],
                field.pseudo_normal(&h),
                (p - h.q).dot(field.pseudo_normal(&h)),
                field.phi(p)
            )
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::primitives::{box_part, cylinder_part};
    use crate::xform::Xform;
    use nurbix_mesh::csg::BoolOp;
    use std::f64::consts::PI;

    /// Volume of a closed result (fine tessellation), checking that it closes up.
    fn solid_volume(p: &Part) -> f64 {
        let base = TessParams::for_part(p);
        let (mut m, rep) = tessellate_part(
            p,
            &TessParams {
                deflection: base.deflection * 0.2,
                ..base
            },
        );
        assert_eq!(rep.failed_faces, 0, "{:?}", rep.failures);
        let v = m.signed_volume();
        m.weld(1e-6);
        assert!(m.is_watertight(), "closed");
        v
    }

    #[test]
    fn a_cavity_of_triangles_is_closed_and_as_deep_as_the_wall() {
        let b = box_part(10.0, 10.0, 10.0);
        let out = shell_triangles(&Field::new(&b, 1.0, &[]).unwrap()).expect("shell");
        assert_eq!(out.faces.len(), 7, "six outer faces and the cavity");
        assert!(matches!(out.faces[6].surface, Surface::Mesh(_)));
        let v = solid_volume(&out);
        // the cavity's edges and corners are cut off a little at the grid's size
        assert!(v > 488.0 && v < 500.0, "{v}");
        // as plane faces it is the same closed solid
        let flat = out.split_mesh_faces();
        assert!(flat
            .faces
            .iter()
            .all(|f| !matches!(f.surface, Surface::Mesh(_))));
        let w = solid_volume(&flat);
        assert!((w - v).abs() < 1e-6 * v, "{w} vs {v}");
    }

    #[test]
    fn a_labelled_cavity_is_exact_where_it_can_be() {
        // the cavity of a key standing on a shaft (its rim rounded), made from the level
        // set's triangles labelled by element rather than split exactly: it closes (also
        // tessellated finer: the borders between exact faces and faces of triangles lie on
        // the exact surfaces), holds the volume of the exact cavity but for the corners the
        // triangles cut off at the grid's size, and keeps exact faces where they close up
        // (the shaft's band, whose rims come out tangled, is left to triangles)
        let part = key_on_a_shaft();
        let field = Field::new(&part, 1.5, &[]).unwrap();
        let exact = solid_volume(&shell_exact(&field).expect("the exact shell"));
        let out = shell_labelled(&field).expect("the labelled shell");
        let v = solid_volume(&out);
        assert!(
            (v - exact).abs() < 5e-3 * (solid_volume(&part) - exact),
            "{v} vs {exact}"
        );
        let (m, face_of, rep) =
            crate::tess::tessellate_part_tagged(&out, &TessParams::for_part(&out));
        assert_eq!(rep.failed_faces, 0);
        let mut area = [0.0f64; 2];
        for (t3, &f) in m.triangles.iter().zip(&face_of) {
            if (f as usize) >= part.faces.len() {
                let [a, b, c] = t3.map(|v| m.vertices[v as usize]);
                let facet = matches!(out.faces[f as usize].surface, Surface::Mesh(_));
                area[facet as usize] += 0.5 * (b - a).cross(c - a).length();
            }
        }
        assert!(
            area[0] > 0.1 * (area[0] + area[1]),
            "exact {} facets {}",
            area[0],
            area[1]
        );
        assert!(out
            .faces
            .iter()
            .skip(part.faces.len())
            .any(|f| matches!(f.surface, Surface::Plane(_))));
        // the faces of triangles thinned out, their borders kept
        let facets: usize = out
            .faces
            .iter()
            .map(|f| match &f.surface {
                Surface::Mesh(ms) => ms.tris.len(),
                _ => 0,
            })
            .sum();
        assert!(facets < 20_000, "{facets}");
        // as plane faces (the STEP form) the same closed solid
        let flat = out.split_mesh_faces();
        assert!(flat
            .faces
            .iter()
            .all(|f| !matches!(f.surface, Surface::Mesh(_))));
        let w = solid_volume(&flat);
        assert!((w - v).abs() < 1e-6 * v, "{w} vs {v}");
    }

    #[test]
    fn a_labelled_open_cavity_makes_a_tray() {
        // a box with its top left open, by the labelled cavity: a tray of exact planes
        let b = box_part(10.0, 10.0, 10.0);
        let top = b
            .faces
            .iter()
            .position(|f| matches!(&f.surface, Surface::Plane(fr) if (fr.o.z - 10.0).abs() < 1e-9))
            .unwrap();
        let out = shell_labelled(&Field::new(&b, 1.0, &[top]).unwrap()).expect("the tray");
        let v = solid_volume(&out);
        // walls and floor 1 thick: 1000 less the 8 × 8 × 9 inside
        // (all of its corners where the walls meet, not a grid's cell off)
        assert!((v - 424.0).abs() < 1e-4 * 424.0, "{v}");
        let planes = out
            .faces
            .iter()
            .skip(b.faces.len())
            .filter(|f| matches!(f.surface, Surface::Plane(_)))
            .count();
        assert!(planes >= 5, "{planes} exact planes inside");
    }

    #[test]
    fn an_open_cavity_of_triangles_makes_a_tray() {
        let b = box_part(10.0, 10.0, 10.0);
        let top = b
            .faces
            .iter()
            .position(|f| matches!(&f.surface, Surface::Plane(fr) if fr.o.z.max(fr.o.dot(fr.z).abs()) > 9.9 && fr.z.z.abs() > 0.9))
            .expect("top face");
        let mut field = Field::new(&b, 1.0, &[top]).unwrap();
        let out = shell_triangles_open(&mut field, &[top]).expect("tray");
        // the top face keeps its rim: a hole in it
        assert_eq!(out.faces[top].loops.len(), 2);
        let v = solid_volume(&out);
        assert!((v - (1000.0 - 64.0 * 9.0)).abs() < 8.0, "{v}");
        let flat = out.split_mesh_faces();
        let w = solid_volume(&flat);
        assert!((w - v).abs() < 1e-6 * v, "{w} vs {v}");
    }

    #[test]
    fn a_hole_through_a_cavity_of_triangles_keeps_it_triangles() {
        let b = box_part(10.0, 10.0, 10.0);
        let hollow = shell_triangles(&Field::new(&b, 1.0, &[]).unwrap()).expect("shell");
        let drill =
            cylinder_part(1.0, 20.0).transformed(&Xform::translation(Vec3::new(3.3, 4.1, -5.0)));
        let cut = crate::boolean(&hollow, &drill, BoolOp::Subtract).expect("cut");
        assert!(cut
            .faces
            .iter()
            .any(|f| matches!(f.surface, Surface::Mesh(_))));
        // the hole goes through the top and the bottom wall, the cavity was empty already
        let (before, after) = (solid_volume(&hollow), solid_volume(&cut));
        let taken = before - after;
        assert!((taken - 2.0 * PI).abs() < 0.1, "{taken}");
        let flat = cut.split_mesh_faces();
        let w = solid_volume(&flat);
        assert!((w - after).abs() < 1e-6 * after, "{w} vs {after}");
    }

    #[test]
    fn a_mesh_surface_finds_its_own_points() {
        let m = crate::geom::MeshSurface {
            points: vec![
                Vec3::new(0.0, 0.0, 0.0),
                Vec3::new(1.0, 0.0, 0.0),
                Vec3::new(0.0, 1.0, 0.0),
                Vec3::new(1.0, 1.0, 0.5),
            ],
            tris: vec![[0, 1, 2], [1, 3, 2]],
        };
        for p in [
            Vec3::new(0.2, 0.3, 0.0),
            Vec3::new(0.9, 0.8, 0.35),
            Vec3::new(1.0, 1.0, 0.5),
        ] {
            let (u, v) = m.inverse(p);
            assert!((m.point(u, v) - p).length() < 1e-12, "{p:?}");
        }
        // a point off the triangles goes to the nearest of them
        let (u, v) = m.inverse(Vec3::new(0.25, 0.25, 1.0));
        assert!((m.point(u, v) - Vec3::new(0.25, 0.25, 0.0)).length() < 1e-12);
        assert!((m.normal(u).z - 1.0).abs() < 1e-12);
    }

    #[test]
    fn a_box_gets_a_box_shaped_cavity() {
        let b = box_part(10.0, 10.0, 10.0);
        let out = shell_erode(&b, 1.0, &[]).expect("shell");
        assert_eq!(out.faces.len(), 12, "six outer and six inner faces");
        let v = solid_volume(&out);
        assert!((v - 488.0).abs() < 0.05, "{v}");
        // the inner faces are the planes one wall in
        for f in &out.faces[6..] {
            let Surface::Plane(fr) = &f.surface else {
                panic!("plane expected")
            };
            let d = fr.o.dot(fr.z).abs();
            assert!((d - 1.0).abs() < 1e-9 || (d - 9.0).abs() < 1e-9, "{d}");
        }
    }

    /// A slot outline: 8 wide, its round ends' centres 30 apart along y.
    fn stadium() -> crate::profile::Profile {
        use crate::profile::{Loop2, Profile, Seg2};
        let (r, half) = (4.0, 15.0);
        Profile {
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
        }
    }

    /// A shaft (radius 20 along z, 60 long) with a key standing on its side, 4 above it.
    fn key_standing_on_a_shaft() -> Part {
        let plane = Frame::new(
            Vec3::new(14.0, 0.0, 30.0),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
        );
        let shaft = crate::primitives::cylinder_part_in(Frame::world(), 20.0, 60.0);
        let key = crate::profile::extrude(&stadium(), &plane, 10.0).unwrap();
        crate::boolean(&shaft, &key, BoolOp::Union).unwrap()
    }

    /// [`key_standing_on_a_shaft`] with the key's rim rounded R2: its fillet strips are
    /// free-form faces curved tighter than a wall of 2.5.
    fn key_on_a_shaft() -> Part {
        let part = key_standing_on_a_shaft();
        let rim = part
            .edges()
            .iter()
            .position(|e| {
                [e.start, e.end]
                    .iter()
                    .all(|p| (p.y - 4.0).abs() < 1e-9 && (p.x.hypot(p.y) - 20.0).abs() < 0.1)
            })
            .unwrap();
        crate::fillet_chain(&part, rim, 2.0, false).unwrap()
    }

    #[test]
    fn the_foot_on_a_fillet_tighter_than_the_wall_is_found() {
        // from a point a wall (2.5) inside a concave fillet of radius 2 the plain Gauss–Newton
        // step overshoots by the ratio 2.5 / 2 and never settles
        let part = key_on_a_shaft();
        let t = 2.5;
        let field = Field::new(&part, t, &[]).expect("field");
        let strips: Vec<u32> = (0..part.faces.len() as u32)
            .filter(|&f| field.free[f as usize])
            .collect();
        assert!(!strips.is_empty());
        for f in strips {
            let face = &part.faces[f as usize];
            let ((u0, v0), (u1, v1)) = field.uv_box[f as usize];
            let (u, v) = (0.5 * (u0 + u1), 0.5 * (v0 + v1));
            let q = face.surface.point(u, v);
            let n = face.surface.normal(u, v) * if face.same_sense { 1.0 } else { -1.0 };
            let x = q - n * t;
            // started a fifth of the face away
            let start = (u + 0.2 * (u1 - u0), v - 0.2 * (v1 - v0));
            let (fu, fv) = field.foot_from(f, x, start);
            let foot = face.surface.point(fu, fv);
            assert!(
                (foot - q).length() < 1e-6 * field.diag,
                "face {f}: foot {foot:?} instead of {q:?}"
            );
            assert!(((x - foot).length() - t).abs() < 1e-6 * field.diag);
        }
    }

    #[test]
    fn the_distance_field_follows_a_wall_with_a_hole_in_it() {
        // the key's foot is a hole in the shaft's wall: tessellated coarse, its triangles run
        // wide across the cylinder, up to 4 inside it
        let part = key_standing_on_a_shaft();
        let field = Field::new(&part, 1.5, &[]).expect("field");
        for z in [20.0, 30.0, 40.0] {
            for k in 2..=34 {
                let a = (k as f64 * 10.0).to_radians();
                let p = Vec3::new(17.0 * a.cos(), 17.0 * a.sin(), z);
                // 3 from the wall
                let phi = field.phi(p);
                assert!((phi - 1.5).abs() < 0.13, "{p:?}: {phi}");
            }
        }
    }

    #[test]
    fn a_slot_gets_exact_walls_round_its_floor() {
        // the floor's edges run on smoothly from straight to round: the pipes round them
        // join along a circle, with no ball between
        let block = box_part(60.0, 40.0, 20.0);
        let top = Frame::new(
            Vec3::new(30.0, 20.0, 20.0),
            Vec3::new(0.0, 0.0, -1.0),
            Vec3::new(1.0, 0.0, 0.0),
        );
        let slot = crate::profile::extrude(&stadium(), &top, 10.0).unwrap();
        let part = crate::boolean(&block, &slot, BoolOp::Subtract).unwrap();
        let out = shell_erode(&part, 2.0, &[]).expect("shell");
        assert!(out
            .faces
            .iter()
            .all(|f| !matches!(f.surface, Surface::Mesh(_))));
        // the cavity is the block a wall in, less the slot grown by a wall
        let v = solid_volume(&out);
        assert!((v - 17067.705).abs() < 0.5, "{v}");
    }

    #[test]
    fn a_key_on_a_shaft_gets_exact_walls() {
        // the cavity's cylinder has a hole under the key, and its rims unwrap periods away
        // from it. The cavity holds the shaft a wall in and the key's core; outside that
        // shaft it lies under the key (grown by its fillet) and a wall below the key's top
        let shaft = PI * 18.5 * 18.5 * 57.0;
        for (part, under) in [
            (key_standing_on_a_shaft(), 1201.86),
            (key_on_a_shaft(), 2039.44),
        ] {
            let out = shell_erode(&part, 1.5, &[]).expect("shell");
            assert!(out
                .faces
                .iter()
                .all(|f| !matches!(f.surface, Surface::Mesh(_))));
            // (the facets of its round wall cut off some 40 of the lower bound)
            let cavity = solid_volume(&part) - solid_volume(&out);
            assert!(
                cavity > shaft + 688.33 - 50.0 && cavity < shaft + under,
                "{cavity}"
            );
            let wall = out
                .faces
                .iter()
                .find(|f| {
                    matches!(f.surface, Surface::Cylinder { radius, .. } if (radius - 18.5).abs() < 1e-9)
                })
                .expect("the shaft a wall in");
            let m = crate::tess::try_tessellate_face(wall, &TessParams::for_part(&out)).unwrap();
            let area: f64 = m
                .triangles
                .iter()
                .map(|t| {
                    let [a, b, c] = t.map(|i| m.vertices[i as usize]);
                    0.5 * (b - a).cross(c - a).length()
                })
                .sum();
            assert!(area < 2.0 * PI * 18.5 * 57.0 - 200.0, "{area}");
        }
    }

    #[test]
    fn a_cylinder_keeps_round_walls() {
        let c = cylinder_part(5.0, 10.0);
        let out = shell_erode(&c, 1.0, &[]).expect("shell");
        let want = PI * 25.0 * 10.0 - PI * 16.0 * 8.0;
        let v = solid_volume(&out);
        assert!((v - want).abs() / want < 2e-3, "{v} vs {want}");
        assert!(out.faces.iter().any(
            |f| matches!(f.surface, Surface::Cylinder { radius, .. } if (radius - 4.0).abs() < 1e-9)
        ));
    }

    #[test]
    fn an_open_top_box_is_a_tray() {
        let b = box_part(10.0, 10.0, 10.0);
        let top = b
            .faces
            .iter()
            .position(|f| matches!(&f.surface, Surface::Plane(fr) if fr.o.z.max(fr.o.dot(fr.z).abs()) > 9.9 && fr.z.z.abs() > 0.9))
            .expect("top face");
        let out = shell_erode(&b, 1.0, &[top]).expect("shell");
        let v = solid_volume(&out);
        assert!((v - (1000.0 - 64.0 * 9.0)).abs() < 0.05, "{v}");
    }

    #[test]
    fn a_rib_thinner_than_two_walls_stays_solid() {
        // 20 x 20 x 6 slab with a 1 mm rib, 8 mm tall, across it; wall 1 mm
        let slab = box_part(20.0, 20.0, 6.0);
        let rib =
            box_part(1.0, 20.0, 8.0).transformed(&Xform::translation(Vec3::new(9.5, 0.0, 6.0)));
        let body = crate::boolean(&slab, &rib, BoolOp::Union).unwrap();
        let out = shell_erode(&body, 1.0, &[]).expect("shell");
        let v = solid_volume(&out);
        // cavity: the slab's 18 x 18 x 4 core, plus a little under the rib, where only its
        // two root edges (pipes) bound it
        let full = 20.0 * 20.0 * 6.0 + 20.0 * 8.0;
        let core = 18.0 * 18.0 * 4.0;
        assert!(v < full - core + 1e-6, "{v}");
        assert!(v > full - core - 1.0, "{v}");
        // the rib's root edges are concave: pipes round them under the rib
        assert!(out.faces.iter().any(
            |f| matches!(f.surface, Surface::Cylinder { radius, .. } if (radius - 1.0).abs() < 1e-9)
        ));
    }
}
