//! A closed triangle mesh made a solid of planes, cylinders, cones, spheres and tori where its
//! triangles lie on them (an STL, 3MF or JT part that a CAD system tessellated): faces to pick,
//! fillet, shell and export as exact surfaces; a stretch that is none of these is a face of its
//! own triangles.
//!
//! The triangles are sorted by the surface their corners lie on ([`segment`], fitted in [`fit`]),
//! and the solid is made of one face for every stretch on one surface, with the exact curves
//! where two of them meet ([`border`]): the rim of a hole is a circle, not the sides of a
//! polygon. The solid is checked against the mesh: closed, and holding what the mesh holds and
//! what the surfaces bulge over their triangles. A surface that does not pass is given up for its
//! triangles.

mod border;
mod fit;
pub(crate) mod form;
pub mod scan;
mod segment;

use crate::boolean::{rebuild_tagged, weld_tagged, Refine};
use crate::geom::{Curve, MeshSurface, Surface};
use crate::primitives::faceted_part;
use crate::tess::{tessellate_part_tagged, TessParams};
use crate::topo::{CoEdge, Edge, Part};
use border::{border, bulge, corner, whole, Side};
use fit::across;
pub use fit::Kind;
use nurbix_mesh::TriMesh;
use nurbix_nurbs::Vec3;
pub(crate) use segment::Mesh;
use segment::{borders, segments, Segments};
use std::collections::{BTreeSet, HashMap};
use std::sync::Arc;

/// How many faces of each kind the solid got.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Recognized {
    pub planes: usize,
    pub cylinders: usize,
    pub spheres: usize,
    pub cones: usize,
    pub tori: usize,
    /// Faces of triangles: free-form ones, and what else was not recognised.
    pub facets: usize,
}

/// The solid of the closed mesh (`vertices` welded, `triangles` outward), its faces planes and
/// curved ones where the triangles lie on them within `tol`, and how many of each it got.
pub fn mesh_to_brep(
    vertices: &[Vec3],
    triangles: &[[u32; 3]],
    name: &str,
    tol: f64,
) -> (Part, Recognized) {
    let mesh = Mesh::new(vertices, triangles);
    let far = |f: &dyn Fn(&Vec3) -> f64| vertices.iter().map(f).fold(0.0, f64::max);
    let most = far(&|p| p.x.abs().max(p.y.abs()).max(p.z.abs()));
    let mid = vertices.first().copied().unwrap_or(Vec3::ZERO);
    let size = 2.0 * far(&|p| (*p - mid).length());
    // how exact the corners can be at best: numbers of 32 bits in most files
    let fine = (2.5e-7 * most.max(0.5 * size)).min(0.5 * tol);
    let mut segments = segments(&mesh, tol, fine);
    if traced() {
        let mut each: HashMap<u32, usize> = HashMap::new();
        for g in &segments.tags {
            *each.entry(*g).or_default() += 1;
        }
        for (g, k) in segments.kinds.iter().enumerate() {
            let n = each.get(&(g as u32)).copied().unwrap_or(0);
            if !k.is_plane() || n > 20 {
                eprintln!("recognize: {n} triangles on {k:?}");
            }
        }
    }
    // borders drawn through the mesh's corners straight, where their curves get in each other's
    // way
    let mut rough: BTreeSet<(u32, u32)> = BTreeSet::new();
    for _ in 0..12 {
        let sorted = with_regions(&mesh, &segments);
        let trouble = match build(&mesh, &sorted, &rough, name, tol, fine, size, None) {
            Ok(done) => return done,
            Err(trouble) => trouble,
        };
        // (faces of triangles, numbered after the others, are never in the way)
        let Trouble {
            why,
            mut bad,
            mut at,
        } = trouble;
        let known = segments.kinds.len() as u32;
        bad.retain(|g| *g < known);
        at.retain(|(_, h)| *h < known);
        if traced() {
            let kinds = bad.iter().map(|g| segments.kinds[*g as usize]);
            let kinds: Vec<Kind> = kinds.take(2).collect();
            eprintln!("recognize: {why}: {} {kinds:?} {}", bad.len(), at.len());
        }
        // the borders in the way, or all those of the faces in the way, drawn straight
        let sides = borders(&mesh, &segments.tags);
        let was = rough.len();
        rough.extend(at.iter().copied());
        if at.is_empty() {
            let of = sides.keys().filter(|s| bad.contains(&s.0));
            rough.extend(of.map(|&(g, h)| (g.min(h), g.max(h))));
        }
        if rough.len() > was {
            continue;
        }
        // else the curved faces among them given up, or those beside them, or the planes, or
        // all
        let curved = |g: &u32| !segments.kinds[*g as usize].is_plane();
        let flat = |g: &u32| !segments.facet[*g as usize];
        let own: BTreeSet<u32> = bad.iter().copied().filter(curved).collect();
        let next = || -> BTreeSet<u32> {
            let of = sides.keys().filter(|s| bad.contains(&s.0));
            of.map(|s| s.1).filter(curved).collect()
        };
        let all = || (0..segments.kinds.len() as u32).filter(curved).collect();
        let planes = || bad.iter().copied().filter(flat).collect();
        let ways: [&dyn Fn() -> BTreeSet<u32>; 4] = [&|| own.clone(), &next, &planes, &all];
        let bad = ways.iter().map(|w| w()).find(|b| !b.is_empty());
        let bad = bad.unwrap_or_default();
        if bad.is_empty() {
            break;
        }
        give_up(&mesh, &mut segments, &bad);
    }
    let part = crate::unify::unify(&faceted_part(vertices, &mesh.t, name));
    let count = Recognized {
        planes: part.faces.len(),
        ..Default::default()
    };
    (part, count)
}

/// Whether to tell on the way what is found and what is given up (`NURBIX_RECOGNIZE_TRACE`).
fn traced() -> bool {
    std::env::var_os("NURBIX_RECOGNIZE_TRACE").is_some()
}

/// Why a solid could not be made: the tags whose surfaces are in the way, and the pairs of tags
/// whose borders are.
struct Trouble {
    why: &'static str,
    bad: BTreeSet<u32>,
    at: BTreeSet<(u32, u32)>,
}

impl Trouble {
    fn of(why: &'static str, bad: impl IntoIterator<Item = u32>) -> Trouble {
        Trouble {
            why,
            bad: bad.into_iter().collect(),
            at: BTreeSet::new(),
        }
    }
}

/// The faces of `part` made from the tags `from` whose meshes in `m` (`marks` tells the face of
/// each triangle) do not meet, and the borders where they do not.
fn left_open(part: &Part, m: &TriMesh, marks: &[u32], from: &[u32], size: f64) -> Trouble {
    let mut open: HashMap<(u32, u32), i32> = HashMap::new();
    let sides = |t: &[u32; 3]| [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])];
    for (a, b) in m.triangles.iter().flat_map(sides) {
        *open.entry((a.min(b), a.max(b))).or_insert(0) += if a < b { 1 } else { -1 };
    }
    let mut out = Trouble::of("faces do not close", []);
    if open.values().all(|n| *n == 0) {
        return out;
    }
    let mut with: HashMap<*const Edge, Vec<u32>> = HashMap::new();
    for (f, g) in part.faces.iter().zip(from) {
        for c in f.loops.iter().flat_map(|l| &l.coedges) {
            with.entry(Arc::as_ptr(&c.edge)).or_default().push(*g);
        }
    }
    for (t, f) in m.triangles.iter().zip(marks) {
        for (a, b) in sides(t) {
            if open[&(a.min(b), a.max(b))] == 0 {
                continue;
            }
            let g = from[*f as usize];
            out.bad.insert(g);
            let ends = [a, b].map(|i| m.vertices[i as usize]);
            let edges = (part.faces[*f as usize].loops.iter()).flat_map(|l| &l.coedges);
            let far = |c: &CoEdge| {
                let off = |p: Vec3| (c.edge.curve.point(c.edge.curve.inverse(p)) - p).length();
                off(ends[0]).max(off(ends[1]))
            };
            let near = edges.map(|c| (far(c), &c.edge));
            let near = near.min_by(|x, y| x.0.total_cmp(&y.0));
            if let Some((_, e)) = near.filter(|x| x.0 < 1e-5 * size) {
                let sides = &with[&Arc::as_ptr(e)];
                let other = sides.iter().copied().find(|h| *h != g).unwrap_or(g);
                out.at.insert((g.min(other), g.max(other)));
            }
        }
    }
    out
}

/// The triangles of the tags `bad` made facets, a plane each.
fn give_up(mesh: &Mesh, segments: &mut Segments, bad: &BTreeSet<u32>) {
    for t in 0..mesh.t.len() {
        if bad.contains(&segments.tags[t]) && !mesh.thin(t as u32) {
            segments.tags[t] = segments.kinds.len() as u32;
            let facet = mesh.facets[t];
            segments.kinds.push(Kind::Plane {
                n: facet.n,
                o: facet.mid,
            });
            segments.facet.push(true);
        }
    }
    mesh.thin_ones_with_others(&mut segments.tags);
}

/// `segments` with the facets that go on smoothly into each other made one tag: a face of
/// triangles. A few of them by themselves are planes instead, those of a low roof.
fn with_regions(mesh: &Mesh, segments: &Segments) -> Segments {
    let mut out = Segments {
        tags: segments.tags.clone(),
        kinds: segments.kinds.clone(),
        facet: segments.facet.clone(),
    };
    let loose = |t: usize| segments.facet[segments.tags[t] as usize];
    let mut done = vec![false; mesh.t.len()];
    for first in 0..mesh.t.len() {
        if done[first] || !loose(first) {
            continue;
        }
        done[first] = true;
        let mut all = vec![first];
        let mut round = false;
        let mut k = 0;
        while k < all.len() {
            for (s, smooth) in mesh.beside(all[k] as u32) {
                let s = s as usize;
                if smooth && loose(s) && !done[s] {
                    done[s] = true;
                    all.push(s);
                }
                round |= smooth && !segments.kinds[segments.tags[s] as usize].is_plane();
            }
            k += 1;
        }
        let own: BTreeSet<u32> = all.iter().map(|&t| segments.tags[t]).collect();
        if own.len() < 8 && !round {
            for g in own {
                out.facet[g as usize] = false;
            }
            continue;
        }
        let tag = out.kinds.len() as u32;
        out.kinds
            .push(segments.kinds[segments.tags[first] as usize]);
        out.facet.push(true);
        for t in all {
            out.tags[t] = tag;
        }
    }
    out
}

/// The solid of the mesh sorted into `segments`; else the tags whose surfaces are in the way.
/// The sides of a mesh of a scan are `loose` long and go to and fro along the borders.
#[allow(clippy::too_many_arguments)]
fn build(
    mesh: &Mesh,
    segments: &Segments,
    rough: &BTreeSet<(u32, u32)>,
    name: &str,
    tol: f64,
    fine: f64,
    size: f64,
    loose: Option<f64>,
) -> Result<(Part, Recognized), Trouble> {
    let began = std::time::Instant::now();
    let Segments { tags, kinds, facet } = segments;
    // the corners where surfaces meet put on them all
    let mut at: Vec<Vec<u32>> = vec![Vec::new(); mesh.v.len()];
    for (t, g) in mesh.t.iter().zip(tags) {
        for &c in t {
            if !at[c as usize].contains(g) {
                at[c as usize].push(*g);
            }
        }
    }
    let vertices: Vec<Vec3> = (mesh.v.iter().zip(&at))
        .map(|(p, here)| {
            let known = here.iter().filter(|g| !facet[**g as usize]);
            let known: Vec<&Kind> = known.map(|g| &kinds[*g as usize]).collect();
            match known.len() {
                0 | 1 => *p,
                _ => corner(*p, &known, 3.0 * tol),
            }
        })
        .collect();
    // a ball's poles along the axis of what it meets most of, its rims round them
    let mut beside: HashMap<u32, (f64, Vec3)> = HashMap::new();
    for ((g, h), long) in borders(mesh, tags) {
        if !matches!(kinds[g as usize], Kind::Sphere { .. }) || facet[h as usize] {
            continue;
        }
        let axis = match kinds[h as usize] {
            Kind::Plane { n, .. } => Some(n),
            other => other.axis().map(|a| a.1),
        };
        if let Some(axis) = axis {
            let best = beside.entry(g).or_insert((0.0, axis));
            if long > best.0 {
                *best = (long, axis);
            }
        }
    }
    let mut first = vec![None; kinds.len()];
    for (t, g) in tags.iter().enumerate() {
        first[*g as usize].get_or_insert(t);
    }
    let up = Vec3::new(0.0, 0.0, 1.0);
    let surfaces: Vec<Surface> = (kinds.iter().enumerate())
        .map(|(g, k)| {
            let mid = first[g].map_or(Vec3::ZERO, |t| mesh.facets[t].mid);
            let x = match k.axis() {
                Some((o, axis)) => (mid - o) - axis * (mid - o).dot(axis),
                None => match k {
                    Kind::Plane { n, .. } => across(*n).0,
                    _ => mid,
                },
            };
            if facet[g] {
                let none = MeshSurface {
                    points: Vec::new(),
                    tris: Vec::new(),
                };
                return Surface::Mesh(Arc::new(none));
            }
            k.surface(x, beside.get(&(g as u32)).map_or(up, |b| b.1))
        })
        .collect();
    let draw = |points: &[Vec3], g: u32, h: u32, alone: bool| {
        let (g, h) = (g as usize, h as usize);
        let even;
        let points = match loose {
            Some(side) => {
                even = scan::solid::in_order(points, side);
                &even[..]
            }
            None => points,
        };
        let side = |g: usize| Side {
            kind: &kinds[g],
            surface: &surfaces[g],
        };
        if rough.contains(&(g.min(h) as u32, g.max(h) as u32)) {
            let curve = Curve::Polyline(Arc::new(points.to_vec()));
            return (curve, points[0], points[points.len() - 1]);
        }
        // (as exact as the corners are)
        let off = |p: &Vec3| kinds[g].off(*p).abs().max(kinds[h].off(*p).abs());
        let worst = points.iter().map(off).fold(0.0, f64::max);
        border(
            points,
            side(g),
            side(h),
            alone,
            worst.clamp(fine, tol),
            size,
        )
    };
    let placed = TriMesh {
        vertices,
        triangles: mesh.t.clone(),
        ..Default::default()
    };
    let made = rebuild_tagged(
        &placed,
        tags,
        &surfaces,
        1e-9 * size,
        size,
        Refine::Curves(&draw),
        0.0,
        None,
    );
    if traced() {
        let what = made.as_ref().map(|m| m.0.len());
        eprintln!(
            "recognize: faces {what:?} made after {:.2?}",
            began.elapsed()
        );
    }
    let (mut faces, mut from) = made.unwrap_or_default();
    // whole balls and rings
    let seen: BTreeSet<u32> = from.iter().copied().collect();
    let bordered: BTreeSet<u32> = borders(mesh, tags).into_keys().map(|k| k.0).collect();
    for g in tags.iter().copied().collect::<BTreeSet<u32>>() {
        if seen.contains(&g) || bordered.contains(&g) {
            continue;
        }
        let Some(ball) = whole(&kinds[g as usize]) else {
            return Err(Trouble::of("a closed face", [g]));
        };
        let t = first[g as usize].unwrap_or(0);
        let out = kinds[g as usize].normal(mesh.facets[t].mid);
        let inward = out.dot(mesh.facets[t].n) < 0.0;
        for mut f in ball.faces {
            if inward {
                f.same_sense = !f.same_sense;
                for l in &mut f.loops {
                    *l = l.reversed();
                }
            }
            faces.push(f);
            from.push(g);
        }
    }
    if faces.is_empty() {
        return Err(Trouble::of("no faces", []));
    }
    let part = Part {
        name: name.to_string(),
        faces,
        ..Default::default()
    };
    // the solid must be closed, and hold what the mesh does and what its surfaces bulge over it
    let mut params = TessParams::for_part(&part);
    let mut long: Vec<f64> = Vec::new();
    for (t, g) in tags.iter().enumerate() {
        if !kinds[*g as usize].is_plane() {
            long.push(kinds[*g as usize].off(mesh.facets[t].mid).abs());
        }
    }
    long.sort_by(f64::total_cmp);
    if let Some(sag) = long.get(long.len() / 2) {
        params.deflection = params.deflection.min(sag.max(1e-5 * size));
    }
    // (as coarse as it is shown, and as fine as the mesh was)
    let meshed = |params: &TessParams| -> Result<(TriMesh, Vec<u32>), Trouble> {
        let (m, marks, rep) = tessellate_part_tagged(&part, params);
        if rep.failed_faces > 0 {
            if traced() {
                eprintln!("recognize: {:?}", rep.failures);
            }
            let bad = rep.failures.iter().map(|f| from[f.0]);
            return Err(Trouble::of("faces do not mesh", bad));
        }
        let (m, marks) = weld_tagged(&m, &marks, 1e-7 * size);
        let open = left_open(&part, &m, &marks, &from, size);
        match open.bad.is_empty() {
            true => Ok((m, marks)),
            false => Err(open),
        }
    };
    let shown = TessParams::for_part(&part);
    if params.deflection < shown.deflection {
        meshed(&shown)?;
    }
    let (m, marks) = meshed(&params)?;
    // (a face that covers the other side of its borders)
    let mut areas = vec![(0.0, 0.0); kinds.len()];
    for (f, g) in mesh.facets.iter().zip(tags) {
        areas[*g as usize].0 += f.area;
    }
    for (t, f) in m.triangles.iter().zip(&marks) {
        let [a, b, c] = t.map(|i| m.vertices[i as usize]);
        areas[from[*f as usize] as usize].1 += 0.5 * (b - a).cross(c - a).length();
    }
    let wrong = |a: &(f64, f64)| a.1 > 1.5 * a.0 + tol * size || a.0 > 1.5 * a.1 + tol * size;
    let bad = (0..kinds.len() as u32).filter(|g| wrong(&areas[*g as usize]));
    let bad: BTreeSet<u32> = bad.collect();
    if !bad.is_empty() {
        if traced() {
            for g in bad.iter().take(5) {
                let g = *g as usize;
                eprintln!("recognize: areas {:?}, {:?}", areas[g], kinds[g]);
            }
        }
        return Err(Trouble::of("faces cover the wrong side", bad));
    }
    let volume = |v: &[Vec3], tris: &[[u32; 3]]| -> f64 {
        let o = v.first().copied().unwrap_or(Vec3::ZERO);
        let six = |t: &[u32; 3]| {
            let [a, b, c] = t.map(|i| v[i as usize] - o);
            a.dot(b.cross(c))
        };
        tris.iter().map(six).sum::<f64>() / 6.0
    };
    let mut want = volume(mesh.v, &mesh.t);
    let mut slack = 1e-5 * want.abs();
    for (f, g) in mesh.facets.iter().zip(tags) {
        if facet[*g as usize] {
            continue;
        }
        let by = bulge(&kinds[*g as usize], f.mid, f.n, f.area);
        want += by;
        slack += 0.35 * by.abs() + 0.05 * tol * f.area;
    }
    let mut got = volume(&m.vertices, &m.triangles);
    for (t, g) in m.triangles.iter().zip(&marks) {
        let [a, b, c] = t.map(|i| m.vertices[i as usize]);
        let n = (b - a).cross(c - a) * 0.5;
        let g = from[*g as usize] as usize;
        if facet[g] {
            continue;
        }
        let kind = &kinds[g];
        got += bulge(kind, (a + b + c) * (1.0 / 3.0), n, n.length());
    }
    if traced() {
        eprintln!("recognize: built after {:.2?}", began.elapsed());
    }
    if (got - want).abs() > slack {
        if traced() {
            eprintln!("recognize: volume {got} for {want}, slack {slack}");
        }
        if loose.is_none() {
            return Err(Trouble::of("volume", []));
        }
        // (what each face holds over one point, in the mesh and in the solid)
        let o = mesh.v.first().copied().unwrap_or(Vec3::ZERO);
        let six = |v: &[Vec3], t: &[u32; 3]| {
            let [a, b, c] = t.map(|i| v[i as usize] - o);
            a.dot(b.cross(c)) / 6.0
        };
        let mut by = vec![0.0; kinds.len()];
        for (t, g) in mesh.t.iter().zip(tags) {
            by[*g as usize] -= six(mesh.v, t);
        }
        for (t, f) in m.triangles.iter().zip(&marks) {
            by[from[*f as usize] as usize] += six(&m.vertices, t);
        }
        let most = by.iter().map(|d: &f64| d.abs()).fold(0.0, f64::max);
        let off = (0..kinds.len() as u32).filter(|g| by[*g as usize].abs() > 0.3 * most);
        return Err(Trouble::of("volume", off));
    }
    let mut count = Recognized::default();
    for g in from.iter().collect::<BTreeSet<_>>() {
        let n = match (&kinds[*g as usize], facet[*g as usize]) {
            (_, true) => &mut count.facets,
            (Kind::Plane { .. }, _) => &mut count.planes,
            (Kind::Cylinder { .. }, _) => &mut count.cylinders,
            (Kind::Cone { .. }, _) => &mut count.cones,
            (Kind::Sphere { .. }, _) => &mut count.spheres,
            (Kind::Torus { .. }, _) => &mut count.tori,
        };
        *n += 1;
    }
    Ok((part, count))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::boolean;
    use crate::primitives::{box_part, cone_part, cylinder_part, sphere_part, torus_part};
    use crate::tess::{tessellate_part, TessParams};
    use crate::topo::Face;
    use crate::xform::Xform;
    use nurbix_mesh::csg::BoolOp;

    /// `part` tessellated and welded as an STL of it would be, and made a solid again.
    fn round_trip(part: &Part) -> (Part, Recognized, f64) {
        let (mut m, _) = tessellate_part(part, &TessParams::for_part(part));
        m.weld(1e-6);
        let v = m.signed_volume();
        let (out, count) = mesh_to_brep(&m.vertices, &m.triangles, "mesh", 1e-4);
        (out, count, v)
    }

    fn closed_volume(p: &Part) -> f64 {
        let (mut m, rep) = tessellate_part(p, &TessParams::for_part(p));
        assert_eq!(rep.failed_faces, 0, "{:?}", rep.failures);
        let v = m.signed_volume();
        m.weld(1e-6);
        assert!(m.is_watertight());
        v
    }

    #[test]
    fn a_drilled_block_comes_back_as_planes_and_a_cylinder() {
        let block = box_part(40.0, 30.0, 10.0);
        let hole =
            cylinder_part(5.0, 30.0).transformed(&Xform::translation(Vec3::new(20.0, 15.0, -10.0)));
        let drilled = boolean(&block, &hole, BoolOp::Subtract).unwrap();
        let (solid, count, v) = round_trip(&drilled);
        assert_eq!(
            (count.planes, count.cylinders, count.facets),
            (6, 1, 0),
            "{count:?}"
        );
        assert_eq!(solid.faces.len(), 7);
        let hole_face = solid
            .faces
            .iter()
            .find_map(|f| match f.surface {
                Surface::Cylinder { radius, .. } => Some((radius, f.same_sense)),
                _ => None,
            })
            .unwrap();
        assert!(
            (hole_face.0 - 5.0).abs() < 1e-4 && !hole_face.1,
            "{hole_face:?}"
        );
        assert!((closed_volume(&solid) - v).abs() < 1e-3 * v);
    }

    #[test]
    fn a_cylinder_is_two_planes_and_a_band() {
        let (solid, count, v) = round_trip(&cylinder_part(8.0, 20.0));
        assert_eq!((count.planes, count.cylinders), (2, 1), "{count:?}");
        assert_eq!(solid.faces.len(), 3);
        assert!((closed_volume(&solid) - v).abs() < 1e-3 * v);
    }

    #[test]
    fn a_ball_a_cone_and_a_torus_come_back_as_themselves() {
        let (ball, count, v) = round_trip(&sphere_part(10.0));
        assert_eq!(
            (count.spheres, count.facets, count.cylinders),
            (1, 0, 0),
            "{count:?}"
        );
        // the exact ball: two halves, as a sphere is made
        assert_eq!(ball.faces.len(), 2);
        match ball.faces[0].surface {
            Surface::Sphere { frame, radius } => {
                assert!(
                    (radius - 10.0).abs() < 1e-3 && frame.o.length() < 1e-3,
                    "{radius}"
                );
            }
            _ => panic!("not a sphere"),
        }
        assert!(ball.faces[0].same_sense);
        assert!((closed_volume(&ball) - v).abs() < 1e-3 * v);

        let (cone, count, v) = round_trip(&cone_part(8.0, 20.0));
        assert_eq!(
            (count.cones, count.planes, count.facets),
            (1, 1, 0),
            "{count:?}"
        );
        let semi = cone
            .faces
            .iter()
            .find_map(|f| match f.surface {
                Surface::Cone { semi_angle, .. } => Some(semi_angle),
                _ => None,
            })
            .unwrap();
        assert!((semi - (8.0f64 / 20.0).atan()).abs() < 1e-3, "{semi}");
        assert!((closed_volume(&cone) - v).abs() < 1e-3 * v);

        let (ring, count, v) = round_trip(&torus_part(20.0, 5.0));
        assert_eq!((count.tori, count.facets), (1, 0), "{count:?}");
        match ring.faces[0].surface {
            Surface::Torus { major, minor, .. } => {
                assert!((major - 20.0).abs() < 1e-3 && (minor - 5.0).abs() < 1e-3);
            }
            _ => panic!("not a torus"),
        }
        assert!((closed_volume(&ring) - v).abs() < 1e-3 * v);
    }

    #[test]
    fn a_ball_drilled_through_is_a_sphere_and_a_cylinder() {
        let ball = sphere_part(10.0);
        let bore =
            cylinder_part(5.0, 30.0).transformed(&Xform::translation(Vec3::new(0.0, 0.0, -15.0)));
        let drilled = boolean(&ball, &bore, BoolOp::Subtract).unwrap();
        let (solid, count, v) = round_trip(&drilled);
        assert_eq!(
            (count.spheres, count.cylinders, count.facets),
            (1, 1, 0),
            "{count:?}"
        );
        let hole = solid
            .faces
            .iter()
            .find_map(|f| match f.surface {
                Surface::Cylinder { radius, .. } => Some((radius, f.same_sense)),
                _ => None,
            })
            .unwrap();
        assert!((hole.0 - 5.0).abs() < 1e-3 && !hole.1, "{hole:?}");
        assert!((closed_volume(&solid) - v).abs() < 5e-3 * v);
    }

    #[test]
    fn a_domed_post_is_a_plane_a_cylinder_and_a_sphere() {
        // a post of radius 5, 20 high, its top a half ball meeting the side tangentially
        let post = cylinder_part(5.0, 20.0);
        let dome = sphere_part(5.0).transformed(&Xform::translation(Vec3::new(0.0, 0.0, 20.0)));
        let part = boolean(&post, &dome, BoolOp::Union).unwrap();
        let (solid, count, v) = round_trip(&part);
        assert_eq!(
            (count.planes, count.cylinders, count.spheres, count.facets),
            (1, 1, 1, 0),
            "{count:?}"
        );
        assert!((closed_volume(&solid) - v).abs() < 5e-3 * v);
    }

    fn meshed(part: &Part, deflection: f64) -> TriMesh {
        let params = TessParams {
            deflection,
            ..TessParams::for_part(part)
        };
        let (mut m, _) = tessellate_part(part, &params);
        m.weld(1e-6);
        m
    }

    fn kinds(c: &Recognized) -> [usize; 6] {
        [c.planes, c.cylinders, c.spheres, c.cones, c.tori, c.facets]
    }

    #[test]
    fn a_rounded_post_is_known_however_fine_its_mesh_is() {
        let post = cylinder_part(8.0, 20.0);
        let top = |e: &Arc<Edge>| e.start.z > 19.9 && e.end.z > 19.9;
        let rim = post.edges().iter().position(top).unwrap();
        let rounded = crate::fillet::fillet_edge(&post, rim, 2.0, false).unwrap();
        let v = closed_volume(&rounded);
        for deflection in [0.2, 0.1, 0.04, 0.01] {
            let m = meshed(&rounded, deflection);
            let (solid, count) = mesh_to_brep(&m.vertices, &m.triangles, "mesh", 1e-4);
            assert_eq!(kinds(&count), [2, 1, 0, 0, 1, 0], "{deflection}");
            assert_eq!(solid.faces.len(), 4, "{deflection}");
            // (nearer the solid than its mesh is)
            assert!((closed_volume(&solid) - v).abs() < 1e-3 * v, "{deflection}");
        }
    }

    #[test]
    fn a_flat_ring_is_no_ball_though_its_edges_are_on_one() {
        // a bushing with a chamfer: every two of its circles are on a ball
        let ring = boolean(
            &cylinder_part(20.0, 6.0),
            &cylinder_part(9.0, 20.0).transformed(&Xform::translation(Vec3::new(0.0, 0.0, -5.0))),
            BoolOp::Subtract,
        )
        .unwrap();
        let top = |e: &Arc<Edge>| {
            let far = |p: Vec3| p.x.hypot(p.y) > 19.0 && p.z > 5.9;
            far(e.start) && far(e.end)
        };
        let rim = ring.edges().iter().position(top).unwrap();
        let ring = crate::fillet::fillet_edge(&ring, rim, 1.0, true).unwrap();
        let v = closed_volume(&ring);
        for deflection in [0.3, 0.1, 0.02] {
            let m = meshed(&ring, deflection);
            let (solid, count) = mesh_to_brep(&m.vertices, &m.triangles, "mesh", 1e-4);
            assert_eq!(kinds(&count), [2, 2, 0, 1, 0, 0], "{deflection}");
            assert!((closed_volume(&solid) - v).abs() < 1e-3 * v, "{deflection}");
        }
    }

    #[test]
    fn a_hole_of_a_mesh_has_a_round_edge_that_can_be_rounded() {
        let hole =
            cylinder_part(5.0, 30.0).transformed(&Xform::translation(Vec3::new(20.0, 15.0, -10.0)));
        let drilled = boolean(&box_part(40.0, 30.0, 10.0), &hole, BoolOp::Subtract).unwrap();
        let (solid, _, _) = round_trip(&drilled);
        let round = |e: &Arc<Edge>| matches!(e.curve, Curve::Circle { .. }) && e.start.z > 9.0;
        let rim = solid.edges().iter().position(round).expect("a true circle");
        let rounded = crate::fillet::fillet_edge(&solid, rim, 1.0, false).unwrap();
        let ring = |f: &Face| match f.surface {
            Surface::Torus { major, minor, .. } => {
                (major - 6.0).abs() < 1e-4 && (minor - 1.0).abs() < 1e-9
            }
            _ => false,
        };
        assert!(rounded.faces.iter().any(ring));
        closed_volume(&rounded);
    }

    /// A block whose top is waved both ways, as a mesh.
    fn waved(n: usize) -> TriMesh {
        let at = |i: usize, j: usize| {
            let (x, y) = (i as f64 / n as f64, j as f64 / n as f64);
            let wave = (7.0 * x).sin() * (5.0 * y + 0.6).cos() + 0.4 * (3.0 * x * y).sin();
            Vec3::new(40.0 * x, 30.0 * y, 12.0 + 1.5 * wave)
        };
        let mut m = TriMesh::default();
        let mut quad = |a: Vec3, b: Vec3, c: Vec3, d: Vec3| {
            let k = m.vertices.len() as u32;
            m.vertices.extend([a, b, c, d]);
            m.triangles.extend([[k, k + 1, k + 2], [k, k + 2, k + 3]]);
        };
        let low = |p: Vec3| Vec3::new(p.x, p.y, 0.0);
        for i in 0..n {
            for j in 0..n {
                quad(at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1));
                let floor = [at(i, j), at(i, j + 1), at(i + 1, j + 1), at(i + 1, j)];
                let [a, b, c, d] = floor.map(low);
                quad(a, b, c, d);
            }
            let sides = [
                (at(i, 0), at(i + 1, 0)),
                (at(n, i), at(n, i + 1)),
                (at(i + 1, n), at(i, n)),
                (at(0, i + 1), at(0, i)),
            ];
            for (a, b) in sides {
                quad(low(a), low(b), b, a);
            }
        }
        m.weld(1e-9);
        m
    }

    #[test]
    fn a_free_form_top_is_one_face_and_what_is_drilled_elsewhere_stays_exact() {
        let m = waved(24);
        assert!(m.is_watertight());
        let v = m.signed_volume();
        let (solid, count) = mesh_to_brep(&m.vertices, &m.triangles, "mesh", 1e-4);
        assert_eq!(kinds(&count), [5, 0, 0, 0, 0, 1]);
        assert_eq!(solid.faces.len(), 6);
        assert!((closed_volume(&solid) - v).abs() < 1e-6 * v);
        // a blind hole from below ends well under the top: its faces are exact, the top whole
        let drill =
            cylinder_part(4.0, 10.0).transformed(&Xform::translation(Vec3::new(20.0, 15.0, -5.0)));
        let drilled = crate::exact::boolean_exact(&solid, &drill, BoolOp::Subtract).unwrap();
        assert_eq!(drilled.faces.len(), 8);
        let gone = std::f64::consts::PI * 16.0 * 5.0;
        assert!((closed_volume(&drilled) - (v - gone)).abs() < 1e-3 * v);
        // one through the top is not for the exact way, but it is made
        let drill =
            cylinder_part(4.0, 40.0).transformed(&Xform::translation(Vec3::new(20.0, 15.0, -5.0)));
        assert!(crate::exact::boolean_exact(&solid, &drill, BoolOp::Subtract).is_err());
        let through = boolean(&solid, &drill, BoolOp::Subtract).unwrap();
        assert!(closed_volume(&through) < v - 0.8 * std::f64::consts::PI * 16.0 * 10.0);
    }

    #[test]
    fn a_low_roof_is_planes() {
        // a hip roof on a block: its four slopes meet at less than a coarse round's steps
        let (a, b, h, top) = (30.0, 20.0, 8.0, 11.0);
        let v = |x: f64, y: f64, z: f64| Vec3::new(x, y, z);
        let points = vec![
            v(0.0, 0.0, 0.0),
            v(a, 0.0, 0.0),
            v(a, b, 0.0),
            v(0.0, b, 0.0),
            v(0.0, 0.0, h),
            v(a, 0.0, h),
            v(a, b, h),
            v(0.0, b, h),
            v(10.0, 10.0, top),
            v(20.0, 10.0, top),
        ];
        let tris: Vec<[u32; 3]> = vec![
            [0, 2, 1],
            [0, 3, 2],
            [0, 1, 5],
            [0, 5, 4],
            [1, 2, 6],
            [1, 6, 5],
            [2, 3, 7],
            [2, 7, 6],
            [3, 0, 4],
            [3, 4, 7],
            [4, 5, 9],
            [4, 9, 8],
            [5, 6, 9],
            [6, 7, 8],
            [6, 8, 9],
            [7, 4, 8],
        ];
        let (solid, count) = mesh_to_brep(&points, &tris, "roof", 1e-4);
        assert_eq!(kinds(&count), [9, 0, 0, 0, 0, 0]);
        assert_eq!(solid.faces.len(), 9);
        assert!(solid
            .edges()
            .iter()
            .all(|e| !matches!(e.curve, Curve::Polyline(_))));
    }
}
