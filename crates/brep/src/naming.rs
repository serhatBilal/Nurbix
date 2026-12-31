//! Names of faces by where they come from, so that references to faces and edges hold when
//! what is under them changes size or shape.
//!
//! A base solid's faces are named by their order (`0.f3`: the builders give a solid of one
//! topology its faces in one order whatever its sizes). A feature's result keeps the names of
//! the faces it was made from — a face of the result lying on the surface of a face of the
//! base has that face's name — names the faces a tool brought by the tool's own names
//! (`2.t.0.f1`) and the faces it made itself by their order (`2.n0`); `2` is the feature's
//! place in the body's history. A face cut into several keeps its name on the first piece,
//! the others add `#1`, `#2`.
//!
//! An edge is then named by the two faces it lies between (and which of the edges between
//! them it is), a face by its own name; references hold [`name_hash`] of the names.

use crate::geom::Surface;
use crate::topo::{Edge, Face, Part};
use nurbix_nurbs::Vec3;
use std::collections::HashMap;
use std::sync::Arc;

/// A name as a number (FNV-1a): the same for the same name always.
pub fn name_hash(name: &str) -> u64 {
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    for b in name.bytes() {
        h ^= b as u64;
        h = h.wrapping_mul(0x0100_0000_01b3);
    }
    h
}

/// The middle of a face: the mean of points of its outlines (the same whichever way its edges
/// run).
pub fn face_middle(f: &Face) -> Vec3 {
    let (mut sum, mut n) = (Vec3::ZERO, 0.0);
    for ce in f.loops.iter().flat_map(|l| &l.coedges) {
        let (ta, tb) = ce.edge.range();
        for k in 0..4 {
            sum += ce.edge.curve.point(ta + (tb - ta) * (k as f64 + 0.5) / 4.0);
            n += 1.0;
        }
    }
    sum * (1.0 / f64::max(n, 1.0))
}

fn unit(v: Vec3) -> Vec3 {
    v * (1.0 / v.length().max(1e-300))
}

/// Whether two faces lie on one surface (whichever way they face): the same plane, the same
/// cylinder, cone, sphere or torus, or the very same free-form surface.
pub fn same_surface(a: &Surface, b: &Surface, size: f64) -> bool {
    let tol = 1e-7 * size.max(1e-9);
    let coaxial = |f: &crate::geom::Frame, g: &crate::geom::Frame| {
        let off = g.o - f.o;
        let z = unit(f.z);
        unit(g.z).cross(z).length() < 1e-7 && (off - z * off.dot(z)).length() < tol
    };
    match (a, b) {
        (Surface::Plane(f), Surface::Plane(g)) => {
            let n = unit(f.z);
            unit(g.z).cross(n).length() < 1e-7 && (g.o - f.o).dot(n).abs() < tol
        }
        (
            Surface::Cylinder {
                frame: f,
                radius: r,
            },
            Surface::Cylinder {
                frame: g,
                radius: s,
            },
        ) => (r - s).abs() < tol && coaxial(f, g),
        (
            Surface::Cone {
                frame: f,
                radius: r,
                semi_angle: p,
            },
            Surface::Cone {
                frame: g,
                radius: s,
                semi_angle: q,
            },
        ) => {
            // the same cone may be given from another point of its axis
            let along = (g.o - f.o).dot(unit(f.z));
            (p - q).abs() < 1e-9 && coaxial(f, g) && (r + along * p.tan() - s).abs() < tol
        }
        (
            Surface::Sphere {
                frame: f,
                radius: r,
            },
            Surface::Sphere {
                frame: g,
                radius: s,
            },
        ) => (r - s).abs() < tol && (f.o - g.o).length() < tol,
        (
            Surface::Torus {
                frame: f,
                major: r,
                minor: m,
            },
            Surface::Torus {
                frame: g,
                major: s,
                minor: n,
            },
        ) => {
            (r - s).abs() < tol
                && (m - n).abs() < tol
                && coaxial(f, g)
                && (g.o - f.o).dot(unit(f.z)).abs() < tol
        }
        (Surface::Nurbs(p), Surface::Nurbs(q)) => std::ptr::eq(p.inner(), q.inner()),
        (Surface::Mesh(p), Surface::Mesh(q)) => Arc::ptr_eq(p, q),
        (Surface::Offset { base: p, d }, Surface::Offset { base: q, d: e }) => {
            (d - e).abs() < tol && same_surface(p, q, size)
        }
        _ => false,
    }
}

/// Names for the faces of a base solid: by their order.
pub fn name_base(part: &mut Part) {
    part.names = (0..part.faces.len()).map(|i| format!("0.f{i}")).collect();
}

/// The names of `part`'s faces: its own, or those of a base solid when it has none (a solid
/// read from a file).
fn names_of(part: &Part) -> Vec<String> {
    if part.names.len() == part.faces.len() {
        part.names.clone()
    } else {
        (0..part.faces.len()).map(|i| format!("0.f{i}")).collect()
    }
}

/// Name the faces of `result`, made from `base` (and with `tool`) by the feature at `place`
/// of a body's history: see the module's description.
pub fn inherit(result: &mut Part, base: &Part, tool: Option<&Part>, place: usize) {
    let size = result
        .bounds()
        .map_or(1.0, |(lo, hi)| (hi - lo).length())
        .max(1e-9);
    let base_names = names_of(base);
    let tool_names = tool.map(names_of);
    let middles = |p: &Part| -> Vec<Vec3> { p.faces.iter().map(face_middle).collect() };
    let (base_mid, tool_mid) = (middles(base), tool.map(middles));
    // of the faces of `from` on the surface of `f`, the one whose middle is nearest
    let source = |f: &Face, from: &Part, mids: &[Vec3]| -> Option<usize> {
        let m = face_middle(f);
        (0..from.faces.len())
            .filter(|&i| same_surface(&f.surface, &from.faces[i].surface, size))
            .min_by(|a, b| (mids[*a] - m).length().total_cmp(&(mids[*b] - m).length()))
    };
    let mut names = Vec::with_capacity(result.faces.len());
    let mut fresh = 0;
    for f in &result.faces {
        let name = if let Some(i) = source(f, base, &base_mid) {
            base_names[i].clone()
        } else if let Some(i) = tool
            .zip(tool_mid.as_ref())
            .and_then(|(t, mids)| source(f, t, mids))
        {
            format!(
                "{place}.t.{}",
                tool_names.as_ref().map_or("", |n| n[i].as_str())
            )
        } else {
            fresh += 1;
            format!("{place}.n{}", fresh - 1)
        };
        names.push(name);
    }
    result.names = told_apart(names);
    keep_parted(result, base, size);
}

/// The edges of `result` that run along one of `base` parting a surface on purpose
/// ([`Edge::parting`]) and part it still, marked so: a step may have made its edges anew.
fn keep_parted(result: &mut Part, base: &Part, size: f64) {
    let marked = base.edges();
    let marked: Vec<&Arc<Edge>> = marked.iter().filter(|e| e.parting).collect();
    if marked.is_empty() {
        return;
    }
    let mut beside: HashMap<*const Edge, Vec<usize>> = HashMap::new();
    for (i, f) in result.faces.iter().enumerate() {
        for ce in f.loops.iter().flat_map(|l| &l.coedges) {
            beside.entry(Arc::as_ptr(&ce.edge)).or_default().push(i);
        }
    }
    let on = |p: Vec3, e: &Edge| {
        let (ta, tb) = e.range();
        let t = crate::exact::param_on(e, p).clamp(ta.min(tb), ta.max(tb));
        (e.curve.point(t) - p).length() < 1e-5 * size
    };
    let mut again: HashMap<*const Edge, Arc<Edge>> = HashMap::new();
    for e in result.edges() {
        let Some([a, b]) = beside.get(&Arc::as_ptr(&e)).map(Vec::as_slice) else {
            continue;
        };
        let (f, g) = (&result.faces[*a], &result.faces[*b]);
        let one = a != b && same_surface(&f.surface, &g.surface, size) && same_way(f, g);
        if e.parting || !one {
            continue;
        }
        let (ta, tb) = e.range();
        let points = [0.1, 0.5, 0.9].map(|k| e.curve.point(ta + k * (tb - ta)));
        if marked.iter().any(|m| points.iter().all(|p| on(*p, m))) {
            let mut edge = (*e).clone();
            edge.parting = true;
            again.insert(Arc::as_ptr(&e), Arc::new(edge));
        }
    }
    for ce in (result.faces.iter_mut())
        .flat_map(|f| &mut f.loops)
        .flat_map(|l| &mut l.coedges)
    {
        if let Some(edge) = again.get(&Arc::as_ptr(&ce.edge)) {
            ce.edge = edge.clone();
        }
    }
}

/// A face cut into several: the pieces after the first say which they are.
fn told_apart(mut names: Vec<String>) -> Vec<String> {
    let mut seen: HashMap<String, usize> = HashMap::new();
    for name in &mut names {
        let n = seen.entry(name.clone()).or_insert(0);
        if *n > 0 {
            *name = format!("{name}#{n}");
        }
        *n += 1;
    }
    names
}

/// Whether two faces on one surface face the same way.
fn same_way(a: &Face, b: &Face) -> bool {
    let along = match (&a.surface, &b.surface) {
        (Surface::Plane(f), Surface::Plane(g)) => f.z.dot(g.z) > 0.0,
        _ => true,
    };
    (a.same_sense == b.same_sense) == along
}

/// Name the faces of `result`, made from `base` with the copies of a pattern at `place` of a
/// body's history, `copies` being their faces as they show on it (those of a cut turned over).
/// Many of these lie on one surface, the floors of a row of pockets for one: a face goes by
/// the one that faces the same way and is nearest to it, whether that is of the base or a
/// copy's.
pub fn inherit_copies(result: &mut Part, base: &Part, copies: &Part, place: usize) {
    let size = result
        .bounds()
        .map_or(1.0, |(lo, hi)| (hi - lo).length())
        .max(1e-9);
    let own = names_of(base);
    let theirs = names_of(copies).into_iter();
    let theirs = theirs.map(|name| format!("{place}.t.{name}"));
    let known: Vec<(&Face, Vec3, String)> = (base.faces.iter().chain(&copies.faces))
        .zip(own.into_iter().chain(theirs))
        .map(|(f, name)| (f, face_middle(f), name))
        .collect();
    let mut fresh = 0;
    let mut names = Vec::with_capacity(result.faces.len());
    for f in &result.faces {
        let m = face_middle(f);
        // (the middles first: they are told apart far quicker than the surfaces are compared)
        let mut near: Option<(f64, &String)> = None;
        for (g, at, name) in &known {
            let off = (*at - m).length();
            if near.is_none_or(|(least, _)| off < least)
                && same_surface(&f.surface, &g.surface, size)
                && same_way(f, g)
            {
                near = Some((off, name));
            }
        }
        names.push(match near {
            Some((_, name)) => name.clone(),
            None => {
                fresh += 1;
                format!("{place}.n{}", fresh - 1)
            }
        });
    }
    result.names = told_apart(names);
    keep_parted(result, base, size);
}

/// The edges of `part` (indices into [`Part::edges`]) lying between the faces named (by
/// hash) `a` and `b`, in the edges' order; for `a` and `b` the same, those on that face alone
/// (a surface's free edges, a closed face's seam).
pub fn edges_between(part: &Part, a: u64, b: u64) -> Vec<usize> {
    if part.names.len() != part.faces.len() {
        return Vec::new();
    }
    let hashes: Vec<u64> = part.names.iter().map(|n| name_hash(n)).collect();
    let mut users: HashMap<*const Edge, Vec<usize>> = HashMap::new();
    for (fi, f) in part.faces.iter().enumerate() {
        for ce in f.loops.iter().flat_map(|l| &l.coedges) {
            let list = users.entry(Arc::as_ptr(&ce.edge)).or_default();
            if !list.contains(&fi) {
                list.push(fi);
            }
        }
    }
    part.edges()
        .iter()
        .enumerate()
        .filter(|(_, e)| {
            let fs = &users[&Arc::as_ptr(e)];
            match fs[..] {
                [f] => a == b && hashes[f] == a,
                [f, g] => (hashes[f] == a && hashes[g] == b) || (hashes[f] == b && hashes[g] == a),
                _ => false,
            }
        })
        .map(|(i, _)| i)
        .collect()
}

/// The name of edge `index` of `part`: the hashes of the names of the two faces it lies
/// between (the smaller first) and which of the edges between them it is.
pub fn edge_name(part: &Part, index: usize) -> Option<([u64; 2], u32)> {
    if part.names.len() != part.faces.len() {
        return None;
    }
    let e = part.edges().get(index)?.clone();
    let mut faces: Vec<usize> = Vec::new();
    for (fi, f) in part.faces.iter().enumerate() {
        let uses = f
            .loops
            .iter()
            .flat_map(|l| &l.coedges)
            .any(|c| Arc::ptr_eq(&c.edge, &e));
        if uses {
            faces.push(fi);
        }
    }
    let (fa, fb) = match faces[..] {
        [f] => (f, f),
        [f, g] => (f, g),
        _ => return None,
    };
    let (a, b) = (name_hash(&part.names[fa]), name_hash(&part.names[fb]));
    let nth = edges_between(part, a, b).iter().position(|i| *i == index)?;
    Some(([a.min(b), a.max(b)], nth as u32))
}

/// The face of `part` whose name has the hash `name`.
pub fn face_named(part: &Part, name: u64) -> Option<usize> {
    if part.names.len() != part.faces.len() {
        return None;
    }
    part.names.iter().position(|n| name_hash(n) == name)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::boolean::boolean;
    use crate::primitives::{box_part, cylinder_part};
    use crate::xform::Xform;
    use crate::EdgeRef;
    use nurbix_mesh::csg::BoolOp;

    fn named_box(x: f64, y: f64, z: f64) -> Part {
        let mut b = box_part(x, y, z);
        name_base(&mut b);
        b
    }

    /// The name of the planar face of `p` with the outward normal `n` (its first, in order).
    fn name_of(p: &Part, n: Vec3) -> String {
        let i = p
            .faces
            .iter()
            .position(|f| match &f.surface {
                Surface::Plane(fr) => {
                    (unit(fr.z) * if f.same_sense { 1.0 } else { -1.0 } - n).length() < 1e-9
                }
                _ => false,
            })
            .unwrap();
        p.names[i].clone()
    }

    #[test]
    fn faces_keep_their_names_through_a_cut_and_a_tool_brings_its_own() {
        let block = named_box(20.0, 10.0, 10.0);
        let mut drill = cylinder_part(2.0, 30.0);
        name_base(&mut drill);
        let drill = drill.transformed(&Xform::translation(Vec3::new(10.0, 5.0, -10.0)));
        let mut cut = boolean(&block, &drill, BoolOp::Subtract).unwrap();
        inherit(&mut cut, &block, Some(&drill), 1);
        assert_eq!(cut.names.len(), cut.faces.len());
        // the six faces of the block under their names, the hole's wall under the drill's
        let z = Vec3::new(0.0, 0.0, 1.0);
        for n in [
            z,
            z * -1.0,
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, -1.0, 0.0),
        ] {
            assert_eq!(name_of(&cut, n), name_of(&block, n));
        }
        let wall = cut
            .faces
            .iter()
            .position(|f| matches!(f.surface, Surface::Cylinder { .. }))
            .unwrap();
        assert!(
            cut.names[wall].starts_with("1.t.0.f"),
            "{}",
            cut.names[wall]
        );
        // a slot right across the top cuts it in two: the second piece says so
        let slot =
            box_part(4.0, 20.0, 4.0).transformed(&Xform::translation(Vec3::new(8.0, -5.0, 8.0)));
        let mut slotted = boolean(&block, &slot, BoolOp::Subtract).unwrap();
        inherit(&mut slotted, &block, Some(&slot), 1);
        let top = name_of(&block, z);
        assert_eq!(slotted.names.iter().filter(|n| **n == top).count(), 1);
        assert!(
            slotted.names.contains(&format!("{top}#1")),
            "{:?}",
            slotted.names
        );
        // no name twice
        let mut all = slotted.names.clone();
        all.sort();
        all.dedup();
        assert_eq!(all.len(), slotted.names.len());
    }

    #[test]
    fn an_edge_is_found_between_its_faces_where_its_place_would_mislead() {
        // the edge of a 20 × 10 × 10 block between its top and its far side (y = 10)
        let small = named_box(20.0, 10.0, 10.0);
        let far = small
            .edges()
            .iter()
            .position(|e| {
                e.start.z == 10.0 && e.end.z == 10.0 && e.start.y == 10.0 && e.end.y == 10.0
            })
            .unwrap();
        let r = EdgeRef::of(&small, far);
        assert!(r.faces.is_some());
        // the block made 30 deep: the far edge is at y = 30 now, and the near one (y = 0) is
        // the closer to where the edge was
        let deep = named_box(20.0, 30.0, 10.0);
        let by_name = &deep.edges()[r.resolve(&deep).unwrap()];
        assert!(by_name.start.y == 30.0 && by_name.end.y == 30.0 && by_name.start.z == 10.0);
        let by_place = EdgeRef {
            faces: None,
            index: 99,
            ..r
        };
        let misled = &deep.edges()[by_place.resolve(&deep).unwrap()];
        assert!(misled.start.y == 0.0, "the place alone picks the near edge");
        // a part without names: by its place, as before
        let bare = box_part(20.0, 10.0, 10.0);
        assert_eq!(EdgeRef::of(&bare, far).faces, None);
        assert_eq!(r.resolve(&bare), Some(far));
        // names are the same numbers always
        assert_eq!(name_hash("0.f3"), name_hash("0.f3"));
        assert_ne!(name_hash("0.f3"), name_hash("0.f4"));
        assert_eq!(face_named(&deep, name_hash("0.f2")), Some(2));
    }
}
