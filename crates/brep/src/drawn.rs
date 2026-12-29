//! The meshes of the faces drawn last. An operation is checked by drawing the whole body it
//! made, a chain of them step by step, and the body shown is drawn once more: each time all but
//! a few of its faces are the very ones of the time before. Those are not drawn again.
//!
//! A face is taken for the same only where its surface, its edges (the same ones in memory,
//! which are not changed once made) and what it is drawn with are the same to the last bit, so
//! that what is found here is what drawing it would give.

use crate::geom::{Curve, Surface};
use crate::tess::{FaceMesh, TessParams};
use crate::topo::Face;
use nurbix_mesh::weld::{Quick, QuickMap};
use std::hash::Hasher;
use std::sync::{Arc, Mutex, PoisonError};

/// What a face is drawn with, and whether as it is (see `tessellate_part_laid`).
pub(crate) type How = (TessParams, bool);

struct Drawn {
    face: Face,
    how: How,
    mesh: Arc<FaceMesh>,
}

/// The faces drawn last and those before them: once there are too many of the first, they
/// become the second, and the second are forgotten.
#[derive(Default)]
struct Shelf {
    last: QuickMap<u64, Vec<Drawn>>,
    before: QuickMap<u64, Vec<Drawn>>,
    /// About how many points the faces of `last` hold.
    held: usize,
}

const SHELVES: usize = 16;
/// How many points one shelf holds, of the last and as many of those before (in all some
/// 100 MB at the most).
const ROOM: usize = 40_000;

static SHELF: [Mutex<Option<Shelf>>; SHELVES] = [const { Mutex::new(None) }; SHELVES];

/// The numbers a surface is given by, those it holds elsewhere by their address.
fn numbers(s: &Surface) -> ([u64; 16], usize) {
    let mut out = [0; 16];
    let mut n = 0;
    let mut put = |x: u64| {
        out[n] = x;
        n += 1;
    };
    let vec = |v: &nurbix_nurbs::Vec3| [v.x.to_bits(), v.y.to_bits(), v.z.to_bits()];
    let frame = |f: &crate::geom::Frame| [vec(&f.o), vec(&f.x), vec(&f.y), vec(&f.z)];
    match s {
        Surface::Plane(f) => {
            put(0);
            frame(f).as_flattened().iter().for_each(|x| put(*x));
        }
        Surface::Cylinder { frame: f, radius } => {
            put(1);
            frame(f).as_flattened().iter().for_each(|x| put(*x));
            put(radius.to_bits());
        }
        Surface::Cone {
            frame: f,
            radius,
            semi_angle,
        } => {
            put(2);
            frame(f).as_flattened().iter().for_each(|x| put(*x));
            put(radius.to_bits());
            put(semi_angle.to_bits());
        }
        Surface::Sphere { frame: f, radius } => {
            put(3);
            frame(f).as_flattened().iter().for_each(|x| put(*x));
            put(radius.to_bits());
        }
        Surface::Torus {
            frame: f,
            major,
            minor,
        } => {
            put(4);
            frame(f).as_flattened().iter().for_each(|x| put(*x));
            put(major.to_bits());
            put(minor.to_bits());
        }
        Surface::Nurbs(p) => {
            put(5);
            put(p.address() as u64);
        }
        Surface::Mesh(m) => {
            put(6);
            put(Arc::as_ptr(m) as u64);
        }
        Surface::Revolution {
            curve,
            origin,
            axis,
        } => {
            put(7);
            put(Arc::as_ptr(curve) as u64);
            vec(origin).iter().for_each(|x| put(*x));
            vec(axis).iter().for_each(|x| put(*x));
        }
        Surface::Screw {
            curve,
            origin,
            axis,
            pitch,
        } => {
            put(8);
            put(Arc::as_ptr(curve) as u64);
            vec(origin).iter().for_each(|x| put(*x));
            vec(axis).iter().for_each(|x| put(*x));
            put(pitch.to_bits());
        }
        Surface::Extrusion { curve, dir } => {
            put(9);
            put(Arc::as_ptr(curve) as u64);
            vec(dir).iter().for_each(|x| put(*x));
        }
        Surface::Offset { base, d } => {
            put(10);
            put(Arc::as_ptr(base) as u64);
            put(d.to_bits());
        }
    }
    (out, n)
}

fn same(a: &Face, b: &Face) -> bool {
    let edges = |f: &Face| -> usize { f.loops.iter().map(|l| l.coedges.len()).sum() };
    a.same_sense == b.same_sense
        && a.loops.len() == b.loops.len()
        && edges(a) == edges(b)
        && numbers(&a.surface) == numbers(&b.surface)
        && a.loops.iter().zip(&b.loops).all(|(k, l)| {
            k.coedges.len() == l.coedges.len()
                && (k.coedges.iter().zip(&l.coedges))
                    .all(|(c, d)| c.forward == d.forward && Arc::ptr_eq(&c.edge, &d.edge))
        })
}

fn same_how(a: &How, b: &How) -> bool {
    let bits = |(p, as_is): &How| {
        let sizes = [p.deflection.to_bits(), p.max_angle.to_bits()];
        (sizes, p.refine, *as_is)
    };
    bits(a) == bits(b)
}

fn key(face: &Face, how: &How) -> u64 {
    let mut h = Quick::default();
    let (numbers, n) = numbers(&face.surface);
    numbers[..n].iter().for_each(|x| h.write_u64(*x));
    for c in face.loops.iter().flat_map(|l| &l.coedges) {
        h.write_u64(Arc::as_ptr(&c.edge) as u64 ^ u64::from(c.forward));
    }
    h.write_u64(how.0.deflection.to_bits());
    h.write_u64(how.0.max_angle.to_bits());
    h.write_u64(u64::from(how.0.refine) << 2 | u64::from(how.1) << 1 | u64::from(face.same_sense));
    h.finish()
}

/// About how many points a face and its mesh hold in memory.
fn weight(face: &Face, mesh: &FaceMesh) -> usize {
    let of_curve = |c: &Curve| match c {
        Curve::Nurbs(n) => n.control_points().len(),
        Curve::Polyline(p) => p.len(),
        _ => 1,
    };
    let edges = face.loops.iter().flat_map(|l| &l.coedges);
    let of_surface = match &face.surface {
        Surface::Nurbs(p) => p.inner().control_points().len(),
        _ => 1,
    };
    let of_mesh = mesh.0.as_ref().map_or(0, |m| m.vertices.len());
    8 + of_mesh + of_surface + edges.map(|c| 4 + of_curve(&c.edge.curve)).sum::<usize>()
}

/// The mesh `draw` makes of `face`, or that it made of it before.
pub(crate) fn drawn(face: &Face, how: How, draw: impl FnOnce() -> FaceMesh) -> FaceMesh {
    // (a face given by its triangles is copied as fast from there)
    if face.is_mesh() {
        return draw();
    }
    let key = key(face, &how);
    let shelf = &SHELF[(key >> 40) as usize % SHELVES];
    let open = || shelf.lock().unwrap_or_else(PoisonError::into_inner);
    let is_it = |d: &Drawn| same(&d.face, face) && same_how(&d.how, &how);
    let found = {
        let mut shelf = open();
        let shelf = shelf.get_or_insert_default();
        let mut found = None;
        if let Some(d) = shelf
            .last
            .get(&key)
            .and_then(|v| v.iter().find(|d| is_it(d)))
        {
            found = Some(d.mesh.clone());
        } else if let Some(v) = shelf.before.get_mut(&key) {
            if let Some(at) = v.iter().position(is_it) {
                let d = v.swap_remove(at);
                found = Some(d.mesh.clone());
                put(shelf, key, d);
            }
        }
        found
    };
    if let Some(mesh) = found {
        return FaceMesh::clone(&mesh);
    }
    let mesh = Arc::new(draw());
    let d = Drawn {
        face: face.clone(),
        how,
        mesh: mesh.clone(),
    };
    put(open().get_or_insert_default(), key, d);
    FaceMesh::clone(&mesh)
}

fn put(shelf: &mut Shelf, key: u64, d: Drawn) {
    let weight = weight(&d.face, &d.mesh);
    if weight > ROOM / 4 {
        return;
    }
    if shelf.held + weight > ROOM {
        shelf.before = std::mem::take(&mut shelf.last);
        shelf.held = 0;
    }
    shelf.held += weight;
    shelf.last.entry(key).or_default().push(d);
}
