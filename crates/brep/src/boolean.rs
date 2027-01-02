//! B-Rep boolean operations.
//!
//! Both solids are tessellated with face labels, combined with a BSP mesh boolean that keeps
//! the labels, conformed into an edge-manifold mesh, and then every connected set of triangles
//! that came from the same source face becomes a new [`Face`] on that face's analytic surface.
//! Edges between result faces are shared polylines through the mesh vertices, so the result is
//! a closed B-Rep (accurate to the tessellation deflection along the new intersection edges).
#![allow(clippy::needless_range_loop)]

mod contact;
mod settle;

use crate::geom::{Curve, Frame, Surface};
use crate::tess::{tessellate_part, tessellate_part_tagged, TessParams};
use crate::topo::{CoEdge, Edge, Face, Loop, Part};
use nurbix_mesh::csg::{boolean_tagged_within, BoolOp};
use nurbix_mesh::repair::conform;
use nurbix_nurbs::Vec3;
use rayon::prelude::*;
use std::collections::{BTreeMap, HashMap, HashSet};
use std::sync::Arc;

#[derive(Debug, PartialEq, Eq)]
pub enum BoolError {
    /// The named operand could not be tessellated completely.
    TessellationFailed(&'static str),
    /// The named operand is not a closed solid.
    NotClosed(&'static str),
    /// The result has no volume (e.g. disjoint intersection).
    EmptyResult,
    /// The reconstructed boundary could not be assembled into closed loops.
    BrokenBoundary,
    /// The solids touch along a line where the result would have no thickness (a hole that
    /// comes right up to a side): no solid.
    NoThickness,
    /// The cut shattered into slivers (faces of the two operands nearly in each other's
    /// planes, split by them again and again).
    Shattered,
    /// The faces of the first cannot be parted by the second, and why.
    Unparted(crate::exact::SplitError),
    /// The meshes' BSP grew past [`CSG_BUDGET`]: given up rather than left running for minutes.
    TooCostly,
}

/// Polygon vertices the mesh boolean may classify before it is given up (some four seconds).
/// A crumpled or shattering cut can otherwise take minutes and gigabytes; sound cuts on the
/// corpus stay below it (the largest near 97 million), as does the convex worst case of two
/// spheres of 2300 triangles each (16 million: the tree of a convex mesh is a chain as long
/// as the mesh, so its work grows with the square of its size).
const CSG_BUDGET: u64 = 100_000_000;

impl std::fmt::Display for BoolError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            BoolError::TessellationFailed("A") => f.write_str("operand A could not be tessellated"),
            BoolError::TessellationFailed(_) => f.write_str("operand B could not be tessellated"),
            BoolError::NotClosed("A") => f.write_str("operand A is not a closed solid"),
            BoolError::NotClosed("B") => f.write_str("operand B is not a closed solid"),
            BoolError::NotClosed("walls") => f.write_str("the walls do not close"),
            BoolError::NotClosed(_) => f.write_str("the result is not a closed solid"),
            BoolError::EmptyResult => write!(f, "the boolean result is empty"),
            BoolError::BrokenBoundary => write!(f, "could not rebuild the result boundary"),
            BoolError::NoThickness => f.write_str(
                "the solids touch along a line where nothing would be left between them: move one a little or change its size",
            ),
            BoolError::Unparted(why) => why.fmt(f),
            BoolError::Shattered => write!(f, "the cut shatters into slivers"),
            BoolError::TooCostly => write!(f, "the boolean is too costly for these meshes"),
        }
    }
}

impl std::error::Error for BoolError {}

struct Dsu(Vec<u32>);

impl Dsu {
    fn find(&mut self, mut x: u32) -> u32 {
        while self.0[x as usize] != x {
            self.0[x as usize] = self.0[self.0[x as usize] as usize];
            x = self.0[x as usize];
        }
        x
    }
    fn union(&mut self, a: u32, b: u32) {
        let (ra, rb) = (self.find(a), self.find(b));
        if ra != rb {
            self.0[rb.max(ra) as usize] = ra.min(rb);
        }
    }
}

fn union_bounds(a: Option<(Vec3, Vec3)>, b: Option<(Vec3, Vec3)>) -> Option<(Vec3, Vec3)> {
    match (a, b) {
        (Some((l1, h1)), Some((l2, h2))) => Some((
            Vec3::new(l1.x.min(l2.x), l1.y.min(l2.y), l1.z.min(l2.z)),
            Vec3::new(h1.x.max(h2.x), h1.y.max(h2.y), h1.z.max(h2.z)),
        )),
        (x, None) | (None, x) => x,
    }
}

fn tri_area(m: &nurbix_mesh::TriMesh, t: [u32; 3]) -> f64 {
    let [a, b, c] = t.map(|i| m.vertices[i as usize]);
    0.5 * (b - a).cross(c - a).length()
}

/// The exact conic in which a plane meets a surface, when the chain `pts` lies on it: the circle
/// of a cylinder, cone or sphere cut square to its axis (also an arc of it); and, for a closed
/// chain (a whole rim, whose one vertex no other border shares), the circle of a sphere cut by
/// any plane, of a torus cut square to its axis (of its two, the one the chain follows) or
/// through it (a meridian), and the ellipse of a cylinder cut slantwise (the rim of a bore
/// drilled at an angle). Oriented along the chain. With `arcs` any arc of these too (of a chain
/// that lies on the two surfaces).
fn analytic_conic(pts: &[Vec3], sa: &Surface, sb: &Surface, arcs: bool) -> Option<Curve> {
    let (plane, other) = match (sa, sb) {
        (Surface::Plane(f), o) | (o, Surface::Plane(f)) => (f, o),
        _ => return None,
    };
    let n = plane.z;
    let square = |axis: Vec3| n.cross(axis).length() <= 1e-6;
    let on_axis = |o: Vec3, axis: Vec3| o + axis * ((plane.o - o).dot(n) / axis.dot(n));
    // an arc's ends are vertices other borders share: they keep the mesh's place, which an
    // exact arc misses by the chords' sag, so arcs are taken only where they always were
    let closed = pts.len() > 3 && (pts[0] - pts[pts.len() - 1]).length() <= 1e-9;
    // centre, major direction (ellipses) and the two radii (equal for a circle)
    let (centre, major, ra, rb) = match other {
        Surface::Cylinder { frame, radius } if square(frame.z) => {
            (on_axis(frame.o, frame.z), None, *radius, *radius)
        }
        Surface::Cone { frame, .. } | Surface::Sphere { frame, .. } if square(frame.z) => {
            // chords lie slightly inside the true circle; the farthest vertices are on it
            let centre = on_axis(frame.o, frame.z);
            let r = pts
                .iter()
                .map(|p| (*p - centre).length())
                .fold(0.0, f64::max);
            (centre, None, r, r)
        }
        _ if !closed && !arcs => return None,
        Surface::Sphere { frame, radius } => {
            let d = (frame.o - plane.o).dot(n);
            let r2 = radius * radius - d * d;
            if r2 <= 0.0 {
                return None;
            }
            (frame.o - n * d, None, r2.sqrt(), r2.sqrt())
        }
        Surface::Cylinder { frame, radius } => {
            let c = frame.z.dot(n);
            if c.abs() < 1e-6 {
                return None;
            }
            // the minor axis runs square to the cylinder's axis, the major across the slant
            let minor = frame.z.cross(n);
            let minor = minor * (1.0 / minor.length());
            (
                on_axis(frame.o, frame.z),
                Some(n.cross(minor)),
                radius / c.abs(),
                *radius,
            )
        }
        Surface::Torus {
            frame,
            major,
            minor,
        } => {
            if square(frame.z) {
                // the plane at height h meets the tube in the circles R ± √(r² − h²)
                let h = (plane.o - frame.o).dot(frame.z);
                if h.abs() >= *minor {
                    return None;
                }
                let w = (minor * minor - h * h).sqrt();
                let centre = frame.o + frame.z * h;
                let at = pts.iter().map(|p| (*p - centre).length()).sum::<f64>() / pts.len() as f64;
                let r = [major - w, major + w]
                    .into_iter()
                    .filter(|r| *r > 1e-12)
                    .min_by(|a, b| (a - at).abs().total_cmp(&(b - at).abs()))?;
                (centre, None, r, r)
            } else if n.dot(frame.z).abs() <= 1e-6
                && (frame.o - plane.o).dot(n).abs() <= 1e-9 * (major + minor)
            {
                // through the axis: the tube's circle on the chain's side
                let u = n.cross(frame.z);
                let u = u * (1.0 / u.length());
                let mean = pts.iter().fold(Vec3::ZERO, |a, p| a + *p) * (1.0 / pts.len() as f64);
                let side = if (mean - frame.o).dot(u) >= 0.0 {
                    1.0
                } else {
                    -1.0
                };
                (frame.o + u * (major * side), None, *minor, *minor)
            } else {
                return None;
            }
        }
        _ => return None,
    };
    if rb <= 1e-9 {
        return None;
    }
    // every vertex must be (nearly) on that conic and in the plane
    let tol = 0.02 * rb;
    let x_axis = major.unwrap_or_else(|| {
        let d = pts[0] - centre;
        let d = d - n * d.dot(n);
        d * (1.0 / d.length().max(1e-300))
    });
    let y_axis = n.cross(x_axis);
    let off = |p: Vec3| {
        let d = p - centre;
        let (x, y) = (d.dot(x_axis) / ra, d.dot(y_axis) / rb);
        // near the conic, |√(x² + y²) − 1| scaled back by the smaller radius
        ((x * x + y * y).sqrt() - 1.0).abs() * rb
    };
    if pts
        .iter()
        .any(|p| off(*p) > tol || (*p - plane.o).dot(n).abs() > tol)
    {
        return None;
    }
    // orient it so the traversal runs counter-clockwise about its normal
    let mut area = Vec3::ZERO;
    for w in pts.windows(2) {
        area += (w[0] - centre).cross(w[1] - centre);
    }
    let z = if area.dot(n) >= 0.0 { n } else { n * -1.0 };
    let frame = Frame::new(centre, z, x_axis);
    Some(if major.is_some() {
        Curve::Ellipse {
            frame,
            a: ra,
            b: rb,
        }
    } else {
        Curve::Circle { frame, radius: ra }
    })
}

/// Whether `s` is one of the analytic surfaces whose closest-point query is cheap and exact.
fn analytic(s: &Surface) -> bool {
    matches!(
        s,
        Surface::Plane(_)
            | Surface::Cylinder { .. }
            | Surface::Cone { .. }
            | Surface::Sphere { .. }
            | Surface::Torus { .. }
    )
}

/// Move `p` onto both surfaces: alternating closest-point projections, then Newton steps on
/// the two tangent planes (projections alone creep where the surfaces cross at a shallow
/// angle). `None` when the point does not end within `tol` of both: surfaces that touch rather
/// than cross have no one point on both near `p`, and projections only slide along the contact.
fn onto_both(p: Vec3, sa: &Surface, sb: &Surface, tol: f64) -> Option<Vec3> {
    let mut q = p;
    for _ in 0..8 {
        let (u, v) = sa.inverse(q, None);
        q = sa.point(u, v);
        let (u, v) = sb.inverse(q, None);
        q = sb.point(u, v);
    }
    let foot = |s: &Surface, q: Vec3| {
        let (u, v) = s.inverse(q, None);
        (s.point(u, v), s.normal(u, v))
    };
    for _ in 0..6 {
        let ((pa, na), (pb, nb)) = (foot(sa, q), foot(sb, q));
        if (q - pa).length() <= tol && (q - pb).length() <= tol {
            return Some(q);
        }
        // the smallest step that reaches both tangent planes
        let c = na.dot(nb);
        let det = 1.0 - c * c;
        if det < 1e-6 {
            return None;
        }
        let (da, db) = ((q - pa).dot(na), (q - pb).dot(nb));
        q = q + na * ((c * db - da) / det) + nb * ((c * da - db) / det);
    }
    let ((pa, _), (pb, _)) = (foot(sa, q), foot(sb, q));
    ((q - pa).length() <= tol && (q - pb).length() <= tol).then_some(q)
}

/// The intersection chain taken from the coarse BSP mesh follows tessellation chords; subdivide
/// it once and snap the vertices onto the true intersection curve of the two faces. The ends
/// stay put (other edges share them), and a snap that would move a vertex a long way, or that
/// does not land on both surfaces within `tol` (faces meeting tangentially), is not made.
fn refine_chain(pts: &[Vec3], sa: &Surface, sb: &Surface, max_move: f64, tol: f64) -> Vec<Vec3> {
    let curved = |s: &Surface| matches!(s, Surface::Sphere { .. } | Surface::Torus { .. });
    if pts.len() < 2 || !analytic(sa) || !analytic(sb) || !(curved(sa) || curved(sb)) {
        return pts.to_vec();
    }
    // where the faces touch tangentially there is no one point on both to snap to (projections
    // only slide along the contact, and relaxing shrinks a curved chain inwards): there the
    // chain stays where the tessellation put it
    let crossing: Vec<bool> = pts
        .iter()
        .map(|&p| {
            let normal = |s: &Surface| {
                let (u, v) = s.inverse(p, None);
                s.normal(u, v)
            };
            normal(sa).cross(normal(sb)).length() > 0.02
        })
        .collect();
    let mut out = Vec::with_capacity(pts.len() * 2);
    for w in pts.windows(2) {
        out.push(w[0]);
        let mid = (w[0] + w[1]) * 0.5;
        out.push(mid);
    }
    out.push(pts[pts.len() - 1]);
    let last = out.len() - 1;
    // the chain zigzags with the tessellation: relax it, then put it back on the surfaces
    let mut relaxed = out.clone();
    for _ in 0..4 {
        let prev = relaxed.clone();
        for i in 1..last {
            relaxed[i] = prev[i - 1] * 0.25 + prev[i] * 0.5 + prev[i + 1] * 0.25;
        }
    }
    let mut snapped = Vec::with_capacity(out.len());
    snapped.push(out[0]);
    for i in 1..last {
        // (a midpoint where the vertices either side of it are)
        let snap = crossing[i / 2] && crossing[i.div_ceil(2)];
        let q = snap
            .then(|| onto_both(relaxed[i], sa, sb, tol))
            .flatten()
            .filter(|q| (*q - out[i]).length() <= max_move);
        match q {
            Some(q) => snapped.push(q),
            // a midpoint left on its chord adds nothing
            None if i % 2 == 1 => {}
            None => snapped.push(out[i]),
        }
    }
    snapped.push(out[last]);
    // the snapped chain must still run forward everywhere (no zigzag, no coincident points)
    let forward = snapped.windows(3).all(|w| {
        let (a, b) = (w[1] - w[0], w[2] - w[1]);
        a.length() > 1e-9 && b.length() > 1e-9 && a.dot(b) > 0.0
    });
    if forward {
        snapped
    } else {
        pts.to_vec()
    }
}

/// Boolean of two B-Reps: on their faces themselves where that applies
/// ([`crate::exact`]: the cuts are exact curves), else through their triangles
/// ([`boolean_mesh`]).
pub fn boolean(a: &Part, b: &Part, op: BoolOp) -> Result<Part, BoolError> {
    boolean_with(a, b, op, false, &mut 0.0)
}

/// [`boolean`], adding to `effort` what it took (see [`crate::exact::boolean_told`]).
pub(crate) fn boolean_told(
    a: &Part,
    b: &Part,
    op: BoolOp,
    effort: &mut f64,
) -> Result<Part, BoolError> {
    boolean_with(a, b, op, false, effort)
}

/// What is called with the operands of each boolean that goes to the mesh, and why: a probe's
/// way to write them out for a closer look (this crate writes no files).
static MESH_HOOK: std::sync::OnceLock<fn(&Part, &Part, BoolOp, &str)> = std::sync::OnceLock::new();

/// Have `hook` called with the operands of every boolean that goes to the mesh (once a
/// process; for probes).
pub fn on_mesh_fallback(hook: fn(&Part, &Part, BoolOp, &str)) {
    let _ = MESH_HOOK.set(hook);
}

/// [`boolean`] for a step of a construction that may pass through a part that does not
/// close (the mesh boolean's result kept rather than refused; see [`boolean_mesh`]).
pub(crate) fn boolean_allowing_open(a: &Part, b: &Part, op: BoolOp) -> Result<Part, BoolError> {
    boolean_with(a, b, op, true, &mut 0.0)
}

fn boolean_with(
    a: &Part,
    b: &Part,
    op: BoolOp,
    allow_open: bool,
    effort: &mut f64,
) -> Result<Part, BoolError> {
    if op == BoolOp::Imprint {
        return crate::exact::imprint(a, b).map_err(BoolError::Unparted);
    }
    if FACES_ONLY.get() == Some(0) {
        return Err(BoolError::BrokenBoundary);
    }
    if std::env::var_os("NURBIX_NO_EXACT").is_none() {
        let traced = std::env::var_os("NURBIX_EXACT_DEBUG").is_some();
        match crate::exact::boolean_told(a, b, op, effort) {
            Ok(part) => {
                if traced {
                    eprintln!("boolean: on the faces");
                }
                return Ok(part);
            }
            Err(crate::exact::Exact::Empty) => return Err(BoolError::EmptyResult),
            Err(crate::exact::Exact::Unfit(why)) => {
                // solids that only touch (along a point, a line or an edge, or tangent): their
                // insides are apart, and the result is plain; the mesh would have to cut along
                // the contact, and loses one of them or cannot close the result
                if let Some(r) = touching_only(a, b, op) {
                    if traced {
                        eprintln!("boolean: they only touch ({why})");
                    }
                    return r;
                }
                if traced {
                    eprintln!("boolean: by the mesh ({why})");
                }
                if let Some(hook) = MESH_HOOK.get() {
                    hook(a, b, op, why);
                }
            }
        }
    }
    mesh_boolean(a, b, op, allow_open, effort).map_err(|e| match e {
        BoolError::BrokenBoundary if contact::leaves_no_thickness(a, b, op) => {
            BoolError::NoThickness
        }
        e => e,
    })
}

/// When the two solids' insides are apart (they touch at most), the boolean: the union both
/// side by side, the difference the first, the intersection empty. Their triangles must not
/// pass through each other (deeper than the chords' sag: surfaces that only touch do not);
/// then each piece of either boundary lies wholly in or out of the other solid, and samples of
/// each face (the middles of its triangles put on its surface, a little way in) tell which:
/// none may lie in the other solid. `None` when they overlap or cannot be told.
pub fn touching_only(a: &Part, b: &Part, op: BoolOp) -> Option<Result<Part, BoolError>> {
    let bounds = union_bounds(a.bounds(), b.bounds())?;
    let size = (bounds.1 - bounds.0).length().max(1e-9);
    let p = TessParams {
        deflection: size * 1e-3,
        max_angle: 0.2,
        refine: false,
    };
    let mesh = |q: &Part| -> Option<nurbix_mesh::TriMesh> {
        let (mut m, rep) = crate::tess::tessellate_part(q, &p);
        m.weld(size * 1e-7);
        (rep.failed_faces == 0 && m.is_watertight() && m.signed_volume() > 0.0).then_some(m)
    };
    let (ma, mb) = (mesh(a)?, mesh(b)?);
    if nurbix_mesh::corefine::surfaces_pierce(&ma, &mb, 2.0 * p.deflection) {
        return None;
    }
    let step = size * 1e-4;
    // ray tests are paid per triangle: on big solids this is not the way
    let work = std::cell::Cell::new(0usize);
    const MAX_WORK: usize = 60_000_000;
    let apart = |own: &Part, other: &nurbix_mesh::TriMesh| -> bool {
        let Some((lo, hi)) = other.bounds() else {
            return false;
        };
        let pad = step * 2.0;
        let near = |q: Vec3| {
            q.x >= lo.x - pad
                && q.y >= lo.y - pad
                && q.z >= lo.z - pad
                && q.x <= hi.x + pad
                && q.y <= hi.y + pad
                && q.z <= hi.z + pad
        };
        own.faces.iter().all(|f| {
            let Some(m) = crate::tess::tessellate_face(f, &p) else {
                return false;
            };
            let sign = if f.same_sense { 1.0 } else { -1.0 };
            let mut n = 0;
            let ok = (0..m.triangles.len()).all(|t| {
                let [x, y, z] = m.triangle_vertices(t);
                let (u, v) = f.surface.inverse((x + y + z) * (1.0 / 3.0), None);
                let q = f.surface.point(u, v) - f.surface.normal(u, v) * (sign * step);
                n += 1;
                if !near(q) {
                    return true;
                }
                work.set(work.get() + 3 * other.triangles.len());
                work.get() <= MAX_WORK && !crate::features::inside(other, q)
            });
            ok && n > 0
        })
    };
    if !apart(a, &mb) || !apart(b, &ma) {
        return None;
    }
    Some(match op {
        BoolOp::Union => {
            let mut out = a.clone();
            out.faces.extend(b.faces.iter().cloned());
            Ok(out)
        }
        BoolOp::Subtract | BoolOp::Imprint => Ok(a.clone()),
        BoolOp::Intersect => Err(BoolError::EmptyResult),
    })
}

thread_local! {
    /// How many booleans asked for on this thread may still fail to be made on the faces, where
    /// they are made so or not at all.
    static FACES_ONLY: std::cell::Cell<Option<u32>> = const { std::cell::Cell::new(None) };
}

/// Does `work` without booleans through triangles: where the faces do not give one it is
/// refused at once, and after `tries` such all of them. For trying many things of which some
/// will do. (Of what runs on this thread; call it from one that is no worker of a pool, which
/// might take on others' work.) With what it gives, how many were refused: where none was, it
/// is what `work` does anyhow.
pub(crate) fn on_faces_only<T>(tries: u32, work: impl FnOnce() -> T) -> (T, u32) {
    struct Back(Option<u32>);
    impl Drop for Back {
        fn drop(&mut self) {
            FACES_ONLY.set(self.0);
        }
    }
    let _back = Back(FACES_ONLY.replace(Some(tries)));
    let made = work();
    (made, tries - FACES_ONLY.get().unwrap_or(0))
}

/// Boolean of two B-Reps through their triangles (see the module). Source models (STEP) are
/// often only closed to a tolerance larger than ours, so on a closedness / boundary failure
/// the vertex merge tolerance is widened and the operation retried.
pub fn boolean_mesh(a: &Part, b: &Part, op: BoolOp) -> Result<Part, BoolError> {
    mesh_boolean(a, b, op, false, &mut 0.0)
}

/// [`boolean_mesh`]; with `allow_open` a result that does not close as the program draws it
/// is kept when no wider tolerance gives one that does (a construction that passes through
/// such a part and cuts it away again). Without, it is refused: a part handed on should
/// close, or every later operation on it fails.
fn mesh_boolean(
    a: &Part,
    b: &Part,
    op: BoolOp,
    allow_open: bool,
    effort: &mut f64,
) -> Result<Part, BoolError> {
    let mut last = BoolError::BrokenBoundary;
    if let Some(left) = FACES_ONLY.get() {
        FACES_ONLY.set(Some(left.saturating_sub(1)));
        return Err(last);
    }
    let mut open: Option<Part> = None;
    let mut spent = 0.0;
    for tol in [5e-7, 4e-6, 3e-5] {
        let mut took = 0.0;
        let made = boolean_tol(a, b, op, tol, &mut took);
        spent += took;
        *effort += took;
        match made {
            Ok((p, from)) if shown_closed(&p) => {
                let diag = union_bounds(a.bounds(), b.bounds());
                let diag = diag.map_or(1.0, |(lo, hi)| (hi - lo).length());
                let settled = settle::settled(&p, &from, a, b, diag);
                if std::env::var_os("NURBIX_EXACT_DEBUG").is_some() {
                    eprintln!(
                        "boolean: borders put back on the faces: {}",
                        settled.is_some()
                    );
                }
                return Ok(settled.unwrap_or(p));
            }
            Ok((p, _)) => {
                last = BoolError::BrokenBoundary;
                open.get_or_insert(p);
            }
            Err(e @ (BoolError::BrokenBoundary | BoolError::NotClosed(_))) => last = e,
            Err(e) => return Err(e),
        }
        // each attempt on a heavy part is slow: stop multiplying the wait
        if spent > 6000.0 {
            break;
        }
    }
    match open {
        Some(p) if allow_open => Ok(p),
        _ => Err(last),
    }
}

/// Whether `p` closes up when tessellated as the program draws it: every edge of its
/// triangles walked as often one way as the other (solids touching along an edge, which
/// some operations build on the way, walk it twice each way and count as closed).
pub(crate) fn shown_closed(p: &Part) -> bool {
    let size = p
        .bounds()
        .map_or(1.0, |(lo, hi)| (hi - lo).length())
        .max(1e-9);
    let (mut mesh, report) = tessellate_part(p, &TessParams::for_part(p));
    mesh.weld(1e-7 * size);
    if report.failed_faces > 0 || mesh.triangles.is_empty() {
        return false;
    }
    let mut walks: HashMap<(u32, u32), i64> = HashMap::new();
    for t in &mesh.triangles {
        for k in 0..3 {
            let (a, b) = (t[k], t[(k + 1) % 3]);
            if a == b {
                continue;
            }
            *walks.entry((a.min(b), a.max(b))).or_default() += if a < b { 1 } else { -1 };
        }
    }
    walks.values().all(|n| *n == 0)
}

/// A surface body (or any part) trimmed by the solid `tool`: what of its faces lies outside
/// the solid, or with `keep_inside` what lies inside it. The faces keep their surfaces; where
/// they are cut their borders are the exact curves in which the two meet
/// ([`crate::exact::split`]), or where that is not taken on follow the cut as polylines on the
/// surface.
pub fn trim_by_solid(part: &Part, tool: &Part, keep_inside: bool) -> Result<Part, BoolError> {
    use crate::exact::{split, SplitError};
    match split(part, tool).and_then(|s| s.part(Some(!keep_inside), None)) {
        Ok(p) => {
            return Ok(Part {
                name: part.name.clone(),
                color: part.color,
                ..p
            })
        }
        Err(SplitError::Nothing) => return Err(BoolError::EmptyResult),
        Err(_) => {}
    }
    let bounds = union_bounds(part.bounds(), tool.bounds());
    let diag = bounds.map_or(1.0, |(lo, hi)| (hi - lo).length()).max(1e-6);
    let params = TessParams {
        deflection: diag * 4e-4,
        max_angle: 0.15,
        refine: false,
    };
    let (ma, ta, ra) = tessellate_part_tagged(part, &params);
    let (mb, tb, rb) = tessellate_part_tagged(tool, &params);
    if ra.failed_faces > 0 {
        return Err(BoolError::TessellationFailed("A"));
    }
    if rb.failed_faces > 0 {
        return Err(BoolError::TessellationFailed("B"));
    }
    let tol = diag * 5e-7;
    let (ma, ta) = weld_tagged(&ma, &ta, tol);
    let (mb, _) = weld_tagged(&mb, &tb, tol);
    if !mb.is_watertight() {
        return Err(BoolError::NotClosed("B"));
    }
    let (mut mesh, mut tags) =
        nurbix_mesh::csg::clip_tagged(&ma, &ta, &mb, keep_inside, CSG_BUDGET)
            .ok_or(BoolError::TooCostly)?;
    if mesh.triangles.is_empty() {
        return Err(BoolError::EmptyResult);
    }
    conform(&mut mesh, &mut tags, tol);
    let surfaces: Vec<Surface> = part.faces.iter().map(|f| f.surface.clone()).collect();
    let senses: Vec<bool> = part.faces.iter().map(|f| f.same_sense).collect();
    let (faces, _) = rebuild_tagged(
        &mesh,
        &tags,
        &surfaces,
        tol,
        diag,
        Refine::Surfaces,
        0.0,
        Some(&senses),
    )?;
    Ok(Part {
        name: part.name.clone(),
        faces,
        color: part.color,
        ..Default::default()
    })
}

/// Triangles with a corner on their longest edge (no height to speak of) turned away: that
/// edge is flipped with the triangle across it, which then takes the corner as its own. A face
/// of triangles keeps such caps as they are, and as plane faces they would mesh to nothing.
fn flip_caps(mesh: &mut nurbix_mesh::TriMesh, tags: &mut [u32]) {
    let flat = |t: [u32; 3], v: &[Vec3]| -> Option<usize> {
        let p = t.map(|i| v[i as usize]);
        let k = (0..3)
            .max_by(|&x, &y| {
                let lx = (p[(x + 1) % 3] - p[x]).length();
                let ly = (p[(y + 1) % 3] - p[y]).length();
                lx.total_cmp(&ly)
            })
            .unwrap_or(0);
        let (a, b, c) = (p[k], p[(k + 1) % 3], p[(k + 2) % 3]);
        let l = (b - a).length();
        let height = (b - a).cross(c - a).length() / l.max(1e-300);
        (l > 0.0 && height <= 1e-9 * l).then_some(k)
    };
    for _ in 0..4 {
        let mut by_edge: HashMap<(u32, u32), usize> = HashMap::new();
        for (i, t) in mesh.triangles.iter().enumerate() {
            for k in 0..3 {
                by_edge.insert((t[k], t[(k + 1) % 3]), i);
            }
        }
        let mut changed = false;
        let mut touched = vec![false; mesh.triangles.len()];
        for i in 0..mesh.triangles.len() {
            if touched[i] {
                continue;
            }
            let t = mesh.triangles[i];
            let Some(k) = flat(t, &mesh.vertices) else {
                continue;
            };
            let (a, b, c) = (t[k], t[(k + 1) % 3], t[(k + 2) % 3]);
            let Some(&j) = by_edge.get(&(b, a)) else {
                continue;
            };
            if j == i || touched[j] {
                continue;
            }
            let u = mesh.triangles[j];
            let Some(r) = (0..3).find(|&r| u[r] == b && u[(r + 1) % 3] == a) else {
                continue;
            };
            let d = u[(r + 2) % 3];
            if d == c {
                continue;
            }
            let (t1, t2) = ([a, d, c], [d, b, c]);
            if flat(t1, &mesh.vertices).is_some() || flat(t2, &mesh.vertices).is_some() {
                continue;
            }
            mesh.triangles[i] = t1;
            mesh.triangles[j] = t2;
            // the cap had no area: both new triangles belong to the face across
            tags[i] = tags[j];
            touched[i] = true;
            touched[j] = true;
            changed = true;
        }
        if !changed {
            break;
        }
    }
}

/// Edges shorter than `tol` collapsed into their first corner where the mesh stays manifold
/// (the corners next to both ends are just the two across the edge); the two triangles on a
/// collapsed edge go. The other operand's planes split a face of triangles far from the cut
/// too and leave corners that nearly meet: welded later, they would tangle its triangles.
fn collapse_short(mesh: &mut nurbix_mesh::TriMesh, tags: &mut Vec<u32>, tol: f64) {
    let verts = &mesh.vertices;
    let mut tris: Vec<Option<[u32; 3]>> = mesh.triangles.iter().map(|&t| Some(t)).collect();
    let mut around: Vec<Vec<usize>> = vec![Vec::new(); verts.len()];
    for (i, t) in mesh.triangles.iter().enumerate() {
        for &v in t {
            around[v as usize].push(i);
        }
    }
    let mut short: Vec<(f64, u32, u32)> = Vec::new();
    for t in &mesh.triangles {
        for k in 0..3 {
            let (a, b) = (t[k], t[(k + 1) % 3]);
            let d = (verts[a as usize] - verts[b as usize]).length();
            if a < b && d < tol {
                short.push((d, a, b));
            }
        }
    }
    if short.is_empty() {
        return;
    }
    short.sort_by(|x, y| x.0.total_cmp(&y.0));
    let neighbours = |v: u32, tris: &[Option<[u32; 3]>], around: &[Vec<usize>]| -> HashSet<u32> {
        around[v as usize]
            .iter()
            .filter_map(|&i| tris[i])
            .flat_map(|t| t.into_iter())
            .filter(|&w| w != v)
            .collect()
    };
    let mut gone = vec![false; verts.len()];
    for (_, a, b) in short {
        if gone[a as usize] || gone[b as usize] {
            continue;
        }
        let on_edge: Vec<usize> = around[a as usize]
            .iter()
            .copied()
            .filter(|&i| tris[i].is_some_and(|t| t.contains(&b)))
            .collect();
        if on_edge.len() != 2 {
            continue;
        }
        let across: HashSet<u32> = on_edge
            .iter()
            .filter_map(|&i| tris[i])
            .flat_map(|t| t.into_iter())
            .filter(|&w| w != a && w != b)
            .collect();
        let (na, nb) = (neighbours(a, &tris, &around), neighbours(b, &tris, &around));
        if na.intersection(&nb).copied().collect::<HashSet<u32>>() != across {
            continue;
        }
        for &i in &on_edge {
            tris[i] = None;
        }
        for i in std::mem::take(&mut around[b as usize]) {
            if let Some(t) = tris[i].as_mut() {
                for v in t.iter_mut() {
                    if *v == b {
                        *v = a;
                    }
                }
                around[a as usize].push(i);
            }
        }
        gone[b as usize] = true;
    }
    let (kept, kept_tags): (Vec<[u32; 3]>, Vec<u32>) = tris
        .into_iter()
        .zip(tags.iter().copied())
        .filter_map(|(t, g)| t.map(|t| (t, g)))
        .unzip();
    mesh.triangles = kept;
    *tags = kept_tags;
}

/// Remove zero-thickness membranes: triangles that occur twice on the same three vertices
/// (source models with sub-tolerance slivers collapse into such layers once welded). A triangle
/// and its mirror cancel each other, repeated copies of one orientation keep a single one.
fn drop_membranes(mesh: &mut nurbix_mesh::TriMesh, tags: &mut Vec<u32>) {
    let mut groups: HashMap<[u32; 3], Vec<(usize, bool)>> = HashMap::new();
    for (i, t) in mesh.triangles.iter().enumerate() {
        let mut k = *t;
        k.sort_unstable();
        // orientation: is t an even permutation of the sorted triple
        let even = (t[0] == k[0] && t[1] == k[1])
            || (t[0] == k[1] && t[1] == k[2])
            || (t[0] == k[2] && t[1] == k[0]);
        groups.entry(k).or_default().push((i, even));
    }
    let mut drop = vec![false; mesh.triangles.len()];
    for list in groups.values().filter(|l| l.len() > 1) {
        let (mut pos, mut neg): (Vec<usize>, Vec<usize>) = (Vec::new(), Vec::new());
        for &(i, even) in list {
            if even {
                pos.push(i)
            } else {
                neg.push(i)
            }
        }
        let pairs = pos.len().min(neg.len());
        for &i in pos.iter().take(pairs).chain(neg.iter().take(pairs)) {
            drop[i] = true;
        }
        for &i in pos
            .iter()
            .skip(pairs.max(1))
            .chain(neg.iter().skip(pairs.max(1)))
        {
            drop[i] = true;
        }
    }
    if !drop.iter().any(|&d| d) {
        return;
    }
    let mut i = 0;
    mesh.triangles.retain(|_| {
        i += 1;
        !drop[i - 1]
    });
    let mut j = 0;
    tags.retain(|_| {
        j += 1;
        !drop[j - 1]
    });
}

/// Close small holes left in the result (a few sub-tolerance triangles lost while conforming):
/// every boundary loop shorter than `max_perimeter` whose centroid fan faces consistently is
/// capped, the new triangles taking the label of the triangle they attach to.
fn fill_small_holes(mesh: &mut nurbix_mesh::TriMesh, tags: &mut Vec<u32>, max_perimeter: f64) {
    let mut owner: HashMap<(u32, u32), usize> = HashMap::new();
    for (i, t) in mesh.triangles.iter().enumerate() {
        for k in 0..3 {
            owner.insert((t[k], t[(k + 1) % 3]), i);
        }
    }
    // boundary half-edges (no triangle on the other side), indexed by the vertex the hole
    // boundary leaves from; a vertex with several of them is not a simple hole
    let mut next: HashMap<u32, Vec<(u32, usize)>> = HashMap::new();
    for (&(a, b), &i) in &owner {
        if !owner.contains_key(&(b, a)) {
            next.entry(b).or_default().push((a, i));
        }
    }
    let mut seen: HashSet<u32> = HashSet::new();
    let mut add: Vec<([u32; 3], usize)> = Vec::new();
    let mut starts: Vec<u32> = next.keys().copied().collect();
    starts.sort_unstable();
    for s in starts {
        if seen.contains(&s) {
            continue;
        }
        let mut ring = vec![s];
        let mut owners = Vec::new();
        let mut cur = s;
        let mut closed = false;
        while let Some(list) = next.get(&cur).filter(|l| l.len() == 1) {
            let (n, i) = list[0];
            owners.push(i);
            if n == s {
                closed = true;
                break;
            }
            if ring.contains(&n) || ring.len() > 200 {
                break;
            }
            ring.push(n);
            cur = n;
        }
        seen.extend(ring.iter().copied());
        if !closed || ring.len() < 3 {
            continue;
        }
        let p = |v: u32| mesh.vertices[v as usize];
        let m = ring.len();
        let perimeter: f64 = (0..m)
            .map(|k| (p(ring[(k + 1) % m]) - p(ring[k])).length())
            .sum();
        if perimeter > max_perimeter {
            continue;
        }
        let pts: Vec<Vec3> = ring.iter().map(|&v| p(v)).collect();
        let Some(patch) = ear_clip(&pts) else {
            continue;
        };
        for [i, j, k] in patch {
            // the label of the triangle owning the ring edge nearest to the new triangle
            add.push(([ring[i], ring[j], ring[k]], owners[i]));
        }
    }
    for (t, owner_tri) in add {
        mesh.triangles.push(t);
        tags.push(tags[owner_tri]);
    }
}

/// Triangulate a closed 3D polygon (vertices in order) by ear clipping in the plane of its
/// Newell normal; `None` when no valid ear is left (self-intersecting or badly non-planar ring).
fn ear_clip(pts: &[Vec3]) -> Option<Vec<[usize; 3]>> {
    let n = pts.len();
    let mut normal = Vec3::ZERO;
    for i in 0..n {
        let (a, b) = (pts[i], pts[(i + 1) % n]);
        normal += a.cross(b);
    }
    let len = normal.length();
    if len < 1e-18 {
        return None;
    }
    let normal = normal / len;
    let mut idx: Vec<usize> = (0..n).collect();
    let mut out = Vec::with_capacity(n.saturating_sub(2));
    let side = |a: Vec3, b: Vec3, c: Vec3| (b - a).cross(c - a).dot(normal);
    let mut guard = 0;
    while idx.len() > 3 {
        guard += 1;
        if guard > 4 * n * n {
            return None;
        }
        let m = idx.len();
        let mut clipped = false;
        for k in 0..m {
            let (i0, i1, i2) = (idx[(k + m - 1) % m], idx[k], idx[(k + 1) % m]);
            let (a, b, c) = (pts[i0], pts[i1], pts[i2]);
            if side(a, b, c) <= 0.0 {
                continue;
            }
            let blocked = idx.iter().any(|&j| {
                j != i0 && j != i1 && j != i2 && {
                    let q = pts[j];
                    side(a, b, q) >= 0.0 && side(b, c, q) >= 0.0 && side(c, a, q) >= 0.0
                }
            });
            if !blocked {
                out.push([i0, i1, i2]);
                idx.remove(k);
                clipped = true;
                break;
            }
        }
        if !clipped {
            return None;
        }
    }
    if side(pts[idx[0]], pts[idx[1]], pts[idx[2]]) <= 0.0 {
        return None;
    }
    out.push([idx[0], idx[1], idx[2]]);
    Some(out)
}

/// Two faces that share two corners may each have a side of triangles straight across from the one
/// to the other, inside the face: one side for four triangles, as where a solid touches itself,
/// though the faces part between the corners. Each gets a point of its own there.
fn chords_apart(mesh: &mut nurbix_mesh::TriMesh, tags: &mut Vec<u32>, part: &Part) {
    for _ in 0..3 {
        let along = Along::new(mesh.vertices.len(), &mesh.triangles);
        let mut split: BTreeMap<u32, (usize, u32)> = BTreeMap::new();
        let mut points = Vec::new();
        for (t, tri) in mesh.triangles.iter().enumerate() {
            for k in 0..3 {
                let (a, b) = (tri[k], tri[(k + 1) % 3]);
                if a > b || along.from(a, b).count() < 2 || split.contains_key(&(t as u32)) {
                    continue;
                }
                let mut back = along.from(b, a).filter(|o| tags[*o as usize] == tags[t]);
                let (Some(o), None) = (back.next(), back.next()) else {
                    continue;
                };
                if split.contains_key(&o) {
                    continue;
                }
                let middle = (mesh.vertices[a as usize] + mesh.vertices[b as usize]) * 0.5;
                let Some(face) = part.faces.get(tags[t] as usize) else {
                    continue;
                };
                let (u, v) = face.surface.inverse(middle, None);
                let on = face.surface.point(u, v);
                // (only a little off the straight side, or it is not the face's point there)
                let long = (mesh.vertices[a as usize] - mesh.vertices[b as usize]).length();
                let off = (on - middle).length();
                if off.is_nan() || off >= 0.2 * long {
                    continue;
                }
                let new = (mesh.vertices.len() + points.len()) as u32;
                points.push(on);
                let other = mesh.triangles[o as usize];
                let j = (0..3).find(|j| other[*j] == b && other[(j + 1) % 3] == a);
                split.insert(t as u32, (k, new));
                split.insert(o, (j.unwrap_or(0), new));
            }
        }
        if split.is_empty() {
            return;
        }
        mesh.vertices.extend(points);
        for (t, (k, new)) in split {
            let tri = mesh.triangles[t as usize];
            let (a, b, c) = (tri[k], tri[(k + 1) % 3], tri[(k + 2) % 3]);
            mesh.triangles[t as usize] = [a, new, c];
            mesh.triangles.push([new, b, c]);
            tags.push(tags[t as usize]);
        }
    }
}

/// Merge vertices closer than `tol` and drop the triangles that collapse, keeping the per-triangle
/// `tags` aligned. Source models carry micro edges (tens of micrometres) that would otherwise
/// become sliver triangles inside the BSP and leave cracks in the result.
pub(crate) fn weld_tagged(
    mesh: &nurbix_mesh::TriMesh,
    tags: &[u32],
    tol: f64,
) -> (nurbix_mesh::TriMesh, Vec<u32>) {
    let cell = |v: Vec3| {
        (
            (v.x / tol).floor() as i64,
            (v.y / tol).floor() as i64,
            (v.z / tol).floor() as i64,
        )
    };
    let mut grid: HashMap<(i64, i64, i64), Vec<u32>> = HashMap::new();
    let mut verts: Vec<Vec3> = Vec::new();
    let remap: Vec<u32> = mesh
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
    let mut out = nurbix_mesh::TriMesh {
        vertices: verts,
        ..Default::default()
    };
    let mut out_tags = Vec::with_capacity(tags.len());
    for (t, tag) in mesh.triangles.iter().zip(tags) {
        let n = [
            remap[t[0] as usize],
            remap[t[1] as usize],
            remap[t[2] as usize],
        ];
        if n[0] != n[1] && n[1] != n[2] && n[0] != n[2] {
            out.triangles.push(n);
            out_tags.push(*tag);
        }
    }
    (out, out_tags)
}

/// Triangles of `mesh` whose bounding box touches the box `[lo, hi]`, and the rest as loose
/// triangles (vertex triples) with their tags.
type Soup = (Vec<[Vec3; 3]>, Vec<u32>);

fn split_near(
    mesh: &nurbix_mesh::TriMesh,
    tags: &[u32],
    lo: Vec3,
    hi: Vec3,
) -> (nurbix_mesh::TriMesh, Vec<u32>, Soup) {
    let mut near = nurbix_mesh::TriMesh::default();
    let mut near_tags = Vec::new();
    let mut remap: HashMap<u32, u32> = HashMap::new();
    let (mut far, mut far_tags) = (Vec::new(), Vec::new());
    for (t, tag) in mesh.triangles.iter().zip(tags) {
        let v = t.map(|i| mesh.vertices[i as usize]);
        let (tlo, thi) = (
            Vec3::new(
                v[0].x.min(v[1].x).min(v[2].x),
                v[0].y.min(v[1].y).min(v[2].y),
                v[0].z.min(v[1].z).min(v[2].z),
            ),
            Vec3::new(
                v[0].x.max(v[1].x).max(v[2].x),
                v[0].y.max(v[1].y).max(v[2].y),
                v[0].z.max(v[1].z).max(v[2].z),
            ),
        );
        let touches = tlo.x <= hi.x
            && thi.x >= lo.x
            && tlo.y <= hi.y
            && thi.y >= lo.y
            && tlo.z <= hi.z
            && thi.z >= lo.z;
        if touches {
            let n = t.map(|i| {
                *remap.entry(i).or_insert_with(|| {
                    near.vertices.push(mesh.vertices[i as usize]);
                    (near.vertices.len() - 1) as u32
                })
            });
            near.triangles.push(n);
            near_tags.push(*tag);
        } else {
            far.push(v);
            far_tags.push(*tag);
        }
    }
    (near, near_tags, (far, far_tags))
}

fn expanded(bounds: Option<(Vec3, Vec3)>, margin: f64) -> (Vec3, Vec3) {
    let (lo, hi) = bounds.unwrap_or((Vec3::ZERO, Vec3::ZERO));
    let m = Vec3::new(margin, margin, margin);
    (lo - m, hi + m)
}

/// The tags besides `known` whose triangles have only each other for neighbours.
fn borderless(mesh: &nurbix_mesh::TriMesh, tags: &[u32], known: &[u32]) -> Vec<u32> {
    let known: HashSet<u32> = known.iter().copied().collect();
    if tags.iter().all(|t| known.contains(t)) {
        return Vec::new();
    }
    let along = Along::new(mesh.vertices.len(), &mesh.triangles);
    let mut whole: BTreeMap<u32, bool> = BTreeMap::new();
    for (t, tag) in mesh.triangles.iter().zip(tags) {
        if known.contains(tag) {
            continue;
        }
        let within = (0..3).all(|k| {
            let mut others = along.from(t[(k + 1) % 3], t[k]);
            others.any(|o| tags[o as usize] == *tag)
        });
        *whole.entry(*tag).or_insert(true) &= within;
    }
    whole.into_iter().filter(|w| w.1).map(|w| w.0).collect()
}

/// The boolean through triangles, and the face of `a` (or, counted on, of `b`) each face of the
/// result lies on.
fn boolean_tol(
    a: &Part,
    b: &Part,
    op: BoolOp,
    tol_factor: f64,
    effort: &mut f64,
) -> Result<(Part, Vec<u32>), BoolError> {
    // ---- tessellate both operands with identical settings ----
    let bounds = union_bounds(a.bounds(), b.bounds());
    let diag = bounds.map_or(1.0, |(lo, hi)| (hi - lo).length()).max(1e-6);
    let params = TessParams {
        deflection: diag * 4e-4,
        max_angle: 0.15,
        // refinement adds sliver triangles that destabilise the BSP planes
        refine: false,
    };
    let (ma, ta, ra) = tessellate_part_tagged(a, &params);
    let (mb, tb, rb) = tessellate_part_tagged(b, &params);
    *effort += 0.01 * (ma.triangles.len() + mb.triangles.len()) as f64;
    if ra.failed_faces > 0 {
        return Err(BoolError::TessellationFailed("A"));
    }
    if rb.failed_faces > 0 {
        return Err(BoolError::TessellationFailed("B"));
    }
    let tol = diag * tol_factor;
    let (mut ma, mut ta) = weld_tagged(&ma, &ta, tol);
    let (mut mb, mut tb) = weld_tagged(&mb, &tb, tol);
    chords_apart(&mut ma, &mut ta, a);
    chords_apart(&mut mb, &mut tb, b);
    for (name, m) in [("A", &ma), ("B", &mb)] {
        if !m.is_watertight() {
            return Err(BoolError::NotClosed(name));
        }
    }
    let na = a.faces.len() as u32;
    let tb: Vec<u32> = tb.iter().map(|t| t + na).collect();

    // ---- labelled CSG + conforming ----
    // Only triangles near the other operand take part in the BSP: the rest are certainly
    // outside it. That keeps a small tool from re-splitting a huge part (speed, and no BSP
    // round-off far from the cut) — the loose triangles are appended unchanged afterwards.
    let margin = |m: &nurbix_mesh::TriMesh| {
        0.15 * m.bounds().map_or(0.0, |(lo, hi)| (hi - lo).length()) + 8.0 * tol
    };
    let (a_lo, a_hi) = expanded(ma.bounds(), margin(&ma));
    let (b_lo, b_hi) = expanded(mb.bounds(), margin(&mb));
    let (ma_near, ta_near, (a_far, a_far_tags)) = split_near(&ma, &ta, b_lo, b_hi);
    let (mb_near, tb_near, (b_far, b_far_tags)) = split_near(&mb, &tb, a_lo, a_hi);
    // an operand with no surface near the other one may enclose it (or be enclosed): the BSP
    // then needs everything
    let nested = ma_near.triangles.is_empty() || mb_near.triangles.is_empty();
    // the two meshes cut along their crossing (exact predicates, time by the size of the cut)
    // where they do not touch in special position; the BSP otherwise
    let crossed = nurbix_mesh::corefine::boolean_tagged(&ma, &ta, &mb, &tb, op);
    let nested = nested || crossed.is_ok();
    let (mut mesh, mut tags) = if let Ok(m) = crossed {
        m
    } else if nested {
        boolean_tagged_within(&ma, &ta, &mb, &tb, op, CSG_BUDGET).ok_or(BoolError::TooCostly)?
    } else {
        boolean_tagged_within(&ma_near, &ta_near, &mb_near, &tb_near, op, CSG_BUDGET)
            .ok_or(BoolError::TooCostly)?
    };
    // a shattered cut cannot be rebuilt, and conforming its slivers alone takes many seconds:
    // given up at once. Sound cuts leave at most some thirteen times the triangles they were
    // given (fillet cutters and drills on the corpus), a shattered one of NIST FTC-06 73 times
    let fed = if nested {
        ma.triangles.len() + mb.triangles.len()
    } else {
        ma_near.triangles.len() + mb_near.triangles.len()
    };
    *effort += 0.035 * mesh.triangles.len().min(30_000) as f64;
    if mesh.triangles.len() > 30 * fed + 20_000 {
        return Err(BoolError::Shattered);
    }
    let (a_far, a_far_tags, b_far, b_far_tags) = if nested {
        (Vec::new(), Vec::new(), Vec::new(), Vec::new())
    } else {
        (a_far, a_far_tags, b_far, b_far_tags)
    };
    let keep_a_far = !matches!(op, BoolOp::Intersect);
    let keep_b_far = matches!(op, BoolOp::Union);
    for (soup, soup_tags, keep) in [
        (&a_far, &a_far_tags, keep_a_far),
        (&b_far, &b_far_tags, keep_b_far),
    ] {
        if !keep {
            continue;
        }
        for (t, tag) in soup.iter().zip(soup_tags) {
            let base = mesh.vertices.len() as u32;
            mesh.vertices.extend_from_slice(t);
            mesh.triangles.push([base, base + 1, base + 2]);
            tags.push(*tag);
        }
    }
    conform(&mut mesh, &mut tags, tol);
    drop_membranes(&mut mesh, &mut tags);
    fill_small_holes(&mut mesh, &mut tags, 0.05 * diag);
    // a face of triangles keeps the result's triangles: no corners that nearly meet
    let meshy = a
        .faces
        .iter()
        .chain(&b.faces)
        .any(|f| matches!(f.surface, Surface::Mesh(_)));
    if meshy {
        collapse_short(&mut mesh, &mut tags, 2e-5 * diag);
        flip_caps(&mut mesh, &mut tags);
    }
    if mesh.triangles.is_empty() {
        return Err(BoolError::EmptyResult);
    }
    let surfaces: Vec<Surface> = a
        .faces
        .iter()
        .chain(&b.faces)
        .map(|f| f.surface.clone())
        .collect();
    // each face keeps its sense, but the other operand's faces are turned inside out when
    // they are cut away (voting it by the triangles cost nine tenths of the rebuild: inverse
    // points on every free-form face)
    let senses: Vec<bool> = a
        .faces
        .iter()
        .map(|f| f.same_sense)
        .chain(
            b.faces
                .iter()
                .map(|f| f.same_sense != matches!(op, BoolOp::Subtract)),
        )
        .collect();
    let rebuilt = rebuild_tagged(
        &mesh,
        &tags,
        &surfaces,
        tol,
        diag,
        Refine::Surfaces,
        0.0,
        Some(&senses),
    );
    let (mut faces, mut from) = match rebuilt {
        Err(BoolError::EmptyResult) => (Vec::new(), Vec::new()),
        done => done?,
    };
    // a ball or a ring the other solid did not touch has no border, and is not among them
    for tag in borderless(&mesh, &tags, &from) {
        let source = a.faces.iter().chain(&b.faces).nth(tag as usize);
        let source = source.expect("a face's tag");
        let turned = senses[tag as usize] != source.same_sense;
        from.push(tag);
        faces.push(Face {
            surface: source.surface.clone(),
            same_sense: senses[tag as usize],
            loops: (source.loops.iter())
                .map(|l| match turned {
                    true => l.reversed(),
                    false => l.clone(),
                })
                .collect(),
        });
    }
    if faces.is_empty() {
        return Err(BoolError::EmptyResult);
    }
    let part = Part {
        name: a.name.clone(),
        faces,
        color: a.color,
        ..Default::default()
    };
    Ok((part, from))
}

/// A caller's curve through a chain of border vertices between two tags (whether the chain is a
/// ring no other border begins on), with its ends.
pub(crate) type DrawChain<'a> = dyn Fn(&[Vec3], u32, u32, bool) -> (Curve, Vec3, Vec3) + Sync + 'a;

/// A caller's placement of a chain of border vertices between two tags.
pub(crate) type PlaceChain<'a> = dyn Fn(&[Vec3], u32, u32) -> Vec<Vec3> + Sync + 'a;

/// How [`rebuild_tagged`] puts the borders between faces on their exact curves.
pub(crate) enum Refine<'a> {
    /// Pull the vertices onto both surfaces (they follow tessellation chords).
    Surfaces,
    /// The caller's own placement of a chain between two tags.
    With(&'a PlaceChain<'a>),
    /// The caller's own curve through a chain between two tags, and its ends.
    Curves(&'a DrawChain<'a>),
}

/// The triangles along each directed edge of a mesh, found by the edge's first vertex: for the
/// millions of triangles of a level set, where a hash table of lists is most of the work.
pub(crate) struct Along {
    /// Where the edges leaving each vertex start in `out`.
    start: Vec<u32>,
    /// (the edge's other end, the triangle), in the triangles' order.
    out: Vec<(u32, u32)>,
}

impl Along {
    pub(crate) fn new(vertices: usize, tris: &[[u32; 3]]) -> Along {
        let mut start = vec![0u32; vertices + 1];
        for t in tris {
            for &v in t {
                start[v as usize + 1] += 1;
            }
        }
        for v in 0..vertices {
            start[v + 1] += start[v];
        }
        let mut next = start.clone();
        let mut out = vec![(0, 0); 3 * tris.len()];
        for (i, t) in tris.iter().enumerate() {
            for k in 0..3 {
                let at = &mut next[t[k] as usize];
                out[*at as usize] = (t[(k + 1) % 3], i as u32);
                *at += 1;
            }
        }
        Along { start, out }
    }

    /// The triangles that run from `u` to `v`.
    pub(crate) fn from(&self, u: u32, v: u32) -> impl Iterator<Item = u32> + '_ {
        let range = self.start[u as usize] as usize..self.start[u as usize + 1] as usize;
        self.out[range]
            .iter()
            .filter(move |x| x.0 == v)
            .map(|x| x.1)
    }
}

/// Rebuild B-Rep faces from a closed, edge-manifold triangle mesh whose triangles carry tags:
/// every connected set of equally tagged triangles becomes a face on `surfaces[tag]` (its sense
/// voted by the triangle normals), and the borders between such sets become edges shared by the
/// two faces (polylines pulled onto both surfaces, or exact lines and circles where they fit).
/// `tol` is the welding tolerance of the mesh and `diag` the size of the model; `refine` says how
/// the border vertices are put on the exact border; sets of triangles smaller than `min_area`
/// join their largest neighbour; `senses` gives each tag's sense where the caller knows it (else
/// the triangles vote it). Returns the faces and the tag each came from.
#[allow(clippy::too_many_arguments)]
pub(crate) fn rebuild_tagged(
    mesh: &nurbix_mesh::TriMesh,
    tags: &[u32],
    surfaces: &[Surface],
    tol: f64,
    diag: f64,
    refine: Refine,
    min_area: f64,
    senses: Option<&[bool]>,
) -> Result<(Vec<Face>, Vec<u32>), BoolError> {
    let tris = mesh.triangles.clone();
    let nt = tris.len();

    // directed edge → triangles using it
    let dir = Along::new(mesh.vertices.len(), &tris);

    // ---- connected components of equally labelled triangles ----
    let mut dsu = Dsu((0..nt as u32).collect());
    for (i, t) in tris.iter().enumerate() {
        for k in 0..3 {
            for o in dir.from(t[(k + 1) % 3], t[k]) {
                if tags[o as usize] == tags[i] {
                    dsu.union(i as u32, o);
                }
            }
        }
    }
    let mut group: Vec<u32> = (0..nt as u32).map(|i| dsu.find(i)).collect();
    let areas: Vec<f64> = tris.iter().map(|t| tri_area(mesh, *t)).collect();
    let total: f64 = areas.iter().sum();

    // numerically tiny fragments are absorbed by their largest neighbour
    for _ in 0..6 {
        // (a group goes by the number of one of its triangles)
        let mut garea = vec![0.0f64; nt];
        for i in 0..nt {
            garea[group[i] as usize] += areas[i];
        }
        let tiny: HashSet<u32> = group
            .iter()
            .filter(|&&g| garea[g as usize] < (1e-8 * total).max(min_area))
            .copied()
            .collect();
        if tiny.is_empty() {
            break;
        }
        let mut target: HashMap<u32, u32> = HashMap::new();
        for i in 0..nt {
            if !tiny.contains(&group[i]) {
                continue;
            }
            let t = tris[i];
            for k in 0..3 {
                for o in dir.from(t[(k + 1) % 3], t[k]) {
                    let og = group[o as usize];
                    if og != group[i] && !tiny.contains(&og) {
                        let best = target.entry(group[i]).or_insert(og);
                        if garea[og as usize] > garea[*best as usize] {
                            *best = og;
                        }
                    }
                }
            }
        }
        if target.is_empty() {
            break;
        }
        for g in group.iter_mut() {
            if let Some(&n) = target.get(g) {
                *g = n;
            }
        }
    }
    // the source label of a group is the label covering most of its area (a fragment it
    // absorbed may hold a larger single triangle)
    let mut label_area: HashMap<(u32, u32), f64> = HashMap::new();
    for i in 0..nt {
        *label_area.entry((group[i], tags[i])).or_default() += areas[i];
    }
    let mut group_tag: HashMap<u32, (f64, u32)> = HashMap::new();
    for (&(g, tag), &a) in &label_area {
        let e = group_tag.entry(g).or_insert((-1.0, tag));
        if a > e.0 || (a == e.0 && tag < e.1) {
            *e = (a, tag);
        }
    }

    // ---- boundary between groups ----
    // half-edges (group, u, v, other group); `u32::MAX` = no neighbour
    let mut half: Vec<(u32, u32, u32, u32)> = Vec::new();
    for (i, t) in tris.iter().enumerate() {
        for k in 0..3 {
            let (u, v) = (t[k], t[(k + 1) % 3]);
            let other = dir
                .from(v, u)
                .next()
                .map_or(u32::MAX, |o| group[o as usize]);
            if other != group[i] {
                half.push((group[i], u, v, other));
            }
        }
    }
    let mut cnt: HashMap<u32, u32> = HashMap::new();
    let mut on_border = vec![false; mesh.vertices.len()];
    for &(_, u, v, _) in &half {
        for x in [u, v] {
            *cnt.entry(x).or_default() += 1;
            on_border[x as usize] = true;
        }
    }
    let mut groups_at: HashMap<u32, HashSet<u32>> = HashMap::new();
    for (i, t) in tris.iter().enumerate() {
        for &v in t {
            if on_border[v as usize] {
                groups_at.entry(v).or_default().insert(group[i]);
            }
        }
    }
    let pass = |v: u32| groups_at[&v].len() == 2 && cnt.get(&v).copied() == Some(4);

    let mut adj: BTreeMap<u32, Vec<u32>> = BTreeMap::new();
    for &(_, u, v, _) in &half {
        let l = adj.entry(u).or_default();
        if !l.contains(&v) {
            l.push(v);
        }
        let l = adj.entry(v).or_default();
        if !l.contains(&u) {
            l.push(u);
        }
    }
    let key = |u: u32, v: u32| (u.min(v), u.max(v));
    let mut visited: HashSet<(u32, u32)> = HashSet::new();
    let mut chains: Vec<Vec<u32>> = Vec::new();
    let walk = |start: u32, first: u32, visited: &mut HashSet<(u32, u32)>| -> Vec<u32> {
        let mut path = vec![start, first];
        visited.insert(key(start, first));
        let (mut prev, mut cur) = (start, first);
        while pass(cur) && cur != start {
            let Some(&next) = adj[&cur].iter().find(|&&n| n != prev) else {
                break;
            };
            if visited.contains(&key(cur, next)) {
                break;
            }
            visited.insert(key(cur, next));
            path.push(next);
            prev = cur;
            cur = next;
        }
        path
    };
    let junctions: Vec<u32> = adj.keys().copied().filter(|&v| !pass(v)).collect();
    for &j in &junctions {
        for &n in &adj[&j] {
            if !visited.contains(&key(j, n)) {
                chains.push(walk(j, n, &mut visited));
            }
        }
    }
    let starts: Vec<u32> = adj.keys().copied().collect();
    for &s in &starts {
        for &n in &adj[&s] {
            if !visited.contains(&key(s, n)) {
                chains.push(walk(s, n, &mut visited));
            }
        }
    }
    // canonical direction per chain
    let canonical = |mut p: Vec<u32>| -> Vec<u32> {
        if p.first() == p.last() {
            // closed ring: start at the smallest vertex
            p.pop();
            let m = (0..p.len()).min_by_key(|&i| p[i]).unwrap_or(0);
            p.rotate_left(m);
            p.push(p[0]);
        }
        let mut r = p.clone();
        r.reverse();
        if p.first() == p.last() {
            // compare the step after the start with the step before the end
            if p[1] <= p[p.len() - 2] {
                p
            } else {
                // reversed ring also starts at its smallest vertex
                r
            }
        } else if p.first() < p.last() || (p.first() == p.last() && p[1] <= r[1]) {
            p
        } else {
            r
        }
    };
    let chains: Vec<Vec<u32>> = chains.into_iter().map(canonical).collect();

    // which group uses each chain forward / backward
    let mut dir_owner: HashMap<(u32, u32), u32> = HashMap::new();
    for &(g, u, v, _) in &half {
        dir_owner.insert((u, v), g);
    }
    let pos = |v: u32| mesh.vertices[v as usize];

    // edges (shared between the two groups they separate)
    let edge_of = |c: &Vec<u32>| -> Arc<Edge> {
        let raw: Vec<Vec3> = c.iter().map(|&v| pos(v)).collect();
        let owners = (
            dir_owner.get(&(c[0], c[1])).copied(),
            dir_owner.get(&(c[1], c[0])).copied(),
        );
        // the border of a face of triangles is its triangles' border, point for point
        let on_mesh = |g: Option<u32>| {
            g.is_some_and(|g| matches!(surfaces[group_tag[&g].1 as usize], Surface::Mesh(_)))
        };
        if on_mesh(owners.0) || on_mesh(owners.1) {
            let (s, e) = (raw[0], raw[raw.len() - 1]);
            return Arc::new(Edge::new(Curve::Polyline(Arc::new(raw)), s, e, true));
        }
        if let (Refine::Curves(f), (Some(g1), Some(g2))) = (&refine, owners) {
            let alone = c[0] == c[c.len() - 1] && pass(c[0]);
            let (curve, s, e) = f(&raw, group_tag[&g1].1, group_tag[&g2].1, alone);
            return Arc::new(Edge::new(curve, s, e, true));
        }
        // a caller that knows the exact border between two tags puts the chain on it first
        let pts = match (&refine, owners) {
            (Refine::With(f), (Some(g1), Some(g2))) => f(&raw, group_tag[&g1].1, group_tag[&g2].1),
            _ => raw,
        };
        // (its ends stay where they are, for other chains begin there; none does where a ring
        // that meets no other happens to begin: that begins at the next point then)
        let alone = c[0] == c[c.len() - 1] && pass(c[0]);
        let pts = match &refine {
            Refine::With(_) if alone && pts.len() > 4 => {
                let mut ring = pts[1..pts.len() - 1].to_vec();
                ring.push(ring[0]);
                ring
            }
            _ => pts,
        };
        let (s, e) = (pts[0], pts[pts.len() - 1]);
        let d = e - s;
        let l2 = d.dot(d);
        let straight = l2 > 0.0
            && pts.iter().all(|p| {
                let u = ((*p - s).dot(d) / l2).clamp(0.0, 1.0);
                (*p - (s + d * u)).length() <= tol * 10.0
            });
        let surface_of = |g: u32| &surfaces[group_tag[&g].1 as usize];
        let exact = match (straight, owners) {
            (false, (Some(g1), Some(g2))) => {
                analytic_conic(&pts, surface_of(g1), surface_of(g2), false)
            }
            _ => None,
        };
        let (s, e) = match &exact {
            Some(circle) if alone => {
                let on = circle.point(circle.inverse(s));
                (on, on)
            }
            _ => (s, e),
        };
        let curve = if straight {
            Curve::Line { o: s, dir: d }
        } else if let Some(circle) = exact {
            circle
        } else {
            // drop near-duplicate and almost collinear chain vertices: they only create sliver
            // triangles when the shared edge is tessellated again
            let mut kept = crate::topo::simplify(&pts, diag * 2e-4);
            // (a short bent chain left as its chord would run along another border between the
            // same ends, and the narrow face between the two would close to nothing)
            if kept.len() == 2 && l2 > 0.0 {
                let off = |p: &Vec3| (*p - (s + d * ((*p - s).dot(d) / l2))).length();
                let far = pts[1..pts.len() - 1]
                    .iter()
                    .max_by(|a, b| off(a).total_cmp(&off(b)));
                kept.splice(1..1, far.copied());
            }
            let kept = match (&refine, owners) {
                (Refine::Surfaces, (Some(g1), Some(g2))) => refine_chain(
                    &kept,
                    surface_of(g1),
                    surface_of(g2),
                    diag * 4e-3,
                    diag * 1e-6,
                ),
                _ => kept,
            };
            Curve::Polyline(Arc::new(kept))
        };
        Arc::new(Edge::new(curve, s, e, true))
    };
    let edges: Vec<Arc<Edge>> = chains.par_iter().map(edge_of).collect();

    // pieces per group: (chain index, forward?)
    let mut pieces: BTreeMap<u32, Vec<(usize, bool)>> = BTreeMap::new();
    for (ci, c) in chains.iter().enumerate() {
        let (a0, a1) = (c[0], c[1]);
        if let Some(&g) = dir_owner.get(&(a0, a1)) {
            pieces.entry(g).or_default().push((ci, true));
        }
        if let Some(&g) = dir_owner.get(&(a1, a0)) {
            pieces.entry(g).or_default().push((ci, false));
        }
    }

    // triangles per group
    let mut members: BTreeMap<u32, Vec<usize>> = BTreeMap::new();
    for i in 0..nt {
        members.entry(group[i]).or_default().push(i);
    }

    let mut faces = Vec::new();
    let mut face_tags = Vec::new();
    for (g, tri_ids) in &members {
        let Some(ps) = pieces.get(g) else { continue };
        // chain the pieces into closed loops
        let ends = |&(ci, fwd): &(usize, bool)| {
            let c = &chains[ci];
            if fwd {
                (c[0], c[c.len() - 1])
            } else {
                (c[c.len() - 1], c[0])
            }
        };
        // near-tangent contacts leave tiny dangling spurs (a piece that nothing continues
        // from or into): drop short ones so the real loop can close
        let mut ps: Vec<(usize, bool)> = ps.clone();
        loop {
            let starts: Vec<u32> = ps.iter().map(|p| ends(p).0).collect();
            let finishes: Vec<u32> = ps.iter().map(|p| ends(p).1).collect();
            let short = |p: &(usize, bool)| {
                let c = &chains[p.0];
                c.windows(2)
                    .map(|w| (pos(w[1]) - pos(w[0])).length())
                    .sum::<f64>()
                    < 100.0 * tol
            };
            let before = ps.len();
            ps.retain(|p| {
                let (a, b) = ends(p);
                let dangling = !finishes.contains(&a) || !starts.contains(&b);
                !(dangling && short(p))
            });
            if ps.len() == before {
                break;
            }
        }
        let ps = &ps;
        let mut used = vec![false; ps.len()];
        let mut loops = Vec::new();
        for s in 0..ps.len() {
            if used[s] {
                continue;
            }
            used[s] = true;
            let (start, mut cur) = ends(&ps[s]);
            let mut coedges = vec![CoEdge {
                edge: edges[ps[s].0].clone(),
                forward: ps[s].1,
            }];
            while cur != start {
                let Some(n) = (0..ps.len()).find(|&k| !used[k] && ends(&ps[k]).0 == cur) else {
                    if std::env::var_os("NURBIX_BOOL_TRACE").is_some() {
                        eprintln!(
                            "boolean: loop of tag {} ({} pieces, {} triangles) stops at {:?} ({} groups there)",
                            group_tag[g].1,
                            ps.len(),
                            tri_ids.len(),
                            pos(cur),
                            groups_at.get(&cur).map_or(0, |s| s.len())
                        );
                    }
                    return Err(BoolError::BrokenBoundary);
                };
                used[n] = true;
                coedges.push(CoEdge {
                    edge: edges[ps[n].0].clone(),
                    forward: ps[n].1,
                });
                cur = ends(&ps[n]).1;
            }
            loops.push(Loop { coedges });
        }
        if loops.is_empty() {
            continue;
        }
        // a region of a face of triangles is a face of its own triangles
        if let Surface::Mesh(_) = &surfaces[group_tag[g].1 as usize] {
            let mut index: HashMap<u32, u32> = HashMap::new();
            let mut points: Vec<Vec3> = Vec::new();
            let own: Vec<[u32; 3]> = tri_ids
                .iter()
                .map(|&i| {
                    tris[i].map(|v| {
                        *index.entry(v).or_insert_with(|| {
                            points.push(pos(v));
                            (points.len() - 1) as u32
                        })
                    })
                })
                .collect();
            face_tags.push(group_tag[g].1);
            faces.push(Face {
                surface: Surface::Mesh(Arc::new(crate::geom::MeshSurface { points, tris: own })),
                same_sense: true,
                loops,
            });
            continue;
        }
        // surface of the source face and its sense relative to the result's triangle normals:
        // given by the caller where it is known, else voted by the largest triangles
        let src = &surfaces[group_tag[g].1 as usize];
        let same_sense = match senses {
            Some(s) => s[group_tag[g].1 as usize],
            None => {
                // (one voice each for triangles taken evenly through the set: the largest
                // few may be the ones a moved corner has stretched and turned over)
                let stride = tri_ids.len().div_ceil(48).max(1);
                let vote: f64 = tri_ids
                    .iter()
                    .step_by(stride)
                    .filter(|&&i| areas[i] > 0.0)
                    .map(|&i| {
                        let [p, q, r] = tris[i].map(pos);
                        let n = (q - p).cross(r - p);
                        let c = (p + q + r) / 3.0;
                        let (u, v) = src.inverse(c, None);
                        n.dot(src.normal(u, v)).signum()
                    })
                    .sum();
                vote >= 0.0
            }
        };
        face_tags.push(group_tag[g].1);
        faces.push(Face {
            surface: src.clone(),
            same_sense,
            loops,
        });
    }
    // a slit is where an operand's face only grazed the other; what is left there may not close
    // (a caller with its own curves looks at that itself)
    let slits = drop_slits(&mut faces, &mut face_tags, 1e-6 * diag);
    if slits > 0 && !matches!(refine, Refine::Curves(_)) && !closes_up(&faces) {
        return Err(BoolError::BrokenBoundary);
    }
    if faces.is_empty() {
        return Err(BoolError::EmptyResult);
    }
    Ok((faces, face_tags))
}

/// Whether faces make a closed solid: tessellated coarse, as boolean operands are (only the
/// topology is in question, not how finely the triangles follow the surfaces).
pub(crate) fn closes_up(faces: &[Face]) -> bool {
    let part = Part {
        faces: faces.to_vec(),
        ..Part::default()
    };
    let params = TessParams {
        refine: false,
        ..TessParams::for_part(&part)
    };
    let (mut m, _, rep) = tessellate_part_tagged(&part, &params);
    m.weld(1e-5);
    rep.failed_faces == 0 && m.is_watertight() && m.signed_volume() > 0.0
}

/// Faces of triangles (a tessellated solid or shell, as AP242 gives them): every connected set
/// of triangles with one tag becomes a face of its own triangles, bounded by polylines that the
/// faces beside it share. Points that coincide are joined first (faces may come with their own
/// lists of points); a closed set whose triangles face inwards is turned outwards. Gives the
/// tag of each face with it.
pub fn faces_of_triangles(
    points: &[Vec3],
    tris: &[[u32; 3]],
    tags: &[u32],
) -> Result<(Vec<Face>, Vec<u32>), BoolError> {
    let (lo, hi) = points.iter().fold(
        (
            Vec3::new(f64::MAX, f64::MAX, f64::MAX),
            Vec3::new(f64::MIN, f64::MIN, f64::MIN),
        ),
        |(lo, hi), p| {
            (
                Vec3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z)),
                Vec3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z)),
            )
        },
    );
    let diag = (hi - lo).length().max(1e-9);
    let tol = diag * 1e-9;
    let cell = |p: Vec3| {
        (
            (p.x / tol).round() as i64,
            (p.y / tol).round() as i64,
            (p.z / tol).round() as i64,
        )
    };
    let mut index: HashMap<(i64, i64, i64), u32> = HashMap::new();
    let mut vertices: Vec<Vec3> = Vec::new();
    let remap: Vec<u32> = points
        .iter()
        .map(|&p| {
            *index.entry(cell(p)).or_insert_with(|| {
                vertices.push(p);
                (vertices.len() - 1) as u32
            })
        })
        .collect();
    let (mut triangles, mut kept): (Vec<[u32; 3]>, Vec<u32>) = tris
        .iter()
        .zip(tags)
        .filter_map(|(t, &g)| {
            let m = t.map(|i| remap[i as usize]);
            (m[0] != m[1] && m[1] != m[2] && m[0] != m[2]).then_some((m, g))
        })
        .unzip();
    let mut mesh = nurbix_mesh::TriMesh {
        vertices,
        normals: Vec::new(),
        triangles: std::mem::take(&mut triangles),
    };
    if mesh.is_watertight() && mesh.signed_volume() < 0.0 {
        for t in &mut mesh.triangles {
            t.swap(1, 2);
        }
    }
    let marker = Surface::Mesh(Arc::new(crate::geom::MeshSurface {
        points: Vec::new(),
        tris: Vec::new(),
    }));
    let n = kept.iter().copied().max().map_or(0, |m| m as usize + 1);
    let surfaces = vec![marker; n];
    rebuild_tagged(
        &mesh,
        &std::mem::take(&mut kept),
        &surfaces,
        tol,
        diag,
        Refine::Surfaces,
        0.0,
        None,
    )
}

/// Faces that enclose nothing, one loop of two edges running between the same two points along
/// the same path (left where a cutter's end grazes a face), are dropped; the faces beside them
/// share the one edge left (the exact one, where one is). Gives how many were dropped.
fn drop_slits(faces: &mut Vec<Face>, tags: &mut Vec<u32>, tol: f64) -> usize {
    let near = |p: Vec3, line: &[Vec3]| {
        line.windows(2)
            .map(|w| {
                let d = w[1] - w[0];
                let l2 = d.dot(d);
                let u = if l2 > 0.0 {
                    ((p - w[0]).dot(d) / l2).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                (p - (w[0] + d * u)).length()
            })
            .fold(f64::MAX, f64::min)
            <= tol
    };
    let mut dropped = 0;
    loop {
        let slit = faces.iter().enumerate().find_map(|(fi, f)| {
            let [l] = &f.loops[..] else { return None };
            let [a, b] = &l.coedges[..] else { return None };
            if Arc::ptr_eq(&a.edge, &b.edge) {
                return None;
            }
            let (a, b) = (&a.edge, &b.edge);
            let along = (a.start - b.start).length() <= tol && (a.end - b.end).length() <= tol;
            let against = (a.start - b.end).length() <= tol && (a.end - b.start).length() <= tol;
            if !along && !against {
                return None;
            }
            let (pa, pb) = (a.polyline(tol * 1e3), b.polyline(tol * 1e3));
            if !pa.iter().all(|&q| near(q, &pb)) || !pb.iter().all(|&q| near(q, &pa)) {
                return None;
            }
            let exact = |e: &Arc<Edge>| !matches!(e.curve, Curve::Polyline(_));
            let (keep, gone) = if exact(b) && !exact(a) {
                (b, a)
            } else {
                (a, b)
            };
            Some((fi, keep.clone(), gone.clone(), against))
        });
        let Some((fi, keep, gone, flip)) = slit else {
            return dropped;
        };
        dropped += 1;
        faces.remove(fi);
        tags.remove(fi);
        for f in faces.iter_mut() {
            for l in &mut f.loops {
                for c in &mut l.coedges {
                    if Arc::ptr_eq(&c.edge, &gone) {
                        c.edge = keep.clone();
                        c.forward ^= flip;
                    }
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn two_faces_across_the_same_corners_do_not_meet_between_them() {
        // a flat face and a bent one below it round four corners, both cut in triangles from
        // the first corner to the second
        let p = |x: f64, y: f64| Vec3::new(x, y, 0.0);
        let mut mesh = nurbix_mesh::TriMesh {
            vertices: vec![p(-10.0, 0.0), p(10.0, 0.0), p(0.0, 8.0), p(0.0, -8.0)],
            triangles: vec![[0, 1, 2], [1, 0, 3], [1, 0, 2], [0, 1, 3]],
            ..Default::default()
        };
        let mut tags = vec![0, 0, 1, 1];
        let face = |surface| Face {
            surface,
            same_sense: true,
            loops: Vec::new(),
        };
        let down = (50.0f64 * 50.0 - 100.0).sqrt();
        let part = Part {
            faces: vec![
                face(Surface::Plane(Frame::world())),
                face(Surface::Cylinder {
                    frame: Frame::new(
                        Vec3::new(0.0, 0.0, down),
                        Vec3::new(0.0, 1.0, 0.0),
                        Vec3::new(1.0, 0.0, 0.0),
                    ),
                    radius: 50.0,
                }),
            ],
            ..Default::default()
        };
        assert!(!mesh.is_watertight() && mesh.is_closed());
        chords_apart(&mut mesh, &mut tags, &part);
        assert!(mesh.is_watertight());
        assert_eq!((mesh.triangles.len(), mesh.vertices.len()), (8, 6));
        let low = mesh.vertices[5].z.min(mesh.vertices[4].z);
        assert!((low - (down - 50.0)).abs() < 1e-9, "{low}");
        for (t, g) in mesh.triangles.iter().zip(&tags) {
            let bent = t.iter().any(|v| mesh.vertices[*v as usize].z < -0.5);
            assert_eq!(bent, *g == 1);
        }
    }

    #[test]
    fn booleans_on_the_faces_only_are_refused_at_once_and_told() {
        // (a mesh's faces give none)
        let ball = crate::primitives::sphere_part(10.0);
        let (mesh, _) = tessellate_part(&ball, &TessParams::for_part(&ball));
        let rough = crate::primitives::faceted_part(&mesh.vertices, &mesh.triangles, "rough");
        let tool = crate::primitives::box_part(30.0, 30.0, 30.0);
        let cut = || boolean(&rough, &tool, BoolOp::Subtract);
        let (plain, refused) = on_faces_only(2, || {
            boolean(&ball, &tool, BoolOp::Subtract).map(|p| p.faces.len())
        });
        assert_eq!((plain.ok(), refused), (Some(4), 0));
        let (none, refused) = on_faces_only(2, || [cut().is_ok(), cut().is_ok(), cut().is_ok()]);
        assert!(refused <= 2);
        if refused > 0 {
            assert!(!none[0]);
        }
        // and afterwards as ever
        assert!(FACES_ONLY.get().is_none() && cut().is_ok());
    }

    #[test]
    fn a_slit_face_is_dropped_and_its_neighbours_share_one_edge() {
        // two faces either side of a slit: one loop of two edges between the same points along
        // the same path, the exact line and a polyline copy of it
        let p = |x: f64, y: f64| Vec3::new(x, y, 0.0);
        let line =
            |a: Vec3, b: Vec3| Arc::new(Edge::new(Curve::Line { o: a, dir: b - a }, a, b, true));
        let exact = line(p(0.0, 0.0), p(0.0, 1.0));
        let copy = Arc::new(Edge::new(
            Curve::Polyline(Arc::new(vec![p(0.0, 1.0), p(0.0, 0.0)])),
            p(0.0, 1.0),
            p(0.0, 0.0),
            true,
        ));
        let co = |e: &Arc<Edge>, forward: bool| CoEdge {
            edge: e.clone(),
            forward,
        };
        let plane = Surface::Plane(Frame::world());
        let face = |coedges: Vec<CoEdge>| Face {
            surface: plane.clone(),
            same_sense: true,
            loops: vec![Loop { coedges }],
        };
        let (right, left) = (
            vec![
                line(p(0.0, 1.0), p(1.0, 1.0)),
                line(p(1.0, 1.0), p(1.0, 0.0)),
                line(p(1.0, 0.0), p(0.0, 0.0)),
            ],
            vec![
                line(p(0.0, 0.0), p(-1.0, 0.0)),
                line(p(-1.0, 0.0), p(-1.0, 1.0)),
                line(p(-1.0, 1.0), p(0.0, 1.0)),
            ],
        );
        let mut faces = vec![
            face(vec![
                co(&exact, true),
                co(&right[0], true),
                co(&right[1], true),
                co(&right[2], true),
            ]),
            face(vec![co(&exact, false), co(&copy, false)]),
            face(vec![
                co(&copy, true),
                co(&left[0], true),
                co(&left[1], true),
                co(&left[2], true),
            ]),
        ];
        let mut tags = vec![0, 1, 2];
        assert_eq!(drop_slits(&mut faces, &mut tags, 1e-9), 1);
        assert_eq!(tags, vec![0, 2]);
        // the left face now runs along the exact edge, against the right face's direction
        let ce = &faces[1].loops[0].coedges[0];
        assert!(Arc::ptr_eq(&ce.edge, &exact));
        assert!(!ce.forward);
        // a face between two edges that meet at both ends but part on the way is left alone
        let bulge = Arc::new(Edge::new(
            Curve::Polyline(Arc::new(vec![p(1.0, 1.0), p(0.5, 1.5), p(0.0, 1.0)])),
            p(1.0, 1.0),
            p(0.0, 1.0),
            true,
        ));
        let mut lens = vec![face(vec![co(&right[0], true), co(&bulge, true)])];
        assert_eq!(drop_slits(&mut lens, &mut vec![0], 1e-9), 0);
    }

    fn mv(p: Part, x: f64, y: f64, z: f64) -> Part {
        p.transformed(&crate::xform::Xform::translation(Vec3::new(x, y, z)))
    }

    fn rod(o: Vec3, axis: Vec3, r: f64, l: f64) -> Part {
        let across = if axis.x.abs() < 0.9 {
            Vec3::new(1.0, 0.0, 0.0)
        } else {
            Vec3::new(0.0, 1.0, 0.0)
        };
        crate::primitives::cylinder_part_in(Frame::new(o, axis, across), r, l)
    }

    fn volume(p: &Part) -> f64 {
        crate::tess::tessellate_part(p, &TessParams::for_part(p))
            .0
            .signed_volume()
    }

    #[test]
    fn solids_that_only_touch_stay_side_by_side() {
        use crate::primitives::{box_part, torus_part};
        // along an edge, along a line, round a circle (the torus used to vanish from the union)
        let cases = [
            (
                box_part(5.0, 5.0, 5.0),
                mv(box_part(5.0, 5.0, 5.0), 5.0, 5.0, 0.0),
            ),
            (
                rod(Vec3::ZERO, Vec3::new(1.0, 0.0, 0.0), 1.0, 10.0),
                rod(
                    Vec3::new(0.0, 2.0, 0.0),
                    Vec3::new(1.0, 0.0, 0.0),
                    1.0,
                    10.0,
                ),
            ),
            (
                box_part(20.0, 20.0, 2.0),
                mv(torus_part(5.0, 1.0), 10.0, 10.0, 3.0),
            ),
        ];
        for (a, b) in &cases {
            let (va, vb) = (volume(a), volume(b));
            let u = boolean(a, b, BoolOp::Union).unwrap();
            assert_eq!(u.faces.len(), a.faces.len() + b.faces.len());
            // (the union tessellates to its own size: a little coarser)
            assert!((volume(&u) - va - vb).abs() < 2e-3 * (va + vb));
            let d = boolean(a, b, BoolOp::Subtract).unwrap();
            assert!((volume(&d) - va).abs() < 1e-6 * va);
            assert_eq!(
                boolean(a, b, BoolOp::Intersect).err(),
                Some(BoolError::EmptyResult)
            );
        }
    }

    #[test]
    fn a_thin_rod_through_a_big_face_is_not_taken_for_touching() {
        // the box's faces are two triangles each, the rod's long strips: no sample of either
        // lies in the other, but their triangles pass through each other
        use crate::primitives::box_part;
        let b = box_part(10.0, 10.0, 10.0);
        let r = rod(
            Vec3::new(3.3, 4.1, -5.0),
            Vec3::new(0.0, 0.0, 1.0),
            0.5,
            20.0,
        );
        for op in [BoolOp::Union, BoolOp::Subtract, BoolOp::Intersect] {
            assert!(touching_only(&b, &r, op).is_none());
        }
    }

    #[test]
    fn tangent_solids_that_overlap_are_combined() {
        use crate::primitives::{box_part, sphere_part};
        use std::f64::consts::PI;
        // a ball capping a rod (tangent round its equator): half the ball is in the rod
        let ball = sphere_part(2.0);
        let r = rod(Vec3::ZERO, Vec3::new(1.0, 0.0, 0.0), 2.0, 10.0);
        let half = 2.0 / 3.0 * PI * 8.0;
        let near = |p: &Part, want: f64| (volume(p) - want).abs() < 0.01 * want;
        assert!(near(&boolean(&ball, &r, BoolOp::Intersect).unwrap(), half));
        assert!(near(
            &boolean(&ball, &r, BoolOp::Union).unwrap(),
            half + PI * 40.0
        ));
        // a rod through a slab, tangent to both its faces
        let slab = box_part(10.0, 10.0, 2.0);
        let through = rod(
            Vec3::new(-2.0, 5.0, 1.0),
            Vec3::new(1.0, 0.0, 0.0),
            1.0,
            14.0,
        );
        assert!(near(
            &boolean(&slab, &through, BoolOp::Subtract).unwrap(),
            200.0 - PI * 10.0
        ));
        assert!(near(
            &boolean(&slab, &through, BoolOp::Union).unwrap(),
            200.0 + PI * 4.0
        ));
        // two rods meeting at a corner: a quarter of their Steinmetz solid is shared
        let a = rod(Vec3::ZERO, Vec3::new(1.0, 0.0, 0.0), 1.0, 8.0);
        let b = rod(Vec3::ZERO, Vec3::new(0.0, 1.0, 0.0), 1.0, 8.0);
        assert!(near(
            &boolean(&a, &b, BoolOp::Intersect).unwrap(),
            4.0 / 3.0
        ));
    }
}
