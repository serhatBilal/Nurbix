//! Booleans on the faces themselves, with no triangles in between.
//!
//! Where the faces of the two solids cross, their curves of intersection are traced on the
//! surfaces ([`crate::ssi`]) and become edges: exact lines, circles and ellipses where the
//! surfaces meet in one, B-splines within a tolerance elsewhere. Each such edge ends where
//! an edge of one solid passes through a face of the other, a point found on that edge
//! itself, so the faces on both sides of it get the very same vertex. A face is then cut
//! along its new edges: its boundary and the cuts, each cut walked both ways, are followed
//! round every piece (at a vertex, the edge taken is the next one round the face's normal).
//! Which side of the other solid a piece lies on shows where it borders a cut — by the
//! other face's normal there — and passes to the pieces beside it across the edges that
//! are not cuts; a set of faces no cut reaches is asked of the other solid's triangles
//! once. The pieces on the wanted sides, the other solid's turned over for a subtraction,
//! make the result.
//!
//! Faces of the two solids that lie on one surface (a boss standing on a face, a pocket
//! flush with it, two blocks side by side) do not cross: each is cut by the other's edges
//! that lie in it. An edge of one solid that lies on the surface of a face of the other is
//! such a cut where it runs inside that face, and where it runs along an edge of the other
//! solid the two are one edge; where such edges meet (an end of one on the other, a
//! crossing in the surface) both get a vertex. Along a cut a solid is one face (the cut
//! runs inside it) or the two faces that meet in its own edge, and a piece beside the cut
//! lies outside that solid, inside it, or on a face of it — on the same surface, facing
//! the same way or the opposite way. Of two faces on each other the first solid's is kept
//! where the result is bounded there: both facing one way for a union or an
//! intersection, facing each other for what is left of the first less the second. Faces
//! that only touch along a cut (a round rolling off a wall) are told apart by how they
//! bend away from each other.
//!
//! What this does not take on is left to the mesh boolean: operands whose faces do not
//! share their edges, faces of triangles, faces that touch where neither tilt nor bending
//! tells their sides, cuts that end nowhere (grazing cutters), and a cut face whose pieces
//! cannot be laid out. Whatever comes out is checked: every edge walked once each way,
//! its triangles closed, its volume one the operands allow.
//!
//! The result is given as the mesh boolean gives it: the pieces of a face (or of faces of
//! one solid on one surface, as a ball's two halves) are joined over the seams and edges
//! between them where their triangles then still cover the same, and cuts that run on
//! along one curve through a vertex nothing else reaches are one edge.

use crate::geom::Surface;
use crate::naming::same_surface;
use crate::ssi;
use crate::tess::{tessellate_part, TessParams};
use crate::topo::{CoEdge, Edge, Face, Loop, Part};
use nurbix_mesh::csg::BoolOp;
use nurbix_nurbs::Vec3;
use std::collections::{BTreeMap, HashMap};
use std::f64::consts::{PI, TAU};
use std::sync::Arc;

mod split;
pub use split::{imprint, split, Split, SplitError};

/// Why the faces themselves gave no result.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Exact {
    /// Nothing is left (an intersection of solids apart).
    Empty,
    /// A case left to the mesh boolean, and which.
    Unfit(&'static str),
}

type Key = *const Edge;

fn unit(v: Vec3) -> Vec3 {
    v * (1.0 / v.length().max(1e-300))
}

/// A face's outward normal at the point `p` of it.
fn face_normal(f: &Face, p: Vec3) -> Vec3 {
    let (u, v) = f.surface.inverse(p, None);
    let n = f.surface.normal(u, v);
    if f.same_sense {
        n
    } else {
        n * -1.0
    }
}

/// The way out of the face `f` at its point `p`, a corner of it that is reached from `from`. At
/// the tip of a cone or of a spindle there is no one normal: the axis then, by which the edges
/// that meet there lie round it in their order.
fn normal_at_corner(f: &Face, p: Vec3, from: Vec3, tol: f64) -> Vec3 {
    let axis = match &f.surface {
        Surface::Cone { frame, .. } | Surface::Torus { frame, .. } => frame.z,
        _ => return face_normal(f, p),
    };
    let tips = crate::tess::poles(&f.surface);
    if !tips.iter().any(|(tip, _)| (*tip - p).length() < tol) {
        return face_normal(f, p);
    }
    let axis = unit(axis);
    axis * axis.dot(face_normal(f, from)).signum()
}

/// Whether two faces lie on one surface and face the same way (told by their normals where the
/// second is: a plane may be given from either side).
fn one_way(a: &Face, b: &Face, size: f64) -> bool {
    same_surface(&a.surface, &b.surface, size)
        && (b.loops.iter().flat_map(|l| &l.coedges))
            .find(|ce| !ce.edge.is_degenerate())
            .is_some_and(|ce| {
                let (ta, tb) = ce.edge.range();
                let p = ce.edge.curve.point(ta + 0.37 * (tb - ta));
                face_normal(a, p).dot(face_normal(b, p)) > 0.0
            })
}

/// A curve laid on the face `f`, through `p` with the direction `dir`, as if a wall stood on
/// it: what lies left of it, seen from outside, is ahead.
fn beside(f: &Face, p: Vec3, dir: Vec3) -> Shape {
    Shape::Face {
        face: 0,
        n: unit(face_normal(f, p).cross(dir)),
    }
}

/// The parameter of the point of the edge nearest `p`.
pub(crate) fn param_on(e: &Edge, p: Vec3) -> f64 {
    let (ta, tb) = e.range();
    let (lo, hi) = (ta.min(tb), ta.max(tb));
    let mut t = e.curve.inverse(p);
    if let Some(per) = e.curve.period() {
        let mid = 0.5 * (lo + hi);
        t = mid + (t - mid + 0.5 * per).rem_euclid(per) - 0.5 * per;
    }
    t.clamp(lo, hi)
}

/// Which side of the other solid a piece of a face lies on: outside it, inside it, or on
/// its boundary — on a face of it that lies on the same surface, facing the same way or
/// the opposite way.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Side {
    Out,
    In,
    OnSame,
    OnOpposed,
}

/// A solid as it is along an edge on its boundary: one face where the edge runs inside a
/// face (`n` its outward normal), or the two faces that meet in an edge of the solid's
/// own (`m`: from the edge into each face, square to it).
enum Shape {
    Face {
        face: usize,
        n: Vec3,
    },
    Wedge {
        faces: [usize; 2],
        n: [Vec3; 2],
        m: [Vec3; 2],
    },
}

/// An edge on the boundary of both solids: where a face of the first crosses a face of
/// the second, or where an edge of one runs in a face of the other or along an edge of it.
struct Cut {
    edge: Arc<Edge>,
    /// The vertices it runs between.
    from: usize,
    to: usize,
    /// The faces of the first and of the second solid it lies on: one where it runs inside
    /// a face (the face is cut along it), two where it is an edge of the solid's own.
    on: [Vec<usize>; 2],
    /// Its middle and its direction there.
    mid: Vec3,
    dir: Vec3,
    /// Each solid along it.
    shape: [Shape; 2],
}

/// A piece of an edge of a solid between vertices put on it (`None`: the edge's own end).
#[derive(Clone)]
struct Sub {
    /// The edge that stands for the piece: the piece itself, or where it runs along an
    /// edge of the other solid that solid's piece (`rev`: against this edge's direction).
    edge: Arc<Edge>,
    rev: bool,
    from: Option<usize>,
    to: Option<usize>,
    /// Its ends, in the direction of the edge it is a piece of.
    a: Vec3,
    b: Vec3,
    /// The cut it is, where it lies on the other solid's boundary.
    cut: Option<usize>,
}

/// A seam of a face: the edge, the parameter it lies at (0: `u`, 1: `v`), its value and
/// the period.
type Seam = (Arc<Edge>, usize, f64, f64);

/// A face's boundary laid out in its surface's parameters.
use crate::outline::Outline;

/// The faces of a solid an edge of it lies in, and whether each walks it forwards.
type Uses = HashMap<Key, Vec<(usize, bool)>>;

/// The tip of a cone one of the faces lies on, if it is within `reach` of `p`.
fn cone_tip(p: Vec3, faces: [&Face; 2], reach: f64) -> Option<Vec3> {
    faces.into_iter().find_map(|f| match &f.surface {
        Surface::Cone {
            frame,
            radius,
            semi_angle,
        } => {
            let tip = frame.o - frame.z * (radius / semi_angle.tan());
            ((tip - p).length() < reach).then_some(tip)
        }
        _ => None,
    })
}

struct Work<'a> {
    parts: [&'a Part; 2],
    tol: f64,
    /// How near counts as lying on (an edge on a surface, a point on an edge).
    on: f64,
    size: f64,
    uses: [Uses; 2],
    vertices: Vec<Vec3>,
    /// The vertices put on the solids' edges, with their parameters there.
    splits: HashMap<Key, Vec<(f64, usize)>>,
    /// Edges of one solid that lie on the surface of a face of the other: (the edge's
    /// solid, the edge, the face).
    lying: Vec<(usize, Arc<Edge>, usize)>,
    cuts: Vec<Cut>,
}

impl Work<'_> {
    /// The vertex where the edge `e` passes through the surface `other`, near `guess`.
    fn vertex_on(&mut self, e: &Arc<Edge>, guess: Vec3, other: &Surface) -> Result<usize, Exact> {
        let (ta, tb) = e.range();
        let (lo, hi) = (ta.min(tb), ta.max(tb));
        if let crate::geom::Curve::Polyline(pts) = &e.curve {
            // of its stretches that pass through the surface, the one nearest the guess
            let off = |p: Vec3| {
                let (u, v) = other.inverse(p, None);
                (p - other.point(u, v)).dot(other.normal(u, v))
            };
            let mut best: Option<(f64, f64)> = None;
            for i in 0..pts.len() - 1 {
                if (i + 1) as f64 <= lo || i as f64 >= hi {
                    continue;
                }
                let (pa, pb) = (pts[i], pts[i + 1]);
                let reach = (pb - pa).length() + 200.0 * self.tol;
                if (pa - guess).length() > reach && (pb - guess).length() > reach {
                    continue;
                }
                let (fa, fb) = (off(pa), off(pb));
                if (fa > 0.0) == (fb > 0.0) {
                    continue;
                }
                let (mut x, mut y) = (0.0, 1.0);
                for _ in 0..50 {
                    let mid = 0.5 * (x + y);
                    if (off(pa + (pb - pa) * mid) > 0.0) == (fa > 0.0) {
                        x = mid;
                    } else {
                        y = mid;
                    }
                }
                let t = (i as f64 + 0.5 * (x + y)).clamp(lo, hi);
                let d = (e.curve.point(t) - guess).length();
                if best.is_none_or(|b| d < b.0) {
                    best = Some((d, t));
                }
            }
            // (no stretch crossed near the guess: the surfaces only touch along the edge, as
            // for vertex_on's Newton below - the point of the edge at the guess, if it lies on
            // the other surface too)
            let touching = || {
                let t0 = param_on(e, guess);
                let p0 = e.curve.point(t0);
                let (u, v) = other.inverse(p0, None);
                let reach = 50.0 * self.tol;
                ((p0 - guess).length() <= reach && (p0 - other.point(u, v)).length() <= reach)
                    .then_some(t0)
            };
            let t = match best.filter(|b| b.0 <= 200.0 * self.tol) {
                Some((_, t)) => t,
                None => touching().ok_or(Exact::Unfit("a cut's end is not on an edge"))?,
            };
            let p = e.curve.point(t);
            let merge = 20.0 * self.tol;
            for end in [e.start, e.end] {
                if (p - end).length() < merge {
                    return Ok(self.vertex_at(end));
                }
            }
            let v = self.vertex_at(p);
            self.split(e, t, v)?;
            return Ok(v);
        }
        let mut t = param_on(e, guess);
        let mut hint = None;
        let mut found = false;
        for _ in 0..40 {
            let p = e.curve.point(t);
            let (u, v) = other.inverse(p, hint);
            hint = Some((u, v));
            let n = other.normal(u, v);
            let f = (p - other.point(u, v)).dot(n);
            if f.abs() <= 1e-12 * self.size {
                found = true;
                break;
            }
            let d = e.curve.tangent(t);
            let slope = d.dot(n);
            if slope.abs() < 1e-9 * d.length().max(1e-300) {
                break;
            }
            t = (t - f / slope).clamp(lo, hi);
        }
        if !found || (e.curve.point(t) - guess).length() > 200.0 * self.tol {
            // an edge along which the two surfaces only touch (a round's edge, tangent to the
            // face it rolls onto) is not crossed, and Newton finds no crossing there (or runs
            // off to another): where the cut ends on the edge, on the other surface too, that
            // is the vertex
            let t0 = param_on(e, guess);
            let p0 = e.curve.point(t0);
            let (u, v) = other.inverse(p0, None);
            let reach = 50.0 * self.tol;
            if (p0 - guess).length() <= reach && (p0 - other.point(u, v)).length() <= reach {
                t = t0;
                found = true;
            }
        }
        let p = e.curve.point(t);
        if !found || (p - guess).length() > 200.0 * self.tol {
            if std::env::var_os("NURBIX_EXACT_DEBUG").is_some() {
                eprintln!(
                    "exact: cut end {guess:?} not on edge {:?}..{:?} ({:?}): found {found}, at {p:?}, {:.3e} off (tol {:.1e})",
                    e.start, e.end, std::mem::discriminant(&e.curve), (p - guess).length(), self.tol
                );
            }
            return Err(Exact::Unfit("a cut's end is not on an edge"));
        }
        // (at an end of the edge: the corner there)
        let merge = 20.0 * self.tol;
        for end in [e.start, e.end] {
            if (p - end).length() < merge {
                return Ok(self.vertex_at(end));
            }
        }
        let v = self.vertex_at(p);
        self.split(e, t, v)?;
        Ok(v)
    }

    /// The end of the edge `e` between which and `p` the edge lies on the surface `other` as far
    /// as can be told: a curve that comes up to a corner so nearly along an edge there is cut off
    /// by it anywhere on that stretch, and it is the corner it ends in.
    fn runs_to_a_corner(&self, e: &Edge, p: Vec3, other: &Surface) -> Option<Vec3> {
        let (ta, tb) = e.range();
        let t = param_on(e, p);
        let corners = [(ta, e.start), (tb, e.end)].into_iter();
        let near = corners.filter(|(_, q)| (*q - p).length() < 0.05 * self.size);
        let on = near.filter(|(s, _)| {
            (0..=8).all(|k| {
                let q = e.curve.point(t + (s - t) * k as f64 / 8.0);
                let (u, v) = other.inverse(q, None);
                (other.point(u, v) - q).length() < self.tol
            })
        });
        on.min_by(|x, y| (x.1 - p).length().total_cmp(&(y.1 - p).length()))
            .map(|x| x.1)
    }

    /// The vertex at `p`: the one there already, or a new one.
    fn vertex_at(&mut self, p: Vec3) -> usize {
        let merge = 20.0 * self.tol;
        match self.vertices.iter().position(|q| (*q - p).length() < merge) {
            Some(v) => v,
            None => {
                self.vertices.push(p);
                self.vertices.len() - 1
            }
        }
    }

    /// The vertex at `p` if there is one.
    fn vertex_near(&self, p: Vec3) -> Option<usize> {
        let merge = 20.0 * self.tol;
        self.vertices.iter().position(|q| (*q - p).length() < merge)
    }

    /// The vertex `v` put on the edge `e` at its parameter `t`.
    fn split(&mut self, e: &Arc<Edge>, t: f64, v: usize) -> Result<(), Exact> {
        let list = self.splits.entry(Arc::as_ptr(e)).or_default();
        if !list.iter().any(|(_, w)| *w == v) {
            list.push((t, v));
        }
        Ok(())
    }

    /// Whether the edge `e` lies on the surface of the face `f`.
    fn lies_on(&self, e: &Edge, f: &Face) -> bool {
        let (ta, tb) = e.range();
        let mut hint = None;
        [0.5, 0.0, 1.0, 0.25, 0.75].iter().all(|k| {
            let p = e.curve.point(ta + (tb - ta) * k);
            let (u, v) = f.surface.inverse(p, hint);
            hint = Some((u, v));
            (f.surface.point(u, v) - p).length() <= self.on
        })
    }

    /// The vertices where the edge `e` of one solid, lying on the surface of the face `f` of
    /// the other, meets the edge `a` of that face: an end of either on the other, and where
    /// they cross.
    fn meet(&mut self, e: &Arc<Edge>, a: &Arc<Edge>, f: &Face) -> Result<(), Exact> {
        let merge = 20.0 * self.tol;
        for (x, y) in [(e, a), (a, e)] {
            for p in [y.start, y.end] {
                let t = param_on(x, p);
                if (x.curve.point(t) - p).length() > self.on {
                    continue;
                }
                let v = self.vertex_at(p);
                if (p - x.start).length() > merge && (p - x.end).length() > merge {
                    self.split(x, t, v)?;
                }
            }
        }
        // where they cross: the side of `a` (in the surface) the points of `e` lie on
        let on = self.on;
        let probe = |t: f64| -> (f64, f64) {
            let p = e.curve.point(t);
            let s = param_on(a, p);
            let q = a.curve.point(s);
            let (u, v) = f.surface.inverse(q, None);
            let across = f.surface.normal(u, v).cross(unit(a.curve.tangent(s)));
            ((p - q).dot(across), (p - q).length())
        };
        let (ta, tb) = e.range();
        let n = 48;
        let at = |i: usize| ta + (tb - ta) * i as f64 / n as f64;
        let samples: Vec<(f64, f64)> = (0..=n).map(|i| probe(at(i))).collect();
        // (two samples and more on `a` in a row: the edges run along each other there,
        // their ends on each other found above)
        let clear: Vec<usize> = (0..=n).filter(|&i| samples[i].1 >= on).collect();
        for w in clear.windows(2) {
            let (i, j) = (w[0], w[1]);
            if j - i > 2 || (samples[i].0 > 0.0) == (samples[j].0 > 0.0) {
                continue;
            }
            let (mut lo, mut hi) = (at(i), at(j));
            let positive = samples[i].0 > 0.0;
            for _ in 0..60 {
                let mid = 0.5 * (lo + hi);
                if (probe(mid).0 > 0.0) == positive {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            let t = 0.5 * (lo + hi);
            // (a change of side past an end of `a` is no crossing)
            if probe(t).1 > on {
                continue;
            }
            let p = e.curve.point(t);
            let ends = [e.start, e.end, a.start, a.end];
            if ends.iter().any(|q| (*q - p).length() < merge) {
                continue;
            }
            let v = self.vertex_at(p);
            self.split(e, t, v)?;
            self.split(a, param_on(a, p), v)?;
        }
        Ok(())
    }

    /// The solid `k` along a cut through `mid` with the direction `dir`: on its face `on[0]`
    /// alone, or along the edge `own` of it (`rev`: against the cut).
    fn shape(
        &self,
        k: usize,
        on: &[usize],
        own: Option<(Key, bool)>,
        mid: Vec3,
        dir: Vec3,
    ) -> Result<Shape, Exact> {
        let part = self.parts[k];
        match (on, own) {
            ([face], None) => Ok(Shape::Face {
                face: *face,
                n: face_normal(&part.faces[*face], mid),
            }),
            (_, Some((key, rev))) => {
                let used = self.uses[k].get(&key).map(Vec::as_slice);
                // (a sheet's border: the sheet, as if it went on)
                if let Some([(face, _)]) = used {
                    return Ok(Shape::Face {
                        face: *face,
                        n: face_normal(&part.faces[*face], mid),
                    });
                }
                let Some([(f0, w0), (f1, w1)]) = used else {
                    return Err(Exact::Unfit("an edge not between two faces"));
                };
                let along = if rev { dir * -1.0 } else { dir };
                let frame = |f: usize, with: bool| {
                    let n = face_normal(&part.faces[f], mid);
                    // into the face: on the left of its walk along the edge
                    let m = unit(n.cross(if with { along } else { along * -1.0 }));
                    (n, m)
                };
                let ((n0, m0), (n1, m1)) = (frame(*f0, *w0), frame(*f1, *w1));
                Ok(Shape::Wedge {
                    faces: [*f0, *f1],
                    n: [n0, n1],
                    m: [m0, m1],
                })
            }
            _ => Err(Exact::Unfit("an edge not between two faces")),
        }
    }

    /// The side of the other solid of what lies left of the cut `c` walked forwards (`fwd`)
    /// or backwards on the face `f` of the solid `k`.
    fn side(&self, k: usize, f: &Face, c: usize, fwd: bool) -> Result<Side, Exact> {
        let cut = &self.cuts[c];
        let n = face_normal(f, cut.mid);
        let d = unit(n.cross(if fwd { cut.dir } else { cut.dir * -1.0 }));
        let other = self.parts[1 - k];
        // how much a face bends towards `towards` going along `d` from the cut
        let bend = |face: &Face, towards: Vec3| -> f64 {
            let (u, v) = face.surface.inverse(cut.mid, None);
            let normal = face.surface.normal(u, v);
            face.surface.normal_curvature(u, v, d) * normal.dot(towards).signum()
        };
        // `out`: how far round the edge (radians) the piece's direction lies outside the
        // other solid, past its face `face` (below zero: inside). Within a few degrees of
        // that face the two may touch there instead of crossing (a round rolling off a
        // wall, tangent to it only as nearly as it was fitted): then how they bend apart
        // counts too, taken a little way along; and faces on one surface lie on each other
        let decide = |out: f64, face: usize, normal: Vec3| -> Result<Side, Exact> {
            if out.abs() > 0.05 {
                return Ok(if out > 0.0 { Side::Out } else { Side::In });
            }
            let touched = &other.faces[face];
            if out.abs() < 2e-3 && same_surface(&f.surface, &touched.surface, self.size) {
                return Ok(if n.dot(normal) > 0.0 {
                    Side::OnSame
                } else {
                    Side::OnOpposed
                });
            }
            let reach = 3e-3 * self.size;
            let apart = out + 0.5 * (bend(f, normal) - bend(touched, normal)) * reach;
            if apart > 1e-5 {
                Ok(Side::Out)
            } else if apart < -1e-5 {
                Ok(Side::In)
            } else {
                if std::env::var_os("NURBIX_EXACT_DEBUG").is_some() {
                    eprintln!(
                        "exact: cut {c} at {:?} on face {face} of the other: out {out:.2e}, apart {apart:.2e}",
                        cut.mid
                    );
                }
                Err(Exact::Unfit("faces touch along a cut"))
            }
        };
        match &cut.shape[1 - k] {
            Shape::Face { face, n: normal } => decide(d.dot(*normal), *face, *normal),
            Shape::Wedge { faces, n: ns, m } => {
                // round the edge from the first face through the solid to the second
                let axis = ns[0].cross(m[0]);
                let angle = |x: Vec3| (m[0].cross(x).dot(axis)).atan2(m[0].dot(x)).rem_euclid(TAU);
                let (far, at) = (angle(m[1]), angle(d));
                if !(1e-4..=TAU - 1e-4).contains(&far) {
                    return Err(Exact::Unfit("an edge whose faces fold together"));
                }
                // past the nearer of the two faces
                let before = if at > std::f64::consts::PI {
                    TAU - at
                } else {
                    -at
                };
                let after = at - far;
                if before.abs() <= after.abs() {
                    decide(before, faces[0], ns[0])
                } else {
                    decide(after, faces[1], ns[1])
                }
            }
        }
    }

    /// The seams of a face (edges it runs along both ways) with the parameter they lie at:
    /// (edge, 0 for `u` or 1 for `v`, the value, the period).
    fn seams(f: &Face) -> Result<Vec<Seam>, Exact> {
        let mut uses: HashMap<Key, (Arc<Edge>, usize)> = HashMap::new();
        for ce in f.loops.iter().flat_map(|l| &l.coedges) {
            uses.entry(Arc::as_ptr(&ce.edge))
                .or_insert((ce.edge.clone(), 0))
                .1 += 1;
        }
        let mut out = Vec::new();
        for (e, n) in uses.into_values() {
            if n < 2 || e.is_degenerate() {
                continue;
            }
            let (axis, value, per) = seam_line(&f.surface, &e)
                .ok_or(Exact::Unfit("an edge used twice that is no seam"))?;
            out.push((e, axis, value, per));
        }
        Ok(out)
    }

    /// Where two of the curves two faces meet in cross each other inside the faces (the
    /// surfaces touch there: two equal cylinders at right angles meet in two ellipses that
    /// cross where the cylinders touch), a vertex on both: for each curve, (place among its
    /// points, vertex). Their ends are vertices already and are left alone.
    fn crossings(&mut self, curves: &[ssi::SsiCurve], faces: [&Face; 2]) -> Vec<Vec<(f64, usize)>> {
        let mut out: Vec<Vec<(f64, usize)>> = vec![Vec::new(); curves.len()];
        let reach = 20.0 * self.tol;
        // the nearest points of the segments p0-p1 and q0-q1, as fractions along them
        let nearest = |p0: Vec3, p1: Vec3, q0: Vec3, q1: Vec3| -> (f64, f64, f64) {
            let (d1, d2, r) = (p1 - p0, q1 - q0, p0 - q0);
            let (a, e, f) = (d1.dot(d1), d2.dot(d2), d2.dot(r));
            let (c, b) = (d1.dot(r), d1.dot(d2));
            let den = a * e - b * b;
            let mut s = if den > 1e-300 {
                ((b * f - c * e) / den).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let mut t = if e > 1e-300 { (b * s + f) / e } else { 0.0 };
            if t < 0.0 {
                t = 0.0;
                s = if a > 1e-300 {
                    (-c / a).clamp(0.0, 1.0)
                } else {
                    0.0
                };
            } else if t > 1.0 {
                t = 1.0;
                s = if a > 1e-300 {
                    ((b - c) / a).clamp(0.0, 1.0)
                } else {
                    0.0
                };
            }
            ((p0 + d1 * s - (q0 + d2 * t)).length(), s, t)
        };
        // the box of every sixteen segments of each curve: two such runs apart are passed over
        const RUN: usize = 16;
        let boxes: Vec<Vec<(Vec3, Vec3)>> = curves
            .iter()
            .map(|c| {
                let last = c.points.len().saturating_sub(1);
                let of = |i: usize| {
                    let run = &c.points[i..=(i + RUN).min(last)];
                    run.iter().fold((run[0], run[0]), |(lo, hi), p| {
                        (
                            Vec3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z)),
                            Vec3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z)),
                        )
                    })
                };
                (0..last).step_by(RUN).map(of).collect()
            })
            .collect();
        let apart = |a: &(Vec3, Vec3), b: &(Vec3, Vec3)| {
            let gap = |al: f64, ah: f64, bl: f64, bh: f64| al - bh > reach || bl - ah > reach;
            gap(a.0.x, a.1.x, b.0.x, b.1.x)
                || gap(a.0.y, a.1.y, b.0.y, b.1.y)
                || gap(a.0.z, a.1.z, b.0.z, b.1.z)
        };
        for x in 0..curves.len() {
            // (a curve with itself, too: one that comes through the point twice, as no line,
            // circle or ellipse does)
            use crate::geom::Curve;
            let conic = matches!(
                curves[x].curve,
                Curve::Line { .. } | Curve::Circle { .. } | Curve::Ellipse { .. }
            );
            for y in x + usize::from(conic)..curves.len() {
                let (cx, cy) = (&curves[x].points, &curves[y].points);
                if cx.len() < 2 || cy.len() < 2 {
                    continue;
                }
                let ends = [cx[0], cx[cx.len() - 1], cy[0], cy[cy.len() - 1]];
                // how far along the curve each point is, to tell passing again from passing by
                let along: Vec<f64> = if x == y {
                    let mut sum = 0.0;
                    std::iter::once(0.0)
                        .chain(cx.windows(2).map(|w| {
                            sum += (w[1] - w[0]).length();
                            sum
                        }))
                        .collect()
                } else {
                    Vec::new()
                };
                // (distance, place on x, place on y, point) of each close pass
                let mut found: Vec<(f64, f64, f64, Vec3)> = Vec::new();
                for i in 0..cx.len() - 1 {
                    let (p0, p1) = (cx[i], cx[i + 1]);
                    let mut j = if x == y { i + 2 } else { 0 };
                    while j < cy.len() - 1 {
                        if apart(&boxes[x][i / RUN], &boxes[y][j / RUN]) {
                            j = (j / RUN + 1) * RUN;
                            continue;
                        }
                        let (q0, q1) = (cy[j], cy[j + 1]);
                        j += 1;
                        let span = (p1 - p0).length() + (q1 - q0).length() + reach;
                        if ((p0 + p1) - (q0 + q1)).length() * 0.5 > span {
                            continue;
                        }
                        if x == y {
                            let way = along[j - 1] - along[i + 1];
                            let round = along[along.len() - 1] - along[j] + along[i];
                            let least = if curves[x].closed {
                                way.min(round)
                            } else {
                                way
                            };
                            if least < 200.0 * reach {
                                continue;
                            }
                        }
                        let (d, s, t) = nearest(p0, p1, q0, q1);
                        if d < reach {
                            let at = (p0 + (p1 - p0) * s + q0 + (q1 - q0) * t) * 0.5;
                            found.push((d, i as f64 + s, (j - 1) as f64 + t, at));
                        }
                    }
                }
                // one crossing for each run of close passes: the closest
                found.sort_by(|a, b| a.0.total_cmp(&b.0));
                let mut kept: Vec<(f64, f64, f64, Vec3)> = Vec::new();
                for f in found {
                    if kept.iter().any(|k| (k.3 - f.3).length() < 50.0 * reach) {
                        continue;
                    }
                    // not at an end of either curve, nor on an edge of either face (a seam):
                    // those get their vertices as such
                    if ends.iter().any(|e| (*e - f.3).length() < 50.0 * reach)
                        || faces
                            .iter()
                            .flat_map(|g| &g.loops)
                            .flat_map(|l| &l.coedges)
                            .filter(|ce| !ce.edge.is_degenerate())
                            .any(|ce| {
                                let q = ce.edge.curve.point(param_on(&ce.edge, f.3));
                                (q - f.3).length() < 50.0 * reach
                            })
                    {
                        continue;
                    }
                    kept.push(f);
                }
                for (_, sx, sy, at) in kept {
                    let v = match self.vertex_near(at) {
                        Some(v) => v,
                        None => {
                            self.vertices.push(at);
                            self.vertices.len() - 1
                        }
                    };
                    out[x].push((sx, v));
                    out[y].push((sy, v));
                }
            }
        }
        out
    }

    /// Whether the two surfaces only touch along a curve they meet in, neither passing through
    /// the other there (a plane laid on a torus): their normals in line all along it, and one
    /// on the same side of the other left and right of it.
    fn only_touch(&self, c: &ssi::SsiCurve, fa: &Face, fb: &Face) -> bool {
        let n = c.points.len();
        let at = |i: usize| {
            let (a, b) = (c.uv_a[i], c.uv_b[i]);
            (
                fa.surface.normal(a.0, a.1),
                fb.surface.normal(b.0, b.1),
                unit(c.points[(i + 1).min(n - 1)] - c.points[i.saturating_sub(1)]),
            )
        };
        if (0..n).any(|i| {
            let (na, nb, _) = at(i);
            na.cross(nb).length() > 1e-3
        }) {
            return false;
        }
        (0..=4).all(|k| {
            let i = k * (n - 1) / 4;
            let (na, nb, along) = at(i);
            let across = unit(na.cross(along));
            let (a, b) = (c.uv_a[i], c.uv_b[i]);
            let bend = fa
                .surface
                .normal_curvature(a.0, a.1, across)
                .abs()
                .max(fb.surface.normal_curvature(b.0, b.1, across).abs());
            let reach = (0.01 * self.size).min(0.2 / bend.max(1e-300));
            // how high the first surface stands over the second that far to a side
            let height = |d: f64| {
                let (u, v) = fa.surface.inverse(c.points[i] + across * d, Some(a));
                let p = fa.surface.point(u, v);
                let (u, v) = fb.surface.inverse(p, Some(b));
                (p - fb.surface.point(u, v)).dot(nb)
            };
            let (left, right) = (height(reach), height(-reach));
            left * right > 0.0 && left.abs().min(right.abs()) > 1e-9 * self.size
        })
    }

    /// A curve that closes but for a gap where it touches an edge of one of the faces from
    /// within (a round hole's rim against a boss's, tangent inside it): within the tolerance
    /// of the edge its points were not told to be on the face. They are.
    fn closed_at_a_touch(&self, mut c: ssi::SsiCurve, fa: &Face, fb: &Face) -> ssi::SsiCurve {
        let n = c.points.len();
        if c.closed || c.singular || n < 8 {
            return c;
        }
        let (p, q) = (c.points[n - 1], c.points[0]);
        let length: f64 = c.points.windows(2).map(|w| (w[1] - w[0]).length()).sum();
        let gap = q - p;
        if gap.length() > 0.05 * length || gap.length() < self.tol {
            return c;
        }
        // (running on straight across the gap)
        let (before, after) = (p - c.points[n - 2], c.points[1] - q);
        if unit(before).dot(unit(gap)) < 0.95 || unit(after).dot(unit(gap)) < 0.95 {
            return c;
        }
        let Some(m) = ssi::onto_both((p + q) * 0.5, &fa.surface, &fb.surface, self.tol) else {
            return c;
        };
        let touches = |e: &Arc<Edge>| {
            let t = param_on(e, m);
            !e.is_degenerate()
                && [p, m, q]
                    .iter()
                    .all(|x| (e.curve.point(param_on(e, *x)) - *x).length() < 20.0 * self.tol)
                && unit(e.curve.tangent(t)).cross(unit(gap)).length() < 0.05
        };
        let mut edges = fa.loops.iter().chain(&fb.loops).flat_map(|l| &l.coedges);
        if !edges.any(|ce| touches(&ce.edge)) {
            return c;
        }
        for x in [m, q] {
            let a = fa.surface.inverse(x, c.uv_a.last().copied());
            let b = fb.surface.inverse(x, c.uv_b.last().copied());
            c.points.push(x);
            c.uv_a.push(a);
            c.uv_b.push(b);
        }
        c.closed = true;
        c
    }

    /// Every vertex put on every edge that passes through it: a cut that ends where edges of
    /// both solids meet (tangent to each other, say) has its vertex on one of them only.
    fn complete_splits(&mut self) -> Result<(), Exact> {
        let merge = 20.0 * self.tol;
        for part in self.parts {
            for e in part.edges() {
                if e.is_degenerate() {
                    continue;
                }
                let (lo, hi) = e.extent();
                let (ta, tb) = e.range();
                let mut found = Vec::new();
                for (v, p) in self.vertices.iter().enumerate() {
                    if p.x < lo.x - merge
                        || p.y < lo.y - merge
                        || p.z < lo.z - merge
                        || p.x > hi.x + merge
                        || p.y > hi.y + merge
                        || p.z > hi.z + merge
                        || (*p - e.start).length() < merge
                        || (*p - e.end).length() < merge
                    {
                        continue;
                    }
                    let t = param_on(&e, *p);
                    if t != ta && t != tb && (e.curve.point(t) - *p).length() < merge {
                        found.push((t, v));
                    }
                }
                for (t, v) in found {
                    self.split(&e, t, v)?;
                }
            }
        }
        Ok(())
    }

    /// The cuts between the faces `i` of the first solid and `j` of the second, of the
    /// curves they meet in.
    fn cut_pair(&mut self, i: usize, j: usize, curves: Vec<ssi::SsiCurve>) -> Result<(), Exact> {
        let parts = self.parts;
        let (fa, fb) = (&parts[0].faces[i], &parts[1].faces[j]);
        if curves.is_empty() {
            return Ok(());
        }
        // an edge of one of the faces that lies on the other's surface is where the two
        // surfaces meet: a curve along it is that edge (taken as such)
        let along: Vec<Arc<Edge>> = self
            .lying
            .iter()
            .filter(|(k, e, f)| {
                let (own, other) = if *k == 0 { (fa, j) } else { (fb, i) };
                *f == other
                    && own
                        .loops
                        .iter()
                        .flat_map(|l| &l.coedges)
                        .any(|ce| Arc::ptr_eq(&ce.edge, e))
            })
            .map(|(_, e, _)| e.clone())
            .collect();
        let curves: Vec<ssi::SsiCurve> = curves
            .into_iter()
            .filter(|c| !self.only_touch(c, fa, fb))
            .filter(|c| {
                !along.iter().any(|e| {
                    c.points
                        .iter()
                        .all(|p| (e.curve.point(param_on(e, *p)) - *p).length() < 20.0 * self.tol)
                })
            })
            .collect();
        let curves: Vec<ssi::SsiCurve> = curves
            .into_iter()
            .map(|c| self.closed_at_a_touch(c, fa, fb))
            .collect();
        if curves.is_empty() {
            return Ok(());
        }
        let seams = [Self::seams(fa)?, Self::seams(fb)?];
        // edges of the faces the other surface touches along a stretch (below)
        let mut touching: Vec<(usize, Arc<Edge>, usize)> = Vec::new();
        let near = 4.0 * self.tol;
        let mut crossed = self.crossings(&curves, [fa, fb]);
        if std::env::var_os("NURBIX_EXACT_CURVES").is_some() {
            for (c, x) in curves.iter().zip(&crossed) {
                let n = c.points.len();
                eprintln!(
                    "curve of faces {i}/{j}: {n} points {:?} .. {:?} .. {:?} closed {} crossed {}",
                    c.points[0],
                    c.points[n / 2],
                    c.points[n - 1],
                    c.closed,
                    x.len()
                );
            }
        }
        for (ci, c) in curves.into_iter().enumerate() {
            let n = c.points.len();
            // vertices along the curve: (place among its points, vertex)
            let mut marks: Vec<(f64, usize)> = std::mem::take(&mut crossed[ci]);
            for (k, list) in seams.iter().enumerate() {
                let uv = if k == 0 { &c.uv_a } else { &c.uv_b };
                let other = if k == 0 { &fb.surface } else { &fa.surface };
                for (e, axis, value, per) in list {
                    let g = |q: (f64, f64)| ((if *axis == 0 { q.0 } else { q.1 }) - value) / per;
                    for w in 0..n - 1 {
                        let (g0, g1) = (g(uv[w]), g(uv[w + 1]));
                        if g0.floor() == g1.floor() {
                            continue;
                        }
                        let line = g0.max(g1).floor();
                        let lam = ((line - g0) / (g1 - g0)).clamp(0.0, 1.0);
                        let guess = c.points[w] + (c.points[w + 1] - c.points[w]) * lam;
                        let v = self.vertex_on(e, guess, other)?;
                        marks.push((w as f64 + 0.5, v));
                    }
                }
            }
            // where the curve runs on along an edge lying on the other face and then leaves it
            // (the edge ends on the line, the faces go on crossing): a vertex at the edge's
            // end, the stretch along the edge dropped below (that edge is the cut there, as a
            // piece of it: two cuts on one line would overlap)
            let lies = 20.0 * self.tol;
            let on_edge =
                |e: &Arc<Edge>, p: Vec3| (e.curve.point(param_on(e, p)) - p).length() < lies;
            for e in &along {
                for w in 0..n - 1 {
                    let (a0, a1) = (on_edge(e, c.points[w]), on_edge(e, c.points[w + 1]));
                    if a0 == a1 {
                        continue;
                    }
                    // the end of the edge between the two points (none: the curve only
                    // touches the edge there, crossing it)
                    let (pa, pb) = (c.points[w], c.points[w + 1]);
                    let off_chord = |q: Vec3| {
                        let t = ((q - pa).dot(pb - pa) / (pb - pa).dot(pb - pa).max(1e-300))
                            .clamp(0.0, 1.0);
                        (pa + (pb - pa) * t - q).length()
                    };
                    let Some(end) = [e.start, e.end]
                        .into_iter()
                        .filter(|q| off_chord(*q) < lies)
                        .min_by(|x, y| off_chord(*x).total_cmp(&off_chord(*y)))
                    else {
                        continue;
                    };
                    let v = self.vertex_at(end);
                    marks.push((w as f64 + 0.5, v));
                }
            }
            // where it only comes up to an edge of one of the faces and turns away again (tangent
            // to it there): a vertex on both, or the two would run through each other as soon
            // as they are drawn
            let mut grazed: Vec<(f64, usize)> = Vec::new();
            for e in fa
                .loops
                .iter()
                .chain(&fb.loops)
                .flat_map(|l| &l.coedges)
                .map(|ce| &ce.edge)
            {
                if e.is_degenerate() || along.iter().any(|a| Arc::ptr_eq(a, e)) {
                    continue;
                }
                let off = |p: Vec3| (e.curve.point(param_on(e, p)) - p).length();
                let far: Vec<f64> = c.points.iter().map(|p| off(*p)).collect();
                for w in 1..n - 1 {
                    if !(far[w] <= far[w - 1] && far[w] <= far[w + 1])
                        || far[w] > 0.25 * (c.points[w + 1] - c.points[w - 1]).length()
                    {
                        continue;
                    }
                    // the nearest point of the two chords there
                    let (p0, p1, p2) = (c.points[w - 1], c.points[w], c.points[w + 1]);
                    let (mut lo, mut hi) = (-1.0f64, 1.0f64);
                    let on_chords = |t: f64| {
                        if t < 0.0 {
                            p1 + (p0 - p1) * -t
                        } else {
                            p1 + (p2 - p1) * t
                        }
                    };
                    for _ in 0..40 {
                        let (x, y) = (lo + (hi - lo) / 3.0, hi - (hi - lo) / 3.0);
                        if off(on_chords(x)) < off(on_chords(y)) {
                            hi = y;
                        } else {
                            lo = x;
                        }
                    }
                    let t = 0.5 * (lo + hi);
                    let p = on_chords(t);
                    // (on the edge itself: where it comes nearest the other surface, its own
                    // face's being the other one where the edge lies on that)
                    let height = |s: f64| {
                        let q = e.curve.point(s);
                        [fa, fb]
                            .iter()
                            .map(|f| {
                                let (u, v) = f.surface.inverse(q, None);
                                (f.surface.point(u, v) - q).length()
                            })
                            .fold(0.0, f64::max)
                    };
                    let (s0, s1) = (param_on(e, p0), param_on(e, p2));
                    let foot = param_on(e, p);
                    let (mut lo, mut hi) = (s0.min(s1), s0.max(s1));
                    if !(lo..=hi).contains(&foot)
                        || hi - lo > 0.5 * (e.range().1 - e.range().0).abs()
                    {
                        continue;
                    }
                    for _ in 0..60 {
                        let (x, y) = (lo + (hi - lo) / 3.0, hi - (hi - lo) / 3.0);
                        if height(x) < height(y) {
                            hi = y;
                        } else {
                            lo = x;
                        }
                    }
                    let foot = 0.5 * (lo + hi);
                    let q = e.curve.point(foot);
                    let at = w as f64 + t;
                    // (within reach, off the curve's ends and the edge's, not marked already)
                    let clear = |r: Vec3| (r - q).length() > 50.0 * self.tol;
                    let side_by_side =
                        unit(p2 - p0).cross(unit(e.curve.tangent(foot))).length() < 0.1;
                    // (and parts from it again soon: along a stretch where they are one as far as
                    // the tolerance goes, any place would do as well, and none does good)
                    let parts = {
                        let (ta, tb) = e.range();
                        let speed = e.curve.tangent(foot).length().max(1e-300);
                        let step = 0.03 * self.size / speed;
                        [foot - step, foot + step].iter().all(|s| {
                            *s > ta.min(tb) && *s < ta.max(tb) && height(*s) > 10.0 * self.tol
                        })
                    };
                    if side_by_side
                        && parts
                        && height(foot) < 4.0 * self.tol
                        && clear(e.start)
                        && clear(e.end)
                        && (c.closed || (clear(c.points[0]) && clear(c.points[n - 1])))
                        && marks
                            .iter()
                            .chain(&grazed)
                            .all(|m| clear(self.vertices[m.1]))
                    {
                        let v = self.vertex_at(q);
                        self.split(e, foot, v)?;
                        grazed.push((at, v));
                    }
                }
            }
            marks.extend(grazed);
            marks.sort_by(|x, y| x.0.total_cmp(&y.0));
            // (one vertex found twice at one place, as a seam's and as a crossing of two curves)
            marks.dedup_by(|x, y| x.1 == y.1 && (x.0 - y.0).abs() <= 1.0);
            if c.closed && marks.len() > 1 {
                let (first, last) = (marks[0], marks[marks.len() - 1]);
                if first.1 == last.1 && first.0 + (n - 1) as f64 - last.0 <= 1.0 {
                    marks.pop();
                }
            }
            if !c.closed {
                // (where the curve comes past `q` nearer than the edges are told apart: there,
                // else at `end` of it)
                let place_of = |q: Vec3, end: f64| {
                    let near = (0..n - 1).filter_map(|w| {
                        let d = c.points[w + 1] - c.points[w];
                        let t = ((q - c.points[w]).dot(d) / d.dot(d).max(1e-300)).clamp(0.0, 1.0);
                        let off = (c.points[w] + d * t - q).length();
                        (off < lies).then_some((off, w as f64 + t))
                    });
                    near.min_by(|x, y| x.0.total_cmp(&y.0)).map_or(end, |x| x.1)
                };
                // each end lies on an edge of one of the two faces
                let mut ends = [(0.0, 0usize), ((n - 1) as f64, 0)];
                for (slot, p) in [c.points[0], c.points[n - 1]].into_iter().enumerate() {
                    // at a vertex there already (where an edge of one solid meets an edge
                    // of the other, another cut's end): that vertex
                    let reach = 50.0 * self.tol;
                    let known = self
                        .vertices
                        .iter()
                        .enumerate()
                        .map(|(v, q)| ((*q - p).length(), v))
                        .filter(|(d, _)| *d < reach)
                        .min_by(|x, y| x.0.total_cmp(&y.0));
                    if let Some((_, v)) = known {
                        ends[slot].1 = v;
                        continue;
                    }
                    // else where the nearest edge passes through the other face's surface
                    // (the next nearest where that one only touches it)
                    let mut near: Vec<(f64, Arc<Edge>, usize)> = Vec::new();
                    for (k, f) in [fa, fb].into_iter().enumerate() {
                        for ce in f.loops.iter().flat_map(|l| &l.coedges) {
                            if ce.edge.is_degenerate()
                                || near.iter().any(|x| Arc::ptr_eq(&x.1, &ce.edge))
                            {
                                continue;
                            }
                            let d = (ce.edge.curve.point(param_on(&ce.edge, p)) - p).length();
                            near.push((d, ce.edge.clone(), k));
                        }
                    }
                    near.sort_by(|x, y| x.0.total_cmp(&y.0));
                    let Some(least) = near.first().map(|x| x.0) else {
                        return Err(Exact::Unfit("a cut's end is not on an edge"));
                    };
                    let mut found = Err(Exact::Unfit("a cut's end is not on an edge"));
                    for (d, e, k) in &near {
                        if *d > least + reach {
                            break;
                        }
                        let other = if *k == 0 { &fb.surface } else { &fa.surface };
                        if let Some(corner) = self.runs_to_a_corner(e, p, other) {
                            ends[slot] = (place_of(corner, ends[slot].0), self.vertex_at(corner));
                            found = Ok(ends[slot].1);
                            break;
                        }
                        found = self.vertex_on(e, p, other);
                        if found.is_ok() {
                            break;
                        }
                    }
                    // (or where the surfaces touch, with other branches of the curve meeting
                    // it there)
                    if found.is_err() && c.singular {
                        found = Ok(self.vertex_at(p));
                    }
                    // (or at a cone's tip, which lies on the other surface: the curve comes in
                    // on one side of the cone and goes on down another)
                    if let (Err(_), Some(tip)) = (&found, cone_tip(p, [fa, fb], reach)) {
                        found = Ok(self.vertex_at(tip));
                    }
                    ends[slot].1 = found?;
                }
                // (one that goes out along an edge from the corner the edge ends in, and is told
                // apart from it nowhere: both its ends are that corner)
                if ends[0].1 == ends[1].1 {
                    let corner = self.vertices[ends[0].1];
                    let mut edges = [fa, fb].into_iter().flat_map(|f| &f.loops);
                    let beside = |e: &Edge| {
                        let ends = [e.start, e.end].into_iter();
                        let mut off = ends.map(|q| (q - corner).length());
                        !e.is_degenerate()
                            && off.any(|d| d < 20.0 * self.tol)
                            && c.points
                                .iter()
                                .all(|p| (e.curve.point(param_on(e, *p)) - *p).length() < self.tol)
                    };
                    if edges.any(|l| l.coedges.iter().any(|ce| beside(&ce.edge))) {
                        continue;
                    }
                }
                marks.retain(|m| m.0 > ends[0].0 && m.0 < ends[1].0);
                marks.insert(0, ends[0]);
                marks.push(ends[1]);
            }
            // the pieces between the vertices
            let mut pieces: Vec<(usize, usize, Vec<Vec3>)> = Vec::new();
            let between = |lo: f64, hi: f64| -> Vec<Vec3> {
                (0..n)
                    .filter(|k| (*k as f64) > lo && (*k as f64) < hi)
                    .map(|k| c.points[k])
                    .collect()
            };
            if c.closed && marks.is_empty() {
                self.vertices.push(c.points[0]);
                let v = self.vertices.len() - 1;
                pieces.push((v, v, c.points[1..n - 1].to_vec()));
            } else if c.closed {
                for k in 0..marks.len() {
                    let (from, to) = (marks[k], marks[(k + 1) % marks.len()]);
                    let inner = if k + 1 < marks.len() {
                        between(from.0, to.0)
                    } else {
                        // over the curve's own start (its last point is its first again)
                        let mut pts = between(from.0, (n - 1) as f64);
                        pts.extend(between(-1.0, to.0));
                        pts
                    };
                    pieces.push((from.1, to.1, inner));
                }
            } else {
                for w in marks.windows(2) {
                    pieces.push((w[0].1, w[1].1, between(w[0].0, w[1].0)));
                }
            }
            let mut queue: Vec<(usize, usize, Vec<Vec3>)> = Vec::new();
            for (from, to, inner) in pieces {
                let (pa, pb) = (self.vertices[from], self.vertices[to]);
                // whether the stretch runs along the edge `e`: its points and the middles
                // between them (between its two ends alone the middle of the chord tells, of an
                // arc it lies far off)
                let runs_along = |e: &Arc<Edge>| {
                    let mut last = pa;
                    inner.iter().chain([&pb]).all(|p| {
                        let mid = (last + *p) * 0.5;
                        last = *p;
                        on_edge(e, mid) && on_edge(e, *p)
                    }) && on_edge(e, pa)
                };
                // (a stretch between two vertices put on an edge of one of the faces, along
                // that edge: the other surface touches the edge's there, the curves meeting
                // tangent, with nothing between them. The edge's piece is the cut there, as
                // an edge lying on the other face; the stretch is not)
                let split_at = |k: usize, other: usize, e: &Arc<Edge>, v: usize| {
                    // (its ends too, but not where the other solid's face is tangent to one
                    // beside the edge: which side of the edge is in cannot be told there, of
                    // the cut beside it it can)
                    let p = self.vertices[v];
                    let ends = (p - e.start).length() < lies || (p - e.end).length() < lies;
                    let crosses = || {
                        let n = face_normal(&parts[1 - k].faces[other], p);
                        let beside = |g: &&Face| {
                            let mut all = g.loops.iter().flat_map(|l| &l.coedges);
                            all.any(|ce| Arc::ptr_eq(&ce.edge, e))
                        };
                        let mut faces = parts[k].faces.iter().filter(beside);
                        faces.all(|g| face_normal(g, p).cross(n).length() > 0.05)
                    };
                    (ends && crosses())
                        || self
                            .splits
                            .get(&Arc::as_ptr(e))
                            .is_some_and(|l| l.iter().any(|x| x.1 == v))
                };
                let edge_piece = (from != to)
                    .then(|| {
                        [(0usize, fa, j), (1, fb, i)]
                            .into_iter()
                            .find_map(|(k, f, other)| {
                                f.loops.iter().flat_map(|l| &l.coedges).find_map(|ce| {
                                    let e = &ce.edge;
                                    (!e.is_degenerate()
                                        && split_at(k, other, e, from)
                                        && split_at(k, other, e, to)
                                        && runs_along(e))
                                    .then(|| (k, e.clone(), other))
                                })
                            })
                    })
                    .flatten();
                if let Some(lying) = edge_piece {
                    touching.push(lying);
                    continue;
                }
                // (a stretch along an edge lying on the other face: that edge's piece is the
                // cut, not this)
                if from != to && along.iter().any(runs_along) {
                    continue;
                }
                // points near an end go: those nearer than the end was moved to its vertex too,
                // or the curve would turn back on itself to reach it (a hook at the end)
                let moved = |q: Vec3| {
                    c.points
                        .windows(2)
                        .map(|w| {
                            let d = w[1] - w[0];
                            let t = ((q - w[0]).dot(d) / d.dot(d).max(1e-300)).clamp(0.0, 1.0);
                            (w[0] + d * t - q).length()
                        })
                        .fold(f64::MAX, f64::min)
                };
                let away = |ra: f64, rb: f64| -> Vec<Vec3> {
                    inner
                        .iter()
                        .copied()
                        .filter(|p| (*p - pa).length() > ra && (*p - pb).length() > rb)
                        .collect()
                };
                let mut between = away(near.max(4.0 * moved(pa)), near.max(4.0 * moved(pb)));
                if 2 * between.len() < inner.len() {
                    between = away(near, near);
                }
                let mut pts = vec![pa];
                pts.extend(between);
                pts.push(pb);
                if from == to && pts.len() < 7 {
                    // (on an open curve, a stretch from a vertex back to it within reach of
                    // it: where the curve left an edge lying on the other face just at its
                    // end, the vertex put there and the curve's end are one; nothing between.
                    // Nor where it goes out along an edge that ends there and no further)
                    let reach = 50.0 * self.tol;
                    let beside = |e: &Arc<Edge>| {
                        let ends = [e.start, e.end].into_iter();
                        let mut ends = ends.map(|q| (q - pa).length());
                        !e.is_degenerate()
                            && ends.any(|d| d < 20.0 * self.tol)
                            && inner.iter().all(|p| on_edge(e, *p))
                    };
                    let mut edges = [fa, fb].into_iter().flat_map(|f| &f.loops);
                    if !c.closed
                        && (pts.iter().all(|p| (*p - pa).length() < reach)
                            || edges.any(|l| l.coedges.iter().any(|ce| beside(&ce.edge))))
                    {
                        continue;
                    }
                    if std::env::var_os("NURBIX_EXACT_DEBUG").is_some() {
                        eprintln!(
                            "exact: closed piece at {pa:?} of faces {i}/{j} too small: {} points, marks {marks:?}",
                            pts.len()
                        );
                    }
                    return Err(Exact::Unfit("a cut too small to follow"));
                }
                if from != to && (pa - pb).length() < near {
                    if std::env::var_os("NURBIX_EXACT_DEBUG").is_some() {
                        eprintln!(
                            "exact: piece {from}->{to} of faces {i}/{j} too small: {pa:?} {pb:?}, marks {marks:?}, curve {:?}..{:?}",
                            c.points[0], c.points[n - 1]
                        );
                    }
                    return Err(Exact::Unfit("a cut too small to follow"));
                }
                queue.push((from, to, pts));
            }
            while let Some((from, to, pts)) = queue.pop() {
                let (pa, pb) = (pts[0], pts[pts.len() - 1]);
                let (curve, range) = ssi::curve_through(
                    &pts,
                    from == to,
                    &fa.surface,
                    &fb.surface,
                    self.tol,
                    self.size,
                );
                if from == to && curve.period().is_none() {
                    // a closed edge on a curve that does not come round by itself counts
                    // as a point (a pole's edge): made two edges, with a vertex half way
                    let m = pts.len() / 2;
                    self.vertices.push(pts[m]);
                    let half = self.vertices.len() - 1;
                    queue.push((from, half, pts[..=m].to_vec()));
                    queue.push((half, to, pts[m..].to_vec()));
                    continue;
                }
                let tm = 0.5 * (range.0 + range.1);
                let (pm, t) = (curve.point(tm), unit(curve.tangent(tm)));
                self.cuts.push(Cut {
                    edge: Arc::new(Edge::spanning(curve, pa, pb, range.0, range.1)),
                    from,
                    to,
                    on: [vec![i], vec![j]],
                    mid: pm,
                    dir: t,
                    shape: [
                        self.shape(0, &[i], None, pm, t)?,
                        self.shape(1, &[j], None, pm, t)?,
                    ],
                });
            }
        }
        for (k, e, f) in touching {
            if !self
                .lying
                .iter()
                .any(|(k2, e2, f2)| *k2 == k && Arc::ptr_eq(e2, &e) && *f2 == f)
            {
                self.lying.push((k, e, f));
            }
        }
        Ok(())
    }

    /// The solids' edges in pieces between the vertices put on them (an edge without any:
    /// itself), and the cuts that are pieces of them: a piece of an edge of one solid that
    /// runs inside a face of the other, or along an edge of it.
    fn subs(&mut self) -> Result<HashMap<Key, Vec<Sub>>, Exact> {
        let mut out: HashMap<Key, Vec<Sub>> = HashMap::new();
        for part in self.parts {
            for e in part.edges() {
                let key = Arc::as_ptr(&e);
                let whole = || {
                    vec![Sub {
                        edge: e.clone(),
                        rev: false,
                        from: None,
                        to: None,
                        a: e.start,
                        b: e.end,
                        cut: None,
                    }]
                };
                let Some(list) = self.splits.get(&key).filter(|l| !l.is_empty()) else {
                    out.insert(key, whole());
                    continue;
                };
                let (ta, tb) = e.range();
                let mut list = list.clone();
                list.sort_by(|x, y| ((x.0 - ta) / (tb - ta)).total_cmp(&((y.0 - ta) / (tb - ta))));
                let mut stops: Vec<(f64, Vec3, Option<usize>)> = vec![(ta, e.start, None)];
                stops.extend(list.iter().map(|(t, v)| (*t, self.vertices[*v], Some(*v))));
                stops.push((tb, e.end, None));
                // (a piece of a polyline: its points between the two ends)
                let piece = |t0: f64, p0: Vec3, t1: f64, p1: Vec3| -> Edge {
                    let crate::geom::Curve::Polyline(pts) = &e.curve else {
                        return Edge::spanning(e.curve.clone(), p0, p1, t0, t1).like(&e);
                    };
                    let (lo, hi) = (t0.min(t1), t0.max(t1));
                    let mut inner: Vec<Vec3> = (0..pts.len())
                        .filter(|i| (*i as f64) > lo + 1e-9 && (*i as f64) < hi - 1e-9)
                        .map(|i| pts[i])
                        .collect();
                    if t1 < t0 {
                        inner.reverse();
                    }
                    let mut all = vec![p0];
                    for q in inner.into_iter().chain([p1]) {
                        if (q - all[all.len() - 1]).length() > 1e-12 * self.size {
                            all.push(q);
                        }
                    }
                    if all.len() < 2 {
                        all.push(p1);
                    }
                    Edge::new(crate::geom::Curve::Polyline(Arc::new(all)), p0, p1, true).like(&e)
                };
                let subs = stops
                    .windows(2)
                    .map(|w| Sub {
                        edge: Arc::new(piece(w[0].0, w[0].1, w[1].0, w[1].1)),
                        rev: false,
                        from: w[0].2,
                        to: w[1].2,
                        a: w[0].1,
                        b: w[1].1,
                        cut: None,
                    })
                    .collect();
                out.insert(key, subs);
            }
        }
        // the pieces that lie on the other solid
        let parts = self.parts;
        let merge = 20.0 * self.tol;
        let mut outlines: HashMap<(usize, usize), (Option<Face>, Option<Outline>)> = HashMap::new();
        for (k, e, fi) in self.lying.clone() {
            let face = &parts[1 - k].faces[fi];
            let key = Arc::as_ptr(&e);
            let count = out[&key].len();
            for piece in 0..count {
                let sub = out[&key][piece].clone();
                if sub.cut.is_some() {
                    continue;
                }
                let (ta, tb) = sub.edge.range();
                let tm = 0.5 * (ta + tb);
                let (mid, dir) = (
                    sub.edge.curve.point(tm),
                    unit(sub.edge.curve.tangent(tm)) * if tb >= ta { 1.0 } else { -1.0 },
                );
                // along an edge of the face: that edge's piece between the same ends
                let mut twin: Option<(Key, usize, bool)> = None;
                'edges: for ce in face.loops.iter().flat_map(|l| &l.coedges) {
                    let other = Arc::as_ptr(&ce.edge);
                    for (q, s) in out[&other].iter().enumerate() {
                        let with = (s.a - sub.a).length() < merge && (s.b - sub.b).length() < merge;
                        let against =
                            (s.a - sub.b).length() < merge && (s.b - sub.a).length() < merge;
                        if !(with || against) || s.edge.is_degenerate() {
                            continue;
                        }
                        let near = s.edge.curve.point(param_on(&s.edge, mid));
                        if (near - mid).length() > self.on {
                            continue;
                        }
                        // (a piece that ends where it starts: by its direction)
                        let rev = if with && against {
                            let (sa, sb) = s.edge.range();
                            let t = s.edge.curve.tangent(param_on(&s.edge, mid))
                                * if sb >= sa { 1.0 } else { -1.0 };
                            t.dot(dir) < 0.0
                        } else {
                            against
                        };
                        twin = Some((other, q, rev));
                        break 'edges;
                    }
                }
                let c = self.cuts.len();
                if let Some((other, q, rev)) = twin {
                    if out[&other][q].cut.is_some() {
                        continue;
                    }
                    // one edge for both: the first solid's piece
                    let (first, second) = if k == 0 {
                        ((key, piece), (other, q))
                    } else {
                        ((other, q), (key, piece))
                    };
                    let kept = out[&first.0][first.1].clone();
                    let (ka, kb) = kept.edge.range();
                    let km = 0.5 * (ka + kb);
                    let (mid, dir) = (
                        kept.edge.curve.point(km),
                        unit(kept.edge.curve.tangent(km)) * if kb >= ka { 1.0 } else { -1.0 },
                    );
                    let faces = |k: usize, key: Key| -> Vec<usize> {
                        self.uses[k]
                            .get(&key)
                            .map(|u| u.iter().map(|x| x.0).collect())
                            .unwrap_or_default()
                    };
                    let cut = Cut {
                        edge: kept.edge.clone(),
                        from: 0,
                        to: 0,
                        on: [faces(0, first.0), faces(1, second.0)],
                        mid,
                        dir,
                        shape: [
                            self.shape(0, &[], Some((first.0, false)), mid, dir)?,
                            match parts[1].is_wire() {
                                true => beside(face, mid, if rev { dir * -1.0 } else { dir }),
                                false => self.shape(1, &[], Some((second.0, rev)), mid, dir)?,
                            },
                        ],
                    };
                    self.cuts.push(cut);
                    out.get_mut(&first.0).unwrap()[first.1].cut = Some(c);
                    let s = &mut out.get_mut(&second.0).unwrap()[second.1];
                    s.edge = kept.edge;
                    s.rev = rev;
                    s.cut = Some(c);
                    continue;
                }
                // (a piece off the face's surface: of an edge that lies on it only in part,
                // where the surface touches it)
                let (u, v) = face.surface.inverse(mid, None);
                if (face.surface.point(u, v) - mid).length() > merge {
                    continue;
                }
                // inside the face: the face is cut along it
                let (placed, outline) = outlines.entry((1 - k, fi)).or_insert_with(|| {
                    let placed = crate::tess::well_placed(face);
                    let o = crate::tess::face_outline(
                        placed.as_ref().unwrap_or(face),
                        (1e-4 * self.size).max(self.tol),
                    );
                    (placed, o)
                });
                let inside = match outline {
                    Some(o) => {
                        crate::tess::outline_contains(placed.as_ref().unwrap_or(face), o, mid)
                    }
                    None => return Err(Exact::Unfit("a face that cannot be laid out")),
                };
                if !inside {
                    continue;
                }
                let from = match sub.from {
                    Some(v) => v,
                    None => self.vertex_at(sub.a),
                };
                let to = match sub.to {
                    Some(v) => v,
                    None => self.vertex_at(sub.b),
                };
                let own: Vec<usize> = self.uses[k]
                    .get(&key)
                    .map(|u| u.iter().map(|x| x.0).collect())
                    .unwrap_or_default();
                let mut on = [vec![fi], vec![fi]];
                on[k] = own;
                let (own_shape, face_shape) = (
                    match parts[k].is_wire() {
                        true => beside(face, mid, dir),
                        false => self.shape(k, &[], Some((key, false)), mid, dir)?,
                    },
                    self.shape(1 - k, &[fi], None, mid, dir)?,
                );
                let shape = if k == 0 {
                    [own_shape, face_shape]
                } else {
                    [face_shape, own_shape]
                };
                self.cuts.push(Cut {
                    edge: sub.edge.clone(),
                    from,
                    to,
                    on,
                    mid,
                    dir,
                    shape,
                });
                out.get_mut(&key).unwrap()[piece].cut = Some(c);
            }
        }
        Ok(out)
    }
}

#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug)]
enum Node {
    /// A corner of the face as it was (each its own).
    Corner(usize),
    /// A vertex put where the solids cross.
    Vertex(usize),
}

/// An edge of a face walked one way.
struct Half {
    edge: Arc<Edge>,
    fwd: bool,
    from: Node,
    to: Node,
    cut: Option<usize>,
}

impl Half {
    /// The direction from its start (`end`: from its end, back along it) to the point of it
    /// about `reach` away, and how far that is. Not the tangent: edges that leave a vertex
    /// tangent to each other part by their bending, and are told apart a little way along, all
    /// of them as far along (a long edge's chord turns further than a short one's).
    fn arm(&self, end: bool, reach: f64) -> (Vec3, f64) {
        let (ta, tb) = self.edge.range();
        let c = &self.edge.curve;
        let (from, to) = if end == self.fwd { (tb, ta) } else { (ta, tb) };
        let p = c.point(from);
        let mut step = 1e-3;
        let mut d = c.point(from + (to - from) * step) - p;
        for _ in 0..6 {
            let l = d.length();
            if l <= 0.0 || (l - reach).abs() <= 1e-3 * reach {
                break;
            }
            // (not past half way: a closed edge comes back)
            step = (step * (reach / l).clamp(0.1, 10.0)).min(0.5);
            d = c.point(from + (to - from) * step) - p;
        }
        if d.length() > 0.0 {
            return (unit(d), d.length());
        }
        let (ts, te) = self.edge.end_tangents();
        (if end == self.fwd { te * -1.0 } else { ts }, 0.0)
    }

    /// About how long it is.
    fn length(&self) -> f64 {
        let (ta, tb) = self.edge.range();
        let at = |k: usize| self.edge.curve.point(ta + (tb - ta) * k as f64 / 8.0);
        (0..8).map(|k| (at(k + 1) - at(k)).length()).sum()
    }

    fn end(&self) -> Vec3 {
        if self.fwd {
            self.edge.end
        } else {
            self.edge.start
        }
    }
}

/// A closed walk round a piece of a face: its boundary on one side.
struct Ring {
    coedges: Vec<CoEdge>,
    /// The side of the other solid the piece lies on, where a cut on it tells.
    inside: Option<Side>,
    /// The pieces of the solid's own edges on it.
    own: Vec<Key>,
    /// Points of it on the solid's own edges, a few of each of the first ones.
    samples: Vec<Vec3>,
}

/// The rings of the face `f` (face `index` of solid `k`) once cut.
fn rings(
    work: &Work,
    subs: &HashMap<Key, Vec<Sub>>,
    k: usize,
    index: usize,
    cuts: &[usize],
) -> Result<Vec<Ring>, Exact> {
    let f = &work.parts[k].faces[index];
    let mut halves: Vec<Half> = Vec::new();
    let mut corner = 0;
    for l in &f.loops {
        let n = l.coedges.len();
        for (ci, ce) in l.coedges.iter().enumerate() {
            let (start, end) = (
                Node::Corner(corner + ci),
                Node::Corner(corner + (ci + 1) % n),
            );
            // (a corner where a vertex was put: that vertex, so that cuts ending there
            // are met)
            let corner_of = |p: Vec3, own: Node| work.vertex_near(p).map_or(own, Node::Vertex);
            let (first, last) = if ce.forward {
                (ce.edge.start, ce.edge.end)
            } else {
                (ce.edge.end, ce.edge.start)
            };
            let (start, end) = (corner_of(first, start), corner_of(last, end));
            let list = subs
                .get(&Arc::as_ptr(&ce.edge))
                .ok_or(Exact::Unfit("an edge that leads nowhere"))?;
            let pieces: Vec<Sub> = if ce.forward {
                list.clone()
            } else {
                list.iter()
                    .rev()
                    .map(|s| Sub {
                        from: s.to,
                        to: s.from,
                        ..s.clone()
                    })
                    .collect()
            };
            for s in pieces {
                halves.push(Half {
                    fwd: ce.forward != s.rev,
                    from: s.from.map_or(start, Node::Vertex),
                    to: s.to.map_or(end, Node::Vertex),
                    cut: s.cut,
                    edge: s.edge,
                });
            }
        }
        corner += n;
    }
    for &c in cuts {
        let cut = &work.cuts[c];
        for fwd in [true, false] {
            let (from, to) = if fwd {
                (cut.from, cut.to)
            } else {
                (cut.to, cut.from)
            };
            halves.push(Half {
                edge: cut.edge.clone(),
                fwd,
                from: Node::Vertex(from),
                to: Node::Vertex(to),
                cut: Some(c),
            });
        }
    }
    let mut leaving: HashMap<Node, Vec<usize>> = HashMap::new();
    for (h, half) in halves.iter().enumerate() {
        leaving.entry(half.from).or_default().push(h);
    }
    // the edge after `h` round its piece: of those leaving its end, the first one round
    // the face's normal from the way back along `h` (clockwise seen from outside: the
    // piece is on the left)
    let next = |h: usize| -> Result<usize, Exact> {
        let half = &halves[h];
        let outs = leaving
            .get(&half.to)
            .ok_or(Exact::Unfit("an edge that leads nowhere"))?;
        if outs.len() == 1 {
            return Ok(outs[0]);
        }
        // (a little back along it, where it reaches a tip)
        let (ta, tb) = half.edge.range();
        let back = if half.fwd { 0.9 } else { 0.1 };
        let from = half.edge.curve.point(ta + (tb - ta) * back);
        let n = normal_at_corner(f, half.end(), from, work.on);
        let flat = |v: Vec3| unit(v - n * v.dot(n));
        // edges that leave tangent to each other (a round's cutter meets the faces it rolls on
        // so) are told apart by where they have got to a little further along: a chord of a
        // thousandth of the shortest edge first, then longer ones until they part by more than the
        // tolerance (closer, a curve fitted through a cut may lie to either side of the true
        // one: a cut leaving tangent to a face's edge seemed to start out of the face); where
        // none parts them so far, the one that parts them furthest
        let parted = 2.0 * work.tol;
        let mut furthest: Option<(f64, usize)> = None;
        let of_outs = (outs.iter().map(|c| halves[*c].length())).fold(f64::MAX, f64::min);
        let least = half.length().min(of_outs);
        // (a short edge that arrives does not keep the ones that leave from being told apart
        // further out: a round's cut 0.1 long beside one of 5)
        let near = [1e-3, 1e-2, 5e-2, 0.2].map(|a| a * least);
        let far = [1e-2, 5e-2, 0.2].map(|a| a * of_outs);
        let further = far.into_iter().filter(|a| *a > near[3]);
        'along: for along in near.into_iter().chain(further) {
            let (back, back_length) = half.arm(true, along);
            let back = flat(back);
            let mut best: Option<(f64, usize)> = None;
            let mut second = f64::MAX;
            // whether every edge here is that far from the others, and from the way back
            let mut apart = true;
            let mut shortest = f64::MAX;
            for &c in outs {
                let other = &halves[c];
                // (the same edge the other way: the way back, taken only when there is no other)
                let twin = Arc::ptr_eq(&other.edge, &half.edge) && other.fwd != half.fwd;
                let angle = if twin {
                    TAU
                } else {
                    let (d, length) = other.arm(false, along);
                    let d = flat(d);
                    let a = (-(back.cross(d).dot(n)).atan2(back.dot(d))).rem_euclid(TAU);
                    if !(1e-6..=TAU - 1e-6).contains(&a) {
                        continue 'along;
                    }
                    shortest = shortest.min(length);
                    // (turning right back: as far from the way back as its angle to it)
                    apart &= a.min(TAU - a).min(1.0) * length.min(back_length) >= parted;
                    a
                };
                match best {
                    Some((b, _)) if angle >= b => second = second.min(angle),
                    _ => {
                        second = second.min(best.map_or(f64::MAX, |b| b.0));
                        best = Some((angle, c));
                    }
                }
            }
            let (angle, c) = best.ok_or(Exact::Unfit("an edge that leads nowhere"))?;
            if second - angle >= 1e-6 {
                // how far apart the chords' ends are across: the gap in angle times the
                // shorter chord (the nearest other edge's, which is that far at the least)
                let gap = (second - angle).min(1.0) * shortest;
                if apart && gap >= parted {
                    return Ok(c);
                }
                if furthest.is_none_or(|f| gap > f.0) {
                    furthest = Some((gap, c));
                }
            }
        }
        if let Some((_, c)) = furthest {
            return Ok(c);
        }
        if std::env::var_os("NURBIX_EXACT_DEBUG").is_some() {
            eprintln!(
                "exact: edges leave {:?} together (solid {k}, face {index}):",
                half.end()
            );
            let (d, p) = half.arm(true, 1e-2 * least);
            eprintln!(
                "  arriving {:?} {:?}..{:?} chord end dir {d:?} ({p:?}) cut {:?}",
                std::mem::discriminant(&half.edge.curve),
                half.edge.start,
                half.edge.end,
                half.cut
            );
            for &c in outs {
                let o = &halves[c];
                let (d, p) = o.arm(false, 1e-2 * least);
                eprintln!(
                    "    {:?} {:?}..{:?} chord {p:?} dir {d:?} cut {:?} twin {}",
                    std::mem::discriminant(&o.edge.curve),
                    o.edge.start,
                    o.edge.end,
                    o.cut,
                    Arc::ptr_eq(&o.edge, &half.edge)
                );
            }
        }
        Err(Exact::Unfit("edges leave a vertex together"))
    };
    let mut seen = vec![false; halves.len()];
    let mut out = Vec::new();
    for start in 0..halves.len() {
        if seen[start] {
            continue;
        }
        let mut ring = Ring {
            coedges: Vec::new(),
            inside: None,
            own: Vec::new(),
            samples: Vec::new(),
        };
        let mut h = start;
        loop {
            if seen[h] {
                if std::env::var_os("NURBIX_EXACT_DEBUG").is_some() {
                    eprintln!("exact: a walk round face {index} of solid {k} does not close:");
                    for ce in &ring.coedges {
                        let (a, b) = if ce.forward {
                            (ce.edge.start, ce.edge.end)
                        } else {
                            (ce.edge.end, ce.edge.start)
                        };
                        eprintln!("    {a:?} -> {b:?}");
                    }
                    eprintln!("    then {:?} (taken before)", halves[h].end());
                    for (x, hx) in halves.iter().enumerate() {
                        eprintln!(
                            "    half {x}: {:?} -> {:?} cut {:?} fwd {}",
                            hx.from, hx.to, hx.cut, hx.fwd
                        );
                    }
                }
                return Err(Exact::Unfit("a walk round a face that does not close"));
            }
            seen[h] = true;
            let half = &halves[h];
            ring.coedges.push(CoEdge {
                edge: half.edge.clone(),
                forward: half.fwd,
            });
            match half.cut {
                Some(c) => {
                    let inside = work.side(k, f, c, half.fwd)?;
                    if ring.inside.is_some_and(|i| i != inside) {
                        if std::env::var_os("NURBIX_EXACT_DEBUG").is_some() {
                            eprintln!("exact: a ring of face {index} of solid {k} on both sides ({:?} then {inside:?})", ring.inside);
                            for ce in &ring.coedges {
                                let (a, b) = if ce.forward {
                                    (ce.edge.start, ce.edge.end)
                                } else {
                                    (ce.edge.end, ce.edge.start)
                                };
                                let own = ring.own.contains(&Arc::as_ptr(&ce.edge));
                                eprintln!("    {a:?} -> {b:?} {}", if own { "own" } else { "cut" });
                            }
                            eprintln!("    then cut {c} {:?} -> {:?}", half.from, half.to);
                        }
                        return Err(Exact::Unfit("a piece on both sides of the other solid"));
                    }
                    ring.inside = Some(inside);
                }
                None => {
                    ring.own.push(Arc::as_ptr(&half.edge));
                    if ring.samples.len() < 9 && !half.edge.is_degenerate() {
                        let (ta, tb) = half.edge.range();
                        let at = |k: f64| half.edge.curve.point(ta + k * (tb - ta));
                        ring.samples.extend([0.5, 0.23, 0.81].map(at));
                    }
                }
            }
            h = next(h)?;
            if h == start {
                break;
            }
        }
        out.push(ring);
    }
    Ok(out)
}

/// Rings on a sphere (or a torus that runs through its axis) that bound pieces with nothing in common, sorted into those that may share
/// one; `None` where all may.
///
/// Two rings about one pole bound a band or a cap each, by the ways they run. Laid out together
/// they always make the band: so each is laid out alone here, and two share a piece only where
/// each lies on the other's.
fn caps_apart(f: &Face, rings: &[Vec<CoEdge>], size: f64) -> Option<Vec<Vec<usize>>> {
    let closed = match &f.surface {
        Surface::Sphere { .. } => true,
        Surface::Torus { major, minor, .. } => minor > major,
        _ => false,
    };
    if !closed {
        return None;
    }
    let alone: Vec<_> = (rings.iter())
        .map(|ring| {
            let coedges = ring.clone();
            let face = Face {
                surface: f.surface.clone(),
                same_sense: f.same_sense,
                loops: vec![Loop { coedges }],
            };
            let face = crate::tess::well_placed(&face).unwrap_or(face);
            let outline = crate::tess::face_outline(&face, 1e-4 * size)?;
            Some((face, outline))
        })
        .collect::<Option<_>>()?;
    // (by most of its points: rings may touch)
    let on = |a: usize, b: usize| {
        let points = rings[b].iter().flat_map(|ce| {
            let (ta, tb) = ce.edge.range();
            [0.2, 0.5, 0.8].map(|k| ce.edge.curve.point(ta + (tb - ta) * k))
        });
        let (face, outline) = &alone[a];
        let tell: Vec<bool> = points
            .map(|p| crate::tess::outline_contains(face, outline, p))
            .collect();
        2 * tell.iter().filter(|x| **x).count() > tell.len()
    };
    let mut groups: Vec<Vec<usize>> = Vec::new();
    for k in 0..rings.len() {
        let with: Vec<bool> = (groups.iter())
            .map(|g| g.iter().any(|j| on(*j, k) && on(k, *j)))
            .collect();
        let mut merged = vec![k];
        let mut rest = Vec::new();
        for (g, with) in groups.into_iter().zip(with) {
            match with {
                true => merged.extend(g),
                false => rest.push(g),
            }
        }
        rest.push(merged);
        groups = rest;
    }
    (groups.len() > 1).then_some(groups)
}

/// Rings on a cone with those that bound the piece round its tip apart from the others; `None`
/// where there is no such piece, or nothing but it.
///
/// Rings that go round the axis bound bands two by two, from the wide end up; one left over
/// at the top bounds what goes on over the tip.
fn tip_apart(f: &Face, rings: &[Vec<CoEdge>], size: f64) -> Option<Vec<Vec<usize>>> {
    let Surface::Cone {
        frame, semi_angle, ..
    } = &f.surface
    else {
        return None;
    };
    let up = -semi_angle.signum();
    // each ring that goes round: how far up it lies, and whether its piece is above it
    let round: Vec<(f64, usize, bool)> = (rings.iter().enumerate())
        .filter_map(|(k, ring)| {
            let (mut turn, mut high, mut n) = (0.0, 0.0, 0.0);
            for ce in ring.iter().filter(|ce| !ce.edge.is_degenerate()) {
                let (ta, tb) = ce.edge.range();
                let (ta, tb) = if ce.forward { (ta, tb) } else { (tb, ta) };
                let at = |i: usize| {
                    let p = ce.edge.curve.point(ta + (tb - ta) * i as f64 / 32.0);
                    let l = frame.local(p);
                    (l.y.atan2(l.x), l.z * up)
                };
                for i in 0..32 {
                    let (a, b) = (at(i), at(i + 1));
                    turn += (b.0 - a.0 + PI).rem_euclid(TAU) - PI;
                    (high, n) = (high + b.1, n + 1.0);
                }
            }
            let above = (turn * up > 0.0) == f.same_sense;
            (turn.abs() > PI).then_some((high / n, k, above))
        })
        .collect();
    let top = round.iter().max_by(|a, b| a.0.total_cmp(&b.0))?;
    if round.len() < 3 || !top.2 {
        return None;
    }
    // (and the holes in that piece, by most of their points)
    let face = Face {
        surface: f.surface.clone(),
        same_sense: f.same_sense,
        loops: vec![Loop {
            coedges: rings[top.1].clone(),
        }],
    };
    let outline = crate::tess::face_outline(&face, 1e-4 * size)?;
    let on = |k: usize| {
        let points = rings[k].iter().flat_map(|ce| {
            let (ta, tb) = ce.edge.range();
            [0.2, 0.5, 0.8].map(|x| ce.edge.curve.point(ta + (tb - ta) * x))
        });
        let tell: Vec<bool> = points
            .map(|p| crate::tess::outline_contains(&face, &outline, p))
            .collect();
        2 * tell.iter().filter(|x| **x).count() > tell.len()
    };
    let goes_round = |k: usize| round.iter().any(|r| r.1 == k);
    let (tip, rest) = (0..rings.len()).partition(|k| *k == top.1 || (!goes_round(*k) && on(*k)));
    Some(vec![tip, rest])
}

/// The rings of a cut face that are kept, sorted into the pieces they bound: the face of all
/// of them is laid out and triangulated as for display, and the rings on one connected
/// set of its triangles bound one piece (so the pieces are told apart just as they will be
/// drawn: a ring round a pole, a band between two rings, a hole in a piece).
pub(crate) fn regions(
    f: &Face,
    kept: Vec<Vec<CoEdge>>,
    size: f64,
) -> Result<Vec<Vec<Loop>>, Exact> {
    // a ring that walks each of its edges once each way bounds nothing: a line where the
    // other solid only touches the face (a cylinder against a wall), walked there and back
    let slit = |ring: &[CoEdge]| {
        ring.iter().all(|ce| {
            ring.iter()
                .any(|o| Arc::ptr_eq(&o.edge, &ce.edge) && o.forward != ce.forward)
        })
    };
    let kept: Vec<Vec<CoEdge>> = kept.into_iter().filter(|r| !slit(r)).collect();
    if kept.is_empty() {
        return Ok(Vec::new());
    }
    if kept.len() == 1 {
        return Ok(vec![kept
            .into_iter()
            .map(|coedges| Loop { coedges })
            .collect()]);
    }
    let unfit = Exact::Unfit("a cut face's pieces cannot be told apart");
    if let Some(apart) = caps_apart(f, &kept, size).or_else(|| tip_apart(f, &kept, size)) {
        let mut out = Vec::new();
        for group in apart {
            let rings = group.iter().map(|k| kept[*k].clone()).collect();
            out.extend(regions(f, rings, size)?);
        }
        return Ok(out);
    }
    let face = Face {
        surface: f.surface.clone(),
        same_sense: f.same_sense,
        loops: kept.into_iter().map(|coedges| Loop { coedges }).collect(),
    };
    // (laid out finer where a ring is so small that nothing is seen of it)
    let sorted = sorted_rings(&face, 1e-3 * size, size);
    sorted
        .or_else(|| sorted_rings(&face, 1e-5 * size, size))
        .ok_or(unfit)
}

/// The rings of a face, those on one connected set of its triangles together; `None` where a
/// ring is not found in them.
fn sorted_rings(face: &Face, deflection: f64, size: f64) -> Option<Vec<Vec<Loop>>> {
    let params = TessParams {
        deflection,
        max_angle: 0.3,
        refine: false,
    };
    let mut mesh = crate::tess::try_tessellate_face(face, &params).ok()?;
    mesh.weld(1e-9 * size);
    let mut group: Vec<u32> = (0..mesh.vertices.len() as u32).collect();
    fn find(g: &mut [u32], mut x: u32) -> u32 {
        while g[x as usize] != x {
            g[x as usize] = g[g[x as usize] as usize];
            x = g[x as usize];
        }
        x
    }
    for t in &mesh.triangles {
        for k in 1..3 {
            let (x, y) = (find(&mut group, t[0]), find(&mut group, t[k]));
            group[x.max(y) as usize] = x.min(y);
        }
    }
    let used: std::collections::HashSet<u32> = mesh.triangles.iter().flatten().copied().collect();
    // each ring by a point of it that is a corner of the triangles: an end of an edge
    let mut pieces: Vec<(u32, Vec<Loop>)> = Vec::new();
    for l in &face.loops {
        let ce = l.coedges.iter().find(|ce| !ce.edge.is_degenerate())?;
        let p = ce.edge.start;
        let nearest = used
            .iter()
            .map(|v| (*v, (mesh.vertices[*v as usize] - p).length()))
            .min_by(|x, y| x.1.total_cmp(&y.1))
            .filter(|(_, d)| *d < 1e-6 * size)?;
        let g = find(&mut group, nearest.0);
        match pieces.iter_mut().find(|(k, _)| *k == g) {
            Some((_, loops)) => loops.push(l.clone()),
            None => pieces.push((g, vec![l.clone()])),
        }
    }
    Some(pieces.into_iter().map(|(_, loops)| loops).collect())
}

/// A ring without its spurs: an edge walked out and straight back (where the other solid
/// touches the face along a stretch of its edge, which is cut along there with nothing on
/// one side), bounding nothing.
fn without_spurs(ring: Vec<CoEdge>) -> Vec<CoEdge> {
    let back = |a: &CoEdge, b: &CoEdge| Arc::ptr_eq(&a.edge, &b.edge) && a.forward != b.forward;
    let mut out: Vec<CoEdge> = Vec::with_capacity(ring.len());
    for ce in ring {
        if out.last().is_some_and(|last| back(last, &ce)) {
            out.pop();
        } else {
            out.push(ce);
        }
    }
    // (a spur over the ring's start)
    while out.len() >= 2 && back(&out[0], &out[out.len() - 1]) {
        out.pop();
        out.remove(0);
    }
    out
}

/// The pieces of one cut face without its seams: an edge the pieces walk both ways lies
/// inside the face (it was a seam of the face as given), so its two sides are joined —
/// the pieces it lay between become one, a ring it ran along twice becomes two (a band's
/// two rims). The faces of a boolean come without seams from the mesh boolean too.
///
/// A face that goes right round its surface with no ring going round it (a torus less a
/// patch) cannot do without: where the triangles of the pieces so joined do not cover what
/// they covered, the seams stay.
pub(crate) fn without_seams(f: &Face, pieces: Vec<Vec<Loop>>, size: f64) -> Vec<Vec<Loop>> {
    let params = TessParams {
        deflection: 1e-3 * size,
        max_angle: 0.15,
        // (their triangles inside too: over a rounded face long ones between its rims alone
        // cut the corner by as much as they please)
        refine: true,
    };
    let area = |loops: Vec<Loop>| -> Option<f64> {
        let face = Face {
            surface: f.surface.clone(),
            same_sense: f.same_sense,
            loops,
        };
        let mesh = crate::tess::try_tessellate_face(&face, &params).ok()?;
        Some(
            (0..mesh.triangles.len())
                .map(|t| {
                    let [a, b, c] = mesh.triangle_vertices(t);
                    0.5 * (b - a).cross(c - a).length()
                })
                .sum::<f64>(),
        )
    };
    // an edge that one piece walks both ways and that is no seam of the surface has the piece
    // on both sides: regions of the face next to each other, put in one piece as rings of
    // their own (a curve of the other solid lying on the face where the two coincide, cut
    // along). Joined over where the joined ring covers what the rings cover each by itself
    // (rings that are holes or go round the surface are no such regions); between two
    // pieces such an edge stays (two faces of one surface, as a sphere's halves meet at its
    // equator)
    let pieces: Vec<Vec<Loop>> = pieces
        .into_iter()
        .flat_map(|piece| {
            let joined = joined_over(vec![piece.clone()], |e| {
                !e.parting && seam_line(&f.surface, e).is_none()
            });
            if joined.len() != 1 || joined[0].len() >= piece.len() {
                return vec![piece];
            }
            // the rings' areas in the surface's parameters: all of one sense (no hole, none
            // round the surface), the joined ring's theirs together
            let uv_area = |l: &Loop| crate::tess::loop_uv_area(f, l, 1e-4 * size);
            let apart: Option<Vec<f64>> = piece.iter().map(uv_area).collect();
            let whole: Option<Vec<f64>> = joined[0].iter().map(uv_area).collect();
            let (Some(apart), Some(whole)) = (apart, whole) else {
                return vec![piece];
            };
            let sense = apart[0].signum();
            let one_sense = |v: &[f64]| v.iter().all(|a| a.signum() == sense && *a != 0.0);
            let (sa, sw) = (apart.iter().sum::<f64>(), whole.iter().sum::<f64>());
            if one_sense(&apart) && one_sense(&whole) && (sa - sw).abs() <= 1e-6 * sa.abs() {
                joined
            } else {
                vec![piece]
            }
        })
        .collect();
    let twice = {
        let mut seen: std::collections::HashSet<(Key, bool)> = std::collections::HashSet::new();
        pieces
            .iter()
            .flatten()
            .flat_map(|l| &l.coedges)
            .filter(|ce| !ce.edge.is_degenerate() && !ce.edge.parting)
            .any(|ce| {
                let key = Arc::as_ptr(&ce.edge);
                seen.insert((key, ce.forward));
                seen.contains(&(key, !ce.forward))
            })
    };
    if !twice {
        return pieces;
    }
    let total = |pieces: &[Vec<Loop>]| -> Option<f64> {
        pieces.iter().map(|loops| area(loops.clone())).sum()
    };
    let joined = joined_over(pieces.clone(), |e| !e.parting);
    match (total(&pieces), total(&joined)) {
        (Some(before), Some(after)) if (after - before).abs() <= 0.02 * before => joined,
        _ => pieces,
    }
}

/// The pieces joined over the edges they walk both ways that `join` takes.
fn joined_over(pieces: Vec<Vec<Loop>>, join: impl Fn(&Edge) -> bool) -> Vec<Vec<Loop>> {
    let mut owner: Vec<usize> = (0..pieces.len()).collect();
    let mut rings: Vec<(usize, Vec<CoEdge>)> = pieces
        .into_iter()
        .enumerate()
        .flat_map(|(i, loops)| loops.into_iter().map(move |l| (i, l.coedges)))
        .collect();
    fn find(g: &mut [usize], mut x: usize) -> usize {
        while g[x] != x {
            g[x] = g[g[x]];
            x = g[x];
        }
        x
    }
    loop {
        // an edge walked both ways
        let mut seen: HashMap<(Key, bool), (usize, usize)> = HashMap::new();
        let mut pair = None;
        'search: for (r, (_, ring)) in rings.iter().enumerate() {
            for (i, ce) in ring.iter().enumerate() {
                if ce.edge.is_degenerate() || !join(&ce.edge) {
                    continue;
                }
                let key = Arc::as_ptr(&ce.edge);
                if let Some(&other) = seen.get(&(key, !ce.forward)) {
                    pair = Some((other, (r, i)));
                    break 'search;
                }
                seen.insert((key, ce.forward), (r, i));
            }
        }
        let Some(((r1, i), (r2, j))) = pair else {
            break;
        };
        if r1 == r2 {
            let ring = std::mem::take(&mut rings[r1].1);
            let (i, j) = (i.min(j), i.max(j));
            let inner: Vec<CoEdge> = ring[i + 1..j].to_vec();
            let outer: Vec<CoEdge> = ring[j + 1..].iter().chain(&ring[..i]).cloned().collect();
            let piece = rings[r1].0;
            rings[r1].1 = outer;
            rings.push((piece, inner));
        } else {
            let (a, b) = (
                std::mem::take(&mut rings[r1].1),
                std::mem::take(&mut rings[r2].1),
            );
            let joined: Vec<CoEdge> = a[i + 1..]
                .iter()
                .chain(&a[..i])
                .chain(&b[j + 1..])
                .chain(&b[..j])
                .cloned()
                .collect();
            let (x, y) = (find(&mut owner, rings[r1].0), find(&mut owner, rings[r2].0));
            owner[x.max(y)] = x.min(y);
            rings[r1].1 = joined;
        }
        rings.retain(|(_, ring)| !ring.is_empty());
    }
    let mut out: Vec<(usize, Vec<Loop>)> = Vec::new();
    for (piece, coedges) in rings {
        let g = find(&mut owner, piece);
        match out.iter_mut().find(|(k, _)| *k == g) {
            Some((_, loops)) => loops.push(Loop { coedges }),
            None => out.push((g, vec![Loop { coedges }])),
        }
    }
    out.into_iter().map(|(_, loops)| loops).collect()
}

/// Where an edge lies along a line of constant parameter of a periodic surface, so that a face
/// can run along it both ways (a seam): 0 for `u` or 1 for `v`, the value, the period.
fn seam_line(surface: &Surface, e: &Edge) -> Option<(usize, f64, f64)> {
    let (ta, tb) = e.range();
    let uv: Vec<(f64, f64)> = [0.25, 0.5, 0.75]
        .iter()
        .map(|k| surface.inverse(e.curve.point(ta + (tb - ta) * k), None))
        .collect();
    let steady = |x: [f64; 3], per: f64| {
        x.iter()
            .all(|v| ((v - x[0] + 0.5 * per).rem_euclid(per) - 0.5 * per).abs() < 1e-6 * per)
    };
    let (us, vs) = ([uv[0].0, uv[1].0, uv[2].0], [uv[0].1, uv[1].1, uv[2].1]);
    match (surface.period_u(), surface.period_v()) {
        (Some(per), _) if steady(us, per) => Some((0, us[0], per)),
        (_, Some(per)) if steady(vs, per) => Some((1, vs[0], per)),
        _ => None,
    }
}

/// Whether two edges lie on one line, circle or ellipse, running the same way.
fn one_curve(a: &Edge, b: &Edge, size: f64) -> bool {
    use crate::geom::Curve;
    let tol = 1e-9 * size;
    let same_frame = |f: &crate::geom::Frame, g: &crate::geom::Frame| {
        (f.o - g.o).length() < tol && unit(f.z).dot(unit(g.z)) > 1.0 - 1e-12
    };
    match (&a.curve, &b.curve) {
        (Curve::Line { o, dir }, Curve::Line { o: p, dir: e }) => {
            let d = unit(*dir);
            d.dot(unit(*e)) > 1.0 - 1e-12 && ((*p - *o) - d * (*p - *o).dot(d)).length() < tol
        }
        (
            Curve::Circle {
                frame: f,
                radius: r,
            },
            Curve::Circle {
                frame: g,
                radius: s,
            },
        ) => (r - s).abs() < tol && same_frame(f, g),
        (
            Curve::Ellipse {
                frame: f,
                a: fa,
                b: fb,
            },
            Curve::Ellipse {
                frame: g,
                a: ga,
                b: gb,
            },
        ) => {
            (fa - ga).abs() < tol
                && (fb - gb).abs() < tol
                && same_frame(f, g)
                && unit(f.x).dot(unit(g.x)) > 1.0 - 1e-12
        }
        _ => false,
    }
}

/// Whether two edges are free-form curves, each the whole of its curve, the second running
/// on from the first without a kink (two stretches of one traced curve).
fn one_spline(a: &Edge, b: &Edge) -> bool {
    use crate::geom::Curve;
    let (Curve::Nurbs(ca), Curve::Nurbs(cb)) = (&a.curve, &b.curve) else {
        return false;
    };
    a.range() == ca.domain()
        && b.range() == cb.domain()
        && ca.degree() == cb.degree()
        && a.end_tangents().1.dot(b.end_tangents().0) > 0.999
}

/// Cuts that follow one another along one line, circle or ellipse, with nothing else at
/// the vertex between them, made one edge (a rim cut where a seam crossed it is one circle
/// again). The solids' own edges stay as they were given.
fn join_edges(faces: &mut [Face], mut cuts: std::collections::HashSet<Key>, size: f64) {
    let tol = 1e-7 * size;
    loop {
        // how many edges end at each edge's ends
        let edges: Vec<Arc<Edge>> = {
            let mut seen = std::collections::HashSet::new();
            faces
                .iter()
                .flat_map(|f| &f.loops)
                .flat_map(|l| &l.coedges)
                .filter(|ce| seen.insert(Arc::as_ptr(&ce.edge)))
                .map(|ce| ce.edge.clone())
                .collect()
        };
        let meeting = |p: Vec3| {
            edges
                .iter()
                .map(|e| {
                    ((e.start - p).length() < tol) as usize + ((e.end - p).length() < tol) as usize
                })
                .sum::<usize>()
        };
        let uses = |e: &Arc<Edge>| {
            let all = faces.iter().flat_map(|f| &f.loops);
            all.flat_map(|l| &l.coedges)
                .filter(|ce| Arc::ptr_eq(&ce.edge, e))
                .count()
        };
        // a pair walked forwards one after the other, and backwards in another ring
        let mut found: Option<(Arc<Edge>, Arc<Edge>)> = None;
        'search: for l in faces.iter().flat_map(|f| &f.loops) {
            let n = l.coedges.len();
            for i in 0..n {
                let (c1, c2) = (&l.coedges[i], &l.coedges[(i + 1) % n]);
                if c1.forward != c2.forward || Arc::ptr_eq(&c1.edge, &c2.edge) {
                    continue;
                }
                // (walked backwards: found in the ring on the other side, if there is one)
                if !c1.forward && uses(&c1.edge) != 1 {
                    continue;
                }
                let (e1, e2) = if c1.forward {
                    (&c1.edge, &c2.edge)
                } else {
                    (&c2.edge, &c1.edge)
                };
                if cuts.contains(&Arc::as_ptr(e1))
                    && cuts.contains(&Arc::as_ptr(e2))
                    && e1.same_sense()
                    && e2.same_sense()
                    && e1.parting == e2.parting
                    && (e1.end - e2.start).length() < tol
                    && (e1.start - e1.end).length() > tol
                    && (e2.start - e2.end).length() > tol
                    // (a free-form curve is not closed into one edge: an edge that ends
                    // where it starts on a curve that does not come round counts as a point)
                    && (one_curve(e1, e2, size)
                        || (one_spline(e1, e2) && (e1.start - e2.end).length() > tol))
                    && meeting(e1.end) == 2
                {
                    found = Some((e1.clone(), e2.clone()));
                    break 'search;
                }
            }
        }
        let Some((e1, e2)) = found else {
            return;
        };
        let wanted = uses(&e1);
        let (t1, t2) = (e1.range(), e2.range());
        let joined = Arc::new(match (&e1.curve, &e2.curve) {
            (crate::geom::Curve::Line { .. }, _) => {
                Edge::new(e1.curve.clone(), e1.start, e2.end, true)
            }
            (crate::geom::Curve::Nurbs(c1), crate::geom::Curve::Nurbs(c2)) => {
                let Some(c) = nurbix_nurbs::ops::join(&[(**c1).clone(), (**c2).clone()]) else {
                    return;
                };
                let (ta, tb) = c.domain();
                Edge::spanning(
                    crate::geom::Curve::Nurbs(Arc::new(c)),
                    e1.start,
                    e2.end,
                    ta,
                    tb,
                )
            }
            _ => Edge::spanning(
                e1.curve.clone(),
                e1.start,
                e2.end,
                t1.0,
                t1.1 + (t2.1 - t2.0),
            ),
        });
        let joined = Arc::new((*joined).clone().like(&e1));
        // in every ring: the two, one after the other either way, become the one
        let mut replaced = 0;
        for l in faces.iter_mut().flat_map(|f| &mut f.loops) {
            let n = l.coedges.len();
            let at = (0..n).find(|&i| {
                let (c1, c2) = (&l.coedges[i], &l.coedges[(i + 1) % n]);
                (c1.forward
                    && c2.forward
                    && Arc::ptr_eq(&c1.edge, &e1)
                    && Arc::ptr_eq(&c2.edge, &e2))
                    || (!c1.forward
                        && !c2.forward
                        && Arc::ptr_eq(&c1.edge, &e2)
                        && Arc::ptr_eq(&c2.edge, &e1))
            });
            if let Some(i) = at {
                let forward = l.coedges[i].forward;
                l.coedges[i] = CoEdge {
                    edge: joined.clone(),
                    forward,
                };
                if n > 1 {
                    l.coedges.remove((i + 1) % n);
                }
                replaced += 1;
            }
        }
        cuts.insert(Arc::as_ptr(&joined));
        if replaced != wanted {
            // (not walked as a pair on both sides: left as it was — cannot be; guards
            // the loop)
            return;
        }
    }
}

/// A face turned over: facing the other way, its loops walked backwards.
pub(crate) fn turned(f: Face) -> Face {
    Face {
        surface: f.surface,
        same_sense: !f.same_sense,
        loops: f
            .loops
            .into_iter()
            .map(|l| {
                let mut coedges: Vec<CoEdge> = l
                    .coedges
                    .into_iter()
                    .rev()
                    .map(|ce| CoEdge {
                        edge: ce.edge,
                        forward: !ce.forward,
                    })
                    .collect();
                // (begun with the edge it began with before)
                coedges.rotate_right(1);
                Loop { coedges }
            })
            .collect(),
    }
}

/// Prints the faces with their rings, and whether each can be triangulated.
fn list_faces(faces: &[Face], params: &TessParams) {
    for (i, f) in faces.iter().enumerate() {
        let ring = |l: &Loop| {
            let ends = |c: &CoEdge| {
                let (a, b) = if c.forward {
                    (c.edge.start, c.edge.end)
                } else {
                    (c.edge.end, c.edge.start)
                };
                format!(
                    "({:.2},{:.2},{:.2})>({:.2},{:.2},{:.2})",
                    a.x, a.y, a.z, b.x, b.y, b.z
                )
            };
            l.coedges.iter().map(ends).collect::<Vec<_>>().join(" ")
        };
        let rings: Vec<String> = f.loops.iter().map(ring).collect();
        let ok = crate::tess::try_tessellate_face(f, params).is_ok();
        eprintln!(
            "exact:  face {i} {:?} tess {ok} sense {} {rings:?}",
            std::mem::discriminant(&f.surface),
            f.same_sense
        );
    }
}

/// The volume of the faces where they make a closed solid: every edge walked once each
/// way, and their triangles (as fine as for display: coarser ones may bridge a cylinder
/// between two holes) closed with their volume inside.
fn sound(faces: &[Face], size: f64) -> Option<f64> {
    let mut uses: HashMap<Key, [usize; 2]> = HashMap::new();
    for ce in faces.iter().flat_map(|f| &f.loops).flat_map(|l| &l.coedges) {
        uses.entry(Arc::as_ptr(&ce.edge)).or_default()[ce.forward as usize] += 1;
    }
    if uses.values().any(|n| *n != [1, 1]) {
        if std::env::var_os("NURBIX_EXACT_DEBUG").is_some() {
            eprintln!(
                "exact: edge uses {:?}",
                uses.values().filter(|n| **n != [1, 1]).collect::<Vec<_>>()
            );
        }
        return None;
    }
    let part = Part {
        faces: faces.to_vec(),
        ..Part::default()
    };
    // welded as the result itself will be (its own size: the operands', a long drill's, can
    // be many times larger and would close gaps that open again on the next operation)
    let own = part
        .bounds()
        .map_or(size, |(lo, hi)| (hi - lo).length())
        .min(size);
    let (mut mesh, report) = tessellate_part(&part, &TessParams::for_part(&part));
    mesh.weld(1e-7 * own);
    let volume = mesh.signed_volume();
    if std::env::var_os("NURBIX_EXACT_DEBUG").is_some() {
        eprintln!(
            "exact: {} faces, {} failed, watertight {}, volume {volume}",
            faces.len(),
            report.failed_faces,
            mesh.is_watertight()
        );
        {
            let (mut m, tags, _) =
                crate::tess::tessellate_part_tagged(&part, &TessParams::for_part(&part));
            // weld keeps triangle order: tags stay
            m.weld(1e-7 * size);
            // (the faces of each edge that walk it up, and down)
            let mut uses: HashMap<(u32, u32), [Vec<u32>; 2]> = HashMap::new();
            for (ti, t) in m.triangles.iter().enumerate() {
                for k in 0..3 {
                    let (a, b) = (t[k], t[(k + 1) % 3]);
                    uses.entry((a.min(b), a.max(b))).or_default()[(a < b) as usize]
                        .push(tags.get(ti).copied().unwrap_or(999));
                }
            }
            let mut shown = 0;
            for ((a, b), who) in &uses {
                if who.iter().any(|w| w.len() != 1) && shown < 12 {
                    shown += 1;
                    let (p, q) = (m.vertices[*a as usize], m.vertices[*b as usize]);
                    eprintln!(
                        "exact:  open edge faces {who:?} ({:.4},{:.4},{:.4})-({:.4},{:.4},{:.4})",
                        p.x, p.y, p.z, q.x, q.y, q.z
                    );
                }
            }
        }
        list_faces(faces, &TessParams::for_part(&part));
    }
    (report.failed_faces == 0 && mesh.is_watertight() && volume > 0.0).then_some(volume)
}

/// A body's triangles, as fine as the points need whose side of it is asked.
struct Sounding<'a> {
    part: &'a Part,
    /// The triangles, their tree, and how far they may stray from the faces.
    mesh: Option<(nurbix_mesh::TriMesh, nurbix_mesh::tree::Tree, f64)>,
}

impl<'a> Sounding<'a> {
    fn new(part: &'a Part) -> Self {
        Sounding { part, mesh: None }
    }

    /// The triangles to ask about the points `at`, and how far from them each lies. Where all of
    /// them lie close to the body (a wall a tenth of a millimetre from another), chords as wide
    /// as a display's would tell their side, not the faces: then the triangles are made finer.
    fn at(&mut self, at: &[Vec3]) -> Result<(&nurbix_mesh::TriMesh, Vec<f64>), Exact> {
        let usual = TessParams::for_part(self.part);
        let least = 0.01 * usual.deflection;
        let apart = |tree: &nurbix_mesh::tree::Tree| -> Vec<f64> {
            let off = |p: &Vec3| {
                tree.near(*p, 0.0, f64::MAX)
                    .first()
                    .map_or(f64::MAX, |x| x.0)
            };
            at.iter().map(off).collect()
        };
        let mut wanted = usual.deflection;
        loop {
            if self.mesh.as_ref().is_none_or(|m| m.2 > wanted) {
                let params = TessParams {
                    deflection: wanted,
                    ..usual
                };
                let (mesh, report) = tessellate_part(self.part, &params);
                if report.failed_faces > 0 {
                    return Err(Exact::Unfit("an operand could not be tessellated"));
                }
                let tree = nurbix_mesh::tree::Tree::new(&mesh);
                self.mesh = Some((mesh, tree, wanted));
            }
            let (_, tree, stray) = self.mesh.as_ref().unwrap();
            let far = apart(tree);
            let most = far.iter().fold(0.0, |m: f64, d| m.max(*d));
            if most >= 4.0 * stray || *stray <= least {
                return Ok((&self.mesh.as_ref().unwrap().0, far));
            }
            wanted = (most / 8.0).max(least);
        }
    }
}

/// The side every ring of the solid `k` lies on: sides pass across the solid's own edges and
/// over a face no cut touches (not in `touched`: it is one piece, however many rings it has);
/// a set no cut reaches is asked of `probe`, by points of it.
fn sides(
    k: usize,
    all: &mut [Vec<Ring>],
    touched: &std::collections::HashSet<usize>,
    probe: &mut dyn FnMut(&[Vec3]) -> Result<Side, Exact>,
) -> Result<(), Exact> {
    let flat: Vec<(usize, usize)> = all
        .iter()
        .enumerate()
        .flat_map(|(f, rs)| (0..rs.len()).map(move |r| (f, r)))
        .collect();
    let mut group: Vec<usize> = (0..flat.len()).collect();
    fn find(g: &mut [usize], mut x: usize) -> usize {
        while g[x] != x {
            g[x] = g[g[x]];
            x = g[x];
        }
        x
    }
    let mut owner: HashMap<Key, usize> = HashMap::new();
    for (id, (f, r)) in flat.iter().enumerate() {
        if *r > 0 && !touched.contains(f) {
            let (x, y) = (find(&mut group, id - 1), find(&mut group, id));
            group[x.max(y)] = x.min(y);
        }
        for key in &all[*f][*r].own {
            match owner.get(key) {
                Some(&o) => {
                    let (x, y) = (find(&mut group, o), find(&mut group, id));
                    group[x.max(y)] = x.min(y);
                }
                None => {
                    owner.insert(*key, id);
                }
            }
        }
    }
    // (a piece on the other solid's boundary has no edge that is not: nothing passes
    // from it)
    let mut side: HashMap<usize, Side> = HashMap::new();
    for (id, (f, r)) in flat.iter().enumerate() {
        let ring = &all[*f][*r];
        match ring.inside {
            Some(Side::OnSame | Side::OnOpposed) => {
                if !ring.own.is_empty() {
                    if std::env::var_os("NURBIX_EXACT_DEBUG").is_some() {
                        eprintln!("exact: a ring of face {f} of solid {k} on the other's boundary with edges of its own");
                    }
                    return Err(Exact::Unfit("a piece on both sides of the other solid"));
                }
            }
            Some(inside) => {
                let g = find(&mut group, id);
                if side.insert(g, inside).is_some_and(|s| s != inside) {
                    if std::env::var_os("NURBIX_EXACT_DEBUG").is_some() {
                        eprintln!("exact: pieces of solid {k} joined over edges on both sides (face {f}: {inside:?})");
                    }
                    return Err(Exact::Unfit("a piece on both sides of the other solid"));
                }
            }
            None => {}
        }
    }
    for (id, (f, r)) in flat.iter().enumerate() {
        if all[*f][*r].inside.is_some() {
            continue;
        }
        let g = find(&mut group, id);
        let inside = match side.get(&g) {
            Some(s) => *s,
            None => {
                // points all over the piece, not of this ring alone: a whole ring may lie
                // just where the solids touch
                let own: Vec<&Ring> = flat
                    .iter()
                    .enumerate()
                    .filter(|(other, _)| find(&mut group, *other) == g)
                    .map(|(_, (f, r))| &all[*f][*r])
                    .collect();
                let step = own.len().div_ceil(8);
                let samples: Vec<Vec3> = own
                    .iter()
                    .step_by(step.max(1))
                    .flat_map(|ring| ring.samples.iter().copied())
                    .collect();
                if samples.is_empty() {
                    return Err(Exact::Unfit("a face without edges"));
                }
                let inside = probe(&samples)?;
                side.insert(g, inside);
                inside
            }
        };
        all[*f][*r].inside = Some(inside);
    }
    Ok(())
}

/// A curve in which two faces meet that ends on an edge of one of them goes on in the face
/// beyond it: where none was found there (it only cuts off a corner of that face, say), it is
/// looked for from that place.
fn run_on_over_edges(work: &Work, pairs: &[(usize, usize)], traced: &mut [Vec<ssi::SsiCurve>]) {
    let place: HashMap<(usize, usize), usize> = pairs.iter().copied().zip(0..).collect();
    let near = 20.0 * work.tol;
    let comes_by = |c: &ssi::SsiCurve, p: Vec3| {
        let beside = |w: &[Vec3]| {
            let d = w[1] - w[0];
            let t = ((p - w[0]).dot(d) / d.dot(d).max(1e-300)).clamp(0.0, 1.0);
            (w[0] + d * t - p).length() <= near
        };
        c.points.windows(2).any(beside)
    };
    let mut fresh: Vec<(usize, Vec3)> = Vec::new();
    for (n, curves) in traced.iter().enumerate() {
        for c in curves.iter().filter(|c| !c.closed && !c.singular) {
            fresh.extend([c.points[0], c.points[c.points.len() - 1]].map(|p| (n, p)));
        }
    }
    // (a corner cut off may lie next to another one)
    for _ in 0..4 {
        let mut wanted: BTreeMap<usize, Vec<Vec3>> = BTreeMap::new();
        for (n, p) in fresh.drain(..) {
            let own = [pairs[n].0, pairs[n].1];
            for k in 0..2 {
                let face = &work.parts[k].faces[own[k]];
                for ce in face.loops.iter().flat_map(|l| &l.coedges) {
                    let e = &ce.edge;
                    if e.is_degenerate() || (e.curve.point(param_on(e, p)) - p).length() > near {
                        continue;
                    }
                    let beyond = work.uses[k].get(&Arc::as_ptr(e)).into_iter().flatten();
                    for &(f, _) in beyond.filter(|u| u.0 != own[k]) {
                        let pair = if k == 0 { (f, own[1]) } else { (own[0], f) };
                        let Some(&m) = place.get(&pair) else {
                            continue;
                        };
                        if !traced[m].iter().any(|c| comes_by(c, p)) {
                            wanted.entry(m).or_default().push(p);
                        }
                    }
                }
            }
        }
        if wanted.is_empty() {
            return;
        }
        for (m, at) in wanted {
            let (fa, fb) = (
                &work.parts[0].faces[pairs[m].0],
                &work.parts[1].faces[pairs[m].1],
            );
            if same_surface(&fa.surface, &fb.surface, work.size) {
                continue;
            }
            for c in ssi::intersect_faces_at(fa, fb, work.tol, &at) {
                let ends = [c.points[0], c.points[c.points.len() - 1]];
                // (one that runs along a curve already there, if only for a stretch, is that curve
                // followed further: along an edge it was cut off at, say)
                let known = |p: &Vec3| traced[m].iter().any(|t| comes_by(t, *p));
                let mut long = 0.0;
                let mut along = |w: &[Vec3]| {
                    let on = known(&w[0]) && known(&w[1]) && known(&((w[0] + w[1]) * 0.5));
                    long = if on {
                        long + (w[1] - w[0]).length()
                    } else {
                        0.0
                    };
                    long > near
                };
                // (as is one that has all of that curve on it)
                let longer = |t: &ssi::SsiCurve| {
                    let far = t.points.iter().map(|p| (*p - t.points[0]).length());
                    far.fold(0.0, f64::max) > near && t.points.iter().all(|p| comes_by(&c, *p))
                };
                if !c.points.windows(2).any(&mut along)
                    && !c.points.iter().all(known)
                    && !traced[m].iter().any(longer)
                {
                    if !c.closed && !c.singular {
                        fresh.extend(ends.map(|p| (m, p)));
                    }
                    traced[m].push(c);
                }
            }
        }
    }
}

/// The two parts' faces and edges cut where they meet: the cuts, and every edge in pieces
/// between the vertices put on it.
fn cut_up<'a>(
    a: &'a Part,
    b: &'a Part,
    uses: [Uses; 2],
    tol: f64,
    effort: &mut f64,
) -> Result<(Work<'a>, HashMap<Key, Vec<Sub>>), Exact> {
    let parts = [a, b];
    // NURBIX_EXACT_CUTS lists the faces first, and the cuts once they are made
    let listed = std::env::var_os("NURBIX_EXACT_CUTS").is_some();
    if listed {
        for (k, part) in parts.iter().enumerate() {
            eprintln!("solid {k}:");
            list_faces(&part.faces, &TessParams::for_part(part));
        }
    }
    let boxes = [a.bounds(), b.bounds()];
    let (Some((alo, ahi)), Some((blo, bhi))) = (boxes[0], boxes[1]) else {
        return Err(Exact::Unfit(NO_EXTENT));
    };
    let lo = Vec3::new(alo.x.min(blo.x), alo.y.min(blo.y), alo.z.min(blo.z));
    let hi = Vec3::new(ahi.x.max(bhi.x), ahi.y.max(bhi.y), ahi.z.max(bhi.z));
    let size = (hi - lo).length().max(1e-9);
    let mut work = Work {
        parts,
        tol: tol * size,
        // (a curve laid onto a surface lies on it as nearly as it was fitted)
        on: if b.is_wire() { 2e-5 } else { 5e-6 } * size,
        size,
        uses,
        vertices: Vec::new(),
        splits: HashMap::new(),
        lying: Vec::new(),
        cuts: Vec::new(),
    };
    // the faces' boxes, to pass over pairs apart
    let bounds = |f: &Face| -> [Vec3; 2] {
        if let Surface::Mesh(m) = &f.surface {
            let pad = Vec3::new(1.0, 1.0, 1.0) * (1e-6 * size);
            let [lo, hi] = box_of(&m.points);
            return [lo - pad, hi + pad];
        }
        let [u0, u1, v0, v1] = ssi::face_range(f);
        let mut lo = Vec3::new(f64::MAX, f64::MAX, f64::MAX);
        let mut hi = lo * -1.0;
        for i in 0..=8 {
            for j in 0..=8 {
                let p = f.surface.point(
                    u0 + (u1 - u0) * i as f64 / 8.0,
                    v0 + (v1 - v0) * j as f64 / 8.0,
                );
                lo = Vec3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z));
                hi = Vec3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z));
            }
        }
        let pad = (hi - lo).length() * 0.02 + 1e-6 * size;
        let pad = Vec3::new(pad, pad, pad);
        [lo - pad, hi + pad]
    };
    let ba: Vec<[Vec3; 2]> = a.faces.iter().map(bounds).collect();
    let bb: Vec<[Vec3; 2]> = b.faces.iter().map(bounds).collect();
    let mut pairs = Vec::new();
    for (i, [la, ha]) in ba.iter().enumerate() {
        for (j, [lb, hb]) in bb.iter().enumerate() {
            let apart = la.x > hb.x
                || lb.x > ha.x
                || la.y > hb.y
                || lb.y > ha.y
                || la.z > hb.z
                || lb.z > ha.z;
            // (a face of triangles has no curves to be cut along: it must be out of reach)
            if apart {
            } else if [&a.faces[i], &b.faces[j]].iter().any(|f| f.is_mesh()) {
                if triangles_meet([a, b], [i, j], size) {
                    return Err(Exact::Unfit(TRIANGLES));
                }
            } else {
                pairs.push((i, j));
            }
        }
    }
    // (free-form faces are what takes time)
    let free = |k: usize, f: usize| {
        !matches!(
            parts[k].faces[f].surface,
            Surface::Plane(_)
                | Surface::Cylinder { .. }
                | Surface::Cone { .. }
                | Surface::Sphere { .. }
                | Surface::Torus { .. }
        )
    };
    let hard = (pairs.iter()).filter(|(i, j)| free(0, *i) || free(1, *j));
    *effort += 2.5 * (a.faces.len() + b.faces.len()) as f64 + 30.0 * hard.count() as f64;
    if pairs.len() > 20_000 {
        return Err(Exact::Unfit(CROWDED));
    }
    // edges of one solid that lie on the surface of a face of the other (faces of the two
    // on one surface, an edge laid in a face): where they meet that face's edges
    for k in 0..2 {
        let boxes = if k == 0 { &bb } else { &ba };
        for e in parts[k].edges() {
            if e.is_degenerate() {
                continue;
            }
            let (ta, tb) = e.range();
            let pts: Vec<Vec3> = (0..=8)
                .map(|i| e.curve.point(ta + (tb - ta) * i as f64 / 8.0))
                .collect();
            let lo = pts.iter().fold(pts[0], |m, p| {
                Vec3::new(m.x.min(p.x), m.y.min(p.y), m.z.min(p.z))
            });
            let hi = pts.iter().fold(pts[0], |m, p| {
                Vec3::new(m.x.max(p.x), m.y.max(p.y), m.z.max(p.z))
            });
            let pad = 0.1 * (hi - lo).length() + 1e-6 * size;
            for (fi, [flo, fhi]) in boxes.iter().enumerate() {
                let apart = lo.x - pad > fhi.x
                    || flo.x > hi.x + pad
                    || lo.y - pad > fhi.y
                    || flo.y > hi.y + pad
                    || lo.z - pad > fhi.z
                    || flo.z > hi.z + pad;
                let face = &parts[1 - k].faces[fi];
                if apart || face.is_mesh() || !work.lies_on(&e, face) {
                    continue;
                }
                let mut seen: Vec<Key> = Vec::new();
                for ce in face.loops.iter().flat_map(|l| &l.coedges) {
                    let key = Arc::as_ptr(&ce.edge);
                    if ce.edge.is_degenerate() || seen.contains(&key) {
                        continue;
                    }
                    seen.push(key);
                    work.meet(&e, &ce.edge, face)?;
                }
                work.lying.push((k, e.clone(), fi));
            }
        }
    }
    // the curves of every pair (each pair by itself: side by side), then their cuts in turn
    let tol = work.tol;
    let traced: Vec<Result<Vec<ssi::SsiCurve>, Exact>> = {
        use rayon::prelude::*;
        pairs
            .par_iter()
            .map(|&(i, j)| {
                let (fa, fb) = (&a.faces[i], &b.faces[j]);
                // (faces on one surface do not cross: they are cut by each other's edges)
                if same_surface(&fa.surface, &fb.surface, size) {
                    return Ok(Vec::new());
                }
                Ok(ssi::intersect_faces(fa, fb, tol))
            })
            .collect()
    };
    let mut traced = traced.into_iter().collect::<Result<Vec<_>, _>>()?;
    run_on_over_edges(&work, &pairs, &mut traced);
    for ((i, j), curves) in pairs.into_iter().zip(traced) {
        work.cut_pair(i, j, curves)?;
    }
    // (the cuts, and the edges found lying on the other solid's faces)
    if listed {
        for (k, e, f) in &work.lying {
            eprintln!(
                "lying: solid {k} edge {:?}..{:?} on face {f} of the other",
                e.start, e.end
            );
        }
        for (c, cut) in work.cuts.iter().enumerate() {
            eprintln!(
                "cut {c}: on {:?}, vertex {} {:?} .. {:?} .. vertex {} {:?} {:?}",
                cut.on,
                cut.from,
                work.vertices[cut.from],
                cut.mid,
                cut.to,
                work.vertices[cut.to],
                std::mem::discriminant(&cut.edge.curve)
            );
        }
    }
    work.complete_splits()?;
    let subs = work.subs()?;
    Ok((work, subs))
}

/// The box round `points`.
fn box_of(points: &[Vec3]) -> [Vec3; 2] {
    let far = Vec3::new(f64::MAX, f64::MAX, f64::MAX);
    points.iter().fold([far, far * -1.0], |[lo, hi], p| {
        [
            Vec3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z)),
            Vec3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z)),
        ]
    })
}

/// Whether the faces `at` of `parts`, one of them of triangles, come as near each other as
/// triangles tell.
fn triangles_meet(parts: [&Part; 2], at: [usize; 2], size: f64) -> bool {
    let mut stray = 1e-5 * size;
    let mut all: [Vec<[Vec3; 3]>; 2] = Default::default();
    for k in 0..2 {
        let face = &parts[k].faces[at[k]];
        if let Surface::Mesh(m) = &face.surface {
            let own = m.tris.iter().map(|t| t.map(|i| m.points[i as usize]));
            all[k] = own.collect();
            continue;
        }
        let params = TessParams::for_part(parts[k]);
        stray += 2.0 * params.deflection;
        let alone = Part {
            faces: vec![face.clone()],
            ..Default::default()
        };
        let (mesh, report) = tessellate_part(&alone, &params);
        if report.failed_faces > 0 {
            return true;
        }
        all[k] = (0..mesh.triangles.len())
            .map(|t| mesh.triangle_vertices(t))
            .collect();
    }
    let apart = |[la, ha]: &[Vec3; 2], [lb, hb]: &[Vec3; 2]| {
        la.x > hb.x + stray
            || lb.x > ha.x + stray
            || la.y > hb.y + stray
            || lb.y > ha.y + stray
            || la.z > hb.z + stray
            || lb.z > ha.z + stray
    };
    // (those of each in reach of the other's box, then each with each)
    let whole = [&all[0], &all[1]].map(|a| box_of(&a.concat()));
    let near = [0, 1].map(|k| -> Vec<([Vec3; 3], [Vec3; 2])> {
        let boxed = all[k].iter().map(|t| (*t, box_of(t)));
        boxed.filter(|(_, b)| !apart(b, &whole[1 - k])).collect()
    });
    let (some, others) = (&near[0], &near[1]);
    some.iter().any(|(s, sb)| {
        let mut close = others.iter().filter(|(_, tb)| !apart(sb, tb));
        close.any(|(t, _)| !parted(s, t, stray))
    })
}

/// Whether a plane passes between the triangles `a` and `b` with room for `gap`.
fn parted(a: &[Vec3; 3], b: &[Vec3; 3], gap: f64) -> bool {
    let sides = |t: &[Vec3; 3]| [t[1] - t[0], t[2] - t[1], t[0] - t[2]];
    let (ea, eb) = (sides(a), sides(b));
    let (na, nb) = (ea[0].cross(ea[1]), eb[0].cross(eb[1]));
    let mut across = vec![na, nb];
    for x in ea {
        across.push(na.cross(x));
        across.extend(eb.iter().map(|y| x.cross(*y)));
    }
    across.extend(eb.iter().map(|y| nb.cross(*y)));
    across.into_iter().any(|n| {
        let long = n.length();
        let span = |t: &[Vec3; 3]| {
            let at = t.map(|p| p.dot(n));
            let most = at.iter().copied().fold(f64::MIN, f64::max);
            (at.iter().copied().fold(f64::MAX, f64::min), most)
        };
        let ((la, ha), (lb, hb)) = (span(a), span(b));
        long > 0.0 && (la - hb).max(lb - ha) > gap * long
    })
}

/// `part` with the seams taken off its bands (cylinders and cones between two rims); `None`
/// where it has none. A seam lies anywhere on its face, and a cut that ends hard by it, or runs
/// along it, meets it for nothing.
fn unseamed(part: &Part) -> Option<Part> {
    let size = part.bounds().map(|(lo, hi)| (hi - lo).length())?;
    let mut any = false;
    let bare = |f: &Face| -> Option<Vec<Loop>> {
        if !matches!(f.surface, Surface::Cylinder { .. } | Surface::Cone { .. }) {
            return None;
        }
        let [one] = f.loops.as_slice() else {
            return None;
        };
        if one.coedges.iter().any(|ce| ce.edge.is_degenerate()) {
            return None;
        }
        let whole = without_seams(f, vec![f.loops.clone()], size);
        <[_; 1]>::try_from(whole)
            .ok()
            .map(|[loops]| loops)
            .filter(|l| l.len() == 2)
    };
    let faces: Vec<Face> = (part.faces.iter())
        .map(|f| match bare(f) {
            Some(loops) => {
                any = true;
                Face { loops, ..f.clone() }
            }
            None => f.clone(),
        })
        .collect();
    any.then(|| Part {
        faces,
        ..part.clone()
    })
}

/// The boolean of two closed solids on their faces themselves; `Err` where that is not
/// taken on (see the module).
pub fn boolean_exact(a: &Part, b: &Part, op: BoolOp) -> Result<Part, Exact> {
    boolean_told(a, b, op, &mut 0.0)
}

/// [`boolean_exact`], adding to `effort` what it took: about a millisecond each on a desktop
/// computer, but told by the sizes of what was looked at, not by the clock. Whether something
/// is tried once more goes by this, so that a model comes out the same on every computer.
pub(crate) fn boolean_told(
    a: &Part,
    b: &Part,
    op: BoolOp,
    effort: &mut f64,
) -> Result<Part, Exact> {
    let mut spent = 0.0;
    let made = tried(a, b, op, &mut spent);
    *effort += spent;
    made
}

fn tried(a: &Part, b: &Part, op: BoolOp, spent: &mut f64) -> Result<Part, Exact> {
    let first = boolean_within(a, b, op, TOL, spent);
    let Err(Exact::Unfit(why)) = first else {
        return first;
    };
    if [TRIANGLES, UNSHARED, CROWDED, NO_EXTENT].contains(&why) {
        return first;
    }
    // once more without seams, then with vertices told apart that lie closer together
    let (x, y) = (unseamed(a), unseamed(b));
    let bare = x.is_some() || y.is_some();
    let (a, b) = (x.as_ref().unwrap_or(a), y.as_ref().unwrap_or(b));
    for tol in [TOL, 0.1 * TOL].into_iter().skip(usize::from(!bare)) {
        // (on a heavy part each try is slow, and the mesh takes what they leave)
        if *spent > 5000.0 {
            break;
        }
        match boolean_within(a, b, op, tol, spent) {
            Err(Exact::Unfit(why)) => {
                if std::env::var_os("NURBIX_EXACT_DEBUG").is_some() {
                    eprintln!("exact: nor without seams, within {tol:.0e} ({why})");
                }
            }
            done => return done,
        }
    }
    first
}

/// How near curves of intersection are followed, as a share of the solids' extent.
const TOL: f64 = 2e-6;
const TRIANGLES: &str = "a face of triangles";
const UNSHARED: &str = "an operand's faces do not share their edges";
const CROWDED: &str = "too many faces near each other";
const NO_EXTENT: &str = "an operand without extent";

fn boolean_within(
    a: &Part,
    b: &Part,
    op: BoolOp,
    tol: f64,
    effort: &mut f64,
) -> Result<Part, Exact> {
    let ((a, mut halves), (b, more)) = (a.rings_halved(), b.rings_halved());
    halves.extend(more);
    let (a, b) = (&*a, &*b);
    let parts = [a, b];
    // closed by shared edges: every edge walked twice
    let mut uses: [Uses; 2] = [HashMap::new(), HashMap::new()];
    for (k, part) in parts.iter().enumerate() {
        for (fi, f) in part.faces.iter().enumerate() {
            for ce in f.loops.iter().flat_map(|l| &l.coedges) {
                uses[k]
                    .entry(Arc::as_ptr(&ce.edge))
                    .or_default()
                    .push((fi, ce.forward));
            }
        }
        if part.faces.is_empty() || uses[k].values().any(|u| u.len() != 2) {
            return Err(Exact::Unfit(UNSHARED));
        }
    }
    let (work, subs) = cut_up(a, b, uses, tol, effort)?;
    let size = work.size;
    // every face's rings: the cuts inside each face (walked both ways on it), and the faces
    // any cut lies on
    let mut on_face: [HashMap<usize, Vec<usize>>; 2] = [HashMap::new(), HashMap::new()];
    let mut touched: [std::collections::HashSet<usize>; 2] = Default::default();
    for (c, cut) in work.cuts.iter().enumerate() {
        for k in 0..2 {
            touched[k].extend(cut.on[k].iter().copied());
            if let [face] = cut.on[k].as_slice() {
                on_face[k].entry(*face).or_default().push(c);
            }
        }
    }
    let none = Vec::new();
    let mut all: [Vec<Vec<Ring>>; 2] = [Vec::new(), Vec::new()];
    for k in 0..2 {
        for index in 0..parts[k].faces.len() {
            let cuts = on_face[k].get(&index).unwrap_or(&none);
            all[k].push(rings(&work, &subs, k, index, cuts)?);
        }
    }
    // sides pass across the solids' own edges; a set no cut reaches asks the other solid
    for k in 0..2 {
        let mut other = Sounding::new(parts[1 - k]);
        let mut probe = |samples: &[Vec3]| -> Result<Side, Exact> {
            let (other, apart) = other.at(samples)?;
            // the points furthest from the other's surface have the say
            let mut far: Vec<(f64, Vec3)> =
                apart.into_iter().zip(samples.iter().copied()).collect();
            far.sort_by(|x, y| y.0.total_cmp(&x.0));
            far.truncate(3);
            let within = far
                .iter()
                .filter(|(_, p)| crate::features::inside(other, *p))
                .count();
            Ok(if 2 * within > far.len() {
                Side::In
            } else {
                Side::Out
            })
        };
        sides(k, &mut all[k], &touched[k], &mut probe)?;
    }
    // the pieces wanted
    // (where faces of the two lie on one another the first solid's is the one kept: both
    // facing one way bound a union and an intersection, facing each other what is left
    // of the first when the second is taken away)
    let keeps = |k: usize, side: Side| {
        matches!(
            (op, k, side),
            (BoolOp::Union, _, Side::Out)
                | (BoolOp::Intersect, _, Side::In)
                | (BoolOp::Subtract, 0, Side::Out)
                | (BoolOp::Subtract, 1, Side::In)
                | (BoolOp::Union | BoolOp::Intersect, 0, Side::OnSame)
                | (BoolOp::Subtract, 0, Side::OnOpposed)
        )
    };
    let turn = matches!(op, BoolOp::Subtract);
    let mut faces: Vec<Face> = Vec::new();
    for k in 0..2 {
        // the faces of the solid that lie on one surface facing one way are one face cut
        // into several by the solid's own edges (a ball's two halves): where a cut reaches
        // one of them, their pieces are joined over those edges like over a seam
        let n = parts[k].faces.len();
        let mut class: Vec<usize> = (0..n).collect();
        for &i in &touched[k] {
            let fi = &parts[k].faces[i];
            for j in 0..n {
                let fj = &parts[k].faces[j];
                if j != i && one_way(fi, fj, size) {
                    let (mut x, mut y) = (i, j);
                    while class[x] != x {
                        x = class[x];
                    }
                    while class[y] != y {
                        y = class[y];
                    }
                    class[x.max(y)] = x.min(y);
                }
            }
        }
        let root = |mut x: usize| {
            while class[x] != x {
                x = class[x];
            }
            x
        };
        let cut_class: std::collections::HashSet<usize> =
            touched[k].iter().map(|i| root(*i)).collect();
        let mut gathered: Vec<(usize, Vec<Vec<Loop>>)> = Vec::new();
        for (index, rs) in std::mem::take(&mut all[k]).into_iter().enumerate() {
            let f = &parts[k].faces[index];
            let whole = !touched[k].contains(&index);
            let total = rs.len();
            let kept: Vec<Vec<CoEdge>> = rs
                .into_iter()
                .filter(|r| r.inside.is_some_and(|side| keeps(k, side)))
                .map(|r| without_spurs(r.coedges))
                .filter(|r| !r.is_empty())
                .collect();
            if kept.is_empty() {
                continue;
            }
            let pieces: Vec<Vec<Loop>> = if whole {
                if kept.len() != total {
                    if std::env::var_os("NURBIX_EXACT_DEBUG").is_some() {
                        eprintln!(
                            "exact: face {index} of solid {k} uncut but in pieces kept and not"
                        );
                    }
                    return Err(Exact::Unfit("a piece on both sides of the other solid"));
                }
                vec![kept.into_iter().map(|coedges| Loop { coedges }).collect()]
            } else {
                regions(f, kept, size)?
            };
            let r = root(index);
            if cut_class.contains(&r) {
                match gathered.iter_mut().find(|(c, _)| *c == r) {
                    Some((_, list)) => list.extend(pieces),
                    None => gathered.push((r, pieces)),
                }
            } else {
                gathered.push((index, pieces));
            }
        }
        for (index, pieces) in gathered {
            let f = &parts[k].faces[index];
            let pieces = if cut_class.contains(&index) {
                without_seams(f, pieces, size)
            } else {
                pieces
            };
            for loops in pieces {
                let face = Face {
                    surface: f.surface.clone(),
                    same_sense: f.same_sense,
                    loops,
                };
                faces.push(if turn && k == 1 { turned(face) } else { face });
            }
        }
    }
    if faces.is_empty() {
        // (nothing is left of the first solid only where it lies in the second)
        let slack = 1e-3 * size;
        let (Some((alo, ahi)), Some((blo, bhi))) = (a.bounds(), b.bounds()) else {
            return Err(Exact::Unfit(NO_EXTENT));
        };
        let within = alo.x >= blo.x - slack
            && alo.y >= blo.y - slack
            && alo.z >= blo.z - slack
            && ahi.x <= bhi.x + slack
            && ahi.y <= bhi.y + slack
            && ahi.z <= bhi.z + slack;
        return Err(match op {
            BoolOp::Intersect => Exact::Empty,
            BoolOp::Subtract if within => Exact::Empty,
            _ => Exact::Unfit("nothing is left where something must be"),
        });
    }
    join_edges(
        &mut faces,
        work.cuts.iter().map(|c| Arc::as_ptr(&c.edge)).collect(),
        size,
    );
    crate::topo::rings_whole(&mut faces, &halves);
    // closed, and of a volume the operands allow (the three tessellated side by side)
    let measured = |part: &Part| -> Option<f64> {
        let (mut mesh, report) = tessellate_part(part, &TessParams::for_part(part));
        mesh.weld(1e-7 * size);
        (report.failed_faces == 0 && mesh.is_watertight()).then(|| mesh.signed_volume())
    };
    let (volume, (va, vb)) = rayon::join(
        || sound(&faces, size),
        || rayon::join(|| measured(a), || measured(b)),
    );
    let Some(volume) = volume else {
        return Err(Exact::Unfit("the result does not close up"));
    };
    let (Some(va), Some(vb)) = (va, vb) else {
        return Err(Exact::Unfit("an operand could not be tessellated"));
    };
    let slack = 5e-3 * (va + vb);
    let (least, most) = match op {
        BoolOp::Union => (va.max(vb), va + vb),
        BoolOp::Intersect => (0.0, va.min(vb)),
        BoolOp::Subtract => (va - vb, va),
        BoolOp::Imprint => (va, va),
    };
    let result = Part {
        name: a.name.clone(),
        faces,
        color: a.color,
        ..Default::default()
    };
    if volume < least - slack || volume > most + slack {
        // (the triangles of a round solid hold less than it does, more or less so as they are
        // coarser or finer: the volumes through the surfaces have the last word)
        let exactly = |part: &Part| {
            let (mesh, tags, _) =
                crate::tess::tessellate_part_tagged(part, &TessParams::for_part(part));
            crate::massprops::mass_props(part, &mesh, &tags).volume
        };
        let (volume, va, vb) = (exactly(&result), exactly(a), exactly(b));
        let (least, most) = match op {
            BoolOp::Union => (va.max(vb), va + vb),
            BoolOp::Intersect => (0.0, va.min(vb)),
            BoolOp::Subtract => (va - vb, va),
            BoolOp::Imprint => (va, va),
        };
        let slack = 1e-3 * (va + vb);
        if volume < least - slack || volume > most + slack {
            return Err(Exact::Unfit(
                "the result's volume is not one the operands allow",
            ));
        }
    }
    Ok(result)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geom::Frame;
    use crate::primitives::{box_part, cylinder_part_in, sphere_part, torus_part};
    use crate::xform::Xform;
    use std::f64::consts::PI;

    const X: Vec3 = Vec3::new(1.0, 0.0, 0.0);
    const Y: Vec3 = Vec3::new(0.0, 1.0, 0.0);
    const Z: Vec3 = Vec3::new(0.0, 0.0, 1.0);

    fn moved(p: Part, x: f64, y: f64, z: f64) -> Part {
        p.transformed(&Xform::translation(Vec3::new(x, y, z)))
    }

    fn volume(p: &Part) -> f64 {
        let params = TessParams {
            deflection: 2e-4,
            max_angle: 0.05,
            refine: true,
        };
        let (mut m, rep) = tessellate_part(p, &params);
        assert_eq!(rep.failed_faces, 0);
        m.weld(1e-7);
        assert!(m.is_watertight());
        m.signed_volume()
    }

    fn all(a: &Part, b: &Part) -> [Result<Part, Exact>; 3] {
        [BoolOp::Union, BoolOp::Intersect, BoolOp::Subtract].map(|op| boolean_exact(a, b, op))
    }

    #[test]
    fn a_ring_cut_through_a_tube_leaves_its_core() {
        // (the core's face lies in the hole of the tube's: an island)
        let tall = |r: f64, z: f64, h: f64| {
            cylinder_part_in(Frame::new(Vec3::new(0.0, 0.0, z), Z, X), r, h)
        };
        let tube = boolean_exact(
            &tall(20.0, 0.0, 60.0),
            &tall(18.0, -10.0, 80.0),
            BoolOp::Subtract,
        );
        let tube = tube.unwrap();
        for turn in [0.0f64, 1.0, 2.0, 5.0] {
            let d = Vec3::new(turn.cos(), turn.sin(), 0.0);
            let across = Frame::new(d * 10.0 + Z * 30.0, d, Z);
            let (wide, core) = (
                cylinder_part_in(across, 6.0, 20.0),
                cylinder_part_in(
                    Frame {
                        o: across.o - d,
                        ..across
                    },
                    4.0,
                    22.0,
                ),
            );
            let ring = boolean_exact(&wide, &core, BoolOp::Subtract).unwrap();
            let cut = boolean_exact(&tube, &ring, BoolOp::Subtract).unwrap();
            let common = boolean_exact(&tube, &ring, BoolOp::Intersect).unwrap();
            assert_eq!(cut.faces.len(), 8);
            let off = volume(&cut) + volume(&common) - volume(&tube);
            assert!(off.abs() < 0.05, "{off}");
        }
    }

    #[test]
    fn a_pin_through_a_cube() {
        let cube = box_part(10.0, 10.0, 10.0);
        let pin = cylinder_part_in(Frame::new(Vec3::new(5.0, 5.0, -2.0), Z, X), 3.0, 14.0);
        let [union, common, cut] = all(&cube, &pin);
        let core = PI * 9.0 * 10.0;
        let (union, common, cut) = (union.unwrap(), common.unwrap(), cut.unwrap());
        assert!(
            (volume(&cut) - (1000.0 - core)).abs() < 0.05,
            "{}",
            volume(&cut)
        );
        assert!((volume(&common) - core).abs() < 0.05, "{}", volume(&common));
        assert!((volume(&union) - (1000.0 + PI * 9.0 * 4.0)).abs() < 0.05);
        // the cube with its hole: six faces and the hole's wall, the rims exact circles
        assert_eq!(cut.faces.len(), 7);
        let circles = cut
            .edges()
            .iter()
            .filter(|e| matches!(e.curve, crate::geom::Curve::Circle { .. }))
            .count();
        assert_eq!(circles, 2);
        assert_eq!(common.faces.len(), 3);
    }

    #[test]
    fn cubes_that_overlap_at_a_corner() {
        let a = box_part(10.0, 10.0, 10.0);
        let b = moved(box_part(10.0, 10.0, 10.0), 4.0, 3.0, 6.0);
        let [union, common, cut] = all(&a, &b);
        let shared = 6.0 * 7.0 * 4.0;
        let common = common.unwrap();
        assert_eq!(common.faces.len(), 6);
        assert!((volume(&common) - shared).abs() < 1e-6);
        assert!((volume(&union.unwrap()) - (2000.0 - shared)).abs() < 1e-6);
        let cut = cut.unwrap();
        assert!((volume(&cut) - (1000.0 - shared)).abs() < 1e-6);
        assert_eq!(cut.faces.len(), 9);
        // every edge a line: nothing of the cut follows triangles
        assert!(cut
            .edges()
            .iter()
            .all(|e| matches!(e.curve, crate::geom::Curve::Line { .. })));
    }

    #[test]
    fn round_solids() {
        // a ball on the corner of a cube (its equator off the cube's faces)
        let cube = box_part(10.0, 10.0, 10.0);
        let ball = moved(sphere_part(4.0), 10.0, 10.0, 9.0);
        let [union, common, cut] = all(&cube, &ball);
        let (vu, vc, vd) = (
            volume(&union.unwrap()),
            volume(&common.unwrap()),
            volume(&cut.unwrap()),
        );
        let vb = 4.0 / 3.0 * PI * 64.0;
        assert!((vu + vc - 1000.0 - vb).abs() < 0.05, "{vu} {vc}");
        assert!((vd + vc - 1000.0).abs() < 0.05, "{vd} {vc}");
        // (an eighth of the ball and a slab of a quarter of it below its equator)
        let quarter_slab = PI * (16.0 - 1.0 / 3.0) / 4.0;
        assert!((vc - (vb / 8.0 + quarter_slab)).abs() < 0.02, "{vc}");
        // two cylinders across each other, the thin one right through the thick one
        let thick = cylinder_part_in(Frame::new(Vec3::new(0.0, 0.0, -6.0), Z, X), 3.0, 12.0);
        let thin = cylinder_part_in(Frame::new(Vec3::new(-6.0, 0.0, 0.0), X, Y), 1.5, 12.0);
        let [union, common, cut] = all(&thick, &thin);
        let (vu, vc, vd) = (
            volume(&union.unwrap()),
            volume(&common.unwrap()),
            volume(&cut.unwrap()),
        );
        let (va, vb) = (PI * 9.0 * 12.0, PI * 2.25 * 12.0);
        assert!((vu + vc - va - vb).abs() < 0.05, "{vu} {vc}");
        assert!((vd + vc - va).abs() < 0.05, "{vd} {vc}");
        assert!(vc > 0.9 * PI * 2.25 * 6.0 && vc < PI * 2.25 * 6.0);
        // a ball in the tube of a ring
        let ring = torus_part(8.0, 3.0);
        let ball = moved(sphere_part(4.0), 9.5, 2.0, 1.0);
        let [union, common, cut] = all(&ring, &ball);
        let (vu, vc, vd) = (
            volume(&union.unwrap()),
            volume(&common.unwrap()),
            volume(&cut.unwrap()),
        );
        // (against the operands as the same triangles measure them)
        let (va, vb) = (volume(&ring), volume(&ball));
        assert!(
            (va - 2.0 * PI * PI * 8.0 * 9.0).abs() < 0.5
                && (vb - 4.0 / 3.0 * PI * 64.0).abs() < 0.2
        );
        assert!((vu + vc - va - vb).abs() < 0.1, "{vu} {vc} {va} {vb}");
        assert!((vd + vc - va).abs() < 0.1, "{vd} {vc}");
        assert!(vc > 100.0 && vc < vb);
    }

    #[test]
    fn solids_apart_and_one_in_another() {
        let cube = box_part(10.0, 10.0, 10.0);
        let far = moved(sphere_part(2.0), 30.0, 0.0, 0.0);
        let [union, common, cut] = all(&cube, &far);
        assert_eq!(common.unwrap_err(), Exact::Empty);
        assert_eq!(union.unwrap().faces.len(), 8);
        assert_eq!(cut.unwrap().faces.len(), 6);
        let within = moved(sphere_part(2.0), 5.0, 5.0, 5.0);
        let [union, common, cut] = all(&cube, &within);
        assert_eq!(union.unwrap().faces.len(), 6);
        assert_eq!(common.unwrap().faces.len(), 2);
        let hollow = cut.unwrap();
        assert_eq!(hollow.faces.len(), 8);
        assert!((volume(&hollow) - (1000.0 - 4.0 / 3.0 * PI * 8.0)).abs() < 0.02);
    }

    #[test]
    fn a_boss_standing_on_a_face_and_a_pocket_flush_with_it() {
        let a = box_part(10.0, 10.0, 10.0);
        // a small cube standing on the first: its bottom on the first's top, facing it
        let boss = moved(box_part(4.0, 4.0, 4.0), 3.0, 3.0, 10.0);
        let [union, common, cut] = all(&a, &boss);
        let union = union.unwrap();
        assert!((volume(&union) - 1064.0).abs() < 1e-6);
        // the top has the boss's foot for a hole; no face is left between the two
        assert_eq!(union.faces.len(), 11);
        assert_eq!(common.unwrap_err(), Exact::Empty);
        let cut = cut.unwrap();
        assert!((volume(&cut) - 1000.0).abs() < 1e-6);
        assert_eq!(
            cut.faces.len(),
            6,
            "the first as it was, its top whole again"
        );
        // sunk into the first, its top flush with the first's: both tops face one way
        let pocket = moved(box_part(4.0, 4.0, 4.0), 3.0, 3.0, 6.0);
        let [union, common, cut] = all(&a, &pocket);
        let union = union.unwrap();
        assert!((volume(&union) - 1000.0).abs() < 1e-6);
        assert_eq!(union.faces.len(), 6);
        let common = common.unwrap();
        assert!((volume(&common) - 64.0).abs() < 1e-6);
        assert_eq!(common.faces.len(), 6);
        let cut = cut.unwrap();
        assert!((volume(&cut) - 936.0).abs() < 1e-6);
        assert_eq!(cut.faces.len(), 11);
        assert!(cut
            .edges()
            .iter()
            .all(|e| matches!(e.curve, crate::geom::Curve::Line { .. })));
    }

    #[test]
    fn cubes_side_by_side_that_share_planes_and_edges() {
        // the second moved half its width along x: four of its faces on the first's planes,
        // its edges along the first's and across them
        let a = box_part(10.0, 10.0, 10.0);
        let b = moved(box_part(10.0, 10.0, 10.0), 5.0, 0.0, 0.0);
        let [union, common, cut] = all(&a, &b);
        assert!((volume(&union.unwrap()) - 1500.0).abs() < 1e-6);
        let common = common.unwrap();
        assert!((volume(&common) - 500.0).abs() < 1e-6);
        assert_eq!(common.faces.len(), 6);
        let cut = cut.unwrap();
        assert!((volume(&cut) - 500.0).abs() < 1e-6);
        assert_eq!(cut.faces.len(), 6);
        // overhanging at a corner too: flush on top, out over two sides
        let b = moved(box_part(10.0, 10.0, 6.0), 6.0, 7.0, 4.0);
        let [union, common, cut] = all(&a, &b);
        let shared = 4.0 * 3.0 * 6.0;
        assert!((volume(&union.unwrap()) - (1000.0 + 600.0 - shared)).abs() < 1e-6);
        assert!((volume(&common.unwrap()) - shared).abs() < 1e-6);
        assert!((volume(&cut.unwrap()) - (1000.0 - shared)).abs() < 1e-6);
        // the very same cube
        let [union, common, cut] = all(&a, &a.clone());
        assert_eq!(union.unwrap().faces.len(), 6);
        assert!((volume(&common.unwrap()) - 1000.0).abs() < 1e-6);
        assert_eq!(cut.unwrap_err(), Exact::Empty);
    }

    #[test]
    fn a_round_boss_on_a_face_and_a_round_pocket() {
        let a = box_part(10.0, 10.0, 10.0);
        let post = cylinder_part_in(Frame::new(Vec3::new(5.0, 5.0, 10.0), Z, X), 2.0, 5.0);
        let [union, common, cut] = all(&a, &post);
        let union = union.unwrap();
        assert!((volume(&union) - (1000.0 + PI * 4.0 * 5.0)).abs() < 0.02);
        // six faces of the cube, the post's wall and its top; its foot is a hole in the top
        assert_eq!(union.faces.len(), 8);
        assert_eq!(common.unwrap_err(), Exact::Empty);
        assert_eq!(cut.unwrap().faces.len(), 6);
        // a blind bore from the top: the tool's top flush with the cube's
        let bore = cylinder_part_in(Frame::new(Vec3::new(5.0, 5.0, 4.0), Z, X), 2.0, 6.0);
        let [union, common, cut] = all(&a, &bore);
        assert_eq!(union.unwrap().faces.len(), 6);
        assert!((volume(&common.unwrap()) - PI * 4.0 * 6.0).abs() < 0.02);
        let cut = cut.unwrap();
        assert!((volume(&cut) - (1000.0 - PI * 4.0 * 6.0)).abs() < 0.02);
        assert_eq!(cut.faces.len(), 8);
    }

    /// A round solid a twentieth of a millimetre inside another: no face of the two meets, and
    /// chords as wide as a display's would tell some of it to be outside.
    #[test]
    fn a_round_solid_just_inside_another() {
        let pipe = |r: f64, z: f64, h: f64| {
            cylinder_part_in(Frame::new(Vec3::new(0.0, 0.0, z), Z, X), r, h)
        };
        let (inner, outer) = (pipe(40.0, 0.05, 99.9), pipe(40.05, 0.0, 100.0));
        for turn in [0.0, 0.03, 0.1] {
            let inner = inner.transformed(&Xform::rotation_about(Z, turn));
            let [union, common, cut] = all(&inner, &outer);
            assert_eq!(union.unwrap().faces.len(), 3);
            assert_eq!(common.unwrap().faces.len(), 3);
            assert_eq!(cut.unwrap_err(), Exact::Empty);
        }
    }

    /// Two faces of one solid on one plane, one facing up and one down (a step up on one side,
    /// one down on the other), both cut by a drill: each stays a face of its own, facing its way.
    #[test]
    fn faces_on_one_plane_that_face_apart() {
        let block = box_part(30.0, 10.0, 20.0);
        let above = moved(box_part(12.0, 14.0, 20.0), 20.0, -2.0, 10.0);
        let below = moved(box_part(12.0, 14.0, 12.0), -2.0, -2.0, -2.0);
        let body = boolean_exact(&block, &above, BoolOp::Subtract).unwrap();
        let body = boolean_exact(&body, &below, BoolOp::Subtract).unwrap();
        assert!((volume(&body) - 4000.0).abs() < 1e-6);
        for x in [5.0, 25.0] {
            let drill = cylinder_part_in(Frame::new(Vec3::new(x, 5.0, -5.0), Z, X), 2.0, 40.0);
            let cut = boolean_exact(&body, &drill, BoolOp::Subtract).unwrap();
            assert!((volume(&cut) - (4000.0 - PI * 4.0 * 10.0)).abs() < 0.05);
        }
    }
}
