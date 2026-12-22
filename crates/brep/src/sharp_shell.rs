//! Shells whose cavity has other faces meeting than the solid does: a wall thicker than the
//! step beside it, a boss cut by a hole. (Where the same faces meet, [`crate::shell`] moves
//! them in one by one.)
//!
//! Each kept face gets a slab: its points moved in by up to the wall's thickness `t`, the face
//! first taken on past its borders. Past a convex edge by a little, so that the slabs of the
//! two faces lie over each other there rather than touch in a line (what lies past the edge is
//! outside the solid, or in the other face's wall); past a concave edge as far as the two
//! moved faces' meeting, so that the corner between the slabs is filled out sharp, as moving
//! the faces does. Out of the solid it goes a little too, so that no two faces coincide. The
//! cavity is the solid with the slabs taken away one after another, and
//! the shell the solid less the cavity. Its faces are the solid's, moved in.
//!
//! Faces: planes bordered by lines and circles; cylinders bordered by lines along their axis
//! and circles across it (whole, or what another feature leaves of one); whole cones and spheres between rims
//! about one axis, or closed at the tip or pole.

use crate::boolean::{boolean, boolean_allowing_open, BoolError};
use crate::geom::{Curve, Frame, Surface};
use crate::primitives::cylinder_part_in;
use crate::profile::{extrude, revolve, Loop2, Profile, ProfileAxis, Seg2, P2};
use crate::round_shell::{outward, seams, unit, whole_rims, RoundShellError};
use crate::shell::{carrier, intersect};
use crate::topo::{CoEdge, Edge, Face, Loop, Part};
use nurbix_mesh::csg::BoolOp;
use nurbix_nurbs::Vec3;
use std::collections::HashMap;
use std::f64::consts::{FRAC_PI_2, TAU};
use std::sync::Arc;

type Made<T> = Result<T, RoundShellError>;

fn no<T>(why: &'static str) -> Made<T> {
    Err(RoundShellError::Unsupported(why))
}

/// How a face's slab ends at one of its edges.
#[derive(Clone, Copy, Debug)]
enum Past {
    /// This far past it, along the face.
    By(f64),
    /// Where the two moved faces meet, seen from the middle of the edge (`from`, `to`), and
    /// the other face.
    To(Vec3, Vec3, usize),
    /// On the other face's own surface: an open one's, whose outline the opening keeps.
    On(usize),
}

/// A border of a cylinder face laid out flat (angle, height), the face on its left.
struct Border {
    /// Along the axis, not round it.
    upright: bool,
    /// The angle (or the height) it is moved to.
    at: f64,
    /// The angle it is moved to on the side out of the solid.
    out: f64,
    from: P2,
    to: P2,
}

struct Solid<'a> {
    part: &'a Part,
    t: f64,
    size: f64,
    /// The faces of each edge, with its way in each.
    users: HashMap<*const Edge, Vec<(usize, bool)>>,
    open: &'a [usize],
    /// How far the slabs go where any little way will do, as a part of `t`: the same for
    /// every face, and how much more from one face to the next.
    reach: (f64, f64),
}

impl Solid<'_> {
    /// How face `f`'s slab ends at `e`.
    fn past(&self, f: usize, e: &Arc<Edge>) -> Made<Past> {
        let us = &self.users[&Arc::as_ptr(e)];
        let &[a, b] = us.as_slice() else {
            return no("an edge not between two faces");
        };
        let ((_, fwd), (g, _)) = if a.0 == f { (a, b) } else { (b, a) };
        let (ta, tb) = e.range();
        let tm = 0.5 * (ta + tb);
        let m = e.curve.point(tm);
        let along = unit(e.curve.tangent(tm)) * if (tb >= ta) == fwd { 1.0 } else { -1.0 };
        let (n, k) = (outward(self.part, f, m), outward(self.part, g, m));
        let little = Past::By(self.over(f));
        if n.cross(k).length() < 1e-4 {
            let (sf, sg) = (&self.part.faces[f].surface, &self.part.faces[g].surface);
            return match n.dot(k) > 0.0 && crate::fillet::same_surface(sf, sg, 1e-9 * self.size) {
                true => Ok(little),
                false => no("faces that run on into each other"),
            };
        }
        let into = n.cross(along);
        if k.dot(into) < 0.0 {
            return Ok(little);
        }
        if self.open.contains(&g) {
            // the opening's own outline
            return Ok(Past::On(g));
        }
        // At a square corner (or one more closed) one of the two slabs fills it alone. The other
        // stops half way, inside the first, so that their ends do not lie on each other: a flat
        // face's, whose end would be curved, or else the later one's.
        let rank = |x: usize| {
            let flat = matches!(self.part.faces[x].surface, Surface::Plane(_));
            (flat, x)
        };
        if n.dot(k) < 1e-9 && rank(f) > rank(g) {
            return Ok(Past::By(0.5 * self.t));
        }
        // the moved faces' meeting: from the tangent planes', brought onto both
        let t = self.t;
        let first = m - (n + k) * (t / (1.0 + n.dot(k)).max(1e-3));
        let mut x = first;
        let mut hints = [None, None];
        for _ in 0..40 {
            let mut gap = |i: usize, face: usize| {
                let s = &self.part.faces[face];
                let (u, v) = s.surface.inverse(x, hints[i]);
                hints[i] = Some((u, v));
                let n = s.surface.normal(u, v) * if s.same_sense { 1.0 } else { -1.0 };
                ((x - s.surface.point(u, v)).dot(n) + t, n)
            };
            let ((ga, na), (gb, nb)) = (gap(0, f), gap(1, g));
            let gt = (x - m).dot(along);
            let det = na.dot(nb.cross(along));
            if det.abs() < 1e-6 {
                break;
            }
            let step =
                (nb.cross(along) * ga + along.cross(na) * gb + na.cross(nb) * gt) * (-1.0 / det);
            x += step;
            if step.length() < 1e-13 * self.size {
                if (x - m).length() > 10.0 * t {
                    return no("a corner too sharp");
                }
                return Ok(Past::To(m, x, g));
            }
        }
        // (a face that vanishes when it is moved: by the tangent planes)
        Ok(Past::To(m, first, g))
    }

    /// How far out of the solid face `f`'s slab goes.
    fn over(&self, f: usize) -> f64 {
        (self.reach.0 + self.reach.1 * (f % 7) as f64) * self.t
    }

    /// The radii a round face's slab lies between (0 where it closes on the axis).
    fn between(&self, f: usize, r: f64) -> (f64, f64) {
        match self.part.faces[f].same_sense {
            true => ((r - self.t).max(0.0), r + self.over(f)),
            false => ((r - self.over(f)).max(0.5 * r), r + self.t),
        }
    }

    /// Face `f`'s slab.
    fn slab(&self, f: usize) -> Made<Part> {
        match &self.part.faces[f].surface {
            Surface::Plane(_) => self.flat(f),
            Surface::Cylinder { .. } => self.rolled(f),
            Surface::Cone { .. } | Surface::Sphere { .. } => self.turned(f),
            _ => no("a face of a kind not moved"),
        }
    }

    /// A flat face's slab.
    fn flat(&self, fi: usize) -> Made<Part> {
        let f = &self.part.faces[fi];
        let Surface::Plane(fr) = &f.surface else {
            return no("not a plane");
        };
        let n = unit(fr.z) * if f.same_sense { 1.0 } else { -1.0 };
        let frame = Frame::new(fr.o, n, fr.x);
        let flat = |p: Vec3| {
            let l = frame.local(p);
            [l.x, l.y]
        };
        let mut loops = Vec::new();
        for l in &f.loops {
            // each border, the face on its left, and how far to the right it goes
            let mut segs: Vec<(Seg2, f64)> = Vec::new();
            for ce in &l.coedges {
                let e = &ce.edge;
                let (a, b) = if ce.forward {
                    (e.start, e.end)
                } else {
                    (e.end, e.start)
                };
                let by = match self.past(fi, e)? {
                    Past::On(_) => 0.0,
                    Past::By(d) => d,
                    Past::To(m, x, _) => {
                        let (ta, tb) = e.range();
                        let way = if (tb >= ta) == ce.forward { 1.0 } else { -1.0 };
                        let along = unit(e.curve.tangent(0.5 * (ta + tb))) * way;
                        (x - m).dot(along.cross(n))
                    }
                };
                let seg = match &e.curve {
                    Curve::Line { .. } => Seg2::Line {
                        a: flat(a),
                        b: flat(b),
                    },
                    Curve::Circle { frame: c, radius } => {
                        let (ta, tb) = e.range();
                        let turn = if ce.forward { tb - ta } else { ta - tb };
                        let turn = turn * unit(c.z).dot(n).signum();
                        let (o, p) = (flat(c.o), flat(a));
                        let a0 = (p[1] - o[1]).atan2(p[0] - o[0]);
                        Seg2::Arc {
                            center: o,
                            r: *radius,
                            a0,
                            a1: a0 + turn,
                        }
                    }
                    _ => return no("a flat face with a border neither straight nor round"),
                };
                segs.push((seg, by));
            }
            loops.push(moved_loop(&segs)?);
        }
        let mut loops = loops.into_iter();
        let Some(mut outer) = loops.next() else {
            return no("a face without a border");
        };
        let mut holes: Vec<Loop2> = loops.collect();
        // (the loop round the others first)
        for h in &mut holes {
            if h.signed_area().abs() > outer.signed_area().abs() {
                std::mem::swap(h, &mut outer);
            }
        }
        let frame = Frame {
            o: frame.o + n * self.over(fi),
            ..frame
        };
        extrude(&Profile { outer, holes }, &frame, -self.t - self.over(fi))
            .map_err(|_| RoundShellError::Unsupported("a flat face's slab"))
    }

    /// A cylinder face's slab: the face with its borders moved, its copy moved in, and flat
    /// sides between them.
    fn rolled(&self, fi: usize) -> Made<Part> {
        let f = &self.part.faces[fi];
        let Surface::Cylinder { frame, radius: r } = &f.surface else {
            return no("not a cylinder");
        };
        let (z, r) = (unit(frame.z), *r);
        let frame = Frame::new(frame.o, z, frame.x);
        let round = |a: f64| frame.x * a.cos() + frame.y * a.sin();
        let place = |p: Vec3| {
            let l = frame.local(p);
            (l.y.atan2(l.x), l.z)
        };
        let near_to = |a: f64, b: f64| b + (a - b + 0.5 * TAU).rem_euclid(TAU) - 0.5 * TAU;
        let (near, far) = self.between(fi, r);
        // the borders laid out flat, in order: chains that close, round the axis or not
        let twice = seams(f);
        let mut chains: Vec<Vec<Border>> = Vec::new();
        for l in &f.loops {
            let n = l.coedges.len();
            let seam = |i: usize| twice.contains(&Arc::as_ptr(&l.coedges[i % n].edge));
            let first = (0..n).find(|&i| seam(i)).map_or(0, |i| i + 1);
            let mut chain: Vec<Border> = Vec::new();
            for i in first..first + n {
                if seam(i) {
                    chains.push(std::mem::take(&mut chain));
                    continue;
                }
                let ce = &l.coedges[i % n];
                let e = &ce.edge;
                let past = self.past(fi, e)?;
                let (ta, tb) = e.range();
                let tm = 0.5 * (ta + tb);
                let m = e.curve.point(tm);
                let way = if (tb >= ta) == ce.forward { 1.0 } else { -1.0 };
                let run = unit(e.curve.tangent(tm)) * way;
                // to the right of the border: away from the face
                let away = run.cross(outward(self.part, fi, m));
                let from = if ce.forward { e.start } else { e.end };
                let to = if ce.forward { e.end } else { e.start };
                let (a, h) = place(from);
                let a = chain.last().map_or(a, |b| near_to(a, b.to[0]));
                let border = match &e.curve {
                    Curve::Line { .. } if run.cross(z).length() < 1e-9 => {
                        let side = away.dot(z.cross(round(a))).signum();
                        let by = match past {
                            Past::On(_) => 0.0,
                            Past::By(d) => d / r,
                            Past::To(m, x, _) => near_to(place(x).0, place(m).0) - place(m).0,
                        };
                        let by = if let Past::By(_) = past {
                            by * side
                        } else {
                            by
                        };
                        // The slab's side goes from the meeting out to half way into the other
                        // face's slab, or along the open one: a side toward the axis would cut
                        // past that slab, or leave some of its own.
                        let (kept, moved) = if f.same_sense {
                            (far, near)
                        } else {
                            (near, far)
                        };
                        // the turn from the border to where the other face is that deep
                        let turned_to = |g: usize, radius: f64, deep: f64| {
                            let gap = |by: f64| {
                                let p = frame.o + round(a + by) * radius + z * place(m).1;
                                let s = &self.part.faces[g].surface;
                                let (u, v) = s.inverse(p, None);
                                (s.point(u, v) - p).dot(outward(self.part, g, p)) - deep
                            };
                            let step = 0.05 * (self.t / r).min(1.0);
                            let (mut lo, mut hi) = (1..200)
                                .flat_map(|k| [step * k as f64, -step * k as f64])
                                .map(|x| (x - step * x.signum(), x))
                                .find(|(x, y)| (gap(*x) <= 0.0) != (gap(*y) <= 0.0))?;
                            let low = gap(lo) <= 0.0;
                            for _ in 0..60 {
                                let mid = 0.5 * (lo + hi);
                                if (gap(mid) <= 0.0) == low {
                                    lo = mid;
                                } else {
                                    hi = mid;
                                }
                            }
                            Some(lo)
                        };
                        let ends = match past {
                            Past::By(_) => Some((by, by)),
                            Past::To(_, _, g) => turned_to(g, kept, 0.5 * self.t).map(|o| (by, o)),
                            Past::On(g) => turned_to(g, moved, 0.0).zip(turned_to(g, kept, 0.0)),
                        };
                        let Some((by, out)) = ends else {
                            return no("a piece of a cylinder that ends aslant");
                        };
                        Border {
                            upright: true,
                            at: a + by,
                            out: a + out,
                            from: [a, h],
                            to: [a, place(to).1],
                        }
                    }
                    Curve::Circle { frame: c, .. } if unit(c.z).cross(z).length() < 1e-9 => {
                        let by = match past {
                            Past::On(_) => 0.0,
                            Past::By(d) => d * away.dot(z).signum(),
                            Past::To(m, x, _) => (x - m).dot(z),
                        };
                        let turn = (tb - ta).abs() * run.dot(z.cross(round(place(m).0))).signum();
                        Border {
                            upright: false,
                            at: h + by,
                            out: 0.0,
                            from: [a, h],
                            to: [a + turn, h],
                        }
                    }
                    _ => return no("a cylinder face with a border neither along nor across it"),
                };
                chain.push(border);
            }
            if !chain.is_empty() {
                chains.push(chain);
            }
        }
        chains.retain(|c| !c.is_empty());
        // whole, between two rims
        let rims: Vec<&Border> = chains.iter().flatten().collect();
        let whole = |c: &Vec<Border>| c.iter().all(|b| !b.upright && b.at == c[0].at);
        if chains.len() == 2 && chains.iter().all(whole) {
            let (a, b) = (rims[0].at, chains[1][0].at);
            let base = Frame {
                o: frame.o + z * a.min(b),
                ..frame
            };
            return ring(base, near, far, (a - b).abs());
        }
        if near < 1e-3 * r {
            return no("a piece of a cylinder thinner than the wall");
        }
        // the corners of each chain moved, and the face's two copies with the sides between
        let (kept, moved) = match f.same_sense {
            true => (far, near),
            false => (near, far),
        };
        // (a corner: its angle on the moved side, its height, its angle on the kept side)
        type Corner = [f64; 3];
        let outside = |p: Corner| frame.o + round(p[2]) * kept + z * p[1];
        let inside = |p: Corner| frame.o + round(p[0]) * moved + z * p[1];
        let sense = if f.same_sense { 1.0 } else { -1.0 };
        let mut faces = Vec::new();
        let (mut outer, mut inner) = (Vec::new(), Vec::new());
        for c in &chains {
            let n = c.len();
            let over = c[n - 1].to[0] - c[0].from[0];
            if (over.abs() - TAU).abs() > 1e-6 && over.abs() > 1e-6 {
                return no("a border that does not close");
            }
            let mut corners: Vec<Corner> = Vec::new();
            for i in 0..n {
                // where border i ends and the next begins (one turn on, past the last)
                let (p, q) = (&c[i], &c[(i + 1) % n]);
                let on = if i + 1 == n { over } else { 0.0 };
                match (p.upright, q.upright) {
                    (true, false) => corners.push([p.at, q.at, p.out]),
                    (false, true) => corners.push([q.at + on, p.at, q.out + on]),
                    (true, true) => {
                        corners.push([p.at, p.to[1], p.out]);
                        corners.push([q.at + on, p.to[1], q.out + on]);
                    }
                    (false, false) => {
                        corners.push([p.to[0], p.at, p.to[0]]);
                        corners.push([p.to[0], q.at, p.to[0]]);
                    }
                }
            }
            let same = |a: Corner, b: Corner| {
                ((a[0] - b[0]).abs() + (a[2] - b[2]).abs()) * r + (a[1] - b[1]).abs() < 1e-9 * r
            };
            let back_by = |l: Corner| [l[0] - over, l[1], l[2] - over];
            let on_by = |l: Corner| [l[0] + over, l[1], l[2] + over];
            corners.dedup_by(|a, b| same(*a, *b));
            // (one turn back to where it began)
            let start = back_by(corners[corners.len() - 1]);
            if corners.len() > 1 && same(start, corners[0]) {
                corners.remove(0);
            }
            // (borders that run on into each other are one)
            let mut i = 0;
            while corners.len() > 1 && i < corners.len() {
                let k = corners.len();
                let before = if i == 0 {
                    back_by(corners[k - 1])
                } else {
                    corners[i - 1]
                };
                let after = if i + 1 == k {
                    on_by(corners[0])
                } else {
                    corners[i + 1]
                };
                let p = corners[i];
                let level = |x: usize| {
                    let size = if x == 1 { r } else { 1.0 };
                    (before[x] - p[x]).abs() < 1e-9 * size && (after[x] - p[x]).abs() < 1e-9 * size
                };
                // (a circle keeps one corner)
                if (level(0) && level(2)) || level(1) {
                    corners.remove(i);
                } else {
                    i += 1;
                }
            }
            let k = corners.len();
            let post: Vec<Arc<Edge>> = corners
                .iter()
                .map(|p| {
                    let (a, b) = (outside(*p), inside(*p));
                    Arc::new(Edge::new(Curve::Line { o: a, dir: b - a }, a, b, true))
                })
                .collect();
            let (mut there, mut back) = (Vec::new(), Vec::new());
            for i in 0..k {
                let p = if i == 0 {
                    back_by(corners[k - 1])
                } else {
                    corners[i - 1]
                };
                let q = corners[i];
                let (ip, iq) = ((i + k - 1) % k, i);
                let upright = (p[0] - q[0]).abs().max((p[2] - q[2]).abs()) < 1e-9;
                if !upright && (p[1] - q[1]).abs() > 1e-9 * r {
                    return no("a border that does not follow its face");
                }
                if !upright && (q[0] - p[0]) * (q[2] - p[2]) <= 0.0 {
                    return no("a piece of a cylinder that vanishes");
                }
                let edge = |rad: f64, x: usize, a: Vec3, b: Vec3| {
                    if upright {
                        return Arc::new(Edge::new(Curve::Line { o: a, dir: b - a }, a, b, true));
                    }
                    let curve = Curve::Circle {
                        frame: Frame {
                            o: frame.o + z * p[1],
                            ..frame
                        },
                        radius: rad,
                    };
                    // (a circle's edges rise along it)
                    if q[0] >= p[0] {
                        Arc::new(Edge::spanning(curve, a, b, p[x], q[x]))
                    } else {
                        Arc::new(Edge::spanning(curve, b, a, q[x], p[x]))
                    }
                };
                let rises = upright || q[0] >= p[0];
                let e = edge(kept, 2, post[ip].start, post[iq].start);
                let g = edge(moved, 0, post[ip].end, post[iq].end);
                let on = |e: &Arc<Edge>, forward: bool| CoEdge {
                    edge: e.clone(),
                    forward,
                };
                there.push(on(&e, rises));
                back.push(on(&g, !rises));
                let mid = [0, 1, 2].map(|x| 0.5 * (p[x] + q[x]));
                let run = if upright {
                    z * (q[1] - p[1]).signum()
                } else {
                    z.cross(round(mid[0])) * (q[0] - p[0]).signum()
                };
                let n = if upright {
                    unit(run.cross(outside(mid) - inside(mid)))
                } else {
                    run.cross(round(mid[0]) * sense)
                };
                let loops = if k == 1 {
                    let (a, b) = (
                        Loop {
                            coedges: vec![on(&e, !rises)],
                        },
                        Loop {
                            coedges: vec![on(&g, rises)],
                        },
                    );
                    if kept > moved {
                        vec![a, b]
                    } else {
                        vec![b, a]
                    }
                } else {
                    vec![Loop {
                        coedges: vec![
                            on(&e, !rises),
                            on(&post[ip], true),
                            on(&g, rises),
                            on(&post[iq], false),
                        ],
                    }]
                };
                faces.push(Face {
                    surface: Surface::Plane(Frame::new(outside(mid), n, run)),
                    same_sense: true,
                    loops,
                });
            }
            back.reverse();
            outer.push(Loop { coedges: there });
            inner.push(Loop { coedges: back });
        }
        for (radius, same_sense, loops) in
            [(kept, f.same_sense, outer), (moved, !f.same_sense, inner)]
        {
            faces.push(Face {
                surface: Surface::Cylinder { frame, radius },
                same_sense,
                loops,
            });
        }
        Ok(Part {
            name: "slab".into(),
            faces,
            ..Default::default()
        })
    }

    /// A whole cone's or sphere's slab: its section turned about the axis.
    fn turned(&self, fi: usize) -> Made<Part> {
        let f = &self.part.faces[fi];
        let t = self.t;
        let twice = seams(f);
        let rims: Vec<_> = f
            .loops
            .iter()
            .flat_map(|l| &l.coedges)
            .filter(|c| !c.edge.is_degenerate() && !twice.contains(&Arc::as_ptr(&c.edge)))
            .collect();
        let Some(Curve::Circle { frame: rim, .. }) = rims.first().map(|c| &c.edge.curve) else {
            return no("a face without a circular rim");
        };
        let (o, z) = match &f.surface {
            Surface::Cone { frame, .. } => (frame.o, unit(frame.z)),
            Surface::Sphere { frame, .. } => (frame.o, unit(rim.z)),
            _ => return no("a face of a kind not turned"),
        };
        /// A rim: height and radius, to which side the face lies, and how far past it goes.
        struct Rim {
            at: P2,
            side: f64,
            past: Past,
        }
        let mut arcs = Vec::new();
        let mut level: Vec<Rim> = Vec::new();
        for c in &rims {
            let Curve::Circle { frame: r, radius } = &c.edge.curve else {
                return no("a rim that is not a circle");
            };
            let off = r.o - o;
            let h = off.dot(z);
            if unit(r.z).cross(z).length() > 1e-9 || (off - z * h).length() > 1e-9 * self.size {
                return no("a rim about another axis");
            }
            let (a, b) = c.edge.range();
            arcs.push((h, (b - a).abs()));
            let m = c.edge.curve.point(0.5 * (a + b));
            let way = if (b >= a) == c.forward { 1.0 } else { -1.0 };
            let along = c.edge.curve.tangent(0.5 * (a + b)) * way;
            let side = outward(self.part, fi, m).cross(along).dot(z).signum();
            if !level.iter().any(|l| (l.at[1] - h).abs() < 1e-9 * self.size) {
                level.push(Rim {
                    at: [*radius, h],
                    side,
                    past: self.past(fi, &c.edge)?,
                });
            }
        }
        if whole_rims(&arcs).is_none_or(|w| w.len() != level.len()) || level.len() > 2 {
            return no("a face that does not go all the way round");
        }
        level.sort_by(|a, b| a.at[1].total_cmp(&b.at[1]));
        if let [lo, hi] = level.as_slice() {
            if lo.side < 0.0 || hi.side > 0.0 {
                return no("a face that is not between its rims");
            }
        }
        // a point in the section through the axis
        let flat = |p: Vec3| -> P2 {
            let d = p - o;
            let h = d.dot(z);
            [(d - z * h).length(), h]
        };
        let segs = match &f.surface {
            Surface::Cone {
                radius, semi_angle, ..
            } => {
                let a = level[0].at;
                let tip = [0.0, -radius / semi_angle.tan()];
                let b = level.get(1).map_or(tip, |l| l.at);
                if level.len() == 1 && (b[1] - a[1]) * level[0].side <= 0.0 {
                    return no("a cone open away from its tip");
                }
                let l = (b[0] - a[0]).hypot(b[1] - a[1]);
                let d = [(b[0] - a[0]) / l, (b[1] - a[1]) / l];
                let mut n = [d[1], -d[0]];
                if (n[0] > 0.0) != f.same_sense {
                    n = [-n[0], -n[1]];
                }
                let by = |r: &Rim| match r.past {
                    Past::On(_) => 0.0,
                    Past::By(d) => d,
                    Past::To(m, x, _) => {
                        let (m, x) = (flat(m), flat(x));
                        ((x[0] - m[0]) * d[0] + (x[1] - m[1]) * d[1]).abs()
                    }
                };
                let a = {
                    let s = by(&level[0]);
                    [a[0] - d[0] * s, a[1] - d[1] * s]
                };
                let b = level.get(1).map_or(b, |r| {
                    let s = by(r);
                    [b[0] + d[0] * s, b[1] + d[1] * s]
                });
                let moved = |p: P2, by: f64| [p[0] + n[0] * by, p[1] + n[1] * by];
                // (at the tip, on to the axis: the moved cone has its own)
                let end = |by: f64| {
                    let q = moved(b, by);
                    match level.len() == 1 && q[0] > 0.0 {
                        true => [0.0, q[1] - d[1] * q[0] / d[0]],
                        false => q,
                    }
                };
                let out = self.over(fi);
                let ring = [moved(a, out), end(out), end(-t), moved(a, -t)];
                // what would cross the axis ends there
                let mut cut: Vec<P2> = Vec::new();
                for i in 0..ring.len() {
                    let (p, q) = (ring[i], ring[(i + 1) % ring.len()]);
                    if p[0] >= 0.0 {
                        cut.push(p);
                    }
                    if p[0] * q[0] < 0.0 {
                        let s = p[0] / (p[0] - q[0]);
                        cut.push([0.0, p[1] + (q[1] - p[1]) * s]);
                    }
                }
                polygon(&cut)
            }
            Surface::Sphere { radius, .. } => {
                let (r0, r1) = self.between(fi, *radius);
                if r0 < 1e-3 * radius {
                    return no("a ball thinner than the wall");
                }
                let angle = |p: P2| p[1].atan2(p[0]);
                let by = |r: &Rim| match r.past {
                    Past::On(_) => 0.0,
                    Past::By(d) => d / radius,
                    Past::To(m, x, _) => (angle(flat(x)) - angle(flat(m))).abs(),
                };
                let (p0, p1) = match level.as_slice() {
                    [lo, hi] => (angle(lo.at) - by(lo), angle(hi.at) + by(hi)),
                    [l] if l.side > 0.0 => (angle(l.at) - by(l), FRAC_PI_2),
                    [l] => (-FRAC_PI_2, angle(l.at) + by(l)),
                    _ => return no("a face without rims"),
                };
                if p0 < -FRAC_PI_2 || p1 > FRAC_PI_2 {
                    return no("a ball's rim too near its pole");
                }
                let on = |r: f64, a: f64| {
                    let axis = a.abs() > FRAC_PI_2 - 1e-12;
                    [if axis { 0.0 } else { r * a.cos() }, r * a.sin()]
                };
                let arc = |r: f64, a0: f64, a1: f64| Seg2::Arc {
                    center: [0.0, 0.0],
                    r,
                    a0,
                    a1,
                };
                vec![
                    arc(r1, p0, p1),
                    Seg2::Line {
                        a: on(r1, p1),
                        b: on(r0, p1),
                    },
                    arc(r0, p1, p0),
                    Seg2::Line {
                        a: on(r0, p0),
                        b: on(r1, p0),
                    },
                ]
            }
            _ => return no("a face of a kind not turned"),
        };
        let x = Frame::new(o, z, rim.x).x;
        let plane = Frame {
            o,
            x,
            y: z,
            z: x.cross(z),
        };
        let profile = Profile {
            outer: Loop2 { segs },
            holes: vec![],
        };
        revolve(&profile, &plane, ProfileAxis::Y, TAU)
            .map_err(|_| RoundShellError::Unsupported("a section that does not turn"))
    }
}

fn polygon(p: &[P2]) -> Vec<Seg2> {
    (0..p.len())
        .map(|i| Seg2::Line {
            a: p[i],
            b: p[(i + 1) % p.len()],
        })
        .collect()
}

/// The ring between the radii `near` and `far` about `base`'s axis, `depth` high.
fn ring(base: Frame, near: f64, far: f64, depth: f64) -> Made<Part> {
    let circle = |r: f64| Loop2 {
        segs: vec![Seg2::Arc {
            center: [0.0, 0.0],
            r,
            a0: 0.0,
            a1: TAU,
        }],
    };
    if near <= 1e-9 * far {
        return Ok(cylinder_part_in(base, far, depth));
    }
    let profile = Profile {
        outer: circle(far),
        holes: vec![circle(near)],
    };
    extrude(&profile, &base, depth).map_err(|_| RoundShellError::Unsupported("a ring"))
}

/// The loop with each of its segments moved to its right by its own amount.
fn moved_loop(segs: &[(Seg2, f64)]) -> Made<Loop2> {
    let n = segs.len();
    if let [(Seg2::Arc { center, r, a0, a1 }, by)] = segs {
        // (a whole circle)
        let r = if a1 > a0 { r + by } else { r - by };
        return match r > 0.0 {
            true => Ok(Loop2 {
                segs: vec![Seg2::Arc {
                    center: *center,
                    r,
                    a0: *a0,
                    a1: *a1,
                }],
            }),
            false => no("a round hole in a face closed by its wall"),
        };
    }
    let mut carriers = Vec::with_capacity(n);
    for (s, by) in segs {
        match carrier(s, -by) {
            Some(c) => carriers.push(c),
            None => return no("a border that vanishes when it is moved"),
        }
    }
    // the way a segment runs at its start or end, and its point there moved to the right
    let run = |s: &Seg2, end: bool| -> P2 {
        match *s {
            Seg2::Line { a, b } => {
                let l = (b[0] - a[0]).hypot(b[1] - a[1]);
                [(b[0] - a[0]) / l, (b[1] - a[1]) / l]
            }
            Seg2::Arc { a0, a1, .. } => {
                let (s, c) = if end { a1 } else { a0 }.sin_cos();
                let w = (a1 - a0).signum();
                [-s * w, c * w]
            }
        }
    };
    let right = |s: &Seg2, end: bool, by: f64| -> P2 {
        let (p, d) = (if end { s.end() } else { s.start() }, run(s, end));
        [p[0] + d[1] * by, p[1] - d[0] * by]
    };
    // where each segment ends and the next begins
    let mut joints: Vec<[P2; 2]> = Vec::with_capacity(n);
    for i in 0..n {
        let j = (i + 1) % n;
        let ((s, a), (q, b)) = (&segs[i], &segs[j]);
        let (d, e) = (run(s, true), run(q, false));
        let turn = d[0] * e[1] - d[1] * e[0];
        if turn.abs() < 1e-6 {
            // straight on: a step between the two where they move apart
            joints.push([right(s, true, *a), right(q, false, *b)]);
            continue;
        }
        let near = right(s, true, *a);
        let Some(p) = intersect(carriers[i], carriers[j], near) else {
            return no("borders that part when they are moved");
        };
        let far = 20.0 * (a.abs() + b.abs()) + 1e-6;
        if (p[0] - s.end()[0]).hypot(p[1] - s.end()[1]) > far {
            return no("a corner too sharp");
        }
        joints.push([p, p]);
    }
    let mut out = Vec::new();
    for i in 0..n {
        let (from, to) = (joints[(i + n - 1) % n][1], joints[i][0]);
        match (&segs[i].0, carriers[i]) {
            (Seg2::Line { a, b }, _) => {
                let was = [b[0] - a[0], b[1] - a[1]];
                if (to[0] - from[0]) * was[0] + (to[1] - from[1]) * was[1] <= 0.0 {
                    return no("a border shorter than the wall beside it");
                }
                out.push(Seg2::Line { a: from, b: to });
            }
            (Seg2::Arc { center, a0, a1, .. }, crate::shell::Carrier::Circle { r, .. }) => {
                let angle = |p: P2, near: f64| {
                    let a = (p[1] - center[1]).atan2(p[0] - center[0]);
                    let half = 0.5 * TAU;
                    near + (a - near + half).rem_euclid(TAU) - half
                };
                let (s0, s1) = (angle(from, *a0), angle(to, *a1));
                if (s1 - s0) * (a1 - a0) <= 0.0 || (s1 - s0).abs() >= TAU {
                    return no("a border shorter than the wall beside it");
                }
                out.push(Seg2::Arc {
                    center: *center,
                    r,
                    a0: s0,
                    a1: s1,
                });
            }
            _ => return no("a border of a kind not moved"),
        }
        let [p, q] = joints[i];
        if (p[0] - q[0]).hypot(p[1] - q[1]) > 1e-9 {
            out.push(Seg2::Line { a: p, b: q });
        }
    }
    Ok(Loop2 { segs: out })
}

/// The shell of `part` with walls `t` thick round the faces not in `open`.
pub fn shell_sharp(part: &Part, t: f64, open: &[usize]) -> Made<Part> {
    if !(t > 0.0 && t.is_finite()) {
        return Err(RoundShellError::TooThick);
    }
    let mut users: HashMap<*const Edge, Vec<(usize, bool)>> = HashMap::new();
    for (fi, f) in part.faces.iter().enumerate() {
        for ce in f.loops.iter().flat_map(|l| &l.coedges) {
            users
                .entry(Arc::as_ptr(&ce.edge))
                .or_default()
                .push((fi, ce.forward));
        }
    }
    // What a slab does past the solid leaves no trace in the shell: where one way of it brings
    // cuts so close to each other that a boolean cannot follow them, another may not.
    let mut first = None;
    for reach in [(0.1, 0.0), (0.06, 0.017), (0.2, 0.023)] {
        let solid = Solid {
            part,
            t,
            size: part.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length()),
            users: users.clone(),
            open,
            reach,
        };
        match solid.shell() {
            Ok(s) => return Ok(s),
            Err(e @ RoundShellError::Boolean(_)) => first.get_or_insert(e),
            Err(e) => return Err(first.unwrap_or(e)),
        };
    }
    Err(first.unwrap_or(RoundShellError::TooThick))
}

impl Solid<'_> {
    fn shell(&self) -> Made<Part> {
        let trace = std::env::var_os("NURBIX_SHELL_TRACE").is_some();
        let mut slabs = std::collections::VecDeque::new();
        for f in (0..self.part.faces.len()).filter(|f| !self.open.contains(f)) {
            slabs.push_back((f, self.slab(f)?));
        }
        let mut cavity = self.part.clone();
        // (one that fails comes again after the others, which may take away what it failed at)
        let mut failed = 0;
        while let Some((f, slab)) = slabs.pop_front() {
            let why = match boolean_allowing_open(&cavity, &slab, BoolOp::Subtract) {
                Ok(c) => {
                    let c = crate::unify::unify(&c);
                    if crate::shell::is_sound(&c) {
                        cavity = c;
                        failed = 0;
                        continue;
                    }
                    BoolError::NotClosed("result")
                }
                Err(BoolError::EmptyResult) => return Err(RoundShellError::TooThick),
                Err(e) => e,
            };
            if trace {
                eprintln!("shell_sharp: face {f}, reach {:?}: {why:?}", self.reach);
            }
            slabs.push_back((f, slab));
            failed += 1;
            if failed == slabs.len() {
                return Err(RoundShellError::Boolean(why));
            }
        }
        if !self.lies_moved(&cavity) {
            if trace {
                eprintln!("shell_sharp: reach {:?}: something left over", self.reach);
            }
            return Err(RoundShellError::Boolean(BoolError::NotClosed("result")));
        }
        let shell = boolean(self.part, &cavity, BoolOp::Subtract)
            .map(|s| crate::unify::unify(&s))
            .map_err(RoundShellError::Boolean)?;
        match crate::shell::is_sound(&shell) {
            true => Ok(shell),
            false => Err(RoundShellError::Boolean(BoolError::NotClosed("result"))),
        }
    }

    /// Whether every face of the cavity is a kept face moved in, or on an open one: nothing
    /// a slab should have taken away is left, and no slab's own end shows.
    fn lies_moved(&self, cavity: &Part) -> bool {
        let params = crate::tess::TessParams::for_part(cavity);
        let (mesh, tags, _) = crate::tess::tessellate_part_tagged(cavity, &params);
        let tol = 1e-5 * self.size;
        cavity.faces.iter().enumerate().all(|(c, face)| {
            let mine = || (0..tags.len()).filter(|t| tags[*t] as usize == c);
            // a few of its points, brought onto it from the triangles
            let step = (mine().count() / 12).max(1);
            let points: Vec<(Vec3, Vec3)> = mine()
                .step_by(step)
                .map(|t| {
                    let [a, b, c] = mesh.triangles[t].map(|v| mesh.vertices[v as usize]);
                    let (u, v) = face.surface.inverse((a + b + c) * (1.0 / 3.0), None);
                    let n = face.surface.normal(u, v) * if face.same_sense { 1.0 } else { -1.0 };
                    (face.surface.point(u, v), n)
                })
                .collect();
            self.part.faces.iter().enumerate().any(|(f, own)| {
                let deep = if self.open.contains(&f) { 0.0 } else { self.t };
                points.iter().all(|(p, n)| {
                    let (u, v) = own.surface.inverse(*p, None);
                    let k = own.surface.normal(u, v) * if own.same_sense { 1.0 } else { -1.0 };
                    let off = *p - own.surface.point(u, v) + k * deep;
                    off.length() < tol && n.dot(k) > 0.999
                })
            })
        })
    }
}
