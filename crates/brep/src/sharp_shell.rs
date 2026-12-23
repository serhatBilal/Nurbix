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
//! Faces: planes; cylinders bordered by lines along their axis and circles across it; whole
//! cones and spheres between rims about one axis, or closed at the tip or pole. What another
//! feature leaves of a cylinder, cone or sphere, with borders of any kind, gets the slab of the
//! whole face (see the second half of `Solid`).

use crate::boolean::{boolean, boolean_allowing_open, BoolError};
use crate::geom::{Curve, Frame, Surface};
use crate::primitives::cylinder_part_in;
use crate::profile::{extrude, revolve, Loop2, Profile, ProfileAxis, Seg2, P2};
use crate::round_shell::{outward, seams, unit, whole_rims, RoundShellError};
use crate::shell::{carrier, intersect};
use crate::topo::{CoEdge, Edge, Face, Loop, Part};
use nurbix_mesh::csg::BoolOp;
use nurbix_nurbs::Vec3;
use std::collections::{HashMap, HashSet};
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
    /// Nowhere: two round walls side by side that the moved faces do not meet behind (see
    /// [`Solid::neck`]).
    Never(usize),
}

/// A border of a cylinder face laid out flat (angle, height), the face on its left.
struct Border {
    /// Along the axis, not round it.
    upright: bool,
    /// The height it is moved to (of one round the axis).
    at: f64,
    /// The slab's side at it (of one along the axis).
    side: Side,
    /// The other face, where this one's slab does not end here but goes on all round.
    neck: Option<usize>,
    from: P2,
    to: P2,
}

/// A side of a round slab, along the axis: the radii and angles it goes through, in straight
/// lines, from the side out of the solid to the one moved in.
type Side = Vec<[f64; 2]>;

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
    /// Round faces of which another feature leaves a piece with borders of any kind, and the
    /// faces they meet there in a hollow: their slabs are those of the whole face.
    raw: HashSet<usize>,
    /// From where to where each round face reaches along its axis.
    heights: Vec<(f64, f64)>,
    /// Whether a flat face that such a piece stands on part way up is cut to it too.
    flats: bool,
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
        // face's, whose end would be curved, or else the later one's. (Two round ones side by
        // side end aslant, each within the other: they fill it together.)
        let rank = |x: usize| (self.is_flat(x), x);
        let aslant = !self.is_flat(f) && !self.is_flat(g) && matches!(e.curve, Curve::Line { .. });
        if n.dot(k) < 1e-9 && rank(f) > rank(g) && !aslant {
            return Ok(Past::By(0.5 * self.t));
        }
        if aslant && self.neck(f, g).is_some() {
            return Ok(Past::Never(g));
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

    /// Where two round faces side by side reach so little into each other that, moved in, they
    /// do not meet (by less than twice the wall: two bosses run together, a boss at a pocket's
    /// wall): all between them is wall. The slabs go round there, each less what lies deep in the
    /// other's wall. The direction from `f`'s axis to where it lies deepest behind `g`, and how
    /// deep in the other wall the slabs end: past half way, so that they lie over each other.
    fn neck(&self, f: usize, g: usize) -> Option<(Vec3, f64)> {
        let round = |f: usize| match &self.part.faces[f].surface {
            Surface::Cylinder { frame, radius } => Some((frame.o, unit(frame.z), *radius)),
            _ => None,
        };
        let ((o, z, r), (p, w, q)) = (round(f)?, round(g)?);
        if z.cross(w).length() > 1e-9 {
            return None;
        }
        let way = (p - o) - z * (p - o).dot(z);
        if way.length() < 1e-9 * self.size {
            return None;
        }
        let behind = |dir: Vec3| {
            let deep = q - (dir * r - way).length();
            (
                if self.part.faces[g].same_sense {
                    deep
                } else {
                    -deep
                },
                dir,
            )
        };
        let (a, b) = (behind(unit(way)), behind(unit(way) * -1.0));
        let (deep, dir) = if a.0 >= b.0 { a } else { b };
        (deep > 0.0 && deep < 2.0 * self.t).then_some((dir, 0.25 * deep + 0.5 * self.t))
    }

    fn is_flat(&self, f: usize) -> bool {
        matches!(self.part.faces[f].surface, Surface::Plane(_))
    }

    /// How far out of the solid face `f`'s slab goes.
    fn over(&self, f: usize) -> f64 {
        (self.reach.0 + self.reach.1 * (f % 7) as f64) * self.t
    }

    /// The radii a round face's slab lies between (0 where it closes on the axis).
    fn between(&self, f: usize, r: f64, depth: f64) -> (f64, f64) {
        match self.part.faces[f].same_sense {
            true => ((r - depth).max(0.0), r + self.over(f)),
            false => ((r - self.over(f)).max(0.5 * r), r + depth),
        }
    }

    /// Face `f`'s slab.
    fn slab(&self, f: usize) -> Made<Part> {
        match &self.part.faces[f].surface {
            Surface::Plane(_) => self.flat(f, -self.over(f), self.t, 0.0),
            Surface::Cylinder { .. } => self.rolled(f),
            Surface::Cone { .. } | Surface::Sphere { .. } => self.turned(f, self.t),
            _ => no("a face of a kind not moved"),
        }
    }

    /// A flat face's slab, from the depth `from` to `to`, its odd borders `grown` further out
    /// (what lies behind the wall: all its hollow ones).
    fn flat(&self, fi: usize, from: f64, to: f64, grown: f64) -> Made<Part> {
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
                    Past::On(_) | Past::Never(_) => 0.0,
                    Past::By(d) => d,
                    Past::To(m, x, _) => {
                        let (ta, tb) = e.range();
                        let way = if (tb >= ta) == ce.forward { 1.0 } else { -1.0 };
                        let along = unit(e.curve.tangent(0.5 * (ta + tb))) * way;
                        (x - m).dot(along.cross(n))
                    }
                };
                let by = match self.across(fi, e) {
                    Some(g) if self.hollow(fi, g, e) && (from >= 0.0 || self.midway(g, e)) => {
                        match (&e.curve, n) {
                            // (a hole's rim does not close)
                            (Curve::Circle { radius, frame }, n)
                                if l.coedges.len() < 3 && unit(frame.z).dot(n).abs() > 0.5 =>
                            {
                                grown.min(0.8 * radius)
                            }
                            _ => grown,
                        }
                    }
                    _ => by,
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
                    curve => {
                        // chords, far enough out that the border lies within them
                        let (ta, tb) = e.range();
                        let (ta, tb) = if ce.forward { (ta, tb) } else { (tb, ta) };
                        let on = |k: usize, n: usize| match k {
                            0 => a,
                            k if k == n => b,
                            _ => curve.point(ta + (tb - ta) * k as f64 / n as f64),
                        };
                        let by = by.max(self.over(fi)) + grown;
                        let sag = |n: usize| {
                            (0..n)
                                .map(|k| {
                                    let mid = ta + (tb - ta) * (k as f64 + 0.5) / n as f64;
                                    (curve.point(mid) - (on(k, n) + on(k + 1, n)) * 0.5).length()
                                })
                                .fold(0.0, f64::max)
                        };
                        let Some(n) = [4, 8, 16, 32, 64].into_iter().find(|n| sag(*n) < 0.4 * by)
                        else {
                            return no("a border too bent for its wall");
                        };
                        for k in 0..n {
                            let (a, b) = (flat(on(k, n)), flat(on(k + 1, n)));
                            segs.push((Seg2::Line { a, b }, by));
                        }
                        continue;
                    }
                };
                segs.push((seg, by));
            }
            loops.push(moved_loop(&segs).inspect_err(|_| {
                if std::env::var_os("NURBIX_SHELL_TRACE").is_some() {
                    eprintln!("shell_sharp: outline of face {fi}: {segs:?}");
                }
            })?);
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
            o: frame.o - n * from,
            ..frame
        };
        let made = extrude(&Profile { outer, holes }, &frame, from - to);
        if let (Err(e), true) = (&made, std::env::var_os("NURBIX_SHELL_TRACE").is_some()) {
            eprintln!("shell_sharp: flat face {fi}: {e:?}");
        }
        made.map_err(|_| RoundShellError::Unsupported("a flat face's slab"))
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
        let (near, far) = self.between(fi, r, self.t);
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
                    Curve::Line { .. } if matches!(past, Past::Never(_)) => Border {
                        upright: true,
                        at: 0.0,
                        side: Vec::new(),
                        neck: match past {
                            Past::Never(g) => Some(g),
                            _ => None,
                        },
                        from: [a, h],
                        to: [a, place(to).1],
                    },
                    Curve::Line { .. } if run.cross(z).length() < 1e-9 => {
                        let side = away.dot(z.cross(round(a))).signum();
                        let by = match past {
                            Past::On(_) | Past::Never(_) => 0.0,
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
                        // past that slab, or leave some of its own. (Along the moved face of a
                        // flat one that stops half way: this slab fills the corner alone.)
                        let alone = |g: usize| {
                            let n = outward(self.part, fi, m);
                            self.is_flat(g) && n.dot(outward(self.part, g, m)) < 1e-9
                        };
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
                        // (where the two faces cross at a small angle the way out is long, and a
                        // straight line would cut through the arc or leave the other's wall: it
                        // goes there in steps)
                        let gone = |steps: usize| -> Option<Side> {
                            (0..=steps)
                                .map(|k| {
                                    let far = k as f64 / steps as f64;
                                    let radius = kept + (moved - kept) * far;
                                    let turn = match past {
                                        Past::By(_) | Past::Never(_) => Some(by),
                                        Past::To(..) if k == steps => Some(by),
                                        Past::To(_, _, g) => {
                                            let deep = if alone(g) { 1.0 } else { 0.5 + 0.5 * far };
                                            turned_to(g, radius, deep * self.t)
                                        }
                                        Past::On(g) => turned_to(g, radius, 0.0),
                                    };
                                    Some([radius, a + turn?])
                                })
                                .collect()
                        };
                        let holds = |side: &Side| {
                            side.windows(2).all(|w| {
                                let ([q, x], [p, y]) = (w[0], w[1]);
                                // (outward all the way, and not all but along the arc)
                                let steep = q.min(p) < q.max(p) * (x - y).cos()
                                    && (q - p).abs() > 0.1 * r * (x - y).abs();
                                let within = match past {
                                    Past::To(_, _, g) => [0.25, 0.5, 0.75].iter().all(|k| {
                                        let (b, c) = (round(x) * q, round(y) * p);
                                        let p = frame.o + b + (c - b) * *k + z * place(m).1;
                                        let s = &self.part.faces[g].surface;
                                        let (u, v) = s.inverse(p, None);
                                        let deep =
                                            (s.point(u, v) - p).dot(outward(self.part, g, p));
                                        // (as deep in the other's wall as in its own at the
                                        // least: the other's side keeping to that too, there is
                                        // nothing between them)
                                        let own = r - (b + (c - b) * *k).length();
                                        let own = if f.same_sense { own } else { -own };
                                        deep > own - 1e-9 * r && deep < (1.0 + 1e-6) * self.t
                                    }),
                                    _ => true,
                                };
                                steep && within
                            })
                        };
                        let steps = match past {
                            Past::By(_) => 1..=1,
                            _ => 1..=8,
                        };
                        let mut ways = steps.filter_map(gone);
                        let first = ways.next();
                        let side = match first {
                            Some(side) if holds(&side) => Some(side),
                            first => ways.find(holds).or(first),
                        };
                        let Some(side) = side else {
                            return no("a piece of a cylinder that ends aslant");
                        };
                        Border {
                            upright: true,
                            at: 0.0,
                            side,
                            neck: None,
                            from: [a, h],
                            to: [a, place(to).1],
                        }
                    }
                    Curve::Circle { frame: c, .. } if unit(c.z).cross(z).length() < 1e-9 => {
                        let by = match past {
                            Past::On(_) | Past::Never(_) => 0.0,
                            Past::By(d) => d * away.dot(z).signum(),
                            Past::To(m, x, _) => (x - m).dot(z),
                        };
                        let turn = (tb - ta).abs() * run.dot(z.cross(round(place(m).0))).signum();
                        Border {
                            upright: false,
                            at: h + by,
                            side: Vec::new(),
                            neck: None,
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
        let bites =
            self.round_necks(fi, &mut chains, |d| (d.dot(frame.y)).atan2(d.dot(frame.x)))?;
        if !bites.is_empty() {
            let slab = self.bent(fi, &frame, chains)?;
            return bites.iter().try_fold(slab, |slab, (g, lo, hi)| {
                let Surface::Cylinder { frame: other, .. } = &self.part.faces[*g].surface else {
                    return no("not a cylinder");
                };
                let Some((_, deep)) = self.neck(fi, *g) else {
                    return no("walls that meet");
                };
                let o = other.o + z * ((frame.o - other.o).dot(z) + lo);
                let base = Frame::new(o, z, frame.x);
                let (from, to) = self.deeper(*g, deep);
                let tool = ring(base, from, to, hi - lo)?;
                boolean(&slab, &tool, BoolOp::Subtract).map_err(RoundShellError::Boolean)
            });
        }
        self.bent(fi, &frame, chains)
    }

    /// The radii deeper than `deep` behind round face `g`, as far as anything of the solid goes.
    fn deeper(&self, g: usize, deep: f64) -> (f64, f64) {
        let f = &self.part.faces[g];
        let radius = match &f.surface {
            Surface::Cylinder { radius, .. } => *radius,
            _ => 0.0,
        };
        match f.same_sense {
            true => (0.0, radius - deep),
            false => (radius + deep, radius + 2.0 * self.size),
        }
    }

    /// Lets face `fi`'s borders `chains` go on round over the necks between it and other walls:
    /// the borders along those go, and what lies between them there. Gives the other faces, and
    /// between which heights the slab is to end within their walls. (`angle`: a direction's.)
    fn round_necks(
        &self,
        fi: usize,
        chains: &mut Vec<Vec<Border>>,
        angle: impl Fn(Vec3) -> f64,
    ) -> Made<Vec<(usize, f64, f64)>> {
        let heights: Vec<f64> = (chains.iter().flatten())
            .filter(|b| !b.upright)
            .map(|b| b.at)
            .collect();
        let past = 2.0 * self.t;
        let lowest = heights.iter().fold(f64::MAX, |m, h| m.min(*h)) - past;
        let highest = heights.iter().fold(f64::MIN, |m, h| m.max(*h)) + past;
        let mut bites = Vec::new();
        let mut done = 0;
        while done < chains.len() {
            let Some(i) = chains[done].iter().position(|b| b.neck.is_some()) else {
                done += 1;
                continue;
            };
            // the chain from past that border on, round to it
            let mut chain = chains.remove(done);
            let over = chain[chain.len() - 1].to[0] - chain[0].from[0];
            let mut back = chain.split_off(i + 1);
            for b in &mut chain {
                b.from[0] += over;
                b.to[0] += over;
            }
            back.extend(chain);
            let Some(g) = back.pop().and_then(|b| b.neck) else {
                return no("a border along no neck");
            };
            let Some(j) = back.iter().position(|b| b.neck == Some(g)) else {
                return no("a neck open at one side");
            };
            let mut second = back.split_off(j + 1);
            back.pop();
            let mut first = back;
            let (Some((dir, _)), false, false) =
                (self.neck(fi, g), first.is_empty(), second.is_empty())
            else {
                return no("a neck without a border");
            };
            let deepest = angle(dir);
            let ends = |c: &[Border]| (c[0].from[0], c[c.len() - 1].to[0]);
            let over_neck = |c: &[Border]| {
                let (a, b) = ends(c);
                (deepest - a.min(b)).rem_euclid(TAU) < (a - b).abs()
            };
            // (once round, the way it goes)
            let close = |c: &mut Vec<Border>| {
                let (a, b) = ends(c);
                let last = c.len() - 1;
                c[last].to[0] = a + TAU * (b - a).signum();
            };
            match (over_neck(&first), over_neck(&second)) {
                (false, false) => {
                    close(&mut first);
                    close(&mut second);
                    chains.push(first);
                    chains.push(second);
                    bites.push((g, lowest, highest));
                }
                (true, true) => return no("a face over a neck"),
                (at_first, _) => {
                    let (neck, mut rest) = if at_first {
                        (first, second)
                    } else {
                        (second, first)
                    };
                    let level = neck[0].at;
                    if neck.iter().any(|b| b.upright || b.at != level) {
                        return no("a neck of several heights");
                    }
                    let beside = &rest[rest.len() - 1];
                    if beside.upright {
                        return no("a neck beside another");
                    }
                    bites.push(match level > beside.at {
                        true => (g, lowest, level),
                        false => (g, level, highest),
                    });
                    close(&mut rest);
                    chains.push(rest);
                }
            }
        }
        Ok(bites)
    }

    /// The slab of cylinder face `fi` with its borders `chains` (moved already) laid out flat
    /// about `frame`.
    fn bent(&self, fi: usize, frame: &Frame, chains: Vec<Vec<Border>>) -> Made<Part> {
        let f = &self.part.faces[fi];
        let Surface::Cylinder { radius: r, .. } = &f.surface else {
            return no("not a cylinder");
        };
        let (z, r, frame) = (frame.z, *r, *frame);
        let round = |a: f64| frame.x * a.cos() + frame.y * a.sin();
        let (near, far) = self.between(fi, r, self.t);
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
        // (a corner: its height, and the slab's side there)
        type Corner = (f64, Side);
        let point = |h: f64, [radius, a]: [f64; 2]| frame.o + round(a) * radius + z * h;
        let sense = if f.same_sense { 1.0 } else { -1.0 };
        let mut faces = Vec::new();
        let (mut outer, mut inner) = (Vec::new(), Vec::new());
        for c in &chains {
            let n = c.len();
            let over = c[n - 1].to[0] - c[0].from[0];
            if (over.abs() - TAU).abs() > 1e-6 && over.abs() > 1e-6 {
                return no("a border that does not close");
            }
            let by = |side: &Side, turn: f64| -> Side {
                side.iter().map(|[radius, a]| [*radius, a + turn]).collect()
            };
            let mut corners: Vec<Corner> = Vec::new();
            for i in 0..n {
                // where border i ends and the next begins (one turn on, past the last)
                let (p, q) = (&c[i], &c[(i + 1) % n]);
                let on = if i + 1 == n { over } else { 0.0 };
                match (p.upright, q.upright) {
                    (true, false) => corners.push((q.at, p.side.clone())),
                    (false, true) => corners.push((p.at, by(&q.side, on))),
                    (true, true) => {
                        corners.push((p.to[1], p.side.clone()));
                        corners.push((p.to[1], by(&q.side, on)));
                    }
                    (false, false) => {
                        let across = vec![[kept, p.to[0]], [moved, p.to[0]]];
                        corners.push((p.at, across.clone()));
                        corners.push((q.at, across));
                    }
                }
            }
            let level = |a: &Corner, b: &Corner| (a.0 - b.0).abs() < 1e-9 * r;
            let above = |a: &Corner, b: &Corner| {
                a.1.len() == b.1.len()
                    && (a.1.iter().zip(&b.1)).all(|(x, y)| (x[1] - y[1]).abs() < 1e-9)
            };
            let same = |a: &Corner, b: &Corner| level(a, b) && above(a, b);
            let back_by = |l: &Corner| (l.0, by(&l.1, -over));
            let on_by = |l: &Corner| (l.0, by(&l.1, over));
            corners.dedup_by(|a, b| same(a, b));
            // (one turn back to where it began)
            let start = back_by(&corners[corners.len() - 1]);
            if corners.len() > 1 && same(&start, &corners[0]) {
                corners.remove(0);
            }
            // (borders that run on into each other are one)
            let mut i = 0;
            while corners.len() > 1 && i < corners.len() {
                let k = corners.len();
                let before = if i == 0 {
                    back_by(&corners[k - 1])
                } else {
                    corners[i - 1].clone()
                };
                let after = if i + 1 == k {
                    on_by(&corners[0])
                } else {
                    corners[i + 1].clone()
                };
                let p = &corners[i];
                // (a circle keeps one corner)
                if (above(&before, p) && above(&after, p))
                    || (level(&before, p) && level(&after, p))
                {
                    corners.remove(i);
                } else {
                    i += 1;
                }
            }
            let k = corners.len();
            let line = |a: Vec3, b: Vec3| {
                Arc::new(Edge::new(Curve::Line { o: a, dir: b - a }, a, b, true))
            };
            // each corner's lines across the wall, from out of the solid inwards
            let posts: Vec<Vec<Arc<Edge>>> = corners
                .iter()
                .map(|(h, side)| {
                    let across = |w: &[[f64; 2]]| line(point(*h, w[0]), point(*h, w[1]));
                    side.windows(2).map(across).collect()
                })
                .collect();
            let on = |e: &Arc<Edge>, forward: bool| CoEdge {
                edge: e.clone(),
                forward,
            };
            let (mut there, mut back) = (Vec::new(), Vec::new());
            for i in 0..k {
                let p = if i == 0 {
                    back_by(&corners[k - 1])
                } else {
                    corners[i - 1].clone()
                };
                let q = &corners[i];
                let (from, to) = (&posts[(i + k - 1) % k], &posts[i]);
                if above(&p, q) {
                    // up or down the axis: a flat side for each step across the wall
                    let run = z * (q.0 - p.0).signum();
                    let starts = |posts: &[Arc<Edge>]| -> Vec<Vec3> {
                        let mut all: Vec<Vec3> = posts.iter().map(|e| e.start).collect();
                        all.extend(posts.last().map(|e| e.end));
                        all
                    };
                    let rungs: Vec<Arc<Edge>> = (starts(from).into_iter().zip(starts(to)))
                        .map(|(a, b)| line(a, b))
                        .collect();
                    there.push(on(&rungs[0], true));
                    back.push(on(&rungs[rungs.len() - 1], false));
                    for (s, w) in rungs.windows(2).enumerate() {
                        let o = (w[0].start + w[1].end) * 0.5;
                        let n = unit(run.cross(w[0].start - w[1].start));
                        faces.push(Face {
                            surface: Surface::Plane(Frame::new(o, n, run)),
                            same_sense: true,
                            loops: vec![Loop {
                                coedges: vec![
                                    on(&w[0], false),
                                    on(&from[s], true),
                                    on(&w[1], true),
                                    on(&to[s], false),
                                ],
                            }],
                        });
                    }
                    continue;
                }
                if !level(&p, q) {
                    return no("a border that does not follow its face");
                }
                let ends = |c: &Corner| (c.1[0][1], c.1[c.1.len() - 1][1]);
                let ((p_out, p_in), (q_out, q_in)) = (ends(&p), ends(q));
                if (q_in - p_in) * (q_out - p_out) <= 0.0 {
                    return no("a piece of a cylinder that vanishes");
                }
                let rises = q_in >= p_in;
                let edge = |radius: f64, (a, p): (f64, Vec3), (b, q): (f64, Vec3)| {
                    let frame = Frame {
                        o: frame.o + z * corners[i].0,
                        ..frame
                    };
                    let curve = Curve::Circle { frame, radius };
                    // (a circle's edges rise along it)
                    Arc::new(match rises {
                        true => Edge::spanning(curve, p, q, a, b),
                        false => Edge::spanning(curve, q, p, b, a),
                    })
                };
                let last = |posts: &[Arc<Edge>]| posts[posts.len() - 1].end;
                let e = edge(kept, (p_out, from[0].start), (q_out, to[0].start));
                let g = edge(moved, (p_in, last(from)), (q_in, last(to)));
                there.push(on(&e, rises));
                back.push(on(&g, !rises));
                let mid = 0.5 * (p_in + q_in);
                let run = z.cross(round(mid)) * (q_in - p_in).signum();
                let n = run.cross(round(mid) * sense);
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
                    let mut coedges = vec![on(&e, !rises)];
                    coedges.extend(from.iter().map(|p| on(p, true)));
                    coedges.push(on(&g, rises));
                    coedges.extend(to.iter().rev().map(|p| on(p, false)));
                    vec![Loop { coedges }]
                };
                faces.push(Face {
                    surface: Surface::Plane(Frame::new(point(q.0, [r, mid]), n, run)),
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

    /// A cone's or sphere's slab, `depth` deep, whole round the axis: its section turned.
    fn turned(&self, fi: usize, depth: f64) -> Made<Part> {
        let f = &self.part.faces[fi];
        let t = depth;
        let raw = self.raw.contains(&fi);
        let twice = seams(f);
        let rims: Vec<_> = f
            .loops
            .iter()
            .flat_map(|l| &l.coedges)
            .filter(|c| !c.edge.is_degenerate() && !twice.contains(&Arc::as_ptr(&c.edge)))
            .collect();
        let Some((o, z)) = self.axis(fi) else {
            return no("a face of a kind not turned");
        };
        /// A rim: height and radius, to which side the face lies, and how far past it goes.
        struct Rim {
            at: P2,
            side: f64,
            past: Past,
        }
        let mut arcs = Vec::new();
        let mut level: Vec<Rim> = Vec::new();
        let follows = |e: &Arc<Edge>| {
            let g = self.across(fi, e);
            self.level(fi, e) && !g.is_some_and(|g| self.joins(fi, g, e))
        };
        for c in rims.iter().filter(|c| !raw || follows(&c.edge)) {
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
        if raw {
            // the ends of what is left of the face, and where no rim is there, on past them
            let (lo, hi) = self.heights[fi];
            let slack = 1e-9 * self.size;
            level.retain(|l| {
                let end = if l.side > 0.0 { lo } else { hi };
                (l.at[1] - end).abs() < slack
            });
            let past = match &f.surface {
                // (its ends are square to its slope)
                Surface::Cone { semi_angle, .. } => self.beyond(fi) + t * semi_angle.tan().abs(),
                _ => self.beyond(fi),
            };
            for (h, side) in [(lo, 1.0), (hi, -1.0)] {
                if level.iter().any(|l| l.side == side) {
                    continue;
                }
                let out = h - side * past;
                let radius = match &f.surface {
                    Surface::Cone {
                        radius, semi_angle, ..
                    } => radius + out * semi_angle.tan(),
                    Surface::Sphere { radius, .. } => (radius * radius - out * out).max(0.0).sqrt(),
                    _ => return no("a face of a kind not turned"),
                };
                // (at the tip or the pole it closes)
                if radius > 0.5 * t {
                    level.push(Rim {
                        at: [radius, out],
                        side,
                        past: Past::By(0.0),
                    });
                }
            }
            if level.len() > 2 {
                return no("a face with more than two ends");
            }
        } else if whole_rims(&arcs).is_none_or(|w| w.len() != level.len()) || level.len() > 2 {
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
                let Some(a) = level.first().map(|l| l.at) else {
                    return no("a cone without a rim");
                };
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
                    Past::On(_) | Past::Never(_) => 0.0,
                    Past::By(d) => d,
                    // (cut off level below)
                    Past::To(..) if raw => 2.0 * t * (1.0 + semi_angle.tan().abs()),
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
                // a piece ends level with the moved flat face it stands on, as others there do
                for rim in level.iter().filter(|_| raw) {
                    if let Past::To(_, x, _) = rim.past {
                        cut = above(&cut, flat(x)[1], rim.side);
                    }
                }
                polygon(&cut)
            }
            Surface::Sphere { radius, .. } => {
                let (r0, r1) = self.between(fi, *radius, depth);
                if r0 < 1e-3 * radius {
                    return no("a ball thinner than the wall");
                }
                let angle = |p: P2| p[1].atan2(p[0]);
                let by = |r: &Rim| match r.past {
                    Past::On(_) | Past::Never(_) => 0.0,
                    Past::By(d) => d / radius,
                    Past::To(m, x, _) => (angle(flat(x)) - angle(flat(m))).abs(),
                };
                let (p0, p1) = match level.as_slice() {
                    [lo, hi] => (angle(lo.at) - by(lo), angle(hi.at) + by(hi)),
                    [l] if l.side > 0.0 => (angle(l.at) - by(l), FRAC_PI_2),
                    [l] => (-FRAC_PI_2, angle(l.at) + by(l)),
                    _ => (-FRAC_PI_2, FRAC_PI_2),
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
        let x = match rims.first().map(|c| &c.edge.curve) {
            Some(Curve::Circle { frame, .. }) => frame.x,
            _ => nurbix_nurbs::Vec3::new(z.y, z.z, z.x).cross(z),
        };
        let x = Frame::new(o, z, x).x;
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

/// The part of polygon `p` over the height `h` (`side` 1), or under it (-1).
fn above(p: &[P2], h: f64, side: f64) -> Vec<P2> {
    let mut out = Vec::new();
    for i in 0..p.len() {
        let (a, b) = (p[i], p[(i + 1) % p.len()]);
        let (da, db) = ((a[1] - h) * side, (b[1] - h) * side);
        if da >= 0.0 {
            out.push(a);
        }
        if da * db < 0.0 {
            out.push([a[0] + (b[0] - a[0]) * da / (da - db), h]);
        }
    }
    out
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

/// The loop with each of its segments moved to its right by its own amount. One that vanishes
/// on the way is left out, its neighbours meeting in its place.
fn moved_loop(segs: &[(Seg2, f64)]) -> Made<Loop2> {
    let mut left = segs.to_vec();
    loop {
        match moved_once(&left) {
            Err((_, Some(i))) if left.len() > 2 => {
                left.remove(i);
            }
            made => return made.map_err(|(why, _)| RoundShellError::Unsupported(why)),
        }
    }
}

/// [`moved_loop`] with all of the segments; else why not, and which one is in the way.
fn moved_once(segs: &[(Seg2, f64)]) -> Result<Loop2, (&'static str, Option<usize>)> {
    let no = |why: &'static str, at: Option<usize>| Err((why, at));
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
            false => no("a round hole in a face closed by its wall", None),
        };
    }
    let mut carriers = Vec::with_capacity(n);
    for (s, by) in segs {
        match carrier(s, -by) {
            Some(c) => carriers.push(c),
            None => {
                return no(
                    "a border that vanishes when it is moved",
                    Some(carriers.len()),
                )
            }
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
            let long = |s: &Seg2| match *s {
                Seg2::Line { a, b } => (b[0] - a[0]).hypot(b[1] - a[1]),
                Seg2::Arc { r, a0, a1, .. } => r * (a1 - a0).abs(),
            };
            let short = if long(s) < long(q) { i } else { j };
            return no("borders that part when they are moved", Some(short));
        };
        let far = 20.0 * (a.abs() + b.abs()) + 1e-6;
        if (p[0] - s.end()[0]).hypot(p[1] - s.end()[1]) > far {
            return no("a corner too sharp", None);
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
                    return no("a border shorter than the wall beside it", Some(i));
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
                    return no("a border shorter than the wall beside it", Some(i));
                }
                out.push(Seg2::Arc {
                    center: *center,
                    r,
                    a0: s0,
                    a1: s1,
                });
            }
            _ => return no("a border of a kind not moved", None),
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
    // Where pieces of round faces are left, first without the flat faces part way up them.
    let mut first = None;
    let reaches = [(0.1, 0.0), (0.06, 0.017), (0.2, 0.023)];
    for flats in [false, true] {
        for reach in reaches {
            let solid = Solid {
                part,
                t,
                size: part.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length()),
                users: users.clone(),
                open,
                reach,
                raw: HashSet::new(),
                heights: vec![(0.0, 0.0); part.faces.len()],
                flats,
            };
            let solid = solid.with_raw();
            if flats && !solid.any_midway() {
                return Err(first.unwrap_or(RoundShellError::TooThick));
            }
            match solid.shell() {
                Ok(s) => return Ok(s),
                Err(e @ RoundShellError::Boolean(_)) => first.get_or_insert(e),
                Err(e) => {
                    first.get_or_insert(e);
                    break;
                }
            };
        }
    }
    Err(first.unwrap_or(RoundShellError::TooThick))
}

impl Solid<'_> {
    fn shell(&self) -> Made<Part> {
        let trace = std::env::var_os("NURBIX_SHELL_TRACE").is_some();
        let mut slabs = std::collections::VecDeque::new();
        for group in self.groups()? {
            let slab = match group.as_slice() {
                &[f] if !self.raw.contains(&f) => self.slab(f)?,
                &[f] => self.whole(f, self.t)?,
                many => self.joined(many)?,
            };
            slabs.push_back((group[0], slab));
        }
        if trace && !self.raw.is_empty() {
            eprintln!(
                "shell_sharp: whole faces {:?} in {:?}",
                self.raw,
                self.groups()
            );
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
            let moved = self.part.faces.iter().enumerate().any(|(f, own)| {
                let deep = if self.open.contains(&f) { 0.0 } else { self.t };
                points.iter().all(|(p, n)| {
                    let (u, v) = own.surface.inverse(*p, None);
                    let k = own.surface.normal(u, v) * if own.same_sense { 1.0 } else { -1.0 };
                    let off = *p - own.surface.point(u, v) + k * deep;
                    off.length() < tol && n.dot(k) > 0.999
                })
            });
            if !moved && std::env::var_os("NURBIX_SHELL_TRACE").is_some() {
                eprintln!(
                    "shell_sharp: left over: {:?} at {:?}",
                    face.surface,
                    points.first().map(|p| p.0)
                );
            }
            moved
        })
    }
}

/// Slabs of faces cut by other features into pieces with borders of any kind.
///
/// The slab of a round face is made of the whole face: where a hole or a pocket has taken some
/// of it, the slab of what is gone lies in the empty. Where the face runs into another in a
/// hollow edge, the two (and those they meet so) get one slab: both, twice as deep, less all
/// that lies deeper than the wall behind any of them. So the wall in the corner is what lies
/// within the wall's thickness of both, as when the faces are moved.
impl Solid<'_> {
    /// The axis of a round face, and the point its heights are measured from.
    fn axis(&self, f: usize) -> Option<(Vec3, Vec3)> {
        let face = &self.part.faces[f];
        match &face.surface {
            Surface::Cylinder { frame, .. } | Surface::Cone { frame, .. } => {
                Some((frame.o, unit(frame.z)))
            }
            Surface::Sphere { frame, .. } => {
                // (about its longest rim)
                let rim = face
                    .loops
                    .iter()
                    .flat_map(|l| &l.coedges)
                    .filter(|c| !seams(face).contains(&Arc::as_ptr(&c.edge)))
                    .filter_map(|c| match &c.edge.curve {
                        Curve::Circle { frame, radius } if !c.edge.is_degenerate() => {
                            let (a, b) = c.edge.range();
                            Some(((b - a).abs() * radius, unit(frame.z)))
                        }
                        _ => None,
                    })
                    .max_by(|a, b| a.0.total_cmp(&b.0));
                Some((frame.o, rim.map_or(unit(frame.z), |r| r.1)))
            }
            _ => None,
        }
    }

    /// Whether `e` is a circle about round face `f`'s axis.
    fn level(&self, f: usize, e: &Edge) -> bool {
        let (Some((o, z)), Curve::Circle { frame, .. }) = (self.axis(f), &e.curve) else {
            return false;
        };
        let off = frame.o - o;
        unit(frame.z).cross(z).length() < 1e-9 && (off - z * off.dot(z)).length() < 1e-9 * self.size
    }

    /// The edges of `f` that are neither its seam nor a point.
    fn borders(&self, f: usize) -> Vec<&Arc<Edge>> {
        let face = &self.part.faces[f];
        let twice = seams(face);
        face.loops
            .iter()
            .flat_map(|l| &l.coedges)
            .map(|c| &c.edge)
            .filter(|e| !e.is_degenerate() && !twice.contains(&Arc::as_ptr(e)))
            .collect()
    }

    /// Whether face `f` ends at `e` in a way its slab's own borders do not follow.
    fn odd(&self, f: usize, e: &Edge) -> bool {
        if !matches!(e.curve, Curve::Line { .. } | Curve::Circle { .. }) {
            return true;
        }
        match &self.part.faces[f].surface {
            Surface::Plane(_) => false,
            Surface::Cylinder { .. } => {
                !self.level(f, e)
                    && (self.raw.contains(&f) || !matches!(e.curve, Curve::Line { .. }))
            }
            _ => !self.level(f, e),
        }
    }

    /// Whether the slabs of `f` and `g` are cut to each other at `e`: a hollow edge that one of
    /// them does not follow, or where the piece of one ends on an open face.
    fn joins(&self, f: usize, g: usize, e: &Arc<Edge>) -> bool {
        let onto = |f: usize, g: usize| {
            self.raw.contains(&f) && (self.open.contains(&g) || self.midway(f, e))
        };
        (self.odd(f, e) || self.odd(g, e) || onto(f, g) || onto(g, f)) && self.hollow(f, g, e)
    }

    fn any_midway(&self) -> bool {
        self.raw
            .iter()
            .any(|&f| self.borders(f).iter().any(|e| self.midway(f, e)))
    }

    /// Whether `e` is a rim of round face `f` part way up it: elsewhere the face goes on past.
    fn midway(&self, f: usize, e: &Edge) -> bool {
        if !self.flats || !self.raw.contains(&f) {
            return false;
        }
        let Some((o, z)) = self.axis(f) else {
            return false;
        };
        let h = (e.start - o).dot(z);
        let (lo, hi) = self.heights[f];
        self.level(f, e) && (h - lo).min(hi - h) > 1e-9 * self.size
    }

    /// The faces cut so: those with an odd border, and through their hollow edges on.
    fn with_raw(mut self) -> Self {
        loop {
            let more: Vec<usize> = (0..self.part.faces.len())
                .filter(|f| !self.raw.contains(f))
                .filter(|&f| {
                    self.borders(f).iter().any(|e| {
                        let g = self.across(f, e);
                        self.odd(f, e) || g.is_some_and(|g| self.odd(g, e) && self.hollow(f, g, e))
                    })
                })
                .collect();
            if more.is_empty() {
                for f in self.raw.clone() {
                    self.heights[f] = self.reach_of(f);
                }
                return self;
            }
            self.raw.extend(more);
        }
    }

    /// The face across `e` from `f`.
    fn across(&self, f: usize, e: &Arc<Edge>) -> Option<usize> {
        match self.users[&Arc::as_ptr(e)].as_slice() {
            &[a, b] => Some(if a.0 == f { b.0 } else { a.0 }),
            _ => None,
        }
    }

    /// Whether `f` and `g` meet at `e` in a hollow.
    fn hollow(&self, f: usize, g: usize, e: &Arc<Edge>) -> bool {
        let fwd = self.users[&Arc::as_ptr(e)]
            .iter()
            .find(|u| u.0 == f)
            .is_some_and(|u| u.1);
        let (ta, tb) = e.range();
        let tm = 0.5 * (ta + tb);
        let m = e.curve.point(tm);
        let along = e.curve.tangent(tm) * if (tb >= ta) == fwd { 1.0 } else { -1.0 };
        let (n, k) = (outward(self.part, f, m), outward(self.part, g, m));
        k.dot(n.cross(unit(along))) > 1e-9
    }

    /// The kept faces, those that meet at odd hollow edges together (open ones among them too).
    fn groups(&self) -> Made<Vec<Vec<usize>>> {
        let n = self.part.faces.len();
        let mut of: Vec<usize> = (0..n).collect();
        for f in (0..n).filter(|f| self.raw.contains(f)) {
            for e in self.borders(f) {
                let Some(g) = self.across(f, e) else {
                    return no("an edge not between two faces");
                };
                if !self.joins(f, g, e) {
                    continue;
                }
                let (a, b) = (of[f], of[g]);
                of.iter_mut().filter(|x| **x == a).for_each(|x| *x = b);
            }
        }
        let mut groups: Vec<Vec<usize>> = Vec::new();
        for f in 0..n {
            match groups.iter_mut().find(|g| of[g[0]] == of[f]) {
                Some(g) => g.push(f),
                None => groups.push(vec![f]),
            }
        }
        groups.retain(|g| g.iter().any(|f| !self.open.contains(f)));
        Ok(groups)
    }

    /// How far face `f`'s slab goes on past an odd end: a little, or in a hollow as far as
    /// the corner may be.
    fn beyond(&self, f: usize) -> f64 {
        let hollow = self.borders(f).into_iter().any(|e| {
            let g = self.across(f, e);
            g.is_some_and(|g| self.joins(f, g, e))
        });
        if hollow {
            2.0 * self.t
        } else {
            self.over(f)
        }
    }

    /// The lowest and highest that round face `f` reaches along its axis.
    fn reach_of(&self, f: usize) -> (f64, f64) {
        let Some((o, z)) = self.axis(f) else {
            return (0.0, 0.0);
        };
        let face = &self.part.faces[f];
        let mut ends = (f64::INFINITY, f64::NEG_INFINITY);
        let mut take = |p: Vec3| {
            let h = (p - o).dot(z);
            ends = (ends.0.min(h), ends.1.max(h));
        };
        for e in face.loops.iter().flat_map(|l| &l.coedges).map(|c| &c.edge) {
            let (a, b) = e.range();
            take(e.start);
            take(e.end);
            if !e.is_degenerate() {
                (1..32).for_each(|k| take(e.curve.point(a + (b - a) * k as f64 / 32.0)));
            }
        }
        // (a cone or a ball reaches further than its borders, up to a tip or pole within it)
        let tops = match &face.surface {
            Surface::Sphere { radius, .. } => vec![*radius, -radius],
            Surface::Cone {
                radius, semi_angle, ..
            } => vec![-radius / semi_angle.tan()],
            _ => return ends,
        };
        let one = Part {
            faces: vec![face.clone()],
            ..Default::default()
        };
        let params = crate::tess::TessParams::for_part(self.part);
        for p in crate::tess::tessellate_part(&one, &params).0.vertices {
            let h = (p - o).dot(z);
            let top = tops
                .iter()
                .find(|x| (h - **x).abs() < 0.02 * x.abs().max(self.t));
            take(o + z * *top.unwrap_or(&h));
        }
        ends
    }

    /// The slab of the whole of face `f`, `depth` deep.
    fn whole(&self, f: usize, depth: f64) -> Made<Part> {
        match &self.part.faces[f].surface {
            Surface::Plane(_) => {
                let more = self.beyond(f) - self.over(f);
                // (as far as its outline can be grown without running over itself)
                let grown = [1.0, 0.8, 0.6].map(|g| self.flat(f, -self.over(f), depth, g * more));
                let mut made = grown.into_iter().filter_map(Result::ok);
                match made.find(crate::shell::is_sound) {
                    Some(p) => Ok(p),
                    None => no("a flat face whose outline cannot be grown"),
                }
            }
            Surface::Cylinder { radius, .. } => {
                let (near, far) = self.between(f, *radius, depth);
                let (lo, hi) = self.ends(f)?;
                self.pipe(f, near, far, lo, hi)
            }
            _ => self.turned(f, depth),
        }
    }

    /// From where to where cylinder face `f`'s slab goes along the axis.
    fn ends(&self, f: usize) -> Made<(f64, f64)> {
        let Some((o, z)) = self.axis(f) else {
            return no("a face without an axis");
        };
        let (lo, hi) = self.heights[f];
        let past = self.beyond(f);
        let (mut a, mut b) = (lo - past, hi + past);
        for e in self.borders(f).into_iter().filter(|e| self.level(f, e)) {
            let h = (e.start - o).dot(z);
            if self.across(f, e).is_some_and(|g| self.joins(f, g, e)) {
                continue;
            }
            let by = match self.past(f, e)? {
                Past::On(_) | Past::Never(_) => 0.0,
                Past::By(d) => d,
                Past::To(m, x, _) => ((x - m).dot(z)).abs(),
            };
            if (h - lo).abs() < 1e-9 * self.size {
                a = lo - by;
            } else if (h - hi).abs() < 1e-9 * self.size {
                b = hi + by;
            }
        }
        Ok((a, b))
    }

    /// The ring about cylinder face `f`'s axis between two radii and two heights.
    fn pipe(&self, f: usize, near: f64, far: f64, lo: f64, hi: f64) -> Made<Part> {
        let Surface::Cylinder { frame, .. } = &self.part.faces[f].surface else {
            return no("not a cylinder");
        };
        let z = unit(frame.z);
        let base = Frame::new(frame.o + z * lo, z, frame.x);
        ring(base, near, far, hi - lo)
    }

    /// What lies deeper than the wall behind face `f`, as far as its slab reaches.
    fn core(&self, f: usize) -> Made<Part> {
        let face = &self.part.faces[f];
        let t = self.t;
        // (an open face has no wall: all that lies behind it)
        let deep = if self.open.contains(&f) { 0.0 } else { t };
        // where a rim is not in a hollow the wall across it is left to that face
        let ends = |s: &Self| -> Made<(f64, f64)> {
            let Some((o, z)) = s.axis(f) else {
                return no("a face without an axis");
            };
            let (lo, hi) = s.heights[f];
            let (mut a, mut b) = (lo - 3.7 * t, hi + 3.7 * t);
            for e in s.borders(f).into_iter().filter(|e| s.level(f, e)) {
                let h = (e.start - o).dot(z);
                let g = s.across(f, e);
                let by = match g {
                    Some(g) if s.hollow(f, g, e) => 3.7 * t,
                    Some(g) if s.open.contains(&g) => 0.5 * t,
                    _ => -0.5 * t,
                };
                if (h - lo).abs() < 1e-9 * s.size {
                    a = lo - by;
                } else if (h - hi).abs() < 1e-9 * s.size {
                    b = hi + by;
                }
            }
            Ok((a, b))
        };
        match &face.surface {
            // (as far as its outline can be grown without running over itself)
            Surface::Plane(_) => {
                let grown = [2.5, 1.8, 1.3, 0.9, 0.6].map(|g| self.flat(f, deep, 5.0 * t, g * t));
                let mut made = grown.into_iter().filter_map(Result::ok);
                match made.find(crate::shell::is_sound) {
                    Some(p) => Ok(p),
                    None => no("a flat face whose outline cannot be grown"),
                }
            }
            Surface::Cylinder { radius, .. } => {
                let (lo, hi) = ends(self)?;
                match face.same_sense {
                    true if *radius <= deep => no("a cylinder thinner than the wall"),
                    true => self.pipe(f, 0.0, radius - deep, lo, hi),
                    false => self.pipe(f, radius + deep, radius + 4.0 * t, lo, hi),
                }
            }
            Surface::Cone {
                frame,
                radius,
                semi_angle,
            } if face.same_sense => {
                let (lo, hi) = ends(self)?;
                let (tan, z) = (semi_angle.tan(), unit(frame.z));
                let at = |h: f64| radius + h * tan - deep / semi_angle.cos();
                // (as far as the moved cone's tip)
                let tip = -(radius - deep / semi_angle.cos()) / tan;
                let (lo, hi) = match tan < 0.0 {
                    true => (lo, hi.min(tip)),
                    false => (lo.max(tip), hi),
                };
                if hi - lo < 1e-6 * self.size {
                    return no("a cone thinner than the wall");
                }
                let mut section = vec![[0.0, lo]];
                for h in [lo, hi] {
                    if at(h) > 1e-9 * self.size {
                        section.push([at(h), h]);
                    }
                }
                section.push([0.0, hi]);
                section.dedup();
                let x = Frame::new(frame.o, z, frame.x).x;
                let plane = Frame {
                    o: frame.o,
                    x,
                    y: z,
                    z: x.cross(z),
                };
                let profile = Profile {
                    outer: Loop2 {
                        segs: polygon(&section),
                    },
                    holes: vec![],
                };
                revolve(&profile, &plane, ProfileAxis::Y, TAU)
                    .map_err(|_| RoundShellError::Unsupported("a section that does not turn"))
            }
            Surface::Sphere { frame, radius } => {
                let ball = |r: f64| {
                    crate::primitives::sphere_part(r)
                        .transformed(&crate::Xform::translation(frame.o))
                };
                let whole = match face.same_sense {
                    true if *radius <= deep => return no("a ball thinner than the wall"),
                    true => ball(radius - deep),
                    false => {
                        let (big, small) = (ball(radius + 4.0 * t), ball(radius + deep));
                        boolean(&big, &small, BoolOp::Subtract).map_err(RoundShellError::Boolean)?
                    }
                };
                // as much of it as there is of the face
                let (lo, hi) = ends(self)?;
                let far = radius + 5.0 * t;
                let (lo, hi) = (lo.max(-far), hi.min(far));
                let Some((o, z)) = self.axis(f) else {
                    return no("a face without an axis");
                };
                let base = Frame::new(o + z * lo, z, frame.x + frame.y * 0.5 + frame.z * 0.3);
                let band = cylinder_part_in(base, far, hi - lo);
                boolean(&whole, &band, BoolOp::Intersect).map_err(RoundShellError::Boolean)
            }
            _ => no("a face of a kind not moved"),
        }
    }

    /// One slab for faces that run into each other in hollow edges.
    fn joined(&self, faces: &[usize]) -> Made<Part> {
        let mut all: Option<Part> = None;
        for &f in faces.iter().filter(|f| !self.open.contains(f)) {
            let one = self.whole(f, 2.0 * self.t)?;
            all = Some(match all {
                None => one,
                Some(a) => boolean(&a, &one, BoolOp::Union).map_err(RoundShellError::Boolean)?,
            });
        }
        let Some(mut all) = all else {
            return no("no faces");
        };
        for &f in faces {
            all = boolean_allowing_open(&all, &self.core(f)?, BoolOp::Subtract).map_err(|e| {
                if std::env::var_os("NURBIX_SHELL_TRACE").is_some() {
                    eprintln!("shell_sharp: behind face {f} of {faces:?}: {e:?}");
                }
                RoundShellError::Boolean(e)
            })?;
        }
        Ok(all)
    }
}
