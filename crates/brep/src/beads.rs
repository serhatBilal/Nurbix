//! Weld beads: along the edges where solids stand on each other, found by themselves, each a
//! solid of its own with its length; and the butt seams between sides that lie flush.

use crate::geom::{Curve, Frame, NurbsPatch, Surface};
use crate::outline::Outline;
use crate::sew::orient;
use crate::structure::sound;
use crate::tess::{face_outline, outline_contains, tessellate_part, TessParams};
use crate::topo::{CoEdge, Edge, Face, Loop, Part};
use nurbix_mesh::tree::Tree;
use nurbix_nurbs::fit::interpolate_curve_at;
use nurbix_nurbs::{NurbsCurve, NurbsSurface, Vec3};
use rayon::prelude::*;
use std::sync::Arc;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Beads {
    /// How far a bead reaches along each of the two sides.
    pub leg: f64,
    /// What may be open between the solids and still be bridged.
    pub reach: f64,
    /// Not all along but in stretches this long, one every so much.
    pub run: Option<[f64; 2]>,
}

impl Default for Beads {
    fn default() -> Self {
        Beads {
            leg: 4.0,
            reach: 1.0,
            run: None,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// In the corner between two sides.
    Fillet,
    /// Between two that lie flush: no bead stands out, only its length is told.
    Butt,
    /// A corner without room for a bead this large.
    Narrow,
}

/// One run of a weld.
#[derive(Clone, Debug)]
pub struct Seam {
    /// The solids it joins: the one whose end it runs round first.
    pub of: [usize; 2],
    pub kind: Kind,
    /// Of the bead itself: of a stitched one the sum of its stretches.
    pub length: f64,
    pub closed: bool,
    pub line: Vec<Vec3>,
    /// The bead, of a stitched one its stretches: none but in a corner.
    pub beads: Vec<Part>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BeadError {
    Values,
    /// Fewer than two solids.
    Alone,
    /// They touch nowhere in a way that can be welded.
    Apart,
}

impl std::fmt::Display for BeadError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Self::Values => {
                "a bead's size must be above 0, and its stretches shorter than their pitch"
            }
            Self::Alone => "a weld needs two solids or more",
            Self::Apart => "the solids do not stand on each other anywhere",
        })
    }
}

impl std::error::Error for BeadError {}

fn unit(v: Vec3) -> Vec3 {
    v * (1.0 / v.length().max(1e-300))
}

type Aabb = (Vec3, Vec3);

fn boxed(points: impl Iterator<Item = Vec3>) -> Aabb {
    let big = f64::MAX;
    points.fold(
        (Vec3::new(big, big, big), Vec3::new(-big, -big, -big)),
        |(lo, hi), p| {
            (
                Vec3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z)),
                Vec3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z)),
            )
        },
    )
}

fn meets(a: &Aabb, b: &Aabb, by: f64) -> bool {
    let ov = |al: f64, ah: f64, bl: f64, bh: f64| al <= bh + by && bl <= ah + by;
    ov(a.0.x, a.1.x, b.0.x, b.1.x)
        && ov(a.0.y, a.1.y, b.0.y, b.1.y)
        && ov(a.0.z, a.1.z, b.0.z, b.1.z)
}

struct Side<'a> {
    face: &'a Face,
    outline: Option<Outline>,
    within: Aabb,
}

impl Side<'_> {
    /// The point of the surface nearest to `p`, how far off, and the way out there; none beside
    /// the face.
    fn under(&self, p: Vec3) -> Option<(f64, Vec3, Vec3)> {
        let (u, v) = self.face.surface.inverse(p, None);
        let q = self.face.surface.point(u, v);
        let on = (self.outline.as_ref()).is_none_or(|o| outline_contains(self.face, o, q));
        on.then(|| ((q - p).length(), q, self.up(q)))
    }

    fn up(&self, p: Vec3) -> Vec3 {
        let (u, v) = self.face.surface.inverse(p, None);
        self.face.surface.normal(u, v) * if self.face.same_sense { 1.0 } else { -1.0 }
    }
}

/// An edge and its two sides: each the number of the face and whether the face's loop runs along
/// the edge's own direction there.
struct Rim {
    edge: Arc<Edge>,
    sides: [(usize, bool); 2],
    within: Aabb,
}

struct Solid<'a> {
    sides: Vec<Side<'a>>,
    rims: Vec<Rim>,
    tree: Tree,
    within: Aabb,
}

impl<'a> Solid<'a> {
    fn of(part: &'a Part) -> Solid<'a> {
        let params = TessParams::for_part(part);
        let (mut mesh, _) = tessellate_part(part, &params);
        mesh.weld(1e-9);
        let fine = params.deflection;
        let box_of = |e: &Edge| {
            let (lo, hi) = boxed(e.polyline(fine).into_iter().chain([e.start, e.end]));
            let by = Vec3::new(fine, fine, fine);
            (lo - by, hi + by)
        };
        let sides = (part.faces.iter())
            .map(|face| {
                let around = face.loops.iter().flat_map(|l| &l.coedges);
                let all = around.map(|c| box_of(&c.edge));
                // (a round side bulges beyond its edges no more than they are apart)
                let (lo, hi) = boxed(all.flat_map(|b| [b.0, b.1]));
                let bulge = match face.surface {
                    Surface::Plane(_) => 0.0,
                    _ => (hi - lo).length(),
                };
                let by = Vec3::new(bulge, bulge, bulge);
                Side {
                    face,
                    outline: face_outline(face, fine),
                    within: (lo - by, hi + by),
                }
            })
            .collect();
        // (each edge with the faces along it)
        type Shared = (Arc<Edge>, Vec<(usize, bool)>);
        let mut rims: Vec<Shared> = Vec::new();
        let mut at = std::collections::HashMap::new();
        for (f, face) in part.faces.iter().enumerate() {
            for c in face.loops.iter().flat_map(|l| &l.coedges) {
                let k = *at.entry(Arc::as_ptr(&c.edge)).or_insert_with(|| {
                    rims.push((c.edge.clone(), Vec::new()));
                    rims.len() - 1
                });
                rims[k].1.push((f, c.forward));
            }
        }
        let rims = (rims.into_iter())
            .filter(|(e, _)| !e.is_degenerate())
            .filter_map(|(edge, on)| {
                let sides: [(usize, bool); 2] = on.try_into().ok()?;
                (sides[0].0 != sides[1].0).then(|| Rim {
                    within: box_of(&edge),
                    edge,
                    sides,
                })
            })
            .collect();
        let within = boxed(mesh.vertices.iter().copied());
        Solid {
            sides,
            rims,
            tree: Tree::of_solid(&mesh),
            within,
        }
    }

    fn holds(&self, p: Vec3) -> bool {
        meets(&(p, p), &self.within, 0.0) && self.tree.inside(p)
    }
}

/// The corner a bead fills at one point: where it is, on along the seam, along the two sides
/// away from it and out of them.
#[derive(Clone, Copy, Debug)]
struct Spot {
    p: Vec3,
    on: Vec3,
    ways: [Vec3; 2],
    ups: [Vec3; 2],
}

/// A stretch of an edge of solid `i` that stands on solid `j`, run so that what touches lies to
/// the left.
#[derive(Clone)]
struct Piece {
    rim: usize,
    /// The place in `rims[rim].sides` of the side that touches.
    touching: usize,
    /// The edge's parameters where it begins and ends.
    from: f64,
    to: f64,
    /// The side of `j` beside it, by where along it that begins.
    beside: Vec<(f64, usize)>,
    kind: Kind,
}

struct Pair<'a> {
    a: &'a Solid<'a>,
    b: &'a Solid<'a>,
    /// The solids near the two, which may lie where a bead would.
    others: Vec<&'a Solid<'a>>,
    how: Beads,
    size: f64,
}

/// What an edge is at one place: the kind of the seam and the side of `b` beside it.
type Is = Option<(Kind, usize)>;

impl Pair<'_> {
    fn tol(&self) -> f64 {
        1e-6 * self.size + 1e-3 * self.how.leg
    }

    /// The corner between the free side of a rim and the side `beside` of `b`, at `t`.
    fn spot(&self, rim: &Rim, touching: usize, t: f64, beside: usize) -> Spot {
        let e = &rim.edge;
        let p = e.curve.point(t);
        let (a, b) = e.range();
        let on = unit(e.curve.tangent(t)) * if b > a { 1.0 } else { -1.0 };
        let sides = [touching, 1 - touching].map(|k| {
            let (f, forward) = rim.sides[k];
            let up = self.a.sides[f].up(p);
            let on = if forward { on } else { on * -1.0 };
            (up, unit(up.cross(on)), on)
        });
        let up = self.b.sides[beside].up(p);
        let out = sides[0].1 * -1.0;
        // (what is open below is filled: down along the free side to the other solid)
        let under = {
            let s = &self.b.sides[beside].face.surface;
            let (u, v) = s.inverse(p, None);
            (p - s.point(u, v)).dot(up)
        };
        let steep = sides[1].1.dot(up);
        let p = match under > 0.0 && under <= 1.5 * self.how.reach && steep > 0.3 {
            true => p - sides[1].1 * (under / steep),
            false => p,
        };
        Spot {
            p,
            on: sides[0].2,
            ways: [unit(out - up * out.dot(up)), sides[1].1],
            ups: [up, sides[1].0],
        }
    }

    /// The side of `solid` the point `p` lies on, nearest first, that faces like `up`.
    fn lies(solid: &Solid, near: &[usize], p: Vec3, slack: f64, up: Vec3) -> Option<usize> {
        let here = (p, p);
        (near.iter())
            .filter(|f| meets(&here, &solid.sides[**f].within, slack))
            .filter_map(|f| {
                let (d, _, n) = solid.sides[*f].under(p)?;
                (d <= slack && n.dot(up) > 0.9).then_some((d, *f))
            })
            .min_by(|a, b| a.0.total_cmp(&b.0))
            .map(|x| x.1)
    }

    fn is(&self, rim: &Rim, touching: usize, t: f64, near: &[usize]) -> Is {
        let little = 0.02 * self.how.leg;
        let slack = self.tol() + self.how.reach;
        let e = &rim.edge;
        let p = e.curve.point(t);
        let (f1, forward) = rim.sides[touching];
        let (f2, back) = rim.sides[1 - touching];
        let on = unit(e.curve.tangent(t));
        let (a, b) = e.range();
        let on = if (b > a) == forward { on } else { on * -1.0 };
        let n1 = self.a.sides[f1].up(p);
        let into = unit(n1.cross(on));
        // the side does touch there
        Self::lies(self.b, near, p + into * little, slack, n1 * -1.0)?;
        let n2 = self.a.sides[f2].up(p);
        let on2 = if back == forward { on } else { on * -1.0 };
        let into2 = unit(n2.cross(on2));
        let out = p - into * little;
        if let Some(g) = Self::lies(self.b, near, out, slack, n1 * -1.0) {
            let s = self.spot(rim, touching, t, g);
            let open = s.ways[0]
                .dot(s.ways[1])
                .clamp(-1.0, 1.0)
                .acos()
                .to_degrees();
            // (a bead holds in corners from sharp to nearly flat)
            if s.ups[0].dot(s.ways[1]) > 0.0 && (30.0..=150.0).contains(&open) {
                let kind = match self.room(&s, g, f2) {
                    true => Kind::Fillet,
                    false => Kind::Narrow,
                };
                let middle = s.p + (s.ways[0] + s.ways[1]) * (0.3 * self.how.leg);
                let taken = |o: &&Solid| o.holds(middle);
                let taken = taken(&self.a) || taken(&self.b) || self.others.iter().any(taken);
                return (!taken).then_some((kind, g));
            }
        }
        // flush with it
        let over = p - into2 * (little + self.how.reach);
        let g = Self::lies(self.b, near, over, slack.max(0.05 * self.how.leg), n2)?;
        Some((Kind::Butt, g))
    }

    /// The stretches of a rim that stand on `b`.
    fn pieces(&self, which: usize) -> Vec<Piece> {
        let rim = &self.a.rims[which];
        let slack = self.tol() + self.how.reach + self.how.leg;
        if !meets(&rim.within, &self.b.within, slack) {
            return Vec::new();
        }
        let near: Vec<usize> = (0..self.b.sides.len())
            .filter(|f| meets(&rim.within, &self.b.sides[*f].within, slack))
            .collect();
        if near.is_empty() {
            return Vec::new();
        }
        let (a, b) = rim.edge.range();
        let long = crate::wire::length(std::slice::from_ref(&rim.edge));
        let n = ((2.0 * long / self.how.leg).ceil() as usize).clamp(8, 160);
        let at = |k: usize| a + (b - a) * (k as f64 + 0.5) / n as f64;
        let mut out = Vec::new();
        for touching in 0..2 {
            let is: Vec<Is> = (0..n)
                .map(|k| self.is(rim, touching, at(k), &near))
                .collect();
            let kind = |i: &Is| i.map(|x| x.0);
            let mut k = 0;
            while k < n {
                let Some((own, _)) = is[k] else {
                    k += 1;
                    continue;
                };
                let mut m = k;
                while m + 1 < n && kind(&is[m + 1]) == Some(own) {
                    m += 1;
                }
                // where it begins and ends: the end of the edge, or between two places
                let edge = |good: usize, bad: usize| {
                    let (mut lo, mut hi) = (at(good), at(bad));
                    for _ in 0..30 {
                        let mid = 0.5 * (lo + hi);
                        match kind(&self.is(rim, touching, mid, &near)) == Some(own) {
                            true => lo = mid,
                            false => hi = mid,
                        }
                    }
                    lo
                };
                let from = if k == 0 { a } else { edge(k, k - 1) };
                let to = if m + 1 == n { b } else { edge(m, m + 1) };
                let mut beside: Vec<(f64, usize)> = Vec::new();
                for (q, i) in is.iter().enumerate().take(m + 1).skip(k) {
                    let g = i.map_or(0, |x| x.1);
                    if beside.last().is_none_or(|l| l.1 != g) {
                        beside.push((at(q), g));
                    }
                }
                let mut p = Piece {
                    rim: which,
                    touching,
                    from,
                    to,
                    beside,
                    kind: own,
                };
                // (so that what touches lies to the left)
                if !rim.sides[touching].1 {
                    std::mem::swap(&mut p.from, &mut p.to);
                    p.beside.reverse();
                }
                out.push(p);
                k = m + 1;
            }
        }
        out
    }

    /// Whether both sides reach as far as the bead does.
    fn room(&self, s: &Spot, beside: usize, free: usize) -> bool {
        let leg = self.how.leg;
        // (up to a hair less: a plate as thick as the leg is thick enough)
        (self.settled(self.b, beside, s.p + s.ways[0] * (0.97 * leg))).is_some_and(|q| q.1)
            && (self.settled(self.a, free, s.p + s.ways[1] * (0.97 * leg))).is_some_and(|q| q.1)
    }

    /// The point of `solid`'s skin beside `q`, a leg's length along its side `side`, and
    /// whether the skin does reach there.
    fn settled(&self, solid: &Solid, side: usize, q: Vec3) -> Option<(Vec3, bool)> {
        let most = 0.35 * self.how.leg;
        let own = &solid.sides[side];
        let flat = matches!(own.face.surface, Surface::Plane(_));
        if let Some((d, at, _)) = own.under(q) {
            if d <= most {
                return Some((if flat { q } else { at }, true));
            }
        }
        // it may run over onto the next side
        let here = (q, q);
        let best = (solid.sides.iter())
            .filter(|s| meets(&here, &s.within, most))
            .filter_map(|s| s.under(q))
            .filter(|x| x.0 <= most)
            .min_by(|a, b| a.0.total_cmp(&b.0));
        if let Some((_, at, _)) = best {
            return Some((at, true));
        }
        if flat {
            return Some((q, false));
        }
        let (u, v) = own.face.surface.inverse(q, None);
        let at = own.face.surface.point(u, v);
        ((at - q).length() <= most).then_some((at, false))
    }

    /// The seams of `a`'s edges on `b`.
    fn seams(&self, of: [usize; 2]) -> Vec<Seam> {
        let slack = self.how.reach + self.how.leg;
        if !meets(&self.a.within, &self.b.within, slack) {
            return Vec::new();
        }
        let mut all: Vec<Piece> = (0..self.a.rims.len())
            .flat_map(|k| self.pieces(k))
            .collect();
        // (what is left of an edge by rounding is no seam)
        all.retain(|p| self.long(p) > 0.02 * self.how.leg);
        let mut out = Vec::new();
        for kind in [Kind::Fillet, Kind::Butt, Kind::Narrow] {
            let own = all.iter().filter(|p| p.kind == kind).cloned().collect();
            for c in self.chained(own) {
                if !self.within_walls(&c) {
                    self.run(c, of, &mut out);
                }
            }
        }
        out
    }

    fn long(&self, p: &Piece) -> f64 {
        *self.lengths(p).last().unwrap_or(&0.0)
    }

    /// How long the piece is up to each of 65 places even in its parameter.
    fn lengths(&self, p: &Piece) -> Vec<f64> {
        const N: usize = 64;
        let c = &self.a.rims[p.rim].edge.curve;
        let at = |k: f64| c.point(p.from + (p.to - p.from) * k / N as f64);
        let mut out = vec![0.0];
        for k in 0..N {
            let (a, m, b) = (at(k as f64), at(k as f64 + 0.5), at(k as f64 + 1.0));
            // (what the chords fall short by shrinks fourfold when they are halved)
            let (one, two) = ((b - a).length(), (m - a).length() + (b - m).length());
            out.push(out[k] + (4.0 * two - one) / 3.0);
        }
        out
    }

    fn end(&self, p: &Piece, last: bool) -> Vec3 {
        let t = if last { p.to } else { p.from };
        self.a.rims[p.rim].edge.curve.point(t)
    }

    /// Pieces that go on into each other, and whether they come round.
    fn chained(&self, mut left: Vec<Piece>) -> Vec<Chain> {
        let tol = 10.0 * self.tol();
        let mut out = Vec::new();
        while let Some(p) = left.pop() {
            let mut run = std::collections::VecDeque::from([p]);
            loop {
                let (first, last) = (
                    self.end(&run[0], false),
                    self.end(&run[run.len() - 1], true),
                );
                if let Some(k) =
                    (left.iter()).position(|p| (self.end(p, false) - last).length() < tol)
                {
                    run.push_back(left.swap_remove(k));
                } else if let Some(k) =
                    (left.iter()).position(|p| (self.end(p, true) - first).length() < tol)
                {
                    run.push_front(left.swap_remove(k));
                } else {
                    let closed = (first - last).length() < tol;
                    out.push(Chain {
                        pieces: run.into(),
                        closed,
                    });
                    break;
                }
            }
        }
        out
    }

    fn spot_at(&self, p: &Piece, t: f64) -> Spot {
        let forward = p.to > p.from;
        // (the parameters rise or fall along the piece)
        let on = (p.beside.iter())
            .rev()
            .find(|b| if forward { b.0 <= t } else { b.0 >= t })
            .or(p.beside.first());
        let g = on.map_or(0, |b| b.1);
        self.spot(&self.a.rims[p.rim], p.touching, t, g)
    }

    /// Whether it runs inside a tube, where nobody welds.
    fn within_walls(&self, c: &Chain) -> bool {
        let long = |p: &&Piece| self.long(p);
        let most = c.pieces.iter().max_by(|a, b| long(a).total_cmp(&long(b)));
        let Some(p) = most else {
            return false;
        };
        // (not right in the middle, where a wall opposite may have a gap)
        let s = self.spot_at(p, p.from + 0.47 * (p.to - p.from));
        let o = s.p + s.ups[1] * (0.1 * self.how.leg) - s.ways[1] * (1e-3 * self.how.leg);
        let o = match p.kind {
            Kind::Butt => o,
            _ => o + s.ways[1] * (0.3 * self.how.leg),
        };
        let far = 2.0 * self.size;
        [s.ups[1], s.on, s.on * -1.0]
            .iter()
            .all(|d| self.a.tree.first(o, unit(*d), far).is_some())
    }

    /// The seam of a chain: its beads, or what of them there is room for.
    fn run(&self, chain: Chain, of: [usize; 2], out: &mut Vec<Seam>) {
        let seam = |c: &Chain, kind: Kind, beads: Vec<Part>, length: f64| Seam {
            of,
            kind,
            length,
            closed: c.closed,
            line: self.line(c),
            beads,
        };
        let total = |c: &Chain| c.pieces.iter().map(|p| self.long(p)).sum::<f64>();
        if chain.pieces[0].kind != Kind::Fillet {
            let l = total(&chain);
            out.push(seam(&chain, chain.pieces[0].kind, Vec::new(), l));
            return;
        }
        let mut waiting = vec![chain];
        while let Some(mut c) = waiting.pop() {
            let nodes = self.nodes(&c);
            // where one turns too sharply for a bead to follow, or is too short for the beads
            // beside it, it is left out and the rest goes on without it
            if let Some((k, _)) = nodes.iter().enumerate().find(|n| n.1.is_none()) {
                if c.closed {
                    c.pieces.rotate_left(k);
                    c.closed = false;
                    waiting.push(c);
                } else {
                    let rest = c.pieces.split_off(k);
                    for pieces in [c.pieces, rest] {
                        if !pieces.is_empty() {
                            waiting.push(Chain {
                                pieces,
                                closed: false,
                            });
                        }
                    }
                }
                continue;
            }
            let nodes: Vec<Node> = nodes.into_iter().flatten().collect();
            let m = nodes.len();
            let bad = (0..c.pieces.len()).find(|k| {
                self.drawn(&c.pieces[*k], &nodes[*k], &nodes[(k + 1) % m])
                    .is_none()
            });
            if let Some(k) = bad {
                if c.closed {
                    c.pieces.rotate_left(k);
                    c.closed = false;
                    let first = c.pieces.remove(0);
                    let left = Chain {
                        pieces: vec![first],
                        closed: false,
                    };
                    let l = total(&left);
                    out.push(seam(&left, Kind::Narrow, Vec::new(), l));
                    if !c.pieces.is_empty() {
                        waiting.push(c);
                    }
                } else {
                    let mut rest = c.pieces.split_off(k);
                    let left = Chain {
                        pieces: vec![rest.remove(0)],
                        closed: false,
                    };
                    let l = total(&left);
                    out.push(seam(&left, Kind::Narrow, Vec::new(), l));
                    for pieces in [c.pieces, rest] {
                        if !pieces.is_empty() {
                            waiting.push(Chain {
                                pieces,
                                closed: false,
                            });
                        }
                    }
                }
                continue;
            }
            let long = total(&c);
            let parts = match self.how.run {
                None => vec![c.clone()],
                Some(run) => self.stitches(&c, run, long),
            };
            let mut length = 0.0;
            let mut beads = Vec::new();
            for p in &parts {
                if let Some(b) = self.bead(p) {
                    length += total(p);
                    beads.push(b);
                }
            }
            match beads.is_empty() {
                true => out.push(seam(&c, Kind::Narrow, beads, long)),
                false => out.push(seam(&c, Kind::Fillet, beads, length)),
            }
        }
    }

    fn line(&self, c: &Chain) -> Vec<Vec3> {
        let mut out: Vec<Vec3> = Vec::new();
        for p in &c.pieces {
            let curve = &self.a.rims[p.rim].edge.curve;
            let n = match curve {
                Curve::Line { .. } => 1,
                _ => 24,
            };
            let at = |k: usize| curve.point(p.from + (p.to - p.from) * k as f64 / n as f64);
            out.extend((usize::from(!out.is_empty())..=n).map(at));
        }
        out
    }

    /// The stretches of a stitched weld, spread evenly.
    fn stitches(&self, c: &Chain, [long, pitch]: [f64; 2], total: f64) -> Vec<Chain> {
        if total <= long * (1.0 + 1e-9) {
            return vec![c.clone()];
        }
        let slack = 1e-9 * total;
        let (n, step) = match c.closed {
            true => {
                let n = ((total + slack) / pitch).floor().max(1.0);
                (n, total / n)
            }
            false => {
                // (one at either end)
                let n = ((total - long + slack) / pitch).floor() + 1.0;
                (
                    n,
                    if n > 1.0 {
                        (total - long) / (n - 1.0)
                    } else {
                        0.0
                    },
                )
            }
        };
        (0..n as usize)
            .filter_map(|k| self.stretch(c, k as f64 * step, k as f64 * step + long))
            .collect()
    }

    /// The part of an unbroken chain between two lengths along it.
    fn stretch(&self, c: &Chain, lo: f64, hi: f64) -> Option<Chain> {
        let mut out = Vec::new();
        let mut before = 0.0;
        for p in &c.pieces {
            let s = self.lengths(p);
            let l = s[s.len() - 1];
            let (a, b) = ((lo - before).max(0.0), (hi - before).min(l));
            before += l;
            if b - a < 1e-6 * self.size {
                continue;
            }
            let at = |x: f64| {
                let k = s.partition_point(|v| *v < x).clamp(1, s.len() - 1);
                let part = (x - s[k - 1]) / (s[k] - s[k - 1]).max(1e-300);
                let share = (k as f64 - 1.0 + part.clamp(0.0, 1.0)) / (s.len() - 1) as f64;
                p.from + (p.to - p.from) * share
            };
            let mut q = p.clone();
            (q.from, q.to) = (at(a), at(b));
            out.push(q);
        }
        (!out.is_empty()).then_some(Chain {
            pieces: out,
            closed: false,
        })
    }

    /// The sections of the bead where its pieces begin and end; none where one piece cannot go
    /// over into the next.
    fn nodes(&self, c: &Chain) -> Vec<Option<Node>> {
        let leg = self.how.leg;
        let n = c.pieces.len();
        let free = |p: &Piece| self.a.rims[p.rim].sides[1 - p.touching].0;
        let beside = |p: &Piece, last: bool| match last {
            true => p.beside.last().map_or(0, |b| b.1),
            false => p.beside.first().map_or(0, |b| b.1),
        };
        let spot = |p: &Piece, last: bool| self.spot_at(p, if last { p.to } else { p.from });
        let one = |p: &Piece, last: bool, off: [Vec3; 2]| -> Option<Node> {
            let at = spot(p, last).p;
            let a = self.settled(self.b, beside(p, last), at + off[0] * leg)?.0;
            let b = self.settled(self.a, free(p), at + off[1] * leg)?.0;
            Some(Node { p: at, q: [a, b] })
        };
        let mut out = Vec::new();
        for k in 0..=n {
            if k == n && c.closed {
                break;
            }
            let (x, y) = (
                (k > 0 || c.closed).then(|| &c.pieces[(k + n - 1) % n]),
                (k < n).then(|| &c.pieces[k]),
            );
            out.push(match (x, y) {
                (Some(x), Some(y)) => {
                    let (s, t) = (spot(x, true), spot(y, false));
                    let off = [0, 1].map(|i| turned(s.ways[i], s.ups[i], t.ways[i], t.ups[i]));
                    match off {
                        [Some(a), Some(b)] => one(x, true, [a, b]),
                        _ => None,
                    }
                }
                (Some(x), None) => one(x, true, spot(x, true).ways),
                (None, Some(y)) => one(y, false, spot(y, false).ways),
                (None, None) => None,
            });
        }
        // (the first and the last of an open one stand by themselves)
        if !c.closed {
            for k in [0, n] {
                if out[k].is_none() {
                    let (p, last) = if k == 0 {
                        (&c.pieces[0], false)
                    } else {
                        (&c.pieces[n - 1], true)
                    };
                    let s = spot(p, last);
                    out[k] = Some(Node {
                        p: s.p,
                        q: s.ways.map(|w| s.p + w * leg),
                    });
                }
            }
        }
        out
    }

    /// The three curves a piece of a bead runs along, from the section `s` to the section `e`:
    /// none where they would turn back.
    fn drawn(&self, p: &Piece, s: &Node, e: &Node) -> Option<[Arc<Edge>; 3]> {
        let leg = self.how.leg;
        let tol = 1e-7 * self.size;
        let edge = &self.a.rims[p.rim].edge;
        let free = self.a.rims[p.rim].sides[1 - p.touching].0;
        let sect = |t: f64| -> Option<(Spot, [Vec3; 2])> {
            let spot = self.spot_at(p, t);
            let g = {
                let forward = p.to > p.from;
                let on = (p.beside.iter())
                    .rev()
                    .find(|b| if forward { b.0 <= t } else { b.0 >= t });
                on.or(p.beside.first())?.1
            };
            let a = self.settled(self.b, g, spot.p + spot.ways[0] * leg)?.0;
            let b = self.settled(self.a, free, spot.p + spot.ways[1] * leg)?.0;
            Some((spot, [a, b]))
        };
        let at = |x: f64| p.from + (p.to - p.from) * x;
        let mid = sect(at(0.5))?;
        let on = [0, 1].map(|k| (e.q[k] - s.q[k]).dot(mid.0.on));
        let ends = [
            [s.p, mid.0.p, e.p],
            [s.q[0], mid.1[0], e.q[0]],
            [s.q[1], mid.1[1], e.q[1]],
        ];
        let straight = |[a, m, b]: &[Vec3; 3]| {
            let d = unit(*b - *a);
            let w = *m - *a;
            (w - d * w.dot(d)).length() < 10.0 * tol
        };
        if ends.iter().all(straight) {
            if on.iter().any(|d| *d < 1e-3 * leg) {
                return None;
            }
            return Some(ends.map(|[a, _, b]| line(a, b)));
        }
        if let Curve::Circle { frame, .. } = &edge.curve {
            // round one axis, all three
            let tall = |q: Vec3| {
                let d = frame.local(q);
                (d.x.hypot(d.y), d.z)
            };
            let level = |v: &[Vec3; 3]| {
                let (a, b, c) = (tall(v[0]), tall(v[1]), tall(v[2]));
                let same = |x: (f64, f64), y: (f64, f64)| {
                    (x.0 - y.0).abs() < 10.0 * tol && (x.1 - y.1).abs() < 10.0 * tol
                };
                same(a, b) && same(b, c)
            };
            if ends.iter().all(level) {
                let (a, b) = edge.range();
                let forward = (p.to > p.from) == (b > a);
                let sense = edge.same_sense() == forward;
                let arcs = ends.map(|[a, m, b]| {
                    let (r, z) = tall(m);
                    let f = Frame {
                        o: frame.o + frame.z * z,
                        ..*frame
                    };
                    (r > 10.0 * tol).then(|| {
                        let c = Curve::Circle {
                            frame: f,
                            radius: r,
                        };
                        Arc::new(Edge::new(c, a, b, sense))
                    })
                });
                // (inside a round corner smaller than the bead there is no room)
                let turn = |q: Vec3| {
                    let d = frame.local(q);
                    d.y.atan2(d.x)
                };
                let same = |a: f64, b: f64| ((a - b).sin()).abs() < 1e-3 && (a - b).cos() > 0.0;
                let round = |v: &[Vec3; 3]| same(turn(v[1]), turn(ends[0][1]));
                return match (ends.iter().all(round), arcs) {
                    (true, [Some(a), Some(b), Some(c)]) => Some([a, b, c]),
                    _ => None,
                };
            }
        }
        // through as many sections as it takes
        let long = self.long(p);
        let n = ((long / (0.2 * leg)).ceil() as usize).clamp(8, 60);
        let mut all: Vec<[Vec3; 3]> = vec![[s.p, s.q[0], s.q[1]]];
        let ends_of = [sect(p.from)?.1, sect(p.to)?.1];
        for k in 1..n {
            let x = k as f64 / n as f64;
            let (spot, q) = sect(at(x))?;
            // (what the sections at the ends are turned by fades out within a leg's length)
            let part = |d: f64| (1.0 - d * long / leg.min(0.5 * long)).max(0.0);
            let (u, v) = (part(x), part(1.0 - x));
            let q =
                [0, 1].map(|i| q[i] + (s.q[i] - ends_of[0][i]) * u + (e.q[i] - ends_of[1][i]) * v);
            all.push([spot.p, q[0], q[1]]);
        }
        all.push([e.p, e.q[0], e.q[1]]);
        for w in all.windows(2) {
            let d = w[1][0] - w[0][0];
            if d.length() < 1e-9 * self.size || (1..3).any(|i| (w[1][i] - w[0][i]).dot(d) <= 0.0) {
                return None;
            }
        }
        let mut u = vec![0.0];
        for w in all.windows(2) {
            u.push(u[u.len() - 1] + (w[1][0] - w[0][0]).length());
        }
        let most = u[u.len() - 1];
        u.iter_mut().for_each(|x| *x /= most);
        let through = |i: usize| -> Option<Arc<Edge>> {
            let q: Vec<Vec3> = all.iter().map(|s| s[i]).collect();
            let c = interpolate_curve_at(&q, &u, 3).ok()?;
            let (a, b) = (q[0], q[q.len() - 1]);
            Some(Arc::new(Edge::spanning(
                Curve::Nurbs(c.into()),
                a,
                b,
                0.0,
                1.0,
            )))
        };
        Some([through(0)?, through(1)?, through(2)?])
    }

    /// The solid of a chain.
    fn bead(&self, c: &Chain) -> Option<Part> {
        let mut c = c.clone();
        if c.closed && c.pieces.len() == 1 {
            // (halved, so that it has sections to be put together at)
            let half = 0.5 * (c.pieces[0].from + c.pieces[0].to);
            let mut second = c.pieces[0].clone();
            c.pieces[0].to = half;
            second.from = half;
            // (the side beside it from there on)
            let on = |b: &&(f64, usize)| (b.0 <= half) == (second.to > second.from);
            if let Some(b) = second.beside.iter().rev().find(on).copied() {
                let forward = second.to > second.from;
                second
                    .beside
                    .retain(|x| if forward { x.0 > half } else { x.0 < half });
                second.beside.insert(0, (half, b.1));
            }
            c.pieces.push(second);
        }
        let nodes: Vec<Node> = self.nodes(&c).into_iter().collect::<Option<_>>()?;
        let m = nodes.len();
        let rungs: Vec<[Arc<Edge>; 3]> = (nodes.iter())
            .map(|n| [line(n.p, n.q[0]), line(n.p, n.q[1]), line(n.q[0], n.q[1])])
            .collect();
        let mut faces = Vec::new();
        for (k, p) in c.pieces.iter().enumerate() {
            let (s, e) = (k, (k + 1) % m);
            let [root, a, b] = self.drawn(p, &nodes[s], &nodes[e])?;
            let strip = |l: &Arc<Edge>, r: &Arc<Edge>, i: usize| -> Option<Face> {
                let ring = [
                    (l, true),
                    (&rungs[e][i], true),
                    (r, false),
                    (&rungs[s][i], false),
                ];
                Some(face(between(l, r, 1e-6 * self.size)?, &ring))
            };
            faces.push(strip(&root, &a, 0)?);
            faces.push(strip(&root, &b, 1)?);
            faces.push(strip(&a, &b, 2)?);
        }
        if !c.closed {
            for k in [0, m - 1] {
                let n = &nodes[k];
                let [a, b, c] = &rungs[k];
                let up = (n.q[0] - n.p).cross(n.q[1] - n.p);
                let plane = Surface::Plane(Frame::new(n.p, unit(up), n.q[0] - n.p));
                faces.push(face(plane, &[(a, true), (c, true), (b, false)]));
            }
        }
        let mut part = Part {
            name: "weld".into(),
            faces,
            ..Default::default()
        };
        orient(&mut part);
        sound(&part).then_some(part)
    }
}

/// The section of a bead: the corner it fills and the ends of its two legs.
#[derive(Clone, Copy, Debug)]
struct Node {
    p: Vec3,
    q: [Vec3; 2],
}

#[derive(Clone)]
struct Chain {
    pieces: Vec<Piece>,
    closed: bool,
}

/// Where a leg's end comes to lie, for a leg of 1, at a corner of a bead: `t` along the side and
/// `n` out of it, before and after.
fn turned(t1: Vec3, n1: Vec3, t2: Vec3, n2: Vec3) -> Option<Vec3> {
    if t1.dot(t2) > 1.0 - 1e-6 {
        return Some(unit(t1 + t2));
    }
    let w = match n1.dot(n2) > 1.0 - 1e-6 {
        true => unit(t1 + t2),
        // along the edge the two sides meet in
        false => {
            let w = unit(n1.cross(n2));
            w * if w.dot(t1 + t2) < 0.0 { -1.0 } else { 1.0 }
        }
    };
    let (a, b) = (w.dot(t1), w.dot(t2));
    (a > 0.25 && b > 0.25).then(|| w * (0.5 / a + 0.5 / b))
}

fn line(a: Vec3, b: Vec3) -> Arc<Edge> {
    Arc::new(Edge::new(Curve::Line { o: a, dir: b - a }, a, b, true))
}

fn face(surface: Surface, ring: &[(&Arc<Edge>, bool)]) -> Face {
    Face {
        surface,
        same_sense: true,
        loops: vec![Loop {
            coedges: (ring.iter())
                .map(|(e, forward)| CoEdge {
                    edge: (*e).clone(),
                    forward: *forward,
                })
                .collect(),
        }],
    }
}

/// The surface of the straight lines from one curve to the other.
fn between(a: &Edge, b: &Edge, tol: f64) -> Option<Surface> {
    match (&a.curve, &b.curve) {
        (Curve::Line { .. }, Curve::Line { .. }) => {
            let across = b.start - a.start;
            let long = if (a.end - a.start).length() > (b.end - b.start).length() {
                a.end - a.start
            } else {
                b.end - b.start
            };
            let n = unit(long.cross(across));
            if [a.end, b.end]
                .iter()
                .all(|p| (*p - a.start).dot(n).abs() < tol)
            {
                return Some(Surface::Plane(Frame::new(a.start, n, long)));
            }
        }
        (
            Curve::Circle { frame, radius: r },
            Curve::Circle {
                frame: g,
                radius: s,
            },
        ) => {
            let up = (g.o - frame.o).dot(frame.z);
            if up.abs() < tol {
                return Some(Surface::Plane(*frame));
            }
            if (r - s).abs() < tol {
                return Some(Surface::Cylinder {
                    frame: *frame,
                    radius: *r,
                });
            }
            // (wider along its axis)
            let sign = if (s - r) * up > 0.0 { 1.0 } else { -1.0 };
            return Some(Surface::Cone {
                frame: Frame::new(frame.o, frame.z * sign, frame.x),
                radius: *r,
                semi_angle: ((s - r) / (up * sign)).atan(),
            });
        }
        _ => {}
    }
    let (p, q) = (a.to_nurbs()?, b.to_nurbs()?);
    ruled(&p, &q)
}

/// The surface of the lines between two curves over the same parameters.
fn ruled(a: &NurbsCurve, b: &NurbsCurve) -> Option<Surface> {
    if a.control_points().len() != b.control_points().len() || a.degree() != b.degree() {
        return None;
    }
    let net = (a.control_points().iter())
        .zip(b.control_points())
        .flat_map(|(p, q)| [*p, *q])
        .collect();
    let knots = (a.knots().to_vec(), vec![0.0, 0.0, 1.0, 1.0]);
    let size = (a.control_points().len(), 2);
    let s = NurbsSurface::from_homogeneous((a.degree(), 1), knots, size, net).ok()?;
    Some(Surface::Nurbs(NurbsPatch::new(Arc::new(s))))
}

/// The solids a part is made of, each by itself.
pub fn lumps(part: &Part) -> Vec<Part> {
    (crate::sew::components(&part.faces).into_iter())
        .map(|faces| Part {
            faces: faces.iter().map(|f| part.faces[*f].clone()).collect(),
            ..Default::default()
        })
        .collect()
}

/// The seams between `solids`, all but those of pairs `skip` leaves out.
pub fn seams(
    solids: &[Part],
    skip: &(dyn Fn(usize, usize) -> bool + Sync),
    how: &Beads,
) -> Result<Vec<Seam>, BeadError> {
    let fine = how.leg.is_finite() && how.leg > 0.0 && how.reach.is_finite() && how.reach >= 0.0;
    let run = how
        .run
        .is_none_or(|[l, p]| l.is_finite() && p.is_finite() && l > 0.0 && p > l);
    if !fine || !run {
        return Err(BeadError::Values);
    }
    if solids.len() < 2 {
        return Err(BeadError::Alone);
    }
    let all: Vec<Solid> = solids.par_iter().map(Solid::of).collect();
    let (lo, hi) = boxed(all.iter().flat_map(|s| [s.within.0, s.within.1]));
    let size = (hi - lo).length().max(1e-9);
    let slack = how.reach + how.leg;
    let pairs: Vec<[usize; 2]> = (0..all.len())
        .flat_map(|i| (0..all.len()).map(move |j| [i, j]))
        .filter(|[i, j]| i != j && meets(&all[*i].within, &all[*j].within, slack))
        .filter(|[i, j]| !skip(*i.min(j), *i.max(j)))
        .collect();
    let found: Vec<Vec<Seam>> = (pairs.par_iter())
        .map(|&[i, j]| {
            let near = |k: &usize| *k != i && *k != j;
            let both = |k: &usize| {
                let w = &all[*k].within;
                meets(w, &all[i].within, slack) && meets(w, &all[j].within, slack)
            };
            Pair {
                a: &all[i],
                b: &all[j],
                others: (0..all.len())
                    .filter(near)
                    .filter(both)
                    .map(|k| &all[k])
                    .collect(),
                how: *how,
                size,
            }
            .seams([i, j])
        })
        .collect();
    let mut out: Vec<Seam> = Vec::new();
    for s in found.into_iter().flatten() {
        // (where two edges lie on each other the seam is found from both)
        let twice = s.kind != Kind::Fillet && {
            let m = s.line[s.line.len() / 2];
            let q = s.line[s.line.len() / 2 - 1];
            let m = (m + q) * 0.5;
            out.iter().any(|o| {
                o.of == [s.of[1], s.of[0]] && o.kind == s.kind && beside(&o.line, m) < 0.2 * how.leg
            })
        };
        if !twice {
            out.push(s);
        }
    }
    if out.is_empty() && !pairs.is_empty() || pairs.is_empty() {
        return Err(BeadError::Apart);
    }
    Ok(out)
}

/// How far `p` is from a line of points.
fn beside(line: &[Vec3], p: Vec3) -> f64 {
    (line.windows(2))
        .map(|w| {
            let d = w[1] - w[0];
            let t = ((p - w[0]).dot(d) / d.dot(d).max(1e-300)).clamp(0.0, 1.0);
            (p - w[0] - d * t).length()
        })
        .fold(f64::MAX, f64::min)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::primitives::{box_part, cylinder_part};
    use crate::profiles::find;
    use crate::structure::{frame, Bar, Group, How};
    use crate::Xform;
    use std::f64::consts::PI;

    fn v(x: f64, y: f64, z: f64) -> Vec3 {
        Vec3::new(x, y, z)
    }

    fn at(p: Part, by: Vec3) -> Part {
        let mut x = Xform::IDENTITY;
        x.t = by;
        p.transformed(&x)
    }

    fn volume(p: &Part) -> f64 {
        {
            let (mesh, tags, _) =
                crate::tess::tessellate_part_tagged(p, &crate::TessParams::for_part(p));
            crate::mass_props(p, &mesh, &tags).volume
        }
    }

    fn all(solids: &[Part], how: &Beads) -> Vec<Seam> {
        seams(solids, &|_, _| false, how).unwrap()
    }

    #[test]
    fn a_small_gap_is_bridged() {
        let plate = at(box_part(200.0, 200.0, 10.0), v(-100.0, -100.0, -10.0));
        let block = |open| at(box_part(50.0, 50.0, 20.0), v(-25.0, -25.0, open));
        let s = all(&[plate.clone(), block(0.5)], &Beads::default());
        let made = volume(&s[0].beads[0]);
        assert!(
            (made - (100.0 * 16.0 + 4.0 / 3.0 * 64.0)).abs() < 1e-3,
            "{made}"
        );
        let (lo, _) = s[0].beads[0].bounds().unwrap();
        assert!(lo.z.abs() < 1e-9);
        let none = seams(&[plate, block(1.5)], &|_, _| false, &Beads::default());
        assert_eq!(none.err(), Some(BeadError::Apart));
    }

    #[test]
    fn a_block_on_a_plate_is_welded_all_round() {
        let plate = at(box_part(200.0, 200.0, 10.0), v(-100.0, -100.0, -10.0));
        let block = at(box_part(50.0, 50.0, 20.0), v(-25.0, -25.0, 0.0));
        let s = all(&[plate.clone(), block.clone()], &Beads::default());
        assert_eq!(s.len(), 1);
        assert!(s[0].closed && s[0].kind == Kind::Fillet && s[0].of == [1, 0]);
        assert!((s[0].length - 200.0).abs() < 1e-6);
        let made = volume(&s[0].beads[0]);
        assert!(
            (made - (100.0 * 16.0 + 4.0 / 3.0 * 64.0)).abs() < 1e-3,
            "{made}"
        );
        // stitched: 20 long, one every 50
        let run = Beads {
            run: Some([20.0, 50.0]),
            ..Beads::default()
        };
        let s = all(&[plate.clone(), block], &run);
        assert_eq!((s.len(), s[0].beads.len()), (1, 4));
        assert!((s[0].length - 80.0).abs() < 1e-6);
        // a round one: a ring with a sloping side
        let rod = cylinder_part(20.0, 30.0);
        let s = all(&[plate.clone(), rod], &Beads::default());
        assert_eq!((s.len(), s[0].closed), (1, true));
        assert!((s[0].length - 40.0 * PI).abs() < 1e-2);
        let made = volume(&s[0].beads[0]);
        assert!(
            (made - PI * (20.0 * 16.0 + 64.0 / 3.0)).abs() < 0.5,
            "{made}"
        );
        // two that do not touch
        let far = at(box_part(5.0, 5.0, 5.0), v(0.0, 0.0, 9.0));
        let none = seams(&[plate, far], &|_, _| false, &Beads::default());
        assert_eq!(none.err(), Some(BeadError::Apart));
    }

    fn tee(post: &str, rail: &str) -> Vec<Part> {
        let line = |a: Vec3, b: Vec3, group| Bar {
            path: super::line(a, b),
            group,
        };
        let bars = [
            line(v(0.0, 0.0, 0.0), v(0.0, 0.0, 600.0), 0),
            line(v(0.0, 0.0, 300.0), v(600.0, 0.0, 300.0), 1),
        ];
        let groups = [post, rail].map(|n| Group::of(find(n).unwrap().shape.clone()));
        let all = frame(&bars, &groups, &How::default()).unwrap();
        all.into_iter().map(|m| m.part).collect()
    }

    fn told(s: &[Seam]) -> String {
        s.iter()
            .map(|s| {
                let v: f64 = s.beads.iter().map(volume).sum();
                format!(
                    "{:?} {:?} long {:.3} closed {} beads {} vol {v:.3}\n",
                    s.of,
                    s.kind,
                    s.length,
                    s.closed,
                    s.beads.len()
                )
            })
            .collect()
    }

    #[test]
    fn tubes_are_welded_where_they_meet() {
        use Kind::{Butt, Fillet, Narrow};
        type Told = (&'static str, &'static str, [(Kind, usize, f64); 2]);
        let none = (Narrow, 0, 0.0);
        // (how many seams of a kind, and how long they are together)
        let all_of: [Told; 7] = [
            ("SHS 50x50x3", "SHS 40x40x3", [(Fillet, 1, 149.7), none]),
            ("SHS 50x50x3", "CHS 33.7x2.6", [(Fillet, 1, 105.87), none]),
            ("CHS 60.3x4", "CHS 33.7x2.6", [(Fillet, 1, 108.3), none]),
            ("HEA 100", "IPE 80", [(Fillet, 1, 327.8), none]),
            // sides that run on into each other
            ("SHS 50x50x3", "SHS 50x50x3", [(Fillet, 2, 88.0), none]),
            (
                "CHS 60.3x4",
                "CHS 60.3x4",
                [(Fillet, 2, 167.2), (Butt, 2, 56.2)],
            ),
            (
                "IPE 100",
                "L 50x50x5",
                [(Fillet, 1, 143.99), (Narrow, 1, 50.0)],
            ),
        ];
        for (post, rail, wanted) in all_of {
            let how = Beads {
                leg: 3.0,
                ..Beads::default()
            };
            let seams = all(&tee(post, rail), &how);
            for (kind, n, long) in wanted {
                let own: Vec<&Seam> = seams.iter().filter(|s| s.kind == kind).collect();
                let sum: f64 = own.iter().map(|s| s.length).sum();
                let fine = n == 0 || (own.len() == n && (sum - long).abs() < 0.2);
                assert!(fine, "{post} {rail} {kind:?}\n{}", told(&seams));
            }
        }
    }
}
