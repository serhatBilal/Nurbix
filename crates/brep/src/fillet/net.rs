//! Edges between flat faces (and those between round walls and flat ones square to them: the
//! arcs of an outline, and the straight edges its corners rise in) rounded together, as many as are picked: the B-Rep edited at once, with no boolean. What a round ends
//! in is told by the vertex there: the ball stands still where three rounds meet, a chain runs on
//! smoothly, two rounds meet in a mitre, one alone ends in the face it runs up to.

use super::{
    chain, diag_of, faces_of, free, lies_smooth, mitre, remains, rim_result_is_sound, shrink,
    trace, FilletError,
};
use crate::geom::{unwrap_near, Curve, Frame, Surface};
use crate::ssi;
use crate::topo::{CoEdge, Edge, Face, Loop, Part};
use nurbix_nurbs::Vec3;
use std::collections::HashMap;
use std::f64::consts::TAU;
use std::sync::Arc;

fn unit(v: Vec3) -> Vec3 {
    v * (1.0 / v.length().max(1e-300))
}

/// A piece that runs round a third round: its surface and sense, its borders with the rounds and
/// that on the face it stands on.
type Turn = (Surface, bool, Vec<Arc<Edge>>, Arc<Edge>);

/// An edge to be rounded.
struct Pick {
    edge: Arc<Edge>,
    faces: [usize; 2],
    /// Whether each face's loop runs along the edge.
    with: [bool; 2],
    /// 1 where material is taken away, -1 where it is filled in.
    turn: f64,
}

/// A round's end: where it touches its two faces, and the edges across from the one to the other.
type End = ([Vec3; 2], Vec<Arc<Edge>>);

struct Net<'a> {
    part: &'a Part,
    all: Vec<Arc<Edge>>,
    size: f64,
    tol: f64,
    picks: Vec<Pick>,
    ends: Vec<[Option<End>; 2]>,
    /// Where the edges that stay are cut short at their start and end.
    short: HashMap<usize, [Option<Vec3>; 2]>,
    /// The edges new in the corners of faces rounds end in.
    across: Vec<(usize, Vec3, Arc<Edge>)>,
    /// The balls: their centres, outward or not, and their borders.
    balls: Vec<(Vec3, f64, Vec<Arc<Edge>>)>,
    /// Where two rounds run round a third that turns the other way.
    turns: Vec<Turn>,
    /// Where the ball is too big for some of the edges: what there is in their place.
    shrunk: Option<shrink::Shrunk>,
}

/// The point as far from three planes through `v` as `off` is long, on their inner side for a
/// positive one.
fn between(v: Vec3, [a, b, c]: [Vec3; 3], off: f64) -> Option<Vec3> {
    let det = a.dot(b.cross(c));
    (det.abs() > 1e-3).then(|| v - (b.cross(c) + c.cross(a) + a.cross(b)) * (off / det))
}

/// The ball's arc from `a` to `b`.
fn arc(c: Vec3, a: Vec3, b: Vec3) -> Edge {
    let frame = Frame::new(c, (a - c).cross(b - c), a - c);
    let radius = (a - c).length();
    Edge::new(Curve::Circle { frame, radius }, a, b, true)
}

/// Where the circles about `o` of the radii `r` cross, in a plane.
fn crossings(o: [[f64; 2]; 2], r: [f64; 2]) -> Option<[[f64; 2]; 2]> {
    let d = [o[1][0] - o[0][0], o[1][1] - o[0][1]];
    let l = d[0].hypot(d[1]);
    let a = (r[0] * r[0] - r[1] * r[1] + l * l) / (2.0 * l);
    let h = r[0] * r[0] - a * a;
    (l > 1e-9 * (r[0] + r[1]) && h > 0.0).then(|| {
        let (e, h) = ([d[0] / l, d[1] / l], h.sqrt());
        [h, -h].map(|h| [o[0][0] + e[0] * a - e[1] * h, o[0][1] + e[1] * a + e[0] * h])
    })
}

/// Where a coedge starts and ends as its loop runs.
fn walked(c: &CoEdge) -> (Vec3, Vec3) {
    match c.forward {
        true => (c.edge.start, c.edge.end),
        false => (c.edge.end, c.edge.start),
    }
}

/// The line in which a round touches a face of its own, or the point it shrinks to.
enum Border {
    Along(Arc<Edge>),
    Point,
}

impl Net<'_> {
    fn surface(&self, f: usize) -> &Surface {
        &self.part.faces[f].surface
    }

    fn is_flat(&self, f: usize) -> bool {
        matches!(self.surface(f), Surface::Plane(_))
    }

    /// Whether the face `f` keeps one section along `way`.
    fn runs_along(&self, f: usize, way: Vec3) -> bool {
        match self.surface(f) {
            Surface::Plane(at) => unit(at.z).dot(way).abs() < 1e-9,
            Surface::Cylinder { frame, .. } => unit(frame.z).cross(way).length() < 1e-9,
            _ => false,
        }
    }

    /// The point of the face `f`'s surface nearest the ball's centre `c`.
    fn foot(&self, f: usize, c: Vec3) -> Vec3 {
        let (u, v) = self.surface(f).inverse(c, None);
        self.surface(f).point(u, v)
    }

    /// The centre of the ball beside the point `at` of a straight edge, one of whose faces at
    /// least is round: in the plane square to the edge, where the walls moved by the ball's
    /// radius cross, the place nearest the edge.
    fn between_walls(&self, p: &Pick, at: Vec3, way: Vec3) -> Option<Vec3> {
        let r = p.turn * self.size;
        let n = self.normals(p, at);
        let x = n[0];
        let y = way.cross(x);
        let flat = |q: Vec3| [(q - at).dot(x), (q - at).dot(y)];
        // the axis of a round wall and how far from it the centre lies
        let circle = |i: usize| match self.surface(p.faces[i]) {
            Surface::Cylinder { frame, radius } => {
                let o = flat(frame.o);
                let away = flat(at + n[i]);
                let out = away[0] * o[0] + away[1] * o[1] < 0.0;
                let far = if out { radius - r } else { radius + r };
                (far > 0.01 * self.size).then_some((o, far))
            }
            _ => None,
        };
        let round = [0, 1].map(|i| !self.is_flat(p.faces[i]));
        let places = match round {
            [true, true] => {
                let ((a, r), (b, s)) = (circle(0)?, circle(1)?);
                crossings([a, b], [r, s])?
            }
            [false, false] => return None,
            _ => {
                let i = usize::from(round[1]);
                let (o, far) = circle(i)?;
                let m = flat(at + n[1 - i]);
                let off = o[0] * m[0] + o[1] * m[1] + r;
                let half = far * far - off * off;
                if half <= 0.0 {
                    return None;
                }
                let half = half.sqrt();
                [half, -half].map(|h| [o[0] - m[0] * off - m[1] * h, o[1] - m[1] * off + m[0] * h])
            }
        };
        let [a, b] = places.map(|q| (q[0].hypot(q[1]), at + x * q[0] + y * q[1]));
        Some(if a.0 < b.0 { a.1 } else { b.1 })
    }

    fn normal(&self, f: usize, p: Vec3) -> Vec3 {
        let f = &self.part.faces[f];
        let (u, v) = f.surface.inverse(p, None);
        unit(f.surface.normal(u, v)) * if f.same_sense { 1.0 } else { -1.0 }
    }

    fn pick(&self, i: usize) -> Option<Pick> {
        let edge = self.all[i].clone();
        let uses = faces_of(self.part, &edge);
        let [(f, wf), (g, wg)] = uses[..] else {
            return None;
        };
        if f == g || (edge.end - edge.start).length() < 1e3 * self.tol {
            return None;
        }
        let known = match (&edge.curve, self.surface(f), self.surface(g)) {
            (Curve::Line { .. }, Surface::Plane(_), Surface::Plane(_)) => true,
            (Curve::Line { .. }, _, _) => {
                let way = unit(edge.end - edge.start);
                [f, g].into_iter().all(|f| self.runs_along(f, way))
            }
            (
                Curve::Circle { frame, radius },
                Surface::Plane(p),
                Surface::Cylinder {
                    frame: c,
                    radius: r,
                },
            )
            | (
                Curve::Circle { frame, radius },
                Surface::Cylinder {
                    frame: c,
                    radius: r,
                },
                Surface::Plane(p),
            ) => {
                let (z, off) = (unit(frame.z), c.o - frame.o);
                z.cross(unit(p.z)).length() < 1e-9
                    && z.cross(unit(c.z)).length() < 1e-9
                    && (off - z * off.dot(z)).length() < self.tol
                    && (r - radius).abs() < self.tol
            }
            _ => false,
        };
        let mut pick = Pick {
            edge,
            faces: [f, g],
            with: [wf, wg],
            turn: 1.0,
        };
        let (p, t) = self.place(&pick, 0.5);
        let ([a, _], [_, m]) = (self.into(&pick, p, t), self.normals(&pick, p));
        pick.turn = if a.dot(m) < 0.0 { 1.0 } else { -1.0 };
        known.then_some(pick)
    }

    /// The point of an edge at the fraction `k` of it, and the way it runs.
    fn place(&self, p: &Pick, k: f64) -> (Vec3, Vec3) {
        let (a, b) = p.edge.range();
        let t = a + (b - a) * k;
        let way = unit(p.edge.curve.tangent(t)) * (b - a).signum();
        (p.edge.curve.point(t), way)
    }

    fn normals(&self, p: &Pick, at: Vec3) -> [Vec3; 2] {
        p.faces.map(|f| self.normal(f, at))
    }

    /// The ways into the two faces, square to the edge.
    fn into(&self, p: &Pick, at: Vec3, way: Vec3) -> [Vec3; 2] {
        let n = self.normals(p, at);
        [0, 1].map(|i| n[i].cross(way) * if p.with[i] { 1.0 } else { -1.0 })
    }

    /// Where the ball beside the point `at` of the edge touches the faces, and its centre.
    fn touch(&self, p: &Pick, at: Vec3, way: Vec3) -> Option<([Vec3; 2], Vec3)> {
        let (n, into) = (self.normals(p, at), self.into(p, at, way));
        let cos = n[0].dot(n[1]);
        if !(-0.985..0.9999).contains(&cos) {
            return None;
        }
        let straight = matches!(p.edge.curve, Curve::Line { .. });
        if straight && p.faces.iter().any(|f| !self.is_flat(*f)) {
            let c = self.between_walls(p, at, way)?;
            let q = p.faces.map(|f| self.foot(f, c));
            let ahead = |i: usize| (q[i] - at).dot(into[i]) > self.tol;
            return (ahead(0) && ahead(1)).then_some((q, c));
        }
        let leg = self.size * ((1.0 - cos) / (1.0 + cos)).sqrt();
        let q = into.map(|d| at + d * leg);
        Some((q, q[0] - n[0] * (p.turn * self.size)))
    }

    /// The edge `i` cut short to `p` at the end that is at `v`; `p` must lie on it.
    fn cut(&mut self, i: usize, v: Vec3, p: Vec3) -> Option<()> {
        let e = &self.all[i];
        let t = e.curve.inverse(p);
        if (e.curve.point(t) - p).length() > self.tol {
            return None;
        }
        let end = usize::from((e.start - v).length() > self.tol);
        let at = self.short.entry(i).or_default();
        at[end].is_none().then(|| at[end] = Some(p))
    }

    /// The ball that stands still in the corner `v` between three faces, all of whose edges are
    /// the picks `here`.
    fn ball(&mut self, v: Vec3, here: &[(usize, usize)]) -> Option<()> {
        let turn = self.picks[here[0].0].turn;
        let r = turn * self.size;
        let flat = |k: usize| matches!(self.picks[k].edge.curve, Curve::Line { .. });
        let mut faces: Vec<usize> = here.iter().flat_map(|k| self.picks[k.0].faces).collect();
        faces.sort_unstable();
        faces.dedup();
        let [f, g, h] = faces[..] else { return None };
        let centre = if [f, g, h].iter().all(|f| self.is_flat(*f)) {
            between(v, [f, g, h].map(|f| self.normal(f, v)), r)?
        } else {
            // over the edge the walls rise in, on a flat face square to it
            here.iter().find_map(|&(k, end)| {
                let p = &self.picks[k];
                let top = *[f, g, h].iter().find(|f| !p.faces.contains(f))?;
                let (way, n) = (self.place(p, end as f64).1, self.normal(top, v));
                let over = self.is_flat(top) && flat(k) && n.cross(way).length() < 1e-9;
                over.then(|| Some(self.touch(p, v, way)?.1 - n * r))?
            })?
        };
        let mut borders = Vec::with_capacity(3);
        for &(k, end) in here {
            let q = self.picks[k].faces.map(|f| self.foot(f, centre));
            let e = Arc::new(arc(centre, q[0], q[1]));
            borders.push(e.clone());
            self.ends[k][end] = Some((q, vec![e]));
        }
        self.balls.push((centre, turn, borders));
        Some(())
    }

    /// Whether the pick `k` is still there with a ball as big as this (see [`shrink`]).
    fn is_there(&self, k: usize) -> bool {
        self.shrunk.as_ref().is_none_or(|s| s.sides[k].there)
    }

    /// Where the ball is too big for some of the edges between corners of three flat faces: the
    /// edges and the balls there are instead, and the places of the corners those stand for.
    /// Nothing where it is not. `None` where it cannot be told.
    fn shrink(&mut self, vertices: &[(Vec3, Vec<(usize, usize)>)]) -> Option<Vec<Vec3>> {
        let mut corners: Vec<shrink::Corner> = Vec::new();
        let no = [None, None];
        let mut ends: Vec<[Option<usize>; 2]> = vec![no; self.picks.len()];
        let mut old = Vec::new();
        for (v, here) in vertices {
            let at = |p: Vec3| (p - *v).length() < self.tol;
            let all = self.all.iter().filter(|e| at(e.start) || at(e.end));
            let mut faces: Vec<usize> = here.iter().flat_map(|k| self.picks[k.0].faces).collect();
            faces.sort_unstable();
            faces.dedup();
            let turn = self.picks[here[0].0].turn;
            let alike = here.iter().all(|k| self.picks[k.0].turn == turn);
            let &[f, g, h] = &faces[..] else { continue };
            if here.len() != 3 || all.count() != 3 || !alike {
                continue;
            }
            if ![f, g, h].iter().all(|f| self.is_flat(*f)) {
                continue;
            }
            for &(k, end) in here {
                ends[k][end] = Some(corners.len());
            }
            let faces = [f, g, h];
            corners.push(shrink::Corner { at: *v, faces });
            old.push(*v);
        }
        let turn = self.picks[0].turn;
        let sides = self.picks.iter().zip(&ends).map(|(p, ends)| shrink::Side {
            faces: p.faces,
            corners: *ends,
            way: unit(p.edge.end - p.edge.start),
            there: true,
        });
        let sides: Vec<shrink::Side> = sides.collect();
        let count = sides.len();
        // (a flat face's normal is the same everywhere)
        let normal = |f: usize| self.normal(f, Vec3::ZERO);
        let shrunk = shrink::shrunk(corners, sides, normal, (self.size, turn));
        let shrunk = shrunk.or_else(|| {
            if trace() {
                eprintln!("fillet net: too large, and what is left cannot be told");
            }
            None
        })?;
        if shrunk.sides.len() == count && shrunk.gone.is_empty() {
            return Some(Vec::new());
        }
        // the new edges, as long as the rounds along them
        let mut new = Vec::new();
        for s in &shrunk.sides[count..] {
            let [f, g] = s.faces;
            let [n, m] = [normal(f), normal(g)];
            // (into each face: away from what the other bounds, or towards it)
            let with = [n.cross(s.way).dot(m), m.cross(s.way).dot(n)].map(|d| d * turn < 0.0);
            let ends = s.corners.map(|c| {
                let c = &shrunk.corners[c?];
                let ball = between(c.at, c.faces.map(normal), turn * self.size)?;
                Some(c.at + s.way * (ball - c.at).dot(s.way))
            });
            let [Some(a), Some(b)] = ends else {
                return None;
            };
            let line = Curve::Line { o: a, dir: b - a };
            new.push(Pick {
                edge: Arc::new(Edge::new(line, a, b, true)),
                faces: s.faces,
                with,
                turn,
            });
        }
        self.picks.extend(new);
        self.ends.resize_with(self.picks.len(), || [None, None]);
        let balls: Vec<(Vec3, Vec<(usize, usize)>)> = (shrunk.corners.iter().enumerate())
            .map(|(c, corner)| {
                let sides = shrunk.sides.iter().enumerate().filter(|(_, s)| s.there);
                let here = sides.flat_map(|(k, s)| {
                    let ends = s.corners.into_iter().enumerate();
                    ends.filter(|(_, x)| *x == Some(c))
                        .map(move |(end, _)| (k, end))
                });
                (corner.at, here.collect())
            })
            .collect();
        self.shrunk = Some(shrunk);
        for (at, here) in balls.iter().filter(|b| !b.1.is_empty()) {
            if here.len() != 3 {
                return None;
            }
            self.ball(*at, here)?;
        }
        Some(old)
    }

    /// The loop of the face `f` that has the pick `first`, along the borders of the picks there
    /// are, from ball to ball.
    fn walk(&self, f: usize, first: usize) -> Option<Vec<(usize, bool)>> {
        let sides = &self.shrunk.as_ref()?.sides;
        let with = |k: usize| {
            let i = self.picks[k].faces.iter().position(|g| *g == f)?;
            Some(self.picks[k].with[i])
        };
        let mut way = vec![(first, with(first)?)];
        loop {
            let &(k, forward) = way.last()?;
            let to = sides[k].corners[usize::from(forward)]?;
            let mut on = (0..sides.len()).filter(|&j| {
                let s = &sides[j];
                j != k && s.there && s.faces.contains(&f) && s.corners.contains(&Some(to))
            });
            let next = on.next()?;
            let forward = with(next)?;
            if on.next().is_some() || sides[next].corners[usize::from(!forward)] != Some(to) {
                return None;
            }
            if next == first {
                return Some(way);
            }
            if way.len() > sides.len() {
                return None;
            }
            way.push((next, forward));
        }
    }

    /// The vertex `v`, where the picks `here` end.
    fn node(&mut self, v: Vec3, here: &[(usize, usize)]) -> Option<()> {
        let at = |e: &Edge| {
            [e.start, e.end]
                .iter()
                .any(|p| (*p - v).length() < self.tol)
        };
        let incident: Vec<usize> = (0..self.all.len()).filter(|&i| at(&self.all[i])).collect();
        let picked = |i: &usize| {
            (here.iter()).any(|&(k, _)| Arc::ptr_eq(&self.picks[k].edge, &self.all[*i]))
        };
        let others: Vec<usize> = incident.iter().copied().filter(|i| !picked(i)).collect();
        if incident.len() != here.len() + others.len() {
            return None;
        }
        let turn = self.picks[here[0].0].turn;
        if here.iter().any(|&(k, _)| self.picks[k].turn != turn) {
            return match (here, &others[..]) {
                (&[a, b, c], []) => self.turn_round(v, [a, b, c]),
                _ => None,
            };
        }
        let r = turn * self.size;
        let flat = |k: usize| matches!(self.picks[k].edge.curve, Curve::Line { .. });
        // the way along a pick's edge at `v`, and that away from it
        let ways = |(k, end): (usize, usize)| {
            let way = self.place(&self.picks[k], end as f64).1;
            (way, if end == 0 { way } else { -way })
        };
        match (here, others.as_slice()) {
            // the ball stands still between three faces
            ([_, _, _], []) => self.ball(v, here)?,
            (&[a, b], more) => {
                let ((wa, da), (wb, db)) = (ways(a), ways(b));
                let shared = |f: &usize| self.picks[b.0].faces.contains(f);
                let i = self.picks[a.0].faces.iter().position(shared)?;
                let one = self.picks[a.0].faces[i];
                let j = self.picks[b.0].faces.iter().position(|f| *f == one)?;
                if (da + db).length() < 1e-6 {
                    // the chain runs on
                    let (qa, c) = self.touch(&self.picks[a.0], v, wa)?;
                    let (qb, d) = self.touch(&self.picks[b.0], v, wb)?;
                    let same = |p: Vec3, q: Vec3| (p - q).length() < self.tol;
                    if !(same(qa[i], qb[j]) && same(qa[1 - i], qb[1 - j]) && same(c, d)) {
                        return None;
                    }
                    let e = Arc::new(arc(c, qa[0], qa[1]));
                    self.ends[a.0][a.1] = Some((qa, vec![e.clone()]));
                    self.ends[b.0][b.1] = Some((qb, vec![e]));
                    match more {
                        [] => {}
                        [g] => self.cut(*g, v, qa[1 - i])?,
                        _ => return None,
                    }
                } else {
                    // a mitre: in the plane of the balls' centre and where both end
                    let [g] = more else { return None };
                    let walls = [self.picks[a.0].faces[1 - i], self.picks[b.0].faces[1 - j]];
                    if walls[0] == walls[1] {
                        return None;
                    }
                    if !(flat(a.0) && flat(b.0))
                        || [one, walls[0], walls[1]].iter().any(|f| !self.is_flat(*f))
                    {
                        return self.curved_mitre(v, [(a, i), (b, j)], walls, *g);
                    }
                    let [m, n] = walls.map(|f| self.normal(f, v));
                    let top = self.normal(one, v);
                    let c = between(v, [top, m, n], r)?;
                    let p = c + top * r;
                    let u = unit(m.cross(n));
                    let on = |n: Vec3, d: Vec3| -> Option<Vec3> {
                        let (q, e) = (c + n * r, d - u * d.dot(u));
                        let s = (v - q).dot(e) / e.dot(e);
                        (e.dot(e) > 1e-9).then(|| q + d * s)
                    };
                    let (q, w) = (on(m, da)?, on(n, db)?);
                    let ends = if (q - w).length() < self.tol {
                        // (both reach the edge between the walls in one place)
                        let cut = (p - c).cross(q - c);
                        let e = self.slanted(c, [p, c + m * r], da, (q, cut), [p, q])?;
                        let e = vec![Arc::new(e)];
                        self.cut(*g, v, q)?;
                        [(q, e.clone()), (q, e)]
                    } else {
                        // the one that turns less ends first, on its wall; the other goes on
                        // over that wall to the edge
                        let swap = top.dot(m) < top.dot(n);
                        let ((m, da), (n, db), wall, w) = match swap {
                            false => ((m, da), (n, db), walls[0], w),
                            true => ((n, db), (m, da), walls[1], q),
                        };
                        let (cut, slope) = (da - db, db.dot(m));
                        if cut.dot(da) < 0.01 || slope.abs() < 0.05 {
                            return None;
                        }
                        let q = c + m * r - da * (m.dot(cut) * r / da.dot(cut));
                        if (q - w).length() < 20.0 * self.tol {
                            return None;
                        }
                        let first = self.slanted(c, [p, c + m * r], da, (c, cut), [p, q])?;
                        let from = q - db * (q - c).dot(db);
                        let rest = self.slanted(c, [from, c + n * r], db, (q, m), [q, w])?;
                        let (first, rest) = (Arc::new(first), Arc::new(rest));
                        self.across.push((wall, v, rest.clone()));
                        self.cut(*g, v, w)?;
                        let (short, long) = ((q, vec![first.clone()]), (w, vec![first, rest]));
                        match swap {
                            false => [short, long],
                            true => [long, short],
                        }
                    };
                    // (from the first of a round's faces to the second)
                    let end = |i: usize, (q, mut e): (Vec3, Vec<Arc<Edge>>)| {
                        if i == 0 {
                            ([p, q], e)
                        } else {
                            e.reverse();
                            ([q, p], e)
                        }
                    };
                    let [x, y] = ends;
                    self.ends[a.0][a.1] = Some(end(i, x));
                    self.ends[b.0][b.1] = Some(end(j, y));
                }
            }
            (&[a], &[g, h]) => {
                let (way, away) = ways(a);
                let (q, c) = self.touch(&self.picks[a.0], v, way)?;
                // the face it runs up to, between the two edges that go on from there
                let of = |i: usize| -> Vec<usize> {
                    faces_of(self.part, &self.all[i])
                        .iter()
                        .map(|f| f.0)
                        .collect()
                };
                let [f0, f1] = self.picks[a.0].faces;
                let (g, h) = if of(g).contains(&f0) { (g, h) } else { (h, g) };
                let (fg, fh) = (of(g), of(h));
                if !(fg.contains(&f0) && fh.contains(&f1)) {
                    return None;
                }
                let cap = *fg
                    .iter()
                    .find(|f| fh.contains(f) && **f != f0 && **f != f1)?;
                let Surface::Plane(at) = &self.part.faces[cap].surface else {
                    return None;
                };
                let n = unit(at.z);
                let (ends, e) = if flat(a.0) {
                    let slope = away.dot(n);
                    if slope.abs() < 0.05 {
                        return None;
                    }
                    let onto = |p: Vec3| p + away * ((v - p).dot(n) / slope);
                    let ends = q.map(onto);
                    (ends, self.slanted(c, q, away, (v, n), ends)?)
                } else {
                    if q.iter()
                        .chain([&c])
                        .any(|p| (*p - v).dot(n).abs() > self.tol)
                    {
                        return None;
                    }
                    (q, arc(c, q[0], q[1]))
                };
                let e = Arc::new(e);
                self.ends[a.0][a.1] = Some((ends, vec![e.clone()]));
                self.cut(g, v, ends[0])?;
                self.cut(h, v, ends[1])?;
                self.across.push((cap, v, e));
            }
            _ => return None,
        }
        Some(())
    }

    /// The corner `v` of three flat faces with one of the picks `here` turning the other way than
    /// the two others and standing square on the face those bound: they run round its round, as
    /// round a pillar, on a piece of a torus.
    fn turn_round(&mut self, v: Vec3, here: [(usize, usize); 3]) -> Option<()> {
        let turn = |k: usize| self.picks[k].turn;
        let sum: f64 = here.iter().map(|k| turn(k.0)).sum();
        let odd = here.iter().position(|k| turn(k.0) * sum < 0.0)?;
        let (post, others) = (here[odd], [here[(odd + 1) % 3], here[(odd + 2) % 3]]);
        let shared = |f: &usize| self.picks[others[1].0].faces.contains(f);
        let foot = *self.picks[others[0].0].faces.iter().find(|f| shared(f))?;
        let sides = self.picks[post.0].faces;
        let flat = |k: usize| matches!(self.picks[k].edge.curve, Curve::Line { .. });
        if sides.contains(&foot)
            || !here.iter().all(|k| flat(k.0))
            || ![foot, sides[0], sides[1]].iter().all(|f| self.is_flat(*f))
        {
            return None;
        }
        let (way, n) = (
            self.place(&self.picks[post.0], post.1 as f64).1,
            self.normal(foot, v),
        );
        if n.cross(way).length() > 1e-9 {
            return None;
        }
        // where the post's round ends: as high over the foot as the others' balls stand
        let own = turn(others[0].0);
        let up = n * (-own * self.size);
        let (q, c) = self.touch(&self.picks[post.0], v, way)?;
        let (q, c) = (q.map(|q| q + up), c + up);
        let e = Arc::new(arc(c, q[0], q[1]));
        self.ends[post.0][post.1] = Some((q, vec![e.clone()]));
        let mut borders = vec![e];
        let mut on_foot = [Vec3::ZERO; 2];
        for (m, &(k, end)) in others.iter().enumerate() {
            let faces = self.picks[k].faces;
            let i = faces.iter().position(|f| *f != foot)?;
            let at = q[sides.iter().position(|f| *f == faces[i])?];
            // (its ball touches the side where the post's does, from the other side of it)
            let ball = at * 2.0 - c;
            on_foot[m] = ball - up;
            let mut to = [on_foot[m]; 2];
            to[i] = at;
            let e = Arc::new(arc(ball, to[0], to[1]));
            borders.push(e.clone());
            self.ends[k][end] = Some((to, vec![e]));
        }
        let round = Arc::new(arc(c - up, on_foot[0], on_foot[1]));
        self.across.push((foot, v, round.clone()));
        let surface = Surface::Torus {
            frame: Frame::new(c, n, on_foot[0] - (c - up)),
            major: 2.0 * self.size,
            minor: self.size,
        };
        self.turns.push((surface, own > 0.0, borders, round));
        Some(())
    }

    /// Two rounds that meet in a mitre at `v`, one of them along an arc or beside a round wall:
    /// `at` are the picks (and which end of theirs it is) with the place of the face they share
    /// among theirs, `walls` their other faces, `g` the edge between those.
    fn curved_mitre(
        &mut self,
        v: Vec3,
        at: [((usize, usize), usize); 2],
        walls: [usize; 2],
        g: usize,
    ) -> Option<()> {
        let tube = |((k, end), i): ((usize, usize), usize)| {
            let p = &self.picks[k];
            let way = self.place(p, end as f64).1;
            let (q, c) = self.touch(p, v, way)?;
            let away = if end == 0 { way } else { -way };
            mitre::Tube::new(c, [q[i], q[1 - i]], away, &p.edge.curve)
        };
        let tubes = [tube(at[0])?, tube(at[1])?];
        // the one that ends first, on its own wall; the other goes on over that wall to the edge
        let (n, met) = [0, 1].into_iter().find_map(|n| {
            let met = mitre::meeting(&tubes[n], &tubes[1 - n], self.tol)?;
            Some((n, met))
        })?;
        let (one, other) = (&tubes[n], &tubes[1 - n]);
        let (p, q) = (met[0], met[met.len() - 1]);
        let wall = self.surface(walls[n]);
        let over = mitre::over(other, wall, q, self.tol)?;
        let w = over[over.len() - 1];
        let curve = |pts: &[Vec3], a: &Surface, b: &Surface| {
            let (curve, (s, t)) = ssi::curve_through(pts, false, a, b, 0.1 * self.tol, self.size);
            Arc::new(Edge::spanning(curve, pts[0], pts[pts.len() - 1], s, t))
        };
        let (a, b) = (one.surface(), other.surface());
        let far = (q - w).length();
        let (mut met, mut rest) = (met, None);
        if far < self.tol {
            // (both reach the edge between the walls in one place)
            let last = met.len() - 1;
            met[last] = w;
        } else if far < 20.0 * self.tol {
            return None;
        } else {
            rest = Some(curve(&over, wall, &b));
        }
        let first = curve(&met, &a, &b);
        self.cut(g, v, w)?;
        let short = (met[met.len() - 1], vec![first.clone()]);
        let mut long = (w, vec![first]);
        if let Some(rest) = rest {
            self.across.push((walls[n], v, rest.clone()));
            long.1.push(rest);
        }
        for (m, (q, mut e)) in [(n, short), (1 - n, long)] {
            let ((k, end), i) = at[m];
            self.ends[k][end] = Some(if i == 0 {
                ([p, q], e)
            } else {
                e.reverse();
                ([q, p], e)
            });
        }
        Some(())
    }

    /// The ball's arc about `c` from `from[0]` to `from[1]`, run along `way` onto the plane
    /// `(o, n)`: an ellipse there, from `to[0]` to `to[1]`.
    fn slanted(
        &self,
        c: Vec3,
        from: [Vec3; 2],
        way: Vec3,
        (o, n): (Vec3, Vec3),
        to: [Vec3; 2],
    ) -> Option<Edge> {
        let n = unit(n);
        if n.cross(way).length() < 1e-9 {
            let by = way * ((o - c).dot(n) / way.dot(n));
            return Some(arc(c + by, to[0], to[1]));
        }
        let ball = arc(c, from[0], from[1]);
        let (a, b) = ball.range();
        let m = 24;
        let mut pts: Vec<Vec3> = (0..=m)
            .map(|k| ball.curve.point(a + (b - a) * k as f64 / m as f64))
            .map(|p| p + way * ((o - p).dot(n) / way.dot(n)))
            .collect();
        (pts[0], pts[m]) = (to[0], to[1]);
        let plane = Surface::Plane(Frame::new(o, n, to[1] - to[0]));
        let pipe = Surface::Cylinder {
            frame: Frame::new(c, way, from[0] - c),
            radius: self.size,
        };
        let (curve, (a, b)) =
            ssi::curve_through(&pts, false, &plane, &pipe, 0.1 * self.tol, self.size);
        Some(Edge::spanning(curve, to[0], to[1], a, b))
    }

    /// The line in which a round touches a face of its own.
    fn border(&self, k: usize, i: usize) -> Option<Border> {
        let p = &self.picks[k];
        let [Some(s), Some(e)] = &self.ends[k] else {
            return None;
        };
        let (a, b) = (s.0[i], e.0[i]);
        match &p.edge.curve {
            Curve::Circle { frame, .. } => {
                let z = unit(frame.z);
                let o = frame.o + z * (a - frame.o).dot(z);
                let radius = (a - o).length();
                // (a corner as round as the ball: it stands still there)
                if radius < self.tol && (b - a).length() < self.tol {
                    return Some(Border::Point);
                }
                let (ta, tb) = p.edge.range();
                let curve = Curve::Circle {
                    frame: Frame { o, ..*frame },
                    radius,
                };
                // (short of the edge's own end where a ball stands in a corner)
                let [sa, sb] =
                    [(a, ta), (b, tb)].map(|(p, t)| unwrap_near(curve.inverse(p), t, TAU));
                let on = (curve.point(sa) - a)
                    .length()
                    .max((curve.point(sb) - b).length());
                let long = (sb - sa) * (tb - ta).signum() * radius > 1e3 * self.tol;
                (radius > 0.01 * self.size && on < self.tol && long)
                    .then(|| Border::Along(Arc::new(Edge::spanning(curve, a, b, sa, sb))))
            }
            _ => {
                let way = p.edge.end - p.edge.start;
                ((b - a).dot(way) > 20.0 * self.tol * way.length()).then(|| {
                    let line = Curve::Line { o: a, dir: b - a };
                    Border::Along(Arc::new(Edge::new(line, a, b, true)))
                })
            }
        }
    }

    /// Whether a straight edge goes on past an end of its own to where it is cut: by what a round
    /// that runs up to a face standing over it takes off, which that face then shows.
    fn goes_on(&self, i: usize) -> bool {
        let e = &self.all[i];
        let line = matches!(e.curve, Curve::Line { .. });
        let own = [e.start, e.end];
        let out = |(p, k): (Option<Vec3>, usize)| {
            p.is_some_and(|p| {
                let past = (p - own[k]).dot(unit(own[k] - own[1 - k]));
                past > self.tol && past < 10.0 * self.size
            })
        };
        let at = self.short.get(&i).copied().unwrap_or_default();
        line && at.into_iter().zip([0, 1]).any(out)
    }

    /// An edge that stays, with its ends cut short.
    fn stays(&self, i: usize) -> Option<Option<Arc<Edge>>> {
        let e = &self.all[i];
        let Some(at) = self.short.get(&i) else {
            return Some(Some(e.clone()));
        };
        let (ta, tb) = e.range();
        let to = |p: Option<Vec3>, t: f64, own: Vec3| match p {
            None => (t, own),
            Some(p) => {
                let s = e.curve.inverse(p);
                (e.curve.period().map_or(s, |per| unwrap_near(s, t, per)), p)
            }
        };
        let ((a, start), (b, end)) = (to(at[0], ta, e.start), to(at[1], tb, e.end));
        let left = (b - a) / (tb - ta);
        if (end - start).length() < 10.0 * self.tol && left.abs() < 0.5 {
            // (nothing, unless a round ends across a face there)
            return self.across.is_empty().then_some(None);
        }
        (left > 0.0 && (left < 1.0 + 1e-9 || self.goes_on(i)))
            .then(|| Some(Arc::new(Edge::spanning(e.curve.clone(), start, end, a, b))))
    }

    /// The round's own surface.
    fn strip(&self, k: usize) -> Option<(Surface, bool)> {
        let p = &self.picks[k];
        let (m, way) = self.place(p, 0.5);
        let (q, c) = self.touch(p, m, way)?;
        let middle = q[0] + q[1] - c * 2.0;
        let surface = match &p.edge.curve {
            Curve::Circle { frame, .. } => {
                let z = unit(frame.z);
                let o = frame.o + z * (c - frame.o).dot(z);
                let major = (c - o).length();
                // (less than the ball's radius: only the outer side of the torus is used)
                if major < self.tol {
                    let (frame, radius) = (Frame::new(c, z.cross(middle), middle), self.size);
                    Surface::Sphere { frame, radius }
                } else if major < 0.01 * self.size {
                    return None;
                } else {
                    Surface::Torus {
                        frame: Frame::new(o, z, o - c),
                        major,
                        minor: self.size,
                    }
                }
            }
            _ => Surface::Cylinder {
                frame: Frame::new(c, way, -middle),
                radius: self.size,
            },
        };
        let (u, v) = surface.inverse(c + unit(middle) * self.size, None);
        let same = surface.normal(u, v).dot(middle) * p.turn > 0.0;
        Some((surface, same))
    }

    /// The part with every round in its place.
    fn build(&self) -> Option<Part> {
        let mut out = self.part.clone();
        let co = |e: &Arc<Edge>, from: Vec3| CoEdge {
            edge: e.clone(),
            forward: (e.start - from).length() <= (e.end - from).length(),
        };
        let mut borders: Vec<[Border; 2]> = Vec::with_capacity(self.picks.len());
        for k in 0..self.picks.len() {
            borders.push(match self.is_there(k) {
                true => [self.border(k, 0)?, self.border(k, 1)?],
                false => [Border::Point, Border::Point],
            });
        }
        let mut stays: HashMap<*const Edge, Option<Arc<Edge>>> = HashMap::new();
        for &i in self.short.keys() {
            stays.insert(Arc::as_ptr(&self.all[i]), self.stays(i)?);
        }
        let gone = self.shrunk.as_ref().map_or(&[][..], |s| &s.gone);
        // (the faces whose loops are others where the ball is too big for some edge)
        let changed = |f: usize| {
            let new = |(k, p): (usize, &Pick)| {
                let given = self.all.iter().any(|e| Arc::ptr_eq(e, &p.edge));
                p.faces.contains(&f) && (!given || !self.is_there(k))
            };
            self.shrunk.is_some() && self.picks.iter().enumerate().any(new)
        };
        for (fi, f) in out.faces.iter_mut().enumerate() {
            if gone.contains(&fi) {
                // (nothing else may have been on it)
                if f.loops.len() != 1 {
                    return None;
                }
                continue;
            }
            for l in &mut f.loops {
                if changed(fi) {
                    let of = |c: &CoEdge| {
                        let own = |p: &Pick| Arc::ptr_eq(&p.edge, &c.edge);
                        self.picks.iter().position(own)
                    };
                    let picks: Vec<Option<usize>> = l.coedges.iter().map(of).collect();
                    let sides = &self.shrunk.as_ref()?.sides;
                    let whole = |k: &Option<usize>| {
                        k.is_some_and(|k| sides[k].corners.iter().all(|c| c.is_some()))
                    };
                    if picks.iter().all(whole) {
                        let first = picks.iter().flatten().find(|k| self.is_there(**k))?;
                        let coedge = |(k, forward): (usize, bool)| {
                            let i = self.picks[k].faces.iter().position(|g| *g == fi)?;
                            match &borders[k][i] {
                                Border::Along(edge) => Some(CoEdge {
                                    edge: edge.clone(),
                                    forward,
                                }),
                                Border::Point => None,
                            }
                        };
                        let walk = self.walk(fi, *first)?.into_iter().map(coedge);
                        l.coedges = walk.collect::<Option<_>>()?;
                        continue;
                    }
                    // (one that is none of balls alone may keep nothing of what changes)
                    let part_of = |k: &Option<usize>| {
                        k.is_some_and(|k| sides[k].corners.iter().any(|c| c.is_some()))
                    };
                    if picks.iter().any(part_of) {
                        return None;
                    }
                }
                let mut new = Vec::with_capacity(l.coedges.len() + 4);
                for c in &l.coedges {
                    let own = self
                        .picks
                        .iter()
                        .position(|p| Arc::ptr_eq(&p.edge, &c.edge));
                    let edge = match own {
                        Some(k) => {
                            let i = self.picks[k].faces.iter().position(|g| *g == fi)?;
                            match &borders[k][i] {
                                Border::Along(e) => e.clone(),
                                // (its neighbours in the loop meet there)
                                Border::Point => continue,
                            }
                        }
                        None => match stays.get(&Arc::as_ptr(&c.edge)) {
                            None => c.edge.clone(),
                            Some(Some(left)) => left.clone(),
                            // (nothing: the edges beside it meet there)
                            Some(None) => continue,
                        },
                    };
                    let end = if c.forward { edge.end } else { edge.start };
                    let was = if c.forward { c.edge.end } else { c.edge.start };
                    new.push(CoEdge {
                        edge,
                        forward: c.forward,
                    });
                    let here = |a: &&(usize, Vec3, Arc<Edge>)| {
                        a.0 == fi && (a.1 - was).length() < self.tol
                    };
                    if let Some((_, _, e)) = self.across.iter().find(here) {
                        new.push(co(e, end));
                    }
                }
                l.coedges = new;
            }
        }
        let mut add = |surface: Surface, same_sense: bool, coedges: Vec<CoEdge>| {
            out.faces.push(Face {
                surface,
                same_sense,
                loops: vec![Loop { coedges }],
            });
        };
        for (k, p) in self.picks.iter().enumerate() {
            if !self.is_there(k) {
                continue;
            }
            let (surface, same) = self.strip(k)?;
            let [Some((s, first)), Some((e, last))] = &self.ends[k] else {
                return None;
            };
            // (each face's border the other way than that face has it)
            let along = |i: usize| match &borders[k][i] {
                Border::Along(edge) => Some(CoEdge {
                    edge: edge.clone(),
                    forward: !p.with[i],
                }),
                Border::Point => None,
            };
            // (an end from the place `from` on)
            let across = |end: &[Arc<Edge>], from: Vec3| -> Vec<CoEdge> {
                let near = |v: Vec3| (v - from).length() < self.tol;
                let turned = !end.first().is_some_and(|e| near(e.start) || near(e.end));
                let mut edges: Vec<Arc<Edge>> = end.to_vec();
                if turned {
                    edges.reverse();
                }
                let mut at = from;
                let next = |e: Arc<Edge>| {
                    let c = co(&e, at);
                    at = if c.forward { e.end } else { e.start };
                    c
                };
                edges.into_iter().map(next).collect()
            };
            let (one, other) = match p.with[0] {
                false => (across(last, e[0]), across(first, s[1])),
                true => (across(first, s[0]), across(last, e[1])),
            };
            let mut coedges: Vec<CoEdge> = along(0).into_iter().collect();
            coedges.extend(one);
            coedges.extend(along(1));
            coedges.extend(other);
            add(surface, same, coedges);
        }
        // the borders of what lies between rounds, in a ring, each the other way than the round
        // beside it has it (and `more`, one that no round has)
        let ring = |borders: &[Arc<Edge>], more: Option<&Arc<Edge>>| -> Option<Vec<CoEdge>> {
            let mut own: Vec<CoEdge> = Vec::with_capacity(4);
            for e in borders {
                let k = self
                    .ends
                    .iter()
                    .position(|ends| ends.iter().flatten().any(|x| Arc::ptr_eq(&x.1[0], e)))?;
                let [Some((s, first)), Some((t, _))] = &self.ends[k] else {
                    return None;
                };
                let p = &self.picks[k];
                let at_first = Arc::ptr_eq(&first[0], e);
                let from = match (p.with[0], at_first) {
                    (false, true) => s[1],
                    (false, false) => t[0],
                    (true, true) => s[0],
                    (true, false) => t[1],
                };
                let beside = co(e, from);
                own.push(CoEdge {
                    forward: !beside.forward,
                    ..beside
                });
            }
            let mut ring = vec![own.remove(0)];
            let mut more = more;
            while !own.is_empty() || more.is_some() {
                let to = walked(&ring[ring.len() - 1]).1;
                let near = |v: Vec3| (v - to).length() < self.tol;
                if let Some(next) = own.iter().position(|c| near(walked(c).0)) {
                    ring.push(own.remove(next));
                } else {
                    let e = more.take().filter(|e| near(e.start) || near(e.end))?;
                    ring.push(co(e, to));
                }
            }
            Some(ring)
        };
        for (surface, same, borders, foot) in &self.turns {
            add(surface.clone(), *same, ring(borders, Some(foot))?);
        }
        for (c, turn, borders) in &self.balls {
            let ring = ring(borders, None)?;
            let middle = ring.iter().fold(Vec3::ZERO, |s, e| s + walked(e).0 - *c);
            let z = (walked(&ring[0]).0 - *c).cross(middle);
            let frame = Frame::new(*c, z, middle);
            let radius = self.size;
            add(Surface::Sphere { frame, radius }, *turn > 0.0, ring);
        }
        if !out.face_colors.is_empty() {
            out.face_colors.resize(out.faces.len(), None);
        }
        let mut gone = gone.to_vec();
        gone.sort_unstable();
        for &f in gone.iter().rev() {
            out.faces.remove(f);
            if !out.face_colors.is_empty() {
                out.face_colors.remove(f);
            }
        }
        out.names.clear();
        Some(out)
    }

    /// Whether the borders on the faces stay clear of what else is on them, and nothing lies in
    /// the strips the rounds take of them.
    fn clear(&self, out: &Part) -> bool {
        let defl = 0.01 * self.size;
        let gone = self.shrunk.as_ref().map_or(&[][..], |s| &s.gone);
        for (fi, f) in self.part.faces.iter().enumerate() {
            if gone.contains(&fi) {
                continue;
            }
            let now = fi - gone.iter().filter(|g| **g < fi).count();
            // (a round wall unrolled)
            let (at, round) = match &f.surface {
                Surface::Plane(at) => (at, None),
                Surface::Cylinder { frame, radius } => (frame, Some(*radius)),
                _ => continue,
            };
            let own: Vec<(usize, usize)> = (0..self.picks.len())
                .filter_map(|k| Some((k, self.picks[k].faces.iter().position(|g| *g == fi)?)))
                .collect();
            let longer = |c: &CoEdge| {
                let given = self.all.iter().position(|e| Arc::ptr_eq(e, &c.edge));
                given.is_some_and(|i| self.goes_on(i))
            };
            if own.is_empty() && !f.loops.iter().flat_map(|l| &l.coedges).any(longer) {
                continue;
            }
            let to = |p: Vec3, near: f64| {
                let q = at.local(p);
                match round {
                    None => [q.x, q.y],
                    Some(r) => [unwrap_near(q.y.atan2(q.x), near / r, TAU) * r, q.z],
                }
            };
            // every edge that stays: no point of it in a strip
            let picked = |e: &Arc<Edge>| self.picks.iter().any(|p| Arc::ptr_eq(&p.edge, e));
            let stay = f
                .loops
                .iter()
                .flat_map(|l| &l.coedges)
                .filter(|c| !picked(&c.edge));
            let ends = |v: Vec3| {
                let at = |p: &Pick| {
                    [p.edge.start, p.edge.end]
                        .iter()
                        .any(|q| (*q - v).length() < self.tol)
                };
                self.picks.iter().any(at)
            };
            for c in stay {
                for p in c.edge.polyline(defl) {
                    for &(k, i) in &own {
                        let pick = &self.picks[k];
                        let t = pick.edge.curve.inverse(p);
                        let (a, b) = pick.edge.range();
                        let t = pick
                            .edge
                            .curve
                            .period()
                            .map_or(t, |per| unwrap_near(t, 0.5 * (a + b), per));
                        let (lo, hi) = (a.min(b), a.max(b));
                        let slack = 1e-6 * (hi - lo);
                        if t < lo + slack || t > hi - slack || ends(p) {
                            continue;
                        }
                        let q = pick.edge.curve.point(t);
                        let way = unit(pick.edge.curve.tangent(t)) * (b - a).signum();
                        let into = self.into(pick, q, way)[i];
                        let Some((on, _)) = self.touch(pick, q, way) else {
                            return false;
                        };
                        let deep = (p - q).length() * (p - q).dot(into).signum();
                        let leg = (on[i] - q).length();
                        // (an edge that leaves the vertex slanted comes out where it is cut)
                        let from = [c.edge.start, c.edge.end].into_iter().any(ends);
                        if deep > self.tol && deep < leg - self.tol && !from {
                            return false;
                        }
                    }
                }
            }
            // the outlines as they are now do not cross each other
            let mut lines: Vec<Vec<[f64; 2]>> = Vec::new();
            for l in &out.faces[now].loops {
                let mut near = 0.0;
                for c in &l.coedges {
                    let mut line = c.edge.polyline(defl);
                    if !c.forward {
                        line.reverse();
                    }
                    let unrolled = line.into_iter().map(|p| {
                        let q = to(p, near);
                        near = q[0];
                        q
                    });
                    lines.push(unrolled.collect());
                }
            }
            for i in 0..lines.len() {
                for j in i + 1..lines.len() {
                    let turns = round.map_or(0..=0, |_| -1..=1);
                    let met = turns.into_iter().any(|k| {
                        let by = k as f64 * TAU * round.unwrap_or(0.0);
                        let moved: Vec<[f64; 2]> =
                            lines[j].iter().map(|q| [q[0] + by, q[1]]).collect();
                        crossing(&lines[i], &moved, self.tol)
                    });
                    if met {
                        return false;
                    }
                }
            }
        }
        true
    }
}

/// Whether two lines of points cross, but at their ends.
pub(super) fn crossing(a: &[[f64; 2]], b: &[[f64; 2]], tol: f64) -> bool {
    let bounds = |l: &[[f64; 2]]| {
        l.iter()
            .fold([f64::MAX, f64::MAX, f64::MIN, f64::MIN], |s, p| {
                [
                    s[0].min(p[0]),
                    s[1].min(p[1]),
                    s[2].max(p[0]),
                    s[3].max(p[1]),
                ]
            })
    };
    let (s, t) = (bounds(a), bounds(b));
    if s[0] > t[2] || t[0] > s[2] || s[1] > t[3] || t[1] > s[3] {
        return false;
    }
    let side = |p: [f64; 2], q: [f64; 2], r: [f64; 2]| {
        let l = (q[0] - p[0]).hypot(q[1] - p[1]).max(1e-300);
        ((q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])) / l
    };
    let apart = |x: f64, y: f64| x > tol && y < -tol || x < -tol && y > tol;
    // (only what lies within the bounds of the other can)
    let within = |e: &&[[f64; 2]], t: [f64; 4]| {
        let e = bounds(e);
        e[0] <= t[2] && t[0] <= e[2] && e[1] <= t[3] && t[1] <= e[3]
    };
    let of_b: Vec<&[[f64; 2]]> = b.windows(2).filter(|f| within(f, s)).collect();
    a.windows(2).filter(|e| within(e, t)).any(|e| {
        of_b.iter().any(|f| {
            apart(side(e[0], e[1], f[0]), side(e[0], e[1], f[1]))
                && apart(side(f[0], f[1], e[0]), side(f[0], f[1], e[1]))
        })
    })
}

/// The edges `picked` of `part` rounded together; `None` where one of them, or a vertex, is of
/// another kind, or the rounds do not fit.
fn together(part: &Part, picked: &[usize], size: f64) -> Option<Part> {
    let mut net = Net {
        part,
        all: part.edges(),
        size,
        tol: 1e-7 * diag_of(part).max(1.0),
        picks: Vec::with_capacity(picked.len()),
        ends: Vec::new(),
        short: HashMap::new(),
        across: Vec::new(),
        balls: Vec::new(),
        turns: Vec::new(),
        shrunk: None,
    };
    for &i in picked {
        let p = net.pick(i)?;
        net.picks.push(p);
        net.ends.push([None, None]);
    }
    let mut vertices: Vec<(Vec3, Vec<(usize, usize)>)> = Vec::new();
    for (k, p) in net.picks.iter().enumerate() {
        for (end, v) in [p.edge.start, p.edge.end].into_iter().enumerate() {
            match vertices
                .iter_mut()
                .find(|(w, _)| (*w - v).length() < net.tol)
            {
                Some((_, here)) => here.push((k, end)),
                None => vertices.push((v, vec![(k, end)])),
            }
        }
    }
    let old = net.shrink(&vertices)?;
    for (v, here) in &vertices {
        if old.contains(v) {
            continue;
        }
        if net.node(*v, here).is_none() {
            if trace() {
                eprintln!("fillet net: {} rounds do not meet at {v:?}", here.len());
            }
            return None;
        }
    }
    let Some(out) = net.build() else {
        if trace() {
            eprintln!("fillet net: {} edges cannot be joined", picked.len());
        }
        return None;
    };
    let given = net.picks[..picked.len()].iter();
    let edges: Vec<Arc<Edge>> = given.map(|p| p.edge.clone()).collect();
    let clear = net.clear(&out);
    let (out, _) = super::used_up::without_used_up(part, out)?;
    let good =
        clear && rim_result_is_sound(&out) && free::cutter_served(part, &out, &edges, size, false);
    if trace() {
        let how = if good {
            "rounded together"
        } else {
            "do not fit"
        };
        eprintln!("fillet net: {} edges {how}", picked.len());
    }
    good.then_some(out)
}

/// `part` and its edges `picked` with the faces and edges made whole there that a boolean has
/// left in pieces (the tops of two united blocks, up to the ends of an edge between them).
pub(super) fn made_whole(part: &Part, picked: &[usize]) -> (Part, Vec<Arc<Edge>>) {
    let all = part.edges();
    let tol = 1e-7 * diag_of(part).max(1.0);
    let edges: Vec<Arc<Edge>> = picked.iter().map(|&i| all[i].clone()).collect();
    let at_an_end = |v: Vec3| {
        let near = |w: Vec3| (w - v).length() < tol;
        edges.iter().any(|e| near(e.start) || near(e.end))
    };
    let ends = all
        .iter()
        .filter(|e| at_an_end(e.start) || at_an_end(e.end));
    let beside: Vec<Arc<Edge>> = ends.cloned().collect();
    let merged = chain::merged_planes(part, &beside);
    chain::joined_stretches(&merged, &edges).unwrap_or((merged, edges))
}

/// The straight edge `i` of `part` rounded alone, where a wall beside it is round.
pub(super) fn beside_round_walls(part: &Part, i: usize, size: f64) -> Option<Part> {
    let edges = part.edges();
    let edge = edges.get(i)?;
    let round = |f: &(usize, bool)| matches!(part.faces[f.0].surface, Surface::Cylinder { .. });
    let known = matches!(edge.curve, Curve::Line { .. }) && faces_of(part, edge).iter().any(round);
    if !known || !(size > 0.0 && size.is_finite()) {
        return None;
    }
    let (whole, edges) = made_whole(part, &[i]);
    let [edge] = &edges[..] else { return None };
    let i = whole.edges().iter().position(|e| Arc::ptr_eq(e, edge))?;
    together(&whole, &[i], size)
}

/// Which of the edges `picks` meet (the same number for each of a group), and which must be
/// rounded before another: the edge that turns the other way than the two it meets in a corner.
/// Where groups wait for each other so (the rim and the floor of a pocket that is an L), those
/// edges are rounded alone and first: the others run on smoothly round them. `None` where more
/// than three meet.
#[allow(clippy::type_complexity)]
fn in_groups(
    part: &Part,
    picks: &[usize],
    all: &[Arc<Edge>],
    tol: f64,
) -> Option<(Vec<usize>, Vec<(usize, usize)>)> {
    // the corners, and the picks (their places in `picks`) that meet in each
    let at = |i: usize, v: Vec3| {
        let ends = [all[i].start, all[i].end];
        ends.iter().any(|w| (*w - v).length() < tol)
    };
    let mut seen: Vec<Vec3> = Vec::new();
    let mut corners: Vec<Vec<usize>> = Vec::new();
    for v in picks.iter().flat_map(|&i| [all[i].start, all[i].end]) {
        if !seen.iter().any(|w| (*w - v).length() < tol) {
            seen.push(v);
            corners.push((0..picks.len()).filter(|&k| at(picks[k], v)).collect());
        }
    }
    // the one of three that turns the other way than the two others
    let odd = |here: &[usize]| -> Option<usize> {
        let out = |k: &usize| super::sticks_out(part, &all[picks[*k]]);
        let turns: Vec<bool> = here.iter().map(out).collect();
        let n = turns.iter().filter(|t| **t).count();
        let at = turns.iter().position(|t| *t == (n == 1))?;
        (here.len() == 3 && n % 3 != 0).then(|| here[at])
    };
    let odds: Vec<Option<usize>> = corners.iter().map(|c| odd(c)).collect();
    let grouped = |first: &[usize]| -> Option<(Vec<usize>, Vec<(usize, usize)>)> {
        let mut group: Vec<usize> = (0..picks.len()).collect();
        let mut before = Vec::new();
        for (here, odd) in corners.iter().zip(&odds) {
            let alone = |k: &usize| *odd == Some(*k) || first.contains(k);
            let (under, over): (Vec<usize>, Vec<usize>) = here.iter().partition(|k| alone(k));
            if here.len() > 3 || under.len() > 1 {
                return None;
            }
            for w in over.windows(2) {
                let (from, to) = (group[w[0]], group[w[1]]);
                for g in &mut group {
                    if *g == from {
                        *g = to;
                    }
                }
            }
            if let ([under], [over, ..]) = (&under[..], &over[..]) {
                before.push((*under, *over));
            }
        }
        Some((group, before))
    };
    let (group, before) = grouped(&[])?;
    // (whether they can be done one group after another)
    let mut left = group.clone();
    loop {
        let waits = |g: &usize| {
            let on =
                |&(under, over): &(usize, usize)| group[over] == *g && left.contains(&group[under]);
            before.iter().any(on)
        };
        let Some(next) = left.iter().copied().find(|g| !waits(g)) else {
            break;
        };
        left.retain(|g| *g != next);
    }
    if left.is_empty() {
        return Some((group, before));
    }
    let first: Vec<usize> = odds.iter().flatten().copied().collect();
    // (or all that meet at once, see [`Net::turn_round`], where those wait for each other too)
    grouped(&first).or_else(|| {
        let mut group: Vec<usize> = (0..picks.len()).collect();
        for here in &corners {
            for w in here.windows(2) {
                let (from, to) = (group[w[0]], group[w[1]]);
                group
                    .iter_mut()
                    .filter(|g| **g == from)
                    .for_each(|g| *g = to);
            }
        }
        corners
            .iter()
            .all(|c| c.len() <= 3)
            .then_some((group, Vec::new()))
    })
}

/// The edges `picked` of `part` rounded by `size`, those that meet at a time together, and those
/// a round of another runs over (the hollow upright edge under a rim) before it. `None` where
/// that cannot be done so.
pub(super) fn rounds(part: &Part, picked: &[usize], size: f64) -> Option<Part> {
    if picked.len() < 2 {
        return None;
    }
    let (whole, edges) = made_whole(part, picked);
    let part = &whole;
    let all = part.edges();
    let place = |e: &Arc<Edge>| all.iter().position(|f| Arc::ptr_eq(e, f));
    let picked: Vec<usize> = edges.iter().map(place).collect::<Option<_>>()?;
    let tol = 1e-7 * diag_of(part).max(1.0);
    // every edge a picked one runs on into
    let mut picks: Vec<usize> = Vec::new();
    for i in picked {
        for k in super::tangent_chain(part, i) {
            if !picks.contains(&k) {
                picks.push(k);
            }
        }
    }
    let (group, before) = in_groups(part, &picks, &all, tol)?;
    let mut left: Vec<usize> = group.clone();
    left.sort_unstable();
    left.dedup();
    let mut out: Option<Part> = None;
    while !left.is_empty() {
        let waits = |g: usize| {
            let on = before.iter().filter(|(_, over)| group[*over] == g);
            on.clone().any(|(under, _)| left.contains(&group[*under]))
        };
        let next = left.iter().copied().find(|&g| !waits(g))?;
        left.retain(|&g| g != next);
        let now = out.as_ref().unwrap_or(part);
        let mut own: Vec<usize> = Vec::new();
        for i in (0..picks.len())
            .filter(|&k| group[k] == next)
            .map(|k| picks[k])
        {
            let i = match &out {
                None => i,
                Some(now) => remains(now, &all[i])?,
            };
            for k in super::tangent_chain(now, i) {
                if !own.contains(&k) && !lies_smooth(now, &now.edges()[k]) {
                    own.push(k);
                }
            }
        }
        out = Some(match together(now, &own, size) {
            Some(p) => p,
            // (one alone, or one chain)
            None => alone(now, &own, size).ok()?,
        });
    }
    out
}

/// The edges `own` rounded the other ways, where they are one edge, one chain or one outline.
fn alone(part: &Part, own: &[usize], size: f64) -> Result<Part, FilletError> {
    let first = *own.first().ok_or(FilletError::NoSuchEdge)?;
    let chain = super::tangent_chain(part, first);
    if own.iter().any(|i| !chain.contains(i)) {
        return chain::outline(part, own, size, false).ok_or(FilletError::Degenerate);
    }
    super::fillet_chain(part, first, size, false)
}
