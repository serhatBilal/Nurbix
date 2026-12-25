//! Edges between flat faces (and arcs between a flat face and a round wall square to it) rounded
//! together, as many as are picked: the B-Rep edited at once, with no boolean. What a round ends
//! in is told by the vertex there: the ball stands still where three rounds meet, a chain runs on
//! smoothly, two rounds meet in a mitre, one alone ends in the face it runs up to.

use super::{
    chain, diag_of, faces_of, free, lies_smooth, remains, rim_result_is_sound, trace, FilletError,
};
use crate::geom::{unwrap_near, Curve, Frame, Surface};
use crate::ssi;
use crate::topo::{CoEdge, Edge, Face, Loop, Part};
use nurbix_nurbs::Vec3;
use std::collections::HashMap;
use std::sync::Arc;

fn unit(v: Vec3) -> Vec3 {
    v * (1.0 / v.length().max(1e-300))
}

/// An edge to be rounded.
struct Pick {
    edge: Arc<Edge>,
    faces: [usize; 2],
    /// Whether each face's loop runs along the edge.
    with: [bool; 2],
    /// 1 where material is taken away, -1 where it is filled in.
    turn: f64,
}

/// A round's end: where it touches its two faces, and the edge across from the one to the other.
type End = ([Vec3; 2], Arc<Edge>);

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

impl Net<'_> {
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
        let surface = |f: usize| &self.part.faces[f].surface;
        let known = match (&edge.curve, surface(f), surface(g)) {
            (Curve::Line { .. }, Surface::Plane(_), Surface::Plane(_)) => true,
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
            return None;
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
            ([a, b, c], []) if [a, b, c].iter().all(|k| flat(k.0)) => {
                let mut faces: Vec<usize> =
                    here.iter().flat_map(|k| self.picks[k.0].faces).collect();
                faces.sort_unstable();
                faces.dedup();
                let [f, g, h] = faces[..] else { return None };
                let centre = between(v, [f, g, h].map(|f| self.normal(f, v)), r)?;
                let mut borders = Vec::with_capacity(3);
                for &(k, end) in here {
                    let q = self.picks[k].faces.map(|f| centre + self.normal(f, v) * r);
                    let e = Arc::new(arc(centre, q[0], q[1]));
                    borders.push(e.clone());
                    self.ends[k][end] = Some((q, e));
                }
                self.balls.push((centre, turn, borders));
            }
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
                    self.ends[a.0][a.1] = Some((qa, e.clone()));
                    self.ends[b.0][b.1] = Some((qb, e));
                    match more {
                        [] => {}
                        [g] => self.cut(*g, v, qa[1 - i])?,
                        _ => return None,
                    }
                } else {
                    // a mitre: in the plane of the balls' centre and where both end
                    let [g] = more else { return None };
                    if !(flat(a.0) && flat(b.0)) {
                        return None;
                    }
                    let walls = [self.picks[a.0].faces[1 - i], self.picks[b.0].faces[1 - j]];
                    if walls[0] == walls[1] {
                        return None;
                    }
                    let [m, n] = walls.map(|f| self.normal(f, v));
                    let top = self.normal(one, v);
                    let c = between(v, [top, m, n], r)?;
                    let p = c + top * r;
                    // (both reach the edge between the walls in one place)
                    let u = unit(m.cross(n));
                    let on = |n: Vec3, d: Vec3| -> Option<Vec3> {
                        let (q, e) = (c + n * r, d - u * d.dot(u));
                        let s = (v - q).dot(e) / e.dot(e);
                        (e.dot(e) > 1e-9).then(|| q + d * s)
                    };
                    let (q, w) = (on(m, da)?, on(n, db)?);
                    if (q - w).length() > self.tol {
                        return None;
                    }
                    let cut = (p - c).cross(q - c);
                    let e = Arc::new(self.slanted(c, [p, c + m * r], da, (q, cut), [p, q])?);
                    let order = |i: usize| if i == 0 { [p, q] } else { [q, p] };
                    self.ends[a.0][a.1] = Some((order(i), e.clone()));
                    self.ends[b.0][b.1] = Some((order(j), e));
                    self.cut(*g, v, q)?;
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
                self.ends[a.0][a.1] = Some((ends, e.clone()));
                self.cut(g, v, ends[0])?;
                self.cut(h, v, ends[1])?;
                self.across.push((cap, v, e));
            }
            _ => return None,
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
    fn border(&self, k: usize, i: usize) -> Option<Edge> {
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
                let (ta, tb) = p.edge.range();
                let curve = Curve::Circle {
                    frame: Frame { o, ..*frame },
                    radius,
                };
                let on = (curve.point(ta) - a)
                    .length()
                    .max((curve.point(tb) - b).length());
                (radius > 0.01 * self.size && on < self.tol)
                    .then(|| Edge::spanning(curve, a, b, ta, tb))
            }
            _ => {
                let way = p.edge.end - p.edge.start;
                ((b - a).dot(way) > 1e3 * self.tol * way.length())
                    .then(|| Edge::new(Curve::Line { o: a, dir: b - a }, a, b, true))
            }
        }
    }

    /// An edge that stays, with its ends cut short.
    fn stays(&self, i: usize) -> Option<Arc<Edge>> {
        let e = &self.all[i];
        let Some(at) = self.short.get(&i) else {
            return Some(e.clone());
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
        let long = (end - start).length() > 10.0 * self.tol;
        (left > 0.0 && left < 1.0 + 1e-9 && long)
            .then(|| Arc::new(Edge::spanning(e.curve.clone(), start, end, a, b)))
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
                if major < 1.001 * self.size {
                    return None;
                }
                Surface::Torus {
                    frame: Frame::new(o, z, o - c),
                    major,
                    minor: self.size,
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
        let mut borders: Vec<[Arc<Edge>; 2]> = Vec::with_capacity(self.picks.len());
        for k in 0..self.picks.len() {
            borders.push([Arc::new(self.border(k, 0)?), Arc::new(self.border(k, 1)?)]);
        }
        let mut stays: HashMap<*const Edge, Arc<Edge>> = HashMap::new();
        for &i in self.short.keys() {
            stays.insert(Arc::as_ptr(&self.all[i]), self.stays(i)?);
        }
        for (fi, f) in out.faces.iter_mut().enumerate() {
            for l in &mut f.loops {
                let mut new = Vec::with_capacity(l.coedges.len() + 4);
                for c in &l.coedges {
                    let own = self
                        .picks
                        .iter()
                        .position(|p| Arc::ptr_eq(&p.edge, &c.edge));
                    let edge = match own {
                        Some(k) => {
                            let i = self.picks[k].faces.iter().position(|g| *g == fi)?;
                            borders[k][i].clone()
                        }
                        None => (stays.get(&Arc::as_ptr(&c.edge)))
                            .unwrap_or(&c.edge)
                            .clone(),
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
            let (surface, same) = self.strip(k)?;
            let [Some((s, first)), Some((e, last))] = &self.ends[k] else {
                return None;
            };
            // (the first face's border the other way than that face has it)
            let there = CoEdge {
                edge: borders[k][0].clone(),
                forward: !p.with[0],
            };
            let back = CoEdge {
                edge: borders[k][1].clone(),
                forward: !p.with[1],
            };
            let coedges = match p.with[0] {
                false => vec![there, co(last, e[0]), back, co(first, s[1])],
                true => vec![there, co(first, s[0]), back, co(last, e[1])],
            };
            add(surface, same, coedges);
        }
        for (c, turn, borders) in &self.balls {
            // (each border the other way than the round beside it has it)
            let mut own: Vec<CoEdge> = Vec::with_capacity(3);
            for e in borders {
                let k = self
                    .ends
                    .iter()
                    .position(|ends| ends.iter().flatten().any(|x| Arc::ptr_eq(&x.1, e)))?;
                let [Some((s, first)), Some((t, _))] = &self.ends[k] else {
                    return None;
                };
                let p = &self.picks[k];
                let at_first = Arc::ptr_eq(first, e);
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
            // in a ring
            let ends = |c: &CoEdge| match c.forward {
                true => (c.edge.start, c.edge.end),
                false => (c.edge.end, c.edge.start),
            };
            let mut ring = vec![own.remove(0)];
            while !own.is_empty() {
                let to = ends(&ring[ring.len() - 1]).1;
                let next = own
                    .iter()
                    .position(|c| (ends(c).0 - to).length() < self.tol)?;
                ring.push(own.remove(next));
            }
            let middle = ring.iter().fold(Vec3::ZERO, |s, e| s + ends(e).0 - *c);
            let z = (ends(&ring[0]).0 - *c).cross(middle);
            let frame = Frame::new(*c, z, middle);
            let radius = self.size;
            add(Surface::Sphere { frame, radius }, *turn > 0.0, ring);
        }
        if !out.face_colors.is_empty() {
            out.face_colors.resize(out.faces.len(), None);
        }
        out.names.clear();
        Some(out)
    }

    /// Whether the borders on flat faces stay clear of what else is on them, and nothing lies in
    /// the strips the rounds take of them.
    fn clear(&self, out: &Part) -> bool {
        let defl = 0.01 * self.size;
        for (fi, f) in self.part.faces.iter().enumerate() {
            let Surface::Plane(at) = &f.surface else {
                continue;
            };
            let own: Vec<(usize, usize)> = (0..self.picks.len())
                .filter_map(|k| Some((k, self.picks[k].faces.iter().position(|g| *g == fi)?)))
                .collect();
            if own.is_empty() {
                continue;
            }
            let to = |p: Vec3| {
                let q = at.local(p);
                [q.x, q.y]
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
                        let (deep, leg) = ((p - q).dot(into), (on[i] - q).length());
                        // (an edge that leaves the vertex slanted comes out where it is cut)
                        let from = [c.edge.start, c.edge.end].into_iter().any(ends);
                        if deep > self.tol && deep < leg - self.tol && !from {
                            return false;
                        }
                    }
                }
            }
            // the outlines as they are now do not cross each other
            let lines: Vec<Vec<[f64; 2]>> = (out.faces[fi].loops.iter().flat_map(|l| &l.coedges))
                .map(|c| c.edge.polyline(defl).into_iter().map(to).collect())
                .collect();
            for i in 0..lines.len() {
                for j in i + 1..lines.len() {
                    if crossing(&lines[i], &lines[j], self.tol) {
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
    a.windows(2).any(|e| {
        b.windows(2).any(|f| {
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
    for (v, here) in &vertices {
        if net.node(*v, here).is_none() {
            if trace() {
                eprintln!("fillet net: {} rounds do not meet at {v:?}", here.len());
            }
            return None;
        }
    }
    let out = net.build()?;
    let edges: Vec<Arc<Edge>> = net.picks.iter().map(|p| p.edge.clone()).collect();
    let good = net.clear(&out)
        && rim_result_is_sound(&out)
        && free::cutter_served(part, &out, &edges, size, false);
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

/// The edges `picked` of `part` rounded by `size`, those that meet at a time together, and those
/// a round of another runs over (the hollow upright edge under a rim) before it. `None` where
/// that cannot be done so.
pub(super) fn rounds(part: &Part, picked: &[usize], size: f64) -> Option<Part> {
    if picked.len() < 2 {
        return None;
    }
    // (faces and edges a boolean has left in pieces made whole)
    let all = part.edges();
    let edges: Vec<Arc<Edge>> = picked.iter().map(|&i| all[i].clone()).collect();
    let merged = chain::merged_planes(part, &edges);
    let (merged, edges) = chain::joined_stretches(&merged, &edges).unwrap_or((merged, edges));
    let part = &merged;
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
    // which of them meet, and which must be there before another
    let mut group: Vec<usize> = (0..picks.len()).collect();
    let mut before: Vec<(usize, usize)> = Vec::new();
    let mut seen: Vec<Vec3> = Vec::new();
    for v in picks.iter().flat_map(|&i| [all[i].start, all[i].end]) {
        if seen.iter().any(|w| (*w - v).length() < tol) {
            continue;
        }
        seen.push(v);
        let at = |i: usize| {
            [all[i].start, all[i].end]
                .iter()
                .any(|w| (*w - v).length() < tol)
        };
        let here: Vec<usize> = (0..picks.len()).filter(|&k| at(picks[k])).collect();
        let out = |k: usize| super::sticks_out(part, &all[picks[k]]);
        let mut join = |a: usize, b: usize| {
            let (from, to) = (group[a], group[b]);
            for g in &mut group {
                if *g == from {
                    *g = to;
                }
            }
        };
        match here[..] {
            [_] => {}
            [a, b] => join(a, b),
            [a, b, c] => {
                let turns = [a, b, c].map(out);
                match turns.iter().filter(|t| **t).count() {
                    0 | 3 => {
                        join(a, b);
                        join(b, c);
                    }
                    n => {
                        let odd = turns.iter().position(|t| *t == (n == 1))?;
                        let odd = [a, b, c][odd];
                        let rest: Vec<usize> = here.iter().copied().filter(|k| *k != odd).collect();
                        join(rest[0], rest[1]);
                        before.push((odd, rest[0]));
                    }
                }
            }
            _ => return None,
        }
    }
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
