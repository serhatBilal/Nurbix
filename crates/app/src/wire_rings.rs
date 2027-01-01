//! The outlines a wire can cut out of a solid: closed rings of walls that are made of straight
//! lines rising all the way, found between the heights where the solid's edges end.
//!
//! The solid lies as the machine has it, the wire upright along Z. Where a ring is found, its
//! walls go on in straight lines to the heights the machine is programmed at, below and above
//! the whole work; whether the wire runs into something else on the way there is found by
//! [`crate::wire_job`].

use nurbix_brep::profile::Seg2;
use nurbix_brep::sketch2d::fit_biarcs;
use nurbix_brep::{Curve, Edge, Face, Part, Surface};
use nurbix_mesh::offset2d;
use nurbix_mesh::wire::{lines, Seg, Wall};
use nurbix_nurbs::Vec3;
use std::collections::HashMap;
use std::f64::consts::TAU;
use std::sync::Arc;

/// How far a wall may lie off the straight lines it is cut along (mm).
pub const STRAIGHT: f64 = 0.005;
/// The least a wall rises (the cosine of its lean against the upright): 60 degrees.
const RISES: f64 = 0.5;

/// A ring of walls.
#[derive(Clone, Debug)]
pub struct Ring {
    /// The face of its longest wall.
    pub main: usize,
    /// As the ring goes round, the material on its left.
    pub walls: Vec<Wall>,
    /// The heights its walls were seen at.
    pub from: f64,
    pub to: f64,
    /// An opening in the material.
    pub inside: bool,
}

impl Ring {
    pub fn leans(&self) -> bool {
        self.walls.iter().any(Wall::leans)
    }

    pub fn length(&self) -> f64 {
        self.walls.iter().map(|w| w.low.length()).sum()
    }
}

fn flat(p: Vec3) -> [f64; 2] {
    [p.x, p.y]
}

/// What the finder knows of an edge.
struct Line<'a> {
    edge: &'a Edge,
    /// Parameters along it and the heights there.
    t: Vec<f64>,
    z: Vec<f64>,
    /// The way a straight edge goes.
    straight: Option<Vec3>,
}

impl<'a> Line<'a> {
    fn of(edge: &'a Edge) -> Line<'a> {
        let (ta, tb) = edge.range();
        let straight = matches!(edge.curve, Curve::Line { .. });
        let n = if straight { 1 } else { 48 };
        let t: Vec<f64> = (0..=n)
            .map(|k| ta + (tb - ta) * k as f64 / n as f64)
            .collect();
        let at = |k: usize| match k {
            0 => edge.start,
            k if k == n => edge.end,
            k => edge.curve.point(t[k]),
        };
        let p: Vec<Vec3> = (0..=n).map(at).collect();
        // (a spline may be a straight line too)
        let d = edge.end - edge.start;
        let l = d.length();
        let straight = (l > 1e-9).then(|| d / l).filter(|d| {
            straight
                || p.iter().all(|q| {
                    let v = *q - edge.start;
                    (v - *d * v.dot(*d)).length() < 1e-4
                })
        });
        Line {
            edge,
            z: p.iter().map(|p| p.z).collect(),
            t,
            straight,
        }
    }

    /// Where it goes through the height `h`, and which way it goes there.
    fn through(&self, h: f64) -> Vec<(Vec3, Vec3)> {
        let mut out = Vec::new();
        for k in 1..self.t.len() {
            let (a, b) = (self.z[k - 1] - h, self.z[k] - h);
            if (a < 0.0) == (b < 0.0) {
                continue;
            }
            if let (Some(d), 2) = (self.straight, self.t.len()) {
                let t = a / (a - b);
                out.push((self.edge.start + (self.edge.end - self.edge.start) * t, d));
                continue;
            }
            let (mut lo, mut hi) = (self.t[k - 1], self.t[k]);
            for _ in 0..60 {
                let m = 0.5 * (lo + hi);
                if (self.edge.curve.point(m).z < h) == (a < 0.0) {
                    lo = m;
                } else {
                    hi = m;
                }
            }
            let t = 0.5 * (lo + hi);
            let way = self.edge.curve.tangent(t);
            let way = if self.edge.same_sense() {
                way
            } else {
                way * -1.0
            };
            let l = way.length();
            if l > 0.0 {
                out.push((self.edge.curve.point(t), way / l));
            }
        }
        out
    }
}

/// An edge's place in memory, and which of its crossings with the height.
type Key = (usize, usize);

/// A wall's shape between two edges.
enum Kind {
    /// A plane.
    Flat { n: Vec3 },
    /// A cylinder or cone round an upright axis, its radius at both heights.
    Round { c: [f64; 2], ccw: bool, r: [f64; 2] },
    /// Places along it, and the straight line through each.
    Free(Vec<(Vec3, Vec3)>),
}

/// A stretch of a ring at one height: a face from one edge to the next.
struct Bit {
    face: usize,
    ends: Option<(Key, Key)>,
    a: Vec3,
    b: Vec3,
    upright: bool,
    kind: Kind,
}

impl Bit {
    /// The straight line of the wall itself at its beginning or its end (none: a plane has
    /// them every way).
    fn line(&self, end: bool) -> Option<Vec3> {
        if self.upright {
            return Some(Vec3::new(0.0, 0.0, 1.0));
        }
        match &self.kind {
            Kind::Flat { .. } => None,
            Kind::Round { c, r, .. } => {
                let p = if end { self.b } else { self.a };
                let v = Vec3::new(p.x - c[0], p.y - c[1], 0.0);
                let l = v.length();
                // (`r` is given one apart in height)
                let d = v / l * (r[1] - r[0]) + Vec3::new(0.0, 0.0, 1.0);
                Some(d / d.length())
            }
            Kind::Free(s) => match end {
                true => s.last().map(|s| s.1),
                false => s.first().map(|s| s.1),
            },
        }
    }
}

/// The part's outward direction at a place of a face.
fn outward(f: &Face, p: Vec3, hint: Option<(f64, f64)>) -> (Vec3, (f64, f64)) {
    let (u, v) = f.surface.inverse_beside(p, hint, 1e-3);
    let n = f.surface.normal(u, v);
    (if f.same_sense { n } else { n * -1.0 }, (u, v))
}

/// The way along a wall with the material on the left, its outward direction being `n`.
fn along(n: Vec3) -> Option<Vec3> {
    let l = n.x.hypot(n.y);
    (l >= RISES).then(|| Vec3::new(-n.y / l, n.x / l, 0.0))
}

/// The axis of a cylinder or cone that stands upright over `tall`: its middle, and its radius
/// at a height and how much that grows with the height.
fn upright_axis(s: &Surface, tall: f64) -> Option<([f64; 2], f64, f64)> {
    let (frame, radius, slope) = match s {
        Surface::Cylinder { frame, radius } => (frame, *radius, 0.0),
        Surface::Cone {
            frame,
            radius,
            semi_angle,
        } => (frame, *radius, semi_angle.tan()),
        _ => return None,
    };
    let z = frame.z;
    if z.x.hypot(z.y) * tall > 1e-4 || z.z.abs() < 0.5 {
        return None;
    }
    // (the radius at Z 0)
    let grows = slope * z.z.signum();
    Some(([frame.o.x, frame.o.y], radius - frame.o.z * grows, grows))
}

struct Finder<'a> {
    part: &'a Part,
    z: [f64; 2],
    tol: f64,
    lines: HashMap<usize, Line<'a>>,
}

fn key(e: &Arc<Edge>) -> usize {
    Arc::as_ptr(e) as usize
}

impl Finder<'_> {
    /// The rings at the height `h`, seen from `from` to `to`, and why others are none.
    fn level(&self, h: f64, (from, to): (f64, f64)) -> (Vec<Ring>, Vec<String>) {
        let mut wrong = Vec::new();
        let mut bits: Vec<Bit> = Vec::new();
        for k in 0..self.part.faces.len() {
            match self.bits(k, h, (from, to)) {
                Ok(b) => bits.extend(b),
                Err(Some(e)) => wrong.push(e),
                Err(None) => {}
            }
        }
        let mut begins: HashMap<Key, usize> = HashMap::new();
        for (i, b) in bits.iter().enumerate() {
            if let Some((a, _)) = b.ends {
                begins.insert(a, i);
            }
        }
        let mut seen = vec![false; bits.len()];
        let mut out = Vec::new();
        for first in 0..bits.len() {
            let (mut ring, mut at) = (Vec::new(), first);
            let closed = loop {
                if std::mem::replace(&mut seen[at], true) {
                    break ring.first() == Some(&at);
                }
                ring.push(at);
                match bits[at].ends {
                    None => break true,
                    Some((_, b)) => match begins.get(&b) {
                        Some(&next) => at = next,
                        None => break false,
                    },
                }
            };
            if !closed || ring.is_empty() {
                continue;
            }
            let ring: Vec<&Bit> = ring.iter().map(|i| &bits[*i]).collect();
            match self.ring(&ring, h) {
                Ok(r) => out.push(Ring { from, to, ..r }),
                Err(e) => wrong.push(e),
            }
        }
        (out, wrong)
    }

    /// The stretches of a face at the height `h`; an error without words: it is no wall.
    fn bits(&self, k: usize, h: f64, span: (f64, f64)) -> Result<Vec<Bit>, Option<String>> {
        let f = &self.part.faces[k];
        let (mut starts, mut ends) = (Vec::new(), Vec::new());
        let (mut low, mut high) = (f64::MAX, f64::MIN);
        for ce in f.loops.iter().flat_map(|l| &l.coedges) {
            let Some(l) = self.lines.get(&key(&ce.edge)) else {
                continue;
            };
            for z in &l.z {
                (low, high) = (low.min(*z), high.max(*z));
            }
            for (i, (p, d)) in l.through(h).into_iter().enumerate() {
                let d = if ce.forward { d } else { d * -1.0 };
                let (n, _) = outward(f, p, None);
                let t = along(n).ok_or(None)?;
                // the face lies to the left of its edges
                let s = n.cross(d).dot(t);
                if s.abs() < 1e-6 {
                    return Err(None);
                }
                let node = ((key(&ce.edge), i), p, t);
                if s > 0.0 {
                    starts.push(node);
                } else {
                    ends.push(node);
                }
            }
        }
        let tall = self.z[1] - self.z[0];
        let axis = upright_axis(&f.surface, tall);
        if starts.is_empty() && ends.is_empty() {
            // all the way round, with no edge to cross
            if !(low < h && h < high) {
                return Ok(Vec::new());
            }
            return match axis {
                Some((c, r, grows)) => {
                    let p = Vec3::new(c[0] + r + grows * h, c[1], h);
                    let (n, _) = outward(f, p, None);
                    let t = along(n).ok_or(None)?;
                    Ok(vec![Bit {
                        face: k,
                        ends: None,
                        a: p,
                        b: p,
                        upright: grows == 0.0,
                        kind: Kind::Round {
                            c,
                            ccw: t.y > 0.0,
                            r: [r, r + grows],
                        },
                    }])
                }
                None => Ok(self.round(k, h, span)?.into_iter().collect()),
            };
        }
        if starts.len() != ends.len() {
            return Err(None);
        }
        let mut out = Vec::new();
        for (from, p, t) in &starts {
            let bit = match (&f.surface, axis) {
                (Surface::Plane(frame), _) => {
                    let n = if f.same_sense {
                        frame.z
                    } else {
                        frame.z * -1.0
                    };
                    let far = |e: &&(Key, Vec3, Vec3)| (e.1 - *p).dot(*t);
                    let end = (ends.iter())
                        .filter(|e| far(e) > 1e-9)
                        .min_by(|a, b| far(a).total_cmp(&far(b)));
                    let (to, q, _) = end.ok_or(None)?;
                    Bit {
                        face: k,
                        ends: Some((*from, *to)),
                        a: *p,
                        b: *q,
                        upright: n.z.abs() * tall < 1e-4,
                        kind: Kind::Flat { n },
                    }
                }
                (_, Some((c, r, grows))) => {
                    let v = Vec3::new(p.x - c[0], p.y - c[1], 0.0);
                    let ccw = v.x * t.y - v.y * t.x > 0.0;
                    let turn = |e: &&(Key, Vec3, Vec3)| {
                        let w = Vec3::new(e.1.x - c[0], e.1.y - c[1], 0.0);
                        let a = (v.x * w.y - v.y * w.x).atan2(v.dot(w));
                        let a = if ccw { a } else { -a };
                        if a > 1e-9 {
                            a
                        } else {
                            a + TAU
                        }
                    };
                    let end = ends.iter().min_by(|a, b| turn(a).total_cmp(&turn(b)));
                    let (to, q, _) = end.ok_or(None)?;
                    Bit {
                        face: k,
                        ends: Some((*from, *to)),
                        a: *p,
                        b: *q,
                        upright: grows == 0.0,
                        kind: Kind::Round {
                            c,
                            ccw,
                            r: [r, r + grows],
                        },
                    }
                }
                _ => {
                    let stops: Vec<Vec3> = ends.iter().map(|e| e.1).collect();
                    let (way, at) = self.follow(k, *p, &stops, span)?;
                    Bit {
                        face: k,
                        ends: Some((*from, ends[at].0)),
                        a: *p,
                        b: ends[at].1,
                        upright: way.iter().all(|s| s.1.x.hypot(s.1.y) * tall < 1e-4),
                        kind: Kind::Free(way),
                    }
                }
            };
            out.push(bit);
        }
        Ok(out)
    }

    /// A surface that closes on itself, all the way round at the height `h`.
    fn round(&self, k: usize, h: f64, span: (f64, f64)) -> Result<Option<Bit>, Option<String>> {
        let f = &self.part.faces[k];
        // from an edge up or down the face
        let edges = f.loops.iter().flat_map(|l| &l.coedges);
        let Some(mut p) = edges.map(|c| c.edge.start).next() else {
            return Ok(None);
        };
        let mut hint = None;
        for _ in 0..400 {
            let (n, uv) = outward(f, p, hint);
            hint = Some(uv);
            let g = Vec3::new(0.0, 0.0, 1.0) - n * n.z;
            if g.length() < RISES {
                return Err(None);
            }
            let left = h - p.z;
            if left.abs() < 1e-9 {
                break;
            }
            let step = left.clamp(-1.0, 1.0);
            let (u, v) = f.surface.inverse_beside(p + g * (step / g.z), hint, 1.0);
            p = f.surface.point(u, v);
        }
        if (p.z - h).abs() > 1e-6 {
            return Err(None);
        }
        let (way, _) = self.follow(k, p, &[p], span)?;
        let tall = self.z[1] - self.z[0];
        Ok(Some(Bit {
            face: k,
            ends: None,
            a: p,
            b: p,
            upright: way.iter().all(|s| s.1.x.hypot(s.1.y) * tall < 1e-4),
            kind: Kind::Free(way),
        }))
    }

    /// Along a wall of any shape from `p` to the first of `stops` it comes to, at the height of
    /// both: places on the way with the straight lines of the wall through them.
    #[allow(clippy::type_complexity)]
    fn follow(
        &self,
        k: usize,
        p: Vec3,
        stops: &[Vec3],
        (from, to): (f64, f64),
    ) -> Result<(Vec<(Vec3, Vec3)>, usize), Option<String>> {
        let f = &self.part.faces[k];
        if matches!(
            f.surface,
            Surface::Sphere { .. } | Surface::Torus { .. } | Surface::Mesh(_)
        ) {
            return Err(None);
        }
        let h = p.z;
        let tall = self.z[1] - self.z[0];
        let mut out: Vec<(Vec3, Vec3)> = Vec::new();
        let (mut at, mut hint, mut gone) = (p, None, 0.0);
        let mut last: Option<Vec3> = None;
        let begins = (stops.iter()).any(|s| (*s - p).length() < 1e-9);
        for _ in 0..20_000 {
            let (n, uv) = outward(f, at, hint);
            hint = Some(uv);
            let t = along(n).ok_or(None)?;
            let d = self.straight(f, at, uv, (n, t), last);
            let d =
                d.ok_or_else(|| Some("a wall is not made of straight lines going up".to_string()))?;
            // how far the wall is off the line, between the heights where it is seen
            for i in 0..=4 {
                let z = from + (to - from) * (0.02 + 0.96 * f64::from(i) / 4.0);
                let q = at + d * ((z - h) / d.z);
                let (u, v) = f.surface.inverse_beside(q, hint, 0.1);
                let off = (f.surface.point(u, v) - q).length();
                if off > STRAIGHT {
                    return Err(Some(format!(
                        "a wall is not made of straight lines: {off:.2} mm off"
                    )));
                }
            }
            last = Some(d);
            out.push((at, d));
            // as far as an arc may stray from its chord, above and below the wall too
            let bent = f.surface.normal_curvature(uv.0, uv.1, t).abs();
            let most = (0.05 * tall.max(gone)).clamp(0.05, 1.0);
            let step = (0.5 * (8.0 * self.tol / bent.max(1e-9)).sqrt()).clamp(0.02, most);
            // (the stop that lies ahead within the step)
            let near = (0..stops.len())
                .filter(|i| out.len() > 2 || !begins || (stops[*i] - p).length() > 1e-9)
                .filter(|i| {
                    let v = stops[*i] - at;
                    v.length() <= 1.5 * step && v.dot(t) > -1e-9
                })
                .min_by(|a, b| {
                    let far = |i: &usize| (stops[*i] - at).length();
                    far(a).total_cmp(&far(b))
                });
            if let Some(i) = near {
                let q = stops[i];
                if (q - at).length() > 1e-9 {
                    let (n, uv) = outward(f, q, hint);
                    let t = along(n).ok_or(None)?;
                    let d = self.straight(f, q, uv, (n, t), last).or(last);
                    out.push((q, d.ok_or(None)?));
                }
                return Ok((out, i));
            }
            let mut q = at + t * step;
            for _ in 0..4 {
                let (u, v) = f.surface.inverse_beside(q, hint, 1.0);
                hint = Some((u, v));
                q = f.surface.point(u, v);
                let n = f.surface.normal(u, v);
                let g = Vec3::new(0.0, 0.0, 1.0) - n * n.z;
                if g.z < 1e-3 {
                    return Err(None);
                }
                if (q.z - h).abs() < 1e-10 {
                    break;
                }
                q += g * ((h - q.z) / g.z);
            }
            let went = (q - at).length();
            if went <= 1e-6 || went.is_nan() {
                return Err(None);
            }
            gone += went;
            at = q;
        }
        Err(None)
    }

    /// The way of the straight line that lies in the surface at `p` and rises: where it bends
    /// neither way. Of two the one nearer to `last`, or the steeper one.
    fn straight(
        &self,
        f: &Face,
        p: Vec3,
        (u, v): (f64, f64),
        (n, t): (Vec3, Vec3),
        last: Option<Vec3>,
    ) -> Option<Vec3> {
        let s = &f.surface;
        let up = Vec3::new(0.0, 0.0, 1.0) - n * n.z;
        let g = up / up.length();
        // (an extrusion says it itself)
        if let Surface::Extrusion { dir, .. } = s {
            return (dir.z.abs() >= RISES).then(|| *dir * dir.z.signum());
        }
        let bend = |d: Vec3| s.normal_curvature(u, v, d);
        let (a, c) = (bend(t), bend(g));
        let b = bend((t + g) / 2f64.sqrt()) - 0.5 * (a + c);
        let size = a.abs().max(b.abs()).max(c.abs());
        let d = |m: f64| {
            let d = g + t * m;
            d / d.length()
        };
        let pick = |m: [f64; 2]| {
            let (x, y) = (d(m[0]), d(m[1]));
            match last {
                Some(l) if y.dot(l) > x.dot(l) => y,
                None if y.z > x.z => y,
                _ => x,
            }
        };
        let of = if size < 1e-7 {
            // (flat here: as its neighbours have it)
            last.unwrap_or(g)
        } else if a.abs() < 1e-6 * size {
            if b.abs() < 1e-6 * size {
                // it bends only going up
                return None;
            }
            d(-c / (2.0 * b))
        } else {
            let q = b * b - a * c;
            if q < -1e-4 * size * size {
                return None;
            }
            let r = if q < 1e-7 * size * size {
                0.0
            } else {
                q.sqrt()
            };
            pick([(-b - r) / a, (-b + r) / a])
        };
        let _ = p;
        (of.z >= RISES).then_some(of)
    }

    /// The straight line the wire stands in where one wall goes over into the next.
    fn corner(&self, a: &Bit, b: &Bit) -> Result<Vec3, String> {
        let up = Vec3::new(0.0, 0.0, 1.0);
        if a.upright && b.upright {
            return Ok(up);
        }
        let tall = self.z[1] - self.z[0];
        let curve = || {
            format!(
                "two leaning walls meet in a curve at X {:.2}, Y {:.2}: no straight wire fits there",
                a.b.x, a.b.y
            )
        };
        let apart = |d: Vec3, e: Vec3| (d / d.z - e / e.z).length() * tall;
        let plane = |x: &Bit| match &x.kind {
            Kind::Flat { n } => Some(*n),
            _ => None,
        };
        // (the line of a plane that stands upright is any other too)
        let own = |x: &Bit, end: bool| match plane(x) {
            Some(_) => None,
            None => x.line(end),
        };
        match (own(a, true), own(b, false)) {
            (Some(d), Some(e)) => match apart(d, e) < 2.0 * STRAIGHT {
                true => Ok((d + e) / (d + e).length()),
                false => Err(curve()),
            },
            (Some(d), None) | (None, Some(d)) => {
                let n = plane(a).or(plane(b)).unwrap_or(up);
                match (d / d.z).dot(n).abs() * tall < 2.0 * STRAIGHT {
                    true => Ok(d),
                    false => Err(curve()),
                }
            }
            (None, None) => {
                let (m, n) = (plane(a).unwrap_or(up), plane(b).unwrap_or(up));
                let d = m.cross(n);
                // (a wall of two pieces: straight up its slope)
                let d = match d.length() > 1e-6 {
                    true => d,
                    false => up - m * m.z,
                };
                let d = d * (d.z.signum() / d.length());
                match d.z > 0.1 {
                    true => Ok(d),
                    false => Err(curve()),
                }
            }
        }
    }

    /// The walls of a closed ring, at the heights of the program.
    fn ring(&self, bits: &[&Bit], h: f64) -> Result<Ring, String> {
        let n = bits.len();
        let [z0, z1] = self.z;
        let at = |p: Vec3, d: Vec3, z: f64| flat(p + d * ((z - h) / d.z));
        let mut corners = Vec::with_capacity(n);
        for i in 0..n {
            let (a, b) = (bits[(i + n - 1) % n], bits[i]);
            let whole = b.ends.is_none();
            corners.push(match whole {
                true => b.line(false).unwrap_or(Vec3::new(0.0, 0.0, 1.0)),
                false => self.corner(a, b)?,
            });
        }
        let mut walls: Vec<Wall> = Vec::new();
        let mut main = (0, 0.0);
        for (i, b) in bits.iter().enumerate() {
            let (d, e) = (corners[i], corners[(i + 1) % n]);
            let ends = |z: f64| (at(b.a, d, z), at(b.b, e, z));
            let long = match &b.kind {
                Kind::Flat { .. } => {
                    let way = flat(b.b - b.a);
                    let side = |z: f64| {
                        let (a, b) = ends(z);
                        let along = (b[0] - a[0]) * way[0] + (b[1] - a[1]) * way[1];
                        (along > -1e-6).then_some(Seg::Line { a, b })
                    };
                    let past = || {
                        "walls that lean towards each other meet before they are through the work"
                            .to_string()
                    };
                    walls.push(Wall {
                        low: side(z0).ok_or_else(past)?,
                        high: side(z1).ok_or_else(past)?,
                    });
                    (b.b - b.a).length()
                }
                Kind::Round { c, ccw, r } => {
                    let arc = |z: f64| {
                        let r = r[0] + (r[1] - r[0]) * z;
                        let (a, b) = ends(z);
                        let on = |p: [f64; 2]| {
                            let v = [p[0] - c[0], p[1] - c[1]];
                            let l = v[0].hypot(v[1]).max(1e-12);
                            [c[0] + v[0] * r / l, c[1] + v[1] * r / l]
                        };
                        (r > 1e-3).then(|| Seg::Arc {
                            a: on(a),
                            b: on(b),
                            c: *c,
                            ccw: *ccw,
                        })
                    };
                    let tip = || "a cone comes to its tip within the work".to_string();
                    let w = Wall {
                        low: arc(z0).ok_or_else(tip)?,
                        high: arc(z1).ok_or_else(tip)?,
                    };
                    walls.push(w);
                    arc(h).ok_or_else(tip)?.length()
                }
                Kind::Free(way) => {
                    let long = way.windows(2).map(|w| (w[1].0 - w[0].0).length()).sum();
                    if b.upright {
                        self.arcs(b.face, way, &mut walls);
                    } else {
                        let mut low: Vec<[f64; 2]> = Vec::new();
                        let mut high = Vec::new();
                        for (p, s) in way {
                            low.push(at(*p, *s, z0));
                            high.push(at(*p, *s, z1));
                        }
                        let last = way.len() - 1;
                        if b.ends.is_some() {
                            (low[0], high[0]) = (at(b.a, d, z0), at(b.a, d, z1));
                            (low[last], high[last]) = (at(b.b, e, z0), at(b.b, e, z1));
                        }
                        if let Some(w) = self.cone(&low, &high) {
                            walls.push(w);
                            low.clear();
                        }
                        for w in fewer(&low, &high, self.tol).windows(2) {
                            let line = |p: &[[f64; 2]]| Seg::Line {
                                a: p[w[0]],
                                b: p[w[1]],
                            };
                            walls.push(Wall {
                                low: line(&low),
                                high: line(&high),
                            });
                        }
                    }
                    long
                }
            };
            if long > main.1 {
                main = (b.face, long);
            }
        }
        // (ends that are one place exactly)
        for i in 0..walls.len() {
            let to = (
                walls[(i + 1) % walls.len()].low.a(),
                walls[(i + 1) % walls.len()].high.a(),
            );
            set_end(&mut walls[i].low, to.0);
            set_end(&mut walls[i].high, to.1);
        }
        let l = lines(&walls, 0.01);
        let area = offset2d::area(&l[0]) + offset2d::area(&l[1]);
        if area.abs() < 1e-4 {
            return Err("an outline has no room inside".into());
        }
        Ok(Ring {
            main: main.0,
            walls,
            from: h,
            to: h,
            inside: area < 0.0,
        })
    }

    /// A wall whose places lie on two arcs round one upright axis, gone along in step.
    fn cone(&self, low: &[[f64; 2]], high: &[[f64; 2]]) -> Option<Wall> {
        let n = low.len();
        if n < 5 {
            return None;
        }
        let arc = |l: &[[f64; 2]]| {
            let (a, b, c) = (l[0], l[n / 3], l[2 * n / 3]);
            let (b, d) = ([b[0] - a[0], b[1] - a[1]], [c[0] - a[0], c[1] - a[1]]);
            let k = 2.0 * (b[0] * d[1] - b[1] * d[0]);
            if k.abs() < 1e-9 {
                return None;
            }
            let (bb, dd) = (b[0] * b[0] + b[1] * b[1], d[0] * d[0] + d[1] * d[1]);
            let u = [(d[1] * bb - b[1] * dd) / k, (b[0] * dd - d[0] * bb) / k];
            let (c, r) = ([a[0] + u[0], a[1] + u[1]], u[0].hypot(u[1]));
            let on = |p: &[f64; 2]| ((p[0] - c[0]).hypot(p[1] - c[1]) - r).abs() < self.tol;
            (r < 1e4 && l.iter().all(on)).then_some((
                Seg::Arc {
                    a,
                    b: l[n - 1],
                    c,
                    ccw: k > 0.0,
                },
                c,
            ))
        };
        let ((a, c), (b, d)) = (arc(low)?, arc(high)?);
        let step = |k: usize| {
            let t = |l: &[[f64; 2]], c: [f64; 2]| (l[k][1] - c[1]).atan2(l[k][0] - c[0]);
            let off = (t(low, c) - t(high, d)).rem_euclid(TAU);
            off.min(TAU - off)
        };
        let one = (c[0] - d[0]).hypot(c[1] - d[1]) < self.tol;
        (one && (0..n).all(|k| step(k) < 1e-3)).then_some(Wall { low: a, high: b })
    }

    /// Arcs along places of an upright wall, each going over smoothly into the next.
    fn arcs(&self, face: usize, way: &[(Vec3, Vec3)], walls: &mut Vec<Wall>) {
        let f = &self.part.faces[face];
        let ways: Vec<[f64; 2]> = (way.iter())
            .map(|(p, _)| flat(along(outward(f, *p, None).0).unwrap_or(Vec3::new(1.0, 0.0, 0.0))))
            .collect();
        let last = way.len() - 1;
        let eval = |t: f64| {
            let k = t.round().clamp(0.0, last as f64) as usize;
            (flat(way[k].0), ways[k])
        };
        // (halved between places that are there)
        let mut at = 0;
        while at < last {
            let mut n = (last - at).next_power_of_two();
            while at + n > last {
                n /= 2;
            }
            let mut segs = Vec::new();
            fit_biarcs(
                &eval,
                at as f64,
                (at + n) as f64,
                0.5 * self.tol,
                0,
                &mut segs,
            );
            for s in segs {
                let s = match s {
                    Seg2::Line { a, b } => Seg::Line { a, b },
                    Seg2::Arc { center, r, a0, a1 } => {
                        let on = |t: f64| [center[0] + r * t.cos(), center[1] + r * t.sin()];
                        // (a circle as wide as the work many times over is a line)
                        if r > 1e5 {
                            Seg::Line {
                                a: on(a0),
                                b: on(a1),
                            }
                        } else {
                            Seg::Arc {
                                a: on(a0),
                                b: on(a1),
                                c: center,
                                ccw: a1 > a0,
                            }
                        }
                    }
                };
                if s.length() > 1e-7 {
                    walls.push(Wall::upright(s));
                }
            }
            at += n;
        }
    }
}

fn set_end(s: &mut Seg, to: [f64; 2]) {
    match s {
        Seg::Line { b, .. } | Seg::Arc { b, .. } => *b = to,
    }
}

/// As few of the places of two lines gone along together as keep both within `tol`.
fn fewer(low: &[[f64; 2]], high: &[[f64; 2]], tol: f64) -> Vec<usize> {
    let off = |l: &[[f64; 2]], a: usize, b: usize, k: usize, t: f64| {
        let p = [
            l[a][0] + (l[b][0] - l[a][0]) * t,
            l[a][1] + (l[b][1] - l[a][1]) * t,
        ];
        (p[0] - l[k][0]).hypot(p[1] - l[k][1])
    };
    let share = |l: &[[f64; 2]], a: usize, b: usize, k: usize| {
        let d = [l[b][0] - l[a][0], l[b][1] - l[a][1]];
        let dd = d[0] * d[0] + d[1] * d[1];
        (dd > 1e-18)
            .then(|| ((l[k][0] - l[a][0]) * d[0] + (l[k][1] - l[a][1]) * d[1]) / dd)
            .map(|t| t.clamp(0.0, 1.0))
    };
    let mut keep = vec![0];
    let mut a = 0;
    while a + 1 < low.len() {
        let good = |b: usize| {
            (a + 1..b).all(|k| {
                // (the same share of the way below and above: the wire goes there in step)
                let t = share(low, a, b, k).or(share(high, a, b, k)).unwrap_or(0.0);
                let u = share(high, a, b, k).unwrap_or(t);
                let t = 0.5 * (t + u);
                off(low, a, b, k, t).max(off(high, a, b, k, t)) <= tol
            })
        };
        let mut b = a + 1;
        while b + 1 < low.len() && good(b + 1) {
            b += 1;
        }
        keep.push(b);
        a = b;
    }
    keep
}

/// Whether two rings are one (a wall of several faces one over the other).
fn same(a: &Ring, b: &Ring) -> bool {
    if a.inside != b.inside || (a.length() - b.length()).abs() > 0.01 * (1.0 + 0.01 * a.length()) {
        return false;
    }
    let (p, q) = (lines(&a.walls, 1e-3), lines(&b.walls, 1e-3));
    let on = |p: &[Vec<[f64; 2]>; 2], q: &[Vec<[f64; 2]>; 2]| {
        (0..2).all(|k| {
            let q = std::slice::from_ref(&q[k]);
            p[k].iter().all(|v| offset2d::distance(q, *v) < 0.005)
        })
    };
    on(&p, &q) && on(&q, &p)
}

/// The rings of walls of `part` (the wire along Z), carried on to the heights `z`, curves that
/// no arc is within `tol` of in short straight moves. And why walls that look like some are
/// none, if none was found.
pub fn rings(part: &Part, z: [f64; 2], tol: f64) -> (Vec<Ring>, Vec<String>) {
    use rayon::prelude::*;
    let mut all = HashMap::new();
    for ce in (part.faces.iter()).flat_map(|f| f.loops.iter().flat_map(|l| &l.coedges)) {
        all.entry(key(&ce.edge))
            .or_insert_with(|| Line::of(&ce.edge));
    }
    // every height where something may change
    let mut heights: Vec<f64> = Vec::new();
    for l in all.values() {
        let n = l.z.len();
        for k in 0..n {
            let turns = k == 0
                || k + 1 == n
                || (l.z[k] - l.z[k - 1]).signum() != (l.z[k + 1] - l.z[k]).signum();
            if turns {
                heights.push(l.z[k]);
            }
        }
    }
    heights.sort_by(f64::total_cmp);
    let mut gaps: Vec<(f64, f64)> = heights
        .windows(2)
        .map(|w| (w[0], w[1]))
        .filter(|(a, b)| b - a > 1e-3)
        .collect();
    gaps.sort_by(|a, b| (b.1 - b.0).total_cmp(&(a.1 - a.0)));
    gaps.truncate(64);
    gaps.sort_by(|a, b| a.0.total_cmp(&b.0));
    let finder = Finder {
        part,
        z,
        tol,
        lines: all,
    };
    // (off the middle: many a part has something just there)
    let found: Vec<_> = (gaps.par_iter())
        .map(|(a, b)| finder.level(a + (b - a) * 0.4837, (*a, *b)))
        .collect();
    let (mut out, mut wrong): (Vec<Ring>, Vec<String>) = (Vec::new(), Vec::new());
    for (rings, why) in found {
        for r in rings {
            match out.iter_mut().find(|o| same(o, &r)) {
                Some(o) => (o.from, o.to) = (o.from.min(r.from), o.to.max(r.to)),
                None => out.push(r),
            }
        }
        for w in why {
            if !wrong.contains(&w) {
                wrong.push(w);
            }
        }
    }
    (out, wrong)
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use nurbix_brep::primitives::box_part;
    use nurbix_brep::profile::{circle_loop, extrude, Loop2, Profile};
    use nurbix_brep::{boolean, loft, Frame, Xform};
    use nurbix_mesh::csg::BoolOp;

    pub(crate) fn at(part: &Part, x: f64, y: f64, z: f64) -> Part {
        part.transformed(&Xform {
            t: Vec3::new(x, y, z),
            ..Xform::IDENTITY
        })
    }

    fn high(z: f64) -> Frame {
        Frame::new(
            Vec3::new(0.0, 0.0, z),
            Vec3::new(0.0, 0.0, 1.0),
            Vec3::new(1.0, 0.0, 0.0),
        )
    }

    fn area(r: &Ring) -> [f64; 2] {
        let l = lines(&r.walls, 1e-4);
        [offset2d::area(&l[0]), offset2d::area(&l[1])]
    }

    fn of(part: &Part, z: [f64; 2]) -> Vec<Ring> {
        let (r, why) = rings(part, z, 0.002);
        assert!(why.len() < 9, "{why:?}");
        for r in &r {
            println!(
                "{} {} walls, {:?}, {:.3}..{:.3}",
                if r.inside { "opening" } else { "outside" },
                r.walls.len(),
                area(r),
                r.from,
                r.to
            );
        }
        r
    }

    #[test]
    fn a_plate_with_its_openings() {
        let p = Profile::rounded_rectangle(60.0, 40.0, 5.0)
            .with_circular_hole([5.0, 0.0], 6.0)
            .with_hole(Loop2 {
                segs: Profile::slot(20.0, 8.0).outer.segs,
            });
        let p = Profile {
            holes: vec![circle_loop([12.0, 5.0], 6.0, false)],
            ..p
        };
        let part = extrude(&p, &Frame::world(), 20.0).unwrap();
        let r = of(&part, [0.0, 20.0]);
        assert_eq!(r.len(), 2);
        let (hole, out) = match r[0].inside {
            true => (&r[0], &r[1]),
            false => (&r[1], &r[0]),
        };
        let pi = std::f64::consts::PI;
        assert!(hole.inside && !out.inside && !out.leans());
        assert!((area(hole)[0] + pi * 36.0).abs() < 0.05, "{:?}", area(hole));
        let round = 60.0 * 40.0 - (4.0 - pi) * 25.0;
        assert!((area(out)[1] - round).abs() < 0.05, "{:?}", area(out));
        assert_eq!(out.walls.len(), 8);
    }

    /// A block with a square opening: upright for 5 mm from the top, two degrees wider below.
    pub(crate) fn die() -> Part {
        let block = at(&box_part(50.0, 50.0, 25.0), -25.0, -25.0, 0.0);
        let more = 20.0 * 2f64.to_radians().tan();
        let low = Profile::rounded_rectangle(20.0 + 2.0 * more, 20.0 + 2.0 * more, 3.0 + more);
        let top = Profile::rounded_rectangle(20.0, 20.0, 3.0);
        let shifted = |p: f64, z: f64| Frame {
            o: Vec3::new(-p, -p, z),
            ..high(z)
        };
        let relief = loft(&low, &shifted(10.0 + more, 0.0), &top, &shifted(10.0, 20.0)).unwrap();
        let land = extrude(&top, &shifted(10.0, 20.0), 5.0).unwrap();
        let die = boolean(&block, &relief, BoolOp::Subtract).unwrap();
        boolean(&die, &land, BoolOp::Subtract).unwrap()
    }

    #[test]
    fn a_die_whose_walls_lean_under_its_land() {
        let die = die();
        let r = of(&die, [0.0, 25.0]);
        let open: Vec<&Ring> = r.iter().filter(|r| r.inside).collect();
        assert_eq!((r.len(), open.len()), (3, 2));
        let lean = open.iter().find(|r| r.leans()).unwrap();
        let land = open.iter().find(|r| !r.leans()).unwrap();
        assert!((land.from - 20.0).abs() < 1e-6 && (land.to - 25.0).abs() < 1e-6);
        // its corners are cones: arcs below and above
        assert_eq!(lean.walls.len(), 8);
        // the relief goes on as straight through the land
        let want = 20.0 - 10.0 * 2f64.to_radians().tan();
        let top = &lines(&lean.walls, 1e-4)[1];
        let wide = 2.0 * top.iter().map(|p| p[0]).fold(0.0, f64::max);
        assert!((wide - want).abs() < 1e-3, "{wide} {want}");
    }

    /// A block with a slot across its top: the outside below it is whole.
    pub(crate) fn slotted() -> Part {
        let part = box_part(40.0, 30.0, 20.0);
        let slot = at(&box_part(8.0, 50.0, 20.0), 16.0, -10.0, 12.0);
        boolean(&part, &slot, BoolOp::Subtract).unwrap()
    }

    #[test]
    fn walls_over_half_the_height_are_seen_where_they_are() {
        let part = slotted();
        let r = of(&part, [0.0, 20.0]);
        assert_eq!(r.len(), 3);
        let whole = r.iter().find(|r| r.from < 1.0).unwrap();
        assert!((area(whole)[0] - 1200.0).abs() < 1e-6 && whole.to < 12.1);
        assert!(r.iter().filter(|r| r.from > 11.0).count() == 2);
    }

    #[test]
    fn a_square_below_and_a_circle_above() {
        let quarter = |a0: f64| {
            let t = a0.to_radians();
            Seg2::Arc {
                center: [0.0, 0.0],
                r: 10.0,
                a0: t,
                a1: t + 0.25 * TAU,
            }
        };
        let round = Profile {
            outer: Loop2 {
                segs: (0..4)
                    .map(|k| quarter(-135.0 + 90.0 * f64::from(k)))
                    .collect(),
            },
            holes: Vec::new(),
        };
        let c = [[-10.0, -10.0], [10.0, -10.0], [10.0, 10.0], [-10.0, 10.0]];
        let square = Profile {
            outer: Loop2 {
                segs: (0..4)
                    .map(|k| Seg2::Line {
                        a: c[k],
                        b: c[(k + 1) % 4],
                    })
                    .collect(),
            },
            holes: Vec::new(),
        };
        let of_two =
            |p: &Profile, z: f64| nurbix_brep::sections::Section::of_profile(p, &high(z)).unwrap();
        let how = nurbix_brep::sections::LoftHow {
            ruled: true,
            ..Default::default()
        };
        let part = nurbix_brep::sections::loft_sections(
            &[of_two(&square, 0.0), of_two(&round, 30.0)],
            &how,
            &[],
        )
        .unwrap();
        let r = of(&part, [0.0, 30.0]);
        assert_eq!(r.len(), 1);
        let a = area(&r[0]);
        assert!((a[0] - 400.0).abs() < 0.1, "{a:?}");
        assert!((a[1] - std::f64::consts::PI * 100.0).abs() < 0.3, "{a:?}");
    }
}
