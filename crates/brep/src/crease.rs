//! Rounds that bend more tightly in their middle than a wall is thick, though not at their borders
//! (one with continuous curvature a little larger than the wall): their moved surface turns back
//! there and crosses itself, and the cavity has an edge where it does. Such a face is taken as two,
//! cut along its middle, whose moved surfaces cross like those of faces that meet at an angle.

use crate::geom::{Curve, Frame, Surface};
use crate::sew::pieces;
use crate::topo::{CoEdge, Edge, Face, Loop, Part};
use nurbix_nurbs::ops::sub_curve;
use nurbix_nurbs::Vec3;
use std::collections::HashMap;
use std::sync::Arc;

/// How far the moved surface goes on where the face's own goes on by one, at the least for it to
/// count as going on.
const ON: f64 = 0.03;

/// A swept face as its section runs: along it, and across.
struct Swept<'a> {
    face: &'a Face,
    /// Whether the section runs in `u` (an extrusion) or in `v` (a surface of revolution).
    in_u: bool,
    curve: &'a Curve,
    /// Where the face lies: along the section, and across.
    along: [f64; 2],
    across: [f64; 2],
}

impl<'a> Swept<'a> {
    fn of(face: &'a Face) -> Option<Self> {
        let (in_u, curve) = match &face.surface {
            Surface::Extrusion { curve, .. } => (true, &**curve),
            Surface::Revolution { curve, .. } => (false, &**curve),
            _ => return None,
        };
        if !matches!(curve, Curve::Nurbs(_)) || face.loops.len() != 1 {
            return None;
        }
        let mut swept = Swept {
            face,
            in_u,
            curve,
            along: [f64::MAX, f64::MIN],
            across: [f64::MAX, f64::MIN],
        };
        let (mut along, mut across) = (swept.along, swept.across);
        let mut hint = None;
        for p in face.loops[0].polyline(1e-2) {
            let (x, y) = swept.place(p, hint);
            hint = Some((x, y));
            along = [along[0].min(x), along[1].max(x)];
            across = [across[0].min(y), across[1].max(y)];
        }
        (swept.along, swept.across) = (along, across);
        (along[1] > along[0] && across[1] > across[0]).then_some(swept)
    }

    /// Where `p` lies: how far along the section, and across.
    fn place(&self, p: Vec3, hint: Option<(f64, f64)>) -> (f64, f64) {
        let turned = |(a, b): (f64, f64)| if self.in_u { (a, b) } else { (b, a) };
        turned(self.face.surface.inverse(p, hint.map(turned)))
    }

    fn point(&self, x: f64, y: f64) -> Vec3 {
        let (u, v) = if self.in_u { (x, y) } else { (y, x) };
        self.face.surface.point(u, v)
    }

    /// The middle section's point at `x`, moved in by `t`.
    fn moved(&self, x: f64, t: f64) -> Vec3 {
        let y = 0.5 * (self.across[0] + self.across[1]);
        let (u, v) = if self.in_u { (x, y) } else { (y, x) };
        let sense = if self.face.same_sense { 1.0 } else { -1.0 };
        self.face.surface.point(u, v) - self.face.surface.normal(u, v) * (sense * t)
    }

    /// How far the moved section goes on at `x` where the face's own does by one.
    fn goes_on(&self, x: f64, t: f64) -> f64 {
        let h = 1e-4 * (self.along[1] - self.along[0]);
        let (a, b) = ((x - h).max(self.along[0]), (x + h).min(self.along[1]));
        let own = self.moved(b, 0.0) - self.moved(a, 0.0);
        (self.moved(b, t) - self.moved(a, t)).dot(own) / own.dot(own).max(1e-300)
    }

    /// Where the moved section has turned back, if it does so in the middle alone and what goes on
    /// at either border crosses.
    fn turns_at(&self, t: f64) -> Option<f64> {
        const STEPS: usize = 64;
        let [lo, hi] = self.along;
        let at = |k: usize| lo + (hi - lo) * (k as f64 + 0.5) / STEPS as f64;
        let back: Vec<usize> = (0..STEPS)
            .filter(|k| self.goes_on(at(*k), t) < ON)
            .collect();
        let (first, last) = (*back.first()?, *back.last()?);
        if first == 0 || last + 1 == STEPS || last - first + 1 != back.len() {
            return None;
        }
        let edge = |mut on: f64, mut back: f64| {
            for _ in 0..50 {
                let mid = 0.5 * (on + back);
                if self.goes_on(mid, t) < ON {
                    back = mid;
                } else {
                    on = mid;
                }
            }
            on
        };
        let ends = [edge(at(first - 1), at(first)), edge(at(last + 1), at(last))];
        // the two that go on, in the section's plane
        let leg = |from: f64, to: f64| -> Vec<Vec3> {
            let point = |k: usize| self.moved(from + (to - from) * k as f64 / 48.0, t);
            (0..=48).map(point).collect()
        };
        let legs = [leg(lo, ends[0]), leg(ends[1], hi)];
        let o = self.moved(lo, 0.0);
        let x = self.moved(lo, 1.0) - o;
        let y = self.moved(lo + 1e-3 * (hi - lo), 0.0) - o;
        let y = y - x * y.dot(x);
        let y = y * (1.0 / y.length().max(1e-300));
        let flat = |p: &Vec3| [(*p - o).dot(x), (*p - o).dot(y)];
        let crossed = legs[0].windows(2).any(|a| {
            let mut other = legs[1].windows(2);
            other.any(|b| cross([flat(&a[0]), flat(&a[1])], [flat(&b[0]), flat(&b[1])]))
        });
        crossed.then_some(0.5 * (ends[0] + ends[1]))
    }

    /// The edge along the face at `x`, from one of its places across to another.
    fn line(&self, x: f64, from: (f64, Vec3), to: (f64, Vec3)) -> Edge {
        match &self.face.surface {
            Surface::Revolution { origin, axis, .. } => {
                let p = self.point(x, 0.0);
                let o = *origin + *axis * (p - *origin).dot(*axis);
                let radius = (p - o).length();
                let frame = Frame::new(o, *axis, p - o);
                Edge::spanning(Curve::Circle { frame, radius }, from.1, to.1, from.0, to.0)
            }
            _ => {
                let long = (to.1 - from.1).length();
                let line = Curve::Line {
                    o: from.1,
                    dir: (to.1 - from.1) * (1.0 / long),
                };
                Edge::spanning(line, from.1, to.1, 0.0, long)
            }
        }
    }

    /// The face's surface with its section over a part of it alone.
    fn part(&self, from: f64, to: f64) -> Option<Surface> {
        let Curve::Nurbs(n) = self.curve else {
            return None;
        };
        let curve = Arc::new(Curve::Nurbs(Arc::new(sub_curve(n, from, to))));
        Some(match &self.face.surface {
            Surface::Extrusion { dir, .. } => Surface::Extrusion { curve, dir: *dir },
            Surface::Revolution { origin, axis, .. } => Surface::Revolution {
                curve,
                origin: *origin,
                axis: *axis,
            },
            _ => return None,
        })
    }
}

/// An edge, and where on it something is cut: the curve's parameters with their points.
type Cut = (Arc<Edge>, Vec<(f64, Vec3)>);

/// Whether two segments of the plane cross.
fn cross(a: [[f64; 2]; 2], b: [[f64; 2]; 2]) -> bool {
    let side = |[o, p]: [[f64; 2]; 2], q: [f64; 2]| {
        (p[0] - o[0]) * (q[1] - o[1]) - (p[1] - o[1]) * (q[0] - o[0])
    };
    (side(a, b[0]) > 0.0) != (side(a, b[1]) > 0.0) && (side(b, a[0]) > 0.0) != (side(b, a[1]) > 0.0)
}

/// `part` with every such face in two, for walls `t` thick; the second ones come last. Not those
/// of `open`.
pub(crate) fn creased(part: &mut Part, t: f64, open: &[usize]) {
    let size = part.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
    let tiny = 1e-7 * size;
    // where each is cut, and the places on its border there
    let mut cuts: HashMap<*const Edge, Cut> = HashMap::new();
    let mut found: Vec<(usize, f64, [Vec3; 2])> = Vec::new();
    for (fi, f) in part.faces.iter().enumerate() {
        let swept = (!open.contains(&fi)).then(|| Swept::of(f)).flatten();
        let Some((swept, at)) = swept.and_then(|s| s.turns_at(t).map(|x| (s, x))) else {
            continue;
        };
        let mut on: Vec<(Arc<Edge>, f64, Vec3)> = Vec::new();
        for c in &f.loops[0].coedges {
            let (ta, tb) = c.edge.range();
            let place = |s: f64| ta + (tb - ta) * s;
            let off = |s: f64| swept.place(c.edge.curve.point(place(s)), None).0 - at;
            let steps: Vec<f64> = (0..=16).map(|k| k as f64 / 16.0).collect();
            for w in steps.windows(2) {
                let (mut lo, mut hi) = (w[0], w[1]);
                let below = off(lo) < 0.0;
                if below == (off(hi) < 0.0) {
                    continue;
                }
                for _ in 0..60 {
                    let mid = 0.5 * (lo + hi);
                    if (off(mid) < 0.0) == below {
                        lo = mid;
                    } else {
                        hi = mid;
                    }
                }
                let s = place(0.5 * (lo + hi));
                on.push((c.edge.clone(), s, c.edge.curve.point(s)));
            }
        }
        let [a, b] = on.as_slice() else {
            continue;
        };
        let clear = |(e, _, p): &(Arc<Edge>, f64, Vec3)| {
            [e.start, e.end].iter().all(|q| (*q - *p).length() > tiny)
        };
        if !clear(a) || !clear(b) {
            continue;
        }
        let ends = [a, b].map(|(e, s, p)| {
            let own = &mut cuts
                .entry(Arc::as_ptr(e))
                .or_insert_with(|| (e.clone(), Vec::new()))
                .1;
            match own.iter().find(|c| (c.1 - *p).length() < tiny) {
                Some(c) => c.1,
                None => {
                    own.push((*s, *p));
                    *p
                }
            }
        });
        found.push((fi, at, ends));
    }
    if found.is_empty() {
        return;
    }
    let mut split: HashMap<*const Edge, Vec<Arc<Edge>>> = HashMap::new();
    for (key, (e, mut at)) in cuts {
        let (ta, tb) = e.range();
        at.sort_by(|a, b| ((a.0 - ta) * (tb - ta)).total_cmp(&((b.0 - ta) * (tb - ta))));
        split.insert(key, pieces(&e, &at));
    }
    for l in part.faces.iter_mut().flat_map(|f| &mut f.loops) {
        let mut all = Vec::new();
        for c in l.coedges.drain(..) {
            match split.get(&Arc::as_ptr(&c.edge)) {
                None => all.push(c),
                Some(p) => {
                    let mut p: Vec<CoEdge> = (p.iter())
                        .map(|e| CoEdge {
                            edge: e.clone(),
                            forward: c.forward,
                        })
                        .collect();
                    if !c.forward {
                        p.reverse();
                    }
                    all.extend(p);
                }
            }
        }
        l.coedges = all;
    }
    for (fi, at, [a, b]) in found {
        if let Some([one, two]) = halves(&part.faces[fi], at, [a, b]) {
            part.faces[fi] = one;
            part.faces.push(two);
        }
    }
}

/// The two parts of `f`, cut along `at` of its section from the vertex `a` to the vertex `b`.
fn halves(f: &Face, at: f64, [a, b]: [Vec3; 2]) -> Option<[Face; 2]> {
    let swept = Swept::of(f)?;
    let own = &f.loops[0].coedges;
    let begins = |c: &CoEdge| if c.forward { c.edge.start } else { c.edge.end };
    let i = own.iter().position(|c| begins(c) == a)?;
    let mut round: Vec<CoEdge> = own[i..].iter().chain(&own[..i]).cloned().collect();
    let j = round.iter().position(|c| begins(c) == b)?;
    let rest = round.split_off(j);
    let mut hint = None;
    // (told as the border is walked, a surface of revolution's angle going on)
    let near: Vec<(Vec3, f64)> = (f.loops[0].polyline(1e-2).into_iter())
        .map(|p| {
            let at = swept.place(p, hint);
            hint = Some(at);
            (p, at.1)
        })
        .collect();
    let place = |q: Vec3| {
        let to = near
            .iter()
            .min_by(|x, y| (x.0 - q).length().total_cmp(&(y.0 - q).length()));
        let near = to.map_or(0.0, |x| x.1);
        (swept.place(q, Some((at, near))).1, q)
    };
    let line = Arc::new(swept.line(at, place(b), place(a)));
    let [lo, hi] = swept.along;
    let (first, last) = match swept.curve {
        Curve::Nurbs(n) => n.domain(),
        _ => (lo, hi),
    };
    let face = |mut coedges: Vec<CoEdge>, forward: bool| {
        // (which side of the cut its own border lies on)
        let mid = coedges.iter().map(|c| {
            let (ta, tb) = c.edge.range();
            swept.place(c.edge.curve.point(0.5 * (ta + tb)), None).0 - at
        });
        let most = mid.fold(0.0, |a: f64, b| if b.abs() > a.abs() { b } else { a });
        coedges.push(CoEdge {
            edge: line.clone(),
            forward,
        });
        let surface = match most < 0.0 {
            true => swept.part(first, at)?,
            false => swept.part(at, last)?,
        };
        Some(Face {
            surface,
            loops: vec![Loop { coedges }],
            ..f.clone()
        })
    };
    Some([face(round, true)?, face(rest, false)?])
}
