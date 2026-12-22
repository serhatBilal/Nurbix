//! What a blend starts from: an edge, or a whole border that runs smoothly round (a trimmed
//! surface's, often of several edges).

use super::{unit, EdgeSample, FaceEdge};
use crate::topo::{Edge, Part};
use nurbix_nurbs::Vec3;
use std::sync::Arc;

/// How far a border may turn at a joint and still run on smoothly (the sine).
const SMOOTH: f64 = 0.02;

/// Edges of faces end to end, run along by the share of their length.
#[derive(Clone)]
pub struct Rail {
    /// Each with whether it is run against its own way.
    parts: Vec<(FaceEdge, bool)>,
    /// Where each part begins, and the end: shares of the whole length.
    at: Vec<f64>,
    closed: bool,
    /// Where it is begun (closed), and whether it is run the other way.
    from: f64,
    back: bool,
}

/// Where the last sample was: its part and the surface parameters there.
pub(super) type Hint = Option<(usize, (f64, f64))>;

impl Rail {
    pub fn one(edge: &FaceEdge) -> Rail {
        Rail {
            parts: vec![(edge.clone(), false)],
            at: vec![0.0, 1.0],
            closed: false,
            from: 0.0,
            back: false,
        }
    }

    /// The border of an open body that `edge` belongs to, where it closes and has no corner.
    pub fn ring(part: &Part, edge: &Arc<Edge>) -> Option<Rail> {
        let mut free: Vec<FaceEdge> = Vec::new();
        for e in part.edges() {
            let mut of = FaceEdge::of(part, &e);
            if of.len() == 1 {
                free.append(&mut of);
            }
        }
        let first = free.iter().position(|f| Arc::ptr_eq(&f.edge, edge))?;
        let size = part.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
        let near = |a: Vec3, b: Vec3| (a - b).length() < 1e-7 * size;
        let first = free.swap_remove(first);
        let begin = first.edge.start;
        let mut end = first.edge.end;
        let mut parts = vec![(first, false)];
        while !near(end, begin) {
            let next = free
                .iter()
                .position(|f| near(f.edge.start, end) || near(f.edge.end, end))?;
            let f = free.swap_remove(next);
            let back = !near(f.edge.start, end);
            end = if back { f.edge.start } else { f.edge.end };
            parts.push((f, back));
        }
        let length: f64 = parts.iter().map(|p| p.0.length).sum();
        let mut at = vec![0.0];
        for (f, _) in &parts {
            at.push(at[at.len() - 1] + f.length / length);
        }
        let n = parts.len();
        at[n] = 1.0;
        // no corner at a joint, neither along the border nor across it
        let ends = |k: usize, last: bool| {
            let (f, back) = &parts[k];
            let e = f.sample(f64::from(last != *back), &mut None);
            (e.tangent * if *back { -1.0 } else { 1.0 }, e.out)
        };
        let smooth = (0..n).all(|k| {
            let ((t, o), (u, p)) = (ends(k, true), ends((k + 1) % n, false));
            let on = |a: Vec3, b: Vec3| a.dot(b) > 0.0 && unit(a).cross(unit(b)).length() < SMOOTH;
            on(t, u) && on(o, p)
        });
        smooth.then_some(Rail {
            parts,
            at,
            closed: true,
            from: 0.0,
            back: false,
        })
    }

    pub fn is_closed(&self) -> bool {
        self.closed
    }

    pub fn length(&self) -> f64 {
        self.parts.iter().map(|p| p.0.length).sum()
    }

    /// The border at the share `s` of its length, and the face there.
    pub(super) fn sample(&self, s: f64, hint: &mut Hint) -> (EdgeSample, &FaceEdge) {
        let s = if self.back { 1.0 - s } else { s };
        let s = match self.closed {
            true => (s + self.from).rem_euclid(1.0),
            false => s.clamp(0.0, 1.0),
        };
        let n = self.parts.len();
        let k = self.at[1..n].partition_point(|a| *a <= s);
        let (f, back) = &self.parts[k];
        let local = (s - self.at[k]) / (self.at[k + 1] - self.at[k]).max(1e-300);
        let local = if *back { 1.0 - local } else { local };
        let mut on = hint.filter(|h| h.0 == k).map(|h| h.1);
        let mut e = f.sample(local, &mut on);
        // (on the surface: the edge may run a hair beside it, and its way would then lean out
        // of the surface's tangent plane)
        e.p = f.surface.point(e.uv.0, e.uv.1);
        *hint = on.map(|uv| (k, uv));
        (e, f)
    }

    /// This border begun and run so that it goes along `other`, both closed: the points at
    /// the same shares lie as near to each other as they can.
    pub(super) fn beside(&self, other: &Rail) -> Rail {
        const N: usize = 96;
        let points = |r: &Rail, n: usize| -> Vec<Vec3> {
            let mut hint = None;
            let at = |i: usize| r.sample(i as f64 / n as f64, &mut hint).0.p;
            (0..n).map(at).collect()
        };
        let there = points(other, N);
        let mut best = (f64::MAX, self.clone());
        for back in [false, true] {
            let mut r = Rail {
                back,
                from: 0.0,
                ..self.clone()
            };
            let here = points(&r, N);
            let off = |k: usize| -> f64 {
                let d = |i: usize| (here[(i + k) % N] - there[i]).length();
                (0..N).map(|i| d(i).powi(2)).sum()
            };
            let k = (0..N)
                .min_by(|a, b| off(*a).total_cmp(&off(*b)))
                .unwrap_or(0);
            // between the places tried: the top of the parabola through three
            let (a, b, c) = (off((k + N - 1) % N), off(k), off((k + 1) % N));
            let bend = a - 2.0 * b + c;
            let more = if bend > 0.0 {
                0.5 * (a - c) / bend
            } else {
                0.0
            };
            let shift = (k as f64 + more.clamp(-0.5, 0.5)) / N as f64;
            r.from = if back { -shift } else { shift }.rem_euclid(1.0);
            if b < best.0 {
                best = (b, r);
            }
        }
        best.1
    }
}
