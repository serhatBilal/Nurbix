//! The section of a scanned part with a plane, drawn with the surfaces its faces were found to
//! be: lines and arcs that meet, not the mesh's many short sides.

use super::Regions;
use crate::recognize::border::corner;
use crate::recognize::fit::Kind;
use nurbix_nurbs::Vec3;
use std::collections::HashMap;

/// A piece of an outline, in the plane it was cut with.
#[derive(Clone, Debug, PartialEq)]
pub enum Piece {
    Line([f64; 2], [f64; 2]),
    /// About `c`, the way that turns x to y if `left`; a whole circle where its ends are one.
    Arc {
        c: [f64; 2],
        r: f64,
        from: [f64; 2],
        to: [f64; 2],
        left: bool,
    },
    /// Through points, where the face is freeform or the curve neither of these.
    Free(Vec<[f64; 2]>),
}

impl Piece {
    pub fn ends(&self) -> ([f64; 2], [f64; 2]) {
        match self {
            Piece::Line(a, b) => (*a, *b),
            Piece::Arc { from, to, .. } => (*from, *to),
            Piece::Free(p) => (p[0], p[p.len() - 1]),
        }
    }
}

/// An outline: its pieces in order, each from where the last one ends.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Outline {
    pub pieces: Vec<Piece>,
    pub closed: bool,
}

/// What the cut met: points in order, and the face each step is on.
struct Walk {
    points: Vec<Vec3>,
    on: Vec<u32>,
    closed: bool,
}

fn circle(a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> Option<([f64; 2], f64)> {
    let (u, v) = ([b[0] - a[0], b[1] - a[1]], [c[0] - a[0], c[1] - a[1]]);
    let d = 2.0 * (u[0] * v[1] - u[1] * v[0]);
    let (uu, vv) = (u[0] * u[0] + u[1] * u[1], v[0] * v[0] + v[1] * v[1]);
    if d.abs() < 1e-9 * (uu + vv) {
        return None;
    }
    let (x, y) = ((v[1] * uu - u[1] * vv) / d, (u[0] * vv - v[0] * uu) / d);
    Some(([a[0] + x, a[1] + y], x.hypot(y)))
}

impl Regions {
    /// The outlines of the part where the plane through `o` with the directions `x` and `y`
    /// cuts it, in its coordinates.
    pub fn section(&self, o: Vec3, x: Vec3, y: Vec3) -> Vec<Outline> {
        let n = x.cross(y);
        let flat = |p: Vec3| [(p - o).dot(x), (p - o).dot(y)];
        (self.walks(o, n).iter())
            .filter_map(|w| self.drawn(w, o, n, &flat))
            .collect()
    }

    /// The mesh's own cuts with the plane.
    fn walks(&self, o: Vec3, n: Vec3) -> Vec<Walk> {
        let v = &self.mesh.vertices;
        // (a corner right on the plane counts as above it)
        let high: Vec<f64> = (v.iter())
            .map(|p| (*p - o).dot(n))
            .map(|d| if d.abs() < 1e-12 { 1e-12 } else { d })
            .collect();
        let mut next: HashMap<(u32, u32), ((u32, u32), u32)> = HashMap::new();
        let mut into: HashMap<(u32, u32), usize> = HashMap::new();
        for (t, g) in self.mesh.triangles.iter().zip(&self.of) {
            let (mut up, mut down) = (None, None);
            for k in 0..3 {
                let (a, b) = (t[k], t[(k + 1) % 3]);
                let key = (a.min(b), a.max(b));
                match (high[a as usize] > 0.0, high[b as usize] > 0.0) {
                    (false, true) => up = Some(key),
                    (true, false) => down = Some(key),
                    _ => {}
                }
            }
            if let (Some(a), Some(b)) = (down, up) {
                next.insert(a, (b, *g));
                *into.entry(b).or_default() += 1;
            }
        }
        let at = |e: (u32, u32)| {
            let (p, q) = (v[e.0 as usize], v[e.1 as usize]);
            let (a, b) = (high[e.0 as usize], high[e.1 as usize]);
            p + (q - p) * (a / (a - b))
        };
        // (open ones from where nothing leads to)
        let mut starts: Vec<(u32, u32)> = next.keys().copied().collect();
        starts.sort_unstable();
        starts.sort_by_key(|k| into.contains_key(k));
        let mut out = Vec::new();
        for start in starts {
            let mut w = Walk {
                points: Vec::new(),
                on: Vec::new(),
                closed: false,
            };
            let mut here = start;
            while let Some((to, g)) = next.remove(&here) {
                w.points.push(at(here));
                w.on.push(g);
                here = to;
            }
            if w.points.len() < 3 {
                continue;
            }
            w.closed = here == start;
            if !w.closed {
                w.points.push(at(here));
            }
            out.push(w);
        }
        out
    }

    /// The point of the plane near `p` that is on the surface too.
    fn on_both(&self, k: &Kind, p: Vec3, o: Vec3, n: Vec3) -> Vec3 {
        let mut q = p - n * (p - o).dot(n);
        for _ in 0..8 {
            let w = k.normal(q);
            let level = w - n * w.dot(n);
            let steep = level.dot(level);
            if steep < 1e-3 {
                break;
            }
            q = q - level * (k.off(q) / steep);
        }
        if (q - p).length() < 3.0 * self.tol {
            q
        } else {
            p
        }
    }

    fn drawn(
        &self,
        w: &Walk,
        o: Vec3,
        n: Vec3,
        flat: &dyn Fn(Vec3) -> [f64; 2],
    ) -> Option<Outline> {
        let steps = w.on.len();
        let side = {
            let long: f64 = w.points.windows(2).map(|p| (p[1] - p[0]).length()).sum();
            long / steps as f64
        };
        // the steps on one face together, those of a face met but in passing with the one before
        let mut runs: Vec<(u32, usize, usize)> = Vec::new();
        for (i, g) in w.on.iter().enumerate() {
            match runs.last_mut() {
                Some(r) if r.0 == *g => r.2 = i + 1,
                _ => runs.push((*g, i, i + 1)),
            }
        }
        let round = w.closed && runs.len() > 1 && runs[0].0 == runs[runs.len() - 1].0;
        let mut turn = 0;
        if round {
            // (begin where a face begins)
            turn = runs[runs.len() - 1].1;
        }
        let on = |i: usize| w.on[(i + turn) % steps];
        let at = |i: usize| match w.closed {
            true => w.points[(i + turn) % steps],
            false => w.points[i],
        };
        let mut runs: Vec<(u32, usize, usize)> = Vec::new();
        for i in 0..steps {
            let g = on(i);
            match runs.last_mut() {
                Some(r) if r.0 == g => r.2 = i + 1,
                _ => runs.push((g, i, i + 1)),
            }
        }
        loop {
            let short = (0..runs.len()).filter(|i| runs[*i].2 - runs[*i].1 < 4);
            let Some(i) = short.min_by_key(|i| runs[*i].2 - runs[*i].1) else {
                break;
            };
            if runs.len() < 2 {
                break;
            }
            // (to the longer of those beside it)
            let long = |i: Option<usize>| i.map_or(0, |i| runs[i].2 - runs[i].1);
            let (before, after) = (i.checked_sub(1), (i + 1 < runs.len()).then_some(i + 1));
            match long(before) >= long(after) {
                true => runs[i - 1].2 = runs[i].2,
                false => runs[i + 1].1 = runs[i].1,
            }
            runs.remove(i);
            let mut k = 1;
            while k < runs.len() {
                if runs[k].0 == runs[k - 1].0 {
                    runs[k - 1].2 = runs[k].2;
                    runs.remove(k);
                } else {
                    k += 1;
                }
            }
        }
        if w.closed && runs.len() > 1 && runs[0].0 == runs[runs.len() - 1].0 {
            // (two runs of one face over the start: they stay two pieces that meet)
        }
        let shape = |g: u32| self.faces[g as usize].shape;
        let sheet = Kind::Plane { n, o };
        // where two runs meet
        let meet = |i: usize, j: usize| -> Vec3 {
            let p = at(runs[j].1);
            match (shape(runs[i].0), shape(runs[j].0)) {
                (Some(a), Some(b)) if runs[i].0 != runs[j].0 => {
                    let far = 4.0 * side + 3.0 * self.tol;
                    let q = corner(p, &[&a, &b, &sheet], far);
                    let good = a.off(q).abs().max(b.off(q).abs()) < 0.05 * self.tol;
                    if good {
                        return q;
                    }
                    let (c, d) = (self.on_both(&a, p, o, n), self.on_both(&b, p, o, n));
                    (c + d) * 0.5
                }
                (Some(a), _) | (_, Some(a)) => self.on_both(&a, p, o, n),
                _ => p - n * (p - o).dot(n),
            }
        };
        let count = runs.len();
        let mut joints: Vec<Vec3> = (1..count).map(|j| meet(j - 1, j)).collect();
        let end = |i: usize, p: Vec3| match shape(runs[i].0) {
            Some(k) => self.on_both(&k, p, o, n),
            None => p,
        };
        if w.closed {
            let p = match count {
                1 => end(0, at(0)),
                _ => meet(count - 1, 0),
            };
            joints.insert(0, p);
            joints.push(p);
        } else {
            joints.insert(0, end(0, at(0)));
            joints.push(end(count - 1, at(steps)));
        }
        let mut pieces = Vec::new();
        for (i, (g, a, b)) in runs.iter().enumerate() {
            let (from, to) = (joints[i], joints[i + 1]);
            let mut inner: Vec<Vec3> = (a + 1..*b).map(at).collect();
            let kind = shape(*g);
            if let Some(k) = &kind {
                inner
                    .iter_mut()
                    .for_each(|p| *p = self.on_both(k, *p, o, n));
            }
            // (the corners' roundings are not drawn twice)
            let way = to - from;
            let whole = w.closed && count == 1;
            if !whole && way.length() > 0.0 {
                inner.retain(|p| {
                    let near = (*p - from).length().min((*p - to).length());
                    near > 1.2 * side
                });
            }
            pieces.push(piece(
                flat(from),
                flat(to),
                &inner.iter().map(|p| flat(*p)).collect::<Vec<_>>(),
                whole,
                match kind {
                    Some(k) if k.is_plane() => f64::INFINITY,
                    Some(_) => 0.1 * self.tol,
                    None => 0.5 * self.tol,
                },
            ));
        }
        pieces.retain(|p| match p {
            Piece::Line(a, b) => (a[0] - b[0]).hypot(a[1] - b[1]) > 1e-9 * side,
            _ => true,
        });
        (!pieces.is_empty()).then_some(Outline {
            pieces,
            closed: w.closed,
        })
    }
}

/// The line, the arc or the curve from `a` to `b` by `inner`, which may lie `far` off it.
fn piece(a: [f64; 2], b: [f64; 2], inner: &[[f64; 2]], whole: bool, far: f64) -> Piece {
    let free = || {
        let mut all = vec![a];
        all.extend_from_slice(inner);
        all.push(b);
        Piece::Free(all)
    };
    let long = (b[0] - a[0]).hypot(b[1] - a[1]);
    let off = |p: &[f64; 2]| {
        ((p[0] - a[0]) * (b[1] - a[1]) - (p[1] - a[1]) * (b[0] - a[0])).abs() / long.max(1e-300)
    };
    let bow = inner.iter().map(off).fold(0.0, f64::max);
    if !whole && (inner.is_empty() || bow <= far.min(1e3 * long)) {
        return Piece::Line(a, b);
    }
    if inner.len() < 3 {
        return free();
    }
    let third = inner.len() / 3;
    let found = match whole {
        true => circle(a, inner[third], inner[2 * third]),
        false => {
            // (through both its ends, by the point of its middle)
            let mid = (inner.iter()).min_by(|p, q| {
                let by = |p: &[f64; 2]| {
                    let (u, v) = (
                        (p[0] - a[0]).hypot(p[1] - a[1]),
                        (p[0] - b[0]).hypot(p[1] - b[1]),
                    );
                    (u - v).abs()
                };
                by(p).total_cmp(&by(q))
            });
            mid.and_then(|m| circle(a, *m, b))
        }
    };
    let Some((c, r)) = found else {
        return free();
    };
    let astray = |p: &[f64; 2]| ((p[0] - c[0]).hypot(p[1] - c[1]) - r).abs() > far;
    if inner.iter().any(astray) {
        return free();
    }
    let (p, q) = (inner[0], inner[inner.len() / 2]);
    let m = if whole { inner[third] } else { q };
    let turn = match whole {
        true => (p[0] - a[0]) * (m[1] - a[1]) - (p[1] - a[1]) * (m[0] - a[0]),
        false => (m[0] - a[0]) * (b[1] - a[1]) - (m[1] - a[1]) * (b[0] - a[0]),
    };
    Piece::Arc {
        c,
        r,
        from: a,
        to: b,
        left: turn > 0.0,
    }
}
