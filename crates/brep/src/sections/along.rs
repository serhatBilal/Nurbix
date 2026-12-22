//! Sweeps along a smooth curve in space: a section, closed or open, flat or not, carried along
//! the path from where it is drawn. It turns with the path as little as it can, or keeps one
//! direction up, or looks at a guide; laws give its size and its turn along the way, and the
//! section itself may be another at every place (an adaptive sweep).
//!
//! The sides are splines through the section at places as close as it takes: checked against
//! the section itself half way between them. Where the path's curvature jumps (a line running
//! into an arc) the sides are divided, and meet tangent.

use super::*;
use crate::xform::Xform;
use nurbix_nurbs::pieces::clamped_cubic;
use nurbix_nurbs::Vec4;
use std::cell::RefCell;
use std::collections::HashMap;

/// How near the sides come to the section carried along, by the size of it all.
const NEAR: f64 = 1e-7;
/// The steps the frame is carried in along every piece of the path.
const STEPS: usize = 512;
/// The most places a piece of the path is taken at.
const MOST: usize = 3000;

/// What keeps the section from turning about the path.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Hold {
    /// Nothing but the path: it turns as little as it can.
    Least,
    /// This direction stays up, square to the path as near as it can.
    Up(Vec3),
}

/// What is carried: outlines of edges end to end.
#[derive(Clone, Debug)]
pub struct Shape {
    pub loops: Vec<Vec<Edge>>,
    /// The plane of a closed flat section, which makes a solid; none: open curves, which make
    /// surfaces.
    pub plane: Option<Frame>,
}

impl From<Section> for Shape {
    fn from(s: Section) -> Shape {
        Shape {
            loops: s.loops,
            plane: Some(s.plane),
        }
    }
}

/// How a section is carried. The laws take the share of the path run, 0 to 1.
pub struct Along<'a> {
    /// The path, its edges end to end.
    pub path: &'a [Edge],
    pub hold: Hold,
    /// A curve beside the path that the section keeps looking at (then `hold` has no say), and
    /// whether it grows and shrinks with how far that is.
    pub guide: Option<(&'a [Edge], bool)>,
    /// The size, against the section as drawn.
    pub scale: &'a dyn Fn(f64) -> f64,
    /// The turn about the path, in radians.
    pub twist: &'a dyn Fn(f64) -> f64,
    /// Whether the section is another along the way (else it is asked for once).
    pub adaptive: bool,
}

#[derive(Debug, PartialEq)]
pub enum AlongError {
    /// The path turns a corner.
    Corner,
    /// The path is no chain of curves end to end.
    Path,
    /// The path runs along the direction kept up.
    Up,
    /// The guide does not pass beside the path at this share of it.
    Guide(f64),
    /// A law gives no number at this share of the path.
    Law(f64),
    /// The size is not above zero at this share of the path.
    Size(f64),
    /// The path bends more tightly than the section is wide at this share of it.
    Tight(f64),
    /// A closed path does not bring the section back to itself.
    Closed,
    /// The section changes its number of edges along the way.
    Changes,
    /// The section could not be made.
    Section(String),
    Side(String),
}

impl std::fmt::Display for AlongError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let at = |s: &f64| format!("{:.0}", 100.0 * s);
        match self {
            AlongError::Corner => f.write_str("the path has a corner: it must run smoothly"),
            AlongError::Path => f.write_str("the path must be one chain of curves end to end"),
            AlongError::Up => f.write_str("the path runs along the direction kept up"),
            AlongError::Guide(s) => write!(
                f,
                "the guide does not pass beside the path at {} % of its length",
                at(s)
            ),
            AlongError::Law(s) => write!(f, "a law gives no number at {} % of the path", at(s)),
            AlongError::Size(s) => {
                write!(f, "the size is not above zero at {} % of the path", at(s))
            }
            AlongError::Tight(s) => write!(
                f,
                "the path bends more tightly than the section is wide at {} % of its length",
                at(s)
            ),
            AlongError::Closed => {
                f.write_str("the path is closed, but the section does not come back to itself")
            }
            AlongError::Changes => {
                f.write_str("the section changes its number of edges along the path")
            }
            AlongError::Section(why) | AlongError::Side(why) => f.write_str(why),
        }
    }
}

impl std::error::Error for AlongError {}

/// The path with the frame carried along it.
struct Way {
    path: Outline,
    closed: bool,
    /// The lengths at which its curvature jumps, its ends among them.
    breaks: Vec<f64>,
    /// The lengths the frames are known at, and what is known there.
    at: Vec<f64>,
    known: Vec<Known>,
    /// What the frame has turned by when a closed path comes round: taken back evenly.
    turned: f64,
}

#[derive(Clone, Copy)]
struct Known {
    p: Vec3,
    t: Vec3,
    x: Vec3,
    /// Where the guide passes, by its length, and how far that is.
    guide: f64,
    far: f64,
}

/// `x` carried from one place and direction to the next, turning as little as it can (Wang
/// and others: two reflections).
fn carried(x: Vec3, (p, t): (Vec3, Vec3), (q, u): (Vec3, Vec3)) -> Vec3 {
    let mirror = |v: Vec3, n: Vec3| {
        let l2 = n.dot(n);
        if l2 < 1e-300 {
            v
        } else {
            v - n * (2.0 * v.dot(n) / l2)
        }
    };
    let n = q - p;
    let (x1, t1) = (mirror(x, n), mirror(t, n));
    let x2 = mirror(x1, u - t1);
    unit(x2 - u * x2.dot(u))
}

impl Way {
    fn new(edges: &[Edge], hold: Hold, guide: Option<&Outline>) -> Result<Way, AlongError> {
        let n = edges.len();
        if n == 0 {
            return Err(AlongError::Path);
        }
        let path = Outline::chain(edges.to_vec());
        let whole = path.len();
        if whole.is_nan() || whole <= 0.0 {
            return Err(AlongError::Path);
        }
        let near = 1e-6 * whole;
        for w in edges.windows(2) {
            if (w[0].end - w[1].start).length() > near {
                return Err(AlongError::Path);
            }
        }
        let closed = (edges[n - 1].end - edges[0].start).length() < near;
        let mut breaks = path.joints();
        breaks.dedup_by(|a, b| (*a - *b).abs() < 1e-9 * whole);
        let round = |s: f64| {
            (
                path.runs_at(s, false, closed),
                path.runs_at(s, true, closed),
            )
        };
        let turn = |a: Vec3, b: Vec3| a.cross(b).length().atan2(a.dot(b));
        let mut kept = Vec::new();
        for &s in &breaks {
            let end = s < 0.5 * near || s > whole - 0.5 * near;
            if end && !closed {
                kept.push(s);
                continue;
            }
            let (a, b) = round(s);
            if turn(a[1], b[1]) > SMOOTH {
                return Err(AlongError::Corner);
            }
            // (one curve cut in two runs on: nothing jumps there)
            if end || (a[2] - b[2]).length() * whole > 1e-6 {
                kept.push(s);
            }
        }
        // a closed path is cut half way round, so that no side meets itself
        if closed && kept.len() < 3 {
            kept.push(0.5 * whole);
            kept.sort_by(f64::total_cmp);
        }
        let mut way = Way {
            path,
            closed,
            breaks: kept,
            at: Vec::new(),
            known: Vec::new(),
            turned: 0.0,
        };
        let (p, t) = way.place(0.0, true);
        let first = way.first(p, t, hold, guide)?;
        way.at.push(0.0);
        way.known.push(first);
        for w in way.breaks.clone().windows(2) {
            for k in 1..=STEPS {
                let s = w[0] + (w[1] - w[0]) * k as f64 / STEPS as f64;
                let next = way.next(way.known.len() - 1, s, hold, guide)?;
                way.at.push(s);
                way.known.push(next);
            }
        }
        if closed && guide.is_none() && hold == Hold::Least {
            let (a, b) = (way.known[0], way.known[way.known.len() - 1]);
            way.turned = b.x.dot(a.t.cross(a.x)).atan2(b.x.dot(a.x));
        }
        Ok(way)
    }

    fn place(&self, s: f64, after: bool) -> (Vec3, Vec3) {
        let [p, t, _] = self.path.runs_at(s, after, false);
        (p, t)
    }

    fn first(
        &self,
        p: Vec3,
        t: Vec3,
        hold: Hold,
        guide: Option<&Outline>,
    ) -> Result<Known, AlongError> {
        if let Some(g) = guide {
            // where it crosses the plane across the path, nearest to it
            const N: usize = 2048;
            let off = |k: usize| {
                let u = g.len() * k as f64 / N as f64;
                (u, g.runs_at(u, true, false)[0] - p)
            };
            let mut best: Option<(f64, f64)> = None;
            let (mut u0, mut d0) = off(0);
            let near = 1e-6 * self.path.len();
            for k in 1..=N {
                let (u1, d1) = off(k);
                let (a, b) = (d0.dot(t), d1.dot(t));
                if a * b <= 0.0 || a.abs().min(b.abs()) < near {
                    let f = if (a - b).abs() < 1e-300 {
                        0.0
                    } else {
                        (a / (a - b)).clamp(0.0, 1.0)
                    };
                    let far = (d0 + (d1 - d0) * f).length();
                    if best.is_none_or(|b| far < b.1) {
                        best = Some((u0 + (u1 - u0) * f, far));
                    }
                }
                (u0, d0) = (u1, d1);
            }
            let from = best.ok_or(AlongError::Guide(0.0))?.0;
            return self.looking(g, from, p, t, 0.0);
        }
        let x = match hold {
            Hold::Up(up) => return self.upright(up, p, t),
            Hold::Least if t.z.abs() < 0.99 => Vec3::new(0.0, 0.0, 1.0).cross(t),
            Hold::Least => Vec3::new(1.0, 0.0, 0.0),
        };
        let x = unit(x - t * x.dot(t));
        Ok(Known {
            p,
            t,
            x,
            guide: 0.0,
            far: 1.0,
        })
    }

    fn upright(&self, up: Vec3, p: Vec3, t: Vec3) -> Result<Known, AlongError> {
        let x = unit(up).cross(t);
        if x.length() < 1e-3 {
            return Err(AlongError::Up);
        }
        Ok(Known {
            p,
            t,
            x: unit(x),
            guide: 0.0,
            far: 1.0,
        })
    }

    /// The frame looking at the guide `g`, whose crossing is looked for from its length `u`.
    fn looking(
        &self,
        g: &Outline,
        mut u: f64,
        p: Vec3,
        t: Vec3,
        s: f64,
    ) -> Result<Known, AlongError> {
        let lost = AlongError::Guide(s / self.path.len());
        let whole = g.len();
        let near = 1e-12 * (whole + self.path.len());
        let ring = (g.edges[g.edges.len() - 1].end - g.edges[0].start).length() < 1e-6 * whole;
        for _ in 0..40 {
            let [q, d, _] = g.runs_at(u, true, ring);
            let (off, slope) = ((q - p).dot(t), d.dot(t));
            if off.abs() <= near {
                break;
            }
            if slope.abs() < 1e-3 {
                return Err(lost);
            }
            u -= off / slope;
            if !ring {
                // (a guide as long as the path may end a rounding short)
                u = u.clamp(0.0, whole);
            }
        }
        let q = g.runs_at(u, true, ring)[0];
        let d = q - p;
        let far = (d - t * d.dot(t)).length();
        if d.dot(t).abs() > 1e-6 * (whole + self.path.len()) || far < 1e-9 * whole {
            return Err(lost);
        }
        let x = unit(d - t * d.dot(t));
        Ok(Known {
            p,
            t,
            x,
            guide: u,
            far,
        })
    }

    /// The frame at the length `s`, from the one known at `k`.
    fn next(
        &self,
        k: usize,
        s: f64,
        hold: Hold,
        guide: Option<&Outline>,
    ) -> Result<Known, AlongError> {
        let from = self.known[k];
        // (at a joint, as it arrives)
        let (p, t) = self.place(s, s <= 0.0);
        if let Some(g) = guide {
            return self.looking(g, from.guide, p, t, s);
        }
        if let Hold::Up(up) = hold {
            return self.upright(up, p, t);
        }
        let x = carried(from.x, (from.p, from.t), (p, t));
        Ok(Known { p, t, x, ..from })
    }

    /// The frame at any length `s`, and how far the guide is there.
    fn frame(
        &self,
        s: f64,
        hold: Hold,
        guide: Option<&Outline>,
    ) -> Result<(Frame, f64), AlongError> {
        let k = self.at.partition_point(|a| *a <= s).max(1) - 1;
        let f = if self.at[k] == s {
            self.known[k]
        } else {
            self.next(k, s, hold, guide)?
        };
        let (sn, cs) = (-self.turned * s / self.path.len()).sin_cos();
        let y = f.t.cross(f.x);
        let (x, y) = (f.x * cs + y * sn, y * cs - f.x * sn);
        Ok((
            Frame {
                o: f.p,
                x,
                y,
                z: f.t,
            },
            f.far,
        ))
    }

    /// The length at which the path meets the plane of a flat section, or where a section
    /// belongs: at the end it is nearest to when it does not.
    fn home(&self, plane: Option<&Frame>, middle: Vec3) -> f64 {
        let whole = self.path.len();
        const N: usize = 512;
        let at = |k: usize| whole * k as f64 / N as f64;
        let point = |s: f64| self.path.runs_at(s, true, false)[0];
        let far = |s: f64| (point(s) - middle).length();
        if let Some(f) = plane {
            let z = unit(f.z);
            let off = |s: f64| (point(s) - f.o).dot(z);
            let mut met: Vec<f64> = [0.0, whole]
                .into_iter()
                .filter(|s| off(*s).abs() < 1e-6 * whole)
                .collect();
            for k in 0..N {
                let (mut a, mut b) = (at(k), at(k + 1));
                if off(a) * off(b) < 0.0 {
                    for _ in 0..60 {
                        let m = 0.5 * (a + b);
                        if off(a) * off(m) <= 0.0 {
                            b = m;
                        } else {
                            a = m;
                        }
                    }
                    met.push(0.5 * (a + b));
                }
            }
            if let Some(s) = met.into_iter().min_by(|a, b| far(*a).total_cmp(&far(*b))) {
                return s;
            }
        }
        if far(whole) < far(0.0) {
            whole
        } else {
            0.0
        }
    }
}

/// How an edge of the section is written as a spline: the same knots all along the path.
#[derive(Clone, PartialEq)]
enum Written {
    /// As it is (a line, or a spline that stays over its knots).
    Own(usize, Vec<f64>),
    /// An arc in this many quarters or less.
    Arc(usize),
    /// A spline through this many points.
    Through(usize),
}

fn arc_span(e: &Edge) -> Option<f64> {
    matches!(e.curve, Curve::Circle { .. } | Curve::Ellipse { .. }).then(|| {
        let (a, b) = e.range();
        (b - a).abs()
    })
}

/// The control points of `e` written as `w`, from its start to its end.
fn written(e: &Edge, w: &Written) -> Result<Vec<Vec4>, AlongError> {
    let bad = || AlongError::Side("an edge of the section is no spline".into());
    let (ta, tb) = e.range();
    match w {
        Written::Own(..) => {
            let c = e.to_nurbs().ok_or_else(bad)?;
            Ok(c.control_points().to_vec())
        }
        Written::Arc(n) => {
            let half = 0.5 * (tb - ta) / *n as f64;
            let cos = half.cos();
            let mut out = Vec::with_capacity(2 * n + 1);
            let o = match &e.curve {
                Curve::Circle { frame, .. } | Curve::Ellipse { frame, .. } => frame.o,
                _ => return Err(bad()),
            };
            for k in 0..=2 * n {
                let p = e.curve.point(ta + half * k as f64);
                out.push(if k % 2 == 0 {
                    Vec4::from_point(p, 1.0)
                } else {
                    Vec4::from_point(o + (p - o) * (1.0 / cos), cos)
                });
            }
            (out[0], out[2 * n]) = (Vec4::from_point(e.start, 1.0), Vec4::from_point(e.end, 1.0));
            Ok(out)
        }
        Written::Through(n) => {
            let params: Vec<f64> = (0..*n).map(|k| k as f64 / (*n - 1) as f64).collect();
            let pts: Vec<Vec3> = params
                .iter()
                .map(|x| e.curve.point(ta + (tb - ta) * x))
                .collect();
            let c = nurbix_nurbs::fit::interpolate_curve_at(&pts, &params, 3)
                .map_err(|e| AlongError::Side(e.to_string()))?;
            Ok(c.control_points().to_vec())
        }
    }
}

/// The knots an edge written as `w` runs over, from 0 to 1, and the degree.
fn knots(w: &Written) -> (usize, Vec<f64>) {
    match w {
        Written::Own(p, k) => (*p, k.clone()),
        Written::Arc(n) => {
            let mut k = vec![0.0; 3];
            for j in 1..*n {
                k.extend([j as f64 / *n as f64; 2]);
            }
            k.extend([1.0; 3]);
            (2, k)
        }
        Written::Through(n) => {
            // (those of `interpolate_curve_at`: the means of the parameters)
            let x = |k: usize| k as f64 / (*n - 1) as f64;
            let mut k = vec![0.0; 4];
            k.extend((1..n - 3).map(|j| (x(j) + x(j + 1) + x(j + 2)) / 3.0));
            k.extend([1.0; 4]);
            (3, k)
        }
    }
}

/// The section `e` moved by `x` (with its size).
fn moved(e: &Edge, x: &Xform) -> Edge {
    let (ta, tb) = e.range();
    // (a line's parameter runs by its direction, which grows with the size)
    Edge::spanning(x.curve(&e.curve), x.point(e.start), x.point(e.end), ta, tb)
}

/// The section carried along `how.path`: a solid with its ends closed, a ring where the path
/// is closed, or surfaces when the section is open. `section` gives it as it is drawn, for the
/// share of the path; it is carried from where its plane meets the path (or from the end of
/// the path nearest to it).
pub fn sweep_along(
    section: &dyn Fn(f64) -> Result<Shape, String>,
    how: &Along,
) -> Result<Part, AlongError> {
    let guide = how.guide.map(|(g, _)| Outline::chain(g.to_vec()));
    let guide = guide.as_ref();
    let way = Way::new(how.path, how.hold, guide)?;
    let whole = way.path.len();
    let drawn = |share: f64| section(share).map_err(AlongError::Section);
    let first = drawn(0.0)?;
    if first.loops.iter().all(Vec::is_empty) {
        return Err(AlongError::Section("the section has no curves".into()));
    }
    // where it is drawn
    let points: Vec<Vec3> = first
        .loops
        .iter()
        .flatten()
        .flat_map(|e| {
            let (ta, tb) = e.range();
            (0..8).map(move |k| e.curve.point(ta + (tb - ta) * k as f64 / 8.0))
        })
        .collect();
    let middle = points.iter().fold(Vec3::ZERO, |a, b| a + *b) * (1.0 / points.len() as f64);
    let home = way.home(first.plane.as_ref(), middle);
    let (home_frame, home_far) = way.frame(home, how.hold, guide)?;
    let reach = points
        .iter()
        .map(|p| (*p - home_frame.o).length())
        .fold(0.0, f64::max);
    let size = whole.max(reach);
    let place = |s: f64| -> Result<Xform, AlongError> {
        let share = (s / whole).clamp(0.0, 1.0);
        let (f, far) = way.frame(s, how.hold, guide)?;
        let mut k = (how.scale)(share);
        if how.guide.is_some_and(|g| g.1) {
            k *= far / home_far;
        }
        let turn = (how.twist)(share);
        if !k.is_finite() || !turn.is_finite() {
            return Err(AlongError::Law(share));
        }
        if k <= 1e-6 {
            return Err(AlongError::Size(share));
        }
        let (sn, cs) = turn.sin_cos();
        let to = Frame {
            x: f.x * cs + f.y * sn,
            y: f.y * cs - f.x * sn,
            ..f
        };
        let mut x = Xform::from_frames(&home_frame, &to);
        // (grown about the path)
        x.s = k;
        x.t = to.o - x.vector(home_frame.o);
        Ok(x)
    };

    // its outlines run counter-clockwise about the path, its holes clockwise
    let mut turn_back = vec![false; first.loops.len()];
    let mut order: Vec<usize> = (0..first.loops.len()).collect();
    if let Some(f) = &first.plane {
        let z = unit(f.z) * unit(f.z).dot(home_frame.z).signum();
        let mut areas = Vec::new();
        for l in &first.loops {
            let o =
                Outline::new(l.clone(), size).map_err(|e| AlongError::Section(e.to_string()))?;
            areas.push(area(&o.samples(256), z));
        }
        order.sort_by(|a, b| areas[*b].abs().total_cmp(&areas[*a].abs()));
        for (k, &l) in order.iter().enumerate() {
            turn_back[l] = (areas[l] > 0.0) != (k == 0);
        }
    }
    let shape = first.loops.iter().map(Vec::len).collect::<Vec<_>>();
    // (of open curves some may close as well)
    let round: Vec<bool> = order
        .iter()
        .map(|l| {
            let l = &first.loops[*l];
            let ends = l.first().zip(l.last());
            ends.is_some_and(|(a, b)| (a.start - b.end).length() < 1e-6 * size)
        })
        .collect();
    let turned = |s: &Shape| -> Result<Vec<Vec<Edge>>, AlongError> {
        if s.loops.iter().map(Vec::len).ne(shape.iter().copied()) {
            return Err(AlongError::Changes);
        }
        let one = |l: &usize| -> Vec<Edge> {
            let edges = &s.loops[*l];
            if turn_back[*l] {
                edges.iter().rev().map(crate::wire::reversed).collect()
            } else {
                edges.clone()
            }
        };
        Ok(order.iter().map(one).collect())
    };
    let once = turned(&first)?;
    let loops_at = |s: f64| -> Result<Vec<Vec<Edge>>, AlongError> {
        if how.adaptive {
            turned(&drawn((s / whole).clamp(0.0, 1.0))?)
        } else {
            Ok(once.clone())
        }
    };

    // how every edge is written, the same all along
    let looks: Vec<Vec<Vec<Edge>>> = if how.adaptive {
        (0..=32)
            .map(|k| loops_at(whole * k as f64 / 32.0))
            .collect::<Result<_, _>>()?
    } else {
        vec![once.clone()]
    };
    let ways: Vec<Vec<Written>> = once
        .iter()
        .enumerate()
        .map(|(l, edges)| {
            (0..edges.len())
                .map(|e| as_all(&looks, l, e, size))
                .collect()
        })
        .collect();

    // the control points of every edge at a place, one after the other
    let seen: RefCell<HashMap<u64, Vec<Vec4>>> = RefCell::default();
    let row = |s: f64| -> Result<Vec<Vec4>, AlongError> {
        if let Some(r) = seen.borrow().get(&s.to_bits()) {
            return Ok(r.clone());
        }
        let x = place(s)?;
        let mut out = Vec::new();
        for (edges, ways) in loops_at(s)?.iter().zip(&ways) {
            for (e, w) in edges.iter().zip(ways) {
                let c = written(e, w)?;
                out.extend(
                    c.iter()
                        .map(|h| Vec4::from_point(x.point(h.project()), h.w)),
                );
            }
        }
        seen.borrow_mut().insert(s.to_bits(), out.clone());
        Ok(out)
    };
    let count = row(0.0)?.len();

    let near = NEAR * size;
    let pieces: Vec<[f64; 2]> = way.breaks.windows(2).map(|w| [w[0], w[1]]).collect();
    // of every piece: its knots along the path and its control points, place after place
    let mut nets: Vec<(Vec<f64>, Vec<Vec4>)> = Vec::new();
    for &[a, b] in &pieces {
        // (at a joint the frame is the one it arrives with, which is the one it leaves with)
        let at = |x: f64| a + (b - a) * x;
        // the slopes at its ends, from the places next to them
        let step = 1e-3;
        let slope = |x: f64, way: f64| -> Result<Vec<Vec4>, AlongError> {
            let mut sum = vec![Vec4::ZERO; count];
            for (k, c) in [-25.0, 48.0, -36.0, 16.0, -3.0].into_iter().enumerate() {
                let r = row(at(x + way * step * k as f64))?;
                for (s, h) in sum.iter_mut().zip(r) {
                    *s += h * (c * way / (12.0 * step));
                }
            }
            Ok(sum)
        };
        let ends = [slope(0.0, 1.0)?, slope(1.0, -1.0)?];
        let mut places: Vec<f64> = (0..=8).map(|k| k as f64 / 8.0).collect();
        let net = loop {
            let rows: Vec<Vec4> = places
                .iter()
                .map(|x| row(at(*x)))
                .collect::<Result<Vec<_>, _>>()?
                .concat();
            let (knots, ctrl) = clamped_cubic(&places, &rows, count, &ends)
                .map_err(|e| AlongError::Side(e.to_string()))?;
            // half way between the places, against the section itself
            let mut more = Vec::new();
            for (i, w) in places.windows(2).enumerate() {
                let mid = 0.5 * (w[0] + w[1]);
                let want = row(at(mid))?;
                let got = across(&ctrl, count, &knots, i, mid);
                let far = want
                    .iter()
                    .zip(&got)
                    .map(|(a, b)| (a.project() - b.project()).length() + size * (a.w - b.w).abs());
                if far.fold(0.0, f64::max) > near {
                    more.push(mid);
                }
            }
            if more.is_empty() {
                break (knots, ctrl);
            }
            if places.len() + more.len() > MOST {
                return Err(AlongError::Side(
                    "the sides of the sweep do not settle: a law or the path jumps".into(),
                ));
            }
            places.extend(more);
            places.sort_by(f64::total_cmp);
        };
        nets.push(net);
    }

    // no part of the section runs backwards along the path
    for &[a, b] in &pieces {
        const N: usize = 64;
        let mut last = row(a)?;
        for k in 1..=N {
            let s = a + (b - a) * k as f64 / N as f64;
            let now = row(s)?;
            let t = way.frame(
                0.5 * (s + a + (b - a) * (k - 1) as f64 / N as f64),
                how.hold,
                guide,
            )?;
            let back = |(p, q): (&Vec4, &Vec4)| (q.project() - p.project()).dot(t.0.z) <= 0.0;
            if last.iter().zip(&now).any(back) {
                return Err(AlongError::Tight(s / whole));
            }
            last = now;
        }
    }

    // the section's edges where the pieces meet
    let mut rims: Vec<Vec<Vec<Arc<Edge>>>> = Vec::new();
    for &s in &way.breaks {
        let x = place(s)?;
        let edges = loops_at(s)?;
        let of = |(l, round): (&Vec<Edge>, &bool)| {
            let mut l: Vec<Edge> = l.iter().map(|e| moved(e, &x)).collect();
            // (one point between two edges)
            for i in 1..l.len() {
                l[i].start = l[i - 1].end;
            }
            let n = l.len();
            if *round {
                l[0].start = l[n - 1].end;
            }
            l.into_iter().map(Arc::new).collect()
        };
        rims.push(edges.iter().zip(&round).map(of).collect());
    }
    if way.closed {
        let (a, b) = (row(0.0)?, row(whole)?);
        let far = |(p, q): (&Vec4, &Vec4)| (p.project() - q.project()).length() > 1e-6 * size;
        if a.iter().zip(&b).any(far) {
            return Err(AlongError::Closed);
        }
        let last = rims.len() - 1;
        rims[last] = rims[0].clone();
    }

    let mut faces = Vec::new();
    for (piece, (knots_v, ctrl)) in nets.iter().enumerate() {
        let places = ctrl.len() / count;
        let (from, to) = (&rims[piece], &rims[piece + 1]);
        let mut start = 0;
        for (l, ways) in ways.iter().enumerate() {
            let (n, closed) = (ways.len(), round[l]);
            // the line control point `c` of the section draws
            let rung = |c: usize, p: Vec3, q: Vec3| -> Result<Arc<Edge>, AlongError> {
                let line = (0..places).map(|j| ctrl[j * count + c]).collect();
                let c = NurbsCurve::from_homogeneous(3, knots_v.clone(), line)
                    .map_err(|e| AlongError::Side(e.to_string()))?;
                Ok(Arc::new(Edge::spanning(
                    Curve::Nurbs(Arc::new(c)),
                    p,
                    q,
                    0.0,
                    1.0,
                )))
            };
            let mut firsts = Vec::with_capacity(n);
            let mut at = start;
            for w in ways {
                let (p, k) = knots(w);
                firsts.push((at, k.len() - p - 1));
                at += k.len() - p - 1;
            }
            let mut rungs = Vec::with_capacity(n + 1);
            for (e, (c, _)) in firsts.iter().enumerate() {
                rungs.push(rung(*c, from[l][e].start, to[l][e].start)?);
            }
            if closed {
                rungs.push(rungs[0].clone());
            } else {
                rungs.push(rung(at - 1, from[l][n - 1].end, to[l][n - 1].end)?);
            }
            for (e, w) in ways.iter().enumerate() {
                let (p, knots_u) = knots(w);
                let (c, nu) = firsts[e];
                let net = (0..nu).flat_map(|i| (0..places).map(move |j| ctrl[j * count + c + i]));
                let s = NurbsSurface::from_homogeneous(
                    (p, 3),
                    (knots_u, knots_v.clone()),
                    (nu, places),
                    net.collect(),
                )
                .map_err(|e| AlongError::Side(e.to_string()))?;
                let surface = flat(&s, size).unwrap_or_else(|| Surface::nurbs(s));
                faces.push(Face {
                    surface,
                    same_sense: true,
                    loops: vec![Loop {
                        coedges: vec![
                            co(&from[l][e], true),
                            co(&rungs[e + 1], true),
                            co(&to[l][e], false),
                            co(&rungs[e], false),
                        ],
                    }],
                });
            }
            start = at;
        }
    }
    if let (Some(_), false) = (&first.plane, way.closed) {
        for (s, sign) in [(0.0, -1.0), (whole, 1.0)] {
            let plane = if how.adaptive {
                drawn(s / whole)?.plane
            } else {
                first.plane
            };
            let plane = plane.ok_or(AlongError::Changes)?;
            let f = place(s)?.frame(&plane);
            let t = way.frame(s, how.hold, guide)?.0.z;
            let z = f.z * (f.z.dot(t).signum() * sign);
            let rim = if sign < 0.0 {
                &rims[0]
            } else {
                &rims[rims.len() - 1]
            };
            let loops = rim.iter().map(|l| Loop {
                coedges: if sign > 0.0 {
                    l.iter().map(|e| co(e, true)).collect()
                } else {
                    l.iter().rev().map(|e| co(e, false)).collect()
                },
            });
            faces.push(Face {
                surface: Surface::Plane(Frame::new(f.o, z, f.x)),
                same_sense: true,
                loops: loops.collect(),
            });
        }
    }
    Ok(Part {
        name: "sweep".into(),
        faces,
        ..Default::default()
    })
}

/// How edge `e` of outline `l` is written, for every look at the section along the path.
fn as_all(looks: &[Vec<Vec<Edge>>], l: usize, e: usize, size: f64) -> Written {
    let all = || looks.iter().map(|s| &s[l][e]);
    let spans: Option<Vec<f64>> = all().map(arc_span).collect();
    if let Some(spans) = spans {
        let most = spans.into_iter().fold(0.0, f64::max);
        return Written::Arc(((most / (0.25 * TAU + 1e-9)).ceil() as usize).max(1));
    }
    // the spline itself, where its knots stay (and its weights at the ends are one)
    let own = |e: &Edge| -> Option<(usize, Vec<f64>)> {
        let c = e.to_nurbs()?;
        let (a, b) = c.domain();
        let h = c.control_points();
        let plain = [h[0].w, h[h.len() - 1].w]
            .iter()
            .all(|w| (w - 1.0).abs() < 1e-12);
        plain.then(|| {
            (
                c.degree(),
                c.knots().iter().map(|k| (k - a) / (b - a)).collect(),
            )
        })
    };
    if let Some((p, k)) = own(&looks[0][l][e]) {
        let same = |e: &Edge| {
            own(e).is_some_and(|(q, m)| {
                q == p && m.len() == k.len() && m.iter().zip(&k).all(|(a, b)| (a - b).abs() < 1e-9)
            })
        };
        if all().all(same) {
            return Written::Own(p, k);
        }
    }
    // else through as many points as it takes
    let mut n = 32;
    while n < 512 {
        let off = |e: &Edge| {
            let w = Written::Through(n);
            let (p, k) = knots(&w);
            let c = written(e, &w)
                .ok()
                .and_then(|c| NurbsCurve::from_homogeneous(p, k, c).ok());
            let (ta, tb) = e.range();
            c.map_or(f64::MAX, |c| {
                let far = (0..n - 1).map(|k| {
                    let x = (k as f64 + 0.5) / (n - 1) as f64;
                    (c.point_at(x) - e.curve.point(ta + (tb - ta) * x)).length()
                });
                far.fold(0.0, f64::max)
            })
        };
        if all().map(off).fold(0.0, f64::max) < NEAR * size {
            break;
        }
        n *= 2;
    }
    Written::Through(n)
}

/// The values at `x`, in span `i`, of the cubic splines with the control points `ctrl`.
fn across(ctrl: &[Vec4], m: usize, knots: &[f64], i: usize, x: f64) -> Vec<Vec4> {
    let b = nurbix_nurbs::basis::basis_funs(i + 3, x, 3, knots);
    (0..m)
        .map(|c| (0..4).fold(Vec4::ZERO, |a, k| a + ctrl[(i + k) * m + c] * b[k]))
        .collect()
}

#[cfg(test)]
mod tests {
    use super::super::tests::{circle, on, rect, up, volume};
    use super::*;
    use crate::wire::through;
    use std::f64::consts::PI;

    fn v(x: f64, y: f64, z: f64) -> Vec3 {
        Vec3::new(x, y, z)
    }

    fn plain<'a>(path: &'a [Edge]) -> Along<'a> {
        Along {
            path,
            hold: Hold::Least,
            guide: None,
            scale: &|_| 1.0,
            twist: &|_| 0.0,
            adaptive: false,
        }
    }

    fn disc(r: f64, at: Frame) -> Section {
        on(circle([0.0; 2], r, 0.0), vec![], at)
    }

    fn run(s: &Section, how: &Along) -> Result<Part, AlongError> {
        sweep_along(&|_| Ok(s.clone().into()), how)
    }

    /// An arc of radius `r` from the origin, leaving along +Z towards +X.
    fn bend(r: f64, angle: f64) -> Edge {
        let frame = Frame::new(v(r, 0.0, 0.0), v(0.0, 1.0, 0.0), v(-1.0, 0.0, 0.0));
        let curve = Curve::Circle { frame, radius: r };
        Edge::spanning(
            curve.clone(),
            curve.point(0.0),
            curve.point(angle),
            0.0,
            angle,
        )
    }

    #[test]
    fn a_strip_turned_on_a_winding_path_is_the_same_wherever_it_lies() {
        for y in [60.0, -62.0, 0.0] {
            let pts: Vec<Vec3> = (0..=8)
                .map(|k| {
                    let a = 0.7 * k as f64;
                    v(15.0 * k as f64, y + 12.0 * a.sin(), 20.0 + 12.0 * a.cos())
                })
                .collect();
            let path = [through(&pts, false, [None; 2]).unwrap()];
            let ends = [v(0.0, y - 8.0, 32.0), v(0.0, y + 8.0, 32.0)];
            let strip = through(&ends, false, [None; 2]).unwrap();
            let shape = Shape {
                loops: vec![vec![strip]],
                plane: None,
            };
            let how = Along {
                twist: &|s| 3.0 * PI * s,
                ..plain(&path)
            };
            let made = sweep_along(&|_| Ok(shape.clone()), &how).unwrap();
            let (lo, hi) = made.bounds().unwrap();
            for (at, want) in [(lo.y - y, -16.77), (hi.y - y, 18.71), (hi.x, 124.16)] {
                assert!((at - want).abs() < 0.05, "at {y}: {at} for {want}");
            }
        }
    }

    #[test]
    fn a_pipe_round_an_arc_holds_what_pappus_says() {
        let path = [bend(40.0, 0.5 * PI)];
        assert!((path[0].end_tangents().0 - v(0.0, 0.0, 1.0)).length() < 1e-9);
        let ring = on(
            circle([0.0; 2], 5.0, 0.0),
            vec![circle([0.0; 2], 3.0, 0.0)],
            up(0.0),
        );
        let p = run(&ring, &plain(&path)).unwrap();
        let want = PI * (25.0 - 9.0) * 0.5 * PI * 40.0;
        assert!(
            (volume(&p) / want - 1.0).abs() < 2e-3,
            "{}",
            volume(&p) / want
        );
        // on the torus to a ten-millionth
        let torus = Surface::Torus {
            frame: Frame::new(v(40.0, 0.0, 0.0), v(0.0, 1.0, 0.0), v(1.0, 0.0, 0.0)),
            major: 40.0,
            minor: 5.0,
        };
        let Surface::Nurbs(s) = &p.faces[0].surface else {
            panic!("a spline side")
        };
        for (u, w) in [(0.1, 0.2), (0.37, 0.61), (0.9, 0.05)] {
            let q = s.point_at(u, w);
            let (a, b) = torus.inverse(q, None);
            assert!((torus.point(a, b) - q).length() < 1e-5);
        }
    }

    #[test]
    fn a_line_into_an_arc_is_divided_there_and_meets_tangent() {
        let line = Curve::Line {
            o: v(0.0, 0.0, -30.0),
            dir: v(0.0, 0.0, 30.0),
        };
        let line = Edge::spanning(line, v(0.0, 0.0, -30.0), v(0.0, 0.0, 0.0), 0.0, 1.0);
        let path = [line, bend(20.0, 1.0)];
        let s = on(rect(6.0, 4.0), vec![], up(-30.0));
        let p = run(&s, &plain(&path)).unwrap();
        assert_eq!(p.faces.len(), 4 * 2 + 2);
        let flat = p
            .faces
            .iter()
            .filter(|f| matches!(f.surface, Surface::Plane(_)));
        // the straight stretch, the two sides in the plane of the bend, the ends
        assert_eq!(flat.count(), 4 + 2 + 2);
        assert!((volume(&p) / (24.0 * 50.0) - 1.0).abs() < 1e-3);
        let joins = crate::continuity::joins(&p, 5.0);
        assert_eq!(joins.len(), 4);
        for (_, j) in joins {
            assert!(j.report.angle_deg < 1e-3, "{j:?}");
        }
        // and a corner is refused
        let line = Curve::Line {
            o: v(0.0, 0.0, 0.0),
            dir: v(30.0, 0.0, 0.0),
        };
        let turn = Edge::spanning(line, v(0.0, 0.0, 0.0), v(30.0, 0.0, 0.0), 0.0, 1.0);
        let path = [path[0].clone(), turn];
        assert_eq!(run(&s, &plain(&path)).unwrap_err(), AlongError::Corner);
    }

    #[test]
    fn laws_give_size_and_turn() {
        let line = Curve::Line {
            o: v(0.0, 0.0, 0.0),
            dir: v(0.0, 0.0, 60.0),
        };
        let path = [Edge::spanning(
            line,
            v(0.0, 0.0, 0.0),
            v(0.0, 0.0, 60.0),
            0.0,
            1.0,
        )];
        let s = on(rect(10.0, 10.0), vec![], up(0.0));
        // from one to two: the frustum
        let grow = |x: f64| 1.0 + x;
        let how = Along {
            scale: &grow,
            ..plain(&path)
        };
        let p = run(&s, &how).unwrap();
        assert!((volume(&p) - 60.0 / 3.0 * (100.0 + 200.0 + 400.0)).abs() < 1e-2);
        // turned as it goes, it holds what it held
        let how = Along {
            twist: &|x| 2.0 * x,
            ..plain(&path)
        };
        let p = run(&s, &how).unwrap();
        assert!((volume(&p) / 6000.0 - 1.0).abs() < 2e-3, "{}", volume(&p));
        // counter-clockwise about the way
        let far = |q: Vec3| {
            let gone = |e: &Arc<Edge>| (e.start - q).length().min((e.end - q).length());
            p.edges().iter().map(gone).fold(f64::MAX, f64::min)
        };
        let (sn, cs) = 2f64.sin_cos();
        assert!(far(v(5.0 * cs - 5.0 * sn, 5.0 * sn + 5.0 * cs, 60.0)) < 1e-6);
        // a size that falls to nothing is said
        let how = Along {
            scale: &|x| 1.0 - 2.0 * x,
            ..plain(&path)
        };
        assert!(matches!(run(&s, &how), Err(AlongError::Size(_))));
    }

    #[test]
    fn the_section_changes_along_the_way() {
        let line = Curve::Line {
            o: v(0.0, 0.0, 0.0),
            dir: v(0.0, 0.0, 30.0),
        };
        let path = [Edge::spanning(
            line,
            v(0.0, 0.0, 0.0),
            v(0.0, 0.0, 30.0),
            0.0,
            1.0,
        )];
        // only its width, by a parabola
        let wide = |x: f64| 10.0 + 24.0 * x * (1.0 - x);
        let section = |x: f64| Ok(on(rect(wide(x), 5.0), vec![], up(0.0)).into());
        let how = Along {
            adaptive: true,
            ..plain(&path)
        };
        let p = sweep_along(&section, &how).unwrap();
        assert!((volume(&p) / (5.0 * 30.0 * (10.0 + 4.0)) - 1.0).abs() < 1e-3);
        let changes = |x: f64| {
            let l = if x < 0.5 {
                rect(5.0, 5.0)
            } else {
                circle([0.0; 2], 3.0, 0.0)
            };
            Ok(on(l, vec![], up(0.0)).into())
        };
        assert_eq!(
            sweep_along(&changes, &how).unwrap_err(),
            AlongError::Changes
        );
    }

    #[test]
    fn a_free_path_gives_sides_as_smooth_as_itself() {
        let pts = [
            v(0.0, 0.0, 0.0),
            v(5.0, 10.0, 30.0),
            v(30.0, 5.0, 50.0),
            v(60.0, 20.0, 40.0),
        ];
        let path = [through(&pts, false, [Some(v(0.0, 0.0, 1.0)), None]).unwrap()];
        let s = on(rect(6.0, 4.0), vec![], up(0.0));
        let p = run(&s, &plain(&path)).unwrap();
        assert_eq!(p.faces.len(), 6);
        let long = crate::wire::length(&[Arc::new(path[0].clone())]);
        // (drawn about the path: Pappus)
        assert!((volume(&p) / (24.0 * long) - 1.0).abs() < 2e-3);
        // too tight a bend for a wide section
        let s = on(rect(120.0, 120.0), vec![], up(0.0));
        assert!(matches!(run(&s, &plain(&path)), Err(AlongError::Tight(_))));
    }

    #[test]
    fn round_a_closed_curve_it_meets_itself() {
        let pts = [
            v(30.0, 0.0, 0.0),
            v(0.0, 25.0, 12.0),
            v(-30.0, 0.0, 0.0),
            v(0.0, -25.0, 9.0),
        ];
        let path = [through(&pts, true, [None; 2]).unwrap()];
        let t = path[0].end_tangents().0;
        let f = Frame::new(pts[0], t, v(1.0, 0.0, 0.0));
        let s = on(rect(4.0, 4.0), vec![], f);
        let p = run(&s, &plain(&path)).unwrap();
        assert_eq!(p.faces.len(), 8);
        let long = crate::wire::length(&[Arc::new(path[0].clone())]);
        assert!((volume(&p) / (16.0 * long) - 1.0).abs() < 2e-3);
        for (_, j) in crate::continuity::joins(&p, 5.0) {
            assert!(
                j.report.angle_deg < 1e-2 && j.report.curvature < 1e-2,
                "{j:?}"
            );
        }
        // a turn that does not come round is refused; a quarter turn of a square meets it, but
        // edge on edge it is another one
        let how = Along {
            twist: &|x| x,
            ..plain(&path)
        };
        assert_eq!(run(&s, &how).unwrap_err(), AlongError::Closed);
    }

    #[test]
    fn a_direction_is_kept_up_and_a_guide_looked_at() {
        // a spiral ramp: the floor of the section stays level
        let pts: Vec<Vec3> = (0..=12)
            .map(|k| {
                let a = 0.4 * k as f64;
                v(40.0 * a.cos(), 40.0 * a.sin(), 3.0 * k as f64)
            })
            .collect();
        let path = [through(&pts, false, [None; 2]).unwrap()];
        let t = path[0].end_tangents().0;
        let x = v(0.0, 0.0, 1.0).cross(t);
        let f = Frame::new(pts[0], t, x);
        let s = on(rect(10.0, 2.0), vec![], f);
        let how = Along {
            hold: Hold::Up(v(0.0, 0.0, 1.0)),
            ..plain(&path)
        };
        let p = run(&s, &how).unwrap();
        for e in p
            .edges()
            .iter()
            .filter(|e| matches!(e.curve, Curve::Line { .. }))
        {
            let d = e.end - e.start;
            // the wide sides lie level
            if d.length() > 5.0 {
                assert!(d.z.abs() < 1e-6, "{d:?}");
            }
        }
        // a guide going away: a disc grows with it
        let line = |a: Vec3, b: Vec3| {
            let dir = b - a;
            Edge::spanning(Curve::Line { o: a, dir }, a, b, 0.0, 1.0)
        };
        let path = [line(v(0.0, 0.0, 0.0), v(0.0, 0.0, 30.0))];
        let guide = [line(v(5.0, 0.0, 0.0), v(10.0, 0.0, 30.0))];
        let how = Along {
            guide: Some((&guide, true)),
            ..plain(&path)
        };
        let p = run(&disc(5.0, up(0.0)), &how).unwrap();
        let want = PI * 30.0 / 3.0 * (25.0 + 50.0 + 100.0);
        assert!((volume(&p) / want - 1.0).abs() < 2e-3);
        let short = [line(v(5.0, 0.0, 0.0), v(10.0, 0.0, 20.0))];
        let how = Along {
            guide: Some((&short, true)),
            ..plain(&path)
        };
        assert!(matches!(
            run(&disc(5.0, up(0.0)), &how),
            Err(AlongError::Guide(_))
        ));
    }

    #[test]
    fn an_open_section_makes_a_surface() {
        let path = [bend(40.0, 1.0)];
        let line = Curve::Line {
            o: v(-5.0, 0.0, 0.0),
            dir: v(10.0, 0.0, 0.0),
        };
        let e = Edge::spanning(line, v(-5.0, 0.0, 0.0), v(5.0, 0.0, 0.0), 0.0, 1.0);
        let shape = Shape {
            loops: vec![vec![e]],
            plane: None,
        };
        let p = sweep_along(&|_| Ok(shape.clone()), &plain(&path)).unwrap();
        assert!(p.is_sheet() && p.faces.len() == 1);
        assert!(
            matches!(p.faces[0].surface, Surface::Plane(_)),
            "in the plane of the bend"
        );
    }
}
