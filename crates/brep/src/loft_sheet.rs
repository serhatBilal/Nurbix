//! Sheet metal between two outlines: a hopper, a square mouth going over into a round one, a
//! channel that widens. The two lie in parallel planes and are of lines and arcs. Where both run
//! the same way they are joined by a straight line, so that the sheet can be laid flat without
//! being stretched: flat pieces along their straight stretches, and between them bends of
//! straight lines (cylinders and cones, right or oblique). Its edges stand square to the sheet.

use crate::developable::Developable;
use crate::geom::{Curve, Frame, NurbsPatch, Surface};
use crate::recognize::form::EdgeForm;
use crate::topo::{CoEdge, Edge, Face, Loop, Part};
use crate::xform::Xform;
use nurbix_nurbs::primitives::make_arc;
use nurbix_nurbs::{NurbsCurve, NurbsSurface, Vec3};
use std::f64::consts::{FRAC_PI_2, PI, TAU};
use std::sync::Arc;

type P2 = [f64; 2];

/// How the sheet is made.
#[derive(Clone, Debug, PartialEq)]
pub struct LoftedSheet {
    pub thickness: f64,
    /// Whether the sheet lies outside of the outlines (to their right, of open ones), or inside.
    pub outside: bool,
    /// The inside radius sharp corners of the outlines are bent with.
    pub radius: f64,
    /// Closed outlines leave a sheet that must be slit: how wide.
    pub gap: f64,
    /// Where the slit is, as a share of the way round the first outline; none: in the middle of
    /// its longest straight stretch.
    pub slit: Option<f64>,
}

impl Default for LoftedSheet {
    fn default() -> Self {
        LoftedSheet {
            thickness: 1.5,
            outside: true,
            radius: 2.0,
            gap: 1.0,
            slit: None,
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub enum LoftedError {
    Values,
    /// Something else than one run of lines and arcs in a plane.
    Outline,
    /// The planes of the outlines are not parallel, or the same.
    Planes,
    /// One of them is closed and the other is not.
    OneClosed,
    /// They do not turn the same way one after another.
    Turns,
    /// A closed outline that turns both ways.
    Dented,
    /// The corners of an outline lie too near each other for the radius.
    Corners,
    /// A bend would be sharper than the sheet is thick: the least radius an outline must have.
    Sharp,
    /// The ends of open outlines point different ways, and the sheet lies on the inner side.
    Ends,
    /// The slit could not be cut.
    Slit,
    Broken,
}

impl std::fmt::Display for LoftedError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            LoftedError::Values => {
                "the thickness, the radius and the slit must be above 0, the slit's place between 0 and 1"
            }
            LoftedError::Outline => "each outline must be one run of lines and arcs in a plane",
            LoftedError::Planes => "the outlines must lie in two parallel planes",
            LoftedError::OneClosed => "one outline is closed and the other is open",
            LoftedError::Turns => {
                "the outlines must turn the same way one after another, or the sheet would have to be stretched"
            }
            LoftedError::Dented => "a closed outline must not turn inwards",
            LoftedError::Corners => "the outline has no room for a corner of this radius",
            LoftedError::Sharp => {
                "an arc of the outline is too small for a sheet of this thickness on its inner side"
            }
            LoftedError::Ends => {
                "the ends of the outlines point different ways: the sheet can only lie on their other side"
            }
            LoftedError::Slit => "the slit could not be cut",
            LoftedError::Broken => "the sheet could not be put together",
        })
    }
}

type R<T> = Result<T, LoftedError>;

fn unit(v: Vec3) -> Vec3 {
    v * (1.0 / v.length().max(1e-300))
}

fn sub(a: P2, b: P2) -> P2 {
    [a[0] - b[0], a[1] - b[1]]
}

fn cross(a: P2, b: P2) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}

fn dot(a: P2, b: P2) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}

fn mix(a: P2, b: P2, s: f64) -> P2 {
    [a[0] + (b[0] - a[0]) * s, a[1] + (b[1] - a[1]) * s]
}

/// The way that points along `th`, and the one to the right of it.
fn way(th: f64) -> P2 {
    [th.cos(), th.sin()]
}

fn right(th: f64) -> P2 {
    [th.sin(), -th.cos()]
}

/// A stretch of an outline: a line (`rho` 0), or an arc about `c`, on its left when `rho` is
/// above 0. The way it runs goes from the angle `th[0]` to `th[1]`, counted on from stretch to
/// stretch.
#[derive(Clone, Copy, Debug)]
struct Run {
    p: P2,
    q: P2,
    th: [f64; 2],
    rho: f64,
    c: P2,
}

impl Run {
    fn line(p: P2, q: P2) -> Run {
        let d = sub(q, p);
        let th = d[1].atan2(d[0]);
        Run {
            p,
            q,
            th: [th, th],
            rho: 0.0,
            c: p,
        }
    }

    fn arc(c: P2, rho: f64, th: [f64; 2]) -> Run {
        let at = |t: f64| [c[0] + rho * right(t)[0], c[1] + rho * right(t)[1]];
        Run {
            p: at(th[0]),
            q: at(th[1]),
            th,
            rho,
            c,
        }
    }

    fn is_line(&self) -> bool {
        self.rho == 0.0
    }

    fn long(&self) -> f64 {
        match self.is_line() {
            true => sub(self.q, self.p)[0].hypot(sub(self.q, self.p)[1]),
            false => ((self.th[1] - self.th[0]) * self.rho).abs(),
        }
    }

    /// The same the other way.
    fn back(&self) -> Run {
        Run {
            p: self.q,
            q: self.p,
            th: [self.th[1] + PI, self.th[0] + PI],
            rho: -self.rho,
            c: self.c,
        }
    }

    fn turned(self, by: f64) -> Run {
        Run {
            th: self.th.map(|t| t + by),
            ..self
        }
    }

    /// It parted at the share `s`.
    fn parted(&self, s: f64) -> [Run; 2] {
        if self.is_line() {
            let m = mix(self.p, self.q, s);
            return [
                Run { q: m, ..*self },
                Run {
                    p: m,
                    c: m,
                    ..*self
                },
            ];
        }
        let m = self.th[0] + (self.th[1] - self.th[0]) * s;
        [
            Run::arc(self.c, self.rho, [self.th[0], m]),
            Run::arc(self.c, self.rho, [m, self.th[1]]),
        ]
    }
}

/// An outline in the plane of `f`, its stretches in order, and whether it closes.
fn outline(edges: &[Edge], f: &Frame, tol: f64) -> R<(Vec<Run>, bool)> {
    let shared: Vec<Arc<Edge>> = edges.iter().cloned().map(Arc::new).collect();
    let mut chains = crate::wire::chains(&shared);
    let (Some(chain), true) = (chains.pop(), chains.is_empty()) else {
        return Err(LoftedError::Outline);
    };
    let flat = |p: Vec3| {
        let l = f.local(p);
        [l.x, l.y]
    };
    let mut runs: Vec<Run> = Vec::new();
    for e in &chain {
        match e.form().ok_or(LoftedError::Outline)? {
            EdgeForm::Line => runs.push(Run::line(flat(e.start), flat(e.end))),
            EdgeForm::Arc {
                centre,
                radius,
                axis,
                sweep,
                ..
            } => {
                if unit(axis).cross(f.z).length() > 1e-6 {
                    return Err(LoftedError::Outline);
                }
                let d = e.end_tangents().0;
                let d = [d.dot(f.x), d.dot(f.y)];
                let (c, th) = (flat(centre), d[1].atan2(d[0]));
                let left = cross(d, sub(c, flat(e.start))) > 0.0;
                let rho = if left { radius } else { -radius };
                let to = th + if left { sweep.abs() } else { -sweep.abs() };
                runs.push(Run::arc(c, rho, [th, to]));
            }
        }
    }
    runs.retain(|r| r.long() > tol);
    let (Some(first), Some(last)) = (runs.first(), runs.last()) else {
        return Err(LoftedError::Outline);
    };
    let d = sub(first.p, last.q);
    let closed = d[0].hypot(d[1]) < 10.0 * tol;
    Ok((runs, closed))
}

/// How far the outline turns from the end of `a` to the beginning of `b`.
fn corner(a: &Run, b: &Run) -> f64 {
    let d = (b.th[0] - a.th[1]).rem_euclid(TAU);
    if d > PI {
        d - TAU
    } else {
        d
    }
}

/// The corner from `a` to `b` rounded with the radius `r`.
fn rounded(a: &mut Run, b: &mut Run, turn: f64, r: f64) -> Option<Run> {
    let left = turn.signum();
    // the centre lies `r` to the inner side of both
    #[derive(Clone, Copy)]
    enum Track {
        Line(P2, P2),
        Circle(P2, f64),
    }
    let track = |x: &Run| -> Option<Track> {
        if x.is_line() {
            let n = right(x.th[0]);
            let o = [x.p[0] - n[0] * r * left, x.p[1] - n[1] * r * left];
            return Some(Track::Line(o, way(x.th[0])));
        }
        let rest = x.rho - r * left;
        (rest * x.rho > 0.0).then_some(Track::Circle(x.c, rest.abs()))
    };
    let on_line = |o: P2, d: P2, c: P2, r: f64| -> Vec<P2> {
        let m = dot(sub(c, o), d);
        let foot = [o[0] + d[0] * m, o[1] + d[1] * m];
        let h = r * r - dot(sub(foot, c), sub(foot, c));
        if h < 0.0 {
            return Vec::new();
        }
        [-h.sqrt(), h.sqrt()]
            .map(|s| [foot[0] + d[0] * s, foot[1] + d[1] * s])
            .to_vec()
    };
    let centres: Vec<P2> = match (track(a)?, track(b)?) {
        (Track::Line(o, d), Track::Line(p, e)) => {
            let s = cross(sub(p, o), e) / cross(d, e);
            vec![[o[0] + d[0] * s, o[1] + d[1] * s]]
        }
        (Track::Line(o, d), Track::Circle(c, r)) | (Track::Circle(c, r), Track::Line(o, d)) => {
            on_line(o, d, c, r)
        }
        (Track::Circle(c, r), Track::Circle(e, q)) => {
            let (d, far) = (sub(e, c), sub(e, c)[0].hypot(sub(e, c)[1]));
            if far < 1e-12 {
                return None;
            }
            // (the line through where they meet)
            let m = (far * far + r * r - q * q) / (2.0 * far);
            let o = [c[0] + d[0] * m / far, c[1] + d[1] * m / far];
            on_line(o, [-d[1] / far, d[0] / far], c, r)
        }
    };
    let at = a.q;
    let centre = (centres.into_iter())
        .min_by(|p, q| dot(sub(*p, at), sub(*p, at)).total_cmp(&dot(sub(*q, at), sub(*q, at))))?;
    // where it touches them, as shares of their length
    let share = |x: &Run| -> Option<f64> {
        let s = if x.is_line() {
            dot(sub(centre, x.p), way(x.th[0])) / x.long()
        } else {
            let out = sub(centre, x.c);
            let m = out.map(|v| v / x.rho);
            let th = m[0].atan2(-m[1]);
            let (from, whole) = (x.th[0], x.th[1] - x.th[0]);
            let d = ((th - from) * whole.signum()).rem_euclid(TAU);
            d / whole.abs()
        };
        (s > 1e-9 && s < 1.0 - 1e-9).then_some(s)
    };
    let (s, t) = (share(a)?, share(b)?);
    *a = a.parted(s)[0];
    *b = b.parted(t)[1];
    let from = a.th[1];
    let th = [from, from + corner(a, b)];
    Some(Run::arc(centre, r * left, th))
}

/// The outline with its corners rounded for the sheet on its right (`outside`) or left, and its
/// angles counted on from stretch to stretch.
fn bendable(runs: Vec<Run>, closed: bool, how: &LoftedSheet) -> R<Vec<Run>> {
    // (a stretch closed by itself, a circle, has no corner)
    let mut runs = runs;
    let n = runs.len();
    let mut corners: Vec<Option<Run>> = vec![None; n];
    let last = if closed { n } else { n - 1 };
    for i in 0..last {
        let j = (i + 1) % n;
        let turn = corner(&runs[i], &runs[j]);
        if turn.abs() < 1e-6 {
            continue;
        }
        if turn.abs() > PI - 1e-6 || i == j {
            return Err(LoftedError::Corners);
        }
        let inner = (turn > 0.0) == how.outside;
        let r = how.radius + if inner { 0.0 } else { how.thickness };
        let (mut a, mut b) = (runs[i], runs[j]);
        let made = rounded(&mut a, &mut b, turn, r).ok_or(LoftedError::Corners)?;
        (runs[i], runs[j], corners[i]) = (a, b, Some(made));
    }
    let mut out: Vec<Run> = Vec::new();
    for (r, c) in runs.into_iter().zip(corners) {
        for x in [Some(r), c].into_iter().flatten() {
            // (an outline drawn smooth is smooth but for its last digits)
            let by = out.last().map_or(0.0, |last| last.th[1] - x.th[0]);
            out.push(x.turned(by));
        }
    }
    Ok(out)
}

/// The angles (counted towards `left`) at which the outline turns the other way.
fn bends(runs: &[Run]) -> Vec<(f64, f64)> {
    let mut out: Vec<(f64, f64)> = Vec::new();
    for r in runs.iter().filter(|r| !r.is_line()) {
        let left = r.rho.signum();
        if out.last().is_none_or(|b| b.0 != left) {
            out.push((left, r.th[0]));
        }
    }
    out
}

/// Where an outline is while its way points along one angle after another within a stretch that
/// turns one way.
struct Walked<'a> {
    runs: &'a [Run],
    left: f64,
}

impl Walked<'_> {
    /// The arc it is on from the angle `a` on to `b`, or the end it waits at.
    fn over(&self, a: f64, b: f64) -> R<Track> {
        let m = 0.5 * (a + b) * self.left;
        for r in self.runs.iter().filter(|r| !r.is_line()) {
            let [from, to] = r.th.map(|t| t * self.left);
            if m > from && m < to {
                return Ok(Track { c: r.c, rho: r.rho });
            }
        }
        let (first, last) = (self.runs[0], self.runs[self.runs.len() - 1]);
        let waits = |p: P2| Ok(Track { c: p, rho: 0.0 });
        if m <= first.th[0] * self.left {
            waits(first.p)
        } else if m >= last.th[1] * self.left {
            waits(last.q)
        } else {
            Err(LoftedError::Broken)
        }
    }

    /// The straight stretch it runs along at the angle `a`.
    fn straight(&self, a: f64) -> Option<[P2; 2]> {
        let on = |r: &&Run| r.is_line() && (r.th[0] - a).abs() < 1e-7;
        let first = self.runs.iter().find(on)?;
        let last = self.runs.iter().rfind(on)?;
        Some([first.p, last.q])
    }
}

#[derive(Clone, Copy, Debug)]
struct Track {
    c: P2,
    rho: f64,
}

impl Track {
    fn at(&self, th: f64) -> P2 {
        let n = right(th);
        [self.c[0] + n[0] * self.rho, self.c[1] + n[1] * self.rho]
    }
}

/// A piece of the sheet between two of its straight lines.
#[derive(Clone, Copy, Debug)]
enum Piece {
    /// Flat: along straight stretches of one outline or both.
    Flat,
    /// Bent, along these two arcs (or points).
    Bent([Track; 2]),
}

/// A straight line of the sheet: where it stands on the two outlines, and which way they run.
#[derive(Clone, Copy, Debug)]
struct Station {
    ends: [P2; 2],
    th: f64,
}

/// The pieces one after another, and the lines between them.
fn pieces(a: &[Run], b: &[Run]) -> R<(Vec<Station>, Vec<Piece>)> {
    // the stretches that turn one way, matched
    let (ta, tb) = (bends(a), bends(b));
    let mut parts: Vec<(f64, [&[Run]; 2])> = Vec::new();
    if ta.is_empty() || tb.is_empty() {
        let left = ta.first().or(tb.first()).map_or(1.0, |t| t.0);
        if ta.len() > 1 || tb.len() > 1 {
            return Err(LoftedError::Turns);
        }
        parts.push((left, [a, b]));
    } else {
        if ta.len() != tb.len() {
            return Err(LoftedError::Turns);
        }
        let mut rest = [a, b];
        for (i, (x, y)) in ta.iter().zip(&tb).enumerate() {
            if x.0 != y.0 {
                return Err(LoftedError::Turns);
            }
            let Some(next) = ta.get(i + 1) else {
                parts.push((x.0, rest));
                break;
            };
            // both turn round at the same angle
            if (next.1 - tb[i + 1].1).abs() > 1e-6 {
                return Err(LoftedError::Turns);
            }
            let mut here = rest;
            for r in 0..2 {
                let other = |s: &Run| !s.is_line() && s.rho.signum() != x.0;
                let n = rest[r].iter().position(other).ok_or(LoftedError::Turns)?;
                here[r] = &rest[r][..n];
                rest[r] = &rest[r][n..];
            }
            parts.push((x.0, here));
        }
    }
    let (mut stations, mut made): (Vec<Station>, Vec<Piece>) = (Vec::new(), Vec::new());
    for (left, runs) in parts {
        let on = runs.map(|runs| Walked { runs, left });
        // every angle at which something begins or ends
        let mut at: Vec<f64> = (runs.iter().flat_map(|r| r.iter()))
            .flat_map(|r| r.th)
            .collect();
        at.sort_by(|p, q| (p * left).total_cmp(&(q * left)));
        at.dedup_by(|p, q| (*p - *q).abs() < 1e-7);
        for (i, &th) in at.iter().enumerate() {
            let lines = on.each_ref().map(|w| w.straight(th));
            let before = i.checked_sub(1).map(|k| at[k]);
            let after = at.get(i + 1).copied();
            // where each stands at this angle: along its line, or on its arc
            let stands = |k: usize| -> R<[P2; 2]> {
                if let Some(l) = lines[k] {
                    return Ok(l);
                }
                let p = match (before, after) {
                    (Some(b), _) => on[k].over(b, th)?.at(th),
                    (_, Some(a)) => on[k].over(th, a)?.at(th),
                    _ => return Err(LoftedError::Outline),
                };
                Ok([p, p])
            };
            let (p, q) = (stands(0)?, stands(1)?);
            if stations.is_empty() {
                let ends = [p[0], q[0]];
                stations.push(Station { ends, th });
            }
            if lines.iter().any(Option::is_some) {
                let ends = [p[1], q[1]];
                stations.push(Station { ends, th });
                made.push(Piece::Flat);
            }
            let Some(next) = after else { continue };
            let tracks = [on[0].over(th, next)?, on[1].over(th, next)?];
            if tracks.iter().all(|t| t.rho == 0.0) {
                return Err(LoftedError::Turns);
            }
            // (half a turn at the most in one piece)
            let n = ((next - th).abs() / PI - 1e-9).ceil().max(1.0) as usize;
            for k in 1..=n {
                let th = th + (next - th) * k as f64 / n as f64;
                let ends = tracks.map(|t| t.at(th));
                stations.push(Station { ends, th });
                made.push(Piece::Bent(tracks));
            }
        }
    }
    Ok((stations, made))
}

/// The sheet between the planes `z = 0` and `z = h` of a frame.
struct Between {
    f: Frame,
    h: f64,
    /// The thickness, below 0 to the left of the outlines.
    t: f64,
    tol: f64,
}

impl Between {
    fn at(&self, p: P2, k: usize) -> Vec3 {
        self.f.at(p[0], p[1], k as f64 * self.h)
    }

    /// The normal of the sheet along the line from `a` to `b` where the outlines run along `th`:
    /// to their right.
    fn normal(&self, [a, b]: [P2; 2], th: f64) -> Vec3 {
        let (t, r) = (way(th), right(th));
        unit(
            self.f.x * (r[0] * self.h)
                + self.f.y * (r[1] * self.h)
                + self.f.z * cross(t, sub(b, a)),
        )
    }

    /// A curve over the parameters 0 to 1 while the angle goes from `a` to `b`.
    fn fitted(&self, [a, b]: [f64; 2], n: usize, at: &dyn Fn(f64) -> Vec3) -> R<NurbsCurve> {
        let params: Vec<f64> = (0..=n).map(|i| i as f64 / n as f64).collect();
        let points: Vec<Vec3> = params.iter().map(|s| at(a + (b - a) * s)).collect();
        nurbix_nurbs::fit::interpolate_curve_at(&points, &params, 5)
            .map_err(|_| LoftedError::Broken)
    }

    /// The arc of `track` in plane `k` from the angle `a` to `b`, or none where it is a point.
    fn arc(&self, track: &Track, k: usize, [a, b]: [f64; 2]) -> R<Option<NurbsCurve>> {
        if track.rho == 0.0 {
            return Ok(None);
        }
        // (from its centre the point lies to the right of the way, or to the left)
        let side = |th: f64| {
            let r = right(th).map(|v| v * track.rho.signum());
            self.f.x * r[0] + self.f.y * r[1]
        };
        let (x, turn) = (side(a), (b - a).signum());
        let y = side(a + FRAC_PI_2 * turn);
        make_arc(
            self.at(track.c, k),
            x,
            y,
            track.rho.abs(),
            0.0,
            (b - a).abs(),
        )
        .map(Some)
        .map_err(|_| LoftedError::Broken)
    }
}

fn line(a: Vec3, b: Vec3) -> Arc<Edge> {
    Arc::new(Edge::new(Curve::Line { o: a, dir: b - a }, a, b, true))
}

/// The surface of the lines between two curves over the same parameters.
fn ruled(a: &NurbsCurve, b: &NurbsCurve) -> R<Surface> {
    let net = (a.control_points().iter())
        .zip(b.control_points())
        .flat_map(|(p, q)| [*p, *q])
        .collect();
    let knots = (a.knots().to_vec(), vec![0.0, 0.0, 1.0, 1.0]);
    let size = (a.control_points().len(), 2);
    let s = NurbsSurface::from_homogeneous((a.degree(), 1), knots, size, net);
    s.map(|s| Surface::Nurbs(NurbsPatch::new(Arc::new(s))))
        .map_err(|_| LoftedError::Broken)
}

/// A curve that stays in one point, over the parameters of `like`.
fn waiting(p: Vec3, like: &NurbsCurve) -> R<NurbsCurve> {
    let net: Vec<_> = like.control_points().iter().map(|c| c.w).collect();
    NurbsCurve::new(
        like.degree(),
        like.knots().to_vec(),
        &vec![p; net.len()],
        &net,
    )
    .map_err(|_| LoftedError::Broken)
}

/// The face within a ring of edges (its sense and theirs are put right afterwards).
fn face(surface: Surface, ring: Vec<(Arc<Edge>, bool)>) -> Face {
    Face {
        surface,
        same_sense: true,
        loops: vec![Loop {
            coedges: (ring.into_iter())
                .map(|(edge, forward)| CoEdge { edge, forward })
                .collect(),
        }],
    }
}

/// The sheet from the outline of the curves `a` to that of the curves `b`.
pub fn lofted_sheet(a: &[Edge], b: &[Edge], how: &LoftedSheet) -> R<Part> {
    let t = how.thickness;
    let slit = how.slit.is_none_or(|s| (0.0..=1.0).contains(&s));
    if !(t > 0.0 && how.radius > 0.0 && how.gap > 0.0 && slit) {
        return Err(LoftedError::Values);
    }
    if a.is_empty() || b.is_empty() {
        return Err(LoftedError::Outline);
    }
    // the planes
    let shared =
        |edges: &[Edge]| -> Vec<Arc<Edge>> { edges.iter().cloned().map(Arc::new).collect() };
    let normals = [a, b].map(|e| crate::wire::normal_of(&shared(e)));
    let z = normals[0].or(normals[1]).ok_or(LoftedError::Planes)?;
    let points = |edges: &[Edge]| -> Vec<Vec3> {
        let some = |e: &Edge| {
            let (p, q) = e.range();
            (0..=8)
                .map(|i| e.curve.point(p + (q - p) * i as f64 / 8.0))
                .collect::<Vec<_>>()
        };
        edges.iter().flat_map(some).collect()
    };
    let (pa, pb) = (points(a), points(b));
    let size = (pa.iter().chain(&pb))
        .map(|p| (*p - pa[0]).length())
        .fold(0.0, f64::max);
    let tol = 1e-7 * size;
    let level = |all: &[Vec3]| all.iter().all(|p| (*p - all[0]).dot(z).abs() < 100.0 * tol);
    let high = (pb[0] - pa[0]).dot(z);
    if !level(&pa) || !level(&pb) || high.abs() < 1e-3 * size {
        return Err(LoftedError::Planes);
    }
    let z = z * high.signum();
    let x = if z.x.abs() < 0.9 {
        Vec3::new(1.0, 0.0, 0.0)
    } else {
        Vec3::new(0.0, 1.0, 0.0)
    };
    let f = Frame::new(pa[0], z, x);
    let ((ra, ca), (rb, cb)) = (outline(a, &f, tol)?, outline(b, &f, tol)?);
    if ca != cb {
        return Err(LoftedError::OneClosed);
    }
    let on = Between {
        f,
        h: high.abs(),
        t: if how.outside { t } else { -t },
        tol,
    };
    let back = |runs: &[Run]| -> Vec<Run> { runs.iter().rev().map(Run::back).collect() };
    if ca {
        // both round to the left, the sheet cut open where the slit comes
        let round = |runs: Vec<Run>| -> R<Vec<Run>> {
            let twice: f64 = (runs.iter())
                .map(|r| {
                    let turn = r.th[1] - r.th[0];
                    cross(r.p, r.q) + r.rho * r.rho * (turn - turn.sin())
                })
                .sum();
            let runs = if twice < 0.0 { back(&runs) } else { runs };
            let runs = bendable(runs, true, how)?;
            if runs.iter().any(|r| r.rho < 0.0) {
                return Err(LoftedError::Dented);
            }
            Ok(runs)
        };
        let (ra, rb) = (round(ra)?, round(rb)?);
        let (ra, rb) = opened(ra, rb, how.slit)?;
        let part = on.sheet(&ra, &rb, true)?;
        return on.slit(part, &ra, &rb, how.gap);
    }
    let first = bendable(ra, false, how)?;
    // the second runs as the first does
    let mut best: Option<(f64, Vec<Run>)> = None;
    for runs in [rb.clone(), back(&rb)] {
        let Ok(runs) = bendable(runs, false, how) else {
            continue;
        };
        let begins = |r: &[Run]| r.first().map_or(0.0, |r| r.th[0]);
        let ends = |r: &[Run]| r.last().map_or(0.0, |r| r.th[1]);
        let by = ((begins(&first) - begins(&runs)) / TAU).round() * TAU;
        let runs: Vec<Run> = runs.into_iter().map(|r| r.turned(by)).collect();
        let off = (begins(&first) - begins(&runs)).abs() + (ends(&first) - ends(&runs)).abs();
        let same = bends(&first)
            .iter()
            .map(|b| b.0)
            .eq(bends(&runs).iter().map(|b| b.0));
        let off = if same { off } else { off + 100.0 };
        if best.as_ref().is_none_or(|b| off < b.0) {
            best = Some((off, runs));
        }
    }
    let (_, second) = best.ok_or(LoftedError::Corners)?;
    on.sheet(&first, &second, false)
}

/// Two closed outlines made to begin at the slit: at the share `at` of the way round the first,
/// or in the middle of the longest straight stretch.
fn opened(a: Vec<Run>, b: Vec<Run>, at: Option<f64>) -> R<(Vec<Run>, Vec<Run>)> {
    let long = |runs: &[Run]| runs.iter().map(Run::long).sum::<f64>();
    let longest = |runs: &[Run]| -> Option<usize> {
        let straight = (0..runs.len()).filter(|i| runs[*i].is_line());
        straight.max_by(|i, j| runs[*i].long().total_cmp(&(runs[*j].long() * (1.0 + 1e-9))))
    };
    // begins `runs` in stretch `i` at the share `s` of it
    let begun = |runs: &[Run], i: usize, s: f64| -> Vec<Run> {
        let n = runs.len();
        let [end, start] = runs[i].parted(s);
        let mut out = vec![start];
        out.extend((1..n).map(|k| runs[(i + k) % n]));
        out.push(end);
        out.retain(|r| r.is_line() && r.long() > 0.0 || r.th[0] != r.th[1]);
        let mut last: Option<f64> = None;
        for r in &mut out {
            let by = last.map_or(0.0, |t| ((t - r.th[0]) / TAU).round() * TAU);
            *r = r.turned(by);
            last = Some(r.th[1]);
        }
        out
    };
    // the stretch that runs along the angle `th`, and where in it: in the share `s` of a line
    let along = |runs: &[Run], th: f64, s: f64| -> Option<(usize, f64)> {
        let off = |r: &Run| (th - r.th[0]).rem_euclid(TAU);
        let straight = |r: &Run| r.is_line() && off(r).min(TAU - off(r)) < 1e-7;
        if let Some(i) = runs.iter().position(straight) {
            return Some((i, s));
        }
        let over = |r: &Run| !r.is_line() && off(r) <= r.th[1] - r.th[0] + 1e-9;
        let i = runs.iter().position(over)?;
        Some((
            i,
            (off(&runs[i]) / (runs[i].th[1] - runs[i].th[0])).clamp(0.0, 1.0),
        ))
    };
    let (i, s) = match at {
        Some(at) => {
            let mut left = at.rem_euclid(1.0) * long(&a);
            let mut found = (a.len() - 1, 1.0);
            for (i, r) in a.iter().enumerate() {
                if left <= r.long() {
                    found = (i, left / r.long());
                    break;
                }
                left -= r.long();
            }
            found
        }
        None => match (longest(&a), longest(&b)) {
            (Some(i), _) => (i, 0.5),
            (None, Some(j)) => along(&a, b[j].th[0], 0.5).ok_or(LoftedError::Turns)?,
            (None, None) => (0, 0.0),
        },
    };
    let th = a[i].th[0] + (a[i].th[1] - a[i].th[0]) * s;
    let (j, r) = along(&b, th, if a[i].is_line() { s } else { 0.5 }).ok_or(LoftedError::Turns)?;
    let (first, second) = (begun(&a, i, s), begun(&b, j, r));
    let by = ((first[0].th[0] - second[0].th[0]) / TAU).round() * TAU;
    Ok((first, second.into_iter().map(|r| r.turned(by)).collect()))
}

impl Between {
    /// The sheet along two outlines that run the same way; `closed` joins its end to its start.
    fn sheet(&self, a: &[Run], b: &[Run], closed: bool) -> R<Part> {
        let (mut stations, pieces) = pieces(a, b)?;
        let n = pieces.len();
        if closed {
            // (the last line is the first)
            let ends = [&stations[0], &stations[n]].map(|s| s.ends.map(|p| p));
            let off = |k: usize| sub(ends[0][k], ends[1][k]);
            if (0..2).any(|k| off(k)[0].hypot(off(k)[1]) > 100.0 * self.tol) {
                return Err(LoftedError::Turns);
            }
            stations.pop();
        }
        let m = stations.len();
        let normals: Vec<Vec3> = stations.iter().map(|s| self.normal(s.ends, s.th)).collect();
        let near: Vec<[Vec3; 2]> = (stations.iter())
            .map(|s| [0, 1].map(|k| self.at(s.ends[k], k)))
            .collect();
        let far: Vec<[Vec3; 2]> = (near.iter().zip(&normals))
            .map(|(p, n)| p.map(|p| p + *n * self.t))
            .collect();
        // the lines: along the sheet on both of its sides, and across it at both of its edges
        let rulings: Vec<[Arc<Edge>; 2]> = (near.iter().zip(&far))
            .map(|(p, q)| [line(p[0], p[1]), line(q[0], q[1])])
            .collect();
        let across: Vec<[Arc<Edge>; 2]> = (near.iter().zip(&far))
            .map(|(p, q)| [line(p[0], q[0]), line(p[1], q[1])])
            .collect();
        let flat = |o: Vec3, n: Vec3, x: Vec3| Surface::Plane(Frame::new(o, n, x));
        let mut faces = Vec::new();
        for (i, piece) in pieces.iter().enumerate() {
            let j = (i + 1) % m;
            // the edges between the two lines, on both sides and at both ends; and the surfaces
            let mut rails: [[Option<Arc<Edge>>; 2]; 2] = Default::default();
            let mut sides: Vec<Surface> = Vec::new();
            let mut ends: Vec<Option<Surface>> = Vec::new();
            match piece {
                Piece::Flat => {
                    let along = (0..2).map(|k| near[j][k] - near[i][k]);
                    let along = along.reduce(|a, b| if b.length() > a.length() { b } else { a });
                    let along = along.ok_or(LoftedError::Broken)?;
                    for (s, side) in [&near, &far].into_iter().enumerate() {
                        sides.push(flat(side[i][0], normals[i], along));
                        for k in 0..2 {
                            if (side[i][k] - side[j][k]).length() > self.tol {
                                rails[s][k] = Some(line(side[i][k], side[j][k]));
                            }
                        }
                    }
                    for k in 0..2 {
                        let n = along.cross(normals[i]);
                        ends.push(rails[0][k].is_some().then(|| flat(near[i][k], n, along)));
                    }
                }
                Piece::Bent(tracks) => {
                    let th = {
                        // (the last line of a closed one is the first a turn on)
                        let to = stations[j].th;
                        let turn = if closed && j == 0 { TAU } else { 0.0 };
                        [stations[i].th, to + turn]
                    };
                    self.bent(
                        tracks,
                        th,
                        [&near, &far],
                        (i, j),
                        &mut rails,
                        &mut sides,
                        &mut ends,
                    )?;
                }
            }
            for (s, surface) in sides.into_iter().enumerate() {
                let mut ring = Vec::new();
                ring.extend(rails[s][0].clone().map(|e| (e, true)));
                ring.push((rulings[j][s].clone(), true));
                ring.extend(rails[s][1].clone().map(|e| (e, false)));
                ring.push((rulings[i][s].clone(), false));
                faces.push(face(surface, ring));
            }
            for (k, surface) in ends.into_iter().enumerate() {
                let Some(surface) = surface else { continue };
                let mut ring = Vec::new();
                ring.extend(rails[0][k].clone().map(|e| (e, true)));
                ring.push((across[j][k].clone(), true));
                ring.extend(rails[1][k].clone().map(|e| (e, false)));
                ring.push((across[i][k].clone(), false));
                faces.push(face(surface, ring));
            }
        }
        if !closed {
            for i in [0, m - 1] {
                let along = near[i][1] - near[i][0];
                let surface = flat(near[i][0], along.cross(normals[i]), along);
                faces.push(face(
                    surface,
                    vec![
                        (rulings[i][0].clone(), true),
                        (across[i][1].clone(), true),
                        (rulings[i][1].clone(), false),
                        (across[i][0].clone(), false),
                    ],
                ));
            }
        }
        let mut part = Part {
            faces,
            ..Default::default()
        };
        crate::sew::orient(&mut part);
        Ok(part)
    }

    /// The edges and surfaces of a bent piece.
    #[allow(clippy::too_many_arguments)] // (what it fills in)
    fn bent(
        &self,
        tracks: &[Track; 2],
        th: [f64; 2],
        [near, far]: [&[[Vec3; 2]]; 2],
        (i, j): (usize, usize),
        rails: &mut [[Option<Arc<Edge>>; 2]; 2],
        sides: &mut Vec<Surface>,
        ends: &mut Vec<Option<Surface>>,
    ) -> R<()> {
        let left = (th[1] - th[0]).signum();
        let normal = |a: f64| self.normal([tracks[0].at(a), tracks[1].at(a)], a);
        let point = |k: usize, a: f64| self.at(tracks[k].at(a), k);
        // the other side must run on the way the near one does
        for (s, k) in (0..=16).flat_map(|s| [(s, 0), (s, 1)]) {
            let a = th[0] + (th[1] - th[0]) * s as f64 / 16.0;
            let step = 1e-5 * left;
            let n = normal(a);
            let along = unit(point(1, a) - point(0, a));
            let over = {
                let t = way(a);
                let over = n.cross(along);
                let t = self.f.x * t[0] + self.f.y * t[1];
                over * over.dot(t).signum()
            };
            let turn = (normal(a + step) - normal(a - step)).dot(over) / (2.0 * step.abs());
            let near = (point(k, a + step) - point(k, a - step)).dot(over) / (2.0 * step.abs());
            let far = near + turn * self.t;
            // (the way over the sheet on the outline and on its other side for each radian)
            if turn * self.t < 0.0 && far < 1e-3 * self.t.abs() {
                return Err(match tracks[k].rho == 0.0 {
                    true => LoftedError::Ends,
                    false => LoftedError::Sharp,
                });
            }
        }
        // about one axis square to the planes all of it is round
        let apart = sub(tracks[0].c, tracks[1].c);
        let right_one = apart[0].hypot(apart[1]) < self.tol && tracks.iter().all(|t| t.rho != 0.0);
        let mid = {
            let r = right(0.5 * (th[0] + th[1]));
            (self.f.x * r[0] + self.f.y * r[1]) * left
        };
        let axis = |k: usize| self.at(tracks[k].c, k);
        let round = |a: Vec3, b: Vec3| {
            crate::sweep::revolved(&Curve::Line { o: a, dir: b - a }, axis(0), self.f.z, mid)
        };
        let circle = |a: Vec3, b: Vec3| {
            let o = axis(0) + self.f.z * (a - axis(0)).dot(self.f.z);
            let frame = Frame::new(o, self.f.z * left, a - o);
            let radius = (a - o).length();
            Arc::new(Edge::new(Curve::Circle { frame, radius }, a, b, true))
        };
        if right_one {
            for (s, side) in [near, far].into_iter().enumerate() {
                sides.push(round(side[i][0], side[i][1]));
                for k in 0..2 {
                    rails[s][k] = Some(circle(side[i][k], side[j][k]));
                }
            }
            for k in 0..2 {
                ends.push(Some(round(near[i][k], far[i][k])));
            }
            return Ok(());
        }
        // the near side: lines between two arcs
        let arcs = [0, 1].map(|k| self.arc(&tracks[k], k, th));
        let [a, b] = arcs;
        let (a, b) = (a?, b?);
        let (a, b) = match (a, b) {
            (Some(a), Some(b)) => (a, b),
            (Some(a), None) => (a.clone(), waiting(point(1, th[0]), &a)?),
            (None, Some(b)) => (waiting(point(0, th[0]), &b)?, b),
            _ => return Err(LoftedError::Broken),
        };
        sides.push(ruled(&a, &b)?);
        for k in 0..2 {
            if tracks[k].rho != 0.0 {
                let o = axis(k);
                let frame = Frame::new(o, self.f.z * left, near[i][k] - o);
                let radius = tracks[k].rho.abs();
                let e = Edge::new(
                    Curve::Circle { frame, radius },
                    near[i][k],
                    near[j][k],
                    true,
                );
                rails[0][k] = Some(Arc::new(e));
            }
        }
        // the far one: the same lines moved along the normal
        let mut n = 8 + (32.0 * (th[1] - th[0]).abs() / FRAC_PI_2).ceil() as usize;
        let far_at = |k: usize, a: f64| point(k, a) + normal(a) * self.t;
        let curves = loop {
            let [a, b] = [0, 1].map(|k| self.fitted(th, n, &|x| far_at(k, x)));
            let made = [a?, b?];
            let off = (0..n)
                .flat_map(|i| [(i, 0), (i, 1)])
                .map(|(i, k)| {
                    let s = (i as f64 + 0.5) / n as f64;
                    (made[k].point_at(s) - far_at(k, th[0] + (th[1] - th[0]) * s)).length()
                })
                .fold(0.0, f64::max);
            if off < 0.01 * self.tol || n >= 256 {
                break made;
            }
            n *= 2;
        };
        sides.push(ruled(&curves[0], &curves[1])?);
        for k in 0..2 {
            let c = Curve::Nurbs(Arc::new(curves[k].clone()));
            let e = Edge::spanning(c, far[i][k], far[j][k], 0.0, 1.0);
            rails[1][k] = Some(Arc::new(e));
            let foot = self.fitted(th, n, &|x| point(k, x))?;
            ends.push(Some(ruled(&foot, &curves[k])?));
        }
        // (it must be one that can be laid flat, or the lines do not match)
        let laid = [&sides[0], &sides[1]].into_iter().all(|s| match s {
            Surface::Nurbs(p) => Developable::of(p.inner()).is_some() || s.plain().is_some(),
            _ => true,
        });
        if laid {
            Ok(())
        } else {
            Err(LoftedError::Turns)
        }
    }

    /// The closed sheet cut open along its first line.
    fn slit(&self, part: Part, a: &[Run], b: &[Run], gap: f64) -> R<Part> {
        let ends = [a[0].p, b[0].p];
        let n = self.normal(ends, a[0].th[0]) * self.t.signum();
        let [p, q] = [0, 1].map(|k| self.at(ends[k], k));
        let (along, long, t) = (unit(q - p), (q - p).length(), self.t.abs());
        let over = n.cross(along);
        let beyond = 2.0 * t + gap;
        let o = p - along * beyond - n * t - over * (0.5 * gap);
        let block = crate::primitives::box_part(long + 2.0 * beyond, gap, 3.0 * t);
        // (along, over, n: right-handed as along × (n × along) = n)
        let frame = Frame {
            o,
            x: along,
            y: over,
            z: n,
        };
        let tool = block.transformed(&Xform::from_frames(&Frame::world(), &frame));
        let cut = crate::boolean(&part, &tool, nurbix_mesh::csg::BoolOp::Subtract);
        let cut = cut.map_err(|_| LoftedError::Slit)?;
        let whole = crate::sew::components(&cut.faces).len() == 1;
        if !whole || cut.faces.iter().any(Face::is_mesh) {
            return Err(LoftedError::Slit);
        }
        Ok(cut)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bend_rule::BendRule;
    use crate::unfold::{main_face, unfold, unfold_in, Unfolded};
    use nurbix_mesh::TriMesh;

    fn polygon(corners: &[P2], z: f64, closed: bool) -> Vec<Edge> {
        let p = |c: &P2| Vec3::new(c[0], c[1], z);
        let n = corners.len();
        (0..if closed { n } else { n - 1 })
            .map(|i| (*line(p(&corners[i]), p(&corners[(i + 1) % n]))).clone())
            .collect()
    }

    fn square(a: f64, z: f64) -> Vec<Edge> {
        polygon(&[[-a, -a], [a, -a], [a, a], [-a, a]], z, true)
    }

    fn arc(c: Vec3, r: f64, from: f64, to: f64) -> Edge {
        let frame = Frame::new(c, Vec3::new(0.0, 0.0, 1.0), Vec3::new(1.0, 0.0, 0.0));
        let at = |a: f64| frame.at(r * a.cos(), r * a.sin(), 0.0);
        let same = to > from;
        Edge::new(Curve::Circle { frame, radius: r }, at(from), at(to), same)
    }

    fn circle(r: f64, z: f64) -> Vec<Edge> {
        vec![arc(Vec3::new(0.0, 0.0, z), r, 0.0, TAU)]
    }

    fn mesh(p: &Part) -> TriMesh {
        let mut params = crate::TessParams::for_part(p);
        (params.deflection, params.max_angle) = (1e-4, 0.02);
        let (mut mesh, report) = crate::tessellate_part(p, &params);
        assert_eq!(report.failed_faces, 0);
        mesh.weld(1e-7 * p.bounds().map_or(1.0, |(a, b)| (b - a).length()));
        mesh
    }

    /// The part closes, and with the layer in the middle keeping its length the flat sheet has
    /// its volume.
    fn holds(p: &Part, t: f64) -> Unfolded {
        let m = mesh(p);
        assert!(m.is_watertight(), "it closes");
        let v = m.signed_volume();
        assert!(v > 0.0, "{v}");
        let flat = unfold(p, main_face(p).unwrap(), &BendRule::K(0.5)).unwrap();
        assert!((flat.thickness - t).abs() < 1e-6);
        let w = mesh(&flat.part().unwrap()).signed_volume();
        // (a slit at a corner does not stand square to the sheet: its side counts)
        assert!((v - w).abs() < 6e-4 * v, "{v} {w}");
        assert!(flat.left_out < 1e-2, "{}", flat.left_out);
        flat
    }

    #[test]
    fn a_square_goes_over_into_a_round() {
        for outside in [true, false] {
            for slit in [None, Some(0.3), Some(0.247)] {
                let how = LoftedSheet {
                    outside,
                    slit,
                    ..LoftedSheet::default()
                };
                let made = lofted_sheet(&square(50.0, 0.0), &circle(25.0, 60.0), &how);
                let flat = holds(made.as_ref().unwrap(), how.thickness);
                assert!(flat.bends.len() >= 4, "{}", flat.bends.len());
                // in strokes: as many lines more, bent as far in all
                let made = made.as_ref().unwrap();
                let main = main_face(made).unwrap();
                let struck = unfold_in(made, main, &BendRule::K(0.5), 6).unwrap();
                assert_eq!(struck.bends.len(), 6 * flat.bends.len());
                let all = |f: &Unfolded| {
                    f.bends
                        .iter()
                        .map(|b| [b.angle, b.allowance])
                        .fold([0.0; 2], |s, b| [s[0] + b[0], s[1] + b[1]])
                };
                let (a, b) = (all(&flat), all(&struck));
                assert!(
                    (a[0] - b[0]).abs() + (a[1] - b[1]).abs() < 1e-6,
                    "{a:?} {b:?}"
                );
            }
        }
    }

    #[test]
    fn a_hopper_between_squares() {
        let how = LoftedSheet::default();
        let top = polygon(
            &[[-60.0, -40.0], [20.0, -40.0], [20.0, 30.0], [-60.0, 30.0]],
            70.0,
            true,
        );
        let flat = holds(&lofted_sheet(&square(25.0, 0.0), &top, &how).unwrap(), 1.5);
        assert_eq!(flat.bends.len(), 4);
    }

    #[test]
    fn a_cone_of_two_circles() {
        let how = LoftedSheet::default();
        let made = lofted_sheet(&circle(40.0, 0.0), &circle(20.0, 50.0), &how).unwrap();
        holds(&made, 1.5);
        // one beside the other
        let beside = vec![arc(Vec3::new(15.0, 4.0, 50.0), 20.0, 0.0, TAU)];
        holds(
            &lofted_sheet(&circle(40.0, 0.0), &beside, &how).unwrap(),
            1.5,
        );
    }

    /// Open outlines: a channel that widens, one that turns both ways, and a square drawn with
    /// a gap over into a round with one, whose ends do not point quite the same way.
    #[test]
    fn open_outlines() {
        let how = LoftedSheet::default();
        let u = |w: f64, h: f64, z: f64| polygon(&[[-w, h], [-w, 0.0], [w, 0.0], [w, h]], z, false);
        holds(
            &lofted_sheet(&u(20.0, 30.0, 0.0), &u(35.0, 20.0, 80.0), &how).unwrap(),
            1.5,
        );
        let z = |w: f64, z: f64| polygon(&[[-w, 0.0], [0.0, 0.0], [0.0, w], [w, w]], z, false);
        for outside in [true, false] {
            let how = LoftedSheet {
                outside,
                ..how.clone()
            };
            let mut other = z(30.0, 50.0);
            other.reverse();
            holds(&lofted_sheet(&z(20.0, 0.0), &other, &how).unwrap(), 1.5);
        }
        let a = 40.0;
        let gapped = [[0.5, -a], [a, -a], [a, a], [-a, a], [-a, -a], [-0.5, -a]];
        let d = (0.5f64 / 25.0).asin();
        let round = vec![arc(
            Vec3::new(0.0, 0.0, 60.0),
            25.0,
            d - FRAC_PI_2,
            1.5 * PI - d,
        )];
        let gapped = polygon(&gapped, 0.0, false);
        holds(&lofted_sheet(&gapped, &round, &how).unwrap(), 1.5);
        let inside = LoftedSheet {
            outside: false,
            ..how
        };
        let made = lofted_sheet(&gapped, &round, &inside).map(|_| ());
        assert_eq!(made.unwrap_err(), LoftedError::Ends);
    }

    #[test]
    fn what_would_have_to_be_stretched_is_refused() {
        let how = LoftedSheet::default();
        let err = |a: &[Edge], b: &[Edge]| lofted_sheet(a, b, &how).map(|_| ()).unwrap_err();
        let u = polygon(
            &[[-9.0, 30.0], [-9.0, 0.0], [9.0, 0.0], [9.0, 30.0]],
            0.0,
            false,
        );
        let z = polygon(
            &[[-20.0, 0.0], [0.0, 0.0], [0.0, 20.0], [20.0, 20.0]],
            50.0,
            false,
        );
        assert_eq!(err(&u, &z), LoftedError::Turns);
        assert_eq!(err(&u, &square(20.0, 40.0)), LoftedError::OneClosed);
        assert_eq!(
            err(&square(9.0, 0.0), &square(20.0, 0.0)),
            LoftedError::Planes
        );
        let l = polygon(
            &[
                [0.0, 0.0],
                [40.0, 0.0],
                [40.0, 20.0],
                [20.0, 20.0],
                [20.0, 40.0],
                [0.0, 40.0],
            ],
            30.0,
            true,
        );
        assert_eq!(err(&square(20.0, 0.0), &l), LoftedError::Dented);
        let small = LoftedSheet {
            outside: false,
            ..how.clone()
        };
        let made = lofted_sheet(&circle(1.0, 0.0), &circle(20.0, 30.0), &small).map(|_| ());
        assert_eq!(made.unwrap_err(), LoftedError::Sharp);
    }
}
