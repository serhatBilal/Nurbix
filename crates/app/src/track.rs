//! A chain of edges that something of another body keeps to: a path a point runs along, or the
//! outline of a cam its follower touches.

use crate::model::perp;
use nurbix_brep::{Curve, Edge, Part, Xform};
use nurbix_dynamics::Foot;
use nurbix_nurbs::Vec3;
use std::sync::Arc;

fn unit(v: Vec3) -> Vec3 {
    v * (1.0 / v.length().max(1e-300))
}

/// A short stretch, bent evenly: its ends, the unit directions it runs there, a direction
/// across it that turns no more than it has to, and where along the track it begins.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Piece {
    p: [Vec3; 2],
    t: [Vec3; 2],
    /// How it bends at its ends: what the direction gains with the length.
    bend: [Vec3; 2],
    up: [Vec3; 2],
    from: f64,
    long: f64,
}

/// The least turn that takes the unit direction `a` to `b`, done to `v`.
fn turned(v: Vec3, a: Vec3, b: Vec3) -> Vec3 {
    let c = a.cross(b);
    match c.length() > 1e-14 {
        true => Xform::rotation_about(unit(c), c.length().atan2(a.dot(b))).dir(v),
        false => v,
    }
}

impl Piece {
    fn new(p: [Vec3; 2], t: [Vec3; 2]) -> Piece {
        let chord = (p[1] - p[0]).length();
        let half = 0.5 * t[0].cross(t[1]).length().atan2(t[0].dot(t[1]));
        let long = match half > 1e-6 {
            true => chord * half / half.sin(),
            false => chord,
        };
        // (as an arc does)
        let c = t[0].dot(t[1]);
        let bend = [t[1] - t[0] * c, t[1] * c - t[0]].map(|v| match half > 1e-9 {
            true => unit(v) * (2.0 * half / long),
            false => Vec3::ZERO,
        });
        Piece {
            p,
            t,
            bend,
            up: [Vec3::ZERO; 2],
            from: 0.0,
            long,
        }
    }

    /// The place at `u` of its length, and how it changes with `u`, once and twice.
    fn at(&self, u: f64) -> [Vec3; 3] {
        let (a, b) = (self.p[0], self.p[1]);
        let (ta, tb) = (self.t[0] * self.long, self.t[1] * self.long);
        let (u2, u3) = (u * u, u * u * u);
        [
            a * (2.0 * u3 - 3.0 * u2 + 1.0)
                + ta * (u3 - 2.0 * u2 + u)
                + b * (3.0 * u2 - 2.0 * u3)
                + tb * (u3 - u2),
            (b - a) * (6.0 * u - 6.0 * u2)
                + ta * (3.0 * u2 - 4.0 * u + 1.0)
                + tb * (3.0 * u2 - 2.0 * u),
            (b - a) * (6.0 - 12.0 * u) + ta * (6.0 * u - 4.0) + tb * (6.0 * u - 2.0),
        ]
    }

    /// How far it is from its chord at most.
    fn sag(&self) -> f64 {
        let chord = (self.p[1] - self.p[0]).length();
        0.5 * (self.long * self.long - chord * chord).max(0.0).sqrt()
    }

    /// Where between its ends `slope` (rising, with its own slope) is nil, from `u`.
    fn nil(&self, mut u: f64, slope: impl Fn(&[Vec3; 3]) -> (f64, f64)) -> f64 {
        for _ in 0..30 {
            let (f, d) = slope(&self.at(u));
            let step = match d > 1e-300 {
                true => -f / d,
                // (not near a least place: down the slope)
                false => -0.25 * f.signum(),
            };
            let next = (u + step.clamp(-0.5, 0.5)).clamp(0.0, 1.0);
            if (next - u).abs() < 1e-15 {
                return next;
            }
            u = next;
        }
        u
    }
}

impl Track {
    /// Whether some of it runs straight on.
    pub fn is_straight_somewhere(&self) -> bool {
        let straight = |p: &&Piece| p.bend.iter().all(|b| b.length() * self.long < 1e-6);
        let long: f64 = self.pieces.iter().filter(straight).map(|p| p.long).sum();
        long > 1e-3 * self.long
    }
}

/// A track on a body where it stands at the start of a motion, in metres.
#[derive(Clone, Debug)]
pub struct Rail {
    pub track: Arc<Track>,
    /// To the world.
    pub at: Xform,
}

const MM: f64 = 1e-3;

impl Rail {
    fn seen(&self, f: Foot) -> Foot {
        let k = self.at.s * MM;
        Foot {
            s: f.s * k,
            at: self.at.point(f.at) * MM,
            way: self.at.dir(f.way),
            bend: self.at.dir(f.bend) / k,
            more: self.at.dir(f.more) / (k * k),
            up: self.at.dir(f.up),
            corner: f.corner,
        }
    }
}

impl nurbix_dynamics::Rail for Rail {
    fn foot(&self, p: Vec3, near: Option<f64>) -> Foot {
        let t = &self.track;
        let p = self.at.inverse().point(p / MM);
        let (k, u, _) = t.foot_about(p, near.map(|s| s / (self.at.s * MM)));
        let mut f = t.run(k, u);
        // (past its ends it goes straight on)
        let past = match (t.closed, u) {
            (false, u) if k == 0 && u <= 0.0 => (p - f.at).dot(f.way).min(0.0),
            (false, u) if k + 1 == t.pieces.len() && u >= 1.0 => (p - f.at).dot(f.way).max(0.0),
            _ => 0.0,
        };
        if past != 0.0 {
            (f.s, f.at) = (f.s + past, f.at + f.way * past);
            (f.bend, f.more) = (Vec3::ZERO, Vec3::ZERO);
        }
        self.seen(f)
    }

    fn least(&self, n: Vec3) -> Foot {
        let (k, u, _) = self.track.least_foot(self.at.inverse().dir(n));
        self.seen(self.track.run(k, u))
    }

    fn round(&self) -> Option<f64> {
        (self.track.closed).then_some(self.track.long * self.at.s * MM)
    }

    fn axis(&self) -> Vec3 {
        (self.track.round).map_or(Vec3::new(0.0, 0.0, 1.0), |n| self.at.dir(n))
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Track {
    pieces: Vec<Piece>,
    pub closed: bool,
    pub long: f64,
    /// What it runs round, if it is closed and lies in a plane (seen against this it runs
    /// clockwise).
    pub round: Option<Vec3>,
}

/// Bends sharper than this (degrees) are corners.
const CORNER: f64 = 2.0;

impl Track {
    /// The edges `chain` of `part`, in any order, as one run.
    pub fn of(part: &Part, chain: &[usize]) -> Result<Track, &'static str> {
        let all = part.edges();
        let mut rest: Vec<&Edge> = (chain.iter().filter_map(|i| all.get(*i)))
            .map(|e| &**e)
            .collect();
        if rest.is_empty() || rest.len() < chain.len() {
            return Err("an edge of the path is gone");
        }
        // (also of an edge that ends where it begins)
        let across = |e: &&Edge| {
            let (ta, tb) = e.range();
            let at = |k: f64| (e.curve.point(ta + (tb - ta) * k) - e.start).length();
            [0.3, 0.5, 1.0].into_iter().map(at).fold(0.0, f64::max)
        };
        let size = rest.iter().map(across).fold(1e-6, f64::max);
        let near = |a: Vec3, b: Vec3| (a - b).length() <= 1e-5 * size;
        // one after another from either end
        let mut line: std::collections::VecDeque<(&Edge, bool)> = [(rest.remove(0), true)].into();
        let ends = |(e, on): (&Edge, bool)| {
            if on {
                (e.start, e.end)
            } else {
                (e.end, e.start)
            }
        };
        while !rest.is_empty() {
            let (first, last) = (ends(line[0]).0, ends(line[line.len() - 1]).1);
            let next = rest.iter().enumerate().find_map(|(k, e)| {
                [(last, true), (first, false)]
                    .into_iter()
                    .find_map(|(at, after)| {
                        let on = match (near(e.start, at), near(e.end, at)) {
                            (true, _) => after,
                            (_, true) => !after,
                            _ => return None,
                        };
                        Some((k, on, after))
                    })
            });
            let Some((k, on, after)) = next else {
                return Err("the edges of a path run on from one to the next");
            };
            let e = rest.remove(k);
            match after {
                true => line.push_back((e, on)),
                false => line.push_front((e, on)),
            }
        }
        let closed = near(ends(line[0]).0, ends(line[line.len() - 1]).1);
        let mut pieces: Vec<Piece> = Vec::new();
        for (e, on) in line {
            let mut own = Vec::new();
            cut(e, size, &mut own);
            if !on {
                own.reverse();
                for p in &mut own {
                    *p = Piece {
                        bend: [p.bend[1], p.bend[0]],
                        ..Piece::new([p.p[1], p.p[0]], [-p.t[1], -p.t[0]])
                    };
                }
            }
            pieces.extend(own);
        }
        Track::made(pieces, closed).ok_or("a path has some length")
    }

    fn made(mut pieces: Vec<Piece>, closed: bool) -> Option<Track> {
        pieces.retain(|p| p.long > 0.0 && p.long.is_finite());
        let first = *pieces.first()?;
        let long: f64 = pieces.iter().map(|p| p.long).sum();
        // the plane it lies in
        let o = first.p[0];
        let area = (pieces.iter()).fold(Vec3::ZERO, |s, p| {
            let m = p.at(0.5)[0];
            s + (p.p[0] - o).cross(m - o) + (m - o).cross(p.p[1] - o)
        });
        let bend = (pieces.iter()).fold(Vec3::ZERO, |s, p| {
            let b = first.t[0].cross(p.t[1]);
            if b.length() > s.length() {
                b
            } else {
                s
            }
        });
        let n = match closed && area.length() > 1e-9 * long * long {
            true => unit(area),
            false => unit(bend),
        };
        let flat = n.length() > 0.5
            && (pieces.iter()).all(|p| {
                [0.5, 1.0]
                    .iter()
                    .all(|u| (p.at(*u)[0] - o).dot(n).abs() < 1e-6 * long)
            });
        // (straight, it has no plane of its own)
        let mut up = match flat && bend.length() > 1e-6 {
            true => n,
            false => perp(first.t[0]),
        };
        let (mut from, mut t) = (0.0, first.t[0]);
        for p in &mut pieces {
            p.from = from;
            from += p.long;
            up = turned(up, t, p.t[0]);
            p.up[0] = up;
            up = turned(up, p.t[0], p.t[1]);
            p.up[1] = up;
            t = p.t[1];
        }
        let round = (closed && flat && area.length() > 1e-9 * long * long).then_some(n);
        Some(Track {
            pieces,
            closed,
            long,
            round,
        })
    }

    /// The point `s` along it, the unit direction it runs there, and one across it. Before its
    /// start and past its end it goes straight on.
    pub fn place(&self, s: f64) -> (Vec3, Vec3, Vec3) {
        let s = match self.closed {
            true => s.rem_euclid(self.long),
            false => s,
        };
        let k = self.pieces.partition_point(|p| p.from <= s).max(1) - 1;
        let p = &self.pieces[k];
        let u = (s - p.from) / p.long;
        let (at, t) = match u {
            u if u < 0.0 => (p.p[0] + p.t[0] * (s - p.from), p.t[0]),
            u if u > 1.0 => (p.p[1] + p.t[1] * (s - p.from - p.long), p.t[1]),
            u => {
                let [at, d, _] = p.at(u);
                (at, unit(d))
            }
        };
        let up = p.up[0] + (p.up[1] - p.up[0]) * u.clamp(0.0, 1.0);
        (at, t, unit(up - t * up.dot(t)))
    }

    /// Its point nearest to `p`: which piece, and where on that.
    fn foot(&self, p: Vec3) -> (usize, f64, f64) {
        self.foot_about(p, None)
    }

    /// The same, only among the pieces about `near` along it.
    fn foot_about(&self, p: Vec3, near: Option<f64>) -> (usize, f64, f64) {
        let mut best = (0, 0.0, f64::INFINITY);
        let far_off = |q: &Piece| {
            let Some(s) = near else { return false };
            let mut off = s - (q.from + 0.5 * q.long);
            if self.closed {
                off -= self.long * (off / self.long).round();
            }
            off.abs() > 0.5 * q.long + 0.02 * self.long
        };
        for (k, q) in self.pieces.iter().enumerate() {
            if far_off(q) && !(k + 1 == self.pieces.len() && best.2.is_infinite()) {
                continue;
            }
            let way = q.p[1] - q.p[0];
            let u = ((p - q.p[0]).dot(way) / way.dot(way).max(1e-300)).clamp(0.0, 1.0);
            let least = (q.p[0] + way * u - p).length() - q.sag();
            if least >= best.2 {
                continue;
            }
            let u = q.nil(u, |[a, d, dd]| {
                ((*a - p).dot(*d), d.dot(*d) + (*a - p).dot(*dd))
            });
            let far = (q.at(u)[0] - p).length();
            if far < best.2 {
                best = (k, u, far);
            }
        }
        best
    }

    /// How far along it its point nearest to `p` is.
    pub fn nearest(&self, p: Vec3) -> f64 {
        let (k, u, _) = self.foot(p);
        self.pieces[k].from + u * self.pieces[k].long
    }

    /// How far `p`, seen along what it runs round, is outside it (inside: less than nothing).
    pub fn outside(&self, p: Vec3) -> Option<f64> {
        let n = self.round?;
        let p = p - n * (p - self.pieces[0].p[0]).dot(n);
        let (k, u, far) = self.foot(p);
        let q = &self.pieces[k];
        let m = self.pieces.len();
        let t = match u {
            u if u <= 1e-9 => unit(q.t[0]) + self.pieces[(k + m - 1) % m].t[1],
            u if u >= 1.0 - 1e-9 => unit(q.t[1]) + self.pieces[(k + 1) % m].t[0],
            u => q.at(u)[1],
        };
        // (it runs counter-clockwise: outside is to its right)
        let side = (p - q.at(u)[0]).dot(t.cross(n));
        Some(if side < 0.0 { -far } else { far })
    }

    /// How far it reaches against the direction `n`: the least of its points' places along it.
    pub fn least(&self, n: Vec3) -> f64 {
        self.least_foot(n).2
    }

    /// Where that is: which piece, where on it, and how far along `n`.
    fn least_foot(&self, n: Vec3) -> (usize, f64, f64) {
        let mut best = (0, 0.0, f64::INFINITY);
        for (k, q) in self.pieces.iter().enumerate() {
            let ends = q.p.map(|p| p.dot(n));
            for (u, far) in [0.0, 1.0].into_iter().zip(ends) {
                if far < best.2 {
                    best = (k, u, far);
                }
            }
            if ends[0].min(ends[1]) - q.sag() < best.2 {
                let u = q.nil(0.5, |[_, d, dd]| (d.dot(n), dd.dot(n)));
                let far = q.at(u)[0].dot(n);
                if far < best.2 {
                    best = (k, u, far);
                }
            }
        }
        best
    }

    /// How it runs at `u` of piece `k`.
    fn run(&self, k: usize, u: f64) -> Foot {
        let (q, m) = (&self.pieces[k], self.pieces.len());
        let [at, d, _] = q.at(u);
        let way = unit(d);
        let beside = match u {
            u if u <= 1e-9 && (k > 0 || self.closed) => Some(self.pieces[(k + m - 1) % m].t[1]),
            u if u >= 1.0 - 1e-9 && (k + 1 < m || self.closed) => {
                Some(self.pieces[(k + 1) % m].t[0])
            }
            _ => None,
        };
        let bend = q.bend[0] + (q.bend[1] - q.bend[0]) * u;
        let up = q.up[0] + (q.up[1] - q.up[0]) * u;
        Foot {
            s: q.from + u * q.long,
            at,
            way,
            bend: bend - way * bend.dot(way),
            more: (q.bend[1] - q.bend[0]) / q.long,
            up: unit(up - way * up.dot(way)),
            corner: beside.is_some_and(|t| (t - way).length() > 1e-4),
        }
    }

    /// Points along it to draw it by.
    pub fn points(&self) -> Vec<Vec3> {
        let first = self.pieces.iter().take(1).map(|p| p.p[0]);
        first.chain(self.pieces.iter().map(|p| p.p[1])).collect()
    }
}

/// `e` in pieces that are it within a ten-millionth of `size`.
fn cut(e: &Edge, size: f64, out: &mut Vec<Piece>) {
    if let Curve::Polyline(_) = &e.curve {
        let p = e.polyline(0.0);
        let way: Vec<Vec3> = p.windows(2).map(|w| unit(w[1] - w[0])).collect();
        // (smooth where it hardly bends: it stands for a curve there)
        let least = (8.0 * CORNER).to_radians().cos();
        let at = |k: usize, own: usize| match (k.checked_sub(1), way.get(k)) {
            (Some(a), Some(b)) if way[a].dot(*b) > least => unit(way[a] + *b),
            _ => way[own],
        };
        for k in 0..way.len() {
            out.push(Piece::new([p[k], p[k + 1]], [at(k, k), at(k + 1, k)]));
        }
        return;
    }
    let (ta, tb) = e.range();
    let way = if tb >= ta { 1.0 } else { -1.0 };
    let t = |x: f64| unit(e.curve.tangent(x) * way);
    let mut todo = Vec::new();
    // (never so few that a whole turn looks like none)
    let n = if matches!(e.curve, Curve::Line { .. }) {
        1
    } else {
        8
    };
    for k in (0..n).rev() {
        let at = |k: usize| ta + (tb - ta) * k as f64 / n as f64;
        todo.push((at(k), at(k + 1), 0));
    }
    // how it bends at `x`
    let bent = |x: f64| {
        let h = 1e-4 * (tb - ta);
        let inside = |x: f64| x.clamp(ta.min(tb), ta.max(tb));
        let (a, b) = (inside(x - h), inside(x + h));
        let long = (e.curve.point(b) - e.curve.point(a)).length();
        let by = (t(b) - t(a)) / long.max(1e-300);
        by - t(x) * by.dot(t(x))
    };
    while let Some((a, b, deep)) = todo.pop() {
        let mid = 0.5 * (a + b);
        let p = |x: f64| match x {
            x if x == ta => e.start,
            x if x == tb => e.end,
            x => e.curve.point(x),
        };
        let piece = Piece::new([p(a), p(b)], [t(a), t(b)]);
        let m = p(mid);
        let [at, d, _] = piece.at(0.5);
        // (off along the curve is no matter)
        let off = m - at;
        let off = (off - unit(d) * off.dot(unit(d))).length();
        let even = (m - p(a)).length().max((m - p(b)).length()) < 0.6 * piece.long;
        let smooth = piece.t[0].dot(piece.t[1]) > 0.97;
        if deep < 16 && piece.long > 1e-7 * size && !(off < 1e-8 * size && even && smooth) {
            todo.extend([(mid, b, deep + 1), (a, mid, deep + 1)]);
        } else {
            out.push(Piece {
                bend: [a, b].map(bent),
                ..piece
            });
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use nurbix_brep::wire::wire_part;
    use nurbix_brep::Frame;

    fn v(x: f64, y: f64, z: f64) -> Vec3 {
        Vec3::new(x, y, z)
    }

    fn arc(o: Vec3, r: f64, from: f64, to: f64) -> Edge {
        let at = |a: f64| o + v(r * a.to_radians().cos(), r * a.to_radians().sin(), 0.0);
        let frame = Frame::new(o, v(0.0, 0.0, 1.0), v(1.0, 0.0, 0.0));
        Edge::new(Curve::Circle { frame, radius: r }, at(from), at(to), true)
    }

    fn line(a: Vec3, b: Vec3) -> Edge {
        Edge::new(Curve::Line { o: a, dir: b - a }, a, b, true)
    }

    fn track(e: Vec<Edge>) -> Track {
        let n = e.len();
        let part = wire_part(e, "path");
        Track::of(&part, &(0..n).collect::<Vec<_>>()).unwrap()
    }

    #[test]
    fn a_circle_is_as_far_off_as_it_is() {
        let t = track(vec![arc(v(8.0, 0.0, 0.0), 20.0, 0.0, 360.0)]);
        assert!(t.closed && t.round.is_some());
        assert!(t.pieces.len() < 2000, "{} pieces", t.pieces.len());
        assert!(
            (t.long - 40.0 * std::f64::consts::PI).abs() < 1e-6,
            "{}",
            t.long
        );
        for k in 0..50 {
            let a = f64::from(k) * 0.37;
            let r = 2.0 + f64::from(k % 13) * 5.0;
            let p = v(8.0 + r * a.cos(), r * a.sin(), 3.0);
            let out = t.outside(p).unwrap();
            assert!((out - (r - 20.0)).abs() < 1e-6, "{out} for {}", r - 20.0);
        }
    }

    #[test]
    fn a_path_is_as_long_as_its_edges_and_goes_on_past_its_ends() {
        let t = track(vec![
            line(v(100.0, 0.0, 0.0), v(0.0, 0.0, 0.0)),
            arc(v(100.0, 40.0, 0.0), 40.0, -90.0, 0.0),
        ]);
        let long = 100.0 + 20.0 * std::f64::consts::PI;
        assert!(!t.closed && (t.long - long).abs() < 1e-6);
        // either way round, its ends are its ends
        let (a, b) = (t.place(0.0), t.place(t.long));
        let (way, far) = match a.0.length() < 1e-9 {
            true => (1.0, a),
            false => (-1.0, b),
        };
        assert!(far.0.length() < 1e-9 && (far.1 - v(way, 0.0, 0.0)).length() < 1e-9);
        let past = t.place(if way > 0.0 { -7.0 } else { t.long + 7.0 });
        assert!((past.0 - v(-7.0, 0.0, 0.0)).length() < 1e-9);
        // what stands across it stays so
        for k in 0..=20 {
            let (_, d, up) = t.place(t.long * f64::from(k) / 20.0);
            assert!(d.dot(up).abs() < 1e-12 && up.z.abs() > 1.0 - 1e-9);
        }
        for k in 0..=20 {
            let s = t.long * f64::from(k) / 20.0;
            assert!((t.nearest(t.place(s).0) - s).abs() < 1e-6);
        }
    }

    #[test]
    fn edges_apart_are_no_path() {
        let part = wire_part(
            vec![
                line(v(0.0, 0.0, 0.0), v(10.0, 0.0, 0.0)),
                line(v(20.0, 0.0, 0.0), v(30.0, 0.0, 0.0)),
            ],
            "two",
        );
        assert!(Track::of(&part, &[0, 1]).is_err() && Track::of(&part, &[5]).is_err());
    }
}
