//! The rotary axes of a milling machine: what they turn to for a tool that leans, which way
//! round, and where the linear axes go meanwhile.
//!
//! A table's axes turn the work: A about X, B about Y, C about Z, the second one sitting on the
//! first. A head's axes turn the tool: C carries A or B. Every direction can be reached two
//! ways (the first axis leaning to one side or, half a turn of C on, to the other), and whole
//! turns more: the way that turns least is taken, and where an axis comes to the end of its
//! travel the tool goes out, the axes turn back, and it comes in again.
//!
//! Between two lines of a program every axis runs evenly; the tool's tip then does not run
//! straight in the work. So a move is written in as many lines as keep it within a tolerance,
//! unless the control itself keeps the tip on its way.

use crate::cutter::{angle, slerp, unit, Pose};
use crate::post::{Move, Pace, Program, Turn};
use nurbix_nurbs::Vec3;
use std::f64::consts::{PI, TAU};

/// What turns.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    A,
    B,
    Ac,
    Bc,
    /// The tool leans in a head turning about Y, over a table turning about Z.
    HeadBTableC,
    HeadAc,
    HeadBc,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Machine {
    pub kind: Kind,
    /// Where the rotary axes meet, in the world: the program's zero.
    pub centre: Vec3,
    /// An axis the machine counts the other way.
    pub flipped: [bool; 2],
    /// How far each axis turns (degrees as the program has them); `None`: without end.
    pub range: [Option<[f64; 2]>; 2],
    /// How fast each turns (degrees a minute).
    pub speed: [f64; 2],
    /// Rapid rate (mm/min).
    pub rapid: f64,
    /// The control keeps the tool's tip on its way while the axes turn: the program then gives
    /// the tip in the work as it lies with the axes at 0.
    pub follows: bool,
}

/// What the two rotary axes stand at (radians: how the tool turns about the work).
type Angles = [f64; 2];

fn about_x(v: Vec3, a: f64) -> Vec3 {
    let (s, c) = a.sin_cos();
    Vec3::new(v.x, v.y * c - v.z * s, v.y * s + v.z * c)
}

fn about_y(v: Vec3, a: f64) -> Vec3 {
    let (s, c) = a.sin_cos();
    Vec3::new(v.x * c + v.z * s, v.y, v.z * c - v.x * s)
}

fn about_z(v: Vec3, a: f64) -> Vec3 {
    let (s, c) = a.sin_cos();
    Vec3::new(v.x * c - v.y * s, v.x * s + v.y * c, v.z)
}

impl Machine {
    pub fn letters(&self) -> [Option<char>; 2] {
        match self.kind {
            Kind::A => [Some('A'), None],
            Kind::B => [Some('B'), None],
            Kind::Ac | Kind::HeadAc => [Some('A'), Some('C')],
            Kind::Bc | Kind::HeadBTableC | Kind::HeadBc => [Some('B'), Some('C')],
        }
    }

    /// Whether the tool stands upright in the machine at all times: the table does all of the
    /// turning.
    pub fn table(&self) -> bool {
        matches!(self.kind, Kind::A | Kind::B | Kind::Ac | Kind::Bc)
    }

    /// The angles that bring the tool along `d` (in the work), `c` where C may be anything.
    fn ways(&self, d: Vec3, c: f64) -> Vec<Angles> {
        let flat = d.x.hypot(d.y);
        let upright = flat < 1e-9;
        let both = |c0: f64, tilt: &dyn Fn(Vec3) -> f64| {
            if upright {
                return vec![[tilt(about_z(d, c)), c]];
            }
            [c0, c0 + PI].map(|c| [tilt(about_z(d, c)), c]).to_vec()
        };
        match self.kind {
            Kind::A if d.x.abs() < 1e-6 => vec![[d.y.atan2(d.z), 0.0]],
            Kind::B if d.y.abs() < 1e-6 => vec![[-d.x.atan2(d.z), 0.0]],
            Kind::A | Kind::B => Vec::new(),
            Kind::Ac => both(d.x.atan2(d.y), &|n| n.y.atan2(n.z)),
            Kind::Bc => both((-d.y).atan2(d.x), &|n| -n.x.atan2(n.z)),
            Kind::HeadBTableC => both((-d.y).atan2(d.x), &|n| n.x.atan2(n.z)),
            // the head: C turns the other way about, and A or B leans
            Kind::HeadAc | Kind::HeadBc => {
                let on_x = self.kind == Kind::HeadAc;
                let c0 = if on_x {
                    d.x.atan2(-d.y)
                } else {
                    d.y.atan2(d.x)
                };
                let tilt = |c: f64| {
                    let n = about_z(d, -c);
                    if on_x {
                        (-n.y).atan2(n.z)
                    } else {
                        n.x.atan2(n.z)
                    }
                };
                match upright {
                    true => vec![[tilt(c), c]],
                    false => [c0, c0 + PI].map(|c| [tilt(c), c]).to_vec(),
                }
            }
        }
    }

    /// A direction or a place (from the centre) of the work as the machine has it with its axes
    /// at `a`.
    pub fn turned(&self, v: Vec3, a: Angles) -> Vec3 {
        match self.kind {
            Kind::A => about_x(v, a[0]),
            Kind::B => about_y(v, a[0]),
            Kind::Ac => about_x(about_z(v, a[1]), a[0]),
            Kind::Bc => about_y(about_z(v, a[1]), a[0]),
            Kind::HeadBTableC => about_z(v, a[1]),
            Kind::HeadAc | Kind::HeadBc => v,
        }
    }

    /// The way the tool points in the work with the axes at `a`.
    pub fn along(&self, a: Angles) -> Vec3 {
        let up = Vec3::new(0.0, 0.0, 1.0);
        match self.kind {
            Kind::A => about_x(up, -a[0]),
            Kind::B => about_y(up, -a[0]),
            Kind::Ac => about_z(about_x(up, -a[0]), -a[1]),
            Kind::Bc => about_z(about_y(up, -a[0]), -a[1]),
            Kind::HeadBTableC => about_z(about_y(up, a[0]), -a[1]),
            Kind::HeadAc => about_z(about_x(up, a[0]), a[1]),
            Kind::HeadBc => about_z(about_y(up, a[0]), a[1]),
        }
    }

    /// One axis' word for the angle `a` (radians): degrees as the machine counts them.
    fn word(&self, k: usize, a: f64) -> f64 {
        // a table goes the other way than the tool does about the work
        let head = match self.kind {
            Kind::HeadAc | Kind::HeadBc => true,
            Kind::HeadBTableC => k == 0,
            _ => false,
        };
        let sign = if head != self.flipped[k] { 1.0 } else { -1.0 };
        let d = (sign * a.to_degrees() * 1e6).round() / 1e6;
        if d == 0.0 {
            0.0
        } else {
            d
        }
    }

    pub fn words(&self, a: Angles) -> Turn {
        let l = self.letters();
        [0, 1].map(|k| l[k].map(|c| (c, self.word(k, a[k]))))
    }

    fn within(&self, a: Angles) -> bool {
        (0..2).all(|k| {
            let d = self.word(k, a[k]);
            self.letters()[k].is_none()
                || self.range[k].is_none_or(|[lo, hi]| d >= lo - 1e-6 && d <= hi + 1e-6)
        })
    }

    /// The angles for `d` that turn least from `near`, within what the axes turn.
    fn nearest(&self, d: Vec3, near: Angles) -> Option<Angles> {
        let cost = |a: &Angles| (a[0] - near[0]).abs() + (a[1] - near[1]).abs();
        self.all(d, near)
            .into_iter()
            .min_by(|a, b| cost(a).total_cmp(&cost(b)))
    }

    /// Every way within the axes' travel to bring the tool along `d`, whole turns round `near`.
    fn all(&self, d: Vec3, near: Angles) -> Vec<Angles> {
        let mut out = Vec::new();
        for w in self.ways(d, near[1]) {
            let round = |k: usize| {
                let base = w[k] + ((near[k] - w[k]) / TAU).round() * TAU;
                [base, base - TAU, base + TAU]
            };
            // (a leaning axis of two never needs a whole turn)
            let first = if self.letters()[1].is_some() {
                [w[0]; 3]
            } else {
                round(0)
            };
            for (i, a) in first.into_iter().enumerate() {
                if i > 0 && self.letters()[1].is_some() {
                    break;
                }
                for c in round(1) {
                    let a = [a, if self.letters()[1].is_some() { c } else { 0.0 }];
                    if self.within(a) && !out.contains(&a) {
                        out.push(a);
                    }
                }
            }
        }
        out
    }

    /// Where the linear axes stand for the tool's tip at `p` (in the world).
    pub fn at(&self, p: Vec3, a: Angles) -> [f64; 3] {
        let v = p - self.centre;
        let v = if self.follows { v } else { self.turned(v, a) };
        [v.x, v.y, v.z]
    }

    /// The angles a tool pointing along `d` starts at: the least turned ones.
    pub fn start(&self, d: Vec3) -> Result<Angles, String> {
        self.nearest(d, [0.0; 2]).ok_or_else(|| self.beyond(d))
    }

    fn beyond(&self, d: Vec3) -> String {
        let up = angle(d, Vec3::new(0.0, 0.0, 1.0)).to_degrees();
        let names: Vec<String> = self
            .letters()
            .iter()
            .flatten()
            .map(char::to_string)
            .collect();
        format!(
            "the machine's axes {} do not lean the tool as asked ({up:.0}° from upright)",
            names.join(" + ")
        )
    }

    /// The program of leaning moves `prog` (its places and directions in the world) as the
    /// machine's axes run it, its tip within `tol` of its way. `round`: outside this far from
    /// the centre nothing stands in the tool's way; there the axes turn back when one comes to
    /// its end.
    pub fn run(&self, prog: &Program, tol: f64, round: f64) -> Result<(Angles, Program), String> {
        let v = |a: [f64; 3]| Vec3::new(a[0], a[1], a[2]);
        let leans = |m: &Move| match *m {
            Move::Lean { at, axis, feed } => Some((
                Pose {
                    at: v(at),
                    axis: unit(v(axis)),
                },
                feed,
            )),
            _ => None,
        };
        let first = prog
            .moves
            .iter()
            .find_map(leans)
            .ok_or("the operation has no moves")?;
        // every way to begin is tried: the one that turns back least often, then turns least
        let begin = self.all(first.0.axis, [0.0; 2]);
        let mut best = None::<((usize, f64), Angles)>;
        for b in begin {
            let (mut now, mut back, mut sum) = (b, 0, b[0].abs() + b[1].abs());
            for (p, _) in prog.moves.iter().filter_map(leans) {
                let next = self
                    .nearest(p.axis, now)
                    .ok_or_else(|| self.beyond(p.axis))?;
                let turn = (next[0] - now[0]).abs() + (next[1] - now[1]).abs();
                if self.jumps(p.axis, now, next) {
                    back += 1;
                }
                (now, sum) = (next, sum + turn);
            }
            if best.as_ref().is_none_or(|x| (back, sum) < x.0) {
                best = Some(((back, sum), b));
            }
        }
        let start = best.ok_or_else(|| self.beyond(first.0.axis))?.1;
        let mut out = Vec::new();
        let mut now = start;
        let mut at = None::<Pose>;
        for m in &prog.moves {
            let Some((to, feed)) = leans(m) else {
                out.push(m.clone());
                continue;
            };
            let next = self
                .nearest(to.axis, now)
                .ok_or_else(|| self.beyond(to.axis))?;
            let Some(from) = at else {
                out.push(self.line(to.at, next, Pace::Rapid));
                (now, at) = (next, Some(to));
                continue;
            };
            if self.jumps(to.axis, now, next) {
                // out along the tool, over the centre, the axes the other way round with the tool
                // always pointing at it, and in again
                let a = from.up((round - (from.at - self.centre).dot(from.axis)).max(0.0));
                let over = |axis: Vec3, r: f64| Pose {
                    at: self.centre + axis * r,
                    axis,
                };
                let b = over(from.axis, round);
                let turned = self.nearest(from.axis, next).unwrap_or(now);
                self.go((&from, &a, None), (now, now), tol, &mut out);
                self.go((&a, &b, None), (now, now), tol, &mut out);
                let most = [0, 1]
                    .map(|k| (turned[k] - now[k]).abs())
                    .into_iter()
                    .fold(0.0, f64::max);
                let n = ((most / 0.1).ceil() as usize).max(1);
                let at = |k: usize| {
                    let f = k as f64 / n as f64;
                    let a = [0, 1].map(|i| now[i] + (turned[i] - now[i]) * f);
                    // (the chord between two of them keeps clear too)
                    let r = if k == 0 || k == n {
                        round
                    } else {
                        1.002 * round
                    };
                    (over(self.along(a), r), a)
                };
                for k in 1..=n {
                    let ((p, a), (q, b)) = (at(k - 1), at(k));
                    self.go((&p, &q, None), (a, b), f64::MAX, &mut out);
                }
                self.go((&b, &a, None), (turned, turned), tol, &mut out);
                self.go((&a, &from, feed), (turned, turned), tol, &mut out);
                now = turned;
            }
            let next = self
                .nearest(to.axis, now)
                .ok_or_else(|| self.beyond(to.axis))?;
            self.way((&from, &to, feed), (now, next), tol, 0, &mut out);
            (now, at) = (next, Some(to));
        }
        let program = Program {
            moves: self.thin(out, tol),
            ..prog.clone()
        };
        Ok((start, program))
    }

    /// Lines that go on straight in the machine's own axes, all of them at once, made one
    /// (within `tol`, a turn counted as far as it moves what is farthest from the axes).
    fn thin(&self, moves: Vec<Move>, tol: f64) -> Vec<Move> {
        let far = (moves.iter())
            .filter_map(|m| match m {
                Move::Axes { at, .. } => Some(at.iter().map(|v| v * v).sum::<f64>().sqrt()),
                _ => None,
            })
            .fold(10.0, f64::max);
        let place = |m: &Move| match m {
            Move::Axes { at, turn, .. } => {
                let t = turn.map(|t| t.map_or(0.0, |t| t.1.to_radians() * far));
                Some([at[0], at[1], at[2], t[0], t[1]])
            }
            _ => None,
        };
        // how two moves may be one: at the same feed, or both by their minutes
        let alike = |a: &Move, b: &Move| match (a, b) {
            (Move::Axes { pace: p, .. }, Move::Axes { pace: q, .. }) => match (p, q) {
                (Pace::Minutes(_), Pace::Minutes(_)) => true,
                (Pace::Feed(p), Pace::Feed(q)) => p == q,
                _ => false,
            },
            _ => false,
        };
        let mut out: Vec<Move> = Vec::with_capacity(moves.len());
        let mut k = 0;
        while k < moves.len() {
            // the lines of a run after the place it begins at
            let from = out.last().and_then(place);
            let mut end = k + 1;
            while end < moves.len() && end - k < 2000 && alike(&moves[k], &moves[end]) {
                end += 1;
            }
            let (Some(from), true) = (from, alike(&moves[k], &moves[k])) else {
                out.push(moves[k].clone());
                k += 1;
                continue;
            };
            let mut at = vec![from];
            at.extend(moves[k..end].iter().filter_map(place));
            let mut keep = vec![false; at.len()];
            let mut todo = vec![(0, at.len() - 1)];
            while let Some((a, b)) = todo.pop() {
                keep[b] = true;
                let d = [0, 1, 2, 3, 4].map(|i| at[b][i] - at[a][i]);
                let l = d.iter().map(|v| v * v).sum::<f64>();
                let mut worst = (0.7 * tol, 0);
                for (j, q) in at.iter().enumerate().take(b).skip(a + 1) {
                    let e = [0, 1, 2, 3, 4].map(|i| q[i] - at[a][i]);
                    let f = if l > 0.0 {
                        (0..5).map(|i| e[i] * d[i]).sum::<f64>() / l
                    } else {
                        0.0
                    };
                    let f = f.clamp(0.0, 1.0);
                    let off = (0..5)
                        .map(|i| (e[i] - d[i] * f).powi(2))
                        .sum::<f64>()
                        .sqrt();
                    if off > worst.0 {
                        worst = (off, j);
                    }
                }
                if worst.1 > 0 {
                    todo.extend([(a, worst.1), (worst.1, b)]);
                }
            }
            let mut minutes = 0.0;
            for (j, m) in moves[k..end].iter().enumerate() {
                let Move::Axes { at, turn, pace } = m else {
                    continue;
                };
                if let Pace::Minutes(t) = pace {
                    minutes += t;
                }
                if keep[j + 1] {
                    let pace = match pace {
                        Pace::Minutes(_) => Pace::Minutes(std::mem::take(&mut minutes)),
                        p => *p,
                    };
                    out.push(Move::Axes {
                        at: *at,
                        turn: *turn,
                        pace,
                    });
                }
            }
            k = end;
        }
        out
    }

    /// Whether going from `now` to `next` is another way round than the tool's own turn asks for
    /// (not so close to upright, where C turns while the tool hardly moves).
    fn jumps(&self, d: Vec3, now: Angles, next: Angles) -> bool {
        let mid = [0, 1].map(|k| 0.5 * (now[k] + next[k]));
        let (a, b) = (self.along(now), self.along(mid));
        // half way, the tool is far off the turn between the two
        let turn = angle(a, d);
        angle(slerp(a, d, 0.5), b) > 0.05 + 0.5 * turn
    }

    fn line(&self, p: Vec3, a: Angles, pace: Pace) -> Move {
        Move::Axes {
            at: self.at(p, a),
            turn: self.words(a),
            pace,
        }
    }

    /// A move whose angles run evenly from `a` to `b` must keep the tool near the turn between
    /// its two directions: halved until it does.
    fn way(
        &self,
        (from, to, feed): (&Pose, &Pose, Option<f64>),
        (a, b): (Angles, Angles),
        tol: f64,
        deep: usize,
        out: &mut Vec<Move>,
    ) {
        let mid = [0, 1].map(|k| 0.5 * (a[k] + b[k]));
        let half = from.between(to, 0.5);
        if deep < 12 && angle(self.along(mid), half.axis) > 5e-3 {
            if let Some(m) = self.nearest(half.axis, mid) {
                let least = |x: Angles, y: Angles| (x[0] - y[0]).abs().max((x[1] - y[1]).abs());
                if least(m, a) + least(m, b) < 2.0 * least(a, b) + 1e-6 {
                    self.way((from, &half, feed), (a, m), tol, deep + 1, out);
                    self.way((&half, to, feed), (m, b), tol, deep + 1, out);
                    return;
                }
            }
        }
        self.go((from, to, feed), (a, b), tol, out);
    }

    /// The tip straight from one place to another while the angles run evenly, in as many lines
    /// as keep it straight.
    fn go(
        &self,
        (from, to, feed): (&Pose, &Pose, Option<f64>),
        (a, b): (Angles, Angles),
        tol: f64,
        out: &mut Vec<Move>,
    ) {
        let turn = [0, 1].map(|k| (b[k] - a[k]).abs());
        let turns = turn[0] + turn[1];
        let way = (to.at - from.at).length();
        if turns < 1e-9 && way < 1e-9 {
            return;
        }
        // how far the tip strays from a straight line between two of its places: a turn's sag,
        // and the turn of what it goes meanwhile
        let far = (from.at - self.centre)
            .length()
            .max((to.at - self.centre).length());
        let sag = if self.follows {
            0.0
        } else {
            far * turns * turns / 8.0 + way * turns / 4.0
        };
        let n = ((sag / tol.max(1e-6)).sqrt().ceil() as usize).max((turns / 0.05).ceil() as usize);
        let n = n.clamp(1, 100_000);
        let len = way / n as f64;
        let least = (0..2)
            .map(|k| turn[k].to_degrees() / n as f64 / self.speed[k].max(1.0))
            .fold(0.0, f64::max);
        for k in 1..=n {
            let f = k as f64 / n as f64;
            let p = from.at + (to.at - from.at) * f;
            let at = [0, 1].map(|k| a[k] + (b[k] - a[k]) * f);
            let feed_of = |feed: f64| match self.follows {
                true => Pace::Feed(feed),
                false if turns < 1e-9 => Pace::Feed(feed),
                false => Pace::Minutes((len / feed.max(1.0)).max(least)),
            };
            let pace = match feed {
                Some(f) => feed_of(f),
                // (along the tool, or all of it straight: a rapid move; else at the rapid rate,
                // for a rapid move of all axes need not keep them together)
                None if turns < 1e-9 && self.table() && !self.follows => Pace::Rapid,
                None => feed_of(self.rapid),
            };
            out.push(self.line(p, at, pace));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const KINDS: [Kind; 7] = [
        Kind::A,
        Kind::B,
        Kind::Ac,
        Kind::Bc,
        Kind::HeadBTableC,
        Kind::HeadAc,
        Kind::HeadBc,
    ];

    fn machine(kind: Kind) -> Machine {
        Machine {
            kind,
            centre: Vec3::new(5.0, -3.0, 8.0),
            flipped: [false; 2],
            range: [Some([-120.0, 120.0]), None],
            speed: [6000.0; 2],
            rapid: 5000.0,
            follows: false,
        }
    }

    fn lean(at: Vec3, axis: Vec3, feed: Option<f64>) -> Move {
        Move::Lean {
            at: [at.x, at.y, at.z],
            axis: [axis.x, axis.y, axis.z],
            feed,
        }
    }

    #[test]
    fn the_axes_bring_the_tool_where_it_points() {
        for kind in KINDS {
            let m = machine(kind);
            for k in 0..200 {
                let f = |a: f64| (k as f64 * a).sin();
                let mut d = Vec3::new(f(1.3), f(2.1), f(0.7) + 0.4);
                match kind {
                    Kind::A => d.x = 0.0,
                    Kind::B => d.y = 0.0,
                    _ => {}
                }
                let d = unit(d);
                for a in m.ways(d, 0.3) {
                    assert!((m.along(a) - d).length() < 1e-9, "{kind:?} {d:?} {a:?}");
                    if m.table() {
                        let up = m.turned(d, a);
                        assert!((up - Vec3::new(0.0, 0.0, 1.0)).length() < 1e-9, "{kind:?}");
                    }
                }
            }
        }
    }

    /// What the axes do, played back: where the tip is in the work and how the tool points,
    /// `n` places on every line.
    fn played(m: &Machine, start: Angles, prog: &Program, n: usize) -> Vec<(Vec3, Vec3, bool)> {
        let word = |k: usize, d: f64| {
            // (the angle whose word this is)
            let one = m.word(k, 1f64.to_radians());
            (d / one).to_radians()
        };
        let mut now: Option<([f64; 3], Angles)> = None;
        let mut out = Vec::new();
        for mv in &prog.moves {
            let Move::Axes { at, turn, pace } = mv else {
                continue;
            };
            let a = [0, 1].map(|k| turn[k].map_or(0.0, |t| word(k, t.1)));
            let (p0, a0) = now.unwrap_or((*at, a));
            for s in 1..=n {
                let f = s as f64 / n as f64;
                let p = [0, 1, 2].map(|k| p0[k] + (at[k] - p0[k]) * f);
                let b = [0, 1].map(|k| a0[k] + (a[k] - a0[k]) * f);
                let v = Vec3::new(p[0], p[1], p[2]);
                // the table turned back
                let v = match m.kind {
                    Kind::A => about_x(v, -b[0]),
                    Kind::B => about_y(v, -b[0]),
                    Kind::Ac => about_z(about_x(v, -b[0]), -b[1]),
                    Kind::Bc => about_z(about_y(v, -b[0]), -b[1]),
                    Kind::HeadBTableC => about_z(v, -b[1]),
                    _ => v,
                };
                out.push((v + m.centre, m.along(b), *pace != Pace::Rapid));
            }
            now = Some((*at, a));
        }
        let _ = start;
        out
    }

    #[test]
    fn the_tip_keeps_to_its_way_while_the_table_turns() {
        // round a ball of radius 30, the tool square to it, over the top and down the sides
        let c = Vec3::new(10.0, 0.0, 20.0);
        for kind in [Kind::Ac, Kind::Bc] {
            let m = machine(kind);
            let mut moves = Vec::new();
            for k in 0..=240 {
                let t = k as f64 / 240.0;
                let (up, round) = (0.2 + 1.2 * (t * 9.0).sin().abs(), t * 14.0);
                let d = Vec3::new(up.sin() * round.cos(), up.sin() * round.sin(), up.cos());
                moves.push(lean(c + d * 30.0, d, (k > 0).then_some(800.0)));
            }
            let prog = Program {
                moves,
                ..Program::default()
            };
            let (start, run) = m.run(&prog, 0.01, 200.0).unwrap();
            let way = played(&m, start, &run, 4);
            let ends: Vec<(Vec3, Vec3)> = (prog.moves.iter())
                .filter_map(|m| match m {
                    Move::Lean { at, axis, .. } => Some((
                        Vec3::new(at[0], at[1], at[2]),
                        Vec3::new(axis[0], axis[1], axis[2]),
                    )),
                    _ => None,
                })
                .collect();
            // every place asked for is reached, and none is far from the way between two
            for (p, d) in &ends {
                let near = way
                    .iter()
                    .any(|w| (w.0 - *p).length() < 1e-6 && angle(w.1, *d) < 1e-6);
                assert!(near, "{kind:?} {p:?}");
            }
            for w in &way {
                let off = ends
                    .windows(2)
                    .map(|e| {
                        let (a, b) = (e[0].0, e[1].0);
                        let t = ((w.0 - a).dot(b - a) / (b - a).dot(b - a)).clamp(0.0, 1.0);
                        (w.0 - (a + (b - a) * t)).length()
                    })
                    .fold(f64::MAX, f64::min);
                assert!(off < 0.0101, "{kind:?} {off}");
            }
            // the feed: as long as the way takes at 800, no axis faster than it turns
            let length: f64 = ends.windows(2).map(|e| (e[1].0 - e[0].0).length()).sum();
            let time: f64 = (run.moves.iter())
                .map(|m| match m {
                    Move::Axes {
                        pace: Pace::Minutes(t),
                        ..
                    } => *t,
                    _ => 0.0,
                })
                .sum();
            assert!(time >= length / 800.0 * 0.999, "{time} {}", length / 800.0);
        }
    }

    #[test]
    fn an_axis_at_its_end_turns_back_away_from_the_work() {
        // C no more than one turn: twice round a cone needs it back once
        let m = Machine {
            range: [Some([-100.0, 100.0]), Some([-360.0, 360.0])],
            centre: Vec3::ZERO,
            ..machine(Kind::Ac)
        };
        let moves = (0..=400).map(|k| {
            let a = k as f64 / 400.0 * 3.0 * TAU;
            let d = unit(Vec3::new(a.cos(), a.sin(), 1.0));
            lean(d * 40.0, d, (k > 0).then_some(1000.0))
        });
        let prog = Program {
            moves: moves.collect(),
            ..Program::default()
        };
        let (start, run) = m.run(&prog, 0.01, 90.0).unwrap();
        let way = played(&m, start, &run, 3);
        let d_of = |p: Vec3| unit(p);
        let mut out = 0;
        for w in &way {
            let r = w.0.length();
            assert!(r > 39.98, "{r}");
            // (the wrong way round only outside, and nothing of the tool reaches in)
            if (w.1 - d_of(w.0)).length() > 0.02 || r > 41.0 {
                let along = w.0.dot(w.1).min(0.0);
                let near = (w.0 - w.1 * along).length();
                assert!(near > 39.98 && (r < 89.9 || near > 89.0), "{r} {near}");
            }
            out += usize::from(r > 89.9);
        }
        assert!(out > 0);
        for mv in &run.moves {
            let Move::Axes { turn, .. } = mv else {
                continue;
            };
            assert!(turn[1].unwrap().1.abs() <= 360.0 + 1e-6);
        }
        // a table that leans no farther than 30° says so
        let stiff = Machine {
            range: [Some([-30.0, 30.0]), None],
            ..m
        };
        assert!(stiff.run(&prog, 0.01, 90.0).is_err());
    }
}
