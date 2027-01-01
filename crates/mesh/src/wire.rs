//! Wire erosion: outlines cut by a wire that runs straight from a guide under the work to one
//! over it. A wall of the work is what the wire leaves, so it is made of straight lines from its
//! lower outline to its upper one; where the two differ the wire leans.
//!
//! The wire's middle keeps half its thickness and the gap of the sparks off the wall; the first
//! pass stays farther off and the later ones, with less power, take the rest. Either the control
//! works the way out from the outline (`G41`/`G42` and a number in its table) or the program
//! gives it. An outline is entered from a start hole; a piece that would come loose is held by a
//! tab, which is cut last, after a stop.
//!
//! Here the outline lies with the material on the left of its way, so the wire runs on the right
//! of it.

use crate::offset2d::{self, P2};
use std::f64::consts::{PI, TAU};

fn sub(a: P2, b: P2) -> P2 {
    [a[0] - b[0], a[1] - b[1]]
}
fn add(a: P2, d: P2, k: f64) -> P2 {
    [a[0] + k * d[0], a[1] + k * d[1]]
}
fn cross(a: P2, b: P2) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}
fn dot(a: P2, b: P2) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}
fn far(a: P2, b: P2) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}
/// To the right of a way.
fn right(t: P2) -> P2 {
    [t[1], -t[0]]
}
fn unit(a: P2) -> P2 {
    let l = a[0].hypot(a[1]);
    match l > 0.0 {
        true => [a[0] / l, a[1] / l],
        false => [1.0, 0.0],
    }
}

/// A piece of an outline.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Seg {
    Line {
        a: P2,
        b: P2,
    },
    /// Round `c`; where it ends at its beginning it is the whole circle.
    Arc {
        a: P2,
        b: P2,
        c: P2,
        ccw: bool,
    },
}

impl Seg {
    pub fn a(&self) -> P2 {
        match *self {
            Seg::Line { a, .. } | Seg::Arc { a, .. } => a,
        }
    }

    pub fn b(&self) -> P2 {
        match *self {
            Seg::Line { b, .. } | Seg::Arc { b, .. } => b,
        }
    }

    /// An arc's angle, positive counter-clockwise.
    fn sweep(&self) -> f64 {
        let Seg::Arc { a, b, c, ccw } = *self else {
            return 0.0;
        };
        let (u, v) = (sub(a, c), sub(b, c));
        if far(a, b) < 1e-9 {
            return if ccw { TAU } else { -TAU };
        }
        let d = cross(u, v).atan2(dot(u, v));
        match ccw {
            true if d <= 0.0 => d + TAU,
            false if d >= 0.0 => d - TAU,
            _ => d,
        }
    }

    pub fn length(&self) -> f64 {
        match *self {
            Seg::Line { a, b } => far(a, b),
            Seg::Arc { a, c, .. } => far(a, c) * self.sweep().abs(),
        }
    }

    pub fn at(&self, t: f64) -> P2 {
        match *self {
            Seg::Line { a, b } => add(a, sub(b, a), t),
            _ if t == 0.0 => self.a(),
            _ if t == 1.0 => self.b(),
            Seg::Arc { a, c, .. } => {
                let (s, k) = (t * self.sweep()).sin_cos();
                let u = sub(a, c);
                [c[0] + k * u[0] - s * u[1], c[1] + s * u[0] + k * u[1]]
            }
        }
    }

    /// The way it goes at `t`, of length 1.
    pub fn way(&self, t: f64) -> P2 {
        match *self {
            Seg::Line { a, b } => unit(sub(b, a)),
            Seg::Arc { c, ccw, .. } => {
                let u = unit(sub(self.at(t), c));
                match ccw {
                    true => [-u[1], u[0]],
                    false => [u[1], -u[0]],
                }
            }
        }
    }

    pub fn back(&self) -> Seg {
        match *self {
            Seg::Line { a, b } => Seg::Line { a: b, b: a },
            Seg::Arc { a, b, c, ccw } => Seg::Arc {
                a: b,
                b: a,
                c,
                ccw: !ccw,
            },
        }
    }

    pub fn part(&self, from: f64, to: f64) -> Seg {
        let (p, q) = (self.at(from), self.at(to));
        match *self {
            Seg::Line { .. } => Seg::Line { a: p, b: q },
            Seg::Arc { c, ccw, .. } => Seg::Arc { a: p, b: q, c, ccw },
        }
    }

    /// Points on it so close that it runs within `tol` of the lines between them, without the
    /// last.
    fn points(&self, tol: f64) -> Vec<P2> {
        let n = match *self {
            Seg::Line { .. } => 1,
            Seg::Arc { a, c, .. } => steps(far(a, c), self.sweep(), tol),
        };
        (0..n).map(|k| self.at(k as f64 / n as f64)).collect()
    }

    /// Where the lines it lies on cross: its `t` and the other's, both at most `slack` (mm)
    /// beyond their ends.
    fn crossings(&self, o: &Seg, slack: f64) -> Vec<(f64, f64)> {
        let hits: Vec<P2> = match (*self, *o) {
            (Seg::Line { a, b }, Seg::Line { a: p, b: q }) => {
                let (u, v) = (sub(b, a), sub(q, p));
                let d = cross(u, v);
                if d.abs() < 1e-12 * (1.0 + u[0].hypot(u[1]) * v[0].hypot(v[1])) {
                    return Vec::new();
                }
                vec![add(a, u, cross(sub(p, a), v) / d)]
            }
            (Seg::Line { a, b }, Seg::Arc { a: p, c, .. }) => line_circle(a, b, c, far(p, c)),
            (Seg::Arc { a: p, c, .. }, Seg::Line { a, b }) => line_circle(a, b, c, far(p, c)),
            (Seg::Arc { a, c, .. }, Seg::Arc { a: p, c: d, .. }) => {
                circle_circle(c, far(a, c), d, far(p, d))
            }
        };
        let on = |s: &Seg, p: P2| -> Option<f64> {
            let l = s.length().max(1e-12);
            let t = match *s {
                Seg::Line { a, b } => dot(sub(p, a), sub(b, a)) / (l * l),
                Seg::Arc { a, c, .. } => {
                    let (u, v) = (sub(a, c), sub(p, c));
                    let w = s.sweep();
                    let mut d = cross(u, v).atan2(dot(u, v)) / w;
                    let round = TAU / w.abs();
                    // (the turn of it that lies nearest the arc)
                    while d < 0.5 - 0.5 * round {
                        d += round;
                    }
                    while d > 0.5 + 0.5 * round {
                        d -= round;
                    }
                    d
                }
            };
            (t * l >= -slack && (t - 1.0) * l <= slack).then_some(t)
        };
        hits.into_iter()
            .filter_map(|p| Some((on(self, p)?, on(o, p)?)))
            .collect()
    }
}

fn steps(r: f64, sweep: f64, tol: f64) -> usize {
    let step = 2.0 * (1.0 - (tol / r.max(tol)).min(1.0)).acos();
    ((sweep.abs() / step.max(1e-3)).ceil() as usize).max(2)
}

fn line_circle(a: P2, b: P2, c: P2, r: f64) -> Vec<P2> {
    let u = unit(sub(b, a));
    let m = add(a, u, dot(sub(c, a), u));
    let h = r * r - far(m, c).powi(2);
    // (one that only just touches)
    if h < -1e-9 * (1.0 + r) {
        return Vec::new();
    }
    let h = h.max(0.0).sqrt();
    vec![add(m, u, -h), add(m, u, h)]
}

fn circle_circle(c: P2, r: f64, d: P2, s: f64) -> Vec<P2> {
    let l = far(c, d);
    if l < 1e-9 {
        return Vec::new();
    }
    let x = (l * l + r * r - s * s) / (2.0 * l);
    let h = r * r - x * x;
    if h < -1e-9 * (1.0 + r) {
        return Vec::new();
    }
    let (u, h) = (unit(sub(d, c)), h.max(0.0).sqrt());
    let m = add(c, u, x);
    vec![add(m, right(u), h), add(m, right(u), -h)]
}

/// A wall: its lower outline and its upper one. Places with the same `t` on both lie on one
/// straight line, the wire's.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Wall {
    pub low: Seg,
    pub high: Seg,
}

impl Wall {
    pub fn upright(s: Seg) -> Wall {
        Wall { low: s, high: s }
    }

    pub fn leans(&self) -> bool {
        [0.0, 0.5, 1.0]
            .iter()
            .any(|t| far(self.low.at(*t), self.high.at(*t)) > 1e-6)
    }

    pub fn back(&self) -> Wall {
        Wall {
            low: self.low.back(),
            high: self.high.back(),
        }
    }

    fn part(&self, from: [f64; 2], to: [f64; 2]) -> Wall {
        Wall {
            low: self.low.part(from[0], to[0]),
            high: self.high.part(from[1], to[1]),
        }
    }

    fn level(&self, k: usize) -> &Seg {
        match k {
            0 => &self.low,
            _ => &self.high,
        }
    }

    /// How far the wire's middle lies beside each outline at `t` to be `r` off the wall.
    fn shifts(&self, t: f64, r: f64, h: f64) -> [f64; 2] {
        let d = sub(self.high.at(t), self.low.at(t));
        [&self.low, &self.high].map(|s| r * (cross(s.way(t), d) / h).hypot(1.0))
    }

    /// How much the wall leans to the left of its way (radians), if it does so evenly.
    fn lean(&self, h: f64) -> Option<f64> {
        let at = |t: f64| {
            let d = sub(self.high.at(t), self.low.at(t));
            let w = self.low.way(t);
            // (its lines square to its way, or it is no cone and no slanted plane met squarely)
            (cross(w, d) / h, cross(self.high.way(t), d) / h)
        };
        let k = at(0.5).0;
        let even = [0.0, 0.25, 0.5, 0.75, 1.0].iter().all(|t| {
            let (a, b) = at(*t);
            (a - k).abs() < 2e-5 && (b - k).abs() < 2e-5
        });
        even.then(|| k.atan())
    }

    /// The wall as walls of straight pieces, each within `tol` of it, where it is round and the
    /// two arcs do not turn as one, or none may stay (`arcs`).
    fn straight(&self, tol: f64, h: f64, keep: bool, out: &mut Vec<Wall>) {
        let arcs = [&self.low, &self.high]
            .iter()
            .any(|s| matches!(s, Seg::Arc { .. }));
        let one = match (self.low, self.high) {
            (Seg::Arc { c, .. }, Seg::Arc { c: d, .. }) => {
                let same = (self.low.sweep() - self.high.sweep()).abs() < 1e-7;
                same && far(c, d) < 1e-6 && self.lean(h).is_some()
            }
            _ => false,
        };
        if !arcs || (one && keep) {
            out.push(*self);
            return;
        }
        let n = [&self.low, &self.high]
            .iter()
            .map(|s| s.points(tol).len())
            .max()
            .unwrap_or(1);
        for k in 0..n {
            let (a, b) = (k as f64 / n as f64, (k + 1) as f64 / n as f64);
            let line = |s: &Seg| Seg::Line {
                a: s.at(a),
                b: s.at(b),
            };
            out.push(Wall {
                low: line(&self.low),
                high: line(&self.high),
            });
        }
    }
}

const TIGHT: &str = "the wire does not get into a corner or a gap of the outline: it is too thick, or its first pass stays too far off";

/// The way of the wire's middle, `r` off walls that close on themselves, `h` high: for each wall
/// its own piece and what leads round its end to the next.
fn beside(walls: &[Wall], r: f64, h: f64) -> Result<Vec<Vec<Wall>>, String> {
    let n = walls.len();
    let shifted = |w: &Wall| -> Result<Wall, String> {
        let (a, b) = (w.shifts(0.0, r, h), w.shifts(1.0, r, h));
        let one = |k: usize| -> Result<Seg, String> {
            Ok(match *w.level(k) {
                s @ Seg::Line { a: p, b: q } => {
                    let d = right(s.way(0.0));
                    Seg::Line {
                        a: add(p, d, a[k]),
                        b: add(q, d, b[k]),
                    }
                }
                s @ Seg::Arc { a: p, b: q, c, ccw } => {
                    let (old, by) = (far(p, c), a[k]);
                    let new = if ccw { old + by } else { old - by };
                    if new < 1e-4 {
                        return Err(TIGHT.into());
                    }
                    let to = |v: P2| add(c, sub(v, c), new / old);
                    let b = if s.sweep().abs() >= TAU { to(p) } else { to(q) };
                    Seg::Arc {
                        a: to(p),
                        b,
                        c,
                        ccw,
                    }
                }
            })
        };
        Ok(Wall {
            low: one(0)?,
            high: one(1)?,
        })
    };
    let raw: Vec<Wall> = walls.iter().map(shifted).collect::<Result<_, _>>()?;
    let (mut from, mut to) = (vec![[0.0; 2]; n], vec![[1.0; 2]; n]);
    let mut round: Vec<Vec<Wall>> = vec![Vec::new(); n];
    for i in 0..n {
        let j = (i + 1) % n;
        let end = [0, 1].map(|k| raw[i].level(k).b());
        let next = [0, 1].map(|k| raw[j].level(k).a());
        if (0..2).all(|k| far(end[k], next[k]) < 1e-7) {
            continue;
        }
        let turn = [0, 1].map(|k| {
            let (u, v) = (walls[i].level(k).way(1.0), walls[j].level(k).way(0.0));
            cross(u, v).atan2(dot(u, v))
        });
        let most = match turn[0].abs() > turn[1].abs() {
            true => turn[0],
            false => turn[1],
        };
        let bridge = |a: [P2; 2], b: [P2; 2]| Wall {
            low: Seg::Line { a: a[0], b: b[0] },
            high: Seg::Line { a: a[1], b: b[1] },
        };
        if most.abs() < 1e-3 {
            round[i].push(bridge(end, next));
        } else if most < 0.0 {
            // into a corner: as far as both let it
            for k in 0..2 {
                let (a, b) = (raw[i].level(k), raw[j].level(k));
                let over = |(t, u): &(f64, f64)| (1.0 - t) * a.length() + u * b.length();
                let hit = a
                    .crossings(b, 1e-6)
                    .into_iter()
                    .min_by(|x, y| over(x).total_cmp(&over(y)));
                let (t, u) = hit.ok_or(TIGHT)?;
                (to[i][k], from[j][k]) = (t.min(1.0), u.max(0.0));
            }
        } else if !walls[i].leans() && !walls[j].leans() {
            let c = walls[i].low.b();
            round[i].push(Wall::upright(Seg::Arc {
                a: end[0],
                b: next[0],
                c,
                ccw: true,
            }));
        } else {
            // round an edge that leans: along planes that touch a round bar on it
            let edge = [walls[i].low.b(), walls[i].high.b()];
            let d = sub(edge[1], edge[0]);
            let m = (most / (0.5 * PI)).ceil().max(1.0) as usize;
            // the traces of the plane that goes `f` of the turn
            let plane = |f: f64| {
                [0, 1].map(|k| {
                    let w = walls[i].level(k).way(1.0);
                    let (s, c) = (f * turn[k]).sin_cos();
                    let w = [c * w[0] - s * w[1], s * w[0] + c * w[1]];
                    let by = r * (cross(w, d) / h).hypot(1.0);
                    (add(edge[k], right(w), by), w)
                })
            };
            let mut at = end;
            let mut last = [0, 1].map(|k| (end[k], walls[i].level(k).way(1.0)));
            for q in 1..=m {
                let now = match q == m {
                    true => [0, 1].map(|k| (next[k], walls[j].level(k).way(0.0))),
                    false => plane(q as f64 / m as f64),
                };
                let meet = [0, 1].map(|k| {
                    let ((p, u), (q, v)) = (last[k], now[k]);
                    let c = cross(u, v);
                    match c.abs() < 1e-9 {
                        true => q,
                        false => add(p, u, cross(sub(q, p), v) / c),
                    }
                });
                round[i].push(bridge(at, meet));
                (at, last) = (meet, now);
            }
            round[i].push(bridge(at, next));
        }
    }
    let mut out = Vec::with_capacity(n);
    for i in 0..n {
        if (0..2).any(|k| to[i][k] - from[i][k] < 1e-9) {
            return Err(TIGHT.into());
        }
        let whole = from[i] == [0.0; 2] && to[i] == [1.0; 2];
        let mut piece = vec![if whole {
            raw[i]
        } else {
            raw[i].part(from[i], to[i])
        }];
        piece.extend(
            round[i]
                .iter()
                .copied()
                .filter(|w| (0..2).any(|k| w.level(k).length() > 1e-9)),
        );
        out.push(piece);
    }
    Ok(out)
}

/// One pass along an outline.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pass {
    /// How far the wire's middle is off the finished wall: half its thickness, the sparks' gap
    /// and what later passes take.
    pub off: f64,
    /// The number of its cutting data in the control's table.
    pub data: u32,
    /// Where that distance stands in the control's table.
    pub register: u32,
    /// How fast it cuts along (mm/min), for the time.
    pub feed: f64,
}

/// An outline to cut.
#[derive(Clone, Debug)]
pub struct Outline {
    pub walls: Vec<Wall>,
    /// The start hole: the wire goes in upright there.
    pub start: P2,
    /// Where the outline is entered: how far along its lower one.
    pub entry: f64,
    /// So much is left uncut until the end, that the piece stays where it is; 0: nothing.
    pub tab: f64,
    /// Said before it is cut.
    pub title: String,
}

/// How outlines are cut.
#[derive(Clone, Debug)]
pub struct How {
    /// The heights of the lower and the upper outline.
    pub z: [f64; 2],
    /// How high the lower outline lies over the machine's table.
    pub table: f64,
    pub passes: Vec<Pass>,
    /// Cut on past where it was begun.
    pub over: f64,
    /// The control keeps the wire beside the outline (`G41`/`G42`), not the program.
    pub control: bool,
    /// An even taper is given as an angle (`G51`/`G52`), not by both outlines.
    pub angle: bool,
    /// How near the pieces of a wall that has to be cut in straight ones lie to it.
    pub tol: f64,
}

/// What the program says, one after another.
#[derive(Clone, Debug, PartialEq)]
pub enum Step {
    Note(String),
    /// The head to a start hole, without the wire.
    Go(P2),
    Thread,
    Break,
    /// The cutting data of a pass: the first one or a later one.
    Data {
        pass: Pass,
        first: bool,
    },
    /// The wire beside the outline from the next move on: on its left, or its right; else on it.
    Side(Option<bool>),
    /// The wire's upper end to the left (degrees; to the right below 0) of its way from the
    /// next move on; else upright.
    Taper(Option<f64>),
    Line {
        low: P2,
        high: P2,
    },
    /// Round `c` at both heights.
    Arc {
        low: P2,
        high: P2,
        c: P2,
        ccw: bool,
    },
    Stop(String),
}

/// The wire's own way in one go: where it is at the lower and the upper outline.
#[derive(Clone, Debug)]
pub struct Run {
    pub pass: usize,
    pub way: Vec<Wall>,
    /// Along what will be wall: else on the way there or back.
    pub wall: bool,
}

impl Run {
    pub fn length(&self) -> f64 {
        let of = |w: &Wall| w.low.length().max(w.high.length());
        self.way.iter().map(of).sum()
    }
}

/// An outline worked out.
#[derive(Clone, Debug)]
pub struct Cut {
    pub steps: Vec<Step>,
    pub runs: Vec<Run>,
    /// Round a piece that is kept: else an opening.
    pub outside: bool,
    /// The most it leans anywhere (radians).
    pub lean: f64,
}

impl Cut {
    /// How long the passes take (minutes).
    pub fn minutes(&self, passes: &[Pass]) -> f64 {
        self.runs
            .iter()
            .map(|r| {
                let feed = passes.get(r.pass).map_or(1.0, |p| p.feed.max(1e-3));
                r.length() / feed
            })
            .sum()
    }
}

/// The outlines of walls as closed lines within `tol`.
pub fn lines(walls: &[Wall], tol: f64) -> [Vec<P2>; 2] {
    let of = |k: usize| walls.iter().flat_map(|w| w.level(k).points(tol)).collect();
    [of(0), of(1)]
}

/// Walls split `at` along their lower outline, no nearer than `clear` to a corner where there is
/// room: how many lie before, and how far along it came to be.
fn split(walls: &mut Vec<Wall>, at: f64, clear: f64) -> (usize, f64) {
    let mut gone = 0.0;
    for k in 0..walls.len() {
        let l = walls[k].low.length();
        if at > gone + l && k + 1 < walls.len() {
            gone += l;
            continue;
        }
        let side = clear.min(0.5 * l);
        let s = (at - gone).clamp(side, l - side);
        let t = s / l;
        let w = walls[k];
        walls[k] = w.part([0.0; 2], [t; 2]);
        walls.insert(k + 1, w.part([t; 2], [1.0; 2]));
        return (k + 1, gone + s);
    }
    (walls.len(), gone)
}

fn back(way: &[Wall]) -> Vec<Wall> {
    way.iter().rev().map(Wall::back).collect()
}

/// Lines and arcs that go on as the one before them made one with it (an arc no longer than half
/// a circle).
fn joined(walls: &[Wall]) -> Vec<Wall> {
    let mut out: Vec<Wall> = Vec::with_capacity(walls.len());
    for w in walls {
        let one = out.last().and_then(|l| {
            let both = |k: usize| -> Option<(Seg, f64)> {
                let (a, b) = (l.level(k), w.level(k));
                let (m, n) = (a.length(), b.length());
                let bent = cross(a.way(1.0), b.way(0.0)).abs() > 1e-9;
                if bent || dot(a.way(1.0), b.way(0.0)) < 0.0 || far(a.b(), b.a()) > 1e-9 {
                    return None;
                }
                let s = match (*a, *b) {
                    (Seg::Line { a, .. }, Seg::Line { b, .. }) => Seg::Line { a, b },
                    (Seg::Arc { a: p, c, ccw, .. }, Seg::Arc { b: q, c: d, .. })
                        if far(c, d) < 1e-9 && a.sweep().abs() + b.sweep().abs() < PI + 1e-9 =>
                    {
                        Seg::Arc { a: p, b: q, c, ccw }
                    }
                    _ => return None,
                };
                Some((s, m / (m + n).max(1e-12)))
            };
            let ((low, t), (high, u)) = (both(0)?, both(1)?);
            // (the two ends in step all the way)
            ((t - u).abs() < 1e-7).then_some(Wall { low, high })
        });
        match (one, out.last_mut()) {
            (Some(one), Some(l)) => *l = one,
            _ => out.push(*w),
        }
    }
    out
}

/// A cut being put together.
struct Maker<'a> {
    how: &'a How,
    steps: Vec<Step>,
    runs: Vec<Run>,
    /// Where the wire is.
    at: [P2; 2],
    lean: Option<f64>,
}

impl Maker<'_> {
    /// Straight to a place, which the program gives as `told`.
    fn to(&mut self, pass: usize, place: [P2; 2], told: [P2; 2]) {
        self.steps.push(Step::Line {
            low: told[0],
            high: told[1],
        });
        let line = |k: usize| Seg::Line {
            a: self.at[k],
            b: place[k],
        };
        let w = Wall {
            low: line(0),
            high: line(1),
        };
        self.runs.push(Run {
            pass,
            way: vec![w],
            wall: false,
        });
        self.at = place;
    }

    fn data(&mut self, pass: usize) {
        self.steps.push(Step::Data {
            pass: self.how.passes[pass],
            first: pass == 0,
        });
    }

    /// Along walls, `way` being where the wire goes: with `on` beside it on its right.
    fn along(&mut self, pass: usize, walls: &[Wall], way: Vec<Wall>, on: bool) {
        // onto it
        let told = joined(if self.how.control { walls } else { &way });
        let (Some(first), Some(own)) = (told.first(), way.first()) else {
            return;
        };
        if self.how.control {
            self.steps.push(Step::Side(Some(!on)));
        }
        if let Some(a) = self.lean {
            self.steps.push(Step::Taper(Some(if on { a } else { -a })));
        }
        let (place, said) = ([own.low.a(), own.high.a()], [first.low.a(), first.high.a()]);
        self.to(pass, place, said);
        for w in &told {
            self.steps.push(match (w.low, w.high) {
                (Seg::Arc { b, c, ccw, .. }, high) => Step::Arc {
                    low: b,
                    high: high.b(),
                    c,
                    ccw,
                },
                (low, high) => Step::Line {
                    low: low.b(),
                    high: high.b(),
                },
            });
        }
        if let Some(w) = way.last() {
            self.at = [w.low.b(), w.high.b()];
        }
        self.runs.push(Run {
            pass,
            way,
            wall: true,
        });
    }

    /// Off the outline to a place.
    fn off(&mut self, pass: usize, place: [P2; 2]) {
        if self.how.control {
            self.steps.push(Step::Side(None));
        }
        if self.lean.is_some() {
            self.steps.push(Step::Taper(None));
        }
        self.to(pass, place, place);
    }
}

/// An outline cut.
pub fn cut(o: &Outline, how: &How) -> Result<Cut, String> {
    let h = how.z[1] - how.z[0];
    if h.is_nan() || h <= 1e-6 {
        return Err("the work has no height to cut through".into());
    }
    let most = how.passes.iter().map(|p| p.off).fold(0.0, f64::max);
    if how.passes.is_empty() || how.passes.iter().any(|p| p.off <= 0.0) {
        return Err("a pass keeps its wire no distance off the wall".into());
    }
    let leans = o.walls.iter().any(Wall::leans);
    let mut walls = Vec::new();
    for w in &o.walls {
        // (both outlines given: in straight moves of all four axes)
        w.straight(how.tol, h, !leans || how.angle, &mut walls);
    }
    walls.retain(|w| w.low.length().max(w.high.length()) > 1e-7);
    let n = walls.len();
    let open = |i: usize| {
        let (a, b) = (&walls[i], &walls[(i + 1) % n]);
        far(a.low.b(), b.low.a()).max(far(a.high.b(), b.high.a())) > 1e-3
    };
    if n == 0 || (0..n).any(open) {
        return Err("the outline is not closed".into());
    }
    let fine = lines(&walls, 2e-4);
    let outside = offset2d::area(&fine[0]) > 0.0;
    let lean = (walls.iter())
        .flat_map(|w| [0.0, 0.5, 1.0].map(|t| (far(w.low.at(t), w.high.at(t)) / h).atan()))
        .fold(0.0, f64::max);
    // (given as an angle: the same everywhere)
    let angle = match leans && how.angle {
        true => {
            let all: Option<Vec<f64>> = walls.iter().map(|w| w.lean(h)).collect();
            let all = all.filter(|a| a.iter().all(|x| (x - a[0]).abs() < 1e-4));
            let one = all.ok_or("the walls do not all lean by one angle: give both outlines")?;
            Some(one[0].to_degrees())
        }
        false => None,
    };
    if outside && o.tab <= 0.0 && how.passes.len() > 1 {
        return Err("the piece would come loose after the first pass: leave a tab".into());
    }

    // the outline from where it is entered on
    let long: f64 = walls.iter().map(|w| w.low.length()).sum();
    let clear = 2.0 * most + 0.1;
    let (k, _) = split(&mut walls, o.entry.rem_euclid(long), clear);
    walls.rotate_left(k);
    let over = how.over.clamp(0.01, 0.2 * long);
    let tab = match o.tab > 0.0 {
        true => o.tab.max(2.0 * clear),
        false => 0.0,
    };
    if tab > 0.6 * long {
        return Err("the tab is nearly as long as the outline".into());
    }
    // [0, a): cut on over the beginning; [b, c): before the tab; [c, n): it
    let mut c = walls.len();
    let mut begins = long;
    if tab > 0.0 {
        (c, begins) = split(&mut walls, long - tab, clear);
    }
    let (a, _) = split(&mut walls, over, 0.0);
    let mut b = walls.len();
    c += 1;
    if tab > 0.0 {
        (b, _) = split(&mut walls, begins - over, 0.0);
        c += 1;
    }
    let out = |w: &Wall, t: f64, by: f64| {
        let d = right(w.low.way(t));
        [add(w.low.at(t), d, by), add(w.high.at(t), d, by)]
    };
    let away = most + 0.5;
    let beside_by: Vec<Vec<Vec<Wall>>> = (how.passes.iter())
        .map(|p| beside(&walls, p.off, h))
        .collect::<Result<_, _>>()?;
    let way = |p: usize, r: std::ops::Range<usize>| beside_by[p][r].concat();
    let entry = [walls[0].low.a(), walls[0].high.a()];

    let mut m = Maker {
        how,
        steps: vec![Step::Note(o.title.clone()), Step::Go(o.start), Step::Thread],
        runs: Vec::new(),
        at: [o.start; 2],
        lean: angle,
    };
    let all = walls.len();
    if tab <= 0.0 {
        for p in 0..how.passes.len() {
            m.data(p);
            let told = [&walls[..], &walls[..a]].concat();
            let mut own = way(p, 0..all);
            own.extend(way(p, 0..a));
            m.along(p, &told, own, true);
            if p == 0 {
                let what = match outside {
                    true => "the part comes loose",
                    false => "the piece inside comes loose: take it out",
                };
                m.steps.push(Step::Stop(what.into()));
            }
            m.off(p, [o.start; 2]);
        }
    } else {
        // back along the slot the wire came in by; away from the wall at the tab
        let inward = unit(sub(o.start, entry[0]));
        let by = away.min(far(o.start, entry[0]));
        let door = [0, 1].map(|k| add(entry[k], inward, by));
        let gate = out(&walls[c - 1], 1.0, away);
        let mut at_door = true;
        for p in 0..how.passes.len() {
            m.data(p);
            let (told, own) = (&walls[..c], way(p, 0..c));
            match at_door {
                true => m.along(p, told, own, true),
                false => m.along(p, &back(told), back(&own), false),
            }
            at_door = !at_door;
            m.off(p, if at_door { door } else { gate });
        }
        m.steps.push(Step::Stop(
            match outside {
                true => "the part comes loose now: hold it",
                false => "the piece inside comes loose now: hold it",
            }
            .into(),
        ));
        for p in 0..how.passes.len() {
            m.data(p);
            let told = [&walls[b..], &walls[..a]].concat();
            let mut own = way(p, b..all);
            own.extend(way(p, 0..a));
            match at_door {
                false => m.along(p, &told, own, true),
                true => m.along(p, &back(&told), back(&own), false),
            }
            at_door = !at_door;
            let (w, t) = if at_door {
                (&walls[a - 1], 1.0)
            } else {
                (&walls[b], 0.0)
            };
            m.off(p, out(w, t, away));
        }
    }
    m.steps.push(Step::Break);
    let made = Cut {
        steps: m.steps,
        runs: m.runs,
        outside,
        lean,
    };
    check(&made, &fine, how)?;
    Ok(made)
}

/// Whether the wire keeps off the whole outline as it should, wherever it goes.
fn check(cut: &Cut, outline: &[Vec<P2>; 2], how: &How) -> Result<(), String> {
    let loops = [0, 1].map(|k| vec![outline[k].clone()]);
    for r in &cut.runs {
        let off = how.passes[r.pass].off;
        for w in &r.way {
            let n = (w.low.length().max(w.high.length()) / 0.5)
                .ceil()
                .clamp(2.0, 400.0) as usize;
            for i in 0..=n {
                let t = i as f64 / n as f64;
                for (k, l) in loops.iter().enumerate() {
                    let p = w.level(k).at(t);
                    let wrong = offset2d::inside(l, p) == cut.outside;
                    if wrong || offset2d::distance(l, p) < off - 2e-3 {
                        return Err(match r.wall {
                            true => TIGHT.into(),
                            false => "the wire cuts into the wall on its way from the start hole: put the hole elsewhere".into(),
                        });
                    }
                }
            }
        }
    }
    Ok(())
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    pub(crate) fn line(a: P2, b: P2) -> Seg {
        Seg::Line { a, b }
    }

    pub(crate) fn how(offs: &[f64]) -> How {
        How {
            z: [0.0, 20.0],
            table: 0.0,
            passes: offs
                .iter()
                .enumerate()
                .map(|(k, off)| Pass {
                    off: *off,
                    data: k as u32 + 1,
                    register: k as u32 + 1,
                    feed: 2.0 + 2.0 * k as f64,
                })
                .collect(),
            over: 0.2,
            control: true,
            angle: false,
            tol: 0.001,
        }
    }

    /// A rectangle with the corner at its far end cut out and that corner rounded.
    fn bracket(r: f64) -> Vec<Wall> {
        let p = [
            [0.0, 0.0],
            [40.0, 0.0],
            [40.0, 10.0],
            [20.0 + r, 10.0],
            [20.0, 10.0 + r],
            [20.0, 30.0],
            [0.0, 30.0],
        ];
        (0..p.len())
            .map(|i| {
                let (a, b) = (p[i], p[(i + 1) % p.len()]);
                Wall::upright(match i {
                    3 => Seg::Arc {
                        a,
                        b,
                        c: [20.0 + r, 10.0 + r],
                        ccw: false,
                    },
                    _ => line(a, b),
                })
            })
            .collect()
    }

    /// A rectangle round the origin below, and one `more` larger to every side above.
    pub(crate) fn funnel(x: f64, y: f64, more: f64, inside: bool) -> Vec<Wall> {
        let p = |k: usize, m: f64| {
            let (sx, sy) = [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)][k % 4];
            [sx * (x + m), sy * (y + m)]
        };
        let w: Vec<Wall> = (0..4)
            .map(|k| Wall {
                low: line(p(k, 0.0), p(k + 1, 0.0)),
                high: line(p(k, more), p(k + 1, more)),
            })
            .collect();
        match inside {
            true => back(&w),
            false => w,
        }
    }

    fn outline(walls: Vec<Wall>, start: P2, entry: f64, tab: f64) -> Outline {
        Outline {
            walls,
            start,
            entry,
            tab,
            title: "Outline".into(),
        }
    }

    /// How near the wire's middle comes to the walls where it cuts one, and how far off it is
    /// at most (corners left out).
    fn kept(c: &Cut, walls: &[Wall], pass: usize) -> (f64, f64) {
        let l = lines(walls, 1e-4);
        let (mut lo, mut hi) = (f64::MAX, 0.0f64);
        for r in c.runs.iter().filter(|r| r.wall && r.pass == pass) {
            for w in &r.way {
                for i in 0..=10 {
                    for (k, l) in l.iter().enumerate() {
                        let p = w.level(k).at(f64::from(i) / 10.0);
                        let d = offset2d::distance(std::slice::from_ref(l), p);
                        (lo, hi) = (lo.min(d), hi.max(d));
                    }
                }
            }
        }
        (lo, hi)
    }

    #[test]
    fn a_part_is_cut_round_and_its_tab_last() {
        let walls = bracket(3.0);
        let how = how(&[0.2, 0.15, 0.13]);
        let o = outline(walls.clone(), [10.0, -5.0], 10.0, 4.0);
        let c = cut(&o, &how).unwrap();
        assert!(c.outside);
        for (p, pass) in how.passes.iter().enumerate() {
            let (lo, hi) = kept(&c, &walls, p);
            assert!((lo - pass.off).abs() < 1e-3, "{p} {lo}");
            // (a corner is gone round)
            assert!((hi - pass.off).abs() < 1e-3, "{p} {hi}");
        }
        // there and back again, the wire on the right when it goes round and on the left back
        let sides: Vec<Option<bool>> = (c.steps.iter())
            .filter_map(|s| match s {
                Step::Side(s) => Some(*s),
                _ => None,
            })
            .collect();
        let (l, r) = (Some(true), Some(false));
        assert_eq!(
            sides,
            [r, None, l, None, r, None, r, None, l, None, r, None]
        );
        // the stop comes after the last pass round and before the tab
        let at = |f: fn(&Step) -> bool| c.steps.iter().position(f).unwrap();
        let stop = at(|s| matches!(s, Step::Stop(_)));
        let data = c.steps[..stop]
            .iter()
            .filter(|s| matches!(s, Step::Data { .. }));
        assert_eq!(data.count(), 3);
        // until then the tab is left standing: nothing was cut in the last four millimetres
        let gone: Vec<&Run> = c.runs.iter().filter(|r| r.wall).collect();
        assert_eq!(gone.len(), 6);
        let before: f64 = gone[0].way.iter().map(|w| w.low.length()).sum();
        let tab: f64 = gone[3].way.iter().map(|w| w.low.length()).sum();
        assert!((tab - 4.4).abs() < 1e-6, "{tab}");
        let round = before + tab - 0.4;
        let grown = offset2d::offset(&[lines(&walls, 1e-4)[0].clone()], 0.2, 1e-4);
        let whole: f64 = (0..grown[0].len())
            .map(|i| far(grown[0][i], grown[0][(i + 1) % grown[0].len()]))
            .sum();
        assert!((round - whole).abs() < 0.01, "{round} {whole}");
        assert!(matches!(c.steps.last(), Some(Step::Break)));
        // the program worked out here lies where the wire is
        let own = How {
            control: false,
            ..how.clone()
        };
        let d = cut(&o, &own).unwrap();
        assert!(!d.steps.iter().any(|s| matches!(s, Step::Side(_))));
        assert_eq!(d.runs.len(), c.runs.len());
        let first = d.steps.iter().find_map(|s| match s {
            Step::Line { low, .. } => Some(*low),
            _ => None,
        });
        assert_eq!(first, Some([10.0, -0.2]));
    }

    #[test]
    fn an_opening_is_cut_round_from_within() {
        // a hole of 20: the material on the left, so clockwise
        let hole = vec![Wall::upright(Seg::Arc {
            a: [10.0, 0.0],
            b: [10.0, 0.0],
            c: [0.0, 0.0],
            ccw: false,
        })];
        let how = how(&[0.2, 0.15]);
        let c = cut(&outline(hole.clone(), [0.0, 0.0], 0.0, 0.0), &how).unwrap();
        assert!(!c.outside);
        for p in 0..2 {
            let (lo, hi) = kept(&c, &hole, p);
            let off = how.passes[p].off;
            assert!((lo - off).abs() < 1e-3 && (hi - off).abs() < 1e-3);
        }
        // the slug is taken out after the first pass, from where the wire goes on each time
        let told: Vec<&str> = (c.steps.iter())
            .filter_map(|s| match s {
                Step::Stop(t) => Some(t.as_str()),
                _ => None,
            })
            .collect();
        assert_eq!(told.len(), 1);
        assert!(told[0].contains("inside"));
        let way = TAU * 9.8 + 9.8 * 2.0 + 0.2 * 0.98;
        let first: f64 = (c.runs.iter().filter(|r| r.pass == 0))
            .map(Run::length)
            .sum();
        assert!((first - way).abs() < 0.3, "{first} {way}");
        assert!((c.minutes(&how.passes) - (first / 2.0 + first / 4.0)).abs() < 0.2);
    }

    /// How far a wire's middle is off a wall's plane, at most and at least, over its walls.
    fn off_planes(c: &Cut, walls: &[Wall], h: f64) -> (f64, f64) {
        type P3 = [f64; 3];
        let at = |p: P2, z: f64| -> P3 { [p[0], p[1], z] };
        let sub = |a: P3, b: P3| -> P3 { [a[0] - b[0], a[1] - b[1], a[2] - b[2]] };
        let x = |a: P3, b: P3| -> P3 {
            [
                a[1] * b[2] - a[2] * b[1],
                a[2] * b[0] - a[0] * b[2],
                a[0] * b[1] - a[1] * b[0],
            ]
        };
        let dot = |a: P3, b: P3| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
        let planes: Vec<(P3, P3)> = walls
            .iter()
            .map(|w| {
                let (a, b, c) = (at(w.low.a(), 0.0), at(w.low.b(), 0.0), at(w.high.a(), h));
                let n = x(sub(b, a), sub(c, a));
                let l = dot(n, n).sqrt();
                (a, n.map(|v| v / l))
            })
            .collect();
        let (mut lo, mut hi) = (f64::MAX, f64::MIN);
        for w in c.runs.iter().filter(|r| r.wall).flat_map(|r| &r.way) {
            for (p, z) in [
                (w.low.at(0.0), 0.0),
                (w.low.at(1.0), 0.0),
                (w.high.at(0.0), h),
                (w.high.at(0.5), h),
            ] {
                // (off the nearest of them: outside a convex piece the farthest out counts)
                let all = planes.iter().map(|(a, n)| dot(sub(at(p, z), *a), *n));
                let d = match c.outside {
                    true => all.fold(f64::MIN, f64::max),
                    false => all.map(|v| -v).fold(f64::MIN, f64::max).abs(),
                };
                (lo, hi) = (lo.min(d), hi.max(d));
            }
        }
        (lo, hi)
    }

    #[test]
    fn walls_that_lean_are_kept_off_squarely() {
        // three degrees wider above, a part and the opening for it
        let more = 20.0 * 3f64.to_radians().tan();
        let part = funnel(15.0, 10.0, more, false);
        let how = how(&[0.2]);
        let c = cut(&outline(part.clone(), [0.0, -18.0], 15.0, 4.0), &how).unwrap();
        assert!((c.lean.to_degrees() - 4.24).abs() < 0.01, "{}", c.lean);
        let (lo, hi) = off_planes(&c, &part, 20.0);
        assert!(
            (lo - 0.2).abs() < 1e-9 && (hi - 0.2).abs() < 1e-9,
            "{lo} {hi}"
        );
        // given as an angle: the upper end to the right of its way, where it is wider outside
        let angle = How {
            angle: true,
            ..how.clone()
        };
        let c = cut(&outline(part, [0.0, -18.0], 15.0, 4.0), &angle).unwrap();
        let tapers: Vec<f64> = (c.steps.iter())
            .filter_map(|s| match s {
                Step::Taper(Some(a)) => Some(*a),
                _ => None,
            })
            .collect();
        assert!(tapers.len() == 2 && tapers.iter().all(|a| (a + 3.0).abs() < 1e-9));
        let hole = funnel(15.0, 10.0, more, true);
        let c = cut(&outline(hole, [0.0, 0.0], 25.0, 0.0), &angle).unwrap();
        assert!(!c.outside);
        // the opening is wider above too: to the left of its way, which goes clockwise
        assert!(c.steps.iter().any(|s| *s == Step::Taper(Some(3.0))
            || matches!(s, Step::Taper(Some(a)) if (a - 3.0).abs() < 1e-9)));
    }

    #[test]
    fn a_square_turns_into_a_circle() {
        // below a square, above the circle that stands in it
        let p = |k: usize| {
            let (s, c) = (0.5 * PI * k as f64 + 0.25 * PI).sin_cos();
            [c, s]
        };
        let walls: Vec<Wall> = (0..4)
            .map(|k| {
                let (a, b) = (p(k), p(k + 1));
                let at = |v: P2, r: f64| [v[0] * r, v[1] * r];
                Wall {
                    low: line(at(a, 15.0 * 2f64.sqrt()), at(b, 15.0 * 2f64.sqrt())),
                    high: Seg::Arc {
                        a: at(a, 15.0),
                        b: at(b, 15.0),
                        c: [0.0, 0.0],
                        ccw: true,
                    },
                }
            })
            .collect();
        let how = how(&[0.2, 0.15]);
        let c = cut(&outline(walls.clone(), [25.0, 0.0], 105.0, 3.0), &how).unwrap();
        // in straight moves of both ends, and no nearer than the pass wants it
        assert!(!c.steps.iter().any(|s| matches!(s, Step::Arc { .. })));
        for p in 0..2 {
            let (lo, hi) = kept(&c, &walls, p);
            let off = how.passes[p].off;
            assert!(lo > off - 2e-3, "{lo}");
            // (round a corner that leans it goes along two planes)
            assert!(hi < off * 1.45 + 0.01, "{hi}");
        }
        let e = cut(
            &outline(walls, [25.0, 0.0], 105.0, 3.0),
            &How { angle: true, ..how },
        )
        .unwrap_err();
        assert!(e.contains("one angle"), "{e}");
    }

    #[test]
    fn what_the_wire_cannot_do_is_refused() {
        let how = how(&[0.2, 0.15]);
        let fail = |w: Vec<Wall>, start: P2, tab: f64| {
            cut(&outline(w, start, 10.0, tab), &how).unwrap_err()
        };
        // a corner rounder than the wire gets in
        assert!(fail(bracket(0.15), [10.0, -5.0], 4.0).contains("too thick"));
        // a start hole in the material
        assert!(fail(bracket(3.0), [10.0, 5.0], 4.0).contains("start hole"));
        // a part that falls before it is finished
        assert!(fail(bracket(3.0), [10.0, -5.0], 0.0).contains("leave a tab"));
        // an outline that does not close
        let mut open = bracket(3.0);
        open.pop();
        assert!(fail(open, [10.0, -5.0], 4.0).contains("not closed"));
        // a slot narrower than the wire is thick
        let slot = [
            [0.0, 0.0],
            [20.0, 0.0],
            [20.0, 10.0],
            [10.15, 10.0],
            [10.15, 5.0],
            [9.85, 5.0],
            [9.85, 10.0],
            [0.0, 10.0],
        ];
        let slot = (0..8).map(|i| Wall::upright(line(slot[i], slot[(i + 1) % 8])));
        assert!(fail(slot.collect(), [10.0, -5.0], 4.0).contains("too thick"));
    }
}
