//! Driven tools on a lathe: what an end mill, a drill or a tap in the turret does while the
//! spindle stands still or turns as an axis, `C`.
//!
//! Its cuts are a milling program ([`crate::post::Program`]) seen along the tool, counted from
//! the clamping's zero. From the front they have the lathe's own X, Y and Z; from the side, with
//! `C` turned to an angle, `x` runs along the lathe's Z, `z` away from its axis, and `y` is its Y
//! the other way. Written out, a hole in the front is one the spindle is turned to; cuts across
//! the front go round the spindle's axis as well as along X, which the control works out of X
//! and Y by itself (`G12.1` on Fanuc, `G112` on Haas); cuts on the side leave the spindle where
//! it is, and off the middle of the work they need a Y axis.
//!
//! Haas's training manual of live tooling and Fanuc's operator's manual of the 0i-F for lathes
//! say what these controls take.

use crate::arcfit;
use crate::control::{Arcs, Part, Value, W};
use crate::post::{Cycle, Move, Program};
use crate::turn::along_arc;
use crate::turn_post::Writer;

/// Which way a driven tool points.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Toward {
    /// Along the axis, at the front of the work.
    Front,
    /// At the axis, with the spindle turned to this angle (degrees).
    Side(f64),
}

/// The cuts of a driven tool from one side.
#[derive(Clone, Debug, PartialEq)]
pub struct Live {
    pub from: Toward,
    /// How fast it turns (rpm).
    pub rpm: f64,
    /// Moves that cut nothing go at this speed where the control knows none at rapid (mm/min).
    pub travel: f64,
    pub program: Program,
}

/// A place along a program, each axis as far as it is known.
type Known = [Option<f64>; 3];

/// What a driven tool does, holes in single moves.
#[derive(Clone, Debug, PartialEq)]
enum Step {
    Note(String),
    Rapid([f64; 3]),
    Cut([f64; 3], f64),
    Arc {
        to: [f64; 3],
        c: [f64; 2],
        ccw: bool,
        feed: f64,
    },
    /// A thread down to this `z`, and back to where the tool stands.
    Tap {
        bottom: f64,
        pitch: f64,
    },
    Dwell(f64),
}

/// The moves of `prog` with every place known: what comes before the first known place only
/// says how high.
fn steps(prog: &Program) -> Vec<Step> {
    let mut at: Known = [None; 3];
    let mut out: Vec<Step> = Vec::new();
    let go = |at: &mut Known, to: Known| {
        for k in 0..3 {
            at[k] = to[k].or(at[k]);
        }
        Some([at[0]?, at[1]?, at[2]?])
    };
    for m in &prog.moves {
        match m {
            Move::Note(n) => out.push(Step::Note(n.clone())),
            Move::Rapid { x, y, z } => out.extend(go(&mut at, [*x, *y, *z]).map(Step::Rapid)),
            Move::Cut { x, y, z, feed, .. } => {
                out.extend(go(&mut at, [*x, *y, *z]).map(|p| Step::Cut(p, *feed)));
            }
            Move::Arc {
                x,
                y,
                z,
                cx,
                cy,
                ccw,
                feed,
            } => {
                let to = [*x, *y, *z];
                at = to.map(Some);
                out.push(Step::Arc {
                    to,
                    c: [*cx, *cy],
                    ccw: *ccw,
                    feed: *feed,
                });
            }
            Move::Dwell(s) => out.push(Step::Dwell(*s)),
            Move::Drill {
                x,
                y,
                bottom,
                retract,
                feed,
                cycle,
            } => {
                let start = at[2].unwrap_or(*retract).max(*retract);
                at = [Some(*x), Some(*y), Some(start)];
                let to = |z: f64| [*x, *y, z];
                out.extend([Step::Rapid(to(start)), Step::Rapid(to(*retract))]);
                match *cycle {
                    Cycle::Drill => out.push(Step::Cut(to(*bottom), *feed)),
                    Cycle::Dwell(s) => {
                        out.extend([Step::Cut(to(*bottom), *feed), Step::Dwell(s)]);
                    }
                    Cycle::Bore => out.extend([
                        Step::Cut(to(*bottom), *feed),
                        Step::Cut(to(*retract), *feed),
                    ]),
                    Cycle::Peck(q) => {
                        // back down at rapid to a little above the last peck's bottom
                        let gap = (0.1 * q).clamp(0.05, 0.5);
                        let mut from = *retract;
                        loop {
                            let next = (from - q.max(1e-3)).max(*bottom);
                            if from < *retract {
                                out.push(Step::Rapid(to(from + gap)));
                            }
                            out.push(Step::Cut(to(next), *feed));
                            if next <= *bottom {
                                break;
                            }
                            out.push(Step::Rapid(to(*retract)));
                            from = next;
                        }
                    }
                    Cycle::Tap(pitch) => out.push(Step::Tap {
                        bottom: *bottom,
                        pitch,
                    }),
                }
                out.push(Step::Rapid(to(start)));
            }
            // (the lathe's program changes the tools and starts them)
            _ => {}
        }
    }
    out
}

impl Live {
    /// The places the tool goes through, and whether it cuts on the way there; arcs in chords.
    pub fn places(&self) -> Vec<([f64; 3], bool)> {
        let mut at: Option<[f64; 3]> = None;
        let mut out = Vec::new();
        for s in steps(&self.program) {
            match s {
                Step::Rapid(p) => out.push((p, false)),
                Step::Cut(p, _) => out.push((p, true)),
                Step::Arc { to, c, ccw, .. } => {
                    let from = at.unwrap_or(to);
                    let way = along_arc([from[0], from[1]], [to[0], to[1]], c, ccw, 0.01);
                    let n = way.len() as f64;
                    let z = |k: usize| from[2] + (to[2] - from[2]) * (k + 1) as f64 / n;
                    out.extend((way.iter().enumerate()).map(|(k, q)| ([q[0], q[1], z(k)], true)));
                }
                Step::Tap { bottom, .. } => {
                    let Some(p) = at else { continue };
                    out.extend([([p[0], p[1], bottom], true), (p, true)]);
                }
                Step::Note(_) | Step::Dwell(_) => {}
            }
            at = out.last().map(|o: &([f64; 3], bool)| o.0);
        }
        out
    }

    /// The ways it cuts that lead across the tool, seen along it.
    fn aslant(&self) -> Vec<[[f64; 2]; 2]> {
        let p = self.places();
        (p.windows(2).filter(|w| w[1].1))
            .map(|w| [0, 1].map(|k| [w[k].0[0], w[k].0[1]]))
            .filter(|[a, b]| (a[0] - b[0]).hypot(a[1] - b[1]) > 1e-6)
            .collect()
    }

    /// Whether it cuts across the front, so that the spindle turns with the cut.
    pub fn across(&self) -> bool {
        self.from == Toward::Front && !self.aslant().is_empty()
    }

    /// How far off the middle of the work its cuts from the side go: what the Y axis travels.
    pub fn aside(&self) -> f64 {
        match self.from {
            Toward::Front => 0.0,
            Toward::Side(_) => (self.places().iter()).fold(0.0, |far, p| p.0[1].abs().max(far)),
        }
    }

    /// How near the axis cuts across the front come, where the spindle has to hurry.
    pub fn nearest(&self) -> Option<f64> {
        if self.from != Toward::Front {
            return None;
        }
        let near = self.aslant().into_iter().map(|[a, b]| {
            let d = [b[0] - a[0], b[1] - a[1]];
            let t = -(a[0] * d[0] + a[1] * d[1]) / (d[0] * d[0] + d[1] * d[1]);
            let t = t.clamp(0.0, 1.0);
            (a[0] + t * d[0]).hypot(a[1] + t * d[1])
        });
        near.min_by(f64::total_cmp)
    }

    /// Whether it taps.
    pub fn taps(&self) -> bool {
        (self.program.moves.iter()).any(|m| {
            matches!(
                m,
                Move::Drill {
                    cycle: Cycle::Tap(_),
                    ..
                }
            )
        })
    }

    /// The same with its curves as arcs, `tol` off at most, where the control has arcs.
    pub(crate) fn fitted(&self, tol: f64) -> Live {
        match tol > 0.0 {
            true => Live {
                program: arcfit::fit(&self.program, tol),
                ..self.clone()
            },
            false => self.clone(),
        }
    }
}

/// An angle as it is written: a whole turn is none.
fn turn(degrees: f64) -> f64 {
    let d = degrees.rem_euclid(360.0);
    // (what is a whole turn once written)
    if d > 359.9999 {
        0.0
    } else {
        d
    }
}

/// How places are said.
#[derive(Clone, Copy, PartialEq)]
enum Seen {
    /// A hole in the front: the spindle turned to it.
    Hole,
    /// The front as a flat picture of X and Y; X a diameter or not.
    Flat(f64),
    /// From the side; whether it goes off the middle.
    Side(bool),
}

impl Writer<'_> {
    /// A driven tool's cuts.
    pub(crate) fn live(&mut self, l: &Live) {
        let l = &match self.style.arcs {
            Arcs::None => l.clone(),
            _ => l.fitted(self.o.post.arc_tolerance),
        };
        if self.st.running {
            self.o.put(Part::SpindleOff, &|_| None);
            self.st.running = false;
        }
        if !self.st.live {
            self.o.put(Part::LiveOn, &|_| None);
            self.st.live = true;
            self.st.angle = None;
        }
        (self.st.mode, self.st.at, self.st.feed) = (None, [None; 2], None);
        self.st.said.clear();
        // (a tap is turned by its own words)
        if !l.taps() && self.st.spun != Some(l.rpm) {
            let rpm = l.rpm;
            self.o.put(Part::LiveSpin, &|w| {
                (w == W::Rpm).then_some(Value::Number(rpm))
            });
            self.st.spun = Some(rpm);
        }
        if self.o.post.coolant && !self.st.wet {
            self.st.wet = self.o.put(Part::CoolantOn, &|_| None);
        }
        let steps = steps(&l.program);
        let first = steps.iter().find_map(|s| match s {
            Step::Rapid(p) | Step::Cut(p, _) => Some(*p),
            _ => None,
        });
        let Some(first) = first else { return };
        match l.from {
            Toward::Side(c) => {
                self.index(c, None, true);
                self.o.put(Part::SideOn, &|_| None);
                // (over the work before along it)
                let y = l.aside() > 1e-6;
                self.reach(Seen::Side(y), first, &[W::Xw]);
                self.steps(Seen::Side(y), &steps, l);
                if y {
                    self.say(Part::LiveRapid, &[(W::Yw, 'Y', 0.0)], None, None);
                }
                self.o.put(Part::SideOff, &|_| None);
            }
            Toward::Front if l.across() => {
                // from a place on X, where the flat picture begins
                let start = [first[0].hypot(first[1]), 0.0, first[2]];
                self.release();
                self.reach_hole(start, false);
                self.o.put(Part::PolarOn, &|_| None);
                self.st.said.clear();
                (self.st.mode, self.st.feed) = (None, None);
                let seen = Seen::Flat(match self.style.polar_diameter {
                    true => 2.0,
                    false => 1.0,
                });
                for (_, c, v) in self.places(seen, start) {
                    self.st.said.push((c, self.style.number(v)));
                }
                self.steps(seen, &steps, l);
                self.o.put(Part::PolarOff, &|_| None);
                // (where the spindle stands now only the control knows)
                self.st.angle = None;
            }
            Toward::Front => {
                self.reach_hole(first, true);
                self.steps(Seen::Hole, &steps, l);
            }
        }
        (self.st.mode, self.st.feed) = (None, None);
        self.st.said.clear();
    }

    /// The driven tool and the spindle as an axis done with.
    pub(crate) fn live_over(&mut self) {
        if !self.st.live {
            return;
        }
        if self.st.spun.take().is_some() {
            self.o.put(Part::LiveStop, &|_| None);
        }
        self.release();
        self.o.put(Part::LiveOff, &|_| None);
        self.st.live = false;
        self.st.angle = None;
        (self.st.mode, self.st.at, self.st.feed) = (None, [None; 2], None);
    }

    fn release(&mut self) {
        if self.st.held {
            self.o.put(Part::Unclamp, &|_| None);
            self.st.held = false;
        }
    }

    /// The spindle turned to `c` degrees, and held there if asked; the tool over `x` meanwhile.
    fn index(&mut self, c: f64, x: Option<f64>, hold: bool) {
        let c = turn(c);
        let same = (self.st.angle).is_some_and(|a| self.style.number(a) == self.style.number(c));
        let x = x.map(|x| (W::Xw, 'X', x));
        if same {
            if let Some(x) = x {
                self.say(Part::LiveRapid, &[x], None, None);
            }
        } else {
            self.release();
            self.st.said.retain(|s| s.0 != 'C');
            let to: Vec<_> = x.into_iter().chain([(W::Cw, 'C', c)]).collect();
            self.say(Part::LiveRapid, &to, None, None);
            self.st.angle = Some(c);
        }
        if hold && !self.st.held {
            self.st.held = self.o.put(Part::Clamp, &|_| None);
        }
    }

    /// In front of the work over a hole, the spindle held for it or not.
    fn reach_hole(&mut self, p: [f64; 3], hold: bool) {
        let r = p[0].hypot(p[1]);
        let c = match r > 1e-6 {
            true => p[1].atan2(p[0]).to_degrees(),
            false => 0.0,
        };
        self.index(c, Some(2.0 * r), hold);
        self.say(Part::LiveRapid, &[(W::Zw, 'Z', p[2])], None, None);
    }

    /// To a first place: what `before` names, then the rest.
    fn reach(&mut self, seen: Seen, p: [f64; 3], before: &[W]) {
        let to = self.places(seen, p);
        let (a, b): (Vec<_>, Vec<_>) = to.into_iter().partition(|t| before.contains(&t.0));
        for part in [a, b] {
            self.say(Part::LiveRapid, &part, None, None);
        }
    }

    /// A place in the words of the control.
    fn places(&self, seen: Seen, p: [f64; 3]) -> Vec<(W, char, f64)> {
        match seen {
            Seen::Hole => vec![(W::Zw, 'Z', p[2])],
            Seen::Flat(k) => {
                let (word, letter) = match self.style.has(Part::PolarLine, W::Yw) {
                    true => (W::Yw, 'Y'),
                    false => (W::Cw, 'C'),
                };
                vec![
                    (W::Xw, 'X', k * p[0]),
                    (word, letter, p[1]),
                    (W::Zw, 'Z', p[2]),
                ]
            }
            Seen::Side(y) => {
                let mut to = vec![(W::Xw, 'X', 2.0 * p[2])];
                if y {
                    to.push((W::Yw, 'Y', -p[1]));
                }
                to.push((W::Zw, 'Z', p[0]));
                to
            }
        }
    }

    /// A move in words: those that say something new, and a centre with them.
    fn say(
        &mut self,
        p: Part,
        to: &[(W, char, f64)],
        centre: Option<&[(W, char, f64)]>,
        feed: Option<f64>,
    ) {
        let always = self.style.repeat || centre.is_some();
        let said = |v: f64| self.style.number(v);
        let new: Vec<(W, char, f64)> = (to.iter())
            .filter(|(_, c, v)| {
                let was = self.st.said.iter().find(|s| s.0 == *c);
                always || was.is_none_or(|s| s.1 != said(*v))
            })
            .copied()
            .collect();
        if new.is_empty() {
            return;
        }
        for (_, c, v) in to {
            let now = said(*v);
            match self.st.said.iter_mut().find(|s| s.0 == *c) {
                Some(s) => s.1 = now,
                None => self.st.said.push((*c, now)),
            }
        }
        let feed = feed.map(|f| {
            let s = self.style.number(f);
            let other = self.style.repeat || self.st.feed.as_deref() != Some(&s);
            self.st.feed = Some(s.clone());
            (s, other)
        });
        let mode = always || self.st.mode != Some(p);
        self.o.put_move(p, mode, &|w| {
            let word = |(k, c, v): &(W, char, f64)| (*k == w).then_some(Value::Axis(*c, *v));
            let plain = |(k, _, v): &(W, char, f64)| {
                let same = matches!((w, *k), (W::X, W::Xw) | (W::Y, W::Yw) | (W::Z, W::Zw));
                same.then_some(Value::Place(*v))
            };
            (new.iter().find_map(word))
                .or_else(|| to.iter().find_map(plain))
                .or_else(|| centre?.iter().find_map(word))
                .or_else(|| match (w, feed.as_ref()?) {
                    (W::Fw, (s, true)) => Some(Value::Text(format!("F{s}"))),
                    (W::Feed, (s, _)) => Some(Value::Text(s.clone())),
                    _ => None,
                })
        });
        // (an arc's word is not left in force)
        self.st.mode = centre.is_none().then_some(p);
    }

    fn steps(&mut self, seen: Seen, steps: &[Step], l: &Live) {
        let (rapid, line) = match seen {
            Seen::Flat(_) => (Part::PolarRapid, Part::PolarLine),
            _ => (Part::LiveRapid, Part::LiveLine),
        };
        let mut at = None::<[f64; 3]>;
        for s in steps {
            match s {
                Step::Note(n) => self.o.remark(n),
                Step::Dwell(s) => {
                    let s = *s;
                    self.o.put(Part::Dwell, &|w| match w {
                        W::Seconds => Some(Value::Number(s)),
                        W::Ms => Some(Value::Number(1000.0 * s)),
                        _ => None,
                    });
                }
                Step::Rapid(p) => {
                    let aside = at.is_none_or(|a| a[0] != p[0] || a[1] != p[1]);
                    at = Some(*p);
                    if seen == Seen::Hole && aside {
                        // (up first, if it is up: the next hole is turned to in front of the work)
                        self.reach_hole(*p, true);
                        continue;
                    }
                    let to = self.places(seen, *p);
                    match self.style.empty(rapid) {
                        true => self.say(line, &to, None, Some(l.travel)),
                        false => self.say(rapid, &to, None, None),
                    }
                }
                Step::Cut(p, feed) => {
                    at = Some(*p);
                    let to = self.places(seen, *p);
                    self.say(line, &to, None, Some(*feed));
                }
                Step::Arc { to, c, ccw, feed } => {
                    let from = at.unwrap_or(*to);
                    at = Some(*to);
                    self.live_arc(seen, (from, *to), *c, *ccw, *feed);
                }
                Step::Tap { bottom, pitch } => self.tap(seen, *bottom, *pitch, l),
            }
        }
    }

    fn live_arc(
        &mut self,
        seen: Seen,
        (from, to): ([f64; 3], [f64; 3]),
        c: [f64; 2],
        ccw: bool,
        feed: f64,
    ) {
        let level = from[2] == to[2];
        if self.style.arcs == Arcs::None || (self.style.arcs == Arcs::Flat && !level) {
            let line = match seen {
                Seen::Flat(_) => Part::PolarLine,
                _ => Part::LiveLine,
            };
            let way = along_arc([from[0], from[1]], [to[0], to[1]], c, ccw, 0.002);
            let n = way.len() as f64;
            for (k, q) in way.into_iter().enumerate() {
                let z = from[2] + (to[2] - from[2]) * (k + 1) as f64 / n;
                let words = self.places(seen, [q[0], q[1], z]);
                self.say(line, &words, None, Some(feed));
            }
            return;
        }
        let p = match (seen, ccw) {
            (Seen::Flat(_), true) => Part::PolarCcw,
            (Seen::Flat(_), false) => Part::PolarCw,
            (_, true) => Part::LiveCcw,
            (_, false) => Part::LiveCw,
        };
        let (a, b) = (
            [from[0] - c[0], from[1] - c[1]],
            [to[0] - c[0], to[1] - c[1]],
        );
        let sweep = (a[0] * b[1] - a[1] * b[0]).atan2(a[0] * b[0] + a[1] * b[1]);
        let sweep = (if ccw { sweep } else { -sweep }).rem_euclid(std::f64::consts::TAU);
        let sweep = match sweep < 1e-9 {
            true => std::f64::consts::TAU,
            false => sweep,
        };
        // (a radius alone does not say which of two arcs: no more than half a turn of it)
        if self.style.has(p, W::Rw) && sweep > 3.1 {
            let (s, k) = (0.5 * if ccw { sweep } else { -sweep }).sin_cos();
            let mid = [
                c[0] + a[0] * k - a[1] * s,
                c[1] + a[0] * s + a[1] * k,
                0.5 * (from[2] + to[2]),
            ];
            self.live_arc(seen, (from, mid), c, ccw, feed);
            self.live_arc(seen, (mid, to), c, ccw, feed);
            return;
        }
        let way = [c[0] - from[0], c[1] - from[1]];
        let r = (W::Rw, 'R', way[0].hypot(way[1]));
        let centre = match seen {
            Seen::Side(_) => [(W::Jw, 'J', -way[1]), (W::Kw, 'K', way[0]), r],
            _ => [(W::Iw, 'I', way[0]), (W::Jw, 'J', way[1]), r],
        };
        let mut words = self.places(seen, to);
        // (along the tool only where it goes down meanwhile)
        if level {
            let deep = if matches!(seen, Seen::Side(_)) {
                'X'
            } else {
                'Z'
            };
            words.retain(|w| w.1 != deep);
        }
        self.say(p, &words, Some(&centre), Some(feed));
    }

    /// A thread: the tool stands over its hole.
    fn tap(&mut self, seen: Seen, bottom: f64, pitch: f64, l: &Live) {
        let (p, word, letter, to) = match seen {
            Seen::Side(_) => (Part::TapSide, W::Xw, 'X', 2.0 * bottom),
            _ => (Part::TapFront, W::Zw, 'Z', bottom),
        };
        let fine = self.style.fine(pitch);
        self.o.put(p, &|w| match w {
            W::Xw | W::Zw if w == word => Some(Value::Axis(letter, to)),
            W::X if word == W::Xw => Some(Value::Place(to)),
            W::Z if word == W::Zw => Some(Value::Place(to)),
            W::Pitch => Some(Value::Text(fine.clone())),
            W::Rpm => Some(Value::Number(l.rpm)),
            W::Feed => Some(Value::Number(l.rpm * pitch)),
            _ => None,
        });
        // (it ends where it began)
        (self.st.mode, self.st.feed) = (None, None);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::post::{Dialect, Post};
    use crate::turn::Move as Turn;
    use crate::turn_post::{write, Program as Lathe};
    use std::sync::Arc;

    fn rapid(x: f64, y: f64, z: f64) -> Move {
        Move::Rapid {
            x: Some(x),
            y: Some(y),
            z: Some(z),
        }
    }

    fn cut(x: f64, y: f64, z: f64) -> Move {
        Move::Cut {
            x: Some(x),
            y: Some(y),
            z: Some(z),
            feed: 200.0,
            restate: false,
        }
    }

    fn hole(x: f64, y: f64, bottom: f64, retract: f64, cycle: Cycle) -> Move {
        Move::Drill {
            x,
            y,
            bottom,
            retract,
            feed: 100.0,
            cycle,
        }
    }

    fn live(from: Toward, moves: Vec<Move>) -> Live {
        Live {
            from,
            rpm: 3000.0,
            travel: 4000.0,
            program: Program {
                moves,
                ..Program::default()
            },
        }
    }

    fn text(d: Dialect, all: &[Live]) -> Result<String, String> {
        let mut moves = vec![
            Turn::Setup {
                offset: 0,
                note: "FRONT".into(),
            },
            Turn::Tool {
                number: 7,
                note: "MILL".into(),
            },
        ];
        moves.extend(all.iter().cloned().map(|l| Turn::Live(Arc::new(l))));
        moves.extend([
            Turn::Tool {
                number: 1,
                note: "TURNING".into(),
            },
            Turn::Speed {
                surface: Some(180.0),
                turns: 1000.0,
                most: 2500.0,
            },
            Turn::Rapid {
                z: Some(2.0),
                x: Some(9.0),
            },
        ]);
        let p = Lathe {
            notes: vec!["SHAFT".into()],
            moves,
        };
        let post = Post {
            dialect: d,
            coolant: true,
            ..Post::default()
        };
        write(&p, &post)
    }

    /// Holes in the front, a keyway, cuts across the front, and a cut on the side off the middle.
    fn all() -> [Live; 4] {
        [
            live(
                Toward::Front,
                vec![
                    rapid(10.0, 0.0, 5.0),
                    hole(10.0, 0.0, -8.0, 2.0, Cycle::Drill),
                    hole(0.0, 10.0, -8.0, 2.0, Cycle::Peck(4.0)),
                ],
            ),
            live(
                Toward::Side(90.0),
                vec![
                    rapid(-20.0, 0.0, 20.0),
                    rapid(-20.0, 0.0, 16.0),
                    cut(-20.0, 0.0, 12.0),
                    cut(-35.0, 0.0, 12.0),
                    rapid(-35.0, 0.0, 20.0),
                ],
            ),
            live(
                Toward::Front,
                vec![
                    rapid(14.0, 6.0, 5.0),
                    rapid(14.0, 6.0, -3.0),
                    cut(0.0, 6.0, -3.0),
                    Move::Arc {
                        x: -6.0,
                        y: 0.0,
                        z: -3.0,
                        cx: 0.0,
                        cy: 0.0,
                        ccw: true,
                        feed: 200.0,
                    },
                    rapid(-6.0, 0.0, 5.0),
                ],
            ),
            live(
                Toward::Side(0.0),
                vec![
                    rapid(-20.0, 4.0, 20.0),
                    cut(-20.0, 4.0, 12.0),
                    Move::Arc {
                        x: -24.0,
                        y: 8.0,
                        z: 12.0,
                        cx: -24.0,
                        cy: 4.0,
                        ccw: true,
                        feed: 200.0,
                    },
                    rapid(-24.0, 8.0, 20.0),
                ],
            ),
        ]
    }

    /// `want` among the lines of `text`, one right after the other.
    fn runs(text: &str, want: &[&str]) {
        let lines: Vec<&str> = text.lines().collect();
        let there = lines.windows(want.len()).any(|w| w == want);
        assert!(there, "{want:?} not in\n{text}");
    }

    #[test]
    fn a_haas_drills_and_mills_with_its_spindle_as_an_axis() {
        let t = text(Dialect::HaasLathe, &all()).unwrap();
        runs(
            &t,
            &["T707", "G98", "M154", "G28 H0.", "G97 M133 P3000", "M08"],
        );
        // a hole off the axis: the spindle turned to it and held
        runs(&t, &["G00 X20. C0.", "M14", "Z5.", "Z2.", "G01 Z-8. F100."]);
        runs(&t, &["G00 Z5.", "M15", "C90.", "M14", "Z2.", "G01 Z-2."]);
        // from the side: along the axis at a diameter
        runs(
            &t,
            &[
                "G19",
                "G00 X40.",
                "Z-20.",
                "X32.",
                "G01 X24. F200.",
                "Z-35.",
            ],
        );
        // across the front: the spindle free, X and Y from the middle
        runs(
            &t,
            &[
                "M15",
                "G00 X30.463 C0.",
                "Z5.",
                "G17",
                "G112",
                "G00 X14. Y6.",
                "Z-3.",
            ],
        );
        runs(
            &t,
            &[
                "G01 X0. F200.",
                "G03 X-6. Y0. I0. J-6.",
                "G00 Z5.",
                "G113",
                "G18",
            ],
        );
        // on the side off the middle: Y the other way, arcs seen from the tool
        runs(
            &t,
            &[
                "X40.",
                "Y-4. Z-20.",
                "G01 X24. F200.",
                "G03 Y-8. Z-24. J0. K-4.",
            ],
        );
        runs(
            &t,
            &["Y0.", "G18", "M135", "M15", "G28 H0.", "M155", "G99", "M09"],
        );
        runs(&t, &["G50 S2500", "G96 S180 M03", "M08", "G00 X18. Z2."]);
    }

    #[test]
    fn a_fanuc_interpolates_across_the_front_by_diameters() {
        let t = text(Dialect::FanucLathe, &all()).unwrap();
        runs(
            &t,
            &[
                "G01 F1000.",
                "G12.1",
                "G01 X28. C6. F4000.",
                "Z-3.",
                "X0. F200.",
            ],
        );
        runs(&t, &["G03 X-12. C0. I0. J-6.", "G01 Z5. F4000.", "G13.1"]);
        // (no rapid move while the control works out the spindle's turning)
        let polar = t
            .split("G12.1")
            .nth(1)
            .unwrap()
            .split("G13.1")
            .next()
            .unwrap();
        assert!(!polar.contains("G00"), "{polar}");
        runs(&t, &["M32 (C AXIS FREE)", "M50 (C AXIS OFF)", "G99"]);
        // LinuxCNC has no such words of its own: said, not made up
        assert!(text(Dialect::LinuxCncLathe, &all()).is_err());
    }

    #[test]
    fn what_a_driven_tool_asks_of_the_machine() {
        let [holes, key, across, aside] = all();
        assert!(!holes.across() && across.across() && !key.across());
        assert_eq!((key.aside(), aside.aside()), (0.0, 8.0));
        assert!((across.nearest().unwrap() - 6.0).abs() < 0.02);
        assert_eq!((holes.nearest(), key.nearest()), (None, None));
        let through = live(
            Toward::Front,
            vec![rapid(9.0, 1.0, 2.0), cut(-9.0, 1.0, -1.0)],
        );
        assert!((through.nearest().unwrap() - 1.0).abs() < 1e-9);
        // threads are turned by their own words
        let tap = vec![hole(8.0, 0.0, -9.0, 2.0, Cycle::Tap(0.8))];
        let tap = live(Toward::Front, tap);
        assert!(tap.taps() && !holes.taps());
        let t = text(Dialect::HaasLathe, &[tap]).unwrap();
        assert!(t.contains("G95 Z-9. F0.8") && !t.contains("M133"), "{t}");
    }
}
