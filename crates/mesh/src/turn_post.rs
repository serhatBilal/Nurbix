//! Lathe programs, by the texts of their control ([`crate::control`]): Fanuc (G-code system A),
//! Haas, LinuxCNC, or one of your own.
//!
//! X is a diameter, Z counts from the work offset, arcs go by their centre (`I`, `K` from where
//! they start, `I` a radius), feeds are millimetres a turn, and the cutting speed is kept up by
//! the control (`G96`) under a limit set beforehand (`G50 S`, on LinuxCNC `G96 D`). The tool's
//! nose is allowed for in the path: its offset is measured to the corner the nose would have
//! were it sharp, and no nose compensation (`G41`, `G42`) is called. A thread is cut pass by
//! pass (`G32`, on LinuxCNC `G33`). Before a tool is changed the turret goes home, X first.
//!
//! LinuxCNC's documentation of lathes, `G7`, `G33`, `G95` and `G96`, and Haas's of `G32`, `G50`
//! and `G96` say what these controls take.

use crate::control::{Arcs, Part, Style, Value, W};
use crate::post::{Frame, Out, Post};
use crate::turn::{along_arc, Move, P};
use crate::turn_live::{Live, Toward};
use std::sync::Arc;

/// A lathe program: its heading (first line = title) and its moves.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Program {
    pub notes: Vec<String>,
    pub moves: Vec<Move>,
}

/// What the control has in force.
#[derive(Default)]
pub(crate) struct State {
    /// The move last written, whose word is in force.
    pub(crate) mode: Option<Part>,
    pub(crate) at: [Option<f64>; 2],
    pub(crate) feed: Option<String>,
    /// The spindle turns, and the coolant runs.
    pub(crate) running: bool,
    pub(crate) wet: bool,
    /// The spindle is an axis, held by its brake, at this angle; how fast the tool is driven;
    /// what was last said for each letter.
    pub(crate) live: bool,
    pub(crate) held: bool,
    pub(crate) angle: Option<f64>,
    pub(crate) spun: Option<f64>,
    pub(crate) said: Vec<(char, String)>,
    /// The work offset, and how many tools this clamping had.
    offset: u32,
    tools: usize,
}

pub(crate) struct Writer<'a> {
    pub(crate) o: Out<'a>,
    pub(crate) st: State,
    pub(crate) style: Arc<Style>,
    /// The tools in the order they are called.
    all: Vec<u32>,
    called: usize,
}

/// Why `style` cannot write it, if it cannot: the text it would need.
fn lacks(style: &Style, prog: &Program) -> Option<Part> {
    let any = |f: fn(&Move) -> bool| prog.moves.iter().any(f);
    let need = [
        (any(|m| matches!(m, Move::Tool { .. })), Part::TurnTool),
        (any(|m| matches!(m, Move::Thread { .. })), Part::TurnThread),
        (any(|m| matches!(m, Move::Setup { .. })), Part::TurnNext),
        (
            any(|m| {
                matches!(
                    m,
                    Move::Speed {
                        surface: Some(_),
                        ..
                    }
                )
            }),
            Part::TurnSurface,
        ),
    ];
    let live = prog.moves.iter().filter_map(|m| match m {
        Move::Live(l) => Some(l),
        _ => None,
    });
    let driven = live.flat_map(|l| {
        let tap = match l.from {
            Toward::Front => Part::TapFront,
            Toward::Side(_) => Part::TapSide,
        };
        [
            (true, Part::LiveLine),
            (l.across(), Part::PolarLine),
            (l.taps(), tap),
        ]
    });
    need.into_iter()
        .chain(driven)
        .find(|(asked, p)| *asked && style.empty(*p))
        .map(|n| n.1)
}

/// The program for the control of `post`.
pub fn write(prog: &Program, post: &Post) -> Result<String, String> {
    let Some(dialect) = post.dialect.turning() else {
        let name = post.dialect.name();
        return Err(format!("no lathe programs are written for {name}"));
    };
    let post = &Post {
        dialect,
        ..post.clone()
    };
    let style = post.style();
    if let Some(p) = lacks(&style, prog) {
        return Err(format!(
            "'{}' cannot cut this: its text '{}' is empty",
            style.name,
            p.about().name
        ));
    }
    let tool = |m: &Move| match m {
        Move::Tool { number, .. } => Some(*number),
        _ => None,
    };
    let mut w = Writer {
        o: Out::new(post, style.clone()),
        st: State::default(),
        style: style.clone(),
        all: prog.moves.iter().filter_map(tool).collect(),
        called: 0,
    };
    let frame = Frame::of(&w.o, &prog.notes, post);
    w.o.put(Part::TurnBegin, &|v| frame.word(v));
    for m in &prog.moves {
        w.step(m);
    }
    w.live_over();
    w.change(Part::TurnEnd, &|v| frame.word(v));
    Ok(style.lines_end(w.o.text))
}

/// A program that shows what `style` does: a shaft turned at both ends. Its lines, and which of
/// them the text of `p` wrote.
pub fn sample(style: &Arc<Style>, p: Part, post: &Post) -> Result<(String, Vec<bool>), String> {
    let rapid = |z: Option<f64>, x: Option<f64>| Move::Rapid { z, x };
    let cut = |z: f64, x: f64| Move::Cut { z, x, feed: 0.25 };
    let tool = |number: u32, note: &str| Move::Tool {
        number,
        note: note.into(),
    };
    let fast = Move::Speed {
        surface: Some(180.0),
        turns: 0.0,
        most: 2500.0,
    };
    let arc = |z: f64, x: f64, cz: f64, cx: f64, ccw: bool| Move::Arc {
        z,
        x,
        cz,
        cx,
        ccw,
        feed: 0.15,
    };
    let mut moves = vec![
        tool(1, "T1 outside"),
        fast.clone(),
        rapid(Some(2.0), Some(16.0)),
        cut(0.0, 16.0),
        arc(-4.0, 20.0, -4.0, 16.0, true),
        cut(-25.0, 20.0),
        arc(-30.0, 25.0, -25.0, 25.0, false),
        cut(-40.0, 30.0),
        rapid(None, Some(33.0)),
        tool(3, "T3 blade"),
        Move::Speed {
            surface: Some(90.0),
            turns: 0.0,
            most: 2000.0,
        },
        rapid(Some(-20.0), Some(21.0)),
        Move::Cut {
            z: -20.0,
            x: 17.0,
            feed: 0.08,
        },
        Move::Dwell(0.5),
        rapid(None, Some(21.0)),
    ];
    if !style.empty(Part::TurnThread) {
        moves.extend([
            tool(5, "T5 thread"),
            Move::Speed {
                surface: None,
                turns: 700.0,
                most: 2500.0,
            },
            rapid(Some(5.0), Some(19.2)),
            Move::Thread {
                z: -19.0,
                x: 19.2,
                pitch: 1.5,
            },
            rapid(None, Some(22.0)),
        ]);
    }
    if !style.empty(Part::LiveLine) {
        moves.push(tool(7, "T7 end mill"));
        moves.extend(driven(!style.empty(Part::PolarLine)).map(|l| Move::Live(Arc::new(l))));
    }
    for (p, from) in [
        (Part::TapFront, Toward::Front),
        (Part::TapSide, Toward::Side(90.0)),
    ] {
        if !style.empty(Part::LiveLine) && !style.empty(p) {
            moves.extend([tool(9, "T9 tap"), Move::Live(Arc::new(tapped(from)))]);
        }
    }
    if !style.empty(Part::TurnNext) {
        moves.extend([
            Move::Setup {
                offset: 1,
                note: "turned end for end".into(),
            },
            tool(1, "T1 outside"),
            fast,
            rapid(Some(2.0), Some(0.0)),
            cut(0.0, 0.0),
            cut(0.0, 30.0),
        ]);
    }
    let prog = Program {
        notes: vec!["sample".into(), "a shaft turned at both ends".into()],
        moves,
    };
    let by = |control: Option<Arc<Style>>| {
        write(
            &prog,
            &Post {
                control,
                ..post.clone()
            },
        )
    };
    by(Some(style.clone()))?;
    Ok(style.marked(p, &|s| by(s).unwrap_or_default()))
}

/// For the sample: a slot and a round corner on the side, two holes in the front, and with
/// `across` a rounded flat in it.
fn driven(across: bool) -> impl Iterator<Item = Live> {
    use crate::post::Move as M;
    let rapid = |x: f64, y: f64, z: f64| M::Rapid {
        x: Some(x),
        y: Some(y),
        z: Some(z),
    };
    let cut = |x: f64, y: f64, z: f64, feed: f64| M::Cut {
        x: Some(x),
        y: Some(y),
        z: Some(z),
        feed,
        restate: false,
    };
    let arc = |x: f64, y: f64, cx: f64, cy: f64, ccw: bool| M::Arc {
        x,
        y,
        z: if cx < -1.0 { 11.0 } else { -3.0 },
        cx,
        cy,
        ccw,
        feed: 300.0,
    };
    let hole = |x: f64, y: f64| M::Drill {
        x,
        y,
        bottom: -8.0,
        retract: 1.0,
        feed: 150.0,
        cycle: crate::post::Cycle::Drill,
    };
    let of = |from: Toward, moves: Vec<M>| Live {
        from,
        rpm: 3000.0,
        travel: 3000.0,
        program: crate::post::Program {
            moves,
            ..Default::default()
        },
    };
    let side = of(
        Toward::Side(90.0),
        vec![
            rapid(-34.0, 0.0, 17.0),
            cut(-34.0, 0.0, 11.0, 100.0),
            cut(-25.0, 0.0, 11.0, 300.0),
            arc(-22.0, 3.0, -25.0, 3.0, true),
            arc(-19.0, 6.0, -19.0, 3.0, false),
            rapid(-19.0, 6.0, 17.0),
        ],
    );
    let front = of(
        Toward::Front,
        vec![
            rapid(6.0, 0.0, 3.0),
            hole(6.0, 0.0),
            hole(0.0, 6.0),
            rapid(0.0, 6.0, 3.0),
        ],
    );
    let flat = of(
        Toward::Front,
        vec![
            rapid(12.0, -14.0, 3.0),
            rapid(12.0, -14.0, -3.0),
            cut(12.0, 4.0, -3.0, 300.0),
            arc(8.0, 8.0, 8.0, 4.0, true),
            cut(2.0, 8.0, -3.0, 300.0),
            arc(-2.0, 12.0, 2.0, 12.0, false),
            rapid(-2.0, 12.0, 3.0),
        ],
    );
    [side, front].into_iter().chain(across.then_some(flat))
}

/// For the sample: a thread from a side.
fn tapped(from: Toward) -> Live {
    let (x, top) = match from {
        Toward::Front => (6.0, 0.0),
        Toward::Side(_) => (-30.0, 12.5),
    };
    Live {
        from,
        rpm: 500.0,
        travel: 3000.0,
        program: crate::post::Program {
            moves: vec![
                crate::post::Move::Rapid {
                    x: Some(x),
                    y: Some(0.0),
                    z: Some(top + 3.0),
                },
                crate::post::Move::Drill {
                    x,
                    y: 0.0,
                    bottom: top - 9.0,
                    retract: top + 2.0,
                    feed: 400.0,
                    cycle: crate::post::Cycle::Tap(0.8),
                },
            ],
            ..Default::default()
        },
    }
}

impl Writer<'_> {
    /// A text that may take the tool home, stop the spindle and turn the coolant off.
    fn change(&mut self, p: Part, more: &dyn Fn(W) -> Option<Value>) {
        let (o, st) = (&self.o, &self.st);
        let (running, wet) = (st.running, st.wet);
        let lines = self.style.lines(p, true, &|w| match w {
            W::HomeW => o.within(Part::Home, &|_| None),
            W::StopW => o.within(Part::Stop, &|_| None),
            W::SpindleOffW if running => o.within(Part::SpindleOff, &|_| None),
            W::CoolantOffW if wet => o.within(Part::CoolantOff, &|_| None),
            w => more(w),
        });
        self.o.put_lines(&lines);
        self.st.running &= !self.style.has(p, W::SpindleOffW);
        // (and back on with the next tool, whatever turned it off)
        self.st.wet = false;
        (self.st.mode, self.st.at, self.st.feed) = (None, [None; 2], None);
    }

    fn step(&mut self, m: &Move) {
        match m {
            Move::Note(n) => self.o.remark(n),
            Move::Live(l) => self.live(l),
            Move::Tool { number, note } => {
                self.live_over();
                let p = match self.st.tools {
                    0 if !self.style.empty(Part::TurnFirst) => Part::TurnFirst,
                    _ => Part::TurnTool,
                };
                let note = Some(self.o.comment(note)).filter(|n| !n.is_empty());
                let next = self.all.get(self.called + 1).copied();
                let wcs = self.style.offset(self.st.offset);
                self.change(p, &|w| match w {
                    W::Note => note.clone().map(Value::Text),
                    W::ToolNo => Some(Value::Count(*number)),
                    W::Next => next.map(Value::Count),
                    W::Wcs => Some(Value::Text(wcs.clone())),
                    _ => None,
                });
                self.st.tools += 1;
                self.called += 1;
            }
            Move::Setup { offset, note } => {
                self.live_over();
                let note = Some(self.o.comment(note)).filter(|n| !n.is_empty());
                let wcs = self.style.offset(*offset);
                self.change(Part::TurnNext, &|w| match w {
                    W::Note => note.clone().map(Value::Text),
                    W::Wcs => Some(Value::Text(wcs.clone())),
                    _ => None,
                });
                (self.st.offset, self.st.tools) = (*offset, 0);
            }
            Move::Speed {
                surface,
                turns,
                most,
            } => self.speed(*surface, *turns, *most),
            Move::Dwell(s) => {
                let s = *s;
                self.o.put(Part::Dwell, &|w| match w {
                    W::Seconds => Some(Value::Number(s)),
                    W::Ms => Some(Value::Number(1000.0 * s)),
                    _ => None,
                });
            }
            Move::Rapid { z, x } => self.go(Part::TurnRapid, [*z, *x], None),
            Move::Cut { z, x, feed } => self.go(Part::TurnLine, [Some(*z), Some(*x)], Some(*feed)),
            Move::Arc {
                z,
                x,
                cz,
                cx,
                ccw,
                feed,
            } => self.arc([*z, *x], [*cz, *cx], *ccw, *feed),
            Move::Thread { z, x, pitch } => {
                let (to, pitch) = ([Some(*z), Some(*x)], *pitch);
                let moved = self.moved(to);
                let style = self.style.clone();
                self.o.put(Part::TurnThread, &|w| match w {
                    W::Pitch => Some(Value::Text(style.fine(pitch))),
                    w => place(w, to, moved),
                });
                self.st.at = to;
                // (the next cut says its word and its feed again)
                (self.st.mode, self.st.feed) = (None, None);
            }
        }
    }

    fn speed(&mut self, surface: Option<f64>, turns: f64, most: f64) {
        self.live_over();
        let p = match surface {
            Some(_) => Part::TurnSurface,
            None => Part::TurnSpin,
        };
        self.o.put(p, &|w| match w {
            W::Surface => surface.map(Value::Number),
            W::Most => Some(Value::Number(most)),
            W::Rpm => Some(Value::Number(turns.min(most).max(0.0))),
            _ => None,
        });
        self.st.running = true;
        if self.o.post.coolant && !self.st.wet {
            self.st.wet = self.o.put(Part::CoolantOn, &|_| None);
        }
    }

    /// Which of Z and X a move changes, as they are written.
    fn moved(&self, to: [Option<f64>; 2]) -> [bool; 2] {
        [(0, 1.0), (1, 2.0)].map(|(k, by)| {
            let said = |v: f64| self.style.number(by * v);
            to[k].is_some_and(|v| self.st.at[k].map(said) != Some(said(v)))
        })
    }

    fn go(&mut self, p: Part, to: [Option<f64>; 2], feed: Option<f64>) {
        let moved = self.moved(to);
        if moved == [false; 2] && !self.style.repeat {
            return;
        }
        let shown = match self.style.repeat {
            true => to.map(|t| t.is_some()),
            false => moved,
        };
        let feed = feed.map(|f| self.feed(f));
        let mode = self.style.repeat || self.st.mode != Some(p);
        self.o.put_move(p, mode, &|w| {
            place(w, to, shown).or_else(|| feed_word(w, feed.as_ref()))
        });
        self.st.mode = Some(p);
        for k in [0, 1] {
            self.st.at[k] = to[k].or(self.st.at[k]);
        }
    }

    /// The feed as it is written, and whether it is another one.
    fn feed(&mut self, f: f64) -> (String, bool) {
        // (a feed a turn is small: four decimals)
        let s = self.style.fine(f);
        let other = self.style.repeat || self.st.feed.as_deref() != Some(&s);
        self.st.feed = Some(s.clone());
        (s, other)
    }

    fn arc(&mut self, to: P, c: P, ccw: bool, feed: f64) {
        let from = [0, 1].map(|k| self.st.at[k].unwrap_or(to[k]));
        if self.style.arcs == Arcs::None {
            for q in along_arc(from, to, c, ccw, 0.002) {
                self.go(Part::TurnLine, q.map(Some), Some(feed));
            }
            return;
        }
        let p = match ccw {
            true => Part::TurnCcw,
            false => Part::TurnCw,
        };
        let r = (c[0] - from[0]).hypot(c[1] - from[1]);
        // (a radius alone does not say which of two arcs: no more than half a turn of it)
        let (a, b) = (
            [from[0] - c[0], from[1] - c[1]],
            [to[0] - c[0], to[1] - c[1]],
        );
        let turn = (a[0] * b[1] - a[1] * b[0]).atan2(a[0] * b[0] + a[1] * b[1]);
        let turn = (if ccw { turn } else { -turn }).rem_euclid(std::f64::consts::TAU);
        if self.style.has(p, W::Rw) && turn > 3.1 {
            let s = (0.5 * if ccw { turn } else { -turn }).sin_cos();
            let mid = [
                c[0] + a[0] * s.1 - a[1] * s.0,
                c[1] + a[0] * s.0 + a[1] * s.1,
            ];
            self.arc(mid, c, ccw, feed);
            self.arc(to, c, ccw, feed);
            return;
        }
        let feed = self.feed(feed);
        // (both ends always said: a full word is read by every control)
        self.o.put_move(p, true, &|w| {
            Some(match w {
                W::Iw => Value::Axis('I', c[1] - from[1]),
                W::Kw => Value::Axis('K', c[0] - from[0]),
                W::Rw => Value::Letter('R', r),
                w => {
                    return place(w, to.map(Some), [true; 2]).or_else(|| feed_word(w, Some(&feed)))
                }
            })
        });
        self.st.at = to.map(Some);
        // (the next straight cut says `G1` again)
        self.st.mode = None;
    }
}

/// A word of a place `to` (`z`, `x`, a radius), of which `shown` are written.
fn place(w: W, to: [Option<f64>; 2], shown: [bool; 2]) -> Option<Value> {
    Some(match w {
        W::Xw => Value::Axis('X', 2.0 * to[1].filter(|_| shown[1])?),
        W::Zw => Value::Axis('Z', to[0].filter(|_| shown[0])?),
        W::X => Value::Place(2.0 * to[1]?),
        W::Z => Value::Place(to[0]?),
        _ => return None,
    })
}

fn feed_word(w: W, feed: Option<&(String, bool)>) -> Option<Value> {
    let (said, other) = feed?;
    match w {
        W::Fw if *other => Some(Value::Text(format!("F{said}"))),
        W::Feed => Some(Value::Text(said.clone())),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::control::Control;
    use crate::post::Dialect;

    fn program() -> Program {
        Program {
            notes: vec!["Shaft".into(), "op 10".into()],
            moves: vec![
                Move::Tool {
                    number: 1,
                    note: "T1 CNMG".into(),
                },
                Move::Speed {
                    surface: Some(180.0),
                    turns: 0.0,
                    most: 2500.0,
                },
                Move::Rapid {
                    z: Some(2.0),
                    x: Some(9.0),
                },
                Move::Cut {
                    z: 0.0,
                    x: 9.0,
                    feed: 0.2,
                },
                // a round of 1 at the front's edge, towards the chuck and outwards
                Move::Arc {
                    z: -1.0,
                    x: 10.0,
                    cz: -1.0,
                    cx: 9.0,
                    ccw: true,
                    feed: 0.2,
                },
                Move::Cut {
                    z: -20.0,
                    x: 10.0,
                    feed: 0.2,
                },
                Move::Rapid {
                    z: None,
                    x: Some(12.0),
                },
                Move::Tool {
                    number: 12,
                    note: "T12 thread".into(),
                },
                Move::Speed {
                    surface: None,
                    turns: 800.0,
                    most: 2500.0,
                },
                Move::Rapid {
                    z: Some(5.0),
                    x: Some(9.5),
                },
                Move::Thread {
                    z: -15.0,
                    x: 9.5,
                    pitch: 1.5,
                },
                Move::Rapid {
                    z: None,
                    x: Some(12.0),
                },
                Move::Setup {
                    offset: 1,
                    note: "turned round".into(),
                },
                Move::Tool {
                    number: 1,
                    note: "T1 CNMG".into(),
                },
            ],
        }
    }

    fn post(dialect: Dialect) -> Post {
        Post {
            dialect,
            coolant: true,
            ..Post::default()
        }
    }

    #[test]
    fn lathe_programs_speak_each_controls_own_words() {
        let fanuc = write(&program(), &post(Dialect::Fanuc)).unwrap();
        for line in [
            "O0001 (SHAFT)",
            "G00 G18 G21 G40 G97 G99 G54",
            "T0101",
            "G50 S2500",
            "G96 S180 M03",
            "G00 X18. Z2.",
            "G01 Z0. F0.2",
            "G03 X20. Z-1. I0. K-1.",
            "G01 Z-20.",
            "T1212",
            "G97 S800 M03",
            "G32 Z-15. F1.5",
            "G00 X24.",
            "M00",
            "G00 G18 G21 G40 G97 G99 G55",
            "M30",
        ] {
            assert!(fanuc.lines().any(|l| l == line), "{line}\n{fanuc}");
        }
        // home before each tool, X first
        let home = fanuc.find("G28 U0.").unwrap();
        assert!(home < fanuc.find("G28 W0.").unwrap() && home < fanuc.find("T0101").unwrap());
        let haas = write(&program(), &post(Dialect::Haas)).unwrap();
        assert!(haas.contains("O00001 (SHAFT)") && haas.lines().any(|l| l == "T101"));
        let cnc = write(&program(), &post(Dialect::LinuxCnc)).unwrap();
        for line in [
            "G0 G7 G18 G21 G40 G49 G90 G95 G97 G54",
            "T1 M6 G43",
            "G96 D2500 S180 M3",
            "G0 X18 Z2",
            "G3 X20 Z-1 I0 K-1",
            "G33 Z-15 K1.5",
            "M2",
        ] {
            assert!(cnc.lines().any(|l| l == line), "{line}\n{cnc}");
        }
        assert!(write(&program(), &post(Dialect::Grbl)).is_err());
        // the coolant goes off for a tool change and comes back with every tool
        assert_eq!(fanuc.matches("M08").count(), 2, "{fanuc}");
        assert_eq!(fanuc.matches("M09").count(), 2, "{fanuc}");
    }

    #[test]
    fn the_sample_shows_every_text_there_is() {
        use crate::control::{standard, Kind, PARTS};
        use crate::post::Machine;
        for d in Dialect::LATHE {
            let style = Style::standard(d);
            for a in PARTS.iter().filter(|a| a.part.serves(Machine::Lathe)) {
                let (text, marks) = sample(&style, a.part, &post(d)).unwrap();
                // (some stand within the text of another)
                let within = [Part::Home, Part::SpindleOff, Part::CoolantOff, Part::Stop];
                if matches!(a.kind, Kind::Lines(_) | Kind::Move(_))
                    && !standard(d, a.part).is_empty()
                    && !within.contains(&a.part)
                {
                    assert!(marks.contains(&true), "{d:?} {}\n{text}", a.key);
                }
            }
        }
    }

    #[test]
    fn a_lathe_of_one_s_own_writes_what_it_is_told() {
        let mut c = Control::new("Old lathe", Dialect::FanucLathe);
        c.set(
            Part::TurnTool,
            "{coolant_off}\nG00 X200. Z100.\nT{tool:2}00\nT{tool:2}{tool:2}",
        );
        c.set(Part::TurnFirst, "");
        c.set(Part::TurnCw, "<G02> {x} {z} {r} {f}");
        c.set(Part::TurnCcw, "<G03> {x} {z} {r} {f}");
        assert_eq!(c, Control::read(&c.write()).unwrap());
        let by = |c: &Control| {
            let p = Post {
                control: Some(Arc::new(c.style().unwrap())),
                ..post(c.base)
            };
            write(&program(), &p)
        };
        let text = by(&c).unwrap();
        assert!(text.contains("T1200\nT1212\n"), "{text}");
        assert!(text.contains("G03 X20. Z-1. R1.\n"), "{text}");
        assert!(!text.contains("M01"), "{text}");
        // without arcs, in short lines
        c.set(Part::Arcs, "none");
        assert!(!by(&c).unwrap().contains("G03"));
        c.reset(Part::Arcs);
        // what it cannot do is said
        c.set(Part::TurnThread, "");
        assert!(by(&c).unwrap_err().contains("thread"));
        for (p, t, said) in [
            (Part::TurnLine, "G01 {x} {f}", "{z} / {Z}"),
            (Part::TurnThread, "G32 {x} {z}", "{pitch}"),
            (Part::TurnSpin, "M03", "{rpm}"),
            (Part::TurnTool, "M00", "{tool}"),
        ] {
            let mut c = c.clone();
            c.set(p, t);
            let wrong = c.style().unwrap_err();
            assert!(
                wrong.iter().any(|w| w.part == p && w.what.contains(said)),
                "{wrong:?}"
            );
        }
    }
}
