//! Lathe programs as G-code for Fanuc (G-code system A), Haas and LinuxCNC.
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

use crate::post::{Dialect, Out, Post};
use crate::turn::{Move, P};

/// A lathe program: its heading (first line = title) and its moves.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Program {
    pub notes: Vec<String>,
    pub moves: Vec<Move>,
}

/// The controls lathe programs are written for.
pub const DIALECTS: [Dialect; 3] = [Dialect::Fanuc, Dialect::Haas, Dialect::LinuxCnc];

/// What the control has in force.
struct State {
    /// The motion word last written (`0`, `1`, …; 33 for a thread).
    mode: Option<u8>,
    at: [Option<f64>; 2],
    feed: Option<String>,
    running: bool,
}

impl State {
    fn new() -> State {
        State {
            mode: None,
            at: [None; 2],
            feed: None,
            running: false,
        }
    }
}

struct Writer<'a> {
    o: Out<'a>,
    st: State,
}

impl Writer<'_> {
    fn fanuc(&self) -> bool {
        self.o.post.dialect.fanuc_like()
    }

    /// `X` and `Z` words of a move to `to`, only what changes.
    fn axes(&mut self, to: [Option<f64>; 2]) -> String {
        let mut s = String::new();
        for (k, name, scale) in [(1, 'X', 2.0), (0, 'Z', 1.0)] {
            let Some(v) = to[k] else { continue };
            let new = self.o.number(scale * v);
            if self.st.at[k].is_some_and(|a| self.o.number(scale * a) == new) {
                continue;
            }
            s.push_str(&format!(" {name}{new}"));
            self.st.at[k] = Some(v);
        }
        s
    }

    fn motion(&mut self, g: u8) -> String {
        if self.st.mode == Some(g) {
            return String::new();
        }
        self.st.mode = Some(g);
        if g < 10 {
            self.o.word(g)
        } else {
            format!("G{g}")
        }
    }

    fn feed(&mut self, f: f64) -> String {
        // (a feed a turn is small: four decimals)
        let s = format!("{f:.4}");
        let s = s.trim_end_matches('0');
        let s = match self.fanuc() {
            true => s.to_string(),
            false => s.trim_end_matches('.').to_string(),
        };
        if self.st.feed.as_deref() == Some(&s) {
            return String::new();
        }
        self.st.feed = Some(s.clone());
        format!(" F{s}")
    }

    fn put(&mut self, words: String) {
        let words = words.trim();
        if !words.is_empty() {
            self.o.line(words);
        }
    }

    /// The tool home, X first, the spindle standing where `stop`.
    fn home(&mut self, stop: bool) {
        let coolant = self.o.post.coolant && self.st.running;
        if coolant {
            self.o.line(if self.fanuc() { "M09" } else { "M9" });
        }
        if self.fanuc() {
            self.o.line("G28 U0.");
            self.o.line("G28 W0.");
        } else {
            self.o.line("G91 G28 X0");
            self.o.line("G91 G28 Z0");
            self.o.line("G90");
        }
        if stop && self.st.running {
            self.o.line(if self.fanuc() { "M05" } else { "M5" });
            self.st.running = false;
        }
        (self.st.mode, self.st.at, self.st.feed) = (None, [None; 2], None);
    }

    fn speed(&mut self, surface: Option<f64>, turns: f64, most: f64) {
        let whole = |v: f64| format!("{}", v.round().max(0.0));
        let on = if self.fanuc() { "M03" } else { "M3" };
        match (surface, self.fanuc()) {
            (Some(v), true) => {
                self.o.line(&format!("G50 S{}", whole(most)));
                self.o.line(&format!("G96 S{} {on}", whole(v)));
            }
            (Some(v), false) => {
                self.o
                    .line(&format!("G96 D{} S{} {on}", whole(most), whole(v)));
            }
            (None, _) => self
                .o
                .line(&format!("G97 S{} {on}", whole(turns.min(most)))),
        }
        if self.o.post.coolant && !self.st.running {
            self.o.line(if self.fanuc() { "M08" } else { "M8" });
        }
        self.st.running = true;
    }

    fn arc(&mut self, to: P, c: P, ccw: bool, feed: f64) {
        let from = [
            self.st.at[0].unwrap_or(to[0]),
            self.st.at[1].unwrap_or(to[1]),
        ];
        self.st.mode = None;
        let mut s = self.o.word(if ccw { 3 } else { 2 });
        // (both ends always said: a full word is read by every control)
        s.push_str(&format!(
            " X{} Z{} I{} K{}",
            self.o.number(2.0 * to[1]),
            self.o.number(to[0]),
            self.o.number(c[1] - from[1]),
            self.o.number(c[0] - from[0]),
        ));
        s.push_str(&self.feed(feed));
        self.st.at = to.map(Some);
        self.put(s);
        // (the next straight cut says `G1` again)
        self.st.mode = None;
    }
}

/// The program for the control of `post`.
pub fn write(prog: &Program, post: &Post) -> Result<String, String> {
    if !DIALECTS.contains(&post.dialect) {
        return Err(format!(
            "no lathe programs are written for {}",
            post.dialect.name()
        ));
    }
    let mut w = Writer {
        // (the texts of a control of your own are for milling)
        o: Out::new(post, crate::control::Style::standard(post.dialect)),
        st: State::new(),
    };
    let fanuc = w.fanuc();
    let title = prog.notes.first().map(String::as_str).unwrap_or("Nurbix");
    if fanuc {
        let digits = if post.dialect == Dialect::Haas { 5 } else { 4 };
        w.o.bare("%");
        let title = w.o.comment(title);
        w.o.bare(&format!("O{:0digits$} {title}", post.program));
    } else {
        let title = w.o.comment(title);
        w.o.bare(&title);
    }
    for n in prog.notes.iter().skip(1) {
        let n = w.o.comment(n);
        w.o.bare(&n);
    }
    let mut offset = 0;
    let heading = |w: &mut Writer, offset: u32| {
        if fanuc {
            w.o.line(&format!("G00 G18 G21 G40 G97 G99 G{}", 54 + offset.min(5)));
        } else {
            w.o.line(&format!(
                "G0 G7 G18 G21 G40 G49 G90 G95 G97 G{}",
                54 + offset.min(5)
            ));
        }
    };
    heading(&mut w, offset);
    let mut first = true;
    for m in &prog.moves {
        match m {
            Move::Note(n) => {
                let n = w.o.comment(n);
                w.o.line(&n);
            }
            Move::Tool { number, note } => {
                w.home(!fanuc);
                if !first {
                    w.o.line(if fanuc { "M01" } else { "M1" });
                }
                first = false;
                let note = w.o.comment(note);
                w.o.line(&note);
                match post.dialect {
                    Dialect::Fanuc => w.o.line(&format!("T{number:02}{number:02}")),
                    Dialect::Haas => w.o.line(&format!("T{number}{number:02}")),
                    _ => w.o.line(&format!("T{number} M6 G43")),
                }
            }
            Move::Setup { offset: to, note } => {
                offset = *to;
                w.home(true);
                let note = w.o.comment(note);
                w.o.line(&note);
                w.o.line(if fanuc { "M00" } else { "M0" });
                heading(&mut w, offset);
                first = true;
            }
            Move::Speed {
                surface,
                turns,
                most,
            } => w.speed(*surface, *turns, *most),
            Move::Dwell(s) => {
                let s = match fanuc {
                    // (thousandths of a second)
                    true => format!("G04 P{}", (1000.0 * s).round()),
                    false => format!("G4 P{}", w.o.number(*s)),
                };
                w.o.line(&s);
            }
            Move::Rapid { z, x } => {
                let axes = w.axes([*z, *x]);
                if !axes.is_empty() {
                    let g = w.motion(0);
                    w.put(format!("{g}{axes}"));
                }
            }
            Move::Cut { z, x, feed } => {
                let axes = w.axes([Some(*z), Some(*x)]);
                if !axes.is_empty() {
                    let g = w.motion(1);
                    let f = w.feed(*feed);
                    w.put(format!("{g}{axes}{f}"));
                }
            }
            Move::Arc {
                z,
                x,
                cz,
                cx,
                ccw,
                feed,
            } => w.arc([*z, *x], [*cz, *cx], *ccw, *feed),
            Move::Thread { z, x, pitch } => {
                let axes = w.axes([Some(*z), Some(*x)]);
                w.st.mode = None;
                if fanuc {
                    w.st.feed = None;
                    let f = w.feed(*pitch);
                    w.put(format!("G32{axes}{f}"));
                    // (the next cut's feed is not the thread's)
                    w.st.feed = None;
                } else {
                    let k = w.o.number(*pitch);
                    w.put(format!("G33{axes} K{k}"));
                }
            }
        }
    }
    w.home(true);
    if fanuc {
        w.o.line("M30");
        w.o.bare("%");
    } else {
        w.o.line("M2");
    }
    Ok(w.o.text)
}

#[cfg(test)]
mod tests {
    use super::*;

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
    }
}
