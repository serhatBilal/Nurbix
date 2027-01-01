//! Toolpaths as one list of machine moves, written as G-code for a controller: Nurbix's own
//! plain G-code (what roughing and finishing always wrote), or the dialect of GRBL, LinuxCNC,
//! Mach3, Fanuc or Haas.
//!
//! The dialect rules, and where they come from (no program has been run on a controller or a
//! simulator; the tests read the G-code back with their own interpreter):
//! - GRBL 1.1 has no tool changer words (`T`, `M6`) and no canned cycles (its wiki); it reads
//!   lines of at most 80 characters and accepts `M0`/`M30` (from memory of its source, not
//!   checked).
//! - LinuxCNC changes the tool with `T M6`, which leaves the length offset alone, so `G43 H`
//!   follows; a program ends with `M2` or `M30` and needs no `%` (its manual). Mach3 is written
//!   the same way, from LinuxCNC's and Mach4's pages: no Mach3 source was found.
//! - Haas keeps the program between `%` lines, named by `O` and five digits; `T M06`, then
//!   `G43 H` (its operator's manual). Fanuc likewise with four digits (general programming
//!   references). Every coordinate and feed carries a decimal point: on a Fanuc a number
//!   without one counts in the least input increment (`X10` is 0.010 mm when set to 0.001 mm).
//!   Comments in capitals; the spindle goes home with `G91 G28 Z0.` before the program ends.
//!
//! Every dialect writes comments in parentheses, with any parentheses inside them turned into
//! brackets; all but the plain one write them in ASCII.

use crate::control::{Arcs, Part, Style, Value, W};
use crate::probe::{Feature, Find};
use std::sync::Arc;

/// One step of a toolpath.
#[derive(Clone, Debug, PartialEq)]
pub enum Move {
    /// A remark in the program (written as a comment).
    Note(String),
    /// Rapid move; an axis left out stays where it is.
    Rapid {
        x: Option<f64>,
        y: Option<f64>,
        z: Option<f64>,
    },
    /// Cutting move at `feed` (mm/min). `restate` asks for the motion word and the feed even
    /// when they are in force already: only the plain dialect follows it (it keeps the layout
    /// Nurbix always wrote); the others write a word only when it changes.
    Cut {
        x: Option<f64>,
        y: Option<f64>,
        z: Option<f64>,
        feed: f64,
        restate: bool,
    },
    /// Cutting arc in the XY plane at `feed` from where the tool is to (`x`, `y`, `z`) round
    /// the centre (`cx`, `cy`), anticlockwise seen from above when `ccw` (`G3`, else `G2`); a
    /// helix when `z` differs from the height it starts at. Made by [`crate::arcfit::fit`].
    Arc {
        x: f64,
        y: f64,
        z: f64,
        cx: f64,
        cy: f64,
        ccw: bool,
        feed: f64,
    },
    /// A drilled hole at (`x`, `y`): from the current height (the initial level) down to the
    /// retract plane `retract` at rapid, to `bottom` at `feed` by `cycle`, back to the initial
    /// level (`G98`). Controllers without canned cycles get it as plain moves.
    Drill {
        x: f64,
        y: f64,
        bottom: f64,
        retract: f64,
        feed: f64,
        cycle: Cycle,
    },
    /// The spindle (or a cutting torch or beam) switched on at `rpm` (a laser's power, `S`)
    /// or off. `laser` asks for GRBL's laser mode (`M4`: the power follows the speed) where
    /// the dialect has it.
    Spindle { on: bool, rpm: f64, laser: bool },
    /// A wait of this many seconds where the tool is (a pierce delay).
    Dwell(f64),
    /// Initial height sensing: down at `feed` towards `z` until the probe touches, the height
    /// there then counted as `set_z` (the switch's travel above the work). `G38.2` then
    /// `G92`; Fanuc and Haas skip with `G31`.
    Probe { z: f64, feed: f64, set_z: f64 },
    /// A tool change to `number`, the spindle then at `spindle` rpm; `note` says what the tool
    /// is. The first one in a program stands for the heading's tool change. Controllers
    /// without a tool changer stop (`M0`) for the change by hand.
    Tool {
        number: u32,
        spindle: f64,
        note: String,
    },
    /// The work's next side: the tool goes home, `turn` says what the rotary axes turn to
    /// (their letters and degrees), a `stop` waits for the work to be turned by hand, and what
    /// follows counts from work offset number `offset` (0 is `G54`, 5 is `G59`). The spindle
    /// stands; what follows switches it on.
    Side {
        offset: u32,
        turn: Vec<(char, f64)>,
        stop: bool,
        note: String,
    },
    /// The tool's tip to `at` with the tool leaning: `axis` is the unit vector from its tip up
    /// its shank. At `feed` (mm/min at the tip), or rapid. No controller reads this: what turns
    /// the work or the head for it is the machine's, and [`crate::axes`] makes
    /// [`Move::Axes`] of it.
    Lean {
        at: [f64; 3],
        axis: [f64; 3],
        feed: Option<f64>,
    },
    /// The linear axes to `at` and the rotary ones to `turn` (letters and degrees), all at once.
    Axes {
        at: [f64; 3],
        turn: Turn,
        pace: Pace,
    },
    /// From here on the control keeps the tool's tip where the program says, however the rotary
    /// axes turn (`G43.4`, on Haas `G234`; LinuxCNC's kinematics do it by themselves), or no
    /// longer.
    Follow(bool),
    /// The probe in the spindle switched on, or off again.
    Sense(bool),
    /// A surface or a middle found by the probe, and the work offset in force corrected by it;
    /// it begins where the probe is ([`Find::start`]) and ends there.
    Find(Find),
}

/// What the rotary axes turn to: their letters and degrees.
pub type Turn = [Option<(char, f64)>; 2];

/// How fast the axes move together.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Pace {
    Rapid,
    /// The tool's tip at this feed (mm/min): the control has to know where it is.
    Feed(f64),
    /// There in this many minutes (`G93`).
    Minutes(f64),
}

/// Programs run one after another in one file, each with its tool: (tool number, what the
/// tool is, program). A program that changes its own tools (drilling's, one drill a size)
/// keeps its changes; the others start with a change to theirs at their spindle speed.
pub fn join(ops: Vec<(u32, String, Program)>) -> Program {
    let mut out = Program::default();
    for (number, note, prog) in ops {
        if out.spindle == 0.0 {
            out.spindle = prog.spindle;
        }
        out.notes.extend(prog.notes);
        if !prog.moves.iter().any(|m| matches!(m, Move::Tool { .. })) {
            out.moves.push(Move::Tool {
                number,
                spindle: prog.spindle,
                note,
            });
        }
        out.moves.extend(prog.moves);
    }
    out
}

/// A canned drilling cycle.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Cycle {
    /// `G81`: feed to the bottom, out at rapid.
    Drill,
    /// `G82`: as `G81` with a dwell of this many seconds at the bottom.
    Dwell(f64),
    /// `G83`: this deep at a time, out to the retract plane after each peck.
    Peck(f64),
    /// A right-hand thread tapped, this far per turn: the feed is the spindle's speed times
    /// that. `G84` (after `M29` on Fanuc), `G33.1` on LinuxCNC. GRBL cannot: left out there.
    Tap(f64),
    /// `G85`: in and out at the feed (reaming, boring).
    Bore,
}

/// A toolpath ready for a post-processor: metric, absolute, the tool from above.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Program {
    /// The heading: what the program does, the tool and the settings (first line = title).
    pub notes: Vec<String>,
    /// Spindle speed (rpm, clockwise).
    pub spindle: f64,
    pub moves: Vec<Move>,
}

impl Program {
    /// The program turned by `angle` (radians) about its Z and then moved by `by`: the same
    /// cuts counted from another zero.
    pub fn moved(&self, angle: f64, by: [f64; 3]) -> Program {
        let (s, c) = angle.sin_cos();
        let at = |x: f64, y: f64| [x * c - y * s + by[0], x * s + y * c + by[1]];
        // (a move that leaves out an axis needs both once turned)
        let mut pos = [None::<f64>; 2];
        let mut plane = |x: Option<f64>, y: Option<f64>| {
            if x.is_none() && y.is_none() {
                return (None, None);
            }
            pos = [x.or(pos[0]), y.or(pos[1])];
            match pos {
                [Some(x), Some(y)] => {
                    let q = at(x, y);
                    (Some(q[0]), Some(q[1]))
                }
                _ if s == 0.0 => (x.map(|x| x + by[0]), y.map(|y| y + by[1])),
                _ => (None, None),
            }
        };
        let up = |z: f64| z + by[2];
        let moves = self.moves.iter().map(|m| match m.clone() {
            Move::Rapid { x, y, z } => {
                let (x, y) = plane(x, y);
                let z = z.map(up);
                Move::Rapid { x, y, z }
            }
            Move::Cut {
                x,
                y,
                z,
                feed,
                restate,
            } => {
                let (x, y) = plane(x, y);
                let z = z.map(up);
                Move::Cut {
                    x,
                    y,
                    z,
                    feed,
                    restate,
                }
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
                plane(Some(x), Some(y));
                let ([x, y], [cx, cy]) = (at(x, y), at(cx, cy));
                Move::Arc {
                    x,
                    y,
                    z: up(z),
                    cx,
                    cy,
                    ccw,
                    feed,
                }
            }
            Move::Drill {
                x,
                y,
                bottom,
                retract,
                feed,
                cycle,
            } => {
                plane(Some(x), Some(y));
                let [x, y] = at(x, y);
                Move::Drill {
                    x,
                    y,
                    bottom: up(bottom),
                    retract: up(retract),
                    feed,
                    cycle,
                }
            }
            Move::Lean { at: p, axis, feed } => {
                let [x, y] = at(p[0], p[1]);
                Move::Lean {
                    at: [x, y, up(p[2])],
                    axis: [
                        axis[0] * c - axis[1] * s,
                        axis[0] * s + axis[1] * c,
                        axis[2],
                    ],
                    feed,
                }
            }
            Move::Probe { z, feed, set_z } => Move::Probe {
                z: up(z),
                feed,
                set_z: up(set_z),
            },
            Move::Find(f) => Move::Find(f.moved(angle, by)),
            other => other,
        });
        Program {
            moves: moves.collect(),
            ..self.clone()
        }
    }
}

/// The controller a program is written for.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum Dialect {
    #[default]
    Plain,
    Grbl,
    LinuxCnc,
    Mach3,
    Fanuc,
    Haas,
    Sinumerik,
    Heidenhain,
    /// Wire erosion machines: Fanuc's ROBOCUT, Sodick, and those programmed as AccuteX's are
    /// (`E` and `H` numbers, `M20` and `M21`).
    Robocut,
    Sodick,
    Accutex,
    /// Lathes: Fanuc (G-code system A), Haas and LinuxCNC ([`crate::turn_post`]).
    FanucLathe,
    HaasLathe,
    LinuxCncLathe,
}

/// What a control moves.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Machine {
    /// A spindle with a tool, or a torch or a beam.
    Mill,
    /// The wire of a wire erosion machine.
    Wire,
    /// Work that turns.
    Lathe,
}

impl Dialect {
    /// Those of wire erosion machines.
    pub const WIRE: [Dialect; 3] = [Dialect::Robocut, Dialect::Sodick, Dialect::Accutex];

    /// Those of lathes.
    pub const LATHE: [Dialect; 3] = [
        Dialect::FanucLathe,
        Dialect::HaasLathe,
        Dialect::LinuxCncLathe,
    ];

    /// All of them, whatever they move.
    pub fn every() -> impl Iterator<Item = Dialect> {
        (Dialect::ALL.into_iter())
            .chain(Dialect::WIRE)
            .chain(Dialect::LATHE)
    }

    /// The lathe of the same make, if lathe programs are written for it.
    pub fn turning(self) -> Option<Dialect> {
        match self {
            Dialect::Fanuc => Some(Dialect::FanucLathe),
            Dialect::Haas => Some(Dialect::HaasLathe),
            Dialect::LinuxCnc => Some(Dialect::LinuxCncLathe),
            d => Dialect::LATHE.contains(&d).then_some(d),
        }
    }

    pub fn machine(self) -> Machine {
        match self {
            d if Dialect::WIRE.contains(&d) => Machine::Wire,
            d if Dialect::LATHE.contains(&d) => Machine::Lathe,
            _ => Machine::Mill,
        }
    }

    pub const ALL: [Dialect; 8] = [
        Dialect::Plain,
        Dialect::Grbl,
        Dialect::LinuxCnc,
        Dialect::Mach3,
        Dialect::Fanuc,
        Dialect::Haas,
        Dialect::Sinumerik,
        Dialect::Heidenhain,
    ];

    pub fn name(self) -> &'static str {
        match self {
            Dialect::Plain => "Nurbix (plain)",
            Dialect::Grbl => "GRBL 1.1",
            Dialect::LinuxCnc => "LinuxCNC",
            Dialect::Mach3 => "Mach3",
            Dialect::Fanuc => "Fanuc",
            Dialect::Haas => "Haas",
            Dialect::Sinumerik => "Siemens Sinumerik",
            Dialect::Heidenhain => "Heidenhain TNC",
            Dialect::Robocut => "Fanuc ROBOCUT",
            Dialect::Sodick => "Sodick",
            Dialect::Accutex => "AccuteX",
            Dialect::FanucLathe => "Fanuc (lathe)",
            Dialect::HaasLathe => "Haas (lathe)",
            Dialect::LinuxCncLathe => "LinuxCNC (lathe)",
        }
    }

    /// A name for files and the command line: `plain`, `grbl`, `linuxcnc`, `mach3`, `fanuc`,
    /// `haas`, `sinumerik`, `heidenhain`.
    pub fn key(self) -> &'static str {
        match self {
            Dialect::Plain => "plain",
            Dialect::Grbl => "grbl",
            Dialect::LinuxCnc => "linuxcnc",
            Dialect::Mach3 => "mach3",
            Dialect::Fanuc => "fanuc",
            Dialect::Haas => "haas",
            Dialect::Sinumerik => "sinumerik",
            Dialect::Heidenhain => "heidenhain",
            Dialect::Robocut => "robocut",
            Dialect::Sodick => "sodick",
            Dialect::Accutex => "accutex",
            Dialect::FanucLathe => "fanuc-lathe",
            Dialect::HaasLathe => "haas-lathe",
            Dialect::LinuxCncLathe => "linuxcnc-lathe",
        }
    }

    pub fn from_key(key: &str) -> Option<Dialect> {
        Dialect::every().find(|d| d.key().eq_ignore_ascii_case(key.trim()))
    }

    /// Fanuc-style controllers: `%` lines, `O` numbers, decimal points everywhere.
    pub fn fanuc_like(self) -> bool {
        use Dialect::*;
        matches!(self, Fanuc | Haas | Robocut | FanucLathe | HaasLathe)
    }
}

/// How a program is written out.
#[derive(Clone, Debug, PartialEq)]
pub struct Post {
    pub dialect: Dialect,
    /// Tool number (and its length offset) on controllers with a tool changer.
    pub tool: u32,
    /// Flood coolant (`M8`) while the program runs.
    pub coolant: bool,
    /// Lines numbered `N10`, `N20`, … (from `N10` again past `N99990`).
    pub line_numbers: bool,
    /// Program number on Fanuc and Haas (`O0001`, `O00001`).
    pub program: u32,
    /// Runs of cutting moves on a circle or a line written as one arc (`G2`/`G3`) or one
    /// line where they stay within this distance (mm) of the moves; 0 writes every move.
    pub arc_tolerance: f64,
    /// A control of your own, in place of the dialect's (which it is like).
    pub control: Option<Arc<Style>>,
}

impl Post {
    /// The texts it writes with.
    pub fn style(&self) -> Arc<Style> {
        match &self.control {
            Some(s) => s.clone(),
            None => Style::standard(self.dialect),
        }
    }
}

impl Default for Post {
    fn default() -> Self {
        Post {
            dialect: Dialect::Plain,
            tool: 1,
            coolant: false,
            line_numbers: false,
            program: 1,
            arc_tolerance: 0.0,
            control: None,
        }
    }
}

pub(crate) struct Out<'a> {
    pub(crate) post: &'a Post,
    pub(crate) style: Arc<Style>,
    pub(crate) text: String,
    /// The number of the line last numbered.
    n: Option<u32>,
}

impl<'a> Out<'a> {
    pub(crate) fn new(post: &'a Post, style: Arc<Style>) -> Out<'a> {
        Out {
            post,
            style,
            text: String::new(),
            n: None,
        }
    }

    /// A program line, numbered if asked.
    pub(crate) fn line(&mut self, s: &str) {
        if self.style.lines_numbered(self.post.line_numbers) {
            let n = self.style.next_number(self.n);
            self.text.push_str(&self.style.numbering(n));
            self.n = Some(n);
        }
        self.bare(s);
    }

    /// A line outside the numbering (`%`, the `O` line).
    pub(crate) fn bare(&mut self, s: &str) {
        self.text.push_str(s);
        self.text.push('\n');
    }

    pub(crate) fn number(&self, v: f64) -> String {
        self.style.number(v)
    }

    pub(crate) fn comment(&self, text: &str) -> String {
        self.style.comment(text, self.post.line_numbers)
    }

    /// The lines of a part of the control; whether there were any.
    pub(crate) fn put(&mut self, p: Part, value: &dyn Fn(W) -> Option<Value>) -> bool {
        self.put_move(p, true, value)
    }

    pub(crate) fn put_move(
        &mut self,
        p: Part,
        mode: bool,
        value: &dyn Fn(W) -> Option<Value>,
    ) -> bool {
        let lines = self.style.lines(p, mode, value);
        self.put_lines(&lines);
        !lines.is_empty()
    }

    /// The text of a part as the value of a word.
    pub(crate) fn within(&self, p: Part, value: &dyn Fn(W) -> Option<Value>) -> Option<Value> {
        let lines = self.style.lines(p, true, value);
        (!lines.is_empty()).then(|| Value::Text(lines.join("\n")))
    }

    pub(crate) fn remark(&mut self, text: &str) {
        let line = self.comment(text);
        if !line.is_empty() {
            self.line(&line);
        }
    }

    /// What this control cannot do: said, and the program stops there.
    fn cannot(&mut self, what: &str) {
        self.remark(what);
        self.put(Part::Stop, &|_| None);
    }
}

/// What the writer knows of the machine's state.
#[derive(Default)]
struct State {
    /// The motion word in force; `None` after a cycle.
    mode: Option<u8>,
    feed: Option<f64>,
    /// Where the tool is, once moves have set it.
    x: Option<f64>,
    y: Option<f64>,
    z: Option<f64>,
    /// The tool whose length offset comes in with the next move.
    offset_due: Option<u32>,
    /// The tool in the spindle.
    tool: Option<u32>,
    /// The canned cycle in force: its bottom, retract plane, feed and kind.
    cycle: Option<(f64, f64, f64, Cycle)>,
    /// The tools the program changes to, in order, and how many it has come to.
    all_tools: Vec<u32>,
    tools: usize,
    /// The spindle's speed last asked for.
    rpm: f64,
    /// The coolant was shut off for the work to be turned: on again with the spindle.
    dry: bool,
    /// Feeds are given as one over the minutes a move takes (`G93`).
    inverse: bool,
    turn: Turn,
    /// The work offset in force.
    offset: u32,
}

impl Out<'_> {
    /// The tool's length, on a line of its own.
    fn length(&mut self, st: &mut State) {
        if let Some(t) = st.offset_due.take() {
            self.put(Part::Length, &|w| tool_word(w, t));
        }
    }

    /// The tool whose length is still to be taken into account after tool `t` came in.
    fn due(&self, t: u32) -> Option<u32> {
        (!self.style.empty(Part::Length)).then_some(t)
    }

    /// The first tool, or another one.
    fn tool(&mut self, st: &mut State, number: u32, rpm: f64, note: Option<&str>) {
        // (a program without tool changes of its own switches a torch on by itself)
        let still = note.is_some() && rpm <= 0.0;
        let p = match st.tools {
            _ if still => Part::Still,
            0 => Part::FirstTool,
            _ => Part::Tool,
        };
        let coolant = self.post.coolant;
        let note = note.map(|n| self.comment(n)).filter(|n| !n.is_empty());
        let next = st.all_tools.get(st.tools + 1).copied();
        let spin = rpm > 0.0;
        let value = |w: W| match w {
            W::Note => note.clone().map(Value::Text),
            W::ToolNo => Some(Value::Count(number)),
            W::Next => next.map(Value::Count),
            W::Rpm => Some(Value::Number(rpm)),
            W::Wcs => Some(Value::Text(self.style.offset(st.offset))),
            W::SpindleOnW if spin => {
                self.within(Part::SpindleOn, &|w| spindle_word(w, rpm, number))
            }
            W::SpindleOffW if st.tools > 0 => self.within(Part::SpindleOff, &|_| None),
            W::CoolantOnW if spin && coolant => self.within(Part::CoolantOn, &|_| None),
            W::CoolantOffW if st.tools > 0 && coolant && !st.dry => {
                self.within(Part::CoolantOff, &|_| None)
            }
            W::HomeW => self.within(Part::Home, &|_| None),
            W::StopW if still && st.tools == 0 => None,
            W::StopW => self.within(Part::Stop, &|_| None),
            _ => None,
        };
        let lines = self.style.lines(p, true, &value);
        self.put_lines(&lines);
        st.tools += 1;
        st.dry = still;
        st.tool = Some(number);
        st.rpm = rpm;
        st.offset_due = self.due(number);
        // (the change leaves the tool elsewhere)
        (st.mode, st.x, st.y, st.z) = (None, None, None, None);
    }

    /// All the axes at once.
    fn all(&mut self, st: &mut State, at: [f64; 3], turn: &Turn, pace: Pace) {
        self.end_cycle(st);
        let inverse = matches!(pace, Pace::Minutes(_));
        if inverse != st.inverse {
            if inverse && !self.style.times() {
                self.cannot("no feed by time here: the rotary axes cannot turn while cutting");
            }
            let p = match inverse {
                true => Part::Inverse,
                false => Part::ByMinute,
            };
            self.put(p, &|_| None);
            (st.inverse, st.feed) = (inverse, None);
        }
        self.length(st);
        let g = u8::from(pace != Pace::Rapid);
        let repeat = self.style.repeat;
        let moves =
            |o: &Self, v: f64, was: Option<f64>| was.map(|w| o.number(w)) != Some(o.number(v));
        let was = [st.x, st.y, st.z];
        let mut words: Vec<(W, Value)> = Vec::new();
        for (k, (w, name)) in [(W::Xw, 'X'), (W::Yw, 'Y'), (W::Zw, 'Z')]
            .into_iter()
            .enumerate()
        {
            if moves(self, at[k], was[k]) {
                words.push((w, Value::Axis(name, at[k])));
            }
        }
        for (k, t) in turn.iter().enumerate() {
            if let Some((c, v)) = t {
                if moves(self, *v, st.turn[k].map(|t| t.1)) {
                    words.extend(rotary(*c).map(|w| (w, Value::Axis(*c, *v))));
                }
            }
        }
        // (nothing moves by as much as is written)
        if words.is_empty() {
            return;
        }
        if words.len()
            > words
                .iter()
                .filter(|w| self.style.has(Part::Line, w.0))
                .count()
        {
            self.cannot("no rotary axes on this controller");
        }
        match pace {
            // (every such line carries its own)
            Pace::Minutes(m) => {
                let f = 1.0 / m.max(1e-5);
                words.push((W::Fw, Value::Letter('F', f)));
                words.push((W::Feed, Value::Number(f)));
            }
            Pace::Feed(f) => {
                if repeat || st.feed != Some(f) {
                    words.push((W::Fw, Value::Letter('F', f)));
                    st.feed = Some(f);
                }
                words.push((W::Feed, Value::Number(f)));
            }
            Pace::Rapid => {}
        }
        let p = match g {
            0 => Part::Rapid,
            _ => Part::Line,
        };
        self.put_move(p, repeat || st.mode != Some(g), &|w| one_of(&words, w));
        st.mode = Some(g);
        (st.x, st.y, st.z) = (Some(at[0]), Some(at[1]), Some(at[2]));
        st.turn = *turn;
    }

    /// Feeds are millimetres a minute again.
    fn by_the_minute(&mut self, st: &mut State) {
        if std::mem::take(&mut st.inverse) {
            self.put(Part::ByMinute, &|_| None);
            st.feed = None;
        }
    }

    /// Ends a canned cycle in force.
    fn end_cycle(&mut self, st: &mut State) {
        if st.cycle.take().is_some() {
            self.put(Part::EndCycle, &|_| None);
            st.mode = None;
        }
    }

    fn rapid(&mut self, st: &mut State, x: Option<f64>, y: Option<f64>, z: Option<f64>) {
        // (to where the tool is already: no move)
        let there = |to: Option<f64>, at: Option<f64>| match (to, at) {
            (None, _) => true,
            (Some(to), Some(at)) => self.number(to) == self.number(at),
            _ => false,
        };
        let stays = there(x, st.x) && there(y, st.y) && there(z, st.z);
        let repeat = self.style.repeat;
        if [x, y, z] == [None; 3] || stays && !repeat {
            return;
        }
        self.end_cycle(st);
        let mut words = places(x, y, z);
        if let Some(t) = st.offset_due {
            // the length offset comes in with the first move along Z
            if z.is_some() && x.is_none() && y.is_none() && self.style.has(Part::Rapid, W::LengthW)
            {
                st.offset_due = None;
                let length = self.within(Part::Length, &|w| tool_word(w, t));
                words.extend(length.map(|l| (W::LengthW, l)));
            } else if z.is_some() {
                self.length(st);
            }
            // (over the work first: the offset waits for the way down)
        }
        self.put_move(Part::Rapid, repeat || st.mode != Some(0), &|w| {
            one_of(&words, w)
        });
        st.mode = Some(0);
        if z.is_some() {
            st.z = z;
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn cut(
        &mut self,
        st: &mut State,
        x: Option<f64>,
        y: Option<f64>,
        z: Option<f64>,
        f: f64,
        restate: bool,
    ) {
        if [x, y, z] == [None; 3] {
            return;
        }
        self.end_cycle(st);
        self.length(st);
        // (the plain dialect restates as asked, and whenever the motion was another)
        let (word, with_feed) = if self.style.repeat {
            (restate || st.mode != Some(1), restate)
        } else {
            (st.mode != Some(1), st.feed != Some(f))
        };
        let mut words = places(x, y, z);
        words.push((W::Feed, Value::Number(f)));
        if with_feed {
            words.push((W::Fw, Value::Letter('F', f)));
        }
        self.put_move(Part::Line, word, &|w| one_of(&words, w));
        st.mode = Some(1);
        st.feed = Some(f);
        if z.is_some() {
            st.z = z;
        }
    }

    /// An arc from where the tool is. Its centre is moved onto the bisector of its two ends as
    /// they are written (rounded), so that both lie the same distance from it as written:
    /// controllers refuse an arc whose radius at its end differs from that at its start by
    /// more than a few microns (GRBL 0.005 mm). Where the tool is not known it is a line.
    #[allow(clippy::too_many_arguments)]
    fn arc(&mut self, st: &mut State, x: f64, y: f64, z: f64, c: [f64; 2], ccw: bool, f: f64) {
        let (Some(sx), Some(sy)) = (st.x, st.y) else {
            self.cut(st, Some(x), Some(y), Some(z), f, true);
            return;
        };
        self.end_cycle(st);
        self.length(st);
        let written = |v: f64| self.number(v).parse::<f64>().unwrap_or(v);
        let (sx, sy, ex, ey) = (written(sx), written(sy), written(x), written(y));
        let (dx, dy) = (ex - sx, ey - sy);
        let chord = dx.hypot(dy);
        let (cx, cy) = if chord > 0.0 {
            let (px, py) = (-dy / chord, dx / chord);
            let (hx, hy) = (0.5 * (sx + ex), 0.5 * (sy + ey));
            let t = (c[0] - hx) * px + (c[1] - hy) * py;
            (hx + px * t, hy + py * t)
        } else {
            (c[0], c[1])
        };
        let g = if ccw { 3 } else { 2 };
        let z_moves = st.z.map(|v| self.number(v)) != Some(self.number(z));
        let mut words = places(Some(x), Some(y), z_moves.then_some(z));
        words.extend([
            (W::X, Value::Place(x)),
            (W::Y, Value::Place(y)),
            (W::Z, Value::Place(z)),
            (W::Iw, Value::Axis('I', cx - sx)),
            (W::Jw, Value::Axis('J', cy - sy)),
            (W::Rw, Value::Letter('R', (cx - sx).hypot(cy - sy))),
            (W::Cx, Value::Place(cx)),
            (W::Cy, Value::Place(cy)),
            (W::Feed, Value::Number(f)),
        ]);
        if st.feed != Some(f) {
            words.push((W::Fw, Value::Letter('F', f)));
        }
        let p = match ccw {
            true => Part::ArcCcw,
            false => Part::ArcCw,
        };
        let word = self.style.repeat || st.mode != Some(g);
        self.put_move(p, word, &|w| one_of(&words, w));
        st.mode = Some(g);
        st.feed = Some(f);
        st.z = Some(z);
    }

    #[allow(clippy::too_many_arguments)]
    /// A hole as plain moves (GRBL; LinuxCNC's tapping): down to the retract plane, the cycle,
    /// back up to where the tool started.
    fn drill_moves(
        &mut self,
        st: &mut State,
        x: f64,
        y: f64,
        bottom: f64,
        r: f64,
        f: f64,
        c: Cycle,
    ) {
        let start = st.z.unwrap_or(r).max(r);
        if matches!(c, Cycle::Tap(_)) && self.style.empty(Part::TapOver) {
            self.remark("not tapped: this controller cannot turn the spindle back");
            return;
        }
        self.rapid(st, Some(x), Some(y), None);
        self.rapid(st, None, None, Some(r));
        match c {
            Cycle::Tap(_) => {
                let words = hole_words([x, y], bottom, r, start, f, st.rpm, c);
                self.put(Part::TapOver, &|w| one_of(&words, w));
                // (it ends where it began)
                st.mode = None;
            }
            Cycle::Bore => {
                self.cut(st, None, None, Some(bottom), f, false);
                self.cut(st, None, None, Some(r), f, false);
            }
            Cycle::Drill => self.cut(st, None, None, Some(bottom), f, false),
            Cycle::Dwell(s) => {
                self.cut(st, None, None, Some(bottom), f, false);
                self.wait(s);
            }
            Cycle::Peck(q) => {
                // back down at rapid to a little above the last peck's bottom
                let gap = (0.1 * q).clamp(0.05, 0.5);
                let mut at = r;
                loop {
                    let next = (at - q.max(1e-3)).max(bottom);
                    if at < r {
                        self.rapid(st, None, None, Some(at + gap));
                    }
                    self.cut(st, None, None, Some(next), f, false);
                    if next <= bottom {
                        break;
                    }
                    self.rapid(st, None, None, Some(r));
                    at = next;
                }
            }
        }
        self.rapid(st, None, None, Some(start));
    }

    /// Something measured, and the work offset corrected by it.
    fn find(&mut self, st: &State, f: &Find) {
        let p = self.style.finds(f);
        if self.style.empty(p) {
            let name = p.about().name.to_lowercase();
            self.cannot(&format!("not on this controller: {name}"));
            return;
        }
        let as_two = f.halves().filter(|_| {
            // (no cycle for a round one)
            matches!(p, Part::FindWall | Part::FindGroove)
        });
        let tool = st.tool.unwrap_or(self.post.tool);
        let wcs = self.style.offset(st.offset);
        for f in as_two.as_ref().map_or(std::slice::from_ref(f), |f| &f[..]) {
            let words = find_words(f, tool, st.offset, &wcs);
            self.put(p, &|w| one_of(&words, w));
        }
    }

    fn wait(&mut self, seconds: f64) {
        self.put(Part::Dwell, &|w| match w {
            W::Seconds => Some(Value::Number(seconds)),
            W::Ms => Some(Value::Number(1000.0 * seconds)),
            _ => None,
        });
    }

    #[allow(clippy::too_many_arguments)]
    /// A hole as a canned cycle: the whole cycle on its first hole, only the position on the
    /// next ones while the cycle stays the same.
    fn drill_cycle(
        &mut self,
        st: &mut State,
        p: Part,
        x: f64,
        y: f64,
        bottom: f64,
        r: f64,
        f: f64,
        c: Cycle,
    ) {
        self.length(st);
        let key = (bottom, r, f, c);
        let start = st.z.unwrap_or(r).max(r);
        let words = hole_words([x, y], bottom, r, start, f, st.rpm, c);
        let value = |w: W| one_of(&words, w);
        if st.cycle == Some(key) {
            self.put(Part::NextHole, &value);
            return;
        }
        self.put(p, &value);
        st.cycle = Some(key);
        st.mode = None;
        st.feed = self.style.leaves_feed(p).then_some(f);
    }

    pub(crate) fn put_lines(&mut self, lines: &[String]) {
        for l in lines {
            let mut c = l.chars();
            let outside = match c.next() {
                Some('%' | ' ') => true,
                Some('O') => c.next().is_some_and(|c| c.is_ascii_digit()),
                _ => false,
            };
            match outside {
                true => self.bare(l),
                false => self.line(l),
            }
        }
    }
}

fn one_of(words: &[(W, Value)], w: W) -> Option<Value> {
    words.iter().find(|x| x.0 == w).map(|x| x.1.clone())
}

fn places(x: Option<f64>, y: Option<f64>, z: Option<f64>) -> Vec<(W, Value)> {
    [(W::Xw, 'X', x), (W::Yw, 'Y', y), (W::Zw, 'Z', z)]
        .into_iter()
        .filter_map(|(w, c, v)| Some((w, Value::Axis(c, v?))))
        .collect()
}

fn rotary(c: char) -> Option<W> {
    match c {
        'A' => Some(W::Aw),
        'B' => Some(W::Bw),
        'C' => Some(W::Cw),
        _ => None,
    }
}

fn tool_word(w: W, number: u32) -> Option<Value> {
    (w == W::ToolNo).then_some(Value::Count(number))
}

fn find_words(f: &Find, tool: u32, offset: u32, wcs: &str) -> Vec<(W, Value)> {
    let ways = f.approaches();
    let (axis, first) = ways[0];
    let back = crate::probe::BACK.min((first.touch - first.from).abs());
    let mut place = f.place;
    let (mut z, mut height) = (f.depth, f.depth + 0.5 * f.ball);
    let letter = ["X", "Y", "Z"][axis];
    let mut out = vec![
        (W::Axis, Value::Text(letter.into())),
        (W::AxisNo, Value::Count(axis as u32 + 1)),
        (W::Start, Value::Place(f.over)),
        (W::Clear, Value::Number(f.clear)),
        (W::Search, Value::Number(f.search)),
        (W::Travel, Value::Number(f.travel)),
        (W::Fast, Value::Number(f.fast)),
        (W::Feed, Value::Number(f.slow)),
        (W::OffsetNo, Value::Count(offset + 1)),
        (W::Wcs, Value::Text(wcs.into())),
        (W::ToolNo, Value::Count(tool)),
    ];
    match f.feature {
        Feature::Surface { axis, at, .. } => {
            if axis == 2 {
                (z, height) = (first.from, at);
            } else {
                place[axis] = at;
            }
            out.extend([
                (W::Way, Value::Place(first.way)),
                (W::At, Value::Place(at)),
                (W::Ball, Value::Place(first.touch)),
                (W::FromW, Value::Place(first.from)),
                (W::Reach, Value::Place(first.reach)),
                (W::Off, Value::Number(-first.way * back)),
            ]);
        }
        Feature::Middle { size, .. } | Feature::Round { size, .. } => {
            let (low, high) = (first, ways[1].1);
            out.extend([
                (W::Middle, Value::Place(f.place[axis])),
                (W::Size, Value::Number(size)),
                (W::LowFrom, Value::Place(low.from)),
                (W::LowReach, Value::Place(low.reach)),
                (W::HighFrom, Value::Place(high.from)),
                (W::HighReach, Value::Place(high.reach)),
                (W::Off, Value::Number(back)),
            ]);
        }
    }
    out.extend([
        (W::X, Value::Place(place[0])),
        (W::Y, Value::Place(place[1])),
        (W::Z, Value::Place(z)),
        (W::Height, Value::Place(height)),
    ]);
    out
}

fn spindle_word(w: W, rpm: f64, number: u32) -> Option<Value> {
    match w {
        W::Rpm => Some(Value::Number(rpm)),
        w => tool_word(w, number),
    }
}

#[allow(clippy::too_many_arguments)]
fn hole_words(
    [x, y]: [f64; 2],
    bottom: f64,
    retract: f64,
    start: f64,
    feed: f64,
    rpm: f64,
    c: Cycle,
) -> Vec<(W, Value)> {
    let mut out = vec![
        (W::X, Value::Place(x)),
        (W::Y, Value::Place(y)),
        (W::Bottom, Value::Place(bottom)),
        (W::Retract, Value::Place(retract)),
        (W::Start, Value::Place(start)),
        (W::Down, Value::Place(bottom - retract)),
        (W::Back, Value::Place(start - retract)),
        (W::Feed, Value::Number(feed)),
        (W::Rpm, Value::Number(rpm)),
    ];
    match c {
        Cycle::Dwell(s) => out.extend([
            (W::Seconds, Value::Number(s)),
            (W::Ms, Value::Number(1000.0 * s)),
        ]),
        Cycle::Peck(q) => out.extend([
            (W::Peck, Value::Number(q)),
            (W::PeckUm, Value::Number((1000.0 * q).max(1.0))),
        ]),
        Cycle::Tap(pitch) => out.push((W::Pitch, Value::Number(pitch))),
        Cycle::Drill | Cycle::Bore => {}
    }
    out
}

/// The arcs of `prog` a control cannot read as short lines no farther than `tol` from them,
/// and arcs given by their radius in halves where they go round too far for that.
fn straightened(prog: &Program, arcs: Arcs, by_radius: bool, tol: f64) -> Program {
    let mut at = [None::<f64>; 3];
    let mut moves = Vec::with_capacity(prog.moves.len());
    for m in &prog.moves {
        match *m {
            Move::Arc {
                x,
                y,
                z,
                cx,
                cy,
                ccw,
                feed,
            } => {
                let (from, r) = match at {
                    [Some(a), Some(b), _] => ([a - cx, b - cy], (a - cx).hypot(b - cy)),
                    _ => ([0.0; 2], 0.0),
                };
                let level = at[2].is_none_or(|a| (a - z).abs() < 1e-9);
                let keep = match arcs {
                    Arcs::Full => true,
                    Arcs::Flat => level,
                    Arcs::None => false,
                };
                let a0 = from[1].atan2(from[0]);
                let turn = std::f64::consts::TAU;
                let sweep =
                    (((y - cy).atan2(x - cx) - a0) * if ccw { 1.0 } else { -1.0 }).rem_euclid(turn);
                let sweep = if sweep < 1e-9 { turn } else { sweep };
                let parts = match (keep, r > 0.0) {
                    (_, false) => 1,
                    (true, _) if !by_radius => 1,
                    (true, _) => (sweep / 3.0).ceil() as usize,
                    (false, _) => {
                        let step = 2.0 * (1.0 - (tol / r).min(1.0)).acos();
                        (sweep / step.clamp(1e-3, 1.0)).ceil() as usize
                    }
                }
                .max(1);
                let z0 = at[2].unwrap_or(z);
                for k in 1..=parts {
                    let t = k as f64 / parts as f64;
                    let a = a0 + t * if ccw { sweep } else { -sweep };
                    let (px, py, pz) = match k == parts {
                        true => (x, y, z),
                        false => (cx + r * a.cos(), cy + r * a.sin(), z0 + t * (z - z0)),
                    };
                    moves.push(match keep {
                        true => Move::Arc {
                            x: px,
                            y: py,
                            z: pz,
                            cx,
                            cy,
                            ccw,
                            feed,
                        },
                        false => Move::Cut {
                            x: Some(px),
                            y: Some(py),
                            z: (!level).then_some(pz),
                            feed,
                            restate: false,
                        },
                    });
                }
            }
            ref m => moves.push(m.clone()),
        }
        match *m {
            Move::Rapid { x, y, z } | Move::Cut { x, y, z, .. } => {
                at = [x.or(at[0]), y.or(at[1]), z.or(at[2])];
            }
            Move::Arc { x, y, z, .. } => at = [Some(x), Some(y), Some(z)],
            Move::Drill { x, y, .. } => (at[0], at[1]) = (Some(x), Some(y)),
            Move::Axes { at: p, .. } => at = p.map(Some),
            Move::Probe { set_z, .. } => at[2] = Some(set_z),
            Move::Tool { .. } | Move::Side { .. } | Move::Follow(_) => at = [None; 3],
            Move::Find(ref f) => at = f.start().map(Some),
            _ => {}
        }
    }
    Program {
        moves,
        ..prog.clone()
    }
}

/// A program's title as a name: letters, digits and `_`.
fn name_of(title: Option<&String>, number: u32) -> String {
    let mut out = String::new();
    for c in crate::control::ascii(title.map_or("", |t| t)).chars() {
        match c.is_ascii_alphanumeric() {
            true => out.push(c),
            false if !out.is_empty() && !out.ends_with('_') => out.push('_'),
            false => {}
        }
    }
    out.truncate(24);
    let out = out.trim_end_matches('_');
    match out.chars().any(|c| c.is_ascii_alphabetic()) {
        true => out.into(),
        false => format!("P{number:04}"),
    }
}

/// What stands in the frame of a program.
pub(crate) struct Frame {
    program: u32,
    name: String,
    notes: Vec<String>,
    titled: usize,
    offset: String,
}

impl Frame {
    pub(crate) fn of(o: &Out, notes: &[String], post: &Post) -> Frame {
        let said = notes.iter().map(|n| o.comment(n));
        let titled = [Part::Begin, Part::WireBegin, Part::TurnBegin]
            .iter()
            .any(|p| o.style.has(*p, W::Title));
        Frame {
            program: post.program,
            name: name_of(notes.first(), post.program),
            notes: said.filter(|n| !n.is_empty()).collect(),
            titled: usize::from(titled),
            offset: o.style.offset(0),
        }
    }

    pub(crate) fn word(&self, w: W) -> Option<Value> {
        let notes = &self.notes;
        match w {
            // (as many digits as the control takes, the last ones of a longer number)
            W::Program => Some(Value::Serial(self.program)),
            W::Name => Some(Value::Text(self.name.clone())),
            W::Title => notes.first().cloned().map(Value::Text),
            W::Notes => {
                let more = notes.len() > self.titled;
                more.then(|| Value::Text(notes[self.titled..].join("\n")))
            }
            W::Wcs => Some(Value::Text(self.offset.clone())),
            _ => None,
        }
    }
}

/// `prog` as G-code for `post`'s controller.
pub fn write(prog: &Program, post: &Post) -> String {
    let style = post.style();
    let mut made;
    let mut prog = prog;
    if post.arc_tolerance > 0.0 && style.arcs != Arcs::None {
        made = crate::arcfit::fit(prog, post.arc_tolerance);
        prog = &made;
    }
    let by_radius = [Part::ArcCw, Part::ArcCcw]
        .iter()
        .any(|p| style.has(*p, W::Rw));
    if style.arcs != Arcs::Full || by_radius {
        let tol = match post.arc_tolerance > 0.0 {
            true => post.arc_tolerance,
            false => 0.005,
        };
        made = straightened(prog, style.arcs, by_radius, tol);
        prog = &made;
    }
    let mut o = Out::new(post, style.clone());
    let frame = Frame::of(&o, &prog.notes, post);
    let frame = |w: W| frame.word(w);
    o.put(Part::Begin, &frame);
    let mut st = State {
        rpm: prog.spindle,
        all_tools: prog
            .moves
            .iter()
            .filter_map(|m| match m {
                Move::Tool { number, .. } => Some(*number),
                _ => None,
            })
            .collect(),
        ..State::default()
    };
    // a program with tool changes of its own takes its first tool from them
    if st.all_tools.is_empty() {
        // (a torch or a beam is switched on by the program itself, where it cuts)
        o.tool(&mut st, post.tool, prog.spindle, None);
        st.tools = 0;
    }
    for m in &prog.moves {
        if !matches!(m, Move::Axes { .. } | Move::Note(_)) {
            o.by_the_minute(&mut st);
        }
        match m {
            Move::Note(text) => o.remark(text),
            // (no controller reads it, and leaving out the turn would cut into the work)
            Move::Lean { .. } => o.cannot("a leaning tool: no rotary axes are known for it"),
            Move::Axes { at, turn, pace } => o.all(&mut st, *at, turn, *pace),
            Move::Follow(on) => {
                o.end_cycle(&mut st);
                let t = st.tool.unwrap_or(post.tool);
                let wcs = style.offset(st.offset);
                let value = |w: W| match w {
                    W::Wcs => Some(Value::Text(wcs.clone())),
                    w => tool_word(w, t),
                };
                if *on {
                    st.offset_due = None;
                    if !o.put(Part::TipOn, &value) {
                        o.cannot("the tool's tip cannot be followed on this controller");
                    }
                } else {
                    o.put(Part::TipOff, &value);
                    st.offset_due = o.due(t);
                }
                (st.mode, st.x, st.y, st.z) = (None, None, None, None);
            }
            Move::Arc {
                x,
                y,
                z,
                cx,
                cy,
                ccw,
                feed,
            } => o.arc(&mut st, *x, *y, *z, [*cx, *cy], *ccw, *feed),
            Move::Side {
                offset,
                turn,
                stop,
                note,
            } => {
                o.end_cycle(&mut st);
                st.offset = *offset;
                let note = Some(o.comment(note)).filter(|n| !n.is_empty());
                let turned = |c: char| {
                    let t = turn.iter().find(|t| t.0 == c)?;
                    Some(Value::Axis(c, t.1))
                };
                let (running, t) = (st.tools > 0, st.tool.unwrap_or(post.tool));
                let lines = style.lines(Part::Side, true, &|w| match w {
                    W::Note => note.clone().map(Value::Text),
                    W::Wcs => Some(Value::Text(style.offset(*offset))),
                    W::Aw => turned('A'),
                    W::Bw => turned('B'),
                    W::Cw => turned('C'),
                    W::SpindleOffW if running => o.within(Part::SpindleOff, &|_| None),
                    W::CoolantOffW if running && post.coolant => {
                        o.within(Part::CoolantOff, &|_| None)
                    }
                    W::HomeW => o.within(Part::Home, &|_| None),
                    W::StopW if *stop => o.within(Part::Stop, &|_| None),
                    w => tool_word(w, t),
                });
                o.put_lines(&lines);
                if running && post.coolant && style.has(Part::Side, W::CoolantOffW) {
                    st.dry = true;
                }
                // where the tool is counts anew, its length too
                (st.mode, st.x, st.y, st.z) = (None, None, None, None);
                st.offset_due = st.tool.and_then(|t| o.due(t));
                let mut to = turn.iter().map(|t| Some(*t));
                st.turn = [to.next().flatten(), to.next().flatten()];
            }
            Move::Spindle { on, rpm, laser } => {
                o.end_cycle(&mut st);
                if *on {
                    st.rpm = *rpm;
                    let t = st.tool.unwrap_or(post.tool);
                    let p = match *laser && !style.empty(Part::LaserOn) {
                        true => Part::LaserOn,
                        false => Part::SpindleOn,
                    };
                    o.put(p, &|w| spindle_word(w, *rpm, t));
                    if std::mem::take(&mut st.dry) {
                        o.put(Part::CoolantOn, &|_| None);
                    }
                } else {
                    o.put(Part::SpindleOff, &|_| None);
                }
            }
            Move::Dwell(seconds) => {
                o.end_cycle(&mut st);
                o.wait(*seconds);
            }
            Move::Probe { z, feed, set_z } => {
                o.end_cycle(&mut st);
                let made = o.put(Part::Probe, &|w| match w {
                    W::Z => Some(Value::Place(*z)),
                    W::Feed => Some(Value::Number(*feed)),
                    W::Set => Some(Value::Place(*set_z)),
                    _ => None,
                });
                if !made {
                    o.cannot("no height sensing on this controller");
                }
                // the motion and feed in force are the probe's now
                st.mode = None;
                st.feed = None;
                st.z = Some(*set_z);
            }
            Move::Sense(on) => {
                o.end_cycle(&mut st);
                o.length(&mut st);
                let t = st.tool.unwrap_or(post.tool);
                let wcs = style.offset(st.offset);
                let p = match on {
                    true => Part::ProbeOn,
                    false => Part::ProbeOff,
                };
                o.put(p, &|w| match w {
                    W::Wcs => Some(Value::Text(wcs.clone())),
                    w => tool_word(w, t),
                });
                (st.mode, st.feed) = (None, None);
            }
            Move::Find(f) => {
                o.end_cycle(&mut st);
                o.length(&mut st);
                o.find(&st, f);
                // (its own moves, its own feeds, and the zero is another one)
                (st.mode, st.feed) = (None, None);
                (st.x, st.y, st.z) = (None, None, None);
            }
            Move::Rapid { x, y, z } => o.rapid(&mut st, *x, *y, *z),
            Move::Cut {
                x,
                y,
                z,
                feed,
                restate,
            } => o.cut(&mut st, *x, *y, *z, *feed, *restate),
            Move::Drill {
                x,
                y,
                bottom,
                retract,
                feed,
                cycle,
            } => {
                let p = match cycle {
                    Cycle::Drill => Part::Drill,
                    Cycle::Dwell(_) => Part::DrillDwell,
                    Cycle::Peck(_) => Part::DrillPeck,
                    Cycle::Tap(_) => Part::Tap,
                    Cycle::Bore => Part::Bore,
                };
                if style.empty(p) {
                    o.end_cycle(&mut st);
                    o.drill_moves(&mut st, *x, *y, *bottom, *retract, *feed, *cycle);
                } else {
                    o.drill_cycle(&mut st, p, *x, *y, *bottom, *retract, *feed, *cycle);
                }
            }
            Move::Tool {
                number,
                spindle,
                note,
            } => {
                o.end_cycle(&mut st);
                o.tool(&mut st, *number, *spindle, Some(note));
            }
        }
        // where the tool is in the plane (arcs start from there)
        match *m {
            Move::Rapid { x, y, .. } | Move::Cut { x, y, .. } => {
                st.x = x.or(st.x);
                st.y = y.or(st.y);
            }
            Move::Arc { x, y, .. } | Move::Drill { x, y, .. } => {
                st.x = Some(x);
                st.y = Some(y);
            }
            Move::Note(_)
            | Move::Tool { .. }
            | Move::Spindle { .. }
            | Move::Dwell(_)
            | Move::Side { .. }
            | Move::Lean { .. }
            | Move::Axes { .. }
            | Move::Follow(_)
            | Move::Sense(_)
            | Move::Find(_)
            | Move::Probe { .. } => {}
        }
    }
    o.by_the_minute(&mut st);
    o.end_cycle(&mut st);
    let ended = style.lines(Part::End, true, &|w| match w {
        W::SpindleOffW => o.within(Part::SpindleOff, &|_| None),
        W::CoolantOffW if post.coolant => o.within(Part::CoolantOff, &|_| None),
        W::HomeW => o.within(Part::Home, &|_| None),
        w => frame(w),
    });
    o.put_lines(&ended);
    style.lines_end(o.text)
}

#[cfg(test)]
mod tests {

    fn at(dialect: Dialect) -> Post {
        Post {
            dialect,
            arc_tolerance: 0.0,
            ..Post::default()
        }
    }

    /// A probe that finds the top, the left side, and the middle of a hole.
    fn measuring() -> Program {
        let one = |feature, place| {
            Move::Find(Find {
                feature,
                place,
                over: 30.0,
                depth: -8.0,
                clear: 6.0,
                search: 5.0,
                ball: 6.0,
                travel: 2000.0,
                fast: 200.0,
                slow: 40.0,
            })
        };
        let to = |x: f64, y: f64| Move::Rapid {
            x: Some(x),
            y: Some(y),
            z: None,
        };
        let surface = |axis, at| Feature::Surface { axis, up: true, at };
        let moves = vec![
            Move::Tool {
                number: 9,
                spindle: 0.0,
                note: "T9 D6 touch probe".into(),
            },
            to(10.0, 12.0),
            Move::Rapid {
                x: None,
                y: None,
                z: Some(30.0),
            },
            Move::Sense(true),
            one(surface(2, 0.0), [10.0, 12.0]),
            to(-34.0, 5.0),
            one(surface(0, -25.0), [-25.0, 5.0]),
            to(8.0, 0.0),
            one(
                Feature::Round {
                    size: 40.0,
                    inside: true,
                },
                [8.0, 0.0],
            ),
            Move::Sense(false),
            Move::Tool {
                number: 1,
                spindle: 5000.0,
                note: "T1".into(),
            },
            to(0.0, 0.0),
        ];
        Program {
            notes: vec!["measured".into()],
            spindle: 0.0,
            moves,
        }
    }

    #[test]
    fn a_probe_corrects_the_offset() {
        let with = |d: Dialect| {
            write(
                &measuring(),
                &Post {
                    coolant: true,
                    ..at(d)
                },
            )
        };
        let has = |g: &str, lines: &[&str]| {
            let mut left = g;
            for l in lines {
                let k = left.find(l).unwrap_or_else(|| panic!("{l:?} not in\n{g}"));
                left = &left[k + l.len()..];
            }
        };
        // Renishaw's cycles: the probe does not turn, its length counts, it is switched on
        // over the work and off again
        for d in [Dialect::Fanuc, Dialect::Haas] {
            has(
                &with(d),
                &[
                    "T9 M06\nG00 X10. Y12.\nG43 H09 Z30.\nG65 P9832\n",
                    "G65 P9810 Z6. F2000.\nG65 P9811 Z0. Q5. S1\nG65 P9810 Z30. F2000.\n",
                    "G00 X-34. Y5.\nG65 P9810 Z-8. F2000.\nG65 P9811 X-25. Q5. S1\n",
                    "G65 P9814 D40. Q5. S1\n",
                    "G65 P9833\n",
                    "T1 M06\nS5000 M03\nM08\n",
                ],
            );
        }
        // LinuxCNC: two touches, and the place of the touch made the one of the drawing
        has(
            &with(Dialect::LinuxCnc),
            &[
                "G43 H9 Z30\nG1 Z6 F2000\nG38.2 Z-5 F200\nG91\nG1 Z2 F2000\nG90\nG38.2 Z-5 F40\n",
                "G10 L20 P1 Z[0+#<_Z>-#5063]\nG1 Z6 F2000\nG1 Z30 F2000\n",
                "G38.2 X-23 F200\nG91\nG1 X-2 F2000\nG90\nG38.2 X-23 F40\n",
                "G10 L20 P1 X[-28+#<_X>-#5061]\n",
                "G38.2 X-14 F200\n",
                "#<low>=#5061\nG1 X19 F2000\nG38.2 X30 F200\n",
                "#<high>=#5061\nG1 X[[#<low>+#<high>]/2] F2000\nG10 L20 P1 X8\n",
                "#<high>=#5062\nG1 Y[[#<low>+#<high>]/2] F2000\nG10 L20 P1 Y0\n",
            ],
        );
        // Siemens: the language's own measuring, the frame of G54
        has(
            &with(Dialect::Sinumerik),
            &[
                "T9\nM6\nG0 X10 Y12\nD1 Z30\nSPOS=0\n",
                "MEAS=1 G1 X-23 F200\nSTOPRE\nWHILE $AC_MEA[1]==0\n",
                "R99=$AA_MW[X]\n",
                "$P_UIFR[1,X,TR]=$P_UIFR[1,X,TR]+R99-(-28)\nG54\n",
                "$P_UIFR[1,Y,TR]=$P_UIFR[1,Y,TR]+(R98+R99)/2-(0)\nG54\n",
            ],
        );
        // Heidenhain: cycles that write the row of the preset table
        has(
            &with(Dialect::Heidenhain),
            &[
                "TOOL CALL 9 Z\n",
                "TCH PROBE 417 PRESET IN TS AXIS ~\n  Q263=+10 ",
                "  Q333=+0 ;PRESET ~\n",
                "TCH PROBE 419 PRESET IN ONE AXIS ~\n  Q263=-25 ;1ST POINT 1ST AXIS ~\n  Q264=+5 ",
                "  Q261=-5 ;MEASURING HEIGHT ~\n",
                "  Q272=1 ;MEASURING AXIS ~\n  Q267=+1 ;TRAVERSE DIRECTION ~\n  Q305=1 ",
                "  Q333=-25 ;PRESET ~\n",
                "TCH PROBE 412 PRESET INSIDE CIRCLE ~\n  Q321=+8 ",
                "  Q262=40 ;NOMINAL DIAMETER ~\n",
                "  Q331=+8 ;PRESET ~\n  Q332=+0 ;PRESET ~\n",
            ],
        );
        // the spindle never turns while the probe is in it
        for d in Dialect::ALL {
            let g = with(d);
            let k = g.find("T9 D6").unwrap();
            let end = g[k..].find("(T1)").or(g[k..].find("; T1")).unwrap();
            let held = &g[k..k + end];
            assert!(!held.contains("M3") && !held.contains("M03"), "{d:?}\n{g}");
            assert!(!held.contains("M8") && !held.contains("M08"), "{d:?}\n{g}");
        }
        // what a control cannot measure is said, and it stops there
        let g = with(Dialect::Grbl);
        assert_eq!(g.matches("not on this controller").count(), 2, "{g}");
        has(
            &g,
            &[
                "(not on this controller: top measured)\nM0\n",
                "G38.2 X-23 F200\nG91\nG1 X-2 F2000\nG90\nG38.2 X-23 F40\nG10 L20 P1 X-28\nG1 X-34 F2000\nG1 Z30 F2000\n",
                "(not on this controller: middle of a groove measured)\nM0\n",
            ],
        );
        // on the third work offset
        let mut p = measuring();
        p.moves.insert(
            0,
            Move::Side {
                offset: 2,
                turn: Vec::new(),
                stop: false,
                note: "other".into(),
            },
        );
        has(&write(&p, &at(Dialect::Haas)), &["G56\n", " S3\n"]);
        has(
            &write(&p, &at(Dialect::Sinumerik)),
            &["G56\n", "$P_UIFR[3,Z,TR]=", "G56\n"],
        );
    }

    #[test]
    fn all_axes_go_at_once() {
        let line = |x: f64, a: f64, c: f64, pace: Pace| Move::Axes {
            at: [x, 0.0, 50.0],
            turn: [Some(('A', a)), Some(('C', c))],
            pace,
        };
        let tool = Move::Tool {
            number: 3,
            spindle: 8000.0,
            note: "ball".into(),
        };
        let prog = |moves: Vec<Move>| Program {
            notes: vec!["leaning".into()],
            spindle: 8000.0,
            moves: std::iter::once(tool.clone()).chain(moves).collect(),
        };
        // the program makes up for the table: every line in the minutes it takes
        let own = prog(vec![
            line(0.0, 0.0, 0.0, Pace::Rapid),
            line(1.0, -10.0, 5.0, Pace::Minutes(0.01)),
            line(1.0, -10.0, 9.0, Pace::Minutes(0.02)),
            line(4.0, -10.0, 9.0, Pace::Feed(600.0)),
        ]);
        let text = write(&own, &at(Dialect::LinuxCnc));
        assert!(
            text.contains("G93\nG1 X1 A-10 C5 F100\nC9 F50\nG94\n"),
            "{text}"
        );
        assert!(text.contains("X4 F600"), "{text}");
        // the control keeps the tip
        let tip = prog(vec![
            Move::Follow(true),
            line(0.0, 0.0, 0.0, Pace::Rapid),
            line(1.0, -10.0, 5.0, Pace::Feed(600.0)),
            line(2.0, -12.0, 5.0, Pace::Feed(600.0)),
            Move::Follow(false),
        ]);
        let fanuc = write(&tip, &at(Dialect::Fanuc));
        assert!(fanuc.contains("G43.4 H03"), "{fanuc}");
        assert!(
            fanuc.contains("G01 X1. A-10. C5. F600.\nX2. A-12.\nG49"),
            "{fanuc}"
        );
        assert!(!fanuc.contains("G93"), "{fanuc}");
        assert!(write(&tip, &at(Dialect::Haas)).contains("G234 H03"));
        // a leaning tool no axes are known for stops the machine
        let lost = prog(vec![Move::Lean {
            at: [0.0; 3],
            axis: [1.0, 0.0, 0.0],
            feed: None,
        }]);
        assert!(write(&lost, &at(Dialect::Haas)).contains("M00"));
    }

    #[test]
    fn taps_and_reamers_go_by_their_own_cycles() {
        let hole = |cycle: Cycle| Program {
            notes: vec!["holes".into()],
            spindle: 500.0,
            moves: vec![
                Move::Rapid {
                    x: Some(5.0),
                    y: Some(6.0),
                    z: Some(20.0),
                },
                Move::Drill {
                    x: 5.0,
                    y: 6.0,
                    bottom: -12.0,
                    retract: 2.0,
                    feed: 625.0,
                    cycle,
                },
            ],
        };
        let (tap, bore) = (hole(Cycle::Tap(1.25)), hole(Cycle::Bore));
        let fanuc = write(&tap, &at(Dialect::Fanuc));
        assert!(
            fanuc.contains("M29 S500\nG98 G84 X5. Y6. Z-12. R2. F625."),
            "{fanuc}"
        );
        let haas = write(&tap, &at(Dialect::Haas));
        assert!(haas.contains("G98 G84 ") && !haas.contains("M29"), "{haas}");
        // LinuxCNC follows the spindle down and back by the pitch
        let linux = write(&tap, &at(Dialect::LinuxCnc));
        assert!(
            linux.contains("G33.1 Z-12 K1.25") && !linux.contains("G84"),
            "{linux}"
        );
        // GRBL does not turn the spindle with the feed: nothing is tapped, and it says so
        let grbl = write(&tap, &at(Dialect::Grbl));
        assert!(!grbl.contains("Z-12") && grbl.contains('('), "{grbl}");
        for d in [Dialect::Fanuc, Dialect::Haas, Dialect::LinuxCnc] {
            let text = write(&bore, &at(d));
            assert!(text.contains("G85 X5"), "{text}");
        }
        // out of a reamed hole at the feed too, where there is no cycle for it
        let plain = write(&bore, &at(Dialect::Grbl));
        assert!(
            plain.contains("G1 Z-12 F625\nG1 Z2") || plain.contains("G1 Z-12 F625\nZ2"),
            "{plain}"
        );
    }

    #[test]
    fn the_work_turned_to_its_next_side_starts_afresh() {
        let cut = |x: f64| {
            vec![
                Move::Rapid {
                    x: Some(x),
                    y: Some(0.0),
                    z: None,
                },
                Move::Rapid {
                    x: None,
                    y: None,
                    z: Some(5.0),
                },
                Move::Cut {
                    x: None,
                    y: None,
                    z: Some(-1.0),
                    feed: 100.0,
                    restate: false,
                },
            ]
        };
        let mut moves = vec![Move::Tool {
            number: 4,
            spindle: 9000.0,
            note: "D6".into(),
        }];
        moves.extend(cut(1.0));
        moves.push(Move::Side {
            offset: 1,
            turn: vec![('A', 90.0)],
            stop: true,
            note: "Front".into(),
        });
        moves.push(Move::Spindle {
            on: true,
            rpm: 9000.0,
            laser: false,
        });
        moves.extend(cut(1.0));
        let prog = Program {
            notes: vec!["two sides".into()],
            spindle: 0.0,
            moves,
        };
        for (d, home, turn, length) in [
            (Dialect::Fanuc, "G91 G28 Z0.", "A90.", "G43 H04 Z5."),
            (Dialect::Haas, "G91 G28 Z0.", "A90.", "G43 H04 Z5."),
            (Dialect::LinuxCnc, "G53 G0 Z0", "A90", "G43 H4 Z5"),
        ] {
            let text = write(&prog, &at(d)).to_uppercase();
            let side = &text[text.find("FRONT").unwrap()..];
            let before = &text[..text.find("FRONT").unwrap()];
            assert!(before.trim_end().contains(home), "{d:?} {text}");
            let order = ["M0", "G55", turn, "S9000", "X1", length];
            let mut from = 0;
            for w in order {
                let k = side[from..].find(w);
                assert!(k.is_some(), "{d:?}: {w} after the turn in {side}");
                from += k.unwrap();
            }
        }
    }

    #[test]
    fn a_program_is_counted_from_another_zero() {
        let prog = Program {
            notes: Vec::new(),
            spindle: 1000.0,
            moves: vec![
                Move::Rapid {
                    x: Some(10.0),
                    y: Some(0.0),
                    z: Some(5.0),
                },
                Move::Cut {
                    x: None,
                    y: Some(4.0),
                    z: None,
                    feed: 100.0,
                    restate: false,
                },
                Move::Arc {
                    x: 14.0,
                    y: 4.0,
                    z: 5.0,
                    cx: 12.0,
                    cy: 4.0,
                    ccw: true,
                    feed: 100.0,
                },
                Move::Drill {
                    x: 1.0,
                    y: 2.0,
                    bottom: -3.0,
                    retract: 1.0,
                    feed: 50.0,
                    cycle: Cycle::Drill,
                },
            ],
        };
        let m = prog
            .moved(std::f64::consts::FRAC_PI_2, [100.0, 0.0, 7.0])
            .moves;
        let near = |a: f64, b: f64| (a - b).abs() < 1e-9;
        // x to y, y to -x
        assert!(
            matches!(m[0], Move::Rapid { x: Some(x), y: Some(y), z: Some(z) }
            if near(x, 100.0) && near(y, 10.0) && near(z, 12.0))
        );
        // an axis left out is needed once turned
        assert!(
            matches!(m[1], Move::Cut { x: Some(x), y: Some(y), z: None, .. }
            if near(x, 96.0) && near(y, 10.0))
        );
        assert!(matches!(m[2], Move::Arc { x, y, z, cx, cy, ccw: true, .. }
            if near(x, 96.0) && near(y, 14.0) && near(z, 12.0) && near(cx, 96.0) && near(cy, 12.0)));
        assert!(matches!(m[3], Move::Drill { x, y, bottom, retract, .. }
            if near(x, 98.0) && near(y, 1.0) && near(bottom, 4.0) && near(retract, 8.0)));
    }

    #[test]
    fn joined_programs_change_tools_between_them() {
        let op = |rpm: f64, x: f64| Program {
            notes: vec![format!("op at {x}")],
            spindle: rpm,
            moves: vec![
                Move::Rapid {
                    x: Some(x),
                    y: Some(0.0),
                    z: Some(5.0),
                },
                Move::Cut {
                    x: None,
                    y: None,
                    z: Some(-1.0),
                    feed: 100.0,
                    restate: true,
                },
                Move::Rapid {
                    x: None,
                    y: None,
                    z: Some(5.0),
                },
            ],
        };
        let job = join(vec![
            (3, "D6 flat".into(), op(12000.0, 1.0)),
            (7, "D3 ball".into(), op(18000.0, 2.0)),
        ]);
        let text = write(
            &job,
            &Post {
                dialect: Dialect::LinuxCnc,
                ..Post::default()
            },
        );
        let (t3, t7) = (text.find("T3 M6").unwrap(), text.find("T7 M6").unwrap());
        assert!(t3 < t7, "{text}");
        let between = &text[t3..t7];
        assert!(
            between.contains("S12000") && between.contains("M5"),
            "{text}"
        );
        assert!(text[t7..].contains("S18000"), "{text}");
        assert!(text.contains("D3 ball") && text.contains("op at 2"));
    }
    use super::*;
    use crate::cam::num;

    /// Those whose programs are nothing but letters and numbers (the others' are read back by
    /// `gcode`'s tests).
    const ISO: [Dialect; 6] = [
        Dialect::Plain,
        Dialect::Grbl,
        Dialect::LinuxCnc,
        Dialect::Mach3,
        Dialect::Fanuc,
        Dialect::Haas,
    ];
    use crate::cam::{rest_rough, rough, CamParams, PreviousTool, Toolpath};
    use crate::csg::{boolean, BoolOp};
    use crate::finish::{finish, Cutter, Finish, FinishParams, Strategy};
    use crate::shapes::cuboid;
    use crate::TriMesh;
    use nurbix_nurbs::Vec3;
    use std::fmt::Write as _;

    /// The roughing writer as it was before the post-processor (kept to check the plain
    /// dialect writes the same bytes).
    fn old_rough_gcode(tp: &Toolpath, prm: &CamParams, title: &str) -> String {
        let safe = tp.top + prm.clearance;
        let mut s = String::new();
        match tp.rest_after {
            Some(d) => {
                let _ = writeln!(s, "(Nurbix 2.5D rest roughing after D{}: {title})", num(d));
            }
            None => {
                let _ = writeln!(s, "(Nurbix 2.5D roughing: {title})");
            }
        }
        let _ = writeln!(
            s,
            "(tool: flat end mill D{} mm, stepover {}%, stepdown {} mm, allowance {} mm)",
            num(prm.tool_diameter),
            num(prm.stepover * 100.0),
            num(prm.stepdown),
            num(prm.allowance)
        );
        s.push_str("G21 G90 G17 G94\n");
        let _ = writeln!(s, "M3 S{}", num(prm.spindle));
        let _ = writeln!(s, "G0 Z{}", num(safe));
        for pass in &tp.passes {
            let _ = writeln!(s, "(depth Z{})", num(pass.z));
            for (p, &linked) in pass.paths.iter().zip(&pass.linked) {
                let start = p[0];
                if linked {
                    let _ = writeln!(
                        s,
                        "G1 X{} Y{} F{}",
                        num(start[0]),
                        num(start[1]),
                        num(prm.feed)
                    );
                } else {
                    let _ = writeln!(s, "G0 Z{}", num(safe));
                    let _ = writeln!(s, "G0 X{} Y{}", num(start[0]), num(start[1]));
                    let _ = writeln!(s, "G1 Z{} F{}", num(pass.z), num(prm.plunge_feed));
                }
                let mut first = true;
                for q in p.iter().skip(1).chain(std::iter::once(&start)) {
                    if first {
                        let _ = writeln!(s, "G1 X{} Y{} F{}", num(q[0]), num(q[1]), num(prm.feed));
                        first = false;
                    } else {
                        let _ = writeln!(s, "X{} Y{}", num(q[0]), num(q[1]));
                    }
                }
            }
            let _ = writeln!(s, "G0 Z{}", num(safe));
        }
        s.push_str("M5\nM30\n");
        s
    }

    /// The finishing writer as it was before the post-processor.
    fn old_finish_gcode(f: &Finish, p: &FinishParams, title: &str) -> String {
        let safe = f.top + p.clearance;
        let mut s = String::new();
        let tool = p.cutter.name();
        let _ = writeln!(s, "(Nurbix 3-axis finishing: {title})");
        let _ = writeln!(
            s,
            "(tool: {tool} end mill D{} mm, tip positions; stepover {} mm, tolerance {} mm)",
            num(p.tool_diameter),
            num(p.stepover),
            num(p.tolerance)
        );
        s.push_str("G21 G90 G17 G94\n");
        let _ = writeln!(s, "M3 S{}", num(p.spindle));
        let _ = writeln!(s, "G0 Z{}", num(safe));
        for path in &f.paths {
            let Some(first) = path.first() else { continue };
            let _ = writeln!(s, "G0 X{} Y{}", num(first.x), num(first.y));
            let _ = writeln!(s, "G1 Z{} F{}", num(first.z), num(p.plunge_feed));
            let mut feed = true;
            for q in &path[1..] {
                if feed {
                    let _ = writeln!(
                        s,
                        "G1 X{} Y{} Z{} F{}",
                        num(q.x),
                        num(q.y),
                        num(q.z),
                        num(p.feed)
                    );
                    feed = false;
                } else {
                    let _ = writeln!(s, "X{} Y{} Z{}", num(q.x), num(q.y), num(q.z));
                }
            }
            let _ = writeln!(s, "G0 Z{}", num(safe));
        }
        s.push_str("M5\nM30\n");
        s
    }

    fn moved(mut m: TriMesh, d: Vec3) -> TriMesh {
        for v in &mut m.vertices {
            *v += d;
        }
        m
    }

    /// A block with a pocket and a boss in it: an island, a pocket and several depths.
    fn part() -> TriMesh {
        let block = cuboid(40.0, 30.0, 12.0);
        let pocket = moved(cuboid(24.0, 16.0, 10.0), Vec3::new(8.0, 7.0, 4.0));
        let boss = moved(cuboid(6.0, 6.0, 6.0), Vec3::new(17.0, 12.0, 3.0));
        let cut = boolean(&block, &pocket, BoolOp::Subtract);
        boolean(&cut, &boss, BoolOp::Union)
    }

    fn roughing() -> (Toolpath, CamParams) {
        let prm = CamParams {
            tool_diameter: 4.0,
            stepdown: 3.0,
            ..CamParams::default()
        };
        (rough(&part(), &prm).unwrap(), prm)
    }

    fn finishing(cutter: Cutter, strategy: Strategy) -> (Finish, FinishParams) {
        let p = FinishParams {
            cutter,
            strategy,
            tool_diameter: 4.0,
            stepover: 2.0,
            z_step: 2.0,
            ..FinishParams::default()
        };
        (finish(&part(), &p).unwrap(), p)
    }

    #[test]
    fn the_plain_dialect_writes_what_nurbix_always_wrote() {
        let (tp, prm) = roughing();
        assert!(tp.passes.len() >= 3);
        assert_eq!(
            crate::cam::gcode(&tp, &prm, "pocket"),
            old_rough_gcode(&tp, &prm, "pocket")
        );
        let prev = PreviousTool {
            tool_diameter: 8.0,
            stepdown: 6.0,
            allowance: 0.0,
        };
        let rest = rest_rough(&part(), &prm, &prev).unwrap();
        assert!(rest.rest_after.is_some());
        assert_eq!(
            crate::cam::gcode(&rest, &prm, "rest"),
            old_rough_gcode(&rest, &prm, "rest")
        );
        for (c, s) in [
            (Cutter::Ball, Strategy::RasterX),
            (Cutter::Flat, Strategy::Waterline),
        ] {
            let (f, p) = finishing(c, s);
            assert!(!f.paths.is_empty());
            assert_eq!(
                crate::finish::gcode(&f, &p, "finish"),
                old_finish_gcode(&f, &p, "finish")
            );
        }
    }

    /// Where the tool goes, read back from G-code: (rapid?, x, y, z, feed of a cut) per move.
    fn replay(text: &str) -> Vec<(bool, [f64; 3], Option<f64>)> {
        let mut out = Vec::new();
        let (mut pos, mut mode, mut feed) = ([0.0; 3], 0u32, 0.0);
        for raw in text.lines() {
            let mut line = String::new();
            let mut depth = 0;
            for c in raw.chars() {
                match c {
                    '(' => depth += 1,
                    ')' => depth -= 1,
                    c if depth == 0 => line.push(c),
                    _ => {}
                }
            }
            let line = line.trim();
            if line.is_empty() || line.starts_with('%') || line.starts_with('O') {
                continue;
            }
            let words: Vec<(char, f64)> = line
                .split_whitespace()
                .map(|w| (w.chars().next().unwrap(), w[1..].parse::<f64>().unwrap()))
                .collect();
            // homing moves leave the program's own path
            if words.iter().any(|&(c, v)| c == 'G' && v == 28.0) {
                continue;
            }
            let (mut moved, from) = (false, pos);
            for &(c, v) in &words {
                match c {
                    'G' if v == 0.0 || v == 1.0 => mode = v as u32,
                    'X' => (pos[0], moved) = (v, true),
                    'Y' => (pos[1], moved) = (v, true),
                    'Z' => (pos[2], moved) = (v, true),
                    'F' => feed = v,
                    _ => {}
                }
            }
            // (a rapid move to where the tool is already may be left out)
            if moved && (mode == 1 || pos != from) {
                out.push((mode == 0, pos, (mode == 1).then_some(feed)));
            }
        }
        out
    }

    fn program() -> Program {
        let (tp, prm) = roughing();
        crate::cam::program(&tp, &prm, "Kaba (cep) işleme")
    }

    #[test]
    fn every_dialect_moves_the_tool_the_same_way() {
        let prog = program();
        let plain = replay(&write(&prog, &Post::default()));
        assert!(plain.len() > 50);
        for d in ISO {
            for line_numbers in [false, true] {
                let post = Post {
                    dialect: d,
                    line_numbers,
                    coolant: true,
                    ..Post::default()
                };
                let moves = replay(&write(&prog, &post));
                assert_eq!(moves.len(), plain.len(), "{d:?}");
                for (a, b) in plain.iter().zip(&moves) {
                    assert_eq!(a.0, b.0, "{d:?}");
                    for k in 0..3 {
                        assert!((a.1[k] - b.1[k]).abs() <= 6e-4, "{d:?}: {a:?} {b:?}");
                    }
                    assert_eq!(a.2, b.2, "{d:?}");
                }
            }
        }
    }

    /// The tool's path read back from G-code, arcs (`G2`/`G3` with `I`, `J`) sampled every
    /// few degrees, and for each arc the difference of its radius at its two ends as written.
    fn trace_with_arcs(text: &str) -> (Vec<[f64; 3]>, Vec<f64>) {
        let (mut pts, mut mismatch) = (Vec::new(), Vec::new());
        let (mut pos, mut mode) = ([0.0f64; 3], 0u32);
        for raw in text.lines() {
            let line: String = {
                let (mut l, mut depth) = (String::new(), 0);
                for c in raw.chars() {
                    match c {
                        '(' => depth += 1,
                        ')' => depth -= 1,
                        c if depth == 0 => l.push(c),
                        _ => {}
                    }
                }
                l
            };
            let line = line.trim();
            if line.is_empty() || line.starts_with('%') || line.starts_with('O') {
                continue;
            }
            let words: Vec<(char, f64)> = line
                .split_whitespace()
                .map(|w| (w.chars().next().unwrap(), w[1..].parse::<f64>().unwrap()))
                .collect();
            if words.iter().any(|&(c, v)| c == 'G' && v == 28.0) {
                continue;
            }
            let (mut to, mut ij, mut moved) = (pos, [0.0f64; 2], false);
            for &(c, v) in &words {
                match c {
                    'G' if [0.0, 1.0, 2.0, 3.0].contains(&v) => mode = v as u32,
                    'X' => (to[0], moved) = (v, true),
                    'Y' => (to[1], moved) = (v, true),
                    'Z' => (to[2], moved) = (v, true),
                    'I' => ij[0] = v,
                    'J' => ij[1] = v,
                    _ => {}
                }
            }
            if !moved {
                continue;
            }
            if mode >= 2 {
                let c = [pos[0] + ij[0], pos[1] + ij[1]];
                let r0 = ij[0].hypot(ij[1]);
                let r1 = (to[0] - c[0]).hypot(to[1] - c[1]);
                mismatch.push((r1 - r0).abs());
                let a0 = (pos[1] - c[1]).atan2(pos[0] - c[0]);
                let mut sweep = (to[1] - c[1]).atan2(to[0] - c[0]) - a0;
                let tau = 2.0 * std::f64::consts::PI;
                if mode == 3 && sweep <= 0.0 {
                    sweep += tau;
                }
                if mode == 2 && sweep >= 0.0 {
                    sweep -= tau;
                }
                let n = ((sweep.abs() / 0.05).ceil() as usize).max(2);
                for k in 1..=n {
                    let t = k as f64 / n as f64;
                    let a = a0 + sweep * t;
                    let r = r0 + (r1 - r0) * t;
                    pts.push([
                        c[0] + r * a.cos(),
                        c[1] + r * a.sin(),
                        pos[2] + (to[2] - pos[2]) * t,
                    ]);
                }
            } else {
                pts.push(to);
            }
            pos = to;
        }
        (pts, mismatch)
    }

    /// The largest distance from a point of `a` to the polyline `b`.
    fn hausdorff(a: &[[f64; 3]], b: &[[f64; 3]]) -> f64 {
        a.iter()
            .map(|p| {
                b.windows(2)
                    .map(|w| {
                        let d = [w[1][0] - w[0][0], w[1][1] - w[0][1], w[1][2] - w[0][2]];
                        let v = [p[0] - w[0][0], p[1] - w[0][1], p[2] - w[0][2]];
                        let l2 = d[0] * d[0] + d[1] * d[1] + d[2] * d[2];
                        let t = if l2 > 0.0 {
                            ((v[0] * d[0] + v[1] * d[1] + v[2] * d[2]) / l2).clamp(0.0, 1.0)
                        } else {
                            0.0
                        };
                        let o = [v[0] - d[0] * t, v[1] - d[1] * t, v[2] - d[2] * t];
                        o[0] * o[0] + o[1] * o[1] + o[2] * o[2]
                    })
                    .fold(f64::MAX, f64::min)
                    .sqrt()
            })
            .fold(0.0, f64::max)
    }

    #[test]
    fn arcs_are_written_and_read_back_within_the_tolerance_in_every_dialect() {
        // roughing round a pocket (its offsets round the corners) and, after it, a helical
        // ramp down half a turn
        let mut prog = program();
        let helix = (1..=48).map(|k| {
            let t = std::f64::consts::PI * k as f64 / 48.0;
            Move::Cut {
                x: Some(20.0 + 6.0 * t.cos()),
                y: Some(15.0 + 6.0 * t.sin()),
                z: Some(8.0 - 3.0 * k as f64 / 48.0),
                feed: 300.0,
                restate: k == 1,
            }
        });
        prog.moves.push(Move::Rapid {
            x: Some(26.0),
            y: Some(15.0),
            z: Some(8.0),
        });
        prog.moves.extend(helix);
        let tol = 0.01;
        for d in ISO {
            let lines = Post {
                dialect: d,
                ..Post::default()
            };
            let arcs = Post {
                dialect: d,
                arc_tolerance: tol,
                ..Post::default()
            };
            let (plain_text, arc_text) = (write(&prog, &lines), write(&prog, &arcs));
            let fanuc = d.fanuc_like();
            let (g2, g3) = if fanuc { ("G02", "G03") } else { ("G2", "G3") };
            assert!(
                arc_text.contains(&format!("{g3} ")) || arc_text.contains(&format!("{g2} ")),
                "{d:?}"
            );
            assert!(
                arc_text.lines().count() < plain_text.lines().count(),
                "{d:?}"
            );
            let (path, mismatch) = trace_with_arcs(&arc_text);
            // radius at the end as at the start, to what the numbers written allow
            let unit = if fanuc { 1e-3 } else { 1e-4 };
            let worst = mismatch.iter().fold(0.0f64, |m, v| m.max(*v));
            assert!(worst <= 1.5 * unit, "{d:?}: {worst}");
            if matches!(d, Dialect::Plain | Dialect::Fanuc) {
                let (orig, _) = trace_with_arcs(&plain_text);
                let slack = tol + 2.0 * unit;
                let (a, b) = (hausdorff(&path, &orig), hausdorff(&orig, &path));
                assert!(a <= slack && b <= slack, "{d:?}: {a} {b}");
            }
        }
    }

    #[test]
    #[ignore]
    fn arc_fitting_gain() {
        let (tp, prm) = roughing();
        let progs = [
            ("rough", crate::cam::program(&tp, &prm, "r")),
            ("raster", {
                let (f, p) = finishing(Cutter::Ball, Strategy::RasterX);
                crate::finish::program(&f, &p, "f")
            }),
            ("waterline", {
                let (f, p) = finishing(Cutter::Ball, Strategy::Waterline);
                crate::finish::program(&f, &p, "w")
            }),
        ];
        for (name, prog) in &progs {
            let base = write(prog, &Post::default()).lines().count();
            let mut row = format!("{name}: {base} lines");
            for tol in [0.002, 0.005, 0.01, 0.02] {
                let n = write(
                    prog,
                    &Post {
                        arc_tolerance: tol,
                        ..Post::default()
                    },
                )
                .lines()
                .count();
                row += &format!(", {tol}: {n}");
            }
            eprintln!("{row}");
        }
    }

    #[test]
    fn fanuc_and_haas_programs_have_their_frame_and_decimal_points() {
        let prog = program();
        for (d, name) in [(Dialect::Fanuc, "O0007"), (Dialect::Haas, "O00007")] {
            let post = Post {
                dialect: d,
                program: 7,
                tool: 3,
                ..Post::default()
            };
            let text = write(&prog, &post);
            let lines: Vec<&str> = text.lines().collect();
            assert_eq!(lines[0], "%");
            assert_eq!(
                lines[1],
                format!("{name} (NURBIX 2.5D ROUGHING: KABA [CEP] ISLEME)")
            );
            assert_eq!(*lines.last().unwrap(), "%");
            assert!(lines.contains(&"T3 M06"));
            assert!(lines.iter().any(|l| l.starts_with("G00 G43 H03 Z")));
            assert!(lines.contains(&"M30"));
            assert!(text.is_ascii());
            for l in &lines {
                let code = l.split('(').next().unwrap();
                for w in code.split_whitespace() {
                    if matches!(w.as_bytes()[0], b'X' | b'Y' | b'Z' | b'F') {
                        assert!(w.contains('.'), "{d:?}: {w} in {l}");
                    }
                }
                if l.contains('(') {
                    assert!(!l.chars().any(|c| c.is_ascii_lowercase()), "{l}");
                }
            }
        }
    }

    #[test]
    fn grbl_programs_keep_to_what_grbl_reads() {
        let mut prog = program();
        prog.notes.push("x".repeat(200));
        for line_numbers in [false, true] {
            let post = Post {
                dialect: Dialect::Grbl,
                line_numbers,
                ..Post::default()
            };
            let text = write(&prog, &post);
            for l in text.lines() {
                assert!(l.len() <= 80, "{} chars: {l}", l.len());
                let code = l.split('(').next().unwrap();
                assert!(!code.contains('T') && !code.contains("M6") && !code.contains("G43"));
                assert!(!l.starts_with('%'));
            }
            assert!(text.is_ascii());
            assert!(text.trim_end().ends_with("M30"));
        }
    }

    #[test]
    fn linuxcnc_changes_the_tool_then_takes_its_length() {
        let text = write(
            &program(),
            &Post {
                dialect: Dialect::LinuxCnc,
                tool: 5,
                line_numbers: true,
                ..Post::default()
            },
        );
        let lines: Vec<&str> = text.lines().collect();
        let change = lines.iter().position(|l| l.ends_with("T5 M6")).unwrap();
        let offset = lines.iter().position(|l| l.contains("G43 H5 Z")).unwrap();
        let spindle = lines.iter().position(|l| l.contains("M3 S")).unwrap();
        assert!(change < spindle && spindle < offset);
        for (k, l) in lines.iter().enumerate() {
            assert!(l.starts_with(&format!("N{} ", 10 * (k + 1))), "{l}");
        }
        // a cut repeats neither its motion word nor an unchanged feed
        let g1 = lines.iter().filter(|l| l.contains(" G1 ")).count();
        let cuts = replay(&text).iter().filter(|m| !m.0).count();
        assert!(g1 < cuts / 3, "{g1} of {cuts}");
    }

    #[test]
    fn dialects_are_found_by_their_keys() {
        for d in Dialect::ALL {
            assert_eq!(Dialect::from_key(d.key()), Some(d));
        }
        assert_eq!(Dialect::from_key(" FANUC "), Some(Dialect::Fanuc));
        assert_eq!(Dialect::from_key("selca"), None);
        let fanuc = Style::standard(Dialect::Fanuc);
        let decimal = |v: f64| fanuc.number(v);
        assert_eq!(decimal(10.0), "10.");
        assert_eq!(decimal(-2.5), "-2.5");
        assert_eq!(decimal(-0.0001), "0.");
        assert_eq!(decimal(0.12345), "0.123");
    }
}
