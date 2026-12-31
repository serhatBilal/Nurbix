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

use crate::cam::num;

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
#[derive(Clone, Debug, Default)]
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
}

impl Dialect {
    pub const ALL: [Dialect; 6] = [
        Dialect::Plain,
        Dialect::Grbl,
        Dialect::LinuxCnc,
        Dialect::Mach3,
        Dialect::Fanuc,
        Dialect::Haas,
    ];

    pub fn name(self) -> &'static str {
        match self {
            Dialect::Plain => "Nurbix (plain)",
            Dialect::Grbl => "GRBL 1.1",
            Dialect::LinuxCnc => "LinuxCNC",
            Dialect::Mach3 => "Mach3",
            Dialect::Fanuc => "Fanuc",
            Dialect::Haas => "Haas",
        }
    }

    /// A name for files and the command line: `plain`, `grbl`, `linuxcnc`, `mach3`, `fanuc`,
    /// `haas`.
    pub fn key(self) -> &'static str {
        match self {
            Dialect::Plain => "plain",
            Dialect::Grbl => "grbl",
            Dialect::LinuxCnc => "linuxcnc",
            Dialect::Mach3 => "mach3",
            Dialect::Fanuc => "fanuc",
            Dialect::Haas => "haas",
        }
    }

    pub fn from_key(key: &str) -> Option<Dialect> {
        Dialect::ALL
            .into_iter()
            .find(|d| d.key().eq_ignore_ascii_case(key.trim()))
    }

    /// Fanuc-style controllers: `%` lines, `O` numbers, decimal points everywhere.
    pub fn fanuc_like(self) -> bool {
        matches!(self, Dialect::Fanuc | Dialect::Haas)
    }

    /// Controllers with a tool changer and length offsets.
    fn changes_tools(self) -> bool {
        matches!(
            self,
            Dialect::LinuxCnc | Dialect::Mach3 | Dialect::Fanuc | Dialect::Haas
        )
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
        }
    }
}

/// GRBL's line buffer.
pub const GRBL_LINE: usize = 80;

pub(crate) struct Out<'a> {
    pub(crate) post: &'a Post,
    pub(crate) text: String,
    pub(crate) n: u32,
}

impl Out<'_> {
    /// A program line, numbered if asked.
    pub(crate) fn line(&mut self, s: &str) {
        if self.post.line_numbers {
            self.n = if self.n >= 99990 { 10 } else { self.n + 10 };
            self.text.push_str(&format!("N{} ", self.n));
        }
        self.text.push_str(s);
        self.text.push('\n');
    }

    /// A line outside the numbering (`%`, the `O` line).
    pub(crate) fn bare(&mut self, s: &str) {
        self.text.push_str(s);
        self.text.push('\n');
    }

    pub(crate) fn number(&self, v: f64) -> String {
        if self.post.dialect.fanuc_like() {
            decimal(v)
        } else {
            num(v)
        }
    }

    pub(crate) fn comment(&self, text: &str) -> String {
        let text: String = text
            .chars()
            .map(|c| match c {
                '(' => '[',
                ')' => ']',
                c => c,
            })
            .collect();
        let d = self.post.dialect;
        if d == Dialect::Plain {
            return format!("({text})");
        }
        let mut t = ascii(&text);
        if d.fanuc_like() {
            t = t.to_ascii_uppercase();
        }
        if d == Dialect::Grbl {
            // room for the parentheses and a line number
            let room = GRBL_LINE - 2 - if self.post.line_numbers { 7 } else { 0 };
            t.truncate(room);
        }
        format!("({t})")
    }

    /// `G0`/`G1` as the dialect spells them.
    pub(crate) fn word(&self, g: u8) -> String {
        if self.post.dialect.fanuc_like() {
            format!("G0{g}")
        } else {
            format!("G{g}")
        }
    }

    fn axes(&self, x: Option<f64>, y: Option<f64>, z: Option<f64>) -> String {
        let mut s = String::new();
        for (name, v) in [('X', x), ('Y', y), ('Z', z)] {
            if let Some(v) = v {
                if !s.is_empty() {
                    s.push(' ');
                }
                s.push(name);
                s.push_str(&self.number(v));
            }
        }
        s
    }
}

/// `v` to three decimals with the decimal point always written (`10.`, `-2.5`, `0.`).
fn decimal(v: f64) -> String {
    let s = format!("{v:.3}");
    let s = s.trim_end_matches('0');
    if s == "-0." {
        "0.".into()
    } else {
        s.into()
    }
}

/// `s` in ASCII: Turkish letters without their marks, anything else as `?`.
fn ascii(s: &str) -> String {
    s.chars()
        .map(|c| match c {
            c if c.is_ascii() => c,
            '\u{2044}' => '/',
            'ç' => 'c',
            'Ç' => 'C',
            'ğ' => 'g',
            'Ğ' => 'G',
            'ı' => 'i',
            'İ' => 'I',
            'ö' => 'o',
            'Ö' => 'O',
            'ş' => 's',
            'Ş' => 'S',
            'ü' => 'u',
            'Ü' => 'U',
            'â' => 'a',
            'î' => 'i',
            'û' => 'u',
            _ => '?',
        })
        .collect()
}

/// What the writer knows of the machine's state.
#[derive(Default)]
struct State {
    /// The motion word in force (dialects other than the plain one); `None` after a cycle.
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
    tools: usize,
    /// The spindle's speed last asked for.
    rpm: f64,
    /// The coolant was shut off for the work to be turned: on again with the spindle.
    dry: bool,
    /// Feeds are given as one over the minutes a move takes (`G93`).
    inverse: bool,
    turn: Turn,
}

impl Out<'_> {
    fn spindle(&mut self, rpm: f64) {
        if self.post.dialect.fanuc_like() {
            self.line(&format!("S{} M03", rpm.round().max(0.0) as u64));
        } else {
            self.line(&format!("M3 S{}", num(rpm)));
        }
        if self.post.coolant {
            self.line(if self.post.dialect.fanuc_like() {
                "M08"
            } else {
                "M8"
            });
        }
    }

    fn offset(&self, t: u32) -> String {
        if self.post.dialect.fanuc_like() {
            format!("G43 H{t:02}")
        } else {
            format!("G43 H{t}")
        }
    }

    /// All the axes at once.
    fn all(&mut self, st: &mut State, at: [f64; 3], turn: &Turn, pace: Pace) {
        self.end_cycle(st);
        let inverse = matches!(pace, Pace::Minutes(_));
        if inverse != st.inverse {
            self.line(if inverse { "G93" } else { "G94" });
            (st.inverse, st.feed) = (inverse, None);
        }
        if let Some(t) = st.offset_due.take() {
            let o = self.offset(t);
            self.line(&o);
        }
        let g = u8::from(pace != Pace::Rapid);
        let plain = self.post.dialect == Dialect::Plain;
        let mut words = Vec::new();
        if plain || st.mode != Some(g) {
            words.push(self.word(g));
        }
        let was = [st.x, st.y, st.z];
        let moves =
            |o: &Self, v: f64, was: Option<f64>| was.map(|w| o.number(w)) != Some(o.number(v));
        for (k, name) in ['X', 'Y', 'Z'].into_iter().enumerate() {
            if moves(self, at[k], was[k]) {
                words.push(format!("{name}{}", self.number(at[k])));
            }
        }
        for (k, t) in turn.iter().enumerate() {
            if let Some((c, v)) = t {
                if moves(self, *v, st.turn[k].map(|t| t.1)) {
                    words.push(format!("{c}{}", self.number(*v)));
                }
            }
        }
        // (nothing moves by as much as is written)
        if words.iter().all(|w| w.starts_with('G')) {
            return;
        }
        match pace {
            // (every such line carries its own)
            Pace::Minutes(m) => words.push(format!("F{}", self.number(1.0 / m.max(1e-5)))),
            Pace::Feed(f) if plain || st.feed != Some(f) => {
                words.push(format!("F{}", self.number(f)));
                st.feed = Some(f);
            }
            _ => {}
        }
        self.line(&words.join(" "));
        st.mode = Some(g);
        (st.x, st.y, st.z) = (Some(at[0]), Some(at[1]), Some(at[2]));
        st.turn = *turn;
    }

    /// Feeds are millimetres a minute again.
    fn by_the_minute(&mut self, st: &mut State) {
        if std::mem::take(&mut st.inverse) {
            self.line("G94");
            st.feed = None;
        }
    }

    /// Ends a canned cycle in force.
    fn end_cycle(&mut self, st: &mut State) {
        if st.cycle.take().is_some() {
            self.line("G80");
            st.mode = None;
        }
    }

    fn rapid(&mut self, st: &mut State, x: Option<f64>, y: Option<f64>, z: Option<f64>) {
        let axes = self.axes(x, y, z);
        let d = self.post.dialect;
        // (to where the tool is already: no move)
        let there = |to: Option<f64>, at: Option<f64>| match (to, at) {
            (None, _) => true,
            (Some(to), Some(at)) => self.number(to) == self.number(at),
            _ => false,
        };
        let stays = there(x, st.x) && there(y, st.y) && there(z, st.z);
        if axes.is_empty() || stays && d != Dialect::Plain {
            return;
        }
        self.end_cycle(st);
        let mut line = String::new();
        if d == Dialect::Plain || st.mode != Some(0) {
            line.push_str(&self.word(0));
            line.push(' ');
        }
        if let Some(t) = st.offset_due.take() {
            // the length offset comes in with the first move along Z
            if z.is_some() && x.is_none() && y.is_none() {
                line.push_str(&self.offset(t));
                line.push(' ');
            } else if z.is_none() {
                // (over the work first: the offset waits for the way down)
                st.offset_due = Some(t);
            } else {
                let o = self.offset(t);
                self.line(&o);
            }
        }
        line.push_str(&axes);
        self.line(&line);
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
        let axes = self.axes(x, y, z);
        if axes.is_empty() {
            return;
        }
        self.end_cycle(st);
        if let Some(t) = st.offset_due.take() {
            let o = self.offset(t);
            self.line(&o);
        }
        // (the plain dialect restates as asked, and whenever the motion was another)
        let (word, with_feed) = if self.post.dialect == Dialect::Plain {
            (restate || st.mode != Some(1), restate)
        } else {
            (st.mode != Some(1), st.feed != Some(f))
        };
        let mut line = String::new();
        if word {
            line.push_str(&self.word(1));
            line.push(' ');
        }
        line.push_str(&axes);
        if with_feed {
            line.push_str(" F");
            line.push_str(&self.number(f));
        }
        self.line(&line);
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
        if let Some(t) = st.offset_due.take() {
            let o = self.offset(t);
            self.line(&o);
        }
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
        let mut line = String::new();
        if self.post.dialect == Dialect::Plain || st.mode != Some(g) {
            line.push_str(&self.word(g));
            line.push(' ');
        }
        let zs = self.number(z);
        let z_moves = st.z.map(|v| self.number(v)) != Some(zs.clone());
        line.push_str(&self.axes(Some(x), Some(y), z_moves.then_some(z)));
        line.push_str(&format!(
            " I{} J{}",
            self.number(cx - sx),
            self.number(cy - sy)
        ));
        if st.feed != Some(f) {
            line.push_str(" F");
            line.push_str(&self.number(f));
        }
        self.line(&line);
        st.mode = Some(g);
        st.feed = Some(f);
        st.z = Some(z);
    }

    #[allow(clippy::too_many_arguments)]
    /// A hole as plain moves (GRBL; LinuxCNC's tapping): down to the retract plane, the cycle, back up to where
    /// the tool started.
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
        if let (Cycle::Tap(_), Dialect::Grbl) = (c, self.post.dialect) {
            let line = self.comment("not tapped: this controller cannot turn the spindle back");
            self.line(&line);
            return;
        }
        self.rapid(st, Some(x), Some(y), None);
        self.rapid(st, None, None, Some(r));
        match c {
            Cycle::Tap(pitch) => {
                let line = format!("G33.1 Z{} K{}", self.number(bottom), num(pitch));
                self.line(&line);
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
                self.line(&format!("G4 P{}", num(s)));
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

    #[allow(clippy::too_many_arguments)]
    /// A hole as a canned cycle: the whole cycle on its first hole, only the position on the
    /// next ones while the cycle stays the same.
    fn drill_cycle(
        &mut self,
        st: &mut State,
        x: f64,
        y: f64,
        bottom: f64,
        r: f64,
        f: f64,
        c: Cycle,
    ) {
        if let Some(t) = st.offset_due.take() {
            let o = self.offset(t);
            self.line(&o);
        }
        let key = (bottom, r, f, c);
        let at = format!("X{} Y{}", self.number(x), self.number(y));
        if st.cycle == Some(key) {
            self.line(&at);
            return;
        }
        let d = self.post.dialect;
        if let (Cycle::Tap(_), Dialect::Fanuc) = (c, d) {
            self.line(&format!("M29 S{}", st.rpm.round().max(0.0) as u64));
        }
        let (g, extra) = match c {
            Cycle::Tap(_) => (84, String::new()),
            Cycle::Bore => (85, String::new()),
            Cycle::Drill => (81, String::new()),
            Cycle::Dwell(s) => (
                82,
                match d {
                    // Fanuc: milliseconds, a whole number
                    Dialect::Fanuc => format!(" P{}", (s * 1000.0).round().max(0.0) as u64),
                    Dialect::Haas => format!(" P{}", decimal(s)),
                    _ => format!(" P{}", num(s)),
                },
            ),
            Cycle::Peck(q) => (
                83,
                match d {
                    // Fanuc: a whole number of least input increments (0.001 mm), as Q takes
                    // no decimal point on many Fanucs; this assumes standard notation (DPI = 0
                    // in parameter 3401): with calculator-type notation it would read as mm
                    Dialect::Fanuc => format!(" Q{}", (q * 1000.0).round().max(1.0) as u64),
                    _ => format!(" Q{}", self.number(q)),
                },
            ),
        };
        let line = format!(
            "G98 G{g} {at} Z{} R{}{extra} F{}",
            self.number(bottom),
            self.number(r),
            self.number(f)
        );
        self.line(&line);
        st.cycle = Some(key);
        st.mode = None;
        st.feed = Some(f);
    }
}

/// `prog` as G-code for `post`'s controller.
pub fn write(prog: &Program, post: &Post) -> String {
    let fitted;
    let prog = if post.arc_tolerance > 0.0 {
        fitted = crate::arcfit::fit(prog, post.arc_tolerance);
        &fitted
    } else {
        prog
    };
    let d = post.dialect;
    let mut o = Out {
        post,
        text: String::new(),
        n: 0,
    };
    let fanuc = d.fanuc_like();
    let mut notes = prog.notes.iter();
    if fanuc {
        o.bare("%");
        let name = match d {
            Dialect::Fanuc => format!("O{:04}", post.program % 10_000),
            _ => format!("O{:05}", post.program % 100_000),
        };
        match notes.next() {
            Some(title) => {
                let line = format!("{name} {}", o.comment(title));
                o.bare(&line);
            }
            None => o.bare(&name),
        }
    }
    for note in notes {
        let line = o.comment(note);
        o.line(&line);
    }
    o.line(match d {
        Dialect::Plain => "G21 G90 G17 G94",
        Dialect::Grbl => "G21 G90 G17 G94 G54",
        Dialect::LinuxCnc | Dialect::Mach3 => "G21 G90 G17 G94 G40 G49 G80 G54",
        Dialect::Fanuc => "G21 G90 G17 G94 G40 G49 G80 G54",
        Dialect::Haas => "G00 G17 G21 G40 G49 G80 G90 G94 G54",
    });
    let mut st = State {
        rpm: prog.spindle,
        ..State::default()
    };
    // a program with tool changes of its own takes its first tool from them
    if !prog.moves.iter().any(|m| matches!(m, Move::Tool { .. })) {
        let t = post.tool;
        match d {
            Dialect::LinuxCnc | Dialect::Mach3 => o.line(&format!("T{t} M6")),
            Dialect::Fanuc => {
                o.line("G91 G28 Z0.");
                o.line("G90");
                o.line(&format!("T{t} M06"));
            }
            Dialect::Haas => o.line(&format!("T{t} M06")),
            Dialect::Plain | Dialect::Grbl => {}
        }
        // (a torch or a beam is switched on by the program itself, where it cuts)
        if prog.spindle > 0.0 {
            o.spindle(prog.spindle);
        }
        st.offset_due = d.changes_tools().then_some(t);
        st.tool = Some(t);
    }
    for m in &prog.moves {
        if !matches!(m, Move::Axes { .. } | Move::Note(_)) {
            o.by_the_minute(&mut st);
        }
        match m {
            Move::Note(text) => {
                let line = o.comment(text);
                o.line(&line);
            }
            // (no controller reads it, and leaving out the turn would cut into the work)
            Move::Lean { .. } => {
                let line = o.comment("a leaning tool: no rotary axes are known for it");
                o.line(&line);
                o.line(if fanuc { "M00" } else { "M0" });
            }
            Move::Axes { at, turn, pace } => o.all(&mut st, *at, turn, *pace),
            Move::Follow(on) => {
                o.end_cycle(&mut st);
                let t = st.tool.unwrap_or(post.tool);
                if *on {
                    st.offset_due = None;
                    match d {
                        Dialect::Fanuc => o.line(&format!("G43.4 H{t:02}")),
                        Dialect::Haas => o.line(&format!("G234 H{t:02}")),
                        _ => {
                            let line = o.offset(t);
                            o.line(&line);
                        }
                    }
                } else {
                    if fanuc {
                        o.line("G49");
                    }
                    st.offset_due = d.changes_tools().then_some(t);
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
                if post.coolant && st.tools > 0 {
                    o.line(if fanuc { "M09" } else { "M9" });
                    st.dry = true;
                }
                if st.tools > 0 {
                    o.line(if fanuc { "M05" } else { "M5" });
                }
                match d {
                    Dialect::Fanuc | Dialect::Haas => {
                        o.line("G91 G28 Z0.");
                        o.line("G90");
                    }
                    Dialect::LinuxCnc | Dialect::Mach3 => o.line("G53 G0 Z0"),
                    Dialect::Plain | Dialect::Grbl => {}
                }
                let line = o.comment(note);
                o.line(&line);
                if *stop {
                    o.line(if fanuc { "M00" } else { "M0" });
                }
                o.line(&format!("G{}", 54 + offset.min(&5)));
                if !turn.is_empty() {
                    let axes = turn.iter().map(|(c, v)| format!(" {c}{}", o.number(*v)));
                    let line = format!("{}{}", o.word(0), axes.collect::<String>());
                    o.line(&line);
                }
                // where the tool is counts anew, its length too
                (st.mode, st.x, st.y, st.z) = (None, None, None, None);
                st.offset_due = st.tool.filter(|_| d.changes_tools());
                let mut to = turn.iter().map(|t| Some(*t));
                st.turn = [to.next().flatten(), to.next().flatten()];
            }
            Move::Spindle { on, rpm, laser } => {
                o.end_cycle(&mut st);
                if *on {
                    st.rpm = *rpm;
                }
                if !*on {
                    o.line(if fanuc { "M05" } else { "M5" });
                } else if fanuc {
                    o.line(&format!("S{} M03", rpm.round().max(0.0) as u64));
                } else {
                    let m = if *laser && d == Dialect::Grbl {
                        "M4"
                    } else {
                        "M3"
                    };
                    o.line(&format!("{m} S{}", num(*rpm)));
                }
                if *on && std::mem::take(&mut st.dry) {
                    o.line(if fanuc { "M08" } else { "M8" });
                }
            }
            Move::Dwell(seconds) => {
                o.end_cycle(&mut st);
                let line = match d {
                    Dialect::Fanuc => format!("G04 X{}", decimal(*seconds)),
                    Dialect::Haas => format!("G04 P{}", decimal(*seconds)),
                    _ => format!("G4 P{}", num(*seconds)),
                };
                o.line(&line);
            }
            Move::Probe { z, feed, set_z } => {
                o.end_cycle(&mut st);
                let line = if fanuc {
                    format!("G31 Z{} F{}", decimal(*z), decimal(*feed))
                } else {
                    format!("G38.2 Z{} F{}", num(*z), num(*feed))
                };
                o.line(&line);
                let set = if fanuc {
                    format!("G92 Z{}", decimal(*set_z))
                } else {
                    format!("G92 Z{}", num(*set_z))
                };
                o.line(&set);
                // the motion and feed in force are the probe's now
                st.mode = None;
                st.feed = None;
                st.z = Some(*set_z);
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
                let synchronised = matches!(cycle, Cycle::Tap(_)) && d == Dialect::LinuxCnc;
                if d == Dialect::Grbl || synchronised {
                    o.end_cycle(&mut st);
                    o.drill_moves(&mut st, *x, *y, *bottom, *retract, *feed, *cycle);
                } else {
                    o.drill_cycle(&mut st, *x, *y, *bottom, *retract, *feed, *cycle);
                }
            }
            Move::Tool {
                number,
                spindle,
                note,
            } => {
                o.end_cycle(&mut st);
                let first = st.tools == 0;
                st.tools += 1;
                st.tool = Some(*number);
                let line = o.comment(note);
                o.line(&line);
                if !first && post.coolant && !std::mem::take(&mut st.dry) {
                    o.line(if fanuc { "M09" } else { "M9" });
                }
                if d.changes_tools() {
                    if !first {
                        o.line(if fanuc { "M05" } else { "M5" });
                    }
                    if d == Dialect::Fanuc {
                        o.line("G91 G28 Z0.");
                        o.line("G90");
                    }
                    o.line(&format!("T{number} {}", if fanuc { "M06" } else { "M6" }));
                    st.offset_due = Some(*number);
                } else if !first {
                    // by hand: stop the spindle and the program
                    o.line("M5");
                    o.line("M0");
                }
                o.spindle(*spindle);
                st.rpm = *spindle;
                // (the change leaves the tool elsewhere)
                (st.mode, st.x, st.y, st.z) = (None, None, None, None);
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
            | Move::Probe { .. } => {}
        }
    }
    o.by_the_minute(&mut st);
    o.end_cycle(&mut st);
    if post.coolant {
        o.line(if fanuc { "M09" } else { "M9" });
    }
    o.line(if fanuc { "M05" } else { "M5" });
    if fanuc {
        o.line("G91 G28 Z0.");
        o.line("G90");
    }
    o.line("M30");
    if fanuc {
        o.bare("%");
    }
    o.text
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
        for d in Dialect::ALL {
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
        for d in Dialect::ALL {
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
                assert!(l.len() <= GRBL_LINE, "{} chars: {l}", l.len());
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
        assert_eq!(Dialect::from_key("heidenhain"), None);
        assert_eq!(decimal(10.0), "10.");
        assert_eq!(decimal(-2.5), "-2.5");
        assert_eq!(decimal(-0.0001), "0.");
        assert_eq!(decimal(0.12345), "0.123");
    }
}
