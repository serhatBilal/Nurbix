//! Heidenhain's conversational programs (Klartext) read back as the moves the tool makes:
//! `L`, `CC` with `C`, `CR`, `TOOL CALL`, the drilling cycles 200, 201, 203, 205, 206, 207 with
//! `M99` or `CYCL CALL`, and dwells. What is not followed is told in the report.
//!
//! After the "TNC 640, Programming of Machining Cycles" manual (01/2021). Coordinates are
//! absolute unless an `I` stands before them.

use crate::gcode::Report;
use crate::post::{Move, Program};

/// Whether a program is one.
pub fn is(text: &str) -> bool {
    text.lines()
        .map(|l| unnumbered(l.trim()))
        .find(|l| !l.is_empty())
        .is_some_and(|l| l.starts_with("BEGIN PGM"))
}

fn unnumbered(l: &str) -> &str {
    l.trim_start_matches(|c: char| c.is_ascii_digit())
        .trim_start()
}

/// A cycle defined: its number and its Q parameters.
#[derive(Default)]
struct Defined {
    number: u32,
    q: Vec<(u32, f64)>,
}

impl Defined {
    fn q(&self, n: u32) -> Option<f64> {
        self.q.iter().find(|q| q.0 == n).map(|q| q.1)
    }
}

struct Reader {
    pos: [f64; 3],
    centre: [f64; 2],
    feed: f64,
    rpm: f64,
    tool: u32,
    scale: f64,
    cycle: Option<Defined>,
    notes: Vec<String>,
    moves: Vec<Move>,
    rep: Report,
}

/// The program read, and what was found.
pub fn read(text: &str) -> (Program, Report) {
    let mut r = Reader {
        pos: [f64::NAN; 3],
        centre: [0.0; 2],
        feed: 0.0,
        rpm: 0.0,
        tool: 0,
        scale: 1.0,
        cycle: None,
        notes: Vec::new(),
        moves: Vec::new(),
        rep: Report::default(),
    };
    // a statement may go on over several lines
    let mut whole = String::new();
    for raw in text.lines() {
        r.rep.lines += 1;
        let raw = raw.trim();
        let (raw, more) = match raw.strip_suffix('~') {
            Some(l) => (l, true),
            None => (raw, false),
        };
        let (code, comment) = match raw.split_once(';') {
            Some((a, b)) => (a, Some(b.trim())),
            None => (raw, None),
        };
        let code = match whole.is_empty() {
            true => unnumbered(code.trim()),
            false => code.trim(),
        };
        if let (true, Some(c)) = (r.notes.is_empty() && code.is_empty(), comment) {
            r.notes.extend((!c.is_empty()).then(|| c.to_string()));
        }
        whole.push_str(code);
        whole.push(' ');
        if !more {
            let line = std::mem::take(&mut whole);
            r.statement(line.trim());
        }
    }
    crate::gcode::measure(&r.moves, &mut r.rep);
    let prog = Program {
        notes: r.notes,
        spindle: 0.0,
        moves: r.moves,
    };
    (prog, r.rep)
}

impl Reader {
    fn warn(&mut self, what: &str) {
        *self.rep.warnings.entry(what.into()).or_default() += 1;
    }

    fn statement(&mut self, line: &str) {
        let words: Vec<String> = line
            .split_whitespace()
            .map(|w| w.to_ascii_uppercase().replace(',', "."))
            .collect();
        let w: Vec<&str> = words.iter().map(String::as_str).collect();
        match w.as_slice() {
            [] => {}
            ["BEGIN", "PGM", rest @ ..] => {
                if rest.last() == Some(&"INCH") {
                    self.scale = 25.4;
                    self.rep.inch = true;
                }
            }
            ["END", "PGM", ..] | ["BLK", "FORM", ..] => {}
            ["TOOL", "CALL", rest @ ..] => self.tool_call(rest),
            ["TOOL", "DEF", ..] | ["STOP", ..] => {}
            ["L", rest @ ..] => self.line(rest),
            ["CC", rest @ ..] => {
                let to = self.place(rest);
                self.centre = [to[0], to[1]];
            }
            ["C", rest @ ..] => self.arc(rest, None),
            ["CR", rest @ ..] => {
                let r = rest.iter().find_map(|w| w.strip_prefix('R')?.parse().ok());
                self.arc(rest, r);
            }
            ["CYCL", "DEF", rest @ ..] => self.define(rest),
            ["CYCL", "CALL"] => self.call(),
            ["CYCL", "CALL", m @ ..] if m.iter().all(|m| m.starts_with('M')) => {
                self.switches(m);
                self.call();
            }
            [q, ..] if q.starts_with('Q') && q.contains('=') => {
                // (a cycle's parameters without the sign that they go on)
                let more = parameters(&w);
                if let Some(c) = &mut self.cycle {
                    c.q.extend(more);
                }
            }
            [m, ..] if m.starts_with('M') && m[1..].chars().all(|c| c.is_ascii_digit()) => {
                self.switches(&w);
            }
            [a, b, ..] => {
                let said = format!("{a} {b} (not followed)");
                self.warn(&said);
            }
            [a] => {
                let said = format!("{a} (not followed)");
                self.warn(&said);
            }
        }
    }

    fn tool_call(&mut self, words: &[&str]) {
        let number = words.first().and_then(|w| w.parse::<u32>().ok());
        let rpm = words.iter().find_map(|w| w.strip_prefix('S')?.parse().ok());
        self.rpm = rpm.unwrap_or(self.rpm);
        if let Some(n) = number {
            self.tool = n;
            self.rep.tools.push(n);
            self.moves.push(Move::Tool {
                number: n,
                spindle: self.rpm,
                note: format!("T{n}"),
            });
        }
    }

    /// The machine's switches of a line; whether a cycle is called there (`M99`).
    fn switches(&mut self, words: &[&str]) -> bool {
        let mut call = false;
        for w in words {
            let Some(m) = w.strip_prefix('M').and_then(|n| n.parse::<u32>().ok()) else {
                continue;
            };
            match m {
                3 | 4 | 13 | 14 => self.moves.push(Move::Spindle {
                    on: true,
                    rpm: self.rpm,
                    laser: false,
                }),
                5 => self.moves.push(Move::Spindle {
                    on: false,
                    rpm: 0.0,
                    laser: false,
                }),
                99 => call = true,
                0 | 1 | 2 | 6 | 8 | 9 | 30 | 91 => {}
                _ => self.warn(&format!("M{m} (not understood)")),
            }
        }
        call
    }

    /// Where `X+10 IY-5` go from where the tool is.
    fn place(&self, words: &[&str]) -> [f64; 3] {
        let mut to = self.pos;
        for w in words {
            let (w, more) = match w.strip_prefix('I') {
                Some(w) => (w, true),
                None => (*w, false),
            };
            let Some(k) = w.chars().next().and_then(|c| "XYZ".find(c)) else {
                continue;
            };
            if let Ok(v) = w[1..].parse::<f64>() {
                let v = v * self.scale;
                to[k] = if more { self.pos[k] + v } else { v };
            }
        }
        to
    }

    fn take_feed(&mut self, words: &[&str]) -> bool {
        let feeds = words.iter().filter_map(|w| w.strip_prefix('F'));
        let mut rapid = false;
        for f in feeds {
            match f.parse::<f64>() {
                Ok(v) => self.feed = v * self.scale,
                Err(_) => rapid |= f == "MAX",
            }
        }
        rapid
    }

    fn line(&mut self, words: &[&str]) {
        let rapid = self.take_feed(words);
        if words.iter().any(|w| matches!(*w, "M91" | "M92")) {
            self.warn("M91 (left out: machine coordinates)");
            return;
        }
        if words.iter().any(|w| {
            let w = w.strip_prefix('I').unwrap_or(w);
            w.starts_with(['A', 'B', 'C', 'U', 'V', 'W']) && w[1..].parse::<f64>().is_ok()
        }) {
            self.warn("rotary axes (not followed)");
        }
        if words.iter().any(|w| matches!(*w, "RL" | "RR")) {
            self.warn("RL/RR (cutter compensation not applied)");
        }
        let to = self.place(words);
        let is = |k: usize, c: char| {
            let there = words
                .iter()
                .any(|w| w.strip_prefix('I').unwrap_or(w).starts_with(c));
            there.then_some(to[k])
        };
        let (x, y, z) = (is(0, 'X'), is(1, 'Y'), is(2, 'Z'));
        if [x, y, z] != [None; 3] {
            self.moves.push(match rapid {
                true => Move::Rapid { x, y, z },
                false => Move::Cut {
                    x,
                    y,
                    z,
                    feed: self.feed,
                    restate: false,
                },
            });
        }
        self.pos = to;
        if self.switches(words) {
            self.call();
        }
    }

    /// `C` about the centre last given, or `CR` by its radius (negative: the longer way round).
    fn arc(&mut self, words: &[&str], radius: Option<f64>) {
        self.take_feed(words);
        let to = self.place(words);
        let ccw = words.contains(&"DR+");
        if let Some(r) = radius {
            let r = r * self.scale;
            let (dx, dy) = (to[0] - self.pos[0], to[1] - self.pos[1]);
            let chord = dx.hypot(dy);
            let h = (r * r - 0.25 * chord * chord).max(0.0).sqrt();
            let s = match ccw == (r > 0.0) {
                true => h / chord,
                false => -h / chord,
            };
            let (mx, my) = (0.5 * (self.pos[0] + to[0]), 0.5 * (self.pos[1] + to[1]));
            self.centre = [mx - dy * s, my + dx * s];
        }
        self.moves.push(Move::Arc {
            x: to[0],
            y: to[1],
            z: to[2],
            cx: self.centre[0],
            cy: self.centre[1],
            ccw,
            feed: self.feed,
        });
        self.pos = to;
        if self.switches(words) {
            self.call();
        }
    }

    fn define(&mut self, words: &[&str]) {
        let Some(first) = words.first() else {
            return;
        };
        let (number, part) = first.split_once('.').unwrap_or((first, ""));
        match number.parse::<u32>() {
            Ok(9) => {
                let s = (part == "1").then(|| words.iter().rev().find_map(|w| w.parse().ok()));
                self.moves.extend(s.flatten().map(Move::Dwell));
            }
            Ok(n @ (200 | 201 | 203 | 205 | 206 | 207)) => {
                self.cycle = Some(Defined {
                    number: n,
                    q: parameters(words),
                });
            }
            // (a datum, a tolerance)
            Ok(247 | 32) => {}
            _ => {
                self.cycle = None;
                self.warn(&format!("CYCL DEF {number} (not followed)"));
            }
        }
    }

    /// The cycle where the tool is.
    fn call(&mut self) {
        let Some(c) = self.cycle.take() else {
            self.warn("a cycle called before it was defined");
            return;
        };
        let q = |n: u32| c.q(n).unwrap_or(0.0) * self.scale;
        let surface = q(203);
        let (clear, bottom) = (surface + q(200), surface + q(201));
        let high = (surface + q(204)).max(clear);
        let peck = match c.q(202) {
            Some(_) if q(202) > 0.0 => q(202),
            _ => f64::INFINITY,
        };
        let (dwell, feed) = (c.q(211).unwrap_or(0.0), q(206));
        let rapid = |z: f64| Move::Rapid {
            x: None,
            y: None,
            z: Some(z),
        };
        let cut = |z: f64, feed: f64| Move::Cut {
            x: None,
            y: None,
            z: Some(z),
            feed,
            restate: false,
        };
        let feed = match c.number {
            207 => self.rpm * q(239).abs(),
            _ => feed,
        };
        let mut moves = vec![rapid(clear)];
        let mut at = surface;
        loop {
            let next = (at - peck).max(bottom);
            moves.push(cut(next, feed));
            if next <= bottom + 1e-9 {
                break;
            }
            moves.extend([rapid(clear), rapid(next + 0.2f64.min(clear - next))]);
            at = next;
        }
        if dwell > 0.0 {
            moves.push(Move::Dwell(dwell));
        }
        let back = c.q(208).map(|f| f * self.scale).filter(|f| *f > 0.0);
        moves.push(match (c.number, back) {
            (206 | 207, _) => cut(clear, feed),
            (201, f) => cut(clear, f.unwrap_or(feed)),
            _ => rapid(clear),
        });
        moves.push(rapid(high));
        self.moves.extend(moves);
        self.pos[2] = high;
        self.cycle = Some(c);
    }
}

fn parameters(words: &[&str]) -> Vec<(u32, f64)> {
    let of = |w: &&str| {
        let (q, v) = w.strip_prefix('Q')?.split_once('=')?;
        Some((q.parse().ok()?, v.parse().ok()?))
    };
    words.iter().filter_map(of).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_program_of_the_manual_is_read_as_it_cuts() {
        let text = "0 BEGIN PGM C200 MM\n1 BLK FORM 0.1 Z X+0 Y+0 Z-20\n2 BLK FORM 0.2 X+100 Y+100 Z+0\n\
            3 TOOL CALL 1 Z S4500\n4 L Z+250 R0 FMAX\n5 CYCL DEF 200 DRILLING\n  Q200=2 ;SET-UP CLEARANCE\n  \
            Q201=-15 ;DEPTH\n  Q206=250 ;FEED RATE FOR PLNGNG\n  Q202=5 ;PLUNGING DEPTH\n  Q210=0 ;DWELL TIME AT TOP\n  \
            Q203=-10 ;SURFACE COORDINATE\n  Q204=20 ;2ND SET-UP CLEARANCE\n  Q211=0.2 ;DWELL TIME AT DEPTH\n\
            6 L X+10 Y+10 R0 FMAX M3\n7 CYCL CALL\n8 L Y+90 R0 FMAX M99\n9 L IX+80 R0 FMAX M99\n\
            10 CC X+90 Y+50\n11 C X+90 Y+10 DR- F100\n12 L Z+250 R0 FMAX M2\n13 END PGM C200 MM\n";
        assert!(is(text));
        let (p, rep) = read(text);
        assert!(rep.warnings.is_empty(), "{:?}", rep.warnings);
        assert_eq!(rep.tools, vec![1]);
        let deep = p
            .moves
            .iter()
            .filter(|m| matches!(m, Move::Cut { z: Some(z), .. } if *z == -25.0));
        assert_eq!(deep.count(), 3);
        // (three pecks a hole, and a wait at each bottom)
        assert_eq!(
            p.moves
                .iter()
                .filter(|m| matches!(m, Move::Cut { .. }))
                .count(),
            9
        );
        assert_eq!(
            p.moves
                .iter()
                .filter(|m| matches!(m, Move::Dwell(_)))
                .count(),
            3
        );
        let arc = p.moves.iter().find_map(|m| match *m {
            Move::Arc {
                x, y, cx, cy, ccw, ..
            } => Some((x, y, cx, cy, ccw)),
            _ => None,
        });
        assert_eq!(arc, Some((90.0, 10.0, 90.0, 50.0, false)));
        let at = p.moves.iter().rev().find_map(|m| match *m {
            Move::Rapid { x: Some(x), .. } => Some(x),
            _ => None,
        });
        assert_eq!(at, Some(90.0));
    }
}
