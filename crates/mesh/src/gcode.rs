//! Reading G-code back: a program from any CAM system (or Nurbix's own) as the moves the tool
//! makes, to preview, simulate on the stock and time; and a report of what it holds.
//!
//! The words are read the way RS274/NGC (LinuxCNC's interpreter, the common ground of GRBL,
//! Mach3, Fanuc and Haas) reads them, one block at a time with its modal state: motion
//! (`G0`–`G3`, the canned cycles `G73`, `G81`–`G89` until `G80`), plane (`G17`–`G19`), units
//! (`G20`/`G21`, inches read as millimetres × 25.4), distances (`G90`/`G91`; arc centres
//! incremental unless `G90.1`), the feed, the spindle (`M3`/`M4`/`M5` with `S`), tool changes
//! (`T` with `M6`), dwells (`G4 P` seconds, `G04 X` seconds; `P` without a decimal point in a
//! numbered program is Fanuc's milliseconds), probing (`G38.2`, Fanuc's `G31`; the `G92` after
//! it taken as the height found). Arcs in the XY plane stay arcs (helical where Z moves);
//! those in XZ or YZ become lines within a tolerance; arcs by radius (`R`, negative for more
//! than half a turn) are found their centre. Canned cycles are spelled out as the moves they
//! make (to the retract plane, down at the feed, pecks, back up to the initial level after
//! `G98` or the retract plane after `G99`). Homing (`G28`, `G30`) and moves in machine
//! coordinates (`G53`) are left out, the position kept; cutter compensation (`G41`/`G42`) is
//! not applied (the path is taken as the tool's centre) and reported. Comments are dropped,
//! the first one kept as the title.

use crate::post::{Move, Program};
use std::collections::BTreeMap;
use std::f64::consts::PI;

/// What reading a program found besides its moves.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Report {
    pub lines: usize,
    /// Words not understood or not followed, with how often (e.g. `G41 (cutter
    /// compensation not applied)`).
    pub warnings: BTreeMap<String, usize>,
    /// The tools changed to, in order.
    pub tools: Vec<u32>,
    /// The box the cutting moves stay in (`None` without any).
    pub bounds: Option<([f64; 3], [f64; 3])>,
    pub cut_length: f64,
    pub rapid_length: f64,
    /// Read in inches (and converted).
    pub inch: bool,
}

/// The modal state while reading.
struct State {
    pos: [f64; 3],
    motion: u32,
    /// 17, 18 or 19.
    plane: u32,
    scale: f64,
    absolute: bool,
    arc_absolute: bool,
    feed: f64,
    rpm: f64,
    tool: u32,
    /// Canned cycles: back to the initial level (`G98`) or the retract plane (`G99`), the
    /// retract plane, the depth, the peck and the dwell in force.
    initial_back: bool,
    cycle_r: f64,
    cycle_z: f64,
    cycle_q: f64,
    cycle_p: f64,
    /// The height the current run of cycles began at.
    cycle_level: Option<f64>,
}

/// A Siemens cycle (`MCALL CYCLE81(…)`): its `G` cycle, and where it goes.
struct Called {
    motion: u32,
    level: f64,
    r: f64,
    z: f64,
    q: f64,
    p: f64,
}

/// What a line for a Siemens control says that no other one reads.
enum Siemens {
    /// A cycle, at every place from here on or only here.
    Cycle(Called, bool),
    /// The cycle called at every place is over.
    Over,
    /// Coordinates of the machine.
    Machine,
    Unknown(String),
}

/// The line `code` if it is one only a Siemens control reads.
fn siemens(code: &str) -> Option<Siemens> {
    let code = code.trim_start_matches(['N', 'n']);
    let code = code.trim_start_matches(|c: char| c.is_ascii_digit()).trim();
    let upper = code.to_ascii_uppercase();
    let (always, rest) = match upper.strip_prefix("MCALL") {
        Some(r) => (true, r.trim()),
        None => (false, upper.as_str()),
    };
    if always && rest.is_empty() {
        return Some(Siemens::Over);
    }
    if rest.starts_with("SUPA") || rest.starts_with("G153") {
        return Some(Siemens::Machine);
    }
    if let Some(args) = rest.strip_prefix("CYCLE") {
        let (number, args) = args.split_once('(')?;
        let args: Vec<Option<f64>> = args
            .trim_end()
            .trim_end_matches(')')
            .split(',')
            .map(|a| a.trim().parse().ok())
            .collect();
        let of = |k: usize| args.get(k).copied().flatten();
        let plane = of(1).unwrap_or(0.0);
        let z = of(3).or(of(4).map(|d| plane - d));
        let (q, p, motion) = match number.trim() {
            "81" => (0.0, 0.0, 81),
            "82" => (0.0, of(5).unwrap_or(0.0), 82),
            "83" => {
                let first = of(6).or(of(5).map(|d| plane - d));
                (first.unwrap_or(0.0), of(8).unwrap_or(0.0), 83)
            }
            "84" => (0.0, 0.0, 84),
            "85" => (0.0, 0.0, 85),
            n => return Some(Siemens::Unknown(format!("CYCLE{n}"))),
        };
        let z = z?;
        let c = Called {
            motion,
            level: of(0).unwrap_or(plane),
            r: plane + of(2).unwrap_or(0.0),
            z,
            q,
            p,
        };
        return Some(Siemens::Cycle(c, always));
    }
    let word: String = rest.chars().take_while(char::is_ascii_alphabetic).collect();
    (word.len() > 1).then(|| Siemens::Unknown(rest.split(['(', ' ']).next().unwrap_or("").into()))
}

/// `text` read as the moves the tool makes; arcs off the XY plane become lines within `tol`.
/// A Heidenhain program in plain language is read as well (see [`crate::klartext`]).
pub fn read(text: &str, tol: f64) -> (Program, Report) {
    if crate::klartext::is(text) {
        return crate::klartext::read(text);
    }
    // (a Siemens cycle in force at every place)
    let mut called: Option<Called> = None;
    let mut st = State {
        pos: [f64::NAN; 3],
        motion: 0,
        plane: 17,
        scale: 1.0,
        absolute: true,
        arc_absolute: false,
        feed: 0.0,
        rpm: 0.0,
        tool: 0,
        initial_back: true,
        cycle_r: f64::NAN,
        cycle_z: f64::NAN,
        cycle_q: 0.0,
        cycle_p: 0.0,
        cycle_level: None,
    };
    let mut rep = Report::default();
    let mut notes = Vec::new();
    let mut moves: Vec<Move> = Vec::new();
    let warn = |rep: &mut Report, w: String| *rep.warnings.entry(w).or_default() += 1;
    let mut numbered = false;
    for raw in text.lines() {
        rep.lines += 1;
        let (code, comment) = strip(raw);
        if notes.is_empty() {
            if let Some(c) = comment.filter(|c| !c.trim().is_empty()) {
                notes.push(c.trim().to_string());
            }
        }
        let code = code.trim();
        if code.is_empty() || code.starts_with('%') || code.starts_with('/') {
            continue;
        }
        // (parentheses are comments to the others)
        match siemens(raw.split(';').next().unwrap_or("").trim()) {
            None => {}
            Some(Siemens::Over) => {
                called = None;
                continue;
            }
            Some(Siemens::Machine) => {
                warn(&mut rep, "SUPA (left out: machine coordinates)".into());
                continue;
            }
            Some(Siemens::Unknown(w)) => {
                warn(&mut rep, format!("{w} (not understood)"));
                continue;
            }
            Some(Siemens::Cycle(c, always)) => {
                match always {
                    true => called = Some(c),
                    false => at_place(&mut moves, &mut st, &c, [None; 3]),
                }
                continue;
            }
        }
        if code.contains(['#', '[', '$']) {
            warn(&mut rep, "arithmetic (left out)".into());
            continue;
        }
        let words = match words(code) {
            Ok(w) => w,
            Err(e) => {
                warn(&mut rep, e);
                continue;
            }
        };
        if words.first().is_some_and(|w| w.0 == 'O') {
            // a program number: Fanuc's or Haas' frame
            numbered = true;
        }
        let get = |c: char| words.iter().find(|w| w.0 == c).map(|w| w.1);
        // a dwell's P: seconds, but milliseconds where a numbered program writes it without
        // a decimal point (Fanuc)
        let seconds = |c: char| {
            words.iter().find(|w| w.0 == c).map(|w| {
                if c == 'P' && numbered && !w.2 {
                    w.1 / 1000.0
                } else {
                    w.1
                }
            })
        };
        let gs: Vec<f64> = words.iter().filter(|w| w.0 == 'G').map(|w| w.1).collect();
        let ms: Vec<u32> = words
            .iter()
            .filter(|w| w.0 == 'M')
            .map(|w| w.1.round() as u32)
            .collect();
        if words.iter().any(|w| w.0 == 'O') && words.len() == 1 {
            continue;
        }
        let (mut skip_motion, mut waits) = (false, false);
        let mut motion_word = None;
        for &g in &gs {
            let gi = (g * 10.0).round() as i64;
            match gi {
                0 | 10 | 20 | 30 => motion_word = Some((gi / 10) as u32),
                170 | 180 | 190 => st.plane = (gi / 10) as u32,
                200 => {
                    st.scale = 25.4;
                    rep.inch = true;
                }
                210 => st.scale = 1.0,
                // (units too, on a Siemens control)
                700 | 7000 if axes_none(&words) => {
                    st.scale = 25.4;
                    rep.inch = true;
                }
                710 | 7100 if axes_none(&words) => st.scale = 1.0,
                900 => st.absolute = true,
                910 => st.absolute = false,
                901 => st.arc_absolute = true,
                911 => st.arc_absolute = false,
                980 => st.initial_back = true,
                990 => st.initial_back = false,
                800 => {
                    st.motion = 1000;
                    st.cycle_level = None;
                }
                730 | 810 | 820 | 830 | 840 | 850 | 860 | 870 | 880 | 890 => {
                    motion_word = Some((gi / 10) as u32)
                }
                40 => {
                    // a dwell: P seconds (X on Fanuc, F on a Siemens control)
                    let s = seconds('P').or(get('X')).or(get('F')).unwrap_or(0.0);
                    waits = true;
                    moves.push(Move::Dwell(s));
                    skip_motion = true;
                }
                // a macro: of Renishaw's, the one that only goes somewhere is followed
                650 => {
                    let p = get('P').unwrap_or(0.0);
                    if p == 9810.0 {
                        motion_word = Some(1);
                    } else {
                        warn(&mut rep, format!("G65 P{} (not followed)", fmt(p)));
                        skip_motion = true;
                    }
                }
                100 => {
                    warn(&mut rep, "G10 (left out: an offset set)".into());
                    skip_motion = true;
                }
                280 | 300 | 530 => {
                    warn(
                        &mut rep,
                        format!("G{} (left out: machine coordinates)", gi / 10),
                    );
                    skip_motion = true;
                }
                // probing (`G31`: Fanuc's skip)
                310 | 382 | 383 | 384 | 385 => {
                    let z = get('Z').map(|v| v * st.scale);
                    let f = get('F').map(|v| v * st.scale).unwrap_or(st.feed);
                    if let Some(z) = z {
                        moves.push(Move::Probe {
                            z,
                            feed: f,
                            set_z: z,
                        });
                    }
                    skip_motion = true;
                }
                920 => {
                    // after a probe: the height found counts as this; otherwise the position
                    // is renamed (the program's own coordinates are kept)
                    if let (Some(z), Some(Move::Probe { set_z, .. })) = (get('Z'), moves.last_mut())
                    {
                        *set_z = z * st.scale;
                        st.pos[2] = z * st.scale;
                    } else {
                        warn(
                            &mut rep,
                            "G92 (offset taken as the program's coordinates)".into(),
                        );
                        for (k, c) in ['X', 'Y', 'Z'].into_iter().enumerate() {
                            if let Some(v) = get(c) {
                                st.pos[k] = v * st.scale;
                            }
                        }
                    }
                    skip_motion = true;
                }
                410 | 420 => warn(
                    &mut rep,
                    format!("G{} (cutter compensation not applied)", gi / 10),
                ),
                // offsets, compensation off, feed per minute, exact stop, path blending: no
                // change to the path
                400 | 430 | 490 | 540 | 550 | 560 | 570 | 580 | 590 | 610 | 640 | 940 => {}
                5050..=5990 => {}
                _ => warn(&mut rep, format!("G{} (not understood)", fmt(g))),
            }
        }
        if let Some(f) = get('F').filter(|_| !waits) {
            st.feed = f * st.scale;
        }
        if let Some(s) = get('S') {
            st.rpm = s;
        }
        if let Some(t) = get('T') {
            st.tool = t.round().max(0.0) as u32;
        }
        for &m in &ms {
            match m {
                6 => {
                    rep.tools.push(st.tool);
                    moves.push(Move::Tool {
                        number: st.tool,
                        spindle: st.rpm,
                        note: format!("T{}", st.tool),
                    });
                }
                3 | 4 => moves.push(Move::Spindle {
                    on: true,
                    rpm: st.rpm,
                    laser: m == 4,
                }),
                5 => moves.push(Move::Spindle {
                    on: false,
                    rpm: 0.0,
                    laser: false,
                }),
                0 | 1 | 7 | 8 | 9 => {}
                2 | 30 => {}
                _ => warn(&mut rep, format!("M{m} (not understood)")),
            }
        }
        if let Some(m) = motion_word {
            st.motion = m;
            if !(73..=89).contains(&m) {
                st.cycle_level = None;
            }
        }
        if skip_motion {
            continue;
        }
        let axes: [Option<f64>; 3] = [get('X'), get('Y'), get('Z')];
        if axes.iter().all(|a| a.is_none()) && !(motion_word.is_some() && get('R').is_some()) {
            continue;
        }
        if let (Some(c), [x, y, None]) = (&called, axes) {
            at_place(&mut moves, &mut st, c, [x, y, None]);
            continue;
        }
        // where the block goes
        let mut to = st.pos;
        for k in 0..3 {
            if let Some(v) = axes[k] {
                let v = v * st.scale;
                to[k] = if st.absolute || st.pos[k].is_nan() {
                    v
                } else {
                    st.pos[k] + v
                };
            }
        }
        match st.motion {
            0 => moves.push(Move::Rapid {
                x: axes[0].map(|_| to[0]),
                y: axes[1].map(|_| to[1]),
                z: axes[2].map(|_| to[2]),
            }),
            1 => moves.push(Move::Cut {
                x: axes[0].map(|_| to[0]),
                y: axes[1].map(|_| to[1]),
                z: axes[2].map(|_| to[2]),
                feed: st.feed,
                restate: false,
            }),
            2 | 3 => {
                if st.pos.iter().any(|v| v.is_nan()) {
                    warn(
                        &mut rep,
                        "arc from an unknown position (taken as a line)".into(),
                    );
                    moves.push(Move::Cut {
                        x: Some(to[0]),
                        y: Some(to[1]),
                        z: Some(to[2]),
                        feed: st.feed,
                        restate: false,
                    });
                } else {
                    match arc(&st, to, &get) {
                        Ok(a) => emit_arc(&mut moves, &st, to, a, st.motion == 3, tol),
                        Err(e) => {
                            warn(&mut rep, e);
                            moves.push(Move::Cut {
                                x: Some(to[0]),
                                y: Some(to[1]),
                                z: Some(to[2]),
                                feed: st.feed,
                                restate: false,
                            });
                        }
                    }
                }
            }
            73 | 81..=89 => {
                let dwell = seconds('P');
                cycle(&mut moves, &mut st, axes, &get, dwell);
                to = st.pos;
            }
            _ => {
                warn(&mut rep, "coordinates with no motion in force".into());
            }
        }
        st.pos = to;
    }
    measure(&moves, &mut rep);
    (
        Program {
            notes,
            spindle: 0.0,
            moves,
        },
        rep,
    )
}

/// The report's sums, from the moves.
pub(crate) fn measure(moves: &[Move], rep: &mut Report) {
    let mut pos = [f64::NAN; 3];
    let grow = |b: &mut Option<([f64; 3], [f64; 3])>, p: [f64; 3]| {
        if p.iter().any(|v| v.is_nan()) {
            return;
        }
        match b {
            Some((lo, hi)) => {
                for k in 0..3 {
                    lo[k] = lo[k].min(p[k]);
                    hi[k] = hi[k].max(p[k]);
                }
            }
            None => *b = Some((p, p)),
        }
    };
    for m in moves {
        let (to, cut) = match *m {
            Move::Rapid { x, y, z } => (
                [
                    x.unwrap_or(pos[0]),
                    y.unwrap_or(pos[1]),
                    z.unwrap_or(pos[2]),
                ],
                false,
            ),
            Move::Cut { x, y, z, .. } => (
                [
                    x.unwrap_or(pos[0]),
                    y.unwrap_or(pos[1]),
                    z.unwrap_or(pos[2]),
                ],
                true,
            ),
            Move::Arc {
                x,
                y,
                z,
                cx,
                cy,
                ccw,
                ..
            } => {
                let len = arc_length(pos, [x, y, z], [cx, cy], ccw);
                if len.is_finite() {
                    rep.cut_length += len;
                    grow(&mut rep.bounds, pos);
                }
                // the arc's own extent: the points of it furthest each way
                let r = (x - cx).hypot(y - cy);
                for a in [0.0, 0.5 * PI, PI, 1.5 * PI] {
                    let q = [cx + r * a.cos(), cy + r * a.sin()];
                    if on_arc(pos, [x, y], [cx, cy], ccw, q) {
                        grow(&mut rep.bounds, [q[0], q[1], z]);
                    }
                }
                grow(&mut rep.bounds, [x, y, z]);
                pos = [x, y, z];
                continue;
            }
            Move::Probe { set_z, .. } => {
                pos[2] = set_z;
                continue;
            }
            _ => continue,
        };
        let len = (0..3).map(|k| (to[k] - pos[k]).powi(2)).sum::<f64>().sqrt();
        if len.is_finite() {
            if cut {
                rep.cut_length += len;
            } else {
                rep.rapid_length += len;
            }
        }
        if cut {
            grow(&mut rep.bounds, pos);
            grow(&mut rep.bounds, to);
        }
        pos = to;
    }
}

/// Whether a line goes nowhere.
fn axes_none(words: &[(char, f64, bool)]) -> bool {
    !words.iter().any(|w| matches!(w.0, 'X' | 'Y' | 'Z' | 'P'))
}

/// A number as written (`38.2`, `81`).
fn fmt(g: f64) -> String {
    let s = format!("{g:.1}");
    s.trim_end_matches(".0").to_string()
}

/// The code of a line and its first comment (parentheses or after `;`).
fn strip(raw: &str) -> (String, Option<String>) {
    let mut code = String::new();
    let mut comment: Option<String> = None;
    let mut depth = 0;
    let mut cur = String::new();
    let mut chars = raw.chars();
    while let Some(c) = chars.next() {
        match c {
            '(' => {
                depth += 1;
            }
            ')' if depth > 0 => {
                depth -= 1;
                if depth == 0 && comment.is_none() {
                    comment = Some(std::mem::take(&mut cur));
                }
                cur.clear();
            }
            ';' if depth == 0 => {
                let rest: String = chars.by_ref().collect();
                if comment.is_none() {
                    comment = Some(rest);
                }
                break;
            }
            c if depth > 0 => cur.push(c),
            c => code.push(c),
        }
    }
    (code, comment)
}

/// The words of a line: a letter, a number and whether it was written with a decimal point
/// (`N` numbers dropped).
fn words(code: &str) -> Result<Vec<(char, f64, bool)>, String> {
    let mut out = Vec::new();
    let chars: Vec<char> = code.chars().filter(|c| !c.is_whitespace()).collect();
    let mut i = 0;
    while i < chars.len() {
        let c = chars[i].to_ascii_uppercase();
        if !c.is_ascii_alphabetic() {
            return Err(format!("'{}' (not a word)", chars[i]));
        }
        i += 1;
        let start = i;
        while i < chars.len() && (chars[i].is_ascii_digit() || matches!(chars[i], '.' | '-' | '+'))
        {
            i += 1;
        }
        let num: String = chars[start..i].iter().collect();
        let v = num
            .parse::<f64>()
            .map_err(|_| format!("{c}{num} (not a number)"))?;
        if c != 'N' {
            out.push((c, v, num.contains('.')));
        }
    }
    Ok(out)
}

/// An arc's centre in its plane's coordinates (`u`, `v`: X Y, Z X or Y Z) and the plane's
/// axes.
struct ArcGeom {
    c: [f64; 2],
    axes: [usize; 3],
}

/// The centre of the arc from the position to `to`, by `I J K` or by `R`.
fn arc(st: &State, to: [f64; 3], get: &dyn Fn(char) -> Option<f64>) -> Result<ArcGeom, String> {
    // the plane's two axes and the one along it, and the centre words for them
    let (axes, words) = match st.plane {
        18 => ([2, 0, 1], ['K', 'I']),
        19 => ([1, 2, 0], ['J', 'K']),
        _ => ([0, 1, 2], ['I', 'J']),
    };
    let (u0, v0) = (st.pos[axes[0]], st.pos[axes[1]]);
    let (u1, v1) = (to[axes[0]], to[axes[1]]);
    let ccw = st.motion == 3;
    if let Some(r) = get('R') {
        let r = r * st.scale;
        let (dx, dy) = (u1 - u0, v1 - v0);
        let chord = dx.hypot(dy);
        if chord <= 0.0 {
            return Err("arc by R with no chord (left as a line)".into());
        }
        let h2 = r * r - 0.25 * chord * chord;
        if h2 < -1e-6 * r * r {
            return Err("arc by R shorter than half its chord (left as a line)".into());
        }
        let h = h2.max(0.0).sqrt();
        // the centre left of the chord for a short arc anticlockwise, right clockwise; the
        // other side for more than half a turn (negative R)
        let left = ccw == (r > 0.0);
        let s = if left { 1.0 } else { -1.0 };
        let (mx, my) = (0.5 * (u0 + u1), 0.5 * (v0 + v1));
        let (px, py) = (-dy / chord, dx / chord);
        return Ok(ArcGeom {
            c: [mx + s * px * h, my + s * py * h],
            axes,
        });
    }
    let off = |w: char| get(w).map(|v| v * st.scale);
    let (i, j) = (off(words[0]), off(words[1]));
    if i.is_none() && j.is_none() {
        return Err("arc without a centre (left as a line)".into());
    }
    let c = if st.arc_absolute {
        [i.unwrap_or(u0), j.unwrap_or(v0)]
    } else {
        [u0 + i.unwrap_or(0.0), v0 + j.unwrap_or(0.0)]
    };
    Ok(ArcGeom { c, axes })
}

/// An arc into the moves: in the XY plane as an arc, in the others as lines within `tol`.
fn emit_arc(moves: &mut Vec<Move>, st: &State, to: [f64; 3], a: ArcGeom, ccw: bool, tol: f64) {
    if a.axes == [0, 1, 2] {
        moves.push(Move::Arc {
            x: to[0],
            y: to[1],
            z: to[2],
            cx: a.c[0],
            cy: a.c[1],
            ccw,
            feed: st.feed,
        });
        return;
    }
    // in the plane's own coordinates: (u, v) turning about c, w along
    let [iu, iv, iw] = a.axes;
    let (p0, p1) = (st.pos, to);
    let r = (p0[iu] - a.c[0]).hypot(p0[iv] - a.c[1]);
    let a0 = (p0[iv] - a.c[1]).atan2(p0[iu] - a.c[0]);
    let mut sweep = (p1[iv] - a.c[1]).atan2(p1[iu] - a.c[0]) - a0;
    // (u, v) turn as X Y do seen from +Z: Z X seen from +Y, Y Z from +X; `G3` anticlockwise
    if ccw && sweep <= 1e-12 {
        sweep += 2.0 * PI;
    } else if !ccw && sweep >= -1e-12 {
        sweep -= 2.0 * PI;
    }
    let step = if tol >= r {
        PI / 4.0
    } else {
        2.0 * (1.0 - tol / r).acos()
    };
    let n = ((sweep.abs() / step).ceil() as usize).max(1);
    for k in 1..=n {
        let t = k as f64 / n as f64;
        let ang = a0 + sweep * t;
        let mut q = [0.0; 3];
        q[iu] = a.c[0] + r * ang.cos();
        q[iv] = a.c[1] + r * ang.sin();
        q[iw] = p0[iw] + (p1[iw] - p0[iw]) * t;
        if k == n {
            q = p1;
        }
        moves.push(Move::Cut {
            x: Some(q[0]),
            y: Some(q[1]),
            z: Some(q[2]),
            feed: st.feed,
            restate: false,
        });
    }
}

/// A Siemens cycle where the tool is, or at another place.
fn at_place(moves: &mut Vec<Move>, st: &mut State, c: &Called, axes: [Option<f64>; 3]) {
    let was = st.motion;
    (st.motion, st.cycle_level, st.initial_back) = (c.motion, Some(c.level), true);
    (st.cycle_r, st.cycle_z, st.cycle_q, st.cycle_p) = (c.r, c.z, c.q, c.p);
    cycle(moves, st, axes, &|_| None, None);
    (st.motion, st.cycle_level) = (was, None);
}

/// A canned cycle at the block's position, spelled out: to the retract plane at rapid, down
/// to the depth at the feed (in pecks for `G73`/`G83`, a dwell at the bottom for `G82`/`G89`),
/// out at rapid (`G73`, `G81`–`G83`) or at the feed (boring, tapping), then to the initial
/// level or the retract plane.
fn cycle(
    moves: &mut Vec<Move>,
    st: &mut State,
    axes: [Option<f64>; 3],
    get: &dyn Fn(char) -> Option<f64>,
    dwell: Option<f64>,
) {
    let level = *st.cycle_level.get_or_insert(st.pos[2]);
    if let Some(r) = get('R') {
        st.cycle_r = r * st.scale;
    }
    if let Some(z) = axes[2] {
        st.cycle_z = z * st.scale;
    }
    if let Some(q) = get('Q') {
        st.cycle_q = (q * st.scale).abs();
    }
    if let Some(p) = dwell {
        st.cycle_p = p;
    }
    let (r, z) = if st.absolute {
        (st.cycle_r, st.cycle_z)
    } else {
        // incremental: R from the initial level, Z from R
        (level + st.cycle_r, level + st.cycle_r + st.cycle_z)
    };
    if r.is_nan() || z.is_nan() {
        return;
    }
    let mut xy = [st.pos[0], st.pos[1]];
    for k in 0..2 {
        if let Some(v) = axes[k] {
            let v = v * st.scale;
            xy[k] = if st.absolute || xy[k].is_nan() {
                v
            } else {
                xy[k] + v
            };
        }
    }
    let rapid = |moves: &mut Vec<Move>, x: Option<f64>, y: Option<f64>, z: Option<f64>| {
        moves.push(Move::Rapid { x, y, z })
    };
    let feed = st.feed;
    let cut = |moves: &mut Vec<Move>, z: f64| {
        moves.push(Move::Cut {
            x: None,
            y: None,
            z: Some(z),
            feed,
            restate: false,
        })
    };
    rapid(moves, Some(xy[0]), Some(xy[1]), None);
    rapid(moves, None, None, Some(r));
    let m = st.motion;
    if matches!(m, 73 | 83) && st.cycle_q > 0.0 && r > z {
        // pecks: G83 out to the retract plane after each, G73 just back a little
        let mut at = r;
        while at > z + 1e-9 {
            let next = (at - st.cycle_q).max(z);
            cut(moves, next);
            if next > z + 1e-9 {
                if m == 83 {
                    rapid(moves, None, None, Some(r));
                    rapid(moves, None, None, Some(next + 0.1f64.min(r - next)));
                } else {
                    rapid(moves, None, None, Some(next + 0.1f64.min(r - next)));
                }
            }
            at = next;
        }
    } else {
        cut(moves, z);
    }
    if matches!(m, 82 | 89) && st.cycle_p > 0.0 {
        moves.push(Move::Dwell(st.cycle_p));
    }
    let back = if st.initial_back { level.max(r) } else { r };
    if (84..=89).contains(&m) {
        cut(moves, back);
    } else {
        rapid(moves, None, None, Some(back));
    }
    st.pos = [xy[0], xy[1], back];
}

/// The length of an arc from `p` to `q` about `c` (helical when the heights differ).
fn arc_length(p: [f64; 3], q: [f64; 3], c: [f64; 2], ccw: bool) -> f64 {
    let r = (p[0] - c[0]).hypot(p[1] - c[1]);
    let a0 = (p[1] - c[1]).atan2(p[0] - c[0]);
    let mut sweep = (q[1] - c[1]).atan2(q[0] - c[0]) - a0;
    if ccw && sweep <= 0.0 {
        sweep += 2.0 * PI;
    } else if !ccw && sweep >= 0.0 {
        sweep -= 2.0 * PI;
    }
    (r * sweep).hypot(q[2] - p[2])
}

/// Whether `t` (on the circle) lies on the arc from `p` to `q` about `c`.
fn on_arc(p: [f64; 3], q: [f64; 2], c: [f64; 2], ccw: bool, t: [f64; 2]) -> bool {
    let ang = |x: [f64; 2]| (x[1] - c[1]).atan2(x[0] - c[0]);
    let norm = |a: f64| a.rem_euclid(2.0 * PI);
    let (a0, a1, at) = (ang([p[0], p[1]]), ang(q), ang(t));
    let (sweep, off) = if ccw {
        (norm(a1 - a0), norm(at - a0))
    } else {
        (norm(a0 - a1), norm(a0 - at))
    };
    let sweep = if sweep == 0.0 { 2.0 * PI } else { sweep };
    off <= sweep
}

/// The tool's path: a point every so often along the moves (arcs sampled finely).
fn trace(p: &Program) -> Vec<[f64; 3]> {
    let mut pos = [0.0; 3];
    let mut out = Vec::new();
    for m in &p.moves {
        match *m {
            Move::Rapid { x, y, z } | Move::Cut { x, y, z, .. } => {
                pos = [
                    x.unwrap_or(pos[0]),
                    y.unwrap_or(pos[1]),
                    z.unwrap_or(pos[2]),
                ];
                out.push(pos);
            }
            Move::Arc {
                x,
                y,
                z,
                cx,
                cy,
                ccw,
                ..
            } => {
                let r = (pos[0] - cx).hypot(pos[1] - cy);
                let a0 = (pos[1] - cy).atan2(pos[0] - cx);
                let mut sweep = (y - cy).atan2(x - cx) - a0;
                if ccw && sweep <= 0.0 {
                    sweep += 2.0 * PI;
                }
                if !ccw && sweep >= 0.0 {
                    sweep -= 2.0 * PI;
                }
                for k in 1..=64 {
                    let t = k as f64 / 64.0;
                    let a = a0 + sweep * t;
                    out.push([
                        cx + r * a.cos(),
                        cy + r * a.sin(),
                        pos[2] + (z - pos[2]) * t,
                    ]);
                }
                pos = [x, y, z];
            }
            Move::Drill {
                x,
                y,
                bottom,
                retract,
                ..
            } => {
                let level = pos[2];
                out.push([x, y, level]);
                out.push([x, y, retract]);
                out.push([x, y, bottom]);
                out.push([x, y, level]);
                pos = [x, y, level];
            }
            Move::Probe { set_z, .. } => pos[2] = set_z,
            _ => {}
        }
    }
    out
}

/// The largest distance from a point of `a` to the polyline `b`.
fn away(a: &[[f64; 3]], b: &[[f64; 3]]) -> f64 {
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
                    (o[0] * o[0] + o[1] * o[1] + o[2] * o[2]).sqrt()
                })
                .fold(f64::MAX, f64::min)
        })
        .fold(0.0, f64::max)
}

/// How far the tool goes astray where `text`, read back, is followed in place of `prog`: the
/// farthest any point of one path is from the other.
pub fn astray(prog: &Program, text: &str) -> f64 {
    let (was, back) = (trace(prog), trace(&read(text, 1e-3).0));
    if back.len() < 2 || was.len() < 2 {
        return f64::INFINITY;
    }
    away(&was, &back).max(away(&back, &was))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::post::{write, Dialect, Post};

    /// Nurbix's programs of several kinds.
    fn programs() -> Vec<(&'static str, Program)> {
        use crate::cut2d::{plan, program as cut_program, Cut2dParams, Machine};
        let block = crate::shapes::cuboid(40.0, 30.0, 10.0);
        let rough = crate::cam::rough(&block, &crate::cam::CamParams::default()).unwrap();
        let rough = crate::cam::program(&rough, &crate::cam::CamParams::default(), "rough");
        let plate = vec![
            vec![[0.0, 0.0], [60.0, 0.0], [60.0, 40.0], [0.0, 40.0]],
            (0..72)
                .map(|k| {
                    let t = 2.0 * PI * k as f64 / 72.0;
                    [20.0 + 8.0 * t.cos(), 20.0 + 8.0 * t.sin()]
                })
                .collect(),
        ];
        let rp = Cut2dParams {
            top: 6.0,
            ..Cut2dParams::new(Machine::Router)
        };
        let router = cut_program(&plan(&plate, &rp).unwrap(), &rp, "router");
        let pp = Cut2dParams::new(Machine::Plasma);
        let plasma = cut_program(&plan(&plate, &pp).unwrap(), &pp, "plasma");
        let holes = vec![
            crate::drill::Hole {
                x: 10.0,
                y: 10.0,
                top: 10.0,
                bottom: 0.0,
                diameter: 5.0,
                through: true,
            },
            crate::drill::Hole {
                x: 30.0,
                y: 15.0,
                top: 10.0,
                bottom: 4.0,
                diameter: 5.0,
                through: false,
            },
        ];
        let dp = crate::drill::DrillParams {
            cycle: crate::drill::CycleKind::Peck,
            ..Default::default()
        };
        let drill = crate::drill::program(&holes, 10.0, &dp, "drill").unwrap();
        vec![
            ("rough", rough),
            ("router", router),
            ("plasma", plasma),
            ("drill", drill),
        ]
    }

    #[test]
    fn nurbixs_programs_read_back_as_they_were_written_in_every_dialect() {
        for (name, prog) in programs() {
            let orig = trace(&prog);
            for d in Dialect::ALL {
                for arcs in [0.0, 0.01] {
                    let post = Post {
                        dialect: d,
                        arc_tolerance: arcs,
                        ..Post::default()
                    };
                    let text = write(&prog, &post);
                    let (back, rep) = read(&text, 1e-3);
                    let path = trace(&back);
                    // the same path both ways, to the arcs' tolerance and the digits written
                    let coarse =
                        d.fanuc_like() || matches!(d, Dialect::Sinumerik | Dialect::Heidenhain);
                    let slack = arcs + if coarse { 2e-3 } else { 2e-4 };
                    let (a, b) = (away(&path, &orig), away(&orig, &path));
                    assert!(
                        a <= slack && b <= slack,
                        "{name} {d:?} arcs {arcs}: {a} {b}"
                    );
                    // nothing it wrote was not understood
                    let odd: Vec<&String> = rep
                        .warnings
                        .keys()
                        .filter(|w| !w.contains("machine coordinates") && !w.starts_with("G92"))
                        .collect();
                    assert!(odd.is_empty(), "{name} {d:?}: {odd:?}");
                }
            }
        }
    }

    #[test]
    fn arcs_by_radius_inches_increments_and_other_planes_are_read() {
        // a quarter by R anticlockwise, three quarters by negative R, in inches, then
        // incremental lines, then a half circle in the X Z plane
        let text = "\
            %\n\
            O0001 (TEST)\n\
            G20 G90 G17\n\
            G0 X1 Y0 Z0\n\
            G3 X0 Y1 R1 F10\n\
            G3 X1 Y0 R-1\n\
            G21 G91\n\
            G1 X10 Y0\n\
            G1 X0 Y5\n\
            G90 G18\n\
            G2 X55.4 Z0 I10 K0\n\
            M30\n%\n";
        let (p, rep) = read(text, 1e-3);
        assert!(rep.inch);
        assert_eq!(p.notes, vec!["TEST".to_string()]);
        let path = trace(&p);
        // every point of the first two arcs on the circle of 25.4 about the origin
        let arc_pts = &path[1..129];
        for q in arc_pts {
            assert!((q[0].hypot(q[1]) - 25.4).abs() < 1e-6, "{q:?}");
        }
        // the three quarters anticlockwise by -R pass through (0, -25.4)
        assert!(arc_pts
            .iter()
            .any(|q| (q[1] + 25.4).abs() < 0.1 && q[0].abs() < 1.0));
        // incremental: 10 along x then 5 along y from (25.4, 0)
        assert!(path
            .iter()
            .any(|q| (q[0] - 35.4).abs() < 1e-9 && (q[1] - 5.0).abs() < 1e-9));
        // the X Z half circle about (45.4, 5, 0) radius 10: through its top (45.4, 5, ±10)
        let last = &path[path.len() - 1];
        assert!((last[0] - 55.4).abs() < 1e-9, "{last:?}");
        assert!(path
            .iter()
            .any(|q| (q[2].abs() - 10.0).abs() < 0.01 && (q[0] - 45.4).abs() < 0.1));
    }

    #[test]
    fn canned_cycles_are_spelled_out_and_odd_words_reported() {
        let text = "G90 G0 Z20\nG98 G83 X5 Y5 Z-10 R2 Q4 F100\nX15\nG80\nG41 D1 G1 X0 Y0\nG7 X1\n";
        let (p, rep) = read(text, 1e-3);
        let path = trace(&p);
        // both holes reach -10 and the tool ends back at the initial level 20
        for x in [5.0, 15.0] {
            assert!(path.iter().any(|q| q[0] == x && (q[2] + 10.0).abs() < 1e-9));
        }
        let pecks = p
            .moves
            .iter()
            .filter(|m| {
                matches!(
                    m,
                    Move::Cut {
                        z: Some(_),
                        x: None,
                        ..
                    }
                )
            })
            .count();
        // 2 → -2 → -6 → -10: three pecks a hole
        assert_eq!(pecks, 6);
        assert!(path.iter().any(|q| q[0] == 15.0 && q[2] == 20.0));
        assert!(rep.warnings.keys().any(|w| w.starts_with("G41")), "{rep:?}");
        assert!(rep.warnings.keys().any(|w| w.starts_with("G7 ")), "{rep:?}");
    }

    #[test]
    fn dwells_are_seconds_but_fanucs_integers_milliseconds() {
        let dwell = |text: &str| {
            read(text, 1e-3)
                .0
                .moves
                .iter()
                .find_map(|m| match m {
                    Move::Dwell(s) => Some(*s),
                    _ => None,
                })
                .unwrap()
        };
        assert_eq!(dwell("G0 Z5\nG82 X0 Y0 Z-5 R1 P0.5 F100\n"), 0.5);
        assert_eq!(dwell("G4 P2\n"), 2.0);
        assert_eq!(
            dwell("%\nO0001\nG0 Z5.\nG82 X0. Y0. Z-5. R1. P500 F100.\n"),
            0.5
        );
        assert_eq!(dwell("%\nO00001\nG04 P1.5\n"), 1.5);
        assert_eq!(dwell("%\nO0001\nG04 X0.25\n"), 0.25);
    }
}
