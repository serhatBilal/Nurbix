//! What a wire erosion machine is told ([`crate::wire`]), by the texts of its control.

use crate::control::{Part, Style, Value, W};
use crate::offset2d::P2;
use crate::post::{Frame, Out, Post};
use crate::wire::{Cut, How, Pass, Step};
use std::sync::Arc;

/// Why `style` cannot cut it, if it cannot: the text it would need.
pub fn lacks(style: &Style, cuts: &[Cut], how: &How) -> Option<Part> {
    let leans = cuts.iter().any(|c| c.lean > 1e-9);
    let any = |f: fn(&Step) -> bool| cuts.iter().flat_map(|c| &c.steps).any(f);
    let need = [
        (true, Part::Thread),
        (true, Part::CutWire),
        (true, Part::WireStart),
        (any(|s| matches!(s, Step::Side(_))), Part::WireRight),
        (leans && how.angle, Part::TaperLeft),
        (leans && !how.angle, Part::WireLean),
    ];
    need.into_iter()
        .find(|(asked, p)| *asked && style.empty(*p))
        .map(|n| n.1)
}

/// A program that shows what `style` does, for the text of `p` above all: a round hole and an
/// opening whose walls lean where the control can do that, two passes each. Its lines, and which
/// of them that text wrote.
pub fn sample(style: &Arc<Style>, p: Part, post: &Post) -> Result<(String, Vec<bool>), String> {
    use crate::wire::{cut, Outline, Seg, Wall};
    let angle = !style.empty(Part::TaperLeft)
        && (style.empty(Part::WireLean)
            || matches!(p, Part::TaperLeft | Part::TaperRight | Part::TaperOff));
    // (straight cuts are written by themselves where nothing leans)
    let leans = angle || !style.empty(Part::WireLean) && p != Part::WireLine;
    let pass = |k: u32, off: f64| Pass {
        off,
        data: k,
        register: k,
        feed: 4.0,
    };
    let how = How {
        z: [0.0, 20.0],
        table: 0.0,
        passes: vec![pass(1, 0.19), pass(2, 0.145)],
        over: 0.2,
        control: !style.empty(Part::WireRight),
        angle,
        tol: 0.002,
    };
    let more = match leans {
        true => 20.0 * 2f64.to_radians().tan(),
        false => 0.0,
    };
    let corner = |k: usize, m: f64| {
        let (x, y) = [(-1.0, -1.0), (-1.0, 1.0), (1.0, 1.0), (1.0, -1.0)][k % 4];
        [40.0 + x * (12.0 + m), y * (8.0 + m)]
    };
    let side = |k: usize, m: f64| Seg::Line {
        a: corner(k, m),
        b: corner(k + 1, m),
    };
    let opening = Outline {
        walls: (0..4)
            .map(|k| Wall {
                low: side(k, 0.0),
                high: side(k, more),
            })
            .collect(),
        start: [40.0, 0.0],
        entry: 24.0,
        tab: 4.0,
        title: "opening".into(),
    };
    // (with a key standing into it, so that it is gone round both ways)
    let key = 20f64.to_radians();
    let (x, y) = (8.0 * key.cos(), 8.0 * key.sin());
    let arc =
        |a: [f64; 2], b: [f64; 2], c: [f64; 2], ccw: bool| Wall::upright(Seg::Arc { a, b, c, ccw });
    let hole = Outline {
        walls: vec![
            arc([x, -y], [x, y], [0.0, 0.0], false),
            arc([x, y], [x, -y], [9.0, 0.0], true),
        ],
        start: [0.0, 0.0],
        entry: 20.0,
        tab: 0.0,
        title: "hole with a key".into(),
    };
    let cuts = [cut(&hole, &how)?, cut(&opening, &how)?];
    let notes = ["sample".to_string(), "two openings, two passes".to_string()];
    let by = |control: Option<Arc<Style>>| {
        write(
            &cuts,
            &how,
            &notes,
            &Post {
                control,
                ..post.clone()
            },
        )
    };
    by(Some(style.clone()))?;
    Ok(style.marked(p, &|s| by(s).unwrap_or_default()))
}

/// What is in force.
#[derive(Default)]
struct State {
    at: Option<[P2; 2]>,
    /// A side and a taper to be said with the next move.
    side: Option<Option<bool>>,
    taper: Option<Option<f64>>,
    pass: Option<Pass>,
    /// The motion word in force.
    mode: Option<Part>,
}

struct Writer<'a> {
    o: Out<'a>,
    st: State,
    how: &'a How,
    /// Both outlines are given in every move.
    both: bool,
    leans: bool,
}

/// The program that cuts all of `cuts`.
pub fn write(cuts: &[Cut], how: &How, notes: &[String], post: &Post) -> Result<String, String> {
    let style = post.style();
    if let Some(p) = lacks(&style, cuts, how) {
        return Err(format!(
            "'{}' cannot cut this: its text '{}' is empty",
            style.name,
            p.about().name
        ));
    }
    let leans = cuts.iter().any(|c| c.lean > 1e-9);
    let mut w = Writer {
        o: Out::new(post, style.clone()),
        st: State::default(),
        how,
        both: leans && !how.angle,
        leans,
    };
    let frame = Frame::of(&w.o, notes, post);
    let heights = w.heights();
    let begin = |v: W| match v {
        W::HeightsW => heights.clone(),
        v => how.height(v).or_else(|| frame.word(v)),
    };
    w.o.put(Part::WireBegin, &begin);
    for c in cuts {
        for s in &c.steps {
            w.step(s);
        }
    }
    w.o.put(Part::WireEnd, &|v| frame.word(v));
    Ok(style.lines_end(w.o.text))
}

impl How {
    fn height(&self, w: W) -> Option<Value> {
        let h = self.z[1] - self.z[0];
        Some(Value::Number(match w {
            W::Plane => self.table,
            W::TopW => self.table + h,
            W::Thick => h,
            _ => return None,
        }))
    }
}

impl Writer<'_> {
    /// The text with the heights, where the wire leans anywhere.
    fn heights(&self) -> Option<Value> {
        let text = || self.o.within(Part::WireHeights, &|w| self.how.height(w));
        self.leans.then(text).flatten()
    }

    fn step(&mut self, s: &Step) {
        match s {
            Step::Note(t) => self.o.remark(t),
            Step::Go(p) => {
                let p = *p;
                let heights = self.heights();
                let value = |w: W| match w {
                    W::X => Some(Value::Place(p[0])),
                    W::Y => Some(Value::Place(p[1])),
                    W::HeightsW => heights.clone(),
                    w => self.how.height(w),
                };
                self.o.put(Part::WireStart, &value);
                self.st = State {
                    at: Some([p; 2]),
                    ..State::default()
                };
            }
            Step::Thread => {
                self.o.put(Part::Thread, &|_| None);
            }
            Step::Break => {
                self.o.put(Part::CutWire, &|_| None);
            }
            Step::Data { pass, first } => {
                let p = if *first {
                    Part::FirstPass
                } else {
                    Part::NextPass
                };
                self.o.put(p, &|w| pass_word(w, pass));
                self.st.pass = Some(*pass);
                self.st.mode = None;
            }
            Step::Side(s) => self.st.side = Some(*s),
            Step::Taper(t) => self.st.taper = Some(*t),
            Step::Line { low, high } => {
                let p = if self.both {
                    Part::WireLean
                } else {
                    Part::WireLine
                };
                self.go(p, *low, *high, None);
            }
            Step::Arc { low, high, c, ccw } => {
                let p = if *ccw { Part::WireCcw } else { Part::WireCw };
                self.go(p, *low, *high, Some(*c));
            }
            Step::Stop(t) => {
                self.o.remark(t);
                self.o.put(Part::Stop, &|_| None);
                self.st.mode = None;
            }
        }
    }

    /// A move, with the side of the wire and its taper where they change.
    fn go(&mut self, p: Part, low: P2, high: P2, c: Option<P2>) {
        let style: Arc<Style> = self.o.style.clone();
        let pass = self.st.pass;
        let side = self.st.side.take().map(|s| {
            let own = match (self.both, s) {
                (true, Some(true)) => Part::LeanLeft,
                (true, Some(false)) => Part::LeanRight,
                _ => Part::WireOn,
            };
            match s {
                _ if self.both && s.is_some() && !style.empty(own) => own,
                Some(true) => Part::WireLeft,
                Some(false) => Part::WireRight,
                None => Part::WireOn,
            }
        });
        let taper = self.st.taper.take().map(|t| match t {
            Some(a) if a > 0.0 => (Part::TaperLeft, a),
            Some(a) => (Part::TaperRight, -a),
            None => (Part::TaperOff, 0.0),
        });
        let word = |w: W| pass.as_ref().and_then(|p| pass_word(w, p));
        let angle = |w: W| match (w, taper) {
            (W::Angle, Some((_, a))) => Some(Value::Number(a)),
            _ => None,
        };
        let mut side = side.and_then(|p| self.o.within(p, &word));
        let mut taper = taper.and_then(|t| self.o.within(t.0, &angle));
        // (on lines of their own where a move has no word for them)
        for (v, w) in [(&mut taper, W::TaperW), (&mut side, W::SideW)] {
            if !style.has(p, w) {
                if let Some(Value::Text(t)) = v.take() {
                    self.o.put_lines(&[t]);
                }
            }
        }
        let before = self.st.at.unwrap_or([[f64::NAN; 2]; 2]);
        let said = |v: f64| style.number(v);
        let moved = |k: usize| said(before[0][k]) != said(low[k]);
        // (what the numbers said so far come to, so that nothing adds up)
        let d = |at: [P2; 2], k: usize| {
            let r = 10f64.powi(style.places() as i32);
            ((at[1][k] * r).round() - (at[0][k] * r).round()) / r
        };
        let now = [low, high];
        let uv = [0, 1].map(|k| d(now, k) - d(before, k));
        let same = !moved(0) && !moved(1) && uv.iter().all(|v| said(*v) == said(0.0));
        if same && c.is_none() && side.is_none() && taper.is_none() {
            return;
        }
        let value = |w: W| match w {
            W::SideW => side.clone(),
            W::TaperW => taper.clone(),
            W::Xw => (moved(0) || style.repeat).then_some(Value::Axis('X', low[0])),
            W::Yw => (moved(1) || style.repeat).then_some(Value::Axis('Y', low[1])),
            W::X => Some(Value::Place(low[0])),
            W::Y => Some(Value::Place(low[1])),
            W::Uw => Some(Value::Axis('U', uv[0])),
            W::Vw => Some(Value::Axis('V', uv[1])),
            W::U => Some(Value::Place(d(now, 0))),
            W::V => Some(Value::Place(d(now, 1))),
            W::Iw => c.map(|c| Value::Axis('I', c[0] - before[0][0])),
            W::Jw => c.map(|c| Value::Axis('J', c[1] - before[0][1])),
            W::Cx => c.map(|c| Value::Place(c[0])),
            W::Cy => c.map(|c| Value::Place(c[1])),
            W::Feed => pass.map(|p| Value::Number(p.feed)),
            _ => word(w),
        };
        let mode = style.repeat || self.st.mode != Some(p);
        self.o.put_move(p, mode, &value);
        self.st.mode = Some(p);
        self.st.at = Some(now);
    }
}

fn pass_word(w: W, p: &Pass) -> Option<Value> {
    Some(match w {
        W::Data => Value::Count(p.data),
        W::Register => Value::Count(p.register),
        W::Distance => Value::Number(p.off),
        W::Feed => Value::Number(p.feed),
        _ => return None,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::post::Dialect;
    use crate::wire::tests::{funnel, how, line};
    use crate::wire::{cut, Outline, Seg, Wall};

    fn post(d: Dialect) -> Post {
        Post {
            dialect: d,
            ..Post::default()
        }
    }

    /// The die of Sodick's manual (in mm): half an inch square, its corners rounded, half a
    /// degree wider above.
    fn die(lean: f64) -> Vec<Wall> {
        let (a, r) = (12.5, 2.5);
        let more = 20.0 * lean.to_radians().tan();
        let m = a - r;
        let p = |x: f64, y: f64, by: f64, across: bool| match across {
            true => [x * m, y * (a + by)],
            false => [x * (a + by), y * m],
        };
        let side = |x0: f64, y0: f64, x1: f64, y1: f64, across: bool| Wall {
            low: line(p(x0, y0, 0.0, across), p(x1, y1, 0.0, across)),
            high: line(p(x0, y0, more, across), p(x1, y1, more, across)),
        };
        let round = |x: f64, y: f64, across: bool| {
            let at = |by: f64| Seg::Arc {
                a: p(x, y, by, across),
                b: p(x, y, by, !across),
                c: [x * m, y * m],
                ccw: false,
            };
            Wall {
                low: at(0.0),
                high: at(more),
            }
        };
        vec![
            side(-1.0, 1.0, 1.0, 1.0, true),
            round(1.0, 1.0, true),
            side(1.0, 1.0, 1.0, -1.0, false),
            round(1.0, -1.0, false),
            side(1.0, -1.0, -1.0, -1.0, true),
            round(-1.0, -1.0, true),
            side(-1.0, -1.0, -1.0, 1.0, false),
            round(-1.0, 1.0, false),
        ]
    }

    fn outline(walls: Vec<Wall>, entry: f64, tab: f64) -> Outline {
        Outline {
            walls,
            start: [0.0, 0.0],
            entry,
            tab,
            title: "Die".into(),
        }
    }

    #[test]
    fn a_die_as_sodick_s_manual_programs_it() {
        let how = How {
            angle: true,
            over: 0.01,
            ..how(&[0.2, 0.15])
        };
        let c = cut(&outline(die(0.5), 10.0, 5.0), &how).unwrap();
        let text = write(&[c], &how, &["Die".into()], &post(Dialect::Sodick)).unwrap();
        // (the upper end lies to the left of a clockwise way where the die is wider above)
        let begin = "(DIE)
TP0.
TN20.
G54 G90
(DIE)
G00 X0. Y0.
G92 X0. Y0.
G29
T91
T84
T94
C001
G42 H001 G51 A0.5 G01 Y12.5
X10.
G02 X12.5 Y10. I0. J-2.5
G01 Y-10.
G02 X10. Y-12.5 I-2.5 J0.
G01 X-10.
G02 X-12.5 Y-10. I0. J2.5
G01 Y10.
G02 X-10. Y12.5 I2.5 J0.
G01 X-5.
G40 G50 Y11.8
T85
C002
G41 H002 G52 A0.5 G01 Y12.5
X-10.
";
        assert!(text.contains("G40 G50"), "{text}");
        assert!(text.starts_with(begin), "{text}");
        assert!(text.contains("\nM00\n") && text.ends_with("T90\nT85\nM02\n"));
    }

    #[test]
    fn both_outlines_are_given_by_four_axes() {
        let how = how(&[0.2]);
        let more = 20.0 * 3f64.to_radians().tan();
        let c = cut(&outline(funnel(15.0, 10.0, more, true), 25.0, 0.0), &how).unwrap();
        let text = write(
            std::slice::from_ref(&c),
            &how,
            &["Die".into()],
            &post(Dialect::Accutex),
        )
        .unwrap();
        for l in ["G92 X0. Y0. J0. I20.", "M15 P11", "M20", "M78", "E001"] {
            assert!(text.lines().any(|x| x == l), "{l}: {text}");
        }
        // every move says both, and what the upper end goes beyond the lower adds up to where
        // it is
        let (mut at, mut uv, mut n) = ([0.0; 2], [0.0; 2], 0);
        let mut seen = Vec::new();
        for l in text
            .lines()
            .filter(|l| l.contains(" U") && !l.starts_with('('))
        {
            let of = |c: char| {
                let w = l.split(' ').find(|w| w.starts_with(c))?;
                w[1..].parse::<f64>().ok()
            };
            at = [of('X').unwrap_or(at[0]), of('Y').unwrap_or(at[1])];
            let (u, v) = (of('U').unwrap(), of('V').unwrap());
            uv = [uv[0] + u, uv[1] + v];
            seen.push([at[0], at[1], at[0] + uv[0], at[1] + uv[1]]);
            n += 1;
        }
        assert!(n >= 7, "{text}");
        for p in [[15.0, 10.0], [15.0, -10.0], [-15.0, -10.0], [-15.0, 10.0]] {
            let up = p.map(|v: f64| v + more * v.signum());
            let near = |s: &[f64; 4]| {
                let d = [s[0] - p[0], s[1] - p[1], s[2] - up[0], s[3] - up[1]];
                d.iter().all(|v| v.abs() < 2e-4)
            };
            assert!(seen.iter().any(near), "{p:?} {seen:?}");
        }
        let end = seen.last().unwrap();
        assert!(end.iter().all(|v| v.abs() < 1e-9), "{end:?}");
        assert!(text.contains("G42 H01 G01 ") && text.contains("G40 "));
        // a control that knows no such moves is not given any
        for d in [Dialect::Robocut, Dialect::Sodick] {
            let e = write(std::slice::from_ref(&c), &how, &[], &post(d)).unwrap_err();
            assert!(e.contains("Cut along both outlines"), "{e}");
        }
    }

    #[test]
    fn a_robocut_cuts_a_hole_as_its_users_do() {
        let how = How {
            over: 0.0,
            ..how(&[0.2, 0.15])
        };
        let hole = vec![Wall::upright(Seg::Arc {
            a: [12.7, 0.0],
            b: [12.7, 0.0],
            c: [0.0, 0.0],
            ccw: false,
        })];
        let c = cut(&outline(hole, 0.0, 0.0), &how).unwrap();
        let text = write(&[c], &how, &["Hole".into()], &post(Dialect::Robocut)).unwrap();
        for l in [
            "%",
            "O0001 (HOLE)",
            "G21 G90",
            "M60",
            "M37",
            "S1 D1",
            "M00",
            "M38",
            "S2 D2",
            "M50",
            "M30",
        ] {
            assert!(text.lines().any(|x| x == l), "{l}: {text}");
        }
        assert!(text.contains("\nG42 G01 X"), "{text}");
        assert!(text.contains("\nG40 G01 X0. Y0.\n"), "{text}");
        assert!(!text.contains("G51") && !text.contains(" J0. I20."));
    }

    #[test]
    fn the_sample_shows_every_text_there_is() {
        use crate::control::{standard, Kind};
        for d in Dialect::WIRE {
            let style = crate::control::Style::standard(d);
            let all = [
                Part::WireBegin,
                Part::WireStart,
                Part::Thread,
                Part::CutWire,
                Part::FirstPass,
                Part::NextPass,
                Part::WireLine,
                Part::WireCw,
                Part::WireCcw,
                Part::WireLean,
                Part::TaperLeft,
                Part::TaperRight,
                Part::WireLeft,
                Part::WireRight,
                Part::WireOn,
                Part::WireEnd,
            ];
            for p in all {
                let (text, marks) = sample(&style, p, &post(d)).unwrap();
                // (those of one move stand in its line)
                if matches!(p.about().kind, Kind::Lines(_) | Kind::Move(_))
                    && !standard(d, p).is_empty()
                {
                    assert!(marks.contains(&true), "{d:?} {p:?}\n{text}");
                }
            }
        }
    }

    #[test]
    fn a_control_of_one_s_own_is_read_and_judged() {
        use crate::control::{Control, Part};
        let mut c = Control::new("Old wire", Dialect::Sodick);
        c.set(Part::FirstPass, "C{data:4}");
        let same = Control::read(&c.write()).unwrap();
        assert_eq!(c, same);
        assert!(c.style().is_ok());
        for (p, t, said) in [
            (Part::FirstPass, "M80", "{data}"),
            (Part::WireLine, "G01 {x}", "{y}"),
            (Part::WireRight, "", "the other one"),
            (Part::TaperRight, "G52", "{angle}"),
            (Part::WireLean, "G01 {x} {y}", "{u} / {U}"),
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
