//! SVG in: the shapes and paths of a drawing as a sketch (File ▸ Import… with an `.svg`, or one
//! dropped on a sketch), a logo or an outline from a drawing program for one.
//!
//! Lines, circles, ellipses and circular arcs come as what they are; four Bézier curves drawn
//! round a circle, as drawing programs write one, come as that circle. Other Bézier curves
//! become sketch splines through points of the exact curve. Groups, `use` and symbols, nested
//! drawings and transforms are followed; what is hidden is left out, and texts and pictures
//! are counted as not read. The page's lower left corner is the sketch's origin.
//!
//! Lengths are millimetres where the file gives its width in a real unit; else a pixel is
//! 1/96 of an inch, as SVG has it, and the sketch is told to have no size of its own.

use crate::dxfin::{axes, build, transform, Aff, DxfSketch, Ent};
use nurbix_mesh::xml::{self, Event};
use std::collections::{BTreeMap, HashMap};
use std::f64::consts::{PI, TAU};

type P2 = [f64; 2];

/// An element with what it holds.
struct Node {
    name: String,
    attrs: Vec<(String, String)>,
    kids: Vec<Node>,
}

impl Node {
    /// An attribute, or the property of that name in `style`, which comes first.
    fn get(&self, key: &str) -> Option<&str> {
        let own = |k: &str| {
            let found = self.attrs.iter().find(|(n, _)| n == k);
            found.map(|(_, v)| v.trim())
        };
        let styled = own("style").and_then(|s| {
            s.split(';').find_map(|p| {
                let (k, v) = p.split_once(':')?;
                (k.trim() == key).then(|| v.trim())
            })
        });
        styled.or_else(|| own(key))
    }

    fn len(&self, key: &str, of: f64) -> Option<f64> {
        self.get(key).and_then(|v| length(v, of)).map(|l| l.0)
    }
}

/// How deep elements and `use`s may lie in one another.
const DEEPEST: usize = 100;
/// The most entities taken.
const MOST: usize = 500_000;

/// The drawing as a tree; what is not closed is closed at the end.
fn tree(text: &str) -> Result<Node, String> {
    let mut open: Vec<Node> = vec![Node {
        name: String::new(),
        attrs: Vec::new(),
        kids: Vec::new(),
    }];
    let shut = |open: &mut Vec<Node>| {
        if let Some(n) = open.pop() {
            if let Some(over) = open.last_mut() {
                over.kids.push(n);
            }
        }
    };
    for e in xml::events(text).map_err(|e| e.to_string())? {
        match e {
            Event::Start { name, attrs, empty } => {
                if open.len() > DEEPEST {
                    return Err("groups inside groups too deep".into());
                }
                open.push(Node {
                    name,
                    attrs,
                    kids: Vec::new(),
                });
                if empty {
                    shut(&mut open);
                }
            }
            Event::End(name) => {
                if let Some(k) = open.iter().rposition(|n| n.name == name).filter(|k| *k > 0) {
                    while open.len() > k {
                        shut(&mut open);
                    }
                }
            }
        }
    }
    while open.len() > 1 {
        shut(&mut open);
    }
    let top = open.pop().ok_or("this is no SVG drawing")?;
    top.kids
        .into_iter()
        .find(|n| n.name == "svg")
        .ok_or_else(|| "this is no SVG drawing".into())
}

/// A length in pixels (a share is one of `of`), and whether its unit is a real one.
fn length(s: &str, of: f64) -> Option<(f64, bool)> {
    let s = s.trim();
    let mut r = Reader::new(s);
    let v = r.number()?;
    let unit = s[r.i..].trim();
    Some(match unit {
        "" | "px" => (v, false),
        "mm" => (v * 96.0 / 25.4, true),
        "cm" => (v * 960.0 / 25.4, true),
        "in" => (v * 96.0, true),
        "pt" => (v * 96.0 / 72.0, true),
        "pc" => (v * 16.0, true),
        "Q" => (v * 24.0 / 25.4, true),
        "em" | "rem" => (v * 16.0, false),
        "ex" => (v * 8.0, false),
        "%" => (v * of / 100.0, false),
        _ => return None,
    })
}

/// Numbers out of a list as SVG writes them: `10-5`, `.5.5` and `1e-3,2` hold two each.
struct Reader<'a> {
    s: &'a [u8],
    i: usize,
}

impl<'a> Reader<'a> {
    fn new(s: &'a str) -> Reader<'a> {
        Reader {
            s: s.as_bytes(),
            i: 0,
        }
    }

    fn skip(&mut self) {
        while self
            .s
            .get(self.i)
            .is_some_and(|c| c.is_ascii_whitespace() || *c == b',')
        {
            self.i += 1;
        }
    }

    fn number(&mut self) -> Option<f64> {
        self.skip();
        let start = self.i;
        let mut j = self.i;
        let at = |j: usize| self.s.get(j).copied().unwrap_or(0);
        if matches!(at(j), b'+' | b'-') {
            j += 1;
        }
        let digits = |mut j: usize| {
            let from = j;
            while at(j).is_ascii_digit() {
                j += 1;
            }
            (j, j - from)
        };
        let (k, whole) = digits(j);
        j = k;
        let mut some = whole;
        if at(j) == b'.' {
            let (k, part) = digits(j + 1);
            (j, some) = (k, some + part);
        }
        if some == 0 {
            return None;
        }
        if matches!(at(j), b'e' | b'E') {
            let sign = usize::from(matches!(at(j + 1), b'+' | b'-'));
            let (k, n) = digits(j + 1 + sign);
            // (`em` after a number is a unit)
            if n > 0 {
                j = k;
            }
        }
        let v = std::str::from_utf8(&self.s[start..j]).ok()?.parse().ok()?;
        self.i = j;
        f64::is_finite(v).then_some(v)
    }

    /// A flag of an arc: one digit, which may stand against the next number.
    fn flag(&mut self) -> Option<bool> {
        self.skip();
        let c = *self.s.get(self.i)?;
        matches!(c, b'0' | b'1').then(|| {
            self.i += 1;
            c == b'1'
        })
    }

    fn point(&mut self) -> Option<P2> {
        Some([self.number()?, self.number()?])
    }

    fn all(mut self) -> Vec<f64> {
        std::iter::from_fn(|| self.number()).collect()
    }
}

/// `a` after `b`.
fn after(a: &Aff, b: &Aff) -> Aff {
    b.then(a)
}

/// A `transform` attribute; what cannot be read is left out.
fn moved(text: &str) -> Aff {
    let mut all = Aff::ID;
    for part in text.split(')') {
        let Some((name, args)) = part.split_once('(') else {
            continue;
        };
        let name = name.trim_matches(|c: char| c == ',' || c.is_whitespace());
        let args = args.replace("px", " ").replace("deg", " ");
        let v = Reader::new(&args).all();
        let get = |k: usize| v.get(k).copied();
        let m = match (name, v.len()) {
            ("matrix", 6) => Aff {
                m: [[v[0], v[2]], [v[1], v[3]]],
                t: [v[4], v[5]],
            },
            ("translate", 1 | 2) => Aff {
                t: [v[0], get(1).unwrap_or(0.0)],
                ..Aff::ID
            },
            ("scale", 1 | 2) => Aff {
                m: [[v[0], 0.0], [0.0, get(1).unwrap_or(v[0])]],
                ..Aff::ID
            },
            ("rotate", 1 | 3) => {
                let (s, c) = v[0].to_radians().sin_cos();
                let (x, y) = (get(1).unwrap_or(0.0), get(2).unwrap_or(0.0));
                Aff {
                    m: [[c, -s], [s, c]],
                    t: [x - c * x + s * y, y - s * x - c * y],
                }
            }
            ("skewX", 1) => Aff {
                m: [[1.0, v[0].to_radians().tan()], [0.0, 1.0]],
                ..Aff::ID
            },
            ("skewY", 1) => Aff {
                m: [[1.0, 0.0], [v[0].to_radians().tan(), 1.0]],
                ..Aff::ID
            },
            _ => continue,
        };
        all = after(&all, &m);
    }
    all
}

/// From a `viewBox` into the space `w` × `h` it is shown in, as `preserveAspectRatio` has it.
fn boxed(view: [f64; 4], (w, h): (f64, f64), how: &str) -> Aff {
    let (mut sx, mut sy) = (w / view[2], h / view[3]);
    let mut t = [0.0; 2];
    if !how.starts_with("none") {
        let s = if how.contains("slice") {
            sx.max(sy)
        } else {
            sx.min(sy)
        };
        (sx, sy) = (s, s);
        let share = |lo: &str, hi: &str| match () {
            _ if how.contains(lo) => 0.0,
            _ if how.contains(hi) => 1.0,
            _ => 0.5,
        };
        t = [
            (w - view[2] * s) * share("xMin", "xMax"),
            (h - view[3] * s) * share("YMin", "YMax"),
        ];
    }
    Aff {
        m: [[sx, 0.0], [0.0, sy]],
        t: [t[0] - view[0] * sx, t[1] - view[1] * sy],
    }
}

fn view_of(n: &Node) -> Option<[f64; 4]> {
    let v = Reader::new(n.get("viewBox")?).all();
    let v: [f64; 4] = v.try_into().ok()?;
    (v[2] > 0.0 && v[3] > 0.0).then_some(v)
}

/// A piece of a path.
#[derive(Clone, Copy, Debug)]
enum Piece {
    Line(P2, P2),
    Cubic([P2; 4]),
    /// Part of the ellipse a map makes of the unit circle, from one of its angles to another.
    Round(Aff, f64, f64),
}

fn away(a: P2, b: P2) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}

fn on(m: &Aff, a: f64) -> P2 {
    m.at([a.cos(), a.sin()])
}

/// The piece of an `A` command (SVG 1.1, F.6.5), a line where the radii are none.
fn arc_to(p: P2, r: P2, turn: f64, large: bool, sweep: bool, q: P2) -> Option<Piece> {
    if away(p, q) == 0.0 {
        return None;
    }
    let (mut rx, mut ry) = (r[0].abs(), r[1].abs());
    if rx == 0.0 || ry == 0.0 {
        return Some(Piece::Line(p, q));
    }
    let (s, c) = turn.to_radians().sin_cos();
    let half = [(p[0] - q[0]) / 2.0, (p[1] - q[1]) / 2.0];
    let u = [c * half[0] + s * half[1], c * half[1] - s * half[0]];
    let over = (u[0] / rx).powi(2) + (u[1] / ry).powi(2);
    if over > 1.0 {
        (rx, ry) = (rx * over.sqrt(), ry * over.sqrt());
    }
    let d = (rx * u[1]).powi(2) + (ry * u[0]).powi(2);
    let k = ((rx * ry).powi(2) / d - 1.0).max(0.0).sqrt();
    let k = if large == sweep { -k } else { k };
    let o = [k * rx * u[1] / ry, -k * ry * u[0] / rx];
    let mid = [(p[0] + q[0]) / 2.0, (p[1] + q[1]) / 2.0];
    let m = Aff {
        m: [[c * rx, -s * ry], [s * rx, c * ry]],
        t: [c * o[0] - s * o[1] + mid[0], s * o[0] + c * o[1] + mid[1]],
    };
    let a0 = ((u[1] - o[1]) / ry).atan2((u[0] - o[0]) / rx);
    let a1 = ((-u[1] - o[1]) / ry).atan2((-u[0] - o[0]) / rx);
    let mut way = (a1 - a0).rem_euclid(TAU);
    if !sweep {
        way -= TAU;
    }
    Some(Piece::Round(m, a0, a0 + way))
}

/// The runs of a path, each unbroken; what follows a mistake in it is left out, as SVG says.
fn path(d: &str) -> Vec<Vec<Piece>> {
    let mut out: Vec<Vec<Piece>> = Vec::new();
    let mut run: Vec<Piece> = Vec::new();
    let mut r = Reader::new(d);
    let (mut at, mut start) = ([0.0; 2], [0.0; 2]);
    // the last control point, for S and T
    let mut last: Option<(char, P2)> = None;
    let mut cmd = ' ';
    loop {
        r.skip();
        let Some(c) = r.s.get(r.i).copied() else {
            break;
        };
        let named = c.is_ascii_alphabetic();
        if named {
            cmd = c as char;
            r.i += 1;
        }
        let by = if cmd.is_ascii_lowercase() {
            at
        } else {
            [0.0; 2]
        };
        let add = |p: P2| [p[0] + by[0], p[1] + by[1]];
        let line = |run: &mut Vec<Piece>, at: &mut P2, q: P2| {
            run.push(Piece::Line(*at, q));
            *at = q;
        };
        let mirror = |of: &str, last: Option<(char, P2)>, at: P2| match last {
            Some((k, c)) if of.contains(k) => [2.0 * at[0] - c[0], 2.0 * at[1] - c[1]],
            _ => at,
        };
        let mut then = None;
        let done = (|| -> Option<()> {
            match cmd.to_ascii_uppercase() {
                'Z' if named => {
                    if away(at, start) > 0.0 {
                        run.push(Piece::Line(at, start));
                    }
                    at = start;
                    out.push(std::mem::take(&mut run));
                }
                'M' => {
                    at = add(r.point()?);
                    start = at;
                    out.push(std::mem::take(&mut run));
                    // (more points are lines)
                    cmd = if cmd == 'm' { 'l' } else { 'L' };
                }
                'L' => {
                    let q = add(r.point()?);
                    line(&mut run, &mut at, q);
                }
                'H' => {
                    let q = [r.number()? + by[0], at[1]];
                    line(&mut run, &mut at, q);
                }
                'V' => {
                    let q = [at[0], r.number()? + by[1]];
                    line(&mut run, &mut at, q);
                }
                k @ ('C' | 'S') => {
                    let c = match k {
                        'C' => add(r.point()?),
                        _ => mirror("C", last, at),
                    };
                    let (e, q) = (add(r.point()?), add(r.point()?));
                    run.push(Piece::Cubic([at, c, e, q]));
                    then = Some(('C', e));
                    at = q;
                }
                k @ ('Q' | 'T') => {
                    let c = match k {
                        'Q' => add(r.point()?),
                        _ => mirror("Q", last, at),
                    };
                    let q = add(r.point()?);
                    let third = |a: P2| [(a[0] + 2.0 * c[0]) / 3.0, (a[1] + 2.0 * c[1]) / 3.0];
                    run.push(Piece::Cubic([at, third(at), third(q), q]));
                    then = Some(('Q', c));
                    at = q;
                }
                'A' => {
                    let (rs, turn) = (r.point()?, r.number()?);
                    let (large, sweep) = (r.flag()?, r.flag()?);
                    let q = add(r.point()?);
                    run.extend(arc_to(at, rs, turn, large, sweep, q));
                    at = q;
                }
                _ => return None,
            }
            Some(())
        })();
        last = then;
        if done.is_none() {
            break;
        }
    }
    out.push(run);
    out.retain(|r| !r.is_empty());
    out
}

/// A circular arc: centre, radius, the angle it starts at and how far it turns.
type Turn = (P2, f64, f64, f64);

/// The circle through three points.
fn circle_through(a: P2, b: P2, c: P2) -> Option<(P2, f64)> {
    let (u, v) = ([b[0] - a[0], b[1] - a[1]], [c[0] - a[0], c[1] - a[1]]);
    let d = 2.0 * (u[0] * v[1] - u[1] * v[0]);
    let (uu, vv) = (u[0] * u[0] + u[1] * u[1], v[0] * v[0] + v[1] * v[1]);
    if d.abs() <= 1e-9 * (uu * vv).sqrt() {
        return None;
    }
    let o = [(v[1] * uu - u[1] * vv) / d, (u[0] * vv - v[0] * uu) / d];
    Some(([a[0] + o[0], a[1] + o[1]], o[0].hypot(o[1])))
}

fn bezier(c: &[P2; 4], t: f64) -> P2 {
    let s = 1.0 - t;
    let w = [s * s * s, 3.0 * s * s * t, 3.0 * s * t * t, t * t * t];
    let sum = |k: usize| (0..4).map(|i| w[i] * c[i][k]).sum();
    [sum(0), sum(1)]
}

/// The arc a cubic is drawn for: it leaves the circle by no more than such a drawing does (a
/// quarter circle's by 3 in 10 000 of the radius).
fn drawn_arc(c: &[P2; 4]) -> Option<Turn> {
    let (o, r) = circle_through(c[0], bezier(c, 0.5), c[3])?;
    let ang = |p: P2| (p[1] - o[1]).atan2(p[0] - o[0]);
    let a0 = ang(c[0]);
    let side = |t: f64| (ang(bezier(c, t)) - a0 + PI).rem_euclid(TAU) - PI;
    let turn = 2.0 * side(0.5);
    if turn.abs() < 0.15 || turn.abs() > 1.2 * PI {
        return None;
    }
    let sag = r * (1.0 - (turn / 2.0).cos());
    let tol = (2e-3 * sag).min(5e-4 * r);
    let mut run = 0.0;
    for k in 1..16 {
        let t = k as f64 / 16.0;
        let here = side(t) * turn.signum();
        if (away(bezier(c, t), o) - r).abs() > tol || here <= run {
            return None;
        }
        run = here;
    }
    Some((o, r, a0, turn))
}

/// The pieces of one run, moved by `a`, as entities.
fn drawn(run: &[Piece], a: &Aff, out: &mut Vec<Ent>) {
    enum Now {
        Ent(Ent),
        Turn(Turn),
        /// An ellipse's arc: its map from the unit circle, from, how far.
        Oval(Aff, f64, f64),
    }
    let mut now: Vec<Now> = Vec::new();
    for p in run {
        now.push(match p {
            Piece::Line(p, q) => Now::Ent(Ent::Line(a.at(*p), a.at(*q))),
            Piece::Cubic(c) => {
                let c = c.map(|p| a.at(p));
                let long = away(c[0], c[1]) + away(c[1], c[2]) + away(c[2], c[3]);
                if long - away(c[0], c[3]) <= 1e-9 * long {
                    Now::Ent(Ent::Line(c[0], c[3]))
                } else if let Some(t) = drawn_arc(&c) {
                    Now::Turn(t)
                } else {
                    Now::Ent(Ent::Curve(through(&|t| bezier(&c, t)), false))
                }
            }
            Piece::Round(m, a0, a1) => {
                let m = m.then(a);
                match m.similar_within(1e-9) {
                    Some(r) => {
                        let p = on(&m, *a0);
                        let from = (p[1] - m.t[1]).atan2(p[0] - m.t[0]);
                        Now::Turn((m.t, r, from, (a1 - a0) * m.det().signum()))
                    }
                    None => Now::Oval(m, *a0, a1 - a0),
                }
            }
        });
    }
    // arcs of one circle, one after the other, are one arc or the whole circle
    let mut k = 0;
    while k < now.len() {
        let mut next = k + 1;
        match &now[k] {
            Now::Ent(e) => out.push(e.clone()),
            Now::Turn(first) => {
                let (o, r, _, mut turn) = *first;
                while let Some(Now::Turn((p, q, _, more))) = now.get(next) {
                    let near = 1e-3 * r;
                    let same = away(*p, o) <= near && (q - r).abs() <= near;
                    if !same || more.signum() != turn.signum() || (turn + more).abs() > TAU + 1e-2 {
                        break;
                    }
                    turn += more;
                    next += 1;
                }
                if turn.abs() > TAU - 1e-2 {
                    out.push(Ent::Circle(o, r));
                } else if next == k + 1 {
                    out.push(turned(*first));
                } else {
                    // (each as it is: their ends are the ones drawn)
                    for t in &now[k..next] {
                        if let Now::Turn(t) = t {
                            out.push(turned(*t));
                        }
                    }
                }
            }
            Now::Oval(m, a0, turn) => {
                let mut turn = *turn;
                while let Some(Now::Oval(n, _, more)) = now.get(next) {
                    let size = m.m[0][0].hypot(m.m[1][0]) + m.m[0][1].hypot(m.m[1][1]);
                    let near = |a: f64, b: f64| (a - b).abs() <= 1e-3 * size;
                    let same = (0..2).all(|i| near(m.t[i], n.t[i]))
                        && (0..4).all(|i| near(m.m[i / 2][i % 2], n.m[i / 2][i % 2]));
                    if !same || more.signum() != turn.signum() {
                        break;
                    }
                    turn += more;
                    next += 1;
                }
                if (turn.abs() - TAU).abs() < 1e-2 {
                    let (s1, s2, u) = axes(m.m);
                    out.push(Ent::Ellipse(m.t, [u[0] * s1, u[1] * s1], s2 / s1));
                } else {
                    next = k + 1;
                    let Now::Oval(_, _, turn) = &now[k] else {
                        unreachable!()
                    };
                    let at = |t: f64| on(m, a0 + turn * t);
                    out.push(Ent::Curve(through(&at), false));
                }
            }
        }
        k = next;
    }
}

/// Points of the curve `at` (from 0 to 1), as few as keep the sketch's spline through them
/// within a 20 000th of its length of it.
fn through(at: &dyn Fn(f64) -> P2) -> Vec<P2> {
    use nurbix_nurbs::{fit::interpolate_curve, Vec3};
    let mut points = Vec::new();
    for n in [4, 6, 8, 12, 16, 24, 32, 48] {
        points = (0..=n).map(|k| at(k as f64 / n as f64)).collect();
        let long: f64 = points.windows(2).map(|w| away(w[0], w[1])).sum();
        let through: Vec<Vec3> = points.iter().map(|p| Vec3::new(p[0], p[1], 0.0)).collect();
        let Ok(c) = interpolate_curve(&through, 3) else {
            break;
        };
        // (the spline runs by the chords between its points)
        let mut run = 0.0;
        let mut far: f64 = 0.0;
        for (k, w) in points.windows(2).enumerate() {
            let step = away(w[0], w[1]) / long;
            for part in [0.25, 0.5, 0.75] {
                let q = c.point_at(run + step * part);
                far = far.max(off(
                    at,
                    [q.x, q.y],
                    (k as f64 + part) / n as f64,
                    1.0 / n as f64,
                ));
            }
            run += step;
        }
        if far <= 5e-5 * long {
            break;
        }
    }
    points
}

/// How far `q` lies from the curve `at` round `t`, looked for `reach` to both sides.
fn off(at: &dyn Fn(f64) -> P2, q: P2, t: f64, reach: f64) -> f64 {
    let (mut lo, mut hi) = ((t - reach).max(0.0), (t + reach).min(1.0));
    for _ in 0..24 {
        let (a, b) = (lo + (hi - lo) / 3.0, hi - (hi - lo) / 3.0);
        if away(at(a), q) < away(at(b), q) {
            hi = b;
        } else {
            lo = a;
        }
    }
    away(at(0.5 * (lo + hi)), q)
}

fn turned((o, r, a0, turn): Turn) -> Ent {
    match turn > 0.0 {
        true => Ent::Arc(o, r, a0, a0 + turn),
        false => Ent::Arc(o, r, a0 + turn, a0),
    }
}

/// The outline of a `rect`, its corners round where it has radii.
fn rect(n: &Node, (w, h): (f64, f64)) -> Option<Vec<Piece>> {
    let (x, y) = (n.len("x", w).unwrap_or(0.0), n.len("y", h).unwrap_or(0.0));
    let (a, b) = (n.len("width", w)?, n.len("height", h)?);
    if a <= 0.0 || b <= 0.0 {
        return None;
    }
    let (rx, ry) = (n.len("rx", w), n.len("ry", h));
    let rx = rx.or(ry).unwrap_or(0.0).clamp(0.0, a / 2.0);
    let ry = ry.or(n.len("rx", w)).unwrap_or(0.0).clamp(0.0, b / 2.0);
    let (r, s) = (x + a, y + b);
    if rx == 0.0 || ry == 0.0 {
        let c = [[x, y], [r, y], [r, s], [x, s]];
        return Some((0..4).map(|k| Piece::Line(c[k], c[(k + 1) % 4])).collect());
    }
    let mut out = Vec::new();
    let sides = [
        ([x + rx, y], [r - rx, y], [r - rx, y + ry], -PI / 2.0),
        ([r, y + ry], [r, s - ry], [r - rx, s - ry], 0.0),
        ([r - rx, s], [x + rx, s], [x + rx, s - ry], PI / 2.0),
        ([x, s - ry], [x, y + ry], [x + rx, y + ry], PI),
    ];
    for (p, q, o, from) in sides {
        if away(p, q) > 1e-12 * (a + b) {
            out.push(Piece::Line(p, q));
        }
        let m = Aff {
            m: [[rx, 0.0], [0.0, ry]],
            t: o,
        };
        out.push(Piece::Round(m, from, from + PI / 2.0));
    }
    Some(out)
}

struct Read<'a> {
    by_id: HashMap<&'a str, &'a Node>,
    out: Vec<Ent>,
    /// How many elements were gone through, copies too.
    seen: usize,
    skipped: BTreeMap<String, usize>,
}

fn index<'a>(n: &'a Node, by_id: &mut HashMap<&'a str, &'a Node>) {
    let id = n.attrs.iter().find(|(k, _)| k == "id");
    if let Some((_, id)) = id {
        by_id.entry(id).or_insert(n);
    }
    n.kids.iter().for_each(|k| index(k, by_id));
}

impl<'a> Read<'a> {
    /// What `n` holds, moved by `a`; `size` is that of the space shares are taken of.
    fn kids(&mut self, n: &'a Node, a: &Aff, size: (f64, f64), deep: usize) {
        for k in &n.kids {
            self.node(k, a, size, deep + 1);
        }
    }

    fn node(&mut self, n: &'a Node, a: &Aff, size: (f64, f64), deep: usize) {
        let hidden = n.get("display") == Some("none") || n.get("visibility") == Some("hidden");
        self.seen += 1;
        if hidden || deep > DEEPEST {
            return;
        }
        if self.seen > MOST || self.out.len() > MOST {
            *self.skipped.entry("more".into()).or_default() += 1;
            return;
        }
        let own;
        let a = match n.get("transform") {
            Some(t) => {
                own = after(a, &moved(t));
                &own
            }
            None => a,
        };
        let (w, h) = size;
        let across = ((w * w + h * h) / 2.0).sqrt();
        let x = |k: &str| n.len(k, w).unwrap_or(0.0);
        let y = |k: &str| n.len(k, h).unwrap_or(0.0);
        match n.name.as_str() {
            "g" | "a" => self.kids(n, a, size, deep),
            "switch" => {
                if let Some(k) = n.kids.first() {
                    self.node(k, a, size, deep + 1);
                }
            }
            "svg" => self.space(n, a, size, None, deep),
            "use" => {
                let to = n.get("href").and_then(|h| h.strip_prefix('#'));
                let Some(to) = to.and_then(|id| self.by_id.get(id).copied()) else {
                    return;
                };
                let at = Aff {
                    t: [x("x"), y("y")],
                    ..Aff::ID
                };
                let a = after(a, &at);
                match to.name.as_str() {
                    "symbol" | "svg" => {
                        let asked = (n.len("width", w), n.len("height", h));
                        self.space(to, &a, size, Some(asked), deep);
                    }
                    _ => self.node(to, &a, size, deep + 1),
                }
            }
            "path" => {
                for run in path(n.get("d").unwrap_or("")) {
                    drawn(&run, a, &mut self.out);
                }
            }
            "rect" => {
                if let Some(run) = rect(n, size) {
                    drawn(&run, a, &mut self.out);
                }
            }
            "circle" => {
                let r = n.len("r", across).unwrap_or(0.0);
                if r > 0.0 {
                    let e = Ent::Circle([x("cx"), y("cy")], r);
                    self.out.extend(transform(&e, a));
                }
            }
            "ellipse" => {
                let (rx, ry) = (n.len("rx", w), n.len("ry", h));
                let (rx, ry) = (rx.or(ry).unwrap_or(0.0), ry.or(rx).unwrap_or(0.0));
                if rx > 0.0 && ry > 0.0 {
                    let m = Aff {
                        m: [[rx, 0.0], [0.0, ry]],
                        t: [x("cx"), y("cy")],
                    };
                    let whole = [Piece::Round(m, 0.0, PI), Piece::Round(m, PI, TAU)];
                    drawn(&whole, a, &mut self.out);
                }
            }
            "line" => {
                let (p, q) = ([x("x1"), y("y1")], [x("x2"), y("y2")]);
                self.out.push(Ent::Line(a.at(p), a.at(q)));
            }
            "polyline" | "polygon" => {
                let v = Reader::new(n.get("points").unwrap_or("")).all();
                let p: Vec<P2> = v.chunks_exact(2).map(|c| a.at([c[0], c[1]])).collect();
                let mut lines: Vec<Ent> = p.windows(2).map(|w| Ent::Line(w[0], w[1])).collect();
                if n.name == "polygon" && p.len() > 2 {
                    lines.push(Ent::Line(p[p.len() - 1], p[0]));
                }
                self.out.extend(lines);
            }
            what @ ("text" | "image" | "foreignObject") => {
                *self.skipped.entry(what.to_string()).or_default() += 1;
            }
            // (definitions, styles, titles and the like draw nothing by themselves)
            _ => {}
        }
    }

    /// A drawing or symbol in another, with a space and perhaps a view of its own.
    fn space(
        &mut self,
        n: &'a Node,
        a: &Aff,
        (w, h): (f64, f64),
        asked: Option<(Option<f64>, Option<f64>)>,
        deep: usize,
    ) {
        let (aw, ah) = asked.unwrap_or_default();
        let size = (
            aw.or_else(|| n.len("width", w)).unwrap_or(w),
            ah.or_else(|| n.len("height", h)).unwrap_or(h),
        );
        if size.0 <= 0.0 || size.1 <= 0.0 {
            return;
        }
        let at = Aff {
            t: [n.len("x", w).unwrap_or(0.0), n.len("y", h).unwrap_or(0.0)],
            ..Aff::ID
        };
        let mut a = after(a, &at);
        let mut inside = size;
        if let Some(v) = view_of(n) {
            let how = n.get("preserveAspectRatio").unwrap_or("");
            a = after(&a, &boxed(v, size, how));
            inside = (v[2], v[3]);
        }
        self.kids(n, &a, inside, deep);
    }
}

/// The curves without those that lie where another does (a shape is often drawn twice, once
/// for its colour and once for its outline), within `tol`.
fn once(ents: Vec<Ent>, tol: f64) -> Vec<Ent> {
    let mut seen = std::collections::HashSet::new();
    let on = |v: f64| (v / tol.max(1e-12)).round() as i64;
    let at = |p: P2| [on(p[0]), on(p[1])];
    let round = |c: P2, r: f64, a: f64| at([c[0] + r * a.cos(), c[1] + r * a.sin()]);
    let mut out = Vec::with_capacity(ents.len());
    for e in ents {
        let (mut key, sign) = match &e {
            Ent::Line(a, b) => (vec![at(*a), at(*b)], 0),
            Ent::Circle(c, r) => (vec![at(*c), [on(*r), 0]], 1),
            Ent::Arc(c, r, a0, a1) => (vec![round(*c, *r, *a0), at(*c), round(*c, *r, *a1)], 2),
            Ent::Ellipse(c, m, k) => {
                let long = m[0].hypot(m[1]);
                // (either end of the long axis)
                let m = if (m[0], m[1]) < (0.0, 0.0) {
                    [-m[0], -m[1]]
                } else {
                    *m
                };
                (vec![at(*c), at(m), [on(long * k), 0]], 3)
            }
            Ent::Curve(v, _) => (v.iter().map(|p| at(*p)).collect(), 4),
            Ent::Poly(..) => {
                out.push(e);
                continue;
            }
        };
        // either way along
        if matches!(sign, 0 | 4) && key.first() > key.last() {
            key.reverse();
        }
        if seen.insert((sign, key)) {
            out.push(e);
        }
    }
    out
}

/// The sketch an SVG drawing makes, on the XY plane.
pub fn read_svg(text: &str) -> Result<DxfSketch, String> {
    let top = tree(text.trim_start_matches('\u{feff}'))?;
    let view = view_of(&top);
    let given = |key: &str| top.get(key).filter(|v| !v.ends_with('%'));
    let (w, h) = (
        given("width").and_then(|v| length(v, 0.0)),
        given("height").and_then(|v| length(v, 0.0)),
    );
    let sized = w.is_some_and(|w| w.1) || h.is_some_and(|h| h.1);
    // the page: as given, one side by the other's scale, else as large as the view
    let positive = |l: Option<(f64, bool)>| l.map(|l| l.0).filter(|l| *l > 0.0);
    let (w, h) = match (positive(w), positive(h), view) {
        (Some(w), Some(h), _) => (w, h),
        (Some(w), None, Some(v)) => (w, w * v[3] / v[2]),
        (None, Some(h), Some(v)) => (h * v[2] / v[3], h),
        (w, h, Some(v)) => (w.unwrap_or(v[2]), h.unwrap_or(v[3])),
        (w, h, None) => (w.unwrap_or(300.0), h.unwrap_or(150.0)),
    };
    let mut by_id = HashMap::new();
    index(&top, &mut by_id);
    let mut read = Read {
        by_id,
        out: Vec::new(),
        seen: 0,
        skipped: BTreeMap::new(),
    };
    // (down is down: the page's lower left corner at the origin)
    let page = Aff {
        m: [[1.0, 0.0], [0.0, -1.0]],
        t: [0.0, h],
    };
    let (inside, a) = match view {
        Some(v) => {
            let how = top.get("preserveAspectRatio").unwrap_or("");
            ((v[2], v[3]), after(&page, &boxed(v, (w, h), how)))
        }
        None => ((w, h), page),
    };
    if top.get("display") != Some("none") {
        read.kids(&top, &a, inside, 0);
    }
    let ents = once(read.out, 1e-6 * w.hypot(h));
    let mut made = build(&ents, 25.4 / 96.0, read.skipped);
    made.format = "SVG".into();
    made.sized = sized;
    Ok(made)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sketch::spline_polyline;
    use nurbix_solver::{Circle, EllipseId, Line, SplineId};

    fn read(body: &str) -> DxfSketch {
        let head = r#"<svg xmlns="http://www.w3.org/2000/svg" width="100mm" height="60mm" viewBox="0 0 100 60">"#;
        read_svg(&format!("{head}{body}</svg>")).unwrap()
    }

    fn counts(d: &DxfSketch) -> [usize; 5] {
        [d.lines, d.arcs, d.circles, d.ellipses, d.splines]
    }

    fn near(a: P2, b: P2) -> bool {
        away(a, b) < 1e-9
    }

    #[test]
    fn shapes_come_as_what_they_are_from_the_lower_left_corner() {
        let d = read(
            r#"<rect x="10" y="20" width="30" height="10"/><rect width="20" height="10" rx="3"/>
               <circle cx="50" cy="20" r="5"/><ellipse cx="50" cy="30" rx="3" ry="6"/>
               <line x1="0" y1="0" x2="5" y2="5"/><polygon points="60,0 70,0 70,8"/>
               <polyline points="60 0,70-8.5.5.5"/>"#,
        );
        assert!(d.sized);
        assert_eq!(counts(&d), [4 + 4 + 1 + 3 + 2, 4, 1, 1, 0]);
        let sk = &d.data.sk;
        let (a, b) = sk.line_points(Line(0));
        assert!(near(sk.point(a), [10.0, 40.0]) && near(sk.point(b), [40.0, 40.0]));
        assert!(near(sk.point(sk.center(Circle(0))), [50.0, 40.0]));
        assert!((sk.radius(Circle(0)) - 5.0).abs() < 1e-9);
        // the longer half axis is the major one
        let (c, m, minor) = sk.ellipse(EllipseId(0));
        assert!((away(sk.point(c), sk.point(m)) - 6.0).abs() < 1e-9);
        assert!((minor - 3.0).abs() < 1e-9);
    }

    #[test]
    fn circles_drawn_with_beziers_or_arcs_are_circles() {
        let k = 0.5522847;
        let quarters =
            format!("M 1 0 C 1 {k} {k} 1 0 1 S -1 {k} -1 0 C -1 -{k} -{k} -1 0 -1 S 1 -{k} 1 0 Z");
        let d = read(&format!(
            r#"<path transform="translate(30,30) scale(10)" d="{quarters}"/>
               <path d="M40 40a5 5 0 1010 0a5 5 0 1 0-10 0z"/>
               <path d="M70 40a5 3 0 1010 0a5 3 0 1 0-10 0z"/>"#
        ));
        assert_eq!(counts(&d), [0, 0, 2, 1, 0]);
        let sk = &d.data.sk;
        assert!(away(sk.point(sk.center(Circle(0))), [30.0, 30.0]) < 0.01);
        assert!((sk.radius(Circle(0)) - 10.0).abs() < 0.01);
        assert!(near(sk.point(sk.center(Circle(1))), [45.0, 20.0]));
        // a round rectangle has four arcs, and an uneven scale makes them curves
        let r = r#"<rect width="20" height="10" rx="2" transform="scale(1,2)"/>"#;
        assert_eq!(counts(&read(r)), [4, 0, 0, 0, 4]);
    }

    #[test]
    fn arcs_run_the_way_they_are_drawn() {
        for (flags, up) in [("0 1", 1.0), ("0 0", -1.0)] {
            let d = read(&format!(r#"<path d="M10 30 A10 10 0 {flags} 20 20"/>"#));
            assert_eq!(counts(&d), [0, 1, 0, 0, 0]);
            let sk = &d.data.sk;
            let (c, p, q) = sk.arc_points(nurbix_solver::ArcId(0));
            // from (10, 30) to (20, 40) on the sketch, about one corner of the square or the other
            let want = if up > 0.0 { [20.0, 30.0] } else { [10.0, 40.0] };
            assert!(near(sk.point(c), want), "{:?}", sk.point(c));
            let ends = [sk.point(p), sk.point(q)];
            assert!(ends.iter().any(|e| near(*e, [10.0, 30.0])));
            assert!(ends.iter().any(|e| near(*e, [20.0, 40.0])));
            // a quarter turn, not the rest of the circle
            let ang = |e: P2| (e[1] - want[1]).atan2(e[0] - want[0]);
            let turn = (ang(ends[1]) - ang(ends[0])).rem_euclid(TAU);
            assert!((turn - PI / 2.0).abs() < 1e-9, "{turn}");
        }
    }

    #[test]
    fn curves_follow_their_beziers() {
        let c = [[10.0, 50.0], [40.0, 0.0], [60.0, 58.0], [90.0, 20.0]];
        let d = read(r#"<path d="m10 50c30-50 50 8 80-30"/>"#);
        assert_eq!(counts(&d), [0, 0, 0, 0, 1]);
        let pts = spline_polyline(&d.data.sk, SplineId(0), 2000);
        let mut far: f64 = 0.0;
        for k in 0..=200 {
            let p = bezier(&c, k as f64 / 200.0);
            let p = [p[0], 60.0 - p[1]];
            let near = pts.windows(2).map(|w| {
                let (a, d) = (w[0], [w[1][0] - w[0][0], w[1][1] - w[0][1]]);
                let run = (p[0] - a[0]) * d[0] + (p[1] - a[1]) * d[1];
                let t = (run / (d[0] * d[0] + d[1] * d[1])).clamp(0.0, 1.0);
                away(p, [a[0] + d[0] * t, a[1] + d[1] * t])
            });
            far = far.max(near.fold(f64::INFINITY, f64::min));
        }
        assert!(far < 0.01, "{far}");
        // Q and T are cubics too; a flat one is a line
        let d = read(r#"<path d="M0 0Q5 10 10 0T20 0 L30 0 Q35 0 40 0"/>"#);
        assert_eq!(counts(&d), [2, 0, 0, 0, 2]);
    }

    #[test]
    fn a_shape_drawn_for_its_colour_and_its_outline_is_one() {
        let shape = |more: &str| {
            format!(
                r#"<path {more} d="M5 5h20v10zM40 10a5 5 0 0 1 10 0"/><circle {more} cx="70" cy="9" r="4"/><path {more} d="M0 50C10 20 30 55 50 40"/>"#
            )
        };
        let d = read(&format!(
            r#"{}{}<path d="M50 40C30 55 10 20 0 50M25 5H5"/>"#,
            shape("fill='red'"),
            shape("stroke='blue'")
        ));
        assert_eq!(counts(&d), [3, 1, 1, 0, 1]);
    }

    #[test]
    fn groups_uses_and_hidden_things() {
        let d = read(
            r##"<defs><circle id="c" r="2"/><symbol id="s" viewBox="0 0 10 10"><rect width="10" height="10"/></symbol></defs>
               <g transform="translate(10 10)"><use href="#c"/><use xlink:href="#c" x="20" transform="rotate(90)"/></g>
               <use href="#s" x="50" y="10" width="20" height="20"/>
               <g style="fill:none; display:none"><circle r="9"/></g><use href="#gone"/>
               <text>hello</text><image href="x.png"/>"##,
        );
        assert_eq!(counts(&d), [4, 0, 2, 0, 0]);
        assert_eq!(d.skipped.values().sum::<usize>(), 2);
        let sk = &d.data.sk;
        assert!(near(sk.point(sk.center(Circle(0))), [10.0, 50.0]));
        assert!(near(sk.point(sk.center(Circle(1))), [10.0, 30.0]));
        let (a, b) = sk.line_points(Line(0));
        assert!(near(sk.point(a), [50.0, 50.0]) && near(sk.point(b), [70.0, 50.0]));
        // copies of copies of copies end, too
        let mut many = String::from(r#"<g id="g0"/>"#);
        for k in 1..12 {
            let uses = format!(r##"<use href="#g{}"/>"##, k - 1).repeat(20);
            many += &format!(r#"<g id="g{k}">{uses}</g>"#);
        }
        assert!(!read(&many).skipped.is_empty());
        // one that uses itself ends
        read(r##"<g id="a"><use href="#a"/><circle r="1"/></g>"##);
    }

    #[test]
    fn sizes_and_what_is_no_drawing() {
        let line = r#"<path d="M0 0H96"/>"#;
        let long = |s: &str| {
            let d = read_svg(s).unwrap();
            let sk = &d.data.sk;
            let (a, b) = sk.line_points(Line(0));
            (away(sk.point(a), sk.point(b)), d.sized)
        };
        // pixels are 1/96 of an inch, and say nothing of the true size
        let (l, sized) = long(&format!("<svg>{line}</svg>"));
        assert!((l - 25.4).abs() < 1e-9 && !sized);
        let (l, sized) = long(&format!(
            r#"<svg width="2in" viewBox="0 0 96 96">{line}</svg>"#
        ));
        assert!((l - 50.8).abs() < 1e-9 && sized);
        // the whole of the view fits the page, whatever its shape
        let page = r#"<svg width="50mm" height="10mm" viewBox="0 0 96 96">"#;
        assert!((long(&format!("{page}{line}</svg>")).0 - 10.0).abs() < 1e-9);
        assert!(read_svg("<html></html>").is_err());
        assert!(read_svg("not a drawing").is_err());
        assert!(read_svg("<svg").is_err());
        assert!(read_svg(&format!("<svg>{}", "<g>".repeat(100_000))).is_err());
        // a mistake in a path leaves what came before it
        let d = read(r#"<path d="M0 0L10 0L10 10 bad 3"/>"#);
        assert_eq!(counts(&d), [2, 0, 0, 0, 0]);
    }
}
