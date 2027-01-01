//! A cable harness spread out flat, as it lies on the board it is made on: every bundle straight
//! and as long as it is, the branches to the sides, with the connectors and their tables.

use super::annotate::{arrow, bbox, layout_on, line, text_width};
use super::arrange::SCALES;
use super::tables::{self, Col, ROW};
use super::{scale_label, Annotations, Kind, Sheet, Text, TitleBlock};
use super::{Format, Paper};

/// A connector, a place where bundles branch off, or an end without anything.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Stand {
    pub name: String,
    /// What is written under its name.
    pub note: String,
    /// How long and how wide its housing is; none: bundles meet or end there.
    pub housing: Option<[f64; 2]>,
}

/// A bundle from stand to stand.
#[derive(Clone, Debug, PartialEq)]
pub struct Stretch {
    pub ends: [usize; 2],
    pub long: f64,
    /// How thick it is, and how many wires run in it.
    pub d: f64,
    pub wires: usize,
    /// What is put round it.
    pub cover: String,
}

/// A table beside it.
#[derive(Clone, Debug, PartialEq)]
pub struct Listed {
    pub title: String,
    /// What stands over each column, its width, and whether its cells are centred.
    pub cols: Vec<(&'static str, f64, bool)>,
    pub rows: Vec<Vec<String>>,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Board {
    pub stands: Vec<Stand>,
    pub stretches: Vec<Stretch>,
    pub tables: Vec<Listed>,
}

type P2 = [f64; 2];

/// A stretch spread out.
#[derive(Clone, Copy, Debug)]
struct Laid {
    stretch: usize,
    ends: [P2; 2],
}

/// A stand spread out: the way out of the bundles there, and whether it stands for one that is
/// somewhere else.
#[derive(Clone, Copy, Debug)]
struct Put {
    stand: usize,
    at: P2,
    way: P2,
    copy: bool,
}

#[derive(Clone, Debug, Default)]
struct Flat {
    laid: Vec<Laid>,
    put: Vec<Put>,
    clashes: usize,
}

/// Turned by so many degrees.
fn turned(w: P2, by: f64) -> P2 {
    let (s, c) = by.to_radians().sin_cos();
    [w[0] * c - w[1] * s, w[0] * s + w[1] * c]
}

fn on(a: P2, way: P2, by: f64) -> P2 {
    [a[0] + way[0] * by, a[1] + way[1] * by]
}

/// How far two stretches are apart at the least.
fn apart(a: [P2; 2], b: [P2; 2]) -> f64 {
    let cross = |o: P2, p: P2, q: P2| (p[0] - o[0]) * (q[1] - o[1]) - (p[1] - o[1]) * (q[0] - o[0]);
    let sides = [
        cross(a[0], a[1], b[0]) * cross(a[0], a[1], b[1]),
        cross(b[0], b[1], a[0]) * cross(b[0], b[1], a[1]),
    ];
    if sides.iter().all(|s| *s < 0.0) {
        return 0.0;
    }
    let off = |p: P2, [a, b]: [P2; 2]| {
        let d = [b[0] - a[0], b[1] - a[1]];
        let l = d[0] * d[0] + d[1] * d[1];
        let t = ((p[0] - a[0]) * d[0] + (p[1] - a[1]) * d[1]) / l.max(1e-300);
        let q = on(a, d, t.clamp(0.0, 1.0));
        (p[0] - q[0]).hypot(p[1] - q[1])
    };
    [off(a[0], b), off(a[1], b), off(b[0], a), off(b[1], a)]
        .into_iter()
        .fold(f64::INFINITY, f64::min)
}

/// The bundles as trees: from each stand where one can go.
struct Trees<'a> {
    board: &'a Board,
    /// Of each stand the stretches there and the stand at their other end.
    next: Vec<Vec<(usize, usize)>>,
    /// Stretches that would close a ring: they end at a stand drawn a second time.
    closing: Vec<usize>,
}

impl<'a> Trees<'a> {
    fn of(board: &'a Board) -> (Trees<'a>, Vec<Vec<usize>>) {
        let n = board.stands.len();
        let mut next = vec![Vec::new(); n];
        let mut group: Vec<usize> = (0..n).collect();
        let mut closing = Vec::new();
        for (k, s) in board.stretches.iter().enumerate() {
            let [a, b] = s.ends;
            if a >= n || b >= n {
                continue;
            }
            let (ga, gb) = (group[a], group[b]);
            if ga == gb {
                closing.push(k);
                continue;
            }
            group.iter_mut().filter(|g| **g == gb).for_each(|g| *g = ga);
            next[a].push((k, b));
            next[b].push((k, a));
        }
        let mut all: Vec<Vec<usize>> = Vec::new();
        for g in 0..n {
            let own: Vec<usize> = (0..n).filter(|i| group[*i] == g).collect();
            if !own.is_empty() {
                all.push(own);
            }
        }
        (
            Trees {
                board,
                next,
                closing,
            },
            all,
        )
    }

    /// The longest way from `a` that does not begin with the stretch `not`: its length, its last
    /// stand.
    fn deepest(&self, a: usize, not: Option<usize>) -> (f64, usize) {
        let mut best = (0.0, a);
        let mut open = vec![(a, not, 0.0)];
        while let Some((at, by, long)) = open.pop() {
            if long > best.0 {
                best = (long, at);
            }
            for (k, to) in &self.next[at] {
                if Some(*k) != by {
                    let l = self.board.stretches[*k].long.max(0.0);
                    open.push((*to, Some(*k), long + l));
                }
            }
        }
        best
    }

    /// The stretches from `a` to `b`.
    fn way(&self, a: usize, b: usize) -> Vec<(usize, usize)> {
        let mut by: Vec<Option<(usize, usize)>> = vec![None; self.next.len()];
        let mut open = vec![a];
        while let Some(at) = open.pop() {
            for (k, to) in &self.next[at] {
                if *to != a && by[*to].is_none() {
                    by[*to] = Some((*k, at));
                    open.push(*to);
                }
            }
        }
        let (mut at, mut out) = (b, Vec::new());
        while let Some((k, from)) = by[at].filter(|_| at != a) {
            out.push((k, at));
            at = from;
        }
        out.reverse();
        out
    }
}

/// Spreads the bundles out. Side branches go off by `angle` where they can; `clear` is the room
/// left about a bundle, `tip` what a connector takes past its end.
struct Spread<'a> {
    trees: &'a Trees<'a>,
    angle: f64,
    clear: f64,
    tip: f64,
    flat: Flat,
}

impl Spread<'_> {
    fn long(&self, k: usize) -> f64 {
        self.trees.board.stretches[k].long.max(0.0)
    }

    /// How many bundles one from `a` along `way` would come too near to. Those that meet it in
    /// `a` may be near it there.
    fn clashes(&self, a: P2, way: P2, long: f64) -> usize {
        let from = on(a, way, self.clear.min(0.5 * long));
        let new = [from, on(a, way, long + self.tip)];
        let hit = |l: &&Laid| {
            let [p, q] = l.ends;
            let d = (q[0] - p[0]).hypot(q[1] - p[1]).max(1e-300);
            let w = [(q[0] - p[0]) / d, (q[1] - p[1]) / d];
            let meets = |e: P2| (e[0] - a[0]).hypot(e[1] - a[1]) < 1e-6;
            let back = self.clear.min(0.5 * d);
            let p = if meets(p) { on(p, w, back) } else { p };
            let q = if meets(q) { on(q, w, -back) } else { q };
            // (two that part at an angle are as near to each other there as that angle makes them)
            let room = match l.ends.iter().any(|e| meets(*e)) {
                true => 0.45 * self.clear,
                false => self.clear,
            };
            apart(new, [p, q]) < room.min(0.9 * self.clear)
        };
        self.flat.laid.iter().filter(hit).count()
    }

    fn lay(&mut self, k: usize, a: P2, way: P2) -> P2 {
        let b = on(a, way, self.long(k));
        self.flat.laid.push(Laid {
            stretch: k,
            ends: [a, b],
        });
        b
    }

    /// A tree from its longest way on, which lies level.
    fn tree(&mut self, own: &[usize]) {
        let start = self.trees.deepest(own[0], None).1;
        let end = self.trees.deepest(start, None).1;
        let trunk = self.trees.way(start, end);
        let mut at = vec![(start, [0.0, 0.0])];
        for (k, to) in &trunk {
            let b = self.lay(*k, at[at.len() - 1].1, [1.0, 0.0]);
            at.push((*to, b));
        }
        let mut up = true;
        for (i, (stand, p)) in at.iter().enumerate() {
            let way = if i == 0 { [-1.0, 0.0] } else { [1.0, 0.0] };
            self.put(*stand, *p, way, false);
            let held: Vec<usize> = (trunk.iter().map(|t| t.0))
                .skip(i.saturating_sub(1))
                .take(if i == 0 { 1 } else { 2 })
                .collect();
            self.sides(*stand, *p, [1.0, 0.0], &held, &mut up, false);
        }
    }

    fn put(&mut self, stand: usize, at: P2, way: P2, copy: bool) {
        self.flat.put.push(Put {
            stand,
            at,
            way,
            copy,
        });
    }

    /// The branches of a stand but those `held`; `on` where the first may go straight on.
    fn sides(
        &mut self,
        stand: usize,
        at: P2,
        way: P2,
        held: &[usize],
        up: &mut bool,
        straight: bool,
    ) {
        let board = self.trees.board;
        // (each with how long it is to its farthest end)
        let mut kids: Vec<(f64, usize, Option<usize>)> = (self.trees.next[stand].iter())
            .filter(|(k, _)| !held.contains(k))
            .map(|(k, to)| {
                let deep = self.trees.deepest(*to, Some(*k)).0;
                (self.long(*k) + deep, *k, Some(*to))
            })
            .collect();
        let rings = self.trees.closing.iter();
        let here = rings.filter(|k| board.stretches[**k].ends[0] == stand);
        kids.extend(here.map(|k| (self.long(*k), *k, None)));
        kids.sort_by(|a, b| b.0.total_cmp(&a.0));
        for (i, (long, k, to)) in kids.into_iter().enumerate() {
            let sign = if *up { 1.0 } else { -1.0 };
            let first = self.angle;
            let rest = [
                90.0, 60.0, 45.0, 120.0, 30.0, 135.0, 75.0, 105.0, 150.0, 15.0, 165.0,
            ];
            let angles = std::iter::once(first).chain(rest);
            let both = angles.flat_map(|a| [a * sign, -a * sign]);
            let ahead = (straight && i == 0).then_some(0.0);
            let tries = ahead.into_iter().chain(both);
            let judged = tries.map(|a| (self.clashes(at, turned(way, a), long), a));
            let mut best = (usize::MAX, 0.0);
            for j in judged {
                if j.0 < best.0 {
                    best = j;
                }
                if best.0 == 0 {
                    break;
                }
            }
            self.flat.clashes += best.0;
            if best.1 != 0.0 {
                *up = best.1 < 0.0;
            }
            let w = turned(way, best.1);
            let b = self.lay(k, at, w);
            match to {
                Some(to) => {
                    self.put(to, b, w, false);
                    self.sides(to, b, w, &[k], up, true);
                }
                None => self.put(board.stretches[k].ends[1], b, w, true),
            }
        }
    }
}

/// The height of what is written along bundles and at stands.
const SAID: f64 = 3.0;
const NOTE: f64 = 2.2;

fn say(sh: &mut Sheet, at: P2, height: f64, text: &str, angle: f64) {
    sh.texts.push(Text {
        at,
        height,
        text: text.into(),
        centred: true,
        angle,
    });
}

/// A housing on the sheet: at least as large as can be seen.
fn housing(size: [f64; 2], s: f64) -> [f64; 2] {
    [(size[0] * s).max(5.0), (size[1] * s).max(4.0)]
}

/// Everything drawn at the scale `s`, with the trees one under the other.
fn drawn(
    board: &Board,
    trees: &Trees,
    groups: &[Vec<usize>],
    angle: f64,
    s: f64,
) -> (Sheet, usize) {
    let mut sheet = Sheet::default();
    let (mut low, mut clashes) = (0.0, 0);
    for own in groups {
        let names = own.iter().map(|i| {
            let n = &board.stands[*i];
            let long = n.housing.map_or(0.0, |h| housing(h, s)[0]);
            long + text_width(&n.name, SAID).max(text_width(&n.note, NOTE))
        });
        let mut spread = Spread {
            trees,
            angle,
            clear: 13.0 / s,
            tip: names.fold(0.0, f64::max) / s,
            flat: Flat::default(),
        };
        spread.tree(own);
        clashes += spread.flat.clashes;
        let mut one = Sheet::default();
        flat_on(&mut one, board, &spread.flat, s);
        let b = bbox(&one);
        let by = [-b[0], low - b[3]];
        low -= b[3] - b[1] + 12.0;
        let mv = |p: P2| [p[0] + by[0], p[1] + by[1]];
        for l in one.lines {
            line(&mut sheet, mv(l.a), mv(l.b), l.kind);
        }
        sheet.solids.extend(one.solids.iter().map(|t| t.map(mv)));
        let texts = one.texts.into_iter();
        sheet
            .texts
            .extend(texts.map(|t| Text { at: mv(t.at), ..t }));
    }
    (sheet, clashes)
}

fn flat_on(sh: &mut Sheet, board: &Board, flat: &Flat, s: f64) {
    let to = |p: P2| [p[0] * s, p[1] * s];
    for l in &flat.laid {
        let of = &board.stretches[l.stretch];
        let (a, b) = (to(l.ends[0]), to(l.ends[1]));
        let long = (b[0] - a[0]).hypot(b[1] - a[1]);
        if long < 1e-9 {
            continue;
        }
        let w = [(b[0] - a[0]) / long, (b[1] - a[1]) / long];
        let outwards = w;
        // (to the left of it, which is over it where it goes to the right)
        let w = if w[0] < -1e-9 || (w[0].abs() < 1e-9 && w[1] < 0.0) {
            [-w[0], -w[1]]
        } else {
            w
        };
        let n = [-w[1], w[0]];
        let half = 0.5 * of.d * s;
        if half > 0.6 {
            for side in [half, -half] {
                line(sh, on(a, n, side), on(b, n, side), Kind::Visible);
            }
        } else {
            line(sh, a, b, Kind::Visible);
        }
        let mid = [0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1])];
        let angle = w[1].atan2(w[0]).to_degrees();
        let length = format!("{:.0}", of.long);
        let thick = format!("{length}  Ø{:.1}", of.d);
        let wires = match of.wires {
            0 => thick.clone(),
            1 => format!("{thick}  1 wire"),
            k => format!("{thick}  {k} wires"),
        };
        let off = half.max(0.25) + 1.2;
        let fits = [
            (&wires, SAID),
            (&thick, SAID),
            (&length, SAID),
            (&length, NOTE),
        ]
        .into_iter()
        .find(|(t, h)| text_width(t, *h) < long - 2.0);
        match fits {
            Some((t, h)) => say(sh, on(mid, n, off), h, t, angle),
            None => {
                // told beside it, where there is no room along it
                let from = on(mid, n, half.max(0.25));
                // (away from what it branches off)
                let end = on(on(from, n, 8.0), outwards, 3.5);
                line(sh, from, end, Kind::Thin);
                arrow(sh, from, end);
                say(sh, [end[0], end[1] + 0.8], NOTE, &length, 0.0);
            }
        }
        if !of.cover.is_empty() && text_width(&of.cover, NOTE) < long - 2.0 {
            let at = on(mid, n, -half.max(0.25) - 1.2 - NOTE);
            say(sh, at, NOTE, &of.cover, angle);
        }
    }
    for p in &flat.put {
        let n = &board.stands[p.stand];
        let at = to(p.at);
        let side = [-p.way[1], p.way[0]];
        if p.copy {
            // a ring ends where the other end of it is drawn
            let text = format!("to {}", n.name);
            let far = 2.0 + 0.5 * text_width(&text, SAID) * p.way[0].abs() + 2.5 * p.way[1].abs();
            let c = on(at, p.way, far);
            say(sh, [c[0], c[1] - 0.35 * SAID], SAID, &text, 0.0);
            let bar = [on(at, side, 2.0), on(at, side, -2.0)];
            line(sh, bar[0], bar[1], Kind::Visible);
            continue;
        }
        let Some(size) = n.housing else {
            if n.name.is_empty() {
                continue;
            }
            // a branching: a dot, its name where the bundles leave the most room
            let ways: Vec<f64> = (flat.laid.iter())
                .flat_map(|l| [(l.ends[0], l.ends[1]), (l.ends[1], l.ends[0])])
                .filter(|(a, _)| (a[0] - p.at[0]).hypot(a[1] - p.at[1]) < 1e-6)
                .map(|(a, b)| (b[1] - a[1]).atan2(b[0] - a[0]).to_degrees())
                .collect();
            let room = |a: f64| {
                let off = ways
                    .iter()
                    .map(|w| ((a - w + 540.0).rem_euclid(360.0) - 180.0).abs());
                off.fold(f64::INFINITY, f64::min).min(60.0)
            };
            let all = [
                45.0, 135.0, -45.0, -135.0, 90.0, -90.0, 0.0, 180.0, 22.5, 157.5,
            ];
            let best = all.into_iter().fold((-1.0, 45.0), |b, a| {
                if room(a) > b.0 + 1e-9 {
                    (room(a), a)
                } else {
                    b
                }
            });
            let c = on(at, turned([1.0, 0.0], best.1), 6.0);
            say(sh, [c[0], c[1] - 0.4 * NOTE], NOTE, &n.name, 0.0);
            let r = 1.1;
            for k in 0..8 {
                let q = |k: i32| on(at, turned([1.0, 0.0], 45.0 * f64::from(k)), r);
                sh.solids.push([at, q(k), q(k + 1)]);
            }
            continue;
        };
        let [long, wide] = housing(size, s);
        let c = |u: f64, v: f64| on(on(at, p.way, u), side, v);
        let h = 0.5 * wide;
        let ring = [c(0.0, -h), c(long, -h), c(long, h), c(0.0, h)];
        for k in 0..4 {
            line(sh, ring[k], ring[(k + 1) % 4], Kind::Visible);
        }
        let most = text_width(&n.name, SAID).max(text_width(&n.note, NOTE));
        let level = p.way[1].abs();
        let high = if n.note.is_empty() {
            SAID
        } else {
            SAID + NOTE + 1.4
        };
        let far = long + 2.0 + 0.5 * most * p.way[0].abs() + 0.5 * high * level;
        let m = on(at, p.way, far);
        let base = m[1] + 0.5 * high - SAID;
        say(sh, [m[0], base], SAID, &n.name, 0.0);
        if !n.note.is_empty() {
            say(sh, [m[0], base - 1.4 - NOTE], NOTE, &n.note, 0.0);
        }
    }
}

/// The heading of a table and the room over it.
const HEAD: f64 = 6.5;
const GAP: f64 = 6.0;

/// Where pieces of tables go in a room: the table, its rows, the left edge and the top, and
/// whether all of them found a place. They are read down the columns, from the left.
struct Flow {
    pieces: Vec<(usize, [usize; 2], P2)>,
    /// The first table, and the first of its rows, that found none.
    rest: Option<[usize; 2]>,
}

fn flow(all: &[Listed], from: [usize; 2], [x0, y0, x1, y1]: [f64; 4]) -> Flow {
    let (mut x, mut y, mut wide) = (x0, y1, 0.0f64);
    let mut pieces = Vec::new();
    let [mut t, mut r] = from;
    while let Some(l) = all.get(t) {
        let w: f64 = l.cols.iter().map(|c| c.1).sum();
        let left = l.rows.len() - r;
        // (a table stands in one piece where a column is high enough for it; one that is not
        // begins with two of its rows at the least)
        let high = HEAD + ROW * (1 + left) as f64;
        let least = match high <= y1 - y0 {
            true => high,
            false => HEAD + ROW * (1 + left.min(2)) as f64,
        };
        if y - least < y0 - 1e-9 {
            if y >= y1 - 1e-9 {
                break;
            }
            (x, y, wide) = (x + wide + GAP, y1, 0.0);
            continue;
        }
        if x + w > x1 + 1e-9 {
            break;
        }
        let room = ((y - y0 - HEAD) / ROW + 1e-9).floor() as usize;
        let n = left.min(room.saturating_sub(1));
        pieces.push((t, [r, r + n], [x, y]));
        y -= HEAD + ROW * (n + 1) as f64 + GAP;
        wide = wide.max(w);
        r += n;
        if r >= l.rows.len() {
            (t, r) = (t + 1, 0);
        }
    }
    Flow {
        pieces,
        rest: (t < all.len()).then_some([t, r]),
    }
}

fn write(sh: &mut Sheet, all: &[Listed], f: &Flow) {
    for (t, [a, b], [x, y]) in &f.pieces {
        let l = &all[*t];
        let cols: Vec<Col> = l.cols.iter().map(|c| Col(c.0, c.1, c.2)).collect();
        let wide: f64 = cols.iter().map(|c| c.1).sum();
        let title = match a {
            0 => l.title.clone(),
            _ => format!("{} (continued)", l.title),
        };
        sh.texts.push(Text {
            at: [*x, y - 4.5],
            height: SAID,
            text: title,
            centred: false,
            angle: 0.0,
        });
        tables::draw(sh, &cols, &l.rows[*a..*b], [x + wide, y - HEAD], false);
    }
}

/// The sheets of a board: the bundles spread out, and the tables beside them where there is room,
/// else on sheets of their own. With `full` the first is as large as it takes to have them as
/// long as they are.
pub fn board_sheets(
    board: &Board,
    format: Format,
    full: bool,
    fields: &TitleBlock,
    title: &str,
) -> Vec<Sheet> {
    let (trees, groups) = Trees::of(board);
    let size = format.size();
    // what a sheet has room for over its title block
    let room = |size: P2| [15.0, 47.0, size[0] - 15.0, size[1] - 15.0];
    let angles = [90.0, 60.0, 45.0, 30.0];
    // at a scale the best of some angles: the fewest bundles in each other's way
    let at_scale = |s: f64, fits: &dyn Fn(f64, f64) -> bool| -> Option<(Sheet, usize)> {
        let all = angles.map(|a| drawn(board, &trees, &groups, a, s));
        let good = all.into_iter().filter(|(sh, _)| {
            let b = bbox(sh);
            sh.lines.is_empty() || fits(b[2] - b[0], b[3] - b[1])
        });
        good.min_by_key(|d| d.1)
    };
    let scaled = |w: f64, h: f64| -> Option<(f64, Sheet)> {
        let fixed = format.scale.map(|s| [s]);
        let scales: &[f64] = fixed.as_ref().map_or(&SCALES, |s| s);
        // (the largest at which nothing is in the way, else the largest)
        let all = scales.iter().filter_map(|s| {
            let d = at_scale(*s, &|x, y| x <= w && y <= h)?;
            Some((*s, d.0, d.1))
        });
        let mut best: Option<(f64, Sheet, usize)> = None;
        for d in all.take(4) {
            if best.as_ref().is_none_or(|b| d.2 < b.2) {
                best = Some(d);
            }
        }
        best.map(|b| (b.0, b.1))
    };
    let whole = room(size);
    let (w, h) = (whole[2] - whole[0], whole[3] - whole[1]);
    // the least height the tables take over the whole width
    let strip = (1..)
        .map(|k| ROW * f64::from(k))
        .take_while(|t| *t < 0.6 * h);
    let strip = strip
        .map(|t| [whole[0], whole[3] - t, whole[2], whole[3]])
        .find(|r| flow(&board.tables, [0, 0], *r).rest.is_none());
    let mut pages: Vec<(P2, Option<f64>, Sheet)> = Vec::new();
    let mut from = (!board.tables.is_empty()).then_some([0, 0]);
    if full {
        let (flat, _) = at_scale(1.0, &|_, _| true).unwrap_or_default();
        let b = bbox(&flat);
        let least = Format {
            paper: Paper::A3,
            portrait: false,
            ..format
        };
        let least = least.size();
        let (fw, fh) = (b[2] - b[0], b[3] - b[1]);
        let size = [(fw + 50.0).max(least[0]), (fh + 80.0).max(least[1])];
        let r = room(size);
        let mut page = Sheet::default();
        middle(&mut page, flat, r);
        pages.push((size, Some(1.0), page));
    } else {
        let alone = scaled(w, h);
        let beside = strip.and_then(|r| {
            let (s, flat) = scaled(w, r[1] - 8.0 - whole[1])?;
            // (not where the tables would make it much smaller)
            let most = alone.as_ref().map_or(s, |a| a.0);
            (s >= 0.45 * most).then_some((s, flat, r))
        });
        let mut page = Sheet::default();
        let scale = match (beside, alone) {
            (Some((s, flat, r)), _) => {
                middle(&mut page, flat, [whole[0], whole[1], whole[2], r[1] - 8.0]);
                write(&mut page, &board.tables, &flow(&board.tables, [0, 0], r));
                from = None;
                Some(s)
            }
            (_, Some((s, flat))) => {
                middle(&mut page, flat, whole);
                Some(s)
            }
            // (longer than the paper at every scale there is)
            _ => {
                let s = format.scale.unwrap_or(SCALES[SCALES.len() - 1]);
                if let Some((flat, _)) = at_scale(s, &|_, _| true) {
                    middle(&mut page, flat, whole);
                }
                page.overfull = true;
                Some(s)
            }
        };
        pages.push((size, scale, page));
    }
    while let Some(f) = from {
        let found = flow(&board.tables, f, whole);
        if found.pieces.is_empty() {
            break;
        }
        let mut page = Sheet::default();
        write(&mut page, &board.tables, &found);
        pages.push((size, None, page));
        from = found.rest;
    }
    let n = pages.len();
    let made = pages
        .into_iter()
        .enumerate()
        .map(|(i, (size, scale, page))| {
            let ann = Annotations {
                format,
                page: (n > 1).then_some([i + 1, n]),
                title: fields.clone(),
                ..Annotations::default()
            };
            let mut sheet = layout_on(&[], &ann, title, size);
            if let Some(s) = scale {
                sheet.scale = s;
                let said = sheet
                    .texts
                    .iter_mut()
                    .find(|t| t.text == "Dimensions in mm");
                if let Some(t) = said {
                    t.text = format!("Scale {}   Dimensions in mm", scale_label(s));
                }
            }
            sheet.overfull = page.overfull;
            sheet.lines.extend(page.lines);
            sheet.solids.extend(page.solids);
            sheet.texts.extend(page.texts);
            sheet
        });
    made.collect()
}

/// Puts what is drawn into the middle of a room.
fn middle(page: &mut Sheet, flat: Sheet, r: [f64; 4]) {
    if flat.lines.is_empty() {
        return;
    }
    let b = bbox(&flat);
    let by = [
        0.5 * (r[0] + r[2] - b[0] - b[2]),
        0.5 * (r[1] + r[3] - b[1] - b[3]),
    ];
    let mv = |p: P2| [p[0] + by[0], p[1] + by[1]];
    for l in flat.lines {
        line(page, mv(l.a), mv(l.b), l.kind);
    }
    page.solids.extend(flat.solids.iter().map(|t| t.map(mv)));
    let texts = flat.texts.into_iter();
    page.texts.extend(texts.map(|t| Text { at: mv(t.at), ..t }));
}

#[cfg(test)]
mod tests {
    use super::*;

    fn stand(name: &str, housing: bool) -> Stand {
        Stand {
            name: name.into(),
            note: String::new(),
            housing: housing.then_some([20.0, 12.0]),
        }
    }

    fn stretch(a: usize, b: usize, long: f64) -> Stretch {
        Stretch {
            ends: [a, b],
            long,
            d: 6.0,
            wires: 4,
            cover: String::new(),
        }
    }

    /// X1 to X2 by two branchings, each with connectors at it.
    fn board(tables: usize, rows: usize) -> Board {
        let listed = |k: usize| Listed {
            title: format!("X{k}"),
            cols: vec![("PIN", 12.0, true), ("WIRE", 20.0, false)],
            rows: vec![vec!["1".into(), "W1".into()]; rows],
        };
        Board {
            stands: vec![
                stand("X1", true),
                stand("X2", true),
                stand("X3", true),
                stand("X4", true),
                stand("X5", true),
                stand("S1", false),
                stand("S2", false),
            ],
            stretches: vec![
                stretch(0, 5, 300.0),
                stretch(5, 6, 400.0),
                stretch(6, 1, 350.0),
                stretch(5, 2, 200.0),
                stretch(6, 3, 120.0),
                stretch(6, 4, 150.0),
            ],
            tables: (0..tables).map(listed).collect(),
        }
    }

    /// The lengths of the bundles as they are drawn: those of what is thicker than a hair.
    fn lengths(s: &Sheet) -> Vec<f64> {
        let of = s.lines.iter().filter(|l| l.kind == Kind::Visible);
        let mut all: Vec<f64> = of
            .map(|l| (l.a[0] - l.b[0]).hypot(l.a[1] - l.b[1]) / s.scale)
            .collect();
        all.sort_by(f64::total_cmp);
        all
    }

    #[test]
    fn bundles_are_drawn_as_long_as_they_are() {
        let b = board(0, 0);
        for (full, scale) in [(false, 0.2), (true, 1.0)] {
            let all = board_sheets(&b, Format::default(), full, &TitleBlock::default(), "H");
            assert_eq!(all.len(), 1);
            let s = &all[0];
            assert!(!s.overfull && s.scale >= scale, "{}", s.scale);
            let found = lengths(s);
            for l in [120.0, 150.0, 200.0, 300.0, 350.0, 400.0] {
                assert!(found.iter().any(|f| (f - l).abs() < 1e-6), "{l}: {found:?}");
            }
            // all of it on the paper, over the title block
            // (but for the symbol of the projection in there)
            let drawn = s.lines.iter().filter(|l| l.kind == Kind::Visible);
            let inside = |p: &P2| p[0] > s.width - 50.0 && p[1] < 42.0;
            for p in drawn.flat_map(|l| [l.a, l.b]).filter(|p| !inside(p)) {
                assert!(p[0] > 12.0 && p[0] < s.width - 12.0, "{p:?}");
                assert!(p[1] > 44.0 && p[1] < s.height - 12.0, "{p:?}");
            }
            assert!(s.texts.iter().any(|t| t.text == "X4"));
            assert!(s.texts.iter().any(|t| t.text.starts_with("400  Ø6.0")));
        }
    }

    #[test]
    fn branches_keep_clear_of_one_another() {
        let b = board(0, 0);
        let (trees, groups) = Trees::of(&b);
        assert!(trees.closing.is_empty() && groups.len() == 1);
        let (_, clashes) = drawn(&b, &trees, &groups, 90.0, 0.2);
        assert_eq!(clashes, 0);
    }

    #[test]
    fn a_ring_ends_at_a_name_and_what_hangs_nowhere_stands_below() {
        let mut b = board(0, 0);
        b.stretches.push(stretch(2, 3, 500.0));
        b.stands.extend([stand("Y1", true), stand("Y2", true)]);
        b.stretches.push(stretch(7, 8, 90.0));
        let (trees, groups) = Trees::of(&b);
        assert_eq!((trees.closing.len(), groups.len()), (1, 2));
        let all = board_sheets(&b, Format::default(), false, &TitleBlock::default(), "H");
        let s = &all[0];
        assert!(s.texts.iter().any(|t| t.text == "to X4"));
        assert!(s.texts.iter().any(|t| t.text == "Y2"));
        let found = lengths(s);
        assert!(found.iter().any(|f| (f - 500.0).abs() < 1e-6));
    }

    #[test]
    fn tables_stand_beside_it_or_on_their_own_sheets() {
        let few = board(4, 3);
        let of = |b: &Board| board_sheets(b, Format::default(), false, &TitleBlock::default(), "H");
        assert_eq!(of(&few).len(), 1);
        // many: none of their rows is lost
        let many = board(6, 70);
        let all = of(&many);
        assert!(all.len() > 1);
        let cells = all.iter().flat_map(|s| &s.texts).filter(|t| t.text == "W1");
        assert_eq!(cells.count(), 420);
        assert!(all
            .iter()
            .any(|s| s.texts.iter().any(|t| t.text.contains("continued"))));
    }
}
