//! Cable harnesses: connectors, the bundles between them through points and clips, branching off
//! one another, and the wires that run in them. Each wire takes the shortest way there is; that
//! tells its length, how thick each bundle is and how tightly it may be bent. The bundles lie as
//! elastic rods do (see `nurbix_brep::rod`).

use crate::derived::Source;
use crate::piping::opening;
use nurbix_brep::hose::tube;
use nurbix_brep::piping::Wrong;
use nurbix_brep::profile::{extrude, Loop2, Profile, Seg2};
use nurbix_brep::rod::{nearest_on, rest, shortest, smooth, Held, Rod, RodError};
use nurbix_brep::{boolean, EdgeRef, Frame, Part, Xform};
use nurbix_mesh::csg::BoolOp;
use nurbix_mesh::drawing::{Board, Listed, Stand, Stretch};
use nurbix_nurbs::Vec3;
use rayon::prelude::*;
use std::collections::HashMap;
use std::sync::{Arc, Mutex};

/// Where a connector sits.
#[derive(Clone, Debug, PartialEq)]
pub enum Seat {
    /// At a point, its wires leaving along `way`.
    Free { at: [f64; 3], way: [f64; 3] },
    /// On a source, the place and the way in the source's own coordinates.
    On {
        from: usize,
        at: [f64; 3],
        way: [f64; 3],
    },
    /// In the opening of a source with this rim.
    Opening(usize, EdgeRef),
}

/// What a connector looks like.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Look {
    /// Nothing is drawn of it: the bundle ends there.
    Bare,
    #[default]
    Block,
    Round,
}

impl Look {
    pub const ALL: [Look; 3] = [Look::Block, Look::Round, Look::Bare];

    pub fn name(self) -> &'static str {
        match self {
            Look::Bare => "not drawn",
            Look::Block => "rectangular",
            Look::Round => "round",
        }
    }

    pub fn key(self) -> &'static str {
        match self {
            Look::Bare => "bare",
            Look::Block => "block",
            Look::Round => "round",
        }
    }

    pub fn of(key: &str) -> Option<Look> {
        Look::ALL.into_iter().find(|l| l.key() == key)
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Plug {
    pub name: String,
    /// What is ordered: a part number.
    pub part: String,
    pub pins: usize,
    pub rows: usize,
    pub pitch: f64,
    pub look: Look,
    /// How long its housing is.
    pub long: f64,
    /// How far it is turned about the way its wires leave (degrees).
    pub turn: f64,
    pub seat: Seat,
}

impl Plug {
    pub fn new(name: String, pins: usize, seat: Seat) -> Plug {
        Plug {
            name,
            part: String::new(),
            pins,
            rows: if pins > 3 { 2 } else { 1 },
            pitch: 4.0,
            look: Look::default(),
            long: 20.0,
            turn: 0.0,
            seat,
        }
    }

    /// How wide and high its housing is.
    pub fn size(&self) -> [f64; 2] {
        let rows = self.rows.max(1);
        let wide = self.pins.max(1).div_ceil(rows) as f64;
        match self.look {
            Look::Round => {
                // (circles in a circle)
                let d = self.pitch * (1.2 * (self.pins.max(1) as f64).sqrt()).max(1.0) + 5.0;
                [d, d]
            }
            _ => [wide * self.pitch + 4.0, rows as f64 * self.pitch + 4.0],
        }
    }

    /// How much of a bundle is inside the housing.
    fn inside(&self) -> f64 {
        match self.look {
            Look::Bare => 0.0,
            _ => self.long.max(0.0),
        }
    }
}

/// Where a bundle begins, ends or goes through.
#[derive(Clone, Debug, PartialEq)]
pub enum Spot {
    Plug(usize),
    At([f64; 3]),
    /// Through the opening of a source.
    Clip(usize, EdgeRef),
    /// Where an earlier bundle is nearest to the point: it branches off there.
    On([f64; 3]),
}

/// What is put round a bundle.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Cover {
    #[default]
    Bare,
    Tape,
    Sleeve,
    Conduit,
    Shrink,
}

impl Cover {
    pub const ALL: [Cover; 5] = [
        Cover::Bare,
        Cover::Tape,
        Cover::Sleeve,
        Cover::Conduit,
        Cover::Shrink,
    ];

    pub fn name(self) -> &'static str {
        match self {
            Cover::Bare => "none",
            Cover::Tape => "tape",
            Cover::Sleeve => "braided sleeve",
            Cover::Conduit => "corrugated conduit",
            Cover::Shrink => "heat-shrink tube",
        }
    }

    pub fn key(self) -> &'static str {
        match self {
            Cover::Bare => "none",
            Cover::Tape => "tape",
            Cover::Sleeve => "sleeve",
            Cover::Conduit => "conduit",
            Cover::Shrink => "shrink",
        }
    }

    pub fn of(key: &str) -> Option<Cover> {
        Cover::ALL.into_iter().find(|c| c.key() == key)
    }

    /// How thick it is as a rule (mm).
    pub fn usual(self) -> f64 {
        match self {
            Cover::Bare => 0.0,
            Cover::Tape => 0.3,
            Cover::Sleeve => 0.6,
            Cover::Conduit => 1.8,
            Cover::Shrink => 0.7,
        }
    }
}

/// A line of bundle.
#[derive(Clone, Debug, PartialEq)]
pub struct Line {
    pub spots: Vec<Spot>,
    /// From end to end; none: as short as its bends allow.
    pub length: Option<f64>,
    pub cover: Cover,
    pub thick: f64,
}

impl Line {
    pub fn new(spots: Vec<Spot>) -> Line {
        Line {
            spots,
            length: None,
            cover: Cover::Bare,
            thick: 0.0,
        }
    }
}

/// An end of a wire: the connector and its pin.
pub type Pin = (usize, String);

#[derive(Clone, Debug, PartialEq)]
pub struct Wire {
    pub name: String,
    pub ends: [Pin; 2],
    /// Its copper (mm²), and how thick it is with its insulation.
    pub size: f64,
    pub od: f64,
    pub colour: String,
}

/// Vehicle wire with a thin wall (FLRY-B, ISO 6722): its copper (mm²), how thick it is at the
/// most (mm), its resistance (mΩ/m at 20 °C) and weight (kg/km), as its makers tell.
#[allow(clippy::approx_constant)] // (3.14 is a resistance)
pub const WIRES: [(f64, f64, f64, f64); 12] = [
    (0.35, 1.4, 54.4, 4.5),
    (0.5, 1.6, 37.1, 6.6),
    (0.75, 1.9, 24.7, 9.0),
    (1.0, 2.1, 18.5, 11.0),
    (1.5, 2.4, 12.7, 16.0),
    (2.5, 3.0, 7.6, 26.0),
    (4.0, 3.7, 4.71, 42.0),
    (6.0, 4.3, 3.14, 61.0),
    (10.0, 5.8, 1.82, 105.0),
    (16.0, 7.0, 1.16, 160.0),
    (25.0, 8.7, 0.743, 250.0),
    (35.0, 10.4, 0.527, 350.0),
];

/// The colours of wires by their letters (IEC 60757), and as they are drawn.
pub const COLOURS: [(&str, [u8; 3]); 13] = [
    ("BK", [40, 40, 42]),
    ("BN", [122, 78, 45]),
    ("RD", [206, 44, 44]),
    ("OG", [238, 130, 36]),
    ("YE", [240, 205, 40]),
    ("GN", [52, 148, 72]),
    ("BU", [45, 98, 200]),
    ("VT", [128, 72, 170]),
    ("GY", [140, 144, 150]),
    ("WH", [245, 245, 245]),
    ("PK", [240, 150, 180]),
    ("TQ", [50, 180, 180]),
    ("GNYE", [150, 190, 50]),
];

/// A colour by its letters; of two (`RD/BK`) the first.
pub fn colour(name: &str) -> Option<[u8; 3]> {
    let first = name.split(['/', '-']).next().unwrap_or("").trim();
    let found = COLOURS.iter().find(|c| c.0.eq_ignore_ascii_case(first));
    found.map(|c| c.1)
}

/// How thick a wire of so much copper is as a rule: that of the nearest size not below it, or
/// as thick as its copper and a wall of it.
pub fn usual_od(size: f64) -> f64 {
    let fits = WIRES.iter().find(|w| w.0 >= size - 1e-9);
    fits.map_or(
        1.45 * (4.0 * size / std::f64::consts::PI).sqrt() + 1.0,
        |w| w.1,
    )
}

impl Wire {
    /// What a metre of it has against a current (mΩ), and what it weighs (g): by the table, else
    /// by its copper.
    fn per_metre(&self) -> (f64, f64) {
        match WIRES.iter().find(|w| (w.0 - self.size).abs() < 1e-9) {
            Some(w) => (w.2, w.3),
            None => {
                let size = self.size.max(1e-6);
                let round = 0.25 * std::f64::consts::PI * self.od * self.od;
                (
                    18.5 / size,
                    8.96 * size + 1.4 * (round - 1.3 * size).max(0.0),
                )
            }
        }
    }
}

/// How thick so many wires are when they are bound together.
pub fn bundle(wires: &[f64]) -> f64 {
    let mut all = wires.to_vec();
    all.sort_by(|a, b| b.total_cmp(a));
    match all[..] {
        [] => 0.0,
        [one] => one,
        _ => {
            // (round wires laid by hand leave about three tenths of the room empty)
            let area: f64 = all.iter().map(|d| d * d).sum();
            (1.2 * area.sqrt()).max(all[0] + all[1])
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Harness {
    pub plugs: Vec<Plug>,
    pub lines: Vec<Line>,
    pub wires: Vec<Wire>,
    /// How many times as thick as the bundle its least bend radius is.
    pub bend: f64,
    /// How far bundles go straight from connectors.
    pub straight: f64,
    /// What is added to a wire at each of its ends, for stripping and crimping.
    pub allowance: f64,
    /// And all along it, in percent.
    pub slack: f64,
}

impl Default for Harness {
    fn default() -> Self {
        Harness {
            plugs: Vec::new(),
            lines: Vec::new(),
            wires: Vec::new(),
            bend: 4.0,
            straight: 10.0,
            allowance: 15.0,
            slack: 3.0,
        }
    }
}

/// How thick a bundle without wires is drawn.
const EMPTY: f64 = 4.0;

fn v3(p: [f64; 3]) -> Vec3 {
    Vec3::new(p[0], p[1], p[2])
}

fn unit(v: Vec3) -> Vec3 {
    v * (1.0 / v.length().max(1e-300))
}

fn told<T>(at: Vec3, what: impl Into<String>) -> Result<T, Wrong> {
    Err(Wrong {
        what: what.into(),
        at,
    })
}

/// The sources as they lie in the space of the harness.
#[derive(Default)]
pub struct Around {
    pub parts: HashMap<usize, Part>,
    pub places: HashMap<usize, Xform>,
}

/// Where three or more bundles meet, a connector sits or a bundle ends.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Is {
    Plug(usize),
    /// The number of the branching.
    Fork(usize),
    End,
}

#[derive(Clone, Copy, Debug)]
pub struct Node {
    pub is: Is,
    pub at: Vec3,
}

/// A stretch of bundle between two nodes: the same wires all along it.
#[derive(Clone, Debug)]
pub struct Segment {
    pub line: usize,
    /// Where on its line it begins and ends.
    pub span: [f64; 2],
    pub ends: [usize; 2],
    pub wires: Vec<usize>,
    /// How thick its wires are together, and with its cover.
    pub d: f64,
    pub od: f64,
}

impl Segment {
    pub fn length(&self) -> f64 {
        self.span[1] - self.span[0]
    }
}

/// The way of a wire: the segments it goes along, and how long it is cut.
#[derive(Clone, Debug)]
pub struct Path {
    pub along: Vec<usize>,
    pub long: f64,
    pub cut: f64,
}

/// A harness laid.
pub struct Laid {
    /// The lines laid: those with two stops or more.
    pub lines: Vec<usize>,
    pub rods: Vec<Arc<Rod>>,
    /// How much of each line its connectors take at its ends.
    pub inside: Vec<[f64; 2]>,
    pub nodes: Vec<Node>,
    pub segments: Vec<Segment>,
    /// Of each wire its way; none where its connectors are not joined.
    pub paths: Vec<Option<Path>>,
    /// Where each connector sits, and the way its wires leave.
    pub seats: Vec<(Vec3, Vec3)>,
    /// The segments bent tighter than they may be: the radius they have and where.
    pub tight: Vec<(usize, f64, Vec3)>,
}

/// The lines as graph: nodes, and the stretches between them.
type Net = (Vec<Node>, Vec<Segment>);

/// Where a line's ends lie on earlier lines.
type Anchors = [Option<(usize, f64)>; 2];

impl Harness {
    /// The sources it holds, to number them anew.
    pub fn sources_mut(&mut self) -> impl Iterator<Item = &mut usize> {
        let plugs = self.plugs.iter_mut().filter_map(|p| match &mut p.seat {
            Seat::Free { .. } => None,
            Seat::On { from, .. } | Seat::Opening(from, _) => Some(from),
        });
        let clips = self.lines.iter_mut().flat_map(|l| l.spots.iter_mut());
        plugs.chain(clips.filter_map(|s| match s {
            Spot::Clip(k, _) => Some(k),
            _ => None,
        }))
    }

    pub fn edges_mut(&mut self) -> impl Iterator<Item = (usize, &mut EdgeRef)> {
        let plugs = self.plugs.iter_mut().filter_map(|p| match &mut p.seat {
            Seat::Opening(k, e) => Some((*k, e)),
            _ => None,
        });
        let clips = self.lines.iter_mut().flat_map(|l| l.spots.iter_mut());
        plugs.chain(clips.filter_map(|s| match s {
            Spot::Clip(k, e) => Some((*k, e)),
            _ => None,
        }))
    }

    pub fn values_mut(&mut self) -> Vec<(&'static str, &mut f64)> {
        vec![
            ("Bend radius, times the bundle", &mut self.bend),
            ("Straight from connectors", &mut self.straight),
            ("Added at each end of a wire", &mut self.allowance),
            ("Added along a wire (%)", &mut self.slack),
        ]
    }

    /// A name no connector has: X1, X2…
    pub fn free_name(&self) -> String {
        let taken = |n: &String| self.plugs.iter().any(|p| p.name == *n);
        let mut names = (1..).map(|k| format!("X{k}"));
        names.find(|n| !taken(n)).unwrap_or_default()
    }

    /// Takes a connector out with the wires on it; bundles end where it was.
    pub fn take_out(&mut self, plug: usize, seats: &[(Vec3, Vec3)]) {
        if plug >= self.plugs.len() {
            return;
        }
        self.plugs.remove(plug);
        self.wires.retain(|w| w.ends.iter().all(|e| e.0 != plug));
        for w in &mut self.wires {
            (w.ends.iter_mut())
                .filter(|e| e.0 > plug)
                .for_each(|e| e.0 -= 1);
        }
        for s in self.lines.iter_mut().flat_map(|l| l.spots.iter_mut()) {
            match s {
                Spot::Plug(k) if *k == plug => {
                    let at = seats.get(plug).map_or(Vec3::ZERO, |s| s.0);
                    *s = Spot::At([at.x, at.y, at.z]);
                }
                Spot::Plug(k) if *k > plug => *k -= 1,
                _ => {}
            }
        }
    }

    /// Joins the pins of two connectors one by one.
    pub fn join(&mut self, a: usize, b: usize, size: f64, colour: &str) -> usize {
        let n = self.plugs[a].pins.min(self.plugs[b].pins);
        let mut made = 0;
        for k in 1..=n {
            let pin = k.to_string();
            let held = |p: usize| {
                let on = |w: &Wire| w.ends.iter().any(|e| e.0 == p && e.1 == pin);
                self.wires.iter().any(on)
            };
            if held(a) || held(b) {
                continue;
            }
            self.wires.push(Wire {
                name: self.wire_name(),
                ends: [(a, pin.clone()), (b, pin.clone())],
                size,
                od: usual_od(size),
                colour: colour.into(),
            });
            made += 1;
        }
        made
    }

    /// A name no wire has: W1, W2…
    pub fn wire_name(&self) -> String {
        let taken = |n: &String| self.wires.iter().any(|w| w.name == *n);
        let mut names = (self.wires.len() + 1..).map(|k| format!("W{k}"));
        names.find(|n| !taken(n)).unwrap_or_default()
    }

    /// Where the connectors sit.
    pub fn seats(&self, a: &Around) -> Result<Vec<(Vec3, Vec3)>, Wrong> {
        let of = |p: &Plug| match &p.seat {
            Seat::Free { at, way } => Ok((v3(*at), unit(v3(*way)))),
            Seat::On { from, at, way } => match a.places.get(from) {
                Some(x) => Ok((x.point(v3(*at)), unit(x.dir(v3(*way))))),
                None => told(
                    Vec3::ZERO,
                    format!("the body the connector '{}' sits on is missing", p.name),
                ),
            },
            Seat::Opening(k, e) => {
                let o = (a.parts.get(k)).and_then(|part| opening(part, e.resolve(part)?));
                match o {
                    Some(o) => Ok((o.at, o.way)),
                    None => told(
                        Vec3::ZERO,
                        format!(
                            "the opening the connector '{}' sits in is no longer found",
                            p.name
                        ),
                    ),
                }
            }
        };
        self.plugs.iter().map(of).collect()
    }

    /// The bundles from connector to connector: from the first to the one farthest from it, and
    /// from it to the others.
    pub fn lay_all(&mut self, a: &Around) -> Result<(), Wrong> {
        let seats = self.seats(a)?;
        let n = seats.len();
        if n < 2 {
            return told(Vec3::ZERO, "two connectors are needed");
        }
        let far = |i: usize, j: usize| (seats[i].0 - seats[j].0).length();
        let pairs = (0..n).flat_map(|i| (i + 1..n).map(move |j| (i, j)));
        let (i, j) =
            (pairs.max_by(|x, y| far(x.0, x.1).total_cmp(&far(y.0, y.1)))).unwrap_or((0, 1));
        self.lines = vec![Line::new(vec![Spot::Plug(i), Spot::Plug(j)])];
        let mut lines = vec![self.rough(&self.lines[0], &seats, a, &[])?.0];
        // what bundles can branch off: a line without what is at its connectors
        let room = |h: &Harness, line: &[Vec3], plugs: [Option<usize>; 2]| {
            let take = plugs.map(|p| p.map_or(0.0, |p| h.plugs[p].inside() + 2.0 * h.straight));
            let long = length(line);
            // (of a short one its middle)
            let k = (0.45 * long / take[0].max(take[1]).max(1e-9)).min(1.0);
            let (from, to) = (take[0] * k, long - take[1] * k);
            let mut out = vec![along(line, from)];
            let mut s = 0.0;
            for w in line.windows(2) {
                s += (w[1] - w[0]).length();
                if s > from && s < to {
                    out.push(w[1]);
                }
            }
            out.push(along(line, to));
            out
        };
        let mut free = vec![room(self, &lines[0], [Some(i), Some(j)])];
        for k in (0..n).filter(|k| *k != i && *k != j) {
            // (it leaves its connector along its way first: from there the nearest)
            let p = seats[k].0 + seats[k].1 * (self.plugs[k].inside() + self.straight);
            // (a branch only where it is much nearer than the trunk: wires would go a long way round)
            let near = free.iter().enumerate().map(|(i, l)| {
                let q = nearest_on(l, p).1;
                let off = (q - p).length();
                (if i == 0 { off } else { 2.0 * off }, q)
            });
            let best = near.min_by(|x, y| x.0.total_cmp(&y.0));
            let q = best.map_or(p, |b| b.1);
            self.lines
                .push(Line::new(vec![Spot::On([q.x, q.y, q.z]), Spot::Plug(k)]));
            let line = self
                .rough(&self.lines[self.lines.len() - 1], &seats, a, &lines)?
                .0;
            free.push(room(self, &line, [None, Some(k)]));
            lines.push(line);
        }
        Ok(())
    }

    /// How a line is held, its ends on earlier ones put there; where on those they lie.
    fn held(
        &self,
        l: &Line,
        seats: &[(Vec3, Vec3)],
        a: &Around,
        on: &dyn Fn(Vec3) -> Option<(usize, f64, Vec3)>,
    ) -> Result<(Held, Anchors, [f64; 2]), Wrong> {
        let n = l.spots.len();
        let mut through = Vec::new();
        let mut ways = [None; 2];
        let mut anchors = [None; 2];
        let mut inside = [0.0; 2];
        for (i, s) in l.spots.iter().enumerate() {
            let end = match i {
                0 => Some(0),
                i if i + 1 == n => Some(1),
                _ => None,
            };
            let at = match s {
                Spot::At(p) => v3(*p),
                Spot::Clip(k, e) => {
                    let o = (a.parts.get(k)).and_then(|part| opening(part, e.resolve(part)?));
                    match o {
                        Some(o) => o.at,
                        None => return told(Vec3::ZERO, "a clip is no longer found"),
                    }
                }
                Spot::Plug(k) => {
                    let Some(seat) = seats.get(*k) else {
                        return told(Vec3::ZERO, "a connector is missing");
                    };
                    let Some(e) = end else {
                        return told(seat.0, "a bundle meets connectors only at its ends");
                    };
                    ways[e] = Some(if e == 0 { seat.1 } else { seat.1 * -1.0 });
                    inside[e] = self.plugs[*k].inside();
                    seat.0
                }
                Spot::On(p) => {
                    let p = v3(*p);
                    let Some(e) = end else {
                        return told(p, "a bundle lies on another only at its ends");
                    };
                    let Some((line, s, q)) = on(p) else {
                        return told(p, "there is no bundle before it to branch off");
                    };
                    anchors[e] = Some((line, s));
                    q
                }
            };
            through.push(at);
        }
        if anchors.iter().all(Option::is_some) {
            return told(through[0], "bundles that meet at both ends make a ring");
        }
        if let Some(w) = through.windows(2).find(|w| (w[1] - w[0]).length() < 1e-3) {
            return told(w[0], "two stops lie on one another");
        }
        let held = Held {
            through,
            out: ways[0],
            into: ways[1],
            straight: inside.map(|i| i + self.straight.max(0.0)),
        };
        Ok((held, anchors, inside))
    }

    /// A line roughly, where the lines before it lie as `before`.
    fn rough(
        &self,
        l: &Line,
        seats: &[(Vec3, Vec3)],
        a: &Around,
        before: &[Vec<Vec3>],
    ) -> Result<(Vec<Vec3>, Anchors), Wrong> {
        let on = |p: Vec3| nearest_line(before.iter().map(|b| &b[..]), p);
        let (held, anchors, _) = self.held(l, seats, a, &on)?;
        Ok((smooth(&held), anchors))
    }

    /// Nodes and the stretches between them: of each line its length, its places (`at`) and
    /// where it hangs on others.
    fn net(
        &self,
        lines: &[&Line],
        long: &[f64],
        anchors: &[Anchors],
        at: &dyn Fn(usize, f64) -> Vec3,
    ) -> Net {
        let mut nodes: Vec<Node> = Vec::new();
        // the nodes on each line
        let mut on: Vec<Vec<(f64, usize)>> = vec![Vec::new(); lines.len()];
        let mut plugs: HashMap<usize, usize> = HashMap::new();
        let mut forks = 0;
        for (i, l) in lines.iter().enumerate() {
            for (e, s) in [(0, 0.0), (1, long[i])] {
                let spot = if e == 0 {
                    l.spots.first()
                } else {
                    l.spots.last()
                };
                let node = match (spot, anchors[i][e]) {
                    (_, Some((j, s))) => {
                        let near = on[j].iter().find(|n| (n.0 - s).abs() < 0.5).map(|n| n.1);
                        match near {
                            Some(n) => {
                                if nodes[n].is == Is::End {
                                    nodes[n].is = Is::Fork(forks);
                                    forks += 1;
                                }
                                n
                            }
                            None => {
                                nodes.push(Node {
                                    is: Is::Fork(forks),
                                    at: at(j, s),
                                });
                                forks += 1;
                                on[j].push((s, nodes.len() - 1));
                                nodes.len() - 1
                            }
                        }
                    }
                    (Some(Spot::Plug(k)), _) => *plugs.entry(*k).or_insert_with(|| {
                        nodes.push(Node {
                            is: Is::Plug(*k),
                            at: at(i, s),
                        });
                        nodes.len() - 1
                    }),
                    _ => {
                        nodes.push(Node {
                            is: Is::End,
                            at: at(i, s),
                        });
                        nodes.len() - 1
                    }
                };
                on[i].push((s, node));
            }
        }
        let mut segments = Vec::new();
        for (line, on) in on.iter_mut().enumerate() {
            on.sort_by(|a, b| a.0.total_cmp(&b.0));
            for w in on.windows(2).filter(|w| w[1].0 - w[0].0 > 1e-9) {
                segments.push(Segment {
                    line,
                    span: [w[0].0, w[1].0],
                    ends: [w[0].1, w[1].1],
                    wires: Vec::new(),
                    d: 0.0,
                    od: 0.0,
                });
            }
        }
        (nodes, segments)
    }

    /// Leads the wires along the shortest ways, and tells how thick the stretches are.
    fn wire_up(&self, lines: &[&Line], (nodes, segments): &mut Net) -> Vec<Option<Path>> {
        let node_of = |p: usize| nodes.iter().position(|n| n.is == Is::Plug(p));
        // from each connector wires begin at: how far every node is, and by which stretch
        let mut known: HashMap<usize, Vec<(f64, Option<usize>)>> = HashMap::new();
        let mut paths = Vec::new();
        for (k, w) in self.wires.iter().enumerate() {
            let [Some(a), Some(b)] = [&w.ends[0], &w.ends[1]].map(|e| node_of(e.0)) else {
                paths.push(None);
                continue;
            };
            let far = known
                .entry(a)
                .or_insert_with(|| reach(a, nodes.len(), segments));
            if !far[b].0.is_finite() {
                paths.push(None);
                continue;
            }
            let (mut at, mut along) = (b, Vec::new());
            while let Some(s) = far[at].1 {
                along.push(s);
                let e = segments[s].ends;
                at = if e[0] == at { e[1] } else { e[0] };
            }
            along.reverse();
            let long = far[b].0;
            paths.push(Some(Path {
                cut: (long + 2.0 * self.allowance) * (1.0 + 0.01 * self.slack),
                long,
                along,
            }));
            for s in &paths[k]
                .as_ref()
                .map_or(Vec::new(), |p: &Path| p.along.clone())
            {
                segments[*s].wires.push(k);
            }
        }
        for s in segments.iter_mut() {
            let d: Vec<f64> = s.wires.iter().map(|w| self.wires[*w].od).collect();
            s.d = bundle(&d);
            let d = if s.d > 0.0 { s.d } else { EMPTY };
            s.od = d + 2.0 * lines[s.line].thick.max(0.0);
        }
        paths
    }

    /// Lays all of it.
    pub fn lay(&self, a: &Around) -> Result<Laid, Wrong> {
        let seats = self.seats(a)?;
        let sound = |p: &Plug| p.pitch > 0.0 && p.long >= 0.0 && p.pins < 10_000;
        if let Some(k) = self.plugs.iter().position(|p| !sound(p)) {
            return told(seats[k].0, "a connector needs a pitch and a length");
        }
        if !(self.bend > 0.0 && self.bend < 1e3) {
            return told(Vec3::ZERO, "the bend radius is some times the bundle");
        }
        if let Some(w) = self.wires.iter().find(|w| w.od.is_nan() || w.od <= 0.0) {
            return told(
                Vec3::ZERO,
                format!("the wire '{}' needs a thickness", w.name),
            );
        }
        // (a line being drawn has one stop at first)
        let lines: Vec<&Line> = self.lines.iter().filter(|l| l.spots.len() > 1).collect();
        // roughly first: which wires lie in which line, and so how thick the lines are
        let mut rough: Vec<Vec<Vec3>> = Vec::new();
        let mut anchors: Vec<Anchors> = Vec::new();
        for l in &lines {
            let (line, on) = self.rough(l, &seats, a, &rough)?;
            rough.push(line);
            anchors.push(on);
        }
        let long: Vec<f64> = rough.iter().map(|l| length(l)).collect();
        let place = |i: usize, s: f64| along(&rough[i], s);
        let mut net = self.net(&lines, &long, &anchors, &place);
        self.wire_up(&lines, &mut net);
        let thick = |i: usize| {
            let of = net.1.iter().filter(|s| s.line == i);
            of.map(|s| s.od).fold(0.0, f64::max)
        };
        let radii: Vec<f64> = (0..lines.len())
            .map(|i| self.bend * thick(i).max(0.5))
            .collect();
        // then as they lie, each after those it hangs on
        let mut rods: Vec<Arc<Rod>> = Vec::new();
        let mut inside = Vec::new();
        for (i, l) in lines.iter().enumerate() {
            let which = anchors[i];
            let on = |p: Vec3| {
                // (the line it was clicked on, wherever that lies now)
                let end = [l.spots.first(), l.spots.last()]
                    .iter()
                    .position(|s| matches!(s, Some(Spot::On(q)) if v3(*q) == p))?;
                let (j, _) = which[end]?;
                let (s, q) = rods[j].nearest(p);
                Some((j, s, q))
            };
            let (held, on, took) = self.held(l, &seats, a, &on)?;
            let middle = held.through[held.through.len() / 2];
            let rod = match laid_line(&held, radii[i], l.length) {
                Ok(r) => r,
                Err(RodError::TooShort) => return told(middle, "a bundle is too short to reach"),
                Err(RodError::Points) => {
                    return told(middle, "its ends lie too near to each other")
                }
                Err(RodError::NoRest) => {
                    return told(middle, "no shape of rest was found for a bundle")
                }
            };
            anchors[i] = on;
            inside.push(took);
            rods.push(rod);
        }
        let long: Vec<f64> = rods.iter().map(|r| r.length).collect();
        let place = |i: usize, s: f64| rods[i].along(s).0;
        let mut net = self.net(&lines, &long, &anchors, &place);
        let paths = self.wire_up(&lines, &mut net);
        let (nodes, segments) = net;
        let tight = (segments.iter().enumerate())
            .filter_map(|(k, s)| {
                let (r, at) = rods[s.line].tightest_in(s.span);
                (r < self.bend * s.od * (1.0 - 2e-2)).then_some((k, r, at))
            })
            .collect();
        let all = self.lines.iter().enumerate();
        Ok(Laid {
            lines: all.filter(|l| l.1.spots.len() > 1).map(|l| l.0).collect(),
            rods,
            inside,
            nodes,
            segments,
            paths,
            seats,
            tight,
        })
    }

    pub fn made(&self, from: &[Source]) -> Result<Arc<Made>, String> {
        if let Some(m) = self.known(from) {
            return m;
        }
        let made = self.make(from).map(Arc::new);
        let mut last = LAST.lock().unwrap_or_else(|e| e.into_inner());
        if last.len() >= 8 {
            drop(last.remove(0));
        }
        last.push((from.to_vec(), self.clone(), made.clone()));
        made
    }

    /// The pieces where they are remembered: they cost nothing then.
    pub fn known(&self, from: &[Source]) -> Option<Result<Arc<Made>, String>> {
        let mut last = LAST.lock().unwrap_or_else(|e| e.into_inner());
        let k = last.iter().position(|k| k.0 == from && k.1 == *self)?;
        last[k..].rotate_left(1);
        last.last().map(|k| k.2.clone())
    }

    /// The sources as they lie.
    pub fn around(&self, from: &[Source]) -> Result<Around, String> {
        let mut out = Around::default();
        let mut needed = self.clone();
        for k in needed.sources_mut() {
            let s = (from.get(*k)).ok_or("the body of an opening is missing")?;
            out.places.insert(*k, s.of.xf);
        }
        for (k, _) in needed.edges_mut() {
            if let std::collections::hash_map::Entry::Vacant(e) = out.parts.entry(k) {
                e.insert(from[k].part()?);
            }
        }
        Ok(out)
    }

    fn make(&self, from: &[Source]) -> Result<Made, String> {
        let around = self.around(from)?;
        let laid = self.lay(&around).map_err(|w| w.what)?;
        let housings = (self.plugs.par_iter().zip(&laid.seats))
            .enumerate()
            .filter(|(_, (p, _))| p.look != Look::Bare)
            .map(|(k, (p, s))| Ok((Piece::Plug(k), housing(p, *s)?)))
            .collect::<Result<Vec<_>, String>>()?;
        let of = |k: usize| laid.solid(k).map(|p| (Piece::Bundle(k), p));
        let bundles = (0..laid.segments.len())
            .into_par_iter()
            .map(of)
            .collect::<Result<Vec<_>, String>>()?;
        let solids: Vec<(Piece, Part)> = bundles.into_iter().chain(housings).collect();
        if solids.is_empty() {
            return Err("a harness needs a connector or a bundle".into());
        }
        Ok(Made {
            rows: self.rows(&laid),
            laid,
            solids,
        })
    }

    /// The parts list: connectors by their part, wire by size and colour, what is put round
    /// bundles.
    pub fn rows(&self, laid: &Laid) -> Vec<Row> {
        let mut rows: Vec<Row> = Vec::new();
        let mut add =
            |what: What, long: f64, at: Piece| match rows.iter_mut().find(|r| r.what == what) {
                Some(r) => {
                    r.count += 1;
                    r.long += long;
                    if r.pieces.last() != Some(&at) {
                        r.pieces.push(at);
                    }
                }
                None => rows.push(Row {
                    what,
                    count: 1,
                    long,
                    pieces: vec![at],
                }),
            };
        for (k, p) in self.plugs.iter().enumerate() {
            let what = What::Plug {
                part: p.part.clone(),
                pins: p.pins,
            };
            add(what, 0.0, Piece::Plug(k));
        }
        for (w, path) in self.wires.iter().zip(&laid.paths) {
            let Some(path) = path else { continue };
            let what = What::Wire {
                size: w.size,
                colour: w.colour.to_uppercase(),
            };
            let at = path.along.first().copied().unwrap_or(0);
            add(what, path.cut, Piece::Bundle(at));
        }
        for (k, s) in laid.segments.iter().enumerate() {
            let cover = self.cover(laid, s);
            if cover == Cover::Bare {
                continue;
            }
            // (they come for whole millimetres of bundle)
            let d = if s.d > 0.0 { s.d } else { EMPTY };
            let what = What::Cover {
                cover,
                d: d.ceil() as usize,
            };
            add(what, laid.seen(k), Piece::Bundle(k));
        }
        let place = |w: &What| match w {
            What::Plug { .. } => (0, 0.0),
            What::Wire { size, .. } => (1, *size),
            What::Cover { d, .. } => (2, *d as f64),
        };
        rows.sort_by(|a, b| {
            let (x, y) = (place(&a.what), place(&b.what));
            x.0.cmp(&y.0).then(x.1.total_cmp(&y.1))
        });
        rows
    }

    /// What is put round a stretch.
    fn cover(&self, laid: &Laid, s: &Segment) -> Cover {
        let of = laid.lines.get(s.line).and_then(|l| self.lines.get(*l));
        of.map_or(Cover::Bare, |l| l.cover)
    }

    /// Spread out flat with its tables: the wires, each connector's pins, the bundles, the parts.
    pub fn board(&self, laid: &Laid) -> Board {
        let n = crate::expr::show;
        let stand = |at: &Node| match at.is {
            Is::Plug(k) => {
                let p = &self.plugs[k];
                Stand {
                    name: p.name.clone(),
                    note: p.part.clone(),
                    housing: Some(match p.look {
                        Look::Bare => [0.0; 2],
                        _ => [p.long, p.size()[0]],
                    }),
                }
            }
            _ => Stand {
                name: match at.is {
                    Is::End => String::new(),
                    _ => self.node_name(at),
                },
                ..Stand::default()
            },
        };
        let stretch = |(k, s): (usize, &Segment)| Stretch {
            ends: s.ends,
            long: laid.seen(k),
            d: s.od,
            wires: s.wires.len(),
            cover: match self.cover(laid, s) {
                Cover::Bare => String::new(),
                c => c.name().to_uppercase(),
            },
        };
        let mut tables = Vec::new();
        let list = self.wire_rows(laid);
        if !list.is_empty() {
            let row = |r: &WireRow| {
                let cut = r.cut.map_or("-".into(), |c| format!("{c:.0}"));
                let [a, b] = r.ends.clone();
                vec![r.name.clone(), a, b, n(r.size), r.colour.clone(), cut]
            };
            tables.push(Listed {
                title: "WIRES".into(),
                cols: vec![
                    ("WIRE", 20.0, false),
                    ("FROM", 22.0, false),
                    ("TO", 22.0, false),
                    ("MM²", 12.0, true),
                    ("COLOR", 18.0, true),
                    ("CUT", 16.0, true),
                ],
                rows: list.iter().map(row).collect(),
            });
        }
        for (k, p) in self.plugs.iter().enumerate() {
            let mut pins: Vec<(String, Vec<String>)> = Vec::new();
            for w in &self.wires {
                for e in 0..2 {
                    if w.ends[e].0 != k {
                        continue;
                    }
                    let other = self.pin(&w.ends[1 - e]);
                    let (pin, colour) = (w.ends[e].1.clone(), w.colour.to_uppercase());
                    pins.push((
                        pin.clone(),
                        vec![pin, w.name.clone(), n(w.size), colour, other],
                    ));
                }
            }
            if pins.is_empty() {
                continue;
            }
            // (by number where they are numbers)
            pins.sort_by(|a, b| match (a.0.parse::<u32>(), b.0.parse::<u32>()) {
                (Ok(x), Ok(y)) => x.cmp(&y),
                _ => a.0.cmp(&b.0),
            });
            let part = match p.part.is_empty() {
                true => String::new(),
                false => format!("  {}", p.part),
            };
            tables.push(Listed {
                title: format!("{}{part}  ({} PINS)", p.name, p.pins),
                cols: vec![
                    ("PIN", 11.0, true),
                    ("WIRE", 20.0, false),
                    ("MM²", 12.0, true),
                    ("COLOR", 18.0, true),
                    ("TO", 22.0, false),
                ],
                rows: pins.into_iter().map(|p| p.1).collect(),
            });
        }
        let row = |r: &Row| {
            let [what, long, _] = r.on_sheet();
            vec![r.count.to_string(), what, long]
        };
        tables.push(Listed {
            title: "PARTS".into(),
            cols: vec![
                ("QTY", 10.0, true),
                ("PART", 62.0, false),
                ("LENGTH", 18.0, true),
            ],
            rows: self.rows(laid).iter().map(row).collect(),
        });
        Board {
            stands: laid.nodes.iter().map(stand).collect(),
            stretches: laid.segments.iter().enumerate().map(stretch).collect(),
            tables,
        }
    }

    /// What a wire's end is called: `X1:3`.
    pub fn pin(&self, e: &Pin) -> String {
        let plug = self.plugs.get(e.0).map_or("?", |p| p.name.as_str());
        format!("{plug}:{}", e.1)
    }

    /// The wire list: for each its name, ends, size, colour, and how long it is cut.
    pub fn wire_rows(&self, laid: &Laid) -> Vec<WireRow> {
        (self.wires.iter().zip(&laid.paths))
            .map(|(w, p)| {
                let (ohm, gram) = w.per_metre();
                WireRow {
                    name: w.name.clone(),
                    ends: [self.pin(&w.ends[0]), self.pin(&w.ends[1])],
                    size: w.size,
                    colour: w.colour.to_uppercase(),
                    cut: p.as_ref().map(|p| p.cut),
                    ohm: p.as_ref().map(|p| 1e-3 * p.cut * ohm),
                    gram: p.as_ref().map(|p| 1e-3 * p.cut * gram),
                }
            })
            .collect()
    }

    /// What a node is called: a connector by its name, a branching by its number.
    pub fn node_name(&self, n: &Node) -> String {
        match n.is {
            Is::Plug(k) => self.plugs[k].name.clone(),
            Is::Fork(k) => format!("S{}", k + 1),
            Is::End => "-".into(),
        }
    }

    /// Two pins used twice by wires, or one that its connector does not have.
    pub fn doubts(&self) -> Vec<Doubt> {
        let mut out = Vec::new();
        let mut seen: HashMap<(usize, String), usize> = HashMap::new();
        for (k, w) in self.wires.iter().enumerate() {
            for e in &w.ends {
                let pins = self.plugs.get(e.0).map_or(0, |p| p.pins);
                if e.1.parse::<usize>().is_ok_and(|n| n == 0 || n > pins) {
                    out.push(Doubt::NoPin(k, self.pin(e)));
                }
                if seen.insert((e.0, e.1.clone()), k).is_some() {
                    out.push(Doubt::Twice(self.pin(e)));
                }
            }
            if w.ends[0] == w.ends[1] {
                out.push(Doubt::Itself(k));
            }
        }
        out
    }
}

/// What looks wrong in the wire list.
#[derive(Clone, Debug, PartialEq)]
pub enum Doubt {
    /// A wire goes to a pin its connector does not have.
    NoPin(usize, String),
    /// Several wires on one pin.
    Twice(String),
    /// A wire from a pin to the same.
    Itself(usize),
}

/// The line of `all` nearest to `p`: which, how far along it, and where.
fn nearest_line<'a>(all: impl Iterator<Item = &'a [Vec3]>, p: Vec3) -> Option<(usize, f64, Vec3)> {
    let near = all.enumerate().map(|(i, l)| {
        let (s, q) = nearest_on(l, p);
        ((q - p).length(), i, s, q)
    });
    let best = near.min_by(|a, b| a.0.total_cmp(&b.0))?;
    Some((best.1, best.2, best.3))
}

fn length(l: &[Vec3]) -> f64 {
    l.windows(2).map(|w| (w[1] - w[0]).length()).sum()
}

fn along(l: &[Vec3], mut s: f64) -> Vec3 {
    for w in l.windows(2) {
        let d = (w[1] - w[0]).length();
        if s <= d {
            return w[0] + (w[1] - w[0]) * (s / d.max(1e-300)).clamp(0.0, 1.0);
        }
        s -= d;
    }
    l.last().copied().unwrap_or(Vec3::ZERO)
}

/// How far all nodes are from `a`, and by which stretch they are come to (Dijkstra).
fn reach(a: usize, nodes: usize, segments: &[Segment]) -> Vec<(f64, Option<usize>)> {
    let mut far = vec![(f64::INFINITY, None); nodes];
    let mut done = vec![false; nodes];
    far[a].0 = 0.0;
    loop {
        let open = (0..nodes).filter(|i| !done[*i] && far[*i].0.is_finite());
        let Some(i) = open.min_by(|x, y| far[*x].0.total_cmp(&far[*y].0)) else {
            return far;
        };
        done[i] = true;
        for (k, s) in segments.iter().enumerate() {
            let to = match s.ends {
                [x, y] if x == i => y,
                [x, y] if y == i => x,
                _ => continue,
            };
            let d = far[i].0 + s.length();
            if d < far[to].0 {
                far[to] = (d, Some(k));
            }
        }
    }
}

type Kept = (Held, f64, Option<f64>, Result<Arc<Rod>, RodError>);
/// The lines worked out last: while one is dragged the others stay.
static RODS: Mutex<Vec<Kept>> = Mutex::new(Vec::new());

fn laid_line(held: &Held, radius: f64, long: Option<f64>) -> Result<Arc<Rod>, RodError> {
    let same = |k: &Kept| k.0 == *held && k.1 == radius && k.2 == long;
    {
        let kept = RODS.lock().unwrap_or_else(|e| e.into_inner());
        if let Some(k) = kept.iter().find(|k| same(k)) {
            return k.3.clone();
        }
    }
    let made = match long {
        None => shortest(held, radius, None).map(|r| Arc::new(r.0)),
        Some(l) => rest(held, l, None, (0.25 * radius).max(l / 300.0)).map(Arc::new),
    };
    let mut kept = RODS.lock().unwrap_or_else(|e| e.into_inner());
    if kept.len() >= 256 {
        kept.drain(..64);
    }
    kept.push((held.clone(), radius, long, made.clone()));
    made
}

impl Laid {
    /// A stretch's own part of its line: without what is inside connectors.
    fn bare(&self, k: usize) -> [f64; 2] {
        let s = &self.segments[k];
        let (long, [a, b]) = (self.rods[s.line].length, self.inside[s.line]);
        [s.span[0].max(a), s.span[1].min(long - b)]
    }

    /// How long it is outside connectors.
    pub fn seen(&self, k: usize) -> f64 {
        let [a, b] = self.bare(k);
        (b - a).max(0.0)
    }

    /// The middle line of a stretch, outside connectors.
    pub fn line(&self, k: usize) -> Vec<Vec3> {
        let [a, b] = self.bare(k);
        let rod = &self.rods[self.segments[k].line];
        if b - a < 1e-6 {
            return Vec::new();
        }
        let mut out = vec![rod.along(a).0];
        let mut s = 0.0;
        for w in rod.points.windows(2) {
            s += (w[1] - w[0]).length();
            if s > a + 1e-6 && s < b - 1e-6 {
                out.push(w[1]);
            }
        }
        out.push(rod.along(b).0);
        out
    }

    /// The solid of a stretch, cut off where it leaves a thicker one.
    fn solid(&self, k: usize) -> Result<Part, String> {
        let s = &self.segments[k];
        let span = self.bare(k);
        if span[1] - span[0] < 1e-3 {
            return Err("a bundle is shorter than the connectors it joins".into());
        }
        let rod = &self.rods[s.line];
        let own = tube(rod, span, s.od, 0.0)?;
        // (what it branches off is there already)
        let mut out = own;
        for (e, n) in s.ends.iter().enumerate() {
            let hangs = matches!(self.nodes[*n].is, Is::Fork(_))
                && (e == 0 && s.span[0] < 1e-9 || e == 1 && s.span[1] > rod.length - 1e-9);
            if !hangs {
                continue;
            }
            let other = (self.segments.iter().enumerate())
                .filter(|(j, o)| *j != k && o.line < s.line && o.ends.contains(n))
                .max_by(|a, b| a.1.od.total_cmp(&b.1.od));
            let Some((_, o)) = other else { continue };
            // a short piece of it, straight past the place on both sides
            let at = self.rods[o.line].nearest(self.nodes[*n].at).0;
            let long = self.rods[o.line].length;
            let reach = 1.5 * (o.od + s.od);
            let piece = [(at - reach).max(0.0), (at + reach).min(long)];
            let cut = tube(&self.rods[o.line], piece, o.od, 0.0)
                .ok()
                .and_then(|t| boolean(&out, &t, BoolOp::Subtract).ok());
            // (left running into it where the two do not cut)
            out = cut.filter(|p| !p.faces.is_empty()).unwrap_or(out);
        }
        Ok(out)
    }
}

/// The housing of a connector sitting at a place, its wires leaving along the way there.
fn housing(p: &Plug, (at, way): (Vec3, Vec3)) -> Result<Part, String> {
    let odd = |e: nurbix_brep::profile::ProfileError| e.to_string();
    let side = match way.z.abs() < 0.9 {
        true => Vec3::new(0.0, 0.0, 1.0),
        false => Vec3::new(0.0, 1.0, 0.0),
    };
    // (its height to the side, its width across)
    let f = Frame::new(at, way, side.cross(way));
    let (sin, cos) = p.turn.to_radians().sin_cos();
    let f = Frame {
        x: f.x * cos + f.y * sin,
        y: f.y * cos - f.x * sin,
        ..f
    };
    let [w, h] = p.size();
    let front = 0.7 * p.long;
    let make = |k: f64, from: f64, long: f64| {
        let outline = match p.look {
            Look::Round => Profile::circle([0.0, 0.0], 0.5 * k * w),
            _ => {
                let (x, y) = (0.5 * k * w, 0.5 * k * h);
                let c = [[-x, -y], [x, -y], [x, y], [-x, y]];
                let side = |i: usize| Seg2::Line {
                    a: c[i],
                    b: c[(i + 1) % 4],
                };
                Profile {
                    outer: Loop2 {
                        segs: (0..4).map(side).collect(),
                    },
                    holes: Vec::new(),
                }
            }
        };
        let plane = Frame {
            o: f.o + f.z * from,
            ..f
        };
        extrude(&outline, &plane, long).map_err(odd)
    };
    if p.long < 1e-3 {
        return Err("a connector needs a pitch and a length".into());
    }
    let (a, b) = (make(1.0, 0.0, front)?, make(0.8, 0.0, p.long)?);
    boolean(&a, &b, BoolOp::Union).map_err(|e| e.to_string())
}

type Known = (Vec<Source>, Harness, Result<Arc<Made>, String>);
static LAST: Mutex<Vec<Known>> = Mutex::new(Vec::new());

/// What a solid of a harness is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Piece {
    Bundle(usize),
    Plug(usize),
}

pub struct Made {
    pub laid: Laid,
    pub solids: Vec<(Piece, Part)>,
    pub rows: Vec<Row>,
}

impl Made {
    /// All of them as one body.
    pub fn part(&self) -> Part {
        Part {
            faces: (self.solids.iter())
                .flat_map(|p| p.1.faces.iter().cloned())
                .collect(),
            ..Default::default()
        }
    }

    /// Places on the parts of a row, and how far its outside is at the most.
    pub fn places(&self, r: &Row, plugs: &[Plug]) -> Vec<(Vec3, f64)> {
        (r.pieces.iter())
            .map(|p| match p {
                Piece::Plug(k) => {
                    let (at, way) = self.laid.seats[*k];
                    let [w, h] = plugs[*k].size();
                    (at + way * (0.35 * plugs[*k].long), 0.51 * w.hypot(h))
                }
                Piece::Bundle(k) => {
                    let s = &self.laid.segments[*k];
                    let [a, b] = self.laid.bare(*k);
                    (self.laid.rods[s.line].along(0.5 * (a + b)).0, 0.52 * s.od)
                }
            })
            .collect()
    }
}

/// Parts that are alike.
#[derive(Clone, Debug, PartialEq)]
pub struct Row {
    pub what: What,
    /// How many; of wire and covers how many pieces.
    pub count: usize,
    /// How much of it altogether (mm).
    pub long: f64,
    pub pieces: Vec<Piece>,
}

#[derive(Clone, Debug, PartialEq)]
pub enum What {
    Plug { part: String, pins: usize },
    Wire { size: f64, colour: String },
    Cover { cover: Cover, d: usize },
}

impl Row {
    fn metres(&self) -> String {
        format!("{} m", crate::expr::show((0.1 * self.long).round() / 100.0))
    }

    /// What it is, in the language of the app: its name, its size and the sheet it is made
    /// after.
    pub fn text(&self) -> [String; 3] {
        use crate::i18n::{tf, tr};
        let n = crate::expr::show;
        match &self.what {
            What::Plug { part, pins } => {
                let what = match part.is_empty() {
                    true => tr("Connector").to_string(),
                    false => part.clone(),
                };
                [what, tf!("{} pins", pins), String::new()]
            }
            What::Wire { size, colour } => {
                let what = tr("Wire").to_string();
                let size = format!("{} mm² {colour}, {}", n(*size), self.metres());
                [what, size, String::new()]
            }
            What::Cover { cover, d } => {
                let name = tr(cover.name());
                let mut c = name.chars();
                let first = c.next().map(|f| f.to_uppercase().to_string());
                let what = format!("{}{}", first.unwrap_or_default(), c.as_str());
                [what, format!("Ø{d}, {}", self.metres()), String::new()]
            }
        }
    }

    /// The same for the table of a drawing: what it is, its length, its standard.
    pub fn on_sheet(&self) -> [String; 3] {
        let n = crate::expr::show;
        let long = n(self.long.round());
        match &self.what {
            What::Plug { part, pins } => {
                let part = if part.is_empty() { "CONNECTOR" } else { part };
                [format!("{part}, {pins} PINS"), String::new(), String::new()]
            }
            What::Wire { size, colour } => [
                format!("WIRE {} MM² {colour}", n(*size)),
                long,
                String::new(),
            ],
            What::Cover { cover, d } => {
                let what = format!("{} Ø{d}", cover.name().to_uppercase());
                [what, long, String::new()]
            }
        }
    }
}

/// A wire as it is listed.
#[derive(Clone, Debug, PartialEq)]
pub struct WireRow {
    pub name: String,
    pub ends: [String; 2],
    pub size: f64,
    pub colour: String,
    /// How long it is cut (mm), what it has against a current (mΩ) and what it weighs (g); none:
    /// its connectors are not joined.
    pub cut: Option<f64>,
    pub ohm: Option<f64>,
    pub gram: Option<f64>,
}

fn quoted(s: &str) -> String {
    format!("\"{}\"", s.replace('"', "\"\""))
}

/// The wire list as CSV text.
pub fn wires_csv(rows: &[WireRow]) -> String {
    use crate::i18n::tr;
    let head = [
        "Wire",
        "From",
        "To",
        "Copper (mm²)",
        "Color",
        "Cut length (mm)",
        "Resistance (mΩ)",
        "Weight (g)",
    ];
    let mut out = format!("{}\n", head.map(tr).join(","));
    for r in rows {
        let n = |v: Option<f64>, k: usize| v.map_or(String::new(), |v| format!("{v:.k$}"));
        let text = [&r.name, &r.ends[0], &r.ends[1]].map(|s| quoted(s));
        out += &format!(
            "{},{},{},{},{},{}\n",
            text.join(","),
            r.size,
            quoted(&r.colour),
            n(r.cut, 0),
            n(r.ohm, 2),
            n(r.gram, 2)
        );
    }
    out
}

/// The bundles as CSV text: from where to where, how many wires, how thick and how long.
pub fn bundles_csv(h: &Harness, laid: &Laid) -> String {
    use crate::i18n::tr;
    let head = [
        "From",
        "To",
        "Wires",
        "Bundle (mm)",
        "With cover (mm)",
        "Length (mm)",
    ];
    let mut out = format!("{}\n", head.map(tr).join(","));
    for (k, s) in laid.segments.iter().enumerate() {
        let name = |e: usize| quoted(&h.node_name(&laid.nodes[s.ends[e]]));
        out += &format!(
            "{},{},{},{:.1},{:.1},{:.0}\n",
            name(0),
            name(1),
            s.wires.len(),
            s.d,
            s.od,
            laid.seen(k)
        );
    }
    out
}

/// Wires read from a table: a wire a line, its fields apart by commas, semicolons or tabs: its
/// name, from and to (`X1:3`, or the connector and the pin in two fields), copper, colour. A
/// first line of headings is known by having no number in it. Connectors not there yet are told.
pub fn read_wires(text: &str, plugs: &[Plug]) -> Result<Vec<Wire>, String> {
    let sep = ['\t', ';', ',']
        .into_iter()
        .max_by_key(|c| text.matches(*c).count())
        .unwrap_or(',');
    let mut out = Vec::new();
    for (i, line) in text.lines().enumerate() {
        let fields = split_line(line, sep);
        if fields.iter().all(|f| f.is_empty()) {
            continue;
        }
        if i == 0 && !line.chars().any(|c| c.is_ascii_digit()) {
            continue;
        }
        let odd = |what: &str| format!("line {}: {what}", i + 1);
        let pin = |s: &str| -> Option<(String, String)> {
            let k = s.rfind([':', '.'])?;
            Some((s[..k].trim().into(), s[k + 1..].trim().into()))
        };
        let plug = |name: &str| {
            let found = plugs.iter().position(|p| p.name.eq_ignore_ascii_case(name));
            found.ok_or_else(|| odd(&format!("there is no connector '{name}'")))
        };
        let field = |k: usize| fields.get(k).map_or("", |f| f.as_str());
        let (a, b, rest) = match (pin(field(1)), pin(field(2))) {
            (Some(a), Some(b)) => (a, b, 3),
            _ if fields.len() >= 5 => {
                let two = |k: usize| (field(k).to_string(), field(k + 1).to_string());
                (two(1), two(3), 5)
            }
            _ => {
                return Err(odd(
                    "a wire goes from a pin to a pin: the connector, a colon, the pin",
                ))
            }
        };
        let (pa, pb) = (plug(&a.0)?, plug(&b.0)?);
        let size = match field(rest) {
            "" => 0.5,
            s => {
                let s = s.replace(',', ".").replace("mm²", "").replace("mm2", "");
                let v = s.trim().parse::<f64>();
                let v = v.ok().filter(|v| (0.01..1000.0).contains(v));
                v.ok_or_else(|| odd("its copper is a number of mm²"))?
            }
        };
        out.push(Wire {
            name: match field(0) {
                "" => format!("W{}", out.len() + 1),
                s => s.into(),
            },
            ends: [(pa, a.1), (pb, b.1)],
            size,
            od: usual_od(size),
            colour: field(rest + 1).to_uppercase(),
        });
    }
    match out.is_empty() {
        true => Err("there is no wire in it".into()),
        false => Ok(out),
    }
}

/// The fields of a line, those in quotes with what is between them.
fn split_line(line: &str, sep: char) -> Vec<String> {
    let mut out = vec![String::new()];
    let mut inside = false;
    let mut c = line.chars().peekable();
    while let Some(ch) = c.next() {
        match ch {
            '"' if inside && c.peek() == Some(&'"') => {
                c.next();
                if let Some(f) = out.last_mut() {
                    f.push('"');
                }
            }
            '"' => inside = !inside,
            s if s == sep && !inside => out.push(String::new()),
            s => {
                if let Some(f) = out.last_mut() {
                    f.push(s);
                }
            }
        }
    }
    out.iter().map(|f| f.trim().to_string()).collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::Geometry;

    fn plug(name: &str, pins: usize, at: [f64; 3], way: [f64; 3]) -> Plug {
        Plug::new(name.into(), pins, Seat::Free { at, way })
    }

    /// Three connectors: a trunk from the first to the second, the third branching off.
    fn three() -> Harness {
        let mut h = Harness {
            plugs: vec![
                plug("X1", 6, [0.0, 0.0, 0.0], [1.0, 0.0, 0.0]),
                plug("X2", 4, [600.0, 0.0, 0.0], [-1.0, 0.0, 0.0]),
                plug("X3", 2, [300.0, 200.0, 0.0], [0.0, -1.0, 0.0]),
            ],
            ..Harness::default()
        };
        h.lay_all(&Around::default()).unwrap();
        h.join(0, 1, 0.5, "RD");
        h.wires.push(Wire {
            name: "S".into(),
            ends: [(0, "5".into()), (2, "1".into())],
            size: 2.5,
            od: 3.0,
            colour: "bu".into(),
        });
        h
    }

    #[test]
    fn wires_take_the_shortest_way_and_make_the_bundles_thick() {
        let h = three();
        assert_eq!(h.lines.len(), 2);
        let laid = h.lay(&Around::default()).unwrap();
        assert_eq!((laid.nodes.len(), laid.segments.len()), (4, 3));
        // the trunk is straight, the branch goes off its middle
        assert!(
            (laid.rods[0].length - 600.0).abs() < 1.5,
            "{}",
            laid.rods[0].length
        );
        let s = &laid.paths[4].as_ref().unwrap();
        assert!((s.long - 500.0).abs() < 2.0, "{}", s.long);
        assert!((s.cut - (s.long + 30.0) * 1.03).abs() < 1e-9);
        let most = laid.segments.iter().map(|s| s.d).fold(0.0, f64::max);
        // four of 1.6 and one of 3
        assert!((most - 1.2 * (4.0 * 1.6f64.powi(2) + 9.0).sqrt()).abs() < 1e-9);
        let counts: Vec<usize> = laid.segments.iter().map(|s| s.wires.len()).collect();
        assert_eq!(counts, [5, 4, 1]);
        assert!(laid.tight.is_empty(), "{:?}", laid.tight);
    }

    #[test]
    fn a_harness_as_solids_with_its_lists() {
        let mut h = three();
        (h.lines[0].cover, h.lines[0].thick) = (Cover::Tape, 0.3);
        let made = h.made(&[]).unwrap();
        assert_eq!(made.solids.len(), 6);
        for (piece, p) in &made.solids {
            let fine = nurbix_brep::TessParams::for_part(p);
            let (mut m, r) = nurbix_brep::tessellate_part(p, &fine);
            assert!(r.failures.is_empty(), "{piece:?} {:?}", r.failures);
            m.weld(1e-6);
            assert!(m.is_watertight() && m.signed_volume() > 10.0, "{piece:?}");
        }
        // two connectors of four kinds of pins, two wires, the tape of two thicknesses
        let count = |f: fn(&What) -> bool| made.rows.iter().filter(|r| f(&r.what)).count();
        assert_eq!(count(|w| matches!(w, What::Plug { .. })), 3);
        assert_eq!(count(|w| matches!(w, What::Wire { .. })), 2);
        assert_eq!(count(|w| matches!(w, What::Cover { .. })), 2);
        let red = made
            .rows
            .iter()
            .find(|r| matches!(&r.what, What::Wire { colour, .. } if colour == "RD"));
        assert_eq!(red.unwrap().count, 4);
        let wires = h.wire_rows(&made.laid);
        assert_eq!(wires[4].ends, ["X1:5", "X3:1"]);
        assert!((wires[4].ohm.unwrap() - 7.6e-3 * wires[4].cut.unwrap()).abs() < 1e-9);
        assert_eq!(wires_csv(&wires).lines().count(), 6);
        assert_eq!(bundles_csv(&h, &made.laid).lines().count(), 4);
    }

    #[test]
    fn connectors_follow_the_bodies_they_sit_on() {
        let mut b = crate::holding::body(
            7,
            Geometry::Box {
                sx: 40.0,
                sy: 40.0,
                sz: 20.0,
            },
        );
        let mut h = three();
        h.plugs[1].seat = Seat::On {
            from: 0,
            at: [0.0, 20.0, 10.0],
            way: [-1.0, 0.0, 0.0],
        };
        b.pos = [600.0, -20.0, -10.0];
        let long = |h: &Harness, b: &crate::model::Body| {
            let s = Source::new(b, Xform::IDENTITY);
            h.made(&[s]).unwrap().laid.rods[0].length
        };
        let before = long(&h, &b);
        b.pos[0] = 900.0;
        let after = long(&h, &b);
        assert!((after - before - 300.0).abs() < 2.0, "{before} {after}");
    }

    #[test]
    fn what_does_not_go_is_told() {
        let mut h = three();
        h.wires[0].ends[1].1 = "9".into();
        h.wires[1].ends[0] = h.wires[2].ends[0].clone();
        let d = h.doubts();
        assert!(d.contains(&Doubt::NoPin(0, "X2:9".into())), "{d:?}");
        assert!(d.contains(&Doubt::Twice("X1:3".into())), "{d:?}");
        // a connector no bundle goes to
        h.lines.pop();
        let laid = h.lay(&Around::default()).unwrap();
        assert!(laid.paths[4].is_none() && laid.paths[0].is_some());
        h.lines[0].length = Some(500.0);
        let e = h.lay(&Around::default()).err().unwrap();
        assert_eq!(e.what, "a bundle is too short to reach");
        // taken out, its wires go with it
        h.take_out(0, &laid.seats);
        assert!(h.wires.is_empty() && h.plugs.len() == 2);
        assert!(matches!(h.lines[0].spots[..], [Spot::At(_), Spot::Plug(0)]));
    }

    #[test]
    fn wires_are_read_from_tables() {
        let h = three();
        let text = "Wire;From;To;mm²;Colour\nW1;X1:1;X2:1;0,75;rd\n\"A;B\";x1:2;X3:2;;";
        let w = read_wires(text, &h.plugs).unwrap();
        assert_eq!(w.len(), 2);
        assert!(w[0].size == 0.75 && w[0].od == 1.9 && w[0].colour == "RD");
        assert!(w[1].name == "A;B" && w[1].ends == [(0, "2".into()), (2, "2".into())]);
        let five = read_wires("W1,X1,1,X2,1,1.5,BK", &h.plugs).unwrap();
        assert_eq!(five[0].ends, [(0, "1".into()), (1, "1".into())]);
        let e = read_wires("W1,X1:1,X9:1,1", &h.plugs).unwrap_err();
        assert_eq!(e, "line 1: there is no connector 'X9'");
        // what is written is read again
        let laid = h.lay(&Around::default()).unwrap();
        let again = read_wires(&wires_csv(&h.wire_rows(&laid)), &h.plugs).unwrap();
        assert_eq!(again.len(), h.wires.len());
        assert_eq!(again[4].ends, h.wires[4].ends);
    }

    #[test]
    fn wires_bound_together() {
        assert_eq!(bundle(&[]), 0.0);
        assert_eq!(bundle(&[1.6]), 1.6);
        assert_eq!(bundle(&[1.6, 3.0]), 4.6);
        // seven alike are three across
        let seven = bundle(&[2.0; 7]);
        assert!((6.0..6.5).contains(&seven), "{seven}");
    }
}
