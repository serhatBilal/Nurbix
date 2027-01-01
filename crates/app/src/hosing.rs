//! Hoses: from opening to opening and through points, bent nowhere tighter than the hose
//! allows, as long as that takes or as long as they are cut, hanging as they weigh; with their
//! fittings and their parts list (see `nurbix_brep::hose`).

use crate::derived::Source;
use crate::piping::{opening, Stop};
use nurbix_brep::geom::{Curve, Surface};
use nurbix_brep::hose::{self as laying, hose_size, nut_for, HoseSize, Piece, Tip, Want, SIZES};
use nurbix_brep::piping::Wrong;
use nurbix_brep::rod::{per_stiffness, RodError, Weight};
use nurbix_brep::{EdgeRef, Part};
use nurbix_nurbs::Vec3;
use rayon::prelude::*;
use std::collections::HashMap;
use std::sync::{Arc, Mutex};

/// How a hose is held at an end.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Grip {
    #[default]
    Plain,
    Pushed,
    Nut,
}

impl Grip {
    pub const ALL: [Grip; 3] = [Grip::Plain, Grip::Pushed, Grip::Nut];

    pub fn name(self) -> &'static str {
        match self {
            Grip::Plain => "plain end",
            Grip::Pushed => "pushed on, with a clamp",
            Grip::Nut => "fitting with a nut",
        }
    }

    pub fn key(self) -> &'static str {
        match self {
            Grip::Plain => "plain",
            Grip::Pushed => "pushed",
            Grip::Nut => "nut",
        }
    }

    pub fn of(key: &str) -> Option<Grip> {
        Grip::ALL.into_iter().find(|g| g.key() == key)
    }
}

/// An end of a hose: how it is held, and how much of it that takes (how far it is pushed on,
/// how long the fitting is before the hose).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HoseEnd {
    pub grip: Grip,
    pub take: f64,
}

impl HoseEnd {
    /// As it is usual for a hose `id` wide inside.
    pub fn usual(grip: Grip, id: f64) -> HoseEnd {
        let take = match grip {
            Grip::Plain => 0.0,
            Grip::Pushed => laying::usual_over(id),
            Grip::Nut => laying::usual_take(id),
        };
        HoseEnd { grip, take }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Hose {
    /// Its size in the tables; empty: measures of its own.
    pub name: String,
    pub id: f64,
    pub od: f64,
    /// The least radius it may be bent to.
    pub radius: f64,
    /// Openings and points; an opening between its ends is a clip it goes through.
    pub stops: Vec<Stop>,
    pub ends: [HoseEnd; 2],
    /// How far it goes straight on from what holds it.
    pub straight: f64,
    /// From end to end with its fittings; none: as short as its radius allows.
    pub length: Option<f64>,
    /// How far a metre of it, held level at one end, droops at the other: it hangs by its
    /// weight then.
    pub droop: Option<f64>,
}

fn told<T>(at: Vec3, what: impl Into<String>) -> Result<T, Wrong> {
    Err(Wrong {
        what: what.into(),
        at,
    })
}

fn v3(p: [f64; 3]) -> Vec3 {
    Vec3::new(p[0], p[1], p[2])
}

/// Straight for one and a half times its width from a fitting, as the makers ask for.
fn usual_straight(od: f64) -> f64 {
    (1.5 * od).round()
}

impl Hose {
    pub fn of(s: &HoseSize) -> Hose {
        Hose {
            name: s.name.into(),
            id: s.id,
            od: s.od,
            radius: s.radius,
            stops: Vec::new(),
            ends: [HoseEnd::usual(Grip::Plain, s.id); 2],
            straight: usual_straight(s.od),
            length: None,
            droop: None,
        }
    }

    pub fn size(&self) -> Option<&'static HoseSize> {
        hose_size(&self.name)
    }

    /// Takes the measures of a size, its ends with them.
    pub fn take(&mut self, s: &HoseSize) {
        (self.name, self.id, self.od) = (s.name.into(), s.id, s.od);
        self.radius = s.radius;
        self.fit_ends();
    }

    /// Ends and straight stretches as they are usual for its width.
    pub fn fit_ends(&mut self) {
        self.ends = self.ends.map(|e| HoseEnd::usual(e.grip, self.id));
        self.straight = usual_straight(self.od);
    }

    /// Measures of its own, for a stub `d` across.
    pub fn own(&mut self, d: f64) {
        let wall = (2.0 * (0.15 * d).max(2.5)).round() / 2.0;
        (self.id, self.od) = (d, d + 2.0 * wall);
        self.radius = (4.0 * d).round();
        self.name.clear();
        self.fit_ends();
    }

    /// The size whose hose fits the stub `d` across, of the kind the hose is now.
    pub fn size_for(&self, d: f64) -> Option<&'static HoseSize> {
        let kind = self.name.split(' ').next().unwrap_or("");
        let kind = if kind.is_empty() { "2SN" } else { kind };
        let all = SIZES.iter().filter(|s| s.name.starts_with(kind));
        let best = all.min_by(|a, b| (a.id - d).abs().total_cmp(&(b.id - d).abs()))?;
        ((best.id - d).abs() < 0.07 * d).then_some(best)
    }

    /// The size whose fitting goes on the thread of a stub.
    pub fn size_of_thread(&self, s: &Stub) -> Option<&'static HoseSize> {
        let kind = self.name.split(' ').next().unwrap_or("");
        let kind = if kind.is_empty() { "2SN" } else { kind };
        let mut all = SIZES.iter().filter(|s| s.name.starts_with(kind));
        let goes = |n: laying::Nut| (n.thread - s.d).abs() < 0.3;
        all.find(|of| s.thick() && nut_for(of.id).is_some_and(goes))
    }

    /// How the hose as wide as it is goes on a stub, if it does.
    pub fn grip_on(&self, s: &Stub) -> Option<Grip> {
        let thread = s.thick() && nut_for(self.id).is_some_and(|n| (n.thread - s.d).abs() < 0.3);
        match thread {
            true => Some(Grip::Nut),
            false => ((self.id - s.d).abs() < 0.07 * s.d).then_some(Grip::Pushed),
        }
    }

    /// Takes the size that goes with a stub, or is as wide as it.
    pub fn fit(&mut self, s: &Stub) {
        match self.size_of_thread(s).or(self.size_for(s.d)) {
            Some(s) => self.take(s),
            None => self.own(s.d),
        }
    }

    pub fn sources_mut(&mut self) -> impl Iterator<Item = &mut usize> {
        self.stops.iter_mut().filter_map(|s| match s {
            Stop::Opening(k, _) => Some(k),
            _ => None,
        })
    }

    pub fn edges_mut(&mut self) -> impl Iterator<Item = (usize, &mut EdgeRef)> {
        self.stops.iter_mut().filter_map(|s| match s {
            Stop::Opening(k, e) => Some((*k, e)),
            _ => None,
        })
    }

    pub fn values_mut(&mut self) -> Vec<(&'static str, &mut f64)> {
        let mut out = Vec::new();
        if self.name.is_empty() {
            out.push(("Inside diameter", &mut self.id));
            out.push(("Outside diameter", &mut self.od));
        }
        out.push(("Least radius", &mut self.radius));
        out.push(("Straight at its ends", &mut self.straight));
        if let Some(l) = &mut self.length {
            out.push(("Length", l));
        }
        if let Some(d) = &mut self.droop {
            out.push(("Droop of a metre", d));
        }
        out
    }

    /// How it is called: `2SN DN 12 (12.7 × 22.2)`, `38 × 46`.
    pub fn text(&self) -> String {
        let n = crate::expr::show;
        let of = format!("{} × {}", n(self.id), n(self.od));
        match self.name.is_empty() {
            true => of,
            false => format!("{} ({of})", self.name),
        }
    }

    /// What is laid, with the sources' shapes at hand.
    pub fn want(&self, parts: &HashMap<usize, Part>) -> Result<Want, Wrong> {
        let n = self.stops.len();
        if n < 2 {
            return told(Vec3::ZERO, "");
        }
        if !(self.id > 0.0 && self.od > self.id && self.radius > 0.0) {
            return told(Vec3::ZERO, "a hose is wider outside than inside");
        }
        let mut through = Vec::new();
        let mut ways = [None; 2];
        for (i, s) in self.stops.iter().enumerate() {
            let end = match i {
                0 => Some(0),
                i if i + 1 == n => Some(1),
                _ => None,
            };
            match s {
                Stop::At(p) => through.push(v3(*p)),
                Stop::On(p) => return told(v3(*p), "a hose begins at an opening or a point"),
                Stop::Opening(k, e) => {
                    let Some(part) = parts.get(k) else {
                        return told(Vec3::ZERO, "the body of an opening is missing");
                    };
                    let Some(o) = e.resolve(part).and_then(|e| opening(part, e)) else {
                        return told(Vec3::ZERO, "an opening is no longer found");
                    };
                    through.push(o.at);
                    if let Some(k) = end {
                        ways[k] = Some(if k == 0 { o.way } else { o.way * -1.0 });
                    }
                }
            }
        }
        if let Some(w) = through.windows(2).find(|w| (w[1] - w[0]).length() < 1e-3) {
            return told(w[0], "two stops lie on one another");
        }
        // what is held on a point looks along the line there
        let along = [through[1] - through[0], through[n - 1] - through[n - 2]];
        for k in 0..2 {
            if self.ends[k].grip != Grip::Plain && ways[k].is_none() {
                ways[k] = Some(along[k]);
            }
        }
        let mut tips = [Tip::Plain; 2];
        for (k, e) in self.ends.iter().enumerate() {
            let at = through[if k == 0 { 0 } else { n - 1 }];
            tips[k] = match e.grip {
                Grip::Plain => Tip::Plain,
                _ if e.take.is_nan() || e.take < 1.0 => {
                    return told(at, "an end held takes a millimetre or more of the hose");
                }
                Grip::Pushed => Tip::Pushed { over: e.take },
                Grip::Nut if nut_for(self.id).is_none() => {
                    return told(at, "there is no fitting with a nut for a hose this wide");
                }
                Grip::Nut => Tip::Nut { take: e.take },
            };
        }
        let weight = self.droop.filter(|d| *d > 0.0).map(|d| Weight {
            per_stiffness: per_stiffness(1000.0, d),
            down: Vec3::new(0.0, 0.0, -1.0),
        });
        Ok(Want {
            id: self.id,
            od: self.od,
            radius: self.radius,
            through,
            out: ways[0],
            into: ways[1],
            tips,
            straight: self.straight.max(0.0),
            length: self.length,
            weight,
        })
    }

    /// The line it takes.
    pub fn lay(&self, parts: &HashMap<usize, Part>) -> Result<(Want, laying::Hose), Wrong> {
        let w = self.want(parts)?;
        let middle = w.through[w.through.len() / 2];
        match laying::lay(&w) {
            Ok(h) => Ok((w, h)),
            Err(RodError::TooShort) => told(middle, "the hose is too short to reach"),
            Err(RodError::Points) => told(middle, "its ends lie too near to each other"),
            Err(RodError::NoRest) => told(middle, "no shape of rest was found for the hose"),
        }
    }

    pub fn made(&self, from: &[Source]) -> Result<Arc<Made>, String> {
        if let Some(m) = self.known(from) {
            return m;
        }
        let made = self.make(from).map(Arc::new);
        let mut last = LAST.lock().unwrap_or_else(|e| e.into_inner());
        if last.len() >= 24 {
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

    fn make(&self, from: &[Source]) -> Result<Made, String> {
        let mut needed = self.clone();
        let mut parts = HashMap::new();
        for k in needed.sources_mut() {
            if !parts.contains_key(k) {
                let s = from.get(*k).ok_or("the body of an opening is missing")?;
                parts.insert(*k, s.part()?);
            }
        }
        let (want, laid) = self.lay(&parts).map_err(|w| match w.what.is_empty() {
            true => "a hose needs two stops".to_string(),
            false => w.what,
        })?;
        let solids = laying::solids(&laid, &want)?;
        let rows = self.rows(&laid);
        Ok(Made {
            laid,
            solids,
            rows,
            od: self.od,
            kg: self.size().map(|s| s.kg),
        })
    }

    /// The parts list.
    pub fn rows(&self, laid: &laying::Hose) -> Vec<Row> {
        let long = (laid.cut() * 10.0).round() / 10.0;
        let mut rows = vec![Row {
            what: What::Hose {
                text: self.text(),
                long,
                table: !self.name.is_empty(),
            },
            count: 1,
            ends: Vec::new(),
        }];
        for (k, e) in self.ends.iter().enumerate() {
            let what = match (e.grip, nut_for(self.id)) {
                (Grip::Pushed, _) => What::Clamp { od: self.od },
                (Grip::Nut, Some(n)) => What::Fitting {
                    thread: n.name(),
                    tube: n.tube,
                    dn: self.size().map_or(0, |s| s.dn),
                },
                _ => continue,
            };
            match rows.iter_mut().find(|r| r.what == what) {
                Some(r) => {
                    r.count += 1;
                    r.ends.push(k);
                }
                None => rows.push(Row {
                    what,
                    count: 1,
                    ends: vec![k],
                }),
            }
        }
        rows
    }
}

/// The end of a pipe or a thread a hose is put on.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Stub {
    pub d: f64,
    /// Its bore; none: it is closed.
    pub bore: f64,
}

impl Stub {
    /// Whether it can be a thread: those that take a nut have more round their bore than pipes.
    fn thick(&self) -> bool {
        self.bore < 0.72 * self.d
    }
}

/// The stub whose end has the round edge `edge`; none for a hole.
pub fn stub(part: &Part, edge: usize) -> Option<Stub> {
    let o = opening(part, edge)?;
    let coaxial = |at: Vec3, z: Vec3| {
        let off = at - o.at;
        let beside = (off - o.way * off.dot(o.way)).length();
        beside < 1e-6 && z.cross(o.way).length() < 1e-6
    };
    let mut d: Option<f64> = None;
    for f in &part.faces {
        let Surface::Cylinder { frame, radius } = &f.surface else {
            continue;
        };
        if !f.same_sense || !coaxial(frame.o, frame.z) {
            continue;
        }
        // (its thread begins behind a chamfer)
        let near = (f.loops.iter().flat_map(|l| &l.coedges)).any(|c| {
            let up = (c.edge.start - o.at).dot(o.way);
            matches!(c.edge.curve, Curve::Circle { .. }) && (-4.0..1e-6).contains(&up)
        });
        if near && 2.0 * radius > o.d - 1e-6 {
            d = Some(d.map_or(2.0 * radius, |b: f64| b.min(2.0 * radius)));
        }
    }
    let d = d?;
    let here = (part.edges().into_iter()).filter_map(|e| match &e.curve {
        Curve::Circle { frame, radius } => {
            let level = (frame.o - o.at).dot(o.way).abs() < 1e-6;
            (level && coaxial(frame.o, frame.z)).then_some(2.0 * radius)
        }
        _ => None,
    });
    let bore = here.fold(d, f64::min);
    // (the one round edge of a closed end is its rim)
    let closed = bore > d - 1e-6 || bore > 0.999 * o.d && bore > 0.85 * d;
    Some(Stub {
        d,
        bore: if closed { 0.0 } else { bore },
    })
}

type Known = (Vec<Source>, Hose, Result<Arc<Made>, String>);
static LAST: Mutex<Vec<Known>> = Mutex::new(Vec::new());

/// A hose's pieces, each a solid of its own.
pub struct Made {
    pub laid: laying::Hose,
    pub solids: Vec<(Piece, Part)>,
    pub rows: Vec<Row>,
    od: f64,
    /// What a metre of it weighs, where the tables say.
    kg: Option<f64>,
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
    pub fn places(&self, r: &Row) -> Vec<(Vec3, f64)> {
        let rod = &self.laid.rod;
        if r.ends.is_empty() {
            let at = [0.5, 0.35, 0.65, 0.25, 0.75];
            return (at.iter())
                .map(|t| (rod.along(t * rod.length).0, 0.51 * self.od))
                .collect();
        }
        let n = rod.points.len() - 1;
        (r.ends.iter())
            .map(|k| {
                let (at, way) = match k {
                    0 => (rod.points[0], rod.ways[0]),
                    _ => (rod.points[n], rod.ways[1] * -1.0),
                };
                (at + way * 1.0, 0.9 * self.od)
            })
            .collect()
    }

    /// What one of a row's parts weighs, `density` being that of what fittings are of (g/mm³);
    /// none where nothing is known of it.
    pub fn mass(&self, r: &Row, density: f64) -> Option<f64> {
        let volume = |part: &Part| {
            let fine = nurbix_brep::TessParams::for_part(part);
            let (mesh, tags, _) = nurbix_brep::tessellate_part_tagged(part, &fine);
            nurbix_brep::mass_props(part, &mesh, &tags).volume.abs()
        };
        let Some(end) = r.ends.first() else {
            return self.kg.map(|kg| 1e-3 * kg * self.laid.cut());
        };
        let of = |p: &&(Piece, Part)| match p.0 {
            Piece::Hose => false,
            Piece::Clamp(k) | Piece::Fitting(k) | Piece::Nut(k) => k == *end,
        };
        let parts: Vec<&(Piece, Part)> = self.solids.iter().filter(of).collect();
        let all: f64 = parts.par_iter().map(|p| volume(&p.1)).sum();
        Some(1e-3 * all * density)
    }
}

/// Parts that are alike.
#[derive(Clone, Debug, PartialEq)]
pub struct Row {
    pub what: What,
    pub count: usize,
    /// The ends they are at; none for the hose.
    pub ends: Vec<usize>,
}

#[derive(Clone, Debug, PartialEq)]
pub enum What {
    Hose {
        text: String,
        long: f64,
        table: bool,
    },
    Fitting {
        thread: String,
        tube: f64,
        dn: u32,
    },
    Clamp {
        od: f64,
    },
}

impl What {
    /// What it is, in the language of the app: its name, its size and the sheet it is made
    /// after.
    pub fn text(&self) -> [String; 3] {
        use crate::i18n::tr;
        let n = crate::expr::show;
        match self {
            What::Hose { text, long, table } => {
                let sheet = if *table { "EN 853" } else { "" };
                let size = format!("{text}, {} mm", n(*long));
                [tr("Hose").into(), size, sheet.into()]
            }
            What::Fitting { thread, tube, dn } => {
                let dn = if *dn > 0 {
                    format!("DN {dn}, ")
                } else {
                    String::new()
                };
                let size = format!("{dn}{thread} ({}L)", n(*tube));
                let what = tr("Hose fitting, 24° cone with nut").into();
                [what, size, "ISO 12151-2".into()]
            }
            What::Clamp { od } => {
                let size = format!("Ø{}", n(*od));
                [tr("Hose clamp").into(), size, String::new()]
            }
        }
    }

    /// The same for the table of a drawing: what it is, its length, its standard.
    pub fn on_sheet(&self) -> [String; 3] {
        let n = crate::expr::show;
        let [_, _, sheet] = self.text();
        match self {
            What::Hose { text, long, .. } => [format!("HOSE {text}"), n(*long), sheet],
            What::Fitting { thread, tube, dn } => {
                let dn = if *dn > 0 {
                    format!("DN {dn} ")
                } else {
                    String::new()
                };
                let what = format!("HOSE FITTING {dn}{thread} ({}L)", n(*tube));
                [what, String::new(), sheet]
            }
            What::Clamp { od } => [format!("HOSE CLAMP Ø{}", n(*od)), String::new(), sheet],
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::Geometry;
    use nurbix_brep::Xform;

    /// A stub `d` across, standing at `at`, and the rim of its top.
    fn stub_at(id: u64, d: f64, at: [f64; 3]) -> (Source, EdgeRef) {
        let mut b = crate::holding::body(
            id,
            Geometry::Cylinder {
                r: 0.5 * d,
                h: 60.0,
            },
        );
        b.pos = at;
        let s = Source::new(&b, Xform::IDENTITY);
        let part = s.part().unwrap();
        let top = (0..part.edges().len())
            .find(|k| opening(&part, *k).is_some_and(|o| o.way.z > 0.5))
            .unwrap();
        assert_eq!(stub(&part, top), Some(Stub { d, bore: 0.0 }));
        (s, EdgeRef::of(&part, top))
    }

    #[test]
    fn a_hose_follows_its_stubs() {
        let (a, ea) = stub_at(1, 22.0, [0.0; 3]);
        let (b, eb) = stub_at(2, 22.0, [500.0, 100.0, 0.0]);
        let mut h = Hose::of(hose_size("2SN DN 12").unwrap());
        assert_eq!(
            h.size_of_thread(&Stub {
                d: 22.0,
                bore: 12.0
            })
            .unwrap()
            .name,
            "2SN DN 12"
        );
        h.ends = [HoseEnd::usual(Grip::Nut, h.id); 2];
        h.stops = vec![Stop::Opening(0, ea), Stop::Opening(1, eb)];
        let made = h.made(&[a.clone(), b]).unwrap();
        assert!(made.laid.good && made.laid.rod.tightest().0 >= 180.0);
        assert_eq!(made.solids.len(), 5);
        let count: Vec<usize> = made.rows.iter().map(|r| r.count).collect();
        assert_eq!(count, [1, 2]);
        // the hose by its table, fittings of a hundred grams or so
        let steel = crate::frames::STEEL;
        let hose = made.mass(&made.rows[0], steel).unwrap();
        let cut = made.laid.cut();
        assert!((hose - 0.66 * cut * 1e-3).abs() < 1e-9);
        let fitting = made.mass(&made.rows[1], steel).unwrap();
        assert!((0.05..0.4).contains(&fitting), "{fitting}");
        // one of them goes further off: the hose grows
        let (c, _) = stub_at(3, 22.0, [800.0, 100.0, 0.0]);
        let far = h.made(&[a.clone(), c]).unwrap();
        assert!(far.laid.cut() > cut + 100.0);
        // too short, then tighter than it may be
        let (b, _) = stub_at(2, 22.0, [300.0, 0.0, 0.0]);
        h.length = Some(250.0);
        let e = h.made(&[a.clone(), b.clone()]).err().unwrap();
        assert_eq!(e, "the hose is too short to reach");
        h.length = Some(700.0);
        let tight = h.made(&[a, b]).unwrap();
        assert!(!tight.laid.good && tight.laid.rod.tightest().0 < 180.0);
    }

    #[test]
    fn a_soft_hose_hangs_lower() {
        let mut h = Hose::of(hose_size("1SN DN 10").unwrap());
        h.stops = [[0.0, 0.0, 300.0], [1500.0, 0.0, 300.0]]
            .map(Stop::At)
            .to_vec();
        h.length = Some(1600.0);
        // (its middle on the whole, not its deepest place: that of a stiff one is a tip)
        let mut height = |droop: Option<f64>| {
            h.droop = droop;
            let made = h.made(&[]).unwrap();
            let p = made.laid.rod.points.iter().map(|p| p.z);
            p.sum::<f64>() / made.laid.rod.points.len() as f64
        };
        let (stiff, soft) = (height(Some(50.0)), height(Some(900.0)));
        assert!(stiff < 200.0 && soft < stiff - 0.3, "{soft} {stiff}");
    }

    #[test]
    fn sizes_by_what_the_hose_is_put_on() {
        let mut h = Hose::of(hose_size("1SN DN 6").unwrap());
        assert_eq!(h.size_for(12.0).unwrap().name, "1SN DN 12");
        assert!(h.size_for(45.0).is_none());
        // a pipe of 16 is no thread M16, and a stub with a small bore is
        let pipe = Stub {
            d: 16.0,
            bore: 12.0,
        };
        let thread = Stub { d: 16.0, bore: 8.0 };
        assert!(h.size_of_thread(&pipe).is_none());
        assert_eq!(h.size_of_thread(&thread).unwrap().name, "1SN DN 8");
        h.fit(&pipe);
        assert!(h.name == "1SN DN 16" && h.grip_on(&pipe) == Some(Grip::Pushed));
        h.own(45.0);
        assert!(h.od == 59.0 && h.radius == 180.0 && h.size().is_none());
        assert_eq!(h.text(), "45 × 59");
    }
}
