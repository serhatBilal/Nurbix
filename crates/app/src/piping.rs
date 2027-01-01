//! Runs of pipe: lines from opening to opening, through points or along the lines of other
//! bodies, each of a size of the tables, as one body that follows what it is connected to, with
//! its parts list (see `nurbix_brep::piping`).

use crate::derived::Source;
use crate::frames::Along;
use nurbix_brep::geom::{Curve, Surface};
use nurbix_brep::piping::route::{square, Stop as Place, Want};
use nurbix_brep::piping::sizes::{self, Series};
use nurbix_brep::piping::{self as laying, Bit, How, Kind, Laid, Leg, Piece, Spec, Wrong};
use nurbix_brep::{EdgeRef, Part};
use nurbix_nurbs::Vec3;
use rayon::prelude::*;
use std::collections::HashMap;
use std::sync::{Arc, Mutex};

pub use nurbix_brep::piping::End as Finish;

/// What a line ends with.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum End {
    #[default]
    Plain,
    Flange,
    Blind,
    Cap,
}

impl End {
    pub const ALL: [End; 4] = [End::Plain, End::Flange, End::Blind, End::Cap];

    pub fn name(self) -> &'static str {
        match self {
            End::Plain => "plain end",
            End::Flange => "flange",
            End::Blind => "blind flange",
            End::Cap => "cap",
        }
    }

    pub fn key(self) -> &'static str {
        match self {
            End::Plain => "plain",
            End::Flange => "flange",
            End::Blind => "blind",
            End::Cap => "cap",
        }
    }

    pub fn of(key: &str) -> Option<End> {
        End::ALL.into_iter().find(|e| e.key() == key)
    }
}

/// How a pipe goes round its corners.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Corner {
    Long,
    Short,
    Bent,
}

impl Corner {
    pub const ALL: [Corner; 3] = [Corner::Long, Corner::Short, Corner::Bent];

    pub fn name(self) -> &'static str {
        match self {
            Corner::Long => "elbows",
            Corner::Short => "short elbows",
            Corner::Bent => "bent",
        }
    }

    pub fn key(self) -> &'static str {
        match self {
            Corner::Long => "elbows",
            Corner::Short => "short",
            Corner::Bent => "bent",
        }
    }

    pub fn of(key: &str) -> Option<Corner> {
        Corner::ALL.into_iter().find(|c| c.key() == key)
    }
}

/// A size of pipe and what it is laid with.
#[derive(Clone, Debug, PartialEq)]
pub struct PipeSize {
    /// Its name in the tables; empty: measures of its own.
    pub name: String,
    pub od: f64,
    pub wall: f64,
    pub corner: Corner,
    /// Of the middle line of bends, and of the elbows of a pipe of its own measures.
    pub radius: f64,
    /// The pressure class of its flanges.
    pub class: String,
}

impl PipeSize {
    pub fn of(s: &sizes::Size) -> PipeSize {
        let bent = s.series == Series::Tube;
        PipeSize {
            name: s.name.into(),
            od: s.od,
            wall: s.walls[0].1,
            corner: if bent { Corner::Bent } else { Corner::Long },
            radius: (2.5 * s.od).ceil(),
            class: s.series.classes().first().copied().unwrap_or("").into(),
        }
    }

    pub fn size(&self) -> Option<sizes::Size> {
        sizes::size(&self.name)
    }

    fn spec(&self) -> Spec {
        let size = self.size();
        let corner = match (self.corner, size) {
            (Corner::Bent, _) => laying::Corner::Bend(self.radius),
            (c, Some(s)) => {
                let short = c == Corner::Short;
                let r = s.elbow(short).or(s.elbow(false));
                laying::Corner::Elbow(r.unwrap_or(self.radius))
            }
            (_, None) => laying::Corner::Elbow(self.radius),
        };
        Spec {
            od: size.map_or(self.od, |s| s.od),
            wall: self.wall,
            size,
            corner,
            flange: size.and_then(|s| s.flange(&self.class)),
        }
    }

    /// How it is called: `DN 50 (60.3 × 2.9)`, `25 × 2`.
    pub fn text(&self) -> String {
        let n = crate::expr::show;
        let of = format!("{} × {}", n(self.od), n(self.wall));
        match self.size().filter(|s| s.series != Series::Tube) {
            Some(s) => format!("{} ({of})", s.name),
            None => of,
        }
    }

    /// The same in a word.
    fn short(&self) -> String {
        match self.size().filter(|s| s.series != Series::Tube) {
            Some(s) => s.name.into(),
            None => format!("Ø{}", crate::expr::show(self.od)),
        }
    }

    /// The sheet its fittings are made after.
    fn fittings(&self) -> &'static str {
        match self.size().map(|s| s.series) {
            Some(Series::Dn) => "EN 10253-2",
            Some(Series::Nps) => "ASME B16.9",
            _ => "",
        }
    }

    fn flanges(&self) -> &'static str {
        match self.size().map(|s| s.series) {
            Some(Series::Dn) => "EN 1092-1",
            Some(Series::Nps) => "ASME B16.5",
            _ => "",
        }
    }

    fn pipes(&self) -> &'static str {
        match self.size().map(|s| s.series) {
            Some(Series::Dn) => "EN 10220",
            Some(Series::Nps) => "ASME B36.10",
            Some(Series::Tube) => "EN 10305",
            None => "",
        }
    }
}

/// Where a line begins, ends or goes through.
#[derive(Clone, Debug, PartialEq)]
pub enum Stop {
    /// The opening of a source with this rim: the line leaves it square.
    Opening(usize, EdgeRef),
    At([f64; 3]),
    /// On the line of this run before it that is nearest to the point.
    On([f64; 3]),
}

#[derive(Clone, Debug, PartialEq)]
pub enum Course {
    /// From stop to stop, along the axes or straight.
    Through { stops: Vec<Stop>, square: bool },
    /// Along the straight lines of a source.
    Lines(Along),
}

#[derive(Clone, Debug, PartialEq)]
pub struct Line {
    pub course: Course,
    /// Which of the sizes.
    pub size: usize,
    pub ends: [End; 2],
}

#[derive(Clone, Debug, PartialEq)]
pub struct Pipes {
    pub sizes: Vec<PipeSize>,
    pub lines: Vec<Line>,
    /// How far lines go straight on from an opening at least; the room a flange and an elbow
    /// take goes before it.
    pub lead: f64,
    pub gap: f64,
    pub gasket: f64,
    /// Branches are welded onto the pipe also where there is a tee for them.
    pub welded: bool,
}

/// An opening: its middle, the way it looks, how wide it is.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Opening {
    pub at: Vec3,
    pub way: Vec3,
    pub d: f64,
}

/// The round edge `edge` of a part as an opening in the flat face it bounds.
pub fn opening(part: &Part, edge: usize) -> Option<Opening> {
    let all = part.edges();
    let e = all.get(edge)?;
    let Curve::Circle { frame, radius } = &e.curve else {
        return None;
    };
    let on = flat_beside(part, edge, frame.z)?;
    if goes_on(part, edge, on, frame.o) {
        return None;
    }
    Some(Opening {
        at: frame.o,
        way: on.1,
        d: 2.0 * radius,
    })
}

/// The flat face square to `axis` that the edge bounds, and the way it looks.
fn flat_beside(part: &Part, edge: usize, axis: Vec3) -> Option<(usize, Vec3)> {
    let all = part.edges();
    let e = all.get(edge)?;
    (part.faces.iter().enumerate()).find_map(|(i, f)| {
        let Surface::Plane(p) = &f.surface else {
            return None;
        };
        let has = (f.loops.iter().flat_map(|l| &l.coedges)).any(|c| Arc::ptr_eq(&c.edge, e));
        let way = p.z * if f.same_sense { 1.0 } else { -1.0 };
        (has && way.cross(axis).length() < 1e-6).then_some((i, way))
    })
}

/// Whether the body goes on at the edge beyond the flat face `on`: the foot of a boss, no
/// opening.
fn goes_on(part: &Part, edge: usize, on: (usize, Vec3), at: Vec3) -> bool {
    let all = part.edges();
    let Some(e) = all.get(edge) else { return false };
    (part.faces.iter().enumerate()).any(|(i, f)| {
        let of = || f.loops.iter().flat_map(|l| &l.coedges);
        let beyond = |c: &nurbix_brep::CoEdge| {
            let (a, b) = c.edge.range();
            (c.edge.curve.point(0.5 * (a + b)) - at).dot(on.1) > 1e-6
        };
        i != on.0 && of().any(|c| Arc::ptr_eq(&c.edge, e)) && of().any(beyond)
    })
}

/// The table's size and pressure class of the flange whose face has the round edge `edge`, by
/// the holes of its bolts.
pub fn flange_at(part: &Part, edge: usize) -> Option<(sizes::Size, &'static str)> {
    let all = part.edges();
    let Curve::Circle { frame, radius } = &all.get(edge)?.curve else {
        return None;
    };
    // (a raised face lies before the plate with the holes)
    let mut holes: Vec<(f64, f64, Vec3)> = Vec::new();
    for e in &all {
        let Curve::Circle { frame: f, radius } = &e.curve else {
            continue;
        };
        let out = f.o - frame.o;
        let up = out.dot(frame.z);
        let across = (out - frame.z * up).length();
        let beside = f.z.cross(frame.z).length() < 1e-6 && up.abs() < 10.0 && across > 1.0;
        let known = |h: &(f64, f64, Vec3)| {
            let d = h.2 - f.o;
            (d - frame.z * d.dot(frame.z)).length() < 1e-3
        };
        if beside && !holes.iter().any(known) {
            holes.push((2.0 * across, 2.0 * radius, f.o));
        }
    }
    let mut best: Option<(f64, sizes::Size, &'static str)> = None;
    for s in [Series::Dn, Series::Nps]
        .into_iter()
        .flat_map(Series::sizes)
    {
        for class in s.series.classes() {
            let Some(f) = s.flange(class) else { continue };
            let like =
                |h: &&(f64, f64, Vec3)| (h.0 - f.circle).abs() < 0.6 && (h.1 - f.hole).abs() < 1.1;
            if holes.iter().filter(like).count() != f.bolts {
                continue;
            }
            // of sizes alike in their bolts that whose pipe goes best with the rim
            let d = 2.0 * radius;
            let walls = s.walls.iter().map(|w| (s.od - 2.0 * w.1 - d).abs());
            let rims = [(s.od - d).abs(), (f.face - d).abs(), (f.d - d).abs()];
            let off = walls.chain(rims).fold(f64::MAX, f64::min);
            if best.as_ref().is_none_or(|b| off < b.0 - 1e-9) {
                best = Some((off, s, class));
            }
        }
    }
    best.map(|b| (b.1, b.2))
}

/// The edge a pipe is put to where the round edge `edge` is meant: of a flange the bore of the
/// face its gasket lies on. None at the back of a flange.
pub fn mouth(part: &Part, edge: usize) -> Option<usize> {
    let o = opening(part, edge)?;
    if flange_at(part, edge).is_none() {
        return Some(edge);
    }
    let all = part.edges();
    let coaxial = |k: usize| -> Option<(Vec3, f64, Vec3)> {
        let Curve::Circle { frame, radius } = &all[k].curve else {
            return None;
        };
        let up = (frame.o - o.at).dot(o.way);
        let beside = (frame.o - o.at - o.way * up).length();
        (beside < 1e-6 && frame.z.cross(o.way).length() < 1e-6)
            .then_some((frame.o, *radius, frame.z))
    };
    let mut best = (0.0, o.d, edge);
    for k in 0..all.len() {
        let Some(p) = coaxial(k).and_then(|_| opening(part, k)) else {
            continue;
        };
        let up = (p.at - o.at).dot(o.way);
        if p.way.dot(o.way) < 0.999 || !(-1e-9..10.0).contains(&up) {
            continue;
        }
        if up > best.0 + 1e-6 || (up > best.0 - 1e-6 && p.d < best.1) {
            best = (up, p.d, k);
        }
    }
    let on = flat_beside(part, best.2, o.way)?;
    let at = o.at + o.way * best.0;
    let foot = (0..all.len()).any(|k| {
        let here = coaxial(k).is_some_and(|c| (c.0 - at).length() < 1e-6);
        here && goes_on(part, k, on, at)
    });
    (!foot).then_some(best.2)
}

/// The openings in the flat face `face`: its round holes, of a flange not those of the bolts.
pub fn openings(part: &Part, face: usize) -> Vec<(usize, Opening)> {
    let Some(f) = (part.faces.get(face)).filter(|f| matches!(f.surface, Surface::Plane(_))) else {
        return Vec::new();
    };
    let all = part.edges();
    let round = |l: &nurbix_brep::Loop| {
        let edge = &l.coedges.first().filter(|_| l.coedges.len() == 1)?.edge;
        let k = all.iter().position(|e| Arc::ptr_eq(e, edge))?;
        Some((k, opening(part, k)?))
    };
    let mut out: Vec<(usize, Opening)> = f.loops.iter().filter_map(round).collect();
    if out.iter().any(|o| flange_at(part, o.0).is_some()) {
        out.retain(|o| flange_at(part, o.0).is_some());
        let to = |o: (usize, Opening)| mouth(part, o.0).and_then(|k| Some((k, opening(part, k)?)));
        out = out.into_iter().filter_map(to).collect();
        out.sort_by_key(|o| o.0);
        out.dedup_by_key(|o| o.0);
    } else if out.len() == f.loops.len() {
        // (the rim of a round face is no opening of it)
        let most = (0..out.len()).max_by(|a, b| out[*a].1.d.total_cmp(&out[*b].1.d));
        if let Some(k) = most {
            out.remove(k);
        }
    }
    out
}

/// The size of a series that goes best with an opening `d` across: as wide as the pipe outside,
/// or inside.
pub fn size_for(series: Series, d: f64) -> sizes::Size {
    let all = series.sizes();
    let off = |s: &sizes::Size| {
        let inside = s.walls.iter().map(|w| (s.od - 2.0 * w.1 - d).abs());
        inside.fold((s.od - d).abs(), f64::min)
    };
    let best = (all.iter()).min_by(|a, b| off(a).total_cmp(&off(b)));
    *best.unwrap_or(&all[0])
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

/// The lines worked out: where the pipes lie, and the line each of them is.
pub struct Ready {
    pub legs: Vec<Leg>,
    pub of: Vec<usize>,
    pub specs: Vec<Spec>,
    pub how: How,
}

impl Pipes {
    pub fn new(size: PipeSize) -> Pipes {
        Pipes {
            sizes: vec![size],
            lines: vec![Line {
                course: Course::Through {
                    stops: Vec::new(),
                    square: true,
                },
                size: 0,
                ends: [End::Plain; 2],
            }],
            lead: 0.0,
            gap: 0.0,
            gasket: 2.0,
            welded: false,
        }
    }

    /// How many stops a line has.
    pub fn stops(&self, line: usize) -> usize {
        match &self.lines[line].course {
            Course::Through { stops, .. } => stops.len(),
            Course::Lines(_) => 0,
        }
    }

    /// The sources it holds, to number them anew.
    pub fn sources_mut(&mut self) -> impl Iterator<Item = &mut usize> {
        self.lines.iter_mut().flat_map(|l| {
            let (stops, along) = match &mut l.course {
                Course::Through { stops, .. } => (Some(stops), None),
                Course::Lines(Along::All(k) | Along::Edge(k, _)) => (None, Some(k)),
            };
            let of = stops.into_iter().flatten().filter_map(|s| match s {
                Stop::Opening(k, _) => Some(k),
                _ => None,
            });
            of.chain(along)
        })
    }

    /// The edges of sources it goes by.
    pub fn edges_mut(&mut self) -> impl Iterator<Item = (usize, &mut EdgeRef)> {
        self.lines.iter_mut().flat_map(|l| {
            let (stops, along) = match &mut l.course {
                Course::Through { stops, .. } => (Some(stops), None),
                Course::Lines(Along::Edge(k, e)) => (None, Some((*k, e))),
                Course::Lines(Along::All(_)) => (None, None),
            };
            let of = stops.into_iter().flatten().filter_map(|s| match s {
                Stop::Opening(k, e) => Some((*k, e)),
                _ => None,
            });
            of.chain(along)
        })
    }

    pub fn values_mut(&mut self) -> Vec<(&'static str, &mut f64)> {
        vec![
            ("Straight from openings", &mut self.lead),
            ("Gap at the welds", &mut self.gap),
            ("Gasket thickness", &mut self.gasket),
        ]
    }

    /// The lines with the sources' shapes at hand.
    pub fn ready_of(&self, parts: &HashMap<usize, Part>) -> Result<Ready, Wrong> {
        let specs: Vec<Spec> = self.sizes.iter().map(PipeSize::spec).collect();
        let how = How {
            gap: self.gap,
            gasket: self.gasket,
            tees: !self.welded,
        };
        let mut legs: Vec<Leg> = Vec::new();
        let mut of = Vec::new();
        for (i, line) in self.lines.iter().enumerate() {
            let Some(spec) = specs.get(line.size) else {
                return told(Vec3::ZERO, "a size is missing");
            };
            let end = |k: usize, opens: bool| match line.ends[k] {
                End::Plain => Finish::Plain,
                End::Flange => Finish::Flange { gasket: opens },
                End::Blind => Finish::Blind,
                End::Cap => Finish::Cap,
            };
            match &line.course {
                Course::Lines(a) => {
                    let Some(part) = parts.get(&a.source()) else {
                        return told(Vec3::ZERO, "a line's body is missing");
                    };
                    let all = part.edges();
                    let on: Vec<usize> = match a {
                        Along::All(_) => (0..all.len())
                            .filter(|k| matches!(all[*k].curve, Curve::Line { .. }))
                            .collect(),
                        Along::Edge(_, e) => match e.resolve(part) {
                            Some(k) => vec![k],
                            None => return told(Vec3::ZERO, "a line is no longer found"),
                        },
                    };
                    for k in on {
                        let e = &all[k];
                        if !matches!(e.curve, Curve::Line { .. }) {
                            let (a, b) = e.range();
                            let what = "pipes run along straight lines: the corners get their elbows or bends by themselves";
                            return told(e.curve.point(0.5 * (a + b)), what);
                        }
                        legs.push(Leg {
                            path: vec![e.start, e.end],
                            spec: line.size,
                            ends: [end(0, false), end(1, false)],
                        });
                        of.push(i);
                    }
                }
                Course::Through { stops, square } => {
                    if stops.len() < 2 {
                        continue;
                    }
                    let path = self.through(stops, *square, line, spec, &legs, &specs, parts)?;
                    let opens = |s: Option<&Stop>| matches!(s, Some(Stop::Opening(..)));
                    let ends = [end(0, opens(stops.first())), end(1, opens(stops.last()))];
                    legs.push(Leg {
                        path,
                        spec: line.size,
                        ends,
                    });
                    of.push(i);
                }
            }
        }
        Ok(Ready {
            legs,
            of,
            specs,
            how,
        })
    }

    /// The corners of a line through its stops.
    #[allow(clippy::too_many_arguments)]
    fn through(
        &self,
        stops: &[Stop],
        by_axes: bool,
        line: &Line,
        spec: &Spec,
        legs: &[Leg],
        specs: &[Spec],
        parts: &HashMap<usize, Part>,
    ) -> Result<Vec<Vec3>, Wrong> {
        let (laying::Corner::Elbow(r) | laying::Corner::Bend(r)) = spec.corner;
        // where each stop lies, which way a line leaves it, and the room that takes
        let mut places: Vec<(Place, f64)> = Vec::new();
        let rough = |s: &Stop| match s {
            Stop::At(p) | Stop::On(p) => Some(v3(*p)),
            Stop::Opening(k, e) => {
                let part = parts.get(k)?;
                opening(part, e.resolve(part)?).map(|o| o.at)
            }
        };
        for (i, s) in stops.iter().enumerate() {
            let last = i + 1 == stops.len();
            let ends = i == 0 || last;
            places.push(match s {
                Stop::At(p) => (
                    Place {
                        at: v3(*p),
                        out: None,
                    },
                    0.0,
                ),
                Stop::Opening(k, e) => {
                    let Some(part) = parts.get(k) else {
                        return told(Vec3::ZERO, "the body of an opening is missing");
                    };
                    let Some(o) = e.resolve(part).and_then(|e| opening(part, e)) else {
                        return told(Vec3::ZERO, "an opening is no longer found");
                    };
                    if !ends {
                        return told(o.at, "a line goes through an opening only at its ends");
                    }
                    let what = line.ends[usize::from(last)];
                    let room = match (what, spec.flange) {
                        (End::Flange, Some(f)) => f.height + self.gasket,
                        (End::Blind, Some(f)) => f.height + f.thick + self.gasket,
                        _ => 0.0,
                    };
                    let out = Some(o.way);
                    (Place { at: o.at, out }, room)
                }
                Stop::On(p) => {
                    let p = v3(*p);
                    if !ends {
                        return told(p, "a line lies on another only at its ends");
                    }
                    let Some((at, way, on)) = nearest(legs, p) else {
                        return told(p, "there is no line before it to begin on");
                    };
                    let wide = &specs[on];
                    let next = if last { i - 1 } else { i + 1 };
                    let to = rough(&stops[next]).unwrap_or(at);
                    let side = to - at - way * (to - at).dot(way);
                    if side.length() < 1e-6 {
                        return told(at, "a branch goes away from the line it leaves");
                    }
                    let side = side * (1.0 / side.length());
                    let out = if by_axes { square_to(way, side) } else { side };
                    let tee = (wide.size.zip(spec.size)).and_then(|(w, s)| w.outlet(&s));
                    let room = tee.unwrap_or(0.5 * wide.od);
                    (Place { at, out: Some(out) }, room)
                }
            });
        }
        let quarter = r;
        let lead = |k: usize| {
            let (p, room) = &places[k];
            let need = room + if by_axes { quarter } else { 0.0 };
            p.out.map_or(0.0, |_| need.max(self.lead))
        };
        let lead = [lead(0), lead(places.len() - 1)];
        let all: Vec<Place> = places.iter().map(|p| p.0).collect();
        if by_axes {
            let want = Want {
                lead,
                least: 2.0 * quarter,
                more: [&[]; 3],
            };
            let way = square(&all, &want, &|_, _| true);
            return match way {
                Some(w) => Ok(w),
                None => told(
                    (all[0].at + all[all.len() - 1].at) * 0.5,
                    "there is no way along the axes here with room for the corners",
                ),
            };
        }
        // straight from stop to stop; out of an opening it goes square first, unless that is
        // where it goes anyway
        let mut path: Vec<Vec3> = all.iter().map(|p| p.at).collect();
        let n = path.len();
        let led = |k: usize, to: Vec3, lead: f64| {
            let out = all[k].out?;
            let d = to - all[k].at;
            let straight = d.cross(out).length() <= 1e-6 * d.length() && d.dot(out) > 0.0;
            let on = matches!(stops[k], Stop::On(_));
            (!straight && !on).then(|| all[k].at + out * (lead + quarter))
        };
        let (a, b) = (led(0, path[1], lead[0]), led(n - 1, path[n - 2], lead[1]));
        if let Some(b) = b {
            path.insert(n - 1, b);
        }
        if let Some(a) = a {
            path.insert(1, a);
        }
        Ok(path)
    }

    /// The pieces, made anew where they are not remembered.
    pub fn made(&self, from: &[Source]) -> Result<Arc<Made>, String> {
        if let Some(m) = self.known(from) {
            return m;
        }
        let made = self.make(from).map(Arc::new);
        let mut last = LAST.lock().unwrap_or_else(|e| e.into_inner());
        if last.len() >= 12 {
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
        let ready = self.ready_of(&parts).map_err(|w| w.what)?;
        let laid = laying::lay(&ready.legs, &ready.specs, &ready.how).map_err(|w| w.what)?;
        let solids = (laid.pieces.par_iter())
            .map(|p| laying::solid(p, &ready.specs))
            .collect::<Result<Vec<Part>, String>>()?;
        let rows = self.rows(&laid);
        Ok(Made {
            laid,
            solids,
            rows,
            wide: ready.specs.iter().map(|s| s.od).collect(),
        })
    }

    /// The parts list.
    pub fn rows(&self, laid: &Laid) -> Vec<Row> {
        let mut rows: Vec<Row> = Vec::new();
        let mut add =
            |what: What, piece: usize, n: usize| match rows.iter_mut().find(|r| r.what.like(&what))
            {
                Some(r) => {
                    r.count += n;
                    r.pieces.push(piece);
                }
                None => rows.push(Row {
                    what,
                    count: n,
                    pieces: vec![piece],
                }),
            };
        for (i, p) in laid.pieces.iter().enumerate() {
            let size = p.spec;
            let what = match &p.kind {
                Kind::Pipe { .. } => What::Pipe {
                    size,
                    long: p.cut_length(self.sizes[size].od),
                    bends: bends(p),
                },
                Kind::Elbow => What::Elbow {
                    size,
                    turn: p.turn(),
                },
                Kind::Tee { to, .. } => What::Tee { size, to: *to },
                Kind::Reducer { to, .. } => What::Reducer { size, to: *to },
                Kind::Flange(f) => What::Flange {
                    size,
                    class: f.class,
                },
                Kind::BlindFlange(f) => What::Blind {
                    size,
                    class: f.class,
                },
                Kind::Gasket {
                    inner,
                    outer,
                    thick,
                } => What::Gasket {
                    inner: *inner,
                    outer: *outer,
                    thick: *thick,
                },
                Kind::Cap { .. } => What::Cap { size },
            };
            add(what, i, 1);
            // a gasket is held between two flanges by their bolts
            if let (Kind::Gasket { thick, .. }, Some(Kind::Flange(f))) =
                (&p.kind, laid.pieces.get(i + 1).map(|p| &p.kind))
            {
                let long = bolt_length(f.bolt, 2.0 * f.thick + thick);
                let name = f.bolt;
                add(What::Bolts { name, long }, i, f.bolts);
            }
        }
        rows.sort_by(|a, b| {
            let long = |w: &What| match w {
                What::Pipe { long, .. } => -long,
                _ => 0.0,
            };
            (a.what.place().cmp(&b.what.place())).then(long(&a.what).total_cmp(&long(&b.what)))
        });
        rows
    }
}

/// The axis square to `way` that goes most to `side`, or `side` where `way` is no axis.
fn square_to(way: Vec3, side: Vec3) -> Vec3 {
    let axes = [
        Vec3::new(1.0, 0.0, 0.0),
        Vec3::new(0.0, 1.0, 0.0),
        Vec3::new(0.0, 0.0, 1.0),
    ];
    let most = (axes.into_iter().filter(|a| a.dot(way).abs() < 1e-9))
        .max_by(|a, b| a.dot(side).abs().total_cmp(&b.dot(side).abs()));
    match most {
        Some(a) if a.dot(side).abs() > 0.1 => a * a.dot(side).signum(),
        _ => side,
    }
}

/// The nearest point of the lines to `p`, the way the line goes there and its size.
pub fn nearest(legs: &[Leg], p: Vec3) -> Option<(Vec3, Vec3, usize)> {
    let mut best: Option<(f64, Vec3, Vec3, usize)> = None;
    for l in legs {
        for w in l.path.windows(2) {
            let d = w[1] - w[0];
            let long = d.length();
            if long < 1e-9 {
                continue;
            }
            let t = ((p - w[0]).dot(d) / (long * long)).clamp(0.0, 1.0);
            let q = w[0] + d * t;
            let off = (p - q).length();
            if best.as_ref().is_none_or(|b| off < b.0) {
                best = Some((off, q, d * (1.0 / long), l.spec));
            }
        }
    }
    best.map(|b| (b.1, b.2, b.3))
}

/// A usual length of the bolt `name` through `thick`, with a nut, two washers and two threads.
fn bolt_length(name: &str, thick: f64) -> f64 {
    use crate::fastener::{Fastener, FastenerKind as K};
    let (kind, nut, washer) = match name.starts_with('M') {
        true => (K::HexBolt, K::HexNut, K::Washer),
        false => (K::InchHexScrew, K::InchHexNut, K::InchWasher),
    };
    let sizes = kind.sizes();
    let coarse = |s: &&&str| **s == name || s.split('-').next() == Some(name);
    let Some(size) = sizes.iter().find(coarse) else {
        return 0.0;
    };
    let high = |k: K| {
        let s = k.size_for(size);
        s.map_or(0.0, |s| Fastener::new(k, s, 0.0).height())
    };
    let threads = Fastener::new(kind, size, 0.0)
        .dims()
        .map_or(0.0, |d| 2.0 * d.pitch());
    kind.length_at_least(thick + 2.0 * high(washer) + high(nut) + threads)
}

/// How a tube is bent: for each bend how far it is pushed on, how far it is turned about itself
/// from the bend before, and by how much it is bent, in mm and degrees.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Bend {
    pub on: f64,
    pub turn: f64,
    pub by: f64,
    pub radius: f64,
}

pub fn bends(p: &Piece) -> Vec<Bend> {
    let mut out: Vec<Bend> = Vec::new();
    let (mut on, mut plane) = (0.0, None::<Vec3>);
    for b in &p.path {
        match *b {
            Bit::Line { .. } => on = b.length(),
            Bit::Arc { x, y, r, by, .. } => {
                let n = x.cross(y);
                let turn = plane.map_or(0.0, |m| {
                    let a = m.cross(n).dot(y).atan2(m.dot(n)).to_degrees();
                    if a < -180.0 + 1e-6 {
                        180.0
                    } else {
                        a
                    }
                });
                out.push(Bend {
                    on,
                    turn,
                    by: by.to_degrees(),
                    radius: r,
                });
                (on, plane) = (0.0, Some(n));
            }
        }
    }
    out
}

type Known = (Vec<Source>, Pipes, Result<Arc<Made>, String>);
static LAST: Mutex<Vec<Known>> = Mutex::new(Vec::new());

/// A run's pieces, each a solid of its own.
pub struct Made {
    pub laid: Laid,
    pub solids: Vec<Part>,
    pub rows: Vec<Row>,
    /// The outside diameters of the sizes.
    wide: Vec<f64>,
}

impl Made {
    /// All of them as one body.
    pub fn part(&self) -> Part {
        Part {
            faces: (self.solids.iter())
                .flat_map(|p| p.faces.iter().cloned())
                .collect(),
            ..Default::default()
        }
    }

    /// A place in the middle of a piece, and how far its outside is at the most.
    pub fn place(&self, piece: usize) -> Vec3 {
        let p = &self.laid.pieces[piece];
        let (o, z) = (p.at.o, p.at.z);
        match &p.kind {
            Kind::Pipe { .. } | Kind::Elbow => {
                let k = p.path.len() / 2;
                p.path.get(k).map_or(o, |b| b.at(0.5))
            }
            Kind::Reducer { long, .. } | Kind::Cap { long } => o + z * (0.5 * long),
            Kind::Flange(f) | Kind::BlindFlange(f) => {
                // (on the plate beside the pipe: its middle is hidden by both)
                o + p.at.x * (0.25 * (f.d + f.face)) + z * (0.5 * f.thick)
            }
            _ => o,
        }
    }

    pub fn reach(&self, piece: usize) -> f64 {
        let p = &self.laid.pieces[piece];
        match &p.kind {
            Kind::Flange(f) | Kind::BlindFlange(f) => 1.01 * f.thick,
            Kind::Gasket { outer, .. } => 0.51 * outer,
            _ => 0.51 * self.wide[p.spec],
        }
    }

    /// The volume of one of a row's parts, by its surfaces; none for bolts, which have no
    /// solid.
    pub fn volume(&self, r: &Row) -> f64 {
        let bolts = matches!(r.what, What::Bolts { .. });
        let Some(k) = r.pieces.first().filter(|_| !bolts) else {
            return 0.0;
        };
        let part = &self.solids[*k];
        let fine = nurbix_brep::TessParams::for_part(part);
        let (mesh, tags, _) = nurbix_brep::tessellate_part_tagged(part, &fine);
        nurbix_brep::mass_props(part, &mesh, &tags).volume.abs()
    }

    /// How much pipe it takes, by size.
    pub fn lengths(&self) -> Vec<(usize, f64)> {
        let mut out: Vec<(usize, f64)> = Vec::new();
        for r in &self.rows {
            if let What::Pipe { size, long, .. } = r.what {
                let l = long * r.count as f64;
                match out.iter_mut().find(|o| o.0 == size) {
                    Some(o) => o.1 += l,
                    None => out.push((size, l)),
                }
            }
        }
        out
    }
}

/// Parts that are alike.
#[derive(Clone, Debug, PartialEq)]
pub struct Row {
    pub what: What,
    pub count: usize,
    /// Which pieces they are (bolts: the gaskets they go by).
    pub pieces: Vec<usize>,
}

#[derive(Clone, Debug, PartialEq)]
pub enum What {
    Pipe {
        size: usize,
        long: f64,
        bends: Vec<Bend>,
    },
    Elbow {
        size: usize,
        turn: f64,
    },
    Tee {
        size: usize,
        to: usize,
    },
    Reducer {
        size: usize,
        to: usize,
    },
    Cap {
        size: usize,
    },
    Flange {
        size: usize,
        class: &'static str,
    },
    Blind {
        size: usize,
        class: &'static str,
    },
    Gasket {
        inner: f64,
        outer: f64,
        thick: f64,
    },
    Bolts {
        name: &'static str,
        long: f64,
    },
}

impl What {
    fn place(&self) -> (usize, usize) {
        match self {
            What::Pipe { size, .. } => (0, *size),
            What::Elbow { size, .. } => (1, *size),
            What::Tee { size, .. } => (2, *size),
            What::Reducer { size, .. } => (3, *size),
            What::Cap { size } => (4, *size),
            What::Flange { size, .. } => (5, *size),
            What::Blind { size, .. } => (6, *size),
            What::Gasket { .. } => (7, 0),
            What::Bolts { .. } => (8, 0),
        }
    }

    fn like(&self, o: &What) -> bool {
        let near = |a: f64, b: f64, by: f64| (a - b).abs() < by;
        match (self, o) {
            (
                What::Pipe { size, long, bends },
                What::Pipe {
                    size: s,
                    long: l,
                    bends: b,
                },
            ) => {
                let same = |(x, y): (&Bend, &Bend)| {
                    near(x.on, y.on, 0.05)
                        && near(x.turn, y.turn, 0.05)
                        && near(x.by, y.by, 0.05)
                        && near(x.radius, y.radius, 1e-6)
                };
                let alike = bends.len() == b.len() && bends.iter().zip(b).all(same);
                size == s && near(*long, *l, 0.05) && alike
            }
            (What::Elbow { size, turn }, What::Elbow { size: s, turn: t }) => {
                size == s && near(*turn, *t, 0.05)
            }
            _ => self == o,
        }
    }

    /// What it is, in the language of the app: its name, its size and the sheet it is made
    /// after.
    pub fn text(&self, sizes: &[PipeSize]) -> [String; 3] {
        use crate::i18n::{tf, tr};
        let n = crate::expr::show;
        let round = |v: f64| n((10.0 * v).round() / 10.0);
        let of = |k: &usize| sizes.get(*k);
        let size = |k: &usize| of(k).map_or(String::new(), PipeSize::text);
        let two = |a: &usize, b: &usize| {
            let s = |k: &usize| of(k).map_or(String::new(), PipeSize::short);
            format!("{} / {}", s(a), s(b))
        };
        let sheet = |k: &usize, f: fn(&PipeSize) -> &'static str| of(k).map_or("", f).to_string();
        match self {
            What::Pipe {
                size: k,
                long,
                bends,
            } => {
                let what = match bends.len() {
                    0 => tr("Pipe").to_string(),
                    n => tf!("Bent pipe, {} bends", n),
                };
                let long = format!("{}, {} mm", size(k), round(*long));
                [what, long, sheet(k, PipeSize::pipes)]
            }
            What::Elbow { size: k, turn } => {
                let what = match (turn - 90.0).abs() < 0.05 || (turn - 45.0).abs() < 0.05 {
                    true => tf!("Elbow {}°", round(*turn)),
                    false => tf!("Elbow cut to {}°", round(*turn)),
                };
                [what, size(k), sheet(k, PipeSize::fittings)]
            }
            What::Tee { size: k, to } if k == to => {
                [tr("Pipe tee").into(), size(k), sheet(k, PipeSize::fittings)]
            }
            What::Tee { size: k, to } => {
                let what = tr("Reducing tee").into();
                [what, two(k, to), sheet(k, PipeSize::fittings)]
            }
            What::Reducer { size: k, to } => {
                let what = tr("Concentric reducer").into();
                [what, two(k, to), sheet(k, PipeSize::fittings)]
            }
            What::Cap { size: k } => [tr("Cap").into(), size(k), sheet(k, PipeSize::fittings)],
            What::Flange { size: k, class } => {
                let s = of(k).map_or(String::new(), PipeSize::short);
                let what = tr("Weld neck flange").into();
                [what, format!("{s} {class}"), sheet(k, PipeSize::flanges)]
            }
            What::Blind { size: k, class } => {
                let s = of(k).map_or(String::new(), PipeSize::short);
                let what = tr("Blind flange").into();
                [what, format!("{s} {class}"), sheet(k, PipeSize::flanges)]
            }
            What::Gasket {
                inner,
                outer,
                thick,
            } => {
                let size = format!("{} × {} × {}", n(*outer), n(*inner), n(*thick));
                [tr("Gasket").into(), size, String::new()]
            }
            What::Bolts { name, long } => {
                let metric = name.starts_with('M');
                let size = match metric {
                    true => format!("{name} × {}", n(*long)),
                    false => format!("{name}″ × {} mm", round(*long)),
                };
                let sheet = if metric { "ISO 4017" } else { "ASME B18.2.1" };
                [tr("Bolt with nut and washers").into(), size, sheet.into()]
            }
        }
    }

    /// The same for the table of a drawing: what it is, its length, its standard.
    pub fn on_sheet(&self, sizes: &[PipeSize]) -> [String; 3] {
        let n = crate::expr::show;
        let round = |v: f64| n((10.0 * v).round() / 10.0);
        let size = |k: &usize| sizes.get(*k);
        let name = |k: &usize| size(k).map_or(String::new(), PipeSize::short);
        let walled = |k: &usize| {
            size(k).map_or(String::new(), |s| {
                let of = format!("{}×{}", n(s.od), n(s.wall));
                match s.size().filter(|s| s.series != Series::Tube) {
                    Some(s) => format!("{} {of}", s.name),
                    None => of,
                }
            })
        };
        let of = |k: &usize, f: fn(&PipeSize) -> &'static str| size(k).map_or("", f).to_string();
        let fitting = |what: String, k: &usize| [what, String::new(), of(k, PipeSize::fittings)];
        let flange = |what: String, k: &usize| [what, String::new(), of(k, PipeSize::flanges)];
        match self {
            What::Pipe {
                size: k,
                long,
                bends,
            } => {
                let what = match bends.len() {
                    0 => format!("PIPE {}", walled(k)),
                    1 => format!("PIPE {}, 1 BEND", walled(k)),
                    b => format!("PIPE {}, {b} BENDS", walled(k)),
                };
                [what, round(*long), of(k, PipeSize::pipes)]
            }
            What::Elbow { size: k, turn } => {
                fitting(format!("ELBOW {}° {}", round(*turn), name(k)), k)
            }
            What::Tee { size: k, to } if k == to => fitting(format!("TEE {}", name(k)), k),
            What::Tee { size: k, to } => fitting(format!("TEE {} / {}", name(k), name(to)), k),
            What::Reducer { size: k, to } => {
                fitting(format!("REDUCER {} / {}", name(k), name(to)), k)
            }
            What::Cap { size: k } => fitting(format!("CAP {}", name(k)), k),
            What::Flange { size: k, class } => {
                flange(format!("WELD NECK FLANGE {} {class}", name(k)), k)
            }
            What::Blind { size: k, class } => {
                flange(format!("BLIND FLANGE {} {class}", name(k)), k)
            }
            What::Gasket {
                inner,
                outer,
                thick,
            } => {
                let size = format!("GASKET {}×{}×{}", n(*outer), n(*inner), n(*thick));
                [size, String::new(), String::new()]
            }
            What::Bolts { .. } => {
                let [_, size, sheet] = self.text(sizes);
                let size = size.replace(" × ", "×").to_uppercase();
                [format!("BOLT {size}, NUT, WASHERS"), String::new(), sheet]
            }
        }
    }
}

/// A parts list as CSV text: how many of each, and its texts.
pub fn list_csv(rows: &[(usize, [String; 3])]) -> String {
    use crate::i18n::tr;
    let head = ["Count", "Part", "Size", "Standard"].map(tr);
    let mut out = format!("{}\n", head.join(","));
    for (count, text) in rows {
        let q = text.each_ref().map(|t| t.replace('"', "\"\""));
        out += &format!("{count},\"{}\",\"{}\",\"{}\"\n", q[0], q[1], q[2]);
    }
    out
}

/// How the bent pipes of a list are bent, as CSV text.
pub fn bends_csv(rows: &[Row], sizes: &[PipeSize]) -> String {
    use crate::i18n::tr;
    let head = [
        "Pipe",
        "Bend",
        "Straight before it (mm)",
        "Turned (°)",
        "Bent by (°)",
        "Bend radius (mm)",
    ];
    let mut out = format!("{}\n", head.map(tr).join(","));
    for r in rows {
        let What::Pipe { bends, .. } = &r.what else {
            continue;
        };
        let name = r.what.text(sizes)[1].replace('"', "\"\"");
        for (i, b) in bends.iter().enumerate() {
            out += &format!(
                "\"{name}\",{},{:.2},{:.2},{:.2},{:.2}\n",
                i + 1,
                b.on,
                b.turn,
                b.by,
                b.radius
            );
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::Geometry;
    use nurbix_brep::Xform;

    fn size(name: &str) -> PipeSize {
        PipeSize::of(&sizes::size(name).unwrap())
    }

    fn through(stops: Vec<Stop>, size: usize, ends: [End; 2]) -> Line {
        Line {
            course: Course::Through {
                stops,
                square: true,
            },
            size,
            ends,
        }
    }

    /// A cylinder 60 across on the ground at `at`, and the rim of its top.
    fn tank(id: u64, at: Vec3) -> (Source, EdgeRef) {
        let g = Geometry::Cylinder { r: 30.0, h: 100.0 };
        let mut b = crate::holding::body(id, g);
        b.pos = [at.x, at.y, at.z];
        let s = Source::new(&b, Xform::IDENTITY);
        let part = s.part().unwrap();
        let top = (0..part.edges().len())
            .find(|k| opening(&part, *k).is_some_and(|o| o.way.z > 0.5))
            .unwrap();
        (s, EdgeRef::of(&part, top))
    }

    #[test]
    fn a_run_follows_its_openings() {
        let (a, ea) = tank(1, Vec3::ZERO);
        let (b, eb) = tank(2, Vec3::new(700.0, 300.0, 50.0));
        let mut run = Pipes::new(size("DN 50"));
        run.sizes.push(size("DN 25"));
        let stops = vec![Stop::Opening(0, ea), Stop::Opening(1, eb)];
        run.lines = vec![
            through(stops, 0, [End::Flange; 2]),
            through(
                vec![
                    Stop::On([300.0, 0.0, 250.0]),
                    Stop::At([300.0, -400.0, 0.0]),
                ],
                1,
                [End::Plain, End::Cap],
            ),
        ];
        let made = run.made(&[a.clone(), b]).unwrap();
        let count = |f: fn(&What) -> bool| {
            let of = made.rows.iter().filter(|r| f(&r.what));
            of.map(|r| r.count).sum::<usize>()
        };
        assert_eq!(count(|w| matches!(w, What::Elbow { size: 0, .. })), 3);
        assert_eq!(count(|w| matches!(w, What::Tee { size: 0, to: 1 })), 1);
        assert_eq!(count(|w| matches!(w, What::Flange { .. })), 2);
        assert_eq!(count(|w| matches!(w, What::Gasket { .. })), 2);
        assert_eq!(count(|w| matches!(w, What::Cap { .. })), 1);
        // two joints of four bolts through two plates of 18 and a gasket
        let bolts = made
            .rows
            .iter()
            .find(|r| matches!(r.what, What::Bolts { .. }));
        let bolts = bolts.unwrap();
        assert_eq!(bolts.count, 8);
        assert!(
            matches!(bolts.what, What::Bolts { name: "M16", long } if (55.0..=70.0).contains(&long))
        );
        assert_eq!(made.solids.len(), made.laid.pieces.len());
        // one tank moved, the run goes along
        let (c, ec) = tank(3, Vec3::new(900.0, 300.0, 0.0));
        assert_eq!(
            ec.resolve(&c.part().unwrap()),
            eb.resolve(&c.part().unwrap())
        );
        let moved = run.made(&[a, c]).unwrap();
        let more = moved.lengths()[0].1 - made.lengths()[0].1;
        assert!(
            (more - 150.0).abs() < 1e-6,
            "{more}: {:?} {:?}",
            made.rows,
            moved.rows
        );
        let texts = made.rows.iter().map(|r| (r.count, r.what.text(&run.sizes)));
        let list = list_csv(&texts.collect::<Vec<_>>());
        assert_eq!(list.lines().count(), made.rows.len() + 1);
    }

    #[test]
    fn flanges_are_known_by_their_bolts() {
        for (name, class) in [
            ("DN 80", "PN 16"),
            ("NPS 2", "Class 150"),
            ("DN 200", "PN 40"),
        ] {
            let s = PipeSize {
                class: class.into(),
                ..size(name)
            };
            let spec = s.spec();
            let leg = Leg {
                path: vec![Vec3::ZERO, Vec3::new(0.0, 0.0, 900.0)],
                spec: 0,
                ends: [Finish::Flange { gasket: false }, Finish::Plain],
            };
            let specs = [spec];
            let laid = laying::lay(&[leg], &specs, &How::default()).unwrap();
            let piece = laid
                .pieces
                .iter()
                .find(|p| matches!(p.kind, Kind::Flange(_)));
            let part = laying::solid(piece.unwrap(), &specs).unwrap();
            let inner = specs[0].od - 2.0 * specs[0].wall;
            let edge = (0..part.edges().len()).find(|k| {
                opening(&part, *k).is_some_and(|o| o.way.z < -0.5 && (o.d - inner).abs() < 1e-6)
            });
            let (found, of) = flange_at(&part, edge.unwrap()).unwrap();
            assert_eq!((found.name, of), (name, class));
        }
        assert_eq!(size_for(Series::Dn, 54.0).name, "DN 50");
        assert_eq!(size_for(Series::Tube, 12.0).name, "12 mm");
    }

    #[test]
    fn a_bent_tube_has_its_table() {
        let mut run = Pipes::new(size("12 mm"));
        let at = |x, y, z| Stop::At([x, y, z]);
        run.sizes[0].radius = 30.0;
        run.lines = vec![Line {
            course: Course::Through {
                stops: vec![
                    at(0.0, 0.0, 0.0),
                    at(0.0, 0.0, 100.0),
                    at(150.0, 0.0, 100.0),
                    at(150.0, 200.0, 100.0),
                    at(150.0, 200.0, 250.0),
                ],
                square: false,
            },
            size: 0,
            ends: [End::Plain; 2],
        }];
        let made = run.made(&[]).unwrap();
        let [row] = &made.rows[..] else { panic!() };
        let What::Pipe { bends, long, .. } = &row.what else {
            panic!()
        };
        let on: Vec<f64> = bends.iter().map(|b| b.on.round()).collect();
        assert_eq!(on, [70.0, 90.0, 140.0]);
        assert!(bends.iter().all(|b| (b.by - 90.0).abs() < 1e-9));
        // up, across, then to the side, then up again: a quarter turn each time
        assert!(
            bends[0].turn == 0.0
                && bends[1..]
                    .iter()
                    .all(|b| (b.turn.abs() - 90.0).abs() < 1e-9)
        );
        let straight = 70.0 + 90.0 + 140.0 + 120.0;
        assert!((long - straight - 3.0 * 30.0 * std::f64::consts::FRAC_PI_2).abs() < 1e-6);
        assert_eq!(bends_csv(&made.rows, &run.sizes).lines().count(), 4);
    }
}
