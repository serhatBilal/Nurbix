//! Frames of members (weldments, machine stands, trusses): sections of the catalogue along the
//! lines of other bodies, as one body that follows them, with its cut list (see
//! `nurbix_brep::structure`).

use crate::derived::Source;
use nurbix_brep::structure::{self, Bar, Choice, Corner, Group, How, Member};
use nurbix_brep::{Edge, EdgeRef, Part};
use nurbix_nurbs::Vec3;
use std::collections::{BTreeMap, HashMap};
use std::sync::{Arc, Mutex};

/// Which of its lines a group takes, by the way they go.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Which {
    #[default]
    All,
    Upright,
    Level,
    Slanted,
}

impl Which {
    pub const ALL: [Which; 4] = [Which::All, Which::Upright, Which::Level, Which::Slanted];

    pub fn name(self) -> &'static str {
        match self {
            Which::All => "all of them",
            Which::Upright => "the upright ones",
            Which::Level => "the level ones",
            Which::Slanted => "the slanted ones",
        }
    }

    pub fn key(self) -> &'static str {
        match self {
            Which::All => "all",
            Which::Upright => "upright",
            Which::Level => "level",
            Which::Slanted => "slanted",
        }
    }

    pub fn of(key: &str) -> Option<Which> {
        Which::ALL.into_iter().find(|w| w.key() == key)
    }

    fn takes(self, e: &Edge) -> bool {
        let (a, b) = e.range();
        let mid = e.curve.point(0.5 * (a + b));
        // (a bend is level when it lies level)
        let ways = [mid - e.start, e.end - mid].map(|v| v * (1.0 / v.length().max(1e-300)));
        let level = ways.iter().all(|w| w.z.abs() < 1e-6);
        let upright = ways.iter().all(|w| w.z.abs() > 1.0 - 1e-9);
        match self {
            Which::All => true,
            Which::Upright => upright,
            Which::Level => level,
            Which::Slanted => !level && !upright,
        }
    }
}

/// Lines a group's members run along: all of a source's, or one.
#[derive(Clone, Debug, PartialEq)]
pub enum Along {
    All(usize),
    Edge(usize, EdgeRef),
}

impl Along {
    pub fn source(&self) -> usize {
        match self {
            Along::All(k) | Along::Edge(k, _) => *k,
        }
    }
}

/// Members of one section.
#[derive(Clone, Debug, PartialEq)]
pub struct FrameGroup {
    /// The section's name in the catalogue, or its own.
    pub size: String,
    pub is: Group,
    pub lines: Vec<Along>,
    pub which: Which,
}

/// A line by the number of its source and its own there.
pub type LineId = (usize, usize);

/// What is wanted where the end of a line lies.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Joint {
    pub at: (LineId, usize),
    pub corner: Corner,
    pub first: Option<LineId>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Frames {
    /// A line two groups have goes to the later.
    pub groups: Vec<FrameGroup>,
    pub corner: Corner,
    pub fitted: bool,
    pub gap: f64,
    /// How much shorter its free ends are than their lines.
    pub back: f64,
    pub joints: Vec<Joint>,
}

/// A bar's line, and whether it begins and ends where the line does (one that crosses another
/// is cut there).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Of {
    pub line: LineId,
    pub whole: [bool; 2],
}

/// The bars and all that is asked of them.
pub struct Ready {
    pub bars: Vec<Bar>,
    pub of: Vec<Of>,
    pub groups: Vec<Group>,
    pub how: How,
}

/// The lines of a part members can run along, by number: its curves, or the straight and round
/// edges of a solid at which its faces meet at an angle.
fn lines_of(part: &Part) -> Vec<(usize, Arc<Edge>)> {
    let all = part.edges();
    if part.is_wire() {
        return all.into_iter().enumerate().collect();
    }
    let mut on: Vec<usize> = (0..part.faces.len())
        .flat_map(|f| nurbix_brep::sharp_edges_of(part, f))
        .collect();
    on.sort_unstable();
    on.dedup();
    (on.into_iter())
        .map(|k| (k, all[k].clone()))
        .filter(|(_, e)| e.form().is_some())
        .collect()
}

impl Frames {
    pub fn new(groups: Vec<FrameGroup>) -> Frames {
        Frames {
            groups,
            corner: Corner::Mitre,
            fitted: true,
            gap: 0.0,
            back: 0.0,
            joints: Vec::new(),
        }
    }

    /// The bars along the lines of the sources.
    pub fn ready(&self, from: &[Source]) -> Result<Ready, String> {
        let mut parts: HashMap<usize, Part> = HashMap::new();
        for a in self.groups.iter().flat_map(|g| &g.lines) {
            let k = a.source();
            if let std::collections::hash_map::Entry::Vacant(slot) = parts.entry(k) {
                let s = from.get(k).ok_or("a line's body is missing")?;
                slot.insert(s.part()?);
            }
        }
        self.ready_of(&parts)
    }

    /// The same with the sources' shapes at hand.
    pub fn ready_of(&self, parts: &HashMap<usize, Part>) -> Result<Ready, String> {
        let mut whole: HashMap<usize, Vec<(usize, Arc<Edge>)>> = HashMap::new();
        let mut taken: BTreeMap<LineId, (usize, Arc<Edge>)> = BTreeMap::new();
        for (g, group) in self.groups.iter().enumerate() {
            for a in &group.lines {
                let k = a.source();
                let part = parts.get(&k).ok_or("a line's body is missing")?;
                let lines = match a {
                    Along::All(_) => whole.entry(k).or_insert_with(|| lines_of(part)).clone(),
                    Along::Edge(_, e) => {
                        let i = e.resolve(part).ok_or("a line is no longer found")?;
                        vec![(i, part.edges()[i].clone())]
                    }
                };
                let wanted = lines.into_iter().filter(|(_, e)| group.which.takes(e));
                taken.extend(wanted.map(|(i, e)| ((k, i), (g, e))));
            }
        }
        let ids: Vec<LineId> = taken.keys().copied().collect();
        let bars: Vec<Bar> = (taken.into_values())
            .map(|(group, path)| Bar { path, group })
            .collect();
        let groups: Vec<Group> = self.groups.iter().map(|g| g.is.clone()).collect();
        let cut = structure::uncrossed(&bars, &groups);
        let of = (0..cut.len())
            .map(|i| Of {
                line: ids[cut[i].1],
                whole: [
                    i == 0 || cut[i - 1].1 != cut[i].1,
                    i + 1 == cut.len() || cut[i + 1].1 != cut[i].1,
                ],
            })
            .collect::<Vec<_>>();
        let bars: Vec<Bar> = cut.into_iter().map(|c| c.0).collect();
        let choice = |j: &Joint| {
            let (line, end) = j.at;
            let i = of.iter().position(|o| o.line == line && o.whole[end])?;
            let e = &bars[i].path;
            let p = if end == 0 { e.start } else { e.end };
            // (of a line in pieces the one that comes there)
            let first = j.first.and_then(|f| {
                let own = |i: &usize| of[*i].line == f;
                let gap = |i: &usize| {
                    let e = &bars[*i].path;
                    (e.start - p).length().min((e.end - p).length())
                };
                (0..bars.len())
                    .filter(own)
                    .min_by(|a, b| gap(a).total_cmp(&gap(b)))
            });
            Some(Choice {
                at: (i, end),
                corner: j.corner,
                first,
            })
        };
        let how = How {
            corner: self.corner,
            fitted: self.fitted,
            gap: self.gap,
            back: self.back,
            choices: self.joints.iter().filter_map(choice).collect(),
        };
        Ok(Ready {
            bars,
            of,
            groups,
            how,
        })
    }

    /// Its members, made anew where they are not remembered.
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

    /// Its members where they are remembered: they cost nothing then.
    pub fn known(&self, from: &[Source]) -> Option<Result<Arc<Made>, String>> {
        let mut last = LAST.lock().unwrap_or_else(|e| e.into_inner());
        let k = last.iter().position(|k| k.0 == from && k.1 == *self)?;
        last[k..].rotate_left(1);
        last.last().map(|k| k.2.clone())
    }

    fn make(&self, from: &[Source]) -> Result<Made, String> {
        let ready = self.ready(from)?;
        let members =
            structure::frame(&ready.bars, &ready.groups, &ready.how).map_err(|e| e.to_string())?;
        let group = |i: usize| ready.bars[members[i].bar].group;
        let like = |i: usize, j: usize| {
            let (a, b) = (&self.groups[group(i)], &self.groups[group(j)]);
            a.size == b.size && a.is.shape == b.is.shape
        };
        let kinds = structure::kinds(&members, like);
        let mut rows: Vec<CutRow> = (kinds.into_iter())
            .map(|k| {
                let (m, g) = (&members[k[0]], &self.groups[group(k[0])]);
                CutRow {
                    size: g.size.clone(),
                    area: g.is.shape.area(),
                    length: m.length,
                    angles: m.angles,
                    turn: m.turn,
                    members: k,
                }
            })
            .collect();
        rows.sort_by(|a, b| (a.size.cmp(&b.size)).then(b.length.total_cmp(&a.length)));
        Ok(Made {
            groups: (0..members.len()).map(group).collect(),
            members,
            rows,
        })
    }
}

type Known = (Vec<Source>, Frames, Result<Arc<Made>, String>);
static LAST: Mutex<Vec<Known>> = Mutex::new(Vec::new());

/// Members of a frame that are the same piece.
#[derive(Clone, Debug, PartialEq)]
pub struct CutRow {
    pub size: String,
    /// Of the section (mm²).
    pub area: f64,
    /// Along its longest side.
    pub length: f64,
    /// Degrees from square; none: cut to the shape of another member.
    pub angles: [Option<f64>; 2],
    /// How far the lean of the second cut is turned from that of the first.
    pub turn: Option<f64>,
    /// Which members of the frame they are.
    pub members: Vec<usize>,
}

impl CutRow {
    /// What a piece as long as this weighs before it is cut (g), with so many g/mm³.
    pub fn mass(&self, density: f64) -> f64 {
        self.area * self.length * density
    }

    /// The cuts at its ends in a few signs: `45° / 45°`, whether they lean the same way.
    pub fn cuts(&self) -> String {
        let turned = |t: &str| format!(", {}", crate::i18n::tf!("turned {}°", t));
        self.cuts_as(crate::i18n::tr("to shape"), turned)
    }

    /// The same with a word for an end cut to the shape of another, and one for how far the
    /// second is turned.
    pub fn cuts_as(&self, shape: &str, turned: impl Fn(&str) -> String) -> String {
        let one = |a: Option<f64>| match a {
            Some(a) => format!("{}°", few(a, 2)),
            None => shape.to_string(),
        };
        let both = format!("{} / {}", one(self.angles[0]), one(self.angles[1]));
        match self.turn.map(|t| few(t.abs(), 1)) {
            Some(t) if t != "0" => {
                let turn = few(self.turn.unwrap_or(0.0), 1);
                let turn = if t == "180" { t } else { turn };
                format!("{both}{}", turned(&turn))
            }
            _ => both,
        }
    }
}

/// A number with at most so many decimals.
fn few(v: f64, decimals: usize) -> String {
    let s = format!("{v:.decimals$}");
    let s = match s.contains('.') {
        true => s.trim_end_matches('0').trim_end_matches('.'),
        false => &s,
    };
    if s == "-0" { "0" } else { s }.to_string()
}

/// A frame's members, each a solid of its own, and what they are cut from.
pub struct Made {
    pub members: Vec<Member>,
    /// The group of each.
    pub groups: Vec<usize>,
    pub rows: Vec<CutRow>,
}

impl Made {
    /// All of them as one body.
    pub fn part(&self) -> Part {
        Part {
            faces: (self.members.iter())
                .flat_map(|m| m.part.faces.iter().cloned())
                .collect(),
            ..Default::default()
        }
    }
}

/// The density used for a cut list where the body has no material: steel (g/mm³).
pub const STEEL: f64 = 7.85e-3;

/// The cut list as CSV text.
pub fn cut_csv(rows: &[CutRow], density: f64) -> String {
    use crate::i18n::tr;
    let head = ["Count", "Section", "Length (mm)", "Cuts", "Mass (kg)"].map(tr);
    let mut out = format!("{}\n", head.join(","));
    for r in rows {
        out += &format!(
            "{},\"{}\",{:.1},\"{}\",{:.3}\n",
            r.members.len(),
            r.size.replace('"', "\"\""),
            r.length,
            r.cuts(),
            1e-3 * r.mass(density)
        );
    }
    out
}

/// The middle of a bar, to write its number at.
pub fn middle(b: &Bar) -> Vec3 {
    let (from, to) = b.path.range();
    b.path.curve.point(0.5 * (from + to))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::derived::{Make, Wires};
    use crate::holding::body;
    use crate::model::{build, Geometry};
    use crate::skeleton::{Cage, Skeleton};
    use nurbix_brep::profiles::{families, find, Shape};
    use nurbix_brep::Xform;

    fn lines(s: Skeleton) -> Geometry {
        Geometry::Linked {
            from: Vec::new(),
            make: Make::Wires(Wires::Skeleton(s)),
        }
    }

    fn group(name: &str, lines: Vec<Along>, which: Which) -> FrameGroup {
        FrameGroup {
            size: name.into(),
            is: Group::of(find(name).unwrap().shape.clone()),
            lines,
            which,
        }
    }

    fn cage(x: f64) -> Skeleton {
        Skeleton::Cage(Cage {
            size: [x, 400.0, 500.0],
            ..Cage::default()
        })
    }

    /// A frame follows its lines, lists its members, and is saved with them.
    #[test]
    fn a_frame_follows_its_lines() {
        let make = |x: f64| {
            let from = vec![Source::new(&body(1, lines(cage(x))), Xform::IDENTITY)];
            let mut f = Frames::new(vec![
                group("SHS 40x40x3", vec![Along::All(0)], Which::All),
                group("RHS 60x40x3", vec![Along::All(0)], Which::Upright),
            ]);
            f.joints.push(Joint {
                at: ((0, 0), 1),
                corner: Corner::Butt,
                first: None,
            });
            let made = f.made(&from).unwrap();
            let make = Make::Frame(Box::new(f));
            (made, Geometry::Linked { from, make })
        };
        let ((m, geom), (n, _)) = (make(600.0), make(900.0));
        assert_eq!(m.members.len(), 12);
        let of = |m: &Made, size: &str| -> Vec<(usize, f64)> {
            let own = m.rows.iter().filter(|r| r.size == size);
            own.map(|r| (r.members.len(), r.length)).collect()
        };
        let posts = of(&m, "RHS 60x40x3");
        assert_eq!(posts.iter().map(|p| p.0).sum::<usize>(), 4);
        assert_eq!(posts, of(&n, "RHS 60x40x3"));
        let longest = |m: &Made| of(m, "SHS 40x40x3")[0].1;
        assert!((longest(&n) - longest(&m) - 300.0).abs() < 1e-6);
        let built = build(&geom);
        assert!(built.error.is_none() && built.volume > 0.0);
        let csv = cut_csv(&m.rows, STEEL);
        assert_eq!(csv.lines().count(), 1 + m.rows.len());
        // saved and read again
        let saved = crate::doc::save_string(&[body(1, lines(cage(600.0))), body(2, geom.clone())]);
        let read = crate::doc::load_string(&saved, 1).unwrap();
        let (Geometry::Linked { make: a, .. }, Geometry::Linked { make: b, .. }) =
            (&read[1].geom, &geom)
        else {
            panic!()
        };
        assert_eq!(a, b);
    }

    /// Every section of the catalogue, and one of a face, is saved with its measures.
    #[test]
    fn sections_are_saved() {
        let face = {
            let p = find("UPE 80").unwrap().shape.profile().unwrap();
            let part = nurbix_brep::extrude(&p, &nurbix_brep::Frame::world(), 5.0).unwrap();
            let flat = (0..part.faces.len()).find_map(|i| {
                let whole = part.faces[i].loops[0].coedges.len() > 4;
                nurbix_brep::profiles::of_face(&part, i).filter(|_| whole)
            });
            Shape::Own(Arc::new(flat.unwrap()))
        };
        let own = FrameGroup {
            size: "Own".into(),
            is: Group {
                shape: face,
                turned: 30.0,
                anchor: [1.0, -1.0],
                mirrored: true,
            },
            lines: vec![Along::Edge(0, EdgeRef::index(3))],
            which: Which::Slanted,
        };
        let mut groups: Vec<FrameGroup> = (families().iter())
            .map(|f| group(&f.sizes[0].name, vec![Along::All(0)], Which::Level))
            .collect();
        groups.push(own);
        let f = Frames {
            corner: Corner::Butt,
            fitted: false,
            gap: 1.5,
            back: 4.0,
            joints: vec![Joint {
                at: ((0, 2), 1),
                corner: Corner::Mitre,
                first: Some((0, 3)),
            }],
            groups,
        };
        let geom = Geometry::Linked {
            from: vec![Source::new(&body(1, lines(cage(600.0))), Xform::IDENTITY)],
            make: Make::Frame(Box::new(f.clone())),
        };
        let saved = crate::doc::save_string(&[body(1, lines(cage(600.0))), body(2, geom)]);
        let read = crate::doc::load_string(&saved, 1).unwrap();
        let Geometry::Linked {
            make: Make::Frame(g),
            ..
        } = &read[1].geom
        else {
            panic!()
        };
        assert_eq!(**g, f);
    }

    /// The edges of a solid carry members too.
    #[test]
    fn a_box_is_framed() {
        let solid = Geometry::Box {
            sx: 500.0,
            sy: 300.0,
            sz: 400.0,
        };
        let from = vec![Source::new(&body(1, solid), Xform::IDENTITY)];
        let f = Frames::new(vec![group("L 40x40x4", vec![Along::All(0)], Which::All)]);
        let made = f.made(&from).unwrap();
        assert_eq!(made.members.len(), 12);
        assert!(f.known(&from).is_some());
        let none = Frames::new(vec![group("L 40x40x4", Vec::new(), Which::All)]);
        assert!(none.made(&from).is_err());
    }
}
