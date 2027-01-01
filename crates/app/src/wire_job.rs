//! A wire cutting job: openings and outlines of solids cut by the wire of a wire erosion
//! machine, in one pass or several.
//!
//! The outlines are found from the solids' walls ([`crate::wire_rings`]); each has a start hole,
//! a place where the wire enters its wall, and, where the piece inside is the work, a tab it
//! hangs on until everything else is finished. The wire's way is worked out by
//! [`nurbix_mesh::wire`] and every line it stands in is held against the solids: what would cut
//! into one is said and left out of the job.

use crate::i18n::tf;
use crate::job::{FacePick, Output};
use crate::model::{Body, BuiltCache};
use crate::tooling::num;
use crate::wire_rings::{rings, Ring};
use nurbix_brep::{Part, TessParams, Xform};
use nurbix_mesh::control::{Part as Text, Style};
use nurbix_mesh::offset2d;
use nurbix_mesh::post::Dialect;
use nurbix_mesh::setup::Side;
use nurbix_mesh::tree::Tree;
use nurbix_mesh::wire::{self, lines, Cut, How, Outline, Pass as Going, Seg};
use nurbix_mesh::wire_post;
use nurbix_nurbs::Vec3;
use serde::{Deserialize, Serialize};
use std::sync::Arc;

type P2 = [f64; 2];

/// One time along the wall.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Pass {
    /// How far the wire's middle keeps off the finished wall (mm).
    pub off: f64,
    /// The numbers of its cutting data and of that distance in the control's tables.
    pub data: u32,
    pub register: u32,
    /// How much wall it cuts (mm² a minute), for the time it takes.
    pub rate: f64,
}

/// Where the program counts from.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case", tag = "at")]
pub enum Zero {
    /// The parts' corner of least X and Y.
    #[default]
    Corner,
    /// Their middle.
    Middle,
    /// A point of the world.
    Point { p: [f64; 3] },
}

/// How an outline is cut. The ones a job does not name are cut as they are found.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Line {
    /// Its longest wall: which outline it is.
    pub face: FacePick,
    pub on: bool,
    /// The start hole in the program's X and Y.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub start: Option<P2>,
    /// Where the wire enters its wall, as a share of the way round.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub entry: Option<f64>,
    /// How much of it is left standing until all passes are done (mm).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tab: Option<f64>,
}

/// What a wire cuts out of which bodies, and how.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Job {
    /// The bodies (none: all that are visible).
    #[serde(default)]
    pub parts: Vec<u64>,
    /// The way the wire comes from above, and the program's X, in the world.
    pub toward: [f64; 3],
    pub x: [f64; 3],
    #[serde(default)]
    pub zero: Zero,
    /// The wire's diameter.
    pub wire: f64,
    pub passes: Vec<Pass>,
    /// The control keeps the wire off the outline; otherwise the program has the wire's own way.
    #[serde(default = "yes")]
    pub compensate: bool,
    /// How far past its beginning a closed outline is cut.
    pub over: f64,
    /// A start hole outside lies this far off the part.
    pub away: f64,
    /// How high the work lies over the table.
    #[serde(default)]
    pub table: f64,
    #[serde(default)]
    pub lines: Vec<Line>,
    #[serde(default = "output")]
    pub output: Output,
}

fn yes() -> bool {
    true
}

fn output() -> Output {
    Output {
        controller: Dialect::Robocut.key().into(),
        ..Output::default()
    }
}

/// `n` passes of a wire `thick` across as they are to begin with: what the machine's own tables
/// say of the wire, the material and its height goes before these.
pub fn usual(n: usize, thick: f64) -> Vec<Pass> {
    let r = 0.5 * thick;
    // (a pass leaves the ones after it something to take; the last one keeps its spark off)
    let left = [0.065, 0.025, 0.014, 0.01];
    (0..n.max(1))
        .map(|k| {
            let more = match n {
                1 => 0.02,
                _ => left[k.min(3)],
            };
            Pass {
                off: ((r + more) * 1000.0).round() / 1000.0,
                data: k as u32 + 1,
                register: k as u32 + 1,
                rate: [120.0, 200.0, 250.0, 250.0][k.min(3)],
            }
        })
        .collect()
}

impl Default for Job {
    fn default() -> Self {
        Job {
            parts: Vec::new(),
            toward: [0.0, 0.0, 1.0],
            x: [1.0, 0.0, 0.0],
            zero: Zero::default(),
            wire: 0.25,
            passes: usual(3, 0.25),
            compensate: true,
            over: 0.2,
            away: 5.0,
            table: 0.0,
            lines: Vec::new(),
            output: output(),
        }
    }
}

impl Job {
    /// What the outlines are found from: the same for jobs that differ in nothing else.
    fn same_work(&self, o: &Job) -> bool {
        self.parts == o.parts && self.toward == o.toward && self.x == o.x && self.zero == o.zero
    }

    pub fn style(&self) -> Result<Arc<Style>, String> {
        Ok(self.output.post()?.style())
    }
}

/// The bodies a job cuts.
#[derive(Clone)]
pub struct Input {
    pub parts: Vec<(u64, String, Arc<Part>, Xform)>,
}

impl Input {
    pub fn of(job: &Job, bodies: &[Body], cache: &BuiltCache) -> Result<Input, String> {
        let mut parts = Vec::new();
        let mut meshes = 0;
        for b in bodies {
            let asked = match job.parts.is_empty() {
                true => b.visible,
                false => job.parts.contains(&b.id),
            };
            let Some(built) = cache.get(b.id).filter(|_| asked) else {
                continue;
            };
            match &built.part {
                Some(p) if !p.faces.is_empty() => {
                    parts.push((b.id, b.name.clone(), p.clone(), b.world_xform()));
                }
                _ if !built.mesh.triangles.is_empty() => meshes += 1,
                _ => {}
            }
        }
        match (parts.is_empty(), meshes) {
            (false, _) => Ok(Input { parts }),
            (true, 0) => Err("there is no body to cut".into()),
            (true, _) => Err(
                "a wire cuts along exact faces only, and these are triangles (Mesh to solid makes a solid of them)"
                    .into(),
            ),
        }
    }

    pub fn ids(&self) -> Vec<u64> {
        self.parts.iter().map(|p| p.0).collect()
    }
}

/// A solid's triangles, and how far they may lie off its faces.
struct Skin {
    tree: Tree,
    sag: f64,
}

/// The work as the machine has it: the outlines there are, whatever is cut of them.
pub struct Stage {
    job: Job,
    /// The program's axes in the world, its zero at the height of the work's underside.
    pub side: Side,
    /// How high the work is.
    pub high: f64,
    /// Which part each ring is of.
    pub rings: Vec<(usize, Ring)>,
    names: Vec<String>,
    ids: Vec<u64>,
    skins: Vec<Skin>,
    /// Why walls that look like outlines are none.
    pub wrong: Vec<String>,
}

fn vec(a: [f64; 3]) -> Vec3 {
    Vec3::new(a[0], a[1], a[2])
}

/// Curves no arc fits are cut in straight moves this near to them.
const TOL: f64 = 0.002;

impl Stage {
    pub fn of(job: &Job, input: &Input) -> Result<Stage, String> {
        use rayon::prelude::*;
        let side = Side::new(Vec3::ZERO, vec(job.x), vec(job.toward))
            .ok_or("the wire has no direction")?;
        let to = crate::job::placement(&side);
        let placed: Vec<Part> = (input.parts.par_iter())
            .map(|(_, _, p, at)| p.transformed(&at.then(&to)))
            .collect();
        let meshes: Vec<_> = (placed.par_iter())
            .map(|p| {
                let shown = TessParams::for_part(p);
                let fine = TessParams {
                    deflection: shown.deflection.min(0.01),
                    max_angle: shown.max_angle.min(0.1),
                    ..shown
                };
                let (mesh, _, _) = nurbix_brep::tessellate_part_healed(p, &fine);
                (mesh, fine.deflection)
            })
            .collect();
        let (mut lo, mut hi) = (
            Vec3::new(1.0, 1.0, 1.0) * f64::MAX,
            Vec3::new(1.0, 1.0, 1.0) * f64::MIN,
        );
        for (l, h) in meshes.iter().filter_map(|(m, _)| m.bounds()) {
            lo = Vec3::new(lo.x.min(l.x), lo.y.min(l.y), lo.z.min(l.z));
            hi = Vec3::new(hi.x.max(h.x), hi.y.max(h.y), hi.z.max(h.z));
        }
        if hi.z <= lo.z + 1e-3 {
            return Err("there is no body to cut".into());
        }
        let o = match job.zero {
            Zero::Corner => lo,
            Zero::Middle => (lo + hi) * 0.5,
            Zero::Point { p } => side.to(vec(p)),
        };
        let o = Vec3::new(o.x, o.y, lo.z);
        let moved = Xform {
            t: o * -1.0,
            ..Xform::IDENTITY
        };
        let side = Side {
            o: side.from(o),
            ..side
        };
        let high = hi.z - lo.z;
        let parts: Vec<Part> = placed.par_iter().map(|p| p.transformed(&moved)).collect();
        let skins = (meshes.into_par_iter())
            .map(|(mut m, sag)| {
                m.vertices.iter_mut().for_each(|v| *v += o * -1.0);
                Skin {
                    tree: Tree::new(&m),
                    sag,
                }
            })
            .collect();
        let (mut all, mut wrong) = (Vec::new(), Vec::new());
        for (k, p) in parts.iter().enumerate() {
            let (r, why) = rings(p, [0.0, high], TOL);
            all.extend(r.into_iter().map(|r| (k, r)));
            wrong.extend(why);
        }
        if all.is_empty() {
            return Err(wrong.into_iter().next().unwrap_or_else(|| {
                "no closed outline of straight walls goes round the wire's way: choose another direction".into()
            }));
        }
        // openings first, the nearest next; what the parts hang on comes last
        let middle = |r: &Ring| {
            let p = &lines(&r.walls, 0.1)[0];
            let sum = p.iter().fold([0.0; 2], |s, p| [s[0] + p[0], s[1] + p[1]]);
            let n = p.len().max(1) as f64;
            [sum[0] / n, sum[1] / n]
        };
        let mut left: Vec<(usize, Ring, P2)> = (all.into_iter())
            .map(|(k, r)| (k, middle(&r), r))
            .map(|(k, m, r)| (k, r, m))
            .collect();
        let mut rings = Vec::with_capacity(left.len());
        let mut at = [0.0; 2];
        while !left.is_empty() {
            let far = |p: &P2| (p[0] - at[0]).hypot(p[1] - at[1]);
            let order = |a: &(usize, Ring, P2), b: &(usize, Ring, P2)| {
                (!a.1.inside)
                    .cmp(&!b.1.inside)
                    .then(far(&a.2).total_cmp(&far(&b.2)))
            };
            let next = (0..left.len())
                .min_by(|a, b| order(&left[*a], &left[*b]))
                .unwrap_or(0);
            let (k, r, m) = left.remove(next);
            at = m;
            rings.push((k, r));
        }
        Ok(Stage {
            job: job.clone(),
            side,
            high,
            rings,
            names: input.parts.iter().map(|p| p.1.clone()).collect(),
            ids: input.ids(),
            skins,
            wrong,
        })
    }

    /// Whether `job` is about the same work (the bodies being the same too).
    pub fn fits(&self, job: &Job) -> bool {
        self.job.same_work(job)
    }

    /// Where the wire standing in `low`–`high`, `thick` on both sides across `way`, goes through
    /// a solid: which one, and the place.
    fn through(&self, low: P2, high: P2, way: P2, keep: f64) -> Option<(usize, Vec3)> {
        let (a, b) = (
            Vec3::new(low[0], low[1], 0.0),
            Vec3::new(high[0], high[1], self.high),
        );
        let d = b - a;
        let long = d.length();
        let d = d / long;
        // (from under the work to above it: the faces there are met too)
        let (a, long) = (a - d, long + 2.0);
        for (k, s) in self.skins.iter().enumerate() {
            let off = (keep - (2.0 * s.sag).max(0.02)).max(0.0);
            for side in [0.0, off, -off] {
                let o = a + Vec3::new(way[1], -way[0], 0.0) * side;
                if let Some((t, _)) = s.tree.first(o, d, long) {
                    return Some((k, o + d * t));
                }
                if off == 0.0 {
                    break;
                }
            }
        }
        None
    }

    /// Where the wire cuts into the solids on its way, each pass keeping its distance.
    fn cuts_into(&self, cut: &Cut, passes: &[Going], r: f64) -> Option<(usize, Vec3)> {
        use rayon::prelude::*;
        let long = |w: &wire::Wall| w.low.length().max(w.high.length());
        let all: f64 = cut.runs.iter().flat_map(|r| &r.way).map(long).sum();
        let step = (all / 20_000.0).max(0.25);
        let mut at = Vec::new();
        for run in &cut.runs {
            let keep = passes.get(run.pass).map_or(r, |p| p.off);
            for w in &run.way {
                let n = (long(w) / step).ceil().max(1.0) as usize;
                for i in 0..=n {
                    let t = i as f64 / n as f64;
                    let way = match w.low.length() > 1e-9 {
                        true => w.low.way(t),
                        false => w.high.way(t),
                    };
                    at.push((w.low.at(t), w.high.at(t), way, keep));
                }
            }
        }
        at.par_iter()
            .find_map_first(|(l, h, w, keep)| self.through(*l, *h, *w, *keep))
    }
}

/// An outline as the job cuts it.
pub struct Made {
    /// Which of the stage's rings, and of the job's lines.
    pub ring: usize,
    pub line: usize,
    pub title: String,
    pub start: P2,
    /// Where the wire enters, as a share of the way round, and the tab.
    pub entry: f64,
    pub tab: f64,
    pub cut: Result<Cut, String>,
    /// Where the wire would cut into the work.
    pub into: Option<String>,
    /// What is worth knowing of it.
    pub notes: Vec<String>,
    pub minutes: f64,
}

impl Made {
    pub fn sound(&self) -> bool {
        self.cut.is_ok() && self.into.is_none()
    }

    pub fn trouble(&self) -> Option<&str> {
        match (&self.cut, &self.into) {
            (Err(e), _) | (_, Some(e)) => Some(e),
            _ => None,
        }
    }
}

/// A job worked out.
pub struct Planned {
    pub stage: Arc<Stage>,
    /// In the order they are cut.
    pub lines: Vec<Made>,
    pub minutes: f64,
    /// The program, or why there is none.
    pub program: Result<String, String>,
}

/// The place inside both outlines of a ring that lies farthest from its walls, and how far.
fn deepest(r: &Ring) -> (P2, f64) {
    let l = lines(&r.walls, 0.02);
    let deep = |p: P2| {
        (0..2)
            .map(|k| {
                let l = std::slice::from_ref(&l[k]);
                let d = offset2d::distance(l, p);
                match offset2d::inside(l, p) {
                    true => d,
                    false => -d,
                }
            })
            .fold(f64::MAX, f64::min)
    };
    let (mut lo, mut hi) = ([f64::MAX; 2], [f64::MIN; 2]);
    for p in l.iter().flatten() {
        for k in 0..2 {
            (lo[k], hi[k]) = (lo[k].min(p[k]), hi[k].max(p[k]));
        }
    }
    let middle = [0.5 * (lo[0] + hi[0]), 0.5 * (lo[1] + hi[1])];
    let mut best = (middle, deep(middle));
    let mut size = [hi[0] - lo[0], hi[1] - lo[1]];
    for round in 0..12 {
        let (c, n) = (best.0, if round == 0 { 24 } else { 8 });
        for i in 0..=n {
            for j in 0..=n {
                let at = |i: i32, k: usize| c[k] + size[k] * (f64::from(i) / f64::from(n) - 0.5);
                let p = [at(i, 0), at(j, 1)];
                let d = deep(p);
                // (not for a hair's breadth: the middle of a slot stays its middle)
                if d > best.1 + 1e-6 {
                    best = (p, d);
                }
            }
        }
        size = size.map(|s| 0.3 * s);
    }
    best
}

/// Where along a ring the wire had best enter, as a share of the way round, and the start hole
/// for it.
fn places(stage: &Stage, r: &Ring, job: &Job, start: Option<P2>) -> (f64, P2) {
    let all = r.length().max(1e-9);
    let mut walls: Vec<(f64, f64, P2, P2, bool)> = Vec::new();
    let mut gone = 0.0;
    for w in &r.walls {
        let l = w.low.length();
        let (a, b) = (w.low.at(0.5), w.high.at(0.5));
        let t = w.low.way(0.5);
        let n = [t[1], -t[0]];
        // (the one of the two farther out)
        let beyond = (b[0] - a[0]) * n[0] + (b[1] - a[1]) * n[1];
        let out = if beyond > 0.0 { b } else { a };
        let line = matches!(w.low, Seg::Line { .. });
        walls.push((l, (gone + 0.5 * l) / all, out, n, line && !w.leans()));
        gone += l;
    }
    let whole = walls.len() == 1;
    let share = |w: &(f64, f64, P2, P2, bool)| if whole { 0.0 } else { w.1 };
    if r.inside {
        let start = start.unwrap_or_else(|| deepest(r).0);
        // the nearest wall with room to come in on, a straight one if there is one
        let enough = (0.05 * all).min(2.0);
        let key = |w: &&(f64, f64, P2, P2, bool)| {
            let far = (w.2[0] - start[0]).hypot(w.2[1] - start[1]);
            far * if w.4 { 1.0 } else { 1.5 }
        };
        let best = (walls.iter())
            .filter(|w| w.0 >= enough)
            .min_by(|a, b| key(a).total_cmp(&key(b)));
        return (best.map_or(0.0, share), start);
    }
    walls.sort_by(|a, b| b.4.cmp(&a.4).then(b.0.total_cmp(&a.0)));
    let off = |w: &(f64, f64, P2, P2, bool), by: f64| [w.2[0] + w.3[0] * by, w.2[1] + w.3[1] * by];
    if let Some(s) = start {
        // the wall that faces the hole given
        let key = |w: &&(f64, f64, P2, P2, bool)| {
            let d = [s[0] - w.2[0], s[1] - w.2[1]];
            let long = d[0].hypot(d[1]);
            let facing = d[0] * w.3[0] + d[1] * w.3[1] > 0.5 * long;
            long * if facing { 1.0 } else { 10.0 }
        };
        let best = walls.iter().min_by(|a, b| key(a).total_cmp(&key(b)));
        return (best.map_or(0.0, share), s);
    }
    // one with nothing in the way there
    let away = job.away.max(job.wire);
    let free = |w: &&(f64, f64, P2, P2, bool)| {
        (0..=8).all(|k| {
            let p = off(w, 0.2 + (away - 0.2) * f64::from(k) / 8.0);
            stage.through(p, p, w.3, job.wire).is_none()
        })
    };
    let best = walls.iter().take(40).find(free).or(walls.first());
    best.map_or((0.0, [0.0; 2]), |w| (share(w), off(w, away)))
}

/// Corners of a ring the wire is too round for.
fn round_corners(r: &Ring) -> usize {
    let n = r.walls.len();
    (0..n)
        .filter(|i| {
            let (a, b) = (&r.walls[*i].low, &r.walls[(i + 1) % n].low);
            let (a, b) = (a.way(1.0), b.way(0.0));
            a[0] * b[1] - a[1] * b[0] < -0.05
        })
        .count()
}

fn round3(v: f64) -> f64 {
    (v * 1000.0).round() / 1000.0
}

/// The job's outlines found, cut and checked, and its program. `stage`: the work as it was seen
/// before, used again where it still is. The job comes back with every outline it has.
pub fn plan(job: &Job, input: &Input, stage: Option<Arc<Stage>>) -> Result<(Job, Planned), String> {
    use rayon::prelude::*;
    let mut job = job.clone();
    if job.passes.is_empty() {
        return Err("the job has no pass".into());
    }
    let least = job.passes.iter().map(|p| p.off).fold(f64::MAX, f64::min);
    if least < 0.5 * job.wire - 1e-9 {
        return Err(format!(
            "a pass keeps the wire's middle {least} mm off the wall, less than half the wire"
        ));
    }
    let stage = match stage {
        Some(s) => s,
        None => Arc::new(Stage::of(&job, input)?),
    };
    let style = job.style()?;
    let how = How {
        z: [0.0, stage.high],
        table: job.table,
        passes: (job.passes.iter())
            .map(|p| Going {
                off: p.off,
                data: p.data,
                register: p.register,
                feed: (p.rate / stage.high).max(1e-3),
            })
            .collect(),
        over: job.over,
        control: job.compensate,
        // (the two outlines where the control is told both, as it can follow any wall)
        angle: style.empty(Text::WireLean) && !style.empty(Text::TaperLeft),
        tol: TOL,
    };
    // the job's lines told from each other by their walls
    let mut which: Vec<Option<usize>> = vec![None; stage.rings.len()];
    for (i, l) in job.lines.iter().enumerate() {
        let Some(part) = stage.ids.iter().position(|id| *id == l.face.body) else {
            continue;
        };
        let face = l.face.resolve(&input.parts[part].2);
        let ring = (0..stage.rings.len()).find(|r| {
            let (k, ring) = &stage.rings[*r];
            which[*r].is_none() && *k == part && Some(ring.main) == face
        });
        if let Some(r) = ring {
            which[r] = Some(i);
        }
    }
    let (mut holes, mut opens, mut outs) = (0, 0, 0);
    let titles: Vec<String> = (stage.rings.iter())
        .map(|(k, r)| {
            let round = match (&r.walls[..], r.leans()) {
                ([w], false) => match w.low {
                    Seg::Arc { a, c, .. } => Some(2.0 * (a[0] - c[0]).hypot(a[1] - c[1])),
                    _ => None,
                },
                _ => None,
            };
            let n = match (r.inside, round) {
                (true, Some(_)) => &mut holes,
                (true, None) => &mut opens,
                _ => &mut outs,
            };
            *n += 1;
            let title = match (r.inside, round) {
                (true, Some(d)) => tf!("Hole {}, Ø{}", n, num(round3(d))),
                (true, None) => tf!("Opening {}", n),
                (false, _) => tf!("Outline {}", n),
            };
            match stage.names.len() > 1 {
                true => format!("{title}, {}", stage.names[*k]),
                false => title,
            }
        })
        .collect();
    let made: Vec<Made> = (0..stage.rings.len())
        .into_par_iter()
        .map(|i| {
            let (_, ring) = &stage.rings[i];
            let set = which[i].map(|k| &job.lines[k]);
            let (entry, start) = places(&stage, ring, &job, set.and_then(|l| l.start));
            let entry = set.and_then(|l| l.entry).unwrap_or(entry);
            let long = ring.length();
            // (an outline is the work itself: it hangs on a tab until it is finished)
            let usual = match !ring.inside && job.passes.len() > 1 {
                true => round3((0.1 * long).min(3.0)),
                false => 0.0,
            };
            let tab = set.and_then(|l| l.tab).unwrap_or(usual);
            let outline = Outline {
                walls: ring.walls.clone(),
                start,
                entry: entry.clamp(0.0, 1.0) * long,
                tab,
                title: titles[i].clone(),
            };
            let cut = wire::cut(&outline, &how);
            let into = cut.as_ref().ok().and_then(|c| {
                let (k, p) = stage.cuts_into(c, &how.passes, 0.5 * job.wire)?;
                Some(format!(
                    "the wire cuts into '{}' at X {:.2}, Y {:.2}, {:.2} mm above its underside",
                    stage.names[k], p.x, p.y, p.z
                ))
            });
            let mut notes = Vec::new();
            let round = round_corners(ring);
            if round > 0 {
                notes.push(tf!(
                    "{} inner corners stay as round as the wire makes them: a radius of {} mm",
                    round,
                    num(round3(least))
                ));
            }
            let minutes = cut.as_ref().map_or(0.0, |c| c.minutes(&how.passes));
            Made {
                ring: i,
                line: which[i].unwrap_or(usize::MAX),
                title: titles[i].clone(),
                start,
                entry,
                tab,
                cut,
                into,
                notes,
                minutes,
            }
        })
        .collect();
    let mut made = made;
    for m in made.iter_mut().filter(|m| m.line == usize::MAX) {
        let (k, ring) = &stage.rings[m.ring];
        let part = &input.parts[*k];
        let Some(face) = FacePick::of(part.0, &part.2, ring.main) else {
            continue;
        };
        m.line = job.lines.len();
        job.lines.push(Line {
            face,
            on: m.sound(),
            start: None,
            entry: None,
            tab: None,
        });
    }
    // as the job has them, and those it has lost left out
    made.sort_by_key(|m| m.line);
    let mut kept = Vec::with_capacity(made.len());
    for (n, m) in made.iter_mut().enumerate() {
        if let Some(l) = job.lines.get(m.line) {
            kept.push(l.clone());
            m.line = n;
        }
    }
    job.lines = kept;
    let on: Vec<&Made> = made.iter().filter(|m| job.lines[m.line].on).collect();
    let minutes = on.iter().map(|m| m.minutes).sum();
    let program = program(&job, &stage, &how, &on);
    Ok((
        job,
        Planned {
            stage,
            lines: made,
            minutes,
            program,
        },
    ))
}

fn program(job: &Job, stage: &Stage, how: &How, on: &[&Made]) -> Result<String, String> {
    if let Some(m) = on.iter().find(|m| !m.sound()) {
        return Err(format!(
            "'{}' cannot be cut as it is: change it or leave it out",
            m.title
        ));
    }
    let cuts: Vec<Cut> = (on.iter())
        .filter_map(|m| m.cut.as_ref().ok())
        .cloned()
        .collect();
    if cuts.is_empty() {
        return Err("no outline is chosen".into());
    }
    let n = |v: f64| num(round3(v));
    let mut notes = vec![
        stage.names.join(", "),
        format!("wire {} mm, work {} mm high", n(job.wire), n(stage.high)),
        match job.zero {
            Zero::Corner => "zero: the work's corner of least X and Y".to_string(),
            Zero::Middle => "zero: the middle of the work".to_string(),
            Zero::Point { .. } => "zero: a point of one's own".to_string(),
        },
    ];
    for (k, p) in job.passes.iter().enumerate() {
        notes.push(format!("pass {}: {} mm off the wall", k + 1, n(p.off)));
    }
    for m in on {
        let [x, y] = m.start;
        notes.push(format!("start hole X{} Y{}: {}", n(x), n(y), m.title));
    }
    let post = job.output.post()?;
    wire_post::write(&cuts, how, &notes, &post)
}

/// For a picture: a die with a round hole and an opening whose walls lean under its land.
pub fn demo_die() -> Result<Part, String> {
    use nurbix_brep::{boolean, extrude, loft, Frame, Profile};
    use nurbix_mesh::csg::BoolOp;
    let err = |e: &dyn std::fmt::Display| e.to_string();
    let at = |x: f64, y: f64, z: f64| {
        Frame::new(
            Vec3::new(x, y, z),
            Vec3::new(0.0, 0.0, 1.0),
            Vec3::new(1.0, 0.0, 0.0),
        )
    };
    let (wide, deep, more) = (36.0, 24.0, 24.0 * 4f64.to_radians().tan());
    let land = Profile::rounded_rectangle(wide, deep, 5.0);
    let relief = Profile::rounded_rectangle(wide + 2.0 * more, deep + 2.0 * more, 5.0 + more);
    let block = Profile::rounded_rectangle(90.0, 50.0, 4.0).with_circular_hole([18.0, 25.0], 7.0);
    let die = extrude(&block, &at(0.0, 0.0, 0.0), 30.0).map_err(|e| err(&e))?;
    let (x, y) = (40.0, 0.5 * (50.0 - deep));
    let below = loft(
        &relief,
        &at(x - more, y - more, 0.0),
        &land,
        &at(x, y, 24.0),
    )
    .map_err(|e| err(&e))?;
    let above = extrude(&land, &at(x, y, 24.0), 6.0).map_err(|e| err(&e))?;
    let die = boolean(&die, &below, BoolOp::Subtract).map_err(|e| err(&e))?;
    boolean(&die, &above, BoolOp::Subtract).map_err(|e| err(&e))
}

/// What became of a job, a line for each thing: for the command line and the assistant.
pub fn report(job: &Job, p: &Planned) -> Vec<String> {
    let n = |v: f64| num(round3(v));
    let mut out = vec![format!(
        "{} outline{} found, the work {} mm high",
        p.lines.len(),
        if p.lines.len() == 1 { "" } else { "s" },
        n(p.stage.high)
    )];
    for (k, m) in p.lines.iter().enumerate() {
        let (on, ring) = (job.lines[m.line].on, &p.stage.rings[m.ring].1);
        let lean = match &m.cut {
            Ok(c) if c.lean > 1e-9 => format!(", leans up to {:.2}°", c.lean.to_degrees()),
            _ => String::new(),
        };
        out.push(format!(
            "{}. {} ({}): {} mm round{lean}, start hole X{} Y{}, entered at {:.3} of the way round, tab {} mm, {:.0} min",
            k + 1,
            m.title,
            if on { "cut" } else { "left out" },
            n(ring.length()),
            n(m.start[0]),
            n(m.start[1]),
            m.entry,
            n(m.tab),
            m.minutes
        ));
        if let Some(t) = m.trouble() {
            out.push(format!("   WARNING: {t}"));
        }
        out.extend(m.notes.iter().map(|n| format!("   {n}")));
    }
    let other = p.stage.wrong.iter().take(3);
    out.extend(other.map(|w| format!("other walls are no outline: {w}")));
    out.push(format!("about {:.0} min by the rates given", p.minutes));
    if let Err(e) = &p.program {
        out.push(format!("NO PROGRAM: {e}"));
    }
    out
}

/// The program written to `path`; what is said of it.
pub fn write_file(p: &Planned, path: &std::path::Path) -> Result<String, String> {
    let text = p.program.as_ref().map_err(String::clone)?;
    std::fs::write(path, text).map_err(|e| format!("{}: {e}", path.display()))?;
    Ok(tf!(
        "{} lines of G-code written to {}",
        text.lines().count(),
        path.display()
    ))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wire_rings::tests::{at, die, slotted};
    use nurbix_brep::primitives::box_part;
    use nurbix_brep::profile::{circle_loop, extrude, Profile};
    use nurbix_brep::Frame;

    fn input(parts: &[Part]) -> Input {
        let of = |(k, p): (usize, &Part)| {
            let name = format!("Body {}", k + 1);
            (k as u64 + 1, name, Arc::new(p.clone()), Xform::IDENTITY)
        };
        Input {
            parts: parts.iter().enumerate().map(of).collect(),
        }
    }

    fn run(job: &Job, parts: &[Part]) -> (Job, Planned) {
        let (job, p) = plan(job, &input(parts), None).unwrap();
        println!("{}", report(&job, &p).join("\n"));
        (job, p)
    }

    fn plate(wide: f64) -> Part {
        let p = Profile {
            holes: vec![circle_loop([20.0, 20.0], 6.0, false)],
            ..Profile::rectangle(wide, 40.0)
        };
        extrude(&p, &Frame::world(), 20.0).unwrap()
    }

    #[test]
    fn a_plate_is_cut_opening_first() {
        let (job, p) = run(&Job::default(), &[plate(60.0)]);
        assert_eq!(p.lines.len(), 2);
        let (hole, out) = (&p.lines[0], &p.lines[1]);
        assert!(hole.sound() && out.sound());
        assert!(job.lines.iter().all(|l| l.on));
        assert!((hole.start[0] - 20.0).abs() < 1e-3 && (hole.start[1] - 20.0).abs() < 1e-3);
        assert!(hole.tab == 0.0 && out.tab == 3.0);
        // off the middle of a long side
        let [x, y] = out.start;
        assert!((x - 30.0).abs() < 1e-6 && (y + 5.0).abs() < 1e-6 || (y - 45.0).abs() < 1e-6);
        let text = p.program.unwrap();
        assert!(text.contains("M60") && text.contains("G42") && !text.contains("G51"));
        assert!(text.contains("START HOLE X20 Y20"), "{text}");
        // the time: 120, 200 and 250 mm² a minute along both
        let wall = 20.0 * (std::f64::consts::TAU * 6.0 + 200.0);
        let about = wall * (1.0 / 120.0 + 1.0 / 200.0 + 1.0 / 250.0);
        assert!(
            (p.minutes / about - 1.0).abs() < 0.15,
            "{} {about}",
            p.minutes
        );

        // what was set stays with its outline when the part changes
        let mut job = job;
        job.lines[1].tab = Some(5.0);
        job.lines[1].start = Some([-8.0, 20.0]);
        job.lines.swap(0, 1);
        let (job, p) = run(&job, &[plate(70.0)]);
        assert_eq!((job.lines.len(), p.lines.len()), (2, 2));
        assert!(!p.stage.rings[p.lines[0].ring].1.inside);
        assert!(p.lines[0].tab == 5.0 && p.lines[0].start == [-8.0, 20.0]);
        assert!(p.lines[0].sound(), "{:?}", p.lines[0].trouble());
        // (entered where the hole lies)
        let ring = &p.stage.rings[p.lines[0].ring].1;
        let (mut gone, mut at) = (p.lines[0].entry * ring.length(), [0.0; 2]);
        for w in &ring.walls {
            let l = w.low.length();
            if (0.0..=l).contains(&gone) {
                at = w.low.at(gone / l);
            }
            gone -= l;
        }
        assert!(at[0].abs() < 1e-6 && (at[1] - 20.0).abs() < 1e-6, "{at:?}");
    }

    #[test]
    fn what_would_cut_into_the_part_is_left_out() {
        let (job, p) = run(&Job::default(), &[slotted()]);
        assert_eq!(p.lines.len(), 3);
        for m in &p.lines {
            let whole = p.stage.rings[m.ring].1.length() > 139.0;
            assert_eq!(m.sound(), whole);
            assert_eq!(job.lines[m.line].on, whole);
            assert!(whole || m.trouble().unwrap().contains("cuts into"));
        }
        assert!(p.program.is_ok());
        // asked for all the same there is no program
        let mut all = job.clone();
        all.lines.iter_mut().for_each(|l| l.on = true);
        let (_, p) = run(&all, &[slotted()]);
        assert!(p.program.unwrap_err().contains("cannot be cut as it is"));
    }

    #[test]
    fn a_die_is_cut_upright_and_leaning() {
        let (job, p) = run(&Job::default(), &[die()]);
        assert_eq!(p.lines.len(), 3);
        assert!(p.lines.iter().all(Made::sound));
        assert!(job.lines.iter().all(|l| l.on));
        // wider below: the upper end leans in, by an angle a ROBOCUT is told
        let text = p.program.unwrap();
        assert!(text.contains("T2."), "{text}");
        assert!(text.contains("J0. I25.") && text.contains("G50"), "{text}");
        // both outlines for a control that takes them
        let mut job = job;
        job.output.controller = Dialect::Accutex.key().into();
        let (_, p) = run(&job, &[die()]);
        let text = p.program.unwrap();
        assert!(text.contains(" U") && text.contains(" V") && text.contains("M15 P11"));
        // and looked at from below the same walls are cut
        let under = Job {
            toward: [0.0, 0.0, -1.0],
            ..Job::default()
        };
        let (_, p) = run(&under, &[die()]);
        assert!(p.lines.len() == 3 && p.lines.iter().all(Made::sound));
        // across the block only its outside is there
        let across = Job {
            toward: [1.0, 0.0, 0.0],
            x: [0.0, 1.0, 0.0],
            ..Job::default()
        };
        let (_, p) = run(&across, &[die()]);
        // (not the halves on both sides of its opening)
        let sound: Vec<&Made> = p.lines.iter().filter(|m| m.sound()).collect();
        assert!(p.lines.len() == 3 && sound.len() == 1);
        assert!((p.stage.rings[sound[0].ring].1.length() - 150.0).abs() < 1e-6);
        assert!((p.stage.high - 50.0).abs() < 1e-9);
    }

    #[test]
    fn start_holes_keep_out_of_the_parts_beside() {
        // two blocks 4 mm apart, a third across their front
        let parts = [
            box_part(40.0, 20.0, 15.0),
            at(&box_part(40.0, 20.0, 15.0), 0.0, 24.0, 0.0),
            at(&box_part(60.0, 20.0, 15.0), 0.0, -24.0, 0.0),
        ];
        let (_, p) = run(&Job::default(), &parts);
        assert_eq!(p.lines.len(), 3);
        for m in &p.lines {
            assert!(m.sound(), "{:?}", m.trouble());
            let [x, y] = m.start;
            let p = [x + 0.0, y - 24.0];
            let held = |x0: f64, y0: f64, w: f64| {
                (x0..x0 + w).contains(&p[0]) && (y0..y0 + 20.0).contains(&p[1])
            };
            assert!(!held(0.0, 0.0, 40.0) && !held(0.0, 24.0, 40.0) && !held(0.0, -24.0, 60.0));
        }
        // one that lies in the way is told of
        let (job, p) = run(
            &Job {
                away: 10.0,
                ..Job::default()
            },
            &parts,
        );
        let bad = p.lines.iter().position(|m| m.line == 0).unwrap();
        let mut job = job;
        job.lines[bad].start = Some([20.0, 50.0]);
        let (_, p) = run(&job, &parts);
        assert_eq!(p.lines.iter().filter(|m| !m.sound()).count(), 1);
    }

    #[test]
    fn a_job_says_why_it_has_no_program() {
        let part = [plate(60.0)];
        let fail = |j: Job| plan(&j, &input(&part), None).err().unwrap_or_default();
        assert!(fail(Job {
            passes: Vec::new(),
            ..Job::default()
        })
        .contains("no pass"));
        assert!(fail(Job {
            passes: usual(2, 0.1),
            ..Job::default()
        })
        .contains("half the wire"));
        let ball = nurbix_brep::primitives::sphere_part(10.0);
        let e = plan(&Job::default(), &input(&[ball]), None).err().unwrap();
        assert!(e.contains("another direction"), "{e}");
        let mut job = Job::default();
        job.output.controller = "haas".into();
        let p = plan(&job, &input(&part), None).unwrap().1;
        assert!(p.program.is_err());
    }
}
