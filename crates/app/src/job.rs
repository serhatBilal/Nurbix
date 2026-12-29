//! A machining job: the parts, the blank they come out of and what holds it, the tools, and one
//! setup after another, each with the side the tool comes from, its zero and its operations.
//! The job is kept in the project; its toolpaths are worked out from it and the bodies as they
//! are ([`plan`]), every operation out of the material the ones before it left, and run on
//! that material at once: what each one cuts, leaves and runs into is known with its paths.

use crate::i18n::tf;
use crate::model::{Body, BuiltCache, FaceRef};
use crate::tooling::{num, ToolDef, ToolKind};
use nurbix_brep::{Part, Xform};
use nurbix_mesh::cam::{self, Blank, CamParams};
use nurbix_mesh::drill::{self, CycleKind, DrillParams, Hole};
use nurbix_mesh::finish::{self, FinishParams, Strategy, Within};
use nurbix_mesh::post::{Dialect, Move, Post, Program};
use nurbix_mesh::setup::{Side, Work};
use nurbix_mesh::stock::{Report, Sim, Stock};
use nurbix_mesh::timing::{estimate, Limits, Timing};
use nurbix_mesh::TriMesh;
use nurbix_nurbs::Vec3;
use serde::{Deserialize, Serialize};
use std::sync::Arc;

fn yes() -> bool {
    true
}

fn is_true(b: &bool) -> bool {
    *b
}

/// A machining job of the project.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Job {
    /// The bodies to make (none: every visible one but the blank and what holds it).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub parts: Vec<u64>,
    /// The bodies that hold the work: the tool keeps off them.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub holding: Vec<u64>,
    pub blank: BlankShape,
    pub tools: Vec<ToolDef>,
    pub setups: Vec<Setup>,
    #[serde(default)]
    pub turning: Turning,
    #[serde(default)]
    pub output: Output,
}

/// What the parts are cut from.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case", tag = "shape")]
pub enum BlankShape {
    /// A block round the parts, along the world's axes: this much more at the sides, over and
    /// under them.
    Block { sides: f64, over: f64, under: f64 },
    /// A round bar round the parts along an axis of the world (0, 1, 2: X, Y, Z): this much
    /// thicker than need be, and longer at each end.
    Bar { along: u8, more: f64, ends: f64 },
    /// A body of the project: a casting, a sawn piece.
    Body { id: u64 },
}

impl Default for BlankShape {
    fn default() -> Self {
        BlankShape::Block {
            sides: 2.0,
            over: 1.0,
            under: 1.0,
        }
    }
}

/// How the work comes to its next side.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case", tag = "by")]
pub enum Turning {
    /// The operator turns it and sets each setup's zero.
    #[default]
    Hand,
    /// Rotary axes under the work turn it; `centre` (in the world) is where they meet, and the
    /// machine's one zero is set there. An axis is `flipped` where the machine counts it the
    /// other way.
    Rotary {
        axes: Rotary,
        centre: [f64; 3],
        #[serde(default)]
        flipped: [bool; 2],
    },
}

/// The rotary axes of a table: A turns about X, B about Y, C about Z; of two, the second one
/// sits on the first.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum Rotary {
    A,
    B,
    Ac,
    Bc,
}

impl Rotary {
    pub const ALL: [Rotary; 4] = [Rotary::A, Rotary::B, Rotary::Ac, Rotary::Bc];

    pub fn name(self) -> &'static str {
        match self {
            Rotary::A => "A",
            Rotary::B => "B",
            Rotary::Ac => "A + C",
            Rotary::Bc => "B + C",
        }
    }
}

/// How the programs are written.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Output {
    /// The controller (see [`Dialect::key`]).
    pub controller: String,
    #[serde(default)]
    pub coolant: bool,
    #[serde(default)]
    pub line_numbers: bool,
    pub program: u32,
    pub arc_tolerance: f64,
    /// A program for each setup instead of one for all.
    #[serde(default)]
    pub apart: bool,
}

impl Default for Output {
    fn default() -> Self {
        Output {
            controller: Dialect::Plain.key().into(),
            coolant: false,
            line_numbers: false,
            program: 1,
            arc_tolerance: 0.01,
            apart: false,
        }
    }
}

impl Output {
    pub fn post(&self) -> Post {
        Post {
            dialect: Dialect::from_key(&self.controller).unwrap_or_default(),
            tool: 1,
            coolant: self.coolant,
            line_numbers: self.line_numbers,
            program: self.program,
            arc_tolerance: self.arc_tolerance,
        }
    }
}

/// One clamping of the work, or one side of it turned to the spindle.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Setup {
    pub name: String,
    /// The way from the work to the spindle, and the program's X, in the world.
    pub toward: [f64; 3],
    pub x: [f64; 3],
    pub zero: Zero,
    /// The work offset: 0 is `G54`, 5 is `G59`.
    #[serde(default)]
    pub offset: u32,
    pub ops: Vec<Op>,
}

/// Where a setup's program counts from.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case", tag = "at")]
pub enum Zero {
    /// The middle of the blank's top.
    #[default]
    BlankTop,
    /// The blank's corner of least X and Y, at its top.
    BlankCorner,
    /// The middle of the finished parts' top.
    PartTop,
    /// The parts' corner of least X and Y, at their top.
    PartCorner,
    /// A point of the world.
    Point { p: [f64; 3] },
}

/// How deep an operation goes.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case", tag = "to")]
pub enum Depth {
    /// Down to the parts' bottom, and this much past it.
    Bottom { past: f64 },
    /// This much under the parts' top.
    Under { top: f64 },
}

impl Default for Depth {
    fn default() -> Self {
        Depth::Bottom { past: 0.0 }
    }
}

/// An operation: a tool, how it cuts and what it does.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Op {
    /// What it is called (empty: what it does and its tool).
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub name: String,
    #[serde(default = "yes", skip_serializing_if = "is_true")]
    pub on: bool,
    /// The number of its tool in the job.
    pub tool: u32,
    pub feed: f64,
    pub plunge: f64,
    pub spindle: f64,
    #[serde(default)]
    pub depth: Depth,
    /// Rapid moves this high above everything.
    pub clearance: f64,
    pub what: What,
}

/// What an operation does.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case", tag = "does")]
pub enum What {
    /// The blank planed down to the parts' top, `leave` over it.
    Face {
        stepdown: f64,
        stepover: f64,
        leave: f64,
    },
    /// What stands above the parts cleared depth by depth, wherever anything is left.
    Rough {
        stepdown: f64,
        stepover: f64,
        leave: f64,
        adaptive: bool,
        /// The angle the tool goes in at (0: straight down).
        ramp: f64,
    },
    /// The upright walls and the level floors finished by a flat end mill.
    Walls {
        stepdown: f64,
        stepover: f64,
        walls: bool,
        floors: bool,
    },
    /// Any surface finished from above.
    Surface {
        way: Way,
        /// The lines, or the levels, this far apart (mm).
        apart: f64,
        tolerance: f64,
        /// Only what slopes between these angles (degrees; 0 lies flat).
        slope: [f64; 2],
        /// Only these faces (none: all).
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        faces: Vec<FacePick>,
    },
    /// Holes drilled, reamed or tapped, by what the tool is.
    Holes {
        which: Which,
        cycle: Pecking,
        /// Seconds at the bottom, the depth of a peck.
        dwell: f64,
        peck: f64,
        /// The feed begins this far above a hole.
        retract: f64,
        /// Through holes: the full diameter goes this far past.
        past: f64,
        /// Only this deep (0: the whole hole): centre drilling.
        only: f64,
    },
}

/// How a surface is followed.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum Way {
    LinesX,
    LinesY,
    Levels,
}

/// Which holes.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case", tag = "holes")]
pub enum Which {
    /// Those the tool fits: of its diameter, or of the core of its thread.
    Fitting,
    All,
    Between {
        from: f64,
        to: f64,
    },
}

/// How a drill goes down.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum Pecking {
    Straight,
    Dwell,
    Peck,
}

/// A face of a body, found again after edits before it (see [`FaceRef`]).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct FacePick {
    pub body: u64,
    pub index: usize,
    pub at: [f64; 3],
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub name: Option<u64>,
}

impl FacePick {
    pub fn of(body: u64, part: &Part, index: usize) -> Option<FacePick> {
        let f = FaceRef::of(part, index)?;
        Some(FacePick {
            body,
            index: f.index,
            at: f.at,
            name: f.name,
        })
    }

    fn resolve(&self, part: &Part) -> Option<usize> {
        FaceRef {
            index: self.index,
            at: self.at,
            name: self.name,
        }
        .resolve(part)
    }
}

impl What {
    pub fn label(&self) -> &'static str {
        match self {
            What::Face { .. } => "Facing",
            What::Rough { .. } => "Roughing",
            What::Walls { .. } => "Walls and floors",
            What::Surface { .. } => "Surface finishing",
            What::Holes { .. } => "Holes",
        }
    }

    /// Whether a tool can do it.
    pub fn takes(&self, t: &ToolDef) -> bool {
        match self {
            What::Face { .. } | What::Rough { .. } => {
                matches!(t.kind, ToolKind::Flat | ToolKind::Bull)
            }
            What::Walls { .. } => t.kind == ToolKind::Flat,
            What::Surface { .. } => t.kind.mills(),
            What::Holes { .. } => t.kind.holes(),
        }
    }
}

impl Op {
    /// The operation done by `tool` as the tool is set to cut.
    pub fn new(what: What, tool: &ToolDef) -> Op {
        let mut op = Op {
            name: String::new(),
            on: true,
            tool: tool.number,
            feed: tool.feed,
            plunge: tool.plunge,
            spindle: tool.spindle,
            depth: Depth::default(),
            clearance: 5.0,
            what,
        };
        op.take(tool);
        op
    }

    /// The tool changed for another one: its feeds, depth and stepover too.
    pub fn take(&mut self, t: &ToolDef) {
        self.tool = t.number;
        (self.feed, self.plunge, self.spindle) = (t.feed, t.plunge, t.spindle);
        let set = |x: &mut f64, v: f64| {
            if v > 0.0 {
                *x = v;
            }
        };
        match &mut self.what {
            What::Face {
                stepdown, stepover, ..
            } => {
                set(stepdown, t.stepdown);
                set(stepover, (1.5 * t.stepover).min(0.8));
            }
            What::Rough {
                stepdown, stepover, ..
            } => {
                set(stepdown, t.stepdown);
                set(stepover, t.stepover);
            }
            What::Walls {
                stepdown, stepover, ..
            } => {
                set(stepdown, t.stepdown);
                set(stepover, t.stepover);
            }
            What::Surface { apart, .. } => set(apart, t.stepover * t.diameter),
            What::Holes { .. } => {}
        }
    }

    /// What it is called in the program and in reports.
    pub fn title(&self, tools: &[ToolDef]) -> String {
        self.called(tools, |s| s, ToolDef::describe)
    }

    /// What it is called in the interface.
    pub fn told(&self, tools: &[ToolDef]) -> String {
        self.called(tools, crate::i18n::tr, ToolDef::told)
    }

    fn called<'a>(
        &self,
        tools: &[ToolDef],
        word: impl Fn(&'a str) -> &'a str,
        tool: impl Fn(&ToolDef) -> String,
    ) -> String {
        if !self.name.trim().is_empty() {
            return self.name.trim().to_string();
        }
        let what = word(self.what.label());
        match tools.iter().find(|t| t.number == self.tool) {
            Some(t) => format!("{what}, {}", tool(t)),
            None => what.to_string(),
        }
    }
}

/// A new operation of each kind with what most parts take.
pub fn usual() -> [What; 5] {
    [
        What::Face {
            stepdown: 1.0,
            stepover: 0.6,
            leave: 0.0,
        },
        What::Rough {
            stepdown: 2.0,
            stepover: 0.4,
            leave: 0.3,
            adaptive: true,
            ramp: 3.0,
        },
        What::Walls {
            stepdown: 4.0,
            stepover: 0.4,
            walls: true,
            floors: true,
        },
        What::Surface {
            way: Way::LinesX,
            apart: 0.4,
            tolerance: 0.01,
            slope: [0.0, 90.0],
            faces: Vec::new(),
        },
        What::Holes {
            which: Which::Fitting,
            cycle: Pecking::Peck,
            dwell: 0.5,
            peck: 3.0,
            retract: 2.0,
            past: 1.0,
            only: 0.0,
        },
    ]
}

impl Setup {
    /// A setup looked at from `toward`.
    pub fn new(name: String, toward: [f64; 3], offset: u32) -> Setup {
        // the program's X along the world's, or along Y where the tool comes along X
        let x = if toward[0].abs() > 0.9 {
            [0.0, toward[0].signum(), 0.0]
        } else {
            [1.0, 0.0, 0.0]
        };
        Setup {
            name,
            toward,
            x,
            zero: Zero::default(),
            offset,
            ops: Vec::new(),
        }
    }
}

/// A body as a job reads it.
#[derive(Clone)]
pub struct Shape {
    pub id: u64,
    pub part: Option<Arc<Part>>,
    pub mesh: Arc<TriMesh>,
    pub tri_face: Vec<u32>,
    pub at: Xform,
}

/// The bodies a job needs.
#[derive(Clone, Default)]
pub struct Input {
    pub parts: Vec<Shape>,
    pub holding: Vec<Shape>,
    pub blank: Option<Shape>,
}

impl Input {
    /// The bodies of `job` as they are in the project.
    pub fn of(job: &Job, bodies: &[Body], cache: &BuiltCache) -> Result<Input, String> {
        let shape = |b: &Body| -> Option<Shape> {
            let built = cache.get(b.id)?;
            (!built.mesh.triangles.is_empty()).then(|| Shape {
                id: b.id,
                part: built.part.clone(),
                mesh: built.mesh.clone(),
                tri_face: built.tri_face.clone(),
                at: b.world_xform(),
            })
        };
        let blank_id = match job.blank {
            BlankShape::Body { id } => Some(id),
            _ => None,
        };
        let (mut parts, mut holding, mut blank) = (Vec::new(), Vec::new(), None);
        for b in bodies {
            if Some(b.id) == blank_id {
                blank = shape(b);
            } else if job.holding.contains(&b.id) {
                holding.extend(shape(b));
            } else if job.parts.contains(&b.id) || (job.parts.is_empty() && b.visible) {
                parts.extend(shape(b));
            }
        }
        if parts.is_empty() {
            return Err("the job has no part to machine".into());
        }
        if blank_id.is_some() && blank.is_none() {
            return Err("the body the job's blank was is gone".into());
        }
        Ok(Input {
            parts,
            holding,
            blank,
        })
    }

    /// The bodies read, to know when they change.
    pub fn ids(&self) -> Vec<u64> {
        (self.parts.iter().chain(&self.holding).chain(&self.blank))
            .map(|s| s.id)
            .collect()
    }
}

fn world(shapes: &[Shape]) -> TriMesh {
    let mut out = TriMesh::default();
    for s in shapes {
        out.append(&TriMesh {
            vertices: s.mesh.vertices.iter().map(|v| s.at.point(*v)).collect(),
            normals: Vec::new(),
            triangles: s.mesh.triangles.clone(),
        });
    }
    out
}

/// A job worked out.
pub struct Planned {
    pub setups: Vec<PlannedSetup>,
    /// The cutting time of all.
    pub seconds: f64,
}

pub struct PlannedSetup {
    /// Which setup of the job.
    pub index: usize,
    pub side: Side,
    /// The parts in the setup's axes.
    pub part: Arc<TriMesh>,
    /// The material this setup starts from, and that seen from below.
    pub start: Arc<Stock>,
    pub under: Option<Arc<Stock>>,
    pub ops: Vec<PlannedOp>,
    /// What stands over the parts, seen from this side, when the whole job is done.
    pub left: Report,
}

pub struct PlannedOp {
    /// Which operation of the setup.
    pub index: usize,
    pub made: Result<Made, String>,
}

/// An operation's cuts, counted from the setup's zero, and what they do to the material.
pub struct Made {
    pub program: Program,
    pub report: Report,
    pub time: Timing,
    /// The material after it.
    pub after: Arc<Stock>,
}

impl PlannedSetup {
    /// The material after the first `n` operations worked out.
    pub fn after(&self, n: usize) -> &Arc<Stock> {
        (self.ops[..n.min(self.ops.len())].iter().rev())
            .find_map(|o| o.made.as_ref().ok().map(|m| &m.after))
            .unwrap_or(&self.start)
    }
}

impl Made {
    /// What is wrong with it: what it runs into.
    pub fn troubles(&self) -> Vec<String> {
        let r = &self.report;
        let at = |p: [f64; 3]| format!("({:.1}, {:.1}, {:.1})", p[0], p[1], p[2]);
        let mut out = Vec::new();
        if r.gouges > 0 {
            out.push(tf!(
                "cuts {:.2} mm into the part at {}",
                r.deepest_gouge,
                at(r.gouge_at)
            ));
        }
        if r.rapid_hits > 0 {
            out.push(tf!("a rapid move runs into material at {}", at(r.rapid_at)));
        }
        if r.fixture_hits > 0 {
            out.push(tf!(
                "the tool runs into what holds the work at {}",
                at(r.fixture_at)
            ));
        }
        if r.holder_hits > 0 {
            out.push(tf!(
                "the holder runs into the work at {}: the tool has to stick out {:.1} mm",
                at(r.holder_at),
                r.reach
            ));
        }
        if r.shank_hits > 0 {
            out.push(tf!(
                "cuts deeper than the flutes are long at {}",
                at(r.shank_at)
            ));
        }
        out
    }
}

/// The blank as a mesh of the world.
fn blank_mesh(job: &Job, part: &TriMesh, input: &Input) -> Result<TriMesh, String> {
    let (lo, hi) = part.bounds().ok_or("the job has no part to machine")?;
    match job.blank {
        BlankShape::Block { sides, over, under } => {
            let d = Vec3::new(sides.max(0.0), sides.max(0.0), 0.0);
            let lo = lo - d - Vec3::new(0.0, 0.0, under.max(0.0));
            let hi = hi + d + Vec3::new(0.0, 0.0, over.max(0.0));
            let size = hi - lo;
            let mut m = nurbix_mesh::shapes::cuboid(size.x, size.y, size.z);
            m.vertices.iter_mut().for_each(|v| *v += lo);
            Ok(m)
        }
        BlankShape::Bar { along, more, ends } => {
            let k = usize::from(along.min(2));
            let (a, b) = ((k + 1) % 3, (k + 2) % 3);
            let at = |v: &Vec3| [v.x, v.y, v.z];
            let (l, h) = (at(&lo), at(&hi));
            // round the middle of the parts' box, as thick as their farthest point needs
            let c = [0.5 * (l[a] + h[a]), 0.5 * (l[b] + h[b])];
            let far = |v: &Vec3| (at(v)[a] - c[0]).hypot(at(v)[b] - c[1]);
            let r = part.vertices.iter().map(far).fold(0.0, f64::max) + more.max(0.0);
            let n = 96;
            // (the facets' flats, not their corners, at the radius)
            let r = r / (std::f64::consts::PI / n as f64).cos();
            let point = |i: usize, z: f64| {
                let t = std::f64::consts::TAU * i as f64 / n as f64;
                let mut p = [0.0; 3];
                p[k] = z;
                p[a] = c[0] + r * t.cos();
                p[b] = c[1] + r * t.sin();
                Vec3::new(p[0], p[1], p[2])
            };
            let (z0, z1) = (l[k] - ends.max(0.0), h[k] + ends.max(0.0));
            let mut m = TriMesh::default();
            for z in [z0, z1] {
                m.vertices.extend((0..n).map(|i| point(i, z)));
            }
            for i in 0..n as u32 {
                let (j, n) = ((i + 1) % n as u32, n as u32);
                m.triangles.push([i, j, n + j]);
                m.triangles.push([i, n + j, n + i]);
                if i > 0 && j > 0 {
                    m.triangles.push([0, j, i]);
                    m.triangles.push([n, n + i, n + j]);
                }
            }
            Ok(m)
        }
        BlankShape::Body { .. } => {
            let b = input.blank.as_ref();
            Ok(world(std::slice::from_ref(
                b.ok_or("the body the job's blank was is gone")?,
            )))
        }
    }
}

/// The side `s` looks from, its zero worked out.
pub fn side_of(s: &Setup, part: &TriMesh, blank: &TriMesh) -> Result<Side, String> {
    let v = |a: [f64; 3]| Vec3::new(a[0], a[1], a[2]);
    let side = Side::new(Vec3::ZERO, v(s.x), v(s.toward)).ok_or("the setup has no direction")?;
    let top = |m: &TriMesh, corner: bool| -> Result<Vec3, String> {
        let (lo, hi) = side.mesh(m).bounds().ok_or("nothing to machine")?;
        Ok(side.from(if corner {
            Vec3::new(lo.x, lo.y, hi.z)
        } else {
            Vec3::new(0.5 * (lo.x + hi.x), 0.5 * (lo.y + hi.y), hi.z)
        }))
    };
    let o = match s.zero {
        Zero::BlankTop => top(blank, false)?,
        Zero::BlankCorner => top(blank, true)?,
        Zero::PartTop => top(part, false)?,
        Zero::PartCorner => top(part, true)?,
        Zero::Point { p } => v(p),
    };
    Ok(Side { o, ..side })
}

/// The side as a placement: the world to the setup's axes.
fn placement(side: &Side) -> Xform {
    let row = |v: Vec3| [v.x, v.y, v.z];
    let o = side.to(Vec3::ZERO);
    Xform {
        r: [row(side.x), row(side.y), row(side.z)],
        t: o,
        s: 1.0,
    }
}

/// The holes a tool reaches from the side the setup looks from.
fn holes_seen(input: &Input, side: &Side) -> Vec<Hole> {
    let to = placement(side);
    (input.parts.iter())
        .filter_map(|s| s.part.as_ref().map(|p| (s, p)))
        .flat_map(|(s, p)| nurbix_brep::drill_holes(p, &s.mesh, &s.at.then(&to)))
        .collect()
}

/// Whether an operation that cannot be made has just nothing left to do.
pub fn idle(why: &str) -> bool {
    why.starts_with("nothing") || why == "the holes are made already"
}

/// The holes seen from `side` that an operation of the job drills, reams or taps from any side,
/// each filled up by a round plug: milling leaves them alone.
fn plugs(job: &Job, input: &Input, side: &Side) -> TriMesh {
    let made = |h: &Hole| {
        let ops = job.setups.iter().flat_map(|s| &s.ops).filter(|o| o.on);
        ops.filter_map(|o| match &o.what {
            What::Holes { which, only, .. } if *only <= 0.0 => {
                Some((which, job.tools.iter().find(|t| t.number == o.tool)?))
            }
            _ => None,
        })
        .any(|(which, t)| which.takes(t, h))
    };
    let mut out = TriMesh::default();
    for h in holes_seen(input, side).iter().filter(|h| made(h)) {
        const N: u32 = 24;
        // (round the hole, not in it)
        let r = 0.5 * h.diameter / (std::f64::consts::PI / N as f64).cos() + 1e-3;
        let k = out.vertices.len() as u32;
        for z in [h.bottom, h.top] {
            out.vertices.extend((0..N).map(|i| {
                let a = std::f64::consts::TAU * i as f64 / N as f64;
                Vec3::new(h.x + r * a.cos(), h.y + r * a.sin(), z)
            }));
        }
        for i in 0..N {
            let j = (i + 1) % N;
            out.triangles.push([k + i, k + j, k + N + j]);
            out.triangles.push([k + i, k + N + j, k + N + i]);
            if i > 0 && j > 0 {
                out.triangles.push([k, k + j, k + i]);
                out.triangles.push([k + N, k + N + i, k + N + j]);
            }
        }
    }
    out
}

impl Which {
    /// Whether the hole is one of those `t` makes.
    fn takes(&self, t: &ToolDef, h: &Hole) -> bool {
        let d = t.diameter;
        match *self {
            Which::All => true,
            Which::Between { from, to } => h.diameter >= from - 1e-6 && h.diameter <= to + 1e-6,
            // (the core of its thread, or a hole drawn as wide as the thread)
            Which::Fitting if t.kind == ToolKind::Tap => {
                (h.diameter - (d - t.pitch)).abs() <= 0.12 * t.pitch.max(0.5)
                    || (h.diameter - d).abs() < 0.01
            }
            Which::Fitting => (h.diameter - d).abs() <= 0.02 + 1e-6,
        }
    }
}

/// What an operation reads besides itself.
struct Bench<'a> {
    input: &'a Input,
    side: &'a Side,
    /// The parts, and those with what holds them and their drilled holes filled, in the setup's
    /// axes.
    part: &'a TriMesh,
    all: &'a TriMesh,
    /// The parts' top and bottom.
    top: f64,
    bottom: f64,
    now: &'a Stock,
    tool: &'a ToolDef,
}

impl Bench<'_> {
    fn depth(&self, d: Depth) -> f64 {
        match d {
            Depth::Bottom { past } => self.bottom - past.max(0.0),
            Depth::Under { top } => self.top - top,
        }
    }

    fn cam(&self, op: &Op, (down, over, leave): (f64, f64, f64)) -> CamParams {
        CamParams {
            tool_diameter: self.tool.diameter,
            stepover: over.clamp(0.01, 1.0),
            stepdown: down.max(0.01),
            allowance: leave.max(0.0),
            stock_margin: 0.0,
            clearance: op.clearance,
            feed: op.feed,
            plunge_feed: op.plunge,
            spindle: op.spindle,
            ramp_angle: 0.0,
            adaptive: false,
        }
    }

    /// The operation's moves.
    fn work(&self, op: &Op, title: &str) -> Result<Program, String> {
        let t = self.tool;
        if !op.what.takes(t) {
            return Err(format!("{} cannot do this", t.describe()));
        }
        let blank = Blank {
            now: self.now,
            bottom: Some(self.depth(op.depth)),
        };
        match &op.what {
            What::Face {
                stepdown,
                stepover,
                leave,
            } => {
                let prm = self.cam(op, (*stepdown, *stepover, 0.0));
                let tp = cam::face(&prm, &blank, self.top + leave.max(0.0))?;
                Ok(cam::program(&tp, &prm, title))
            }
            What::Rough {
                stepdown,
                stepover,
                leave,
                adaptive,
                ramp,
            } => {
                let prm = CamParams {
                    adaptive: *adaptive,
                    ramp_angle: *ramp,
                    ..self.cam(op, (*stepdown, *stepover, *leave))
                };
                let tp = cam::rough_blank(self.all, &prm, &blank)?;
                Ok(cam::program(&tp, &prm, title))
            }
            What::Walls {
                stepdown,
                stepover,
                walls,
                floors,
            } => {
                let prm = self.cam(op, (*stepdown, *stepover, 0.0));
                let mut tp = cam::walls_floors_to(self.all, &prm, *walls, *floors, blank.bottom)?;
                tp.mind(self.now, t.diameter);
                Ok(cam::program(&tp, &prm, title))
            }
            What::Surface {
                way,
                apart,
                tolerance,
                slope,
                faces,
            } => {
                let prm = FinishParams {
                    cutter: t.cutter().ok_or("the tool does not mill")?,
                    tool_diameter: t.diameter,
                    corner: t.corner,
                    stepover: apart.max(0.005),
                    z_step: apart.max(0.005),
                    strategy: match way {
                        Way::LinesX => Strategy::RasterX,
                        Way::LinesY => Strategy::RasterY,
                        Way::Levels => Strategy::Waterline,
                    },
                    tolerance: tolerance.max(1e-4),
                    margin: 0.5 * t.diameter,
                    clearance: op.clearance,
                    feed: op.feed,
                    plunge_feed: op.plunge,
                    spindle: op.spindle,
                };
                let prm = match way {
                    // (the grid the levels' contours are looked for on: fine enough for the tool)
                    Way::Levels => FinishParams {
                        stepover: (0.25 * t.diameter).max(0.05),
                        ..prm
                    },
                    _ => prm,
                };
                let picked = self.triangles(faces)?;
                let over = match (faces.is_empty(), self.input.holding.is_empty()) {
                    (false, _) => Some(&picked[..]),
                    // (not over what holds the parts)
                    (true, false) => Some(&picked[..]),
                    (true, true) => None,
                };
                let whole = slope[0] <= 0.0 && slope[1] >= 90.0;
                let within = Within {
                    bottom: blank.bottom,
                    over,
                    slope: (!whole).then_some((slope[0], slope[1])),
                };
                let mut f = finish::finish_within(self.all, &prm, &within)?;
                f.mind(self.now, t.diameter);
                Ok(finish::program(&f, &prm, title))
            }
            What::Holes {
                which,
                cycle,
                dwell,
                peck,
                retract,
                past,
                only,
            } => {
                let prm = DrillParams {
                    cycle: match (t.kind, cycle) {
                        (ToolKind::Tap, _) => CycleKind::Tap(t.pitch.max(0.05)),
                        (ToolKind::Reamer, _) => CycleKind::Bore,
                        (_, Pecking::Straight) => CycleKind::Drill,
                        (_, Pecking::Dwell) => CycleKind::Dwell,
                        (_, Pecking::Peck) => CycleKind::Peck,
                    },
                    dwell: *dwell,
                    peck: peck.max(0.05),
                    retract: retract.max(0.1),
                    clearance: op.clearance,
                    breakthrough: past.max(0.0),
                    point_angle: match t.kind {
                        ToolKind::Drill => t.point(),
                        _ => 180.0,
                    },
                    // a tap goes a pitch a turn whatever feed is asked for
                    feed: match t.kind {
                        ToolKind::Tap => op.spindle * t.pitch.max(0.05),
                        _ => op.feed,
                    },
                    spindle: op.spindle,
                    first_tool: t.number,
                };
                let holes = self.holes(which, *only)?;
                let mut prog = drill::program(&holes, self.top.max(self.peak()), &prm, title)?;
                // (the job changes the tools)
                prog.moves.retain(|m| !matches!(m, Move::Tool { .. }));
                Ok(prog)
            }
        }
    }

    /// The highest anything stands.
    fn peak(&self) -> f64 {
        self.now.z.iter().copied().fold(f64::MIN, f64::max)
    }

    /// The triangles of the faces picked, or all the parts' (none picked).
    fn triangles(&self, faces: &[FacePick]) -> Result<Vec<[Vec3; 3]>, String> {
        if faces.is_empty() {
            return Ok((0..self.part.triangles.len())
                .map(|t| self.part.triangle_vertices(t))
                .collect());
        }
        let to = placement(self.side);
        let mut out = Vec::new();
        for s in &self.input.parts {
            let mine = faces.iter().filter(|f| f.body == s.id);
            let Some(part) = &s.part else { continue };
            let picked: Vec<u32> = mine
                .filter_map(|f| f.resolve(part).map(|i| i as u32))
                .collect();
            let at = s.at.then(&to);
            for (t, f) in s.tri_face.iter().enumerate() {
                if picked.contains(f) {
                    out.push(s.mesh.triangle_vertices(t).map(|v| at.point(v)));
                }
            }
        }
        if out.is_empty() {
            return Err("the faces picked are gone".into());
        }
        Ok(out)
    }

    /// The holes the operation makes, each as deep as the tool goes.
    fn holes(&self, which: &Which, only: f64) -> Result<Vec<Hole>, String> {
        let t = self.tool;
        let d = t.diameter;
        let mut holes: Vec<Hole> = holes_seen(self.input, self.side);
        if holes.is_empty() {
            return Err("no round hole opens towards the tool".into());
        }
        let all = holes.len();
        holes.retain(|h| which.takes(t, h));
        if holes.is_empty() {
            return Err(format!("none of the {all} holes fits {}", t.describe()));
        }
        if !matches!(which, Which::Fitting) && only <= 0.0 {
            // a tool wider than a hole would open it up
            if let Some(h) = holes.iter().find(|h| h.diameter < d - 0.02) {
                return Err(format!(
                    "a hole of D{} is smaller than the tool",
                    num(h.diameter)
                ));
            }
        }
        if t.kind == ToolKind::Drill {
            // what is drilled already, from this side or another
            let slack = 0.05 * d + 1.5 * self.now.blur;
            holes.retain(|h| self.now.highest(h.x, h.y, 0.25 * h.diameter) > h.bottom + slack);
            if holes.is_empty() {
                return Err("the holes are made already".into());
            }
        }
        for h in &mut holes {
            // (what stands over a hole still is drilled through)
            let stands = self.now.highest(h.x, h.y, 0.5 * h.diameter.min(d));
            let entry = h.top;
            h.top = h.top.max(stands);
            if only > 0.0 {
                h.bottom = entry - only;
                h.through = false;
            } else if t.kind == ToolKind::Tap && !h.through {
                // a tap stops a turn short of where the drill's point begins
                let cone = drill::point_length(h.diameter, 118.0);
                h.bottom += cone + t.pitch.max(1.0);
                if h.bottom >= entry {
                    return Err("a hole is too shallow to tap".into());
                }
            }
            h.diameter = d;
        }
        Ok(holes)
    }
}

/// The cells of the material in a setup: a 24th of its smallest tool, or an eighth where
/// that makes more than a quarter of a million of them; and the finest a million of them are.
fn cell_of(job: &Job, s: &Setup, (w, d): (f64, f64)) -> [f64; 2] {
    let mills = |o: &&Op| o.on;
    let small = (s.ops.iter().filter(mills))
        .filter_map(|o| job.tools.iter().find(|t| t.number == o.tool))
        .map(|t| t.diameter)
        .fold(f64::MAX, f64::min);
    let small = if small == f64::MAX { 8.0 } else { small };
    let cells = |n: f64| (w * d / n).sqrt();
    let own = (small / 8.0).min(cells(2.5e5).max(small / 24.0));
    [own, cells(1.0e6).max(0.02)]
}

/// The job's toolpaths and what they do, worked out one operation after the other. `limits`
/// are the machine's, for the time it takes.
pub fn plan(job: &Job, input: &Input, limits: &Limits) -> Result<Planned, String> {
    let part = world(&input.parts);
    let held = world(&input.holding);
    let blank = blank_mesh(job, &part, input)?;
    let mut work = Work::new(blank);
    // every side in cells as fine as the finest: cells seen from opposite sides are the same
    let mut views = Vec::new();
    for s in &job.setups {
        let side = side_of(s, &part, &work.blank)?;
        let (lo, hi) = side.mesh(&work.blank).bounds().ok_or("no blank")?;
        let used = |t: &&ToolDef| s.ops.iter().any(|o| o.on && o.tool == t.number);
        let wide = (job.tools.iter().filter(used)).map(|t| t.diameter);
        let room = wide.fold(1.0, f64::max) + 2.0;
        let size = (hi.x - lo.x + 2.0 * room, hi.y - lo.y + 2.0 * room);
        views.push((side, room, cell_of(job, s, size)));
    }
    let fine = views.iter().map(|v| v.2[0]).fold(f64::MAX, f64::min);
    let least = views.iter().map(|v| v.2[1]).fold(0.0, f64::max);
    let cell = fine.max(least);
    let mut setups: Vec<PlannedSetup> = Vec::new();
    let mut seconds = 0.0;
    for (index, (s, (side, room, _))) in job.setups.iter().zip(views).enumerate() {
        let mesh = side.mesh(&part);
        let holding = side.mesh(&held);
        let mut all = mesh.clone();
        all.append(&holding);
        all.append(&plugs(job, input, &side));
        let (lo, hi) = mesh.bounds().ok_or("nothing to machine")?;
        let start = work
            .seen(&side, cell, room, holding.bounds())
            .ok_or("the job's blank is empty")?;
        let start = Arc::new(start);
        let under = work.seen(&side.under(), cell, 0.0, None).map(Arc::new);
        let mut now = start.clone();
        // (cells cut through to a hollow under them, and how deep the cut went there)
        let mut opened: Vec<(usize, f64)> = Vec::new();
        let mut ops = Vec::new();
        for (k, op) in s.ops.iter().enumerate().filter(|(_, o)| o.on) {
            nurbix_nurbs::work::checkpoint();
            let made = (|| -> Result<Made, String> {
                let tool = (job.tools.iter())
                    .find(|t| t.number == op.tool)
                    .ok_or_else(|| format!("the job has no tool T{}", op.tool))?;
                let bench = Bench {
                    input,
                    side: &side,
                    part: &mesh,
                    all: &all,
                    top: hi.z,
                    bottom: lo.z,
                    now: &now,
                    tool,
                };
                let program = bench.work(op, &op.title(&job.tools))?;
                let mut sim = Sim::on((*now).clone(), &mesh, 0.02_f64.max(0.05 * cell));
                if !holding.triangles.is_empty() {
                    sim.keep_off(&holding);
                }
                sim.run(&program, &[], tool.solid());
                let report = sim.report();
                if let Some(under) = &under {
                    opened.extend(sim.stock.open(under));
                }
                Ok(Made {
                    time: estimate(&program, limits),
                    program,
                    report,
                    after: Arc::new(sim.stock),
                })
            })();
            if let Ok(m) = &made {
                now = m.after.clone();
                seconds += m.time.total + limits.tool_change;
            }
            ops.push(PlannedOp { index: k, made });
        }
        let mut left = (*now).clone();
        for (k, z) in opened {
            left.z[k] = z;
        }
        work.take(side, &start, left);
        setups.push(PlannedSetup {
            index,
            side,
            part: Arc::new(mesh),
            start,
            under,
            ops,
            left: Report::default(),
        });
    }
    // what stands when all is done
    for s in &mut setups {
        if let Some(end) = work.seen(&s.side, cell, 0.0, None) {
            let tol = 0.02_f64.max(1.2 * end.blur);
            s.left = Sim::on(end, &s.part, tol).report();
        }
    }
    Ok(Planned { setups, seconds })
}

/// The six sides of a part along the world's axes: their names and the way to the spindle.
pub const SIDES: [(&str, [f64; 3]); 6] = [
    ("Top", [0.0, 0.0, 1.0]),
    ("Bottom", [0.0, 0.0, -1.0]),
    ("Front", [0.0, -1.0, 0.0]),
    ("Back", [0.0, 1.0, 0.0]),
    ("Right", [1.0, 0.0, 0.0]),
    ("Left", [-1.0, 0.0, 0.0]),
];

impl Job {
    /// A tool for the job: the one it has already, else a copy of `t` under a number that is
    /// free. Its number.
    pub fn with_tool(&mut self, t: &ToolDef) -> u32 {
        if let Some(own) = self.tools.iter().find(|o| *o == t) {
            return own.number;
        }
        let mut t = t.clone();
        while self.tools.iter().any(|o| o.number == t.number) {
            t.number += 1;
        }
        self.tools.push(t);
        self.tools[self.tools.len() - 1].number
    }

    /// The tools no operation takes left out.
    pub fn drop_unused_tools(&mut self) {
        let ops = || self.setups.iter().flat_map(|s| &s.ops);
        let used: Vec<u32> = ops().map(|o| o.tool).collect();
        self.tools.retain(|t| used.contains(&t.number));
    }
}

/// An operation for each size of the holes open to the setup that no operation of it makes
/// yet: a drill of that size (the library's, or one like it).
pub fn drill_ops(job: &mut Job, setup: usize, input: &Input, library: &[ToolDef]) -> usize {
    let Some(s) = job.setups.get(setup) else {
        return 0;
    };
    let part = world(&input.parts);
    let Ok(side) = side_of(s, &part, &part) else {
        return 0;
    };
    let mut sizes: Vec<f64> = Vec::new();
    for h in holes_seen(input, &side) {
        if !sizes.iter().any(|d| (d - h.diameter).abs() < 0.02) {
            sizes.push(h.diameter);
        }
    }
    let made = |d: f64| {
        s.ops.iter().any(|o| {
            matches!(o.what, What::Holes { .. })
                && (job.tools.iter()).any(|t| t.number == o.tool && (t.diameter - d).abs() < 0.02)
        })
    };
    sizes.retain(|d| !made(*d));
    sizes.sort_by(|a, b| a.total_cmp(b));
    let [.., holes] = usual();
    let mut n = 0;
    for d in sizes {
        // (what is wider than a drill is milled)
        if d > 20.0 {
            continue;
        }
        let ready = |t: &&ToolDef| t.kind == ToolKind::Drill && (t.diameter - d).abs() < 0.02;
        let known = job.tools.iter().chain(library).find(ready).cloned();
        let t = known.unwrap_or_else(|| {
            // cut at the speed and the feed per turn of the drill nearest in size
            let like = (library.iter().filter(|t| t.kind == ToolKind::Drill))
                .min_by(|a, b| (a.diameter - d).abs().total_cmp(&(b.diameter - d).abs()));
            let (of, rpm, feed) =
                like.map_or((6.0, 2800.0, 140.0), |t| (t.diameter, t.spindle, t.feed));
            let round = |v: f64, to: f64| ((v / to).round() * to).max(to);
            let spindle = round(rpm * of / d, 10.0).min(20000.0);
            let feed = round(feed * (spindle / rpm) * (d / of), 5.0);
            ToolDef {
                number: 1,
                kind: ToolKind::Drill,
                diameter: (d * 1000.0).round() / 1000.0,
                angle: 118.0,
                feed,
                plunge: feed,
                spindle,
                stepdown: 0.0,
                stepover: 0.0,
                ..ToolDef::default()
            }
        });
        let number = job.with_tool(&t);
        let Some(t) = job.tools.iter().find(|t| t.number == number) else {
            continue;
        };
        let mut op = Op::new(holes.clone(), t);
        if let What::Holes { peck, .. } = &mut op.what {
            *peck = (0.75 * d).max(0.5);
        }
        job.setups[setup].ops.push(op);
        n += 1;
    }
    n
}

/// Operations to begin with for the setups of a job that have none: faced, roughed with the
/// largest end mill that goes into the part's hollows and again with a smaller one, walls and
/// floors finished, slopes and rounds followed by a ball, holes drilled. What turns out to cut
/// nothing goes again ([`prune`]).
pub fn suggest(job: &mut Job, input: &Input, library: &[ToolDef]) -> Result<usize, String> {
    let part = world(&input.parts);
    let (lo, hi) = part.bounds().ok_or("the job has no part to machine")?;
    // (a job just begun has its first side only)
    let begun = job.setups.len() == 1 && {
        let s = &job.setups[0];
        s.ops.is_empty() && *s == Setup::new(s.name.clone(), SIDES[0].1, 0)
    };
    if job.setups.is_empty() || begun {
        job.setups.clear();
        for (k, (name, toward)) in SIDES.iter().take(2).enumerate() {
            let name = crate::i18n::tr(name).to_string();
            job.setups.push(Setup::new(name, *toward, k as u32));
        }
    }
    let size = hi - lo;
    let mut across = [size.x, size.y, size.z];
    across.sort_by(f64::total_cmp);
    let mut flats: Vec<&ToolDef> = (library.iter().filter(|t| t.kind == ToolKind::Flat))
        .filter(|t| t.diameter <= (0.4 * across[1]).max(1.0))
        .collect();
    flats.sort_by(|a, b| b.diameter.total_cmp(&a.diameter));
    if flats.is_empty() {
        return Err("the tool library has no flat end mill small enough for the part".into());
    }
    let first = flats[0];
    // the next one half as wide or less, for the corners the first one leaves
    let second = (flats.iter()).find(|t| t.diameter <= 0.55 * first.diameter);
    let ball = (library.iter().filter(|t| t.kind == ToolKind::Ball)).min_by(|a, b| {
        let off = |t: &ToolDef| (t.diameter - 0.5 * first.diameter).abs();
        off(a).total_cmp(&off(b))
    });
    let [face, rough, walls, surface, _] = usual();
    let mut n = 0;
    for k in 0..job.setups.len() {
        if !job.setups[k].ops.is_empty() {
            continue;
        }
        let side = side_of(&job.setups[k], &part, &part)?;
        let seen = side.mesh(&part);
        // whether anything the tool sees is neither level nor upright
        let slopes = (0..seen.triangles.len()).any(|t| {
            let [a, b, c] = seen.triangle_vertices(t);
            let m = (b - a).cross(c - a);
            let l = m.length();
            l > 1e-6 && m.z / l > 0.05 && m.z / l < 0.9999
        });
        let mut ops: Vec<(What, &ToolDef, f64)> =
            vec![(face.clone(), first, 0.0), (rough.clone(), first, 0.3)];
        if let Some(t) = second {
            ops.push((rough.clone(), t, 0.3));
        }
        ops.push((walls.clone(), second.unwrap_or(&first), 0.3));
        if let (true, Some(t)) = (slopes, ball) {
            let what = match surface.clone() {
                What::Surface {
                    way,
                    tolerance,
                    faces,
                    ..
                } => What::Surface {
                    way,
                    tolerance,
                    faces,
                    apart: 0.1 * t.diameter,
                    slope: [2.0, 85.0],
                },
                w => w,
            };
            ops.push((what, t, 0.0));
        }
        // of a part turned over only what faces the tool is left to do: how deep that goes
        let turned = |s: &Setup| {
            let (a, b) = (s.toward, job.setups[k].toward);
            (0..3).all(|k| (a[k] + b[k]).abs() < 1e-9)
        };
        let over = job.setups[..k].iter().any(turned).then(|| {
            let (lo, hi) = seen.bounds().unwrap_or((Vec3::ZERO, Vec3::ZERO));
            let cell = ((hi.x - lo.x).max(hi.y - lo.y) / 400.0).max(1e-3);
            let grid = Stock::block([lo.x, lo.y], [hi.x, hi.y], lo.z, lo.z, cell);
            let tops = grid.tops(&seen, f64::NEG_INFINITY);
            let deepest = tops.iter().copied().filter(|z| z.is_finite());
            hi.z - deepest.fold(hi.z, f64::min)
        });
        for (what, t, past) in ops {
            let number = job.with_tool(t);
            let Some(t) = job.tools.iter().find(|t| t.number == number) else {
                continue;
            };
            let apart = match &what {
                What::Surface { apart, .. } => Some(*apart),
                _ => None,
            };
            let mut op = Op::new(what, t);
            if let (What::Surface { apart, .. }, Some(a)) = (&mut op.what, apart) {
                *apart = a;
            }
            op.depth = match over {
                Some(top) => Depth::Under { top },
                None => Depth::Bottom { past },
            };
            job.setups[k].ops.push(op);
            n += 1;
        }
        n += drill_ops(job, k, input, library);
    }
    Ok(n)
}

/// Leaves the operations out of a job, and of what was worked out for it, that turned out to
/// cut nothing (a tap cuts a thread, which is not seen). How many.
pub fn prune(job: &mut Job, planned: &mut Planned, limits: &Limits) -> usize {
    let mut n = 0;
    for s in planned.setups.iter_mut().rev() {
        let least = 1e-3 * s.start.cell.powi(2);
        let Some(setup) = job.setups.get_mut(s.index) else {
            continue;
        };
        for k in (0..s.ops.len()).rev() {
            let at = s.ops[k].index;
            let Some(op) = setup.ops.get(at) else {
                continue;
            };
            let tool = job.tools.iter().find(|t| t.number == op.tool);
            let taps = tool.is_some_and(|t| t.kind == ToolKind::Tap);
            match &s.ops[k].made {
                Ok(m) if taps || m.report.removed > least => continue,
                Ok(m) => planned.seconds -= m.time.total + limits.tool_change,
                Err(_) => {}
            }
            setup.ops.remove(at);
            s.ops.remove(k);
            for later in &mut s.ops[k..] {
                later.index -= 1;
            }
            n += 1;
        }
    }
    if n > 0 {
        job.drop_unused_tools();
    }
    n
}

/// How far the rotary axes turn for the side `z` to face the spindle, and the turn itself: the
/// world's directions as the machine has them then.
fn turned(axes: Rotary, flipped: [bool; 2], z: Vec3) -> Result<(Vec<(char, f64)>, Xform), String> {
    let (x, y, up) = (
        Vec3::new(1.0, 0.0, 0.0),
        Vec3::new(0.0, 1.0, 0.0),
        Vec3::new(0.0, 0.0, 1.0),
    );
    // the table's second axis turns the side over the first one's plane, the first one up
    let (letters, first, second) = match axes {
        Rotary::A => (['A', ' '], x, 0.0),
        Rotary::B => (['B', ' '], y, 0.0),
        // (both ways round come up: the shorter turn about C)
        Rotary::Ac | Rotary::Bc => {
            let flat = z.x.hypot(z.y);
            let to = match axes {
                Rotary::Ac => std::f64::consts::FRAC_PI_2,
                _ => 0.0,
            };
            let mut c = if flat < 1e-9 {
                0.0
            } else {
                to - z.y.atan2(z.x)
            };
            let half = std::f64::consts::PI;
            while c > 0.5 * half + 1e-9 {
                c -= half;
            }
            while c < -0.5 * half - 1e-9 {
                c += half;
            }
            match axes {
                Rotary::Ac => (['A', 'C'], x, c),
                _ => (['B', 'C'], y, c),
            }
        }
    };
    let about_c = Xform::rotation_about(up, second);
    let n = about_c.dir(z);
    let off = n.dot(first);
    if off.abs() > 1e-6 {
        return Err(format!(
            "a machine with the axis {} does not reach this side",
            axes.name()
        ));
    }
    let tilt = if first.x > 0.5 {
        n.y.atan2(n.z)
    } else {
        -n.x.atan2(n.z)
    };
    let turn = about_c.then(&Xform::rotation_about(first, tilt));
    // the axes are named by how the tool turns about the work: the table goes the other way
    let word = |a: f64, k: usize| {
        let d = -a.to_degrees() * if flipped[k] { -1.0 } else { 1.0 };
        // (no -0, no noise)
        let d = (d * 1e6).round() / 1e6;
        if d == 0.0 {
            0.0
        } else {
            d
        }
    };
    let mut out = vec![(letters[0], word(tilt, 0))];
    if letters[1] != ' ' {
        out.push((letters[1], word(second, 1)));
    }
    Ok((out, turn))
}

/// The programs of a job: each with the setup it is for, or one for all of them.
pub fn programs(
    job: &Job,
    planned: &Planned,
    title: &str,
) -> Result<Vec<(String, Program)>, String> {
    let post = job.output.post();
    let homes = !matches!(post.dialect, Dialect::Plain | Dialect::Grbl);
    let mut out: Vec<(String, Program)> = Vec::new();
    let mut tool = None::<u32>;
    let mut rpm = 0.0;
    for s in &planned.setups {
        let setup = &job.setups[s.index];
        let done: Vec<(&PlannedOp, &Made)> = (s.ops.iter())
            .filter_map(|o| Some((o, o.made.as_ref().ok()?)))
            .collect();
        if done.is_empty() {
            continue;
        }
        let fresh = out.is_empty() || job.output.apart;
        if fresh {
            let mut notes = vec![format!("Nurbix job: {title}")];
            if job.output.apart {
                notes[0] += &format!(", {}", setup.name);
            }
            let mut listed: Vec<u32> = Vec::new();
            for s in &planned.setups {
                if job.output.apart && s.index != planned.setups[out.len()].index {
                    continue;
                }
                for o in s.ops.iter().filter(|o| o.made.is_ok()) {
                    let n = job.setups[s.index].ops[o.index].tool;
                    if !listed.contains(&n) {
                        listed.push(n);
                    }
                }
            }
            let known = |n: &u32| job.tools.iter().find(|t| t.number == *n);
            notes.extend(listed.iter().filter_map(known).map(|t| t.describe()));
            let program = Program {
                notes,
                spindle: 0.0,
                moves: Vec::new(),
            };
            out.push((setup.name.clone(), program));
            tool = None;
        }
        // where the program counts from, and how the work gets there
        let (turn, angle, by, offset) = match &job.turning {
            Turning::Hand => (Vec::new(), 0.0, [0.0; 3], setup.offset),
            Turning::Rotary {
                axes,
                centre,
                flipped,
            } => {
                let (words, turn) = turned(*axes, *flipped, s.side.z)?;
                let x = turn.dir(s.side.x);
                let c = Vec3::new(centre[0], centre[1], centre[2]);
                let o = turn.dir(s.side.o - c);
                (words, x.y.atan2(x.x), [o.x, o.y, o.z], 0)
            }
        };
        let hand = turn.is_empty();
        let Some((_, program)) = out.last_mut() else {
            continue;
        };
        let moves = &mut program.moves;
        if !fresh || offset > 0 || !hand {
            moves.push(Move::Side {
                offset,
                turn,
                stop: hand && !fresh,
                note: match hand && !fresh {
                    true => format!("{}: turn the work over and set its zero", setup.name),
                    false => setup.name.clone(),
                },
            });
        }
        let mut still = true;
        for (o, made) in done {
            let op = &setup.ops[o.index];
            let Some(t) = job.tools.iter().find(|t| t.number == op.tool) else {
                continue;
            };
            if t.kind == ToolKind::Tap && post.dialect == Dialect::Grbl {
                return Err("GRBL cannot tap: it does not turn the spindle with the feed".into());
            }
            moves.push(Move::Note(op.title(&job.tools)));
            if tool != Some(t.number) {
                moves.push(Move::Tool {
                    number: t.number,
                    spindle: op.spindle,
                    note: t.describe(),
                });
            } else if still || rpm != op.spindle {
                moves.push(Move::Spindle {
                    on: true,
                    rpm: op.spindle,
                    laser: false,
                });
            }
            (tool, rpm, still) = (Some(t.number), op.spindle, false);
            let cuts = made.program.moved(angle, by);
            if homes {
                // over the work first, then down (the tool changer leaves the tool high up)
                let first = cuts.moves.iter().find_map(|m| match *m {
                    Move::Rapid {
                        x: Some(x),
                        y: Some(y),
                        ..
                    } => Some((x, y)),
                    Move::Drill { x, y, .. } => Some((x, y)),
                    _ => None,
                });
                if let Some((x, y)) = first {
                    moves.push(Move::Rapid {
                        x: Some(x),
                        y: Some(y),
                        z: None,
                    });
                }
            }
            moves.extend(cuts.moves);
        }
    }
    if out.is_empty() {
        return Err("the job has no toolpath: work it out first".into());
    }
    Ok(out)
}

/// The programs written to `path`, or with several of them to `name-1.nc`, `name-2.nc`...; what
/// was written.
pub fn write_files(
    job: &Job,
    planned: &Planned,
    path: &std::path::Path,
) -> Result<Vec<String>, String> {
    let part = |p: Option<&std::ffi::OsStr>, or: &str| {
        p.map_or(or.to_string(), |s| s.to_string_lossy().into_owned())
    };
    let (stem, ext) = (part(path.file_stem(), "job"), part(path.extension(), "nc"));
    let post = job.output.post();
    let made = programs(job, planned, &stem)?;
    let several = made.len() > 1;
    let mut said = Vec::new();
    for (k, (_, prog)) in made.iter().enumerate() {
        let to = match several {
            true => path.with_file_name(format!("{stem}-{}.{ext}", k + 1)),
            false => path.to_path_buf(),
        };
        let text = nurbix_mesh::post::write(prog, &post);
        std::fs::write(&to, &text).map_err(|e| format!("{}: {e}", to.display()))?;
        said.push(tf!(
            "{} lines of G-code written to {}",
            text.lines().count(),
            to.display()
        ));
    }
    Ok(said)
}

/// What became of a job, a line for each thing: for the command line and the assistant.
pub fn report(job: &Job, planned: &Planned) -> Vec<String> {
    let mut out = Vec::new();
    for s in &planned.setups {
        let setup = &job.setups[s.index];
        out.push(format!("setup {} {}", s.index + 1, setup.name));
        for o in &s.ops {
            let title = setup.ops[o.index].title(&job.tools);
            match &o.made {
                Err(e) if idle(e) => out.push(format!("  {} {title}: {e}", o.index + 1)),
                Err(e) => out.push(format!("  {} {title}: FAILED, {e}", o.index + 1)),
                Ok(m) => {
                    out.push(format!(
                        "  {} {title}: {:.0} s, removes {:.0} mm3",
                        o.index + 1,
                        m.time.total,
                        m.report.removed
                    ));
                    out.extend(m.troubles().iter().map(|t| format!("    WARNING: {t}")));
                }
            }
        }
        out.push(format!(
            "  left on the part, seen from here: {:.1} mm3, {:.2} mm at the thickest{}",
            s.left.left,
            s.left.thickest,
            match s.left.gouges {
                0 => String::new(),
                _ => format!("; WARNING: {:.2} mm2 cut too deep", s.left.gouge_area),
            }
        ));
    }
    out.push(format!("time in all: {:.0} s", planned.seconds));
    out
}

/// Whether every operation can be made and runs into nothing.
pub fn sound(planned: &Planned) -> bool {
    planned.setups.iter().all(|s| {
        s.left.gouges == 0
            && s.ops.iter().all(|o| match &o.made {
                Ok(m) => m.troubles().is_empty(),
                Err(e) => idle(e),
            })
    })
}

/// The sheet the machine's operator goes by, as a page (HTML): the tools with their lengths,
/// and for every setup the side, the zero, the blank's size there and the operations.
pub fn sheet(job: &Job, planned: &Planned, title: &str) -> String {
    use crate::i18n::tr;
    let esc = |s: &str| {
        s.replace('&', "&amp;")
            .replace('<', "&lt;")
            .replace('>', "&gt;")
    };
    let row = |cells: &[String], tag: &str| {
        let cells = cells.iter().map(|c| format!("<{tag}>{}</{tag}>", esc(c)));
        format!("<tr>{}</tr>\n", cells.collect::<String>())
    };
    let heads = |names: &[&str]| {
        let names: Vec<String> = names.iter().map(|n| tr(n).to_string()).collect();
        row(&names, "th")
    };
    let known = |v: f64| match v > 0.0 {
        true => num(v),
        false => "–".to_string(),
    };
    let clock = |s: f64| {
        let s = s.round() as u64;
        format!("{}:{:02}:{:02}", s / 3600, s / 60 % 60, s % 60)
    };
    let mut out = format!(
        "<!DOCTYPE html>\n<html><head><meta charset=\"utf-8\"><title>{0}</title>\n<style>\
         body{{font:14px sans-serif;margin:2em;color:#222}}table{{border-collapse:collapse;\
         margin:.6em 0 1.6em}}th,td{{border:1px solid #bbb;padding:.3em .7em;text-align:left}}\
         th{{background:#eee}}h2{{margin-top:1.4em}}.bad{{color:#b00}}@media print{{body{{margin:0}}\
         }}</style></head><body>\n<h1>{0}</h1>\n<p>{1}: {2}</p>\n",
        esc(title),
        tr("Machining time"),
        clock(planned.seconds)
    );
    out += &format!("<h2>{}</h2>\n<table>\n", tr("Tools"));
    out += &heads(&[
        "Number",
        "Tool",
        "Flute length (mm)",
        "Sticks out (mm)",
        "Holder diameter (mm)",
    ]);
    let used = |t: &&ToolDef| {
        (planned.setups.iter())
            .any(|s| (s.ops.iter()).any(|o| job.setups[s.index].ops[o.index].tool == t.number))
    };
    for t in job.tools.iter().filter(used) {
        // how far it has to stick out for its holder to pass
        let least = (planned.setups.iter())
            .flat_map(|s| s.ops.iter().map(move |o| (s, o)))
            .filter(|(s, o)| job.setups[s.index].ops[o.index].tool == t.number)
            .filter_map(|(_, o)| o.made.as_ref().ok().map(|m| m.report.reach))
            .fold(0.0, f64::max);
        let out_by = match t.reach > 0.0 {
            true if least > 0.0 => {
                format!("{} (≥ {})", num(t.reach), num((least * 10.0).ceil() / 10.0))
            }
            _ => known(t.reach),
        };
        out += &row(
            &[
                format!("T{}", t.number),
                t.told()
                    .split_once(' ')
                    .map_or_else(String::new, |(_, t)| t.to_string()),
                known(t.flute),
                out_by,
                known(t.holder),
            ],
            "td",
        );
    }
    out += "</table>\n";
    for s in &planned.setups {
        let setup = &job.setups[s.index];
        out += &format!("<h2>{}. {}</h2>\n<p>", s.index + 1, esc(&setup.name));
        let z = s.side.z;
        out += &format!(
            "{}: ({}, {}, {})<br>",
            tr("Tool from"),
            num(z.x),
            num(z.y),
            num(z.z)
        );
        let o = s.side.o;
        if job.turning == Turning::Hand {
            out += &format!("G{}: ", 54 + setup.offset);
        }
        out += &tf!(
            "zero at ({}, {}, {}) of the model",
            num(o.x),
            num(o.y),
            num(o.z)
        );
        let high = s.start.z.iter().copied().fold(f64::MIN, f64::max);
        out += &format!(
            "<br>{}</p>\n<table>\n",
            tf!(
                "the work's top at Z{}, its bottom at Z{}",
                num(high),
                num(s.start.bottom)
            )
        );
        out += &heads(&[
            "",
            "Operation",
            "Spindle (rpm)",
            "Feed (mm/min)",
            "Time",
            "",
        ]);
        for o in &s.ops {
            let op = &setup.ops[o.index];
            let (time, note) = match &o.made {
                Ok(m) => (clock(m.time.total), m.troubles().join("; ")),
                Err(e) => ("–".into(), crate::i18n::tr_said(e)),
            };
            out += &row(
                &[
                    (o.index + 1).to_string(),
                    op.told(&job.tools),
                    num(op.spindle),
                    num(op.feed),
                    time,
                    note,
                ],
                "td",
            );
        }
        out += "</table>\n";
    }
    out + "</body></html>\n"
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::{refresh_cache, Geometry};

    /// A plate 80 x 50 x 20 with a pocket 30 x 20, 8 deep, from above, one 6 deep from below,
    /// two holes of D6.8 through it and one 12 deep.
    fn plate() -> Part {
        let cut = |a: Part, b: Part| {
            nurbix_brep::boolean(&a, &b, nurbix_mesh::csg::BoolOp::Subtract).unwrap()
        };
        let at =
            |p: Part, v: [f64; 3]| p.transformed(&Xform::translation(Vec3::new(v[0], v[1], v[2])));
        let mut p = nurbix_brep::primitives::box_part(80.0, 50.0, 20.0);
        p = cut(
            p,
            at(
                nurbix_brep::primitives::box_part(30.0, 20.0, 10.0),
                [30.0, 15.0, 12.0],
            ),
        );
        p = cut(
            p,
            at(
                nurbix_brep::primitives::box_part(40.0, 30.0, 8.0),
                [25.0, 10.0, -2.0],
            ),
        );
        for x in [10.0, 70.0] {
            p = cut(
                p,
                at(
                    nurbix_brep::primitives::cylinder_part(3.4, 30.0),
                    [x, 10.0, -5.0],
                ),
            );
        }
        cut(
            p,
            at(
                nurbix_brep::primitives::cylinder_part(3.4, 20.0),
                [10.0, 40.0, 8.0],
            ),
        )
    }

    fn input(parts: Vec<Part>, holding: Vec<Part>) -> Input {
        let shape = |(k, p): (usize, Part)| {
            let fine = nurbix_brep::TessParams::for_part(&p);
            let (mesh, tri_face, _) = nurbix_brep::tessellate_part_tagged(&p, &fine);
            Shape {
                id: k as u64 + 1,
                part: Some(Arc::new(p)),
                mesh: Arc::new(mesh),
                tri_face,
                at: Xform::IDENTITY,
            }
        };
        let n = parts.len();
        Input {
            parts: parts.into_iter().enumerate().map(shape).collect(),
            holding: (holding.into_iter().enumerate())
                .map(|(k, p)| shape((n + k, p)))
                .collect(),
            blank: None,
        }
    }

    fn tool(kind: ToolKind, number: u32, diameter: f64) -> ToolDef {
        ToolDef {
            number,
            kind,
            diameter,
            ..ToolDef::default()
        }
    }

    /// The plate made from both sides.
    fn job() -> Job {
        let tools = vec![
            ToolDef {
                stepdown: 5.0,
                ..tool(ToolKind::Flat, 1, 10.0)
            },
            ToolDef {
                stepdown: 5.0,
                ..tool(ToolKind::Flat, 2, 6.0)
            },
            tool(ToolKind::Drill, 3, 6.8),
            ToolDef {
                pitch: 1.25,
                ..tool(ToolKind::Tap, 4, 8.0)
            },
        ];
        let [face, rough, walls, _, holes] = usual();
        let op = |w: &What, t: usize| Op::new(w.clone(), &tools[t]);
        let past = |o: Op| Op {
            depth: Depth::Bottom { past: 0.5 },
            ..o
        };
        let mut top = Setup::new("Top".into(), [0.0, 0.0, 1.0], 0);
        top.ops = vec![
            op(&face, 0),
            past(op(&rough, 0)),
            op(&rough, 1),
            past(op(&walls, 1)),
            op(&holes, 2),
            op(&holes, 3),
        ];
        let mut under = Setup::new("Bottom".into(), [0.0, 0.0, -1.0], 1);
        under.ops = vec![op(&face, 0), op(&rough, 0), op(&rough, 1), op(&walls, 1)];
        Job {
            tools,
            setups: vec![top, under],
            ..Job::default()
        }
    }

    #[test]
    fn a_plate_comes_out_of_its_blank_from_two_sides() {
        let job = job();
        let input = input(vec![plate()], Vec::new());
        let plan = plan(&job, &input, &Limits::default()).unwrap();
        assert_eq!(plan.setups.len(), 2);
        for s in &plan.setups {
            for o in &s.ops {
                let m = o
                    .made
                    .as_ref()
                    .unwrap_or_else(|e| panic!("{} {e}", o.index));
                assert!(m.troubles().is_empty(), "{} {:?}", o.index, m.troubles());
                assert!(m.report.removed > 0.0 || o.index == 5, "{}", o.index);
            }
            // nothing stands on the part but the pockets' corners a D6 mill does not reach
            assert!(s.left.left < 120.0, "{} {:?}", s.index, s.left);
            assert_eq!(s.left.gouges, 0, "{:?}", s.left);
        }
        assert!(plan.seconds > 60.0);
        // one program: G54, a stop to turn the work, G55; tools only changed when needed
        let programs = programs(&job, &plan, "plate").unwrap();
        assert_eq!(programs.len(), 1);
        let mut job = job;
        job.output.controller = "fanuc".into();
        let text = nurbix_mesh::post::write(&programs[0].1, &job.output.post());
        let count = |w: &str| text.lines().filter(|l| l.contains(w)).count();
        assert_eq!((count("G55"), count("M06")), (1, 6), "{text}");
        assert!(text.contains("G84"), "tapped");
        assert!(text.contains("M00"), "a stop to turn the work over");
        // the sheet names every tool and setup, the report every operation
        let page = sheet(&job, &plan, "a <plate>");
        assert!(page.contains("a &lt;plate&gt;") && page.contains("<h2>2. Bottom</h2>"));
        assert_eq!(page.matches("<td>T").count(), 4, "{page}");
        // the tool comes down in the open and goes in from the side: little time in ramps
        let rough = plan.setups[0].ops[1].made.as_ref().unwrap();
        assert!(rough.time.total < 300.0, "{:?}", rough.time);
        assert!(sound(&plan));
        let told = report(&job, &plan).join("\n");
        assert!(
            told.contains("setup 2 Bottom") && !told.contains("WARNING"),
            "{told}"
        );
        // apart: each side its own file
        job.output.apart = true;
        let both = super::programs(&job, &plan, "plate").unwrap();
        assert_eq!(both.len(), 2);
        assert_eq!((both[0].0.as_str(), both[1].0.as_str()), ("Top", "Bottom"));
        // the job is kept in a file as it is
        let text = serde_json::to_string(&job).unwrap();
        assert_eq!(serde_json::from_str::<Job>(&text).unwrap(), job);
    }

    #[test]
    fn the_tool_keeps_off_what_holds_the_work() {
        let mut job = job();
        job.setups.truncate(1);
        job.setups[0].ops.truncate(2);
        job.holding = vec![2];
        // a jaw at one side, higher than the part's bottom
        let jaw = nurbix_brep::primitives::box_part(20.0, 80.0, 25.0)
            .transformed(&Xform::translation(Vec3::new(-22.5, -10.0, -14.0)));
        let input = input(vec![plate()], vec![jaw]);
        let plan = plan(&job, &input, &Limits::default()).unwrap();
        for o in &plan.setups[0].ops {
            let m = o.made.as_ref().unwrap();
            assert!(m.troubles().is_empty(), "{:?}", m.troubles());
        }
    }

    #[test]
    fn rotary_axes_bring_each_side_to_the_spindle() {
        let near = |a: f64, b: f64| (a - b).abs() < 1e-6;
        // A turned by -90 brings +Y up on a table that turns the work the other way
        for (axes, z) in [
            (Rotary::A, [0.0, 1.0, 0.0]),
            (Rotary::A, [0.0, 0.0, -1.0]),
            (Rotary::B, [1.0, 0.0, 0.0]),
            (Rotary::Ac, [1.0, 0.0, 0.0]),
            (Rotary::Ac, [0.6, 0.48, 0.64]),
            (Rotary::Bc, [0.0, -1.0, 0.0]),
            (Rotary::Bc, [-0.6, 0.48, 0.64]),
        ] {
            let z = Vec3::new(z[0], z[1], z[2]);
            let (words, turn) = turned(axes, [false; 2], z).unwrap();
            let up = turn.dir(z);
            assert!(near(up.z, 1.0), "{axes:?} {z:?} {up:?}");
            // the words say the same turn: the table goes against them
            let mut back = Xform::IDENTITY;
            for (l, a) in words.iter().rev() {
                let axis = match l {
                    'A' => Vec3::new(1.0, 0.0, 0.0),
                    'B' => Vec3::new(0.0, 1.0, 0.0),
                    _ => Vec3::new(0.0, 0.0, 1.0),
                };
                back = back.then(&Xform::rotation_about(axis, -a.to_radians()));
            }
            let again = back.dir(z);
            assert!(near(again.z, 1.0), "{axes:?} {words:?} {again:?}");
        }
        assert!(turned(Rotary::A, [false; 2], Vec3::new(1.0, 0.0, 0.0)).is_err());
        // the plate from below on an A axis: one zero, the work turned by the machine
        let mut job = job();
        job.output.controller = "linuxcnc".into();
        job.turning = Turning::Rotary {
            axes: Rotary::A,
            centre: [40.0, 25.0, 10.0],
            flipped: [false; 2],
        };
        let input = input(vec![plate()], Vec::new());
        let plan = plan(&job, &input, &Limits::default()).unwrap();
        let programs = programs(&job, &plan, "plate").unwrap();
        let text = nurbix_mesh::post::write(&programs[0].1, &job.output.post());
        assert!(text.contains("A180") || text.contains("A-180"), "{text}");
        assert!(!text.contains("G55"));
        // the zero is where the axes meet: the blank's top is 11 above it on both sides
        let deep = |s: &PlannedSetup| {
            let (_, turn) = turned(Rotary::A, [false; 2], s.side.z).unwrap();
            turn.dir(s.side.o - Vec3::new(40.0, 25.0, 10.0)).z
        };
        assert!(near(deep(&plan.setups[0]), 11.0) && near(deep(&plan.setups[1]), 11.0));
    }

    #[test]
    fn operations_are_suggested_and_what_cuts_nothing_goes() {
        let input = input(vec![plate()], Vec::new());
        let mut job = Job::default();
        let n = suggest(&mut job, &input, &crate::tooling::default_library()).unwrap();
        assert_eq!(job.setups.len(), 2);
        assert!(n >= 8, "{n}");
        let mut plan = plan(&job, &input, &Limits::default()).unwrap();
        prune(&mut job, &mut plan, &Limits::default());
        let titles: Vec<String> = (job.setups.iter())
            .map(|s| {
                s.ops
                    .iter()
                    .map(|o| o.title(&job.tools))
                    .collect::<Vec<_>>()
                    .join(" | ")
            })
            .collect();
        for s in &plan.setups {
            for o in &s.ops {
                let m = o.made.as_ref().unwrap_or_else(|e| panic!("{titles:?} {e}"));
                assert!(
                    m.troubles().is_empty(),
                    "{titles:?} {} {:?}",
                    o.index,
                    m.troubles()
                );
                assert!(m.report.removed > 0.0, "{titles:?} {}", o.index);
            }
            // (the corners a D6 mill leaves in a pocket 8 deep: 4 · (1 - π/4) · 9 · 8 = 62)
            assert!(s.left.left < 70.0, "{titles:?} {:?}", s.left);
            assert_eq!(
                s.left.gouges, 0,
                "{} {:?} cell {}",
                s.index, s.left, s.start.cell
            );
        }
        // the D6.8 holes from above only; nothing slopes, so no ball
        let holes = |s: &Setup| {
            s.ops
                .iter()
                .filter(|o| matches!(o.what, What::Holes { .. }))
                .count()
        };
        assert_eq!(
            (holes(&job.setups[0]), holes(&job.setups[1])),
            (1, 0),
            "{titles:?}"
        );
        assert!(!job.tools.iter().any(|t| t.kind == ToolKind::Ball));
    }

    #[test]
    fn a_job_reads_the_bodies_it_is_for() {
        let mut cache = BuiltCache::default();
        let mut bodies: Vec<Body> = Vec::new();
        for (id, visible) in [(1, true), (2, true), (3, false)] {
            let cube = nurbix_brep::primitives::box_part(10.0, 10.0, 10.0);
            bodies.push(Body {
                id,
                name: format!("b{id}"),
                geom: Geometry::Brep(Arc::new(cube)),
                xf: Xform::IDENTITY,
                rot: [0.0; 3],
                pos: [0.0; 3],
                color: [0.5; 3],
                density: 1.0,
                mates: Vec::new(),
                visible,
                rev: id,
                tail: Default::default(),
                used: false,
                callouts: Vec::new(),
                member: None,
            });
        }
        refresh_cache(&bodies, &mut cache);
        let mut job = Job {
            blank: BlankShape::Body { id: 2 },
            ..Job::default()
        };
        let i = Input::of(&job, &bodies, &cache).unwrap();
        assert_eq!((i.parts.len(), i.parts[0].id), (1, 1));
        assert_eq!(i.blank.as_ref().map(|b| b.id), Some(2));
        job.parts = vec![3];
        job.holding = vec![1];
        let i = Input::of(&job, &bodies, &cache).unwrap();
        assert_eq!((i.parts[0].id, i.holding[0].id), (3, 1));
        job.blank = BlankShape::Body { id: 9 };
        assert!(Input::of(&job, &bodies, &cache).is_err());
    }
}
