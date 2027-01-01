//! A machining job: the parts, the blank they come out of and what holds it, the tools, and one
//! setup after another, each with the side the tool comes from, its zero and its operations.
//! The job is kept in the project; its toolpaths are worked out from it and the bodies as they
//! are ([`plan`]), every operation out of the material the ones before it left, and run on
//! that material at once: what each one cuts, leaves and runs into is known with its paths.

use crate::controls::Chosen;
use crate::i18n::tf;
use crate::job_lean;
use crate::job_speeds::{set, Cutting};
use crate::model::{Body, BuiltCache, FaceRef};
use crate::tooling::{num, ToolDef, ToolKind};
use nurbix_brep::{Part, TessParams, Xform};
use nurbix_mesh::cam::{self, Blank, CamParams};
use nurbix_mesh::carve::{self, Bed, Carve, Carved};
use nurbix_mesh::control::Control;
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
    #[serde(default)]
    pub blank: BlankShape,
    #[serde(default)]
    pub tools: Vec<ToolDef>,
    #[serde(default)]
    pub setups: Vec<Setup>,
    #[serde(default)]
    pub turning: Turning,
    #[serde(default)]
    pub output: Output,
    /// What is cut and what the machine can do, which speeds and feeds follow from.
    #[serde(default, skip_serializing_if = "Cutting::none")]
    pub cutting: Cutting,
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
        /// How far each axis turns (degrees, as the program has them); from as much as to:
        /// without end.
        #[serde(default)]
        ends: [[f64; 2]; 2],
        /// How fast each turns (degrees a minute).
        #[serde(default = "turning_speed")]
        speed: [f64; 2],
        /// The control keeps the tool's tip on its way while the axes turn (TCP).
        #[serde(default, skip_serializing_if = "is_false")]
        follows: bool,
    },
}

fn turning_speed() -> [f64; 2] {
    [5000.0; 2]
}

fn is_false(b: &bool) -> bool {
    !*b
}

impl Turning {
    /// Rotary axes as most machines have them.
    pub fn rotary(axes: Rotary) -> Turning {
        Turning::Rotary {
            axes,
            centre: [0.0; 3],
            flipped: [false; 2],
            ends: match axes {
                Rotary::A | Rotary::B => [[0.0; 2]; 2],
                _ => [[-120.0, 120.0], [0.0; 2]],
            },
            speed: turning_speed(),
            follows: !axes.table(),
        }
    }
}

/// The rotary axes: A turns about X, B about Y, C about Z. In a table the second of two sits
/// on the first; in a head C carries the other one.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum Rotary {
    A,
    B,
    Ac,
    Bc,
    HeadBTableC,
    HeadAc,
    HeadBc,
}

impl Rotary {
    pub const ALL: [Rotary; 7] = [
        Rotary::A,
        Rotary::B,
        Rotary::Ac,
        Rotary::Bc,
        Rotary::HeadBTableC,
        Rotary::HeadAc,
        Rotary::HeadBc,
    ];

    /// Whether only the table turns.
    pub fn table(self) -> bool {
        matches!(self, Rotary::A | Rotary::B | Rotary::Ac | Rotary::Bc)
    }

    /// Its axes' letters.
    pub fn letters(self) -> &'static [&'static str] {
        match self {
            Rotary::A => &["A"],
            Rotary::B => &["B"],
            Rotary::Ac | Rotary::HeadAc => &["A", "C"],
            Rotary::Bc | Rotary::HeadBTableC | Rotary::HeadBc => &["B", "C"],
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            Rotary::A => "A",
            Rotary::B => "B",
            Rotary::Ac => "A + C",
            Rotary::Bc => "B + C",
            Rotary::HeadBTableC => "B head, C table",
            Rotary::HeadAc => "A + C head",
            Rotary::HeadBc => "B + C head",
        }
    }
}

/// How the programs are written.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Output {
    /// The controller (see [`Dialect::key`]).
    pub controller: String,
    /// A control of one's own, like that one, as its file says it: a project has it with it.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub control: Option<String>,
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
            control: None,
            coolant: false,
            line_numbers: false,
            program: 1,
            arc_tolerance: 0.01,
            apart: false,
        }
    }
}

impl Output {
    /// The controller Nurbix knows: the one chosen, or the one that one's own is like.
    pub fn dialect(&self) -> Dialect {
        Dialect::from_key(&self.controller).unwrap_or_default()
    }

    /// Programs as a control of one's own wants them, or as Nurbix's `d` does.
    pub fn take(&mut self, chosen: &Chosen) {
        (self.controller, self.control) = match chosen {
            Chosen::Known(d) => (d.key().into(), None),
            Chosen::Own(c) => (c.base.key().into(), Some(c.write())),
        };
    }

    /// The control chosen, by its name; what cannot be read is as Nurbix's own.
    pub fn chosen(&self) -> Chosen {
        match self.control.as_deref().map(Control::read) {
            Some(Ok(c)) => Chosen::Own(c),
            _ => Chosen::Known(self.dialect()),
        }
    }

    pub fn post(&self) -> Result<Post, String> {
        let chosen = match &self.control {
            Some(t) => Chosen::Own(Control::read(t)?),
            None => Chosen::Known(self.dialect()),
        };
        Ok(Post {
            tool: 1,
            coolant: self.coolant,
            line_numbers: self.line_numbers,
            program: self.program,
            arc_tolerance: self.arc_tolerance,
            ..chosen.post()?
        })
    }
}

/// One clamping of the work, or one side of it turned to the spindle.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Setup {
    pub name: String,
    /// The way from the work to the spindle, and the program's X, in the world.
    pub toward: [f64; 3],
    pub x: [f64; 3],
    #[serde(default)]
    pub zero: Zero,
    /// The work offset: 0 is `G54`, 5 is `G59`.
    #[serde(default)]
    pub offset: u32,
    #[serde(default)]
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
    /// Slots as wide as the tool, and flat faces narrower than it, cut in one way along their
    /// middle ([`crate::job_slots`]).
    Slots {
        stepdown: f64,
        /// The angle the tool goes in at, along the slot (0: straight down).
        ramp: f64,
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
        /// Those that open to other sides too, the tool turned to each.
        #[serde(default, skip_serializing_if = "is_false")]
        every: bool,
    },
    /// Faces followed by a tool that leans.
    Follow {
        along: Along,
        apart: f64,
        tolerance: f64,
        stance: Stance,
        /// Square to the surface: leaning forward, and to the left (degrees).
        lead: f64,
        tilt: f64,
        /// No farther from the setup's side than this (degrees).
        most: f64,
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        faces: Vec<FacePick>,
    },
    /// Walls cut by the tool's side, leaning as they do.
    Side {
        /// How deep a pass goes (0: the whole wall at once).
        stepdown: f64,
        leave: f64,
        /// The tip this far below the wall's lower edge.
        past: f64,
        tolerance: f64,
        most: f64,
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        faces: Vec<FacePick>,
    },
    /// All round an axis that the tool points at while the work turns.
    Round {
        /// The world's axis it goes round, through the middle of the rotary axes: 0 X, 1 Y, 2 Z.
        about: u8,
        /// Cleared in steps, or finished.
        rough: bool,
        /// Round and round instead of along the axis (finishing).
        around: bool,
        stepdown: f64,
        leave: f64,
        /// Lines this far apart: mm, or for roughing a part of the diameter in percent.
        apart: f64,
        tolerance: f64,
        /// No nearer to the axis than this.
        core: f64,
        /// This much of the part's length left out at each end.
        ends: [f64; 2],
    },
    /// Where the work really is, found by a touch probe: the setup's work offset is corrected
    /// by it ([`crate::job_probe`]).
    Measure {
        /// What of the blank is touched along X and along Y.
        x: Spot,
        y: Spot,
        /// Its top too.
        top: bool,
        /// These faces of the parts instead.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        faces: Vec<FacePick>,
        /// Sides are touched this far below their upper edge.
        deep: f64,
        /// How far off the zero set by hand may be.
        within: f64,
        /// How fast the probe goes where nothing should be (mm/min).
        travel: f64,
    },
}

/// What a probe looks for along an axis.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum Spot {
    No,
    /// The side at the axis' low end, or at its high end.
    Low,
    High,
    /// The middle between both.
    Middle,
}

/// Which way the lines over a surface run.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum Along {
    X,
    Y,
    Levels,
    /// Along one or the other of each face's own directions.
    U,
    V,
}

/// How a leaning tool stands to the surface.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum Stance {
    Square,
    /// As the setup looks, leaning only where it has to.
    Upright,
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

    pub fn resolve(&self, part: &Part) -> Option<usize> {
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
            What::Slots { .. } => "Slots and narrow flats",
            What::Holes { .. } => "Holes",
            What::Follow { .. } => "Leaning along faces",
            What::Side { .. } => "Walls with the tool's side",
            What::Round { rough: true, .. } => "Roughing round an axis",
            What::Round { .. } => "Finishing round an axis",
            What::Measure { .. } => "Zero found by a probe",
        }
    }

    /// Whether a tool can do it.
    pub fn takes(&self, t: &ToolDef) -> bool {
        match self {
            What::Face { .. } | What::Rough { .. } => {
                matches!(t.kind, ToolKind::Flat | ToolKind::Bull)
            }
            What::Walls { .. } | What::Slots { .. } => t.kind == ToolKind::Flat,
            What::Surface { .. } | What::Follow { .. } | What::Round { .. } => t.kind.mills(),
            What::Side { .. } => matches!(t.kind, ToolKind::Flat | ToolKind::Bull),
            What::Holes { .. } => t.kind.holes(),
            What::Measure { .. } => t.kind == ToolKind::Probe,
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
            What::Surface { apart, .. } | What::Follow { apart, .. } => {
                set(apart, t.stepover * t.diameter);
            }
            What::Round {
                rough: true,
                stepdown,
                apart,
                ..
            } => {
                set(stepdown, t.stepdown);
                set(apart, 100.0 * t.stepover);
            }
            What::Round { apart, .. } => set(apart, t.stepover * t.diameter),
            // (the whole width of the tool at once)
            What::Slots { stepdown, .. } => set(stepdown, 0.5 * t.stepdown),
            What::Holes { .. } | What::Side { .. } | What::Measure { .. } => {}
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
pub fn usual() -> [What; 11] {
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
            every: false,
        },
        What::Follow {
            along: Along::Levels,
            apart: 0.4,
            tolerance: 0.01,
            stance: Stance::Upright,
            lead: 0.0,
            tilt: 0.0,
            most: 90.0,
            faces: Vec::new(),
        },
        What::Side {
            stepdown: 0.0,
            leave: 0.0,
            past: 0.0,
            tolerance: 0.01,
            most: 90.0,
            faces: Vec::new(),
        },
        What::Round {
            about: 0,
            rough: true,
            around: false,
            stepdown: 2.0,
            leave: 0.3,
            apart: 40.0,
            tolerance: 0.01,
            core: 0.0,
            ends: [0.0; 2],
        },
        What::Round {
            about: 0,
            rough: false,
            around: true,
            stepdown: 2.0,
            leave: 0.0,
            apart: 0.4,
            tolerance: 0.01,
            core: 0.0,
            ends: [0.0; 2],
        },
        What::Slots {
            stepdown: 1.0,
            ramp: 3.0,
        },
        What::Measure {
            x: Spot::Low,
            y: Spot::Low,
            top: true,
            faces: Vec::new(),
            deep: 5.0,
            within: 3.0,
            travel: 2000.0,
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

/// How far the triangles a tool is led by may be off the part (mm).
const FINE: f64 = 0.005;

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

    /// The same with the parts' surfaces as finely in triangles as they are cut, not as they
    /// are shown.
    pub fn fine(&self) -> Input {
        use rayon::prelude::*;
        let shape = |s: &Shape| {
            let shown = s.part.as_ref().map(|p| (p, TessParams::for_part(p)));
            let Some((part, shown)) = shown.filter(|(_, t)| t.deflection > FINE) else {
                return s.clone();
            };
            // (no finer than a hundred-thousandth of its size, and no more than about a
            // million triangles of it)
            let many = s.mesh.triangles.len() as f64 * 1e-6;
            let least = (0.02f64.max(many) * shown.deflection).min(shown.deflection);
            let fine = TessParams {
                deflection: FINE.max(least),
                ..shown
            };
            let (mesh, tri_face, report) = nurbix_brep::tessellate_part_healed(part, &fine);
            if report.failed_faces > 0 || mesh.triangles.is_empty() {
                return s.clone();
            }
            Shape {
                mesh: Arc::new(mesh),
                tri_face,
                ..s.clone()
            }
        };
        Input {
            parts: self.parts.par_iter().map(shape).collect(),
            holding: self.holding.clone(),
            blank: self.blank.clone(),
        }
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
    /// The corners of the boxes round the parts, the blank and what holds them (world).
    pub corners: Vec<Vec3>,
    /// What every side cut off the blank, those made before the job first.
    pub cuts: Vec<(Side, Stock)>,
}

impl Planned {
    /// How far from a place in the world the work and what holds it reach.
    pub fn reach(&self, from: Vec3) -> f64 {
        let far = self.corners.iter().map(|c| (*c - from).length());
        far.fold(0.0, f64::max)
    }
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
    /// The start again as it is from every side, where a tool leans: for looking at.
    pub whole: Option<Arc<Carve>>,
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
    /// The same before and after an operation that leaned the tool, as it is from every side.
    pub carved: Option<Carved>,
    /// What else there is to say of it.
    pub notes: Vec<String>,
}

impl PlannedSetup {
    /// The material after the first `k` operations as it is from every side, if a tool leaned
    /// in one of them.
    pub fn carved(&self, k: usize) -> Option<Carve> {
        let done = &self.ops[..k.min(self.ops.len())];
        let last = done
            .iter()
            .rposition(|o| o.made.as_ref().is_ok_and(|m| m.carved.is_some()))?;
        let c = done[last].made.as_ref().ok()?.carved.as_ref()?;
        let mut out = (*c.after).clone();
        // (what others cut after it is known from above)
        if done[last + 1..].iter().any(|o| o.made.is_ok()) {
            out.under(self.after(k), true, |p| p);
        }
        Some(out)
    }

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
        if r.holder_hits > 0 && self.carved.is_some() {
            out.push(tf!("the holder runs into the work at {}", at(r.holder_at)));
        } else if r.holder_hits > 0 {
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
pub fn placement(side: &Side) -> Xform {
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
    holes_from(input, &placement(side))
}

/// The holes that open upwards once the parts are placed by `to`.
pub fn holes_from(input: &Input, to: &Xform) -> Vec<Hole> {
    (input.parts.iter())
        .filter_map(|s| s.part.as_ref().map(|p| (s, p)))
        .flat_map(|(s, p)| nurbix_brep::drill_holes(p, &s.mesh, &s.at.then(to)))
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
    pub fn takes(&self, t: &ToolDef, h: &Hole) -> bool {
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
pub struct Bench<'a> {
    pub input: &'a Input,
    pub side: &'a Side,
    pub turning: &'a Turning,
    /// The parts, and those with what holds them and their drilled holes filled, in the setup's
    /// axes.
    pub part: &'a TriMesh,
    all: &'a TriMesh,
    /// What holds the parts.
    pub held: &'a TriMesh,
    /// The blank as it was at first, in the setup's axes and in the world.
    pub blank: &'a TriMesh,
    pub whole: &'a TriMesh,
    /// What was made before: the setups, and the operations of this one.
    pub job: &'a Job,
    pub before: (&'a [PlannedSetup], &'a [PlannedOp]),
    /// Which setup of the job this is.
    pub setup: usize,
    /// The parts' top and bottom.
    top: f64,
    bottom: f64,
    pub now: &'a Stock,
    pub tool: &'a ToolDef,
    /// The blank is turned work: its round faces are done.
    pub turned: bool,
}

impl Bench<'_> {
    /// The lowest an operation goes, and the highest anything stands.
    pub fn lowest(&self, op: &Op) -> f64 {
        self.depth(op.depth)
    }

    pub fn highest(&self) -> f64 {
        self.top.max(self.peak())
    }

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
                if self.turned {
                    let mut raw = self.now.clone();
                    raw.z = raw.tops(self.blank, raw.bottom);
                    tp.only_through(&raw, t.diameter);
                    if tp.passes.is_empty() {
                        return Err("nothing to finish: the turned faces are done".into());
                    }
                }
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
            What::Slots { .. } => crate::job_slots::cut(self, op, title),
            What::Holes {
                which,
                cycle,
                dwell,
                peck,
                retract,
                past,
                only,
                ..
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
            What::Follow { .. } | What::Side { .. } | What::Round { .. } => {
                Err("this operation leans the tool".into())
            }
            What::Measure { .. } => crate::job_probe::measure(self, op, title).map(|m| m.program),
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
fn cell_of(job: &Job, s: &Setup, (w, d): (f64, f64), turned: bool) -> [f64; 2] {
    let mills = |o: &&Op| o.on;
    let small = (s.ops.iter().filter(mills))
        .filter_map(|o| job.tools.iter().find(|t| t.number == o.tool))
        .filter(|t| t.kind != ToolKind::Probe)
        .map(|t| t.diameter)
        .fold(f64::MAX, f64::min);
    let small = if small == f64::MAX { 8.0 } else { small };
    let cells = |n: f64| (w * d / n).sqrt();
    // (turned work is small, and looked at closely)
    let fine = if turned { 64.0 } else { 24.0 };
    let own = (small / 8.0).min(cells(2.5e5).max(small / fine));
    [own, cells(1.0e6).max(0.02)]
}

/// The job's toolpaths and what they do, worked out one operation after the other. `limits`
/// are the machine's, for the time it takes.
pub fn plan(job: &Job, input: &Input, limits: &Limits) -> Result<Planned, String> {
    worked_out(job, input, limits, None)
}

/// [`plan`] for work that was turned, of which `cuts` were milled before.
pub fn plan_after(
    job: &Job,
    input: &Input,
    limits: &Limits,
    cuts: &[(Side, Stock)],
) -> Result<Planned, String> {
    worked_out(job, input, limits, Some(cuts))
}

fn worked_out(
    job: &Job,
    input: &Input,
    limits: &Limits,
    turned: Option<&[(Side, Stock)]>,
) -> Result<Planned, String> {
    let input = &input.fine();
    let part = world(&input.parts);
    let held = world(&input.holding);
    let blank = blank_mesh(job, &part, input)?;
    let corners = [&part, &held, &blank]
        .into_iter()
        .filter_map(|m| m.bounds())
        .flat_map(|(a, b)| {
            let pick =
                |k: usize, bit: usize, lo: f64, hi: f64| if k >> bit & 1 == 0 { lo } else { hi };
            (0..8).map(move |k| {
                Vec3::new(
                    pick(k, 0, a.x, b.x),
                    pick(k, 1, a.y, b.y),
                    pick(k, 2, a.z, b.z),
                )
            })
        })
        .collect();
    let mut work = Work::new(blank);
    work.cuts.extend(turned.into_iter().flatten().cloned());
    // every side in cells as fine as the finest: cells seen from opposite sides are the same
    let mut views = Vec::new();
    for s in &job.setups {
        let side = side_of(s, &part, &work.blank)?;
        let (lo, hi) = side.mesh(&work.blank).bounds().ok_or("no blank")?;
        let used = |t: &&ToolDef| s.ops.iter().any(|o| o.on && o.tool == t.number);
        let wide = (job.tools.iter().filter(used)).map(|t| t.diameter);
        let room = wide.fold(1.0, f64::max) + 2.0;
        let size = (hi.x - lo.x + 2.0 * room, hi.y - lo.y + 2.0 * room);
        views.push((side, room, cell_of(job, s, size, turned.is_some())));
    }
    let fine = views.iter().map(|v| v.2[0]).fold(f64::MAX, f64::min);
    let least = views.iter().map(|v| v.2[1]).fold(0.0, f64::max);
    let cell = fine.max(least);
    let mut setups: Vec<PlannedSetup> = Vec::new();
    let mut seconds = 0.0;
    for (index, (s, (side, room, _))) in job.setups.iter().zip(views).enumerate() {
        let mesh = side.mesh(&part);
        let holding = side.mesh(&held);
        let raw = side.mesh(&work.blank);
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
        let leans = s.ops.iter().any(|o| o.on && job_lean::leans(&o.what));
        let whole = (leans && job.turning != Turning::Hand)
            .then(|| {
                let below = under.as_deref();
                let fine = (0.1, 400_000);
                carve::material(&side, &start, below, &work.cuts, &work.carved, fine)
            })
            .flatten()
            .map(Arc::new);
        // what leaning tools cut here, and whether nothing else cut since
        let mut carved: Vec<Carved> = Vec::new();
        let mut still = false;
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
                    turning: &job.turning,
                    part: &mesh,
                    all: &all,
                    held: &holding,
                    blank: &raw,
                    whole: &work.blank,
                    job,
                    before: (&setups, &ops),
                    setup: index,
                    top: hi.z,
                    bottom: lo.z,
                    now: &now,
                    tool,
                    turned: turned.is_some(),
                };
                if job_lean::leans(&op.what) {
                    let slowest = match &job.turning {
                        Turning::Rotary { speed, .. } => speed[0].min(speed[1]).max(1.0),
                        Turning::Hand => limits.turn,
                    };
                    if job.turning == Turning::Hand {
                        return Err(job_lean::NO_AXES.into());
                    }
                    // (fine enough for the tool's roundness)
                    let grid = (tool.diameter / 14.0).clamp(0.02, 2.0);
                    let last = carved.last().filter(|_| still);
                    let before = match last {
                        Some(c) => c.after.clone(),
                        None => {
                            let earlier: Vec<Carved> =
                                work.carved.iter().chain(&carved).cloned().collect();
                            let under = under.as_deref();
                            carve::material(
                                &side,
                                &now,
                                under,
                                &work.cuts,
                                &earlier,
                                (grid, 6_000_000),
                            )
                            .map(Arc::new)
                            .ok_or("no material is left to cut")?
                        }
                    };
                    let made = bench.lean(op, &op.title(&job.tools), &before)?;
                    let mut after = (*before).clone();
                    let report = Bed::new(&mesh, &holding).run(
                        &mut after,
                        &made.program,
                        &tool.solid(),
                        0.02,
                    );
                    let cut = Carved {
                        side,
                        after: Arc::new(after),
                        before,
                    };
                    return Ok(Made {
                        time: estimate(
                            &made.program,
                            &Limits {
                                turn: slowest,
                                ..limits.clone()
                            },
                        ),
                        program: made.program,
                        report,
                        after: Arc::new(cut.after.lower(&cut.before, &now)),
                        carved: Some(cut),
                        notes: made.notes,
                    });
                }
                let title = op.title(&job.tools);
                let (mut program, notes) = match op.what {
                    What::Measure { .. } => {
                        let m = crate::job_probe::measure(&bench, op, &title)?;
                        (m.program, m.notes)
                    }
                    _ => (bench.work(op, &title)?, Vec::new()),
                };
                let run = |program: &Program| {
                    let mut sim = Sim::on((*now).clone(), &mesh, 0.02_f64.max(0.05 * cell));
                    if !holding.triangles.is_empty() {
                        sim.keep_off(&holding);
                    }
                    sim.run(program, &[], tool.solid());
                    sim
                };
                let mut sim = run(&program);
                if let Some(eased) = sim.eased(&program, 0.5, op.plunge) {
                    sim = run(&eased);
                    program = eased;
                }
                let report = sim.report();
                if let Some(under) = &under {
                    opened.extend(sim.stock.open(under));
                }
                Ok(Made {
                    time: estimate(&program, limits),
                    program,
                    report,
                    after: Arc::new(sim.stock),
                    carved: None,
                    notes,
                })
            })();
            if let Ok(m) = &made {
                still = m.carved.is_some();
                carved.extend(m.carved.clone());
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
        work.carved.extend(carved);
        setups.push(PlannedSetup {
            index,
            side,
            part: Arc::new(mesh),
            start,
            under,
            whole,
            ops,
            left: Report::default(),
        });
    }
    // what stands when all is done
    for s in &mut setups {
        if let Some(end) = work.seen(&s.side, cell, 0.0, None) {
            let tol = 0.02_f64.max(1.2 * end.blur);
            // (where a tool leaned, from every side: one side does not see it all)
            let whole = (!work.carved.is_empty())
                .then(|| {
                    let fine = (0.1, 2_000_000);
                    let below = work.seen(&s.side.under(), cell, 0.0, None);
                    let (cuts, carved) = (&work.cuts, &work.carved);
                    carve::material(&s.side, &end, below.as_ref(), cuts, carved, fine)
                })
                .flatten();
            if let Some(now) = whole {
                s.left = Bed::new(&s.part, &TriMesh::default()).left(&now);
                continue;
            }
            s.left = Sim::on(end, &s.part, tol).report();
        }
    }
    Ok(Planned {
        setups,
        seconds,
        corners,
        cuts: work.cuts,
    })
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
    /// The job without what its speeds were worked out from: no toolpath hangs on that.
    pub fn but_cutting(&self) -> Job {
        let mut job = self.clone();
        job.cutting = Cutting::default();
        job.tools
            .iter_mut()
            .for_each(|t| (t.hss, t.teeth) = (None, 0));
        job
    }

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

/// A drill `d` wide, cut at the speed and the feed per turn of the library's nearest in size.
pub fn drill_of(d: f64, library: &[ToolDef]) -> ToolDef {
    let like = (library.iter().filter(|t| t.kind == ToolKind::Drill))
        .min_by(|a, b| (a.diameter - d).abs().total_cmp(&(b.diameter - d).abs()));
    let (of, rpm, feed) = like.map_or((6.0, 2800.0, 140.0), |t| (t.diameter, t.spindle, t.feed));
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
    let [_, _, _, _, holes, ..] = usual();
    let mut n = 0;
    for d in sizes {
        // (what is wider than a drill is milled)
        if d > 20.0 {
            continue;
        }
        let ready = |t: &&ToolDef| t.kind == ToolKind::Drill && (t.diameter - d).abs() < 0.02;
        let known = job.tools.iter().chain(library).find(ready).cloned();
        let t = known.unwrap_or_else(|| drill_of(d, library));
        let number = job.with_tool(&t);
        let Some(t) = job.tools.iter().find(|t| t.number == number) else {
            continue;
        };
        let mut op = Op::new(holes.clone(), t);
        if let What::Holes { peck, .. } = &mut op.what {
            *peck = (0.75 * d).max(0.5);
        }
        let _ = set(&mut op, t, &job.cutting);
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
    let [face, rough, walls, surface, ..] = usual();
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
            // (where the material is known the tool runs by it, not by the library)
            let _ = set(&mut op, t, &job.cutting);
            job.setups[k].ops.push(op);
            n += 1;
        }
        n += drill_ops(job, k, input, library);
    }
    Ok(n)
}

/// Leaves the operations out of a job, and of what was worked out for it, that turned out to
/// cut nothing (a tap cuts a thread, which is not seen; a probe cuts nothing). How many.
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
            let taps = tool.is_some_and(|t| matches!(t.kind, ToolKind::Tap | ToolKind::Probe));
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

/// The programs of a job: each with the setup it is for, or one for all of them.
pub fn programs(
    job: &Job,
    planned: &Planned,
    title: &str,
) -> Result<Vec<(String, Program)>, String> {
    let post = job.output.post()?;
    let style = post.style();
    let homes = style.homes();
    let mut out: Vec<(String, Program)> = Vec::new();
    let mut tool = None::<u32>;
    let mut rpm = 0.0;
    let machine = job_lean::machine(job, 5000.0);
    let head = machine.as_ref().is_some_and(|m| !m.table());
    // over everything, however the work is turned
    let high = machine.as_ref().map(|m| {
        let wide = job
            .tools
            .iter()
            .map(|t| t.holder.max(t.diameter))
            .fold(0.0, f64::max);
        let clear = (job.setups.iter().flat_map(|s| &s.ops)).map(|o| o.clearance);
        planned.reach(m.centre) + 0.5 * wide + clear.fold(1.0, f64::max)
    });
    // a control that does not know the machine's own zero has to be taken there
    let rise = |moves: &mut Vec<Move>| {
        if let (false, Some(z)) = (homes, high) {
            moves.push(Move::Rapid {
                x: None,
                y: None,
                z: Some(z),
            });
        }
    };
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
            // (a turning head: every operation is run by all the axes)
            Turning::Rotary { .. } if head => (Vec::new(), 0.0, [0.0; 3], 0),
            Turning::Hand => (Vec::new(), 0.0, [0.0; 3], setup.offset),
            Turning::Rotary { axes, .. } => {
                let m = machine.as_ref().ok_or(job_lean::NO_AXES)?;
                let a = m.start(s.side.z).map_err(|_| {
                    format!(
                        "a machine with the axis {} does not reach this side",
                        axes.name()
                    )
                })?;
                let x = m.turned(s.side.x, a);
                let o = m.turned(s.side.o - m.centre, a);
                let words = m.words(a).into_iter().flatten().collect();
                (words, x.y.atan2(x.x), [o.x, o.y, o.z], 0)
            }
        };
        let hand = turn.is_empty() && !head;
        let Some((_, program)) = out.last_mut() else {
            continue;
        };
        let moves = &mut program.moves;
        if (!fresh || offset > 0 || !hand) && !head {
            rise(moves);
            moves.push(Move::Side {
                offset,
                turn: turn.clone(),
                stop: hand && !fresh,
                note: match hand && !fresh {
                    true => format!("{}: turn the work over and set its zero", setup.name),
                    false => setup.name.clone(),
                },
            });
        }
        let mut still = true;
        let mut away = false;
        for (o, made) in done {
            let op = &setup.ops[o.index];
            let Some(t) = job.tools.iter().find(|t| t.number == op.tool) else {
                continue;
            };
            if t.kind == ToolKind::Tap && !style.taps() {
                return Err(format!(
                    "'{}' cannot tap: it does not turn the spindle with the feed",
                    style.name
                ));
            }
            if head || job_lean::leans(&op.what) {
                let Some(m) = &machine else {
                    return Err(job_lean::NO_AXES.into());
                };
                if t.kind == ToolKind::Tap {
                    return Err("a turning head cannot tap here".into());
                }
                let world = job_lean::in_world(&made.program, &s.side);
                let tol = 0.5 * job.output.arc_tolerance.max(0.004);
                let reach = high.unwrap_or_default();
                let (turn, run) = job_lean::on_machine(m, &world, &style, (tol, reach))?;
                rise(moves);
                moves.push(Move::Side {
                    offset: 0,
                    turn,
                    stop: false,
                    note: op.title(&job.tools),
                });
                moves.push(if tool == Some(t.number) {
                    Move::Spindle {
                        on: true,
                        rpm: op.spindle,
                        laser: false,
                    }
                } else {
                    Move::Tool {
                        number: t.number,
                        spindle: op.spindle,
                        note: t.describe(),
                    }
                });
                (tool, rpm, still) = (Some(t.number), op.spindle, false);
                moves.extend(run);
                away = true;
                continue;
            }
            if std::mem::take(&mut away) {
                // back to the setup's own side
                rise(moves);
                moves.push(Move::Side {
                    offset,
                    turn: turn.clone(),
                    stop: false,
                    note: setup.name.clone(),
                });
                still = true;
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
            for m in &cuts.moves {
                let Move::Find(f) = m else { continue };
                if let Some(p) = style.lacks(f) {
                    return Err(format!(
                        "'{}' cannot measure this: its text '{}' is empty",
                        style.name,
                        p.about().name
                    ));
                }
            }
            if homes || machine.is_some() {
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
    let post = job.output.post()?;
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
                    out.extend(m.notes.iter().map(|t| format!("    note: {t}")));
                    let op = &setup.ops[o.index];
                    if let Some(t) = job.tools.iter().find(|t| t.number == op.tool) {
                        let load = crate::job_speeds::load(op, t, &job.cutting);
                        out.extend(load.map(|l| {
                            format!("    {}", crate::job_speeds::line(&l, t.kind.mills()))
                        }));
                        let wrong = crate::job_speeds::troubles(op, t, &job.cutting);
                        out.extend(wrong.iter().map(|w| format!("    note: {w}")));
                    }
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
        match &job.turning {
            Turning::Hand => {
                out += &format!("G{}: ", 54 + setup.offset);
                out += &tf!(
                    "zero at ({}, {}, {}) of the model",
                    num(o.x),
                    num(o.y),
                    num(o.z)
                );
            }
            // (one zero for all of them)
            Turning::Rotary { axes, centre, .. } => {
                out += &tf!(
                    "{}: zero where the rotary axes meet, ({}, {}, {}) of the model",
                    tr(axes.name()),
                    num(centre[0]),
                    num(centre[1]),
                    num(centre[2])
                );
            }
        }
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
                Ok(m) => {
                    let all: Vec<String> =
                        m.troubles().into_iter().chain(m.notes.clone()).collect();
                    (clock(m.time.total), all.join("; "))
                }
                Err(e) => ("–".into(), crate::i18n::tr_said(e)),
            };
            out += &row(
                &[
                    (o.index + 1).to_string(),
                    op.told(&job.tools),
                    known(op.spindle),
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
pub mod tests {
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

    pub fn input(parts: Vec<Part>, holding: Vec<Part>) -> Input {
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

    pub fn tool(kind: ToolKind, number: u32, diameter: f64) -> ToolDef {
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
        let [face, rough, walls, _, holes, ..] = usual();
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
        let text = nurbix_mesh::post::write(&programs[0].1, &job.output.post().unwrap());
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
        let machine = |axes: Rotary, centre: [f64; 3]| {
            let mut turning = Turning::rotary(axes);
            if let Turning::Rotary { centre: c, .. } = &mut turning {
                *c = centre;
            }
            let job = Job {
                turning,
                ..Job::default()
            };
            job_lean::machine(&job, 5000.0).unwrap()
        };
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
            let m = machine(axes, [0.0; 3]);
            let a = m.start(z).unwrap();
            let words: Vec<(char, f64)> = m.words(a).into_iter().flatten().collect();
            let up = m.turned(z, a);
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
        let a = machine(Rotary::A, [0.0; 3]);
        assert!(a.start(Vec3::new(1.0, 0.0, 0.0)).is_err());
        // the plate from below on an A axis: one zero, the work turned by the machine
        let mut job = job();
        job.output.controller = "linuxcnc".into();
        job.turning = Turning::rotary(Rotary::A);
        if let Turning::Rotary { centre, .. } = &mut job.turning {
            *centre = [40.0, 25.0, 10.0];
        }
        let input = input(vec![plate()], Vec::new());
        let plan = plan(&job, &input, &Limits::default()).unwrap();
        let programs = programs(&job, &plan, "plate").unwrap();
        let text = nurbix_mesh::post::write(&programs[0].1, &job.output.post().unwrap());
        assert!(text.contains("A180") || text.contains("A-180"), "{text}");
        assert!(!text.contains("G55"));
        // the zero is where the axes meet: the blank's top is 11 above it on both sides
        let deep = |s: &PlannedSetup| {
            let m = machine(Rotary::A, [40.0, 25.0, 10.0]);
            m.turned(s.side.o - m.centre, m.start(s.side.z).unwrap()).z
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
                looks: Default::default(),
                card: Default::default(),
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

    #[test]
    fn a_project_keeps_the_control_its_job_is_written_for() {
        use nurbix_mesh::control::Part;
        let mut c = Control::new("Köşe freze", Dialect::Haas);
        c.set(Part::Home, "G53 G0 Z0.");
        let mut out = Output::default();
        out.take(&Chosen::Own(c.clone()));
        let text = serde_json::to_string(&out).unwrap();
        let back: Output = serde_json::from_str(&text).unwrap();
        assert_eq!(back.chosen(), Chosen::Own(c));
        assert_eq!(back.controller, "haas");
        let post = back.post().unwrap();
        assert!(
            nurbix_mesh::post::write(&nurbix_mesh::control::sample(), &post).contains("G53 G0 Z0.")
        );
        // projects from before, and what a damaged one holds
        let old = text.replace("\"control\"", "\"other\"");
        let old: Output = serde_json::from_str(&old).unwrap();
        assert_eq!(old.chosen(), Chosen::Known(Dialect::Haas));
        out.control = Some("name = X\nlike = nothing".into());
        assert!(out.post().is_err());
        out.take(&Chosen::Known(Dialect::Grbl));
        assert!(
            out.control.is_none() && !serde_json::to_string(&out).unwrap().contains("\"control\"")
        );
    }
}
