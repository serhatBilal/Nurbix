//! A turning job: a part made on a lathe out of bar, in one or two clampings.
//!
//! The spindle's axis is found from the part's round faces. A setup sees the part from one of
//! its ends: Z counts from the finished face there and rises away from the chuck, X is a
//! diameter in the programs and a radius here. The operations of all setups are worked out one
//! after another on the material the ones before them left (see [`nurbix_mesh::turn`]), and
//! what each does is simulated: whether it cuts into the part, runs into material at rapid or
//! into the chuck, fits the hole it goes into and reaches as deep as it has to.

use crate::i18n::tf;
use crate::job::Output;
use crate::job_speeds::Cutting;
use crate::lathe_live::{self, stands, Asked, Cuts, Driven, LiveCuts, Stands, Way};
use crate::lathe_tools::{LatheKind, LatheTool};
use crate::model::{Body, BuiltCache, Geometry};
use crate::thread::Thread;
use crate::tooling::{num, ToolDef};
use nurbix_brep::{Part, Surface, TessParams, Xform};
use nurbix_mesh::carve::Carve;
use nurbix_mesh::post::Dialect;
use nurbix_mesh::turn::{self, Bar, Move, Outline, Report, Setting, Shape, Sim, Where};
use nurbix_mesh::turn_post::{self, Program};
use nurbix_mesh::TriMesh;
use nurbix_nurbs::Vec3;
use serde::{Deserialize, Serialize};
use std::sync::Arc;

/// The bar the part is turned out of.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Blank {
    /// 0: the next size bars come in.
    #[serde(default)]
    pub diameter: f64,
    /// A tube's hole.
    #[serde(default)]
    pub hole: f64,
    /// How much longer than the part it is, before its face and behind its back.
    pub front: f64,
    #[serde(default)]
    pub back: f64,
    /// Sawn to length: the part is not parted from it.
    #[serde(default)]
    pub sawn: bool,
}

impl Default for Blank {
    fn default() -> Self {
        Blank {
            diameter: 0.0,
            hole: 0.0,
            front: 1.0,
            back: 0.0,
            sawn: false,
        }
    }
}

/// What the machine can do.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Machine {
    /// The fastest the spindle turns with this work (rpm).
    pub most: f64,
    /// Rapid moves (mm/min) and how long the turret takes to change tools (s).
    pub rapid: f64,
    pub change: f64,
    /// The chuck's diameter over its jaws.
    pub chuck: f64,
    /// How near the tools come at rapid.
    pub clear: f64,
    /// Tools in the turret that turn by themselves, and the spindle as an axis (none: a plain
    /// lathe).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub driven: Option<Driven>,
}

impl Default for Machine {
    fn default() -> Self {
        Machine {
            most: 3000.0,
            rapid: 8000.0,
            change: 4.0,
            chuck: 160.0,
            clear: 1.0,
            driven: None,
        }
    }
}

/// A part to turn.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Job {
    /// The body (none: the only one there is).
    #[serde(default)]
    pub part: Option<u64>,
    /// The other end comes first.
    #[serde(default)]
    pub flip: bool,
    #[serde(default)]
    pub blank: Blank,
    #[serde(default)]
    pub machine: Machine,
    #[serde(default)]
    pub setups: Vec<Setup>,
    #[serde(default)]
    pub tools: Vec<LatheTool>,
    /// The driven ones: mills, drills and taps, numbered with the others.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub mills: Vec<ToolDef>,
    #[serde(default = "output", deserialize_with = "of_a_lathe")]
    pub output: Output,
    /// What is cut and the motor's power, which speeds follow from.
    #[serde(default, skip_serializing_if = "Cutting::none")]
    pub cutting: Cutting,
}

fn output() -> Output {
    Output {
        controller: Dialect::FanucLathe.key().into(),
        ..Output::default()
    }
}

/// An output read, its controller the lathe of that make: projects once said the make alone.
fn of_a_lathe<'de, D: serde::Deserializer<'de>>(from: D) -> Result<Output, D::Error> {
    let mut out = Output::deserialize(from)?;
    if let Some(d) = out.dialect().turning() {
        out.controller = d.key().into();
    }
    Ok(out)
}

impl Default for Job {
    fn default() -> Self {
        Job {
            part: None,
            flip: false,
            blank: Blank::default(),
            machine: Machine::default(),
            setups: Vec::new(),
            tools: Vec::new(),
            mills: Vec::new(),
            cutting: Cutting::default(),
            output: output(),
        }
    }
}

/// One clamping of the work.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Setup {
    pub name: String,
    /// Turned end for end: the part's back is in front.
    #[serde(default)]
    pub turned: bool,
    /// The work offset: 0 is `G54`, 5 is `G59`.
    #[serde(default)]
    pub offset: u32,
    /// Where the chuck's jaws begin, and how far back the outside is turned (`Z`, negative).
    pub held: f64,
    pub to: f64,
    #[serde(default)]
    pub ops: Vec<Op>,
}

/// What an operation does.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case", tag = "does")]
pub enum What {
    /// Across the front, `depth` at a time, `leave` left on it.
    Face {
        depth: f64,
        #[serde(default)]
        leave: f64,
    },
    /// Along the axis, `depth` at a time.
    Rough {
        #[serde(default)]
        inside: bool,
        depth: f64,
        leave: f64,
    },
    /// Once along the part.
    Finish {
        #[serde(default)]
        inside: bool,
        #[serde(default)]
        leave: f64,
    },
    /// What the other tools do not reach, plunged out by a blade.
    Groove {
        #[serde(default)]
        inside: bool,
        #[serde(default)]
        peck: f64,
        /// What is neither wider nor higher stays: the round a nose leaves in a corner.
        #[serde(default)]
        over: f64,
    },
    /// On the axis, down to `tip` (none: as deep as the part's hole lets it).
    Drill {
        #[serde(default)]
        tip: Option<f64>,
        #[serde(default)]
        peck: f64,
    },
    /// A thread from `from` back to `to`.
    Thread {
        #[serde(default)]
        inside: bool,
        major: f64,
        pitch: f64,
        from: f64,
        to: f64,
        /// 0: as many as usual for the pitch.
        #[serde(default)]
        passes: usize,
        #[serde(default)]
        spring: usize,
    },
    /// Cut off the bar, `leave` left on the part's back.
    PartOff {
        #[serde(default)]
        peck: f64,
        #[serde(default)]
        leave: f64,
    },
    /// Milled, drilled or tapped by a driven tool ([`crate::lathe_live`]).
    Driven { way: Way, mill: Box<crate::job::Op> },
}

/// The operations there are, with usual settings.
pub fn usual() -> Vec<What> {
    let mut out = vec![What::Face {
        depth: 1.5,
        leave: 0.0,
    }];
    for inside in [false, true] {
        out.push(What::Rough {
            inside,
            depth: if inside { 1.0 } else { 2.0 },
            leave: 0.3,
        });
        out.push(What::Finish { inside, leave: 0.0 });
        out.push(What::Groove {
            inside,
            peck: 0.0,
            over: 0.4,
        });
        out.push(What::Thread {
            inside,
            major: 20.0,
            pitch: 2.5,
            from: 0.0,
            to: -20.0,
            passes: 0,
            spring: 1,
        });
    }
    out.insert(
        1,
        What::Drill {
            tip: None,
            peck: 0.0,
        },
    );
    out.push(What::PartOff {
        peck: 0.0,
        leave: 0.0,
    });
    out
}

impl What {
    pub fn inside(&self) -> bool {
        match self {
            What::Rough { inside, .. }
            | What::Finish { inside, .. }
            | What::Groove { inside, .. }
            | What::Thread { inside, .. } => *inside,
            _ => false,
        }
    }

    fn side(&self) -> Where {
        match self.inside() {
            true => Where::Inside,
            false => Where::Outside,
        }
    }

    /// The kind of tool that does it (a driven one is none of them).
    pub fn takes(&self) -> Option<LatheKind> {
        Some(match self {
            What::Driven { .. } => return None,
            What::Face { .. } => LatheKind::Turning,
            What::Rough { inside, .. } | What::Finish { inside, .. } => match inside {
                true => LatheKind::Boring,
                false => LatheKind::Turning,
            },
            What::Groove { inside: true, .. } => LatheKind::InnerGroove,
            What::Groove { .. } => LatheKind::Groove,
            What::Drill { .. } => LatheKind::Drill,
            What::Thread { inside: true, .. } => LatheKind::InnerThread,
            What::Thread { .. } => LatheKind::Thread,
            What::PartOff { .. } => LatheKind::Parting,
        })
    }

    /// Its name (English; the interface says it through [`crate::i18n::tr`]).
    pub fn label(&self) -> &'static str {
        match self {
            What::Face { .. } => "Facing the end",
            What::Rough { inside: false, .. } => "Roughing outside",
            What::Rough { .. } => "Roughing the bore",
            What::Finish { inside: false, .. } => "Finishing outside",
            What::Finish { .. } => "Finishing the bore",
            What::Groove { inside: false, .. } => "Grooves outside",
            What::Groove { .. } => "Grooves in the bore",
            What::Drill { .. } => "Drilling on the axis",
            What::Thread { inside: false, .. } => "Thread outside",
            What::Thread { .. } => "Thread in the bore",
            What::PartOff { .. } => "Parting off",
            What::Driven { mill, .. } => mill.what.label(),
        }
    }
}

/// An operation with its tool.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Op {
    pub what: What,
    #[serde(default = "yes")]
    pub on: bool,
    /// Its tool's number.
    pub tool: u32,
    /// The cutting speed (m/min), the feed and the feed down into the material (mm a turn).
    pub speed: f64,
    pub feed: f64,
    pub plunge: f64,
    /// How far back it goes (none: the setup's place outside, all of the hole inside).
    #[serde(default)]
    pub to: Option<f64>,
}

fn yes() -> bool {
    true
}

impl Op {
    pub fn new(what: What, tool: &LatheTool) -> Op {
        Op {
            what,
            on: true,
            tool: tool.number,
            speed: tool.speed,
            feed: tool.feed,
            plunge: tool.plunge,
            to: None,
        }
    }

    pub fn title(&self) -> String {
        let more = match &self.what {
            What::Thread { major, pitch, .. } => format!(" M{}×{}", num(*major), num(*pitch)),
            What::Driven { way, .. } => format!(", {}", way.label()),
            _ => String::new(),
        };
        format!("{}{more}", self.what.label())
    }

    /// [`Op::title`] with its tool, in the interface's language.
    pub fn told(&self, job: &Job) -> String {
        let more = match &self.what {
            What::Thread { major, pitch, .. } => format!(" M{}×{}", num(*major), num(*pitch)),
            What::Driven { way, .. } => format!(", {}", crate::i18n::tr(way.label())),
            _ => String::new(),
        };
        let turning = job.tools.iter().find(|t| t.number == self.tool);
        let driven = job.mills.iter().find(|t| t.number == self.tool);
        let tool = (turning.map(LatheTool::told))
            .or_else(|| driven.map(ToolDef::told))
            .unwrap_or_else(|| format!("T{}", self.tool));
        format!("{}{more}, {tool}", crate::i18n::tr(self.what.label()))
    }
}

impl Job {
    /// The job without what its speeds were worked out from: no toolpath hangs on that.
    pub fn but_cutting(&self) -> Job {
        let mut job = self.clone();
        job.cutting = Cutting::default();
        job.tools.iter_mut().for_each(|t| t.carbide = false);
        job
    }

    /// The number `tool` has in the job, put into it if it is not there yet.
    pub fn with_tool(&mut self, tool: &LatheTool) -> u32 {
        let same = |t: &&LatheTool| {
            LatheTool {
                number: 0,
                ..(*t).clone()
            } == LatheTool {
                number: 0,
                ..tool.clone()
            }
        };
        if let Some(t) = self.tools.iter().find(same) {
            return t.number;
        }
        let free = |n: &u32| self.tools.iter().all(|t| t.number != *n);
        let number = std::iter::once(tool.number)
            .chain(1..)
            .find(free)
            .unwrap_or(tool.number);
        self.tools.push(LatheTool {
            number,
            ..tool.clone()
        });
        self.tools.sort_by_key(|t| t.number);
        number
    }

    pub fn drop_unused_tools(&mut self) {
        let used: Vec<u32> = (self.setups.iter().flat_map(|s| &s.ops))
            .map(|o| o.tool)
            .collect();
        self.tools.retain(|t| used.contains(&t.number));
        self.mills.retain(|t| used.contains(&t.number));
    }
}

/// A thread of the part, along its first front's Z.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AxisThread {
    pub inside: bool,
    pub major: f64,
    pub pitch: f64,
    pub from: f64,
    pub to: f64,
}

/// What a job reads of the project: the part as a lathe sees it, from both ends.
pub struct Input {
    pub id: u64,
    pub name: String,
    /// The part's front at `Z0`, and turned end for end.
    pub ends: [Arc<Outline>; 2],
    pub length: f64,
    /// The setup's axes in the world: where its zero is, X, Y and Z (away from the chuck).
    lies: [[Vec3; 4]; 2],
    pub threads: Vec<AxisThread>,
    /// The share of the part's surface that lies round the axis.
    pub round: f64,
    /// The part itself, for driven tools.
    pub shape: crate::job::Shape,
}

/// The straight line `s` goes round, if it goes round one.
fn axis_of(s: &Surface) -> Option<(Vec3, Vec3)> {
    let (o, z) = match s {
        Surface::Cylinder { frame, .. }
        | Surface::Cone { frame, .. }
        | Surface::Torus { frame, .. } => (frame.o, frame.z),
        Surface::Revolution { origin, axis, .. } => (*origin, *axis),
        _ => return None,
    };
    let l = z.length();
    (l > 0.0).then(|| (o, z / l))
}

/// Whether `s` goes round the axis (`o`, `z`), or lies square across it.
fn about(s: &Surface, o: Vec3, z: Vec3, tol: f64) -> bool {
    let off = |p: Vec3| {
        let d = p - o;
        (d - z * d.dot(z)).length()
    };
    match s {
        Surface::Plane(f) => f.z.cross(z).length() <= 1e-6 * f.z.length(),
        Surface::Sphere { frame, .. } => off(frame.o) <= tol,
        // (a thread's flanks)
        Surface::Screw { origin, axis, .. } => {
            axis.cross(z).length() <= 1e-6 * axis.length() && off(*origin) <= tol
        }
        s => axis_of(s).is_some_and(|(p, d)| d.cross(z).length() <= 1e-6 && off(p) <= tol),
    }
}

/// The axis most of the part's surface goes round: a point of it, its direction, and the share
/// of the surface that does.
fn axis(part: &Part, mesh: &TriMesh, face: &[u32]) -> Option<(Vec3, Vec3, f64)> {
    let size = mesh.bounds().map(|(lo, hi)| (hi - lo).length())?;
    let tol = 1e-5 * size;
    let mut area = vec![0.0; part.faces.len()];
    for (t, &f) in mesh.triangles.iter().zip(face) {
        let v = t.map(|k| mesh.vertices[k as usize]);
        if let Some(a) = area.get_mut(f as usize) {
            *a += 0.5 * (v[1] - v[0]).cross(v[2] - v[0]).length();
        }
    }
    let whole: f64 = area.iter().sum();
    let mut seen: Vec<(Vec3, Vec3)> = Vec::new();
    let mut best: Option<(Vec3, Vec3, f64)> = None;
    for f in &part.faces {
        let Some((o, z)) = axis_of(&f.surface) else {
            continue;
        };
        let near = |(p, d): &(Vec3, Vec3)| {
            let v = o - *p;
            d.cross(z).length() <= 1e-6 && (v - *d * v.dot(*d)).length() <= tol
        };
        if seen.iter().any(near) || seen.len() > 200 {
            continue;
        }
        seen.push((o, z));
        let on = (part.faces.iter().zip(&area)).filter(|(f, _)| about(&f.surface, o, z, tol));
        // (faces across an axis alone make no axis: what goes round it counts twice)
        let sum: f64 = on
            .map(|(f, a)| {
                if matches!(f.surface, Surface::Plane(_)) {
                    *a
                } else {
                    2.0 * a
                }
            })
            .sum();
        if best.is_none_or(|b| sum > b.2 * (1.0 + 1e-9)) {
            best = Some((o, z, sum));
        }
    }
    let (o, z, _) = best?;
    let on: f64 = (part.faces.iter().zip(&area))
        .filter(|(f, _)| about(&f.surface, o, z, tol))
        .map(|(_, a)| a)
        .sum();
    Some((o, z, on / whole.max(1e-12)))
}

/// The threads cut into `g`, placed as `g` is by `at`.
fn threads_of(g: &Geometry, at: &Xform, out: &mut Vec<Thread>) {
    match g {
        Geometry::Boolean { a, b, .. } => {
            threads_of(&a.geom, &a.xf.then(at), out);
            let at = b.xf.then(at);
            match &b.geom {
                Geometry::Thread(t) => {
                    let vec = |a: [f64; 3]| Vec3::new(a[0], a[1], a[2]);
                    let (p, d) = (at.point(vec(t.start)), at.dir(vec(t.dir)));
                    out.push(Thread {
                        start: [p.x, p.y, p.z],
                        dir: [d.x, d.y, d.z],
                        ..t.clone()
                    });
                }
                other => threads_of(other, &at, out),
            }
        }
        Geometry::Fillet { base, .. }
        | Geometry::FilletCorner { base, .. }
        | Geometry::Shell { base, .. }
        | Geometry::FaceEdit { base, .. }
        | Geometry::Pattern { base, .. } => threads_of(&base.geom, &base.xf.then(at), out),
        _ => {}
    }
}

impl Input {
    pub fn of(job: &Job, bodies: &[Body], cache: &BuiltCache) -> Result<Input, String> {
        let there = |b: &&Body| {
            cache
                .get(b.id)
                .is_some_and(|c| !c.mesh.triangles.is_empty())
        };
        let body = match job.part {
            Some(id) => {
                (bodies.iter().find(|b| b.id == id)).ok_or("the body of the turning job is gone")?
            }
            None => {
                let mut all = bodies.iter().filter(|b| b.visible).filter(there);
                let one = all.next().ok_or("there is no part to turn")?;
                if all.next().is_some() {
                    return Err("several bodies are visible: select the one to turn".into());
                }
                one
            }
        };
        let part = (cache.get(body.id).and_then(|c| c.part.clone()))
            .ok_or("only a solid with exact faces can be turned (Mesh to solid makes one)")?;
        let mut threads = Vec::new();
        threads_of(&body.geom, &Xform::IDENTITY, &mut threads);
        let mut input = Input::from_part(&part, &body.world_xform(), &threads)?;
        (input.id, input.name, input.shape.id) = (body.id, body.name.clone(), body.id);
        Ok(input)
    }

    /// The part placed in the world by `at`; `threads` lie as the part does.
    pub fn from_part(part: &Part, at: &Xform, threads: &[Thread]) -> Result<Input, String> {
        let shown = TessParams::for_part(part);
        // (finer than it is shown: the tool follows it)
        let fine = TessParams {
            deflection: shown.deflection.min(0.003),
            max_angle: shown.max_angle.min(0.1),
            ..shown
        };
        let (mesh, face, _) = nurbix_brep::tessellate_part_tagged(part, &fine);
        let (o, z, round) =
            axis(part, &mesh, &face).ok_or("the part has no round faces to turn")?;
        let (o, z) = (at.point(o), at.dir(z));
        let z = z / z.length();
        // the way most of it points in: right, back or up
        let big =
            [z.x, z.y, z.z].into_iter().fold(
                0.0,
                |a: f64, b| if b.abs() > a.abs() + 1e-9 { b } else { a },
            );
        let z = if big < 0.0 { z * -1.0 } else { z };
        // X up, or to the front where the axis stands
        let up = if z.z.abs() < 0.9 {
            Vec3::new(0.0, 0.0, 1.0)
        } else {
            Vec3::new(0.0, -1.0, 0.0)
        };
        let x = (up - z * z.dot(up)) / (up - z * z.dot(up)).length();
        let y = z.cross(x);
        let seen = |v: Vec3| {
            let d = v - o;
            Vec3::new(d.dot(x), d.dot(y), d.dot(z))
        };
        let shape = crate::job::Shape {
            id: 0,
            part: Some(Arc::new(part.clone())),
            mesh: Arc::new(mesh.clone()),
            tri_face: face.clone(),
            at: *at,
        };
        let mut lying = TriMesh {
            vertices: mesh.vertices.iter().map(|v| seen(at.point(*v))).collect(),
            normals: (mesh.normals.iter())
                .map(|n| {
                    let n = at.dir(*n);
                    Vec3::new(n.dot(x), n.dot(y), n.dot(z))
                })
                .collect(),
            triangles: mesh.triangles,
        };
        let (lo, hi) = lying.bounds().ok_or("nothing to machine")?;
        for v in &mut lying.vertices {
            v.z -= hi.z;
        }
        let first = turn::outline(&lying, &face)?;
        let thin = first.bore.iter().any(|s| {
            let mid = 0.5 * (s.z[0] + s.z[1]);
            first.over(mid, mid) - 0.5 * (s.r[0] + s.r[1]) < 1e-6
        });
        if thin {
            return Err("only a closed solid can be turned, not a surface".into());
        }
        // turned about its X: the other end in front
        for v in &mut lying.vertices {
            *v = Vec3::new(v.x, -v.y, -v.z - (hi.z - lo.z));
        }
        for n in &mut lying.normals {
            *n = Vec3::new(n.x, -n.y, -n.z);
        }
        let second = turn::outline(&lying, &face)?;
        let length = hi.z - lo.z;
        let front = o + z * hi.z;
        let vec = |a: [f64; 3]| Vec3::new(a[0], a[1], a[2]);
        let threads = (threads.iter())
            .filter_map(|t| {
                let (s, d) = (seen(at.point(vec(t.start))), at.dir(vec(t.dir)).dot(z));
                let on = s.x.hypot(s.y) < 1e-3 && d.abs() > 1.0 - 1e-6;
                let (a, b) = (s.z - hi.z, s.z - hi.z + d.signum() * t.length.min(t.height));
                on.then(|| AxisThread {
                    inside: !t.external,
                    major: t.major,
                    pitch: t.pitch,
                    from: a.max(b),
                    to: a.min(b),
                })
            })
            .collect();
        Ok(Input {
            id: 0,
            name: String::new(),
            ends: [Arc::new(first), Arc::new(second)],
            length,
            lies: [
                [front, x, y, z],
                [front - z * length, x, y * -1.0, z * -1.0],
            ],
            threads,
            round,
            shape,
        })
    }

    /// How a clamping of the job lies in the world: its zero, X, Y and Z.
    pub fn lie(&self, job: &Job, turned: bool) -> [Vec3; 4] {
        self.lies[self.way(job, turned)]
    }

    /// Which way round the part is in a setup of the job: 0 as found, 1 the other way.
    fn way(&self, job: &Job, turned: bool) -> usize {
        usize::from(job.flip != turned)
    }

    /// The part's threads as a setup sees them.
    fn threads(&self, way: usize) -> Vec<AxisThread> {
        let mut t = self.threads.clone();
        if way == 1 {
            for t in &mut t {
                (t.from, t.to) = (-self.length - t.to, -self.length - t.from);
            }
        }
        t
    }
}

/// A job worked out.
pub struct Planned {
    pub setups: Vec<PlannedSetup>,
    /// The time of all, tool changes included.
    pub seconds: f64,
}

pub struct PlannedSetup {
    /// Which setup of the job.
    pub index: usize,
    pub part: Arc<Outline>,
    /// The setup's zero, X, Y and Z in the world.
    pub lie: [Vec3; 4],
    /// The side of its X the front of the world is on: 1 is +Y, -1 is -Y.
    pub front: f64,
    pub start: Arc<Bar>,
    pub ops: Vec<PlannedOp>,
    /// How the material stands against the part at the end.
    pub left: Report,
    /// What to look at in how the work is held.
    pub notes: Vec<String>,
    /// The material at the start from every side, where driven tools cut of it before.
    pub began: Option<Arc<Carve>>,
    /// How thick what stands on the part at the end is at the most, and where (Z, the diameter,
    /// the angle), once driven tools cut something of it.
    pub over: Option<(f64, [f64; 3])>,
}

pub struct PlannedOp {
    pub index: usize,
    pub made: Result<Made, String>,
}

/// An operation worked out.
pub struct Made {
    /// Beginning with the spindle's speed.
    pub moves: Vec<Move>,
    pub shape: Shape,
    pub side: Where,
    pub report: Report,
    pub after: Arc<Bar>,
    pub seconds: f64,
    /// What is wrong with it.
    pub troubles: Vec<String>,
    /// What a driven tool does in it.
    pub driven: Option<LiveCuts>,
    /// The material before and after it, where driven tools cut something already.
    pub stands: Option<Stands>,
}

impl PlannedSetup {
    /// The material after the first `n` operations worked out.
    pub fn after(&self, n: usize) -> &Arc<Bar> {
        (self.ops[..n.min(self.ops.len())].iter().rev())
            .find_map(|o| o.made.as_ref().ok().map(|m| &m.after))
            .unwrap_or(&self.start)
    }

    /// How thick what stands on the part at the end is at the most, and where: along Z, across
    /// (a diameter) and, if it does not go round, the angle.
    pub fn most_left(&self) -> (f64, f64, f64, Option<f64>) {
        let [z, r] = self.left.thickest_at;
        match self.over {
            Some((thick, [z, x, c])) if thick > self.left.thickest => (thick, z, x, Some(c)),
            _ => (self.left.thickest, z, 2.0 * r, None),
        }
    }

    /// The same as it is from every side, where driven tools cut of it.
    pub fn stands(&self, n: usize) -> Option<&Arc<Carve>> {
        let done = &self.ops[..n.min(self.ops.len())];
        match done.iter().rev().find_map(|o| o.made.as_ref().ok()) {
            Some(m) => m.stands.as_ref().map(|s| &s.1),
            None => self.began.as_ref(),
        }
    }
}

/// Whether an operation failed only for having nothing to do.
pub fn idle(why: &str) -> bool {
    why.starts_with("nothing")
}

/// The sizes round bars commonly come in (mm).
const BARS: [f64; 44] = [
    6.0, 8.0, 10.0, 12.0, 14.0, 15.0, 16.0, 18.0, 20.0, 22.0, 25.0, 28.0, 30.0, 32.0, 35.0, 38.0,
    40.0, 42.0, 45.0, 48.0, 50.0, 52.0, 55.0, 60.0, 65.0, 70.0, 75.0, 80.0, 85.0, 90.0, 95.0,
    100.0, 105.0, 110.0, 115.0, 120.0, 125.0, 130.0, 140.0, 150.0, 160.0, 170.0, 180.0, 200.0,
];

/// The bar a part of diameter `d` is turned from.
pub fn bar_for(d: f64) -> f64 {
    let least = d + 0.8;
    (BARS.into_iter().find(|b| *b >= least)).unwrap_or_else(|| ((least / 10.0).ceil()) * 10.0)
}

impl Blank {
    pub fn across(&self, input: &Input) -> f64 {
        match self.diameter > 0.0 {
            true => self.diameter,
            false => bar_for(2.0 * input.ends[0].radius()),
        }
    }

    fn bar(&self, input: &Input) -> Bar {
        Bar::new(
            -input.length - self.back.max(0.0),
            self.front.max(0.0),
            0.5 * self.across(input),
            0.5 * self.hole.max(0.0),
        )
    }
}

/// The job worked out: every operation on what the ones before it left.
pub fn plan(job: &Job, input: &Input) -> Result<Planned, String> {
    if job.blank.across(input) + 1e-6 < 2.0 * input.ends[0].radius() {
        return Err(tf!(
            "the bar is {} mm thick, the part {} mm",
            num(job.blank.across(input)),
            num(2.0 * input.ends[0].radius())
        ));
    }
    let mut bar = Arc::new(job.blank.bar(input));
    let mut way = input.way(job, false);
    let mut setups = Vec::new();
    let mut seconds = 0.0;
    let mut last_tool = None;
    let mut cuts = Cuts::default();
    for (index, setup) in job.setups.iter().enumerate() {
        let now = input.way(job, setup.turned);
        if now != way {
            bar = Arc::new(bar.turned().moved(-input.length));
            way = now;
        }
        let part = input.ends[way].clone();
        let start = bar.clone();
        let lie = input.lies[way];
        let before = !cuts.is_empty();
        let mut stood = before.then(|| Arc::new(stands(&bar, &lie, &cuts)));
        let began = stood.clone();
        let mut ops = Vec::new();
        for (k, op) in setup.ops.iter().enumerate().filter(|(_, o)| o.on) {
            nurbix_nurbs::work::checkpoint();
            let mut made = match &op.what {
                What::Driven { way, mill } => {
                    let asked = Asked {
                        job,
                        setup,
                        op,
                        input,
                        part: &part,
                        lie,
                        bar: &bar,
                        cuts: &cuts,
                    };
                    lathe_live::make(&asked, way, mill).map(|(m, now)| {
                        cuts = now;
                        m
                    })
                }
                _ => make(job, setup, op, &part, &bar),
            };
            if let Ok(m) = &mut made {
                // (what driven tools cut is not round: from there on it is known from every side)
                if !cuts.is_empty() {
                    let was = (stood.take()).unwrap_or_else(|| Arc::new(stands(&bar, &lie, &[])));
                    let now = match &m.stands {
                        Some(s) => s.1.clone(),
                        None => Arc::new(stands(&m.after, &lie, &cuts)),
                    };
                    m.stands = Some((was, now.clone()));
                    stood = Some(now);
                }
                bar = m.after.clone();
                seconds += m.seconds;
                if last_tool != Some(op.tool) {
                    seconds += job.machine.change;
                    last_tool = Some(op.tool);
                }
            }
            ops.push(PlannedOp { index: k, made });
        }
        let left = Sim::new((*bar).clone(), &part, None).report(-input.length);
        let mut notes = held(setup, &start);
        let drives = setup
            .ops
            .iter()
            .any(|o| o.on && matches!(o.what, What::Driven { .. }));
        if before && drives {
            notes.push(tr_owned(
                "C0 has to lie as it did before: set the spindle's zero by something milled in the setup before",
            ));
        }
        setups.push(PlannedSetup {
            index,
            notes,
            began,
            over: stood.map(|s| lathe_live::left(&s, &lie, input, &input.threads(way))),
            part,
            lie,
            front: [1.0, -1.0][way],
            start,
            ops,
            left,
        });
    }
    Ok(Planned { setups, seconds })
}

/// Whether the chuck holds the work well enough.
fn held(setup: &Setup, bar: &Bar) -> Vec<String> {
    let mut out = Vec::new();
    // (past the round a nose leaves in a corner: jaws have their edges broken)
    let jaws = setup.held - 1.0;
    let r = bar.highest(Where::Outside, bar.lo, jaws).max(0.0);
    // (the jaws touch the thickest there is behind them)
    let touched = (bar.slices(bar.lo, jaws)).filter(|&k| bar.stands(k) && bar.outer[k] > r - 0.05);
    let grip = touched.count() as f64 * bar.step;
    if grip < (0.5 * r).clamp(4.0, 15.0) {
        out.push(tf!(
            "the chuck holds only {} mm of the work",
            num((grip.max(0.0) * 10.0).round() / 10.0)
        ));
    }
    let thick = 2.0 * r;
    let sticks = -setup.held;
    if thick > 0.0 && sticks > 4.0 * thick {
        out.push(tf!(
            "the work sticks out {} times its thickness: support its end with a centre",
            num((sticks / thick * 10.0).round() / 10.0)
        ));
    }
    out
}

/// One operation worked out and simulated.
fn make(job: &Job, setup: &Setup, op: &Op, part: &Outline, bar: &Bar) -> Result<Made, String> {
    let tool = (job.tools.iter().find(|t| t.number == op.tool))
        .ok_or_else(|| tf!("there is no tool T{}", op.tool))?;
    if op.what.takes() != Some(tool.kind) {
        return Err(tf!("{} is no tool for this", tool.told()));
    }
    let shape = tool.shape();
    let side = op.what.side();
    let [back, _] = part.length();
    let inner_end = match part.through {
        true => back - 1.0,
        false => part.bore.first().map_or(back, |s| s.z[0]),
    };
    let set = Setting {
        clear: job.machine.clear.clamp(0.1, 20.0),
        back: op.to.unwrap_or(match side {
            Where::Outside => setup.to,
            Where::Inside => inner_end,
        }),
        inner: if tool.kind == LatheKind::Boring {
            (tool.least - room(bar, op.to.unwrap_or(inner_end))).max(0.0)
        } else {
            0.0
        },
        feed: op.feed,
        plunge: op.plunge,
    };
    if !(op.speed > 0.0 && op.feed > 0.0 && op.plunge > 0.0) {
        return Err("the speed and the feeds must be positive".into());
    }
    let most = job.machine.most.max(10.0);
    // turns a minute at a diameter
    let turns = |d: f64| (1000.0 * op.speed / (std::f64::consts::PI * d.max(0.1))).min(most);
    let mut speed = Move::Speed {
        surface: Some(op.speed),
        turns: 0.0,
        most,
    };
    let mut troubles = Vec::new();
    let moves = match &op.what {
        What::Face { depth, leave } => turn::face(bar, &shape, leave.max(0.0), *depth, &set)?,
        What::Rough { depth, leave, .. } => {
            turn::rough(part, bar, (side, &shape), (*depth, *leave), &set)?
        }
        What::Finish { leave, .. } => turn::finish(part, bar, (side, &shape), *leave, &set)?,
        What::Groove { peck, over, .. } => {
            turn::groove(part, bar, (side, &shape), (*peck, *over), &set)?
        }
        What::Drill { tip, peck } => {
            let fits = || {
                part.tip(tool.diameter, tool.drill_point())
                    .ok_or("the drill is wider than the part's hole")
            };
            let tip = tip.map_or_else(fits, Ok)?;
            if bar.hole(tip.max(bar.lo), bar.front()) >= 0.5 * tool.diameter - 1e-6 {
                return Err("nothing to drill".into());
            }
            speed = Move::Speed {
                surface: None,
                turns: turns(tool.diameter),
                most,
            };
            turn::drill(bar, &shape, tip, *peck, &set)?
        }
        What::Thread {
            major,
            pitch,
            from,
            to,
            passes,
            spring,
            ..
        } => {
            let passes = match *passes {
                0 => turn::Thread::usual(*pitch),
                n => n,
            };
            let t = turn::Thread {
                side,
                major: *major,
                pitch: *pitch,
                from: *from,
                to: *to,
                passes,
                spring: *spring,
            };
            // (the carriage has to keep up with the spindle)
            let rpm = turns(*major).min(0.5 * job.machine.rapid / pitch.max(1e-3));
            speed = Move::Speed {
                surface: None,
                turns: rpm,
                most,
            };
            let moves = turn::thread(bar, &t, &set)?;
            // what stands higher than the thread where the tool goes in and out
            let room = 0.75 * pitch;
            let (a, b) = (to - room, from + 3.0 * pitch);
            let over = match side {
                Where::Outside => part.over(a, b) > 0.5 * major + 0.05,
                Where::Inside => {
                    let blind = !part.through && a < inner_end;
                    blind || part.within(a, b) < 0.5 * major - t.depth() - 0.05
                }
            };
            if over {
                troubles.push(tf!(
                    "the thread ends at a shoulder: the tool needs {} mm to run out",
                    num((room * 100.0).round() / 100.0)
                ));
            }
            let crest = bar.highest(side, *to, *from);
            let should = match side {
                Where::Outside => 0.5 * major,
                Where::Inside => -(0.5 * major - t.depth()),
            };
            if crest > should + 0.25 * pitch {
                troubles.push(tr_owned(
                    "the work is not turned to the thread's diameter yet",
                ));
            }
            moves
        }
        What::PartOff { peck, leave } => {
            turn::part_off(bar, &shape, back - leave.max(0.0), *peck, &set)?
        }
        What::Driven { .. } => return Err("a driven tool is no turning tool".into()),
    };
    let mut sim = Sim::new(
        bar.clone(),
        part,
        Some([setup.held, 0.5 * job.machine.chuck]),
    );
    sim.run(&moves, &shape, side);
    let report = sim.report(back);
    troubles.extend(wrong(&report));
    troubles.extend(reach(tool, side, bar, &sim.bar, &moves));
    let mut all = vec![speed];
    all.extend(moves);
    let after = match op.what {
        What::PartOff { leave, .. } => sim.bar.parted(back - leave.max(0.0)),
        _ => sim.bar,
    };
    Ok(Made {
        seconds: turn::time(&all, job.machine.rapid),
        moves: all,
        shape,
        side,
        report,
        after: Arc::new(after),
        troubles,
        driven: None,
        stands: None,
    })
}

/// How wide a hole is that a tool goes into down to `z`, as a radius: where a drill's point
/// left it narrower at its end does not count.
fn room(bar: &Bar, z: f64) -> f64 {
    let front = bar.front();
    let mouth = bar.hole(front - 1.0, front);
    if !mouth.is_finite() {
        return 0.0;
    }
    let r = bar.hole((z + 0.7 * mouth).min(front - 0.5), front);
    if r.is_finite() {
        r
    } else {
        0.0
    }
}

fn tr_owned(s: &'static str) -> String {
    crate::i18n::tr(s).to_string()
}

/// A place as the lathe's display shows it.
fn at([z, r]: [f64; 2]) -> String {
    format!("X{} Z{}", num(2.0 * r), num(z))
}

fn wrong(r: &Report) -> Vec<String> {
    let mut out = Vec::new();
    if r.gouge > 0.03 {
        out.push(tf!(
            "cuts {:.2} mm into the part at {}",
            r.gouge,
            at(r.gouge_at)
        ));
    }
    if r.rapid_hits > 0 {
        out.push(tf!("a rapid move runs into material at {}", at(r.rapid_at)));
    }
    if r.chuck_hits > 0 {
        out.push(tf!("the tool runs into the chuck at {}", at(r.chuck_at)));
    }
    out
}

/// Whether the tool gets where it has to: into the hole, and deep enough.
fn reach(tool: &LatheTool, side: Where, before: &Bar, after: &Bar, moves: &[Move]) -> Vec<String> {
    let mut out = Vec::new();
    let cuts = |m: &Move| match m {
        Move::Cut { z, .. } | Move::Arc { z, .. } | Move::Thread { z, .. } => Some(*z),
        _ => None,
    };
    let deepest = moves.iter().filter_map(cuts).fold(f64::INFINITY, f64::min);
    if !deepest.is_finite() {
        return out;
    }
    let deep = before.front() - deepest;
    let inside = side == Where::Inside || tool.kind == LatheKind::Drill;
    if inside && tool.reach > 0.0 && deep > tool.reach + 1e-6 {
        out.push(tf!(
            "goes {} mm into the work, the tool reaches {} mm",
            num((deep * 10.0).ceil() / 10.0),
            num(tool.reach)
        ));
    }
    if side == Where::Inside && tool.least > 0.0 {
        let hole = 2.0 * room(before, deepest);
        if hole + 1e-6 < tool.least {
            out.push(tf!(
                "the tool needs a hole of {} mm to go in, there is one of {} mm",
                num(tool.least),
                num((hole * 100.0).round() / 100.0)
            ));
        }
    }
    if matches!(
        tool.kind,
        LatheKind::Groove | LatheKind::InnerGroove | LatheKind::Parting
    ) && tool.depth > 0.0
    {
        // how deep the blade stands in its groove: against what is beside it
        let most = (0..before.outer.len())
            .filter(|&k| before.stands(k))
            .map(|k| match side {
                Where::Outside => before.outer[k] - after.outer[k].max(0.0).min(before.outer[k]),
                Where::Inside => after.inner[k].min(before.outer[k]) - before.inner[k],
            })
            .fold(0.0, f64::max);
        if most > tool.depth + 1e-6 {
            out.push(tf!(
                "cuts {} mm deep, the blade reaches {} mm",
                num((most * 10.0).ceil() / 10.0),
                num(tool.depth)
            ));
        }
    }
    out
}

/// What the job lacks filled in with tools of the library: the bar, one or two setups, their
/// operations. The job with what cut nothing left out, and how it works out.
pub fn suggest(
    job: &Job,
    input: &Input,
    library: &[LatheTool],
    mills: &[ToolDef],
) -> Result<(Job, Planned), String> {
    let mut now = job.clone();
    now.setups.clear();
    now.tools.clear();
    now.mills.clear();
    let tol = 1e-3;
    let most = input.ends[0].radius();
    // from an end, how far back the outside can be turned: over the widest there is
    let split = |way: usize| -> f64 {
        let wide = input.ends[way]
            .outer
            .iter()
            .find(|s| s.r[0].max(s.r[1]) > most - tol);
        wide.map_or(-input.length, |s| {
            if s.r[0] > most - tol {
                s.z[0]
            } else {
                s.z[1]
            }
        })
    };
    // whether anything has to be done from the other end
    let needs = |way: usize| {
        let o = &input.ends[way];
        let widens = o.through && o.bore.first().is_some_and(|s| s.r[0] > o.narrowest() + tol);
        split(way) > -input.length + tol || !o.rear.is_empty() || widens
    };
    now.flip = match (needs(0), needs(1)) {
        (true, false) => true,
        (false, true) => false,
        // more of it in the first setup: the second one holds it there
        _ => split(1) < split(0) - tol,
    };
    let first = usize::from(now.flip);
    let blade = library.iter().find(|t| t.kind == LatheKind::Parting);
    let width = blade.map_or(3.0, |t| t.width);
    let whole = blade.is_none_or(|t| {
        t.depth <= 0.0 || t.depth >= 0.5 * now.blank.across(input) - input.ends[0].narrowest()
    });
    now.blank.sawn |= !whole;
    let two = needs(first) || now.blank.sawn;
    now.blank.diameter = now.blank.across(input);
    now.blank.front = now.blank.front.max(0.5);
    if now.machine.chuck < now.blank.diameter + 20.0 {
        now.machine.chuck = ((now.blank.diameter + 60.0) / 50.0).ceil() * 50.0;
    }
    let leave = if two { 0.5 } else { 0.0 };
    let clear = now.machine.clear;
    if now.blank.sawn {
        now.blank.back = now.blank.back.max(1.0);
    } else {
        // room to part it off, and to hold the bar
        let grip = (0.8 * now.blank.diameter).clamp(15.0, 50.0);
        now.blank.back = now
            .blank
            .back
            .max((leave + width + 3.0 * clear + grip).ceil());
    }
    // (a sawn piece is held by its own end: the outside there comes from the other side)
    let kept = (0.4 * now.blank.diameter).clamp(6.0, 25.0) + 1.0 + 3.0 * clear;
    let cut = match now.blank.sawn {
        true => (split(first).max(kept - input.length - now.blank.back)).min(-0.4 * input.length),
        false => split(first),
    };
    let names = [tr_owned("Front"), tr_owned("Back")];
    let [a, b] = names;
    let mut one = Setup {
        name: a,
        turned: false,
        offset: 0,
        held: -input.length - leave - width - 3.0 * clear,
        to: match cut > -input.length + tol {
            true => cut - 0.5,
            false => -input.length - leave - 0.5,
        },
        ops: Vec::new(),
    };
    if now.blank.sawn {
        one.to = cut - 0.5;
        one.held = (one.to - 3.0 * clear + 0.5).max(-input.length - now.blank.back + 0.5);
    }
    operations(&mut now, input, library, first, &mut one, cut);
    if !now.blank.sawn {
        if let Some(t) = blade {
            let number = now.with_tool(t);
            let mut op = Op::new(What::PartOff { peck: 0.0, leave }, t);
            op.tool = number;
            one.ops.push(op);
        }
    }
    now.setups.push(one);
    if two {
        // its outside from the other end up to the widest, seen from there
        let wall = -input.length - cut;
        let to = (wall - 0.5).min(-0.5);
        let mut other = Setup {
            name: b,
            turned: true,
            offset: 1,
            held: hold(&input.ends[1 - first], to - 3.0 * clear),
            to,
            ops: Vec::new(),
        };
        other.to = other.to.max(other.held + 2.0 * clear);
        operations(
            &mut now,
            input,
            library,
            1 - first,
            &mut other,
            wall.min(0.0),
        );
        now.setups.push(other);
    }
    if now.setups.iter().all(|s| s.ops.is_empty()) {
        return Err("the library has no lathe tools for this part".into());
    }
    // (where the material is known they run by it, not by the library)
    crate::lathe_speeds::set_all(&mut now);
    let mut done = lathe_live::Done::default();
    for k in 0..now.setups.len() {
        lathe_live::suggest(&mut now, k, input, mills, &mut done);
    }
    let mut planned = plan(&now, input)?;
    // what turned out to do nothing goes
    for s in planned.setups.iter_mut() {
        let setup = &mut now.setups[s.index];
        let what: Vec<Op> = setup.ops.clone();
        let idle = |p: &PlannedOp| {
            matches!(&p.made, Err(e) if idle(e)) || lathe_live::in_vain(&what[p.index], &p.made)
        };
        let out: Vec<usize> = s.ops.iter().filter(|p| idle(p)).map(|p| p.index).collect();
        for k in out.iter().rev() {
            setup.ops.remove(*k);
        }
        s.ops.retain(|p| !idle(p));
        for (k, p) in s.ops.iter_mut().enumerate() {
            p.index = k;
        }
    }
    let empty: Vec<usize> = (0..now.setups.len())
        .filter(|&k| now.setups[k].ops.is_empty())
        .collect();
    for k in empty.into_iter().rev() {
        now.setups.remove(k);
        planned.setups.remove(k);
    }
    for (k, s) in planned.setups.iter_mut().enumerate() {
        s.index = k;
    }
    now.drop_unused_tools();
    Ok((now, planned))
}

/// Where the chuck holds a part turned already best, its jaws no farther out than `most`: at the
/// first place where they touch enough of it, else where they touch the most.
fn hold(part: &Outline, most: f64) -> f64 {
    let back = part.length()[0];
    let grip = |z: f64| {
        let r = part.over(back, z);
        let on = part.outer.iter().filter(|s| s.r[0].min(s.r[1]) > r - 0.05);
        let l: f64 = on.map(|s| (s.z[1].min(z) - s.z[0]).max(0.0)).sum();
        (l, r)
    };
    let least = back - (0.5 * back).max(-8.0);
    let mut at: Vec<f64> = vec![most.max(least)];
    at.extend((part.outer.iter().rev().map(|s| s.z[1])).filter(|z| *z < most && *z > least));
    // (a hair behind a shoulder: against it)
    let good = |z: &&f64| {
        let (l, r) = grip(**z - 1e-6);
        l >= (0.8 * r).clamp(6.0, 25.0)
    };
    let best = || {
        at.iter()
            .max_by(|a, b| grip(**a - 1e-6).0.total_cmp(&grip(**b - 1e-6).0))
    };
    let at = at.iter().find(good).or_else(best).copied().unwrap_or(most);
    (2.0 * at).floor() / 2.0
}

/// The operations of one setup, the part's end `way` in front, the outside its own as far as
/// `cut`.
fn operations(
    job: &mut Job,
    input: &Input,
    library: &[LatheTool],
    way: usize,
    setup: &mut Setup,
    cut: f64,
) {
    let part = input.ends[way].clone();
    let mut ops: Vec<Op> = Vec::new();
    let mut put = |job: &mut Job, tool: &LatheTool, what: What, to: Option<f64>| {
        let number = job.with_tool(tool);
        let mut op = Op::new(what, tool);
        (op.tool, op.to) = (number, to);
        ops.push(op);
    };
    let kind = |k: LatheKind| library.iter().filter(move |t| t.kind == k);
    let by = |a: &&LatheTool, b: &&LatheTool| a.nose.total_cmp(&b.nose);
    // the strongest point roughs, the finest finishes
    let strong = kind(LatheKind::Turning).max_by(|a, b| a.point.total_cmp(&b.point).then(by(a, b)));
    let fine = kind(LatheKind::Turning).min_by(|a, b| a.point.total_cmp(&b.point).then(by(a, b)));
    if let Some(t) = strong {
        put(
            job,
            t,
            What::Face {
                depth: t.cut.max(0.2),
                leave: 0.0,
            },
            None,
        );
    }
    // the hole: the widest drill that goes in, a bar that fits in what it leaves
    let narrow = (2e6 * part.drilled()).round() / 1e6;
    let mut hole = job.blank.hole;
    if narrow > 0.0 {
        let fits = |t: &&LatheTool| {
            t.diameter < narrow + 1e-3 && part.tip(t.diameter, t.drill_point()).is_some()
        };
        // (one a hair thinner than the hole leaves nothing a boring bar could take)
        let leaves = |t: &&LatheTool| t.diameter > narrow - 1e-3 || t.diameter < narrow - 0.6;
        let drill = kind(LatheKind::Drill)
            .filter(fits)
            .filter(leaves)
            .filter(|t| t.diameter > hole)
            .max_by(|a, b| a.diameter.total_cmp(&b.diameter));
        // a hole no boring bar gets into needs a drill of its own size
        let bored = |d: f64| kind(LatheKind::Boring).any(|t| t.least <= d + 1e-6);
        let have = drill.map_or(hole, |t| t.diameter);
        let own = LatheTool {
            number: 1 + library.iter().map(|t| t.number).max().unwrap_or(0),
            name: tr_owned("not in the library"),
            kind: LatheKind::Drill,
            diameter: narrow,
            speed: 25.0,
            feed: (0.012 * narrow).min(0.3),
            plunge: (0.012 * narrow).min(0.3),
            ..LatheTool::default()
        };
        let lacks = narrow >= 1.0 && have < narrow - 1e-3 && !bored(have) && fits(&&own);
        let drill = if lacks { Some(&own) } else { drill };
        if let Some(t) = drill {
            let peck = if input.length > 3.0 * t.diameter {
                t.diameter
            } else {
                0.0
            };
            put(job, t, What::Drill { tip: None, peck }, None);
            hole = hole.max(t.diameter);
        }
    }
    if let Some(t) = strong {
        put(
            job,
            t,
            What::Rough {
                inside: false,
                depth: t.cut.max(0.2),
                leave: 0.3,
            },
            None,
        );
    }
    // inside: only as far as this end shows more of the hole than the other
    let widens = part.through
        && part
            .bore
            .first()
            .is_some_and(|s| s.r[0] > 0.5 * narrow + 1e-3);
    let least = |s: &&turn::Slab| s.r[0].min(s.r[1]) < 0.5 * narrow + 1e-3;
    let to = match (setup.turned, widens) {
        // (from the second end: down to where the narrowest begins)
        (true, _) if part.through => (part.bore.iter().rev().find(least)).map(|s| s.z[1] - 0.5),
        (false, true) => (part.bore.iter().find(least)).map(|s| s.z[0] - 0.5),
        _ => None,
    };
    let bores = |t: &&LatheTool| t.least <= hole + 1e-6;
    let bar = kind(LatheKind::Boring)
        .filter(bores)
        .max_by(|a, b| a.least.total_cmp(&b.least));
    if let (Some(t), true) = (bar, narrow > 0.0) {
        let what = What::Rough {
            inside: true,
            depth: t.cut.max(0.1),
            leave: 0.2,
        };
        put(job, t, what, to);
    }
    if let Some(t) = fine {
        put(
            job,
            t,
            What::Finish {
                inside: false,
                leave: 0.0,
            },
            None,
        );
    }
    if let (Some(t), true) = (bar, narrow > 0.0) {
        let what = What::Finish {
            inside: true,
            leave: 0.0,
        };
        put(job, t, what, to);
    }
    if let Some(t) = kind(LatheKind::Groove).next() {
        let what = What::Groove {
            inside: false,
            peck: 0.0,
            over: fine.map_or(0.0, |t| t.nose),
        };
        put(job, t, what, Some(cut));
    }
    let blade = |t: &&LatheTool| t.least <= narrow + 1e-6;
    if let (Some(t), true) = (kind(LatheKind::InnerGroove).find(blade), narrow > 0.0) {
        let what = What::Groove {
            inside: true,
            peck: 0.0,
            over: bar.map_or(0.0, |t| t.nose),
        };
        // (the bore's own end is no groove)
        let to = to.or(part.through.then_some(-input.length));
        put(job, t, what, to);
    }
    for t in input.threads(way) {
        let k = if t.inside {
            LatheKind::InnerThread
        } else {
            LatheKind::Thread
        };
        // the end it is cut from: outside its own stretch, inside the open way to it
        let mine = match t.inside {
            false => t.to >= cut - 1e-3,
            true => {
                let open = !part.bore.is_empty()
                    && part.bore[0].z[0] <= t.to + 1e-3
                    && part.within(t.from, 0.0) > 0.5 * t.major - t.pitch;
                open && (!setup.turned || !part.through)
            }
        };
        let tool = kind(k).find(|x| !t.inside || x.least <= t.major - t.pitch);
        if let (Some(tool), true) = (tool, mine) {
            let what = What::Thread {
                inside: t.inside,
                major: t.major,
                pitch: t.pitch,
                from: t.from,
                to: t.to,
                passes: 0,
                spring: 1,
            };
            put(job, tool, what, None);
        }
    }
    setup.ops = ops;
}

/// The programs of a job: one for all its setups, or one for each.
pub fn programs(job: &Job, planned: &Planned, title: &str) -> Result<Vec<Program>, String> {
    let mut out: Vec<Program> = Vec::new();
    for s in &planned.setups {
        let setup = &job.setups[s.index];
        let made = || (s.ops.iter()).filter_map(|o| Some((o.index, o.made.as_ref().ok()?)));
        if made().next().is_none() {
            continue;
        }
        let name = format!("setup {} {}", s.index + 1, setup.name);
        if job.output.apart || out.is_empty() {
            let title = match job.output.apart {
                true => format!("{title}, {name}"),
                false => title.to_string(),
            };
            out.push(Program {
                notes: vec![title, "X is a diameter, Z0 the finished face".into()],
                moves: Vec::new(),
            });
        }
        let Some(prog) = out.last_mut() else { continue };
        let stop = !prog.moves.is_empty();
        if stop || setup.offset > 0 {
            prog.moves.push(Move::Setup {
                offset: setup.offset,
                note: name,
            });
        }
        let mut last = None;
        for (k, m) in made() {
            let op = &setup.ops[k];
            if last != Some(op.tool) {
                let tool = job.tools.iter().find(|t| t.number == op.tool);
                let mill = job.mills.iter().find(|t| t.number == op.tool);
                prog.moves.push(Move::Tool {
                    number: op.tool,
                    note: (tool.map(LatheTool::describe))
                        .or_else(|| mill.map(ToolDef::describe))
                        .unwrap_or_default(),
                });
                last = Some(op.tool);
            }
            prog.moves.push(Move::Note(op.title()));
            prog.moves.extend(m.moves.iter().cloned());
        }
    }
    match out.is_empty() {
        true => Err("nothing to machine".into()),
        false => Ok(out),
    }
}

/// The programs written to `path` (with several, `-1`, `-2`, … before its ending).
pub fn write_files(
    job: &Job,
    planned: &Planned,
    path: &std::path::Path,
) -> Result<Vec<String>, String> {
    let part = |p: Option<&std::ffi::OsStr>, or: &str| {
        p.map_or(or.to_string(), |s| s.to_string_lossy().into_owned())
    };
    let (stem, ext) = (
        part(path.file_stem(), "turning"),
        part(path.extension(), "nc"),
    );
    let post = job.output.post()?;
    let made = programs(job, planned, &stem)?;
    let mut said = Vec::new();
    for (k, prog) in made.iter().enumerate() {
        let to = match made.len() > 1 {
            true => path.with_file_name(format!("{stem}-{}.{ext}", k + 1)),
            false => path.to_path_buf(),
        };
        let text = turn_post::write(prog, &post)?;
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
pub fn report(job: &Job, input: &Input, planned: &Planned) -> Vec<String> {
    let mut out = vec![format!(
        "bar: {} mm across, {} mm long; the part: {} mm across, {} mm long",
        num(job.blank.across(input)),
        num(input.length + job.blank.front + job.blank.back),
        num(2.0 * input.ends[0].radius()),
        num(input.length)
    )];
    if input.round < 0.995 {
        out.push(format!(
            "{:.0} % of the part's surface goes round the axis: the rest is not turned",
            100.0 * input.round
        ));
    }
    for s in &planned.setups {
        let setup = &job.setups[s.index];
        out.push(format!(
            "setup {} {}: held behind Z{}",
            s.index + 1,
            setup.name,
            num(setup.held)
        ));
        out.extend(s.notes.iter().map(|n| format!("  NOTE: {n}")));
        for o in &s.ops {
            let title = setup.ops[o.index].title();
            match &o.made {
                Err(e) if idle(e) => out.push(format!("  {} {title}: {e}", o.index + 1)),
                Err(e) => out.push(format!("  {} {title}: FAILED, {e}", o.index + 1)),
                Ok(m) => {
                    out.push(format!(
                        "  {} {title}: {:.0} s, removes {:.0} mm3",
                        o.index + 1,
                        m.seconds,
                        m.report.removed
                    ));
                    out.extend(m.troubles.iter().map(|t| format!("    WARNING: {t}")));
                    let op = &setup.ops[o.index];
                    if let Some(t) = job.tools.iter().find(|t| t.number == op.tool) {
                        use crate::lathe_speeds::{load, troubles};
                        let load = load(op, t, &job.cutting);
                        out.extend(
                            load.map(|l| format!("    {}", crate::job_speeds::line(&l, false))),
                        );
                        let wrong = troubles(op, t, &job.cutting, job.machine.most);
                        out.extend(wrong.iter().map(|w| format!("    note: {w}")));
                    }
                    if let What::Driven { mill, .. } = &op.what {
                        let tool = job.mills.iter().find(|t| t.number == op.tool);
                        let cutting = job.driven_cutting();
                        let load = tool.and_then(|t| crate::job_speeds::load(mill, t, &cutting));
                        out.extend(
                            load.map(|l| format!("    {}", crate::job_speeds::line(&l, false))),
                        );
                    }
                }
            }
        }
        out.push(format!(
            "  left on the part: {:.1} mm3, {:.2} mm at the thickest at {}",
            s.left.left,
            s.left.thickest,
            at(s.left.thickest_at)
        ));
        if let Some((thick, [z, x, c])) = s.over {
            out.push(match thick > 0.0 {
                true => format!(
                    "  with what the driven tools cut: {thick:.2} mm at the thickest, at Z{z:.1} X{x:.1} C{:.0}", c.round() % 360.0
                ),
                false => "  with what the driven tools cut: nothing is left on the part".into(),
            });
        }
    }
    out.push(format!("time in all: {:.0} s", planned.seconds));
    out
}

/// Whether every operation can be made and runs into nothing.
pub fn sound(planned: &Planned) -> bool {
    (planned.setups.iter().flat_map(|s| &s.ops)).all(|o| match &o.made {
        Ok(m) => m.troubles.is_empty(),
        Err(e) => idle(e),
    })
}

/// The sheet the machine's operator goes by, as a page (HTML).
pub fn sheet(job: &Job, input: &Input, planned: &Planned, title: &str) -> String {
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
    let clock = |s: f64| {
        let s = s.round() as u64;
        format!("{}:{:02}:{:02}", s / 3600, s / 60 % 60, s % 60)
    };
    let mut out = format!(
        "<!DOCTYPE html>\n<html><head><meta charset=\"utf-8\"><title>{0}</title>\n<style>\
         body{{font:14px sans-serif;margin:2em;color:#222}}table{{border-collapse:collapse;\
         margin:.6em 0 1.6em}}th,td{{border:1px solid #bbb;padding:.3em .7em;text-align:left}}\
         th{{background:#eee}}h2{{margin-top:1.4em}}@media print{{body{{margin:0}}\
         }}</style></head><body>\n<h1>{0}</h1>\n<p>{1}: {2}<br>{3}</p>\n",
        esc(title),
        tr("Machining time"),
        clock(planned.seconds),
        esc(&tf!(
            "Bar: {} mm across, {} mm long",
            num(job.blank.across(input)),
            num(input.length + job.blank.front + job.blank.back)
        ))
    );
    out += &format!("<h2>{}</h2>\n<table>\n", tr("Tools"));
    out += &heads(&["Number", "Tool", "Nose radius (mm)"]);
    for t in &job.tools {
        let nose = match t.kind {
            LatheKind::Turning | LatheKind::Boring => num(t.nose),
            LatheKind::Groove | LatheKind::InnerGroove | LatheKind::Parting => num(t.corner),
            _ => "–".to_string(),
        };
        let told = t.told();
        let told = told.split_once(' ').map_or("", |(_, t)| t);
        out += &row(&[format!("T{}", t.number), told.to_string(), nose], "td");
    }
    for t in &job.mills {
        let told = t.told();
        let told = told.split_once(' ').map_or("", |(_, t)| t);
        out += &row(
            &[format!("T{}", t.number), told.to_string(), "–".into()],
            "td",
        );
    }
    out += "</table>\n";
    for s in &planned.setups {
        let setup = &job.setups[s.index];
        out += &format!(
            "<h2>{}. {}</h2>\n<p>G{}: {}<br>{}",
            s.index + 1,
            esc(&setup.name),
            54 + setup.offset,
            tr("X0 on the spindle's axis, Z0 at the finished face"),
            esc(&tf!("The chuck holds the work behind Z{}", num(setup.held)))
        );
        let front = s.start.front();
        if front > 1e-3 {
            out += &format!(
                "<br>{}",
                esc(&tf!(
                    "The work's end stands at Z{}",
                    num((front * 100.0).round() / 100.0)
                ))
            );
        }
        for n in &s.notes {
            out += &format!("<br>{}", esc(n));
        }
        out += "</p>\n<table>\n";
        out += &heads(&[
            "",
            "Operation",
            "Speed (m/min)",
            "Feed (mm/turn)",
            "Time",
            "",
        ]);
        for o in &s.ops {
            let op = &setup.ops[o.index];
            let (time, note) = match &o.made {
                Ok(m) => (clock(m.seconds), m.troubles.join("; ")),
                Err(e) => ("–".into(), crate::i18n::tr_said(e)),
            };
            // (of a driven tool its turns and its feed in a minute)
            let (speed, feed) = match &op.what {
                What::Driven { mill, .. } => (
                    tf!("{} rpm", num(mill.spindle)),
                    tf!("{} mm/min", num(mill.feed)),
                ),
                _ => (num(op.speed), num(op.feed)),
            };
            out += &row(
                &[
                    (o.index + 1).to_string(),
                    op.told(job),
                    speed,
                    feed,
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
    use crate::lathe_tools::default_lathe_tools;

    /// A part of revolution about X out of cylinders `(from, to, radius)`, bored by others.
    fn turned(solid: &[(f64, f64, f64)], holes: &[(f64, f64, f64)]) -> Part {
        use nurbix_mesh::csg::BoolOp;
        // (Z laid along X)
        let lay = Xform {
            r: [[0.0, 0.0, 1.0], [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0]],
            ..Xform::IDENTITY
        };
        let piece = |&(a, b, r): &(f64, f64, f64)| {
            nurbix_brep::primitives::cylinder_part(r, b - a)
                .transformed(&Xform::translation(Vec3::new(0.0, 0.0, a)))
        };
        let mut p = piece(&solid[0]);
        for s in &solid[1..] {
            p = nurbix_brep::boolean(&p, &piece(s), BoolOp::Union).unwrap();
        }
        for h in holes {
            p = nurbix_brep::boolean(&p, &piece(h), BoolOp::Subtract).unwrap();
        }
        p.transformed(&lay)
    }

    fn show(job: &Job, input: &Input, p: &Planned) -> String {
        report(job, input, p).join("\n")
    }

    #[test]
    fn a_shaft_stepped_both_ways_is_turned_in_two_setups() {
        let part = turned(
            &[
                (0.0, 25.0, 10.0),
                (25.0, 60.0, 15.0),
                (60.0, 70.0, 20.0),
                (70.0, 100.0, 12.5),
            ],
            &[],
        );
        let thread = Thread {
            start: [0.0; 3],
            dir: [1.0, 0.0, 0.0],
            x: [0.0, 1.0, 0.0],
            radius: 10.0,
            major: 20.0,
            pitch: 2.5,
            length: 18.0,
            external: true,
            height: 25.0,
        };
        let input = Input::from_part(&part, &Xform::IDENTITY, &[thread]).unwrap();
        assert!(
            (input.length - 100.0).abs() < 1e-9 && input.round > 0.999,
            "{}",
            input.round
        );
        let (job, planned) = suggest(&Job::default(), &input, &default_lathe_tools(), &[]).unwrap();
        let said = show(&job, &input, &planned);
        println!("{said}");
        assert_eq!(job.setups.len(), 2, "{said}");
        // the longer side first, out of the next bar
        assert!(job.flip && job.blank.diameter == 42.0, "{said}");
        assert!(sound(&planned) && !said.contains("WARNING"), "{said}");
        assert!(!said.contains("NOTE"), "{said}");
        let left = planned.setups[1].left;
        assert!(left.gouge < 0.03 && left.thickest < 0.45, "{left:?}");
        assert!(job.setups[0]
            .ops
            .iter()
            .any(|o| matches!(o.what, What::Thread { major, .. } if major == 20.0)));
        for d in Dialect::LATHE {
            let mut job = job.clone();
            job.output.controller = d.key().into();
            let text = turn_post::write(
                &programs(&job, &planned, "shaft").unwrap()[0],
                &job.output.post().unwrap(),
            )
            .unwrap();
            assert!(
                text.contains("G55") && text.contains(if d.fanuc_like() { "G32" } else { "G33" }),
                "{text}"
            );
        }
        assert!(sheet(&job, &input, &planned, "x").contains("<h2>2. "));
        // the same job read back
        let text = serde_json::to_string(&job).unwrap();
        assert_eq!(serde_json::from_str::<Job>(&text).unwrap(), job);
        // (as projects had it before)
        let text = text.replace("fanuc-lathe", "fanuc");
        assert_eq!(serde_json::from_str::<Job>(&text).unwrap(), job);
    }

    #[test]
    fn a_bush_comes_off_the_bar_in_one_setup() {
        let part = turned(
            &[(0.0, 30.0, 20.0)],
            &[(-1.0, 31.0, 12.0), (20.0, 31.0, 15.0)],
        );
        let input = Input::from_part(&part, &Xform::IDENTITY, &[]).unwrap();
        let (job, planned) = suggest(&Job::default(), &input, &default_lathe_tools(), &[]).unwrap();
        let said = show(&job, &input, &planned);
        println!("{said}");
        assert_eq!(job.setups.len(), 1, "{said}");
        assert!(sound(&planned), "{said}");
        assert!(planned.setups[0].left.thickest < 0.45, "{said}");
        assert!(matches!(
            job.setups[0].ops.last().unwrap().what,
            What::PartOff { .. }
        ));
        // a boring bar that does not fit, a thread into a shoulder, a hole too wide are told
        let mut bad = job.clone();
        for t in &mut bad.tools {
            t.least = 30.0;
        }
        let p = plan(&bad, &input).unwrap();
        assert!(!sound(&p));
        bad.blank.diameter = 35.0;
        assert!(plan(&bad, &input).is_err());
    }

    #[test]
    fn a_narrow_bore_gets_a_drill_of_its_size_and_a_sawn_piece_two_clampings() {
        let part = turned(&[(0.0, 40.0, 15.0)], &[(20.0, 41.0, 4.5)]);
        let input = Input::from_part(&part, &Xform::IDENTITY, &[]).unwrap();
        let (job, planned) = suggest(&Job::default(), &input, &default_lathe_tools(), &[]).unwrap();
        let said = show(&job, &input, &planned);
        assert!(
            job.tools
                .iter()
                .any(|t| t.kind == LatheKind::Drill && (t.diameter - 9.0).abs() < 1e-5),
            "{said}"
        );
        assert!(sound(&planned) && job.setups.len() == 1, "{said}");
        let mut sawn = Job::default();
        sawn.blank.sawn = true;
        let (job, planned) = suggest(&sawn, &input, &default_lathe_tools(), &[]).unwrap();
        let said = show(&job, &input, &planned);
        println!("{said}");
        assert!(sound(&planned) && job.setups.len() == 2, "{said}");
        assert!(
            !said.contains("Parting") && !said.contains("NOTE"),
            "{said}"
        );
        // (the flat bottom of the hole keeps what the drill's point leaves)
        assert!(planned.setups[1].left.gouge < 0.03, "{said}");
    }

    #[test]
    fn short_parts_are_held_and_not_cut_away() {
        for (r, l) in [(7.5, 7.0), (250.0, 3.0), (3.0, 40.0)] {
            let part = turned(&[(0.0, l, r)], &[]);
            let input = Input::from_part(&part, &Xform::IDENTITY, &[]).unwrap();
            let (job, planned) =
                suggest(&Job::default(), &input, &default_lathe_tools(), &[]).unwrap();
            let said = show(&job, &input, &planned);
            // (what is too thin to hold is told)
            let ok = if l < 5.0 {
                said.contains("NOTE")
            } else {
                sound(&planned)
            };
            assert!(ok && job.setups.iter().all(|s| s.held < 0.0), "{said}");
            assert!(planned.setups[0].left.gouge < 0.03, "{said}");
        }
    }

    #[test]
    fn a_part_without_round_faces_is_refused() {
        let part = nurbix_brep::primitives::box_part(10.0, 20.0, 30.0);
        assert!(Input::from_part(&part, &Xform::IDENTITY, &[]).is_err());
    }

    /// Jobs suggested for every round part of the files under `NURBIX_LATHE` (a list of them, a
    /// line each), and what came of them.
    #[test]
    #[ignore]
    fn round_parts_of_files() {
        use rayon::prelude::*;
        let Ok(list) = std::env::var("NURBIX_LATHE") else {
            return;
        };
        let files: Vec<String> = std::fs::read_to_string(list)
            .unwrap()
            .lines()
            .map(String::from)
            .collect();
        files.par_iter().for_each(|f| {
            let Ok(loaded) = crate::cli::load(std::path::Path::new(f)) else {
                println!("{f}: not read");
                return;
            };
            let mut seen = std::collections::HashSet::new();
            for b in &loaded.bodies {
                let Some(part) = loaded.cache.get(b.id).and_then(|c| c.part.clone()) else {
                    continue;
                };
                if !seen.insert(Arc::as_ptr(&part)) || part.faces.len() > 400 {
                    continue;
                }
                let Ok(input) = Input::from_part(&part, &Xform::IDENTITY, &[]) else {
                    continue;
                };
                if input.round < 0.7 {
                    continue;
                }
                let t = std::time::Instant::now();
                let name = format!("{} {}", f.rsplit('/').next().unwrap(), b.name);
                let size = format!("D{:.1} L{:.1} round {:.2}", 2.0 * input.ends[0].radius(), input.length, input.round);
                match suggest(&Job::default(), &input, &default_lathe_tools(), &[]) {
                    Err(e) => println!("RES {name}: {size}: ERR {e}"),
                    Ok((job, p)) => {
                        let left = p.setups.last().unwrap().left;
                        let bad: Vec<String> = (p.setups.iter().flat_map(|s| s.ops.iter().map(move |o| (s.index, o))))
                            .flat_map(|(s, o)| {
                                let w = job.setups[s].ops[o.index].what.label();
                                match &o.made {
                                    Ok(m) => m.troubles.iter().map(|t| format!("{s} {w}: {t}")).collect(),
                                    Err(e) => vec![format!("{s} {w}: {e}")],
                                }
                            })
                            .chain(p.setups.iter().flat_map(|s| s.notes.clone()))
                            .collect();
                        if left.gouge > 0.03 {
                            println!("{}\n{:?}\n{:?}", report(&job, &input, &p).join("\n"), input.ends[0], input.ends[1]);
                        }
                        println!(
                            "RES {name}: {size}: {} setups {} ops, {:.0} s, left {:.2} at {:.1?} gouge {:.3}, {:.2} s to work out{}{}",
                            job.setups.len(),
                            p.setups.iter().map(|s| s.ops.len()).sum::<usize>(),
                            p.seconds,
                            left.thickest,
                            left.thickest_at,
                            left.gouge,
                            t.elapsed().as_secs_f64(),
                            if bad.is_empty() { "" } else { "; BAD " },
                            bad.join("; ")
                        );
                    }
                }
            }
        });
    }
}
