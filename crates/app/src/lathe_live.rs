//! Driven tools in a turning job ([`What::Driven`]): end mills, drills and taps in the turret,
//! cutting while the spindle stands or turns as an axis.
//!
//! What they cut is worked out as a milling job ([`crate::job`]) on the bar as the turning
//! before it left it, looked at from the front or from the side with the spindle at an angle,
//! and told to the control by [`nurbix_mesh::turn_live`]. Every cut is kept: the ones after it,
//! in this clamping and the next, find the material without it.

use crate::i18n::tf;
use crate::job::{self, BlankShape, Depth, What as Milled, Which, Zero};
use crate::job_slots;
use crate::lathe::{AxisThread, Input, Job, Made, Op, Setup, What};
use crate::tooling::{num, ToolDef, ToolKind};
use nurbix_brep::{Surface, Xform};
use nurbix_mesh::carve::{Bed, Carve};
use nurbix_mesh::setup::Side;
use nurbix_mesh::stock::Stock;
use nurbix_mesh::timing::Limits;
use nurbix_mesh::turn::{Bar, Move, Outline, Shape, Sim, Where};
use nurbix_mesh::turn_live::{Live, Toward};
use nurbix_mesh::TriMesh;
use nurbix_nurbs::Vec3;
use serde::{Deserialize, Serialize};
use std::sync::Arc;

/// What driven tools the lathe has.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Driven {
    /// The fastest they turn (rpm).
    pub most: f64,
    /// How far the turret travels to each side of the middle, along Y (0: it does not).
    #[serde(default)]
    pub y: f64,
}

impl Default for Driven {
    fn default() -> Self {
        Driven {
            most: 6000.0,
            y: 0.0,
        }
    }
}

/// Which way a driven tool comes.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case", tag = "from")]
pub enum Way {
    Front,
    /// With the spindle at each of these angles (degrees; none: wherever there is something for
    /// the tool to do).
    Side {
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        at: Vec<f64>,
    },
}

impl Way {
    pub fn label(&self) -> &'static str {
        match self {
            Way::Front => "from the front",
            Way::Side { .. } => "from the side",
        }
    }
}

/// The cuts made so far, each from its side.
pub type Cuts = Arc<Vec<(Side, Stock)>>;

/// What driven tools made of an operation, or what stands where they cut before.
#[derive(Clone)]
pub struct LiveCuts {
    /// The sides looked from and their cuts.
    pub sides: Vec<(Side, Arc<Live>)>,
    /// How long those of each side take (s).
    pub seconds: Vec<f64>,
    pub tool: nurbix_mesh::stock::Tool,
}

/// The material before and after an operation as it is from every side, in the axes of the
/// clamping.
pub type Stands = (Arc<Carve>, Arc<Carve>);

/// An operation to work out.
pub struct Asked<'a> {
    pub job: &'a Job,
    pub setup: &'a Setup,
    pub op: &'a Op,
    pub input: &'a Input,
    pub part: &'a Outline,
    pub lie: [Vec3; 4],
    pub bar: &'a Arc<Bar>,
    pub cuts: &'a Cuts,
}

/// A number for the blank's body, which is none of the project's.
const BLANK: u64 = u64::MAX;
/// How near the spindle's axis a cut across the front may come (mm).
const NEAR: f64 = 0.2;
/// Turning the spindle to an angle and holding it there takes about this long (s).
const INDEX: f64 = 1.0;

/// Where a driven tool looks from in a clamping that lies as `lie` says: from the front, or from
/// the side with the spindle at `c` degrees.
pub fn view(lie: &[Vec3; 4], c: Option<f64>) -> Side {
    let [o, x, y, z] = *lie;
    match c {
        None => Side { o, x, y, z },
        Some(c) => {
            let a = c.to_radians();
            let out = x * a.cos() + y * a.sin();
            Side {
                o,
                x: z,
                y: out.cross(z),
                z: out,
            }
        }
    }
}

/// An angle of the spindle as it is said: from 0 up to a whole turn.
fn whole(c: f64) -> f64 {
    let c = (c.rem_euclid(360.0) * 1e6).round() / 1e6;
    if c >= 360.0 {
        0.0
    } else {
        c
    }
}

/// The bar as a mesh of the world.
pub fn bar_mesh(bar: &Bar, lie: &[Vec3; 4]) -> TriMesh {
    let [o, x, y, z] = *lie;
    let r = bar.radius().max(0.1);
    let n = (std::f64::consts::PI / (1.0 - (0.002 / r).min(0.5)).acos()).ceil();
    let n = (n as usize).clamp(64, 720);
    let mut out = TriMesh::default();
    for (outer, inner) in bar.sides(0.003) {
        let line: Vec<[f64; 2]> = outer.iter().chain(inner.iter().rev()).copied().collect();
        let first = out.vertices.len() as u32;
        for k in 0..n {
            let (s, c) = (std::f64::consts::TAU * k as f64 / n as f64).sin_cos();
            let at = |p: &[f64; 2]| o + z * p[0] + x * (p[1] * c) + y * (p[1] * s);
            out.vertices.extend(line.iter().map(at));
        }
        let (m, n) = (line.len() as u32, n as u32);
        for k in 0..n {
            let next = (k + 1) % n;
            for i in 0..m {
                let j = (i + 1) % m;
                let v = |k: u32, i: u32| first + k * m + i;
                // (what lies on the axis is a point)
                if line[i as usize][1] > 0.0 {
                    out.triangles.push([v(k, i), v(next, i), v(next, j)]);
                }
                if line[j as usize][1] > 0.0 {
                    out.triangles.push([v(k, i), v(next, j), v(k, j)]);
                }
            }
        }
    }
    out
}

/// The bar from its end in the chuck up to `to` along Z, as something not to be touched.
fn stub(bar: &Bar, lie: &[Vec3; 4], to: f64) -> Option<job::Shape> {
    if to <= bar.lo + bar.step {
        return None;
    }
    let n = (((to - bar.lo) / bar.step) as usize).min(bar.outer.len());
    let r = bar.outer[..n].iter().copied().fold(0.0, f64::max);
    let [o, x, y, z] = *lie;
    let mut m = TriMesh::default();
    const N: u32 = 96;
    for along in [bar.lo, to] {
        m.vertices.push(o + z * along);
        m.vertices.extend((0..N).map(|k| {
            let (s, c) = (std::f64::consts::TAU * f64::from(k) / f64::from(N)).sin_cos();
            o + z * along + x * (r * c) + y * (r * s)
        }));
    }
    for k in 0..N {
        let (a, b) = (1 + k, 1 + (k + 1) % N);
        let (c, d) = (a + N + 1, b + N + 1);
        m.triangles
            .extend([[0, b, a], [N + 1, c, d], [a, b, d], [a, d, c]]);
    }
    Some(job::Shape {
        id: BLANK - 1,
        part: None,
        mesh: Arc::new(m),
        tri_face: Vec::new(),
        at: Xform::IDENTITY,
    })
}

/// How far a place of the clamping is from the bar (under 0: in it).
pub fn off(bar: &Bar, p: Vec3) -> f64 {
    let at = |v: &[f64]| {
        let t = ((p.z - bar.lo) / bar.step - 0.5).clamp(0.0, v.len() as f64 - 1.0);
        let k = (t.floor() as usize).min(v.len().saturating_sub(2));
        let b = v.get(k + 1).copied().unwrap_or(v[k]);
        v[k] + (b - v[k]) * (t - k as f64)
    };
    let d = p.x.hypot(p.y);
    let (o, i) = (at(&bar.outer), at(&bar.inner));
    let bore = if i > 1e-6 { i - d } else { f64::NEG_INFINITY };
    (d - o).max(bore).max(p.z - bar.front()).max(bar.lo - p.z)
}

/// What stands of the bar after the cuts, in the axes of the clamping.
pub fn stands(bar: &Bar, lie: &[Vec3; 4], cuts: &[(Side, Stock)]) -> Carve {
    let front = view(lie, None);
    let r = bar.radius();
    let (lo, hi) = (bar.lo, bar.front());
    let size = (4.0 * r * r * (hi - lo)).max(1e-6);
    let cell = (size / 2.5e6).cbrt().max(0.05);
    let room = 2.5 * cell;
    let mut out = Carve::full(
        Vec3::new(-r - room, -r - room, lo - room),
        Vec3::new(r + room, r + room, hi + room),
        cell,
        4_000_000,
    );
    out.less(|p| off(bar, p));
    for (side, stock) in cuts {
        out.under(stock, false, |p| side.to(front.from(p)));
    }
    out
}

/// How thick what is left on the part is at the most, all cuts counted, and where: along Z,
/// across (a diameter) and round (degrees). Less than the cells tell is nothing.
pub fn left(
    carve: &Carve,
    lie: &[Vec3; 4],
    input: &Input,
    threads: &[AxisThread],
) -> (f64, [f64; 3]) {
    let mut ours = carve.clone();
    // (the bar behind the part is not the part's)
    ours.less(|p| -input.length - p.z);
    // (nor are the grooves of its threads looked at: the cutting of them is not simulated)
    for t in threads {
        // (from its front end to its back one, down the axis)
        let (r, deep) = (0.5 * t.major, 0.7 * t.pitch);
        ours.less(|p| {
            let d = p.x.hypot(p.y);
            let into = match t.inside {
                true => r + 0.1 * t.pitch - d,
                false => d - (r - deep),
            };
            into.min(t.from + t.pitch - p.z).min(p.z - t.to + t.pitch)
        });
    }
    let part = view(lie, None).mesh(&input.mesh());
    let (thick, [x, y, z]) = Bed::new(&part, &TriMesh::default()).thickest(&ours);
    if thick < 0.6 * carve.cell {
        return (0.0, [0.0; 3]);
    }
    let round = whole(y.atan2(x).to_degrees());
    (thick, [z, 2.0 * x.hypot(y), round])
}

/// The angles worth looking at: where faces look out square to the axis, and where holes and
/// other round faces across it open.
fn candidates(input: &Input, lie: &[Vec3; 4]) -> (Vec<f64>, Vec<f64>) {
    let (mut flats, mut rounds) = (Vec::new(), Vec::new());
    let s = &input.shape;
    let Some(part) = &s.part else {
        return (flats, rounds);
    };
    let [_, x, y, z] = *lie;
    let angle = |d: Vec3| whole(d.dot(y).atan2(d.dot(x)).to_degrees());
    let across = |d: Vec3| d.length() > 0.0 && d.dot(z).abs() < 1e-6 * d.length();
    let add = |list: &mut Vec<f64>, c: f64| {
        let same = |a: &f64| (whole(a - c)).min(whole(c - a)) < 1e-4;
        if !list.iter().any(same) {
            list.push(c);
        }
    };
    // (which way a face looks its triangles say)
    let mut out = vec![Vec3::ZERO; part.faces.len()];
    for (t, f) in s.tri_face.iter().enumerate() {
        let [a, b, c] = s.mesh.triangle_vertices(t);
        if let Some(n) = out.get_mut(*f as usize) {
            *n += (b - a).cross(c - a);
        }
    }
    for (f, n) in part.faces.iter().zip(out) {
        match &f.surface {
            Surface::Plane(_) => {
                let d = s.at.dir(n);
                if across(d) {
                    add(&mut flats, angle(d));
                }
            }
            Surface::Cylinder { frame, .. } | Surface::Cone { frame, .. } => {
                let d = s.at.dir(frame.z);
                if across(d) {
                    add(&mut rounds, angle(d));
                    add(&mut rounds, angle(d * -1.0));
                }
            }
            _ => {}
        }
    }
    flats.sort_by(f64::total_cmp);
    rounds.sort_by(f64::total_cmp);
    (flats, rounds)
}

/// The holes that open to a view, of those `which` takes, left out what `done` has already (a
/// point and the way of each, in the world).
fn holes(
    mill: &job::Input,
    side: &Side,
    takes: impl Fn(&nurbix_mesh::drill::Hole) -> bool,
    done: &mut Vec<(Vec3, Vec3, f64)>,
) -> Vec<nurbix_mesh::drill::Hole> {
    let mut all = job::holes_from(mill, &job::placement(side));
    all.retain(|h| {
        let p = side.from(Vec3::new(h.x, h.y, 0.0));
        let same = |(q, d, w): &(Vec3, Vec3, f64)| {
            let v = p - *q;
            d.cross(side.z).length() < 1e-6
                && (v - *d * v.dot(*d)).length() < 1e-3
                && (w - h.diameter).abs() < 0.02
        };
        takes(h) && !done.iter().any(same)
    });
    done.extend((all.iter()).map(|h| (side.from(Vec3::new(h.x, h.y, 0.0)), side.z, h.diameter)));
    all
}

/// The angles an operation is done at where none are given.
fn angles(mill: &job::Op, tool: &ToolDef, input: &Input, lie: &[Vec3; 4]) -> Vec<f64> {
    let (flats, rounds) = candidates(input, lie);
    match &mill.what {
        Milled::Holes { which, .. } => {
            let bodies = input.milled(None);
            let mut done = Vec::new();
            let mut open = |c: &f64| {
                let side = view(lie, Some(*c));
                !holes(&bodies, &side, |h| which.takes(tool, h), &mut done).is_empty()
            };
            rounds.into_iter().filter(|c| open(c)).collect()
        }
        _ => flats,
    }
}

/// A driven tool's operation worked out and simulated, and the cuts so far with its own.
pub fn make(a: &Asked, way: &Way, mill: &job::Op) -> Result<(Made, Cuts), String> {
    let driven = (a.job.machine.driven.as_ref())
        .ok_or("the machine has no driven tools: say under Machine if it does")?;
    let tool = (a.job.mills.iter().find(|t| t.number == a.op.tool))
        .ok_or_else(|| tf!("there is no tool T{}", a.op.tool))?;
    if crate::job_lean::leans(&mill.what) || matches!(mill.what, Milled::Measure { .. }) {
        return Err("a driven tool does not do this".into());
    }
    let mut mill = job::Op {
        tool: tool.number,
        on: true,
        ..mill.clone()
    };
    if let Milled::Holes { every, .. } = &mut mill.what {
        *every = false;
    }
    let (at, own) = match way {
        Way::Front => (vec![None], false),
        Way::Side { at } if at.is_empty() => {
            let all = angles(&mill, tool, a.input, &a.lie);
            if all.is_empty() {
                return Err(match mill.what {
                    Milled::Holes { .. } => "no hole of this size opens to the side",
                    _ => "no flat face looks to the side",
                }
                .into());
            }
            (all.into_iter().map(Some).collect(), true)
        }
        Way::Side { at } => (at.iter().map(|c| Some(whole(*c))).collect(), false),
    };
    let sides: Vec<Side> = at.iter().map(|c| view(&a.lie, *c)).collect();
    let arr = |v: Vec3| [v.x, v.y, v.z];
    let setups = sides.iter().map(|s| job::Setup {
        name: String::new(),
        toward: arr(s.z),
        x: arr(s.x),
        zero: Zero::Point { p: arr(s.o) },
        offset: 0,
        ops: vec![mill.clone()],
    });
    let work = job::Job {
        blank: BlankShape::Body { id: BLANK },
        setups: setups.collect(),
        tools: vec![tool.clone()],
        ..job::Job::default()
    };
    let mut input = a.input.milled(Some(bar_mesh(a.bar, &a.lie)));
    // (behind what is turned already the bar is left alone)
    let back = a.setup.to.max(-a.input.length) - 1.1 * tool.diameter - 1.0;
    input
        .holding
        .extend(stub(a.bar, &a.lie, back.max(a.setup.held)));
    let limits = Limits {
        rapid: [a.job.machine.rapid; 3],
        tool_change: 0.0,
        ..Limits::default()
    };
    let planned = job::plan_after(&work, &input, &limits, a.cuts)?;
    let starts: Vec<Arc<Stock>> = planned.setups.iter().map(|s| s.start.clone()).collect();
    let mut out = LiveCuts {
        sides: Vec::new(),
        seconds: Vec::new(),
        tool: tool.solid(),
    };
    let (mut troubles, mut removed, mut wrong) = (Vec::new(), 0.0, None);
    // (where the work turns under the tool from one angle to the next)
    let high = a.bar.radius() + mill.clearance.max(1.0);
    if a.job.both_ways(tool.number, way) {
        troubles.push(tf!(
            "T{} is used from the front and from the side: a driven tool points one way, give one of them another number",
            tool.number
        ));
    }
    let taps = tool.kind == ToolKind::Tap;
    for (s, (c, side)) in planned.setups.into_iter().zip(at.iter().zip(&sides)) {
        let Some(o) = s.ops.into_iter().next() else {
            continue;
        };
        let m = match o.made {
            Ok(m) => m,
            // (of angles found here, those with nothing to do are left out)
            Err(e) if own => {
                if wrong.as_ref().is_none_or(|w: &String| job::idle(w)) {
                    wrong = Some(e);
                }
                continue;
            }
            Err(e) => return Err(e),
        };
        if own && !taps && m.report.removed <= 1e-3 * s.start.cell.powi(2) {
            continue;
        }
        let mut program = m.program.clone();
        if c.is_some() {
            clear_of(&mut program, high);
        }
        let live = Live {
            from: c.map_or(Toward::Front, Toward::Side),
            rpm: mill.spindle,
            travel: a.job.machine.rapid.clamp(500.0, 5000.0),
            program,
        };
        let place = |t: String| match c {
            Some(c) => tf!("at C{}: {}", num(*c), t),
            None => t,
        };
        let off = live.aside();
        if off > driven.y + 1e-6 {
            return Err(match driven.y > 0.0 {
                true => tf!(
                    "it cuts {} mm off the middle, and the Y axis travels {}",
                    num((10.0 * off).ceil() / 10.0),
                    num(driven.y)
                ),
                false => tf!(
                    "it cuts {} mm off the middle: that takes a Y axis",
                    num((10.0 * off).ceil() / 10.0)
                ),
            });
        }
        if live.nearest().is_some_and(|d| d < NEAR) {
            troubles.push(crate::i18n::tr(
                "it cuts across the spindle's axis, where the spindle cannot turn as fast as the cut needs it",
            ).to_string());
        }
        troubles.extend(m.troubles().into_iter().map(place));
        if c.is_some() {
            troubles.extend(chuck(&live, tool, a).map(place));
        }
        removed += m.report.removed;
        out.seconds.push(m.time.total + INDEX);
        out.sides.push((*side, Arc::new(live)));
    }
    if out.sides.is_empty() {
        return Err(wrong.unwrap_or_else(|| "nothing to cut is left there".into()));
    }
    if mill.spindle > driven.most + 1e-6 {
        troubles.push(tf!(
            "{} turns a minute asked for, the driven tools turn {} at the most",
            num(mill.spindle),
            num(driven.most)
        ));
    }
    let [back, _] = a.part.length();
    let mut report = Sim::new((**a.bar).clone(), a.part, None).report(back);
    report.removed = removed;
    let mut all = planned.cuts;
    for ((_, cut), start) in all[a.cuts.len()..].iter_mut().zip(&starts) {
        past_the_rim(cut, start);
    }
    let cuts: Cuts = Arc::new(all);
    let after = stands(a.bar, &a.lie, &cuts);
    Ok((
        Made {
            moves: (out.sides.iter())
                .map(|s| Move::Live(s.1.clone()))
                .collect(),
            seconds: out.seconds.iter().sum(),
            shape: Shape::Drill {
                diameter: tool.diameter,
                point: 180.0,
            },
            side: Where::Outside,
            report,
            after: a.bar.clone(),
            troubles,
            driven: Some(out),
            stands: Some((Arc::new(after.clone()), Arc::new(after))),
        },
        cuts,
    ))
}

/// What was cut goes on over the edge of the material, where none stood as high: the edge itself
/// is known from every side, not to the cell.
fn past_the_rim(cut: &mut Stock, start: &Stock) {
    let (nx, ny) = (cut.nx, cut.ny);
    // the cells reached last
    let mut edge: Vec<usize> = (0..nx * ny).filter(|&k| cut.z[k].is_finite()).collect();
    for _ in 0..(1.5 / cut.cell).ceil() as usize {
        let mut next = Vec::new();
        for k in edge {
            let (i, j) = (k % nx, k / nx);
            for j in j.saturating_sub(1)..(j + 2).min(ny) {
                for i in i.saturating_sub(1)..(i + 2).min(nx) {
                    let n = j * nx + i;
                    if !cut.z[n].is_finite() && start.z[n] <= cut.z[k] {
                        cut.z[n] = cut.z[k];
                        next.push(n);
                    }
                }
            }
        }
        edge = next;
    }
}

/// The tool beginning and ending no lower than `high`, where the work turns freely.
fn clear_of(p: &mut nurbix_mesh::post::Program, high: f64) {
    use nurbix_mesh::post::Move;
    let up = |p: [f64; 3]| Move::Rapid {
        x: Some(p[0]),
        y: Some(p[1]),
        z: Some(p[2].max(high)),
    };
    let all = Live {
        from: Toward::Side(0.0),
        rpm: 0.0,
        travel: 0.0,
        program: p.clone(),
    }
    .places();
    if let (Some(first), Some(last)) = (all.first(), all.last()) {
        let at = (p.moves.iter())
            .position(|m| !matches!(m, Move::Note(_)))
            .unwrap_or(0);
        if last.0[2] < high - 0.05 {
            p.moves.push(up(last.0));
        }
        if first.0[2] < high - 0.05 {
            p.moves.insert(at, up(first.0));
        }
    }
}

/// Whether the tool comes among the chuck's jaws.
fn chuck(live: &Live, tool: &ToolDef, a: &Asked) -> Option<String> {
    let jaws = 0.5 * a.job.machine.chuck;
    let (r, holder) = (0.5 * tool.diameter, 0.5 * tool.holder);
    let hit = |p: &[f64; 3]| {
        let tip = p[0] - r < a.setup.held && p[2] < jaws;
        let body = tool.reach > 0.0
            && holder > 0.0
            && p[0] - holder < a.setup.held
            && p[2] + tool.reach < jaws;
        tip || body
    };
    let places = live.places();
    let p = places.iter().map(|p| p.0).find(hit)?;
    Some(tf!(
        "the tool runs into the chuck at {}",
        format!("X{} Z{}", num(2.0 * p[2]), num(p[0]))
    ))
}

impl Input {
    /// The part as a mesh of the world.
    pub fn mesh(&self) -> TriMesh {
        let s = &self.shape;
        TriMesh {
            vertices: s.mesh.vertices.iter().map(|v| s.at.point(*v)).collect(),
            normals: Vec::new(),
            triangles: s.mesh.triangles.clone(),
        }
    }

    /// The bodies of a milling job on the part, out of `blank` (a mesh of the world).
    fn milled(&self, blank: Option<TriMesh>) -> job::Input {
        job::Input {
            parts: vec![self.shape.clone()],
            holding: Vec::new(),
            blank: blank.map(|m| job::Shape {
                id: BLANK,
                part: None,
                mesh: Arc::new(m),
                tri_face: Vec::new(),
                at: Xform::IDENTITY,
            }),
        }
    }
}

impl Job {
    /// Whether the tool `number` of the turret is used both from the front and from the side: a
    /// driven tool points one way.
    fn both_ways(&self, number: u32, way: &Way) -> bool {
        (self.setups.iter().flat_map(|s| &s.ops))
            .filter(|o| o.on && o.tool == number)
            .any(|o| match &o.what {
                What::Driven { way: w, .. } => (*w == Way::Front) != (*way == Way::Front),
                _ => true,
            })
    }

    /// A mill or a drill for the job's driven tools, in a free place of the turret, that points
    /// as `way` says. Its number.
    pub fn with_mill(&mut self, t: &ToolDef, way: &Way) -> u32 {
        let like = |o: &&ToolDef| {
            ToolDef {
                number: 0,
                ..(*o).clone()
            } == ToolDef {
                number: 0,
                ..t.clone()
            }
        };
        let ours = |o: &&ToolDef| like(o) && !self.both_ways(o.number, way);
        if let Some(own) = self.mills.iter().find(ours) {
            return own.number;
        }
        let mut t = t.clone();
        let taken = |n: u32| {
            self.mills.iter().any(|o| o.number == n) || self.tools.iter().any(|o| o.number == n)
        };
        if taken(t.number) {
            t.number = (1..).find(|n| !taken(*n)).unwrap_or(99);
        }
        self.mills.push(t.clone());
        t.number
    }

    /// What the driven tools are run by: what is cut and how fast they turn.
    pub fn driven_cutting(&self) -> crate::job_speeds::Cutting {
        crate::job_speeds::Cutting {
            rpm: self.machine.driven.as_ref().map_or(0.0, |d| d.most),
            // (the motor is another one)
            power: 0.0,
            ..self.cutting.clone()
        }
    }
}

impl Op {
    /// An operation of a driven tool.
    pub fn driven(way: Way, mill: job::Op) -> Op {
        Op {
            on: true,
            tool: mill.tool,
            // (a driven tool's own are in its operation)
            speed: 1.0,
            feed: 1.0,
            plunge: 1.0,
            to: None,
            what: What::Driven {
                way,
                mill: Box::new(mill),
            },
        }
    }
}

/// The operations a driven tool is offered for, with usual settings.
pub fn offered() -> Vec<Milled> {
    let fits = |w: &Milled| {
        matches!(
            w,
            Milled::Rough { .. }
                | Milled::Walls { .. }
                | Milled::Slots { .. }
                | Milled::Holes { .. }
        )
    };
    let mut all: Vec<Milled> = job::usual().into_iter().filter(fits).collect();
    for w in &mut all {
        if let Milled::Rough { leave, .. } = w {
            *leave = 0.2;
        }
    }
    all
}

/// Something for a driven tool to do.
struct Found {
    way: Way,
    /// What is done one after the other, each with its tool.
    ops: Vec<(Milled, ToolDef, Depth)>,
}

/// Operations for what turning leaves of the part in clamping number `k`: holes and slots
/// across the axis, flat faces along it, holes in the front beside the axis. `done` has what
/// clampings before made. What turns out to cut nothing goes again with the next plan.
pub fn suggest(job: &mut Job, k: usize, input: &Input, library: &[ToolDef], done: &mut Done) {
    let Some(driven) = job.machine.driven.clone() else {
        return;
    };
    let Some(setup) = job.setups.get(k).cloned() else {
        return;
    };
    let lie = input.lie(job, setup.turned);
    let clear = job.machine.clear;
    let mut found = front(input, &lie, library, done);
    found.extend(round(
        input,
        &lie,
        library,
        &driven,
        (setup.held + clear, setup.to),
        done,
    ));
    let mut ops = Vec::new();
    for f in found {
        for (what, tool, depth) in f.ops {
            let number = job.with_mill(&tool, &f.way);
            let tool = ToolDef { number, ..tool };
            let mut op = job::Op::new(what, &tool);
            op.depth = depth;
            op.clearance = clear.max(2.0);
            if let Milled::Holes { peck, .. } = &mut op.what {
                *peck = (0.75 * tool.diameter).max(0.5);
            }
            let _ = crate::job_speeds::set(&mut op, &tool, &job.driven_cutting());
            if op.spindle > driven.most {
                // (the same feed for each tooth)
                let less = driven.most / op.spindle;
                op.spindle = driven.most;
                (op.feed, op.plunge) = (op.feed * less, op.plunge * less);
            }
            ops.push(Op::driven(f.way.clone(), op));
        }
    }
    let Some(s) = job.setups.get_mut(k) else {
        return;
    };
    // (before the part comes off the bar)
    let at = (s.ops.iter())
        .position(|o| matches!(o.what, What::PartOff { .. }))
        .unwrap_or(s.ops.len());
    s.ops.splice(at..at, ops);
}

/// What was found for driven tools already: holes, and flat faces by a place on them.
#[derive(Default)]
pub struct Done {
    holes: Vec<(Vec3, Vec3, f64)>,
    flats: Vec<Vec3>,
}

/// A drill for a hole: the library's, or one like it.
fn drill_for(d: f64, library: &[ToolDef]) -> ToolDef {
    let ready = |t: &&ToolDef| t.kind == ToolKind::Drill && (t.diameter - d).abs() < 0.02;
    (library.iter().find(ready).cloned()).unwrap_or_else(|| job::drill_of(d, library))
}

fn drilling(d: f64, library: &[ToolDef]) -> (Milled, ToolDef, Depth) {
    let what = (job::usual().into_iter()).find(|w| matches!(w, Milled::Holes { .. }));
    let what = what.unwrap_or(Milled::Slots {
        stepdown: 1.0,
        ramp: 0.0,
    });
    (what, drill_for(d, library), Depth::default())
}

/// The sizes end mills commonly come in, up to what a lathe's driven holders take (mm).
const MILLS: [f64; 10] = [3.0, 4.0, 5.0, 6.0, 8.0, 10.0, 12.0, 14.0, 16.0, 20.0];

/// An end mill `d` wide, cut at the speed and the feed per turn of the library's nearest in size.
fn mill_of(d: f64, library: &[ToolDef]) -> ToolDef {
    let like = (library.iter().filter(|t| t.kind == ToolKind::Flat))
        .min_by(|a, b| (a.diameter - d).abs().total_cmp(&(b.diameter - d).abs()));
    let like = like.cloned().unwrap_or_default();
    let of = like.diameter.max(0.1);
    let round = |v: f64, to: f64| ((v / to).round() * to).max(to);
    let spindle = round(like.spindle * of / d, 10.0).min(20000.0);
    let by = spindle / like.spindle.max(1.0) * d / of;
    ToolDef {
        number: 1,
        name: String::new(),
        kind: ToolKind::Flat,
        diameter: d,
        feed: round(like.feed * by, 5.0),
        plunge: round(like.plunge * by, 5.0),
        spindle,
        stepdown: round(like.stepdown * d / of, 0.1),
        stepover: like.stepover,
        ..ToolDef::default()
    }
}

/// The widest a drill makes: what is wider is milled.
const DRILLED: f64 = 20.0;

/// Holes in the front that are not on the axis.
fn front(input: &Input, lie: &[Vec3; 4], library: &[ToolDef], done: &mut Done) -> Vec<Found> {
    let bodies = input.milled(None);
    let side = view(lie, None);
    let beside = |h: &nurbix_mesh::drill::Hole| {
        h.x.hypot(h.y) > 1e-3 && h.diameter <= DRILLED && h.top > -input.length + 1e-3
    };
    let all = holes(&bodies, &side, beside, &mut done.holes);
    sizes(all.iter().map(|h| h.diameter))
        .into_iter()
        .map(|d| Found {
            way: Way::Front,
            ops: vec![drilling(d, library)],
        })
        .collect()
}

fn sizes(all: impl Iterator<Item = f64>) -> Vec<f64> {
    let mut out: Vec<f64> = Vec::new();
    for d in all {
        if !out.iter().any(|o| (o - d).abs() < 0.02) {
            out.push(d);
        }
    }
    out.sort_by(f64::total_cmp);
    out
}

/// What there is to do round the work, in front of the chuck's jaws (`held`) and where this
/// clamping turned the outside (`to`).
fn round(
    input: &Input,
    lie: &[Vec3; 4],
    library: &[ToolDef],
    driven: &Driven,
    (held, to): (f64, f64),
    done: &mut Done,
) -> Vec<Found> {
    let bodies = input.milled(None);
    let (flats, rounds) = candidates(input, lie);
    let mut out: Vec<Found> = Vec::new();
    // flat faces, the same done at every angle it is there
    let high = input.ends[0].radius();
    let mut by_front: Option<f64> = None;
    let mills: Vec<&ToolDef> = (library.iter().filter(|t| t.kind == ToolKind::Flat)).collect();
    for c in flats {
        let side = view(lie, Some(c));
        let part = side.mesh(&input.mesh());
        let top = part.bounds().map_or(0.0, |b| b.1.z);
        for f in job_slots::level(&bodies, &job::placement(&side)) {
            let at = side.from(Vec3::new(f.middle[0], f.middle[1], f.z));
            if f.z <= 0.0 || done.flats.iter().any(|p| (*p - at).length() < 1e-3) {
                continue;
            }
            // (walls of slots look across them, at the other wall)
            if !job_slots::open(&part, &f) {
                continue;
            }
            let reach = |t: &ToolDef| t.flute <= 0.0 || t.flute >= high - f.z;
            let lo = f.x[0];
            // (in one way along its middle, in front of the jaws and where the bar is turned)
            let fits = |t: &ToolDef| {
                let s = job_slots::fits(&part, &f, t.diameter, true)?;
                let off = s.from[1].abs().max(s.to[1].abs());
                let low = s.from[0].min(s.to[0]) - 0.5 * t.diameter;
                let good = reach(t) && off <= driven.y + 1e-6 && low > held && lo >= to - 1e-6;
                good.then_some(s.rest)
            };
            let own = (mills.iter().copied().filter(|t| fits(t).is_some()))
                .min_by(|a, b| a.diameter.total_cmp(&b.diameter));
            let free = |t: &ToolDef| lo - 0.5 * t.diameter > held && lo >= to - 1e-6;
            // (none in the library: one as wide as the slot, or the next size over a flat face)
            let wide = (f.plain.then(|| (100.0 * f.size()[0]).round() / 100.0))
                .filter(|w| (1.0..=25.0).contains(w));
            let along = own.cloned().or_else(|| {
                (wide.into_iter().chain(MILLS))
                    .map(|d| mill_of(d, library))
                    .find(|t| fits(t).is_some())
            });
            // (a round tool leaves the corners where the face ends at a wall: better round the
            // face, or from the front, if that goes)
            let rest = along.as_ref().and_then(fits).unwrap_or(f64::INFINITY);
            let most = (0.9 * f.size()[0]).clamp(1.0, 16.0);
            let round = (mills.iter())
                .filter(|t| driven.y > 0.0 && t.diameter <= most && reach(t) && free(t))
                .max_by(|a, b| a.diameter.total_cmp(&b.diameter));
            let slots = |t| {
                let what = Milled::Slots {
                    stepdown: 1.0,
                    ramp: 3.0,
                };
                vec![(what, t, Depth::default())]
            };
            let ops = match (along, round) {
                (Some(t), _) if rest < 0.1 => slots(t),
                (_, Some(t)) => milling(t, Depth::Under { top: top - f.z }),
                _ if f.x[1] > -1e-3 => {
                    by_front = Some(by_front.map_or(lo, |z: f64| z.min(lo)));
                    continue;
                }
                (Some(t), _) => slots(t),
                _ => continue,
            };
            done.flats.push(at);
            let same = |o: &&mut Found| {
                o.ops.len() == ops.len()
                    && (o.ops.iter().zip(&ops)).all(|(a, b)| a.1 == b.1 && near(a.2, b.2))
                    && matches!(&o.way, Way::Side { .. })
            };
            match out.iter_mut().find(same) {
                Some(Found {
                    way: Way::Side { at },
                    ..
                }) => {
                    if !at.contains(&c) {
                        at.push(c);
                    }
                }
                _ => out.push(Found {
                    way: Way::Side { at: vec![c] },
                    ops,
                }),
            }
        }
    }
    if let Some(z) = by_front.filter(|z| *z >= to - 1e-6) {
        let deep = |t: &&&ToolDef| t.flute <= 0.0 || t.flute >= -z;
        let most = (1.2 * input.ends[0].radius()).clamp(3.0, 16.0);
        let fit = (mills.iter().filter(deep).filter(|t| t.diameter <= most))
            .max_by(|a, b| a.diameter.total_cmp(&b.diameter));
        if let Some(t) = fit {
            out.push(Found {
                way: Way::Front,
                ops: milling(t, Depth::Under { top: -z }),
            });
        }
    }
    // holes across the axis, one operation for each size
    let mut by: Vec<(f64, Vec<f64>)> = Vec::new();
    for c in rounds {
        let side = view(lie, Some(c));
        let takes = |h: &nurbix_mesh::drill::Hole| {
            let r = 0.5 * h.diameter;
            h.diameter <= DRILLED
                && h.y.abs() <= driven.y + 1e-6
                && h.top > 0.0
                && h.x - r > held
                && h.x - r >= to - 1e-6
        };
        for h in holes(&bodies, &side, takes, &mut done.holes) {
            match by.iter_mut().find(|b| (b.0 - h.diameter).abs() < 0.02) {
                Some(b) => {
                    if !b.1.contains(&c) {
                        b.1.push(c);
                    }
                }
                None => by.push((h.diameter, vec![c])),
            }
        }
    }
    by.sort_by(|a, b| a.0.total_cmp(&b.0));
    out.extend(by.into_iter().map(|(d, at)| Found {
        way: Way::Side { at },
        ops: vec![drilling(d, library)],
    }));
    out
}

fn near(a: Depth, b: Depth) -> bool {
    match (a, b) {
        (Depth::Under { top: a }, Depth::Under { top: b }) => (a - b).abs() < 1e-3,
        (a, b) => a == b,
    }
}

/// Roughed and finished by one mill.
fn milling(t: &ToolDef, depth: Depth) -> Vec<(Milled, ToolDef, Depth)> {
    let wanted = |w: &Milled| matches!(w, Milled::Rough { .. } | Milled::Walls { .. });
    (offered().into_iter().filter(wanted))
        .map(|w| (w, t.clone(), depth))
        .collect()
}

/// Whether the operation is a driven tool's that turned out to have nothing to do.
pub fn in_vain(op: &Op, made: &Result<Made, String>) -> bool {
    let What::Driven { mill, .. } = &op.what else {
        return false;
    };
    match made {
        Ok(m) => {
            let holes = matches!(
                mill.what,
                Milled::Holes {
                    which: Which::Fitting,
                    ..
                }
            );
            // (what a finishing cut takes may be less than the cells tell)
            let finish = matches!(mill.what, Milled::Walls { .. });
            !holes && !finish && m.report.removed < 0.05
        }
        Err(_) => true,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::lathe::{plan, programs, report, sound, suggest};
    use crate::lathe_tools::default_lathe_tools;
    use crate::thread::Thread;
    use crate::tooling::default_library;
    use nurbix_brep::primitives::{box_part, cylinder_part};
    use nurbix_brep::{boolean, Part};
    use nurbix_mesh::csg::BoolOp::Subtract;
    use nurbix_mesh::post::Dialect;

    fn at(x: f64, y: f64, z: f64) -> Xform {
        Xform::translation(Vec3::new(x, y, z))
    }

    /// Z laid along X, as holes across the axis lie.
    fn lying() -> Xform {
        Xform {
            r: [[0.0, 0.0, 1.0], [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0]],
            ..Xform::IDENTITY
        }
    }

    /// A shaft 30 across and 80 long along Z, its front at 80: `cuts` taken out of it.
    fn shaft(cuts: &[Part]) -> Input {
        let mut p = cylinder_part(15.0, 80.0);
        for c in cuts {
            p = boolean(&p, c, Subtract).unwrap();
        }
        Input::from_part(&p, &Xform::IDENTITY, &[]).unwrap()
    }

    /// A slot 6 wide and 24 long with round ends, its floor 11.5 from the axis, on top (+X).
    fn keyway() -> Vec<Part> {
        let end = |z: f64| {
            let c = cylinder_part(3.0, 10.0).transformed(&lying());
            c.transformed(&at(11.5, 0.0, z))
        };
        let mid = box_part(10.0, 6.0, 18.0).transformed(&at(11.5, -3.0, 33.0));
        vec![mid, end(33.0), end(51.0)]
    }

    fn with(y: f64) -> Job {
        let mut job = Job::default();
        job.machine.driven = Some(Driven { most: 6000.0, y });
        job
    }

    fn made(job: &Job, input: &Input) -> (Job, crate::lathe::Planned, String) {
        let (job, p) = suggest(job, input, &default_lathe_tools(), &default_library()).unwrap();
        let said = report(&job, input, &p).join("\n");
        (job, p, said)
    }

    #[test]
    fn a_keyway_a_cross_hole_and_holes_in_the_front_are_found_and_cut() {
        let mut cuts = keyway();
        let hole = cylinder_part(2.5, 40.0).transformed(&lying());
        cuts.push(hole.transformed(&at(-20.0, 0.0, 66.0)));
        for k in 0..3 {
            let a = (120.0 * f64::from(k)).to_radians();
            let c = cylinder_part(1.65, 12.0);
            cuts.push(c.transformed(&at(9.0 * a.cos(), 9.0 * a.sin(), 70.0)));
        }
        let input = shaft(&cuts);
        let (job, p, said) = made(&with(0.0), &input);
        assert!(sound(&p), "{said}");
        let names: Vec<String> = job.setups[0].ops.iter().map(Op::title).collect();
        // all of it on the bar, before the part comes off
        assert_eq!(
            names[2..],
            [
                "Holes, from the front",
                "Slots and narrow flats, from the side",
                "Holes, from the side",
                "Parting off"
            ],
            "{said}"
        );
        let removed = |k: usize| p.setups[0].ops[k].made.as_ref().unwrap().report.removed;
        // the keyway: what stands over its floor under the round of the shaft
        let over = |y: f64| (15.0_f64 * 15.0 - y * y).sqrt() - 11.5;
        let across: f64 = (0..60)
            .map(|k| 0.1 * over(-2.95 + 0.1 * f64::from(k)))
            .sum();
        let want = 24.0 * across - (4.0 - std::f64::consts::PI) * 9.0 * over(2.7);
        assert!(
            (removed(3) - want).abs() < 0.03 * want,
            "{} {want}",
            removed(3)
        );
        // three holes with the cone of the drill left at their ends
        let hole = std::f64::consts::PI * 1.65_f64.powi(2) * (10.0 - 2.0 * 0.99 / 3.0);
        assert!(
            (removed(2) - 3.0 * hole).abs() < 0.04 * removed(2),
            "{} {hole}",
            removed(2)
        );
        // the keyway and the hole stand at the same angle; the hole goes through from there
        let turn = |k: usize| match &job.setups[0].ops[k].what {
            What::Driven {
                way: Way::Side { at },
                ..
            } => at.clone(),
            _ => Vec::new(),
        };
        assert_eq!((turn(3), turn(4)), (vec![90.0], vec![90.0]), "{said}");
        for d in [Dialect::HaasLathe, Dialect::FanucLathe] {
            let mut job = job.clone();
            job.output.controller = d.key().into();
            let all = programs(&job, &p, "shaft").unwrap();
            let post = job.output.post().unwrap();
            let t = nurbix_mesh::turn_post::write(&all[0], &post).unwrap();
            assert!(t.contains("G00 C90.") && t.contains("G19"), "{t}");
            assert!(!t.contains("G112") && !t.contains("G12.1"), "{t}");
        }
        // a job survives its file
        let text = serde_json::to_string(&job).unwrap();
        assert_eq!(serde_json::from_str::<Job>(&text).unwrap(), job);
    }

    /// What lies outside a hexagon 24 across its flats, 12 from the front.
    fn outside_a_hexagon() -> Vec<Part> {
        (0..6)
            .map(|k| {
                let a = f64::from(60 * k).to_radians();
                let turn = Xform {
                    r: [
                        [a.cos(), -a.sin(), 0.0],
                        [a.sin(), a.cos(), 0.0],
                        [0.0, 0.0, 1.0],
                    ],
                    ..Xform::IDENTITY
                };
                box_part(10.0, 40.0, 20.0)
                    .transformed(&at(12.0, -20.0, 68.0))
                    .transformed(&turn)
            })
            .collect()
    }

    fn flat(x: f64) -> Part {
        box_part(20.0, 40.0, 20.0).transformed(&at(x, -20.0, 68.0))
    }

    #[test]
    fn a_hexagon_and_a_wide_flat_are_cut_the_way_the_machine_can() {
        for (cuts, y, want, much) in [
            (
                outside_a_hexagon(),
                0.0,
                "Walls and floors, from the front",
                1252.0,
            ),
            (
                outside_a_hexagon(),
                40.0,
                "Slots and narrow flats, from the side",
                1252.0,
            ),
            (
                vec![flat(5.0)],
                0.0,
                "Walls and floors, from the front",
                2475.0,
            ),
            (
                vec![flat(5.0)],
                40.0,
                "Slots and narrow flats, from the side",
                2475.0,
            ),
        ] {
            let input = shaft(&cuts);
            let (job, p, said) = made(&with(y), &input);
            assert!(sound(&p) && said.contains(want), "Y {y}\n{said}");
            assert!(said.contains("cut: nothing is left"), "Y {y}\n{said}");
            let driven = p.setups[0].ops.iter().flat_map(|o| &o.made);
            let removed: f64 = (driven.filter(|m| m.driven.is_some()))
                .map(|m| m.report.removed)
                .sum();
            assert!(
                (removed - much).abs() < 0.03 * much,
                "Y {y}: {removed}\n{said}"
            );
            // the same again when it is worked out from what was suggested
            let again = plan(&job, &input).unwrap();
            assert!(sound(&again) && (again.seconds - p.seconds).abs() < 1e-6);
        }
    }

    #[test]
    fn the_grooves_of_a_thread_are_not_looked_at() {
        // one turn of a thread, as a ring too narrow for any tool
        let ring = |r: f64| cylinder_part(r, 1.0).transformed(&at(0.0, 0.0, 70.0));
        let p = boolean(&cylinder_part(15.0, 80.0), &ring(20.0), Subtract).unwrap();
        let p = boolean(&p, &ring(13.6), nurbix_mesh::csg::BoolOp::Union).unwrap();
        let flat = box_part(10.0, 40.0, 12.0).transformed(&at(12.0, -20.0, 20.0));
        let p = boolean(&p, &flat, Subtract).unwrap();
        let thread = Thread {
            start: [0.0, 0.0, 80.0],
            dir: [0.0, 0.0, -1.0],
            x: [1.0, 0.0, 0.0],
            radius: 15.0,
            major: 30.0,
            pitch: 2.5,
            length: 20.0,
            external: true,
            height: 20.0,
        };
        for (threads, seen) in [(vec![], true), (vec![thread], false)] {
            let input = Input::from_part(&p, &Xform::IDENTITY, &threads).unwrap();
            assert_eq!(input.threads.len(), threads.len());
            let (_, p, said) = made(&with(20.0), &input);
            let (thick, ..) = p
                .setups
                .last()
                .unwrap()
                .over
                .unwrap_or_else(|| panic!("{said}"));
            // (a ring 1 wide is half of that thick)
            assert!(
                if seen { thick > 0.4 } else { thick < 0.3 },
                "{thick}\n{said}"
            );
        }
    }

    #[test]
    fn flats_on_a_collar_are_its_highest_faces_and_cut_all_the_same() {
        // (looked at square to a flat nothing of the part stands higher)
        let collar = cylinder_part(18.0, 10.0).transformed(&at(0.0, 0.0, 40.0));
        let mut p = boolean(
            &cylinder_part(12.0, 80.0),
            &collar,
            nurbix_mesh::csg::BoolOp::Union,
        )
        .unwrap();
        for x in [15.0, -25.0] {
            let side = box_part(10.0, 40.0, 12.0).transformed(&at(x, -20.0, 39.0));
            p = boolean(&p, &side, Subtract).unwrap();
        }
        let input = Input::from_part(&p, &Xform::IDENTITY, &[]).unwrap();
        let (job, p, said) = made(&with(0.0), &input);
        // (the nose of the finishing insert is round: 0.2 mm in the corner of the collar)
        let (thick, ..) = p.setups.last().unwrap().most_left();
        assert!(sound(&p) && thick < 0.3, "{said}");
        let ways: Vec<&Way> = (job.setups.iter().flat_map(|s| &s.ops))
            .filter_map(|o| match &o.what {
                What::Driven { way, .. } => Some(way),
                _ => None,
            })
            .collect();
        assert!(
            matches!(ways[..], [Way::Side { at }] if at.len() == 2),
            "{ways:?}\n{said}"
        );
    }

    #[test]
    fn what_was_cut_is_known_in_the_next_clamping() {
        // a hole across near the back, which only the second clamping of a sawn bar reaches
        let hole = cylinder_part(2.5, 40.0).transformed(&lying());
        let mut cuts = vec![hole.transformed(&at(-20.0, 0.0, 10.0))];
        cuts.extend(keyway());
        let input = shaft(&cuts);
        let mut job = with(0.0);
        job.blank.sawn = true;
        let (job, p, said) = made(&job, &input);
        assert_eq!(p.setups.len(), 2, "{said}");
        let drives = |k: usize| {
            let all = job.setups[k].ops.iter();
            all.filter(|o| matches!(o.what, What::Driven { .. }))
                .count()
        };
        assert_eq!((drives(0), drives(1)), (1, 1), "{said}");
        assert!(
            sound(&p) && p.setups[1].notes.iter().any(|n| n.contains("C0")),
            "{said}"
        );
        assert!(p.setups[1].began.is_some() && p.setups[0].began.is_none());
        assert!(said.contains("cut: nothing is left"), "{said}");
    }

    #[test]
    fn what_cannot_be_is_said() {
        let input = shaft(&[flat(5.0)]);
        let (job, _, _) = made(&with(40.0), &input);
        let k = (job.setups[0].ops.iter())
            .position(|o| matches!(o.what, What::Driven { .. }))
            .unwrap();
        let why = |job: &Job| {
            let p = plan(job, &input).unwrap();
            match &p.setups[0].ops[k].made {
                Ok(m) => m.troubles.join("; "),
                Err(e) => e.clone(),
            }
        };
        assert_eq!(why(&job), "");
        let mut none = job.clone();
        none.machine.driven = None;
        assert!(why(&none).contains("no driven tools"), "{}", why(&none));
        // across the axis without the axis for it
        let mut still = job.clone();
        still.machine.driven = Some(Driven {
            most: 6000.0,
            y: 0.0,
        });
        assert!(why(&still).contains("Y axis"), "{}", why(&still));
        let mut slow = job.clone();
        slow.machine.driven = Some(Driven {
            most: 500.0,
            y: 40.0,
        });
        assert!(why(&slow).contains("turns a minute"), "{}", why(&slow));
        // one tool both ways
        let mut both = job.clone();
        let mut op = both.setups[0].ops[k].clone();
        if let What::Driven { way, .. } = &mut op.what {
            *way = Way::Front;
        }
        both.setups[0].ops.insert(k + 1, op);
        assert!(why(&both).contains("points one way"), "{}", why(&both));
        // (which a new operation never asks for)
        let t = job.mills[0].clone();
        let mut more = job.clone();
        assert_eq!(more.with_mill(&t, &Way::Side { at: vec![0.0] }), t.number);
        assert_ne!(more.with_mill(&t, &Way::Front), t.number);
        // where the chuck is
        let mut held = job.clone();
        held.setups[0].held = -11.0;
        assert!(why(&held).contains("chuck"), "{}", why(&held));
    }
}
