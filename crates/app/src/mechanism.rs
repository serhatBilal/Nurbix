//! The motion of an assembly under motors, gravity, loads, springs and friction: what the
//! project keeps of it ([`Study`]), the mechanism made of its bodies and mates, and what comes
//! out: places, speeds, the forces in the joints, the torque and the power of the motors.
//!
//! What has mates moves (a component as one); what has none stands still. A mate holds what it
//! holds when mates are solved: a hinge turns, a slider slides, and so on; a body held by one
//! face-on-face mate alone lies where it lies. Couplings hand on their force where the teeth or
//! the belt are, so that the shafts' bearings feel it. Bodies do not touch one another: only
//! mates, couplings and the limits of joints hold them.

use crate::assembly::{place, placed};
use crate::expr;
use crate::i18n::{tf, tr};
use crate::model::{mated_units, outward, perp, unit_or};
use crate::model::{Body, BuiltCache, Coupling, MateKind, NO_MATERIAL};
use nurbix_brep::Xform;
use nurbix_dynamics as dynamics;
use nurbix_dynamics::{Drive, Freedom, Hands, Joint, Law, Mark, Mechanism, Run, Solid, Tie, Way};
use nurbix_nurbs::Vec3;
use serde::{Deserialize, Serialize};
use std::collections::HashMap;
use std::sync::Arc;

/// Millimetres to metres.
const MM: f64 = 1e-3;
/// Turns a minute to radians a second.
const RPM: f64 = std::f64::consts::TAU / 60.0;
/// The density a body without a material is taken to have (steel, g/mm³).
const STEEL: f64 = 7.85e-3;

/// How a joint is driven. Turns are in degrees and turns a minute, slides in mm and mm/s,
/// efforts in N·m and N; formulas are of `t`, the seconds gone by (an effort's also of `x`, the
/// joint's value, and `v`, its speed) and may use the project's parameters.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case", tag = "motor")]
pub enum Motor {
    /// Nothing drives it.
    #[default]
    Free,
    /// It stays as it is.
    Held,
    /// One speed, run up to evenly within some seconds.
    Speed { speed: f64, within: f64 },
    /// Smoothly from place to place: `[seconds, value]`.
    Through { points: Vec<[f64; 2]> },
    /// Its speed by a formula.
    SpeedBy { formula: String },
    /// Its value by a formula.
    PlaceBy { formula: String },
    /// A torque or a force by a formula.
    Effort { formula: String },
}

impl Motor {
    pub fn all() -> [Motor; 7] {
        [
            Motor::Free,
            Motor::Held,
            Motor::Speed {
                speed: 60.0,
                within: 0.2,
            },
            Motor::Through {
                points: vec![[0.0, 0.0], [1.0, 90.0]],
            },
            Motor::SpeedBy {
                formula: "60*sin(360*t)".into(),
            },
            Motor::PlaceBy {
                formula: "30*sin(360*t)".into(),
            },
            Motor::Effort {
                formula: "1".into(),
            },
        ]
    }

    pub fn label(&self) -> &'static str {
        match self {
            Motor::Free => "Nothing: it moves freely",
            Motor::Held => "Held where it is",
            Motor::Speed { .. } => "A motor at one speed",
            Motor::Through { .. } => "A motor through places",
            Motor::SpeedBy { .. } => "Speed by a formula",
            Motor::PlaceBy { .. } => "Place by a formula",
            Motor::Effort { .. } => "Torque or force by a formula",
        }
    }
}

/// What is told of one joint: a mate of a body.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Use {
    pub body: u64,
    pub mate: usize,
    #[serde(flatten)]
    pub motor: Motor,
    /// A torque (N·m) or a force (N) that always works against the motion: a brake, a load.
    #[serde(skip_serializing_if = "is_zero")]
    pub brake: f64,
    /// Friction by the load on the joint: the coefficient, and the diameter it works at (mm;
    /// of no matter for a slide).
    #[serde(skip_serializing_if = "is_zero")]
    pub friction: f64,
    #[serde(skip_serializing_if = "is_zero")]
    pub across: f64,
    /// Against the motion by its speed: N·m for each turn a minute, N for each mm/s.
    #[serde(skip_serializing_if = "is_zero")]
    pub damping: f64,
    /// A spring: N·m for each degree or N for each mm, and the value it is slack at.
    #[serde(skip_serializing_if = "is_zero")]
    pub spring: f64,
    #[serde(skip_serializing_if = "is_zero")]
    pub slack: f64,
    /// How much of its speed comes back from the mate's limits.
    #[serde(skip_serializing_if = "is_zero")]
    pub bounce: f64,
    /// Couplings: the teeth's pressure and helix angle (degrees; positive where the leader's
    /// teeth, or the pinion's, are right-handed), and the force a belt is put on with (N).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub pressure: Option<f64>,
    #[serde(skip_serializing_if = "is_zero")]
    pub helix: f64,
    #[serde(skip_serializing_if = "is_zero")]
    pub tension: f64,
}

fn is_zero(v: &f64) -> bool {
    *v == 0.0
}

/// A force (N) or a torque (N·m) on a body.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Force {
    pub body: u64,
    /// Where it acts and which way it goes, in the body's own frame.
    pub at: [f64; 3],
    pub dir: [f64; 3],
    #[serde(default)]
    pub torque: bool,
    /// Whether its direction turns with the body.
    #[serde(default)]
    pub turns: bool,
    /// How much, by `t`.
    pub size: String,
}

/// A spring between two bodies.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Link {
    pub bodies: [u64; 2],
    /// Its ends, each in its body's own frame.
    pub at: [[f64; 3]; 2],
    /// N for each mm.
    pub stiffness: f64,
    /// N for each mm/s.
    #[serde(default)]
    pub damping: f64,
    /// Its length without a load (mm); 0 for as long as it is at the start.
    #[serde(default)]
    pub length: f64,
}

/// The motion to be worked out.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Study {
    pub seconds: f64,
    /// Moments kept for each second.
    pub rate: f64,
    /// m/s².
    pub gravity: [f64; 3],
    pub joints: Vec<Use>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub forces: Vec<Force>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub springs: Vec<Link>,
}

impl Default for Study {
    fn default() -> Self {
        Study {
            seconds: 2.0,
            rate: 100.0,
            gravity: [0.0, 0.0, -9.81],
            joints: Vec::new(),
            forces: Vec::new(),
            springs: Vec::new(),
        }
    }
}

impl Study {
    pub fn of(&self, body: u64, mate: usize) -> Option<&Use> {
        self.joints
            .iter()
            .find(|j| (j.body, j.mate) == (body, mate))
    }

    /// The settings of a joint, made when there are none yet.
    pub fn of_mut(&mut self, body: u64, mate: usize) -> &mut Use {
        let k = match (self.joints.iter()).position(|j| (j.body, j.mate) == (body, mate)) {
            Some(k) => k,
            None => {
                self.joints.push(Use {
                    body,
                    mate,
                    ..Use::default()
                });
                self.joints.len() - 1
            }
        };
        &mut self.joints[k]
    }

    /// Without what says nothing, or speaks of bodies and mates that are gone.
    pub fn tidy(&mut self, bodies: &[Body]) {
        let there = |id: u64| bodies.iter().find(|b| b.id == id);
        self.joints.retain(|j| {
            let bare = Use {
                body: j.body,
                mate: j.mate,
                ..Use::default()
            };
            *j != bare && there(j.body).is_some_and(|b| j.mate < b.mates.len())
        });
        self.forces.retain(|f| there(f.body).is_some());
        self.springs
            .retain(|s| s.bodies.iter().all(|b| there(*b).is_some()));
    }

    pub fn frames(&self) -> usize {
        ((self.seconds * self.rate).round() as usize).clamp(1, 20_000)
    }
}

/// A joint of the mechanism, as results name it.
#[derive(Clone, Debug)]
pub struct Named {
    pub body: u64,
    pub mate: usize,
    pub name: String,
    /// Which way its freedom goes, if it has one, and the number of that.
    pub way: Option<Way>,
    pub freedom: Option<usize>,
    /// The direction loads are split by: along it and across.
    dir: Vec3,
}

/// The mechanism made of an assembly.
pub struct Made {
    pub mechanism: Mechanism,
    pub joints: Vec<Named>,
    pub couples: Vec<String>,
    /// Which bodies each of its solids is, and the body it is called by.
    pub solids: Vec<(Vec<u64>, String)>,
    pub notes: Vec<String>,
}

/// Whether a hinge or a slider has no way to go: its limits are one and the same, as what is
/// put on a shaft (a key, a bearing) is held.
fn stands(m: &crate::model::Mate) -> bool {
    matches!(m.kind, MateKind::Revolute | MateKind::Slider)
        && m.follow.is_none()
        && m.limits.is_some_and(|[a, b]| (a - b).abs() < 1e-9)
}

/// Whether a mate has a freedom that can be driven here, and which.
pub fn way_of(b: &Body, mate: usize) -> Option<Way> {
    let m = b.mates.get(mate)?;
    (!stands(m)).then(|| kind_way(m.kind))?
}

fn kind_way(kind: MateKind) -> Option<Way> {
    match kind {
        MateKind::Revolute | MateKind::Axis => Some(Way::Turn),
        MateKind::Slider => Some(Way::Slide),
        _ => None,
    }
}

/// What a joint is called: its body, and what holds it to what.
pub fn joint_name(bodies: &[Body], b: &Body, mate: usize) -> String {
    let m = &b.mates[mate];
    let to = bodies.iter().find(|b| b.id == m.to);
    let to = to.map_or("?", |b| b.name.as_str());
    let kind = tr(m.kind.label());
    let same = b.mates[..mate]
        .iter()
        .filter(|o| o.to == m.to && o.kind == m.kind);
    match same.count() {
        0 => format!("{} – {to} ({kind})", b.name),
        n => format!("{} – {to} ({kind} {})", b.name, n + 1),
    }
}

type Vars = HashMap<String, f64>;

/// A formula of `names`, tried at once: what it gives is a number, or it is none.
fn formula(
    text: &str,
    names: &'static [&'static str],
    vars: &Vars,
) -> Result<impl Fn(&[f64]) -> f64 + Send + Sync + 'static, String> {
    let (text, mut vars) = (text.to_string(), vars.clone());
    for n in names {
        vars.insert(n.to_string(), 0.0);
    }
    if let Err(e) = expr::eval(&text, &vars) {
        // (it may only be without a value at the very start)
        vars.insert(names[0].into(), 1e-3);
        expr::eval(&text, &vars).map_err(|_| format!("'{text}': {e}"))?;
    }
    let vars = std::sync::Mutex::new(vars);
    Ok(move |at: &[f64]| {
        let mut vars = vars.lock().unwrap_or_else(|e| e.into_inner());
        for (n, v) in names.iter().zip(at) {
            vars.insert(n.to_string(), *v);
        }
        expr::eval(&text, &vars).unwrap_or(f64::NAN)
    })
}

/// A formula of `t` in units of `unit`.
fn over_time(text: &str, unit: f64, start: f64, vars: &Vars) -> Result<Law, String> {
    let text = text.trim();
    if let Ok(v) = text.parse::<f64>() {
        return Ok(Law::Constant(start + v * unit));
    }
    let f = formula(text, &["t"], vars)?;
    Ok(Law::Formula(Arc::new(move |t| start + unit * f(&[t]))))
}

/// The mechanism of the bodies as they stand. `vars` are the project's parameters.
pub fn build(
    study: &Study,
    bodies: &[Body],
    cache: &BuiltCache,
    vars: &Vars,
) -> Result<Made, String> {
    let units: Vec<Vec<usize>> = mated_units(bodies)
        .into_iter()
        .filter(|u| {
            let there = |id: u64| bodies.iter().any(|b| b.id == id);
            (outward(bodies, u).iter()).any(|(i, k)| there(bodies[*i].mates[*k].to))
        })
        .collect();
    if units.is_empty() {
        return Err("nothing can move: no body has a mate".into());
    }
    let mut on: HashMap<u64, usize> = HashMap::new();
    for (u, unit) in units.iter().enumerate() {
        on.extend(unit.iter().map(|i| (bodies[*i].id, u)));
    }
    let mut notes = Vec::new();
    // what they weigh
    let mut plain: Vec<&str> = Vec::new();
    let mut solids = Vec::new();
    let mut mech = Mechanism {
        gravity: v3(study.gravity),
        ..Mechanism::default()
    };
    for unit in &units {
        let mut sum = Weight::default();
        for &i in unit {
            let b = &bodies[i];
            let Some(built) = cache.get(b.id) else {
                continue;
            };
            let m = built.measures();
            let (Some(c), Some(inertia)) = (m.centroid, m.inertia) else {
                continue;
            };
            if m.volume <= 0.0 {
                continue;
            }
            let density = match b.density == NO_MATERIAL {
                true => {
                    plain.push(&b.name);
                    STEEL
                }
                false => b.density,
            };
            let w = b.world_xform();
            // g/mm³ to kg, g·mm² to kg·m²
            let mass = m.volume * w.s.powi(3) * density * 1e-3;
            let k = w.s.powi(5) * density * 1e-9;
            let turned = turned(&w.r, &inertia);
            sum.add(mass, w.point(c) * MM, &turned.map(|r| r.map(|v| v * k)));
        }
        let name = named(bodies, unit);
        if sum.mass <= 0.0 {
            return Err(format!("'{name}' has no volume, so it weighs nothing"));
        }
        mech.solids.push(sum.solid());
        solids.push((unit.iter().map(|&i| bodies[i].id).collect(), name));
    }
    if !plain.is_empty() {
        plain.sort_unstable();
        plain.dedup();
        let more = plain.len().saturating_sub(4);
        let list = plain[..plain.len().min(4)].join(", ");
        notes.push(match more {
            0 => tf!("No material is chosen for {}: taken as steel.", list),
            _ => tf!(
                "No material is chosen for {} and {} more: taken as steel.",
                list,
                more
            ),
        });
    }
    // the mates
    let mut joints: Vec<Named> = Vec::new();
    let mut own_at: HashMap<(u64, usize), usize> = HashMap::new();
    for unit in &units {
        let all = outward(bodies, unit);
        for &(i, k) in &all {
            let (b, m) = (&bodies[i], &bodies[i].mates[k]);
            let Some(anchor) = bodies.iter().find(|a| a.id == m.to) else {
                continue;
            };
            let (w, aw) = (b.world_xform(), anchor.world_xform());
            let own = (w.point(v3(m.origin)) * MM, unit_or(w.dir(v3(m.dir))));
            let ad = unit_or(aw.dir(v3(m.to_dir)));
            let up = unit_or(aw.dir(perp(v3(m.to_dir))));
            let mark = |on: Option<usize>, at: Vec3, dir: Vec3| Mark { on, at, dir, up };
            let mut to_at = aw.point(v3(m.to_origin)) * MM;
            let gap = m.held_gap() * MM;
            let alone = all.len() == 1;
            let coupled = m.follow.as_ref().filter(|f| f.sets_along(m.kind));
            let ties = match m.kind {
                MateKind::Face | MateKind::Flush if alone => {
                    to_at = own.0;
                    vec![Tie::Point, Tie::Parallel, Tie::Turn]
                }
                MateKind::Face | MateKind::Flush => vec![Tie::OnPlane(gap), Tie::Parallel],
                MateKind::Axis if alone => {
                    to_at = own.0;
                    vec![Tie::Point, Tie::Parallel]
                }
                MateKind::Axis if gap == 0.0 => vec![Tie::OnLine, Tie::Parallel],
                MateKind::Axis => vec![Tie::Around(gap.abs()), Tie::Parallel],
                MateKind::Angle => {
                    let cos = m.held_gap().to_radians().cos();
                    match cos.abs() > 1.0 - 1e-9 {
                        true => vec![Tie::Parallel],
                        false => vec![Tie::Lean(cos)],
                    }
                }
                MateKind::Slider | MateKind::Revolute if alone && stands(m) => {
                    to_at = own.0;
                    vec![Tie::Point, Tie::Parallel, Tie::Turn]
                }
                MateKind::Slider if alone && m.twist.is_some() => {
                    vec![Tie::OnLine, Tie::Parallel, Tie::Turn]
                }
                MateKind::Slider => vec![Tie::OnLine, Tie::Parallel],
                MateKind::Revolute if coupled.is_some() => vec![Tie::OnLine, Tie::Parallel],
                MateKind::Revolute => {
                    to_at = own.0;
                    vec![Tie::Point, Tie::Parallel]
                }
                MateKind::Ball => vec![Tie::Point],
                MateKind::Parallel => vec![Tie::Parallel],
                MateKind::Perpendicular => vec![Tie::Lean(0.0)],
                MateKind::Tangent => vec![Tie::Lean(0.0), Tie::OnPlane(gap)],
                MateKind::TangentPlane => vec![Tie::Lean(0.0), Tie::PlaneOn(gap)],
                MateKind::PointPlane => vec![Tie::OnPlane(gap)],
                MateKind::PlanePoint => vec![Tie::PlaneOn(gap)],
                MateKind::PointLine | MateKind::LinePoint => vec![Tie::OnLine],
                MateKind::TangentAxis => vec![Tie::Around(gap.abs()), Tie::Parallel],
                MateKind::Path | MateKind::Cam | MateKind::CamFlat => {
                    return Err(tf!(
                        "{}: what runs along a path or on a cam cannot be simulated",
                        b.name
                    ));
                }
            };
            own_at.insert((b.id, k), joints.len());
            joints.push(Named {
                body: b.id,
                mate: k,
                name: joint_name(bodies, b, k),
                // (one of several mates: its limits hold it, there is no saying it is fixed)
                way: if alone {
                    way_of(b, k)
                } else {
                    kind_way(m.kind)
                },
                freedom: None,
                dir: ad,
            });
            let (own, to) = (
                mark(on.get(&b.id).copied(), own.0, own.1),
                mark(on.get(&anchor.id).copied(), to_at, ad),
            );
            // (a line through a point: the other way round it is a point on a line)
            let (own, to) = match m.kind {
                MateKind::LinePoint => (to, own),
                _ => (own, to),
            };
            mech.joints.push(Joint { own, to, ties });
        }
    }
    // the freedoms
    for (j, n) in joints.iter_mut().enumerate() {
        let Some(way) = n.way else { continue };
        n.freedom = Some(mech.freedoms.len());
        let b = bodies.iter().find(|b| b.id == n.body);
        let m = b.and_then(|b| b.mates.get(n.mate)).ok_or("no such mate")?;
        let has = matches!(m.kind, MateKind::Revolute | MateKind::Slider);
        // what makes the kernel's measure of the joint's value and of its speed
        let (unit, pace) = match way {
            Way::Turn => (1f64.to_radians(), RPM),
            Way::Slide => (MM, MM),
        };
        let start = if has { m.gap * unit } else { 0.0 };
        let mut f = Freedom {
            start,
            ends: m
                .limits
                .filter(|_| has)
                .map(|[a, b]| [a.min(b) * unit, a.max(b) * unit]),
            ..Freedom::new(j, way)
        };
        if let Some(u) = study.of(n.body, n.mate) {
            let wrong = |e: String| format!("{}: {e}", n.name);
            f.drive = match &u.motor {
                Motor::Free | Motor::Effort { .. } => Drive::None,
                Motor::Held => Drive::Place(Law::Constant(start)),
                Motor::Speed { speed, within } if *within > 0.0 => {
                    Drive::Speed(Law::Table(vec![[0.0, 0.0], [*within, speed * pace]]))
                }
                Motor::Speed { speed, .. } => Drive::Speed(Law::Constant(speed * pace)),
                Motor::Through { points } => {
                    let mut p: Vec<[f64; 2]> = points.iter().map(|p| [p[0], p[1] * unit]).collect();
                    p.sort_by(|a, b| a[0].total_cmp(&b[0]));
                    if p.len() < 2 || p.windows(2).any(|w| w[1][0] - w[0][0] < 1e-6) {
                        return Err(wrong(
                            "a motor through places needs two at least, at different times".into(),
                        ));
                    }
                    if (p[0][1] - start).abs() > 1e-6 * (1.0 + start.abs()) {
                        // (from where it stands, by as much as they say)
                        let by = start - p[0][1];
                        p.iter_mut().for_each(|p| p[1] += by);
                    }
                    Drive::Place(Law::Smooth(p))
                }
                Motor::SpeedBy { formula } => {
                    Drive::Speed(over_time(formula, pace, 0.0, vars).map_err(wrong)?)
                }
                Motor::PlaceBy { formula } => {
                    let g = self::formula(formula, &["t"], vars).map_err(wrong)?;
                    // (from where it stands, too)
                    let by = start - g(&[0.0]) * unit;
                    if !by.is_finite() {
                        return Err(wrong("the formula gives no number at the start".into()));
                    }
                    Drive::Place(Law::Formula(Arc::new(move |t| g(&[t]) * unit + by)))
                }
            };
            if let Motor::Effort { formula: text } = &u.motor {
                let g = formula(text, &["t", "x", "v"], vars).map_err(wrong)?;
                f.effort = Some(Arc::new(move |t, x, v| g(&[t, x / unit, v / pace])));
            }
            f.grip = u.brake.max(0.0);
            f.rub = (u.friction > 0.0).then(|| match way {
                Way::Turn => (u.friction, 0.5 * u.across.max(0.0) * MM),
                Way::Slide => (u.friction, 1.0),
            });
            f.drag = u.damping.max(0.0) / pace;
            // (an effort for each degree or mm)
            f.spring = (u.spring > 0.0).then(|| (u.spring / unit, u.slack * unit));
            f.bounce = u.bounce.clamp(0.0, 1.0);
            if u.friction > 0.0 && way == Way::Turn && u.across <= 0.0 {
                notes.push(tf!(
                    "{}: its friction needs the diameter it works at.",
                    n.name
                ));
            }
        }
        mech.freedoms.push(f);
    }
    // the couplings
    let mut couples = Vec::new();
    for j in 0..joints.len() {
        let n = joints[j].clone();
        let b = bodies.iter().find(|b| b.id == n.body);
        let Some(m) = b.and_then(|b| b.mates.get(n.mate)) else {
            continue;
        };
        let Some(f) = &m.follow else { continue };
        let lead = own_at.get(&(f.body, f.mate)).copied();
        let lead_body = bodies.iter().find(|b| b.id == f.body);
        let lead_kind = lead_body.and_then(|b| b.mates.get(f.mate)).map(|m| m.kind);
        let (Some(lead), Some(lead_kind)) = (lead, lead_kind) else {
            continue;
        };
        let Some(ratio) = f.ratio(lead_kind, m.kind) else {
            continue;
        };
        let follower = if f.sets_along(m.kind) {
            // a hinge that goes along its axis as it turns
            mech.freedoms.push(Freedom::new(j, Way::Slide));
            mech.freedoms.len() - 1
        } else {
            n.freedom.ok_or("no such mate")?
        };
        let leader = joints[lead].freedom.ok_or("no such mate")?;
        // values in degrees and mm to radians and metres
        let deg = 1f64.to_radians();
        let of = |k: usize| match mech.freedoms[k].way {
            Way::Turn => deg,
            Way::Slide => MM,
        };
        let ratio = ratio * of(follower) / of(leader);
        let u = study.of(n.body, n.mate);
        let pressure = u.and_then(|u| u.pressure).unwrap_or(20.0);
        let helix = u.map_or(0.0, |u| u.helix);
        if !(0.0..60.0).contains(&pressure) || helix.abs() >= 80.0 {
            return Err(format!("{}: these are no angles of teeth", n.name));
        }
        // the middle of the two bodies that touch
        let centre = |id: u64| {
            let b = bodies.iter().find(|b| b.id == id)?;
            let (lo, hi) = cache.get(id)?.bounds;
            Some(b.world_xform().point((lo + hi) * 0.5) * MM)
        };
        let mid = match (centre(f.body), centre(n.body)) {
            (Some(a), Some(b)) => (a + b) * 0.5,
            (a, b) => a.or(b).unwrap_or(Vec3::ZERO),
        };
        let hands = match f.kind {
            Coupling::Gear | Coupling::RackPinion => Hands::Teeth {
                mid,
                pressure: pressure.to_radians(),
                helix: helix.to_radians(),
            },
            Coupling::Belt => Hands::Belt {
                mid,
                radius: 0.5 * f.a * MM,
                tension: u.map_or(0.0, |u| u.tension.max(0.0)),
            },
            Coupling::Screw => Hands::Plain,
        };
        let (da, db) = (joints[lead].dir, n.dir);
        if f.kind == Coupling::Gear && da.cross(db).length() > 1e-6 {
            notes.push(tf!("{}: the shafts are not parallel, so their bearings are shown without the force of the teeth.", n.name));
        }
        couples.push(match lead_body {
            Some(a) => format!(
                "{}: {} → {}",
                tr(f.kind.label()),
                a.name,
                b.map_or("", |b| &b.name)
            ),
            None => tr(f.kind.label()).to_string(),
        });
        mech.couples.push(dynamics::Couple {
            leader,
            follower,
            ratio,
            hands,
        });
    }
    // loads and springs
    for (k, f) in study.forces.iter().enumerate() {
        let wrong = |e: String| tf!("load {}: {}", k + 1, e);
        let b = bodies.iter().find(|b| b.id == f.body);
        let b = b.ok_or_else(|| wrong("its body is gone".into()))?;
        let Some(&u) = on.get(&f.body) else {
            notes.push(tf!("The load on {} does nothing: it stands still.", b.name));
            continue;
        };
        let w = b.world_xform();
        let dir = w.dir(v3(f.dir));
        if dir.length() < 1e-9 {
            return Err(wrong("it has no direction".into()));
        }
        mech.loads.push(dynamics::Load {
            on: u,
            at: w.point(v3(f.at)) * MM,
            dir: unit_or(dir),
            turns: f.turns,
            torque: f.torque,
            size: over_time(&f.size, 1.0, 0.0, vars).map_err(wrong)?,
        });
    }
    for s in &study.springs {
        let mut ends = [(None, Vec3::ZERO); 2];
        for ((id, at), end) in s.bodies.iter().zip(s.at).zip(&mut ends) {
            let b = bodies.iter().find(|b| b.id == *id);
            let b = b.ok_or("a body of a spring is gone")?;
            *end = (on.get(id).copied(), b.world_xform().point(v3(at)) * MM);
        }
        let long = (ends[1].1 - ends[0].1).length();
        if long < 1e-9 {
            return Err("the two ends of a spring are at one place".into());
        }
        mech.springs.push(dynamics::Spring {
            ends,
            stiffness: s.stiffness.max(0.0) / MM,
            damping: s.damping.max(0.0) / MM,
            slack: if s.length > 0.0 { s.length * MM } else { long },
        });
    }
    Ok(Made {
        mechanism: mech,
        joints,
        couples,
        solids,
        notes,
    })
}

fn v3(a: [f64; 3]) -> Vec3 {
    Vec3::new(a[0], a[1], a[2])
}

/// What a unit is called: its one body, or the first of them.
fn named(bodies: &[Body], unit: &[usize]) -> String {
    let first = &bodies[unit[0]].name;
    match unit.len() {
        1 => first.clone(),
        n => format!("{first} +{}", n - 1),
    }
}

/// `R m Rᵀ`.
fn turned(r: &[[f64; 3]; 3], m: &[[f64; 3]; 3]) -> [[f64; 3]; 3] {
    let mut out = [[0.0; 3]; 3];
    for (i, row) in out.iter_mut().enumerate() {
        for (j, v) in row.iter_mut().enumerate() {
            for a in 0..3 {
                for b in 0..3 {
                    *v += r[i][a] * m[a][b] * r[j][b];
                }
            }
        }
    }
    out
}

/// Bodies that move as one, weighed together.
#[derive(Default)]
struct Weight {
    mass: f64,
    parts: Vec<(f64, Vec3, [[f64; 3]; 3])>,
}

impl Weight {
    fn add(&mut self, mass: f64, centre: Vec3, inertia: &[[f64; 3]; 3]) {
        self.mass += mass;
        self.parts.push((mass, centre, *inertia));
    }

    fn solid(&self) -> Solid {
        let sum = self.parts.iter().fold(Vec3::ZERO, |a, p| a + p.1 * p.0);
        let centre = sum * (1.0 / self.mass);
        let mut inertia = [[0.0; 3]; 3];
        for (mass, c, i) in &self.parts {
            let d = *c - centre;
            let (v, l) = ([d.x, d.y, d.z], d.dot(d));
            for a in 0..3 {
                for b in 0..3 {
                    let own = if a == b { l } else { 0.0 };
                    inertia[a][b] += i[a][b] + mass * (own - v[a] * v[b]);
                }
            }
        }
        Solid {
            mass: self.mass,
            inertia,
            centre,
        }
    }
}

/// One thing over time.
#[derive(Clone, Debug)]
pub struct Channel {
    pub name: &'static str,
    pub unit: &'static str,
    pub values: Vec<f64>,
}

/// What is told of one joint, coupling or body.
#[derive(Clone, Debug)]
pub struct Told {
    pub title: String,
    pub channels: Vec<Channel>,
}

/// The motion worked out.
pub struct Outcome {
    pub times: Vec<f64>,
    pub told: Vec<Told>,
    pub notes: Vec<String>,
    /// When and why it stopped before its time.
    pub stopped: Option<(f64, String)>,
    run: Run,
    solids: Vec<(Vec<u64>, String)>,
    mechanism: Mechanism,
}

/// A force as it is drawn: where (mm, in the world), how much (N), and whether it is a load.
pub struct Arrow {
    pub at: Vec3,
    pub force: Vec3,
    pub load: bool,
}

/// The motion of the bodies as the study has it. `told` hears how far it is.
pub fn work(
    study: &Study,
    bodies: &[Body],
    cache: &BuiltCache,
    vars: &Vars,
    told: &dyn Fn(f64),
) -> Result<Outcome, String> {
    if !(study.seconds > 0.0 && study.seconds <= 86_400.0) {
        return Err("the motion needs a time to run for".into());
    }
    let made = build(study, bodies, cache, vars)?;
    let run = dynamics::run(&made.mechanism, study.seconds, study.frames(), told)?;
    let mut notes = made.notes;
    if run.free == 0 {
        notes.push(tr("Its joints leave it no way to move.").into());
    }
    if run.twice > 0 {
        notes.push(tf!("Its joints hold {} things that others hold already (two bearings of one shaft do): such joints are taken to share their load evenly.", run.twice));
    }
    if run.astray > 1e-3 {
        notes.push(tf!(
            "The energy does not add up by {} %: take the figures with care.",
            (run.astray * 1000.0).round() / 10.0
        ));
    }
    let mut out = Outcome {
        times: run.moments.iter().map(|m| m.time).collect(),
        told: Vec::new(),
        notes,
        stopped: run.stopped.clone(),
        mechanism: made.mechanism,
        solids: made.solids,
        run,
    };
    out.told = out.tell(&made.joints, &made.couples);
    Ok(out)
}

impl Outcome {
    fn tell(&self, joints: &[Named], couples: &[String]) -> Vec<Told> {
        let mech = &self.mechanism;
        let moments = &self.run.moments;
        let over = |f: &dyn Fn(&dynamics::Moment) -> f64| moments.iter().map(f).collect::<Vec<_>>();
        let mut out = Vec::new();
        for (j, n) in joints.iter().enumerate() {
            let mut channels = Vec::new();
            let mut put = |name, unit, values| {
                channels.push(Channel { name, unit, values });
            };
            if let (Some(way), Some(k)) = (n.way, n.freedom) {
                let f = &mech.freedoms[k];
                let turn = way == Way::Turn;
                let (value, speed, gain) = match turn {
                    true => ("°", "1/min", "rad/s²"),
                    false => ("mm", "mm/s", "m/s²"),
                };
                let (u, p) = if turn {
                    (1f64.to_radians(), RPM)
                } else {
                    (MM, MM)
                };
                put("place", value, over(&|m| m.freedoms[k].value / u));
                put("speed", speed, over(&|m| m.freedoms[k].speed / p));
                put("acceleration", gain, over(&|m| m.freedoms[k].gain));
                let push = if turn { "N·m" } else { "N" };
                let named = |a: &'static str, b: &'static str| if turn { a } else { b };
                let driven = !matches!(f.drive, Drive::None);
                if driven || f.effort.is_some() {
                    let e = |m: &dynamics::Moment| {
                        let x = &m.freedoms[k];
                        let own = f
                            .effort
                            .as_ref()
                            .map_or(0.0, |e| e(m.time, x.value, x.speed));
                        x.drive + own
                    };
                    put(named("motor torque", "motor force"), push, over(&e));
                    put("motor power", "W", over(&|m| e(m) * m.freedoms[k].speed));
                }
                if f.grip > 0.0 || f.rub.is_some() || f.drag > 0.0 {
                    let name = named("friction torque", "friction force");
                    put(name, push, over(&|m| m.freedoms[k].friction));
                }
                if f.ends.is_some() {
                    put(
                        named("torque of its stop", "force of its stop"),
                        push,
                        over(&|m| m.freedoms[k].stop),
                    );
                }
            }
            // the direction it is split by turns with what the joint is on
            let to = mech.joints[j].to;
            let dir = |m: &dynamics::Moment| to.on.map_or(to.dir, |u| m.poses[u].dir(to.dir));
            put("force", "N", over(&|m| m.joints[j].0.length()));
            if n.way.is_some() {
                let across = |m: &dynamics::Moment| {
                    let (f, d) = (m.joints[j].0, dir(m));
                    (f - d * f.dot(d)).length()
                };
                put("force across the axis", "N", over(&across));
                put(
                    "force along the axis",
                    "N",
                    over(&|m| m.joints[j].0.dot(dir(m))),
                );
            }
            for (name, k) in [("force X", 0), ("force Y", 1), ("force Z", 2)] {
                put(
                    name,
                    "N",
                    over(&|m| {
                        let f = m.joints[j].0;
                        [f.x, f.y, f.z][k]
                    }),
                );
            }
            let bend = |m: &dynamics::Moment| {
                let (t, d) = (m.joints[j].1, dir(m));
                match n.way {
                    // (what the motor turns it by is told by itself)
                    Some(Way::Turn) => (t - d * t.dot(d)).length(),
                    _ => t.length(),
                }
            };
            put("moment", "N·m", over(&bend));
            out.push(Told {
                title: n.name.clone(),
                channels,
            });
        }
        for (k, name) in couples.iter().enumerate() {
            let c = &mech.couples[k];
            let plain = c.hands == Hands::Plain;
            let turn = mech.freedoms[c.follower].way == Way::Turn;
            let unit = if plain && turn { "N·m" } else { "N" };
            let rate = |m: &dynamics::Moment| {
                let v = m.freedoms[c.leader].speed.abs();
                match c.hands {
                    Hands::Belt { radius, .. } => v * radius,
                    _ => 0.0,
                }
            };
            let mut channels = vec![Channel {
                name: "force handed on",
                unit,
                values: over(&|m| m.couples[k].abs()),
            }];
            if matches!(c.hands, Hands::Belt { .. }) {
                channels.push(Channel {
                    name: "belt speed",
                    unit: "m/s",
                    values: over(&rate),
                });
            }
            out.push(Told {
                title: name.clone(),
                channels,
            });
        }
        for (u, (_, name)) in self.solids.iter().enumerate() {
            let mut channels = Vec::new();
            for (n, k) in [("X", 0), ("Y", 1), ("Z", 2)] {
                channels.push(Channel {
                    name: n,
                    unit: "mm",
                    values: over(&|m| {
                        let p = m.poses[u].at / MM;
                        [p.x, p.y, p.z][k]
                    }),
                });
            }
            channels.push(Channel {
                name: "speed",
                unit: "m/s",
                values: over(&|m| m.poses[u].speed.length()),
            });
            channels.push(Channel {
                name: "acceleration",
                unit: "m/s²",
                values: over(&|m| m.gains[u].0.length()),
            });
            channels.push(Channel {
                name: "turning speed",
                unit: "1/min",
                values: over(&|m| m.poses[u].spin.length() / RPM),
            });
            out.push(Told {
                title: tf!("Middle of {}", name),
                channels,
            });
        }
        out.push(Told {
            title: tr("Energy").into(),
            channels: vec![
                Channel {
                    name: "of motion",
                    unit: "J",
                    values: over(&|m| m.energy.0),
                },
                Channel {
                    name: "stored by weight and springs",
                    unit: "J",
                    values: over(&|m| m.energy.1),
                },
            ],
        });
        out
    }

    pub fn seconds(&self) -> f64 {
        self.times.last().copied().unwrap_or(0.0)
    }

    /// The moment nearest to `t`.
    pub fn at(&self, t: f64) -> usize {
        let k = self.times.partition_point(|x| *x < t);
        match (k.checked_sub(1), self.times.get(k)) {
            (Some(j), Some(x)) if t - self.times[j] < x - t => j,
            (Some(j), None) => j,
            _ => k,
        }
    }

    /// `bodies`, as they stood when the motion was worked out, where they are after `t` seconds.
    pub fn pose(&self, bodies: &mut [Body], t: f64) {
        let k = self.at(t);
        let Some(m) = self.run.moments.get(k) else {
            return;
        };
        let by = (t - m.time).clamp(-1.0, 1.0);
        for (u, (ids, _)) in self.solids.iter().enumerate() {
            let p = &m.poses[u];
            // (on from the moment kept, as fast as it goes there)
            let spin = p.spin * by;
            let more = match spin.length() {
                a if a > 1e-12 => Xform::rotation_about(spin * (1.0 / a), a),
                _ => Xform::IDENTITY,
            };
            let turn = Xform {
                r: p.turn,
                t: Vec3::ZERO,
                s: 1.0,
            }
            .then(&more);
            let to = (p.at + p.speed * by) * (1.0 / MM);
            let x = Xform::translation(-self.mechanism.solids[u].centre * (1.0 / MM))
                .then(&turn)
                .then(&Xform::translation(to));
            for b in bodies.iter_mut().filter(|b| ids.contains(&b.id)) {
                let at = placed(b).then(&x);
                place(b, &at);
            }
        }
    }

    /// The forces the joints put on their bodies `t` seconds in, and the loads.
    pub fn arrows(&self, t: f64) -> Vec<Arrow> {
        let Some(m) = self.run.moments.get(self.at(t)) else {
            return Vec::new();
        };
        let place = |on: Option<usize>, p: Vec3| match on {
            Some(u) => m.poses[u].at + m.poses[u].dir(p - self.mechanism.solids[u].centre),
            None => p,
        };
        let joints = self.mechanism.joints.iter().zip(&m.joints);
        let joints = joints.map(|(j, f)| Arrow {
            at: place(j.own.on, j.own.at) / MM,
            force: f.0,
            load: false,
        });
        let end = self.seconds();
        let loads = self.mechanism.loads.iter().filter(|l| !l.torque).map(|l| {
            let dir = if l.turns {
                m.poses[l.on].dir(l.dir)
            } else {
                l.dir
            };
            Arrow {
                at: place(Some(l.on), l.at) / MM,
                force: dir * l.size.at(m.time, (0.0, end))[0],
                load: true,
            }
        });
        joints.chain(loads).collect()
    }

    /// The largest force any joint has at any moment.
    pub fn most_force(&self) -> f64 {
        let all = self.run.moments.iter().flat_map(|m| &m.joints);
        all.fold(0.0, |a, j| a.max(j.0.length()))
    }

    /// Everything over time, as a table.
    pub fn csv(&self) -> String {
        let quote = |s: &str| format!("\"{}\"", s.replace('"', "\"\""));
        let mut out = String::from("\"t (s)\"");
        let all = || {
            self.told
                .iter()
                .flat_map(|t| t.channels.iter().map(move |c| (t, c)))
        };
        for (t, c) in all() {
            out += ",";
            out += &quote(&format!("{}: {} ({})", t.title, tr(c.name), c.unit));
        }
        out += "\n";
        for (k, t) in self.times.iter().enumerate() {
            out += &expr::show(*t);
            for (_, c) in all() {
                out += &format!(",{}", figure(c.values[k]));
            }
            out += "\n";
        }
        out
    }

    /// The most of each thing, as lines of text.
    pub fn report(&self) -> Vec<String> {
        let mut out = Vec::new();
        for t in &self.told {
            out.push(t.title.clone());
            for c in &t.channels {
                let (k, most) = c.most();
                let last = c.values.last().copied().unwrap_or(0.0);
                out.push(tf!(
                    "  {}: at most {} {} (at {} s), {} at the end",
                    tr(c.name),
                    figure(most),
                    c.unit,
                    expr::show(self.times[k]),
                    figure(last)
                ));
            }
        }
        out
    }
}

impl Channel {
    /// Where it is farthest from 0, and what it is there.
    pub fn most(&self) -> (usize, f64) {
        let far = self.values.iter().copied().enumerate();
        far.fold(
            (0, 0.0),
            |a: (usize, f64), b| if b.1.abs() > a.1.abs() { b } else { a },
        )
    }
}

/// A figure with as many places as say something.
pub fn figure(v: f64) -> String {
    if v == 0.0 || !v.is_finite() || v.abs() < 1e-9 {
        return "0".into();
    }
    let places = (4 - v.abs().log10().floor() as i32).clamp(0, 9) as usize;
    let t = format!("{v:.places$}");
    match t.contains('.') {
        true => t.trim_end_matches('0').trim_end_matches('.').to_string(),
        false => t,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::{hinge_mated, refresh_cache, slider_mated, solve_mates, Follow, Geometry};

    const Z: Vec3 = Vec3::new(0.0, 0.0, 1.0);
    const X: Vec3 = Vec3::new(1.0, 0.0, 0.0);

    fn body(id: u64, name: &str, geom: Geometry, pos: [f64; 3]) -> Body {
        Body {
            name: name.into(),
            density: STEEL,
            ..crate::assembly::tests::body(id, geom, pos)
        }
    }

    fn block(sx: f64, sy: f64, sz: f64) -> Geometry {
        Geometry::Box { sx, sy, sz }
    }

    /// A plate with two geared discs, 20 and 40 mm in radius, and a rack on the first.
    fn train() -> (Vec<Body>, BuiltCache) {
        let disc = |r: f64| Geometry::Cylinder { r, h: 10.0 };
        let mut b = vec![
            body(1, "plate", block(200.0, 100.0, 5.0), [0.0, 0.0, -5.0]),
            body(2, "pinion", disc(20.0), [50.0, 50.0, 0.0]),
            body(3, "wheel", disc(40.0), [110.0, 50.0, 0.0]),
            body(4, "rack", block(80.0, 10.0, 10.0), [20.0, 20.0, 0.0]),
        ];
        let at = |x: f64, y: f64| Vec3::new(x, y, 0.0);
        b[1] = hinge_mated(&b[1], (at(50.0, 50.0), Z), &b[0], (at(50.0, 50.0), Z));
        b[2] = hinge_mated(&b[2], (at(110.0, 50.0), Z), &b[0], (at(110.0, 50.0), Z));
        b[3] = slider_mated(&b[3], (at(20.0, 25.0), X), &b[0], (at(20.0, 25.0), X));
        let follow = |b: &[Body], i: usize, kind: Coupling, a: f64, z: f64| {
            let (lead, own) = (b[1].mates[0].gap, b[i].mates[0].gap);
            let mut f = Follow {
                kind,
                body: 2,
                mate: 0,
                a,
                b: z,
                offset: 0.0,
            };
            let ratio = f.ratio(MateKind::Revolute, b[i].mates[0].kind).unwrap();
            f.offset = own - ratio * lead;
            Some(f)
        };
        b[2].mates[0].follow = follow(&b, 2, Coupling::Gear, 20.0, 40.0);
        b[3].mates[0].follow = follow(&b, 3, Coupling::RackPinion, 20.0, 0.0);
        solve_mates(&mut b);
        let mut cache = BuiltCache::default();
        refresh_cache(&b, &mut cache);
        (b, cache)
    }

    fn told<'a>(o: &'a Outcome, title: &str, name: &str) -> &'a [f64] {
        let t = o.told.iter().find(|t| t.title.starts_with(title)).unwrap();
        &t.channels.iter().find(|c| c.name == name).unwrap().values
    }

    #[test]
    fn it_moves_as_the_mates_do_and_its_motor_carries_it_all() {
        let (b, cache) = train();
        let mut study = Study {
            seconds: 0.5,
            ..Study::default()
        };
        *study.of_mut(2, 0) = Use {
            body: 2,
            mate: 0,
            motor: Motor::Speed {
                speed: 60.0,
                within: 0.25,
            },
            ..Use::default()
        };
        study.of_mut(3, 0).brake = 4.0;
        let vars = HashMap::new();
        let o = work(&study, &b, &cache, &vars, &|_| {}).unwrap();
        assert!(o.stopped.is_none() && o.notes.is_empty(), "{:?}", o.notes);
        // where the bodies are is where the mates put them for that value of the pinion's
        let turned = *told(&o, "pinion –", "place").last().unwrap();
        let start = b[1].mates[0].gap;
        assert!((turned - start - 135.0).abs() < 1e-6, "{turned}");
        let (mut by_mates, mut by_run) = (b.clone(), b.clone());
        by_mates[1].mates[0].gap = turned;
        solve_mates(&mut by_mates);
        o.pose(&mut by_run, o.seconds());
        for (p, q) in by_mates.iter().zip(&by_run) {
            for at in [Vec3::ZERO, Vec3::new(10.0, 20.0, 5.0)] {
                let d = p.world_xform().point(at) - q.world_xform().point(at);
                assert!(d.length() < 1e-6, "{}: {}", p.name, d.length());
            }
        }
        // 4 N·m on the wheel are 2 on the pinion, handed on by 100 N at 20 mm
        let motor = told(&o, "pinion –", "motor torque");
        assert!((motor.last().unwrap() - 2.0).abs() < 1e-6, "{motor:?}");
        let teeth = told(&o, tr("Gear"), "force handed on");
        assert!((teeth.last().unwrap() - 100.0).abs() < 1e-4);
        // while it runs up, all that turns and slides takes its part: J α
        let mass = |i: usize| cache.get(b[i].id).unwrap().measures().volume * STEEL * 1e-3;
        let j = |i: usize, r: f64| 0.5 * mass(i) * r * r;
        let sum = j(1, 0.02) + j(2, 0.04) / 4.0 + mass(3) * 0.02 * 0.02;
        let alpha = 60.0 * RPM / 0.25;
        let k = o.at(0.1);
        assert!(
            (motor[k] - 2.0 - sum * alpha).abs() < 1e-6 * motor[k],
            "{} {}",
            motor[k],
            sum * alpha
        );
        // the plate carries all of their weight
        let up: f64 = ["pinion –", "wheel –", "rack –"]
            .iter()
            .map(|n| told(&o, n, "force Z")[k])
            .sum();
        let weight = 9.81 * (mass(1) + mass(2) + mass(3));
        assert!((up - weight).abs() < 1e-6 * weight, "{up} {weight}");
        let csv = o.csv();
        assert_eq!(csv.lines().count(), 52);
        let wide = |l: &str| l.split(',').count();
        assert_eq!(
            wide(csv.lines().nth(5).unwrap()),
            1 + o.told.iter().map(|t| t.channels.len()).sum::<usize>()
        );
    }

    #[test]
    fn what_cannot_be_worked_out_says_why() {
        let (mut b, cache) = train();
        let vars: Vars = [("speed".to_string(), 30.0)].into();
        let mut study = Study::default();
        study.of_mut(2, 0).motor = Motor::SpeedBy {
            formula: "sped*2".into(),
        };
        let e = |s: &Study, b: &[Body]| work(s, b, &cache, &vars, &|_| {}).err().unwrap();
        assert!(e(&study, &b).contains("sped"), "{}", e(&study, &b));
        study.of_mut(2, 0).motor = Motor::SpeedBy {
            formula: "speed*2".into(),
        };
        study.seconds = 0.1;
        assert!(work(&study, &b, &cache, &vars, &|_| {}).is_ok());
        // two motors on one train
        study.of_mut(3, 0).motor = Motor::Speed {
            speed: 10.0,
            within: 0.0,
        };
        assert!(e(&study, &b).contains("against each other"));
        for b in &mut b {
            b.mates.clear();
        }
        assert!(e(&study, &b).contains("nothing can move"));
        study.tidy(&b);
        assert!(study.joints.is_empty());
    }

    #[test]
    fn a_study_is_kept_as_it_is() {
        for motor in Motor::all() {
            let mut s = Study::default();
            *s.of_mut(3, 1) = Use {
                body: 3,
                mate: 1,
                motor,
                brake: 2.0,
                pressure: Some(25.0),
                ..Use::default()
            };
            s.forces.push(Force {
                body: 3,
                at: [1.0; 3],
                dir: [0.0, 0.0, -1.0],
                torque: false,
                turns: true,
                size: "10*t".into(),
            });
            let text = serde_json::to_string(&s).unwrap();
            assert_eq!(serde_json::from_str::<Study>(&text).unwrap(), s, "{text}");
        }
        assert_eq!(figure(1234567.0), "1234567");
        assert_eq!(figure(0.0123456), "0.012346");
        assert_eq!(figure(-2.5), "-2.5");
    }

    #[test]
    fn what_is_fixed_on_a_shaft_turns_with_it_and_is_no_joint() {
        // a key 15 mm beside the axis of a pinion, held by a slider with no way to go
        let (mut b, mut cache) = train();
        b.truncate(3);
        let mut key = body(9, "key", block(4.0, 4.0, 10.0), [63.0, 48.0, 0.0]);
        let axis = (Vec3::new(50.0, 50.0, 0.0), Z);
        key = slider_mated(&key, axis, &b[1], axis);
        let g = key.mates[0].gap;
        key.mates[0].limits = Some([g, g]);
        assert_eq!(way_of(&b[1], 0), Some(Way::Turn));
        assert_eq!(way_of(&key, 0), None);
        b.push(key);
        refresh_cache(&b, &mut cache);
        let mut study = Study {
            seconds: 0.5,
            ..Study::default()
        };
        study.of_mut(2, 0).motor = Motor::Speed {
            speed: 60.0,
            within: 0.0,
        };
        let o = work(&study, &b, &cache, &HashMap::new(), &|_| {}).unwrap();
        // (half a turn: on the other side of the axis)
        o.pose(&mut b, o.seconds());
        let c = b[3].world_xform().point(Vec3::new(2.0, 2.0, 5.0));
        assert!((c - Vec3::new(35.0, 50.0, 5.0)).length() < 1e-6, "{c:?}");
    }
}
