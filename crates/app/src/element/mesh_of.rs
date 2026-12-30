//! Two gears made for each other: how far apart they stand, how their profiles are shifted so
//! that few teeth are not undercut, the play between them, tips that would run into the other's
//! roots taken shorter, and where each is put so that the teeth go between one another.

use super::gears::{Bevel, Gear, Rack, RingGear, Worm, WormWheel};
use super::{num, whole, Element};
use crate::i18n::tr;
use nurbix_brep::gear::{self, bevel, Teeth};
use nurbix_brep::{Frame, Xform};
use nurbix_nurbs::Vec3;
use serde::{Deserialize, Serialize};
use std::f64::consts::{PI, TAU};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PairKind {
    Gears,
    Ring,
    Rack,
    Bevel,
    Worm,
}

impl PairKind {
    pub const ALL: [PairKind; 5] = [
        PairKind::Gears,
        PairKind::Ring,
        PairKind::Rack,
        PairKind::Bevel,
        PairKind::Worm,
    ];

    pub fn label(self) -> &'static str {
        match self {
            PairKind::Gears => "Two gears",
            PairKind::Ring => "Gear in a ring",
            PairKind::Rack => "Gear on a rack",
            PairKind::Bevel => "Bevel gears",
            PairKind::Worm => "Worm and wheel",
        }
    }

    /// What its two are called.
    pub fn both(self) -> [&'static str; 2] {
        match self {
            PairKind::Gears | PairKind::Bevel => ["Pinion", "Gear"],
            PairKind::Ring => ["Pinion", "Ring gear"],
            PairKind::Rack => ["Pinion", "Rack"],
            PairKind::Worm => ["Worm", "Worm wheel"],
        }
    }
}

/// What a pair is made from (mm and degrees).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Pair {
    pub kind: PairKind,
    /// Of the first (a worm: its threads) and of the second.
    pub teeth: [f64; 2],
    pub module: f64,
    pub width: f64,
    pub helix: f64,
    pub double: bool,
    pub angle: f64,
    /// Between the axes (mm); 0: as it comes out of the teeth.
    pub apart: f64,
    /// Between the axes of bevel gears (degrees).
    pub between: f64,
    /// The profile shifts; left out: chosen.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub shift: Option<[f64; 2]>,
    /// How far one can be turned while the other stands, along the pitch circle.
    pub play: f64,
    /// A worm's pitch diameter and hand.
    pub diameter: f64,
    pub left: bool,
    pub bore: [f64; 2],
    pub key: bool,
}

impl Default for Pair {
    fn default() -> Self {
        Pair {
            kind: PairKind::Gears,
            teeth: [20.0, 40.0],
            module: 2.0,
            width: 20.0,
            helix: 0.0,
            double: false,
            angle: 20.0,
            apart: 0.0,
            between: 90.0,
            shift: None,
            play: 0.1,
            diameter: 22.4,
            left: false,
            bore: [0.0; 2],
            key: false,
        }
    }
}

/// A pair as it stands: the first about the z axis from the origin.
#[derive(Clone, Debug)]
pub struct Laid {
    pub parts: [Element; 2],
    pub at: [Xform; 2],
    /// A point on each one's axis and its way; a rack's: the way it slides.
    pub axes: [(Vec3, Vec3); 2],
    /// Between the axes (bevel gears: 0).
    pub apart: f64,
    pub shift: [f64; 2],
    pub run: Option<gear::Pair>,
    /// Names and values, for the window and for assistants.
    pub figures: Vec<(&'static str, String)>,
    pub notes: Vec<String>,
}

fn mm(v: f64) -> String {
    format!("{} mm", num((v * 1e3).round() / 1e3))
}

/// Of the first and of the second.
fn both(a: f64, b: f64, unit: &str) -> String {
    let short = |v: f64| num((v * 1e3).round() / 1e3);
    format!("{} / {}{unit}", short(a), short(b))
}

fn deg(v: f64) -> String {
    format!("{}°", num((v.to_degrees() * 1e3).round() / 1e3))
}

const Z: Vec3 = Vec3 {
    x: 0.0,
    y: 0.0,
    z: 1.0,
};

/// How much shorter the tips must be to be a fifth of a module wide.
fn blunted(t: &Teeth) -> f64 {
    let (m, at) = t.across();
    let (r, rb) = (t.pitch_radius(), t.base_radius());
    let inv = |a: f64| a.tan() - a;
    let half = (0.25 * PI * m + t.shift * t.module * at.tan() - 0.5 * t.thinner) / r;
    let wide = |q: f64| 2.0 * q * (half + inv(at) - inv((rb / q).min(1.0).acos()));
    let tip = t.tip_radius();
    let least = 0.2 * t.module;
    if wide(tip) >= least || tip <= rb {
        return 0.0;
    }
    let (mut lo, mut hi) = (rb.max(r), tip);
    for _ in 0..60 {
        let mid = 0.5 * (lo + hi);
        if wide(mid) >= least {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    tip - lo
}

impl Pair {
    fn teeth_of(&self, k: usize) -> Teeth {
        let helix = match (k, self.kind) {
            (1, PairKind::Gears) => -self.helix,
            _ => self.helix,
        };
        let g = Gear {
            teeth: self.teeth[k],
            module: self.module,
            helix,
            double: self.double,
            angle: self.angle,
            ..Default::default()
        };
        g.cut()
    }

    /// How fast the second turns for one turn of the first.
    pub fn ratio(&self) -> f64 {
        self.teeth[0].round() / self.teeth[1].round().max(1.0)
    }

    /// The profile shifts: as given, or chosen so that the smaller gear is not undercut and
    /// both wear alike (ISO/TR 4467), adding up to what the distance asks.
    fn shifts(&self, a: &Teeth, b: &Teeth) -> Result<[f64; 2], String> {
        let ring = self.kind == PairKind::Ring;
        let sum = match self.apart > 0.0 {
            false => None,
            true => Some(
                gear::shifts_for(a, b, ring, self.apart)
                    .ok_or("the axes are too near for these teeth")?,
            ),
        };
        if let Some([x1, x2]) = self.shift {
            return Ok(match sum {
                // (the first as given, the second for the distance)
                Some(s) if ring => [x1, x1 - s],
                Some(s) => [x1, s - x1],
                None => [x1, x2],
            });
        }
        let sum = sum.unwrap_or(0.0);
        if ring {
            let x1 = a.least_shift().clamp(0.0, 0.6);
            return Ok([x1, x1 - sum]);
        }
        let (z1, z2) = (a.count as f64, b.count as f64);
        let (u1, u2) = (a.least_shift(), b.least_shift());
        let x1 = 0.7 * (z2 - z1) / (z1 + z2) + sum * z1 / (z1 + z2);
        // (no more than takes the tips to a point)
        let x1 = x1.clamp(-0.5, 0.6).max(u1);
        let x1 = if sum - x1 < u2 {
            (sum - u2).max(u1.min(0.5 * sum))
        } else {
            x1
        };
        let x1 = (x1 * 1e3).ceil() / 1e3;
        Ok([x1, sum - x1])
    }

    /// Both in their places, or why they cannot run together.
    pub fn laid(&self) -> Result<Laid, String> {
        let least = [
            if self.kind == PairKind::Worm {
                1.0
            } else {
                3.0
            },
            1.0,
        ];
        if self.teeth.iter().zip(least).any(|(z, l)| z.round() < l)
            || self.module <= 0.0
            || self.width <= 0.0
        {
            return Err("the gear's module, teeth and width must be positive".into());
        }
        match self.kind {
            PairKind::Gears | PairKind::Ring => self.parallel(),
            PairKind::Rack => self.rack(),
            PairKind::Bevel => self.bevel(),
            PairKind::Worm => self.worm(),
        }
    }

    fn parallel(&self) -> Result<Laid, String> {
        let ring = self.kind == PairKind::Ring;
        let (mut a, mut b) = (self.teeth_of(0), self.teeth_of(1));
        if ring && b.count < a.count + 8 {
            return Err("a gear in a ring needs at least 8 teeth less than the ring".into());
        }
        let shift = self.shifts(&a, &b)?;
        (a.shift, b.shift) = (shift[0], shift[1]);
        let apart = match self.apart > 0.0 {
            true => self.apart,
            false => gear::distance(&a, &b, ring)
                .ok_or("these profile shifts leave the gears no place to run")?,
        };
        let thinner = 0.5 * self.play * a.lay.angle().cos();
        (a.thinner, b.thinner) = (thinner, thinner);
        let run = |a: &Teeth, b: &Teeth| {
            gear::pair(a, b, ring, self.width, apart)
                .ok_or("the gears cannot run together: change the teeth or the profile shifts")
        };
        // no tip comes to a point: a fifth of a module stays on it
        let mut blunt = [blunted(&a), if ring { 0.0 } else { blunted(&b) }];
        (a.shorter, b.shorter) = (blunt[0], blunt[1]);
        // the shape of each on its own first: that says best what is wrong with it
        let alone = |a: &Teeth, b: &Teeth| -> Result<(), String> {
            let blank = gear::Blank {
                width: 1.0,
                ..Default::default()
            };
            let straight = |t: &Teeth| Teeth {
                lay: gear::Lay::Straight,
                ..*t
            };
            gear::gear(&straight(a), &blank).map_err(|e| e.to_string())?;
            match ring {
                true => gear::ring(&straight(b), 1.0, 1e6).map_err(|e| e.to_string())?,
                false => gear::gear(&straight(b), &blank).map_err(|e| e.to_string())?,
            };
            Ok(())
        };
        alone(&a, &b)?;
        // the tips stay out of the other's fillets and a tenth of a module and a half off its roots
        let first = run(&a, &b)?;
        let room = 0.15 * self.module;
        for k in [0, 1] {
            blunt[k] += first.too_long[k].max(room - first.room[k]).max(0.0);
        }
        (a.shorter, b.shorter) = (blunt[0], blunt[1]);
        let run = run(&a, &b)?;
        let mut notes = Vec::new();
        if run.foul {
            return Err(
                "the tips of the gear and of the ring run into each other: more teeth between them"
                    .into(),
            );
        }
        if run.contact[0] + run.contact[1] < 1.1 {
            notes.push(
                "too few teeth touch at a time: more teeth, less profile shift or a helix".into(),
            );
        }
        if run.play < 0.0 {
            notes.push("the teeth have no play: they jam".into());
        }
        for (k, t) in [&a, &b].into_iter().enumerate() {
            if !(ring && k == 1) && t.shift < t.least_shift() - 5e-3 {
                notes.push(format!(
                    "the teeth of {} are undercut: a profile shift of {} or more prevents it",
                    k + 1,
                    num((t.least_shift() * 100.0).ceil() / 100.0)
                ));
            }
        }
        let gear_of = |t: &Teeth, k: usize| Gear {
            teeth: t.count as f64,
            module: self.module,
            width: self.width,
            helix: t.lay.angle().to_degrees(),
            double: self.double,
            shift: t.shift,
            angle: self.angle,
            thinner: t.thinner,
            shorter: t.shorter,
            bore: self.bore[k],
            key: self.key && self.bore[k] > 0.0,
            ..Default::default()
        };
        let second = match ring {
            true => {
                let g = gear_of(&b, 1);
                Element::RingGear(RingGear {
                    teeth: g.teeth,
                    module: g.module,
                    width: g.width,
                    helix: g.helix,
                    double: g.double,
                    shift: g.shift,
                    angle: g.angle,
                    thinner: g.thinner,
                    shorter: g.shorter,
                    rim: 0.0,
                })
            }
            false => Element::Gear(gear_of(&b, 1)),
        };
        let to = Vec3::new(if ring { -apart } else { apart }, 0.0, 0.0);
        let tips = match ring {
            true => [a.tip_radius(), b.ring_radii().0],
            false => [a.tip_radius(), b.tip_radius()],
        };
        let mut figures = vec![
            ("distance of the axes", mm(apart)),
            (
                "ratio",
                format!("{} : 1", num((1e4 / self.ratio()).round() / 1e4)),
            ),
            (
                "pitch diameters",
                both(2.0 * a.pitch_radius(), 2.0 * b.pitch_radius(), " mm"),
            ),
            ("tip diameters", both(2.0 * tips[0], 2.0 * tips[1], " mm")),
            ("profile shifts", both(a.shift, b.shift, "")),
            (
                "teeth in contact",
                num((1e3 * (run.contact[0] + run.contact[1])).round() / 1e3),
            ),
            ("play of the teeth", mm(run.play)),
        ];
        if (run.runs_at - a.across().1).abs() > 1e-6 {
            figures.push(("running pressure angle", deg(run.runs_at)));
        }
        Ok(Laid {
            parts: [Element::Gear(gear_of(&a, 0)), second],
            at: [
                Xform::IDENTITY,
                Xform::rotation_about(Z, gear::turned(&b, ring)).then(&Xform::translation(to)),
            ],
            axes: [(Vec3::ZERO, Z), (to, Z)],
            apart,
            shift: [a.shift, b.shift],
            run: Some(run),
            figures,
            notes,
        })
    }

    fn rack(&self) -> Result<Laid, String> {
        let mut a = self.teeth_of(0);
        let own = a.pitch_radius();
        a.shift = match (self.shift, self.apart > 0.0) {
            (Some(x), _) => x[0],
            (None, true) => (self.apart - own) / self.module,
            (None, false) => (a.least_shift().max(0.0) * 1e3).ceil() / 1e3,
        };
        let apart = own + a.shift * self.module;
        a.thinner = 0.5 * self.play * a.lay.angle().cos();
        let g = Gear {
            teeth: self.teeth[0].round(),
            module: self.module,
            width: self.width,
            helix: self.helix,
            shift: a.shift,
            angle: self.angle,
            thinner: a.thinner,
            bore: self.bore[0],
            key: self.key && self.bore[0] > 0.0,
            ..Default::default()
        };
        let r = Rack {
            teeth: self.teeth[1].round(),
            module: self.module,
            width: self.width,
            helix: self.helix,
            angle: self.angle,
            thinner: a.thinner,
            back: 2.5 * self.module + 5.0,
        };
        let pitch = PI * a.across().0;
        let along = (r.teeth / 2.0).floor() * pitch;
        let to = Frame {
            o: Vec3::new(apart, -along, 0.0),
            x: Vec3::new(0.0, 1.0, 0.0),
            y: Vec3::new(-1.0, 0.0, 0.0),
            z: Z,
        };
        let mut notes = Vec::new();
        if a.shift < a.least_shift() - 5e-3 {
            notes.push(format!(
                "the teeth of {} are undercut: a profile shift of {} or more prevents it",
                1,
                num((a.least_shift() * 100.0).ceil() / 100.0)
            ));
        }
        Ok(Laid {
            figures: vec![
                ("axis to pitch line", mm(apart)),
                ("way in a turn", mm(TAU * own)),
                ("length of the rack", mm(r.teeth * pitch)),
                ("profile shift", num(a.shift)),
            ],
            parts: [Element::Gear(g), Element::Rack(r)],
            at: [Xform::IDENTITY, Xform::from_frames(&Frame::world(), &to)],
            axes: [
                (Vec3::ZERO, Z),
                (Vec3::new(apart, 0.0, 0.0), Vec3::new(0.0, 1.0, 0.0)),
            ],
            apart,
            shift: [a.shift, 0.0],
            run: None,
            notes,
        })
    }

    fn bevel(&self) -> Result<Laid, String> {
        let u = (self.teeth[1] / self.teeth[0]).max(self.teeth[0] / self.teeth[1]);
        let own = 0.39 * (1.0 - 1.0 / (u * u));
        let x = match (self.shift, self.teeth[0] <= self.teeth[1]) {
            (Some(x), _) => x,
            (None, true) => [own, -own],
            (None, false) => [-own, own],
        }
        .map(|x| (x * 1e3).round() / 1e3);
        let of = |k: usize| Bevel {
            teeth: self.teeth[k].round(),
            mate: self.teeth[1 - k].round(),
            between: self.between,
            module: self.module,
            width: self.width,
            shift: x[k],
            angle: self.angle,
            thinner: 0.5 * self.play,
            bore: self.bore[k],
            key: self.key && self.bore[k] > 0.0,
            ..Default::default()
        };
        let (a, b) = (of(0), of(1));
        let cut = [a.cut(), b.cut()];
        for c in &cut {
            if !(0.05..1.5).contains(&c.cone) {
                return Err("one of the two would be a flat or an inner crown: fewer teeth, or axes nearer to square".into());
            }
        }
        if self.width > cut[0].long() / 2.0 {
            return Err("the face is wider than half the cone: a third is usual".into());
        }
        let between = self.between.to_radians();
        let notes = match self.width > cut[0].long() / 3.0 + 1e-9 {
            true => vec![
                "the face is wider than a third of the cone: the small end's teeth bear little"
                    .to_string(),
            ],
            false => Vec::new(),
        };
        Ok(Laid {
            figures: vec![
                (
                    "ratio",
                    format!("{} : 1", num((1e4 / self.ratio()).round() / 1e4)),
                ),
                ("length of the cone", mm(cut[0].long())),
                (
                    "cone angles",
                    both(cut[0].cone.to_degrees(), cut[1].cone.to_degrees(), "°"),
                ),
                (
                    "pitch diameters",
                    both(
                        2.0 * cut[0].teeth.pitch_radius(),
                        2.0 * cut[1].teeth.pitch_radius(),
                        " mm",
                    ),
                ),
                ("profile shifts", both(x[0], x[1], "")),
            ],
            at: [Xform::IDENTITY, bevel::beside(&cut[1], between)],
            axes: [
                (Vec3::ZERO, Z),
                (Vec3::ZERO, Vec3::new(between.sin(), 0.0, between.cos())),
            ],
            parts: [Element::Bevel(a), Element::Bevel(b)],
            apart: 0.0,
            shift: x,
            run: None,
            notes,
        })
    }

    fn worm(&self) -> Result<Laid, String> {
        let worm = Worm {
            starts: self.teeth[0].round(),
            module: self.module,
            diameter: self.diameter,
            left: self.left,
            length: ((12.5 + 0.09 * self.teeth[1]) * self.module).ceil(),
            angle: self.angle,
            thinner: self.play
                * 0.5
                * (self.teeth[0].round() * self.module / self.diameter)
                    .atan()
                    .cos(),
            bore: self.bore[0],
            key: self.key && self.bore[0] > 0.0,
        };
        let wheel = WormWheel {
            teeth: self.teeth[1].round(),
            starts: worm.starts,
            module: self.module,
            diameter: self.diameter,
            left: self.left,
            apart: self.apart,
            width: self.width,
            angle: self.angle,
            thinner: worm.thinner,
            bore: self.bore[1],
            key: self.key && self.bore[1] > 0.0,
            ..Default::default()
        };
        let (t, w) = (worm.cut(), wheel.cut());
        let lean = (worm.starts * self.module / self.diameter).atan();
        let turn = TAU * 0.5 * worm.length / t.lead();
        let to = Frame {
            o: Vec3::new(w.apart, -0.5 * worm.length, 0.5 * self.width),
            x: Vec3::new(-1.0, 0.0, 0.0),
            y: Z,
            z: Vec3::new(0.0, 1.0, 0.0),
        };
        let mut notes = Vec::new();
        if w.shift().abs() > 1.0 {
            notes.push("a wheel's profile shift beyond 1 is unusual: another diameter of the worm or other teeth suit this distance better".into());
        }
        Ok(Laid {
            figures: vec![
                ("distance of the axes", mm(w.apart)),
                (
                    "ratio",
                    format!("{} : 1", num((1e4 / self.ratio()).round() / 1e4)),
                ),
                ("lead angle", deg(lean)),
                (
                    "wheel's profile shift",
                    num((w.shift() * 1e4).round() / 1e4),
                ),
                (
                    "wheel: pitch and outer",
                    both(2.0 * w.pitch_radius(), 2.0 * w.outer(), " mm"),
                ),
            ],
            at: [
                Xform::rotation_about(Z, -turn).then(&Xform::from_frames(&Frame::world(), &to)),
                Xform::IDENTITY,
            ],
            axes: [
                (
                    Vec3::new(w.apart, 0.0, 0.5 * self.width),
                    Vec3::new(0.0, 1.0, 0.0),
                ),
                (Vec3::ZERO, Z),
            ],
            apart: w.apart,
            shift: [0.0, w.shift()],
            parts: [Element::Worm(worm), Element::WormWheel(wheel)],
            run: None,
            notes,
        })
    }

    /// What the window calls the two, translated.
    pub fn names(&self) -> [&'static str; 2] {
        self.kind.both().map(tr)
    }

    /// Whole numbers of teeth.
    pub fn counts(&self) -> [u32; 2] {
        self.teeth.map(whole)
    }
}
