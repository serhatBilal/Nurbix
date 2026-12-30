//! Whether a pair of gears bears what it carries: the stress at the teeth's feet and on their
//! flanks after ISO 6336 (simplified: the factors of its simplest methods, both gears running
//! on well laid shafts), the forces on the shafts, and a worm's losses by its sliding.

use super::mesh_of::{Laid, Pair, PairKind};
use super::Element;
use crate::strength::short;
use serde::{Deserialize, Serialize};
use std::f64::consts::{FRAC_PI_2, FRAC_PI_3, PI};

/// Materials of gears: their names, how much pressure flanks bear for good, and how much
/// bending the feet do (MPa; usual values of good make), and whether they are hardened.
pub const STEELS: [(&str, f64, f64, bool); 8] = [
    ("16MnCr5, case-hardened", 1470.0, 430.0, true),
    ("18CrNiMo7-6, case-hardened", 1500.0, 500.0, true),
    ("42CrMo4, nitrided", 1000.0, 370.0, true),
    ("42CrMo4, induction hardened", 1150.0, 330.0, true),
    ("42CrMo4, quenched and tempered", 755.0, 290.0, false),
    ("C45, quenched and tempered", 590.0, 220.0, false),
    ("Spheroidal cast iron GJS-600", 560.0, 210.0, false),
    ("Grey cast iron GJL-250", 350.0, 75.0, false),
];

/// What the pair carries.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Work {
    /// Of the first gear: kW and turns a minute.
    pub power: f64,
    pub speed: f64,
    pub hours: f64,
    /// By name (the beginning is enough).
    pub steel: [String; 2],
    /// How much rougher than even the drive runs (KA).
    pub shocks: f64,
    /// How much more the teeth bear where they bear most, along their width (KHβ).
    pub uneven: f64,
    /// Of the teeth, after ISO 1328: 5 to 9.
    pub quality: f64,
}

impl Default for Work {
    fn default() -> Self {
        Work {
            power: 5.0,
            speed: 1450.0,
            hours: 10_000.0,
            steel: [STEELS[0].0.into(), STEELS[0].0.into()],
            shocks: 1.25,
            uneven: 1.25,
            quality: 7.0,
        }
    }
}

pub fn steel(name: &str) -> Option<(&'static str, f64, f64, bool)> {
    let name = name.trim().to_lowercase();
    STEELS
        .iter()
        .find(|s| !name.is_empty() && s.0.to_lowercase().starts_with(&name))
        .copied()
}

/// What comes of it.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Told {
    /// At the pitch circle: turning, parting the gears, and along the first's axis (N).
    pub forces: [f64; 3],
    /// How many times what is there the feet of each bear, and its flanks.
    pub feet: [f64; 2],
    pub flanks: [f64; 2],
    pub bending: [f64; 2],
    pub pressure: f64,
    /// Of a worm: the share of the power that comes out, and whether the wheel cannot drive it.
    pub efficiency: Option<(f64, bool)>,
    /// N·m of the first and of the second.
    pub torque: [f64; 2],
    /// m/s at the pitch circle; of a worm, how fast it slides.
    pub speed: f64,
}

impl Told {
    pub fn figures(&self) -> Vec<(&'static str, String)> {
        let two = |v: [f64; 2]| format!("{} / {}", short(v[0]), short(v[1]));
        let mut out = vec![
            (
                "torques",
                format!("{} / {} N·m", short(self.torque[0]), short(self.torque[1])),
            ),
            ("speed of the teeth", format!("{} m/s", short(self.speed))),
            ("tangential force", format!("{} N", short(self.forces[0]))),
            ("radial force", format!("{} N", short(self.forces[1]))),
            ("axial force", format!("{} N", short(self.forces[2]))),
        ];
        match self.efficiency {
            Some((e, holds)) => {
                out.push(("efficiency", format!("{} %", short(100.0 * e))));
                out.push((
                    "the wheel can drive the worm",
                    if holds { "no" } else { "yes" }.into(),
                ));
            }
            None => {
                out.push((
                    "stress at the feet",
                    format!(
                        "{} / {} MPa",
                        short(self.bending[0]),
                        short(self.bending[1])
                    ),
                ));
                out.push(("safety of the feet", two(self.feet)));
                out.push((
                    "pressure on the flanks",
                    format!("{} MPa", short(self.pressure)),
                ));
                out.push(("safety of the flanks", two(self.flanks)));
            }
        }
        out
    }

    pub fn notes(&self) -> Vec<String> {
        let mut out = Vec::new();
        if self.efficiency.is_some() {
            return out;
        }
        if self.feet.iter().any(|s| *s < 1.4) {
            out.push("the feet of the teeth bear too little: 1.4 is usual, by a larger module or a wider face".to_string());
        }
        if self.flanks.iter().any(|s| *s < 1.0) {
            out.push("the flanks will pit before the time is over: a larger distance of the axes, a wider face or harder teeth".to_string());
        }
        out
    }

    pub fn borne(&self) -> bool {
        self.efficiency.is_some()
            || self.feet.iter().all(|s| *s >= 1.0) && self.flanks.iter().all(|s| *s >= 1.0)
    }
}

/// A gear as the formulas want it: a spur gear (for one with a helix or on a cone: the one it
/// is like).
#[derive(Clone, Copy, Debug)]
struct Like {
    teeth: f64,
    shift: f64,
    /// The addendum in modules, as it was cut.
    high: f64,
}

/// The form and the notch factor of a tooth loaded at its tip (ISO 6336-3), the tool being the
/// basic rack.
fn foot(g: Like, angle: f64) -> [f64; 2] {
    let (hf, rho) = (1.25, 0.38);
    let (sin, cos, tan) = (angle.sin(), angle.cos(), angle.tan());
    let e = 0.25 * PI - hf * tan - (1.0 - sin) * rho / cos;
    let gg = rho - hf + g.shift;
    let h = 2.0 / g.teeth * (FRAC_PI_2 - e) - FRAC_PI_3;
    let mut t = PI / 6.0;
    for _ in 0..50 {
        // (Newton on θ = 2G/z · tan θ − H)
        let f = t - 2.0 * gg / g.teeth * t.tan() + h;
        let d = 1.0 - 2.0 * gg / g.teeth / t.cos().powi(2);
        t -= f / d;
    }
    let s = g.teeth * (FRAC_PI_3 - t).sin() + 3f64.sqrt() * (gg / t.cos() - rho);
    let round = rho + 2.0 * gg * gg / (t.cos() * (g.teeth * t.cos().powi(2) - 2.0 * gg));
    let tip = g.teeth + 2.0 * g.high;
    let inv = |a: f64| a.tan() - a;
    let at = (g.teeth * cos / tip).min(1.0).acos();
    let gamma = (0.5 * PI + 2.0 * g.shift * tan) / g.teeth + inv(angle) - inv(at);
    let load = at - gamma;
    let arm = 0.5
        * ((gamma.cos() - gamma.sin() * load.tan()) * tip
            - g.teeth * (FRAC_PI_3 - t).cos()
            - gg / t.cos()
            + rho);
    let form = 6.0 * arm * load.cos() / (s * s * cos);
    let l = s / arm;
    let q = s / (2.0 * round);
    [form, (1.2 + 0.13 * l) * q.powf(1.0 / (1.21 + 2.3 / l))]
}

/// How much more than for good the flanks and the feet bear for `n` loads.
fn times(n: f64, hard: bool) -> [f64; 2] {
    let line = |n: f64, n0: f64, v0: f64, n1: f64| {
        // from v0 at n0 down to 1 at n1, then slowly to 0.85 at 1e10
        match n {
            n if n <= n0 => v0,
            n if n <= n1 => v0.powf((n1 / n).ln() / (n1 / n0).ln()),
            n => 0.85f64.powf((n / n1).ln() / (1e10 / n1).ln()).max(0.85),
        }
    };
    let feet = line(n, if hard { 1e3 } else { 1e4 }, 2.5, 3e6);
    [line(n, 1e5, 1.6, 5e7), feet]
}

pub fn carried(p: &Pair, laid: &Laid, w: &Work) -> Result<Told, String> {
    if !(w.power > 0.0 && w.speed > 0.0 && w.hours > 0.0) {
        return Err("power, speed and hours must be more than 0".into());
    }
    let t1 = 9549.3 * w.power / w.speed;
    match (p.kind, &laid.parts) {
        (PairKind::Worm, [Element::Worm(worm), Element::WormWheel(_)]) => {
            Ok(worm_told(worm, p, w, t1))
        }
        (PairKind::Rack, _) => {
            Err("a rack is not worked out: study it as a gear with many teeth".into())
        }
        _ => teeth_told(p, laid, w, t1),
    }
}

fn teeth_told(p: &Pair, laid: &Laid, w: &Work, t1: f64) -> Result<Told, String> {
    let steels = [steel(&w.steel[0]), steel(&w.steel[1])];
    let [Some(s1), Some(s2)] = steels else {
        return Err("there is no gear material of this name".into());
    };
    let z = p.counts().map(f64::from);
    let u = z[1] / z[0];
    let ring = p.kind == PairKind::Ring;
    let angle = p.angle.to_radians();
    // the gears in the middle of the face as spur gears on parallel axes (bevel gears: those of
    // their back cones), and what they run like
    struct Mid {
        module: f64,
        like: [f64; 2],
        d1: f64,
        u: f64,
        cone: f64,
    }
    let (beta, mid) = match &laid.parts {
        [Element::Bevel(a), Element::Bevel(b)] => {
            let (a, b) = (a.cut(), b.cut());
            let m = p.module * (1.0 - 0.5 * p.width / a.long());
            let like = [z[0] / a.cone.cos(), z[1] / b.cone.cos()];
            (
                0.0,
                Mid {
                    module: m,
                    like,
                    d1: m * like[0],
                    u: like[1] / like[0],
                    cone: a.cone,
                },
            )
        }
        _ => {
            let beta = p.helix.to_radians().abs();
            let m = p.module;
            // (a helical tooth is like one of a gear with more teeth)
            let lean = (beta.sin() * angle.cos()).asin();
            let virt = lean.cos().powi(2) * beta.cos();
            (
                beta,
                Mid {
                    module: m,
                    like: z.map(|z| z / virt),
                    d1: m * z[0] / beta.cos(),
                    u,
                    cone: 0.0,
                },
            )
        }
    };
    let own_d1 = if mid.cone > 0.0 {
        mid.module * z[0]
    } else {
        mid.d1
    };
    let force = 2000.0 * t1 / own_d1;
    let speed = PI * own_d1 * w.speed / 60_000.0;
    let across = (angle.tan() / beta.cos()).atan();
    let (runs_at, contact) = match &laid.run {
        Some(r) => (r.runs_at, r.contact),
        None => {
            // the two back-cone gears without shift between them
            let a = |k: usize| nurbix_brep::gear::Teeth {
                shift: laid.shift[k],
                ..nurbix_brep::gear::Teeth::new((mid.like[k].round() as u32).max(5), mid.module)
            };
            let (a, b) = (a(0), a(1));
            let apart = a.pitch_radius() + b.pitch_radius();
            let r = nurbix_brep::gear::pair(&a, &b, false, p.width, apart);
            (across, r.map_or([1.5, 0.0], |r| r.contact))
        }
    };
    let [ea, eb] = contact;
    let lean = (beta.sin() * angle.cos()).asin();
    let eb1 = eb.min(1.0);
    // running faster shakes the teeth more (ISO 6336-1, method C)
    let q = w.quality.clamp(5.0, 9.0);
    let part = |t: [f64; 5]| {
        let k = ((q - 5.0).floor() as usize).min(3);
        t[k] + (t[k + 1] - t[k]) * (q - 5.0 - k as f64)
    };
    let shake = |k1: f64, k2: f64| {
        let load = (w.shocks * force / p.width).max(100.0);
        1.0 + (k1 / load + k2) * speed * z[0] / 100.0 * (u * u / (1.0 + u * u)).sqrt()
    };
    let spur = shake(part([7.5, 14.9, 26.8, 39.1, 52.8]), 0.0193);
    let helical = shake(part([6.7, 13.3, 23.9, 34.8, 47.0]), 0.0087);
    let kv = spur - eb1 * (spur - helical);
    // the flanks
    let zh = (2.0 * lean.cos() * runs_at.cos() / (across.cos().powi(2) * runs_at.sin())).sqrt();
    let ze = |cast: bool| if cast { 170.0 } else { 189.8 };
    let zeps = match eb >= 1.0 {
        true => (1.0 / ea).sqrt(),
        false => ((4.0 - ea).max(1.0) / 3.0 * (1.0 - eb) + eb / ea).sqrt(),
    };
    let zb = 1.0 / beta.cos().sqrt();
    let side = if ring {
        (mid.u - 1.0) / mid.u
    } else {
        (mid.u + 1.0) / mid.u
    };
    let cast = s1.0.contains("cast") || s2.0.contains("cast");
    let factors = w.shocks * kv * w.uneven;
    let even = zh * ze(cast) * zeps * zb * (force / (mid.d1 * p.width) * side).sqrt();
    // where only one pair of teeth touches it is a little more
    let alone = match &laid.run {
        Some(_) if !ring => {
            let r = |k: usize| match &laid.parts[k] {
                Element::Gear(g) => g.cut().tip_radius() / g.cut().base_radius(),
                _ => 1.1,
            };
            let long = |k: usize| (r(k).powi(2) - 1.0).max(0.0).sqrt();
            let m1 = (long(0) - 2.0 * PI / z[0]) * (long(1) - (ea - 1.0) * 2.0 * PI / z[1]);
            let m = if m1 > 0.0 {
                (runs_at.tan() / m1.sqrt()).max(1.0)
            } else {
                1.0
            };
            m - eb1 * (m - 1.0)
        }
        _ => 1.0,
    };
    let pressure = alone * even * factors.sqrt();
    // the feet
    let yeps = 0.25 + 0.75 / (ea / lean.cos().powi(2));
    let ybeta = 1.0 - eb1 * beta.to_degrees().min(30.0) / 120.0;
    let base = force / (p.width * mid.module) * yeps * ybeta * factors;
    let bending = [0, 1].map(|k| {
        let (shift, shorter) = match &laid.parts[k] {
            Element::Gear(g) => (g.shift, g.shorter / p.module),
            Element::Bevel(g) => (g.shift, 0.0),
            // (a ring's teeth are as stout as a rack's)
            _ => (0.0, 0.0),
        };
        let teeth = if ring && k == 1 { 400.0 } else { mid.like[k] };
        let [form, notch] = foot(
            Like {
                teeth,
                shift,
                high: 1.0 + shift - shorter,
            },
            angle,
        );
        base * form * notch
    });
    let turns = [60.0 * w.speed * w.hours, 60.0 * w.speed * w.hours / u];
    let steels = [s1, s2];
    let safe = [0, 1].map(|k| {
        let (_, flank, feet, hard) = steels[k];
        let [zn, yn] = times(turns[k], hard);
        // (oil, roughness and speed take a little of what flanks bear)
        [0.92 * flank * zn / pressure, 2.0 * feet * yn / bending[k]]
    });
    let forces = match mid.cone > 0.0 {
        true => [
            force,
            force * angle.tan() * mid.cone.cos(),
            force * angle.tan() * mid.cone.sin(),
        ],
        false => [
            force,
            force * across.tan(),
            if p.double { 0.0 } else { force * beta.tan() },
        ],
    };
    Ok(Told {
        forces,
        feet: safe.map(|s| s[1]),
        flanks: safe.map(|s| s[0]),
        bending,
        pressure,
        efficiency: None,
        torque: [t1, t1 * u],
        speed,
    })
}

fn worm_told(worm: &super::Worm, p: &Pair, w: &Work, t1: f64) -> Told {
    let lean = (worm.starts.round() * p.module / p.diameter).atan();
    let slide = PI * p.diameter * w.speed / 60_000.0 / lean.cos();
    // steel on bronze in oil: the faster it slides, the better the oil carries it
    let rub = (0.055 / (slide.max(0.05)).powf(0.35)).clamp(0.015, 0.12);
    let rub = (rub / p.angle.to_radians().cos()).atan();
    let eff = lean.tan() / (lean + rub).tan();
    let t2 = t1 * eff / p.ratio();
    let along = 2000.0 * t2 / (p.module * p.teeth[1].round());
    let turning = 2000.0 * t1 / p.diameter;
    Told {
        forces: [turning, along * p.angle.to_radians().tan(), along],
        efficiency: Some((eff, lean <= rub)),
        torque: [t1, t2],
        speed: slide,
        ..Default::default()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn feet_are_as_stout_as_the_charts_say() {
        // the form factor for the tool of ISO 53 A, no shift: 2.8 for 20 teeth, 2.5 for 30, 2.2
        // for 100, and 2.06 for a rack
        for (z, want) in [(20.0, 2.8), (30.0, 2.53), (100.0, 2.18), (4000.0, 2.06)] {
            let [form, notch] = foot(
                Like {
                    teeth: z,
                    shift: 0.0,
                    high: 1.0,
                },
                20f64.to_radians(),
            );
            assert!((form / want - 1.0).abs() < 0.025, "{z}: {form}");
            assert!((1.5..2.1).contains(&notch), "{z}: {notch}");
        }
    }

    #[test]
    fn a_pair_of_gears_bears_what_it_should() {
        let p = Pair {
            teeth: [20.0, 60.0],
            module: 3.0,
            width: 30.0,
            shift: Some([0.0; 2]),
            ..Default::default()
        };
        let laid = p.laid().unwrap();
        let w = Work {
            power: 10.0,
            speed: 1000.0,
            ..Default::default()
        };
        let t = carried(&p, &laid, &w).unwrap();
        assert!(
            (t.torque[0] - 95.49).abs() < 0.01 && (t.torque[1] - 286.5).abs() < 0.1,
            "{t:?}"
        );
        // 2 T / d, and that by the tangent of the pressure angle
        assert!(
            (t.forces[0] - 3183.1).abs() < 0.5
                && (t.forces[1] - 1158.6).abs() < 0.5
                && t.forces[2] == 0.0,
            "{t:?}"
        );
        // twice the torque: twice the stress at the feet, half as much again (√2) on the flanks
        let twice = carried(
            &p,
            &laid,
            &Work {
                power: 20.0,
                ..w.clone()
            },
        )
        .unwrap();
        assert!(
            (1.8..2.0).contains(&(twice.bending[0] / t.bending[0])),
            "{t:?} {twice:?}"
        );
        assert!((1.34..1.4143).contains(&(twice.pressure / t.pressure)));
        // tempered steel pits where case-hardened does not
        let soft = Work {
            steel: [STEELS[5].0.into(), STEELS[5].0.into()],
            ..w
        };
        let soft = carried(&p, &laid, &soft).unwrap();
        assert!(
            soft.flanks[0] < 1.0 && t.flanks[0] > 1.0 && !soft.notes().is_empty(),
            "{soft:?} {t:?}"
        );
    }

    #[test]
    fn a_steep_worm_loses_less() {
        let p = |z: f64| Pair {
            kind: PairKind::Worm,
            teeth: [z, 40.0],
            module: 4.0,
            diameter: 40.0,
            width: 28.0,
            ..Default::default()
        };
        let of = |z: f64| {
            let p = p(z);
            carried(
                &p,
                &p.laid().unwrap(),
                &Work {
                    power: 1.0,
                    speed: 1500.0,
                    ..Default::default()
                },
            )
            .unwrap()
        };
        let (one, four) = (of(1.0), of(4.0));
        let (a, b) = (one.efficiency.unwrap(), four.efficiency.unwrap());
        assert!(
            (0.55..0.8).contains(&a.0) && (0.82..0.95).contains(&b.0) && !b.1,
            "{a:?} {b:?}"
        );
    }
}
