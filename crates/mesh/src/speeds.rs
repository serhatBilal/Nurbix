//! Cutting data: how fast a tool turns and goes through a material, and what that asks of the
//! machine and of the tool.
//!
//! The speeds and the chips are moderate values between what several makers of tools publish
//! (general tables of Haas, Tungaloy and Sandvik Coromant; a university workshop's table for
//! high-speed steel), rounded: a start to go on from, for a sound machine and short tools. Forces after
//! Kienzle: a chip `h` mm thick takes `kc · h^-mc` N for each mm² of it.

use std::f64::consts::PI;

/// What is cut.
#[derive(Debug, PartialEq)]
pub struct Material {
    pub key: &'static str,
    pub name: &'static str,
    /// Some that belong to it.
    pub like: &'static str,
    /// Cutting speeds (m/min) of milling with high-speed steel and with carbide, half the tool in
    /// the work; of drilling; of tapping; of turning with a carbide insert, roughing and finishing
    /// (0: not done).
    mill: [f64; 2],
    drill: [f64; 2],
    tap: f64,
    turn: [f64; 2],
    /// The chip a tooth of a 10 mm mill takes (mm), a 10 mm drill's way per turn (mm).
    tooth: f64,
    bore: f64,
    /// The force on a chip 1 mm thick (N/mm²) and how it grows on thinner ones.
    kc: f64,
    mc: f64,
    /// How readily it is cut deep: the depth of a cut is this share of what suits mild steel.
    deep: f64,
}

macro_rules! materials {
    ($($key:literal $name:literal $like:literal $mill:tt $drill:tt $tap:literal $turn:tt
        $tooth:literal $bore:literal $kc:literal $mc:literal $deep:literal;)*) => {
        pub const MATERIALS: &[Material] = &[$(Material {
            key: $key, name: $name, like: $like, mill: $mill, drill: $drill, tap: $tap,
            turn: $turn, tooth: $tooth, bore: $bore, kc: $kc, mc: $mc, deep: $deep,
        }),*];
    };
}

materials! {
    "mild-steel" "Mild steel" "S235, C15, 1018, A36"
        [30.0, 170.0] [28.0, 90.0] 12.0 [200.0, 280.0] 0.05 0.19 1700.0 0.22 1.0;
    "carbon-steel" "Medium carbon steel" "C45, 1045"
        [24.0, 140.0] [24.0, 85.0] 10.0 [170.0, 240.0] 0.048 0.19 2000.0 0.2 0.9;
    "alloy-steel" "Alloy steel, hardened and tempered" "42CrMo4, 4140, about 300 HB"
        [17.0, 105.0] [18.0, 70.0] 7.0 [130.0, 180.0] 0.04 0.17 2300.0 0.24 0.75;
    "tool-steel" "Tool steel, annealed" "1.2379, D2, H13"
        [14.0, 90.0] [14.0, 60.0] 5.0 [100.0, 140.0] 0.038 0.14 2400.0 0.23 0.7;
    "hard-steel" "Hardened steel, 45 to 55 HRC" "quenched tool steel"
        [0.0, 45.0] [0.0, 25.0] 0.0 [40.0, 50.0] 0.022 0.08 4000.0 0.25 0.25;
    "stainless" "Stainless steel, austenitic" "1.4301, 304, 316"
        [12.0, 75.0] [12.0, 45.0] 5.0 [120.0, 160.0] 0.032 0.11 2200.0 0.23 0.6;
    "stainless-magnetic" "Stainless steel, magnetic" "1.4021, 420, 430"
        [18.0, 100.0] [18.0, 65.0] 6.0 [140.0, 190.0] 0.034 0.14 1900.0 0.23 0.7;
    "grey-iron" "Grey cast iron" "EN-GJL-250, class 35"
        [26.0, 140.0] [28.0, 90.0] 9.0 [160.0, 220.0] 0.05 0.22 1150.0 0.26 1.0;
    "ductile-iron" "Ductile cast iron" "EN-GJS-500-7"
        [20.0, 120.0] [22.0, 75.0] 8.0 [140.0, 190.0] 0.045 0.19 1350.0 0.25 0.9;
    "aluminium" "Aluminium, wrought" "6082, 6061, 7075"
        [90.0, 350.0] [65.0, 150.0] 18.0 [350.0, 500.0] 0.08 0.2 700.0 0.23 1.2;
    "aluminium-cast" "Aluminium, cast" "AlSi9Cu3, A380"
        [60.0, 260.0] [50.0, 130.0] 15.0 [250.0, 350.0] 0.075 0.2 750.0 0.25 1.2;
    "brass" "Brass" "CuZn39Pb3, C360"
        [60.0, 220.0] [60.0, 130.0] 15.0 [200.0, 300.0] 0.06 0.2 750.0 0.2 1.1;
    "bronze" "Bronze" "CuSn8, CuAl10Ni"
        [28.0, 130.0] [28.0, 80.0] 8.0 [140.0, 190.0] 0.05 0.17 1400.0 0.2 0.9;
    "copper" "Copper" "Cu-ETP, C110"
        [45.0, 180.0] [40.0, 90.0] 8.0 [180.0, 250.0] 0.05 0.15 1200.0 0.22 0.9;
    "titanium" "Titanium alloy" "Ti-6Al-4V"
        [12.0, 45.0] [11.0, 30.0] 3.0 [45.0, 60.0] 0.03 0.09 1400.0 0.23 0.6;
    "nickel" "Nickel alloy" "Inconel 718, 625"
        [5.0, 22.0] [5.0, 15.0] 2.0 [28.0, 40.0] 0.026 0.06 2700.0 0.25 0.3;
    "plastic" "Plastic" "POM, PA, PE, acrylic"
        [100.0, 280.0] [50.0, 100.0] 12.0 [200.0, 300.0] 0.11 0.2 180.0 0.2 1.8;
    "laminate" "Fibre laminate" "G10, GRP, CFRP"
        [25.0, 140.0] [20.0, 70.0] 4.0 [80.0, 120.0] 0.04 0.08 500.0 0.3 0.9;
    "softwood" "Softwood, plywood, MDF" "pine, birch ply"
        [300.0, 700.0] [60.0, 120.0] 0.0 [300.0, 400.0] 0.25 0.3 25.0 0.35 1.8;
    "hardwood" "Hardwood" "beech, oak"
        [250.0, 600.0] [50.0, 100.0] 0.0 [250.0, 350.0] 0.2 0.25 45.0 0.35 1.4;
    "foam" "Model board, foam" "PU board, XPS"
        [300.0, 700.0] [80.0, 150.0] 0.0 [300.0, 400.0] 0.3 0.3 12.0 0.3 2.5;
}

impl Material {
    pub fn find(key: &str) -> Option<&'static Material> {
        let key = key.trim();
        let same =
            |m: &&Material| m.key.eq_ignore_ascii_case(key) || m.name.eq_ignore_ascii_case(key);
        MATERIALS.iter().find(same)
    }
}

/// What a tool's edges are of.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Edge {
    Hss,
    #[default]
    Carbide,
}

/// What a tool does.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Does {
    /// Mills, with a flat end or round corners of this radius (half the diameter: a ball).
    Mill {
        corner: f64,
    },
    Drill,
    Ream,
    /// A thread of this pitch.
    Tap {
        pitch: f64,
    },
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Tool {
    pub does: Does,
    pub edge: Edge,
    pub diameter: f64,
    pub teeth: u32,
    /// How far it stands out of its holder (0: not known, four diameters taken).
    pub reach: f64,
}

/// How a mill stands in the work.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Cut {
    /// How much of its width cuts, and how deep it is in (mm).
    pub wide: f64,
    pub deep: f64,
    /// It is never in the work wider than that: no corner it fills, no slot. Its chips can then be
    /// made as thick as they should be.
    pub steady: bool,
}

/// What the machine can do (0: not known).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Limits {
    pub rpm: f64,
    /// mm/min.
    pub feed: f64,
    /// Of the spindle's motor (kW).
    pub power: f64,
}

/// How hard it is to be worked.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Pace {
    /// A light machine, a long tool, a part that gives way.
    Careful,
    #[default]
    Usual,
    /// A stiff machine with plenty of coolant.
    Hard,
}

impl Pace {
    pub const ALL: [Pace; 3] = [Pace::Careful, Pace::Usual, Pace::Hard];

    pub fn key(self) -> &'static str {
        ["careful", "usual", "hard"][self as usize]
    }

    /// Of the cutting speed, and of the chip.
    fn factors(self) -> [f64; 2] {
        [[0.75, 0.8], [1.0, 1.0], [1.2, 1.15]][self as usize]
    }
}

/// What a cut asks for.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Load {
    /// m/min, where the tool cuts.
    pub speed: f64,
    /// The way for each tooth (mm), for a drill or a tap the way per turn.
    pub tooth: f64,
    /// cm³/min.
    pub removed: f64,
    /// Of the spindle's motor (kW), a fifth of it lost on the way.
    pub power: f64,
    /// N·m.
    pub torque: f64,
    /// What pushes a mill aside, or a drill back (N).
    pub force: f64,
    /// How far a mill's tip gives way (mm).
    pub bend: f64,
}

/// What kept a tool from cutting as it should.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Held {
    /// The spindle does not turn so fast.
    Speed,
    /// The machine does not go so fast.
    Feed,
    /// The motor is not that strong.
    Power,
}

/// How a tool should run.
#[derive(Clone, Debug, PartialEq)]
pub struct Data {
    pub rpm: f64,
    /// mm/min, and straight down into the material.
    pub feed: f64,
    pub plunge: f64,
    pub load: Load,
    pub held: Vec<Held>,
}

/// Few spindles turn faster; taken where the machine's own is not known.
const FASTEST: f64 = 24_000.0;
/// What of the motor's power reaches the tool.
const REACHES: f64 = 0.8;

/// A tooth's chip by the mill's diameter, and a drill's way per turn: shares of a 10 mm tool's.
const MILLS: &[[f64; 2]] = &[
    [0.5, 0.035],
    [1.0, 0.08],
    [2.0, 0.18],
    [3.0, 0.29],
    [4.0, 0.42],
    [6.0, 0.63],
    [8.0, 0.8],
    [10.0, 1.0],
    [12.0, 1.2],
    [16.0, 1.6],
    [20.0, 1.85],
    [25.0, 2.0],
    [50.0, 2.5],
];
const DRILLS: &[[f64; 2]] = &[
    [0.5, 0.08],
    [1.0, 0.17],
    [2.0, 0.31],
    [3.0, 0.43],
    [4.0, 0.54],
    [6.0, 0.76],
    [8.0, 0.87],
    [10.0, 1.0],
    [13.0, 1.15],
    [16.0, 1.35],
    [20.0, 1.55],
    [30.0, 1.9],
];
/// The cutting speed by the share of the mill's width in the work, and how deep it may go (in
/// diameters, mild steel).
const SPEEDS: &[[f64; 2]] = &[[0.1, 1.3], [0.5, 1.0], [1.0, 0.75]];
const DEPTHS: &[[f64; 2]] = &[[0.1, 2.0], [0.25, 1.5], [0.5, 1.0], [1.0, 0.6]];

/// The value at `x` between those of a table (beyond its ends, theirs).
fn between(table: &[[f64; 2]], x: f64) -> f64 {
    let k = table.partition_point(|p| p[0] <= x);
    match (k.checked_sub(1).map(|k| table[k]), table.get(k)) {
        (None, _) => table[0][1],
        (Some(a), None) => a[1],
        (Some(a), Some(b)) => a[1] + (b[1] - a[1]) * (x - a[0]) / (b[0] - a[0]),
    }
}

/// A number to three places that count, as one would set it.
fn round(v: f64) -> f64 {
    if v <= 0.0 || !v.is_finite() {
        return 0.0;
    }
    let step = 10f64.powf(v.log10().floor() - 2.0);
    let step = if v / step >= 300.0 { 5.0 * step } else { step };
    (v / step).round() * step
}

impl Tool {
    fn teeth(&self) -> f64 {
        f64::from(self.teeth.max(1))
    }

    /// The diameter that cuts where the tool is `deep` in the work: a ball's tip is narrower.
    fn across(&self, deep: f64) -> f64 {
        let Does::Mill { corner } = self.does else {
            return self.diameter;
        };
        let r = corner.clamp(0.0, 0.5 * self.diameter);
        if r <= 0.0 || deep >= r {
            return self.diameter;
        }
        // (never less than half: the speed is not driven up without end at the tip)
        let deep = deep.max(0.0);
        let d = self.diameter - 2.0 * r + 2.0 * (deep * (2.0 * r - deep)).sqrt();
        d.max(0.5 * self.diameter)
    }
}

/// How thick the thickest chip is for each mm of a tooth's way, `w` of the tool in the work.
fn thickest(w: f64) -> f64 {
    match w < 0.5 {
        true => 2.0 * (w * (1.0 - w)).sqrt(),
        false => 1.0,
    }
}

/// What a tool asks for that runs at `rpm` and `feed` (mm/min).
pub fn load(m: &Material, t: &Tool, cut: &Cut, rpm: f64, feed: f64) -> Load {
    let (rpm, feed) = (rpm.max(1e-9), feed.max(0.0));
    let kc = |h: f64| m.kc * h.max(1e-4).powf(-m.mc);
    let d = t.diameter;
    if let Does::Mill { .. } = t.does {
        let across = t.across(cut.deep);
        let w = (cut.wide / across).clamp(1e-4, 1.0);
        let (wide, deep) = (w * across, cut.deep.max(0.0));
        let tooth = feed / (rpm * t.teeth());
        // the angle a tooth cuts through, and its chip on the average
        let angle = (1.0 - 2.0 * w).acos();
        let mean = 2.0 * tooth * w / angle;
        let removed = wide * deep * feed / 1000.0;
        let power = removed * kc(mean) / 60_000.0;
        let most = tooth * thickest(w);
        let force = kc(most) * most * deep * (t.teeth() * angle / (2.0 * PI)).max(1.0);
        // a bar as thick as the core between the flutes, held in the holder
        let reach = if t.reach > 0.0 { t.reach } else { 4.0 * d };
        let stiff = match t.edge {
            Edge::Carbide => 600_000.0,
            Edge::Hss => 210_000.0,
        };
        let core = PI * (0.8 * d).powi(4) / 64.0;
        return Load {
            speed: PI * across * rpm / 1000.0,
            tooth,
            removed,
            power: power / REACHES,
            torque: power * 30_000.0 / (PI * rpm),
            force,
            bend: force * reach.powi(3) / (3.0 * stiff * core),
        };
    }
    let turn = feed / rpm;
    let speed = PI * d * rpm / 1000.0;
    if let Does::Tap { pitch } = t.does {
        let torque = pitch * pitch * d * m.kc / 8000.0;
        let power = torque * PI * rpm / 30_000.0;
        return Load {
            speed,
            tooth: turn,
            power: power / REACHES,
            torque,
            ..Load::default()
        };
    }
    // (a reamer takes a tenth of its diameter: a twentieth on each side)
    let share = if t.does == Does::Drill { 1.0 } else { 0.19 };
    let removed = PI * d * d / 4.0 * share * feed / 1000.0;
    let point = 59f64.to_radians().sin();
    let chip = turn / t.teeth().max(2.0) * point;
    let power = removed * kc(chip) / 60_000.0;
    Load {
        speed,
        tooth: turn,
        removed,
        power: power / REACHES,
        torque: power * 30_000.0 / (PI * rpm),
        force: 0.5 * kc(chip) * 0.5 * d * turn * point * share,
        bend: 0.0,
    }
}

/// How deep a mill may go that cuts `wide` (mm).
pub fn deepest(m: &Material, t: &Tool, wide: f64) -> f64 {
    let w = (wide / t.diameter).clamp(0.0, 1.0);
    let edge = match t.edge {
        Edge::Carbide => 1.0,
        Edge::Hss => 0.7,
    };
    let v = between(DEPTHS, w) * m.deep * edge * t.diameter;
    (v * 20.0).round() / 20.0
}

/// How `t` should run in `m`, on a machine that can do so much.
pub fn data(
    m: &Material,
    t: &Tool,
    cut: &Cut,
    pace: Pace,
    limits: &Limits,
) -> Result<Data, String> {
    let d = t.diameter;
    if !(d > 0.0 && d.is_finite()) {
        return Err("the tool has no diameter".into());
    }
    let e = t.edge as usize;
    let [faster, thicker] = pace.factors();
    let hole = |share: f64| (share * m.drill[e], share);
    let (speed, across, way) = match t.does {
        Does::Mill { .. } => {
            let across = t.across(cut.deep);
            let w = (cut.wide / across).clamp(0.0, 1.0);
            // (a tool that fills corners has them to get through too)
            let in_it = if cut.steady { w } else { w.max(0.5) };
            let thin = if cut.steady {
                thickest(w.max(0.02))
            } else {
                1.0
            };
            let tooth = m.tooth * between(MILLS, d) * thicker / thin.max(0.5);
            (
                m.mill[e] * between(SPEEDS, in_it),
                across,
                tooth * t.teeth(),
            )
        }
        Does::Drill => (hole(1.0).0, d, m.bore * between(DRILLS, d) * thicker),
        Does::Ream => (hole(0.45).0, d, 1.3 * m.bore * between(DRILLS, d) * thicker),
        Does::Tap { pitch } => (m.tap, d, pitch),
    };
    if speed <= 0.0 {
        return Err(match (t.does, t.edge) {
            (Does::Tap { .. }, _) => "no thread is tapped in this material".into(),
            _ => "high-speed steel does not cut this material: take carbide".to_string(),
        });
    }
    if way <= 0.0 {
        return Err("the tap has no pitch".into());
    }
    let mut held = Vec::new();
    let most = if limits.rpm > 0.0 {
        limits.rpm
    } else {
        FASTEST
    };
    let mut rpm = speed * faster * 1000.0 / (PI * across);
    if rpm > most {
        rpm = most;
        held.push(Held::Speed);
    }
    let mut way = way;
    if limits.feed > 0.0 && rpm * way > limits.feed {
        // turned slower so that the chips stay thick, down to half the speed
        let share = limits.feed / (rpm * way);
        let tied = matches!(t.does, Does::Tap { .. });
        rpm *= if tied { share } else { share.max(0.5) };
        way = way.min(limits.feed / rpm);
        held.push(Held::Feed);
    }
    if limits.power > 0.0 {
        let need = |rpm: f64, way: f64| load(m, t, cut, rpm, rpm * way).power;
        let asked = need(rpm, way);
        if asked > limits.power {
            held.push(Held::Power);
            if !matches!(t.does, Does::Tap { .. }) {
                let share = (limits.power / asked).powf(1.0 / (1.0 - m.mc));
                way *= share.max(0.5);
            }
            rpm *= (limits.power / need(rpm, way)).min(1.0);
        }
    }
    let (rpm, feed) = match t.does {
        // (a tap's feed is its pitch for each turn, to the last digit)
        Does::Tap { pitch } => {
            let rpm = round(rpm).round();
            (rpm, rpm * pitch)
        }
        _ => (round(rpm).round(), round(rpm * way)),
    };
    // straight down a mill takes what a drill would of its teeth, no more than a third of the feed
    let plunge = match t.does {
        Does::Mill { .. } => round(feed / 3.0),
        _ => feed,
    };
    Ok(Data {
        rpm,
        feed,
        plunge,
        load: load(m, t, cut, rpm, feed),
        held,
    })
}

/// How a carbide insert turns a material in a lathe.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Turn {
    /// Cutting speeds of roughing and of finishing (m/min).
    pub speed: [f64; 2],
    /// Shares of the feed and of the depth that suit the insert in mild steel.
    pub feed: f64,
    pub deep: f64,
}

pub fn turning(m: &Material, pace: Pace) -> Turn {
    Turn {
        speed: m.turn.map(|v| round(v * pace.factors()[0])),
        feed: (m.bore / 0.19).sqrt().clamp(0.5, 1.0),
        deep: m.deep.sqrt().clamp(0.4, 1.0),
    }
}

/// What turning asks for at `speed` (m/min) and `feed` (mm a turn), `deep` on the radius, with an
/// edge that stands at `lead` degrees to the way it goes. (The torque is the work's own: it is
/// not told.)
pub fn turned(m: &Material, speed: f64, feed: f64, deep: f64, lead: f64) -> Load {
    let chip = (feed * lead.to_radians().sin().abs()).max(1e-4);
    let force = m.kc * chip.powf(-m.mc) * feed * deep;
    Load {
        speed,
        tooth: feed,
        removed: speed * feed * deep,
        power: speed * force / 60_000.0 / REACHES,
        force,
        ..Load::default()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn mill(d: f64, teeth: u32) -> Tool {
        Tool {
            does: Does::Mill { corner: 0.0 },
            edge: Edge::Carbide,
            diameter: d,
            teeth,
            reach: 0.0,
        }
    }

    fn cut(wide: f64, deep: f64, steady: bool) -> Cut {
        Cut { wide, deep, steady }
    }

    fn of(key: &str) -> &'static Material {
        Material::find(key).unwrap()
    }

    #[test]
    fn power_is_what_the_books_work_out() {
        // 50 mm of a 100 mm head, 4 mm deep, 1000 mm/min: 200 cm³/min
        let t = Tool {
            diameter: 100.0,
            teeth: 5,
            ..mill(100.0, 5)
        };
        let m = of("mild-steel");
        let l = load(m, &t, &cut(50.0, 4.0, true), 1000.0, 1000.0);
        assert!((l.removed - 200.0).abs() < 1e-9 && (l.tooth - 0.2).abs() < 1e-12);
        // hm = 2 · fz · ae/D / (pi/2)
        let hm: f64 = 2.0 * 0.2 * 0.5 / (PI / 2.0);
        let kc = 1700.0 * hm.powf(-0.22);
        let cutting = 50.0 * 4.0 * 1000.0 * kc / 60e6;
        assert!((l.power - cutting / 0.8).abs() < 1e-9, "{l:?}");
        assert!((l.torque - cutting * 9549.3 / 1000.0).abs() < 1e-2);
        // a 20 mm drill, 0.3 mm a turn at 500 rpm: Pc = f · vc · D · kc / 240 000
        let drill = Tool {
            does: Does::Drill,
            teeth: 2,
            ..mill(20.0, 2)
        };
        let l = load(m, &drill, &cut(0.0, 0.0, false), 500.0, 150.0);
        let h = 0.15 * 59f64.to_radians().sin();
        let pc = 0.3 * (PI * 20.0 * 0.5) * 20.0 * 1700.0 * h.powf(-0.22) / 240_000.0;
        assert!((l.power * 0.8 - pc).abs() < 1e-9, "{} {pc}", l.power * 0.8);
    }

    #[test]
    fn tools_run_near_what_their_makers_say() {
        let none = Limits::default();
        let run = |k: &str, t: &Tool, c: &Cut| data(of(k), t, c, Pace::Usual, &none).unwrap();
        // slots a diameter deep with a 10 mm mill: 84 m/min and 0.048 mm in steel, 61 and 0.03
        // in stainless, 49 and 0.03 in titanium (a maker's table)
        for (k, speed, tooth) in [
            ("carbon-steel", 84.0, 0.048),
            ("stainless", 61.0, 0.0305),
            ("titanium", 49.0, 0.0305),
            ("grey-iron", 79.0, 0.041),
        ] {
            let l = run(k, &mill(10.0, 5), &cut(10.0, 5.0, false)).load;
            assert!((0.6..1.5).contains(&(l.speed / speed)), "{k}: {l:?}");
            assert!((0.7..1.4).contains(&(l.tooth / tooth)), "{k}: {l:?}");
        }
        // drills of carbide: 10 mm in steel 100 m/min and 0.19 to 0.27 mm a turn; 5 mm in
        // stainless 50 to 70 and 0.1 to 0.2
        for (k, d, speed, turn) in [
            ("mild-steel", 10.0, [70.0, 110.0], [0.17, 0.28]),
            ("stainless-magnetic", 5.0, [45.0, 75.0], [0.07, 0.2]),
            ("aluminium", 8.0, [100.0, 250.0], [0.14, 0.3]),
        ] {
            let t = Tool {
                does: Does::Drill,
                teeth: 2,
                ..mill(d, 2)
            };
            let l = run(k, &t, &cut(0.0, 0.0, false)).load;
            assert!((speed[0]..speed[1]).contains(&l.speed), "{k}: {l:?}");
            assert!((turn[0]..turn[1]).contains(&l.tooth), "{k}: {l:?}");
        }
    }

    #[test]
    fn a_thin_side_cut_goes_faster_with_the_same_chips() {
        let (m, none) = (of("alloy-steel"), Limits::default());
        let t = mill(12.0, 4);
        let slot = data(m, &t, &cut(12.0, 6.0, false), Pace::Usual, &none).unwrap();
        let side = data(m, &t, &cut(1.2, 6.0, true), Pace::Usual, &none).unwrap();
        assert!(side.rpm > 1.6 * slot.rpm && side.feed > 2.5 * slot.feed);
        let thick = |d: &Data, w: f64| d.load.tooth * thickest(w);
        assert!((thick(&side, 0.1) / thick(&slot, 1.0) - 1.0).abs() < 0.03);
        // a pocket cleared in rings has its corners: its chips are not made up for
        let rings = data(m, &t, &cut(1.2, 6.0, false), Pace::Usual, &none).unwrap();
        assert!((rings.load.tooth / slot.load.tooth - 1.0).abs() < 0.03);
        // and it may go deeper the less wide it cuts
        assert!(deepest(m, &t, 1.2) > 2.5 * deepest(m, &t, 12.0));
        let hss = Tool {
            edge: Edge::Hss,
            ..t
        };
        assert!(deepest(m, &hss, 12.0) < deepest(m, &t, 12.0));
    }

    #[test]
    fn a_small_machine_holds_tools_back() {
        let m = of("aluminium");
        let t = mill(6.0, 3);
        let c = cut(2.4, 3.0, false);
        let free = data(m, &t, &c, Pace::Usual, &Limits::default()).unwrap();
        let limits = Limits {
            rpm: 10_000.0,
            feed: 1000.0,
            power: 0.05,
        };
        let small = data(m, &t, &c, Pace::Usual, &limits).unwrap();
        assert!(small.rpm <= 10_000.0 && small.feed <= 1000.0);
        assert!(small.load.power <= 0.0505, "{small:?}");
        assert_eq!(small.held, [Held::Speed, Held::Feed, Held::Power]);
        assert!(free.held.is_empty() && free.feed > small.feed);
        // a tap keeps its pitch whatever holds it
        let tap = Tool {
            does: Does::Tap { pitch: 1.25 },
            edge: Edge::Hss,
            ..mill(8.0, 3)
        };
        let run = data(m, &tap, &c, Pace::Hard, &limits).unwrap();
        assert!((run.feed - run.rpm * 1.25).abs() < 1e-9 && run.feed <= 1001.0);
    }

    #[test]
    fn a_balls_tip_turns_faster_and_what_cannot_be_cut_is_refused() {
        let (m, none) = (of("hard-steel"), Limits::default());
        let ball = Tool {
            does: Does::Mill { corner: 3.0 },
            ..mill(6.0, 2)
        };
        let c = cut(0.2, 0.2, true);
        let d = data(m, &ball, &c, Pace::Usual, &none).unwrap();
        let flat = data(m, &mill(6.0, 2), &c, Pace::Usual, &none).unwrap();
        assert!(d.rpm > 1.5 * flat.rpm);
        let hss = Tool {
            edge: Edge::Hss,
            ..ball
        };
        assert!(data(m, &hss, &c, Pace::Usual, &none).is_err());
        let tap = Tool {
            does: Does::Tap { pitch: 1.0 },
            ..ball
        };
        assert!(data(of("softwood"), &tap, &c, Pace::Usual, &none).is_err());
        assert!(data(m, &mill(0.0, 2), &c, Pace::Usual, &none).is_err());
    }

    #[test]
    fn every_material_runs_with_every_tool_it_is_cut_with() {
        let limits = Limits {
            rpm: 12_000.0,
            feed: 8000.0,
            power: 7.5,
        };
        for m in MATERIALS {
            assert_eq!(Material::find(m.name), Some(m));
            for d in [0.5, 1.0, 3.0, 8.0, 12.0, 25.0, 63.0] {
                for does in [
                    Does::Mill { corner: 0.0 },
                    Does::Mill { corner: 0.5 * d },
                    Does::Drill,
                    Does::Ream,
                ] {
                    let t = Tool { does, ..mill(d, 4) };
                    let deep = deepest(m, &t, 0.4 * d);
                    let c = cut(0.4 * d, deep, false);
                    let r = data(m, &t, &c, Pace::Usual, &limits).unwrap();
                    let good = [r.rpm, r.feed, r.plunge, r.load.power, r.load.force];
                    assert!(
                        good.iter().all(|v| *v > 0.0 && v.is_finite()),
                        "{} {r:?}",
                        m.key
                    );
                    assert!(
                        r.rpm <= 12_000.0 && r.feed <= 8000.0 && r.load.power < 7.6,
                        "{} {r:?}",
                        m.key
                    );
                    assert!(r.plunge <= r.feed);
                }
            }
            let [rough, fine] = turning(m, Pace::Usual).speed;
            assert!(rough > 0.0 && fine > rough, "{}", m.key);
        }
    }

    #[test]
    fn a_lathe_takes_what_the_books_work_out() {
        // 200 m/min, 0.25 mm a turn, 2 mm deep: 100 cm³/min
        let m = of("mild-steel");
        let l = turned(m, 200.0, 0.25, 2.0, 90.0);
        let kc = 1700.0 * 0.25f64.powf(-0.22);
        assert!((l.removed - 100.0).abs() < 1e-9);
        assert!((l.force - kc * 0.5).abs() < 1e-9);
        assert!(
            (l.power - 100.0 * kc / 60_000.0 / REACHES).abs() < 1e-9,
            "{l:?}"
        );
        // a tougher material is turned slower, with thinner chips and less deep
        let (soft, hard) = (turning(m, Pace::Usual), turning(of("nickel"), Pace::Usual));
        assert!(hard.speed[0] < 0.3 * soft.speed[0] && hard.speed[1] > hard.speed[0]);
        assert!(soft.feed == 1.0 && hard.feed < 0.7 && hard.deep < 0.7);
        for m in MATERIALS {
            let t = turning(m, Pace::Hard);
            assert!(t.speed[0] > 0.0 && t.speed[1] > t.speed[0], "{}", m.key);
        }
    }
}
