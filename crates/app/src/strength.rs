//! Strength studies: what holds a body, what acts on it, what it is made of, and what comes of
//! it: deflection, stress, what stays bent, how long it lasts, how it swings, buckles and warms.
//! A body is worked out as a solid, as a thin wall (see [`thin`]) or as beams (see [`beams`]).
//! The studies are kept in the project; everything here is in the world's axes, millimetres,
//! newtons and MPa unless it says otherwise.

pub mod beams;
pub mod bolts;
pub mod picture;
pub mod report;
pub mod shaken;
pub mod shape;
pub mod solid;
pub mod thin;

use crate::i18n::{tf, tr};
use crate::job::FacePick;
use crate::model::{Body, BuiltCache};
use nurbix_brep::{Part, Surface};
use nurbix_fea::fatigue::{Endurance, Finish, Mean, Swing};
use nurbix_fea::{Load, Material};
use nurbix_nurbs::Vec3;
use serde::{Deserialize, Serialize};

/// What is asked.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum Kind {
    #[default]
    Static,
    Modes,
    Buckling,
    Heat,
    /// Loads or supports swinging at a range of frequencies.
    Harmonic,
    /// Loads or a shake running their course in time.
    Transient,
    /// A shake known by its spectrum.
    Random,
    /// The stiffest shape of a given weight.
    Shape,
}

impl Kind {
    pub const ALL: [Kind; 8] = [
        Kind::Static,
        Kind::Modes,
        Kind::Harmonic,
        Kind::Transient,
        Kind::Random,
        Kind::Buckling,
        Kind::Heat,
        Kind::Shape,
    ];

    /// Whether it ends in the stress under loads that stay as they are.
    pub fn still(self) -> bool {
        matches!(self, Kind::Static | Kind::Shape)
    }

    /// Whether what acts changes in time.
    pub fn shaken(self) -> bool {
        matches!(self, Kind::Harmonic | Kind::Transient | Kind::Random)
    }

    pub fn label(self) -> &'static str {
        match self {
            Kind::Static => "Stress and deflection",
            Kind::Modes => "Natural frequencies",
            Kind::Buckling => "Buckling",
            Kind::Heat => "Heat transfer",
            Kind::Harmonic => "Harmonic response",
            Kind::Transient => "Response in time",
            Kind::Random => "Random vibration",
            Kind::Shape => "Lightest stiff shape (topology)",
        }
    }
}

/// What the body is taken as.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum As {
    #[default]
    Solid,
    /// A wall of one thickness, or a surface given one.
    Thin,
    /// The members of a frame.
    Beams,
}

impl As {
    pub const ALL: [As; 3] = [As::Solid, As::Thin, As::Beams];

    pub fn label(self) -> &'static str {
        match self {
            As::Solid => "Solid",
            As::Thin => "Thin wall (shell)",
            As::Beams => "Beams (frame of members)",
        }
    }
}

/// How the bodies touching the one studied take part.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum Join {
    #[default]
    Alone,
    Glued,
    /// They press on each other without friction.
    Touching,
}

impl Join {
    pub const ALL: [Join; 3] = [Join::Alone, Join::Glued, Join::Touching];

    pub fn label(self) -> &'static str {
        match self {
            Join::Alone => "Only this body",
            Join::Glued => "Glued to neighbours",
            Join::Touching => "Pressing on neighbours",
        }
    }
}

/// A material, as far as the studies need it.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Stuff {
    pub name: String,
    /// MPa.
    pub young: f64,
    pub poisson: f64,
    /// t/mm³ (7.85e-9: steel).
    pub density: f64,
    /// Yield and tensile strength (MPa).
    pub yields: f64,
    pub breaks: f64,
    /// How much stiffness is left beyond the yield strength (MPa).
    pub hardens: f64,
    /// Millionths of its length for each degree.
    pub grows: f64,
    /// W/(m·K).
    pub conducts: f64,
    /// The amplitude borne for many swings (MPa); 0: by its strength, or not known.
    pub endures: f64,
    /// Whether that is borne for ever (steels), or its line goes on.
    pub forever: bool,
}

impl Default for Stuff {
    fn default() -> Stuff {
        Stuff::at(0)
    }
}

/// name, E, ν, density (10⁻⁹ t/mm³), yield, tensile, hardening, growth, conductivity,
/// endurance, for ever. Usual least values; what is bought has its own certificate.
#[allow(clippy::type_complexity)]
const STUFFS: [(&str, [f64; 9], bool); 17] = [
    (
        "Steel S235",
        [210e3, 0.3, 7.85, 235.0, 360.0, 1000.0, 12.0, 50.0, 0.0],
        true,
    ),
    (
        "Steel S355",
        [210e3, 0.3, 7.85, 355.0, 510.0, 1000.0, 12.0, 45.0, 0.0],
        true,
    ),
    (
        "Steel C45, normalised",
        [210e3, 0.3, 7.85, 340.0, 620.0, 1200.0, 11.5, 48.0, 0.0],
        true,
    ),
    (
        "Steel 42CrMo4, quenched and tempered",
        [210e3, 0.3, 7.85, 750.0, 1000.0, 1200.0, 11.5, 42.0, 0.0],
        true,
    ),
    (
        "Stainless steel 1.4301 (304)",
        [200e3, 0.3, 7.9, 210.0, 520.0, 1500.0, 16.0, 15.0, 0.0],
        true,
    ),
    (
        "Stainless steel 1.4401 (316)",
        [200e3, 0.3, 8.0, 220.0, 530.0, 1500.0, 16.0, 15.0, 0.0],
        true,
    ),
    (
        "Ductile iron EN-GJS-400-15",
        [169e3, 0.275, 7.1, 250.0, 400.0, 1500.0, 12.5, 36.0, 180.0],
        true,
    ),
    (
        "Aluminium 6061-T6",
        [69e3, 0.33, 2.7, 276.0, 310.0, 500.0, 23.6, 167.0, 97.0],
        false,
    ),
    (
        "Aluminium 7075-T6",
        [71.7e3, 0.33, 2.81, 503.0, 572.0, 600.0, 23.4, 130.0, 159.0],
        false,
    ),
    (
        "Titanium Ti-6Al-4V",
        [114e3, 0.34, 4.43, 830.0, 900.0, 900.0, 8.6, 6.7, 450.0],
        true,
    ),
    (
        "Brass CuZn39Pb3",
        [97e3, 0.34, 8.47, 200.0, 380.0, 800.0, 20.6, 123.0, 0.0],
        false,
    ),
    (
        "Copper",
        [117e3, 0.34, 8.94, 200.0, 240.0, 300.0, 16.5, 390.0, 0.0],
        false,
    ),
    (
        "ABS",
        [2300.0, 0.35, 1.05, 40.0, 42.0, 10.0, 90.0, 0.17, 0.0],
        false,
    ),
    (
        "PLA",
        [3300.0, 0.36, 1.24, 50.0, 55.0, 10.0, 68.0, 0.13, 0.0],
        false,
    ),
    (
        "PETG",
        [2100.0, 0.38, 1.27, 47.0, 50.0, 10.0, 60.0, 0.2, 0.0],
        false,
    ),
    (
        "Polyamide PA6, dry",
        [2800.0, 0.39, 1.14, 70.0, 75.0, 20.0, 80.0, 0.25, 0.0],
        false,
    ),
    (
        "POM",
        [2800.0, 0.35, 1.41, 65.0, 67.0, 20.0, 110.0, 0.31, 0.0],
        false,
    ),
];

impl Stuff {
    pub fn names() -> impl Iterator<Item = &'static str> {
        STUFFS.iter().map(|s| s.0)
    }

    pub fn at(k: usize) -> Stuff {
        let (name, v, forever) = STUFFS[k.min(STUFFS.len() - 1)];
        Stuff {
            name: name.into(),
            young: v[0],
            poisson: v[1],
            density: v[2] * 1e-9,
            yields: v[3],
            breaks: v[4],
            hardens: v[5],
            grows: v[6],
            conducts: v[7],
            endures: v[8],
            forever,
        }
    }

    pub fn named(name: &str) -> Option<Stuff> {
        let low = name.to_lowercase();
        let k = (STUFFS.iter().position(|s| s.0.to_lowercase() == low)).or_else(|| {
            STUFFS
                .iter()
                .position(|s| s.0.to_lowercase().contains(&low))
        })?;
        Some(Stuff::at(k))
    }

    pub fn material(&self) -> Material {
        Material {
            young: self.young,
            poisson: self.poisson,
            density: self.density,
        }
    }

    fn check(&self) -> Result<(), String> {
        let sound = self.young > 0.0
            && (0.0..0.5).contains(&self.poisson)
            && self.density >= 0.0
            && self.yields > 0.0
            && self.breaks >= self.yields;
        match sound {
            true => Ok(()),
            false => Err("the material's figures do not go together (its tensile strength is not below its yield strength, ν is below 0.5)".into()),
        }
    }

    /// What it bears of a load that comes and goes, as `wear` has it made.
    pub fn endurance(&self, wear: &Wear) -> Result<Endurance, String> {
        let left = wear.finish().left(self.breaks) * wear.surely();
        let at = match self.endures > 0.0 {
            true => self.endures,
            false if self.forever => (0.5 * self.breaks).min(700.0),
            false => {
                return Err(
                    "nothing is known of how this material tires: give the amplitude it bears"
                        .into(),
                )
            }
        };
        let mut e = Endurance::steel(self.breaks, self.yields, left);
        if self.forever {
            e.points[1][1] = at;
        } else {
            e = Endurance::without_limit(self.breaks, self.yields, at, left);
        }
        Ok(e)
    }
}

/// How the load comes and goes, for the life of the part.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Wear {
    /// The shares of the load it goes through again and again.
    pub course: Vec<f64>,
    /// How often it should bear that.
    pub wanted: f64,
    /// polished, ground, machined, rolled, forged
    pub surface: String,
    /// none, goodman, gerber, soderberg
    pub mean: String,
    /// The share of parts that should last so long: 0.5, 0.9, 0.99, 0.999.
    pub sure: f64,
}

pub const FINISHES: [&str; 5] = ["polished", "ground", "machined", "rolled", "forged"];
pub const SURE: [(f64, f64); 4] = [(0.5, 1.0), (0.9, 0.897), (0.99, 0.814), (0.999, 0.753)];

impl Default for Wear {
    fn default() -> Wear {
        Wear {
            course: vec![0.0, 1.0],
            wanted: 1e6,
            surface: "machined".into(),
            mean: "goodman".into(),
            sure: 0.5,
        }
    }
}

impl Wear {
    fn finish(&self) -> Finish {
        let k = FINISHES.iter().position(|f| *f == self.surface);
        Finish::ALL[k.unwrap_or(2)]
    }

    fn mean(&self) -> Mean {
        match self.mean.as_str() {
            "none" => Mean::None,
            "gerber" => Mean::Gerber,
            "soderberg" => Mean::Soderberg,
            _ => Mean::Goodman,
        }
    }

    fn surely(&self) -> f64 {
        let near = |s: &&(f64, f64)| (s.0 - self.sure).abs();
        SURE.iter()
            .min_by(|a, b| near(a).total_cmp(&near(b)))
            .map_or(1.0, |s| s.1)
    }

    fn swings(&self) -> Vec<Swing> {
        nurbix_fea::fatigue::rainflow(&self.course)
    }
}

/// Where something holds or acts.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum On {
    Face(FacePick),
    /// A joint of a frame, by where it is in its body.
    Joint([f64; 3]),
    /// A border edge of a surface, by its middle in its body.
    Edge([f64; 3]),
}

/// What holds or acts there. Forces in N, torques in N·m, pressures in MPa, directions in the
/// world.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum What {
    Fixed,
    /// Held square to the face only: flat faces slide, round ones turn; with `end` a round one
    /// is held along its axis too.
    Slides {
        #[serde(default)]
        end: bool,
    },
    /// Held along X, Y, Z.
    Held([bool; 3]),
    Force([f64; 3]),
    Pressure(f64),
    /// About the round face's axis, or the middle of a flat one.
    Torque(f64),
    /// A pin or a bearing pressing in a bore or on a journal.
    Bearing([f64; 3]),
    /// °C
    Temperature(f64),
    /// W flowing in.
    Heat(f64),
    /// W/(m²·K) and the surroundings' °C.
    Convection(f64, f64),
    /// A bolt whose head stands over this hole.
    Bolt(bolts::Screw),
    /// The body stays as it is under this face, where its shape is looked for.
    Kept,
}

impl What {
    pub fn holds(&self) -> bool {
        matches!(self, What::Fixed | What::Slides { .. } | What::Held(_))
    }

    pub fn is_heat(&self) -> bool {
        matches!(
            self,
            What::Temperature(_) | What::Heat(_) | What::Convection(..)
        )
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Act {
    pub on: On,
    pub what: What,
}

impl Act {
    /// What it is on, in a few words.
    pub fn on_said(&self, bodies: &[Body], study: &Study) -> String {
        match self.on {
            On::Face(f) if f.body != study.body => {
                let name = bodies
                    .iter()
                    .find(|b| b.id == f.body)
                    .map_or("?", |b| &b.name);
                tf!("{}, face {}", name, f.index)
            }
            On::Face(f) => tf!("face {}", f.index),
            On::Joint(_) => tr("joint").into(),
            On::Edge(_) => tr("edge").into(),
        }
    }
}

/// A body turning about an axis (in its own frame).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Spin {
    pub at: [f64; 3],
    pub dir: [f64; 3],
    /// 1/min.
    pub speed: f64,
}

/// What warms the body, for the stress that makes.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum Warm {
    /// The same everywhere, in degrees above where it is free of stress.
    Even(f64),
    /// By the heat conditions; free of stress at this temperature.
    Flow(f64),
}

fn six() -> usize {
    6
}

fn is_zero(v: &f64) -> bool {
    *v == 0.0
}

fn is_none3(v: &[f64; 3]) -> bool {
    *v == [0.0; 3]
}

fn is_usual<T: Default + PartialEq>(v: &T) -> bool {
    *v == T::default()
}

/// A study of the project.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Study {
    #[serde(default)]
    pub name: String,
    pub body: u64,
    #[serde(default)]
    pub kind: Kind,
    #[serde(default, rename = "as", skip_serializing_if = "is_usual")]
    pub model: As,
    /// The size of the elements; 0: by the body.
    #[serde(default, skip_serializing_if = "is_zero")]
    pub size: f64,
    /// The wall of a surface; a thin solid's own is measured.
    #[serde(default, skip_serializing_if = "is_zero")]
    pub thick: f64,
    /// Whether a frame's joints are pins instead of stiff.
    #[serde(default, skip_serializing_if = "is_usual")]
    pub pinned: bool,
    #[serde(default)]
    pub stuff: Stuff,
    #[serde(default, skip_serializing_if = "is_usual")]
    pub join: Join,
    /// The friction between bodies that press on each other.
    #[serde(default, skip_serializing_if = "is_zero")]
    pub friction: f64,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub acts: Vec<Act>,
    /// m/s².
    #[serde(default, skip_serializing_if = "is_none3")]
    pub gravity: [f64; 3],
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub spin: Option<Spin>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub warm: Option<Warm>,
    /// Whether the material may yield.
    #[serde(default, skip_serializing_if = "is_usual")]
    pub yields: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub life: Option<Wear>,
    /// How many modes.
    #[serde(default = "six")]
    pub count: usize,
    /// W made inside.
    #[serde(default, skip_serializing_if = "is_zero")]
    pub made: f64,
    /// What shakes the body, and how, in the studies of that.
    #[serde(default, skip_serializing_if = "is_usual")]
    pub shaking: shaken::Shaking,
    /// What is wanted of the shape, where one is looked for.
    #[serde(default, skip_serializing_if = "is_usual")]
    pub shape: shape::Wanted,
}

impl Study {
    pub fn new(name: String, body: u64) -> Study {
        Study {
            name,
            body,
            kind: Kind::Static,
            model: As::Solid,
            size: 0.0,
            thick: 0.0,
            pinned: false,
            stuff: Stuff::default(),
            join: Join::Alone,
            friction: 0.0,
            acts: Vec::new(),
            gravity: [0.0; 3],
            spin: None,
            warm: None,
            yields: false,
            life: None,
            count: 6,
            made: 0.0,
            shaking: shaken::Shaking::default(),
            shape: shape::Wanted::default(),
        }
    }

    pub fn loaded(&self) -> bool {
        self.acts
            .iter()
            .any(|a| !a.what.holds() && !a.what.is_heat() && a.what != What::Kept)
            || self.gravity != [0.0; 3]
            || self.spin.is_some_and(|s| s.speed != 0.0)
            || self.warm.is_some()
    }

    fn check(&self) -> Result<(), String> {
        self.stuff.check()?;
        let heat = self.acts.iter().any(|a| a.what.is_heat());
        let bolted = self.acts.iter().any(|a| matches!(a.what, What::Bolt(_)));
        if bolted && (self.join != Join::Touching || self.kind != Kind::Static) {
            return Err("bolts hold bodies that press on each other: look for stress, with the neighbours pressing".into());
        }
        match self.kind {
            k if k.shaken() => self.shaking.check(self),
            Kind::Static | Kind::Buckling | Kind::Shape
                if !self.acts.iter().any(|a| a.what.holds()) =>
            {
                Err("nothing holds the body: hold a face".into())
            }
            Kind::Static | Kind::Buckling | Kind::Shape if !self.loaded() => {
                Err("nothing acts on the body: put a load on it".into())
            }
            Kind::Heat if !heat => {
                Err("hold a face at a temperature or cool one by convection".into())
            }
            Kind::Static if matches!(self.warm, Some(Warm::Flow(_))) && !heat => {
                Err("the warmth goes by the heat conditions, and there are none".into())
            }
            Kind::Shape => self.shape.check(self),
            _ => Ok(()),
        }
    }
}

/// What is shown on the body.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Measure {
    Stress,
    Pull,
    Push,
    Moved,
    Safety,
    Yielded,
    Left,
    Life,
    Warmth,
    Shape,
}

impl Measure {
    pub fn label(self) -> &'static str {
        match self {
            Measure::Stress => "Von Mises stress",
            Measure::Pull => "Largest principal stress",
            Measure::Push => "Smallest principal stress",
            Measure::Moved => "Displacement",
            Measure::Safety => "Safety factor",
            Measure::Yielded => "Plastic strain",
            Measure::Left => "Stress left when unloaded",
            Measure::Life => "Life",
            Measure::Warmth => "Temperature",
            Measure::Shape => "Mode shape",
        }
    }

    pub fn unit(self) -> &'static str {
        match self {
            Measure::Stress | Measure::Pull | Measure::Push | Measure::Left => "MPa",
            Measure::Moved => "mm",
            Measure::Yielded => "%",
            Measure::Warmth => "°C",
            Measure::Safety | Measure::Shape | Measure::Life => "",
        }
    }
}

/// What a body shows: triangles on its outside with values at their corners, and how they move.
#[derive(Clone, Debug, Default)]
pub struct Skin {
    pub body: u64,
    pub at: Vec<Vec3>,
    pub tris: Vec<[u32; 3]>,
    /// The sides of the elements.
    pub lines: Vec<[u32; 2]>,
    pub fields: Vec<(Measure, Vec<f64>)>,
    /// Under load (and unloaded again, where something yielded), mode by mode, the two halves
    /// of a swing, or time by time.
    pub moves: Vec<Vec<Vec3>>,
}

/// A line of the outcome: what, how much, and of what.
#[derive(Clone, Debug, PartialEq)]
pub struct Figure {
    pub name: &'static str,
    pub value: String,
}

/// What holds the body, and with what force (N, on the body).
pub type Reaction = (usize, Vec3);

/// A study worked out.
#[derive(Clone, Debug, Default)]
pub struct Outcome {
    pub kind: Kind,
    pub model: As,
    pub skins: Vec<Skin>,
    pub figures: Vec<Figure>,
    pub reactions: Vec<Reaction>,
    pub bolts: Vec<bolts::Told>,
    pub notes: Vec<String>,
    /// Hz or shares of the load, and the shares of the mass swinging along X, Y and Z.
    pub modes: Vec<(f64, [f64; 3])>,
    /// The share of the load and the largest displacement, where the material may yield.
    pub path: Vec<[f64; 2]>,
    /// The largest movement and stress by frequency (Hz) or time (ms).
    pub curve: Vec<[f64; 3]>,
    /// The times of the movements (ms), and which of them is the worst.
    pub times: Vec<f64>,
    pub worst: usize,
    /// The heat flowing in through each condition's face (W).
    pub heat: Vec<(usize, f64)>,
    /// The shape that was looked for.
    pub found: Option<shape::Found>,
    /// A solid's mesh, for other programs.
    pub export: Option<std::sync::Arc<Export>>,
}

/// A solid's mesh and set-up, for other programs.
#[derive(Debug)]
pub struct Export {
    pub mesh: nurbix_fea::Tet10Mesh,
    pub material: Material,
    pub fixed: Vec<u32>,
    pub loads: Vec<(Vec<nurbix_fea::BoundaryFace>, Load)>,
    pub solution: nurbix_fea::Solution,
}

impl Outcome {
    pub fn figure(&mut self, name: &'static str, value: String) {
        self.figures.push(Figure { name, value });
    }

    /// The least and the most of a measure over all that is shown, and where they are: the
    /// skin and its corner.
    pub fn range(&self, m: Measure) -> Option<[(f64, usize, usize); 2]> {
        let all = self.skins.iter().enumerate().flat_map(|(k, s)| {
            let own = s.fields.iter().filter(move |f| f.0 == m);
            own.flat_map(move |f| f.1.iter().enumerate().map(move |(i, v)| (*v, k, i)))
        });
        let mut out: Option<[(f64, usize, usize); 2]> = None;
        for v in all.filter(|v| v.0.is_finite()) {
            let o = out.get_or_insert([v, v]);
            if v.0 < o[0].0 {
                o[0] = v;
            }
            if v.0 > o[1].0 {
                o[1] = v;
            }
        }
        out
    }

    /// The largest movement of one of the shapes.
    pub fn farthest(&self, shape: usize) -> f64 {
        let all = self
            .skins
            .iter()
            .filter_map(|s| s.moves.get(shape))
            .flatten();
        all.map(|v| v.length()).fold(0.0, f64::max)
    }

    /// Everything in lines.
    pub fn report(&self, study: &Study, bodies: &[Body]) -> Vec<String> {
        let mut out: Vec<String> = (self.figures.iter())
            .map(|f| format!("{}: {}", f.name, f.value))
            .collect();
        for (k, (f, m)) in self.modes.iter().enumerate() {
            out.push(match self.kind {
                Kind::Buckling => {
                    format!("mode {}: buckles at {} times the loads", k + 1, short(*f))
                }
                _ => {
                    let m = m.map(|v| format!("{:.0}%", v * 100.0)).join(" ");
                    format!("mode {}: {} Hz (mass along X Y Z: {m})", k + 1, short(*f))
                }
            });
        }
        if self.kind == Kind::Harmonic {
            for [f, moved, stress] in self.peaks(6) {
                out.push(format!(
                    "at {} Hz: {} mm, {} MPa",
                    short(f),
                    short(moved),
                    short(stress)
                ));
            }
        }
        for (m, k) in [
            (Measure::Stress, 1),
            (Measure::Warmth, 1),
            (Measure::Warmth, 0),
        ] {
            if let Some((v, skin, i)) = self.range(m).map(|r| r[k]) {
                let p = self.skins[skin].at[i];
                let most = if k == 1 { "most" } else { "least" };
                let at = [p.x, p.y, p.z]
                    .map(|v| short((v * 1e3).round() / 1e3))
                    .join(", ");
                out.push(format!(
                    "{}: {most} at [{at}] ({} {})",
                    m.label(),
                    short(v),
                    m.unit()
                ));
            }
        }
        let on = |k: usize| {
            study
                .acts
                .get(k)
                .map_or(String::new(), |a| a.on_said(bodies, study))
        };
        for (k, f) in self.held() {
            out.push(format!(
                "the support on {} gives [{}, {}, {}] N",
                on(k),
                short(f[0]),
                short(f[1]),
                short(f[2])
            ));
        }
        for b in &self.bolts {
            out.push(format!(
                "the bolt on {}: tightened to {} N, {} N with the loads on, {:.0}% of what it yields at{}",
                on(b.act),
                short(b.tight),
                short(b.loaded),
                100.0 * b.used,
                if b.screwed { ", screwed in" } else { "" }
            ));
        }
        out.extend(
            self.heat
                .iter()
                .map(|(k, q)| format!("through {} flow in {} W", on(*k), short(*q))),
        );
        out.extend(self.notes.iter().map(|n| format!("note: {n}")));
        out
    }

    /// Written to a file by its ending: a report (`.html`), or the mesh.
    pub fn keep(
        &self,
        path: &std::path::Path,
        project: &str,
        study: &Study,
        bodies: &[Body],
        cache: &BuiltCache,
    ) -> Result<(), String> {
        if path.extension().is_none_or(|e| e != "html") {
            return self.write(path);
        }
        let page = report::page(&report::Asked {
            project,
            study,
            outcome: self,
            bodies,
            cache,
        });
        std::fs::write(path, page).map_err(|e| format!("could not write {}: {e}", path.display()))
    }

    /// The tops of the curve, the highest stress first, as many as `most`.
    pub fn peaks(&self, most: usize) -> Vec<[f64; 3]> {
        let top = self.curve.iter().map(|c| c[2]).fold(0.0, f64::max);
        let mut out: Vec<[f64; 3]> = (self.curve.windows(3))
            .filter(|w| w[1][2] > w[0][2] && w[1][2] >= w[2][2] && w[1][2] > 1e-3 * top)
            .map(|w| w[1])
            .collect();
        out.sort_by(|a, b| b[2].total_cmp(&a[2]));
        out.truncate(most);
        out
    }

    /// The forces of the supports; what is nothing beside the largest is nothing.
    pub fn held(&self) -> Vec<(usize, [f64; 3])> {
        let most = self
            .reactions
            .iter()
            .fold(0.0f64, |a, r| a.max(r.1.length()));
        let clean = |v: f64| if v.abs() < 1e-5 * most { 0.0 } else { v };
        (self.reactions.iter())
            .map(|(k, f)| (*k, [f.x, f.y, f.z].map(clean)))
            .collect()
    }

    /// Whether the body bears what the study asks of it.
    pub fn borne(&self, study: &Study) -> bool {
        let of = |m: Measure| self.range(m);
        let life = study.life.as_ref().zip(of(Measure::Life));
        match self.kind {
            Kind::Static | Kind::Shape => {
                let whole = self.path.last().is_none_or(|p| p[0] > 1.0 - 1e-9);
                let below = || of(Measure::Stress).is_none_or(|r| r[1].0 <= study.stuff.yields);
                let strong = whole && (study.yields || below());
                let bolts = self.bolts.iter().all(|b| b.used <= 1.0);
                strong && bolts && life.is_none_or(|(w, r)| r[0].0 >= w.wanted.min(1e9))
            }
            Kind::Buckling => self.modes.iter().all(|m| m.0 > 1.0),
            k if k.shaken() => of(Measure::Stress).is_none_or(|r| r[1].0 <= study.stuff.yields),
            _ => true,
        }
    }

    /// Writes a solid's mesh for another program, by the name's ending.
    pub fn write(&self, path: &std::path::Path) -> Result<(), String> {
        let e = self
            .export
            .as_ref()
            .ok_or("only a solid's own mesh can be written, of a study of stress")?;
        let ending = path.extension().map(|e| e.to_string_lossy().to_lowercase());
        let title = path
            .file_stem()
            .map(|s| s.to_string_lossy().into_owned())
            .unwrap_or_default();
        let text = match ending.as_deref() {
            Some("inp") => {
                nurbix_fea::export::calculix_inp(&title, &e.mesh, &e.material, &e.fixed, &e.loads)
            }
            Some("vtk") => nurbix_fea::export::vtk(&e.mesh, Some(&e.solution)),
            _ => return Err("the file's name must end in .vtk or .inp".into()),
        };
        std::fs::write(path, text).map_err(|e| format!("{}: {e}", path.display()))
    }
}

/// Four digits that count, as short as they go.
pub fn short(v: f64) -> String {
    if !v.is_finite() {
        return "∞".into();
    }
    if v != 0.0 && (v.abs() >= 1e7 || v.abs() < 1e-4) {
        return format!("{v:.2e}");
    }
    let places = (3 - v.abs().max(1e-12).log10().floor() as i32).clamp(0, 7) as usize;
    let t = format!("{v:.places$}");
    match t.contains('.') {
        true => t.trim_end_matches('0').trim_end_matches('.').to_string(),
        false => t,
    }
}

/// The body with its shape in the world, and its faces' conditions by number.
pub struct Set {
    pub part: Part,
    /// (the condition's number in the study, the face, what)
    pub acts: Vec<(usize, usize, What)>,
}

pub fn body(bodies: &[Body], id: u64) -> Result<&Body, String> {
    (bodies.iter().find(|b| b.id == id)).ok_or_else(|| "the body studied is gone".into())
}

fn part(b: &Body, cache: &BuiltCache) -> Result<Part, String> {
    let built = cache.get(b.id).and_then(|c| c.part.clone());
    let part = built.ok_or("the body has no faces of its own to hold (a mesh)")?;
    Ok(part.transformed(&b.world_xform()))
}

/// `id`'s part in the world with the conditions on it.
fn set(study: &Study, bodies: &[Body], cache: &BuiltCache, id: u64) -> Result<Set, String> {
    let b = body(bodies, id)?;
    let mut acts = Vec::new();
    for (k, a) in study.acts.iter().enumerate() {
        if let On::Face(f) = a.on {
            if f.body == id {
                let own = cache.get(id).and_then(|c| c.part.clone());
                let own = own.ok_or("the body has no faces of its own to hold (a mesh)")?;
                let face = f.resolve(&own);
                acts.push((
                    k,
                    face.ok_or("a face something was put on is gone")?,
                    a.what,
                ));
            }
        }
    }
    Ok(Set {
        part: part(b, cache)?,
        acts,
    })
}

/// The axis a face goes round, or the middle of a flat one and the way it looks.
pub fn axis_of(part: &Part, face: usize) -> Option<(Vec3, Vec3)> {
    let f = part.faces.get(face)?;
    match &f.surface {
        Surface::Cylinder { frame, .. }
        | Surface::Cone { frame, .. }
        | Surface::Torus { frame, .. } => Some((frame.o, up(frame.z))),
        Surface::Revolution { origin, axis, .. } => Some((*origin, up(*axis))),
        Surface::Plane(frame) => {
            let out = frame.z * if f.same_sense { 1.0 } else { -1.0 };
            Some((middle(f, frame), out))
        }
        _ => None,
    }
}

/// The middle of a flat face's area.
fn middle(f: &nurbix_brep::Face, frame: &nurbix_brep::Frame) -> Vec3 {
    let (mut all, mut sum) = (0.0, [0.0; 2]);
    let (x, y) = (frame.x, frame.z.cross(frame.x));
    for l in &f.loops {
        let line = l.polyline(1e-3 * (frame.o.length() + 1.0).min(10.0));
        let flat: Vec<[f64; 2]> = line
            .iter()
            .map(|p| [(*p - frame.o).dot(x), (*p - frame.o).dot(y)])
            .collect();
        for (k, p) in flat.iter().enumerate() {
            let q = flat[(k + 1) % flat.len()];
            let c = p[0] * q[1] - q[0] * p[1];
            all += c;
            (0..2).for_each(|i| sum[i] += c * (p[i] + q[i]) / 3.0);
        }
    }
    match all != 0.0 {
        true => frame.o + x * (sum[0] / all) + y * (sum[1] / all),
        false => nurbix_brep::naming::face_middle(f),
    }
}

/// An axis the way it is read: along the larger of X, Y and Z.
fn up(v: Vec3) -> Vec3 {
    let a = [v.x, v.y, v.z];
    let k = (0..3)
        .max_by(|a_, b| a[*a_].abs().total_cmp(&(a[*b].abs() + 1e-9)))
        .unwrap_or(2);
    v * if a[k] < 0.0 { -1.0 } else { 1.0 }
}

pub fn v3(a: [f64; 3]) -> Vec3 {
    Vec3::new(a[0], a[1], a[2])
}

/// What acts on every bit of the body (the warmth apart).
fn bulk(study: &Study, b: &Body) -> nurbix_fea::Bulk {
    let xf = b.world_xform();
    nurbix_fea::Bulk {
        gravity: v3(study.gravity) * 1000.0,
        spin: study.spin.filter(|s| s.speed != 0.0).map(|s| {
            let turns = s.speed * std::f64::consts::TAU / 60.0;
            (xf.point(v3(s.at)), xf.dir(v3(s.dir)), turns)
        }),
        warm: None,
    }
}

/// The principal stresses, the largest first.
pub fn principal(s: &[f64; 6]) -> [f64; 3] {
    let mean = (s[0] + s[1] + s[2]) / 3.0;
    let d = [s[0] - mean, s[1] - mean, s[2] - mean];
    let j2 =
        0.5 * (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]) + s[3] * s[3] + s[4] * s[4] + s[5] * s[5];
    if j2 <= 1e-24 * mean * mean || j2 == 0.0 {
        return [mean; 3];
    }
    let j3 = d[0] * (d[1] * d[2] - s[4] * s[4]) - s[3] * (s[3] * d[2] - s[4] * s[5])
        + s[5] * (s[3] * s[4] - d[1] * s[5]);
    let r = (j2 / 3.0).sqrt();
    let t = (j3 / (2.0 * r * r * r)).clamp(-1.0, 1.0).acos() / 3.0;
    let at = |k: f64| mean + 2.0 * r * (t - k * std::f64::consts::TAU / 3.0).cos();
    let mut p = [at(0.0), at(1.0), at(2.0)];
    p.sort_by(|a, b| b.total_cmp(a));
    p
}

/// What the stresses at a skin's corners say, put on it; what the study asks of the life goes
/// into the outcome.
fn stresses(skin: &mut Skin, s: &[[f64; 6]], study: &Study) {
    let von: Vec<f64> = s.iter().map(nurbix_fea::solve::von_mises).collect();
    let main: Vec<[f64; 3]> = s.iter().map(principal).collect();
    let safe = von
        .iter()
        .map(|v| (study.stuff.yields / v.max(1e-12)).min(100.0))
        .collect();
    skin.fields.push((Measure::Stress, von));
    skin.fields
        .push((Measure::Pull, main.iter().map(|p| p[0]).collect()));
    skin.fields
        .push((Measure::Push, main.iter().map(|p| p[2]).collect()));
    skin.fields.push((Measure::Safety, safe));
}

/// The lives of what `s` are the stresses at the corners of the skins, put on them.
fn lives(out: &mut Outcome, study: &Study, s: &[Vec<[f64; 6]>]) -> Result<(), String> {
    let Some(wear) = &study.life else {
        return Ok(());
    };
    let line = study.stuff.endurance(wear)?;
    let all: Vec<[f64; 6]> = s.iter().flatten().copied().collect();
    let life = nurbix_fea::fatigue::life(&all, &wear.swings(), &line, wear.mean(), wear.wanted)?;
    // (the lines of materials say nothing beyond it, and what lasts for ever shows as this)
    let most = 1e9f64.max(wear.wanted * 10.0);
    let mut k = 0;
    for (skin, own) in out.skins.iter_mut().zip(s) {
        let times = &life.times[k..k + own.len()];
        skin.fields.push((
            Measure::Life,
            times.iter().map(|t| t.clamp(1.0, most)).collect(),
        ));
        k += own.len();
    }
    out.figure(
        "life",
        match life.least {
            t if !t.is_finite() => "for ever".into(),
            t if t >= most => format!("over {} times", short(most)),
            t => format!("{} times", short(t.max(0.0))),
        },
    );
    out.figure(
        "load it bears that often",
        format!("{} times this", short(life.reserve)),
    );
    if life.yields {
        out.notes.push("the stress goes beyond the yield strength somewhere: the life counted from it is too long".into());
    }
    if life.least < wear.wanted {
        out.notes.push(format!(
            "it does not last the {} times wanted",
            short(wear.wanted)
        ));
    }
    Ok(())
}

/// The largest figures of a static study.
fn largest(out: &mut Outcome, study: &Study, most: f64, moved: f64) {
    out.figure("largest displacement", format!("{} mm", short(moved)));
    out.figure("largest von Mises stress", format!("{} MPa", short(most)));
    let safe = study.stuff.yields / most.max(1e-300);
    out.figure(
        "safety factor",
        if safe > 1e4 {
            "over 10000".into()
        } else {
            short(safe)
        },
    );
    if safe < 1.0 && !study.yields {
        out.notes.push("the stress goes beyond the yield strength: let the material yield to see what comes of it".into());
    }
}

/// Works a study out.
pub fn work(
    study: &Study,
    bodies: &[Body],
    cache: &BuiltCache,
    told: &dyn Fn(f64) -> bool,
) -> Result<Outcome, String> {
    study.check()?;
    let mut out = match study.model {
        As::Solid => solid::work(study, bodies, cache, told)?,
        As::Thin => thin::work(study, bodies, cache)?,
        As::Beams => beams::work(study, bodies, cache)?,
    };
    out.kind = study.kind;
    out.model = study.model;
    Ok(out)
}

fn volume_area(part: &Part) -> (f64, f64) {
    let (mesh, _) = nurbix_brep::tessellate_part(part, &nurbix_brep::TessParams::for_part(part));
    let (mut volume, mut area) = (0.0, 0.0);
    for t in 0..mesh.triangles.len() {
        let [a, b, c] = mesh.triangle_vertices(t);
        volume += a.dot(b.cross(c)) / 6.0;
        area += 0.5 * (b - a).cross(c - a).length();
    }
    (volume, area)
}

/// The size of a study's elements: its own, or by the body: small enough for its walls, not so
/// small that it takes long.
pub fn size_of(study: &Study, part: &Part) -> f64 {
    if study.size > 0.0 {
        return study.size;
    }
    let diag = part
        .bounds()
        .map_or(1.0, |(lo, hi)| (hi - lo).length())
        .max(1e-9);
    let (volume, area) = volume_area(part);
    let round = |v: f64| {
        let by = 10f64.powf(v.log10().floor() - 1.0);
        (v / by).round() * by
    };
    round(match study.model {
        As::Solid => {
            let wall = if area > 0.0 {
                2.0 * volume.abs() / area
            } else {
                diag
            };
            let many = (volume.abs() / 9000.0).cbrt();
            (0.8 * wall).min(diag / 25.0).max(many).max(diag / 400.0)
        }
        _ => (area / 5000.0).sqrt().min(diag / 25.0).max(diag / 400.0),
    })
}

#[cfg(test)]
mod tests;
