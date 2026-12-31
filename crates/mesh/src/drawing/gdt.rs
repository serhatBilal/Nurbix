//! Geometric tolerances and datums as they are given by hand (ISO 1101, ISO 5459): what a
//! tolerance frame says, whether it can be said of a feature, and how frames, datum letters,
//! notes and surface texture stand together on a leader to it, on a drawing's view or on a
//! plane in space (a [`View`] made of the plane alone).

use super::annotate::{
    arc_thin, arrow, bbox, line, rect, roughness_symbol, text_width, ARROW, FRAME, TEXT,
};
use super::placed::{self, seen, Held, Placed, Seen};
use super::{Kind, Removal, Sheet, Text, View};
use nurbix_nurbs::Vec3;
use std::f64::consts::{PI, TAU};

type P2 = [f64; 2];

/// What a tolerance limits.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum Characteristic {
    Straightness,
    #[default]
    Flatness,
    Circularity,
    Cylindricity,
    LineProfile,
    SurfaceProfile,
    Angularity,
    Perpendicularity,
    Parallelism,
    Position,
    Coaxiality,
    Symmetry,
    CircularRunout,
    TotalRunout,
}

use Characteristic as C;

impl Characteristic {
    pub const ALL: [C; 14] = [
        C::Straightness,
        C::Flatness,
        C::Circularity,
        C::Cylindricity,
        C::LineProfile,
        C::SurfaceProfile,
        C::Angularity,
        C::Perpendicularity,
        C::Parallelism,
        C::Position,
        C::Coaxiality,
        C::Symmetry,
        C::CircularRunout,
        C::TotalRunout,
    ];

    /// Its name, as people read it.
    pub fn name(self) -> &'static str {
        match self {
            C::Straightness => "Straightness",
            C::Flatness => "Flatness",
            C::Circularity => "Circularity",
            C::Cylindricity => "Cylindricity",
            C::LineProfile => "Profile of a line",
            C::SurfaceProfile => "Profile of a surface",
            C::Angularity => "Angularity",
            C::Perpendicularity => "Perpendicularity",
            C::Parallelism => "Parallelism",
            C::Position => "Position",
            C::Coaxiality => "Coaxiality",
            C::Symmetry => "Symmetry",
            C::CircularRunout => "Circular runout",
            C::TotalRunout => "Total runout",
        }
    }

    /// Its name in files and for tools: `flatness`, `total-runout`.
    pub fn key(self) -> &'static str {
        match self {
            C::Straightness => "straightness",
            C::Flatness => "flatness",
            C::Circularity => "circularity",
            C::Cylindricity => "cylindricity",
            C::LineProfile => "line-profile",
            C::SurfaceProfile => "surface-profile",
            C::Angularity => "angularity",
            C::Perpendicularity => "perpendicularity",
            C::Parallelism => "parallelism",
            C::Position => "position",
            C::Coaxiality => "coaxiality",
            C::Symmetry => "symmetry",
            C::CircularRunout => "circular-runout",
            C::TotalRunout => "total-runout",
        }
    }

    pub fn of_key(s: &str) -> Option<C> {
        C::ALL.into_iter().find(|c| c.key() == s)
    }

    /// A form alone: no datum has a say in it.
    pub fn is_form(self) -> bool {
        matches!(
            self,
            C::Straightness | C::Flatness | C::Circularity | C::Cylindricity
        )
    }

    /// It is nothing without a datum.
    pub fn needs_datum(self) -> bool {
        matches!(
            self,
            C::Angularity
                | C::Perpendicularity
                | C::Parallelism
                | C::Coaxiality
                | C::Symmetry
                | C::CircularRunout
                | C::TotalRunout
        )
    }
}

/// At which size of the feature a tolerance or a datum holds.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum Material {
    /// Whatever its size.
    #[default]
    Any,
    /// Its maximum material, more room as it departs from it (M in a circle).
    Maximum,
    /// Its least material (L in a circle).
    Least,
}

impl Material {
    fn letter(self) -> Option<&'static str> {
        match self {
            Material::Any => None,
            Material::Maximum => Some("M"),
            Material::Least => Some("L"),
        }
    }

    /// Its name in files and for tools: "", `max`, `least`.
    pub fn key(self) -> &'static str {
        match self {
            Material::Any => "",
            Material::Maximum => "max",
            Material::Least => "least",
        }
    }

    pub fn of_key(s: &str) -> Option<Material> {
        [Material::Any, Material::Maximum, Material::Least]
            .into_iter()
            .find(|m| m.key() == s)
    }
}

/// A tolerance frame.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Frame {
    pub what: Characteristic,
    /// The width of the zone, its diameter when `round`.
    pub zone: f64,
    pub round: bool,
    pub material: Material,
    /// The datums in order of precedence.
    pub datums: Vec<(String, Material)>,
}

/// What kind of feature a tolerance is given to.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kin {
    Plane,
    Cylinder,
    Cone,
    Sphere,
    Torus,
    /// Turned about an axis, its outline any curve.
    Turned,
    /// Straight one way, its section any curve.
    Straight,
    Free,
}

impl Kin {
    /// It is turned about an axis or a centre.
    pub fn is_round(self) -> bool {
        !matches!(self, Kin::Plane | Kin::Straight | Kin::Free)
    }

    /// A feature of size: a hole, a pin or a ball.
    pub fn is_sized(self) -> bool {
        matches!(self, Kin::Cylinder | Kin::Sphere)
    }

    /// It has an axis that can lean or lie elsewhere.
    pub fn has_axis(self) -> bool {
        matches!(self, Kin::Cylinder | Kin::Cone | Kin::Turned)
    }
}

impl Frame {
    /// As a line of text: `Position Ø0.2 (M) | A | B(M)`.
    pub fn text(&self) -> String {
        let m = |m: Material| m.letter().map_or(String::new(), |l| format!("({l})"));
        let mut s = format!(
            "{} {}{}",
            self.what.name(),
            if self.round { "Ø" } else { "" },
            fmt_zone(self.zone)
        );
        if self.material != Material::Any {
            s += &format!(" {}", m(self.material));
        }
        for (d, at) in &self.datums {
            s += &format!(" | {d}{}", m(*at));
        }
        s
    }

    /// Whether the standards let this be said of a feature of the kind `kin`; `datums` are the
    /// letters given on the part, each with whether it is a feature of size.
    pub fn check(&self, kin: Kin, datums: &[(String, bool)]) -> Result<(), &'static str> {
        if !(self.zone.is_finite() && self.zone >= 0.0) {
            return Err("the tolerance zone must not be below 0");
        }
        // (at maximum or least material the zone may be 0: it opens with the size)
        if self.zone < 5e-5 && self.material == Material::Any {
            return Err("the tolerance zone must be above 0");
        }
        let fits = match self.what {
            C::Flatness => kin == Kin::Plane,
            C::Cylindricity => kin == Kin::Cylinder,
            C::Circularity => kin.is_round(),
            // (of the lines a face is straight along)
            C::Straightness => {
                matches!(kin, Kin::Plane | Kin::Cylinder | Kin::Cone | Kin::Straight)
            }
            C::Coaxiality => kin.has_axis() || kin == Kin::Sphere,
            C::CircularRunout | C::TotalRunout => kin.is_round() || kin == Kin::Plane,
            C::Perpendicularity | C::Parallelism | C::Angularity => {
                kin.has_axis() || kin == Kin::Plane
            }
            C::Position | C::Symmetry => kin.is_round() || kin == Kin::Plane,
            C::LineProfile | C::SurfaceProfile => true,
        };
        if !fits {
            return Err("this tolerance is not one of such a face");
        }
        if self.what.is_form() && !self.datums.is_empty() {
            return Err("a tolerance of form takes no datum");
        }
        if self.what.needs_datum() && self.datums.is_empty() {
            return Err("this tolerance needs a datum");
        }
        if self.datums.len() > 3 {
            return Err("a frame takes three datums at most");
        }
        let axis = matches!(
            self.what,
            C::Straightness
                | C::Angularity
                | C::Perpendicularity
                | C::Parallelism
                | C::Position
                | C::Coaxiality
        );
        let sized = kin.is_sized();
        if self.round && !(axis && (sized || kin.has_axis())) {
            return Err("a round zone (Ø) is one of an axis or a centre");
        }
        if self.material != Material::Any && !(axis && sized) {
            return Err("(M) and (L) are for the axis or centre of a feature with a size");
        }
        for (i, (d, at)) in self.datums.iter().enumerate() {
            if self.datums[..i].iter().any(|e| e.0 == *d) {
                return Err("a datum stands in the frame twice");
            }
            // (common datums, A-B, name each of theirs)
            for one in d.split('-') {
                let Some((_, size)) = datums.iter().find(|e| e.0 == one) else {
                    return Err("the frame names a datum the part does not have");
                };
                if *at != Material::Any && !size {
                    return Err("(M) and (L) are for a datum with a size: a hole, a pin");
                }
            }
        }
        Ok(())
    }

    fn zone_text(&self) -> String {
        format!(
            "{}{}",
            if self.round { "Ø" } else { "" },
            fmt_zone(self.zone)
        )
    }

    /// Widths of the compartments: the symbol's, the tolerance's, each datum's.
    fn widths(&self) -> Vec<f64> {
        let extra = |m: Material| if m == Material::Any { 0.0 } else { 4.4 };
        let mut w = vec![
            FRAME,
            text_width(&self.zone_text(), TEXT) + 3.0 + extra(self.material),
        ];
        w.extend(
            self.datums
                .iter()
                .map(|(d, m)| FRAME.max(text_width(d, TEXT) + 3.0) + extra(*m)),
        );
        w
    }

    pub(super) fn width(&self) -> f64 {
        self.widths().iter().sum()
    }

    /// The frame with its lower left corner at `at`.
    pub(super) fn draw(&self, sh: &mut Sheet, at: P2) {
        let widths = self.widths();
        rect(sh, at, [at[0] + self.width(), at[1] + FRAME]);
        symbol(sh, [at[0] + 0.5 * FRAME, at[1] + 0.5 * FRAME], self.what);
        let mut x = at[0] + widths[0];
        let zone = (self.zone_text(), self.material);
        for ((t, m), w) in std::iter::once(&zone).chain(&self.datums).zip(&widths[1..]) {
            line(sh, [x, at[1]], [x, at[1] + FRAME], Kind::Thin);
            let c = match m.letter() {
                None => x + 0.5 * w,
                Some(l) => {
                    let c = [x + w - 3.0, at[1] + 0.5 * FRAME];
                    arc_thin(sh, c, 2.0, 0.0, TAU);
                    say(sh, [c[0], c[1] - 0.9], l, 2.5, true);
                    x + 0.5 * (w - 4.4)
                }
            };
            say(sh, [c, at[1] + 2.2], t, TEXT, true);
            x += w;
        }
    }
}

/// Up to four decimals, trailing zeros dropped.
fn fmt_zone(v: f64) -> String {
    let s = format!("{v:.4}");
    s.trim_end_matches('0').trim_end_matches('.').to_string()
}

fn say(sh: &mut Sheet, at: P2, t: &str, height: f64, centred: bool) {
    sh.texts.push(Text {
        at,
        height,
        text: t.into(),
        centred,
        angle: 0.0,
    });
}

/// The characteristic's symbol centred at `c` (drawn, not a glyph, so every viewer shows it).
pub fn symbol(sh: &mut Sheet, c: P2, what: Characteristic) {
    let [x, y] = c;
    let mut run = |p: &[P2]| {
        for w in p.windows(2) {
            line(
                sh,
                [x + w[0][0], y + w[0][1]],
                [x + w[1][0], y + w[1][1]],
                Kind::Thin,
            );
        }
    };
    match what {
        C::Straightness => run(&[[-2.5, 0.0], [2.5, 0.0]]),
        C::Flatness => run(&[
            [-2.6, -1.1],
            [1.4, -1.1],
            [2.6, 1.1],
            [-1.4, 1.1],
            [-2.6, -1.1],
        ]),
        C::Circularity => arc_thin(sh, c, 1.9, 0.0, TAU),
        C::Cylindricity => {
            // a circle between two slanted tangents
            let r = 1.3;
            let (s, k) = PI.mul_add(1.0 / 3.0, 0.0).sin_cos();
            for side in [-1.0, 1.0] {
                let m = [side * r * s, -side * r * k];
                run(&[
                    [m[0] - 2.4 * k, m[1] - 2.4 * s],
                    [m[0] + 2.4 * k, m[1] + 2.4 * s],
                ]);
            }
            arc_thin(sh, c, r, 0.0, TAU);
        }
        C::LineProfile | C::SurfaceProfile => {
            if what == C::SurfaceProfile {
                run(&[[-2.4, -1.2], [2.4, -1.2]]);
            }
            arc_thin(sh, [x, y - 1.2], 2.4, 0.0, PI);
        }
        C::Angularity => run(&[[2.4, 1.6], [-2.4, -1.6], [2.4, -1.6]]),
        C::Perpendicularity => {
            run(&[[-2.5, -1.8], [2.5, -1.8]]);
            run(&[[0.0, -1.8], [0.0, 2.3]]);
        }
        C::Parallelism => {
            run(&[[-1.9, -2.0], [0.3, 2.0]]);
            run(&[[-0.3, -2.0], [1.9, 2.0]]);
        }
        C::Position => {
            run(&[[-2.6, 0.0], [2.6, 0.0]]);
            run(&[[0.0, -2.6], [0.0, 2.6]]);
            arc_thin(sh, c, 1.5, 0.0, TAU);
        }
        C::Coaxiality => {
            arc_thin(sh, c, 2.2, 0.0, TAU);
            arc_thin(sh, c, 1.1, 0.0, TAU);
        }
        C::Symmetry => {
            run(&[[-1.5, 1.2], [1.5, 1.2]]);
            run(&[[-2.6, 0.0], [2.6, 0.0]]);
            run(&[[-1.5, -1.2], [1.5, -1.2]]);
        }
        C::CircularRunout | C::TotalRunout => {
            let two = what == C::TotalRunout;
            let feet: &[f64] = if two { &[-2.4, 0.2] } else { &[-1.3] };
            for f in feet {
                run(&[[*f, -1.9], [f + 2.4, 1.9]]);
            }
            if two {
                run(&[[-2.4, -1.9], [0.2, -1.9]]);
            }
            for f in feet {
                small_arrow(sh, [x + f + 2.4, y + 1.9], [x + f, y - 1.9]);
            }
        }
    }
}

/// An arrowhead half the usual length.
fn small_arrow(sh: &mut Sheet, tip: P2, from: P2) {
    let mut one = Sheet::default();
    arrow(&mut one, tip, from);
    for t in one.solids {
        sh.solids
            .push(t.map(|p| [0.5 * (p[0] + tip[0]), 0.5 * (p[1] + tip[1])]));
    }
}

/// What stands together at one feature: its size, its tolerance frames, surface texture and
/// notes under one another, its datum letter hanging from them.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Block {
    /// Its size or the distance to another feature; it stands where that says, and the rest
    /// under its value.
    pub size: Option<Placed>,
    /// What a drawing says of it beside its size, right under it: how deep a hole goes.
    pub more: Option<String>,
    pub frames: Vec<Frame>,
    /// Its Ra, and how it is to be reached.
    pub finish: Option<(f64, Removal)>,
    pub notes: Vec<String>,
    pub datum: Option<String>,
    /// Given to the whole part: it stands by itself, no leader to it.
    pub loose: bool,
    /// Without a size, where it stands, in sheet millimetres from the feature: where along the
    /// line the feature is seen as its leader begins (a share) and how far right and up from
    /// there it stands; for a circle the leader's angle (degrees) and how far past it.
    pub place: [f64; 3],
}

/// Where a leader meets the feature.
enum Foot {
    /// On a line, which goes along a direction.
    Line { at: P2, along: P2 },
    /// On a circle: the direction out of it.
    Round { at: P2, out: P2 },
    /// On a face seen in its width: a dot.
    Dot(P2),
}

const GAP: f64 = 1.0;
const NOTE_LINE: f64 = 5.2;
const FINISH: f64 = 11.2;

/// The plane through space a callout stands on, as a view of nothing: `dir` is the direction
/// it is read in, `up` its upward one; its coordinates are those of space along the right and
/// up directions.
pub fn plane(dir: Vec3, up: Vec3, size: f64) -> View {
    let dir = dir * (1.0 / dir.length().max(1e-300));
    let up = up - dir * up.dot(dir);
    let up = up * (1.0 / up.length().max(1e-300));
    View {
        name: String::new(),
        lines: Vec::new(),
        arcs: Vec::new(),
        min: [0.0; 2],
        max: [size; 2],
        right: dir.cross(up),
        up,
        dir,
        regions: Vec::new(),
        planes: Vec::new(),
        round: None,
        breaks: Vec::new(),
        opened: Vec::new(),
        refused: false,
        middle: None,
        ghost: Default::default(),
        scaled: Default::default(),
    }
}

/// `v`'s place of `p` in sheet millimetres from its lower left corner, at `s` a unit.
fn on(v: &View, s: f64, p: P2) -> P2 {
    let q = v.broken(p);
    [(q[0] - v.min[0]) * s, (q[1] - v.min[1]) * s]
}

fn flat(v: &View, p: Vec3) -> P2 {
    [p.dot(v.right), p.dot(v.up)]
}

/// A feature as `v` shows it, in sheet millimetres; `None` when it is not seen from the side
/// or as a circle.
fn shown(v: &View, s: f64, held: Option<&Held>) -> Option<Seen> {
    // (a cone's axis is not where its face is)
    let h = held.filter(|h| !matches!(h, Held::Axis(..)))?;
    Some(match seen(v, h).ok()? {
        Seen::Point(_) => return None,
        Seen::Line(a, b, t) => Seen::Line(on(v, s, a), on(v, s, b), t),
        Seen::Circle(c, r, arc) => Seen::Circle(on(v, s, c), r * s, arc),
        Seen::Side(a, b, r) => Seen::Side(on(v, s, a), on(v, s, b), r * s),
    })
}

fn unit(d: P2) -> P2 {
    let l = d[0].hypot(d[1]).max(1e-300);
    [d[0] / l, d[1] / l]
}

fn lerp(a: P2, b: P2, t: f64) -> P2 {
    [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t]
}

/// The leader's foot and where the block stands, for the place `p`.
fn foot(v: &View, s: f64, held: Option<&Held>, spot: Vec3, p: [f64; 3]) -> (Foot, P2) {
    match shown(v, s, held) {
        Some(Seen::Line(a, b, _)) => {
            let at = lerp(a, b, p[0].clamp(0.0, 1.0));
            let along = unit([b[0] - a[0], b[1] - a[1]]);
            (Foot::Line { at, along }, [at[0] + p[1], at[1] + p[2]])
        }
        Some(Seen::Side(a, b, r)) => {
            let c = lerp(a, b, p[0].clamp(0.0, 1.0));
            let along = unit([b[0] - a[0], b[1] - a[1]]);
            let out = [-along[1], along[0]];
            let side = if p[1] * out[0] + p[2] * out[1] < 0.0 {
                -r
            } else {
                r
            };
            let at = [c[0] + out[0] * side, c[1] + out[1] * side];
            (Foot::Line { at, along }, [at[0] + p[1], at[1] + p[2]])
        }
        Some(Seen::Circle(c, r, _)) => {
            let (y, x) = p[0].to_radians().sin_cos();
            let out = [x, y];
            let at = [c[0] + x * r, c[1] + y * r];
            let beyond = p[1].max(-r);
            (
                Foot::Round { at, out },
                [at[0] + x * beyond, at[1] + y * beyond],
            )
        }
        _ => {
            let at = on(v, s, flat(v, spot));
            (Foot::Dot(at), [at[0] + p[1], at[1] + p[2]])
        }
    }
}

/// The place (see [`Block::place`], or [`Placed::place`] with a size) of a block taken to `p`,
/// in sheet millimetres from the view's lower left corner.
pub fn place_at(v: &View, s: f64, b: &Block, held: &[Held], spot: Vec3, p: P2) -> [f64; 3] {
    if let Some(d) = &b.size {
        return match placed::measure(v, held, d.way) {
            Ok(m) => placed::place_at(v, s, &m, p),
            Err(_) => d.place,
        };
    }
    // the leader stays where it begins
    let was = b.place;
    match shown(v, s, held.first()) {
        Some(Seen::Circle(c, r, _)) => {
            let d = [p[0] - c[0], p[1] - c[1]];
            [d[1].atan2(d[0]).to_degrees(), d[0].hypot(d[1]) - r, 0.0]
        }
        Some(Seen::Side(a, b, r)) => {
            let c = lerp(a, b, was[0]);
            let along = unit([b[0] - a[0], b[1] - a[1]]);
            let out = [-along[1], along[0]];
            let d = [p[0] - c[0], p[1] - c[1]];
            let side = (d[0] * out[0] + d[1] * out[1]).signum() * r;
            [was[0], d[0] - out[0] * side, d[1] - out[1] * side]
        }
        _ => {
            let (f, _) = foot(v, s, held.first(), spot, was);
            let (Foot::Line { at, .. } | Foot::Round { at, .. } | Foot::Dot(at)) = f;
            [was[0], p[0] - at[0], p[1] - at[1]]
        }
    }
}

/// The point of a block that [`place_at`] takes along, in sheet millimetres; `None` for a
/// distance or an angle, whose value goes to the point itself.
pub fn anchor(v: &View, s: f64, b: &Block, held: &[Held], spot: Vec3) -> Option<P2> {
    let place = match &b.size {
        None => b.place,
        Some(d) => match placed::measure(v, held, d.way) {
            Ok(placed::Measured::Round { .. }) => d.place,
            _ => return None,
        },
    };
    Some(foot(v, s, held.first(), spot, place).1)
}

/// Where a new block stands by itself: off the feature to its outer side, `far` millimetres;
/// `centre` is the middle of the body.
pub fn first_place(
    v: &View,
    s: f64,
    held: Option<&Held>,
    spot: Vec3,
    centre: Vec3,
    far: f64,
) -> [f64; 3] {
    let (here, mid) = (on(v, s, flat(v, spot)), on(v, s, flat(v, centre)));
    let away = |out: P2| -> P2 {
        // a leader straight up or down leans to the right, clear of extension lines
        let lean = if out[0].abs() < 0.2 { 0.4 * far } else { 0.0 };
        [out[0] * far + lean, out[1] * far]
    };
    match shown(v, s, held) {
        Some(Seen::Line(a, b, _)) => {
            let d = [b[0] - a[0], b[1] - a[1]];
            let share = ((here[0] - a[0]) * d[0] + (here[1] - a[1]) * d[1])
                / (d[0] * d[0] + d[1] * d[1]).max(1e-300);
            let out = match held {
                Some(Held::Plane { normal, .. }) => unit(flat(v, *normal)),
                _ => unit([here[0] - mid[0], here[1] - mid[1]]),
            };
            let o = away(out);
            [share.clamp(0.0, 1.0), o[0], o[1]]
        }
        Some(Seen::Side(a, b, _)) => {
            let along = unit([b[0] - a[0], b[1] - a[1]]);
            let mut out = [-along[1], along[0]];
            if out[1] < -1e-9 || (out[1].abs() < 1e-9 && out[0] < 0.0) {
                out = [-out[0], -out[1]];
            }
            let o = away(out);
            [0.5, o[0], o[1]]
        }
        Some(Seen::Circle(c, _, arc)) => {
            let turn = match arc {
                // out of an outer round's middle, into the open of a hollow one alike
                Some((m, _)) => m.to_degrees(),
                None => {
                    let right = c[0] >= mid[0] - 1e-6;
                    let above = c[1] >= mid[1] - 1e-6;
                    match (right, above) {
                        (true, true) => 45.0,
                        (false, true) => 135.0,
                        (false, false) => -135.0,
                        (true, false) => -45.0,
                    }
                }
            };
            [turn, far, 0.0]
        }
        _ => {
            let d = [here[0] - mid[0], here[1] - mid[1]];
            let out = if d[0].hypot(d[1]) < 1e-6 {
                [0.7, 0.7]
            } else {
                unit(d)
            };
            let o = away(out);
            [0.0, o[0], o[1]]
        }
    }
}

/// What a block stands clear of on its view, in sheet millimetres from the view's lower left
/// corner.
pub struct Room<'a> {
    /// The box of the body.
    pub body: [f64; 4],
    pub boxes: &'a [[f64; 4]],
    pub lines: &'a [(P2, P2)],
    /// The middle of the body in space: blocks go away from it.
    pub centre: Vec3,
}

/// Whether the segment from `a` to `b` goes through the box `r`.
fn through(a: P2, b: P2, r: &[f64; 4]) -> bool {
    let (mut t0, mut t1) = (0.0f64, 1.0f64);
    for k in 0..2 {
        let d = b[k] - a[k];
        let (lo, hi) = (r[k] - a[k], r[k + 2] - a[k]);
        if d.abs() < 1e-12 {
            if lo > 0.0 || hi < 0.0 {
                return false;
            }
        } else {
            let (p, q) = (lo / d, hi / d);
            t0 = t0.max(p.min(q));
            t1 = t1.min(p.max(q));
        }
    }
    t0 < t1
}

/// The nearest place found for a new block where it covers nothing of `room`, else the one
/// where it covers least.
pub fn clear_place(
    v: &View,
    s: f64,
    b: &Block,
    held: &[Held],
    spot: Vec3,
    room: &Room,
) -> [f64; 3] {
    let mut b = b.clone();
    let mut best: Option<(f64, [f64; 3])> = None;
    // turned round a circle, off a face further and further
    for k in 0..160 {
        let far = 10.0 + 2.0 * (k / 2) as f64;
        let p = try_place(v, s, &b, held, spot, room.centre, far, k);
        b.place = p;
        if let Some(d) = &mut b.size {
            d.place = p;
        }
        let mut sh = Sheet::default();
        let Ok((a, _)) = draw(&mut sh, v, s, &b, held, spot) else {
            break;
        };
        let shared = |o: &[f64; 4], gap: f64| {
            let w = (a[2].min(o[2]) - a[0].max(o[0]) + gap).max(0.0);
            let h = (a[3].min(o[3]) - a[1].max(o[1]) + gap).max(0.0);
            w * h
        };
        let mut hidden = shared(&room.body, 1.0);
        hidden += room.boxes.iter().map(|o| shared(o, 2.0)).sum::<f64>();
        let crossed = room.lines.iter().filter(|l| through(l.0, l.1, &a)).count();
        // (its own lines, not those of what is written)
        let within = |p: P2| {
            p[0] > a[0] - 0.1 && p[0] < a[2] + 0.1 && p[1] > a[1] - 0.1 && p[1] < a[3] + 0.1
        };
        let crosses = sh
            .lines
            .iter()
            .filter(|l| !(within(l.a) && within(l.b)))
            .map(|l| room.boxes.iter().filter(|o| through(l.a, l.b, o)).count())
            .sum::<usize>();
        hidden += 5.0 * (crossed + crosses) as f64;
        if best.is_none_or(|b| hidden < b.0) {
            best = Some((hidden, p));
        }
        if hidden <= 0.0 {
            break;
        }
    }
    best.map_or(b.place, |b| b.1)
}

/// The `k`-th place to try for a block, `far` millimetres off.
#[allow(clippy::too_many_arguments)]
fn try_place(
    v: &View,
    s: f64,
    b: &Block,
    held: &[Held],
    spot: Vec3,
    centre: Vec3,
    far: f64,
    k: usize,
) -> [f64; 3] {
    use placed::Measured;
    let side = if k.is_multiple_of(2) { 1.0 } else { -1.0 };
    if b.loose {
        return [0.0, 0.0, far];
    }
    if let Some(d) = &b.size {
        match placed::measure(v, held, d.way) {
            Ok(Measured::Distance { .. }) => {
                return if k.is_multiple_of(2) {
                    [1.0, far, 0.0]
                } else {
                    [0.0, -far, 0.0]
                };
            }
            Ok(Measured::Angle { reach, .. }) => {
                let back = |k: usize| usize::from(reach[k][0] + reach[k][1] < 0.0);
                return [0.5, far + 6.0, (back(0) + 2 * back(1)) as f64];
            }
            _ => {}
        }
    }
    let mut p = first_place(v, s, held.first(), spot, centre, far);
    match held.first().map(|h| seen(v, h)) {
        // round the circle the nearer ways out first
        Some(Ok(Seen::Circle(..))) => p[0] += [0.0, 90.0, -90.0, 180.0][k % 4],
        // to the other side of the leader, then from elsewhere along the feature
        seen => {
            if p[1].abs() < 0.5 * p[2].abs() {
                p[1] *= side;
            }
            if matches!(seen, Some(Ok(Seen::Line(..) | Seen::Side(..)))) {
                p[0] = [p[0], 0.15, 0.85, 0.3, 0.7][k / 2 % 5];
            }
        }
    }
    p
}

/// What stands under the size or at the leader's end, its upper left corner at the origin: the
/// drawing, how wide it is and how high without the datum letter, and the heights of the first
/// and the last row.
fn stack(b: &Block) -> (Sheet, P2, [f64; 2]) {
    let mut sh = Sheet::default();
    let (mut w, mut y, mut ends) = (0.0f64, 0.0, [0.0; 2]);
    let mut row = |h: f64, y: &mut f64| {
        *y -= h;
        if ends[0] == 0.0 {
            ends[0] = h;
        }
        ends[1] = h;
    };
    if let Some(t) = &b.more {
        row(NOTE_LINE, &mut y);
        say(&mut sh, [0.5, y + 1.3], t, TEXT, false);
        w = w.max(text_width(t, TEXT) + 1.0);
    }
    for f in &b.frames {
        row(FRAME, &mut y);
        f.draw(&mut sh, [0.0, y]);
        w = w.max(f.width());
    }
    if let Some((ra, removal)) = b.finish {
        row(FINISH, &mut y);
        let mut one = Sheet::default();
        roughness_symbol(&mut one, [3.0, y + 0.6], ra, removal);
        w = w.max(bbox(&one)[2]);
        sh.lines.extend(one.lines);
        sh.texts.extend(one.texts);
    }
    for t in b.notes.iter().flat_map(|n| n.lines()) {
        row(NOTE_LINE, &mut y);
        say(&mut sh, [0.5, y + 1.3], t, TEXT, false);
        w = w.max(text_width(t, TEXT) + 1.0);
    }
    (sh, [w, -y], ends)
}

/// `part` put on `sh`, turned by `angle` (degrees) about its origin and taken to `at`.
fn put(sh: &mut Sheet, part: Sheet, at: P2, angle: f64) {
    let (s, c) = angle.to_radians().sin_cos();
    let m = |p: P2| [at[0] + p[0] * c - p[1] * s, at[1] + p[0] * s + p[1] * c];
    for l in part.lines {
        line(sh, m(l.a), m(l.b), l.kind);
    }
    for a in part.arcs {
        let t = angle.to_radians();
        arc_thin(sh, m(a.c), a.r, a.a0 + t, a.a1 + t);
    }
    sh.solids.extend(part.solids.into_iter().map(|t| t.map(&m)));
    for t in part.texts {
        sh.texts.push(Text {
            at: m(t.at),
            angle: t.angle + angle,
            ..t
        });
    }
}

/// A datum letter in its box about `c`.
fn letter_box(sh: &mut Sheet, c: P2, letter: &str) {
    let (h, w) = (0.5 * FRAME, 0.5 * FRAME.max(text_width(letter, TEXT) + 3.0));
    rect(sh, [c[0] - w, c[1] - h], [c[0] + w, c[1] + h]);
    say(sh, [c[0], c[1] - 1.25], letter, TEXT, true);
}

/// A datum's triangle on a line at `at`, pointing along `dir` (away from the material), and
/// its letter in a box about `c`.
fn datum(sh: &mut Sheet, at: P2, dir: P2, c: P2, letter: &str) {
    let across = [-dir[1], dir[0]];
    let apex = [at[0] + dir[0] * 3.0, at[1] + dir[1] * 3.0];
    sh.solids.push([
        [at[0] + across[0] * 1.8, at[1] + across[1] * 1.8],
        [at[0] - across[0] * 1.8, at[1] - across[1] * 1.8],
        apex,
    ]);
    to_box(sh, apex, c, letter);
    letter_box(sh, c, letter);
}

/// A leader from `from` to the edge of the letter box about `c`.
fn to_box(sh: &mut Sheet, from: P2, c: P2, letter: &str) {
    let (h, w) = (0.5 * FRAME, 0.5 * FRAME.max(text_width(letter, TEXT) + 3.0));
    let d = [from[0] - c[0], from[1] - c[1]];
    let t = (w / d[0].abs().max(1e-9)).min(h / d[1].abs().max(1e-9));
    if t < 1.0 {
        line(sh, from, [c[0] + d[0] * t, c[1] + d[1] * t], Kind::Thin);
    }
}

fn dot_at(sh: &mut Sheet, c: P2) {
    let n = 10;
    let at = |i: usize| {
        let (y, x) = (TAU * i as f64 / n as f64).sin_cos();
        [c[0] + 0.7 * x, c[1] + 0.7 * y]
    };
    for i in 0..n {
        sh.solids.push([c, at(i), at(i + 1)]);
    }
}

/// Draw `b` on the view `v` at `s` sheet millimetres a unit, with the view's lower left corner
/// at the origin; `held` is what it is given to (two for a distance), `spot` a point on its
/// face. Gives the box of what is written and whether the leader ends on the face with a dot.
pub fn draw(
    sh: &mut Sheet,
    v: &View,
    s: f64,
    b: &Block,
    held: &[Held],
    spot: Vec3,
) -> Result<([f64; 4], bool), &'static str> {
    let (rows, [w, h], ends) = stack(b);
    let mut written = Sheet::default();
    if let Some(d) = &b.size {
        let before = sh.texts.len();
        let lines = sh.lines.len();
        placed::draw(sh, v, s, d, held, 0)?;
        // (its item is this block's, not one of the sheet's)
        sh.items.pop();
        let value = sh.texts[before].clone();
        // under the line the value stands on
        let down = |k: f64| {
            let (y, x) = value.angle.to_radians().sin_cos();
            [value.at[0] + y * k, value.at[1] - x * k]
        };
        let boxed = d.look == placed::Look::Basic;
        put(
            &mut written,
            Sheet {
                texts: sh.texts[before..].to_vec(),
                ..Sheet::default()
            },
            [0.0; 2],
            0.0,
        );
        if boxed {
            // (the box is the last of its lines)
            let from = sh.lines.len().saturating_sub(4).max(lines);
            written.lines.extend(sh.lines[from..].iter().cloned());
        }
        let mut under = rows;
        if let Some(l) = &b.datum {
            let at = [0.5 * FRAME, -h];
            datum(
                &mut under,
                at,
                [0.0, -1.0],
                [at[0], at[1] - 6.0 - 0.5 * FRAME],
                l,
            );
        }
        let area = Sheet {
            lines: under.lines.clone(),
            texts: under.texts.clone(),
            solids: under.solids.clone(),
            ..Sheet::default()
        };
        put(&mut written, area, down(1.3 + GAP), value.angle);
        put(
            sh,
            under,
            down(1.3 + if h > 0.0 { GAP } else { 0.0 }),
            value.angle,
        );
        return Ok((bbox(&written), false));
    }
    let (foot, at) = foot(v, s, held.first(), spot, b.place);
    let (tip, is_dot) = match &foot {
        Foot::Line { at, .. } | Foot::Round { at, .. } => (*at, false),
        Foot::Dot(at) => (*at, true),
    };
    if ends[0] == 0.0 {
        let Some(l) = &b.datum else {
            return Err("there is nothing to say");
        };
        let dir = match foot {
            Foot::Line { along, .. } => {
                let n = [-along[1], along[0]];
                let side = (at[0] - tip[0]) * n[0] + (at[1] - tip[1]) * n[1];
                if side < 0.0 {
                    [-n[0], -n[1]]
                } else {
                    n
                }
            }
            Foot::Round { out, .. } => {
                if (at[0] - tip[0]) * out[0] + (at[1] - tip[1]) * out[1] < 0.0 {
                    [-out[0], -out[1]]
                } else {
                    out
                }
            }
            Foot::Dot(_) => {
                dot_at(sh, tip);
                to_box(sh, tip, at, l);
                letter_box(sh, at, l);
                letter_box(&mut written, at, l);
                return Ok((bbox(&written), true));
            }
        };
        datum(sh, tip, dir, at, l);
        letter_box(&mut written, at, l);
        return Ok((bbox(&written), false));
    }
    // the leader comes to the nearer side of the first row, of the last one from below: the
    // rows go away from the feature
    let left = at[0] < tip[0] - 1e-6;
    let corner = [
        if left { at[0] - 2.0 - w } else { at[0] + 2.0 },
        at[1]
            + if at[1] > tip[1] {
                h - 0.5 * ends[1]
            } else {
                0.5 * ends[0]
            },
    ];
    let shoulder = if left { at[0] - 2.0 } else { at[0] + 2.0 };
    if !b.loose {
        line(sh, at, [shoulder, at[1]], Kind::Thin);
        line(sh, tip, at, Kind::Thin);
    }
    if b.loose {
        // (nothing it points at)
    } else if is_dot {
        dot_at(sh, tip);
    } else if (at[0] - tip[0]).hypot(at[1] - tip[1]) > 1.2 * ARROW {
        arrow(sh, tip, at);
    }
    let mut all = rows;
    if let Some(l) = &b.datum {
        let at = [0.5 * FRAME, -h];
        datum(
            &mut all,
            at,
            [0.0, -1.0],
            [at[0], at[1] - 6.0 - 0.5 * FRAME],
            l,
        );
    }
    put(&mut written, all.clone(), corner, 0.0);
    put(sh, all, corner, 0.0);
    Ok((bbox(&written), is_dot && !b.loose))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn v3(x: f64, y: f64, z: f64) -> Vec3 {
        Vec3::new(x, y, z)
    }

    fn datums() -> Vec<(String, bool)> {
        vec![("A".into(), false), ("B".into(), true)]
    }

    fn frame(what: Characteristic, d: &[&str]) -> Frame {
        Frame {
            what,
            zone: 0.1,
            datums: d.iter().map(|l| (l.to_string(), Material::Any)).collect(),
            ..Frame::default()
        }
    }

    #[test]
    fn only_what_the_standards_allow_is_said() {
        let ok = |f: &Frame, k| f.check(k, &datums()).is_ok();
        assert!(ok(&frame(C::Flatness, &[]), Kin::Plane));
        assert!(!ok(&frame(C::Flatness, &["A"]), Kin::Plane));
        assert!(!ok(&frame(C::Flatness, &[]), Kin::Cylinder));
        assert!(!ok(&frame(C::Perpendicularity, &[]), Kin::Plane));
        assert!(ok(&frame(C::Perpendicularity, &["A"]), Kin::Plane));
        // a datum the part does not have, and one twice
        assert!(!ok(&frame(C::Parallelism, &["C"]), Kin::Plane));
        assert!(!ok(&frame(C::Position, &["A", "A"]), Kin::Cylinder));
        assert!(ok(&frame(C::CircularRunout, &["A-B"]), Kin::Cylinder));
        // a round zone and (M) are for features with an axis
        let mut f = frame(C::Position, &["A", "B"]);
        f.round = true;
        f.material = Material::Maximum;
        assert!(ok(&f, Kin::Cylinder) && !ok(&f, Kin::Plane));
        f.datums[1].1 = Material::Maximum;
        assert!(ok(&f, Kin::Cylinder));
        assert_eq!(f.text(), "Position Ø0.1 (M) | A | B(M)");
        f.zone = 0.0;
        assert!(ok(&f, Kin::Cylinder), "nothing at maximum material");
        f.datums[0].1 = Material::Maximum;
        assert!(!ok(&f, Kin::Cylinder), "a plane has no maximum material");
        f.datums[0].1 = Material::Any;
        f.material = Material::Any;
        assert!(!ok(&f, Kin::Cylinder), "no zone at all");
        assert!(ok(&frame(C::SurfaceProfile, &[]), Kin::Free));
        // a turned face of any outline has roundness, runout and an axis, a straight one lines
        assert!(!ok(&frame(C::Circularity, &[]), Kin::Free));
        assert!(ok(&frame(C::Circularity, &[]), Kin::Turned));
        assert!(ok(&frame(C::TotalRunout, &["A"]), Kin::Turned));
        assert!(!ok(&frame(C::Straightness, &[]), Kin::Turned));
        assert!(ok(&frame(C::Straightness, &[]), Kin::Straight));
        assert!(!ok(&frame(C::Position, &["A"]), Kin::Straight));
        f = frame(C::Coaxiality, &["A"]);
        f.round = true;
        assert!(ok(&f, Kin::Turned));
    }

    #[test]
    fn a_block_stands_off_its_feature_and_is_taken_where_it_is_put() {
        // the top of a box of 40 seen from the front
        let v = plane(v3(0.0, 1.0, 0.0), v3(0.0, 0.0, 1.0), 40.0);
        assert!((v.right - v3(1.0, 0.0, 0.0)).length() < 1e-12);
        let top = Held::Plane {
            normal: v3(0.0, 0.0, 1.0),
            rim: vec![
                v3(0.0, 0.0, 20.0),
                v3(40.0, 0.0, 20.0),
                v3(40.0, 30.0, 20.0),
            ],
        };
        let (spot, centre) = (v3(10.0, 15.0, 20.0), v3(20.0, 15.0, 10.0));
        let mut b = Block {
            frames: vec![frame(C::Flatness, &[]), frame(C::Parallelism, &["B"])],
            datum: Some("A".into()),
            place: first_place(&v, 1.0, Some(&top), spot, centre, 20.0),
            ..Block::default()
        };
        let held = [top];
        let mut sh = Sheet::default();
        let (r, dot) = draw(&mut sh, &v, 1.0, &b, &held, spot).unwrap();
        assert!(!dot && r[1] > 20.0, "over the face: {r:?}");
        // the arrow's tip is on the face, over the spot
        assert!(sh
            .solids
            .iter()
            .any(|t| (t[0][0] - 10.0).abs() < 1e-9 && (t[0][1] - 20.0).abs() < 1e-9));
        // taken elsewhere it stands there, its leader from the same place
        b.place = place_at(&v, 1.0, &b, &held, spot, [30.0, 50.0]);
        assert!(((b.place[0] - 0.5).abs() - 0.25).abs() < 1e-9);
        let (q, _) = draw(&mut Sheet::default(), &v, 1.0, &b, &held, spot).unwrap();
        assert!((q[0] - 32.0).abs() < 1e-6, "{q:?}");
        // seen from above the face is met with a dot
        let v = plane(v3(0.0, 0.0, -1.0), v3(0.0, 1.0, 0.0), 40.0);
        let (_, dot) = draw(&mut Sheet::default(), &v, 1.0, &b, &held, spot).unwrap();
        assert!(dot);
    }

    #[test]
    fn a_holes_frames_and_letter_hang_under_its_size() {
        let v = plane(v3(0.0, 0.0, -1.0), v3(0.0, 1.0, 0.0), 40.0);
        let hole = Held::Cylinder {
            a: v3(10.0, 10.0, 0.0),
            b: v3(10.0, 10.0, 20.0),
            radius: 4.0,
            arc: None,
        };
        let b = Block {
            size: Some(Placed {
                after: " H7".into(),
                place: [45.0, 10.0, 0.0],
                ..Placed::default()
            }),
            frames: vec![frame(C::Perpendicularity, &["A"])],
            datum: Some("B".into()),
            ..Block::default()
        };
        let mut sh = Sheet::default();
        let (r, _) = draw(&mut sh, &v, 1.0, &b, &[hole], v3(14.0, 10.0, 10.0)).unwrap();
        let y = |t: &str| sh.texts.iter().find(|x| x.text == t).unwrap().at[1];
        assert!(y("Ø8 H7") > y("0.1") && y("0.1") > y("B"));
        assert!(r[1] < y("B") && r[3] > y("Ø8 H7"));
        assert!(sh.items.is_empty());
    }

    #[test]
    fn every_symbol_keeps_to_its_compartment() {
        for c in C::ALL {
            let mut sh = Sheet::default();
            symbol(&mut sh, [0.0; 2], c);
            assert!(!sh.lines.is_empty() || !sh.arcs.is_empty());
            let r = bbox(&sh);
            assert!(r.iter().all(|x| x.abs() < 0.5 * FRAME), "{c:?}: {r:?}");
            assert_eq!(C::of_key(c.key()), Some(c));
        }
    }
}
