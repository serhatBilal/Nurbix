//! Dimensions placed by hand: what they hold to on the model, what they measure of it in a
//! view, and how they are drawn. They keep to the edges and faces, not to the paper: when the
//! model changes they measure it as it is then.

use super::annotate::{arc_thin, arrow, begin_item, end_item, line, text_width, TEXT};
use super::{fmt_num, inside_circle, Kind, Sheet, Text, View};
use nurbix_nurbs::Vec3;
use std::f64::consts::{PI, TAU};

mod slanted;
pub use slanted::{at_a_corner, depth};

/// An edge of a body, kept so that it is found again (as `nurbix_brep::EdgeRef` is).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EdgeKey {
    pub index: usize,
    pub sig: Option<([f64; 3], [f64; 3])>,
    pub faces: Option<([u64; 2], u32)>,
}

/// A face of a body, kept so that it is found again: its number, its middle, its name.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FaceKey {
    pub index: usize,
    pub at: [f64; 3],
    pub name: Option<u64>,
}

/// What of a body a dimension holds to.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum On {
    Edge(EdgeKey),
    /// The start of an edge, or its end when `true`.
    End(EdgeKey, bool),
    Face(FaceKey),
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Target {
    /// The number of the body.
    pub body: u64,
    pub on: On,
}

/// Which way the distance between two points, or the length of an edge, is taken.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Way {
    #[default]
    Level,
    Upright,
    /// Straight from one to the other.
    Along,
}

impl Way {
    pub const ALL: [Way; 3] = [Way::Level, Way::Upright, Way::Along];

    pub fn name(self) -> &'static str {
        match self {
            Way::Level => "horizontal",
            Way::Upright => "vertical",
            Way::Along => "aligned",
        }
    }

    pub fn of_name(s: &str) -> Option<Way> {
        Way::ALL.into_iter().find(|w| w.name() == s)
    }
}

/// How the value stands: as it is, boxed (theoretically exact), in brackets (for reference).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Look {
    #[default]
    Plain,
    Basic,
    Reference,
}

impl Look {
    pub const ALL: [Look; 3] = [Look::Plain, Look::Basic, Look::Reference];

    pub fn name(self) -> &'static str {
        match self {
            Look::Plain => "plain",
            Look::Basic => "basic",
            Look::Reference => "reference",
        }
    }

    pub fn of_name(s: &str) -> Option<Look> {
        Look::ALL.into_iter().find(|w| w.name() == s)
    }
}

/// A dimension placed by hand on a view.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Placed {
    /// The name of its view.
    pub view: String,
    /// What it measures: one thing (a length, a radius, a diameter) or what lies between two.
    pub of: Vec<Target>,
    pub way: Way,
    /// A radius rather than a diameter; as is usual (a diameter from more than half round)
    /// when not said.
    pub radius: Option<bool>,
    /// Where it stands, in sheet millimetres from what it measures, so that it goes along.
    /// A distance: its line's place across what is measured as a share of that, how far beyond
    /// (below 0 the other way), and the value's shift along the line. A radius or a diameter:
    /// the angle (degrees) of its leader and how far past the circle the value stands (below 0
    /// inside). An angle: where along the arc the value stands (a share), the arc's radius and
    /// which of the four angles between the lines it is (0 to 3).
    pub place: [f64; 3],
    /// Written before and after the value: "4× ", " H7".
    pub before: String,
    pub after: String,
    pub look: Look,
    /// The upper and the lower deviation.
    pub limits: Option<[f64; 2]>,
}

/// What a dimension holds to as it now lies in the model (in the views' coordinates).
#[derive(Clone, Debug, PartialEq)]
pub enum Held {
    Point(Vec3),
    Line(Vec3, Vec3),
    /// A circle about `axis` (length 1); the unit direction to the middle of an arc and how
    /// far round it goes when it is not whole.
    Circle {
        centre: Vec3,
        axis: Vec3,
        radius: f64,
        arc: Option<(Vec3, f64)>,
    },
    /// A flat face: its unit normal and points of its edges.
    Plane {
        normal: Vec3,
        rim: Vec<Vec3>,
    },
    /// A cylinder over its length, its arc as a circle's.
    Cylinder {
        a: Vec3,
        b: Vec3,
        radius: f64,
        arc: Option<(Vec3, f64)>,
    },
    /// The axis of a cone or a torus.
    Axis(Vec3, Vec3),
    Sphere {
        centre: Vec3,
        radius: f64,
    },
}

impl Held {
    /// The points that say where it is.
    fn points(&self) -> Vec<Vec3> {
        match self {
            Held::Point(p) => vec![*p],
            Held::Line(a, b) | Held::Axis(a, b) | Held::Cylinder { a, b, .. } => vec![*a, *b],
            Held::Circle { centre, .. } | Held::Sphere { centre, .. } => vec![*centre],
            Held::Plane { rim, .. } => rim.clone(),
        }
    }

    fn turned(&self, t: &super::Turn) -> Held {
        let at = |p: &Vec3| t.point(*p);
        let to = |d: &Vec3| t.point(t.at + *d) - t.at;
        let arc = |a: &Option<(Vec3, f64)>| a.as_ref().map(|(d, s)| (to(d), *s));
        match self {
            Held::Point(p) => Held::Point(at(p)),
            Held::Line(a, b) => Held::Line(at(a), at(b)),
            Held::Axis(a, b) => Held::Axis(at(a), at(b)),
            Held::Circle {
                centre,
                axis,
                radius,
                arc: round,
            } => Held::Circle {
                centre: at(centre),
                axis: to(axis),
                radius: *radius,
                arc: arc(round),
            },
            Held::Plane { normal, rim } => Held::Plane {
                normal: to(normal),
                rim: rim.iter().map(at).collect(),
            },
            Held::Cylinder {
                a,
                b,
                radius,
                arc: round,
            } => Held::Cylinder {
                a: at(a),
                b: at(b),
                radius: *radius,
                arc: arc(round),
            },
            Held::Sphere { centre, radius } => Held::Sphere {
                centre: at(centre),
                radius: *radius,
            },
        }
    }
}

type P2 = [f64; 2];

fn dot(a: P2, b: P2) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}

fn sub(a: P2, b: P2) -> P2 {
    [a[0] - b[0], a[1] - b[1]]
}

/// `a + d·t`.
fn go(a: P2, d: P2, t: f64) -> P2 {
    [a[0] + d[0] * t, a[1] + d[1] * t]
}

fn unit(d: P2) -> Option<P2> {
    let l = d[0].hypot(d[1]);
    (l > 1e-12).then(|| [d[0] / l, d[1] / l])
}

fn at_angle(t: f64) -> P2 {
    [t.cos(), t.sin()]
}

/// The directions of a circle or an angle seen square on.
const SQUARE_ON: [P2; 2] = [[1.0, 0.0], [0.0, 1.0]];

/// How much of each of the two directions `b` there is in `p`.
fn in_basis(b: [P2; 2], p: P2) -> P2 {
    let turn = b[0][0] * b[1][1] - b[0][1] * b[1][0];
    [
        (p[0] * b[1][1] - p[1] * b[1][0]) / turn,
        (b[0][0] * p[1] - b[0][1] * p[0]) / turn,
    ]
}

/// The point `p` in the two directions `b`.
fn out_of(b: [P2; 2], p: P2) -> P2 {
    go([b[0][0] * p[0], b[0][1] * p[0]], b[1], p[1])
}

/// What a view shows of a [`Held`], in its coordinates.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Seen {
    Point(P2),
    /// A line, and whether it is seen in its true length.
    Line(P2, P2, bool),
    /// A circle seen square on; the angle of an arc's middle and how far round it goes.
    Circle(P2, f64, Option<(f64, f64)>),
    /// A cylinder or a circle seen from the side: its axis over its length, the radius.
    Side(P2, P2, f64),
}

const SLANT: &str = "it is seen at a slant in this view";
const OUTSIDE: &str = "it lies outside this view";

/// The arm of an aligned section (else 0) a thing is on, and the thing as that arm shows it.
fn on_arm(v: &View, h: &Held) -> Option<(usize, Held)> {
    if v.planes.iter().all(|p| p.turn.is_none()) {
        return Some((0, h.clone()));
    }
    v.planes.iter().enumerate().find_map(|(k, p)| {
        let h = p.turn.as_ref().map_or_else(|| h.clone(), |t| h.turned(t));
        let pts = h.points();
        let mid = pts.iter().map(|q| q.dot(p.across)).sum::<f64>() / pts.len().max(1) as f64;
        (p.span[0]..=p.span[1]).contains(&mid).then_some((k, h))
    })
}

/// What `v` shows of `h`.
pub fn seen(v: &View, h: &Held) -> Result<Seen, &'static str> {
    if v.name == "Isometric" {
        return Err("dimensions stand on views seen square on");
    }
    let flat = |p: Vec3| [p.dot(v.right), p.dot(v.up)];
    let along = |d: Vec3| d.dot(v.dir).abs() / d.length().max(1e-300);
    let arc_of = |a: &Option<(Vec3, f64)>| {
        a.as_ref()
            .map(|(d, sweep)| (d.dot(v.up).atan2(d.dot(v.right)), *sweep))
    };
    let line_of = |a: Vec3, b: Vec3| {
        if along(b - a) > 1.0 - 1e-9 {
            Seen::Point(flat(a))
        } else {
            Seen::Line(flat(a), flat(b), along(b - a) < 1e-6)
        }
    };
    let s = match h {
        Held::Point(p) => Seen::Point(flat(*p)),
        Held::Line(a, b) | Held::Axis(a, b) => line_of(*a, *b),
        Held::Circle {
            centre,
            axis,
            radius,
            arc,
        } => {
            if along(*axis) > 1.0 - 1e-9 {
                Seen::Circle(flat(*centre), *radius, arc_of(arc))
            } else if along(*axis) < 1e-6 && arc.is_none() {
                let d = unit(flat(*axis)).ok_or(SLANT)?;
                Seen::Side(flat(*centre), go(flat(*centre), d, 1e-7 * radius), *radius)
            } else {
                Seen::Point(flat(*centre))
            }
        }
        Held::Plane { normal, rim } => {
            if along(*normal) > 1e-6 {
                return Err(if along(*normal) > 1.0 - 1e-6 {
                    "the face is seen square on: pick what is seen of it from the side"
                } else {
                    SLANT
                });
            }
            let t = normal.cross(v.dir);
            let (mut lo, mut hi) = (None::<(f64, Vec3)>, None::<(f64, Vec3)>);
            for p in rim {
                let d = p.dot(t);
                if lo.is_none_or(|l| d < l.0) {
                    lo = Some((d, *p));
                }
                if hi.is_none_or(|l| d > l.0) {
                    hi = Some((d, *p));
                }
            }
            let ((_, a), (_, b)) = lo.zip(hi).ok_or(OUTSIDE)?;
            Seen::Line(flat(a), flat(b), true)
        }
        Held::Cylinder { a, b, radius, arc } => {
            if along(*b - *a) > 1.0 - 1e-9 {
                Seen::Circle(flat(*a), *radius, arc_of(arc))
            } else if along(*b - *a) < 1e-6 && arc.is_none() {
                Seen::Side(flat(*a), flat(*b), *radius)
            } else {
                line_of(*a, *b)
            }
        }
        Held::Sphere { centre, radius } => Seen::Circle(flat(*centre), *radius, None),
    };
    // a detail shows what lies within its circle
    let Some((c, r)) = v.round else { return Ok(s) };
    let within = |p: P2| (p[0] - c[0]).hypot(p[1] - c[1]) <= r * (1.0 + 1e-9);
    match s {
        Seen::Line(a, b, true_length) => {
            let (p, q) = inside_circle(a, b, c, r).ok_or(OUTSIDE)?;
            Ok(Seen::Line(p, q, true_length && p == a && q == b))
        }
        Seen::Point(p) if !within(p) => Err(OUTSIDE),
        s => Ok(s),
    }
}

/// What a dimension measures in its view (in the view's coordinates, uncut by its breaks).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Measured {
    /// A distance along the unit direction `along`, its extension lines along `across` (`along`
    /// turned a quarter left where the view is square on): each end's place along the one, and
    /// from where to where it lies along the other.
    Distance {
        along: P2,
        across: P2,
        ends: [(f64, P2); 2],
        value: f64,
        diameter: bool,
    },
    /// `basis`: how the view draws the two directions of its plane the arc's angles are counted
    /// from (foreshortened where it is seen at a slant).
    Round {
        centre: P2,
        radius: f64,
        arc: Option<(f64, f64)>,
        ball: bool,
        basis: [P2; 2],
    },
    /// The angle between two lines meeting at `at`: their unit directions, and each one's
    /// stretch along its own from there, in the plane of `basis` (as a circle's).
    Angle {
        at: P2,
        dirs: [P2; 2],
        reach: [P2; 2],
        basis: [P2; 2],
    },
}

fn quarter_left(d: P2) -> P2 {
    [-d[1], d[0]]
}

/// The stretch of the line `a`–`b` across `along`.
fn across(along: P2, a: P2, b: P2) -> P2 {
    let n = [-along[1], along[0]];
    let (p, q) = (dot(a, n), dot(b, n));
    [p.min(q), p.max(q)]
}

fn between(a: P2, b: P2, way: Way, size: f64) -> Result<Measured, &'static str> {
    let d = sub(b, a);
    let along = match way {
        Way::Level => [1.0, 0.0],
        Way::Upright => [0.0, 1.0],
        Way::Along => unit(d).ok_or("the two lie on one another in this view")?,
    };
    let value = dot(d, along).abs();
    if value <= 1e-9 * size {
        return Err("there is nothing between the two this way");
    }
    Ok(Measured::Distance {
        along,
        across: quarter_left(along),
        ends: [
            (dot(a, along), across(along, a, a)),
            (dot(b, along), across(along, b, b)),
        ],
        value,
        diameter: false,
    })
}

/// What `d` measures on `v` of what it holds to.
pub fn measure(v: &View, held: &[Held], way: Way) -> Result<Measured, &'static str> {
    if slanted::is(v, held) {
        return slanted::measure(v, held, way);
    }
    let size = (v.max[0] - v.min[0]).max(v.max[1] - v.min[1]).max(1e-9);
    let mut on = Vec::new();
    for h in held {
        on.push(on_arm(v, h).ok_or(OUTSIDE)?);
    }
    if on.windows(2).any(|w| w[0].0 != w[1].0) {
        return Err("the two lie on different arms of the section");
    }
    let mut shown = Vec::new();
    for (_, h) in &on {
        shown.push(seen(v, h)?);
    }
    if let [one] = shown[..] {
        return match one {
            Seen::Line(a, b, true_length) => {
                if !matches!(held[0], Held::Line(..)) {
                    return Err("a second one is needed to measure from it");
                }
                if way == Way::Along && !true_length {
                    return Err("the edge is not seen in its true length in this view");
                }
                between(a, b, way, size)
            }
            Seen::Circle(centre, radius, arc) => Ok(Measured::Round {
                centre,
                radius,
                arc,
                ball: matches!(held[0], Held::Sphere { .. }),
                basis: SQUARE_ON,
            }),
            Seen::Side(a, b, radius) => {
                let axis = unit(sub(b, a)).ok_or(SLANT)?;
                // (read from below and from the right)
                let mut along = [-axis[1], axis[0]];
                if along[0] < -1e-9 || (along[0].abs() <= 1e-9 && along[1] < 0.0) {
                    along = [-along[0], -along[1]];
                }
                let c = dot(a, along);
                let lies = across(along, a, b);
                Ok(Measured::Distance {
                    along,
                    across: quarter_left(along),
                    ends: [(c - radius, lies), (c + radius, lies)],
                    value: 2.0 * radius,
                    diameter: true,
                })
            }
            Seen::Point(_) => Err("a second one is needed to measure from it"),
        };
    }
    let [one, two] = shown[..] else {
        return Err("a dimension holds to one or two things");
    };
    // circles are measured from their middle, round things from their axis
    let plain = |s: Seen| match s {
        Seen::Circle(c, ..) => Seen::Point(c),
        Seen::Side(a, b, _) if (b[0] - a[0]).hypot(b[1] - a[1]) < 1e-6 * size => Seen::Point(a),
        Seen::Side(a, b, _) => Seen::Line(a, b, true),
        s => s,
    };
    match (plain(one), plain(two)) {
        (Seen::Point(a), Seen::Point(b)) => between(a, b, way, size),
        (Seen::Point(p), Seen::Line(a, b, _)) | (Seen::Line(a, b, _), Seen::Point(p)) => {
            let d = unit(sub(b, a)).ok_or(SLANT)?;
            square_to(d, (a, b), (p, p), size)
        }
        (Seen::Line(a, b, f), Seen::Line(p, q, g)) => {
            let d = unit(sub(b, a)).ok_or(SLANT)?;
            let e = unit(sub(q, p)).ok_or(SLANT)?;
            let turn = d[0] * e[1] - d[1] * e[0];
            if turn.abs() < 1e-7 {
                return square_to(d, (a, b), (p, q), size);
            }
            if !(f && g) {
                return Err("the angle is not seen in its true size in this view");
            }
            // where the lines meet
            let w = sub(p, a);
            let at = go(a, d, (w[0] * e[1] - w[1] * e[0]) / turn);
            let lies = |a: P2, b: P2, d: P2| {
                let (s, t) = (dot(sub(a, at), d), dot(sub(b, at), d));
                [s.min(t), s.max(t)]
            };
            Ok(Measured::Angle {
                at,
                dirs: [d, e],
                reach: [lies(a, b, d), lies(p, q, e)],
                basis: SQUARE_ON,
            })
        }
        _ => Err(SLANT),
    }
}

/// The distance between the line `a` along `d` and the line or point `b`, square to `d`.
fn square_to(d: P2, a: (P2, P2), b: (P2, P2), size: f64) -> Result<Measured, &'static str> {
    let mut along = [-d[1], d[0]];
    if along[0] < -1e-9 || (along[0].abs() <= 1e-9 && along[1] < 0.0) {
        along = [-along[0], -along[1]];
    }
    let (p, q) = (dot(a.0, along), dot(b.0, along));
    if (p - q).abs() <= 1e-9 * size {
        return Err("there is nothing between the two this way");
    }
    Ok(Measured::Distance {
        along,
        across: quarter_left(along),
        ends: [(p, across(along, a.0, a.1)), (q, across(along, b.0, b.1))],
        value: (p - q).abs(),
        diameter: false,
    })
}

/// Where `v` draws `h` (its coordinates, breaks taken out): lines and circles as polylines, a
/// point as one of a single point; none when it does not show it in a way that can be measured.
pub fn outline(v: &View, h: &Held) -> Vec<Vec<P2>> {
    if slanted::is(v, std::slice::from_ref(h)) {
        return slanted::outline(v, h);
    }
    let Some((arm, h)) = on_arm(v, h) else {
        return Vec::new();
    };
    // what a section takes off is not there
    if let Some(p) = v.planes.get(arm) {
        let deepest = h
            .points()
            .iter()
            .map(|q| q.dot(v.dir))
            .fold(f64::MIN, f64::max);
        let round = match &h {
            Held::Circle { radius, .. }
            | Held::Cylinder { radius, .. }
            | Held::Sphere { radius, .. } => *radius,
            _ => 0.0,
        };
        let size = (v.max[0] - v.min[0]).max(v.max[1] - v.min[1]);
        if deepest + round < p.depth + 1e-6 * size {
            return Vec::new();
        }
    }
    let lines = match seen(v, &h) {
        Err(_) => Vec::new(),
        Ok(Seen::Point(p)) => vec![vec![p]],
        Ok(Seen::Line(a, b, _)) => vec![vec![a, b]],
        Ok(Seen::Circle(c, r, arc)) => {
            let (mid, sweep) = arc.unwrap_or((0.0, TAU));
            let n = (sweep / TAU * 64.0).ceil().max(4.0) as usize;
            let at = |i: usize| mid + sweep * (i as f64 / n as f64 - 0.5);
            vec![(0..=n).map(|i| go(c, at_angle(at(i)), r)).collect()]
        }
        Ok(Seen::Side(a, b, r)) => match unit(sub(b, a)) {
            None => Vec::new(),
            Some(d) => {
                let n = [-d[1], d[0]];
                let beside = |t: f64| vec![go(a, n, t), go(b, n, t)];
                if matches!(h, Held::Circle { .. }) {
                    vec![vec![go(a, n, -r), go(a, n, r)]]
                } else {
                    vec![beside(r), beside(-r), beside(0.0)]
                }
            }
        },
    };
    let on_paper = |l: Vec<P2>| l.into_iter().map(|p| v.broken(p)).collect();
    lines.into_iter().map(on_paper).collect()
}

impl View {
    /// A place of the view where a broken view draws it.
    pub fn broken(&self, p: P2) -> P2 {
        let mut x = p[0];
        for [from, to, taken] in &self.breaks {
            if x >= to + taken {
                x -= taken;
            } else if x > *from {
                x = from + (x - from) * (to - from) / (to - from + taken).max(1e-300);
            }
        }
        [x, p[1]]
    }
}

/// A distance on the paper: along `along`, the ends' places and stretches across, all in sheet
/// millimetres.
struct Run {
    along: P2,
    across: P2,
    ends: [(f64, P2); 2],
    /// The least and the most of the ends across.
    low: f64,
    high: f64,
}

impl Run {
    fn new(v: &View, s: f64, along: P2, n: P2, ends: [(f64, P2); 2]) -> Run {
        let on = |u: f64, w: f64| {
            let p = v.broken(go([along[0] * u, along[1] * u], n, w));
            [(p[0] - v.min[0]) * s, (p[1] - v.min[1]) * s]
        };
        let ends = ends.map(|(u, w)| {
            let (p, q) = (on(u, w[0]), on(u, w[1]));
            let ([u, a], [_, b]) = (in_basis([along, n], p), in_basis([along, n], q));
            (u, [a.min(b), a.max(b)])
        });
        Run {
            along,
            across: n,
            ends,
            low: ends[0].1[0].min(ends[1].1[0]),
            high: ends[0].1[1].max(ends[1].1[1]),
        }
    }

    fn at(&self, u: f64, w: f64) -> P2 {
        go([self.along[0] * u, self.along[1] * u], self.across, w)
    }

    fn middle(&self) -> f64 {
        0.5 * (self.ends[0].0 + self.ends[1].0)
    }
}

/// The two directions an angle's arc runs between for the `which`-th of the four: the angle of
/// the first, and how far on (either way) the second is.
fn sector(dirs: &[P2; 2], which: usize) -> (f64, f64) {
    let side = |d: P2, back: bool| {
        let a = d[1].atan2(d[0]);
        if back {
            a + PI
        } else {
            a
        }
    };
    let (a, b) = (side(dirs[0], which & 1 != 0), side(dirs[1], which & 2 != 0));
    let mut on = (b - a).rem_euclid(TAU);
    if on > PI {
        on -= TAU;
    }
    (a, on)
}

/// The place (see [`Placed::place`]) of a dimension of `m` whose line or value is taken to `p`,
/// in sheet millimetres from the view's lower left corner; `s` sheet millimetres a unit.
pub fn place_at(v: &View, s: f64, m: &Measured, p: P2) -> [f64; 3] {
    let on = |q: P2| {
        let q = v.broken(q);
        [(q[0] - v.min[0]) * s, (q[1] - v.min[1]) * s]
    };
    match m {
        Measured::Distance {
            along,
            across,
            ends,
            ..
        } => {
            let run = Run::new(v, s, *along, *across, *ends);
            let [u, w] = in_basis([run.along, run.across], p);
            let u = u - run.middle();
            let u = if u.abs() < 2.5 { 0.0 } else { u };
            if w >= run.high {
                [1.0, w - run.high, u]
            } else if w <= run.low {
                [0.0, w - run.low, u]
            } else {
                [(w - run.low) / (run.high - run.low), 0.0, u]
            }
        }
        Measured::Round {
            centre,
            radius,
            basis,
            ..
        } => {
            let d = sub(p, on(*centre));
            let [x, y] = in_basis(*basis, d);
            let t = y.atan2(x);
            let rim = out_of(*basis, at_angle(t));
            [
                t.to_degrees(),
                d[0].hypot(d[1]) - radius * s * rim[0].hypot(rim[1]),
                0.0,
            ]
        }
        Measured::Angle {
            at, dirs, basis, ..
        } => {
            let d = in_basis(*basis, sub(p, on(*at)));
            // on which side of each line, along the other
            let turn = dirs[0][0] * dirs[1][1] - dirs[0][1] * dirs[1][0];
            let a = (d[0] * dirs[1][1] - d[1] * dirs[1][0]) / turn;
            let b = (dirs[0][0] * d[1] - dirs[0][1] * d[0]) / turn;
            let which = usize::from(a < 0.0) + 2 * usize::from(b < 0.0);
            let (from, by) = sector(dirs, which);
            let mut t = (d[1].atan2(d[0]) - from).rem_euclid(TAU);
            if t > PI {
                t -= TAU;
            }
            [
                (t / by).clamp(0.1, 0.9),
                d[0].hypot(d[1]).max(4.0),
                which as f64,
            ]
        }
    }
}

/// The way meant by taking the value of a distance between two points to `p` (sheet
/// millimetres as in [`place_at`]): over or under them level, beside them upright, else
/// straight along.
pub fn way_towards(v: &View, s: f64, held: &[Held], p: P2) -> Way {
    if slanted::is(v, held) {
        return slanted::way_towards(v, held, [p[0] / s + v.min[0], p[1] / s + v.min[1]]);
    }
    let ends = |h: &Held| match on_arm(v, h).and_then(|(_, h)| seen(v, &h).ok()) {
        Some(Seen::Point(a)) | Some(Seen::Circle(a, ..)) => vec![a],
        Some(Seen::Line(a, b, _)) | Some(Seen::Side(a, b, _)) => vec![a, b],
        None => Vec::new(),
    };
    let pts: Vec<P2> = held
        .iter()
        .flat_map(ends)
        .map(|q| {
            let q = v.broken(q);
            [(q[0] - v.min[0]) * s, (q[1] - v.min[1]) * s]
        })
        .collect();
    let range = |k: usize| {
        let c = pts.iter().map(|p| p[k]);
        (
            c.clone().fold(f64::MAX, f64::min),
            c.fold(f64::MIN, f64::max),
        )
    };
    let ((x0, x1), (y0, y1)) = (range(0), range(1));
    if x1 - x0 < 1e-6 {
        return Way::Upright;
    }
    if y1 - y0 < 1e-6 {
        return Way::Level;
    }
    let (in_x, in_y) = ((x0..=x1).contains(&p[0]), (y0..=y1).contains(&p[1]));
    match (in_x, in_y) {
        (true, false) => Way::Level,
        (false, true) => Way::Upright,
        _ => Way::Along,
    }
}

/// `+0.02`, `-0.01`, `0`.
fn deviation(v: f64) -> String {
    let s = format!("{:.3}", v.abs());
    let s = s.trim_end_matches('0').trim_end_matches('.');
    match v {
        v if v.abs() < 5e-4 => "0".into(),
        v if v < 0.0 => format!("-{s}"),
        _ => format!("+{s}"),
    }
}

/// The value of a dimension as it is written: the line itself, and an upper and a lower
/// deviation stacked after it.
fn said(d: &Placed, value: &str) -> (String, Option<[String; 2]>) {
    let mut main = format!("{}{value}{}", d.before, d.after);
    let mut stacked = None;
    match d.limits {
        Some([up, low]) if (up + low).abs() < 5e-7 && up.abs() >= 5e-4 => {
            main += &format!(" ±{}", deviation(up.abs()).trim_start_matches('+'));
        }
        Some([up, low]) if up.abs() >= 5e-4 || low.abs() >= 5e-4 => {
            stacked = Some([deviation(up), deviation(low)]);
        }
        _ => {}
    }
    if d.look == Look::Reference {
        main = format!("({main})");
    }
    (main, stacked)
}

/// Height of the stacked deviations (mm).
const SMALL: f64 = 2.2;

struct Value {
    main: String,
    stacked: Option<[String; 2]>,
    boxed: bool,
    width: f64,
}

impl Value {
    fn new(d: &Placed, value: &str) -> Value {
        let (main, stacked) = said(d, value);
        let boxed = d.look == Look::Basic;
        let mut width = text_width(&main, TEXT);
        if let Some(two) = &stacked {
            width += 0.8 + two.iter().map(|t| text_width(t, SMALL)).fold(0.0, f64::max);
        }
        if boxed {
            width += 1.6;
        }
        Value {
            main,
            stacked,
            boxed,
            width,
        }
    }

    /// Written with its middle at `at` over a line through there, turned by `angle` degrees.
    fn write(&self, sh: &mut Sheet, at: P2, angle: f64) {
        let x = at_angle(angle.to_radians());
        let y = [-x[1], x[0]];
        let on = |u: f64, w: f64| go(go(at, x, u), y, w);
        let mut u = -0.5 * self.width + if self.boxed { 0.8 } else { 0.0 };
        let mut put = |u: f64, w: f64, height: f64, t: &str| {
            sh.texts.push(Text {
                at: on(u, w),
                height,
                text: t.into(),
                centred: false,
                angle,
            });
        };
        put(u, 1.3, TEXT, &self.main);
        u += text_width(&self.main, TEXT) + 0.8;
        if let Some([up, low]) = &self.stacked {
            put(u, 3.7, SMALL, up);
            put(u, 0.8, SMALL, low);
        }
        if self.boxed {
            let (h, k) = (0.5 * self.width, [0.4, 5.4]);
            let c = [on(-h, k[0]), on(h, k[0]), on(h, k[1]), on(-h, k[1])];
            for i in 0..4 {
                line(sh, c[i], c[(i + 1) % 4], Kind::Thin);
            }
        }
    }
}

/// The angle (degrees) a text along `d` reads from below or from the right at.
fn readable(d: P2) -> f64 {
    let mut a = d[1].atan2(d[0]).to_degrees();
    while a > 90.0 + 1e-6 {
        a -= 180.0;
    }
    while a <= -90.0 + 1e-6 {
        a += 180.0;
    }
    if a.abs() < 1e-9 {
        0.0
    } else {
        a
    }
}

/// How long an arrowhead and what is around it needs (mm).
const HEAD: f64 = 3.0;

/// Draw `d`, the `which`-th of its sheet, on the view `v` at `s` sheet millimetres a unit, with
/// the view's lower left corner at the origin.
pub fn draw(
    sh: &mut Sheet,
    v: &View,
    s: f64,
    d: &Placed,
    held: &[Held],
    which: usize,
) -> Result<(), &'static str> {
    let m = measure(v, held, d.way)?;
    begin_item(sh, &format!("P{which}"), false, true);
    if let Some(i) = sh.items.last_mut() {
        i.placed = Some(which);
    }
    let on = |q: P2| {
        let q = v.broken(q);
        [(q[0] - v.min[0]) * s, (q[1] - v.min[1]) * s]
    };
    match m {
        Measured::Distance {
            along,
            across,
            ends,
            value,
            diameter,
        } => {
            let radius = diameter && d.radius == Some(true);
            let number = match (diameter, radius) {
                (true, false) => format!("Ø{}", fmt_num(value)),
                (true, true) => format!("R{}", fmt_num(0.5 * value)),
                _ => fmt_num(value),
            };
            distance(sh, &Run::new(v, s, along, across, ends), d, &number);
        }
        Measured::Round {
            centre,
            radius,
            arc,
            ball,
            basis,
        } => {
            let small = arc.is_some_and(|(_, sweep)| sweep <= PI + 1e-6);
            let as_radius = d.radius.unwrap_or(small);
            let number = format!(
                "{}{}{}",
                if ball { "S" } else { "" },
                if as_radius { "R" } else { "Ø" },
                fmt_num(if as_radius { radius } else { 2.0 * radius })
            );
            let ring = Ring {
                c: on(centre),
                r: radius * s,
                basis,
            };
            round(sh, &ring, arc, as_radius, d, &number);
        }
        Measured::Angle {
            at,
            dirs,
            reach,
            basis,
        } => {
            let ring = Ring {
                c: on(at),
                r: d.place[1].max(4.0),
                basis,
            };
            angle(sh, &ring, &dirs, reach, s, d);
        }
    }
    end_item(sh);
    Ok(())
}

fn distance(sh: &mut Sheet, run: &Run, d: &Placed, number: &str) {
    let [share, beyond, shift] = d.place;
    let w = run.low + share.clamp(0.0, 1.0) * (run.high - run.low) + beyond;
    for (u, [a, b]) in run.ends {
        // from the nearest of what is measured to a little past the dimension line
        let from = w.clamp(a, b);
        let dir = (w - from).signum();
        if (w - from).abs() > 1.0 {
            line(
                sh,
                run.at(u, from + dir),
                run.at(u, w + dir * 1.5),
                Kind::Thin,
            );
        }
    }
    let (lo, hi) = (
        run.ends[0].0.min(run.ends[1].0),
        run.ends[0].0.max(run.ends[1].0),
    );
    let value = Value::new(d, number);
    let half = 0.5 * value.width;
    let mut mid = run.middle() + shift;
    if shift == 0.0 && hi - lo < value.width + 2.0 {
        mid = hi + HEAD + 3.0 + half;
    }
    let inside = hi - lo >= 2.0 * HEAD + 1.0;
    let (mut from, mut to) = if inside {
        (lo, hi)
    } else {
        (lo - HEAD - 2.0, hi + HEAD + 2.0)
    };
    // under a value standing past the ends
    if mid + half > hi {
        to = to.max(mid + half);
    }
    if mid - half < lo {
        from = from.min(mid - half);
    }
    line(sh, run.at(from, w), run.at(to, w), Kind::Thin);
    let (a, b) = (run.at(lo, w), run.at(hi, w));
    if inside {
        arrow(sh, a, b);
        arrow(sh, b, a);
    } else {
        arrow(sh, a, run.at(lo - 9.0, w));
        arrow(sh, b, run.at(hi + 9.0, w));
    }
    value.write(sh, run.at(mid, w), readable(run.along));
}

/// A circle on the paper, in sheet millimetres, as the view foreshortens it.
struct Ring {
    c: P2,
    r: f64,
    basis: [P2; 2],
}

impl Ring {
    /// The place at the angle `t`, `r` from the middle.
    fn at(&self, t: f64, r: f64) -> P2 {
        go(self.c, out_of(self.basis, at_angle(t)), r)
    }

    /// The thin arc from the angle `a` to `b`.
    fn arc(&self, sh: &mut Sheet, a: f64, b: f64) {
        if self.basis == SQUARE_ON {
            return arc_thin(sh, self.c, self.r, a, b);
        }
        let n = ((b - a) / 0.1).ceil().max(2.0) as usize;
        let on = |k: usize| self.at(a + (b - a) * k as f64 / n as f64, self.r);
        for k in 0..n {
            line(sh, on(k), on(k + 1), Kind::Thin);
        }
    }
}

fn round(
    sh: &mut Sheet,
    ring: &Ring,
    arc: Option<(f64, f64)>,
    as_radius: bool,
    d: &Placed,
    number: &str,
) {
    let t = d.place[0].to_radians();
    let (c, tip) = (ring.c, ring.at(t, ring.r));
    let out = sub(tip, c);
    let r = out[0].hypot(out[1]);
    let dir = unit(out).unwrap_or([1.0, 0.0]);
    let beyond = d.place[1].max(-r);
    let elbow = go(c, dir, r + beyond);
    if beyond >= 0.0 {
        line(sh, elbow, tip, Kind::Thin);
        arrow(sh, tip, go(tip, dir, 9.0));
    } else {
        let start = if as_radius { c } else { go(c, dir, -r) };
        line(sh, start, tip, Kind::Thin);
        arrow(sh, tip, c);
        if !as_radius {
            arrow(sh, start, c);
        }
    }
    // the value on a level shoulder, away from the circle (towards its middle inside)
    let value = Value::new(d, number);
    let out = if (dir[0] >= -1e-9) == (beyond >= 0.0) {
        1.0
    } else {
        -1.0
    };
    let end = [elbow[0] + out * (value.width + 1.0), elbow[1]];
    line(sh, elbow, end, Kind::Thin);
    value.write(sh, [0.5 * (elbow[0] + end[0]), elbow[1]], 0.0);
    // an arc carried on to the leader
    if let Some((mid, sweep)) = arc {
        let mut off = (t - mid).rem_euclid(TAU);
        if off > PI {
            off -= TAU;
        }
        let half = 0.5 * sweep;
        if off.abs() > half {
            let end = mid + half * off.signum();
            let on = mid + off;
            ring.arc(sh, end.min(on), end.max(on));
        }
    }
}

fn angle(sh: &mut Sheet, ring: &Ring, dirs: &[P2; 2], reach: [P2; 2], s: f64, d: &Placed) {
    let which = (d.place[2].max(0.0) as usize).min(3);
    let (from, by) = sector(dirs, which);
    let r = ring.r;
    for (k, a) in [from, from + by].into_iter().enumerate() {
        // the line carried on to the arc where it does not reach it
        let back = if which & (1 << k) != 0 { -1.0 } else { 1.0 };
        let (p, q) = (reach[k][0] * s * back, reach[k][1] * s * back);
        let (near, far) = (p.min(q), p.max(q));
        let at = |t: f64| ring.at(a, t);
        if r > far + 1.0 {
            line(sh, at(far.max(0.0) + 1.0), at(r + 1.5), Kind::Thin);
        } else if r < near - 1.0 {
            line(sh, at(near - 1.0), at(r - 1.5), Kind::Thin);
        }
    }
    let on = |a: f64| ring.at(a, r);
    let step = HEAD / r * by.signum();
    let (a, b) = (from, from + by);
    if by.abs() * r >= 2.0 * HEAD + 1.0 {
        ring.arc(sh, a.min(b), a.max(b));
        arrow(sh, on(a), on(a + step));
        arrow(sh, on(b), on(b - step));
    } else {
        let (a0, b0) = (a - 1.7 * step, b + 1.7 * step);
        ring.arc(sh, a0.min(b0), a0.max(b0));
        arrow(sh, on(a), on(a - step));
        arrow(sh, on(b), on(b + step));
    }
    let value = Value::new(d, &format!("{}°", fmt_num(by.abs().to_degrees())));
    let at = from + by * d.place[0].clamp(0.0, 1.0);
    let u = unit(out_of(ring.basis, at_angle(at))).unwrap_or([1.0, 0.0]);
    // (along the arc there)
    let turned = readable(out_of(ring.basis, quarter_left(at_angle(at))));
    // over the arc, or under it where that is the way the value reads
    let up = at_angle((turned + 90.0).to_radians());
    let sag = r - (r * r - (0.5 * value.width).min(r).powi(2)).max(0.0).sqrt();
    let clear = if dot(up, u) > 0.0 { 0.0 } else { sag.min(3.0) };
    value.write(sh, go(on(at), up, clear), turned);
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::drawing::{CutPlane, Scaled, Turn};

    fn v3(x: f64, y: f64, z: f64) -> Vec3 {
        Vec3::new(x, y, z)
    }

    /// The front view (x to the right, z up) of a box of 100 × 60.
    fn front() -> View {
        View {
            name: "Front".into(),
            lines: Vec::new(),
            arcs: Vec::new(),
            min: [0.0, 0.0],
            max: [100.0, 60.0],
            right: v3(1.0, 0.0, 0.0),
            up: v3(0.0, 0.0, 1.0),
            dir: v3(0.0, 1.0, 0.0),
            regions: Vec::new(),
            planes: Vec::new(),
            round: None,
            breaks: Vec::new(),
            opened: Vec::new(),
            refused: false,
            middle: None,
            ghost: Default::default(),
            scaled: Scaled::Sheet,
        }
    }

    fn value(m: Result<Measured, &'static str>) -> f64 {
        match m.unwrap() {
            Measured::Distance { value, .. } => value,
            Measured::Round { radius, .. } => radius,
            Measured::Angle { dirs, .. } => sector(&dirs, 0).1.abs().to_degrees(),
        }
    }

    fn drawn(v: &View, d: &Placed, held: &[Held]) -> Sheet {
        let mut sh = Sheet::default();
        draw(&mut sh, v, 1.0, d, held, 0).unwrap();
        sh
    }

    #[test]
    fn distances_radii_and_angles_are_measured_as_they_are_seen() {
        let v = front();
        let slope = Held::Line(v3(0.0, 0.0, 0.0), v3(30.0, 0.0, 40.0));
        let one = |w| value(measure(&v, std::slice::from_ref(&slope), w));
        assert_eq!(
            [one(Way::Level), one(Way::Upright), one(Way::Along)],
            [30.0, 40.0, 50.0]
        );
        // leaning away from the viewer: its extents, not its length
        let away = [Held::Line(v3(0.0, 0.0, 0.0), v3(30.0, 5.0, 40.0))];
        assert_eq!(value(measure(&v, &away, Way::Level)), 30.0);
        assert!(measure(&v, &away, Way::Along).is_err());
        // two flat faces seen from the side
        let face = |z: f64| Held::Plane {
            normal: v3(0.0, 0.0, 1.0),
            rim: vec![v3(0.0, 0.0, z), v3(100.0, 0.0, z), v3(100.0, 30.0, z)],
        };
        assert_eq!(
            value(measure(&v, &[face(0.0), face(60.0)], Way::Level)),
            60.0
        );
        assert!(measure(&v, &[face(0.0), face(0.0)], Way::Level).is_err());
        assert!(measure(&v, &[face(0.0)], Way::Level).is_err());
        // a hole seen square on: its size, its middle over a face, its angle to an edge
        let hole = Held::Cylinder {
            a: v3(40.0, 0.0, 25.0),
            b: v3(40.0, 30.0, 25.0),
            radius: 6.0,
            arc: None,
        };
        assert_eq!(
            value(measure(&v, std::slice::from_ref(&hole), Way::Level)),
            6.0
        );
        assert_eq!(value(measure(&v, &[face(0.0), hole], Way::Level)), 25.0);
        let level = Held::Line(v3(0.0, 0.0, 0.0), v3(10.0, 0.0, 0.0));
        let a = value(measure(&v, &[level, slope], Way::Level));
        assert!((a - (4f64 / 3.0).atan().to_degrees()).abs() < 1e-9);
    }

    #[test]
    fn a_dimension_keeps_its_distance_when_what_it_measures_grows() {
        let v = front();
        let edge = |l: f64, z: f64| [Held::Line(v3(0.0, 0.0, z), v3(l, 0.0, z))];
        let m = measure(&v, &edge(100.0, 60.0), Way::Level).unwrap();
        let d = Placed {
            view: "Front".into(),
            place: place_at(&v, 1.0, &m, [50.5, 72.0]),
            ..Placed::default()
        };
        assert_eq!(d.place, [1.0, 12.0, 0.0]);
        let sh = drawn(&v, &d, &edge(80.0, 90.0));
        assert_eq!(sh.texts[0].text, "80");
        assert!(sh.lines.iter().any(|l| l.a[1] == 102.0 && l.b[1] == 102.0));
        // and taken there again it is where it is
        let m = measure(&v, &edge(80.0, 90.0), Way::Level).unwrap();
        assert_eq!(place_at(&v, 1.0, &m, [40.0, 102.0]), d.place);
        // over two points level, beside them upright, off their corner straight along
        let two = [
            Held::Point(v3(10.0, 0.0, 10.0)),
            Held::Point(v3(50.0, 0.0, 30.0)),
        ];
        let way = |p| way_towards(&v, 1.0, &two, p);
        assert_eq!(
            [way([30.0, 50.0]), way([70.0, 20.0]), way([70.0, 50.0])],
            [Way::Level, Way::Upright, Way::Along]
        );
    }

    #[test]
    fn values_carry_their_tolerances_and_words() {
        let v = front();
        let edge = [Held::Line(v3(0.0, 0.0, 0.0), v3(100.0, 0.0, 0.0))];
        let says = |d: Placed| -> Vec<String> {
            let texts = drawn(&v, &d, &edge).texts;
            texts.into_iter().map(|t| t.text).collect()
        };
        let d = |limits, look| Placed {
            limits,
            look,
            before: "2× ".into(),
            after: " H7".into(),
            ..Placed::default()
        };
        assert_eq!(says(d(None, Look::Plain)), ["2× 100 H7"]);
        assert_eq!(says(d(None, Look::Reference)), ["(2× 100 H7)"]);
        assert_eq!(says(d(Some([0.1, -0.1]), Look::Plain)), ["2× 100 H7 ±0.1"]);
        assert_eq!(
            says(d(Some([0.035, 0.0]), Look::Plain)),
            ["2× 100 H7", "+0.035", "0"]
        );
    }

    #[test]
    fn a_radius_an_angle_and_a_broken_length_are_drawn() {
        let v = front();
        let quarter = [Held::Circle {
            centre: v3(50.0, 0.0, 30.0),
            axis: v3(0.0, 1.0, 0.0),
            radius: 10.0,
            arc: Some((v3(0.5f64.sqrt(), 0.0, 0.5f64.sqrt()), 0.5 * PI)),
        }];
        let d = Placed {
            place: [45.0, 8.0, 0.0],
            ..Placed::default()
        };
        let sh = drawn(&v, &d, &quarter);
        assert_eq!(sh.texts[0].text, "R10");
        assert!(sh.arcs.is_empty());
        // led to where the arc does not go, the arc is carried on
        let d = Placed {
            place: [170.0, 8.0, 0.0],
            radius: Some(false),
            ..Placed::default()
        };
        let sh = drawn(&v, &d, &quarter);
        assert_eq!((sh.texts[0].text.as_str(), sh.arcs.len()), ("Ø20", 1));
        let arc = &sh.arcs[0];
        assert!((arc.a1 - arc.a0 - 80f64.to_radians()).abs() < 1e-9);
        // the angle of two lines, and the one beside it
        let lines = [
            Held::Line(v3(0.0, 0.0, 0.0), v3(50.0, 0.0, 0.0)),
            Held::Line(v3(0.0, 0.0, 0.0), v3(30.0, 0.0, 30.0)),
        ];
        let m = measure(&v, &lines, Way::Level).unwrap();
        for (p, says) in [([20.0, 8.0], "45°"), ([-5.0, 20.0], "135°")] {
            let d = Placed {
                place: place_at(&v, 1.0, &m, p),
                ..Placed::default()
            };
            assert_eq!(drawn(&v, &d, &lines).texts[0].text, says);
        }
        // a length across a break says what it is and is drawn as short as the view
        let mut v = front();
        v.breaks = vec![[30.0, 35.0, 45.0]];
        let edge = [Held::Line(v3(0.0, 0.0, 0.0), v3(100.0, 0.0, 0.0))];
        let sh = drawn(&v, &Placed::default(), &edge);
        assert_eq!(sh.texts[0].text, "100");
        assert!(sh.lines.iter().all(|l| l.a[0] <= 55.0 && l.b[0] <= 55.0));
    }

    #[test]
    fn on_a_turned_arm_a_thing_is_measured_where_it_is_drawn() {
        // the arm past z = 20 bent 30° towards +x, seen along x
        let mut v = front();
        v.name = "Section A-A".into();
        (v.right, v.dir) = (v3(0.0, -1.0, 0.0), v3(1.0, 0.0, 0.0));
        let up = v3(0.0, 0.0, 1.0);
        let turn = Turn {
            at: v3(20.0, 0.0, 20.0),
            axis: v3(0.0, 1.0, 0.0),
            angle: -30f64.to_radians(),
        };
        let plane = |span, turn| CutPlane {
            across: up,
            span,
            depth: 20.0,
            turn,
        };
        v.planes = vec![
            plane([f64::NEG_INFINITY, 20.0], None),
            plane([20.0, f64::INFINITY], Some(turn)),
        ];
        let axis = |x: f64, z: f64| Held::Cylinder {
            a: v3(x, 0.0, z),
            b: v3(x, 30.0, z),
            radius: 3.0,
            arc: None,
        };
        let on_arm = |t: f64| {
            let th = 30f64.to_radians();
            axis(20.0 + t * th.sin(), 20.0 + t * th.cos())
        };
        let m = measure(&v, &[on_arm(5.0), on_arm(12.0)], Way::Level);
        assert!((value(m) - 7.0).abs() < 1e-9);
        assert!(measure(&v, &[axis(20.0, 8.0), on_arm(12.0)], Way::Level).is_err());
    }
}
