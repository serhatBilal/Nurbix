//! What a punch forms in a flat wall of a sheet without taking anything away: dimples and beads,
//! louvers (cut open along one side), bridges (along two), collars drawn up round a hole. The
//! sheet keeps its thickness all over the form, its two sides run beside each other. One stands
//! alone or in a grid of rows. In the flat pattern a form is marked, not laid flat: it is made
//! of the sheet where it stands.

use crate::geom::{Curve, Frame, Surface};
use crate::sketch2d::contains;
use crate::sweep::revolved;
use crate::to_sheet::collide;
use crate::topo::{CoEdge, Edge, Face, Loop, Part};
use crate::unfold::thickness_at;
use nurbix_nurbs::Vec3;
use std::f64::consts::PI;
use std::sync::Arc;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FormKind {
    /// Round, closed.
    Dimple,
    /// Long with round ends, closed.
    Bead,
    /// Long, cut open along one side.
    Louver,
    /// A strip lifted out of the sheet, held at its two ends.
    Bridge,
    /// The rim of a hole drawn up.
    Collar,
}

impl FormKind {
    pub const ALL: [FormKind; 5] = [
        FormKind::Dimple,
        FormKind::Bead,
        FormKind::Louver,
        FormKind::Bridge,
        FormKind::Collar,
    ];

    /// Its name, in files too.
    pub fn name(self) -> &'static str {
        match self {
            FormKind::Dimple => "dimple",
            FormKind::Bead => "bead",
            FormKind::Louver => "louver",
            FormKind::Bridge => "bridge",
            FormKind::Collar => "collar",
        }
    }

    pub fn named(name: &str) -> Option<FormKind> {
        FormKind::ALL.into_iter().find(|k| k.name() == name)
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Formed {
    pub kind: FormKind,
    /// Its middle, on the wall; and how far it is turned there (degrees).
    pub at: Vec3,
    pub turned: f64,
    /// From end to end where it leaves the sheet: of a bead, a louver, a bridge.
    pub length: f64,
    /// Across, where it leaves the sheet: the diameter of a dimple; of a bridge the width of the
    /// strip, of a collar the diameter of its hole.
    pub width: f64,
    /// How far its top stands over the wall.
    pub height: f64,
    /// The inside radius of its bends.
    pub radius: f64,
    /// How far its sides lean (degrees from upright); as low as it may be, where the height does
    /// not let them stand so steep.
    pub draft: f64,
    /// Whether it goes to the other side of the sheet.
    pub down: bool,
    /// How wide the sheet is cut where it is open.
    pub gap: f64,
    /// How many of them along and across it, and how far from one to the next.
    pub count: [usize; 2],
    pub pitch: [f64; 2],
}

impl Formed {
    /// The sizes a form of this kind begins with in a sheet `t` thick.
    pub fn sized(kind: FormKind, t: f64) -> Formed {
        let round = |v: f64| (v * 2.0).round().max(1.0) / 2.0;
        let (length, width, height) = match kind {
            FormKind::Dimple => (0.0, 12.0, 2.0),
            FormKind::Bead => (30.0, 8.0, 1.5),
            FormKind::Louver => (30.0, 8.0, 3.0),
            FormKind::Bridge => (20.0, 5.0, 3.0),
            FormKind::Collar => (0.0, 5.0, 2.0),
        };
        let [length, width, height] = [length, width, height].map(|v: f64| round(v * t));
        let across = if kind == FormKind::Collar {
            width + 6.0 * t
        } else {
            width
        };
        Formed {
            kind,
            length: length.max(1.0),
            width,
            height,
            radius: 0.5 * t,
            gap: 0.1 * t,
            pitch: [round(length.max(across) + 5.0 * t), round(across + 5.0 * t)],
            ..Formed::default()
        }
    }
}

impl Default for Formed {
    fn default() -> Self {
        Formed {
            kind: FormKind::Dimple,
            at: Vec3::ZERO,
            turned: 0.0,
            length: 40.0,
            width: 12.0,
            height: 4.0,
            radius: 1.0,
            draft: 20.0,
            down: false,
            gap: 0.2,
            count: [1, 1],
            pitch: [60.0, 20.0],
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub enum FormedError {
    /// Not a flat wall with another side.
    NoWall,
    Values,
    /// Too narrow for its height: the least width.
    Narrow(f64),
    /// Too short for its height or its width: the least length.
    Short(f64),
    /// A collar lower than its bend: the least height.
    Low(f64),
    /// It does not lie in the wall with some room round it.
    Outside,
    /// Those of a grid run into each other.
    Crowded,
    /// It would run into the rest of the sheet.
    Collide,
    Broken,
}

impl std::fmt::Display for FormedError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            FormedError::NoWall => f.write_str("a form stands on a flat wall that has another side"),
            FormedError::Values => f.write_str(
                "the form's sizes must be above 0, its sides lean by 0 to 80 degrees",
            ),
            FormedError::Narrow(w) => write!(
                f,
                "with this height, radius and lean the form must be at least {w:.3} wide"
            ),
            FormedError::Short(l) => write!(
                f,
                "with this width, height and lean the form must be at least {l:.3} long"
            ),
            FormedError::Low(h) => write!(
                f,
                "with this radius the collar must be at least {h:.3} high"
            ),
            FormedError::Outside => {
                f.write_str("the form does not find room in the wall: it must stay clear of its edges and holes")
            }
            FormedError::Crowded => f.write_str("the forms of the grid run into each other"),
            FormedError::Collide => f.write_str("the form would run into the rest of the sheet"),
            FormedError::Broken => f.write_str("the form could not be put together"),
        }
    }
}

type R<T> = Result<T, FormedError>;

fn unit(v: Vec3) -> Vec3 {
    v * (1.0 / v.length().max(1e-300))
}

/// A stretch of the section of a form, from one of its points to the next.
#[derive(Clone, Copy, Debug)]
enum Stretch {
    Line,
    /// About this point (how far in, how high).
    Arc([f64; 2]),
}

/// The section of one side of the sheet: its points, how far in from where the form leaves the
/// sheet and how high; and what runs between them.
#[derive(Clone, Debug)]
struct Section {
    points: Vec<[f64; 2]>,
    runs: Vec<Stretch>,
}

/// The sections of the raised side and of the other one.
fn sections(how: &Formed, t: f64) -> R<[Section; 2]> {
    let (r, h) = (how.radius, how.height);
    if how.kind == FormKind::Collar {
        if h < r + 1e-3 * t {
            return Err(FormedError::Low(r + 1e-3 * t));
        }
        let side = |q: f64, low: f64| Section {
            points: vec![[0.0, low], [q, r], [q, h]],
            runs: vec![Stretch::Arc([0.0, r]), Stretch::Line],
        };
        return Ok([side(r, 0.0), side(r + t, -t)]);
    }
    // the angle the side rises with: as asked for, or as steep as the height lets it
    let both = 2.0 * r + t;
    let least = (1.0 - h / both).clamp(-1.0, 1.0).acos();
    let steep = (90.0 - how.draft).to_radians().min(least);
    let (s, c) = steep.sin_cos();
    let side = ((h - both * (1.0 - c)) / s).max(0.0);
    let side = if side < 1e-6 * h { 0.0 } else { side };
    let one = |low: f64, below: f64, above: f64| {
        let a = [below * s, r - below * c];
        let b = [a[0] + side * c, a[1] + side * s];
        let mut points = vec![[0.0, low], a];
        let mut runs = vec![Stretch::Arc([0.0, r])];
        if side > 0.0 {
            points.push(b);
            runs.push(Stretch::Line);
        }
        let o = [b[0] + above * s, b[1] - above * c];
        points.push([o[0], o[1] + above]);
        runs.push(Stretch::Arc(o));
        Section { points, runs }
    };
    Ok([one(0.0, r, r + t), one(-t, r + t, r)])
}

/// A place on the path the section goes along: the point, and the way in from it.
#[derive(Clone, Copy, Debug)]
struct Stop {
    p: [f64; 2],
    inward: [f64; 2],
}

/// A path to the left of which a form stands: its stops, and between them straight lines
/// (none) or arcs round a centre.
#[derive(Clone, Debug)]
struct Path {
    stops: Vec<Stop>,
    round: Vec<Option<[f64; 2]>>,
}

/// The paths round a form in its own plane (x along it), each beginning where the one before
/// ends but for a cut; and whether that closes without one.
fn paths(how: &Formed, t: f64) -> (Vec<Path>, bool) {
    let stop = |p: [f64; 2], inward: [f64; 2]| Stop { p, inward };
    let w = how.width;
    // round from a half to a half, with straight sides between where it is long
    let ring = |r: f64, l: f64| {
        let (a, b) = ([-l, 0.0], [l, 0.0]);
        let mut stops = vec![stop([-l, r], [0.0, -1.0]), stop([-l, -r], [0.0, 1.0])];
        let mut round = vec![Some(a)];
        if l > 0.0 {
            round.push(None);
            stops.push(stop([l, -r], [0.0, 1.0]));
            round.push(Some(b));
            stops.push(stop([l, r], [0.0, -1.0]));
            round.push(None);
        } else {
            round.push(Some(a));
        }
        (vec![Path { stops, round }], true)
    };
    match how.kind {
        FormKind::Dimple => ring(0.5 * w, 0.0),
        FormKind::Collar => ring(0.5 * w + t + how.radius, 0.0),
        FormKind::Bead => {
            let l = 0.5 * (how.length - w);
            ring(0.5 * w, if l > 1e-6 * w { l } else { 0.0 })
        }
        FormKind::Louver => {
            // its back and its ends; open towards -y, its middle in the middle
            let (l, y) = (0.5 * how.length - w, -0.5 * w);
            let long = l > 1e-6 * w;
            let l = if long { l } else { 0.0 };
            let mut stops = vec![stop([l + w, y], [-1.0, 0.0]), stop([l, y + w], [0.0, -1.0])];
            let mut round = vec![Some([l, y])];
            if long {
                stops.push(stop([-l, y + w], [0.0, -1.0]));
                round.push(None);
            }
            stops.push(stop([-l - w, y], [1.0, 0.0]));
            round.push(Some([-l, y]));
            (vec![Path { stops, round }], false)
        }
        FormKind::Bridge => {
            let (x, y) = (0.5 * how.length, 0.5 * w);
            let one = |s: f64| Path {
                stops: vec![
                    stop([-s * x, s * y], [s, 0.0]),
                    stop([-s * x, -s * y], [s, 0.0]),
                ],
                round: vec![None],
            };
            (vec![one(1.0), one(-1.0)], false)
        }
    }
}

fn line(a: Vec3, b: Vec3) -> Arc<Edge> {
    Arc::new(Edge::new(Curve::Line { o: a, dir: b - a }, a, b, true))
}

type Ring = Vec<(Arc<Edge>, bool)>;

fn back(ring: Ring) -> Ring {
    ring.into_iter().rev().map(|(e, f)| (e, !f)).collect()
}

fn closed(ring: Ring) -> Loop {
    let coedge = |(edge, forward)| CoEdge { edge, forward };
    Loop {
        coedges: ring.into_iter().map(coedge).collect(),
    }
}

/// A face within rings that go round it to the left, seen from where `out` points at `p`.
fn face(surface: Surface, rings: Vec<Ring>, p: Vec3, out: Vec3) -> Face {
    let (u, v) = surface.inverse(p, None);
    Face {
        same_sense: surface.normal(u, v).dot(out) > 0.0,
        surface,
        loops: rings.into_iter().map(closed).collect(),
    }
}

/// One side of the sheet along a path.
struct Skin {
    /// The points of the section at each stop.
    at: Vec<Vec<Vec3>>,
    /// The section at each stop, from the sheet up.
    up: Vec<Vec<Arc<Edge>>>,
    /// The edges along the path through each point of the section.
    along: Vec<Vec<Arc<Edge>>>,
}

/// The place of a form: its middle, x along it, z out of the raised side.
struct Seat {
    f: Frame,
    closed: bool,
}

impl Seat {
    fn at(&self, p: [f64; 2], h: f64) -> Vec3 {
        self.f.at(p[0], p[1], h)
    }

    fn dir(&self, d: [f64; 2]) -> Vec3 {
        self.f.x * d[0] + self.f.y * d[1]
    }

    /// The side `s` of the sheet along `path`, its faces put to `faces`; `over` tells the raised
    /// side, that looks out of the form.
    fn skin(&self, path: &Path, s: &Section, over: bool, faces: &mut Vec<Face>) -> Skin {
        let z = self.f.z;
        let place = |stop: &Stop, q: [f64; 2]| {
            let p = [0, 1].map(|k| stop.p[k] + stop.inward[k] * q[0]);
            self.at(p, q[1])
        };
        let at: Vec<Vec<Vec3>> = (path.stops.iter())
            .map(|stop| s.points.iter().map(|q| place(stop, *q)).collect())
            .collect();
        let up: Vec<Vec<Arc<Edge>>> = (path.stops.iter().zip(&at))
            .map(|(stop, at)| {
                let run = |(k, run): (usize, &Stretch)| match run {
                    Stretch::Line => line(at[k], at[k + 1]),
                    Stretch::Arc(o) => {
                        let (o, a, b) = (place(stop, *o), at[k], at[k + 1]);
                        let frame = Frame::new(o, unit((a - o).cross(b - o)), a - o);
                        let radius = (a - o).length();
                        Arc::new(Edge::new(Curve::Circle { frame, radius }, a, b, true))
                    }
                };
                s.runs.iter().enumerate().map(run).collect()
            })
            .collect();
        let n = path.stops.len();
        let along: Vec<Vec<Arc<Edge>>> = (path.round.iter().enumerate())
            .map(|(i, round)| {
                let (from, to) = (&at[i], &at[(i + 1) % n]);
                (from.iter().zip(to))
                    .map(|(a, b)| match round {
                        None => line(*a, *b),
                        Some(c) => {
                            let c = self.at(*c, 0.0);
                            let o = c + z * (*a - c).dot(z);
                            let radius = (*a - o).length();
                            let frame = Frame::new(o, z, *a - o);
                            Arc::new(Edge::new(Curve::Circle { frame, radius }, *a, *b, true))
                        }
                    })
                    .collect()
            })
            .collect();
        for (i, round) in path.round.iter().enumerate() {
            let j = (i + 1) % n;
            let stop = path.stops[i];
            for (k, run) in s.runs.iter().enumerate() {
                let ring = vec![
                    (along[i][k].clone(), true),
                    (up[j][k].clone(), true),
                    (along[i][k + 1].clone(), false),
                    (up[i][k].clone(), false),
                ];
                // a point of the section between its two, and the way it runs there
                let e = &up[i][k];
                let (a, b) = e.range();
                let q = e.curve.point(0.5 * (a + b));
                let rise = unit(at[i][k + 1] - at[i][k]);
                let ahead = z.cross(self.dir(stop.inward)) * -1.0;
                let out = ahead.cross(rise) * if over { 1.0 } else { -1.0 };
                let surface = match (round, run) {
                    (None, Stretch::Line) => Surface::Plane(Frame::new(q, out, ahead)),
                    (None, Stretch::Arc(o)) => {
                        let o = place(&stop, *o);
                        let radius = (q - o).length();
                        let frame = Frame::new(o, ahead, q - o);
                        Surface::Cylinder { frame, radius }
                    }
                    (Some(c), _) => {
                        let middle = {
                            let to = path.stops[j].inward;
                            let turn = [0, 1].map(|k| stop.inward[k] + to[k]);
                            // (half a turn has no middle that way: a quarter on)
                            if turn[0].hypot(turn[1]) < 1e-9 {
                                self.dir([stop.inward[1], -stop.inward[0]])
                            } else {
                                self.dir(turn) * -1.0
                            }
                        };
                        revolved(&e.curve, self.at(*c, 0.0), z, unit(middle))
                    }
                };
                faces.push(face(
                    surface,
                    vec![if over { ring } else { back(ring) }],
                    q,
                    out,
                ));
            }
        }
        Skin { at, up, along }
    }

    /// The form's faces, and the loops it cuts out of the raised side of the sheet and of the
    /// other one.
    fn form(&self, how: &Formed, t: f64, sections: &[Section; 2]) -> (Vec<Face>, [Loop; 2]) {
        let (z, collar) = (self.f.z, how.kind == FormKind::Collar);
        let (paths, _) = paths(how, t);
        let mut faces = Vec::new();
        let skins: Vec<[Skin; 2]> = (paths.iter())
            .map(|p| {
                let mut one = |k: usize| self.skin(p, &sections[k], k == 0, &mut faces);
                [one(0), one(1)]
            })
            .collect();
        let tops = [0, 1].map(|k| sections[k].points.len() - 1);
        // round the top and round the foot of both sides
        let mut round: [[Ring; 2]; 2] = Default::default();
        for (i, s) in skins.iter().enumerate() {
            for k in 0..2 {
                for (g, point) in [0, tops[k]].into_iter().enumerate() {
                    round[g][k].extend(s[k].along.iter().map(|a| (a[point].clone(), true)));
                }
            }
            if self.closed {
                continue;
            }
            // the cut from the end of this path to the beginning of the next
            let next = &skins[(i + 1) % skins.len()];
            let (a, b) = (paths[i].stops.len() - 1, 0);
            let (from, to) = (&s[0].at[a], &next[0].at[b]);
            let (from_low, to_low) = (&s[1].at[a], &next[1].at[b]);
            let ahead = unit(to[0] - from[0]);
            let out = ahead.cross(z);
            let top = line(from[tops[0]], to[tops[0]]);
            let low = line(from_low[tops[1]], to_low[tops[1]]);
            let posts = [line(from_low[0], from[0]), line(to_low[0], to[0])];
            // the edge of what is raised
            let mut ring: Ring = s[1].up[a].iter().map(|e| (e.clone(), true)).collect();
            ring.push((low.clone(), true));
            ring.extend(next[1].up[b].iter().rev().map(|e| (e.clone(), false)));
            ring.push((posts[1].clone(), true));
            ring.extend(next[0].up[b].iter().map(|e| (e.clone(), true)));
            ring.push((top.clone(), false));
            ring.extend(s[0].up[a].iter().rev().map(|e| (e.clone(), false)));
            ring.push((posts[0].clone(), false));
            let flat = |p: Vec3, n: Vec3| Surface::Plane(Frame::new(p, n, z));
            faces.push(face(flat(from[0], out), vec![ring], from[0], out));
            round[1][0].push((top, true));
            round[1][1].push((low, true));
            // the cut in the sheet before it
            let far = out * how.gap;
            let (a, b) = ([from[0], from_low[0]], [to[0], to_low[0]]);
            let (c, d) = (a.map(|p| p + far), b.map(|p| p + far));
            let ends = [line(c[1], c[0]), line(d[1], d[0])];
            let first = [line(a[0], c[0]), line(a[1], c[1])];
            let last = [line(b[0], d[0]), line(b[1], d[1])];
            let front = [line(c[0], d[0]), line(c[1], d[1])];
            let wall = |n: Vec3, ring: [(&Arc<Edge>, bool); 4]| {
                let ring: Ring = ring.into_iter().map(|(e, f)| (e.clone(), f)).collect();
                let p = ring[0].0.start;
                face(flat(p, n), vec![ring], p, n)
            };
            let [post, other] = &posts;
            faces.push(wall(
                ahead,
                [
                    (post, true),
                    (&first[0], true),
                    (&ends[0], false),
                    (&first[1], false),
                ],
            ));
            faces.push(wall(
                ahead * -1.0,
                [
                    (&last[1], true),
                    (&ends[1], true),
                    (&last[0], false),
                    (other, false),
                ],
            ));
            faces.push(wall(
                out * -1.0,
                [
                    (&ends[0], true),
                    (&front[0], true),
                    (&ends[1], false),
                    (&front[1], false),
                ],
            ));
            for k in 0..2 {
                round[0][k].push((first[k].clone(), true));
                round[0][k].push((front[k].clone(), true));
                round[0][k].push((last[k].clone(), false));
            }
        }
        let [feet, [over, under]] = round;
        let high = |ring: &Ring| ring[0].0.start;
        let (p, q) = (high(&over), high(&under));
        let level = |p: Vec3| Surface::Plane(Frame::new(p, z, self.f.x));
        if collar {
            faces.push(face(level(p), vec![over, back(under)], p, z));
        } else {
            faces.push(face(level(p), vec![over], p, z));
            faces.push(face(level(q), vec![back(under)], q, z * -1.0));
        }
        let [foot, low] = feet;
        (faces, [closed(back(foot)), closed(low)])
    }
}

/// `part` with the forms punched in its flat wall `wall`.
pub fn form(part: &Part, wall: usize, how: &Formed) -> R<Part> {
    let good = [how.width, how.height, how.radius, how.gap];
    let long = matches!(
        how.kind,
        FormKind::Bead | FormKind::Louver | FormKind::Bridge
    );
    if !good.iter().all(|v| v.is_finite() && *v > 0.0)
        || !(0.0..=80.0).contains(&how.draft)
        || long && !(how.length.is_finite() && how.length > 0.0)
        || how.count.iter().any(|n| !(1..=500).contains(n))
    {
        return Err(FormedError::Values);
    }
    let f = part.faces.get(wall).ok_or(FormedError::NoWall)?;
    let (s, turned) = f.surface.plain().ok_or(FormedError::NoWall)?;
    let Surface::Plane(p) = &*s else {
        return Err(FormedError::NoWall);
    };
    let n = unit(p.z) * if f.same_sense != turned { 1.0 } else { -1.0 };
    let t = thickness_at(part, wall).ok_or(FormedError::NoWall)?;
    let o = p.o;
    let size = part.bounds().map_or(1.0, |(a, b)| (b - a).length());
    let tol = 1e-6 * size;
    // its section, and whether it finds room between its own sides
    let sections = sections(how, t)?;
    let deep = sections[0].points.last().map_or(0.0, |p| p[0]);
    let clear = 0.02 * t;
    let least = deep + clear;
    match how.kind {
        FormKind::Dimple | FormKind::Bead if how.width < 2.0 * least => {
            return Err(FormedError::Narrow(2.0 * least))
        }
        FormKind::Louver if how.width < least => return Err(FormedError::Narrow(least)),
        FormKind::Bridge if how.length < 2.0 * least => {
            return Err(FormedError::Short(2.0 * least))
        }
        FormKind::Bead if how.length < how.width - tol => {
            return Err(FormedError::Short(how.width))
        }
        FormKind::Louver if how.length < 2.0 * how.width - tol => {
            return Err(FormedError::Short(2.0 * how.width))
        }
        _ => {}
    }
    // where they stand: x along the wall's own x as the world has it
    let at = how.at - n * (how.at - o).dot(n);
    let hint = [Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 1.0, 0.0)]
        .into_iter()
        .find(|x| x.dot(n).abs() < 0.9)
        .unwrap_or(p.x);
    let flat = Frame::new(at, n, hint);
    let (sin, cos) = how.turned.to_radians().sin_cos();
    let x = flat.x * cos + flat.y * sin;
    let (paths, joined) = paths(how, t);
    // what one takes of the wall, its cuts with it
    let outline = foot(&paths, how.gap);
    let (lo, hi) = outline
        .iter()
        .fold(([f64::MAX; 2], [f64::MIN; 2]), |(lo, hi), p| {
            (
                [lo[0].min(p[0]), lo[1].min(p[1])],
                [hi[0].max(p[0]), hi[1].max(p[1])],
            )
        });
    if (0..2).any(|k| how.count[k] > 1 && how.pitch[k] < hi[k] - lo[k] + clear) {
        return Err(FormedError::Crowded);
    }
    // the two faces of the wall, as outlines in its plane
    let rings = |i: usize| -> Vec<Vec<[f64; 2]>> {
        let ring = |l: &Loop| {
            let points = l.polyline(1e-2 * t).into_iter().map(|p| flat.local(p));
            points.map(|p| [p.x, p.y]).collect()
        };
        part.faces[i].loops.iter().map(ring).collect()
    };
    let mine = rings(wall);
    let behind: Vec<(usize, Vec<Vec<[f64; 2]>>)> = (0..part.faces.len())
        .filter(|j| {
            let f = &part.faces[*j];
            let Some((s, turned)) = f.surface.plain() else {
                return false;
            };
            let Surface::Plane(p) = &*s else { return false };
            let m = unit(p.z) * if f.same_sense != turned { 1.0 } else { -1.0 };
            m.dot(n) < -1.0 + 1e-9 && ((o - p.o).dot(n) - t).abs() < 1e-4 * t + tol
        })
        .map(|j| (j, rings(j)))
        .collect();
    let mut out = part.clone();
    let (mut made, mut under) = (Vec::new(), Vec::new());
    for i in 0..how.count[0] {
        for j in 0..how.count[1] {
            let off =
                |k: usize, i: usize| (i as f64 - 0.5 * (how.count[k] - 1) as f64) * how.pitch[k];
            let (a, b) = (off(0, i), off(1, j));
            let y = flat.z.cross(x);
            let at = at + x * a + y * b;
            // (turned half round about where it goes down, so that it still opens the same way)
            let seat = Seat {
                f: match how.down {
                    false => Frame { o: at, x, y, z: n },
                    true => Frame {
                        o: at - n * t,
                        x: -x,
                        y,
                        z: -n,
                    },
                },
                closed: joined,
            };
            let on: Vec<[f64; 2]> = (outline.iter())
                .map(|p| flat.local(seat.at(*p, 0.0)))
                .map(|p| [p.x, p.y])
                .collect();
            if !lies_in(&on, &mine, clear) {
                return Err(FormedError::Outside);
            }
            let other = behind.iter().find(|(_, r)| lies_in(&on, r, clear));
            let other = other.ok_or(FormedError::Outside)?.0;
            let (faces, [top, low]) = seat.form(how, t, &sections);
            let (over, below) = if how.down {
                (other, wall)
            } else {
                (wall, other)
            };
            out.faces[over].loops.push(top);
            out.faces[below].loops.push(low);
            under.push(other);
            made.extend(faces);
        }
    }
    let forms = Part {
        faces: made.clone(),
        ..Default::default()
    };
    // (the wall's own two sides it goes through, where they are taken away)
    let others = (0..part.faces.len()).filter(|i| *i != wall && !under.contains(i));
    let rest = Part {
        faces: others.map(|i| part.faces[i].clone()).collect(),
        ..Default::default()
    };
    if collide(&[rest, forms], &|_, _| false, 10.0 * tol) {
        return Err(FormedError::Collide);
    }
    out.faces.extend(made);
    Ok(out)
}

/// The outline of what a form takes of the wall, its cuts with it, as points.
fn foot(paths: &[Path], gap: f64) -> Vec<[f64; 2]> {
    let mut out: Vec<[f64; 2]> = Vec::new();
    for (i, p) in paths.iter().enumerate() {
        let n = p.stops.len();
        for (k, round) in p.round.iter().enumerate() {
            let (a, b) = (p.stops[k].p, p.stops[(k + 1) % n].p);
            out.push(a);
            if let Some(c) = round {
                let from = (a[1] - c[1]).atan2(a[0] - c[0]);
                let by = ((b[1] - c[1]).atan2(b[0] - c[0]) - from).rem_euclid(2.0 * PI);
                let r = (a[0] - c[0]).hypot(a[1] - c[1]);
                let steps = (by / 0.1).ceil() as usize;
                out.extend((1..steps).map(|s| {
                    let a = from + by * s as f64 / steps as f64;
                    [c[0] + r * a.cos(), c[1] + r * a.sin()]
                }));
            }
        }
        if p.round.len() < n {
            // the cut on to the next one
            let (a, b) = (p.stops[n - 1].p, paths[(i + 1) % paths.len()].stops[0].p);
            let long = (b[0] - a[0]).hypot(b[1] - a[1]);
            let out_of = [(b[1] - a[1]) / long, -(b[0] - a[0]) / long];
            let far = |p: [f64; 2]| [p[0] + out_of[0] * gap, p[1] + out_of[1] * gap];
            out.extend([a, far(a), far(b)]);
        }
    }
    out
}

/// Whether `outline` lies within the first of the rings that holds the others, clear of all.
fn lies_in(outline: &[[f64; 2]], rings: &[Vec<[f64; 2]>], clear: f64) -> bool {
    let within = |p: [f64; 2]| rings.iter().filter(|r| contains(r, p)).count() % 2 == 1;
    if !outline.iter().all(|p| within(*p)) {
        return false;
    }
    let far = |p: [f64; 2], a: [f64; 2], b: [f64; 2]| {
        let d = [b[0] - a[0], b[1] - a[1]];
        let l = d[0] * d[0] + d[1] * d[1];
        let s = ((p[0] - a[0]) * d[0] + (p[1] - a[1]) * d[1]) / l.max(1e-300);
        let s = s.clamp(0.0, 1.0);
        (p[0] - a[0] - d[0] * s).hypot(p[1] - a[1] - d[1] * s)
    };
    let n = outline.len();
    rings.iter().all(|r| {
        let m = r.len();
        !r.iter().any(|p| contains(outline, *p))
            && (0..m).all(|i| {
                let (a, b) = (r[i], r[(i + 1) % m]);
                outline.iter().all(|p| far(*p, a, b) > clear)
                    && (0..n).all(|k| far(a, outline[k], outline[(k + 1) % n]) > clear)
            })
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bend_rule::BendRule;
    use crate::primitives::box_part;
    use crate::unfold::{main_face, unfold};

    fn measured(p: &Part) -> (f64, bool) {
        let mut params = crate::TessParams::for_part(p);
        (params.deflection, params.max_angle) = (1e-3, 0.05);
        let (mut m, rep) = crate::tessellate_part(p, &params);
        m.weld(1e-7 * p.bounds().map_or(1.0, |(a, b)| (b - a).length()));
        (
            m.signed_volume(),
            rep.failed_faces == 0 && m.is_watertight(),
        )
    }

    fn all() -> Vec<Formed> {
        let one = |kind: FormKind| Formed {
            kind,
            at: Vec3::new(60.0, 40.0, 0.0),
            ..Formed::default()
        };
        vec![
            one(FormKind::Dimple),
            Formed {
                draft: 0.0,
                ..one(FormKind::Dimple)
            },
            one(FormKind::Bead),
            Formed {
                height: 1.0,
                ..one(FormKind::Bead)
            },
            one(FormKind::Louver),
            one(FormKind::Bridge),
            one(FormKind::Collar),
        ]
    }

    /// Every form closes on both sides of the sheet, takes nothing of it at its foot, and is
    /// marked in the flat pattern, which stays the plate.
    #[test]
    fn forms_stand_in_a_plate() {
        let plate = box_part(120.0, 80.0, 1.5);
        let wall = main_face(&plate).unwrap();
        for how in all() {
            for (down, turned) in [(false, 0.0), (true, 30.0)] {
                let how = Formed {
                    down,
                    turned,
                    ..how.clone()
                };
                let made = form(&plate, wall, &how).unwrap_or_else(|e| panic!("{e}: {how:?}"));
                let (v, closes) = measured(&made);
                assert!(closes && v > 0.0, "{how:?} {v}");
                // (the sheet is longer over the form: there is more of it by that alone)
                assert!((v - 14400.0).abs() < 900.0, "{how:?} {v}");
                let (lo, hi) = made.bounds().unwrap();
                let (low, high) = (1.5 - hi.z, lo.z);
                let want = match down {
                    false => (-how.height, 0.0),
                    true => (0.0, -how.height),
                };
                assert!(
                    (low - want.0).abs() + (high - want.1).abs() < 1e-6,
                    "{how:?}"
                );
                let main = main_face(&made).unwrap();
                let flat = unfold(&made, main, &BendRule::K(0.44))
                    .unwrap_or_else(|e| panic!("{e}: {how:?}"));
                assert!(flat.bends.is_empty(), "{how:?}");
                let (a, b) = flat.bounds();
                assert!((b[0] - a[0] - 120.0).abs() + (b[1] - a[1] - 80.0).abs() < 1e-6);
                let drawn = flat.part_with_bends().unwrap();
                assert!(drawn.faces.len() == 7 && measured(&drawn).1, "{how:?}");
                assert!(
                    flat.marks.len() == 1,
                    "{how:?} {} {}",
                    flat.marks.len(),
                    flat.loops.len()
                );
            }
        }
    }

    /// A grid of louvers in the wall of a tray; and what finds no room there.
    #[test]
    fn a_grid_of_louvers() {
        let plate = box_part(120.0, 80.0, 1.5);
        let wall = main_face(&plate).unwrap();
        let how = Formed {
            kind: FormKind::Louver,
            at: Vec3::new(60.0, 40.0, 0.0),
            width: 8.0,
            count: [2, 4],
            pitch: [50.0, 14.0],
            ..Formed::default()
        };
        let made = form(&plate, wall, &how).unwrap();
        assert!(measured(&made).1);
        let err = |h: Formed| form(&plate, wall, &h).map(|_| ()).unwrap_err();
        let with = |f: &dyn Fn(&mut Formed)| {
            let mut h = how.clone();
            f(&mut h);
            h
        };
        assert_eq!(err(with(&|h| h.count[1] = 7)), FormedError::Outside);
        assert_eq!(err(with(&|h| h.pitch[1] = 8.0)), FormedError::Crowded);
        assert!(matches!(err(with(&|h| h.width = 3.5)), FormedError::Narrow(w) if w > 3.5));
        assert_eq!(err(with(&|h| h.height = 0.0)), FormedError::Values);
        // on a wall already formed there is no room at the same place, and some beside it
        let main = main_face(&made).unwrap();
        assert_eq!(
            form(&made, main, &how).map(|_| ()).unwrap_err(),
            FormedError::Outside
        );
    }

    /// Under a flange there is no room for what stands higher.
    #[test]
    fn a_form_keeps_clear_of_the_rest() {
        use crate::sheet::{Bend, Flange, SheetMetal};
        let sheet = SheetMetal {
            flanges: vec![Flange {
                edge: 0,
                bends: vec![Bend {
                    angle: 135.0,
                    length: 30.0,
                }],
                inset: [0.0; 2],
            }],
            ..SheetMetal::default()
        };
        let part = sheet.part().unwrap();
        let wall = main_face(&part).unwrap();
        let (lo, hi) = part.bounds().unwrap();
        let how = Formed {
            at: (lo + hi) * 0.5,
            ..Formed::default()
        };
        assert!(measured(&form(&part, wall, &how).unwrap()).1);
    }
}
