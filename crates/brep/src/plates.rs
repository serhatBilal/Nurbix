//! Plates welded to the members of a frame: gussets in the corner two sides meet in, and the
//! caps and feet on the ends of members.

use crate::boolean::boolean;
use crate::geom::{Frame, Surface};
use crate::profile::{circle_loop, extrude, Loop2, Profile, Seg2};
use crate::profiles::section_of;
use crate::shell::offset_loop;
use crate::tess::{face_outline, outline_contains, tessellate_part, TessParams};
use crate::topo::{Face, Part};
use nurbix_mesh::csg::BoolOp;
use nurbix_mesh::tree::Tree;
use nurbix_nurbs::Vec3;

/// Where a plate stands across the corner.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Side {
    #[default]
    Middle,
    /// Flush with one end of the corner.
    First,
    /// Flush with the other.
    Last,
}

/// A plate in the corner of two sides.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Gusset {
    /// How far it reaches along each side.
    pub legs: [f64; 2],
    /// How high it still is where it ends on a side; at 0 it runs out to a point.
    pub nose: f64,
    pub thickness: f64,
    /// Cut off at the corner, where a weld may run.
    pub notch: f64,
    pub side: Side,
    /// Moved along the corner from there.
    pub shift: f64,
    /// Of a plate between a round member and a flat side square to it: how far it is turned
    /// round the member, in degrees.
    pub turned: f64,
}

impl Default for Gusset {
    fn default() -> Self {
        Gusset {
            legs: [60.0, 60.0],
            nose: 10.0,
            thickness: 5.0,
            notch: 10.0,
            side: Side::Middle,
            shift: 0.0,
            turned: 0.0,
        }
    }
}

/// The holes round the edge of a plate.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Holes {
    /// None at 0.
    pub d: f64,
    pub count: [usize; 2],
    /// From the plate's edges to the middle of the holes.
    pub edge: f64,
}

/// What closes the end of a member, or what it stands on.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum EndShape {
    /// The outline of the end, larger by this all round (below 0: smaller).
    Follow { over: f64 },
    /// A plate of its own size, with holes to bolt it down.
    Plate {
        size: [f64; 2],
        /// Of its corners.
        radius: f64,
        turned: f64,
        holes: Holes,
    },
    /// Let into the open end of a tube, smaller than it by `room` all round, its outer side
    /// `sunk` below the end.
    Plug { room: f64, sunk: f64 },
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EndPlate {
    pub thickness: f64,
    pub shape: EndShape,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PlateError {
    Values,
    /// Nothing to put a plate on.
    Empty,
    /// The two sides are neither flat nor round, or do not meet in a corner.
    Corner,
    TooThick,
    /// It is longer than the first or the second side it stands on.
    Long(usize),
    /// The end is not flat or not of lines and arcs.
    End,
    /// It is made so much smaller that nothing is left.
    Small,
    NoTube,
    Holes,
    /// A hole would come under the member.
    Under,
    Broken,
}

impl std::fmt::Display for PlateError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Self::Values => "a plate's sizes must be above 0, the rest not below",
            Self::Empty => "there is nothing picked to put a plate on",
            Self::Corner => "a gusset needs two flat or round sides that meet in a corner",
            Self::TooThick => "the plate is thicker than the corner is wide",
            Self::Long(0) => "the plate is longer than the first side it stands on",
            Self::Long(_) => "the plate is longer than the second side it stands on",
            Self::End => "an end plate needs a flat end of straight lines and arcs",
            Self::Small => "nothing is left of a plate made that much smaller",
            Self::NoTube => "a plug needs the open end of a tube",
            Self::Holes => "the holes do not find room on the plate",
            Self::Under => "a hole comes to lie under the member",
            Self::Broken => "the plate could not be put together",
        })
    }
}

impl std::error::Error for PlateError {}

type R<T> = Result<T, PlateError>;

fn unit(v: Vec3) -> Vec3 {
    v * (1.0 / v.length().max(1e-300))
}

/// A tube's side: a point of its axis, the axis, the radius.
#[derive(Clone, Copy, Debug)]
struct Round {
    c: Vec3,
    a: Vec3,
    r: f64,
}

/// The corner two sides meet in.
#[derive(Clone, Copy, Debug)]
pub struct Corner {
    /// A point of the line it runs along, and the way of that line.
    pub at: Vec3,
    pub along: Vec3,
    /// Along each side away from the corner, square to that line, and out of each side.
    pub ways: [Vec3; 2],
    pub ups: [Vec3; 2],
    /// Where along the line both sides are, from `at`.
    pub from: f64,
    pub to: f64,
    round: [Option<Round>; 2],
}

/// A side with the points of its outline.
struct Stand {
    is: Result<(Vec3, Vec3), Round>,
    points: Vec<Vec3>,
    middle: Vec3,
}

impl Stand {
    fn of(face: &Face, fine: f64) -> Option<Stand> {
        let is = match &face.surface {
            Surface::Plane(f) => Ok((f.o, f.z * if face.same_sense { 1.0 } else { -1.0 })),
            // (the outside of a tube)
            Surface::Cylinder { frame, radius } if face.same_sense => Err(Round {
                c: frame.o,
                a: frame.z,
                r: *radius,
            }),
            _ => return None,
        };
        let points: Vec<Vec3> = (face.loops.iter()).flat_map(|l| l.polyline(fine)).collect();
        if points.is_empty() {
            return None;
        }
        if let Err(r) = is {
            // (the rounded corner of a square tube is no round member: that goes at least
            // nearly halfway round)
            let f = Frame::new(r.c, r.a, Vec3::new(0.61, 0.33, 0.72));
            let mut met = [false; 12];
            for p in &points {
                let d = f.local(*p);
                let turn = d.y.atan2(d.x) / std::f64::consts::TAU + 0.5;
                met[((turn * 12.0) as usize).min(11)] = true;
            }
            if met.iter().filter(|m| **m).count() < 6 {
                return None;
            }
        }
        let big = f64::MAX;
        let (mut lo, mut hi) = (Vec3::new(big, big, big), Vec3::new(-big, -big, -big));
        for p in &points {
            lo = Vec3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z));
            hi = Vec3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z));
        }
        Some(Stand {
            is,
            points,
            middle: (lo + hi) * 0.5,
        })
    }

    fn along(&self, o: Vec3, l: Vec3) -> (f64, f64) {
        (self.points.iter())
            .map(|p| (*p - o).dot(l))
            .fold((f64::MAX, f64::MIN), |(a, b), v| (a.min(v), b.max(v)))
    }
}

/// Where two planes, each through a point with a normal, and the third square to both through
/// `near` meet.
fn meet(a: (Vec3, Vec3), b: (Vec3, Vec3), near: Vec3) -> Option<Vec3> {
    let l = a.1.cross(b.1);
    let det = l.dot(l);
    if det < 1e-8 {
        return None;
    }
    let (p, q, r) = (a.1.dot(a.0), b.1.dot(b.0), l.dot(near));
    Some((b.1.cross(l) * p + l.cross(a.1) * q + l * r) * (1.0 / det))
}

/// The corner of two sides; `flip`, of round ones, on the other side of the second one's end;
/// `turned` round a member that stands square on a flat side.
fn corner(a: &Stand, b: &Stand, flip: bool, turned: f64) -> Option<Corner> {
    let mut round = [None, None];
    // each side as a plane: a round one touched along the line nearest to the corner
    let (pa, pb) = match (a.is, b.is) {
        (Ok(p), Ok(q)) => (p, q),
        (Err(r), Ok(q)) => {
            round[0] = Some(r);
            (beside(r, q, b.middle, flip, turned)?, q)
        }
        (Ok(p), Err(r)) => {
            round[1] = Some(r);
            (p, beside(r, p, a.middle, flip, turned)?)
        }
        (Err(r), Err(s)) => {
            let l = r.a.cross(s.a);
            if l.length() < 1e-2 || (s.c - r.c).dot(unit(l)).abs() > 1e-3 * r.r.min(s.r) {
                return None;
            }
            (round[0], round[1]) = (Some(r), Some(s));
            let l = unit(l);
            // towards where the other goes from here
            let toward = |r: Round, other: Vec3| {
                let m = unit(l.cross(r.a));
                m * if (other - r.c).dot(m) < 0.0 {
                    -1.0
                } else {
                    1.0
                }
            };
            let (m, mut n) = (toward(r, b.middle), toward(s, a.middle));
            let mut m = m;
            // (what runs on through the corner has two: which is said by `flip`)
            if flip {
                let runs = |s: &Stand, r: Round, by: Vec3| {
                    let (lo, hi) = s.along(r.c, r.a);
                    let at = (by - r.c).dot(r.a);
                    (at - lo).min(hi - at)
                };
                let cross = {
                    // where the axes cross
                    let w = s.c - r.c;
                    let t = w.cross(s.a).dot(r.a.cross(s.a)) / r.a.cross(s.a).dot(r.a.cross(s.a));
                    r.c + r.a * t
                };
                match runs(a, r, cross) > runs(b, s, cross) {
                    true => n = n * -1.0,
                    false => m = m * -1.0,
                }
            }
            ((r.c + m * r.r, m), (s.c + n * s.r, n))
        }
    };
    let (na, nb) = (pa.1, pb.1);
    let c = na.dot(nb);
    // (from 10 to 170 degrees)
    if c.abs() > 0.985 {
        return None;
    }
    let near = round[0].or(round[1]).map_or(b.middle, |r| r.c);
    let at = meet(pa, pb, near)?;
    let along = unit(na.cross(nb));
    let (mut from, mut to) = (f64::MIN, f64::MAX);
    for (s, r) in [(a, round[0]), (b, round[1])] {
        let (lo, hi) = match r {
            // (right over the middle of a tube)
            Some(r) => ((r.c - at).dot(along), (r.c - at).dot(along)),
            None => s.along(at, along),
        };
        (from, to) = (from.max(lo), to.min(hi));
    }
    if round[0].is_some() || round[1].is_some() {
        if to < from - 1e-6 * (1.0 + from.abs()) {
            return None;
        }
        let m = 0.5 * (from + to);
        (from, to) = (m, m);
    } else if to <= from {
        return None;
    }
    Some(Corner {
        at,
        along,
        ways: [unit(nb - na * c), unit(na - nb * c)],
        ups: [na, nb],
        from,
        to,
        round,
    })
}

/// The plane that touches the tube `r` where a plate between it and the flat side `(o, n)`
/// stands.
fn beside(
    r: Round,
    (_, n): (Vec3, Vec3),
    middle: Vec3,
    flip: bool,
    turned: f64,
) -> Option<(Vec3, Vec3)> {
    let off = middle - r.c;
    let off = off - r.a * off.dot(r.a);
    let m = if n.cross(r.a).length() < 1e-2 {
        // square on it: a plate may stand anywhere round
        let first = match off.length() > 0.05 * r.r {
            true => unit(off),
            false => Frame::new(r.c, r.a, Vec3::new(1.0, 0.0, 0.0)).x,
        };
        let t = turned.to_radians() + if flip { std::f64::consts::PI } else { 0.0 };
        first * t.cos() + r.a.cross(first) * t.sin()
    } else {
        let m = unit(r.a.cross(n).cross(r.a));
        let side = if off.dot(m) < 0.0 { -1.0 } else { 1.0 };
        m * if flip { -side } else { side }
    };
    Some((r.c + m * r.r, m))
}

/// The corner of the faces `a` and `b`, each of a part.
pub fn corner_of(a: (&Part, usize), b: (&Part, usize), flip: bool, turned: f64) -> R<Corner> {
    let of = |(p, f): (&Part, usize)| {
        let face = p.faces.get(f).ok_or(PlateError::Empty)?;
        Stand::of(face, 0.1).ok_or(PlateError::Corner)
    };
    corner(&of(a)?, &of(b)?, flip, turned).ok_or(PlateError::Corner)
}

/// A corner found by itself.
#[derive(Clone, Copy, Debug)]
pub struct Found {
    pub faces: [usize; 2],
    pub flip: bool,
    pub is: Corner,
}

/// The corners the faces of `part` meet in right beside each other: those `with` a face, or
/// all; `reach` is what may be open between the two.
pub fn corners(part: &Part, with: Option<usize>, reach: f64) -> Vec<Found> {
    let size = part.bounds().map_or(1.0, |(a, b)| (b - a).length());
    let stands: Vec<Option<Stand>> = (part.faces.iter())
        .map(|f| Stand::of(f, 1e-3 * size))
        .collect();
    let slack = reach + 1e-6 * size;
    let (mut mesh, _) = tessellate_part(part, &TessParams::for_part(part));
    mesh.weld(1e-7 * size);
    let tree = Tree::new(&mesh);
    // (one inside a tube, with walls right beside it, is no place for a plate)
    let hidden = |c: &Corner| {
        let wide = c.to - c.from;
        let o = c.at
            + c.along * (0.5 * (c.from + c.to))
            + (c.ways[0] + c.ways[1]) * (0.02 * wide + slack);
        let hits = |d: Vec3| tree.first(o, d, 0.75 * wide).is_some();
        wide > slack && hits(c.along) && hits(c.along * -1.0)
    };
    let near = |s: &Stand, k: usize, c: &Corner| {
        // it begins at the corner, or runs through it, and goes on along the plate's way
        let mut lo = f64::MAX;
        let mut hi = f64::MIN;
        for p in &s.points {
            let d = *p - c.at;
            // (of a flat one what lies beside the stretch the two share does not count)
            let l = d.dot(c.along);
            if c.round[k].is_none()
                && c.to > c.from
                && !(c.from - slack..=c.to + slack).contains(&l)
            {
                continue;
            }
            lo = lo.min(d.dot(c.ways[k]));
            hi = hi.max(d.dot(c.ways[k]));
        }
        lo <= slack + c.round[k].map_or(0.0, |r| 0.02 * r.r) && hi > slack
    };
    let mut out = Vec::new();
    let n = stands.len();
    let first: Vec<usize> = with.map_or_else(|| (0..n).collect(), |f| vec![f]);
    for i in first {
        let Some(a) = stands.get(i).and_then(Option::as_ref) else {
            continue;
        };
        let others = if with.is_some() { 0 } else { i + 1 };
        for (j, b) in stands.iter().enumerate().skip(others) {
            let Some(b) = b.as_ref().filter(|_| j != i) else {
                continue;
            };
            let both = a.is.is_err() || b.is.is_err();
            for flip in [false, true] {
                if flip && !both {
                    continue;
                }
                let Some(c) = corner(a, b, flip, 0.0) else {
                    continue;
                };
                if near(a, 0, &c) && near(b, 1, &c) && !hidden(&c) {
                    out.push(Found {
                        faces: [i, j],
                        flip,
                        is: c,
                    });
                }
            }
        }
    }
    out
}

impl Corner {
    /// How wide the sides are there, or how thick the thinner tube is.
    pub fn width(&self) -> f64 {
        let round = (self.round.iter().flatten())
            .map(|r| 2.0 * r.r)
            .fold(f64::MAX, f64::min);
        match round < f64::MAX {
            true => round,
            false => self.to - self.from,
        }
    }

    /// The nearest to `p` of the line it runs along.
    pub fn nearest(&self, p: Vec3) -> Vec3 {
        let s = (p - self.at).dot(self.along).clamp(self.from, self.to);
        self.at + self.along * s
    }

    /// Whether another is as wide, opens as far and lies the same way up.
    pub fn like(&self, o: &Corner) -> bool {
        let open = |c: &Corner| c.ways[0].dot(c.ways[1]);
        let up = |c: &Corner| (unit(c.ways[0] + c.ways[1]).z, c.along.z.abs());
        let (a, b) = (up(self), up(o));
        let radii = |c: &Corner| {
            let mut r = c.round.map(|r| r.map_or(0.0, |r| r.r));
            r.sort_by(f64::total_cmp);
            r
        };
        let (r, s) = (radii(self), radii(o));
        let wide = |c: &Corner| c.to - c.from;
        (open(self) - open(o)).abs() < 1e-4
            && (a.0 - b.0).abs() < 1e-3
            && (a.1 - b.1).abs() < 1e-3
            && (0..2).all(|k| (r[k] - s[k]).abs() < 1e-3 * (1.0 + r[k]))
            && (wide(self) - wide(o)).abs() < 1e-3 * (1.0 + wide(self))
    }
}

/// A plate in the corner of the faces `a` and `b`, each of a part.
pub fn gusset(a: (&Part, usize), b: (&Part, usize), flip: bool, how: &Gusset) -> R<Part> {
    let g = how;
    let fine = [g.nose, g.notch].iter().all(|v| v.is_finite() && *v >= 0.0);
    let above = [g.legs[0], g.legs[1], g.thickness];
    if !fine || above.iter().any(|v| !v.is_finite() || *v <= 0.0) {
        return Err(PlateError::Values);
    }
    if !(g.shift.is_finite() && g.turned.is_finite()) || g.notch >= 0.9 * g.legs[0].min(g.legs[1]) {
        return Err(PlateError::Values);
    }
    let c = corner_of(a, b, flip, g.turned)?;
    let t = g.thickness;
    let size = g.legs[0].max(g.legs[1]);
    let tol = 1e-6 * size;
    let on_round = c.round.iter().any(Option::is_some);
    let from = match (on_round, g.side) {
        (true, _) => c.from - 0.5 * t,
        (_, Side::Middle) => 0.5 * (c.from + c.to - t) + g.shift,
        (_, Side::First) => c.from + g.shift,
        (_, Side::Last) => c.to - t - g.shift,
    };
    if !on_round && (from < c.from - tol || from + t > c.to + tol) {
        return Err(PlateError::TooThick);
    }
    // it stands on both sides all along
    for (k, (part, face)) in [a, b].into_iter().enumerate() {
        let face = &part.faces[face];
        let outline = face_outline(face, 1e-3 * size);
        let across = match c.round[k] {
            Some(_) => vec![from + 0.5 * t],
            None => vec![from + 1e-3 * t, from + 0.5 * t, from + 0.999 * t],
        };
        // (a hair off the ends, where the side may just end)
        let (lo, hi) = (g.notch.max(1e-3 * g.legs[k]), g.legs[k] * 0.9999);
        let at = |s: f64, l: f64| c.at + c.along * l + c.ways[k] * (lo + (hi - lo) * s);
        let on = |p: Vec3| (outline.as_ref()).is_none_or(|o| outline_contains(face, o, p));
        // (what is open at the corner itself may be bridged)
        let holds = across
            .iter()
            .all(|l| (1..=16).all(|i| on(at(i as f64 / 16.0, *l))));
        if !holds {
            return Err(PlateError::Long(k));
        }
    }
    // a round side is reached into, then cut out of the plate
    let into = |k: usize| match c.round[k] {
        Some(r) if 0.5 * t >= 0.95 * r.r => Err(PlateError::TooThick),
        Some(r) => {
            let sag = r.r - (r.r * r.r - 0.25 * t * t).sqrt();
            Ok(1.5 * sag + 0.01 * r.r)
        }
        None => Ok(0.0),
    };
    let deep = [into(0)?, into(1)?];
    let [ua, ub] = c.ways;
    let [na, nb] = c.ups;
    let mut points = Vec::new();
    points.push(ua * g.legs[0] - na * deep[0]);
    if g.nose > tol {
        points.push(ua * g.legs[0] + na * g.nose);
        points.push(ub * g.legs[1] + nb * g.nose);
    } else if deep[0] > 0.0 || deep[1] > 0.0 {
        points.push(ua * g.legs[0]);
        points.push(ub * g.legs[1]);
    }
    points.push(ub * g.legs[1] - nb * deep[1]);
    if g.notch > tol {
        points.push(ub * g.notch - nb * deep[1]);
        points.push(ua * g.notch - na * deep[0]);
    } else {
        let o = Vec3::default();
        points.push(
            meet((o - na * deep[0], na), (o - nb * deep[1], nb), o).ok_or(PlateError::Corner)?,
        );
    }
    let y = c.along.cross(ua);
    let mut flat: Vec<[f64; 2]> = points.iter().map(|p| [p.dot(ua), p.dot(y)]).collect();
    flat.dedup_by(|p, q| (p[0] - q[0]).hypot(p[1] - q[1]) < tol);
    let n = flat.len();
    let mut turns = (0..n).map(|i| {
        let [p, q, r] = [flat[i], flat[(i + 1) % n], flat[(i + 2) % n]];
        (q[0] - p[0]) * (r[1] - q[1]) - (q[1] - p[1]) * (r[0] - q[0])
    });
    // (it goes round the same way everywhere but at the notch)
    let sign = {
        let area: f64 = (0..n)
            .map(|i| {
                let (p, q) = (flat[i], flat[(i + 1) % n]);
                p[0] * q[1] - p[1] * q[0]
            })
            .sum();
        area.signum()
    };
    if n < 3 || turns.any(|t| t * sign < -1e-9 * size * size) {
        return Err(PlateError::Values);
    }
    if sign < 0.0 {
        flat.reverse();
    }
    let segs = (0..n)
        .map(|i| Seg2::Line {
            a: flat[i],
            b: flat[(i + 1) % n],
        })
        .collect();
    let profile = Profile {
        outer: Loop2 { segs },
        holes: Vec::new(),
    };
    let frame = Frame {
        o: c.at + c.along * from,
        x: ua,
        y,
        z: c.along,
    };
    let mut plate = extrude(&profile, &frame, t).map_err(|_| PlateError::Broken)?;
    for r in c.round.iter().flatten() {
        let long = 4.0 * (size + r.r + (c.at - r.c).length());
        let f = Frame::new(c.at - r.a * (0.5 * long), r.a, na);
        let f = Frame {
            o: r.c + r.a * ((f.o - r.c).dot(r.a)),
            ..f
        };
        let tube = extrude(&Profile::circle([0.0, 0.0], r.r), &f, long);
        let tube = tube.map_err(|_| PlateError::Broken)?;
        plate = boolean(&plate, &tube, BoolOp::Subtract).map_err(|_| PlateError::Broken)?;
        // (what a notch leaves on the other side of the tube is none of it)
        let lumps = crate::sew::components(&plate.faces);
        if lumps.len() != 1 {
            return Err(PlateError::Broken);
        }
    }
    plate.name = "gusset".into();
    Ok(plate)
}

/// The end `face` of a member: its outline and where it lies, the way out of it as Z and X along
/// its longest straight side.
fn end_of(part: &Part, face: usize) -> R<(Profile, Frame)> {
    let (p, f) = section_of(part, face).ok_or(PlateError::End)?;
    let mut best = (1e-9, 0.0);
    for s in &p.outer.segs {
        if let Seg2::Line { a, b } = s {
            let d = [b[0] - a[0], b[1] - a[1]];
            let l = d[0].hypot(d[1]);
            if l > best.0 * (1.0 + 1e-6) {
                best = (l, d[1].atan2(d[0]));
            }
        }
    }
    // (no further than to the nearest of the four ways)
    let quarter = std::f64::consts::FRAC_PI_2;
    let turn = best.1 - quarter * (best.1 / quarter).round();
    Ok((
        turned(&p, -turn),
        Frame {
            x: f.x * turn.cos() + f.y * turn.sin(),
            y: f.y * turn.cos() - f.x * turn.sin(),
            ..f
        },
    ))
}

fn turned(p: &Profile, by: f64) -> Profile {
    let (s, c) = by.sin_cos();
    let at = |q: [f64; 2]| [q[0] * c - q[1] * s, q[0] * s + q[1] * c];
    let ring = |l: &Loop2| Loop2 {
        segs: (l.segs.iter())
            .map(|s| match *s {
                Seg2::Line { a, b } => Seg2::Line { a: at(a), b: at(b) },
                Seg2::Arc { center, r, a0, a1 } => Seg2::Arc {
                    center: at(center),
                    r,
                    a0: a0 + by,
                    a1: a1 + by,
                },
            })
            .collect(),
    };
    Profile {
        outer: ring(&p.outer),
        holes: p.holes.iter().map(ring).collect(),
    }
}

/// A plate on the flat end `face` of a member.
pub fn end_plate(part: &Part, face: usize, how: &EndPlate) -> R<Part> {
    let t = how.thickness;
    if !(t.is_finite() && t > 0.0) {
        return Err(PlateError::Values);
    }
    let (end, frame) = end_of(part, face)?;
    let (profiles, from) = match how.shape {
        EndShape::Follow { over } => {
            if !over.is_finite() {
                return Err(PlateError::Values);
            }
            let outer = match over.abs() < 1e-9 {
                true => end.outer.clone(),
                false => offset_loop(&end.outer, -over).ok_or(PlateError::Small)?,
            };
            if outer.signed_area() <= 1e-9 {
                return Err(PlateError::Small);
            }
            let p = Profile {
                outer,
                holes: Vec::new(),
            };
            (vec![p], 0.0)
        }
        EndShape::Plate {
            size: [w, h],
            radius,
            turned: by,
            holes,
        } => {
            let fine = [w, h, radius, by, holes.d, holes.edge];
            if fine.iter().any(|v| !v.is_finite()) || w <= 0.0 || h <= 0.0 || radius < 0.0 {
                return Err(PlateError::Values);
            }
            if 2.0 * radius >= w.min(h) {
                return Err(PlateError::Values);
            }
            let mut p = match radius > 1e-9 {
                true => Profile::rounded_rectangle(w, h, radius),
                false => Profile::rectangle(w, h),
            };
            // (made with a corner at the origin or round it: brought to its middle)
            let c = middle(&p);
            let by = by.to_radians();
            p = turned(&moved(&p, [-c[0], -c[1]]), by);
            for at in bolted(w, h, &holes)? {
                let (s, c) = by.sin_cos();
                let at = [at[0] * c - at[1] * s, at[0] * s + at[1] * c];
                if near(&end.outer, at) < 0.5 * holes.d {
                    return Err(PlateError::Under);
                }
                p.holes.push(circle_loop(at, 0.5 * holes.d, false));
            }
            (vec![p], 0.0)
        }
        EndShape::Plug { room, sunk } => {
            let fine = room.is_finite() && sunk.is_finite() && room >= 0.0 && sunk >= 0.0;
            if !fine {
                return Err(PlateError::Values);
            }
            if end.holes.is_empty() {
                return Err(PlateError::NoTube);
            }
            let mut all = Vec::new();
            for h in &end.holes {
                let own = h.reversed();
                let outer = match room < 1e-9 {
                    true => own,
                    false => offset_loop(&own, room).ok_or(PlateError::Small)?,
                };
                if outer.signed_area() <= 1e-9 {
                    return Err(PlateError::Small);
                }
                all.push(Profile {
                    outer,
                    holes: Vec::new(),
                });
            }
            (all, -sunk - t)
        }
    };
    let frame = Frame {
        o: frame.o + frame.z * from,
        ..frame
    };
    let mut out: Option<Part> = None;
    for p in &profiles {
        let made = extrude(p, &frame, t).map_err(|_| PlateError::Broken)?;
        match &mut out {
            Some(o) => o.faces.extend(made.faces),
            None => out = Some(made),
        }
    }
    let mut out = out.ok_or(PlateError::End)?;
    out.name = "end plate".into();
    Ok(out)
}

/// Where the holes round the edge of a plate `w` by `h` lie.
fn bolted(w: f64, h: f64, holes: &Holes) -> R<Vec<[f64; 2]>> {
    let [nx, ny] = holes.count;
    if holes.d <= 0.0 || nx * ny == 0 {
        return Ok(Vec::new());
    }
    let e = holes.edge;
    let (rx, ry) = (w - 2.0 * e, h - 2.0 * e);
    let step = |room: f64, n: usize| match n {
        1 => f64::MAX,
        _ => room / (n - 1) as f64,
    };
    if nx > 100 || ny > 100 || e <= 0.5 * holes.d || rx < 0.0 || ry < 0.0 {
        return Err(PlateError::Holes);
    }
    if step(rx, nx) <= holes.d || step(ry, ny) <= holes.d {
        return Err(PlateError::Holes);
    }
    let at = |room: f64, n: usize, i: usize| match n {
        1 => 0.0,
        _ => room * (i as f64 / (n - 1) as f64 - 0.5),
    };
    let rim = |i: usize, n: usize| i == 0 || i == n - 1;
    Ok((0..nx)
        .flat_map(|i| (0..ny).map(move |j| (i, j)))
        .filter(|(i, j)| rim(*i, nx) || rim(*j, ny))
        .map(|(i, j)| [at(rx, nx, i), at(ry, ny, j)])
        .collect())
}

fn middle(p: &Profile) -> [f64; 2] {
    let (mut lo, mut hi) = ([f64::MAX; 2], [f64::MIN; 2]);
    for q in p.outer.polyline_points() {
        for k in 0..2 {
            lo[k] = lo[k].min(q[k]);
            hi[k] = hi[k].max(q[k]);
        }
    }
    [0.5 * (lo[0] + hi[0]), 0.5 * (lo[1] + hi[1])]
}

fn moved(p: &Profile, by: [f64; 2]) -> Profile {
    let at = |q: [f64; 2]| [q[0] + by[0], q[1] + by[1]];
    let ring = |l: &Loop2| Loop2 {
        segs: (l.segs.iter())
            .map(|s| match *s {
                Seg2::Line { a, b } => Seg2::Line { a: at(a), b: at(b) },
                Seg2::Arc { center, r, a0, a1 } => Seg2::Arc {
                    center: at(center),
                    r,
                    a0,
                    a1,
                },
            })
            .collect(),
    };
    Profile {
        outer: ring(&p.outer),
        holes: p.holes.iter().map(ring).collect(),
    }
}

/// How far `p` is outside a loop (0 within it).
fn near(l: &Loop2, p: [f64; 2]) -> f64 {
    let poly = l.polyline_points();
    if crate::sketch2d::contains(&poly, p) {
        return 0.0;
    }
    let n = poly.len();
    (0..n)
        .map(|i| {
            let (a, b) = (poly[i], poly[(i + 1) % n]);
            let d = [b[0] - a[0], b[1] - a[1]];
            let l2 = (d[0] * d[0] + d[1] * d[1]).max(1e-300);
            let t = ((p[0] - a[0]) * d[0] + (p[1] - a[1]) * d[1]) / l2;
            let t = t.clamp(0.0, 1.0);
            (p[0] - a[0] - d[0] * t).hypot(p[1] - a[1] - d[1] * t)
        })
        .fold(f64::MAX, f64::min)
}

/// The flat faces of `part` that are ends like `face`: as large, as wide, and looking the same way.
pub fn ends_like(part: &Part, face: usize) -> Vec<usize> {
    let of = |f: usize| {
        let (p, frame) = end_of(part, f).ok()?;
        let (mut lo, mut hi) = ([f64::MAX; 2], [f64::MIN; 2]);
        for q in p.outer.polyline_points() {
            for k in 0..2 {
                lo[k] = lo[k].min(q[k]);
                hi[k] = hi[k].max(q[k]);
            }
        }
        let mut wide = [hi[0] - lo[0], hi[1] - lo[1]];
        wide.sort_by(f64::total_cmp);
        Some((p.area(), wide, frame.z))
    };
    let Some((area, wide, n)) = of(face) else {
        return Vec::new();
    };
    let same = |a: f64, b: f64| (a - b).abs() < 1e-4 * (1.0 + a.abs());
    (0..part.faces.len())
        .filter(|f| {
            of(*f).is_some_and(|(a, w, m)| {
                same(area, a) && same(wide[0], w[0]) && same(wide[1], w[1]) && m.dot(n) > 1.0 - 1e-6
            })
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::profiles::find;
    use crate::structure::{frame, sound, Bar, Group, How};
    use crate::{Curve, Edge};
    use std::sync::Arc;

    fn v(x: f64, y: f64, z: f64) -> Vec3 {
        Vec3::new(x, y, z)
    }

    /// A post 600 high and a rail from halfway up it, in sections of these names.
    fn tee(post: &str, rail: &str) -> Part {
        let line = |a: Vec3, b: Vec3, group| Bar {
            path: Arc::new(Edge::new(Curve::Line { o: a, dir: b - a }, a, b, true)),
            group,
        };
        let bars = [
            line(v(0.0, 0.0, 0.0), v(0.0, 0.0, 600.0), 0),
            line(v(0.0, 0.0, 300.0), v(600.0, 0.0, 300.0), 1),
        ];
        let groups = [post, rail].map(|n| Group::of(find(n).unwrap().shape.clone()));
        let all = frame(&bars, &groups, &How::default()).unwrap();
        Part {
            faces: all.into_iter().flat_map(|m| m.part.faces).collect(),
            ..Default::default()
        }
    }

    fn volume(p: &Part) -> f64 {
        assert!(sound(p), "{} does not close", p.name);
        {
            let (mesh, tags, _) =
                crate::tess::tessellate_part_tagged(p, &crate::TessParams::for_part(p));
            crate::mass_props(p, &mesh, &tags).volume
        }
    }

    #[test]
    fn a_gusset_stands_in_the_corner_of_two_tubes() {
        let part = tee("SHS 50x50x3", "SHS 50x50x3");
        let all = corners(&part, None, 0.0);
        // above the rail and below it
        assert_eq!(all.len(), 2);
        assert!(!all[0].is.like(&all[1].is));
        let how = Gusset::default();
        for f in &all {
            let [a, b] = f.faces;
            let g = gusset((&part, a), (&part, b), f.flip, &how).unwrap();
            // a square less the half of one beyond the slope, and the notch
            let outline = 5.0 * (60.0 * 60.0 - 50.0 * 50.0 / 2.0 - 10.0 * 10.0 / 2.0);
            assert!((volume(&g) - outline).abs() < 1e-3, "{}", volume(&g));
            let (lo, hi) = g.bounds().unwrap();
            assert!((lo.x - 25.0).abs() < 1e-9 && (hi.x - 85.0).abs() < 1e-9);
            assert!((lo.y + 2.5).abs() < 1e-9 && (hi.y - 2.5).abs() < 1e-9);
        }
        let [a, b] = all[0].faces;
        let of = |g: Gusset| gusset((&part, a), (&part, b), false, &g).map(|_| ());
        let long = Gusset {
            legs: [60.0, 700.0],
            ..how
        };
        assert!(matches!(of(long), Err(PlateError::Long(_))));
        let thick = Gusset {
            thickness: 45.0,
            ..how
        };
        assert_eq!(of(thick), Err(PlateError::TooThick));
    }

    #[test]
    fn a_gusset_is_cut_to_round_tubes() {
        let part = tee("CHS 60.3x4", "CHS 33.7x2.6");
        let all = corners(&part, None, 0.0);
        assert_eq!(all.len(), 2);
        for f in &all {
            let [a, b] = f.faces;
            let g = gusset((&part, a), (&part, b), f.flip, &Gusset::default()).unwrap();
            let flat = 5.0 * (60.0 * 60.0 - 50.0 * 50.0 / 2.0 - 10.0 * 10.0 / 2.0);
            // (a hair more, down to the round sides)
            let more = volume(&g) - flat;
            assert!(more > 0.0 && more < 0.01 * flat, "{more}");
            let (lo, hi) = g.bounds().unwrap();
            assert!((hi.x - 30.15 - 60.0).abs() < 1e-6, "{lo:?} {hi:?}");
        }
    }

    #[test]
    fn ends_get_their_plates() {
        let part = tee("SHS 50x50x3", "SHS 50x50x3");
        let foot = (0..part.faces.len())
            .find(|f| {
                section_of(&part, *f).is_some_and(|(_, f)| f.z.z < -0.999 && f.o.z.abs() < 1e-9)
            })
            .unwrap();
        assert_eq!(ends_like(&part, foot), vec![foot]);
        let of = |shape| {
            let how = EndPlate {
                thickness: 6.0,
                shape,
            };
            end_plate(&part, foot, &how)
        };
        let p = of(EndShape::Follow { over: 5.0 }).unwrap();
        let round = |w: f64, r: f64| w * w - (4.0 - std::f64::consts::PI) * r * r;
        let made = volume(&p) / 6.0;
        assert!((made - round(60.0, 11.0)).abs() < 1e-2, "{made}");
        let (lo, hi) = p.bounds().unwrap();
        assert!((lo.z + 6.0).abs() < 1e-9 && hi.z.abs() < 1e-9);
        let holes = Holes {
            d: 11.0,
            count: [2, 2],
            edge: 15.0,
        };
        let plate = |size, holes| EndShape::Plate {
            size,
            radius: 5.0,
            turned: 0.0,
            holes,
        };
        let p = of(plate([120.0, 100.0], holes)).unwrap();
        let flat = 120.0 * 100.0
            - (4.0 - std::f64::consts::PI) * 25.0
            - std::f64::consts::PI * 5.5 * 5.5 * 4.0;
        assert!((volume(&p) / 6.0 - flat).abs() < 1e-2);
        assert_eq!(p.faces.len(), 2 + 8 + 4);
        assert_eq!(
            of(plate([80.0, 80.0], holes)).err(),
            Some(PlateError::Under)
        );
        let p = of(EndShape::Plug {
            room: 0.5,
            sunk: 2.0,
        })
        .unwrap();
        let (lo, hi) = p.bounds().unwrap();
        assert!(
            (lo.z - 2.0).abs() < 1e-9 && (hi.z - 8.0).abs() < 1e-9,
            "{lo:?}"
        );
        assert!((hi.x - 21.5).abs() < 1e-9);
    }
}
