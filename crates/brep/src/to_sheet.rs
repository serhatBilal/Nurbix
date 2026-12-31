//! A solid made sheet metal: flat faces of it become the walls of a bent sheet, chosen edges
//! between them its bends; at the other edges the walls are cut free of each other.
//!
//! Every wall is its face, set back along its edges: where it is bent up to where the bend
//! begins, where it meets another wall far enough for the two to have the gap between them. The
//! walls and the bends are made one by one, without the faces they touch each other with, and
//! sewn together, so that nothing is cut and no surface is approached.

use crate::bend_rule::BendRule;
use crate::geom::{Curve, Frame, Surface};
use crate::prism::prism;
use crate::topo::{CoEdge, Edge, Face, Loop, Part};
use crate::unfold::{unfold, UnfoldError};
use crate::wire::reversed;
use crate::EdgeForm;
use nurbix_nurbs::Vec3;
use std::sync::Arc;

/// How a solid becomes a sheet.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ToSheet {
    pub thickness: f64,
    /// The inside radius of the bends.
    pub radius: f64,
    /// The sheet is laid round the solid, and not taken out of it.
    pub outside: bool,
    /// Between two walls that meet without a bend.
    pub gap: f64,
    /// The width of the cuts at the ends of the bends (0: none).
    pub relief: f64,
}

impl Default for ToSheet {
    fn default() -> Self {
        ToSheet {
            thickness: 1.5,
            radius: 2.0,
            outside: false,
            gap: 0.2,
            relief: 0.0,
        }
    }
}

/// An edge two walls could be bent along.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Fold {
    /// Its number among the part's edges.
    pub edge: usize,
    /// The wall it is seen from, and the one it leads to.
    pub from: usize,
    pub to: usize,
    pub length: f64,
    /// How far the sheet is bent there, in degrees.
    pub angle: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub enum ToSheetError {
    /// The face picked is not flat.
    NotFlat,
    /// A value no sheet can have.
    Values,
    /// This edge does not lie between two flat faces at an angle.
    NoFold(usize),
    /// These edges are not joined to the first wall by other bends.
    Apart(usize),
    /// The bends go round in a ring.
    Ring,
    /// No room is left for a bend, or for a wall between its bends.
    NoRoom,
    /// Material lies beside a bend and no cut parts them.
    NeedsRelief,
    /// Two walls run into each other.
    Collide,
    /// The flat pattern would lie on itself.
    Overlap,
    Broken,
}

impl std::fmt::Display for ToSheetError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Self::NotFlat => "the first wall must be a flat face",
            Self::Values => {
                "the thickness and the radius must be above 0, the gap and the relief not below"
            }
            Self::NoFold(e) => {
                return write!(
                    f,
                    "edge {} does not lie between two flat faces at an angle",
                    e + 1
                )
            }
            Self::Apart(n) => {
                return write!(
                    f,
                    "{n} of the bends are not joined to the first wall by other bends"
                )
            }
            Self::Ring => "the bends go round in a ring; leave one of them out",
            Self::NoRoom => "a wall is too small for its bends: take a smaller radius or thickness",
            Self::NeedsRelief => "material lies beside the end of a bend: give a relief or a gap",
            Self::Collide => "two walls would run into each other",
            Self::Overlap => {
                "the walls would lie on each other in the flat pattern: choose other bends"
            }
            Self::Broken => "the sheet could not be put together",
        })
    }
}

impl std::error::Error for ToSheetError {}

type R<T> = Result<T, ToSheetError>;

fn unit(v: Vec3) -> Vec3 {
    v * (1.0 / v.length().max(1e-300))
}

/// The outward normal of a flat face.
fn normal(f: &Face) -> Option<Vec3> {
    let (s, turned) = f.surface.plain()?;
    match &*s {
        Surface::Plane(p) => Some(unit(p.z) * if f.same_sense != turned { 1.0 } else { -1.0 }),
        _ => None,
    }
}

/// The faces on the two sides of every edge of the part, by the edge's number.
struct Sides {
    edges: Vec<Arc<Edge>>,
    of: Vec<Vec<usize>>,
    number: std::collections::HashMap<*const Edge, usize>,
}

impl Sides {
    fn new(part: &Part) -> Sides {
        let edges = part.edges();
        let number: std::collections::HashMap<_, _> = (edges.iter().enumerate())
            .map(|(i, e)| (Arc::as_ptr(e), i))
            .collect();
        let mut of = vec![Vec::new(); edges.len()];
        for (i, f) in part.faces.iter().enumerate() {
            for c in f.loops.iter().flat_map(|l| &l.coedges) {
                of[number[&Arc::as_ptr(&c.edge)]].push(i);
            }
        }
        Sides { edges, of, number }
    }

    /// The other face at an edge of `face`.
    fn over(&self, edge: usize, face: usize) -> Option<usize> {
        match self.of[edge][..] {
            [a, b] if a == face && b != face => Some(b),
            [a, b] if b == face && a != face => Some(a),
            _ => None,
        }
    }

    /// The angle between the outward normals at an edge two flat faces meet along.
    fn angle(&self, part: &Part, edge: usize) -> Option<f64> {
        let [a, b] = self.of[edge][..] else {
            return None;
        };
        let (n, m) = (normal(&part.faces[a])?, normal(&part.faces[b])?);
        let turn = n.cross(m).length().atan2(n.dot(m));
        let e = &self.edges[edge];
        let straight = matches!(e.form(), Some(EdgeForm::Line));
        (a != b && straight && turn > 1e-3 && turn < 179f64.to_radians()).then_some(turn)
    }
}

/// The edges the walls reached from `first` over the bends `chosen` could be bent along, those
/// chosen among them; each seen from the wall reached first.
pub fn folds(part: &Part, first: usize, chosen: &[usize]) -> Vec<Fold> {
    let sides = Sides::new(part);
    let mut out: Vec<Fold> = Vec::new();
    let mut walls = vec![first];
    let mut next = 0;
    while next < walls.len() {
        let from = walls[next];
        next += 1;
        let Some(f) = part.faces.get(from) else {
            continue;
        };
        for c in f.loops.iter().flat_map(|l| &l.coedges) {
            let edge = sides.number[&Arc::as_ptr(&c.edge)];
            let (Some(to), Some(turn)) = (sides.over(edge, from), sides.angle(part, edge)) else {
                continue;
            };
            if out.iter().any(|f| f.edge == edge) {
                continue;
            }
            let picked = chosen.contains(&edge);
            if walls.contains(&to) && !picked {
                continue;
            }
            out.push(Fold {
                edge,
                from,
                to,
                length: (c.edge.end - c.edge.start).length(),
                angle: turn.to_degrees(),
            });
            if picked && !walls.contains(&to) {
                walls.push(to);
            }
        }
    }
    // (an edge seen before the wall behind it was reached another way is no fold any more)
    out.retain(|f| chosen.contains(&f.edge) || !walls.contains(&f.to));
    out
}

/// The edges round the face `first` that are bent when nothing else is said: all of them, or
/// those that go with the ones before them.
pub fn suggested(part: &Part, first: usize, how: &ToSheet) -> Vec<usize> {
    let sides = Sides::new(part);
    let Some(face) = part.faces.get(first) else {
        return Vec::new();
    };
    // (its outline, not its holes)
    let wide = |l: &&Loop| {
        let pts = l.polyline(1.0);
        let far = |p: &Vec3| (*p - pts[0]).length();
        pts.iter().map(far).fold(0.0, f64::max)
    };
    let outline = (face.loops.iter())
        .filter(|l| !l.coedges.is_empty())
        .max_by(|a, b| wide(a).total_cmp(&wide(b)));
    let round: Vec<usize> = (outline.iter().flat_map(|l| &l.coedges))
        .map(|c| sides.number[&Arc::as_ptr(&c.edge)])
        .collect();
    let all: Vec<usize> = (folds(part, first, &[]).iter())
        .map(|f| f.edge)
        .filter(|e| round.contains(e))
        .collect();
    let good = |bends: &[usize]| to_sheet(part, first, bends, how).is_ok();
    if all.len() > 24 || all.is_empty() || good(&all) {
        return all;
    }
    let mut some = Vec::new();
    for e in all {
        some.push(e);
        if !good(&some) {
            some.pop();
        }
    }
    some
}

/// A side of a wall as it is walked, the wall on its left.
#[derive(Clone)]
pub(crate) struct Side {
    pub(crate) edge: Edge,
    /// How far it is set back.
    pub(crate) back: f64,
    /// The bend along it.
    pub(crate) bend: Option<usize>,
}

pub(crate) struct Wall {
    pub(crate) n: Vec3,
    pub(crate) loops: Vec<Vec<Side>>,
}

/// Where a bend lies on one of its walls: the loop and the side of it.
#[derive(Clone, Copy)]
struct At {
    wall: usize,
    on: usize,
}

struct Bend {
    /// Along the edge, as the first of its walls is walked.
    o: Vec3,
    dir: Vec3,
    length: f64,
    turn: f64,
    /// Towards the side of the walls the axis lies on: along their normals, or against.
    towards: f64,
    walls: [usize; 2],
    /// The stretch it takes along the edge.
    from: f64,
    to: f64,
}

/// The first place the edge, walked on from its share `from`, has `g` cross 0 upwards.
fn crosses(e: &Edge, from: f64, g: impl Fn(Vec3) -> f64) -> Option<f64> {
    let (ta, tb) = e.range();
    let at = |t: f64| g(e.curve.point(ta + (tb - ta) * t));
    if let Curve::Line { .. } = e.curve {
        let (a, b) = (g(e.start), g(e.end));
        let t = a / (a - b);
        return (b > a && t >= from - 1e-9 && t <= 1.0 + 1e-12).then_some(t.clamp(0.0, 1.0));
    }
    let n = 64;
    let mut last = (from, at(from));
    for k in 1..=n {
        let t = from + (1.0 - from) * k as f64 / n as f64;
        let here = (t, at(t));
        if last.1 <= 0.0 && here.1 > 0.0 {
            let (mut lo, mut hi) = (last.0, here.0);
            for _ in 0..70 {
                let m = 0.5 * (lo + hi);
                if at(m) > 0.0 {
                    hi = m;
                } else {
                    lo = m;
                }
            }
            return Some(0.5 * (lo + hi));
        }
        last = here;
    }
    None
}

pub(crate) fn line(a: Vec3, b: Vec3) -> Edge {
    Edge::new(Curve::Line { o: a, dir: b - a }, a, b, true)
}

/// `e` from its share `t` on, beginning at `p`.
fn from_on(e: &Edge, t: f64, p: Vec3) -> Edge {
    if let Curve::Line { .. } = e.curve {
        return line(p, e.end);
    }
    let (ta, tb) = e.range();
    Edge::spanning(e.curve.clone(), p, e.end, ta + (tb - ta) * t, tb)
}

/// How two sides that follow each other meet once they are set back.
enum Meet {
    /// At these points, one side ending at the first, the next beginning at the last, and lines
    /// between them.
    At(Vec<Vec3>),
    /// Within the next side (or the one before), at this share of it.
    Within(f64, Vec3),
    /// The next side (or the one before) is gone.
    Gone,
}

impl Side {
    fn is_line(&self) -> bool {
        matches!(self.edge.curve, Curve::Line { .. })
    }

    /// Its direction at its beginning, and at its end.
    fn ways(&self) -> (Vec3, Vec3) {
        self.edge.end_tangents()
    }

    fn turned(&self) -> Side {
        Side {
            edge: reversed(&self.edge),
            ..self.clone()
        }
    }
}

/// How `a`, a straight side set back, meets the side `b` after it; `n` is the normal both are
/// walked about.
fn meet(a: &Side, b: &Side, n: Vec3, tol: f64) -> R<Meet> {
    let v = a.edge.end;
    let (along, in_a) = (a.ways().1, n.cross(a.ways().1));
    let ends = v + in_a * a.back;
    if b.is_line() {
        let to = b.ways().0;
        let in_b = n.cross(to);
        let turn = along.cross(to).dot(n);
        if turn.abs() < 1e-9 {
            if along.dot(to) < 0.0 {
                return Err(ToSheetError::NoRoom);
            }
            let next = v + in_b * b.back;
            return Ok(Meet::At(match (a.back - b.back).abs() < tol {
                true => vec![ends],
                false => vec![ends, next],
            }));
        }
        // (the side after it leads away from the wall: what is beside the bend goes on)
        if turn < 0.0 && b.back == 0.0 {
            return Ok(Meet::At(vec![ends, v]));
        }
        // the two lines, each set back: v + in_a·da + along·s lies db inside the next
        let s = (b.back - a.back * in_a.dot(in_b)) / along.dot(in_b);
        return Ok(Meet::At(vec![ends + along * s]));
    }
    // a curve: where it reaches the line
    let high = |p: Vec3| (p - v).dot(in_a);
    let (ta, tb) = b.edge.range();
    let at = |t: f64| b.edge.curve.point(ta + (tb - ta) * t);
    if (1..=8).map(|k| high(at(k as f64 / 64.0))).any(|h| h < -tol) {
        return Ok(Meet::At(vec![ends, v]));
    }
    Ok(match crosses(&b.edge, 0.0, |p| high(p) - a.back) {
        Some(t) => Meet::Within(t, at(t)),
        None => Meet::Gone,
    })
}

/// The sides of a loop set back, each by its own distance.
fn set_back(mut sides: Vec<Side>, n: Vec3, tol: f64) -> R<Vec<Side>> {
    if sides.iter().all(|s| s.back == 0.0) {
        return Ok(sides);
    }
    'again: loop {
        let len = sides.len();
        if len < 2 {
            return Err(ToSheetError::NoRoom);
        }
        // how each side meets the one after it: the points between them
        let mut joints: Vec<Vec<Vec3>> = Vec::with_capacity(len);
        let mut begins: Vec<Option<(f64, Vec3)>> = vec![None; len];
        let mut finishes: Vec<Option<(f64, Vec3)>> = vec![None; len];
        for i in 0..len {
            let j = (i + 1) % len;
            let (a, b) = (&sides[i], &sides[j]);
            if a.back == 0.0 && b.back == 0.0 {
                joints.push(vec![a.edge.end]);
                continue;
            }
            // (seen from the side set back; from the later one the loop is walked the other way)
            let ahead = a.back > 0.0;
            let how = if ahead {
                meet(a, b, n, tol)?
            } else {
                meet(&b.turned(), &a.turned(), n * -1.0, tol)?
            };
            match how {
                Meet::At(mut p) => {
                    if !ahead {
                        p.reverse();
                    }
                    joints.push(p);
                }
                Meet::Within(t, p) if ahead => {
                    begins[j] = Some((t, p));
                    joints.push(vec![p]);
                }
                Meet::Within(t, p) => {
                    finishes[i] = Some((1.0 - t, p));
                    joints.push(vec![p]);
                }
                Meet::Gone => {
                    let gone = if ahead { j } else { i };
                    if sides[gone].bend.is_some() || len < 3 {
                        return Err(ToSheetError::NoRoom);
                    }
                    close(&mut sides, gone);
                    continue 'again;
                }
            }
        }
        // a side that would run backwards is eaten up by those beside it
        for i in 0..len {
            let (from, to) = (*joints[(i + len - 1) % len].last().unwrap(), joints[i][0]);
            let s = &sides[i];
            let backwards = if s.is_line() {
                (to - from).dot(s.ways().0) < tol
            } else {
                begins[i].map_or(0.0, |b| b.0) >= finishes[i].map_or(1.0, |f| f.0)
            };
            if backwards {
                if s.bend.is_some() || len < 3 {
                    return Err(ToSheetError::NoRoom);
                }
                close(&mut sides, i);
                continue 'again;
            }
        }
        let mut out = Vec::new();
        for i in 0..len {
            let (from, to) = (*joints[(i + len - 1) % len].last().unwrap(), joints[i][0]);
            let s = &sides[i];
            let edge = if s.is_line() {
                line(from, to)
            } else {
                let (ta, tb) = s.edge.range();
                let at = |t: f64| ta + (tb - ta) * t;
                let (a, b) = (
                    begins[i].map_or(0.0, |b| b.0),
                    finishes[i].map_or(1.0, |f| f.0),
                );
                Edge::spanning(s.edge.curve.clone(), from, to, at(a), at(b))
            };
            out.push(Side { edge, ..s.clone() });
            for p in joints[i].windows(2) {
                out.push(Side {
                    edge: line(p[0], p[1]),
                    back: 0.0,
                    bend: None,
                });
            }
        }
        return Ok(out);
    }
}

/// Side `i` taken out of a loop: when both beside it are straight and one is not set back, that
/// one is drawn on to where the other begins, so that they meet again.
fn close(sides: &mut Vec<Side>, i: usize) {
    let len = sides.len();
    let (before, after) = ((i + len - 1) % len, (i + 1) % len);
    let (p, q) = (sides[before].edge.end, sides[after].edge.start);
    let cross = {
        let (a, b) = (&sides[before], &sides[after]);
        (a.is_line() && b.is_line()).then(|| {
            let (u, w) = (a.ways().1, b.ways().0);
            // p + u·s on the line through q along w
            let across = unit(w - u * u.dot(w));
            let far = across.dot(q - p) / across.dot(w);
            (q - w * far, u.cross(w).length() > 1e-9)
        })
    };
    let at = match cross {
        Some((x, true)) => x,
        _ => q,
    };
    let from = sides[before].edge.start;
    if sides[before].is_line() {
        sides[before].edge = line(from, at);
    }
    if sides[after].is_line() {
        let end = sides[after].edge.end;
        sides[after].edge = line(at, end);
    }
    sides.remove(i);
}

/// The side `at` (a bend) of a loop cut off where the bend ends, at `p`, with a cut `relief`
/// wide into what goes on beside it.
fn end_bend(sides: &mut Vec<Side>, at: usize, p: Vec3, n: Vec3, how: &ToSheet, tol: f64) -> R<()> {
    sides.rotate_left(at);
    let first = sides[0].clone();
    let u = first.ways().1;
    let v = n.cross(u);
    let rest = (first.edge.end - p).dot(u);
    let next = sides[1 % sides.len()].ways().0;
    let beside = rest <= tol && next.dot(v) < -1e-6;
    let further = rest > tol;
    if further {
        sides[0].edge = line(first.edge.start, p);
        sides.insert(
            1,
            Side {
                edge: line(p, first.edge.end),
                back: 0.0,
                bend: None,
            },
        );
    }
    // (past the end of the line the wall may still turn out beside the bend)
    let out = further && {
        let after = sides[2 % sides.len()].ways().0;
        sides[2 % sides.len()].bend.is_none() && after.dot(v) < -1e-6
    };
    let w = match (how.relief > 0.0, beside || out) {
        (true, _) if beside || further => how.relief,
        (false, true) => how.gap,
        _ => 0.0,
    };
    if w <= tol {
        if beside || out {
            return Err(ToSheetError::NeedsRelief);
        }
        sides.rotate_right(at);
        return Ok(());
    }
    // the wall's side is followed until it leaves the cut
    let (across, deep) = (
        move |q: Vec3| (q - p).dot(u) - w,
        move |q: Vec3| (q - p).dot(v) - w,
    );
    let back = move |q: Vec3| -(q - p).dot(u) - tol;
    let (mut k, corner) = (1, |a: f64, b: f64| p + u * a + v * b);
    loop {
        let s = sides.get(k).ok_or(ToSheetError::NoRoom)?;
        let hit = [
            crosses(&s.edge, 0.0, across).map(|t| (t, 0)),
            crosses(&s.edge, 0.0, deep).map(|t| (t, 1)),
            crosses(&s.edge, 0.0, back).map(|t| (t, 2)),
        ];
        let hit = hit.into_iter().flatten().min_by(|a, b| a.0.total_cmp(&b.0));
        let Some((t, way)) = hit else {
            if s.bend.is_some() {
                return Err(ToSheetError::NoRoom);
            }
            k += 1;
            continue;
        };
        let (ta, tb) = s.edge.range();
        let q = s.edge.curve.point(ta + (tb - ta) * t);
        if way == 2 && (q - p).dot(v) < -tol {
            return Err(ToSheetError::NoRoom);
        }
        let mut path = vec![p];
        match way {
            0 => path.extend([corner(0.0, w), corner(w, w)]),
            1 => path.push(corner(0.0, w)),
            _ => {}
        }
        path.push(q);
        let mut cut: Vec<Side> = (path.windows(2))
            .filter(|l| (l[1] - l[0]).length() > tol)
            .map(|l| Side {
                edge: line(l[0], l[1]),
                back: 0.0,
                bend: None,
            })
            .collect();
        let left = Side {
            edge: from_on(&s.edge, t, q),
            ..s.clone()
        };
        if s.bend.is_some() && t > 1e-9 {
            return Err(ToSheetError::NoRoom);
        }
        if (left.edge.end - q).length() > tol {
            cut.push(left);
        }
        sides.splice(1..=k, cut);
        break;
    }
    let len = sides.len();
    sides.rotate_right(at.min(len));
    Ok(())
}

/// Where bend `b` lies in the loops of a wall.
fn find(w: &Wall, b: usize) -> Option<At> {
    w.loops.iter().enumerate().find_map(|(i, l)| {
        let on = l.iter().position(|s| s.bend == Some(b))?;
        Some(At { wall: i, on })
    })
}

/// Makes a sheet of `part`: its flat face `first` is the first wall, and the walls the others
/// reached from it over the edges `bends` (numbers among the part's edges).
pub fn to_sheet(part: &Part, first: usize, bends: &[usize], how: &ToSheet) -> R<Part> {
    let given = [how.thickness, how.radius, how.gap, how.relief];
    if given.iter().any(|v| !v.is_finite() || *v < 0.0) || how.thickness <= 0.0 || how.radius <= 0.0
    {
        return Err(ToSheetError::Values);
    }
    let (lo, hi) = part.bounds().ok_or(ToSheetError::NotFlat)?;
    let tol = 1e-9 * (hi - lo).length().max(1.0);
    let sides = Sides::new(part);
    let flat = |i: usize| part.faces.get(i).and_then(normal);
    flat(first).ok_or(ToSheetError::NotFlat)?;
    if let Some(e) = bends
        .iter()
        .find(|e| **e >= sides.edges.len() || sides.angle(part, **e).is_none())
    {
        return Err(ToSheetError::NoFold(*e));
    }
    // the walls, from the first over the bends
    let mut left: Vec<usize> = bends.to_vec();
    left.sort_unstable();
    left.dedup();
    let mut faces = vec![first];
    let mut tree: Vec<(usize, [usize; 2])> = Vec::new();
    let mut next = 0;
    while next < faces.len() {
        let here = faces[next];
        let mut i = 0;
        while i < left.len() {
            let Some(to) = sides.over(left[i], here) else {
                i += 1;
                continue;
            };
            if faces.contains(&to) {
                return Err(ToSheetError::Ring);
            }
            tree.push((left.remove(i), [next, faces.len()]));
            faces.push(to);
        }
        next += 1;
    }
    if !left.is_empty() {
        return Err(ToSheetError::Apart(left.len()));
    }
    // how far a wall is set back at an edge to another wall, and on which side the bend's axis is
    let t = how.thickness;
    let material = if how.outside { 1.0 } else { -1.0 };
    let opens = |edge: usize, face: usize| -> f64 {
        // against the normals when the faces stand out along the edge, with them in a corner
        let e = &sides.edges[edge];
        let (_, forward) = walked(part, face, e);
        let along = (e.end - e.start) * if forward { 1.0 } else { -1.0 };
        let (n, m) = (flat(face).unwrap(), {
            let to = sides.over(edge, face).unwrap();
            flat(to).unwrap()
        });
        if n.cross(m).dot(along) > 0.0 {
            -1.0
        } else {
            1.0
        }
    };
    let mut made: Vec<Bend> = Vec::new();
    for (edge, walls) in &tree {
        let face = faces[walls[0]];
        let e = &sides.edges[*edge];
        let (_, forward) = walked(part, face, e);
        let (a, b) = if forward {
            (e.start, e.end)
        } else {
            (e.end, e.start)
        };
        made.push(Bend {
            o: a,
            dir: unit(b - a),
            length: (b - a).length(),
            turn: sides.angle(part, *edge).unwrap(),
            towards: opens(*edge, face),
            walls: *walls,
            from: 0.0,
            to: 0.0,
        });
    }
    // the radius of the bend on the side of the solid's faces
    let radius = |b: &Bend| how.radius + if b.towards == material { t } else { 0.0 };
    let mut walls: Vec<Wall> = Vec::new();
    for (i, &face) in faces.iter().enumerate() {
        let n = flat(face).ok_or(ToSheetError::NotFlat)?;
        let mut loops = Vec::new();
        for l in &part.faces[face].loops {
            let mut round = Vec::new();
            for c in &l.coedges {
                let number = sides.number[&Arc::as_ptr(&c.edge)];
                let bend = (tree.iter()).position(|(e, w)| *e == number && w.contains(&i));
                let back = match (bend, sides.over(number, face)) {
                    (Some(b), _) => radius(&made[b]) * (0.5 * made[b].turn).tan(),
                    (None, Some(to)) if faces.contains(&to) => {
                        let turn = sides.angle(part, number).unwrap_or(0.0);
                        let half = 0.5 * (std::f64::consts::PI - turn);
                        // the slabs run into each other on the side the material is on
                        let meets = turn > 0.0 && opens(number, face) == material;
                        let slab = if meets { t / half.tan() } else { 0.0 };
                        slab + 0.5 * how.gap / half.sin()
                    }
                    _ => 0.0,
                };
                let mut edge = if c.forward {
                    (*c.edge).clone()
                } else {
                    reversed(&c.edge)
                };
                if matches!(edge.form(), Some(EdgeForm::Line)) {
                    edge = line(edge.start, edge.end);
                }
                round.push(Side { edge, back, bend });
            }
            let mut round = set_back(round, n, tol)?;
            if how.relief > 0.0 {
                corners(&mut round, how.relief, tol)?;
            }
            loops.push(round);
        }
        walls.push(Wall { n, loops });
    }
    // each bend as long as both its walls let it be
    for (i, b) in made.iter_mut().enumerate() {
        (b.from, b.to) = (0.0, b.length);
        for w in b.walls {
            let at = find(&walls[w], i).ok_or(ToSheetError::NoRoom)?;
            let e = &walls[w].loops[at.wall][at.on].edge;
            let s = [e.start, e.end].map(|p| (p - b.o).dot(b.dir));
            b.from = b.from.max(s[0].min(s[1]));
            b.to = b.to.min(s[0].max(s[1]));
        }
        if b.to - b.from < tol.max(1e-3 * t) {
            return Err(ToSheetError::NoRoom);
        }
        for w in b.walls {
            let wall = &mut walls[w];
            let n = wall.n;
            for (n, turn) in [(n, false), (n * -1.0, true)] {
                let at = find(wall, i).ok_or(ToSheetError::NoRoom)?;
                let l = &mut wall.loops[at.wall];
                let len = l.len();
                let mut on = at.on;
                if turn {
                    *l = l.iter().rev().map(Side::turned).collect();
                    on = len - 1 - on;
                }
                let e = &l[on].edge;
                let along = (e.end - e.start).dot(b.dir) > 0.0;
                let s = if along { b.to } else { b.from };
                let p = e.start + b.dir * (s - (e.start - b.o).dot(b.dir));
                end_bend(l, on, p, n, how, tol)?;
                if turn {
                    *l = l.iter().rev().map(Side::turned).collect();
                }
            }
        }
    }
    // the pieces, open where they touch each other
    let mut pieces: Vec<Part> = Vec::new();
    for w in &walls {
        pieces.push(slab(w, material * t).ok_or(ToSheetError::Broken)?);
    }
    for (i, b) in made.iter().enumerate() {
        let w = &walls[b.walls[0]];
        let at = find(w, i).ok_or(ToSheetError::Broken)?;
        let e = &w.loops[at.wall][at.on].edge;
        let deep = (e.start - b.o) - b.dir * (e.start - b.o).dot(b.dir);
        let near = b.o + deep + b.dir * b.from;
        let r = radius(b);
        let other = if b.towards == material {
            how.radius
        } else {
            how.radius + t
        };
        pieces.push(
            ring(
                near,
                w.n * b.towards,
                unit(deep),
                b.dir,
                b.to - b.from,
                b.turn,
                [r, other],
            )
            .ok_or(ToSheetError::Broken)?,
        );
    }
    let touch = |i: usize, j: usize| {
        let bend =
            |b: usize, w: usize| b >= walls.len() && made[b - walls.len()].walls.contains(&w);
        bend(i, j) || bend(j, i)
    };
    if collide(&pieces, &touch, 1e-6 * (hi - lo).length()) {
        return Err(ToSheetError::Collide);
    }
    let mut out = Part {
        name: part.name.clone(),
        faces: pieces.into_iter().flat_map(|p| p.faces).collect(),
        color: part.color,
        ..Default::default()
    };
    crate::sew::sew(&mut out.faces, (1e-7 * (hi - lo).length()).max(1e-4 * t));
    let sides = Sides::new(&out);
    if sides.of.iter().any(|f| f.len() != 2) {
        return Err(ToSheetError::Broken);
    }
    // it must be one blank
    let main = (0..out.faces.len()).find(|i| {
        let e = walls[0].loops[0][0].edge.start;
        normal(&out.faces[*i]).is_some_and(|n| n.dot(walls[0].n).abs() > 1.0 - 1e-9)
            && (out.faces[*i].loops.iter().flat_map(|l| &l.coedges))
                .any(|c| (c.edge.start - e).length().min((c.edge.end - e).length()) < 1e-6)
    });
    match unfold(&out, main.ok_or(ToSheetError::Broken)?, &BendRule::K(0.44)) {
        Ok(_) => Ok(out),
        // (the sheet is whole: only walls that lie along each other keep its outline open)
        Err(UnfoldError::Overlaps | UnfoldError::Broken) => Err(ToSheetError::Overlap),
        Err(UnfoldError::Closed) => Err(ToSheetError::Ring),
        Err(_) => Err(ToSheetError::Broken),
    }
}

/// Whether `face` is walked along `e`, and which way.
fn walked(part: &Part, face: usize, e: &Arc<Edge>) -> (bool, bool) {
    (part.faces[face].loops.iter().flat_map(|l| &l.coedges))
        .find(|c| Arc::ptr_eq(&c.edge, e))
        .map_or((false, true), |c| (true, c.forward))
}

/// The corners two bends meet at cut off square.
fn corners(sides: &mut Vec<Side>, w: f64, tol: f64) -> R<()> {
    let mut i = 0;
    while i < sides.len() {
        let j = (i + 1) % sides.len();
        let (a, b) = (&sides[i], &sides[j]);
        let meet = (a.edge.end - b.edge.start).length() < tol;
        if a.bend.is_none() || b.bend.is_none() || !meet || i == j {
            i += 1;
            continue;
        }
        let (u, v) = (a.ways().1, b.ways().0);
        let p = a.edge.end;
        let long = |s: &Side| (s.edge.end - s.edge.start).length();
        if long(a) <= w + tol || long(b) <= w + tol {
            return Err(ToSheetError::NoRoom);
        }
        let [x, y, z] = [p - u * w, p - u * w + v * w, p + v * w];
        let (from, to) = (a.edge.start, b.edge.end);
        sides[i].edge = line(from, x);
        sides[j].edge = line(z, to);
        let free = |a: Vec3, b: Vec3| Side {
            edge: line(a, b),
            back: 0.0,
            bend: None,
        };
        sides.insert(i + 1, free(x, y));
        sides.insert(i + 2, free(y, z));
        i += 3;
    }
    Ok(())
}

/// A direction across `n`.
fn across(n: Vec3) -> Vec3 {
    let least = match n.x.abs() < 0.6 {
        true => Vec3::new(1.0, 0.0, 0.0),
        false => Vec3::new(0.0, 1.0, 0.0),
    };
    unit(least - n * least.dot(n))
}

/// A wall as a plate, without its sides at the bends.
pub(crate) fn slab(w: &Wall, t: f64) -> Option<Part> {
    let face = Face {
        surface: Surface::Plane(Frame::new(
            w.loops.first()?.first()?.edge.start,
            w.n,
            across(w.n),
        )),
        same_sense: true,
        loops: (w.loops.iter())
            .map(|l| Loop {
                coedges: l
                    .iter()
                    .map(|s| CoEdge {
                        edge: Arc::new(s.edge.clone()),
                        forward: true,
                    })
                    .collect(),
            })
            .collect(),
    };
    let plate = prism(
        &Part {
            faces: vec![face],
            ..Default::default()
        },
        0,
        t,
    )?;
    Some(without(
        plate,
        w.loops.iter().flatten().map(|s| s.bend.is_some()),
    ))
}

/// A prism without the walls of `gone` (told of them in the order of the outline).
fn without(mut p: Part, gone: impl Iterator<Item = bool>) -> Part {
    let mut keep = [true, true].into_iter().chain(gone.map(|g| !g));
    p.faces.retain(|_| keep.next().unwrap_or(true));
    p
}

/// A bend as a piece of a ring, without the ends that touch the walls: from the point `near` of
/// the first wall on, `long` along `dir`, the axis lying towards `up` and the wall towards
/// `back`; `r` is the radius on the side of `near` and that on the other.
pub(crate) fn ring(
    near: Vec3,
    up: Vec3,
    back: Vec3,
    dir: Vec3,
    long: f64,
    turn: f64,
    r: [f64; 2],
) -> Option<Part> {
    let c = near + up * r[0];
    let x = up * -1.0;
    let z = unit(x.cross(back * -1.0));
    // (the axis may run against the edge: then the piece begins at its other end)
    let c = if z.dot(dir) > 0.0 { c } else { c + dir * long };
    let frame = Frame::new(c, z, x);
    let at = |r: f64, a: f64| frame.at(r * a.cos(), r * a.sin(), 0.0);
    let arc = |r: f64, a: f64, b: f64| {
        let circle = Curve::Circle { frame, radius: r };
        Edge::spanning(circle, at(r, a), at(r, b), a, b)
    };
    let (big, small) = (r[0].max(r[1]), r[0].min(r[1]));
    let edges = [
        arc(big, 0.0, turn),
        line(at(big, turn), at(small, turn)),
        arc(small, turn, 0.0),
        line(at(small, 0.0), at(big, 0.0)),
    ];
    let face = Face {
        surface: Surface::Plane(frame),
        same_sense: true,
        loops: vec![Loop {
            coedges: edges
                .into_iter()
                .map(|e| CoEdge {
                    edge: Arc::new(e),
                    forward: true,
                })
                .collect(),
        }],
    };
    let ring = prism(
        &Part {
            faces: vec![face],
            ..Default::default()
        },
        0,
        long,
    )?;
    Some(without(ring, [false, true, false, true].into_iter()))
}

/// Whether an edge of one piece goes through a face of another it is not joined to.
pub(crate) fn collide(pieces: &[Part], touch: &dyn Fn(usize, usize) -> bool, tol: f64) -> bool {
    let boxes: Vec<_> = pieces.iter().map(Part::bounds).collect();
    let apart = |i: usize, j: usize| match (&boxes[i], &boxes[j]) {
        (Some((a, b)), Some((c, d))) => {
            let far = |a: f64, b: f64, c: f64, d: f64| b <= c + tol || d <= a + tol;
            far(a.x, b.x, c.x, d.x) || far(a.y, b.y, c.y, d.y) || far(a.z, b.z, c.z, d.z)
        }
        _ => true,
    };
    let mut meshes: Vec<Option<nurbix_mesh::TriMesh>> = vec![None; pieces.len()];
    for i in 0..pieces.len() {
        for j in 0..pieces.len() {
            if i == j || touch(i, j) || apart(i, j) {
                continue;
            }
            let mesh = meshes[j].get_or_insert_with(|| {
                let params = crate::TessParams::for_part(&pieces[j]);
                crate::tessellate_part(&pieces[j], &params).0
            });
            let through = |a: Vec3, b: Vec3| {
                mesh.triangles.iter().any(|t| {
                    let [p, q, r] = t.map(|v| mesh.vertices[v as usize]);
                    let n = (q - p).cross(r - p);
                    let n = unit(n);
                    let (da, db) = ((a - p).dot(n), (b - p).dot(n));
                    if da * db >= 0.0 || da.abs() < tol || db.abs() < tol {
                        return false;
                    }
                    let x = a + (b - a) * (da / (da - db));
                    let inside = |a: Vec3, b: Vec3| (b - a).cross(x - a).dot(n);
                    inside(p, q) >= 0.0 && inside(q, r) >= 0.0 && inside(r, p) >= 0.0
                })
            };
            let hit = pieces[i].edges().iter().any(|e| {
                let line = e.polyline(0.05 * (e.end - e.start).length().max(1e-3));
                line.windows(2).any(|s| through(s[0], s[1]))
            });
            if hit {
                return true;
            }
        }
    }
    false
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::primitives::box_part;
    use crate::profile::{extrude, Loop2, Profile, Seg2};

    fn measured(p: &Part) -> (f64, bool) {
        let (mut m, rep) = crate::tessellate_part(p, &crate::TessParams::for_part(p));
        assert_eq!(rep.failed_faces, 0, "{:?}", rep.failures);
        m.weld(1e-6);
        (m.signed_volume(), m.is_watertight())
    }

    fn refused(made: R<Part>) -> ToSheetError {
        made.map(|_| ()).unwrap_err()
    }

    /// The face looking along `n`.
    fn looking(p: &Part, n: [f64; 3]) -> usize {
        let n = Vec3::new(n[0], n[1], n[2]);
        (0..p.faces.len())
            .find(|i| normal(&p.faces[*i]).is_some_and(|m| m.dot(n) > 1.0 - 1e-9))
            .unwrap()
    }

    /// The edge between two faces.
    fn between(p: &Part, a: usize, b: usize) -> usize {
        let s = Sides::new(p);
        (0..s.edges.len())
            .find(|e| s.of[*e].contains(&a) && s.of[*e].contains(&b))
            .unwrap()
    }

    /// A box becomes a tray: its bottom and four walls, the top left open. The volume is that of
    /// the plates and quarter rings it is made of.
    #[test]
    fn a_box_becomes_a_tray() {
        let part = box_part(100.0, 60.0, 30.0);
        let bottom = looking(&part, [0.0, 0.0, -1.0]);
        let four = folds(&part, bottom, &[]);
        assert_eq!(four.len(), 4);
        assert!(four.iter().all(|f| (f.angle - 90.0).abs() < 1e-9));
        let bends: Vec<usize> = four.iter().map(|f| f.edge).collect();
        assert_eq!(suggested(&part, bottom, &ToSheet::default()), bends);
        // (with all four chosen the walls lead on to the top alone, by three edges each less the
        // two between them)
        assert_eq!(folds(&part, bottom, &bends).len(), 4 + 4);
        let how = ToSheet::default();
        let tray = to_sheet(&part, bottom, &bends, &how).unwrap();
        let (t, r) = (how.thickness, how.radius);
        let (v, closed) = measured(&tray);
        assert!(closed);
        let back = r + t;
        let side = t + 0.5 * how.gap / std::f64::consts::FRAC_1_SQRT_2;
        let ring = 0.25 * std::f64::consts::PI * (back * back - r * r);
        let plates = (100.0 - 2.0 * back) * (60.0 - 2.0 * back)
            + 2.0 * (30.0 - back) * (100.0 - 2.0 * side + 60.0 - 2.0 * side);
        let want = plates * t + ring * 2.0 * (100.0 + 60.0 - 4.0 * back);
        assert!((v - want).abs() < 2e-3 * want, "{v} {want}");
        // it stays within the box, and fills it
        let (lo, hi) = tray.bounds().unwrap();
        assert!(
            (lo - Vec3::ZERO).length() < 1e-9 || lo.x.abs() < 1e-9,
            "{lo:?}"
        );
        assert!((hi - lo - Vec3::new(100.0, 60.0, 30.0)).length() < 1e-9);
        // round the box: as much larger
        let how = ToSheet {
            outside: true,
            ..how
        };
        let tray = to_sheet(&part, bottom, &bends, &how).unwrap();
        let (lo, hi) = tray.bounds().unwrap();
        assert!((hi - lo - Vec3::new(103.0, 63.0, 31.5)).length() < 1e-9);
        // with reliefs the corners of the bottom are gone
        let how = ToSheet {
            relief: 3.0,
            ..ToSheet::default()
        };
        let cut = to_sheet(&part, bottom, &bends, &how).unwrap();
        let (w, closed) = measured(&cut);
        assert!(closed && w < v - 4.0 * 9.0 * t, "{w} {v}");
    }

    /// Bends in a chain, and what cannot be bent.
    #[test]
    fn what_is_chosen_must_be_one_blank() {
        let part = box_part(100.0, 60.0, 30.0);
        let [bottom, top, front, right] = [
            [0.0, 0.0, -1.0],
            [0.0, 0.0, 1.0],
            [0.0, -1.0, 0.0],
            [1.0, 0.0, 0.0],
        ]
        .map(|n| looking(&part, n));
        let how = ToSheet::default();
        let edge = |a, b| between(&part, a, b);
        // a channel: bottom, front, top
        let chain = [edge(bottom, front), edge(front, top)];
        let c = to_sheet(&part, bottom, &chain, &how).unwrap();
        assert!(measured(&c).1);
        let ring = [chain[0], edge(front, right), edge(right, bottom)];
        assert_eq!(
            refused(to_sheet(&part, bottom, &ring, &how)),
            ToSheetError::Ring
        );
        assert_eq!(
            refused(to_sheet(&part, bottom, &[edge(top, right)], &how)),
            ToSheetError::Apart(1)
        );
        let thick = ToSheet {
            radius: 40.0,
            ..how
        };
        assert_eq!(
            refused(to_sheet(&part, bottom, &chain, &thick)),
            ToSheetError::NoRoom
        );
    }

    /// A step's outline drawn out: bends the two ways, a hole in a wall that stays, and a wall
    /// only partly as wide as the one it stands on, which wants a relief.
    #[test]
    fn a_step_with_a_hole_and_a_narrow_wall() {
        let o = [
            [0.0, 0.0],
            [60.0, 0.0],
            [60.0, 40.0],
            [30.0, 40.0],
            [30.0, 20.0],
            [0.0, 20.0],
        ];
        let outer = Loop2 {
            segs: (0..6)
                .map(|i| Seg2::Line {
                    a: o[i],
                    b: o[(i + 1) % 6],
                })
                .collect(),
        };
        let profile = Profile {
            outer,
            holes: Vec::new(),
        };
        let plane = Frame::new(
            Vec3::ZERO,
            Vec3::new(0.0, -1.0, 0.0),
            Vec3::new(1.0, 0.0, 0.0),
        );
        let step = extrude(&profile, &plane, 50.0).unwrap();
        let drill = crate::primitives::cylinder_part(4.0, 100.0)
            .transformed(&crate::Xform::translation(Vec3::new(15.0, -25.0, -10.0)));
        let part = crate::boolean(&step, &drill, nurbix_mesh::csg::BoolOp::Subtract).unwrap();
        let ups: Vec<usize> = (0..part.faces.len())
            .filter(|i| normal(&part.faces[*i]).is_some_and(|n| n.z > 0.999))
            .collect();
        let riser = looking(&part, [-1.0, 0.0, 0.0]);
        let low = *ups
            .iter()
            .find(|i| part.faces[**i].loops.len() == 2)
            .unwrap();
        let high = *ups.iter().find(|i| **i != low).unwrap();
        let riser = (0..part.faces.len())
            .filter(|i| normal(&part.faces[*i]).is_some_and(|n| n.x < -0.999))
            .find(|i| {
                let s = Sides::new(&part);
                s.of.iter().any(|f| f.contains(i) && f.contains(&low))
                    && s.of.iter().any(|f| f.contains(i) && f.contains(&high))
            })
            .unwrap_or(riser);
        let bends = [between(&part, low, riser), between(&part, riser, high)];
        let how = ToSheet::default();
        let z = to_sheet(&part, low, &bends, &how).unwrap();
        let (v, closed) = measured(&z);
        assert!(closed);
        let (t, r) = (how.thickness, how.radius);
        let ring = 0.25 * std::f64::consts::PI * ((r + t) * (r + t) - r * r);
        let want = ((30.0 - r) + (20.0 - r - (r + t)) + (30.0 - r - t)) * t * 50.0
            - std::f64::consts::PI * 16.0 * t
            + 2.0 * ring * 50.0;
        assert!((v - want).abs() < 2e-3 * want, "{v} {want}");
        let main = crate::unfold::main_face(&z).unwrap();
        let flat = unfold(&z, main, &BendRule::K(0.44)).unwrap();
        assert_eq!((flat.bends.len(), flat.loops.len()), (2, 2));
        let ways: Vec<bool> = flat.bends.iter().map(|b| b.angle > 0.0).collect();
        assert_ne!(ways[0], ways[1]);
    }

    /// A block on a plate: the plate is wider than the block's side that is bent up from it, so
    /// the bend is cut free at both its ends.
    #[test]
    fn a_narrow_wall_is_cut_free_beside_its_bend() {
        let plate = box_part(100.0, 60.0, 10.0);
        let block = box_part(40.0, 30.0, 40.0)
            .transformed(&crate::Xform::translation(Vec3::new(30.0, 0.0, 10.0)));
        let part = crate::boolean(&plate, &block, nurbix_mesh::csg::BoolOp::Union).unwrap();
        let sides = Sides::new(&part);
        let top = (0..part.faces.len())
            .find(|i| {
                normal(&part.faces[*i]).is_some_and(|n| n.z > 0.999)
                    && part.faces[*i].loops.iter().flat_map(|l| &l.coedges).count() == 8
            })
            .unwrap();
        // the back of the block, standing up from the middle of the plate's top
        let fold = folds(&part, top, &[])
            .into_iter()
            .find(|f| {
                let e = &sides.edges[f.edge];
                (e.start.y - 30.0).abs() < 1e-9 && (e.end.y - 30.0).abs() < 1e-9
            })
            .unwrap();
        let how = ToSheet::default();
        let made = to_sheet(&part, top, &[fold.edge], &how).unwrap();
        assert!(measured(&made).1);
        let bare = ToSheet { gap: 0.0, ..how };
        assert_eq!(
            refused(to_sheet(&part, top, &[fold.edge], &bare)),
            ToSheetError::NeedsRelief
        );
        let relief = ToSheet {
            relief: 2.0,
            ..bare
        };
        let cut = to_sheet(&part, top, &[fold.edge], &relief).unwrap();
        let (a, b) = (measured(&made), measured(&cut));
        assert!(
            b.1 && b.0 < a.0 - 2.0 * 2.0 * 2.0 * how.thickness,
            "{a:?} {b:?}"
        );
    }
}
