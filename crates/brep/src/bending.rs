//! What is bent on a sheet once it is there, wherever it came from: a wall bent along a line
//! across it, a step of two bends (a jog), and a new wall on one of its edges.
//!
//! The strip a bend takes of the flat sheet is cut out, what lies beyond is turned about the
//! axis of the bend, and an exact piece of a ring is sewn in between the two faces of the cut.

use crate::bend_rule::{BendRule, RuleError};
use crate::boolean::boolean;
use crate::geom::{Frame, Surface};
use crate::sew::{components, sew};
use crate::to_sheet::{collide, line, ring, slab, Side, Wall};
use crate::topo::{CoEdge, Edge, Face, Loop, Part};
use crate::unfold::{main_face, thickness_at, unfold, UnfoldError};
use crate::xform::Xform;
use crate::EdgeForm;
use nurbix_mesh::csg::BoolOp;
use nurbix_nurbs::Vec3;
use std::sync::Arc;

/// Where the line picked lies in its bend.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Lies {
    #[default]
    Middle,
    /// The bend begins there, seen from the side that stays.
    Start,
    End,
}

/// A wall bent along a line across it.
#[derive(Clone, Debug, PartialEq)]
pub struct Bent {
    /// How far the line lies from the edge it is measured from, into the wall.
    pub away: f64,
    /// In degrees; above 0 towards the side the wall is seen from.
    pub angle: f64,
    /// The inside radius.
    pub radius: f64,
    pub lies: Lies,
    /// The other side of the line is turned: what holds the edge stays.
    pub other: bool,
    /// A second bend back the other way, so that the wall goes on this far beside itself.
    pub jog: Option<f64>,
    pub rule: BendRule,
}

impl Default for Bent {
    fn default() -> Self {
        Bent {
            away: 20.0,
            angle: 90.0,
            radius: 2.0,
            lies: Lies::default(),
            other: false,
            jog: None,
            rule: BendRule::default(),
        }
    }
}

/// A new wall on an edge of a sheet.
#[derive(Clone, Debug, PartialEq)]
pub struct EdgeWall {
    /// In degrees; above 0 towards the side the wall is seen from.
    pub angle: f64,
    pub radius: f64,
    /// Its flat length beyond the bend.
    pub length: f64,
    /// How far it stays away from the two ends of the edge.
    pub inset: [f64; 2],
    /// The sheet keeps its size: the bend is cut out of the wall, not added to it.
    pub within: bool,
    /// The width of the cuts beside the bend, where the wall goes on there.
    pub relief: f64,
}

impl Default for EdgeWall {
    fn default() -> Self {
        EdgeWall {
            angle: 90.0,
            radius: 2.0,
            length: 20.0,
            inset: [0.0; 2],
            within: false,
            relief: 1.0,
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub enum BendError {
    /// The edge is not a straight one of a flat wall that has another side.
    NoWall,
    Values,
    /// The line does not cross the wall.
    Beside,
    /// The two sides of the line hold together elsewhere.
    Joined,
    /// Something lies in the strip the bend takes: a hole, another bend, the end of the wall.
    InTheWay,
    /// A jog too small for its two bends.
    Jog(f64),
    /// The edge's own side is not a plain strip square to the wall.
    Side,
    /// Material lies beside the bend and no cut parts them.
    NeedsRelief,
    /// What is bent runs into the rest.
    Collide,
    /// The flat pattern would lie on itself.
    Overlap,
    Rule(RuleError),
    Broken,
}

impl std::fmt::Display for BendError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Self::NoWall => "pick a straight edge of a flat wall of the sheet",
            Self::Values => {
                "the radius and the length must be above 0, the angle between 1 and 180"
            }
            Self::Beside => "the line does not cross the wall",
            Self::Joined => {
                "the two sides of the line hold together elsewhere: cut them apart first"
            }
            Self::InTheWay => {
                "a hole, another bend or the wall's end lies in the strip the bend takes"
            }
            Self::Jog(least) => {
                return write!(
                    f,
                    "with this radius and angle the step must be at least {least:.3}"
                )
            }
            Self::Side => "the edge's side is not a plain strip square to the wall",
            Self::NeedsRelief => "material lies beside the bend: give a relief",
            Self::Collide => "what is bent would run into the rest of the sheet",
            Self::Overlap => "the walls would lie on each other in the flat pattern",
            Self::Rule(e) => return e.fmt(f),
            Self::Broken => "the bend could not be put together",
        })
    }
}

impl std::error::Error for BendError {}

impl From<RuleError> for BendError {
    fn from(e: RuleError) -> Self {
        BendError::Rule(e)
    }
}

type R<T> = Result<T, BendError>;

fn unit(v: Vec3) -> Vec3 {
    v * (1.0 / v.length().max(1e-300))
}

/// A line on a wall: along `u` from `o`, `v` away from what stays, `n` out of the sheet.
#[derive(Clone, Copy, Debug)]
struct On {
    o: Vec3,
    u: Vec3,
    v: Vec3,
    n: Vec3,
    /// How thick the sheet is.
    t: f64,
    /// How far the wall reaches along the line.
    lo: f64,
    hi: f64,
    /// And away from it, both ways.
    back: f64,
    ahead: f64,
}

impl On {
    fn at(&self, u: f64, v: f64, h: f64) -> Vec3 {
        self.o + self.u * u + self.v * v + self.n * h
    }

    fn local(&self, p: Vec3) -> [f64; 3] {
        let d = p - self.o;
        [d.dot(self.u), d.dot(self.v), d.dot(self.n)]
    }
}

/// The flat wall an edge belongs to (the larger of the two when both are), and the edge on it.
fn wall_at(part: &Part, edge: usize) -> R<(usize, On)> {
    let edges = part.edges();
    let e = edges.get(edge).ok_or(BendError::NoWall)?;
    if !matches!(e.form(), Some(EdgeForm::Line)) {
        return Err(BendError::NoWall);
    }
    let mut best: Option<(f64, usize, On)> = None;
    for (i, f) in part.faces.iter().enumerate() {
        let Some(c) = (f.loops.iter().flat_map(|l| &l.coedges)).find(|c| Arc::ptr_eq(&c.edge, e))
        else {
            continue;
        };
        let Some((s, turned)) = f.surface.plain() else {
            continue;
        };
        let Surface::Plane(p) = &*s else { continue };
        let n = unit(p.z) * if f.same_sense != turned { 1.0 } else { -1.0 };
        let Some(t) = thickness_at(part, i) else {
            continue;
        };
        let u = unit(e.end - e.start) * if c.forward { 1.0 } else { -1.0 };
        let o = if c.forward { e.start } else { e.end };
        let mut on = On {
            o,
            u,
            v: u.cross(n),
            n,
            t,
            lo: f64::MAX,
            hi: f64::MIN,
            back: f64::MAX,
            ahead: f64::MIN,
        };
        for l in &f.loops {
            for p in l.polyline(1e-2 * t) {
                let [a, b, _] = on.local(p);
                (on.lo, on.hi) = (on.lo.min(a), on.hi.max(a));
                (on.back, on.ahead) = (on.back.min(b), on.ahead.max(b));
            }
        }
        // (a sheet is wider than it is thick: the face across it is no wall of it)
        let wide = (on.hi - on.lo).min(on.ahead - on.back) / t;
        if best.as_ref().is_none_or(|b| wide > b.0) {
            best = Some((wide, i, on));
        }
    }
    best.filter(|b| b.0 > 1.0)
        .map(|b| (b.1, b.2))
        .ok_or(BendError::NoWall)
}

/// How thick the sheet is at the wall `edge` is picked on, and how far that wall reaches from it.
pub fn wall_reach(part: &Part, edge: usize) -> Option<(f64, f64)> {
    let (_, on) = wall_at(part, edge).ok()?;
    Some((on.t, -on.back))
}

/// A block over `u`, `v` and `h` of the wall's own axes.
fn block(on: &On, u: [f64; 2], v: [f64; 2], h: [f64; 2]) -> Part {
    let size = [u[1] - u[0], v[1] - v[0], h[1] - h[0]];
    // (u, v, n are right-handed when v = n × u, left-handed as they are here: the block is laid
    // along v, u, n)
    let frame = Frame::new(on.at(u[0], v[0], h[0]), on.n, on.v);
    let right = frame.y.dot(on.u) > 0.0;
    let o = if right {
        frame.o
    } else {
        on.at(u[1], v[0], h[0])
    };
    let frame = Frame { o, ..frame };
    crate::primitives::box_part(size[1], size[0], size[2])
        .transformed(&Xform::from_frames(&Frame::world(), &frame))
}

/// A face across the sheet at `v`: which it is, and from where to where it runs along the line;
/// only those that are plain strips from one side of the sheet to the other.
fn strips(faces: &[Face], on: &On, v: f64, out: f64, tol: f64) -> Vec<(usize, [f64; 2])> {
    let mut found = Vec::new();
    'faces: for (i, f) in faces.iter().enumerate() {
        let Some((s, turned)) = f.surface.plain() else {
            continue;
        };
        let Surface::Plane(p) = &*s else { continue };
        let n = unit(p.z) * if f.same_sense != turned { 1.0 } else { -1.0 };
        if n.dot(on.v) * out < 1.0 - 1e-9 || f.loops.len() != 1 {
            continue;
        }
        let (mut a, mut b, mut area) = (f64::MAX, f64::MIN, 0.0);
        for c in &f.loops[0].coedges {
            if !matches!(c.edge.form(), Some(EdgeForm::Line)) {
                continue 'faces;
            }
            let (p, q) = (on.local(c.edge.start), on.local(c.edge.end));
            let (p, q) = if c.forward { (p, q) } else { (q, p) };
            if (p[1] - v).abs() > tol || p[2] > tol || p[2] < -on.t - tol {
                continue 'faces;
            }
            (a, b) = (a.min(p[0]), b.max(p[0]));
            area += 0.5 * (p[0] * q[2] - q[0] * p[2]);
        }
        if (area.abs() - (b - a) * on.t).abs() <= tol * (b - a + on.t) {
            found.push((i, [a, b]));
        }
    }
    found.sort_by(|x, y| x.1[0].total_cmp(&y.1[0]));
    found
}

/// The turn of what lies beyond a bend that begins at `v`: `angle` in radians, above 0 towards
/// `n`.
fn turned(on: &On, v: f64, angle: f64, r: f64) -> Xform {
    let c = if angle > 0.0 {
        on.at(0.0, v, r)
    } else {
        on.at(0.0, v, -on.t - r)
    };
    Xform::translation(c * -1.0)
        .then(&Xform::rotation_about(on.v.cross(on.n), angle))
        .then(&Xform::translation(c))
}

/// The piece of a ring of a bend that begins at `v` over the stretch `along` of the line.
fn piece(on: &On, v: f64, along: [f64; 2], angle: f64, r: f64) -> R<Part> {
    let (h, up) = if angle > 0.0 {
        (0.0, on.n)
    } else {
        (-on.t, on.n * -1.0)
    };
    let near = on.at(along[0], v, h);
    let long = along[1] - along[0];
    ring(
        near,
        up,
        on.v * -1.0,
        on.u,
        long,
        angle.abs(),
        [r, r + on.t],
    )
    .ok_or(BendError::Broken)
}

/// How many edges of a part are not shared by two faces.
fn open(faces: &[Face]) -> usize {
    let mut uses = std::collections::HashMap::new();
    for c in faces.iter().flat_map(|f| &f.loops).flat_map(|l| &l.coedges) {
        *uses.entry(Arc::as_ptr(&c.edge)).or_insert(0usize) += 1;
    }
    uses.values().filter(|n| **n != 2).count()
}

fn bodies(e: crate::BoolError) -> BendError {
    match e {
        crate::BoolError::EmptyResult => BendError::Beside,
        _ => BendError::Broken,
    }
}

/// The faces put together to one part like `part`; refused unless it is whole.
fn whole(part: &Part, faces: Vec<Face>) -> R<Part> {
    let before = open(&part.faces);
    let mut out = Part {
        name: part.name.clone(),
        faces,
        color: part.color,
        ..Default::default()
    };
    sew(&mut out.faces, tolerance(part));
    if open(&out.faces) > before {
        return Err(BendError::Broken);
    }
    // it must still be one blank
    let flat = |p: &Part| main_face(p).map(|f| unfold(p, f, &BendRule::K(0.44)));
    match flat(&out) {
        Some(Err(UnfoldError::Overlaps)) if !matches!(flat(part), Some(Err(_))) => {
            Err(BendError::Overlap)
        }
        _ => Ok(out),
    }
}

fn tolerance(part: &Part) -> f64 {
    1e-7 * part.bounds().map_or(1.0, |(a, b)| (b - a).length())
}

/// The strip from `s` on as wide as the bend takes, bent; everything beyond it turned.
fn bend_strip(part: &Part, on: &On, s: f64, wide: f64, angle: f64, r: f64) -> R<Part> {
    let tol = tolerance(part);
    let (t, more) = (on.t, 0.01 * on.t);
    if s < on.back + tol || s + wide > on.ahead - tol {
        return Err(BendError::InTheWay);
    }
    let cut = block(
        on,
        [on.lo - more, on.hi + more],
        [s, s + wide],
        [-t - more, more],
    );
    // nothing but the plain sheet may lie in it
    let taken = boolean(part, &cut, BoolOp::Intersect).map_err(bodies)?;
    let square = |f: &Face| {
        let plain = f.surface.plain().is_some_and(|(s, _)| match &*s {
            Surface::Plane(p) => {
                let z = unit(p.z);
                [on.u, on.v, on.n]
                    .iter()
                    .any(|a| a.dot(z).abs() > 1.0 - 1e-9)
            }
            _ => false,
        });
        plain && f.loops.len() == 1
    };
    let ends = [s, s + wide].map(|v| {
        let out = if v == s { -1.0 } else { 1.0 };
        strips(&taken.faces, on, v, out, tol)
    });
    let alike = |a: &[(usize, [f64; 2])], b: &[(usize, [f64; 2])]| {
        a.len() == b.len()
            && a.iter().zip(b).all(|(a, b)| {
                (a.1[0] - b.1[0]).abs() < 10.0 * tol && (a.1[1] - b.1[1]).abs() < 10.0 * tol
            })
    };
    let lumps = ends[0].len();
    let deep = taken.faces.iter().filter(|f| square(f)).count();
    if lumps == 0 || deep != taken.faces.len() || deep != 6 * lumps || !alike(&ends[0], &ends[1]) {
        return Err(BendError::InTheWay);
    }
    let mut rest = boolean(part, &cut, BoolOp::Subtract).map_err(bodies)?;
    sew(&mut rest.faces, tol);
    let open = |v: f64, out: f64| -> Option<Vec<(usize, Vec<Face>)>> {
        (ends[0].iter())
            .map(|(_, along)| opening(&rest.faces, on, v, out, *along, tol))
            .collect()
    };
    let (Some(near), Some(far)) = (open(s, 1.0), open(s + wide, -1.0)) else {
        return Err(BendError::InTheWay);
    };
    let of = |list: &[(usize, Vec<Face>)], g: &[usize]| list.iter().any(|(f, _)| g.contains(f));
    let turn = Xform::translation(on.v * -wide).then(&turned(on, s, angle, r));
    let mut pieces = Vec::new();
    for g in components(&rest.faces) {
        let (stays, goes) = (of(&near, &g), of(&far, &g));
        if stays && goes {
            return Err(BendError::Joined);
        }
        let cut = |f: &usize| near.iter().chain(&far).find(|x| x.0 == *f);
        let faces = (g.iter())
            .flat_map(|f| match cut(f) {
                Some((_, left)) => left.clone(),
                None => vec![rest.faces[*f].clone()],
            })
            .collect();
        let p = Part {
            faces,
            ..Default::default()
        };
        pieces.push(if goes { p.transformed(&turn) } else { p });
    }
    for (_, along) in &ends[0] {
        pieces.push(piece(on, s, *along, angle, r)?);
    }
    if collide(&pieces, &|_, _| false, 10.0 * tol) {
        return Err(BendError::Collide);
    }
    whole(part, pieces.into_iter().flat_map(|p| p.faces).collect())
}

/// Bends the wall of `part` the edge `edge` lies on (a number among the part's edges) along a
/// line beside that edge.
pub fn bend(part: &Part, edge: usize, how: &Bent) -> R<Part> {
    let (_, mut on) = wall_at(part, edge)?;
    let angle = how.angle.to_radians();
    let good = how.angle.abs() >= 1.0 && how.angle.abs() <= 180.0 && how.away.is_finite();
    if !good || how.radius <= 0.0 || !how.radius.is_finite() {
        return Err(BendError::Values);
    }
    on.o = on.o - on.v * how.away;
    (on.back, on.ahead) = (on.back + how.away, on.ahead + how.away);
    if how.other {
        // seen from the other side of the line, along it the other way
        (on.u, on.v) = (on.u * -1.0, on.v * -1.0);
        (on.lo, on.hi) = (-on.hi, -on.lo);
        (on.back, on.ahead) = (-on.ahead, -on.back);
    }
    let takes = how.rule.allowance(how.angle.abs(), how.radius, on.t)?;
    let s = match how.lies {
        Lies::Middle => -0.5 * takes,
        Lies::Start => 0.0,
        Lies::End => -takes,
    };
    let Some(step) = how.jog else {
        return bend_strip(part, &on, s, takes, angle, how.radius);
    };
    // the two rounds of a step rise by (2r + t)(1 − cos a) together, the flat between by the rest
    let (sin, cos) = angle.abs().sin_cos();
    let rounds = (2.0 * how.radius + on.t) * (1.0 - cos);
    if sin < 1e-3 {
        return Err(BendError::Values);
    }
    let flat = (step - rounds) / sin;
    if !flat.is_finite() || flat < 1e-6 {
        return Err(BendError::Jog(rounds));
    }
    let far = bend_strip(part, &on, s + takes + flat, takes, -angle, how.radius)?;
    // (the wall ends at the second bend now)
    on.ahead = s + takes + flat;
    bend_strip(&far, &on, s, takes, angle, how.radius)
}

/// The flat face `f` across the sheet at `v` without the strip `along` (from one side of the sheet
/// to the other): what is left of it on both sides of that. None when the strip is no part of it.
fn less_strip(f: &Face, on: &On, v: f64, along: [f64; 2], tol: f64) -> Option<Vec<Face>> {
    let (s, _) = f.surface.plain()?;
    let Surface::Plane(p) = &*s else { return None };
    if unit(p.z).dot(on.v).abs() < 1.0 - 1e-9 || f.loops.len() != 1 {
        return None;
    }
    // the outline, parted where the strip's corners lie on it
    let near = |a: Vec3, b: Vec3| (a - b).length() < 10.0 * tol;
    let corners = [0, 1, 2, 3].map(|k| on.at(along[k % 2], v, if k < 2 { 0.0 } else { -on.t }));
    let mut round: Vec<Edge> = Vec::new();
    for c in &f.loops[0].coedges {
        let e = match c.forward {
            true => (*c.edge).clone(),
            false => crate::wire::reversed(&c.edge),
        };
        if (on.local(e.start)[1] - v).abs() > 10.0 * tol {
            return None;
        }
        if !matches!(e.form(), Some(EdgeForm::Line)) {
            round.push(e);
            continue;
        }
        let (d, long) = (unit(e.end - e.start), (e.end - e.start).length());
        let mut cuts: Vec<(f64, Vec3)> = (corners.iter())
            .map(|q| ((*q - e.start).dot(d), *q))
            .filter(|(x, q)| near(e.start + d * *x, *q))
            .filter(|(x, _)| *x > 10.0 * tol && *x < long - 10.0 * tol)
            .collect();
        cuts.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut from = e.start;
        for (_, q) in cuts {
            round.push(line(from, q));
            from = q;
        }
        round.push(line(from, e.end));
    }
    // its sides along the two faces of the sheet go
    let level = |p: Vec3, h: f64| (on.local(p)[2] - h).abs() < 10.0 * tol;
    let within = |p: Vec3| {
        let a = on.local(p)[0];
        a > along[0] - 10.0 * tol && a < along[1] + 10.0 * tol
    };
    let lies = |e: &Edge, h: f64| {
        let ends = [e.start, e.end];
        matches!(e.curve, crate::Curve::Line { .. })
            && ends.iter().all(|p| level(*p, h) && within(*p))
    };
    let length = |h: f64| -> f64 {
        let on = round.iter().filter(|e| lies(e, h));
        on.map(|e| (e.end - e.start).length()).sum()
    };
    let wide = along[1] - along[0];
    if [0.0, -on.t]
        .iter()
        .any(|h| (length(*h) - wide).abs() > 100.0 * tol)
    {
        return None;
    }
    let goes: Vec<bool> = (round.iter())
        .map(|e| lies(e, 0.0) || lies(e, -on.t))
        .collect();
    let first = (0..round.len()).find(|i| goes[*i] && !goes[(*i + 1) % round.len()])?;
    let n = round.len();
    let mut chains: Vec<Vec<Edge>> = Vec::new();
    let mut open = false;
    for k in 1..=n {
        let i = (first + k) % n;
        match (goes[i], open) {
            (true, _) => open = false,
            (false, true) => chains.last_mut()?.push(round[i].clone()),
            (false, false) => {
                chains.push(vec![round[i].clone()]);
                open = true;
            }
        }
    }
    let mut out = Vec::new();
    for mut c in chains {
        let (a, b) = (c.last()?.end, c.first()?.start);
        // (a side of the strip itself: nothing is left there)
        let straight = c.iter().all(|e| {
            let ends = [on.local(e.start)[0], on.local(e.end)[0]];
            ends.iter().all(|x| (x - on.local(a)[0]).abs() < 10.0 * tol)
        });
        if straight {
            continue;
        }
        c.push(line(a, b));
        out.push(Face {
            loops: vec![Loop {
                coedges: (c.into_iter())
                    .map(|e| CoEdge {
                        edge: Arc::new(e),
                        forward: true,
                    })
                    .collect(),
            }],
            ..f.clone()
        });
    }
    Some(out)
}

/// The strip `along` across the sheet at `v` opened: which face held it, one looking along `v`
/// (`out` above 0) or against it, and what is left of that.
fn opening(
    faces: &[Face],
    on: &On,
    v: f64,
    out: f64,
    along: [f64; 2],
    tol: f64,
) -> Option<(usize, Vec<Face>)> {
    faces.iter().enumerate().find_map(|(i, f)| {
        let (s, turned) = f.surface.plain()?;
        let Surface::Plane(p) = &*s else { return None };
        let n = unit(p.z) * if f.same_sense != turned { 1.0 } else { -1.0 };
        let right = n.dot(on.v) * out > 1.0 - 1e-9 && (p.o - on.at(0.0, v, 0.0)).dot(n).abs() < tol;
        let left = right.then(|| less_strip(f, on, v, along, tol))??;
        Some((i, left))
    })
}

/// The strip across the sheet at `v` that holds `along` opened there: its face is taken away, and
/// what is left of it beside `along` put back.
pub(crate) fn opened(
    faces: &mut Vec<Face>,
    v: f64,
    along: [f64; 2],
    at: &Across,
    tol: f64,
) -> bool {
    let Some((i, left)) = opening(faces, &at.0, v, 1.0, along, tol) else {
        return false;
    };
    faces.remove(i);
    faces.extend(left);
    true
}

/// An edge of a sheet as [`crate::tabs`] and the walls on edges use it.
pub(crate) struct Across(On);

impl Across {
    /// The edge `edge` of a wall whose side is a plain strip square to it, and where that begins
    /// and ends along the edge.
    pub(crate) fn of(part: &Part, edge: usize) -> R<(Across, [f64; 2])> {
        let (_, on) = wall_at(part, edge)?;
        let tol = tolerance(part);
        let e = part.edges()[edge].clone();
        let long = (e.end - e.start).length();
        // (its side may go on beyond it, in one with the end of a bend beside it)
        let side = [0.0, long];
        opening(&part.faces, &on, 0.0, 1.0, side, tol).ok_or(BendError::Side)?;
        Ok((Across(on), side))
    }
}

/// A plate from `v` on along the wall, `corners` its outline in the wall's axes from the first
/// corner at `v` round to the last one there (the side between the two is open); turned by `x`.
pub(crate) fn plate(at: &Across, corners: &[[f64; 2]], x: &Xform) -> Option<Part> {
    let on = &at.0;
    let p: Vec<Vec3> = (corners.iter())
        .map(|c| x.point(on.at(c[0], c[1], 0.0)))
        .collect();
    let n = p.len();
    let sides = (0..n)
        .map(|i| Side {
            edge: line(p[i], p[(i + 1) % n]),
            back: 0.0,
            bend: (i + 1 == n).then_some(0),
        })
        .collect();
    slab(
        &Wall {
            n: x.dir(on.n),
            loops: vec![sides],
        },
        -on.t,
    )
}

/// Puts a wall on each of the edges `edges` of the sheet `part`, one after the other.
pub fn edge_walls(part: &Part, edges: &[usize], how: &EdgeWall) -> R<Part> {
    let all = part.edges();
    let picked: Option<Vec<Arc<Edge>>> = edges.iter().map(|e| all.get(*e).cloned()).collect();
    let picked = picked.filter(|p| !p.is_empty()).ok_or(BendError::NoWall)?;
    let near = |a: Vec3, b: Vec3| (a - b).length() < 10.0 * tolerance(part);
    let mut out = part.clone();
    for (i, e) in picked.iter().enumerate() {
        // what is left of the edge: the longest one along it
        let d = unit(e.end - e.start);
        let off = |p: Vec3| {
            let q = p - e.start;
            (q - d * q.dot(d)).length()
        };
        let shared = |x: &Edge| {
            let [a, b] = [x.start, x.end].map(|p| (p - e.start).dot(d));
            let long = (e.end - e.start).length();
            a.max(b).min(long) - a.min(b).max(0.0)
        };
        let tol = tolerance(part);
        let here = (out.edges().iter().enumerate())
            .filter(|(_, x)| matches!(x.form(), Some(EdgeForm::Line)))
            .filter(|(_, x)| off(x.start) < 10.0 * tol && off(x.end) < 10.0 * tol)
            .filter(|(_, x)| shared(x) > 10.0 * tol)
            .max_by(|a, b| shared(a.1).total_cmp(&shared(b.1)))
            .map(|(k, _)| k)
            .ok_or(BendError::NoWall)?;
        // the ends it shares with an edge that is still to come: there both bends are cut back
        let later = |p: Vec3| {
            let mut rest = picked[i + 1..].iter();
            rest.find(|x| near(x.start, p) || near(x.end, p)).map(|x| {
                if near(x.start, p) {
                    x.end - p
                } else {
                    x.start - p
                }
            })
        };
        out = one_wall(&out, here, how, &later)?;
    }
    whole(part, out.faces)
}

/// Puts a wall on the edge `edge`; `later` tells, for a corner, which way the edge goes on from
/// it that gets one after this.
fn one_wall(
    part: &Part,
    edge: usize,
    how: &EdgeWall,
    later: &dyn Fn(Vec3) -> Option<Vec3>,
) -> R<Part> {
    let all = [
        how.radius,
        how.length,
        how.inset[0],
        how.inset[1],
        how.relief,
    ];
    let turn = how.angle.abs();
    if !(1.0..=180.0).contains(&turn)
        || all.iter().any(|v| !v.is_finite() || *v < 0.0)
        || how.radius <= 0.0
        || how.length <= 0.0
    {
        return Err(BendError::Values);
    }
    let tol = tolerance(part);
    let (at, side) = Across::of(part, edge)?;
    let on = at.0;
    let (t, r) = (on.t, how.radius);
    let angle = how.angle.to_radians();
    let back = match how.within {
        true => (r + t) * (0.5 * angle.abs().min(std::f64::consts::FRAC_PI_2)).tan(),
        false => 0.0,
    };
    // a corner with another bend: both begin where the lines they begin at cross
    let corner = |k: usize| -> Option<f64> {
        let on_way = later(on.at(side[k], 0.0, 0.0))?;
        let along = on.u * if k == 0 { 1.0 } else { -1.0 };
        let half = 0.5
            * unit(on_way)
                .cross(along)
                .length()
                .atan2(unit(on_way).dot(along));
        (back > 0.0 && half > 1e-3).then(|| back / half.tan())
    };
    let corners = [corner(0), corner(1)];
    let inset = |k: usize| how.inset[k].max(corners[k].unwrap_or(0.0));
    let along = [side[0] + inset(0), side[1] - inset(1)];
    if along[1] - along[0] < 1e-3 * t {
        return Err(BendError::Values);
    }
    let (mut faces, s) = if how.within {
        let s = -back;
        let more = 0.01 * t;
        let h = [-t - more, more];
        let mut cuts = vec![block(&on, along, [s, more], h)];
        let w = how.relief;
        for (k, corner) in corners.iter().enumerate() {
            if inset(k) <= tol {
                continue;
            }
            // (at a corner the whole square goes, which is no deeper than the bend)
            let (w, deep) = match corner {
                Some(c) if how.inset[k] <= c + tol => (*c, s),
                _ if w <= tol => return Err(BendError::NeedsRelief),
                _ => (w.min(inset(k)), s - w),
            };
            let u = match k {
                0 => [along[0] - w, along[0]],
                _ => [along[1], along[1] + w],
            };
            cuts.push(block(&on, u, [deep, more], h));
        }
        let mut cut = part.clone();
        for c in &cuts {
            cut = boolean(&cut, c, BoolOp::Subtract).map_err(bodies)?;
        }
        // (what is left of a slanting end would stand beside the bend)
        let beside = |p: Vec3| {
            let [a, b, c] = on.local(p);
            let near = a > along[0] - 10.0 * tol && a < along[1] + 10.0 * tol;
            near && b > s + 10.0 * tol && c < tol && c > -t - tol
        };
        if (cut.edges().iter()).any(|e| beside(e.start) || beside(e.end)) {
            return Err(BendError::NeedsRelief);
        }
        (cut.faces, s)
    } else {
        (part.faces.clone(), 0.0)
    };
    sew(&mut faces, tol);
    if !opened(&mut faces, s, along, &at, tol) {
        // (cut back, the wall has a hole or a notch there, or is narrower)
        return Err(BendError::InTheWay);
    }
    let x = turned(&on, s, angle, r);
    let corners = [
        [along[0], s],
        [along[0], s + how.length],
        [along[1], s + how.length],
        [along[1], s],
    ];
    // (walked with the wall on its left, seen along −n: v is to the right of u)
    let new = plate(&at, &corners, &x).ok_or(BendError::Broken)?;
    let pieces = [
        Part {
            faces,
            ..Default::default()
        },
        piece(&on, s, along, angle, r)?,
        new,
    ];
    if collide(&pieces, &|_, _| false, 10.0 * tol) {
        return Err(BendError::Collide);
    }
    let mut faces: Vec<Face> = pieces.into_iter().flat_map(|p| p.faces).collect();
    sew(&mut faces, tol);
    Ok(Part {
        name: part.name.clone(),
        faces,
        color: part.color,
        ..Default::default()
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::primitives::{box_part, cylinder_part};
    use std::f64::consts::PI;

    fn measured(p: &Part) -> (f64, bool) {
        let (mut m, rep) = crate::tessellate_part(p, &crate::TessParams::for_part(p));
        assert_eq!(rep.failed_faces, 0, "{:?}", rep.failures);
        m.weld(1e-6);
        (m.signed_volume(), m.is_watertight())
    }

    /// The edge whose ends both fit.
    fn edge(p: &Part, on: impl Fn(Vec3) -> bool) -> usize {
        (p.edges().iter())
            .position(|e| on(e.start) && on(e.end))
            .unwrap()
    }

    /// The top edge of a plate at its right end.
    fn right(p: &Part) -> usize {
        edge(p, |q| q.x > 100.0 - 1e-6 && q.z > 1.5 - 1e-6)
    }

    fn near(a: f64, b: f64) -> bool {
        (a - b).abs() < 2e-3 * b.abs()
    }

    /// A flat plate bent up and down along a line: as long flat again, and as high as it should
    /// be.
    #[test]
    fn a_plate_is_bent_along_a_line() {
        let plate = box_part(100.0, 40.0, 1.5);
        let e = right(&plate);
        assert_eq!(wall_reach(&plate, e), Some((1.5, 100.0)));
        let how = Bent::default();
        let up = bend(&plate, e, &how).unwrap();
        let (v, closed) = measured(&up);
        let takes = how.rule.allowance(90.0, 2.0, 1.5).unwrap();
        let ring = 0.25 * PI * (3.5f64.powi(2) - 4.0) * 40.0;
        assert!(
            closed && near(v, (100.0 - takes) * 40.0 * 1.5 + ring),
            "{v}"
        );
        let (lo, hi) = up.bounds().unwrap();
        // what stays keeps its place; the wall stands 20 less half the bend beyond it
        assert!(lo.length() < 1e-9, "{lo:?}");
        assert!((hi.z - (3.5 + 20.0 - 0.5 * takes)).abs() < 1e-9, "{hi:?}");
        assert!((hi.x - (80.0 - 0.5 * takes + 3.5)).abs() < 1e-9, "{hi:?}");
        let flat = unfold(&up, main_face(&up).unwrap(), &how.rule).unwrap();
        let (a, b) = flat.bounds();
        assert!((b[0] - a[0] - 100.0).abs() < 1e-6 && (b[1] - a[1] - 40.0).abs() < 1e-6);
        // down, and the other side turned
        let down = Bent {
            angle: -30.0,
            other: true,
            ..how.clone()
        };
        let down = bend(&plate, e, &down).unwrap();
        let (lo, hi) = down.bounds().unwrap();
        assert!(measured(&down).1);
        assert!((hi.x - 100.0).abs() < 1e-9 && lo.z < -30.0, "{lo:?} {hi:?}");
        // the line past the wall's end
        let far = Bent { away: 100.0, ..how };
        assert_eq!(bend(&plate, e, &far).unwrap_err(), BendError::InTheWay);
    }

    /// A step: the wall goes on beside itself, as far off as asked.
    #[test]
    fn a_jog_lies_beside_itself() {
        let plate = box_part(100.0, 40.0, 1.5);
        let e = right(&plate);
        for angle in [90.0, 45.0, -60.0] {
            let how = Bent {
                angle,
                away: 50.0,
                jog: Some(8.0),
                ..Bent::default()
            };
            let made = bend(&plate, e, &how).unwrap();
            let (lo, hi) = made.bounds().unwrap();
            assert!(measured(&made).1);
            assert!((hi.z - lo.z - 9.5).abs() < 1e-9, "{angle}: {lo:?} {hi:?}");
            let flat = unfold(&made, main_face(&made).unwrap(), &how.rule).unwrap();
            let (a, b) = flat.bounds();
            assert_eq!(flat.bends.len(), 2);
            assert!((b[0] - a[0] - 100.0).abs() < 1e-6, "{a:?} {b:?}");
        }
        let small = Bent {
            jog: Some(3.0),
            away: 50.0,
            ..Bent::default()
        };
        let least = bend(&plate, e, &small).unwrap_err();
        assert!(matches!(least, BendError::Jog(l) if (l - 5.5).abs() < 1e-9));
    }

    /// A hole well away goes along; one in the strip is refused, and so is a line whose sides
    /// hold together round a window.
    #[test]
    fn what_lies_in_the_strip_is_refused() {
        let hole = |x: f64, y: f64, r: f64| {
            cylinder_part(r, 10.0).transformed(&Xform::translation(Vec3::new(x, y, -5.0)))
        };
        let plate = box_part(100.0, 40.0, 1.5);
        let cut = |p: &Part, h: Part| boolean(p, &h, BoolOp::Subtract).unwrap();
        let away = cut(&plate, hole(92.0, 20.0, 3.0));
        let made = bend(&away, right(&away), &Bent::default()).unwrap();
        assert!(measured(&made).1);
        // a hole across the line, its middle past the strip
        let across = cut(&plate, hole(80.0, 20.0, 1.0));
        assert_eq!(
            bend(&across, right(&across), &Bent::default()).unwrap_err(),
            BendError::InTheWay
        );
        // a slit along the line leaves two bends of one line
        let slit = box_part(20.0, 20.0, 10.0)
            .transformed(&Xform::translation(Vec3::new(70.0, 10.0, -5.0)));
        let two = cut(&plate, slit);
        let made = bend(&two, right(&two), &Bent::default()).unwrap();
        assert!(measured(&made).1);
        let flat = unfold(&made, main_face(&made).unwrap(), &BendRule::K(0.44)).unwrap();
        assert_eq!((flat.bends.len(), flat.bends[0].lines.len()), (1, 2));
    }

    /// Walls on the edges of a plate: outside it, within its size, narrower than the edge, folded
    /// over, and one upon another.
    #[test]
    fn walls_stand_on_edges() {
        let plate = box_part(100.0, 40.0, 1.5);
        let e = right(&plate);
        let how = EdgeWall::default();
        let ring = 0.25 * PI * (3.5f64.powi(2) - 4.0);
        let out = edge_walls(&plate, &[e], &how).unwrap();
        let (v, closed) = measured(&out);
        assert!(closed && near(v, 40.0 * (150.0 + ring + 30.0)), "{v}");
        let (lo, hi) = out.bounds().unwrap();
        assert!((hi.x - 103.5).abs() < 1e-9 && (hi.z - 23.5).abs() < 1e-9 && lo.length() < 1e-9);
        // the sheet as long as it was
        let within = EdgeWall {
            within: true,
            inset: [5.0, 0.0],
            ..how.clone()
        };
        let made = edge_walls(&plate, &[e], &within).unwrap();
        let (v, closed) = measured(&made);
        let want = 40.0 * 150.0 - 35.0 * 3.5 * 1.5 - 1.0 * 4.5 * 1.5 + 35.0 * (ring + 30.0);
        assert!(closed && near(v, want), "{v} {want}");
        assert!((made.bounds().unwrap().1.x - 100.0).abs() < 1e-9);
        let bare = EdgeWall {
            relief: 0.0,
            ..within
        };
        assert_eq!(
            edge_walls(&plate, &[e], &bare).unwrap_err(),
            BendError::NeedsRelief
        );
        // down, narrower, then a hem on it
        let down = EdgeWall {
            angle: -90.0,
            inset: [10.0, 5.0],
            ..how.clone()
        };
        let down = edge_walls(&plate, &[e], &down).unwrap();
        assert!(measured(&down).1);
        let low = down.bounds().unwrap().0.z;
        assert!((low + 22.0).abs() < 1e-9, "{low}");
        let tip = edge(&down, |q| q.z < low + 1e-6 && q.x > 103.5 - 1e-6);
        let hem = EdgeWall {
            angle: 180.0,
            radius: 0.5,
            length: 8.0,
            ..how
        };
        let hemmed = edge_walls(&down, &[tip], &hem).unwrap();
        assert!(measured(&hemmed).1);
        let flat = unfold(&hemmed, main_face(&hemmed).unwrap(), &BendRule::K(0.44)).unwrap();
        assert_eq!(flat.bends.len(), 2);
        // all four edges at once, the tray no larger than the plate
        let four: Vec<usize> = (0..plate.edges().len())
            .filter(|i| {
                let e = &plate.edges()[*i];
                e.start.z > 1.5 - 1e-9 && e.end.z > 1.5 - 1e-9
            })
            .collect();
        assert_eq!(four.len(), 4);
        for within in [false, true] {
            let how = EdgeWall {
                within,
                ..EdgeWall::default()
            };
            let tray = edge_walls(&plate, &four, &how).unwrap();
            let (v, closed) = measured(&tray);
            let (lo, hi) = tray.bounds().unwrap();
            let more = if within { 0.0 } else { 7.0 };
            assert!(
                (hi.x - lo.x - 100.0 - more).abs() < 1e-9 && closed,
                "{lo:?} {hi:?}"
            );
            let (x, y) = (93.0 + more, 33.0 + more);
            let want = x * y * 1.5 + 2.0 * (x + y) * (ring + 30.0);
            assert!(near(v, want), "{v} {want}");
        }
    }
}
