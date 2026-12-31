//! The flat pattern of any solid that is bent sheet: whoever made it, a sheet metal body with
//! holes cut since or a part read from a file.
//!
//! One side of the sheet is walked from the face picked, over the edges where it runs on
//! smoothly: flat pieces, and between them bends (cylinders, cones, any surface of straight lines
//! that can be laid flat: [`crate::developable`]). Every face walked must have
//! its fellow on the other side, one thickness behind it. The faces are then laid into the plane
//! of the first one after another: a flat piece is moved, a bend rolled out about the layer that
//! keeps its length ([`BendRule`]). What bounds the faces and does not lie between two of them is
//! the outline. What stands out of the sheet (a dimple, a louver) and what does not go through it
//! is not cut but marked.

use crate::bend_rule::{BendRule, RuleError};
use crate::developable::{Developable, Laid};
use crate::geom::{unwrap_near, Curve, Frame, Surface};
use crate::prism::prism;
use crate::recognize::form::EdgeForm;
use crate::topo::{CoEdge, Edge, Face, Loop, Part};
use crate::xform::Xform;
use nurbix_nurbs::Vec3;
use std::collections::{HashMap, HashSet, VecDeque};
use std::f64::consts::TAU;
use std::sync::Arc;

#[derive(Clone, Debug, PartialEq)]
pub enum UnfoldError {
    /// The face picked is no flat piece or bend of a sheet: nothing lies behind it.
    NotSheet,
    /// The sheet is not of one thickness everywhere.
    Uneven,
    /// A flat piece or a bend runs on smoothly into something else: an edge that is rounded, so
    /// that there is no telling where the sheet is cut, or no sheet at all.
    Rounded,
    /// The sheet closes on itself (a tube, a box with its corners joined): it must be slit.
    Closed,
    /// Laid flat, one piece of it lies on another.
    Overlaps,
    Rule(RuleError),
    /// Its outline does not close.
    Broken,
}

impl std::fmt::Display for UnfoldError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            UnfoldError::NotSheet => f.write_str("the body is not a bent sheet"),
            UnfoldError::Uneven => f.write_str("the sheet is not of one thickness"),
            UnfoldError::Rounded => {
                f.write_str("the sheet runs on smoothly into a face that is no bend of it (edges must not be rounded)")
            }
            UnfoldError::Closed => f.write_str(
                "the sheet closes on itself; it wants a slit before it can be laid flat",
            ),
            UnfoldError::Overlaps => f.write_str("laid flat, the sheet lies on itself"),
            UnfoldError::Rule(e) => e.fmt(f),
            UnfoldError::Broken => f.write_str("the outline of the flat sheet does not close"),
        }
    }
}

impl From<RuleError> for UnfoldError {
    fn from(e: RuleError) -> Self {
        UnfoldError::Rule(e)
    }
}

/// A bend in the flat sheet.
#[derive(Clone, Debug)]
pub struct FlatBend {
    /// The middle of the bend, in as many stretches as what is cut out leaves.
    pub lines: Vec<[Vec3; 2]>,
    /// In degrees; positive towards the side looked at.
    pub angle: f64,
    /// The inside radius (halfway along, of a bend that is a cone).
    pub radius: f64,
    /// The flat length it takes across.
    pub allowance: f64,
}

/// A bent sheet laid flat in the plane of the face it was unfolded from, which stays where it is.
#[derive(Clone, Debug)]
pub struct Unfolded {
    /// Its plane: z looks away from the sheet, x runs along its longest straight edge.
    pub frame: Frame,
    /// The outline, then what is cut out of it.
    pub loops: Vec<Loop>,
    pub bends: Vec<FlatBend>,
    /// Outlines of what stands out of the sheet or does not go through it.
    pub marks: Vec<Loop>,
    pub thickness: f64,
    /// The share of the body's volume that is not the sheet's: what stands on it is left out.
    pub left_out: f64,
}

fn unit(v: Vec3) -> Vec3 {
    v * (1.0 / v.length().max(1e-300))
}

/// What a face of a sheet is.
#[derive(Clone)]
enum Form {
    Plane(Frame),
    Cylinder {
        frame: Frame,
        radius: f64,
    },
    /// Opening along z of its frame from the origin of that.
    Cone {
        frame: Frame,
        semi_angle: f64,
    },
    /// Any other surface of straight lines that can be laid flat.
    Rolled(Arc<Developable>),
}

/// How a face of the side walked is laid flat.
enum Place {
    /// A flat piece.
    Moved(Xform),
    /// A cylinder about the axis of `about`, rolled out with radius `rolls`: what lies at the
    /// angle `from` goes to `at`, the axis along `along`, the angle growing along `across`.
    Rolled {
        about: Frame,
        rolls: f64,
        from: (f64, f64),
        at: Vec3,
        along: Vec3,
        across: Vec3,
    },
    /// A cone opening along z of `about` from its origin, half its angle `half`: what lies at the
    /// angle `from` and the distance `s` from the tip goes `s + more` from `tip`, along `along`.
    Fanned {
        about: Frame,
        half: f64,
        more: f64,
        from: f64,
        tip: Vec3,
        along: Vec3,
        across: Vec3,
    },
    /// Any other bend: where it is laid in a plane of its own, and where that lies.
    Laid {
        laid: Laid,
        at: Vec3,
        x: Vec3,
        y: Vec3,
    },
}

/// The angle of `p` about the z axis of `f`.
fn angle(f: &Frame, p: Vec3) -> f64 {
    let l = f.local(p);
    l.y.atan2(l.x)
}

impl Place {
    /// Where the point `p` of the face goes; `u` near its angle.
    fn point(&self, p: Vec3, u: f64) -> Vec3 {
        match self {
            Place::Moved(x) => x.point(p),
            Place::Rolled {
                about,
                rolls,
                from,
                at,
                along,
                across,
            } => {
                let u = unwrap_near(angle(about, p), u, TAU);
                *at + *across * ((u - from.0) * rolls) + *along * (about.local(p).z - from.1)
            }
            Place::Fanned {
                about,
                half,
                more,
                from,
                tip,
                along,
                across,
            } => {
                let u = unwrap_near(angle(about, p), u, TAU);
                let turn = (u - from) * half.sin();
                let far = (p - about.o).length() + more;
                *tip + (*along * turn.cos() + *across * turn.sin()) * far
            }
            Place::Laid { laid, at, x, y } => {
                let q = laid.point(p, laid.of.at(p, Some(u)));
                *at + *x * q[0] + *y * q[1]
            }
        }
    }

    /// The motion that takes the face at its point `p` to the plane, the plane it touches there
    /// with it.
    fn motion(&self, p: Vec3, u: f64) -> Xform {
        let there = self.point(p, u);
        match self {
            Place::Moved(x) => *x,
            Place::Rolled {
                about,
                along,
                across,
                ..
            } => {
                let round = unit(about.z.cross(p - about.o));
                Xform::from_frames(
                    &Frame::new(p, about.z.cross(round), about.z),
                    &Frame::new(there, along.cross(*across), *along),
                )
            }
            Place::Fanned {
                about,
                half,
                from,
                along,
                across,
                ..
            } => {
                let u = unwrap_near(angle(about, p), u, TAU);
                let (s, c) = ((u - from) * half.sin()).sin_cos();
                let (out, round) = (unit(p - about.o), unit(about.z.cross(p - about.o)));
                let (flat, over) = (*along * c + *across * s, *across * c - *along * s);
                Xform::from_frames(
                    &Frame::new(p, out.cross(round), out),
                    &Frame::new(there, flat.cross(over), flat),
                )
            }
            Place::Laid { laid, x, y, .. } => {
                let line = laid.of.line(laid.of.at(p, Some(u)));
                let (s, c) = laid.line(line.u).1.sin_cos();
                let (flat, over) = (*x * c + *y * s, *y * c - *x * s);
                Xform::from_frames(
                    &Frame::new(p, line.normal, line.along),
                    &Frame::new(there, flat.cross(over), flat),
                )
            }
        }
    }
}

/// How many stretches of an edge its angle about a bend's axis is followed over.
const STEPS: usize = 24;

/// A face of the side walked.
struct Piece {
    face: usize,
    form: Form,
    /// Whether its normal looks out of the solid.
    out: bool,
    /// Of a bend: the angle about its axis along each edge of each loop, all on one turn (of
    /// one that has no axis the parameter of its line).
    turns: Vec<Vec<[f64; STEPS + 1]>>,
    /// Of a bend: how far it reaches along its axis (of a cone, along its lines from the tip; of
    /// one that is neither, in shares of its lines).
    along: (f64, f64),
    /// The loop that goes round it.
    outer: usize,
    place: Option<Place>,
}

/// An edge of a loop of a piece: piece, loop, place in it.
type At = (usize, usize, usize);

struct Walk<'a> {
    part: &'a Part,
    /// What each face is, and whether its normal looks out of the solid.
    forms: Vec<Option<(Form, bool)>>,
    thickness: f64,
    tol: f64,
    pieces: Vec<Piece>,
    /// The faces of the other side.
    behind: HashSet<usize>,
    /// The faces of what is formed out of flat pieces, on the side walked over.
    drawn: HashSet<usize>,
    /// The faces on each edge.
    on: HashMap<*const Edge, Vec<usize>>,
    /// The pieces on each edge.
    at: HashMap<*const Edge, Vec<At>>,
}

/// The flat piece or bend a face is, the axis of a cone taken so that it opens along it from its
/// tip; and whether the normal looks out of the solid.
fn plain(f: &Face) -> Option<(Form, bool)> {
    let Some((s, turned)) = f.surface.plain() else {
        let of = Arc::new(match &f.surface {
            Surface::Nurbs(n) => Developable::of(n.inner())?,
            _ => return None,
        });
        let (from, to) = of.domain();
        let line = of.line(0.5 * (from + to));
        let (u, v) = (f.surface).inverse((line.ends[0] + line.ends[1]) * 0.5, None);
        let out = (f.surface.normal(u, v).dot(line.normal) > 0.0) == f.same_sense;
        return Some((Form::Rolled(of), out));
    };
    let out = f.same_sense != turned;
    match &*s {
        Surface::Plane(frame) => Some((Form::Plane(*frame), out)),
        Surface::Cylinder { frame, radius } => {
            // (a frame may come with a tilted x: its own angle is measured here)
            let frame = Frame::new(frame.o, frame.z, frame.x);
            let radius = *radius;
            Some((Form::Cylinder { frame, radius }, out))
        }
        Surface::Cone {
            frame,
            radius,
            semi_angle,
        } => {
            let slope = semi_angle.tan();
            if slope.abs() < 1e-6 {
                return None;
            }
            let tip = frame.o - frame.z * (radius / slope);
            let z = frame.z * slope.signum();
            let form = Form::Cone {
                frame: Frame::new(tip, z, frame.x),
                semi_angle: semi_angle.abs(),
            };
            Some((form, out))
        }
        _ => None,
    }
}

/// The normal of a form at its point `p`, away from the axis of a bend.
fn normal_at(s: &Form, p: Vec3) -> Vec3 {
    match s {
        Form::Plane(f) => f.z,
        Form::Cylinder { frame, .. } => {
            let d = p - frame.o;
            unit(d - frame.z * d.dot(frame.z))
        }
        Form::Cone { frame, semi_angle } => {
            let d = p - frame.o;
            let away = unit(d - frame.z * d.dot(frame.z));
            away * semi_angle.cos() - frame.z * semi_angle.sin()
        }
        Form::Rolled(of) => of.foot(p).1.normal,
    }
}

/// The foot of `p` on a form.
fn foot(s: &Form, p: Vec3) -> Vec3 {
    let n = normal_at(s, p);
    let high = match s {
        Form::Cylinder { frame, radius } => {
            let d = p - frame.o;
            (d - frame.z * d.dot(frame.z)).length() - radius
        }
        Form::Plane(f) | Form::Cone { frame: f, .. } => (p - f.o).dot(n),
        Form::Rolled(of) => return of.foot(p).0,
    };
    p - n * high
}

/// How far `p` is off a form.
fn off(s: &Form, p: Vec3) -> f64 {
    (foot(s, p) - p).length()
}

impl<'a> Walk<'a> {
    /// The normal out of the solid of face `i` at its point `p`.
    fn outward(&self, i: usize, p: Vec3) -> Vec3 {
        let f = &self.part.faces[i];
        let n = match &self.forms[i] {
            Some((s, out)) => return normal_at(s, p) * if *out { 1.0 } else { -1.0 },
            None => {
                let (u, v) = f.surface.inverse(p, None);
                f.surface.normal(u, v)
            }
        };
        unit(n) * if f.same_sense { 1.0 } else { -1.0 }
    }

    /// Whether faces `a` and `b` run on smoothly in each other over `e`.
    fn smooth(&self, a: usize, b: usize, e: &Edge) -> bool {
        let (from, to) = e.range();
        [0.2, 0.5, 0.8].into_iter().all(|s| {
            let p = e.curve.point(from + (to - from) * s);
            self.outward(a, p).dot(self.outward(b, p)) > 0.9998
        })
    }

    /// The faces one thickness behind face `i` (its plain surface `s`), when it has any; empty
    /// for the outside of a bend with no inside radius.
    fn fellows(&self, i: usize, s: &Form, out: bool) -> Option<Vec<usize>> {
        let inward = |p: Vec3| normal_at(s, p) * if out { -1.0 } else { 1.0 };
        // three places that lie well apart on its outline
        let points: Vec<Vec3> = self.part.faces[i].loops[0]
            .coedges
            .iter()
            .flat_map(|c| {
                let (a, b) = c.edge.range();
                [0.0, 0.31, 0.63].map(|s| c.edge.curve.point(a + (b - a) * s))
            })
            .collect();
        let first = *points.first()?;
        let far = |from: &dyn Fn(Vec3) -> f64| {
            let mut best = first;
            for p in &points {
                if from(*p) > from(best) {
                    best = *p;
                }
            }
            best
        };
        let second = far(&|p| (p - first).length());
        let third = far(&|p| (p - first).cross(second - first).length());
        if let Form::Cylinder { radius, .. } = s {
            if out && (radius - self.thickness).abs() <= self.tol {
                return Some(Vec::new());
            }
            if out && *radius < self.thickness {
                return None;
            }
        }
        // (files of real parts have the two sides of a bend a little off each other)
        let near = self.tol.max(0.03 * self.thickness);
        let same: Vec<usize> = (self.forms.iter().enumerate())
            .filter(|(j, f)| {
                *j != i
                    && f.as_ref().is_some_and(|(g, side)| {
                        std::mem::discriminant(g) == std::mem::discriminant(s)
                            && [first, second, third].into_iter().all(|p| {
                                let q = p + inward(p) * self.thickness;
                                let n = normal_at(g, q) * if *side { 1.0 } else { -1.0 };
                                off(g, q) <= near && n.dot(inward(p)) > 0.999
                            })
                    })
            })
            .map(|(j, _)| j)
            .collect();
        (!same.is_empty()).then_some(same)
    }

    /// The faces of what is formed out of the flat face `i` within its inner loop `lp`: a bead, a
    /// louver, a bridge. What runs on smoothly from the loop is no wall bent up along one line,
    /// but is drawn round an arc, or comes back to the loop elsewhere.
    fn formed(&self, i: usize, lp: &Loop) -> HashSet<usize> {
        let on: Vec<(usize, &Edge)> = (lp.coedges.iter())
            .flat_map(|c| {
                self.on[&Arc::as_ptr(&c.edge)]
                    .iter()
                    .map(move |j| (*j, &*c.edge))
            })
            .filter(|(j, e)| *j != i && self.smooth(i, *j, e))
            .collect();
        let mut drawn = HashSet::new();
        for (first, _) in &on {
            if drawn.contains(first) {
                continue;
            }
            let mut lump = HashSet::from([*first]);
            let mut next = vec![*first];
            while let Some(j) = next.pop() {
                for c in self.part.faces[j].loops.iter().flat_map(|l| &l.coedges) {
                    for &k in &self.on[&Arc::as_ptr(&c.edge)] {
                        if k != i && !lump.contains(&k) && self.smooth(j, k, &c.edge) {
                            lump.insert(k);
                            next.push(k);
                        }
                    }
                }
            }
            // where it comes out of the face: all along one line, or not
            let mut line: Option<(Vec3, Vec3)> = None;
            let mut bent = true;
            for (_, e) in on.iter().filter(|(j, _)| lump.contains(j)) {
                let straight = matches!(e.form(), Some(EdgeForm::Line));
                let (a, b) = (e.start, e.end);
                let (o, d) = *line.get_or_insert((a, unit(b - a)));
                let far = |p: Vec3| (p - o).cross(d).length() > 1e2 * self.tol;
                bent &= straight && !far(a) && !far(b);
            }
            if !bent {
                drawn.extend(lump);
            }
        }
        drawn
    }

    /// Walks the side of the sheet `first` lies on.
    fn walk(&mut self, first: usize) -> Result<(), UnfoldError> {
        let mut seen = HashSet::from([first]);
        let mut next = VecDeque::from([first]);
        while let Some(i) = next.pop_front() {
            let f = &self.part.faces[i];
            let Some((form, out)) = self.forms[i].clone() else {
                continue;
            };
            let Some(fellows) = self.fellows(i, &form, out) else {
                if i == first {
                    return Err(UnfoldError::NotSheet);
                }
                continue;
            };
            self.behind.extend(fellows);
            let piece = Piece::of(i, f, form, out)?;
            for (l, lp) in f.loops.iter().enumerate() {
                let inner = l != piece.outer && matches!(piece.form, Form::Plane(_));
                if inner {
                    let drawn = self.formed(i, lp);
                    self.drawn.extend(drawn);
                }
                for (k, c) in lp.coedges.iter().enumerate() {
                    let key = Arc::as_ptr(&c.edge);
                    self.at
                        .entry(key)
                        .or_default()
                        .push((self.pieces.len(), l, k));
                    for &j in &self.on[&key] {
                        if !seen.contains(&j)
                            && !self.drawn.contains(&j)
                            && self.smooth(i, j, &c.edge)
                        {
                            seen.insert(j);
                            next.push_back(j);
                        }
                    }
                }
            }
            self.pieces.push(piece);
        }
        // (a face on both sides: the sheet runs back over its own edge)
        let both = |p: &Piece| self.behind.contains(&p.face);
        if self.pieces.iter().any(both) {
            return Err(UnfoldError::Rounded);
        }
        Ok(())
    }

    fn edge(&self, (p, l, k): At) -> &'a CoEdge {
        let part: &'a Part = self.part;
        &part.faces[self.pieces[p].face].loops[l].coedges[k]
    }

    /// The angle about the axis of the piece at the share `s` of the edge.
    fn turn(&self, (p, l, k): At, s: f64) -> f64 {
        let Some(t) = self.pieces[p].turns.get(l).and_then(|l| l.get(k)) else {
            return 0.0;
        };
        let x = s.clamp(0.0, 1.0) * STEPS as f64;
        let i = (x as usize).min(STEPS - 1);
        t[i] + (t[i + 1] - t[i]) * (x - i as f64)
    }

    /// Where the point at the share `s` of the edge goes with the piece.
    fn laid(&self, at: At, s: f64) -> Vec3 {
        let e = &self.edge(at).edge;
        let (a, b) = e.range();
        let p = match s {
            0.0 => e.start,
            1.0 => e.end,
            s => e.curve.point(a + (b - a) * s),
        };
        match &self.pieces[at.0].place {
            Some(place) => place.point(p, self.turn(at, s)),
            None => p,
        }
    }

    /// Lays the pieces into the plane of the first, one after another.
    fn lay(&mut self, rule: &BendRule) -> Result<(), UnfoldError> {
        let mut next = VecDeque::from([0]);
        let first = &self.pieces[0];
        let start = match &first.form {
            Form::Plane(_) => Place::Moved(Xform::IDENTITY),
            _ => {
                // the plane that touches the bend in the middle
                let (lo, hi) = first.reach();
                let u = 0.5 * (lo + hi);
                let p = first.at(u);
                self.placed(0, p, u, &Xform::IDENTITY, rule)?
            }
        };
        self.pieces[0].place = Some(start);
        while let Some(i) = next.pop_front() {
            let loops = &self.part.faces[self.pieces[i].face].loops;
            for (l, lp) in loops.iter().enumerate() {
                for (k, c) in lp.coedges.iter().enumerate() {
                    let here = (i, l, k);
                    let Some(there) = self.twin(here) else {
                        continue;
                    };
                    if self.pieces[there.0].place.is_some() {
                        continue;
                    }
                    let (a, b) = c.edge.range();
                    let p = c.edge.curve.point(0.5 * (a + b));
                    let Some(mine) = &self.pieces[i].place else {
                        continue;
                    };
                    let motion = mine.motion(p, self.turn(here, 0.5));
                    let place = self.placed(there.0, p, self.turn(there, 0.5), &motion, rule)?;
                    self.pieces[there.0].place = Some(place);
                    next.push_back(there.0);
                }
            }
        }
        // where two pieces meet they must do so in the plane as well
        for at in self.at.values() {
            if let [a, b] = at[..] {
                let far = [0.0, 0.5, 1.0].map(|s| (self.laid(a, s) - self.laid(b, s)).length());
                if far.into_iter().fold(0.0, f64::max) > 10.0 * self.tol {
                    return Err(UnfoldError::Closed);
                }
            }
        }
        Ok(())
    }

    /// The other piece on an edge.
    fn twin(&self, at: At) -> Option<At> {
        let all = self.at.get(&Arc::as_ptr(&self.edge(at).edge))?;
        match all[..] {
            [a, b] if a == at => Some(b),
            [a, b] if b == at => Some(a),
            _ => None,
        }
    }

    /// How piece `i` is laid when the plane that touches it at `p` (angle `u`) moves by `motion`.
    fn placed(
        &self,
        i: usize,
        p: Vec3,
        u: f64,
        motion: &Xform,
        rule: &BendRule,
    ) -> Result<Place, UnfoldError> {
        let piece = &self.pieces[i];
        let t = self.thickness;
        // the layer that keeps its length, away from the axis; and the inside radius
        let k = |radius: f64| -> Result<f64, UnfoldError> {
            let inside = if piece.out { radius - t } else { radius };
            let k = rule.k(piece.bent(), inside.max(0.0), t)?;
            Ok(if piece.out { (k - 1.0) * t } else { k * t })
        };
        Ok(match &piece.form {
            Form::Cylinder { frame, radius } => Place::Rolled {
                about: *frame,
                rolls: radius + k(*radius)?,
                from: (u, frame.local(p).z),
                at: motion.point(p),
                along: motion.dir(frame.z),
                across: motion.dir(unit(frame.z.cross(p - frame.o))),
            },
            Form::Cone { frame, semi_angle } => {
                let more = k(piece.radius())? / semi_angle.tan();
                let along = motion.dir(unit(p - frame.o));
                Place::Fanned {
                    about: *frame,
                    half: *semi_angle,
                    more,
                    from: u,
                    tip: motion.point(p) - along * ((p - frame.o).length() + more),
                    along,
                    across: motion.dir(unit(frame.z.cross(p - frame.o))),
                }
            }
            Form::Rolled(of) => {
                let laid = Laid::new(of.clone(), k(piece.radius())?);
                let line = of.line(u);
                let ([a, b], (s, c)) = (laid.point(p, u), laid.line(u).1.sin_cos());
                let (along, over) = (motion.dir(line.along), motion.dir(line.over()));
                let (x, y) = (along * c - over * s, along * s + over * c);
                let at = motion.point(p) - x * a - y * b;
                Place::Laid { laid, at, x, y }
            }
            Form::Plane(_) => Place::Moved(*motion),
        })
    }

    /// The edge laid flat with its piece, running as it does; a closed one in halves.
    fn flat_edge(&self, at: At) -> Option<Vec<Edge>> {
        let e = &self.edge(at).edge;
        let place = self.pieces[at.0].place.as_ref()?;
        let (a, b) = (self.laid(at, 0.0), self.laid(at, 1.0));
        let straight = |a: Vec3, b: Vec3| Edge::new(Curve::Line { o: a, dir: b - a }, a, b, true);
        let form = e.form();
        let arc = |centre: Vec3, axis: Vec3, radius: f64| {
            let on = e.end_tangents().0;
            let round = unit(axis.cross(a - centre));
            (centre, axis, radius, on, round)
        };
        let made = match (place, form) {
            (_, Some(EdgeForm::Line)) => straight(a, b),
            (
                Place::Moved(x),
                Some(EdgeForm::Arc {
                    centre,
                    axis,
                    radius,
                    ..
                }),
            ) => {
                let (centre, axis, radius, on, round) =
                    arc(x.point(centre), unit(x.dir(axis)), radius);
                let frame = Frame::new(centre, axis, a - centre);
                let same = x.dir(on).dot(round) > 0.0;
                Edge::new(Curve::Circle { frame, radius }, a, b, same)
            }
            (Place::Moved(x), _) => Edge::new(x.curve(&e.curve), a, b, e.same_sense()),
            (Place::Rolled { about, .. }, Some(EdgeForm::Arc { centre, axis, .. }))
                if axis.cross(about.z).length() < 1e-7
                    && (centre - about.o).cross(about.z).length() < self.tol =>
            {
                straight(a, b)
            }
            (
                Place::Fanned {
                    about,
                    tip,
                    along,
                    across,
                    ..
                },
                Some(EdgeForm::Arc { centre, axis, .. }),
            ) if axis.cross(about.z).length() < 1e-7
                && (centre - about.o).cross(about.z).length() < self.tol =>
            {
                let frame = Frame::new(*tip, along.cross(*across), a - *tip);
                let radius = (a - *tip).length();
                let same = self.turn(at, 1.0) > self.turn(at, 0.0);
                Edge::new(Curve::Circle { frame, radius }, a, b, same)
            }
            _ if (a - b).length() < self.tol => {
                return Some(vec![self.fitted(at, 0.0, 0.5)?, self.fitted(at, 0.5, 1.0)?])
            }
            _ => self.fitted(at, 0.0, 1.0)?,
        };
        Some(vec![made])
    }

    /// The curve through where the points of a stretch of the edge go.
    fn fitted(&self, at: At, from: f64, to: f64) -> Option<Edge> {
        let point = |s: f64| self.laid(at, from + (to - from) * s);
        let mut n = 8;
        loop {
            let points: Vec<Vec3> = (0..=n).map(|i| point(i as f64 / n as f64)).collect();
            let c = Curve::Nurbs(Arc::new(
                nurbix_nurbs::fit::interpolate_curve(&points, 3).ok()?,
            ));
            let far = (0..n)
                .map(|i| {
                    let p = point((i as f64 + 0.5) / n as f64);
                    (c.point(c.inverse(p)) - p).length()
                })
                .fold(0.0, f64::max);
            if far <= self.tol || n >= 512 {
                return Some(Edge::new(c, points[0], points[n], true));
            }
            n *= 2;
        }
    }

    /// What lies round loop `l` of the flat piece `p`, walked without crossing either side: how
    /// far it reaches out of the sheet and past its other side, whether it leads through, and the
    /// smallest round edge in it about the middle of the loop, when that is round.
    fn round_loop(&self, p: usize, l: usize) -> Round {
        let face = &self.part.faces[self.pieces[p].face];
        let mine: HashSet<usize> = self.pieces.iter().map(|p| p.face).collect();
        let lp = &face.loops[l];
        let mut next: Vec<usize> = (lp.coedges.iter())
            .flat_map(|c| self.on[&Arc::as_ptr(&c.edge)].iter().copied())
            .filter(|j| !mine.contains(j) && !self.behind.contains(j))
            .collect();
        let mut seen: HashSet<usize> = next.iter().copied().collect();
        let origin = lp.coedges[0].edge.start;
        let n = self.outward(self.pieces[p].face, origin);
        let mut found = Round {
            reach: (0.0, 0.0),
            through: false,
            narrow: None,
        };
        let centre = lp.coedges.iter().find_map(|c| match c.edge.form() {
            Some(EdgeForm::Arc { centre, .. }) => Some(centre),
            _ => None,
        });
        while let Some(i) = next.pop() {
            for c in self.part.faces[i].loops.iter().flat_map(|l| &l.coedges) {
                let (a, b) = c.edge.range();
                for s in 0..=4 {
                    let q = c.edge.curve.point(a + (b - a) * 0.25 * s as f64);
                    let high = (q - origin).dot(n);
                    found.reach.0 = found.reach.0.max(high);
                    found.reach.1 = found.reach.1.min(high);
                }
                if let (
                    Some(o),
                    Some(EdgeForm::Arc {
                        centre,
                        axis,
                        radius,
                        ..
                    }),
                ) = (centre, c.edge.form())
                {
                    let same =
                        axis.cross(n).length() < 1e-6 && (centre - o).cross(n).length() < self.tol;
                    if same && found.narrow.is_none_or(|r| radius < r) {
                        found.narrow = Some(radius);
                    }
                }
                for &j in &self.on[&Arc::as_ptr(&c.edge)] {
                    if self.behind.contains(&j) {
                        found.through = true;
                    } else if !mine.contains(&j) && seen.insert(j) {
                        next.push(j);
                    }
                }
            }
        }
        found
    }

    /// The outlines: what is cut, and what is only marked.
    fn outlines(&self) -> Result<(Vec<Loop>, Vec<Loop>), UnfoldError> {
        let (mut cut, mut marks) = (Vec::new(), Vec::new());
        let mut done: HashSet<At> = HashSet::new();
        for p in 0..self.pieces.len() {
            let face = &self.part.faces[self.pieces[p].face];
            for (l, lp) in face.loops.iter().enumerate() {
                let inner = l != self.pieces[p].outer
                    && matches!(self.pieces[p].form, Form::Plane(_))
                    && (0..lp.coedges.len()).all(|k| self.twin((p, l, k)).is_none());
                let round = inner.then(|| self.round_loop(p, l));
                let (mut only_mark, mut narrow) = (false, None);
                if let Some(r) = round {
                    let slack = 0.02 * self.thickness;
                    only_mark =
                        !r.through || r.reach.0 > slack || r.reach.1 < -self.thickness - slack;
                    narrow = r.narrow;
                }
                for k in 0..lp.coedges.len() {
                    let first = (p, l, k);
                    if self.twin(first).is_some() || done.contains(&first) {
                        continue;
                    }
                    let mut edges = Vec::new();
                    let mut at = first;
                    loop {
                        if !done.insert(at) {
                            return Err(UnfoldError::Broken);
                        }
                        let c = self.edge(at);
                        if !c.edge.is_degenerate() {
                            if !only_mark && self.runs_on(at) {
                                return Err(UnfoldError::Rounded);
                            }
                            let mut flat = self.flat_edge(at).ok_or(UnfoldError::Broken)?;
                            if !c.forward {
                                flat.reverse();
                            }
                            edges.extend(flat.into_iter().map(|e| (e, c.forward)));
                        }
                        let (next, round) = self.after(at).ok_or(UnfoldError::Broken)?;
                        edges.extend(round.into_iter().map(|e| (e, true)));
                        at = next;
                        if at == first {
                            break;
                        }
                    }
                    let whole = self.joined(edges)?;
                    if only_mark {
                        marks.push(whole);
                        continue;
                    }
                    // a hole that narrows on its way down is cut as wide as it goes through
                    match (narrow, whole.coedges[0].edge.form()) {
                        (
                            Some(r),
                            Some(EdgeForm::Arc {
                                centre,
                                axis,
                                radius,
                                ..
                            }),
                        ) if r < radius - self.tol && whole.coedges.len() == 1 => {
                            let c = &whole.coedges[0];
                            let x = unit(c.edge.start - centre);
                            let at = centre + x * r;
                            let frame = Frame::new(centre, axis, x);
                            let curve = Curve::Circle { frame, radius: r };
                            let e = Edge::new(curve, at, at, c.edge.same_sense());
                            cut.push(Loop {
                                coedges: vec![CoEdge {
                                    edge: Arc::new(e),
                                    forward: c.forward,
                                }],
                            });
                            marks.push(whole);
                        }
                        _ => cut.push(whole),
                    }
                }
            }
        }
        Ok((cut, marks))
    }

    /// Whether what lies beyond an edge of the outline goes on smoothly from the piece.
    fn runs_on(&self, at: At) -> bool {
        let e = &self.edge(at).edge;
        let mine = self.pieces[at.0].face;
        (self.on[&Arc::as_ptr(e)].iter()).any(|j| *j != mine && self.smooth(mine, *j, e))
    }

    /// The edge of the outline that comes after one: over the pieces that meet at its end. With
    /// what lies between them where the lines of a bend run together in a point there, the layer
    /// that keeps its length one stretch away from it.
    fn after(&self, (p, l, k): At) -> Option<(At, Vec<Edge>)> {
        let mut round = Vec::new();
        let mut next = |(p, l, k): At| {
            let n = self.part.faces[self.pieces[p].face].loops[l].coedges.len();
            let after = (p, l, (k + 1) % n);
            if let Some(Place::Laid { .. }) = &self.pieces[p].place {
                let share = |at: At, end: bool| {
                    if self.edge(at).forward == end {
                        1.0
                    } else {
                        0.0
                    }
                };
                let (a, b) = ((p, l, k), after);
                let ends = [self.turn(a, share(a, true)), self.turn(b, share(b, false))];
                round.extend(self.about(p, self.edge(a), ends));
            }
            after
        };
        let mut at = next((p, l, k));
        for _ in 0..10_000 {
            match self.twin(at) {
                Some(b) => at = next(b),
                None => return Some((at, round)),
            }
        }
        None
    }

    /// Where the end of `c` lies in the plane while the line of piece `p` through it turns about
    /// it from `u` to `v`: nothing where that is one point.
    fn about(&self, p: usize, c: &CoEdge, [u, v]: [f64; 2]) -> Option<Edge> {
        let q = if c.forward { c.edge.end } else { c.edge.start };
        let place = self.pieces[p].place.as_ref()?;
        let at = |s: f64| place.point(q, u + (v - u) * s);
        let points: Vec<Vec3> = (0..=16).map(|i| at(i as f64 / 16.0)).collect();
        if (points[16] - points[0]).length() < self.tol {
            return None;
        }
        let c = nurbix_nurbs::fit::interpolate_curve(&points, 3).ok()?;
        let curve = Curve::Nurbs(Arc::new(c));
        Some(Edge::new(curve, points[0], points[16], true))
    }

    /// The edges as a loop: ends brought together, straight ones in one line made one.
    fn joined(&self, edges: Vec<(Edge, bool)>) -> Result<Loop, UnfoldError> {
        let mut run: Vec<(Edge, bool)> = Vec::new();
        for (e, forward) in edges {
            // straight edges are kept as they are walked
            let line = matches!(e.curve, Curve::Line { .. });
            if (e.start - e.end).length() < self.tol && line {
                continue;
            }
            run.push(if line && !forward {
                (line_edge(e.end, e.start), true)
            } else {
                (e, forward)
            });
        }
        let n = run.len();
        for i in 0..n {
            let j = (i + 1) % n;
            let (a, b) = (end_of(&run[i]), begin_of(&run[j]));
            if (a - b).length() > 20.0 * self.tol {
                return Err(UnfoldError::Broken);
            }
            let p = if n == 1 { a } else { (a + b) * 0.5 };
            set_end(&mut run[i], p);
            set_begin(&mut run[j], p);
        }
        let on = |a: &(Edge, bool), b: &(Edge, bool)| {
            let (da, db) = (a.0.end - a.0.start, b.0.end - b.0.start);
            matches!(a.0.curve, Curve::Line { .. })
                && matches!(b.0.curve, Curve::Line { .. })
                && da.dot(db) > 0.0
                && unit(da).cross(db).length() <= self.tol
                && unit(db).cross(da).length() <= self.tol
        };
        // begin where the direction changes
        if let Some(i) = (0..n).find(|i| !on(&run[(i + n - 1) % n], &run[*i])) {
            run.rotate_left(i);
        }
        let mut out: Vec<(Edge, bool)> = Vec::new();
        for e in run {
            match out.last_mut() {
                Some(last) if on(last, &e) => last.0 = line_edge(last.0.start, e.0.end),
                _ => out.push(e),
            }
        }
        Ok(Loop {
            coedges: out
                .into_iter()
                .map(|(e, forward)| CoEdge {
                    edge: Arc::new(e),
                    forward,
                })
                .collect(),
        })
    }

    /// The bends as they lie in the flat sheet, pieces of one bend together; the wide ones in so
    /// many strokes.
    fn bends(&self, frame: &Frame, strokes: usize) -> Vec<FlatBend> {
        let mut bends: Vec<FlatBend> = Vec::new();
        let inside = |p: &Piece| (p.radius() - if p.out { self.thickness } else { 0.0 }).max(0.0);
        let mut all: Vec<(usize, &Piece, usize, usize)> = Vec::new();
        for (i, p) in self.pieces.iter().enumerate() {
            let wide = inside(p) > WIDE * self.thickness;
            let n = if wide { strokes.max(1) } else { 1 };
            all.extend((0..n).map(|k| (i, p, k, n)));
        }
        for (i, p, stroke, of) in all {
            let Some(place) = &p.place else { continue };
            let across = match place {
                Place::Moved(_) => continue,
                Place::Rolled { rolls, .. } => (p.reach().1 - p.reach().0) * rolls,
                Place::Fanned { half, more, .. } => {
                    let s = p.radius() / half.tan();
                    (p.reach().1 - p.reach().0) * half.sin() * (s + more)
                }
                Place::Laid { laid, .. } => laid.across(p.reach(), p.middle()),
            };
            let u = p.share((stroke as f64 + 0.5) / of as f64);
            let motion = place.motion(p.at(u), u);
            let (o, along) = (place.point(p.at(u), u), motion.dir(p.ruling(u)));
            // across the outline of the piece
            let side = frame.z.cross(along);
            let mut cuts: Vec<f64> = Vec::new();
            for (l, lp) in self.part.faces[p.face].loops.iter().enumerate() {
                for k in 0..lp.coedges.len() {
                    let points: Vec<(f64, f64)> = (0..=2 * STEPS)
                        .map(|s| self.laid((i, l, k), s as f64 / (2 * STEPS) as f64) - o)
                        .map(|d| (d.dot(side), d.dot(along)))
                        .collect();
                    for w in points.windows(2) {
                        if (w[0].0 > 0.0) != (w[1].0 > 0.0) {
                            let s = w[0].0 / (w[0].0 - w[1].0);
                            cuts.push(w[0].1 + (w[1].1 - w[0].1) * s);
                        }
                    }
                }
            }
            cuts.sort_by(f64::total_cmp);
            let lines: Vec<[Vec3; 2]> = cuts
                .chunks_exact(2)
                .filter(|c| c[1] - c[0] > self.tol)
                .map(|c| [o + along * c[0], o + along * c[1]])
                .collect();
            if lines.is_empty() {
                continue;
            }
            let angle = p.bent() * if p.out { -1.0 } else { 1.0 } / of as f64;
            let radius = inside(p);
            let same = bends.iter_mut().find(|b| {
                let [a, c] = b.lines[0];
                let d = unit(c - a);
                (b.radius - radius).abs() <= self.tol
                    && (b.angle - angle).abs() < 1e-3
                    && (lines[0].iter()).all(|q| (*q - a).cross(d).length() <= 10.0 * self.tol)
            });
            match same {
                Some(b) => b.lines.extend(lines),
                None => bends.push(FlatBend {
                    lines,
                    angle,
                    radius,
                    allowance: across / of as f64,
                }),
            }
        }
        // the stretches of a bend one after another, from the left or from below
        for b in &mut bends {
            let way = b.lines[0][1] - b.lines[0][0];
            let d = frame.local(frame.o + way);
            let ahead = if d.x.abs() > 1e-6 * d.length() {
                d.x
            } else {
                d.y
            };
            let along = unit(way) * ahead.signum();
            for l in &mut b.lines {
                if (l[1] - l[0]).dot(along) < 0.0 {
                    l.swap(0, 1);
                }
            }
            (b.lines).sort_by(|a, b| a[0].dot(along).total_cmp(&b[0].dot(along)));
        }
        bends
    }
}

/// A bend whose inside radius is more than so many times the thickness is made in several
/// strokes.
const WIDE: f64 = 5.0;

/// See [`Walk::round_loop`].
struct Round {
    reach: (f64, f64),
    through: bool,
    narrow: Option<f64>,
}

fn line_edge(a: Vec3, b: Vec3) -> Edge {
    Edge::new(Curve::Line { o: a, dir: b - a }, a, b, true)
}

fn begin_of((e, forward): &(Edge, bool)) -> Vec3 {
    if *forward {
        e.start
    } else {
        e.end
    }
}

fn end_of((e, forward): &(Edge, bool)) -> Vec3 {
    if *forward {
        e.end
    } else {
        e.start
    }
}

fn set_begin((e, forward): &mut (Edge, bool), p: Vec3) {
    match (&e.curve, *forward) {
        (Curve::Line { .. }, _) => *e = line_edge(p, e.end),
        (_, true) => e.start = p,
        (_, false) => e.end = p,
    }
}

fn set_end((e, forward): &mut (Edge, bool), p: Vec3) {
    match (&e.curve, *forward) {
        (Curve::Line { .. }, _) => *e = line_edge(e.start, p),
        (_, true) => e.end = p,
        (_, false) => e.start = p,
    }
}

impl Piece {
    fn of(face: usize, f: &Face, form: Form, out: bool) -> Result<Piece, UnfoldError> {
        let mut piece = Piece {
            face,
            form,
            out,
            turns: Vec::new(),
            along: (f64::MAX, f64::MIN),
            outer: 0,
            place: None,
        };
        let flat = matches!(piece.form, Form::Plane(_));
        // the angle about the axis and the place along that, of one point after another
        let place = |q: Vec3, near: Option<f64>| -> [f64; 2] {
            let round = |frame: &Frame| {
                let raw = angle(frame, q);
                near.map_or(raw, |u| unwrap_near(raw, u, TAU))
            };
            match &piece.form {
                Form::Plane(f) => [f.local(q).x, f.local(q).y],
                Form::Cylinder { frame, .. } => [round(frame), frame.local(q).z],
                Form::Cone { frame, .. } => [round(frame), (q - frame.o).length()],
                Form::Rolled(of) => {
                    let l = of.line(of.at(q, near));
                    [l.u, (q - l.ends[0]).dot(l.along) / l.long()]
                }
            }
        };
        // (lines may run together in a point, where there is no telling which it is on: each
        // edge of such a bend is followed from its middle)
        let single = matches!(piece.form, Form::Rolled(_));
        let mut reached = (f64::MAX, f64::MIN);
        let mut widest = -1.0;
        let mut middles = Vec::new();
        for (l, lp) in f.loops.iter().enumerate() {
            let mut turns = Vec::new();
            let mut ring: Vec<[f64; 2]> = Vec::new();
            let mut near: Option<f64> = None;
            for c in &lp.coedges {
                let (a, b) = c.edge.range();
                let at = |k: usize| c.edge.curve.point(a + (b - a) * k as f64 / STEPS as f64);
                let mut row = [[0.0; 2]; STEPS + 1];
                if single {
                    let half = STEPS / 2;
                    row[half] = place(at(half), None);
                    for k in half + 1..=STEPS {
                        row[k] = place(at(k), Some(row[k - 1][0]));
                    }
                    for k in (0..half).rev() {
                        row[k] = place(at(k), Some(row[k + 1][0]));
                    }
                }
                // (followed the way the loop goes, kept the way the edge runs)
                for i in 0..=STEPS {
                    let k = if c.forward { i } else { STEPS - i };
                    if !single {
                        row[k] = place(at(k), near);
                    }
                    near = Some(row[k][0]);
                    reached = (reached.0.min(row[k][1]), reached.1.max(row[k][1]));
                    ring.push(row[k]);
                }
                if !flat {
                    turns.push(row.map(|r| r[0]));
                }
            }
            let (Some(first), Some(last)) = (ring.first(), ring.last()) else {
                continue;
            };
            // a loop that goes once round the axis: the bend closes on itself
            if !flat && !single && (first[0] - last[0]).abs() > 1.0 {
                return Err(UnfoldError::Closed);
            }
            let twice = |r: &[[f64; 2]]| -> f64 {
                (0..r.len())
                    .map(|i| (r[i], r[(i + 1) % r.len()]))
                    .map(|(a, b)| a[0] * b[1] - b[0] * a[1])
                    .sum()
            };
            let wide = twice(&ring).abs();
            if wide > widest {
                (widest, piece.outer) = (wide, l);
            }
            let (lo, hi) = (ring.iter()).fold((f64::MAX, f64::MIN), |(lo, hi), p| {
                (lo.min(p[0]), hi.max(p[0]))
            });
            middles.push((l, 0.5 * (lo + hi)));
            piece.turns.push(turns);
        }
        // what is cut out of a bend is brought onto the turn its outline is on
        let about = (middles.iter()).find_map(|(l, m)| (*l == piece.outer).then_some(*m));
        piece.along = reached;
        if let (false, Some(about)) = (flat || single, about) {
            for (l, m) in middles {
                let shift = unwrap_near(m, about, TAU) - m;
                (piece.turns[l].iter_mut().flatten()).for_each(|u| *u += shift);
            }
        }
        Ok(piece)
    }

    /// The angles about its axis it reaches over.
    fn reach(&self) -> (f64, f64) {
        let all = self.turns.iter().flatten().flatten();
        all.fold((f64::MAX, f64::MIN), |(lo, hi), u| (lo.min(*u), hi.max(*u)))
    }

    /// The angle at the share `s` of the way it is bent.
    fn share(&self, s: f64) -> f64 {
        let (lo, hi) = self.reach();
        match &self.form {
            Form::Rolled(of) => of.share(lo, hi, s),
            _ => lo + (hi - lo) * s,
        }
    }

    /// The direction of its straight lines at the angle `u`.
    fn ruling(&self, u: f64) -> Vec3 {
        match &self.form {
            Form::Cone {
                frame: f,
                semi_angle,
            } => {
                let away = f.x * u.cos() + f.y * u.sin();
                away * semi_angle.sin() + f.z * semi_angle.cos()
            }
            Form::Rolled(of) => of.line(u).along,
            Form::Plane(f) | Form::Cylinder { frame: f, .. } => f.z,
        }
    }

    /// A point of the surface at the angle `u`, about where the face is.
    fn at(&self, u: f64) -> Vec3 {
        match &self.form {
            Form::Cylinder { frame: f, radius } => {
                f.o + (f.x * u.cos() + f.y * u.sin()) * *radius + f.z * self.middle()
            }
            Form::Rolled(of) => {
                let [a, b] = of.line(u).ends;
                a + (b - a) * self.middle()
            }
            Form::Plane(f) | Form::Cone { frame: f, .. } => f.o + self.ruling(u) * self.middle(),
        }
    }

    /// The middle of its extent along the axis (of a cone, along its lines from the tip).
    fn middle(&self) -> f64 {
        0.5 * (self.along.0 + self.along.1)
    }

    /// The radius it is bent with, halfway along.
    fn radius(&self) -> f64 {
        match &self.form {
            Form::Cylinder { radius, .. } => *radius,
            Form::Cone { semi_angle, .. } => self.middle() * semi_angle.tan(),
            Form::Rolled(of) => of.radius(self.reach().0, self.reach().1, self.middle()),
            Form::Plane(_) => 0.0,
        }
    }

    /// How far it is bent, in degrees.
    fn bent(&self) -> f64 {
        let (lo, hi) = self.reach();
        match &self.form {
            Form::Cone { .. } => {
                let n = |u: f64| normal_at(&self.form, self.at(u));
                n(lo).dot(n(hi)).clamp(-1.0, 1.0).acos().to_degrees()
            }
            Form::Rolled(of) => of.bent(lo, hi).to_degrees(),
            _ => (hi - lo).to_degrees(),
        }
    }
}

/// The thickness of the sheet at face `i`: how far behind it the next face lies that looks the
/// other way.
pub fn thickness_at(part: &Part, i: usize) -> Option<f64> {
    let forms: Vec<Option<(Form, bool)>> = part.faces.iter().map(plain).collect();
    let (s, out) = forms[i].clone()?;
    let single = |i: usize| {
        let one = Part {
            faces: vec![part.faces[i].clone()],
            ..Default::default()
        };
        let params = crate::TessParams::for_part(&one);
        crate::tessellate_part(&one, &params).0
    };
    let mesh = single(i);
    let corners = |m: &nurbix_mesh::TriMesh, t: &[u32; 3]| t.map(|v| m.vertices[v as usize]);
    let mut big: Vec<(f64, Vec3)> = (mesh.triangles.iter())
        .map(|t| corners(&mesh, t))
        .map(|[a, b, c]| {
            let middle = foot(&s, (a + b + c) * (1.0 / 3.0));
            ((b - a).cross(c - a).length(), middle)
        })
        .collect();
    big.sort_by(|a, b| b.0.total_cmp(&a.0));
    big.truncate(6);
    let mut best: Option<f64> = None;
    for (j, f) in forms.iter().enumerate() {
        let Some((g, side)) = f else { continue };
        if j == i || std::mem::discriminant(g) != std::mem::discriminant(&s) {
            continue;
        }
        let mut mesh = None;
        for (_, p) in &big {
            let inward = normal_at(&s, *p) * if out { -1.0 } else { 1.0 };
            let d = match g {
                Form::Plane(f) => {
                    let along = f.z.dot(inward);
                    if along.abs() < 0.999 {
                        break;
                    }
                    (f.o - *p).dot(f.z) / along
                }
                // (round about the same axis: the point's foot on it)
                _ => off(g, *p),
            };
            if d <= 1e-6 || best.is_some_and(|b| d >= b) {
                continue;
            }
            let q = *p + inward * d;
            let n = normal_at(g, q) * if *side { 1.0 } else { -1.0 };
            if n.dot(inward) < 0.999 {
                continue;
            }
            let mesh = mesh.get_or_insert_with(|| single(j));
            let hit = mesh.triangles.iter().any(|t| {
                let [a, b, c] = corners(mesh, t);
                let turn = |a: Vec3, b: Vec3| (b - a).cross(q - a).dot(n);
                let w = [turn(a, b), turn(b, c), turn(c, a)];
                let size = (b - a).cross(c - a).length();
                let near = (q - a).dot(unit((b - a).cross(c - a))).abs() < 0.3 * d;
                near && (w.iter().all(|w| *w >= -1e-9 * size)
                    || w.iter().all(|w| *w <= 1e-9 * size))
            });
            if hit {
                best = Some(d);
            }
        }
    }
    best
}

/// The face a sheet is best looked at from: the largest flat one that has another side; of two
/// as large as each other the one that looks up (or else back, or else to the right). Of a sheet
/// that is bent all over, the largest of its bends.
pub fn main_face(part: &Part) -> Option<usize> {
    let (mesh, tags, _) =
        crate::tess::tessellate_part_tagged(part, &crate::TessParams::for_part(part));
    let areas = crate::massprops::face_areas(part, &mesh, &tags);
    let forms: Vec<Option<(Form, bool)>> = part.faces.iter().map(plain).collect();
    let up = |i: usize| {
        let Some((Form::Plane(f), out)) = &forms[i] else {
            return false;
        };
        let n = f.z * if *out { 1.0 } else { -1.0 };
        let first = [n.z, n.y, n.x].into_iter().find(|c| c.abs() > 1e-6);
        first.is_some_and(|c| c > 0.0)
    };
    let largest = |flat: bool| {
        let mut all: Vec<usize> = (0..forms.len())
            .filter(|i| match &forms[*i] {
                Some((form, _)) => matches!(form, Form::Plane(_)) == flat,
                None => false,
            })
            .collect();
        // (areas are measured on triangles: the two sides of a drilled sheet differ by what
        // those are off)
        all.sort_by(|a, b| areas[*b].total_cmp(&areas[*a]));
        let least = 0.998 * all.first().map_or(0.0, |i| areas[*i]);
        let as_large = all.partition_point(|i| areas[*i] >= least);
        all[..as_large].sort_by_key(|i| !up(*i));
        (all.into_iter().take(8)).find(|i| thickness_at(part, *i).is_some())
    };
    largest(true).or_else(|| largest(false))
}

/// Lays the sheet `part` is made of flat, seen from its face `fixed`, which stays where it is.
pub fn unfold(part: &Part, fixed: usize, rule: &BendRule) -> Result<Unfolded, UnfoldError> {
    unfold_in(part, fixed, rule, 1)
}

/// [`unfold`], the wide bends (an inside radius of more than five times the thickness) in
/// `strokes` of the press brake each: as many lines, each with its part of the angle.
pub fn unfold_in(
    part: &Part,
    fixed: usize,
    rule: &BendRule,
    strokes: usize,
) -> Result<Unfolded, UnfoldError> {
    let (lo, hi) = part.bounds().ok_or(UnfoldError::NotSheet)?;
    let size = (hi - lo).length();
    let mut sewn;
    let mut part = part;
    let count = |p: &Part| {
        let mut on: HashMap<*const Edge, Vec<usize>> = HashMap::new();
        for (i, f) in p.faces.iter().enumerate() {
            for c in f.loops.iter().flat_map(|l| &l.coedges) {
                on.entry(Arc::as_ptr(&c.edge)).or_default().push(i);
            }
        }
        on
    };
    let mut on = count(part);
    if on.values().any(|f| f.len() != 2) {
        sewn = part.clone();
        crate::sew::sew(&mut sewn.faces, 1e-5 * size);
        part = &sewn;
        on = count(part);
    }
    if fixed >= part.faces.len() {
        return Err(UnfoldError::NotSheet);
    }
    let thickness = thickness_at(part, fixed).ok_or(UnfoldError::NotSheet)?;
    let mut walk = Walk {
        forms: part.faces.iter().map(plain).collect(),
        part,
        thickness,
        tol: (1e-6 * size).max(1e-5 * thickness),
        pieces: Vec::new(),
        behind: HashSet::new(),
        drawn: HashSet::new(),
        on,
        at: HashMap::new(),
    };
    walk.walk(fixed)?;
    walk.lay(rule)?;
    let (loops, marks) = walk.outlines()?;
    // the plane, and which of the loops is the outline
    let first = &walk.pieces[0];
    let p = match &first.form {
        Form::Plane(_) => part.faces[fixed].loops[0].coedges[0].edge.start,
        _ => first.at(0.5 * (first.reach().0 + first.reach().1)),
    };
    let up = walk.outward(fixed, p);
    let longest = (loops.iter().flat_map(|l| &l.coedges))
        .filter(|c| matches!(c.edge.curve, Curve::Line { .. }))
        .map(|c| c.edge.end - c.edge.start)
        .reduce(|a, b| {
            if b.length() > a.length() * (1.0 + 1e-9) {
                b
            } else {
                a
            }
        });
    let mut frame = Frame::new(p, up, longest.unwrap_or(Vec3::new(1.0, 0.0, 0.0)));
    // (the way along that edge that points more along +x, then +y, then +z)
    let ahead = [frame.x.x, frame.x.y, frame.x.z];
    if (ahead.into_iter().find(|c| c.abs() > 1e-9)).is_some_and(|c| c < 0.0) {
        frame = Frame::new(p, up, -frame.x);
    }
    let area = |l: &Loop| -> f64 {
        let r: Vec<Vec3> = (l.polyline(1e-3 * size).into_iter())
            .map(|p| frame.local(p))
            .collect();
        (0..r.len())
            .map(|i| (r[i], r[(i + 1) % r.len()]))
            .map(|(a, b)| 0.5 * (a.x * b.y - b.x * a.y))
            .sum()
    };
    let (mut round, cut): (Vec<Loop>, Vec<Loop>) = loops.into_iter().partition(|l| area(l) > 0.0);
    if round.len() != 1 {
        return Err(if round.is_empty() {
            UnfoldError::Closed
        } else {
            UnfoldError::Broken
        });
    }
    round.extend(cut);
    let bends = walk.bends(&frame, strokes);
    let flat = Unfolded {
        frame,
        loops: round,
        bends,
        marks,
        thickness,
        left_out: walk.left_out(),
    };
    if flat.overlaps() {
        return Err(UnfoldError::Overlaps);
    }
    Ok(flat)
}

impl Walk<'_> {
    /// The share of the volume that is not between the two sides.
    fn left_out(&self) -> f64 {
        let params = crate::TessParams::for_part(self.part);
        let (mesh, tags, _) = crate::tess::tessellate_part_tagged(self.part, &params);
        let areas = crate::massprops::face_areas(self.part, &mesh, &tags);
        let whole = crate::massprops::mass_props(self.part, &mesh, &tags)
            .volume
            .abs();
        let t = self.thickness;
        let sheet: f64 = (self.pieces.iter())
            .map(|p| {
                let (r, a) = (p.radius(), areas[p.face]);
                match (&p.form, p.out) {
                    (Form::Plane(_), _) => a * t,
                    (_, true) => a * t * (r - 0.5 * t) / r,
                    (_, false) => a * t * (r + 0.5 * t) / r,
                }
            })
            .sum();
        // (what is formed out of it is as thick, near enough)
        let drawn: f64 = self.drawn.iter().map(|i| areas[*i] * t).sum();
        ((whole - sheet - drawn) / whole.max(1e-300)).abs()
    }
}

/// Whether the stretches `a → b` and `c → d` cross somewhere inside of both.
fn cross([a, b]: [[f64; 2]; 2], [c, d]: [[f64; 2]; 2], tol: f64) -> bool {
    let side = |p: [f64; 2], q: [f64; 2], r: [f64; 2]| {
        let (u, v) = ([q[0] - p[0], q[1] - p[1]], [r[0] - p[0], r[1] - p[1]]);
        (u[0] * v[1] - u[1] * v[0]) / u[0].hypot(u[1]).max(1e-300)
    };
    let apart = |x: f64, y: f64| (x > tol && y < -tol) || (x < -tol && y > tol);
    apart(side(a, b, c), side(a, b, d)) && apart(side(c, d, a), side(c, d, b))
}

impl Unfolded {
    /// The flat sheet taken elsewhere.
    pub fn moved(&self, x: &Xform) -> Unfolded {
        let all = |loops: &[Loop]| -> Vec<Loop> {
            let one = |l: &Loop| Face {
                surface: Surface::Plane(self.frame),
                same_sense: true,
                loops: vec![l.clone()],
            };
            let part = Part {
                faces: loops.iter().map(one).collect(),
                ..Default::default()
            };
            (part.transformed(x).faces.into_iter())
                .flat_map(|f| f.loops)
                .collect()
        };
        let bends = self.bends.iter().map(|b| FlatBend {
            lines: b.lines.iter().map(|l| l.map(|p| x.point(p))).collect(),
            angle: b.angle,
            radius: b.radius * x.s,
            allowance: b.allowance * x.s,
        });
        Unfolded {
            frame: x.frame(&self.frame),
            loops: all(&self.loops),
            bends: bends.collect(),
            marks: all(&self.marks),
            thickness: self.thickness * x.s,
            left_out: self.left_out,
        }
    }

    /// The points along a loop in the plane.
    pub fn points(&self, l: &Loop, defl: f64) -> Vec<[f64; 2]> {
        (l.polyline(defl).into_iter())
            .map(|p| self.frame.local(p))
            .map(|p| [p.x, p.y])
            .collect()
    }

    /// The least and the greatest corner of the outline in the plane.
    pub fn bounds(&self) -> ([f64; 2], [f64; 2]) {
        let start = ([f64::MAX; 2], [f64::MIN; 2]);
        let all = self.points(&self.loops[0], 0.01 * self.thickness);
        all.into_iter().fold(start, |(lo, hi), p| {
            (
                [lo[0].min(p[0]), lo[1].min(p[1])],
                [hi[0].max(p[0]), hi[1].max(p[1])],
            )
        })
    }

    /// Whether its outlines run through each other.
    fn overlaps(&self) -> bool {
        let tol = 1e-3 * self.thickness;
        let mut all: Vec<[[f64; 2]; 2]> = Vec::new();
        for l in &self.loops {
            let p = self.points(l, 0.02 * self.thickness);
            all.extend((0..p.len()).map(|i| [p[i], p[(i + 1) % p.len()]]));
        }
        // swept over x: only stretches that reach over each other are looked at
        let low = |s: &[[f64; 2]; 2]| s[0][0].min(s[1][0]);
        let high = |s: &[[f64; 2]; 2]| s[0][0].max(s[1][0]);
        all.sort_by(|a, b| low(a).total_cmp(&low(b)));
        (0..all.len()).any(|i| {
            (all[i + 1..].iter())
                .take_while(|b| low(b) <= high(&all[i]))
                .any(|b| cross(all[i], *b, tol))
        })
    }

    /// The flat sheet as a surface.
    pub fn face(&self) -> Part {
        Part {
            name: "flat pattern".into(),
            faces: vec![Face {
                surface: Surface::Plane(self.frame),
                same_sense: true,
                loops: self.loops.clone(),
            }],
            ..Default::default()
        }
    }

    /// The flat sheet as a solid of its thickness, the side looked at where it was.
    pub fn part(&self) -> Result<Part, UnfoldError> {
        let mut part = prism(&self.face(), 0, -self.thickness).ok_or(UnfoldError::Broken)?;
        part.name = "flat pattern".into();
        Ok(part)
    }

    /// [`Unfolded::part`] with its two faces parted along the bends and the one looked at round
    /// what is formed there, so that they are seen on it; as it is when that fails.
    pub fn part_with_bends(&self) -> Result<Part, UnfoldError> {
        let part = self.part()?;
        let down = self.frame.z * -self.thickness;
        let mut parted = part.clone();
        let (up, part_way) = (self.frame.z, 0.25 * self.thickness);
        let mut draw = |[a, b]: [Vec3; 2]| {
            // (a low wall on the line: it ends inside of the walls of the sheet and leaves them)
            let line = [Arc::new(line_edge(a, b))];
            let by = crate::wire::sheet(&line, up, -part_way, part_way).ok();
            let made = by.and_then(|by| crate::exact::imprint(&parted, &by).ok());
            made.map(|p| parted = p).is_some()
        };
        for shift in [Vec3::ZERO, down] {
            for bend in &self.bends {
                // a line that only leads to a hole parts nothing by itself: those are drawn as
                // one, over the holes
                let shifted = |l: &[Vec3; 2]| l.map(|p| p + shift);
                let left: Vec<[Vec3; 2]> = (bend.lines.iter().map(shifted))
                    .filter(|l| !draw(*l))
                    .collect();
                if let [first, .., last] = left[..] {
                    draw([first[0], last[1]]);
                }
            }
        }
        // (all at once, or one by one where some of them cannot be drawn)
        let ring =
            |l: &Loop| -> Vec<Arc<Edge>> { l.coedges.iter().map(|c| c.edge.clone()).collect() };
        let mut mark = |edges: &[Arc<Edge>]| {
            let by = crate::wire::sheet(edges, up, -part_way, part_way).ok();
            let made = by.and_then(|by| crate::exact::imprint(&parted, &by).ok());
            made.map(|p| parted = p).is_some()
        };
        let all: Vec<Arc<Edge>> = self.marks.iter().flat_map(ring).collect();
        if !all.is_empty() && !mark(&all) && self.marks.len() > 1 {
            for l in self.marks.iter().take(100) {
                mark(&ring(l));
            }
        }
        parted.name = part.name;
        Ok(parted)
    }

    /// As an ASCII DXF: what is cut on the layer `OUTLINE`, the bends on `BEND_UP` and
    /// `BEND_DOWN` (towards the side looked at, and away), what stands out of the sheet on
    /// `FORM`. The lower left corner lies at the origin.
    pub fn to_dxf(&self) -> String {
        use std::fmt::Write;
        let lo = self.bounds().0;
        let flat = |p: Vec3| {
            let l = self.frame.local(p);
            [l.x - lo[0], l.y - lo[1]]
        };
        let mut s = String::from("0\nSECTION\n2\nENTITIES\n");
        let line = |s: &mut String, a: [f64; 2], b: [f64; 2], layer: &str| {
            let _ = write!(
                s,
                "0\nLINE\n8\n{layer}\n10\n{:.6}\n20\n{:.6}\n11\n{:.6}\n21\n{:.6}\n",
                a[0], a[1], b[0], b[1]
            );
        };
        let sets = [(&self.loops, "OUTLINE"), (&self.marks, "FORM")];
        for (loops, layer) in sets {
            for c in loops.iter().flat_map(|l| &l.coedges) {
                let e = &c.edge;
                match e.form() {
                    Some(EdgeForm::Line) => line(&mut s, flat(e.start), flat(e.end), layer),
                    Some(EdgeForm::Arc {
                        centre,
                        radius,
                        sweep,
                        mid,
                        ..
                    }) => {
                        let o = flat(centre);
                        let _ = if sweep >= TAU - 1e-9 {
                            write!(
                                s,
                                "0\nCIRCLE\n8\n{layer}\n10\n{:.6}\n20\n{:.6}\n40\n{radius:.6}\n",
                                o[0], o[1]
                            )
                        } else {
                            // (counter-clockwise from the one angle to the other)
                            let m = mid.dot(self.frame.y).atan2(mid.dot(self.frame.x));
                            let at = |a: f64| a.to_degrees().rem_euclid(360.0);
                            write!(
                                s,
                                "0\nARC\n8\n{layer}\n10\n{:.6}\n20\n{:.6}\n40\n{radius:.6}\n50\n{:.6}\n51\n{:.6}\n",
                                o[0],
                                o[1],
                                at(m - 0.5 * sweep),
                                at(m + 0.5 * sweep)
                            )
                        };
                    }
                    None => {
                        let _ = write!(s, "0\nPOLYLINE\n8\n{layer}\n66\n1\n70\n0\n");
                        for p in e.polyline(0.002 * self.thickness.min(5.0)) {
                            let p = flat(p);
                            let _ = write!(
                                s,
                                "0\nVERTEX\n8\n{layer}\n10\n{:.6}\n20\n{:.6}\n",
                                p[0], p[1]
                            );
                        }
                        let _ = write!(s, "0\nSEQEND\n8\n{layer}\n");
                    }
                }
            }
        }
        for b in &self.bends {
            let layer = if b.angle > 0.0 {
                "BEND_UP"
            } else {
                "BEND_DOWN"
            };
            for l in &b.lines {
                line(&mut s, flat(l[0]), flat(l[1]), layer);
            }
        }
        s.push_str("0\nENDSEC\n0\nEOF\n");
        s
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::boolean::boolean;
    use crate::primitives::{box_part, cylinder_part_in};
    use crate::profile::Profile;
    use crate::sheet::{Bend, Flange, SheetMetal};
    use nurbix_mesh::csg::BoolOp;

    fn flange(edge: usize, bends: &[(f64, f64)]) -> Flange {
        Flange {
            edge,
            bends: (bends.iter())
                .map(|&(angle, length)| Bend { angle, length })
                .collect(),
            inset: [0.0; 2],
        }
    }

    /// The face of `part` flat at the height `z`, looking up or down.
    fn level(part: &Part, z: f64, up: bool) -> usize {
        (part.faces.iter())
            .position(|f| match plain(f) {
                Some((Form::Plane(p), out)) => {
                    (p.o.z - z).abs() < 1e-9
                        && (p.z.z * if out { 1.0 } else { -1.0 } > 0.9) == up
                        && p.z.z.abs() > 0.999
                }
                _ => false,
            })
            .expect("a face at that height")
    }

    fn area(flat: &Unfolded) -> f64 {
        let mut sum = 0.0;
        for l in &flat.loops {
            let r = flat.points(l, 1e-4);
            sum += (0..r.len())
                .map(|i| (r[i], r[(i + 1) % r.len()]))
                .map(|(a, b)| 0.5 * (a[0] * b[1] - b[0] * a[1]))
                .sum::<f64>();
        }
        sum
    }

    /// From either side, whatever is bent up or down and however often, the pattern is the one
    /// the sheet metal body gives itself.
    #[test]
    fn a_sheet_metal_body_unfolds_to_its_own_flat_pattern() {
        let sheet = SheetMetal {
            flanges: vec![
                flange(0, &[(90.0, 20.0), (-60.0, 15.0)]),
                flange(1, &[(-90.0, 12.0)]),
                flange(2, &[(135.0, 18.0)]),
                flange(3, &[(30.0, 25.0), (90.0, 10.0)]),
            ],
            ..SheetMetal::default()
        };
        let own = sheet.flat().unwrap();
        let part = sheet.part().unwrap();
        for up in [false, true] {
            let z = if up { sheet.thickness } else { 0.0 };
            let flat = unfold(&part, level(&part, z, up), &BendRule::K(sheet.k_factor)).unwrap();
            assert!((flat.thickness - sheet.thickness).abs() < 1e-9);
            assert!((area(&flat) - own.area()).abs() < 1e-3, "{}", area(&flat));
            assert!(flat.left_out < 1e-3, "{}", flat.left_out);
            assert_eq!(flat.bends.len(), 6);
            // looked at from above a bend up is a bend towards the eye
            let mut angles: Vec<i64> = (flat.bends.iter())
                .map(|b| b.angle.round() as i64 * if up { 1 } else { -1 })
                .collect();
            angles.sort();
            assert_eq!(angles, [-90, -60, 30, 90, 90, 135]);
            for b in &flat.bends {
                assert!((b.radius - sheet.radius).abs() < 1e-9);
                let want = b.angle.abs().to_radians() * (2.0 + 0.44 * 1.5);
                assert!((b.allowance - want).abs() < 1e-9);
            }
            // every corner of its own pattern is one of this
            let points: Vec<Vec3> = (flat.loops[0].coedges.iter())
                .flat_map(|c| [c.edge.start, c.edge.end])
                .collect();
            for p in &own.outline {
                let q = Vec3::new(p[0], p[1], z);
                let near = points.iter().map(|p| (*p - q).length()).fold(9.0, f64::min);
                assert!(near < 1e-6, "{p:?} is {near} off");
            }
            let solid = flat.part().unwrap();
            let lined = flat.part_with_bends().unwrap();
            // the form it is given in by the body itself is the same
            let given = sheet.unfolded().unwrap();
            assert!((area(&given) - area(&flat)).abs() < 1e-3);
            assert_eq!(given.bends.len(), 6);
            let (a, b) = (
                given.part_with_bends().unwrap(),
                flat.part_with_bends().unwrap(),
            );
            assert_eq!(a.faces.len(), b.faces.len());
            // both faces fall into seven pieces
            assert_eq!(lined.faces.len(), solid.faces.len() + 12);
        }
    }

    /// Holes through flats and through a bend, a countersink, a pocket: cut, cut as wide as it
    /// goes through, and only marked.
    #[test]
    fn what_was_cut_since_is_in_the_pattern() {
        let sheet = SheetMetal {
            flanges: vec![flange(0, &[(90.0, 30.0)])],
            ..SheetMetal::default()
        };
        let mut part = sheet.part().unwrap();
        let up = Vec3::new(0.0, 0.0, 1.0);
        let tool = |x: f64, y: f64, z: f64, r: f64, h: f64| {
            cylinder_part_in(
                Frame::new(Vec3::new(x, y, z), up, Vec3::new(1.0, 0.0, 0.0)),
                r,
                h,
            )
        };
        // through the base; a pocket 0.5 deep; a counterbore over a hole
        for t in [
            tool(30.0, 30.0, -5.0, 4.0, 20.0),
            tool(60.0, 30.0, 1.0, 5.0, 9.0),
            tool(80.0, 30.0, -5.0, 2.0, 20.0),
            tool(80.0, 30.0, 0.8, 4.0, 9.0),
        ] {
            part = boolean(&part, &t, BoolOp::Subtract).unwrap();
        }
        let plain_area = sheet.flat().unwrap().area();
        let pi = std::f64::consts::PI;
        let top = level(&part, 1.5, true);
        let flat = unfold(&part, top, &BendRule::K(0.44)).unwrap();
        assert_eq!((flat.loops.len(), flat.marks.len()), (3, 2));
        let want = plain_area - pi * (16.0 + 4.0);
        assert!((area(&flat) - want).abs() < 0.01, "{} {want}", area(&flat));
        let dxf = flat.to_dxf();
        assert_eq!(dxf.matches("CIRCLE\n8\nOUTLINE").count(), 2);
        assert_eq!(dxf.matches("CIRCLE\n8\nFORM").count(), 2);
        assert_eq!(dxf.matches("BEND_UP").count(), 1);
        // a slot across the bend: its walls stand across the sheet, so its developed length is
        // that of the bend; the bend line is left in two stretches
        let slot = box_part(20.0, 12.0, 12.0)
            .transformed(&Xform::translation(Vec3::new(40.0, -8.0, -4.0)));
        let cut = boolean(&part, &slot, BoolOp::Subtract).unwrap();
        let top = level(&cut, 1.5, true);
        let flat = unfold(&cut, top, &BendRule::K(0.44)).unwrap();
        assert_eq!(flat.loops.len(), 4);
        assert_eq!(flat.bends.len(), 1);
        assert_eq!(flat.bends[0].lines.len(), 2);
        let long: f64 = (flat.bends[0].lines.iter())
            .map(|l| (l[1] - l[0]).length())
            .sum();
        assert!((long - 80.0).abs() < 1e-6, "{long}");
        let (plain, lined) = (flat.part().unwrap(), flat.part_with_bends().unwrap());
        // (the bend on both faces, the two marks on the one looked at)
        assert_eq!(lined.faces.len(), plain.faces.len() + 4);
    }

    /// A round hole drilled into a bend comes out as a smooth closed curve.
    #[test]
    fn a_hole_in_a_bend_is_rolled_out_with_it() {
        let sheet = SheetMetal {
            radius: 10.0,
            flanges: vec![flange(0, &[(90.0, 30.0)])],
            ..SheetMetal::default()
        };
        let part = sheet.part().unwrap();
        // square to the middle of the bend
        let axis = Vec3::new(50.0, 0.0, 11.5);
        let along = Vec3::new(0.0, -1.0, -1.0);
        let tool = cylinder_part_in(Frame::new(axis, along, Vec3::new(1.0, 0.0, 0.0)), 3.0, 40.0);
        let cut = boolean(&part, &tool, BoolOp::Subtract).unwrap();
        let flat = unfold(&cut, level(&cut, 1.5, true), &BendRule::K(0.5)).unwrap();
        assert_eq!(flat.loops.len(), 2);
        // on the inside (radius 10) the hole reaches over 2 asin(3 / 10), rolled out at 10.75
        let points = flat.points(&flat.loops[1], 1e-4);
        let wide = |k: usize| {
            let (lo, hi) = (points.iter()).fold((f64::MAX, f64::MIN), |(lo, hi), p| {
                (lo.min(p[k]), hi.max(p[k]))
            });
            hi - lo
        };
        let (short, long) = (wide(0).min(wide(1)), wide(0).max(wide(1)));
        let want = 2.0 * (0.3f64).asin() * 10.75;
        assert!((short - 6.0).abs() < 1e-3, "{short}");
        assert!((long - want).abs() < 1e-3, "{long} {want}");
        assert!(flat.part().is_ok());
    }

    /// A slit cone rolls out to a sector of a ring.
    #[test]
    fn a_slit_cone_is_a_sector() {
        use crate::profile::{revolve_local, Loop2, Seg2};
        // the wall of a funnel: 30 degrees to its axis, 2 thick, turned 300 degrees
        let (s, c) = (0.5f64, 0.75f64.sqrt());
        let at = |along: f64, out: f64| [along * s + out * c, along * c - out * s];
        let p = [at(50.0, 0.0), at(50.0, 2.0), at(120.0, 2.0), at(120.0, 0.0)];
        let segs = (0..4)
            .map(|i| Seg2::Line {
                a: p[i],
                b: p[(i + 1) % 4],
            })
            .collect();
        let profile = Profile {
            outer: Loop2 { segs },
            holes: Vec::new(),
        };
        let part = revolve_local(
            &profile,
            crate::profile::ProfileAxis::Y,
            300f64.to_radians(),
        )
        .unwrap();
        let outside = (part.faces.iter())
            .position(|f| matches!(plain(f), Some((Form::Cone { .. }, true))))
            .unwrap();
        let flat = unfold(&part, outside, &BendRule::K(0.5)).unwrap();
        // the middle layer is a cone of slant 50 to 120 more cot 30 = 1.732
        let more = 1.0 / (s / c);
        let (a, b) = (50.0 + more, 120.0 + more);
        let want = 0.5 * (300f64.to_radians() * 0.5) * (b * b - a * a);
        assert!((area(&flat) - want).abs() < 0.5, "{} {want}", area(&flat));
        assert!((flat.thickness - 2.0).abs() < 1e-9);
        assert!(flat.part().is_ok());
    }

    #[test]
    fn what_is_no_sheet_is_refused() {
        let k = BendRule::K(0.44);
        let block = box_part(20.0, 20.0, 20.0);
        // a block is a plate 20 thick
        assert!(unfold(&block, 0, &k).is_ok());
        let tube = boolean(
            &crate::primitives::cylinder_part(10.0, 30.0),
            &cylinder_part_in(
                Frame::new(
                    Vec3::new(0.0, 0.0, -5.0),
                    Vec3::new(0.0, 0.0, 1.0),
                    Vec3::new(1.0, 0.0, 0.0),
                ),
                8.0,
                50.0,
            ),
            BoolOp::Subtract,
        )
        .unwrap();
        let wall = (tube.faces.iter())
            .position(|f| matches!(plain(f), Some((Form::Cylinder { .. }, true))))
            .unwrap();
        assert_eq!(unfold(&tube, wall, &k).unwrap_err(), UnfoldError::Closed);
        let table = BendRule::Table(Arc::new(
            crate::bend_rule::BendTable::parse(
                "t",
                "thickness,radius,angle,k-factor\n3,2,90,0.4\n",
            )
            .unwrap(),
        ));
        let part = SheetMetal::default().part().unwrap();
        let top = level(&part, 1.5, true);
        assert!(matches!(
            unfold(&part, top, &table),
            Err(UnfoldError::Rule(RuleError::NotInTable { .. }))
        ));
    }
}
