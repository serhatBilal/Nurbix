//! What sketches and reference geometry lie on, so that they go along when it moves.
//!
//! A sketch that makes a body of its own can lie on a face of another body or on a reference
//! plane ([`Base`]). A reference plane or axis is kept with what it was made from
//! ([`Recipe`]): a plane a distance from another or turned about a line, the line of an edge
//! or of a round face; its number can follow parameters. [`follow`] brings all of them up to
//! date with the bodies as they are built, each by the motion of what it lies on, so it keeps
//! its place there. What is deleted is no longer followed: all stays where it last was.

use crate::derived::reseated;
use crate::model::{Body, BuiltCache, FaceRef, RefGeom, RefKind};
use crate::seat::{carried, motion, on_face, On};
use crate::sketch::{SketchData, SketchPlane};
use nurbix_brep::{Curve, EdgeRef, Frame, Part, Surface, Xform};
use nurbix_nurbs::Vec3;
use std::collections::HashMap;
use std::sync::Arc;

/// A plane: a point on it, its unit normal, a unit direction in it.
pub type Flat = [[f64; 3]; 3];
/// A line: a point on it, its unit direction.
pub type Line = [[f64; 3]; 2];

fn v3(a: [f64; 3]) -> Vec3 {
    Vec3::new(a[0], a[1], a[2])
}

fn a3(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

/// A flat face of a body that something lies on, as it last was.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Face {
    /// The body; none once it is gone.
    pub body: Option<u64>,
    /// The face and its plane, in the body's coordinates.
    pub on: On,
    /// Where the body was, by way of `to`.
    pub at: Xform,
    /// From the world into the coordinates of what lies on the face: they part when both are
    /// moved together, as the bodies of a component are.
    pub to: Xform,
}

/// What a sketch lies on. (One to a sketch: its size is no matter.)
#[allow(clippy::large_enum_variant)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Base {
    Face(Face),
    /// The reference plane with this number, and where it was.
    Plane {
        id: u64,
        was: Flat,
    },
}

/// The plane another is made from. (A handful of them in a project: their size is no matter.)
#[allow(clippy::large_enum_variant)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum PlaneOf {
    /// XY, XZ or YZ (in the order of `SketchPlane::ALL`).
    Main(usize),
    /// A face, and the plane it gave.
    Face(Face, Flat),
    /// Another reference plane.
    Ref(u64),
}

/// The line something is made along or about.
#[derive(Clone, Debug, PartialEq)]
pub enum LineOf {
    /// The X, Y or Z axis.
    Main(usize),
    /// A straight edge of a body, and its line as it last was.
    Edge {
        body: Option<u64>,
        edge: EdgeRef,
        was: Line,
    },
    /// The axis of a cylinder or cone of a body, as it last was.
    Round {
        body: Option<u64>,
        face: FaceRef,
        was: Line,
    },
    /// A reference axis.
    Ref(u64),
}

/// A number, by itself or as an expression of the parameters.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Size {
    pub value: f64,
    pub expr: String,
}

/// How a reference plane or axis is made.
#[derive(Clone, Debug, PartialEq)]
pub enum Recipe {
    /// A plane this far along another's normal.
    Offset(PlaneOf, Size),
    /// A plane turned about a line, in degrees.
    Turned(PlaneOf, LineOf, Size),
    Axis(LineOf),
}

/// The bodies as they are and what is built of them.
struct Scene<'a> {
    bodies: &'a [Body],
    cache: &'a BuiltCache,
}

impl Scene<'_> {
    /// Body `id` with its solid; none while it is not there, or not built as it now is.
    fn body(&self, id: Option<u64>) -> Option<(&Body, &Arc<Part>)> {
        let b = self.bodies.iter().find(|b| Some(b.id) == id)?;
        Some((b, self.cache.current(b)?.part.as_ref()?))
    }
}

impl Face {
    /// Face `index` of `b`, whose solid is `part`; none when it is not flat.
    pub fn of(b: &Body, part: &Part, index: usize) -> Option<Face> {
        Some(Face {
            body: Some(b.id),
            on: on_face(part, index, &Xform::IDENTITY)?,
            at: b.world_xform(),
            to: Xform::IDENTITY,
        })
    }

    /// How the face has moved since (in the coordinates of what lies on it), for what lies about the point `about`; and
    /// the face as it is now. None while it is where it was.
    fn moved(&self, scene: &Scene, about: Vec3) -> Option<(Xform, Face)> {
        let (b, part) = scene.body(self.body)?;
        let (back, at) = (self.at.inverse(), b.world_xform().then(&self.to));
        let own = motion(&self.on, back.point(about), &Xform::IDENTITY, part);
        if own.is_none() && crate::derived::near(&at, &self.at) {
            return None;
        }
        let (m, on) = match own {
            Some((m, o, n)) => {
                let on = On {
                    origin: a3(o),
                    normal: a3(n),
                    ..self.on
                };
                (m, on)
            }
            None => (Xform::IDENTITY, self.on),
        };
        let now = Face { at, on, ..*self };
        Some((back.then(&m).then(&at), now))
    }
}

/// The plane `p` taken along by `m`.
fn along(p: &Flat, m: &Xform) -> Flat {
    [
        a3(m.point(v3(p[0]))),
        a3(m.dir(v3(p[1]))),
        a3(m.dir(v3(p[2]))),
    ]
}

fn frame(p: &Flat) -> Frame {
    Frame::new(v3(p[0]), v3(p[1]), v3(p[2]))
}

/// The plane of a sketch or a reference.
pub fn flat(p: &SketchPlane) -> Flat {
    let f = p.frame();
    [a3(f.o), a3(f.z), a3(f.x)]
}

/// Whether two references are one as far as numbers go.
fn same(a: &RefKind, b: &RefKind) -> bool {
    let list = |k: &RefKind| match *k {
        RefKind::Plane { origin, normal, x } => [origin, normal, x],
        RefKind::Axis { point, dir } => [point, dir, [0.0; 3]],
        RefKind::Point(p) => [p, [0.0; 3], [0.0; 3]],
    };
    let (la, lb) = (list(a), list(b));
    let size = la[0].iter().fold(1.0f64, |m, x| m.max(x.abs()));
    std::mem::discriminant(a) == std::mem::discriminant(b)
        && la
            .iter()
            .flatten()
            .zip(lb.iter().flatten())
            .all(|(x, y)| (x - y).abs() <= 1e-12 * size)
}

/// Reference `id`.
pub fn reference(refs: &[RefGeom], id: u64) -> Option<&RefGeom> {
    refs.iter().find(|r| r.id == id)
}

impl PlaneOf {
    /// The plane as it is now (what it follows brought up to date); where that is not to be
    /// had, as it last was.
    fn now(&mut self, scene: &Scene, refs: &[RefGeom]) -> Option<Flat> {
        match self {
            PlaneOf::Main(k) => SketchPlane::ALL.get(*k).map(flat),
            PlaneOf::Face(f, p) => {
                if let Some((m, now)) = f.moved(scene, v3(p[0])) {
                    *f = now;
                    *p = along(p, &m);
                }
                Some(*p)
            }
            PlaneOf::Ref(id) => match reference(refs, *id)?.kind {
                RefKind::Plane { origin, normal, x } => Some([origin, normal, x]),
                _ => None,
            },
        }
    }
}

/// The line of a straight edge of `part`.
pub fn edge_line(part: &Part, index: usize) -> Option<(Vec3, Vec3)> {
    let e = part.edges().into_iter().nth(index)?;
    let d = e.end - e.start;
    let l = d.length();
    (matches!(e.curve, Curve::Line { .. }) && l > 0.0).then(|| (e.start, d * (1.0 / l)))
}

/// The axis of a cylinder or cone of `part`.
pub fn round_axis(part: &Part, index: usize) -> Option<(Vec3, Vec3)> {
    match &part.faces.get(index)?.surface {
        Surface::Cylinder { frame, .. } | Surface::Cone { frame, .. } => Some((frame.o, frame.z)),
        _ => None,
    }
}

impl LineOf {
    fn now(&mut self, scene: &Scene, refs: &[RefGeom]) -> Option<Line> {
        let (body, was) = match self {
            LineOf::Main(k) => {
                let mut d = [0.0; 3];
                *d.get_mut(*k)? = 1.0;
                return Some([[0.0; 3], d]);
            }
            LineOf::Ref(id) => {
                return match reference(refs, *id)?.kind {
                    RefKind::Axis { point, dir } => Some([point, dir]),
                    _ => None,
                }
            }
            LineOf::Edge { body, was, .. } | LineOf::Round { body, was, .. } => (*body, *was),
        };
        let found = scene.body(body).and_then(|(b, part)| {
            let (p, d) = match self {
                LineOf::Edge { edge, .. } => edge_line(part, edge.resolve(part)?)?,
                LineOf::Round { face, .. } => round_axis(part, face.resolve(part)?)?,
                _ => return None,
            };
            let at = b.world_xform();
            let (p, d) = (at.point(p), at.dir(d));
            let d = d * (1.0 / d.length());
            // (the point on it stays as near as it can to where it was, and the line runs on
            // the same way)
            let (q, e) = (v3(was[0]), v3(was[1]));
            let d = if d.dot(e) < 0.0 { d * -1.0 } else { d };
            Some([a3(p + d * (q - p).dot(d)), a3(d)])
        });
        if let (Some(now), LineOf::Edge { was, .. } | LineOf::Round { was, .. }) = (found, self) {
            *was = now;
        }
        Some(found.unwrap_or(was))
    }
}

impl Size {
    /// The number, its expression worked out (as it last was where that fails).
    fn now(&mut self, vars: &HashMap<String, f64>) -> f64 {
        if !self.expr.trim().is_empty() {
            if let Some(v) = crate::expr::eval(&self.expr, vars)
                .ok()
                .filter(|v| v.is_finite())
            {
                self.value = v;
            }
        }
        self.value
    }
}

impl Recipe {
    fn plane(&self) -> Option<&PlaneOf> {
        match self {
            Recipe::Offset(p, _) | Recipe::Turned(p, ..) => Some(p),
            Recipe::Axis(_) => None,
        }
    }

    fn line(&self) -> Option<&LineOf> {
        match self {
            Recipe::Turned(_, l, _) | Recipe::Axis(l) => Some(l),
            Recipe::Offset(..) => None,
        }
    }

    pub fn size_mut(&mut self) -> Option<&mut Size> {
        match self {
            Recipe::Offset(_, s) | Recipe::Turned(_, _, s) => Some(s),
            Recipe::Axis(_) => None,
        }
    }

    /// What it is a recipe for, as things are now.
    fn make(
        &mut self,
        scene: &Scene,
        refs: &[RefGeom],
        vars: &HashMap<String, f64>,
    ) -> Option<RefKind> {
        match self {
            Recipe::Offset(p, d) => {
                let [o, n, x] = p.now(scene, refs)?.map(v3);
                RefKind::offset_plane(o, n, x, d.now(vars))
            }
            Recipe::Turned(p, l, a) => {
                let [_, n, x] = p.now(scene, refs)?.map(v3);
                let [q, d] = l.now(scene, refs)?.map(v3);
                RefKind::turned_plane(n, x, q, d, a.now(vars))
            }
            Recipe::Axis(l) => {
                let [p, d] = l.now(scene, refs)?.map(v3);
                RefKind::axis_through(p, p + d)
            }
        }
    }

    /// The first making, from the bodies as they are.
    pub fn first(
        &mut self,
        bodies: &[Body],
        cache: &BuiltCache,
        refs: &[RefGeom],
        vars: &HashMap<String, f64>,
    ) -> Option<RefKind> {
        self.make(&Scene { bodies, cache }, refs, vars)
    }

    /// The reference it is made from itself, if any.
    fn refs(&self) -> impl Iterator<Item = u64> {
        let p = match self.plane() {
            Some(PlaneOf::Ref(id)) => Some(*id),
            _ => None,
        };
        let l = match self.line() {
            Some(LineOf::Ref(id)) => Some(*id),
            _ => None,
        };
        p.into_iter().chain(l)
    }

    /// The numbers of the bodies it hangs on, to change.
    pub fn bodies_mut(&mut self) -> impl Iterator<Item = &mut Option<u64>> {
        let (p, l) = match self {
            Recipe::Offset(p, _) => (Some(p), None),
            Recipe::Turned(p, l, _) => (Some(p), Some(l)),
            Recipe::Axis(l) => (None, Some(l)),
        };
        let p = p.and_then(|p| match p {
            PlaneOf::Face(f, _) => Some(&mut f.body),
            _ => None,
        });
        let l = l.and_then(|l| match l {
            LineOf::Edge { body, .. } | LineOf::Round { body, .. } => Some(body),
            _ => None,
        });
        p.into_iter().chain(l)
    }
}

/// Whether reference `id` is made, through any number of others, from `from` (or is it).
pub fn made_from(refs: &[RefGeom], id: u64, from: u64) -> bool {
    let (mut stack, mut seen) = (vec![id], Vec::new());
    while let Some(at) = stack.pop() {
        if at == from {
            return true;
        }
        if !seen.contains(&at) {
            seen.push(at);
            let recipe = reference(refs, at).and_then(|r| r.from.as_ref());
            stack.extend(recipe.into_iter().flat_map(Recipe::refs));
        }
    }
    false
}

/// A sketch where what it lies on is now; `None` while that is where it was.
fn settled(data: &SketchData, scene: &Scene, refs: &[RefGeom]) -> Option<SketchData> {
    let (m, base) = match data.base? {
        Base::Face(f) => {
            let (m, now) = f.moved(scene, data.plane.frame().o)?;
            (m, Base::Face(now))
        }
        Base::Plane { id, was } => {
            let kind = reference(refs, id)?.kind;
            let RefKind::Plane { origin, normal, x } = kind else {
                return None;
            };
            let [o, n, u] = was;
            let old = RefKind::Plane {
                origin: o,
                normal: n,
                x: u,
            };
            if same(&kind, &old) {
                return None;
            }
            let now = [origin, normal, x];
            let m = Xform::from_frames(&frame(&was), &frame(&now));
            (m, Base::Plane { id, was: now })
        }
    };
    let mut d = data.clone();
    d.plane = carried(&d.plane, &m);
    d.base = Some(base);
    Some(d)
}

/// Brings the reference geometry, then the sketches lying on it and on faces of other bodies,
/// up to date; a body whose sketch moved gets a new revision from `rev`. Whether anything
/// moved. (What hangs on a body moved here comes up to date when that is built.)
pub fn follow(
    bodies: &mut [Body],
    refs: &mut [RefGeom],
    cache: &BuiltCache,
    vars: &HashMap<String, f64>,
    mut rev: impl FnMut() -> u64,
) -> bool {
    let scene = Scene { bodies, cache };
    let mut any = false;
    // (one may be made from another further down the list)
    for _ in 0..=refs.len() {
        let mut moved = false;
        for i in 0..refs.len() {
            let Some(mut from) = refs[i].from.clone() else {
                continue;
            };
            let kind = from.make(&scene, refs, vars);
            if refs[i].from.as_ref() != Some(&from) {
                refs[i].from = Some(from);
            }
            if let Some(kind) = kind.filter(|k| !same(k, &refs[i].kind)) {
                refs[i].kind = kind;
                moved = true;
            }
        }
        any |= moved;
        if !moved {
            break;
        }
    }
    let settle = |d: &SketchData| settled(d, &scene, refs);
    let new: Vec<(usize, crate::model::Geometry)> = bodies
        .iter()
        .enumerate()
        .filter_map(|(i, b)| Some((i, reseated(&b.geom, &settle)?)))
        .collect();
    for (i, geom) in new {
        bodies[i].geom = geom;
        bodies[i].rev = rev();
        any = true;
    }
    any
}

/// What hung on body `old` hangs on body `new`, which `old` went into.
pub fn hand_over(refs: &mut [RefGeom], old: u64, new: u64) {
    for from in refs.iter_mut().filter_map(|r| r.from.as_mut()) {
        for b in from.bodies_mut().filter(|b| **b == Some(old)) {
            *b = Some(new);
        }
    }
}

/// Takes reference `id` away; what lay on it stays where it is.
pub fn remove(bodies: &mut [Body], refs: &mut Vec<RefGeom>, id: u64) {
    refs.retain(|r| r.id != id);
    for r in refs.iter_mut() {
        if r.from.as_ref().is_some_and(|f| f.refs().any(|x| x == id)) {
            r.from = None;
        }
    }
    for b in bodies {
        let loose = reseated(&b.geom, &|d| {
            matches!(d.base, Some(Base::Plane { id: on, .. }) if on == id).then(|| SketchData {
                base: None,
                ..d.clone()
            })
        });
        if let Some(g) = loose {
            b.geom = g;
        }
    }
}

/// The reference planes the sketches of `g` lie on.
pub fn planes_under(g: &crate::model::Geometry) -> Vec<u64> {
    let found = std::cell::RefCell::new(Vec::new());
    reseated(g, &|d| {
        if let Some(Base::Plane { id, .. }) = d.base {
            found.borrow_mut().push(id);
        }
        None
    });
    found.into_inner()
}

/// A number for a new reference.
pub fn new_id(refs: &[RefGeom]) -> u64 {
    refs.iter().map(|r| r.id).max().unwrap_or(0) + 1
}

/// A name for a new reference: `word` and the first number past those in use.
pub fn new_name(refs: &[RefGeom], word: &str) -> String {
    let used = refs
        .iter()
        .filter_map(|r| r.name.strip_prefix(word)?.trim().parse::<u32>().ok())
        .max();
    format!("{word} {}", used.unwrap_or(0) + 1)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::{refresh_cache, Geometry, Operand};
    use crate::sketch::SketchOp;
    use nurbix_mesh::csg::BoolOp;

    /// A project without its window.
    #[derive(Default)]
    struct Shop {
        bodies: Vec<Body>,
        refs: Vec<RefGeom>,
        cache: BuiltCache,
        vars: HashMap<String, f64>,
        rev: u64,
    }

    impl Shop {
        fn add(&mut self, geom: Geometry) -> u64 {
            self.rev += 1;
            let id = self.bodies.iter().map(|b| b.id).max().unwrap_or(0) + 1;
            self.bodies.push(Body {
                id,
                name: format!("b{id}"),
                geom,
                xf: Xform::IDENTITY,
                rot: [0.0; 3],
                pos: [0.0; 3],
                color: [0.5; 3],
                density: 1.0,
                mates: Vec::new(),
                visible: true,
                rev: self.rev,
                tail: Default::default(),
                used: false,
                callouts: Vec::new(),
                member: None,
            });
            self.settle();
            id
        }

        fn body(&mut self, id: u64) -> &mut Body {
            self.bodies.iter_mut().find(|b| b.id == id).unwrap()
        }

        fn change(&mut self, id: u64, geom: Geometry) {
            self.rev += 1;
            let rev = self.rev;
            let b = self.body(id);
            (b.geom, b.rev) = (geom, rev);
            self.settle();
        }

        /// As the app does, frame after frame; how many it took.
        fn settle(&mut self) -> usize {
            for n in 0..40 {
                refresh_cache(&self.bodies, &mut self.cache);
                let rev = &mut self.rev;
                let next = || {
                    *rev += 1;
                    *rev
                };
                if !follow(
                    &mut self.bodies,
                    &mut self.refs,
                    &self.cache,
                    &self.vars,
                    next,
                ) {
                    return n;
                }
            }
            40
        }

        fn part(&self, id: u64) -> Arc<Part> {
            self.cache.get(id).unwrap().part.clone().unwrap()
        }

        /// The flat face of body `id` farthest along `n` (in the body's coordinates).
        fn facing(&self, id: u64, n: [f64; 3]) -> Face {
            let part = self.part(id);
            let b = self.bodies.iter().find(|b| b.id == id).unwrap();
            (0..part.faces.len())
                .filter_map(|i| Face::of(b, &part, i))
                .filter(|f| v3(f.on.normal).dot(v3(n)) > 0.9)
                .max_by(|a, b| {
                    let along = |f: &Face| v3(f.on.origin).dot(v3(n));
                    along(a).total_cmp(&along(b))
                })
                .unwrap()
        }

        fn refer(&mut self, mut from: Recipe) -> u64 {
            let kind = from
                .first(&self.bodies, &self.cache, &self.refs, &self.vars)
                .unwrap();
            let id = new_id(&self.refs);
            self.refs.push(RefGeom {
                id,
                name: new_name(&self.refs, "Plane"),
                kind,
                visible: true,
                from: Some(from),
            });
            id
        }

        fn bounds(&self, id: u64) -> (Vec3, Vec3) {
            let b = self.bodies.iter().find(|b| b.id == id).unwrap();
            let part = self.part(id).transformed(&b.world_xform());
            part.bounds().unwrap()
        }
    }

    const UP: [f64; 3] = [0.0, 0.0, 1.0];

    fn block(sx: f64, sy: f64, sz: f64) -> Geometry {
        Geometry::Box { sx, sy, sz }
    }

    /// A pin of radius 3 and length 5 about (12, 9) of the plane.
    fn pin(plane: Flat, base: Base) -> Geometry {
        let [origin, normal, x] = plane;
        let mut d = SketchData::new(SketchPlane::Custom { origin, normal, x });
        let c = d.sk.add_point(12.0, 9.0);
        d.sk.add_circle(c, 3.0);
        d.base = Some(base);
        Geometry::Sketch {
            data: Arc::new(d),
            op: SketchOp::Extrude { depth: 5.0 },
        }
    }

    fn close(got: Vec3, want: [f64; 3]) {
        assert!((got - v3(want)).length() < 1e-6, "{got:?}, not {want:?}");
    }

    fn size(value: f64, expr: &str) -> Size {
        Size {
            value,
            expr: expr.into(),
        }
    }

    #[test]
    fn a_body_sketched_on_anothers_face_goes_with_it() {
        let mut s = Shop::default();
        let a = s.add(block(40.0, 30.0, 10.0));
        let top = s.facing(a, UP);
        let flat = [[0.0, 0.0, 10.0], UP, [1.0, 0.0, 0.0]];
        let p = s.add(pin(flat, Base::Face(top)));
        close(s.bounds(p).0, [9.0, 6.0, 10.0]);
        // the block thicker
        s.change(a, block(40.0, 30.0, 25.0));
        close(s.bounds(p).0, [9.0, 6.0, 25.0]);
        // moved along the face too, and stood on its side
        s.body(a).pos = [100.0, 0.0, 0.0];
        assert!(s.settle() > 0);
        close(s.bounds(p).0, [109.0, 6.0, 25.0]);
        s.body(a).rot = [90.0, 0.0, 0.0];
        s.settle();
        let (lo, hi) = s.bounds(p);
        close(lo, [109.0, -30.0, 6.0]);
        close(hi, [115.0, -25.0, 12.0]);
        // still, it is left alone
        assert_eq!(s.settle(), 0);
        // a pin moved by hand keeps its distance
        s.body(a).rot = [0.0; 3];
        s.settle();
        s.body(p).pos = [0.0, 0.0, 2.0];
        assert_eq!(s.settle(), 0);
        s.change(a, block(40.0, 30.0, 30.0));
        close(s.bounds(p).0, [109.0, 6.0, 32.0]);
        // and stays when the block goes
        s.bodies.retain(|b| b.id != a);
        assert_eq!(s.settle(), 0);
        close(s.bounds(p).0, [109.0, 6.0, 32.0]);
    }

    #[test]
    fn planes_are_made_again_from_faces_edges_and_parameters() {
        let mut s = Shop::default();
        s.vars.insert("gap".into(), 6.0);
        let a = s.add(block(40.0, 30.0, 10.0));
        let top = s.facing(a, UP);
        let flat = [[0.0, 0.0, 10.0], UP, [1.0, 0.0, 0.0]];
        let above = s.refer(Recipe::Offset(
            PlaneOf::Face(top, flat),
            size(0.0, "gap / 2"),
        ));
        // a second plane from the first, listed before it
        let far = s.refer(Recipe::Offset(PlaneOf::Ref(above), size(4.0, "")));
        s.refs.reverse();
        assert!(made_from(&s.refs, far, above) && !made_from(&s.refs, above, far));
        let plane = |s: &Shop, id: u64| match reference(&s.refs, id).unwrap().kind {
            RefKind::Plane { origin, normal, x } => [origin, normal, x],
            _ => panic!("a plane"),
        };
        let was = plane(&s, far);
        close(v3(was[0]), [0.0, 0.0, 17.0]);
        let p = s.add(pin(was, Base::Plane { id: far, was }));
        assert_eq!(planes_under(&s.bodies[1].geom), [far]);
        s.change(a, block(40.0, 30.0, 20.0));
        close(s.bounds(p).0, [9.0, 6.0, 27.0]);
        s.vars.insert("gap".into(), 10.0);
        s.settle();
        close(s.bounds(p).0, [9.0, 6.0, 29.0]);
        // turned about an edge of the block that moves out
        let part = s.part(a);
        let edge = (0..part.edges().len())
            .find(|&i| {
                edge_line(&part, i).is_some_and(|(q, d)| {
                    d.y.abs() > 0.9 && (q.x - 40.0).abs() < 1e-9 && (q.z - 20.0).abs() < 1e-9
                })
            })
            .unwrap();
        let (q, d) = edge_line(&part, edge).unwrap();
        let line = LineOf::Edge {
            body: Some(a),
            edge: EdgeRef::of(&part, edge),
            was: [a3(q), a3(d)],
        };
        let turned = s.refer(Recipe::Turned(PlaneOf::Main(0), line, size(90.0, "")));
        assert!((plane(&s, turned)[1][0].abs() - 1.0).abs() < 1e-9);
        assert!((plane(&s, turned)[0][0] - 40.0).abs() < 1e-9);
        s.change(a, block(55.0, 30.0, 20.0));
        assert!((plane(&s, turned)[0][0] - 55.0).abs() < 1e-9);
        // a plane taken away leaves the pin and the plane made from it where they are
        let here = s.bounds(p).0;
        remove(&mut s.bodies, &mut s.refs, above);
        s.change(a, block(55.0, 30.0, 50.0));
        close(s.bounds(p).0, a3(here));
        assert!(reference(&s.refs, far).unwrap().from.is_none());
        assert_eq!(new_name(&s.refs, "Plane"), "Plane 4");
    }

    #[test]
    fn a_boss_from_a_plane_over_the_body_it_joins() {
        // the plane is made from the block's top, the pin on it joined to the block: plane and
        // pin go with the top of the joined body, and do not chase each other
        let mut s = Shop::default();
        let a = s.add(block(40.0, 30.0, 10.0));
        let top = s.facing(a, UP);
        let flat = [[0.0, 0.0, 10.0], UP, [1.0, 0.0, 0.0]];
        let id = s.refer(Recipe::Offset(PlaneOf::Face(top, flat), size(-2.0, "")));
        let was = [[0.0, 0.0, 8.0], UP, [1.0, 0.0, 0.0]];
        let tool = pin(was, Base::Plane { id, was });
        let whole = |h: f64, tool: Geometry| {
            let op = |geom| {
                Arc::new(Operand {
                    geom,
                    xf: Xform::IDENTITY,
                })
            };
            Geometry::Boolean {
                a: op(block(40.0, 30.0, h)),
                b: op(tool),
                op: BoolOp::Union,
            }
        };
        let m = s.add(whole(10.0, tool.clone()));
        hand_over(&mut s.refs, a, m);
        assert_eq!(s.settle(), 0);
        close(s.bounds(m).1, [40.0, 30.0, 13.0]);
        let Geometry::Boolean { b, .. } = &s.body(m).geom else {
            panic!("joined")
        };
        let now = b.geom.clone();
        s.change(m, whole(18.0, now));
        assert!(s.settle() < 5);
        close(s.bounds(m).1, [40.0, 30.0, 21.0]);
        // a pin drawn on the face itself lies on the face of the body it joins
        let on = pin(flat, Base::Face(top));
        let joined = crate::derived::joined(&on, a).unwrap();
        let Geometry::Sketch { data, .. } = &joined else {
            panic!("a sketch")
        };
        assert!(data.base.is_none() && data.on.is_some());
        let m = s.add(whole(33.0, joined.clone()));
        close(s.bounds(m).1, [40.0, 30.0, 38.0]);
    }

    #[test]
    fn places_are_saved_and_a_body_gone_is_followed_no_more() {
        let mut s = Shop::default();
        let a = s.add(block(40.0, 30.0, 10.0));
        let top = s.facing(a, UP);
        let flat = [[0.0, 0.0, 10.0], UP, [1.0, 0.0, 0.0]];
        let id = s.refer(Recipe::Offset(PlaneOf::Face(top, flat), size(5.0, "")));
        let was = [[0.0, 0.0, 15.0], UP, [1.0, 0.0, 0.0]];
        s.add(pin(flat, Base::Face(top)));
        s.add(pin(was, Base::Plane { id, was }));
        let again = |s: &Shop, bodies: &[Body]| {
            let set = crate::doc::Settings {
                references: s.refs.clone(),
                ..Default::default()
            };
            let text = crate::doc::save_project(bodies, &set);
            let (bodies, set) = crate::doc::load_project(&text, 100).unwrap();
            let mut t = Shop {
                bodies: bodies.to_vec(),
                refs: set.references,
                rev: 1000,
                ..Default::default()
            };
            assert_eq!(t.settle(), 0);
            t
        };
        let mut t = again(&s, &s.bodies);
        t.change(a, block(40.0, 30.0, 22.0));
        close(t.bounds(2).0, [9.0, 6.0, 22.0]);
        close(t.bounds(3).0, [9.0, 6.0, 27.0]);
        // saved without the block, a new body under its number is not taken for it
        let mut t = again(&s, &s.bodies[1..]);
        t.bodies[0].id = 7;
        t.bodies[1].id = 8;
        t.body(7).rev = 7000;
        t.body(8).rev = 8000;
        t.bodies.insert(0, s.bodies[0].clone());
        t.settle();
        t.change(a, block(40.0, 30.0, 22.0));
        close(t.bounds(7).0, [9.0, 6.0, 10.0]);
        close(t.bounds(8).0, [9.0, 6.0, 15.0]);
    }
}
