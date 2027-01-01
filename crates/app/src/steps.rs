//! The steps of a body's history as things that come and go: taken out, moved earlier, left
//! out by a member of a family. Faces are named after the step that made them
//! (`nurbix_brep::naming`: `2.t.0.f1` is of step 2), so where the steps are numbered anew,
//! what holds to their faces and edges is told their new names: the steps after them,
//! dimensions, tolerances, and other bodies made from this one.

use crate::derived::{Carried, Curve, Make, MirrorPlane, Wires};
use crate::doc::Settings;
use crate::model::{evaluated, Aside, Body, FaceEdit, FaceRef, Geometry, Operand, PlaneRef};
use crate::params::line_len;
use crate::place::{Base, LineOf, PlaneOf, Recipe};
use crate::seat::End;
use nurbix_brep::naming::name_hash;
use nurbix_brep::{EdgeRef, Xform};
use nurbix_mesh::drawing::placed::On as Held;
use std::collections::HashMap;
use std::sync::Arc;

/// What a step is made on; none for a body's first.
pub fn under(g: &Geometry) -> Option<&Arc<Operand>> {
    crate::derived::operands(g).into_iter().next()
}

/// The step `g` made on `base` instead.
fn onto(g: &Geometry, base: Arc<Operand>) -> Geometry {
    let mut out = g.clone();
    if let Some(o) = crate::derived::operands_mut(&mut out).into_iter().next() {
        *o = base;
    }
    out
}

/// The step `g` left out: it stays in its place, and passes on what it is made on. `for_good`
/// when nothing puts it back.
pub fn left_out(g: &Geometry, for_good: bool) -> Option<Geometry> {
    let base = under(g)?.clone();
    // (what it would be made on is under it: not kept twice)
    let nothing = Arc::new(Operand {
        geom: Geometry::Sphere { r: 1.0 },
        xf: base.xf,
    });
    Some(Geometry::FaceEdit {
        base,
        edit: FaceEdit::LeftOut {
            step: Aside(Arc::new(onto(g, nothing))),
            for_good,
        },
    })
}

/// `g` with the steps `out` tells left out and the others of those left out before put back;
/// `None` where that changes nothing.
fn with_out(g: &Geometry, out: &dyn Fn(usize) -> bool) -> Option<Geometry> {
    let base = under(g)?;
    let k = line_len(g) - 1;
    let below =
        with_out(&base.geom, out).map(|geom| onto(g, Arc::new(Operand { geom, xf: base.xf })));
    let now = below.as_ref().unwrap_or(g);
    let own = match now {
        Geometry::FaceEdit {
            base,
            edit: FaceEdit::LeftOut { step, for_good },
        } => (!for_good && !out(k)).then(|| onto(&step.0, base.clone())),
        _ if out(k) => left_out(now, false),
        _ => None,
    };
    own.or(below)
}

/// The places of the steps left out of `g` (its first is 0) that can be put back.
pub fn out_of(g: &Geometry) -> Vec<usize> {
    let mut out = Vec::new();
    let (mut at, mut k) = (Some(g), line_len(g));
    while let Some(g) = at {
        k -= 1;
        if let Geometry::FaceEdit {
            edit: FaceEdit::LeftOut {
                for_good: false, ..
            },
            ..
        } = g
        {
            out.push(k);
        }
        at = under(g).map(|o| &o.geom);
    }
    out.reverse();
    out
}

/// Leaves the steps at the places `skip` out of `g` and puts the others back; `None` when that
/// is how it is. (The first step always stays.)
pub fn leave_out(g: &Geometry, skip: &[usize]) -> Option<Geometry> {
    with_out(g, &|k| skip.contains(&k))
}

/// The steps left out of `g` out of it for good; `None` when there are none.
pub fn sealed(g: &Geometry) -> Option<Geometry> {
    let base = under(g)?;
    let below = sealed(&base.geom).map(|geom| onto(g, Arc::new(Operand { geom, xf: base.xf })));
    match below.as_ref().unwrap_or(g) {
        Geometry::FaceEdit {
            base,
            edit:
                FaceEdit::LeftOut {
                    step,
                    for_good: false,
                },
        } => Some(Geometry::FaceEdit {
            base: base.clone(),
            edit: FaceEdit::LeftOut {
                step: step.clone(),
                for_good: true,
            },
        }),
        _ => below,
    }
}

/// `g` without its step `k` (its first is 0 and stays), and without the patterns of that step.
#[derive(Debug)]
pub struct Without {
    pub geom: Geometry,
    /// Where `geom` lies in the coordinates `g` had.
    pub xf: Xform,
    /// The steps gone, first to last.
    pub gone: Vec<u32>,
}

pub fn without(g: &Geometry, k: usize) -> Option<Without> {
    let base = under(g)?;
    let top = line_len(g) - 1;
    if k == 0 || k > top {
        return None;
    }
    if k == top {
        return Some(Without {
            geom: base.geom.clone(),
            xf: base.xf,
            gone: vec![k as u32],
        });
    }
    let mut below = without(&base.geom, k)?;
    below.xf = below.xf.then(&base.xf);
    let mut now = g.clone();
    let step = match &mut now {
        Geometry::FaceEdit {
            edit: FaceEdit::LeftOut { step, .. },
            ..
        } if matches!(*step.0, Geometry::Pattern { .. }) => Arc::make_mut(&mut step.0),
        g => g,
    };
    if let Geometry::Pattern { how, .. } = step {
        let gone = &below.gone;
        let now = |s: u32| {
            let before = gone.iter().filter(|x| **x < s).count() as u32;
            (!gone.contains(&s)).then_some(s - before)
        };
        let Some(left) = how.reseeded(now) else {
            below.gone.push(top as u32);
            return Some(below);
        };
        *how = left;
    }
    Some(Without {
        geom: onto(
            &now,
            Arc::new(Operand {
                geom: below.geom,
                xf: below.xf,
            }),
        ),
        xf: Xform::IDENTITY,
        gone: below.gone,
    })
}

/// What becomes of a body's history.
#[derive(Clone, Copy, Debug)]
pub enum How {
    /// The step taken out.
    Remove(usize),
    /// The step moved before the one before it.
    Raise(usize),
}

/// Changes the history of body `id`, which gets revision `rev`, and tells everything that
/// goes by its steps: bindings, families, and what holds to its faces and edges. Whether
/// that could be done.
pub fn change(bodies: &mut [Body], s: &mut Settings, id: u64, rev: u64, how: How) -> bool {
    let Some(i) = bodies.iter().position(|b| b.id == id) else {
        return false;
    };
    // (what is rolled back is part of it)
    let mut b = bodies[i].clone();
    let active = line_len(&b.geom);
    crate::model::roll_to(&mut b, usize::MAX);
    let was = b.geom.clone();
    let (geom, xf, gone) = match how {
        How::Remove(k) => match without(&was, k) {
            Some(w) => (w.geom, w.xf, w.gone),
            None => return false,
        },
        How::Raise(k) => match crate::model::move_feature_up(&was, k) {
            Some(g) => (g, Xform::IDENTITY, Vec::new()),
            None => return false,
        },
    };
    let now = |i: u32| match how {
        How::Remove(_) if gone.contains(&i) => None,
        How::Remove(_) => Some(i - gone.iter().filter(|g| **g < i).count() as u32),
        How::Raise(k) => Some(match i as usize {
            i if i == k => k - 1,
            i if i + 1 == k => k,
            i => i,
        } as u32),
    };
    let names = Names::new(&was, &now);
    b.geom = names.line(&geom).unwrap_or(geom);
    if xf != Xform::IDENTITY {
        b.xf = xf.then(&b.xf);
        b.callouts = crate::callout::moved(&b.callouts, &xf.inverse());
    }
    let left = (0..active as u32).filter(|i| now(*i).is_some()).count();
    crate::model::roll_to(&mut b, left);
    b.rev = rev;
    bodies[i] = b;
    crate::params::remap(&mut s.bindings, id, now);
    let ids = crate::assembly::alike(bodies, id);
    for c in &mut s.configurations {
        c.suppressed.retain_mut(|(of, k)| {
            if !ids.contains(of) {
                return true;
            }
            let to = now(*k as u32);
            *k = to.map_or(*k, |k| k as usize);
            to.is_some()
        });
    }
    names.told(bodies, s, &ids);
    true
}

/// New names for faces, by the hashes references hold.
struct Names(HashMap<u64, u64>);

/// Something a feature holds to.
enum Hold<'a> {
    Edge(&'a mut EdgeRef),
    Face(&'a mut FaceRef),
}

impl Names {
    /// For the faces of `was` and of all it is made on, its step `i` now `now(i)`.
    fn new(was: &Geometry, now: &dyn Fn(u32) -> Option<u32>) -> Names {
        let mut all = HashMap::new();
        let mut part = was.part();
        let mut at = was;
        loop {
            for name in part.iter().flat_map(|p| &p.names) {
                let Some((step, rest)) = name.split_once('.') else {
                    continue;
                };
                let Ok(i) = step.parse::<u32>() else {
                    continue;
                };
                let to = match now(i) {
                    Some(k) if k == i => continue,
                    Some(k) => format!("{k}.{rest}"),
                    // (not another's that takes its number)
                    None => format!("gone.{name}"),
                };
                all.insert(name_hash(name), name_hash(&to));
            }
            let Some(base) = under(at) else { break };
            part = evaluated(base);
            at = &base.geom;
        }
        Names(all)
    }

    fn name(&self, n: &mut u64) -> bool {
        let to = self.0.get(n).copied();
        if let Some(to) = to {
            *n = to;
        }
        to.is_some()
    }

    fn pair(&self, faces: &mut Option<([u64; 2], u32)>) -> bool {
        let Some(([a, b], _)) = faces else {
            return false;
        };
        let any = self.name(a) | self.name(b);
        // (kept in order, as they are found by)
        if any && *a > *b {
            std::mem::swap(a, b);
        }
        any
    }

    fn edge(&self, e: &mut EdgeRef) -> bool {
        self.pair(&mut e.faces)
    }

    fn face(&self, f: &mut FaceRef) -> bool {
        f.name.as_mut().is_some_and(|n| self.name(n))
    }

    fn plane(&self, f: &mut PlaneRef) -> bool {
        f.name.as_mut().is_some_and(|n| self.name(n))
    }

    fn hold(&self, h: Hold) -> bool {
        match h {
            Hold::Edge(e) => self.edge(e),
            Hold::Face(f) => self.face(f),
        }
    }

    /// The body `g` with what its steps hold to under its new name; `None` when nothing is.
    fn line(&self, g: &Geometry) -> Option<Geometry> {
        let below = under(g).and_then(|o| {
            Some(onto(
                g,
                Arc::new(Operand {
                    geom: self.line(&o.geom)?,
                    xf: o.xf,
                }),
            ))
        });
        let mut now = below.clone().unwrap_or_else(|| g.clone());
        self.step(&mut now).then_some(now).or(below)
    }

    /// What one step holds to on the body it is made on.
    fn step(&self, g: &mut Geometry) -> bool {
        let any = |fs: &mut [FaceRef]| fs.iter_mut().fold(false, |any, f| any | self.face(f));
        match g {
            Geometry::Fillet { edge, more, .. } => more
                .iter_mut()
                .fold(self.edge(edge), |any, e| any | self.edge(e)),
            Geometry::Shell { open, .. } => {
                open.iter_mut().fold(false, |any, f| any | self.plane(f))
            }
            Geometry::Pattern { how, .. } => {
                use crate::pattern::PatternKind as K;
                match &mut how.kind {
                    K::Path { edge_faces, .. } => self.pair(edge_faces),
                    K::Fill { face_name, .. } => face_name.as_mut().is_some_and(|n| self.name(n)),
                    _ => false,
                }
            }
            Geometry::Boolean { b, .. } => {
                let Geometry::Sketch { data, op } = &b.geom else {
                    return false;
                };
                let mut d = (**data).clone();
                let mut any = d.on.as_mut().is_some_and(|on| self.face(&mut on.face));
                if let End::UpTo(f) = &mut d.end {
                    any |= self.face(f);
                }
                if any {
                    *b = Arc::new(Operand {
                        geom: Geometry::Sketch {
                            data: Arc::new(d),
                            op: *op,
                        },
                        xf: b.xf,
                    });
                }
                any
            }
            Geometry::FaceEdit { edit, .. } => match edit {
                FaceEdit::Offset { face, .. }
                | FaceEdit::Delete { face }
                | FaceEdit::FullRound { face, .. }
                | FaceEdit::Lip { face, .. }
                | FaceEdit::Sculpt { face, .. } => self.face(face),
                FaceEdit::Move { faces, .. } | FaceEdit::Draft { faces, .. } => any(faces),
                FaceEdit::ToSheet { face, bends, .. } => {
                    (bends.iter_mut()).fold(self.face(face), |any, e| any | self.edge(e))
                }
                FaceEdit::EdgeWalls { edges, .. } => {
                    (edges.iter_mut()).fold(false, |any, e| any | self.edge(e))
                }
                FaceEdit::Extend { edge, .. }
                | FaceEdit::Match { edge, .. }
                | FaceEdit::Bent { edge, .. }
                | FaceEdit::Tabs { edge, .. } => self.edge(edge),
                FaceEdit::Slots { face, .. } | FaceEdit::Formed { face, .. } => self.face(face),
                FaceEdit::Mirror(MirrorPlane { face, .. }) => {
                    face.as_mut().is_some_and(|f| self.face(f))
                }
                FaceEdit::Placed(p) => {
                    let mut on = p.on;
                    let any = self.face(&mut on.face);
                    if any {
                        Arc::make_mut(p).on = on;
                    }
                    any
                }
                FaceEdit::LeftOut { step, .. } => {
                    let mut now = (*step.0).clone();
                    let any = self.step(&mut now);
                    if any {
                        *step = Aside(Arc::new(now));
                    }
                    any
                }
                FaceEdit::Boss { .. }
                | FaceEdit::Thicken { .. }
                | FaceEdit::Scale { .. }
                | FaceEdit::Flex(_)
                | FaceEdit::Trim { .. } => false,
            },
            _ => false,
        }
    }

    /// Everything outside the bodies `ids` that holds to them, under the new names.
    fn told(&self, bodies: &mut [Body], s: &mut Settings, ids: &[u64]) {
        let of = |b: &Option<u64>| b.is_some_and(|b| ids.contains(&b));
        for b in bodies.iter_mut() {
            if ids.contains(&b.id) {
                for c in &mut b.callouts {
                    for f in c.on.iter_mut().chain(&mut c.to) {
                        self.face(f);
                    }
                }
                continue;
            }
            // what another body makes of this one, or draws on it
            let now = crate::derived::mapped(&b.geom, &|g| {
                let mut g = g.clone();
                let any = match &mut g {
                    Geometry::Linked { from, make } => {
                        let mine: Vec<bool> = from.iter().map(|s| of(&s.body)).collect();
                        let mut any = false;
                        holds(make, &mut |k, h| {
                            if mine.get(k) == Some(&true) {
                                any |= self.hold(h);
                            }
                        });
                        any
                    }
                    Geometry::FaceEdit {
                        edit: FaceEdit::Match { to, onto, .. },
                        ..
                    } => of(&to.body) && self.edge(onto),
                    Geometry::Sketch { data, .. } => match data.base {
                        Some(Base::Face(mut f)) if of(&f.body) => {
                            let any = self.face(&mut f.on.face);
                            if any {
                                Arc::make_mut(data).base = Some(Base::Face(f));
                            }
                            any
                        }
                        _ => false,
                    },
                    _ => false,
                };
                any.then_some(g)
            });
            if let Some(g) = now {
                b.geom = g;
            }
        }
        for r in s.references.iter_mut().filter_map(|r| r.from.as_mut()) {
            let (plane, line) = match r {
                Recipe::Offset(p, _) => (Some(p), None),
                Recipe::Turned(p, l, _) => (Some(p), Some(l)),
                Recipe::Axis(l) => (None, Some(l)),
            };
            if let Some(PlaneOf::Face(f, _)) = plane {
                if of(&f.body) {
                    self.face(&mut f.on.face);
                }
            }
            match line {
                Some(LineOf::Edge { body, edge, .. }) if of(body) => self.edge(edge),
                Some(LineOf::Round { body, face, .. }) if of(body) => self.face(face),
                _ => false,
            };
        }
        let sheets = s.drawing.sheets.iter_mut();
        let held = sheets.flat_map(|s| &mut s.placed).flat_map(|d| &mut d.of);
        for t in held.filter(|t| ids.contains(&t.body)) {
            match &mut t.on {
                Held::Edge(e) | Held::End(e, _) => self.pair(&mut e.faces),
                Held::Face(f) => f.name.as_mut().is_some_and(|n| self.name(n)),
            };
        }
    }
}

/// Every edge and face `make` holds to, with the number of the source it is of.
fn holds(make: &mut Make, f: &mut dyn FnMut(usize, Hold)) {
    fn curves(all: &mut [Curve], f: &mut dyn FnMut(usize, Hold)) {
        for c in all {
            if let Curve::Edge { from, edge } = c {
                f(*from, Hold::Edge(edge));
            }
        }
    }
    match make {
        Make::Wires(Wires::Project { curves: c, .. })
        | Make::Sheet { curves: c, .. }
        | Make::Net { curves: c, .. }
        | Make::Fill { curves: c, .. } => curves(c, f),
        Make::Wires(Wires::Iso { face, .. }) => f(0, Hold::Face(face)),
        Make::Mirror(MirrorPlane {
            face: Some(face), ..
        }) => f(0, Hold::Face(face)),
        Make::Blend { edges, .. } => {
            for (k, e) in edges {
                f(*k, Hold::Edge(e));
            }
        }
        Make::Loft { faces, guides, .. } => {
            for (k, face) in faces {
                f(*k, Hold::Face(face));
            }
            curves(guides, f);
        }
        Make::LoftedSheet { ends, .. } => {
            for (k, face) in ends {
                if let Some(face) = face {
                    f(*k, Hold::Face(face));
                }
            }
        }
        Make::Frame(m) => {
            for l in m.groups.iter_mut().flat_map(|g| &mut g.lines) {
                if let crate::frames::Along::Edge(k, edge) = l {
                    f(*k, Hold::Edge(edge));
                }
            }
        }
        Make::Fit(m) => {
            for (k, face) in m.faces_mut() {
                f(*k, Hold::Face(face));
            }
        }
        Make::Pipes(p) => p.edges_mut().for_each(|(k, e)| f(k, Hold::Edge(e))),
        Make::Hose(h) => h.edges_mut().for_each(|(k, e)| f(k, Hold::Edge(e))),
        Make::Harness(h) => h.edges_mut().for_each(|(k, e)| f(k, Hold::Edge(e))),
        Make::Lattice(how) => how.open.iter_mut().for_each(|x| f(0, Hold::Face(x))),
        Make::Flat(how) => how.face.iter_mut().for_each(|x| f(0, Hold::Face(x))),
        Make::Sweep(s) => {
            match &mut s.section {
                Carried::Face(k, face) => f(*k, Hold::Face(face)),
                Carried::Curves(c) => curves(c, f),
            }
            curves(&mut s.path, f);
            curves(&mut s.guide, f);
        }
        Make::Wires(
            Wires::Through { .. }
            | Wires::Equation(_)
            | Wires::Skeleton(_)
            | Wires::Intersect
            | Wires::Combine,
        )
        | Make::Mirror(_)
        | Make::Part { .. }
        | Make::Offset { .. }
        | Make::Knit { .. }
        | Make::Mold { .. }
        | Make::Trim { .. } => {}
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::derived::Source;
    use crate::doc::{Binding, Configuration};
    use crate::model::{refresh_cache, BuiltCache};
    use nurbix_brep::naming::face_middle;
    use nurbix_mesh::csg::BoolOp;
    use nurbix_nurbs::Vec3;

    fn op(geom: Geometry, x: f64, y: f64, z: f64) -> Arc<Operand> {
        Arc::new(Operand {
            geom,
            xf: Xform::translation(Vec3::new(x, y, z)),
        })
    }

    fn cube(sx: f64, sy: f64, sz: f64) -> Geometry {
        Geometry::Box { sx, sy, sz }
    }

    fn face(g: &Geometry, on: impl Fn(Vec3) -> bool) -> FaceRef {
        let p = g.part().unwrap();
        let all = (0..p.faces.len()).filter(|i| on(face_middle(&p.faces[*i])));
        let all: Vec<usize> = all.collect();
        assert_eq!(all.len(), 1);
        FaceRef::of(&p, all[0]).unwrap()
    }

    /// A block with an edge rounded, a tower on it, a post on it, and the tower's top raised.
    fn tower() -> Geometry {
        let block = cube(40.0, 30.0, 10.0);
        let rounded = Geometry::Fillet {
            base: op(block, 0.0, 0.0, 0.0),
            edge: EdgeRef::index(0),
            size: 1.0,
            size_end: None,
            chamfer: false,
            bevel: None,
            smooth: false,
            chain: false,
            more: Vec::new(),
        };
        let add = |g: Geometry, b: Arc<Operand>| Geometry::Boolean {
            a: op(g, 0.0, 0.0, 0.0),
            b,
            op: BoolOp::Union,
        };
        let one = add(rounded, op(cube(5.0, 5.0, 10.0), 20.0, 20.0, 5.0));
        let two = add(one, op(cube(5.0, 5.0, 8.0), 10.0, 20.0, 5.0));
        let top = face(&two, |m| (m.z - 15.0).abs() < 1e-6);
        Geometry::FaceEdit {
            base: op(two, 0.0, 0.0, 0.0),
            edit: FaceEdit::Offset { face: top, d: 2.0 },
        }
    }

    fn top_of(g: &Geometry) -> f64 {
        g.part().unwrap().bounds().unwrap().1.z
    }

    #[test]
    fn what_holds_to_a_body_keeps_its_hold_when_a_step_goes() {
        let g = tower();
        assert!((top_of(&g) - 17.0).abs() < 1e-9);
        let mut bodies = vec![crate::holding::body(1, g.clone())];
        // its image across the post's top, a callout on the tower's side, a member of a family
        let post = face(&g, |m| (m.z - 13.0).abs() < 1e-6);
        let side = face(&g, |m| (m.x - 25.0).abs() < 1e-6);
        let plane = MirrorPlane {
            point: [0.0, 0.0, 13.0],
            normal: [0.0, 0.0, 1.0],
            face: Some(post),
        };
        let image = Geometry::Linked {
            from: vec![Source::new(&bodies[0], Xform::IDENTITY)],
            make: Make::Mirror(plane),
        };
        bodies.push(crate::holding::body(2, image));
        bodies[0].callouts.push(crate::callout::Callout {
            on: vec![side],
            to: Some(post),
            says: crate::callout::Says::Note("x".into()),
            dir: Vec3::new(0.0, 1.0, 0.0),
            up: Vec3::new(0.0, 0.0, 1.0),
            place: [0.0; 3],
        });
        let bind = |k: u32, field: &str| Binding {
            body: 1,
            at: vec![k],
            field: field.into(),
            expr: "1".into(),
        };
        let mut s = Settings {
            bindings: vec![bind(1, "Radius"), bind(4, "Distance")],
            configurations: vec![Configuration {
                suppressed: vec![(1, 1), (1, 3), (2, 1)],
                ..Default::default()
            }],
            ..Default::default()
        };
        assert!(change(&mut bodies, &mut s, 1, 9, How::Remove(1)));
        assert_eq!(line_len(&bodies[0].geom), 4);
        assert_eq!(s.bindings, vec![bind(3, "Distance")]);
        assert_eq!(s.configurations[0].suppressed, vec![(1, 2), (2, 1)]);
        assert!((top_of(&bodies[0].geom) - 17.0).abs() < 1e-9);
        // everything found by its name, not by where it was
        let mut cache = BuiltCache::default();
        refresh_cache(&bodies, &mut cache);
        let part = cache.get(1).unwrap().part.clone().unwrap();
        let by_name = |f: &FaceRef| {
            let i = nurbix_brep::naming::face_named(&part, f.name.unwrap());
            face_middle(&part.faces[i.expect("the name is there")])
        };
        let c = &bodies[0].callouts[0];
        assert!((by_name(&c.on[0]).x - 25.0).abs() < 1e-6);
        assert!((by_name(&c.to.unwrap()).z - 13.0).abs() < 1e-6);
        let Geometry::Linked {
            make: Make::Mirror(m),
            ..
        } = &bodies[1].geom
        else {
            panic!()
        };
        assert!((by_name(&m.face.unwrap()).z - 13.0).abs() < 1e-6);
        // the tower gone, the edit of its top has nothing to hold to: not the post's
        let mut one = bodies[..1].to_vec();
        assert!(change(&mut one, &mut s, 1, 10, How::Remove(1)));
        let Geometry::FaceEdit {
            edit: FaceEdit::Offset { face, .. },
            base,
        } = &one[0].geom
        else {
            panic!()
        };
        let p = evaluated(base).unwrap();
        assert!(nurbix_brep::naming::face_named(&p, face.name.unwrap()).is_none());
        // the first step stays, and one that is not there cannot go
        assert!(!change(&mut one, &mut s, 1, 11, How::Remove(0)));
        assert!(!change(&mut one, &mut s, 1, 11, How::Remove(9)));
    }

    #[test]
    fn steps_change_places_with_what_holds_to_them_and_under_what_is_rolled_back() {
        let mut s = Settings::default();
        let mut bodies = vec![crate::holding::body(1, tower())];
        // rolled back before the edit, the tower and the post change places
        assert!(crate::model::roll_to(&mut bodies[0], 4));
        assert!(change(&mut bodies, &mut s, 1, 5, How::Raise(3)));
        assert_eq!((line_len(&bodies[0].geom), bodies[0].tail.len()), (4, 1));
        assert!(crate::model::roll_to(&mut bodies[0], usize::MAX));
        assert!((top_of(&bodies[0].geom) - 17.0).abs() < 1e-9);
        let Geometry::FaceEdit {
            edit: FaceEdit::Offset { face, .. },
            base,
        } = &bodies[0].geom
        else {
            panic!()
        };
        let p = evaluated(base).unwrap();
        let i = nurbix_brep::naming::face_named(&p, face.name.unwrap()).unwrap();
        assert!((face_middle(&p.faces[i]).z - 15.0).abs() < 1e-6);
    }

    #[test]
    fn a_body_stays_where_it_is_when_the_step_that_placed_it_goes() {
        // (a body moved, then cut: the cut holds the place of what it cuts)
        let cut = Geometry::Boolean {
            a: op(cube(10.0, 10.0, 10.0), 50.0, 0.0, 0.0),
            b: op(cube(4.0, 4.0, 20.0), 53.0, 3.0, -5.0),
            op: BoolOp::Subtract,
        };
        let volume = |b: &Body| crate::model::build(&b.geom).volume;
        let low = |b: &Body| {
            let p = b.geom.part().unwrap().transformed(&b.world_xform());
            p.bounds().unwrap().0.x
        };
        let mut left = crate::holding::body(1, cut.clone());
        assert!(crate::model::suppress(&mut left, &[1]));
        assert!((low(&left) - 50.0).abs() < 1e-9 && (volume(&left) - 1000.0).abs() < 1e-6);
        // for good: nothing puts it back, and it is so in a file
        crate::model::forget_suppressed(&mut left);
        assert!(!crate::model::suppress(&mut left, &[]));
        assert!((volume(&left) - 1000.0).abs() < 1e-6);
        assert!(
            (crate::model::build(&crate::model::whole_geometry(&left)).volume - 1000.0).abs()
                < 1e-6
        );
        let mut bodies = vec![crate::holding::body(1, cut)];
        let mut s = Settings::default();
        assert!(change(&mut bodies, &mut s, 1, 2, How::Remove(1)));
        assert!((low(&bodies[0]) - 50.0).abs() < 1e-9);
    }

    #[test]
    fn a_pattern_of_a_step_left_out_copies_nothing() {
        let block = cube(40.0, 30.0, 10.0);
        let holed = Geometry::Boolean {
            a: op(block, 0.0, 0.0, 0.0),
            b: op(cube(4.0, 4.0, 20.0), 3.0, 3.0, -5.0),
            op: BoolOp::Subtract,
        };
        let row = Geometry::Pattern {
            base: op(holed, 0.0, 0.0, 0.0),
            how: crate::pattern::Pattern::new(
                1,
                crate::pattern::PatternKind::Linear {
                    dir: [1.0, 0.0, 0.0],
                    step: 10.0,
                    count: 3.0,
                    dir2: [0.0, 1.0, 0.0],
                    step2: 0.0,
                    count2: 1.0,
                },
            ),
        };
        let mut b = crate::holding::body(1, row.clone());
        let volume = |b: &Body| crate::model::build(&b.geom).volume;
        assert!((volume(&b) - (12000.0 - 480.0)).abs() < 1e-6);
        assert!(crate::model::suppress(&mut b, &[1]));
        assert!((volume(&b) - 12000.0).abs() < 1e-6, "{}", volume(&b));
        // and taken out it takes its pattern along
        let w = without(&row, 1).unwrap();
        assert_eq!((w.gone, line_len(&w.geom)), (vec![1, 2], 1));
    }
}
