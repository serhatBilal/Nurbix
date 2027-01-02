//! Macros: what was done to the bodies, kept as steps and done again, on other bodies and in
//! other files, with other values.
//!
//! Nothing is asked of the commands for it. A [`Recorder`] compares the bodies before and after
//! each undo step ([`between`]) and writes down what became of them: a body made, features put
//! on one, a value changed, a move, a look. What a shape took from a body that was there is not
//! kept as it was but as a *hole* with that body's number in it, so that playing the macro on
//! another body takes the other one's shape. Bodies that were there before the recording are
//! its picks: those picked when it is played take their places.
//!
//! Edges and faces are found as always, by their names and places ([`nurbix_brep::naming`]).
//! On a body made another way than the one recorded on, a name may belong to something else:
//! there an edge or a face has to lie where it lay, or the macro stops and says so.

use std::collections::{BTreeMap, HashMap, HashSet};
use std::path::{Path, PathBuf};
use std::sync::Arc;

use nurbix_brep::{EdgeRef, Xform};
use nurbix_mesh::csg::BoolOp;
use nurbix_nurbs::Vec3;
use serde_json::{json, Map, Value};

use crate::assembly::Model;
use crate::mcp::Session;
use crate::model::{Body, Geometry, Operand, PlaneRef};
use crate::params;

/// The extension of a macro's file.
pub const EXTENSION: &str = "nbmacro";

/// One thing done to the bodies. Bodies go by the numbers they had when it was recorded.
#[derive(Clone, Debug)]
#[allow(clippy::large_enum_variant)]
pub enum Act {
    /// A body made, its shape with holes. `from`: it stood like this beside that body.
    Make {
        body: Box<Body>,
        from: Option<(u64, Xform)>,
    },
    /// The shape body `on` got, with holes: one where its own shape was.
    Shape {
        on: u64,
        geom: Geometry,
        /// The edges rounded are those picked when it is played.
        picked: bool,
    },
    /// A value of a body's history changed.
    Value {
        on: u64,
        at: Vec<u32>,
        field: String,
        is: f64,
    },
    /// Moved and turned, from where it was.
    Move {
        on: u64,
        by: Xform,
    },
    /// Its name, color, density and the like, as the project's file has them.
    Set {
        on: u64,
        fields: Map<String, Value>,
    },
    Delete {
        on: u64,
    },
}

/// What was done at once.
#[derive(Clone, Debug, Default)]
pub struct Step {
    pub acts: Vec<Act>,
    /// Something of it could not be written down.
    pub lost: bool,
}

/// Where a value of a macro is.
#[derive(Clone, Debug, PartialEq)]
pub struct Spot {
    pub step: usize,
    pub act: usize,
    /// The place in the shape (see [`crate::params`]); empty for what is the act's own.
    pub at: Vec<u32>,
    pub field: String,
}

/// A value that is asked for when the macro is played.
#[derive(Clone, Debug)]
pub struct Ask {
    pub name: String,
    pub value: f64,
    pub of: Vec<Spot>,
}

/// A body that has to be there.
#[derive(Clone, Debug, PartialEq)]
pub struct Pick {
    pub id: u64,
    pub name: String,
    /// How it was made, its sizes aside: a body made the same way has the same names.
    form: Option<u64>,
}

#[derive(Clone, Debug, Default)]
pub struct Macro {
    pub name: String,
    pub steps: Vec<Step>,
    pub asks: Vec<Ask>,
    /// The bodies named in it, whether there before or made.
    known: BTreeMap<u64, Pick>,
}

/// A hole: body `id`'s shape goes there, and with `placed` the place it stands at.
fn hole(id: u64, placed: bool) -> Geometry {
    Geometry::Cylinder {
        r: -(id as f64) - 1.0,
        h: if placed { -2.0 } else { -1.0 },
    }
}

fn as_hole(g: &Geometry) -> Option<(u64, bool)> {
    match *g {
        Geometry::Cylinder { r, h } if r <= -1.0 && h < 0.0 => Some(((-r - 1.0) as u64, h < -1.5)),
        _ => None,
    }
}

/// The bodies whose holes are in `g`.
fn holes(g: &Geometry) -> Vec<u64> {
    let mut out: Vec<u64> = as_hole(g).iter().map(|h| h.0).collect();
    for o in crate::derived::operands(g) {
        out.extend(holes(&o.geom));
    }
    out
}

/// The bodies `g` has to do with: its holes and what it follows.
fn named(g: &Geometry) -> Vec<u64> {
    let mut out = holes(g);
    out.extend(crate::derived::followed(g));
    out
}

/// `g` as text to compare by: solids without a history by which they are.
fn key(g: &Geometry, live: &HashSet<u64>) -> String {
    let light = crate::derived::mapped(g, &|g| {
        let at = match g {
            Geometry::Brep(p) => Arc::as_ptr(p) as *const u8 as usize,
            Geometry::Mesh(m) => Arc::as_ptr(m) as *const u8 as usize,
            _ => return None,
        };
        Some(Geometry::Sphere { r: -(at as f64) })
    });
    crate::doc::geometry_value(light.as_ref().unwrap_or(g), live).to_string()
}

/// Whether a solid without a history is in `g`.
fn has_baked(g: &Geometry) -> bool {
    matches!(g, Geometry::Brep(_) | Geometry::Mesh(_))
        || (crate::derived::operands(g).iter()).any(|o| has_baked(&o.geom))
}

/// How `g` was made, its sizes and places aside; `None` with a solid in it that has no
/// history, whose faces are only numbered.
fn form(g: &Geometry) -> Option<u64> {
    fn plain(v: &mut Value) {
        match v {
            Value::Number(_) => *v = json!(0),
            Value::Array(a) => a.iter_mut().for_each(plain),
            Value::Object(o) => o.values_mut().for_each(plain),
            _ => {}
        }
    }
    if has_baked(g) {
        return None;
    }
    let mut v = crate::doc::geometry_value(g, &HashSet::new());
    plain(&mut v);
    Some(nurbix_brep::naming::name_hash(&v.to_string()))
}

fn vec3(p: [f64; 3]) -> Vec3 {
    Vec3::new(p[0], p[1], p[2])
}

fn close(a: &Xform, b: &Xform) -> bool {
    let far = 1e-9 * (1.0 + a.t.length());
    (a.t - b.t).length() < far
        && (a.s - b.s).abs() < 1e-9
        && (a.r.iter().flatten())
            .zip(b.r.iter().flatten())
            .all(|(x, y)| (x - y).abs() < 1e-9)
}

/// Bodies to make holes for, by their shapes.
struct Shapes<'a> {
    of: HashMap<String, Vec<&'a Body>>,
    /// The sizes of histories there are: others need not be written out to be compared.
    lens: HashSet<(usize, &'static str)>,
    live: &'a HashSet<u64>,
}

impl<'a> Shapes<'a> {
    fn of(bodies: impl Iterator<Item = &'a Body>, live: &'a HashSet<u64>) -> Shapes<'a> {
        let mut out = Shapes {
            of: HashMap::new(),
            lens: HashSet::new(),
            live,
        };
        for b in bodies {
            out.lens.insert(Self::size(&b.geom));
            let text = key(&b.geom, live);
            out.of.entry(text).or_default().push(b);
        }
        out
    }

    fn size(g: &Geometry) -> (usize, &'static str) {
        (params::line_len(g), g.label())
    }

    fn like(&self, g: &Geometry) -> &[&'a Body] {
        if !self.lens.contains(&Self::size(g)) {
            return &[];
        }
        self.of.get(&key(g, self.live)).map_or(&[], |v| v)
    }

    /// The body whose shape `g` is, standing at `at`; on the main line of `own`'s shape that
    /// is `own`. `None` for a shape that only happens to be alike.
    fn taken(&self, g: &Geometry, at: &Xform, own: Option<&Body>) -> Option<(u64, bool)> {
        let all = self.like(g);
        if let Some(b) = own.and_then(|o| all.iter().find(|b| b.id == o.id)) {
            return Some((b.id, false));
        }
        let there = all.iter().rev().find(|b| close(&b.world_xform(), at));
        if let Some(b) = there {
            return Some((b.id, true));
        }
        // (a plain box may well be as large as another by chance)
        (params::line_len(g) > 1 || has_baked(g))
            .then(|| all.last().map(|b| (b.id, false)))
            .flatten()
    }
}

/// `g` with holes where the shapes of others are in it. `own`: what is on its main line is
/// this body's.
fn holed(g: &Geometry, from: &Shapes, own: Option<&Body>) -> Geometry {
    let mut g = g.clone();
    let boolean = matches!(g, Geometry::Boolean { .. });
    for (k, o) in crate::derived::operands_mut(&mut g).into_iter().enumerate() {
        let own = own.filter(|_| !(boolean && k == 1));
        let geom = match from.taken(&o.geom, &o.xf, own) {
            Some((id, placed)) => hole(id, placed),
            None => holed(&o.geom, from, own),
        };
        *o = Arc::new(Operand { geom, xf: o.xf });
    }
    g
}

/// The lowest step of `g`.
fn bottom(g: &Geometry) -> &Geometry {
    let mut g = g;
    while let Some(under) = params::made_from(g) {
        g = under;
    }
    g
}

/// What was changed of the values of `was` to make it `now`, when that is all.
fn values_between(
    on: u64,
    was: &Geometry,
    now: &Geometry,
    live: &HashSet<u64>,
) -> Option<Vec<Act>> {
    let (a, b) = (params::values_in(was), params::values_in(now));
    if a.len() != b.len() {
        return None;
    }
    let mut out = Vec::new();
    let mut g = was.clone();
    for ((at, field, x), (at2, field2, y)) in a.into_iter().zip(b) {
        if at != at2 || field != field2 {
            return None;
        }
        if x != y {
            *params::value_mut(params::node_at_mut(&mut g, &at)?, &field)? = y;
            out.push(Act::Value {
                on,
                at,
                field,
                is: y,
            });
        }
    }
    (!out.is_empty() && key(&g, live) == key(now, live)).then_some(out)
}

/// What a body's file has of it besides its shape and its place.
const FIELDS: [&str; 9] = [
    "name", "color", "density", "mates", "callouts", "looks", "card", "visible", "used",
];

fn fields_between(was: &Body, now: &Body, live: &HashSet<u64>) -> Map<String, Value> {
    let (a, b) = (
        crate::doc::body_value(was, live),
        crate::doc::body_value(now, live),
    );
    let mut out = Map::new();
    for f in FIELDS {
        if a.get(f) != b.get(f) {
            // (left out when it is as it is by itself)
            out.insert(f.into(), b.get(f).cloned().unwrap_or(Value::Null));
        }
    }
    out
}

/// What was done to get from `was` to `now`.
pub fn between(was: &Model, now: &Model) -> Step {
    let mut lost = was.assembly.comps.len() != now.assembly.comps.len();
    let live: HashSet<u64> = was.iter().chain(now.iter()).map(|b| b.id).collect();
    let before: HashMap<u64, &Body> = was.iter().map(|b| (b.id, b)).collect();
    let after: HashSet<u64> = now.iter().map(|b| b.id).collect();
    let fresh: Vec<&Body> = (now.iter())
        .filter(|b| !before.contains_key(&b.id))
        .collect();
    let changed: Vec<(&Body, &Body)> = (now.iter())
        .filter_map(|b| Some((*before.get(&b.id)?, b)))
        .collect();
    let reshaped =
        |a: &Body, b: &Body| a.rev != b.rev && key(&a.geom, &live) != key(&b.geom, &live);

    let (mut first, mut shapes, mut last) = (Vec::new(), Vec::new(), Vec::new());
    let mut altered = Vec::new();
    let any = !fresh.is_empty() || changed.iter().any(|(a, b)| a.rev != b.rev);
    if any {
        let old = Shapes::of(was.iter(), &live);
        for &(a, b) in &changed {
            if !reshaped(a, b) {
                continue;
            }
            altered.push(b);
            if let Some(v) = values_between(b.id, &a.geom, &b.geom, &live) {
                shapes.extend(v);
                continue;
            }
            shapes.push(Act::Shape {
                on: b.id,
                geom: holed(&b.geom, &old, Some(a)),
                picked: false,
            });
        }
        let new = Shapes::of(altered.iter().copied(), &live);
        for (k, b) in fresh.iter().enumerate() {
            if b.member.is_some() {
                lost = true;
                continue;
            }
            // (as the bodies were before, else as they are now, else one made just now)
            let beside = Shapes::of(fresh[..k].iter().copied(), &live);
            let here = b.world_xform();
            let named_like = |id: u64| {
                let of = now.iter().find(|x| x.id == id);
                of.is_some_and(|x| b.name.starts_with(x.name.as_str()))
            };
            let mut body = (*b).clone();
            body.tail = Default::default();
            let whole = [&old, &beside, &new]
                .into_iter()
                .enumerate()
                .find_map(|(k, s)| {
                    let (id, placed) = s.taken(&b.geom, &here, None).or_else(|| {
                        let one = s.like(&b.geom).last()?;
                        Some((one.id, false))
                    })?;
                    // a plain body alike is one copied only if it is called so
                    let plain = params::line_len(&b.geom) == 1 && !has_baked(&b.geom);
                    (!plain || named_like(id)).then_some((k, id, placed))
                });
            let late;
            if let Some((k, id, _)) = whole {
                body.geom = hole(id, false);
                late = k == 2;
            } else {
                let mut g = holed(&b.geom, &old, None);
                late = holes(&g).is_empty() && !altered.is_empty() && {
                    let now = holed(&b.geom, &new, None);
                    let some = !holes(&now).is_empty();
                    if some {
                        g = now;
                    }
                    some
                };
                if holes(&g).is_empty() && k > 0 {
                    g = holed(&b.geom, &beside, None);
                }
                body.geom = g;
            }
            let from = as_hole(bottom(&body.geom))
                .filter(|h| !h.1)
                .and_then(|(id, _)| {
                    let all = if late { now } else { was };
                    let x = all.iter().chain(now.iter()).find(|x| x.id == id)?;
                    Some((id, x.world_xform().inverse().then(&here)))
                });
            let act = Act::Make {
                body: Box::new(body),
                from,
            };
            if late { &mut last } else { &mut first }.push(act);
        }
    }
    let mut acts = first;
    acts.extend(shapes);
    acts.extend(last);
    for &(a, b) in &changed {
        let (x, y) = (a.world_xform(), b.world_xform());
        if !close(&x, &y) {
            acts.push(Act::Move {
                on: b.id,
                by: x.inverse().then(&y),
            });
        }
        let fields = fields_between(a, b, &live);
        if !fields.is_empty() {
            acts.push(Act::Set { on: b.id, fields });
        }
    }
    acts.extend((was.iter().filter(|b| !after.contains(&b.id))).map(|b| Act::Delete { on: b.id }));
    Step { acts, lost }
}

impl Act {
    /// The body it makes or changes.
    pub fn on(&self) -> u64 {
        match self {
            Act::Make { body, .. } => body.id,
            Act::Shape { on, .. }
            | Act::Value { on, .. }
            | Act::Move { on, .. }
            | Act::Set { on, .. }
            | Act::Delete { on } => *on,
        }
    }

    /// The bodies it needs.
    fn needs(&self) -> Vec<u64> {
        let mates = |v: Option<&Value>| -> Vec<u64> {
            let all = v.and_then(Value::as_array).into_iter().flatten();
            all.filter_map(|m| m.get("to")?.as_u64()).collect()
        };
        match self {
            Act::Make { body, from } => {
                let mut out = named(&body.geom);
                out.extend(from.iter().map(|f| f.0));
                out.extend(body.mates.iter().map(|m| m.to));
                out
            }
            Act::Shape { on, geom, .. } => {
                let mut out = vec![*on];
                out.extend(named(geom));
                out
            }
            Act::Set { on, fields } => {
                let mut out = vec![*on];
                out.extend(mates(fields.get("mates")));
                out
            }
            other => vec![other.on()],
        }
    }

    /// Whether a shape in it is as it was when it was recorded, whatever body it is played on.
    pub fn is_fixed(&self) -> bool {
        match self {
            Act::Make { body, .. } => has_baked(&body.geom),
            Act::Shape { geom, .. } => has_baked(geom),
            _ => false,
        }
    }

    /// The edges rounded by it may be those picked when it is played.
    pub fn can_be_picked(&self) -> bool {
        matches!(self, Act::Shape { geom: Geometry::Fillet { base, .. }, .. }
            if as_hole(&base.geom).is_some())
    }

    /// The values in it: their places and what they are.
    pub fn values(&self) -> Vec<(Vec<u32>, String, f64)> {
        let shape = |g: &Geometry| {
            let all = params::values_in(g).into_iter();
            all.filter(|(at, _, _)| params::node_at(g, at).is_some_and(|n| as_hole(n).is_none()))
                .collect()
        };
        match self {
            Act::Make { body, .. } => shape(&body.geom),
            Act::Shape { geom, .. } => shape(geom),
            Act::Value { field, is, .. } => vec![(Vec::new(), field.clone(), *is)],
            Act::Move { by, .. }
                if close(
                    &Xform {
                        t: by.t,
                        ..Xform::IDENTITY
                    },
                    by,
                ) =>
            {
                let t = [by.t.x, by.t.y, by.t.z];
                let names = ["Along X", "Along Y", "Along Z"].into_iter().zip(t);
                names.map(|(n, v)| (Vec::new(), n.into(), v)).collect()
            }
            _ => Vec::new(),
        }
    }

    fn value_mut(&mut self, at: &[u32], field: &str) -> Option<&mut f64> {
        match self {
            Act::Make { body, .. } => {
                params::value_mut(params::node_at_mut(&mut body.geom, at)?, field)
            }
            Act::Shape { geom, .. } => params::value_mut(params::node_at_mut(geom, at)?, field),
            Act::Value { is, .. } => Some(is),
            Act::Move { by, .. } => match field {
                "Along X" => Some(&mut by.t.x),
                "Along Y" => Some(&mut by.t.y),
                _ => Some(&mut by.t.z),
            },
            _ => None,
        }
    }
}

/// What an act did, to be put into words: what the history calls it, and the body it did it
/// to or with.
#[derive(Clone, Debug, PartialEq)]
pub struct Said {
    pub what: String,
    pub with: Option<String>,
}

impl Macro {
    /// The bodies that have to be there, in the order they are needed.
    pub fn picks(&self) -> Vec<Pick> {
        let mut made = HashSet::new();
        let mut out: Vec<Pick> = Vec::new();
        for act in self.steps.iter().flat_map(|s| &s.acts) {
            let own = match act {
                Act::Make { body, .. } => Some(body.id),
                _ => None,
            };
            for id in act.needs() {
                if !made.contains(&id) && own != Some(id) && !out.iter().any(|p| p.id == id) {
                    out.push(self.known.get(&id).cloned().unwrap_or(Pick {
                        id,
                        name: String::new(),
                        form: None,
                    }));
                }
            }
            made.extend(own);
        }
        out
    }

    fn name_of(&self, id: u64) -> Option<String> {
        self.known.get(&id).map(|p| p.name.clone())
    }

    /// What step `k` did, its acts in words; what only goes along with them is left out.
    pub fn told(&self, k: usize) -> Vec<Said> {
        let Some(step) = self.steps.get(k) else {
            return Vec::new();
        };
        let mut out = Vec::new();
        let made: Vec<u64> = (step.acts.iter())
            .filter(|a| matches!(a, Act::Make { .. }))
            .map(Act::on)
            .collect();
        for act in &step.acts {
            let on = self.name_of(act.on());
            match act {
                Act::Make { body, .. } => {
                    for (what, with) in self.features(&body.geom) {
                        out.push(Said { what, with });
                    }
                }
                Act::Shape { geom, .. } => {
                    for (what, with) in self.features(geom) {
                        out.push(Said {
                            what,
                            with: with.or_else(|| on.clone()),
                        });
                    }
                }
                Act::Value { field, is, .. } => out.push(Said {
                    what: format!("{field} = {}", crate::regions::short(*is)),
                    with: on,
                }),
                Act::Move { .. } => out.push(Said {
                    what: "Moved".into(),
                    with: on,
                }),
                Act::Set { fields, on: id } => {
                    // (bodies taken in by a boolean are folded away with it)
                    let quiet = fields.contains_key("used") && !made.is_empty();
                    let named = fields.keys().find_map(|f| {
                        Some(match f.as_str() {
                            "name" => "Renamed",
                            "color" | "looks" => "Paint and finish",
                            "density" => "Material",
                            "mates" => "Mates",
                            "callouts" => "Dimensions and tolerances",
                            "card" => "Part data",
                            "visible" => "Shown or hidden",
                            _ => return None,
                        })
                    });
                    if let Some(what) = named.filter(|_| !quiet && !made.contains(id)) {
                        out.push(Said {
                            what: what.into(),
                            with: on,
                        });
                    }
                }
                Act::Delete { .. } => out.push(Said {
                    what: "Deleted".into(),
                    with: on,
                }),
            }
        }
        out
    }

    /// The steps of a shape's history above its hole, and the body each took.
    fn features(&self, g: &Geometry) -> Vec<(String, Option<String>)> {
        if let Some((id, _)) = as_hole(g) {
            return vec![("Copied".into(), self.name_of(id))];
        }
        let mut out = Vec::new();
        let mut at = Some(g);
        while let Some(g) = at {
            if as_hole(g).is_some() {
                break;
            }
            let said = match g {
                Geometry::Boolean { a, b, op } => {
                    let verb = match op {
                        BoolOp::Union => "Add",
                        BoolOp::Subtract => "Cut",
                        BoolOp::Intersect => "Intersect",
                        BoolOp::Imprint => "Split faces",
                    };
                    let names: Vec<String> = [&a.geom, &b.geom]
                        .iter()
                        .filter_map(|g| self.name_of(as_hole(g)?.0))
                        .collect();
                    match as_hole(&b.geom) {
                        Some(_) => (verb.to_string(), Some(names.join(", "))),
                        None => (last_step(g), None),
                    }
                }
                g => (last_step(g), None),
            };
            out.push(said);
            at = params::made_from(g);
        }
        out.reverse();
        out
    }

    /// The first step that needs what step `k` makes.
    pub fn needed_by(&self, k: usize) -> Option<usize> {
        let made: HashSet<u64> = (self.steps.get(k)?.acts.iter())
            .filter(|a| matches!(a, Act::Make { .. }))
            .map(Act::on)
            .collect();
        (k + 1..self.steps.len()).find(|&j| {
            let acts = self.steps[j].acts.iter();
            acts.flat_map(Act::needs).any(|id| made.contains(&id))
        })
    }

    /// Without step `k`, which no other needs.
    pub fn drop_step(&mut self, k: usize) {
        if k >= self.steps.len() {
            return;
        }
        self.steps.remove(k);
        for a in &mut self.asks {
            a.of.retain(|s| s.step != k);
            for s in a.of.iter_mut().filter(|s| s.step > k) {
                s.step -= 1;
            }
        }
        self.asks.retain(|a| !a.of.is_empty());
    }

    pub fn value(&self, s: &Spot) -> Option<f64> {
        let act = self.steps.get(s.step)?.acts.get(s.act)?;
        let all = act.values();
        all.iter()
            .find(|(at, f, _)| *at == s.at && *f == s.field)
            .map(|v| v.2)
    }

    /// The ask that has to do with `s`.
    pub fn asked(&self, s: &Spot) -> Option<usize> {
        self.asks.iter().position(|a| a.of.contains(s))
    }

    /// Whether `s` is asked for when it is played.
    pub fn ask(&mut self, s: Spot, on: bool) {
        match (self.asked(&s), on) {
            (Some(k), false) => {
                self.asks[k].of.retain(|x| *x != s);
                self.asks.retain(|a| !a.of.is_empty());
            }
            (None, true) => {
                let Some(value) = self.value(&s) else { return };
                let taken = |n: &str| self.asks.iter().any(|a| a.name == n);
                let plain = crate::i18n::tr(&s.field).to_string();
                let name = (1..)
                    .map(|k| match k {
                        1 => plain.clone(),
                        k => format!("{plain} {k}"),
                    })
                    .find(|n| !taken(n))
                    .unwrap_or_default();
                let of = vec![s];
                self.asks.push(Ask { name, value, of });
            }
            _ => {}
        }
    }

    /// The value asked for under `name` is `v`.
    pub fn set_ask(&mut self, name: &str, v: f64) -> Result<(), String> {
        let names: Vec<String> = self.asks.iter().map(|a| a.name.clone()).collect();
        let one = self
            .asks
            .iter_mut()
            .find(|a| a.name.eq_ignore_ascii_case(name));
        match one {
            Some(a) => a.value = v,
            None if names.is_empty() => return Err("the macro asks for no values".into()),
            None => {
                let all = names.join(", ");
                return Err(format!(
                    "the macro asks for no '{name}' (it asks for: {all})"
                ));
            }
        }
        Ok(())
    }

    /// Asks of one name are one.
    pub fn join_asks(&mut self) {
        let mut out: Vec<Ask> = Vec::new();
        for a in self.asks.drain(..) {
            match out.iter_mut().find(|x| x.name.trim() == a.name.trim()) {
                Some(x) => x.of.extend(a.of),
                None => out.push(a),
            }
        }
        self.asks = out;
    }
}

/// The last step of `g`'s history.
fn last_step(g: &Geometry) -> String {
    crate::model::history(g).pop().unwrap_or_default()
}

/// Takes down what is done.
pub struct Recorder {
    /// The bodies after each step, from those it began with.
    at: Vec<Model>,
    steps: Vec<Step>,
}

/// Whether nothing was done between the two.
fn same(a: &Model, b: &Model) -> bool {
    let one = |x: &Body, y: &Body| {
        (x.id, x.rev, x.visible, x.used) == (y.id, y.rev, y.visible, y.used)
            && (x.pos, x.rot, x.color, x.density) == (y.pos, y.rot, y.color, y.density)
            && x.name == y.name
            && Arc::ptr_eq(&x.looks, &y.looks)
            && (x.mates.len(), x.callouts.len()) == (y.mates.len(), y.callouts.len())
    };
    a.len() == b.len() && a.iter().zip(b.iter()).all(|(x, y)| one(x, y))
}

impl Recorder {
    pub fn new(now: &Model) -> Recorder {
        Recorder {
            at: vec![now.clone()],
            steps: Vec::new(),
        }
    }

    /// A step is done: the bodies are `now`.
    pub fn close(&mut self, now: &Model) {
        let Some(was) = self.at.last() else { return };
        if same(was, now) {
            return;
        }
        self.steps.push(between(was, now));
        self.at.push(now.clone());
    }

    /// Steps were undone: the bodies are `now` again.
    pub fn undone(&mut self, now: &Model) {
        match self.at.iter().rposition(|m| same(m, now)) {
            Some(k) => {
                self.at.truncate(k + 1);
                self.steps.truncate(k);
            }
            // (from before it began)
            None => *self = Recorder::new(now),
        }
    }

    /// The steps so far, the bodies being `now`.
    pub fn count(&self, now: &Model) -> usize {
        let open = self.at.last().is_some_and(|was| !same(was, now));
        self.steps.len() + usize::from(open)
    }

    /// The macro, the bodies being `now`.
    pub fn finish(mut self, now: &Model, name: String) -> Macro {
        self.close(now);
        let mut known = BTreeMap::new();
        for (k, m) in self.at.iter().enumerate() {
            for b in m.iter() {
                known.entry(b.id).or_insert_with(|| Pick {
                    id: b.id,
                    name: b.name.clone(),
                    form: (k == 0).then(|| form(&b.geom)).flatten(),
                });
            }
        }
        let steps: Vec<Step> = (self.steps.into_iter())
            .filter(|s| !s.acts.is_empty() || s.lost)
            .collect();
        let used: HashSet<u64> = (steps.iter().flat_map(|s| &s.acts))
            .flat_map(|a| a.needs().into_iter().chain([a.on()]))
            .collect();
        known.retain(|id, _| used.contains(id));
        Macro {
            name,
            steps,
            asks: Vec::new(),
            known,
        }
    }
}

/// What a macro is played on.
#[derive(Default)]
pub struct With<'a> {
    pub picks: &'a [u64],
    /// The edges picked of the first of them.
    pub edges: &'a [EdgeRef],
    /// The values asked for, in their order; those missing are as recorded.
    pub values: &'a [f64],
}

/// What became of it.
#[derive(Debug)]
pub struct Played {
    /// The bodies made or changed that are there.
    pub bodies: Vec<u64>,
}

struct Player<'a> {
    s: &'a mut Session,
    of: HashMap<u64, u64>,
    /// Bodies made another way than those recorded on.
    other: HashSet<u64>,
    edges: &'a [EdgeRef],
}

/// Plays `m` in `s`. On an error `s` is as it stood when it happened: play on a copy.
pub fn play(m: &Macro, s: &mut Session, with: &With) -> Result<Played, String> {
    let picks = m.picks();
    if with.picks.len() != picks.len() {
        return Err(match picks.len() {
            0 => "the macro needs no body".into(),
            1 => "the macro is played on one body: pick it".into(),
            n => format!("the macro is played on {n} bodies: pick them in their order"),
        });
    }
    let mut m = m.clone();
    for (k, a) in m.asks.clone().iter().enumerate() {
        let v = with.values.get(k).copied().unwrap_or(a.value);
        for spot in &a.of {
            let act = m.steps.get_mut(spot.step);
            let act = act.and_then(|s| s.acts.get_mut(spot.act));
            if let Some(x) = act.and_then(|x| x.value_mut(&spot.at, &spot.field)) {
                *x = v;
            }
        }
    }
    let mut p = Player {
        of: HashMap::new(),
        other: HashSet::new(),
        edges: with.edges,
        s,
    };
    for (pick, id) in picks.iter().zip(with.picks) {
        let b = p.s.bodies.iter().find(|b| b.id == *id);
        let b = b.ok_or("the body picked is not there")?;
        if pick.form.is_none() || form(&b.geom) != pick.form {
            p.other.insert(pick.id);
        }
        p.of.insert(pick.id, *id);
    }
    p.s.refresh();
    for (k, step) in m.steps.iter().enumerate() {
        for act in &step.acts {
            p.act(act).map_err(|e| format!("step {}: {e}", k + 1))?;
        }
        // what it made has to be there before the next is put on it
        p.s.refresh();
        for act in &step.acts {
            p.is_whole(act.on())
                .map_err(|e| format!("step {}: {e}", k + 1))?;
        }
    }
    let on: HashSet<u64> = (m.steps.iter().flat_map(|s| &s.acts))
        .filter(|a| !matches!(a, Act::Delete { .. }))
        .filter_map(|a| p.of.get(&a.on()).copied())
        .collect();
    let bodies = (p.s.bodies.iter())
        .filter(|b| on.contains(&b.id) && !b.used)
        .map(|b| b.id)
        .collect();
    Ok(Played { bodies })
}

impl Player<'_> {
    fn rev(&mut self) -> u64 {
        self.s.next_id += 1;
        self.s.next_id
    }

    fn index(&self, id: u64) -> Result<usize, String> {
        let gone = || "a body it needs is not there".to_string();
        let now = *self.of.get(&id).ok_or_else(gone)?;
        let at = self.s.bodies.iter().position(|b| b.id == now);
        at.ok_or_else(gone)
    }

    fn body(&self, id: u64) -> Result<&Body, String> {
        Ok(&self.s.bodies[self.index(id)?])
    }

    /// The body recorded as `id` is built.
    fn is_whole(&self, id: u64) -> Result<(), String> {
        let Ok(b) = self.body(id) else { return Ok(()) };
        match self.s.cache.get(b.id).and_then(|c| c.error.as_ref()) {
            Some(why) => Err(format!("{}: {why}", b.name)),
            None => Ok(()),
        }
    }

    /// `g` with its holes filled.
    fn filled(&self, g: &Geometry) -> Result<Geometry, String> {
        if let Some((id, _)) = as_hole(g) {
            return Ok(self.body(id)?.geom.clone());
        }
        let mut g = g.clone();
        for o in crate::derived::operands_mut(&mut g) {
            let xf = match as_hole(&o.geom) {
                Some((id, true)) => self.body(id)?.world_xform(),
                _ => o.xf,
            };
            *o = Arc::new(Operand {
                geom: self.filled(&o.geom)?,
                xf,
            });
        }
        Ok(g)
    }

    /// `g` as it is here.
    fn shape(&self, g: &Geometry) -> Result<Geometry, String> {
        self.lies_as_it_lay(g)?;
        let filled = self.filled(g)?;
        Ok(crate::derived::renumbered(&filled, &self.of).unwrap_or(filled))
    }

    /// On a body made another way, the edges and faces a step names have to lie where they
    /// lay.
    fn lies_as_it_lay(&self, g: &Geometry) -> Result<(), String> {
        for (k, o) in crate::derived::operands(g).into_iter().enumerate() {
            let Some((id, _)) = as_hole(&o.geom) else {
                self.lies_as_it_lay(&o.geom)?;
                continue;
            };
            if k > 0 || !self.other.contains(&id) {
                continue;
            }
            let b = self.body(id)?;
            let part = self.s.cache.get(b.id).and_then(|c| c.part.clone());
            let Some(part) = part else { continue };
            let size = part.bounds().map_or(1.0, |(a, b)| (b - a).length());
            let far = 1e-4 * size.max(1e-3);
            let gone = |what: &str| {
                let name = &b.name;
                format!("{what} is not where it was on '{name}', which is made another way")
            };
            if let Geometry::Shell { open, .. } = g {
                let lies = |r: &crate::model::PlaneRef| {
                    let now = PlaneRef::of(&part, r.resolve(&part)?)?;
                    let same = (vec3(now.normal) - vec3(r.normal)).length() < 1e-6;
                    (same && (now.offset - r.offset).abs() <= far).then_some(())
                };
                if open.iter().any(|r| lies(r).is_none()) {
                    return Err(gone("the face it works on"));
                }
            }
            if let Geometry::FilletCorner { vertex, .. } = g {
                let mut ends = part.edges().into_iter().flat_map(|e| [e.start, e.end]);
                if !ends.any(|p| (p - vec3(*vertex)).length() <= far) {
                    return Err(gone("the corner it works on"));
                }
            }
            let mut own = crate::doc::geometry_value(g, &HashSet::new());
            bare(&mut own);
            let (mut faces, mut edges) = (Vec::new(), Vec::new());
            references(own, &mut faces, &mut edges);
            // (a file has the first edge of a rounding in another way than the others)
            if let Geometry::Fillet { edge, .. } = g {
                edges.push(*edge);
            }
            for f in &faces {
                let there = f.resolve(&part).and_then(|i| part.faces.get(i));
                let at = there.map(nurbix_brep::naming::face_middle);
                let was = vec3(f.at);
                if at.is_none_or(|p| (p - was).length() > far) {
                    return Err(gone("the face it works on"));
                }
            }
            for e in &edges {
                let now = e.resolve(&part).and_then(|i| EdgeRef::of(&part, i).sig);
                let same = match (now, e.sig) {
                    (Some((p, _)), Some((q, _))) => {
                        let (p, q) = (vec3(p), vec3(q));
                        (p - q).length() <= far
                    }
                    _ => false,
                };
                if !same {
                    return Err(gone("the edge it works on"));
                }
            }
        }
        Ok(())
    }

    fn act(&mut self, act: &Act) -> Result<(), String> {
        match act {
            Act::Make { body, from } => {
                let mut b = (**body).clone();
                b.geom = self.shape(&body.geom)?;
                self.s.next_id += 1;
                b.id = self.s.next_id;
                b.rev = self.rev();
                // (as what is made while a component is open is made in it)
                let open = self.s.bodies.assembly.open;
                for id in named(&body.geom) {
                    let of = self.body(id)?;
                    if of.member.is_some_and(|m| Some(m.comp) != open) {
                        let name = &of.name;
                        return Err(format!("'{name}' is in a component: open that first"));
                    }
                }
                b.member = open.map(crate::assembly::Member::new);
                if let Some((id, by)) = from {
                    let of = self.body(*id)?;
                    b.xf = of.xf;
                    let to = of.world_xform().then(by);
                    let at = b.xf.inverse().then(&to);
                    crate::assembly::place(&mut b, &at);
                }
                self.join_mates(&mut b);
                b.name = self.free_name(&b.name);
                self.of.insert(body.id, b.id);
                self.s.bodies.push(b);
            }
            Act::Shape { on, geom, picked } => {
                let mut geom = geom.clone();
                if *picked {
                    let Geometry::Fillet { edge, more, .. } = &mut geom else {
                        return Err("the macro's file is damaged".into());
                    };
                    let (first, rest) = (self.edges.split_first())
                        .ok_or("it rounds the edges picked: pick them first")?;
                    (*edge, *more) = (*first, rest.to_vec());
                }
                let geom = match picked {
                    true => self.filled(&geom)?,
                    false => self.shape(&geom)?,
                };
                let (i, rev) = (self.index(*on)?, self.rev());
                let b = &mut self.s.bodies[i];
                (b.geom, b.rev) = (geom, rev);
            }
            Act::Value { on, at, field, is } => {
                let (i, rev) = (self.index(*on)?, self.rev());
                let b = &mut self.s.bodies[i];
                let v = params::node_at_mut(&mut b.geom, at)
                    .and_then(|n| params::value_mut(n, field))
                    .ok_or_else(|| format!("'{}' has no value '{field}' there", b.name))?;
                *v = *is;
                b.rev = rev;
            }
            Act::Move { on, by } => {
                let i = self.index(*on)?;
                let b = &mut self.s.bodies[i];
                let to = crate::assembly::placed(b).then(by);
                crate::assembly::place(b, &to);
            }
            Act::Set { on, fields } => {
                let i = self.index(*on)?;
                let live = self.s.bodies.iter().map(|b| b.id).collect();
                let mut all = crate::doc::body_value(&self.s.bodies[i], &live);
                for (f, v) in fields {
                    match v {
                        Value::Null => all.as_object_mut().and_then(|o| o.remove(f)),
                        v => all
                            .as_object_mut()
                            .and_then(|o| o.insert(f.clone(), v.clone())),
                    };
                }
                let mut now = crate::doc::body_read(all)?;
                if fields.contains_key("mates") {
                    self.join_mates(&mut now);
                }
                let b = &mut self.s.bodies[i];
                if fields.contains_key("name") {
                    b.name = now.name;
                }
                (b.color, b.density) = (now.color, now.density);
                (b.visible, b.used) = (now.visible, now.used);
                (b.mates, b.callouts) = (now.mates, now.callouts);
                (b.looks, b.card) = (now.looks, now.card);
            }
            Act::Delete { on } => {
                let i = self.index(*on)?;
                let id = self.s.bodies.remove(i).id;
                self.s.settings.bindings.retain(|x| x.body != id);
            }
        }
        Ok(())
    }

    /// The mates of `b` hold to the bodies that are here.
    fn join_mates(&self, b: &mut Body) {
        b.mates.retain_mut(|m| {
            if let Some(f) = &mut m.follow {
                f.body = self.of.get(&f.body).copied().unwrap_or(f.body);
            }
            self.of.get(&m.to).map(|id| m.to = *id).is_some()
        });
    }

    /// `name`, or the next free number after it.
    fn free_name(&self, name: &str) -> String {
        let taken = |n: &str| self.s.bodies.iter().any(|b| b.name == n);
        if !taken(name) {
            return name.into();
        }
        let stem = name.trim_end_matches(|c: char| c.is_ascii_digit());
        let n: u64 = name[stem.len()..].parse().unwrap_or(1);
        let stem = match stem.len() == name.len() {
            true => format!("{stem} "),
            false => stem.to_string(),
        };
        (n + 1..)
            .map(|k| format!("{stem}{k}"))
            .find(|n| !taken(n))
            .unwrap_or_default()
    }
}

/// A shape's own values, without what it is made on.
fn bare(v: &mut Value) {
    let Some(inner) = v.as_object_mut().and_then(|o| o.values_mut().next()) else {
        return;
    };
    if let Some(o) = inner.as_object_mut() {
        for f in ["base", "a", "b"] {
            o.remove(f);
        }
    }
}

/// The faces and edges named in `v`.
fn references(v: Value, faces: &mut Vec<crate::model::FaceRef>, edges: &mut Vec<EdgeRef>) {
    match v {
        Value::Array(a) => a.into_iter().for_each(|v| references(v, faces, edges)),
        Value::Object(o) => {
            let has = |k: &str| o.contains_key(k);
            if has("index") && has("at") {
                faces.extend(crate::doc::face_read(Value::Object(o)));
            } else if has("index") && (has("sig") || has("faces")) {
                edges.extend(crate::doc::edge_read(Value::Object(o)));
            } else {
                o.into_iter().for_each(|(_, v)| references(v, faces, edges));
            }
        }
        _ => {}
    }
}

// ---- its file

/// Holes as a file has them.
fn holes_out(v: &mut Value) {
    if let Some(c) = v.get("Cylinder") {
        let n = |k: &str| c.get(k).and_then(Value::as_f64).unwrap_or(0.0);
        let g = Geometry::Cylinder {
            r: n("r"),
            h: n("h"),
        };
        if let Some((id, placed)) = as_hole(&g) {
            *v = json!({"body_of": id, "where_it_stands": placed});
            return;
        }
    }
    match v {
        Value::Array(a) => a.iter_mut().for_each(holes_out),
        Value::Object(o) => o.values_mut().for_each(holes_out),
        _ => {}
    }
}

fn holes_in(v: &mut Value) {
    if let Some(id) = v.get("body_of").and_then(Value::as_u64) {
        let placed = v.get("where_it_stands").and_then(Value::as_bool);
        let g = hole(id, placed.unwrap_or(false));
        *v = crate::doc::geometry_value(&g, &HashSet::new());
        return;
    }
    match v {
        Value::Array(a) => a.iter_mut().for_each(holes_in),
        Value::Object(o) => o.values_mut().for_each(holes_in),
        _ => {}
    }
}

fn xf_out(x: &Xform) -> Value {
    json!({"r": x.r, "t": [x.t.x, x.t.y, x.t.z], "s": x.s})
}

fn xf_in(v: Option<&Value>) -> Option<Xform> {
    let v = v?;
    let t: [f64; 3] = serde_json::from_value(v.get("t")?.clone()).ok()?;
    Some(Xform {
        r: serde_json::from_value(v.get("r")?.clone()).ok()?,
        t: vec3(t),
        s: v.get("s")?.as_f64()?,
    })
}

impl Macro {
    pub fn to_text(&self) -> String {
        let live: HashSet<u64> = self.known.keys().copied().collect();
        let shape = |g: &Geometry| {
            let mut v = crate::doc::geometry_value(g, &live);
            holes_out(&mut v);
            v
        };
        let act = |a: &Act| match a {
            Act::Make { body, from } => {
                let mut v = json!({"do": "make", "body": crate::doc::body_value(body, &live),
                    "shape": shape(&body.geom)});
                if let Some((id, by)) = from {
                    v["beside"] = json!(id);
                    v["by"] = xf_out(by);
                }
                v
            }
            Act::Shape { on, geom, picked } => {
                let mut v = json!({"do": "shape", "on": on, "shape": shape(geom)});
                if *picked {
                    v["edges"] = json!("picked");
                }
                v
            }
            Act::Value { on, at, field, is } => {
                json!({"do": "value", "on": on, "at": at, "field": field, "is": is})
            }
            Act::Move { on, by } => json!({"do": "move", "on": on, "by": xf_out(by)}),
            Act::Set { on, fields } => json!({"do": "set", "on": on, "fields": fields}),
            Act::Delete { on } => json!({"do": "delete", "on": on}),
        };
        let steps: Vec<Value> = (self.steps.iter())
            .map(|s| {
                let mut v = json!({"acts": s.acts.iter().map(act).collect::<Vec<_>>()});
                if s.lost {
                    v["lost"] = json!(true);
                }
                v
            })
            .collect();
        let asks: Vec<Value> = (self.asks.iter())
            .map(|a| {
                let of: Vec<Value> = (a.of.iter())
                    .map(|s| json!({"step": s.step, "act": s.act, "at": s.at, "field": s.field}))
                    .collect();
                json!({"name": a.name, "value": a.value, "of": of})
            })
            .collect();
        let bodies: Vec<Value> = (self.known.values())
            .map(|p| json!({"id": p.id, "name": p.name, "form": p.form}))
            .collect();
        let all = json!({"format": "nurbix macro", "version": 1, "name": self.name,
            "bodies": bodies, "asks": asks, "steps": steps});
        serde_json::to_string_pretty(&all).unwrap_or_default()
    }

    pub fn from_text(text: &str) -> Result<Macro, String> {
        let bad = || "the macro's file is damaged".to_string();
        let v: Value = serde_json::from_str(text).map_err(|e| e.to_string())?;
        if v["format"] != "nurbix macro" {
            return Err("this is no macro of Nurbix".into());
        }
        if v["version"].as_u64() != Some(1) {
            return Err("the macro is of a newer Nurbix".into());
        }
        let list = |v: &Value| v.as_array().cloned().unwrap_or_default();
        let text = |v: &Value| v.as_str().unwrap_or_default().to_string();
        let places = |v: &Value| -> Vec<u32> {
            let all = list(v).into_iter();
            all.filter_map(|x| x.as_u64().map(|n| n as u32)).collect()
        };
        let mut known = BTreeMap::new();
        for b in list(&v["bodies"]) {
            let id = b["id"].as_u64().ok_or_else(bad)?;
            let (name, form) = (text(&b["name"]), b["form"].as_u64());
            known.insert(id, Pick { id, name, form });
        }
        let shape = |v: &Value| {
            let mut v = v.clone();
            holes_in(&mut v);
            crate::doc::geometry_read(v)
        };
        let act = |a: &Value| -> Result<Act, String> {
            let on = || a["on"].as_u64().ok_or_else(bad);
            Ok(match a["do"].as_str().unwrap_or_default() {
                "make" => {
                    let mut body = crate::doc::body_read(a["body"].clone())?;
                    body.geom = shape(&a["shape"])?;
                    let from = match a["beside"].as_u64() {
                        Some(id) => Some((id, xf_in(a.get("by")).ok_or_else(bad)?)),
                        None => None,
                    };
                    Act::Make {
                        body: Box::new(body),
                        from,
                    }
                }
                "shape" => Act::Shape {
                    on: on()?,
                    geom: shape(&a["shape"])?,
                    picked: a["edges"] == "picked",
                },
                "value" => Act::Value {
                    on: on()?,
                    at: places(&a["at"]),
                    field: text(&a["field"]),
                    is: a["is"].as_f64().ok_or_else(bad)?,
                },
                "move" => Act::Move {
                    on: on()?,
                    by: xf_in(a.get("by")).ok_or_else(bad)?,
                },
                "set" => Act::Set {
                    on: on()?,
                    fields: a["fields"].as_object().cloned().ok_or_else(bad)?,
                },
                "delete" => Act::Delete { on: on()? },
                _ => return Err("the macro is of a newer Nurbix".into()),
            })
        };
        let mut steps = Vec::new();
        for s in list(&v["steps"]) {
            steps.push(Step {
                acts: list(&s["acts"]).iter().map(act).collect::<Result<_, _>>()?,
                lost: s["lost"] == true,
            });
        }
        let mut asks = Vec::new();
        for a in list(&v["asks"]) {
            let of = list(&a["of"]).into_iter().filter_map(|s| {
                Some(Spot {
                    step: s["step"].as_u64()? as usize,
                    act: s["act"].as_u64()? as usize,
                    at: places(&s["at"]),
                    field: text(&s["field"]),
                })
            });
            asks.push(Ask {
                name: text(&a["name"]),
                value: a["value"].as_f64().ok_or_else(bad)?,
                of: of.collect(),
            });
        }
        Ok(Macro {
            name: text(&v["name"]),
            steps,
            asks,
            known,
        })
    }
}

/// The folder macros are kept in.
pub fn folder() -> Option<PathBuf> {
    if let Some(d) = std::env::var_os("NURBIX_MACROS").filter(|d| !d.is_empty()) {
        return Some(PathBuf::from(d));
    }
    if cfg!(test) {
        return Some(std::env::temp_dir().join(format!("nurbix-macros-{}", std::process::id())));
    }
    let plugins = crate::plugins::folder()?;
    Some(plugins.with_file_name("macros"))
}

/// The macros in `dir`, by name, and the files that are none.
pub fn all_in(dir: &Path) -> (Vec<(PathBuf, Macro)>, Vec<String>) {
    let (mut out, mut bad) = (Vec::new(), Vec::new());
    for e in std::fs::read_dir(dir).into_iter().flatten().flatten() {
        let path = e.path();
        if path.extension().is_none_or(|x| x != EXTENSION) {
            continue;
        }
        match read(&path) {
            Ok(m) => out.push((path, m)),
            Err(e) => bad.push(format!("{}: {e}", path.display())),
        }
    }
    out.sort_by_key(|(p, m)| (m.name.to_lowercase(), p.clone()));
    bad.sort();
    (out, bad)
}

pub fn read(path: &Path) -> Result<Macro, String> {
    let text = std::fs::read_to_string(path).map_err(|e| e.to_string())?;
    let mut m = Macro::from_text(&text)?;
    if m.name.trim().is_empty() {
        let stem = path.file_stem().map(|s| s.to_string_lossy().into_owned());
        m.name = stem.unwrap_or_default();
    }
    Ok(m)
}

/// Writes `m` into `dir`, over `old` when it has one; the file it is in.
pub fn write(m: &Macro, dir: &Path, old: Option<&Path>) -> Result<PathBuf, String> {
    std::fs::create_dir_all(dir).map_err(|e| e.to_string())?;
    let path = match old {
        Some(p) => p.to_path_buf(),
        None => {
            let plain: String = (m.name.trim().chars())
                .map(|c| match c.is_alphanumeric() || " -_.".contains(c) {
                    true => c,
                    false => '_',
                })
                .collect();
            let plain = plain.trim().trim_start_matches('.').to_string();
            let plain = if plain.is_empty() {
                "macro".into()
            } else {
                plain
            };
            (1..)
                .map(|k| match k {
                    1 => dir.join(format!("{plain}.{EXTENSION}")),
                    k => dir.join(format!("{plain} {k}.{EXTENSION}")),
                })
                .find(|p| !p.exists())
                .ok_or("no free name")?
        }
    };
    crate::autosave::write_whole(&path, &m.to_text()).map_err(|e| e.to_string())?;
    Ok(path)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::{refresh_cache, Rounding};

    fn block(x: f64, y: f64, z: f64) -> Geometry {
        Geometry::Box {
            sx: x,
            sy: y,
            sz: z,
        }
    }

    fn body(id: u64, name: &str, geom: Geometry, pos: [f64; 3]) -> Body {
        Body {
            name: name.into(),
            pos,
            ..crate::holding::body(id, geom)
        }
    }

    fn model(all: Vec<Body>) -> Model {
        all.into()
    }

    fn on(geom: &Geometry) -> Arc<Operand> {
        Arc::new(Operand {
            geom: geom.clone(),
            xf: Xform::IDENTITY,
        })
    }

    /// The number of the upright edge of `g` nearest to `x`, `y`.
    fn upright(g: &Geometry, x: f64, y: f64) -> EdgeRef {
        let part = crate::model::build(g).part.unwrap();
        let far = |i: &usize| {
            let e = &part.edges()[*i];
            let (a, b) = (e.start, e.end);
            let flat = (a.z - b.z).abs() < 1e-9;
            let m = (a + b) * 0.5;
            (m.x - x).hypot(m.y - y) + if flat { 1e9 } else { 0.0 }
        };
        let k = (0..part.edges().len()).min_by(|a, b| far(a).total_cmp(&far(b)));
        EdgeRef::of(&part, k.unwrap())
    }

    fn rounded(g: &Geometry, edge: EdgeRef, size: f64) -> Geometry {
        let how = Rounding::of(size, false);
        Geometry::Fillet {
            base: on(g),
            edge,
            size: how.size,
            size_end: None,
            chamfer: false,
            bevel: None,
            smooth: false,
            chain: false,
            more: Vec::new(),
        }
    }

    fn session(m: &Model) -> Session {
        let mut s = Session {
            bodies: m.clone(),
            next_id: 100,
            ..Default::default()
        };
        refresh_cache(&s.bodies, &mut s.cache);
        s
    }

    fn volume(s: &Session, id: u64) -> f64 {
        s.cache.get(id).unwrap().volume
    }

    /// A rounding, a hole drilled with a cylinder made for it, a copy and a move.
    fn example() -> (Model, Macro) {
        let start = model(vec![body(
            1,
            "Plate",
            block(40.0, 30.0, 10.0),
            [5.0, 0.0, 0.0],
        )]);
        let mut r = Recorder::new(&start);
        let mut m = start.clone();
        let g = rounded(&m[0].geom, upright(&m[0].geom, 40.0, 30.0), 4.0);
        (m[0].geom, m[0].rev) = (g, 2);
        r.close(&m);
        m.push(body(
            2,
            "Cylinder 1",
            Geometry::Cylinder { r: 3.0, h: 20.0 },
            [15.0, 10.0, -5.0],
        ));
        r.close(&m);
        let whole = Geometry::Boolean {
            a: Arc::new(Operand {
                geom: m[0].geom.clone(),
                xf: m[0].world_xform(),
            }),
            b: Arc::new(Operand {
                geom: m[1].geom.clone(),
                xf: m[1].world_xform(),
            }),
            op: BoolOp::Subtract,
        };
        m.push(body(3, "Cut 3", whole, [0.0; 3]));
        for b in &mut m[..2] {
            (b.visible, b.used) = (false, true);
        }
        r.close(&m);
        let mut copy = m[2].clone();
        (copy.id, copy.rev, copy.name) = (4, 9, "Cut 3 #2".into());
        copy.pos = [0.0, 50.0, 0.0];
        m.push(copy);
        r.close(&m);
        m[3].pos[2] = 7.0;
        m[3].color = [1.0, 0.0, 0.0];
        let done = r.finish(&m, "Rounded and drilled".into());
        (m, done)
    }

    fn at(s: &Session, id: u64) -> Vec3 {
        let b = s.bodies.iter().find(|b| b.id == id).unwrap();
        b.world_xform().point(Vec3::ZERO)
    }

    #[test]
    fn what_was_done_is_done_again_on_another_body() {
        let (end, m) = example();
        assert_eq!(m.steps.len(), 5, "{:#?}", m.steps);
        assert!(m.steps.iter().all(|s| !s.lost));
        let picks = m.picks();
        assert_eq!(picks.len(), 1);
        assert_eq!(picks[0].name, "Plate");
        // (and the same once it was in a file)
        let text = m.to_text();
        assert!(text.contains("body_of"), "{text}");
        let m = Macro::from_text(&text).unwrap();
        assert_eq!(m.to_text(), text);

        // on the same plate: what it came to
        let start = model(vec![body(
            7,
            "Plate",
            block(40.0, 30.0, 10.0),
            [5.0, 0.0, 0.0],
        )]);
        let mut s = session(&start);
        let with = With {
            picks: &[7],
            ..Default::default()
        };
        let done = play(&m, &mut s, &with).unwrap();
        let was = session(&end);
        assert_eq!(done.bodies.len(), 2);
        for (k, id) in done.bodies.iter().enumerate() {
            let same = [3, 4][k];
            assert!((volume(&s, *id) - volume(&was, same)).abs() < 1e-6);
            assert!((at(&s, *id) - at(&was, same)).length() < 1e-9);
        }
        assert_eq!(s.bodies.iter().filter(|b| b.used).count(), 2);

        // on a larger one that stands elsewhere and is turned: its own corner is rounded,
        // the hole is where the cylinder was made
        let mut other = body(7, "Base", block(80.0, 60.0, 10.0), [0.0; 3]);
        other.pos = [-10.0, -10.0, 0.0];
        let mut s = session(&model(vec![other]));
        let done = play(&m, &mut s, &with).unwrap();
        let hole = std::f64::consts::PI * 9.0 * 10.0;
        let corner = (16.0 - std::f64::consts::PI * 4.0) * 10.0;
        let want = 80.0 * 60.0 * 10.0 - hole - corner;
        for id in done.bodies {
            assert!((volume(&s, id) - want).abs() < 3.0, "{}", volume(&s, id));
        }
    }

    #[test]
    fn values_asked_for_are_put_in() {
        let (_, mut m) = example();
        let radius = Spot {
            step: 0,
            act: 0,
            at: m.steps[0].acts[0].values()[0].0.clone(),
            field: m.steps[0].acts[0].values()[0].1.clone(),
        };
        assert_eq!(m.value(&radius), Some(4.0));
        // (the hole's own sizes are none of the macro's)
        assert_eq!(m.steps[0].acts[0].values().len(), 1);
        m.ask(radius.clone(), true);
        let m = Macro::from_text(&m.to_text()).unwrap();
        assert_eq!(m.asks.len(), 1);
        assert_eq!(m.asked(&radius), Some(0));
        let start = model(vec![body(7, "Plate", block(40.0, 30.0, 10.0), [0.0; 3])]);
        let mut s = session(&start);
        let with = With {
            picks: &[7],
            values: &[8.0],
            ..Default::default()
        };
        play(&m, &mut s, &with).unwrap();
        let corner = (64.0 - std::f64::consts::PI * 16.0) * 10.0;
        assert!((volume(&s, 7) - (12000.0 - corner)).abs() < 3.0);
    }

    #[test]
    fn a_body_made_another_way_is_not_rounded_by_chance() {
        let (_, m) = example();
        // a cylinder with an edge of the same number, and a block of the same size that came
        // from a file
        let start = model(vec![
            body(7, "Rod", Geometry::Cylinder { r: 20.0, h: 10.0 }, [0.0; 3]),
            body(8, "From a file", baked_block(40.0), [0.0; 3]),
            body(9, "Larger, from a file", baked_block(50.0), [0.0; 3]),
        ]);
        let with = |id: &'static [u64]| With {
            picks: id,
            ..Default::default()
        };
        let why = play(&m, &mut session(&start), &with(&[7])).unwrap_err();
        assert!(
            why.starts_with("step 1: the edge it works on is not"),
            "{why}"
        );
        play(&m, &mut session(&start), &with(&[8])).unwrap();
        let why = play(&m, &mut session(&start), &with(&[9])).unwrap_err();
        assert!(
            why.starts_with("step 1: the edge it works on is not"),
            "{why}"
        );
        // unless the edges are picked
        let mut free = m.clone();
        let Act::Shape { picked, .. } = &mut free.steps[0].acts[0] else {
            panic!()
        };
        *picked = true;
        let free = Macro::from_text(&free.to_text()).unwrap();
        let why = play(&free, &mut session(&start), &with(&[9])).unwrap_err();
        assert!(why.contains("pick them first"), "{why}");
        let g = &start[2].geom;
        let edges = [upright(g, -25.0, -15.0), upright(g, 25.0, -15.0)];
        let mut s = session(&start);
        let with = With {
            picks: &[9],
            edges: &edges,
            values: &[],
        };
        play(&free, &mut s, &with).unwrap();
        let corners = 2.0 * (16.0 - std::f64::consts::PI * 4.0) * 10.0;
        assert!((volume(&s, 9) - (15000.0 - corners)).abs() < 3.0);
    }

    fn baked_block(x: f64) -> Geometry {
        let part = crate::model::build(&block(x, 30.0, 10.0)).part.unwrap();
        let mut part = (*part).clone();
        part.names.clear();
        Geometry::Brep(Arc::new(part))
    }

    #[test]
    fn what_is_undone_is_not_in_it() {
        let start = model(vec![body(1, "Box 1", block(1.0, 1.0, 1.0), [0.0; 3])]);
        let mut r = Recorder::new(&start);
        let mut all = vec![start];
        for k in 2..5 {
            let mut m = all.last().unwrap().clone();
            m.push(body(
                k,
                &format!("Box {k}"),
                block(k as f64, 1.0, 1.0),
                [0.0; 3],
            ));
            r.close(&m);
            all.push(m);
        }
        assert_eq!(r.count(&all[3]), 3);
        r.undone(&all[2]);
        r.undone(&all[1]);
        assert_eq!(r.count(&all[1]), 1);
        let mut m = all[1].clone();
        m[1].pos[0] = 9.0;
        assert_eq!(r.count(&m), 2);
        let done = r.finish(&m, String::new());
        assert_eq!(done.steps.len(), 2);
        assert!(done.picks().is_empty());
        assert_eq!(done.needed_by(0), Some(1));
        let mut s = session(&model(Vec::new()));
        let bodies = play(&done, &mut s, &With::default()).unwrap().bodies;
        assert_eq!(at(&s, bodies[0]), Vec3::new(9.0, 0.0, 0.0));
    }

    #[test]
    fn a_plain_body_as_large_as_another_is_no_copy_of_it() {
        let start = model(vec![body(1, "Box 1", block(2.0, 2.0, 2.0), [0.0; 3])]);
        let mut m = start.clone();
        m.push(body(2, "Box 2", block(2.0, 2.0, 2.0), [0.0; 3]));
        m.push(body(3, "Box 1 #2", block(2.0, 2.0, 2.0), [4.0, 0.0, 0.0]));
        let step = between(&start, &m);
        let hole = |k: usize| match &step.acts[k] {
            Act::Make { body, from } => (as_hole(&body.geom).is_some(), from.is_some()),
            other => panic!("{other:?}"),
        };
        assert_eq!(hole(0), (false, false));
        assert_eq!(hole(1), (true, true));
    }
}
