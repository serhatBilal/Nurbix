//! Components: a part or a sub-assembly put into the model any number of times.
//!
//! The model stays a list of bodies, each placed in the world: all that draws, measures,
//! mates or exports bodies knows nothing of components. Beside the list stand the definitions
//! ([`Def`]: bodies, other components and mates in a frame of its own) and the components
//! ([`Comp`]: a definition at a place); a body says which component it belongs to
//! ([`Member`]).
//!
//! [`settle`] keeps them as one. A body changed in one component changes its definition, and
//! from there the same body of every other component of it; a body moved takes its whole
//! component along, for a component is rigid. The component that is open for editing in place
//! ([`Assembly::open`]) is not: what is moved, added or deleted in it is a change of the
//! definition.
//!
//! A component can be *flexible* ([`Comp::loose`]): what is mated within it then moves by
//! itself, as those mates let it, and is where this one component has it; the rest of it (what
//! has no mates, and the others hang on) is its base and moves with it. Its definition knows
//! nothing of that. What a flexible component within a definition looks like there is kept in
//! its place ([`Place::loose`]), for all of them. Open for editing in place a flexible
//! component stands as its definition has it, its own poses kept aside meanwhile
//! ([`Comp::held`]).

use crate::card::{next_number, Card, NUMBER};
use crate::derived::{followed, near, taken, Taken};
use crate::doc::Binding;
use crate::model::{euler_from_matrix, whole_geometry, Body, BomLine, Geometry, Mate, MateKind};
use crate::variant::Like;
use nurbix_brep::Xform;
use nurbix_nurbs::Vec3;
use std::collections::{BTreeMap, HashMap, HashSet};
use std::sync::Arc;

/// The place of a body or component its definition does not know yet.
pub const NEW: u32 = u32::MAX;

/// Which body of which component a body is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Member {
    pub comp: u64,
    /// Its place in the definition.
    pub slot: u32,
    /// The definition of `comp`, and the component it moves with (none while it moves by
    /// itself): kept up to date by [`settle`].
    pub def: u64,
    pub unit: Option<u64>,
    /// The part that definition is of, but for what was changed in it here only.
    pub part: u64,
}

impl Member {
    /// A body just made in component `comp`.
    pub fn new(comp: u64) -> Member {
        Member {
            comp,
            slot: NEW,
            def: 0,
            unit: None,
            part: 0,
        }
    }
}

/// A body of a definition: placed in the definition's frame, its number its place there, as
/// are those of the bodies beside it that it follows.
#[derive(Clone, Debug)]
pub struct Piece {
    pub slot: u32,
    pub body: Body,
    /// Its values driven by parameters (their `body` is of no matter).
    pub bindings: Vec<Binding>,
}

/// A component within a definition.
#[derive(Clone, Debug, PartialEq)]
pub struct Place {
    pub slot: u32,
    pub def: u64,
    pub name: String,
    pub at: Xform,
    /// It is flexible, and what is in it stands so.
    pub loose: Option<Poses>,
}

/// How a flexible component stands: where what moves in it is, in its frame, by its place in
/// the definition; the values its mates have there; and the flexible components in it.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Poses {
    pub at: BTreeMap<u32, Xform>,
    pub values: Vec<Value>,
    pub kids: BTreeMap<u32, Poses>,
}

/// The value of a mate that says where its body is: a turn, a place along an axis or a path.
#[derive(Clone, Debug, PartialEq)]
pub struct Value {
    pub from: Vec<u32>,
    pub to: Vec<u32>,
    pub kind: MateKind,
    pub state: State,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum State {
    /// The turn of a hinge, the place along an axis or a path.
    Gap(f64),
    /// Of a hinge that is a screw: its turn, and its place along the axis.
    Screw(f64, f64),
    /// Where on the face it lies on a face lies, in the frame of the body of that one.
    On([f64; 3]),
}

impl Poses {
    /// Whether it stands as `o` does, but for rounding.
    fn like(&self, o: &Poses) -> bool {
        self.at.len() == o.at.len()
            && self.values.len() == o.values.len()
            && self.kids.len() == o.kids.len()
            && (self.at.iter().zip(&o.at)).all(|(a, b)| a.0 == b.0 && near(a.1, b.1))
            && (self.values.iter().zip(&o.values)).all(|(a, b)| {
                (&a.from, &a.to, a.kind) == (&b.from, &b.to, b.kind) && a.state.like(&b.state)
            })
            && (self.kids.iter().zip(&o.kids)).all(|(a, b)| a.0 == b.0 && a.1.like(b.1))
    }
}

impl Value {
    /// The value of the mate `j`, if it says where its body is.
    fn of(j: &Joint) -> Option<Value> {
        let state = State::of(&j.mate)?;
        Some(Value {
            from: j.from.clone(),
            to: j.to.clone(),
            kind: j.mate.kind,
            state,
        })
    }

    fn is_of(&self, j: &Joint) -> bool {
        (&self.from, &self.to, self.kind) == (&j.from, &j.to, j.mate.kind)
    }

    /// The mate with this value, and whether it had another.
    fn give(&self, m: &mut Mate) -> bool {
        self.state.give(m)
    }
}

impl State {
    fn of(m: &Mate) -> Option<State> {
        let screw = |f: &crate::model::Follow| f.sets_along(m.kind);
        match m.kind {
            MateKind::Revolute if m.follow.as_ref().is_some_and(screw) => {
                Some(State::Screw(m.gap, m.along))
            }
            MateKind::Revolute | MateKind::Slider | MateKind::Path => Some(State::Gap(m.gap)),
            MateKind::Face => Some(State::On(m.to_origin)),
            _ => None,
        }
    }

    fn give(&self, m: &mut Mate) -> bool {
        let was = (m.gap, m.along, m.to_origin);
        match *self {
            State::Gap(g) => m.gap = g,
            State::Screw(g, a) => (m.gap, m.along) = (g, a),
            State::On(p) => {
                // (on the face as it is by now)
                let v = |a: [f64; 3]| Vec3::new(a[0], a[1], a[2]);
                let (q, o, n) = (v(p), v(m.to_origin), v(m.to_dir));
                let n = n * (1.0 / n.length().max(1e-300));
                let off = (q - o).dot(n);
                let on = q - n * off;
                m.to_origin = match off.abs() <= 1e-9 * (1.0 + q.length()) {
                    true => p,
                    false => [on.x, on.y, on.z],
                };
            }
        }
        was != (m.gap, m.along, m.to_origin)
    }

    fn like(&self, o: &State) -> bool {
        let close = |a: f64, b: f64| (a - b).abs() <= 1e-9 * (1.0 + a.abs());
        match (self, o) {
            (State::Gap(a), State::Gap(b)) => close(*a, *b),
            (State::Screw(a, c), State::Screw(b, d)) => close(*a, *b) && close(*c, *d),
            (State::On(a), State::On(b)) => a.iter().zip(b).all(|(a, b)| close(*a, *b)),
            _ => false,
        }
    }
}

/// Where a flexible component in a definition stands.
pub(crate) fn alike_poses(a: Option<&Poses>, b: Option<&Poses>) -> bool {
    match (a, b) {
        (Some(a), Some(b)) => a.like(b),
        (a, b) => a.is_none() && b.is_none(),
    }
}

/// A mate within a definition: from and to a body, each by the places on the way to it. The
/// mate its value follows (a gear) by the way to its body and its number there.
#[derive(Clone, Debug, PartialEq)]
pub struct Joint {
    pub from: Vec<u32>,
    pub to: Vec<u32>,
    pub lead: Option<Vec<u32>>,
    pub mate: Mate,
}

/// What components are made of.
#[derive(Clone, Debug, Default)]
pub struct Def {
    pub id: u64,
    pub name: String,
    /// Its number, description and other fields; of one that is a single body they are kept
    /// on that as well (see [`Assembly::card`]).
    pub card: Card,
    pub pieces: Vec<Piece>,
    pub parts: Vec<Place>,
    pub joints: Vec<Joint>,
    /// The file its content is of (see `crate::partfile`).
    pub file: Option<crate::partfile::Link>,
    /// It came with the file of that definition, where it had that number.
    pub within: Option<(u64, u64)>,
    /// The other definition it follows, if it does (see `crate::variant`).
    pub like: Option<Like>,
}

impl Def {
    fn free_slot(&self) -> u32 {
        let used = self.pieces.iter().map(|p| p.slot);
        let used = used.chain(self.parts.iter().map(|p| p.slot));
        used.max().map_or(1, |s| s + 1)
    }

    pub fn piece(&self, slot: u32) -> Option<&Piece> {
        self.pieces.iter().find(|p| p.slot == slot)
    }

    pub fn part(&self, slot: u32) -> Option<&Place> {
        self.parts.iter().find(|p| p.slot == slot)
    }
}

/// A definition at a place in the world.
#[derive(Clone, Debug, PartialEq)]
pub struct Comp {
    pub id: u64,
    pub def: u64,
    pub name: String,
    /// The component it is part of, and its place in that one's definition.
    pub parent: Option<u64>,
    pub slot: u32,
    pub at: Xform,
    /// It is flexible (see the module).
    pub loose: bool,
    /// How it stands when it is not open, while it is.
    pub held: Option<Arc<Poses>>,
    /// The definition it is of when it is not open, while it stands as the one that follows
    /// (see `crate::variant`).
    pub apart: Option<u64>,
}

impl Comp {
    /// The definition it is of when it is not open.
    pub fn own(&self) -> u64 {
        self.apart.unwrap_or(self.def)
    }

    pub(crate) fn be(&mut self, def: u64) {
        match &mut self.apart {
            Some(own) => *own = def,
            None => self.def = def,
        }
    }
}

/// The components of a model.
#[derive(Clone, Debug, Default)]
pub struct Assembly {
    pub defs: Vec<Def>,
    pub comps: Vec<Comp>,
    /// The component being edited in place.
    pub open: Option<u64>,
}

/// The bodies of a model and its components: one thing to copy, keep and put back.
#[derive(Clone, Debug, Default)]
pub struct Model {
    list: Vec<Body>,
    pub assembly: Arc<Assembly>,
}

impl From<Vec<Body>> for Model {
    fn from(list: Vec<Body>) -> Model {
        Model {
            list,
            assembly: Arc::default(),
        }
    }
}

impl FromIterator<Body> for Model {
    fn from_iter<T: IntoIterator<Item = Body>>(bodies: T) -> Model {
        bodies.into_iter().collect::<Vec<_>>().into()
    }
}

impl std::ops::Deref for Model {
    type Target = Vec<Body>;
    fn deref(&self) -> &Vec<Body> {
        &self.list
    }
}

impl std::ops::DerefMut for Model {
    fn deref_mut(&mut self) -> &mut Vec<Body> {
        &mut self.list
    }
}

impl IntoIterator for Model {
    type Item = Body;
    type IntoIter = std::vec::IntoIter<Body>;
    fn into_iter(self) -> Self::IntoIter {
        self.list.into_iter()
    }
}

impl<'a> IntoIterator for &'a Model {
    type Item = &'a Body;
    type IntoIter = std::slice::Iter<'a, Body>;
    fn into_iter(self) -> Self::IntoIter {
        self.list.iter()
    }
}

impl<'a> IntoIterator for &'a mut Model {
    type Item = &'a mut Body;
    type IntoIter = std::slice::IterMut<'a, Body>;
    fn into_iter(self) -> Self::IntoIter {
        self.list.iter_mut()
    }
}

impl Model {
    /// The highest number a body, component or definition has.
    pub fn last_id(&self) -> u64 {
        let a = &self.assembly;
        let bodies = self.list.iter().map(|b| b.id);
        let comps = a.comps.iter().map(|c| c.id);
        let defs = a.defs.iter().map(|d| d.id);
        bodies.chain(comps).chain(defs).max().unwrap_or(0)
    }
}

/// Where the user put a body: turned and moved, without the placement of its file.
pub fn placed(b: &Body) -> Xform {
    Xform {
        r: b.rot_matrix(),
        t: b.offset(),
        s: 1.0,
    }
}

pub fn place(b: &mut Body, at: &Xform) {
    b.rot = euler_from_matrix(&at.r);
    b.pos = [at.t.x, at.t.y, at.t.z];
}

impl Def {
    /// The body it is, where it is one body and nothing else.
    pub fn only_body(&self) -> Option<&Piece> {
        let mut pieces = self.pieces.iter().filter(|p| !p.body.used);
        let first = pieces.next().filter(|_| self.parts.is_empty())?;
        pieces.next().is_none().then_some(first)
    }
}

impl Assembly {
    pub fn comp(&self, id: u64) -> Option<&Comp> {
        self.comps.iter().find(|c| c.id == id)
    }

    pub fn def(&self, id: u64) -> Option<&Def> {
        self.defs.iter().find(|d| d.id == id)
    }

    /// The definition of component `id`.
    pub fn def_of(&self, id: u64) -> Option<&Def> {
        self.def(self.comp(id)?.def)
    }

    /// The body the definition is, where it is one body and nothing else.
    pub fn only_body(&self, def: u64) -> Option<&Piece> {
        self.def(def)?.only_body()
    }

    /// The number, description and other fields of a definition: its own and those of the one
    /// body it is.
    pub fn card(&self, def: u64) -> Card {
        let own = self.def(def).map_or_else(Card::default, |d| d.card.clone());
        match self.only_body(def) {
            Some(p) => own.over(&p.body.card),
            None => own,
        }
    }

    /// Whether a component's body is as a file has it, with what is written about it there.
    pub fn body_in_file(&self, def: u64) -> bool {
        self.def(def)
            .is_some_and(|d| d.within.is_some() || d.file.is_some())
    }

    /// Whether what is written about a definition is kept in a file (it is changed there).
    pub fn card_in_file(&self, def: u64) -> bool {
        self.def(def).is_some_and(|d| {
            d.within.is_some() || d.file.is_some() && self.only_body(def).is_some()
        })
    }

    /// How many components there are of definition `def`.
    pub fn count(&self, def: u64) -> usize {
        self.comps.iter().filter(|c| c.def == def).count()
    }

    /// Component `id`, the one it is part of, and so on out.
    pub fn way_out(&self, id: u64) -> Vec<u64> {
        let mut out = Vec::new();
        let mut at = Some(id);
        while let Some(c) = at.and_then(|id| self.comp(id)) {
            if out.contains(&c.id) {
                break;
            }
            out.push(c.id);
            at = c.parent;
        }
        out
    }

    /// The open component and those it is in: what is in them moves by itself.
    pub fn chain(&self) -> Vec<u64> {
        self.open.map_or_else(Vec::new, |id| self.way_out(id))
    }

    /// What of `d` moves by itself where it is flexible: what has mates to others of it, unless
    /// its shape follows one of them or one follows it. (Of what is mated all round in a ring
    /// the first stays.)
    pub fn mobile(&self, d: &Def) -> HashSet<u32> {
        let own = d.joints.iter().filter(|j| j.from.first() != j.to.first());
        let mut out: HashSet<u32> = own
            .filter(|j| self.holds_all(d, &j.from))
            .filter_map(|j| j.from.first().copied())
            .collect();
        for p in &d.pieces {
            let others = followed(&whole_geometry(&p.body));
            let others = others.into_iter().map(|id| id as u32);
            for other in others.filter(|o| *o != p.slot) {
                out.remove(&p.slot);
                out.remove(&other);
            }
        }
        if out.len() == d.pieces.len() + d.parts.len() {
            if let Some(first) = out.iter().min().copied() {
                out.remove(&first);
            }
        }
        out
    }

    /// Whether what holds the body at the end of `way` in `d` holds all of the component the
    /// way goes through: not if that is flexible and the body moves in it by itself.
    fn holds_all(&self, d: &Def, way: &[u32]) -> bool {
        let [first, rest @ ..] = way else {
            return true;
        };
        let part = d.part(*first).filter(|p| p.loose.is_some());
        let Some((d, next)) = part.and_then(|p| Some((self.def(p.def)?, rest.first()?))) else {
            return true;
        };
        !self.mobile(d).contains(next) && self.holds_all(d, rest)
    }

    /// Why definition `def` would not move if it was flexible: nothing in it has a mate to
    /// another of it, or the shape of what has follows the other's.
    pub fn stiff(&self, def: u64) -> Option<&'static str> {
        let d = self.def(def)?;
        let mated = d.joints.iter().any(|j| j.from.first() != j.to.first());
        match self.mobile(d).is_empty() {
            false => None,
            true if mated => {
                Some("What is mated in it has its shape from each other: it moves as one")
            }
            true => Some("Nothing in it is mated to another part of it: there is nothing to move"),
        }
    }

    /// The component that moves as one with component `id`, if it is in none that is flexible:
    /// the outermost that is not open.
    pub fn unit(&self, id: u64) -> Option<u64> {
        let chain = self.chain();
        self.way_out(id).into_iter().rfind(|c| !chain.contains(c))
    }

    /// Whether component `id` can be made flexible or rigid here: it is in no component, or in
    /// the one that is open.
    pub fn may_bend(&self, id: u64) -> bool {
        self.comp(id)
            .is_some_and(|c| c.parent.is_none() || c.parent == self.open)
    }

    /// Component `id` and all those in it.
    pub fn under(&self, id: u64) -> HashSet<u64> {
        let mut kids: HashMap<u64, Vec<u64>> = HashMap::new();
        for c in &self.comps {
            if let Some(p) = c.parent {
                kids.entry(p).or_default().push(c.id);
            }
        }
        let (mut out, mut stack) = (HashSet::new(), vec![id]);
        while let Some(at) = stack.pop() {
            if out.insert(at) {
                stack.extend(kids.get(&at).into_iter().flatten());
            }
        }
        out
    }

    /// Whether definition `def` is, or has anywhere in it, definition `other`.
    pub fn contains(&self, def: u64, other: u64) -> bool {
        let (mut seen, mut stack) = (HashSet::new(), vec![def]);
        while let Some(at) = stack.pop() {
            if at == other {
                return true;
            }
            if let Some(d) = self.def(at).filter(|_| seen.insert(at)) {
                stack.extend(d.parts.iter().map(|p| p.def));
                // (what follows another has all that is in that)
                stack.extend(d.like.as_ref().map(|l| l.of));
            }
        }
        false
    }

    /// A name for another component of `def`.
    pub(crate) fn next_name(&self, def: u64) -> String {
        let part = self.part_of(def);
        let base = self.def(part).map_or("", |d| d.name.as_str());
        let of: HashSet<u64> = (self.defs.iter())
            .map(|d| d.id)
            .filter(|d| self.part_of(*d) == part)
            .collect();
        let last = self
            .comps
            .iter()
            .filter(|c| of.contains(&c.def))
            .filter_map(|c| c.name.rsplit_once(':')?.1.parse::<u32>().ok())
            .max();
        format!("{base}:{}", last.unwrap_or(0) + 1)
    }
}

/// Where everything is, by number.
pub(crate) struct Index {
    comp: HashMap<u64, usize>,
    def: HashMap<u64, usize>,
    /// The bodies and the components directly in a component.
    bodies: HashMap<u64, Vec<usize>>,
    kids: HashMap<u64, Vec<usize>>,
    chain: HashSet<u64>,
    /// The components, each after the one it is in.
    pub(crate) order: Vec<usize>,
    /// The flexible ones that are so here (neither open nor in one that is rigid), with what
    /// moves in them by itself.
    bends: HashMap<u64, Arc<HashSet<u32>>>,
}

impl Index {
    pub(crate) fn of(m: &Model) -> Index {
        let a = &m.assembly;
        let mut kids: HashMap<u64, Vec<usize>> = HashMap::new();
        let mut order = Vec::with_capacity(a.comps.len());
        for (i, c) in a.comps.iter().enumerate() {
            match c.parent {
                Some(p) => kids.entry(p).or_default().push(i),
                None => order.push(i),
            }
        }
        let mut k = 0;
        while k < order.len() {
            if let Some(more) = kids.get(&a.comps[order[k]].id) {
                order.extend(more);
            }
            k += 1;
        }
        let mut bodies: HashMap<u64, Vec<usize>> = HashMap::new();
        for (i, b) in m.list.iter().enumerate() {
            if let Some(p) = b.member {
                bodies.entry(p.comp).or_default().push(i);
            }
        }
        let mut ix = Index {
            comp: a.comps.iter().enumerate().map(|(i, c)| (c.id, i)).collect(),
            def: a.defs.iter().enumerate().map(|(i, d)| (d.id, i)).collect(),
            bodies,
            kids,
            chain: a.chain().into_iter().collect(),
            order,
            bends: HashMap::new(),
        };
        if a.comps.iter().any(|c| c.loose) {
            let mut moving: HashMap<u64, Arc<HashSet<u32>>> = HashMap::new();
            for &i in &ix.order {
                let c = &a.comps[i];
                let free = |p: u64| ix.chain.contains(&p) || ix.bends.contains_key(&p);
                if c.loose && !ix.chain.contains(&c.id) && c.parent.is_none_or(free) {
                    let what = moving.entry(c.def).or_insert_with(|| {
                        let d = ix.def.get(&c.def).map(|&d| &a.defs[d]);
                        Arc::new(d.map_or_else(HashSet::new, |d| a.mobile(d)))
                    });
                    ix.bends.insert(c.id, what.clone());
                }
            }
        }
        ix
    }

    /// Whether component `comp` is flexible here.
    pub(crate) fn bends(&self, comp: u64) -> bool {
        self.bends.contains_key(&comp)
    }

    /// Whether the body or component in place `slot` of component `comp` moves by itself, as
    /// that is flexible.
    fn moves(&self, comp: u64, slot: u32) -> bool {
        self.bends.get(&comp).is_some_and(|m| m.contains(&slot))
    }

    /// Whether what is in place `slot` of component `comp` is where its mates have it and not
    /// where the definition does.
    pub(crate) fn by_itself(&self, comp: u64, slot: u32) -> bool {
        self.chain.contains(&comp) || self.moves(comp, slot)
    }

    pub(crate) fn bodies(&self, comp: u64) -> &[usize] {
        self.bodies.get(&comp).map_or(&[], |v| v)
    }

    pub(crate) fn kids(&self, comp: u64) -> &[usize] {
        self.kids.get(&comp).map_or(&[], |v| v)
    }

    /// The component that what is in place `slot` of component `comp` moves as one with: the
    /// outermost around it that is not open, or that is in a flexible one and moves there.
    fn unit(&self, a: &Assembly, comp: u64, slot: u32) -> Option<u64> {
        let (mut at, mut slot, mut out) = (Some(comp), slot, None);
        while let Some(id) = at {
            if self.by_itself(id, slot) {
                break;
            }
            out = Some(id);
            let c = &a.comps[*self.comp.get(&id)?];
            (at, slot) = (c.parent, c.slot);
        }
        out
    }
}

/// The history of `b` and its rolled back part, taken elsewhere as `f` says.
fn taken_whole(b: &mut Body, f: &dyn Fn(u64) -> Taken) {
    let whole = whole_geometry(b);
    if followed(&whole).is_empty() {
        return;
    }
    if let Some(geom) = taken(&whole, f) {
        put_whole(b, geom);
    }
}

/// The history of `b` in place of what it had, as far rolled back and with the same steps
/// left out.
pub(crate) fn put_whole(b: &mut Body, geom: Geometry) {
    let back = b.tail.len();
    crate::model::roll_to(b, usize::MAX);
    let left_out = crate::steps::out_of(&b.geom);
    b.geom = geom;
    b.tail = Default::default();
    if !left_out.is_empty() {
        crate::model::suppress(b, &left_out);
    }
    if back > 0 {
        let all = crate::model::history(&b.geom).len();
        crate::model::roll_to(b, all.saturating_sub(back));
    }
}

/// Body `i` of component `comp` as a body of its definition.
pub(crate) fn canonical(m: &Model, ix: &Index, i: usize, comp: &Comp) -> Body {
    let mut b = m.list[i].clone();
    let at = placed(&b).then(&comp.at.inverse());
    place(&mut b, &at);
    b.id = b.member.map_or(0, |x| x.slot as u64);
    let beside: HashMap<u64, u64> = ix
        .bodies(comp.id)
        .iter()
        .filter_map(|&k| Some((m.list[k].id, m.list[k].member?.slot as u64)))
        .collect();
    taken_whole(&mut b, &|id| match beside.get(&id) {
        Some(slot) => Taken::As(*slot, comp.at),
        None => Taken::Gone,
    });
    b.mates.clear();
    b.member = None;
    b
}

/// The shape of definition body `piece` in the component at `at` whose bodies have the
/// numbers `ids` (by place).
pub(crate) fn expanded(piece: &Body, ids: &HashMap<u32, u64>, at: &Xform) -> Body {
    let mut b = piece.clone();
    let back = at.inverse();
    taken_whole(&mut b, &|slot| match ids.get(&(slot as u32)) {
        Some(id) => Taken::As(*id, back),
        None => Taken::Gone,
    });
    b
}

/// Whether a body is as its definition has it, but for its place.
fn same_shape(a: &Body, b: &Body) -> bool {
    a.rev == b.rev
        && a.name == b.name
        && a.color == b.color
        && a.density == b.density
        && a.xf == b.xf
        && a.callouts == b.callouts
        && (Arc::ptr_eq(&a.looks, &b.looks) || a.looks == b.looks)
        && a.card == b.card
}

fn same_bindings(a: &[Binding], b: &[&Binding]) -> bool {
    a.len() == b.len()
        && a.iter()
            .zip(b)
            .all(|(x, y)| x.at == y.at && x.field == y.field && x.expr == y.expr)
}

/// Bodies whose component is gone stand by themselves; a second body in a place gets one of
/// its own; components with nothing in them go.
fn tidy(m: &mut Model) -> bool {
    let ix = Index::of(m);
    let mut any = false;
    let lost = |c: &Comp| {
        !ix.def.contains_key(&c.def) || c.parent.is_some_and(|p| !ix.comp.contains_key(&p))
    };
    if m.assembly.comps.iter().any(lost) {
        let a = Arc::make_mut(&mut m.assembly);
        a.comps.retain(|c| !lost(c));
        any = true;
    }
    let mut seen: HashSet<(u64, u32)> = HashSet::with_capacity(m.list.len());
    for b in &mut m.list {
        let Some(p) = &mut b.member else {
            continue;
        };
        if !ix.comp.contains_key(&p.comp) {
            b.member = None;
            any = true;
        } else if p.slot != NEW && !seen.insert((p.comp, p.slot)) {
            if ix.chain.contains(&p.comp) {
                p.slot = NEW;
            } else {
                b.member = None;
            }
            any = true;
        }
    }
    // (one emptied may empty the one around it)
    loop {
        let ix = Index::of(m);
        let empty = |c: &Comp| ix.bodies(c.id).is_empty() && ix.kids(c.id).is_empty();
        if !m.assembly.comps.iter().any(empty) {
            break;
        }
        Arc::make_mut(&mut m.assembly).comps.retain(|c| !empty(c));
        any = true;
    }
    if m.assembly
        .open
        .is_some_and(|id| m.assembly.comp(id).is_none())
    {
        Arc::make_mut(&mut m.assembly).open = None;
        any = true;
    }
    any
}

/// Where what is in place `slot` of `def` is, in its frame: as `poses` say, if it is a flexible
/// component held so.
fn spot(def: &Def, poses: Option<&Poses>, slot: u32) -> Option<Xform> {
    let posed = poses.and_then(|p| p.at.get(&slot).copied());
    posed
        .or_else(|| Some(def.part(slot)?.at))
        .or_else(|| Some(placed(&def.piece(slot)?.body)))
}

/// How the flexible component in place `slot` of `def` stands, where that is as `poses` say.
fn spots<'a>(def: &'a Def, poses: Option<&'a Poses>, slot: u32) -> Option<&'a Poses> {
    let posed = poses.and_then(|p| p.kids.get(&slot));
    posed.or_else(|| def.part(slot)?.loose.as_ref())
}

/// Closed components follow a body of theirs that was moved. `was`: where those that moved
/// were.
fn motions(m: &mut Model, was: &mut HashMap<u64, Xform>) -> bool {
    let ix = Index::of(m);
    let a = &m.assembly;
    let mut to: Vec<(usize, Xform)> = Vec::new();
    for &i in &ix.order {
        let c = &a.comps[i];
        let outer = c.parent.is_none_or(|p| ix.by_itself(p, c.slot));
        if !outer || ix.chain.contains(&c.id) {
            continue;
        }
        // what moves as one with it, with where it lies in it
        let mut stack = vec![(i, Xform::IDENTITY, None)];
        'unit: while let Some((k, at, poses)) = stack.pop() {
            let part = &a.comps[k];
            let def = &a.defs[ix.def[&part.def]];
            let here = at.then(&c.at);
            for &j in ix.bodies(part.id) {
                let b = &m.list[j];
                let slot = b.member.map_or(NEW, |x| x.slot);
                let Some(rel) = spot(def, poses, slot).filter(|_| !ix.moves(part.id, slot)) else {
                    continue;
                };
                let now = placed(b);
                if !near(&rel.then(&here), &now) {
                    to.push((i, rel.then(&at).inverse().then(&now)));
                    break 'unit;
                }
            }
            for &j in ix.kids(part.id) {
                let slot = a.comps[j].slot;
                if ix.moves(part.id, slot) {
                    continue;
                }
                if let Some(rel) = spot(def, poses, slot) {
                    let free = ix.bends.contains_key(&a.comps[j].id);
                    let posed = spots(def, poses, slot).filter(|_| !free);
                    stack.push((j, rel.then(&at), posed));
                }
            }
        }
    }
    let any = !to.is_empty();
    if any {
        let a = Arc::make_mut(&mut m.assembly);
        for (i, at) in to {
            was.entry(a.comps[i].id).or_insert(a.comps[i].at);
            a.comps[i].at = at;
        }
    }
    any
}

/// How flexible component `comp` stands (none for one that is not).
pub(crate) fn stance(m: &Model, ix: &Index, comp: u64) -> Option<Poses> {
    let a = &m.assembly;
    let c = &a.comps[*ix.comp.get(&comp)?];
    if !c.loose {
        return None;
    }
    let def = &a.defs[*ix.def.get(&c.def)?];
    if let Some(held) = &c.held {
        return Some(fitted(a, def, held));
    }
    let moving = match ix.bends.get(&comp) {
        Some(m) => m.clone(),
        None => Arc::new(a.mobile(def)),
    };
    let back = c.at.inverse();
    let mut out = Poses::default();
    for &i in ix.bodies(comp) {
        let b = &m.list[i];
        if let Some(slot) = b.member.map(|p| p.slot).filter(|s| moving.contains(s)) {
            out.at.insert(slot, placed(b).then(&back));
        }
    }
    for &k in ix.kids(comp) {
        let kid = &a.comps[k];
        if moving.contains(&kid.slot) {
            out.at.insert(kid.slot, kid.at.then(&back));
        }
        if let Some(p) = stance(m, ix, kid.id) {
            out.kids.insert(kid.slot, p);
        }
    }
    let own = joints(m, ix, comp);
    out.values = own.iter().filter_map(|(j, ..)| Value::of(j)).collect();
    Some(out)
}

/// How a flexible component of `def` stands as the definition has it.
fn at_rest(a: &Assembly, def: &Def) -> Poses {
    let moving = a.mobile(def);
    let at = |slot: &u32| Some((*slot, spot(def, None, *slot)?));
    Poses {
        at: moving.iter().filter_map(at).collect(),
        values: def.joints.iter().filter_map(Value::of).collect(),
        kids: (def.parts.iter())
            .filter_map(|p| Some((p.slot, p.loose.clone()?)))
            .collect(),
    }
}

/// `poses` for a flexible component of `def` as that is by now: of what moves in it still, and
/// what has come to move as the definition has it.
pub(crate) fn fitted(a: &Assembly, def: &Def, poses: &Poses) -> Poses {
    let mut out = at_rest(a, def);
    for (slot, at) in &mut out.at {
        *at = poses.at.get(slot).copied().unwrap_or(*at);
    }
    let mut left: Vec<&Value> = poses.values.iter().collect();
    let same = |a: &Value, b: &Value| (&a.from, &a.to, a.kind) == (&b.from, &b.to, b.kind);
    for v in &mut out.values {
        if let Some(n) = left.iter().position(|x| same(x, v)) {
            v.state = left.remove(n).state;
        }
    }
    for (slot, kid) in &mut out.kids {
        let of = def.part(*slot).and_then(|p| a.def(p.def));
        if let (Some(of), Some(p)) = (of, poses.kids.get(slot)) {
            *kid = fitted(a, of, p);
        }
    }
    out
}

/// What definitions say of the flexible components in them goes along with what those are
/// made of.
fn fit(m: &mut Model) -> bool {
    let a = m.assembly.clone();
    let mut any = false;
    for (i, d) in a.defs.iter().enumerate() {
        for (k, p) in d.parts.iter().enumerate() {
            let (Some(poses), Some(def)) = (&p.loose, a.def(p.def)) else {
                continue;
            };
            let now = fitted(&a, def, poses);
            if !now.like(poses) {
                Arc::make_mut(&mut m.assembly).defs[i].parts[k].loose = Some(now);
                any = true;
            }
        }
    }
    any
}

/// Flexible component `comp` stood as `to` says; what that does not know stays.
pub(crate) fn spread(m: &mut Model, comp: u64, to: &Poses) {
    let ix = Index::of(m);
    let Some(&c) = ix.comp.get(&comp) else {
        return;
    };
    let at = m.assembly.comps[c].at;
    for &i in ix.bodies(comp) {
        let slot = m.list[i].member.map(|p| p.slot);
        if let Some(x) = slot.and_then(|s| to.at.get(&s)) {
            place(&mut m.list[i], &x.then(&at));
        }
    }
    for &k in ix.kids(comp) {
        let (id, slot, now) = {
            let kid = &m.assembly.comps[k];
            (kid.id, kid.slot, kid.at)
        };
        if let Some(x) = to.at.get(&slot).map(|x| x.then(&at)) {
            if !near(&x, &now) {
                shift(m, id, &now.inverse().then(&x));
            }
        }
        if let Some(p) = to.kids.get(&slot) {
            spread(m, id, p);
        }
    }
    give_values(m, &ix, comp, &to.values);
}

/// The mates of component `comp` that `values` are of have those.
fn give_values(m: &mut Model, ix: &Index, comp: u64, values: &[Value]) -> bool {
    if values.is_empty() {
        return false;
    }
    let mut left: Vec<&Value> = values.iter().collect();
    let mut any = false;
    for (j, i, k) in joints(m, ix, comp) {
        if let Some(n) = left.iter().position(|v| v.is_of(&j)) {
            any |= left.remove(n).give(&mut m.list[i].mates[k]);
        }
    }
    any
}

/// Flexible components that are open stand as their definitions have them, and how they stood
/// is kept until they are closed.
fn hold(m: &mut Model) -> bool {
    let a = &m.assembly;
    if a.comps.iter().all(|c| !c.loose && c.held.is_none()) {
        return false;
    }
    let chain = a.chain();
    let closed = |c: &&Comp| c.held.is_some() && !chain.contains(&c.id);
    let mut left: Vec<(usize, u64)> = (a.comps.iter().filter(closed))
        .map(|c| (a.way_out(c.id).len(), c.id))
        .collect();
    // (from the inside out, and in the other way)
    left.sort_unstable_by(|a, b| b.cmp(a));
    let opened = |c: &&u64| a.comp(**c).is_some_and(|c| c.loose && c.held.is_none());
    let entered: Vec<u64> = chain.iter().rev().filter(opened).copied().collect();
    let any = !(left.is_empty() && entered.is_empty());
    for (_, id) in left {
        if let Some(held) = comp_mut(m, id).and_then(|c| c.held.take()) {
            let a = m.assembly.clone();
            if let Some(def) = a.def_of(id) {
                spread(m, id, &fitted(&a, def, &held));
            }
        }
    }
    for id in entered {
        let held = stance(m, &Index::of(m), id);
        let a = m.assembly.clone();
        let rest = a.def_of(id).map(|d| at_rest(&a, d));
        if let (Some(held), Some(rest)) = (held, rest) {
            spread(m, id, &rest);
            if let Some(c) = comp_mut(m, id) {
                c.held = Some(Arc::new(held));
            }
        }
    }
    any
}

fn comp_mut(m: &mut Model, id: u64) -> Option<&mut Comp> {
    let a = Arc::make_mut(&mut m.assembly);
    a.comps.iter_mut().find(|c| c.id == id)
}

/// Makes component `comp` flexible, or rigid again: it then stands as its definition has it.
pub fn bend(
    m: &mut Model,
    bindings: &mut Vec<Binding>,
    next_id: &mut u64,
    comp: u64,
    loose: bool,
) -> Result<(), &'static str> {
    settle(m, bindings, next_id);
    let a = m.assembly.clone();
    let (Some(c), Some(def)) = (a.comp(comp), a.def_of(comp)) else {
        return Err("The component is gone");
    };
    if c.loose == loose {
        return Ok(());
    }
    if !a.may_bend(comp) {
        return Err("Edit in place the component it is in first");
    }
    if loose {
        if let Some(why) = a.stiff(def.id) {
            return Err(why);
        }
    } else if c.held.is_none() {
        spread(m, comp, &at_rest(&a, def));
    }
    if let Some(c) = comp_mut(m, comp) {
        (c.loose, c.held) = (loose, None);
    }
    settle(m, bindings, next_id);
    Ok(())
}

/// Component `comp`, just put in, is flexible and stands as `like` does, if that is flexible.
pub fn bend_like(
    m: &mut Model,
    bindings: &mut Vec<Binding>,
    next_id: &mut u64,
    comp: u64,
    like: u64,
) {
    if let Some(stands) = stance(m, &Index::of(m), like) {
        bend_to(m, bindings, next_id, comp, &stands);
    }
}

/// Component `comp`, just put in, is flexible and stands as `stands` says.
pub fn bend_to(
    m: &mut Model,
    bindings: &mut Vec<Binding>,
    next_id: &mut u64,
    comp: u64,
    stands: &Poses,
) {
    bend_now(m, comp, stands);
    settle(m, bindings, next_id);
}

pub(crate) fn bend_now(m: &mut Model, comp: u64, stands: &Poses) {
    if let Some(c) = comp_mut(m, comp) {
        c.loose = true;
    }
    spread(m, comp, stands);
}

/// A body changed in one component is changed in its definition and in all the others.
fn shapes(m: &mut Model, bindings: &mut Vec<Binding>) -> bool {
    let ix = Index::of(m);
    let mut bound: HashMap<u64, Vec<&Binding>> = HashMap::new();
    // (where a component stands is its own, and no matter of the part's)
    for b in bindings.iter().filter(|b| !b.is_place()) {
        bound.entry(b.body).or_default().push(b);
    }
    let of = |id: u64| bound.get(&id).map_or(&[][..], |v| v);
    let a = &m.assembly;
    // the body each changed place takes its shape from: the one changed last
    let mut from: HashMap<(usize, u32), usize> = HashMap::new();
    let mut at = Vec::with_capacity(m.list.len());
    for (i, b) in m.list.iter().enumerate() {
        let Some(p) = b.member else {
            continue;
        };
        let d = ix.def[&a.comps[ix.comp[&p.comp]].def];
        let Some(piece) = a.defs[d].piece(p.slot) else {
            continue;
        };
        at.push((i, d, p));
        let same = same_shape(&piece.body, b)
            && same_bindings(&piece.bindings, of(b.id))
            && (piece.body.used == b.used || !ix.chain.contains(&p.comp));
        if !same {
            let best = from.entry((d, p.slot)).or_insert(i);
            if m.list[*best].rev < b.rev {
                *best = i;
            }
        }
    }
    if from.is_empty() {
        return false;
    }
    let new: Vec<(usize, Piece)> = from
        .iter()
        .map(|(&(d, slot), &i)| {
            let comp = m.list[i].member.map_or(0, |p| p.comp);
            let body = canonical(m, &ix, i, &a.comps[ix.comp[&comp]]);
            let bindings = of(m.list[i].id).iter().map(|b| (*b).clone()).collect();
            let piece = Piece {
                slot,
                body,
                bindings,
            };
            (d, piece)
        })
        .collect();
    // the others whose bindings change
    let mut rebind: HashMap<u64, Vec<Binding>> = HashMap::new();
    let used_changed: HashSet<(usize, u32)> = new
        .iter()
        .filter(|(d, p)| {
            a.defs[*d]
                .piece(p.slot)
                .is_some_and(|was| was.body.used != p.body.used)
        })
        .map(|(d, p)| (*d, p.slot))
        .collect();
    for &(i, d, p) in &at {
        if from.contains_key(&(d, p.slot)) {
            let piece = new.iter().find(|(k, x)| *k == d && x.slot == p.slot);
            let id = m.list[i].id;
            if let Some((_, piece)) = piece {
                if !same_bindings(&piece.bindings, of(id)) {
                    rebind.insert(id, piece.bindings.clone());
                }
            }
        }
    }
    let a = Arc::make_mut(&mut m.assembly);
    for (d, mut piece) in new {
        if let Some(old) = a.defs[d].pieces.iter_mut().find(|p| p.slot == piece.slot) {
            // (its place is seen to by itself)
            (piece.body.pos, piece.body.rot) = (old.body.pos, old.body.rot);
            *old = piece;
        }
    }
    let a = &m.assembly;
    let mut out: Vec<(usize, Body)> = Vec::new();
    for (i, d, p) in at {
        if !from.contains_key(&(d, p.slot)) {
            continue;
        }
        let b = &m.list[i];
        let Some(piece) = a.defs[d].piece(p.slot) else {
            continue;
        };
        let used = used_changed.contains(&(d, p.slot)) && b.used != piece.body.used;
        if same_shape(&piece.body, b) && !used {
            continue;
        }
        let comp = &a.comps[ix.comp[&p.comp]];
        let shape = if piece.body.rev == b.rev {
            (b.geom.clone(), b.tail.clone())
        } else {
            let ids = ix
                .bodies(p.comp)
                .iter()
                .filter_map(|&k| Some((m.list[k].member?.slot, m.list[k].id)))
                .collect();
            let e = expanded(&piece.body, &ids, &comp.at);
            (e.geom, e.tail)
        };
        let from = &piece.body;
        out.push((
            i,
            Body {
                id: b.id,
                name: from.name.clone(),
                geom: shape.0,
                tail: shape.1,
                xf: from.xf,
                rot: b.rot,
                pos: b.pos,
                color: from.color,
                density: from.density,
                mates: b.mates.clone(),
                callouts: from.callouts.clone(),
                looks: from.looks.clone(),
                card: from.card.clone(),
                visible: if used { from.visible } else { b.visible },
                used: if used { from.used } else { b.used },
                rev: from.rev,
                member: b.member,
            },
        ));
    }
    for (i, b) in out {
        m.list[i] = b;
    }
    if !rebind.is_empty() {
        bindings.retain(|b| b.is_place() || !rebind.contains_key(&b.body));
        let mut rebind: Vec<_> = rebind.into_iter().collect();
        rebind.sort_unstable_by_key(|(id, _)| *id);
        for (id, list) in rebind {
            bindings.extend(list.into_iter().map(|b| Binding { body: id, ..b }));
        }
    }
    true
}

/// Component `comp` gets the bodies and components its definition has and it has not.
pub(crate) fn realise(m: &mut Model, bindings: &mut Vec<Binding>, next_id: &mut u64, comp: u64) {
    let Some(c) = m.assembly.comp(comp).cloned() else {
        return;
    };
    let a = m.assembly.clone();
    let Some(def) = a.def(c.def) else {
        return;
    };
    let mut ids: HashMap<u32, u64> = m
        .list
        .iter()
        .filter_map(|b| Some((b.member.filter(|p| p.comp == comp)?.slot, b.id)))
        .collect();
    let mut fresh = Vec::new();
    for p in &def.pieces {
        if let std::collections::hash_map::Entry::Vacant(e) = ids.entry(p.slot) {
            e.insert(*next_id);
            fresh.push((p, *next_id));
            *next_id += 1;
        }
    }
    for (p, id) in fresh {
        let mut b = expanded(&p.body, &ids, &c.at);
        let at = placed(&b).then(&c.at);
        place(&mut b, &at);
        b.id = id;
        b.member = Some(Member {
            slot: p.slot,
            def: c.def,
            part: c.def,
            ..Member::new(comp)
        });
        m.list.push(b);
        bindings.extend(p.bindings.iter().map(|b| Binding {
            body: id,
            ..b.clone()
        }));
    }
    for p in &def.parts {
        let there = a
            .comps
            .iter()
            .any(|k| k.parent == Some(comp) && k.slot == p.slot);
        if there {
            continue;
        }
        let id = *next_id;
        *next_id += 1;
        Arc::make_mut(&mut m.assembly).comps.push(Comp {
            id,
            def: p.def,
            name: p.name.clone(),
            parent: Some(comp),
            slot: p.slot,
            at: p.at.then(&c.at),
            loose: p.loose.is_some(),
            held: None,
            apart: None,
        });
        realise(m, bindings, next_id, id);
        wire(m, id);
        if let Some(stands) = &p.loose {
            spread(m, id, stands);
        }
    }
}

/// Every body in component `comp`, by the places on the way to it.
fn ways(m: &Model, ix: &Index, comp: u64) -> Vec<(Vec<u32>, usize)> {
    let mut out = Vec::new();
    let mut stack = vec![(comp, Vec::new())];
    while let Some((id, way)) = stack.pop() {
        let on = |slot: u32| -> Vec<u32> { way.iter().copied().chain([slot]).collect() };
        for &i in ix.bodies(id) {
            if let Some(p) = m.list[i].member {
                out.push((on(p.slot), i));
            }
        }
        for &k in ix.kids(id) {
            let c = &m.assembly.comps[k];
            stack.push((c.id, on(c.slot)));
        }
    }
    out
}

/// The mates of the bodies in component `comp` that are its own: between two bodies that no
/// component in it has both of. Each with its body and its number there.
pub(crate) fn joints(m: &Model, ix: &Index, comp: u64) -> Vec<(Joint, usize, usize)> {
    let ways = ways(m, ix, comp);
    let by_id: HashMap<u64, &Vec<u32>> = ways.iter().map(|(w, i)| (m.list[*i].id, w)).collect();
    let mut out = Vec::new();
    for (from, i) in &ways {
        for (k, mate) in m.list[*i].mates.iter().enumerate() {
            let Some(to) = by_id.get(&mate.to) else {
                continue;
            };
            if from.len() > 1 && to.len() > 1 && from[0] == to[0] {
                continue;
            }
            let follow = mate.follow.as_ref();
            let lead = follow.and_then(|f| by_id.get(&f.body).map(|w| (*w).clone()));
            let mut mate = Mate {
                to: 0,
                ..mate.clone()
            };
            if lead.is_none() {
                mate.follow = None;
            } else if let Some(f) = &mut mate.follow {
                f.body = 0;
            }
            let joint = Joint {
                from: from.clone(),
                to: (*to).clone(),
                lead,
                mate,
            };
            out.push((joint, *i, k));
        }
    }
    out.sort_by(|a, b| (&a.0.from, a.2).cmp(&(&b.0.from, b.2)));
    // the mate another follows by its number among these of its body
    let mut rank: HashMap<(&[u32], usize), usize> = HashMap::new();
    let mut of: HashMap<&[u32], usize> = HashMap::new();
    for (j, _, k) in &out {
        let n = of.entry(&j.from).or_default();
        rank.insert((&j.from, *k), *n);
        *n += 1;
    }
    let ranks: Vec<Option<usize>> = out
        .iter()
        .map(|(j, ..)| {
            let f = j.mate.follow.as_ref()?;
            rank.get(&(j.lead.as_deref()?, f.mate)).copied()
        })
        .collect();
    for ((j, ..), r) in out.iter_mut().zip(ranks) {
        match (r, &mut j.mate.follow) {
            (Some(r), Some(f)) => f.mate = r,
            _ => (j.mate.follow, j.lead) = (None, None),
        }
    }
    out
}

/// The mates of component `comp` as its definition has them.
pub(crate) fn wire(m: &mut Model, comp: u64) {
    let Some(def) = m.assembly.def_of(comp) else {
        return;
    };
    let new = def.joints.clone();
    let ix = Index::of(m);
    let mut old: HashMap<usize, HashSet<usize>> = HashMap::new();
    // (a flexible one stays as it stands)
    let own = !ix.chain.contains(&comp) && m.assembly.comp(comp).is_some_and(|c| c.loose);
    let mut stands = Vec::new();
    for (j, i, k) in joints(m, &ix, comp) {
        old.entry(i).or_default().insert(k);
        stands.extend(Value::of(&j).filter(|_| own));
    }
    if new.is_empty() && old.is_empty() {
        return;
    }
    for (i, gone) in old {
        let mut k = 0;
        m.list[i].mates.retain(|_| {
            k += 1;
            !gone.contains(&(k - 1))
        });
    }
    let at: HashMap<Vec<u32>, usize> = ways(m, &ix, comp).into_iter().collect();
    let mut put: HashMap<usize, Vec<usize>> = HashMap::new();
    let mut leads = Vec::new();
    for j in new {
        let (Some(&i), Some(&to)) = (at.get(&j.from), at.get(&j.to)) else {
            continue;
        };
        let k = m.list[i].mates.len();
        put.entry(i).or_default().push(k);
        if let Some(l) = j.lead.and_then(|w| at.get(&w).copied()) {
            leads.push((i, k, l));
        }
        let to = m.list[to].id;
        m.list[i].mates.push(Mate { to, ..j.mate });
    }
    for (i, k, l) in leads {
        let id = m.list[l].id;
        let follow = &mut m.list[i].mates[k].follow;
        let there = follow.as_ref().and_then(|f| put.get(&l)?.get(f.mate));
        match (there, follow.as_mut()) {
            (Some(&n), Some(f)) => (f.body, f.mate) = (id, n),
            _ => *follow = None,
        }
    }
    give_values(m, &ix, comp, &stands);
}

/// What was added to or deleted from a component is so in its definition and in all the
/// others; one emptied of a body while closed parts from them.
fn structure(m: &mut Model, bindings: &mut Vec<Binding>, next_id: &mut u64) -> bool {
    let mut any = false;
    // additions
    let ix = Index::of(m);
    let mut grown: Vec<(u64, u64)> = Vec::new();
    for &i in &ix.order {
        let c = m.assembly.comps[i].clone();
        let d = ix.def[&c.def];
        let known = |a: &Assembly, slot: u32| {
            a.defs[d].piece(slot).is_some() || a.defs[d].part(slot).is_some()
        };
        let strange = |m: &Model, k: &usize| {
            m.list[*k]
                .member
                .is_some_and(|p| !known(&m.assembly, p.slot))
        };
        let mut bodies = ix.bodies(c.id).to_vec();
        bodies.retain(|k| strange(m, k));
        let kids: Vec<usize> = ix
            .kids(c.id)
            .iter()
            .copied()
            .filter(|&k| !known(&m.assembly, m.assembly.comps[k].slot))
            .collect();
        if bodies.is_empty() && kids.is_empty() {
            continue;
        }
        grown.push((c.def, c.id));
        let mut slot = m.assembly.defs[d].free_slot();
        for &k in &bodies {
            if let Some(p) = &mut m.list[k].member {
                p.slot = slot;
            }
            slot += 1;
        }
        let pieces: Vec<Piece> = bodies
            .iter()
            .map(|&k| {
                let id = m.list[k].id;
                Piece {
                    slot: m.list[k].member.map_or(0, |p| p.slot),
                    body: canonical(m, &ix, k, &c),
                    bindings: (bindings.iter())
                        .filter(|b| b.body == id && !b.is_place())
                        .cloned()
                        .collect(),
                }
            })
            .collect();
        let stands: Vec<Option<Poses>> = (kids.iter())
            .map(|&k| stance(m, &ix, m.assembly.comps[k].id))
            .collect();
        let a = Arc::make_mut(&mut m.assembly);
        a.defs[d].pieces.extend(pieces);
        let back = c.at.inverse();
        for (k, loose) in kids.into_iter().zip(stands) {
            a.comps[k].slot = slot;
            let part = Place {
                slot,
                def: a.comps[k].own(),
                name: a.comps[k].name.clone(),
                at: a.comps[k].at.then(&back),
                loose,
            };
            a.defs[d].parts.push(part);
            slot += 1;
        }
    }
    for (def, by) in grown {
        any = true;
        let others: Vec<u64> = m
            .assembly
            .comps
            .iter()
            .filter(|c| c.def == def && c.id != by)
            .map(|c| c.id)
            .collect();
        for id in others {
            realise(m, bindings, next_id, id);
        }
    }
    // deletions
    let ix = Index::of(m);
    let a = m.assembly.clone();
    let mut missing: HashMap<u64, Vec<(u64, Vec<u32>)>> = HashMap::new();
    for &i in &ix.order {
        let c = &a.comps[i];
        let def = &a.defs[ix.def[&c.def]];
        let have = ix.bodies(c.id).len() + ix.kids(c.id).len();
        if have == def.pieces.len() + def.parts.len() {
            continue;
        }
        let mut there: HashSet<u32> = HashSet::new();
        there.extend(
            ix.bodies(c.id)
                .iter()
                .filter_map(|&k| Some(m.list[k].member?.slot)),
        );
        there.extend(ix.kids(c.id).iter().map(|&k| a.comps[k].slot));
        let slots = def.pieces.iter().map(|p| p.slot);
        let slots = slots.chain(def.parts.iter().map(|p| p.slot));
        let gone: Vec<u32> = slots.filter(|s| !there.contains(s)).collect();
        if !gone.is_empty() {
            missing.entry(c.def).or_default().push((c.id, gone));
        }
    }
    let mut dead: HashSet<(u64, u32)> = HashSet::new();
    for (def, list) in missing {
        any = true;
        let all = a.count(def);
        let open = list.iter().find(|(id, _)| ix.chain.contains(id));
        let gone: Vec<u32> = match open {
            Some((_, gone)) => gone.clone(),
            None if list.len() == all => list[0]
                .1
                .iter()
                .copied()
                .filter(|s| list.iter().all(|(_, g)| g.contains(s)))
                .collect(),
            None => Vec::new(),
        };
        dead.extend(gone.iter().map(|s| (def, *s)));
        let asm = Arc::make_mut(&mut m.assembly);
        if let Some(d) = asm.defs.iter_mut().find(|d| d.id == def) {
            drop_slots(d, &gone);
        }
        let mut alone = Vec::new();
        if !gone.is_empty() {
            alone.push(def);
        }
        // the rest are no longer of this definition
        for (id, slots) in list {
            let slots: Vec<u32> = slots.into_iter().filter(|s| !gone.contains(s)).collect();
            if !slots.is_empty() {
                let new = own_def(asm, id, next_id);
                // (the same place in the other components around it goes along)
                dead.extend(
                    new.into_iter()
                        .flat_map(|d| slots.iter().map(move |s| (d, *s))),
                );
                if let Some(d) = asm.defs.iter_mut().find(|d| Some(d.id) == new) {
                    drop_slots(d, &slots);
                    alone.push(d.id);
                }
            }
        }
        // (one that lacks something of what it followed is a part by itself)
        for def in alone {
            crate::variant::untie(m, def);
        }
    }
    if any {
        prune(Arc::make_mut(&mut m.assembly));
    }
    if !dead.is_empty() {
        let asm = m.assembly.clone();
        let mut out: HashSet<u64> = HashSet::new();
        for c in &asm.comps {
            let parent = c.parent.and_then(|p| asm.comp(p));
            if parent.is_some_and(|p| dead.contains(&(p.def, c.slot))) {
                out.extend(asm.under(c.id));
            }
        }
        let def: HashMap<u64, u64> = asm.comps.iter().map(|c| (c.id, c.def)).collect();
        m.list.retain(|b| {
            !b.member.is_some_and(|p| {
                out.contains(&p.comp)
                    || def
                        .get(&p.comp)
                        .is_some_and(|d| dead.contains(&(*d, p.slot)))
            })
        });
        let asm = Arc::make_mut(&mut m.assembly);
        asm.comps.retain(|c| !out.contains(&c.id));
    }
    any
}

fn drop_slots(d: &mut Def, gone: &[u32]) {
    d.pieces.retain(|p| !gone.contains(&p.slot));
    d.parts.retain(|p| !gone.contains(&p.slot));
}

/// The mates of definitions to what is in them no more go (see [`standing`]).
pub(crate) fn prune(a: &mut Assembly) {
    let all = a.defs.iter().enumerate();
    let new: Vec<(usize, Vec<Joint>)> = all
        .filter_map(|(i, d)| Some((i, standing(a, d, &d.joints)?)))
        .collect();
    for (i, joints) in new {
        a.defs[i].joints = joints;
    }
}

/// Those of the mates `joints` both bodies of which are in `d`, the ones that followed one of
/// the others following none; `None` where that is all of them.
pub(crate) fn standing(a: &Assembly, d: &Def, joints: &[Joint]) -> Option<Vec<Joint>> {
    let there = |way: &[u32]| {
        let Some((last, outer)) = way.split_last() else {
            return false;
        };
        let inner = outer.iter().try_fold(d, |d, s| a.def(d.part(*s)?.def));
        inner.is_some_and(|d| d.piece(*last).is_some())
    };
    let stays = |j: &Joint| there(&j.from) && there(&j.to);
    let kept: Vec<bool> = joints.iter().map(stays).collect();
    if !kept.contains(&false) {
        return None;
    }
    // (the mate one follows is known by its number among those of its body)
    let of = |lead: &[u32]| {
        let all = joints.iter().enumerate();
        let lead = lead.to_vec();
        all.filter(move |(_, j)| j.from == lead).map(|(k, _)| k)
    };
    let mut out = Vec::new();
    for (j, _) in joints.iter().zip(&kept).filter(|(_, k)| **k) {
        let mut j = j.clone();
        let lead = j.lead.clone().unwrap_or_default();
        let at = (j.mate.follow.as_ref()).and_then(|f| of(&lead).nth(f.mate));
        match (at.filter(|k| kept[*k]), &mut j.mate.follow) {
            (Some(k), Some(f)) => f.mate = of(&lead).filter(|n| *n < k && kept[*n]).count(),
            _ => (j.lead, j.mate.follow) = (None, None),
        }
        out.push(j);
    }
    Some(out)
}

/// Component `comp`, and every closed one it is in, get definitions of their own, copies of
/// those they had; the number of `comp`'s.
fn own_def(a: &mut Assembly, comp: u64, next_id: &mut u64) -> Option<u64> {
    let chain = a.chain();
    let way = a.way_out(comp);
    for &id in way.iter().rev().filter(|c| !chain.contains(c)) {
        let c = a.comp(id)?.clone();
        if a.count(c.def) < 2 {
            continue;
        }
        let mut def = a.def(c.def)?.clone();
        let new = *next_id;
        *next_id += 1;
        def.id = new;
        (def.file, def.within) = (None, None);
        let old = def.name.clone();
        let stem = old
            .rsplit_once(" (")
            .filter(|(_, n)| n.trim_end_matches(')').parse::<u32>().is_ok())
            .map_or(old.as_str(), |(s, _)| s);
        def.name = (2..)
            .map(|k| format!("{stem} ({k})"))
            .find(|n| a.defs.iter().all(|d| d.name != *n))?;
        let name = format!("{}:1", def.name);
        a.defs.push(def);
        // the same place in every other component around it goes with it
        let around = c.parent.and_then(|p| Some(a.comp(p)?.def));
        let places: HashSet<u64> = a
            .comps
            .iter()
            .filter(|k| k.id == id || (around.is_some() && k.slot == c.slot))
            .filter(|k| k.id == id || k.parent.and_then(|p| Some(a.comp(p)?.def)) == around)
            .map(|k| k.id)
            .collect();
        // (named after what it was a copy of, if it was)
        let rename = c.name.starts_with(&format!("{old}:"));
        let of = around.and_then(|d| a.def(d)?.like.as_ref()).map(|l| l.of);
        let of = of.and_then(|d| Some(a.def(d)?.part(c.slot)?.def));
        let like = a.defs.iter_mut().find(|d| Some(d.id) == around);
        if let (Some(l), Some(of)) = (like.and_then(|d| d.like.as_mut()), of) {
            let across = l.parts.get(&c.slot).and_then(|s| s.across);
            let stand = crate::variant::Stand {
                of,
                def: new,
                across,
            };
            l.parts.insert(c.slot, stand);
        }
        for k in a.comps.iter_mut().filter(|k| places.contains(&k.id)) {
            k.be(new);
            if rename {
                k.name = name.clone();
            }
        }
        let place = a.defs.iter_mut().find(|d| Some(d.id) == around);
        let place = place.and_then(|d| d.parts.iter_mut().find(|p| p.slot == c.slot));
        if let Some(p) = place {
            p.def = new;
            if rename {
                p.name = name;
            }
        }
    }
    a.comp(comp).map(|c| c.def)
}

/// What was moved in the open component (and in those around it) is moved in the definition;
/// then every body and component is where its definition has it. `was`: where the components
/// that moved were.
fn places(m: &mut Model, was: &mut HashMap<u64, Xform>) -> bool {
    let mut ix = Index::of(m);
    let a = &m.assembly;
    let mut pieces: Vec<(usize, u32, Xform)> = Vec::new();
    let mut parts: Vec<(usize, u32, Xform)> = Vec::new();
    let mut bent: Vec<(usize, u32, Option<Poses>)> = Vec::new();
    for id in &ix.chain {
        let c = &a.comps[ix.comp[id]];
        let (d, back) = (ix.def[&c.def], c.at.inverse());
        for &i in ix.bodies(*id) {
            let b = &m.list[i];
            let Some(p) = b.member.and_then(|x| a.defs[d].piece(x.slot)) else {
                continue;
            };
            let now = placed(b);
            if !near(&placed(&p.body).then(&c.at), &now) {
                pieces.push((d, p.slot, now.then(&back)));
            }
        }
        for &k in ix.kids(*id) {
            let kid = &a.comps[k];
            if let Some(p) = a.defs[d].part(kid.slot) {
                if !near(&p.at.then(&c.at), &kid.at) {
                    parts.push((d, p.slot, kid.at.then(&back)));
                }
                if kid.loose || p.loose.is_some() {
                    let stands = stance(m, &ix, kid.id);
                    if !alike_poses(p.loose.as_ref(), stands.as_ref()) {
                        bent.push((d, p.slot, stands));
                    }
                }
            }
        }
    }
    let mut any = !(pieces.is_empty() && parts.is_empty() && bent.is_empty());
    if any {
        let a = Arc::make_mut(&mut m.assembly);
        for (d, slot, at) in pieces {
            if let Some(p) = a.defs[d].pieces.iter_mut().find(|p| p.slot == slot) {
                place(&mut p.body, &at);
            }
        }
        for (d, slot, at) in parts {
            if let Some(p) = a.defs[d].parts.iter_mut().find(|p| p.slot == slot) {
                p.at = at;
            }
        }
        for (d, slot, stands) in bent {
            if let Some(p) = a.defs[d].parts.iter_mut().find(|p| p.slot == slot) {
                p.loose = stands;
            }
        }
    }
    // (where the components of this pass are, before it is written down)
    let a = m.assembly.clone();
    let mut at: Vec<Xform> = a.comps.iter().map(|c| c.at).collect();
    let mut moved: Vec<usize> = Vec::new();
    // the flexible ones in rigid ones, as those have them
    let mut posed: HashMap<usize, &Poses> = HashMap::new();
    let mut turned: Vec<(usize, bool)> = Vec::new();
    for &i in &ix.order {
        let c = &a.comps[i];
        let def = &a.defs[ix.def[&c.def]];
        let poses = posed.get(&i).copied();
        for k in ix.kids(c.id).to_vec() {
            let kid = &a.comps[k];
            let Some(to) = spot(def, poses, kid.slot).filter(|_| def.part(kid.slot).is_some())
            else {
                continue;
            };
            let to = to.then(&at[i]);
            if !ix.moves(c.id, kid.slot) && !near(&to, &at[k]) {
                at[k] = to;
                moved.push(k);
            }
            if ix.chain.contains(&c.id) {
                continue;
            }
            // (whether it is flexible here is for what it is in to say)
            let stands = spots(def, poses, kid.slot);
            if kid.loose != stands.is_some() {
                turned.push((k, stands.is_some()));
                if kid.loose {
                    for id in a.under(kid.id) {
                        ix.bends.remove(&id);
                    }
                }
            }
            if let Some(stands) = stands.filter(|_| !ix.bends.contains_key(&kid.id)) {
                posed.insert(k, stands);
            }
        }
        for &k in ix.bodies(c.id) {
            let b = &mut m.list[k];
            let slot = b.member.map_or(NEW, |x| x.slot);
            if ix.moves(c.id, slot) || def.piece(slot).is_none() {
                continue;
            }
            if let Some(to) = spot(def, poses, slot) {
                let to = to.then(&at[i]);
                if !near(&to, &placed(b)) {
                    place(b, &to);
                    any = true;
                }
            }
        }
    }
    if !(moved.is_empty() && turned.is_empty()) {
        any = true;
        let a = Arc::make_mut(&mut m.assembly);
        for k in moved {
            was.entry(a.comps[k].id).or_insert(a.comps[k].at);
            a.comps[k].at = at[k];
        }
        for (k, loose) in turned {
            a.comps[k].loose = loose;
        }
    }
    for (k, stands) in posed {
        any |= give_values(m, &ix, a.comps[k].id, &stands.values);
    }
    any
}

/// What follows another body of a component that moved as a whole has not been left behind by
/// it: the way from the world to its own coordinates goes back by that move first.
fn carry_sources(m: &mut Model, was: &HashMap<u64, Xform>) {
    let ix = Index::of(m);
    let a = &m.assembly;
    let way_out = |comp: u64| {
        let (mut at, mut out) = (Some(comp), Vec::new());
        while let Some(id) = at {
            out.push(id);
            at = ix.comp.get(&id).and_then(|&i| a.comps[i].parent);
        }
        out
    };
    let member: HashMap<u64, u64> = m
        .list
        .iter()
        .filter_map(|b| Some((b.id, b.member?.comp)))
        .collect();
    let mut new = Vec::new();
    for (i, b) in m.list.iter().enumerate() {
        let Some(p) = b.member else {
            continue;
        };
        let out = way_out(p.comp);
        if !out.iter().any(|c| was.contains_key(c)) {
            continue;
        }
        let mut b = b.clone();
        taken_whole(&mut b, &|id| {
            // the innermost component both are in
            let common = member
                .get(&id)
                .and_then(|c| way_out(*c).into_iter().find(|c| out.contains(c)));
            let old = common.and_then(|c| Some((was.get(&c)?, ix.comp.get(&c)?)));
            match old {
                Some((old, &k)) => Taken::As(id, a.comps[k].at.inverse().then(old)),
                None => Taken::Stays,
            }
        });
        new.push((i, b));
    }
    for (i, b) in new {
        m.list[i] = b;
    }
}

/// The mates of the open component are its definition's, and those of all the others of it; so
/// are those of a flexible one, but for where it stands. (What follows a file is as that has
/// it.)
fn mates(m: &mut Model) -> bool {
    let mut any = false;
    let mut all = m.assembly.chain();
    if m.assembly.comps.iter().any(|c| c.loose) {
        let ix = Index::of(m);
        let a = &m.assembly;
        let linked = |id: u64| {
            let mut defs = a.way_out(id).into_iter().filter_map(|c| a.def_of(c));
            defs.any(|d| d.file.is_some() || d.within.is_some())
        };
        let like = |c: &Comp| a.def(c.def).is_some_and(|d| d.like.is_some());
        let free = a.comps.iter().filter(|c| ix.bends(c.id) && !like(c));
        let free = free.filter(|c| !linked(c.id));
        all.extend(free.map(|c| c.id));
    }
    for id in all {
        let now = own_joints(m, &Index::of(m), id);
        let def = m.assembly.def_of(id);
        if def.is_some_and(|d| d.joints != now) {
            take_mates(m, id);
            any = true;
        }
    }
    any
}

/// Each body knows its definition and the component it moves with; definitions without a
/// component go.
fn tag(m: &mut Model) {
    let ix = Index::of(m);
    let a = &m.assembly;
    // (by component, and whether the body moves in it by itself)
    let mut units: HashMap<(u64, bool), (u64, u64, Option<u64>)> = HashMap::new();
    for b in &mut m.list {
        if let Some(p) = &mut b.member {
            let key = (p.comp, ix.moves(p.comp, p.slot));
            (p.def, p.part, p.unit) = *units.entry(key).or_insert_with(|| {
                let def = a.comps[ix.comp[&p.comp]].def;
                (def, a.part_of(def), ix.unit(a, p.comp, p.slot))
            });
        }
    }
    let used = a.needed();
    if a.defs.iter().any(|d| !used.contains(&d.id)) {
        let a = Arc::make_mut(&mut m.assembly);
        a.defs.retain(|d| used.contains(&d.id));
    }
}

/// Brings bodies, components and definitions into one after any change (see the module);
/// returns whether that changed any.
pub fn settle(m: &mut Model, bindings: &mut Vec<Binding>, next_id: &mut u64) -> bool {
    if m.assembly.comps.is_empty() {
        for b in &mut m.list {
            b.member = None;
        }
        if m.assembly.open.is_some() || !m.assembly.defs.is_empty() {
            m.assembly = Arc::default();
        }
        return false;
    }
    let mut was = HashMap::new();
    let before = m.assembly.clone();
    let mut any = crate::variant::turn_open(m, bindings);
    any |= tidy(m);
    any |= hold(m);
    any |= motions(m, &mut was);
    any |= shapes(m, bindings);
    any |= structure(m, bindings, next_id);
    any |= crate::variant::follow(m, bindings, next_id);
    any |= places(m, &mut was);
    if !was.is_empty() {
        carry_sources(m, &was);
    }
    any |= mates(m);
    if any {
        any |= tidy(m);
        fit(m);
    }
    tag(m);
    if any {
        release(m, &before);
    }
    any
}

/// A definition of a file that is no longer as it was `before` is of that file no longer, nor
/// is any that holds it by a file of its own.
pub(crate) fn release(m: &mut Model, before: &Assembly) {
    let tied = |d: &Def| d.file.is_some() || d.within.is_some();
    if !before.defs.iter().any(tied) {
        return;
    }
    let same_piece = |a: &Piece, b: &Piece| {
        a.slot == b.slot
            && same_shape(&a.body, &b.body)
            && a.body.used == b.body.used
            && near(&placed(&a.body), &placed(&b.body))
            && a.bindings.len() == b.bindings.len()
    };
    let same = |a: &Def, b: &Def| {
        a.pieces.len() == b.pieces.len()
            && a.pieces
                .iter()
                .zip(&b.pieces)
                .all(|(a, b)| same_piece(a, b))
            && a.parts == b.parts
            && a.joints == b.joints
    };
    let now = m.assembly.clone();
    let mut changed: Vec<u64> = now
        .defs
        .iter()
        .filter(|d| tied(d))
        .filter(|d| before.def(d.id).is_some_and(|b| !same(b, d)))
        .map(|d| d.id)
        .collect();
    let mut k = 0;
    while k < changed.len() {
        let id = changed[k];
        k += 1;
        let around = now.def(id).and_then(|d| d.within).map(|w| w.0);
        if let Some(top) = around.filter(|t| !changed.contains(t)) {
            changed.push(top);
        }
        crate::partfile::untie(m, id);
        for d in &mut Arc::make_mut(&mut m.assembly).defs {
            if d.id == id {
                d.within = None;
            }
        }
    }
}

/// The model as it last came to rest, to tell at a glance that nothing has changed since.
#[derive(Default)]
pub struct Rest {
    mark: u64,
    /// (held weakly: its address is given to no other while this is, and it can change)
    assembly: std::sync::Weak<Assembly>,
}

impl Rest {
    pub fn of(m: &Model, bindings: &[Binding]) -> Rest {
        Rest {
            mark: mark(m, bindings),
            assembly: Arc::downgrade(&m.assembly),
        }
    }

    pub fn holds(&self, m: &Model, bindings: &[Binding]) -> bool {
        std::ptr::eq(self.assembly.as_ptr(), Arc::as_ptr(&m.assembly))
            && self.mark == mark(m, bindings)
    }
}

/// A number for all of a model that [`settle`] looks at, but for its assembly.
fn mark(m: &Model, bindings: &[Binding]) -> u64 {
    fn add(h: &mut u64, x: u64) {
        *h = (h.rotate_left(5) ^ x).wrapping_mul(0x517c_c1b7_2722_0a95);
    }
    fn text(h: &mut u64, s: &str) {
        add(h, s.len() as u64);
        for c in s.as_bytes().chunks(8) {
            add(h, c.iter().fold(0, |x, b| x << 8 | *b as u64));
        }
    }
    fn mate(h: &mut u64, m: &Mate) {
        let far = m.origin.iter().chain(&m.dir).chain(&m.to_origin);
        let far = far.chain(&m.to_dir).chain([&m.gap, &m.along]);
        for x in far.chain(&m.twist).chain(m.limits.iter().flatten()) {
            add(h, x.to_bits());
        }
        add(h, m.to);
        add(h, m.kind as u64 + if m.follow.is_some() { 100 } else { 0 });
        if let Some(f) = &m.follow {
            for x in [f.a, f.b, f.offset] {
                add(h, x.to_bits());
            }
            add(h, f.body);
            add(h, f.mate as u64);
        }
    }
    let h = &mut 0;
    // (the mates of closed rigid components are of no matter)
    let open = m.assembly.open.is_some() || m.assembly.comps.iter().any(|c| c.loose);
    for b in &m.list {
        add(h, b.id);
        add(h, b.rev);
        for x in b.pos.iter().chain(&b.rot).chain([&b.density, &b.xf.t.x]) {
            add(h, x.to_bits());
        }
        for x in b.color {
            add(h, x.to_bits() as u64);
        }
        if !b.looks.is_empty() {
            text(h, &format!("{:?}", b.looks));
        }
        text(h, &b.name);
        add(h, b.used as u64);
        if let Some(p) = b.member {
            add(h, p.comp);
            add(h, p.slot as u64);
        }
        if open {
            b.mates.iter().for_each(|m| mate(h, m));
        }
    }
    for b in bindings {
        add(h, b.body);
        b.at.iter().for_each(|x| add(h, *x as u64));
        text(h, &b.field);
        text(h, &b.expr);
    }
    *h
}

/// The mates of component `comp` as its definition would have them: how it stands, if it is
/// flexible, is no matter of that.
fn own_joints(m: &Model, ix: &Index, comp: u64) -> Vec<Joint> {
    let mut now: Vec<Joint> = joints(m, ix, comp).into_iter().map(|j| j.0).collect();
    let own = |c: &&Comp| c.loose && c.held.is_none();
    if m.assembly.comp(comp).filter(own).is_some() {
        let def = m.assembly.def_of(comp);
        let all = def.into_iter().flat_map(|d| &d.joints);
        let mut rest: Vec<Value> = all.filter_map(Value::of).collect();
        for j in &mut now {
            if let Some(n) = rest.iter().position(|v| v.is_of(j)) {
                rest.remove(n).give(&mut j.mate);
            }
        }
    }
    now
}

/// The mates component `comp` has are its definition's, and those of all the others of it.
fn take_mates(m: &mut Model, comp: u64) {
    let now = own_joints(m, &Index::of(m), comp);
    let Some(def) = m.assembly.comp(comp).map(|c| c.def) else {
        return;
    };
    let a = Arc::make_mut(&mut m.assembly);
    if let Some(d) = a.defs.iter_mut().find(|d| d.id == def) {
        d.joints = now;
    }
    let others = a.comps.iter().filter(|c| c.def == def && c.id != comp);
    for id in others.map(|c| c.id).collect::<Vec<u64>>() {
        wire(m, id);
    }
    fit(m);
}

/// Makes a component of the bodies `ids` and the components `comps`, all in the open
/// component (or all in none); its number.
pub fn make(
    m: &mut Model,
    bindings: &mut Vec<Binding>,
    next_id: &mut u64,
    ids: &[u64],
    comps: &[u64],
    name: &str,
) -> Result<u64, &'static str> {
    let level = m.assembly.open;
    let here = |b: &Body| b.member.map(|p| p.comp) == level;
    let bodies: Vec<usize> = (0..m.list.len())
        .filter(|&i| ids.contains(&m.list[i].id))
        .collect();
    let first = match bodies.first() {
        Some(&i) => Some(placed(&m.list[i])),
        None => comps.first().and_then(|c| Some(m.assembly.comp(*c)?.at)),
    };
    let Some(at) = first else {
        return Err("Select the bodies the component is made of");
    };
    if !bodies.iter().all(|&i| here(&m.list[i])) {
        return Err("The bodies belong to different components");
    }
    if comps
        .iter()
        .any(|c| m.assembly.comp(*c).is_none_or(|c| c.parent != level))
    {
        return Err("The bodies belong to different components");
    }
    let (def, comp) = (*next_id, *next_id + 1);
    *next_id += 2;
    let a = Arc::make_mut(&mut m.assembly);
    a.defs.push(Def {
        id: def,
        name: name.to_string(),
        ..Def::default()
    });
    a.comps.push(Comp {
        id: comp,
        def,
        name: format!("{name}:1"),
        parent: level,
        slot: NEW,
        at,
        loose: false,
        held: None,
        apart: None,
    });
    for c in a.comps.iter_mut().filter(|c| comps.contains(&c.id)) {
        (c.parent, c.slot) = (Some(comp), NEW);
    }
    for i in bodies {
        m.list[i].member = Some(Member::new(comp));
    }
    settle(m, bindings, next_id);
    // the mates between what is in it are its own
    take_mates(m, comp);
    settle(m, bindings, next_id);
    Ok(comp)
}

/// Another component of definition `def` at `at`, in the open component; its number.
pub fn insert(
    m: &mut Model,
    bindings: &mut Vec<Binding>,
    next_id: &mut u64,
    def: u64,
    at: Xform,
) -> Result<u64, &'static str> {
    let a = &m.assembly;
    if a.def(def).is_none() {
        return Err("The part is gone");
    }
    let open = a.chain();
    if open
        .iter()
        .filter_map(|c| a.comp(*c))
        .any(|c| a.contains(def, c.def))
    {
        return Err("A component cannot be put into itself");
    }
    let (name, parent) = (a.next_name(def), a.open);
    let id = *next_id;
    *next_id += 1;
    Arc::make_mut(&mut m.assembly).comps.push(Comp {
        id,
        def,
        name,
        parent,
        slot: NEW,
        at,
        loose: false,
        held: None,
        apart: None,
    });
    realise(m, bindings, next_id, id);
    wire(m, id);
    settle(m, bindings, next_id);
    Ok(id)
}

/// Parts and assemblies read from a file, to be put in the model.
#[derive(Default)]
pub struct Brought {
    pub defs: Vec<BroughtDef>,
    /// The components at the top: their definitions, names (empty for the next one of the
    /// definition's) and places.
    pub tops: Vec<(usize, String, Xform)>,
}

#[derive(Default)]
pub struct BroughtDef {
    pub name: String,
    pub card: Card,
    /// Placed in the definition's frame, each with the shape's own number (`rev`).
    pub bodies: Vec<Body>,
    pub parts: Vec<(usize, String, Xform)>,
}

/// Puts what was read from a file in the open component; the numbers of the bodies, each
/// component's own before those of the components in it. (Definitions must not hold
/// themselves.)
pub fn bring_in(
    m: &mut Model,
    bindings: &mut Vec<Binding>,
    next_id: &mut u64,
    brought: Brought,
) -> Vec<u64> {
    let first = *next_id;
    *next_id += brought.defs.len() as u64;
    let a = Arc::make_mut(&mut m.assembly);
    let mut named: Vec<usize> = vec![0; brought.defs.len()];
    let start = a.defs.len();
    for (k, d) in brought.defs.into_iter().enumerate() {
        let bodies = d.bodies.into_iter().enumerate();
        let pieces: Vec<Piece> = bodies
            .map(|(i, mut body)| {
                // (a definition's body has its place there for a number)
                body.id = i as u64 + 1;
                Piece {
                    slot: i as u32 + 1,
                    body,
                    bindings: Vec::new(),
                }
            })
            .collect();
        let after = pieces.len() as u32 + 1;
        // the names of the components in it are counted by definition
        let mut within: HashMap<usize, usize> = HashMap::new();
        let parts = d.parts.into_iter().enumerate().map(|(i, (def, name, at))| {
            let n = within.entry(def).or_default();
            *n += 1;
            Place {
                slot: after + i as u32,
                def: first + def as u64,
                name: if name.is_empty() {
                    format!("\u{1}{n}")
                } else {
                    name
                },
                at,
                loose: None,
            }
        });
        let parts = parts.collect();
        a.defs.push(Def {
            id: first + k as u64,
            name: d.name,
            card: d.card,
            pieces,
            parts,
            joints: Vec::new(),
            ..Def::default()
        });
    }
    let names: Vec<String> = a.defs[start..].iter().map(|d| d.name.clone()).collect();
    for d in &mut a.defs[start..] {
        for p in &mut d.parts {
            if let Some(n) = p.name.strip_prefix('\u{1}') {
                p.name = format!("{}:{n}", names[(p.def - first) as usize]);
            }
        }
    }
    let a = m.assembly.clone();
    let def_at = |id: u64| &a.defs[start + (id - first) as usize];
    let (mut comps, mut out) = (Vec::new(), Vec::new());
    // (what is still to be made, the next one last)
    let mut todo: Vec<(Option<u64>, u32, u64, String, Xform)> = Vec::new();
    for (def, name, at) in brought.tops {
        named[def] += 1;
        let name = match name.is_empty() {
            true => format!("{}:{}", names[def], named[def]),
            false => name,
        };
        todo.push((a.open, NEW, first + def as u64, name, at));
    }
    todo.reverse();
    while let Some((parent, slot, def, name, at)) = todo.pop() {
        let id = *next_id;
        *next_id += 1;
        let d = def_at(def);
        for p in &d.pieces {
            let mut b = p.body.clone();
            let there = placed(&b).then(&at);
            place(&mut b, &there);
            b.id = *next_id;
            *next_id += 1;
            b.member = Some(Member {
                slot: p.slot,
                def,
                ..Member::new(id)
            });
            out.push(b.id);
            m.list.push(b);
        }
        for p in d.parts.iter().rev() {
            todo.push((Some(id), p.slot, p.def, p.name.clone(), p.at.then(&at)));
        }
        comps.push(Comp {
            id,
            def,
            name,
            parent,
            slot,
            at,
            loose: false,
            held: None,
            apart: None,
        });
    }
    Arc::make_mut(&mut m.assembly).comps.extend(comps);
    settle(m, bindings, next_id);
    out
}

/// Takes component `comp` apart: what is in it is left where it is, in the one around it.
pub fn dissolve(m: &mut Model, bindings: &mut Vec<Binding>, next_id: &mut u64, comp: u64) {
    let Some(parent) = m.assembly.comp(comp).map(|c| c.parent) else {
        return;
    };
    if let Some(held) = comp_mut(m, comp).and_then(|c| c.held.take()) {
        spread(m, comp, &held);
    }
    if m.assembly.open == Some(comp) {
        Arc::make_mut(&mut m.assembly).open = parent;
    }
    crate::variant::turn_open(m, bindings);
    // (what it had of a part is its bodies' own)
    for b in &mut m.list {
        if b.member.is_some_and(|p| p.comp == comp) {
            crate::variant::own_shape(b);
        }
    }
    let a = Arc::make_mut(&mut m.assembly);
    a.comps.retain(|c| c.id != comp);
    for c in a.comps.iter_mut().filter(|c| c.parent == Some(comp)) {
        (c.parent, c.slot) = (parent, NEW);
    }
    for b in &mut m.list {
        if b.member.is_some_and(|p| p.comp == comp) {
            b.member = parent.map(Member::new);
        }
    }
    settle(m, bindings, next_id);
    // (what was mated in it is so in the one around it, and to it in all around that)
    let around = parent.map_or_else(Vec::new, |p| m.assembly.way_out(p));
    for comp in around {
        take_mates(m, comp);
        settle(m, bindings, next_id);
    }
}

/// Moves component `comp` by `x` with all in it. (A component is where its bodies are: its own
/// place written alone would be taken back.)
pub fn shift(m: &mut Model, comp: u64, x: &Xform) {
    let all = m.assembly.under(comp);
    for b in &mut m.list {
        if b.member.is_some_and(|p| all.contains(&p.comp)) {
            let to = placed(b).then(x);
            place(b, &to);
        }
    }
    let a = Arc::make_mut(&mut m.assembly);
    for c in a.comps.iter_mut().filter(|c| all.contains(&c.id)) {
        c.at = c.at.then(x);
    }
}

/// Writes a field of the definition `def` or, without one, of `bodies` (see [`Card`]); what is
/// a component of one body and that body have the same. What a file keeps is left as it is.
pub fn write_field(m: &mut Model, def: Option<u64>, bodies: &[u64], name: &str, value: &str) {
    let a = &m.assembly;
    // (the definitions written on, and the places in them of the bodies that are)
    let mut defs: Vec<u64> = def.into_iter().collect();
    let mut at: HashSet<(u64, u32)> = HashSet::new();
    if let Some(d) = def {
        at.extend(a.only_body(d).map(|p| (d, p.slot)));
    }
    for b in m.list.iter().filter(|b| bodies.contains(&b.id)) {
        let Some(p) = b.member else {
            continue;
        };
        at.insert((p.def, p.slot));
        if a.only_body(p.def).is_some_and(|q| q.slot == p.slot) {
            defs.push(p.def);
        }
    }
    defs.retain(|d| !a.card_in_file(*d));
    at.retain(|(d, _)| !a.body_in_file(*d));
    for b in &mut m.list {
        let here = match b.member {
            Some(p) => at.contains(&(p.def, p.slot)),
            None => bodies.contains(&b.id),
        };
        if here {
            b.card.set(name, value);
        }
    }
    if !defs.is_empty() {
        let a = Arc::make_mut(&mut m.assembly);
        for d in a.defs.iter_mut().filter(|d| defs.contains(&d.id)) {
            d.card.set(name, value);
        }
    }
}

/// Whether what a line of the bill of materials stands for is written about in a file of its
/// own.
pub fn line_in_file(m: &Model, l: &BomLine) -> bool {
    let a = &m.assembly;
    match l.def {
        Some(def) => a.card_in_file(def),
        None => (m.list.iter())
            .filter(|b| l.bodies.contains(&b.id))
            .all(|b| b.member.is_some_and(|p| a.body_in_file(p.def))),
    }
}

/// Gives what each of `lines` without a part number stands for the next one that looks like
/// `like` (see [`next_number`]). How many got one.
pub fn number_lines(m: &mut Model, lines: &[(usize, BomLine)], like: &str) -> usize {
    let mut count = 0;
    for (_, l) in lines {
        // (as it is by now: a component of one body has its number)
        let now = match l.def {
            Some(def) => m.assembly.card(def).number,
            None => {
                let first = m.list.iter().find(|b| l.bodies.contains(&b.id));
                first.map_or_else(String::new, |b| b.card.number.clone())
            }
        };
        if !now.trim().is_empty() || line_in_file(m, l) {
            continue;
        }
        let of_defs = m.assembly.defs.iter().flat_map(|d| {
            let inside = d.pieces.iter().map(|p| &p.body.card);
            std::iter::once(&d.card).chain(inside)
        });
        let all = m.list.iter().map(|b| &b.card).chain(of_defs);
        let used: Vec<&str> = all.map(|c| c.number.trim()).collect();
        let Some(number) = next_number(like, &used) else {
            break;
        };
        write_field(m, l.def, &l.bodies, NUMBER, &number);
        count += 1;
    }
    count
}

/// Renames the part `comp` is of, and all of it by number.
pub fn rename(m: &mut Model, comp: u64, name: &str) {
    let Some(def) = m.assembly.comp(comp).map(|c| c.def) else {
        return;
    };
    let a = Arc::make_mut(&mut m.assembly);
    let Some(d) = a.defs.iter_mut().find(|d| d.id == def) else {
        return;
    };
    let old = std::mem::replace(&mut d.name, name.to_string());
    let new = |now: &str| match now.strip_prefix(&old) {
        Some(n) if n.starts_with(':') => format!("{name}{n}"),
        _ => now.to_string(),
    };
    for c in a.comps.iter_mut().filter(|c| c.def == def) {
        c.name = new(&c.name);
    }
    for p in a.defs.iter_mut().flat_map(|d| &mut d.parts) {
        if p.def == def {
            p.name = new(&p.name);
        }
    }
}

/// Component `comp` is of its own from now on: what is changed in it is changed in no other.
pub fn separate(m: &mut Model, bindings: &mut Vec<Binding>, next_id: &mut u64, comp: u64) {
    own_def(Arc::make_mut(&mut m.assembly), comp, next_id);
    // (and it follows none)
    if let Some(def) = m.assembly.comp(comp).map(|c| c.def) {
        crate::variant::untie(m, def);
    }
    settle(m, bindings, next_id);
}

/// Deletes component `comp` with all in it.
pub fn remove(m: &mut Model, bindings: &mut Vec<Binding>, next_id: &mut u64, comp: u64) {
    let gone = m.assembly.under(comp);
    let chain = m.assembly.chain();
    m.list
        .retain(|b| !b.member.is_some_and(|p| gone.contains(&p.comp)));
    let a = Arc::make_mut(&mut m.assembly);
    if let Some(k) = chain.iter().rposition(|c| gone.contains(c)) {
        a.open = chain.get(k + 1).copied();
    }
    a.comps.retain(|c| !gone.contains(&c.id));
    settle(m, bindings, next_id);
}

/// Opens component `comp` for editing in place, or closes the open one.
pub fn open(m: &mut Model, bindings: &mut Vec<Binding>, next_id: &mut u64, comp: Option<u64>) {
    // what was done until now is done as it stood
    settle(m, bindings, next_id);
    // (a mirror image is changed where what it follows is)
    if comp.is_some_and(|c| m.assembly.is_image(c)) {
        return;
    }
    if m.assembly.open != comp {
        Arc::make_mut(&mut m.assembly).open = comp;
        settle(m, bindings, next_id);
    }
}

/// The parts of a component whose mates have gone along with a changed shape are put where
/// those hold them now, in every component of the part. (What follows a file is as that has
/// it.)
pub fn settle_inside(m: &mut Model, bindings: &mut Vec<Binding>, next_id: &mut u64) -> bool {
    let mut any = false;
    // (from the inside out: what holds another moves with it)
    let ix = Index::of(m);
    let order: Vec<u64> = ix.order.iter().map(|&i| m.assembly.comps[i].id).collect();
    let mut seen: HashSet<u64> = HashSet::new();
    for comp in order.into_iter().rev() {
        let Some(def) = m.assembly.def_of(comp) else {
            continue;
        };
        if def.joints.is_empty() || !seen.insert(def.id) {
            continue;
        }
        let out = m.assembly.way_out(comp);
        let linked = |c: &u64| m.assembly.def_of(*c).is_some_and(|d| d.file.is_some());
        if out.iter().any(linked) {
            continue;
        }
        let ix = Index::of(m);
        let now = own_joints(m, &ix, comp);
        if now == def.joints {
            continue;
        }
        if def.like.is_some() {
            // (what is in it stands as the part it follows has it)
            wire(m, comp);
            any = true;
            continue;
        }
        let was = m.assembly.open;
        open(m, bindings, next_id, Some(comp));
        for _ in 0..8 {
            if !crate::model::solve_mates(m) {
                break;
            }
        }
        open(m, bindings, next_id, was);
        any = true;
    }
    any
}

/// The bodies that are body `id` in the components of one definition, itself among them, in
/// the order of the list.
pub fn alike(bodies: &[Body], id: u64) -> Vec<u64> {
    let own = bodies.iter().find(|b| b.id == id).and_then(|b| b.member);
    let Some(own) = own else {
        return vec![id];
    };
    let same = |p: Member| (p.def, p.slot) == (own.def, own.slot);
    let all = bodies.iter().filter(|b| b.member.is_some_and(same));
    all.map(|b| b.id).collect()
}

/// The bodies that stand for all that are alike: the first of each in the list, and those of
/// no component.
pub fn leaders(bodies: &[Body]) -> HashSet<u64> {
    let mut seen: HashSet<(u64, u32)> = HashSet::new();
    let first = |b: &&Body| b.member.is_none_or(|p| seen.insert((p.def, p.slot)));
    bodies.iter().filter(first).map(|b| b.id).collect()
}

/// Bodies read from a file know their definitions; those written without a shape (`thin`) get
/// it from there.
pub fn fill(bodies: &mut [Body], a: &Assembly, thin: &[bool]) -> Result<(), String> {
    if a.comps.is_empty() && !thin.contains(&true) {
        return Ok(());
    }
    let comps: HashMap<u64, &Comp> = a.comps.iter().map(|c| (c.id, c)).collect();
    let mut beside: HashMap<u64, HashMap<u32, u64>> = HashMap::new();
    for b in bodies.iter_mut() {
        if let Some(p) = &mut b.member {
            beside.entry(p.comp).or_default().insert(p.slot, b.id);
            p.def = comps.get(&p.comp).map_or(0, |c| c.def);
        }
    }
    for (b, thin) in bodies.iter_mut().zip(thin) {
        if !thin {
            continue;
        }
        let piece = b.member.and_then(|p| {
            let c = comps.get(&p.comp)?;
            Some((a.def(c.def)?.piece(p.slot)?, *c))
        });
        let Some((piece, c)) = piece else {
            return Err(format!("{}: its component has no shape for it", b.name));
        };
        let e = expanded(&piece.body, &beside[&c.id], &c.at);
        (b.geom, b.tail) = (e.geom, e.tail);
    }
    Ok(())
}

/// Whether `g` can be put together again from its definition: it follows nothing outside its
/// component.
pub fn within(g: &Geometry, beside: &HashSet<u64>) -> bool {
    followed(g).iter().all(|id| beside.contains(id))
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::derived::{relink, Make, MirrorPlane, Source};
    use crate::model::{evaluated, solve_mates, Operand};
    use rayon::prelude::*;

    pub(crate) fn body(id: u64, geom: Geometry, pos: [f64; 3]) -> Body {
        Body {
            id,
            name: format!("b{id}"),
            geom,
            xf: Xform::IDENTITY,
            rot: [0.0; 3],
            pos,
            color: [0.5; 3],
            density: 1.0,
            mates: Vec::new(),
            visible: true,
            rev: id,
            tail: Default::default(),
            used: false,
            callouts: Vec::new(),
            looks: Default::default(),
            card: Default::default(),
            member: None,
        }
    }

    pub(crate) fn block(sx: f64, sy: f64, sz: f64) -> Geometry {
        Geometry::Box { sx, sy, sz }
    }

    /// A model without its window.
    pub(crate) struct Shop {
        pub(crate) m: Model,
        pub(crate) bindings: Vec<Binding>,
        pub(crate) next: u64,
        pub(crate) rev: u64,
    }

    impl Shop {
        pub(crate) fn new(bodies: Vec<Body>) -> Shop {
            Shop {
                m: bodies.into(),
                bindings: Vec::new(),
                next: 1000,
                rev: 10_000,
            }
        }

        /// One frame's upkeep, again and again until nothing changes: it must come to rest.
        pub(crate) fn settle(&mut self) {
            for _ in 0..8 {
                let mut any = solve_mates(&mut self.m);
                any |= settle(&mut self.m, &mut self.bindings, &mut self.next);
                self.rev = self.rev.max(self.next);
                let rev = &mut self.rev;
                any |= relink(&mut self.m, |_| {
                    *rev += 1;
                    *rev
                });
                any |= settle(&mut self.m, &mut self.bindings, &mut self.next);
                if !any {
                    self.check();
                    return;
                }
            }
            panic!("never settles");
        }

        /// Every component is as its definition has it, and every definition that follows
        /// another as that has it.
        pub(crate) fn check(&self) {
            let a = &self.m.assembly;
            let ix = Index::of(&self.m);
            crate::variant::tests::check(a);
            for c in &a.comps {
                let d = a.def(c.def).expect("a definition");
                assert_eq!(
                    ix.bodies(c.id).len(),
                    d.pieces.len(),
                    "bodies of {}",
                    c.name
                );
                assert_eq!(ix.kids(c.id).len(), d.parts.len(), "parts of {}", c.name);
                // (one that is flexible in a rigid one stands as that has it)
                let bound = c.loose && !ix.chain.contains(&c.id) && !ix.bends(c.id);
                for &i in ix.bodies(c.id) {
                    let b = &self.m[i];
                    let slot = b.member.unwrap().slot;
                    let p = d.piece(slot).expect("its piece");
                    assert!(same_shape(&p.body, b), "{} in {}", b.name, c.name);
                    let there = near(&placed(&p.body).then(&c.at), &placed(b));
                    assert!(there || bound || ix.moves(c.id, slot), "{}", b.name);
                    assert_eq!(b.unit(), ix.unit(a, c.id, slot));
                }
                for &k in ix.kids(c.id) {
                    let kid = &a.comps[k];
                    let p = d.part(kid.slot).expect("its place");
                    assert_eq!(p.def, kid.own());
                    let there = near(&p.at.then(&c.at), &kid.at);
                    assert!(there || bound || ix.moves(c.id, kid.slot), "{}", kid.name);
                    assert_eq!(p.loose.is_some(), kid.loose, "{} in {}", kid.name, c.name);
                    if !ix.bends.contains_key(&c.id) && !bound {
                        let stands = stance(&self.m, &ix, kid.id);
                        assert!(
                            alike_poses(p.loose.as_ref(), stands.as_ref()),
                            "{}",
                            kid.name
                        );
                    }
                }
                assert_eq!(c.held.is_some(), c.loose && ix.chain.contains(&c.id));
                // (its mates are those of its definition, but for where it stands)
                let way = |j: &Joint| (j.from.clone(), j.to.clone(), j.mate.kind);
                let now: Vec<_> = joints(&self.m, &ix, c.id)
                    .iter()
                    .map(|j| way(&j.0))
                    .collect();
                let all: Vec<_> = d.joints.iter().map(way).collect();
                assert_eq!(now, all, "mates of {}", c.name);
            }
            for b in &self.m {
                for id in followed(&b.geom) {
                    assert!(self.m.iter().any(|x| x.id == id), "{} follows none", b.name);
                }
            }
        }

        pub(crate) fn make(&mut self, ids: &[u64], comps: &[u64], name: &str) -> u64 {
            let c = make(
                &mut self.m,
                &mut self.bindings,
                &mut self.next,
                ids,
                comps,
                name,
            );
            self.settle();
            c.unwrap()
        }

        pub(crate) fn insert(&mut self, of: u64, at: Xform) -> u64 {
            let def = self.m.assembly.comp(of).unwrap().def;
            let c = insert(&mut self.m, &mut self.bindings, &mut self.next, def, at);
            self.settle();
            c.unwrap()
        }

        pub(crate) fn open(&mut self, comp: Option<u64>) {
            open(&mut self.m, &mut self.bindings, &mut self.next, comp);
            self.settle();
        }

        pub(crate) fn bend(&mut self, comp: u64, loose: bool) -> Result<(), &'static str> {
            let (m, bound, next) = (&mut self.m, &mut self.bindings, &mut self.next);
            let r = bend(m, bound, next, comp, loose);
            self.settle();
            r
        }

        pub(crate) fn body(&mut self, id: u64) -> &mut Body {
            self.m.iter_mut().find(|b| b.id == id).unwrap()
        }

        /// The bodies of `comp` and of all in it, by where they stand in the list.
        pub(crate) fn of(&self, comp: u64) -> Vec<u64> {
            let under = self.m.assembly.under(comp);
            let its = |b: &&Body| b.member.is_some_and(|p| under.contains(&p.comp));
            self.m.iter().filter(its).map(|b| b.id).collect()
        }

        pub(crate) fn shape(&mut self, id: u64, geom: Geometry) {
            self.rev = self.rev.max(self.next) + 1;
            let rev = self.rev;
            let b = self.body(id);
            (b.geom, b.rev) = (geom, rev);
        }

        /// The middle of a body's box in the world and its volume.
        pub(crate) fn solid(&self, id: u64) -> (Vec3, f64) {
            let b = self.m.iter().find(|b| b.id == id).unwrap();
            let op = Arc::new(Operand {
                geom: b.geom.clone(),
                xf: Xform::IDENTITY,
            });
            let part = evaluated(&op)
                .expect("a solid")
                .transformed(&b.world_xform());
            let (lo, hi) = part.bounds().unwrap();
            let mesh =
                nurbix_brep::tessellate_part(&part, &nurbix_brep::TessParams::for_part(&part));
            ((lo + hi) * 0.5, mesh.0.signed_volume())
        }
    }

    pub(crate) fn at(x: f64, y: f64, z: f64) -> Xform {
        Xform::translation(Vec3::new(x, y, z))
    }

    pub(crate) fn turned(deg: f64, x: f64) -> Xform {
        Xform {
            t: Vec3::new(x, 0.0, 0.0),
            ..Xform::rotation_about(Vec3::new(0.6, 0.0, 0.8), deg.to_radians())
        }
    }

    #[test]
    fn one_bolt_changed_changes_two_hundred() {
        let mut s = Shop::new(vec![
            body(1, block(100.0, 100.0, 5.0), [0.0; 3]),
            body(2, block(4.0, 4.0, 20.0), [0.0; 3]),
        ]);
        let bolt = s.make(&[2], &[], "Bolt");
        for k in 1..200 {
            let def = s.m.assembly.comp(bolt).unwrap().def;
            let x = turned(k as f64 * 7.0, k as f64);
            insert(&mut s.m, &mut s.bindings, &mut s.next, def, x).unwrap();
        }
        s.settle();
        assert_eq!(s.m.len(), 201);
        assert_eq!(s.m.assembly.defs.len(), 1);
        // the hundredth is changed, not the first
        let hundredth = s.m[100].id;
        s.shape(hundredth, block(4.0, 4.0, 35.0));
        s.body(hundredth).name = "Long bolt".into();
        s.settle();
        let bolts = s.m.iter().filter(|b| b.member.is_some());
        let long = |b: &&Body| {
            matches!(b.geom, Geometry::Box { sz, .. } if sz == 35.0) && b.name == "Long bolt"
        };
        assert_eq!(bolts.filter(long).count(), 200);
        assert!(matches!(s.m[0].geom, Geometry::Box { sz, .. } if sz == 5.0));
        // names run on
        assert_eq!(s.m.assembly.comps[199].name, "Bolt:200");
    }

    #[test]
    fn a_closed_component_moves_as_one_and_an_open_one_does_not() {
        let mut s = Shop::new(vec![
            body(1, block(10.0, 10.0, 1.0), [0.0; 3]),
            body(2, block(1.0, 1.0, 10.0), [4.0, 0.0, 5.0]),
        ]);
        let one = s.make(&[1, 2], &[], "Stand");
        let two = s.insert(one, turned(50.0, 30.0));
        let other = s.of(two);
        assert_eq!(other.len(), 2);
        // a body moved: the other of the component goes along, the other component stays
        let far = s.solid(other[1]).0;
        s.body(2).pos[1] += 7.0;
        s.settle();
        assert_eq!(s.body(1).pos, [0.0, 7.0, 0.0]);
        assert!((s.solid(other[1]).0 - far).length() < 1e-9);
        // turned by hand
        let was = placed(s.body(1)).inverse().then(&placed(s.body(2)));
        s.body(1).rot = [10.0, 20.0, 30.0];
        s.settle();
        let now = placed(s.body(1)).inverse().then(&placed(s.body(2)));
        let rel = placed(s.body(2)).then(&placed(s.body(1)).inverse());
        assert!(
            (rel.t - Vec3::new(4.0, 0.0, 5.0)).length() < 1e-9,
            "{was:?} {now:?}"
        );
        // open: the post alone is moved, in every stand
        s.open(Some(one));
        let post = placed(s.body(other[1])).then(&placed(s.body(other[0])).inverse());
        assert!((post.t - Vec3::new(4.0, 0.0, 5.0)).length() < 1e-9);
        let base = s.body(1).pos;
        let step = {
            let b = placed(s.body(1));
            b.dir(Vec3::new(-2.0, 0.0, 0.0))
        };
        let b = s.body(2);
        b.pos = [b.pos[0] + step.x, b.pos[1] + step.y, b.pos[2] + step.z];
        s.settle();
        assert_eq!(s.body(1).pos, base);
        let post = placed(s.body(other[1])).then(&placed(s.body(other[0])).inverse());
        assert!(
            (post.t - Vec3::new(2.0, 0.0, 5.0)).length() < 1e-9,
            "{:?}",
            post.t
        );
    }

    #[test]
    fn what_is_added_and_deleted_in_the_open_component_is_so_in_all() {
        let mut s = Shop::new(vec![body(1, block(10.0, 10.0, 1.0), [0.0; 3])]);
        let one = s.make(&[1], &[], "Plate");
        let two = s.insert(one, at(20.0, 0.0, 0.0));
        s.open(Some(two));
        let mut peg = body(5, block(1.0, 1.0, 3.0), [21.0, 0.0, 0.0]);
        peg.member = Some(Member::new(two));
        s.m.push(peg);
        s.settle();
        assert_eq!(s.m.len(), 4);
        let new = s.of(one)[1];
        assert_eq!(s.body(new).pos, [1.0, 0.0, 0.0]);
        s.open(None);
        // the plate deleted while its component is closed: that one parts from the other
        s.m.retain(|b| b.id != 1);
        s.settle();
        assert_eq!(s.m.assembly.defs.len(), 2);
        assert_eq!((s.of(one).len(), s.of(two).len()), (1, 2));
        // deleted in the open one, it goes from all of it
        let three = s.insert(two, at(0.0, 50.0, 0.0));
        s.open(Some(three));
        let gone = s.of(three)[0];
        s.m.retain(|b| b.id != gone);
        s.settle();
        assert_eq!((s.of(two).len(), s.of(three).len()), (1, 1));
        // emptied, the component goes, and the open one is closed
        let gone = s.of(three)[0];
        s.m.retain(|b| b.id != gone);
        s.settle();
        assert_eq!(s.m.assembly.open, None);
        assert_eq!(s.m.assembly.comps.len(), 2);
    }

    #[test]
    fn sub_assemblies_nest() {
        let mut s = Shop::new(vec![
            body(1, block(10.0, 10.0, 1.0), [0.0; 3]),
            body(2, block(1.0, 1.0, 4.0), [3.0, 0.0, 0.0]),
        ]);
        let pin = s.make(&[2], &[], "Pin");
        let pin2 = s.insert(pin, at(-3.0, 0.0, 0.0));
        let sub = s.make(&[1], &[pin, pin2], "Sub");
        assert_eq!(s.of(sub).len(), 3);
        assert_eq!(s.m.assembly.unit(pin), Some(sub));
        let sub2 = s.insert(sub, turned(40.0, 60.0));
        assert_eq!((s.m.len(), s.m.assembly.comps.len()), (6, 6));
        // a pin changed in the second changes the four
        let its = s.of(sub2);
        let long = *its.iter().find(|id| s.solid(**id).1 < 5.0).unwrap();
        s.shape(long, block(1.0, 1.0, 9.0));
        s.settle();
        let nines =
            s.m.iter()
                .filter(|b| (s.solid(b.id).1 - 9.0).abs() < 1e-9)
                .count();
        assert_eq!(nines, 4);
        // inside the open sub-assembly a pin moves, as a whole, in both
        s.open(Some(sub));
        assert_eq!(s.m.assembly.unit(pin), Some(pin));
        s.body(2).pos = [3.0, 2.0, 0.0];
        s.settle();
        let frame = s.m.assembly.comp(sub2).unwrap().at;
        let there = frame.point(Vec3::new(3.0, 2.0, 0.0));
        let hit = s.m.iter().any(|b| (b.offset() - there).length() < 1e-9);
        assert!(hit, "the pin of the second moved");
        // a component cannot go into itself
        let def = s.m.assembly.comp(sub).unwrap().def;
        assert!(insert(
            &mut s.m,
            &mut s.bindings,
            &mut s.next,
            def,
            at(0.0, 0.0, 0.0)
        )
        .is_err());
        // a third pin, put in while it is open, is in both
        s.insert(pin, at(0.0, 3.0, 0.0));
        assert_eq!(s.of(sub2).len(), 4);
        // out again: moved from outside, everything in it goes
        s.open(None);
        let pins = s.solid(2).0;
        s.body(1).pos[2] += 5.0;
        s.settle();
        assert!((s.solid(2).0 - pins - Vec3::new(0.0, 0.0, 5.0)).length() < 1e-9);
        // a pin of the second on its own: the sub-assembly around it parts too
        let one =
            s.m.assembly
                .comps
                .iter()
                .find(|c| c.parent == Some(sub2))
                .unwrap()
                .id;
        separate(&mut s.m, &mut s.bindings, &mut s.next, one);
        s.settle();
        let id = s.of(one)[0];
        s.shape(id, block(2.0, 1.0, 1.0));
        s.settle();
        assert_eq!(
            s.m.iter()
                .filter(|b| (s.solid(b.id).1 - 2.0).abs() < 1e-9)
                .count(),
            1
        );
        // taken apart, the bodies stay
        let n = s.m.len();
        dissolve(&mut s.m, &mut s.bindings, &mut s.next, sub);
        s.settle();
        assert_eq!(s.m.len(), n);
        assert!(s.body(1).member.is_none());
        remove(&mut s.m, &mut s.bindings, &mut s.next, sub2);
        s.settle();
        assert_eq!(s.m.len(), 4);
    }

    /// A body made from another of its component is made so in each, wherever it stands, and
    /// goes along when the component moves.
    #[test]
    fn what_follows_inside_a_component_follows_in_each() {
        let mut s = Shop::new(vec![body(1, block(4.0, 2.0, 2.0), [10.0, 0.0, 0.0])]);
        let plane = MirrorPlane {
            point: [0.0; 3],
            normal: [1.0, 0.0, 0.0],
            face: None,
        };
        let geom = Geometry::Linked {
            from: vec![Source::new(&s.m[0], Xform::IDENTITY)],
            make: Make::Mirror(plane),
        };
        s.m.push(body(2, geom, [0.0; 3]));
        s.settle();
        let near_to = |a: Vec3, b: Vec3| assert!((a - b).length() < 1e-9, "{a:?}, not {b:?}");
        let (left, _) = s.solid(2);
        let (right, _) = s.solid(1);
        near_to(left, Vec3::new(-right.x, right.y, right.z));
        let one = s.make(&[1, 2], &[], "Pair");
        near_to(s.solid(2).0, left);
        // moved as a whole: the image goes along, once
        s.body(1).pos[2] += 3.0;
        s.settle();
        near_to(s.solid(2).0, left + Vec3::new(0.0, 0.0, 3.0));
        s.body(2).rot = [0.0, 0.0, 90.0];
        s.settle();
        let two = s.insert(one, turned(70.0, 50.0));
        let its = s.of(two);
        let rel = |s: &Shop, comp: u64, id: u64| {
            let f = s.m.assembly.comp(comp).unwrap().at.inverse();
            f.point(s.solid(id).0)
        };
        near_to(rel(&s, two, its[1]), rel(&s, one, 2));
        // longer in the second: both images are, and all lie alike
        s.shape(its[0], block(6.0, 2.0, 2.0));
        s.settle();
        for id in [1, 2, its[0], its[1]] {
            assert!((s.solid(id).1 - 24.0).abs() < 1e-9);
        }
        near_to(rel(&s, two, its[1]), rel(&s, one, 2));
        let (r, l) = (rel(&s, one, 1), rel(&s, one, 2));
        near_to(l, Vec3::new(-20.0 - r.x, r.y, r.z));
        // and the block moved in the open one moves the images of both
        s.open(Some(one));
        let was = l;
        let step =
            s.m.assembly
                .comp(one)
                .unwrap()
                .at
                .dir(Vec3::new(1.0, 0.0, 0.0));
        let b = s.body(1);
        b.pos = [b.pos[0] + step.x, b.pos[1] + step.y, b.pos[2] + step.z];
        s.settle();
        near_to(rel(&s, one, 2), was - Vec3::new(1.0, 0.0, 0.0));
        near_to(rel(&s, two, its[1]), rel(&s, one, 2));
        // the first deleted, the second still follows itself
        s.open(None);
        remove(&mut s.m, &mut s.bindings, &mut s.next, one);
        s.settle();
        s.shape(its[0], block(8.0, 2.0, 2.0));
        s.settle();
        assert!((s.solid(its[1]).1 - 32.0).abs() < 1e-9);
    }

    #[test]
    fn mates_hold_whole_components_and_are_copied_with_them() {
        let z = Vec3::new(0.0, 0.0, 1.0);
        let mut s = Shop::new(vec![
            body(1, block(20.0, 20.0, 2.0), [0.0; 3]),
            body(2, block(2.0, 2.0, 8.0), [0.0; 3]),
            body(3, block(4.0, 4.0, 1.0), [0.0, 0.0, 8.0]),
        ]);
        // the foot of a knob (stem and head) on the plate
        let knob = s.make(&[2, 3], &[], "Knob");
        let mate = s.m[1].mate_to(
            MateKind::Face,
            (Vec3::ZERO, z * -1.0),
            &s.m[0],
            (Vec3::new(5.0, 5.0, 2.0), z),
        );
        s.m[1].add_mate(mate);
        s.settle();
        assert_eq!(s.body(2).pos, [5.0, 5.0, 2.0]);
        assert_eq!(s.body(3).pos, [5.0, 5.0, 10.0]);
        // the plate moved, and the head dragged: the mate takes the knob back whole
        s.body(1).pos[2] += 1.0;
        s.body(3).pos[2] += 40.0;
        s.settle();
        assert!((s.body(3).pos[2] - 11.0).abs() < 1e-9);
        // plate and knob a sub-assembly: the mate is its own, and copied with it
        let sub = s.make(&[1], &[knob], "Panel");
        assert_eq!(s.m.assembly.def_of(sub).unwrap().joints.len(), 1);
        let two = s.insert(sub, turned(35.0, 80.0));
        let its = s.of(two);
        let stem =
            s.m.iter()
                .find(|b| its.contains(&b.id) && b.has_mates())
                .unwrap();
        assert!(its.contains(&stem.mates[0].to));
        // its gap changed in the open one, the other panel's knob stands off as well
        s.open(Some(sub));
        s.body(2).mates[0].gap = 3.0;
        s.settle();
        let its: Vec<f64> = its
            .iter()
            .flat_map(|id| s.m.iter().find(|b| b.id == *id))
            .flat_map(|b| b.mates.iter().map(|m| m.gap))
            .collect();
        assert_eq!(its, [3.0]);
        assert!((s.body(3).pos[2] - 14.0).abs() < 1e-9);
    }

    #[test]
    fn values_bound_in_one_are_bound_in_all() {
        let mut s = Shop::new(vec![body(1, block(4.0, 2.0, 2.0), [0.0; 3])]);
        let bind = |body: u64, expr: &str| Binding {
            body,
            at: vec![0],
            field: "Width".into(),
            expr: expr.into(),
        };
        s.bindings.push(bind(1, "w"));
        let one = s.make(&[1], &[], "Bar");
        let two = s.insert(one, at(0.0, 9.0, 0.0));
        let id = s.of(two)[0];
        assert_eq!(s.bindings, [bind(1, "w"), bind(id, "w")]);
        s.bindings[1].expr = "w * 2".into();
        s.settle();
        s.bindings.sort_by_key(|b| b.body);
        assert_eq!(s.bindings, [bind(1, "w * 2"), bind(id, "w * 2")]);
        s.bindings.remove(0);
        s.settle();
        assert_eq!(s.bindings, []);
        assert_eq!(alike(&s.m, id), [1, id]);
        assert_eq!(leaders(&s.m), HashSet::from([1]));
    }

    #[test]
    fn components_are_saved_with_their_shape_once() {
        let sphere = Geometry::Sphere { r: 1.25 };
        let mut s = Shop::new(vec![
            body(1, block(4.0, 2.0, 2.0), [10.0, 0.0, 0.0]),
            body(2, sphere, [0.0; 3]),
            body(3, block(50.0, 50.0, 1.0), [0.0; 3]),
        ]);
        let plane = MirrorPlane {
            point: [0.0; 3],
            normal: [1.0, 0.0, 0.0],
            face: None,
        };
        let geom = Geometry::Linked {
            from: vec![Source::new(&s.m[0], Xform::IDENTITY)],
            make: Make::Mirror(plane),
        };
        s.m.push(body(4, geom, [0.0; 3]));
        // one that follows a body outside
        let geom = Geometry::Linked {
            from: vec![Source::new(&s.m[2], Xform::IDENTITY)],
            make: Make::Mirror(plane),
        };
        s.m.push(body(5, geom, [0.0; 3]));
        s.bindings.push(Binding {
            body: 2,
            at: vec![0],
            field: "Radius".into(),
            expr: "r".into(),
        });
        let ball = s.make(&[2], &[], "Ball");
        let pair = s.make(&[1, 4, 5], &[ball], "Pair");
        for k in 1..5 {
            s.insert(pair, turned(20.0 * k as f64, 100.0 * k as f64));
        }
        let settings = crate::doc::Settings {
            bindings: s.bindings.clone(),
            parameters: vec![("r".into(), "1.25".into())],
            ..Default::default()
        };
        let text = crate::doc::save_project(&s.m, &settings);
        assert_eq!(text.matches("Sphere").count(), 1);
        let (m, set) = crate::doc::load_project(&text, 1).unwrap();
        assert_eq!(m.last_id(), s.m.last_id());
        assert_eq!(m.assembly.comps, s.m.assembly.comps);
        assert_eq!(set.bindings, settings.bindings);
        let mut back = Shop::new(Vec::new());
        (back.m, back.bindings) = (m, set.bindings);
        back.settle();
        assert_eq!(back.m.len(), s.m.len());
        for b in &s.m {
            let ((c0, v0), (c1, v1)) = (s.solid(b.id), back.solid(b.id));
            assert!(
                (c0 - c1).length() < 1e-9 && (v0 - v1).abs() < 1e-9,
                "{}",
                b.name
            );
        }
        // the one outside still is followed, and the rest go by it
        back.shape(3, block(80.0, 50.0, 1.0));
        back.settle();
        let wide = |b: &&Body| (back.solid(b.id).1 - 4000.0).abs() < 1e-6;
        assert_eq!(back.m.iter().filter(wide).count(), 1 + 5);
        // written again, it is the same file
        let (m, set) = crate::doc::load_project(&text, 1).unwrap();
        assert_eq!(crate::doc::save_project(&m, &set), text);
        // counted by component
        let lines = crate::model::bom_tree(&back.m, |b| Some(back.solid(b.id).1));
        let short: Vec<(usize, &str, usize)> = lines
            .iter()
            .map(|(d, l)| (*d, l.name.as_str(), l.qty))
            .collect();
        assert_eq!(short[0], (0, "Pair", 5));
        assert_eq!(short[1], (1, "Ball", 1));
        assert_eq!(short.last(), Some(&(0, "b3", 1)));
        let sum: f64 = back.m.iter().map(|b| back.solid(b.id).1).sum();
        let top = lines.iter().filter(|(d, _)| *d == 0);
        let top: f64 = top.filter_map(|(_, l)| l.total_mass()).sum();
        assert!((sum - top).abs() < 1e-6 * sum);
        let csv = crate::model::bom_tree_csv(&lines, |_| "steel".into());
        assert!(csv.starts_with("Level,Item,Name,Qty"));
        assert!(csv.contains("\n1,1,Pair,5,steel"));
    }

    #[test]
    fn what_is_written_about_a_part_is_on_every_component_of_it() {
        use crate::card::DESCRIPTION;
        let mut s = Shop::new(vec![
            body(1, block(4.0, 2.0, 2.0), [10.0, 0.0, 0.0]),
            body(2, Geometry::Sphere { r: 1.25 }, [0.0; 3]),
            body(3, block(50.0, 50.0, 1.0), [0.0; 3]),
        ]);
        let ball = s.make(&[2], &[], "Ball");
        let pair = s.make(&[1], &[ball], "Pair");
        s.insert(pair, turned(20.0, 100.0));
        let def = |s: &Shop, name: &str| {
            let all = s.m.assembly.defs.iter();
            all.clone().find(|d| d.name == name).unwrap().id
        };
        let (ball, pair) = (def(&s, "Ball"), def(&s, "Pair"));
        let on = |s: &Shop, name: &str| -> Vec<String> {
            let its = s.m.iter().filter(|b| b.name == name);
            its.map(|b| b.card.number.clone()).collect()
        };
        // a part of one body and that body have the same, whichever it is written on
        write_field(&mut s.m, Some(ball), &[], NUMBER, "B-1");
        s.settle();
        assert_eq!(on(&s, "b2"), ["B-1", "B-1"]);
        let one = s.m.iter().find(|b| b.name == "b2").unwrap().id;
        write_field(&mut s.m, None, &[one], NUMBER, "B-2");
        s.settle();
        assert_eq!(on(&s, "b2"), ["B-2", "B-2"]);
        assert_eq!(s.m.assembly.card(ball).number, "B-2");
        // cleared, it is gone from both
        write_field(&mut s.m, Some(ball), &[], NUMBER, "");
        s.settle();
        assert_eq!(on(&s, "b2"), ["", ""]);
        assert_eq!(s.m.assembly.card(ball).number, "");
        // of one of several it is that body's alone, in every component
        let one = s.m.iter().find(|b| b.name == "b1").unwrap().id;
        write_field(&mut s.m, None, &[one], DESCRIPTION, "a block");
        write_field(&mut s.m, Some(pair), &[], "Finish", "zinc");
        s.settle();
        let said = |b: &&Body| b.card.description == "a block";
        assert_eq!(s.m.iter().filter(said).count(), 2);
        assert_eq!(s.m.assembly.card(pair).description, "");
        assert_eq!(s.m.assembly.card(pair).get("Finish"), "zinc");
        // numbers for all without one, line by line
        let lines = crate::model::bom_tree(&s.m, |_| Some(1.0));
        let count = number_lines(&mut s.m, &lines, "P-008");
        s.settle();
        // (the pair, its ball and block, the plate)
        assert_eq!(count, 4);
        let lines = crate::model::bom_tree(&s.m, |_| Some(1.0));
        let mut numbers: Vec<&str> = lines.iter().map(|(_, l)| &*l.card.number).collect();
        assert_eq!(numbers[0], "P-008");
        numbers.sort_unstable();
        assert_eq!(numbers, ["P-008", "P-009", "P-010", "P-011"]);
        assert_eq!(number_lines(&mut s.m, &lines, "P-008"), 0);
        // it is in the project, and one with nothing written has nothing of it
        let text = crate::doc::save_project(&s.m, &Default::default());
        let (again, _) = crate::doc::load_project(&text, 1).unwrap();
        let cards = |m: &Model| m.iter().map(|b| b.card.clone()).collect::<Vec<_>>();
        assert_eq!(cards(&again), cards(&s.m));
        for d in &s.m.assembly.defs {
            assert_eq!(again.assembly.card(d.id), s.m.assembly.card(d.id));
        }
        let bare = Shop::new(vec![body(1, block(4.0, 2.0, 2.0), [0.0; 3])]);
        let text = crate::doc::save_project(&bare.m, &Default::default());
        assert!(!text.contains("card"));
        // and in STEP, there and back
        let mut cache = crate::model::BuiltCache::default();
        crate::model::refresh_cache(&s.m, &mut cache);
        let pmi = Default::default();
        let file = crate::files::cad_file(
            &s.m,
            &s.m.assembly,
            &cache,
            &pmi,
            "all",
            crate::files::Cad::Step,
        );
        let path = std::env::temp_dir().join(format!("nurbix-card-{}.step", std::process::id()));
        std::fs::write(&path, file.unwrap().text).unwrap();
        let read = crate::files::import_file(&path);
        std::fs::remove_file(&path).unwrap();
        let read = read.unwrap();
        let mut back = Shop::new(Vec::new());
        let next = (&mut back.next, &mut back.rev);
        let loose = crate::files::put_components(
            &read.tree.unwrap(),
            read.bodies,
            &mut back.m,
            &mut back.bindings,
            next,
            &mut Default::default(),
        );
        assert!(loose.is_empty());
        back.settle();
        for (name, d) in [("Pair", pair), ("Ball", ball)] {
            let (a, b) = (s.m.assembly.card(d), back.m.assembly.card(def(&back, name)));
            assert_eq!((&a.number, &a.description), (&b.number, &b.description));
        }
        let mut a: Vec<String> = s.m.iter().map(|b| b.card.number.clone()).collect();
        let mut b: Vec<String> = back.m.iter().map(|b| b.card.number.clone()).collect();
        a.sort();
        b.sort();
        assert_eq!(a, b);
    }

    #[test]
    fn components_go_out_to_step_and_come_back() {
        let mut s = Shop::new(vec![
            body(1, block(4.0, 2.0, 2.0), [10.0, 0.0, 0.0]),
            body(2, Geometry::Sphere { r: 1.25 }, [0.0; 3]),
            body(3, block(50.0, 50.0, 1.0), [0.0; 3]),
        ]);
        let ball = s.make(&[2], &[], "Ball");
        let pair = s.make(&[1], &[ball], "Pair");
        for k in 1..4 {
            s.insert(pair, turned(20.0 * k as f64, 100.0 * k as f64));
        }
        // in one of them a body is hidden: that is another product
        let k = s.m.iter().rposition(|b| b.name == "b1").unwrap();
        s.m[k].visible = false;
        s.settle();
        let mut cache = crate::model::BuiltCache::default();
        crate::model::refresh_cache(&s.m, &mut cache);
        let write = |m: &Model, cache: &crate::model::BuiltCache| {
            let pmi = Default::default();
            crate::files::cad_file(m, &m.assembly, cache, &pmi, "all", crate::files::Cad::Step)
                .unwrap()
        };
        let file = write(&s.m, &cache);
        let count = |t: &str| file.text.matches(t).count();
        assert_eq!(count("MANIFOLD_SOLID_BREP("), 3, "each shape once");
        // the whole, the plate, the ball, the pair, its block, and the pair without that
        assert_eq!(count("PRODUCT("), 6);
        assert_eq!(file.bodies, 1 + 4 + 3);
        let path = std::env::temp_dir().join(format!("nurbix-tree-{}.step", std::process::id()));
        std::fs::write(&path, &file.text).unwrap();
        let read = crate::files::import_file(&path);
        std::fs::remove_file(&path).unwrap();
        let read = read.unwrap();
        let tree = read.tree.unwrap();
        for whole in [false, true] {
            let mut rev = 0;
            let (brought, inside) =
                crate::files::components(&tree, &read.bodies, whole, &mut || {
                    rev += 1;
                    rev
                });
            assert!(inside.iter().all(|x| *x));
            let mut back = Shop::new(Vec::new());
            let ids = bring_in(&mut back.m, &mut back.bindings, &mut back.next, brought);
            assert_eq!(ids.len(), 8);
            // it can be saved at once, and opened again
            let text = crate::doc::save_project(&back.m, &Default::default());
            let (again, _) = crate::doc::load_project(&text, 1).unwrap();
            assert_eq!(again.len(), 8);
            // as can what was written with its bodies without numbers
            let mut old: serde_json::Value = serde_json::from_str(&text).unwrap();
            for d in old["assembly"]["definitions"].as_array_mut().unwrap() {
                for b in d
                    .get_mut("bodies")
                    .into_iter()
                    .flat_map(|b| b.as_array_mut().unwrap())
                {
                    b["id"] = 0.into();
                }
            }
            let (again, _) = crate::doc::load_project(&old.to_string(), 1).unwrap();
            assert_eq!(again.len(), 8);
            back.settle();
            assert_eq!(back.m.len(), 8);
            // every body is where it was
            for b in s.m.iter().filter(|b| b.visible) {
                let (c0, v0) = s.solid(b.id);
                let there = back.m.iter().filter(|x| {
                    let (c1, v1) = back.solid(x.id);
                    // (a ball read back has its triangles elsewhere)
                    (c0 - c1).length() < 1e-7 && (v0 - v1).abs() < 1e-5 * v0
                });
                assert_eq!(there.count(), 1, "{}", b.name);
            }
            // and a ball changed changes all
            let a = &back.m.assembly;
            let tops = a.comps.iter().filter(|c| c.parent.is_none());
            assert_eq!(tops.count(), if whole { 1 } else { 5 });
            let of = |n: &str| a.defs.iter().find(|d| d.name == n).unwrap().id;
            assert_eq!((a.count(of("Ball")), a.count(of("Pair"))), (4, 4 - 1));
            assert!(a.comps.iter().any(|c| c.name == "Pair:2"));
            let one = back.m.iter().find(|b| b.name == "Ball").unwrap().id;
            back.shape(one, Geometry::Sphere { r: 3.0 });
            back.settle();
            let big = |b: &&Body| matches!(b.geom, Geometry::Sphere { .. });
            assert_eq!(back.m.iter().filter(big).count(), 4);
        }
    }

    /// A cylinder (barrel 1, rod 2 sliding in it along x, out by 5) and a second one, 100 up.
    fn two_rams() -> (Shop, u64, u64) {
        let x = Vec3::new(1.0, 0.0, 0.0);
        let barrel = body(1, block(40.0, 10.0, 10.0), [0.0; 3]);
        let rod = body(2, block(40.0, 4.0, 4.0), [5.0, 3.0, 3.0]);
        let hole = (Vec3::new(0.0, 5.0, 5.0), x);
        let mut rod =
            crate::model::slider_mated(&rod, (Vec3::new(5.0, 5.0, 5.0), x), &barrel, hole);
        rod.mates[0].limits = Some([0.0, 30.0]);
        let mut s = Shop::new(vec![barrel, rod]);
        s.settle();
        let one = s.make(&[1, 2], &[], "Ram");
        let two = s.insert(one, at(0.0, 0.0, 100.0));
        (s, one, two)
    }

    /// The body of component `comp` in place `slot`.
    fn inside(s: &Shop, comp: u64, slot: u32) -> u64 {
        let is = |b: &&Body| b.member.is_some_and(|p| (p.comp, p.slot) == (comp, slot));
        s.m.iter().find(is).unwrap().id
    }

    #[test]
    fn a_flexible_component_moves_within_itself() {
        let (mut s, one, two) = two_rams();
        assert_eq!(s.body(2).pos[0], 5.0);
        // rigid, its rod does not move in it
        s.body(2).mates[0].gap = 20.0;
        s.settle();
        assert_eq!(s.body(2).pos[0], 5.0);
        s.body(2).mates[0].gap = 5.0;
        s.bend(one, true).unwrap();
        assert_eq!((s.body(1).unit(), s.body(2).unit()), (Some(one), None));
        let def = s.m.assembly.def_of(one).unwrap().clone();
        s.body(2).mates[0].gap = 20.0;
        s.settle();
        assert_eq!(s.body(2).pos[0], 20.0);
        // the other is as it was, and so is what both are made of
        let other = inside(&s, two, 2);
        assert_eq!(s.body(other).pos[0], 5.0);
        let now = s.m.assembly.def_of(one).unwrap();
        assert!(
            now.joints == def.joints
                && near(&placed(&now.pieces[1].body), &placed(&def.pieces[1].body))
        );
        // its base moved, the rod goes along, as far out as it was
        s.body(1).pos = [7.0, 1.0, -3.0];
        s.body(1).rot[2] = 90.0;
        s.settle();
        assert_eq!(s.body(2).mates[0].gap, 20.0);
        let b = s.body(2).world_xform().point(Vec3::new(0.0, 2.0, 2.0));
        assert!(
            (b - Vec3::new(7.0 - 5.0, 21.0, 2.0)).length() < 1e-9,
            "{b:?}"
        );
        // moved as a whole it stays as it is
        shift(&mut s.m, one, &at(10.0, 0.0, 0.0));
        s.settle();
        let c = s.body(2).world_xform().point(Vec3::new(0.0, 2.0, 2.0));
        assert!((c - b - Vec3::new(10.0, 0.0, 0.0)).length() < 1e-9);
        // a change of the shape and of the limits reaches both
        s.shape(other, block(44.0, 4.0, 4.0));
        s.settle();
        assert!((s.solid(2).1 - 44.0 * 16.0).abs() < 1e-6);
        assert!((s.body(2).mates[0].gap - 20.0).abs() < 1e-12);
        // and so does one of what holds the rod, but not where it is
        s.body(2).mates[0].limits = Some([0.0, 25.0]);
        s.settle();
        let held = &s.body(other).mates[0];
        assert_eq!((held.limits, held.gap), (Some([0.0, 25.0]), 5.0));
        assert!((s.body(2).mates[0].gap - 20.0).abs() < 1e-12);
        // rigid again it is as the other
        s.bend(one, false).unwrap();
        let a = s
            .body(2)
            .world_xform()
            .then(&s.body(1).world_xform().inverse());
        assert!((a.t.x - 5.0).abs() < 1e-9 && s.body(2).unit() == Some(one));
        assert_eq!(s.body(2).mates[0].gap, 5.0);
    }

    #[test]
    fn a_flexible_component_opened_is_at_rest_and_then_as_it_was() {
        let (mut s, one, two) = two_rams();
        s.bend(one, true).unwrap();
        s.body(2).mates[0].gap = 25.0;
        s.settle();
        let was = s.m.clone();
        s.open(Some(one));
        assert_eq!(s.body(2).pos[0], 5.0);
        // what is done to it there is done to both: its rod 2 farther out, its barrel longer,
        // a cap on it
        s.body(2).mates[0].gap = 7.0;
        s.shape(1, block(50.0, 10.0, 10.0));
        let mut cap = body(900, block(2.0, 10.0, 10.0), [-2.0, 0.0, 0.0]);
        cap.member = Some(Member::new(one));
        s.m.push(cap);
        s.settle();
        // (written while it is open it comes back as it is when closed)
        let text = crate::doc::save_project(&s.m, &Default::default());
        let back = crate::doc::load_project(&text, 1).unwrap().0;
        s.open(None);
        assert_eq!((s.body(2).pos[0], s.body(2).mates[0].gap), (25.0, 25.0));
        assert_eq!(s.m.assembly.def_of(one).unwrap().pieces.len(), 3);
        let other = inside(&s, two, 2);
        assert_eq!(s.body(other).pos[0], 7.0);
        let mut read = Shop::new(Vec::new());
        read.m = back;
        read.settle();
        assert_eq!(read.body(2).pos[0], 25.0);
        // the other one opened, the flexible one stays where it is
        s.open(Some(two));
        s.body(other).mates[0].gap = 9.0;
        s.settle();
        assert_eq!(s.body(2).pos[0], 25.0);
        s.open(None);
        let d = s.m.assembly.def_of(one).unwrap();
        assert_eq!(d.joints[0].mate.gap, 9.0);
        // taken apart while it is open, it stays as it stood
        s.m = was;
        s.open(Some(one));
        let (m, b, n) = (&mut s.m, &mut s.bindings, &mut s.next);
        dissolve(m, b, n, one);
        s.settle();
        assert_eq!(s.body(2).pos[0], 25.0);
    }

    #[test]
    fn a_flexible_component_in_another_stands_alike_in_all_of_it() {
        let (mut s, one, _) = two_rams();
        // an arm on the frame, held by the ram: both hinged to the frame, the rod to the arm
        let z = Vec3::new(0.0, 0.0, 1.0);
        s.body(1).pos = [0.0, 0.0, 0.0];
        let frame = body(3, block(100.0, 100.0, 2.0), [0.0, 0.0, -20.0]);
        let arm = body(4, block(5.0, 60.0, 5.0), [60.0, -50.0, 0.0]);
        let pins = [
            Vec3::new(0.0, 5.0, 0.0),
            Vec3::new(60.0, -50.0, 0.0),
            Vec3::new(45.0, 5.0, 0.0),
        ];
        s.m.push(frame);
        s.m.push(arm);
        s.settle();
        s.bend(one, true).unwrap();
        let hinge = |s: &mut Shop, id: u64, to: u64, p: Vec3| {
            let of = |id: u64| s.m.iter().find(|b| b.id == id).unwrap().clone();
            let (own, to) = (of(id), of(to));
            let bare = Body {
                mates: Vec::new(),
                ..own
            };
            let m = crate::model::hinge_mated(&bare, (p, z), &to, (p, z)).mates;
            s.body(id).mates.extend(m);
        };
        hinge(&mut s, 1, 3, pins[0]);
        hinge(&mut s, 4, 3, pins[1]);
        hinge(&mut s, 4, 2, pins[2]);
        s.settle();
        assert_eq!(s.body(2).pos[0], 5.0);
        // the arm turned, the ram turns and its rod comes out
        s.body(4).mates[0].gap -= 15.0;
        s.settle();
        let out = s.body(2).mates[0].gap;
        assert!((out - 5.0).abs() > 5.0, "{out}");
        for k in 0..s.m.len() {
            assert!(crate::model::mates_error(&s.m, k) < 1e-6);
        }
        // the whole a part, and another of it: the ram in it stands alike
        let whole = s.make(&[3, 4], &[one], "Lift");
        let p = s.m.assembly.def_of(whole).unwrap();
        let ram = p.parts[0].loose.clone().unwrap();
        assert_eq!(ram.values.len(), 1);
        assert!(s
            .m
            .iter()
            .filter(|b| b.member.unwrap().comp != 0)
            .all(|b| b.unit().is_some()));
        let first = s.m.assembly.comp(whole).unwrap().at;
        let second = s.insert(whole, first.then(&at(0.0, 300.0, 0.0)));
        let kid = |s: &Shop, of: u64| {
            let c = s.m.assembly.comps.iter().find(|c| c.parent == Some(of));
            c.unwrap().id
        };
        let twin = kid(&s, second);
        let there = inside(&s, twin, 2);
        let step = Vec3::new(0.0, 300.0, 0.0);
        let way = |s: &mut Shop| s.body(there).offset() - s.body(2).offset();
        assert!((way(&mut s) - step).length() < 1e-9);
        let gap = s.body(2).mates[0].gap;
        assert_eq!(s.body(there).mates[0].gap, gap);
        // moved, the second goes as one
        s.body(there).pos[2] += 12.0;
        s.settle();
        let ids = s.of(second);
        assert!(ids
            .iter()
            .all(|&id| s.m.iter().any(|b| b.id == id && b.unit() == Some(second))));
        let arm2 = inside(
            &s,
            second,
            s.m.iter().find(|b| b.id == 4).unwrap().member.unwrap().slot,
        );
        assert!((s.body(arm2).pos[2] - 12.0).abs() < 1e-9);
        // the arm turned in the first one open, it is so in the second
        s.open(Some(whole));
        s.body(4).mates[0].gap += 8.0;
        s.settle();
        s.open(None);
        assert!((s.body(2).mates[0].gap - out).abs() > 2.0);
        assert!((way(&mut s) - step - Vec3::new(0.0, 0.0, 12.0)).length() < 1e-9);
        // and the second made flexible turns by itself, with the ram in it
        s.bend(second, true).unwrap();
        let (was, own) = (s.body(2).offset(), s.body(there).offset());
        s.body(arm2).mates[0].gap -= 10.0;
        s.settle();
        assert!((s.body(there).offset() - own).length() > 2.0);
        assert!((s.body(2).offset() - was).length() < 1e-12);
        for k in 0..s.m.len() {
            assert!(crate::model::mates_error(&s.m, k) < 1e-6);
        }
        // kept by the file
        let text = crate::doc::save_project(&s.m, &Default::default());
        let mut read = Shop::new(Vec::new());
        read.m = crate::doc::load_project(&text, 1).unwrap().0;
        read.settle();
        for (a, b) in s.m.iter().zip(read.m.iter()) {
            assert!((a.offset() - b.offset()).length() < 1e-9, "{}", a.name);
            assert_eq!(a.unit(), b.unit());
        }
        // opened and closed it is as it was, and rigid again as the first
        let now = s.body(there).offset();
        s.open(Some(twin));
        s.open(None);
        assert!((s.body(there).offset() - now).length() < 1e-9);
        s.bend(second, false).unwrap();
        assert!((way(&mut s) - step - Vec3::new(0.0, 0.0, 12.0)).length() < 1e-9);
    }

    #[test]
    fn a_flexible_component_is_written_and_copied_as_it_stands() {
        let (mut s, one, _) = two_rams();
        let def = s.m.assembly.comp(one).unwrap().def;
        for k in 2..4 {
            s.insert(one, at(0.0, 0.0, 100.0 * k as f64));
        }
        s.bend(one, true).unwrap();
        s.body(2).mates[0].gap = 30.0;
        s.settle();
        // one more like it is as it is
        let copy = {
            let (m, b, n) = (&mut s.m, &mut s.bindings, &mut s.next);
            let copy = insert(m, b, n, def, at(0.0, 50.0, 0.0)).unwrap();
            bend_like(m, b, n, copy, one);
            copy
        };
        s.settle();
        let rod = inside(&s, copy, 2);
        assert_eq!((s.body(rod).pos[0], s.body(rod).mates[0].gap), (30.0, 30.0));
        // by the clipboard too
        let text = crate::clip::copy(&s.m, &Default::default(), &[], &[one, copy], "x");
        let clip = crate::clip::read(&text).unwrap().unwrap();
        assert_eq!(clip.parts.len(), 1);
        for (_, _, stands) in &clip.placed {
            assert!(stands
                .as_ref()
                .is_some_and(|p| p.at.len() == 1 && p.values.len() == 1));
        }
        // in STEP the two that stand alike are one product, and the rest another
        let mut cache = crate::model::BuiltCache::default();
        crate::model::refresh_cache(&s.m, &mut cache);
        let pmi = Default::default();
        let file = crate::files::cad_file(
            &s.m,
            &s.m.assembly,
            &cache,
            &pmi,
            "all",
            crate::files::Cad::Step,
        )
        .unwrap();
        let count = |t: &str| file.text.matches(t).count();
        assert_eq!((file.bodies, count("MANIFOLD_SOLID_BREP(")), (10, 4));
        let path = std::env::temp_dir().join(format!("nurbix-ram-{}.step", std::process::id()));
        std::fs::write(&path, &file.text).unwrap();
        let read = crate::files::import_file(&path);
        std::fs::remove_file(&path).unwrap();
        let tree = read.unwrap();
        let mut rods: Vec<i64> = (tree.bodies.iter())
            .filter_map(|b| match &b.geom {
                Geometry::Brep(p) => p.bounds().map(|(lo, hi)| (lo, hi, b.xf)),
                _ => None,
            })
            .map(|(lo, hi, xf)| (xf.point(lo), xf.point(hi)))
            .filter(|(lo, hi)| (hi.z - lo.z - 4.0).abs() < 1e-6)
            .map(|(lo, _)| lo.x.round() as i64)
            .collect();
        rods.sort_unstable();
        assert_eq!(rods, [5, 5, 5, 30, 30]);
    }

    #[test]
    fn what_cannot_move_is_not_made_flexible() {
        let mut s = Shop::new(vec![
            body(1, block(4.0, 2.0, 2.0), [0.0; 3]),
            body(2, block(4.0, 2.0, 2.0), [9.0, 0.0, 0.0]),
        ]);
        let c = s.make(&[1, 2], &[], "Two");
        assert!(s.bend(c, true).unwrap_err().starts_with("Nothing in it"));
        let whole = s.make(&[], &[c], "Around");
        assert!(s.bend(c, true).unwrap_err().starts_with("Edit in place"));
        assert!(s.bend(whole, true).is_err() && s.bend(9999, true).is_err());
    }

    /// Random edits: whatever is done, the components settle and are as their definitions.
    #[test]
    fn components_settle_after_anything() {
        // (SEEDS=5000 FROM=100 tries so many others)
        let asked = |name: &str| std::env::var(name).ok().and_then(|v| v.parse::<u64>().ok());
        let from = asked("FROM").unwrap_or(0);
        let all = from..from + asked("SEEDS").unwrap_or(60);
        let bent: usize = all.into_par_iter().map(anything).sum();
        assert!(bent > 500, "{bent} flexible ones");
    }

    /// How many of the steps left a flexible component in the model.
    fn anything(start: u64) -> usize {
        let mut seed = 7u64 + start;
        let mut bent = 0;
        let mut roll = move |n: usize| {
            seed = seed
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            (seed >> 33) as usize % n
        };
        for round in 0..20 {
            let mut all: Vec<Body> = (1..=6)
                .map(|k| body(k, block(k as f64, 1.0, 1.0), [k as f64 * 3.0, 0.0, 0.0]))
                .collect();
            // (in every other round some of them slide along the one before)
            for k in [1, 2, 4, 5] {
                if round % 2 == 1 {
                    let x = Vec3::new(1.0, 0.0, 0.0);
                    let (own, to) = (all[k].offset(), all[k - 1].offset());
                    all[k] = crate::model::slider_mated(&all[k], (own, x), &all[k - 1], (to, x));
                }
            }
            let mut s = Shop::new(all);
            let kept = s.m.clone();
            let mut undo = vec![(kept, s.bindings.clone())];
            for _ in 0..30 {
                let n = s.m.len();
                if n == 0 {
                    break;
                }
                let k = roll(n);
                let id = s.m[k].id;
                let comps: Vec<u64> = s.m.assembly.comps.iter().map(|c| c.id).collect();
                let comp = (!comps.is_empty()).then(|| comps[roll(comps.len())]);
                match (roll(17), comp) {
                    (13, Some(c)) if n < 150 => {
                        let plane = ([roll(9) as f64, 0.0, 0.0], [1.0, roll(3) as f64, 0.5]);
                        let (m, b, next) = (&mut s.m, &mut s.bindings, &mut s.next);
                        let _ = crate::variant::mirror(m, b, next, c, &plane, &|_| None);
                    }
                    (14 | 15, Some(c)) => {
                        let (m, b, next) = (&mut s.m, &mut s.bindings, &mut s.next);
                        let _ = crate::variant::part_ways(m, b, next, c);
                    }
                    (16, Some(c)) => {
                        let (m, b, next) = (&mut s.m, &mut s.bindings, &mut s.next);
                        let _ = crate::variant::rejoin(m, b, next, c);
                    }
                    (10 | 11, Some(c)) => {
                        let on = roll(3) > 0;
                        let _ = bend(&mut s.m, &mut s.bindings, &mut s.next, c, on);
                    }
                    (12, _) => {
                        let by = roll(9) as f64;
                        let mates = s.m.iter_mut().filter(|b| b.id % 2 == 0);
                        mates.flat_map(|b| &mut b.mates).for_each(|m| m.gap += by);
                    }
                    (0, _) => {
                        let open = s.m.assembly.open;
                        let here = |b: &&Body| b.member.map(|p| p.comp) == open;
                        let ids: Vec<u64> = s.m.iter().filter(here).map(|b| b.id).take(2).collect();
                        let kids = &s.m.assembly.comps;
                        let kids = kids.iter().filter(|c| c.parent == open).map(|c| c.id);
                        let kids: Vec<u64> = kids.take(roll(3)).collect();
                        let _ = make(&mut s.m, &mut s.bindings, &mut s.next, &ids, &kids, "C");
                    }
                    (1, Some(c)) if n < 150 => {
                        let def = s.m.assembly.comp(c).unwrap().def;
                        let x = turned(roll(360) as f64, roll(50) as f64);
                        let _ = insert(&mut s.m, &mut s.bindings, &mut s.next, def, x);
                    }
                    (2, c) => open(&mut s.m, &mut s.bindings, &mut s.next, c),
                    (3, Some(c)) if roll(3) == 0 => {
                        dissolve(&mut s.m, &mut s.bindings, &mut s.next, c)
                    }
                    (4, Some(c)) => separate(&mut s.m, &mut s.bindings, &mut s.next, c),
                    (5, Some(c)) if roll(3) == 0 => {
                        remove(&mut s.m, &mut s.bindings, &mut s.next, c)
                    }
                    (6, _) if roll(3) == 0 => {
                        s.m.remove(k);
                    }
                    (7, _) => s.shape(id, block(1.0 + roll(9) as f64, 2.0, 1.0)),
                    (8, _) if undo.len() > 1 => {
                        undo.pop();
                        (s.m, s.bindings) = undo.last().unwrap().clone();
                    }
                    _ => {
                        s.body(id).pos[roll(3)] += roll(20) as f64;
                        s.body(id).rot[roll(3)] = roll(360) as f64;
                    }
                }
                s.settle();
                bent += s.m.assembly.comps.iter().filter(|c| c.loose).count().min(1);
                undo.push((s.m.clone(), s.bindings.clone()));
            }
        }
        bent
    }

    /// What a frame's upkeep costs with 5 000 components at rest, and with one moved.
    #[test]
    #[ignore = "a measurement"]
    fn cost_of_5000_components() {
        let mut s = Shop::new(vec![body(1, block(4.0, 4.0, 20.0), [0.0; 3])]);
        let bolt = s.make(&[1], &[], "Bolt");
        let def = s.m.assembly.comp(bolt).unwrap().def;
        let clock = std::time::Instant::now();
        let a = Arc::make_mut(&mut s.m.assembly);
        for k in 1..5000u64 {
            a.comps.push(Comp {
                id: 10_000 + k,
                def,
                name: format!("Bolt:{}", k + 1),
                parent: None,
                slot: NEW,
                at: turned(k as f64, k as f64),
                loose: false,
                held: None,
                apart: None,
            });
            let mut b = s.m.list[0].clone();
            b.id = 20_000 + k;
            place(&mut b, &turned(k as f64, k as f64));
            b.member = Some(Member {
                comp: 10_000 + k,
                ..b.member.unwrap()
            });
            s.m.list.push(b);
        }
        s.next = 50_000;
        s.settle();
        println!("set up {:?}", clock.elapsed());
        for moved in [false, true] {
            let clock = std::time::Instant::now();
            for k in 0..20 {
                if moved {
                    s.m[k].pos[0] += 1.0;
                }
                settle(&mut s.m, &mut s.bindings, &mut s.next);
            }
            println!("moved {moved}: {:?} a frame", clock.elapsed() / 20);
        }
        let rest = Rest::of(&s.m, &s.bindings);
        let clock = std::time::Instant::now();
        assert!((0..20).all(|_| rest.holds(&s.m, &s.bindings)));
        println!("told at rest: {:?} a frame", clock.elapsed() / 20);
        s.m[7].pos[0] += 1e-6;
        assert!(!rest.holds(&s.m, &s.bindings));
    }
}
