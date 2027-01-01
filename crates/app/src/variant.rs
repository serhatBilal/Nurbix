//! Parts made from another part of the model, which they follow: its mirror image, or the
//! same part with steps of its own, such as a hole drilled through it where it is built in.
//!
//! Each body of such a part is made of the same body of the other ([`Make::Part`]) with its
//! own steps on top, and each part in it stands for one in the other. [`follow`] brings them
//! up to date whenever the other changes. What is in it, and where, is for the other to say;
//! a body deleted in it makes it a part by itself ([`untie`]).
//!
//! Open for editing in place a component of a part with steps of its own stands as the part
//! it follows, so that one can be changed there ([`Comp::apart`]); its own steps are back when
//! that is done. A mirror image is not opened.

use crate::assembly::{
    alike_poses, fitted, place, placed, put_whole, realise, settle, standing, wire, Assembly, Comp,
    Def, Model, Piece, Place,
};
use crate::derived::{anew, itself, lacks_part, like_part, near, seen_part, without_part};
use crate::doc::Binding;
use crate::model::{whole_geometry, Body};
use nurbix_brep::{Reflection, Xform};
use nurbix_nurbs::Vec3;
use std::collections::{BTreeMap, HashMap, HashSet};
use std::sync::Arc;

/// What a definition follows.
#[derive(Clone, Debug, PartialEq)]
pub struct Like {
    /// The definition followed.
    pub of: u64,
    /// It is the mirror image of that one, across the plane x = 0 of its frame.
    pub mirrored: bool,
    /// The parts in it that stand for others of that one, by their places.
    pub parts: BTreeMap<u32, Stand>,
}

/// A part that stands for another.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Stand {
    /// The definition that is there in the one followed.
    pub of: u64,
    pub def: u64,
    /// In a mirror image: the plane across which the part is its own image, so that it is
    /// itself there.
    pub across: Option<Plane>,
}

/// A point of a plane and its normal.
pub type Plane = ([f64; 3], [f64; 3]);

pub const MIRRORED: &str =
    "It is the mirror image of another part: edit that, or make this one independent first";

impl Assembly {
    /// The definition `def` has its shape from, but for steps of its own: itself where it
    /// follows none.
    pub fn part_of(&self, def: u64) -> u64 {
        let (mut at, mut seen) = (def, HashSet::new());
        while seen.insert(at) {
            match self.def(at).and_then(|d| d.like.as_ref()) {
                Some(l) if !l.mirrored && self.def(l.of).is_some() => at = l.of,
                _ => break,
            }
        }
        at
    }

    /// Whether `comp`, or one it is in, is a mirror image, which is not opened.
    pub fn is_image(&self, comp: u64) -> bool {
        let image = |c: u64| {
            let part = self.comp(c).map(|c| self.part_of(c.def));
            let like = part.and_then(|d| self.def(d)?.like.as_ref());
            like.is_some_and(|l| l.mirrored)
        };
        self.way_out(comp).into_iter().any(image)
    }

    /// The definitions in use: those of components, those they follow, and all in these.
    pub(crate) fn needed(&self) -> HashSet<u64> {
        let own = self.comps.iter().flat_map(|c| [Some(c.def), c.apart]);
        let mut stack: Vec<u64> = own.flatten().collect();
        let mut out = HashSet::new();
        let at: HashMap<u64, &Def> = self.defs.iter().map(|d| (d.id, d)).collect();
        while let Some(id) = stack.pop() {
            let Some(d) = at.get(&id).filter(|_| out.insert(id)) else {
                continue;
            };
            stack.extend(d.like.as_ref().map(|l| l.of));
            stack.extend(d.parts.iter().map(|p| p.def));
        }
        out
    }

    /// A name no definition has: `name`, or with a number after it.
    fn free_name(&self, name: &str) -> String {
        let used = |n: &str| self.defs.iter().any(|d| d.name == n);
        let more = (2..).map(|k| format!("{name} ({k})"));
        let mut all = std::iter::once(name.to_string()).chain(more);
        all.find(|n| !used(n)).unwrap_or_default()
    }

    pub fn followed(&self, def: u64) -> bool {
        let of = |d: &Def| d.like.as_ref().map(|l| l.of);
        self.defs.iter().any(|d| of(d) == Some(def))
    }
}

fn v3(a: [f64; 3]) -> Vec3 {
    Vec3::new(a[0], a[1], a[2])
}

fn mirror_of(plane: &Plane) -> Option<Reflection> {
    Reflection::across(v3(plane.0), v3(plane.1))
}

/// The plane x = 0, across which mirror images are made.
fn middle() -> Plane {
    ([0.0; 3], [1.0, 0.0, 0.0])
}

/// A placement with a mirror before it and one after it, which is one again.
fn between(first: &Plane, at: &Xform, last: &Plane) -> Option<Xform> {
    let (a, b) = (mirror_of(first)?, mirror_of(last)?);
    let to = |v: Vec3| b.dir(at.dir(a.dir(v)));
    let axes = [
        to(Vec3::new(1.0, 0.0, 0.0)),
        to(Vec3::new(0.0, 1.0, 0.0)),
        to(Vec3::new(0.0, 0.0, 1.0)),
    ];
    let row = |f: fn(&Vec3) -> f64| [f(&axes[0]), f(&axes[1]), f(&axes[2])];
    Some(Xform {
        r: [row(|v| v.x), row(|v| v.y), row(|v| v.z)],
        t: b.point(at.point(a.point(Vec3::ZERO))),
        s: at.s,
    })
}

/// A number for a changed shape that none of the model has had.
pub(crate) fn fresh(m: &Model, next_id: &mut u64) -> u64 {
    let pieces = m.assembly.defs.iter().flat_map(|d| &d.pieces);
    let all = pieces.map(|p| p.body.rev).chain(m.iter().map(|b| b.rev));
    *next_id = all.max().unwrap_or(0).max(*next_id) + 1;
    *next_id - 1
}

/// The bodies of component `comp` as its definition has them, all but where they stand: their
/// shapes, and the values of them that go by parameters.
fn reshape(m: &mut Model, bindings: &mut Vec<Binding>, comp: u64) {
    let a = m.assembly.clone();
    let (Some(c), Some(def)) = (a.comp(comp), a.def_of(comp)) else {
        return;
    };
    let own = |b: &Body| b.member.filter(|p| p.comp == comp).map(|p| p.slot);
    let ids: HashMap<u32, u64> = (m.iter())
        .filter_map(|b| own(b).map(|s| (s, b.id)))
        .collect();
    let (mut mine, mut bound): (HashSet<u64>, Vec<Binding>) = Default::default();
    for b in m.iter_mut() {
        let Some(p) = own(b).and_then(|s| def.piece(s)) else {
            continue;
        };
        mine.insert(b.id);
        bound.extend(p.bindings.iter().map(|x| Binding {
            body: b.id,
            ..x.clone()
        }));
        let e = crate::assembly::expanded(&p.body, &ids, &c.at);
        let (used, visible) = match b.used == p.body.used {
            true => (b.used, b.visible),
            false => (p.body.used, p.body.visible),
        };
        *b = Body {
            id: b.id,
            pos: b.pos,
            rot: b.rot,
            mates: std::mem::take(&mut b.mates),
            member: b.member,
            used,
            visible,
            ..e
        };
    }
    bindings.retain(|b| b.is_place() || !mine.contains(&b.body));
    bindings.extend(bound);
}

/// Component `comp` is one of definition `def`, which has its bodies and parts in the same
/// places as the one it was of.
fn recast(m: &mut Model, bindings: &mut Vec<Binding>, comp: u64, def: u64) {
    let Some(c) = Arc::make_mut(&mut m.assembly)
        .comps
        .iter_mut()
        .find(|c| c.id == comp)
    else {
        return;
    };
    c.def = def;
    reshape(m, bindings, comp);
    let a = m.assembly.clone();
    let parts = a.def(def).map_or(&[][..], |d| &d.parts);
    for kid in a.comps.iter().filter(|k| k.parent == Some(comp)) {
        let to = parts.iter().find(|p| p.slot == kid.slot).map(|p| p.def);
        if let Some(to) = to.filter(|d| *d != kid.def) {
            recast(m, bindings, kid.id, to);
        }
    }
    wire(m, comp);
}

/// Component `comp` is one of `def` when it is not open.
fn become_of(m: &mut Model, bindings: &mut Vec<Binding>, comp: u64, def: u64) {
    match m.assembly.comp(comp).is_some_and(|c| c.apart.is_some()) {
        true => set_apart(m, comp, Some(def)),
        false => recast(m, bindings, comp, def),
    }
}

fn same_places(a: &Def, b: &Def) -> bool {
    let all = |d: &Def| -> HashSet<(bool, u32)> {
        let pieces = d.pieces.iter().map(|p| (true, p.slot));
        pieces
            .chain(d.parts.iter().map(|p| (false, p.slot)))
            .collect()
    };
    all(a) == all(b)
}

/// What was opened and is so no more has its own steps again, and what is open stands as the
/// part it follows. Returns whether that changed any.
pub(crate) fn turn_open(m: &mut Model, bindings: &mut Vec<Binding>) -> bool {
    let a = m.assembly.clone();
    let chain = a.chain();
    let mut any = false;
    for c in a.comps.iter().filter(|c| !chain.contains(&c.id)) {
        let Some(own) = c.apart.and_then(|id| a.def(id)) else {
            continue;
        };
        // (they have the same in them whenever the model is at rest)
        if a.def(c.def).is_some_and(|d| same_places(d, own)) {
            recast(m, bindings, c.id, own.id);
        }
        set_apart(m, c.id, None);
        any = true;
    }
    // (from the outside in: what is in one that stands as its part is of that one's)
    for id in chain.into_iter().rev() {
        let a = m.assembly.clone();
        let Some((c, own)) = a.comp(id).and_then(|c| Some((c, a.def(c.own())?))) else {
            continue;
        };
        let part = a.part_of(own.id);
        let stands = a.def(part).is_some_and(|d| same_places(d, own));
        let (def, apart) = match stands && part != own.id {
            true => (part, Some(own.id)),
            false => (own.id, None),
        };
        if (c.def, c.apart) != (def, apart) {
            set_apart(m, id, apart);
            recast(m, bindings, id, def);
            any = true;
        }
    }
    any
}

fn set_apart(m: &mut Model, comp: u64, def: Option<u64>) {
    let a = Arc::make_mut(&mut m.assembly);
    if let Some(c) = a.comps.iter_mut().find(|c| c.id == comp) {
        c.apart = def;
    }
}

/// Definition `def` follows none any more: what it has of its own stays, and what it had of a
/// part it was like but for that is its own too.
pub(crate) fn untie(m: &mut Model, def: u64) {
    let a = Arc::make_mut(&mut m.assembly);
    let Some(d) = a.defs.iter_mut().find(|d| d.id == def) else {
        return;
    };
    if d.like.take().is_none() {
        return;
    }
    for p in &mut d.pieces {
        own_shape(&mut p.body);
    }
    let comps: HashSet<u64> = (a.comps.iter())
        .filter(|c| c.def == def)
        .map(|c| c.id)
        .collect();
    for b in m.iter_mut() {
        if b.member.is_some_and(|p| comps.contains(&p.comp)) {
            own_shape(b);
        }
    }
}

/// The body with the history of the one it was made of as its own.
pub(crate) fn own_shape(b: &mut Body) {
    let whole = whole_geometry(b);
    if let Some(g) = itself(&whole) {
        put_whole(b, g);
    }
}

/// Piece `p` of definition `d` as a project file has it: without what it has of the body it
/// follows, which is in the file too. None where it is written as it is.
pub(crate) fn spared(a: &Assembly, d: &Def, p: &Piece) -> Option<Body> {
    let of = a.def(d.like.as_ref()?.of)?.piece(p.slot)?;
    let whole = whole_geometry(&p.body);
    if seen_part(&whole)? != Some(of.body.rev) {
        return None;
    }
    let mut b = p.body.clone();
    put_whole(&mut b, without_part(&whole)?);
    Some(b)
}

impl Like {
    /// With other numbers for the definitions; none where one of them has none.
    pub(crate) fn renumbered(self, new: &HashMap<u64, u64>) -> Option<Like> {
        let stand = |(slot, s): (u32, Stand)| {
            let (of, def) = (*new.get(&s.of)?, *new.get(&s.def)?);
            Some((slot, Stand { of, def, ..s }))
        };
        Some(Like {
            of: *new.get(&self.of)?,
            mirrored: self.mirrored,
            parts: self.parts.into_iter().map(stand).collect::<Option<_>>()?,
        })
    }
}

/// The definitions of a file have what they were written without (see [`spared`]), or `all`
/// have the bodies they follow as these are now.
pub(crate) fn refill(defs: &mut [Def], all: bool) {
    let mut left: Vec<usize> = (0..defs.len())
        .filter(|&i| defs[i].like.is_some())
        .collect();
    while let Some(n) = left.iter().position(|&i| {
        let of = defs[i].like.as_ref().map(|l| l.of);
        left.iter().all(|&k| Some(defs[k].id) != of)
    }) {
        let i = left.remove(n);
        let of = defs[i].like.as_ref().map(|l| l.of);
        let Some(of) = defs.iter().find(|d| Some(d.id) == of).cloned() else {
            continue;
        };
        for p in &mut defs[i].pieces {
            let whole = whole_geometry(&p.body);
            if !(all || lacks_part(&whole)) {
                continue;
            }
            if let Some(g) = of.piece(p.slot).and_then(|o| anew(&whole, &o.body)) {
                put_whole(&mut p.body, g);
            }
        }
    }
}

/// Brings the definitions that follow others up to date, and their components; returns
/// whether that changed any.
pub(crate) fn follow(m: &mut Model, bindings: &mut Vec<Binding>, next_id: &mut u64) -> bool {
    let mut any = false;
    let mut done: HashSet<u64> = HashSet::new();
    loop {
        let a = &m.assembly;
        let waits = |id: u64| {
            let like = a.def(id).is_some_and(|d| d.like.is_some());
            like && !done.contains(&id)
        };
        // (one that follows another of these after it)
        let next = a.defs.iter().find(|d| {
            let of = d.like.as_ref().map(|l| l.of);
            of.is_some_and(|of| waits(d.id) && !waits(of))
        });
        let Some(id) = next.map(|d| d.id) else {
            return any;
        };
        done.insert(id);
        any |= follow_one(m, bindings, next_id, id);
    }
}

fn follow_one(m: &mut Model, bindings: &mut Vec<Binding>, next_id: &mut u64, id: u64) -> bool {
    let a = m.assembly.clone();
    let Some((was, like)) = a.def(id).and_then(|d| Some((d, d.like.clone()?))) else {
        return false;
    };
    // (the image of a flexible component would be of other mates)
    let of = a.def(like.of);
    let bent = |d: &Def| like.mirrored && d.parts.iter().any(|p| p.loose.is_some());
    let Some(of) = of.filter(|d| !bent(d)) else {
        untie(m, id);
        return true;
    };
    let mut new = was.clone();
    let (mut shaped, mut grown, mut moved) = (false, false, false);
    let mut gone: HashSet<u32> = HashSet::new();
    let x = middle();
    let image = |at: &Xform| match like.mirrored {
        true => between(&x, at, &x).unwrap_or(*at),
        false => *at,
    };
    new.pieces.retain(|p| {
        let stays = of.piece(p.slot).is_some();
        if !stays {
            gone.insert(p.slot);
        }
        stays
    });
    for p in &of.pieces {
        let at = image(&placed(&p.body));
        let Some(q) = new.pieces.iter_mut().find(|q| q.slot == p.slot) else {
            let rev = fresh(m, next_id);
            new.pieces
                .push(like_piece(p, like.mirrored, rev, &at, &image));
            grown = true;
            continue;
        };
        let whole = whole_geometry(&q.body);
        if seen_part(&whole).is_some_and(|seen| seen != Some(p.body.rev)) {
            if let Some(g) = anew(&whole, &p.body) {
                put_whole(&mut q.body, g);
                q.body.rev = fresh(m, next_id);
                shaped = true;
            }
        }
        // (its material is that of the part, and so is whether it is used up in it)
        let xf = image(&p.body.xf);
        if (q.body.density, q.body.used) != (p.body.density, p.body.used) || !near(&q.body.xf, &xf)
        {
            (q.body.density, q.body.used) = (p.body.density, p.body.used);
            (q.body.visible, q.body.xf) = (p.body.visible, xf);
            shaped = true;
        }
        if !near(&placed(&q.body), &at) {
            place(&mut q.body, &at);
            moved = true;
        }
    }
    let mut stands: BTreeMap<u32, Stand> = BTreeMap::new();
    let mut parts: Vec<Place> = Vec::new();
    for p in &of.parts {
        let known = like.parts.get(&p.slot).filter(|s| s.of == p.def);
        let known = known.filter(|s| a.def(s.def).is_some()).copied();
        let stand = match (known, like.mirrored) {
            (Some(s), _) => s,
            (None, false) => Stand {
                of: p.def,
                def: p.def,
                across: None,
            },
            (None, true) => Stand {
                of: p.def,
                def: image_of(m, next_id, p.def, &|_| None),
                across: None,
            },
        };
        if stand.def != p.def || stand.across.is_some() {
            stands.insert(p.slot, stand);
        }
        let at = match like.mirrored {
            true => between(&stand.across.unwrap_or(x), &p.at, &x).unwrap_or(p.at),
            false => p.at,
        };
        let of_it = m.assembly.def(stand.def);
        let loose = (p.loose.as_ref().zip(of_it)).map(|(l, d)| fitted(&m.assembly, d, l));
        let old = was.part(p.slot).filter(|q| q.def == stand.def);
        if let Some(q) = old {
            let same = near(&q.at, &at) && alike_poses(q.loose.as_ref(), loose.as_ref());
            moved |= !same;
            parts.push(match same {
                true => q.clone(),
                false => Place {
                    at,
                    loose,
                    ..q.clone()
                },
            });
            continue;
        }
        if was.part(p.slot).is_some() {
            gone.insert(p.slot);
        }
        grown = true;
        let name = match stand.def == p.def {
            true => p.name.clone(),
            false => m.assembly.next_name(stand.def),
        };
        parts.push(Place {
            slot: p.slot,
            def: stand.def,
            name,
            at,
            loose,
        });
    }
    let dropped = was.parts.iter().map(|p| p.slot);
    gone.extend(dropped.filter(|s| of.part(*s).is_none()));
    new.parts = parts;
    // (but for those to what one of its parts has no more)
    let joints = match like.mirrored {
        true => Vec::new(),
        false => standing(&m.assembly, &new, &of.joints).unwrap_or_else(|| of.joints.clone()),
    };
    let wired = new.joints != joints;
    if wired {
        new.joints = joints;
    }
    let told = stands != like.parts;
    if !(shaped || grown || moved || wired || told || !gone.is_empty()) {
        return false;
    }
    new.like = Some(Like {
        parts: stands,
        ..like
    });
    let asm = Arc::make_mut(&mut m.assembly);
    if let Some(d) = asm.defs.iter_mut().find(|d| d.id == id) {
        *d = new;
    }
    let comps: Vec<u64> = (asm.comps.iter())
        .filter(|c| c.def == id)
        .map(|c| c.id)
        .collect();
    if !gone.is_empty() {
        // (mates to what is no more there, in what is around it)
        crate::assembly::prune(Arc::make_mut(&mut m.assembly));
        let asm = m.assembly.clone();
        let lost =
            |c: &&Comp| c.parent.is_some_and(|p| comps.contains(&p)) && gone.contains(&c.slot);
        let lost = asm.comps.iter().filter(lost);
        let lost: HashSet<u64> = lost.flat_map(|c| asm.under(c.id)).collect();
        m.retain(|b| {
            !b.member.is_some_and(|p| {
                lost.contains(&p.comp) || comps.contains(&p.comp) && gone.contains(&p.slot)
            })
        });
        let asm = Arc::make_mut(&mut m.assembly);
        asm.comps.retain(|c| !lost.contains(&c.id));
    }
    for c in comps {
        if grown {
            realise(m, bindings, next_id, c);
        }
        if shaped {
            reshape(m, bindings, c);
        }
        if grown || !gone.is_empty() {
            // (what is around it was mated to what is there anew as well)
            for c in m.assembly.way_out(c) {
                wire(m, c);
            }
        } else if wired {
            wire(m, c);
        }
    }
    true
}

/// Body `p` of a part as it is in one that follows it.
fn like_piece(
    p: &Piece,
    mirrored: bool,
    rev: u64,
    at: &Xform,
    image: &dyn Fn(&Xform) -> Xform,
) -> Piece {
    let mut body = Body {
        geom: like_part(&p.body, mirrored),
        tail: Default::default(),
        xf: image(&p.body.xf),
        rev,
        ..p.body.clone()
    };
    if mirrored {
        // (what is written about the part itself is not true of its image)
        body.callouts = Default::default();
        body.card.number.clear();
    }
    place(&mut body, at);
    Piece {
        slot: p.slot,
        body,
        bindings: Vec::new(),
    }
}

/// What `d` is the mirror image of, if it has nothing of its own: the image of that is the
/// other again.
fn imaged(a: &Assembly, d: &Def) -> Option<u64> {
    let like = d.like.as_ref().filter(|l| l.mirrored)?;
    let plain = |p: &Piece| {
        let whole = whole_geometry(&p.body);
        matches!(whole, crate::model::Geometry::Linked { .. })
    };
    let image = |s: &Stand| {
        let of = a.def(s.def).and_then(|d| imaged(a, d));
        s.across.is_some() || of == Some(s.of)
    };
    let all = d.pieces.iter().all(plain) && like.parts.values().all(image);
    (all && a.def(like.of).is_some()).then_some(like.of)
}

/// The definition of the mirror image of `def`, made if there is none; `same` tells of a part
/// the plane across which it is its own image.
fn image_of(
    m: &mut Model,
    next_id: &mut u64,
    def: u64,
    same: &dyn Fn(u64) -> Option<Plane>,
) -> u64 {
    let a = m.assembly.clone();
    let Some(d) = a.def(def) else {
        return def;
    };
    if let Some(there) = imaged(&a, d) {
        return there;
    }
    let image = |d: &&Def| {
        let like = d.like.as_ref();
        like.is_some_and(|l| l.mirrored && l.of == def)
    };
    if let Some(there) = a.defs.iter().find(image) {
        return there.id;
    }
    let mut parts = BTreeMap::new();
    for p in &d.parts {
        let across = same(p.def);
        let to = match across {
            Some(_) => p.def,
            None => image_of(m, next_id, p.def, same),
        };
        let stand = Stand {
            of: p.def,
            def: to,
            across,
        };
        parts.insert(p.slot, stand);
    }
    let id = *next_id;
    *next_id += 1;
    let name = m.assembly.free_name(&crate::i18n::tf!("{} mirror", d.name));
    let mut card = d.card.clone();
    card.number.clear();
    Arc::make_mut(&mut m.assembly).defs.push(Def {
        id,
        name,
        card,
        like: Some(Like {
            of: def,
            mirrored: true,
            parts,
        }),
        ..Def::default()
    });
    id
}

/// The mirror image of component `comp` across `plane` (of the world) as another component, in
/// the open one: one of the same part where `same` tells the plane across which that is its own
/// image, else one of a part that is its image and follows it. Its number.
pub fn mirror(
    m: &mut Model,
    bindings: &mut Vec<Binding>,
    next_id: &mut u64,
    comp: u64,
    plane: &Plane,
    same: &dyn Fn(u64) -> Option<Plane>,
) -> Result<u64, &'static str> {
    settle(m, bindings, next_id);
    let a = m.assembly.clone();
    let Some(c) = a.comp(comp) else {
        return Err("The component is gone");
    };
    if mirror_of(plane).is_none() {
        return Err("The mirror plane has no direction");
    }
    let bent = |id: &u64| {
        let parts = a.def(*id).into_iter().flat_map(|d| &d.parts);
        parts.into_iter().any(|p| p.loose.is_some())
    };
    let inside = a.defs.iter().map(|d| d.id);
    let mut inside = inside.filter(|d| a.contains(c.def, *d));
    if c.loose || inside.any(|d| bent(&d)) {
        return Err("A flexible component has no mirror image: make it rigid first");
    }
    let (def, across) = match same(c.def) {
        Some(own) => (c.def, own),
        None => (image_of(m, next_id, c.def, same), middle()),
    };
    follow(m, bindings, next_id);
    let Some(at) = between(&across, &c.at, plane) else {
        return Err("The mirror plane has no direction");
    };
    crate::assembly::insert(m, bindings, next_id, def, at)
}

/// Component `comp` (and each closed one it is in) gets a part of its own that follows the one
/// it was of: what is changed in its shapes from then on is so here only. Nothing is done where
/// it is the only one of its part, which then is the one to change.
pub fn part_ways(
    m: &mut Model,
    bindings: &mut Vec<Binding>,
    next_id: &mut u64,
    comp: u64,
) -> Result<(), &'static str> {
    settle(m, bindings, next_id);
    let chain = m.assembly.chain();
    if m.assembly.comp(comp).is_none() {
        return Err("The component is gone");
    }
    if chain.contains(&comp) {
        return Err("The component is open: what is changed in it is so in all of them");
    }
    let way = m.assembly.way_out(comp);
    for id in way.into_iter().rev().filter(|c| !chain.contains(c)) {
        let a = m.assembly.clone();
        let Some(d) = a.def_of(id) else {
            continue;
        };
        if a.count(d.id) < 2 && !a.followed(d.id) {
            continue;
        }
        let new = *next_id;
        *next_id += 1;
        let mut pieces = Vec::new();
        for p in &d.pieces {
            let rev = fresh(m, next_id);
            pieces.push(like_piece(p, false, rev, &placed(&p.body), &|x| *x));
        }
        let name = a.free_name(&a.def(a.part_of(d.id)).unwrap_or(d).name);
        let own = Def {
            id: new,
            name,
            pieces,
            like: Some(Like {
                of: d.id,
                mirrored: false,
                parts: BTreeMap::new(),
            }),
            file: None,
            within: None,
            ..d.clone()
        };
        Arc::make_mut(&mut m.assembly).defs.push(own);
        for k in stand_in(m, id, new) {
            become_of(m, bindings, k, new);
        }
    }
    settle(m, bindings, next_id);
    Ok(())
}

/// The component `comp`, and those in its place in every other component around it, are to be
/// of definition `new`: their numbers. The definition around them has it there, and tells so
/// where it follows another.
pub(crate) fn stand_in(m: &mut Model, comp: u64, new: u64) -> Vec<u64> {
    let a = Arc::make_mut(&mut m.assembly);
    let Some(c) = a.comp(comp).cloned() else {
        return Vec::new();
    };
    let around = c.parent.and_then(|p| Some(a.comp(p)?.def));
    let Some(around) = around else {
        return vec![comp];
    };
    let of = a.def(around).and_then(|d| d.like.as_ref()).map(|l| l.of);
    let of = of.and_then(|d| Some(a.def(d)?.part(c.slot)?.def));
    if let Some(d) = a.defs.iter_mut().find(|d| d.id == around) {
        if let Some(p) = d.parts.iter_mut().find(|p| p.slot == c.slot) {
            p.def = new;
        }
        if let (Some(l), Some(of)) = (&mut d.like, of) {
            let across = l.parts.get(&c.slot).and_then(|s| s.across);
            let stand = Stand {
                of,
                def: new,
                across,
            };
            l.parts.insert(c.slot, stand);
        }
    }
    let def: HashMap<u64, u64> = a.comps.iter().map(|k| (k.id, k.def)).collect();
    let there = |k: &&Comp| {
        let p = k.parent.and_then(|p| def.get(&p));
        k.slot == c.slot && p == Some(&around)
    };
    a.comps.iter().filter(there).map(|k| k.id).collect()
}

/// Component `comp` is one of the part it follows again, without what was changed here.
pub fn rejoin(
    m: &mut Model,
    bindings: &mut Vec<Binding>,
    next_id: &mut u64,
    comp: u64,
) -> Result<(), &'static str> {
    settle(m, bindings, next_id);
    let a = m.assembly.clone();
    let Some(d) = a.def_of(comp) else {
        return Err("The component is gone");
    };
    let Some(like) = d.like.as_ref().filter(|l| !l.mirrored) else {
        return Err("It has no steps of its own here");
    };
    for k in stand_in(m, comp, like.of) {
        become_of(m, bindings, k, like.of);
    }
    settle(m, bindings, next_id);
    Ok(())
}

/// The values of parts that no component is of now (all of them have steps of their own) go by
/// the parameters too.
pub(crate) fn drive(m: &mut Model, vars: &HashMap<String, f64>, next_id: &mut u64) -> bool {
    let a = m.assembly.clone();
    let idle = |d: &&Def| a.count(d.id) == 0;
    let mut any = false;
    for d in a.defs.iter().filter(idle) {
        // (numbered by their places, as their followers among them know them)
        let mut all: Vec<Body> = d.pieces.iter().map(|p| p.body.clone()).collect();
        let bound: Vec<Binding> = (d.pieces.iter())
            .flat_map(|p| {
                let to = |b: &Binding| Binding {
                    body: p.slot as u64,
                    ..b.clone()
                };
                p.bindings.iter().map(to)
            })
            .collect();
        let rev = fresh(m, next_id);
        if !crate::params::drive(&mut all, &bound, vars, rev).0 {
            continue;
        }
        crate::derived::relink(&mut all, |_| fresh(m, next_id));
        any = true;
        let asm = Arc::make_mut(&mut m.assembly);
        if let Some(d) = asm.defs.iter_mut().find(|x| x.id == d.id) {
            for (p, b) in d.pieces.iter_mut().zip(all) {
                p.body = b;
            }
        }
    }
    any
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::assembly::tests::{at, block, body, turned, Shop};
    use crate::assembly::{insert, open, separate};
    use crate::model::{Geometry, Operand};

    /// Every definition that follows another is as that one has it, and is not in itself.
    pub(crate) fn check(a: &Assembly) {
        for d in &a.defs {
            let Some(l) = &d.like else {
                let made = |p: &Piece| match &p.body.geom {
                    Geometry::Linked { make, .. } => {
                        *make == crate::derived::Make::Part { mirrored: false }
                    }
                    _ => false,
                };
                assert!(!d.pieces.iter().any(made), "{} is made of none", d.name);
                continue;
            };
            let of = a.def(l.of).expect("what it follows");
            assert!(same_places(d, of), "{} and {}", d.name, of.name);
            assert!(!d.parts.iter().any(|p| a.contains(p.def, d.id)));
            let x = middle();
            let image = |at: &Xform| match l.mirrored {
                true => between(&x, at, &x).unwrap(),
                false => *at,
            };
            for p in &of.pieces {
                let q = d.piece(p.slot).unwrap();
                let seen = seen_part(&whole_geometry(&q.body));
                assert!(seen.is_none_or(|s| s == Some(p.body.rev)), "{}", d.name);
                assert!(near(&placed(&q.body), &image(&placed(&p.body))));
            }
            for p in &of.parts {
                let q = d.part(p.slot).unwrap();
                let stand = l.parts.get(&p.slot);
                assert_eq!(stand.map_or(p.def, |s| s.def), q.def);
                assert!(stand.is_none_or(|s| s.of == p.def));
            }
            let joints = crate::assembly::standing(a, d, &of.joints);
            let joints = joints.unwrap_or_else(|| of.joints.clone());
            assert!(l.mirrored || d.joints == joints, "mates of {}", d.name);
        }
        for c in &a.comps {
            let open = a.chain().contains(&c.id);
            assert!(open || c.apart.is_none());
            let like = a.def(c.def).and_then(|d| d.like.as_ref());
            assert!(!open || like.is_none_or(|l| l.mirrored), "{}", c.name);
        }
    }

    /// A block with a bite out of a corner: it is no image of itself.
    fn bitten(x: f64) -> Geometry {
        let at = |geom, x, y, z| {
            let xf = Xform::translation(Vec3::new(x, y, z));
            Arc::new(Operand { geom, xf })
        };
        Geometry::Boolean {
            a: at(block(x, 6.0, 4.0), 0.0, 0.0, 0.0),
            b: at(block(3.0, 2.0, 1.0), x - 3.0, 4.0, 3.0),
            op: nurbix_mesh::csg::BoolOp::Subtract,
        }
    }

    fn reshaped(s: &mut Shop, id: u64, geom: Geometry) {
        s.shape(id, geom);
        s.settle();
    }

    /// The corners of body `id` in the world.
    fn corners(s: &Shop, id: u64) -> Vec<Vec3> {
        let b = s.m.iter().find(|b| b.id == id).unwrap();
        let built = crate::model::build(&b.geom);
        let xf = b.world_xform();
        built.mesh.vertices.iter().map(|p| xf.point(*p)).collect()
    }

    /// Whether the corners of `b` are those of `a` seen in the mirror.
    fn twins(s: &Shop, a: u64, b: u64, plane: &Plane) -> bool {
        let mirror = mirror_of(plane).unwrap();
        let (a, b) = (corners(s, a), corners(s, b));
        let near = |p: Vec3, all: &[Vec3]| all.iter().any(|q| (*q - p).length() < 1e-9);
        !a.is_empty()
            && a.iter().all(|p| near(mirror.point(*p), &b))
            && b.iter().all(|p| near(mirror.point(*p), &a))
    }

    fn inside(s: &Shop, comp: u64, slot: u32) -> u64 {
        let of = |b: &&Body| b.member.is_some_and(|p| (p.comp, p.slot) == (comp, slot));
        s.m.iter().find(of).unwrap().id
    }

    fn image(s: &mut Shop, comp: u64, plane: &Plane) -> u64 {
        let (m, b, n) = (&mut s.m, &mut s.bindings, &mut s.next);
        let c = mirror(m, b, n, comp, plane, &|_| None).unwrap();
        s.settle();
        c
    }

    fn here_only(s: &mut Shop, comp: u64) {
        part_ways(&mut s.m, &mut s.bindings, &mut s.next, comp).unwrap();
        s.settle();
    }

    fn opened(s: &mut Shop, comp: Option<u64>) {
        open(&mut s.m, &mut s.bindings, &mut s.next, comp);
        s.settle();
    }

    const PLANE: Plane = ([7.0, 1.0, 0.0], [0.6, 0.8, 0.0]);

    #[test]
    fn a_mirror_image_follows_its_part() {
        let mut s = Shop::new(vec![
            body(1, bitten(9.0), [20.0, 3.0, 1.0]),
            body(2, block(2.0, 3.0, 5.0), [24.0, 3.0, 5.0]),
        ]);
        s.body(1).rot = [10.0, 20.0, 30.0];
        let inner = s.make(&[2], &[], "Peg");
        let one = s.make(&[1], &[inner], "Arm");
        let two = image(&mut s, one, &PLANE);
        let a = s.m.assembly.clone();
        assert_eq!((a.comps.len(), a.defs.len()), (4, 4));
        let peg = |s: &Shop, c: u64| {
            let kid = s.m.assembly.comps.iter().find(|k| k.parent == Some(c));
            inside(s, kid.unwrap().id, 1)
        };
        let slot = s.body(1).member.unwrap().slot;
        let both = |s: &Shop| {
            twins(s, 1, inside(s, two, slot), &PLANE) && twins(s, 2, peg(s, two), &PLANE)
        };
        assert!(both(&s));
        // its shape, and what is in it and where
        reshaped(&mut s, 1, bitten(14.0));
        assert!(both(&s));
        opened(&mut s, Some(one));
        s.body(1).pos[2] += 4.0;
        s.body(1).rot[0] = 70.0;
        s.settle();
        s.m.push(body(50, bitten(5.0), [1.0, 2.0, 3.0]));
        s.m.last_mut().unwrap().member = Some(crate::assembly::Member::new(one));
        s.settle();
        opened(&mut s, None);
        assert!(both(&s));
        let slot_50 = s.body(50).member.unwrap().slot;
        assert!(twins(&s, 50, inside(&s, two, slot_50), &PLANE));
        opened(&mut s, Some(one));
        s.m.retain(|b| b.id != 50);
        s.settle();
        opened(&mut s, None);
        assert_eq!(s.m.len(), 4);
        // it is not opened, and its own image is the part again
        opened(&mut s, Some(two));
        assert_eq!(s.m.assembly.open, None);
        let other = ([0.0; 3], [0.0, 0.0, 1.0]);
        let three = image(&mut s, two, &other);
        assert_eq!(
            s.m.assembly.comp(three).unwrap().def,
            a.comp(one).unwrap().def
        );
        assert!(twins(
            &s,
            inside(&s, two, slot),
            inside(&s, three, slot),
            &other
        ));
        // by itself it stays as it is
        separate(&mut s.m, &mut s.bindings, &mut s.next, two);
        s.settle();
        let was = corners(&s, inside(&s, two, slot));
        reshaped(&mut s, 1, bitten(10.0));
        assert_eq!(corners(&s, inside(&s, two, slot)).len(), was.len());
        assert!(!both(&s) && corners(&s, inside(&s, two, slot)) == was);
    }

    #[test]
    fn what_is_its_own_image_is_used_again() {
        let mut s = Shop::new(vec![body(1, bitten(9.0), [20.0, 3.0, 1.0])]);
        s.body(1).rot = [0.0, 50.0, 30.0];
        let wedge = s.make(&[1], &[], "Wedge");
        // (a block: across a plane askew to its frame through its middle)
        s.m.push(body(2, block(4.0, 4.0, 9.0), [3.0, 8.0, 0.0]));
        let post = s.make(&[2], &[], "Post");
        let pair = s.make(&[], &[wedge, post], "Pair");
        let (def, of_wedge) = {
            let a = &s.m.assembly;
            (a.comp(post).unwrap().def, a.comp(wedge).unwrap().def)
        };
        let same = |d: u64| (d == def).then_some(([2.0, 2.0, 0.0], [1.0, 1.0, 0.0]));
        let (m, b, n) = (&mut s.m, &mut s.bindings, &mut s.next);
        let two = mirror(m, b, n, pair, &PLANE, &same).unwrap();
        s.settle();
        let a = s.m.assembly.clone();
        let kids: Vec<_> = (a.comps.iter()).filter(|k| k.parent == Some(two)).collect();
        assert_eq!((kids.len(), a.count(def), a.count(of_wedge)), (2, 2, 1));
        for k in kids {
            let own = if k.def == def { 2 } else { 1 };
            assert!(twins(&s, own, inside(&s, k.id, 1), &PLANE), "{}", k.name);
        }
        // moved in the one it is moved in the other
        opened(&mut s, Some(pair));
        let c = s.m.assembly.comp(post).unwrap().id;
        crate::assembly::shift(&mut s.m, c, &turned(25.0, 6.0));
        s.settle();
        opened(&mut s, None);
        let kid = (s.m.assembly.comps.iter()).find(|k| k.parent == Some(two) && k.def == def);
        let kid = kid.unwrap().id;
        assert!(twins(&s, 2, inside(&s, kid, 1), &PLANE));
    }

    /// Cuts a small block out of body `id` where it lies.
    fn cut(s: &mut Shop, id: u64, x: f64) {
        let b = s.m.iter().find(|b| b.id == id).unwrap().clone();
        let whole = whole_geometry(&b);
        let a = Arc::new(Operand {
            geom: whole,
            xf: Xform::IDENTITY,
        });
        let tool = Arc::new(Operand {
            geom: block(1.0, 1.0, 50.0),
            xf: Xform::translation(Vec3::new(x, 1.0, -10.0)),
        });
        let geom = Geometry::Boolean {
            a,
            b: tool,
            op: nurbix_mesh::csg::BoolOp::Subtract,
        };
        reshaped(s, id, geom);
    }

    fn volume(s: &Shop, id: u64) -> f64 {
        (s.solid(id).1 * 1e6).round() / 1e6
    }

    #[test]
    fn what_is_cut_here_only_is_cut_in_one_and_follows_the_part() {
        let mut s = Shop::new(vec![body(1, block(10.0, 4.0, 2.0), [0.0; 3])]);
        let one = s.make(&[1], &[], "Plate");
        // (the only one of its part is the one to change)
        here_only(&mut s, one);
        assert!(s.m.assembly.defs.iter().all(|d| d.like.is_none()));
        let two = s.insert(one, at(0.0, 0.0, 2.0));
        let (a, b) = (1, inside(&s, two, 1));
        here_only(&mut s, two);
        cut(&mut s, b, 2.0);
        assert_eq!((volume(&s, a), volume(&s, b)), (80.0, 78.0));
        let def = |s: &mut Shop, id: u64| s.body(id).member.unwrap().def;
        let (own, part) = (def(&mut s, b), def(&mut s, a));
        assert!(own != part && s.m.assembly.part_of(own) == part);
        // the part changed: both
        reshaped(&mut s, a, block(20.0, 4.0, 2.0));
        assert_eq!((volume(&s, a), volume(&s, b)), (160.0, 158.0));
        // the other cut elsewhere: no component is of the part itself any more
        here_only(&mut s, one);
        cut(&mut s, a, 5.0);
        cut(&mut s, a, 7.0);
        assert_eq!((volume(&s, a), volume(&s, b)), (156.0, 158.0));
        // opened it stands as the part, which is changed there for both
        opened(&mut s, Some(one));
        assert_eq!(volume(&s, a), 160.0);
        reshaped(&mut s, a, block(30.0, 4.0, 2.0));
        assert_eq!((volume(&s, a), volume(&s, b)), (240.0, 238.0));
        let text = crate::doc::save_project(&s.m, &Default::default());
        opened(&mut s, None);
        assert_eq!((volume(&s, a), volume(&s, b)), (236.0, 238.0));
        // saved while it was open it is read again closed
        for text in [text, crate::doc::save_project(&s.m, &Default::default())] {
            let (again, _) = crate::doc::load_project(&text, 1).unwrap();
            let mut back = Shop::new(Vec::new());
            (back.m, back.next) = (again, 10_000);
            back.settle();
            assert_eq!((volume(&back, a), volume(&back, b)), (236.0, 238.0));
            assert_eq!(back.m.assembly.defs.len(), 3);
        }
        // the cuts taken back in one, the other by itself
        rejoin(&mut s.m, &mut s.bindings, &mut s.next, one).unwrap();
        s.settle();
        assert_eq!((volume(&s, a), volume(&s, b)), (240.0, 238.0));
        separate(&mut s.m, &mut s.bindings, &mut s.next, two);
        s.settle();
        reshaped(&mut s, a, block(10.0, 4.0, 2.0));
        assert_eq!((volume(&s, a), volume(&s, b)), (80.0, 238.0));
        // (with the history of the part as its own)
        let own = crate::model::history(&s.body(b).geom).len();
        assert_eq!(own, 2);
    }

    #[test]
    fn cut_deep_within_another_it_is_so_in_that_one_only() {
        let mut s = Shop::new(vec![
            body(1, block(10.0, 4.0, 2.0), [0.0; 3]),
            body(2, block(3.0, 3.0, 3.0), [0.0, 9.0, 0.0]),
        ]);
        let plate = s.make(&[1], &[], "Plate");
        let frame = s.make(&[2], &[plate], "Frame");
        let other = s.insert(frame, at(0.0, 0.0, 20.0));
        let third = s.insert(frame, at(0.0, 0.0, 40.0));
        let plate_of = |s: &Shop, c: u64| {
            let kid = (s.m.assembly.comps.iter()).find(|k| k.parent == Some(c));
            kid.unwrap().id
        };
        let all = |s: &Shop| [frame, other, third].map(|c| volume(s, inside(s, plate_of(s, c), 1)));
        let kid = plate_of(&s, other);
        here_only(&mut s, kid);
        let b = inside(&s, kid, 1);
        cut(&mut s, b, 2.0);
        assert_eq!(all(&s), [80.0, 78.0, 80.0]);
        reshaped(&mut s, 1, block(20.0, 4.0, 2.0));
        assert_eq!(all(&s), [160.0, 158.0, 160.0]);
        // its image has the cut
        let four = image(&mut s, other, &PLANE);
        let b4 = inside(&s, plate_of(&s, four), 1);
        assert!((volume(&s, b4) - 158.0).abs() < 1e-9);
        assert!(twins(&s, b, b4, &PLANE));
        // the frame around it opened shows the part, and the cut is back after that
        opened(&mut s, Some(other));
        assert_eq!(all(&s), [160.0, 160.0, 160.0]);
        opened(&mut s, None);
        assert_eq!(all(&s), [160.0, 158.0, 160.0]);
        // a part taken out of the frame is out of all
        opened(&mut s, Some(frame));
        s.m.retain(|b| b.id != 1);
        s.settle();
        opened(&mut s, None);
        assert_eq!(s.m.len(), 4);
    }

    #[test]
    fn values_of_a_part_no_component_is_of_go_by_the_parameters() {
        let mut s = Shop::new(vec![body(1, block(10.0, 4.0, 2.0), [0.0; 3])]);
        s.bindings.push(Binding {
            body: 1,
            at: vec![0],
            field: "Length X".into(),
            expr: "wide".into(),
        });
        let one = s.make(&[1], &[], "Plate");
        let two = s.insert(one, at(0.0, 0.0, 2.0));
        let b = inside(&s, two, 1);
        here_only(&mut s, one);
        here_only(&mut s, two);
        cut(&mut s, 1, 2.0);
        assert!(s.bindings.is_empty());
        let vars = HashMap::from([("wide".to_string(), 20.0)]);
        assert!(drive(&mut s.m, &vars, &mut s.next));
        s.settle();
        assert_eq!((volume(&s, 1), volume(&s, b)), (158.0, 160.0));
        assert!(!drive(&mut s.m, &vars, &mut s.next));
        // opened, its values are those of the part, by the same parameters
        opened(&mut s, Some(one));
        assert_eq!((s.bindings.len(), s.bindings[0].body), (1, 1));
        opened(&mut s, None);
        assert!(s.bindings.is_empty());
        let _ = insert(&mut s.m, &mut s.bindings, &mut s.next, 0, turned(0.0, 0.0));
    }

    #[test]
    fn one_with_a_hole_of_its_own_is_counted_with_its_part() {
        use crate::model::{bom_groups, bom_tree, BomLine};
        let mut s = Shop::new(vec![body(1, block(10.0, 4.0, 2.0), [0.0; 3])]);
        let one = s.make(&[1], &[], "Plate");
        for k in 1..3 {
            s.insert(one, at(0.0, 0.0, 5.0 * k as f64));
        }
        here_only(&mut s, one);
        cut(&mut s, 1, 2.0);
        let same = |_: u64| None;
        let (b, ids) = (&mut s.bindings, &mut s.next);
        mirror(&mut s.m, b, ids, one, &PLANE, &same).unwrap();
        s.settle();
        // (three plates, and the image of the one with the hole)
        let mass = |b: &Body| Some(s.solid(b.id).1);
        let told = |l: &BomLine| (l.qty, l.unit_mass.unwrap().round());
        let (lines, of) = bom_groups(&s.m, mass);
        let all: Vec<_> = lines.iter().map(told).collect();
        assert_eq!(all, [(3, 80.0), (1, 78.0)]);
        assert!(of.iter().all(Option::is_some));
        let tree = bom_tree(&s.m, mass);
        let all: Vec<_> = tree.iter().map(|(d, l)| (*d, told(l))).collect();
        assert_eq!(all, [(0, (3, 80.0)), (0, (1, 78.0))]);
    }
}
