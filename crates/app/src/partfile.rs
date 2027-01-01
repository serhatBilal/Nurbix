//! Parts in files of their own: a definition whose content is a project file.
//!
//! The assembly keeps a copy of what was in the file, so it opens without it; when the file
//! has changed since, its content is taken over again. The bodies and components of the file
//! keep their places in the definition by their numbers in the file, so what is mated to them
//! stays so. A definition changed in the assembly is of its file no longer (`settle` sees to
//! that).

use crate::assembly::{
    bend_now, canonical, dissolve, expanded, joints, place, placed, put_whole, realise, settle,
    spread, stance, wire, Comp, Def, Index, Member, Model, Piece, Place, Poses, NEW,
};
use crate::doc::{Binding, Settings};
use crate::model::Body;
use nurbix_brep::Xform;
use std::collections::{HashMap, HashSet};
use std::path::{Component, Path, PathBuf};
use std::sync::Arc;

/// The file a definition is of, and what was in it when it was read (a number for its text).
#[derive(Clone, Debug, PartialEq)]
pub struct Link {
    pub path: PathBuf,
    pub mark: u64,
    /// The member of the family in the file (none: the project as it is saved).
    pub member: Option<String>,
}

impl Link {
    /// Whether both are the same part, whatever was in the file.
    pub fn alike(&self, o: &Link) -> bool {
        self.path == o.path && self.member == o.member
    }
}

/// A number for the text of a file (FNV-1a).
pub fn mark(text: &str) -> u64 {
    text.bytes().fold(0xcbf2_9ce4_8422_2325, |h, b| {
        (h ^ b as u64).wrapping_mul(0x0100_0000_01b3)
    })
}

/// What a file has in it, as a definition and those of the components in it (with their
/// numbers in the file).
pub struct Read {
    pub def: Def,
    pub subs: Vec<Def>,
    /// The file it is of (none: what was copied from a project).
    pub link: Option<Link>,
}

/// The members of the family in the project at `path` (none: it is no family).
pub fn members(path: &Path) -> Result<Vec<String>, String> {
    let text = std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let (_, s) = crate::doc::load_project(&text, 1)?;
    Ok(s.configurations.into_iter().map(|c| c.name).collect())
}

/// The project at `path` as a part, as the `member` of its family if one is named. `around`:
/// the files it is to be in, which it must not be or hold itself.
pub fn read(path: &Path, member: Option<&str>, around: &[PathBuf]) -> Result<Read, String> {
    let path = std::fs::canonicalize(path).map_err(|e| format!("{}: {e}", path.display()))?;
    if around.contains(&path) {
        return Err("A file cannot be put into itself".into());
    }
    let text = std::fs::read_to_string(&path).map_err(|e| format!("{}: {e}", path.display()))?;
    let (mut m, mut settings) = crate::doc::load_project(&text, 1)?;
    if m.is_empty() {
        return Err("There is nothing in the file".into());
    }
    let mut around = around.to_vec();
    around.push(path.clone());
    if let Some(dir) = path.parent() {
        resolve(&mut m, dir);
    }
    let (mut id, mut rev) = (m.last_id() + 1, m.len() as u64 + 2);
    for note in refresh(&mut m, &mut Vec::new(), &mut id, &mut rev, &around) {
        if let Note::Within(e) = note {
            return Err(e);
        }
    }
    let name = path.file_stem().map(|s| s.to_string_lossy().into_owned());
    let mut name = name.unwrap_or_default();
    let mut own = None;
    if let Some(member) = member {
        let k = crate::family::member(&settings, member).ok_or_else(|| {
            let names: Vec<&str> = settings
                .configurations
                .iter()
                .map(|c| c.name.as_str())
                .collect();
            crate::i18n::tf!(
                "there is no '{}' in the table (it has: {})",
                member,
                names.join(", ")
            )
        })?;
        let wrong = crate::family::activate(&mut m, &mut settings, Some(k), rev + 1);
        if let Some(why) = wrong.first() {
            return Err(why.clone());
        }
        rev += 1;
        let mut cache = Default::default();
        crate::family::bring_up(&mut m, &mut settings, &mut cache, &mut id, &mut rev);
        let member = settings.configurations[k].name.trim().to_string();
        name = match member.to_lowercase().starts_with(&name.to_lowercase()) {
            true => member.clone(),
            false => format!("{name} {member}"),
        };
        own = Some(member);
    }
    drop_used(&mut m);
    // (what the file's configuration leaves out is not in the part: its table stays behind)
    let a = Arc::make_mut(&mut m.assembly);
    let kept = a.defs.iter_mut().flat_map(|d| &mut d.pieces);
    kept.for_each(|p| crate::model::forget_suppressed(&mut p.body));
    m.iter_mut().for_each(crate::model::forget_suppressed);
    let (def, subs) = definition(m, name);
    let mark = mark(&text);
    Ok(Read {
        def,
        subs,
        link: Some(Link {
            path,
            mark,
            member: own,
        }),
    })
}

/// The project `text` as a part `name`, of the file `link` if it was one there.
pub fn read_text(text: &str, name: String, link: Option<Link>) -> Result<Read, String> {
    let (m, _) = crate::doc::load_project(text, 1)?;
    let (def, subs) = definition(m, name);
    Ok(Read { def, subs, link })
}

/// Leaves out the bodies that went into others by booleans, where nothing hangs on them: the
/// others have their shapes in them, and an assembly has no use for them.
fn drop_used(m: &mut Model) {
    loop {
        let needed: HashSet<u64> = crate::model::dependencies(m)
            .into_iter()
            .map(|(_, on, _)| on)
            .collect();
        let was = m.len();
        // (what is in a component of the file is as its definition has it)
        m.retain(|b| !b.used || b.visible || b.member.is_some() || needed.contains(&b.id));
        if m.len() == was {
            return;
        }
    }
}

/// All of `m` as one definition in the frame of the model, everything at its top in the place
/// of its own number, and the definitions of the components in it.
fn definition(mut m: Model, name: String) -> (Def, Vec<Def>) {
    let id = m.last_id() + 1;
    let whole = Comp {
        id: id + 1,
        def: id,
        name: String::new(),
        parent: None,
        slot: NEW,
        at: Xform::IDENTITY,
        loose: false,
        held: None,
        apart: None,
    };
    Arc::make_mut(&mut m.assembly).open = None;
    crate::variant::turn_open(&mut m, &mut Vec::new());
    let a = Arc::make_mut(&mut m.assembly);
    for c in a.comps.iter_mut().filter(|c| c.parent.is_none()) {
        (c.parent, c.slot) = (Some(whole.id), c.id as u32);
    }
    a.comps.push(whole.clone());
    for b in m.iter_mut().filter(|b| b.member.is_none()) {
        b.member = Some(Member {
            slot: b.id as u32,
            ..Member::new(whole.id)
        });
    }
    let ix = Index::of(&m);
    // (the values are the file's to drive, by its own parameters)
    let freed = |mut body: Body| {
        let mut geom = crate::model::whole_geometry(&body);
        if crate::params::free_sketches(&mut geom) {
            put_whole(&mut body, geom);
        }
        body
    };
    let pieces = ix.bodies(whole.id).iter().map(|&i| Piece {
        slot: m[i].id as u32,
        body: freed(canonical(&m, &ix, i, &whole)),
        bindings: Vec::new(),
    });
    let parts = ix.kids(whole.id).iter().map(|&k| {
        let c = &m.assembly.comps[k];
        Place {
            slot: c.slot,
            def: c.def,
            name: c.name.clone(),
            at: c.at,
            loose: stance(&m, &ix, c.id),
        }
    });
    let def = Def {
        id,
        name,
        pieces: pieces.collect(),
        parts: parts.collect(),
        joints: joints(&m, &ix, whole.id)
            .into_iter()
            .map(|(j, ..)| j)
            .collect(),
        ..Def::default()
    };
    let mut subs = m.assembly.defs.clone();
    for p in subs.iter_mut().flat_map(|d| &mut d.pieces) {
        p.bindings.clear();
        p.body = freed(p.body.clone());
    }
    (def, subs)
}

/// What was read from a file put in the model: as a new definition, or in place of `old`,
/// whose components all become it. The number of the definition.
pub fn put(
    m: &mut Model,
    bindings: &mut Vec<Binding>,
    next_id: &mut u64,
    next_rev: &mut u64,
    read: Read,
    old: Option<u64>,
) -> u64 {
    let mut number = || {
        *next_id += 1;
        *next_id - 1
    };
    let top = old.unwrap_or_else(&mut number);
    // the definitions the file's have here
    let known: HashMap<u64, u64> = m
        .assembly
        .defs
        .iter()
        .filter_map(|d| d.within.filter(|w| w.0 == top).map(|w| (w.1, d.id)))
        .collect();
    let mut here: HashMap<u64, u64> = HashMap::new();
    for d in read.subs.iter().filter(|d| d.within.is_none()) {
        let id = known.get(&d.id).copied().unwrap_or_else(&mut number);
        here.insert(d.id, id);
    }
    // (those of a file in the file are known by that one)
    let of_file = |here: &HashMap<u64, u64>, w: (u64, u64)| Some((*here.get(&w.0)?, w.1));
    for d in read.subs.iter().filter(|d| d.within.is_some()) {
        let within = d.within.and_then(|w| of_file(&here, w));
        let there = m.assembly.defs.iter().find(|x| x.within == within);
        let there = there.filter(|_| within.is_some()).map(|x| x.id);
        here.insert(d.id, there.unwrap_or_else(&mut number));
    }
    let was = m.assembly.def(top).map(|d| (d.name.clone(), d.within));
    let (was, within) = was.unzip();
    // (what was written here about one of several bodies stays, one body has its own with it)
    let card = m.assembly.def(top).map(|d| d.card.clone());
    let card = card.filter(|_| read.def.only_body().is_none());
    let card = card.unwrap_or_default().over(&read.def.card);
    let mut new: Vec<Def> = Vec::with_capacity(read.subs.len() + 1);
    for d in read.subs {
        new.push(Def {
            within: d
                .within
                .and_then(|w| of_file(&here, w))
                .or(Some((top, d.id))),
            id: here[&d.id],
            ..d
        });
    }
    new.push(Def {
        id: top,
        name: was.unwrap_or(read.def.name),
        card,
        file: read.link,
        within: within.flatten(),
        ..read.def
    });
    for d in &mut new {
        for p in &mut d.parts {
            p.def = here.get(&p.def).copied().unwrap_or(p.def);
        }
        for p in &mut d.pieces {
            *next_rev += 1;
            p.body.rev = *next_rev;
        }
        d.like = d.like.take().and_then(|l| l.renumbered(&here));
    }
    crate::variant::refill(&mut new, true);
    let ids: HashSet<u64> = new.iter().map(|d| d.id).collect();
    let a = Arc::make_mut(&mut m.assembly);
    a.defs.retain(|d| !ids.contains(&d.id));
    a.defs.extend(new);
    if old.is_some() {
        renew(m, bindings, next_id, &|c| ids.contains(&c.def));
        settle(m, bindings, next_id);
    }
    top
}

/// Component `comp` is of definition `def` from now on, where it is: the bodies and components
/// in the places both definitions have keep their numbers, and what others do with them.
pub fn exchange(
    m: &mut Model,
    bindings: &mut Vec<Binding>,
    next_id: &mut u64,
    comp: u64,
    def: u64,
) -> Result<(), &'static str> {
    let a = &m.assembly;
    let (Some(new), Some(c)) = (a.def(def), a.comp(comp)) else {
        return Err("The part is gone");
    };
    if c.parent != a.open {
        return Err("Edit in place the component it is in first");
    }
    let around = c.parent.and_then(|p| Some(a.comp(p)?.def));
    let chain = a.chain();
    let chain = chain.iter().filter_map(|x| a.comp(*x));
    if chain
        .into_iter()
        .any(|x| x.def == new.id || a.contains(new.id, x.def))
    {
        return Err("A component cannot be put into itself");
    }
    if c.def == def {
        return Ok(());
    }
    // a name that was made from the part's goes with it
    let was = a.def(c.def).map(|d| format!("{}:", d.name));
    let named = was.is_some_and(|w| c.name.starts_with(&w));
    let name = named.then(|| a.next_name(def));
    let slot = c.slot;
    // the same place in every other component around it goes with it
    let places: HashSet<u64> = a
        .comps
        .iter()
        .filter(|k| {
            let outer = k.parent.and_then(|p| Some(a.comp(p)?.def));
            k.id == comp || (around.is_some() && k.slot == slot && outer == around)
        })
        .map(|k| k.id)
        .collect();
    let before = m.assembly.clone();
    // (it is so where the one around it follows another, too)
    crate::variant::stand_in(m, comp, def);
    let a = Arc::make_mut(&mut m.assembly);
    for c in a.comps.iter_mut().filter(|c| places.contains(&c.id)) {
        (c.def, c.apart) = (def, None);
        c.name = name.clone().unwrap_or_else(|| c.name.clone());
    }
    let outer = a.defs.iter_mut().find(|d| Some(d.id) == around);
    if let Some(p) = outer.and_then(|d| d.parts.iter_mut().find(|p| p.slot == slot)) {
        p.def = def;
        p.name = name.unwrap_or_else(|| p.name.clone());
    }
    renew(m, bindings, next_id, &|c| places.contains(&c.id));
    settle(m, bindings, next_id);
    crate::assembly::release(m, &before);
    Ok(())
}

/// The components `these` made again as their definitions are now, their bodies keeping their
/// numbers, and what others do with them.
fn renew(
    m: &mut Model,
    bindings: &mut Vec<Binding>,
    next_id: &mut u64,
    these: &dyn Fn(&Comp) -> bool,
) {
    // where each is now, and those no longer there; the outer ones first
    let ix = Index::of(m);
    // (how the flexible ones stand, for them to stand so again)
    let bent = m.assembly.comps.iter().any(|c| c.loose);
    let stood: HashMap<u64, Poses> = (m.assembly.comps.iter())
        .filter(|c| ix.bends(c.id))
        .filter_map(|c| Some((c.id, stance(m, &ix, c.id)?)))
        .collect();
    let a = Arc::make_mut(&mut m.assembly);
    let order: Vec<u64> = ix.order.iter().map(|&i| a.comps[i].id).collect();
    let mut gone: HashSet<u64> = HashSet::new();
    for &i in &ix.order {
        let c = a.comps[i].clone();
        if gone.contains(&c.id) {
            gone.extend(ix.kids(c.id).iter().map(|&k| a.comps[k].id));
            continue;
        }
        let Some(def) = a.defs.iter().find(|d| d.id == c.def) else {
            continue;
        };
        for &k in ix.kids(c.id) {
            match def
                .part(a.comps[k].slot)
                .filter(|p| p.def == a.comps[k].def)
            {
                Some(p) => {
                    a.comps[k].at = p.at.then(&c.at);
                    a.comps[k].name = p.name.clone();
                }
                None => {
                    gone.insert(a.comps[k].id);
                }
            }
        }
    }
    a.comps.retain(|c| !gone.contains(&c.id));
    let a = m.assembly.clone();
    let mine: Vec<&Comp> = a.comps.iter().filter(|c| these(c)).collect();
    let mut changed: HashSet<u64> = HashSet::new();
    let mut lost: HashSet<u64> = HashSet::new();
    for c in &mine {
        let Some(def) = a.def(c.def) else { continue };
        let own = ix.bodies(c.id).iter();
        let there: Vec<(usize, u32)> = own.filter_map(|&i| Some((i, m[i].member?.slot))).collect();
        let mut at: HashMap<u32, u64> = there.iter().map(|&(i, s)| (s, m[i].id)).collect();
        // (a body that is new has its number already, for those that follow it)
        let mut fresh = Vec::new();
        for p in &def.pieces {
            at.entry(p.slot).or_insert_with(|| {
                fresh.push((p, *next_id));
                *next_id += 1;
                *next_id - 1
            });
        }
        let made = |p: &Piece, id: u64| {
            let mut b = expanded(&p.body, &at, &c.at);
            let to = placed(&b).then(&c.at);
            place(&mut b, &to);
            b.id = id;
            b.member = Some(Member {
                slot: p.slot,
                def: c.def,
                ..Member::new(c.id)
            });
            b
        };
        for &(i, slot) in &there {
            let id = m[i].id;
            changed.insert(id);
            let Some(p) = def.piece(slot) else {
                lost.insert(id);
                continue;
            };
            let mut b = made(p, id);
            b.mates = std::mem::take(&mut m[i].mates);
            // (hidden here, it stays hidden)
            b.visible &= m[i].visible || m[i].used;
            m[i] = b;
        }
        for (p, id) in fresh {
            m.push(made(p, id));
        }
    }
    let outside =
        |b: &Body| lost.contains(&b.id) || b.member.is_some_and(|p| gone.contains(&p.comp));
    bindings.retain(|b| b.is_place() || !changed.contains(&b.body));
    m.retain(|b| !outside(b));
    let mine: HashSet<u64> = mine.iter().map(|c| c.id).collect();
    for id in order.iter().filter(|id| mine.contains(id)) {
        realise(m, bindings, next_id, *id);
        wire(m, *id);
    }
    crate::assembly::prune(Arc::make_mut(&mut m.assembly));
    let a = m.assembly.clone();
    if !bent
        && a.defs
            .iter()
            .flat_map(|d| &d.parts)
            .all(|p| p.loose.is_none())
    {
        return;
    }
    for c in order.iter().filter_map(|id| a.comp(*id)) {
        let within = c.parent.filter(|p| !ix.by_itself(*p, c.slot));
        let as_made = within.and_then(|p| a.def_of(p)?.part(c.slot)?.loose.as_ref());
        if let Some(stands) = stood.get(&c.id).or(as_made) {
            bend_now(m, c.id, stands);
        }
    }
}

/// What looking at the files of the parts came to.
#[derive(Debug, PartialEq)]
pub enum Note {
    /// A part whose file had changed: its content was taken over.
    Taken(String),
    /// A part whose file is not there: it stays as it is.
    Missing(String, PathBuf),
    /// A file that cannot be read, and why.
    Failed(String, String),
    /// A file that is in itself, by way of others.
    Within(String),
}

impl std::fmt::Display for Note {
    fn fmt(&self, f: &mut std::fmt::Formatter) -> std::fmt::Result {
        match self {
            Note::Taken(name) => write!(f, "{name} changed on disk: updated here"),
            Note::Missing(name, path) => write!(
                f,
                "The file of {name} is not there ({}): it stays as it was",
                path.display()
            ),
            Note::Failed(name, e) => write!(f, "The file of {name} cannot be read: {e}"),
            Note::Within(e) => write!(f, "{e}"),
        }
    }
}

/// The parts of the project read from `path` as their files are now (without a window).
pub fn follow(m: &mut Model, bindings: &mut Vec<Binding>, path: &Path) -> Vec<Note> {
    if m.assembly.defs.iter().all(|d| d.file.is_none()) {
        return Vec::new();
    }
    if let Some(dir) = path.parent() {
        resolve(m, dir);
    }
    let around: Vec<PathBuf> = std::fs::canonicalize(path).into_iter().collect();
    let mut id = m.last_id() + 1;
    let mut rev = m.iter().map(|b| b.rev).max().unwrap_or(0) + 1;
    refresh(m, bindings, &mut id, &mut rev, &around)
}

/// Takes over the files of parts that have changed since they were read.
pub fn refresh(
    m: &mut Model,
    bindings: &mut Vec<Binding>,
    next_id: &mut u64,
    next_rev: &mut u64,
    around: &[PathBuf],
) -> Vec<Note> {
    let mut notes = Vec::new();
    let mut seen: HashSet<u64> = HashSet::new();
    // (a part taken over may bring others with files of their own)
    loop {
        let next = m.assembly.defs.iter().find_map(|d| {
            let link = d.file.as_ref().filter(|_| !seen.contains(&d.id))?;
            Some((d.id, d.name.clone(), link.clone()))
        });
        let Some((id, name, link)) = next else {
            return notes;
        };
        seen.insert(id);
        let same = std::fs::canonicalize(&link.path).is_ok_and(|p| around.contains(&p));
        if same {
            notes.push(Note::Within("A file cannot be put into itself".into()));
            continue;
        }
        let Ok(text) = std::fs::read_to_string(&link.path) else {
            notes.push(Note::Missing(name, link.path));
            continue;
        };
        if mark(&text) == link.mark {
            continue;
        }
        match read(&link.path, link.member.as_deref(), around) {
            Ok(r) => {
                put(m, bindings, next_id, next_rev, r, Some(id));
                notes.push(Note::Taken(name));
            }
            Err(e) => notes.push(Note::Failed(name, e)),
        }
    }
}

/// The definition `def` as a project of its own, with `settings`' parameters if any of its
/// values goes by them: what is in the place `n` of it has the number `n` there.
pub fn project_of(m: &Model, def: u64, settings: &Settings) -> Option<(Model, Settings)> {
    let a = &m.assembly;
    let d = a.def(def)?;
    if d.like.is_some() {
        // (alone it follows none)
        let mut m = m.clone();
        crate::variant::untie(&mut m, def);
        return project_of(&m, def, settings);
    }
    let mut out = Model::default();
    let mut bindings = Vec::new();
    // the definitions in it, with numbers clear of the places
    let used = d.pieces.iter().map(|p| p.slot);
    let used = used.chain(d.parts.iter().map(|p| p.slot));
    let mut next = used.max().unwrap_or(0) as u64 + 1;
    let inner: Vec<&Def> = a
        .defs
        .iter()
        .filter(|x| x.id != def && a.contains(def, x.id))
        .collect();
    let mut number: HashMap<u64, u64> = HashMap::new();
    for x in inner.iter().copied().chain([d]) {
        number.insert(x.id, next);
        next += 1;
    }
    let whole = Comp {
        id: next,
        def: number[&def],
        name: String::new(),
        parent: None,
        slot: NEW,
        at: Xform::IDENTITY,
        loose: false,
        held: None,
        apart: None,
    };
    next += 1;
    let b = Arc::make_mut(&mut out.assembly);
    for x in inner.into_iter().chain([d]) {
        let mut x = x.clone();
        x.id = number[&x.id];
        for p in &mut x.parts {
            p.def = number[&p.def];
        }
        // (one within another part's file that comes along keeps to that)
        x.within = x.within.and_then(|(t, n)| Some((*number.get(&t)?, n)));
        x.within = x.within.filter(|w| w.0 != number[&def]);
        x.like = x.like.and_then(|l| l.renumbered(&number));
        if x.id == number[&def] {
            (x.file, x.within) = (None, None);
        }
        b.defs.push(x);
    }
    b.comps.push(whole.clone());
    b.comps.extend(d.parts.iter().map(|p| Comp {
        id: p.slot as u64,
        def: number[&p.def],
        name: p.name.clone(),
        parent: Some(whole.id),
        slot: p.slot,
        at: p.at,
        loose: p.loose.is_some(),
        held: None,
        apart: None,
    }));
    let ids: HashMap<u32, u64> = d.pieces.iter().map(|p| (p.slot, p.slot as u64)).collect();
    for p in &d.pieces {
        let mut b = expanded(&p.body, &ids, &Xform::IDENTITY);
        b.id = p.slot as u64;
        b.member = Some(Member {
            slot: p.slot,
            def: whole.def,
            ..Member::new(whole.id)
        });
        let own = p.bindings.iter().cloned();
        bindings.extend(own.map(|x| Binding { body: b.id, ..x }));
        out.push(b);
    }
    for p in &d.parts {
        realise(&mut out, &mut bindings, &mut next, p.slot as u64);
        wire(&mut out, p.slot as u64);
        if let Some(stands) = &p.loose {
            spread(&mut out, p.slot as u64, stands);
        }
    }
    wire(&mut out, whole.id);
    dissolve(&mut out, &mut bindings, &mut next, whole.id);
    let settings = Settings {
        parameters: if bindings.is_empty() {
            Vec::new()
        } else {
            settings.effective_parameters()
        },
        bindings,
        ..Settings::default()
    };
    Some((out, settings))
}

/// Definition `def` is of a file from now on, which was written of [`project_of`] it and
/// `read` again.
pub fn tie(
    m: &mut Model,
    bindings: &mut Vec<Binding>,
    next_id: &mut u64,
    next_rev: &mut u64,
    def: u64,
    read: Read,
) {
    // (it follows the file from now on, and no other part)
    crate::variant::untie(m, def);
    let a = Arc::make_mut(&mut m.assembly);
    // parts in it that are in others as well are its own from now on
    let inner: Vec<u64> = a
        .defs
        .iter()
        .map(|d| d.id)
        .filter(|&x| x != def && a.contains(def, x))
        .collect();
    let mut mine: HashSet<u64> = HashSet::new();
    for c in a.comps.iter().filter(|c| c.def == def) {
        mine.extend(a.under(c.id));
    }
    let mut own: HashMap<u64, u64> = HashMap::new();
    for &x in &inner {
        let elsewhere = a.comps.iter().any(|c| c.def == x && !mine.contains(&c.id));
        if elsewhere {
            own.insert(x, *next_id);
            *next_id += 1;
        }
    }
    // (a part that is not its own holds none that is)
    let copies: Vec<Def> = a
        .defs
        .iter()
        .filter_map(|d| {
            let id = *own.get(&d.id)?;
            Some(Def { id, ..d.clone() })
        })
        .collect();
    a.defs.extend(copies);
    let inside: HashSet<u64> = inner
        .iter()
        .map(|x| own.get(x).copied().unwrap_or(*x))
        .chain([def])
        .collect();
    let now = |id: u64| (id, own.get(&id).copied().unwrap_or(id));
    let all: HashMap<u64, u64> = a.defs.iter().map(|d| now(d.id)).collect();
    for d in a.defs.iter_mut().filter(|d| inside.contains(&d.id)) {
        for p in &mut d.parts {
            p.def = own.get(&p.def).copied().unwrap_or(p.def);
        }
        d.like = d.like.take().and_then(|l| l.renumbered(&all));
    }
    for c in a.comps.iter_mut().filter(|c| mine.contains(&c.id)) {
        c.def = own.get(&c.def).copied().unwrap_or(c.def);
        c.apart = c.apart.map(|d| own.get(&d).copied().unwrap_or(d));
    }
    // the definitions in it have their numbers in the file ([`project_of`]'s)
    let used = |d: &Def| {
        let all = d.pieces.iter().map(|p| p.slot);
        all.chain(d.parts.iter().map(|p| p.slot)).max().unwrap_or(0)
    };
    let first = a.def(def).map_or(0, used) as u64 + 1;
    for (n, x) in inner.iter().enumerate() {
        let id = own.get(x).copied().unwrap_or(*x);
        if let Some(d) = a.defs.iter_mut().find(|d| d.id == id) {
            // (one that came with a file in it is known by that)
            let deeper = d
                .within
                .is_some_and(|w| inside.contains(&w.0) && w.0 != def);
            if !deeper {
                d.within = Some((def, first + n as u64));
            }
        }
    }
    put(m, bindings, next_id, next_rev, read, Some(def));
}

/// Definition `def` is of no file from now on.
pub fn untie(m: &mut Model, def: u64) {
    let a = Arc::make_mut(&mut m.assembly);
    for d in &mut a.defs {
        if d.id == def {
            d.file = None;
        }
        if d.within.is_some_and(|w| w.0 == def) {
            d.within = None;
        }
    }
}

/// The project as it is saved at `path`: the files of its parts by their way from there.
pub fn text_at(m: &Model, settings: &Settings, path: &Path) -> String {
    let dir = path.parent().filter(|d| !d.as_os_str().is_empty());
    let model = relative(m, dir.unwrap_or(Path::new(".")));
    crate::doc::save_project(&model, settings)
}

/// The files parts are of, as seen from the directory `dir` (what a project saved there
/// holds, to find them again where both are moved together).
fn relative(m: &Model, dir: &Path) -> Model {
    let mut m = m.clone();
    if m.assembly.defs.iter().any(|d| d.file.is_some()) {
        let dir = std::fs::canonicalize(dir).unwrap_or_else(|_| dir.to_path_buf());
        for d in &mut Arc::make_mut(&mut m.assembly).defs {
            if let Some(l) = &mut d.file {
                l.path = seen_from(&l.path, &dir);
            }
        }
    }
    m
}

/// The files parts are of, found from the directory `dir` of the project they were read with.
pub fn resolve(m: &mut Model, dir: &Path) {
    let off = |d: &Def| d.file.as_ref().is_some_and(|l| l.path.is_relative());
    if m.assembly.defs.iter().any(off) {
        for d in &mut Arc::make_mut(&mut m.assembly).defs {
            if let Some(l) = d.file.as_mut().filter(|l| l.path.is_relative()) {
                let at = dir.join(&l.path);
                l.path = std::fs::canonicalize(&at).unwrap_or(at);
            }
        }
    }
}

fn seen_from(path: &Path, dir: &Path) -> PathBuf {
    let (p, d): (Vec<Component>, Vec<Component>) =
        (path.components().collect(), dir.components().collect());
    let same = p.iter().zip(&d).take_while(|(a, b)| a == b).count();
    // (nothing in common but the root, or another drive: by its whole path)
    if same < 2 {
        return path.to_path_buf();
    }
    let up = d[same..].iter().map(|_| Component::ParentDir);
    up.chain(p[same..].iter().copied()).collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::assembly::tests::{at, block, body, turned, Shop};
    use crate::model::Geometry;

    fn folder(name: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!("nurbix-{name}-{}", std::process::id()));
        std::fs::create_dir_all(dir.join("parts")).unwrap();
        std::fs::canonicalize(dir).unwrap()
    }

    fn save(path: &Path, m: &Model, s: &Settings) {
        std::fs::write(path, text_at(m, s, path)).unwrap();
    }

    /// A lever: a block, a pin that is a component of it twice, and a mate between the pins.
    fn lever(long: f64) -> Shop {
        let mut s = Shop::new(vec![
            body(1, block(long, 10.0, 5.0), [3.0, 0.0, 0.0]),
            body(2, Geometry::Sphere { r: 2.0 }, [5.0, 5.0, 0.0]),
        ]);
        let pin = s.make(&[2], &[], "Pin");
        s.insert(pin, at(long, 5.0, 0.0));
        s
    }

    fn put_in(s: &mut Shop, path: &Path, places: &[Xform]) -> u64 {
        let r = read(path, None, &[]).unwrap();
        let mut rev = 1000;
        let def = put(&mut s.m, &mut s.bindings, &mut s.next, &mut rev, r, None);
        for x in places {
            crate::assembly::insert(&mut s.m, &mut s.bindings, &mut s.next, def, *x).unwrap();
        }
        s.settle();
        def
    }

    fn look(s: &mut Shop) -> Vec<Note> {
        let mut rev = 5000 + s.next;
        let notes = refresh(&mut s.m, &mut s.bindings, &mut s.next, &mut rev, &[]);
        s.settle();
        notes
    }

    fn volumes(s: &Shop) -> Vec<f64> {
        let mut v: Vec<f64> = s.m.iter().map(|b| s.solid(b.id).1).collect();
        v.sort_by(f64::total_cmp);
        v
    }

    #[test]
    fn a_part_file_changed_is_changed_in_the_assembly() {
        let dir = folder("part");
        let file = dir.join("parts/lever.nbx");
        save(&file, &lever(40.0).m, &Settings::default());
        let mut s = Shop::new(vec![body(1, block(100.0, 100.0, 2.0), [0.0; 3])]);
        let def = put_in(&mut s, &file, &[at(0.0, 0.0, 50.0), turned(30.0, 200.0)]);
        assert_eq!(s.m.len(), 1 + 2 * 3);
        assert_eq!(look(&mut s), []);
        // a mate of the assembly on one of them
        let on = s.m.iter().find(|b| b.name == "b1" && b.id != 1).unwrap().id;
        let k = s.m.iter().position(|b| b.id == on).unwrap();
        let m = s.m[k].mate_to(
            crate::model::MateKind::Parallel,
            (Default::default(), nurbix_nurbs::Vec3::new(0.0, 0.0, 1.0)),
            &s.m[0].clone(),
            (Default::default(), nurbix_nurbs::Vec3::new(0.0, 0.0, 1.0)),
        );
        s.m[k].mates.push(m);
        s.settle();
        // the file changed: longer, the second pin gone, a new body
        let mut other = lever(60.0);
        let pins: Vec<u64> = other.m.assembly.comps.iter().map(|c| c.id).collect();
        crate::assembly::remove(&mut other.m, &mut other.bindings, &mut other.next, pins[1]);
        let id = other.next;
        other
            .m
            .push(body(id, block(1.0, 1.0, 1.0), [0.0, 0.0, 9.0]));
        other.next += 1;
        other.settle();
        save(&file, &other.m, &Settings::default());
        assert_eq!(look(&mut s), [Note::Taken("lever".into())]);
        assert_eq!(s.m.len(), 1 + 2 * 3);
        let v = volumes(&s);
        assert!(
            (v[0] - 1.0).abs() < 1e-9 && (v[1] - 1.0).abs() < 1e-9,
            "{v:?}"
        );
        assert_eq!(v.iter().filter(|v| (*v - 3000.0).abs() < 1e-6).count(), 2);
        // the body is the same to the assembly, with its mate and its place
        let b = s.m.iter().find(|b| b.id == on).unwrap();
        assert_eq!(b.mates.len(), 1);
        let (c, _) = s.solid(on);
        assert!((c - nurbix_nurbs::Vec3::new(33.0, 5.0, 52.5)).length() < 1e-9);
        assert!(s.m.assembly.def(def).unwrap().file.is_some());
        assert_eq!(look(&mut s), []);
        // the project saved beside it finds it by its place, also when both are moved
        let project = dir.join("all.nbx");
        save(&project, &s.m, &Settings::default());
        let text = std::fs::read_to_string(&project).unwrap();
        assert!(text.contains("parts/lever.nbx") && !text.contains(dir.to_str().unwrap()));
        let to = dir.join("moved");
        std::fs::create_dir_all(to.join("parts")).unwrap();
        save(
            &to.join("parts/lever.nbx"),
            &lever(20.0).m,
            &Settings::default(),
        );
        let (mut m, _) = crate::doc::load_project(&text, 1).unwrap();
        resolve(&mut m, &to);
        let mut back = Shop::new(Vec::new());
        (back.next, back.m) = (m.last_id() + 1, m);
        assert_eq!(volumes(&back).len(), volumes(&s).len());
        assert_eq!(look(&mut back), [Note::Taken("lever".into())]);
        let short = |v: &&f64| (**v - 1000.0).abs() < 1e-6;
        assert_eq!(volumes(&back).iter().filter(short).count(), 2);
        // without the file it stays as it was
        std::fs::remove_file(to.join("parts/lever.nbx")).unwrap();
        assert!(matches!(&look(&mut back)[..], [Note::Missing(..)]));
        assert_eq!(volumes(&back).iter().filter(short).count(), 2);
        // changed in the assembly it is of its file no longer
        let one = back
            .m
            .iter()
            .find(|b| b.name == "b1" && b.id != 1)
            .unwrap()
            .id;
        back.shape(one, block(7.0, 7.0, 7.0));
        back.settle();
        assert!(back.m.assembly.defs.iter().all(|d| d.file.is_none()));
        assert!(back.m.assembly.defs.iter().all(|d| d.within.is_none()));
        std::fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn a_component_saved_as_a_file_is_the_same_there_and_here() {
        let dir = folder("save");
        let mut s = lever(40.0);
        // the pin is in the assembly by itself, too
        let pin = s.m.assembly.comps[0].id;
        s.insert(pin, at(0.0, 0.0, 99.0));
        let lever_at =
            s.m.assembly
                .comps
                .iter()
                .take(2)
                .map(|c| c.id)
                .collect::<Vec<_>>();
        let whole = s.make(&[1], &lever_at, "Lever");
        s.insert(whole, turned(50.0, 300.0));
        s.bindings.push(Binding {
            body: 1,
            at: vec![0],
            field: "Size X".into(),
            expr: "long".into(),
        });
        s.settle();
        let before = volumes(&s);
        let def = s.m.assembly.comp(whole).unwrap().def;
        let settings = Settings {
            parameters: vec![("long".into(), "40".into())],
            bindings: s.bindings.clone(),
            ..Default::default()
        };
        let (m, own) = project_of(&s.m, def, &settings).unwrap();
        assert_eq!((m.len(), m.assembly.comps.len()), (3, 2));
        assert_eq!((own.bindings.len(), own.parameters.len()), (1, 1));
        let file = dir.join("lever.nbx");
        save(&file, &m, &own);
        let text = std::fs::read_to_string(&file).unwrap();
        let again = read(&file, None, &[]).unwrap();
        let mut rev = 20_000;
        let old: Vec<u64> = s.m.iter().map(|b| b.id).collect();
        tie(&mut s.m, &mut s.bindings, &mut s.next, &mut rev, def, again);
        s.settle();
        assert!(s.bindings.is_empty());
        assert_eq!(volumes(&s), before);
        assert_eq!(look(&mut s), []);
        let ids: Vec<u64> = s.m.iter().map(|b| b.id).collect();
        assert_eq!(ids, old);
        // the file changed a pin: those of the lever do, the one by itself does not
        let (mut m, own) = crate::doc::load_project(&text, 1).unwrap();
        let k = m.iter().position(|b| b.member.is_some()).unwrap();
        m[k].geom = Geometry::Sphere { r: 3.0 };
        m[k].rev = 9999;
        let mut next = m.last_id() + 1;
        settle(&mut m, &mut Vec::new(), &mut next);
        save(&file, &m, &own);
        assert_eq!(look(&mut s), [Note::Taken("Lever".into())]);
        let big =
            s.m.iter()
                .filter(|b| matches!(b.geom, Geometry::Sphere { r } if r == 3.0));
        assert_eq!(big.count(), 4);
        assert_eq!(s.m.iter().map(|b| b.id).collect::<Vec<_>>(), ids);
        std::fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn the_values_of_a_part_are_its_file_s_to_drive() {
        use crate::sketch::{SketchData, SketchOp, SketchPlane};
        use nurbix_solver::Constraint;
        let dir = folder("drive");
        let file = dir.join("disc.nbx");
        let mut d = SketchData::new(SketchPlane::Xy);
        let c = d.sk.add_point(0.0, 0.0);
        let circle = d.sk.add_circle(c, 5.0);
        d.sk.add_constraint(Constraint::Fixed(c, [0.0, 0.0]));
        let i = d.sk.add_constraint(Constraint::Radius(circle, 5.0));
        d.sk.set_expr(i, Some("r".into()));
        let disc = Geometry::Sketch {
            data: Arc::new(d),
            op: SketchOp::Extrude { depth: 10.0 },
        };
        let own = Shop::new(vec![body(1, disc, [0.0; 3])]);
        let settings = Settings {
            parameters: vec![("r".into(), "5".into())],
            ..Default::default()
        };
        save(&file, &own.m, &settings);
        // an assembly with another r: the disc stays as its file has it
        let mut s = Shop::new(Vec::new());
        put_in(&mut s, &file, &[Xform::IDENTITY]);
        let before = volumes(&s);
        let vars = HashMap::from([("r".to_string(), 50.0)]);
        let (any, failed) = crate::params::drive(&mut s.m, &s.bindings, &vars, 77);
        assert!(!any && failed.is_empty(), "{failed:?}");
        s.settle();
        assert_eq!(volumes(&s), before);
        assert!(s.m.assembly.defs[0].file.is_some());
        std::fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn files_in_files_are_looked_at_and_none_is_in_itself() {
        let dir = folder("nest");
        let (inner, outer) = (dir.join("parts/lever.nbx"), dir.join("frame.nbx"));
        save(&inner, &lever(40.0).m, &Settings::default());
        let mut frame = Shop::new(vec![body(1, block(9.0, 9.0, 9.0), [0.0; 3])]);
        put_in(&mut frame, &inner, &[at(0.0, 0.0, 20.0)]);
        save(&outer, &frame.m, &Settings::default());
        let mut s = Shop::new(Vec::new());
        put_in(&mut s, &outer, &[Xform::IDENTITY, at(500.0, 0.0, 0.0)]);
        assert_eq!(s.m.len(), 2 * 4);
        // the innermost file changes: the assembly has it, though the frame's file has not
        save(&inner, &lever(80.0).m, &Settings::default());
        assert_eq!(look(&mut s), [Note::Taken("lever".into())]);
        let long = |v: &&f64| (**v - 4000.0).abs() < 1e-6;
        assert_eq!(volumes(&s).iter().filter(long).count(), 2);
        assert_eq!(
            s.m.assembly
                .defs
                .iter()
                .filter(|d| d.file.is_some())
                .count(),
            2
        );
        assert_eq!(look(&mut s), []);
        // the frame's file changes in turn: the lever comes as it is by now
        frame.shape(1, block(8.0, 8.0, 8.0));
        frame.settle();
        save(&outer, &frame.m, &Settings::default());
        assert!(look(&mut s).contains(&Note::Taken("frame".into())));
        assert_eq!(volumes(&s).iter().filter(long).count(), 2);
        let cube = |v: &&f64| (**v - 512.0).abs() < 1e-6;
        assert_eq!(volumes(&s).iter().filter(cube).count(), 2);
        // the frame put into the lever's file would be in itself
        assert!(read(&outer, None, std::slice::from_ref(&inner)).is_err());
        assert!(read(&outer, None, std::slice::from_ref(&outer)).is_err());
        std::fs::remove_dir_all(dir).unwrap();
    }

    /// A bar of `long` by 10 by 5 with a pin on its end, and a family of two of it.
    fn family(dir: &Path) -> PathBuf {
        let mut s = lever(40.0);
        s.settle();
        let row = |n: &str, e: &str| (n.to_string(), e.to_string());
        let mut settings = Settings {
            parameters: vec![row("long", "40")],
            bindings: vec![Binding {
                body: 1,
                at: vec![0],
                field: "Length X".into(),
                expr: "long".into(),
            }],
            ..Default::default()
        };
        crate::family::take_csv(&mut settings, &s.m, "Name,long\nShort,20\nLong,80\n").unwrap();
        let file = dir.join("bar.nbx");
        save(&file, &s.m, &settings);
        file
    }

    #[test]
    fn members_of_a_family_are_parts_of_one_file() {
        let dir = folder("family");
        let file = family(&dir);
        assert_eq!(members(&file).unwrap(), ["Short", "Long"]);
        assert!(read(&file, Some("Middle"), &[]).is_err());
        let mut s = Shop::new(vec![body(1, block(100.0, 100.0, 2.0), [0.0; 3])]);
        let mut rev = 1000;
        let mut defs = Vec::new();
        for name in ["Short", "long"] {
            let r = read(&file, Some(name), &[]).unwrap();
            let def = put(&mut s.m, &mut s.bindings, &mut s.next, &mut rev, r, None);
            let x = at(0.0, 0.0, 50.0);
            crate::assembly::insert(&mut s.m, &mut s.bindings, &mut s.next, def, x).unwrap();
            defs.push(def);
        }
        s.settle();
        let bars = |s: &Shop| -> Vec<f64> {
            let v = volumes(s).into_iter();
            v.filter(|v| *v > 900.0 && *v < 9000.0).collect()
        };
        let near = |a: Vec<f64>, b: &[f64]| {
            assert!(
                a.len() == b.len() && a.iter().zip(b).all(|(a, b)| (a - b).abs() < 1e-6),
                "{a:?} {b:?}"
            );
        };
        near(bars(&s), &[1000.0, 4000.0]);
        let names: Vec<&str> = s.m.assembly.defs.iter().map(|d| d.name.as_str()).collect();
        assert!(
            names.contains(&"bar Short") && names.contains(&"bar Long"),
            "{names:?}"
        );
        assert_eq!(look(&mut s), []);
        // saved and opened they are the members they were
        let project = dir.join("all.nbx");
        save(&project, &s.m, &Settings::default());
        let text = std::fs::read_to_string(&project).unwrap();
        let (m, _) = crate::doc::load_project(&text, 1).unwrap();
        let mut own: Vec<_> = m
            .assembly
            .defs
            .iter()
            .filter_map(|d| d.file.clone()?.member)
            .collect();
        own.sort();
        assert_eq!(own, ["Long", "Short"]);
        // the short one becomes the long one where it is, its bar the same body to a mate
        let comp =
            s.m.assembly
                .comps
                .iter()
                .find(|c| c.def == defs[0])
                .unwrap()
                .clone();
        let bar = |s: &Shop| {
            let mut b = s.m.iter().filter(|b| b.name == "b1");
            b.find(|b| b.member.is_some_and(|m| m.comp == comp.id))
                .unwrap()
                .id
        };
        let was = bar(&s);
        let k = s.m.iter().position(|b| b.id == was).unwrap();
        let up = (Default::default(), nurbix_nurbs::Vec3::new(0.0, 0.0, 1.0));
        let mate = s.m[k].mate_to(crate::model::MateKind::Parallel, up, &s.m[0].clone(), up);
        s.m[k].mates.push(mate);
        s.settle();
        exchange(&mut s.m, &mut s.bindings, &mut s.next, comp.id, defs[1]).unwrap();
        s.settle();
        near(bars(&s), &[4000.0, 4000.0]);
        assert_eq!(bar(&s), was);
        let c = s.m.assembly.comp(comp.id).unwrap();
        assert_eq!(c.name, "bar Long:2");
        assert_eq!(s.m.iter().find(|b| b.id == was).unwrap().mates.len(), 1);
        assert_eq!(
            s.m.iter()
                .filter(|b| b.member.is_some_and(|m| m.comp == comp.id))
                .count(),
            1
        );
        assert!(s.m.assembly.defs.iter().all(|d| d.id != defs[0]));
        assert_eq!(look(&mut s), []);
        // the table changed: so does the member
        let text = std::fs::read_to_string(&file).unwrap();
        let (m, mut settings) = crate::doc::load_project(&text, 1).unwrap();
        crate::family::take_csv(&mut settings, &m, "Name;long\nLong;60\n").unwrap();
        save(&file, &m, &settings);
        assert!(matches!(&look(&mut s)[..], [Note::Taken(_)]));
        near(bars(&s), &[3000.0, 3000.0]);
        // and one that is there no longer stays as it was
        crate::family::take_csv(&mut settings, &m, "Name;long\nOther;60\n").unwrap();
        save(&file, &m, &settings);
        assert!(matches!(&look(&mut s)[..], [Note::Failed(..)]));
        near(bars(&s), &[3000.0, 3000.0]);
        std::fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn a_feature_left_out_of_a_member_stays_out_of_the_assembly_s_file() {
        let dir = folder("left-out");
        let op = |geom| {
            Arc::new(crate::model::Operand {
                geom,
                xf: Xform::IDENTITY,
            })
        };
        let drilled = Geometry::Boolean {
            a: op(block(20.0, 20.0, 5.0)),
            b: op(block(10.0, 10.0, 10.0)),
            op: nurbix_mesh::csg::BoolOp::Subtract,
        };
        let own = Shop::new(vec![body(1, drilled, [0.0; 3])]);
        let mut settings = Settings::default();
        let table = "Name,b1 #1\nCut,on\nWhole,off\n";
        crate::family::take_csv(&mut settings, &own.m, table).unwrap();
        let file = dir.join("corner.nbx");
        save(&file, &own.m, &settings);
        for (member, volume) in [("Cut", 1500.0), ("Whole", 2000.0)] {
            let mut s = Shop::new(Vec::new());
            let mut rev = 1000;
            let r = read(&file, Some(member), &[]).unwrap();
            let def = put(&mut s.m, &mut s.bindings, &mut s.next, &mut rev, r, None);
            for x in [Xform::IDENTITY, at(50.0, 0.0, 0.0)] {
                crate::assembly::insert(&mut s.m, &mut s.bindings, &mut s.next, def, x).unwrap();
            }
            let near = |v: Vec<f64>| assert!(v.iter().all(|v| (v - volume).abs() < 1e-6), "{v:?}");
            near(volumes(&s));
            let project = dir.join("all.nbx");
            save(&project, &s.m, &Settings::default());
            let text = std::fs::read_to_string(&project).unwrap();
            let (m, _) = crate::doc::load_project(&text, 1).unwrap();
            let mut back = Shop::new(Vec::new());
            back.m = m;
            assert_eq!(back.m.len(), 2);
            near(volumes(&back));
        }
        std::fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn a_member_exchanged_in_a_component_is_so_in_all_of_that() {
        let dir = folder("exchange");
        let file = family(&dir);
        let mut s = Shop::new(vec![body(1, block(100.0, 100.0, 2.0), [0.0; 3])]);
        let mut rev = 1000;
        let mut new = |s: &mut Shop, name: &str| {
            let r = read(&file, Some(name), &[]).unwrap();
            put(&mut s.m, &mut s.bindings, &mut s.next, &mut rev, r, None)
        };
        let short = new(&mut s, "Short");
        let x = at(0.0, 0.0, 50.0);
        let c = crate::assembly::insert(&mut s.m, &mut s.bindings, &mut s.next, short, x).unwrap();
        let frame = s.make(&[1], &[c], "Frame");
        s.insert(frame, at(0.0, 500.0, 0.0));
        s.settle();
        let long = new(&mut s, "Long");
        // (it is changed from within only)
        assert!(exchange(&mut s.m, &mut s.bindings, &mut s.next, c, long).is_err());
        crate::assembly::open(&mut s.m, &mut s.bindings, &mut s.next, Some(frame));
        let long = new(&mut s, "Long");
        exchange(&mut s.m, &mut s.bindings, &mut s.next, c, long).unwrap();
        crate::assembly::open(&mut s.m, &mut s.bindings, &mut s.next, None);
        s.settle();
        let v = volumes(&s);
        assert_eq!(
            v.iter().filter(|v| (*v - 4000.0).abs() < 1e-6).count(),
            2,
            "{v:?}"
        );
        assert_eq!(
            v.iter().filter(|v| (*v - 1000.0).abs() < 1e-6).count(),
            0,
            "{v:?}"
        );
        assert_eq!(s.m.len(), 2 * 4);
        std::fs::remove_dir_all(dir).unwrap();
    }
}
