//! The Logical Scene Graph of JT 9: nodes, their attributes (materials and transforms) and
//! properties (names, units, the shape segments), walked into parts and the assemblies they
//! are in.

use crate::file::{jt_type, Cur, Guid, JtFile, END};
use crate::shape::{self, Corner, Shape};
use nurbix_brep::tree::{Affine, Nest, Nested, Settled, Tree};
use nurbix_brep::Xform;
use nurbix_mesh::TriMesh;
use nurbix_nurbs::Vec3;
use std::collections::HashMap;

/// A part of a JT file: its tessellation in its own frame, in millimetres, and its exact B-Rep when the file carries one (Parasolid XT) and it can be placed (no mirror, no
/// unequal scaling).
pub struct JtPart {
    pub name: String,
    pub mesh: TriMesh,
    pub brep: Option<nurbix_brep::Part>,
    pub color: Option<[f32; 3]>,
}

pub struct JtModel {
    /// Each part once, in its own frame.
    pub parts: Vec<JtPart>,
    /// The parts where the file's assemblies put them, in the order met on the way through
    /// `tree`.
    pub placed: Vec<(usize, Xform)>,
    /// The assemblies, `None` when there is none.
    pub tree: Option<Tree>,
    /// What the reader noticed (version, assumed units, shapes it skipped), for `info`.
    pub notes: Vec<String>,
}

impl JtModel {
    /// The parts in their places.
    pub fn bodies(&self) -> Vec<JtPart> {
        let put = |&(i, x): &(usize, Xform)| {
            let p = &self.parts[i];
            JtPart {
                name: p.name.clone(),
                mesh: Affine::from(&x).mesh(&p.mesh),
                brep: p.brep.as_ref().map(|b| b.transformed(&x)),
                color: p.color,
            }
        };
        self.placed.iter().map(put).collect()
    }
}

const PARTITION: Guid = jt_type(0x10dd_103e);
const INSTANCE: Guid = jt_type(0x10dd_102a);
const RANGE_LOD: Guid = jt_type(0x10dd_104c);
const LOD: Guid = jt_type(0x10dd_102c);
const SWITCH: Guid = jt_type(0x10dd_10f3);
const TRI_STRIP_SET: Guid = jt_type(0x10dd_1077);
const MATERIAL: Guid = jt_type(0x10dd_1030);
const TRANSFORM: Guid = jt_type(0x10dd_1083);
const STRING: Guid = jt_type(0x10dd_106e);
const LATE_LOADED: Guid = Guid(
    0xe0b0_5be5,
    0xfbbd,
    0x11d1,
    [0xa3, 0xa7, 0x00, 0xaa, 0x00, 0xd1, 0x09, 0x54],
);
const PART: Guid = Guid(
    0xce35_7244,
    0x38fb,
    0x11d1,
    [0xa5, 0x06, 0x00, 0x60, 0x97, 0xbd, 0xc6, 0xe1],
);

#[derive(Clone, Copy, PartialEq)]
enum Kind {
    Group,
    Part,
    Instance,
    Lod,
    Switch,
    TriStrip,
    OtherShape,
    Other,
}

struct Node {
    kind: Kind,
    flags: u32,
    attrs: Vec<i32>,
    children: Vec<i32>,
    selected: i32,
}

enum Attr {
    Material { state: u8, rgb: [f32; 3] },
    Transform { state: u8, m: [f64; 16] },
}

#[derive(Default)]
struct Props {
    name: Option<String>,
    units: Option<String>,
    shape: Option<Guid>,
    xt: Option<Guid>,
}

enum Atom {
    Text(String),
    Segment(Guid),
}

/// An element of a list: its type, base type, object id and data.
struct Element<'a> {
    guid: Guid,
    base: u8,
    id: i32,
    data: &'a [u8],
}

/// The elements of a list up to its end marker.
fn elements<'a>(c: &mut Cur<'a>) -> Result<Vec<Element<'a>>, String> {
    let mut out = Vec::new();
    loop {
        let len = c.count(c.remaining())?;
        let start = c.o;
        let guid = c.guid()?;
        if guid == END {
            c.o = start + len;
            if c.o > c.b.len() {
                return Err(crate::file::early());
            }
            return Ok(out);
        }
        if len < 21 {
            return Err("corrupt scene graph element".into());
        }
        let base = c.u8()?;
        let id = c.i32()?;
        let data = c.bytes(len - 21)?;
        out.push(Element {
            guid,
            base,
            id,
            data,
        });
    }
}

/// Base node data: the node flags and attribute ids.
/// A version number: I16 in JT 9, U8 in JT 10.
fn ver(c: &mut Cur, v10: bool) -> Result<(), String> {
    if v10 {
        c.u8()?;
    } else {
        c.i16()?;
    }
    Ok(())
}

fn base_node(c: &mut Cur, v10: bool) -> Result<(u32, Vec<i32>), String> {
    ver(c, v10)?;
    let flags = c.u32()?;
    let n = c.count(c.remaining() / 4)?;
    let attrs = (0..n).map(|_| c.i32()).collect::<Result<_, _>>()?;
    Ok((flags, attrs))
}

fn node(e: &Element, big: bool, v10: bool) -> Result<Node, String> {
    let mut c = Cur::new(e.data, 0, big);
    let kind = match e.guid {
        INSTANCE => Kind::Instance,
        RANGE_LOD | LOD => Kind::Lod,
        SWITCH => Kind::Switch,
        TRI_STRIP_SET => Kind::TriStrip,
        PART => Kind::Part,
        _ if e.base == 2 => Kind::OtherShape,
        _ if e.base == 1 || e.guid == PARTITION => Kind::Group,
        _ => Kind::Other,
    };
    let (flags, attrs) = base_node(&mut c, v10)?;
    let mut children = Vec::new();
    let mut selected = -1;
    match kind {
        Kind::Group | Kind::Part | Kind::Lod | Kind::Switch => {
            ver(&mut c, v10)?;
            let n = c.count(c.remaining() / 4)?;
            children = (0..n).map(|_| c.i32()).collect::<Result<_, _>>()?;
            if kind == Kind::Switch {
                ver(&mut c, v10)?;
                selected = c.i32()?;
            }
        }
        Kind::Instance => {
            ver(&mut c, v10)?;
            children.push(c.i32()?);
        }
        _ => {}
    }
    Ok(Node {
        kind,
        flags,
        attrs,
        children,
        selected,
    })
}

fn attribute(e: &Element, big: bool, v10: bool) -> Result<Option<Attr>, String> {
    let mut c = Cur::new(e.data, 0, big);
    ver(&mut c, v10)?;
    let state = c.u8()?;
    let _inhibit = c.u32()?;
    if v10 {
        let _final = c.u32()?;
    }
    Ok(match e.guid {
        MATERIAL => {
            ver(&mut c, v10)?;
            let _flags = c.u16()?;
            let _ambient = c.bytes(16)?;
            let rgb = [c.f32()?, c.f32()?, c.f32()?];
            Some(Attr::Material { state, rgb })
        }
        TRANSFORM => {
            ver(&mut c, v10)?;
            let mask = c.u16()?;
            let n = mask.count_ones() as usize;
            // F64 when the data holds exactly that (JT 9 files; JT 10 files add 4 bytes after
            // the values), else F32 as the references specify
            let wide = c.remaining() == 8 * n || (v10 && c.remaining() == 8 * n + 4);
            let mut m = IDENTITY;
            for (i, v) in m.iter_mut().enumerate() {
                if mask & (0x8000 >> i) != 0 {
                    *v = if wide { c.f64()? } else { f64::from(c.f32()?) };
                }
            }
            Some(Attr::Transform { state, m })
        }
        _ => None,
    })
}

/// A property atom's value: its text, or the segment a late loaded atom names.
fn atom(e: &Element, big: bool, v10: bool) -> Result<Option<Atom>, String> {
    let mut c = Cur::new(e.data, 0, big);
    ver(&mut c, v10)?;
    let _state = c.u32()?;
    Ok(match e.guid {
        STRING => {
            ver(&mut c, v10)?;
            let n = c.count(c.remaining() / 2)?;
            let units = (0..n).map(|_| c.u16()).collect::<Result<Vec<_>, _>>()?;
            let s = String::from_utf16_lossy(&units);
            Some(Atom::Text(s.trim_end_matches('\0').to_string()))
        }
        LATE_LOADED => {
            ver(&mut c, v10)?;
            Some(Atom::Segment(c.guid()?))
        }
        _ => None,
    })
}

const IDENTITY: [f64; 16] = [
    1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0,
];

/// `a·b` of row-major 4×4 matrices (JT transforms points as rows: p' = p·A·M).
fn mul(a: &[f64; 16], b: &[f64; 16]) -> [f64; 16] {
    let mut r = [0.0; 16];
    for i in 0..4 {
        for j in 0..4 {
            r[i * 4 + j] = (0..4).map(|k| a[i * 4 + k] * b[k * 4 + j]).sum();
        }
    }
    r
}

/// Millimetres per unit of a JT_PROP_MEASUREMENT_UNITS value.
fn unit_mm(s: &str) -> Option<f64> {
    Some(match s.trim().to_ascii_lowercase().as_str() {
        "millimeters" | "millimetres" | "mm" => 1.0,
        "centimeters" | "centimetres" | "cm" => 10.0,
        "decimeters" | "decimetres" => 100.0,
        "meters" | "metres" | "m" => 1000.0,
        "kilometers" | "kilometres" => 1e6,
        "micrometers" | "micrometres" | "microns" => 1e-3,
        "inches" | "inch" | "in" => 25.4,
        "feet" | "foot" | "ft" => 304.8,
        "yards" | "yard" => 914.4,
        "miles" | "mile" => 1_609_344.0,
        "mils" | "mil" => 0.0254,
        _ => return None,
    })
}

/// A JT name without its ";version;id:" suffix and ".part" or ".asm" ending.
fn clean(name: &str) -> String {
    let n = name.split(';').next().unwrap_or(name).trim();
    let n = n
        .strip_suffix(".part")
        .or_else(|| n.strip_suffix(".asm"))
        .unwrap_or(n);
    n.to_string()
}

/// What a walk carries down the graph.
#[derive(Clone)]
struct State {
    m: [f64; 16],
    /// The same from the level it is in on down.
    here: [f64; 16],
    level: usize,
    /// Whether the node above is the instance the level is for.
    fresh: bool,
    m_final: bool,
    color: Option<[f32; 3]>,
    color_final: bool,
    /// The outermost unit on the path: the transforms convert every part into it.
    unit: Option<f64>,
    /// The innermost unit: the part's own.
    local_unit: Option<f64>,
    name: String,
    part: usize,
    /// The XT B-Rep segment of the part being walked, and that part's visit.
    xt: Option<Guid>,
    xt_owner: usize,
}

/// A shape node reached by the walk.
struct Placed {
    segment: Guid,
    state: State,
}

/// A product of the graph where the walk meets it: a part or an assembly.
#[derive(Default)]
struct Level {
    name: String,
    /// The products in it, the names of the occurrences and where they are.
    kids: Vec<(usize, String, [f64; 16])>,
}

struct Graph {
    levels: Vec<Level>,
    nodes: HashMap<i32, Node>,
    attrs: HashMap<i32, Attr>,
    props: HashMap<i32, Props>,
    placed: Vec<Placed>,
    parts: usize,
    other_shapes: usize,
    unknown_units: Vec<String>,
    stack: Vec<i32>,
}

const MAX_DEPTH: usize = 512;
const MAX_PLACED: usize = 1 << 20;

impl Graph {
    fn walk(&mut self, id: i32, mut st: State) -> Result<(), String> {
        if self.stack.len() > MAX_DEPTH {
            return Err("the scene graph is too deep (corrupt)".into());
        }
        if self.stack.contains(&id) {
            return Err("the scene graph has a cycle (corrupt)".into());
        }
        let Some(node) = self.nodes.get(&id) else {
            return Ok(());
        };
        if node.flags & 1 != 0 {
            return Ok(());
        }
        if let Some(p) = self.props.get(&id) {
            if let Some(f) = p.units.as_deref().and_then(unit_mm) {
                st.local_unit = Some(f);
            }
            if st.unit.is_none() {
                if let Some(u) = &p.units {
                    match unit_mm(u) {
                        Some(f) => st.unit = Some(f),
                        None if !self.unknown_units.contains(u) => {
                            self.unknown_units.push(u.clone())
                        }
                        None => {}
                    }
                }
            }
            if let Some(n) = p.name.as_deref().filter(|n| !n.trim().is_empty()) {
                st.name = clean(n);
            }
        }
        // an instance is a product in the one above, and so is a part without one
        let named = self.props.get(&id).and_then(|p| p.name.as_deref());
        let named = named.map(clean).filter(|n| !n.is_empty());
        let opens = node.kind == Kind::Instance || (node.kind == Kind::Part && !st.fresh);
        if let (true, Some(n)) = (st.fresh, &named) {
            // (the name of what the instance is of, its own being the occurrence's)
            self.levels[st.level].name.clone_from(n);
        }
        for a in &node.attrs {
            // state flags: 1 final (descendants keep this value), 2 forced (overrides an
            // ancestor's final), 4 ignored
            let applies = |state: u8, fin: bool| state & 4 == 0 && (!fin || state & 2 != 0);
            match self.attrs.get(a) {
                Some(Attr::Material { state, rgb }) if applies(*state, st.color_final) => {
                    st.color = Some(*rgb);
                    st.color_final |= state & 1 != 0;
                }
                Some(Attr::Transform { state, m }) if applies(*state, st.m_final) => {
                    st.m = mul(m, &st.m);
                    st.here = mul(m, &st.here);
                    st.m_final |= state & 1 != 0;
                }
                _ => {}
            }
        }
        if opens {
            if self.levels.len() >= MAX_PLACED {
                return Err("too many instances".into());
            }
            self.levels.push(Level {
                name: named.clone().unwrap_or_default(),
                ..Default::default()
            });
            let new = self.levels.len() - 1;
            let own = named.filter(|_| node.kind == Kind::Instance);
            let kid = (new, own.unwrap_or_default(), st.here);
            self.levels[st.level].kids.push(kid);
            st.level = new;
            st.here = IDENTITY;
        }
        st.fresh = node.kind == Kind::Instance;
        let children: Vec<i32> = match node.kind {
            Kind::Lod => node.children.iter().take(1).copied().collect(),
            Kind::Switch => usize::try_from(node.selected)
                .ok()
                .and_then(|s| node.children.get(s))
                .into_iter()
                .copied()
                .collect(),
            _ => node.children.clone(),
        };
        match node.kind {
            // each part or instance visit is a body of its own (assemblies need not have
            // part nodes)
            Kind::Part | Kind::Instance => {
                self.parts += 1;
                st.part = self.parts;
                if node.kind == Kind::Part {
                    st.xt = self.props.get(&id).and_then(|p| p.xt);
                    st.xt_owner = self.parts;
                }
            }
            Kind::TriStrip => {
                if let Some(segment) = self.props.get(&id).and_then(|p| p.shape) {
                    if self.placed.len() >= MAX_PLACED {
                        return Err("too many shape instances".into());
                    }
                    self.placed.push(Placed {
                        segment,
                        state: st.clone(),
                    });
                }
            }
            Kind::OtherShape => self.other_shapes += 1,
            _ => {}
        }
        self.stack.push(id);
        for ch in children {
            self.walk(ch, st.clone())?;
        }
        self.stack.pop();
        Ok(())
    }
}

/// Reads the scene graph and the shapes it places.
pub(crate) fn model(f: &JtFile) -> Result<JtModel, String> {
    let lsg = f
        .entries
        .iter()
        .find(|e| e.kind == 1)
        .ok_or("the file has no scene graph (LSG) segment")?;
    let data = f.payload(lsg)?;
    let mut c = Cur::new(&data, 0, f.big);
    let graph = elements(&mut c)?;
    let atoms = elements(&mut c)?;
    let mut g = Graph {
        nodes: HashMap::new(),
        attrs: HashMap::new(),
        props: HashMap::new(),
        levels: vec![Level::default()],
        placed: Vec::new(),
        parts: 0,
        other_shapes: 0,
        unknown_units: Vec::new(),
        stack: Vec::new(),
    };
    let mut root = None;
    for e in &graph {
        if e.base == 3 {
            if let Some(a) = attribute(e, f.big, f.v10)? {
                g.attrs.insert(e.id, a);
            }
        } else if e.base <= 2 || e.guid == PARTITION {
            if root.is_none() {
                root = Some(e.id);
            }
            g.nodes.insert(e.id, node(e, f.big, f.v10)?);
        }
    }
    let mut values = HashMap::new();
    for e in &atoms {
        if let Some(a) = atom(e, f.big, f.v10)? {
            values.insert(e.id, a);
        }
    }
    // the property table: per node, pairs of key and value atoms
    let _version = c.i16()?;
    let n = c.count(c.remaining() / 8)?;
    for _ in 0..n {
        let id = c.i32()?;
        let p = g.props.entry(id).or_default();
        loop {
            let key = c.i32()?;
            if key == 0 {
                break;
            }
            let value = c.i32()?;
            let Some(Atom::Text(key)) = values.get(&key) else {
                continue;
            };
            match (key.as_str(), values.get(&value)) {
                ("JT_PROP_NAME", Some(Atom::Text(v))) => p.name = Some(v.clone()),
                ("JT_PROP_MEASUREMENT_UNITS", Some(Atom::Text(v))) => p.units = Some(v.clone()),
                ("JT_LLPROP_SHAPEIMPL", Some(Atom::Segment(s))) => p.shape = Some(*s),
                ("JT_LLPROP_XTBREP", Some(Atom::Segment(s))) => p.xt = Some(*s),
                _ => {}
            }
        }
    }
    let root = root.ok_or("the scene graph is empty")?;
    g.walk(
        root,
        State {
            m: IDENTITY,
            here: IDENTITY,
            level: 0,
            // (the name of the root is the file's)
            fresh: true,
            m_final: false,
            color: None,
            color_final: false,
            unit: None,
            local_unit: None,
            name: String::new(),
            part: 0,
            xt: None,
            xt_owner: 0,
        },
    )?;
    let mut notes = vec![f.version.clone()];
    let assumed = g.placed.iter().any(|p| p.state.unit.is_none());
    if assumed {
        notes.push("units not given: metres assumed".into());
    }
    if !g.unknown_units.is_empty() {
        notes.push(format!("unknown units {:?}", g.unknown_units));
    }
    if g.other_shapes > 0 {
        notes.push(format!(
            "{} shapes other than triangles (lines, points, primitives) skipped",
            g.other_shapes
        ));
    }
    let (parts, settled) = settled(f, g, &mut notes)?;
    let Settled { placed, tree, .. } = settled;
    Ok(JtModel {
        parts,
        placed,
        tree,
        notes,
    })
}

/// A shape in its product, to tell the same ones by: the segments of its triangles and of its
/// part's exact body, its place, colour and units, and which of the parts of the product it is
/// of.
type Same = (
    Guid,
    Option<Guid>,
    [i64; 12],
    Option<[u32; 3]>,
    [u64; 2],
    usize,
);
/// The products in a product, likewise.
type Within = Vec<(usize, String, [i64; 12])>;

/// The parts of the graph and how they are nested: products that are the same (each instance
/// of a part may come with nodes of its own) are read once.
fn settled(
    f: &JtFile,
    mut g: Graph,
    notes: &mut Vec<String>,
) -> Result<(Vec<JtPart>, Settled), String> {
    let unit = g.placed.first().and_then(|p| p.state.unit);
    if g.placed.iter().any(|p| p.state.unit != unit) {
        // branches of several units: what is above them has none, so all goes in one
        g.levels = vec![Level::default()];
        for p in &mut g.placed {
            p.state.here = p.state.m;
            p.state.level = 0;
        }
    }
    let mm = unit.unwrap_or(1000.0);
    let place = |m: &[f64; 16]| affine(m, mm).key();
    let mut shapes: Vec<Vec<usize>> = vec![Vec::new(); g.levels.len()];
    for (i, p) in g.placed.iter().enumerate() {
        shapes[p.state.level].push(i);
    }
    // (what is in a level comes after it)
    let mut same: HashMap<(String, Vec<Same>, Within), usize> = HashMap::new();
    let mut to: Vec<usize> = (0..g.levels.len()).collect();
    for (k, level) in g.levels.iter().enumerate().rev() {
        let first = shapes[k].first().map_or(0, |&i| g.placed[i].state.part);
        let own = shapes[k].iter().map(|&i| {
            let Placed { segment, state: s } = &g.placed[i];
            (
                *segment,
                s.xt,
                place(&s.here),
                s.color.map(|c| c.map(f32::to_bits)),
                [s.unit, s.local_unit].map(|u| u.unwrap_or(0.0).to_bits()),
                s.part - first,
            )
        });
        let kids = level.kids.iter();
        let kids = kids.map(|(i, name, m)| (to[*i], name.clone(), place(m)));
        let key = (level.name.clone(), own.collect(), kids.collect());
        to[k] = *same.entry(key).or_insert(k);
    }
    let kept = g
        .placed
        .iter()
        .filter(|p| to[p.state.level] == p.state.level);
    let (parts, of) = build(f, kept, notes)?;
    let products = g.levels.iter().enumerate().map(|(k, l)| {
        let own = of.iter().enumerate().filter(|(_, l)| **l == k);
        let kids = l.kids.iter();
        Nested {
            name: l.name.clone(),
            parts: own.map(|(i, _)| (i, Affine::IDENTITY)).collect(),
            kids: kids
                .map(|(i, name, m)| {
                    // (one named as what it is of has no name of its own)
                    let own = *name != g.levels[*i].name;
                    let name = if own { name.clone() } else { String::new() };
                    (to[*i], name, affine(m, mm))
                })
                .collect(),
        }
    });
    let nest = Nest {
        products: products.collect(),
        roots: vec![0],
    };
    let settled = nest.settle().ok_or("the assemblies hold too many parts")?;
    let put = |&(i, a): &(usize, Affine)| {
        let p: &JtPart = &parts[i];
        let brep = p.brep.as_ref();
        JtPart {
            name: p.name.clone(),
            mesh: a.mesh(&p.mesh),
            brep: brep.and_then(|b| a.part(b)),
            color: p.color,
        }
    };
    let parts = settled.parts.iter().map(put).collect();
    Ok((parts, settled))
}

/// A transform of the file (its rows act on points: p' = p·M) with lengths in millimetres.
fn affine(m: &[f64; 16], mm: f64) -> Affine {
    let mut a = Affine::IDENTITY;
    for (i, row) in a.m.iter_mut().enumerate() {
        for (j, v) in row.iter_mut().enumerate() {
            *v = m[j * 4 + i];
        }
    }
    a.t = Vec3::new(m[12], m[13], m[14]) * mm;
    a
}

/// Decodes each shape segment once and gathers the shapes into parts, in the frames of their
/// products: one per part and colour. Gives the level of each with it.
fn build<'a>(
    f: &JtFile,
    placed: impl Iterator<Item = &'a Placed>,
    notes: &mut Vec<String>,
) -> Result<(Vec<JtPart>, Vec<usize>), String> {
    let mut of: Vec<usize> = Vec::new();
    let mut shapes: HashMap<Guid, Result<Shape, String>> = HashMap::new();
    let mut parts: Vec<JtPart> = Vec::new();
    let mut index: HashMap<(usize, Option<[u32; 3]>), usize> = HashMap::new();
    let mut failed = 0;
    let mut first_error = None;
    let mut breps: HashMap<Guid, Result<Option<nurbix_brep::Part>, String>> = HashMap::new();
    let mut tried: Vec<usize> = Vec::new();
    let (mut exact, mut unplaced, mut xt_failed, mut open) = (0, 0, 0, 0);
    let mut first_xt_error: Option<String> = None;
    for p in placed {
        let shape = shapes.entry(p.segment).or_insert_with(|| {
            let e = f
                .find(p.segment)
                .ok_or_else(|| "a shape segment is missing from the file".to_string())?;
            let data = f.payload(e)?;
            shape::tri_strip_lod(&data, f.big, f.v10)
        });
        let shape = match shape {
            Ok(s) => s,
            Err(e) => {
                failed += 1;
                first_error.get_or_insert_with(|| e.clone());
                continue;
            }
        };
        let mesh = place(shape, &p.state);
        if mesh.triangles.is_empty() {
            continue;
        }
        // a part instance with an exact B-Rep is one body, whatever colours its shapes have
        let brep_key = (p.state.xt_owner, None);
        if let Some(&i) = index.get(&brep_key) {
            parts[i].mesh.append(&mesh);
            continue;
        }
        if let Some(seg) = p.state.xt {
            if !tried.contains(&p.state.xt_owner) {
                tried.push(p.state.xt_owner);
                let xt = breps.entry(seg).or_insert_with(|| xt_part(f, seg));
                match xt
                    .as_ref()
                    .map(|b| b.as_ref().map(|b| place_brep(b, &p.state)))
                {
                    Ok(Some(Some(b))) if !closes(&b) => open += 1,
                    Ok(Some(Some(b))) => {
                        index.insert(brep_key, parts.len());
                        of.push(p.state.level);
                        parts.push(JtPart {
                            name: p.state.name.clone(),
                            mesh,
                            color: b.color.or(p.state.color),
                            brep: Some(b),
                        });
                        exact += 1;
                        continue;
                    }
                    Ok(Some(None)) => unplaced += 1,
                    Ok(None) => {}
                    Err(e) => {
                        xt_failed += 1;
                        first_xt_error.get_or_insert_with(|| e.clone());
                    }
                }
            }
        }
        let key = (p.state.part, p.state.color.map(|c| c.map(f32::to_bits)));
        match index.get(&key) {
            Some(&i) => parts[i].mesh.append(&mesh),
            None => {
                index.insert(key, parts.len());
                of.push(p.state.level);
                parts.push(JtPart {
                    name: p.state.name.clone(),
                    mesh,
                    brep: None,
                    color: p.state.color,
                });
            }
        }
    }
    if let Some(e) = first_error {
        if parts.is_empty() {
            return Err(e);
        }
        notes.push(format!("{failed} shapes not read (first: {e})"));
    }
    if exact > 0 {
        notes.push(format!(
            "{exact} parts as exact B-Rep (Parasolid XT in the file)"
        ));
    }
    if unplaced > 0 {
        notes.push(format!(
            "{unplaced} B-Rep parts mirrored or unequally scaled: kept as triangles"
        ));
    }
    if open > 0 {
        notes.push(format!(
            "{open} B-Rep parts do not close when tessellated: kept as triangles"
        ));
    }
    if let Some(e) = first_xt_error {
        notes.push(format!(
            "{xt_failed} B-Rep parts not read (first: {e}): kept as triangles"
        ));
    }
    Ok((parts, of))
}

/// The exact body of an XT B-Rep segment (in millimetres, as nurbix-xt gives it): the
/// Parasolid data follows the segment's element header.
fn xt_part(f: &JtFile, seg: Guid) -> Result<Option<nurbix_brep::Part>, String> {
    let e = f
        .find(seg)
        .ok_or_else(|| "a B-Rep segment is missing from the file".to_string())?;
    let data = f.payload(e)?;
    // some segments are empty (a part without solid geometry)
    let Some(at) = data
        .windows(4)
        .position(|w| w == b"PS\0\0" || w == b"PS\0\x01")
    else {
        return Ok(None);
    };
    let model = nurbix_xt::read_xt(&data[at..])?;
    let mut parts = model.bodies().into_iter();
    let first = parts.next().ok_or("a B-Rep segment without bodies")?;
    // several bodies of one part: one solid list
    let mut part = first.part;
    for p in parts {
        part.faces.extend(p.part.faces);
    }
    Ok(Some(part))
}

/// Whether a placed body closes when tessellated as the app shows it: one that does not
/// (tolerant vertices the reader cannot honour) would replace closed triangles with an open
/// solid.
fn closes(part: &nurbix_brep::Part) -> bool {
    let params = nurbix_brep::TessParams::for_part(part);
    let (mut mesh, report) = nurbix_brep::tessellate_part(part, &params);
    let diag = mesh
        .bounds()
        .map_or(1.0, |(a, b)| (b - a).length().max(1e-9));
    mesh.weld(diag * 1e-6);
    report.failures.is_empty() && mesh.is_watertight()
}

/// A B-Rep at a shape's place in its product, when the placement is a similarity (rotation, equal scaling,
/// translation): the part's unit to the root's through the JT transform.
fn place_brep(b: &nurbix_brep::Part, st: &State) -> Option<nurbix_brep::Part> {
    let m = &st.here;
    let root = st.unit.unwrap_or(1000.0);
    let local = st.local_unit.unwrap_or(1000.0);
    let k = root / local;
    // rows act on points (p' = p·M); as a column map the linear part is the transpose
    let mut a = [[0.0; 3]; 3];
    for (i, row) in a.iter_mut().enumerate() {
        for (j, v) in row.iter_mut().enumerate() {
            *v = k * m[j * 4 + i];
        }
    }
    let det = a[0][0] * (a[1][1] * a[2][2] - a[1][2] * a[2][1])
        - a[0][1] * (a[1][0] * a[2][2] - a[1][2] * a[2][0])
        + a[0][2] * (a[1][0] * a[2][1] - a[1][1] * a[2][0]);
    if det <= 0.0 {
        return None;
    }
    let s = det.cbrt();
    let r = a.map(|row| row.map(|v| v / s));
    for i in 0..3 {
        for j in 0..3 {
            let d: f64 = (0..3).map(|k| r[i][k] * r[j][k]).sum();
            if (d - if i == j { 1.0 } else { 0.0 }).abs() > 1e-6 {
                return None;
            }
        }
    }
    let x = Xform {
        r,
        t: Vec3::new(m[12], m[13], m[14]) * root,
        s,
    };
    Some(b.transformed(&x))
}

/// A shape's triangles in millimetres at its place in its product: a vertex per position and normal pair.
fn place(s: &Shape, st: &State) -> TriMesh {
    let m = &st.here;
    let unit = st.unit.unwrap_or(1000.0);
    let det = m[0] * (m[5] * m[10] - m[6] * m[9]) - m[1] * (m[4] * m[10] - m[6] * m[8])
        + m[2] * (m[4] * m[9] - m[5] * m[8]);
    // normals go by the cofactors of the linear part, turned with the sign of its determinant
    let cof = [
        m[5] * m[10] - m[6] * m[9],
        m[6] * m[8] - m[4] * m[10],
        m[4] * m[9] - m[5] * m[8],
        m[2] * m[9] - m[1] * m[10],
        m[0] * m[10] - m[2] * m[8],
        m[1] * m[8] - m[0] * m[9],
        m[1] * m[6] - m[2] * m[5],
        m[2] * m[4] - m[0] * m[6],
        m[0] * m[5] - m[1] * m[4],
    ];
    let sign = if det < 0.0 { -1.0 } else { 1.0 };
    let point = |p: [f32; 3]| {
        let [x, y, z] = p.map(f64::from);
        Vec3::new(
            (x * m[0] + y * m[4] + z * m[8] + m[12]) * unit,
            (x * m[1] + y * m[5] + z * m[9] + m[13]) * unit,
            (x * m[2] + y * m[6] + z * m[10] + m[14]) * unit,
        )
    };
    let normal = |n: [f32; 3]| {
        let [x, y, z] = n.map(f64::from);
        // n' = n·C: C = det·(L⁻¹)ᵀ is the cofactor matrix of the linear part L, row-major
        let v = Vec3::new(
            x * cof[0] + y * cof[3] + z * cof[6],
            x * cof[1] + y * cof[4] + z * cof[7],
            x * cof[2] + y * cof[5] + z * cof[8],
        ) * sign;
        let l = v.length();
        if l > 0.0 {
            v / l
        } else {
            v
        }
    };
    let mut mesh = TriMesh::default();
    let mut map: HashMap<Corner, u32> = HashMap::new();
    let normals = s.normals.as_ref();
    let mut all_normals = normals.is_some();
    for t in &s.triangles {
        let mut tri = [0u32; 3];
        for (k, &(v, a)) in t.iter().enumerate() {
            tri[k] = *map.entry((v, a)).or_insert_with(|| {
                mesh.vertices.push(point(s.positions[v as usize]));
                match (normals, a) {
                    (Some(n), Some(a)) => mesh.normals.push(normal(n[a as usize])),
                    _ => all_normals = false,
                }
                (mesh.vertices.len() - 1) as u32
            });
        }
        if det < 0.0 {
            tri.swap(1, 2);
        }
        mesh.triangles.push(tri);
    }
    if !all_normals {
        mesh.compute_normals();
    }
    mesh
}

#[cfg(test)]
mod place_tests {
    use super::*;

    /// One triangle with its normal at every corner, in the plane x = z.
    fn tilted() -> Shape {
        let n = std::f32::consts::FRAC_1_SQRT_2;
        Shape {
            positions: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 1.0], [0.0, 1.0, 0.0]],
            normals: Some(vec![[-n, 0.0, n]]),
            triangles: vec![[(0, Some(0)), (1, Some(0)), (2, Some(0))]],
        }
    }

    fn state(m: [f64; 16]) -> State {
        State {
            m,
            here: m,
            level: 0,
            fresh: false,
            m_final: false,
            color: None,
            color_final: false,
            unit: Some(1.0),
            local_unit: Some(1.0),
            name: String::new(),
            part: 0,
            xt: None,
            xt_owner: 0,
        }
    }

    /// The face normal and the vertex normals of the placed triangle agree.
    fn agrees(m: [f64; 16]) -> TriMesh {
        let mesh = place(&tilted(), &state(m));
        let f = mesh.face_normal(0).unwrap();
        for n in &mesh.normals {
            assert!((n.length() - 1.0).abs() < 1e-9);
            assert!(n.dot(f) > 1.0 - 1e-6, "{n:?} against {f:?}");
        }
        mesh
    }

    #[test]
    fn normals_follow_rotation_scaling_and_mirroring() {
        // a quarter turn about x (rows: p' = p·M), a non-uniform scale, and their product
        let rot = [
            1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, -1.0, 0.0, 0.0, 5.0, 6.0, 7.0, 1.0,
        ];
        let scale = [
            2.0, 0.0, 0.0, 0.0, 0.0, 3.0, 0.0, 0.0, 0.0, 0.0, 0.5, 0.0, 0.0, 0.0, 0.0, 1.0,
        ];
        agrees(rot);
        agrees(scale);
        agrees(mul(&scale, &rot));
        let placed = place(&tilted(), &state(rot));
        let p = placed.vertices[1];
        assert!(
            (p.x - 6.0).abs() < 1e-12 && (p.y - 5.0).abs() < 1e-12 && (p.z - 7.0).abs() < 1e-12
        );
        // a mirror turns the triangle over, so its winding is flipped to keep it outward
        let mirror = [
            1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0, 1.0,
        ];
        let m = agrees(mirror);
        assert_eq!(m.triangles[0], [0, 2, 1]);
        agrees(mul(&mirror, &mul(&scale, &rot)));
    }

    #[test]
    fn a_brep_lands_where_its_triangles_do() {
        // a part in inches (its B-Rep in millimetres, as XT gives it) turned and moved in a
        // metre assembly: the B-Rep corners and the triangles' corners must coincide
        let rot = [
            0.0, 1.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.5, 0.25, 0.125, 1.0,
        ];
        let mut st = state(mul(
            &[
                0.0254, 0.0, 0.0, 0.0, 0.0, 0.0254, 0.0, 0.0, 0.0, 0.0, 0.0254, 0.0, 0.0, 0.0, 0.0,
                1.0,
            ],
            &rot,
        ));
        st.unit = Some(1000.0);
        st.local_unit = Some(25.4);
        let brep = nurbix_brep::primitives::box_part(25.4, 50.8, 76.2);
        let placed = place_brep(&brep, &st).unwrap();
        // the same box as triangles in inches: corners 0..1, 0..2, 0..3
        let corner = Shape {
            positions: vec![[0.0, 0.0, 0.0], [1.0, 2.0, 3.0], [1.0, 0.0, 0.0]],
            normals: None,
            triangles: vec![[(0, None), (1, None), (2, None)]],
        };
        let m = place(&corner, &st);
        let (lo, hi) = placed.bounds().unwrap();
        let (a, b) = (m.vertices[0], m.vertices[1]);
        let mlo = Vec3::new(a.x.min(b.x), a.y.min(b.y), a.z.min(b.z));
        let mhi = Vec3::new(a.x.max(b.x), a.y.max(b.y), a.z.max(b.z));
        assert!(
            (lo - mlo).length() < 1e-9 && (hi - mhi).length() < 1e-9,
            "{lo:?} {hi:?} vs {mlo:?} {mhi:?}"
        );
        // a mirror cannot place a B-Rep
        let mut mirrored = st.clone();
        mirrored.here[10] = -mirrored.here[10];
        assert!(place_brep(&brep, &mirrored).is_none());
    }
}
