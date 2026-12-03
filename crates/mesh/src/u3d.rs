//! U3D (ECMA-363, 4th edition), the 3D format of PDF 3D annotations. Each part becomes a model
//! node with a shading modifier (one node modifier chain), a CLOD mesh whose base mesh is the
//! whole mesh (minimum resolution = maximum, so no resolution updates; one model resource
//! chain), and a lit texture shader with a material in the part's colour. Every block goes
//! through the standard's arithmetic coder (clause 10; the coder of Annex A and the reference
//! implementation): the base mesh's shading ids and corner indices are its only compressed
//! values, everything else is coded as plain bytes, which leaves it byte for byte as written.

use crate::TriMesh;
use nurbix_nurbs::Vec3;
use std::collections::HashMap;

/// Contexts below this are adaptive; `STATIC_FULL + r` is the static context of the values
/// `0..r`.
const STATIC_FULL: u32 = 0x400;
/// Static contexts from here on (ranges over 0x3FFE) are written uncompressed.
const MAX_RANGE: u32 = STATIC_FULL + 0x3FFF;
/// The static context of a plain byte.
const CONTEXT8: u32 = 0;
/// The adaptive context of the base mesh's shading ids (`cShading`).
const SHADING: u32 = 1;
/// A histogram is halved when it holds this many occurrences.
const ELEPHANT: u16 = 0x1FFF;
const MAX_SYMBOL: u32 = 0xFFFF;
const HALF: u32 = 0x8000;
const QUARTER: u32 = 0x4000;

const FILE_HEADER: u32 = 0x0044_3355;
const MODIFIER_CHAIN: u32 = 0xFFFF_FF14;
const MODEL_NODE: u32 = 0xFFFF_FF22;
const CLOD_MESH: u32 = 0xFFFF_FF31;
const CLOD_BASE_MESH: u32 = 0xFFFF_FF3B;
const SHADING_MODIFIER: u32 = 0xFFFF_FF45;
const LIT_TEXTURE_SHADER: u32 = 0xFFFF_FF53;
const MATERIAL: u32 = 0xFFFF_FF54;

/// The adaptive histograms of one block (Annex A.3.3): per context the count of each symbol
/// and, at each symbol, the count of it and every larger one. Symbol 0 is the escape.
#[derive(Default)]
struct Contexts {
    counts: HashMap<u32, (Vec<u16>, Vec<u16>)>,
}

impl Contexts {
    fn adaptive(ctx: u32) -> bool {
        ctx != CONTEXT8 && ctx < STATIC_FULL
    }

    fn total(&self, ctx: u32) -> u32 {
        if Self::adaptive(ctx) {
            self.counts.get(&ctx).map_or(1, |(_, c)| u32::from(c[0]))
        } else if ctx == CONTEXT8 {
            256
        } else {
            ctx - STATIC_FULL
        }
    }

    /// The occurrences of the symbols below `sym`.
    fn below(&self, ctx: u32, sym: u32) -> u32 {
        if !Self::adaptive(ctx) {
            return sym - 1;
        }
        self.counts.get(&ctx).map_or(0, |(_, c)| {
            u32::from(c[0] - c.get(sym as usize).copied().unwrap_or(0))
        })
    }

    fn frequency(&self, ctx: u32, sym: u32) -> u32 {
        if !Self::adaptive(ctx) {
            return 1;
        }
        match self.counts.get(&ctx) {
            None => u32::from(sym == 0),
            Some((s, _)) => s.get(sym as usize).map_or(0, |&n| u32::from(n)),
        }
    }

    fn add(&mut self, ctx: u32, sym: u32) {
        if !Self::adaptive(ctx) || sym > MAX_SYMBOL {
            return;
        }
        let (s, c) = self.counts.entry(ctx).or_insert_with(|| (vec![1], vec![1]));
        if c[0] >= ELEPHANT {
            let mut acc = 0;
            for i in (0..s.len()).rev() {
                s[i] >>= 1;
                acc += s[i];
                c[i] = acc;
            }
            // the escape stays possible
            s[0] += 1;
            c[0] += 1;
        }
        let sym = sym as usize;
        if sym >= s.len() {
            s.resize(sym + 1, 0);
            c.resize(sym + 1, 0);
        }
        s[sym] += 1;
        for n in &mut c[..=sym] {
            *n += 1;
        }
    }
}

/// The bit encoder of one block (clause 10.4).
struct Writer {
    bytes: Vec<u8>,
    bits: usize,
    high: u32,
    low: u32,
    underflow: u32,
    compressed: bool,
    contexts: Contexts,
}

impl Writer {
    fn new() -> Writer {
        Writer {
            bytes: Vec::new(),
            bits: 0,
            high: 0xFFFF,
            low: 0,
            underflow: 0,
            compressed: false,
            contexts: Contexts::default(),
        }
    }

    /// Appends a bit, least significant bit of each byte first.
    fn bit(&mut self, b: u32) {
        if self.bits.is_multiple_of(8) {
            self.bytes.push(0);
        }
        if b & 1 == 1 {
            *self.bytes.last_mut().unwrap() |= 1 << (self.bits % 8);
        }
        self.bits += 1;
    }

    /// Codes `value` in `ctx`; true when it has not been seen there and the escape was
    /// written instead.
    fn symbol(&mut self, ctx: u32, value: u32) -> bool {
        let mut sym = value + 1;
        let total = self.contexts.total(ctx);
        let mut below = self.contexts.below(ctx, sym);
        let mut freq = self.contexts.frequency(ctx, sym);
        if freq == 0 {
            sym = 0;
            below = self.contexts.below(ctx, 0);
            freq = self.contexts.frequency(ctx, 0);
        }
        let range = self.high + 1 - self.low;
        self.high = self.low + range * (below + freq) / total - 1;
        self.low += range * below / total;
        self.contexts.add(ctx, sym);
        while self.high & HALF == self.low & HALF {
            let bit = self.low >> 15;
            self.high = ((self.high & !HALF) << 1) | 1;
            self.bit(bit);
            while self.underflow > 0 {
                self.underflow -= 1;
                self.bit(!bit & 1);
            }
            self.low = (self.low & !HALF) << 1;
        }
        while self.high & QUARTER == 0 && self.low & QUARTER == QUARTER {
            self.high = ((self.high & !HALF) << 1) | HALF | 1;
            self.low = (self.low << 1) & !HALF;
            self.underflow += 1;
        }
        sym == 0
    }

    fn u8(&mut self, v: u8) {
        self.symbol(CONTEXT8, u32::from(v.reverse_bits()));
    }

    fn u16(&mut self, v: u16) {
        for b in v.to_le_bytes() {
            self.u8(b);
        }
    }

    fn u32(&mut self, v: u32) {
        for b in v.to_le_bytes() {
            self.u8(b);
        }
    }

    fn u64(&mut self, v: u64) {
        for b in v.to_le_bytes() {
            self.u8(b);
        }
    }

    fn f32(&mut self, v: f32) {
        self.u32(v.to_bits());
    }

    fn string(&mut self, s: &str) {
        let b = &s.as_bytes()[..s.len().min(0xFFFF)];
        self.u16(b.len() as u16);
        for &c in b {
            self.u8(c);
        }
    }

    fn compressed_u32(&mut self, ctx: u32, v: u32) {
        self.compressed = true;
        if ctx != CONTEXT8 && ctx < MAX_RANGE {
            if self.symbol(ctx, v) {
                self.u32(v);
                self.contexts.add(ctx, v + 1);
            }
        } else {
            self.u32(v);
        }
    }

    /// The coded bytes; a coder that wrote compressed values is flushed with a zero U32.
    fn finish(mut self) -> Vec<u8> {
        if self.compressed {
            self.u32(0);
        }
        self.bytes
    }
}

/// A block: type, data size, no meta data, data padded to four bytes.
fn block(kind: u32, data: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(data.len() + 15);
    for v in [kind, data.len() as u32, 0] {
        out.extend_from_slice(&v.to_le_bytes());
    }
    out.extend_from_slice(data);
    while !out.len().is_multiple_of(4) {
        out.push(0);
    }
    out
}

/// A modifier chain block holding `blocks` (`kind` 0 for a node chain, 1 for a model resource
/// chain), named like each of them.
fn chain(name: &str, kind: u32, blocks: &[Vec<u8>]) -> Vec<u8> {
    let mut w = Writer::new();
    w.string(name);
    w.u32(kind);
    w.u32(0); // no bounds given
    let mut data = w.finish();
    while !data.len().is_multiple_of(4) {
        data.push(0);
    }
    data.extend_from_slice(&(blocks.len() as u32).to_le_bytes());
    for b in blocks {
        data.extend_from_slice(b);
    }
    block(MODIFIER_CHAIN, &data)
}

/// One part of the scene: a mesh in world coordinates and its colour.
pub struct Part<'a> {
    pub name: &'a str,
    pub mesh: &'a TriMesh,
    /// The colour as shown (0..1).
    pub color: [f32; 3],
}

/// A mesh as U3D keeps it: positions, normals and faces with a shading id and, at each corner,
/// a position and a normal index.
#[derive(Clone, Debug, PartialEq)]
pub struct Mesh {
    pub positions: Vec<[f32; 3]>,
    pub normals: Vec<[f32; 3]>,
    pub faces: Vec<Face>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Face {
    pub shading: u32,
    pub positions: [u32; 3],
    pub normals: [u32; 3],
}

impl Mesh {
    /// `m` with its vertex normals, or one normal per triangle when it has none.
    pub fn of(m: &TriMesh) -> Mesh {
        let positions = m
            .vertices
            .iter()
            .map(|v| [v.x as f32, v.y as f32, v.z as f32])
            .collect();
        let smooth = m.normals.len() == m.vertices.len();
        let normals: Vec<[f32; 3]> = if smooth {
            m.normals.iter().map(|n| unit(*n)).collect()
        } else {
            (0..m.triangles.len())
                .map(|t| {
                    let [a, b, c] = m.triangle_vertices(t);
                    unit((b - a).cross(c - a))
                })
                .collect()
        };
        let faces = m
            .triangles
            .iter()
            .enumerate()
            .map(|(i, &t)| Face {
                shading: 0,
                positions: t,
                normals: if smooth { t } else { [i as u32; 3] },
            })
            .collect();
        Mesh {
            positions,
            normals,
            faces,
        }
    }

    /// The radius of the sphere about the box centre holding every position.
    fn radius(&self) -> f32 {
        let mut lo = [f32::MAX; 3];
        let mut hi = [f32::MIN; 3];
        for p in &self.positions {
            for k in 0..3 {
                lo[k] = lo[k].min(p[k]);
                hi[k] = hi[k].max(p[k]);
            }
        }
        let d: f32 = (0..3).map(|k| (hi[k] - lo[k]).max(0.0).powi(2)).sum();
        d.sqrt() / 2.0
    }
}

fn unit(n: Vec3) -> [f32; 3] {
    let l = n.length();
    if l > 0.0 {
        [(n.x / l) as f32, (n.y / l) as f32, (n.z / l) as f32]
    } else {
        [0.0, 0.0, 1.0]
    }
}

/// The CLOD mesh declaration of `m` (one shading description, no textures, no bones).
fn mesh_declaration(name: &str, m: &Mesh) -> Vec<u8> {
    let mut w = Writer::new();
    w.string(name);
    w.u32(0); // chain index
    w.u32(0); // normals at each corner
    w.u32(m.faces.len() as u32);
    w.u32(m.positions.len() as u32);
    w.u32(m.normals.len() as u32);
    for _ in 0..3 {
        w.u32(0); // diffuse, specular colours, texture coordinates
    }
    w.u32(1); // shading descriptions
    for _ in 0..3 {
        w.u32(0); // no vertex colours, no texture layers, original shading id
    }
    w.u32(m.positions.len() as u32); // minimum resolution: the whole mesh is the base mesh
    w.u32(m.positions.len() as u32);
    for _ in 0..3 {
        w.u32(1000); // quality factors (informative)
    }
    // inverse quantisation, used only by resolution updates (of which there are none); as the
    // reference encoder sets them
    w.f32((m.radius() / 262_144.0).max(f32::MIN_POSITIVE));
    for _ in 0..4 {
        w.f32(1.0 / 16_384.0);
    }
    w.f32(0.9); // normal crease
    w.f32(0.5); // normal update
    w.f32(0.985); // normal tolerance
    w.u32(0); // bones
    block(CLOD_MESH, &w.finish())
}

/// The base mesh continuation holding all of `m` (as the reference encoder writes it).
fn base_mesh(name: &str, m: &Mesh) -> Vec<u8> {
    let mut w = Writer::new();
    w.string(name);
    w.u32(0); // chain index
    w.u32(m.faces.len() as u32);
    w.u32(m.positions.len() as u32);
    w.u32(m.normals.len() as u32);
    for _ in 0..3 {
        w.u32(0);
    }
    for p in m.positions.iter().chain(&m.normals) {
        for &c in p {
            w.f32(c);
        }
    }
    let positions = STATIC_FULL + m.positions.len() as u32;
    let normals = STATIC_FULL + m.normals.len() as u32;
    for f in &m.faces {
        w.compressed_u32(SHADING, f.shading);
        for k in 0..3 {
            w.compressed_u32(positions, f.positions[k]);
            w.compressed_u32(normals, f.normals[k]);
        }
    }
    w.u32(0);
    block(CLOD_BASE_MESH, &w.finish())
}

fn model_node(name: &str, resource: &str) -> Vec<u8> {
    let mut w = Writer::new();
    w.string(name);
    w.u32(1); // one parent: the world
    w.string("");
    for i in 0..16 {
        w.f32(if i % 5 == 0 { 1.0 } else { 0.0 });
    }
    w.string(resource);
    w.u32(3); // front and back visible
    block(MODEL_NODE, &w.finish())
}

fn shading_modifier(name: &str, shader: &str) -> Vec<u8> {
    let mut w = Writer::new();
    w.string(name);
    w.u32(1); // after the model node
    w.u32(0x0F); // applied to meshes, lines, points and glyphs
    w.u32(1); // shader lists
    w.u32(1); // shaders in it
    w.string(shader);
    block(SHADING_MODIFIER, &w.finish())
}

fn shader(name: &str, material: &str) -> Vec<u8> {
    let mut w = Writer::new();
    w.string(name);
    w.u32(1); // lighting on
    w.f32(0.0); // alpha test reference
    w.u32(0x617); // alpha test: always
    w.u32(0x606); // alpha blend
    w.u32(1); // render pass 0
    w.u32(0); // no texture layers
    w.u32(0);
    w.string(material);
    block(LIT_TEXTURE_SHADER, &w.finish())
}

fn material(name: &str, color: [f32; 3]) -> Vec<u8> {
    let mut w = Writer::new();
    w.string(name);
    w.u32(0x3F); // all of: ambient, diffuse, specular, emissive, reflectivity, opacity
    for rgb in [color.map(|c| c * 0.3), color, [0.25; 3], [0.0; 3]] {
        for c in rgb {
            w.f32(c);
        }
    }
    w.f32(0.2); // reflectivity
    w.f32(1.0); // opacity
    block(MATERIAL, &w.finish())
}

/// `names` made unique (a repeated one gets ` (2)`, ` (3)`, …; an empty one is `Part`).
fn unique_names(names: &[&str]) -> Vec<String> {
    let mut seen: HashMap<String, usize> = HashMap::new();
    let mut out = Vec::with_capacity(names.len());
    for n in names {
        let base = if n.trim().is_empty() { "Part" } else { n };
        let mut name = base.to_string();
        let mut k = 1;
        while seen.contains_key(&name) {
            k += 1;
            name = format!("{base} ({k})");
        }
        seen.insert(name.clone(), 1);
        out.push(name);
    }
    out
}

/// The U3D file of `parts`; parts without triangles are left out.
pub fn write(parts: &[Part]) -> Vec<u8> {
    let parts: Vec<&Part> = parts
        .iter()
        .filter(|p| !p.mesh.triangles.is_empty())
        .collect();
    let names = unique_names(&parts.iter().map(|p| p.name).collect::<Vec<_>>());
    let mut declarations = Vec::new();
    let mut continuations = Vec::new();
    for (p, name) in parts.iter().zip(&names) {
        let mesh = Mesh::of(p.mesh);
        let (resource, look) = (format!("{name} mesh"), format!("{name} shader"));
        declarations.extend(chain(
            name,
            0,
            &[model_node(name, &resource), shading_modifier(name, &look)],
        ));
        declarations.extend(chain(&resource, 1, &[mesh_declaration(&resource, &mesh)]));
        declarations.extend(shader(&look, &look));
        declarations.extend(material(&look, p.color));
        continuations.extend(base_mesh(&resource, &mesh));
    }
    let header_size = 12 + 24;
    let declared = header_size + declarations.len();
    let mut w = Writer::new();
    w.u16(0); // major version (that of the reference encoder)
    w.u16(0);
    w.u32(0); // base profile
    w.u32(declared as u32);
    w.u64((declared + continuations.len()) as u64);
    w.u32(106); // UTF-8
    let mut out = block(FILE_HEADER, &w.finish());
    out.extend(declarations);
    out.extend(continuations);
    out
}

#[cfg(test)]
mod tests;
