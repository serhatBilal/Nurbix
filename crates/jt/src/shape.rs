//! Tri-Strip Set Shape LOD elements of JT 9 and JT 10: the topologically compressed triangles
//! and their vertex records (coordinates and normals; colours, texture coordinates and flags,
//! which come after them, are not read).

use crate::codec::{hash32, hash_i32, lag1, packet};
use crate::file::{jt_type, Cur, Guid};
use crate::topo::{self, Symbols};

pub(crate) const TRI_STRIP_LOD: Guid = jt_type(0x10dd_10ab);

/// A triangle corner: a topological vertex and its attribute record (normal).
pub(crate) type Corner = (u32, Option<u32>);

/// One decoded level of detail.
pub(crate) struct Shape {
    /// One per topological vertex, in the file's units.
    pub positions: Vec<[f32; 3]>,
    /// One per vertex attribute record, when the file has normals.
    pub normals: Option<Vec<[f32; 3]>>,
    /// Triangles: each corner a topological vertex and its attribute record.
    pub triangles: Vec<[Corner; 3]>,
}

fn bad(what: &str) -> String {
    format!("corrupt shape: {what}")
}

/// A version number: I16 in JT 9, U8 in JT 10.
fn version(c: &mut Cur, v10: bool) -> Result<(), String> {
    if v10 {
        c.u8()?;
    } else {
        c.i16()?;
    }
    Ok(())
}

/// Reads the shape LOD element at the start of a shape LOD segment's data.
pub(crate) fn tri_strip_lod(data: &[u8], big: bool, v10: bool) -> Result<Shape, String> {
    let mut c = Cur::new(data, 0, big);
    let len = c.count(data.len())?;
    if c.guid()? != TRI_STRIP_LOD {
        return Err("not a tri-strip shape".into());
    }
    let end = 4 + len;
    if end > data.len() {
        return Err(crate::file::early());
    }
    let mut c = Cur::new(&data[..end], c.o, big);
    let _base_type = c.u8()?;
    let _object = c.i32()?;
    version(&mut c, v10)?; // base shape LOD
    version(&mut c, v10)?; // vertex shape LOD
    let _bindings = c.u64()?;
    if v10 {
        // the topology sits in an element of its own
        let _len = c.i32()?;
        let _guid = c.guid()?;
        let _base_type = c.u8()?;
        let _object = c.i32()?;
    }
    version(&mut c, v10)?; // topo mesh LOD
    let _vertex_records_object = c.u32()?;
    version(&mut c, v10)?; // topologically compressed LOD
    let symbols = symbols(&mut c, v10)?;
    let stored = c.u32()?;
    if symbols.hash() != stored {
        return Err(bad("the topology does not match its hash"));
    }
    let dual = topo::decode(&symbols)?;
    let records = vertex_records(&mut c, v10)?;
    if records.positions.len() != dual.faces() {
        return Err(bad("vertex count differs from the topology"));
    }
    if let Some(n) = &records.normals {
        if n.len() != dual.attributes as usize {
            return Err(bad("normal count differs from the topology"));
        }
    }
    let triangles = triangles(&dual, records.normals.is_some())?;
    Ok(Shape {
        positions: records.positions,
        normals: records.normals,
        triangles,
    })
}

fn eight(c: &mut Cur, v10: bool) -> Result<[Vec<i32>; 8], String> {
    let mut a: [Vec<i32>; 8] = Default::default();
    for v in &mut a {
        *v = packet(c, 0, v10)?;
    }
    Ok(a)
}

fn symbols(c: &mut Cur, v10: bool) -> Result<Symbols, String> {
    let degrees = eight(c, v10)?;
    let valences = packet(c, 0, v10)?;
    let groups = packet(c, 0, v10)?;
    let flags = lag1(packet(c, 0, v10)?);
    let masks = eight(c, v10)?;
    let mask7_mid = packet(c, 0, v10)?;
    let mask7_top = if v10 { Vec::new() } else { packet(c, 0, v10)? };
    if mask7_mid.len() != masks[7].len() || (!v10 && mask7_top.len() != masks[7].len()) {
        return Err(bad("attribute mask parts of different lengths"));
    }
    let n = c.count(c.remaining() / 4)?;
    let large = (0..n).map(|_| c.u32()).collect::<Result<_, _>>()?;
    let split_faces = lag1(packet(c, 0, v10)?);
    let split_positions = packet(c, 0, v10)?;
    Ok(Symbols {
        degrees,
        valences,
        groups,
        flags,
        masks,
        mask7_mid,
        mask7_top,
        v10,
        large,
        split_faces,
        split_positions,
    })
}

struct Records {
    positions: Vec<[f32; 3]>,
    normals: Option<Vec<[f32; 3]>>,
}

fn vertex_records(c: &mut Cur, v10: bool) -> Result<Records, String> {
    let bindings = c.u64()?;
    let _quantization = c.bytes(4)?;
    let topological = c.count(crate::codec::MAX_VALUES)?;
    if topological == 0 {
        return Ok(Records {
            positions: Vec::new(),
            normals: None,
        });
    }
    let _attributes = c.count(crate::codec::MAX_VALUES)?;
    if bindings & 7 == 0 {
        return Err(bad("no vertex coordinates"));
    }
    let positions = coordinates(c, v10)?;
    let normals = if bindings & 8 != 0 {
        Some(normals(c, v10)?)
    } else {
        None
    };
    Ok(Records { positions, normals })
}

/// A float from its exponent-and-sign and mantissa fields.
fn float(e: i32, m: i32) -> u32 {
    ((e as u32) << 23) | m as u32
}

/// The `n` floats of one component. JT 9 stores exponents and mantissae (hashed float by
/// float); JT 10 the IEEE bits themselves (hashed as one array).
fn floats(
    c: &mut Cur,
    n: usize,
    predict: bool,
    v10: bool,
    hash: &mut u32,
) -> Result<Vec<f32>, String> {
    if v10 {
        let mut b = packet(c, 0, true)?;
        if predict {
            b = lag1(b);
        }
        if b.len() != n {
            return Err(bad("component arrays of the wrong length"));
        }
        *hash = hash_i32(&b, *hash);
        return Ok(b.iter().map(|&b| f32::from_bits(b as u32)).collect());
    }
    let (mut e, mut m) = (packet(c, 0, false)?, packet(c, 0, false)?);
    if predict {
        e = lag1(e);
        m = lag1(m);
    }
    if e.len() != n || m.len() != n {
        return Err(bad("component arrays of the wrong length"));
    }
    Ok(e.iter()
        .zip(&m)
        .map(|(&e, &m)| {
            let bits = float(e, m);
            *hash = hash32(std::iter::once(bits), *hash);
            f32::from_bits(bits)
        })
        .collect())
}

/// A Compressed Vertex Coordinate Array.
fn coordinates(c: &mut Cur, v10: bool) -> Result<Vec<[f32; 3]>, String> {
    let n = c.count(crate::codec::MAX_VALUES)?;
    let comps = c.u8()?;
    if comps != 3 {
        return Err(bad(&format!("{comps}-component coordinates")));
    }
    let mut q = [(0f32, 0f32, 0u8); 3];
    for q in &mut q {
        *q = (c.f32()?, c.f32()?, c.u8()?);
    }
    let mut hash = 0;
    let mut cols: Vec<Vec<f32>> = Vec::with_capacity(3);
    if q[0].2 == 0 {
        for _ in 0..3 {
            cols.push(floats(c, n, true, v10, &mut hash)?);
        }
    } else {
        for &(min, max, bits) in &q {
            let codes = lag1(packet(c, 0, v10)?);
            if codes.len() != n {
                return Err(bad("coordinate codes of the wrong length"));
            }
            hash = hash_i32(&codes, hash);
            let top = if bits >= 32 {
                f64::from(u32::MAX)
            } else {
                f64::from((1u32 << bits) - 1).max(1.0)
            };
            let step = (f64::from(max) - f64::from(min)) / top;
            cols.push(
                codes
                    .iter()
                    .map(|&k| (f64::from(min) + f64::from(k as u32) * step) as f32)
                    .collect(),
            );
        }
    }
    if c.u32()? != hash {
        return Err(bad("the vertex coordinates do not match their hash"));
    }
    Ok((0..n)
        .map(|i| [cols[0][i], cols[1][i], cols[2][i]])
        .collect())
}

/// A Compressed Vertex Normal Array.
fn normals(c: &mut Cur, v10: bool) -> Result<Vec<[f32; 3]>, String> {
    let n = c.count(crate::codec::MAX_VALUES)?;
    let comps = c.u8()?;
    let bits = c.u8()?;
    let mut hash = 0;
    let out = if bits == 0 {
        if comps != 3 {
            return Err(bad(&format!("{comps}-component normals")));
        }
        let cols = (0..3)
            .map(|_| floats(c, n, false, v10, &mut hash))
            .collect::<Result<Vec<_>, _>>()?;
        (0..n)
            .map(|i| [cols[0][i], cols[1][i], cols[2][i]])
            .collect()
    } else {
        if bits > 13 {
            return Err(bad("normal codes wider than 13 bits"));
        }
        let codes: Vec<Vec<i32>> = if v10 {
            // one code per normal: sextant, octant, theta, psi from the top bit down
            let k = packet(c, 0, true)?;
            hash = hash_i32(&k, hash);
            let (b, mask) = (u32::from(bits), (1u32 << bits) - 1);
            let part = |shift: u32, m: u32| {
                k.iter()
                    .map(|&x| ((x as u32 >> shift) & m) as i32)
                    .collect()
            };
            vec![
                part(2 * b + 3, 7),
                part(2 * b, 7),
                part(b, mask),
                part(0, mask),
            ]
        } else {
            let k = (0..4)
                .map(|_| packet(c, 0, false))
                .collect::<Result<Vec<_>, _>>()?;
            for k in &k {
                hash = hash_i32(k, hash);
            }
            k
        };
        if codes.iter().any(|k| k.len() != n) {
            return Err(bad("normal codes of the wrong length"));
        }
        (0..n)
            .map(|i| deering(codes[0][i], codes[1][i], codes[2][i], codes[3][i], bits))
            .collect()
    };
    if c.u32()? != hash {
        return Err(bad("the vertex normals do not match their hash"));
    }
    Ok(out)
}

/// A normal of the Deering codec as JT arranges it: sextant, octant and two angles.
fn deering(sextant: i32, octant: i32, theta: i32, psi: i32, bits: u8) -> [f32; 3] {
    const PSI_MAX: f64 = 0.615_479_709;
    let range = f64::from(1u32 << bits);
    let theta = f64::from(theta as u32 & 0x1fff) + f64::from(sextant & 1);
    let psi = f64::from(psi as u32 & 0x1fff);
    let t = (PSI_MAX * (range - theta) / range)
        .tan()
        .clamp(-1.0, 1.0)
        .asin();
    let p = PSI_MAX * psi / range;
    let (xx, yy, zz) = (t.cos() * p.cos(), p.sin(), t.sin() * p.cos());
    let (mut x, mut y, mut z) = match sextant & 7 {
        1 => (zz, yy, xx),
        2 => (yy, zz, xx),
        3 => (yy, xx, zz),
        4 => (zz, xx, yy),
        5 => (xx, zz, yy),
        _ => (xx, yy, zz),
    };
    if octant & 4 == 0 {
        x = -x;
    }
    if octant & 2 == 0 {
        y = -y;
    }
    if octant & 1 == 0 {
        z = -z;
    }
    [x as f32, y as f32, z as f32]
}

/// The primal triangles: every dual vertex that is not a cover face, its ring of dual faces
/// (primal vertices) in order; polygons of more corners are fanned.
fn triangles(d: &topo::Dual, with_attrs: bool) -> Result<Vec<[Corner; 3]>, String> {
    let mut out = Vec::with_capacity(d.vertices());
    let mut corners = Vec::new();
    for v in 0..d.vertices() {
        if d.vflags[v] & 1 != 0 {
            continue;
        }
        corners.clear();
        for &f in d.ring(v) {
            let f = usize::try_from(f).map_err(|_| bad("an unfinished polygon"))?;
            let (ring, bits) = d.face_ring(f);
            let j = ring
                .iter()
                .position(|&w| w == v as i32)
                .ok_or_else(|| bad("a polygon not on its vertex"))?;
            let attr = if with_attrs {
                // the attribute that starts at the last set bit at or before this slot
                let k = (0..bits.len())
                    .map(|s| (j + bits.len() - s) % bits.len())
                    .find(|&k| bits[k]);
                k.map(|k| d.fattr[f] + bits[..k].iter().filter(|&&b| b).count() as u32)
            } else {
                None
            };
            corners.push((f as u32, attr));
        }
        for k in 1..corners.len().saturating_sub(1) {
            out.push([corners[0], corners[k], corners[k + 1]]);
        }
    }
    Ok(out)
}
