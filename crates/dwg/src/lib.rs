//! DWG reader (`.dwg`, R14 to R2018) and writer (R2000, see [`write_dwg`]). Read are the lines, arcs, circles and polylines drawn in model and
//! paper space, ellipses and splines, and the drawing's units — what a 2D sketch is made from.
//!
//! The three containers are read: R13–R15 (sections at fixed places), R2004 and later
//! (compressed pages; also R2010, R2013, R2018) and R2007 (Reed-Solomon coded pages: the
//! parity bytes are dropped, errors are not corrected). Blocks and their inserts, texts,
//! dimensions, hatches and the other kinds are counted, not read.
//!
//! Written from the Open Design Specification for .dwg files, Version 5.4.1 (© Open Design
//! Alliance), which the Open Design Alliance makes public for information. DWG is a trademark
//! of Autodesk, Inc.; this crate is not associated with Autodesk or the Open Design Alliance.
//! Where files disagree with the specification the files are followed (noted in the code).
#![forbid(unsafe_code)]

mod bits;
mod container;
mod header;
mod objects;
mod write;

#[cfg(test)]
mod tests;

use objects::Geo;
pub use objects::{interpolate, Insert, Param, Spline};
use std::collections::{BTreeMap, HashMap};
pub use write::{write_dwg, Item, Layer, Page};

/// An entity read, in the file's units. Arcs, circles and polylines are in their object
/// coordinate system (`ext` its normal), lines in world coordinates — as in DXF.
#[derive(Clone, Debug, PartialEq)]
pub enum Entity {
    Line {
        a: [f64; 3],
        b: [f64; 3],
        ext: [f64; 3],
    },
    Circle {
        c: [f64; 3],
        r: f64,
        ext: [f64; 3],
    },
    /// Angles in radians, counter-clockwise from `a0` to `a1`.
    Arc {
        c: [f64; 3],
        r: f64,
        a0: f64,
        a1: f64,
        ext: [f64; 3],
    },
    /// Vertices with the bulge of the segment that starts at each.
    Poly {
        verts: Vec<([f64; 2], f64)>,
        closed: bool,
        ext: [f64; 3],
    },
    /// Centre and semi-major axis in world coordinates; the minor axis is `ratio` of the major
    /// one along `ext × major`; parameters (eccentric anomalies) from `a0` to `a1`.
    Ellipse {
        c: [f64; 3],
        major: [f64; 3],
        ratio: f64,
        a0: f64,
        a1: f64,
        ext: [f64; 3],
    },
    /// In world coordinates.
    Spline(Spline),
    /// A block placed: its BLOCK_HEADER's handle, a key of [`DwgDrawing::blocks`].
    Insert(Insert),
}

/// A block definition: its base point and what it holds (in its own coordinates).
#[derive(Clone, Debug, Default)]
pub struct Block {
    pub base: [f64; 3],
    pub entities: Vec<Entity>,
}

#[derive(Debug)]
pub struct DwgDrawing {
    /// "R2018" and the like.
    pub version: String,
    /// The `INSUNITS` header variable (none before R2000).
    pub insunits: Option<i32>,
    pub entities: Vec<Entity>,
    /// The blocks, by their BLOCK_HEADER's handle, for the inserts.
    pub blocks: HashMap<u64, Block>,
    /// Drawn entities of the kinds not read, by DXF name.
    pub skipped: BTreeMap<String, usize>,
}

/// The release of a version string and its number for the reader (13 … 32).
fn version(data: &[u8]) -> Result<(&'static str, u32), String> {
    let v = data.get(..6).ok_or("not a DWG file (too short)")?;
    Ok(match v {
        b"AC1014" => ("R14", 14),
        b"AC1015" => ("R2000", 15),
        b"AC1018" => ("R2004", 18),
        b"AC1021" => ("R2007", 21),
        b"AC1024" => ("R2010", 24),
        b"AC1027" => ("R2013", 27),
        b"AC1032" => ("R2018", 32),
        b"AC1012" => return Err("R13 DWG files are not read (R14 to R2018 are)".into()),
        _ if v.starts_with(b"AC") || v.starts_with(b"MC") => {
            return Err(format!(
                "DWG version {} is not read (R14 to R2018 are)",
                String::from_utf8_lossy(v)
            ))
        }
        _ => return Err("not a DWG file".into()),
    })
}

/// Reads a DWG file.
pub fn read_dwg(data: &[u8]) -> Result<DwgDrawing, String> {
    let (name, ver) = version(data)?;
    let maint = data.get(0x0b).copied().unwrap_or(0);
    let s = match ver {
        14 | 15 => container::r15(data)?,
        21 => container::r21(data)?,
        _ => container::r18(data)?,
    };
    let mut start = s.header_start;
    if ver >= 32 || (ver >= 24 && maint > 3) {
        start += 4;
    }
    let insunits = header::insunits(&s.header, start, ver)?;
    // class names only serve the count of kinds not read: a damaged class list is no reason
    // to refuse the drawing
    let classes = match ver {
        14 | 15 => r15_classes(&s.classes),
        _ => objects::classes(&s.classes, ver, maint).unwrap_or_default(),
    };
    let lwpline = classes
        .iter()
        .find(|(_, (n, _))| n == "LWPOLYLINE")
        .map(|(&k, _)| k);
    let mut handles: Vec<(u64, usize)> = s.map.iter().map(|(&h, &l)| (h, l)).collect();
    handles.sort_unstable();
    let mut ents: Vec<objects::Ent> = Vec::new();
    let mut skipped: BTreeMap<String, usize> = BTreeMap::new();
    let mut failed = 0usize;
    let mut first_error = None;
    let mut bases: HashMap<u64, [f64; 3]> = HashMap::new();
    for &(_, loc) in &handles {
        match objects::entity(&s.objects, loc, ver, lwpline) {
            Ok(Some(e)) => ents.push(e),
            Ok(None) => {
                if let Ok(Some((h, base))) = objects::block_header(&s.objects, loc, ver) {
                    bases.insert(h, base);
                } else if let Ok(Some(kind)) = objects::drawn_kind(&s.objects, loc, ver, &classes) {
                    *skipped.entry(kind).or_default() += 1;
                }
            }
            Err(e) => {
                failed += 1;
                first_error.get_or_insert(e);
            }
        }
    }
    if ents.is_empty() && failed > 0 {
        return Err(first_error.unwrap_or_default());
    }
    if failed > 0 {
        skipped.insert("unreadable objects".into(), failed);
    }
    let (entities, blocks) = drawn(&ents, &bases);
    Ok(DwgDrawing {
        version: name.to_string(),
        insunits,
        entities,
        blocks,
        skipped,
    })
}

/// The class names of an R13–R15 classes section (inline texts).
fn r15_classes(c: &[u8]) -> HashMap<i32, (String, bool)> {
    let mut out = HashMap::new();
    let Some(size) = c
        .get(16..20)
        .map(|s| u32::from_le_bytes([s[0], s[1], s[2], s[3]]) as usize)
    else {
        return out;
    };
    let mut b = bits::Bits::at(c, 20);
    let end = (20 + size) * 8;
    let mut read = || -> Result<(), String> {
        while b.p + 40 < end && out.len() < 4096 {
            let num = b.bs()?;
            b.bs()?;
            b.t()?;
            b.t()?;
            let dxf = b.t()?;
            b.bit()?;
            let item = b.bs()?;
            out.insert(num, (dxf.trim_end_matches('\0').to_string(), item == 0x1f2));
        }
        Ok(())
    };
    let _ = read();
    out
}

/// The entities drawn in model and paper space, polylines with their vertices, and the blocks
/// (`bases`: their base points by handle) with what they hold.
fn drawn(
    ents: &[objects::Ent],
    bases: &HashMap<u64, [f64; 3]>,
) -> (Vec<Entity>, HashMap<u64, Block>) {
    let by_handle: HashMap<u64, &objects::Ent> = ents.iter().map(|e| (e.handle, e)).collect();
    let mut out = Vec::new();
    let mut blocks: HashMap<u64, Block> = bases
        .iter()
        .map(|(&h, &base)| {
            (
                h,
                Block {
                    base,
                    entities: Vec::new(),
                },
            )
        })
        .collect();
    for e in ents {
        // in model or paper space, or inside a block
        let list = if e.entmode != 0 {
            &mut out
        } else {
            match e.owner.and_then(|o| blocks.get_mut(&o)) {
                Some(b) => &mut b.entities,
                None => continue,
            }
        };
        list.push(match &e.geo {
            Geo::Line(a, b, ext) => Entity::Line {
                a: *a,
                b: *b,
                ext: *ext,
            },
            Geo::Circle(c, r, ext) => Entity::Circle {
                c: *c,
                r: *r,
                ext: *ext,
            },
            Geo::Arc(c, r, a0, a1, ext) => Entity::Arc {
                c: *c,
                r: *r,
                a0: *a0,
                a1: *a1,
                ext: *ext,
            },
            Geo::LwPoly(verts, closed, ext) => Entity::Poly {
                verts: verts.clone(),
                closed: *closed,
                ext: *ext,
            },
            Geo::Poly(closed, ext, list, range) => {
                // R2004+ lists the vertices; before, they are the polyline's owned vertices
                // from the first to the last (handles in order)
                let vs: Vec<u64> = match range {
                    None => list.clone(),
                    Some((a, b)) => {
                        let mut v: Vec<u64> = ents
                            .iter()
                            .filter(|x| {
                                x.owner == Some(e.handle) && matches!(x.geo, Geo::Vertex(..))
                            })
                            .map(|x| x.handle)
                            .filter(|h| h >= a && h <= b)
                            .collect();
                        v.sort_unstable();
                        v
                    }
                };
                let verts = vs
                    .iter()
                    .filter_map(|h| match by_handle.get(h).map(|x| &x.geo) {
                        Some(Geo::Vertex(p, bulge)) => Some(([p[0], p[1]], *bulge)),
                        _ => None,
                    })
                    .collect();
                Entity::Poly {
                    verts,
                    closed: *closed,
                    ext: *ext,
                }
            }
            Geo::Ellipse(c, major, ext, ratio, a0, a1) => Entity::Ellipse {
                c: *c,
                major: *major,
                ratio: *ratio,
                a0: *a0,
                a1: *a1,
                ext: *ext,
            },
            Geo::Spline(s) => Entity::Spline(s.clone()),
            Geo::Insert(i) => Entity::Insert(i.clone()),
            Geo::Vertex(..) => continue,
        });
    }
    (out, blocks)
}
