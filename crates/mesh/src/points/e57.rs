//! E57 (ASTM E2807), the open format most scanners' programs write: pages of 1024 bytes with a
//! checksum each, a description in XML, and the points as streams of packed values, one for
//! each field. Every scan of the file is read with its place; pictures are passed over.

use super::{Cloud, Place};
use crate::xml::unescape;
use nurbix_nurbs::Vec3;
use rayon::prelude::*;

/// An element with what is in it.
#[derive(Debug, Default)]
struct Node {
    name: String,
    attrs: Vec<(String, String)>,
    text: String,
    kids: Vec<Node>,
}

impl Node {
    fn kid(&self, name: &str) -> Option<&Node> {
        self.kids.iter().find(|k| k.name == name)
    }

    fn attr(&self, name: &str) -> Option<&str> {
        self.attrs
            .iter()
            .find(|a| a.0 == name)
            .map(|a| a.1.as_str())
    }

    fn num(&self, name: &str) -> Option<f64> {
        self.attr(name)?.trim().parse().ok()
    }

    /// The number written in the element `name` (an empty one says 0).
    fn told(&self, name: &str) -> Option<f64> {
        match self.kid(name)?.text.trim() {
            "" => Some(0.0),
            t => t.parse().ok(),
        }
    }
}

fn tree(text: &str) -> Result<Node, String> {
    let bad = || "the description in the file is damaged".to_string();
    let mut open = vec![Node::default()];
    let mut rest = text;
    while let Some(i) = rest.find('<') {
        let own = open.last_mut().ok_or_else(bad)?;
        own.text.push_str(&unescape(&rest[..i]));
        rest = &rest[i..];
        if let Some(t) = rest.strip_prefix("<![CDATA[") {
            let end = t.find("]]>").ok_or_else(bad)?;
            own.text.push_str(&t[..end]);
            rest = &t[end + 3..];
        } else if rest.starts_with("<!--") {
            rest = &rest[rest.find("-->").ok_or_else(bad)? + 3..];
        } else if rest.starts_with("<?") || rest.starts_with("<!") {
            rest = &rest[rest.find('>').ok_or_else(bad)? + 1..];
        } else if rest.starts_with("</") {
            rest = &rest[rest.find('>').ok_or_else(bad)? + 1..];
            let done = open.pop().ok_or_else(bad)?;
            open.last_mut().ok_or_else(bad)?.kids.push(done);
        } else {
            // (a `>` may stand in a value)
            let mut quote = None;
            let end = (rest.char_indices()).find(|(_, c)| {
                match (quote, c) {
                    (None, '"' | '\'') => quote = Some(*c),
                    (Some(q), c) if q == *c => quote = None,
                    (None, '>') => return true,
                    _ => {}
                }
                false
            });
            let end = end.ok_or_else(bad)?.0;
            let own = &rest[1..end];
            rest = &rest[end + 1..];
            let (own, empty) = match own.strip_suffix('/') {
                Some(o) => (o, true),
                None => (own, false),
            };
            let cut = own.find(char::is_whitespace).unwrap_or(own.len());
            let mut node = Node {
                name: own[..cut].to_string(),
                ..Node::default()
            };
            let mut left = own[cut..].trim_start();
            while let Some(e) = left.find('=') {
                let after = left[e + 1..].trim_start();
                let q = after.chars().next().filter(|c| *c == '"' || *c == '\'');
                let value = &after[q.ok_or_else(bad)?.len_utf8()..];
                let end = value.find(q.ok_or_else(bad)?).ok_or_else(bad)?;
                node.attrs
                    .push((left[..e].trim().to_string(), unescape(&value[..end])));
                left = value[end + 1..].trim_start();
            }
            match empty {
                true => open.last_mut().ok_or_else(bad)?.kids.push(node),
                false if open.len() < 200 => open.push(node),
                false => return Err(bad()),
            }
        }
    }
    match open.len() {
        1 => Ok(open.remove(0)),
        _ => Err(bad()),
    }
}

/// How a field's values are written.
enum Packed {
    Single,
    Double,
    /// Whole numbers in so many bits, from the smallest; times a scale and with an offset.
    Whole {
        bits: u32,
        least: i64,
        scale: f64,
        offset: f64,
    },
}

impl Packed {
    fn of(n: &Node) -> Result<Packed, String> {
        let whole = |scale, offset| {
            let of = |name: &str, other: i64| match n.attr(name) {
                Some(v) => v
                    .trim()
                    .parse::<i64>()
                    .map_err(|_| "a limit is not a number".to_string()),
                None => Ok(other),
            };
            let (least, most) = (of("minimum", i64::MIN)?, of("maximum", i64::MAX)?);
            let wide = most.wrapping_sub(least) as u64;
            Ok(Packed::Whole {
                bits: 64 - wide.leading_zeros(),
                least,
                scale,
                offset,
            })
        };
        match n.attr("type") {
            Some("Float") => Ok(match n.attr("precision") {
                Some("single") => Packed::Single,
                _ => Packed::Double,
            }),
            Some("Integer") => whole(1.0, 0.0),
            Some("ScaledInteger") => whole(
                n.num("scale").unwrap_or(1.0),
                n.num("offset").unwrap_or(0.0),
            ),
            _ => Err(format!("a field of the points ('{}') is not read", n.name)),
        }
    }

    fn bits(&self) -> u32 {
        match self {
            Packed::Single => 32,
            Packed::Double => 64,
            Packed::Whole { bits, .. } => *bits,
        }
    }

    /// The `i`th value of a stream.
    fn value(&self, stream: &[u8], i: usize) -> Option<f64> {
        let bits = self.bits() as usize;
        let at = i * bits;
        let mut raw = 0u128;
        for (k, b) in stream
            .get(at / 8..(at + bits).div_ceil(8))?
            .iter()
            .enumerate()
        {
            raw |= u128::from(*b) << (8 * k);
        }
        let raw = (raw >> (at % 8)) as u64;
        let raw = if bits < 64 {
            raw & ((1 << bits) - 1)
        } else {
            raw
        };
        Some(match self {
            Packed::Single => f64::from(f32::from_bits(raw as u32)),
            Packed::Double => f64::from_bits(raw),
            Packed::Whole {
                least,
                scale,
                offset,
                ..
            } => least.wrapping_add(raw as i64) as f64 * scale + offset,
        })
    }
}

fn whole(b: &[u8], at: usize, n: usize) -> Option<usize> {
    let own = b.get(at..at.checked_add(n)?)?;
    let v = own.iter().rev().fold(0u64, |v, b| v << 8 | u64::from(*b));
    usize::try_from(v).ok()
}

/// The checksum of a page (CRC-32C).
fn checksum(page: &[u8]) -> u32 {
    !page.iter().fold(!0u32, |mut c, b| {
        c ^= u32::from(*b);
        for _ in 0..8 {
            c = (c >> 1) ^ (0x82F6_3B78 & (c & 1).wrapping_neg());
        }
        c
    })
}

/// The file without its pages' checksums.
struct Pages {
    bytes: Vec<u8>,
    size: usize,
}

impl Pages {
    fn at(&self, place: usize) -> usize {
        place / self.size * (self.size - 4) + (place % self.size).min(self.size - 4)
    }
}

/// The streams of the points whose section begins at `place`, one for each field.
fn streams(file: &Pages, place: usize, fields: usize) -> Result<Vec<Vec<u8>>, String> {
    let bad = || "the points in the file are damaged".to_string();
    let b = &file.bytes;
    let head = file.at(place);
    if b.get(head) != Some(&1) {
        return Err(bad());
    }
    let long = whole(b, head + 8, 8).ok_or_else(bad)?;
    let end = head.checked_add(long).ok_or_else(bad)?.min(b.len());
    let mut at = file.at(whole(b, head + 16, 8).ok_or_else(bad)?);
    let mut out = vec![Vec::new(); fields];
    while at + 4 <= end {
        let size = whole(b, at + 2, 2).ok_or_else(bad)? + 1;
        // (packets of an index, or of nothing, lie between those of points)
        if b[at] == 1 {
            if whole(b, at + 4, 2).ok_or_else(bad)? != fields {
                return Err(bad());
            }
            let mut from = at + 6 + 2 * fields;
            for (k, out) in out.iter_mut().enumerate() {
                let n = whole(b, at + 6 + 2 * k, 2).ok_or_else(bad)?;
                out.extend_from_slice(b.get(from..from + n).ok_or_else(bad)?);
                from += n;
            }
        } else if b[at] > 2 {
            return Err(bad());
        }
        at += size;
    }
    Ok(out)
}

fn scan(file: &Pages, n: &Node, k: usize) -> Result<Cloud, String> {
    let points = n.kid("points").ok_or("a scan in the file has no points")?;
    let count = points.num("recordCount").unwrap_or(0.0) as usize;
    let place = points
        .num("fileOffset")
        .ok_or("a scan in the file has no points")? as usize;
    let proto = points
        .kid("prototype")
        .ok_or("a scan in the file has no points")?;
    let named = n.kid("name").map(|n| n.text.trim().to_string());
    let mut out = Cloud {
        name: named
            .filter(|n| !n.is_empty())
            .unwrap_or_else(|| (k + 1).to_string()),
        ..Cloud::default()
    };
    if count == 0 {
        return Ok(out);
    }
    let packed: Vec<Packed> = proto
        .kids
        .iter()
        .map(Packed::of)
        .collect::<Result<_, _>>()?;
    let streams = streams(file, place, packed.len())?;
    let field = |name: &str| {
        // (fields of extensions have a prefix of their own)
        let own = |k: &Node| k.name.rsplit(':').next() == Some(name);
        proto.kids.iter().position(own)
    };
    let value = |f: usize, i: usize| packed[f].value(&streams[f], i);
    let three = |names: [&str; 3]| {
        let of = names.map(field);
        Some([of[0]?, of[1]?, of[2]?])
    };
    let flat = three(["cartesianX", "cartesianY", "cartesianZ"]);
    let round = three(["sphericalRange", "sphericalAzimuth", "sphericalElevation"]);
    let none = match flat {
        Some(_) => field("cartesianInvalidState"),
        None => field("sphericalInvalidState"),
    };
    let ways = three(["normalX", "normalY", "normalZ"]);
    let place = n.kid("pose").map(|p| {
        let of = |kid: &str, names: [&str; 3]| {
            let k = p.kid(kid);
            names.map(|n| k.and_then(|k| k.told(n)).unwrap_or(0.0))
        };
        let w = p.kid("rotation").and_then(|r| r.told("w")).unwrap_or(1.0);
        Place::turned(
            w,
            of("rotation", ["x", "y", "z"]),
            of("translation", ["x", "y", "z"]),
        )
    });
    for i in 0..count {
        if none.and_then(|f| value(f, i)).is_some_and(|v| v != 0.0) {
            continue;
        }
        let read = |f: [usize; 3]| Some([value(f[0], i)?, value(f[1], i)?, value(f[2], i)?]);
        let p = match (flat, round) {
            (Some(f), _) => read(f).map(|[x, y, z]| Vec3::new(x, y, z)),
            (_, Some(f)) => read(f).map(|[r, a, e]| {
                Vec3::new(r * e.cos() * a.cos(), r * e.cos() * a.sin(), r * e.sin())
            }),
            _ => return Err("a scan in the file has no points".into()),
        };
        let p = p.ok_or("the file ends early")?;
        let way = ways.and_then(read).map(|[x, y, z]| Vec3::new(x, y, z));
        out.put(p, way);
    }
    if let Some(place) = place {
        out.points.iter_mut().for_each(|p| *p = place.point(*p));
        out.normals.iter_mut().for_each(|n| *n = place.dir(*n));
        out.eye = Some(place.t);
    }
    // (a file's numbers are metres)
    out.metres();
    Ok(out)
}

/// The scans in an E57 file, in millimetres.
pub fn read(data: &[u8]) -> Result<Vec<Cloud>, String> {
    let bad = || "not an E57 file, or a damaged one".to_string();
    if !data.starts_with(b"ASTM-E57") {
        return Err(bad());
    }
    let size = whole(data, 40, 8)
        .filter(|s| *s > 64 && s.is_power_of_two())
        .ok_or_else(bad)?;
    let whole_page = |p: &&[u8]| p.len() == size;
    let sound = (data.par_chunks(size)).filter(whole_page).all(|p| {
        let (own, sum) = p.split_at(size - 4);
        sum == checksum(own).to_be_bytes()
    });
    if !sound {
        return Err(bad());
    }
    let file = Pages {
        bytes: (data.chunks(size))
            .flat_map(|p| &p[..p.len().min(size - 4)])
            .copied()
            .collect(),
        size,
    };
    let at = file.at(whole(data, 24, 8).ok_or_else(bad)?);
    let long = whole(data, 32, 8).ok_or_else(bad)?;
    let text = file
        .bytes
        .get(at..at.saturating_add(long))
        .ok_or_else(bad)?;
    let root = tree(&String::from_utf8_lossy(text))?;
    let scans = root
        .kid("e57Root")
        .and_then(|r| r.kid("data3D"))
        .ok_or_else(bad)?;
    let mut out = Vec::new();
    for (k, n) in scans.kids.iter().enumerate() {
        out.push(scan(&file, n, k)?);
    }
    out.retain(|c| !c.points.is_empty());
    if out.is_empty() {
        return Err("no points in the file".into());
    }
    Ok(out)
}

#[cfg(test)]
pub(super) mod tests {
    use super::*;

    /// Values packed in `bits` each, the lowest first.
    fn packed(values: &[u64], bits: u32) -> Vec<u8> {
        let mut out = vec![0u8; (values.len() * bits as usize).div_ceil(8)];
        for (i, v) in values.iter().enumerate() {
            for b in 0..bits as usize {
                let at = i * bits as usize + b;
                out[at / 8] |= ((v >> b & 1) as u8) << (at % 8);
            }
        }
        out
    }

    /// A file of one scan: x as 11-bit steps of 1 mm, y as doubles, z as singles, and a mark for
    /// points that are none, in packets of `each` points.
    pub fn file(points: &[[f64; 3]], each: usize) -> Vec<u8> {
        let mut body = vec![0u8; 48];
        let mut packets = Vec::new();
        // (the whole stream of each field, parted at whole bytes as the packets come)
        let x: Vec<u64> = points
            .iter()
            .map(|p| ((p[0] * 1000.0).round() as i64 + 500) as u64)
            .collect();
        let x = packed(&x, 11);
        let none: Vec<u64> = (0..points.len())
            .map(|i| 2 * u64::from(i % 10 == 9))
            .collect();
        let none = packed(&none, 2);
        let n = points.len().div_ceil(each);
        for k in 0..n {
            let own = &points[k * each..((k + 1) * each).min(points.len())];
            let share = |s: &[u8]| s[s.len() * k / n..s.len() * (k + 1) / n].to_vec();
            let streams = [
                share(&x),
                own.iter().flat_map(|p| p[1].to_le_bytes()).collect(),
                own.iter()
                    .flat_map(|p| (p[2] as f32).to_le_bytes())
                    .collect(),
                share(&none),
            ];
            let mut p = vec![1u8, 0, 0, 0, 4, 0];
            streams
                .iter()
                .for_each(|s| p.extend((s.len() as u16).to_le_bytes()));
            streams.iter().for_each(|s| p.extend(s));
            while p.len() % 4 != 0 {
                p.push(0);
            }
            let long = (p.len() - 1) as u16;
            p[2..4].copy_from_slice(&long.to_le_bytes());
            packets.extend(p);
            // (an empty packet between)
            packets.extend([2u8, 0, 7, 0, 0, 0, 0, 0]);
        }
        let place = |at: usize| at / 1020 * 1024 + at % 1020;
        body.extend([1, 0, 0, 0, 0, 0, 0, 0]);
        body.extend((32 + packets.len() as u64).to_le_bytes());
        body.extend((place(80) as u64).to_le_bytes());
        body.extend(0u64.to_le_bytes());
        body.extend(packets);
        let xml = format!(
            "<?xml version=\"1.0\"?><e57Root type=\"Structure\"><data3D type=\"Vector\">\
             <vectorChild type=\"Structure\"><name type=\"String\"><![CDATA[a < b]]></name>\
             <pose type=\"Structure\"><rotation type=\"Structure\"><w type=\"Float\">0.70710678118654757</w>\
             <x type=\"Float\"/><y type=\"Float\"/><z type=\"Float\">0.70710678118654757</z></rotation>\
             <translation type=\"Structure\"><x type=\"Float\">2</x></translation></pose>\
             <points type=\"CompressedVector\" fileOffset=\"48\" recordCount=\"{}\"><prototype type=\"Structure\">\
             <cartesianX type=\"ScaledInteger\" minimum=\"-500\" maximum=\"1500\" scale=\"1e-3\"/>\
             <cartesianY type=\"Float\"/><cartesianZ type=\"Float\" precision=\"single\"/>\
             <cartesianInvalidState type=\"Integer\" minimum=\"0\" maximum=\"2\"/></prototype></points>\
             </vectorChild></data3D></e57Root>",
            points.len()
        );
        let at = body.len();
        body.extend(xml.as_bytes());
        let pages = body.len().div_ceil(1020);
        body[..8].copy_from_slice(b"ASTM-E57");
        body[8..12].copy_from_slice(&1u32.to_le_bytes());
        body[16..24].copy_from_slice(&(pages as u64 * 1024).to_le_bytes());
        body[24..32].copy_from_slice(&(place(at) as u64).to_le_bytes());
        body[32..40].copy_from_slice(&(xml.len() as u64).to_le_bytes());
        body[40..48].copy_from_slice(&1024u64.to_le_bytes());
        body.resize(pages * 1020, 0);
        (body.chunks(1020))
            .flat_map(|p| [p, &checksum(p).to_be_bytes()].concat())
            .collect()
    }

    #[test]
    fn packed_points_come_out_with_their_place() {
        let points: Vec<[f64; 3]> = (0..700)
            .map(|i| {
                [
                    (i % 1400) as f64 * 1e-3 - 0.1,
                    0.01 * i as f64,
                    0.25 * (i % 7) as f64,
                ]
            })
            .collect();
        let got = read(&file(&points, 130)).unwrap();
        assert_eq!(got.len(), 1);
        assert_eq!(got[0].name, "a < b");
        // (each tenth is marked as none; the rest turned a quarter and moved by 2 m)
        let want: Vec<Vec3> = (points.iter().enumerate())
            .filter(|(i, _)| i % 10 != 9)
            .map(|(_, p)| Vec3::new(2.0 - p[1], p[0], p[2]) * 1000.0)
            .collect();
        assert_eq!(got[0].points.len(), want.len());
        for (a, b) in got[0].points.iter().zip(&want) {
            assert!((*a - *b).length() < 1e-9, "{a:?} {b:?}");
        }
        assert_eq!(got[0].eye, Some(Vec3::new(2000.0, 0.0, 0.0)));
        assert!(read(&file(&points, 130)[..2000]).is_err());
        assert!(read(b"ASTM-E57 and nothing").is_err());
    }
}
