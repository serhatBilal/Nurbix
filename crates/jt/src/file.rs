//! The container: file header, table of contents, segments and their (zlib) payloads, and a
//! bounds-checked cursor in the file's byte order.

use std::borrow::Cow;

/// A JT object or segment identifier: U32, U16, U16 in the file's byte order, then 8 bytes.
#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug)]
pub(crate) struct Guid(pub u32, pub u16, pub u16, pub [u8; 8]);

/// The identifiers of the JT core types share their last 12 bytes.
pub(crate) const fn jt_type(a: u32) -> Guid {
    Guid(
        a,
        0x2ac8,
        0x11d1,
        [0x9b, 0x6b, 0x00, 0x80, 0xc7, 0xbb, 0x59, 0x97],
    )
}

/// The element that ends a list of elements.
pub(crate) const END: Guid = Guid(0xffff_ffff, 0xffff, 0xffff, [0xff; 8]);

pub(crate) fn early() -> String {
    "the file ends early (truncated or corrupt)".to_string()
}

/// Reads little- or big-endian values from a byte slice; every read is bounds-checked.
pub(crate) struct Cur<'a> {
    pub b: &'a [u8],
    pub o: usize,
    pub big: bool,
}

macro_rules! num {
    ($name:ident, $t:ty) => {
        pub fn $name(&mut self) -> Result<$t, String> {
            let a = self.arr()?;
            Ok(if self.big {
                <$t>::from_be_bytes(a)
            } else {
                <$t>::from_le_bytes(a)
            })
        }
    };
}

impl<'a> Cur<'a> {
    pub fn new(b: &'a [u8], o: usize, big: bool) -> Self {
        Cur { b, o, big }
    }

    pub fn bytes(&mut self, n: usize) -> Result<&'a [u8], String> {
        let end = self
            .o
            .checked_add(n)
            .filter(|&e| e <= self.b.len())
            .ok_or_else(early)?;
        let s = &self.b[self.o..end];
        self.o = end;
        Ok(s)
    }

    fn arr<const N: usize>(&mut self) -> Result<[u8; N], String> {
        let mut a = [0u8; N];
        a.copy_from_slice(self.bytes(N)?);
        Ok(a)
    }

    pub fn remaining(&self) -> usize {
        self.b.len().saturating_sub(self.o)
    }

    pub fn u8(&mut self) -> Result<u8, String> {
        Ok(self.arr::<1>()?[0])
    }

    num!(i16, i16);
    num!(u16, u16);
    num!(i32, i32);
    num!(u32, u32);
    num!(i64, i64);
    num!(u64, u64);
    num!(f32, f32);
    num!(f64, f64);

    pub fn guid(&mut self) -> Result<Guid, String> {
        Ok(Guid(self.u32()?, self.u16()?, self.u16()?, self.arr()?))
    }

    /// An I32 count of items that must be between 0 and `max`.
    pub fn count(&mut self, max: usize) -> Result<usize, String> {
        let n = self.i32()?;
        if n < 0 || n as usize > max {
            return Err(format!("implausible count {n} (corrupt file)"));
        }
        Ok(n as usize)
    }
}

/// A table of contents entry: where a segment is and what kind it is.
pub(crate) struct Entry {
    pub guid: Guid,
    pub offset: usize,
    pub length: usize,
    pub kind: u32,
}

pub(crate) struct JtFile<'a> {
    pub data: &'a [u8],
    pub big: bool,
    /// The version text of the header, e.g. "Version 9.5 JT".
    pub version: String,
    /// JT 10 layouts (U8 version numbers, third-generation integer packets).
    pub v10: bool,
    pub entries: Vec<Entry>,
}

/// Segment types whose data starts with a compression header (logical element header ZLIB).
const ZLIB_SEGMENTS: [u32; 8] = [1, 2, 3, 4, 17, 18, 20, 24];

/// The most an LSG segment may inflate to.
const MAX_INFLATED: usize = 1 << 29;

/// The version of a JT file from its header: "JT 9.5" and the major number.
pub(crate) fn version(data: &[u8]) -> Result<(String, u32), String> {
    if data.len() < 89 || !data.starts_with(b"Version ") {
        return Err("not a JT file (no JT version header)".into());
    }
    let head: String = data[..80]
        .iter()
        .take_while(|&&b| b != b'\n' && b != 0)
        .map(|&b| b as char)
        .collect();
    let number = head
        .split_whitespace()
        .nth(1)
        .ok_or("not a JT file (no version number)")?;
    let major: u32 = number
        .split('.')
        .next()
        .and_then(|m| m.parse().ok())
        .ok_or_else(|| format!("not a JT file (version '{number}')"))?;
    Ok((format!("JT {number}"), major))
}

impl<'a> JtFile<'a> {
    pub fn open(data: &'a [u8]) -> Result<Self, String> {
        let (version, major) = version(data)?;
        let big = match data[80] {
            0 => false,
            1 => true,
            b => return Err(format!("not a JT file (byte order {b})")),
        };
        let mut c = Cur::new(data, 81, big);
        let _reserved = c.i32()?;
        let toc = if major >= 10 {
            usize::try_from(c.i64()?).map_err(|_| "corrupt table of contents offset")?
        } else {
            usize::try_from(c.i32()?).map_err(|_| "corrupt table of contents offset")?
        };
        let mut t = Cur::new(data, toc, big);
        let n = t.count(data.len() / 28)?;
        let mut entries = Vec::with_capacity(n);
        for _ in 0..n {
            let guid = t.guid()?;
            let (offset, length) = if major >= 10 {
                (t.i64()?, i64::from(t.u32()?))
            } else {
                (i64::from(t.i32()?), i64::from(t.i32()?))
            };
            let attr = t.u32()?;
            let (Ok(offset), Ok(length)) = (usize::try_from(offset), usize::try_from(length))
            else {
                return Err("corrupt table of contents entry".into());
            };
            if length < 24 || offset.checked_add(length).is_none_or(|e| e > data.len()) {
                return Err("a segment lies outside the file (truncated or corrupt)".into());
            }
            entries.push(Entry {
                guid,
                offset,
                length,
                kind: attr >> 24,
            });
        }
        Ok(JtFile {
            data,
            big,
            version,
            v10: major >= 10,
            entries,
        })
    }

    pub fn find(&self, g: Guid) -> Option<&Entry> {
        self.entries.iter().find(|e| e.guid == g)
    }

    /// The data of a segment after its 24-byte header, inflated when compressed.
    pub fn payload(&self, e: &Entry) -> Result<Cow<'a, [u8]>, String> {
        let mut c = Cur::new(self.data, e.offset, self.big);
        let guid = c.guid()?;
        let _kind = c.i32()?;
        let length = c.i32()?;
        if guid != e.guid || usize::try_from(length) != Ok(e.length) {
            return Err("a segment header disagrees with the table of contents (corrupt)".into());
        }
        let end = e.offset + e.length;
        if !ZLIB_SEGMENTS.contains(&e.kind) {
            return Ok(Cow::Borrowed(&self.data[c.o..end]));
        }
        let flag = c.i32()?;
        let clen = c.i32()?;
        let alg = c.u8()?;
        if flag != 2 && flag != 3 || alg == 1 {
            return Ok(Cow::Borrowed(&self.data[c.o.min(end)..end]));
        }
        let clen = usize::try_from(clen).map_err(|_| "corrupt compressed length")?;
        let stop = (c.o + clen.saturating_sub(1)).min(end);
        let raw = &self.data[c.o.min(stop)..stop];
        match alg {
            2 => miniz_oxide::inflate::decompress_to_vec_zlib_with_limit(raw, MAX_INFLATED)
                .map(Cow::Owned)
                .map_err(|e| format!("a compressed segment does not inflate ({:?})", e.status)),
            3 => {
                let mut out = Limited(Vec::new());
                lzma_rs::xz_decompress(&mut std::io::Cursor::new(raw), &mut out)
                    .map(|()| Cow::Owned(out.0))
                    .map_err(|e| format!("a compressed segment does not inflate ({e})"))
            }
            a => Err(format!("unknown compression {a}")),
        }
    }
}

/// A buffer that refuses to grow past `MAX_INFLATED`.
struct Limited(Vec<u8>);

impl std::io::Write for Limited {
    fn write(&mut self, b: &[u8]) -> std::io::Result<usize> {
        if self.0.len() + b.len() > MAX_INFLATED {
            return Err(std::io::Error::other("segment inflates too far"));
        }
        self.0.extend_from_slice(b);
        Ok(b.len())
    }

    fn flush(&mut self) -> std::io::Result<()> {
        Ok(())
    }
}
