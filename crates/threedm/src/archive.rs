//! The openNURBS binary archive: little-endian values and nested chunks.

use nurbix_nurbs::Vec3;

pub const TCODE_SHORT: u32 = 0x8000_0000;
pub const TCODE_ENDOFFILE: u32 = 0x0000_7FFF;
pub const TCODE_ANONYMOUS_CHUNK: u32 = 0x4000_8000;
pub const TCODE_OBJECT_TABLE: u32 = 0x1000_0013;
pub const TCODE_INSTANCE_DEFINITION_TABLE: u32 = 0x1000_0021;
pub const TCODE_INSTANCE_DEFINITION_RECORD: u32 = 0x2000_8076;
pub const TCODE_MODEL_ATTRIBUTES_CHUNK: u32 = 0x4000_8002;
pub const TCODE_LAYER_TABLE: u32 = 0x1000_0011;
pub const TCODE_OBJECT_RECORD: u32 = 0x2000_8070;
pub const TCODE_LAYER_RECORD: u32 = 0x2000_8050;
pub const TCODE_SETTINGS_TABLE: u32 = 0x1000_0015;
pub const TCODE_SETTINGS_UNITSANDTOLS: u32 = 0x2000_8031;
pub const TCODE_OBJECT_RECORD_TYPE: u32 = 0x8200_0071;
pub const TCODE_OBJECT_RECORD_ATTRIBUTES: u32 = 0x0200_8072;
pub const TCODE_OPENNURBS_CLASS: u32 = 0x0002_7FFA;
pub const TCODE_OPENNURBS_CLASS_UUID: u32 = 0x0002_FFFB;
pub const TCODE_OPENNURBS_CLASS_DATA: u32 = 0x0002_FFFC;

/// A reader over part of the file (a chunk's data).
#[derive(Clone, Copy)]
pub struct Rd<'a> {
    pub d: &'a [u8],
    pub pos: usize,
    pub end: usize,
    /// The archive version: 1 to 8 (or 50, 60, 70, 80 written as tens).
    pub version: u32,
}

pub type R<T> = Result<T, String>;

fn short(what: &str) -> String {
    format!("the file ends inside {what}")
}

impl<'a> Rd<'a> {
    /// The whole file after its 32-byte header.
    pub fn file(d: &'a [u8]) -> R<Rd<'a>> {
        if d.len() < 32 || &d[..24] != b"3D Geometry File Format " {
            return Err("not a Rhino .3dm file".into());
        }
        let v: u32 = std::str::from_utf8(&d[24..32])
            .ok()
            .and_then(|s| s.trim().parse().ok())
            .ok_or("unreadable .3dm version")?;
        Ok(Rd {
            d,
            pos: 32,
            end: d.len(),
            version: v,
        })
    }

    /// Bytes a chunk length takes: 8 from version 5 on.
    fn length_size(&self) -> usize {
        if self.version >= 50 || (5..10).contains(&self.version) {
            8
        } else {
            4
        }
    }

    pub fn left(&self) -> usize {
        self.end.saturating_sub(self.pos)
    }

    pub fn bytes(&mut self, n: usize) -> R<&'a [u8]> {
        if self.pos + n > self.end {
            return Err(short("a value"));
        }
        let s = &self.d[self.pos..self.pos + n];
        self.pos += n;
        Ok(s)
    }

    pub fn u8(&mut self) -> R<u8> {
        Ok(self.bytes(1)?[0])
    }

    pub fn i32(&mut self) -> R<i32> {
        Ok(i32::from_le_bytes(self.bytes(4)?.try_into().unwrap()))
    }

    pub fn u32(&mut self) -> R<u32> {
        Ok(u32::from_le_bytes(self.bytes(4)?.try_into().unwrap()))
    }

    pub fn f64(&mut self) -> R<f64> {
        Ok(f64::from_le_bytes(self.bytes(8)?.try_into().unwrap()))
    }

    pub fn count(&mut self) -> R<usize> {
        let n = self.i32()?;
        if n < 0 || n as usize > self.left() {
            return Err(format!(
                "a count of {n} where {} bytes are left",
                self.left()
            ));
        }
        Ok(n as usize)
    }

    pub fn point(&mut self) -> R<Vec3> {
        Ok(Vec3::new(self.f64()?, self.f64()?, self.f64()?))
    }

    pub fn interval(&mut self) -> R<(f64, f64)> {
        Ok((self.f64()?, self.f64()?))
    }

    pub fn bbox(&mut self) -> R<(Vec3, Vec3)> {
        Ok((self.point()?, self.point()?))
    }

    pub fn ints(&mut self) -> R<Vec<i32>> {
        let n = self.count()?;
        (0..n).map(|_| self.i32()).collect()
    }

    pub fn doubles(&mut self) -> R<Vec<f64>> {
        let n = self.count()?;
        (0..n).map(|_| self.f64()).collect()
    }

    pub fn points(&mut self) -> R<Vec<Vec3>> {
        let n = self.count()?;
        (0..n).map(|_| self.point()).collect()
    }

    /// A chunk version byte: (major, minor).
    pub fn version_byte(&mut self) -> R<(u8, u8)> {
        let v = self.u8()?;
        Ok((v >> 4, v & 15))
    }

    /// The next chunk: its type code, its value (the length of its data, or a short chunk's
    /// value) and a reader over its data (empty for a short chunk). Moves past it.
    pub fn chunk(&mut self) -> R<(u32, i64, Rd<'a>)> {
        let tc = self.u32()?;
        let v = if self.length_size() == 8 {
            i64::from_le_bytes(self.bytes(8)?.try_into().unwrap())
        } else {
            self.i32()? as i64
        };
        if tc & TCODE_SHORT != 0 {
            let empty = Rd {
                end: self.pos,
                ..*self
            };
            return Ok((tc, v, empty));
        }
        if v < 0 || v as usize > self.left() {
            return Err(format!(
                "a chunk {tc:#x} of {v} bytes where {} are left",
                self.left()
            ));
        }
        let sub = Rd {
            end: self.pos + v as usize,
            ..*self
        };
        self.pos += v as usize;
        Ok((tc, v, sub))
    }

    /// The next chunk, which must be of type `tc`.
    pub fn expect(&mut self, tc: u32) -> R<Rd<'a>> {
        let (got, _, sub) = self.chunk()?;
        if got != tc {
            return Err(format!("chunk {got:#x} where {tc:#x} was expected"));
        }
        Ok(sub)
    }

    /// A string written as a count of UTF-16 units.
    pub fn utf16(&mut self) -> R<String> {
        let n = self.count()?;
        let mut units = Vec::with_capacity(n);
        for _ in 0..n {
            units.push(u16::from_le_bytes(self.bytes(2)?.try_into().unwrap()));
        }
        Ok(String::from_utf16_lossy(&units)
            .trim_end_matches('\0')
            .to_string())
    }
}

/// A UUID as openNURBS stores it (`Data1` u32, `Data2` and `Data3` u16, little-endian, then
/// eight bytes), from its usual text.
pub fn uuid(text: &str) -> [u8; 16] {
    let h: String = text.chars().filter(|c| *c != '-').collect();
    let b: Vec<u8> = (0..16)
        .map(|i| u8::from_str_radix(&h[2 * i..2 * i + 2], 16).unwrap())
        .collect();
    [
        b[3], b[2], b[1], b[0], b[5], b[4], b[7], b[6], b[8], b[9], b[10], b[11], b[12], b[13],
        b[14], b[15],
    ]
}

/// An openNURBS object (a class chunk): its class UUID and a reader over its data.
pub fn object<'a>(r: &mut Rd<'a>) -> R<([u8; 16], Rd<'a>)> {
    let mut c = r.expect(TCODE_OPENNURBS_CLASS)?;
    let mut id = c.expect(TCODE_OPENNURBS_CLASS_UUID)?;
    let u: [u8; 16] = id.bytes(16)?.try_into().unwrap();
    let data = c.expect(TCODE_OPENNURBS_CLASS_DATA)?;
    Ok((u, data))
}
