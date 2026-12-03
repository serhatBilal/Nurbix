//! Just enough ZIP for 3MF packages: entries stored or deflated, no ZIP64.

use crate::Error;

const LOCAL: u32 = 0x0403_4b50;
const CENTRAL: u32 = 0x0201_4b50;
const END: u32 = 0x0605_4b50;

fn u16_at(d: &[u8], i: usize) -> Result<u16, Error> {
    d.get(i..i + 2)
        .map(|b| u16::from_le_bytes([b[0], b[1]]))
        .ok_or_else(|| Error::Parse("ZIP archive cut short".into()))
}

fn u32_at(d: &[u8], i: usize) -> Result<u32, Error> {
    d.get(i..i + 4)
        .map(|b| u32::from_le_bytes([b[0], b[1], b[2], b[3]]))
        .ok_or_else(|| Error::Parse("ZIP archive cut short".into()))
}

/// A ZIP archive of `files` (name, contents), each deflated where that makes it smaller.
pub fn write_zip(files: &[(&str, &[u8])]) -> Vec<u8> {
    let mut out = Vec::new();
    let mut central = Vec::new();
    for &(name, data) in files {
        let crc = crc32fast::hash(data);
        let packed = miniz_oxide::deflate::compress_to_vec(data, 6);
        let (method, body): (u16, &[u8]) = if packed.len() < data.len() {
            (8, &packed)
        } else {
            (0, data)
        };
        let offset = out.len() as u32;
        // the fields both headers share: version, flags, method, time, date (1980-01-01), crc,
        // sizes, name length
        let mut common = Vec::with_capacity(26);
        for v in [20u16, 0, method, 0, 0x21] {
            common.extend_from_slice(&v.to_le_bytes());
        }
        for v in [crc, body.len() as u32, data.len() as u32] {
            common.extend_from_slice(&v.to_le_bytes());
        }
        common.extend_from_slice(&(name.len() as u16).to_le_bytes());
        out.extend_from_slice(&LOCAL.to_le_bytes());
        out.extend_from_slice(&common);
        out.extend_from_slice(&0u16.to_le_bytes()); // no extra field
        out.extend_from_slice(name.as_bytes());
        out.extend_from_slice(body);
        central.extend_from_slice(&CENTRAL.to_le_bytes());
        central.extend_from_slice(&20u16.to_le_bytes()); // made by
        central.extend_from_slice(&common);
        // extra, comment, disk, internal attributes
        for v in [0u16, 0, 0, 0] {
            central.extend_from_slice(&v.to_le_bytes());
        }
        central.extend_from_slice(&0u32.to_le_bytes()); // external attributes
        central.extend_from_slice(&offset.to_le_bytes());
        central.extend_from_slice(name.as_bytes());
    }
    let start = out.len() as u32;
    out.extend_from_slice(&central);
    out.extend_from_slice(&END.to_le_bytes());
    let n = files.len() as u16;
    for v in [0u16, 0, n, n] {
        out.extend_from_slice(&v.to_le_bytes());
    }
    out.extend_from_slice(&(central.len() as u32).to_le_bytes());
    out.extend_from_slice(&start.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes()); // no comment
    out
}

/// The entries of a ZIP archive (name, contents), as its central directory lists them.
pub fn read_zip(data: &[u8]) -> Result<Vec<(String, Vec<u8>)>, Error> {
    // the end record sits in the last 22 bytes, before a comment of up to 64 KiB
    let lowest = data.len().saturating_sub(22 + 65535);
    let end = (lowest..=data.len().saturating_sub(22))
        .rev()
        .find(|&i| data[i..].starts_with(&END.to_le_bytes()))
        .ok_or_else(|| Error::Parse("not a ZIP archive".into()))?;
    let count = u16_at(data, end + 10)? as usize;
    let mut at = u32_at(data, end + 16)? as usize;
    let mut out = Vec::with_capacity(count);
    for _ in 0..count {
        if u32_at(data, at)? != CENTRAL {
            return Err(Error::Parse("broken ZIP directory".into()));
        }
        let method = u16_at(data, at + 10)?;
        let crc = u32_at(data, at + 16)?;
        let packed = u32_at(data, at + 20)? as usize;
        let size = u32_at(data, at + 24)? as usize;
        let name_len = u16_at(data, at + 28)? as usize;
        let skip = u16_at(data, at + 30)? as usize + u16_at(data, at + 32)? as usize;
        let local = u32_at(data, at + 42)? as usize;
        let name = data
            .get(at + 46..at + 46 + name_len)
            .map(|b| String::from_utf8_lossy(b).into_owned())
            .ok_or_else(|| Error::Parse("ZIP archive cut short".into()))?;
        at += 46 + name_len + skip;
        if u32_at(data, local)? != LOCAL {
            return Err(Error::Parse(format!("broken ZIP entry {name}")));
        }
        let start =
            local + 30 + u16_at(data, local + 26)? as usize + u16_at(data, local + 28)? as usize;
        let body = data
            .get(start..start + packed)
            .ok_or_else(|| Error::Parse(format!("ZIP entry {name} cut short")))?;
        let content = match method {
            0 => body.to_vec(),
            8 => miniz_oxide::inflate::decompress_to_vec_with_limit(body, size.max(1))
                .map_err(|e| Error::Parse(format!("ZIP entry {name}: {e:?}")))?,
            m => {
                return Err(Error::Parse(format!(
                    "ZIP entry {name}: compression method {m} not supported"
                )))
            }
        };
        if crc32fast::hash(&content) != crc {
            return Err(Error::Parse(format!("ZIP entry {name}: checksum mismatch")));
        }
        out.push((name, content));
    }
    Ok(out)
}
