//! The three DWG containers: R13–R15 (sections at fixed places), R2004+ (compressed pages,
//! also R2010, R2013, R2018) and R2007 (Reed-Solomon coded pages, another compression). Each
//! gives the header, classes, object map and objects sections as plain bytes.

use crate::bits::early;
use std::collections::HashMap;

type R<T> = Result<T, String>;

/// The sections the reader needs, decoded.
pub(crate) struct Sections<'a> {
    pub header: std::borrow::Cow<'a, [u8]>,
    /// Where the header variables start in `header` (after the sentinel and sizes).
    pub header_start: usize,
    pub classes: std::borrow::Cow<'a, [u8]>,
    /// The object map (handle → offset into `objects`).
    pub map: HashMap<u64, usize>,
    pub objects: std::borrow::Cow<'a, [u8]>,
}

fn le32(b: &[u8], o: usize) -> R<u32> {
    let s = b.get(o..o + 4).ok_or_else(early)?;
    Ok(u32::from_le_bytes([s[0], s[1], s[2], s[3]]))
}

fn le64(b: &[u8], o: usize) -> R<u64> {
    let s = b.get(o..o + 8).ok_or_else(early)?;
    let mut a = [0u8; 8];
    a.copy_from_slice(s);
    Ok(u64::from_le_bytes(a))
}

/// The most a section may decompress to.
const MAX_SECTION: usize = 1 << 28;

/// Handle → offset, from the object map's runs (each run starts afresh from zero, whatever the
/// specification's pseudo-code says).
pub(crate) fn object_map(m: &[u8], base: usize) -> R<HashMap<u64, usize>> {
    let mut out = HashMap::new();
    let mut o = base;
    loop {
        let s = m.get(o..o + 2).ok_or_else(early)?;
        let size = usize::from(u16::from_be_bytes([s[0], s[1]]));
        if size <= 2 {
            return Ok(out);
        }
        let end = o + size;
        if end > m.len() {
            return Err(early());
        }
        let mut b = crate::bits::Bits::at(&m[..end], o + 2);
        let (mut h, mut l) = (0u64, 0i64);
        while b.p / 8 < end {
            h = h.wrapping_add(b.mcu()?);
            l = l.wrapping_add(b.mc()?);
            let at = usize::try_from(l).map_err(|_| "corrupt object map: a negative offset")?;
            out.insert(h, at);
        }
        o = end + 2;
    }
}

/// R13–R15: section locator records at 0x15.
pub(crate) fn r15(data: &[u8]) -> R<Sections<'_>> {
    let n = le32(data, 0x15)? as usize;
    if n > 16 {
        return Err("corrupt section locators".into());
    }
    let mut locs = HashMap::new();
    for i in 0..n {
        let o = 0x19 + 9 * i;
        let rec = *data.get(o).ok_or_else(early)?;
        locs.insert(
            rec,
            (le32(data, o + 1)? as usize, le32(data, o + 5)? as usize),
        );
    }
    let get = |k: u8| locs.get(&k).copied().ok_or("a section locator is missing");
    let (hs, _) = get(0)?;
    let (cs, csize) = get(1)?;
    let (ms, _) = get(2)?;
    let header = data.get(hs..).ok_or_else(early)?;
    let classes = data.get(cs..cs.saturating_add(csize)).ok_or_else(early)?;
    Ok(Sections {
        header: header.into(),
        header_start: 20,
        classes: classes.into(),
        map: object_map(data, ms)?,
        objects: data.into(),
    })
}

/// The 0x6c byte mask of the R2004 file header.
fn magic(n: usize) -> Vec<u8> {
    let mut seed = 1u32;
    (0..n)
        .map(|_| {
            seed = seed.wrapping_mul(0x343fd).wrapping_add(0x269ec3);
            (seed >> 16) as u8
        })
        .collect()
}

/// The R2004 variant of LZ77 (specification 4.7).
pub(crate) fn decompress18(src: &[u8], size: usize) -> R<Vec<u8>> {
    let bad = || "corrupt compressed data".to_string();
    let mut out: Vec<u8> = Vec::with_capacity(size.min(MAX_SECTION));
    let mut i = 0usize;
    let byte = |i: usize| src.get(i).copied().ok_or_else(early);
    // a literal length, or 0 when the byte is an opcode
    let lit_len = |i: &mut usize| -> R<usize> {
        let b = byte(*i)?;
        if b & 0xf0 != 0 {
            return Ok(0);
        }
        *i += 1;
        if b != 0 {
            return Ok(usize::from(b) + 3);
        }
        let mut total = 0x0f;
        loop {
            let b = byte(*i)?;
            *i += 1;
            if b == 0 {
                total += 0xff;
            } else {
                return Ok(total + usize::from(b) + 3);
            }
            if total > MAX_SECTION {
                return Err(bad());
            }
        }
    };
    let long_off = |i: &mut usize| -> R<usize> {
        let b = byte(*i)?;
        *i += 1;
        if b != 0 {
            return Ok(usize::from(b));
        }
        let mut total = 0xff;
        loop {
            let b = byte(*i)?;
            *i += 1;
            if b == 0 {
                total += 0xff;
            } else {
                return Ok(total + usize::from(b));
            }
            if total > MAX_SECTION {
                return Err(bad());
            }
        }
    };
    let two = |i: &mut usize| -> R<(usize, usize)> {
        let (a, b) = (byte(*i)?, byte(*i + 1)?);
        *i += 2;
        Ok((
            (usize::from(a) >> 2) | (usize::from(b) << 6),
            usize::from(a & 3),
        ))
    };
    let n = lit_len(&mut i)?;
    out.extend_from_slice(src.get(i..i + n).ok_or_else(early)?);
    i += n;
    while i < src.len() && out.len() < size {
        let op = byte(i)?;
        i += 1;
        let (count, off, mut lc) = match op {
            0x11 => break,
            0x10 => {
                let c = long_off(&mut i)? + 9;
                let (o, l) = two(&mut i)?;
                (c, o + 0x3fff, l)
            }
            0x12..=0x1f => {
                let (o, l) = two(&mut i)?;
                (usize::from(op & 0x0f) + 2, o + 0x3fff, l)
            }
            0x20 => {
                let c = long_off(&mut i)? + 0x21;
                let (o, l) = two(&mut i)?;
                (c, o, l)
            }
            0x21..=0x3f => {
                let (o, l) = two(&mut i)?;
                (usize::from(op) - 0x1e, o, l)
            }
            0x40..=0xff => {
                let op2 = byte(i)?;
                i += 1;
                (
                    usize::from((op & 0xf0) >> 4) - 1,
                    (usize::from(op2) << 2) | usize::from((op & 0x0c) >> 2),
                    usize::from(op & 3),
                )
            }
            _ => return Err(bad()),
        };
        if lc == 0 {
            lc = lit_len(&mut i)?;
        }
        let start = out.len().checked_sub(off + 1).ok_or_else(bad)?;
        if out.len() + count > MAX_SECTION {
            return Err(bad());
        }
        for k in 0..count {
            out.push(out[start + k]);
        }
        out.extend_from_slice(src.get(i..i + lc).ok_or_else(early)?);
        i += lc;
    }
    out.truncate(size);
    Ok(out)
}

/// R2004+: the decoded file header, page map, section map, then the sections by name.
pub(crate) fn r18(data: &[u8]) -> R<Sections<'static>> {
    let enc = data.get(0x80..0xec).ok_or_else(early)?;
    let h: Vec<u8> = enc.iter().zip(magic(0x6c)).map(|(a, b)| a ^ b).collect();
    if &h[..11] != b"AcFssFcAJMB" {
        return Err("corrupt file header (R2004 format)".into());
    }
    let pm_addr = le64(&h, 0x54)? as usize;
    let sm_id = le32(&h, 0x5c)? as i32;
    let system = |addr: usize| -> R<Vec<u8>> {
        let dsize = le32(data, addr + 4)? as usize;
        let csize = le32(data, addr + 8)? as usize;
        if dsize > MAX_SECTION {
            return Err("corrupt system page".into());
        }
        decompress18(
            data.get(addr + 20..addr + 20 + csize).ok_or_else(early)?,
            dsize,
        )
    };
    let pm = system(pm_addr.checked_add(0x100).ok_or_else(early)?)?;
    let mut pages: HashMap<i32, usize> = HashMap::new();
    let (mut addr, mut o) = (0x100usize, 0usize);
    while o + 8 <= pm.len() {
        let num = le32(&pm, o)? as i32;
        let size = le32(&pm, o + 4)? as usize;
        o += 8;
        if num < 0 {
            o += 16;
        } else {
            pages.insert(num, addr);
        }
        addr = addr.checked_add(size).ok_or_else(early)?;
    }
    let sm = system(*pages.get(&sm_id).ok_or("the section map page is missing")?)?;
    let n = le32(&sm, 0)? as usize;
    let mut o = 20;
    let mut wanted: HashMap<String, Vec<u8>> = HashMap::new();
    for _ in 0..n.min(256) {
        let size = le64(&sm, o)? as usize;
        let pcount = le32(&sm, o + 8)? as usize;
        let max = le32(&sm, o + 12)? as usize;
        let comp = le32(&sm, o + 20)?;
        let name: String = sm
            .get(o + 32..o + 96)
            .ok_or_else(early)?
            .iter()
            .take_while(|&&c| c != 0)
            .map(|&c| c as char)
            .collect();
        o += 96;
        let keep = matches!(
            name.as_str(),
            "AcDb:Header" | "AcDb:Classes" | "AcDb:Handles" | "AcDb:AcDbObjects"
        );
        if size > MAX_SECTION || max > MAX_SECTION {
            return Err("corrupt section map".into());
        }
        let mut out = Vec::new();
        for _ in 0..pcount {
            let pn = le32(&sm, o)? as i32;
            o += 16;
            if !keep {
                continue;
            }
            let pa = *pages.get(&pn).ok_or("a section page is missing")?;
            let mask = 0x4164_536bu32 ^ (pa as u32);
            let csize = (le32(data, pa + 8)? ^ mask) as usize;
            let start = (le32(data, pa + 16)? ^ mask) as usize
                | ((le32(data, pa + 20)? ^ mask) as usize) << 32;
            if start > MAX_SECTION {
                return Err("corrupt page header".into());
            }
            if start > out.len() {
                out.resize(start, 0);
            }
            let body = data.get(pa + 32..pa + 32 + csize).ok_or_else(early)?;
            let page = if comp == 2 {
                decompress18(body, max)?
            } else {
                body.to_vec()
            };
            let take = page.len().min(max);
            if out.len() < start + take {
                out.resize(start + take, 0);
            }
            out[start..start + take].copy_from_slice(&page[..take]);
        }
        if keep {
            out.truncate(size);
            wanted.insert(name, out);
        }
    }
    let mut take = |n: &str| wanted.remove(n).ok_or_else(|| format!("no {n} section"));
    let objects = take("AcDb:AcDbObjects")?;
    let handles = take("AcDb:Handles")?;
    Ok(Sections {
        header: take("AcDb:Header")?.into(),
        header_start: 20,
        classes: take("AcDb:Classes")?.into(),
        map: object_map(&handles, 0)?,
        objects: objects.into(),
    })
}

/// The output order of literal bytes in R2007 compression, for runs of 5 to 32 bytes:
/// (block size, source index); blocks of 1–4 bytes are ordered by `block` itself.
const ORDER: [&[(usize, usize)]; 28] = [
    &[(1, 4), (4, 0)],
    &[(1, 5), (4, 1), (1, 0)],
    &[(2, 5), (4, 1), (1, 0)],
    &[(4, 0), (4, 4)],
    &[(1, 8), (8, 0)],
    &[(1, 9), (8, 1), (1, 0)],
    &[(2, 9), (8, 1), (1, 0)],
    &[(4, 8), (8, 0)],
    &[(1, 12), (4, 8), (8, 0)],
    &[(1, 13), (4, 9), (8, 1), (1, 0)],
    &[(2, 13), (4, 9), (8, 1), (1, 0)],
    &[(8, 8), (8, 0)],
    &[(8, 9), (1, 8), (8, 0)],
    &[(1, 17), (16, 1), (1, 0)],
    &[(3, 16), (16, 0)],
    &[(4, 16), (16, 0)],
    &[(1, 20), (4, 16), (16, 0)],
    &[(2, 20), (4, 16), (16, 0)],
    &[(3, 20), (4, 16), (16, 0)],
    &[(8, 16), (16, 0)],
    &[(8, 17), (1, 16), (16, 0)],
    &[(1, 25), (8, 17), (1, 16), (16, 0)],
    &[(2, 25), (8, 17), (1, 16), (16, 0)],
    &[(4, 24), (8, 16), (16, 0)],
    &[(1, 28), (4, 24), (8, 16), (16, 0)],
    &[(2, 28), (4, 24), (8, 16), (16, 0)],
    &[(1, 30), (4, 26), (8, 18), (16, 2), (2, 0)],
    &[(16, 16), (16, 0)],
];

fn block(n: usize, s: &[u8], out: &mut Vec<u8>) {
    match n {
        1 => out.push(s[0]),
        2 => out.extend_from_slice(&[s[1], s[0]]),
        3 => out.extend_from_slice(&[s[2], s[1], s[0]]),
        4 => out.extend_from_slice(&s[..4]),
        _ => {
            for &(k, i) in ORDER[n - 5] {
                block(k, &s[i..], out);
            }
        }
    }
}

/// The R2007 variant of LZ77 (specification 5.10).
pub(crate) fn decompress21(src: &[u8], size: usize) -> R<Vec<u8>> {
    let bad = || "corrupt compressed data (R2007)".to_string();
    let byte = |i: usize| src.get(i).copied().ok_or_else(early);
    let mut out: Vec<u8> = Vec::with_capacity(size.min(MAX_SECTION));
    let mut op = byte(0)?;
    let (mut i, mut length) = if op & 0xf0 == 0x20 {
        // the opcode and two bytes are skipped; the next byte's low bits are the first length
        (4usize, usize::from(byte(3)? & 7))
    } else {
        (1usize, 0usize)
    };
    let literal_length = |op: u8, i: &mut usize| -> R<usize> {
        let mut length = usize::from(op) + 8;
        if length == 0x17 {
            let n = byte(*i)?;
            *i += 1;
            length += usize::from(n);
            if n == 0xff {
                loop {
                    let n = usize::from(byte(*i)?) | usize::from(byte(*i + 1)?) << 8;
                    *i += 2;
                    length += n;
                    if n != 0xffff || length > MAX_SECTION {
                        break;
                    }
                }
            }
        }
        Ok(length)
    };
    let instructions = |op: u8, i: &mut usize| -> R<(u8, usize, usize)> {
        let mut op = op;
        Ok(match op >> 4 {
            0 => {
                let mut length = usize::from(op & 0xf) + 0x13;
                let off = usize::from(byte(*i)?);
                op = byte(*i + 1)?;
                *i += 2;
                length += usize::from((op >> 3) & 0x10);
                (op, (usize::from(op & 0x78) << 5) + 1 + off, length)
            }
            1 => {
                let length = usize::from(op & 0xf) + 3;
                let off = usize::from(byte(*i)?);
                op = byte(*i + 1)?;
                *i += 2;
                (op, (usize::from(op & 0xf8) << 5) + 1 + off, length)
            }
            2 => {
                let mut off = usize::from(byte(*i)?) | (usize::from(byte(*i + 1)?) << 8);
                *i += 2;
                let mut length = usize::from(op & 7);
                if op & 8 == 0 {
                    op = byte(*i)?;
                    *i += 1;
                    length += usize::from(op & 0xf8);
                } else {
                    off += 1;
                    length += usize::from(byte(*i)?) << 3;
                    op = byte(*i + 1)?;
                    *i += 2;
                    length += (usize::from(op & 0xf8) << 8) + 0x100;
                }
                (op, off, length)
            }
            _ => {
                let length = usize::from(op >> 4);
                let off = usize::from(op & 15);
                op = byte(*i)?;
                *i += 1;
                (op, (usize::from(op & 0xf8) << 1) + off + 1, length)
            }
        })
    };
    while i < src.len() && out.len() < size {
        if length == 0 {
            // the opcode that ended the copies gives the literal length
            length = literal_length(op, &mut i)?;
        }
        let lit = src.get(i..i + length).ok_or_else(early)?;
        let mut k = 0;
        while lit.len() - k >= 32 {
            block(32, &lit[k..], &mut out);
            k += 32;
        }
        if lit.len() > k {
            block(lit.len() - k, &lit[k..], &mut out);
        }
        i += length;
        if i >= src.len() || out.len() >= size {
            break;
        }
        op = byte(i)?;
        i += 1;
        let (o, off, len) = instructions(op, &mut i)?;
        op = o;
        let (mut off, mut len) = (off, len);
        loop {
            let st = out.len().checked_sub(off).ok_or_else(bad)?;
            if out.len() + len > MAX_SECTION {
                return Err(bad());
            }
            for k in 0..len {
                out.push(out[st + k]);
            }
            length = usize::from(op & 7);
            if length != 0 || i >= src.len() {
                break;
            }
            op = byte(i)?;
            i += 1;
            if op >> 4 == 0 {
                break;
            }
            if op >> 4 == 15 {
                op &= 15;
            }
            let (o, f, l) = instructions(op, &mut i)?;
            op = o;
            off = f;
            len = l;
        }
    }
    out.truncate(size);
    Ok(out)
}

/// The data bytes of `blocks` interleaved Reed-Solomon code words of `k` data bytes (no error
/// correction: the parity bytes are dropped).
fn deinterleave(raw: &[u8], blocks: usize, k: usize) -> R<Vec<u8>> {
    if raw.len() < blocks * 255 {
        return Err(early());
    }
    let mut out = Vec::with_capacity(blocks * k);
    for b in 0..blocks {
        for j in 0..k {
            out.push(raw[blocks * j + b]);
        }
    }
    Ok(out)
}

/// R2007: the Reed-Solomon coded file header, page map, section map, then the sections.
pub(crate) fn r21(data: &[u8]) -> R<Sections<'static>> {
    let d = deinterleave(data.get(0x80..0x80 + 3 * 255).ok_or_else(early)?, 3, 239)?;
    let clen = le32(&d, 24)? as i32;
    let body = d
        .get(32..32 + clen.unsigned_abs() as usize)
        .ok_or("corrupt file header (R2007)")?;
    let h = if clen > 0 {
        decompress21(body, 0x110)?
    } else {
        body.to_vec()
    };
    let q = |k: usize| le64(&h, 8 * k).map(|v| v as usize);
    let (pm_cf, pm_off, pm_c, pm_u) = (q(3)?, q(7)?, q(10)?, q(11)?);
    let (sm_c, sm_id, sm_u, sm_cf) = (q(22)?, q(24)?, q(25)?, q(27)?);
    let system = |off: usize, csize: usize, usize_: usize, factor: usize| -> R<Vec<u8>> {
        if csize > MAX_SECTION || usize_ > MAX_SECTION || factor > 1 << 16 {
            return Err("corrupt system page (R2007)".into());
        }
        let aligned = (csize + 7) & !7;
        let blocks = (aligned * factor.max(1)).div_ceil(239);
        let end = off.checked_add(blocks * 255).ok_or_else(early)?;
        let d = deinterleave(data.get(off..end).ok_or_else(early)?, blocks, 239)?;
        let d = &d[..csize.min(d.len())];
        if csize < usize_ {
            decompress21(d, usize_)
        } else {
            Ok(d[..usize_.min(d.len())].to_vec())
        }
    };
    let pm = system(
        pm_off.checked_add(0x480).ok_or_else(early)?,
        pm_c,
        pm_u,
        pm_cf,
    )?;
    let mut pages: HashMap<u64, usize> = HashMap::new();
    let mut off = 0usize;
    for k in (0..pm.len().saturating_sub(15)).step_by(16) {
        let size = le64(&pm, k)? as i64;
        let id = le64(&pm, k + 8)? as i64;
        pages.insert(id.unsigned_abs(), off);
        off = off.wrapping_add(size as usize);
    }
    let so = *pages
        .get(&(sm_id as u64))
        .ok_or("the section map page is missing")?;
    let sm = system(so.checked_add(0x480).ok_or_else(early)?, sm_c, sm_u, sm_cf)?;
    let mut wanted: HashMap<String, Vec<u8>> = HashMap::new();
    let mut k = 0usize;
    while k + 64 <= sm.len() {
        let dsize = le64(&sm, k)? as usize;
        let nlen = le64(&sm, k + 32)? as usize;
        let encoding = le64(&sm, k + 48)?;
        let npages = le64(&sm, k + 56)? as usize;
        k += 64;
        // the name's length is in bytes, its terminating zero included
        let raw = sm.get(k..k + nlen).ok_or_else(early)?;
        let units: Vec<u16> = raw
            .chunks_exact(2)
            .map(|c| u16::from_le_bytes([c[0], c[1]]))
            .take_while(|&c| c != 0)
            .collect();
        let name = String::from_utf16_lossy(&units);
        k += nlen;
        let keep = matches!(
            name.as_str(),
            "AcDb:Header" | "AcDb:Classes" | "AcDb:Handles" | "AcDb:AcDbObjects"
        );
        if dsize > MAX_SECTION || npages > 1 << 16 {
            return Err("corrupt section map (R2007)".into());
        }
        let mut out = Vec::new();
        for _ in 0..npages {
            let doff = le64(&sm, k)? as usize;
            let pid = le64(&sm, k + 16)?;
            let usz = le64(&sm, k + 24)? as usize;
            let csz = le64(&sm, k + 32)? as usize;
            k += 56;
            if !keep {
                continue;
            }
            if doff > MAX_SECTION || usz > MAX_SECTION || csz > MAX_SECTION {
                return Err("corrupt section page (R2007)".into());
            }
            let po = pages
                .get(&pid)
                .ok_or("a section page is missing")?
                .checked_add(0x480)
                .ok_or_else(early)?;
            let aligned = (csz + 7) & !7;
            let blocks = aligned.div_ceil(251);
            let end = po.checked_add(blocks * 255).ok_or_else(early)?;
            let raw = data.get(po..end).ok_or_else(early)?;
            let d = if encoding == 4 {
                deinterleave(raw, blocks, 251)?
            } else {
                raw.to_vec()
            };
            let d = &d[..csz.min(d.len())];
            let page = if csz < usz {
                decompress21(d, usz)?
            } else {
                d[..usz.min(d.len())].to_vec()
            };
            if out.len() < doff + page.len() {
                out.resize(doff + page.len(), 0);
            }
            out[doff..doff + page.len()].copy_from_slice(&page);
        }
        if keep {
            out.truncate(dsize);
            wanted.insert(name, out);
        }
    }
    let mut take = |n: &str| wanted.remove(n).ok_or_else(|| format!("no {n} section"));
    let objects = take("AcDb:AcDbObjects")?;
    let handles = take("AcDb:Handles")?;
    Ok(Sections {
        header: take("AcDb:Header")?.into(),
        header_start: 20,
        classes: take("AcDb:Classes")?.into(),
        map: object_map(&handles, 0)?,
        objects: objects.into(),
    })
}
