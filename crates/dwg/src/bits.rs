//! The bit-coded values of DWG data (ODA specification chapter 2); every read is bounds-checked.

pub(crate) fn early() -> String {
    "the data ends early (truncated or corrupt)".to_string()
}

#[derive(Clone)]
pub(crate) struct Bits<'a> {
    pub b: &'a [u8],
    /// The position in bits.
    pub p: usize,
}

type R<T> = Result<T, String>;

impl<'a> Bits<'a> {
    pub fn at(b: &'a [u8], byte: usize) -> Self {
        Bits { b, p: byte * 8 }
    }

    pub fn bit(&mut self) -> R<u32> {
        let byte = *self.b.get(self.p >> 3).ok_or_else(early)?;
        let v = (byte >> (7 - (self.p & 7))) & 1;
        self.p += 1;
        Ok(u32::from(v))
    }

    pub fn bits(&mut self, n: u32) -> R<u64> {
        let mut v = 0u64;
        for _ in 0..n {
            v = (v << 1) | u64::from(self.bit()?);
        }
        Ok(v)
    }

    pub fn rc(&mut self) -> R<u8> {
        if self.p & 7 == 0 {
            let b = *self.b.get(self.p >> 3).ok_or_else(early)?;
            self.p += 8;
            return Ok(b);
        }
        Ok(self.bits(8)? as u8)
    }

    pub fn raw<const N: usize>(&mut self) -> R<[u8; N]> {
        let mut a = [0u8; N];
        for x in &mut a {
            *x = self.rc()?;
        }
        Ok(a)
    }

    pub fn skip_bytes(&mut self, n: usize) -> R<()> {
        let end = self
            .p
            .checked_add(n.checked_mul(8).ok_or_else(early)?)
            .ok_or_else(early)?;
        if end > self.b.len() * 8 {
            return Err(early());
        }
        self.p = end;
        Ok(())
    }

    pub fn rs(&mut self) -> R<i16> {
        Ok(i16::from_le_bytes(self.raw()?))
    }

    pub fn rl(&mut self) -> R<i32> {
        Ok(i32::from_le_bytes(self.raw()?))
    }

    pub fn rd(&mut self) -> R<f64> {
        Ok(f64::from_le_bytes(self.raw()?))
    }

    pub fn bb(&mut self) -> R<u32> {
        Ok(self.bits(2)? as u32)
    }

    pub fn bs(&mut self) -> R<i32> {
        Ok(match self.bb()? {
            0 => i32::from(self.rs()?),
            1 => i32::from(self.rc()?),
            2 => 0,
            _ => 256,
        })
    }

    pub fn bl(&mut self) -> R<i32> {
        match self.bb()? {
            0 => self.rl(),
            1 => Ok(i32::from(self.rc()?)),
            2 => Ok(0),
            _ => Err("corrupt data: a bit-long of kind 3".into()),
        }
    }

    /// A bit-long-long: a length in three bits (not 3B, as the specification says), then that
    /// many bytes.
    pub fn bll(&mut self) -> R<u64> {
        let n = self.bits(3)?;
        let mut v = 0u64;
        for i in 0..n {
            v |= u64::from(self.rc()?) << (8 * i);
        }
        Ok(v)
    }

    pub fn bd(&mut self) -> R<f64> {
        match self.bb()? {
            0 => self.rd(),
            1 => Ok(1.0),
            2 => Ok(0.0),
            _ => Err("corrupt data: a bit-double of kind 3".into()),
        }
    }

    /// A bit-double with a default.
    pub fn dd(&mut self, default: f64) -> R<f64> {
        let mut d = default.to_le_bytes();
        match self.bb()? {
            0 => {}
            1 => {
                let x: [u8; 4] = self.raw()?;
                d[0..4].copy_from_slice(&x);
            }
            2 => {
                let x: [u8; 6] = self.raw()?;
                d[4..6].copy_from_slice(&x[0..2]);
                d[0..4].copy_from_slice(&x[2..6]);
            }
            _ => return self.rd(),
        }
        Ok(f64::from_le_bytes(d))
    }

    /// A modular char, signed (the 0x40 bit of the last byte).
    pub fn mc(&mut self) -> R<i64> {
        let mut v = 0i64;
        let mut s = 0;
        loop {
            let c = self.rc()?;
            if s > 56 {
                return Err("corrupt data: a modular number too long".into());
            }
            if c & 0x80 == 0 {
                v |= i64::from(c & 0x3f) << s;
                return Ok(if c & 0x40 != 0 { -v } else { v });
            }
            v |= i64::from(c & 0x7f) << s;
            s += 7;
        }
    }

    /// A modular char, unsigned.
    pub fn mcu(&mut self) -> R<u64> {
        let mut v = 0u64;
        let mut s = 0;
        loop {
            let c = self.rc()?;
            if s > 56 {
                return Err("corrupt data: a modular number too long".into());
            }
            v |= u64::from(c & 0x7f) << s;
            s += 7;
            if c & 0x80 == 0 {
                return Ok(v);
            }
        }
    }

    /// A modular short.
    pub fn ms(&mut self) -> R<u64> {
        let mut v = 0u64;
        let mut s = 0;
        loop {
            let x = u16::from_le_bytes(self.raw()?);
            if s > 45 {
                return Err("corrupt data: a modular number too long".into());
            }
            v |= u64::from(x & 0x7fff) << s;
            s += 15;
            if x & 0x8000 == 0 {
                return Ok(v);
            }
        }
    }

    /// A handle: code and value.
    pub fn h(&mut self) -> R<(u8, u64)> {
        let x = self.rc()?;
        let mut v = 0u64;
        for _ in 0..(x & 15) {
            v = (v << 8) | u64::from(self.rc()?);
        }
        Ok((x >> 4, v))
    }

    /// A handle reference, made absolute against the object's own handle.
    pub fn href(&mut self, own: u64) -> R<u64> {
        let (code, v) = self.h()?;
        Ok(match code {
            6 => own.wrapping_add(1),
            8 => own.wrapping_sub(1),
            0xa => own.wrapping_add(v),
            0xc => own.wrapping_sub(v),
            _ => v,
        })
    }

    /// A text of R2004 and before (bit-short length, then the bytes).
    pub fn t(&mut self) -> R<String> {
        let n = usize::try_from(self.bs()?).map_err(|_| "corrupt data: a negative text length")?;
        let mut v = Vec::with_capacity(n.min(4096));
        for _ in 0..n {
            v.push(self.rc()?);
        }
        Ok(v.iter().map(|&c| c as char).collect())
    }

    /// A unicode text (R2007+ string streams).
    pub fn tu(&mut self) -> R<String> {
        let n = usize::try_from(self.bs()?).map_err(|_| "corrupt data: a negative text length")?;
        let mut v = Vec::with_capacity(n.min(4096));
        for _ in 0..n {
            v.push(u16::from_le_bytes(self.raw()?));
        }
        Ok(String::from_utf16_lossy(&v))
    }

    /// A bit extrusion.
    pub fn be(&mut self, ver: u32) -> R<[f64; 3]> {
        if ver >= 15 && self.bit()? == 1 {
            return Ok([0.0, 0.0, 1.0]);
        }
        Ok([self.bd()?, self.bd()?, self.bd()?])
    }

    /// A bit thickness.
    pub fn bt(&mut self, ver: u32) -> R<f64> {
        if ver >= 15 && self.bit()? == 1 {
            return Ok(0.0);
        }
        self.bd()
    }

    pub fn bd3(&mut self) -> R<[f64; 3]> {
        Ok([self.bd()?, self.bd()?, self.bd()?])
    }
}

/// The string stream of data whose `bitsize` bits start at bit `base` (R2007+): its last bit
/// says whether there is one, the 16 bits before it its size (in bits).
pub(crate) fn string_stream<'a>(
    b: &'a [u8],
    base: usize,
    bitsize: usize,
) -> Result<Option<Bits<'a>>, String> {
    let p = base
        .checked_add(bitsize)
        .and_then(|e| e.checked_sub(1))
        .ok_or_else(early)?;
    let mut s = Bits { b, p };
    if s.bit()? == 0 {
        return Ok(None);
    }
    let mut q = p.checked_sub(16).ok_or_else(early)?;
    s.p = q;
    let mut n = u64::from(u16::from_le_bytes(s.raw()?));
    if n & 0x8000 != 0 {
        q = q.checked_sub(16).ok_or_else(early)?;
        s.p = q;
        let hi = u64::from(u16::from_le_bytes(s.raw()?));
        n = (n & 0x7fff) | (hi << 15);
    }
    s.p = q.checked_sub(n as usize).ok_or_else(early)?;
    Ok(Some(s))
}
