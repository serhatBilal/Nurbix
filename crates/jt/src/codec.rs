//! Integer arrays of JT 9 (Int32 Compressed Data Packet Mk. 2: the null, bit-length,
//! arithmetic and chopper codecs), the Lag1 predictor and the hash the file checks them with.

use crate::file::Cur;

/// The most values one packet may hold.
pub(crate) const MAX_VALUES: usize = 1 << 25;
/// Packets nest through chopped fields and out-of-band values; the reference allows three.
const MAX_DEPTH: u32 = 8;

fn bad(what: &str) -> String {
    format!("corrupt integer packet: {what}")
}

/// Bits of 32-bit code text words, most significant first; zeros past the end.
struct Bits<'w> {
    w: &'w [u32],
    i: usize,
    left: u32,
    cur: u32,
    used: u64,
}

impl<'w> Bits<'w> {
    fn new(w: &'w [u32]) -> Self {
        Bits {
            w,
            i: 0,
            left: 0,
            cur: 0,
            used: 0,
        }
    }

    fn bit(&mut self) -> u32 {
        if self.left == 0 {
            self.cur = self.w.get(self.i).copied().unwrap_or(0);
            self.i += 1;
            self.left = 32;
        }
        self.left -= 1;
        self.used += 1;
        (self.cur >> self.left) & 1
    }

    /// `n` ≤ 32 bits as an unsigned number.
    fn u(&mut self, n: u32) -> u32 {
        (0..n).fold(0u32, |v, _| (v << 1) | self.bit())
    }

    /// `n` ≤ 32 bits as a two's complement number.
    fn s(&mut self, n: u32) -> i32 {
        let v = self.u(n);
        if n == 0 || n == 32 {
            v as i32
        } else {
            ((v << (32 - n)) as i32) >> (32 - n)
        }
    }

    /// Reading went well past the code text: the data is corrupt.
    fn overrun(&self) -> bool {
        self.used > self.w.len() as u64 * 32 + 64
    }
}

/// An Int32 Compressed Data Packet: Mk. 2 of JT 9, or the third generation of JT 10 (`v10`:
/// another bit-length layout and probability table, out-of-band values only when the table has
/// an escape, and the move-to-front codec).
pub(crate) fn packet(c: &mut Cur, depth: u32, v10: bool) -> Result<Vec<i32>, String> {
    if depth > MAX_DEPTH {
        return Err(bad("packets nested too deeply"));
    }
    let n = c.count(MAX_VALUES)?;
    if n == 0 {
        return Ok(Vec::new());
    }
    let codec = c.u8()?;
    if codec == 4 {
        // chopper: high and low bit fields coded apart, plus a bias
        let chop = c.u8()?;
        if chop == 0 {
            return packet(c, depth + 1, v10);
        }
        let bias = c.i32()?;
        let span = c.u8()?;
        let hi = packet(c, depth + 1, v10)?;
        let lo = packet(c, depth + 1, v10)?;
        if hi.len() != n || lo.len() != n {
            return Err(bad("chopped fields of different lengths"));
        }
        let shift = u32::from(span.wrapping_sub(chop));
        if shift >= 32 {
            return Err(bad("chopped field wider than 32 bits"));
        }
        return Ok(hi
            .iter()
            .zip(&lo)
            .map(|(&h, &l)| (((h as u32) << shift) | l as u32).wrapping_add(bias as u32) as i32)
            .collect());
    }
    if codec == 5 && v10 {
        // move-to-front: new values come from the first packet (offset -1), others by their
        // place in a window of the 16 most recent
        let values = packet(c, depth + 1, v10)?;
        let offsets = packet(c, depth + 1, v10)?;
        if offsets.len() != n {
            return Err(bad("move-to-front offsets of the wrong length"));
        }
        let mut window: Vec<i32> = Vec::with_capacity(17);
        let mut next = values.iter();
        let mut out = Vec::with_capacity(n);
        for &o in &offsets {
            let v = if o == -1 {
                *next
                    .next()
                    .ok_or_else(|| bad("move-to-front values ran out"))?
            } else {
                let o = usize::try_from(o)
                    .ok()
                    .filter(|&o| o < window.len())
                    .ok_or_else(|| bad("move-to-front offset outside its window"))?;
                window.remove(o)
            };
            window.insert(0, v);
            window.truncate(16);
            out.push(v);
        }
        return Ok(out);
    }
    let bits = c.i32()?;
    let bits = usize::try_from(bits).map_err(|_| bad("negative code text length"))?;
    let nw = bits.div_ceil(32);
    if nw > c.remaining() / 4 {
        return Err(crate::file::early());
    }
    let words = (0..nw).map(|_| c.u32()).collect::<Result<Vec<u32>, _>>()?;
    match codec {
        0 => {
            if words.len() < n {
                return Err(bad("too few values"));
            }
            Ok(words[..n].iter().map(|&w| w as i32).collect())
        }
        1 if v10 => bitlength10(&words, n),
        1 => bitlength(&words, n),
        3 => {
            let table = probability_table(c, v10)?;
            let oob = if !v10 || table.iter().any(|s| s.sym == -2) {
                packet(c, depth + 1, v10)?
            } else {
                Vec::new()
            };
            if bits == 0 {
                // nothing compressed: every value is out of band
                if oob.len() != n {
                    return Err(bad("out-of-band values missing"));
                }
                return Ok(oob);
            }
            arithmetic(&words, &table, n, &oob)
        }
        k => Err(bad(&format!("unknown codec {k}"))),
    }
}

/// The bit-length codec of JT 9: either fixed-width fields above a minimum, or runs of fields
/// around a mean whose width changes from run to run.
fn bitlength(words: &[u32], n: usize) -> Result<Vec<i32>, String> {
    let mut w = Bits::new(words);
    let mut out = Vec::with_capacity(n);
    if w.bit() == 1 {
        let mean = w.s(32);
        let change_bits = w.u(3);
        let run_bits = w.u(3);
        if change_bits == 0 || run_bits == 0 {
            return Err(bad("zero-width bit-length controls"));
        }
        let half = 1i32 << (change_bits - 1);
        let mut width = 0i32;
        while out.len() < n {
            loop {
                let change = w.s(change_bits);
                width = width.wrapping_add(change);
                if change != -half && change != half - 1 {
                    break;
                }
                if w.overrun() {
                    return Err(bad("bit-length data runs past its end"));
                }
            }
            let run = w.u(run_bits) as usize;
            let end = (out.len() + run).min(n);
            if !(0..=32).contains(&width) {
                return Err(bad("bit-length field wider than 32 bits"));
            }
            while out.len() < end {
                out.push(if width == 0 {
                    mean
                } else {
                    w.s(width as u32).wrapping_add(mean)
                });
            }
            if w.overrun() {
                return Err(bad("bit-length data runs past its end"));
            }
        }
    } else {
        let min_bits = w.u(6);
        let max_bits = w.u(6);
        if min_bits > 32 || max_bits > 32 {
            return Err(bad("bit-length bounds wider than 32 bits"));
        }
        let min = w.s(min_bits);
        let max = w.s(max_bits);
        let range = i64::from(max) - i64::from(min);
        if range <= 0 {
            return Ok(vec![min; n]);
        }
        let mut field = 1;
        let mut rest = range >> 1;
        while rest != 0 {
            field += 1;
            rest >>= 1;
        }
        for _ in 0..n {
            out.push(w.u(field).wrapping_add(min as u32) as i32);
        }
        if w.overrun() {
            return Err(bad("bit-length data runs past its end"));
        }
    }
    Ok(out)
}

/// A signed number of JT 10 in 4-bit pieces, least significant first, each followed by a
/// continuation bit.
fn nibbler(w: &mut Bits) -> i32 {
    let (mut v, mut n) = (0u32, 0u32);
    loop {
        v |= w.u(4) << (4 * n);
        n += 1;
        if w.u(1) == 0 || n >= 8 {
            break;
        }
    }
    let width = 4 * n;
    if width < 32 {
        ((v << (32 - width)) as i32) >> (32 - width)
    } else {
        v as i32
    }
}

/// The bit-length codec of JT 10 (reference Annex B.2): fixed-width fields above a minimum, or
/// runs around a mean with 4-bit width changes and 4-bit run lengths.
fn bitlength10(words: &[u32], n: usize) -> Result<Vec<i32>, String> {
    let mut w = Bits::new(words);
    let mut out = Vec::with_capacity(n);
    if w.bit() == 0 {
        let min = nibbler(&mut w);
        let max = nibbler(&mut w);
        let width = 32 - (max.wrapping_sub(min) as u32).leading_zeros();
        for _ in 0..n {
            out.push(w.u(width).wrapping_add(min as u32) as i32);
        }
    } else {
        let mean = nibbler(&mut w);
        let mut width = 0i32;
        while out.len() < n {
            loop {
                let change = w.s(4);
                width = width.wrapping_add(change);
                if change != -8 && change != 7 {
                    break;
                }
                if w.overrun() {
                    return Err(bad("bit-length data runs past its end"));
                }
            }
            if !(0..=32).contains(&width) {
                return Err(bad("bit-length field wider than 32 bits"));
            }
            let end = (out.len() + w.u(4) as usize).min(n);
            while out.len() < end {
                out.push(w.s(width as u32).wrapping_add(mean));
            }
            if w.overrun() {
                return Err(bad("bit-length data runs past its end"));
            }
        }
    }
    if w.overrun() {
        return Err(bad("bit-length data runs past its end"));
    }
    Ok(out)
}

/// One symbol of an arithmetic probability context.
struct Symbol {
    /// -2 is the escape: take the next out-of-band value.
    sym: i32,
    occurrences: u32,
    value: i32,
}

/// Bits of the file itself, most significant first (probability tables are bit-packed and
/// end at a byte boundary).
struct RawBits<'a> {
    b: &'a [u8],
    start: usize,
    n: usize,
}

impl RawBits<'_> {
    fn u(&mut self, k: u32) -> Result<u32, String> {
        let mut v = 0u32;
        for _ in 0..k {
            let at = self.start + (self.n >> 3);
            let byte = *self.b.get(at).ok_or_else(crate::file::early)?;
            v = (v << 1) | u32::from((byte >> (7 - (self.n & 7))) & 1);
            self.n += 1;
        }
        Ok(v)
    }
}

/// An Int32 Probability Context Table, Mk. 2 (JT 9) or of JT 10: an escape bit per entry in
/// place of the symbol field, 7-bit value widths, no next-context field.
fn probability_table(c: &mut Cur, v10: bool) -> Result<Vec<Symbol>, String> {
    let mut r = RawBits {
        b: c.b,
        start: c.o,
        n: 0,
    };
    if v10 {
        let count = r.u(16)?;
        let (ob, vb) = (r.u(6)?, r.u(7)?);
        if ob > 32 || vb > 32 {
            return Err(bad("probability table fields wider than 32 bits"));
        }
        let min = r.u(32)? as i32;
        let mut table = Vec::with_capacity(count as usize);
        for _ in 0..count {
            let sym = if r.u(1)? == 1 { -2 } else { 0 };
            let occurrences = r.u(ob)?;
            let value = (r.u(vb)? as i32).wrapping_add(min);
            table.push(Symbol {
                sym,
                occurrences,
                value,
            });
        }
        c.o = r.start + r.n.div_ceil(8);
        return Ok(table);
    }
    let count = r.u(16)?;
    let (sb, ob, vb) = (r.u(6)?, r.u(6)?, r.u(6)?);
    if sb > 32 || ob > 32 || vb > 32 {
        return Err(bad("probability table fields wider than 32 bits"));
    }
    let min = r.u(32)? as i32;
    let mut table = Vec::with_capacity(count as usize);
    for _ in 0..count {
        let sym = (r.u(sb)? as i32).wrapping_sub(2);
        let occurrences = r.u(ob)?;
        let value = (r.u(vb)? as i32).wrapping_add(min);
        table.push(Symbol {
            sym,
            occurrences,
            value,
        });
    }
    c.o = r.start + r.n.div_ceil(8);
    Ok(table)
}

/// The 16-bit arithmetic decoder of the reference (Appendix C).
fn arithmetic(words: &[u32], table: &[Symbol], n: usize, oob: &[i32]) -> Result<Vec<i32>, String> {
    let mut cum = Vec::with_capacity(table.len());
    let mut total = 0u64;
    for s in table {
        cum.push(total);
        total += u64::from(s.occurrences);
    }
    if total == 0 {
        return Err(bad("empty probability table"));
    }
    let word = |i: usize| words.get(i).copied().unwrap_or(0);
    let mut wi = 1;
    let mut buf = word(0);
    let mut code = buf >> 16;
    buf <<= 16;
    let mut left = 16u32;
    let (mut low, mut high) = (0u32, 0xffffu32);
    let mut out = Vec::with_capacity(n);
    let mut next_oob = oob.iter();
    for _ in 0..n {
        if high < low || code < low || code > high {
            return Err(bad("arithmetic code out of range"));
        }
        let range = u64::from(high - low) + 1;
        let scaled = ((u64::from(code - low) + 1) * total - 1) / range;
        let k = cum.partition_point(|&c| c <= scaled);
        if k == 0 || scaled >= cum[k - 1] + u64::from(table[k - 1].occurrences) {
            return Err(bad("arithmetic symbol not in its table"));
        }
        let s = &table[k - 1];
        let (lo, hi) = (cum[k - 1], cum[k - 1] + u64::from(s.occurrences));
        high = ((i64::from(low) + (range * hi / total) as i64 - 1) & 0xffff) as u32;
        low = ((u64::from(low) + range * lo / total) & 0xffff) as u32;
        loop {
            if (!(high ^ low)) & 0x8000 != 0 {
                // the top bits agree: shift them out
            } else if low & 0x4000 != 0 && high & 0x4000 == 0 {
                // underflow
                code ^= 0x4000;
                low &= 0x3fff;
                high |= 0x4000;
            } else {
                break;
            }
            low = (low << 1) & 0xffff;
            high = ((high << 1) | 1) & 0xffff;
            code = (code << 1) & 0xffff;
            if left == 0 {
                buf = word(wi);
                wi += 1;
                left = 32;
            }
            code |= buf >> 31;
            buf <<= 1;
            left -= 1;
        }
        if s.sym == -2 {
            out.push(
                *next_oob
                    .next()
                    .ok_or_else(|| bad("out-of-band values missing"))?,
            );
        } else {
            out.push(s.value);
        }
    }
    Ok(out)
}

/// The Lag1 predictor: from the fifth value on, each is a difference from the one before.
pub(crate) fn lag1(mut v: Vec<i32>) -> Vec<i32> {
    for i in 4..v.len() {
        v[i] = v[i].wrapping_add(v[i - 1]);
    }
    v
}

fn mix(a: &mut u32, b: &mut u32, c: &mut u32) {
    *a = a.wrapping_sub(*b).wrapping_sub(*c) ^ (*c >> 13);
    *b = b.wrapping_sub(*c).wrapping_sub(*a) ^ (*a << 8);
    *c = c.wrapping_sub(*a).wrapping_sub(*b) ^ (*b >> 13);
    *a = a.wrapping_sub(*b).wrapping_sub(*c) ^ (*c >> 12);
    *b = b.wrapping_sub(*c).wrapping_sub(*a) ^ (*a << 16);
    *c = c.wrapping_sub(*a).wrapping_sub(*b) ^ (*b >> 5);
    *a = a.wrapping_sub(*b).wrapping_sub(*c) ^ (*c >> 3);
    *b = b.wrapping_sub(*c).wrapping_sub(*a) ^ (*a << 10);
    *c = c.wrapping_sub(*a).wrapping_sub(*b) ^ (*b >> 15);
}

/// Bob Jenkins' hash of 32-bit words as JT computes it (the length added is the word count).
pub(crate) fn hash32(k: impl ExactSizeIterator<Item = u32>, seed: u32) -> u32 {
    let len = k.len() as u32;
    let (mut a, mut b, mut c) = (0x9e37_79b9u32, 0x9e37_79b9u32, seed);
    let mut k = k.peekable();
    let mut rest = [0u32; 3];
    let mut n = 0;
    while k.peek().is_some() {
        rest[n] = k.next().unwrap_or(0);
        n += 1;
        if n == 3 {
            a = a.wrapping_add(rest[0]);
            b = b.wrapping_add(rest[1]);
            c = c.wrapping_add(rest[2]);
            mix(&mut a, &mut b, &mut c);
            n = 0;
        }
    }
    c = c.wrapping_add(len);
    if n == 2 {
        b = b.wrapping_add(rest[1]);
    }
    if n >= 1 {
        a = a.wrapping_add(rest[0]);
    }
    mix(&mut a, &mut b, &mut c);
    c
}

/// The same hash over 16-bit values.
pub(crate) fn hash16(k: &[u16], seed: u32) -> u32 {
    let (mut a, mut b, mut c) = (0x9e37_79b9u32, 0x9e37_79b9u32, seed);
    let w = |i: usize| u32::from(k[i]);
    let mut i = 0;
    while k.len() - i >= 6 {
        a = a.wrapping_add(w(i) + (w(i + 1) << 16));
        b = b.wrapping_add(w(i + 2) + (w(i + 3) << 16));
        c = c.wrapping_add(w(i + 4) + (w(i + 5) << 16));
        mix(&mut a, &mut b, &mut c);
        i += 6;
    }
    c = c.wrapping_add(k.len() as u32);
    let r = k.len() - i;
    if r >= 5 {
        c = c.wrapping_add(w(i + 4) << 16);
    }
    if r >= 4 {
        b = b.wrapping_add(w(i + 3) << 16);
    }
    if r >= 3 {
        b = b.wrapping_add(w(i + 2));
    }
    if r >= 2 {
        a = a.wrapping_add(w(i + 1) << 16);
    }
    if r >= 1 {
        a = a.wrapping_add(w(i));
    }
    mix(&mut a, &mut b, &mut c);
    c
}

/// The hash of an array of i32 values.
pub(crate) fn hash_i32(v: &[i32], seed: u32) -> u32 {
    hash32(v.iter().map(|&x| x as u32), seed)
}
