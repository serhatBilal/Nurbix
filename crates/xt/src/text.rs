//! The text form: the header, then the node stream (records of 80 columns joined as they are),
//! read field by field by a layout per node type.

use crate::schema::{self, Count, Layout, Slot};
use std::collections::HashMap;
use std::rc::Rc;

/// The most a variable-length count may be (and never more than the data left).
const MAX_COUNT: usize = 50_000_000;

#[derive(Clone, Debug, PartialEq)]
pub(crate) enum Value {
    Int(Option<i64>),
    Real(Option<f64>),
    Char(u8),
    Vector(Option<[f64; 3]>),
    Reals(Vec<f64>),
    List(Vec<Value>),
    Text(String),
}

#[derive(Clone, Debug)]
pub(crate) struct Node {
    pub ty: u16,
    pub vals: Vec<Value>,
}

/// A failure while reading nodes: where, and the node types involved (to try other layouts).
#[derive(Clone, Debug)]
pub(crate) struct ParseError {
    pub msg: String,
    pub node: Option<u16>,
    pub prev: Option<u16>,
}

#[derive(Clone, Debug, Default)]
pub(crate) struct Header {
    pub modeller: String,
    pub schema: String,
    /// The schema number (34000 in `SCH_3400000_34000`).
    pub number: u32,
    /// Whether the file carries its layouts as edits of the base schema.
    pub embedded: bool,
    pub user_field: usize,
    /// Where the nodes start in the body.
    pub start: usize,
    /// Binary data (neutral or typed; `little` for little-endian typed data).
    pub bin: bool,
    pub little: bool,
}

/// The nodes of a file by index, and the layout each node type was read with.
#[derive(Clone, Debug, Default)]
pub(crate) struct Nodes {
    pub map: HashMap<u32, Node>,
    pub layouts: HashMap<u16, Layout>,
}

impl Nodes {
    pub fn get(&self, i: u32) -> Option<&Node> {
        self.map.get(&i)
    }

    fn value<'a>(&'a self, n: &'a Node, name: &str) -> Option<&'a Value> {
        let l = self.layouts.get(&n.ty)?;
        let k = l.iter().position(|s| s.name == name)?;
        n.vals.get(k)
    }

    /// A pointer field: the node index, 0 when null or unresolved.
    pub fn ptr(&self, n: &Node, name: &str) -> u32 {
        match self.value(n, name) {
            Some(Value::Int(Some(v))) if *v > 0 && self.map.contains_key(&(*v as u32)) => *v as u32,
            _ => 0,
        }
    }

    pub fn ptrs(&self, n: &Node, name: &str) -> Vec<u32> {
        match self.value(n, name) {
            Some(Value::List(l)) => l
                .iter()
                .map(|v| match v {
                    Value::Int(Some(i)) if *i > 0 && self.map.contains_key(&(*i as u32)) => {
                        *i as u32
                    }
                    _ => 0,
                })
                .collect(),
            _ => Vec::new(),
        }
    }

    pub fn int(&self, n: &Node, name: &str) -> Option<i64> {
        match self.value(n, name) {
            Some(Value::Int(v)) => *v,
            _ => None,
        }
    }

    pub fn real(&self, n: &Node, name: &str) -> Option<f64> {
        match self.value(n, name) {
            Some(Value::Real(v)) => *v,
            Some(Value::Int(v)) => v.map(|v| v as f64),
            _ => None,
        }
    }

    pub fn reals(&self, n: &Node, name: &str) -> Vec<f64> {
        match self.value(n, name) {
            Some(Value::Reals(v)) => v.clone(),
            Some(Value::List(l)) => l
                .iter()
                .filter_map(|v| match v {
                    Value::Real(r) => *r,
                    Value::Int(i) => i.map(|i| i as f64),
                    _ => None,
                })
                .collect(),
            _ => Vec::new(),
        }
    }

    pub fn ints(&self, n: &Node, name: &str) -> Vec<i64> {
        match self.value(n, name) {
            Some(Value::List(l)) => l
                .iter()
                .filter_map(|v| match v {
                    Value::Int(i) => *i,
                    _ => None,
                })
                .collect(),
            _ => Vec::new(),
        }
    }

    /// A variable-length list of vectors (chart points).
    pub fn vectors(&self, n: &Node, name: &str) -> Vec<[f64; 3]> {
        match self.value(n, name) {
            Some(Value::List(l)) => l
                .iter()
                .filter_map(|v| match v {
                    Value::Vector(Some(p)) => Some(*p),
                    _ => None,
                })
                .collect(),
            _ => Vec::new(),
        }
    }

    pub fn vector(&self, n: &Node, name: &str) -> Option<[f64; 3]> {
        match self.value(n, name) {
            Some(Value::Vector(v)) => *v,
            _ => None,
        }
    }

    pub fn char(&self, n: &Node, name: &str) -> Option<u8> {
        match self.value(n, name) {
            Some(Value::Char(c)) => Some(*c),
            _ => None,
        }
    }

    pub fn text<'a>(&'a self, n: &'a Node, name: &str) -> Option<&'a str> {
        match self.value(n, name) {
            Some(Value::Text(t)) => Some(t),
            _ => None,
        }
    }
}

/// The node stream after the textual header: the records joined. A separating space is never
/// left at the end of a record (the record is cut short and the space starts the next), so
/// the records join as they are; carriage returns are dropped.
pub(crate) fn body(text: &[u8]) -> Result<Vec<u8>, String> {
    if text.starts_with(b"PS\0") {
        // binary data without a header (as JT files embed it)
        return Ok(text.to_vec());
    }
    let mut lines = text.split(|&b| b == b'\n');
    let mut found = false;
    let mut at = 0;
    for l in lines.by_ref() {
        at += l.len() + 1;
        if l.starts_with(b"**END_OF_HEADER") {
            found = true;
            break;
        }
    }
    if !found {
        return Err("not a Parasolid file (no **END_OF_HEADER line)".into());
    }
    if text.get(at..).is_some_and(|r| {
        r.starts_with(b"PS\0") || (r.starts_with(b"B") && r.get(3..5) == Some(b"\0\0"))
    }) {
        // a binary file (.x_b): the data after the text header is taken as it is
        return Ok(text[at..].to_vec());
    }
    let mut out = Vec::with_capacity(text.len());
    for l in lines {
        out.extend(l.iter().filter(|&&b| b != b'\r'));
    }
    out.push(b' ');
    Ok(out)
}

struct Stream<'a> {
    s: &'a [u8],
    i: usize,
    /// Spaces still owed by a `\9` escape.
    spaces: usize,
    /// Binary data (neutral, or typed with `little` endianness).
    bin: bool,
    little: bool,
}

/// The unset values of binary data.
const NULL_INT: i64 = -32764;
const NULL_REAL: f64 = -3.14158e13;

impl<'a> Stream<'a> {
    fn err(&self, what: &str) -> String {
        let a = self.i.min(self.s.len());
        let b = (a + 40).min(self.s.len());
        format!(
            "{what} at {a}: '{}'",
            String::from_utf8_lossy(&self.s[a..b])
        )
    }

    fn bytes<const N: usize>(&mut self) -> Result<[u8; N], String> {
        let end = self.i + N;
        let b = self
            .s
            .get(self.i..end)
            .ok_or_else(|| self.err("the data ends"))?;
        self.i = end;
        let mut a = [0u8; N];
        a.copy_from_slice(b);
        if self.little {
            a.reverse();
        }
        Ok(a)
    }

    fn short(&mut self) -> Result<i16, String> {
        Ok(i16::from_be_bytes(self.bytes()?))
    }

    fn word(&mut self) -> Result<i32, String> {
        Ok(i32::from_be_bytes(self.bytes()?))
    }

    /// A pointer index or positive integer of binary data: one short, or two for big ones.
    fn index(&mut self) -> Result<i64, String> {
        let r = self.short()?;
        if r < 0 {
            let q = self.short()?;
            return Ok(i64::from(q) * 32767 - i64::from(r) - 1);
        }
        Ok(i64::from(r) - 1)
    }

    /// An integer of field type `code`.
    fn typed_int(&mut self, code: u8) -> Result<Option<i64>, String> {
        if !self.bin {
            return self.int();
        }
        let v = match code {
            b'u' => i64::from(self.byte()?),
            b'n' | b'w' => i64::from(self.short()?),
            b'p' => return Ok(Some(self.index()?)),
            _ => i64::from(self.word()?),
        };
        Ok((v != NULL_INT).then_some(v))
    }

    /// A count of field values (variable-length nodes).
    fn var_count(&mut self) -> Result<usize, String> {
        if !self.bin {
            return self.count();
        }
        let n = self.word()?;
        usize::try_from(n)
            .ok()
            .filter(|&n| n <= MAX_COUNT && n <= self.s.len())
            .ok_or_else(|| self.err("a count out of range"))
    }

    fn byte(&mut self) -> Result<u8, String> {
        let b = *self
            .s
            .get(self.i)
            .ok_or_else(|| self.err("the data ends"))?;
        self.i += 1;
        Ok(b)
    }

    fn null(&mut self) -> bool {
        if self.s.get(self.i) == Some(&b'?') {
            self.i += 1;
            true
        } else {
            false
        }
    }

    fn token(&mut self) -> Result<&'a str, String> {
        let rest = &self.s[self.i.min(self.s.len())..];
        let n = rest
            .iter()
            .position(|&b| b == b' ')
            .ok_or_else(|| self.err("no number"))?;
        let t = std::str::from_utf8(&rest[..n]).map_err(|_| self.err("not a number"))?;
        self.i += n + 1;
        Ok(t)
    }

    fn int(&mut self) -> Result<Option<i64>, String> {
        if self.null() {
            return Ok(None);
        }
        let at = self.i;
        let t = self.token()?;
        t.parse::<i64>().map(Some).map_err(|_| {
            self.i = at;
            self.err("not an integer")
        })
    }

    fn count(&mut self) -> Result<usize, String> {
        let n = self.int()?.ok_or_else(|| self.err("an unset count"))?;
        if n < 0 || n as usize > MAX_COUNT || n as usize > self.s.len() {
            return Err(self.err("a count out of range"));
        }
        Ok(n as usize)
    }

    fn real(&mut self) -> Result<Option<f64>, String> {
        if self.bin {
            let v = f64::from_be_bytes(self.bytes()?);
            return Ok(((v - NULL_REAL).abs() > 1e3).then_some(v));
        }
        if self.null() {
            return Ok(None);
        }
        let at = self.i;
        let t = self.token()?;
        // some writers print a negative zero as a lone sign
        if !t.is_empty() && t.bytes().all(|b| matches!(b, b'+' | b'-' | b'.')) {
            return Ok(Some(0.0));
        }
        t.parse::<f64>().map(Some).map_err(|_| {
            self.i = at;
            self.err("not a number")
        })
    }

    /// A character of a char field: `\0`, `\n` (carriage return), `\r` (line feed) and `\\` are
    /// escapes (V12.1 on), `\9` nine spaces (V14 on).
    fn char(&mut self) -> Result<u8, String> {
        if self.bin {
            return self.byte();
        }
        if self.spaces > 0 {
            self.spaces -= 1;
            return Ok(b' ');
        }
        let b = self.byte()?;
        if b != b'\\' {
            return Ok(b);
        }
        Ok(match self.byte()? {
            b'0' => 0,
            b'n' => b'\r',
            b'r' => b'\n',
            b'9' => {
                self.spaces = 8;
                b' '
            }
            other => other,
        })
    }

    fn short_string(&mut self) -> Result<String, String> {
        let n = if self.bin {
            usize::from(self.byte()?)
        } else {
            self.count()?
        };
        let mut v = Vec::with_capacity(n);
        for _ in 0..n {
            v.push(self.char()?);
        }
        Ok(String::from_utf8_lossy(&v).into_owned())
    }

    fn vector(&mut self) -> Result<Option<[f64; 3]>, String> {
        if !self.bin && self.null() {
            return Ok(None);
        }
        let mut v = [0.0; 3];
        let mut unset = false;
        for c in &mut v {
            let r = self.real()?;
            unset |= r.is_none();
            *c = r.unwrap_or(f64::NAN);
        }
        Ok((!unset || !self.bin).then_some(v))
    }

    fn value(&mut self, code: u8) -> Result<Value, String> {
        Ok(match code {
            b'd' | b'n' | b'u' | b'p' | b'w' => Value::Int(self.typed_int(code)?),
            b'f' => Value::Real(self.real()?),
            // binary logicals are 0 and 1, text ones F and T
            b'l' if self.bin => Value::Char(if self.byte()? == 0 { b'F' } else { b'T' }),
            b'c' | b'l' => Value::Char(self.char()?),
            b'v' | b'h' => Value::Vector(self.vector()?),
            b'i' => Value::Reals(vec![
                self.real()?.unwrap_or(f64::NAN),
                self.real()?.unwrap_or(f64::NAN),
            ]),
            b'b' => {
                let mut v = Vec::with_capacity(6);
                for _ in 0..6 {
                    v.push(self.real()?.unwrap_or(f64::NAN));
                }
                Value::Reals(v)
            }
            other => return Err(self.err(&format!("field type '{}'", other as char))),
        })
    }

    fn values(&mut self, code: u8, n: usize) -> Result<Value, String> {
        if code == b'c' {
            let mut v = Vec::with_capacity(n);
            for _ in 0..n {
                v.push(self.char()?);
            }
            return Ok(Value::Text(String::from_utf8_lossy(&v).into_owned()));
        }
        if code == b'f' {
            let mut v = Vec::with_capacity(n.min(1 << 20));
            for _ in 0..n {
                v.push(self.real()?.unwrap_or(f64::NAN));
            }
            return Ok(Value::Reals(v));
        }
        let mut v = Vec::with_capacity(n.min(1 << 20));
        for _ in 0..n {
            v.push(self.value(code)?);
        }
        Ok(Value::List(v))
    }

    /// A field as an embedded schema sends it: name, pointer class, element count, the type
    /// (when not a pointer) and the transmit flag (for a variable-length one).
    fn field_def(&mut self) -> Result<Slot, String> {
        let name = self.short_string()?;
        let (class, n) = if self.bin {
            (i64::from(self.short()?), self.index()?)
        } else {
            (self.int()?.unwrap_or(0), self.int()?.unwrap_or(0))
        };
        let code = if class != 0 {
            b'p'
        } else {
            let t = self.short_string()?;
            *t.as_bytes()
                .first()
                .ok_or_else(|| self.err("an empty field type"))?
        };
        if n == 1 {
            self.byte()?;
        }
        let count = match n {
            0 => Count::Scalar,
            1 => Count::Var,
            n if n > 1 && n < 1 << 15 => Count::Array(n as u16),
            _ => return Err(self.err("a field count out of range")),
        };
        Ok(Slot { name, code, count })
    }
}

/// The header of the node stream: the modeller and schema strings and the user field size.
pub(crate) fn header(body: &[u8]) -> Result<Header, String> {
    let mut st = Stream {
        s: body,
        i: 0,
        spaces: 0,
        bin: false,
        little: false,
    };
    let (modeller, schema) = match st.byte()? {
        b'T' => (st.short_string()?, st.short_string()?),
        b'P' => {
            // "PS" then 0 0 (neutral: big-endian, IEEE) or 0 1 and the machine (typed)
            if st.bytes::<3>()? == [b'S', 0, 1] {
                let m = st.bytes::<3>()?;
                if m[1] != 0 || m[2] != 0 {
                    return Err("binary Parasolid data in a non-IEEE or non-ASCII form".into());
                }
                st.little = m[0] == 1;
            }
            st.bin = true;
            let n = usize::try_from(st.short()?).map_err(|_| st.err("a bad header"))?;
            let modeller = (0..n).map(|_| st.byte()).collect::<Result<Vec<u8>, _>>()?;
            let n = usize::try_from(st.word()?).map_err(|_| st.err("a bad header"))?;
            let schema = (0..n.min(256))
                .map(|_| st.byte())
                .collect::<Result<Vec<u8>, _>>()?;
            (
                String::from_utf8_lossy(&modeller).into_owned(),
                String::from_utf8_lossy(&schema).into_owned(),
            )
        }
        b'B' => {
            // bare binary is the writing machine's own form; the files met are little-endian
            // IEEE with a 4-byte modeller length, which the length and the text after it show
            st.bin = true;
            st.little = true;
            let n = usize::try_from(st.word()?).map_err(|_| st.err("a bad header"))?;
            if n == 0 || n > 200 || st.s.get(st.i + 1) != Some(&b' ') {
                return Err("bare binary Parasolid data of an unknown machine is not read".into());
            }
            let modeller = (0..n).map(|_| st.byte()).collect::<Result<Vec<u8>, _>>()?;
            let n = usize::try_from(st.word()?).map_err(|_| st.err("a bad header"))?;
            let schema = (0..n.min(256))
                .map(|_| st.byte())
                .collect::<Result<Vec<u8>, _>>()?;
            (
                String::from_utf8_lossy(&modeller).into_owned(),
                String::from_utf8_lossy(&schema).into_owned(),
            )
        }
        _ => return Err("not a Parasolid transmit file".into()),
    };
    let parts: Vec<&str> = schema.split('_').collect();
    if parts.first() != Some(&"SCH") || parts.len() < 3 {
        return Err(format!("unexpected schema name '{schema}'"));
    }
    let number = parts[2]
        .parse::<u32>()
        .map_err(|_| format!("unexpected schema name '{schema}'"))?;
    let embedded = parts.len() >= 4;
    if embedded {
        // the most node types
        if st.bin {
            st.short()?;
        } else {
            st.int()?;
        }
    }
    let user_field = if st.bin {
        usize::try_from(st.word()?).map_err(|_| st.err("a bad user field size"))?
    } else {
        st.count()?
    };
    if user_field > 64 {
        return Err("user field too long".into());
    }
    Ok(Header {
        modeller,
        schema,
        number,
        embedded,
        user_field,
        start: st.i,
        bin: st.bin,
        little: st.little,
    })
}

/// Reads the nodes after `h` with `layouts` (for a file with an embedded schema, those of the
/// base, edited as the file says).
pub(crate) fn nodes(
    body: &[u8],
    h: &Header,
    layouts: &HashMap<u16, Layout>,
) -> Result<Nodes, ParseError> {
    let mut st = Stream {
        s: body,
        i: h.start,
        spaces: 0,
        bin: h.bin,
        little: h.little,
    };
    let mut out = Nodes::default();
    let mut prev: Option<u16> = None;
    let fail = |msg: String, node: Option<u16>, prev: Option<u16>| ParseError { msg, node, prev };
    loop {
        let ty = if st.bin {
            st.short().map(|t| Some(i64::from(t)))
        } else {
            st.int()
        };
        let t = match ty {
            Ok(Some(t)) if (1..=u16::MAX as i64).contains(&t) => t as u16,
            Ok(_) => return Err(fail(st.err("no node type"), None, prev)),
            Err(e) => return Err(fail(e, None, prev)),
        };
        if t == 1 {
            // the terminator: an index of 0
            let end = if st.bin {
                st.index().map(Some)
            } else {
                st.int()
            };
            return match end {
                Ok(Some(0)) => Ok(out),
                _ => Err(fail(st.err("a bad terminator"), None, prev)),
            };
        }
        let layout = if h.embedded {
            match out.layouts.get(&t) {
                Some(l) => l.clone(),
                None => {
                    let l = embedded_layout(&mut st, t).map_err(|e| fail(e, Some(t), prev))?;
                    out.layouts.insert(t, l.clone());
                    l
                }
            }
        } else {
            match layouts.get(&t) {
                Some(l) => {
                    out.layouts.entry(t).or_insert_with(|| l.clone());
                    l.clone()
                }
                None => {
                    return Err(fail(
                        st.err(&format!("node type {t} not known for this version")),
                        None,
                        prev,
                    ))
                }
            }
        };
        let read = |st: &mut Stream| -> Result<(u32, Vec<Value>), String> {
            let var = layout.last().is_some_and(|s| s.count == Count::Var);
            let n = if var { st.var_count()? } else { 0 };
            let index = if st.bin { Some(st.index()?) } else { st.int()? };
            let index = index
                .filter(|&i| i > 0)
                .ok_or_else(|| st.err("a bad index"))?;
            let index = u32::try_from(index).map_err(|_| st.err("an index out of range"))?;
            let mut vals = Vec::with_capacity(layout.len());
            for s in layout.iter() {
                vals.push(match s.count {
                    Count::Scalar => st.value(s.code)?,
                    Count::Array(k) => st.values(s.code, k as usize)?,
                    Count::Var => st.values(s.code, n)?,
                });
            }
            for _ in 0..h.user_field {
                st.typed_int(b'd')?;
            }
            Ok((index, vals))
        };
        let (index, vals) = read(&mut st).map_err(|e| fail(e, Some(t), prev))?;
        if out.map.insert(index, Node { ty: t, vals }).is_some() {
            return Err(fail(st.err("an index used twice"), Some(t), prev));
        }
        prev = Some(t);
    }
}

/// The layout of node type `t` as an embedded schema sends it at the type's first node: 255
/// for the base layout, a whole definition for a type the base lacks, else edits of the base.
fn embedded_layout(st: &mut Stream, t: u16) -> Result<Layout, String> {
    let n = if st.bin {
        usize::from(st.byte()?)
    } else {
        st.count()?
    };
    let base = schema::base(t);
    if n == 255 {
        return base.ok_or_else(|| st.err(&format!("node type {t} not in the base schema")));
    }
    // a type new since the base starts with its name (text: a length; binary: not an edit)
    let new = match st.s.get(st.i) {
        Some(b) if st.bin => base.is_none() || !matches!(b, b'C' | b'D' | b'I' | b'A' | b'Z'),
        Some(b) => b.is_ascii_digit(),
        None => false,
    };
    if new {
        // a type new since the base: name, description, then the fields
        st.short_string()?;
        st.short_string()?;
        let mut fields = Vec::with_capacity(n);
        for _ in 0..n {
            fields.push(st.field_def()?);
        }
        return Ok(Rc::new(fields));
    }
    let base = base.ok_or_else(|| st.err(&format!("node type {t} edited but not in the base")))?;
    let mut cur = Vec::with_capacity(n);
    let mut k = 0;
    loop {
        match st.byte()? {
            b'C' => {
                cur.push(
                    base.get(k)
                        .cloned()
                        .ok_or_else(|| st.err("a copy past the base fields"))?,
                );
                k += 1;
            }
            b'D' => k += 1,
            b'I' | b'A' => cur.push(st.field_def()?),
            b'Z' => break,
            other => return Err(st.err(&format!("an edit '{}'", other as char))),
        }
        if cur.len() > n {
            return Err(st.err("more fields than declared"));
        }
    }
    if cur.len() != n {
        return Err(st.err(&format!(
            "{} fields from the edits, {n} declared",
            cur.len()
        )));
    }
    Ok(Rc::new(cur))
}
