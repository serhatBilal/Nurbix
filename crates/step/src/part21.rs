//! ISO 10303-21 (STEP physical file) syntax: tokenizer and parser.

use std::collections::HashMap;

#[derive(Clone, Debug, PartialEq)]
pub enum Param {
    Null,
    Derived,
    Int(i64),
    Real(f64),
    Str(String),
    Enum(String),
    Ref(u64),
    List(Vec<Param>),
    Typed(String, Vec<Param>),
}

impl Param {
    pub fn f64(&self) -> Option<f64> {
        match self {
            Param::Real(v) => Some(*v),
            Param::Int(v) => Some(*v as f64),
            Param::Typed(_, p) => p.first().and_then(Param::f64),
            _ => None,
        }
    }
    pub fn int(&self) -> Option<i64> {
        match self {
            Param::Int(v) => Some(*v),
            Param::Real(v) if v.fract() == 0.0 => Some(*v as i64),
            _ => None,
        }
    }
    pub fn reference(&self) -> Option<u64> {
        match self {
            Param::Ref(r) => Some(*r),
            _ => None,
        }
    }
    pub fn list(&self) -> Option<&[Param]> {
        match self {
            Param::List(l) => Some(l),
            _ => None,
        }
    }
    pub fn str(&self) -> Option<&str> {
        match self {
            Param::Str(s) => Some(s),
            _ => None,
        }
    }
    /// `.T.` / `.F.` enumerations.
    pub fn bool(&self) -> Option<bool> {
        match self {
            Param::Enum(e) if e == "T" => Some(true),
            Param::Enum(e) if e == "F" => Some(false),
            _ => None,
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Record {
    pub name: String,
    pub params: Vec<Param>,
}

#[derive(Clone, Debug, PartialEq)]
pub enum Entity {
    Simple(Record),
    /// Complex (multiple-inheritance) instance: `( A(..) B(..) )`.
    Complex(Vec<Record>),
}

impl Entity {
    /// Find the sub-record called `name` (for a simple entity: itself).
    pub fn record(&self, name: &str) -> Option<&Record> {
        match self {
            Entity::Simple(r) => (r.name == name).then_some(r),
            Entity::Complex(rs) => rs.iter().find(|r| r.name == name),
        }
    }

    pub fn has(&self, name: &str) -> bool {
        self.record(name).is_some()
    }

    /// Name of the first record (the most specific type for simple entities).
    pub fn primary_name(&self) -> &str {
        match self {
            Entity::Simple(r) => &r.name,
            Entity::Complex(rs) => rs.first().map_or("", |r| &r.name),
        }
    }
}

#[derive(Debug, Default)]
pub struct StepFile {
    pub header: Vec<Record>,
    pub entities: HashMap<u64, Entity>,
    /// Entity ids in file order (deterministic iteration).
    pub order: Vec<u64>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct ParseError {
    pub offset: usize,
    pub message: String,
}

impl std::fmt::Display for ParseError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(
            f,
            "STEP parse error at byte {}: {}",
            self.offset, self.message
        )
    }
}

impl std::error::Error for ParseError {}

struct Lexer<'a> {
    s: &'a [u8],
    pos: usize,
}

type PResult<T> = Result<T, ParseError>;

impl Lexer<'_> {
    fn err<T>(&self, m: impl Into<String>) -> PResult<T> {
        Err(ParseError {
            offset: self.pos,
            message: m.into(),
        })
    }

    fn skip_ws(&mut self) {
        loop {
            self.pos = self.pos.min(self.s.len());
            while self.pos < self.s.len() && self.s[self.pos].is_ascii_whitespace() {
                self.pos += 1;
            }
            if self.s[self.pos..].starts_with(b"/*") {
                match find(&self.s[self.pos + 2..], b"*/") {
                    Some(i) => self.pos += i + 4,
                    None => self.pos = self.s.len(),
                }
            } else {
                break;
            }
        }
    }

    fn peek(&mut self) -> Option<u8> {
        self.skip_ws();
        self.s.get(self.pos).copied()
    }

    fn expect(&mut self, c: u8) -> PResult<()> {
        if self.peek() == Some(c) {
            self.pos += 1;
            Ok(())
        } else {
            self.err(format!("expected '{}'", c as char))
        }
    }

    fn keyword(&mut self) -> PResult<String> {
        self.skip_ws();
        let start = self.pos;
        while self.pos < self.s.len()
            && (self.s[self.pos].is_ascii_alphanumeric() || matches!(self.s[self.pos], b'_' | b'-'))
        {
            self.pos += 1;
        }
        if start == self.pos {
            return self.err("expected keyword");
        }
        Ok(String::from_utf8_lossy(&self.s[start..self.pos]).to_ascii_uppercase())
    }

    fn string(&mut self) -> PResult<String> {
        // positioned on the opening quote
        self.pos += 1;
        let mut out = Vec::new();
        loop {
            match self.s.get(self.pos) {
                None => return self.err("unterminated string"),
                Some(b'\'') if self.s.get(self.pos + 1) == Some(&b'\'') => {
                    out.push(b'\'');
                    self.pos += 2;
                }
                Some(b'\'') => {
                    self.pos += 1;
                    break;
                }
                // a long string goes on in the next line: the break is not of it
                Some(b'\r' | b'\n') => self.pos += 1,
                Some(&c) => {
                    out.push(c);
                    self.pos += 1;
                }
            }
        }
        let text = String::from_utf8_lossy(&out);
        Ok(if text.contains('\\') {
            decode_string(&text)
        } else {
            text.into_owned()
        })
    }

    fn number(&mut self) -> PResult<Param> {
        let start = self.pos;
        let mut real = false;
        if matches!(self.s.get(self.pos), Some(b'+' | b'-')) {
            self.pos += 1;
        }
        while let Some(&c) = self.s.get(self.pos) {
            match c {
                b'0'..=b'9' => {}
                b'.' => real = true,
                b'E' | b'e' => {
                    real = true;
                    if matches!(self.s.get(self.pos + 1), Some(b'+' | b'-')) {
                        self.pos += 1;
                    }
                }
                _ => break,
            }
            self.pos += 1;
        }
        let text = std::str::from_utf8(&self.s[start..self.pos]).unwrap_or("");
        if real {
            text.parse()
                .map(Param::Real)
                .or_else(|_| self.err(format!("bad real '{text}'")))
        } else {
            text.parse()
                .map(Param::Int)
                .or_else(|_| self.err(format!("bad integer '{text}'")))
        }
    }

    fn param(&mut self) -> PResult<Param> {
        match self.peek() {
            None => self.err("unexpected end of file"),
            Some(b'$') => {
                self.pos += 1;
                Ok(Param::Null)
            }
            Some(b'*') => {
                self.pos += 1;
                Ok(Param::Derived)
            }
            Some(b'#') => {
                self.pos += 1;
                let start = self.pos;
                while self.s.get(self.pos).is_some_and(u8::is_ascii_digit) {
                    self.pos += 1;
                }
                std::str::from_utf8(&self.s[start..self.pos])
                    .ok()
                    .and_then(|t| t.parse().ok())
                    .map(Param::Ref)
                    .map_or_else(|| self.err("bad reference"), Ok)
            }
            Some(b'\'') => self.string().map(Param::Str),
            Some(b'.')
                if self
                    .s
                    .get(self.pos + 1)
                    .is_some_and(u8::is_ascii_alphabetic) =>
            {
                self.pos += 1;
                let start = self.pos;
                while self.pos < self.s.len() && self.s[self.pos] != b'.' {
                    self.pos += 1;
                }
                if self.pos >= self.s.len() {
                    return self.err("unterminated enumeration");
                }
                let e = String::from_utf8_lossy(&self.s[start..self.pos]).to_ascii_uppercase();
                self.pos += 1;
                Ok(Param::Enum(e))
            }
            Some(b'(') => self.list().map(Param::List),
            Some(c) if c.is_ascii_digit() || matches!(c, b'+' | b'-' | b'.') => self.number(),
            Some(c) if c.is_ascii_alphabetic() => {
                let name = self.keyword()?;
                if self.peek() == Some(b'(') {
                    Ok(Param::Typed(name, self.list()?))
                } else {
                    Ok(Param::Enum(name))
                }
            }
            Some(c) => self.err(format!("unexpected '{}'", c as char)),
        }
    }

    fn list(&mut self) -> PResult<Vec<Param>> {
        self.expect(b'(')?;
        let mut out = Vec::new();
        if self.peek() == Some(b')') {
            self.pos += 1;
            return Ok(out);
        }
        loop {
            out.push(self.param()?);
            match self.peek() {
                Some(b',') => self.pos += 1,
                Some(b')') => {
                    self.pos += 1;
                    return Ok(out);
                }
                _ => return self.err("expected ',' or ')'"),
            }
        }
    }

    fn record(&mut self) -> PResult<Record> {
        let name = self.keyword()?;
        let params = self.list()?;
        Ok(Record { name, params })
    }
}

/// The text of a string literal with its control directives decoded: `\\`, `\X\hh`
/// (ISO 8859-1), `\S\c` (upper half of the ISO 8859 page chosen by `\P?\`), `\X2\…\X0\`
/// (UTF-16) and `\X4\…\X0\` (UCS-4). A backslash starting nothing valid is kept.
pub fn decode_string(raw: &str) -> String {
    let hex = |s: &str| u32::from_str_radix(s, 16).ok();
    let mut out = String::with_capacity(raw.len());
    let mut page = b'A';
    let mut i = 0;
    while i < raw.len() {
        let rest = &raw[i..];
        let b = rest.as_bytes();
        if rest.starts_with("\\\\") {
            out.push('\\');
            i += 2;
            continue;
        }
        if rest.starts_with("\\X2\\") || rest.starts_with("\\X4\\") {
            let w = if b[2] == b'2' { 4 } else { 8 };
            let mut j = 4;
            let mut codes = Vec::new();
            let mut closed = false;
            while j <= rest.len() {
                if rest[j..].starts_with("\\X0\\") {
                    closed = true;
                    break;
                }
                match rest.get(j..j + w).and_then(hex) {
                    Some(v) => codes.push(v),
                    None => break,
                }
                j += w;
            }
            if closed {
                if w == 4 {
                    let units = codes.iter().map(|&c| c as u16);
                    out.extend(
                        char::decode_utf16(units).map(|c| c.unwrap_or(char::REPLACEMENT_CHARACTER)),
                    );
                } else {
                    out.extend(
                        codes
                            .iter()
                            .map(|&c| char::from_u32(c).unwrap_or(char::REPLACEMENT_CHARACTER)),
                    );
                }
                i += j + 4;
                continue;
            }
        }
        if rest.starts_with("\\X\\") {
            if let Some(c) = rest.get(3..5).and_then(hex).and_then(char::from_u32) {
                out.push(c);
                i += 5;
                continue;
            }
        }
        if rest.starts_with("\\S\\") && b.len() > 3 && b[3].is_ascii() {
            let code = b[3] + 128;
            // ISO 8859-9 (Turkish) differs from Latin-1 in six letters
            let c = match (page, code) {
                (b'I', 0xD0) => 'Ğ',
                (b'I', 0xDD) => 'İ',
                (b'I', 0xDE) => 'Ş',
                (b'I', 0xF0) => 'ğ',
                (b'I', 0xFD) => 'ı',
                (b'I', 0xFE) => 'ş',
                _ => char::from(code),
            };
            out.push(c);
            i += 4;
            continue;
        }
        if b.len() >= 4 && b[1] == b'P' && (b'A'..=b'I').contains(&b[2]) && b[3] == b'\\' {
            page = b[2];
            i += 4;
            continue;
        }
        let c = rest.chars().next().unwrap_or('\\');
        out.push(c);
        i += c.len_utf8();
    }
    out
}

/// A string's content for a string literal: quotes doubled, backslashes escaped, characters
/// outside printable ASCII written as `\X2\…\X0\` (`\X4\` when one is beyond 16 bits).
pub fn encode_string(s: &str) -> String {
    use std::fmt::Write;
    fn flush(out: &mut String, wide: &mut Vec<char>) {
        if wide.is_empty() {
            return;
        }
        if wide.iter().all(|&c| (c as u32) <= 0xFFFF) {
            out.push_str("\\X2\\");
            for &c in wide.iter() {
                let _ = write!(out, "{:04X}", c as u32);
            }
        } else {
            out.push_str("\\X4\\");
            for &c in wide.iter() {
                let _ = write!(out, "{:08X}", c as u32);
            }
        }
        out.push_str("\\X0\\");
        wide.clear();
    }
    let mut out = String::with_capacity(s.len());
    let mut wide = Vec::new();
    for c in s.chars() {
        if (' '..='~').contains(&c) {
            flush(&mut out, &mut wide);
            match c {
                '\'' => out.push_str("''"),
                '\\' => out.push_str("\\\\"),
                _ => out.push(c),
            }
        } else {
            wide.push(c);
        }
    }
    flush(&mut out, &mut wide);
    out
}

fn find(hay: &[u8], needle: &[u8]) -> Option<usize> {
    hay.windows(needle.len()).position(|w| w == needle)
}

pub fn parse(text: &str) -> Result<StepFile, ParseError> {
    let mut lx = Lexer {
        s: text.as_bytes(),
        pos: 0,
    };
    let magic = lx.keyword()?;
    if magic != "ISO-10303-21" {
        return Err(ParseError {
            offset: 0,
            message: "missing ISO-10303-21 header".into(),
        });
    }
    lx.expect(b';')?;
    let mut file = StepFile::default();
    loop {
        let section = lx.keyword()?;
        match section.as_str() {
            "HEADER" => {
                lx.expect(b';')?;
                loop {
                    if lx.peek().is_some()
                        && lx.s[lx.pos..].len() >= 6
                        && lx.s[lx.pos..lx.pos + 6].eq_ignore_ascii_case(b"ENDSEC")
                    {
                        lx.keyword()?;
                        lx.expect(b';')?;
                        break;
                    }
                    file.header.push(lx.record()?);
                    lx.expect(b';')?;
                }
            }
            "DATA" => {
                if lx.peek() == Some(b'(') {
                    lx.list()?;
                }
                lx.expect(b';')?;
                loop {
                    if lx.peek() != Some(b'#') {
                        let kw = lx.keyword()?;
                        if kw != "ENDSEC" {
                            return lx.err("expected ENDSEC");
                        }
                        lx.expect(b';')?;
                        break;
                    }
                    lx.pos += 1;
                    let id = match lx.number()? {
                        Param::Int(i) if i >= 0 => i as u64,
                        _ => return lx.err("bad entity id"),
                    };
                    lx.expect(b'=')?;
                    let entity = if lx.peek() == Some(b'(') {
                        lx.pos += 1;
                        let mut recs = Vec::new();
                        while lx.peek() != Some(b')') {
                            recs.push(lx.record()?);
                        }
                        lx.pos += 1;
                        Entity::Complex(recs)
                    } else {
                        Entity::Simple(lx.record()?)
                    };
                    lx.expect(b';')?;
                    file.order.push(id);
                    file.entities.insert(id, entity);
                }
            }
            "END-ISO-10303-21" => {
                lx.expect(b';')?;
                break;
            }
            other => return lx.err(format!("unknown section '{other}'")),
        }
    }
    Ok(file)
}

#[cfg(test)]
mod tests {
    use super::*;

    const SAMPLE: &str = "ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('A comment; with semicolon'),'2;1');
FILE_SCHEMA(('AUTOMOTIVE_DESIGN { 1 0 10303 214 1 1 1 1 }'));
ENDSEC;
DATA;
/* comment */
#1 = CARTESIAN_POINT('it''s', (0., -1.5E-3, 2));
#2=DIRECTION('',(0.,0.,1.));
#3=(BOUNDED_CURVE()B_SPLINE_CURVE(2,(#1,#1,#1),.UNSPECIFIED.,.F.,.F.)RATIONAL_B_SPLINE_CURVE((1.,0.5,1.)));
#4=EDGE_CURVE('',#5,#5,#6,.T.);
#7=LENGTH_MEASURE_WRAPPER(LENGTH_MEASURE(25.4),$,*);
ENDSEC;
END-ISO-10303-21;
";

    #[test]
    fn parses_header_and_entities() {
        let f = parse(SAMPLE).unwrap();
        assert_eq!(f.header.len(), 2);
        assert_eq!(
            f.header[0].params[0],
            Param::List(vec![Param::Str("A comment; with semicolon".into())])
        );
        assert_eq!(f.entities.len(), 5);
        assert_eq!(f.order, vec![1, 2, 3, 4, 7]);
        let Entity::Simple(p) = &f.entities[&1] else {
            panic!()
        };
        assert_eq!(p.name, "CARTESIAN_POINT");
        assert_eq!(p.params[0], Param::Str("it's".into()));
        let coords = p.params[1].list().unwrap();
        assert_eq!(coords[1].f64(), Some(-1.5e-3));
        assert_eq!(coords[2].f64(), Some(2.0));
    }

    #[test]
    fn complex_entities_and_enums() {
        let f = parse(SAMPLE).unwrap();
        let e = &f.entities[&3];
        assert!(e.has("B_SPLINE_CURVE") && e.has("RATIONAL_B_SPLINE_CURVE") && !e.has("LINE"));
        let r = e.record("RATIONAL_B_SPLINE_CURVE").unwrap();
        assert_eq!(r.params[0].list().unwrap()[1].f64(), Some(0.5));
        let Entity::Simple(ec) = &f.entities[&4] else {
            panic!()
        };
        assert_eq!(ec.params[1].reference(), Some(5));
        assert_eq!(ec.params[4].bool(), Some(true));
        let Entity::Simple(w) = &f.entities[&7] else {
            panic!()
        };
        assert_eq!(
            w.params[0],
            Param::Typed("LENGTH_MEASURE".into(), vec![Param::Real(25.4)])
        );
        assert_eq!(w.params[1], Param::Null);
        assert_eq!(w.params[2], Param::Derived);
    }

    #[test]
    fn a_string_broken_between_lines_is_one() {
        let text = SAMPLE.replace("'it''s'", "'a long na\r\nme, brok\nen'");
        let f = parse(&text).unwrap();
        let Entity::Simple(r) = &f.entities[&1] else {
            panic!("a point");
        };
        assert_eq!(r.params[0], Param::Str("a long name, broken".into()));
    }

    #[test]
    fn string_escapes_decode_and_encode_back() {
        let f = parse(
            "ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\n\
             #1=PRODUCT('G\\X2\\00F6\\X0\\vde \\X2\\230000B1\\X0\\','a\\\\b \\X\\E9 \\PI\\\\S\\~\\S\\^','\\X4\\0001F600\\X0\\','\\Q');\n\
             ENDSEC;\nEND-ISO-10303-21;",
        )
        .unwrap();
        let Entity::Simple(r) = &f.entities[&1] else {
            panic!()
        };
        let s: Vec<&str> = r.params.iter().filter_map(Param::str).collect();
        assert_eq!(s, ["Gövde ⌀±", "a\\b é şŞ", "😀", "\\Q"]);
        for t in ["Gövde ⌀±", "a\\b 'é'", "😀 ı", "plain"] {
            let e = encode_string(t);
            assert!(e.bytes().all(|b| (b' '..=b'~').contains(&b)), "{e}");
            let back = parse(&format!(
                "ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\n#1=PRODUCT('{e}');\nENDSEC;\nEND-ISO-10303-21;"
            ))
            .unwrap();
            let Entity::Simple(r) = &back.entities[&1] else {
                panic!()
            };
            assert_eq!(r.params[0].str(), Some(t));
        }
    }

    #[test]
    fn an_enumeration_cut_short_by_the_end_of_file_is_an_error() {
        assert!(parse("ISO-10303-21;\nDATA;\n#1=FOO(.T").is_err());
        assert!(parse("ISO-10303-21;\nDATA;\n#1=FOO(.TRUE").is_err());
    }

    #[test]
    fn rejects_garbage_with_offset() {
        assert!(parse("hello").is_err());
        let e = parse(
            "ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\n#1=FOO('x';\nENDSEC;\nEND-ISO-10303-21;",
        )
        .unwrap_err();
        assert!(e.offset > 20, "{e}");
    }
}
