//! The text of a SAT file: its header and its records, each a kind and the fields after it.

use std::collections::HashMap;

/// One field of a record.
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum Tok {
    /// A number or a word.
    Word(String),
    /// A string of any characters (from 7.0 on).
    Text(String),
    /// A pointer to another record; negative: to none.
    Ref(i64),
    Open,
    Close,
}

#[derive(Clone, Debug)]
pub(crate) struct Record {
    /// What it is, leaf first: `cone-surface`, `tedge-edge`.
    pub kind: String,
    pub toks: Vec<Tok>,
}

impl Record {
    /// What it is at the bottom: `surface`, `edge`.
    pub fn base(&self) -> &str {
        self.kind.rsplit('-').next().unwrap_or("")
    }

    /// What it is most closely: `cone`, `tedge`.
    pub fn leaf(&self) -> &str {
        self.kind.split('-').next().unwrap_or("")
    }
}

#[derive(Debug)]
pub(crate) struct File {
    /// A hundred times the major version and the minor one.
    pub version: i64,
    /// Millimetres in a unit; `None` where the file does not say.
    pub unit: Option<f64>,
    /// The program it is from.
    pub product: String,
    pub records: Vec<Record>,
    /// By the number a pointer gives, where the records are numbered.
    numbers: Option<HashMap<i64, usize>>,
}

/// The newest version whose format was published: 7.0, with its minor releases.
const NEWEST: i64 = 799;
/// Records before this version hold pointers and planes otherwise.
const OLDEST: i64 = 105;

/// The version after which strings are told by `@` and entities carry a number of their own.
pub(crate) const V7: i64 = 700;

struct Scan<'a> {
    data: &'a [u8],
    at: usize,
    strings: bool,
}

impl Scan<'_> {
    /// The next run of characters up to a blank; braces stand by themselves.
    fn word(&mut self) -> Option<&[u8]> {
        while self
            .data
            .get(self.at)
            .is_some_and(|c| c.is_ascii_whitespace())
        {
            self.at += 1;
        }
        let from = self.at;
        while let Some(&c) = self.data.get(self.at) {
            let brace = matches!(c, b'{' | b'}');
            if c.is_ascii_whitespace() || (brace && self.at > from) {
                break;
            }
            self.at += 1;
            if brace {
                break;
            }
        }
        (self.at > from).then(|| &self.data[from..self.at])
    }

    /// `n` characters after one blank.
    fn counted(&mut self, n: usize) -> Result<String, String> {
        let from = (self.at + 1).min(self.data.len());
        let to = from.checked_add(n).filter(|&t| t <= self.data.len());
        let to = to.ok_or("a string runs past the end of the file")?;
        self.at = to;
        Ok(decoded(&self.data[from..to]))
    }

    /// The next field; `None` at the end of a record (`#`) or of the file.
    fn field(&mut self) -> Result<Option<Tok>, String> {
        let strings = self.strings;
        let Some(w) = self.word() else {
            return Ok(None);
        };
        Ok(Some(match w {
            b"#" => return Ok(None),
            b"{" => Tok::Open,
            b"}" => Tok::Close,
            [b'@', n @ ..] if strings && !n.is_empty() && n.iter().all(u8::is_ascii_digit) => {
                let n = std::str::from_utf8(n).ok().and_then(|n| n.parse().ok());
                let n = n.ok_or("a string of an impossible length")?;
                Tok::Text(self.counted(n)?)
            }
            [b'$', n @ ..] => match std::str::from_utf8(n).ok().and_then(|n| n.parse().ok()) {
                Some(n) => Tok::Ref(n),
                None => Tok::Word(decoded(w)),
            },
            _ => Tok::Word(decoded(w)),
        }))
    }

    /// A string of the header: its length, with or without `@`, and its characters.
    fn heading(&mut self) -> Result<String, String> {
        let w = self.word().ok_or("the header is cut short")?;
        let n = w.strip_prefix(b"@").unwrap_or(w);
        let n = std::str::from_utf8(n).ok().and_then(|n| n.parse().ok());
        self.counted(n.ok_or("the header is not that of a SAT file")?)
    }

    fn number(&mut self) -> Option<f64> {
        std::str::from_utf8(self.word()?).ok()?.parse().ok()
    }
}

/// UTF-8 where it is that, or else each byte a character.
fn decoded(bytes: &[u8]) -> String {
    match std::str::from_utf8(bytes) {
        Ok(s) => s.to_string(),
        Err(_) => bytes.iter().map(|&b| b as char).collect(),
    }
}

/// The version `711` as `7.11`.
fn spoken(version: i64) -> String {
    format!("{}.{}", version / 100, version % 100)
}

pub(crate) fn parse(data: &[u8]) -> Result<File, String> {
    let data = data.strip_prefix(b"\xef\xbb\xbf").unwrap_or(data);
    if data.starts_with(b"ACIS BinaryFile") || data.starts_with(b"ASM BinaryFile") {
        return Err("it is a binary SAB file: save it as SAT, the text form".into());
    }
    let mut s = Scan {
        data,
        at: 0,
        strings: false,
    };
    // (the counts of records and of bodies, which may be zero, and whether its past is in it)
    let head: Vec<f64> = (0..4).map_while(|_| s.number()).collect();
    let [version, ..] = head[..] else {
        return Err("it is not a SAT file".into());
    };
    let version = version as i64;
    if head.len() < 4 || version < 100 {
        return Err("it is not a SAT file".into());
    }
    if version < OLDEST {
        return Err(format!(
            "it is of version {}: files from version 1.5 on are read",
            spoken(version)
        ));
    }
    if version > NEWEST {
        return Err(format!(
            "it is of version {}: the format is published up to 7.0, so save it as version 7.0 \
             or older",
            spoken(version)
        ));
    }
    let (mut unit, mut product) = (None, String::new());
    if version >= 200 {
        product = s.heading()?.trim().to_string();
        let _by = s.heading()?;
        let _date = s.heading()?;
        let given = s.number().ok_or("the header gives no unit")?;
        unit = (given.is_finite() && given > 0.0).then_some(given);
        // (the two tolerances)
        for _ in 0..2 {
            s.number().ok_or("the header gives no tolerance")?;
        }
    }
    s.strings = version >= V7;
    let mut records = Vec::new();
    let mut numbers = HashMap::new();
    while let Some(w) = s.word() {
        if w == b"#" {
            continue;
        }
        let mut kind = decoded(w);
        if kind.starts_with("End-of-") || kind.starts_with("Begin-of-") {
            break;
        }
        let number = kind.strip_prefix('-').and_then(|n| n.parse::<i64>().ok());
        if let Some(n) = number {
            numbers.insert(n, records.len());
            kind = decoded(s.word().ok_or("a record without a kind")?);
        }
        let mut toks = Vec::new();
        while let Some(t) = s.field()? {
            toks.push(t);
        }
        records.push(Record { kind, toks });
    }
    if records.is_empty() {
        return Err("there is nothing in it".into());
    }
    Ok(File {
        version,
        unit,
        product,
        records,
        numbers: (!numbers.is_empty()).then_some(numbers),
    })
}

impl File {
    /// Where the record a pointer names is.
    pub fn at(&self, r: i64) -> Option<usize> {
        let i = match &self.numbers {
            Some(n) => *n.get(&r)?,
            None => usize::try_from(r).ok()?,
        };
        (i < self.records.len()).then_some(i)
    }

    /// Its fields from its own on: past the attributes, the number of the entity and the
    /// pattern, which every record of a body begins with.
    pub fn fields(&self, i: usize) -> Fields<'_> {
        let r = &self.records[i];
        let plain = matches!(r.base(), "transform" | "attrib");
        let past = match (self.version >= V7, plain) {
            (false, _) => 1,
            (true, true) => 2,
            (true, false) => 3,
        };
        Fields {
            toks: r.toks.get(past..).unwrap_or(&[]),
        }
    }

    /// The first of the attributes of record `i`.
    pub fn attribute(&self, i: usize) -> Option<usize> {
        match self.records[i].toks.first()? {
            Tok::Ref(r) => self.at(*r),
            _ => None,
        }
    }
}

/// The fields of a record not yet read.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Fields<'a> {
    pub toks: &'a [Tok],
}

impl<'a> Fields<'a> {
    pub fn next(&mut self) -> Option<&'a Tok> {
        let (first, rest) = self.toks.split_first()?;
        self.toks = rest;
        Some(first)
    }

    pub fn peek_number(&self) -> Option<f64> {
        match self.toks.first()? {
            Tok::Word(w) => w.parse().ok(),
            _ => None,
        }
    }

    /// A pointer: `Some(None)` to nothing.
    pub fn pointer(&mut self) -> Option<Option<i64>> {
        match self.toks.first()? {
            Tok::Ref(r) => {
                self.next();
                Some((*r >= 0).then_some(*r))
            }
            _ => None,
        }
    }

    pub fn number(&mut self) -> Option<f64> {
        let v = self.peek_number().filter(|v| v.is_finite())?;
        self.next();
        Some(v)
    }

    pub fn three(&mut self) -> Option<nurbix_nurbs::Vec3> {
        Some(nurbix_nurbs::Vec3::new(
            self.number()?,
            self.number()?,
            self.number()?,
        ))
    }

    pub fn word(&mut self) -> Option<&'a str> {
        match self.next()? {
            Tok::Word(w) => Some(w),
            _ => None,
        }
    }

    /// Whether it runs the other way; older files have `0` and `1` for the two words.
    pub fn reversed(&mut self) -> Option<bool> {
        match self.word()? {
            "forward" | "0" => Some(false),
            "reversed" | "1" => Some(true),
            _ => None,
        }
    }
}
