//! The IGES file: Start, Global, Directory Entry and Parameter Data sections in the fixed
//! 80-column form, or the compressed form with the last two combined into one Data section.

use crate::Error;

/// One parameter of an entity (or of the global section).
#[derive(Clone, Debug, PartialEq)]
pub enum Param {
    Int(i64),
    Real(f64),
    Str(String),
    /// An empty field: the default value.
    Default,
}

impl Param {
    pub fn f64(&self) -> Option<f64> {
        match self {
            Param::Int(i) => Some(*i as f64),
            Param::Real(r) => Some(*r),
            _ => None,
        }
    }

    pub fn int(&self) -> Option<i64> {
        match self {
            Param::Int(i) => Some(*i),
            Param::Real(r) if r.fract() == 0.0 => Some(*r as i64),
            _ => None,
        }
    }

    pub fn str(&self) -> Option<&str> {
        match self {
            Param::Str(s) => Some(s),
            _ => None,
        }
    }
}

/// A directory entry with its parameters.
#[derive(Clone, Debug, Default)]
pub struct Entity {
    pub ty: i32,
    pub form: i32,
    /// Parameters after the entity type number.
    pub params: Vec<Param>,
    /// Directory pointer of the transformation matrix (0: none).
    pub transform: i64,
    /// Colour number (1..8) or, when negative, minus the pointer of a colour definition.
    pub color: i64,
    pub level: i64,
    /// Blank status, subordinate switch, use flag and hierarchy, two digits each.
    pub status: [u8; 4],
    pub label: String,
}

impl Entity {
    pub fn blanked(&self) -> bool {
        self.status[0] == 1
    }

    /// Physically dependent: only meaningful as part of another entity.
    pub fn dependent(&self) -> bool {
        self.status[1] & 1 == 1
    }
}

#[derive(Clone, Debug)]
pub struct Global {
    pub param_delim: char,
    pub record_delim: char,
    pub fields: Vec<Param>,
}

impl Global {
    fn field(&self, n: usize) -> Option<&Param> {
        self.fields.get(n - 1)
    }

    /// Millimetres per model unit, from the unit flag (field 14) or the unit name (field 15).
    pub fn mm_per_unit(&self) -> f64 {
        let by_flag = match self.field(14).and_then(Param::int).unwrap_or(1) {
            1 => Some(25.4),
            2 => Some(1.0),
            4 => Some(304.8),
            5 => Some(1_609_344.0),
            6 => Some(1000.0),
            7 => Some(1_000_000.0),
            8 => Some(0.0254),
            9 => Some(0.001),
            10 => Some(10.0),
            11 => Some(0.0000254),
            _ => None,
        };
        let by_name = || {
            let name = self.field(15)?.str()?.trim().to_ascii_uppercase();
            Some(match name.as_str() {
                "IN" | "INCH" => 25.4,
                "MM" => 1.0,
                "FT" => 304.8,
                "MI" => 1_609_344.0,
                "M" => 1000.0,
                "KM" => 1_000_000.0,
                "MIL" => 0.0254,
                "UM" => 0.001,
                "CM" => 10.0,
                "UIN" => 0.0000254,
                _ => return None,
            })
        };
        by_flag.or_else(by_name).unwrap_or(1.0)
    }

    /// The smallest distance the sender tells apart (field 19), in model units.
    pub fn resolution(&self) -> Option<f64> {
        self.field(19).and_then(Param::f64).filter(|r| *r > 0.0)
    }
}

#[derive(Clone, Debug)]
pub struct IgesFile {
    pub global: Global,
    /// Entities by directory sequence number: entity `k` has number `2k + 1`.
    pub entities: Vec<Entity>,
}

impl IgesFile {
    /// The entity a directory pointer names.
    pub fn get(&self, de: i64) -> Option<&Entity> {
        if de <= 0 || de % 2 == 0 {
            return None;
        }
        self.entities.get((de as usize - 1) / 2)
    }
}

fn number(tok: &str) -> Option<Param> {
    let t = tok.trim();
    if let Ok(i) = t.parse::<i64>() {
        return Some(Param::Int(i));
    }
    // Fortran style exponents: 1.5D3
    let t = t.replace(['D', 'd'], "E");
    t.parse::<f64>().ok().map(Param::Real)
}

/// The parameters of free-format text, up to the record delimiter.
pub fn parse_params(text: &str, pd: char, rd: char) -> Result<Vec<Param>, Error> {
    let chars: Vec<char> = text.chars().collect();
    let mut out = Vec::new();
    let mut i = 0;
    loop {
        while i < chars.len() && chars[i] == ' ' {
            i += 1;
        }
        // a Hollerith string: count, 'H', then that many characters
        let mut j = i;
        while j < chars.len() && chars[j].is_ascii_digit() {
            j += 1;
        }
        let tok_end = if j > i && j < chars.len() && (chars[j] == 'H' || chars[j] == 'h') {
            let n: usize = chars[i..j].iter().collect::<String>().parse().unwrap_or(0);
            let s0 = j + 1;
            let s1 = (s0 + n).min(chars.len());
            out.push(Param::Str(chars[s0..s1].iter().collect()));
            s1
        } else {
            let mut k = i;
            while k < chars.len() && chars[k] != pd && chars[k] != rd {
                k += 1;
            }
            let tok: String = chars[i..k].iter().collect();
            if tok.trim().is_empty() {
                out.push(Param::Default);
            } else {
                out.push(
                    number(&tok)
                        .ok_or_else(|| Error::Parse(format!("bad parameter '{}'", tok.trim())))?,
                );
            }
            k
        };
        let mut k = tok_end;
        while k < chars.len() && chars[k] == ' ' {
            k += 1;
        }
        match chars.get(k) {
            Some(&c) if c == pd => i = k + 1,
            _ => return Ok(out),
        }
    }
}

fn field(line: &str, n: usize) -> &str {
    line.get(n * 8..n * 8 + 8).unwrap_or("").trim()
}

fn int_field(line: &str, n: usize) -> i64 {
    field(line, n).parse().unwrap_or(0)
}

/// The global section from its text: its own delimiters first, then the fields.
fn global_section(g: &str) -> Result<Global, Error> {
    let delim = |s: &str, default: char| -> (char, usize) {
        let t = s.trim_start();
        let lead = s.len() - t.len();
        if t.starts_with("1H") && t.len() >= 3 {
            let c = t[2..].chars().next().unwrap_or(default);
            (c, lead + 2 + c.len_utf8())
        } else {
            (default, lead)
        }
    };
    let (pd, n1) = delim(g, ',');
    let after = g[n1..].trim_start();
    let after = after.strip_prefix(pd).unwrap_or(after);
    let (rd, n2) = delim(after, ';');
    let rest = &after[n2..];
    let rest = rest.trim_start().strip_prefix(pd).unwrap_or(rest);
    let mut fields = vec![Param::Str(pd.into()), Param::Str(rd.into())];
    if !rest.trim().is_empty() {
        fields.extend(parse_params(rest, pd, rd)?);
    }
    Ok(Global {
        param_delim: pd,
        record_delim: rd,
        fields,
    })
}

/// The four two-digit numbers of a status field.
fn status_digits(status: &str) -> [u8; 4] {
    let digits = |i: usize| {
        status
            .get(i..i + 2)
            .and_then(|s| s.parse().ok())
            .unwrap_or(0)
    };
    if status.len() == 8 {
        [digits(0), digits(2), digits(4), digits(6)]
    } else {
        [0; 4]
    }
}

/// Entity `e` with the parameters of its text (after the entity type, given again there).
fn with_params(mut e: Entity, text: &str, pd: char, rd: char, de: i64) -> Result<Entity, Error> {
    let mut all = parse_params(text, pd, rd)
        .map_err(|err| Error::Parse(format!("entity {de} (type {}): {err}", e.ty)))?;
    if !all.is_empty() {
        all.remove(0);
    }
    e.params = all;
    Ok(e)
}

/// Whether the record of free-format `text` is complete: its record delimiter is there,
/// outside any string.
fn record_complete(text: &str, pd: char, rd: char) -> bool {
    let chars: Vec<char> = text.chars().collect();
    let n = chars.len();
    let mut i = 0;
    loop {
        while i < n && chars[i] == ' ' {
            i += 1;
        }
        let mut j = i;
        while j < n && chars[j].is_ascii_digit() {
            j += 1;
        }
        if j > i && j < n && (chars[j] == 'H' || chars[j] == 'h') {
            let count: usize = chars[i..j].iter().collect::<String>().parse().unwrap_or(0);
            i = match (j + 1).checked_add(count) {
                Some(end) if end <= n => end,
                _ => return false,
            };
        } else {
            while i < n && chars[i] != pd && chars[i] != rd {
                i += 1;
            }
        }
        while i < n && chars[i] == ' ' {
            i += 1;
        }
        match chars.get(i) {
            Some(&c) if c == pd => i += 1,
            Some(&c) => return c == rd,
            None => return false,
        }
    }
}

/// Whether the file is in the compressed form: its first line is the flag section, `C` in
/// column 73.
fn is_compressed(text: &str) -> bool {
    text.lines()
        .find(|l| !l.trim().is_empty())
        .is_some_and(|l| l.get(72..73) == Some("C"))
}

/// A file in the compressed form (Section 2.3): after the flag line the Start and Global
/// sections as in the fixed form, then one Data section, each entity as `D<directory number>`
/// with the directory fields that changed since the entity before (`@<field>_<value>`, up to
/// the record delimiter) and then its parameter data on lines of their own.
fn parse_compressed(text: &str) -> Result<IgesFile, Error> {
    let mut g = String::new();
    let mut data: Vec<&str> = Vec::new();
    for raw in text.lines() {
        let line = raw.trim_end_matches('\r');
        match line.get(72..73) {
            Some("C" | "S") => {}
            Some("G") => g.push_str(&line[..72]),
            Some("T") => break,
            _ if line.trim().is_empty() => {}
            _ => data.push(line),
        }
    }
    let global = global_section(&g)?;
    let (pd, rd) = (global.param_delim, global.record_delim);
    let mut fields: Vec<String> = vec![String::new(); 21];
    let mut entities: Vec<Entity> = Vec::new();
    let mut i = 0;
    while i < data.len() {
        let head = data[i].trim_start();
        let bad = || {
            Error::Parse(format!(
                "data record does not start with D<number>: '{head}'"
            ))
        };
        let rest = head.strip_prefix('D').ok_or_else(bad)?;
        let digits = rest.chars().take_while(char::is_ascii_digit).count();
        let de: i64 = rest[..digits].parse().map_err(|_| bad())?;
        // the directory part runs to a line ending in the record delimiter
        let mut dir = rest[digits..].trim_end().to_string();
        i += 1;
        while !dir.ends_with(rd) {
            let Some(more) = data.get(i) else {
                return Err(Error::Parse(format!("directory entry {de} is not ended")));
            };
            dir.push_str(more.trim_end());
            i += 1;
        }
        dir.pop();
        for spec in dir.split('@').skip(1) {
            let field = spec
                .split_once('_')
                .and_then(|(n, v)| Some((n.trim().parse::<usize>().ok()?, v)))
                .filter(|(n, _)| (1..=20).contains(n));
            let Some((n, v)) = field else {
                return Err(Error::Parse(format!(
                    "entity {de}: bad directory field '@{spec}'"
                )));
            };
            fields[n] = v.trim().to_string();
        }
        // the parameter data: lines up to the one that ends the record
        let mut ptext = String::new();
        loop {
            let Some(more) = data.get(i) else {
                return Err(Error::Parse(format!(
                    "parameters of entity {de} are not ended"
                )));
            };
            ptext.push_str(more);
            i += 1;
            if more.trim_end().ends_with(rd) && record_complete(&ptext, pd, rd) {
                break;
            }
        }
        let int = |n: usize| fields[n].parse::<i64>().unwrap_or(0);
        let e = Entity {
            ty: int(1) as i32,
            form: int(15) as i32,
            transform: int(7),
            color: int(13),
            level: int(5),
            status: status_digits(&format!("{:0>8}", fields[9])),
            label: fields[18].clone(),
            params: Vec::new(),
        };
        // entities stand at their directory numbers; those a file leaves out stay empty
        if de <= 0 || de % 2 == 0 || de as usize > 4 * data.len() + 64 {
            return Err(Error::Parse(format!("bad directory number {de}")));
        }
        let at = (de as usize - 1) / 2;
        if entities.len() <= at {
            entities.resize(at + 1, Entity::default());
        }
        entities[at] = with_params(e, &ptext, pd, rd, de)?;
    }
    Ok(IgesFile { global, entities })
}

/// A file of the fixed form in the compressed form (Section 2.3 of the specification).
pub fn compress(text: &str) -> Result<String, Error> {
    let mut out = format!("{:72}C{:>7}\n", "", 1);
    let mut d: Vec<&str> = Vec::new();
    let mut p: Vec<(i64, &str)> = Vec::new();
    let mut g = String::new();
    let mut end = "";
    for raw in text.lines() {
        let line = raw.trim_end_matches('\r');
        match line.get(72..73) {
            Some("S") => out.push_str(&format!("{line}\n")),
            Some("G") => {
                g.push_str(&line[..72]);
                out.push_str(&format!("{line}\n"));
            }
            Some("D") => d.push(&line[..72]),
            Some("P") => {
                let back = line.get(64..72).unwrap_or("").trim().parse().unwrap_or(0);
                p.push((back, line[..64].trim_end()));
            }
            Some("T") => end = line,
            _ if line.trim().is_empty() => {}
            _ => return Err(Error::Parse("not a file of the fixed form".into())),
        }
    }
    let rd = global_section(&g)?.record_delim;
    let mut last: Vec<String> = vec![String::new(); 21];
    for (k, pair) in d.chunks(2).enumerate() {
        let de = 2 * k as i64 + 1;
        let mut line = format!("D{de}");
        // fields 2, 10, 11 and 20 are not given: pointers and numbers of the fixed form
        for n in (1..=9).chain(12..=19).filter(|n| *n != 2) {
            let value = match pair.get((n - 1) / 10) {
                Some(l) => field(l, (n - 1) % 10),
                None => "",
            };
            if k > 0 && last[n] == value {
                continue;
            }
            last[n] = value.to_string();
            let spec = format!("@{n}_{value}");
            if line.len() + spec.len() > 71 {
                out.push_str(&format!("{line}\n"));
                line.clear();
            }
            line.push_str(&spec);
        }
        out.push_str(&format!("{line}{rd}\n"));
        for (_, text) in p.iter().filter(|(back, _)| *back == de) {
            out.push_str(&format!("{text}\n"));
        }
    }
    out.push_str(&format!("{end}\n"));
    Ok(out)
}

/// Parse a whole file, of the fixed or the compressed form.
pub fn parse(text: &str) -> Result<IgesFile, Error> {
    if is_compressed(text) {
        return parse_compressed(text);
    }
    let mut g = String::new();
    let mut d: Vec<&str> = Vec::new();
    let mut p: Vec<(i64, &str)> = Vec::new();
    for raw in text.lines() {
        let line = raw.trim_end_matches('\r');
        if line.len() < 73 {
            if line.trim().is_empty() {
                continue;
            }
            return Err(Error::Parse(format!(
                "line shorter than 73 columns: '{line}'"
            )));
        }
        let Some(data) = line.get(..72) else {
            return Err(Error::Parse("non-ASCII text in the fixed columns".into()));
        };
        match &line[72..73] {
            "S" | "T" => {}
            "G" => g.push_str(data),
            "D" => d.push(data),
            "P" => {
                let back = line.get(64..72).unwrap_or("").trim().parse().unwrap_or(0);
                p.push((back, line.get(..64).unwrap_or(data)));
            }
            s => return Err(Error::Parse(format!("unknown section letter '{s}'"))),
        }
    }
    let global = global_section(&g)?;
    let (pd, rd) = (global.param_delim, global.record_delim);
    // parameter text of each entity, by directory pointer
    let mut ptext: std::collections::HashMap<i64, String> = std::collections::HashMap::new();
    for (back, data) in p {
        ptext.entry(back).or_default().push_str(data);
    }
    if !d.len().is_multiple_of(2) {
        return Err(Error::Parse("odd number of directory lines".into()));
    }
    let mut entities = Vec::with_capacity(d.len() / 2);
    for (k, pair) in d.chunks(2).enumerate() {
        let (l1, l2) = (pair[0], pair[1]);
        let de = 2 * k as i64 + 1;
        let e = Entity {
            ty: int_field(l1, 0) as i32,
            form: int_field(l2, 4) as i32,
            transform: int_field(l1, 6),
            color: int_field(l2, 2),
            level: int_field(l1, 4),
            status: status_digits(field(l1, 8)),
            label: field(l2, 7).to_string(),
            params: Vec::new(),
        };
        entities.push(match ptext.get(&de) {
            Some(t) => with_params(e, t, pd, rd, de)?,
            None => e,
        });
    }
    Ok(IgesFile { global, entities })
}

/// Number text with a decimal point, as IGES wants reals.
pub fn real(v: f64) -> String {
    if v == 0.0 || !v.is_finite() {
        return "0.".into();
    }
    let a = v.abs();
    if (1e-5..1e15).contains(&a) {
        let s = format!("{v}");
        if s.contains('.') {
            s
        } else {
            s + "."
        }
    } else {
        let s = format!("{v:E}");
        match s.split_once('E') {
            Some((m, e)) if !m.contains('.') => format!("{m}.E{e}"),
            _ => s,
        }
    }
}

/// `s` as a Hollerith string.
pub fn hollerith(s: &str) -> String {
    format!("{}H{s}", s.chars().count())
}

/// Builder of the Directory Entry and Parameter Data sections.
#[derive(Default)]
pub struct Writer {
    d: Vec<String>,
    p: Vec<String>,
}

/// What a directory entry carries besides its type and parameters.
#[derive(Clone, Copy, Default)]
pub struct DeInfo<'a> {
    pub form: i32,
    pub color: i64,
    /// Subordinate switch: 0 independent, 1 physically dependent.
    pub subordinate: u8,
    /// Use flag: 0 geometry, 5 parametric (2D) geometry.
    pub use_flag: u8,
    pub label: &'a str,
}

impl Writer {
    /// Add an entity; returns its directory pointer.
    pub fn add(&mut self, ty: i32, params: &[String], info: DeInfo) -> i64 {
        let de = self.d.len() as i64 + 1;
        let first_p = self.p.len() + 1;
        // wrap the parameters into 64-column lines
        let mut line = String::new();
        let n = params.len();
        let mut tokens = vec![ty.to_string()];
        tokens.extend(params.iter().cloned());
        for (i, t) in tokens.iter().enumerate() {
            let end = if i == n { ';' } else { ',' };
            let tok = format!("{t}{end}");
            if !line.is_empty() && line.len() + tok.len() > 64 {
                self.p.push(std::mem::take(&mut line));
            }
            // a token longer than a line (a long string) is split across lines
            let mut tok = tok.as_str();
            while tok.len() > 64 {
                let cut = (0..=64)
                    .rev()
                    .find(|&c| tok.is_char_boundary(c))
                    .unwrap_or(0);
                self.p.push(tok[..cut].to_string());
                tok = &tok[cut..];
            }
            line.push_str(tok);
        }
        if !line.is_empty() {
            self.p.push(line);
        }
        for k in first_p - 1..self.p.len() {
            let body = format!("{:<64} {:>7}", self.p[k], de);
            self.p[k] = body;
        }
        let count = self.p.len() + 1 - first_p;
        let status = format!("00{:02}{:02}00", info.subordinate, info.use_flag);
        let label: String = info
            .label
            .chars()
            .filter(|c| c.is_ascii())
            .take(8)
            .collect();
        self.d.push(format!(
            "{ty:>8}{first_p:>8}{:>8}{:>8}{:>8}{:>8}{:>8}{:>8}{status:>8}",
            0, 0, 0, 0, 0, 0
        ));
        self.d.push(format!(
            "{ty:>8}{:>8}{:>8}{count:>8}{:>8}{:>8}{:>8}{label:>8}{:>8}",
            0, info.color, info.form, "", "", 0
        ));
        de
    }

    /// The whole file text.
    pub fn finish(self, start: &str, global: &[String]) -> String {
        let mut out = String::new();
        let mut section = |lines: &[String], letter: char| {
            for (i, l) in lines.iter().enumerate() {
                out.push_str(&format!("{l:<72}{letter}{:>7}\n", i + 1));
            }
            lines.len()
        };
        let s_lines = vec![start.chars().filter(|c| c.is_ascii()).take(72).collect()];
        let ns = section(&s_lines, 'S');
        let mut g_lines = Vec::new();
        let mut line = String::new();
        for (i, f) in global.iter().enumerate() {
            let end = if i + 1 == global.len() { ';' } else { ',' };
            let tok = format!("{f}{end}");
            if !line.is_empty() && line.len() + tok.len() > 72 {
                g_lines.push(std::mem::take(&mut line));
            }
            line.push_str(&tok);
        }
        g_lines.push(line);
        let ng = section(&g_lines, 'G');
        let nd = section(&self.d, 'D');
        let np = section(&self.p, 'P');
        let t = format!("S{ns:>7}G{ng:>7}D{nd:>7}P{np:>7}");
        section(&[t], 'T');
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn params_strings_and_reals() {
        let p = parse_params("126,3,1HA,,1.5D2,-2.E-3, 4H a;b;7", ',', ';').unwrap();
        assert_eq!(p[0], Param::Int(126));
        assert_eq!(p[2], Param::Str("A".into()));
        assert_eq!(p[3], Param::Default);
        assert_eq!(p[4], Param::Real(150.0));
        assert_eq!(p[5], Param::Real(-0.002));
        assert_eq!(p[6], Param::Str(" a;b".into()));
        assert_eq!(p.len(), 7);
        for v in [1.0, -0.5, 1e-7, 3.25e20, 123456.0] {
            let s = real(v);
            assert!(s.contains('.'), "{s}");
            assert_eq!(number(&s), Some(Param::Real(v)));
        }
    }

    #[test]
    fn write_then_parse() {
        let mut w = Writer::default();
        let long: Vec<String> = (0..40).map(|i| real(i as f64 * 0.125)).collect();
        let a = w.add(110, &long, DeInfo::default());
        let b = w.add(
            314,
            &["50.".into(), "0.".into(), hollerith("red, very")],
            DeInfo {
                label: "COLOR",
                ..DeInfo::default()
            },
        );
        let text = w.finish(
            "test",
            &[hollerith(","), hollerith(";"), hollerith("x"), "2".into()],
        );
        assert!(text.lines().all(|l| l.len() == 80));
        let f = parse(&text).unwrap();
        assert_eq!(f.entities.len(), 2);
        assert_eq!(f.get(a).unwrap().params.len(), 40);
        assert_eq!(f.get(a).unwrap().params[39], Param::Real(39.0 * 0.125));
        let e = f.get(b).unwrap();
        assert_eq!(e.params[2], Param::Str("red, very".into()));
        assert_eq!(e.label, "COLOR");
        assert_eq!(f.global.fields[2], Param::Str("x".into()));
    }
}
