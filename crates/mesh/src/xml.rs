//! A small XML reader for 3MF model files: elements and their attributes, in document order
//! (text, comments and declarations are skipped). Names lose their namespace prefix.

use crate::Error;

#[derive(Debug, PartialEq)]
pub(crate) enum Event {
    /// An element opens (`empty`: it closes at once, `<a/>`).
    Start {
        name: String,
        attrs: Vec<(String, String)>,
        empty: bool,
    },
    End(String),
}

impl Event {
    /// The value of attribute `key` of a start event.
    pub(crate) fn attr(&self, key: &str) -> Option<&str> {
        match self {
            Event::Start { attrs, .. } => attrs
                .iter()
                .find(|(k, _)| k == key)
                .map(|(_, v)| v.as_str()),
            Event::End(_) => None,
        }
    }
}

fn local(name: &str) -> String {
    name.rsplit(':').next().unwrap_or(name).to_string()
}

/// Text with the five named entities and character references replaced.
pub(crate) fn unescape(s: &str) -> String {
    if !s.contains('&') {
        return s.to_string();
    }
    let mut out = String::with_capacity(s.len());
    let mut rest = s;
    while let Some(i) = rest.find('&') {
        out.push_str(&rest[..i]);
        rest = &rest[i..];
        let Some(j) = rest.find(';') else {
            break;
        };
        let ent = &rest[1..j];
        let ch = match ent {
            "amp" => Some('&'),
            "lt" => Some('<'),
            "gt" => Some('>'),
            "quot" => Some('"'),
            "apos" => Some('\''),
            _ if ent.starts_with("#x") || ent.starts_with("#X") => {
                u32::from_str_radix(&ent[2..], 16)
                    .ok()
                    .and_then(char::from_u32)
            }
            _ if ent.starts_with('#') => ent[1..].parse().ok().and_then(char::from_u32),
            _ => None,
        };
        match ch {
            Some(c) => {
                out.push(c);
                rest = &rest[j + 1..];
            }
            None => {
                out.push('&');
                rest = &rest[1..];
            }
        }
    }
    out.push_str(rest);
    out
}

/// `s` with the characters XML gives a meaning escaped.
pub(crate) fn escape(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for c in s.chars() {
        match c {
            '&' => out.push_str("&amp;"),
            '<' => out.push_str("&lt;"),
            '>' => out.push_str("&gt;"),
            '"' => out.push_str("&quot;"),
            '\'' => out.push_str("&apos;"),
            c => out.push(c),
        }
    }
    out
}

/// The elements of `text`, in order.
pub(crate) fn events(text: &str) -> Result<Vec<Event>, Error> {
    let b = text.as_bytes();
    let bad = |what: &str, at: usize| Error::Parse(format!("XML: {what} at byte {at}"));
    let skip_to = |from: usize, pat: &str| {
        text[from..]
            .find(pat)
            .map(|k| from + k + pat.len())
            .ok_or_else(|| bad("unclosed markup", from))
    };
    let mut out = Vec::new();
    let mut i = 0;
    while let Some(k) = text[i..].find('<') {
        i += k;
        let rest = &text[i..];
        if rest.starts_with("<?") {
            i = skip_to(i, "?>")?;
        } else if rest.starts_with("<!--") {
            i = skip_to(i, "-->")?;
        } else if rest.starts_with("<![CDATA[") {
            i = skip_to(i, "]]>")?;
        } else if rest.starts_with("<!") {
            i = skip_to(i, ">")?;
        } else if rest.starts_with("</") {
            let end = skip_to(i, ">")?;
            out.push(Event::End(local(text[i + 2..end - 1].trim())));
            i = end;
        } else {
            // name, then attributes up to `>` or `/>`
            let mut j = i + 1;
            while j < b.len() && !b[j].is_ascii_whitespace() && b[j] != b'>' && b[j] != b'/' {
                j += 1;
            }
            let name = local(&text[i + 1..j]);
            let mut attrs = Vec::new();
            let empty = loop {
                while j < b.len() && b[j].is_ascii_whitespace() {
                    j += 1;
                }
                match b.get(j) {
                    None => return Err(bad("unclosed element", i)),
                    Some(b'>') => {
                        j += 1;
                        break false;
                    }
                    Some(b'/') if b.get(j + 1) == Some(&b'>') => {
                        j += 2;
                        break true;
                    }
                    _ => {}
                }
                let k0 = j;
                while j < b.len() && b[j] != b'=' && !b[j].is_ascii_whitespace() {
                    j += 1;
                }
                let key = local(&text[k0..j]);
                while j < b.len() && (b[j].is_ascii_whitespace() || b[j] == b'=') {
                    j += 1;
                }
                let quote = *b
                    .get(j)
                    .ok_or_else(|| bad("attribute without a value", j))?;
                if quote != b'"' && quote != b'\'' {
                    return Err(bad("unquoted attribute", j));
                }
                let v0 = j + 1;
                let v1 = v0
                    + text[v0..]
                        .find(quote as char)
                        .ok_or_else(|| bad("unclosed attribute", v0))?;
                attrs.push((key, unescape(&text[v0..v1])));
                j = v1 + 1;
            };
            out.push(Event::Start { name, attrs, empty });
            i = j;
        }
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn elements_attributes_and_entities() {
        let text = r#"<?xml version="1.0"?>
<!-- note -->
<m:model unit='inch' xmlns:m="ns"><a x="1 &amp; 2" y="&#65;&#x42;"/><b></b></m:model>"#;
        let ev = events(text).unwrap();
        assert_eq!(ev.len(), 5);
        assert_eq!(ev[0].attr("unit"), Some("inch"));
        assert!(matches!(&ev[0], Event::Start { name, empty: false, .. } if name == "model"));
        assert_eq!(ev[1].attr("x"), Some("1 & 2"));
        assert_eq!(ev[1].attr("y"), Some("AB"));
        assert!(matches!(&ev[1], Event::Start { empty: true, .. }));
        assert_eq!(ev[3], Event::End("b".into()));
        assert_eq!(ev[4], Event::End("model".into()));
        assert_eq!(unescape(&escape("a<b & \"c\"")), "a<b & \"c\"");
        assert!(events("<a x=1/>").is_err());
    }
}
