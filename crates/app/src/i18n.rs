//! The interface in English or Turkish. The texts in the code are the English ones; `tr`
//! gives the Turkish of a text when that language is chosen (the text itself when there is
//! none), `tf!` does the same for a text with values in it. The language comes from
//! `--lang`, `NURBIX_LANG`, the saved preference, then the system's locale.

use std::collections::HashMap;
use std::fmt::Display;
use std::sync::atomic::{AtomicU8, Ordering};
use std::sync::OnceLock;

#[path = "i18n_tr.rs"]
pub(crate) mod turkish;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Lang {
    En,
    Tr,
}

impl Lang {
    /// From a code as locales and the command line give it (`tr`, `tr_TR.UTF-8`, `en`).
    pub fn from_code(code: &str) -> Option<Lang> {
        let c = code.trim().to_ascii_lowercase();
        if c.starts_with("tr") {
            Some(Lang::Tr)
        } else if c.starts_with("en") || c == "c" || c == "posix" {
            Some(Lang::En)
        } else {
            None
        }
    }

    pub fn code(self) -> &'static str {
        match self {
            Lang::En => "en",
            Lang::Tr => "tr",
        }
    }
}

static LANG: AtomicU8 = AtomicU8::new(0);

pub fn lang() -> Lang {
    if LANG.load(Ordering::Relaxed) == 1 {
        Lang::Tr
    } else {
        Lang::En
    }
}

pub fn set_lang(l: Lang) {
    LANG.store((l == Lang::Tr) as u8, Ordering::Relaxed);
}

pub fn turkish() -> bool {
    lang() == Lang::Tr
}

fn table() -> &'static HashMap<&'static str, &'static str> {
    static TABLE: OnceLock<HashMap<&'static str, &'static str>> = OnceLock::new();
    TABLE.get_or_init(|| turkish::PAIRS.iter().copied().collect())
}

/// `text` in the chosen language.
pub fn tr(text: &str) -> &str {
    if turkish() {
        table().get(text).copied().unwrap_or(text)
    } else {
        text
    }
}

/// A feature's name as the model's history writes it ("Fillet 4.000", "Sketch extrude 2.00")
/// in the chosen language: its longest leading run of words that has a translation is
/// translated, the rest (sizes, names) kept.
pub fn tr_lead(text: &str) -> String {
    if !turkish() {
        return text.to_string();
    }
    let words: Vec<&str> = text.split(' ').collect();
    for n in (1..=words.len()).rev() {
        let head = words[..n].join(" ");
        if let Some(t) = table().get(head.as_str()) {
            // (what follows may begin with a name of its own: "Cut Cylinder")
            let rest = tr_lead(&words[n..].join(" "));
            return if rest.is_empty() {
                t.to_string()
            } else {
                format!("{t} {rest}")
            };
        }
    }
    text.to_string()
}

/// What went wrong, as the kernel says it, in the chosen language: with the numbers in it.
pub fn tr_said(said: &str) -> String {
    let mut form = String::with_capacity(said.len());
    let mut numbers: Vec<&str> = Vec::new();
    let mut rest = said;
    while let Some(at) = rest.find(|c: char| c.is_ascii_digit()) {
        form.push_str(&rest[..at]);
        form.push_str("{}");
        rest = &rest[at..];
        let whole = |s: &str| s.find(|c: char| !c.is_ascii_digit()).unwrap_or(s.len());
        let mut end = whole(rest);
        // (a point that ends the sentence is no part of the number)
        if rest[end..].starts_with('.') && whole(&rest[end + 1..]) > 0 {
            end += 1 + whole(&rest[end + 1..]);
        }
        numbers.push(&rest[..end]);
        rest = &rest[end..];
    }
    form.push_str(rest);
    let mut out = String::with_capacity(said.len());
    let mut numbers = numbers.into_iter();
    for (i, part) in tr(&form).split("{}").enumerate() {
        if i > 0 {
            out.push_str(numbers.next().unwrap_or(""));
        }
        out.push_str(part);
    }
    out
}

/// A command's name as the command search shows it (`Menu > Item  Key`), each part in the
/// chosen language.
pub fn tr_path(label: &str) -> String {
    if !turkish() {
        return label.to_string();
    }
    let (path, key) = match label.rsplit_once("  ") {
        Some((p, k)) => (p, Some(k)),
        None => (label, None),
    };
    let parts: Vec<&str> = path.split(" > ").collect();
    let mut out: Vec<String> = Vec::new();
    for (i, part) in parts.iter().enumerate() {
        // the last part may be known only with its key, as the menu writes it
        let with_key = key
            .filter(|_| i + 1 == parts.len())
            .map(|k| format!("{part}  {k}"));
        let known = with_key.as_deref().and_then(|w| table().get(w));
        out.push(match known {
            Some(t) => t.rsplit_once("  ").map_or(*t, |x| x.0).to_string(),
            None => tr(part).to_string(),
        });
    }
    let mut text = out.join(" > ");
    if let Some(k) = key {
        text.push_str("  ");
        text.push_str(k);
    }
    text
}

/// `template` with its places filled by `args`: `{}` takes the next one, `{2}` the third,
/// `{:.3}` or `{0:.3}` with that many decimals; `{{` and `}}` are braces.
pub fn fill(template: &str, args: &[&dyn Display]) -> String {
    let mut out = String::with_capacity(template.len() + 8 * args.len());
    let mut next = 0;
    let mut rest = template;
    while let Some(at) = rest.find(['{', '}']) {
        out.push_str(&rest[..at]);
        let tail = &rest[at..];
        if tail.starts_with("{{") || tail.starts_with("}}") {
            out.push_str(&tail[..1]);
            rest = &tail[2..];
            continue;
        }
        let Some(end) = tail.find('}').filter(|_| tail.starts_with('{')) else {
            out.push_str(&tail[..1]);
            rest = &tail[1..];
            continue;
        };
        let spec = &tail[1..end];
        let (which, format) = spec.split_once(':').unwrap_or((spec, ""));
        let index = which.parse::<usize>().unwrap_or_else(|_| {
            next += 1;
            next - 1
        });
        let decimals = format
            .strip_prefix('.')
            .and_then(|d| d.parse::<usize>().ok());
        match (args.get(index), decimals) {
            (Some(a), Some(d)) => out.push_str(&format!("{a:.d$}")),
            (Some(a), None) => out.push_str(&a.to_string()),
            (None, _) => {}
        }
        rest = &tail[end + 1..];
    }
    out.push_str(rest);
    out
}

/// `format!` in the chosen language: the text (places as `{}` or `{:.N}`) is looked up, and
/// its translation filled with the same values.
macro_rules! tf {
    ($fmt:literal $(, $arg:expr)* $(,)?) => {
        if $crate::i18n::turkish() {
            $crate::i18n::fill($crate::i18n::tr($fmt), &[$(&$arg as &dyn std::fmt::Display),*])
        } else {
            format!($fmt $(, $arg)*)
        }
    };
}
pub(crate) use tf;

/// The language saved by [`save_lang`].
fn saved_lang() -> Option<Lang> {
    Lang::from_code(crate::prefs::get("language")?.as_str()?)
}

/// Keep the language for the next start (other preferences in the file stay).
pub fn save_lang(l: Lang) {
    crate::prefs::set("language", serde_json::Value::String(l.code().into()));
}

/// The language to start in: what the command line asked for, else `NURBIX_LANG`, the saved
/// choice, the system's locale, English.
pub fn startup_lang(asked: Option<&str>) -> Lang {
    let env = |name: &str| std::env::var(name).ok().filter(|v| !v.is_empty());
    asked
        .and_then(Lang::from_code)
        .or_else(|| env("NURBIX_LANG").as_deref().and_then(Lang::from_code))
        .or_else(saved_lang)
        .or_else(|| {
            ["LC_ALL", "LC_MESSAGES", "LANG"]
                .iter()
                .find_map(|n| env(n))
                .as_deref()
                .and_then(Lang::from_code)
        })
        .unwrap_or(Lang::En)
}

/// The texts that have a translation.
#[cfg(test)]
pub fn known() -> std::collections::HashSet<&'static str> {
    turkish::PAIRS.iter().map(|p| p.0).collect()
}

#[cfg(test)]
mod tests {

    /// Every text the interface hands to `tr` or `tf!` has its Turkish (a text added without
    /// one shows in English in the Turkish interface).
    #[test]
    fn every_interface_text_has_its_turkish() {
        let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("src");
        let keys: std::collections::HashSet<&str> = turkish::PAIRS.iter().map(|p| p.0).collect();
        let mut files = Vec::new();
        let mut todo = vec![dir];
        while let Some(d) = todo.pop() {
            for e in std::fs::read_dir(&d).unwrap().flatten() {
                let p = e.path();
                if p.is_dir() {
                    todo.push(p);
                } else if p.extension().is_some_and(|x| x == "rs")
                    && !p.ends_with("i18n_tr.rs")
                    && !p.ends_with("i18n.rs")
                {
                    files.push(p);
                }
            }
        }
        let (mut missing, mut seen) = (Vec::new(), 0usize);
        for f in files {
            let text = std::fs::read_to_string(&f).unwrap();
            // the code, not its tests
            let code = text.split("#[cfg(test)]").next().unwrap_or("");
            for call in ["tr(\"", "tf!(\""] {
                let mut rest = code;
                while let Some(at) = rest.find(call) {
                    // a call, not the end of a longer name (`attr("…`)
                    let before = rest[..at].chars().last();
                    let start = at + call.len();
                    let tail = &rest[start..];
                    rest = tail;
                    if before.is_some_and(|c| c.is_alphanumeric() || c == '_') {
                        continue;
                    }
                    // the literal up to its closing quote, escapes and line continuations kept
                    let mut lit = String::new();
                    let mut chars = tail.chars().peekable();
                    while let Some(c) = chars.next() {
                        match c {
                            '"' => break,
                            '\\' => match chars.next() {
                                Some('\n') => {
                                    while chars.peek().is_some_and(|c| c.is_whitespace()) {
                                        chars.next();
                                    }
                                }
                                Some('n') => lit.push('\n'),
                                Some('"') => lit.push('"'),
                                Some('\\') => lit.push('\\'),
                                Some(o) => {
                                    lit.push('\\');
                                    lit.push(o);
                                }
                                None => {}
                            },
                            c => lit.push(c),
                        }
                    }
                    seen += 1;
                    if lit.chars().any(|c| c.is_alphabetic()) && !keys.contains(lit.as_str()) {
                        missing.push(format!("{}: {lit}", f.display()));
                    }
                }
            }
        }
        // (the scan finds the texts at all)
        assert!(seen > 1000, "only {seen} texts found");
        assert!(
            missing.is_empty(),
            "no Turkish for:\n{}",
            missing.join("\n")
        );
    }
    use super::*;

    #[test]
    fn places_are_filled_in_any_order_with_their_decimals() {
        let (a, b, c) = (3, 1.23456, "x");
        assert_eq!(fill("{} of {:.2} in {}", &[&a, &b, &c]), "3 of 1.23 in x");
        assert_eq!(fill("{2}: {0} ({1:.1})", &[&a, &b, &c]), "x: 3 (1.2)");
        assert_eq!(fill("{{{}}} {} {}", &[&a]), "{3}  ");
        assert_eq!(fill("no places }", &[]), "no places }");
    }

    #[test]
    fn every_translation_keeps_the_places_of_its_text() {
        // a text and its translation take the same values: as many places, the same decimals
        let places = |s: &str| -> Vec<String> {
            let mut out = Vec::new();
            let mut rest = s.replace("{{", "").replace("}}", "");
            while let Some(a) = rest.find('{') {
                let Some(b) = rest[a..].find('}') else { break };
                let spec = &rest[a + 1..a + b];
                let (which, format) = spec.split_once(':').unwrap_or((spec, ""));
                out.push(format!(
                    "{}:{format}",
                    which.parse::<usize>().unwrap_or(out.len())
                ));
                rest = rest[a + b + 1..].to_string();
            }
            out.sort();
            out
        };
        for (en, tr) in turkish::PAIRS {
            assert!(!tr.is_empty(), "{en}");
            assert_eq!(places(en), places(tr), "{en} / {tr}");
        }
        // no text twice
        let mut once = std::collections::HashSet::new();
        let twice: Vec<&str> = turkish::PAIRS
            .iter()
            .map(|p| p.0)
            .filter(|k| !once.insert(*k))
            .collect();
        assert!(twice.is_empty(), "given twice: {twice:?}");
    }

    #[test]
    fn texts_come_out_in_the_chosen_language() {
        // (the language is one for the whole program: this is the only test changing it)
        assert_eq!(tr("File"), "File");
        assert_eq!(tf!("{} bodies", 3), "3 bodies");
        set_lang(Lang::Tr);
        assert_eq!(tr("File"), "Dosya");
        assert_eq!(tr("no such text"), "no such text");
        assert_eq!(tf!("{} bodies", 3), "3 gövde");
        assert_eq!(
            tf!("{} overlapping pairs among {} bodies", 2, 5),
            "5 gövde arasında 2 çakışan çift"
        );
        assert_eq!(tr_path("File > Save  Ctrl+S"), "Dosya > Kaydet  Ctrl+S");
        assert_eq!(
            tr_path("View > Surface analysis > Draft"),
            "Görünüm > Yüzey analizi > Draft"
        );
        // a feature's name: its leading words translated, its sizes kept
        assert_eq!(tr_lead("Fillet 4.000"), "Radyus 4.000");
        assert_eq!(tr_lead("Sketch extrude 2.00"), "Sketch ekstrüzyonu 2.00");
        assert_eq!(tr_lead("Box"), "Kutu");
        assert_eq!(tr_lead("Cut Cylinder"), "Kes Silindir");
        assert_eq!(tr_lead("Gizmo 3"), "Gizmo 3");
        set_lang(Lang::En);
        assert_eq!(tr_lead("Fillet 4.000"), "Fillet 4.000");
        assert_eq!(tr_path("File > Save  Ctrl+S"), "File > Save  Ctrl+S");
        assert_eq!(Lang::from_code("tr_TR.UTF-8"), Some(Lang::Tr));
        assert_eq!(Lang::from_code("en_US"), Some(Lang::En));
        assert_eq!(Lang::from_code("de_DE"), None);
    }
}
