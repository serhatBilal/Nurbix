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
#[path = "i18n_said.rs"]
mod turkish_said;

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

pub(crate) fn table() -> &'static HashMap<&'static str, &'static str> {
    static TABLE: OnceLock<HashMap<&'static str, &'static str>> = OnceLock::new();
    TABLE.get_or_init(|| {
        let all = turkish::PAIRS.iter().chain(turkish_said::SAID);
        all.copied().collect()
    })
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
    // (a size stands as it is, what follows it may have a translation: "Ø6.6 simple")
    match text.split_once(' ') {
        Some((size, rest)) if size.contains(|c: char| c.is_ascii_digit()) => {
            // (an inch size is two words: "1⁄4-20 UNC tapped")
            let ends = rest.rsplit_once(' ');
            let last = ends.and_then(|(more, last)| Some((more, table().get(last)?)));
            match last {
                Some((more, last)) if table().get(rest).is_none() => {
                    format!("{size} {more} {last}")
                }
                _ => format!("{size} {}", tr_lead(rest)),
            }
        }
        _ => text.to_string(),
    }
}

/// A step of a body's history ([`tr_lead`]); one that is made of another ("Mirror of Hole
/// 6.6") with both in the chosen language.
pub fn tr_step(text: &str) -> String {
    let said = match text.split_once(" of ") {
        Some((step, of)) if turkish() => format!("{}: {}", tr_lead(step), tr_lead(of)),
        _ => tr_lead(text),
    };
    said.replace(" edges)", &format!(" {})", tr("edges")))
}

/// `said` with a place for each number (and, with `names`, for each name in quotes) and what
/// stood in them.
fn places_of(said: &str, names: bool) -> (String, Vec<&str>) {
    let mut form = String::with_capacity(said.len());
    let mut held = Vec::new();
    let (mut at, mut before) = (0, ' ');
    while let Some(c) = said[at..].chars().next() {
        let rest = &said[at..];
        // (a quote that opens stands after no letter, one that closes before none)
        let open = names && c == '\'' && !before.is_alphanumeric();
        let close = |k: &usize| {
            let next = rest[k + 1..].chars().next();
            next.is_none_or(|n| !n.is_alphanumeric() && n != '\'')
        };
        let ends = rest.match_indices('\'').map(|(k, _)| k);
        let long = match ends.filter(|&k| k > 1).find(close).filter(|_| open) {
            Some(k) => {
                form.push_str("'{}'");
                held.push(&rest[1..k]);
                k + 1
            }
            None if c.is_ascii_digit() => {
                let whole = |s: &str| s.find(|c: char| !c.is_ascii_digit()).unwrap_or(s.len());
                let mut k = whole(rest);
                // (a point that ends the sentence is no part of the number)
                if rest[k..].starts_with('.') && whole(&rest[k + 1..]) > 0 {
                    k += 1 + whole(&rest[k + 1..]);
                }
                if let Some(power) = rest[k..].strip_prefix('e') {
                    let digits = power.strip_prefix(['-', '+']).unwrap_or(power);
                    let many = whole(digits);
                    if many > 0 {
                        k += 1 + (power.len() - digits.len()) + many;
                    }
                }
                form.push_str("{}");
                held.push(&rest[..k]);
                k
            }
            None => {
                form.push(c);
                c.len_utf8()
            }
        };
        before = rest[..long].chars().next_back().unwrap_or(' ');
        at += long;
    }
    (form, held)
}

/// The translation of `said` with `tail` behind it, and what stands in its places.
fn translation<'a>(said: &'a str, tail: &str) -> Option<(&'static str, Vec<&'a str>)> {
    [false, true].into_iter().find_map(|names| {
        let (form, held) = places_of(said, names);
        let form = table().get(format!("{form}{tail}").as_str())?;
        Some((*form, held))
    })
}

/// What went wrong, as the program or its kernel says it, in the chosen language: with the
/// numbers and names in it, and with what is said after a colon ("fillet failed: edge not
/// found"). What has no translation stays as it is.
pub fn tr_said(said: &str) -> String {
    if !turkish() || !said.contains(' ') {
        return said.to_string();
    }
    if let Some((form, held)) = translation(said, "") {
        return put(form, &held);
    }
    for (at, _) in said.match_indices(": ") {
        let (head, rest) = (&said[..at], &said[at + 2..]);
        if let Some((form, mut held)) = translation(head, ": {}") {
            let rest = tr_said(rest);
            held.push(&rest);
            return put(form, &held);
        }
        // a step by its name: "draft faces failed: …"
        let step = head.strip_suffix(" failed").and_then(|step| {
            let mut letters = step.chars();
            let first = letters.next()?.to_uppercase().collect::<String>();
            table().get((first + letters.as_str()).as_str())
        });
        if let Some(step) = step {
            let (step, rest) = (step.to_string(), tr_said(rest));
            return put(tr("{} failed: {}"), &[&step, &rest]);
        }
    }
    // a name, and what is wrong with it
    match said.split_once(": ") {
        Some((name, rest)) => {
            // (a part of a controller's own text goes by its Turkish name)
            let part = nurbix_mesh::control::PARTS.iter().any(|a| a.name == name);
            format!("{}: {}", if part { tr(name) } else { name }, tr_said(rest))
        }
        None => said.to_string(),
    }
}

/// Whether what went wrong is told in Turkish too.
#[cfg(test)]
pub fn has_turkish(said: &str) -> bool {
    translation(said, "").is_some()
}

/// `form` with its places filled by `held` as they stand.
fn put(form: &str, held: &[&str]) -> String {
    let held: Vec<&dyn Display> = held.iter().map(|h| h as &dyn Display).collect();
    filled(form, &held, false)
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
/// `{:.3}` or `{0:.3}` with that many decimals; `{{` and `}}` are braces. An argument that
/// says what went wrong is said in the chosen language too.
pub fn fill(template: &str, args: &[&dyn Display]) -> String {
    filled(template, args, true)
}

fn filled(template: &str, args: &[&dyn Display], said: bool) -> String {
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
            (Some(a), None) => {
                let a = a.to_string();
                // (a name the user gave begins as it likes: "Wall 3" stays)
                if said && !a.starts_with(char::is_uppercase) {
                    out.push_str(&tr_said(&a));
                } else {
                    out.push_str(&a);
                }
            }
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
    let all = turkish::PAIRS.iter().chain(turkish_said::SAID);
    all.map(|p| p.0).collect()
}

#[cfg(test)]
mod tests {
    /// The literal `tail` begins within, up to its closing quote: escapes resolved, lines that
    /// go on joined.
    fn literal(tail: &str) -> String {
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
        lit
    }

    /// Everything the program and its kernel say goes wrong has its Turkish.
    #[test]
    fn every_error_has_its_turkish() {
        const KERNEL: &str = "brep: boolean cage continuity direct features fill fillet gear helix loft \
            mold pipe plastic profile sections sections/along sheet shell surfacing subd sweep thread \
            structure plates beads weldment wire; nurbs: construct; step: lib; iges: lib; sat: build text; fea: assembly buckling \
            contact fatigue fill frame hold modal plastic shell skin solve stuff thermal; mesh: lib cam cam/adaptive cut2d drill finish \
            lattice minkowski nest points relief vcarve";
        // (what answers a program, not a person, and what a damaged project holds)
        const LEFT: [&str; 7] = [
            "mcp", "i18n", "cli.rs", "doc.rs", "demos", "samples", "naming_",
        ];
        let crates = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .parent()
            .unwrap();
        let mut files: Vec<std::path::PathBuf> = Vec::new();
        for part in KERNEL.split(';') {
            let (name, names) = part.trim().split_once(':').unwrap();
            let src = crates.join(name).join("src");
            files.extend(
                names
                    .split_whitespace()
                    .map(|n| src.join(format!("{n}.rs"))),
            );
        }
        let app = crates.join("app/src");
        let mut todo = vec![app.clone()];
        while let Some(d) = todo.pop() {
            for p in std::fs::read_dir(&d).unwrap().flatten().map(|e| e.path()) {
                let name = p.file_name().unwrap().to_string_lossy().into_owned();
                if p.is_dir() {
                    todo.push(p);
                } else if name.ends_with(".rs") && !LEFT.iter().any(|l| name.starts_with(l)) {
                    files.push(p);
                }
            }
        }
        let keys = known();
        let (mut missing, mut seen) = (Vec::new(), 0usize);
        for f in &files {
            let text = std::fs::read_to_string(f).unwrap_or_else(|e| panic!("{f:?}: {e}"));
            let code = text.split("#[cfg(test)]").next().unwrap_or("");
            let mut found: Vec<&str> = Vec::new();
            let openers = [
                "Err(",
                "ok_or(",
                "ok_or_else(||",
                "map_err(|_|",
                "write_str(",
                "write!(",
                "#[error(",
                "Unsupported(",
                "Invalid(",
            ];
            for opener in openers {
                for (at, _) in code.match_indices(opener) {
                    let mut rest = code[at + opener.len()..].trim_start();
                    for skip in ["f,", "format!("] {
                        rest = rest.strip_prefix(skip).unwrap_or(rest).trim_start();
                    }
                    found.extend(rest.strip_prefix('"'));
                }
            }
            // (how an error is told, arm by arm, and why a body has no solid)
            for (from, till) in [
                ("impl std::fmt::Display for ", "\n}\n"),
                ("pub fn explain_failure", "\n}\n"),
            ] {
                for (at, _) in code.match_indices(from) {
                    let told = &code[at..at + code[at..].find(till).unwrap()];
                    if from.starts_with("impl") && !told.lines().next().unwrap().contains("Error") {
                        continue;
                    }
                    let arms = told.match_indices("=> \"").map(|(k, a)| k + a.len());
                    let makes = told.match_indices("format!(\"").map(|(k, a)| k + a.len());
                    found.extend(arms.chain(makes).map(|k| &told[k..]));
                }
            }
            for tail in found {
                // each value written in it as the number or the name it will be
                let mut said = String::new();
                let lit = literal(tail);
                let mut rest = lit.as_str();
                while let Some((head, more)) = rest.split_once('{') {
                    said.push_str(head);
                    said.push('1');
                    rest = more.split_once('}').map_or("", |m| m.1);
                }
                said.push_str(rest);
                if !said.contains(' ') || !said.contains(|c: char| c.is_lowercase()) {
                    continue;
                }
                seen += 1;
                let forms = [false, true].map(|names| places_of(&said, names).0);
                // ("draft failed: …": a step by its name)
                let step = said.starts_with("1 failed: ") || said == "1: 1";
                if !step && !forms.iter().any(|f| keys.contains(f.as_str())) {
                    let f = f.strip_prefix(crates).unwrap();
                    missing.push(format!("{}: {lit}", f.display()));
                }
            }
        }
        assert!(seen > 300, "only {seen} texts found");
        missing.sort();
        missing.dedup();
        assert!(
            missing.is_empty(),
            "no Turkish for:\n{}",
            missing.join("\n")
        );
    }

    /// What a strength study tells (figures, notes, materials and the names of its choices),
    /// which goes to `tr` by way of the outcome, has its Turkish.
    #[test]
    fn every_study_text_has_its_turkish() {
        let src = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("src");
        let keys = known();
        let mut missing: Vec<String> = Vec::new();
        for name in [
            "strength.rs",
            "strength/solid.rs",
            "strength/thin.rs",
            "strength/beams.rs",
            "strength/report.rs",
            "strength/shape.rs",
            "strength/bolts.rs",
            "strength/shaken.rs",
            "app/fea.rs",
            "app/fea/shaping.rs",
            "app/fea/shaking.rs",
            "element.rs",
            "element/bearing.rs",
            "element/gears.rs",
            "element/insert.rs",
            "element/mesh_of.rs",
            "element/shaft.rs",
            "element/wear.rs",
            "app/elements.rs",
            "chain.rs",
            "changes.rs",
            "app/chains.rs",
            "app/changes.rs",
        ] {
            let text = std::fs::read_to_string(src.join(name)).unwrap();
            let code = text.split("#[cfg(test)]").next().unwrap_or("");
            for opener in [
                "figure(\"",
                ", format!(\"",
                "notes.push(\"",
                "notes.push(format!(\"",
                " => \"",
                "\", \"",
                "counted = format!(\"",
                "{ \"",
                "[\"",
                "(\"",
                "row(ui, \"",
            ] {
                // (names beside their values, and those of the windows' rows)
                let every = ["element", "chain", "changes"];
                if opener.starts_with(['(', 'r']) && !every.iter().any(|e| name.contains(e)) {
                    continue;
                }
                for (at, _) in code.match_indices(opener) {
                    let lit = literal(&code[at + opener.len()..]);
                    // (values as they will stand; a unit by itself, a key or a path is no text)
                    let mut said = lit.clone();
                    while let Some((from, to)) =
                        said.find('{').zip(said.find('}')).filter(|(a, b)| a < b)
                    {
                        said.replace_range(from..=to, "1");
                    }
                    let told = said.contains(|c: char| c.is_lowercase())
                        && !lit.contains(['/', '=', '_', '\n'])
                        && !["MPa", "Hz", " kW", " g"].contains(&&*lit)
                        && !["DIN ", "ISO 2338", " β"]
                            .iter()
                            .any(|s| lit.starts_with(s));
                    let one = !said.contains(' ')
                        && !opener.starts_with("figure")
                        && !lit.starts_with(|c: char| c.is_uppercase());
                    let unit = said
                        .strip_prefix("1 ")
                        .is_some_and(|u| !u.contains(' ') && u.len() < 5);
                    let forms = [false, true].map(|names| places_of(&said, names).0);
                    let known = keys.contains(lit.as_str())
                        || forms.iter().any(|f| keys.contains(f.as_str()));
                    if told && !one && !unit && !known {
                        missing.push(format!("{name}: {lit}"));
                    }
                }
            }
        }
        missing.extend(
            crate::strength::Stuff::names()
                .filter(|n| n.contains(' ') && !keys.contains(*n))
                .map(String::from),
        );
        assert!(
            missing.is_empty(),
            "no Turkish for:\n{}",
            missing.join("\n")
        );
    }

    /// Every text the interface hands to `tr` or `tf!` has its Turkish (a text added without
    /// one shows in English in the Turkish interface).
    #[test]
    fn every_interface_text_has_its_turkish() {
        let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("src");
        let keys = known();
        let mut files = Vec::new();
        let mut todo = vec![dir];
        while let Some(d) = todo.pop() {
            for e in std::fs::read_dir(&d).unwrap().flatten() {
                let p = e.path();
                if p.is_dir() {
                    todo.push(p);
                } else if p.extension().is_some_and(|x| x == "rs")
                    && !p.ends_with("i18n_tr.rs")
                    && !p.ends_with("i18n_said.rs")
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
                    let lit = literal(tail);
                    seen += 1;
                    if lit.chars().any(|c| c.is_alphabetic()) && !keys.contains(lit.as_str()) {
                        missing.push(format!("{}: {lit}", f.display()));
                    }
                }
            }
            // a choice between texts: `tr(match … { … => "…" })`, `tr(if … { "…" } else …)`
            for call in ["tr(match ", "tr(if "] {
                for (at, _) in code.match_indices(call) {
                    let mut rest = &code[at + 3..];
                    let mut depth = 1;
                    let mut before = String::new();
                    while let Some(c) = rest.chars().next().filter(|_| depth > 0) {
                        rest = &rest[c.len_utf8()..];
                        if c == '"' {
                            let lit = literal(rest);
                            let chosen = before.ends_with("=>") || before.ends_with('{');
                            let word = lit.chars().any(|c| c.is_alphabetic());
                            if chosen && word && !keys.contains(lit.as_str()) {
                                missing.push(format!("{}: {lit}", f.display()));
                            }
                            // (past the end of it)
                            let mut skip = false;
                            let end = rest.find(|c| {
                                let end = c == '"' && !skip;
                                skip = c == '\\' && !skip;
                                end
                            });
                            rest = &rest[end.map_or(rest.len(), |e| e + 1)..];
                        }
                        depth += match c {
                            '(' => 1,
                            ')' => -1,
                            _ => 0,
                        };
                        if !c.is_whitespace() {
                            before.push(c);
                        }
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
    fn numbers_and_names_find_their_places() {
        let of = |s, names| {
            let (form, held) = places_of(s, names);
            (form, held.join("|"))
        };
        let two = |a: &str, b: &str| (a.to_string(), b.to_string());
        assert_eq!(
            of("line 3 ends at 2.50.", false),
            two("line {} ends at {}.", "3|2.50")
        );
        assert_eq!(of("residual 1.2e-5)", false), two("residual {})", "1.2e-5"));
        assert_eq!(of("3 edges", false), two("{} edges", "3"));
        assert_eq!(
            of("no '9 mm' in the hole's 'rim'", true),
            two("no '{}' in the hole's '{}'", "9 mm|rim")
        );
        assert_eq!(of("missing ')'", false), two("missing ')'", ""));
        assert_eq!(
            of("the parts' faces, é'ü", true),
            two("the parts' faces, é'ü", "")
        );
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
        for (en, tr) in turkish::PAIRS.iter().chain(turkish_said::SAID) {
            assert!(!tr.is_empty(), "{en}");
            assert_eq!(places(en), places(tr), "{en} / {tr}");
        }
        // no text twice
        let mut once = std::collections::HashSet::new();
        let twice: Vec<&str> = turkish::PAIRS
            .iter()
            .chain(turkish_said::SAID)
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
        assert_eq!(tr_lead("Ø6.6 simple"), "Ø6.6 düz");
        assert_eq!(tr_lead("1⁄4-20 UNC tapped"), "1⁄4-20 UNC dişli");
        // what went wrong: with its numbers and names, and what is said behind a colon
        for (said, tr) in [
            ("edge not found", "kenar bulunamadı"),
            (
                "previous feature failed: fillet failed: edge not found",
                "önceki özellik yapılamadı: radyus yapılamadı: kenar bulunamadı",
            ),
            (
                "Lid 2: shell failed: the face to open does not exist",
                "Lid 2: kabuk yapılamadı: açılacak yüz yok",
            ),
            (
                "line 4: 3 numbers where the first row has 2",
                "satır 4: ilk satırda 2 sayı varken burada 3 sayı var",
            ),
            ("missing ')'", "')' eksik"),
            (
                "missing ')' after the arguments of 'sin'",
                "'sin' işlevinin değerlerinden sonra ')' eksik",
            ),
            ("nobody knows this: at all", "nobody knows this: at all"),
        ] {
            assert_eq!(tr_said(said), tr);
        }
        assert_eq!(
            tf!("{}: cancelled", "edge not found"),
            tf!("{}: cancelled", "kenar bulunamadı")
        );
        set_lang(Lang::En);
        assert_eq!(tr_said("edge not found"), "edge not found");
        assert_eq!(tr_lead("Fillet 4.000"), "Fillet 4.000");
        assert_eq!(tr_path("File > Save  Ctrl+S"), "File > Save  Ctrl+S");
        assert_eq!(Lang::from_code("tr_TR.UTF-8"), Some(Lang::Tr));
        assert_eq!(Lang::from_code("en_US"), Some(Lang::En));
        assert_eq!(Lang::from_code("de_DE"), None);
    }
}
