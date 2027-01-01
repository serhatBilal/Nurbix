//! Families of parts: one model and a table of its members, each a configuration of the project
//! (`doc::Configuration`). The table is read from and written to CSV, a member is put in force
//! without a window, and what hangs on its values is brought up.

use crate::assembly::Model;
use crate::doc::{Configuration, Settings};
use crate::i18n::{tf, tr};
use crate::model::{refresh_cache, Body, BuiltCache};
use std::collections::{HashMap, HashSet};

/// What a column of the table is about.
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub enum Column {
    /// A parameter: the cells are expressions.
    Value(String),
    /// A feature (a body, its place in the body's history): in the member or left out.
    Feature(u64, usize),
}

/// The columns of the family: what any member has otherwise than the project.
pub fn columns(s: &Settings) -> Vec<Column> {
    let of = |n: &str| {
        s.configurations
            .iter()
            .any(|c| c.values.iter().any(|(m, _)| m == n))
    };
    let mut out: Vec<Column> = s
        .parameters
        .iter()
        .filter(|(n, _)| of(n))
        .map(|(n, _)| Column::Value(n.clone()))
        .collect();
    let mut left: Vec<(u64, usize)> = s
        .configurations
        .iter()
        .flat_map(|c| c.suppressed.iter().copied())
        .collect();
    left.sort_unstable();
    left.dedup();
    out.extend(left.into_iter().map(|(b, k)| Column::Feature(b, k)));
    out
}

/// What member `c` has in column `col`: its own expression (none: the project's), or whether it
/// has the feature.
pub fn cell(c: &Configuration, col: &Column) -> Option<String> {
    match col {
        Column::Value(n) => c
            .values
            .iter()
            .find(|(m, _)| m == n)
            .map(|(_, e)| e.clone()),
        Column::Feature(b, k) => {
            let out = c.suppressed.contains(&(*b, *k));
            Some(if out { "off" } else { "on" }.into())
        }
    }
}

/// Puts `text` in column `col` of member `c`: an empty one leaves the project's value.
pub fn set_cell(c: &mut Configuration, col: &Column, text: &str) {
    match col {
        Column::Value(n) => {
            let at = c.values.iter().position(|(m, _)| m == n);
            match (at, text.trim().is_empty()) {
                (Some(i), true) => {
                    c.values.remove(i);
                }
                (Some(i), false) => c.values[i].1 = text.into(),
                (None, true) => {}
                (None, false) => c.values.push((n.clone(), text.into())),
            }
        }
        Column::Feature(b, k) => {
            c.suppressed.retain(|x| *x != (*b, *k));
            if text == "off" {
                c.suppressed.push((*b, *k));
            }
        }
    }
}

/// Column `col` taken out of the table: every member has it as the project does.
pub fn drop_column(s: &mut Settings, col: &Column) {
    for c in &mut s.configurations {
        match col {
            Column::Value(_) => set_cell(c, col, ""),
            Column::Feature(..) => set_cell(c, col, "on"),
        }
    }
}

/// The member called `name` (capitals do not matter where one alone fits).
pub fn member(s: &Settings, name: &str) -> Option<usize> {
    let name = name.trim();
    let all = &s.configurations;
    all.iter().position(|c| c.name.trim() == name).or_else(|| {
        let low = name.to_lowercase();
        let mut fit = (0..all.len()).filter(|&k| all[k].name.trim().to_lowercase() == low);
        fit.next().filter(|_| fit.next().is_none())
    })
}

/// A name no member has yet, from `like`.
pub fn free_name(s: &Settings, like: &str) -> String {
    let taken = |n: &str| s.configurations.iter().any(|c| c.name.trim() == n);
    if !like.trim().is_empty() && !taken(like.trim()) {
        return like.trim().into();
    }
    let stem = like.trim().trim_end_matches(|c: char| c.is_ascii_digit());
    (2..)
        .map(|n| format!("{stem}{n}"))
        .find(|n| !taken(n))
        .unwrap_or_default()
}

/// Why the parameters of each member cannot be worked out (member, parameter, reason).
pub fn faults(s: &Settings) -> Vec<(usize, String, String)> {
    let mut one = Settings {
        parameters: s.parameters.clone(),
        configurations: s.configurations.clone(),
        ..Default::default()
    };
    (0..s.configurations.len())
        .filter_map(|k| {
            one.active = Some(k);
            let (row, why) = crate::expr::eval_table(&one.effective_parameters()).err()?;
            Some((k, s.parameters[row].0.clone(), why))
        })
        .collect()
}

// ---------------------------------------------------------------------------------- CSV

/// How a column is headed in a file: a feature by its body and its number in the history.
pub fn head(col: &Column, bodies: &[Body]) -> String {
    match col {
        Column::Value(n) => n.clone(),
        Column::Feature(b, k) => {
            let name = bodies.iter().find(|x| x.id == *b).map(|x| x.name.as_str());
            format!("{} #{k}", name.unwrap_or("?"))
        }
    }
}

/// The whole table as text with `sep` between the cells. `comma`: numbers with a decimal
/// comma, as spreadsheets in many languages have them.
pub fn to_text(s: &Settings, bodies: &[Body], sep: char, comma: bool) -> String {
    let cols = columns(s);
    let quoted = |t: &str| {
        let t = if comma && is_number(t) {
            t.replace('.', ",")
        } else {
            t.to_string()
        };
        if t.contains([sep, '"', '\n', '\r']) || t.trim() != t {
            format!("\"{}\"", t.replace('"', "\"\""))
        } else {
            t
        }
    };
    let line = |cells: Vec<String>| {
        let cells: Vec<String> = cells.iter().map(|c| quoted(c)).collect();
        cells.join(&sep.to_string()) + "\n"
    };
    let heads = cols.iter().map(|c| head(c, bodies));
    let mut out = line(std::iter::once("Member".to_string()).chain(heads).collect());
    for c in &s.configurations {
        let cells = cols.iter().map(|col| cell(c, col).unwrap_or_default());
        out += &line(std::iter::once(c.name.clone()).chain(cells).collect());
    }
    out
}

fn is_number(t: &str) -> bool {
    let t = t.trim();
    t.parse::<f64>().is_ok() && t.bytes().all(|b| b.is_ascii_digit() || b"+-.".contains(&b))
}

/// The cells of a text with commas, semicolons or tabs between them (what its first line has
/// most of), quoted where one has such a sign in it. With semicolons or tabs `2,5` is 2.5.
fn cells_of(text: &str) -> Result<Vec<Vec<String>>, String> {
    let text = text.trim_start_matches('\u{feff}');
    let mut inside = false;
    let mut count = [('\t', 0usize), (';', 0), (',', 0)];
    for ch in text.trim_start().chars() {
        match ch {
            '"' => inside = !inside,
            '\n' if !inside => break,
            _ if !inside => count
                .iter_mut()
                .filter(|c| c.0 == ch)
                .for_each(|c| c.1 += 1),
            _ => {}
        }
    }
    // (the first of those there are equally many of)
    let sep = count.iter().rev().max_by_key(|c| c.1).map_or(',', |c| c.0);
    let mut rows = vec![vec![String::new()]];
    let mut it = text.chars().peekable();
    let mut inside = false;
    while let Some(ch) = it.next() {
        let row = rows.last_mut().expect("a row");
        let cell = row.last_mut().expect("a cell");
        match ch {
            '"' if inside && it.peek() == Some(&'"') => {
                it.next();
                cell.push('"');
            }
            '"' if inside => inside = false,
            '"' if cell.trim().is_empty() => {
                cell.clear();
                inside = true;
            }
            _ if inside => cell.push(ch),
            _ if ch == sep => row.push(String::new()),
            '\r' => {}
            '\n' => rows.push(vec![String::new()]),
            _ => cell.push(ch),
        }
    }
    if inside {
        return Err(tr("a quote is not closed").into());
    }
    for cell in rows.iter_mut().flatten() {
        *cell = cell.trim().to_string();
        if sep != ',' && cell.matches(',').count() == 1 && is_number(&cell.replace(',', ".")) {
            *cell = cell.replace(',', ".");
        }
    }
    rows.retain(|r| r.iter().any(|c| !c.is_empty()));
    Ok(rows)
}

/// The family taken from a table of text: its first row says what the columns are (after the
/// members' names), each further row is a member. A column that is no parameter yet becomes
/// one, with the first member's value. The members there were are replaced; nothing is changed
/// when the text is not such a table.
pub fn take_csv(s: &mut Settings, bodies: &[Body], text: &str) -> Result<usize, String> {
    let mut rows = cells_of(text)?.into_iter();
    let heads = rows.next().ok_or(tr("the table is empty"))?;
    // (empty columns at the end are the spreadsheet's)
    let wide = heads.iter().rposition(|h| !h.is_empty()).unwrap_or(0) + 1;
    let mut cols = Vec::new();
    let mut new = Vec::new();
    for h in &heads[1..wide] {
        let col = match h.rsplit_once(" #") {
            Some((body, k)) => {
                let b = bodies.iter().find(|b| b.name == body.trim());
                let b = b.ok_or_else(|| tf!("column '{}': no body '{}'", h, body.trim()))?;
                let steps = crate::model::history(&crate::model::whole_geometry(b)).len();
                let k = k.trim().parse::<usize>().ok();
                let k = k.filter(|k| (1..steps).contains(k));
                let k = k.ok_or_else(|| tf!("column '{}': the body has no such feature", h))?;
                Column::Feature(b.id, k)
            }
            None if crate::expr::is_name(h) => {
                if s.parameters.iter().all(|(n, _)| n != h) {
                    new.push(h.clone());
                }
                Column::Value(h.clone())
            }
            None => {
                return Err(tf!(
                "column '{}' is neither a parameter (letters, digits, _) nor a feature (Body #2)",
                h
            ))
            }
        };
        if cols.contains(&col) {
            return Err(tf!("column '{}' is there twice", h));
        }
        cols.push(col);
    }
    let mut all: Vec<Configuration> = Vec::new();
    for (n, row) in rows.enumerate() {
        let name = row[0].clone();
        if name.is_empty() {
            return Err(tf!("row {}: the member has no name", n + 2));
        }
        if all.iter().any(|c| c.name == name) {
            return Err(tf!("'{}' is there twice", name));
        }
        if row.iter().skip(wide).any(|c| !c.is_empty()) {
            return Err(tf!("row {}: more cells than columns", n + 2));
        }
        let mut c = Configuration {
            name,
            ..Default::default()
        };
        for (k, col) in cols.iter().enumerate() {
            let text = row.get(k + 1).map_or("", |t| t.as_str());
            match col {
                Column::Value(_) => set_cell(&mut c, col, text),
                Column::Feature(..) => {
                    let on = match text.to_lowercase().as_str() {
                        "" | "on" | "yes" | "1" | "x" | "true" => "on",
                        "off" | "no" | "0" | "-" | "false" => "off",
                        _ => return Err(tf!("row {}: '{}' is not on or off", n + 2, text)),
                    };
                    set_cell(&mut c, col, on);
                }
            }
        }
        all.push(c);
    }
    if all.is_empty() {
        return Err(tr("the table has no members").into());
    }
    for n in new {
        let first = all
            .iter()
            .find_map(|c| c.values.iter().find(|(m, _)| *m == n));
        let e = first.map_or("0".to_string(), |(_, e)| e.clone());
        s.parameters.push((n, e));
    }
    let active = s.active.and_then(|k| s.configurations.get(k));
    let active = active.map(|c| c.name.clone());
    let count = all.len();
    s.configurations = all;
    s.active = active.and_then(|n| member(s, &n));
    Ok(count)
}

// ------------------------------------------------------------------------------ in force

/// Puts member `k` in force (none: the project as its table of parameters has it): the features
/// it leaves out are out of the bodies, those of the one before back, and its values where they
/// are bound. What could not be worked out. (What follows the bodies is brought up by
/// [`bring_up`].)
pub fn activate(m: &mut Model, s: &mut Settings, k: Option<usize>, rev: u64) -> Vec<String> {
    s.active = k.filter(|k| *k < s.configurations.len());
    let skip: Vec<Vec<usize>> = m.iter().map(|b| s.left_out(m, b.id)).collect();
    for (b, skip) in m.iter_mut().zip(skip) {
        if crate::model::suppress(b, &skip) {
            b.rev = rev;
        }
    }
    match crate::expr::eval_table(&s.effective_parameters()) {
        Ok(vars) => {
            crate::variant::drive(m, &vars, &mut rev.clone());
            crate::params::drive(m, &s.bindings, &vars, rev).1
        }
        Err((row, why)) => vec![format!("{}: {why}", s.parameters[row].0)],
    }
}

/// Everything that hangs on something else as that is now: mates, components, bodies made of
/// others, reference geometry and the sketches on it. The bodies are built in `cache`.
pub fn bring_up(
    m: &mut Model,
    s: &mut Settings,
    cache: &mut BuiltCache,
    next_id: &mut u64,
    next_rev: &mut u64,
) {
    let vars = crate::expr::eval_table(&s.effective_parameters()).unwrap_or_default();
    let mut ties = crate::ties::Ties::default();
    for _ in 0..16 {
        let mut any = ties.follow(m, cache);
        if any {
            crate::assembly::settle_inside(m, &mut s.bindings, next_id);
        }
        any |= crate::model::solve_mates(m);
        any |= crate::params::drive_places(m, &s.bindings, &vars).0;
        any |= crate::assembly::settle(m, &mut s.bindings, next_id);
        *next_rev = (*next_rev).max(*next_id);
        let mut rev = || {
            *next_rev += 1;
            *next_rev
        };
        any |= crate::derived::relink(m, |_| rev());
        refresh_cache(m, cache);
        any |= crate::place::follow(m, &mut s.references, cache, &vars, &mut rev);
        if !any {
            break;
        }
    }
}

/// The project as member `k` of its family, whole, and what is wrong with it: values that
/// cannot be worked out, bodies seen that cannot be built.
pub fn as_member(m: &Model, s: &Settings, k: usize) -> (Model, Settings, BuiltCache, Vec<String>) {
    let (mut m, mut s) = (m.clone(), s.clone());
    let mut id = m.last_id() + 1;
    let mut rev = m.iter().map(|b| b.rev).max().unwrap_or(0) + 1;
    let mut wrong = activate(&mut m, &mut s, Some(k), rev);
    let mut cache = BuiltCache::default();
    bring_up(&mut m, &mut s, &mut cache, &mut id, &mut rev);
    for b in m.iter().filter(|b| b.visible) {
        if let Some(e) = cache.get(b.id).and_then(|c| c.error.as_ref()) {
            wrong.push(format!("{}: {e}", b.name));
        }
    }
    (m, s, cache, wrong)
}

/// `name` as (part of) the name of a file.
pub fn file_name(name: &str) -> String {
    let t: String = name
        .trim()
        .chars()
        .map(|c| {
            if "/\\:*?\"<>|".contains(c) || c.is_control() {
                '_'
            } else {
                c
            }
        })
        .collect();
    t.trim_end_matches('.').to_string()
}

/// The files the members `names` go to, beside `path`: `bolt.step` gives `bolt-M8.step`, no two
/// the same also where capitals do not count.
pub fn files(path: &std::path::Path, names: &[String]) -> Vec<std::path::PathBuf> {
    let stem = path.file_stem().unwrap_or_default().to_string_lossy();
    let ext = path.extension().unwrap_or_default().to_string_lossy();
    let mut used: HashSet<String> = HashSet::new();
    let mut out = Vec::new();
    for n in names {
        let own = format!("{stem}-{}", file_name(n));
        let mut name = own.clone();
        let mut k = 2;
        while !used.insert(name.to_lowercase()) {
            name = format!("{own}_{k}");
            k += 1;
        }
        out.push(path.with_file_name(format!("{name}.{ext}")));
    }
    out
}

/// The parameters of the project worked out as member `k` has them.
pub fn values(s: &Settings, k: Option<usize>) -> Result<HashMap<String, f64>, (usize, String)> {
    let one = Settings {
        parameters: s.parameters.clone(),
        configurations: s.configurations.clone(),
        active: k,
        ..Default::default()
    };
    crate::expr::eval_table(&one.effective_parameters())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::assembly::tests::{block, body};
    use crate::doc::Binding;

    /// A plate of w by d by t with its values bound.
    fn plate() -> (Model, Settings) {
        let m = Model::from(vec![body(1, block(10.0, 10.0, 2.0), [0.0; 3])]);
        let bind = |field: &str, expr: &str| Binding {
            body: 1,
            at: vec![0],
            field: field.into(),
            expr: expr.into(),
        };
        let row = |n: &str, e: &str| (n.to_string(), e.to_string());
        let s = Settings {
            parameters: vec![row("w", "10"), row("d", "w / 2"), row("t", "2")],
            bindings: vec![
                bind("Length X", "w"),
                bind("Length Y", "d"),
                bind("Length Z", "t"),
            ],
            ..Default::default()
        };
        (m, s)
    }

    fn volume(m: &Model, cache: &BuiltCache) -> f64 {
        cache.get(m[0].id).unwrap().mesh.signed_volume()
    }

    #[test]
    fn a_table_of_text_becomes_the_family() {
        let (m, mut s) = plate();
        let text = "Part,w,t,hole\nsmall,20,,3\nlarge,40,\"max(2, w / 10)\",5\n\n,,,\n";
        assert_eq!(take_csv(&mut s, &m, text), Ok(2));
        assert_eq!(s.parameters[3], ("hole".into(), "3".into()));
        let size = |k: usize| {
            let (m, _, cache, wrong) = as_member(&m, &s, k);
            assert!(wrong.is_empty(), "{wrong:?}");
            volume(&m, &cache)
        };
        assert!((size(0) - 20.0 * 10.0 * 2.0).abs() < 1e-9);
        assert!((size(1) - 40.0 * 20.0 * 4.0).abs() < 1e-9);
        assert_eq!((member(&s, " LARGE"), member(&s, "none")), (Some(1), None));
        // the same comes back from both ways of writing it
        for (sep, comma) in [(',', false), (';', true), ('\t', true), ('\t', false)] {
            let text = to_text(&s, &m, sep, comma);
            let mut back = s.clone();
            assert_eq!(take_csv(&mut back, &m, &text), Ok(2), "{text}");
            assert_eq!(back, s, "{text}");
        }
    }

    #[test]
    fn a_spreadsheet_s_decimal_commas_and_tabs_are_read() {
        let (m, mut s) = plate();
        assert_eq!(
            take_csv(&mut s, &m, "\u{feff}Ad;w;t\r\nA;2,5;max(1,2)\r\n"),
            Ok(1)
        );
        assert_eq!(s.configurations[0].values[0].1, "2.5");
        assert_eq!(s.configurations[0].values[1].1, "max(1,2)");
        assert_eq!(take_csv(&mut s, &m, "Ad\tw\nB\t7,25\nC\t8"), Ok(2));
        assert_eq!(s.configurations[0].values[0].1, "7.25");
        // what is no such table changes nothing
        let was = s.clone();
        for bad in [
            "",
            "Name,w",
            "Name,w\nA,1\nA,2",
            "Name,w,w\nA,1,2",
            "Name,w\nA,1,2",
            "Name,w\n,1",
            "Name,two words\nA,1",
            "Name,b1 #9\nA,on",
            "Name,\"w\nA,1",
        ] {
            assert!(take_csv(&mut s, &m, bad).is_err(), "{bad}");
            assert_eq!(s, was, "{bad}");
        }
        assert!(faults(&s).is_empty());
        set_cell(&mut s.configurations[1], &Column::Value("t".into()), "2 +");
        let f = faults(&s);
        assert_eq!((f.len(), f[0].0, f[0].1.as_str()), (1, 1, "t"));
    }

    #[test]
    fn members_go_to_files_of_their_own() {
        let names = ["M8x1.25", "M8/L", "m8:l"].map(String::from);
        let f = files(std::path::Path::new("out/bolt.step"), &names);
        let f: Vec<String> = f.iter().map(|p| p.to_string_lossy().into()).collect();
        assert_eq!(
            f,
            [
                "out/bolt-M8x1.25.step",
                "out/bolt-M8_L.step",
                "out/bolt-m8_l_2.step"
            ]
        );
    }
}
