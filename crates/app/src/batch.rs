//! Many files at once: each opened, a macro played in it if one is chosen, and written in
//! another format into a folder.

use std::collections::HashSet;
use std::path::{Path, PathBuf};

use crate::cli::{self, Loaded};
use crate::macros::{play, Macro, With};
use crate::mcp::Session;
use crate::model::Body;

/// What is done with each file.
#[derive(Clone, Debug)]
pub struct Lot {
    pub play: Option<Macro>,
    pub into: PathBuf,
}

/// The formats offered: their names and extensions.
pub const FORMATS: [(&str, &str); 13] = [
    ("STEP", "step"),
    ("Nurbix project", "nbx"),
    ("IGES", "igs"),
    ("SAT", "sat"),
    ("STL", "stl"),
    ("OBJ", "obj"),
    ("3MF", "3mf"),
    ("glTF", "glb"),
    ("Web page", "html"),
    ("Drawing (PDF)", "pdf"),
    ("Drawing (DWG)", "dwg"),
    ("Drawing (DXF)", "dxf"),
    ("Picture (PNG)", "png"),
];

fn whole(p: &Path) -> PathBuf {
    std::fs::canonicalize(p).unwrap_or_else(|_| p.to_path_buf())
}

/// The file each of `files` is written to: no two the same, and none of `files` themselves.
pub fn outputs(files: &[PathBuf], into: &Path, ext: &str) -> Vec<PathBuf> {
    let mut taken: HashSet<PathBuf> = files.iter().map(|f| whole(f)).collect();
    let dir = whole(into);
    (files.iter())
        .map(|f| {
            let stem = f.file_stem().map(|s| s.to_string_lossy().into_owned());
            let stem = stem.unwrap_or_else(|| "model".into());
            let names = (1..).map(|k| match k {
                1 => format!("{stem}.{ext}"),
                k => format!("{stem}-{k}.{ext}"),
            });
            let mut free = names.filter(|n| taken.insert(dir.join(n)));
            into.join(free.next().unwrap_or_default())
        })
        .collect()
}

/// The bodies a macro is played on, one after the other, when all that are shown are meant:
/// of those alike in components one, as what is done to it is done to all of them.
pub fn each(bodies: &[Body]) -> Vec<u64> {
    let mut seen = HashSet::new();
    (bodies.iter())
        .filter(|b| b.visible && !b.used)
        .filter(|b| b.member.is_none_or(|m| seen.insert((m.def, m.slot))))
        .map(|b| b.id)
        .collect()
}

/// Plays `m` on `on`: a macro for one body on each of them.
pub fn play_on(
    m: &Macro,
    s: &mut Session,
    on: &[u64],
    edges: &[nurbix_brep::EdgeRef],
    mut told: impl FnMut(usize, usize),
) -> Result<Vec<u64>, String> {
    let need = m.picks().len();
    let runs: Vec<&[u64]> = match need {
        0 => vec![&[]],
        1 if !on.is_empty() => on.chunks(1).collect(),
        _ => vec![on],
    };
    let mut out = Vec::new();
    for (k, picks) in runs.iter().enumerate() {
        told(k, runs.len());
        let with = With {
            picks,
            edges,
            ..Default::default()
        };
        let name = (picks.first())
            .and_then(|id| s.bodies.iter().find(|b| b.id == *id))
            .map(|b| b.name.clone());
        let done = play(m, s, &with).map_err(|e| match name.filter(|_| runs.len() > 1) {
            Some(n) => format!("'{n}': {e}"),
            None => e,
        })?;
        out.extend(done.bodies);
    }
    out.retain(|id| s.bodies.iter().any(|b| b.id == *id && !b.used));
    Ok(out)
}

fn played(mut l: Loaded, m: &Macro) -> Result<Loaded, String> {
    let on = match m.picks().len() {
        0 => Vec::new(),
        _ => each(&l.bodies),
    };
    let top = l.bodies.iter().map(|b| b.id.max(b.rev)).max().unwrap_or(0);
    let comps = l.bodies.assembly.comps.iter().map(|c| c.id);
    let mut s = Session {
        next_id: comps.chain([top]).max().unwrap_or(0) + 1,
        bodies: std::mem::take(&mut l.bodies),
        cache: std::mem::take(&mut l.cache),
        settings: std::mem::take(&mut l.settings),
        ..Default::default()
    };
    play_on(m, &mut s, &on, &[], |_, _| {})?;
    (l.bodies, l.cache, l.settings) = (s.bodies, s.cache, s.settings);
    Ok(l)
}

/// What became of file `k` of `files`, written to `to`.
pub fn one(lot: &Lot, file: &Path, to: &Path) -> Result<String, String> {
    let mut l = cli::load(file)?;
    if let Some(m) = &lot.play {
        l = played(l, m)?;
    }
    std::fs::create_dir_all(&lot.into).map_err(|e| e.to_string())?;
    cli::write(&l, to, false)
}

/// `nurbix batch`.
pub fn run(args: &[String]) -> Result<String, String> {
    const USAGE: &str = "usage: nurbix batch <file>... --as <format> --into <folder> \
                         [--macro <file or name> [--with <value>=<number>]...]";
    let (mut files, mut ext, mut into) = (Vec::new(), None, None);
    let (mut which, mut with) = (None, Vec::new());
    let mut it = args.iter();
    while let Some(a) = it.next() {
        let mut next = || it.next().ok_or_else(|| USAGE.to_string());
        match a.as_str() {
            "--as" => ext = Some(next()?.trim_start_matches('.').to_ascii_lowercase()),
            "--into" => into = Some(PathBuf::from(next()?)),
            "--macro" => which = Some(next()?.clone()),
            "--with" => {
                let (name, v) = next()?.split_once('=').ok_or(USAGE)?;
                let v: f64 = v
                    .trim()
                    .parse()
                    .map_err(|_| format!("'{v}' is no number"))?;
                with.push((name.trim().to_string(), v));
            }
            o if o.starts_with("--") => return Err(USAGE.into()),
            f => files.push(PathBuf::from(f)),
        }
    }
    let (Some(ext), Some(into)) = (ext, into) else {
        return Err(USAGE.into());
    };
    if files.is_empty() || (which.is_none() && !with.is_empty()) {
        return Err(USAGE.into());
    }
    let mut play = which.map(|w| found(&w)).transpose()?;
    for (name, v) in with {
        let m = play.as_mut().ok_or(USAGE)?;
        m.set_ask(&name, v)?;
    }
    let to = outputs(&files, &into, &ext);
    for t in &to {
        cli::writable(t)?;
    }
    let lot = Lot { play, into };
    let (mut told, mut bad) = (Vec::new(), 0);
    for (f, to) in files.iter().zip(&to) {
        match one(&lot, f, to) {
            Ok(s) => told.push(format!("{}: {s}", f.display())),
            Err(e) => {
                bad += 1;
                let name = f.display().to_string();
                // (an error of reading has the name already)
                told.push(match e.starts_with(&name) {
                    true => e,
                    false => format!("{name}: {e}"),
                });
            }
        }
    }
    let told = told.join("\n");
    match bad {
        0 => Ok(told),
        n => Err(format!("{n} of {} files failed\n{told}", files.len())),
    }
}

/// The macro called `which`, or in the file of that name.
pub fn found(which: &str) -> Result<Macro, String> {
    let path = Path::new(which);
    if path.is_file() {
        return crate::macros::read(path).map_err(|e| format!("{which}: {e}"));
    }
    let dir = crate::macros::folder().ok_or("there is no folder of macros")?;
    let all = crate::macros::all_in(&dir).0;
    let names: Vec<String> = all.iter().map(|(_, m)| m.name.clone()).collect();
    let one = all
        .into_iter()
        .find(|(_, m)| m.name.eq_ignore_ascii_case(which.trim()));
    one.map(|(_, m)| m).ok_or_else(|| match names.is_empty() {
        true => format!("there is no macro '{which}'"),
        false => format!(
            "there is no macro '{which}' (there are: {})",
            names.join(", ")
        ),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn no_two_files_are_written_to_one_and_none_over_what_is_read() {
        let dir = std::env::temp_dir().join(format!("nurbix-batch-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let files = ["a.step", "a.stl", "b.stl"].map(|n| dir.join(n));
        for f in &files {
            std::fs::write(f, "").unwrap();
        }
        let to = outputs(&files, &dir, "stl");
        let names: Vec<String> = (to.iter())
            .map(|p| p.file_name().unwrap().to_string_lossy().into_owned())
            .collect();
        assert_eq!(names, ["a-2.stl", "a-3.stl", "b-2.stl"]);
        std::fs::remove_dir_all(&dir).ok();
    }
}
