//! The command line: `nurbix convert` and `nurbix info` read and write files without opening a
//! window, through the same code as the File menu ([`crate::files`]).

use crate::assembly::Model;
use crate::files::{self, PALETTE};
use crate::model::{refresh_cache, Body, BuiltCache, Pmi};
use nurbix_mesh::threemf;
use rayon::prelude::*;
use std::collections::HashMap;
use std::collections::HashSet;
use std::io::IsTerminal;
use std::path::Path;
use std::sync::Arc;

const HELP: &str = "\
Nurbix, a NURBS CAD

usage:
  nurbix [file]                    open the window, optionally with a file
  nurbix convert <input> <output>  convert a file to another format, without a window
  nurbix convert <input> <output.pdf> --3d
                                   a 3D PDF: the model to turn and zoom in a PDF reader
  nurbix convert <project.nbx> <output> --member <name>
                                   one member of the project's family of parts
  nurbix convert <project.nbx> <output> --members
                                   all of them, each in a file of its own (bolt.step: bolt-M8.step, ...)
  nurbix check <project.nbx> [--members]
                                   the project's rules (of every member of its family); fails when
                                   one is broken
  nurbix check <project.nbx> --drawing
                                   its drawing looked over for what it lacks, gives twice or shows
                                   badly; fails when something has to be put right
  nurbix machine <project.nbx> <output.nc> [controller]
                                   the project's machining job worked out, checked and written
                                   as G-code; fails when an operation runs into something
  nurbix turn <project.nbx> <output.nc>
                                   the same for its turning job
  nurbix wire <project.nbx> <output.nc>
                                   the same for its wire cutting job
  nurbix motion <project.nbx> <output.csv>
                                   its motion study worked out: places, speeds, forces, torques
                                   and power over time; fails when the mechanism locks
  nurbix strength <project.nbx> [study] [output.html|.vtk|.inp]
                                   its strength studies worked out, or the one named; fails when
                                   a part does not bear its loads
  nurbix flat <input> <output.dxf> [--k 0.44 | --table bends.csv] [--strokes 8]
                                   the bent sheets of a file laid flat, with their bend lines; of
                                   several each in a file of its own (out.dxf: out-Bracket.dxf, ...);
                                   wide bends in so many strokes
  nurbix batch <file>... --as <format> --into <folder> [--macro <file or name>]
                                   many files written in another format, a macro played in each
                                   (--with <value>=<number> for what it asks)
  nurbix info <file>               format, units, bodies, faces, size, volume and PMI of a file
  nurbix mcp                       a Model Context Protocol server on stdin/stdout, for AI
                                   assistants (claude mcp add nurbix -- nurbix mcp)
  nurbix --version | --help

input:  .step .stp .igs .iges .sat (ACIS, up to 7.0) .x_t .x_b (Parasolid) .jt (JT 9/10) .FCStd (FreeCAD) .brep .brp .3dm (Rhino)
        (OCCT) .stl .obj .3mf .nbx
output: .step .stp .igs .iges .sat .stl .obj .3mf .glb .nbx, a technical drawing .pdf .svg .dxf .dwg,
        a picture .png .jpg, a film .mp4 .avi .gif,
        a web page that shows the model (.html), a 3D PDF (.pdf with --3d)
window options: --open <file>  --screenshot <png>  --demo <name>  --lang <en|tr>";

/// The formats `convert` writes.
const OUTPUTS: [&str; 22] = [
    "step", "stp", "igs", "iges", "sat", "stl", "obj", "3mf", "glb", "nbx", "pdf", "svg", "dxf",
    "dwg", "png", "jpg", "jpeg", "mp4", "avi", "gif", "html", "htm",
];

fn film(loaded: &Loaded, output: &Path) -> Result<String, String> {
    let set = &loaded.settings;
    let film = set.film.clone().unwrap_or_default();
    let (reel, card) = crate::film::without_window(
        &film,
        &loaded.bodies,
        &loaded.cache,
        set,
        &set.render.clone().unwrap_or_default(),
        None,
    )?;
    let n = reel.film.frames();
    // (how far it is, for whoever waits at the terminal)
    let told = |k: usize| {
        if std::io::stderr().is_terminal() {
            eprint!("\r{k} / {n}");
        }
    };
    let bytes = reel.make(output, card.as_ref(), &told)?;
    Ok(format!(
        "Film of {} s, {n} frames, {:.1} MB written to {}",
        reel.film.seconds(),
        bytes as f64 / 1e6,
        output.display()
    ))
}

/// The version with the commit it is built from, e.g. `0.1.0 (1a2b3c4d5)`.
pub fn version() -> String {
    format!("{} ({})", env!("CARGO_PKG_VERSION"), env!("NURBIX_COMMIT"))
}

/// Whether `first` (the first argument) names a command rather than something for the window
/// (a file to open, an option).
pub fn is_command(first: &str) -> bool {
    matches!(
        first,
        "-h" | "--help"
            | "help"
            | "-V"
            | "--version"
            | "convert"
            | "check"
            | "machine"
            | "turn"
            | "wire"
            | "motion"
            | "strength"
            | "flat"
            | "info"
            | "batch"
            | "mcp"
    )
}

/// Runs a command; `None` when the arguments are for the window.
pub fn run(args: &[String]) -> Option<i32> {
    let (first, rest) = args.split_first()?;
    if !is_command(first) {
        return None;
    }
    let result = match first.as_str() {
        "-h" | "--help" | "help" => Ok(HELP.to_string()),
        "-V" | "--version" => Ok(format!(
            "nurbix {}\nCopyright (C) 2025-2026 Serhat Bilal\nLicence GPLv3+: GNU GPL version 3 or later \
             <https://gnu.org/licenses/gpl.html>.\nThis is free software: you are free to change \
             and redistribute it. There is NO WARRANTY, to the extent permitted by law.",
            version()
        )),
        "convert" => convert(rest),
        "check" => check(rest),
        "machine" => machine(rest),
        "turn" => turn(rest),
        "wire" => wire(rest),
        "motion" => motion(rest),
        "strength" => strength(rest),
        "flat" => flat(rest),
        "info" => info(rest),
        "batch" => crate::batch::run(rest),
        "mcp" => {
            let stdin = std::io::stdin();
            return Some(match crate::mcp::serve(stdin.lock(), std::io::stdout()) {
                Ok(()) => 0,
                Err(e) => {
                    eprintln!("nurbix mcp: {e}");
                    1
                }
            });
        }
        _ => return None,
    };
    Some(match result {
        Ok(text) => {
            println!("{text}");
            0
        }
        Err(e) => {
            eprintln!("nurbix: {e}");
            1
        }
    })
}

fn extension(path: &Path) -> String {
    path.extension()
        .map(|e| e.to_string_lossy().to_ascii_lowercase())
        .unwrap_or_default()
}

/// The bodies of a file, built, with their PMI and what the reader said of the file.
pub(crate) struct Loaded {
    pub(crate) bodies: Model,
    pub(crate) cache: BuiltCache,
    pmi: Pmi,
    /// A project's settings (the defaults for other files).
    pub(crate) settings: crate::doc::Settings,
    facts: Vec<(&'static str, String)>,
}

impl Loaded {
    /// Bodies with no solid (a failed construction chain, an empty file part).
    fn failed(&self) -> usize {
        self.bodies
            .iter()
            .filter(|b| {
                self.cache
                    .get(b.id)
                    .is_none_or(|c| c.error.is_some() || c.is_empty())
            })
            .count()
    }
}

pub(crate) fn load(path: &Path) -> Result<Loaded, String> {
    let (bodies, pmi, settings, facts) = if extension(path) == "nbx" {
        let text = std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
        let (mut bodies, mut settings) = crate::doc::load_project(&text, 1)?;
        // the parts that are in files of their own, as these are now
        for note in crate::partfile::follow(&mut bodies, &mut settings.bindings, path) {
            eprintln!("{note}");
        }
        (
            bodies,
            Pmi::default(),
            settings,
            vec![("format", "Nurbix project".into())],
        )
    } else {
        if !path.exists() {
            return Err(format!("{}: no such file", path.display()));
        }
        let imported = files::import_file(path)?;
        let mut pmi = Pmi::default();
        let (mut next_id, mut next_rev) = (1, 0);
        let mut model = Model::default();
        let mut loose = imported.bodies;
        if let Some(tree) = &imported.tree {
            let next = (&mut next_id, &mut next_rev);
            loose = files::put_components(tree, loose, &mut model, &mut Vec::new(), next, &mut pmi);
        }
        let bodies: Vec<Body> = loose
            .into_iter()
            .enumerate()
            .map(|(i, nb)| {
                let id = i as u64 + next_id;
                if let Some(p) = nb.pmi {
                    pmi.insert(id, p);
                }
                Body {
                    id,
                    name: nb.name,
                    geom: nb.geom,
                    xf: nb.xf,
                    rot: [0.0; 3],
                    pos: [0.0; 3],
                    color: nb.color.unwrap_or(PALETTE[(id as usize) % PALETTE.len()]),
                    density: 1.0,
                    mates: Vec::new(),
                    visible: true,
                    rev: 0,
                    tail: Default::default(),
                    used: false,
                    callouts: Vec::new(),
                    looks: Default::default(),
                    card: nb.card,
                    member: None,
                }
            })
            .collect();
        let mut names = HashMap::new();
        for c in &model.assembly.comps {
            *names.entry(c.def).or_insert(0usize) += 1;
        }
        let mut facts = imported.facts;
        if !names.is_empty() {
            let comps = model.assembly.comps.len();
            facts.push((
                "assembly",
                format!("{comps} components of {} parts", names.len()),
            ));
        }
        bodies.into_iter().for_each(|b| model.push(b));
        (model, pmi, Default::default(), facts)
    };
    let mut cache = BuiltCache::default();
    refresh_cache(&bodies, &mut cache);
    Ok(Loaded {
        bodies,
        cache,
        pmi,
        settings,
        facts,
    })
}

/// `output`, if it is named as a file that can be written.
pub fn writable(output: &Path) -> Result<&Path, String> {
    let ext = extension(output);
    if !OUTPUTS.contains(&ext.as_str()) {
        return Err(format!(
            "cannot write '.{ext}' files (output: .{})",
            OUTPUTS.join(" .")
        ));
    }
    Ok(output)
}

/// What `convert` is asked to do.
struct Asked<'a> {
    input: &'a Path,
    output: &'a Path,
    three_d: bool,
    /// The member of the family to write (`--member`).
    member: Option<&'a str>,
    /// Every member, each in a file of its own (`--members`).
    all: bool,
}

fn asked(args: &[String]) -> Result<Asked<'_>, String> {
    const USAGE: &str =
        "usage: nurbix convert <input> <output> [--3d] [--member <name> | --members]";
    let (mut files, mut three_d, mut member, mut all) = (Vec::new(), false, None, false);
    let mut it = args.iter();
    while let Some(a) = it.next() {
        match a.as_str() {
            "--3d" => three_d = true,
            "--members" => all = true,
            "--member" => member = Some(it.next().ok_or(USAGE)?.as_str()),
            f => files.push(Path::new(f)),
        }
    }
    let [input, output] = files[..] else {
        return Err(USAGE.into());
    };
    if all && member.is_some() {
        return Err(USAGE.into());
    }
    let ext = extension(output);
    if three_d && ext != "pdf" {
        return Err("--3d writes a .pdf".into());
    }
    writable(output)?;
    Ok(Asked {
        input,
        output,
        three_d,
        member,
        all,
    })
}

fn convert(args: &[String]) -> Result<String, String> {
    let a = asked(args)?;
    let mut loaded = load(a.input)?;
    if !a.all && a.member.is_none() {
        return write(&loaded, a.output, a.three_d);
    }
    let family = &loaded.settings.configurations;
    if family.is_empty() {
        return Err(format!(
            "{}: there is no family of parts in it",
            a.input.display()
        ));
    }
    let Some(name) = a.member else {
        let done = write_members(
            &loaded.bodies,
            &loaded.settings,
            a.output,
            a.three_d,
            |_| {},
        );
        let bad = done.iter().filter(|d| d.is_err()).count();
        let told: Vec<String> = done.into_iter().map(|d| d.unwrap_or_else(|e| e)).collect();
        let told = told.join("\n");
        return if bad == 0 { Ok(told) } else { Err(told) };
    };
    let Some(k) = crate::family::member(&loaded.settings, name) else {
        let names: Vec<&str> = family.iter().map(|c| c.name.as_str()).collect();
        return Err(format!(
            "there is no '{name}' in the table (it has: {})",
            names.join(", ")
        ));
    };
    let (bodies, settings, cache, wrong) =
        crate::family::as_member(&loaded.bodies, &loaded.settings, k);
    if let Some(why) = wrong.first() {
        return Err(format!("{name}: {why}"));
    }
    (loaded.bodies, loaded.settings, loaded.cache) = (bodies, settings, cache);
    write(&loaded, a.output, a.three_d)
}

/// Each member of the family in the project written to a file of its own beside `output`
/// (`bolt.step`: `bolt-M8.step`, ...), and what came of each. `at` hears which is being made.
/// A member that cannot be built as the table has it is not written.
pub fn write_members(
    bodies: &Model,
    settings: &crate::doc::Settings,
    output: &Path,
    three_d: bool,
    mut at: impl FnMut(usize),
) -> Vec<Result<String, String>> {
    let all = &settings.configurations;
    let names: Vec<String> = all.iter().map(|c| c.name.clone()).collect();
    let mut out = Vec::new();
    for (k, path) in crate::family::files(output, &names).iter().enumerate() {
        at(k);
        let (bodies, settings, cache, wrong) = crate::family::as_member(bodies, settings, k);
        let done = match wrong.first() {
            Some(why) => Err(why.clone()),
            // (what must hold and does not is no part to be made)
            None => match broken(&bodies, &settings, &cache) {
                Some(why) => Err(why),
                None => {
                    let one = Loaded {
                        bodies,
                        cache,
                        pmi: Pmi::default(),
                        settings,
                        facts: Vec::new(),
                    };
                    write(&one, path, three_d)
                }
            },
        };
        out.push(done.map_err(|e| format!("{}: {e}", names[k])));
    }
    out
}

/// The project's rules that must hold and do not.
fn broken(m: &Model, s: &crate::doc::Settings, cache: &BuiltCache) -> Option<String> {
    let told = crate::rules::look(m, s, cache, &mut Default::default());
    crate::rules::against(s, &told)
}

/// The rules of a project, each with what became of it; an error when one that must hold does
/// not.
fn check(args: &[String]) -> Result<String, String> {
    const USAGE: &str = "usage: nurbix check <project.nbx> [--members | --drawing]";
    match args {
        [f, d] | [d, f] if d == "--drawing" => return check_drawing(f),
        _ => {}
    }
    let (file, all) = match args {
        [f] => (f, false),
        [f, m] | [m, f] if m == "--members" => (f, true),
        _ => return Err(USAGE.into()),
    };
    let loaded = load(Path::new(file))?;
    let s = &loaded.settings;
    if s.rules.is_empty() {
        return Err(format!("{file}: there are no rules in it"));
    }
    let count = s.configurations.len();
    if all && count == 0 {
        return Err(format!("{file}: there is no family of parts in it"));
    }
    let mut rows = Vec::new();
    let mut fine = true;
    let mut look = |m: &Model, s: &crate::doc::Settings, cache: &BuiltCache, wrong: &[String]| {
        if let Some(k) = s.active.filter(|_| all) {
            rows.push(format!("{}:", s.configurations[k].name));
        }
        if let Some(why) = wrong.first() {
            fine = false;
            rows.push(format!("  FAILED   {why}"));
            return;
        }
        let told = crate::rules::look(m, s, cache, &mut Default::default());
        for (r, t) in s.rules.iter().zip(&told) {
            use crate::rules::Verdict;
            let said = crate::rules::said(r, t);
            rows.push(match &t.verdict {
                Verdict::Holds => format!("  ok       {} {}", r.name, t.seen_text()),
                Verdict::Broken if r.mild => format!("  warning  {said}"),
                Verdict::Broken => format!("  BROKEN   {said}"),
                Verdict::Unknown(e) => format!("  unknown  {}: {e}", r.name),
            });
        }
        fine &= crate::rules::against(s, &told).is_none();
    };
    if all {
        for k in 0..count {
            let (m, s, cache, wrong) = crate::family::as_member(&loaded.bodies, s, k);
            look(&m, &s, &cache, &wrong);
        }
    } else {
        look(&loaded.bodies, s, &loaded.cache, &[]);
    }
    let text = rows.join("\n");
    if fine {
        Ok(text)
    } else {
        Err(text)
    }
}

/// What is wrong with the project's drawing; an error when some of it has to be put right.
fn check_drawing(file: &str) -> Result<String, String> {
    let loaded = load(Path::new(file))?;
    let drawing = &loaded.settings.drawing;
    let found = crate::app::drawing_check::findings(&loaded.bodies, &loaded.cache, drawing);
    if found.is_empty() {
        return Ok(format!("{file}: nothing found"));
    }
    let lines = crate::app::drawing_check::listed(&found, drawing.sheets.len() > 1);
    let of = |f: &nurbix_mesh::drawing::Finding| match f.what.grave() {
        true => "WRONG",
        false => "look ",
    };
    let rows: Vec<String> = (found.iter().zip(lines))
        .map(|(f, l)| format!("  {}  {l}", of(f)))
        .collect();
    let text = format!("{file}: {} things found\n{}", found.len(), rows.join("\n"));
    match found.iter().any(|f| f.what.grave()) {
        true => Err(text),
        false => Ok(text),
    }
}

/// Writes what was loaded to `output`, in the format its name says; what was done.
pub(crate) fn write(loaded: &Loaded, output: &Path, three_d: bool) -> Result<String, String> {
    let ext = extension(output);
    const NOTHING: &str = "nothing to write: no body of the input could be built";
    let stem = output
        .file_stem()
        .map(|s| s.to_string_lossy().into_owned())
        .unwrap_or_else(|| "model".into());
    let (bytes, done) = match ext.as_str() {
        "pdf" if three_d => {
            let settings = nurbix_mesh::render::Settings {
                samples: 16,
                clean: true,
                ..Default::default()
            };
            let (bytes, n) =
                files::pdf3d_file(&loaded.bodies, &loaded.cache, None, &settings, &stem)
                    .ok_or(NOTHING)?;
            (
                bytes,
                format!("3D PDF of {n} bodies written to {}", output.display()),
            )
        }
        "step" | "stp" | "igs" | "iges" | "sat" => {
            let cad = files::Cad::of(&ext).ok_or(NOTHING)?;
            let file = files::cad_file(
                &loaded.bodies,
                &loaded.bodies.assembly,
                &loaded.cache,
                &loaded.pmi,
                &stem,
                cad,
            )
            .ok_or(match files::too_fine(&loaded.bodies, &loaded.cache) {
                0 => NOTHING,
                _ => files::TOO_FINE,
            })?;
            let done = file.written(output);
            (file.text.into_bytes(), done)
        }
        "stl" | "obj" => {
            let (bytes, tris) =
                files::mesh_file(&loaded.bodies, &loaded.cache, ext == "obj").ok_or(NOTHING)?;
            (
                bytes,
                format!("Exported {tris} triangles to {}", output.display()),
            )
        }
        "html" | "htm" => {
            let (bytes, n, why) = crate::page::without_window(
                &loaded.bodies,
                &loaded.cache,
                &loaded.settings,
                &stem,
                "",
                Default::default(),
            )
            .ok_or(NOTHING)?;
            if let Some(e) = why {
                eprintln!("the page is without the motion: {e}");
            }
            (
                bytes,
                format!("Web page of {n} bodies written to {}", output.display()),
            )
        }
        // the project's film, or the model going round once
        "mp4" | "avi" | "gif" => return film(loaded, output),
        // a picture, as the project says how it is made
        "png" | "jpg" | "jpeg" => {
            let setup = loaded.settings.render.clone().unwrap_or_default().sound();
            let (bytes, n) = files::picture(&loaded.bodies, &loaded.cache, &setup, None, output)?;
            (
                bytes,
                format!("Picture of {n} bodies written to {}", output.display()),
            )
        }
        "glb" => {
            let (bytes, n) = files::glb_file(&loaded.bodies, &loaded.cache).ok_or(NOTHING)?;
            (
                bytes,
                format!("Exported {n} bodies to {}", output.display()),
            )
        }
        "pdf" | "svg" | "dxf" | "dwg" => {
            use crate::app::drawing::{drawing_files_of, sheet_path, DrawingFormat};
            let mut files = drawing_files_of(
                &loaded.bodies,
                &loaded.cache,
                &loaded.settings.drawing,
                None,
                &stem,
                DrawingFormat::of_path(output),
            )
            .into_iter();
            let first = files.next().ok_or(NOTHING)?;
            let mut done = format!("Drawing written to {}", output.display());
            // (all but a PDF are of one sheet: the others in files beside it)
            for (i, bytes) in files.enumerate() {
                let path = sheet_path(output, i + 2);
                std::fs::write(&path, bytes).map_err(|e| format!("{}: {e}", path.display()))?;
                done += &format!(", {}", path.display());
            }
            (first, done)
        }
        "3mf" => {
            let objects = files::export_objects(&loaded.bodies, &loaded.cache);
            if objects.is_empty() {
                return Err(NOTHING.into());
            }
            let done = format!("Exported {} bodies to {}", objects.len(), output.display());
            (threemf::write_3mf(&objects), done)
        }
        _ => {
            let done = format!(
                "Saved {} bodies to {}",
                loaded.bodies.len(),
                output.display()
            );
            (
                crate::partfile::text_at(&loaded.bodies, &loaded.settings, output).into_bytes(),
                done,
            )
        }
    };
    std::fs::write(output, bytes).map_err(|e| format!("{}: {e}", output.display()))?;
    Ok(match loaded.failed() {
        0 => done,
        n => format!("{done} ({n} bodies could not be built and were left out)"),
    })
}

/// A length or volume with up to three decimals, trailing zeros dropped.
fn num(x: f64) -> String {
    let s = format!("{x:.3}");
    let s = s.trim_end_matches('0').trim_end_matches('.');
    if s == "-0" {
        "0".into()
    } else {
        s.into()
    }
}

/// The machining job of a project as G-code (a file for each setup, where the job asks for it).
fn machine(args: &[String]) -> Result<String, String> {
    let (file, output, controller) =
        match args {
            [f, o] => (f, o, None),
            [f, o, c] => (f, o, Some(c)),
            _ => return Err(
                "usage: nurbix machine <project.nbx> <output.nc> [controller, or the file of one]"
                    .into(),
            ),
        };
    let mut loaded = load(Path::new(file))?;
    let job = (loaded.settings.machining.as_mut())
        .ok_or_else(|| format!("{file}: there is no machining job in it"))?;
    if let Some(c) = controller {
        job.output.take(&crate::controls::Chosen::for_a(
            nurbix_mesh::post::Machine::Mill,
            c,
        )?);
    }
    let job = &*job;
    let input = crate::job::Input::of(job, &loaded.bodies, &loaded.cache)?;
    let planned = crate::job::plan(job, &input, &Default::default())?;
    let mut said = crate::job::report(job, &planned);
    if !crate::job::sound(&planned) {
        return Err(format!("{file}: not written\n{}", said.join("\n")));
    }
    said.extend(crate::job::write_files(job, &planned, Path::new(output))?);
    Ok(said.join("\n"))
}

/// The turning job of a project as G-code.
fn turn(args: &[String]) -> Result<String, String> {
    use crate::lathe::{plan, report, sound, write_files, Input};
    let [file, output] = args else {
        return Err("usage: nurbix turn <project.nbx> <output.nc>".into());
    };
    let loaded = load(Path::new(file))?;
    let job = (loaded.settings.turning.as_ref())
        .ok_or_else(|| format!("{file}: there is no turning job in it"))?;
    let input = Input::of(job, &loaded.bodies, &loaded.cache)?;
    let planned = plan(job, &input)?;
    let mut said = report(job, &input, &planned);
    if !sound(&planned) {
        return Err(format!("{file}: not written\n{}", said.join("\n")));
    }
    said.extend(write_files(job, &planned, Path::new(output))?);
    Ok(said.join("\n"))
}

/// The wire cutting job of a project as G-code.
fn wire(args: &[String]) -> Result<String, String> {
    use crate::wire_job::{plan, report, write_file, Input};
    let [file, output] = args else {
        return Err("usage: nurbix wire <project.nbx> <output.nc>".into());
    };
    let loaded = load(Path::new(file))?;
    let job = (loaded.settings.wire_cutting.as_ref())
        .ok_or_else(|| format!("{file}: there is no wire cutting job in it"))?;
    let input = Input::of(job, &loaded.bodies, &loaded.cache)?;
    let (job, planned) = plan(job, &input, None)?;
    let mut said = report(&job, &planned);
    if planned.program.is_err() {
        return Err(format!("{file}: not written\n{}", said.join("\n")));
    }
    said.push(write_file(&planned, Path::new(output))?);
    Ok(said.join("\n"))
}

/// The motion study of a project as a table over time.
fn motion(args: &[String]) -> Result<String, String> {
    let [file, output] = args else {
        return Err("usage: nurbix motion <project.nbx> <output.csv>".into());
    };
    let loaded = load(Path::new(file))?;
    let s = &loaded.settings;
    let study =
        (s.motion.as_ref()).ok_or_else(|| format!("{file}: there is no motion study in it"))?;
    let vars = crate::family::values(s, s.active).unwrap_or_default();
    let out = crate::mechanism::work(study, &loaded.bodies, &loaded.cache, &vars, &|_| {})?;
    std::fs::write(output, out.csv()).map_err(|e| format!("{output}: {e}"))?;
    let mut said = out.notes.clone();
    said.extend(out.report());
    said.push(format!("{output}: written"));
    match &out.stopped {
        Some((t, why)) => Err(format!(
            "stopped after {} s: {why}\n{}",
            crate::mechanism::figure(*t),
            said.join("\n")
        )),
        None => Ok(said.join("\n")),
    }
}

/// The bent sheets of a file laid flat.
fn flat(args: &[String]) -> Result<String, String> {
    use nurbix_brep::bend_rule::{BendRule, BendTable};
    let usage =
        "usage: nurbix flat <input> <output.dxf> [--k 0.44 | --table bends.csv] [--strokes 8]";
    let mut how = crate::flat::FlatHow::default();
    let mut files: Vec<&String> = Vec::new();
    let mut rest = args.iter();
    while let Some(a) = rest.next() {
        let mut value = || rest.next().ok_or(usage);
        match a.as_str() {
            "--k" => {
                let k = value()?.parse::<f64>().ok();
                let k = k.filter(|k| (0.0..=1.0).contains(k));
                how.rule = Some(BendRule::K(k.ok_or("--k wants a number from 0 to 1")?));
            }
            "--table" => {
                let v = value()?;
                let text = std::fs::read_to_string(v).map_err(|e| format!("{v}: {e}"))?;
                let table = BendTable::parse(v, &text).map_err(|e| format!("{v}: {e}"))?;
                how.rule = Some(BendRule::Table(Arc::new(table)));
            }
            "--strokes" => {
                let n = value()?.parse::<usize>().ok();
                let n = n.filter(|n| (1..=60).contains(n));
                how.strokes = n.ok_or("--strokes wants a whole number from 1 to 60")?;
            }
            _ => files.push(a),
        }
    }
    let [input, output] = files[..] else {
        return Err(usage.into());
    };
    let (input, output) = (Path::new(input), Path::new(output));
    if extension(output) != "dxf" {
        return Err(usage.into());
    }
    let loaded = load(input)?;
    let (mut sheets, mut why) = (Vec::new(), String::new());
    for b in loaded.bodies.iter().filter(|b| b.visible) {
        let source = crate::derived::Source::new(b, nurbix_brep::Xform::IDENTITY);
        match crate::flat::laid(&how, &source) {
            Ok(f) => sheets.push((b.name.clone(), f)),
            Err(e) => why = format!("{}: {e}", b.name),
        }
    }
    // (of several bodies those that are not bent sheet are no business of this)
    let (all, mut rest) = (sheets.len(), 0);
    if all > 1 {
        sheets.retain(|(_, f)| f.left_out <= 0.05);
        rest = all - sheets.len();
        why = "none of the bodies is bent sheet".into();
    }
    if sheets.is_empty() {
        return Err(match why.is_empty() {
            true => format!("{}: there is no body in it", input.display()),
            false => why,
        });
    }
    let alone = sheets.len() == 1;
    let mut said = Vec::new();
    let mut taken = HashSet::new();
    for (name, f) in &sheets {
        let path = if alone {
            output.to_path_buf()
        } else {
            let plain = |c: char| {
                if c.is_alphanumeric() || "-_. ".contains(c) {
                    c
                } else {
                    '_'
                }
            };
            let stem = output.file_stem().unwrap_or_default().to_string_lossy();
            let own: String = name.chars().map(plain).collect();
            let named = |n: usize| match n {
                1 => format!("{stem}-{own}.dxf"),
                n => format!("{stem}-{own}-{n}.dxf"),
            };
            let free = (1..).map(named).find(|n| taken.insert(n.clone()));
            output.with_file_name(free.unwrap_or_default())
        };
        std::fs::write(&path, f.to_dxf()).map_err(|e| format!("{}: {e}", path.display()))?;
        let (lo, hi) = f.bounds();
        said.push(format!(
            "{}: {name}, {:.2} thick, {:.2} x {:.2} laid flat, {} cut out",
            path.display(),
            f.thickness,
            hi[0] - lo[0],
            hi[1] - lo[1],
            f.loops.len() - 1,
        ));
        for b in &f.bends {
            let long: f64 = b.lines.iter().map(|l| (l[1] - l[0]).length()).sum();
            said.push(format!(
                "  bend {} {:.1} degrees, radius {:.2}, {:.2} long, takes {:.3}",
                if b.angle > 0.0 { "up" } else { "down" },
                b.angle.abs(),
                b.radius,
                long,
                b.allowance
            ));
        }
        if f.left_out > 0.01 {
            let share = 100.0 * f.left_out;
            said.push(format!(
                "  {share:.0} % of the body is not the sheet's and is left out"
            ));
        }
    }
    if rest > 0 {
        said.push(format!(
            "{rest} bodies that are not bent sheet were left out"
        ));
    }
    Ok(said.join("\n"))
}

/// The strength studies of a project, worked out and told.
fn strength(args: &[String]) -> Result<String, String> {
    let usage = "usage: nurbix strength <project.nbx> [study] [output.html|output.vtk|output.inp]";
    let Some((file, rest)) = args.split_first() else {
        return Err(usage.into());
    };
    let is_file = |a: &String| [".vtk", ".inp", ".html"].iter().any(|e| a.ends_with(e));
    let (name, output) = match rest {
        [] => (None, None),
        [a] if is_file(a) => (None, Some(a)),
        [a] => (Some(a), None),
        [a, b] if is_file(b) => (Some(a), Some(b)),
        _ => return Err(usage.into()),
    };
    let loaded = load(Path::new(file))?;
    let all = &loaded.settings.strength;
    let studies: Vec<_> = all
        .iter()
        .filter(|s| name.is_none_or(|n| s.name == *n))
        .collect();
    if studies.is_empty() {
        return Err(match name {
            Some(n) if !all.is_empty() => format!("{file}: there is no strength study {n:?} in it"),
            _ => format!("{file}: there is no strength study in it"),
        });
    }
    if output.is_some() && studies.len() > 1 {
        return Err("say which study is to be written".into());
    }
    let (mut said, mut borne) = (Vec::new(), true);
    for s in studies {
        let out = crate::strength::work(s, &loaded.bodies, &loaded.cache, &|_| true)
            .map_err(|e| format!("{}: {e}", s.name))?;
        let own = out.borne(s);
        said.push(format!(
            "{}{}",
            s.name,
            if own { "" } else { ": DOES NOT BEAR ITS LOADS" }
        ));
        said.extend(
            out.report(s, &loaded.bodies)
                .iter()
                .map(|l| format!("  {l}")),
        );
        if let Some(p) = output {
            let project = Path::new(file).file_stem().unwrap_or_default();
            out.keep(
                Path::new(p),
                &project.to_string_lossy(),
                s,
                &loaded.bodies,
                &loaded.cache,
            )?;
            said.push(format!("{p}: written"));
        }
        borne &= own;
    }
    match borne {
        true => Ok(said.join("\n")),
        false => Err(said.join("\n")),
    }
}

fn info(args: &[String]) -> Result<String, String> {
    let [file] = args else {
        return Err("usage: nurbix info <file>".into());
    };
    let path = Path::new(file);
    let loaded = load(path)?;
    let mut rows: Vec<(&str, String)> = vec![("file", path.display().to_string())];
    rows.extend(loaded.facts.iter().map(|(k, v)| (*k, v.clone())));

    let family = &loaded.settings.configurations;
    if !family.is_empty() {
        let names: Vec<&str> = family.iter().map(|c| c.name.as_str()).collect();
        rows.push(("family", names.join(", ")));
    }
    // (each body's volume is kept once it is known: all of them worked out at once, those of
    // bodies that are the same part once)
    let mut seen = HashSet::new();
    let shown: Vec<_> = (loaded.bodies.iter())
        .filter_map(|b| loaded.cache.get(b.id))
        .filter(|built| !built.mesh.triangles.is_empty() && seen.insert(Arc::as_ptr(built)))
        .collect();
    shown.par_iter().for_each(|built| {
        built.measures();
    });
    let (mut brep, mut meshes, mut tris, mut closed) = (0, 0, 0, 0);
    let mut open: Vec<&str> = Vec::new();
    let mut parts: HashSet<*const nurbix_brep::Part> = HashSet::new();
    let mut faces = 0;
    let mut volume = 0.0;
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for b in &loaded.bodies {
        let Some(built) = loaded.cache.get(b.id) else {
            continue;
        };
        if built.mesh.triangles.is_empty() {
            continue;
        }
        match &built.part {
            Some(p) => {
                brep += 1;
                if parts.insert(Arc::as_ptr(p)) {
                    faces += p.faces.len();
                }
            }
            None => meshes += 1,
        }
        tris += built.mesh.triangles.len();
        let wx = b.world_xform();
        volume += built.measures().volume * wx.s.powi(3);
        let (a, c) = built.bounds;
        for corner in 0..8 {
            let q = nurbix_nurbs::Vec3::new(
                if corner & 1 == 0 { a.x } else { c.x },
                if corner & 2 == 0 { a.y } else { c.y },
                if corner & 4 == 0 { a.z } else { c.z },
            );
            let w = wx.point(q);
            for (k, v) in [w.x, w.y, w.z].into_iter().enumerate() {
                lo[k] = lo[k].min(v);
                hi[k] = hi[k].max(v);
            }
        }
        let mut m = (*built.mesh).clone();
        let diag = (c - a).length().max(1e-9);
        m.weld(diag * 1e-6); // as `closure_sweep` judges it
        if m.is_closed() {
            closed += 1;
        } else {
            open.push(&b.name);
        }
    }
    let built = brep + meshes;
    rows.push((
        "bodies",
        format!("{} ({brep} B-Rep, {meshes} mesh)", loaded.bodies.len()),
    ));
    if !parts.is_empty() {
        rows.push(("parts", format!("{} with {faces} faces", parts.len())));
    }
    rows.push(("triangles", tris.to_string()));
    if built > 0 {
        rows.push((
            "size",
            format!(
                "{} × {} × {} mm",
                num(hi[0] - lo[0]),
                num(hi[1] - lo[1]),
                num(hi[2] - lo[2])
            ),
        ));
        rows.push(("volume", format!("{} mm³", num(volume))));
        let names = match open.len() {
            0 => String::new(),
            1..=3 => format!(" (open: {})", open.join(", ")),
            n => format!(" (open: {} and {} more)", open[..3].join(", "), n - 3),
        };
        rows.push(("closed", format!("{closed} of {built} bodies{names}")));
    }
    let failed = loaded.failed();
    if failed > 0 {
        rows.push(("failed", format!("{failed} bodies could not be built")));
    }
    let width = rows
        .iter()
        .map(|(k, _)| k.chars().count())
        .max()
        .unwrap_or(0);
    Ok(rows
        .iter()
        .map(|(k, v)| format!("{k:width$}  {v}"))
        .collect::<Vec<_>>()
        .join("\n"))
}

#[cfg(test)]
mod tests {

    #[test]
    fn commands_are_told_from_what_the_window_opens() {
        for c in ["convert", "info", "mcp", "--help", "-V"] {
            assert!(super::is_command(c), "{c}");
        }
        for w in ["model.step", "--demo", "--open", "C:\\parts\\a.nbx", ""] {
            assert!(!super::is_command(w), "{w}");
        }
    }
    use super::*;

    fn scratch(name: &str) -> std::path::PathBuf {
        let dir = std::env::temp_dir().join(format!("nurbix-cli-{}-{name}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        dir
    }

    fn args(a: &[&str]) -> Vec<String> {
        a.iter().map(|s| s.to_string()).collect()
    }

    fn block_step(dir: &Path) -> std::path::PathBuf {
        let path = dir.join("block.step");
        let part = nurbix_brep::primitives::box_part(10.0, 20.0, 30.0);
        std::fs::write(&path, nurbix_step::write_step(&[part], "block")).unwrap();
        path
    }

    #[test]
    fn files_and_window_options_are_left_to_the_window() {
        assert_eq!(run(&args(&[])), None);
        assert_eq!(run(&args(&["model.step"])), None);
        assert_eq!(run(&args(&["--demo", "fillet"])), None);
        assert_eq!(
            run(&args(&["--open", "a.step", "--screenshot", "a.png"])),
            None
        );
        assert_eq!(run(&args(&["--version"])), Some(0));
        assert_eq!(run(&args(&["convert", "only-one.step"])), Some(1));
    }

    #[test]
    fn a_3d_pdf_holds_the_model_as_u3d() {
        let dir = scratch("pdf3d");
        let step = block_step(&dir);
        let out = dir.join("block.pdf");
        let (s, o) = (step.to_str().unwrap(), out.to_str().unwrap());
        let done = convert(&args(&[s, o, "--3d"])).unwrap();
        assert!(done.starts_with("3D PDF of 1 bodies"), "{done}");
        let pdf = std::fs::read(&out).unwrap();
        assert!(pdf.starts_with(b"%PDF-1.7"));
        let text = String::from_utf8_lossy(&pdf);
        assert!(text.contains("/Subtype /3D /Rect") && text.contains("/Subtype /U3D"));
        assert!(text.contains("/Title (block)"));
        // --3d writes PDF only; a plain .pdf stays a drawing
        assert!(convert(&args(&[s, dir.join("b.step").to_str().unwrap(), "--3d"])).is_err());
        convert(&args(&[s, o])).unwrap();
        assert!(std::fs::read(&out).unwrap().starts_with(b"%PDF-1.4"));
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn a_project_becomes_a_picture_as_it_says() {
        let dir = scratch("picture");
        let loaded = load(&block_step(&dir)).unwrap();
        let settings = crate::doc::Settings {
            render: Some(crate::studio::Setup {
                size: [48, 32],
                samples: 2,
                ..Default::default()
            }),
            ..Default::default()
        };
        let project = dir.join("block.nbx");
        let text = crate::doc::save_project(&loaded.bodies, &settings);
        std::fs::write(&project, text).unwrap();
        for ext in ["png", "jpg"] {
            let out = dir.join(format!("block.{ext}"));
            let ask = args(&[project.to_str().unwrap(), out.to_str().unwrap()]);
            let done = convert(&ask).unwrap();
            assert!(done.starts_with("Picture of 1 bodies"), "{done}");
            let img = image::open(&out).unwrap();
            assert_eq!((img.width(), img.height()), (48, 32));
        }
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn a_step_part_converts_to_every_format_and_reads_back_whole() {
        let dir = scratch("convert");
        let step = block_step(&dir);
        let pictures = ["png", "jpg", "jpeg", "mp4", "avi", "gif"];
        for ext in OUTPUTS.into_iter().filter(|e| !pictures.contains(e)) {
            let out = dir.join(format!("out.{ext}"));
            let done = convert(&args(&[step.to_str().unwrap(), out.to_str().unwrap()])).unwrap();
            assert!(done.contains(out.to_str().unwrap()), "{done}");
            if ext == "glb" {
                let glb = std::fs::read(&out).unwrap();
                assert_eq!(&glb[0..4], b"glTF");
                assert!(String::from_utf8_lossy(&glb).contains("\"scenes\":[{\"nodes\":[0]}]"));
                continue;
            }
            if matches!(ext, "html" | "htm") {
                let page = std::fs::read_to_string(&out).unwrap();
                assert!(page.starts_with("<!doctype html>") && page.contains("<title>out</title>"));
                continue;
            }
            // a drawing: its sizes written on it
            if matches!(ext, "pdf" | "svg" | "dxf" | "dwg") {
                let bytes = std::fs::read(&out).unwrap();
                let head: &[u8] = match ext {
                    "pdf" => b"%PDF-1.4",
                    "svg" => b"<svg",
                    "dwg" => b"AC1015",
                    _ => b"0\nSECTION",
                };
                assert!(bytes.starts_with(head), "{ext}");
                if !matches!(ext, "pdf" | "dwg") {
                    let text = String::from_utf8(bytes).unwrap();
                    assert!(text.contains("30") && text.contains("20"), "{ext}");
                }
                continue;
            }
            let back = load(&out).unwrap();
            assert_eq!(back.bodies.len(), 1, "{ext}");
            assert_eq!(back.failed(), 0, "{ext}");
            let built = back.cache.get(back.bodies[0].id).unwrap();
            assert!(
                (built.volume - 6000.0).abs() < 1e-6 * 6000.0,
                "{ext}: {}",
                built.volume
            );
            // the B-Rep formats keep the six faces, the mesh formats a closed mesh
            match ext {
                "step" | "stp" | "igs" | "iges" | "sat" | "nbx" => {
                    assert_eq!(built.part.as_ref().map(|p| p.faces.len()), Some(6), "{ext}")
                }
                _ => assert!(built.part.is_none(), "{ext}"),
            }
        }
        std::fs::remove_dir_all(&dir).ok();
    }

    #[test]
    fn a_project_is_converted_with_its_part_files_as_they_are_now() {
        let dir = scratch("parts");
        let step = |x: f64| {
            let path = dir.join("block.step");
            let part = nurbix_brep::primitives::box_part(x, 20.0, 30.0);
            std::fs::write(&path, nurbix_step::write_step(&[part], "block")).unwrap();
            let nbx = dir.join("block.nbx");
            convert(&args(&[path.to_str().unwrap(), nbx.to_str().unwrap()])).unwrap();
            nbx
        };
        let part = crate::partfile::read(&step(10.0), None, &[]).unwrap();
        let (mut m, mut bound, mut id, mut rev) = (Model::default(), Vec::new(), 1, 1);
        let def = crate::partfile::put(&mut m, &mut bound, &mut id, &mut rev, part, None);
        for x in [0.0, 100.0] {
            let at = nurbix_brep::Xform::translation(nurbix_nurbs::Vec3::new(x, 0.0, 0.0));
            crate::assembly::insert(&mut m, &mut bound, &mut id, def, at).unwrap();
        }
        let all = dir.join("all.nbx");
        std::fs::write(
            &all,
            crate::partfile::text_at(&m, &Default::default(), &all),
        )
        .unwrap();
        step(15.0);
        let text = info(&args(&[all.to_str().unwrap()])).unwrap();
        assert!(text.contains("115 × 20 × 30 mm"), "{text}");
        std::fs::remove_dir_all(&dir).ok();
    }

    /// A channel read back from a STEP file is laid flat as it was made; the table given is
    /// what its bends take.
    #[test]
    fn a_bent_sheet_is_laid_flat_into_a_dxf() {
        use nurbix_brep::sheet::SheetMetal;
        let dir = scratch("flat");
        let sheet = SheetMetal::default();
        let project = dir.join("channel.nbx");
        let body = crate::holding::body(1, crate::model::Geometry::SheetMetal(sheet.clone()));
        std::fs::write(&project, crate::doc::save_string(&[body])).unwrap();
        let path = |n: &str| dir.join(n).to_string_lossy().into_owned();
        convert(&args(&[&path("channel.nbx"), &path("channel.step")])).unwrap();
        let said = flat(&args(&[&path("channel.step"), &path("out.dxf")])).unwrap();
        assert!(
            said.contains("1.50 thick, 108.36 x 100.00 laid flat"),
            "{said}"
        );
        assert_eq!(said.matches("bend up 90.0 degrees").count(), 2, "{said}");
        let dxf = std::fs::read_to_string(dir.join("out.dxf")).unwrap();
        assert_eq!(dxf.matches("OUTLINE").count(), 4);
        std::fs::write(
            dir.join("t.csv"),
            "thickness;radius;angle;deduction\n1,5;2;90;3\n",
        )
        .unwrap();
        let (table, out) = (path("t.csv"), path("out.dxf"));
        let said = flat(&args(&[&path("channel.step"), &out, "--table", &table])).unwrap();
        // two corners of 3.5 a side less the deduction of 3 each: takes 4
        assert_eq!(said.matches("takes 4.000").count(), 2, "{said}");
        assert!(flat(&args(&[&out])).unwrap_err().starts_with("usage"));
    }

    #[test]
    fn info_tells_the_format_bodies_faces_size_and_volume() {
        let dir = scratch("info");
        let step = block_step(&dir);
        let text = info(&args(&[step.to_str().unwrap()])).unwrap();
        for want in [
            "STEP (",
            "1 (1 B-Rep, 0 mesh)",
            "1 with 6 faces",
            "10 × 20 × 30 mm",
            "6000 mm³",
            "1 of 1 bodies",
        ] {
            assert!(text.contains(want), "{want:?} missing from\n{text}");
        }
        std::fs::remove_dir_all(&dir).ok();
    }

    #[test]
    fn bad_requests_are_refused_with_a_reason() {
        let e = convert(&args(&["in.step", "out.xyz"])).unwrap_err();
        assert!(e.contains("cannot write '.xyz'"), "{e}");
        let e = convert(&args(&["/no/such/file.step", "out.stl"])).unwrap_err();
        assert!(e.contains("no such file"), "{e}");
        assert!(info(&args(&[])).unwrap_err().starts_with("usage"));
    }

    #[test]
    fn lengths_print_without_trailing_zeros() {
        assert_eq!(num(30.0), "30");
        assert_eq!(num(25.4), "25.4");
        assert_eq!(num(0.12345), "0.123");
        assert_eq!(num(-0.0001), "0");
    }
}
