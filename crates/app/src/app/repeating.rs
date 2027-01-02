//! Recording what is done and doing it again (see [`crate::macros`]), and many files at once
//! (see [`crate::batch`]).

use super::work::Finish;
use super::NurbixApp;
use crate::batch::{Lot, FORMATS};
use crate::i18n::{tf, tr, tr_said, tr_step};
use crate::macros::{self, Act, Macro, Recorder, Said, Spot};
use crate::ui::{self, icons, icons::Icon};
use eframe::egui;
use std::path::{Path, PathBuf};
use std::sync::atomic::Ordering;
use std::time::{Duration, Instant};

#[derive(Default)]
pub(super) struct MacroState {
    pub open: bool,
    rec: Option<Recorder>,
    all: Vec<(PathBuf, Macro)>,
    bad: Vec<String>,
    /// When the folder was last looked through.
    looked: Option<Instant>,
    chosen: Option<PathBuf>,
    /// The step whose values are shown.
    unfolded: Option<usize>,
    last: Option<PathBuf>,
    /// Why the last one played came to nothing.
    failed: Option<String>,
    sure: bool,
    pub files: FilesState,
}

/// What many files may be of.
const OPENED: &[&str] = &[
    "nbx", "step", "stp", "igs", "iges", "sat", "x_t", "xmt_txt", "x_b", "xmt_bin", "jt", "stl",
    "obj", "3mf", "FCStd", "fcstd", "brep", "brp", "3dm", "e57", "ply", "pcd", "ptx", "xyz",
];

/// The window of many files at once.
#[derive(Default)]
pub(super) struct FilesState {
    pub open: bool,
    files: Vec<PathBuf>,
    play: Option<PathBuf>,
    format: usize,
    into: Option<PathBuf>,
    /// What became of each.
    done: Vec<(PathBuf, Result<String, String>)>,
}

enum Ask {
    Record,
    Choose(PathBuf),
    Play(PathBuf),
    Files(PathBuf),
    Drop(usize),
    Delete,
    Keep,
    Import,
    Folder,
}

/// A step's words in the interface's language.
fn words(said: &[Said]) -> String {
    const MOST: usize = 3;
    let one = |s: &Said| {
        let what = match s.what.split_once(" = ") {
            Some((field, v)) => format!("{} = {v}", tr(field)),
            None => tr_step(&s.what),
        };
        match &s.with {
            Some(w) if !w.is_empty() => format!("{what} · {w}"),
            _ => what,
        }
    };
    let mut out: Vec<String> = said.iter().take(MOST).map(one).collect();
    if said.len() > MOST {
        out.push("…".into());
    }
    out.join(", ")
}

impl MacroState {
    /// The macros in their folder, looked through again every few seconds.
    fn look(&mut self) {
        let fresh = |t: Instant| t.elapsed() < Duration::from_secs(3);
        if self.looked.is_some_and(fresh) {
            return;
        }
        self.look_now();
    }

    fn look_now(&mut self) {
        self.looked = Some(Instant::now());
        let found = macros::folder().map(|d| macros::all_in(&d));
        (self.all, self.bad) = found.unwrap_or_default();
        if !self
            .all
            .iter()
            .any(|(p, _)| Some(p) == self.chosen.as_ref())
        {
            self.chosen = None;
        }
    }

    fn named(&self, path: &Path) -> Option<&Macro> {
        self.all.iter().find(|(p, _)| p == path).map(|(_, m)| m)
    }

    /// A step is done: the bodies are `now`, before the next.
    pub fn closed(&mut self, now: &crate::assembly::Model) {
        if let Some(r) = &mut self.rec {
            r.close(now);
        }
    }

    pub fn undone(&mut self, now: &crate::assembly::Model) {
        if let Some(r) = &mut self.rec {
            r.undone(now);
        }
    }

    /// Another project is in this window.
    pub fn restarted(&mut self, now: &crate::assembly::Model) {
        if let Some(r) = &mut self.rec {
            *r = Recorder::new(now);
        }
    }

    pub fn recording(&self) -> bool {
        self.rec.is_some()
    }

    pub fn has_last(&self) -> bool {
        self.last.is_some()
    }

    /// For the demo, whose macro is in no file.
    pub fn demo_macro(&mut self, m: Macro, files: Vec<PathBuf>) {
        let path = PathBuf::from("demo.nbmacro");
        self.all = vec![(path.clone(), m)];
        self.looked = Some(Instant::now() + Duration::from_secs(3600));
        (self.chosen, self.unfolded) = (Some(path.clone()), Some(0));
        self.open = files.is_empty();
        if !files.is_empty() {
            self.files = FilesState {
                open: true,
                files,
                play: Some(path),
                into: Some(PathBuf::from("out")),
                ..Default::default()
            };
        }
    }

    pub fn demo_record(&mut self, now: &crate::assembly::Model) {
        self.rec = Some(Recorder::new(now));
    }

    pub fn demo_stop(&mut self, now: &crate::assembly::Model, name: String) -> Macro {
        let rec = self.rec.take();
        rec.map(|r| r.finish(now, name)).unwrap_or_default()
    }

    /// The macros whose names have `words` in them.
    pub fn like(&mut self, words: &str) -> Vec<(PathBuf, String)> {
        let words = words.trim().to_lowercase();
        if words.is_empty() {
            return Vec::new();
        }
        self.look();
        let hit = |m: &Macro| m.name.to_lowercase().contains(&words);
        let all = self.all.iter().filter(|(_, m)| hit(m));
        all.map(|(p, m)| (p.clone(), m.name.clone())).collect()
    }
}

impl NurbixApp {
    /// Begins recording, or ends it and keeps what was recorded.
    pub(super) fn record_or_stop(&mut self) {
        let Some(rec) = self.macros.rec.take() else {
            self.macros.rec = Some(Recorder::new(&self.bodies));
            self.status = tr("Recording: what you do now becomes a macro").into();
            return;
        };
        self.macros.look_now();
        let taken = |n: &str| self.macros.all.iter().any(|(_, m)| m.name == n);
        let name = (1..)
            .map(|k| tf!("Macro {}", k))
            .find(|n| !taken(n))
            .unwrap_or_default();
        let m = rec.finish(&self.bodies, name);
        if m.steps.iter().all(|s| s.acts.is_empty()) {
            self.status = tr("Nothing was done that a macro can hold").into();
            return;
        }
        let Some(dir) = macros::folder() else { return };
        match macros::write(&m, &dir, None) {
            Ok(path) => {
                self.status = tf!("{} recorded: {} steps", m.name, m.steps.len());
                self.macros.look_now();
                self.macros.chosen = Some(path);
                self.macros.unfolded = None;
                self.macros.open = true;
            }
            Err(e) => self.status = tf!("The macro was not saved: {}", tr_said(&e)),
        }
    }

    /// The strip under the ribbon while something is recorded.
    pub(super) fn macro_strip(&mut self, ui: &mut egui::Ui) {
        let Some(rec) = &self.macros.rec else { return };
        let n = rec.count(&self.bodies);
        let pal = ui::palette(ui.ctx());
        let red = egui::Color32::from_rgb(214, 54, 54);
        let frame = egui::Frame::new()
            .fill(pal.base.lerp_to_gamma(red, 0.16))
            .inner_margin(egui::Margin::symmetric(10, 5));
        let (mut stop, mut drop) = (false, false);
        egui::Panel::top("macro").frame(frame).show(ui, |ui| {
            ui.horizontal_wrapped(|ui| {
                let (dot, _) = ui.allocate_exact_size(egui::vec2(12.0, 18.0), egui::Sense::hover());
                ui.painter().circle_filled(dot.center(), 5.0, red);
                ui.label(tf!("Recording a macro: {} steps", n));
                stop = ui.button(tr("Stop and keep it")).clicked();
                drop = ui.button(tr("Drop the recording")).clicked();
            });
        });
        if stop {
            self.record_or_stop();
        } else if drop {
            self.macros.rec = None;
            self.status = tr("The recording was discarded").into();
        }
    }

    pub(super) fn play_last(&mut self) {
        if let Some(p) = self.macros.last.clone() {
            self.play_macro(&p);
        }
    }

    /// Plays the macro in `path` on the bodies picked.
    pub(super) fn play_macro(&mut self, path: &Path) {
        self.macros.look();
        let Some(m) = self.macros.named(path).cloned() else {
            self.status = tr("The macro is not there any more").into();
            return;
        };
        let need = m.picks().len();
        let mut picks = match need {
            0 => Vec::new(),
            _ => self.picked_bodies(),
        };
        // (the only body there is needs no picking)
        let shown = crate::batch::each(&self.bodies);
        if need == 1 && picks.is_empty() && shown.len() == 1 {
            picks = shown;
        }
        if (need == 1 && picks.is_empty()) || (need > 1 && picks.len() != need) {
            self.macros.chosen = Some(path.to_path_buf());
            self.macros.open = true;
            self.status = match need {
                1 => tr(
                    "The macro is played on one body, or on several one after the other: pick them",
                )
                .into(),
                n => tf!(
                    "The macro is played on {} bodies: pick them in their order",
                    n
                ),
            };
            return;
        }
        let edges = (self.picked_edges())
            .filter(|(id, _)| picks.first() == Some(id))
            .and_then(|(id, edges)| {
                let part = self.cache.get(id)?.part.clone()?;
                let all = edges.iter().map(|e| nurbix_brep::EdgeRef::of(&part, *e));
                Some(all.collect::<Vec<_>>())
            })
            .unwrap_or_default();
        self.macros.last = Some(path.to_path_buf());
        self.macros.failed = None;
        let (bodies, cache) = self.model_copy();
        let settings = self.settings.clone();
        let next_id = self.next_id.max(self.next_rev) + 1;
        let label = tf!("Macro {}…", m.name);
        let reads = picks.clone();
        let (before, params) = (self.bodies.clone(), self.settings.clone());
        self.run_task_told(label, &reads, move |p| {
            let mut s = crate::mcp::Session {
                bodies,
                cache,
                settings,
                next_id,
                ..Default::default()
            };
            let told = |k: usize, n: usize| {
                p.total.store(n, Ordering::Relaxed);
                p.done.store(k, Ordering::Relaxed);
            };
            let done = crate::batch::play_on(&m, &mut s, &picks, &edges, told);
            let finish: Finish = Box::new(move |app| match done {
                Ok(made) => {
                    // (what was changed meanwhile, if anything, is not lost: nothing is done)
                    if app.bodies.len() != before.len() || app.edits_since(&before) {
                        app.status =
                            tr("The bodies were changed meanwhile: play the macro again").into();
                        return;
                    }
                    app.next_id = s.next_id + 1;
                    app.next_rev = s.next_id + 1;
                    app.bodies = s.bodies;
                    app.cache = s.cache;
                    app.settings = s.settings;
                    app.push_undo_with(before, params);
                    app.evaluate_parameters();
                    app.pick_bodies(&made);
                    app.status = tf!("Macro {}: {} bodies made or changed", m.name, made.len());
                }
                Err(e) => {
                    let e = tr_said(&e);
                    app.status = tf!("Macro {}: {}", m.name, e);
                    app.macros.failed = Some(e);
                }
            });
            finish
        });
    }

    /// Whether a body is another than it was in `before`.
    fn edits_since(&self, before: &crate::assembly::Model) -> bool {
        let same = |(a, b): (&crate::model::Body, &crate::model::Body)| {
            (a.id, a.rev, a.pos, a.rot) == (b.id, b.rev, b.pos, b.rot)
        };
        !self.bodies.iter().zip(before.iter()).all(same)
    }

    /// Plugins ▸ Macros…
    pub(super) fn macros_ui(&mut self, ctx: &egui::Context) {
        self.files_ui(ctx);
        if !self.macros.open {
            return;
        }
        self.macros.look();
        let picked: Vec<String> = (self.picked_bodies().iter())
            .filter_map(|id| self.bodies.iter().find(|b| b.id == *id))
            .map(|b| b.name.clone())
            .collect();
        let busy = self.work.busy();
        let (mut open, mut ask) = (true, None);
        let s = &mut self.macros;
        ui::task_window(tr("Macros"))
            .open(&mut open)
            .show(ctx, |ui| {
                ui.horizontal_wrapped(|ui| {
                    let text = match s.rec {
                        Some(_) => tr("Stop and keep it"),
                        None => tr("Record"),
                    };
                    if ui.button(text).clicked() {
                        ask = Some(Ask::Record);
                    }
                    if ui.button(tr("Import…")).clicked() {
                        ask = Some(Ask::Import);
                    }
                    if ui.button(tr("Folder")).on_hover_text(tr("Each macro is a file there: copy it to give it to somebody")).clicked() {
                        ask = Some(Ask::Folder);
                    }
                });
                if s.all.is_empty() {
                    ui.label(tr("A macro does again what you did: press Record, work on a body as usual, and stop. Then pick other bodies and play it, or play it in many files at once."));
                }
                for (p, m) in &s.all {
                    let on = s.chosen.as_ref() == Some(p);
                    let r = ui.selectable_label(on, &m.name);
                    let r = r.on_hover_text(about(m));
                    if r.double_clicked() && !busy {
                        ask = Some(Ask::Play(p.clone()));
                    } else if r.clicked() {
                        ask = Some(Ask::Choose(p.clone()));
                    }
                }
                for b in &s.bad {
                    ui.colored_label(ui::palette(ui.ctx()).warn, tr_said(b));
                }
                let chosen = s.chosen.clone();
                let Some((path, m)) = s.all.iter_mut().find(|(p, _)| Some(p) == chosen.as_ref()) else {
                    return;
                };
                ui.separator();
                let name = egui::TextEdit::singleline(&mut m.name).desired_width(f32::INFINITY);
                if ui.add(name).lost_focus() {
                    ask = Some(Ask::Keep);
                }
                played_on(ui, m, &picked);
                if asked_ui(ui, m) {
                    ask = Some(Ask::Keep);
                }
                ui.horizontal_wrapped(|ui| {
                    if ui.add_enabled(!busy, egui::Button::new(tr("Play"))).clicked() {
                        ask = Some(Ask::Play(path.clone()));
                    }
                    if ui.button(tr("In many files…")).clicked() {
                        ask = Some(Ask::Files(path.clone()));
                    }
                });
                if let Some(e) = &s.failed {
                    ui.colored_label(ui::palette(ui.ctx()).warn, e);
                }
                if ui::section(ui, tr("Steps")) {
                    match steps_ui(ui, m, &mut s.unfolded) {
                        Some(Change::Drop(k)) => ask = Some(Ask::Drop(k)),
                        Some(Change::Keep) => ask = Some(Ask::Keep),
                        None => {}
                    }
                    ui.add_space(4.0);
                    ui.horizontal_wrapped(|ui| {
                        if s.sure {
                            ui.label(tr("Delete the macro for good?"));
                            if ui.button(tr("Delete")).clicked() {
                                ask = Some(Ask::Delete);
                            }
                            if ui.button(tr("Cancel")).clicked() {
                                s.sure = false;
                            }
                        } else if ui.button(tr("Delete the macro")).clicked() {
                            s.sure = true;
                        }
                    });
                }
            });
        if !open {
            self.macros.open = false;
        }
        if let Some(a) = ask {
            self.macro_asked(a);
        }
    }

    fn macro_asked(&mut self, a: Ask) {
        let s = &mut self.macros;
        match a {
            Ask::Record => self.record_or_stop(),
            Ask::Choose(p) => {
                s.chosen = (s.chosen.as_ref() != Some(&p)).then_some(p);
                (s.unfolded, s.failed, s.sure) = (None, None, false);
            }
            Ask::Play(p) => {
                s.chosen = Some(p.clone());
                self.when_built(move |app| app.play_macro(&p));
            }
            Ask::Files(p) => {
                s.files.play = Some(p);
                s.files.open = true;
                s.files.done.clear();
            }
            Ask::Drop(k) => {
                let chosen = s.chosen.clone();
                if let Some((_, m)) = s.all.iter_mut().find(|(p, _)| Some(p) == chosen.as_ref()) {
                    m.drop_step(k);
                }
                s.unfolded = None;
                self.keep_macro();
            }
            Ask::Keep => self.keep_macro(),
            Ask::Delete => {
                if let Some(p) = s.chosen.take() {
                    if let Err(e) = std::fs::remove_file(&p) {
                        self.status = e.to_string();
                    }
                }
                s.sure = false;
                s.look_now();
            }
            Ask::Import => {
                let files = rfd::FileDialog::new()
                    .add_filter(tr("Macros"), &[macros::EXTENSION])
                    .pick_files();
                self.import_macros(&files.unwrap_or_default());
            }
            Ask::Folder => {
                if let Some(d) = macros::folder() {
                    let _ = std::fs::create_dir_all(&d);
                    crate::links::open_folder(&d);
                }
            }
        }
    }

    /// Macros given by somebody, taken among one's own.
    pub(super) fn import_macros(&mut self, files: &[PathBuf]) {
        let Some(dir) = macros::folder() else { return };
        for f in files {
            let kept = macros::read(f).and_then(|m| macros::write(&m, &dir, None));
            match kept {
                Ok(p) => {
                    self.macros.chosen = Some(p);
                    self.macros.open = true;
                }
                Err(e) => self.status = format!("{}: {}", f.display(), tr_said(&e)),
            }
        }
        self.macros.look_now();
    }

    /// What was changed of the chosen macro goes into its file.
    fn keep_macro(&mut self) {
        let s = &mut self.macros;
        let chosen = s.chosen.clone();
        let Some((path, m)) = s.all.iter_mut().find(|(p, _)| Some(p) == chosen.as_ref()) else {
            return;
        };
        m.join_asks();
        if m.name.trim().is_empty() {
            let stem = path.file_stem().map(|s| s.to_string_lossy().into_owned());
            m.name = stem.unwrap_or_default();
        }
        let dir = path.parent().map(Path::to_path_buf).unwrap_or_default();
        if let Err(e) = macros::write(m, &dir, Some(path)) {
            self.status = tf!("The macro was not saved: {}", tr_said(&e));
        }
        s.looked = Some(Instant::now());
    }

    /// File ▸ Many files at once…
    fn files_ui(&mut self, ctx: &egui::Context) {
        if !self.macros.files.open {
            return;
        }
        self.macros.look();
        let busy = self.work.busy();
        let MacroState { all, files: s, .. } = &mut *self.macros;
        let (mut open, mut start) = (true, false);
        ui::task_window(tr("Many files at once"))
            .open(&mut open)
            .show(ctx, |ui| {
                ui.horizontal_wrapped(|ui| {
                    if ui.button(tr("Add files…")).clicked() {
                        let more = rfd::FileDialog::new()
                            .add_filter(tr("CAD and mesh files"), OPENED)
                            .pick_files();
                        for f in more.unwrap_or_default() {
                            if !s.files.contains(&f) {
                                s.files.push(f);
                            }
                        }
                        s.done.clear();
                    }
                    if !s.files.is_empty() && ui.button(tr("Clear the list")).clicked() {
                        s.files.clear();
                        s.done.clear();
                    }
                });
                let mut drop = None;
                for (k, f) in s.files.iter().enumerate() {
                    file_row(ui, f, &s.done, &mut || drop = Some(k));
                }
                if let Some(k) = drop {
                    s.files.remove(k);
                }
                if s.files.is_empty() {
                    ui.weak(tr("No files yet: add them, or drop them on this window"));
                }
                ui::rows(ui, "many-files", |ui| {
                    ui::named(ui, tr("Macro"));
                    let now = all.iter().find(|(p, _)| Some(p) == s.play.as_ref());
                    let text = now.map_or(tr("None"), |(_, m)| m.name.as_str());
                    ui::list(ui, "many-macro", 220.0)
                        .selected_text(text)
                        .show_ui(ui, |ui| {
                            ui.selectable_value(&mut s.play, None, tr("None"));
                            for (p, m) in all.iter() {
                                ui.selectable_value(&mut s.play, Some(p.clone()), &m.name);
                            }
                        });
                    ui.end_row();
                    ui::named(ui, tr("Write as"));
                    ui::list(ui, "many-as", 220.0)
                        .selected_text(tr(FORMATS[s.format].0))
                        .show_ui(ui, |ui| {
                            for (k, (n, _)) in FORMATS.iter().enumerate() {
                                ui.selectable_value(&mut s.format, k, tr(n));
                            }
                        });
                    ui.end_row();
                    ui::named(ui, tr("Into the folder"));
                    let text = match &s.into {
                        Some(d) => d.file_name().map_or_else(
                            || d.display().to_string(),
                            |n| n.to_string_lossy().into_owned(),
                        ),
                        None => tr("Choose…").to_string(),
                    };
                    let r = ui.button(text);
                    let r = match &s.into {
                        Some(d) => r.on_hover_text(d.display().to_string()),
                        None => r,
                    };
                    if r.clicked() {
                        s.into = rfd::FileDialog::new().pick_folder().or(s.into.take());
                    }
                    ui.end_row();
                });
                if let Some(into) = &s.into {
                    let to = crate::batch::outputs(&s.files, into, FORMATS[s.format].1);
                    let there = to.iter().filter(|p| p.exists()).count();
                    if there > 0 && s.done.is_empty() {
                        ui.weak(tf!(
                            "{} files of these names are there: they are written over",
                            there
                        ));
                    }
                }
                let ready = !busy && !s.files.is_empty() && s.into.is_some();
                let go = ui.add_enabled(ready, egui::Button::new(tr("Begin")));
                if s.into.is_none() {
                    go.clone()
                        .on_disabled_hover_text(tr("Choose the folder first"));
                }
                start = go.clicked();
                if !s.done.is_empty() {
                    let bad = s.done.iter().filter(|d| d.1.is_err()).count();
                    ui.label(tf!("{} files written, {} failed", s.done.len() - bad, bad));
                }
            });
        if !open {
            self.macros.files.open = false;
        }
        if start {
            self.start_files();
        }
    }

    fn start_files(&mut self) {
        let s = &mut self.macros;
        let Some(into) = s.files.into.clone() else {
            return;
        };
        let play = s.files.play.clone();
        let play = play.and_then(|p| s.named(&p)).cloned();
        let files = s.files.files.clone();
        s.files.done.clear();
        let ext = FORMATS[s.files.format].1;
        let to = crate::batch::outputs(&files, &into, ext);
        let lot = Lot { play, into };
        self.run_task_told(tr("Many files at once").into(), &[], move |p| {
            p.total.store(files.len(), Ordering::Relaxed);
            let mut done = Vec::new();
            for (k, (f, to)) in files.iter().zip(&to).enumerate() {
                nurbix_nurbs::work::checkpoint();
                p.done.store(k, Ordering::Relaxed);
                done.push((f.clone(), crate::batch::one(&lot, f, to)));
            }
            let finish: Finish = Box::new(move |app| {
                let bad = done.iter().filter(|d| d.1.is_err()).count();
                app.status = tf!("{} files written, {} failed", done.len() - bad, bad);
                app.macros.files.done = done;
            });
            finish
        });
    }

    /// Files dropped on the window while that of many files is open go into its list.
    pub(super) fn take_dropped(&mut self, path: &Path) -> bool {
        if path.extension().is_some_and(|e| e == macros::EXTENSION) {
            self.import_macros(&[path.to_path_buf()]);
            return true;
        }
        let s = &mut self.macros.files;
        if !s.open {
            return false;
        }
        if !s.files.iter().any(|f| f == path) {
            s.files.push(path.to_path_buf());
            s.done.clear();
        }
        true
    }

    /// The macros in the Plugins menu, to play.
    pub(super) fn macros_menu(&mut self, ui: &mut egui::Ui) {
        self.macros.look();
        let all: Vec<(PathBuf, String, String)> = (self.macros.all.iter())
            .map(|(p, m)| (p.clone(), m.name.clone(), about(m)))
            .collect();
        if all.is_empty() {
            return;
        }
        let busy = self.work.busy();
        ui.menu_button(super::menus::sub("Play a macro"), |ui| {
            for (p, name, about) in all {
                let r = ui.add_enabled(!busy, egui::Button::new(name));
                if r.on_hover_text(about).clicked() {
                    ui.close();
                    self.when_built(move |app| app.play_macro(&p));
                }
            }
        });
    }
}

fn about(m: &Macro) -> String {
    let mut out = tf!("{} steps", m.steps.len());
    let picks = m.picks().len();
    if picks > 0 {
        out = format!("{out} · {}", tf!("played on {} bodies", picks));
    }
    if !m.asks.is_empty() {
        out = format!("{out} · {}", tf!("asks for {} values", m.asks.len()));
    }
    out
}

/// The bodies it is played on: as recorded, and those picked now.
fn played_on(ui: &mut egui::Ui, m: &Macro, picked: &[String]) {
    let picks = m.picks();
    match picks.len() {
        0 => {
            ui.weak(tr("Makes its bodies by itself: nothing has to be picked"));
        }
        1 => {
            let now = match picked {
                [] => tr("pick a body").to_string(),
                [one] => one.clone(),
                many => tf!("{} bodies, one after the other", many.len()),
            };
            ui.label(tf!("Played on: {}", now))
                .on_hover_text(tf!("Recorded on {}", picks[0].name));
        }
        _ => {
            ui.label(tr("Played on the bodies picked, in their order:"));
            for (k, p) in picks.iter().enumerate() {
                let now = picked.get(k).map_or(tr("pick a body"), |n| n.as_str());
                ui.label(format!("{}. {} → {now}", k + 1, p.name));
            }
        }
    }
}

/// The values asked for; whether one was changed.
fn asked_ui(ui: &mut egui::Ui, m: &mut Macro) -> bool {
    let mut keep = false;
    if m.asks.is_empty() {
        return false;
    }
    ui::rows(ui, "macro-values", |ui| {
        for a in &mut m.asks {
            let name = egui::TextEdit::singleline(&mut a.name).desired_width(130.0);
            keep |= ui.add(name).lost_focus();
            let r = ui.add(
                egui::DragValue::new(&mut a.value)
                    .speed(0.1)
                    .max_decimals(4),
            );
            keep |= r.lost_focus() || r.drag_stopped();
            ui.end_row();
        }
    });
    keep
}

enum Change {
    Drop(usize),
    Keep,
}

/// What the macro does, step by step; a step's values under it once it is clicked.
fn steps_ui(ui: &mut egui::Ui, m: &mut Macro, unfolded: &mut Option<usize>) -> Option<Change> {
    let pal = ui::palette(ui.ctx());
    let mut out = None;
    for k in 0..m.steps.len() {
        let said = words(&m.told(k));
        let said = match said.is_empty() {
            true => tr("Something a macro cannot hold").to_string(),
            false => said,
        };
        let needed = m.needed_by(k);
        ui.horizontal(|ui| {
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                let r = icons::button(ui, Icon::Trash, None, 16.0, false, needed.is_none());
                let r = r.on_hover_text(tr("Take the step out"));
                let why = needed.map(|j| tf!("Step {} needs what this one makes", j + 1));
                let r = match why {
                    Some(w) => r.on_disabled_hover_text(w),
                    None => r,
                };
                if r.clicked() {
                    out = Some(Change::Drop(k));
                }
                ui.with_layout(egui::Layout::top_down_justified(egui::Align::LEFT), |ui| {
                    let on = *unfolded == Some(k);
                    let text = format!("{}. {said}", k + 1);
                    let b = egui::Button::selectable(on, text).truncate();
                    if ui.add(b).clicked() {
                        *unfolded = (!on).then_some(k);
                    }
                });
            });
        });
        let step = &m.steps[k];
        if step.lost {
            ui.colored_label(
                pal.warn,
                tr("Something done here cannot be in a macro: it is left out"),
            );
        }
        if step.acts.iter().any(Act::is_fixed) {
            ui.weak(tr("Brings a solid as it was when it was recorded"));
        }
        if *unfolded == Some(k) {
            ui.indent(("macro-step", k), |ui| {
                if step_ui(ui, m, k) {
                    out = Some(Change::Keep);
                }
            });
        }
    }
    out
}

/// The values of step `k`, each to be asked for or not; whether that was changed.
fn step_ui(ui: &mut egui::Ui, m: &mut Macro, k: usize) -> bool {
    let mut keep = false;
    for act in &mut m.steps[k].acts {
        if !act.can_be_picked() {
            continue;
        }
        if let Act::Shape { picked, .. } = act {
            let r = ui.checkbox(picked, tr("On the edges picked when it is played"));
            keep |= r.changed();
        }
    }
    let mut spots = Vec::new();
    for (j, act) in m.steps[k].acts.iter().enumerate() {
        for (at, field, value) in act.values() {
            let s = Spot {
                step: k,
                act: j,
                at,
                field,
            };
            spots.push((s, value));
        }
    }
    if spots.is_empty() {
        if !keep {
            ui.weak(tr("No values in it"));
        }
        return keep;
    }
    ui.weak(tr("Ask for these values when it is played:"));
    for (s, value) in spots {
        let mut on = m.asked(&s).is_some();
        let text = format!("{} = {}", tr(&s.field), crate::regions::short(value));
        if ui.checkbox(&mut on, text).changed() {
            m.ask(s, on);
            keep = true;
        }
    }
    keep
}

/// A file of the list, and what became of it.
fn file_row(
    ui: &mut egui::Ui,
    f: &Path,
    done: &[(PathBuf, Result<String, String>)],
    drop: &mut dyn FnMut(),
) {
    let pal = ui::palette(ui.ctx());
    let name = f.file_name().unwrap_or_default().to_string_lossy();
    let what = done.iter().find(|d| d.0 == f).map(|d| &d.1);
    ui.horizontal(|ui| {
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            let r = icons::button(ui, Icon::Trash, None, 16.0, false, true);
            if r.on_hover_text(tr("Take it off the list")).clicked() {
                drop();
            }
            ui.with_layout(egui::Layout::left_to_right(egui::Align::Center), |ui| {
                let text = match what {
                    Some(Ok(_)) => format!("✔ {name}"),
                    Some(Err(_)) => format!("✘ {name}"),
                    None => name.into_owned(),
                };
                ui.add(egui::Label::new(text).truncate())
                    .on_hover_text(f.display().to_string());
            });
        });
    });
    if let Some(Err(e)) = what {
        ui.colored_label(pal.warn, tr_said(e));
    }
}

#[cfg(test)]
pub(super) mod tests {
    use super::*;
    use crate::assembly::Model;
    use crate::model::refresh_cache;

    /// What the demo `name` did, step by step, done again from what it began with; what came
    /// out otherwise.
    fn again(name: &str) -> Result<String, String> {
        let mut app = NurbixApp::empty(&egui::Context::default(), String::new(), 0);
        app.work.inline = true;
        app.set_scene(None, Some(name));
        app.evaluate_parameters();
        let models: Vec<Model> = (app.undo.iter())
            .map(|(m, _)| m.clone())
            .chain([app.bodies.clone()])
            .collect();
        // (a demo that undoes nothing made its bodies at once: these from nothing)
        let first = match models.len() {
            1 => Model::default(),
            _ => models[0].clone(),
        };
        let mut r = Recorder::new(&first);
        models.iter().for_each(|m| r.close(m));
        let last = models.last().cloned().unwrap_or_default();
        let m = r.finish(&last, name.into());
        if last.assembly.comps.len() != first.assembly.comps.len() {
            return Ok("components".into());
        }
        let lost = m.steps.iter().filter(|s| s.lost).count();
        let m = Macro::from_text(&m.to_text()).map_err(|e| format!("file: {e}"))?;
        let next = first.iter().chain(last.iter()).map(|b| b.id.max(b.rev));
        let mut s = crate::mcp::Session {
            next_id: next.max().unwrap_or(0) + 1,
            bodies: first.clone(),
            settings: app.settings.clone(),
            ..Default::default()
        };
        refresh_cache(&s.bodies, &mut s.cache);
        let picks: Vec<u64> = m.picks().iter().map(|p| p.id).collect();
        let with = macros::With {
            picks: &picks,
            ..Default::default()
        };
        let broken = |c: &crate::model::BuiltCache, m: &Model| {
            let bad = |b: &&crate::model::Body| c.get(b.id).is_some_and(|c| c.error.is_some());
            m.iter().filter(bad).count()
        };
        // (as it stands once its mates are seen to)
        let mut end = crate::mcp::Session {
            next_id: s.next_id,
            bodies: last.clone(),
            settings: app.settings.clone(),
            ..Default::default()
        };
        end.refresh();
        let (last, cache) = (end.bodies, end.cache);
        if broken(&cache, &last) > 0 {
            return Ok("broken by itself".into());
        }
        let peeled = peeled(&last, &app.settings, &cache)?;
        macros::play(&m, &mut s, &with)?;
        let (a, b) = (&last, &s.bodies);
        if a.len() != b.len() {
            return Err(format!("{} bodies instead of {}", b.len(), a.len()));
        }
        let of = |c: &crate::model::BuiltCache, m: &Model| {
            let mut all: Vec<(f64, [f64; 3], String, bool)> = (m.iter())
                .map(|b| {
                    let c = c.get(b.id).unwrap();
                    let at = b.world_xform().point(c.centroid.unwrap_or_default());
                    (c.volume, [at.x, at.y, at.z], b.name.clone(), b.visible)
                })
                .collect();
            all.sort_by(|a, b| {
                (a.0, a.1[0], a.1[1])
                    .partial_cmp(&(b.0, b.1[0], b.1[1]))
                    .unwrap()
            });
            all
        };
        let (a, b) = (of(&cache, a), of(&s.cache, b));
        for (x, y) in a.iter().zip(&b) {
            let far = (0..3).map(|k| (x.1[k] - y.1[k]).abs()).fold(0.0, f64::max);
            let size = x.1.iter().map(|v| v.abs()).fold(1.0, f64::max);
            if (x.0 - y.0).abs() > 1e-6 * (1.0 + x.0.abs()) || far > 1e-6 * size || x.3 != y.3 {
                return Err(format!("{x:?} became {y:?}"));
            }
        }
        Ok(format!(
            "{} steps, {lost} not whole, {peeled} peeled",
            m.steps.len()
        ))
    }

    /// The last feature of every body taken off, and put on again by a macro; of how many.
    fn peeled(
        end: &Model,
        settings: &crate::doc::Settings,
        cache: &crate::model::BuiltCache,
    ) -> Result<usize, String> {
        let mut n = 0;
        for (i, b) in end.iter().enumerate().take(40) {
            let Some(under) = crate::params::made_from(&b.geom) else {
                continue;
            };
            let next = end.iter().map(|b| b.id.max(b.rev)).max().unwrap_or(0) + 1;
            let mut was = Model::from(end.to_vec());
            (was[i].geom, was[i].rev, was[i].member) = (under.clone(), next, None);
            let mut r = Recorder::new(&was);
            let mut now = was.clone();
            (now[i].geom, now[i].rev) = (b.geom.clone(), next + 1);
            r.close(&now);
            let m = Macro::from_text(&r.finish(&now, String::new()).to_text())?;
            let picks: Vec<u64> = m.picks().iter().map(|p| p.id).collect();
            let baked = m.steps.iter().flat_map(|s| &s.acts).any(|a| match a {
                Act::Shape { geom, .. } => {
                    crate::params::line_len(geom) != 2
                        && !matches!(geom, crate::model::Geometry::Boolean { .. })
                }
                _ => false,
            });
            if baked {
                return Err(format!("'{}': not seen as one feature", b.name));
            }
            let mut s = crate::mcp::Session {
                next_id: next + 2,
                bodies: was,
                settings: settings.clone(),
                cache: cache.clone(),
                ..Default::default()
            };
            let with = macros::With {
                picks: &picks,
                ..Default::default()
            };
            macros::play(&m, &mut s, &with).map_err(|e| format!("'{}' peeled: {e}", b.name))?;
            let (x, y) = (cache.get(b.id).unwrap(), s.cache.get(b.id).unwrap());
            if (x.volume - y.volume).abs() > 1e-6 * (1.0 + x.volume.abs()) {
                let (x, y) = (x.volume, y.volume);
                return Err(format!("'{}' peeled: {x} became {y}", b.name));
            }
            n += 1;
        }
        Ok(n)
    }

    /// The names of all demos.
    pub(crate) fn demos() -> Vec<&'static str> {
        let text = include_str!("demos.rs");
        let begin = text.find("fn set_scene").unwrap();
        let mut all: Vec<&str> = (text[begin..].split('"').skip(1).step_by(2))
            .filter(|n| {
                n.len() > 2
                    && n.chars()
                        .all(|c| c.is_ascii_lowercase() || c.is_ascii_digit() || c == '-')
            })
            .filter(|n| !n.ends_with('-'))
            .collect();
        all.sort();
        all.dedup();
        all
    }

    #[test]
    fn what_some_demos_did_is_done_again() {
        for d in ["macro-played", "motion", "mirror", "frame"] {
            let said = again(d).unwrap_or_else(|e| panic!("{d}: {e}"));
            assert!(said.contains(" 0 not whole"), "{d}: {said}");
        }
    }

    #[test]
    #[ignore = "some minutes: all demos"]
    fn what_every_demo_did_is_done_again() {
        let only = std::env::var("DEMOS").ok();
        let (mut bad, mut n) = (Vec::new(), 0);
        for d in demos() {
            if only.as_ref().is_some_and(|o| !o.split(',').any(|x| x == d)) {
                continue;
            }
            let t = Instant::now();
            let r = std::panic::catch_unwind(|| again(d));
            let said = match r {
                Ok(Ok(s)) => s,
                Ok(Err(e)) => {
                    bad.push(d);
                    format!("WRONG {e}")
                }
                Err(_) => "PANIC".into(),
            };
            n += 1;
            eprintln!("DEMO {d}: {said} ({:.1} s)", t.elapsed().as_secs_f32());
        }
        eprintln!("DEMOS {n}, wrong {}", bad.len());
        assert!(bad.is_empty(), "{bad:?}");
    }
}
