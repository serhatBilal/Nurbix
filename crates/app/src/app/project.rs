//! The project's file: saving, opening, autosave and recovery, revisions.

use super::*;

impl NurbixApp {
    /// Writes the project to `path`. Whether that was done: where somebody else would lose
    /// something by it, it is asked first.
    pub(super) fn save_to(&mut self, path: PathBuf) -> bool {
        if !self.may_save(&path) {
            return false;
        }
        // (what was approved and is another model now is in work again)
        if self.dirty && !self.stepping {
            let (who, when) = (crate::hold::name(), crate::hold::now());
            crate::approval::changed(&mut self.settings, &who, when);
        }
        let text = crate::partfile::text_at(&self.bodies, &self.settings, &path);
        self.keep_theirs(&path);
        match crate::autosave::write_whole(&path, &text) {
            Ok(()) => {
                self.status = tf!("Saved {}", path.display());
                self.remember_file(&path);
                self.wrote_file(&path, &text);
                self.path = Some(path);
                self.dirty = false;
                self.work_saved();
                true
            }
            Err(e) => {
                self.status = tf!("Save failed: {}", e);
                false
            }
        }
    }

    pub(super) fn save(&mut self) {
        match self.path.clone() {
            Some(p) => {
                self.save_to(p);
            }
            None => self.save_as(),
        }
    }

    pub(super) fn save_as(&mut self) {
        if let Some(p) = rfd::FileDialog::new()
            .add_filter(tr("Nurbix project"), &["nbx"])
            .set_file_name("model.nbx")
            .save_file()
        {
            self.save_to(p);
        }
    }

    pub fn open_project_path(&mut self, path: &std::path::Path) {
        match std::fs::read_to_string(path) {
            Ok(text) => {
                if self.load_project_text(&text, Some(path)) {
                    self.watch_file(path, crate::hold::Base::Text(&text));
                    self.work_saved();
                    self.remember_file(path);
                    self.status = tf!("Opened {}", path.display());
                    self.look_at_part_files(true);
                }
            }
            Err(e) => self.status = tf!("Open failed: {}", e),
        }
    }

    /// The project of `text` in place of the model (its file `path`); false when it is not a
    /// project (the status says why).
    pub(super) fn load_project_text(&mut self, text: &str, path: Option<&std::path::Path>) -> bool {
        let rev = self.next_rev + 1;
        match crate::doc::load_project(text, rev) {
            Ok((mut bodies, settings)) => {
                if let Some(dir) = path.and_then(|p| p.parent()) {
                    crate::partfile::resolve(&mut bodies, dir);
                }
                self.settings = settings;
                self.jobs = Default::default();
                self.lathe = Default::default();
                self.erode = Default::default();
                self.moving = Default::default();
                self.fea = Default::default();
                self.chains = Default::default();
                self.studies_at_rest();
                self.param_values.clear();
                self.next_id = bodies.last_id() + 1;
                self.next_rev = rev + bodies.len() as u64 + 1;
                self.bodies = bodies;
                self.macros.restarted(&self.bodies);
                self.selected = None;
                self.undo.clear();
                self.redo.clear();
                self.upload_pending = true;
                self.fit_pending = true;
                *self.team = Default::default();
                self.path = path.map(|p| p.to_path_buf());
                self.dirty = false;
                self.apply_parameters();
                true
            }
            Err(e) => {
                self.status = tf!("Open failed: {}", e);
                false
            }
        }
    }

    /// `path` put first among the recent files (not by demos and screenshots, which have no
    /// autosave).
    pub(super) fn remember_file(&self, path: &std::path::Path) {
        if self.autosave.is_some() {
            crate::prefs::add_recent(&std::fs::canonicalize(path).unwrap_or_else(|_| path.into()));
        }
    }

    /// The model is as its file has it: the autosave has nothing to keep.
    pub(super) fn work_saved(&mut self) {
        self.autosaved = (self.edits, std::time::Instant::now());
        if let Some(s) = &self.autosave {
            s.clear();
        }
    }

    /// What the autosave writes: the project's text and what it belongs to.
    pub(super) fn autosave_content(&self) -> (String, crate::autosave::Meta) {
        let meta = crate::autosave::Meta {
            original: self.path.clone(),
            time: std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .map_or(0, |d| d.as_secs()),
            bodies: self.bodies.len(),
        };
        (crate::doc::save_project(&self.bodies, &self.settings), meta)
    }

    /// Writes the unsaved work in the background once it has waited the autosave interval.
    pub(super) fn autosave_tick(&mut self, ctx: &egui::Context) {
        if self.autosave_job.as_ref().is_some_and(|j| j.is_finished()) {
            if let Some(Err(e)) = self.autosave_job.take().and_then(|j| j.join().ok()) {
                self.status = tf!("Autosave failed: {}", e);
            }
        }
        let Some(session) = &self.autosave else {
            return;
        };
        if !self.dirty || self.edits == self.autosaved.0 || self.autosave_job.is_some() {
            return;
        }
        let wait = crate::autosave::interval();
        let since = self.autosaved.1.elapsed();
        if since < wait {
            // come back when it is due, even if nothing else happens
            ctx.request_repaint_after(wait - since);
            return;
        }
        let writer = session.writer();
        let (text, meta) = self.autosave_content();
        self.autosave_job = Some(std::thread::spawn(move || writer.write(&text, &meta)));
        self.autosaved = (self.edits, std::time::Instant::now());
    }

    /// What is not saved is written now, not once it has waited.
    pub(super) fn autosave_now(&mut self, ctx: &egui::Context) {
        if let Some(t) = std::time::Instant::now().checked_sub(crate::autosave::interval()) {
            self.autosaved.1 = t;
        }
        self.autosave_tick(ctx);
    }

    /// The project is closed, or Nurbix ends: its autosave goes, or stays for the next start
    /// where it has unsaved work and `keep` says so.
    pub(super) fn end(&mut self, keep: bool) {
        self.unwatch();
        let Some(session) = self.autosave.take() else {
            return;
        };
        if let Some(j) = self.autosave_job.take() {
            let _ = j.join();
        }
        let keep = keep && self.dirty && !self.bodies.is_empty();
        if keep {
            let (text, meta) = self.autosave_content();
            let _ = session.write(&text, &meta);
        }
        session.end(keep);
    }

    /// At start: unsaved work of a Nurbix that ended without saving it, to take back or drop.
    pub(super) fn recover_ui(&mut self, ctx: &egui::Context) {
        if self.recover.is_empty() {
            return;
        }
        let (mut take, mut drop, mut later) = (None, None, false);
        egui::Window::new(tr("Recover unsaved work"))
            .collapsible(false)
            .resizable(false)
            .anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0])
            .show(ctx, |ui| {
                ui.label(tr(
                    "Nurbix ended with changes that were not saved (it was closed or it crashed).",
                ));
                ui.add_space(4.0);
                for (k, l) in self.recover.iter().enumerate() {
                    ui.horizontal_wrapped(|ui| {
                        let name = l
                            .meta
                            .original
                            .as_ref()
                            .and_then(|p| p.file_name())
                            .map_or_else(
                                || tr("Untitled").to_string(),
                                |n| n.to_string_lossy().into_owned(),
                            );
                        ui.label(format!(
                            "{name}  {}  {}",
                            crate::revisions::utc(l.meta.time),
                            tf!("{} bodies", l.meta.bodies)
                        ));
                        if ui.button(tr("Recover")).clicked() {
                            take = Some(k);
                        }
                        if ui.button(tr("Discard")).clicked() {
                            drop = Some(k);
                        }
                    });
                }
                ui.add_space(4.0);
                later = ui.button(tr("Later")).clicked();
            });
        // NURBIX_RECOVER=first takes the newest back at once (for checks)
        if std::env::var("NURBIX_RECOVER").is_ok_and(|v| v == "first") {
            take = Some(0);
        }
        if let Some(k) = take {
            let l = self.recover.remove(k);
            self.leave(super::leave::Go::Leftover(l));
        }
        if let Some(k) = drop {
            self.recover.remove(k).discard();
        }
        if later {
            self.recover.clear();
        }
    }

    /// The unsaved work `l` of an earlier start, as this project.
    pub(super) fn take_back(&mut self, l: &crate::autosave::Leftover) {
        match l.text() {
            Ok(text) => {
                if self.load_project_text(&text, l.meta.original.as_deref()) {
                    // the work is this session's now: unsaved, and autosaved as its own
                    if let Some(p) = &l.meta.original {
                        self.watch_file(p, crate::hold::Base::At(l.meta.time));
                    }
                    self.dirty = true;
                    self.edits += 1;
                    self.autosaved.1 = std::time::Instant::now() - crate::autosave::interval();
                    l.discard();
                    self.status = tr("Recovered the unsaved work").into();
                }
            }
            Err(e) => self.status = tf!("Open failed: {}", e),
        }
    }

    /// Keeps the model as the project's next revision (saving the project too).
    pub(super) fn save_revision(&mut self) {
        let Some(path) = self.path.clone() else {
            self.status = tr("Save the project first").into();
            return;
        };
        if !self.save_to(path.clone()) {
            return;
        }
        let text = crate::partfile::text_at(&self.bodies, &self.settings, &path);
        let now = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map_or(0, |d| d.as_secs());
        match crate::revisions::add(&path, &text, &self.revision_note, now) {
            Ok(r) => {
                self.status = tf!("Revision {} kept", r.number);
                self.revision_note.clear();
            }
            Err(e) => self.status = tf!("Revision failed: {}", e),
        }
    }

    /// Opens revision `n` of the project as an unsaved model (Save as keeps it).
    pub(super) fn open_revision(&mut self, n: u32) {
        let Some(path) = self.path.clone() else {
            return;
        };
        let rev = self.next_rev + 1;
        let result =
            crate::revisions::text_of(&path, n).and_then(|t| crate::doc::load_project(&t, rev));
        match result {
            Ok((mut bodies, settings)) => {
                if let Some(dir) = path.parent() {
                    crate::partfile::resolve(&mut bodies, dir);
                }
                let (before, was) = (self.bodies.clone(), self.param_state());
                self.settings = settings;
                self.param_values.clear();
                self.next_id = self.next_id.max(bodies.last_id() + 1);
                self.next_rev = rev + bodies.len() as u64 + 1;
                self.bodies = bodies;
                self.macros.restarted(&self.bodies);
                self.selected = None;
                self.push_undo_with(before, was);
                self.upload_pending = true;
                self.fit_pending = true;
                // not the project file any more: saving asks where
                self.path = None;
                self.unwatch();
                self.dirty = true;
                self.revision_diff = None;
                self.status = tf!("Opened revision {} (not saved: Save as keeps it)", n);
                self.apply_parameters();
            }
            Err(e) => self.status = tf!("Open failed: {}", e),
        }
    }

    /// File ▸ Revisions: keep, list, open and compare the project's revisions.
    pub(super) fn revisions_ui(&mut self, ctx: &egui::Context) {
        if !self.revisions_open {
            return;
        }
        let (mut keep, mut open, mut compare, mut close) = (false, None, None, false);
        let path = self.path.clone();
        let list = path
            .as_deref()
            .map(crate::revisions::list)
            .unwrap_or_default();
        crate::ui::task_window(tr("Revisions"))
            .floating(620.0, 460.0)
            .show(ctx, |ui| {
                match &path {
                    None => {
                        ui.label(tr(
                            "Save the project first: revisions are kept beside its file.",
                        ));
                    }
                    Some(p) => {
                        ui.weak(tf!("Kept in {}", crate::revisions::folder(p).display()));
                        ui.horizontal_wrapped(|ui| {
                            ui.label(tr("Note"));
                            ui.text_edit_singleline(&mut self.revision_note);
                            keep = ui.button(tr("Save revision")).clicked();
                        });
                    }
                }
                egui::ScrollArea::vertical()
                    .max_height(260.0)
                    .show(ui, |ui| {
                        for r in list.iter().rev() {
                            ui.horizontal_wrapped(|ui| {
                                ui.label(format!(
                                    "r{}  {}  {}",
                                    r.number,
                                    crate::revisions::utc(r.time),
                                    tf!("{} bodies", r.bodies)
                                ));
                                if ui.small_button(tr("Open")).clicked() {
                                    open = Some(r.number);
                                }
                                if ui.small_button(tr("Compare")).clicked() {
                                    compare = Some(r.number);
                                }
                            });
                            if !r.note.is_empty() {
                                ui.weak(format!("    {}", r.note));
                            }
                        }
                    });
                if let Some((n, lines)) = &self.revision_diff {
                    ui.separator();
                    ui.strong(tf!("From revision {} to the model now:", n));
                    if lines.is_empty() {
                        ui.label(tr("no differences"));
                    }
                    for l in lines {
                        ui.label(l);
                    }
                }
                close = ui.button(tr("Close")).clicked();
            });
        if keep {
            self.save_revision();
        }
        if let Some(n) = open {
            self.open_revision(n);
        }
        if let (Some(n), Some(p)) = (compare, &path) {
            let now = crate::partfile::text_at(&self.bodies, &self.settings, p);
            self.revision_diff = match crate::revisions::text_of(p, n)
                .and_then(|old| crate::revisions::compare(&old, &now))
            {
                Ok(lines) => Some((n, lines)),
                Err(e) => {
                    self.status = tf!("Compare failed: {}", e);
                    None
                }
            };
            if let Ok(old) = crate::revisions::text_of(p, n) {
                self.compare_with(tf!("From revision {} to the model now", n), old, p);
            }
        }
        if close {
            self.revisions_open = false;
            self.revision_diff = None;
        }
    }

    pub(super) fn open_project(&mut self) {
        if let Some(p) = rfd::FileDialog::new()
            .add_filter(tr("Nurbix project"), &["nbx"])
            .pick_file()
        {
            self.leave(super::leave::Go::File(p));
        }
    }
}
