//! File ▸ Export ▸ Web page: what of the model goes into the page (see [`crate::page`]), and
//! the page written in the background.

use super::NurbixApp;
use crate::i18n::{tf, tr, tr_said};
use crate::page::{write, Cast, With};
use crate::ui;
use eframe::egui;
use std::path::PathBuf;

#[derive(Default)]
pub struct PageState {
    pub open: bool,
    /// The heading; the project's name when empty.
    title: String,
    note: String,
    with: With,
    dark: Option<bool>,
    /// The page written last.
    pub done: Option<PathBuf>,
}

impl NurbixApp {
    /// What the page is called when nothing is written in the window.
    fn page_title(&self) -> String {
        let name = self.path.as_ref().and_then(|p| p.file_stem());
        name.map_or_else(|| tr("Model").into(), |n| n.to_string_lossy().into_owned())
    }

    /// Writes the page to `path` in the background.
    pub(super) fn page_make(&mut self, path: PathBuf) {
        if !self.work.inline && !self.cache.holds(&self.bodies) {
            self.when_built(move |app: &mut Self| app.page_make(path));
            return;
        }
        crate::model::refresh_cache(&self.bodies, &mut self.cache);
        let (model, cache) = self.model_copy();
        let title = match self.pages.title.trim() {
            "" => self.page_title(),
            t => t.to_string(),
        };
        let note = self.pages.note.trim().to_string();
        let (with, dark) = (self.pages.with, self.pages.dark);
        let exploded = self.settings.drawing.exploded.clone();
        let study = self.settings.motion.clone().filter(|_| with.moves);
        let known = self.motion_ready();
        let vars = crate::family::values(&self.settings, self.settings.active).unwrap_or_default();
        let camera = self.camera.clone();
        let name = path.file_name().map(|n| n.to_string_lossy().into_owned());
        let label = tf!("Export {}", name.unwrap_or_default());
        self.run_task(label, &[], move || {
            let mut why = None;
            let motion = match (known, study) {
                (Some(m), _) => Some(m),
                // (worked out now where it is not yet)
                (None, Some(s)) => {
                    match crate::mechanism::work(&s, &model, &cache, &vars, &|_| {}) {
                        Ok(m) => Some(std::sync::Arc::new(m)),
                        Err(e) => {
                            why = Some(e);
                            None
                        }
                    }
                }
                (None, None) => None,
            };
            let page = write(&Cast {
                model: &model,
                cache: &cache,
                title: &title,
                note: &note,
                with,
                exploded: &exploded,
                motion: motion.as_deref(),
                camera: Some(&camera),
                dark,
            });
            let Some((bytes, n)) = page else {
                return Box::new(|app: &mut Self| app.status = tr("Nothing to export").into());
            };
            nurbix_nurbs::work::checkpoint();
            let size = format!("{:.1}", bytes.len() as f64 / 1e6);
            let wrote = std::fs::write(&path, bytes);
            Box::new(move |app: &mut Self| match wrote {
                Ok(()) => {
                    app.status = match why {
                        None => tf!("Web page of {} bodies written: {} MB", n, size),
                        Some(e) => tf!("Web page written without the motion: {}", tr_said(&e)),
                    };
                    app.pages.done = Some(path);
                }
                Err(e) => app.status = tf!("Export failed: {}", e),
            })
        });
    }

    /// The Web page window.
    pub(super) fn page_ui(&mut self, ctx: &egui::Context) {
        if !self.pages.open {
            return;
        }
        let (mut open, mut save, mut show) = (true, false, false);
        let usual = self.page_title();
        let bodies = self.bodies.iter().filter(|b| b.visible).count();
        let steps = !self.settings.drawing.exploded.steps.is_empty();
        let studied = self.settings.motion.is_some();
        let p = &mut self.pages;
        ui::task_window(tr("Web page"))
            .open(&mut open)
            .show(ctx, |ui| {
                ui.label(tr("One file that shows the model in any browser, without a network or anything to install: to turn, to look into, to measure."));
                ui.add_space(6.0);
                ui.label(tr("Heading"));
                let wide = ui.available_width().min(320.0);
                let title = egui::TextEdit::singleline(&mut p.title);
                ui.add(title.hint_text(&usual).desired_width(wide));
                ui.label(tr("A few words under it"));
                let note = egui::TextEdit::multiline(&mut p.note).desired_rows(2);
                ui.add(note.desired_width(wide));
                ui.add_space(6.0);
                ui.strong(tr("What is in it"));
                let w = &mut p.with;
                ui.checkbox(&mut w.facts, tr("To be measured"))
                    .on_hover_text(tr("what the faces and edges are goes with them: diameters, lengths, distances"));
                ui.checkbox(&mut w.masses, tr("Volumes, masses and part data"))
                    .on_hover_text(tr("with materials, part numbers and descriptions"));
                let apart = ui.add_enabled(bodies > 1, egui::Checkbox::new(&mut w.apart, tr("To be taken apart")));
                apart.on_hover_text(match steps {
                    true => tr("by the steps of Assembly ▸ Exploded view"),
                    false => tr("by steps found for it: make your own in Assembly ▸ Exploded view"),
                });
                let moves = ui.add_enabled(studied, egui::Checkbox::new(&mut w.moves, tr("Its motion")));
                moves.on_hover_text(tr("as Assembly ▸ Motion simulation works it out"))
                    .on_disabled_hover_text(tr("nothing says how it moves: set the motion up in Assembly ▸ Motion simulation"));
                ui.horizontal(|ui| {
                    ui::named(ui, tr("Colors"));
                    for (d, name) in [(None, tr("as the reader has them")), (Some(false), tr("light")), (Some(true), tr("dark"))] {
                        ui.selectable_value(&mut p.dark, d, name);
                    }
                });
                ui.add_space(6.0);
                ui.weak(tr("It begins with the view there is now. Hidden bodies are left out, and so are the exact surfaces and how the model is made: only triangles go with it."));
                ui.add_space(6.0);
                ui.horizontal(|ui| {
                    save = ui.add_enabled(bodies > 0, egui::Button::new(tr("Save…"))).clicked();
                    if p.done.is_some() {
                        show = ui.button(tr("Open it in the browser")).clicked();
                    }
                });
            });
        self.pages.open = open;
        if save {
            if let Some(mut path) = self.export_path(tr("Web page"), "html") {
                let page = |e: &std::ffi::OsStr| e.eq_ignore_ascii_case("html");
                if !path.extension().is_some_and(page) {
                    path.set_extension("html");
                }
                self.page_make(path);
            }
        }
        if show {
            let shown = self.pages.done.as_deref().map(crate::links::open_page);
            if shown == Some(false) {
                self.status = tr("The page could not be opened").into();
            }
        }
    }
}
