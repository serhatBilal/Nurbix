//! Going on to another project: what was changed in this one is asked after first.

use super::templates::Template;
use super::NurbixApp;
use crate::i18n::{tf, tr};
use eframe::egui;
use std::path::PathBuf;

/// What takes the project's place.
#[derive(Clone)]
pub(super) enum Go {
    New,
    /// A file to choose.
    Open,
    File(PathBuf),
    Sample(usize),
    Template(Template),
    Lesson(usize),
}

impl NurbixApp {
    /// Go on to `go`: at once when nothing would be lost, else once it is said what to do with
    /// the changes.
    pub(super) fn leave(&mut self, go: Go) {
        // (demos, pictures and tests have no work to lose, and no autosave)
        if self.dirty && !self.bodies.is_empty() && self.autosave.is_some() {
            self.leaving = Some(go);
        } else {
            self.go(go);
        }
    }

    fn go(&mut self, go: Go) {
        // (the start card stands on an empty model again, but not over what a template sets up)
        self.start_hidden = matches!(go, Go::Template(_));
        if !matches!(go, Go::Lesson(_)) {
            self.lesson = None;
        }
        match go {
            Go::New => self.start_new(),
            Go::Open => self.open_project(),
            Go::File(p) => self.open_project_path(&p),
            Go::Sample(k) => self.open_sample(k),
            Go::Template(t) => self.open_template(&t),
            Go::Lesson(k) => self.begin_lesson(k),
        }
    }

    /// The question.
    pub(super) fn leave_ui(&mut self, ctx: &egui::Context) {
        if self.leaving.is_none() {
            return;
        }
        let name = self.path.as_ref().and_then(|p| p.file_name());
        let name = name.map_or_else(
            || tr("Untitled").to_string(),
            |n| n.to_string_lossy().into(),
        );
        let (mut save, mut drop, mut stay) = (false, false, false);
        let id = egui::Id::unique("leave");
        let area = egui::Modal::default_area(id).fade_in(false);
        let frame = egui::Frame::popup(&ctx.global_style()).inner_margin(18.0);
        let shut = egui::Modal::new(id)
            .area(area)
            .frame(frame)
            .show(ctx, |ui| {
                ui.set_width(380.0f32.min(ctx.content_rect().width() - 40.0));
                ui.heading(tr("Save the changes first?"));
                ui.add_space(4.0);
                ui.label(tf!("“{}” has changes that are not saved.", name));
                ui.add_space(12.0);
                ui.horizontal(|ui| {
                    let name = egui::RichText::new(tr("Save")).color(egui::Color32::WHITE);
                    let button = egui::Button::new(name).fill(crate::ui::palette(ctx).accent);
                    save = ui.add(button).clicked();
                    drop = ui.button(tr("Do not save")).clicked();
                    stay = ui.button(tr("Stay here")).clicked();
                });
            });
        stay |= shut.should_close();
        if save {
            self.save();
            // (not saved after all, no file chosen: nothing is given up)
            stay |= self.dirty;
        }
        if stay {
            self.leaving = None;
        } else if save || drop {
            if let Some(go) = self.leaving.take() {
                self.go(go);
            }
        }
    }
}
