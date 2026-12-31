//! Going on to another project, which opens beside this one, and closing a project: what was
//! changed in it is asked after first.

use super::tabs::TabAsk;
use super::templates::Template;
use super::NurbixApp;
use crate::i18n::{tf, tr};
use eframe::egui;
use std::path::PathBuf;

/// What is to be opened.
#[derive(Clone)]
pub(super) enum Go {
    New,
    File(PathBuf),
    Sample(usize),
    Template(Template),
    Lesson(usize),
    /// Work that was not saved when Nurbix last ended.
    Leftover(crate::autosave::Leftover),
}

impl NurbixApp {
    /// Go on to `go`: here if nothing is in this project yet, else in a tab beside it.
    pub(super) fn leave(&mut self, go: Go) {
        self.strip.asks.push(TabAsk::Go(go));
    }

    pub(super) fn go(&mut self, go: Go) {
        // (the start card stands on an empty model again, but not over what a template sets up)
        self.start_hidden = matches!(go, Go::Template(_));
        if !matches!(go, Go::Lesson(_)) {
            self.lesson = None;
        }
        match go {
            Go::New => self.start_new(),
            Go::File(p) => self.open_project_path(&p),
            Go::Sample(k) => self.open_sample(k),
            Go::Template(t) => self.open_template(&t),
            Go::Lesson(k) => self.begin_lesson(k),
            Go::Leftover(l) => self.take_back(&l),
        }
    }

    /// The question asked before a project with changes is closed.
    pub(super) fn leave_ui(&mut self, ctx: &egui::Context) {
        if !self.closing {
            return;
        }
        let name = self.project_name();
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
            self.closing = false;
        } else if save || drop {
            self.closing = false;
            self.strip.asks.push(TabAsk::Closed);
        }
    }
}
