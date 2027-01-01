//! Several projects open at once, each in a tab of its own: every one is a whole
//! [`NurbixApp`], of which the one in front is shown and worked in. Going from one to another
//! hands over what belongs to the window and to the person, not to the project (the theme, the
//! libraries of tools, the panels). The strip of tabs is there once a second project is open.

use super::leave::Go;
use super::NurbixApp;
use crate::i18n::tr;
use crate::ui::palette as colours;
use eframe::egui::{self, vec2, Rect, Sense, Stroke, TextStyle, TextWrapMode};
use std::path::{Path, PathBuf};

/// What a project asks of the window it is open in.
pub(super) enum TabAsk {
    /// Something to open: here if nothing is in this project yet, else in a tab of its own.
    Go(Go),
    Show(usize),
    /// The next tab round, or the one before.
    Turn(bool),
    /// Closed, once it is said what becomes of the changes.
    Close(usize),
    /// That was said: the project in front goes.
    Closed,
}

/// A project as its tab shows it.
#[derive(Clone, Debug, PartialEq)]
pub(super) struct Tab {
    name: String,
    path: Option<PathBuf>,
    dirty: bool,
    /// Work goes on in it.
    busy: bool,
}

/// The tabs as the project in front draws them, and what was asked of the window.
#[derive(Default)]
pub(super) struct Strip {
    tabs: Vec<Tab>,
    now: usize,
    pub asks: Vec<TabAsk>,
    /// The one in front came there this frame: it is brought into view.
    fresh: bool,
}

/// The projects open in the window.
pub struct Projects {
    /// (never empty)
    tabs: Vec<Box<NurbixApp>>,
    now: usize,
    /// How many there have been: the lines of work and the revisions of each are its own.
    made: usize,
}

/// Whether two paths are of one file.
fn same_file(a: &Path, b: &Path) -> bool {
    let whole = |p: &Path| std::fs::canonicalize(p).unwrap_or_else(|_| p.to_path_buf());
    a == b || whole(a) == whole(b)
}

impl Projects {
    pub fn new(first: NurbixApp) -> Projects {
        Projects {
            tabs: vec![Box::new(first)],
            now: 0,
            made: 1,
        }
    }

    /// Files named after the first when the program was started.
    pub fn open_also(&mut self, more: Vec<PathBuf>) {
        let app = &mut self.tabs[self.now];
        for p in more {
            if p.extension().is_some_and(|e| e.eq_ignore_ascii_case("nbx")) {
                app.leave(Go::File(p));
            } else {
                app.import_later(&p);
            }
        }
    }

    fn strip(&self) -> Vec<Tab> {
        let tab = |a: &NurbixApp| Tab {
            // (they are all .nbx files)
            name: a.project_name().trim_end_matches(".nbx").to_string(),
            path: a.path.clone(),
            dirty: a.dirty,
            busy: a.work.any(),
        };
        self.tabs.iter().map(|a| tab(a)).collect()
    }

    /// Brings tab `k` to the front.
    fn show(&mut self, k: usize, ctx: &egui::Context) {
        if k == self.now || k >= self.tabs.len() {
            return;
        }
        // what is not saved is written now: it may be long before this one is seen again
        self.tabs[self.now].autosave_now(ctx);
        if let Ok([from, to]) = self.tabs.get_disjoint_mut([self.now, k]) {
            from.hand_over(to);
        }
        self.now = k;
        self.tabs[k].strip.fresh = true;
        ctx.request_repaint();
    }

    /// An empty project beside the one in front, brought to the front.
    fn add(&mut self, ctx: &egui::Context) {
        let front = &self.tabs[self.now];
        let mut new = NurbixApp::empty(ctx, front.gpu_info.clone(), self.made);
        new.film.card = front.film.card.clone();
        new.work.inline = front.work.inline;
        if front.autosave.is_some() {
            let dir = crate::autosave::folder();
            new.autosave = dir.and_then(|d| crate::autosave::Session::start(&d).ok());
        }
        self.made += 1;
        self.tabs.insert(self.now + 1, Box::new(new));
        self.show(self.now + 1, ctx);
    }

    fn go(&mut self, go: Go, ctx: &egui::Context) {
        if let Go::File(p) = &go {
            let has = |a: &NurbixApp| a.path.as_ref().is_some_and(|q| same_file(p, q));
            if let Some(k) = self.tabs.iter().position(|a| has(a)) {
                self.show(k, ctx);
                return;
            }
        }
        let from = self.now;
        let file = matches!(go, Go::File(_));
        if !self.tabs[from].untouched() {
            self.add(ctx);
        }
        self.tabs[self.now].go(go);
        // a file that could not be read leaves no empty tab behind, but what was wrong with it
        if file && self.now != from && self.tabs[self.now].untouched() {
            let said = std::mem::take(&mut self.tabs[self.now].status);
            let gone = self.now;
            self.show(from, ctx);
            self.remove(gone, ctx);
            self.tabs[self.now].status = said;
        }
    }

    /// Takes tab `k` away, whatever is in it.
    fn remove(&mut self, k: usize, ctx: &egui::Context) {
        if k == self.now {
            if self.tabs.len() == 1 {
                self.add(ctx);
            } else {
                self.show(
                    if k + 1 < self.tabs.len() {
                        k + 1
                    } else {
                        k - 1
                    },
                    ctx,
                );
            }
        }
        let mut gone = self.tabs.remove(k);
        if k < self.now {
            self.now -= 1;
        }
        gone.work.stop_all();
        gone.end(false);
    }

    fn close(&mut self, k: usize, ctx: &egui::Context) {
        if k >= self.tabs.len() {
            return;
        }
        let app = &self.tabs[k];
        if app.dirty && !app.bodies.is_empty() {
            self.show(k, ctx);
            self.tabs[k].closing = true;
        } else {
            self.remove(k, ctx);
        }
    }
}

impl eframe::App for Projects {
    fn raw_input_hook(&mut self, ctx: &egui::Context, raw: &mut egui::RawInput) {
        self.tabs[self.now].raw_input_hook(ctx, raw);
    }

    fn ui(&mut self, ui: &mut egui::Ui, frame: &mut eframe::Frame) {
        let ctx = ui.ctx().clone();
        let tabs = self.strip();
        let front = &mut self.tabs[self.now];
        (front.strip.tabs, front.strip.now) = (tabs, self.now);
        front.ui(ui, frame);
        for ask in std::mem::take(&mut self.tabs[self.now].strip.asks) {
            let n = self.tabs.len();
            match ask {
                TabAsk::Go(go) => self.go(go, &ctx),
                TabAsk::Show(k) => self.show(k, &ctx),
                TabAsk::Turn(on) => self.show((self.now + if on { 1 } else { n - 1 }) % n, &ctx),
                TabAsk::Close(k) => self.close(k, &ctx),
                TabAsk::Closed => self.remove(self.now, &ctx),
            }
        }
        for (k, app) in self.tabs.iter_mut().enumerate() {
            if k != self.now {
                app.autosave_tick(&ctx);
            }
        }
    }

    fn on_exit(&mut self) {
        for app in &mut self.tabs {
            app.end(true);
        }
    }
}

impl NurbixApp {
    /// The project's name as its tab and the window's title have it.
    pub(super) fn project_name(&self) -> String {
        let name = self.path.as_ref().and_then(|p| p.file_name());
        name.map_or_else(
            || tr("Untitled").to_string(),
            |n| n.to_string_lossy().into_owned(),
        )
    }

    pub(super) fn close_project(&mut self) {
        self.strip.asks.push(TabAsk::Close(self.strip.now));
    }

    /// Whether there is another project to go to.
    pub(super) fn has_others(&self) -> bool {
        self.strip.tabs.len() > 1
    }

    /// The next project open, or the one before, comes to the front.
    pub(super) fn turn_tabs(&mut self, on: bool) {
        self.strip.asks.push(TabAsk::Turn(on));
    }

    /// Whether nothing is in this project yet: what is opened takes its place.
    pub(super) fn untouched(&self) -> bool {
        self.bodies.is_empty()
            && self.path.is_none()
            && !self.dirty
            && self.sketch.is_none()
            && self.imports.is_empty()
    }

    /// Hands what is the window's and the person's, not the project's, over to `to`, which
    /// comes to the front in this one's place.
    fn hand_over(&mut self, to: &mut NurbixApp) {
        let look = |a: &NurbixApp| (a.theme.mode, a.theme.accent);
        let new_look = look(self) != look(to);
        macro_rules! swap {
            ($($f:ident $(. $g:ident)?),* $(,)?) => {
                $(std::mem::swap(&mut self.$f $(.$g)?, &mut to.$f $(.$g)?);)*
            };
        }
        swap!(
            theme,
            theme_changed,
            tools,
            lathe.library,
            templates,
            lessons_done,
            start_tab,
            help,
            settings_open,
            plugins_open,
            update,
            update_rx,
            update_note,
            crash_notice,
            recover,
            last_cmd,
            pick_kinds,
            show_faces,
            show_edges,
            show_grid,
            show_pmi,
            lod,
            ribbon_tab,
            tree_open,
            props_open,
            panels_fit,
            shot,
        );
        // (its scene was coloured for the theme it was last seen in)
        to.upload_pending |= new_look;
        // (a part file saved in this one is looked at in that one at once)
        to.part_files.1 = None;
        to.last_title.clear();
        self.palette = None;
        self.halo = None;
    }

    /// The strip of tabs, once there is more than one project.
    pub(super) fn tabs_ui(&mut self, ui: &mut egui::Ui) {
        if self.strip.tabs.len() < 2 {
            return;
        }
        let pal = colours(ui.ctx());
        let frame = egui::Frame::new()
            .fill(pal.base)
            .inner_margin(egui::Margin::symmetric(6, 0));
        egui::Panel::top("tabs").frame(frame).show(ui, |ui| {
            let fresh = std::mem::take(&mut self.strip.fresh);
            egui::ScrollArea::horizontal()
                .id_salt("tabs")
                .scroll_bar_visibility(egui::scroll_area::ScrollBarVisibility::AlwaysHidden)
                .show(ui, |ui| {
                    ui.horizontal(|ui| {
                        ui.spacing_mut().item_spacing.x = 2.0;
                        for k in 0..self.strip.tabs.len() {
                            self.tab_ui(ui, k, fresh);
                        }
                        let plus = egui::Button::new("+")
                            .frame(false)
                            .min_size(vec2(24.0, 24.0));
                        if ui.add(plus).on_hover_text(tr("New project")).clicked() {
                            self.strip.asks.push(TabAsk::Go(Go::New));
                        }
                    });
                });
        });
    }

    fn tab_ui(&mut self, ui: &mut egui::Ui, k: usize, fresh: bool) {
        let pal = colours(ui.ctx());
        let tab = &self.strip.tabs[k];
        let front = k == self.strip.now;
        let colour = if front { pal.text } else { pal.text_dim };
        let text = egui::RichText::new(&tab.name).color(colour);
        let text = egui::WidgetText::from(text).into_galley(
            ui,
            Some(TextWrapMode::Truncate),
            180.0,
            TextStyle::Body,
        );
        let size = vec2(text.size().x + 38.0, 28.0);
        let (rect, resp) = ui.allocate_exact_size(size, Sense::click());
        let cross = Rect::from_center_size(rect.right_center() - vec2(14.0, 0.0), vec2(18.0, 18.0));
        let shut = ui.interact(cross, resp.id.with("shut"), Sense::click());
        let over = resp.hovered() || shut.hovered();
        let painter = ui.painter();
        if front || over {
            let fill = if front { pal.panel } else { pal.surface_hover };
            let round = egui::CornerRadius {
                nw: 5,
                ne: 5,
                sw: 0,
                se: 0,
            };
            painter.rect_filled(rect, round, fill);
        }
        if front {
            let line = Rect::from_min_size(rect.min, vec2(rect.width(), 2.0));
            painter.rect_filled(line, 1.0, pal.accent);
        }
        let at = egui::pos2(rect.left() + 10.0, rect.center().y - 0.5 * text.size().y);
        painter.galley(at, text, colour);
        // unsaved: a dot where the cross comes under the pointer
        let c = cross.center();
        if tab.dirty && !over {
            painter.circle_filled(c, 3.5, colour);
        } else if tab.busy && !front && !over {
            painter.circle_stroke(c, 3.5, Stroke::new(1.2_f32, pal.accent));
        } else if front || over {
            if shut.hovered() {
                painter.rect_filled(cross, 4.0, pal.surface_hover);
            }
            let line = Stroke::new(
                1.3_f32,
                if shut.hovered() {
                    pal.text
                } else {
                    pal.text_dim
                },
            );
            for s in [1.0, -1.0] {
                let d = vec2(3.5, 3.5 * s);
                painter.line_segment([c - d, c + d], line);
            }
        }
        if fresh && front {
            resp.scroll_to_me(None);
        }
        let path = tab.path.as_ref().map(|p| p.display().to_string());
        let mut about = path.unwrap_or_else(|| tr("Not saved yet").to_string());
        for (on, what) in [
            (tab.dirty, "Unsaved changes"),
            (tab.busy, "Work goes on in it"),
        ] {
            if on {
                about += "\n";
                about += tr(what);
            }
        }
        let resp = resp.on_hover_text(about);
        let shut = shut.on_hover_text(tr("Close project"));
        if shut.clicked() || resp.middle_clicked() {
            self.strip.asks.push(TabAsk::Close(k));
        } else if resp.clicked() {
            self.strip.asks.push(TabAsk::Show(k));
        }
    }
}
