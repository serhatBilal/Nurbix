//! The start card on an empty model: a new sketch or solid, a file or one opened lately; the
//! lessons, the sample projects with their pictures, and the templates.

use super::leave::Go;
use super::lessons::{self, LESSONS};
use super::palette::Cmd;
use super::samples::{Sample, SAMPLES};
use super::templates::{self, Template};
use super::NurbixApp;
use crate::i18n::{tf, tr};
use crate::ui::icons::{self, Icon};
use crate::ui::theme::Palette;
use eframe::egui::{self, pos2, vec2, Color32, Rect, RichText, Sense, Stroke, Vec2};

/// What the card asked for.
enum Ask {
    Run(Cmd),
    Go(Go),
    Hide,
}

/// The sample's picture, read once.
fn picture(ctx: &egui::Context, s: &Sample) -> Option<egui::TextureHandle> {
    let id = egui::Id::unique(("sample-picture", s.file));
    if let Some(t) = ctx.data(|d| d.get_temp::<egui::TextureHandle>(id)) {
        return Some(t);
    }
    let img = image::load_from_memory(s.picture).ok()?.to_rgba8();
    let size = [img.width() as usize, img.height() as usize];
    let color = egui::ColorImage::from_rgba_unmultiplied(size, img.as_raw());
    let tex = ctx.load_texture(s.file, color, egui::TextureOptions::LINEAR);
    ctx.data_mut(|d| d.insert_temp(id, tex.clone()));
    Some(tex)
}

/// A row to press: an icon, a name with what it is under it, and a word at the right.
fn line(ui: &mut egui::Ui, icon: Icon, name: &str, what: &str, right: &str) -> egui::Response {
    let pal = crate::ui::palette(ui.ctx());
    let w = ui.available_width();
    let (rect, resp) = ui.allocate_exact_size(vec2(w, 42.0), Sense::click());
    ground(ui, rect, &resp, &pal);
    let at = Rect::from_center_size(pos2(rect.left() + 20.0, rect.center().y), Vec2::splat(20.0));
    icons::paint(ui.painter(), at, icon, pal.accent);
    let font = egui::FontId::proportional;
    let word = ui
        .painter()
        .layout_no_wrap(right.into(), font(11.5), pal.text_faint);
    let end = rect.right() - 12.0 - word.size().x;
    let room = (end - rect.left() - 52.0).max(20.0);
    let one = |text: &str, size: f32, color: Color32| {
        let mut job = egui::text::LayoutJob::simple_singleline(text.into(), font(size), color);
        job.wrap = egui::text::TextWrapping::truncate_at_width(room);
        ui.painter().layout_job(job)
    };
    let (a, b) = (one(name, 13.5, pal.text), one(what, 11.5, pal.text_dim));
    let x = rect.left() + 40.0;
    ui.painter().galley(pos2(x, rect.top() + 5.0), a, pal.text);
    ui.painter()
        .galley(pos2(x, rect.top() + 23.0), b, pal.text_dim);
    let y = rect.center().y - 0.5 * word.size().y;
    ui.painter().galley(pos2(end, y), word, pal.text_faint);
    resp.widget_info(|| egui::WidgetInfo::labeled(egui::Role::Button, true, name));
    resp
}

fn ground(ui: &egui::Ui, rect: Rect, resp: &egui::Response, pal: &Palette) {
    if resp.is_pointer_button_down_on() {
        ui.painter().rect_filled(rect, 8.0, pal.surface_active);
    } else if resp.hovered() || resp.has_focus() {
        ui.painter().rect_filled(rect, 8.0, pal.surface_hover);
    }
}

/// The samples as pictures with their names, as many beside each other as there is room for.
fn samples_ui(ui: &mut egui::Ui, ask: &mut Option<Ask>) {
    let pal = crate::ui::palette(ui.ctx());
    const GAP: f32 = 10.0;
    let room = ui.available_width();
    let n = ((room + GAP) / (150.0 + GAP)).floor().max(1.0);
    let w = ((room - GAP * (n - 1.0)) / n).floor();
    let high = (w * 0.625).floor();
    ui.spacing_mut().item_spacing = vec2(GAP, GAP);
    let all: Vec<usize> = (0..SAMPLES.len()).collect();
    for row in all.chunks(n as usize) {
        ui.horizontal(|ui| {
            for &k in row {
                let s = &SAMPLES[k];
                let (rect, resp) = ui.allocate_exact_size(vec2(w, high + 22.0), Sense::click());
                let at = Rect::from_min_size(rect.min, vec2(w, high));
                if let Some(t) = picture(ui.ctx(), s) {
                    egui::Image::new((t.id(), at.size()))
                        .corner_radius(8.0)
                        .paint_at(ui, at);
                }
                let (edge, ink) = if resp.hovered() || resp.has_focus() {
                    (Stroke::new(2.0, pal.accent), pal.text)
                } else {
                    (Stroke::new(1.0, pal.border), pal.text_dim)
                };
                ui.painter()
                    .rect_stroke(at, 8.0, edge, egui::StrokeKind::Inside);
                ui.painter().text(
                    pos2(at.left() + 2.0, at.bottom() + 4.0),
                    egui::Align2::LEFT_TOP,
                    tr(s.name),
                    egui::FontId::proportional(12.5),
                    ink,
                );
                resp.widget_info(|| {
                    egui::WidgetInfo::labeled(egui::Role::Button, true, tr(s.name))
                });
                if resp.on_hover_text(tr(s.what)).clicked() {
                    *ask = Some(Ask::Go(Go::Sample(k)));
                }
            }
        });
    }
}

fn lessons_ui(ui: &mut egui::Ui, done: &[bool], ask: &mut Option<Ask>) {
    ui.spacing_mut().item_spacing.y = 2.0;
    for (k, l) in LESSONS.iter().enumerate() {
        let over = done.get(k).copied().unwrap_or(false);
        let icon = if over { Icon::Check } else { l.icon };
        let time = tf!("{} min", l.minutes);
        if line(ui, icon, tr(l.name), tr(l.what), &time).clicked() {
            *ask = Some(Ask::Go(Go::Lesson(k)));
        }
    }
}

fn templates_ui(ui: &mut egui::Ui, ask: &mut Option<Ask>) {
    ui.spacing_mut().item_spacing.y = 2.0;
    for (k, (name, what)) in templates::OURS.iter().enumerate() {
        if line(ui, Icon::Drawing, tr(name), tr(what), "").clicked() {
            *ask = Some(Ask::Go(Go::Template(Template::Ours(k))));
        }
    }
    for p in templates::own() {
        let t = Template::File(p);
        let name = templates::name_of(&t);
        if line(ui, Icon::New, &name, tr("your own"), "").clicked() {
            *ask = Some(Ask::Go(Go::Template(t)));
        }
    }
    ui.add_space(6.0);
    if ui.button(tr("Keep a project as a template…")).clicked() {
        *ask = Some(Ask::Run(Cmd::Templates));
    }
}

impl NurbixApp {
    /// The start card in the middle of the viewport `rect`, while the model is empty.
    pub(super) fn welcome_ui(&mut self, ui: &mut egui::Ui, rect: Rect) {
        // (nor over G-code being looked at: its toolpaths are drawn in the viewport)
        if !self.bodies.is_empty()
            || self.sketch.is_some()
            || self.gview.open
            || self.lesson.is_some()
            || self.wire_tool.is_some()
            || self.equation_tool.is_some()
            || self.start_hidden
            || rect.width() < 360.0
        {
            return;
        }
        if self.lessons_done.is_none() {
            // (in pictures none is)
            let done = if self.shot.is_some() {
                Vec::new()
            } else {
                lessons::all_done()
            };
            self.lessons_done = Some(done);
        }
        let done = self.lessons_done.clone().unwrap_or_default();
        let pal = crate::ui::palette(ui.ctx());
        let recent: Vec<std::path::PathBuf> = crate::prefs::recent()
            .into_iter()
            .filter(|p| p.exists())
            .take(6)
            .collect();
        // two columns where there is room, else one under the other
        let wide = rect.width() >= 760.0;
        let size = vec2(if wide { 860.0 } else { 520.0 }, 540.0);
        let size = size.min(rect.size() - vec2(48.0, 32.0));
        let card = Rect::from_center_size(rect.center(), size);
        // (it is on top of the view: a drag on it does not turn it)
        ui.interact(
            card,
            ui.scope_id().with("start-card"),
            Sense::click_and_drag(),
        );
        let painter = ui.painter();
        let shade = card.translate(vec2(0.0, 6.0));
        painter.rect_filled(shade, 16.0, Color32::from_black_alpha(50));
        painter.rect_filled(card, 16.0, pal.panel);
        let edge = Stroke::new(1.0, pal.border);
        painter.rect_stroke(card, 16.0, edge, egui::StrokeKind::Inside);
        let mut ask = None;
        let mut tab = self.start_tab;
        let inner = card.shrink(20.0);
        let left = if wide {
            let line = [
                pos2(inner.left() + 252.0, inner.top()),
                pos2(inner.left() + 252.0, inner.bottom()),
            ];
            painter.line_segment(line, edge);
            Rect::from_min_max(inner.min, pos2(inner.left() + 236.0, inner.bottom()))
        } else {
            Rect::from_min_size(inner.min, vec2(inner.width(), 112.0f32.min(inner.height())))
        };
        let right = if wide {
            Rect::from_min_max(pos2(inner.left() + 268.0, inner.top()), inner.max)
        } else {
            Rect::from_min_max(pos2(inner.left(), left.bottom() + 8.0), inner.max)
        };

        let mut child = ui.new_child(egui::UiBuilder::new().max_rect(left));
        child.set_clip_rect(left.expand(4.0).intersect(ui.clip_rect()));
        start_ui(&mut child, wide, &recent, &mut ask);

        let mut child = ui.new_child(egui::UiBuilder::new().max_rect(right).id_salt("start-more"));
        child.horizontal(|ui| {
            if let Some(k) =
                super::ribbon::tab_row(ui, &["Lessons", "Sample projects", "Templates"], tab)
            {
                tab = k;
            }
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                let r = icons::button(ui, Icon::Cross, None, 16.0, false, true);
                if r.on_hover_text(tr("Put this card away (New brings it back)"))
                    .clicked()
                {
                    ask = Some(Ask::Hide);
                }
            });
        });
        child.add_space(6.0);
        egui::ScrollArea::vertical()
            .id_salt(("start", tab))
            .auto_shrink([false, false])
            .show(&mut child, |ui| match tab {
                0 => lessons_ui(ui, &done, &mut ask),
                1 => samples_ui(ui, &mut ask),
                _ => templates_ui(ui, &mut ask),
            });
        self.start_tab = tab;
        match ask {
            Some(Ask::Run(c)) => self.run_cmd(c),
            Some(Ask::Go(go)) => self.leave(go),
            Some(Ask::Hide) => self.start_hidden = true,
            None => {}
        }
    }
}

/// The card's first column: the program's name, what to begin with, and the files opened lately.
fn start_ui(ui: &mut egui::Ui, wide: bool, recent: &[std::path::PathBuf], ask: &mut Option<Ask>) {
    let pal = crate::ui::palette(ui.ctx());
    ui.horizontal(|ui| {
        crate::ui::brand::logo_image(ui, 40.0);
        ui.vertical(|ui| {
            ui.horizontal(|ui| {
                ui.label(RichText::new("Nurbix").size(20.0).strong().color(pal.text));
                crate::ui::badge(ui, tr("Beta")).on_hover_text(tr(
                    "Free and open source software (GNU GPL, version 3 or later), in beta.",
                ));
            });
            ui.label(RichText::new(tr("Start a model")).color(pal.text_dim));
        });
    });
    ui.add_space(10.0);
    let actions = [
        (Cmd::SketchXy, Icon::Sketch, "New sketch"),
        (Cmd::AddBox, Icon::Box, "Box"),
        (Cmd::AddCylinder, Icon::Cylinder, "Cylinder"),
        (Cmd::OpenProject, Icon::Open, "Open"),
        (Cmd::Import, Icon::Import, "Import"),
    ];
    if !wide {
        ui.horizontal_wrapped(|ui| {
            ui.spacing_mut().item_spacing = vec2(6.0, 6.0);
            for (cmd, icon, name) in actions {
                let r = icons::button(ui, icon, Some(tr(name)), 26.0, false, true);
                if r.on_hover_text(super::menus::name_and_keys(cmd).0)
                    .clicked()
                {
                    *ask = Some(Ask::Run(cmd));
                }
            }
        });
        return;
    }
    for (cmd, icon, name) in actions {
        let r = icons::row(ui, icon, tr(name), false);
        if r.on_hover_text(super::menus::name_and_keys(cmd).0)
            .clicked()
        {
            *ask = Some(Ask::Run(cmd));
        }
    }
    if !recent.is_empty() {
        ui.add_space(8.0);
        ui.label(RichText::new(tr("Recent")).small().color(pal.text_faint));
    }
    ui.spacing_mut().item_spacing.y = 1.0;
    for p in recent {
        let name = p.file_name().map_or_else(
            || p.display().to_string(),
            |n| n.to_string_lossy().into_owned(),
        );
        let button = egui::Button::new(RichText::new(name).color(pal.text))
            .frame(false)
            .truncate()
            .min_size(vec2(ui.available_width(), 22.0));
        if ui
            .add(button)
            .on_hover_text(p.display().to_string())
            .clicked()
        {
            *ask = Some(Ask::Go(Go::File(p.clone())));
        }
    }
    let at = ui.max_rect().left_bottom();
    let hint = [
        tr("Every command: Ctrl+K"),
        tr("Drop a file here to open it"),
    ];
    for (k, t) in hint.iter().rev().enumerate() {
        ui.painter().text(
            at - vec2(0.0, 16.0 * k as f32),
            egui::Align2::LEFT_BOTTOM,
            t,
            egui::FontId::proportional(11.5),
            pal.text_faint,
        );
    }
}
