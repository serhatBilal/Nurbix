//! The welcome card on an empty model: start a sketch or a solid, open or import a file, the
//! files opened lately, and where the commands are found.

use super::palette::Cmd;
use super::NurbixApp;
use crate::i18n::tr;
use crate::ui::icons::{self, Icon};
use eframe::egui::{self, pos2, Color32, Rect, Stroke, Vec2};

impl NurbixApp {
    /// The welcome card in the middle of the viewport `rect`, while the model is empty.
    pub(super) fn welcome_ui(&mut self, ui: &mut egui::Ui, rect: Rect) {
        // (nor over G-code being looked at: its toolpaths are drawn in the viewport)
        if !self.bodies.is_empty()
            || self.sketch.is_some()
            || self.gview.open
            || rect.width() < 360.0
        {
            return;
        }
        let pal = crate::ui::palette(ui.ctx());
        let recent: Vec<std::path::PathBuf> = crate::prefs::recent()
            .into_iter()
            .filter(|p| p.exists())
            .take(5)
            .collect();
        let w = (rect.width() - 48.0).min(520.0);
        let h = 236.0
            + 62.0
            + if recent.is_empty() {
                0.0
            } else {
                28.0 + recent.len() as f32 * 24.0
            };
        let card = Rect::from_center_size(rect.center(), Vec2::new(w, h.min(rect.height() - 32.0)));
        let painter = ui.painter();
        painter.rect_filled(
            card.translate(Vec2::new(0.0, 6.0)),
            16.0,
            Color32::from_black_alpha(50),
        );
        painter.rect_filled(card, 16.0, pal.panel.gamma_multiply(0.97));
        painter.rect_stroke(
            card,
            16.0,
            Stroke::new(1.0, pal.border),
            egui::StrokeKind::Inside,
        );
        let mut child = ui.new_child(egui::UiBuilder::new().max_rect(card.shrink(22.0)));
        let ui = &mut child;
        ui.horizontal(|ui| {
            crate::ui::brand::logo_image(ui, 44.0);
            ui.vertical(|ui| {
                ui.horizontal(|ui| {
                    ui.label(
                        egui::RichText::new("Nurbix")
                            .size(20.0)
                            .strong()
                            .color(pal.text),
                    );
                    crate::ui::badge(ui, tr("Beta")).on_hover_text(tr(
                        "Free and open source software (GNU GPL, version 3 or later), in beta.",
                    ));
                });
                ui.label(egui::RichText::new(tr("Start a model")).color(pal.text_dim));
            });
        });
        ui.add_space(12.0);
        let actions = [
            (Cmd::SketchXy, Icon::Sketch, "New sketch"),
            (Cmd::AddBox, Icon::Box, "Box"),
            (Cmd::AddCylinder, Icon::Cylinder, "Cylinder"),
            (Cmd::OpenProject, Icon::Open, "Open"),
            (Cmd::Import, Icon::Import, "Import"),
        ];
        ui.horizontal_wrapped(|ui| {
            ui.spacing_mut().item_spacing = Vec2::new(6.0, 6.0);
            for (cmd, icon, name) in actions {
                let r = icons::button(ui, icon, Some(tr(name)), 26.0, false, true)
                    .on_hover_text(super::menus::name_and_keys(cmd).0);
                if r.clicked() {
                    self.run_cmd(cmd);
                }
            }
        });
        ui.add_space(10.0);
        ui.label(
            egui::RichText::new(tr("Sample projects"))
                .small()
                .color(pal.text_faint),
        );
        ui.horizontal_wrapped(|ui| {
            ui.spacing_mut().item_spacing = Vec2::new(6.0, 6.0);
            for (k, &(name, what, _)) in super::samples::SAMPLES.iter().enumerate() {
                if ui.button(tr(name)).on_hover_text(tr(what)).clicked() {
                    self.open_sample(k);
                }
            }
        });
        if !recent.is_empty() {
            ui.add_space(10.0);
            ui.label(
                egui::RichText::new(tr("Recent"))
                    .small()
                    .color(pal.text_faint),
            );
            for p in recent {
                let name = p.file_name().map_or_else(
                    || p.display().to_string(),
                    |n| n.to_string_lossy().into_owned(),
                );
                let folder = p
                    .parent()
                    .map(|d| d.display().to_string())
                    .unwrap_or_default();
                let r = ui
                    .add(
                        egui::Button::new(
                            egui::RichText::new(format!("{name}   ")).color(pal.text),
                        )
                        .right_text(egui::RichText::new(folder).small().color(pal.text_faint))
                        .frame(false)
                        .min_size(Vec2::new(ui.available_width(), 22.0)),
                    )
                    .on_hover_text(p.display().to_string());
                if r.clicked() {
                    self.open_project_path(&p);
                }
            }
        }
        ui.add_space(10.0);
        let tip_at = pos2(card.left() + 22.0, card.bottom() - 22.0);
        ui.painter().text(
            tip_at,
            egui::Align2::LEFT_BOTTOM,
            tr("Every command: Ctrl+K · drop a file here to open it"),
            egui::FontId::proportional(11.5),
            pal.text_faint,
        );
    }
}
