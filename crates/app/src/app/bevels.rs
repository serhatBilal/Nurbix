//! The chamfer window's choice of a chamfer that is not alike on both faces, and the two widths
//! drawn on the edges picked while it is open.

use super::NurbixApp;
use crate::i18n::tr;
use crate::model::Bevel;
use eframe::egui::{self, Color32, Pos2, Rect, Stroke};
use nurbix_nurbs::Vec3;

/// What the marks were found for: the body, its state and edges, the width and the rest.
type Asked = (u64, u64, Vec<usize>, f64, Bevel);

/// The points of [`nurbix_brep::uneven_marks`] on the edges picked, in the body's own axes.
pub(super) struct Marks {
    asked: Asked,
    at: Vec<[Vec3; 3]>,
}

/// More edges than these are not all marked: the widths are the same on each.
const MOST: usize = 24;

impl NurbixApp {
    /// Whether the chamfer of `size` is alike on both faces, or how not.
    pub(super) fn bevel_kind_ui(&mut self, ui: &mut egui::Ui, size: f64) {
        let angle = self.round_bevel.map(|b| b.angle);
        ui.horizontal_wrapped(|ui| {
            for (kind, name) in [
                (None, "Equal"),
                (Some(false), "Two distances"),
                (Some(true), "Angle"),
            ] {
                if ui.selectable_label(angle == kind, tr(name)).clicked() && angle != kind {
                    let swap = self.round_bevel.is_some_and(|b| b.swap);
                    self.round_bevel = kind.map(|angle| Bevel {
                        second: if angle { 30.0 } else { 2.0 * size },
                        angle,
                        swap,
                    });
                }
            }
        });
    }

    /// The chamfer's width or angle on the second face.
    pub(super) fn bevel_second_ui(&mut self, ui: &mut egui::Ui) {
        let Some(b) = self.round_bevel.as_mut() else {
            return;
        };
        ui.horizontal_wrapped(|ui| {
            if b.angle {
                ui.label(tr("Angle (°)"));
                ui.add(
                    egui::DragValue::new(&mut b.second)
                        .speed(0.5)
                        .range(1.0..=179.0),
                );
            } else {
                ui.label(tr("Second distance"));
                ui.add(
                    crate::units::len(&mut b.second)
                        .speed(0.05)
                        .range(1e-4..=1e6),
                );
            }
            let hint = tr("The first distance is measured on the other face");
            if ui.button(tr("Swap sides")).on_hover_text(hint).clicked() {
                b.swap = !b.swap;
            }
        });
    }

    /// Finds the marks for a chamfer with these widths on the edges picked (`None`: takes them
    /// away).
    pub(super) fn find_bevel_marks(&mut self, how: Option<(f64, Bevel)>) {
        let asked = how.and_then(|(size, bevel)| {
            let (id, edges) = self.picked_edges()?;
            let b = self.bodies.iter().find(|b| b.id == id)?;
            Some((id, b.rev, edges, size, bevel))
        });
        if asked.as_ref() == self.bevel_marks.as_ref().map(|m| &m.asked) {
            return;
        }
        self.bevel_marks = asked.and_then(|asked| {
            let part = self.part_of(asked.0)?;
            let mut at = nurbix_brep::uneven_marks(&part, &asked.2, asked.4.with(asked.3));
            at.truncate(MOST);
            Some(Marks { asked, at })
        });
    }

    pub(super) fn draw_bevel(&self, ui: &egui::Ui, rect: Rect) {
        let Some(marks) = &self.bevel_marks else {
            return;
        };
        let (id, _, _, size, bevel) = &marks.asked;
        let Some(body) = self.bodies.iter().find(|b| b.id == *id) else {
            return;
        };
        let world = body.world_xform();
        let on = |p: Vec3| -> Option<Pos2> {
            let (w, h) = (rect.width() as f64, rect.height() as f64);
            let p = self.camera.project(world.point(p), w, h)?;
            Some(Pos2::new(
                rect.left() + p[0] as f32,
                rect.top() + p[1] as f32,
            ))
        };
        let painter = ui.painter_at(rect);
        let colours = [
            Color32::from_rgb(255, 200, 60),
            Color32::from_rgb(110, 205, 255),
        ];
        let first = crate::units::length(*size);
        let second = match bevel.angle {
            true => format!("{:.1}°", bevel.second),
            false => crate::units::length(bevel.second),
        };
        let mut told: Vec<Pos2> = Vec::new();
        for [e, one, two] in &marks.at {
            let (Some(e), Some(one), Some(two)) = (on(*e), on(*one), on(*two)) else {
                continue;
            };
            let across = Stroke::new(1.0_f32, Color32::from_white_alpha(170));
            painter.line_segment([one, two], across);
            // (the widths by the first few that lie apart: they are the same on all)
            let apart = told.len() < 4 && told.iter().all(|p| (*p - e).length() > 160.0);
            if apart {
                told.push(e);
            }
            for ((to, colour), text) in [one, two].into_iter().zip(colours).zip([&first, &second]) {
                painter.line_segment([e, to], Stroke::new(3.0_f32, colour));
                painter.circle_filled(to, 3.0, colour);
                if !apart {
                    continue;
                }
                let font = egui::FontId::proportional(12.5);
                let text = painter.layout_no_wrap(text.clone(), font, colour);
                let out = (to - e).normalized();
                let middle = to + out * (0.5 * text.size().x * out.x.abs() + 14.0);
                let r = Rect::from_center_size(middle, text.size());
                painter.rect_filled(
                    r.expand2(egui::vec2(4.0, 1.0)),
                    3.0,
                    Color32::from_black_alpha(170),
                );
                painter.galley(r.min, text, colour);
            }
        }
    }
}
