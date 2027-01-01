//! Assembly ▸ Exploded view: the bodies moved apart evenly, or in steps made by dragging, by
//! typing or by the program itself (see `crate::explode`), played back and forth.

use super::NurbixApp;
use crate::explode::{apart, by_itself, offset, refresh, targets, trails};
use crate::i18n::{tf, tr};
use crate::model::{refresh_cache, Body};
use eframe::egui::{self, Rect, Stroke};
use nurbix_mesh::drawing::Blast;

#[derive(Default)]
pub(super) struct Exploding {
    /// By the steps, not evenly.
    pub steps: bool,
    /// How many of them are done: 2.5 in the middle of the third.
    pub at: f64,
    /// Playing: 1 apart, -1 together again.
    play: f64,
    /// The step looked at.
    pick: Option<usize>,
}

/// Steps in a second while playing.
const PACE: f64 = 0.9;

impl NurbixApp {
    /// Whether the view shows the steps.
    pub(super) fn exploding(&self) -> bool {
        self.explode_open && self.exploding.steps
    }

    /// Where the steps done so far have body `id`, from its place in the model.
    pub(super) fn blown(&self, id: u64) -> [f64; 3] {
        match self.exploding() {
            true => offset(&self.settings.drawing.exploded, id, self.exploding.at),
            false => [0.0; 3],
        }
    }

    pub(super) fn show_apart(&self, bodies: &mut [Body]) {
        if self.exploding() {
            apart(bodies, &self.settings.drawing.exploded, self.exploding.at);
        }
    }

    pub(super) fn toggle_explode(&mut self) {
        self.explode_open = !self.explode_open;
        self.explode = if self.explode_open { 0.5 } else { 0.0 };
        let n = self.settings.drawing.exploded.steps.len();
        self.exploding = Exploding {
            steps: n > 0,
            at: n as f64,
            ..Exploding::default()
        };
        self.upload_pending = true;
    }

    /// A step of its own for what is picked, which goes `by`, after those done; its number.
    pub(super) fn add_blast(&mut self, by: [f64; 3]) -> Option<usize> {
        let (bodies, comps) = targets(&self.bodies, &self.picked_bodies());
        if bodies.is_empty() && comps.is_empty() {
            self.status = tr("Pick the bodies or components that move first").into();
            return None;
        }
        let all = &mut self.settings.drawing.exploded;
        let k = (self.exploding.at.ceil() as usize).min(all.steps.len());
        let step = Blast {
            bodies,
            comps,
            by,
            ..Blast::default()
        };
        all.steps.insert(k, step);
        refresh(&self.bodies, all);
        (self.exploding.at, self.exploding.pick) = (k as f64 + 1.0, Some(k));
        self.upload_pending = true;
        Some(k)
    }

    /// The handles drag what is picked by `by`: the first time as a step of its own.
    pub(super) fn drag_blast(&mut self, by: [f64; 3], first: bool) {
        if first {
            self.add_blast(by);
        } else if let Some(k) = self.exploding.pick {
            if let Some(s) = self.settings.drawing.exploded.steps.get_mut(k) {
                s.by = by;
                self.upload_pending = true;
            }
        }
    }

    pub(super) fn explode_by_itself(&mut self) {
        refresh_cache(&self.bodies, &mut self.cache);
        let steps = by_itself(&self.bodies, &self.cache);
        if steps.is_empty() {
            self.status =
                tr("There is nothing to take apart: it takes two bodies or components").into();
            return;
        }
        self.status = tf!("Taken apart in {} steps", steps.len());
        self.exploding.at = steps.len() as f64;
        self.exploding.pick = None;
        self.settings.drawing.exploded.steps = steps;
        self.upload_pending = true;
    }

    /// The names of what a step moves.
    fn blast_names(&self, s: &Blast) -> String {
        let a = &self.bodies.assembly;
        let comps = s.comps.iter().filter_map(|c| a.comp(*c));
        let mut names: Vec<&str> = comps.map(|c| c.name.as_str()).collect();
        let bodies = self.bodies.iter().filter(|b| s.bodies.contains(&b.id));
        names.extend(bodies.map(|b| b.name.as_str()));
        match names.as_slice() {
            [] => tr("(nothing that is still there)").into(),
            [one] => (*one).into(),
            [one, two] => format!("{one}, {two}"),
            [one, rest @ ..] => tf!("{} and {} more", one, rest.len()),
        }
    }

    /// The Exploded view window.
    pub(super) fn explode_ui(&mut self, ctx: &egui::Context) {
        if !self.explode_open {
            return;
        }
        let before = (
            self.explode,
            self.explode_axes,
            self.exploding.at,
            self.exploding.steps,
        );
        self.play_on(ctx);
        let mut open = true;
        crate::ui::task_window(tr("Exploded view"))
            .open(&mut open)
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    ui.selectable_value(&mut self.exploding.steps, false, tr("Evenly"))
                        .on_hover_text(tr("all away from the middle, by one slider"));
                    ui.selectable_value(&mut self.exploding.steps, true, tr("In steps"))
                        .on_hover_text(tr("one after the other, as it is taken apart"));
                });
                ui.separator();
                match self.exploding.steps {
                    true => self.blasts_ui(ui),
                    false => self.evenly_ui(ui),
                }
                ui.weak(tr(
                    "For viewing only: the bodies keep their places in the model.",
                ));
            });
        let now = (
            self.explode,
            self.explode_axes,
            self.exploding.at,
            self.exploding.steps,
        );
        if now != before {
            self.upload_pending = true;
        }
        if !open {
            self.toggle_explode();
        }
    }

    fn evenly_ui(&mut self, ui: &mut egui::Ui) {
        ui.add(
            egui::Slider::new(&mut self.explode, 0.0..=3.0)
                .text(tr("apart"))
                .custom_formatter(|v, _| format!("{:.0} %", v * 100.0)),
        )
        .on_hover_text(tr(
            "how far each body moves out from the middle, as a share of its distance from it",
        ));
        ui.horizontal_wrapped(|ui| {
            ui.label(tr("Along"));
            ui.checkbox(&mut self.explode_axes[0], "X");
            ui.checkbox(&mut self.explode_axes[1], "Y");
            ui.checkbox(&mut self.explode_axes[2], "Z");
        });
    }

    fn play_on(&mut self, ctx: &egui::Context) {
        if self.exploding.play == 0.0 || !self.exploding.steps {
            return;
        }
        let n = self.settings.drawing.exploded.steps.len() as f64;
        let dt = ctx.input(|i| i.stable_dt).min(0.1) as f64;
        self.exploding.at = (self.exploding.at + self.exploding.play * dt * PACE).clamp(0.0, n);
        if self.exploding.at == 0.0 || self.exploding.at == n {
            self.exploding.play = 0.0;
        }
        ctx.request_repaint();
    }

    fn blasts_ui(&mut self, ui: &mut egui::Ui) {
        let n = self.settings.drawing.exploded.steps.len();
        self.exploding.at = self.exploding.at.min(n as f64);
        ui.horizontal_wrapped(|ui| {
            let r = ui.button(tr("Take apart by itself"));
            if r.on_hover_text(tr(
                "screws the way they are screwed out, the rest along what holds it, each clear of the others; takes the place of the steps there are",
            ))
            .clicked()
            {
                self.explode_by_itself();
            }
            let can = !self.picked_bodies().is_empty();
            let r = ui.add_enabled(can, egui::Button::new(tr("Add a step")));
            if r.on_hover_text(tr("for what is picked; or drag one of the arrows on it")).clicked() {
                let far = self.step_length();
                self.add_blast([0.0, 0.0, far]);
            }
        });
        if n == 0 {
            ui.label(tr(
                "Pick bodies or components and drag an arrow: each drag is a step.",
            ));
            return;
        }
        ui.horizontal(|ui| {
            let (at, play) = (self.exploding.at, self.exploding.play);
            let mut key = |run: f64, help: &str| {
                let r = crate::ui::play_button(ui, run < 0.0, play == run);
                r.on_hover_text(help).clicked()
            };
            if key(-1.0, tr("Put together")) && at > 0.0 {
                self.exploding.play = if play < 0.0 { 0.0 } else { -1.0 };
            }
            if key(1.0, tr("Take apart")) {
                if at >= n as f64 {
                    self.exploding.at = 0.0;
                }
                self.exploding.play = if play > 0.0 { 0.0 } else { 1.0 };
            }
            let slider = egui::Slider::new(&mut self.exploding.at, 0.0..=n as f64)
                .custom_formatter(|v, _| format!("{v:.1}"));
            if ui.add(slider).changed() {
                self.exploding.play = 0.0;
            }
        });
        let steps = self.settings.drawing.exploded.steps.clone();
        let mut picked = None;
        egui::ScrollArea::vertical()
            .max_height(220.0)
            .show(ui, |ui| {
                for (k, s) in steps.iter().enumerate() {
                    let far = s.by.iter().map(|x| x * x).sum::<f64>().sqrt();
                    let text = format!(
                        "{}.  {}   {}",
                        k + 1,
                        self.blast_names(s),
                        crate::units::length(far)
                    );
                    let on = self.exploding.pick == Some(k);
                    if ui
                        .push_id(k, |ui| ui.selectable_label(on, text))
                        .inner
                        .clicked()
                    {
                        picked = Some(k);
                    }
                }
            });
        if let Some(k) = picked {
            self.exploding.pick = Some(k);
            (self.exploding.at, self.exploding.play) = (k as f64 + 1.0, 0.0);
            let s = &steps[k];
            let its = s.bodies.iter().chain(s.within.iter().flatten());
            let its: Vec<u64> = its.copied().collect();
            self.pick_bodies(&its);
        }
        if let Some(k) = self.exploding.pick.filter(|k| *k < n) {
            self.blast_ui(ui, k, n);
        }
        let all = &mut self.settings.drawing.exploded;
        ui.checkbox(&mut all.trails, tr("Lines from where they were"));
    }

    /// The chosen step: how far it goes, its place among the others.
    fn blast_ui(&mut self, ui: &mut egui::Ui, k: usize, n: usize) {
        ui.separator();
        let steps = &mut self.settings.drawing.exploded.steps;
        ui.horizontal(|ui| {
            for (name, v) in ["X", "Y", "Z"].iter().zip(&mut steps[k].by) {
                ui.label(format!("Δ{name}"));
                if ui.add(crate::units::len(v).speed(0.2)).changed() {
                    self.upload_pending = true;
                }
            }
        });
        let mut to = None;
        ui.horizontal_wrapped(|ui| {
            if ui
                .add_enabled(k > 0, egui::Button::new(tr("Earlier")))
                .clicked()
            {
                to = Some(k - 1);
            }
            if ui
                .add_enabled(k + 1 < n, egui::Button::new(tr("Later")))
                .clicked()
            {
                to = Some(k + 1);
            }
            if ui.button(tr("Delete")).clicked() {
                steps.remove(k);
                self.exploding.pick = None;
                self.upload_pending = true;
            }
        });
        if let Some(to) = to {
            self.settings.drawing.exploded.steps.swap(k, to);
            self.exploding.pick = Some(to);
            self.exploding.at = to as f64 + 1.0;
            self.upload_pending = true;
        }
    }

    /// A round length to begin a step with: a fifth of the model's size.
    fn step_length(&self) -> f64 {
        let size = crate::model::world_bounds(&self.bodies, &self.cache, false);
        let size = size.map_or(100.0, |(lo, hi)| (hi - lo).length());
        let unit = 10f64.powf((0.2 * size).max(1e-6).log10().floor());
        ((0.2 * size / unit).round() * unit).max(unit)
    }

    /// The lines from where things were, over the view.
    pub(super) fn trails_ui(&self, ui: &egui::Ui, rect: Rect) {
        let all = &self.settings.drawing.exploded;
        let at = match self.film_apart() {
            Some(t) => t,
            None if self.exploding() => self.exploding.at,
            None => return,
        };
        if !all.trails {
            return;
        }
        let color = crate::ui::palette(ui.ctx()).text.gamma_multiply(0.7);
        let painter = ui.painter_at(rect);
        for [a, b] in trails(&self.bodies, &self.cache, all, at) {
            if let (Some(a), Some(b)) = (self.on_screen(rect, a), self.on_screen(rect, b)) {
                let dashes = [7.0, 4.0, 1.5, 4.0];
                let line = egui::Shape::dashed_line_with_offset(
                    &[a, b],
                    Stroke::new(1.2f32, color),
                    &[dashes[0], dashes[2]],
                    &[dashes[1], dashes[3]],
                    0.0,
                );
                painter.extend(line);
            }
        }
    }

    /// A box with its gasket, a lid, four screws and a bearing, taken apart by itself; or the
    /// drawing of that.
    pub(super) fn demo_apart(&mut self, sheet: bool) {
        use crate::fastener::{Fastener, FastenerKind};
        use crate::model::Geometry;
        use nurbix_mesh::csg::BoolOp;
        let block = |sx, sy, sz| Geometry::Box { sx, sy, sz };
        let round = |r, h| Geometry::Cylinder { r, h };
        let last = |app: &Self| app.bodies.last().map_or(0, |b| b.id);
        let outer = self.add(block(140.0, 90.0, 50.0), [0.0; 3]);
        let inner = self.add(block(108.0, 58.0, 44.0), [16.0, 16.0, 6.0]);
        self.combine(outer, inner, BoolOp::Subtract);
        let housing = last(self);
        let plate = self.add(block(140.0, 90.0, 2.0), [0.0, 0.0, 50.0]);
        let inner = self.add(block(108.0, 58.0, 4.0), [16.0, 16.0, 49.0]);
        self.combine(plate, inner, BoolOp::Subtract);
        let gasket = last(self);
        let lid = self.add(block(140.0, 90.0, 10.0), [0.0, 0.0, 52.0]);
        let hole = self.add(round(20.0, 20.0), [70.0, 45.0, 48.0]);
        self.combine(lid, hole, BoolOp::Subtract);
        let lid = last(self);
        let ring = self.add(round(20.0, 14.0), [70.0, 45.0, 52.0]);
        let bore = self.add(round(11.0, 20.0), [70.0, 45.0, 50.0]);
        self.combine(ring, bore, BoolOp::Subtract);
        let ring = last(self);
        let screw = Fastener::new(FastenerKind::SocketScrew, "M6", 25.0);
        let screw = self.add(Geometry::Fastener(screw), [8.0, 8.0, 62.0]);
        for (id, name, color) in [
            (housing, "Housing", [0.55, 0.62, 0.72]),
            (gasket, "Gasket", [0.75, 0.30, 0.25]),
            (lid, "Lid", [0.70, 0.74, 0.80]),
            (ring, "Bush", [0.85, 0.68, 0.30]),
            (screw, "Screw", [0.45, 0.47, 0.50]),
        ] {
            self.rename(id, tr(name).into());
            if let Some(b) = self.bodies.iter_mut().find(|b| b.id == id) {
                b.color = color;
            }
        }
        self.pick_bodies(&[screw]);
        self.make_component();
        let one = self.bodies.assembly.comps.last().map_or(0, |c| c.id);
        for (x, y) in [(124.0, 0.0), (0.0, 74.0), (124.0, 74.0)] {
            let step = nurbix_brep::Xform::translation(nurbix_nurbs::Vec3::new(x, y, 0.0));
            if let Some(at) = self.bodies.assembly.comp(one).map(|c| c.at) {
                self.insert_like(one, at.then(&step));
            }
        }
        self.settle_components();
        self.toggle_explode();
        self.exploding.steps = true;
        self.explode_by_itself();
        self.camera.set_view(40.0, 22.0);
        if sheet {
            self.toggle_explode();
            let s = &mut self.settings.drawing.sheets[0];
            (s.exploded, s.bare) = (true, true);
            self.drawing_open = true;
        }
        self.fit_view();
    }
}
