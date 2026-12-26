//! The Rules window (Analysis ▸ Rules…): the conditions the project has to meet, what becomes
//! of them as the model is now, and where the thinnest wall or the narrowest gap is. The rules
//! are looked at in the background whenever the model has changed.

use super::*;
use crate::rules::{self, Known, Rule, Told, Verdict, MEASURES};
use crate::ui::icons::Icon;

#[derive(Default)]
pub(super) struct RulesTool {
    pub open: bool,
    /// What became of the rules, and of what state of the model (`rules_key`).
    told: Option<(u64, Vec<Told>)>,
    job: Option<std::sync::mpsc::Receiver<(u64, Vec<Told>, Known)>>,
    known: Known,
    /// The rule whose measurements are shown in the view (none: all that are broken).
    pick: Option<usize>,
}

/// Rules to begin with: (name, condition with `{}` for the body, advice).
pub(crate) const READY: [(&str, &str, &str); 6] = [
    (
        "3D printing: walls",
        "wall({}) >= 1.2",
        "Thicken the wall: at least three lines of a 0.4 mm nozzle",
    ),
    (
        "3D printing: holes",
        "hole({}) >= 2",
        "Make the hole larger, or drill it after printing",
    ),
    (
        "Injection moulding: walls",
        "1 <= wall({}) <= 4",
        "Keep the walls between 1 and 4 mm",
    ),
    (
        "Machining: smallest drill",
        "hole({}) >= 1.5",
        "Use a larger drill",
    ),
    (
        "Weight",
        "mass({}) <= 500",
        "Take material away, or choose a lighter one",
    ),
    (
        "Room on the machine",
        "size_x({}) <= 220 and size_y({}) <= 220 and size_z({}) <= 250",
        "It does not fit the machine: turn it or split it",
    ),
];

impl NurbixApp {
    /// What the rules' outcome depends on.
    fn rules_key(&self) -> u64 {
        use std::hash::{Hash, Hasher};
        let mut h = std::collections::hash_map::DefaultHasher::new();
        self.bodies_fingerprint().hash(&mut h);
        for b in self.bodies.iter().filter(|b| b.visible) {
            (&b.name, b.density.to_bits()).hash(&mut h);
        }
        for c in &self.bodies.assembly.comps {
            c.name.hash(&mut h);
        }
        for r in &self.settings.rules {
            r.holds.hash(&mut h);
        }
        self.settings.effective_parameters().hash(&mut h);
        h.finish()
    }

    /// Looks at the rules again when the model is another and at rest.
    pub(super) fn rules_tick(&mut self, ctx: &egui::Context) {
        use std::sync::mpsc::TryRecvError;
        if let Some(rx) = &self.rules.job {
            match rx.try_recv() {
                Ok((key, told, known)) => {
                    self.rules.told = Some((key, told));
                    self.rules.known = known;
                    self.rules.job = None;
                    ctx.request_repaint();
                }
                Err(TryRecvError::Empty) => {
                    ctx.request_repaint_after(std::time::Duration::from_millis(100));
                    return;
                }
                Err(TryRecvError::Disconnected) => {
                    // (a rule that brought the looking down is not looked at again as it is)
                    let e = Verdict::Unknown(tr("it could not be worked out").into());
                    let one = Told {
                        verdict: e,
                        seen: Vec::new(),
                        spans: Vec::new(),
                    };
                    let n = self.settings.rules.len();
                    self.rules.told = Some((self.rules_key(), vec![one; n]));
                    self.rules.job = None;
                }
            }
        }
        if self.settings.rules.is_empty() {
            self.rules.told = None;
            return;
        }
        if ctx.input(|i| i.pointer.any_down()) || !self.cache.holds(&self.bodies) {
            return;
        }
        let key = self.rules_key();
        if self.rules.told.as_ref().is_some_and(|t| t.0 == key) {
            return;
        }
        let (tx, rx) = std::sync::mpsc::channel();
        let (bodies, cache) = self.model_copy();
        let settings = self.settings.clone();
        let mut known = std::mem::take(&mut self.rules.known);
        std::thread::spawn(move || {
            let told = rules::look(&bodies, &settings, &cache, &mut known);
            let _ = tx.send((key, told, known));
        });
        self.rules.job = Some(rx);
        ctx.request_repaint_after(std::time::Duration::from_millis(100));
    }

    /// The rules that do not hold: (broken, not told).
    fn rules_count(&self) -> (usize, usize) {
        let told = self.rules.told.iter().flat_map(|t| &t.1);
        told.fold((0, 0), |(b, u), t| match t.verdict {
            Verdict::Holds => (b, u),
            Verdict::Broken => (b + 1, u),
            Verdict::Unknown(_) => (b, u + 1),
        })
    }

    /// In the status bar: how many rules are broken; a click opens the window.
    pub(super) fn rules_status(&mut self, ui: &mut egui::Ui) {
        let (broken, unknown) = self.rules_count();
        let (text, color) = match (broken, unknown) {
            (0, 0) => return,
            (0, n) => (
                tf!("Rules that cannot be told: {}", n),
                ui.visuals().warn_fg_color,
            ),
            (n, _) => (tf!("Broken rules: {}", n), ui.visuals().error_fg_color),
        };
        let text = egui::RichText::new(text).color(color);
        if ui.add(egui::Button::new(text).frame(false)).clicked() {
            self.rules.open = true;
        }
    }

    /// The name a rule has for the picked body (that of its component, if it is in one), or for
    /// the first there is.
    fn rules_body(&self) -> String {
        let picked = self.bodies.iter().find(|b| Some(b.id) == self.selected);
        let b = picked.or_else(|| self.bodies.iter().find(|b| b.visible));
        let Some(b) = b else {
            return tr("Body").into();
        };
        match b.unit().and_then(|u| self.bodies.assembly.comp(u)) {
            Some(c) => c.name.clone(),
            None => b.name.clone(),
        }
    }

    pub(super) fn rules_ui(&mut self, ctx: &egui::Context) {
        if !self.rules.open {
            return;
        }
        let mut open = true;
        let (mut gone, mut new, mut changed) = (None, None, false);
        let body = format!("\"{}\"", self.rules_body());
        let told = self.rules.told.take();
        let working = self.rules.job.is_some();
        crate::ui::task_window(tr("Rules"))
            .open(&mut open)
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    ui.menu_button(tr("+ Rule"), |ui| {
                        if ui.button(tr("Empty")).clicked() {
                            new = Some(Rule {
                                name: tf!("Rule {}", self.settings.rules.len() + 1),
                                holds: format!("wall({body}) >= 1"),
                                ..Default::default()
                            });
                            ui.close();
                        }
                        ui.separator();
                        for (name, holds, advice) in READY {
                            let holds = holds.replace("{}", &body);
                            if ui.button(tr(name)).on_hover_text(&holds).clicked() {
                                new = Some(Rule {
                                    name: tr(name).into(),
                                    holds,
                                    advice: tr(advice).into(),
                                    mild: false,
                                });
                                ui.close();
                            }
                        }
                    });
                    if working {
                        ui.spinner();
                    }
                });
                if self.settings.rules.is_empty() {
                    ui.add_space(4.0);
                    ui.weak(tr(
                        "What the part has to meet, watched while you work: a least wall, a \
                         weight, room between two bodies, or any condition of the parameters.",
                    ));
                }
                for (k, r) in self.settings.rules.iter_mut().enumerate() {
                    ui.separator();
                    let t = told.as_ref().and_then(|t| t.1.get(k));
                    ui.push_id(k, |ui| {
                        ui.horizontal(|ui| {
                            let (icon, color, hint) = match t.map(|t| &t.verdict) {
                                Some(Verdict::Holds) => {
                                    (Icon::Check, Color32::from_rgb(60, 170, 90), tr("It holds"))
                                }
                                Some(Verdict::Broken) if r.mild => {
                                    (Icon::Cross, ui.visuals().warn_fg_color, tr("It is broken"))
                                }
                                Some(Verdict::Broken) => {
                                    (Icon::Cross, ui.visuals().error_fg_color, tr("It is broken"))
                                }
                                _ => (Icon::Help, ui.visuals().weak_text_color(), tr("Not known")),
                            };
                            let (at, resp) =
                                ui.allocate_exact_size(egui::vec2(18.0, 18.0), Sense::hover());
                            crate::ui::icons::paint(ui.painter(), at, icon, color);
                            resp.on_hover_text(hint);
                            let right = egui::Layout::right_to_left(egui::Align::Center);
                            ui.with_layout(right, |ui| {
                                if ui.small_button("×").on_hover_text(tr("Delete")).clicked() {
                                    gone = Some(k);
                                }
                                let shown = self.rules.pick == Some(k);
                                let any = t.is_some_and(|t| !t.spans.is_empty());
                                if ui
                                    .add_enabled(any, egui::Button::selectable(shown, "◎"))
                                    .on_hover_text(tr("show in the view where it was measured"))
                                    .clicked()
                                {
                                    self.rules.pick = (!shown).then_some(k);
                                }
                                let name = egui::TextEdit::singleline(&mut r.name);
                                let name = name.desired_width(f32::INFINITY);
                                changed |= ui.add(name).changed();
                            });
                        });
                        ui.horizontal(|ui| {
                            let right = egui::Layout::right_to_left(egui::Align::Center);
                            ui.with_layout(right, |ui| {
                            ui.menu_button("ƒ", |ui| {
                                ui.weak(tr("measure, for the picked body:"));
                                for (what, takes, says) in MEASURES {
                                    let of = match takes {
                                        0 => String::new(),
                                        1 => body.clone(),
                                        _ => format!("{body}, \"…\""),
                                    };
                                    let call = format!("{what}({of})");
                                    if ui.button(&call).on_hover_text(tr(says)).clicked() {
                                        if !r.holds.is_empty() && !r.holds.ends_with(' ') {
                                            r.holds.push(' ');
                                        }
                                        r.holds += &call;
                                        changed = true;
                                        ui.close();
                                    }
                                }
                            });
                                let holds = egui::TextEdit::singleline(&mut r.holds)
                                    .font(egui::TextStyle::Monospace)
                                    .desired_width(f32::INFINITY);
                                changed |= ui.add(holds).changed();
                            });
                        });
                        match t {
                            Some(t) => {
                                if let Verdict::Unknown(e) = &t.verdict {
                                    ui.colored_label(ui.visuals().warn_fg_color, crate::i18n::tr_said(e));
                                } else if !t.seen.is_empty() {
                                    ui.weak(t.seen_text());
                                }
                                if t.verdict == Verdict::Broken && !r.advice.trim().is_empty() {
                                    ui.label(r.advice.trim());
                                }
                            }
                            None => {
                                ui.weak("…");
                            }
                        }
                        ui.collapsing(tr("What to do when it is broken"), |ui| {
                            changed |= ui
                                .add(
                                    egui::TextEdit::multiline(&mut r.advice)
                                        .desired_rows(2)
                                        .desired_width(f32::INFINITY),
                                )
                                .changed();
                            changed |= ui
                                .checkbox(&mut r.mild, tr("only a warning"))
                                .on_hover_text(tr(
                                    "members of a family that break the other rules are not written",
                                ))
                                .changed();
                        });
                    });
                }
            });
        self.rules.told = told;
        if let Some(k) = gone {
            self.settings.rules.remove(k);
            if let Some((_, t)) = self.rules.told.as_mut().filter(|t| k < t.1.len()) {
                t.remove(k);
            }
            self.rules.pick = None;
            changed = true;
        }
        if let Some(r) = new {
            self.settings.rules.push(r);
            changed = true;
        }
        if changed {
            self.dirty = true;
            self.edit_started = true;
        }
        self.rules.open = open;
    }

    /// Bodies renamed since `before` keep their names in the rules.
    pub(super) fn rules_follow_names(&mut self, before: &Model) {
        if self.settings.rules.is_empty() || before.len() != self.bodies.len() {
            return;
        }
        let renamed: Vec<(String, String)> = before
            .iter()
            .zip(self.bodies.iter())
            .filter(|(a, b)| a.id == b.id && a.name != b.name)
            .map(|(a, b)| (a.name.clone(), b.name.clone()))
            .collect();
        for (old, new) in renamed {
            // (while another still has the old name, that is the one meant)
            if self.bodies.iter().all(|b| b.name != old) {
                rules::rename_body(&mut self.settings.rules, &old, &new);
            }
        }
    }

    /// In the view: where the broken rules (or the one picked) were measured.
    pub(super) fn rules_overlay(&self, ui: &egui::Ui, rect: egui::Rect) {
        let Some((key, told)) = self.rules.told.as_ref().filter(|_| self.rules.open) else {
            return;
        };
        if *key != self.rules_key() {
            return;
        }
        let painter = ui.painter_at(rect);
        let proj = |v: nurbix_nurbs::Vec3| {
            self.camera
                .project(v, rect.width() as f64, rect.height() as f64)
                .map(|p| Pos2::new(rect.left() + p[0] as f32, rect.top() + p[1] as f32))
        };
        for (k, t) in told.iter().enumerate() {
            let wanted = match self.rules.pick {
                Some(p) => p == k,
                None => t.verdict == Verdict::Broken,
            };
            if !wanted {
                continue;
            }
            let bad = t.verdict == Verdict::Broken;
            let col = if bad {
                Color32::from_rgb(255, 96, 80)
            } else {
                Color32::from_rgb(110, 220, 140)
            };
            for s in &t.spans {
                let (Some(a), Some(b)) = (proj(s.from), proj(s.to)) else {
                    continue;
                };
                painter.line_segment([a, b], Stroke::new(2.0_f32, col));
                for p in [a, b] {
                    painter.circle_filled(p, 3.5, col);
                }
                let mid = a + (b - a) * 0.5;
                painter.circle_stroke(
                    mid,
                    14.0_f32.max(a.distance(b) * 0.5 + 6.0),
                    Stroke::new(1.5_f32, col),
                );
                let text = crate::units::length(s.length);
                let font = egui::FontId::proportional(13.0);
                let galley = painter.layout_no_wrap(text, font, col);
                let at = mid - egui::vec2(0.0, 20.0_f32.max(a.distance(b) * 0.5 + 12.0));
                let r = egui::Align2::CENTER_BOTTOM
                    .anchor_size(at, galley.size())
                    .expand(4.0);
                painter.rect_filled(r, 4.0, Color32::from_black_alpha(190));
                painter.galley(r.shrink(4.0).min, galley, col);
            }
        }
    }
}
