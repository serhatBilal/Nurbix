//! What a 3D mouse does in the program (see [`crate::puck`]): the view, its buttons and its
//! line in the settings.

use super::palette::{self, Cmd};
use super::{pick_hit, world_bounds, NurbixApp};
use crate::i18n::tr;
use eframe::egui::{self, Key};
use nurbix_nurbs::Vec3;

/// The key of the keyboard that some buttons stand for.
fn key_of(button: u8) -> Option<Key> {
    match button {
        23 => Some(Key::Escape),
        36 => Some(Key::Enter),
        37 => Some(Key::Delete),
        _ => None,
    }
}

impl NurbixApp {
    /// The model follows the cap: moved with it, larger as it is drawn near, turned with it.
    pub(super) fn puck_moves(&mut self, ui: &egui::Ui, rect: egui::Rect) {
        let Some(m) = crate::puck::step(ui.ctx()) else {
            self.puck_about = None;
            return;
        };
        self.view_turn = None;
        let high = rect.height().max(1.0) as f64;
        self.camera.pan(m.slide[0] * high, -m.slide[1] * high, high);
        self.camera.nearer(m.slide[2]);
        if m.turn == [0.0; 3] {
            return;
        }
        let about = self.puck_about.unwrap_or_else(|| self.middle_seen());
        self.puck_about = Some(about);
        self.camera.turn_about(about, |c| {
            if crate::puck::choice().level {
                c.turn_level(m.turn[1], m.turn[0]);
            } else {
                let (f, r, u) = c.basis();
                c.turn_model(r * m.turn[0] + u * m.turn[1] - f * m.turn[2]);
            }
        });
    }

    /// What a turn goes about: the middle of the model while all of it is in the view, else the
    /// surface in the middle of the view.
    fn middle_seen(&self) -> Vec3 {
        let shown = self.shown_bodies();
        if let Some((lo, hi)) = world_bounds(&shown, &self.cache, false) {
            let seen = |k: usize| {
                let at = |bit: usize, lo: f64, hi: f64| if k & bit == 0 { lo } else { hi };
                let p = Vec3::new(at(1, lo.x, hi.x), at(2, lo.y, hi.y), at(4, lo.z, hi.z));
                let q = self.camera.project(p, self.view_aspect, 1.0);
                q.is_some_and(|q| {
                    (0.0..self.view_aspect).contains(&q[0]) && (0.0..1.0).contains(&q[1])
                })
            };
            if (0..8).all(seen) {
                return (lo + hi) * 0.5;
            }
        }
        let (o, dir) = self.camera.ray(0.0, 0.0, self.view_aspect);
        pick_hit(&shown, &self.cache, o, dir).map_or(self.camera.target, |(_, at)| at)
    }

    /// The buttons pressed since the last frame.
    pub(super) fn puck_buttons(&mut self, ctx: &egui::Context) {
        let front = |e: &egui::Event| matches!(e, egui::Event::WindowFocused(true));
        if ctx.input(|i| i.events.iter().any(front)) {
            crate::puck::look();
        }
        // (a line of the shortcuts takes them itself)
        if crate::keys::waiting() {
            return;
        }
        let pressed = crate::puck::take_pressed();
        if !crate::puck::heard(ctx) {
            return;
        }
        for n in pressed {
            let key = key_of(n).filter(|_| crate::puck::given(n).is_none());
            if let Some(key) = key {
                ctx.input_mut(|i| {
                    for pressed in [true, false] {
                        i.events.push(egui::Event::Key {
                            key,
                            physical_key: None,
                            pressed,
                            repeat: false,
                            modifiers: egui::Modifiers::NONE,
                        });
                    }
                });
                continue;
            }
            let Some(c) = palette::cmd_of_button(n) else {
                continue;
            };
            let drawing = self.sketch.is_some() && !matches!(c, Cmd::Undo | Cmd::Redo);
            if drawing || self.halo.is_some() {
                continue;
            }
            match c {
                Cmd::Delete => self.delete_picked(),
                Cmd::NextProject => self.turn_tabs(true),
                Cmd::PreviousProject => self.turn_tabs(false),
                c => self.run_cmd(c),
            }
        }
    }
}

/// Its line in the settings.
pub(super) fn settings(ui: &mut egui::Ui) {
    let was = crate::puck::choice();
    let mut c = was;
    ui.vertical(|ui| {
        let text = if crate::puck::found() {
            tr("connected")
        } else {
            tr("none found")
        };
        let said = ui.label(text);
        if cfg!(target_os = "linux") {
            said.on_hover_text(tr("on Linux it needs the spacenavd service"));
        }
        ui.horizontal(|ui| {
            ui.label(tr("Speed"));
            ui.add(
                egui::Slider::new(&mut c.speed, 0.1..=5.0)
                    .logarithmic(true)
                    .max_decimals(1),
            );
        });
        ui.checkbox(&mut c.level, tr("Keep the horizon level"));
        ui.checkbox(&mut c.view, tr("Move the view, not the model"));
        ui.small(tr(
            "Its buttons are given to commands in Help ▸ Keyboard shortcuts",
        ));
    });
    if c != was {
        crate::puck::choose(c);
    }
}
