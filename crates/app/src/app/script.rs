//! `NURBIX_POINTER`: the mouse and the keyboard played before a screenshot is taken, one step
//! a frame, so that what is done by dragging can be looked at and checked. Steps are parted by
//! `;`: `at X Y` (points), `down`, `up`, `rdown`, `rup`, `wheel -300` (points, down the page), `key T`, `press T` / `release T`, `hold ctrl` / `hold shift`,
//! `free` (the modifiers let go), `type some text`, `drop PATH` (a file let go over the window), `copy`, `cut`, `paste`,
//! `rest 1.5` (seconds), `now` (the picture
//! even while work goes on in the background), `wait`.

use eframe::egui::{
    pos2, vec2, Event, Key, Modifiers, MouseWheelSource, MouseWheelUnit, PointerButton, Pos2,
    RawInput, TouchPhase,
};
use std::collections::VecDeque;

#[derive(Default)]
pub(super) struct Script {
    steps: VecDeque<String>,
    at: Pos2,
    mods: Modifiers,
    /// Frames since the last step: what it set off is drawn before the picture.
    rest: u32,
    until: Option<std::time::Instant>,
    /// Work in the background is not waited for.
    pub now: bool,
}

/// A file let go over the window.
#[derive(Debug)]
struct Dropped(std::path::PathBuf);

impl eframe::egui::DroppedFile for Dropped {
    fn path(&self) -> &std::path::Path {
        &self.0
    }

    #[cfg(not(target_arch = "wasm32"))]
    fn bytes(&self) -> Result<Vec<u8>, String> {
        std::fs::read(&self.0).map_err(|e| e.to_string())
    }
}

impl Script {
    pub fn from_env() -> Script {
        let text = std::env::var("NURBIX_POINTER").unwrap_or_default();
        Script {
            steps: text
                .split(';')
                .map(|s| s.trim().to_string())
                .filter(|s| !s.is_empty())
                .collect(),
            ..Default::default()
        }
    }

    pub fn done(&self) -> bool {
        self.steps.is_empty() && (self.rest > 4 || self.at == Pos2::ZERO)
    }

    /// The next step put among the frame's events.
    pub fn play(&mut self, raw: &mut RawInput) {
        if self.until.is_some_and(|t| std::time::Instant::now() < t) {
            return;
        }
        let Some(step) = self.steps.pop_front() else {
            self.rest += 1;
            return;
        };
        let mut words = step.split_whitespace();
        let button = |button, pressed| Event::PointerButton {
            pos: self.at,
            button,
            pressed,
            modifiers: self.mods,
        };
        match words.next().unwrap_or_default() {
            "at" => {
                let mut n = || words.next().and_then(|v| v.parse().ok()).unwrap_or(0.0);
                self.at = pos2(n(), n());
                raw.events.push(Event::PointerMoved(self.at));
            }
            "down" => raw.events.push(button(PointerButton::Primary, true)),
            "up" => raw.events.push(button(PointerButton::Primary, false)),
            "rdown" => raw.events.push(button(PointerButton::Secondary, true)),
            "rup" => raw.events.push(button(PointerButton::Secondary, false)),
            "wheel" => {
                let by = words.next().and_then(|v| v.parse().ok()).unwrap_or(0.0);
                raw.events.push(Event::MouseWheel {
                    unit: MouseWheelUnit::Point,
                    delta: vec2(0.0, by),
                    phase: TouchPhase::Move,
                    source: MouseWheelSource::Wheel,
                    modifiers: self.mods,
                });
            }
            "hold" => {
                self.mods |= match words.next() {
                    Some("shift") => Modifiers::SHIFT,
                    _ => Modifiers::CTRL | Modifiers::COMMAND,
                };
                raw.events.push(Event::ModifiersChanged(self.mods));
            }
            "type" => raw
                .events
                .push(Event::Text(words.collect::<Vec<_>>().join(" "))),
            "drop" => raw.dropped_files.push(std::sync::Arc::new(Dropped(
                words.collect::<Vec<_>>().join(" ").into(),
            ))),
            // (between the program's own projects: the person's clipboard is left alone)
            "copy" => raw.events.push(Event::Copy),
            "cut" => raw.events.push(Event::Cut),
            "paste" => raw.events.push(Event::Paste(super::copying::last())),
            "rest" => {
                let secs = words.next().and_then(|v| v.parse().ok()).unwrap_or(1.0);
                self.until =
                    Some(std::time::Instant::now() + std::time::Duration::from_secs_f64(secs));
            }
            "now" => self.now = true,
            "free" => {
                self.mods = Modifiers::NONE;
                raw.events.push(Event::ModifiersChanged(self.mods));
            }
            "press" | "release" => {
                if let Some(key) = words.next().and_then(Key::from_name) {
                    raw.events.push(Event::Key {
                        key,
                        physical_key: None,
                        pressed: step.starts_with("press"),
                        repeat: false,
                        modifiers: self.mods,
                    });
                }
            }
            "key" => {
                if let Some(key) = words.next().and_then(Key::from_name) {
                    for pressed in [true, false] {
                        raw.events.push(Event::Key {
                            key,
                            physical_key: None,
                            pressed,
                            repeat: false,
                            modifiers: self.mods,
                        });
                    }
                }
            }
            _ => {}
        }
    }
}
