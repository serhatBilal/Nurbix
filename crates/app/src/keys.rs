//! The keyboard shortcuts: every command of the menus and every tool of the sketcher can be
//! given keys of its own (Help ▸ Keyboard shortcuts). What differs from the keys the program
//! comes with is kept in the preferences under "keys"; an empty text there is a command whose
//! keys were taken away.

use eframe::egui::{self, Key, Modifiers};
use std::collections::BTreeMap;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::RwLock;

/// A key with the modifiers held.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct Keys {
    /// Ctrl, or Cmd on a Mac.
    pub ctrl: bool,
    pub shift: bool,
    pub alt: bool,
    pub key: Key,
}

impl Keys {
    pub const fn plain(key: Key) -> Keys {
        Keys {
            ctrl: false,
            shift: false,
            alt: false,
            key,
        }
    }

    pub fn new(key: Key, m: Modifiers) -> Keys {
        Keys {
            ctrl: m.command || m.ctrl,
            shift: m.shift,
            alt: m.alt,
            key,
        }
    }

    /// "Ctrl+Shift+Z", "Del", "F2", "0".
    pub fn parse(text: &str) -> Option<Keys> {
        let mut k = Keys::plain(Key::A);
        let mut rest = text.trim();
        // (the key itself may be "+")
        while let Some((head, tail)) = rest
            .split_once('+')
            .filter(|(h, t)| !h.is_empty() && !t.is_empty())
        {
            match head.trim() {
                "Ctrl" => k.ctrl = true,
                "Shift" => k.shift = true,
                "Alt" => k.alt = true,
                _ => return None,
            }
            rest = tail.trim();
        }
        k.key = match rest {
            "Del" => Key::Delete,
            "+" => Key::Plus,
            name => Key::from_name(name)?,
        };
        Some(k)
    }

    /// As kept in the preferences: [`Keys::parse`] reads it back.
    pub fn text(self) -> String {
        self.written("Ctrl")
    }

    /// As shown: a Mac's command key by its own name.
    pub fn shown(self) -> String {
        self.written(if cfg!(target_os = "macos") {
            "Cmd"
        } else {
            "Ctrl"
        })
    }

    fn written(self, ctrl: &str) -> String {
        let mut out = String::new();
        for (on, name) in [(self.ctrl, ctrl), (self.shift, "Shift"), (self.alt, "Alt")] {
            if on {
                out.push_str(name);
                out.push('+');
            }
        }
        out.push_str(match self.key {
            Key::Delete => "Del",
            k => k.name(),
        });
        out
    }

    /// Why these keys cannot be given to a command (they have a use of their own everywhere).
    pub fn taken_by_the_program(self) -> Option<&'static str> {
        let only_ctrl = self.ctrl && !self.shift && !self.alt;
        match self.key {
            // (with Ctrl the tab key goes to another project)
            Key::Tab if self.ctrl => None,
            Key::Escape | Key::Enter | Key::Tab => Some("Esc, Enter and Tab end, accept and go on"),
            Key::ArrowUp | Key::ArrowDown | Key::ArrowLeft | Key::ArrowRight => {
                Some("the arrow keys move in lists and fields")
            }
            Key::C | Key::X | Key::V if self.ctrl && !self.alt => {
                Some("these keys copy, cut and paste")
            }
            Key::A if only_ctrl => Some("these keys pick all of a text"),
            Key::K if only_ctrl => Some("these keys open the command search"),
            _ => None,
        }
    }
}

/// What was changed: the action's name and its keys, none where they were taken away.
static CHANGED: RwLock<BTreeMap<String, Option<Keys>>> = RwLock::new(BTreeMap::new());

/// New keys are being waited for: the ones pressed run nothing.
static WAITING: AtomicBool = AtomicBool::new(false);

pub fn waiting() -> bool {
    WAITING.load(Ordering::Relaxed)
}

pub fn set_waiting(on: bool) {
    WAITING.store(on, Ordering::Relaxed);
}

fn read(v: &serde_json::Value) -> BTreeMap<String, Option<Keys>> {
    let Some(all) = v.as_object() else {
        return BTreeMap::new();
    };
    all.iter()
        .filter_map(|(id, k)| {
            let k = k.as_str()?;
            if k.is_empty() {
                return Some((id.clone(), None));
            }
            // (keys this version does not know leave the action with its own)
            Keys::parse(k).map(|k| (id.clone(), Some(k)))
        })
        .collect()
}

fn write(all: &BTreeMap<String, Option<Keys>>) -> serde_json::Value {
    all.iter()
        .map(|(id, k)| (id.clone(), k.map_or(String::new(), Keys::text).into()))
        .collect::<serde_json::Map<_, _>>()
        .into()
}

/// The choices kept in the preferences, put in force (at start).
pub fn load() {
    if let Some(v) = crate::prefs::get("keys") {
        *CHANGED.write().unwrap_or_else(|e| e.into_inner()) = read(&v);
    }
}

/// The keys of the action `id`, which comes with `first`.
pub fn of(id: &str, first: Option<Keys>) -> Option<Keys> {
    let all = CHANGED.read().unwrap_or_else(|e| e.into_inner());
    all.get(id).copied().unwrap_or(first)
}

/// Whether the action `id` was given other keys than it comes with.
pub fn changed(id: &str) -> bool {
    let all = CHANGED.read().unwrap_or_else(|e| e.into_inner());
    all.contains_key(id)
}

/// Whether any action was.
pub fn any_changed() -> bool {
    let all = CHANGED.read().unwrap_or_else(|e| e.into_inner());
    !all.is_empty()
}

/// Gives the action `id`, which comes with `first`, the keys `now` (none: takes them away).
/// In force at once and kept for the next start.
pub fn give(id: &str, first: Option<Keys>, now: Option<Keys>) {
    let mut all = CHANGED.write().unwrap_or_else(|e| e.into_inner());
    if now == first {
        all.remove(id);
    } else {
        all.insert(id.into(), now);
    }
    crate::prefs::set("keys", write(&all));
}

/// Every action has the keys it comes with again.
pub fn reset() {
    let mut all = CHANGED.write().unwrap_or_else(|e| e.into_inner());
    all.clear();
    crate::prefs::set("keys", write(&all));
}

/// The keys pressed in this frame, in order, and whether each is a held key repeating.
pub fn pressed(ctx: &egui::Context) -> Vec<(Keys, bool)> {
    ctx.input(|i| {
        i.events
            .iter()
            .filter_map(|e| match e {
                egui::Event::Key {
                    key,
                    pressed: true,
                    repeat,
                    modifiers,
                    ..
                } => Some((Keys::new(*key, *modifiers), *repeat)),
                _ => None,
            })
            .collect()
    })
}

/// Which of `actions` the keys `k` are for. On keyboards where a digit or a sign is typed with
/// Shift (French ones), the keys without Shift are meant when no action has them with it.
pub fn find<T: Copy>(k: Keys, actions: impl Iterator<Item = (T, Keys)> + Clone) -> Option<T> {
    let exact = |k: Keys| actions.clone().find(|a| a.1 == k).map(|a| a.0);
    exact(k).or_else(|| {
        let name = k.key.name();
        let letter = name.len() == 1 && name.as_bytes()[0].is_ascii_alphabetic();
        let sign = !letter && name.chars().count() == 1;
        (k.shift && sign)
            .then(|| exact(Keys { shift: false, ..k }))
            .flatten()
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn keys_are_read_as_they_are_written() {
        for t in [
            "Ctrl+Shift+Z",
            "Del",
            "F2",
            "0",
            "T",
            "Alt+F4",
            "Ctrl+Alt+Shift+P",
        ] {
            let k = Keys::parse(t).unwrap_or_else(|| panic!("{t}"));
            assert_eq!(Keys::parse(&k.text()), Some(k), "{t}");
        }
        assert_eq!(Keys::parse("Ctrl+Shift+Z").unwrap().text(), "Ctrl+Shift+Z");
        assert_eq!(Keys::parse("Del").unwrap().key, Key::Delete);
        for key in Key::ALL {
            let k = Keys {
                ctrl: true,
                ..Keys::plain(*key)
            };
            assert_eq!(Keys::parse(&k.text()), Some(k), "{key:?}");
        }
        for bad in ["", "Ctrl+", "Hyper+A", "Ctrl+Nothing"] {
            assert_eq!(Keys::parse(bad), None, "{bad}");
        }
    }

    #[test]
    fn what_was_changed_is_kept_and_read_back() {
        let kept =
            serde_json::json!({"Shell": "Ctrl+H", "FitAll": "", "Top": "Hyper+7", "Save": 3});
        let all = read(&kept);
        assert_eq!(all.get("Shell"), Some(&Keys::parse("Ctrl+H")));
        assert_eq!(all.get("FitAll"), Some(&None));
        // what cannot be read leaves the command its own keys
        assert!(!all.contains_key("Top") && !all.contains_key("Save"));
        assert_eq!(read(&write(&all)), all);
        assert!(read(&serde_json::json!([1])).is_empty());
    }

    #[test]
    fn a_digit_typed_with_shift_is_still_the_digit() {
        let has = [(1, "1"), (2, "F"), (3, "Shift+F"), (4, "Ctrl+S")]
            .map(|(n, k)| (n, Keys::parse(k).unwrap()));
        let on = |k: &str| find(Keys::parse(k).unwrap(), has.iter().copied());
        assert_eq!(on("1"), Some(1));
        assert_eq!(on("Shift+1"), Some(1));
        assert_eq!(on("F"), Some(2));
        assert_eq!(on("Shift+F"), Some(3));
        assert_eq!(on("Ctrl+F"), None);
        assert_eq!(on("Shift+S"), None);
        assert_eq!(on("Ctrl+Shift+S"), None);
    }

    #[test]
    fn keys_with_a_use_everywhere_are_not_given_away() {
        for t in ["Escape", "Enter", "Ctrl+C", "Ctrl+V", "Ctrl+K", "Tab"] {
            assert!(
                Keys::parse(t).unwrap().taken_by_the_program().is_some(),
                "{t}"
            );
        }
        for t in ["C", "K", "Ctrl+Shift+K", "F4", "Del", "Alt+C", "Ctrl+Tab"] {
            assert!(
                Keys::parse(t).unwrap().taken_by_the_program().is_none(),
                "{t}"
            );
        }
    }
}
