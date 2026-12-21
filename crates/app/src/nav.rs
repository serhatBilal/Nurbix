//! How the mouse turns, moves and zooms the 3D view: Nurbix's own way, or as the program a
//! user comes from does it (Settings ▸ Mouse).

use eframe::egui::{Modifiers, PointerButton};
use std::sync::atomic::{AtomicUsize, Ordering};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Style {
    Nurbix,
    SolidWorks,
    Fusion,
    Onshape,
    Blender,
    Rhino,
}

/// What a drag does to the view.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Move {
    Orbit,
    Pan,
    Zoom,
}

/// The styles offered: kind, the name kept in the preferences, the name shown, and the drags
/// in words.
pub const STYLES: [(Style, &str, &str, &str); 6] = [
    (
        Style::Nurbix,
        "nurbix",
        "Nurbix",
        "Left drag turns; middle, right or Shift + left drag moves; Ctrl + left selects",
    ),
    (
        Style::SolidWorks,
        "solidworks",
        "As in SolidWorks",
        "Middle drag turns; Ctrl + middle moves; Shift + middle zooms; left selects",
    ),
    (
        Style::Fusion,
        "fusion",
        "As in Fusion",
        "Shift + middle drag turns; middle moves; left selects",
    ),
    (
        Style::Onshape,
        "onshape",
        "As in Onshape",
        "Right drag turns; middle or Ctrl + right moves; left selects",
    ),
    (
        Style::Blender,
        "blender",
        "As in Blender",
        "Middle drag turns; Shift + middle moves; Ctrl + middle zooms; left selects",
    ),
    (
        Style::Rhino,
        "rhino",
        "As in Rhino",
        "Right drag turns; Shift + right moves; Ctrl + right zooms; left selects",
    ),
];

static CHOSEN: AtomicUsize = AtomicUsize::new(0);

pub fn style() -> Style {
    STYLES[CHOSEN.load(Ordering::Relaxed).min(STYLES.len() - 1)].0
}

/// The drags of the style in force, in words.
pub fn words() -> &'static str {
    let s = style();
    STYLES.iter().find(|x| x.0 == s).map_or("", |x| x.3)
}

fn put(code: &str) {
    if let Some(k) = STYLES.iter().position(|s| s.1 == code) {
        CHOSEN.store(k, Ordering::Relaxed);
    }
}

/// The choice kept in the preferences, put in force (at start).
pub fn load() {
    if let Some(v) = crate::prefs::get("mouse") {
        put(v.as_str().unwrap_or_default());
    }
}

/// Put in force and kept for the next start.
pub fn choose(s: Style) {
    if let Some((_, code, ..)) = STYLES.iter().find(|x| x.0 == s) {
        put(code);
        crate::prefs::set("mouse", serde_json::json!(code));
    }
}

/// What dragging with `button` does in `style`; `None` leaves the drag to other uses.
pub fn drag(style: Style, button: PointerButton, m: Modifiers) -> Option<Move> {
    use Move::{Orbit, Pan, Zoom};
    use PointerButton::{Middle, Primary, Secondary};
    let (shift, ctrl) = (m.shift, m.command || m.ctrl);
    match (style, button) {
        // (Ctrl + left drag draws the selection box)
        (Style::Nurbix, Primary) if !ctrl => Some(if shift { Pan } else { Orbit }),
        (Style::Nurbix, Middle | Secondary) => Some(Pan),
        (Style::SolidWorks, Middle) => Some(match (ctrl, shift) {
            (true, _) => Pan,
            (_, true) => Zoom,
            _ => Orbit,
        }),
        (Style::Fusion, Middle) => Some(if shift { Orbit } else { Pan }),
        (Style::Onshape, Middle) => Some(Pan),
        (Style::Onshape, Secondary) => Some(if ctrl { Pan } else { Orbit }),
        (Style::Blender, Middle) => Some(match (ctrl, shift) {
            (true, _) => Zoom,
            (_, true) => Pan,
            _ => Orbit,
        }),
        (Style::Rhino, Secondary) => Some(match (ctrl, shift) {
            (true, _) => Zoom,
            (_, true) => Pan,
            _ => Orbit,
        }),
        (Style::Rhino, Middle) => Some(Pan),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_style_can_turn_and_move_the_view() {
        let mods = [
            Modifiers::NONE,
            Modifiers::SHIFT,
            Modifiers::CTRL,
            Modifiers::COMMAND,
        ];
        for (s, ..) in STYLES {
            for want in [Move::Orbit, Move::Pan] {
                let found = [
                    PointerButton::Primary,
                    PointerButton::Middle,
                    PointerButton::Secondary,
                ]
                .iter()
                .any(|b| mods.iter().any(|m| drag(s, *b, *m) == Some(want)));
                assert!(found, "{s:?} has no {want:?}");
            }
        }
    }
}
