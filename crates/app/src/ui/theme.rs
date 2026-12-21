//! The look of the program: a dark and a light theme drawn from one set of colours, an accent
//! colour, the spacing, corners, shadows and type sizes, and the interface's scale. Everything
//! the interface paints by hand (the ribbon, the view cube, the viewport's backdrop) takes its
//! colours from [`Palette`], so that a theme is changed in one place.

use eframe::egui::{
    self, epaint::Shadow, Color32, CornerRadius, FontFamily, FontId, Margin, Stroke, TextStyle,
    Vec2,
};

/// Dark or light.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    Dark,
    Light,
}

impl Mode {
    pub fn code(self) -> &'static str {
        match self {
            Mode::Dark => "dark",
            Mode::Light => "light",
        }
    }

    pub fn from_code(c: &str) -> Option<Mode> {
        match c {
            "dark" => Some(Mode::Dark),
            "light" => Some(Mode::Light),
            _ => None,
        }
    }
}

/// The accent colours offered: (name, colour).
pub const ACCENTS: [(&str, Color32); 5] = [
    ("Blue", Color32::from_rgb(64, 132, 255)),
    ("Teal", Color32::from_rgb(28, 176, 166)),
    ("Violet", Color32::from_rgb(140, 102, 255)),
    ("Orange", Color32::from_rgb(242, 128, 36)),
    ("Green", Color32::from_rgb(62, 172, 92)),
];

/// The colours of a theme.
#[derive(Clone, Copy, Debug)]
pub struct Palette {
    /// Behind everything (the window's back, the ribbon's band).
    pub base: Color32,
    /// Side panels and the menu bar.
    pub panel: Color32,
    /// Fields, buttons and cards.
    pub surface: Color32,
    pub surface_hover: Color32,
    pub surface_active: Color32,
    pub border: Color32,
    pub text: Color32,
    pub text_dim: Color32,
    pub text_faint: Color32,
    pub accent: Color32,
    /// The accent faint enough to fill behind text.
    pub accent_soft: Color32,
    pub danger: Color32,
    pub warn: Color32,
    /// The viewport's backdrop, top and bottom.
    pub view_top: Color32,
    pub view_bottom: Color32,
    /// The sketch's paper.
    pub canvas: Color32,
}

impl Palette {
    pub fn new(mode: Mode, accent: Color32) -> Palette {
        let soft = |a: u8| Color32::from_rgba_unmultiplied(accent.r(), accent.g(), accent.b(), a);
        match mode {
            Mode::Dark => Palette {
                base: Color32::from_rgb(19, 21, 25),
                panel: Color32::from_rgb(26, 28, 33),
                surface: Color32::from_rgb(36, 39, 46),
                surface_hover: Color32::from_rgb(45, 49, 57),
                surface_active: Color32::from_rgb(55, 60, 70),
                border: Color32::from_rgb(44, 48, 56),
                text: Color32::from_rgb(230, 232, 236),
                text_dim: Color32::from_rgb(158, 165, 176),
                text_faint: Color32::from_rgb(106, 113, 124),
                accent,
                accent_soft: soft(46),
                danger: Color32::from_rgb(240, 96, 96),
                warn: Color32::from_rgb(240, 180, 70),
                view_top: Color32::from_rgb(52, 57, 66),
                view_bottom: Color32::from_rgb(24, 26, 31),
                canvas: Color32::from_rgb(24, 26, 31),
            },
            Mode::Light => Palette {
                base: Color32::from_rgb(232, 235, 239),
                panel: Color32::from_rgb(246, 247, 249),
                surface: Color32::from_rgb(255, 255, 255),
                surface_hover: Color32::from_rgb(238, 241, 245),
                surface_active: Color32::from_rgb(226, 231, 238),
                border: Color32::from_rgb(214, 218, 225),
                text: Color32::from_rgb(30, 34, 40),
                text_dim: Color32::from_rgb(88, 96, 108),
                text_faint: Color32::from_rgb(140, 147, 158),
                accent,
                accent_soft: soft(40),
                danger: Color32::from_rgb(210, 58, 58),
                warn: Color32::from_rgb(196, 132, 20),
                view_top: Color32::from_rgb(236, 239, 243),
                view_bottom: Color32::from_rgb(196, 203, 213),
                canvas: Color32::from_rgb(251, 252, 253),
            },
        }
    }
}

/// The theme in force: its mode, accent and scale, and the colours they make.
#[derive(Clone, Copy, Debug)]
pub struct Theme {
    pub mode: Mode,
    /// Index into [`ACCENTS`].
    pub accent: usize,
    /// The interface's scale (1 = the system's).
    pub scale: f32,
    pub palette: Palette,
}

impl Default for Theme {
    fn default() -> Self {
        Theme::new(Mode::Dark, 0, 1.0)
    }
}

impl Theme {
    pub fn new(mode: Mode, accent: usize, scale: f32) -> Theme {
        let accent = accent.min(ACCENTS.len() - 1);
        Theme {
            mode,
            accent,
            scale: scale.clamp(0.75, 2.0),
            palette: Palette::new(mode, ACCENTS[accent].1),
        }
    }

    /// The theme kept in the preferences (else dark, blue, 1); `NURBIX_THEME` overrides the
    /// mode.
    pub fn saved() -> Theme {
        let mode = std::env::var("NURBIX_THEME")
            .ok()
            .as_deref()
            .and_then(Mode::from_code)
            .or_else(|| {
                crate::prefs::get("theme").and_then(|v| v.as_str().and_then(Mode::from_code))
            })
            .unwrap_or(Mode::Dark);
        let accent = crate::prefs::get("accent")
            .and_then(|v| v.as_u64())
            .unwrap_or(0) as usize;
        let scale = crate::prefs::get("scale")
            .and_then(|v| v.as_f64())
            .unwrap_or(1.0) as f32;
        Theme::new(mode, accent, scale)
    }

    /// Keep it for the next run.
    pub fn save(&self) {
        crate::prefs::set("theme", serde_json::json!(self.mode.code()));
        crate::prefs::set("accent", serde_json::json!(self.accent));
        crate::prefs::set("scale", serde_json::json!(self.scale));
    }

    /// The theme put on `ctx`: colours, spacing, corners, shadows, type, scale.
    pub fn apply(&self, ctx: &egui::Context) {
        let p = &self.palette;
        let mut v = match self.mode {
            Mode::Dark => egui::Visuals::dark(),
            Mode::Light => egui::Visuals::light(),
        };
        let r = |n: u8| CornerRadius::same(n);
        v.panel_fill = p.panel;
        v.window_fill = p.panel;
        v.extreme_bg_color = match self.mode {
            Mode::Dark => Color32::from_rgb(22, 24, 29),
            Mode::Light => Color32::from_rgb(250, 251, 252),
        };
        v.faint_bg_color = p.surface;
        v.code_bg_color = p.surface;
        v.window_stroke = Stroke::new(1.0, p.border);
        v.window_corner_radius = r(10);
        v.menu_corner_radius = r(8);
        v.window_shadow = Shadow {
            offset: [0, 6],
            blur: 24,
            spread: 0,
            color: Color32::from_black_alpha(if self.mode == Mode::Dark { 120 } else { 40 }),
        };
        v.popup_shadow = Shadow {
            offset: [0, 4],
            blur: 14,
            spread: 0,
            color: Color32::from_black_alpha(if self.mode == Mode::Dark { 110 } else { 36 }),
        };
        v.selection.bg_fill = p.accent_soft;
        v.selection.stroke = Stroke::new(1.0, p.accent);
        v.hyperlink_color = p.accent;
        v.warn_fg_color = p.warn;
        v.error_fg_color = p.danger;
        let w = &mut v.widgets;
        w.noninteractive.bg_fill = p.panel;
        w.noninteractive.weak_bg_fill = p.panel;
        w.noninteractive.bg_stroke = Stroke::new(1.0, p.border);
        w.noninteractive.fg_stroke = Stroke::new(1.0, p.text_dim);
        w.noninteractive.corner_radius = r(6);
        for (state, bg, fg) in [
            (&mut w.inactive, p.surface, p.text),
            (&mut w.hovered, p.surface_hover, p.text),
            (&mut w.active, p.surface_active, p.text),
            (&mut w.open, p.surface_active, p.text),
        ] {
            state.bg_fill = bg;
            state.weak_bg_fill = bg;
            state.bg_stroke = Stroke::new(1.0, p.border);
            state.fg_stroke = Stroke::new(1.0, fg);
            state.corner_radius = r(6);
            state.expansion = 0.0;
        }
        w.hovered.bg_stroke = Stroke::new(1.0, p.accent.gamma_multiply(0.6));
        w.active.bg_stroke = Stroke::new(1.0, p.accent);
        ctx.set_visuals(v);
        ctx.all_styles_mut(|s| {
            let sp = &mut s.spacing;
            sp.item_spacing = Vec2::new(8.0, 6.0);
            sp.button_padding = Vec2::new(10.0, 4.0);
            sp.interact_size = Vec2::new(40.0, 24.0);
            sp.window_margin = Margin::same(12);
            sp.menu_margin = Margin::same(6);
            sp.indent = 16.0;
            sp.combo_height = 280.0;
            s.text_styles = [
                (
                    TextStyle::Small,
                    FontId::new(11.0, FontFamily::Proportional),
                ),
                (TextStyle::Body, FontId::new(13.5, FontFamily::Proportional)),
                (
                    TextStyle::Button,
                    FontId::new(13.5, FontFamily::Proportional),
                ),
                (
                    TextStyle::Heading,
                    FontId::new(17.0, FontFamily::Proportional),
                ),
                (
                    TextStyle::Monospace,
                    FontId::new(12.5, FontFamily::Monospace),
                ),
            ]
            .into();
        });
        ctx.set_zoom_factor(self.scale);
    }
}

/// A vertical gradient filling `rect` from `top` to `bottom` (the viewport's backdrop).
pub fn gradient(painter: &egui::Painter, rect: egui::Rect, top: Color32, bottom: Color32) {
    let mut mesh = egui::Mesh::default();
    let i = mesh.vertices.len() as u32;
    for (pos, c) in [
        (rect.left_top(), top),
        (rect.right_top(), top),
        (rect.right_bottom(), bottom),
        (rect.left_bottom(), bottom),
    ] {
        mesh.colored_vertex(pos, c);
    }
    mesh.add_triangle(i, i + 1, i + 2);
    mesh.add_triangle(i, i + 2, i + 3);
    painter.add(egui::Shape::mesh(mesh));
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn both_themes_keep_text_readable_on_their_panels() {
        // the WCAG contrast of text on panel at least 7:1, dim text 4.5:1
        let lum = |c: Color32| {
            let f = |v: u8| {
                let s = v as f64 / 255.0;
                if s <= 0.03928 {
                    s / 12.92
                } else {
                    ((s + 0.055) / 1.055).powf(2.4)
                }
            };
            0.2126 * f(c.r()) + 0.7152 * f(c.g()) + 0.0722 * f(c.b())
        };
        let contrast = |a: Color32, b: Color32| {
            let (x, y) = (lum(a), lum(b));
            (x.max(y) + 0.05) / (x.min(y) + 0.05)
        };
        for mode in [Mode::Dark, Mode::Light] {
            let p = Palette::new(mode, ACCENTS[0].1);
            assert!(contrast(p.text, p.panel) >= 7.0, "{mode:?}");
            assert!(contrast(p.text, p.surface) >= 7.0, "{mode:?}");
            assert!(contrast(p.text_dim, p.panel) >= 4.5, "{mode:?}");
        }
        assert_eq!(Mode::from_code(Mode::Light.code()), Some(Mode::Light));
        assert_eq!(Theme::new(Mode::Dark, 99, 9.0).scale, 2.0);
    }
}
