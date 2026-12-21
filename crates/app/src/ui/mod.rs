//! The interface's building blocks: the theme ([`theme`]) and the icons ([`icons`]).

pub mod brand;
pub mod icons;
pub mod theme;

use eframe::egui;

/// The palette of the theme in force (kept in the context's memory by [`set_theme`]).
pub fn palette(ctx: &egui::Context) -> theme::Palette {
    ctx.data(|d| d.get_temp::<theme::Theme>(egui::Id::unique("nurbix-theme")))
        .unwrap_or_default()
        .palette
}

/// The interface's fonts: egui's own, with its monospace font (Hack) behind the proportional
/// one as a fallback, for the symbols the proportional font lacks (the menu arrow ▸ in many
/// texts, →, box and geometry signs), which would otherwise show as empty boxes.
pub fn install_fonts(ctx: &egui::Context) {
    let mut fonts = egui::FontDefinitions::default();
    if fonts.font_data.contains_key("Hack") {
        let family = fonts
            .families
            .entry(egui::FontFamily::Proportional)
            .or_default();
        if !family.iter().any(|f| f == "Hack") {
            family.push("Hack".to_owned());
        }
    }
    ctx.set_fonts(fonts);
}

/// `t` put in force: applied to the context and kept where the hand-drawn parts find it.
pub fn set_theme(ctx: &egui::Context, t: theme::Theme) {
    t.apply(ctx);
    ctx.data_mut(|d| d.insert_temp(egui::Id::unique("nurbix-theme"), t));
}

/// A section's header in a panel: its name with a chevron, the whole row a switch that folds
/// the section away (remembered). Returns whether the section is open.
pub fn section(ui: &mut egui::Ui, title: &str) -> bool {
    let pal = palette(ui.ctx());
    let id = ui.make_persistent_id(("section", title));
    let mut open = ui.data_mut(|d| *d.get_persisted_mut_or(id, true));
    ui.add_space(4.0);
    let (rect, resp) =
        ui.allocate_exact_size(egui::vec2(ui.available_width(), 24.0), egui::Sense::click());
    if resp.hovered() {
        ui.painter().rect_filled(rect, 5.0, pal.surface_hover);
    }
    let c = egui::pos2(rect.left() + 10.0, rect.center().y);
    let pts = if open {
        vec![
            c + egui::vec2(-4.0, -2.0),
            c + egui::vec2(4.0, -2.0),
            c + egui::vec2(0.0, 3.0),
        ]
    } else {
        vec![
            c + egui::vec2(-2.0, -4.0),
            c + egui::vec2(3.0, 0.0),
            c + egui::vec2(-2.0, 4.0),
        ]
    };
    ui.painter().add(egui::Shape::convex_polygon(
        pts,
        pal.text_dim,
        egui::Stroke::NONE,
    ));
    ui.painter().text(
        egui::pos2(rect.left() + 20.0, rect.center().y),
        egui::Align2::LEFT_CENTER,
        title,
        egui::FontId::proportional(12.5),
        pal.text,
    );
    if resp
        .on_hover_cursor(egui::CursorIcon::PointingHand)
        .clicked()
    {
        open = !open;
        ui.data_mut(|d| d.insert_persisted(id, open));
    }
    open
}

/// Where the viewport lies this frame (kept by the viewport for [`task_window`]).
pub fn set_viewport_rect(ctx: &egui::Context, rect: egui::Rect) {
    ctx.data_mut(|d| d.insert_temp(egui::Id::unique("nurbix-viewport"), rect));
}

/// A tool's window, opened where every tool's opens: at the viewport's top left, over the
/// model's corner and clear of the panels (a window moved stays where it was put). The caller
/// adds what else it needs (width, resizing).
pub fn task_window<'a>(
    ctx: &egui::Context,
    title: impl Into<egui::WidgetText>,
) -> egui::Window<'a> {
    let at = ctx
        .data(|d| d.get_temp::<egui::Rect>(egui::Id::unique("nurbix-viewport")))
        .map_or(egui::pos2(260.0, 140.0), |r| {
            r.left_top() + egui::vec2(16.0, 16.0)
        });
    egui::Window::new(title)
        .default_pos(at)
        .pivot(egui::Align2::LEFT_TOP)
        .default_width(320.0)
}

/// A small rounded label in the accent colour ("Beta").
pub fn badge(ui: &mut egui::Ui, text: &str) -> egui::Response {
    let pal = palette(ui.ctx());
    let galley = ui.painter().layout_no_wrap(
        text.to_string(),
        egui::FontId::proportional(10.5),
        pal.accent,
    );
    let size = galley.size() + egui::vec2(12.0, 4.0);
    let (rect, resp) = ui.allocate_exact_size(size, egui::Sense::hover());
    ui.painter()
        .rect_filled(rect, size.y * 0.5, pal.accent_soft);
    ui.painter()
        .galley(rect.center() - galley.size() * 0.5, galley, pal.accent);
    resp
}

/// Rows of a name and a value, the names dimmed and the values lined up.
pub fn rows(ui: &mut egui::Ui, id: &str, add: impl FnOnce(&mut egui::Ui)) {
    egui::Grid::new(id)
        .num_columns(2)
        .min_col_width(84.0)
        .spacing([10.0, 6.0])
        .show(ui, add);
}
