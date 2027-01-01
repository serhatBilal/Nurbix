//! The interface's building blocks: the theme ([`theme`]) and the icons ([`icons`]).

pub mod brand;
pub mod dock;
pub mod icons;
mod sketch_icons;
pub mod strip;
pub mod theme;

pub use dock::task_window;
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

/// The button of a player: play (a triangle; to the left when `back`), or stop while
/// `playing` (two bars, which the fonts lack).
pub fn play_button(ui: &mut egui::Ui, back: bool, playing: bool) -> egui::Response {
    let button = egui::Button::new("").min_size(egui::vec2(28.0, 0.0));
    let resp = ui.add(button);
    let (c, color) = (resp.rect.center(), ui.style().interact(&resp).text_color());
    let none = egui::Stroke::NONE;
    if playing {
        for x in [-2.5, 2.5] {
            let bar = egui::Rect::from_center_size(c + egui::vec2(x, 0.0), egui::vec2(2.5, 9.0));
            ui.painter().rect_filled(bar, 0.5, color);
        }
    } else {
        let way = if back { -1.0 } else { 1.0 };
        let mut pts = [(-3.5, -4.5), (4.5, 0.0), (-3.5, 4.5)];
        if back {
            pts.reverse();
        }
        let pts = pts.map(|(x, y)| c + egui::vec2(way * x, y)).to_vec();
        let shape = egui::Shape::convex_polygon(pts, color, none);
        ui.painter().add(shape);
    }
    resp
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

/// The name of a value in a grid of a side panel: a long one goes on over more lines, so that the
/// value beside it stays within the panel.
pub fn named(ui: &mut egui::Ui, text: &str) -> egui::Response {
    let wrap = Some(egui::TextWrapMode::Wrap);
    let text = egui::WidgetText::from(text);
    let galley = text.into_galley(ui, wrap, 122.0, egui::TextStyle::Body);
    ui.add(egui::Label::new(galley))
}

/// A list to choose from, no wider than `most` and than there is room for; what does not fit of
/// the chosen one's name is left out.
pub fn list<'a>(ui: &egui::Ui, id: &str, most: f32) -> egui::ComboBox<'a> {
    let width = most.min(ui.available_width()).max(60.0);
    egui::ComboBox::from_id_salt(id).width(width).truncate()
}

/// Rows of a name and a value, the names dimmed and the values lined up.
pub fn rows(ui: &mut egui::Ui, id: &str, add: impl FnOnce(&mut egui::Ui)) {
    egui::Grid::new(id)
        .num_columns(2)
        .min_col_width(84.0)
        .spacing([10.0, 6.0])
        .show(ui, add);
}
