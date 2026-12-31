//! The band of buttons under the tabs: groups of an icon with its name under it. Where the
//! window is too narrow for all of them the last groups fold, one after another, into a single
//! button that opens their entries; the names never go.

use super::icons::{self, Icon};
use eframe::egui::{self, pos2, vec2, Color32, Rect, Response, Sense};

/// One button: what it does (`A`), its icon and short name.
#[derive(Clone, Copy)]
pub struct Btn<A> {
    pub act: A,
    pub icon: Icon,
    pub name: &'static str,
    pub on: bool,
    pub enabled: bool,
    /// Opens a menu ([`Host::popup`]) instead of doing something itself.
    pub menu: bool,
}

/// Buttons under a common name; `compact` ones are bare icons in two rows.
pub struct Group<A> {
    pub name: &'static str,
    pub items: Vec<Btn<A>>,
    pub compact: bool,
}

/// Whose commands the band shows.
pub trait Host<A> {
    /// `resp` with the tooltip of `act`.
    fn tip(&self, act: A, resp: Response) -> Response;
    /// The menu `act` opens.
    fn popup(&mut self, ui: &mut egui::Ui, act: A);
    /// Whether the button `name` of `act` is what a lesson asks for: it is ringed.
    fn wanted(&self, _act: A, _name: &str) -> bool {
        false
    }
}

/// The ring round what a lesson asks for.
pub fn ring(ui: &egui::Ui, at: Rect) {
    let pal = super::palette(ui.ctx());
    ui.painter().rect_stroke(
        at.shrink(1.0),
        6.0,
        egui::Stroke::new(2.0, pal.accent),
        egui::StrokeKind::Inside,
    );
}

const ICON: f32 = 24.0;
const SMALL: f32 = 18.0;
const HEIGHT: f32 = 52.0;

fn label_width(ui: &egui::Ui, name: &str) -> f32 {
    ui.painter()
        .layout_no_wrap(
            crate::i18n::tr(name).to_string(),
            egui::FontId::proportional(11.5),
            Color32::WHITE,
        )
        .size()
        .x
}

fn button_width(ui: &egui::Ui, name: &str, menu: bool) -> f32 {
    let arrow = if menu { 12.0 } else { 0.0 };
    (label_width(ui, name) + arrow + 12.0).max(ICON + 18.0)
}

fn group_width<A>(ui: &egui::Ui, g: &Group<A>) -> f32 {
    let row = if g.compact {
        g.items.len().div_ceil(2) as f32 * (SMALL + 10.0)
    } else {
        g.items
            .iter()
            .map(|b| button_width(ui, b.name, b.menu) + 2.0)
            .sum()
    };
    row.max(label_width(ui, g.name)) + 13.0
}

/// A large button: the icon over its name (with an arrow when it opens a menu).
fn large(
    ui: &mut egui::Ui,
    icon: Icon,
    name: &str,
    on: bool,
    enabled: bool,
    menu: bool,
) -> Response {
    let pal = super::palette(ui.ctx());
    let w = button_width(ui, name, menu);
    let (rect, resp) = ui.allocate_exact_size(vec2(w, HEIGHT), Sense::click());
    ground(ui, rect, &resp, on, enabled);
    let (ink, text) = colors(&pal, on, enabled);
    let at = Rect::from_center_size(
        pos2(rect.center().x, rect.top() + 5.0 + ICON * 0.5),
        vec2(ICON, ICON),
    );
    icons::paint(ui.painter(), at, icon, ink);
    let galley = ui.painter().layout_no_wrap(
        crate::i18n::tr(name).to_string(),
        egui::FontId::proportional(11.5),
        text,
    );
    let arrow = if menu { 12.0 } else { 0.0 };
    let x = rect.center().x - (galley.size().x + arrow) * 0.5;
    let y = at.bottom() + 4.0;
    let mid = y + galley.size().y * 0.5;
    let end = x + galley.size().x;
    ui.painter().galley(pos2(x, y), galley, text);
    if menu {
        let r = Rect::from_center_size(pos2(end + 7.0, mid + 0.5), vec2(9.0, 9.0));
        icons::paint(ui.painter(), r, Icon::Down, text);
    }
    named(&resp, name, enabled);
    resp
}

/// A bare icon.
fn small(ui: &mut egui::Ui, b_icon: Icon, name: &str, on: bool, enabled: bool) -> Response {
    let pal = super::palette(ui.ctx());
    let (rect, resp) = ui.allocate_exact_size(vec2(SMALL + 8.0, SMALL + 7.0), Sense::click());
    ground(ui, rect, &resp, on, enabled);
    let at = Rect::from_center_size(rect.center(), vec2(SMALL, SMALL));
    icons::paint(ui.painter(), at, b_icon, colors(&pal, on, enabled).0);
    named(&resp, name, enabled);
    resp
}

/// What screen readers say of a hand-drawn button.
fn named(resp: &Response, name: &str, enabled: bool) {
    resp.widget_info(|| {
        egui::WidgetInfo::labeled(egui::Role::Button, enabled, crate::i18n::tr(name))
    });
}

fn colors(pal: &super::theme::Palette, on: bool, enabled: bool) -> (Color32, Color32) {
    if !enabled {
        let c = pal.text_faint.gamma_multiply(0.65);
        (c, c)
    } else if on {
        (pal.accent, pal.accent)
    } else {
        (pal.text, pal.text_dim)
    }
}

fn ground(ui: &egui::Ui, rect: Rect, resp: &Response, on: bool, enabled: bool) {
    let pal = super::palette(ui.ctx());
    let fill = if on {
        pal.accent_soft
    } else if enabled && resp.is_pointer_button_down_on() {
        pal.surface_active
    } else if enabled && resp.hovered() {
        pal.surface_hover
    } else {
        return;
    };
    ui.painter().rect_filled(rect, 6.0, fill);
}

/// The band; returns the button clicked.
pub fn show<A: Copy + 'static>(
    ui: &mut egui::Ui,
    salt: &str,
    groups: &[Group<A>],
    host: &mut dyn Host<A>,
) -> Option<A> {
    let pal = super::palette(ui.ctx());
    let avail = ui.available_width() - 8.0;
    let full: Vec<f32> = groups.iter().map(|g| group_width(ui, g)).collect();
    let folded: Vec<f32> = groups
        .iter()
        .map(|g| button_width(ui, g.name, true) + 13.0)
        .collect();
    // the last groups fold until the rest fits
    let mut open = groups.len();
    while open > 0 && full[..open].iter().sum::<f32>() + folded[open..].iter().sum::<f32>() > avail
    {
        open -= 1;
    }
    let mut clicked = None;
    egui::ScrollArea::horizontal()
        .id_salt(("strip", salt))
        .scroll_bar_visibility(egui::scroll_area::ScrollBarVisibility::AlwaysHidden)
        .show(ui, |ui| {
            ui.horizontal_top(|ui| {
                ui.spacing_mut().item_spacing = vec2(2.0, 1.0);
                for (gi, g) in groups.iter().enumerate() {
                    if gi > 0 {
                        let (r, _) =
                            ui.allocate_exact_size(vec2(9.0, HEIGHT + 12.0), Sense::hover());
                        ui.painter().rect_filled(
                            Rect::from_center_size(r.center(), vec2(1.0, HEIGHT)),
                            0.0,
                            pal.border,
                        );
                    }
                    if gi >= open {
                        // folded: one button with the group's entries
                        let icon = g.items.first().map_or(Icon::More, |b| b.icon);
                        let r = large(ui, icon, g.name, false, true, true);
                        if g.items.iter().any(|b| host.wanted(b.act, b.name)) {
                            ring(ui, r.rect);
                        }
                        egui::Popup::menu(&r)
                            .id(ui.scope_id().with((salt, "folded", gi)))
                            .show(|ui| {
                                let names = g.items.iter().map(|b| label_width(ui, b.name));
                                ui.set_width(names.fold(70.0, f32::max) * 1.2 + 64.0);
                                for b in &g.items {
                                    if let Some(a) = entry(ui, b, host) {
                                        clicked = Some(a);
                                    }
                                }
                            });
                        continue;
                    }
                    ui.vertical(|ui| {
                        if g.compact {
                            let n = g.items.len().div_ceil(2);
                            for row in g.items.chunks(n.max(1)) {
                                ui.horizontal(|ui| {
                                    for b in row {
                                        let r = small(ui, b.icon, b.name, b.on, b.enabled);
                                        if host.wanted(b.act, b.name) {
                                            ring(ui, r.rect);
                                        }
                                        if host.tip(b.act, r).clicked() && b.enabled {
                                            clicked = Some(b.act);
                                        }
                                    }
                                });
                            }
                            ui.add_space(HEIGHT - 2.0 * (SMALL + 8.0));
                        } else {
                            ui.horizontal(|ui| {
                                for b in &g.items {
                                    let r = large(ui, b.icon, b.name, b.on, b.enabled, b.menu);
                                    if host.wanted(b.act, b.name) {
                                        ring(ui, r.rect);
                                    }
                                    let r = host.tip(b.act, r);
                                    if b.menu {
                                        egui::Popup::menu(&r)
                                            .close_behavior(
                                                egui::PopupCloseBehavior::CloseOnClickOutside,
                                            )
                                            .show(|ui| host.popup(ui, b.act));
                                    } else if r.clicked() && b.enabled {
                                        clicked = Some(b.act);
                                    }
                                }
                            });
                        }
                        let w = ui.min_rect().width();
                        let (r, _) = ui.allocate_exact_size(vec2(w, 12.0), Sense::hover());
                        // (a button alone in its group says the name already)
                        if matches!(&g.items[..], [b] if b.name == g.name) {
                            return;
                        }
                        ui.painter().text(
                            r.center(),
                            egui::Align2::CENTER_CENTER,
                            crate::i18n::tr(g.name),
                            egui::FontId::proportional(10.5),
                            pal.text_faint,
                        );
                    });
                }
            });
        });
    clicked
}

/// A button of a folded group as a menu entry.
fn entry<A: Copy + 'static>(ui: &mut egui::Ui, b: &Btn<A>, host: &mut dyn Host<A>) -> Option<A> {
    let name = crate::i18n::tr(b.name);
    if b.menu {
        // (its fields are clicked and typed in: it stays open till a click elsewhere)
        let stay = egui::containers::menu::MenuConfig::new()
            .close_behavior(egui::PopupCloseBehavior::CloseOnClickOutside);
        let (r, _) = egui::containers::menu::SubMenuButton::new(format!("          {name}"))
            .config(stay)
            .ui(ui, |ui| host.popup(ui, b.act));
        let r = r.rect;
        let at = egui::pos2(r.left() + 17.0, r.center().y);
        let ink = super::palette(ui.ctx()).text;
        icons::paint(
            ui.painter(),
            Rect::from_center_size(at, egui::Vec2::splat(18.0)),
            b.icon,
            ink,
        );
        return None;
    }
    let r = ui.add_enabled_ui(b.enabled, |ui| icons::row(ui, b.icon, name, b.on));
    if host.wanted(b.act, b.name) {
        ring(ui, r.inner.rect);
    }
    if r.inner.clicked() {
        ui.close();
        return Some(b.act);
    }
    None
}
