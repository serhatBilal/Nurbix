//! Where the tools' panels open: as tabs of the right side panel beside Properties, never over
//! the model or the menus. A tool draws itself every frame through [`task_window`]; the panel
//! shows the tab chosen (a tool just opened is chosen) and keeps the others waiting. The few
//! tools that need more room float in the middle of the window ([`TaskWindow::floating`]).

use super::icons::{self, Icon};
use eframe::egui::{self, vec2, Rect, Sense};

/// The state between the frames, kept in the context.
#[derive(Clone, Default)]
struct Dock {
    /// The tools that drew themselves this frame, and the one before: name, and whether the
    /// tab's cross closes it.
    now: Vec<(String, bool)>,
    tabs: Vec<(String, bool)>,
    /// The tab shown; `None` is the panel's own page (Properties or Sketch).
    active: Option<String>,
    /// Where the tab's contents go this frame.
    body: Option<Rect>,
    closing: Option<String>,
}

fn id() -> egui::Id {
    egui::Id::unique("nurbix-dock")
}

fn with<R>(ctx: &egui::Context, f: impl FnOnce(&mut Dock) -> R) -> R {
    ctx.data_mut(|d| f(d.get_temp_mut_or_default::<Dock>(id())))
}

/// A new frame: the tools seen in the last one are the tabs, one just opened comes to the
/// front, and where the front one has closed the panel's own page returns. Returns whether any
/// tool is open.
pub fn begin(ctx: &egui::Context) -> bool {
    with(ctx, |d| {
        let seen = std::mem::take(&mut d.now);
        if let Some(new) = seen
            .iter()
            .rev()
            .find(|(n, _)| !d.tabs.iter().any(|(t, _)| t == n))
        {
            d.active = Some(new.0.clone());
        }
        if d.active
            .as_ref()
            .is_some_and(|a| !seen.iter().any(|(n, _)| n == a))
        {
            d.active = None;
        }
        d.tabs = seen;
        d.body = None;
        !d.tabs.is_empty()
    })
}

/// The side panel: its tabs, then `page` (named `name`) where no tool is in front.
pub fn panel(ui: &mut egui::Ui, name: &str, icon: Icon, page: impl FnOnce(&mut egui::Ui)) {
    let ctx = ui.ctx().clone();
    let (tabs, active) = with(&ctx, |d| (d.tabs.clone(), d.active.clone()));
    let mut chosen = None;
    ui.add_space(4.0);
    ui.horizontal_wrapped(|ui| {
        ui.spacing_mut().item_spacing = vec2(4.0, 4.0);
        if tab(ui, name, Some(icon), active.is_none(), false).0 {
            chosen = Some(None);
        }
        for (n, closable) in &tabs {
            let (clicked, closed) = tab(ui, n, None, active.as_ref() == Some(n), *closable);
            if clicked {
                chosen = Some(Some(n.clone()));
            }
            if closed {
                with(&ctx, |d| d.closing = Some(n.clone()));
            }
        }
    });
    ui.add_space(2.0);
    ui.separator();
    if let Some(c) = chosen {
        with(&ctx, |d| d.active = c);
        ctx.request_repaint();
    }
    if active.is_none() {
        page(ui);
    } else {
        // the tool draws itself here later in the frame
        let body = ui.available_rect_before_wrap();
        with(&ctx, |d| d.body = Some(body));
        ui.allocate_rect(body, Sense::hover());
    }
}

/// A tab: its name, lit when `on`, with a cross when `closable`. Returns (clicked, closed).
fn tab(
    ui: &mut egui::Ui,
    name: &str,
    icon: Option<Icon>,
    on: bool,
    closable: bool,
) -> (bool, bool) {
    let pal = super::palette(ui.ctx());
    let color = if on { pal.text } else { pal.text_dim };
    let galley =
        ui.painter()
            .layout_no_wrap(name.to_string(), egui::FontId::proportional(13.0), color);
    let lead = if icon.is_some() { 20.0 } else { 0.0 };
    let tail = if closable { 18.0 } else { 0.0 };
    let size = vec2(galley.size().x + 18.0 + lead + tail, 26.0);
    let (rect, resp) = ui.allocate_exact_size(size, Sense::click());
    let resp = resp.on_hover_cursor(egui::CursorIcon::PointingHand);
    resp.widget_info(|| egui::WidgetInfo::selected(egui::Role::Button, true, on, name));
    let fill = if on {
        pal.surface
    } else if resp.hovered() {
        pal.surface_hover
    } else {
        egui::Color32::TRANSPARENT
    };
    ui.painter().rect_filled(rect, 6.0, fill);
    if on {
        ui.painter().rect_filled(
            Rect::from_min_max(
                egui::pos2(rect.left() + 8.0, rect.bottom() - 2.0),
                egui::pos2(rect.right() - 8.0, rect.bottom()),
            ),
            1.0,
            pal.accent,
        );
    }
    if let Some(i) = icon {
        let r = Rect::from_center_size(
            egui::pos2(rect.left() + 16.0, rect.center().y),
            vec2(16.0, 16.0),
        );
        icons::paint(ui.painter(), r, i, color);
    }
    ui.painter().galley(
        egui::pos2(
            rect.left() + 9.0 + lead,
            rect.center().y - galley.size().y * 0.5,
        ),
        galley,
        color,
    );
    let mut closed = false;
    if closable {
        let r = Rect::from_center_size(
            egui::pos2(rect.right() - 13.0, rect.center().y),
            vec2(16.0, 16.0),
        );
        let x = ui.interact(r, resp.id.with("close"), Sense::click());
        if x.hovered() {
            ui.painter().rect_filled(r, 4.0, pal.surface_active);
        }
        icons::paint(ui.painter(), r.shrink(2.0), Icon::Cross, color);
        closed = x.clicked();
    }
    ((resp.clicked() || resp.middle_clicked()) && !closed, closed)
}

/// With `NURBIX_PANEL_CHECK` set, says on stderr that a panel's contents are `over` points wider
/// than the panel: something in it is cut off at the right (`scripts/qa.sh` looks for it).
pub fn report_overflow(name: &str, over: f32) {
    static ON: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    if over > 0.5 && *ON.get_or_init(|| std::env::var_os("NURBIX_PANEL_CHECK").is_some()) {
        eprintln!("panel too wide: {name}: {over:.0}");
    }
}

/// A tool's panel, made as an [`egui::Window`] would be.
#[must_use = "shown by .show()"]
pub struct TaskWindow<'a> {
    title: String,
    open: Option<&'a mut bool>,
    /// The size it floats at; `None` docks it.
    float: Option<egui::Vec2>,
    /// Put to the left edge now, off the side panel.
    aside: bool,
}

/// A tool named `title`: a tab of the right side panel.
pub fn task_window<'a>(title: impl Into<String>) -> TaskWindow<'a> {
    TaskWindow {
        title: title.into(),
        open: None,
        float: None,
        aside: false,
    }
}

impl<'a> TaskWindow<'a> {
    /// The tab gets a cross, which clears `open`.
    pub fn open(mut self, open: &'a mut bool) -> Self {
        self.open = Some(open);
        self
    }

    /// In a window of its own in the middle, about `w` by `h`.
    pub fn floating(mut self, w: f32, h: f32) -> Self {
        self.float = Some(vec2(w, h));
        self
    }

    /// When it floats: moved to the left edge now, so that the side panel can be seen.
    pub fn aside(mut self, now: bool) -> Self {
        self.aside = now;
        self
    }

    pub fn show<R>(self, ctx: &egui::Context, add: impl FnOnce(&mut egui::Ui) -> R) -> Option<R> {
        let title = self.title;
        if let Some(size) = self.float {
            let area = ctx.content_rect().shrink(8.0);
            let size = size.min(area.size() - vec2(24.0, 60.0));
            let mut w = egui::Window::new(&title)
                .collapsible(false)
                .resizable(true)
                .fade_in(false)
                .pivot(egui::Align2::CENTER_CENTER)
                .default_pos(area.center())
                .default_size(size)
                .constrain_to(area);
            if self.aside {
                let mid = area.center().y;
                w = w
                    .pivot(egui::Align2::LEFT_CENTER)
                    .current_pos(egui::pos2(area.left(), mid));
            }
            if let Some(o) = self.open {
                w = w.open(o);
            }
            return w.show(ctx, add).and_then(|r| r.inner);
        }
        let closable = self.open.is_some();
        let (body, known, close) = with(ctx, |d| {
            d.now.push((title.clone(), closable));
            let known = d.tabs.iter().any(|(n, _)| *n == title);
            let close = d.closing.as_ref() == Some(&title);
            if close {
                d.closing = None;
            }
            let here = d.active.as_ref() == Some(&title);
            (d.body.filter(|_| here), known, close)
        });
        if !known {
            ctx.request_repaint();
        }
        if close {
            if let Some(o) = self.open {
                *o = false;
            }
            ctx.request_repaint();
        }
        let body = body?;
        let mut ui = egui::Ui::new(
            ctx.clone(),
            egui::Id::unique(("dock-tool", title.as_str())),
            egui::UiBuilder::new()
                .layer_id(egui::LayerId::background())
                .max_rect(body),
        );
        ui.set_clip_rect(body);
        let out = egui::ScrollArea::both()
            .id_salt("dock-scroll")
            .auto_shrink([false, false])
            .show(&mut ui, |ui| {
                ui.set_max_width(body.width() - 10.0);
                add(ui)
            });
        report_overflow(&title, out.content_size.x - body.width());
        out.inner.into()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Frames with the tools named drawing themselves; what the contents ran for.
    fn frame(ctx: &egui::Context, tools: &[&str], open: &mut bool) -> Vec<String> {
        let mut drawn = Vec::new();
        let mut out = ctx.run_pass(Default::default(), |ctx| {
            begin(ctx);
            let mut ui = egui::Ui::new(
                ctx.clone(),
                egui::Id::unique("t"),
                egui::UiBuilder::new()
                    .max_rect(Rect::from_min_size(egui::Pos2::ZERO, vec2(300.0, 600.0))),
            );
            panel(&mut ui, "Properties", Icon::Settings, |_| {
                drawn.push("Properties".to_string());
            });
            for t in tools {
                task_window(*t)
                    .open(open)
                    .show(ctx, |_| drawn.push(t.to_string()));
            }
        });
        out.textures_delta.clear();
        drawn
    }

    #[test]
    fn a_tool_opened_comes_to_the_front_and_closing_it_returns_the_properties() {
        let ctx = egui::Context::default();
        let mut open = true;
        assert_eq!(frame(&ctx, &[], &mut open), ["Properties"]);
        frame(&ctx, &["Shell"], &mut open);
        assert_eq!(frame(&ctx, &["Shell"], &mut open), ["Shell"]);
        // a second one goes in front of the first
        frame(&ctx, &["Shell", "Section"], &mut open);
        assert_eq!(frame(&ctx, &["Shell", "Section"], &mut open), ["Section"]);
        // the first alone again: the page, not a tool the user had left
        frame(&ctx, &["Shell"], &mut open);
        assert_eq!(frame(&ctx, &["Shell"], &mut open), ["Properties"]);
        // the cross clears the tool's flag
        with(&ctx, |d| d.closing = Some("Shell".into()));
        frame(&ctx, &["Shell"], &mut open);
        assert!(!open);
    }
}
