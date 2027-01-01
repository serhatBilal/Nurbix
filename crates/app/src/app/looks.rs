//! Modify ▸ Paint and finish: what bodies and single faces look like (see `crate::look`):
//! ready-made materials, colour, metal, roughness, glass, light, patterns and pictures laid
//! over a surface or stuck on it. Faces are clicked in the view; with none picked the whole
//! body is meant, or all bodies picked.

use super::NurbixApp;
use crate::i18n::{tf, tr};
use crate::look::{self, Cover, Finish, Looks, Paint, Pic, Ready, Sticker, What};
use crate::model::{Body, FaceRef};
use crate::ui::icons::{self, Icon};
use eframe::egui::{self, vec2, Rect, RichText, Stroke};
use nurbix_mesh::look::Pattern;
use nurbix_nurbs::Vec3;
use std::sync::Arc;

/// What of a body's looks is being set.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Layer {
    Paint(usize),
    Sticker(usize),
}

/// The tool while it is open.
#[derive(Default)]
pub(super) struct LookTool {
    pub(super) body: Option<u64>,
    /// The faces picked on it; none for the whole body.
    pub(super) on: Vec<usize>,
    pub(super) picked: Option<Layer>,
    /// Which ready-made looks are shown.
    pub(super) group: usize,
    /// A picture the next click puts on a face.
    pub(super) sticking: Option<Pic>,
    /// The next body clicked gives its look to this one.
    taking: bool,
    /// A sticker is taken along with the pointer.
    dragged: bool,
    before: Option<crate::assembly::Model>,
}

/// Little balls of the ready-made looks, in one picture (see `tests::balls`).
#[derive(Default)]
pub(super) struct Swatches(Option<egui::TextureHandle>);

/// The balls in a row of the picture, and the size of one shown.
const IN_ROW: usize = 8;
const SHOWN: f32 = 46.0;
const BALLS: &[u8] = include_bytes!("../../../../assets/looks.jpg");

impl Swatches {
    /// The picture, and where the ball of the `i`th ready-made look is on it.
    fn get(&mut self, ctx: &egui::Context) -> Option<egui::TextureId> {
        if self.0.is_none() {
            let img = image::load_from_memory(BALLS).ok()?.to_rgb8();
            let size = [img.width() as usize, img.height() as usize];
            let img = egui::ColorImage::from_rgb(size, img.as_raw());
            self.0 = Some(ctx.load_texture("looks", img, egui::TextureOptions::LINEAR));
        }
        self.0.as_ref().map(|t| t.id())
    }
}

/// Where the ball of the `i`th ready-made look is on the picture, 0 to 1 each way.
fn on_picture(i: usize) -> Rect {
    let rows = look::READY.len().div_ceil(IN_ROW) as f32;
    let (x, y) = ((i % IN_ROW) as f32, (i / IN_ROW) as f32);
    let n = IN_ROW as f32;
    Rect::from_min_max(
        egui::pos2(x / n, y / rows),
        egui::pos2((x + 1.0) / n, (y + 1.0) / rows),
    )
}

/// Asks for a picture file.
fn picked_picture() -> Option<Result<Pic, String>> {
    let path = rfd::FileDialog::new()
        .add_filter(tr("Pictures"), &["png", "jpg", "jpeg"])
        .pick_file()?;
    let read = std::fs::read(&path).map_err(|e| e.to_string());
    Some(
        read.and_then(Pic::new)
            .map_err(|e| tf!("Cannot read the picture: {}", e)),
    )
}

/// A paint's name in the list: what it is, and of how many faces.
fn paint_name(p: &Paint) -> String {
    let what = match p.name.is_empty() {
        true => tr("Own look").to_string(),
        false => tr(&p.name).to_string(),
    };
    match p.on.len() {
        0 => tf!("Whole body: {}", what),
        1 => tf!("1 face: {}", what),
        n => tf!("{} faces: {}", n, what),
    }
}

/// What is asked for in the panel, done once it is drawn.
enum Ask {
    Ready(&'static Ready),
    Set(Finish),
    Sticker(Sticker),
    Remove(Layer),
    Pick(Layer),
    Whole,
    Stick,
    Take,
    Plain,
}

impl NurbixApp {
    pub(super) fn open_looks(&mut self) {
        let first = self.selected_face.take();
        self.look_tool = Some(LookTool {
            body: first.map(|f| f.0).or(self.selected),
            on: first.map(|f| f.1).into_iter().collect(),
            ..LookTool::default()
        });
        self.look_settle();
        self.measure_mode = false;
        self.upload_pending = true;
    }

    pub(super) fn close_looks(&mut self) {
        let Some(t) = self.look_tool.take() else {
            return;
        };
        if let Some(before) = t.before {
            self.push_undo(before);
        }
        self.upload_pending = true;
    }

    fn look_part(&self, id: u64) -> Option<Arc<nurbix_brep::Part>> {
        self.cache.get(id)?.part.clone()
    }

    /// The layer shown is the one on the faces picked, if there is one.
    fn look_settle(&mut self) {
        let Some(t) = &self.look_tool else { return };
        let Some(b) = self.bodies.iter().find(|b| Some(b.id) == t.body) else {
            return;
        };
        let part = self.look_part(b.id);
        let k = b.looks.paint_on(part.as_deref(), &t.on);
        if let Some(t) = &mut self.look_tool {
            t.picked = k.map(Layer::Paint);
        }
    }

    /// The bodies the whole-body looks go to: those picked, or the tool's own.
    fn look_bodies(&self) -> Vec<u64> {
        let Some(id) = self.look_tool.as_ref().and_then(|t| t.body) else {
            return Vec::new();
        };
        let many = self.picked_bodies();
        match many.contains(&id) {
            true => many,
            false => vec![id],
        }
    }

    /// Gives `finish` to what is picked: the paint that is on it already, or a new one.
    pub(super) fn give_look(&mut self, name: &str, finish: Finish) {
        let Some(t) = &self.look_tool else { return };
        let (Some(id), on) = (t.body, t.on.clone()) else {
            return;
        };
        let ids = match on.is_empty() {
            true => self.look_bodies(),
            false => vec![id],
        };
        let before = self.bodies.clone();
        let mut picked = None;
        for of in ids {
            let part = self.look_part(of);
            let Some(b) = self.bodies.iter_mut().find(|b| b.id == of) else {
                continue;
            };
            let refs: Vec<FaceRef> = match &part {
                Some(p) => on.iter().filter_map(|f| FaceRef::of(p, *f)).collect(),
                None => Vec::new(),
            };
            if refs.len() < on.len() {
                continue;
            }
            let k = b.looks.paint_on(part.as_deref(), &on);
            let looks = Arc::make_mut(&mut b.looks);
            let paint = Paint {
                on: refs,
                name: name.into(),
                finish: finish.clone(),
            };
            let k = match k {
                Some(k) => {
                    looks.paints[k] = paint;
                    k
                }
                None => {
                    looks.paints.push(paint);
                    looks.paints.len() - 1
                }
            };
            if of == id {
                picked = Some(Layer::Paint(k));
            }
        }
        if let Some(t) = &mut self.look_tool {
            t.before.get_or_insert(before);
            t.picked = picked;
        }
        self.dirty = true;
        self.upload_pending = true;
    }

    /// Changes the looks of the tool's body as one step with what goes before it.
    fn change_looks(&mut self, change: impl FnOnce(&mut Looks)) {
        let Some(id) = self.look_tool.as_ref().and_then(|t| t.body) else {
            return;
        };
        let before = self.bodies.clone();
        if let Some(b) = self.bodies.iter_mut().find(|b| b.id == id) {
            change(Arc::make_mut(&mut b.looks));
        }
        if let Some(t) = &mut self.look_tool {
            t.before.get_or_insert(before);
        }
        self.dirty = true;
        self.upload_pending = true;
    }

    /// Whether all the bodies `ids` are seen through.
    pub(super) fn seen_through(&self, ids: &[u64]) -> bool {
        let through = |b: &Body| {
            let all = b.looks.paints.iter().rfind(|p| p.on.is_empty());
            all.is_some_and(|p| p.finish.clear > 0.0)
        };
        let mut of = self.bodies.iter().filter(|b| ids.contains(&b.id));
        !ids.is_empty() && of.all(through)
    }

    /// The bodies `ids` seen through, or solid again when they are.
    pub(super) fn toggle_clear(&mut self, ids: &[u64]) {
        let before = self.bodies.clone();
        let mine = |b: &&mut Body| ids.contains(&b.id);
        let to = !self.seen_through(ids);
        for b in self.bodies.iter_mut().filter(mine) {
            let looks = Arc::make_mut(&mut b.looks);
            let k = looks.paints.iter().rposition(|p| p.on.is_empty());
            match (k, to) {
                (Some(k), true) => looks.paints[k].finish.clear = 0.75,
                (None, true) => looks.paints.push(Paint {
                    on: Vec::new(),
                    name: String::new(),
                    finish: Finish {
                        clear: 0.75,
                        ..Finish::default()
                    },
                }),
                (Some(k), false) => {
                    looks.paints[k].finish.clear = 0.0;
                    // (nothing left of what this gave it)
                    if looks.paints[k].name.is_empty()
                        && looks.paints[k].finish == Finish::default()
                    {
                        looks.paints.remove(k);
                    }
                }
                (None, false) => {}
            }
        }
        self.push_undo(before);
        self.upload_pending = true;
    }

    /// Puts `picture` on face `f` of body `id` at `p` (in the world); it is then the layer
    /// being set.
    pub(super) fn stick(&mut self, picture: Pic, id: u64, f: usize, p: Vec3) {
        let Some(part) = self.look_part(id) else {
            self.status = tr("This body has no B-Rep faces").into();
            return;
        };
        let Some(b) = self.bodies.iter().find(|b| b.id == id) else {
            return;
        };
        let back = b.world_xform().inverse();
        let at = back.point(p);
        let Some(sticker) = look::sticker_on(&part, f, at, picture) else {
            return;
        };
        if let Some(t) = &mut self.look_tool {
            t.body = Some(id);
            t.on.clear();
            t.sticking = None;
        }
        let mut k = 0;
        self.change_looks(|l| {
            l.stickers.push(sticker);
            k = l.stickers.len() - 1;
        });
        if let Some(t) = &mut self.look_tool {
            t.picked = Some(Layer::Sticker(k));
        }
        self.selected = Some(id);
    }

    /// The sticker of body `id` under the point `p` (in the world) of its face `f`.
    fn sticker_at(&self, id: u64, f: usize, p: Vec3) -> Option<usize> {
        let b = self.bodies.iter().find(|b| b.id == id)?;
        let part = self.look_part(id)?;
        let q = b.world_xform().inverse().point(p);
        let n = look::outward(&part, f, q)?;
        (0..b.looks.stickers.len())
            .rev()
            .find(|k| b.looks.covers(*k, &part, f, q, n))
    }

    /// Clicks and drags of the tool in the view; whether the pointer is the tool's.
    pub(super) fn look_input(&mut self, ui: &egui::Ui, rect: Rect, resp: &egui::Response) -> bool {
        use egui::PointerButton::Primary;
        if self.look_tool.is_none() {
            return false;
        }
        let hit = |s: &Self, p| {
            let (o, dir) = s.view_ray(rect, p);
            crate::model::pick_face(&s.shown_bodies(), &s.cache, o, dir)
        };
        if resp.drag_started_by(Primary) {
            let from = ui.input(|i| i.pointer.press_origin());
            let on = from.and_then(|p| hit(self, p));
            let taken = on.and_then(|(id, f, p)| Some((id, self.sticker_at(id, f, p)?)));
            if let (Some((id, k)), Some(t)) = (taken, &mut self.look_tool) {
                (t.body, t.picked, t.dragged) = (Some(id), Some(Layer::Sticker(k)), true);
                t.on.clear();
                self.selected = Some(id);
            }
        }
        let dragged = self.look_tool.as_ref().is_some_and(|t| t.dragged);
        if dragged {
            let now = (resp.interact_pointer_pos()).filter(|_| resp.dragged_by(Primary));
            let Some(p) = now else {
                if let Some(t) = &mut self.look_tool {
                    t.dragged = false;
                }
                return true;
            };
            let of = self
                .look_tool
                .as_ref()
                .and_then(|t| Some((t.body?, t.picked?)));
            if let (Some((id, Layer::Sticker(k))), Some((on, f, p))) = (of, hit(self, p)) {
                if on == id {
                    self.take_sticker(k, f, p);
                }
            }
            return true;
        }
        if !resp.clicked_by(Primary) {
            return false;
        }
        let Some(p) = resp.interact_pointer_pos() else {
            return false;
        };
        let more = ui.input(|i| i.modifiers.command || i.modifiers.shift);
        let on = hit(self, p);
        self.look_click(on, more);
        true
    }

    /// Sticker `k` of the tool's body goes to `p` on its face `f`.
    fn take_sticker(&mut self, k: usize, f: usize, p: Vec3) {
        let Some(id) = self.look_tool.as_ref().and_then(|t| t.body) else {
            return;
        };
        let (Some(part), Some(b)) = (self.look_part(id), self.bodies.iter().find(|b| b.id == id))
        else {
            return;
        };
        let at = b.world_xform().inverse().point(p);
        let (Some(on), Some(n)) = (FaceRef::of(&part, f), look::outward(&part, f, at)) else {
            return;
        };
        self.change_looks(|l| {
            if let Some(s) = l.stickers.get_mut(k) {
                (s.on, s.at, s.facing) = (on, [at.x, at.y, at.z], [n.x, n.y, n.z]);
            }
        });
    }

    /// A click in the view on a face (or beside all): `more` with those picked before.
    pub(super) fn look_click(&mut self, on: Option<(u64, usize, Vec3)>, more: bool) {
        self.upload_pending = true;
        let Some(t) = &mut self.look_tool else { return };
        let Some((id, f, p)) = on else {
            t.on.clear();
            t.sticking = None;
            t.taking = false;
            self.look_settle();
            return;
        };
        if let Some(pic) = t.sticking.take() {
            self.stick(pic, id, f, p);
            return;
        }
        if t.taking {
            t.taking = false;
            self.take_look_of(id);
            return;
        }
        if !more {
            if let Some(k) = self.sticker_at(id, f, p) {
                if let Some(t) = &mut self.look_tool {
                    (t.body, t.picked) = (Some(id), Some(Layer::Sticker(k)));
                    t.on.clear();
                }
                self.selected = Some(id);
                return;
            }
        }
        let faces = self.look_part(id).is_some();
        let Some(t) = &mut self.look_tool else { return };
        if t.body != Some(id) {
            t.on.clear();
        }
        t.body = Some(id);
        match t.on.iter().position(|x| *x == f) {
            _ if !faces => t.on.clear(),
            Some(i) if more => {
                t.on.remove(i);
            }
            _ if more => t.on.push(f),
            Some(_) if t.on.len() == 1 => t.on.clear(),
            _ => t.on = vec![f],
        }
        if !self.picked_bodies().contains(&id) {
            self.pick_bodies(&[id]);
        }
        self.look_settle();
    }

    /// The tool's bodies look as body `id` does all over.
    fn take_look_of(&mut self, id: u64) {
        let Some(from) = self.bodies.iter().find(|b| b.id == id) else {
            return;
        };
        let color = from.color;
        let all: Vec<Paint> = (from.looks.paints.iter())
            .filter(|p| p.on.is_empty())
            .cloned()
            .collect();
        let to = self.look_bodies();
        let before = self.bodies.clone();
        for b in self.bodies.iter_mut().filter(|b| to.contains(&b.id)) {
            b.color = color;
            let l = Arc::make_mut(&mut b.looks);
            l.paints.retain(|p| !p.on.is_empty());
            l.paints.splice(0..0, all.iter().cloned());
        }
        if let Some(t) = &mut self.look_tool {
            t.before.get_or_insert(before);
        }
        self.dirty = true;
        self.upload_pending = true;
        self.look_settle();
    }

    /// Takes the layer being set off; whether there was one.
    pub(super) fn remove_look(&mut self) -> bool {
        let Some(k) = self.look_tool.as_ref().and_then(|t| t.picked) else {
            return false;
        };
        self.change_looks(|l| match k {
            Layer::Paint(k) if k < l.paints.len() => {
                l.paints.remove(k);
            }
            Layer::Sticker(k) if k < l.stickers.len() => {
                l.stickers.remove(k);
            }
            _ => {}
        });
        self.look_settle();
        true
    }

    /// The outlines of the faces picked, and of the sticker being set.
    pub(super) fn look_paint(&self, ui: &egui::Ui, rect: Rect) {
        let Some(t) = &self.look_tool else { return };
        let Some(id) = t.body else { return };
        let shown = self.shown_bodies();
        let (Some(b), Some(built)) = (shown.iter().find(|b| b.id == id), self.cache.get(id)) else {
            return;
        };
        let Some(part) = built.part.as_deref() else {
            return;
        };
        let wx = b.world_xform();
        let accent = crate::ui::palette(ui.ctx()).accent;
        let paint = ui.painter().with_clip_rect(rect);
        let line = |pts: &[Vec3]| {
            for w in pts.windows(2) {
                let ends = [w[0], w[1]].map(|p| self.on_screen(rect, wx.point(p)));
                if let [Some(a), Some(b)] = ends {
                    paint.line_segment([a, b], Stroke::new(2.5, accent));
                }
            }
        };
        if !t.on.is_empty() {
            let edges = part.edges();
            let place = |e: &Arc<nurbix_brep::Edge>| edges.iter().position(|x| Arc::ptr_eq(x, e));
            for f in t.on.iter().filter_map(|f| part.faces.get(*f)) {
                for c in f.loops.iter().flat_map(|l| &l.coedges) {
                    if let Some(p) = place(&c.edge).and_then(|k| built.edge_polys.get(k)) {
                        line(p);
                    }
                }
            }
        }
        if let Some(Layer::Sticker(k)) = t.picked {
            if let Some(rim) = b.looks.rim(k, part) {
                line(&rim);
            }
        }
    }

    pub(super) fn looks_ui(&mut self, ctx: &egui::Context) {
        let Some(t) = self.look_tool.take() else {
            return;
        };
        let body = t
            .body
            .and_then(|id| self.bodies.iter().find(|b| b.id == id));
        let mut open = true;
        let mut ask = None;
        let mut color = None;
        let mut group = t.group;
        let many = match body {
            Some(b) if t.on.is_empty() && self.picked_bodies().contains(&b.id) => {
                self.picked_bodies().len()
            }
            _ => 1,
        };
        let balls = self.swatches.get(ctx);
        crate::ui::task_window(tr("Paint and finish"))
            .open(&mut open)
            .show(ctx, |ui| {
                let pal = crate::ui::palette(ui.ctx());
                let Some(b) = body else {
                    ui.weak(tr("Click a body, or a face of it."));
                    return;
                };
                egui::Frame::new()
                    .fill(pal.accent_soft)
                    .corner_radius(6.0)
                    .inner_margin(8.0)
                    .show(ui, |ui| {
                        ui.set_width(ui.available_width());
                        ui.small(&b.name);
                        if t.sticking.is_some() {
                            ui.label(tr("Click where the picture goes"));
                        } else if t.taking {
                            ui.label(tr("Click the body to take the look of"));
                        } else if t.on.is_empty() {
                            ui.label(match many {
                                1 => tr("The whole body").to_string(),
                                n => tf!("{} whole bodies", n),
                            });
                            ui.small(tr("Click a face to paint it alone, Ctrl + click for more"));
                        } else {
                            ui.horizontal_wrapped(|ui| {
                                ui.label(match t.on.len() {
                                    1 => tr("1 face").to_string(),
                                    n => tf!("{} faces", n),
                                });
                                if ui.small_button(tr("The whole body")).clicked() {
                                    ask = Some(Ask::Whole);
                                }
                            });
                            ui.small(tr("Ctrl + click adds faces"));
                        }
                    });
                ui.add_space(4.0);
                if let Some(s) = match t.picked {
                    Some(Layer::Sticker(k)) => b.looks.stickers.get(k),
                    _ => None,
                } {
                    if let Some(a) = sticker_ui(ui, s) {
                        ask = Some(a);
                    }
                } else {
                    // the ready-made looks
                    ui.horizontal_wrapped(|ui| {
                        for (i, g) in look::GROUPS.iter().enumerate() {
                            if ui.selectable_label(group == i, tr(g)).clicked() {
                                group = i;
                            }
                        }
                    });
                    let now = match t.picked {
                        Some(Layer::Paint(k)) => b.looks.paints.get(k),
                        _ => None,
                    };
                    let all: Vec<(usize, &'static Ready)> = (look::READY.iter().enumerate())
                        .filter(|(_, r)| r.group == look::GROUPS[group])
                        .collect();
                    ui.horizontal_wrapped(|ui| {
                        ui.spacing_mut().item_spacing = vec2(5.0, 5.0);
                        for (i, r) in all {
                            let on = now.is_some_and(|p| p.name == r.name);
                            if ball(ui, balls, i, on).clicked() {
                                ask = Some(Ask::Ready(r));
                            }
                        }
                    });
                    ui.add_space(4.0);
                    // what is on the faces picked, or what they have from the body
                    let whole = b.looks.paints.iter().rfind(|p| p.on.is_empty());
                    let have = now.or(whole).map(|p| p.finish.clone()).unwrap_or_default();
                    let mut f = have.clone();
                    let (c, a) = finish_ui(ui, b, &mut f, t.on.is_empty());
                    color = c;
                    ask = ask.take().or(a);
                    if f != have {
                        ask = Some(Ask::Set(f));
                    }
                    if now.is_some() && ui.button(tr("Remove this look")).clicked() {
                        ask = t.picked.map(Ask::Remove);
                    }
                }
                ui.separator();
                ui.horizontal_wrapped(|ui| {
                    if ui
                        .button(tr("Stick a picture on…"))
                        .on_hover_text(tr("a label, a sign or a screen: a PNG or JPEG file"))
                        .clicked()
                    {
                        ask = Some(Ask::Stick);
                    }
                    if ui
                        .button(tr("Take from a body"))
                        .on_hover_text(tr("the color and look of the body clicked next"))
                        .clicked()
                    {
                        ask = Some(Ask::Take);
                    }
                });
                let n = b.looks.paints.len() + b.looks.stickers.len();
                if n > 0 {
                    ui.add_space(2.0);
                    ui.small(tf!("On this body: {}", n));
                    let paints = b.looks.paints.iter().enumerate();
                    let paints = paints.map(|(k, p)| (Layer::Paint(k), paint_name(p)));
                    let stuck = b.looks.stickers.iter().enumerate().map(|(k, s)| {
                        let name = tf!("Picture, {} wide", crate::units::length(s.width));
                        (Layer::Sticker(k), name)
                    });
                    for (k, name) in paints.chain(stuck) {
                        ui.horizontal(|ui| {
                            let r = icons::button(ui, Icon::Cross, None, 13.0, false, true);
                            if r.on_hover_text(tr("Remove")).clicked() {
                                ask = Some(Ask::Remove(k));
                            }
                            if ui.selectable_label(t.picked == Some(k), name).clicked() {
                                ask = Some(Ask::Pick(k));
                            }
                        });
                    }
                    if ui.small_button(tr("Take all of it off")).clicked() {
                        ask = Some(Ask::Plain);
                    }
                }
            });
        let faces = t.on.clone();
        self.look_tool = Some(LookTool { group, ..t });
        if let Some(c) = color {
            self.color_bodies(c);
        }
        if let Some(a) = ask {
            self.look_asked(a, &faces);
        }
        // a change is one step to undo, from when it begins until it is let go
        let busy = ctx.egui_wants_keyboard_input() || ctx.input(|i| i.pointer.any_down());
        if !busy {
            let before = self.look_tool.as_mut().and_then(|t| t.before.take());
            if let Some(before) = before {
                self.push_undo(before);
                // (so that the undo button is seen to take it)
                ctx.request_repaint();
            }
        }
        if !open {
            self.close_looks();
        }
    }

    /// The colour of the bodies themselves.
    fn color_bodies(&mut self, c: [f32; 3]) {
        let ids = self.look_bodies();
        let before = self.bodies.clone();
        for b in self.bodies.iter_mut().filter(|b| ids.contains(&b.id)) {
            b.color = c;
        }
        if let Some(t) = &mut self.look_tool {
            t.before.get_or_insert(before);
        }
        self.dirty = true;
        self.upload_pending = true;
    }

    fn look_asked(&mut self, a: Ask, faces: &[usize]) {
        match a {
            Ask::Ready(r) => self.give_look(r.name, r.finish()),
            Ask::Set(f) => {
                // (a ready-made look keeps its name while only its size or colour is set)
                let name = self.look_name(&f);
                self.give_look(&name, f);
            }
            Ask::Sticker(s) => {
                let k = self.look_tool.as_ref().and_then(|t| t.picked);
                if let Some(Layer::Sticker(k)) = k {
                    self.change_looks(|l| {
                        if let Some(was) = l.stickers.get_mut(k) {
                            *was = s;
                        }
                    });
                }
            }
            Ask::Remove(k) => {
                if let Some(t) = &mut self.look_tool {
                    t.picked = Some(k);
                }
                self.remove_look();
            }
            Ask::Pick(k) => {
                let Some(id) = self.look_tool.as_ref().and_then(|t| t.body) else {
                    return;
                };
                let part = self.look_part(id);
                let b = self.bodies.iter().find(|b| b.id == id);
                let on = match (k, b, &part) {
                    (Layer::Paint(k), Some(b), Some(part)) => {
                        let p = b.looks.paints.get(k);
                        let on = p.into_iter().flat_map(|p| &p.on);
                        on.flat_map(|f| look::faces_of(part, f)).collect()
                    }
                    _ => Vec::new(),
                };
                if let Some(t) = &mut self.look_tool {
                    (t.picked, t.on) = (Some(k), on);
                }
            }
            Ask::Whole => {
                if let Some(t) = &mut self.look_tool {
                    t.on.clear();
                }
                self.look_settle();
            }
            Ask::Stick => match picked_picture() {
                Some(Ok(p)) => {
                    if let Some(t) = &mut self.look_tool {
                        t.sticking = Some(p);
                    }
                }
                Some(Err(e)) => self.status = e,
                None => {}
            },
            Ask::Take => {
                if let Some(t) = &mut self.look_tool {
                    t.taking = true;
                }
            }
            Ask::Plain => {
                self.change_looks(|l| *l = Looks::default());
                self.look_settle();
            }
        }
        let _ = faces;
    }

    /// The name a look keeps when it becomes `f`: that of the ready-made one it still is but
    /// for its colour and its pattern's size.
    fn look_name(&self, f: &Finish) -> String {
        let t = self.look_tool.as_ref();
        let now = t.and_then(|t| {
            let b = self.bodies.iter().find(|b| Some(b.id) == t.body)?;
            match t.picked? {
                Layer::Paint(k) => b.looks.paints.get(k),
                Layer::Sticker(_) => None,
            }
        });
        let Some(r) = now.and_then(|p| Ready::named(&p.name)) else {
            return String::new();
        };
        let of = r.finish();
        let same = (f.metallic, f.roughness, f.clear, f.glow)
            == (of.metallic, of.roughness, of.clear, of.glow)
            && f.cover.as_ref().map(|c| &c.what) == of.cover.as_ref().map(|c| &c.what);
        if same { r.name } else { "" }.into()
    }
}

/// The `i`th ready-made look as a ball to click.
fn ball(ui: &mut egui::Ui, made: Option<egui::TextureId>, i: usize, on: bool) -> egui::Response {
    let pal = crate::ui::palette(ui.ctx());
    let (rect, resp) = ui.allocate_exact_size(vec2(SHOWN, SHOWN), egui::Sense::click());
    if on || resp.hovered() {
        let (fill, line) = match on {
            true => (pal.accent_soft, pal.accent),
            false => (pal.surface, pal.border),
        };
        let stroke = Stroke::new(1.0, line);
        ui.painter()
            .rect(rect, 6.0, fill, stroke, egui::StrokeKind::Inside);
    }
    if let Some(t) = made {
        let inner = rect.shrink(4.0);
        egui::Image::new((t, inner.size()))
            .uv(on_picture(i))
            .corner_radius(0.5 * inner.width())
            .paint_at(ui, inner);
    }
    resp.on_hover_text(tr(look::READY[i].name))
}

/// A share from none to all.
fn share(ui: &mut egui::Ui, label: &str, hint: &str, v: &mut f32) {
    ui.label(tr(label)).on_hover_text(tr(hint));
    ui.add(egui::Slider::new(v, 0.0..=1.0).fixed_decimals(2));
    ui.end_row();
}

/// What a finish is set to; gives a colour chosen for the body itself and what else is asked.
fn finish_ui(
    ui: &mut egui::Ui,
    b: &Body,
    f: &mut Finish,
    whole: bool,
) -> (Option<[f32; 3]>, Option<Ask>) {
    let mut body = None;
    egui::Grid::new("finish").num_columns(2).show(ui, |ui| {
        ui.label(tr("Color"));
        ui.horizontal(|ui| {
            let mut c = f.color.unwrap_or(b.color);
            if ui.color_edit_button_rgb(&mut c).changed() {
                match whole && f.color.is_none() {
                    true => body = Some(c),
                    false => f.color = Some(c),
                }
            }
            if f.color.is_some() {
                let r = ui.small_button(tr("As the body"));
                if r.on_hover_text(tr("the body's own color")).clicked() {
                    f.color = None;
                }
            }
        });
        ui.end_row();
        share(
            ui,
            "Metallic",
            "0: paint or plastic, 1: bare metal",
            &mut f.metallic,
        );
        share(ui, "Roughness", "0: a mirror, 1: matte", &mut f.roughness);
        share(ui, "See-through", "0: solid, 1: glass", &mut f.clear);
        ui.label(tr("Gives light")).on_hover_text(tr(
            "how strongly it shines in its own color: a lamp, a display",
        ));
        ui.add(
            egui::DragValue::new(&mut f.glow)
                .speed(0.05)
                .range(0.0..=100.0),
        );
        ui.end_row();
        ui.label(tr("Pattern"));
        let name = match f.cover.as_ref().map(|c| &c.what) {
            None => tr("none").to_string(),
            Some(What::Pattern(p)) => tr(p.name()).to_string(),
            Some(What::Picture(_)) => tr("a picture").to_string(),
        };
        egui::ComboBox::from_id_salt("pattern")
            .selected_text(name)
            .show_ui(ui, |ui| {
                if ui.selectable_label(f.cover.is_none(), tr("none")).clicked() {
                    f.cover = None;
                }
                for p in Pattern::ALL {
                    let on = f.cover.as_ref().is_some_and(|c| c.what == What::Pattern(p));
                    if ui.selectable_label(on, tr(p.name())).clicked() {
                        f.cover = Some(Cover::of(p));
                    }
                }
                let on = matches!(&f.cover, Some(c) if matches!(c.what, What::Picture(_)));
                if ui.selectable_label(on, tr("a picture…")).clicked() {
                    if let Some(Ok(p)) = picked_picture() {
                        f.cover = Some(Cover {
                            what: What::Picture(p),
                            size: 50.0,
                            turn: 0.0,
                            depth: 0.0,
                        });
                    }
                }
            });
        ui.end_row();
        if let Some(c) = &mut f.cover {
            let picture = matches!(c.what, What::Picture(_));
            ui.label(tr(if picture { "Width" } else { "Spacing" }));
            ui.add(crate::units::len(&mut c.size).speed(0.1).range(0.01..=1e5));
            ui.end_row();
            ui.label(tr("Turn (°)"));
            ui.add(
                egui::DragValue::new(&mut c.turn)
                    .speed(1.0)
                    .range(-180.0..=180.0),
            );
            ui.end_row();
            if !picture {
                ui.label(tr("Height"))
                    .on_hover_text(tr("how high the pattern stands; the shape stays smooth"));
                ui.add(
                    crate::units::len(&mut c.depth)
                        .speed(0.005)
                        .range(0.0..=100.0),
                );
                ui.end_row();
            }
        }
    });
    (body, None)
}

/// What a picture stuck on is set to.
fn sticker_ui(ui: &mut egui::Ui, s: &Sticker) -> Option<Ask> {
    let mut now = s.clone();
    let mut ask = None;
    ui.label(RichText::new(tr("Picture stuck on")).strong());
    ui.small(tr("Drag it in the view to move it"));
    egui::Grid::new("sticker").num_columns(2).show(ui, |ui| {
        ui.label(tr("Width"));
        ui.add(
            crate::units::len(&mut now.width)
                .speed(0.1)
                .range(0.01..=1e5),
        );
        ui.end_row();
        ui.label(tr("Turn (°)"));
        ui.add(
            egui::DragValue::new(&mut now.turn)
                .speed(1.0)
                .range(-180.0..=180.0),
        );
        ui.end_row();
        share(
            ui,
            "Covers",
            "0: not seen, 1: nothing shines through it",
            &mut now.strength,
        );
    });
    ui.checkbox(&mut now.beyond, tr("Go over to the faces beside it"));
    ui.horizontal(|ui| {
        if ui.button(tr("Another picture…")).clicked() {
            if let Some(Ok(p)) = picked_picture() {
                now.picture = p;
            }
        }
    });
    if now != *s {
        ask = Some(Ask::Sticker(now));
    }
    ask
}

#[cfg(test)]
mod tests {
    use super::*;
    use nurbix_mesh::look::{light_of, Mapping, Skin};
    use nurbix_mesh::render::{render, Material, Object, Settings, View};
    use nurbix_mesh::TriMesh;

    /// A ball of this finish, seen so that it fills the picture.
    fn swatch(finish: &Finish) -> Vec<u8> {
        let v = Vec3::new;
        let r = 30.0;
        let mut ball = nurbix_mesh::shapes::sphere(r, 96);
        ball.vertices.iter_mut().for_each(|p| p.z += r);
        ball.compute_normals();
        let map = Mapping::boxed();
        let skin = |f: &Finish, color: [f32; 3]| Skin {
            material: Material {
                color: f.color.unwrap_or(color).map(|c| light_of(c as f64)),
                metallic: f.metallic as f64,
                roughness: f.roughness as f64,
                clear: f.clear as f64,
                glow: 0.35 * f.glow as f64,
            },
            map,
            texture: f.cover.as_ref().map(|c| {
                // (a pattern larger than the ball is shown smaller)
                let mut c = c.clone();
                let small = (26.0 / c.size).min(1.0);
                c.size *= small;
                c.depth *= small.sqrt();
                c.texture()
            }),
            decals: Vec::new(),
        };
        let mut ground = Finish {
            color: Some([0.80, 0.81, 0.83]),
            cover: Some(Cover::of(Pattern::Slabs)),
            ..Finish::default()
        };
        if let Some(c) = &mut ground.cover {
            c.size = 24.0;
            c.depth = 0.2;
        }
        let far = 900.0;
        let floor = TriMesh {
            vertices: vec![
                v(-far, -far, 0.0),
                v(far, -far, 0.0),
                v(far, far, 0.0),
                v(-far, far, 0.0),
            ],
            normals: Vec::new(),
            triangles: vec![[0, 1, 2], [0, 2, 3]],
        };
        let object = |mesh: TriMesh, skin: Skin| Object {
            of: vec![0; mesh.triangles.len()],
            skins: vec![skin],
            mesh,
            ..Object::default()
        };
        let scene = [
            object(ball, skin(finish, [0.24, 0.47, 0.82])),
            object(floor, skin(&ground, [0.8; 3])),
        ];
        let eye = v(40.0, -170.0, 74.0);
        let middle = v(0.0, 0.0, r);
        let view = View {
            eye,
            target: middle,
            up: v(0.0, 0.0, 1.0),
            fov_y: 2.0 * (r / (middle - eye).length()).asin(),
            width: SWATCH,
            height: SWATCH,
        };
        let settings = Settings {
            samples: 900,
            sun: v(-0.5, -0.7, 0.9),
            floor: None,
            ..Settings::default()
        };
        render(&scene, &view, &settings).rgb
    }

    /// Points across a ball in the picture.
    const SWATCH: usize = 104;

    /// Draws the picture of the balls anew, after the ready-made looks changed:
    /// `cargo test --release -p nurbix balls -- --ignored`.
    #[test]
    #[ignore]
    fn balls() {
        let rows = look::READY.len().div_ceil(IN_ROW);
        let size = [IN_ROW * SWATCH, rows * SWATCH].map(|v| v as u32);
        let mut all = image::RgbImage::new(size[0], size[1]);
        for (i, r) in look::READY.iter().enumerate() {
            let one = swatch(&r.finish());
            let one = image::RgbImage::from_raw(SWATCH as u32, SWATCH as u32, one).unwrap();
            let (x, y) = (i % IN_ROW * SWATCH, i / IN_ROW * SWATCH);
            image::imageops::replace(&mut all, &one, x as i64, y as i64);
        }
        let mut out = std::io::Cursor::new(Vec::new());
        let jpeg = image::codecs::jpeg::JpegEncoder::new_with_quality(&mut out, 90);
        all.write_with_encoder(jpeg).unwrap();
        let to = concat!(env!("CARGO_MANIFEST_DIR"), "/../../assets/looks.jpg");
        std::fs::write(to, out.into_inner()).unwrap();
    }

    #[test]
    fn every_ready_look_has_its_ball() {
        let img = image::load_from_memory(BALLS).unwrap();
        let rows = look::READY.len().div_ceil(IN_ROW);
        let want = [IN_ROW * SWATCH, rows * SWATCH].map(|v| v as u32);
        assert_eq!([img.width(), img.height()], want);
    }
}
