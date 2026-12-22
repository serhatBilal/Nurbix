//! The model tree: the bodies in their assemblies, each with its features, the reference
//! geometry, and what was used up by a boolean folded away below.

use super::palette::Cmd;
use super::NurbixApp;
use crate::i18n::{tf, tr, tr_lead};
use crate::model::{feature_tree, leaf_name, AssemblyGroup, Body};
use crate::ui::icons::{self, Icon};
use eframe::egui::{self, pos2, vec2, Rect, Sense};
use std::collections::{HashMap, HashSet};

const ROW: f32 = 26.0;
const STEP: f32 = 14.0;

/// What a click in the model tree asks for.
#[derive(Clone)]
pub(super) enum TreeAction {
    Select(u64),
    /// Added to the selection, or taken from it.
    Toggle(u64),
    /// Show these bodies only.
    Isolate(Vec<u64>),
    Show(Vec<u64>, bool),
    ShowAll,
    Rename(u64),
    Run(u64, Cmd),
    /// Roll the body back or forward: so many of its history entries stay in force.
    Roll(u64, usize),
    /// Take a feature out, or move it one earlier.
    Remove(u64, usize),
    Raise(u64, usize),
    /// The body no longer follows those it is made from.
    Release(u64),
}

/// What the tree keeps between frames.
#[derive(Default)]
pub(super) struct TreeState {
    /// Bodies whose features are shown (the selected one's always are).
    open: HashSet<u64>,
    /// Folded groups, by path ("" the used bodies, open only when asked for).
    folded: HashSet<String>,
    used_open: bool,
    filter: String,
    /// The body being renamed and its new name.
    rename: Option<(u64, String, bool)>,
}

/// The icon of a body in the tree, by what it is.
fn body_icon(label: &str) -> Icon {
    match label {
        "Box" => Icon::Box,
        "Cylinder" => Icon::Cylinder,
        "Sphere" => Icon::Sphere,
        "Cone" => Icon::Cone,
        "Torus" => Icon::Torus,
        "Boolean" => Icon::Boolean,
        "Chamfer" => Icon::Chamfer,
        "Fillet" | "Corner blend" => Icon::Fillet,
        "Shell" => Icon::Shell,
        "Sketch" => Icon::Sketch,
        "Mesh" => Icon::MeshSolid,
        "Pattern" => Icon::Pattern,
        "Standard part" => Icon::StandardPart,
        "Thread" => Icon::Thread,
        "Surface" => Icon::Plane,
        "Skin surface" | "Coons surface" | "Gordon surface" | "Fill" | "Blend surface"
        | "Offset surface" | "Extend surface" | "Trim surface" | "Match surface" => Icon::Plane,
        "Thicken" => Icon::Thicken,
        "Mirror image" | "Mirror and join" => Icon::Mirror,
        "Mold core" | "Mold cavity" => Icon::Mold,
        "Flat pattern" => Icon::Sheet,
        "Sheet metal" => Icon::Sheet,
        _ => Icon::Box,
    }
}

/// The icon of a feature, by how the history names it (in English).
fn feature_icon(name: &str) -> Icon {
    if name.contains(" surface") {
        return Icon::Plane;
    }
    let first = name.split_whitespace().next().unwrap_or("");
    match first {
        "Fillet" | "Corner" => Icon::Fillet,
        "Chamfer" => Icon::Chamfer,
        "Shell" => Icon::Shell,
        "Hole" => Icon::Hole,
        "Cut" => Icon::Pocket,
        "Add" => Icon::Plane,
        "Intersect" => Icon::Boolean,
        "Pattern" => Icon::Pattern,
        "Mirror" => Icon::Mirror,
        "Thread" => Icon::Thread,
        "Move" => Icon::MoveFace,
        "Draft" => Icon::Draft,
        "Delete" => Icon::Cross,
        _ => body_icon(first),
    }
}

/// A row's look and what the pointer does on it.
struct Row<'a> {
    depth: f32,
    /// Whether it opens, and is open.
    fold: Option<bool>,
    icon: Icon,
    text: &'a str,
    selected: bool,
    faint: bool,
    bad: bool,
    /// Whether what it stands for is shown (its eye); `None` without an eye.
    eye: Option<bool>,
    /// Small signs at the right, before the eye.
    signs: &'a [Icon],
}

/// What was clicked of a row.
struct Hit {
    resp: egui::Response,
    fold: bool,
    eye: bool,
}

fn row(ui: &mut egui::Ui, r: &Row) -> Hit {
    let pal = crate::ui::palette(ui.ctx());
    let (rect, resp) = ui.allocate_exact_size(vec2(ui.available_width(), ROW), Sense::click());
    let over = ui.rect_contains_pointer(rect);
    if r.selected {
        ui.painter().rect_filled(rect, 5.0, pal.accent_soft);
    } else if over {
        ui.painter().rect_filled(rect, 5.0, pal.surface_hover);
    }
    let ink = if r.bad {
        pal.danger
    } else if r.faint {
        pal.text_faint
    } else {
        pal.text
    };
    let mid = rect.center().y;
    let mut x = rect.left() + 2.0 + r.depth * STEP;
    let spot = |x: f32, s: f32| Rect::from_center_size(pos2(x, mid), vec2(s, s));
    let mut fold = false;
    if let Some(open) = r.fold {
        let at = spot(x + 8.0, 16.0);
        let c = at.center();
        let pts = if open {
            [vec2(-3.5, -1.5), vec2(3.5, -1.5), vec2(0.0, 3.0)]
        } else {
            [vec2(-1.5, -3.5), vec2(3.0, 0.0), vec2(-1.5, 3.5)]
        };
        ui.painter().add(egui::Shape::convex_polygon(
            pts.map(|p| c + p).to_vec(),
            pal.text_dim,
            egui::Stroke::NONE,
        ));
        fold = ui
            .interact(at, resp.id.with("fold"), Sense::click())
            .clicked();
    }
    x += 18.0;
    icons::paint(ui.painter(), spot(x + 9.0, 17.0), r.icon, ink);
    x += 23.0;
    let mut right = rect.right() - 4.0;
    let mut eye = false;
    if let Some(shown) = r.eye {
        let at = spot(right - 9.0, 18.0);
        let e = ui.interact(at, resp.id.with("eye"), Sense::click());
        if over || !shown {
            let c = if e.hovered() {
                pal.accent
            } else {
                pal.text_dim
            };
            let i = if shown { Icon::Eye } else { Icon::EyeOff };
            icons::paint(ui.painter(), at.shrink(1.5), i, c);
        }
        eye = e
            .on_hover_text(tr(if shown { "Hide" } else { "Show" }))
            .clicked();
        right -= 22.0;
    }
    for s in r.signs {
        icons::paint(ui.painter(), spot(right - 7.0, 13.0), *s, pal.text_dim);
        right -= 17.0;
    }
    let mut job = egui::text::LayoutJob::simple_singleline(
        r.text.to_string(),
        egui::FontId::proportional(13.0),
        ink,
    );
    job.wrap = egui::text::TextWrapping::truncate_at_width((right - x - 4.0).max(10.0));
    let galley = ui.painter().layout_job(job);
    ui.painter()
        .galley(pos2(x, mid - galley.size().y * 0.5), galley, ink);
    resp.widget_info(|| egui::WidgetInfo::selected(egui::Role::Button, true, r.selected, r.text));
    Hit { resp, fold, eye }
}

/// What the rows are drawn from.
struct Rows<'a> {
    app: &'a NurbixApp,
    /// What each body hangs on, by name.
    needs: HashMap<u64, Vec<(String, bool)>>,
    act: Option<TreeAction>,
    state: TreeState,
}

impl Rows<'_> {
    fn group(&mut self, ui: &mut egui::Ui, node: &AssemblyGroup, depth: f32) {
        for g in &node.groups {
            let bodies = &self.app.bodies;
            let ids: Vec<u64> = g.members().iter().map(|&i| bodies[i].id).collect();
            let shown = g.members().iter().any(|&i| bodies[i].visible);
            let open = !self.state.folded.contains(&g.path);
            let text = format!("{}  ({})", g.name, ids.len());
            let hit = row(
                ui,
                &Row {
                    depth,
                    fold: Some(open),
                    icon: Icon::Explode,
                    text: &text,
                    selected: false,
                    faint: !shown,
                    bad: false,
                    eye: Some(shown),
                    signs: &[],
                },
            );
            if hit.eye {
                self.act = Some(TreeAction::Show(ids.clone(), !shown));
            } else if hit.fold || hit.resp.clicked() {
                if open {
                    self.state.folded.insert(g.path.clone());
                } else {
                    self.state.folded.remove(&g.path);
                }
            }
            hit.resp.on_hover_text(&g.path).context_menu(|ui| {
                for (name, a) in [
                    ("Show only this group", TreeAction::Isolate(ids.clone())),
                    ("Show group", TreeAction::Show(ids.clone(), true)),
                    ("Hide group", TreeAction::Show(ids.clone(), false)),
                ] {
                    if ui.button(tr(name)).clicked() {
                        self.act = Some(a);
                        ui.close();
                    }
                }
            });
            if open {
                self.group(ui, g, depth + 1.0);
            }
        }
        let app = self.app;
        for &i in &node.bodies {
            if !app.bodies[i].used {
                self.body(ui, &app.bodies[i], depth);
            }
        }
    }

    fn body(&mut self, ui: &mut egui::Ui, b: &Body, depth: f32) {
        let sel = self.app.selected == Some(b.id);
        let open = sel || self.state.open.contains(&b.id);
        // (a row out of sight takes its place without being drawn: thousands a frame otherwise)
        if !open && !self.needs.contains_key(&b.id) {
            let size = vec2(ui.available_width(), ROW);
            if !ui.is_rect_visible(Rect::from_min_size(ui.cursor().min, size)) {
                ui.allocate_space(size);
                return;
            }
        }
        if self.renaming(ui, b, depth) {
            return;
        }
        let (features, active) = if open {
            feature_tree(b)
        } else {
            (Vec::new(), 0)
        };
        let folds = !matches!(
            b.geom,
            crate::model::Geometry::Mesh(_) | crate::model::Geometry::Box { .. }
        );
        let failed = self.app.cache.get(b.id).and_then(|c| c.error.clone());
        let signs: &[Icon] = if b.has_mates() { &[Icon::Mate] } else { &[] };
        let hit = row(
            ui,
            &Row {
                depth,
                fold: (features.len() > 1 || (!open && folds)).then_some(open),
                icon: body_icon(b.geom.label()),
                text: leaf_name(&b.name),
                selected: sel || self.app.also().contains(&b.id),
                faint: !b.visible,
                bad: failed.is_some(),
                eye: Some(b.visible),
                signs,
            },
        );
        let Hit { resp, fold, eye } = hit;
        if eye {
            self.act = Some(TreeAction::Show(vec![b.id], !b.visible));
        } else if fold {
            if !self.state.open.remove(&b.id) {
                self.state.open.insert(b.id);
            }
        } else if resp.double_clicked() {
            self.act = Some(TreeAction::Rename(b.id));
        } else if resp.clicked() {
            let add = ui.input(|i| i.modifiers.command || i.modifiers.shift);
            self.act = Some(if add {
                TreeAction::Toggle(b.id)
            } else {
                TreeAction::Select(b.id)
            });
        }
        let resp = resp.on_hover_ui(|ui| {
            ui.label(&b.name);
            ui.weak(tr(b.geom.label()));
            if let Some(e) = &failed {
                ui.colored_label(crate::ui::palette(ui.ctx()).danger, e);
            }
        });
        resp.context_menu(|ui| self.body_menu(ui, b));
        if features.len() > 1 {
            for (k, f) in features.iter().enumerate() {
                self.feature(ui, b.id, (k, f), active, depth + 1.0);
                if k + 1 == active && active < features.len() {
                    self.rollback_bar(ui, b.id, depth + 1.0);
                }
            }
        }
        if let Some(needs) = self.needs.get(&b.id) {
            // (one line for a body sewn of many surfaces)
            let followed = needs.iter().filter(|(_, follows)| *follows).count();
            let many = (followed > 3).then(|| (tf!("{} bodies", followed), true));
            let shown = needs
                .iter()
                .filter(|(_, follows)| !(*follows && followed > 3));
            for (name, follows) in shown.chain(&many) {
                row(
                    ui,
                    &Row {
                        depth: depth + 1.0,
                        fold: None,
                        icon: if *follows { Icon::Copy } else { Icon::Mate },
                        text: &if *follows {
                            tf!("follows {}", name)
                        } else {
                            tf!("needs {} (mate)", name)
                        },
                        selected: false,
                        faint: true,
                        bad: false,
                        eye: None,
                        signs: &[],
                    },
                );
            }
        }
    }

    fn body_menu(&mut self, ui: &mut egui::Ui, b: &Body) {
        let several = self.app.picked_bodies();
        let ids = if several.contains(&b.id) {
            several
        } else {
            vec![b.id]
        };
        let entries = [
            (Icon::Pencil, "Rename", TreeAction::Rename(b.id)),
            (
                Icon::Copy,
                "Duplicate",
                TreeAction::Run(b.id, Cmd::Duplicate),
            ),
            (
                Icon::Eye,
                "Isolate (hide others)",
                TreeAction::Isolate(ids.clone()),
            ),
            (
                if b.visible { Icon::EyeOff } else { Icon::Eye },
                if b.visible { "Hide" } else { "Show" },
                TreeAction::Show(ids, !b.visible),
            ),
            (Icon::Trash, "Delete", TreeAction::Run(b.id, Cmd::Delete)),
        ];
        for (icon, name, a) in entries {
            if icons::row(ui, icon, tr(name), false).clicked() {
                self.act = Some(a);
                ui.close();
            }
        }
        let follows = self
            .needs
            .get(&b.id)
            .is_some_and(|n| n.iter().any(|(_, follows)| *follows));
        if follows {
            let r = icons::row(ui, Icon::Check, tr("Stop following"), false).on_hover_text(tr(
                "keep the shape as it is now, whatever becomes of the bodies it is made from",
            ));
            if r.clicked() {
                self.act = Some(TreeAction::Release(b.id));
                ui.close();
            }
        }
    }

    /// The row as a field while the body is renamed.
    fn renaming(&mut self, ui: &mut egui::Ui, b: &Body, depth: f32) -> bool {
        let Some((id, text, fresh)) = &mut self.state.rename else {
            return false;
        };
        if *id != b.id {
            return false;
        }
        let r = ui
            .horizontal(|ui| {
                ui.add_space(depth * STEP + 38.0);
                ui.add(egui::TextEdit::singleline(text).desired_width(f32::INFINITY))
            })
            .inner;
        if std::mem::take(fresh) {
            r.request_focus();
        }
        true
    }

    fn feature(
        &mut self,
        ui: &mut egui::Ui,
        id: u64,
        (k, name): (usize, &str),
        active: usize,
        depth: f32,
    ) {
        let hit = row(
            ui,
            &Row {
                depth,
                fold: None,
                icon: feature_icon(name),
                text: &tr_lead(name),
                selected: false,
                faint: k >= active,
                bad: false,
                eye: None,
                signs: &[],
            },
        );
        if hit.resp.clicked() {
            self.act = Some(TreeAction::Select(id));
        }
        hit.resp.context_menu(|ui| {
            for (icon, text, a, ok) in [
                (
                    Icon::Undo,
                    "Roll back to here",
                    TreeAction::Roll(id, k + 1),
                    k + 1 != active,
                ),
                (
                    Icon::Redo,
                    "Roll forward to the end",
                    TreeAction::Roll(id, usize::MAX),
                    k + 1 >= active,
                ),
                (
                    Icon::Up,
                    "Move earlier",
                    TreeAction::Raise(id, k),
                    k > 1 && k < active,
                ),
                (
                    Icon::Trash,
                    "Remove this feature",
                    TreeAction::Remove(id, k),
                    k > 0 && k < active,
                ),
            ] {
                let r = ui.add_enabled_ui(ok, |ui| icons::row(ui, icon, tr(text), false));
                if r.inner.clicked() {
                    self.act = Some(a);
                    ui.close();
                }
            }
        });
    }

    /// The line the history is rolled back to; a click rolls it forward.
    fn rollback_bar(&mut self, ui: &mut egui::Ui, id: u64, depth: f32) {
        let pal = crate::ui::palette(ui.ctx());
        let (rect, resp) = ui.allocate_exact_size(vec2(ui.available_width(), 18.0), Sense::click());
        let x = rect.left() + depth * STEP + 20.0;
        let y = rect.center().y;
        ui.painter().line_segment(
            [pos2(x, y), pos2(rect.right() - 4.0, y)],
            egui::Stroke::new(2.0, pal.warn),
        );
        let galley = ui.painter().layout_no_wrap(
            tr("rolled back to here").to_string(),
            egui::FontId::proportional(11.0),
            pal.warn,
        );
        let at = Rect::from_min_size(pos2(x + 12.0, y - galley.size().y * 0.5), galley.size());
        ui.painter()
            .rect_filled(at.expand2(vec2(5.0, 0.0)), 0.0, pal.panel);
        ui.painter().galley(at.min, galley, pal.warn);
        if resp.on_hover_text(tr("Roll forward to the end")).clicked() {
            self.act = Some(TreeAction::Roll(id, usize::MAX));
        }
    }
}

impl NurbixApp {
    /// The bodies selected beside [`Self::selected`].
    pub(super) fn also(&self) -> &[u64] {
        if self.also.0 == self.selected {
            &self.also.1
        } else {
            &[]
        }
    }

    /// Every body selected, the main one first.
    pub(super) fn picked_bodies(&self) -> Vec<u64> {
        self.selected
            .into_iter()
            .chain(self.also().iter().copied())
            .collect()
    }

    /// Selects these bodies, the first the main one.
    pub(super) fn pick_bodies(&mut self, ids: &[u64]) {
        self.selected = ids.first().copied();
        self.also = (self.selected, ids.iter().skip(1).copied().collect());
        self.upload_pending = true;
    }

    /// Body `id` added to the selection, or taken from it.
    pub(super) fn toggle_body(&mut self, id: u64) {
        let mut ids = self.picked_bodies();
        if ids.contains(&id) {
            ids.retain(|x| *x != id);
        } else {
            ids.insert(0, id);
        }
        self.pick_bodies(&ids);
    }

    pub(super) fn tree_ui(&mut self, ui: &mut egui::Ui) {
        let pal = crate::ui::palette(ui.ctx());
        let mut state = std::mem::take(&mut self.tree);
        ui.add_space(4.0);
        ui.horizontal(|ui| {
            ui.set_min_height(26.0);
            ui.add_space(4.0);
            ui.label(egui::RichText::new(tr("Model")).size(13.0).color(pal.text));
            ui.weak(self.bodies.len().to_string());
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                let hidden = self.bodies.iter().any(|b| !b.visible && !b.used);
                let r = icons::button(ui, Icon::Eye, None, 15.0, false, hidden);
                if r.on_hover_text(tr("Show all")).clicked() {
                    self.tree_act(TreeAction::ShowAll);
                }
            });
        });
        ui.separator();
        if self.bodies.len() > 8 {
            ui.add(
                egui::TextEdit::singleline(&mut state.filter)
                    .hint_text(tr("Filter by name"))
                    .desired_width(f32::INFINITY),
            );
        } else {
            state.filter.clear();
        }
        // what each body hangs on (by name), for the rows under it
        let mut needs: HashMap<u64, Vec<(String, bool)>> = HashMap::new();
        let deps = crate::model::dependencies(&self.bodies);
        if !deps.is_empty() {
            let names: HashMap<u64, &str> = self
                .bodies
                .iter()
                .map(|b| (b.id, b.name.as_str()))
                .collect();
            for (from, to, how) in deps {
                if let Some(name) = names.get(&to) {
                    let list = needs.entry(from).or_default();
                    list.push((leaf_name(name).to_string(), how == "link"));
                }
            }
        }
        for b in self.bodies.iter() {
            for id in crate::place::planes_under(&b.geom) {
                if let Some(r) = crate::place::reference(&self.settings.references, id) {
                    let list = needs.entry(b.id).or_default();
                    list.push((r.name.clone(), true));
                }
            }
        }
        let tree = AssemblyGroup::of(self.bodies.iter().map(|b| b.name.as_str()));
        let mut rows = Rows {
            app: self,
            needs,
            act: None,
            state,
        };
        let mut gone = None;
        let mut change = None;
        let mut flip = None;
        egui::ScrollArea::vertical()
            .auto_shrink([false, false])
            .show(ui, |ui| {
                ui.spacing_mut().item_spacing.y = 1.0;
                for (k, r) in rows.app.settings.references.iter().enumerate() {
                    let hit = row(
                        ui,
                        &Row {
                            depth: 0.0,
                            fold: None,
                            icon: Icon::Axes,
                            text: &r.name,
                            selected: false,
                            faint: !r.visible,
                            bad: false,
                            eye: Some(r.visible),
                            signs: &[],
                        },
                    );
                    if hit.eye {
                        flip = Some(k);
                    }
                    if hit.resp.double_clicked() && r.from.is_some() {
                        change = Some(r.id);
                    }
                    hit.resp.context_menu(|ui| {
                        if r.from.is_some()
                            && icons::row(ui, Icon::Pencil, tr("Change…"), false).clicked()
                        {
                            change = Some(r.id);
                            ui.close();
                        }
                        if icons::row(ui, Icon::Trash, tr("Delete"), false).clicked() {
                            gone = Some(k);
                            ui.close();
                        }
                    });
                }
                let wanted = rows.state.filter.to_lowercase();
                let app = rows.app;
                if wanted.trim().is_empty() {
                    rows.group(ui, &tree, 0.0);
                } else {
                    for b in &app.bodies {
                        if b.name.to_lowercase().contains(wanted.trim()) {
                            rows.body(ui, b, 0.0);
                        }
                    }
                }
                let used: Vec<&Body> = app.bodies.iter().filter(|b| b.used).collect();
                if !used.is_empty() && wanted.trim().is_empty() {
                    let open = rows.state.used_open;
                    let hit = row(
                        ui,
                        &Row {
                            depth: 0.0,
                            fold: Some(open),
                            icon: Icon::Boolean,
                            text: &tf!("Used in other bodies ({})", used.len()),
                            selected: false,
                            faint: true,
                            bad: false,
                            eye: None,
                            signs: &[],
                        },
                    );
                    let hit = hit.fold || hit.resp.on_hover_text(tr("the bodies joined or cut by a boolean: what was made of them is a body of its own")).clicked();
                    if hit {
                        rows.state.used_open = !open;
                    }
                    if open {
                        for b in used {
                            rows.body(ui, b, 1.0);
                        }
                    }
                }
                if app.bodies.is_empty() {
                    ui.add_space(6.0);
                    ui.weak(tr("Empty. Use Create > or File > Import."));
                }
            });
        let (act, mut state) = (rows.act, rows.state);
        // a name typed: taken on Enter or a click elsewhere, left on Escape
        if let Some((id, name, false)) = &state.rename {
            let (enter, esc, away) = ui.input(|i| {
                (
                    i.key_pressed(egui::Key::Enter),
                    i.key_pressed(egui::Key::Escape),
                    i.pointer.any_pressed() && !ui.ctx().egui_wants_pointer_input(),
                )
            });
            let (id, name) = (*id, name.trim().to_string());
            if enter || esc || away || !ui.ctx().egui_wants_keyboard_input() {
                if !esc && !name.is_empty() {
                    let before = self.bodies.clone();
                    if let Some(b) = self.bodies.iter_mut().find(|b| b.id == id) {
                        if b.name != name {
                            b.name = name;
                            self.push_undo(before);
                        }
                    }
                }
                state.rename = None;
            }
        }
        self.tree = state;
        if let Some(k) = flip {
            let r = &mut self.settings.references[k];
            r.visible = !r.visible;
        }
        if let Some(k) = gone {
            self.push_undo(self.bodies.clone());
            let id = self.settings.references[k].id;
            crate::place::remove(&mut self.bodies, &mut self.settings.references, id);
        }
        if let Some(id) = change {
            self.change_reference(id);
        }
        if flip.is_some() || gone.is_some() {
            self.dirty = true;
            self.upload_pending = true;
        }
        if let Some(a) = act {
            self.tree_act(a);
        }
    }

    pub(super) fn tree_act(&mut self, a: TreeAction) {
        match a {
            TreeAction::Select(id) => self.pick_bodies(&[id]),
            TreeAction::Toggle(id) => self.toggle_body(id),
            TreeAction::Roll(id, keep) => self.roll_body(id, keep),
            TreeAction::Release(id) => {
                self.change_history(id, |b, _| match crate::derived::released(&b.geom) {
                    Some(g) => {
                        b.geom = g;
                        true
                    }
                    None => false,
                });
            }
            TreeAction::Rename(id) => {
                self.pick_bodies(&[id]);
                let name = self.bodies.iter().find(|b| b.id == id);
                self.tree.rename = name.map(|b| (id, b.name.clone(), true));
            }
            TreeAction::Isolate(ids) => {
                let before = self.bodies.clone();
                for b in &mut self.bodies {
                    b.visible = ids.contains(&b.id);
                }
                if let [id] = ids[..] {
                    self.selected = Some(id);
                }
                self.push_undo(before);
            }
            TreeAction::Show(ids, on) => {
                let before = self.bodies.clone();
                for b in self.bodies.iter_mut().filter(|b| ids.contains(&b.id)) {
                    b.visible = on;
                }
                self.push_undo(before);
            }
            TreeAction::ShowAll => {
                let before = self.bodies.clone();
                for b in self.bodies.iter_mut().filter(|b| !b.used) {
                    b.visible = true;
                }
                self.push_undo(before);
            }
            TreeAction::Run(id, c) => {
                if !self.picked_bodies().contains(&id) {
                    self.pick_bodies(&[id]);
                }
                self.run_cmd(c);
            }
            TreeAction::Remove(id, k) => self.change_history(id, |b, bindings| {
                let Some(g) = crate::model::remove_feature(&b.geom, k) else {
                    return false;
                };
                b.geom = g;
                let k = k as u32;
                crate::params::remap(bindings, id, |i| {
                    (i != k).then_some(if i > k { i - 1 } else { i })
                });
                true
            }),
            TreeAction::Raise(id, k) => self.change_history(id, |b, bindings| {
                let Some(g) = crate::model::move_feature_up(&b.geom, k) else {
                    return false;
                };
                b.geom = g;
                let k = k as u32;
                crate::params::remap(bindings, id, |i| {
                    Some(match i {
                        _ if i == k => k - 1,
                        _ if i == k - 1 => k,
                        _ => i,
                    })
                });
                true
            }),
        }
        self.upload_pending = true;
    }

    /// Changes a body's history as one undo step; `f` tells whether it changed anything.
    fn change_history(
        &mut self,
        id: u64,
        f: impl FnOnce(&mut Body, &mut Vec<crate::doc::Binding>) -> bool,
    ) {
        let (before, params) = (self.bodies.clone(), self.param_state());
        let rev = self.rev();
        let Some(b) = self.bodies.iter_mut().find(|b| b.id == id) else {
            return;
        };
        if f(b, &mut self.settings.bindings) {
            b.rev = rev;
            self.selected_face = None;
            self.selected_edge = None;
            self.push_undo_with(before, params);
        }
    }

    fn roll_body(&mut self, id: u64, keep: usize) {
        let before = self.bodies.clone();
        let rev = self.rev();
        let Some(b) = self.bodies.iter_mut().find(|b| b.id == id) else {
            return;
        };
        if crate::model::roll_to(b, keep) {
            b.rev = rev;
            let back = b.tail.len();
            self.push_undo(before);
            self.selected_face = None;
            self.selected_edge = None;
            self.status = if back == 0 {
                tr("Rolled forward: every feature is in force").into()
            } else {
                tf!("Rolled back: {} feature(s) set aside", back)
            };
        }
    }
}
