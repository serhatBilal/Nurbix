//! The model tree: the bodies in their assemblies, each with its features, the reference
//! geometry, and what was used up by a boolean folded away below.

use super::palette::Cmd;
use super::NurbixApp;
use crate::assembly::Comp;
use crate::i18n::{tf, tr, tr_step};
use crate::model::{feature_tree, leaf_name, AssemblyGroup, Body};
use crate::steps::How;
use crate::ui::icons::{self, Icon};
use eframe::egui::{self, pos2, vec2, Rect, Sense};
use std::collections::{HashMap, HashSet};

const ROW: f32 = 26.0;
const STEP: f32 = 14.0;

/// What a click in the model tree asks for.
#[derive(Clone)]
pub(super) enum TreeAction {
    Select(Vec<u64>),
    /// Added to the selection, or taken from it.
    Toggle(Vec<u64>),
    /// Open a component for editing in place, or finish that.
    Open(Option<u64>),
    /// One more of a component.
    More(u64),
    Separate(u64),
    Bend(u64, bool),
    /// What is changed on it is so there only, or it is as its part again.
    HereOnly(u64, bool),
    Dissolve(u64),
    RenameComponent(u64),
    DeleteComponent(u64),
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
    /// The window of the pattern that is this step.
    Pattern(u64, usize),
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
    /// The components whose content is shown (the open one's always is).
    comps: HashSet<u64>,
    /// The body or component being renamed and its new name.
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
        "Freeform" => Icon::Freeform,
        "Lattice" => Icon::Lattice,
        "Pipe run" => Icon::Pipes,
        "Hose" => Icon::Hose,
        "Cable harness" => Icon::Harness,
        "Boolean" => Icon::Boolean,
        "Chamfer" => Icon::Chamfer,
        "Fillet" | "Corner blend" => Icon::Fillet,
        "Shell" => Icon::Shell,
        "Sketch" => Icon::Sketch,
        "Mesh" => Icon::MeshSolid,
        "Pattern" => Icon::Pattern,
        "Standard part" => Icon::StandardPart,
        "Thread" | "Worm" => Icon::Thread,
        "Gear" | "Ring gear" | "Rack" | "Bevel gear" | "Worm wheel" => Icon::Gear,
        "Bearing" | "Shaft seal" | "Retaining ring" => Icon::Bearing,
        "Parallel key" | "Dowel pin" => Icon::StandardPart,
        "Surface" => Icon::Plane,
        "Skin surface" | "Coons surface" | "Gordon surface" | "Fill" | "Blend surface"
        | "Offset surface" | "Extend surface" | "Trim surface" | "Match surface" => Icon::Plane,
        "Thicken" => Icon::Thicken,
        "Solid to sheet metal" => Icon::ToSheet,
        "Sheet wall" => Icon::EdgeWall,
        "Sheet bend" | "Sheet step" => Icon::BendLine,
        "Sheet tabs" | "Sheet slots" => Icon::SheetTabs,
        "Sheet form" => Icon::PunchForm,
        "Scale" => Icon::Scale,
        "Bend" | "Twist" | "Taper" | "Stretch" => Icon::Flex,
        "Mirror image" | "Mirror and join" => Icon::Mirror,
        "Mold core" | "Mold cavity" => Icon::Mold,
        "Equation curve" => Icon::Equation,
        "Spline through points"
        | "Projected curves"
        | "Intersection curves"
        | "Combined curve"
        | "Face curve"
        | "Curves" => Icon::SkSpline,
        "Extruded surface" => Icon::Plane,
        "Extruded curves" => Icon::Thicken,
        "Loft" => Icon::Loft,
        "Lofted sheet" => Icon::LoftedSheet,
        "Member frame" => Icon::Frame,
        "Gusset plates" => Icon::Gusset,
        "End plates" => Icon::EndPlate,
        "Weld beads" => Icon::Weld,
        "Frame lines" | "Truss lines" | "Straight lines" => Icon::Skeleton,
        "Sweep" => Icon::Sweep,
        "Flat pattern" => Icon::Unfold,
        "Sheet metal" => Icon::Sheet,
        _ => Icon::Box,
    }
}

/// The icon of a feature, by how the history names it (in English).
fn feature_icon(name: &str) -> Icon {
    if name.contains(" surface") {
        return Icon::Plane;
    }
    if name == "Full round" {
        return Icon::FullRound;
    }
    match name.split_whitespace().take(2).collect::<Vec<_>>()[..] {
        ["Solid", "to"] => return Icon::ToSheet,
        ["Sheet", "wall"] => return Icon::EdgeWall,
        ["Sheet", "bend" | "step"] => return Icon::BendLine,
        ["Sheet", "tabs" | "slots"] => return Icon::SheetTabs,
        ["Sheet", "form"] => return Icon::PunchForm,
        _ => {}
    }
    if name.starts_with("Split faces") {
        return Icon::SplitFace;
    }
    if name.contains("attern ") {
        return Icon::Pattern;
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
    /// The components and bodies in each component (none: in the model), and the open ones.
    kids: HashMap<Option<u64>, Vec<usize>>,
    bodies: HashMap<u64, Vec<usize>>,
    open: Vec<u64>,
}

impl Rows<'_> {
    /// The components directly in `parent`, each with what is in it when it is unfolded.
    fn components(&mut self, ui: &mut egui::Ui, parent: Option<u64>, depth: f32) {
        let app = self.app;
        for i in self.kids.get(&parent).cloned().unwrap_or_default() {
            let c = &app.bodies.assembly.comps[i];
            let editing = self.open.contains(&c.id);
            let unfolded = editing || self.state.comps.contains(&c.id);
            let size = vec2(ui.available_width(), ROW);
            let renaming = self.state.rename.as_ref().is_some_and(|r| r.0 == c.id);
            if !unfolded && !renaming {
                // (out of sight it takes its place without being drawn)
                if !ui.is_rect_visible(Rect::from_min_size(ui.cursor().min, size)) {
                    ui.allocate_space(size);
                    continue;
                }
            }
            if self.renaming(ui, c.id, depth) {
                continue;
            }
            self.component(ui, c, depth, unfolded);
            if unfolded {
                self.components(ui, Some(c.id), depth + 1.0);
                for k in self.bodies.get(&c.id).cloned().unwrap_or_default() {
                    if !app.bodies[k].used {
                        self.body(ui, &app.bodies[k], depth + 1.0);
                    }
                }
            }
        }
    }

    /// The bodies in component `id` and in those in it.
    fn inside(&self, id: u64) -> Vec<usize> {
        let (mut out, mut stack) = (Vec::new(), vec![id]);
        while let Some(at) = stack.pop() {
            out.extend(self.bodies.get(&at).into_iter().flatten());
            let kids = self.kids.get(&Some(at)).into_iter().flatten();
            stack.extend(kids.map(|&i| self.app.bodies.assembly.comps[i].id));
        }
        out.sort_unstable();
        out
    }

    fn component(&mut self, ui: &mut egui::Ui, c: &Comp, depth: f32, unfolded: bool) {
        let app = self.app;
        let inside = self.inside(c.id);
        let shown = inside.iter().any(|&i| app.bodies[i].visible);
        let ids: Vec<u64> = inside.iter().map(|&i| app.bodies[i].id).collect();
        let is_open = app.bodies.assembly.open == Some(c.id);
        let picked = app.selected.is_some_and(|id| ids.contains(&id));
        let picked = picked && ids.iter().all(|id| app.is_picked(*id));
        let signs: &[Icon] = match (is_open, c.loose) {
            (true, _) => &[Icon::Pencil],
            (false, true) => &[Icon::Motion],
            _ => &[],
        };
        let hit = row(
            ui,
            &Row {
                depth,
                fold: Some(unfolded),
                icon: Icon::Component,
                text: &c.name,
                selected: picked,
                faint: !shown,
                bad: false,
                eye: Some(shown),
                signs,
            },
        );
        if hit.eye {
            self.act = Some(TreeAction::Show(ids.clone(), !shown));
        } else if hit.fold {
            if !self.state.comps.remove(&c.id) {
                self.state.comps.insert(c.id);
            }
        } else if hit.resp.double_clicked() {
            self.act = Some(TreeAction::Open((!is_open).then_some(c.id)));
        } else if hit.resp.clicked() {
            let add = ui.input(|i| i.modifiers.command || i.modifiers.shift);
            self.act = Some(if add {
                TreeAction::Toggle(ids.clone())
            } else {
                TreeAction::Select(ids.clone())
            });
        }
        let count = app.bodies.assembly.count(c.def);
        let resp = hit.resp.on_hover_ui(|ui| {
            ui.label(&c.name);
            ui.weak(tf!("{} bodies", ids.len()));
            if count > 1 {
                ui.weak(tf!("one of {}", count));
            }
            if c.loose {
                ui.weak(tr("flexible"));
            }
            let like = app
                .bodies
                .assembly
                .def(c.own())
                .and_then(|d| d.like.as_ref());
            match like.map(|l| l.mirrored) {
                Some(true) => ui.weak(tr("mirror image")),
                Some(false) => ui.weak(tr("changed here only")),
                None => ui.response(),
            };
        });
        resp.context_menu(|ui| {
            use super::components::{
                FLEXIBLE_HELP, HERE_HELP, OPEN_HELP, REJOIN_HELP, SEPARATE_HELP,
            };
            let a = &app.bodies.assembly;
            let like = a.def(c.own()).and_then(|d| d.like.as_ref());
            let here = like.is_some_and(|l| !l.mirrored);
            let several = count > 1 || a.followed(c.def);
            let bends = c.loose || a.stiff(c.def).is_none();
            let open = if is_open {
                (Icon::Check, "Finish editing", TreeAction::Open(None))
            } else {
                (
                    Icon::Component,
                    "Edit in place",
                    TreeAction::Open(Some(c.id)),
                )
            };
            let entries = [
                (open, !a.is_image(c.id), OPEN_HELP),
                (
                    (Icon::Copy, "Put in another", TreeAction::More(c.id)),
                    true,
                    "",
                ),
                (
                    (Icon::Split, "Make independent", TreeAction::Separate(c.id)),
                    several || like.is_some(),
                    SEPARATE_HELP,
                ),
                (
                    (
                        Icon::Boolean,
                        "Change here only",
                        TreeAction::HereOnly(c.id, true),
                    ),
                    several && !is_open,
                    HERE_HELP,
                ),
                (
                    (
                        Icon::Unify,
                        "As its part again",
                        TreeAction::HereOnly(c.id, false),
                    ),
                    here && !is_open,
                    REJOIN_HELP,
                ),
                (
                    (
                        Icon::Motion,
                        if c.loose { "Rigid again" } else { "Flexible" },
                        TreeAction::Bend(c.id, !c.loose),
                    ),
                    bends && a.may_bend(c.id),
                    if c.loose {
                        "it stands as its part has it again"
                    } else {
                        FLEXIBLE_HELP
                    },
                ),
                (
                    (Icon::Explode, "Take apart", TreeAction::Dissolve(c.id)),
                    true,
                    "its bodies stand by themselves again",
                ),
                (
                    (Icon::Pencil, "Rename", TreeAction::RenameComponent(c.id)),
                    true,
                    "",
                ),
                (
                    (
                        Icon::Eye,
                        "Isolate (hide others)",
                        TreeAction::Isolate(ids.clone()),
                    ),
                    true,
                    "",
                ),
                (
                    (Icon::Trash, "Delete", TreeAction::DeleteComponent(c.id)),
                    true,
                    "",
                ),
            ];
            for ((icon, name, a), on, help) in entries {
                if !on {
                    continue;
                }
                let r = icons::row(ui, icon, tr(name), false);
                let r = if help.is_empty() {
                    r
                } else {
                    r.on_hover_text(tr(help))
                };
                if r.clicked() {
                    self.act = Some(a);
                    ui.close();
                }
            }
        });
    }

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
            if !app.bodies[i].used && app.bodies[i].member.is_none() {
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
        if self.renaming(ui, b.id, depth) {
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
        let built = self.app.cache.get(b.id);
        let failed = built.and_then(|c| c.error.clone());
        let note = built.and_then(|c| c.note.clone());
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
                TreeAction::Toggle(vec![b.id])
            } else {
                TreeAction::Select(vec![b.id])
            });
        }
        let resp = resp.on_hover_ui(|ui| {
            ui.label(&b.name);
            ui.weak(tr(b.geom.label()));
            if let Some(e) = &failed {
                ui.colored_label(crate::ui::palette(ui.ctx()).danger, crate::i18n::tr_said(e));
            }
            if let Some(e) = &note {
                ui.weak(crate::i18n::tr_said(e));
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
            (
                Icon::Brush,
                "Paint and finish…",
                TreeAction::Run(b.id, Cmd::Looks),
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
    fn renaming(&mut self, ui: &mut egui::Ui, of: u64, depth: f32) -> bool {
        let Some((id, text, fresh)) = &mut self.state.rename else {
            return false;
        };
        if *id != of {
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
                text: &match name.strip_suffix(" (left out)") {
                    Some(step) => format!("{} ({})", tr_step(step), tr("left out")),
                    None => tr_step(name),
                }
                .replace(" edges)", &format!(" {})", tr("edges"))),
                selected: false,
                faint: k >= active || name.ends_with("(left out)"),
                bad: false,
                eye: None,
                signs: &[],
            },
        );
        if hit.resp.clicked() {
            self.act = Some(TreeAction::Select(vec![id]));
        }
        // (a pattern's window opens again)
        let pattern = name.contains(" of ") && !name.ends_with("(left out)") && k < active;
        if pattern && hit.resp.double_clicked() {
            self.act = Some(TreeAction::Pattern(id, k));
        }
        hit.resp.context_menu(|ui| {
            if pattern && icons::row(ui, Icon::Pencil, tr("Change…"), false).clicked() {
                self.act = Some(TreeAction::Pattern(id, k));
                ui.close();
            }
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
    pub(super) fn is_picked(&self, id: u64) -> bool {
        self.selected == Some(id) || self.also().contains(&id)
    }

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

    /// These bodies added to the selection, or taken from it when the first is in it.
    pub(super) fn toggle_bodies(&mut self, these: &[u64]) {
        let mut ids = self.picked_bodies();
        let in_it = these.first().is_some_and(|id| ids.contains(id));
        ids.retain(|x| !these.contains(x));
        if !in_it {
            ids.splice(0..0, these.iter().copied());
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
        // (the bodies of components are under those, not under the groups their names make)
        let tree = AssemblyGroup::of(self.bodies.iter().map(|b| match b.member {
            None => b.name.as_str(),
            Some(_) => "",
        }));
        let mut kids: HashMap<Option<u64>, Vec<usize>> = HashMap::new();
        for (i, c) in self.bodies.assembly.comps.iter().enumerate() {
            kids.entry(c.parent).or_default().push(i);
        }
        let mut within: HashMap<u64, Vec<usize>> = HashMap::new();
        for (i, b) in self.bodies.iter().enumerate() {
            if let Some(p) = b.member {
                within.entry(p.comp).or_default().push(i);
            }
        }
        let mut rows = Rows {
            app: self,
            needs,
            act: None,
            state,
            kids,
            bodies: within,
            open: self.bodies.assembly.chain(),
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
                let wanted = crate::sizes::in_a_name(&rows.state.filter.to_lowercase());
                let app = rows.app;
                if wanted.trim().is_empty() {
                    rows.components(ui, None, 0.0);
                    rows.group(ui, &tree, 0.0);
                } else {
                    for b in &app.bodies {
                        let name = crate::sizes::in_a_name(&b.name.to_lowercase());
                        if name.contains(wanted.trim()) {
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
                if !esc && !name.is_empty() && self.bodies.assembly.comp(id).is_some() {
                    self.rename_component(id, &name);
                } else if !esc && !name.is_empty() {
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
            TreeAction::Select(ids) => self.pick_bodies(&ids),
            TreeAction::Toggle(ids) => self.toggle_bodies(&ids),
            TreeAction::Open(comp) => self.open_component(comp),
            TreeAction::More(comp) => self.duplicate_components(&[comp]),
            TreeAction::Separate(comp) => self.separate_component(comp),
            TreeAction::Bend(comp, loose) => self.bend_component(comp, loose),
            TreeAction::HereOnly(comp, on) => self.part_component(comp, on),
            TreeAction::Dissolve(comp) => self.dissolve_component(comp),
            TreeAction::RenameComponent(comp) => {
                let name = self.bodies.assembly.def_of(comp).map(|d| d.name.clone());
                self.tree.rename = name.map(|n| (comp, n, true));
            }
            TreeAction::DeleteComponent(comp) => {
                self.pick_component(comp);
                self.run_cmd(Cmd::Delete);
            }
            TreeAction::Roll(id, keep) => self.roll_body(id, keep),
            TreeAction::Release(id) => {
                self.change_history(id, |b| match crate::derived::released(&b.geom) {
                    Some(g) => {
                        b.geom = g;
                        true
                    }
                    None => false,
                });
            }
            TreeAction::Pattern(id, k) => {
                self.pick_bodies(&[id]);
                self.when_built(move |app| app.open_pattern(id, Some(k as u32)));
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
            TreeAction::Remove(id, k) => self.change_steps(id, How::Remove(k)),
            TreeAction::Raise(id, k) => self.change_steps(id, How::Raise(k)),
        }
        self.upload_pending = true;
    }

    /// Changes a body's history as one undo step; `f` tells whether it changed anything.
    fn change_history(&mut self, id: u64, f: impl FnOnce(&mut Body) -> bool) {
        let (before, params) = (self.bodies.clone(), self.param_state());
        let rev = self.rev();
        let Some(b) = self.bodies.iter_mut().find(|b| b.id == id) else {
            return;
        };
        if f(b) {
            b.rev = rev;
            self.selected_face = None;
            self.selected_edge = None;
            self.push_undo_with(before, params);
        }
    }

    /// A step taken out of a body's history or moved, as one undo step.
    fn change_steps(&mut self, id: u64, how: How) {
        let (before, params) = (self.bodies.clone(), self.param_state());
        let rev = self.rev();
        if crate::steps::change(&mut self.bodies, &mut self.settings, id, rev, how) {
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
