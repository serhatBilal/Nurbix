//! Selecting in the 3D view with more than a click: a box drawn over bodies or edges, and the
//! menu of what is under the pointer (right click).

use super::menus::name_and_keys;
use super::palette::Cmd;
use super::tree::TreeAction;
use super::{pick_edge, pick_face, pick_hit, NurbixApp};
use crate::i18n::{tf, tr};
use crate::model::Built;
use crate::ui::icons::{self, Icon};
use eframe::egui::{self, pos2, Color32, PointerButton, Pos2, Rect, Stroke};
use nurbix_brep::Xform;
use nurbix_nurbs::Vec3;

/// Whether the segment `a`–`b` meets the rectangle.
fn meets(r: Rect, a: Pos2, b: Pos2) -> bool {
    let (mut lo, mut hi) = (0.0f32, 1.0f32);
    for (p, d, l, h) in [
        (a.x, b.x - a.x, r.left(), r.right()),
        (a.y, b.y - a.y, r.top(), r.bottom()),
    ] {
        if d.abs() < 1e-9 {
            if p < l || p > h {
                return false;
            }
            continue;
        }
        let (t0, t1) = ((l - p) / d, (h - p) / d);
        lo = lo.max(t0.min(t1));
        hi = hi.min(t0.max(t1));
    }
    lo <= hi
}

/// Whether a run of points is caught by the box: all of it, or with `touch` any part.
fn line_caught(r: Rect, pts: &[Option<Pos2>], touch: bool) -> bool {
    if touch {
        pts.windows(2)
            .any(|w| matches!((w[0], w[1]), (Some(a), Some(b)) if meets(r, a, b)))
    } else {
        !pts.is_empty() && pts.iter().all(|p| p.is_some_and(|p| r.contains(p)))
    }
}

/// Whether a body placed by `xf` is caught by the box (its faces' insides apart: a box drawn
/// within one face catches none of its points).
fn body_caught(
    r: Rect,
    built: &Built,
    xf: &Xform,
    project: &dyn Fn(Vec3) -> Option<Pos2>,
    touch: bool,
) -> bool {
    let at = |v: Vec3| project(xf.point(v));
    // by its box first: most bodies are wholly in or wholly out
    let (l, h) = built.bounds;
    let mut around: Option<Rect> = None;
    for k in 0..8 {
        let pick = |bit: usize, a: f64, b: f64| if k & bit == 0 { a } else { b };
        let v = Vec3::new(pick(1, l.x, h.x), pick(2, l.y, h.y), pick(4, l.z, h.z));
        let Some(p) = at(v) else {
            // (part of it behind the eye)
            return touch
                && built
                    .edge_polys
                    .iter()
                    .any(|e| line_caught(r, &e.iter().map(|v| at(*v)).collect::<Vec<_>>(), true));
        };
        let one = Rect::from_min_max(p, p);
        around = Some(around.map_or(one, |a| a.union(one)));
    }
    let around = around.unwrap_or(Rect::NOTHING);
    if r.contains_rect(around) {
        return true;
    }
    if !r.intersects(around) {
        return false;
    }
    let mut points = built.mesh.vertices.iter().map(|v| at(*v));
    if touch {
        points.any(|p| p.is_some_and(|p| r.contains(p)))
            || built
                .edge_polys
                .iter()
                .any(|e| line_caught(r, &e.iter().map(|v| at(*v)).collect::<Vec<_>>(), true))
    } else {
        points.all(|p| p.is_some_and(|p| r.contains(p)))
    }
}

impl NurbixApp {
    /// A box drawn with the left button where the mouse style leaves it free (Ctrl held in
    /// Nurbix's own): to the right it takes what lies wholly in it, to the left what it
    /// touches. Whether one is being drawn.
    pub(super) fn select_box(&mut self, ui: &egui::Ui, rect: Rect, resp: &egui::Response) -> bool {
        let mods = ui.input(|i| i.modifiers);
        if resp.drag_started_by(PointerButton::Primary)
            && !self.measure_mode
            && !self.face_mode
            && crate::nav::drag(crate::nav::style(), PointerButton::Primary, mods).is_none()
        {
            self.select_from = ui.input(|i| i.pointer.press_origin());
        }
        let Some(from) = self.select_from else {
            return false;
        };
        let to = ui.input(|i| i.pointer.latest_pos()).unwrap_or(from);
        let r = Rect::from_two_pos(from, to).intersect(rect);
        let touch = to.x < from.x;
        if resp.dragged_by(PointerButton::Primary) {
            self.select_to = Some(to);
            return true;
        }
        self.select_from = None;
        self.select_to = None;
        if ui.input(|i| i.key_pressed(egui::Key::Escape)) || r.width() < 3.0 || r.height() < 3.0 {
            return true;
        }
        self.take_box(rect, r, touch, mods.shift);
        true
    }

    /// The bodies (edges, when they are picked) in the box `r`; `add` keeps those selected.
    fn take_box(&mut self, rect: Rect, r: Rect, touch: bool, add: bool) {
        let cam = self.camera.clone();
        let project = move |v: Vec3| {
            cam.project(v, rect.width() as f64, rect.height() as f64)
                .map(|p| pos2(rect.left() + p[0] as f32, rect.top() + p[1] as f32))
        };
        let shown = self.shown_bodies();
        if self.edge_mode {
            let mut best: Option<(u64, u64, Vec<usize>)> = None;
            let wanted = self.edges_wanted();
            for b in shown.iter().filter(|b| b.visible) {
                let Some(built) = self.cache.get(b.id) else {
                    continue;
                };
                let xf = b.world_xform();
                let caught: Vec<usize> = built
                    .edge_polys
                    .iter()
                    .enumerate()
                    .filter(|(k, e)| {
                        if !wanted(b.id, *k) {
                            return false;
                        }
                        let pts: Vec<_> = e.iter().map(|v| project(xf.point(*v))).collect();
                        line_caught(r, &pts, touch)
                    })
                    .map(|(k, _)| k)
                    .collect();
                // edges are worked on one body at a time: the selected one's, or the most
                let first = self.selected == Some(b.id);
                if !caught.is_empty()
                    && (first || best.as_ref().is_none_or(|x| x.2.len() < caught.len()))
                {
                    best = Some((b.id, b.rev, caught));
                    if first {
                        break;
                    }
                }
            }
            drop(wanted);
            drop(shown);
            let kept = self.picked_edges().filter(|_| add);
            if let Some((id, rev, mut edges)) = best {
                if let Some((_, old)) = kept.filter(|(k, _)| *k == id) {
                    edges.extend(old);
                    edges.sort_unstable();
                    edges.dedup();
                }
                self.selected = Some(id);
                self.selected_edge = edges.last().map(|e| (id, *e));
                self.status = tf!(
                    "{} edges picked (Ctrl+click adds or removes one)",
                    edges.len()
                );
                self.edge_set = Some((id, rev, edges));
            } else if !add {
                self.selected_edge = None;
                self.edge_set = None;
            }
            self.selected_corner = None;
            self.upload_pending = true;
            return;
        }
        let mut ids: Vec<u64> = shown
            .iter()
            .filter(|b| b.visible)
            .filter(|b| {
                let built = self.cache.get(b.id);
                built.is_some_and(|built| body_caught(r, built, &b.world_xform(), &project, touch))
            })
            .map(|b| b.id)
            .collect();
        if touch && ids.is_empty() {
            // a box within one face
            let (o, d) = self.view_ray(rect, r.center());
            ids.extend(pick_hit(&shown, &self.cache, o, d).map(|(id, _)| id));
        }
        drop(shown);
        if add {
            let old = self.picked_bodies();
            ids.retain(|id| !old.contains(id));
            ids = old.into_iter().chain(ids).collect();
        }
        self.pick_bodies(&ids);
        self.status = tf!("{} bodies selected", ids.len());
    }

    pub(super) fn view_ray(&self, rect: Rect, p: Pos2) -> (Vec3, Vec3) {
        let nx = ((p.x - rect.left()) / rect.width() * 2.0 - 1.0) as f64;
        let ny = (1.0 - (p.y - rect.top()) / rect.height() * 2.0) as f64;
        self.camera
            .ray(nx, ny, (rect.width() / rect.height().max(1.0)) as f64)
    }

    pub(super) fn draw_select_box(&self, ui: &egui::Ui, rect: Rect) {
        let (Some(a), Some(b)) = (self.select_from, self.select_to) else {
            return;
        };
        let touch = b.x < a.x;
        let color = if touch {
            Color32::from_rgb(80, 180, 90)
        } else {
            crate::ui::palette(ui.ctx()).accent
        };
        let r = Rect::from_two_pos(a, b);
        let painter = ui.painter_at(rect);
        painter.rect_filled(r, 0.0, color.gamma_multiply(0.12));
        let line = Stroke::new(1.2f32, color);
        if touch {
            let c = [
                r.left_top(),
                r.right_top(),
                r.right_bottom(),
                r.left_bottom(),
                r.left_top(),
            ];
            painter.extend(egui::Shape::dashed_line(&c, line, 5.0, 4.0));
        } else {
            painter.rect_stroke(r, 0.0, line, egui::StrokeKind::Middle);
        }
    }

    /// What is under a right click becomes the selection (kept where it is in it already), and
    /// its menu opens.
    pub(super) fn view_menu(&mut self, ui: &egui::Ui, rect: Rect, resp: &egui::Response) {
        if resp.secondary_clicked() {
            if let Some(p) = resp
                .interact_pointer_pos()
                .or(ui.input(|i| i.pointer.latest_pos()))
            {
                self.point_at(rect, p);
            }
        }
        let mut act = None;
        let shown = resp.context_menu(|ui| {
            ui.set_width(220.0);
            act = self.view_menu_entries(ui);
        });
        if let Some(a) = act {
            // the face or edge pointed at stays picked for what was asked
            self.pointed = false;
            match a {
                Asked::Tree(a) => self.tree_act(a),
                Asked::Run(c) => self.run_cmd(c),
                Asked::Fit(ids) => self.fit_bodies(&ids),
            }
        } else if shown.is_none() && self.pointed {
            self.pointed = false;
            self.selected_face = None;
            self.face_hit = None;
            if !self.edge_mode {
                self.selected_edge = None;
                self.edge_set = None;
            }
            self.upload_pending = true;
        }
    }

    /// The body shown at `p`, where the view ray `(eye, way)` goes: a curve near the pointer
    /// before the face behind it.
    pub(super) fn body_at(&self, rect: Rect, p: Pos2, (o, dir): (Vec3, Vec3)) -> Option<u64> {
        let (w, h) = (rect.width() as f64, rect.height() as f64);
        let project = |v: Vec3| self.camera.project(v, w, h);
        let cursor = [(p.x - rect.left()) as f64, (p.y - rect.top()) as f64];
        let shown = self.shown_bodies();
        let hit = pick_hit(&shown, &self.cache, o, dir);
        let ray = (o, dir, hit.map(|(_, p)| p));
        crate::model::pick_wire(&shown, &self.cache, &project, cursor, 6.0, ray)
            .or(hit.map(|(id, _)| id))
    }

    fn point_at(&mut self, rect: Rect, p: Pos2) {
        let had = self.picked_sub();
        let (o, dir) = self.view_ray(rect, p);
        let (w, h) = (rect.width() as f64, rect.height() as f64);
        let cam = self.camera.clone();
        let project = move |v: Vec3| cam.project(v, w, h);
        let cursor = [(p.x - rect.left()) as f64, (p.y - rect.top()) as f64];
        let body = self.body_at(rect, p, (o, dir));
        let shown = self.shown_bodies();
        let face = pick_face(&shown, &self.cache, o, dir);
        let front = pick_hit(&shown, &self.cache, o, dir).map(|(_, at)| at);
        let ray = Some((o, dir, front));
        let edge = pick_edge(&shown, &self.cache, &project, cursor, 6.0, ray, &|_, _| {
            true
        })
        // (an edge of a body behind the one pointed at is not meant)
        .filter(|(id, _)| body.is_none_or(|b| b == *id));
        drop(shown);
        self.upload_pending = true;
        let kept = edge.is_some_and(|(id, e)| {
            self.picked_edges()
                .is_some_and(|(k, set)| k == id && set.contains(&e))
        });
        if !kept {
            self.selected_edge = edge;
            self.edge_set = None;
            self.selected_corner = None;
        }
        self.face_hit = face.map(|(_, _, p)| p).filter(|_| edge.is_none());
        self.selected_face = face.map(|(id, f, _)| (id, f)).filter(|_| edge.is_none());
        self.pointed = !self.face_mode && !kept && had != self.picked_sub();
        let body = edge.map(|(id, _)| id).or(body);
        match body {
            Some(id) if self.picked_bodies().contains(&id) => {}
            Some(id) => self.pick_bodies(&[id]),
            None => self.pick_bodies(&[]),
        }
    }

    fn view_menu_entries(&mut self, ui: &mut egui::Ui) -> Option<Asked> {
        let mut act = None;
        let mut cmd = |ui: &mut egui::Ui, app: &NurbixApp, icon: Icon, c: Cmd| {
            if app.cmd_enabled(c) && icons::row(ui, icon, &name_and_keys(c).0, false).clicked() {
                act = Some(Asked::Run(c));
                ui.close();
            }
        };
        let ids = self.picked_bodies();
        if ids.is_empty() {
            cmd(ui, self, Icon::Fit, Cmd::FitAll);
            cmd(ui, self, Icon::Iso, Cmd::Isometric);
            cmd(ui, self, Icon::Front, Cmd::Front);
            cmd(ui, self, Icon::Right, Cmd::Right);
            cmd(ui, self, Icon::Top, Cmd::Top);
            if self.bodies.iter().any(|b| !b.visible && !b.used) {
                ui.separator();
                if icons::row(ui, Icon::Eye, tr("Show all"), false).clicked() {
                    act = Some(Asked::Tree(TreeAction::ShowAll));
                    ui.close();
                }
            }
            return act;
        }
        let pal = crate::ui::palette(ui.ctx());
        let title = match ids[..] {
            [id] => self
                .bodies
                .iter()
                .find(|b| b.id == id)
                .map_or_else(String::new, |b| b.name.clone()),
            _ => tf!("{} bodies selected", ids.len()),
        };
        ui.label(egui::RichText::new(title).small().color(pal.text_dim));
        if self.selected_edge.is_some() {
            cmd(ui, self, Icon::Fillet, Cmd::Fillet);
            cmd(ui, self, Icon::Chamfer, Cmd::Chamfer);
            cmd(ui, self, Icon::EdgePick, Cmd::EdgesLike);
            ui.separator();
        } else if self.selected_face.is_some() {
            cmd(ui, self, Icon::Plane, Cmd::SketchBoss);
            cmd(ui, self, Icon::Pocket, Cmd::SketchCut);
            cmd(ui, self, Icon::SplitFace, Cmd::SketchSplit);
            cmd(ui, self, Icon::Hole, Cmd::Hole);
            cmd(ui, self, Icon::MoveFace, Cmd::MoveFace);
            cmd(ui, self, Icon::Draft, Cmd::DraftFaces);
            cmd(ui, self, Icon::FullRound, Cmd::FullRound);
            cmd(ui, self, Icon::Cross, Cmd::DeleteFace);
            ui.separator();
        }
        cmd(ui, self, Icon::Move, Cmd::Move);
        cmd(ui, self, Icon::Copy, Cmd::Copy);
        cmd(ui, self, Icon::Pattern, Cmd::Duplicate);
        cmd(ui, self, Icon::Shell, Cmd::Shell);
        cmd(ui, self, Icon::Brush, Cmd::Looks);
        cmd(ui, self, Icon::Eye, Cmd::SeeThrough);
        ui.separator();
        for (icon, name, a) in [
            (Icon::Fit, "Zoom to the selection", Asked::Fit(ids.clone())),
            (
                Icon::Eye,
                "Isolate (hide others)",
                Asked::Tree(TreeAction::Isolate(ids.clone())),
            ),
            (
                Icon::EyeOff,
                "Hide",
                Asked::Tree(TreeAction::Show(ids.clone(), false)),
            ),
            (Icon::Trash, "Delete", Asked::Run(Cmd::Delete)),
        ] {
            if icons::row(ui, icon, tr(name), false).clicked() {
                act = Some(a);
                ui.close();
            }
        }
        act
    }

    /// Frames these bodies.
    fn fit_bodies(&mut self, ids: &[u64]) {
        let some: Vec<_> = self
            .shown_bodies()
            .iter()
            .filter(|b| ids.contains(&b.id))
            .cloned()
            .collect();
        if let Some((lo, hi)) = crate::model::world_bounds(&some, &self.cache, false) {
            self.camera.fit(lo, hi, self.view_aspect);
        }
    }
}

/// What an entry of the view's menu asks for.
enum Asked {
    Run(Cmd),
    Tree(TreeAction),
    Fit(Vec<u64>),
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_box_takes_what_lies_in_it_or_what_it_touches() {
        let r = Rect::from_min_max(pos2(0.0, 0.0), pos2(10.0, 10.0));
        let run = |v: &[(f32, f32)]| v.iter().map(|p| Some(pos2(p.0, p.1))).collect::<Vec<_>>();
        let inside = run(&[(1.0, 1.0), (9.0, 9.0)]);
        // passes right through, its ends outside
        let across = run(&[(-5.0, 5.0), (15.0, 6.0)]);
        let past = run(&[(-5.0, 5.0), (5.0, 20.0)]);
        assert!(line_caught(r, &inside, false) && line_caught(r, &inside, true));
        assert!(!line_caught(r, &across, false) && line_caught(r, &across, true));
        assert!(!line_caught(r, &past, true));
    }
}
