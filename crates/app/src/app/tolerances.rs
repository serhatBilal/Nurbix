//! The Dimensions and tolerances tool: datums, sizes, tolerance frames, surface texture and
//! notes given to faces in the 3D view (see `crate::callout`). Faces picked, the panel offers
//! what can be said of them; what is given stands on a plane beside the body and is dragged,
//! changed and taken off there.

use super::NurbixApp;
use crate::callout::{self, Callout, Says, Size};
use crate::i18n::{tf, tr};
use crate::model::{Built, FaceRef};
use eframe::egui::{self, pos2, vec2, Pos2, Rect, Sense, Stroke};
use nurbix_brep::Part;
use nurbix_mesh::drawing::gdt::{self, Characteristic, Frame, Kin, Material};
use nurbix_mesh::drawing::placed::Look;
use nurbix_mesh::drawing::{Removal, Sheet};
use nurbix_nurbs::Vec3;
use std::sync::Arc;

/// The tool while it is open.
#[derive(Default)]
pub(super) struct TolTool {
    body: Option<u64>,
    /// The faces picked on it.
    on: Vec<usize>,
    /// The next face clicked is the one a distance goes to.
    to: bool,
    /// The callout being set, by its number in the body's list.
    pub(super) picked: Option<usize>,
    /// A callout being dragged: how far from its anchor it was taken.
    grab: Option<[f64; 2]>,
    /// The bodies as they were before what is being changed, until it is let go.
    before: Option<crate::assembly::Model>,
    faces_before: bool,
}

/// The PMI of one body as it is shown, and what it was made of.
pub(super) struct ShownPmi {
    built: Arc<Built>,
    callouts: Vec<Callout>,
    read: Option<Arc<crate::model::PartPmi>>,
    pmi: Arc<crate::model::PartPmi>,
    pub(super) shown: Vec<callout::Shown>,
}

fn kin_name(k: Kin) -> &'static str {
    match k {
        Kin::Plane => "Flat face",
        Kin::Cylinder => "Cylinder",
        Kin::Cone => "Cone",
        Kin::Sphere => "Ball",
        Kin::Torus => "Ring",
        Kin::Turned => "Turned face",
        Kin::Straight => "Straight-lined face",
        Kin::Free => "Free-form face",
    }
}

/// A button with a characteristic's symbol.
fn symbol_button(ui: &mut egui::Ui, c: Characteristic, able: bool, on: bool) -> egui::Response {
    let sense = if able { Sense::click() } else { Sense::hover() };
    let (rect, resp) = ui.allocate_exact_size(vec2(30.0, 26.0), sense);
    let pal = crate::ui::palette(ui.ctx());
    let fill = if on || (able && resp.hovered()) {
        pal.accent_soft
    } else {
        pal.surface
    };
    ui.painter().rect_filled(rect, 4.0, fill);
    let mut sh = Sheet::default();
    gdt::symbol(&mut sh, [0.0; 2], c);
    let at = |p: [f64; 2]| rect.center() + vec2(p[0] as f32, -p[1] as f32) * 3.2;
    let stroke = Stroke::new(1.4, if able { pal.text } else { pal.text_faint });
    for l in &sh.lines {
        ui.painter().line_segment([at(l.a), at(l.b)], stroke);
    }
    for a in &sh.arcs {
        let p = |i: usize| {
            let t = a.a0 + (a.a1 - a.a0) * i as f64 / 24.0;
            at([a.c[0] + a.r * t.cos(), a.c[1] + a.r * t.sin()])
        };
        ui.painter()
            .add(egui::Shape::line((0..=24).map(p).collect(), stroke));
    }
    for t in &sh.solids {
        ui.painter().add(egui::Shape::convex_polygon(
            t.map(at).to_vec(),
            stroke.color,
            Stroke::NONE,
        ));
    }
    resp.on_hover_text(tr(c.name()))
}

/// A new tolerance frame as it is likely to be meant: the datums the part has but for those of
/// the feature itself, a round zone for an axis.
fn first_frame(part: &Part, all: &[Callout], on: &[usize], what: Characteristic) -> Frame {
    let own: Vec<&String> = all
        .iter()
        .filter_map(|c| match &c.says {
            Says::Datum(l)
                if c.on
                    .iter()
                    .filter_map(|f| f.found(part))
                    .any(|f| on.iter().any(|o| callout::feature(part, *o).contains(&f))) =>
            {
                Some(l)
            }
            _ => None,
        })
        .collect();
    let axis = on
        .first()
        .is_some_and(|f| matches!(callout::kin(part, *f), Kin::Cylinder));
    let round = axis
        && matches!(
            what,
            Characteristic::Position
                | Characteristic::Coaxiality
                | Characteristic::Perpendicularity
                | Characteristic::Parallelism
                | Characteristic::Angularity
        );
    let many = match what {
        Characteristic::Position => 3,
        Characteristic::LineProfile | Characteristic::SurfaceProfile => 0,
        c if c.needs_datum() => 1,
        _ => 0,
    };
    Frame {
        what,
        zone: 0.1,
        round,
        material: Material::Any,
        datums: callout::letters(part, all)
            .into_iter()
            .map(|(l, _)| l)
            .filter(|l| !own.contains(&l))
            .take(many)
            .map(|l| (l, Material::Any))
            .collect(),
    }
}

/// A body, the number of a callout on it and a point of the callout's plane.
type Hit = (u64, usize, [f64; 2]);

/// A callout as the lists of the panel say it: the program's words translated, not a note's.
fn said(part: &nurbix_brep::Part, c: &Callout) -> String {
    let line = callout::text(part, c);
    match &c.says {
        Says::Datum(l) => tf!("Datum {}", l),
        Says::Frame(f) => {
            let name = f.what.name();
            line.replacen(name, tr(name), 1)
        }
        _ => line,
    }
}

impl NurbixApp {
    /// Opens the tool; a face already picked is the first one.
    pub(super) fn open_tolerances(&mut self) {
        let first = self.selected_face.take();
        self.tol_tool = Some(TolTool {
            body: first.map(|f| f.0).or(self.selected),
            on: first.map(|f| f.1).into_iter().collect(),
            faces_before: self.face_mode,
            ..TolTool::default()
        });
        self.face_mode = true;
        self.edge_mode = false;
        self.measure_mode = false;
        self.show_pmi = true;
        self.upload_pending = true;
    }

    pub(super) fn close_tolerances(&mut self) {
        let Some(t) = self.tol_tool.take() else {
            return;
        };
        if let Some(before) = t.before {
            self.push_undo(before);
        }
        self.face_mode = t.faces_before;
        self.selected_face = None;
        self.upload_pending = true;
    }

    /// Bring the PMI shown up to date with the bodies: what was read with them and what was
    /// given to them, measured on them as they are.
    pub(super) fn refresh_pmi(&mut self) {
        let given: Vec<&crate::model::Body> = self
            .bodies
            .iter()
            .filter(|b| !b.callouts.is_empty())
            .collect();
        self.pmi_made
            .retain(|id, _| given.iter().any(|b| b.id == *id));
        for b in given {
            let Some(built) = self.cache.get(b.id) else {
                continue;
            };
            let read = self.pmi.get(&b.id);
            let same = |m: &ShownPmi| {
                Arc::ptr_eq(&m.built, built)
                    && m.callouts == b.callouts
                    && m.read.as_ref().map(Arc::as_ptr) == read.map(Arc::as_ptr)
            };
            if self.pmi_made.get(&b.id).is_some_and(same) {
                continue;
            }
            let (pmi, shown) = callout::joined(read, built, &b.callouts);
            let made = ShownPmi {
                built: built.clone(),
                callouts: b.callouts.clone(),
                read: read.cloned(),
                pmi,
                shown,
            };
            self.pmi_made.insert(b.id, made);
        }
        let mut now = self.pmi.clone();
        now.extend(self.pmi_made.iter().map(|(id, m)| (*id, m.pmi.clone())));
        let same = now.len() == self.pmi_shown.len()
            && now
                .iter()
                .all(|(id, p)| self.pmi_shown.get(id).is_some_and(|q| Arc::ptr_eq(p, q)));
        if !same {
            self.pmi_shown = now;
            self.upload_pending = true;
        }
    }

    /// The faces the tool shows as picked: its own, or those of the callout being set.
    pub(super) fn tol_faces(&self) -> Option<(u64, Vec<usize>)> {
        let t = self.tol_tool.as_ref()?;
        let id = t.body?;
        let part = self.cache.get(id)?.part.as_ref()?;
        let faces = match t.picked {
            None => t.on.clone(),
            Some(k) => {
                let c = self.bodies.iter().find(|b| b.id == id)?.callouts.get(k)?;
                c.on.iter()
                    .chain(&c.to)
                    .filter_map(|f| f.found(part))
                    .flat_map(|f| callout::feature(part, f))
                    .collect()
            }
        };
        Some((id, faces))
    }

    /// The callout under the ray that no body stands before, and where on its plane it is hit.
    fn callout_at(&self, (o, d): (Vec3, Vec3)) -> Option<Hit> {
        let front = super::pick_face(&self.shown_bodies(), &self.cache, o, d);
        let front = front.map_or(f64::INFINITY, |(_, _, p)| (p - o).length());
        let mut best: Option<(f64, Hit)> = None;
        for b in self.bodies.iter().filter(|b| b.visible) {
            let Some(made) = self.pmi_made.get(&b.id) else {
                continue;
            };
            let wx = b.world_xform();
            let back = wx.inverse();
            for s in &made.shown {
                let Some(p) = s.hit(back.point(o), back.dir(d)) else {
                    continue;
                };
                let gap = 1.0;
                let [x0, y0, x1, y1] = s.area;
                if !(x0 - gap..=x1 + gap).contains(&p[0]) || !(y0 - gap..=y1 + gap).contains(&p[1])
                {
                    continue;
                }
                let to = wx.point(s.at(p)) - o;
                let far = to.length();
                // (one that lies on a face is before it)
                if to.dot(d) > 0.0 && far < front * (1.0 + 1e-4) && best.is_none_or(|b| far < b.0) {
                    best = Some((far, (b.id, s.members[0], p)));
                }
            }
        }
        best.map(|b| b.1)
    }

    /// Clicks and drags of the tool in the view; whether the pointer is the tool's.
    pub(super) fn tol_input(&mut self, ui: &egui::Ui, rect: Rect, resp: &egui::Response) -> bool {
        use egui::PointerButton::Primary;
        if self.tol_tool.is_none() || self.explode_open {
            return false;
        }
        if resp.drag_started_by(Primary) {
            let from = ui.input(|i| i.pointer.press_origin());
            let hit = from.and_then(|p| self.callout_at(self.view_ray(rect, p)));
            if let Some((id, k, p)) = hit {
                let anchor = self.pmi_made[&id]
                    .shown
                    .iter()
                    .find(|s| s.members.contains(&k))
                    .and_then(|s| s.anchor)
                    .unwrap_or(p);
                let before = self.bodies.clone();
                if let Some(t) = &mut self.tol_tool {
                    (t.body, t.picked) = (Some(id), Some(k));
                    t.grab = Some([p[0] - anchor[0], p[1] - anchor[1]]);
                    t.before.get_or_insert(before);
                }
                self.selected = Some(id);
            }
        }
        let held = self.tol_tool.as_ref().and_then(|t| {
            let grab = t.grab?;
            Some((t.body?, t.picked?, grab))
        });
        if let Some((id, k, grab)) = held {
            let now = resp
                .interact_pointer_pos()
                .filter(|_| resp.dragged_by(Primary));
            if let Some(p) = now {
                self.drag_callout(id, k, self.view_ray(rect, p), grab);
            } else if let Some(t) = &mut self.tol_tool {
                t.grab = None;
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
        let callout = self.callout_at(self.view_ray(rect, p));
        if let Some((id, k, _)) = callout.filter(|_| !more) {
            if let Some(t) = &mut self.tol_tool {
                (t.body, t.picked, t.to) = (Some(id), Some(k), false);
                t.on.clear();
            }
            self.selected = Some(id);
            self.upload_pending = true;
            return true;
        }
        // a face: alone, with the others (Ctrl or Shift), or what a distance goes to
        let (o, dir) = self.view_ray(rect, p);
        let hit = super::pick_face(&self.shown_bodies(), &self.cache, o, dir);
        let Some((id, f, _)) = hit else {
            if let Some(t) = &mut self.tol_tool {
                t.on.clear();
                t.picked = None;
                t.to = false;
            }
            self.upload_pending = true;
            return true;
        };
        self.pick_for_tolerance(id, f, more);
        true
    }

    /// Face `f` of body `id` clicked with the tool open; `more`: with those picked before.
    pub(super) fn pick_for_tolerance(&mut self, id: u64, f: usize, more: bool) {
        self.selected = Some(id);
        self.upload_pending = true;
        let Some(t) = &mut self.tol_tool else { return };
        t.picked = None;
        if t.to && t.body == Some(id) {
            t.to = false;
            self.give_callout(Says::Size(Size::default()), Some(f));
            return;
        }
        t.to = false;
        if t.body != Some(id) {
            t.on.clear();
        }
        t.body = Some(id);
        match t.on.iter().position(|x| *x == f) {
            Some(i) if more => {
                t.on.remove(i);
            }
            _ if more => t.on.push(f),
            _ => t.on = vec![f],
        }
    }

    /// Say `says` of the faces picked (with `to` of the distance to that face); it is then the
    /// one being set. What cannot be said is not given, and the status line says why.
    pub(super) fn give_callout(&mut self, says: Says, to: Option<usize>) {
        let Some(t) = &self.tol_tool else { return };
        let Some(id) = t.body else { return };
        let on = t.on.clone();
        let Some(built) = self.cache.get(id).cloned() else {
            return;
        };
        let Some(part) = built.part.as_deref() else {
            self.status = tr("This body has no B-Rep faces").into();
            return;
        };
        let face = |f: &usize| FaceRef::of(part, *f);
        let c = Callout {
            on: on.iter().filter_map(face).collect(),
            to: to.as_ref().and_then(face),
            says,
            dir: Vec3::ZERO,
            up: Vec3::ZERO,
            place: [0.0; 3],
        };
        let before = self.bodies.clone();
        let Some(b) = self.bodies.iter_mut().find(|b| b.id == id) else {
            return;
        };
        let k = callout::settle(&built, &mut b.callouts, c);
        let wrong = callout::check(part, &b.callouts, Some(k), &b.callouts[k]).err();
        // (a frame may be waiting for its datum; nothing else is kept that does not hold)
        if let Some(e) = wrong.filter(|_| !matches!(b.callouts[k].says, Says::Frame(_))) {
            b.callouts.truncate(k);
            self.status = crate::i18n::tr_said(e);
            return;
        }
        self.push_undo(before);
        self.upload_pending = true;
        if let Some(t) = &mut self.tol_tool {
            t.picked = Some(k);
        }
    }

    /// Take callout `k` of body `id` along with the pointer's ray.
    fn drag_callout(&mut self, id: u64, k: usize, (o, d): (Vec3, Vec3), grab: [f64; 2]) {
        let Some(built) = self.cache.get(id).cloned() else {
            return;
        };
        let Some(made) = self.pmi_made.get(&id) else {
            return;
        };
        let Some(b) = self.bodies.iter_mut().find(|b| b.id == id) else {
            return;
        };
        let Some(s) = made.shown.iter().find(|s| s.members.contains(&k)) else {
            return;
        };
        let back = b.world_xform().inverse();
        let Some(p) = s.hit(back.point(o), back.dir(d)) else {
            return;
        };
        let to = [p[0] - grab[0], p[1] - grab[1]];
        callout::take_to(&built, &mut b.callouts, k, to);
        self.upload_pending = true;
        self.dirty = true;
    }

    /// Takes the callout being set off; whether there was one.
    pub(super) fn remove_callout(&mut self) -> bool {
        let Some((id, k)) = self
            .tol_tool
            .as_ref()
            .and_then(|t| Some((t.body?, t.picked?)))
        else {
            return false;
        };
        let before = self.bodies.clone();
        let Some(b) = self.bodies.iter_mut().find(|b| b.id == id) else {
            return false;
        };
        if k >= b.callouts.len() {
            return false;
        }
        let was = b.callouts.remove(k);
        if let Some(built) = self.cache.get(id) {
            // those that stood with a size that is gone find a place of their own
            if matches!(was.says, Says::Size(_)) && was.to.is_none() {
                let first = b
                    .callouts
                    .iter()
                    .position(|c| c.on == was.on && c.dir == was.dir && c.to.is_none());
                if let Some(first) = first {
                    callout::place(built, &mut b.callouts, first);
                }
            }
        }
        self.push_undo(before);
        self.upload_pending = true;
        if let Some(t) = &mut self.tol_tool {
            t.picked = None;
        }
        true
    }

    /// The box around the callout being set.
    pub(super) fn tol_paint(&self, ui: &egui::Ui, rect: Rect) {
        let Some((id, k)) = self
            .tol_tool
            .as_ref()
            .and_then(|t| Some((t.body?, t.picked?)))
        else {
            return;
        };
        let (Some(b), Some(made)) = (
            self.bodies.iter().find(|b| b.id == id),
            self.pmi_made.get(&id),
        ) else {
            return;
        };
        let Some(s) = made.shown.iter().find(|s| s.members.contains(&k)) else {
            return;
        };
        let wx = b.world_xform();
        let [x0, y0, x1, y1] = s.area;
        let pts: Option<Vec<Pos2>> = [
            [x0 - 1.5, y0 - 1.5],
            [x1 + 1.5, y0 - 1.5],
            [x1 + 1.5, y1 + 1.5],
            [x0 - 1.5, y1 + 1.5],
        ]
        .iter()
        .map(|p| {
            let (w, h) = (rect.width() as f64, rect.height() as f64);
            self.camera
                .project(wx.point(s.at(*p)), w, h)
                .map(|q| pos2(rect.left() + q[0] as f32, rect.top() + q[1] as f32))
        })
        .collect();
        if let Some(pts) = pts {
            let c = crate::ui::palette(ui.ctx()).accent;
            ui.painter()
                .add(egui::Shape::closed_line(pts, Stroke::new(1.5, c)));
        }
    }

    pub(super) fn tolerances_ui(&mut self, ctx: &egui::Context) {
        let Some(mut t) = self.tol_tool.take() else {
            return;
        };
        let body = t
            .body
            .and_then(|id| self.bodies.iter().find(|b| b.id == id));
        let built = body.and_then(|b| self.cache.get(b.id)).cloned();
        let part = built.as_ref().and_then(|b| b.part.clone());
        let mut open = true;
        // what is asked for, done once the panel is drawn
        let mut say: Option<Says> = None;
        let mut remove = false;
        let mut set: Option<Callout> = None;
        let mut plane = None;
        crate::ui::task_window(tr("Dimensions and tolerances"))
            .open(&mut open)
            .show(ctx, |ui| {
                let pal = crate::ui::palette(ui.ctx());
                let (Some(b), Some(part)) = (body, &part) else {
                    ui.weak(tr("Click a face of a body to say something of it."));
                    return;
                };
                let all = &b.callouts;
                egui::Frame::new()
                    .fill(if t.on.is_empty() || t.to {
                        pal.accent_soft
                    } else {
                        pal.surface
                    })
                    .corner_radius(6.0)
                    .inner_margin(8.0)
                    .show(ui, |ui| {
                        ui.set_width(ui.available_width());
                        ui.small(&b.name);
                        if t.to {
                            ui.label(tr("Click the face the distance goes to"));
                        } else if let Some(f) = t.on.first() {
                            let kinds = callout::features(part, &t.on);
                            let name = tr(kin_name(callout::kin(part, *f)));
                            ui.horizontal_wrapped(|ui| {
                                ui.label(if kinds.len() > 1 {
                                    format!("{} × {name}", kinds.len())
                                } else {
                                    name.to_string()
                                });
                                if ui.small_button(tr("Start over")).clicked() {
                                    t.on.clear();
                                }
                            });
                            ui.small(tr("Ctrl + click adds faces (a pattern of holes)"));
                        } else {
                            ui.label(tr("Click a face, or a callout to change it"));
                        }
                    });
                ui.add_space(4.0);
                if !t.on.is_empty() && !t.to {
                    let kin = callout::kin(part, t.on[0]);
                    ui.horizontal_wrapped(|ui| {
                        let next = callout::next_letter(all);
                        if ui.button(tf!("Datum {}", next)).clicked() {
                            say = Some(Says::Datum(next));
                        }
                        if kin.is_sized() && ui.button(tr("Size")).clicked() {
                            say = Some(Says::Size(Size::default()));
                        }
                        let one = callout::features(part, &t.on).len() == 1;
                        if one
                            && !matches!(kin, Kin::Straight | Kin::Free)
                            && ui
                                .button(tr("Distance…"))
                                .on_hover_text(tr(
                                    "The distance to a second face, or the angle between them",
                                ))
                                .clicked()
                        {
                            t.to = true;
                            t.picked = None;
                        }
                        if ui.button(tr("Surface texture")).clicked() {
                            say = Some(Says::Finish(3.2, Removal::Any));
                        }
                        if ui.button(tr("Note")).clicked() {
                            say = Some(Says::Note(tr("Note").into()));
                        }
                    });
                    ui.horizontal_wrapped(|ui| {
                        ui.spacing_mut().item_spacing = vec2(3.0, 3.0);
                        for c in Characteristic::ALL {
                            let f = first_frame(part, all, &t.on, c);
                            // (a datum still to be given does not stand in the way)
                            let known = callout::letters(part, all);
                            let able = match f.check(kin, &known) {
                                Ok(()) => true,
                                Err(_) => {
                                    c.needs_datum() && {
                                        let mut g = f.clone();
                                        g.datums = vec![("A".into(), Material::Any)];
                                        g.check(kin, &[("A".into(), false)]).is_ok()
                                    }
                                }
                            };
                            if symbol_button(ui, c, able, false).clicked() {
                                say = Some(Says::Frame(f));
                            }
                        }
                    });
                } else if t.on.is_empty() && t.picked.is_none() {
                    ui.horizontal(|ui| {
                        if ui
                            .button(tr("Note on the whole part"))
                            .on_hover_text(tr("General tolerances, edges, material, treatment"))
                            .clicked()
                        {
                            say = Some(Says::Note("ISO 2768-mK".into()));
                        }
                    });
                }
                if let Some((k, c)) = t.picked.and_then(|k| Some((k, all.get(k)?))) {
                    let mut c = c.clone();
                    ui.separator();
                    egui::Frame::group(ui.style()).show(ui, |ui| {
                        ui.set_width(ui.available_width());
                        ui.horizontal(|ui| {
                            ui.strong(said(part, &c));
                            ui.with_layout(
                                egui::Layout::right_to_left(egui::Align::Center),
                                |ui| {
                                    if ui.small_button(tr("Remove")).clicked() {
                                        remove = true;
                                    }
                                },
                            );
                        });
                        callout_ui(ui, part, all, k, &mut c);
                        // the plane it is read on
                        let now = callout::plane_of(&c);
                        let name = now.map_or(tr("own plane"), |i| tr(callout::PLANES[i].0));
                        ui.horizontal(|ui| {
                            ui.label(tr("Plane"));
                            egui::ComboBox::from_id_salt("tol-plane")
                                .selected_text(name)
                                .show_ui(ui, |ui| {
                                    for (i, (n, ..)) in callout::PLANES.iter().enumerate() {
                                        if ui.selectable_label(now == Some(i), tr(n)).clicked() {
                                            plane = Some(i);
                                        }
                                    }
                                });
                        });
                        if let Err(e) = callout::check(part, all, Some(k), &c) {
                            ui.colored_label(pal.warn, crate::i18n::tr_said(e));
                        }
                        let gone = callout::gone(part, &c);
                        if gone > 0 && gone < c.on.len() {
                            ui.colored_label(
                                pal.warn,
                                tf!("{} of its {} faces are gone", gone, c.on.len()),
                            );
                        }
                    });
                    if c != all[k] {
                        set = Some(c);
                    }
                }
                if !all.is_empty() {
                    ui.separator();
                    ui.small(tf!("On this body: {}", all.len()));
                    for (k, c) in all.iter().enumerate() {
                        let bad = callout::check(part, all, Some(k), c).err();
                        let mut label = egui::RichText::new(said(part, c));
                        if bad.is_some() {
                            label = label.color(pal.warn);
                        }
                        let mut r = ui.selectable_label(t.picked == Some(k), label);
                        if let Some(e) = bad {
                            r = r.on_hover_text(crate::i18n::tr_said(e));
                        }
                        if r.clicked() {
                            t.picked = (t.picked != Some(k)).then_some(k);
                            t.on.clear();
                            t.to = false;
                        }
                    }
                }
            });
        let (id, picked) = (t.body, t.picked);
        let was = self.tol_faces_of(&t);
        self.tol_tool = Some(t);
        if let Some(says) = say {
            self.give_callout(says, None);
        } else if remove {
            self.remove_callout();
        } else if set.is_some() || plane.is_some() {
            let before = self.bodies.clone();
            let b = self.bodies.iter_mut().find(|b| Some(b.id) == id);
            if let (Some(b), Some(k), Some(built)) = (b, picked, &built) {
                if let Some(c) = set {
                    b.callouts[k] = c;
                }
                if let Some(i) = plane {
                    callout::turn_to(built, &mut b.callouts, k, i);
                }
                if let Some(t) = &mut self.tol_tool {
                    t.before.get_or_insert(before);
                }
                self.dirty = true;
                self.upload_pending = true;
            }
        }
        // a change is one step to undo, from when it begins until it is let go
        let busy = ctx.egui_wants_keyboard_input() || ctx.input(|i| i.pointer.any_down());
        if !busy {
            let before = self.tol_tool.as_mut().and_then(|t| t.before.take());
            if let Some(before) = before {
                self.push_undo(before);
                // (so that the undo button is seen to take it)
                ctx.request_repaint();
            }
        }
        if self.tol_tool.as_ref().map(|t| self.tol_faces_of(t)) != Some(was) {
            self.upload_pending = true;
        }
        if !open {
            self.close_tolerances();
        }
    }

    fn tol_faces_of(&self, t: &TolTool) -> (Option<u64>, Vec<usize>, Option<usize>) {
        (t.body, t.on.clone(), t.picked)
    }
}

/// What is set on callout `k` of `all`.
fn callout_ui(ui: &mut egui::Ui, part: &Part, all: &[Callout], k: usize, c: &mut Callout) {
    match &mut c.says {
        Says::Datum(l) => {
            ui.horizontal(|ui| {
                ui.label(tr("Letter"));
                if ui
                    .add(egui::TextEdit::singleline(l).desired_width(40.0))
                    .changed()
                {
                    *l = l.to_uppercase();
                }
            });
        }
        Says::Note(text) => {
            ui.add(
                egui::TextEdit::multiline(text)
                    .desired_rows(2)
                    .desired_width(f32::INFINITY),
            );
        }
        Says::Finish(ra, how) => {
            ui.horizontal(|ui| {
                ui.label("Ra");
                ui.add(
                    egui::DragValue::new(ra)
                        .speed(0.05)
                        .range(0.01..=100.0)
                        .max_decimals(2),
                );
            });
            for (h, said) in [
                (Removal::Any, tr("any process")),
                (Removal::Required, tr("material removed")),
                (Removal::Prohibited, tr("no material removed")),
            ] {
                ui.radio_value(how, h, said);
            }
        }
        Says::Size(s) => {
            let round = c.to.is_none();
            if round {
                let mut radius = s.radius.unwrap_or(false);
                ui.horizontal_wrapped(|ui| {
                    if ui.radio_value(&mut radius, false, tr("diameter")).clicked()
                        || ui.radio_value(&mut radius, true, tr("radius")).clicked()
                    {
                        s.radius = Some(radius);
                    }
                });
            }
            ui.horizontal_wrapped(|ui| {
                for (look, said) in [
                    (Look::Plain, tr("plain")),
                    (Look::Basic, tr("exact (boxed)")),
                    (Look::Reference, tr("for reference")),
                ] {
                    ui.radio_value(&mut s.look, look, said);
                }
            });
            ui.horizontal(|ui| {
                ui.label(tr("Before"));
                ui.add(
                    egui::TextEdit::singleline(&mut s.before)
                        .desired_width(50.0)
                        .hint_text("4× "),
                );
                ui.label(tr("After"));
                ui.add(
                    egui::TextEdit::singleline(&mut s.after)
                        .desired_width(70.0)
                        .hint_text(" H7"),
                );
            });
            super::dims::limits_ui(ui, &mut s.limits);
        }
        Says::Frame(f) => {
            let kin =
                c.on.iter()
                    .find_map(|x| x.found(part))
                    .map_or(Kin::Free, |x| callout::kin(part, x));
            let known = callout::letters(part, all);
            ui.horizontal(|ui| {
                egui::ComboBox::from_id_salt(("tol-what", k))
                    .selected_text(tr(f.what.name()))
                    .show_ui(ui, |ui| {
                        for w in Characteristic::ALL {
                            ui.selectable_value(&mut f.what, w, tr(w.name()));
                        }
                    });
            });
            if f.what.is_form() {
                f.datums.clear();
            }
            let sized = kin.is_sized();
            ui.horizontal(|ui| {
                ui.label(tr("Zone"));
                ui.add(
                    egui::DragValue::new(&mut f.zone)
                        .speed(0.005)
                        .range(0.0..=100.0)
                        .max_decimals(4),
                );
                if sized || kin.has_axis() || f.round {
                    ui.checkbox(&mut f.round, "Ø")
                        .on_hover_text(tr("A round zone about the axis"));
                }
                if sized || f.material != Material::Any {
                    material_ui(ui, ("tol-m", k, 0), &mut f.material);
                }
            });
            if !f.what.is_form() {
                ui.horizontal_wrapped(|ui| {
                    ui.label(tr("Datums"));
                    for i in 0..3 {
                        let now = f.datums.get(i).cloned();
                        if now.is_none() && i > f.datums.len() {
                            break;
                        }
                        let mut take = None;
                        egui::ComboBox::from_id_salt(("tol-datum", k, i))
                            .width(44.0)
                            .selected_text(now.as_ref().map_or("—", |d| d.0.as_str()))
                            .show_ui(ui, |ui| {
                                if ui.selectable_label(now.is_none(), "—").clicked() {
                                    take = Some(None);
                                }
                                for (l, _) in &known {
                                    let on = now.as_ref().is_some_and(|d| d.0 == *l);
                                    if ui.selectable_label(on, l).clicked() {
                                        take = Some(Some(l.clone()));
                                    }
                                }
                            });
                        match take {
                            Some(None) => f.datums.truncate(i),
                            Some(Some(l)) => match f.datums.get_mut(i) {
                                Some(d) => *d = (l, Material::Any),
                                None => f.datums.push((l, Material::Any)),
                            },
                            None => {}
                        }
                        if let Some(d) = f.datums.get_mut(i) {
                            if known.iter().any(|(l, sized)| *l == d.0 && *sized) {
                                material_ui(ui, ("tol-m", k, i + 1), &mut d.1);
                            }
                        }
                    }
                });
            }
        }
    }
}

fn material_ui(ui: &mut egui::Ui, id: impl std::hash::Hash + std::fmt::Debug, m: &mut Material) {
    let name = |m: Material| match m {
        Material::Any => "—",
        Material::Maximum => "(M)",
        Material::Least => "(L)",
    };
    egui::ComboBox::from_id_salt(id)
        .width(44.0)
        .selected_text(name(*m))
        .show_ui(ui, |ui| {
            for (x, said) in [
                (Material::Any, tr("at any size")),
                (Material::Maximum, tr("(M) at maximum material")),
                (Material::Least, tr("(L) at least material")),
            ] {
                ui.selectable_value(m, x, said);
            }
        });
}
