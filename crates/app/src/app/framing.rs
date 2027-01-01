//! Create ▸ Frames: the lines members stand on (a frame in bays, a truss, straight lines), and
//! the members along the lines of any bodies, each group with a section of the catalogue (see
//! `crate::frames`, `crate::skeleton`). Where members meet and how they are cut is drawn while
//! the window is open, without a solid being made.

use super::bends::len_row;
use super::NurbixApp;
use crate::derived::{Make, Source, Wires};
use crate::frames::{cut_csv, Along, CutRow, FrameGroup, Frames, Joint, LineId, Which, STEEL};
use crate::i18n::{tf, tr, tr_said};
use crate::model::{refresh_cache, Geometry};
use crate::skeleton::{Cage, Skeleton, Truss, TrussKind};
use eframe::egui::{self, Color32, Pos2, Rect, Stroke};
use nurbix_brep::profiles::{families, find, of_face, Shape, Size};
use nurbix_brep::structure::{ghost, Corner, Group};
use nurbix_brep::{EdgeRef, Part, Xform};
use nurbix_nurbs::Vec3;
use std::collections::HashMap;
use std::sync::Arc;

/// The window of the lines members stand on.
pub(super) struct SkeletonDialog {
    pub(super) what: Skeleton,
    edit: Option<u64>,
}

/// A body whose lines members run along.
#[derive(Clone, Debug, PartialEq)]
pub(super) struct Held {
    /// The body; none once it is gone (the frame holds what it last was).
    pub(super) body: Option<u64>,
    pub(super) kept: Option<Source>,
}

impl Held {
    pub(super) fn of(s: &Source, bodies: &[crate::model::Body]) -> Held {
        let body = s.body.filter(|id| bodies.iter().any(|b| b.id == *id));
        Held {
            body,
            kept: body.is_none().then(|| s.clone()),
        }
    }

    /// The number of the body `id` among those held, put to them if it is not one.
    pub(super) fn hold(all: &mut Vec<Held>, id: u64) -> usize {
        let of = Held {
            body: Some(id),
            kept: None,
        };
        all.iter().position(|h| *h == of).unwrap_or_else(|| {
            all.push(of);
            all.len() - 1
        })
    }
}

/// Where members meet.
struct Knot {
    at: Vec3,
    /// The ends of lines that lie there, and the lines that run through.
    ends: Vec<(LineId, usize)>,
    mitred: bool,
}

/// What is drawn of a frame that is not made yet.
struct Shown {
    lines: Vec<Vec<Vec3>>,
    knots: Vec<Knot>,
    /// How many members each group has.
    counts: Vec<usize>,
    /// The number written at each member, by its line.
    numbers: Vec<(Vec3, LineId)>,
}

pub(super) struct FrameDialog {
    from: Vec<Held>,
    pub(super) what: Frames,
    /// The group shown.
    pub(super) at: usize,
    /// Whether the joints are shown, and which is chosen.
    pub(super) joints: bool,
    pub(super) knot: usize,
    edit: Option<u64>,
    /// What was last worked out: the frame, and the bodies at what revision.
    tried: Option<(Frames, Vec<(Held, u64)>)>,
    parts: HashMap<usize, Part>,
    shown: Result<Shown, String>,
}

/// The section a new frame begins with.
fn first_size() -> &'static Size {
    find("SHS 40x40x3").unwrap_or(&families()[0].sizes[0])
}

fn group_of(size: &Size, lines: Vec<Along>) -> FrameGroup {
    FrameGroup {
        size: size.name.clone(),
        is: Group::of(size.shape.clone()),
        lines,
        which: Which::All,
    }
}

impl NurbixApp {
    pub(super) fn open_skeleton(&mut self) {
        self.skeleton = Some(SkeletonDialog {
            what: Skeleton::Cage(Cage::default()),
            edit: None,
        });
    }

    pub(super) fn open_skeleton_of(&mut self, id: u64) {
        let of = self.bodies.iter().find(|b| b.id == id);
        if let Some(Geometry::Linked {
            make: Make::Wires(Wires::Skeleton(s)),
            ..
        }) = of.map(|b| &b.geom)
        {
            self.skeleton = Some(SkeletonDialog {
                what: s.clone(),
                edit: Some(id),
            });
        }
    }

    /// Whether a click in the view adds a point to the lines being drawn.
    pub(super) fn skeleton_takes_points(&self) -> bool {
        matches!(
            self.skeleton.as_ref().map(|d| &d.what),
            Some(Skeleton::Path { .. })
        )
    }

    pub(super) fn skeleton_point(&mut self, at: Option<Vec3>) {
        let to = self.loft_space(self.skeleton.as_ref().and_then(|d| d.edit));
        let Some(Skeleton::Path { points, .. }) = self.skeleton.as_mut().map(|d| &mut d.what)
        else {
            return;
        };
        match at.map(|p| to.point(p)) {
            Some(p) => points.push([p.x, p.y, p.z]),
            None => self.status = tr("Click a corner, an edge or a face for the next point").into(),
        }
    }

    pub(super) fn skeleton_ui(&mut self, ctx: &egui::Context) {
        let Some(mut d) = self.skeleton.take() else {
            return;
        };
        let (mut open, mut apply, mut on, mut cancel) = (true, false, false, false);
        let lines = d.what.lines();
        crate::ui::task_window(tr("Lines for a frame"))
            .open(&mut open)
            .show(ctx, |ui| {
                egui::Grid::new("skeleton").num_columns(2).show(ui, |ui| {
                    ui.label(tr("Kind"));
                    skeleton_kind(ui, &mut d.what);
                    ui.end_row();
                    skeleton_rows(ui, &mut d.what);
                    for (name, v) in d.what.values_mut() {
                        ui.label(tr(name));
                        let drag = match COUNTS.contains(&name) {
                            true => (egui::DragValue::new(v).speed(0.03))
                                .range(1.0..=200.0)
                                .max_decimals(0),
                            false => crate::units::len(v).speed(1.0).range(0.0..=1e6),
                        };
                        ui.add(drag);
                        ui.end_row();
                    }
                });
                if let Skeleton::Path { points, closed } = &mut d.what {
                    super::wires::points_rows(ui, points);
                    ui.checkbox(closed, tr("Closed"));
                    ui.weak(tr(
                        "Click corners, edges or faces in the view for more points, or type them.",
                    ));
                }
                match &lines {
                    Ok(l) => {
                        let long: f64 = l.iter().map(|l| (l[1] - l[0]).length()).sum();
                        ui.weak(tf!(
                            "{} lines, {} long",
                            l.len(),
                            crate::units::length(long)
                        ));
                    }
                    Err(e) => {
                        ui.colored_label(ui.visuals().error_fg_color, tr_said(e));
                    }
                }
                ui.horizontal_wrapped(|ui| {
                    let fine = lines.is_ok();
                    if d.edit.is_none() {
                        let next = egui::Button::new(tr("Put members on them…"));
                        on = ui.add_enabled(fine, next).clicked();
                    }
                    let text = tr(if d.edit.is_some() { "Apply" } else { "Make" });
                    apply = ui.add_enabled(fine, egui::Button::new(text)).clicked();
                    cancel = ui.button(tr("Cancel")).clicked();
                });
            });
        if apply || on {
            let edit = d.edit;
            self.apply_skeleton(d);
            if on && edit.is_none() {
                self.open_frame();
            }
        } else if open && !cancel {
            self.skeleton = Some(d);
        }
    }

    pub(super) fn apply_skeleton(&mut self, d: SkeletonDialog) {
        let make = Make::Wires(Wires::Skeleton(d.what));
        let name = tr(make.label());
        let from = Vec::new();
        self.take_made(Geometry::Linked { from, make }, d.edit, &[]);
        if let (None, Some(id)) = (d.edit, self.selected) {
            self.rename(id, format!("{name} {id}"));
            self.fit_view();
        }
        self.apply_parameters();
        self.status = name.into();
    }

    /// The bodies picked, or their edges, as lines of a frame.
    fn picked_lines(&self, d: &mut FrameDialog) -> Vec<Along> {
        let to = self.loft_space(d.edit);
        let mut out = Vec::new();
        for c in &self.curves {
            let Some((id, edge)) = c.source.filter(|s| Some(s.0) != d.edit) else {
                continue;
            };
            let Some(part) = self.world_part(id).map(|p| p.transformed(&to)) else {
                continue;
            };
            if edge < part.edges().len() {
                let k = Held::hold(&mut d.from, id);
                out.push(Along::Edge(k, EdgeRef::of(&part, edge)));
            }
        }
        if out.is_empty() {
            for id in self.picked_bodies() {
                let part = self.cache.get(id).and_then(|c| c.part.as_ref());
                if Some(id) != d.edit && part.is_some() {
                    let k = Held::hold(&mut d.from, id);
                    out.push(Along::All(k));
                }
            }
        }
        out
    }

    /// Opens the window on the lines picked, else on the curves shown.
    pub(super) fn open_frame(&mut self) {
        refresh_cache(&self.bodies, &mut self.cache);
        let mut d = FrameDialog {
            from: Vec::new(),
            what: Frames::new(Vec::new()),
            at: 0,
            joints: false,
            knot: 0,
            edit: None,
            tried: None,
            parts: HashMap::new(),
            shown: Err(String::new()),
        };
        let mut lines = self.picked_lines(&mut d);
        if lines.is_empty() {
            let wire = |b: &&crate::model::Body| {
                let part = self.cache.get(b.id).and_then(|c| c.part.as_ref());
                b.visible && part.is_some_and(|p| p.is_wire())
            };
            for b in self.bodies.iter().filter(wire) {
                lines.push(Along::All(d.from.len()));
                d.from.push(Held {
                    body: Some(b.id),
                    kept: None,
                });
            }
        }
        d.what.groups = vec![group_of(first_size(), lines)];
        self.framing = Some(d);
    }

    /// Opens it again on the frame `id`.
    pub(super) fn open_frame_of(&mut self, id: u64) {
        let Some(b) = self.bodies.iter().find(|b| b.id == id) else {
            return;
        };
        let Geometry::Linked {
            from,
            make: Make::Frame(f),
        } = &b.geom
        else {
            return;
        };
        self.framing = Some(FrameDialog {
            from: from.iter().map(|s| Held::of(s, &self.bodies)).collect(),
            what: (**f).clone(),
            at: 0,
            joints: false,
            knot: 0,
            edit: Some(id),
            tried: None,
            parts: HashMap::new(),
            shown: Err(String::new()),
        });
    }

    /// What the window asks for, as the geometry of a body.
    fn frame_geom(&self, d: &FrameDialog) -> Result<(Vec<Source>, Frames), String> {
        let to = self.loft_space(d.edit);
        let mut from: Vec<Source> = Vec::new();
        let mut what = d.what.clone();
        let mut now: HashMap<usize, usize> = HashMap::new();
        for a in what.groups.iter_mut().flat_map(|g| &mut g.lines) {
            let (Along::All(k) | Along::Edge(k, _)) = a;
            let at = match now.get(k) {
                Some(at) => *at,
                None => {
                    let h = d.from.get(*k).ok_or("a line's body is missing")?;
                    let at = self.loft_source(&mut from, h.body, &h.kept, d.edit, to)?;
                    let at = at.ok_or("a line's body is missing")?;
                    now.insert(*k, at);
                    at
                }
            };
            *k = at;
        }
        let known = |l: LineId| now.get(&l.0).map(|k| (*k, l.1));
        what.joints = (what.joints.iter())
            .filter_map(|j| {
                Some(Joint {
                    at: (known(j.at.0)?, j.at.1),
                    first: j.first.and_then(known),
                    ..*j
                })
            })
            .collect();
        Ok((from, what))
    }

    /// Works out what is drawn, where something changed.
    fn try_frame(&self, d: &mut FrameDialog) {
        let rev = |h: &Held| {
            let b = self.bodies.iter().find(|b| Some(b.id) == h.body);
            (h.clone(), b.map_or(0, |b| b.rev))
        };
        let held: Vec<(Held, u64)> = d.from.iter().map(rev).collect();
        if d.tried
            .as_ref()
            .is_some_and(|t| t.0 == d.what && t.1 == held)
        {
            return;
        }
        let to = self.loft_space(d.edit);
        if d.tried.as_ref().is_none_or(|t| t.1 != held) {
            d.parts.clear();
            for (k, h) in d.from.iter().enumerate() {
                let part = match (h.body, &h.kept) {
                    (Some(id), _) => self.world_part(id).map(|p| p.transformed(&to)),
                    (None, Some(s)) => s.part().ok(),
                    _ => None,
                };
                d.parts.extend(part.map(|p| (k, p)));
            }
        }
        d.shown = shown(&d.what, &d.parts, &to.inverse());
        d.tried = Some((d.what.clone(), held));
    }

    pub(super) fn framing_ui(&mut self, ctx: &egui::Context) {
        let Some(mut d) = self.framing.take() else {
            return;
        };
        self.try_frame(&mut d);
        let (mut open, mut apply, mut cancel) = (true, false, false);
        let (mut lines, mut add, mut skeleton) = (false, false, false);
        let own = self.picked_section();
        let names: Vec<String> = (d.from.iter())
            .map(|h| {
                let b = self.bodies.iter().find(|b| Some(b.id) == h.body);
                b.map_or(tr("(deleted body)").to_string(), |b| b.name.clone())
            })
            .collect();
        let any =
            !self.curves.is_empty() || (self.picked_bodies().iter()).any(|id| Some(*id) != d.edit);
        crate::ui::task_window(tr("Frame of members"))
            .open(&mut open)
            .show(ctx, |ui| {
                ui.horizontal_wrapped(|ui| {
                    for (k, g) in d.what.groups.iter().enumerate() {
                        let n = d.shown.as_ref().map_or(0, |s| s.counts[k]);
                        let text = format!("{}. {} ({n})", k + 1, g.size);
                        ui.selectable_value(&mut d.at, k, text);
                    }
                    let tip = tr("Another section, on lines of its own or taken from this one's: of two groups that have a line the later takes it");
                    add = ui.button("+").on_hover_text(tip).clicked();
                    if d.what.groups.len() > 1
                        && ui.button("−").on_hover_text(tr("Remove this group")).clicked()
                    {
                        d.what.groups.remove(d.at);
                        d.at = d.at.min(d.what.groups.len() - 1);
                    }
                });
                ui.separator();
                let at = d.at.min(d.what.groups.len() - 1);
                let g = &mut d.what.groups[at];
                egui::Grid::new("frame-group").num_columns(2).show(ui, |ui| {
                    section_rows(ui, ("frame", at), &mut g.size, &mut g.is.shape);
                });
                ui.add_space(4.0);
                ui.horizontal_top(|ui| {
                    anchor_ui(ui, &mut g.is);
                    ui.vertical(|ui| {
                        ui.horizontal(|ui| {
                            ui.label(tr("Turned (°)"));
                            let v = egui::DragValue::new(&mut g.is.turned).speed(0.5);
                            ui.add(v.range(-360.0..=360.0));
                        });
                        ui.horizontal(|ui| {
                            for by in [45.0, 90.0] {
                                if ui.small_button(format!("+{by}°")).clicked() {
                                    g.is.turned = (g.is.turned + by).rem_euclid(360.0);
                                }
                            }
                        });
                        ui.checkbox(&mut g.is.mirrored, tr("Mirrored"));
                    });
                });
                ui.add_space(4.0);
                egui::Grid::new("frame-lines").num_columns(2).show(ui, |ui| {
                    ui.label(tr("Lines"));
                    ui.vertical(|ui| {
                        lines_rows(ui, g, &names);
                        let text = tr("Add what is picked");
                        let tip = tr("The bodies selected with all their lines, or single lines and edges: Shift+click them in edge mode (E)");
                        lines = ui
                            .add_enabled(any, egui::Button::new(text))
                            .on_hover_text(tip)
                            .clicked();
                        if d.from.is_empty() {
                            skeleton = ui.button(tr("Draw lines…")).clicked();
                        }
                    });
                    ui.end_row();
                    ui.label(tr("Of these"));
                    egui::ComboBox::from_id_salt(("frame-which", at))
                        .selected_text(tr(g.which.name()))
                        .show_ui(ui, |ui| {
                            for w in Which::ALL {
                                ui.selectable_value(&mut g.which, w, tr(w.name()));
                            }
                        });
                    ui.end_row();
                    if let Some(own) = &own {
                        ui.label("");
                        let tip = tr("The flat face picked, or the flat sheet selected, as a section of your own");
                        let take = ui.button(tr("Take the picked face as section"));
                        if take.on_hover_text(tip).clicked() {
                            (g.size, g.is.shape) = (tr("Own section").into(), own.clone());
                        }
                        ui.end_row();
                    }
                });
                ui.separator();
                egui::Grid::new("frame-how").num_columns(2).show(ui, |ui| {
                    joint_rows(ui, &mut d.what);
                });
                let knots = d.shown.as_ref().map_or(&[][..], |s| &s.knots);
                let text = tf!("Joints ({})", knots.len());
                ui.checkbox(&mut d.joints, text);
                if d.joints && !knots.is_empty() {
                    d.knot = d.knot.min(knots.len() - 1);
                    let numbers: HashMap<LineId, usize> = (d.shown.as_ref())
                        .map_or(HashMap::new(), |s| {
                            let own = s.numbers.iter().enumerate();
                            own.map(|(i, n)| (n.1, i + 1)).collect()
                        });
                    knot_rows(ui, &mut d.what, knots, &mut d.knot, &numbers);
                }
                if let Err(why) = &d.shown {
                    ui.colored_label(ui.visuals().error_fg_color, tr_said(why));
                }
                ui.horizontal_wrapped(|ui| {
                    let text = tr(if d.edit.is_some() { "Apply" } else { "Make" });
                    apply = (ui.add_enabled(d.shown.is_ok(), egui::Button::new(text))).clicked();
                    cancel = ui.button(tr("Cancel")).clicked();
                });
            });
        if lines {
            let more = self.picked_lines(&mut d);
            let at = d.at.min(d.what.groups.len() - 1);
            let own = &mut d.what.groups[at].lines;
            own.extend(
                more.into_iter()
                    .filter(|a| !own.contains(a))
                    .collect::<Vec<_>>(),
            );
            self.curves.clear();
        }
        if add {
            let mut new = d.what.groups[d.at.min(d.what.groups.len() - 1)].clone();
            new.which = match new.which {
                Which::All => Which::Upright,
                _ => Which::All,
            };
            d.what.groups.push(new);
            d.at = d.what.groups.len() - 1;
        }
        if skeleton {
            self.open_skeleton();
        } else if apply {
            self.when_built(move |app| app.apply_frame(d));
        } else if open && !cancel {
            self.framing = Some(d);
        }
    }

    /// The flat face picked, or the flat sheet selected, as a section.
    fn picked_section(&self) -> Option<Shape> {
        let (id, face) = self.selected_face.or(self.selected.map(|id| (id, 0)))?;
        let part = self.cache.get(id)?.part.as_ref()?;
        if self.selected_face.is_none() && part.faces.len() != 1 {
            return None;
        }
        let of = of_face(
            &part.transformed(&self.loft_space(Some(id)).inverse()),
            face,
        )?;
        Some(Shape::Own(Arc::new(of)))
    }

    /// Makes the frame, worked out in the background, or puts it in the place of the one
    /// changed; the window opens again where that cannot be done.
    pub(super) fn apply_frame(&mut self, d: FrameDialog) {
        let (from, what) = match self.frame_geom(&d) {
            Ok(made) => made,
            Err(e) => {
                self.status = tr_said(&e);
                self.framing = Some(d);
                return;
            }
        };
        let reads: Vec<u64> = from.iter().filter_map(|s| s.body).collect();
        let name = tr("Member frame");
        self.run_task(name.into(), &reads, move || {
            let made = what.made(&from);
            Box::new(move |app: &mut NurbixApp| match made {
                Ok(made) => {
                    let curves: Vec<u64> = (from.iter().filter_map(|s| s.body))
                        .filter(|id| {
                            let part = app.cache.get(*id).and_then(|c| c.part.as_ref());
                            part.is_some_and(|p| p.is_wire())
                        })
                        .collect();
                    let make = Make::Frame(Box::new(what));
                    app.take_made(Geometry::Linked { from, make }, d.edit, &[]);
                    // (the lines have done their work)
                    for b in app.bodies.iter_mut().filter(|b| curves.contains(&b.id)) {
                        b.visible = false;
                    }
                    if let (None, Some(id)) = (d.edit, app.selected) {
                        app.rename(id, format!("{name} {id}"));
                    }
                    app.curves.clear();
                    app.status = tf!(
                        "Frame of {} members, {} different ones",
                        made.members.len(),
                        made.rows.len()
                    );
                }
                Err(e) => {
                    app.status = format!("{name}: {}", tr_said(&e));
                    app.framing = Some(d);
                }
            })
        });
    }

    /// A click near the mark of a joint chooses it.
    pub(super) fn framing_click(&mut self, rect: Rect, at: Pos2) -> bool {
        let (w, h) = (rect.width() as f64, rect.height() as f64);
        let Some(d) = self.framing.as_mut().filter(|d| d.joints) else {
            return false;
        };
        let Ok(shown) = &d.shown else { return false };
        let near = |k: &Knot| {
            let p = self.camera.project(k.at, w, h)?;
            let p = Pos2::new(rect.left() + p[0] as f32, rect.top() + p[1] as f32);
            Some(p.distance(at)).filter(|d| *d < 14.0)
        };
        let all = (shown.knots.iter().enumerate()).filter_map(|(i, k)| Some((i, near(k)?)));
        let hit = all.min_by(|a, b| a.1.total_cmp(&b.1));
        if let Some((i, _)) = hit {
            d.knot = i;
        }
        hit.is_some()
    }

    pub(super) fn draw_framing(&self, ui: &egui::Ui, rect: Rect) {
        if let Some(d) = &self.skeleton {
            if let Ok(lines) = d.what.lines() {
                let world = self.loft_space(d.edit).inverse();
                let lines: Vec<Vec<Vec3>> = (lines.iter())
                    .map(|l| l.iter().map(|p| world.point(*p)).collect())
                    .collect();
                self.draw_over(ui, rect, &lines);
            }
        }
        let Some(d) = &self.framing else { return };
        let Ok(shown) = &d.shown else { return };
        self.draw_over(ui, rect, &shown.lines);
        if !d.joints {
            return;
        }
        let (w, h) = (rect.width() as f64, rect.height() as f64);
        let on = |p: Vec3| {
            let p = self.camera.project(p, w, h)?;
            let (x, y) = (rect.left() + p[0] as f32, rect.top() + p[1] as f32);
            Some(Pos2::new(x, y))
        };
        let painter = ui.painter_at(rect);
        let font = egui::FontId::proportional(12.0);
        let pal = crate::ui::palette(ui.ctx());
        for (k, knot) in shown.knots.iter().enumerate() {
            let Some(p) = on(knot.at) else { continue };
            let chosen = k == d.knot;
            let (fill, ink) = match chosen {
                true => (Color32::from_rgb(255, 170, 40), Color32::BLACK),
                false => (pal.panel, pal.text),
            };
            let r = if chosen { 11.0 } else { 9.0 };
            painter.circle(p, r, fill, Stroke::new(1.0_f32, ink));
            let at = egui::Align2::CENTER_CENTER;
            painter.text(p, at, (k + 1).to_string(), font.clone(), ink);
        }
        // the members that meet at the one chosen, by their numbers
        let chosen = shown.knots.get(d.knot);
        for (i, (p, id)) in shown.numbers.iter().enumerate() {
            let there = chosen.is_some_and(|c| c.ends.iter().any(|e| e.0 == *id));
            if let Some(p) = on(*p).filter(|_| there) {
                let text = format!("#{}", i + 1);
                let own = painter.layout_no_wrap(text, font.clone(), pal.text);
                let at = Rect::from_center_size(p, own.size() + egui::vec2(8.0, 4.0));
                painter.rect_filled(at, 4.0, pal.panel);
                painter.galley(at.min + egui::vec2(4.0, 2.0), own, pal.text);
            }
        }
    }

    /// Works out the members of the frame `id` again where they are no longer remembered.
    pub(super) fn count_members(&mut self, id: u64) {
        let of = self.bodies.iter().find(|b| b.id == id).map(|b| &b.geom);
        let Some(Geometry::Linked {
            from,
            make: Make::Frame(f),
        }) = of
        else {
            return;
        };
        let (from, f) = (from.clone(), f.clone());
        self.run_task(tr("Cut list").into(), &[id], move || {
            let made = f.made(&from).err();
            Box::new(move |app: &mut NurbixApp| {
                app.status = made.map_or(String::new(), |e| tr_said(&e));
            })
        });
    }
}

/// What is drawn of a frame, taken into the world by `world`.
fn shown(f: &Frames, parts: &HashMap<usize, Part>, world: &Xform) -> Result<Shown, String> {
    let r = f.ready_of(parts)?;
    let g = ghost(&r.bars, &r.groups, &r.how).map_err(|e| e.to_string())?;
    let mut counts = vec![0; f.groups.len()];
    let mut numbers: Vec<(Vec3, LineId)> = Vec::new();
    for (b, of) in r.bars.iter().zip(&r.of) {
        counts[b.group] += 1;
        if of.whole[0] {
            numbers.push((world.point(crate::frames::middle(b)), of.line));
        }
    }
    let knots = (g.meetings.iter())
        .filter_map(|m| {
            let own = |(i, k): &(usize, usize)| {
                let of = r.of[*i];
                of.whole[*k].then_some((of.line, *k))
            };
            let mut ends: Vec<(LineId, usize)> = m.ends.iter().filter_map(own).collect();
            ends.dedup();
            (!ends.is_empty()).then(|| Knot {
                at: world.point(m.at),
                ends,
                mitred: m.mitred,
            })
        })
        .collect();
    let line = |l: &Vec<Vec3>| l.iter().map(|p| world.point(*p)).collect();
    Ok(Shown {
        lines: g.lines.iter().map(line).collect(),
        knots,
        counts,
        numbers,
    })
}

/// The values of a skeleton that are counts.
pub(super) const COUNTS: [&str; 4] = ["Bays across", "Bays deep", "Levels", "Panels"];

fn skeleton_kind(ui: &mut egui::Ui, s: &mut Skeleton) {
    let name = |s: &Skeleton| match s {
        Skeleton::Cage(_) => "Frame with bays",
        Skeleton::Truss(_) => "Truss",
        Skeleton::Path { .. } => "Straight lines through points",
    };
    let all = [
        Skeleton::Cage(Cage::default()),
        Skeleton::Truss(Truss::default()),
        Skeleton::Path {
            points: Vec::new(),
            closed: false,
        },
    ];
    egui::ComboBox::from_id_salt("skeleton-kind")
        .selected_text(tr(name(s)))
        .show_ui(ui, |ui| {
            for one in all {
                let same = std::mem::discriminant(&one) == std::mem::discriminant(s);
                let hit = ui.selectable_label(same, tr(name(&one))).clicked();
                if hit && !same {
                    *s = one;
                }
            }
        });
}

/// The choices of a skeleton beside its measures; whether one was changed.
pub(super) fn skeleton_rows(ui: &mut egui::Ui, s: &mut Skeleton) -> bool {
    let before = s.clone();
    match s {
        Skeleton::Cage(c) => {
            for (on, name) in [
                (&mut c.floor, "Rails on the ground"),
                (&mut c.across, "Rails between the bays"),
                (&mut c.braces, "Braces in the sides"),
            ] {
                ui.label(tr(name));
                ui.checkbox(on, "");
                ui.end_row();
            }
        }
        Skeleton::Truss(t) => {
            ui.label(tr("Braces"));
            egui::ComboBox::from_id_salt("truss-kind")
                .selected_text(tr(t.kind.name()))
                .show_ui(ui, |ui| {
                    for k in TrussKind::ALL {
                        ui.selectable_value(&mut t.kind, k, tr(k.name()));
                    }
                });
            ui.end_row();
        }
        Skeleton::Path { .. } => {}
    }
    before != *s
}

/// The rows that choose a section of the catalogue; whether another was chosen.
pub(super) fn section_rows(
    ui: &mut egui::Ui,
    id: (&'static str, usize),
    size: &mut String,
    shape: &mut Shape,
) -> bool {
    let before = size.clone();
    let has = |f: &nurbix_brep::profiles::Family| f.sizes.iter().any(|s| s.name == *size);
    let family = families().iter().find(|f| has(f));
    let mut take: Option<&Size> = None;
    ui.label(tr("Section"));
    crate::ui::list(ui, &format!("section-family-{}-{}", id.0, id.1), 210.0)
        .selected_text(family.map_or(size.as_str(), |f| tr(f.name)))
        .show_ui(ui, |ui| {
            for f in families() {
                let same = family.is_some_and(|g| g.name == f.name);
                let text = format!("{} ({})", tr(f.name), f.standard);
                if ui.selectable_label(same, text).clicked() && !same {
                    // the one of about the same size
                    let [w, h] = shape.size();
                    let off = |s: &&Size| {
                        let [a, b] = s.shape.size();
                        (a - w).abs() + (b - h).abs()
                    };
                    take = (f.sizes.iter()).min_by(|a, b| off(a).total_cmp(&off(b)));
                }
            }
        });
    ui.end_row();
    if let Some(f) = family {
        ui.label(tr("Size"));
        crate::ui::list(ui, &format!("section-size-{}-{}", id.0, id.1), 210.0)
            .selected_text(size.as_str())
            .show_ui(ui, |ui| {
                for s in &f.sizes {
                    let text = format!("{}  ·  {:.2} kg/m", s.name, s.mass);
                    if ui.selectable_label(s.name == *size, text).clicked() {
                        take = Some(s);
                    }
                }
            });
        ui.end_row();
    }
    if let Some(s) = take {
        (*size, *shape) = (s.name.clone(), s.shape.clone());
    }
    *size != before
}

/// The section drawn, with the places of its box that can lie on the line: click one.
fn anchor_ui(ui: &mut egui::Ui, g: &mut Group) {
    let (r, hit) = ui.allocate_exact_size(egui::vec2(104.0, 104.0), egui::Sense::click());
    let pal = crate::ui::palette(ui.ctx());
    let painter = ui.painter_at(r);
    painter.rect_filled(r, 4.0, ui.visuals().extreme_bg_color);
    let [w, h] = g.shape.size();
    let k = 76.0 / w.max(h).max(1e-6) as f32;
    let on = |x: f64, y: f64| r.center() + egui::vec2(x as f32 * k, -y as f32 * k);
    if let Some(p) = g.shape.profile() {
        let line = Stroke::new(1.5_f32, pal.text);
        for l in std::iter::once(&p.outer).chain(&p.holes) {
            let x = |v: f64| if g.mirrored { -v } else { v };
            let pts = l.fine_points();
            let pts = pts.iter().map(|q| on(x(q[0]), q[1])).collect();
            painter.add(egui::Shape::closed_line(pts, line));
        }
    }
    for i in -1..=1 {
        for j in -1..=1 {
            let (a, b) = (f64::from(i), f64::from(j));
            let p = on(0.5 * w * a, 0.5 * h * b);
            let own = g.anchor == [a, b];
            let near = hit.hover_pos().is_some_and(|q| q.distance(p) < 9.0);
            if hit.clicked() && near {
                g.anchor = [a, b];
            }
            let color = if own { pal.accent } else { pal.text_dim };
            painter.circle_filled(p, if own || near { 4.5 } else { 2.5 }, color);
        }
    }
    hit.on_hover_text(tr("Click the place of the section that lies on the line"));
}

/// The lines a group has, each to be taken away.
fn lines_rows(ui: &mut egui::Ui, g: &mut FrameGroup, names: &[String]) {
    let name = |k: usize| names.get(k).map_or("?", String::as_str);
    let mut gone: Option<usize> = None;
    let mut singles: Vec<(usize, usize)> = Vec::new();
    for (i, a) in g.lines.iter().enumerate() {
        match a {
            Along::All(k) => {
                ui.horizontal(|ui| {
                    ui.label(name(*k));
                    if ui.small_button("×").on_hover_text(tr("Remove")).clicked() {
                        gone = Some(i);
                    }
                });
            }
            Along::Edge(k, _) => match singles.iter_mut().find(|s| s.0 == *k) {
                Some(s) => s.1 += 1,
                None => singles.push((*k, 1)),
            },
        }
    }
    if let Some(i) = gone {
        g.lines.remove(i);
    }
    let mut out = None;
    for (k, n) in singles {
        ui.horizontal(|ui| {
            ui.label(tf!("{} lines of {}", n, name(k)));
            if ui.small_button("×").on_hover_text(tr("Remove")).clicked() {
                out = Some(k);
            }
        });
    }
    if let Some(k) = out {
        g.lines
            .retain(|a| !matches!(a, Along::Edge(from, _) if *from == k));
    }
}

/// How members are joined where nothing else is said.
fn joint_rows(ui: &mut egui::Ui, f: &mut Frames) {
    ui.label(tr("Corners"));
    ui.horizontal(|ui| {
        ui.selectable_value(&mut f.corner, Corner::Mitre, tr("mitred"));
        ui.selectable_value(&mut f.corner, Corner::Butt, tr("butted"));
    });
    ui.end_row();
    ui.label(tr("Cut to shape"));
    let tip = tr("A member that ends on one that is not flat there is cut to its shape: a tube notched, a beam coped; else it is cut flat where that one begins");
    ui.checkbox(&mut f.fitted, "").on_hover_text(tip);
    ui.end_row();
    len_row(ui, "Gap at the joints", &mut f.gap, 0.0);
    len_row(ui, "Free ends shorter by", &mut f.back, 0.0);
}

/// The joint chosen and what is wanted there.
fn knot_rows(
    ui: &mut egui::Ui,
    f: &mut Frames,
    knots: &[Knot],
    at: &mut usize,
    numbers: &HashMap<LineId, usize>,
) {
    egui::Grid::new("frame-knot").num_columns(2).show(ui, |ui| {
        ui.label(tr("Joint"));
        egui::ComboBox::from_id_salt("frame-knot-at")
            .selected_text((*at + 1).to_string())
            .show_ui(ui, |ui| {
                for k in 0..knots.len() {
                    ui.selectable_value(at, k, (k + 1).to_string());
                }
            });
        ui.end_row();
        let knot = &knots[*at];
        let own = |j: &Joint| knot.ends.contains(&j.at);
        let was = f.joints.iter().find(|j| own(j)).copied();
        let mut corner = was.map(|j| j.corner);
        let mut first = was.and_then(|j| j.first);
        ui.label(tr("Corner"));
        let ways = [
            (None, "as the others"),
            (Some(Corner::Mitre), "mitred"),
            (Some(Corner::Butt), "butted"),
        ];
        let now = ways.iter().find(|w| w.0 == corner).map_or("", |w| w.1);
        egui::ComboBox::from_id_salt("frame-knot-corner")
            .selected_text(tr(now))
            .show_ui(ui, |ui| {
                for (way, name) in ways {
                    ui.selectable_value(&mut corner, way, tr(name));
                }
            });
        ui.end_row();
        ui.label(tr("Goes first"));
        let name = |l: LineId| format!("#{}", numbers.get(&l).copied().unwrap_or(0));
        egui::ComboBox::from_id_salt("frame-knot-first")
            .selected_text(first.map_or(tr("by itself").to_string(), name))
            .show_ui(ui, |ui| {
                ui.selectable_value(&mut first, None, tr("by itself"));
                for (l, _) in &knot.ends {
                    ui.selectable_value(&mut first, Some(*l), name(*l));
                }
            });
        ui.end_row();
        if knot.mitred && corner.is_none() {
            ui.label("");
            ui.weak(tr("Two are mitred here, the others cut to them."));
            ui.end_row();
        }
        let now = (corner, first);
        if now != (was.map(|j| j.corner), was.and_then(|j| j.first)) {
            f.joints.retain(|j| !own(j));
            if corner.is_some() || first.is_some() {
                f.joints.push(Joint {
                    at: knot.ends[0],
                    corner: corner.unwrap_or(f.corner),
                    first,
                });
            }
        }
    });
}

/// The cut list of a frame, with what it weighs in all; `density` in g/mm³, none: as steel.
pub(super) fn cut_list_ui(ui: &mut egui::Ui, rows: &[CutRow], density: Option<f64>) -> String {
    let of = density.unwrap_or(STEEL);
    let mut said = String::new();
    // (a wide list scrolls, it does not push the panel into the view)
    egui::ScrollArea::horizontal().show(ui, |ui| {
        egui::Grid::new("cut-list-rows")
            .num_columns(5)
            .min_col_width(0.0)
            .spacing([12.0, 6.0])
            .striped(true)
            .show(ui, |ui| {
                for name in ["Count", "Section", "Length", "Cuts", "Mass"] {
                    ui.label(egui::RichText::new(tr(name)).small().weak());
                }
                ui.end_row();
                for r in rows {
                    ui.label(r.members.len().to_string());
                    ui.label(&r.size);
                    ui.label(crate::units::length((r.length * 100.0).round() / 100.0));
                    ui.label(r.cuts());
                    ui.label(crate::units::mass(r.mass(of).round()));
                    ui.end_row();
                }
            });
    });
    let all: f64 = rows
        .iter()
        .map(|r| r.members.len() as f64 * r.mass(of))
        .sum();
    let pieces: usize = rows.iter().map(|r| r.members.len()).sum();
    let mass = crate::units::mass(all.round());
    ui.label(match density {
        Some(_) => tf!("{} pieces, {} before they are cut", pieces, mass),
        None => tf!("{} pieces, {} in steel before they are cut", pieces, mass),
    });
    ui.horizontal_wrapped(|ui| {
        if ui.button(tr("Copy")).clicked() {
            ui.ctx().copy_text(cut_csv(rows, of));
            said = tr("The cut list is copied").into();
        }
        if ui.button(tr("Export CSV…")).clicked() {
            let ask = rfd::FileDialog::new()
                .add_filter("CSV", &["csv"])
                .set_file_name("cut-list.csv");
            if let Some(path) = ask.save_file() {
                said = match std::fs::write(&path, cut_csv(rows, of)) {
                    Ok(()) => tf!("Wrote {}", path.display()),
                    Err(e) => tf!("Could not write {}: {}", path.display(), e),
                };
            }
        }
    });
    said
}
