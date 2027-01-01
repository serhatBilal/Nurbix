//! Create ▸ Frames: gusset plates in the corners of members, caps and feet on their ends, and
//! the weld beads between solids (see `crate::fittings`). Corners, ends and joints are clicked
//! in the view; what will be made is drawn while the window is open.

use super::bends::{len_row, lines_of};
use super::framing::Held;
use super::NurbixApp;
use crate::derived::{Make, Source};
use crate::fittings::{sorted, Between, Fit, Welded};
use crate::i18n::{tf, tr, tr_said};
use crate::model::{refresh_cache, FaceRef, Geometry};
use eframe::egui::{self, Color32, Pos2, Rect, Stroke};
use nurbix_brep::beads::{Beads, Kind};
use nurbix_brep::plates::{
    corner_of, corners, end_plate, ends_like, gusset, EndPlate, EndShape, Gusset, Holes, Side,
};
use nurbix_brep::{Part, Xform};
use nurbix_nurbs::Vec3;
use std::sync::mpsc::{channel, Receiver, TryRecvError};
use std::sync::Arc;

/// What is drawn of what is not made yet.
#[derive(Default)]
struct Drawn {
    lines: Vec<Vec<Vec3>>,
    marks: Vec<(Vec3, &'static str)>,
    weld: Option<Arc<Welded>>,
}

/// The bodies held, each at what revision.
type Seen = Vec<(Held, u64)>;

pub(super) struct FittingDialog {
    from: Vec<Held>,
    pub(super) what: Fit,
    edit: Option<u64>,
    /// Its sizes are still those it was opened with: they go by what is clicked first.
    fresh: bool,
    parts: Vec<Option<Part>>,
    seen: Seen,
    tried: Option<Fit>,
    shown: Result<Drawn, String>,
    /// The seams being looked for, and for which bead.
    busy: Option<(Beads, Receiver<Result<Welded, String>>)>,
}

/// A round number near `v`: of whole millimetres, of fives above 20.
fn even(v: f64) -> f64 {
    let step = if v > 20.0 { 5.0 } else { 1.0 };
    (v / step).round().max(1.0) * step
}

impl NurbixApp {
    fn fitting(&mut self, what: Fit, from: Vec<Held>, edit: Option<u64>) {
        refresh_cache(&self.bodies, &mut self.cache);
        self.fitting = Some(FittingDialog {
            from,
            what,
            edit,
            fresh: edit.is_none(),
            parts: Vec::new(),
            seen: Vec::new(),
            tried: None,
            shown: Ok(Drawn::default()),
            busy: None,
        });
    }

    pub(super) fn open_gussets(&mut self) {
        let what = Fit::Gussets {
            corners: Vec::new(),
            how: Gusset::default(),
        };
        self.fitting(what, Vec::new(), None);
        self.fit_picked();
    }

    pub(super) fn open_end_plates(&mut self) {
        let what = Fit::Ends {
            ends: Vec::new(),
            how: EndPlate {
                thickness: 5.0,
                shape: EndShape::Follow { over: 0.0 },
            },
        };
        self.fitting(what, Vec::new(), None);
        self.fit_picked();
    }

    /// Begins with the face picked.
    fn fit_picked(&mut self) {
        if let (Some((id, face)), Some(at)) = (self.selected_face, self.face_hit) {
            self.fit_at(id, face, at);
        }
    }

    /// Welds the bodies picked, else all solids shown.
    pub(super) fn open_weld(&mut self) {
        refresh_cache(&self.bodies, &mut self.cache);
        let solid = |id: &u64| {
            let part = self.cache.get(*id).and_then(|c| c.part.as_ref());
            // (beads made before are not welded once more)
            let bead = self.bodies.iter().find(|b| b.id == *id).is_some_and(|b| {
                matches!(&b.geom, Geometry::Linked { make: Make::Fit(f), .. }
                    if matches!(**f, Fit::Weld { .. }))
            });
            !bead && part.is_some_and(|p| !p.faces.is_empty() && !p.is_sheet())
        };
        let mut ids: Vec<u64> = self.picked_bodies().into_iter().filter(solid).collect();
        if ids.is_empty() {
            let shown = self.bodies.iter().filter(|b| b.visible).map(|b| b.id);
            ids = shown.filter(solid).collect();
        }
        let held = |id: u64| Held {
            body: Some(id),
            kept: None,
        };
        let what = Fit::Weld {
            skip: Vec::new(),
            how: Beads::default(),
        };
        self.fitting(what, ids.into_iter().map(held).collect(), None);
    }

    /// Opens it again on the body `id`.
    pub(super) fn open_fitting_of(&mut self, id: u64) {
        let of = self.bodies.iter().find(|b| b.id == id).map(|b| &b.geom);
        if let Some(Geometry::Linked {
            from,
            make: Make::Fit(f),
        }) = of
        {
            let held = from.iter().map(|s| Held::of(s, &self.bodies)).collect();
            self.fitting((**f).clone(), held, Some(id));
        }
    }

    /// The parts of the bodies held, in the coordinates of what is made, where one changed.
    fn fit_parts(&self, d: &mut FittingDialog) -> bool {
        let rev = |h: &Held| {
            let b = self.bodies.iter().find(|b| Some(b.id) == h.body);
            (h.clone(), b.map_or(0, |b| b.rev))
        };
        let seen: Seen = d.from.iter().map(rev).collect();
        if seen == d.seen {
            return false;
        }
        let to = self.loft_space(d.edit);
        d.parts = (d.from.iter())
            .map(|h| match (h.body, &h.kept) {
                (Some(id), _) => self.world_part(id).map(|p| p.transformed(&to)),
                (None, Some(s)) => s.part().ok(),
                _ => None,
            })
            .collect();
        d.seen = seen;
        true
    }

    /// Works out what is drawn, where something changed.
    fn try_fitting(&self, d: &mut FittingDialog, ctx: &egui::Context) {
        let moved = self.fit_parts(d);
        let world = self.loft_space(d.edit).inverse();
        let Fit::Weld { how, .. } = &d.what else {
            if moved || d.tried.as_ref() != Some(&d.what) {
                d.shown = plates_of(&d.what, &d.parts, &world);
                d.tried = Some(d.what.clone());
            }
            return;
        };
        let how = *how;
        if let Some((of, rx)) = &d.busy {
            match rx.try_recv() {
                Err(TryRecvError::Empty) => {
                    ctx.request_repaint_after(std::time::Duration::from_millis(60));
                    return;
                }
                Ok(found) if *of == how && !moved => {
                    d.shown = found.map(|w| Drawn {
                        weld: Some(Arc::new(w)),
                        ..Drawn::default()
                    });
                }
                _ => {}
            }
            d.busy = None;
        }
        // (every joint is looked for: which of them are left out costs nothing then)
        let all = Fit::Weld {
            skip: Vec::new(),
            how,
        };
        if !moved && d.tried.as_ref() == Some(&all) {
            return;
        }
        let parts: Vec<Part> = d.parts.iter().flatten().cloned().collect();
        d.tried = Some(all.clone());
        if parts.len() < d.parts.len() {
            d.shown = Err("the body the plates stand on is missing".into());
            return;
        }
        let (tx, rx) = channel();
        let work = move || drop(tx.send(all.weld(&parts)));
        match self.work.inline {
            true => work(),
            false => drop(std::thread::spawn(work)),
        }
        d.busy = Some((how, rx));
        ctx.request_repaint();
    }

    pub(super) fn fitting_ui(&mut self, ctx: &egui::Context) {
        let Some(mut d) = self.fitting.take() else {
            return;
        };
        self.try_fitting(&mut d, ctx);
        let (mut open, mut apply, mut cancel) = (true, false, false);
        let (mut like, mut add) = (false, false);
        let names: Vec<String> = (d.from.iter())
            .filter_map(|h| self.bodies.iter().find(|b| Some(b.id) == h.body))
            .map(|b| b.name.clone())
            .collect();
        let any = self.picked_bodies().iter().any(|id| Some(*id) != d.edit);
        crate::ui::task_window(tr(d.what.label()))
            .open(&mut open)
            .show(ctx, |ui| {
                let weld = d.shown.as_ref().ok().and_then(|s| s.weld.clone());
                let many = match &mut d.what {
                    Fit::Gussets { corners, .. } => {
                        ui.weak(tr("Click a side right next to a corner to put a plate there; click it again to take it away."));
                        let n = corners.len();
                        ui.horizontal_wrapped(|ui| {
                            ui.label(tf!("{} corners", n));
                            let of = ui.add_enabled(n > 0, egui::Button::new(tr("All like it")));
                            like = of.on_hover_text(tr("Every corner that is as wide and opens the same way as the last one")).clicked();
                            if ui.add_enabled(n > 0, egui::Button::new(tr("Clear"))).clicked() {
                                corners.clear();
                            }
                        });
                        n
                    }
                    Fit::Ends { ends, .. } => {
                        ui.weak(tr("Click the flat end of a member to put a plate on it; click it again to take it away."));
                        let n = ends.len();
                        ui.horizontal_wrapped(|ui| {
                            ui.label(tf!("{} ends", n));
                            let of = ui.add_enabled(n > 0, egui::Button::new(tr("All like it")));
                            like = of.on_hover_text(tr("Every end as large as the last one that looks the same way")).clicked();
                            if ui.add_enabled(n > 0, egui::Button::new(tr("Clear"))).clicked() {
                                ends.clear();
                            }
                        });
                        n
                    }
                    Fit::Weld { skip, .. } => {
                        ui.weak(names.join(", "));
                        let tip = tr("The bodies selected are welded to these and to each other");
                        let more = egui::Button::new(tr("Add what is picked"));
                        add = ui.add_enabled(any, more).on_hover_text(tip).clicked();
                        ui.weak(tr("Click a seam to leave its joint out or to take it back."));
                        let pairs = weld.as_ref().map_or(Vec::new(), |w| w.pairs());
                        let n = pairs.iter().filter(|p| !skip.contains(p)).count();
                        ui.horizontal_wrapped(|ui| {
                            ui.label(tf!("{} of {} joints", n, pairs.len()));
                            if ui.button(tr("All")).clicked() {
                                skip.clear();
                            }
                            if ui.button(tr("None")).clicked() {
                                *skip = pairs.clone();
                            }
                        });
                        n
                    }
                };
                egui::Grid::new("fitting").num_columns(2).show(ui, |ui| {
                    if fit_rows(ui, &mut d.what) {
                        d.fresh = false;
                    }
                });
                if let (Some(w), Fit::Weld { skip, .. }) = (&weld, &d.what) {
                    let own = |k: Kind| -> f64 {
                        let of = (w.seams.iter()).filter(|s| s.kind == k && !skip.contains(&sorted(s.of)));
                        of.map(|s| s.length).sum()
                    };
                    weld_told(ui, [Kind::Fillet, Kind::Butt, Kind::Narrow].map(own));
                }
                if d.busy.is_some() {
                    ui.horizontal(|ui| {
                        ui.spinner();
                        ui.label(tr("Looking for the seams…"));
                    });
                }
                if let Err(why) = &d.shown {
                    ui.colored_label(ui.visuals().error_fg_color, tr_said(why));
                }
                ui.horizontal_wrapped(|ui| {
                    let text = tr(if d.edit.is_some() { "Apply" } else { "Make" });
                    let fine = d.shown.is_ok() && many > 0 && d.busy.is_none();
                    apply = ui.add_enabled(fine, egui::Button::new(text)).clicked();
                    cancel = ui.button(tr("Cancel")).clicked();
                });
            });
        if like {
            self.fit_alike(&mut d);
        }
        if add {
            for id in self.picked_bodies() {
                if Some(id) != d.edit && self.world_part(id).is_some() {
                    Held::hold(&mut d.from, id);
                }
            }
        }
        if apply {
            self.when_built(move |app| app.apply_fitting(d));
        } else if open && !cancel {
            self.fitting = Some(d);
        }
    }

    /// Puts a plate to every corner or end like the last one.
    pub(super) fn fit_alike(&mut self, d: &mut FittingDialog) {
        self.fit_parts(d);
        let parts = &d.parts;
        match &mut d.what {
            Fit::Gussets { corners: all, how } => {
                let Some(last) = all.last().cloned() else {
                    return;
                };
                let [(k, a), (l, b)] = &last.sides;
                let (Some(Some(p)), true) = (parts.get(*k), k == l) else {
                    self.status =
                        tr("The two sides are of different bodies: click the others").into();
                    return;
                };
                let (Some(i), Some(j)) = (a.resolve(p), b.resolve(p)) else {
                    return;
                };
                let Ok(own) = corner_of((p, i), (p, j), last.flip, how.turned) else {
                    return;
                };
                for c in corners(p, None, 0.0) {
                    let new = ordered(p, *k, c.faces, c.flip);
                    let Some(new) = new.filter(|n| c.is.like(&own) && !all.contains(n)) else {
                        continue;
                    };
                    let [f, g] = c.faces;
                    if gusset((p, f), (p, g), c.flip, how).is_ok() {
                        all.push(new);
                    }
                }
                self.status = tf!("{} corners", all.len());
            }
            Fit::Ends { ends, how } => {
                let Some((k, face)) = ends.last().cloned() else {
                    return;
                };
                let Some(Some(p)) = parts.get(k) else { return };
                let Some(f) = face.resolve(p) else { return };
                for g in ends_like(p, f) {
                    let new = FaceRef::of(p, g).map(|r| (k, r));
                    if let Some(new) = new.filter(|n| !ends.contains(n)) {
                        if end_plate(p, g, how).is_ok() {
                            ends.push(new);
                        }
                    }
                }
                self.status = tf!("{} ends", ends.len());
            }
            Fit::Weld { .. } => {}
        }
    }

    /// A click in the view while the window is open.
    pub(super) fn fitting_click(&mut self, rect: Rect, p: Pos2) -> bool {
        let Some(d) = &self.fitting else { return false };
        if let Fit::Weld { .. } = d.what {
            return self.seam_click(rect, p);
        }
        let (o, dir) = self.view_ray(rect, p);
        let hit = crate::model::pick_face(&self.shown_bodies(), &self.cache, o, dir);
        if let Some((id, face, at)) = hit {
            self.fit_at(id, face, at);
        }
        hit.is_some()
    }

    /// A plate put to the corner or the end beside `at` on a face, or taken away.
    pub(super) fn fit_at(&mut self, id: u64, face: usize, at: Vec3) {
        let Some(mut d) = self.fitting.take() else {
            return;
        };
        let to = self.loft_space(d.edit);
        let p = to.point(at);
        if Some(id) == d.edit {
            self.status = tr("Click the members, not the plates").into();
            self.fitting = Some(d);
            return;
        }
        let had = d.from.len();
        let k = Held::hold(&mut d.from, id);
        self.fit_parts(&mut d);
        let Some(part) = d.parts.get(k).cloned().flatten() else {
            self.status = tr("This body has no B-Rep faces").into();
            d.from.truncate(had);
            self.fitting = Some(d);
            return;
        };
        match &mut d.what {
            Fit::Gussets { corners: all, how } => {
                let found = corners(&part, Some(face), 0.0);
                let far = |c: &nurbix_brep::plates::Found| (c.is.nearest(p) - p).length();
                let best = found
                    .into_iter()
                    .min_by(|a, b| far(a).total_cmp(&far(b)))
                    .and_then(|c| Some((ordered(&part, k, c.faces, c.flip)?, c.is)));
                match best {
                    Some((new, is)) => {
                        if let Some(i) = all.iter().position(|c| *c == new) {
                            all.remove(i);
                        } else {
                            if d.fresh && all.is_empty() {
                                // as large as suits the members
                                let wide = is.width().max(8.0);
                                let t = even(0.1 * wide).max(2.0);
                                *how = Gusset {
                                    legs: [even(1.5 * wide); 2],
                                    nose: even(0.25 * wide),
                                    thickness: t,
                                    notch: even(1.5 * t),
                                    ..Gusset::default()
                                };
                            }
                            all.push(new);
                        }
                    }
                    None => {
                        self.status = tr("No other side meets this one in a corner").into();
                    }
                }
            }
            Fit::Ends { ends, how } => {
                let Some(new) = FaceRef::of(&part, face).map(|r| (k, r)) else {
                    self.fitting = Some(d);
                    return;
                };
                if let Some(i) = ends.iter().position(|e| *e == new) {
                    ends.remove(i);
                } else {
                    let flat = EndPlate {
                        thickness: 1.0,
                        shape: EndShape::Follow { over: 0.0 },
                    };
                    match end_plate(&part, face, &flat) {
                        Ok(plate) => {
                            if d.fresh && ends.is_empty() {
                                *how = first_end(&plate, &part.faces[face]);
                            }
                            ends.push(new);
                        }
                        Err(e) => self.status = tr_said(&e.to_string()),
                    }
                }
            }
            Fit::Weld { .. } => {}
        }
        self.fitting = Some(d);
    }

    /// A click near a seam leaves its joint out of the weld, or takes it back.
    fn seam_click(&mut self, rect: Rect, at: Pos2) -> bool {
        let (w, h) = (rect.width() as f64, rect.height() as f64);
        let world = self.loft_space(self.fitting.as_ref().and_then(|d| d.edit));
        let world = world.inverse();
        let Some(d) = &mut self.fitting else {
            return false;
        };
        let (Ok(Drawn { weld: Some(w_), .. }), Fit::Weld { skip, .. }) = (&d.shown, &mut d.what)
        else {
            return false;
        };
        let on = |p: &Vec3| {
            let p = self.camera.project(world.point(*p), w, h)?;
            Some(Pos2::new(
                rect.left() + p[0] as f32,
                rect.top() + p[1] as f32,
            ))
        };
        let far = |line: &[Vec3]| {
            let points: Vec<Pos2> = line.iter().filter_map(on).collect();
            (points.windows(2))
                .map(|s| {
                    let d = s[1] - s[0];
                    let t = ((at - s[0]).dot(d) / d.length_sq().max(1e-9)).clamp(0.0, 1.0);
                    (s[0] + d * t).distance(at)
                })
                .fold(f32::MAX, f32::min)
        };
        let best = (w_.seams.iter())
            .map(|s| (far(&s.line), sorted(s.of)))
            .filter(|s| s.0 < 10.0)
            .min_by(|a, b| a.0.total_cmp(&b.0));
        let Some((_, pair)) = best else { return false };
        match skip.iter().position(|s| *s == pair) {
            Some(i) => drop(skip.remove(i)),
            None => skip.push(pair),
        }
        true
    }

    /// What the window asks for, as the geometry of a body.
    fn fitting_geom(&self, d: &FittingDialog) -> Result<(Vec<Source>, Fit), String> {
        let to = self.loft_space(d.edit);
        let mut from: Vec<Source> = Vec::new();
        let mut what = d.what.clone();
        let mut now: Vec<Option<usize>> = vec![None; d.from.len()];
        let all: Vec<usize> = match &mut what {
            Fit::Weld { .. } => (0..d.from.len()).collect(),
            f => f.faces_mut().into_iter().map(|on| on.0).collect(),
        };
        for k in all {
            if now[k].is_none() {
                let h = &d.from[k];
                let at = self.loft_source(&mut from, h.body, &h.kept, d.edit, to)?;
                now[k] = Some(at.ok_or("the body the plates stand on is missing")?);
            }
        }
        let at = |k: usize| now.get(k).copied().flatten().unwrap_or(0);
        match &mut what {
            Fit::Weld { skip, .. } => {
                for pair in skip.iter_mut() {
                    *pair = sorted(pair.map(|(k, i)| (at(k), i)));
                }
            }
            f => f.faces_mut().into_iter().for_each(|on| on.0 = at(on.0)),
        }
        Ok((from, what))
    }

    /// Makes the plates or the beads, or puts them in the place of those changed; the window
    /// opens again where that cannot be done.
    pub(super) fn apply_fitting(&mut self, d: FittingDialog) {
        let (from, what) = match self.fitting_geom(&d) {
            Ok(made) => made,
            Err(e) => {
                self.status = tr_said(&e);
                self.fitting = Some(d);
                return;
            }
        };
        let reads: Vec<u64> = from.iter().filter_map(|s| s.body).collect();
        let name = tr(what.label());
        self.run_task(name.into(), &reads, move || {
            let made = what.part(&from);
            Box::new(move |app: &mut NurbixApp| match made {
                Ok(_) => {
                    let said = match &what {
                        Fit::Weld { .. } => {
                            let w = what.known(&from).and_then(Result::ok).unwrap_or_default();
                            let (long, joints) = w.of(Kind::Fillet);
                            let long = crate::units::length((long * 10.0).round() / 10.0);
                            tf!("{} joints welded, {} of beads", joints, long)
                        }
                        Fit::Gussets { corners, .. } => tf!("{} gusset plates", corners.len()),
                        Fit::Ends { ends, .. } => tf!("{} end plates", ends.len()),
                    };
                    let make = Make::Fit(Box::new(what));
                    app.take_made(Geometry::Linked { from, make }, d.edit, &[]);
                    if let (None, Some(id)) = (d.edit, app.selected) {
                        app.rename(id, format!("{name} {id}"));
                    }
                    app.selected_face = None;
                    app.status = said;
                }
                Err(e) => {
                    app.status = format!("{name}: {}", tr_said(&e));
                    app.fitting = Some(d);
                }
            })
        });
    }

    /// Finds the seams of the weld `id` again where they are no longer remembered.
    pub(super) fn count_welds(&mut self, id: u64) {
        let of = self.bodies.iter().find(|b| b.id == id).map(|b| &b.geom);
        let Some(Geometry::Linked {
            from,
            make: Make::Fit(f),
        }) = of
        else {
            return;
        };
        let (from, f) = (from.clone(), f.clone());
        self.run_task(tr("Weld beads").into(), &[id], move || {
            let made = f.welded(&from).err();
            Box::new(move |app: &mut NurbixApp| {
                app.status = made.map_or(String::new(), |e| tr_said(&e));
            })
        });
    }

    pub(super) fn draw_fitting(&self, ui: &egui::Ui, rect: Rect) {
        let Some(d) = &self.fitting else { return };
        let Ok(shown) = &d.shown else { return };
        self.draw_over(ui, rect, &shown.lines);
        let (w, h) = (rect.width() as f64, rect.height() as f64);
        let on = |p: Vec3| {
            let p = self.camera.project(p, w, h)?;
            Some(Pos2::new(
                rect.left() + p[0] as f32,
                rect.top() + p[1] as f32,
            ))
        };
        let painter = ui.painter_at(rect);
        let pal = crate::ui::palette(ui.ctx());
        for (p, text) in &shown.marks {
            if let Some(p) = on(*p) {
                painter.circle(p, 8.0, pal.panel, Stroke::new(1.0_f32, pal.text));
                let font = egui::FontId::proportional(11.0);
                painter.text(p, egui::Align2::CENTER_CENTER, text, font, pal.text);
            }
        }
        let (Some(weld), Fit::Weld { skip, .. }) = (&shown.weld, &d.what) else {
            return;
        };
        let world = self.loft_space(d.edit).inverse();
        for s in &weld.seams {
            let stroke = match (skip.contains(&sorted(s.of)), s.kind) {
                (true, _) => Stroke::new(1.5_f32, pal.text_faint),
                (_, Kind::Fillet) => Stroke::new(3.0_f32, Color32::from_rgb(255, 170, 40)),
                (_, Kind::Butt) => Stroke::new(3.0_f32, pal.accent),
                (_, Kind::Narrow) => Stroke::new(3.0_f32, pal.danger),
            };
            for two in s.line.windows(2) {
                if let (Some(a), Some(b)) = (on(world.point(two[0])), on(world.point(two[1]))) {
                    painter.line_segment([a, b], stroke);
                }
            }
        }
    }
}

/// The corner of two faces of part `k`, the steeper side first.
fn ordered(part: &Part, k: usize, faces: [usize; 2], flip: bool) -> Option<Between> {
    let [a, b] = faces;
    let is = corner_of((part, a), (part, b), flip, 0.0).ok()?;
    let steep = |i: usize| (is.ways[i].z.abs() * 1e6).round() as i64;
    // (`flip` is told of the two whichever comes first)
    let [a, b] = match (steep(1), a) > (steep(0), b) {
        true => [b, a],
        false => [a, b],
    };
    let of = |f: usize| FaceRef::of(part, f).map(|r| (k, r));
    Some(Between {
        sides: [of(a)?, of(b)?],
        flip,
    })
}

/// The plate an end gets first: a foot with holes where it looks down, else a cap.
fn first_end(flat: &Part, end: &nurbix_brep::Face) -> EndPlate {
    let (lo, hi) = flat.bounds().unwrap_or_default();
    let size = hi - lo;
    let wide = size.x.max(size.y).max(size.z);
    let t = even(0.12 * wide).max(3.0);
    // (`flat` is 1 thick and stands on the outside of the end)
    let at = end.loops[0].coedges[0].edge.start.z;
    let shape = match size.z < 1.5 && lo.z < at - 0.5 {
        true => {
            let d = even(0.2 * wide).max(4.0);
            EndShape::Plate {
                size: [even(wide + 6.0 * d), even(size.x.min(size.y) + 6.0 * d)],
                radius: 0.0,
                turned: 0.0,
                holes: Holes {
                    d,
                    count: [2, 2],
                    edge: even(1.5 * d),
                },
            }
        }
        false => EndShape::Follow { over: 0.0 },
    };
    EndPlate {
        thickness: t,
        shape,
    }
}

/// What is drawn of plates, taken into the world by `world`.
fn plates_of(what: &Fit, parts: &[Option<Part>], world: &Xform) -> Result<Drawn, String> {
    let all = what.plates(parts)?;
    let mut out = Drawn {
        lines: all.iter().flat_map(|p| lines_of(p, world)).collect(),
        ..Drawn::default()
    };
    if let Fit::Gussets { corners, how } = what {
        // which side is the first
        if let Some(c) = corners.last() {
            let side = |i: usize| {
                let (k, f) = &c.sides[i];
                let p = parts.get(*k)?.as_ref()?;
                Some((p, f.resolve(p)?))
            };
            if let (Some(a), Some(b)) = (side(0), side(1)) {
                if let Ok(is) = corner_of(a, b, c.flip, how.turned) {
                    let m = is.at + is.along * (0.5 * (is.from + is.to));
                    for (i, text) in ["1", "2"].into_iter().enumerate() {
                        out.marks
                            .push((world.point(m + is.ways[i] * how.legs[i]), text));
                    }
                }
            }
        }
    }
    Ok(out)
}

const SIDES: [(Side, &str); 3] = [
    (Side::Middle, "in the middle"),
    (Side::First, "flush with one side"),
    (Side::Last, "flush with the other"),
];

/// The rows of its measures; whether one was changed.
pub(super) fn fit_rows(ui: &mut egui::Ui, f: &mut Fit) -> bool {
    let before = match f {
        // (the corners do not change here)
        Fit::Gussets { how, .. } => (Some(*how), None, None),
        Fit::Ends { how, .. } => (None, Some(*how), None),
        Fit::Weld { how, .. } => (None, None, Some(*how)),
    };
    match f {
        Fit::Gussets { how, .. } => {
            len_row(ui, "Thickness", &mut how.thickness, 1e-3);
            len_row(ui, "Along side 1", &mut how.legs[0], 1e-3);
            len_row(ui, "Along side 2", &mut how.legs[1], 1e-3);
            len_row(ui, "Height at its ends", &mut how.nose, 0.0);
            len_row(ui, "Cut off at the corner", &mut how.notch, 0.0);
            ui.label(tr("Stands"));
            let now = SIDES.iter().find(|s| s.0 == how.side).map_or("", |s| s.1);
            crate::ui::list(ui, "gusset-side", 170.0)
                .selected_text(tr(now))
                .show_ui(ui, |ui| {
                    for (s, name) in SIDES {
                        ui.selectable_value(&mut how.side, s, tr(name));
                    }
                });
            ui.end_row();
            len_row(ui, "Moved by", &mut how.shift, -1e5);
            ui.label(tr("Round the tube (°)"));
            let v = egui::DragValue::new(&mut how.turned).speed(0.5);
            ui.add(v.range(-360.0..=360.0)).on_hover_text(tr(
                "Of a plate between a round member and a flat side square to it",
            ));
            ui.end_row();
        }
        Fit::Ends { how, .. } => {
            len_row(ui, "Thickness", &mut how.thickness, 1e-3);
            ui.label(tr("Kind"));
            end_kind(ui, &mut how.shape);
            ui.end_row();
            match &mut how.shape {
                EndShape::Follow { over } => len_row(ui, "Larger by", over, -1e5),
                EndShape::Plate {
                    size: [w, h],
                    radius,
                    turned,
                    holes,
                } => {
                    len_row(ui, "Plate width", w, 1e-3);
                    len_row(ui, "Plate depth", h, 1e-3);
                    len_row(ui, "Corner radius", radius, 0.0);
                    ui.label(tr("Turned (°)"));
                    let v = egui::DragValue::new(turned).speed(0.5);
                    ui.add(v.range(-360.0..=360.0));
                    ui.end_row();
                    len_row(ui, "Hole diameter", &mut holes.d, 0.0);
                    ui.label(tr("Holes across, deep"));
                    ui.horizontal(|ui| {
                        for n in &mut holes.count {
                            ui.add(egui::DragValue::new(n).speed(0.05).range(0..=20));
                        }
                    });
                    ui.end_row();
                    len_row(ui, "Holes from the edge", &mut holes.edge, 0.0);
                }
                EndShape::Plug { room, sunk } => {
                    len_row(ui, "Smaller by", room, 0.0);
                    len_row(ui, "Sunk by", sunk, 0.0);
                }
            }
        }
        Fit::Weld { how, .. } => {
            len_row(ui, "Bead size", &mut how.leg, 1e-2);
            len_row(ui, "Bridges up to", &mut how.reach, 0.0);
            ui.label(tr("In stretches"));
            let mut on = how.run.is_some();
            if ui.checkbox(&mut on, "").changed() {
                how.run = on.then_some([10.0 * how.leg, 25.0 * how.leg]);
            }
            ui.end_row();
            if let Some([long, pitch]) = &mut how.run {
                len_row(ui, "Bead length", long, 1e-2);
                len_row(ui, "One every", pitch, 1e-2);
            }
        }
    }
    before
        != match f {
            Fit::Gussets { how, .. } => (Some(*how), None, None),
            Fit::Ends { how, .. } => (None, Some(*how), None),
            Fit::Weld { how, .. } => (None, None, Some(*how)),
        }
}

fn end_kind(ui: &mut egui::Ui, shape: &mut EndShape) {
    let name = |s: &EndShape| match s {
        EndShape::Follow { .. } => "cap over the end",
        EndShape::Plate { .. } => "plate with holes",
        EndShape::Plug { .. } => "plug in the tube",
    };
    let all = [
        EndShape::Follow { over: 0.0 },
        EndShape::Plate {
            size: [120.0, 120.0],
            radius: 0.0,
            turned: 0.0,
            holes: Holes {
                d: 11.0,
                count: [2, 2],
                edge: 18.0,
            },
        },
        EndShape::Plug {
            room: 0.2,
            sunk: 0.0,
        },
    ];
    let now = name(shape);
    crate::ui::list(ui, "end-kind", 170.0)
        .selected_text(tr(now))
        .show_ui(ui, |ui| {
            for s in all {
                let of = name(&s);
                if ui.selectable_label(of == now, tr(of)).clicked() && of != now {
                    *shape = s;
                }
            }
        });
}

/// How long the seams of a weld are: in corners, flush, and where no bead fits.
fn weld_told(ui: &mut egui::Ui, [fillet, butt, narrow]: [f64; 3]) {
    let long = |v: f64| crate::units::length((v * 10.0).round() / 10.0);
    egui::Grid::new("weld-told").num_columns(2).show(ui, |ui| {
        ui.label(tr("Beads in corners"));
        ui.label(long(fillet));
        ui.end_row();
        if butt > 0.05 {
            ui.label(tr("Flush seams")).on_hover_text(tr(
                "Between sides that lie in one plane: welded and ground, no bead stands out",
            ));
            ui.label(long(butt));
            ui.end_row();
        }
        if narrow > 0.05 {
            ui.label(tr("No room for a bead"));
            ui.label(long(narrow));
            ui.end_row();
        }
    });
}

/// What a weld comes to, in Properties; `density` in g/mm³, none: as steel.
pub(super) fn welded_ui(ui: &mut egui::Ui, w: &Welded, density: Option<f64>) {
    weld_told(
        ui,
        [Kind::Fillet, Kind::Butt, Kind::Narrow].map(|k| w.of(k).0),
    );
    let mass = crate::units::mass(w.volume * density.unwrap_or(crate::frames::STEEL));
    let (_, joints) = w.of(Kind::Fillet);
    ui.label(match density {
        Some(_) => tf!("{} joints, {} of beads", joints, mass),
        None => tf!("{} joints, {} of beads in steel", joints, mass),
    });
}
