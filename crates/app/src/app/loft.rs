//! Create ▸ Loft through sections…: a solid through flat faces one after another (sketches
//! left flat, faces of bodies), as a body that follows them.

use super::NurbixApp;
use crate::derived::{Make, Source};
use crate::i18n::{tf, tr};
use crate::model::{is_open, refresh_cache, FaceRef, Geometry};
use eframe::egui;
use nurbix_brep::sections::LoftHow;
use nurbix_brep::{Part, Surface, Xform};

/// A section: a flat face of a body, that body's source where it is in the loft already.
#[derive(Clone)]
struct Pick {
    /// The body the face is of; none once it is gone (the loft holds what it last was).
    body: Option<u64>,
    /// Where the body is gone: the source the loft has.
    kept: Option<Source>,
    face: FaceRef,
    name: String,
}

/// The Loft window: the sections in order, how it goes through them, and the loft changed.
#[derive(Clone)]
pub(super) struct LoftDialog {
    picks: Vec<Pick>,
    how: LoftHow,
    edit: Option<u64>,
}

impl LoftDialog {
    pub(super) fn set_square(&mut self, square: [Option<f64>; 2]) {
        self.how.square = square;
    }
}

fn is_flat(part: &Part, face: usize) -> bool {
    let of = part.faces.get(face);
    of.is_some_and(|f| matches!(f.surface, Surface::Plane(_)))
}

/// The rows a loft is set by: ruled, and square to its ends (with their weights, if `weights`).
pub(super) fn how_rows(ui: &mut egui::Ui, how: &mut LoftHow, weights: bool) -> bool {
    let before = *how;
    ui.checkbox(&mut how.ruled, tr("Straight between sections"))
        .on_hover_text(tr(
            "ruled from each section to the next, with an edge at every section; else it runs smoothly through them",
        ));
    ui.add_enabled_ui(!how.ruled, |ui| {
        for (w, name) in how
            .square
            .iter_mut()
            .zip(["Square to the first", "Square to the last"])
        {
            ui.horizontal(|ui| {
                let mut on = w.is_some();
                if ui
                    .checkbox(&mut on, tr(name))
                    .on_hover_text(tr("the sides leave this section square to it"))
                    .changed()
                {
                    *w = on.then_some(1.0);
                }
                if let (Some(w), true) = (w, weights) {
                    ui.add(egui::DragValue::new(w).speed(0.01).range(0.05..=5.0))
                        .on_hover_text(tr("how far that is felt"));
                }
            });
        }
    });
    before != *how
}

impl NurbixApp {
    /// Face `face` of body `id` as a section.
    fn loft_pick(&self, id: u64, face: usize) -> Option<Pick> {
        let part = self.world_part(id)?;
        let b = self.bodies.iter().find(|b| b.id == id)?;
        is_flat(&part, face).then_some(())?;
        Some(Pick {
            body: Some(id),
            kept: None,
            face: FaceRef::of(&part, face)?,
            name: b.name.clone(),
        })
    }

    /// Opens Create ▸ Loft through sections…: the picked face and the flat sheets shown.
    pub(super) fn open_loft(&mut self) {
        refresh_cache(&self.bodies, &mut self.cache);
        let mut picks: Vec<Pick> = Vec::new();
        if let Some((id, face)) = self.selected_face {
            picks.extend(self.loft_pick(id, face));
        }
        let sheets: Vec<u64> = self
            .bodies
            .iter()
            .filter(|b| b.visible && !b.used)
            .filter(|b| {
                let part = self.cache.get(b.id).and_then(|c| c.part.as_ref());
                part.is_some_and(|p| p.faces.len() == 1 && is_flat(p, 0) && is_open(p))
            })
            .map(|b| b.id)
            .collect();
        for id in sheets {
            if !picks.iter().any(|p| p.body == Some(id)) {
                picks.extend(self.loft_pick(id, 0));
            }
        }
        self.loft_dialog = Some(LoftDialog {
            picks,
            how: LoftHow::default(),
            edit: None,
        });
    }

    /// Opens the window on the loft `id`, to change its sections.
    fn change_loft(&mut self, id: u64) {
        let Some(b) = self.bodies.iter().find(|b| b.id == id) else {
            return;
        };
        let Geometry::Linked {
            from,
            make: Make::Loft { faces, how },
        } = &b.geom
        else {
            return;
        };
        let pick = |(k, face): &(usize, FaceRef)| {
            let s = from.get(*k)?;
            let of = s
                .body
                .and_then(|id| self.bodies.iter().find(|b| b.id == id));
            Some(Pick {
                body: of.map(|b| b.id),
                kept: of.is_none().then(|| s.clone()),
                face: *face,
                name: of.map_or(tr("(deleted body)").into(), |b| b.name.clone()),
            })
        };
        self.loft_dialog = Some(LoftDialog {
            picks: faces.iter().filter_map(pick).collect(),
            how: *how,
            edit: Some(id),
        });
    }

    pub(super) fn loft_ui(&mut self, ctx: &egui::Context) {
        if let Some(id) = self.loft_wanted.take() {
            self.change_loft(id);
        }
        let Some(mut d) = self.loft_dialog.take() else {
            return;
        };
        let (mut open, mut apply, mut cancel) = (true, false, false);
        let picked = self
            .selected_face
            .and_then(|(id, face)| self.loft_pick(id, face))
            .filter(|p| {
                let same = |q: &Pick| q.body == p.body && q.face == p.face;
                p.body != d.edit && !d.picks.iter().any(same)
            });
        crate::ui::task_window(tr("Loft through sections"))
            .open(&mut open)
            .show(ctx, |ui| {
                ui.label(tr("Sections, from the first to the last:"));
                let (mut up, mut away) = (None, None);
                for (i, p) in d.picks.iter().enumerate() {
                    ui.horizontal(|ui| {
                        ui.label(format!("{}. {}", i + 1, p.name));
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            if ui.small_button("×").on_hover_text(tr("Remove")).clicked() {
                                away = Some(i);
                            }
                            let first = i == 0;
                            if ui
                                .add_enabled(!first, egui::Button::new("↑").small())
                                .on_hover_text(tr("One place earlier"))
                                .clicked()
                            {
                                up = Some(i);
                            }
                        });
                    });
                }
                if let Some(i) = up {
                    d.picks.swap(i, i - 1);
                }
                if let Some(i) = away {
                    d.picks.remove(i);
                }
                if ui
                    .add_enabled(
                        picked.is_some(),
                        egui::Button::new(tr("Add the picked face")),
                    )
                    .on_hover_text(tr("a flat face picked in face mode (F2)"))
                    .on_disabled_hover_text(tr("a flat face picked in face mode (F2)"))
                    .clicked()
                {
                    d.picks.extend(picked.clone());
                }
                ui.separator();
                how_rows(ui, &mut d.how, true);
                ui.weak(tr(
                    "A sketch is a section when it is made a flat face (in the sketch: Operation > Flat face).",
                ));
                ui.horizontal_wrapped(|ui| {
                    let text = tr(if d.edit.is_some() { "Apply" } else { "Loft" });
                    if ui
                        .add_enabled(d.picks.len() >= 2, egui::Button::new(text))
                        .clicked()
                    {
                        apply = true;
                    }
                    if ui.button(tr("Cancel")).clicked() {
                        cancel = true;
                    }
                });
            });
        if apply {
            self.when_built(move |app| app.apply_loft(d));
        } else if open && !cancel {
            self.loft_dialog = Some(d);
        }
    }

    /// Makes the loft (or puts it in the place of the one changed); the window opens again
    /// where it cannot be made.
    pub(super) fn apply_loft(&mut self, d: LoftDialog) {
        let to = d
            .edit
            .and_then(|id| self.bodies.iter().find(|b| b.id == id))
            .map_or(Xform::IDENTITY, |b| b.world_xform().inverse());
        let mut from: Vec<Source> = Vec::new();
        let mut faces: Vec<(usize, FaceRef)> = Vec::new();
        for p in &d.picks {
            let old = from.iter().position(|s| match (p.body, &p.kept) {
                (Some(id), _) => s.body == Some(id),
                (None, Some(k)) => s == k,
                _ => false,
            });
            let k = match old {
                Some(k) => k,
                None => {
                    let body = self.bodies.iter().find(|b| Some(b.id) == p.body);
                    if let (Some(b), Some(id)) = (body, d.edit) {
                        if crate::derived::depends(&self.bodies, b.id, id) {
                            self.status = tf!(
                                "{} is made from this body: this body cannot follow it",
                                b.name
                            );
                            self.loft_dialog = Some(d);
                            return;
                        }
                    }
                    let source = body.map(|b| Source::new(b, to)).or(p.kept.clone());
                    let Some(source) = source else {
                        continue;
                    };
                    from.push(source);
                    from.len() - 1
                }
            };
            faces.push((k, p.face));
        }
        let make = Make::Loft { faces, how: d.how };
        let reads: Vec<u64> = from.iter().filter_map(|s| s.body).chain(d.edit).collect();
        self.run_task(tr(make.label()).into(), &reads, move || {
            let made = make.part(&from);
            Box::new(move |app| match made {
                Ok(_) => app.loft_take(Geometry::Linked { from, make }, &d),
                Err(e) => {
                    app.status = tf!("Loft: {}", tr(&e));
                    app.loft_dialog = Some(d);
                }
            })
        });
    }

    fn loft_take(&mut self, geom: Geometry, d: &LoftDialog) {
        let before = self.bodies.clone();
        let id = match d.edit {
            Some(id) => {
                let rev = self.rev();
                if let Some(b) = self.bodies.iter_mut().find(|b| b.id == id) {
                    (b.geom, b.rev) = (geom, rev);
                }
                id
            }
            None => self.add(geom, [0.0; 3]),
        };
        // the sheets it goes through have done their work
        for p in &d.picks {
            let part = p.body.and_then(|id| self.cache.get(id)?.part.as_ref());
            if part.is_some_and(|p| is_open(p)) {
                if let Some(b) = self.bodies.iter_mut().find(|b| Some(b.id) == p.body) {
                    b.visible = false;
                }
            }
        }
        self.selected = Some(id);
        self.selected_face = None;
        self.push_undo(before);
        self.upload_pending = true;
        self.status = tf!("Loft through {} sections", d.picks.len());
    }
}
