//! Create ▸ Loft through sections…: a solid through flat faces one after another (sketches
//! left flat, faces of bodies), as a body that follows them.

use super::NurbixApp;
use crate::derived::{placed_curve, Curve, Make, Source};
use crate::i18n::{tf, tr};
use crate::model::{is_open, refresh_cache, FaceRef, Geometry};
use eframe::egui;
use nurbix_brep::sections::LoftHow;
use nurbix_brep::{EdgeRef, Part, Surface, Xform};
use nurbix_nurbs::NurbsCurve;
use std::sync::Arc;

/// A section: a flat face of a body, that body's source where it is in the loft already.
#[derive(Clone)]
pub(super) struct Pick {
    /// The body the face is of; none once it is gone (the loft holds what it last was).
    pub(super) body: Option<u64>,
    /// Where the body is gone: the source the loft has.
    pub(super) kept: Option<Source>,
    pub(super) face: FaceRef,
    pub(super) name: String,
}

/// A curve that leads the loft: an edge of a body (found in the loft's own coordinates), or a
/// curve of its own in the world.
#[derive(Clone)]
#[allow(clippy::large_enum_variant)] // (a few of them, in a window)
pub(super) enum Led {
    Edge {
        body: Option<u64>,
        kept: Option<Source>,
        edge: EdgeRef,
    },
    Fixed(Arc<NurbsCurve>),
}

#[derive(Clone)]
pub(super) struct GuidePick {
    pub(super) of: Led,
    pub(super) name: String,
}

/// The Loft window: the sections in order, how it goes through them, and the loft changed.
#[derive(Clone)]
pub(super) struct LoftDialog {
    picks: Vec<Pick>,
    guides: Vec<GuidePick>,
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
    ui.checkbox(&mut how.ring, tr("Closed to a ring"))
        .on_hover_text(tr(
            "on from the last section to the first again: three sections or more, no ends",
        ));
    if how.ring {
        (how.ruled, how.square, how.beside) = (false, [None; 2], [false; 2]);
        return before != *how;
    }
    ui.checkbox(&mut how.ruled, tr("Straight between sections"))
        .on_hover_text(tr(
            "ruled from each section to the next, with an edge at every section; else it runs smoothly through them",
        ));
    ui.add_enabled_ui(!how.ruled, |ui| {
        for (k, name) in ["At the first", "At the last"].into_iter().enumerate() {
            let now = match (how.beside[k], how.square[k].is_some()) {
                (true, _) => 2,
                (_, true) => 1,
                _ => 0,
            };
            let words = ["free", "square to the section", "on from the faces beside it"];
            ui.horizontal_wrapped(|ui| {
                ui.label(tr(name));
                let mut new = now;
                egui::ComboBox::from_id_salt(("loft-end", k))
                    .selected_text(tr(words[now]))
                    .show_ui(ui, |ui| {
                        for (i, word) in words.into_iter().enumerate() {
                            ui.selectable_value(&mut new, i, tr(word));
                        }
                    })
                    .response
                    .on_hover_text(tr("how the sides leave this section: as they come, square to it, or tangent to the faces of its body that meet it (G1)"));
                if new != now {
                    how.beside[k] = new == 2;
                    how.square[k] = (new > 0).then_some(how.square[k].unwrap_or(1.0));
                }
                if let (Some(w), true) = (&mut how.square[k], weights) {
                    ui.add(egui::DragValue::new(w).speed(0.01).range(0.05..=5.0))
                        .on_hover_text(tr("how far that is felt"));
                }
            });
        }
    });
    before != *how
}

impl NurbixApp {
    /// From the world into the coordinates of the loft being changed (the world for a new one).
    pub(super) fn loft_space(&self, edit: Option<u64>) -> Xform {
        edit.and_then(|id| self.bodies.iter().find(|b| b.id == id))
            .map_or(Xform::IDENTITY, |b| b.world_xform().inverse())
    }

    /// Face `face` of body `id` as a section of a loft in the space `to` leads to.
    pub(super) fn loft_pick(&self, id: u64, face: usize, to: &Xform) -> Option<Pick> {
        let part = self.world_part(id)?.transformed(to);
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
            picks.extend(self.loft_pick(id, face, &Xform::IDENTITY));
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
                picks.extend(self.loft_pick(id, 0, &Xform::IDENTITY));
            }
        }
        let guides = self.picked_guides(&Xform::IDENTITY);
        self.loft_dialog = Some(LoftDialog {
            picks,
            guides,
            how: LoftHow::default(),
            edit: None,
        });
    }

    /// The curves picked, as guides of a loft in the space `to` leads to.
    pub(super) fn picked_guides(&mut self, to: &Xform) -> Vec<GuidePick> {
        let picked = std::mem::take(&mut self.curves);
        picked
            .into_iter()
            .map(|c| {
                let edge = c.source.and_then(|(id, ei)| {
                    let part = self.world_part(id)?.transformed(to);
                    let b = self.bodies.iter().find(|b| b.id == id)?;
                    let of = Led::Edge {
                        body: Some(id),
                        kept: None,
                        edge: EdgeRef::of(&part, ei),
                    };
                    let name = b.name.clone();
                    Some(GuidePick { of, name })
                });
                edge.unwrap_or_else(|| GuidePick {
                    of: Led::Fixed(Arc::new(c.curve)),
                    name: tr("curve").into(),
                })
            })
            .collect()
    }

    /// Opens the window on the loft `id`, to change its sections.
    fn change_loft(&mut self, id: u64) {
        let Some(b) = self.bodies.iter().find(|b| b.id == id) else {
            return;
        };
        let Geometry::Linked {
            from,
            make: Make::Loft { faces, how, guides },
        } = &b.geom
        else {
            return;
        };
        let wx = b.world_xform();
        let guides = self.guide_picks(guides, from, &wx);
        let picks = faces
            .iter()
            .filter_map(|(k, f)| self.face_pick(*k, f, from));
        let picks = picks.collect();
        self.loft_dialog = Some(LoftDialog {
            guides,
            picks,
            how: *how,
            edit: Some(id),
        });
    }

    /// Face `face` of source `k` of a feature, to be put among others in its window.
    pub(super) fn face_pick(&self, k: usize, face: &FaceRef, from: &[Source]) -> Option<Pick> {
        let s = from.get(k)?;
        let of = s
            .body
            .and_then(|id| self.bodies.iter().find(|b| b.id == id));
        Some(Pick {
            body: of.map(|b| b.id),
            kept: of.is_none().then(|| s.clone()),
            face: *face,
            name: of.map_or(tr("(deleted body)").into(), |b| b.name.clone()),
        })
    }

    /// The curves of a feature that lies at `wx`, for its window.
    pub(super) fn guide_picks(
        &self,
        curves: &[Curve],
        from: &[Source],
        wx: &Xform,
    ) -> Vec<GuidePick> {
        let one = |c: &Curve| match c {
            Curve::Fixed(c) => Some(GuidePick {
                of: Led::Fixed(Arc::new(placed_curve(c, wx).ok()?)),
                name: tr("curve").into(),
            }),
            Curve::Edge { from: k, edge } => {
                let s = from.get(*k)?;
                let of = s
                    .body
                    .and_then(|id| self.bodies.iter().find(|b| b.id == id));
                Some(GuidePick {
                    of: Led::Edge {
                        body: of.map(|b| b.id),
                        kept: of.is_none().then(|| s.clone()),
                        edge: *edge,
                    },
                    name: of.map_or(tr("(deleted body)").into(), |b| b.name.clone()),
                })
            }
        };
        curves.iter().filter_map(one).collect()
    }

    /// The curves of a window as those of a feature, their bodies put to its sources.
    pub(super) fn led_curves(
        &self,
        from: &mut Vec<Source>,
        picks: &[GuidePick],
        edit: Option<u64>,
        to: Xform,
    ) -> Result<Vec<Curve>, String> {
        picks
            .iter()
            .filter_map(|g| match &g.of {
                Led::Fixed(c) => Some(placed_curve(c, &to).map(|c| Curve::Fixed(Arc::new(c)))),
                Led::Edge { body, kept, edge } => {
                    let k = self.loft_source(from, *body, kept, edit, to);
                    let curve = |from| Curve::Edge { from, edge: *edge };
                    k.map(|k| k.map(curve)).transpose()
                }
            })
            .collect()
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
            .and_then(|(id, face)| self.loft_pick(id, face, &self.loft_space(d.edit)))
            .filter(|p| {
                let same = |q: &Pick| q.body == p.body && q.face == p.face;
                p.body != d.edit && !d.picks.iter().any(same)
            });
        let curves = self.curves.len();
        let mut take = false;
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
                ui.label(tr("Guides (curves that meet every section):"));
                let mut away = None;
                for (i, g) in d.guides.iter().enumerate() {
                    ui.horizontal(|ui| {
                        ui.label(format!("{}. {}", i + 1, g.name));
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            if ui.small_button("×").on_hover_text(tr("Remove")).clicked() {
                                away = Some(i);
                            }
                        });
                    });
                }
                if let Some(i) = away {
                    d.guides.remove(i);
                }
                let hint = tr("Shift+click edges or curves in edge mode (E) to pick them.");
                take = ui
                    .add_enabled(
                        curves > 0,
                        egui::Button::new(tf!("Add the {} picked curves", curves)),
                    )
                    .on_hover_text(hint)
                    .on_disabled_hover_text(hint)
                    .clicked();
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
        if take {
            let to = self.loft_space(d.edit);
            d.guides.extend(self.picked_guides(&to));
        }
        if apply {
            self.when_built(move |app| app.apply_loft(d));
        } else if open && !cancel {
            self.loft_dialog = Some(d);
        }
    }

    /// Makes the loft (or puts it in the place of the one changed); the window opens again
    /// where it cannot be made.
    pub(super) fn apply_loft(&mut self, d: LoftDialog) {
        let to = self.loft_space(d.edit);
        let mut from: Vec<Source> = Vec::new();
        let faces: Result<Vec<(usize, FaceRef)>, String> = d
            .picks
            .iter()
            .filter_map(|p| {
                let k = self.loft_source(&mut from, p.body, &p.kept, d.edit, to);
                k.map(|k| k.map(|k| (k, p.face))).transpose()
            })
            .collect();
        let guides = self.led_curves(&mut from, &d.guides, d.edit, to);
        let (faces, guides) = match (faces, guides) {
            (Ok(f), Ok(g)) => (f, g),
            (Err(e), _) | (_, Err(e)) => {
                self.status = e;
                self.loft_dialog = Some(d);
                return;
            }
        };
        let how = d.how;
        let make = Make::Loft { faces, how, guides };
        let reads: Vec<u64> = from.iter().filter_map(|s| s.body).chain(d.edit).collect();
        self.run_task(tr(make.label()).into(), &reads, move || {
            let made = make.part(&from).map(|p| {
                let off = crate::derived::off_guides(&make, &from, &p);
                (p, off)
            });
            Box::new(move |app| match made {
                Ok((_, off)) => {
                    app.loft_take(Geometry::Linked { from, make }, &d);
                    if let Some(off) = off {
                        let off = crate::expr::show((off * 1e6).round() / 1e6);
                        app.status += &tf!(", at the most {} mm off its guides", off);
                    }
                }
                Err(e) => {
                    app.status = tf!("Loft: {}", crate::i18n::tr_said(&e));
                    app.loft_dialog = Some(d);
                }
            })
        });
    }

    /// Which of the sources `from` body `body` is (or `kept`, where the body is gone), put to
    /// them if it is not among them. None where it is nowhere any more.
    pub(super) fn loft_source(
        &self,
        from: &mut Vec<Source>,
        body: Option<u64>,
        kept: &Option<Source>,
        edit: Option<u64>,
        to: Xform,
    ) -> Result<Option<usize>, String> {
        let old = from.iter().position(|s| match (body, kept) {
            (Some(id), _) => s.body == Some(id),
            (None, Some(k)) => s == k,
            _ => false,
        });
        if old.is_some() {
            return Ok(old);
        }
        let body = self.bodies.iter().find(|b| Some(b.id) == body);
        if let (Some(b), Some(id)) = (body, edit) {
            if crate::derived::depends(&self.bodies, b.id, id) {
                return Err(tf!(
                    "{} is made from this body: this body cannot follow it",
                    b.name
                ));
            }
        }
        let Some(source) = body.map(|b| Source::new(b, to)).or(kept.clone()) else {
            return Ok(None);
        };
        from.push(source);
        Ok(Some(from.len() - 1))
    }

    fn loft_take(&mut self, geom: Geometry, d: &LoftDialog) {
        let sheets: Vec<u64> = d.picks.iter().filter_map(|p| p.body).collect();
        self.take_made(geom, d.edit, &sheets);
        self.status = tf!("Loft through {} sections", d.picks.len());
    }

    /// Puts a body made of others into the model (in the place of `edit`, if given), and hides
    /// the flat `sheets` it went through.
    pub(super) fn take_made(&mut self, geom: Geometry, edit: Option<u64>, sheets: &[u64]) {
        let before = self.bodies.clone();
        let id = match edit {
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
        for sheet in sheets {
            let part = self.cache.get(*sheet).and_then(|c| c.part.as_ref());
            if part.is_some_and(|p| is_open(p)) {
                if let Some(b) = self.bodies.iter_mut().find(|b| b.id == *sheet) {
                    b.visible = false;
                }
            }
        }
        self.selected = Some(id);
        (self.selected_face, self.selected_edge) = (None, None);
        self.push_undo(before);
        self.upload_pending = true;
    }
}
