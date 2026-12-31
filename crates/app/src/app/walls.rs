//! Create ▸ Solid to sheet metal…: the window that takes a flat face as the first wall and lets
//! the edges to bend along be chosen, in the list or on the marks in the view, while the sheet
//! that comes out is drawn over the solid (see `nurbix_brep::to_sheet`).

use super::NurbixApp;
use crate::i18n::{tf, tr, tr_said};
use crate::model::{refresh_cache, FaceEdit, FaceRef, Geometry};
use eframe::egui::{self, Color32, Pos2, Rect, Stroke};
use nurbix_brep::to_sheet::{folds, suggested, to_sheet, Fold, ToSheet};
use nurbix_brep::{EdgeRef, Part};
use nurbix_nurbs::Vec3;
use std::sync::Arc;

/// Parts with more faces than this are not tried at every change.
const LIVE: usize = 400;

pub(super) struct WallsDialog {
    body: u64,
    /// The solid the faces and edges are counted on: the body, or what its step was made of.
    part: Arc<Part>,
    /// Where the step stands in the body's history when it is changed, not added.
    step: Option<Vec<u32>>,
    /// Takes the solid into the world.
    to_world: nurbix_brep::Xform,
    face: usize,
    how: ToSheet,
    bends: Vec<usize>,
    folds: Vec<Fold>,
    /// What was tried last, and the edges of the sheet that came out, or why none did.
    tried: Option<(ToSheet, Vec<usize>)>,
    lines: Result<Vec<Vec<Vec3>>, String>,
}

impl WallsDialog {
    fn new(body: u64, part: Arc<Part>, face: usize, to_world: nurbix_brep::Xform) -> WallsDialog {
        let size = part.bounds().map_or(100.0, |(a, b)| (b - a).length());
        let mut how = ToSheet::default();
        // (a small part wants thinner sheet than a large one)
        if size < 60.0 {
            (how.thickness, how.radius) = (0.5, 0.5);
        }
        let live = part.faces.len() <= LIVE;
        let bends = match live {
            true => suggested(&part, face, &how),
            false => Vec::new(),
        };
        let folds = folds(&part, face, &bends);
        WallsDialog {
            body,
            part,
            step: None,
            to_world,
            face,
            how,
            bends,
            folds,
            tried: None,
            lines: Ok(Vec::new()),
        }
    }

    /// A bend taken in, or left out with all that hang on it.
    fn toggle(&mut self, edge: usize) {
        match self.bends.iter().position(|e| *e == edge) {
            Some(i) => {
                self.bends.remove(i);
            }
            None => self.bends.push(edge),
        }
        self.folds = folds(&self.part, self.face, &self.bends);
        let still = |e: &usize| self.folds.iter().any(|f| f.edge == *e);
        self.bends.retain(still);
        self.folds = folds(&self.part, self.face, &self.bends);
    }

    /// Makes the sheet as it is asked for now, once.
    fn work(&mut self) {
        let asked = (self.how, self.bends.clone());
        if self.tried.as_ref() == Some(&asked) || self.part.faces.len() > LIVE {
            return;
        }
        self.lines = to_sheet(&self.part, self.face, &self.bends, &self.how)
            .map(|p| {
                let size = p.bounds().map_or(1.0, |(a, b)| (b - a).length());
                p.edges().iter().map(|e| e.polyline(1e-3 * size)).collect()
            })
            .map_err(|e| e.to_string());
        self.tried = Some(asked);
    }

    pub(super) fn edit(&self) -> Option<FaceEdit> {
        Some(FaceEdit::ToSheet {
            face: FaceRef::of(&self.part, self.face)?,
            bends: (self.bends.iter())
                .map(|e| EdgeRef::of(&self.part, *e))
                .collect(),
            how: self.how,
        })
    }
}

impl NurbixApp {
    /// Opens the window on the picked flat face, or on the largest one of the selected body.
    pub(super) fn open_walls(&mut self) {
        refresh_cache(&self.bodies, &mut self.cache);
        let picked = self.selected_face;
        let Some(id) = picked.map(|f| f.0).or(self.selected) else {
            self.status = tr("Select a solid, or a flat face of it").into();
            return;
        };
        let Some(part) = self.part_of(id) else {
            self.status = tr("This body has no B-Rep faces").into();
            return;
        };
        let Some(world) = (self.bodies.iter().find(|b| b.id == id)).map(|b| b.world_xform()) else {
            return;
        };
        let face = picked.map(|f| f.1).or_else(|| largest(&part));
        let d = face.map(|f| WallsDialog::new(id, part, f, world));
        match d.filter(|d| !d.folds.is_empty()) {
            Some(d) => self.walls = Some(d),
            None => {
                self.status =
                    tr("The first wall must be a flat face with other flat faces beside it").into()
            }
        }
    }

    /// Opens it again on the step at `at` of the body's history.
    pub(super) fn open_walls_of(&mut self, id: u64, at: Vec<u32>) {
        let Some(b) = self.bodies.iter().find(|b| b.id == id) else {
            return;
        };
        let Some(Geometry::FaceEdit {
            base,
            edit: FaceEdit::ToSheet { face, bends, how },
        }) = crate::params::node_at(&b.geom, &at)
        else {
            return;
        };
        let place = crate::pattern::place_of(&b.geom, at[0]);
        let made = crate::model::evaluated(base).and_then(|part| {
            let part = Arc::new(part.transformed(&base.xf));
            let face = face.resolve(&part)?;
            let mut d = WallsDialog::new(id, part.clone(), face, place.then(&b.world_xform()));
            d.bends = bends.iter().filter_map(|e| e.resolve(&part)).collect();
            d.folds = folds(&part, face, &d.bends);
            (d.how, d.step) = (*how, Some(at));
            Some(d)
        });
        match made {
            Some(d) => self.walls = Some(d),
            None => self.status = tr("a face is no longer found").into(),
        }
    }

    pub(super) fn walls_ui(&mut self, ctx: &egui::Context) {
        let Some(mut d) = self.walls.take() else {
            return;
        };
        if !self.bodies.iter().any(|b| b.id == d.body) {
            return;
        }
        d.work();
        let (mut keep, mut apply, mut turn) = (true, false, None);
        crate::ui::task_window(tr("Solid to sheet metal")).show(ctx, |ui| {
            egui::Grid::new("walls").num_columns(2).show(ui, |ui| {
                values(ui, &mut d.how);
            });
            ui.separator();
            ui.label(tf!("Bends: {}", d.bends.len()));
            egui::ScrollArea::vertical()
                .max_height(220.0)
                .show(ui, |ui| {
                    for (i, f) in d.folds.iter().enumerate() {
                        let mut on = d.bends.contains(&f.edge);
                        let said = format!(
                            "{}   {}   {:.0}°",
                            i + 1,
                            crate::units::length(f.length),
                            f.angle
                        );
                        let r = ui.checkbox(&mut on, said);
                        if r.changed() {
                            turn = Some(f.edge);
                        }
                    }
                });
            ui.weak(tr("The picked face is the first wall. Every edge ticked is bent and brings the wall behind it, with its own edges to choose from; walls that meet without a bend are cut apart. The marks in the view do the same as the list."));
            if let Err(why) = &d.lines {
                ui.colored_label(ui.visuals().error_fg_color, tr_said(why));
            }
            ui.horizontal_wrapped(|ui| {
                let can = d.lines.is_ok() && !d.bends.is_empty();
                let made = ui.add_enabled(can, egui::Button::new(tr("Apply")));
                apply = made.clicked();
                if ui.button(tr("Cancel")).clicked() {
                    keep = false;
                }
            });
        });
        if let Some(e) = turn {
            d.toggle(e);
        }
        if apply {
            let (id, edit) = (d.body, d.edit());
            if let Some(edit) = edit {
                self.when_built(move |app| match d.step {
                    Some(at) => app.change_walls(id, &at, edit),
                    None => app.commit_face_edit(id, edit),
                });
            }
            return;
        }
        if keep {
            self.walls = Some(d);
        }
    }

    /// The body's step given its new walls.
    fn change_walls(&mut self, id: u64, at: &[u32], new: FaceEdit) {
        let before = self.bodies.clone();
        let rev = self.rev();
        let Some(b) = self.bodies.iter_mut().find(|b| b.id == id) else {
            return;
        };
        if let Some(Geometry::FaceEdit { edit, .. }) = crate::params::node_at_mut(&mut b.geom, at) {
            *edit = new;
            b.rev = rev;
            self.push_undo(before);
        }
        self.apply_parameters();
    }

    /// The sheet's edges over the solid, and a mark on every edge that can be bent: ticked when
    /// it is. A click on a mark turns it.
    pub(super) fn draw_walls(&mut self, ui: &egui::Ui, rect: Rect) {
        let Some(d) = &self.walls else { return };
        let (w, h) = (rect.width() as f64, rect.height() as f64);
        let world = &d.to_world;
        let on = |p: Vec3| -> Option<Pos2> {
            let p = self.camera.project(world.point(p), w, h)?;
            Some(Pos2::new(
                rect.left() + p[0] as f32,
                rect.top() + p[1] as f32,
            ))
        };
        let painter = ui.painter_at(rect);
        let accent = Color32::from_rgb(255, 170, 40);
        for l in d.lines.iter().flatten() {
            for two in l.windows(2) {
                if let (Some(a), Some(b)) = (on(two[0]), on(two[1])) {
                    painter.line_segment([a, b], Stroke::new(1.5_f32, accent));
                }
            }
        }
        let edges = d.part.edges();
        let mut turned = None;
        for (i, f) in d.folds.iter().enumerate() {
            let Some(e) = edges.get(f.edge) else { continue };
            let (Some(a), Some(b)) = (on(e.start), on(e.end)) else {
                continue;
            };
            let bent = d.bends.contains(&f.edge);
            let middle = a + (b - a) * 0.5;
            let r = Rect::from_center_size(middle, egui::vec2(20.0, 20.0));
            if !rect.contains_rect(r) {
                continue;
            }
            let id = egui::Id::unique(("fold", d.body, f.edge));
            let resp = ui.interact(r, id, egui::Sense::click());
            let (fill, ink) = match bent {
                true => (accent, Color32::BLACK),
                false => (Color32::from_gray(70), Color32::WHITE),
            };
            if resp.hovered() {
                painter.line_segment([a, b], Stroke::new(4.0_f32, accent));
            }
            painter.circle(middle, 10.0, fill, Stroke::new(1.5_f32, Color32::WHITE));
            painter.text(
                middle,
                egui::Align2::CENTER_CENTER,
                (i + 1).to_string(),
                egui::FontId::proportional(11.5),
                ink,
            );
            if resp.clicked() {
                turned = Some(f.edge);
            }
        }
        if let (Some(e), Some(d)) = (turned, &mut self.walls) {
            d.toggle(e);
        }
    }
}

/// The rows of the values of such a sheet; whether one was changed.
pub(super) fn values(ui: &mut egui::Ui, how: &mut ToSheet) -> bool {
    let before = *how;
    let rows = [
        ("Thickness", &mut how.thickness, 1e-3),
        ("Bend radius", &mut how.radius, 1e-3),
        ("Gap", &mut how.gap, 0.0),
        ("Bend relief", &mut how.relief, 0.0),
    ];
    for (name, v, least) in rows {
        let r = ui.label(tr(name));
        match name {
            "Gap" => {
                r.on_hover_text(tr("Between two walls that meet without a bend"));
            }
            "Bend relief" => {
                r.on_hover_text(tr(
                    "The width of the square cuts at the ends of the bends; 0 for none",
                ));
            }
            _ => {}
        }
        ui.add(crate::units::len(v).speed(0.05).range(least..=1e5));
        ui.end_row();
    }
    ui.label(tr("The sheet lies"));
    ui.vertical(|ui| {
        ui.radio_value(&mut how.outside, false, tr("within the solid"));
        ui.radio_value(&mut how.outside, true, tr("round it"));
    });
    ui.end_row();
    *how != before
}

/// The largest flat face of a part.
fn largest(part: &Part) -> Option<usize> {
    let params = nurbix_brep::TessParams::for_part(part);
    let (mesh, tags, _) = nurbix_brep::tess::tessellate_part_tagged(part, &params);
    let areas = nurbix_brep::massprops::face_areas(part, &mesh, &tags);
    (0..part.faces.len())
        .filter(|i| {
            let plain = part.faces[*i].surface.plain();
            plain.is_some_and(|(s, _)| matches!(*s, nurbix_brep::Surface::Plane(_)))
        })
        .max_by(|a, b| areas[*a].total_cmp(&areas[*b]))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::{build, Operand};
    use nurbix_brep::Xform;

    /// The window's own choice on a box is a tray; its step follows the box when that grows, and
    /// takes the walls back when a bend is left out.
    #[test]
    fn a_box_made_sheet_follows_its_size() {
        let of = |sx: f64| Geometry::Box {
            sx,
            sy: 60.0,
            sz: 30.0,
        };
        let part = build(&of(100.0)).part.unwrap();
        let bottom = (0..6)
            .find(|i| nurbix_brep::naming::face_middle(&part.faces[*i]).z.abs() < 1e-9)
            .unwrap();
        let mut d = WallsDialog::new(1, part, bottom, Xform::IDENTITY);
        assert_eq!((d.bends.len(), d.folds.len()), (4, 8));
        d.work();
        assert!(d.lines.as_ref().unwrap().len() > 40);
        let step = |sx: f64, edit: FaceEdit| Geometry::FaceEdit {
            base: Arc::new(Operand {
                geom: of(sx),
                xf: Xform::IDENTITY,
            }),
            edit,
        };
        let edit = d.edit().unwrap();
        let [small, large] = [100.0, 140.0].map(|sx| build(&step(sx, edit.clone())));
        assert!(small.error.is_none() && large.error.is_none());
        // 40 more of a U: the bottom and the two long walls, their bends between them
        let (t, r) = (1.5f64, 2.0f64);
        let ring = 0.25 * std::f64::consts::PI * ((r + t) * (r + t) - r * r);
        let more = 40.0 * (t * (60.0 - 2.0 * (r + t) + 2.0 * (30.0 - r - t)) + 2.0 * ring);
        let got = large.volume - small.volume;
        assert!((got - more).abs() < 5e-3 * more, "{got} {more}");
        // one left out: its wall and what hangs on it are gone
        let first = d.bends[0];
        d.toggle(first);
        assert_eq!(d.bends.len(), 3);
        assert!(build(&step(100.0, d.edit().unwrap())).volume < small.volume);
        d.toggle(first);
        assert_eq!(d.bends.len(), 4);
    }
}
