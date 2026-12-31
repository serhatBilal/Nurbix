//! Create ▸ Sheet metal ▸ Punched form…: dimples, beads, louvers, bridges and collars on the
//! picked wall of a sheet (see `nurbix_brep::forming`). What comes out is drawn over the sheet
//! while its values change.

use super::bends::{len_row, lines_of};
use super::NurbixApp;
use crate::i18n::{tr, tr_said};
use crate::model::{refresh_cache, FaceEdit, FaceRef, Geometry};
use eframe::egui::{self, Rect};
use nurbix_brep::forming::{form, FormKind, Formed};
use nurbix_brep::{Part, Xform};
use nurbix_nurbs::Vec3;
use std::sync::Arc;

pub(super) struct PunchDialog {
    body: u64,
    part: Arc<Part>,
    face: usize,
    step: Option<Vec<u32>>,
    to_world: Xform,
    pub(super) how: Formed,
    tried: Option<Formed>,
    /// Where the pointer last clicked, once taken.
    clicked: Option<Vec3>,
    /// The lines of what came out, in the world, or why nothing did.
    lines: Result<Vec<Vec<Vec3>>, String>,
}

const KINDS: [(FormKind, &str); 5] = [
    (FormKind::Dimple, "Dimple"),
    (FormKind::Bead, "Bead"),
    (FormKind::Louver, "Louver"),
    (FormKind::Bridge, "Bridge"),
    (FormKind::Collar, "Collar round a hole"),
];

/// The name of a kind of form.
pub(super) fn kind_name(kind: FormKind) -> &'static str {
    KINDS.iter().find(|k| k.0 == kind).map_or("", |k| k.1)
}

impl NurbixApp {
    /// Opens the window on the picked flat wall: at the last point measured on it, else where it
    /// was clicked.
    pub(super) fn open_punch(&mut self) {
        refresh_cache(&self.bodies, &mut self.cache);
        let (Some(plane), Some((id, face))) = (self.picked_face_plane(), self.selected_face) else {
            self.status = tr("View > Select faces, then click a planar face").into();
            return;
        };
        let crate::sketch::SketchPlane::Custom { origin, normal, .. } = plane else {
            return;
        };
        let v = |a: [f64; 3]| Vec3::new(a[0], a[1], a[2]);
        let (o, n) = (v(origin), v(normal));
        let on_face = |p: Vec3| ((p - o).dot(n)).abs() < 1e-6 * (1.0 + o.length());
        let at = (self.measure.last().copied().filter(|p| on_face(*p)))
            .or(self.face_hit)
            .unwrap_or(o);
        let (Some(part), Some(body)) = (self.part_of(id), self.bodies.iter().find(|b| b.id == id))
        else {
            self.status = tr("This body has no B-Rep faces").into();
            return;
        };
        let to_world = body.world_xform();
        let t = nurbix_brep::unfold::thickness_at(&part, face).unwrap_or(1.5);
        self.punch = Some(PunchDialog {
            body: id,
            part,
            face,
            step: None,
            how: Formed {
                at: to_world.inverse().point(at),
                ..Formed::sized(FormKind::Dimple, t)
            },
            to_world,
            tried: None,
            clicked: self.face_hit,
            lines: Ok(Vec::new()),
        });
    }

    /// Opens it again on the step at `at` of the body's history.
    pub(super) fn open_punch_of(&mut self, id: u64, at: Vec<u32>) {
        let Some(b) = self.bodies.iter().find(|b| b.id == id) else {
            return;
        };
        let Some(Geometry::FaceEdit {
            base,
            edit: FaceEdit::Formed { face, how },
        }) = crate::params::node_at(&b.geom, &at)
        else {
            return;
        };
        let to_world = crate::pattern::place_of(&b.geom, at[0]).then(&b.world_xform());
        let made = crate::model::evaluated(base).and_then(|part| {
            let part = Arc::new(part.transformed(&base.xf));
            Some(PunchDialog {
                body: id,
                face: face.resolve(&part)?,
                part,
                step: Some(at),
                to_world,
                how: how.clone(),
                tried: None,
                clicked: self.face_hit,
                lines: Ok(Vec::new()),
            })
        });
        match made {
            Some(d) => self.punch = Some(d),
            None => self.status = tr_said("a face is no longer found"),
        }
    }

    pub(super) fn punch_ui(&mut self, ctx: &egui::Context) {
        let Some(mut d) = self.punch.take() else {
            return;
        };
        if !self.bodies.iter().any(|b| b.id == d.body) {
            return;
        }
        if self.face_hit != d.clicked {
            d.clicked = self.face_hit;
            let wall = &d.part.faces[d.face].surface;
            let on = |p: &Vec3| {
                let (u, v) = wall.inverse(*p, None);
                (wall.point(u, v) - *p).length() < 1e-4 * (1.0 + p.length())
            };
            let at = self.face_hit.map(|p| d.to_world.inverse().point(p));
            d.how.at = at.filter(on).unwrap_or(d.how.at);
        }
        if d.tried.as_ref() != Some(&d.how) {
            d.lines = form(&d.part, d.face, &d.how)
                .map(|p| lines_of(&p, &d.to_world))
                .map_err(|e| e.to_string());
            d.tried = Some(d.how.clone());
        }
        let (mut keep, mut apply) = (true, false);
        crate::ui::task_window(tr("Punched form")).show(ctx, |ui| {
            egui::Grid::new("punch").num_columns(2).show(ui, |ui| {
                ui.label(tr("Form"));
                let was = d.how.kind;
                let mut kind = was;
                egui::ComboBox::from_id_salt("punch-kind")
                    .selected_text(tr(kind_name(kind)))
                    .show_ui(ui, |ui| {
                        for (k, name) in KINDS {
                            ui.selectable_value(&mut kind, k, tr(name));
                        }
                    });
                ui.end_row();
                if kind != was {
                    let t = nurbix_brep::unfold::thickness_at(&d.part, d.face).unwrap_or(1.5);
                    d.how = Formed {
                        at: d.how.at,
                        turned: d.how.turned,
                        down: d.how.down,
                        count: d.how.count,
                        ..Formed::sized(kind, t)
                    };
                }
                form_rows(ui, &mut d.how);
            });
            ui.weak(tr("Click on the wall to move it. Sizes are measured where the form leaves the sheet, which stays as thick as it is; in the flat pattern it is marked where it stands."));
            if let Err(why) = &d.lines {
                ui.colored_label(ui.visuals().error_fg_color, tr_said(why));
            }
            ui.horizontal_wrapped(|ui| {
                let made = ui.add_enabled(d.lines.is_ok(), egui::Button::new(tr("Apply")));
                apply = made.clicked();
                if ui.button(tr("Cancel")).clicked() {
                    keep = false;
                }
            });
        });
        if apply {
            self.when_built(move |app| app.apply_punch(d));
        } else if keep {
            self.punch = Some(d);
        }
    }

    /// The step added to the body, or changed.
    pub(super) fn apply_punch(&mut self, d: PunchDialog) {
        let Some(face) = FaceRef::of(&d.part, d.face) else {
            return;
        };
        let edit = FaceEdit::Formed { face, how: d.how };
        let Some(at) = &d.step else {
            self.commit_face_edit(d.body, edit);
            return;
        };
        let before = self.bodies.clone();
        let rev = self.rev();
        let Some(b) = self.bodies.iter_mut().find(|b| b.id == d.body) else {
            return;
        };
        if let Some(Geometry::FaceEdit { edit: e, .. }) =
            crate::params::node_at_mut(&mut b.geom, at)
        {
            *e = edit;
            b.rev = rev;
            self.push_undo(before);
        }
        self.apply_parameters();
    }

    pub(super) fn draw_punch(&self, ui: &egui::Ui, rect: Rect) {
        if let Some(PunchDialog { lines: Ok(l), .. }) = &self.punch {
            self.draw_over(ui, rect, l);
        }
    }
}

/// The rows of a punched form but for its kind; whether one was changed.
pub(super) fn form_rows(ui: &mut egui::Ui, how: &mut Formed) -> bool {
    use FormKind::{Bead, Bridge, Collar, Dimple, Louver};
    let before = how.clone();
    if matches!(how.kind, Bead | Louver | Bridge) {
        len_row(ui, "Form length", &mut how.length, 1e-3);
    }
    let across = match how.kind {
        Dimple => "Diameter",
        Collar => "Hole diameter",
        _ => "Form width",
    };
    len_row(ui, across, &mut how.width, 1e-3);
    len_row(ui, "Form height", &mut how.height, 1e-3);
    len_row(ui, "Bend radius", &mut how.radius, 1e-3);
    if how.kind != Collar {
        ui.label(tr("Sides lean (°)"));
        ui.add(
            egui::DragValue::new(&mut how.draft)
                .speed(0.2)
                .range(0.0..=80.0),
        );
        ui.end_row();
    }
    if matches!(how.kind, Louver | Bridge) {
        len_row(ui, "Cut width", &mut how.gap, 1e-3);
    }
    ui.label(tr("To the other side"));
    ui.checkbox(&mut how.down, "");
    ui.end_row();
    ui.label(tr("Middle"));
    ui.horizontal(|ui| {
        for v in [&mut how.at.x, &mut how.at.y, &mut how.at.z] {
            ui.add(crate::units::len(v).speed(0.1));
        }
    });
    ui.end_row();
    ui.label(tr("Turned (°)"));
    ui.add(
        egui::DragValue::new(&mut how.turned)
            .speed(0.5)
            .range(-360.0..=360.0),
    );
    ui.end_row();
    for (k, name) in ["Rows along it", "Rows across it"].into_iter().enumerate() {
        ui.label(tr(name));
        ui.horizontal(|ui| {
            ui.add(
                egui::DragValue::new(&mut how.count[k])
                    .speed(0.05)
                    .range(1..=100),
            );
            if how.count[k] > 1 {
                ui.label(tr("every"));
                ui.add(
                    crate::units::len(&mut how.pitch[k])
                        .speed(0.1)
                        .range(1e-3..=1e5),
                );
            }
        });
        ui.end_row();
    }
    *how != before
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::{build, Operand};

    /// Louvers stay in their wall when the plate grows, and are saved with it.
    #[test]
    fn louvers_are_a_step_of_the_sheet() {
        let plate = |sx: f64| Geometry::Box {
            sx,
            sy: 80.0,
            sz: 1.5,
        };
        let part = build(&plate(120.0)).part.unwrap();
        let wall = nurbix_brep::unfold::main_face(&part).unwrap();
        let how = Formed {
            at: Vec3::new(60.0, 40.0, 1.5),
            count: [1, 3],
            pitch: [60.0, 20.0],
            ..Formed::sized(FormKind::Louver, 1.5)
        };
        let geom = |sx: f64| Geometry::FaceEdit {
            base: Arc::new(Operand {
                geom: plate(sx),
                xf: Xform::IDENTITY,
            }),
            edit: FaceEdit::Formed {
                face: FaceRef::of(&part, wall).unwrap(),
                how: how.clone(),
            },
        };
        let [a, b] = [120.0, 150.0].map(|sx| build(&geom(sx)));
        assert!(a.error.is_none() && b.error.is_none(), "{:?}", a.error);
        assert!((b.volume - a.volume - 30.0 * 80.0 * 1.5).abs() < 1e-3 * a.volume);
        let saved = crate::doc::save_string(&[crate::holding::body(1, geom(120.0))]);
        let read = crate::doc::load_string(&saved, 1).unwrap();
        assert!((build(&read[0].geom).volume - a.volume).abs() < 1e-9 * a.volume);
    }

    /// Every kind can be made as the window first shows it.
    #[test]
    fn the_first_sizes_can_be_made() {
        for t in [0.5, 1.0, 1.5, 3.0] {
            let part = nurbix_brep::primitives::box_part(100.0 * t, 80.0 * t, t);
            let wall = nurbix_brep::unfold::main_face(&part).unwrap();
            for (kind, name) in KINDS {
                let how = Formed {
                    at: Vec3::new(50.0, 40.0, 1.0) * t,
                    ..Formed::sized(kind, t)
                };
                if let Err(e) = form(&part, wall, &how) {
                    panic!("{name} in {t}: {e}");
                }
            }
        }
    }
}
