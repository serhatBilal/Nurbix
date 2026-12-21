//! Modify ▸ Boss… and Lip / groove…: plastic part features on the picked face (see
//! `nurbix_brep::plastic`), made as face edits, so that they stay editable in Properties.

use super::NurbixApp;
use crate::i18n::{tf, tr};
use crate::model::{refresh_cache, FaceEdit, FaceRef};
use eframe::egui;
use nurbix_brep::plastic::{Boss, Lip};
use nurbix_nurbs::Vec3;

/// The dialog of a boss or a lip on body `body`'s face `face`.
pub struct PlasticDialog {
    body: u64,
    face: usize,
    boss: Option<Boss>,
    lip: Lip,
}

impl NurbixApp {
    /// Opens Boss… on the picked planar face: at the last measured point on it, else where it
    /// was clicked (body coordinates), standing out of it.
    pub(super) fn open_boss(&mut self) {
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
        let at = self
            .measure
            .last()
            .copied()
            .filter(|p| on_face(*p))
            .or(self.face_hit)
            .unwrap_or(o);
        let Some(body) = self.bodies.iter().find(|b| b.id == id) else {
            return;
        };
        let to_local = body.world_xform().inverse();
        let d = 6.0;
        self.plastic = Some(PlasticDialog {
            body: id,
            face,
            boss: Some(Boss {
                at: to_local.point(at),
                dir: to_local.dir(n),
                diameter: d,
                height: 10.0,
                draft: 0.0,
                hole_diameter: 2.5,
                hole_depth: 0.0,
                ribs: 4,
                rib_thickness: 1.0,
                rib_length: 3.0,
                rib_offset: 2.0,
            }),
            lip: Lip {
                width: 1.0,
                height: 1.5,
                groove: false,
                gap: 0.1,
                outside: false,
            },
        });
    }

    /// Opens Lip / groove… on the picked rim face.
    pub(super) fn open_lip(&mut self) {
        let Some((id, face)) = self.selected_face else {
            self.status = tr("View > Select faces, then click the rim face").into();
            return;
        };
        self.plastic = Some(PlasticDialog {
            body: id,
            face,
            boss: None,
            lip: Lip {
                width: 1.0,
                height: 1.5,
                groove: false,
                gap: 0.1,
                outside: false,
            },
        });
    }

    pub(super) fn plastic_dialog_ui(&mut self, ctx: &egui::Context) {
        let Some(mut d) = self.plastic.take() else {
            return;
        };
        let (mut keep, mut apply) = (true, false);
        let title = if d.boss.is_some() {
            tr("Boss")
        } else {
            tr("Lip / groove")
        };
        crate::ui::task_window(ctx, title)
            .collapsible(false)
            .resizable(false)
            .show(ctx, |ui| {
                egui::Grid::new("plastic").num_columns(2).show(ui, |ui| {
                    let row = |ui: &mut egui::Ui, label: &str, v: &mut f64, min: f64| {
                        ui.label(tr(label));
                        let drag = if label.contains('°') {
                            egui::DragValue::new(v)
                        } else {
                            crate::units::len(v)
                        };
                        ui.add(drag.speed(0.05).range(min..=1e5));
                        ui.end_row();
                    };
                    match &mut d.boss {
                        Some(b) => {
                            row(ui, "Diameter", &mut b.diameter, 0.01);
                            row(ui, "Height", &mut b.height, 0.01);
                            row(ui, "Draft (°)", &mut b.draft, 0.0);
                            row(ui, "Hole diameter", &mut b.hole_diameter, 0.0);
                            row(ui, "Hole depth", &mut b.hole_depth, 0.0);
                            ui.label(tr("Ribs"));
                            ui.add(egui::DragValue::new(&mut b.ribs).range(0..=64));
                            ui.end_row();
                            row(ui, "Rib thickness", &mut b.rib_thickness, 0.01);
                            row(ui, "Rib length", &mut b.rib_length, 0.01);
                            row(ui, "Rib offset", &mut b.rib_offset, 0.0);
                        }
                        None => {
                            ui.label(tr("Kind"));
                            ui.horizontal(|ui| {
                                ui.radio_value(&mut d.lip.groove, false, tr("Lip"));
                                ui.radio_value(&mut d.lip.groove, true, tr("Groove"));
                            });
                            ui.end_row();
                            ui.label(tr("Along"));
                            ui.horizontal(|ui| {
                                ui.radio_value(&mut d.lip.outside, false, tr("the opening"));
                                ui.radio_value(&mut d.lip.outside, true, tr("the outer edge"));
                            });
                            ui.end_row();
                            row(ui, "Width", &mut d.lip.width, 0.01);
                            row(ui, "Height", &mut d.lip.height, 0.01);
                            if d.lip.groove {
                                row(ui, "Gap", &mut d.lip.gap, 0.0);
                            }
                        }
                    }
                });
                ui.weak(match d.boss {
                    Some(_) => tr("Stands on the picked face at the last measured point (M) or where the face was clicked; the hole is 0 for none, its depth 0 for the whole height."),
                    None => tr("On the planar rim of a shelled body: a band along its opening (or its outer edge), raised as a lip or cut as a groove widened and deepened by the gap."),
                });
                ui.horizontal(|ui| {
                    apply = ui.button(tr("Apply")).clicked();
                    if ui.button(tr("Cancel")).clicked() {
                        keep = false;
                    }
                });
            });
        if apply {
            let edit = match d.boss.clone() {
                Some(boss) => Some(FaceEdit::Boss { boss }),
                None => self
                    .cache
                    .get(d.body)
                    .and_then(|c| FaceRef::of(c.part.as_ref()?, d.face))
                    .map(|face| FaceEdit::Lip {
                        face,
                        lip: d.lip.clone(),
                    }),
            };
            match edit {
                Some(e) => {
                    if self.commit_face_edit(d.body, e) {
                        return;
                    }
                }
                None => self.status = tf!("{}: the face is no longer found", tr("Lip / groove")),
            }
        }
        if keep {
            self.plastic = Some(d);
        }
    }
}

#[cfg(test)]
mod tests {
    use crate::model::{build, FaceEdit, Geometry, Operand};
    use nurbix_brep::plastic::Boss;
    use nurbix_brep::Xform;
    use nurbix_nurbs::Vec3;
    use std::sync::Arc;

    #[test]
    fn a_boss_on_a_box_is_a_face_edit_that_builds() {
        let plate = Geometry::Box {
            sx: 40.0,
            sy: 40.0,
            sz: 3.0,
        };
        let base = build(&plate).volume;
        let g = Geometry::FaceEdit {
            base: Arc::new(Operand {
                geom: plate,
                xf: Xform::IDENTITY,
            }),
            edit: FaceEdit::Boss {
                boss: Boss {
                    at: Vec3::new(20.0, 20.0, 3.0),
                    dir: Vec3::new(0.0, 0.0, 1.0),
                    diameter: 6.0,
                    height: 8.0,
                    draft: 0.0,
                    hole_diameter: 0.0,
                    hole_depth: 0.0,
                    ribs: 0,
                    rib_thickness: 1.0,
                    rib_length: 2.0,
                    rib_offset: 0.0,
                },
            },
        };
        let v = build(&g).volume;
        let post = std::f64::consts::PI * 9.0 * 8.0;
        assert!((v - base - post).abs() < 0.01 * post, "{v} {base}");
    }
}
