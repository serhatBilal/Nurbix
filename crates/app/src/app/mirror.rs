//! Modify ▸ Mirror: a body's mirror image as a body of its own that follows it, or joined to
//! it as a step of its history; across a main plane, a flat face or a reference plane.

use super::NurbixApp;
use crate::derived::{Make, MirrorPlane, Source};
use crate::i18n::{tf, tr};
use crate::model::{refresh_cache, FaceEdit, FaceRef, Geometry, RefKind};
use crate::sketch::SketchPlane;
use eframe::egui;
use nurbix_brep::Xform;
use nurbix_nurbs::Vec3;
use std::sync::Arc;

/// The planes to mirror across.
#[derive(Clone, PartialEq)]
enum Across {
    /// Square to an axis (0, 1, 2), `at` along it.
    Main(usize),
    /// The flat face picked on the view.
    Face,
    /// A reference plane, by its name.
    Reference(String),
}

#[derive(Clone)]
pub(super) struct MirrorDialog {
    across: Across,
    at: f64,
    join: bool,
}

impl NurbixApp {
    pub(super) fn open_mirror(&mut self) {
        self.mirror_dialog = Some(MirrorDialog {
            across: if self.picked_face_plane().is_some() {
                Across::Face
            } else {
                Across::Main(0)
            },
            at: 0.0,
            join: true,
        });
    }

    pub(super) fn mirror_ui(&mut self, ctx: &egui::Context) {
        let Some(mut d) = self.mirror_dialog.take() else {
            return;
        };
        let (mut open, mut apply, mut cancel) = (true, false, false);
        let face = self.picked_face_plane().is_some();
        let planes: Vec<String> = self
            .settings
            .references
            .iter()
            .filter(|r| matches!(r.kind, RefKind::Plane { .. }))
            .map(|r| r.name.clone())
            .collect();
        crate::ui::task_window(tr("Mirror"))
            .open(&mut open)
            .show(ctx, |ui| {
                ui.label(tr("Mirror plane"));
                for (k, name) in ["YZ", "XZ", "XY"].into_iter().enumerate() {
                    ui.radio_value(&mut d.across, Across::Main(k), name);
                }
                ui.add_enabled_ui(face, |ui| {
                    ui.radio_value(&mut d.across, Across::Face, tr("the flat face picked"))
                        .on_disabled_hover_text(tr(
                            "View > Select faces, then click a planar face",
                        ));
                });
                for name in planes {
                    let v = Across::Reference(name.clone());
                    ui.radio_value(&mut d.across, v, name);
                }
                if matches!(d.across, Across::Main(_)) {
                    ui.horizontal_wrapped(|ui| {
                        ui.label(tr("Distance from the origin"));
                        ui.add(crate::units::len(&mut d.at).speed(0.1));
                    });
                }
                ui.checkbox(&mut d.join, tr("Join the image to the body"))
                    .on_hover_text(tr(
                    "as a step of its history; otherwise the image is a body that follows this one",
                ));
                ui.horizontal_wrapped(|ui| {
                    let ready = d.across != Across::Face || face;
                    let ok = egui::Button::new(tr("Apply"));
                    apply = ui.add_enabled(ready, ok).clicked();
                    cancel = ui.button(tr("Cancel")).clicked();
                });
            });
        if apply {
            self.when_built(move |app| app.apply_mirror(&d));
        } else if open && !cancel {
            self.mirror_dialog = Some(d);
        }
    }

    fn apply_mirror(&mut self, d: &MirrorDialog) {
        let picked = self.selected_face;
        let Some(id) = self.selected.or(picked.map(|(id, _)| id)) else {
            self.status = tr("Select a solid body first").into();
            return;
        };
        let plane = match &d.across {
            Across::Main(k) => {
                let mut n = [0.0; 3];
                n[*k] = 1.0;
                Some((n.map(|c| c * d.at), n))
            }
            Across::Face => match self.picked_face_plane() {
                Some(SketchPlane::Custom { origin, normal, .. }) => Some((origin, normal)),
                _ => None,
            },
            Across::Reference(name) => self
                .settings
                .references
                .iter()
                .find(|r| r.name == *name)
                .and_then(|r| match r.kind {
                    RefKind::Plane { origin, normal, .. } => Some((origin, normal)),
                    _ => None,
                }),
        };
        let Some((point, normal)) = plane else {
            self.status = tr("View > Select faces, then click a planar face").into();
            return;
        };
        let face = picked.filter(|(b, _)| d.across == Across::Face && *b == id);
        self.mirror_body(id, point, normal, face.map(|(_, f)| f), d.join);
    }

    /// The mirror image of the selected body across a plane through the origin, as a body.
    pub(super) fn mirror_selected(&mut self, n: [f64; 3]) {
        if let Some(id) = self.selected {
            self.mirror_body(id, [0.0; 3], n, None, false);
        }
    }

    /// Mirrors body `id` across the plane (of the world), which is its face `face` where one is
    /// given: joined to it, or as a body that follows it.
    fn mirror_body(
        &mut self,
        id: u64,
        point: [f64; 3],
        normal: [f64; 3],
        face: Option<usize>,
        join: bool,
    ) {
        refresh_cache(&self.bodies, &mut self.cache);
        let Some(src) = self.bodies.iter().find(|b| b.id == id).cloned() else {
            return;
        };
        let Some(built) = self.cache.get(id).cloned() else {
            return;
        };
        let wx = src.world_xform();
        let v = |a: [f64; 3]| Vec3::new(a[0], a[1], a[2]);
        let Some(part) = &built.part else {
            if join {
                self.status = tr("This body has no B-Rep faces").into();
                return;
            }
            // a mesh body's image is a mesh, and stays as it is
            let mut m = (*built.mesh).clone();
            let shift = v(normal) * (2.0 * v(point).dot(v(normal)));
            for p in &mut m.vertices {
                *p = wx.point(*p) - shift;
            }
            for n in &mut m.normals {
                *n = wx.dir(*n);
            }
            let before = self.bodies.clone();
            let mesh = Geometry::Mesh(Arc::new(m.mirrored(v(normal))));
            let new = self.add(mesh, [0.0; 3]);
            self.name_image(new, &src.name, src.color);
            self.push_undo(before);
            self.upload_pending = true;
            self.status = tr("Mirrored copy added (as a mesh body)").into();
            return;
        };
        if join {
            let back = wx.inverse();
            let (p, n) = (back.point(v(point)), back.dir(v(normal)));
            let plane = MirrorPlane {
                point: [p.x, p.y, p.z],
                normal: [n.x, n.y, n.z],
                face: face.and_then(|f| FaceRef::of(part, f)),
            };
            self.commit_face_edit(id, FaceEdit::Mirror(plane));
            return;
        }
        let plane = MirrorPlane {
            point,
            normal,
            face: face.and_then(|f| FaceRef::of(&part.transformed(&wx), f)),
        };
        self.add_linked(
            vec![Source::new(&src, Xform::IDENTITY)],
            Make::Mirror(plane),
            |e| tf!("Mirror: {}", e),
            move |app, new, _| {
                app.name_image(new, &src.name, src.color);
                app.status = tr("Mirrored copy added").into();
            },
        );
    }

    fn name_image(&mut self, id: u64, of: &str, color: [f32; 3]) {
        if let Some(b) = self.bodies.iter_mut().find(|b| b.id == id) {
            b.name = tf!("{} mirror", of);
            b.color = color;
        }
    }
}
