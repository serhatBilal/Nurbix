//! Modify ▸ Mirror: a body's mirror image as a body of its own that follows it, or joined to
//! it as a step of its history; across a main plane, a flat face or a reference plane. Of
//! components: another component, of the same part where that is its own image.

use super::NurbixApp;
use crate::derived::{Make, MirrorPlane, Source};
use crate::i18n::{tf, tr};
use crate::model::{refresh_cache, Body, FaceEdit, FaceRef, Geometry, RefKind};
use crate::sketch::SketchPlane;
use crate::variant::Plane;
use eframe::egui;
use nurbix_brep::Xform;
use nurbix_nurbs::Vec3;
use std::collections::HashMap;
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
    /// The picked components as a whole, not the body picked.
    whole: bool,
    /// What is its own image is used again.
    again: bool,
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
            whole: true,
            again: true,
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
        let units = self.picked_units().0;
        let only = |c: &u64| self.bodies.assembly.comp(*c).map(|c| c.name.clone());
        let units: Vec<String> = units.iter().filter_map(only).collect();
        crate::ui::task_window(tr("Mirror"))
            .open(&mut open)
            .show(ctx, |ui| {
                if !units.is_empty() {
                    let name = match units.as_slice() {
                        [one] => one.clone(),
                        all => tf!("{} components", all.len()),
                    };
                    ui.radio_value(&mut d.whole, true, name);
                    ui.radio_value(&mut d.whole, false, tr("The picked body only"))
                        .on_hover_text(tr("as a step of its part, or as a body beside it"));
                    ui.separator();
                }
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
                if d.whole && !units.is_empty() {
                    ui.checkbox(&mut d.again, tr("The same part where it is its own image"))
                        .on_hover_text(tr(
                        "a plate, a shaft or a bolt is used again; what has a left and a right becomes a part that is its mirror image and follows it",
                    ));
                } else {
                    ui.checkbox(&mut d.join, tr("Join the image to the body"))
                        .on_hover_text(tr(
                        "as a step of its history; otherwise the image is a body that follows this one",
                    ));
                }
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
        let units = self.picked_units().0;
        if d.whole && !units.is_empty() {
            self.mirror_components(units, (point, normal), d.again);
            return;
        }
        let face = picked.filter(|(b, _)| d.across == Across::Face && *b == id);
        self.mirror_body(id, point, normal, face.map(|(_, f)| f), d.join);
    }

    /// The mirror image of the selected body, or of the components picked, across a plane
    /// through the origin.
    pub(super) fn mirror_selected(&mut self, n: [f64; 3]) {
        let units = self.picked_units().0;
        if !units.is_empty() {
            self.when_built(move |app| app.mirror_components(units, ([0.0; 3], n), true));
            return;
        }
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

    /// The mirror images of components `comps` across `plane` (of the world) as components.
    pub(super) fn mirror_components(&mut self, comps: Vec<u64>, plane: Plane, again: bool) {
        refresh_cache(&self.bodies, &mut self.cache);
        self.settle_components();
        let part = |b: &Body| self.part_of(b.id).or_else(|| b.geom.part());
        let shapes = match crate::own_image::shapes(&self.bodies, &comps, &part) {
            Ok(shapes) => shapes,
            Err(e) => {
                self.status = crate::i18n::tr_said(e);
                return;
            }
        };
        let of = |c: &u64| self.bodies_in(*c);
        let reads: Vec<u64> = comps.iter().flat_map(of).collect();
        self.run_task(tr("Mirror").into(), &reads, move || {
            let same = match again {
                true => crate::own_image::planes(&shapes),
                false => HashMap::new(),
            };
            Box::new(move |app: &mut NurbixApp| app.put_images(&comps, &plane, &same))
        });
    }

    fn put_images(&mut self, comps: &[u64], plane: &Plane, same: &HashMap<u64, Plane>) {
        self.settle_components();
        let (before, params) = (self.bodies.clone(), self.param_state());
        let (mut made, mut said) = (Vec::new(), None);
        for &c in comps {
            let done = crate::variant::mirror(
                &mut self.bodies,
                &mut self.settings.bindings,
                &mut self.next_id,
                c,
                plane,
                &|d| same.get(&d).copied(),
            );
            match done {
                Ok(id) => made.push((c, id)),
                Err(e) => said = Some(crate::i18n::tr_said(e)),
            }
        }
        if !made.is_empty() {
            self.push_undo_with(before, params);
            self.upload_pending = true;
            let ids: Vec<u64> = made.iter().flat_map(|(_, c)| self.bodies_in(*c)).collect();
            self.pick_bodies(&ids);
        }
        let a = &self.bodies.assembly;
        let (name, def) = match made
            .first()
            .and_then(|(c, id)| Some((a.comp(*c)?, a.comp(*id)?)))
        {
            Some((of, new)) => (new.name.clone(), Some((of.def, new.def))),
            None => (String::new(), None),
        };
        self.status = match (said, def) {
            (Some(why), _) => why,
            (None, _) if made.len() > 1 => tf!("{} mirrored components added", made.len()),
            (None, Some((of, new))) if of == new => {
                tf!("{} added: the part is its own mirror image", name)
            }
            _ => tf!("{} added: it follows the part it is the image of", name),
        };
    }

    fn name_image(&mut self, id: u64, of: &str, color: [f32; 3]) {
        if let Some(b) = self.bodies.iter_mut().find(|b| b.id == id) {
            b.name = tf!("{} mirror", of);
            b.color = color;
        }
    }

    /// A base with an angle and its bolts on one side, mirrored to the other; or (`drilled`) a
    /// row of such angles with a pin through one of them, the window to cut with it open.
    pub(super) fn demo_mirrored(&mut self, drilled: bool) {
        use crate::fastener::{Fastener, FastenerKind};
        use nurbix_mesh::csg::BoolOp;
        let block = |sx, sy, sz| Geometry::Box { sx, sy, sz };
        let base = self.add(block(300.0, 200.0, 10.0), [-150.0, -100.0, -10.0]);
        let foot = self.add(block(90.0, 50.0, 8.0), [30.0, -80.0, 0.0]);
        let wall = self.add(block(90.0, 8.0, 70.0), [30.0, -80.0, 0.0]);
        let rib = self.add(block(8.0, 50.0, 40.0), [30.0, -80.0, 0.0]);
        let round = |r, h| Geometry::Cylinder { r, h };
        let hole = self.add(round(13.0, 30.0), [92.0, -60.0, 46.0]);
        if let Some(b) = self.bodies.iter_mut().find(|b| b.id == hole) {
            b.rot[0] = 90.0;
        }
        let last = |app: &Self| app.bodies.last().map_or(0, |b| b.id);
        let mut angle = foot;
        for (with, op) in [
            (wall, BoolOp::Union),
            (rib, BoolOp::Union),
            (hole, BoolOp::Subtract),
        ] {
            self.combine(angle, with, op);
            angle = last(self);
        }
        let bolt = Fastener::new(FastenerKind::HexBolt, "M10", 20.0);
        let bolt = self.add(Geometry::Fastener(bolt), [70.0, -50.0, 8.0]);
        for (id, name, color) in [
            (base, "Base", [0.62, 0.66, 0.72]),
            (angle, "Bracket", [0.85, 0.55, 0.25]),
            (bolt, "Bolt", [0.55, 0.58, 0.62]),
        ] {
            self.rename(id, tr(name).into());
            if let Some(b) = self.bodies.iter_mut().find(|b| b.id == id) {
                b.color = color;
            }
        }
        let mut comps = Vec::new();
        for id in [angle, bolt] {
            self.pick_bodies(&[id]);
            self.make_component();
            comps.extend(self.bodies.assembly.comps.last().map(|c| c.id));
        }
        let step = Xform::translation(Vec3::new(0.0, 90.0, 0.0));
        for c in comps.clone() {
            if let Some(at) = self.bodies.assembly.comp(c).map(|k| k.at) {
                let more = self.insert_like(c, at.then(&step));
                comps.extend(more);
            }
        }
        self.work.inline = true;
        if !drilled {
            self.mirror_components(comps, ([0.0; 3], [1.0, 0.0, 0.0]), true);
        } else {
            let pin = self.add(round(6.0, 50.0), [100.0, 30.0, -20.0]);
            self.rename(pin, tr("Pin").into());
            self.selected = Some(pin);
            self.open_through();
        }
        self.work.inline = false;
        self.camera.set_view(40.0, 28.0);
        self.fit_view();
    }
}
