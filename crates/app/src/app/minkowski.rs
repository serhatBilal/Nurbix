//! Modify ▸ Minkowski sum: a body swept over a convex one (rounding by a ball, growing by a
//! box), as a new mesh body; the two summed are hidden.

use super::NurbixApp;
use crate::i18n::{tf, tr};
use crate::model::{refresh_cache, Geometry};
use eframe::egui;
use std::sync::Arc;

impl NurbixApp {
    /// The world-space mesh of body `id`, if it is built.
    fn world_mesh_of(&self, id: u64) -> Option<nurbix_mesh::TriMesh> {
        let body = self.bodies.iter().find(|b| b.id == id)?;
        let built = self.cache.get(id)?;
        let wx = body.world_xform();
        let mut m = (*built.mesh).clone();
        m.vertices = m.vertices.iter().map(|v| wx.point(*v)).collect();
        m.normals.clear();
        Some(m)
    }

    pub(super) fn minkowski_apply(&mut self, a: u64, b: u64) {
        refresh_cache(&self.bodies, &mut self.cache);
        let (Some(ma), Some(mb)) = (self.world_mesh_of(a), self.world_mesh_of(b)) else {
            return;
        };
        self.run_task(tr("Minkowski sum").into(), &[a, b], move || {
            let t = std::time::Instant::now();
            let sum = nurbix_mesh::minkowski::minkowski(&ma, &mb);
            let took = t.elapsed();
            Box::new(move |app| app.minkowski_take(a, b, sum, took))
        });
    }

    fn minkowski_take(
        &mut self,
        a: u64,
        b: u64,
        sum: Result<nurbix_mesh::TriMesh, String>,
        took: std::time::Duration,
    ) {
        match sum {
            Ok(sum) => {
                let before = self.bodies.clone();
                let tris = sum.triangles.len();
                let id = self.add(Geometry::Mesh(Arc::new(sum)), [0.0; 3]);
                let names: Vec<String> = [a, b]
                    .iter()
                    .filter_map(|i| {
                        self.bodies
                            .iter()
                            .find(|x| x.id == *i)
                            .map(|x| x.name.clone())
                    })
                    .collect();
                for x in self.bodies.iter_mut() {
                    if x.id == a || x.id == b {
                        x.visible = false;
                    }
                    if x.id == id {
                        x.name = tf!("Minkowski {}", names.join(" + "));
                    }
                }
                self.push_undo(before);
                self.selected = Some(id);
                self.upload_pending = true;
                self.status = tf!(
                    "Minkowski sum: {} triangles, in {}",
                    tris,
                    format!("{took:.1?}")
                );
            }
            Err(e) => self.status = tf!("Minkowski sum failed: {}", e),
        }
    }

    pub(super) fn minkowski_dialog_ui(&mut self, ctx: &egui::Context) {
        let Some((mut a, mut b)) = self.minkowski_dialog else {
            return;
        };
        let names: Vec<(u64, String)> =
            self.bodies.iter().map(|x| (x.id, x.name.clone())).collect();
        let name_of = |id: Option<u64>| {
            id.and_then(|i| names.iter().find(|n| n.0 == i))
                .map_or(tr("— choose —").to_string(), |n| n.1.clone())
        };
        let (mut apply, mut close) = (false, false);
        crate::ui::task_window(tr("Minkowski sum"))
            .show(ctx, |ui| {
                ui.weak(tr("A swept over B: every point of A moved by every point of B. B must be convex (a ball rounds A's edges, a box grows it)."));
                for (label, slot) in [("Body (A)", &mut a), ("Convex body (B)", &mut b)] {
                    egui::ComboBox::from_label(tr(label))
                        .selected_text(name_of(*slot))
                        .show_ui(ui, |ui| {
                            for (id, n) in &names {
                                ui.selectable_value(slot, Some(*id), n);
                            }
                        });
                }
                ui.horizontal_wrapped(|ui| {
                    apply = ui
                        .add_enabled(a.is_some() && b.is_some() && a != b, egui::Button::new(tr("Apply")))
                        .clicked();
                    close = ui.button(tr("Close")).clicked();
                });
            });
        self.minkowski_dialog = if close || apply { None } else { Some((a, b)) };
        if apply {
            if let (Some(a), Some(b)) = (a, b) {
                self.when_built(move |app| app.minkowski_apply(a, b));
            }
        }
    }
}
