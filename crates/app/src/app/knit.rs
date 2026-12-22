//! Modify ▸ Knit surfaces…: surface bodies (open shells: surfaces from curves, sheets from a
//! file) sewn where their edges meet into one body per connected piece, a solid when the piece
//! closes a volume.

use super::NurbixApp;
use crate::i18n::{tf, tr};
use crate::model::{is_open, knit, refresh_cache, Geometry};
use eframe::egui;
use std::sync::Arc;

/// The Knit window: the surface bodies shown (id, name, taken), and the tolerance.
#[derive(Clone)]
pub(super) struct KnitDialog {
    picks: Vec<(u64, String, bool)>,
    tol: f64,
}

impl NurbixApp {
    /// The visible bodies that are surfaces (some edge on one face only).
    fn surface_bodies(&self) -> Vec<u64> {
        self.bodies
            .iter()
            .filter(|b| b.visible)
            .filter(|b| {
                self.cache
                    .get(b.id)
                    .and_then(|c| c.part.as_ref())
                    .is_some_and(|p| is_open(p))
            })
            .map(|b| b.id)
            .collect()
    }

    /// Opens Modify ▸ Knit surfaces… with every surface body shown taken.
    pub(super) fn open_knit(&mut self) {
        refresh_cache(&self.bodies, &mut self.cache);
        let ids = self.surface_bodies();
        if ids.is_empty() {
            self.status = tr("Knit: no surface bodies are shown").into();
            return;
        }
        // a ten-thousandth of their size, as files are sewn
        let mut lo = nurbix_nurbs::Vec3::new(f64::MAX, f64::MAX, f64::MAX);
        let mut hi = lo * -1.0;
        for id in &ids {
            if let (Some(b), Some(c)) = (
                self.bodies.iter().find(|b| b.id == *id),
                self.cache.get(*id),
            ) {
                let wx = b.world_xform();
                for p in [c.bounds.0, c.bounds.1] {
                    let q = wx.point(p);
                    lo = nurbix_nurbs::Vec3::new(lo.x.min(q.x), lo.y.min(q.y), lo.z.min(q.z));
                    hi = nurbix_nurbs::Vec3::new(hi.x.max(q.x), hi.y.max(q.y), hi.z.max(q.z));
                }
            }
        }
        let tol = ((hi - lo).length() * 1e-4).max(1e-6);
        let picks = ids
            .iter()
            .filter_map(|id| self.bodies.iter().find(|b| b.id == *id))
            .map(|b| (b.id, b.name.clone(), true))
            .collect();
        self.knit_dialog = Some(KnitDialog { picks, tol });
    }

    pub(super) fn knit_ui(&mut self, ctx: &egui::Context) {
        let Some(mut d) = self.knit_dialog.take() else {
            return;
        };
        let mut open = true;
        let mut apply = false;
        let mut cancel = false;
        crate::ui::task_window(tr("Knit surfaces"))
            .open(&mut open)
            .show(ctx, |ui| {
                ui.label(tr("Surface bodies to sew together:"));
                egui::ScrollArea::vertical()
                    .max_height(200.0)
                    .show(ui, |ui| {
                        for (_, name, take) in &mut d.picks {
                            ui.checkbox(take, name.as_str());
                        }
                    });
                ui.horizontal_wrapped(|ui| {
                    ui.label(tr("Tolerance"));
                    let speed = d.tol * 0.05;
                    ui.add(
                        egui::DragValue::new(&mut d.tol)
                            .speed(speed)
                            .range(1e-9..=10.0)
                            .max_decimals(7),
                    )
                    .on_hover_text(tr("edges whose ends and middles lie this close become one"));
                });
                ui.weak(tr(
                    "Each connected piece becomes one body: a solid when it closes a volume.",
                ));
                let any = d.picks.iter().any(|p| p.2);
                ui.horizontal_wrapped(|ui| {
                    if ui.add_enabled(any, egui::Button::new(tr("Knit"))).clicked() {
                        apply = true;
                    }
                    if ui.button(tr("Cancel")).clicked() {
                        cancel = true;
                    }
                });
            });
        if apply {
            let d = d.clone();
            self.when_built(move |app| app.apply_knit(&d));
            return;
        }
        if open && !cancel {
            self.knit_dialog = Some(d);
        }
    }

    /// Sews the bodies taken into new bodies, hiding them, as one undo step.
    pub(super) fn apply_knit(&mut self, d: &KnitDialog) {
        refresh_cache(&self.bodies, &mut self.cache);
        let taken: Vec<u64> = d.picks.iter().filter(|p| p.2).map(|p| p.0).collect();
        let parts: Vec<nurbix_brep::Part> = taken
            .iter()
            .filter_map(|id| {
                let b = self.bodies.iter().find(|b| b.id == *id)?;
                let part = self.cache.get(*id)?.part.clone()?;
                Some(part.transformed(&b.world_xform()))
            })
            .collect();
        if parts.is_empty() {
            return;
        }
        let tol = d.tol;
        let reads = taken.clone();
        self.run_task(tr("Knit").into(), &reads, move || {
            let pieces = knit(&parts, tol);
            Box::new(move |app| app.knit_take(&taken, pieces))
        });
    }

    fn knit_take(&mut self, taken: &[u64], pieces: Vec<(nurbix_brep::Part, usize)>) {
        let before = self.bodies.clone();
        let (mut solids, mut open, mut free) = (0, 0, 0);
        let mut last = None;
        for (part, left) in pieces {
            let id = self.add(Geometry::Brep(Arc::new(part)), [0.0; 3]);
            if let Some(b) = self.bodies.iter_mut().find(|b| b.id == id) {
                b.name = if left == 0 {
                    solids += 1;
                    tf!("Knit solid {}", id)
                } else {
                    open += 1;
                    free += left;
                    tf!("Knit surface {}", id)
                };
            }
            last = Some(id);
        }
        for b in self.bodies.iter_mut().filter(|b| taken.contains(&b.id)) {
            b.visible = false;
        }
        self.selected = last;
        self.push_undo(before);
        self.upload_pending = true;
        self.status =
            match (solids, open) {
                (s, 0) => tf!("Knit: {} closed solid(s)", s),
                (s, o) => {
                    tf!("Knit: {} closed solid(s), {} open piece(s) with {} free edge(s) (a larger \
                 tolerance may close them)", s, o, free)
                }
            };
    }
}
