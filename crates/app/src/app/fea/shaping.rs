//! The panel of a study that looks for a shape, and what is done with the one found.

use super::*;
use crate::strength::shape::{Found, Wanted};

/// What is wanted of the shape.
pub(super) fn shape_ui(ui: &mut egui::Ui, study: &mut Study) {
    if study.kind != Kind::Shape || !crate::ui::section(ui, tr("What is wanted of the shape")) {
        return;
    }
    let w = &mut study.shape;
    crate::ui::rows(ui, "study_shape", |ui| {
        crate::ui::named(ui, tr("Stays (%)")).on_hover_text(tr("How much of the body may be left"));
        number(ui, &mut w.share, 0.5, [2.0, 95.0]);
        ui.end_row();
        crate::ui::named(ui, tr("Thinnest wall (mm)")).on_hover_text(tr(
            "No wall or rib thinner than this; 0: four of the cubes the body is taken in",
        ));
        number(ui, &mut w.thinnest, 0.1, [0.0, 1e4]);
        ui.end_row();
        crate::ui::named(ui, tr("Kept under faces (mm)"))
            .on_hover_text(tr("How deep the body stays as it is under the faces held, loaded or kept; 0: two of the cubes"));
        number(ui, &mut w.keep, 0.1, [0.0, 1e4]);
        ui.end_row();
        crate::ui::named(ui, tr("Looked for"));
        let all = Wanted::FINE.map(|f| f.0);
        choice(ui, "study_cubes", &mut w.cubes, &all, &|c| {
            let of = Wanted::FINE.iter().find(|f| f.0 == c);
            of.map_or("as given", |f| f.1)
        });
        ui.end_row();
        crate::ui::named(ui, tr("The same on both sides"))
            .on_hover_text(tr("Of the body's middle, along these axes"));
        ui.horizontal(|ui| {
            for (on, name) in w.mirror.iter_mut().zip(["X", "Y", "Z"]) {
                ui.checkbox(on, name);
            }
        });
        ui.end_row();
        crate::ui::named(ui, tr("The same all along")).on_hover_text(tr(
            "A shape that can be cut out of a plate, or drawn as one outline",
        ));
        let ways = [None, Some(0), Some(1), Some(2)];
        choice(ui, "study_through", &mut w.through, &ways, &|a| match a {
            None => "no axis",
            Some(0) => "X",
            Some(1) => "Y",
            _ => "Z",
        });
        ui.end_row();
    });
}

/// The shape found: to be taken as a body.
pub(super) fn found_ui(ui: &mut egui::Ui, f: &Found, ask: &mut Vec<Do>) {
    ui.horizontal_wrapped(|ui| {
        let tip = "A mesh body of its own beside the one studied, which is hidden; Mesh ▸ Mesh to solid makes faces of it";
        if ui.button(tr("Take as a body")).on_hover_text(tr(tip)).clicked() {
            ask.push(Do::Take);
        }
        ui.weak(tf!("{} triangles", f.mesh.triangles.len()));
    });
}

impl NurbixApp {
    /// The shape found as a body of its own.
    pub(super) fn fea_take_shape(&mut self) {
        let Some(shown) = self.fea_now() else { return };
        let (study, name) = (shown.study.body, shown.study.name.clone());
        let Some(mesh) = shown.outcome.found.as_ref().map(|f| f.mesh.clone()) else {
            return;
        };
        let id = self.add(crate::model::Geometry::Mesh(mesh), [0.0; 3]);
        let called = tf!("{} (shape)", name);
        for b in &mut self.bodies {
            if b.id == id {
                b.name = called.clone();
            } else if b.id == study {
                b.visible = false;
            }
        }
        self.fea.on = false;
        self.selected = Some(id);
        self.dirty = true;
        self.upload_pending = true;
        self.status = tf!("{} is a body now", called);
    }
}
