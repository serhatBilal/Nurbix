//! Modify ▸ Hole…: a hole made to a standard drilled into the picked planar face at a point,
//! and the same window to edit a hole made before (Properties ▸ Sketch tools ▸ Edit hole…).

use super::NurbixApp;
use crate::hole::{Fit, HoleKind, HoleSpec, SIZES};
use crate::i18n::{tf, tr};
use crate::model::{refresh_cache, sketch_tool_mut, Geometry};
use eframe::egui;
use nurbix_brep::Xform;
use nurbix_mesh::csg::BoolOp;
use nurbix_nurbs::Vec3;
use std::sync::Arc;

/// The Hole window.
pub(super) struct HoleDialog {
    /// The body drilled.
    body: u64,
    /// The face's plane in world coordinates: a point on it, its outward unit normal, a unit
    /// direction in it.
    plane: (Vec3, Vec3, Vec3),
    /// World coordinates → those of the hole's sketch (a new hole's are the world's).
    to_local: Xform,
    /// The face, for the hole to move with (in world coordinates).
    on: Option<crate::seat::On>,
    /// Where the hole goes (world; put onto the face's plane).
    at: [f64; 3],
    kind: HoleKind,
    size: usize,
    fit: Fit,
    through: bool,
    /// Depth of a blind hole (of the full thread, for a tapped one).
    depth: f64,
    /// The hole's values: the tables' for the choices above (`made_for`), then as edited.
    spec: HoleSpec,
    made_for: (HoleKind, usize, Fit, bool, f64),
    /// Editing sketch tool `k` of the body instead of making a new hole.
    edit: Option<usize>,
}

impl HoleDialog {
    /// The choices the tables' values hang on.
    fn choices(&self) -> (HoleKind, usize, Fit, bool, f64) {
        (self.kind, self.size, self.fit, self.through, self.depth)
    }

    /// The tables' values for the current choices.
    fn standard(&self) -> HoleSpec {
        let depth = (!self.through).then_some(self.depth);
        HoleSpec::standard(self.kind, self.size, self.fit, depth, self.spec.through)
    }
}

/// A size index picked from a list parted by series, only those `shown`.
pub(super) fn size_list(
    ui: &mut egui::Ui,
    size: &mut usize,
    shown: impl Fn(&crate::sizes::Size) -> bool,
) {
    for series in crate::sizes::Series::ALL {
        let all = SIZES.iter().enumerate();
        let mut these = all
            .filter(|(_, s)| s.series == series && shown(s))
            .peekable();
        if these.peek().is_none() {
            continue;
        }
        ui.weak(tr(series.name()));
        for (i, s) in these {
            ui.selectable_value(size, i, s.name);
        }
    }
}

/// The size nearest `d` a window offers for a hole of `kind`, of the same system of units.
fn nearest(d: f64, inch: bool, kind: HoleKind) -> usize {
    let off = |i: &usize| (SIZES[*i].d - d).abs();
    let fits = |i: &usize| SIZES[*i].offered(kind) && SIZES[*i].series.is_inch() == inch;
    let all = (0..SIZES.len()).filter(fits);
    all.min_by(|a, b| off(a).total_cmp(&off(b))).unwrap_or(0)
}

impl NurbixApp {
    /// Opens Modify ▸ Hole… on the picked planar face: at the last measured point when it lies
    /// on the face, else where the face was clicked.
    pub(super) fn open_hole(&mut self) {
        refresh_cache(&self.bodies, &mut self.cache);
        let Some(plane) = self.picked_face_plane() else {
            self.status = tr("View > Select faces, then click a planar face").into();
            return;
        };
        let Some((id, face)) = self.selected_face else {
            return;
        };
        let on = self
            .world_part(id)
            .and_then(|p| crate::seat::on_face(&p, face, &Xform::IDENTITY));
        let crate::sketch::SketchPlane::Custom { origin, normal, x } = plane else {
            return;
        };
        let v = |a: [f64; 3]| Vec3::new(a[0], a[1], a[2]);
        let (o, n, x) = (v(origin), v(normal), v(x));
        let size = self
            .cache
            .get(id)
            .map_or(100.0, |c| (c.bounds.1 - c.bounds.0).length());
        let on_face = |p: Vec3| ((p - o).dot(n)).abs() < 1e-6 * size.max(1.0);
        let at = self
            .measure
            .last()
            .copied()
            .filter(|p| on_face(*p))
            .or(self.face_hit)
            .unwrap_or(o);
        let m6 = SIZES.iter().position(|s| s.name == "M6").unwrap_or(0);
        let through = 4.0 * size + 10.0;
        let spec = HoleSpec::standard(HoleKind::Simple, m6, Fit::Normal, None, through);
        let mut d = HoleDialog {
            body: id,
            plane: (o, n, x),
            to_local: Xform::IDENTITY,
            on,
            at: [at.x, at.y, at.z],
            kind: HoleKind::Simple,
            size: m6,
            fit: Fit::Normal,
            through: true,
            depth: 10.0,
            spec,
            made_for: (HoleKind::Simple, m6, Fit::Normal, true, 10.0),
            edit: None,
        };
        d.made_for = d.choices();
        self.hole_dialog = Some(d);
    }

    /// Opens the Hole window on sketch tool `k` of body `id`, a hole made before.
    pub(super) fn open_hole_edit(&mut self, id: u64, k: usize) {
        let Some(b) = self.bodies.iter().find(|b| b.id == id) else {
            return;
        };
        let wx = b.world_xform();
        let Some(place) = crate::hole::tool_xform(&b.geom, k, &wx) else {
            return;
        };
        // (on its face as that is now)
        let Some(crate::seat::ToolNow { data, .. }) = crate::seat::tool_now(&b.geom, k) else {
            return;
        };
        let Some(spec) = data.hole.clone() else {
            return;
        };
        let f = data.plane.frame();
        let (o, n, x) = (place.point(f.o), place.dir(f.y), place.dir(f.x));
        let size = SIZES.iter().position(|s| s.name == spec.size).unwrap_or(0);
        let depth = match spec.kind {
            HoleKind::Tapped => spec.thread[2],
            _ => spec.depth.unwrap_or(10.0),
        };
        let mut d = HoleDialog {
            body: id,
            plane: (o, n, x),
            to_local: place.inverse(),
            on: data.on.map(|on| on.placed(&place)),
            at: [o.x, o.y, o.z],
            kind: spec.kind,
            size,
            fit: spec.fit,
            through: spec.depth.is_none(),
            depth,
            spec,
            made_for: (HoleKind::Simple, 0, Fit::Normal, false, 0.0),
            edit: Some(k),
        };
        // the hole's own values stand until a choice changes
        d.made_for = d.choices();
        self.hole_dialog = Some(d);
    }

    pub(super) fn hole_dialog_ui(&mut self, ctx: &egui::Context) {
        let Some(mut d) = self.hole_dialog.take() else {
            return;
        };
        let mut open = true;
        let mut apply = false;
        let mut cancel = false;
        let title = if d.edit.is_some() {
            "Edit hole"
        } else {
            "Hole"
        };
        crate::ui::task_window(tr(title))
            .open(&mut open)
            .show(ctx, |ui| {
                egui::Grid::new("hole_grid").num_columns(2).show(ui, |ui| {
                    ui.label(tr("Type"));
                    egui::ComboBox::from_id_salt("hole_kind")
                        .selected_text(tr(d.kind.name()))
                        .show_ui(ui, |ui| {
                            for k in HoleKind::ALL {
                                ui.selectable_value(&mut d.kind, k, tr(k.name()));
                            }
                        });
                    ui.end_row();
                    ui.label(tr("Size"));
                    egui::ComboBox::from_id_salt("hole_size")
                        .selected_text(SIZES[d.size].name)
                        .show_ui(ui, |ui| {
                            size_list(ui, &mut d.size, |s| s.offered(d.kind));
                        });
                    ui.end_row();
                    if d.kind != HoleKind::Tapped {
                        ui.label(tr("Clearance"));
                        ui.horizontal(|ui| {
                            for f in Fit::ALL {
                                ui.selectable_value(&mut d.fit, f, tr(f.name()));
                            }
                        });
                        ui.end_row();
                    }
                    ui.label(tr("End"));
                    ui.horizontal(|ui| {
                        ui.checkbox(&mut d.through, tr("Through all"));
                        if !d.through {
                            let what = if d.kind == HoleKind::Tapped {
                                "thread "
                            } else {
                                "depth "
                            };
                            ui.add(
                                crate::units::len(&mut d.depth)
                                    .speed(0.1)
                                    .range(0.01..=1e5)
                                    .prefix(what),
                            );
                        }
                    });
                    ui.end_row();
                });
                // (a size there is no such hole for: the coarse one as wide)
                if !SIZES[d.size].offered(d.kind) && d.choices() != d.made_for {
                    d.size = nearest(SIZES[d.size].d, SIZES[d.size].series.is_inch(), d.kind);
                }
                // the tables' values for these choices, then as typed
                if d.choices() != d.made_for {
                    d.spec = d.standard();
                    d.made_for = d.choices();
                }
                ui.separator();
                egui::Grid::new("hole_values")
                    .num_columns(2)
                    .show(ui, |ui| {
                        let num = |ui: &mut egui::Ui, v: &mut f64| {
                            ui.add(crate::units::len(v).speed(0.05).range(0.01..=1e5));
                        };
                        ui.label(if d.kind == HoleKind::Tapped {
                            tr("Tap drill Ø")
                        } else {
                            tr("Diameter")
                        });
                        num(ui, &mut d.spec.diameter);
                        ui.end_row();
                        match d.kind {
                            HoleKind::Counterbore => {
                                ui.label(tr("Counterbore Ø, depth"));
                                ui.horizontal(|ui| {
                                    num(ui, &mut d.spec.cbore[0]);
                                    num(ui, &mut d.spec.cbore[1]);
                                });
                                ui.end_row();
                            }
                            HoleKind::Countersink => {
                                ui.label(tr("Countersink Ø, angle"));
                                ui.horizontal(|ui| {
                                    num(ui, &mut d.spec.csink[0]);
                                    ui.add(
                                        egui::DragValue::new(&mut d.spec.csink[1])
                                            .speed(0.5)
                                            .range(30.0..=150.0)
                                            .suffix("°"),
                                    );
                                });
                                ui.end_row();
                            }
                            HoleKind::Tapped => {
                                ui.label(tr("Thread"));
                                ui.label(d.spec.thread_callout());
                                ui.end_row();
                                if let Some(depth) = d.spec.depth.as_mut() {
                                    ui.label(tr("Drill depth"));
                                    num(ui, depth);
                                    ui.end_row();
                                }
                            }
                            HoleKind::Simple => {}
                        }
                        ui.label(tr("Position X Y Z"));
                        ui.horizontal(|ui| {
                            for v in &mut d.at {
                                ui.add(crate::units::len(v).speed(0.1));
                            }
                        });
                        ui.end_row();
                    });
                ui.weak(tr(
                    "On the face, at the last measured point (M) or where it was clicked. \
                     Clearances of ISO 273 and ASME B18.2.8, counterbores of DIN 974-1 and ASME B18.3, \
                     countersinks for ISO 10642 and ASME B18.3 screws.",
                ));
                let check = d.spec.check();
                if let Err(e) = &check {
                    ui.colored_label(egui::Color32::LIGHT_RED, crate::i18n::tr_said(e));
                }
                ui.horizontal_wrapped(|ui| {
                    let verb = if d.edit.is_some() { "Apply" } else { "Drill" };
                    if ui
                        .add_enabled(check.is_ok(), egui::Button::new(tr(verb)))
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
            self.apply_hole(&d);
            return;
        }
        if open && !cancel {
            self.hole_dialog = Some(d);
        }
    }

    /// Drills the hole of the window, or puts it in place of the hole it edits.
    fn apply_hole(&mut self, d: &HoleDialog) {
        let (o, n, x) = d.plane;
        let p = Vec3::new(d.at[0], d.at[1], d.at[2]);
        // onto the face's plane, then into the sketch's coordinates
        let p = p - n * (p - o).dot(n);
        let (lp, ln, lx) = (d.to_local.point(p), d.to_local.dir(n), d.to_local.dir(x));
        let mut data = d.spec.sketch(lp, ln, lx);
        data.on = d.on.map(|on| on.placed(&d.to_local));
        let before = self.bodies.clone();
        let name = d.spec.name();
        match d.edit {
            Some(k) => {
                let rev = self.rev();
                let Some(b) = self.bodies.iter_mut().find(|b| b.id == d.body) else {
                    return;
                };
                let Some(Geometry::Sketch { data: tool, .. }) = sketch_tool_mut(&mut b.geom, k)
                else {
                    return;
                };
                *tool = Arc::new(data);
                b.rev = rev;
                self.status = tf!("Hole changed: {}", name);
            }
            None => {
                let tool = self.add(
                    Geometry::Sketch {
                        data: Arc::new(data),
                        op: crate::hole::OP,
                    },
                    [0.0; 3],
                );
                if let Some(t) = self.bodies.iter_mut().find(|b| b.id == tool) {
                    t.name = tf!("Hole {}", name);
                }
                if !self.combine(d.body, tool, BoolOp::Subtract) {
                    self.bodies = before;
                    return;
                }
                self.status = tf!("Drilled {}", name);
            }
        }
        let made = match d.edit {
            Some(_) => d.body,
            None => self.bodies.last().map_or(d.body, |b| b.id),
        };
        self.selected = Some(made);
        self.selected_face = None;
        self.push_undo(before);
        self.upload_pending = true;
        // a hole that leaves no solid is taken back
        self.on_trial(vec![made], 0.0, move |app| {
            app.status = tf!("Cannot drill {} there", name);
        });
    }
}
