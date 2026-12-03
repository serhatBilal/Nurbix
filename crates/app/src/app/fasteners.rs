//! Create ▸ Standard part…: an ISO bolt, screw, nut or washer, at the origin or seated in the
//! picked hole (a hole made with Modify ▸ Hole…), and if asked in every hole of that body made
//! the same way: sized for the hole, a bolt long enough for what it holds.

use super::NurbixApp;
use crate::fastener::{Fastener, FastenerKind, DIMS, LENGTHS};
use crate::hole::{HoleKind, HoleNote, HoleSpec};
use crate::i18n::{tf, tr};
use crate::model::{refresh_cache, Geometry};
use eframe::egui;
use nurbix_nurbs::Vec3;

/// A hole picked to seat a part in.
pub(super) struct PickedHole {
    note: HoleNote,
    spec: HoleSpec,
    /// The holes of the same body made the same way (the picked one among them).
    like: Vec<HoleNote>,
    /// How deep the hole's bore reaches from its mouth (the plate's thickness for a hole
    /// through it), when known.
    depth: Option<f64>,
}

/// The Standard part window.
pub(super) struct StandardPartDialog {
    kind: FastenerKind,
    size: usize,
    length: f64,
    hole: Option<PickedHole>,
    /// Seat it in the picked hole (else at the origin), and in every hole like it.
    in_hole: bool,
    all: bool,
}

impl StandardPartDialog {
    fn part(&self) -> Fastener {
        Fastener {
            kind: self.kind,
            size: DIMS[self.size].name.into(),
            length: self.length,
        }
    }

    /// A length long enough for the picked hole (see `fastener::length_for`).
    fn length_for_hole(&self) -> Option<f64> {
        let h = self.hole.as_ref()?;
        Some(crate::fastener::length_for(
            self.kind,
            &DIMS[self.size],
            &h.spec,
            h.depth,
        ))
    }
}

impl NurbixApp {
    /// Opens Create ▸ Standard part…; a hole picked (F2 on its wall) sizes the part for it.
    pub(super) fn open_standard_part(&mut self) {
        refresh_cache(&self.bodies, &mut self.cache);
        let hole = self.picked_hole();
        let m8 = DIMS.iter().position(|d| d.name == "M8").unwrap_or(0);
        let mut d = StandardPartDialog {
            kind: FastenerKind::HexBolt,
            size: m8,
            length: 30.0,
            in_hole: hole.is_some(),
            all: false,
            hole,
        };
        if let Some(h) = &d.hole {
            if let Some(i) = DIMS.iter().position(|x| x.name == h.spec.size) {
                d.size = i;
            }
            d.kind = match h.spec.kind {
                HoleKind::Counterbore | HoleKind::Tapped => FastenerKind::SocketScrew,
                _ => FastenerKind::HexBolt,
            };
            d.all = h.like.len() > 1;
        }
        if let Some(l) = d.length_for_hole() {
            d.length = l;
        }
        self.standard_part = Some(d);
    }

    /// The hole made with Modify ▸ Hole… whose wall is the picked face.
    fn picked_hole(&self) -> Option<PickedHole> {
        let (p, dir) = self.picked_face_axis()?;
        let (id, _) = self.selected_face?;
        let b = self.bodies.iter().find(|b| b.id == id)?;
        let wx = b.world_xform();
        let holes = crate::hole::holes(&b.geom, &wx);
        let size = self
            .cache
            .get(id)
            .map_or(1.0, |c| (c.bounds.1 - c.bounds.0).length());
        let tol = 1e-6 * size.max(1.0);
        let on_axis = |n: &HoleNote| {
            let q = n.mouth - p;
            (q - dir * q.dot(dir)).length() < tol && n.dir.cross(dir).length() < 1e-6
        };
        let (note, spec) = holes.iter().find(|(n, _)| on_axis(n))?.clone();
        let like = holes
            .iter()
            .filter(|(_, s)| *s == spec)
            .map(|(n, _)| n.clone())
            .collect();
        // the bore's own cylinder says how deep it reaches
        let built = self.cache.get(id)?;
        let depth = built.part.as_ref().and_then(|part| {
            nurbix_brep::drawing_features(part, &built.mesh, &wx)
                .iter()
                .filter_map(|f| match f {
                    nurbix_mesh::drawing::Feature::Cylinder {
                        a,
                        b,
                        radius,
                        hole: true,
                        ..
                    } if (radius - note.bore).abs() < 1e-6 * note.bore.max(1e-9) => {
                        let t = |v: Vec3| (v - note.mouth).dot(note.dir);
                        let off = |v: Vec3| {
                            let q = v - note.mouth;
                            (q - note.dir * q.dot(note.dir)).length()
                        };
                        (off(*a) < tol && off(*b) < tol).then(|| t(*a).max(t(*b)))
                    }
                    _ => None,
                })
                .reduce(f64::max)
        });
        Some(PickedHole {
            note,
            spec,
            like,
            depth,
        })
    }

    pub(super) fn standard_part_ui(&mut self, ctx: &egui::Context) {
        let Some(mut d) = self.standard_part.take() else {
            return;
        };
        let mut open = true;
        let mut insert = false;
        let mut cancel = false;
        let before = (d.kind, d.size);
        crate::ui::task_window(ctx, tr("Standard part"))
            .open(&mut open)
            .resizable(false)
            .show(ctx, |ui| {
                egui::Grid::new("stdpart").num_columns(2).show(ui, |ui| {
                    ui.label(tr("Part"));
                    egui::ComboBox::from_id_salt("stdpart_kind")
                        .selected_text(d.kind.name())
                        .show_ui(ui, |ui| {
                            for k in FastenerKind::ALL {
                                ui.selectable_value(&mut d.kind, k, k.name());
                            }
                        });
                    ui.end_row();
                    ui.label(tr("Size"));
                    egui::ComboBox::from_id_salt("stdpart_size")
                        .selected_text(DIMS[d.size].name)
                        .show_ui(ui, |ui| {
                            for (i, x) in DIMS.iter().enumerate() {
                                ui.selectable_value(&mut d.size, i, x.name);
                            }
                        });
                    ui.end_row();
                    if d.kind.has_length() {
                        ui.label(tr("Length"));
                        ui.horizontal(|ui| {
                            egui::ComboBox::from_id_salt("stdpart_len")
                                .selected_text(crate::expr::show(d.length))
                                .width(60.0)
                                .show_ui(ui, |ui| {
                                    for l in LENGTHS {
                                        ui.selectable_value(&mut d.length, l, crate::expr::show(l));
                                    }
                                });
                            ui.add(
                                egui::DragValue::new(&mut d.length)
                                    .speed(0.5)
                                    .range(1.0..=1000.0),
                            );
                        });
                        ui.end_row();
                    }
                    ui.label(tr("Where"));
                    ui.vertical(|ui| match &d.hole {
                        Some(h) => {
                            ui.radio_value(
                                &mut d.in_hole,
                                true,
                                tf!("in the picked hole ({})", h.spec.name()),
                            );
                            if d.in_hole && h.like.len() > 1 {
                                ui.checkbox(
                                    &mut d.all,
                                    tf!("in all {} holes like it", h.like.len()),
                                );
                            }
                            ui.radio_value(&mut d.in_hole, false, tr("at the origin"));
                        }
                        None => {
                            ui.label(tr("at the origin"));
                            ui.weak(tr("(pick a hole's wall with F2 to seat it there)"));
                        }
                    });
                    ui.end_row();
                });
                ui.label(d.part().name());
                ui.horizontal(|ui| {
                    if ui.button(tr("Insert")).clicked() {
                        insert = true;
                    }
                    if ui.button(tr("Cancel")).clicked() {
                        cancel = true;
                    }
                });
            });
        // another part or size: the length it wants
        if (d.kind, d.size) != before && d.kind.has_length() {
            if let Some(l) = d.length_for_hole() {
                d.length = l;
            }
        }
        if insert {
            self.insert_standard_part(&d);
            return;
        }
        if open && !cancel {
            self.standard_part = Some(d);
        }
    }

    /// Seat `at` (facing `up`) past the standard parts already seated there.
    fn stacked(&self, at: Vec3, up: Vec3) -> Vec3 {
        crate::fastener::seat_on(&self.bodies, at, up)
    }

    /// For demos: each of `kinds` seated in every hole like the picked one, sized for it.
    pub(super) fn demo_fill_holes(&mut self, kinds: &[FastenerKind]) {
        for &kind in kinds {
            self.open_standard_part();
            let Some(mut d) = self.standard_part.take() else {
                return;
            };
            d.kind = kind;
            if let Some(l) = d.length_for_hole() {
                d.length = l;
            }
            d.all = true;
            self.insert_standard_part(&d);
            // the hole stays picked for the next part
            self.selected_face = self.demo_face;
        }
    }

    /// Adds the window's part where it says, one body per hole, as one undo step.
    fn insert_standard_part(&mut self, d: &StandardPartDialog) {
        let part = d.part();
        let z = Vec3::new(0.0, 0.0, 1.0);
        // (seat, the part's own z there) for each place
        let places: Vec<(Vec3, Vec3)> = match (&d.hole, d.in_hole) {
            (Some(h), true) => {
                let notes = if d.all {
                    h.like.clone()
                } else {
                    vec![h.note.clone()]
                };
                notes
                    .iter()
                    .map(|n| {
                        let out = n.dir * -1.0;
                        match part.kind {
                            // a nut at the far side of a plate it goes through
                            FastenerKind::HexNut => match (h.spec.depth, h.depth) {
                                (None, Some(t)) => (n.mouth + n.dir * t, n.dir),
                                _ => (n.mouth, out),
                            },
                            FastenerKind::Washer => (n.mouth, out),
                            // a head sinks into its counterbore
                            _ => match h.spec.kind {
                                HoleKind::Counterbore => (n.mouth + n.dir * h.spec.cbore[1], out),
                                _ => (n.mouth, out),
                            },
                        }
                    })
                    .collect()
            }
            _ => vec![(Vec3::ZERO, z)],
        };
        let before = self.bodies.clone();
        let mut last = None;
        for (at, up) in places {
            let at = self.stacked(at, up);
            let id = self.add(Geometry::Fastener(part.clone()), [at.x, at.y, at.z]);
            let turn = crate::model::rotation_between(z, up);
            if let Some(b) = self.bodies.iter_mut().find(|b| b.id == id) {
                b.rot = crate::model::euler_from_matrix(&turn.r);
                b.name = part.name();
                b.color = [0.62, 0.64, 0.68];
                b.density = 7.85e-3;
            }
            last = Some(id);
        }
        self.selected = last;
        self.selected_face = None;
        self.push_undo(before);
        self.upload_pending = true;
        self.status = tf!("Inserted {}", part.name());
    }
}
