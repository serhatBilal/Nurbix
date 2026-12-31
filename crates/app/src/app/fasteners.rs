//! Create ▸ Standard part…: a bolt, screw, nut, washer or pin, at the origin or seated in the
//! picked hole (a hole made with Modify ▸ Hole…), and if asked in every hole of that body made
//! the same way: sized for the hole, a bolt long enough for what it holds.

use super::NurbixApp;
use crate::fastener::{Fastener, FastenerKind, Form, Group};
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
    part: Fastener,
    hole: Option<PickedHole>,
    /// Seat it in the picked hole (else at the origin), and in every hole like it.
    in_hole: bool,
    all: bool,
}

impl StandardPartDialog {
    /// A length long enough for the picked hole (see `fastener::length_for`).
    fn length_for_hole(&self) -> Option<f64> {
        let h = self.hole.as_ref()?;
        let (kind, size) = (self.part.kind, &self.part.size);
        Some(crate::fastener::length_for(kind, size, &h.spec, h.depth))
    }

    /// The size `kind` has for the hole, else its size nearest the one before.
    fn take_kind(&mut self, kind: FastenerKind) {
        let was = self.part.dims().map_or(8.0, |d| d.d);
        self.part.kind = kind;
        let of_hole = self.hole.as_ref().map(|h| h.spec.size.as_str());
        let same = of_hole.and_then(|s| kind.size_for(s));
        let same = same.or_else(|| kind.size_for(&self.part.size));
        let off = |s: &str| {
            let d = Fastener::new(kind, s, 1.0).dims();
            d.map_or(f64::MAX, |d| (d.d - was).abs())
        };
        let nearest = || {
            let all = kind.sizes().into_iter();
            all.min_by(|a, b| off(a).total_cmp(&off(b)))
        };
        if let Some(s) = same.or_else(nearest) {
            self.part.size = s.into();
        }
        self.part.length = match self.length_for_hole() {
            Some(l) => l,
            None => kind.length_at_least(self.part.length),
        };
    }
}

/// A standard part's size, picked from those its sheet has.
pub(super) fn size_choice(ui: &mut egui::Ui, kind: FastenerKind, size: &mut String) {
    let shown = size.clone();
    egui::ComboBox::from_id_salt("fastener_size")
        .selected_text(shown)
        .show_ui(ui, |ui| {
            for s in kind.sizes() {
                ui.selectable_value(size, s.to_string(), s);
            }
        });
}

/// How much of a standard part is made.
pub(super) fn form_choice(ui: &mut egui::Ui, kind: FastenerKind, form: &mut Form) {
    egui::ComboBox::from_id_salt("fastener_form")
        .selected_text(tr(form.name()))
        .show_ui(ui, |ui| {
            let all = Form::ALL.into_iter();
            for f in all.filter(|f| *f != Form::Threaded || kind.has_thread()) {
                ui.selectable_value(form, f, tr(f.name()));
            }
        });
}

impl NurbixApp {
    /// Opens Create ▸ Standard part…; a hole picked (F2 on its wall) sizes the part for it.
    pub(super) fn open_standard_part(&mut self) {
        refresh_cache(&self.bodies, &mut self.cache);
        let hole = self.picked_hole();
        let mut d = StandardPartDialog {
            part: Fastener::new(FastenerKind::HexBolt, "M8", 30.0),
            in_hole: hole.is_some(),
            all: false,
            hole,
        };
        if let Some(h) = &d.hole {
            let kind = match h.spec.kind {
                HoleKind::Counterbore | HoleKind::Tapped => FastenerKind::SocketScrew,
                HoleKind::Countersink => FastenerKind::CountersunkScrew,
                HoleKind::Simple => FastenerKind::HexBolt,
            };
            let size = crate::sizes::find(&h.spec.size);
            let inch = size.is_some_and(|s| s.series.is_inch());
            d.all = h.like.len() > 1;
            d.take_kind(kind.in_system(inch));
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
        let depth = crate::fastener::depth_of(built, &wx, &note);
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
        let before = (d.part.kind, d.part.size.clone());
        let mut kind = d.part.kind;
        crate::ui::task_window(tr("Standard part"))
            .open(&mut open)
            .show(ctx, |ui| {
                egui::Grid::new("stdpart").num_columns(2).show(ui, |ui| {
                    ui.label(tr("Sizes in"));
                    ui.horizontal(|ui| {
                        for (inch, name) in [(false, "Millimetres"), (true, "Inches")] {
                            if ui
                                .selectable_label(kind.is_inch() == inch, tr(name))
                                .clicked()
                            {
                                kind = kind.in_system(inch);
                            }
                        }
                    });
                    ui.end_row();
                    ui.label(tr("Part"));
                    let named = |k: FastenerKind| format!("{} ({})", tr(k.name()), k.standard());
                    egui::ComboBox::from_id_salt("stdpart_kind")
                        .selected_text(tr(kind.name()))
                        .width(ui.available_width().clamp(120.0, 260.0))
                        .truncate()
                        .height(420.0)
                        .show_ui(ui, |ui| {
                            for group in Group::ALL {
                                let all = FastenerKind::all().filter(|k| k.group() == group);
                                let mut these =
                                    all.filter(|k| k.is_inch() == kind.is_inch()).peekable();
                                if these.peek().is_none() {
                                    continue;
                                }
                                ui.weak(tr(group.name()));
                                for k in these.collect::<Vec<_>>() {
                                    ui.selectable_value(&mut kind, k, named(k));
                                }
                            }
                        });
                    ui.end_row();
                    ui.label(tr("Size"));
                    size_choice(ui, d.part.kind, &mut d.part.size);
                    ui.end_row();
                    let part = &mut d.part;
                    if part.kind.has_length() {
                        ui.label(tr("Length"));
                        ui.horizontal(|ui| {
                            egui::ComboBox::from_id_salt("stdpart_len")
                                .selected_text(part.kind.show_length(part.length))
                                .width(70.0)
                                .show_ui(ui, |ui| {
                                    for &l in part.kind.lengths() {
                                        let shown = part.kind.show_length(l);
                                        ui.selectable_value(&mut part.length, l, shown);
                                    }
                                });
                            ui.add(
                                crate::units::len(&mut part.length)
                                    .speed(0.5)
                                    .range(1.0..=3000.0),
                            );
                        });
                        ui.end_row();
                    }
                    ui.label(tr("Detail"));
                    form_choice(ui, part.kind, &mut part.form);
                    ui.end_row();
                    ui.label(tr("Where"));
                    ui.vertical(|ui| match &d.hole {
                        Some(h) => {
                            ui.radio_value(
                                &mut d.in_hole,
                                true,
                                tf!(
                                    "in the picked hole ({})",
                                    crate::i18n::tr_lead(&h.spec.name())
                                ),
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
                ui.strong(d.part.name());
                let made = d.part.fits();
                if !made {
                    let red = egui::Color32::LIGHT_RED;
                    ui.colored_label(red, tr("too short for this part"));
                }
                ui.horizontal_wrapped(|ui| {
                    let button = egui::Button::new(tr("Insert"));
                    if ui.add_enabled(made, button).clicked() {
                        insert = true;
                    }
                    if ui.button(tr("Cancel")).clicked() {
                        cancel = true;
                    }
                });
            });
        // another part or size: the length it wants
        if kind != d.part.kind {
            d.take_kind(kind);
        } else if (d.part.kind, d.part.size.clone()) != before && kind.has_length() {
            if let Some(l) = d.length_for_hole() {
                d.part.length = l;
            }
        }
        if !d.part.kind.has_thread() && d.part.form == Form::Threaded {
            d.part.form = Form::Shaped;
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
            d.take_kind(kind);
            d.all = true;
            self.insert_standard_part(&d);
            // the hole stays picked for the next part
            self.selected_face = self.demo_face;
        }
    }

    /// Adds the window's part where it says, one body per hole, as one undo step.
    fn insert_standard_part(&mut self, d: &StandardPartDialog) {
        let part = d.part.clone();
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
                    .map(|n| crate::fastener::seat_in(part.kind, &part.size, n, &h.spec, h.depth))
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
