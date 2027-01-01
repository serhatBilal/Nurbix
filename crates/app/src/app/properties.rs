//! Parts of the Properties panel: the mates of a body, its material and what it measures.

use super::*;
use crate::units;

/// Common materials as (name, density in g/mm³): with the model in millimetres the mass
/// comes out in grams.
const INNER_HELP: &str = "it holds within the component: edit that in place to change it, or make it flexible to move what is mated";

const MATERIALS: [(&str, f64); 7] = [
    ("Steel", 7.85e-3),
    ("Stainless steel", 8.0e-3),
    ("Aluminium", 2.70e-3),
    ("Copper", 8.96e-3),
    ("Brass", 8.5e-3),
    ("Titanium", 4.51e-3),
    ("ABS plastic", 1.04e-3),
];

/// The density bodies start with: a mark that no material was chosen (no material is a
/// kilogram per cubic centimetre), not a weight to show.
pub(crate) const UNSET: f64 = crate::model::NO_MATERIAL;

/// The preset whose density matches, else "Custom" ("Not set" for a body fresh made).
pub(crate) fn material_name(density: f64) -> &'static str {
    if density == UNSET {
        return "Not set";
    }
    MATERIALS
        .iter()
        .find(|(_, d)| (d - density).abs() <= 1e-9 * d.max(1.0) + 1e-12)
        .map_or("Custom", |(n, _)| n)
}

impl NurbixApp {
    /// The mates of body `id`: what each holds, its limits, couplings and motion.
    pub(super) fn mates_ui(&mut self, ui: &mut egui::Ui, id: u64) {
        let mated = self
            .bodies
            .iter()
            .any(|b| b.id == id && !b.mates.is_empty());
        if !mated || !crate::ui::section(ui, tr("Mates")) {
            return;
        }
        if let Some(why) = mate_problem(&self.bodies, id) {
            ui.colored_label(
                egui::Color32::LIGHT_RED,
                tf!("Mate problem: {}", crate::i18n::tr_said(why)),
            );
        }
        let mut stop_motion = false;
        let mut released = None;
        let mut study = None;
        let count = self
            .bodies
            .iter()
            .find(|b| b.id == id)
            .map_or(0, |b| b.mates.len());
        // the mates others can follow: (body, mate, kind, value)
        let leaders: Vec<(u64, usize, MateKind, f64)> = self
            .bodies
            .iter()
            .flat_map(|b| {
                b.mates
                    .iter()
                    .enumerate()
                    .filter(|(_, m)| {
                        let k = m.kind;
                        matches!(k, MateKind::Slider | MateKind::Revolute | MateKind::Path)
                    })
                    .map(move |(k, m)| (b.id, k, m.kind, m.held_gap()))
            })
            .collect();
        let at = self.bodies.iter().position(|b| b.id == id);
        let lost: Vec<bool> = (0..count)
            .map(|k| at.is_some_and(|i| crate::ties::lost(&self.bodies, &self.cache, i, k)))
            .collect();
        // (what the bodies mated to are called, and how much larger than drawn they are)
        let others: Vec<(String, f64)> = at.map_or_else(Vec::new, |i| {
            let of = |m: &crate::model::Mate| {
                let to = self.bodies.iter().find(|b| b.id == m.to);
                to.map_or((m.to.to_string(), 1.0), |b| {
                    (b.name.clone(), b.world_xform().s)
                })
            };
            self.bodies[i].mates.iter().map(of).collect()
        });
        // (what holds within a component that is closed and not flexible is its part's)
        let inner: Vec<bool> = at.map_or_else(Vec::new, |i| {
            let b = &self.bodies[i];
            let within = |m| crate::model::within_one(&self.bodies, b, m);
            b.mates.iter().map(within).collect()
        });
        for mi in 0..count {
            let Some(m) = self
                .bodies
                .iter_mut()
                .find(|b| b.id == id)
                .and_then(|b| b.mates.get_mut(mi))
            else {
                break;
            };
            if inner[mi] {
                let what = tf!("Mated to {} ({})", others[mi].0, tr(m.kind.label()));
                ui.weak(what).on_hover_text(tr(INNER_HELP));
                continue;
            }
            let before = (m.gap, m.twist, m.limits, m.along, m.follow.clone());
            let alone = count == 1;
            let face = m.kind == MateKind::Face;
            let angle = m.kind == MateKind::Angle;
            let slider = m.kind == MateKind::Slider;
            let path = m.kind == MateKind::Path;
            // (midway between two faces there is no radius to tell)
            let middle = m.on.iter().any(|t| t.faces.len() == 2);
            let hinge = m.kind == MateKind::Revolute;
            // a coupled mate's value is set by the mate it follows
            let coupled = m.follow.as_ref().is_some_and(|f| !f.sets_along(m.kind));
            ui.horizontal_wrapped(|ui| {
                ui.label(tf!("Mated to {} ({})", others[mi].0, tr(m.kind.label())));
                if ui
                    .small_button("×")
                    .on_hover_text(tr("release this mate"))
                    .clicked()
                {
                    released = Some(mi);
                }
            });
            if lost[mi] {
                ui.colored_label(
                    crate::ui::palette(ui.ctx()).warn,
                    tr("What it was made on is not there any more: it holds by where that was. Make the mate anew."),
                );
            }
            // what the mate holds as a number, if any
            let value = match m.kind {
                MateKind::Face => Some("Mate gap"),
                MateKind::Axis => Some("Axis offset"),
                MateKind::Angle => Some("Face angle"),
                MateKind::Slider => Some("Slide"),
                MateKind::Flush => Some("Offset"),
                MateKind::Tangent
                | MateKind::TangentPlane
                | MateKind::PointPlane
                | MateKind::PlanePoint => Some(if middle { "Offset" } else { "Radius" }),
                MateKind::TangentAxis => Some("Axis offset"),
                MateKind::Revolute => Some("Turn"),
                MateKind::Path => Some("Along path"),
                MateKind::Parallel
                | MateKind::Perpendicular
                | MateKind::Ball
                | MateKind::PointLine
                | MateKind::LinePoint
                | MateKind::Cam
                | MateKind::CamFlat => None,
            };
            let Some(value) = value else {
                continue;
            };
            ui.horizontal_wrapped(|ui| {
                ui.label(tr(value));
                let turn = angle || hinge;
                let drag = if turn {
                        egui::DragValue::new(&mut m.gap)
                    } else {
                        units::len(&mut m.gap)
                    };
                    let drag = drag.speed(if turn { 0.5 } else { 0.05 });
                let drag = if angle {
                    drag.range(0.0..=180.0).suffix("°")
                } else if hinge {
                    drag.suffix("°")
                } else {
                    drag
                };
                ui.add_enabled(!coupled, drag)
                    .on_hover_text(if hinge {
                        tr("turn about the anchor axis, relative to the anchor (all the way round)")
                    } else if angle {
                        tr("angle between the two face normals (180° = faces looking at each other, 0° = same direction)")
                    } else if face {
                        tr("distance left between the mated faces (negative sinks into the anchor)")
                    } else if slider {
                        tr("position along the anchor axis, from the anchor's axis point")
                    } else if path {
                        tr("how far along the path the body is, from where that begins")
                    } else if matches!(m.kind, MateKind::Axis | MateKind::TangentAxis) {
                        tr("distance between the two parallel axes")
                    } else if middle {
                        tr("how far off the middle it stands")
                    } else if m.kind == MateKind::Flush {
                        tr("how far the face stands above the anchor face's plane")
                    } else {
                        tr("the radius of the cylinder lying on the face")
                    });
            });
            if slider && alone {
                let mut t = m.twist.unwrap_or(0.0);
                ui.horizontal_wrapped(|ui| {
                    ui.label(tr("Slider turn"));
                    ui.add(egui::DragValue::new(&mut t).speed(0.5).suffix("°"))
                        .on_hover_text(tr(
                            "turn about the axis, relative to the anchor (held while sliding)",
                        ));
                });
                m.twist = Some(t);
            } else if face && alone {
                if let Some(t) = m.twist.as_mut() {
                    ui.horizontal_wrapped(|ui| {
                        ui.label(tr("Mate twist"));
                        ui.add(egui::DragValue::new(t).speed(0.5).suffix("°"))
                            .on_hover_text(tr(
                                "turn about the face normal, relative to the anchor",
                            ));
                    });
                }
            } else if m.kind == MateKind::Axis && alone && m.gap != 0.0 {
                let mut t = m.twist.unwrap_or(0.0);
                ui.horizontal_wrapped(|ui| {
                    ui.label(tr("Offset angle"));
                    ui.add(egui::DragValue::new(&mut t).speed(0.5).suffix("°"))
                        .on_hover_text(tr("direction of the offset around the anchor axis"));
                });
                m.twist = Some(t);
            }
            if let Some(t) = m.track.clone().filter(|_| path) {
                let long = t.long * others[mi].1;
                ui.horizontal_wrapped(|ui| {
                    let mut turns = m.twist.is_some();
                    if ui
                        .checkbox(&mut turns, tr("Turns with the path"))
                        .on_hover_text(tr("the body looks along the path wherever it is; otherwise it only shifts"))
                        .changed()
                    {
                        m.twist = turns.then_some(0.0);
                    }
                    if let Some(t) = m.twist.as_mut().filter(|_| alone) {
                        ui.add(egui::DragValue::new(t).speed(0.5).suffix("°"))
                            .on_hover_text(tr("turn about the path"));
                    }
                });
                ui.weak(tf!("the path is {} long", units::length(long)));
                // (past the ends there is no path)
                m.gap = match t.closed {
                    true => m.gap,
                    false => m.gap.clamp(0.0, long),
                };
            }
            if hinge && alone {
                ui.horizontal_wrapped(|ui| {
                    ui.label(tr("Along axis"));
                    ui.add_enabled(
                        !m.follow.as_ref().is_some_and(|f| f.sets_along(m.kind)),
                        units::len(&mut m.along).speed(0.05),
                    )
                    .on_hover_text(tr(
                        "position along the anchor axis, from the anchor's axis point",
                    ));
                });
            }
            if slider || angle || hinge || path {
                let mut on = m.limits.is_some();
                let unit = if angle || hinge { "°" } else { "" };
                let speed = if angle || hinge { 0.5 } else { 0.05 };
                ui.horizontal_wrapped(|ui| {
                    if ui
                        .checkbox(&mut on, tr("Limits"))
                        .on_hover_text(if angle {
                            tr("hold the angle within a range")
                        } else {
                            tr("hold the slide within a range")
                        })
                        .changed()
                    {
                        m.limits = on.then(|| {
                            if angle {
                                [(m.gap - 30.0).max(0.0), (m.gap + 30.0).min(180.0)]
                            } else if hinge {
                                [m.gap, m.gap + 360.0]
                            } else {
                                [m.gap - 10.0, m.gap + 10.0]
                            }
                        });
                    }
                    if let Some(l) = m.limits.as_mut() {
                        ui.add(
                            (if unit.is_empty() {
                                units::len(&mut l[0])
                            } else {
                                egui::DragValue::new(&mut l[0])
                            })
                            .speed(speed)
                            .prefix(tr("min "))
                            .suffix(unit),
                        );
                        ui.add(
                            (if unit.is_empty() {
                                units::len(&mut l[1])
                            } else {
                                egui::DragValue::new(&mut l[1])
                            })
                            .speed(speed)
                            .prefix(tr("max "))
                            .suffix(unit),
                        );
                        if angle {
                            *l = l.map(|v| v.clamp(0.0, 180.0));
                        }
                        if l[0] > l[1] {
                            l.swap(0, 1);
                        }
                    }
                });
                if let Some([lo, hi]) = m.limits {
                    m.gap = m.gap.clamp(lo, hi);
                    let mut moving = self.mate_motion.is_some_and(|(b, ..)| b == id);
                    if ui
                        .checkbox(&mut moving, tr("Move between limits"))
                        .on_hover_text(tr(
                            "run the mate back and forth between its limits (view only)",
                        ))
                        .changed()
                    {
                        self.mate_motion = moving.then(|| {
                            // start where it stands: the phase whose position is the gap
                            let x = if hi > lo {
                                (m.gap - lo) / (hi - lo)
                            } else {
                                0.0
                            };
                            let phase = (1.0 - 2.0 * x).clamp(-1.0f64, 1.0).acos();
                            let now = ui.ctx().input(|i| i.time);
                            (id, now - phase / std::f64::consts::TAU * MATE_PERIOD, m.gap)
                        });
                        if !moving {
                            stop_motion = true;
                        }
                    }
                    ui.horizontal_wrapped(|ui| {
                        if ui
                            .button(tr("Motion study"))
                            .on_hover_text(tr(
                                "drive the mate from limit to limit in steps: overlaps of the \
                                 visible bodies at each step, and the paths of their middles",
                            ))
                            .clicked()
                        {
                            study = Some(mi);
                        }
                        ui.add(
                            egui::DragValue::new(&mut self.motion_steps)
                                .range(2..=500)
                                .suffix(tr(" steps")),
                        );
                    });
                }
            }
            if slider || hinge || path {
                coupling_ui(ui, mi, (id, m), &leaders);
            }
            if (m.gap, m.twist, m.limits, m.along, m.follow.clone()) != before
                && self.mate_motion.is_none()
            {
                self.edit_started = true;
                self.upload_pending = true;
            }
        }
        if let Some(mi) = released {
            if let Some(b) = self.bodies.iter_mut().find(|b| b.id == id) {
                b.mates.remove(mi);
            }
            // (the drawing's other positions go by the mates' places)
            for s in &mut self.settings.drawing.sheets {
                s.others.retain(|o| (o.body, o.mate) != (id, mi));
                let later = |o: &&mut nurbix_mesh::drawing::Other| o.body == id && o.mate > mi;
                s.others.iter_mut().filter(later).for_each(|o| o.mate -= 1);
            }
            self.edit_started = true;
            self.upload_pending = true;
        }
        if stop_motion {
            self.stop_mate_motion();
        }
        if let Some(mi) = study {
            self.run_motion_study(id, mi);
        }
    }

    /// Material, mass and measures of body `id`.
    pub(super) fn measurements_ui(&mut self, ui: &mut egui::Ui, id: u64) {
        let Some(built) = self.cache.get(id).cloned() else {
            return;
        };
        let Some((k, wx, before)) = self
            .bodies
            .iter()
            .find(|b| b.id == id)
            .map(|b| (b.xf.s, b.world_xform(), b.density))
        else {
            return;
        };
        if let Some(part) = built.part.as_ref().filter(|p| p.is_wire()) {
            // (curves weigh nothing and hold nothing)
            if crate::ui::section(ui, tr("Measurements")) {
                crate::ui::rows(ui, "measures", |ui| {
                    ui.label(tr("Curves"));
                    ui.label(part.wires.len().to_string());
                    ui.end_row();
                    ui.label(tr("Total length"));
                    let long = nurbix_brep::wire::length(&part.wires) * k;
                    ui.add(egui::Label::new(units::length(long)).selectable(true));
                    ui.end_row();
                });
            }
            return;
        }
        let mut density = before;
        if crate::ui::section(ui, tr("Material")) {
            crate::ui::rows(ui, "material", |ui| {
                ui.label(tr("Material"));
                let current = material_name(density);
                egui::ComboBox::from_id_salt("material")
                    .selected_text(tr(current))
                    .show_ui(ui, |ui| {
                        for (name, d) in MATERIALS {
                            if ui.selectable_label(name == current, tr(name)).clicked() {
                                density = d;
                            }
                        }
                    });
                ui.end_row();
                // (kept in g/mm³, shown as tables give it)
                if density != UNSET {
                    ui.label(tr("Density"));
                    let mut shown = density * 1e3;
                    if ui
                        .add(
                            egui::DragValue::new(&mut shown)
                                .speed(0.01)
                                .range(0.0..=1e4)
                                .suffix(" g/cm³"),
                        )
                        .changed()
                    {
                        density = shown * 1e-3;
                    }
                    ui.end_row();
                }
            });
            if density != before {
                if let Some(b) = self.bodies.iter_mut().find(|b| b.id == id) {
                    b.density = density;
                }
                self.edit_started = true;
            }
        }
        if !crate::ui::section(ui, tr("Measurements")) {
            return;
        }
        let ctx = ui.ctx().clone();
        let (m, exact) = built.measures_soon(move || ctx.request_repaint());
        // (until the surfaces are measured, the triangles' word, marked as near)
        let near = |t: String| if exact { t } else { format!("≈ {t}") };
        // (a surface with a border holds nothing)
        let holds = !built.part.as_ref().is_some_and(|p| p.is_sheet());
        let weighed = density != UNSET && holds;
        let mass = m.volume * k * k * k * density;
        let size = (built.bounds.1 - built.bounds.0) * k;
        let of_mass = |x: f64| x * k.powi(5) * density;
        crate::ui::rows(ui, "measures", |ui| {
            let mut row = |name: &str, value: String, hint: &str| {
                ui.label(tr(name));
                let r = ui.add(egui::Label::new(value).selectable(true));
                if !hint.is_empty() {
                    r.on_hover_text(tr(hint));
                }
                ui.end_row();
            };
            row(
                "Size",
                format!(
                    "{} × {} × {} {}",
                    units::place(size.x),
                    units::place(size.y),
                    units::place(size.z),
                    units::name()
                ),
                "",
            );
            if holds {
                row("Volume", near(units::volume(m.volume * k * k * k)), "");
            }
            row("Area", near(units::area(m.area * k * k)), "");
            if !holds {
                return;
            }
            row(
                "Mass",
                if weighed {
                    near(units::mass(mass))
                } else {
                    tr("choose a material").to_string()
                },
                "",
            );
            if let Some(c) = m.centroid {
                let w = wx.point(c);
                row(
                    "Centre of mass",
                    format!(
                        "{}, {}, {}",
                        units::place(w.x),
                        units::place(w.y),
                        units::place(w.z)
                    ),
                    "",
                );
            }
        });
        // moments are for few: folded away until asked for
        if let (true, Some(p), Some(t)) = (weighed, m.moments, m.inertia) {
            egui::CollapsingHeader::new(tr("Moments of inertia"))
                .id_salt("moments")
                .show(ui, |ui| {
                    // I_world = R I Rᵀ (the rotation of the body's placement)
                    let r = wx.r;
                    let mut w = [[0.0f64; 3]; 3];
                    for (i, row) in w.iter_mut().enumerate() {
                        for (j, e) in row.iter_mut().enumerate() {
                            for a in 0..3 {
                                for c in 0..3 {
                                    *e += r[i][a] * t[a][c] * r[j][c];
                                }
                            }
                        }
                    }
                    let largest = p[2].abs();
                    let show = |x: f64| {
                        // (what rounding left of a nought is a nought)
                        let x = if x.abs() < 1e-9 * largest { 0.0 } else { x };
                        near(units::inertia(of_mass(x)))
                    };
                    crate::ui::rows(ui, "moments", |ui| {
                        for (name, x) in [
                            ("I₁", p[0]),
                            ("I₂", p[1]),
                            ("I₃", p[2]),
                            ("Ixx", w[0][0]),
                            ("Iyy", w[1][1]),
                            ("Izz", w[2][2]),
                            ("Ixy", w[0][1]),
                            ("Ixz", w[0][2]),
                            ("Iyz", w[1][2]),
                        ] {
                            ui.label(name).on_hover_text(if name.len() > 4 {
                                tr("principal moments about the centre of mass")
                            } else {
                                tr("inertia tensor about the centre of mass, world axes")
                            });
                            ui.add(egui::Label::new(show(x)).selectable(true));
                            ui.end_row();
                        }
                    });
                });
        }
        ui.weak(tf!("Triangles {}", built.mesh.triangles.len()));
        if let Some(e) = &built.note {
            ui.colored_label(Color32::from_rgb(230, 160, 60), crate::i18n::tr_said(e));
        }
        if built.failed_faces > 0 {
            ui.colored_label(
                Color32::from_rgb(230, 160, 60),
                tf!("{} faces could not be meshed", built.failed_faces),
            );
        }
    }
}
