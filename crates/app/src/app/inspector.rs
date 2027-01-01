//! The side panel's Properties page: the selected body's values, place and measures.

use super::*;

/// The values of Properties that are counts and factors, not lengths.
const PLAIN: [&str; 22] = [
    "Bays across",
    "Bays deep",
    "Levels",
    "Panels",
    "Factor",
    "Factor X",
    "Factor Y",
    "Factor Z",
    "Ribs",
    "Count",
    "Count 2",
    "Turns",
    "End scale",
    "Bulge",
    "Tension 1",
    "Tension 2",
    "Teeth",
    "Teeth of the other",
    "Threads",
    "Threads of the worm",
    "Profile shift",
    "Module",
];

/// The choice of continuity as a row of buttons; whether it was changed.
fn continuity_row(ui: &mut egui::Ui, c: &mut nurbix_brep::continuity::Continuity) -> bool {
    use nurbix_brep::continuity::Continuity as C;
    let was = *c;
    ui.horizontal(|ui| {
        for (name, v) in [("G0", C::G0), ("G1", C::G1), ("G2", C::G2), ("G3", C::G3)] {
            ui.radio_value(c, v, name);
        }
    });
    *c != was
}

impl NurbixApp {
    /// The right side panel: Properties (or the sketch's page) and a tab for each tool open.
    /// Folded away it comes out for a tool.
    pub(super) fn side_panel(&mut self, ui: &mut egui::Ui) {
        use crate::ui::{dock, icons::Icon};
        let tools = dock::begin(ui.ctx());
        let mut open = self.props_open || tools || self.sketch.is_some();
        let was = open;
        egui::Panel::right("props")
            .default_size(310.0)
            .size_range(240.0..=640.0)
            .show_collapsible(ui, &mut open, |ui| match &mut self.sketch {
                Some(sk) => dock::panel(ui, tr("Sketch"), Icon::Sketch, |ui| sk.side_panel(ui)),
                None => dock::panel(ui, tr("Properties"), Icon::Parameters, |ui| {
                    let out = egui::ScrollArea::vertical()
                        .auto_shrink([false, false])
                        .show(ui, |ui| self.properties_ui(ui));
                    dock::report_overflow(
                        tr("Properties"),
                        out.content_size.x - out.inner_rect.width(),
                    );
                }),
            });
        if was != open {
            self.props_open = open;
        }
    }

    pub(super) fn properties_ui(&mut self, ui: &mut egui::Ui) {
        let Some(id) = self.selected else {
            ui.weak(tr("Select a body."));
            return;
        };
        let rev = self.rev();
        let Some(idx) = self.bodies.iter().position(|b| b.id == id) else {
            return;
        };
        let mut edit = false;
        let mut open_sketch = false;
        let mut open_pattern = false;
        let mut open_tool: Option<usize> = None;
        let mut geom_changed = false;
        let mut open_net = false;
        let mut open_cage = false;
        let mut open_own = false;
        let mut open_walls = false;
        let mut open_bends = false;
        let mut open_punch = false;
        let mut open_lofted = false;
        let mut open_infill = false;
        let mut open_frame = false;
        let mut open_skeleton = false;
        let (mut open_pipes, mut count_pipes) = (false, false);
        let (mut open_hose, mut count_hose) = (false, false);
        let (mut open_harness, mut count_harness, mut open_board) = (false, false, false);
        let mut open_fitting = false;
        let mut count_welds = false;
        let mut open_cutting = false;
        let mut count_members = false;
        let mut told: Option<String> = None;
        let mut look_changed = false;
        let mut paint = false;

        let mut track = |r: &egui::Response, flag: &mut bool| {
            if r.drag_started() || (r.changed() && !r.dragged()) {
                edit = true;
            }
            if r.changed() {
                *flag = true;
            }
        };

        // a face picked on the body, to extrude to
        let picked = self.selected_face.filter(|(x, _)| *x == id);
        let picked =
            picked.and_then(|(x, f)| crate::seat::face_ref(self.cache.get(x)?.part.as_ref()?, f));
        let b = &mut self.bodies[idx];
        let top = crate::params::line_len(&b.geom) as u32 - 1;
        let r = ui.text_edit_singleline(&mut b.name);
        track(&r, &mut look_changed);
        ui.horizontal_wrapped(|ui| {
            ui.label(tr("Color"));
            // (drawn on a copy: the button rounds what it shows)
            let mut color = b.color;
            let r = ui.color_edit_button_rgb(&mut color);
            if r.changed() {
                b.color = color;
            }
            track(&r, &mut look_changed);
            let r = ui.small_button(tr("Paint and finish…"));
            paint |= r.clicked();
        });

        let params_open = crate::ui::section(ui, tr("Parameters"));
        // values driven by expressions of the parameters (Edit ▸ Parameters): by their place in
        // the body's geometry and their name; a right click binds or frees one
        let body_id = b.id;
        let bind = BindCtx {
            body: body_id,
            bound: self
                .settings
                .bindings
                .iter()
                .filter(|x| x.body == body_id)
                .map(|x| ((x.at.clone(), x.field.clone()), x.expr.clone()))
                .collect(),
            vars: &self.param_values,
        };
        let mut binds = BindRequests::default();
        let top_at = crate::params::top(&b.geom);
        let round_at = crate::params::round_places(&b.geom);
        let tool_at = crate::params::sketch_tool_places(&b.geom);
        // a standard part named after itself keeps the name of what it becomes
        let part_name = match &b.geom {
            Geometry::Fastener(f) => Some(f.name()),
            Geometry::Element(e) => Some(e.name()),
            _ => None,
        };
        let mut part_resized = false;
        if params_open {
            egui::Grid::new("params").num_columns(2).show(ui, |ui| {
            // values are held to the range only when edited: shown, a value outside it (a
            // sweep's rise of 0, a downward extrusion) used to be clamped and the body rebuilt
            let mut dv =
                |ui: &mut egui::Ui, label: &str, v: &mut f64, min: f64, flag: &mut bool| {
                    ui.label(tr(label));
                    let now = *v;
                    // (angles and counts go by their own numbers)
                    let plain = label.contains('°') || PLAIN.contains(&label);
                    let drag = if plain {
                        egui::DragValue::new(v)
                    } else {
                        crate::units::len(v)
                    };
                    let drag = drag
                        .speed(0.05)
                        .range(min..=1e6)
                        .clamp_existing_to_range(false);
                    let r = bindable(ui, now, drag, (&top_at, label), &bind, &mut binds);
                    track(&r, flag);
                    ui.end_row();
                };
            match &mut b.geom {
                Geometry::Box { sx, sy, sz } => {
                    dv(ui, "Length X", sx, 1e-3, &mut geom_changed);
                    dv(ui, "Length Y", sy, 1e-3, &mut geom_changed);
                    dv(ui, "Length Z", sz, 1e-3, &mut geom_changed);
                }
                Geometry::Cylinder { r, h } | Geometry::Cone { r, h } => {
                    dv(ui, "Radius", r, 1e-3, &mut geom_changed);
                    dv(ui, "Height", h, 1e-3, &mut geom_changed);
                }
                Geometry::Sphere { r } => dv(ui, "Radius", r, 1e-3, &mut geom_changed),
                Geometry::Torus { major, minor } => {
                    dv(ui, "Major radius", major, 1e-3, &mut geom_changed);
                    dv(ui, "Minor radius", minor, 1e-3, &mut geom_changed);
                }
                Geometry::Mesh(m) => {
                    ui.label(tr("Triangles"));
                    ui.label(m.triangles.len().to_string());
                    ui.end_row();
                }
                Geometry::Shell { thickness, .. } => {
                    dv(ui, "Wall", thickness, 1e-4, &mut geom_changed);
                }
                Geometry::FaceEdit { edit, .. } => match edit {
                    crate::model::FaceEdit::Offset { d, .. } => {
                        dv(ui, "Distance", d, f64::MIN, &mut geom_changed);
                    }
                    crate::model::FaceEdit::Draft { angle, .. } => {
                        dv(ui, "Draft (°)", angle, -89.0, &mut geom_changed);
                    }
                    edit @ crate::model::FaceEdit::Scale { .. } => {
                        for (name, by) in edit.values_mut() {
                            dv(ui, name, by, 1e-4, &mut geom_changed);
                        }
                    }
                    crate::model::FaceEdit::Flex(f) => {
                        for (name, by) in f.values_mut() {
                            let least = match name {
                                "Angle (°)" | "Start" => f64::MIN,
                                _ => 1e-4,
                            };
                            dv(ui, name, by, least, &mut geom_changed);
                        }
                    }
                    crate::model::FaceEdit::EdgeWalls { edges, how } => {
                        geom_changed |= super::bends::wall_rows(ui, how);
                        ui.label(tr("Edges"));
                        open_bends |= ui.button(tf!("{} chosen…", edges.len())).clicked();
                        ui.end_row();
                    }
                    crate::model::FaceEdit::Bent { how, .. } => {
                        geom_changed |= super::bends::bent_rows(ui, how, 1.0);
                        ui.label("");
                        open_bends |= ui.button(tr("Show while changing…")).clicked();
                        ui.end_row();
                    }
                    crate::model::FaceEdit::Tabs { how, .. } => {
                        geom_changed |= super::bends::tab_rows(ui, how);
                    }
                    crate::model::FaceEdit::Formed { how, .. } => {
                        ui.label(tr("Form"));
                        ui.label(tr(super::punch::kind_name(how.kind)));
                        ui.end_row();
                        geom_changed |= super::punch::form_rows(ui, how);
                        ui.label("");
                        open_punch |= ui.button(tr("Show while changing…")).clicked();
                        ui.end_row();
                    }
                    crate::model::FaceEdit::Slots { room, .. } => {
                        dv(ui, "Room round a tab", room, 0.0, &mut geom_changed);
                    }
                    crate::model::FaceEdit::ToSheet { bends, how, .. } => {
                        geom_changed |= super::walls::values(ui, how);
                        ui.label(tr("Bends"));
                        if ui.button(tf!("{} chosen…", bends.len())).clicked() {
                            open_walls = true;
                        }
                        ui.end_row();
                    }
                    crate::model::FaceEdit::Thicken { d } => {
                        dv(ui, "Thickness", d, f64::MIN, &mut geom_changed);
                    }
                    crate::model::FaceEdit::Extend { d, .. } => {
                        dv(ui, "Distance", d, 1e-4, &mut geom_changed);
                    }
                    crate::model::FaceEdit::Trim { inside, .. } => {
                        ui.label(tr("Keep the other side"));
                        geom_changed |= ui.checkbox(inside, "").changed();
                        ui.end_row();
                    }
                    crate::model::FaceEdit::Match {
                        continuity,
                        keep_far,
                        ..
                    } => {
                        ui.label(tr("Continuity"));
                        geom_changed |= continuity_row(ui, continuity);
                        ui.end_row();
                        ui.label(tr("Keep the opposite side and its continuity"));
                        geom_changed |= ui.checkbox(keep_far, "").changed();
                        ui.end_row();
                    }
                    crate::model::FaceEdit::Sculpt { shaping, .. } => {
                        ui.label(tr("Points moved"));
                        ui.label(shaping.moves.len().to_string());
                        ui.end_row();
                        ui.label("");
                        open_net |= ui.button(tr("Edit control points…")).clicked();
                        ui.end_row();
                    }
                    crate::model::FaceEdit::Placed(p) => {
                        ui.label(tr("Own feature"));
                        ui.label(&p.feature.name);
                        ui.end_row();
                        let mut values = p.values.clone();
                        for (n, v) in &mut values {
                            dv(ui, n, v, f64::MIN, &mut geom_changed);
                        }
                        if values != p.values {
                            Arc::make_mut(p).values = values;
                        }
                        ui.label("");
                        open_own |= ui.button(tr("Place, size…")).clicked();
                        ui.end_row();
                    }
                    crate::model::FaceEdit::LeftOut { .. } => {
                        ui.label(tr("Operation"));
                        ui.label(tr("Left out"));
                        ui.end_row();
                    }
                    crate::model::FaceEdit::Mirror(_) => {
                        ui.label(tr("Operation"));
                        ui.label(tr("Mirror and join"));
                        ui.end_row();
                    }
                    crate::model::FaceEdit::Move { shift, .. } => {
                        for (axis, v) in ["X", "Y", "Z"].iter().zip(shift.iter_mut()) {
                            ui.label(*axis);
                            let r = ui.add(crate::units::len(v).speed(0.05));
                            track(&r, &mut geom_changed);
                            ui.end_row();
                        }
                    }
                    crate::model::FaceEdit::Delete { .. } => {
                        ui.label(tr("Operation"));
                        ui.label(tr("Delete face"));
                        ui.end_row();
                    }
                    crate::model::FaceEdit::FullRound { other, .. } => {
                        ui.label(tr("Operation"));
                        ui.label(tr("Full round"));
                        ui.end_row();
                        ui.label("");
                        let r = ui.checkbox(other, tr("between the other two sides"));
                        geom_changed |= r.changed();
                        ui.end_row();
                    }
                    crate::model::FaceEdit::Boss { boss } => {
                        dv(ui, "Diameter", &mut boss.diameter, 1e-3, &mut geom_changed);
                        dv(ui, "Height", &mut boss.height, 1e-3, &mut geom_changed);
                        dv(ui, "Draft (°)", &mut boss.draft, 0.0, &mut geom_changed);
                        dv(ui, "Hole diameter", &mut boss.hole_diameter, 0.0, &mut geom_changed);
                        dv(ui, "Hole depth", &mut boss.hole_depth, 0.0, &mut geom_changed);
                        let mut ribs = boss.ribs as f64;
                        dv(ui, "Ribs", &mut ribs, 0.0, &mut geom_changed);
                        boss.ribs = ribs.round().clamp(0.0, 64.0) as usize;
                        dv(ui, "Rib thickness", &mut boss.rib_thickness, 1e-3, &mut geom_changed);
                        dv(ui, "Rib length", &mut boss.rib_length, 1e-3, &mut geom_changed);
                        dv(ui, "Rib offset", &mut boss.rib_offset, 0.0, &mut geom_changed);
                    }
                    crate::model::FaceEdit::Lip { lip, .. } => {
                        dv(ui, "Width", &mut lip.width, 1e-3, &mut geom_changed);
                        dv(ui, "Height", &mut lip.height, 1e-3, &mut geom_changed);
                        if lip.groove {
                            dv(ui, "Gap", &mut lip.gap, 0.0, &mut geom_changed);
                        }
                    }
                },
                Geometry::FilletCorner { size, .. } => {
                    dv(ui, "Corner radius", size, 1e-4, &mut geom_changed);
                }
                Geometry::Fillet {
                    size,
                    size_end,
                    chamfer,
                    bevel,
                    smooth,
                    ..
                } => {
                    if let Some(end) = size_end {
                        dv(ui, "End size", end, 1e-4, &mut geom_changed);
                    }
                    dv(
                        ui,
                        if *chamfer { "Distance" } else { "Radius" },
                        size,
                        1e-4,
                        &mut geom_changed,
                    );
                    if let Some(b) = bevel {
                        match b.angle {
                            true => dv(ui, "Angle (°)", &mut b.second, 1.0, &mut geom_changed),
                            false => {
                                dv(ui, "Second distance", &mut b.second, 1e-4, &mut geom_changed)
                            }
                        }
                        ui.label(tr("Faces"));
                        let r = ui.checkbox(&mut b.swap, tr("swapped"));
                        track(&r, &mut geom_changed);
                        ui.end_row();
                    }
                    if !*chamfer && size_end.is_none() {
                        ui.label(tr("Curvature"));
                        let r = ui
                            .checkbox(smooth, tr("continuous (G2)"))
                            .on_hover_text(tr(super::solids::SMOOTH));
                        track(&r, &mut geom_changed);
                        ui.end_row();
                    }
                }
                Geometry::Boolean { op, .. } => {
                    ui.label(tr("Operation"));
                    ui.label(tr(super::solids::op_name(*op)));
                    ui.end_row();
                }
                Geometry::Freeform { cage, .. } => {
                    ui.label(tr("Cage"));
                    open_cage |= ui.button(tr("Edit the cage…")).clicked();
                    ui.end_row();
                    ui.label(tr("Faces of the cage"));
                    ui.label(cage.faces.len().to_string());
                    ui.end_row();
                }
                Geometry::SheetMetal(s) => {
                    if s.base.is_none() {
                        dv(ui, "Width", &mut s.width, 1.0, &mut geom_changed);
                        dv(ui, "Length", &mut s.length, 1.0, &mut geom_changed);
                    } else {
                        ui.label(tr("Base"));
                        ui.label(tf!("sketched outline, {} edges", s.edges().len()));
                        ui.end_row();
                    }
                    dv(ui, "Thickness", &mut s.thickness, 0.1, &mut geom_changed);
                    dv(ui, "Bend radius", &mut s.radius, 0.0, &mut geom_changed);
                    dv(ui, "Corner relief", &mut s.relief, 0.0, &mut geom_changed);
                    geom_changed |= super::metal::sheet_rule_ui(ui, s);
                }
                Geometry::Thread(t) => {
                    ui.label(tr("Thread"));
                    ui.label(t.name());
                    ui.end_row();
                    dv(ui, "Length", &mut t.length, 1e-3, &mut geom_changed);
                }
                Geometry::Fastener(f) => {
                    ui.label(tr("Part"));
                    ui.label(tr(f.kind.name()));
                    ui.end_row();
                    let was = (f.size.clone(), f.form);
                    ui.label(tr("Size"));
                    super::fasteners::size_choice(ui, f.kind, &mut f.size);
                    ui.end_row();
                    ui.label(tr("Detail"));
                    super::fasteners::form_choice(ui, f.kind, &mut f.form);
                    ui.end_row();
                    part_resized |= (f.size.clone(), f.form) != was;
                    if f.kind.has_length() {
                        dv(ui, "Length", &mut f.length, 1.0, &mut geom_changed);
                    }
                }
                Geometry::Element(e) => {
                    if let Some((size, all)) = e.sizes() {
                        ui.label(tr("Size"));
                        let was = size.clone();
                        egui::ComboBox::from_id_salt("element_size")
                            .selected_text(was.clone())
                            .show_ui(ui, |ui| {
                                for s in all {
                                    ui.selectable_value(size, s.clone(), s);
                                }
                            });
                        ui.end_row();
                        part_resized |= *size != was;
                    }
                    for (label, v, of) in e.values() {
                        use crate::element::Of;
                        let least = match of {
                            Of::Long(l) | Of::Count(l) | Of::Degrees(l, _) => l,
                            Of::Any | Of::Shift => f64::MIN,
                        };
                        if let Of::Count(_) = of {
                            // (dragged through fractions: the part is made of whole teeth)
                            let was = *v;
                            dv(ui, label, v, least, &mut geom_changed);
                            if *v != was {
                                *v = v.round();
                            }
                        } else {
                            dv(ui, label, v, least, &mut geom_changed);
                        }
                    }
                    for (label, on) in e.flags() {
                        ui.label(tr(label));
                        part_resized |= ui.checkbox(on, "").changed();
                        ui.end_row();
                    }
                }
                Geometry::Linked { make, .. } => {
                    use crate::derived::Make as M;
                    ui.label(tr("Operation"));
                    ui.label(tr(make.label()));
                    ui.end_row();
                    match make {
                        M::Offset { d } => dv(ui, "Distance", d, f64::MIN, &mut geom_changed),
                        M::Fill { bulge, .. } => {
                            dv(ui, "Bulge", bulge, -2.0, &mut geom_changed);
                        }
                        M::Blend { ends, ring, .. } => {
                            ui.label(tr("All round the closed borders"));
                            geom_changed |= ui.checkbox(ring, "").changed();
                            ui.end_row();
                            for ((c, tension), (at, name)) in ends.iter_mut().zip([
                                ("At edge 1", "Tension 1"),
                                ("At edge 2", "Tension 2"),
                            ]) {
                                ui.label(tr(at));
                                geom_changed |= continuity_row(ui, c);
                                ui.end_row();
                                dv(ui, name, tension, 0.05, &mut geom_changed);
                            }
                        }
                        M::Mold { margin, at, .. } => {
                            dv(ui, "Block margin", margin, 1e-3, &mut geom_changed);
                            match at {
                                Some(at) => {
                                    dv(ui, "Parting plane at", at, f64::MIN, &mut geom_changed);
                                }
                                None => {
                                    ui.label(tr("Parting plane at"));
                                    ui.label(tr("the top of the part"));
                                    ui.end_row();
                                }
                            }
                        }
                        M::Loft { how, .. } => {
                            ui.label(tr("Side faces"));
                            ui.vertical(|ui| geom_changed |= super::loft::how_rows(ui, how, false));
                            ui.end_row();
                            for (w, name) in how
                                .square
                                .iter_mut()
                                .zip(["Weight at the first", "Weight at the last"])
                            {
                                if let (Some(w), false) = (w, how.ruled) {
                                    dv(ui, name, w, 0.05, &mut geom_changed);
                                }
                            }
                            ui.label("");
                            if ui.button(tr("Sections…")).clicked() {
                                self.loft_wanted = Some(id);
                            }
                            ui.end_row();
                        }
                        M::Lattice(how) => {
                            for (name, v) in how.values_mut() {
                                let least = if name == "Skin thickness" { 0.0 } else { 1e-3 };
                                dv(ui, name, v, least, &mut geom_changed);
                            }
                            open_infill |= super::infill::infill_rows(ui, how);
                        }
                        M::LoftedSheet { how, .. } => {
                            geom_changed |= super::lofted::lofted_rows(ui, how);
                            ui.label("");
                            open_lofted |= ui.button(tr("Outlines…")).clicked();
                            ui.end_row();
                        }
                        M::Frame(f) => {
                            for (k, g) in f.groups.iter_mut().enumerate() {
                                geom_changed |= super::framing::section_rows(
                                    ui,
                                    ("made", k),
                                    &mut g.size,
                                    &mut g.is.shape,
                                );
                            }
                            dv(ui, "Gap at the joints", &mut f.gap, 0.0, &mut geom_changed);
                            let back = &mut f.back;
                            dv(ui, "Free ends shorter by", back, 0.0, &mut geom_changed);
                            ui.label("");
                            open_frame |= ui.button(tr("Lines and joints…")).clicked();
                            ui.end_row();
                        }
                        M::Fit(f) => {
                            use crate::fittings::Fit;
                            geom_changed |= super::fitting::fit_rows(ui, f);
                            ui.label("");
                            let text = match **f {
                                Fit::Gussets { .. } => "Corners…",
                                Fit::Ends { .. } => "Ends…",
                                Fit::Weld { .. } => "Joints welded…",
                            };
                            open_fitting |= ui.button(tr(text)).clicked();
                            ui.end_row();
                        }
                        M::Pipes(p) => {
                            for (k, s) in p.sizes.iter_mut().enumerate() {
                                geom_changed |= super::pipes::size_rows(ui, ("made", k), s);
                            }
                            for (name, v) in p.values_mut() {
                                dv(ui, name, v, 0.0, &mut geom_changed);
                            }
                            ui.label("");
                            open_pipes |= ui.button(tr("Lines and openings…")).clicked();
                            ui.end_row();
                        }
                        M::Harness(h) => {
                            for (name, v) in h.values_mut() {
                                dv(ui, name, v, 0.0, &mut geom_changed);
                            }
                            ui.label("");
                            open_harness |= ui.button(tr("Connectors and wires…")).clicked();
                            ui.end_row();
                        }
                        M::Hose(h) => {
                            geom_changed |= super::hoses::size_rows(ui, "made", h);
                            let own = ["Inside diameter", "Outside diameter", "Least radius"];
                            for (name, v) in h.values_mut() {
                                if !own.contains(&name) {
                                    dv(ui, name, v, 0.0, &mut geom_changed);
                                }
                            }
                            ui.label("");
                            open_hose |= ui.button(tr("Ends and points…")).clicked();
                            ui.end_row();
                        }
                        M::Trim { ahead, other } => {
                            ui.label(tr("Keep the other side"));
                            let mut back = !*ahead;
                            geom_changed |= ui.checkbox(&mut back, "").changed();
                            *ahead = !back;
                            ui.end_row();
                            if let Some(other) = other {
                                ui.label(tr("Keep the other side of the second"));
                                let mut back = !*other;
                                geom_changed |= ui.checkbox(&mut back, "").changed();
                                *other = !back;
                                ui.end_row();
                            }
                        }
                        M::Sweep(s) => {
                            use super::sweeps::law_ui;
                            ui.label(tr("Size"));
                            ui.vertical(|ui| geom_changed |= law_ui(ui, "size", &mut s.size, 0.01));
                            ui.end_row();
                            ui.label(tr("Turn (°)"));
                            ui.vertical(|ui| geom_changed |= law_ui(ui, "turn", &mut s.turn, 1.0));
                            ui.end_row();
                            for (k, d) in s.dims.iter_mut().enumerate() {
                                ui.label(tr(&d.what));
                                ui.vertical(|ui| {
                                    geom_changed |= law_ui(ui, ("dim", k), &mut d.law, 0.1);
                                });
                                ui.end_row();
                            }
                            ui.label("");
                            if ui.button(tr("Section and path…")).clicked() {
                                self.sweep_wanted = Some(id);
                            }
                            ui.end_row();
                        }
                        M::Wires(w) => {
                            use crate::derived::Wires as W;
                            match w {
                                W::Through { points, closed, .. } => {
                                    ui.label(tr("Closed"));
                                    geom_changed |= ui.checkbox(closed, "").changed();
                                    ui.end_row();
                                    ui.label(tr("Points"));
                                    let n = points.len();
                                    if ui.button(tf!("{} points…", n)).clicked() {
                                        self.wire_wanted = Some(id);
                                    }
                                    ui.end_row();
                                }
                                W::Equation(e) => {
                                    let own = e.values.iter_mut().map(|(n, v)| (n.as_str(), v));
                                    let range = [&mut e.from, &mut e.to];
                                    let range = crate::equation::RANGE.into_iter().zip(range);
                                    // (plain numbers: what they are the formulas say)
                                    for (name, v) in own.chain(range) {
                                        ui.label(name);
                                        let now = *v;
                                        let drag = egui::DragValue::new(v).speed(0.05);
                                        let at = (&top_at[..], name);
                                        let r = bindable(ui, now, drag, at, &bind, &mut binds);
                                        track(&r, &mut geom_changed);
                                        ui.end_row();
                                    }
                                    ui.label("");
                                    if ui.button(tr("Formulas…")).clicked() {
                                        self.equation_wanted = Some(id);
                                    }
                                    ui.end_row();
                                }
                                W::Skeleton(sk) => {
                                    geom_changed |= super::framing::skeleton_rows(ui, sk);
                                    for (name, v) in sk.values_mut() {
                                        let count = super::framing::COUNTS.contains(&name);
                                        let least = if count { 1.0 } else { 0.0 };
                                        dv(ui, name, v, least, &mut geom_changed);
                                    }
                                    let path =
                                        matches!(sk, crate::skeleton::Skeleton::Path { .. });
                                    ui.label("");
                                    let text = if path { "Points…" } else { "Lines…" };
                                    open_skeleton |= ui.button(tr(text)).clicked();
                                    ui.end_row();
                                }
                                W::Project { dir, all, .. } => {
                                    ui.label(tr("Direction"));
                                    geom_changed |=
                                        super::wires::way_combo(ui, "make-way", dir);
                                    ui.end_row();
                                    ui.label(tr("Every face along the way"));
                                    geom_changed |= ui.checkbox(all, "").changed();
                                    ui.end_row();
                                }
                                W::Iso { along_u, at, .. } => {
                                    ui.label(tr("Runs"));
                                    ui.horizontal(|ui| {
                                        for (u, name) in [(true, "Along U"), (false, "Along V")] {
                                            geom_changed |=
                                                ui.radio_value(along_u, u, tr(name)).changed();
                                        }
                                    });
                                    ui.end_row();
                                    dv(ui, "Share across", at, 0.0, &mut geom_changed);
                                }
                                W::Intersect | W::Combine => {}
                            }
                        }
                        M::Sheet {
                            dir,
                            from,
                            to,
                            solid,
                            ..
                        } => {
                            ui.label(tr("Solid"));
                            geom_changed |= ui.checkbox(solid, "").changed();
                            ui.end_row();
                            ui.label(tr("Direction"));
                            geom_changed |= super::wires::way_combo(ui, "make-way", dir);
                            ui.end_row();
                            dv(ui, "From", from, f64::MIN, &mut geom_changed);
                            dv(ui, "To", to, f64::MIN, &mut geom_changed);
                        }
                        M::Knit { tol, heal, .. } => {
                            dv(ui, "Tolerance", tol, 1e-9, &mut geom_changed);
                            if let Some(holes) = heal {
                                dv(ui, "Close holes up to", holes, 0.0, &mut geom_changed);
                            }
                        }
                        M::Mirror(_) | M::Part { .. } | M::Net { .. } | M::Flat(_) => {}
                    }
                }
                Geometry::Pattern { how, .. } => {
                    use crate::pattern::PatternKind as K;
                    match &mut how.kind {
                        K::Linear {
                            step,
                            count,
                            step2,
                            count2,
                            ..
                        } => {
                            dv(ui, "Count", count, 1.0, &mut geom_changed);
                            dv(ui, "Spacing", step, -1e6, &mut geom_changed);
                            dv(ui, "Count 2", count2, 1.0, &mut geom_changed);
                            if crate::pattern::whole(*count2) > 1 {
                                dv(ui, "Spacing 2", step2, -1e6, &mut geom_changed);
                            }
                        }
                        K::Circular { count, angle, .. } => {
                            dv(ui, "Count", count, 1.0, &mut geom_changed);
                            dv(ui, "Angle (°)", angle, -360.0, &mut geom_changed);
                        }
                        K::Fill {
                            spacing,
                            margin,
                            angle,
                            ..
                        } => {
                            dv(ui, "Spacing", spacing, 1e-3, &mut geom_changed);
                            dv(ui, "Margin", margin, 0.0, &mut geom_changed);
                            dv(ui, "Angle (°)", angle, -360.0, &mut geom_changed);
                        }
                        K::Points { at, .. } => {
                            ui.label(tr("Points"));
                            ui.label(at.len().to_string());
                            ui.end_row();
                        }
                        K::Mirror { .. } => {
                            ui.label(tr("Mirror"));
                            ui.label(tr("across its plane"));
                            ui.end_row();
                        }
                        K::Path {
                            count,
                            spacing,
                            align,
                            ..
                        } => {
                            dv(ui, "Count", count, 1.0, &mut geom_changed);
                            dv(ui, "Spacing", spacing, 0.0, &mut geom_changed);
                            ui.label(tr("Turn with the edge"));
                            geom_changed |= ui.checkbox(align, "").changed();
                            ui.end_row();
                        }
                    }
                    ui.label("");
                    let change = ui.button(tr("Change the pattern…"));
                    let change = change.on_hover_text(tr(
                        "The same window it was made in: other features, places or copies left out",
                    ));
                    open_pattern = change.clicked();
                    ui.end_row();
                }
                Geometry::Sketch { data, op } => {
                    match op {
                        SketchOp::Extrude { depth } => {
                            dv(ui, "Depth", depth, 1e-3, &mut geom_changed)
                        }
                        SketchOp::Helix { pitch, turns } => {
                            dv(ui, "Pitch", pitch, 1e-3, &mut geom_changed);
                            dv(ui, "Turns", turns, 0.05, &mut geom_changed);
                        }
                        SketchOp::Sweep { twist, scale, rise } => {
                            dv(ui, "Rise", rise, -1e6, &mut geom_changed);
                            dv(ui, "Twist (°)", twist, -3600.0, &mut geom_changed);
                            dv(ui, "End scale", scale, 0.05, &mut geom_changed);
                            if !data.edge_path.is_empty() {
                                ui.label(tr("Edge path"));
                                ui.horizontal_wrapped(|ui| {
                                    ui.label(tf!(
                                        "{} points, {} corners",
                                        data.edge_path.len(),
                                        data.edge_corners.len()
                                    ));
                                    if ui.small_button(tr("clear")).clicked() {
                                        let d = Arc::make_mut(data);
                                        d.edge_path.clear();
                                        d.edge_corners.clear();
                                        geom_changed = true;
                                    }
                                });
                                ui.end_row();
                            }
                            ui.label(tr("3D path"));
                            ui.vertical(|ui| {
                                if crate::sketcher::path3_editor(ui, &mut Arc::make_mut(data).path3)
                                {
                                    geom_changed = true;
                                }
                            });
                            ui.end_row();
                        }
                        SketchOp::Draft { depth, angle } => {
                            dv(ui, "Depth", depth, 1e-3, &mut geom_changed);
                            dv(ui, "Draft (°)", angle, -60.0, &mut geom_changed);
                        }
                        SketchOp::Flat | SketchOp::Curves => {}
                        SketchOp::Roof { angle } => {
                            dv(ui, "Slope (°)", angle, 1.0, &mut geom_changed);
                            *angle = angle.min(89.0);
                        }
                        SketchOp::Pipe { radius, wall } => {
                            dv(ui, "Radius", radius, 0.01, &mut geom_changed);
                            dv(ui, "Wall", wall, 0.01, &mut geom_changed);
                        }
                        SketchOp::Weldment { section } => {
                            ui.label(tr("Section"));
                            if crate::sketcher::section_combo(ui, "prop-section", section) {
                                geom_changed = true;
                            }
                            ui.end_row();
                            // the cut list: count × length at the long edge, end cuts
                            ui.label(tr("Cut list"));
                            ui.vertical(|ui| {
                                match crate::sketch::weldment_cut_list(data, *section) {
                                    Ok((items, crowded, abuts)) => {
                                    for c in items {
                                        ui.label(format!(
                                            "{} × {:.1} mm  ({:.1}°, {:.1}°)",
                                            c.count, c.length, c.angles[0], c.angles[1]
                                        ));
                                    }
                                    if abuts > 0 {
                                        ui.weak(tf!("{} ends cut back to the member they meet", abuts));
                                    }
                                    if crowded > 0 {
                                        ui.colored_label(
                                            egui::Color32::LIGHT_RED,
                                            tf!("{} ends where three or more meet: left square, fit by hand", crowded),
                                        );
                                    }
                                }
                                Err(e) => {
                                        ui.weak(e);
                                    }
                                }
                            });
                            ui.end_row();
                        }
                        SketchOp::Rib { thickness } => {
                            dv(ui, "Thickness", thickness, 1e-3, &mut geom_changed)
                        }
                        SketchOp::Wrap { depth } => {
                            dv(ui, "Depth", depth, 1e-3, &mut geom_changed)
                        }
                        SketchOp::Shell { depth, wall, floor } => {
                            dv(ui, "Depth", depth, 1e-3, &mut geom_changed);
                            dv(ui, "Wall", wall, 0.01, &mut geom_changed);
                            dv(ui, "Floor", floor, 0.01, &mut geom_changed);
                        }
                        SketchOp::Loft {
                            depth,
                            scale,
                            twist,
                        } => {
                            dv(ui, "Depth", depth, 1e-3, &mut geom_changed);
                            dv(ui, "End scale", scale, 0.01, &mut geom_changed);
                            dv(ui, "Twist (°)", twist, 1.0, &mut geom_changed);
                        }
                        SketchOp::Revolve { axis, angle } => {
                            dv(ui, "Angle (°)", angle, 1.0, &mut geom_changed);
                            ui.label(tr("Axis"));
                            let mut a = *axis;
                            ui.horizontal_wrapped(|ui| {
                                ui.selectable_value(&mut a, nurbix_brep::ProfileAxis::X, "X");
                                ui.selectable_value(&mut a, nurbix_brep::ProfileAxis::Y, "Y");
                            });
                            if a != *axis {
                                *axis = a;
                                geom_changed = true;
                            }
                            ui.end_row();
                        }
                    }
                    ui.label(tr("Plane"));
                    ui.label(tr(data.plane.label()));
                    ui.end_row();
                    ui.label("");
                    if ui.button(tr("Edit sketch…")).clicked() {
                        open_sketch = true;
                    }
                    ui.end_row();
                }
                Geometry::Brep(p) => {
                    ui.label(tr("Faces"));
                    ui.label(p.faces.len().to_string());
                    ui.end_row();
                }
            }
        });
        }

        if part_resized {
            geom_changed = true;
            self.edit_started = true;
        }
        let now = match &b.geom {
            Geometry::Fastener(f) => Some(f.name()),
            Geometry::Element(e) => Some(e.name()),
            _ => None,
        };
        if let (Some(was), Some(now)) = (part_name, now) {
            if was == b.name && now != was {
                b.name = now;
            }
        }
        if let Geometry::Linked {
            from,
            make: crate::derived::Make::Frame(f),
        } = &b.geom
        {
            if crate::ui::section(ui, tr("Cut list")) {
                match f.known(from) {
                    Some(Ok(made)) => {
                        let density = (b.density != self::properties::UNSET).then_some(b.density);
                        let said = super::framing::cut_list_ui(ui, &made.rows, density);
                        told = (!said.is_empty()).then_some(said);
                        open_cutting = ui.button(tr("Cutting plan…")).clicked();
                    }
                    Some(Err(_)) => {}
                    None => count_members = ui.button(tr("Work it out")).clicked(),
                }
            }
        }
        if let Geometry::Linked {
            from,
            make: crate::derived::Make::Pipes(p),
        } = &b.geom
        {
            if crate::ui::section(ui, tr("Parts list")) {
                match p.known(from) {
                    Some(Ok(made)) => {
                        let said = super::pipes::parts_ui(ui, &made.rows, &p.sizes, true);
                        told = (!said.is_empty()).then_some(said).or(told);
                        for (od, n) in &made.laid.welds {
                            ui.weak(tf!("Welds round {} mm: {}", crate::expr::show(*od), n));
                        }
                    }
                    Some(Err(_)) => {}
                    None => count_pipes = ui.button(tr("Work it out")).clicked(),
                }
            }
        }
        if let Geometry::Linked {
            from,
            make: crate::derived::Make::Harness(h),
        } = &b.geom
        {
            if crate::ui::section(ui, tr("Parts list")) {
                match h.known(from) {
                    Some(Ok(made)) => {
                        let (said, board) = super::harnesses::lists_ui(ui, h, &made);
                        open_board |= board;
                        told = (!said.is_empty()).then_some(said).or(told);
                    }
                    Some(Err(_)) => {}
                    None => count_harness = ui.button(tr("Work it out")).clicked(),
                }
            }
        }
        if let Geometry::Linked {
            from,
            make: crate::derived::Make::Hose(h),
        } = &b.geom
        {
            if crate::ui::section(ui, tr("Parts list")) {
                match h.known(from) {
                    Some(Ok(made)) => {
                        let said = super::hoses::parts_ui(ui, &made.rows, true);
                        told = (!said.is_empty()).then_some(said).or(told);
                        let round = made.laid.rod.tightest().0.round();
                        let round = crate::units::length(round);
                        match made.laid.good {
                            true => ui.weak(tf!("Tightest bend: radius {}", round)),
                            false => {
                                let allowed = crate::units::length(h.radius);
                                let text = tf!(
                                    "Bent to a radius of {}, tighter than the {} it allows.",
                                    round,
                                    allowed
                                );
                                ui.colored_label(crate::ui::palette(ui.ctx()).warn, text)
                            }
                        };
                    }
                    Some(Err(_)) => {}
                    None => count_hose = ui.button(tr("Work it out")).clicked(),
                }
            }
        }
        if let Geometry::Linked {
            from,
            make: crate::derived::Make::Fit(f),
        } = &b.geom
        {
            let weld = matches!(**f, crate::fittings::Fit::Weld { .. });
            if weld && crate::ui::section(ui, tr("Seams")) {
                match f.known(from) {
                    Some(Ok(made)) => {
                        let density = (b.density != self::properties::UNSET).then_some(b.density);
                        super::fitting::welded_ui(ui, &made, density);
                    }
                    Some(Err(_)) => {}
                    None => count_welds = ui.button(tr("Work it out")).clicked(),
                }
            }
        }
        if let Geometry::Linked {
            from,
            make: crate::derived::Make::Flat(how),
        } = &mut b.geom
        {
            let asked = super::metal::flat_ui(ui, from, how, &mut self.flat_seen);
            if asked.changed {
                geom_changed = true;
                self.edit_started = true;
            }
            if asked.dxf {
                self.sheet_flat = Some((b.id, false));
            }
        }
        // sheet metal: the flange of each edge as its bends, and the flat pattern
        if let Geometry::SheetMetal(s) = &mut b.geom {
            use nurbix_brep::sheet::{Bend, Flange};
            ui.add_space(6.0);
            ui.label(egui::RichText::new(tr("Flanges")).strong());
            // the rectangle's four edges by where they lie, a sketched outline's straight ones
            // by number and length
            let names: Vec<(usize, String)> = if s.base.is_none() {
                [
                    "Edge 1 (y = 0)",
                    "Edge 2 (x = width)",
                    "Edge 3 (y = length)",
                    "Edge 4 (x = 0)",
                ]
                .iter()
                .enumerate()
                .map(|(e, n)| (e, tr(n).to_string()))
                .collect()
            } else {
                s.edges()
                    .iter()
                    .enumerate()
                    .filter_map(|(e, l)| l.map(|l| (e, tf!("Edge {} ({:.1} long)", e + 1, l))))
                    .collect()
            };
            for (e, name) in names {
                let mut on = s.flanges.iter().any(|f| f.edge == e);
                if ui.checkbox(&mut on, name).changed() {
                    s.flanges.retain(|f| f.edge != e);
                    if on {
                        s.flanges.push(Flange {
                            edge: e,
                            bends: vec![Bend {
                                angle: 90.0,
                                length: 20.0,
                            }],
                            inset: [0.0; 2],
                        });
                    }
                    geom_changed = true;
                    self.edit_started = true;
                }
                let Some(f) = s.flanges.iter_mut().find(|f| f.edge == e) else {
                    continue;
                };
                for bend in &mut f.bends {
                    ui.horizontal_wrapped(|ui| {
                        ui.add_space(18.0);
                        let r = ui
                            .add(
                                egui::DragValue::new(&mut bend.angle)
                                    .speed(1.0)
                                    .range(-180.0..=180.0)
                                    .suffix("°"),
                            )
                            .on_hover_text(tr("bend angle: up when positive, down when negative"));
                        track(&r, &mut geom_changed);
                        let r = ui
                            .add(
                                crate::units::len(&mut bend.length)
                                    .speed(0.25)
                                    .range(0.0..=f64::MAX)
                                    .prefix("L "),
                            )
                            .on_hover_text(tr("length of the straight piece after the bend"));
                        track(&r, &mut geom_changed);
                    });
                }
                ui.horizontal_wrapped(|ui| {
                    ui.add_space(18.0);
                    if ui.small_button(tr("+ bend")).clicked() {
                        f.bends.push(Bend {
                            angle: 90.0,
                            length: 10.0,
                        });
                        geom_changed = true;
                        self.edit_started = true;
                    }
                    if f.bends.len() > 1 && ui.small_button(tr("- bend")).clicked() {
                        f.bends.pop();
                        geom_changed = true;
                        self.edit_started = true;
                    }
                    for inset in &mut f.inset {
                        let r = ui
                            .add(
                                crate::units::len(inset)
                                    .speed(0.25)
                                    .range(0.0..=f64::MAX)
                                    .prefix("|< "),
                            )
                            .on_hover_text(tr("how far the flange stays clear of the edge's end"));
                        track(&r, &mut geom_changed);
                    }
                });
            }
            ui.horizontal_wrapped(|ui| {
                if ui
                    .button(tr("Flat pattern as a body"))
                    .on_hover_text(tr(
                        "the sheet unfolded: bends developed with the K-factor, as a new body",
                    ))
                    .clicked()
                {
                    self.sheet_flat = Some((b.id, true));
                }
                if ui.button(tr("Flat pattern (DXF)…")).clicked() {
                    self.sheet_flat = Some((b.id, false));
                }
            });
        }

        use crate::params::PLACE;
        let axes = ["X", "Y", "Z"];
        let stood = (b.pos, b.rot);
        if crate::ui::section(ui, tr("Placement")) {
            ui.label(egui::RichText::new(tr("Position")).small().weak());
            ui.horizontal_wrapped(|ui| {
                for ((axis, field), v) in axes.iter().zip(&PLACE[..3]).zip(b.pos.iter_mut()) {
                    ui.label(*axis);
                    let (now, drag) = (*v, crate::units::len(v).speed(0.05));
                    let r = bindable(ui, now, drag, (&[], field), &bind, &mut binds);
                    track(&r, &mut look_changed);
                }
            });
            ui.label(egui::RichText::new(tr("Rotation (°)")).small().weak());
            ui.horizontal_wrapped(|ui| {
                for ((axis, field), v) in axes.iter().zip(&PLACE[3..]).zip(b.rot.iter_mut()) {
                    ui.label(*axis);
                    let (now, drag) = (*v, crate::units::turn(v).speed(0.5));
                    let r = bindable(ui, now, drag, (&[], field), &bind, &mut binds);
                    track(&r, &mut look_changed);
                }
            });
        }
        // a body held by mates moved by hand takes the bodies joined to it along
        if (b.pos, b.rot) != stood && (b.has_mates() || b.unit().is_some()) {
            self.group_moved = Some((b.id, stood.0, stood.1));
        }

        let rounds = crate::model::round_sizes_mut(&mut b.geom);
        if !rounds.is_empty() && crate::ui::section(ui, tr("Edit features")) {
            for (i, (name, size)) in rounds.into_iter().enumerate() {
                ui.horizontal_wrapped(|ui| {
                    // numbered by its step in History
                    let step = round_at.get(i).map_or(i + 1, |(at, _)| at[0] as usize + 1);
                    ui.label(format!("{} · {step}", tr(name)));
                    let now = *size;
                    // (counts and angles go by their own numbers; a move goes either way)
                    let plain = ["count", "angle", "Draft", "Scale", "factor"]
                        .iter()
                        .any(|w| name.contains(w));
                    let size_only = [
                        "Fillet",
                        "Chamfer",
                        "Corner",
                        "Shell",
                        "Scale",
                        "Taper",
                        "Stretched",
                        "Flex length",
                    ]
                    .iter()
                    .any(|w| name.starts_with(w));
                    let drag = if plain {
                        egui::DragValue::new(size)
                    } else {
                        crate::units::len(size)
                    };
                    let drag = drag
                        .speed(0.05)
                        .range(if size_only { 1e-4 } else { -1e6 }..=1e6)
                        .clamp_existing_to_range(false);
                    let r = match round_at.get(i) {
                        Some((at, field)) => {
                            bindable(ui, now, drag, (at, field), &bind, &mut binds)
                        }
                        None => ui.add(drag),
                    };
                    track(&r, &mut geom_changed);
                });
            }
        }
        if let Some(prev) = crate::model::without_last_round(&b.geom) {
            if ui.button(tr("Remove last fillet / blend")).clicked() {
                let last = top_at[0];
                b.geom = prev;
                geom_changed = true;
                crate::params::remap(&mut self.settings.bindings, body_id, |i| {
                    (i != last).then_some(i)
                });
                for c in &mut self.settings.configurations {
                    c.suppressed.retain(|x| *x != (body_id, last as usize));
                }
            }
        }

        // modelled threads: their size and length
        let threads = crate::thread::threads_mut(&mut b.geom);
        if !threads.is_empty() {
            ui.add_space(6.0);
            ui.label(egui::RichText::new(tr("Threads")).strong());
            for (k, t) in threads.into_iter().enumerate() {
                ui.horizontal_wrapped(|ui| {
                    ui.label(format!("#{}", k + 1));
                    let kind = if t.external {
                        tr("external")
                    } else {
                        tr("internal")
                    };
                    egui::ComboBox::from_id_salt(("thread size", k))
                        .selected_text(format!("{} {kind}", t.name()))
                        .show_ui(ui, |ui| {
                            for (series, these) in crate::thread::sizes() {
                                ui.weak(tr(series));
                                for (d, p) in these {
                                    let on = (t.major, t.pitch) == (d, p);
                                    let label = crate::sizes::callout(d, p);
                                    if ui.selectable_label(on, label).clicked() {
                                        (t.major, t.pitch) = (d, p);
                                        geom_changed = true;
                                        self.edit_started = true;
                                    }
                                }
                            }
                        });
                    let r = ui.add(
                        crate::units::len(&mut t.length)
                            .speed(0.25)
                            .range(0.1..=1e5)
                            .prefix(tr("length ")),
                    );
                    track(&r, &mut geom_changed);
                    if let Some(why) = t.problem() {
                        ui.colored_label(
                            egui::Color32::from_rgb(230, 80, 60),
                            crate::i18n::tr_said(&why),
                        );
                    }
                });
            }
        }

        // sketch tools inside boolean / fillet chains stay editable
        let mut edit_hole = None;
        let tools = sketch_tool_count(&b.geom);
        if tools > 0 {
            ui.add_space(6.0);
            ui.label(egui::RichText::new(tr("Sketch tools")).strong());
            let whole = b.geom.clone();
            for k in 0..tools {
                ui.horizontal_wrapped(|ui| {
                    ui.label(format!("#{}", k + 1));
                    let at = tool_at.get(k).cloned().unwrap_or_default();
                    let tool = sketch_tool_mut(&mut b.geom, k);
                    // a hole made to a standard: its name, its depth, and its own window
                    if let Some(Geometry::Sketch { data, .. }) = tool {
                        if let Some(name) = data.hole.as_ref().map(|h| h.name()) {
                            ui.label(name);
                            let d = Arc::make_mut(data);
                            if let Some(h) = d.hole.as_mut() {
                                let now = h.diameter;
                                let drag = crate::units::len(&mut h.diameter)
                                    .speed(0.05)
                                    .range(1e-3..=1e6)
                                    .prefix("Ø ");
                                let on = (&at[..], "Hole diameter");
                                let r = bindable(ui, now, drag, on, &bind, &mut binds);
                                if r.changed() {
                                    crate::hole::refresh(d);
                                }
                                track(&r, &mut geom_changed);
                            }
                            if let Some(depth) = d.hole.as_mut().and_then(|h| h.depth.as_mut()) {
                                let now = *depth;
                                let drag = crate::units::len(depth)
                                    .speed(0.1)
                                    .range(1e-3..=1e6)
                                    .prefix(tr("depth "));
                                let r =
                                    bindable(ui, now, drag, (&at, "Hole depth"), &bind, &mut binds);
                                if r.changed() {
                                    crate::hole::refresh(d);
                                }
                                track(&r, &mut geom_changed);
                            }
                            if ui.button(tr("Edit hole…")).clicked() {
                                edit_hole = Some(k);
                            }
                            return;
                        }
                    }
                    if let Some(Geometry::Sketch { data, op }) = sketch_tool_mut(&mut b.geom, k) {
                        let mut val = |ui: &mut egui::Ui,
                                       v: &mut f64,
                                       field: &str,
                                       make: &dyn Fn(egui::DragValue) -> egui::DragValue| {
                            let now = *v;
                            let plain = field.contains('°') || matches!(field, "Turns" | "End scale");
                            let drag = make(if plain {
                                egui::DragValue::new(v)
                            } else {
                                crate::units::len(v)
                            });
                            let r = bindable(ui, now, drag, (&at, field), &bind, &mut binds);
                            track(&r, &mut geom_changed);
                        };
                        match op {
                            SketchOp::Extrude { depth } => {
                                use crate::seat::End;
                                if matches!(data.end, End::Blind | End::Symmetric) {
                                    val(ui, depth, "Depth", &|d| {
                                        d.speed(0.1).prefix(tr("depth "))
                                    });
                                }
                                let mut end = data.end;
                                let now = || crate::seat::tool_now(&whole, k);
                                let id = ("tool-end", k);
                                let cut = crate::seat::cuts(&whole, k);
                                if crate::sketcher::end_combo(
                                    ui,
                                    id,
                                    &mut end,
                                    cut,
                                    true,
                                    picked,
                                    || now().map_or(Vec::new(), |t| t.levels),
                                ) {
                                    Arc::make_mut(data).end = end;
                                    geom_changed = true;
                                    self.edit_started = true;
                                }
                            }
                            SketchOp::Helix { pitch, turns } => {
                                val(ui, pitch, "Pitch", &|d| d.speed(0.05).prefix(tr("pitch ")));
                                val(ui, turns, "Turns", &|d| d.speed(0.05).prefix(tr("turns ")));
                            }
                            SketchOp::Sweep { twist, scale, rise } => {
                                val(ui, rise, "Rise", &|d| d.speed(0.1).prefix(tr("rise ")));
                                val(ui, twist, "Twist (°)", &|d| {
                                    d.speed(0.5).prefix(tr("twist "))
                                });
                                val(ui, scale, "End scale", &|d| d.speed(0.01).prefix("× "));
                            }
                            SketchOp::Draft { depth, angle } => {
                                val(ui, depth, "Depth", &|d| d.speed(0.1).prefix(tr("depth ")));
                                val(ui, angle, "Draft (°)", &|d| d.speed(0.2).suffix("°"));
                            }
                            SketchOp::Flat | SketchOp::Curves => {}
                            SketchOp::Roof { angle } => {
                                val(ui, angle, "Slope (°)", &|d| {
                                    d.speed(0.5).range(1.0..=89.0).suffix("°")
                                });
                            }
                            SketchOp::Pipe { radius, wall } => {
                                val(ui, radius, "Radius", &|d| d.speed(0.05).prefix("r "));
                                val(ui, wall, "Wall", &|d| d.speed(0.05).prefix(tr("wall ")));
                            }
                            SketchOp::Shell { depth, wall, .. } => {
                                val(ui, depth, "Depth", &|d| d.speed(0.1).prefix(tr("depth ")));
                                val(ui, wall, "Wall", &|d| d.speed(0.05).prefix(tr("wall ")));
                            }
                            SketchOp::Loft { depth, scale, .. } => {
                                val(ui, depth, "Depth", &|d| d.speed(0.1).prefix(tr("depth ")));
                                val(ui, scale, "End scale", &|d| d.speed(0.01).prefix("× "));
                            }
                            SketchOp::Revolve { angle, .. } => {
                                val(ui, angle, "Angle (°)", &|d| d.speed(1.0).suffix("°"))
                            }
                            SketchOp::Rib { thickness } => val(ui, thickness, "Thickness", &|d| {
                                d.speed(0.05).prefix(tr("rib "))
                            }),
                            SketchOp::Wrap { depth } => {
                                let parts = crate::seat::step_of(&whole, k)
                                    .is_some_and(|s| s.2 == BoolOp::Imprint);
                                if !parts {
                                    val(ui, depth, "Depth", &|d| {
                                        d.speed(0.05).range(1e-3..=1e6).prefix(tr("depth "))
                                    });
                                }
                            }
                            SketchOp::Weldment { .. } => {}
                        }
                    }
                    if ui.button(tr("Edit sketch…")).clicked() {
                        open_tool = Some(k);
                    }
                });
            }
        }
        if binds.open_window {
            self.params_open = true;
        }
        if !binds.made.is_empty() {
            for (at, field, e) in binds.made {
                self.settings
                    .bindings
                    .retain(|x| !(x.body == body_id && x.at == at && x.field == field));
                if let Some(expr) = e {
                    self.settings.bindings.push(crate::doc::Binding {
                        body: body_id,
                        at,
                        field,
                        expr,
                    });
                }
            }
            self.dirty = true;
            self.params_dirty = true;
            self.edit_started = true;
        }

        if geom_changed {
            b.rev = rev;
        }
        if let Some(k) = open_tool {
            // (on its face as that is now)
            if let Some(tool) = crate::seat::tool_now(&b.geom, k) {
                let mut session = SketchSession::new(tool.data, Some(id), tool.op);
                session.tool_index = Some(k);
                session.levels = tool.levels;
                session.join = Join::of(tool.join);
                self.sketch = Some(session);
            }
        }
        if open_sketch {
            if let Geometry::Sketch { data, op } = &b.geom {
                self.sketch = Some(SketchSession::new((**data).clone(), Some(id), *op));
            }
        }
        if let Some(k) = edit_hole {
            self.open_hole_edit(id, k);
        }
        if open_pattern {
            self.when_built(move |app| app.open_pattern(id, Some(top)));
        }
        if edit {
            self.edit_started = true;
        }
        if geom_changed || look_changed {
            self.upload_pending = true;
        }

        if open_cage {
            self.open_freeform();
        }
        if open_net {
            self.selected_face = None;
            self.open_net_tool();
        }
        if let Some(told) = told {
            self.status = told;
        }
        if open_own {
            self.open_own_edit(id, top_at);
        } else if open_walls {
            self.open_walls_of(id, top_at);
        } else if open_bends {
            self.open_bends_of(id, top_at);
        } else if open_punch {
            self.open_punch_of(id, top_at);
        } else if open_infill {
            self.open_infill_of(id);
        } else if open_lofted {
            self.open_lofted_of(id);
        } else if open_frame {
            self.open_frame_of(id);
        } else if open_pipes {
            self.open_pipes_of(id);
        } else if count_pipes {
            self.count_pipes(id);
        } else if open_harness {
            self.open_harness_of(id);
        } else if paint {
            self.run_cmd(super::palette::Cmd::Looks);
        } else if open_board {
            self.open_board_of(id);
        } else if count_harness {
            self.count_harness(id);
        } else if open_hose {
            self.open_hose_of(id);
        } else if count_hose {
            self.count_hose(id);
        } else if open_skeleton {
            self.open_skeleton_of(id);
        } else if open_fitting {
            self.open_fitting_of(id);
        } else if open_cutting {
            self.open_cutting();
        } else if count_welds {
            self.count_welds(id);
        } else if count_members {
            self.count_members(id);
        }
        self.part_data_section(ui, id);
        self.component_section(ui, id);
        self.mates_ui(ui, id);
        self.measurements_ui(ui, id);
    }

    /// Mass of a body in the model's units (volume × density), if it is built.
    pub(super) fn body_mass(&self, b: &Body) -> Option<f64> {
        if b.density == self::properties::UNSET {
            return None;
        }
        let built = self.cache.get(b.id)?;
        let k = b.xf.s;
        Some(built.measures().volume * k * k * k * b.density)
    }
}
