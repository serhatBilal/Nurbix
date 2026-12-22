//! Reference planes, axes and points.

use super::*;
use crate::place::{LineOf, PlaneOf, Recipe, Size};

/// The kinds the window makes, in its list's order.
const KINDS: [&str; 7] = [
    "Plane: offset from a plane",
    "Plane: at an angle about an axis",
    "Plane: through 3 measured points (M)",
    "Axis: through 2 measured points (M)",
    "Axis: of the picked cylinder or cone (F2)",
    "Axis: along the picked straight edge (E)",
    "Point: at the last measured point (M)",
];

impl NurbixApp {
    /// Opens Create ▸ Reference geometry.
    pub(super) fn open_references(&mut self) {
        self.ref_dialog = Some(RefDialog {
            kind: 0,
            base: if self.picked_face_plane().is_some() {
                3
            } else {
                0
            },
            axis: 0,
            dist: 10.0,
            angle: 45.0,
            expr: String::new(),
            edit: None,
        });
    }

    /// Opens the window on reference `id`, to change what it is made from.
    pub(super) fn change_reference(&mut self, id: u64) {
        let refs = &self.settings.references;
        let Some(from) = crate::place::reference(refs, id).and_then(|r| r.from.clone()) else {
            return;
        };
        let edit = Some((id, from.clone()));
        let base = |p: &PlaneOf| {
            let list = self.plane_sources(&edit);
            let at = list.iter().rposition(|(_, q)| q.as_ref() == Some(p));
            at.unwrap_or(0)
        };
        let axis = |l: &LineOf| {
            let list = self.line_sources(&edit);
            let at = list.iter().rposition(|(_, q)| q.as_ref() == Some(l));
            at.unwrap_or(0)
        };
        let mut d = RefDialog {
            kind: 0,
            base: 0,
            axis: 0,
            dist: 10.0,
            angle: 45.0,
            expr: String::new(),
            edit: edit.clone(),
        };
        match &from {
            Recipe::Offset(p, s) => {
                (d.base, d.dist, d.expr) = (base(p), s.value, s.expr.clone());
            }
            Recipe::Turned(p, l, s) => {
                (d.kind, d.base, d.axis) = (1, base(p), axis(l));
                (d.angle, d.expr) = (s.value, s.expr.clone());
            }
            Recipe::Axis(LineOf::Round { .. }) => d.kind = 4,
            Recipe::Axis(_) => d.kind = 5,
        }
        self.ref_dialog = Some(d);
    }

    /// The planes a reference can be made from, by name: the main three, the picked face, the
    /// reference planes (not those made from the one being changed), and what that one is made
    /// from. None where there is nothing picked.
    fn plane_sources(&self, edit: &Option<(u64, Recipe)>) -> Vec<(String, Option<PlaneOf>)> {
        let mut out: Vec<(String, Option<PlaneOf>)> = SketchPlane::ALL
            .iter()
            .enumerate()
            .map(|(k, p)| (tr(p.label()).to_string(), Some(PlaneOf::Main(k))))
            .collect();
        let face = self.selected_face.and_then(|(id, f)| {
            let b = self.bodies.iter().find(|b| b.id == id)?;
            let built = self.cache.get(id)?;
            let plane = super::face_plane(b, built, f)?;
            let face = crate::place::Face::of(b, built.part.as_ref()?, f)?;
            Some(PlaneOf::Face(face, crate::place::flat(&plane)))
        });
        out.push(match face {
            Some(f) => (tr("the picked face (F2)").into(), Some(f)),
            None => (tr("the picked face (none: F2)").into(), None),
        });
        let refs = &self.settings.references;
        for r in refs.iter().filter(|r| r.kind.sketch_plane().is_some()) {
            let round = edit
                .as_ref()
                .is_some_and(|(id, _)| crate::place::made_from(refs, r.id, *id));
            if !round {
                out.push((r.name.clone(), Some(PlaneOf::Ref(r.id))));
            }
        }
        if let Some((_, Recipe::Offset(p, _) | Recipe::Turned(p, ..))) = edit {
            if matches!(p, PlaneOf::Face(..)) {
                out.push((tr("the face it is made from").into(), Some(*p)));
            }
        }
        out
    }

    /// The lines a reference can be made about, as [`Self::plane_sources`].
    fn line_sources(&self, edit: &Option<(u64, Recipe)>) -> Vec<(String, Option<LineOf>)> {
        let mut out: Vec<(String, Option<LineOf>)> = ["X axis", "Y axis", "Z axis"]
            .iter()
            .enumerate()
            .map(|(k, n)| (tr(n).to_string(), Some(LineOf::Main(k))))
            .collect();
        out.push(match self.picked_edge_line() {
            Some(l) => (tr("the picked edge (E)").into(), Some(l)),
            None => (tr("the picked edge (none: E)").into(), None),
        });
        let refs = &self.settings.references;
        for r in refs
            .iter()
            .filter(|r| matches!(r.kind, RefKind::Axis { .. }))
        {
            let round = edit
                .as_ref()
                .is_some_and(|(id, _)| crate::place::made_from(refs, r.id, *id));
            if !round {
                out.push((r.name.clone(), Some(LineOf::Ref(r.id))));
            }
        }
        if let Some((_, Recipe::Turned(_, l, _) | Recipe::Axis(l))) = edit {
            if matches!(l, LineOf::Edge { .. } | LineOf::Round { .. }) {
                out.push((tr("the edge it is made from").into(), Some(l.clone())));
            }
        }
        out
    }

    /// The picked straight edge, for a reference to follow.
    fn picked_edge_line(&self) -> Option<LineOf> {
        let (id, edge) = self.selected_edge?;
        let (p, d) = self.picked_line()?;
        let part = self.cache.get(id)?.part.as_ref()?;
        crate::place::edge_line(part, edge)?;
        Some(LineOf::Edge {
            body: Some(id),
            edge: nurbix_brep::EdgeRef::of(part, edge),
            was: [[p.x, p.y, p.z], [d.x, d.y, d.z]],
        })
    }

    /// The axis of the picked round face, for a reference to follow.
    fn picked_round_line(&self) -> Option<LineOf> {
        let (id, face) = self.selected_face?;
        let (p, d) = self.picked_face_axis()?;
        let part = self.cache.get(id)?.part.as_ref()?;
        Some(LineOf::Round {
            body: Some(id),
            face: crate::seat::face_ref(part, face)?,
            was: [[p.x, p.y, p.z], [d.x, d.y, d.z]],
        })
    }

    /// Brings reference geometry and the sketches lying on it, or on faces of other bodies, up
    /// to date (each frame no pointer is down). Things that hang on each other in a circle are
    /// left after a while, until the next edit.
    pub(super) fn follow_places(&mut self) {
        const ENOUGH: u32 = 60;
        if self.followed.0 != self.edits {
            self.followed = (self.edits, 0);
        }
        if self.followed.1 >= ENOUGH {
            return;
        }
        let driven = self.settings.references.iter().any(|r| {
            let mut from = r.from.clone();
            let size = from.as_mut().and_then(Recipe::size_mut);
            size.is_some_and(|s| !s.expr.trim().is_empty())
        });
        let vars = driven
            .then(|| crate::expr::eval_table(&self.settings.effective_parameters()).ok())
            .flatten()
            .unwrap_or_default();
        let next = &mut self.next_rev;
        let moved = crate::place::follow(
            &mut self.bodies,
            &mut self.settings.references,
            &self.cache,
            &vars,
            || {
                *next += 1;
                *next
            },
        );
        if moved {
            self.upload_pending = true;
            self.followed.1 += 1;
            if self.followed.1 == ENOUGH {
                self.status = tr("Reference geometry: a plane lies on a body that is made from it; it is left where it is").into();
            }
        }
    }

    /// Base planes to offset or turn: the three planes, the picked face, the reference planes
    /// (name, origin, normal, x).
    pub(super) fn base_planes(
        &self,
    ) -> Vec<(
        String,
        nurbix_nurbs::Vec3,
        nurbix_nurbs::Vec3,
        nurbix_nurbs::Vec3,
    )> {
        let of = |label: String, p: SketchPlane| {
            let f = p.frame();
            (label, f.o, f.z, f.x)
        };
        let mut out: Vec<_> = SketchPlane::ALL
            .iter()
            .map(|p| of(p.label().to_string(), *p))
            .collect();
        match self.picked_face_plane() {
            Some(p) => out.push(of("the picked face (F2)".into(), p)),
            None => out.push((
                "the picked face (none: F2)".into(),
                Default::default(),
                Default::default(),
                Default::default(),
            )),
        }
        out.extend(
            self.settings
                .references
                .iter()
                .filter_map(|r| r.kind.sketch_plane().map(|p| of(r.name.clone(), p))),
        );
        out
    }

    /// Axes to turn about: X, Y, Z, the picked straight edge, the reference axes (name, point,
    /// direction; a zero direction when not there).
    pub(super) fn axes(&self) -> Vec<(String, nurbix_nurbs::Vec3, nurbix_nurbs::Vec3)> {
        use nurbix_nurbs::Vec3;
        let mut out = vec![
            ("X axis".to_string(), Vec3::ZERO, Vec3::new(1.0, 0.0, 0.0)),
            ("Y axis".to_string(), Vec3::ZERO, Vec3::new(0.0, 1.0, 0.0)),
            ("Z axis".to_string(), Vec3::ZERO, Vec3::new(0.0, 0.0, 1.0)),
        ];
        match self.picked_line() {
            Some((p, d)) => out.push(("the picked edge (E)".into(), p, d)),
            None => out.push(("the picked edge (none: E)".into(), Vec3::ZERO, Vec3::ZERO)),
        }
        out.extend(
            self.settings
                .references
                .iter()
                .filter_map(|r| match r.kind {
                    RefKind::Axis { point, dir } => Some((
                        r.name.clone(),
                        Vec3::new(point[0], point[1], point[2]),
                        Vec3::new(dir[0], dir[1], dir[2]),
                    )),
                    _ => None,
                }),
        );
        out
    }

    /// The picked edge as a line (a point on it, its unit direction), when it is straight.
    pub(super) fn picked_line(&self) -> Option<(nurbix_nurbs::Vec3, nurbix_nurbs::Vec3)> {
        let (id, ei) = self.selected_edge?;
        let b = self.bodies.iter().find(|b| b.id == id)?;
        let poly = self.cache.get(id)?.edge_polys.get(ei)?;
        let wx = b.world_xform();
        let pts: Vec<_> = poly.iter().map(|p| wx.point(*p)).collect();
        let (a, z) = (*pts.first()?, *pts.last()?);
        let d = z - a;
        let l = d.length();
        if l <= 0.0 {
            return None;
        }
        let u = d * (1.0 / l);
        let straight = pts.iter().all(|p| {
            let w = *p - a;
            (w - u * w.dot(u)).length() <= 1e-6 * l
        });
        straight.then_some((a, u))
    }

    /// The axis of the picked face, when it is a cylinder or a cone.
    pub(super) fn picked_face_axis(&self) -> Option<(nurbix_nurbs::Vec3, nurbix_nurbs::Vec3)> {
        let (id, f) = self.selected_face?;
        let b = self.bodies.iter().find(|b| b.id == id)?;
        let part = self.cache.get(id)?.part.clone()?;
        let frame = match &part.faces.get(f)?.surface {
            nurbix_brep::Surface::Cylinder { frame, .. }
            | nurbix_brep::Surface::Cone { frame, .. } => *frame,
            _ => return None,
        };
        let wx = b.world_xform();
        Some((wx.point(frame.o), wx.dir(frame.z)))
    }

    /// The Reference geometry window: what to make and from what, then Create.
    pub(super) fn references_ui(&mut self, ctx: &egui::Context) {
        let Some(mut d) = self.ref_dialog.take() else {
            return;
        };
        let planes = self.plane_sources(&d.edit);
        let axes = self.line_sources(&d.edit);
        let measured = self.measure.len();
        let round = self.picked_round_line().is_some();
        let mut open = true;
        let mut create = false;
        let title = if d.edit.is_some() {
            tr("Change reference geometry")
        } else {
            tr("Reference geometry")
        };
        crate::ui::task_window(title)
            .open(&mut open)
            .show(ctx, |ui| {
                egui::ComboBox::from_id_salt("ref_kind")
                    .selected_text(tr(KINDS[d.kind]))
                    .show_ui(ui, |ui| {
                        for (k, name) in KINDS.iter().enumerate() {
                            // (one made stays a plane or an axis: sketches lie on it)
                            let fits = d.edit.as_ref().is_none_or(|(_, r)| {
                                matches!(r, Recipe::Axis(_)) == matches!(k, 4 | 5)
                                    && !matches!(k, 2 | 3 | 6)
                            });
                            if fits {
                                ui.selectable_value(&mut d.kind, k, tr(name));
                            }
                        }
                    });
                let choose = |ui: &mut egui::Ui, label: &str, names: Vec<&str>, k: &mut usize| {
                    *k = (*k).min(names.len() - 1);
                    egui::ComboBox::from_label(tr(label))
                        .selected_text(names[*k])
                        .show_ui(ui, |ui| {
                            for (i, n) in names.iter().enumerate() {
                                ui.selectable_value(k, i, *n);
                            }
                        });
                };
                if d.kind <= 1 {
                    let names = planes.iter().map(|p| p.0.as_str()).collect();
                    choose(ui, "from", names, &mut d.base);
                }
                if d.kind == 1 {
                    let names = axes.iter().map(|a| a.0.as_str()).collect();
                    choose(ui, "about", names, &mut d.axis);
                }
                if d.kind <= 1 {
                    ui.horizontal(|ui| {
                        let bound = !d.expr.trim().is_empty();
                        let number = if d.kind == 0 {
                            crate::units::len(&mut d.dist)
                                .speed(0.1)
                                .prefix(tr("distance "))
                        } else {
                            egui::DragValue::new(&mut d.angle)
                                .speed(0.5)
                                .suffix("°")
                                .prefix(tr("angle "))
                        };
                        ui.add_enabled(!bound, number);
                        ui.label("=");
                        ui.add(
                            egui::TextEdit::singleline(&mut d.expr)
                                .hint_text(tr("expression"))
                                .desired_width(110.0),
                        )
                        .on_hover_text(tr(
                            "of the parameters (Edit > Parameters), in millimetres or degrees; empty: the number",
                        ));
                    });
                }
                if matches!(d.kind, 2 | 3 | 6) {
                    ui.weak(tf!("{} points measured (View > Measure, M)", measured));
                }
                if d.kind == 4 && !round {
                    ui.weak(tr("Pick a cylinder or cone with F2"));
                }
                let word = if d.edit.is_some() {
                    tr("Apply")
                } else {
                    tr("Create")
                };
                create = ui.button(word).clicked();
            });
        if create {
            self.make_reference(&d, &planes, &axes);
        }
        // (a window for a change closes with it)
        if open && !(create && d.edit.is_some()) {
            self.ref_dialog = Some(d);
        }
    }

    /// The reference the window asks for: made, or put in the place of the one changed.
    fn make_reference(
        &mut self,
        d: &RefDialog,
        planes: &[(String, Option<PlaneOf>)],
        axes: &[(String, Option<LineOf>)],
    ) {
        let expr = d.expr.trim().to_string();
        let rows = self.settings.effective_parameters();
        let vars = crate::expr::eval_table(&rows).unwrap_or_default();
        if d.kind <= 1 && !expr.is_empty() {
            if let Err(e) = crate::expr::eval(&expr, &vars) {
                self.status = tf!("Reference geometry: {}", e);
                return;
            }
        }
        let size = |value| Size { value, expr };
        let plane = planes.get(d.base).and_then(|p| p.1);
        let line = axes.get(d.axis).and_then(|a| a.1.clone());
        // what an axis changed was made from stays unless something else is picked
        let kept = |round: bool| match &d.edit {
            Some((_, Recipe::Axis(l))) if matches!(l, LineOf::Round { .. }) == round => {
                Some(l.clone())
            }
            _ => None,
        };
        let recipe = match d.kind {
            0 => plane.map(|p| Recipe::Offset(p, size(d.dist))),
            1 => plane
                .zip(line)
                .map(|(p, l)| Recipe::Turned(p, l, size(d.angle))),
            4 => self
                .picked_round_line()
                .or_else(|| kept(true))
                .map(Recipe::Axis),
            5 => self
                .picked_edge_line()
                .or_else(|| kept(false))
                .map(Recipe::Axis),
            _ => None,
        };
        let refs = &self.settings.references;
        let points = self.measure.as_slice();
        let (kind, from) = match recipe {
            Some(mut r) => (r.first(&self.bodies, &self.cache, refs, &vars), Some(r)),
            None => {
                let kind = match (d.kind, points) {
                    (2, [a, b, c, ..]) => RefKind::plane_through(*a, *b, *c),
                    (3, [a, b, ..]) => RefKind::axis_through(*a, *b),
                    (6, [.., p]) => Some(RefKind::Point([p.x, p.y, p.z])),
                    // (an edge or a face without exact faces under it: where it is now)
                    (4, _) => self
                        .picked_face_axis()
                        .and_then(|(p, a)| RefKind::axis_through(p, p + a)),
                    (5, _) => self
                        .picked_line()
                        .and_then(|(p, a)| RefKind::axis_through(p, p + a)),
                    _ => None,
                };
                (kind, None)
            }
        };
        let Some(kind) = kind else {
            self.status = tr(
                "Reference geometry: what it is made from is not there (pick or measure it first)",
            )
            .into();
            return;
        };
        self.push_undo(self.bodies.clone());
        self.upload_pending = true;
        let refs = &mut self.settings.references;
        if let Some((id, _)) = d.edit {
            if let Some(r) = refs.iter_mut().find(|r| r.id == id) {
                (r.kind, r.from) = (kind, from);
                self.status = tf!("{} changed", r.name);
            }
            return;
        }
        let word = match kind {
            RefKind::Plane { .. } => "Plane",
            RefKind::Axis { .. } => "Axis",
            RefKind::Point(_) => "Point",
        };
        let name = crate::place::new_name(refs, word);
        self.status = tf!("{} made", name);
        refs.push(RefGeom {
            id: crate::place::new_id(refs),
            name,
            kind,
            visible: true,
            from,
        });
    }
}
