//! Reference planes, axes and points.

use super::*;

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
        });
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
        let Some(mut d) = self.ref_dialog else {
            return;
        };
        let planes = self.base_planes();
        let axes = self.axes();
        let measured = self.measure.clone();
        let face_axis = self.picked_face_axis();
        let mut open = true;
        let mut create = false;
        crate::ui::task_window(tr("Reference geometry"))
            .open(&mut open)
            .show(ctx, |ui| {
                let kinds = [
                    "Plane: offset from a plane",
                    "Plane: at an angle about an axis",
                    "Plane: through 3 measured points (M)",
                    "Axis: through 2 measured points (M)",
                    "Axis: of the picked cylinder or cone (F2)",
                    "Axis: along the picked straight edge (E)",
                    "Point: at the last measured point (M)",
                ];
                egui::ComboBox::from_id_salt("ref_kind")
                    .selected_text(kinds[d.kind])
                    .show_ui(ui, |ui| {
                        for (k, name) in kinds.iter().enumerate() {
                            ui.selectable_value(&mut d.kind, k, *name);
                        }
                    });
                if d.kind <= 1 {
                    d.base = d.base.min(planes.len() - 1);
                    egui::ComboBox::from_label(tr("from"))
                        .selected_text(planes[d.base].0.clone())
                        .show_ui(ui, |ui| {
                            for (k, p) in planes.iter().enumerate() {
                                ui.selectable_value(&mut d.base, k, p.0.clone());
                            }
                        });
                }
                if d.kind == 0 {
                    ui.add(
                        crate::units::len(&mut d.dist)
                            .speed(0.1)
                            .prefix(tr("distance ")),
                    );
                }
                if d.kind == 1 {
                    d.axis = d.axis.min(axes.len() - 1);
                    egui::ComboBox::from_label(tr("about"))
                        .selected_text(axes[d.axis].0.clone())
                        .show_ui(ui, |ui| {
                            for (k, a) in axes.iter().enumerate() {
                                ui.selectable_value(&mut d.axis, k, a.0.clone());
                            }
                        });
                    ui.add(
                        egui::DragValue::new(&mut d.angle)
                            .speed(0.5)
                            .suffix("°")
                            .prefix(tr("angle ")),
                    );
                }
                if matches!(d.kind, 2 | 3 | 6) {
                    ui.weak(tf!(
                        "{} points measured (View > Measure, M)",
                        measured.len()
                    ));
                }
                if d.kind == 4 && face_axis.is_none() {
                    ui.weak(tr("Pick a cylinder or cone with F2"));
                }
                if ui.button(tr("Create")).clicked() {
                    create = true;
                }
            });
        self.ref_dialog = open.then_some(d);
        if !create {
            return;
        }
        let made = match d.kind {
            0 | 1 => {
                let (_, o, n, x) = planes[d.base].clone();
                if n.length() == 0.0 {
                    None
                } else if d.kind == 0 {
                    RefKind::offset_plane(o, n, x, d.dist)
                } else {
                    let (_, p, a) = axes[d.axis].clone();
                    if a.length() == 0.0 {
                        None
                    } else {
                        RefKind::turned_plane(n, x, p, a, d.angle)
                    }
                }
            }
            2 => match measured.as_slice() {
                [a, b, c, ..] => RefKind::plane_through(*a, *b, *c),
                _ => None,
            },
            3 => match measured.as_slice() {
                [a, b, ..] => RefKind::axis_through(*a, *b),
                _ => None,
            },
            4 => face_axis.and_then(|(p, a)| RefKind::axis_through(p, p + a)),
            5 => self
                .picked_line()
                .and_then(|(p, a)| RefKind::axis_through(p, p + a)),
            _ => measured.last().map(|p| RefKind::Point([p.x, p.y, p.z])),
        };
        let Some(kind) = made else {
            self.status = tr(
                "Reference geometry: what it is made from is not there (pick or measure it first)",
            )
            .into();
            return;
        };
        let word = match kind {
            RefKind::Plane { .. } => "Plane",
            RefKind::Axis { .. } => "Axis",
            RefKind::Point(_) => "Point",
        };
        let n = self
            .settings
            .references
            .iter()
            .filter(|r| r.name.starts_with(word))
            .count()
            + 1;
        let name = format!("{word} {n}");
        self.status = tf!("{} made", name);
        self.settings.references.push(RefGeom {
            name,
            kind,
            visible: true,
        });
        self.dirty = true;
        self.upload_pending = true;
    }
}
