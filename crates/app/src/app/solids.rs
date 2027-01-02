//! Tools that change or combine solids: booleans, split, rounds, shell, copies, meshes.

use super::*;

/// What a curvature continuous round is.
pub(super) const SMOOTH: &str = "The faces' curvature runs on into the round, so that reflections cross its borders without a kink. The borders stay where they are for an arc of this radius; between them the round is a little fuller.";

/// What a boolean is called, and the body it makes.
pub(super) fn op_name(op: BoolOp) -> &'static str {
    match op {
        BoolOp::Union => "Union",
        BoolOp::Subtract => "Subtract",
        BoolOp::Intersect => "Intersect",
        BoolOp::Imprint => "Split faces",
    }
}

impl NurbixApp {
    pub(super) fn duplicate_selected(&mut self) {
        let (units, ids) = self.picked_units();
        if !units.is_empty() {
            self.duplicate_components(&units);
            return;
        }
        let sources: Vec<Body> = self
            .bodies
            .iter()
            .filter(|b| ids.contains(&b.id))
            .cloned()
            .collect();
        if sources.is_empty() {
            return;
        }
        let before = self.bodies.clone();
        refresh_cache(&self.bodies, &mut self.cache);
        // beside the originals, as they stand among each other
        let width = world_bounds(&sources, &self.cache, false).map_or(1.0, |(l, h)| h.x - l.x);
        let mut copies = Vec::new();
        for src in sources {
            let id = src.id;
            let new_id = self.next_id;
            self.next_id += 1;
            let rev = self.rev();
            self.cache.same_shape(&src, new_id, rev);
            self.bodies.push(Body {
                id: new_id,
                name: tf!("{} copy", src.name),
                pos: [src.pos[0] + width * 1.2 + 0.5, src.pos[1], src.pos[2]],
                rev,
                mates: Vec::new(),
                ..src
            });
            crate::params::carry(&mut self.settings.bindings, id, new_id, &[]);
            copies.push(new_id);
        }
        self.pick_bodies(&copies);
        self.push_undo(before);
        self.upload_pending = true;
        self.status = tr("Duplicated").into();
    }

    pub(super) fn delete_selected(&mut self) {
        let ids = self.picked_bodies();
        if ids.is_empty() {
            return;
        }
        self.settle_components();
        let (before, params) = (self.bodies.clone(), self.param_state());
        // a component picked whole goes whole; bodies picked in one go alone
        let (mut units, _) = self.picked_units();
        units.retain(|u| self.bodies_in(*u).iter().all(|id| ids.contains(id)));
        self.remove_components(&units);
        self.bodies.retain(|b| !ids.contains(&b.id));
        self.pick_bodies(&[]);
        self.push_undo_with(before, params);
    }

    pub(super) fn boolean_dialog_ui(&mut self, ctx: &egui::Context) {
        let Some((mut a, mut b, mut op)) = self.bool_dialog else {
            return;
        };
        let names: Vec<(u64, String)> =
            self.bodies.iter().map(|x| (x.id, x.name.clone())).collect();
        let name_of = |id: Option<u64>| {
            id.and_then(|i| names.iter().find(|n| n.0 == i))
                .map_or(tr("— choose —").to_string(), |n| n.1.clone())
        };
        let (mut apply, mut close) = (false, false);
        crate::ui::task_window(tr("Boolean")).show(ctx, |ui| {
            for (label, slot) in [("Target (A)", &mut a), ("Tool (B)", &mut b)] {
                egui::ComboBox::from_label(tr(label))
                    .selected_text(name_of(*slot))
                    .show_ui(ui, |ui| {
                        for (id, n) in &names {
                            ui.selectable_value(slot, Some(*id), n);
                        }
                    });
            }
            ui.horizontal_wrapped(|ui| {
                ui.radio_value(&mut op, BoolOp::Union, tr("Union"));
                ui.radio_value(&mut op, BoolOp::Subtract, tr("Subtract (A − B)"));
                ui.radio_value(&mut op, BoolOp::Intersect, tr("Intersect"));
                ui.radio_value(&mut op, BoolOp::Imprint, tr("Split faces"))
                    .on_hover_text(tr(
                        "A stays as it is, its faces split where B crosses them: a solid, a surface or curves",
                    ));
            });
            ui.horizontal_wrapped(|ui| {
                apply = ui
                    .add_enabled(
                        a.is_some() && b.is_some() && a != b,
                        egui::Button::new(tr("Apply")),
                    )
                    .clicked();
                close = ui.button(tr("Close")).clicked();
            });
        });
        self.bool_dialog = if close { None } else { Some((a, b, op)) };
        if apply {
            if let (Some(a), Some(b)) = (a, b) {
                self.apply_boolean(a, b, op);
            }
        }
    }

    /// Opens Modify ▸ Split body for the selected body: a cut across X through its middle.
    /// With `faces`, only its faces are split.
    pub(super) fn open_split(&mut self, faces: bool) {
        let Some(id) = self.selected else {
            return;
        };
        refresh_cache(&self.bodies, &mut self.cache);
        let mid = self
            .bodies
            .iter()
            .find(|b| b.id == id)
            .zip(self.cache.get(id))
            .map_or(0.0, |(b, built)| {
                let (lo, hi) = built.bounds;
                b.world_xform().point((lo + hi) * 0.5).x
            });
        self.split = Some(SplitDialog {
            plane: 0,
            at: mid,
            keep: if faces { 3 } else { 0 },
        });
    }

    /// The Split body window: the plane, the halves to keep, then Split.
    pub(super) fn split_ui(&mut self, ctx: &egui::Context) {
        let Some(mut d) = self.split else {
            return;
        };
        let Some(id) = self.selected else {
            self.split = None;
            return;
        };
        let face = self.picked_face_plane();
        let mut open = true;
        let mut apply = false;
        let faces = d.keep == 3;
        let title = if faces { "Split faces" } else { "Split body" };
        crate::ui::task_window(tr(title))
            .open(&mut open)
            .show(ctx, |ui| {
                let names = [
                    "across X (YZ plane)",
                    "across Y (XZ plane)",
                    "across Z (XY plane)",
                    "the picked face (F2)",
                ];
                egui::ComboBox::from_label(tr("Plane"))
                    .selected_text(tr(names[d.plane]))
                    .show_ui(ui, |ui| {
                        for (k, name) in names.iter().enumerate() {
                            if k < 3 || face.is_some() {
                                ui.selectable_value(&mut d.plane, k, tr(name));
                            }
                        }
                    });
                if d.plane < 3 {
                    ui.add(
                        crate::units::len(&mut d.at)
                            .speed(0.1)
                            .prefix(["x = ", "y = ", "z = "][d.plane]),
                    );
                } else if face.is_none() {
                    ui.colored_label(
                        Color32::from_rgb(230, 170, 60),
                        tr("Pick a planar face with F2"),
                    );
                }
                if faces {
                    ui.weak(tr(
                        "The body stays one: its faces are split where the plane crosses them. To split a face along a drawing, sketch on it and choose Split faces; by another body, use Boolean",
                    ));
                } else {
                    ui.label(tr("Keep"));
                    ui.radio_value(&mut d.keep, 0, tr("both halves"));
                    ui.radio_value(&mut d.keep, 1, tr("the side the plane faces (+)"));
                    ui.radio_value(&mut d.keep, 2, tr("the other side (−)"));
                }
                if ui
                    .add_enabled(
                        d.plane < 3 || face.is_some(),
                        egui::Button::new(tr("Split")),
                    )
                    .clicked()
                {
                    apply = true;
                }
            });
        self.split = open.then_some(d);
        if apply {
            self.split = None;
            self.when_built(move |app| app.apply_split(id, d, face));
        }
    }

    /// Splits body `id` as the dialog `d` says (`face`: the picked face's plane); a plane
    /// missing the body leaves it whole and the dialog open.
    pub(super) fn apply_split(&mut self, id: u64, d: SplitDialog, face: Option<SketchPlane>) {
        refresh_cache(&self.bodies, &mut self.cache);
        let plane = match (d.plane, face) {
            (k @ 0..=2, _) => {
                let mut n = [0.0; 3];
                n[k] = 1.0;
                let mut p = [0.0; 3];
                p[k] = d.at;
                Some((
                    nurbix_nurbs::Vec3::new(p[0], p[1], p[2]),
                    nurbix_nurbs::Vec3::new(n[0], n[1], n[2]),
                ))
            }
            (_, Some(SketchPlane::Custom { origin, normal, .. })) => Some((
                nurbix_nurbs::Vec3::new(origin[0], origin[1], origin[2]),
                nurbix_nurbs::Vec3::new(normal[0], normal[1], normal[2]),
            )),
            _ => None,
        };
        let (Some((p, n)), Some(body), Some(built)) = (
            plane,
            self.bodies.iter().find(|b| b.id == id).cloned(),
            self.cache.get(id).cloned(),
        ) else {
            return;
        };
        let before = self.bodies.clone();
        let wanted = if d.keep == 3 {
            vec![(3, part_faces_by_plane(&body, &built, p, n), "")]
        } else {
            let (plus, minus) = split_by_plane(&body, &built, p, n);
            vec![(1, plus, " +"), (2, minus, " −")]
        };
        let mut made = Vec::new();
        for (k, geom, mark) in wanted {
            if d.keep == 0 || d.keep == k {
                let new = self.add(geom, [0.0; 3]);
                if let Some(x) = self.bodies.iter_mut().find(|x| x.id == new) {
                    x.name = format!("{}{mark}", body.name);
                    x.color = body.color;
                    x.density = body.density;
                }
                made.push(new);
            }
        }
        if let Some(x) = self.bodies.iter_mut().find(|x| x.id == id) {
            x.visible = false;
        }
        // each half is the body cut by a box: its values stay bound
        for m in &made {
            crate::params::carry(&mut self.settings.bindings, id, *m, &[]);
        }
        self.selected = made.first().copied();
        self.push_undo(before);
        self.upload_pending = true;
        self.status = match d.keep {
            3 => tf!("Faces of {} split", body.name),
            _ => tf!("Split {} into {} bodies", body.name, made.len()),
        };
        let least = 1e-9 * built.volume.abs().max(1e-300);
        self.on_trial(made, least, move |app| {
            app.selected = Some(id);
            app.split = Some(d);
            app.status = tr("The plane does not cut the body").into();
        });
    }

    pub(super) fn round_dialog_ui(&mut self, ctx: &egui::Context) {
        let Some((chamfer, mut size)) = self.round else {
            return;
        };
        let (mut apply, mut close) = (false, false);
        // (the edges picked meanwhile count too: a click in the view adds one, see `viewport`)
        let edges = self.picked_edges().map_or(0, |(_, set)| set.len());
        let several = edges > 1;
        if several {
            self.round_end = None;
        }
        crate::ui::task_window(if self.round_corner {
            tr("Round corner")
        } else if several && chamfer {
            tr("Chamfer edges")
        } else if several {
            tr("Fillet edges")
        } else if chamfer {
            tr("Chamfer edge")
        } else {
            tr("Fillet edge")
        })
        .show(ctx, |ui| {
            if chamfer {
                self.bevel_kind_ui(ui, size);
            }
            ui.horizontal_wrapped(|ui| {
                ui.label(if chamfer {
                    tr("Distance")
                } else {
                    tr("Radius")
                });
                ui.add(crate::units::len(&mut size).speed(0.05).range(1e-4..=1e6));
            });
            if chamfer {
                self.bevel_second_ui(ui);
            }
            if !self.round_corner {
                ui.weak(match edges {
                    0 => tr("Click the edges in the view").to_string(),
                    1 => tr("1 edge: click more in the view to add them").to_string(),
                    n => tf!("{} edges: click one to add it or take it out", n),
                });
                let uneven = chamfer && self.round_bevel.is_some();
                if uneven {
                    self.round_end = None;
                }
                let mut variable = self.round_end.is_some();
                if ui
                    .add_enabled(
                        !several && !uneven,
                        egui::Checkbox::new(
                            &mut variable,
                            tr("Variable (different size at the end)"),
                        ),
                    )
                    .on_disabled_hover_text(if uneven {
                        tr("A variable size goes with a chamfer alike on both faces")
                    } else {
                        tr("A variable size applies to one edge")
                    })
                    .changed()
                {
                    self.round_end = variable.then_some(size);
                }
                if let Some(end) = self.round_end.as_mut() {
                    ui.horizontal_wrapped(|ui| {
                        ui.label(tr("End size"));
                        ui.add(crate::units::len(end).speed(0.05).range(1e-4..=1e6));
                    });
                }
                if !chamfer {
                    ui.add_enabled(
                        self.round_end.is_none(),
                        egui::Checkbox::new(
                            &mut self.round_smooth,
                            tr("Curvature continuous (G2)"),
                        ),
                    )
                    .on_hover_text(tr(SMOOTH))
                    .on_disabled_hover_text(tr("A variable size applies to one edge"));
                }
                // (several edges always take what runs on smoothly from them along)
                let mut always = true;
                ui.add_enabled(
                    self.round_end.is_none() && !several && !uneven,
                    egui::Checkbox::new(
                        if several || uneven { &mut always } else { &mut self.round_chain },
                        tr("Tangent chain"),
                    ),
                )
                .on_hover_text(tr(
                    "Also round the edges that run on smoothly from this one",
                ))
                .on_disabled_hover_text(if several {
                    tr("With several edges, those that run on smoothly from them are always rounded too")
                } else if uneven {
                    tr("The edges that run on smoothly are always taken along here")
                } else {
                    tr("A variable size applies to one edge")
                });
                if let Some((_, chain)) = &self.round_chain_edges {
                    if chain.len() > edges {
                        ui.weak(tf!("{} edges with the tangent chains", chain.len()));
                    }
                }
            }
            ui.horizontal_wrapped(|ui| {
                apply = ui
                    .add_enabled(edges > 0 || self.round_corner, egui::Button::new(tr("Apply")))
                    .clicked();
                close = ui.button(tr("Close")).clicked();
            });
        });
        self.round = if close || apply {
            None
        } else {
            Some((chamfer, size))
        };
        let bevel = self.round_bevel.filter(|_| chamfer && !self.round_corner);
        let chain = (self.round_chain || several || bevel.is_some())
            && self.round_end.is_none()
            && !self.round_corner;
        if close || apply {
            let corner = std::mem::take(&mut self.round_corner);
            if close {
                self.round_end = None;
            }
            if apply {
                if corner {
                    self.apply_corner(size);
                } else {
                    let size_end = self.round_end.take();
                    self.apply_round(crate::model::Rounding {
                        size,
                        size_end,
                        chamfer,
                        bevel,
                        smooth: self.round_smooth && !chamfer && size_end.is_none(),
                        chain,
                    });
                }
            }
        }
        self.show_round_chain(self.round.is_some() && chain);
        self.find_bevel_marks(self.round.map(|r| r.1).zip(bevel));
    }

    /// The sharp edges of the picked face, for Fillet and Chamfer started on a face: picked as if
    /// clicked one by one. Whether there are any.
    pub(super) fn pick_edges_of_face(&mut self) -> bool {
        let Some((id, fi)) = self.selected_face else {
            return false;
        };
        let Some(part) = self.part_of(id) else {
            return false;
        };
        let sharp = nurbix_brep::sharp_edges_of(&part, fi);
        if sharp.is_empty() {
            return false;
        }
        let rev = self.bodies.iter().find(|b| b.id == id).map_or(0, |b| b.rev);
        self.selected = Some(id);
        self.selected_edge = sharp.last().map(|&e| (id, e));
        self.edge_set = Some((id, rev, sharp));
        // (edges are clicked on from here)
        (self.edge_mode, self.face_mode) = (true, false);
        self.selected_face = None;
        self.upload_pending = true;
        true
    }

    /// Highlight the tangent chains of the picked edges (or stop).
    pub(super) fn show_round_chain(&mut self, on: bool) {
        let key = self.picked_edges().and_then(|(id, set)| {
            let b = self.bodies.iter().find(|b| b.id == id)?;
            Some((id, set, b.rev))
        });
        let want = key.filter(|_| on);
        if want.as_ref() == self.round_chain_edges.as_ref().map(|(k, _)| k) {
            return;
        }
        self.round_chain_edges = want.and_then(|key| {
            let part = self.part_of(key.0)?;
            let chains = key.1.iter();
            let mut all: Vec<usize> = chains
                .flat_map(|&ei| nurbix_brep::fillet_chain_edges(&part, ei))
                .collect();
            all.sort_unstable();
            all.dedup();
            Some((key, all))
        });
        self.upload_pending = true;
    }

    pub(super) fn apply_corner(&mut self, size: f64) {
        let Some((id, v)) = self.selected_corner else {
            return;
        };
        let Some(idx) = self.bodies.iter().position(|b| b.id == id) else {
            return;
        };
        let Some(part) = self.part_of(id) else {
            self.status = tr("This body has no B-Rep edges").into();
            return;
        };
        let vertex = nurbix_nurbs::Vec3::new(v[0], v[1], v[2]);
        let geom = Geometry::FilletCorner {
            base: Arc::new(Operand {
                geom: self.bodies[idx].geom.clone(),
                xf: nurbix_brep::Xform::IDENTITY,
            }),
            vertex: v,
            size,
        };
        self.change_body(
            tr("Corner round").into(),
            id,
            move || match nurbix_brep::fillet_corner(&part, vertex, size) {
                Ok(_) => Ok((geom, tr("Corner rounded").into())),
                Err(e) => Err(tf!("Cannot round this corner: {}", e)),
            },
        );
    }

    /// Modify ▸ Merge faces on one surface: the selected body's faces on one surface made one
    /// (a solid read from a file split by its writer; booleans do it themselves). The body keeps
    /// the merged solid as its geometry.
    pub(super) fn unify_selected(&mut self) {
        let Some(id) = self.selected else {
            return;
        };
        // PMI points at faces by their number
        if self.pmi.contains_key(&id) {
            self.status =
                tr("This body carries PMI that refers to its faces: they are kept").into();
            return;
        }
        let Some(part) = self.part_of(id) else {
            self.status = tr("This body has no B-Rep edges").into();
            return;
        };
        self.change_body(tr("Merge faces").into(), id, move || {
            let out = nurbix_brep::unify(&part);
            let (was, now) = (part.faces.len(), out.faces.len());
            // a solid that closed must still close
            let closes = |p: &nurbix_brep::Part| {
                let (mut m, rep) =
                    nurbix_brep::tessellate_part(p, &nurbix_brep::TessParams::for_part(p));
                m.weld(1e-6 * p.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length()));
                rep.failed_faces == 0 && m.is_watertight()
            };
            if now != was && closes(&part) && !closes(&out) {
                return Err(tr(
                    "Merging the faces would leave the solid open: it is kept as it is",
                )
                .into());
            }
            if now == was && out.edges().len() == part.edges().len() {
                return Err(tf!("No faces to merge ({} faces)", was));
            }
            Ok((
                Geometry::Brep(Arc::new(out)),
                tf!("Merged faces: {} → {}", was, now),
            ))
        });
    }

    /// Modify ▸ Mesh to solid: the selected mesh body made a solid of planes, cylinders, cones,
    /// spheres and tori
    /// where its triangles lie on them, faces of triangles elsewhere.
    /// A modelled thread cut from the picked circular edge into its shaft or hole.
    pub(super) fn apply_thread(&mut self) {
        let Some((id, ei)) = self.selected_edge else {
            self.status = tr("Thread: pick a circular edge (View ▸ Select edges)").into();
            return;
        };
        let Some(body) = self.bodies.iter().find(|b| b.id == id) else {
            return;
        };
        let Some(part) = self.part_of(id) else {
            self.status = tr("Thread: the body has no exact boundary").into();
            return;
        };
        let thread = match crate::thread::Thread::from_edge(&part, ei, &body.world_xform()) {
            Ok(t) => t,
            Err(e) => {
                self.status = tf!("Thread: {}", crate::i18n::tr_said(e));
                return;
            }
        };
        let name = thread.name();
        let before = self.bodies.clone();
        let tool = self.add(Geometry::Thread(thread), [0.0; 3]);
        if let Some(t) = self.bodies.iter_mut().find(|b| b.id == tool) {
            t.name = tf!("Thread {}", name);
        }
        if !self.combine(id, tool, BoolOp::Subtract) {
            self.bodies = before;
            return;
        }
        self.selected_edge = None;
        self.push_undo(before);
        self.status = tf!("Thread {} cut; its size and length are in Properties", name);
    }

    /// Modify ▸ Repair mesh / Smooth mesh on the selected mesh body.
    pub(super) fn repair_mesh(&mut self, smooth: bool) {
        let Some(id) = self.selected else {
            return;
        };
        let Some(idx) = self.bodies.iter().position(|b| b.id == id) else {
            return;
        };
        let Geometry::Mesh(m) = &self.bodies[idx].geom else {
            self.status = tr("Select a mesh body (read from STL, OBJ, 3MF or JT)").into();
            return;
        };
        let m = m.clone();
        let label = tr(if smooth { "Smooth mesh" } else { "Repair mesh" });
        self.change_body(label.into(), id, move || {
        let mut mesh = (*m).clone();
        let size = mesh
            .bounds()
            .map_or(1.0, |(lo, hi)| (hi - lo).length())
            .max(1e-9);
        let msg = if smooth {
            mesh.weld(size * 1e-7);
            nurbix_mesh::heal::taubin(&mut mesh, 10, 0.5, -0.53);
            tr("Mesh smoothed (10 Taubin steps)").to_string()
        } else {
            let rep = nurbix_mesh::heal::heal(&mut mesh, size * 1e-7);
            let after = nurbix_mesh::heal::check(&mesh);
            let mut msg = tf!(
                "Repair mesh: {} points welded, {} degenerate and {} repeated triangles dropped, {} turned, {} holes filled",
                rep.welded,
                rep.degenerate_removed,
                rep.duplicates_removed,
                rep.flipped,
                rep.holes_filled
            );
            msg += &if after.is_sound() {
                tr("; the mesh is closed and sound").to_string()
            } else {
                tf!(
                    "; left: {} open edges, {} edges of 3+ triangles, {} crossing triangle pairs",
                    after.open_edges,
                    after.nonmanifold_edges,
                    after.self_intersections
                )
            };
            msg
        };
        Ok((Geometry::Mesh(Arc::new(mesh)), msg))
        });
    }

    pub(super) fn mesh_to_solid(&mut self) {
        let Some(id) = self.selected else {
            return;
        };
        let Some(idx) = self.bodies.iter().position(|b| b.id == id) else {
            return;
        };
        let Geometry::Mesh(m) = &self.bodies[idx].geom else {
            self.status =
                tr("Mesh to solid: select a mesh body (read from STL, OBJ, 3MF or JT)").into();
            return;
        };
        let m = m.clone();
        let name = self.bodies[idx].name.clone();
        self.change_body(tr("Mesh to solid").into(), id, move || {
            let mut mesh = (*m).clone();
            let size = mesh
                .bounds()
                .map_or(1.0, |(lo, hi)| (hi - lo).length())
                .max(1e-9);
            mesh.weld(size * 1e-7);
            if !mesh.is_watertight() {
                return Err(tr("Mesh to solid: the mesh is not closed").into());
            }
            let (part, count) =
                nurbix_brep::mesh_to_brep(&mesh.vertices, &mesh.triangles, &name, 2e-5 * size);
            let (mut check, rep) =
                nurbix_brep::tessellate_part(&part, &nurbix_brep::TessParams::for_part(&part));
            check.weld(size * 1e-7);
            if rep.failed_faces > 0 || !check.is_watertight() {
                return Err(
                    tr("Mesh to solid: the solid would not close; the mesh is kept").into(),
                );
            }
            let said = tf!(
                "Mesh to solid: {} planes, {} cylinders, {} cones, {} spheres, {} tori, {} faces of triangles",
                count.planes,
                count.cylinders,
                count.cones,
                count.spheres,
                count.tori,
                count.facets
            );
            let exact = count.planes + count.cylinders + count.cones + count.spheres + count.tori;
            let said = match count.facets > exact && mesh.triangles.len() > 2000 {
                true => format!(
                    "{said}. {}",
                    tr("The mesh looks like a scan: Modify ▸ Faces of a scan makes more of it.")
                ),
                false => said,
            };
            Ok((Geometry::Brep(Arc::new(part)), said))
        });
    }

    pub(super) fn apply_round(&mut self, how: crate::model::Rounding) {
        let Some((id, edges)) = self.picked_edges() else {
            return;
        };
        let Some(idx) = self.bodies.iter().position(|b| b.id == id) else {
            return;
        };
        let Some(part) = self.part_of(id) else {
            self.status = tr("This body has no B-Rep edges").into();
            return;
        };
        let refs: Vec<_> = (edges.iter())
            .map(|&e| nurbix_brep::EdgeRef::of(&part, e))
            .collect();
        let several = refs.len() > 1;
        let how = crate::model::Rounding {
            size_end: how.size_end.filter(|_| !several),
            chain: how.chain || several,
            ..how
        };
        let chamfer = how.chamfer;
        let geom = Geometry::Fillet {
            base: Arc::new(Operand {
                geom: self.bodies[idx].geom.clone(),
                xf: nurbix_brep::Xform::IDENTITY,
            }),
            edge: refs[0],
            size: how.size,
            size_end: how.size_end,
            chamfer,
            bevel: how.bevel,
            smooth: how.smooth,
            chain: how.chain,
            more: refs[1..].to_vec(),
        };
        let label = tr(if chamfer { "Chamfer" } else { "Fillet" });
        // worked out once up front so a failure can be told instead of emptying the body
        self.change_body(label.into(), id, move || {
            let attempt = crate::model::round_edges(&part, &refs, how);
            let said = tr(if chamfer {
                "Chamfer applied"
            } else {
                "Fillet applied"
            });
            match attempt {
                Ok(_) => Ok((geom, said.into())),
                Err(e) if several => Err(tf!("Cannot round these edges together: {}", e)),
                Err(e) => Err(tf!("Cannot round this edge: {}", e)),
            }
        });
    }

    pub(super) fn shell_dialog_ui(&mut self, ctx: &egui::Context) {
        let Some(mut t) = self.shell_dialog else {
            return;
        };
        let (mut apply, mut close) = (false, false);
        crate::ui::task_window(tr("Shell")).show(ctx, |ui| {
            ui.horizontal_wrapped(|ui| {
                ui.label(tr("Wall thickness"));
                ui.add(crate::units::len(&mut t).speed(0.05).range(1e-4..=1e6));
            });
            ui.weak(match self.selected_face {
                Some(_) => "The selected face is removed (open).",
                None => "No face selected: the cavity stays closed.",
            });
            ui.horizontal_wrapped(|ui| {
                apply = ui.button(tr("Apply")).clicked();
                close = ui.button(tr("Close")).clicked();
            });
        });
        self.shell_dialog = if close || apply { None } else { Some(t) };
        if apply {
            self.start_shell(t);
        }
    }

    /// The selected body, its part and the faces left open (the selected face of that body) for
    /// a shell.
    pub(super) fn shell_request(
        &mut self,
    ) -> Option<(u64, Arc<nurbix_brep::Part>, Vec<crate::model::PlaneRef>)> {
        let id = self.selected?;
        let Some(part) = self.part_of(id) else {
            self.status = tr("This body has no B-Rep faces").into();
            return None;
        };
        let open: Vec<crate::model::PlaneRef> = self
            .selected_face
            .filter(|(bid, _)| *bid == id)
            .and_then(|(_, fi)| crate::model::PlaneRef::of(&part, fi))
            .into_iter()
            .collect();
        Some((id, part, open))
    }

    /// Shell the selected body, waiting for the result.
    pub(super) fn apply_shell(&mut self, thickness: f64) {
        let Some((id, part, open)) = self.shell_request() else {
            return;
        };
        let faces: Vec<usize> = open.iter().filter_map(|r| r.resolve(&part)).collect();
        match nurbix_brep::shell_body(&part, thickness, &faces) {
            Ok(_) => {
                let uneven = nurbix_brep::shell_is_uneven(&part, thickness, &faces);
                self.commit_shell(id, thickness, open, uneven);
            }
            Err(e) => self.status = tf!("Cannot shell this body: {}", e),
        }
    }

    /// Shell the selected body in the background; the body changes once the shell is found
    /// (see [`Self::poll_shell`]).
    pub(super) fn start_shell(&mut self, thickness: f64) {
        if self.shell_job.is_some() {
            self.status = tr("A shell is still being worked out").into();
            return;
        }
        let Some((id, part, open)) = self.shell_request() else {
            return;
        };
        let Some(rev) = self.bodies.iter().find(|b| b.id == id).map(|b| b.rev) else {
            return;
        };
        let faces: Vec<usize> = open.iter().filter_map(|r| r.resolve(&part)).collect();
        let rx = self.work.spawn(
            work::SHELL,
            tr("Shelling").into(),
            move |_| {
                // the result stays in the shell's memory: building the body takes it from there
                nurbix_brep::shell_body(&part, thickness, &faces)
                    .map(|_| nurbix_brep::shell_is_uneven(&part, thickness, &faces))
                    .map_err(|e| e.to_string())
            },
            || Err("the work stopped".into()),
        );
        self.shell_job = Some(ShellJob {
            id,
            rev,
            thickness,
            open,
            rx,
        });
        self.status.clear();
    }

    /// Take the outcome of a background shell once it is there.
    pub(super) fn poll_shell(&mut self, ctx: &egui::Context) {
        let Some(job) = &self.shell_job else { return };
        let outcome = match job.rx.try_recv() {
            Ok(outcome) => outcome,
            Err(std::sync::mpsc::TryRecvError::Empty) => {
                ctx.request_repaint_after(std::time::Duration::from_millis(100));
                return;
            }
            Err(std::sync::mpsc::TryRecvError::Disconnected) => Err("the work stopped".into()),
        };
        let Some(job) = self.shell_job.take() else {
            return;
        };
        let unchanged = self
            .bodies
            .iter()
            .any(|b| b.id == job.id && b.rev == job.rev);
        match outcome {
            _ if self.work.cancelled(work::SHELL) => {
                self.status = tf!("{}: cancelled", tr("Shelling"));
            }
            Ok(uneven) if unchanged => {
                self.commit_shell(job.id, job.thickness, job.open, uneven);
            }
            Ok(_) => self.status = tr("Shell dropped: the body changed meanwhile").into(),
            Err(e) => self.status = tf!("Cannot shell this body: {}", e),
        }
        ctx.request_repaint();
    }

    /// Turn body `id` into its shell (`uneven`: its walls are known not to be right everywhere).
    pub(super) fn commit_shell(
        &mut self,
        id: u64,
        thickness: f64,
        open: Vec<crate::model::PlaneRef>,
        uneven: bool,
    ) {
        let Some(idx) = self.bodies.iter().position(|b| b.id == id) else {
            return;
        };
        let before = self.bodies.clone();
        let rev = self.rev();
        self.bodies[idx].geom = Geometry::Shell {
            base: Arc::new(Operand {
                geom: self.bodies[idx].geom.clone(),
                xf: nurbix_brep::Xform::IDENTITY,
            }),
            thickness,
            open,
        };
        self.bodies[idx].rev = rev;
        self.selected_face = None;
        self.push_undo(before);
        self.upload_pending = true;
        self.status = match uneven {
            true => tr("Shell applied, but its wall is not even in every corner: measure it there"),
            false => tr("Shell applied"),
        }
        .into();
    }

    pub(super) fn pattern_dialog_ui(&mut self, ctx: &egui::Context) {
        let Some(mut d) = self.pattern else { return };
        let (mut apply, mut close) = (false, false);
        crate::ui::task_window(tr("Pattern")).show(ctx, |ui| {
            ui.horizontal_wrapped(|ui| {
                ui.radio_value(&mut d.circular, false, tr("Linear"));
                ui.radio_value(&mut d.circular, true, tr("Circular"));
            });
            ui.horizontal_wrapped(|ui| {
                ui.label(tr("Count"));
                ui.add(egui::DragValue::new(&mut d.count).range(2..=500));
            });
            if d.circular {
                ui.horizontal_wrapped(|ui| {
                    ui.label(tr("Axis"));
                    for v in &mut d.axis {
                        ui.add(crate::units::len(v).speed(0.1));
                    }
                });
                ui.horizontal_wrapped(|ui| {
                    ui.label(tr("Total angle (°)"));
                    ui.add(
                        egui::DragValue::new(&mut d.angle)
                            .speed(1.0)
                            .range(1.0..=360.0),
                    );
                });
            } else {
                ui.horizontal_wrapped(|ui| {
                    ui.label(tr("Step"));
                    for v in &mut d.offset {
                        ui.add(crate::units::len(v).speed(0.1));
                    }
                });
            }
            ui.horizontal_wrapped(|ui| {
                apply = ui.button(tr("Apply")).clicked();
                close = ui.button(tr("Close")).clicked();
            });
        });
        self.pattern = if close || apply { None } else { Some(d) };
        if apply {
            self.apply_pattern(d);
        }
    }

    pub(super) fn apply_pattern(&mut self, d: PatternDialog) {
        let Some(src) = self
            .selected
            .and_then(|id| self.bodies.iter().find(|b| b.id == id).cloned())
        else {
            return;
        };
        let before = self.bodies.clone();
        let n = d.count.max(2);
        // a full turn must not repeat the first copy
        let step = if d.angle >= 359.999 {
            d.angle / n as f64
        } else {
            d.angle / (n - 1) as f64
        };
        if let Some(unit) = self.component_around(&src) {
            // of a component: more of it
            let params = self.param_state();
            let at = self.bodies.assembly.comp(unit).map(|c| c.at);
            let offset = nurbix_nurbs::Vec3::new(d.offset[0], d.offset[1], d.offset[2]);
            for i in 1..n {
                let by = if d.circular {
                    let [x, y, z] = d.axis;
                    let axis = nurbix_nurbs::Vec3::new(x, y, z);
                    let axis = axis * (1.0 / axis.length().max(1e-12));
                    let turn = (step * i as f64).to_radians();
                    nurbix_brep::Xform::rotation_about(axis, turn)
                } else {
                    nurbix_brep::Xform::translation(offset * i as f64)
                };
                if at
                    .and_then(|at| self.insert_like(unit, at.then(&by)))
                    .is_none()
                {
                    break;
                }
            }
            self.push_undo_with(before, params);
            self.upload_pending = true;
            self.status = tf!("Pattern: {} instances", n);
            return;
        }
        for i in 1..n {
            let mut copy = if d.circular {
                src.rotated_about(d.axis, step * i as f64)
            } else {
                let mut c = src.clone();
                c.mates.clear();
                for k in 0..3 {
                    c.pos[k] += d.offset[k] * i as f64;
                }
                c
            };
            copy.id = self.next_id;
            self.next_id += 1;
            copy.rev = self.rev();
            copy.name = format!("{} #{}", src.name, i + 1);
            self.cache.same_shape(&src, copy.id, copy.rev);
            self.bodies.push(copy);
        }
        self.push_undo(before);
        self.upload_pending = true;
        self.status = tf!("Pattern: {} instances", n);
    }

    pub(super) fn apply_boolean(&mut self, a: u64, b: u64, op: BoolOp) {
        let before = self.bodies.clone();
        if self.combine(a, b, op) {
            self.push_undo(before);
            self.bool_dialog = None;
            self.upload_pending = true;
            self.status = tf!("{} done", tr(op_name(op)));
        }
    }

    /// Replace bodies `a` and `b` by their boolean combination (no undo bookkeeping).
    pub(super) fn combine(&mut self, a: u64, b: u64, op: BoolOp) -> bool {
        let operand = |bodies: &[Body], id: u64| {
            bodies.iter().find(|x| x.id == id).map(|x| Operand {
                geom: x.geom.clone(),
                xf: x.world_xform(),
            })
        };
        let (Some(oa), Some(mut ob)) = (operand(&self.bodies, a), operand(&self.bodies, b)) else {
            return false;
        };
        // a sketch on a face of the first body goes with that face in the result
        if let Some(geom) = crate::derived::joined(&ob.geom, a) {
            ob.geom = geom;
        }
        let name = tr(op_name(op)).to_string();
        // values bound in either body stay bound in the result: the first body's geometry is
        // its main line, the second's sits under the boolean on top of it
        let under_b = [crate::params::line_len(&oa.geom) as u32];
        let id = self.add(
            Geometry::Boolean {
                a: Arc::new(oa),
                b: Arc::new(ob),
                op,
            },
            [0.0; 3],
        );
        crate::params::carry(&mut self.settings.bindings, a, id, &[]);
        crate::params::carry(&mut self.settings.bindings, b, id, &under_b);
        self.settings.carry_left_out(a, id);
        for x in &mut self.bodies {
            if x.id == a || x.id == b {
                x.visible = false;
                x.used = true;
            }
        }
        if let Some(x) = self.bodies.iter_mut().find(|x| x.id == id) {
            x.name = format!("{name} {id}");
        }
        // what was given to the first body's faces goes on with them
        let given = self.bodies.iter().find(|x| x.id == a);
        let given = given.map(crate::callout::carried).unwrap_or_default();
        if let Some(x) = self.bodies.iter_mut().find(|x| x.id == id) {
            x.callouts = given;
        }
        // what was made from the first body is made from it as it is now
        crate::derived::hand_over(&mut self.bodies, a, id);
        crate::place::hand_over(&mut self.settings.references, a, id);
        let steps = self.settings.drawing.exploded.steps.iter_mut();
        for x in steps.flat_map(|s| &mut s.bodies).filter(|x| **x == a) {
            *x = id;
        }
        for sheet in &mut self.settings.drawing.sheets {
            for x in sheet.bodies.iter_mut().flatten().filter(|x| **x == a) {
                *x = id;
            }
            // (its dimensions measure the same edges and faces of the new body)
            let on = sheet.placed.iter_mut().flat_map(|d| &mut d.of);
            for t in on.filter(|t| t.body == a) {
                t.body = id;
            }
        }
        true
    }
}
