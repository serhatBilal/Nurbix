//! The 3D view: what is drawn and picked in it, sections, the exploded view, saved views.

use super::*;

impl NurbixApp {
    /// A rectangular bar with a bore swept along a line–arc–line path.
    /// The picked edges: those picked together with Ctrl+click when they still hold the picked
    /// edge of the body as it was, else the picked edge alone.
    pub(super) fn picked_edges(&self) -> Option<(u64, Vec<usize>)> {
        let (id, ei) = self.selected_edge?;
        let rev = self.bodies.iter().find(|b| b.id == id).map(|b| b.rev);
        Some(match &self.edge_set {
            Some((sid, at, set)) if *sid == id && Some(*at) == rev && set.contains(&ei) => {
                (id, set.clone())
            }
            _ => (id, vec![ei]),
        })
    }

    /// Ctrl+click on an edge: add it to the picked edges of its body, or take it away.
    pub(super) fn toggle_edge(&mut self, id: u64, ei: usize) {
        let mut set = match self.picked_edges() {
            Some((sid, set)) if sid == id => set,
            _ => Vec::new(),
        };
        if let Some(k) = set.iter().position(|e| *e == ei) {
            set.remove(k);
        } else {
            set.push(ei);
        }
        self.selected_edge = set.last().map(|&e| (id, e));
        self.status = match set.len() {
            0 => tr("No edges picked").into(),
            1 => tr("1 edge picked (Ctrl+click adds more)").into(),
            n => tf!("{} edges picked (Ctrl+click adds or removes one)", n),
        };
        let rev = self.bodies.iter().find(|b| b.id == id).map_or(0, |b| b.rev);
        self.edge_set = (!set.is_empty()).then_some((id, rev, set));
    }

    pub(super) fn fit_view(&mut self) {
        use nurbix_nurbs::Vec3;
        if !self.work.inline && !self.cache.holds(&self.bodies) {
            // once the bodies are built
            self.fit_pending = true;
            return;
        }
        refresh_cache(&self.bodies, &mut self.cache);
        // what is shown: the exploded view's places too
        let bounds = world_bounds(&self.shown_bodies(), &self.cache, true);
        let with = |a: Option<(Vec3, Vec3)>, b: Option<(Vec3, Vec3)>| match (a, b) {
            (Some((a, b)), Some((c, d))) => Some((
                Vec3::new(a.x.min(c.x), a.y.min(c.y), a.z.min(c.z)),
                Vec3::new(b.x.max(d.x), b.y.max(d.y), b.z.max(d.z)),
            )),
            (a, b) => a.or(b),
        };
        let bounds = with(with(bounds, self.scans_shown()), self.regions_shown());
        if let Some((mut lo, mut hi)) = bounds {
            // with the callouts given to them, as they stand beside
            self.refresh_pmi();
            for (id, made) in self.pmi_made.iter().filter(|_| self.show_pmi) {
                let b = self.bodies.iter().find(|b| b.id == *id && b.visible);
                let Some(wx) = b.map(|b| b.world_xform()) else {
                    continue;
                };
                for s in &made.shown {
                    for p in [[s.area[0], s.area[1]], [s.area[2], s.area[3]]] {
                        let p = wx.point(s.at(p));
                        lo = Vec3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z));
                        hi = Vec3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z));
                    }
                }
            }
            self.camera.fit(lo, hi, self.view_aspect);
        }
    }

    /// Turn saved view `vi` of body `id` on: the camera looks along the view's line of sight
    /// with its up (in parallel when the view is), framing the body and the view's callouts,
    /// and only those callouts are drawn. `None` shows every callout again. (The windows the
    /// NIST files give do not frame the views' own callouts, so they are not followed.)
    pub(super) fn set_saved_view(&mut self, view: Option<(u64, usize)>) {
        self.pmi_view = None;
        self.upload_pending = true;
        let Some((id, vi)) = view else { return };
        if !self.work.inline && !self.cache.holds(&self.bodies) {
            self.when_built(move |app| app.set_saved_view(view));
            return;
        }
        refresh_cache(&self.bodies, &mut self.cache);
        let (Some(b), Some(p)) = (
            self.bodies.iter().find(|b| b.id == id),
            self.pmi_shown.get(&id).cloned(),
        ) else {
            return;
        };
        let Some(v) = p.views.get(vi) else { return };
        let wx = b.world_xform();
        let (eye, target) = (wx.point(v.eye), wx.point(v.target));
        let sight = target - eye;
        if sight.length() < 1e-12 {
            return;
        }
        self.camera.aim(target, sight, wx.dir(v.up), sight.length());
        self.camera.ortho = v.parallel;
        // frame what the view shows: the body and its callouts
        let (_, r, u) = self.camera.basis();
        let mut points: Vec<nurbix_nurbs::Vec3> = Vec::new();
        if let Some(built) = self.cache.get(id) {
            points.extend(built.mesh.vertices.iter().map(|q| wx.point(*q)));
        }
        for c in v.callouts.iter().filter_map(|&c| p.callouts.get(c)) {
            points.extend(c.lines.iter().flatten().map(|q| wx.point(*q)));
            points.extend(c.fills.iter().flatten().map(|q| wx.point(*q)));
        }
        if !points.is_empty() {
            let (mut lo, mut hi) = ([f64::MAX; 2], [f64::MIN; 2]);
            for q in &points {
                let d = *q - target;
                let (x, y) = (d.dot(r), d.dot(u));
                lo = [lo[0].min(x), lo[1].min(y)];
                hi = [hi[0].max(x), hi[1].max(y)];
            }
            let centre = target + r * (0.5 * (lo[0] + hi[0])) + u * (0.5 * (lo[1] + hi[1]));
            let half = (0.5 * (hi[1] - lo[1]))
                .max(0.5 * (hi[0] - lo[0]) / self.view_aspect.max(1e-3))
                .max(1e-6)
                * 1.06;
            let dist = half / (self.camera.fov_y / 2.0).tan();
            self.camera.aim(centre, sight, wx.dir(v.up), dist);
        }
        self.pmi_view = Some((id, vi));
    }

    pub(super) fn viewport_ui(&mut self, ui: &mut egui::Ui) {
        let avail = ui.available_size();
        let (rect, resp) = ui.allocate_exact_size(avail, Sense::click_and_drag());
        let aspect = rect.width() / rect.height().max(1.0);
        self.view_aspect = aspect as f64;

        // --- navigation ---
        self.step_view_turn(ui, resp.dragged());
        self.puck_moves(ui, rect);
        self.mover_input(ui, rect, &resp);
        self.net_input(ui, rect, &resp);
        self.free_input(ui, rect, &resp);
        self.pipes_input(ui, rect, &resp);
        self.hose_input(ui, rect, &resp);
        self.harness_input(ui, rect, &resp);
        // (the click that gives a comment its place picks nothing)
        let commenting = self.team_busy();
        self.team_input(ui, rect, &resp);
        self.refresh_pmi();
        let tolerancing = self.tol_input(ui, rect, &resp) || self.look_input(ui, rect, &resp);
        let taken = tolerancing
            || self.mover_busy()
            || self.net_busy()
            || self.free_busy()
            || self.pipes_busy()
            || self.hose_busy()
            || self.harness_busy()
            || commenting
            || self.select_box(ui, rect, &resp);
        let mods = ui.input(|i| i.modifiers);
        let d = resp.drag_delta();
        let drag = [
            PointerButton::Primary,
            PointerButton::Middle,
            PointerButton::Secondary,
        ]
        .into_iter()
        .filter(|b| resp.dragged_by(*b))
        .filter(|b| !(taken && *b == PointerButton::Primary))
        .find_map(|b| crate::nav::drag(crate::nav::style(), b, mods));
        match drag {
            Some(crate::nav::Move::Pan) => {
                self.camera
                    .pan(d.x as f64, d.y as f64, rect.height() as f64);
            }
            Some(crate::nav::Move::Orbit) => self.camera.orbit(d.x as f64, d.y as f64),
            Some(crate::nav::Move::Zoom) => self.camera.zoom(-3.0 * d.y as f64),
            None => {}
        }
        if resp.hovered() {
            let scroll = ui.input(|i| i.smooth_scroll_delta.y);
            if scroll != 0.0 {
                // towards what is under the cursor (the plane of the target where nothing is)
                match ui.input(|i| i.pointer.hover_pos()) {
                    Some(p) => {
                        let nx = ((p.x - rect.left()) / rect.width() * 2.0 - 1.0) as f64;
                        let ny = (1.0 - (p.y - rect.top()) / rect.height() * 2.0) as f64;
                        let (o, dir) = self.camera.ray(nx, ny, aspect as f64);
                        let at = pick_hit(&self.shown_bodies(), &self.cache, o, dir).map_or_else(
                            || self.camera.on_target_plane(nx, ny, aspect as f64),
                            |(_, at)| at,
                        );
                        self.camera.zoom_at(scroll as f64, at);
                    }
                    None => self.camera.zoom(scroll as f64),
                }
            }
        }

        // --- picking ---
        self.view_menu(ui, rect, &resp);
        let rounding = self.round.is_some() && !self.round_corner;
        if taken || self.net_tool.is_some() || self.free_tool.is_some() {
            // (a click on a handle picks nothing behind it, nor one beside the control points)
        } else if resp.clicked_by(PointerButton::Primary)
            && (self.wire_tool.as_ref().is_some_and(|d| d.takes_points())
                || self.skeleton_takes_points())
        {
            if let Some(p) = resp.interact_pointer_pos() {
                let (o, dir) = self.view_ray(rect, p);
                let (w, h) = (rect.width() as f64, rect.height() as f64);
                let cam = self.camera.clone();
                let project = move |v: nurbix_nurbs::Vec3| cam.project(v, w, h);
                let cursor = [(p.x - rect.left()) as f64, (p.y - rect.top()) as f64];
                let shown = self.shown_bodies();
                let at = pick_snap(&shown, &self.cache, &project, cursor, 12.0, 6.0)
                    .or_else(|| pick_hit(&shown, &self.cache, o, dir).map(|(_, pt)| pt));
                drop(shown);
                match self.skeleton_takes_points() {
                    true => self.skeleton_point(at),
                    false => self.wire_point(at),
                }
            }
        } else if resp.clicked_by(PointerButton::Primary)
            && resp
                .interact_pointer_pos()
                .is_some_and(|p| self.framing_click(rect, p))
        {
            // (a joint of the frame being made)
        } else if resp.clicked_by(PointerButton::Primary)
            && self.fitting.is_some()
            && resp
                .interact_pointer_pos()
                .is_some_and(|p| self.fitting_click(rect, p))
        {
            // (a corner or an end that gets a plate, a seam)
        } else if resp.clicked_by(PointerButton::Primary)
            && self.pipes.is_some()
            && resp
                .interact_pointer_pos()
                .is_some_and(|p| self.pipes_click(rect, p))
        {
            // (an opening or a point of a pipe)
        } else if resp.clicked_by(PointerButton::Primary)
            && self.hose.is_some()
            && resp
                .interact_pointer_pos()
                .is_some_and(|p| self.hose_click(rect, p))
        {
            // (an opening or a point of a hose)
        } else if resp.clicked_by(PointerButton::Primary)
            && self.harness.is_some()
            && resp
                .interact_pointer_pos()
                .is_some_and(|p| self.harness_click(rect, p))
        {
            // (a connector or a bundle of a cable harness)
        } else if resp.clicked_by(PointerButton::Primary)
            && resp
                .interact_pointer_pos()
                .is_some_and(|p| self.scans_click(rect, p))
        {
            // (a place on a scan, or the same one on what it is laid onto)
        } else if resp.clicked_by(PointerButton::Primary)
            && resp
                .interact_pointer_pos()
                .is_some_and(|p| self.regions_click(rect, p))
        {
            // (a face found of a scan)
        } else if resp.clicked_by(PointerButton::Primary)
            && self.infill.is_some()
            && resp
                .interact_pointer_pos()
                .is_some_and(|p| self.infill_click(rect, p))
        {
            // (a face the lattice is open at)
        } else if resp.clicked_by(PointerButton::Primary)
            && resp
                .interact_pointer_pos()
                .is_some_and(|p| self.mate_click(rect, p, mods.command))
        {
            // (a face or an edge to mate)
        } else if resp.clicked_by(PointerButton::Primary)
            && self.feature_pattern.is_some()
            && resp
                .interact_pointer_pos()
                .is_some_and(|p| self.pattern_click(rect, p))
        {
            // (a copy left out or taken back, a point added)
        } else if resp.clicked_by(PointerButton::Primary) && self.face_mode {
            if let Some(p) = resp.interact_pointer_pos() {
                let hit = self.face_at(rect, p);
                self.face_hit = hit.map(|(_, _, p)| p);
                self.selected_face = hit.map(|(id, f, _)| (id, f));
                if let Some((id, _)) = self.selected_face {
                    self.selected = Some(id);
                }
                self.upload_pending = true;
            }
        } else if resp.clicked_by(PointerButton::Primary) && self.measure_mode {
            if let Some(p) = resp.interact_pointer_pos() {
                let nx = ((p.x - rect.left()) / rect.width() * 2.0 - 1.0) as f64;
                let ny = (1.0 - (p.y - rect.top()) / rect.height() * 2.0) as f64;
                let (o, dir) = self.camera.ray(nx, ny, aspect as f64);
                // corners and edges win over the surface point behind them
                let (w, h) = (rect.width() as f64, rect.height() as f64);
                let cam = self.camera.clone();
                let project = move |v: nurbix_nurbs::Vec3| cam.project(v, w, h);
                let cursor = [(p.x - rect.left()) as f64, (p.y - rect.top()) as f64];
                let shown = self.shown_bodies();
                let snapped = pick_snap(&shown, &self.cache, &project, cursor, 12.0, 6.0);
                let hit =
                    snapped.or_else(|| pick_hit(&shown, &self.cache, o, dir).map(|(_, pt)| pt));
                drop(shown);
                if let Some(pt) = hit {
                    if self.measure.len() >= 3 {
                        self.measure.clear();
                    }
                    self.measure.push(pt);
                }
            }
        } else if resp.clicked_by(PointerButton::Primary) && (self.edge_mode || rounding) {
            if let Some(p) = resp.interact_pointer_pos() {
                let (w, h) = (rect.width() as f64, rect.height() as f64);
                let cam = self.camera.clone();
                let project = move |v: nurbix_nurbs::Vec3| cam.project(v, w, h);
                let cursor = [(p.x - rect.left()) as f64, (p.y - rect.top()) as f64];
                let hit = self.edge_at(rect, p);
                // Shift+click collects the edge as a curve for surfaces, Ctrl+click adds it
                // to (or takes it from) the picked edges; so does a plain click while edges are
                // being rounded or chamfered
                let collect = ui.input(|i| i.modifiers.shift);
                let add = ui.input(|i| i.modifiers.command) || rounding;
                if collect {
                    if let Some((id, ei)) = hit {
                        self.pick_curve(id, ei);
                    }
                } else if add {
                    if let Some((id, ei)) = hit {
                        self.toggle_edge(id, ei);
                    }
                    self.selected_corner = None;
                } else {
                    self.selected_edge = hit;
                    self.edge_set = None;
                    self.selected_corner = None;
                }
                if let Some((id, _)) = hit.filter(|_| add && !collect) {
                    self.selected = Some(id);
                }
                if let Some((id, ei)) = hit.filter(|_| !collect && !add) {
                    self.selected = Some(id);
                    // clicking close to an end of the edge picks that corner as well
                    let wx = self
                        .shown_bodies()
                        .iter()
                        .find(|b| b.id == id)
                        .map(|b| b.world_xform());
                    if let (Some(wx), Some(poly)) =
                        (wx, self.cache.get(id).and_then(|c| c.edge_polys.get(ei)))
                    {
                        let ends = [poly.first().copied(), poly.last().copied()];
                        let nearest = ends
                            .into_iter()
                            .flatten()
                            .filter_map(|v| {
                                let s = project(wx.point(v))?;
                                let d = (s[0] - cursor[0]).hypot(s[1] - cursor[1]);
                                (d <= 16.0).then_some((d, v))
                            })
                            .min_by(|a, b| a.0.total_cmp(&b.0));
                        if let Some((_, v)) = nearest {
                            self.selected_corner = Some((id, [v.x, v.y, v.z]));
                            self.status = tr("Corner picked: Modify > Round corner…").into();
                        }
                    }
                }
                self.upload_pending = true;
            }
        } else if resp.clicked_by(PointerButton::Primary) {
            if let Some(p) = resp.interact_pointer_pos() {
                self.pick_click(rect, p, mods.command);
            }
        }

        self.film_lead(f64::from(aspect));

        // --- scene upload & draw ---
        if self.upload_pending || self.scene.is_none() {
            if self.analysis == Analysis::Draft {
                let key = self.draft_fingerprint();
                if key != self.draft_key {
                    self.curv.retain(|k, _| k.2 != Analysis::Draft);
                    self.draft_key = key;
                }
            }
            fill_curvature(
                &self.bodies,
                &self.cache,
                self.analysis,
                self.draft_params(),
                &mut self.curv,
            );
            let picked = self.picked_edges();
            let picked = picked.map(|(id, set)| match &self.round_chain_edges {
                Some(((cid, of, _), chains)) if (*cid, of) == (id, &set) => (id, chains.clone()),
                _ => (id, set),
            });
            let faces = self
                .tol_faces()
                .or_else(|| self.selected_face.map(|(id, f)| (id, vec![f])));
            let mut shown = self.shown_bodies();
            let studied = self.fea_bodies();
            if !studied.is_empty() {
                (shown.to_mut().iter_mut())
                    .filter(|b| studied.contains(&b.id))
                    .for_each(|b| b.visible = false);
            }
            if self.changes_shown().is_some() {
                (shown.to_mut().iter_mut()).for_each(|b| b.visible = false);
            }
            if let Some((_, _, false)) = self.job_drawn().or_else(|| self.lathe_drawn()) {
                // the material stands in for the bodies it is cut into
                let ids = match self.lathe_part() {
                    Some(id) => vec![id],
                    None => self.job_parts(),
                };
                (shown.to_mut().iter_mut())
                    .filter(|b| ids.contains(&b.id))
                    .for_each(|b| b.visible = false);
            }
            let mut scene = assemble_scene(
                &shown,
                &self.cache,
                // (while it is painted or filmed a body is not tinted for being picked)
                &match self.look_tool.is_some() || self.film_shown() {
                    true => Vec::new(),
                    false => self.picked_bodies(),
                },
                picked.as_ref().map(|(id, v)| (*id, v.as_slice())),
                faces.as_ref().map(|(id, f)| (*id, f.as_slice())),
                self.analysis,
                &self.curv,
                &self.pmi_shown,
                self.pmi_pick,
                self.pmi_view
                    .filter(|(id, vi)| self.pmi_shown.get(id).is_some_and(|p| *vi < p.views.len())),
            );
            // on a light backdrop the grid's grey lines are drawn lighter (the axes keep theirs)
            if self.theme.mode == crate::ui::theme::Mode::Light {
                for v in scene.grid.iter_mut() {
                    if (v.color[1] - v.color[0]).abs() < 0.05 {
                        v.color = v.color.map(|c| 1.0 - (1.0 - c) * 0.42);
                    }
                }
                // and callouts, bright on dark, stand out dark
                let darker = |c: &mut [f32; 3]| {
                    let bright = 0.3 * c[0] + 0.6 * c[1] + 0.1 * c[2];
                    if bright > 0.35 {
                        *c = c.map(|x| x * 0.35 / bright);
                    }
                };
                scene
                    .pmi_lines
                    .iter_mut()
                    .for_each(|v| darker(&mut v.color));
                scene.pmi_tris.iter_mut().for_each(|v| darker(&mut v.color));
            }
            // the overlaps of the last interference check, seen through the bodies
            if let (true, Some((key, report))) = (self.interference_open, &self.clash) {
                if *key == self.bodies_fingerprint() {
                    for (i, c) in report.clashes.iter().enumerate() {
                        let color = if self.clash_pick == Some(i) {
                            [1.0, 0.85, 0.15]
                        } else {
                            [0.95, 0.18, 0.12]
                        };
                        push_flat(
                            &mut scene.overlay_tris,
                            &mut scene.overlay_indices,
                            &lifted(&c.mesh),
                            color,
                        );
                    }
                }
            }
            for (mesh, color) in self.own_shown() {
                push_flat(
                    &mut scene.overlay_tris,
                    &mut scene.overlay_indices,
                    &lifted(mesh),
                    color,
                );
            }
            let drawn = (self.job_drawn()).or_else(|| self.lathe_drawn());
            if let Some((material, lines, _)) = drawn.or_else(|| self.erode_drawn()) {
                if let Some(m) = material {
                    let k = scene.tris.len() as u32;
                    scene.tris.extend_from_slice(&m.tris);
                    scene.indices.extend(m.indices.iter().map(|i| i + k));
                }
                scene.ref_lines.extend_from_slice(lines);
            }
            let over = (&mut scene.overlay_tris, &mut scene.overlay_indices);
            self.changes_scene(
                &mut scene.tris,
                &mut scene.indices,
                over,
                &mut scene.ref_lines,
            );
            if let Some((m, lines)) = self.fea_drawn() {
                let k = scene.tris.len() as u32;
                scene.tris.extend_from_slice(&m.tris);
                scene.indices.extend(m.indices.iter().map(|i| i + k));
                scene.ref_lines.extend_from_slice(lines);
            }
            // reference planes, axes and points, sized to the model
            let (size, mid) = world_bounds(&self.bodies, &self.cache, true)
                .map_or((50.0, nurbix_nurbs::Vec3::ZERO), |(lo, hi)| {
                    ((hi - lo).length() * 0.6, (lo + hi) * 0.5)
                });
            for r in self.settings.references.iter().filter(|r| r.visible) {
                scene.ref_lines.extend(r.kind.lines(size.max(20.0), mid));
            }
            // cosmetic threads: a ring at the major diameter around each tapped hole's mouth
            for b in self.shown_bodies().iter().filter(|b| b.visible) {
                for h in crate::hole::notes(&b.geom, &b.world_xform()) {
                    scene.ref_lines.extend(thread_ring(&h));
                }
            }
            scene.instanced.extend(self.scans_drawn());
            scene.instanced.extend(self.regions_drawn());
            self.scene = Some(Arc::new(scene));
            self.scene_gen += 1;
        }
        self.upload_pending = false;

        let uniforms = Uniforms {
            clip: match self.section {
                Some((axis, offset, flip)) => {
                    let s = if flip { -1.0 } else { 1.0 };
                    let mut n = [0.0f32; 4];
                    n[axis.min(2)] = s as f32;
                    n[3] = (s * offset) as f32;
                    n
                }
                None => [0.0; 4],
            },
            ..Uniforms::seen(&self.camera, aspect, self.zebra, self.section.is_some())
        };
        {
            let pal = crate::ui::palette(ui.ctx());
            crate::ui::theme::gradient(ui.painter(), rect, pal.view_top, pal.view_bottom);
        }
        self.last_view_proj = uniforms.view_proj;
        self.last_height_px = rect.height() * ui.ctx().pixels_per_point();
        ui.painter().add(egui_wgpu::Callback::new_paint_callback(
            rect,
            ViewCallback {
                uniforms,
                scene: self.scene.clone(),
                scene_gen: self.scene_gen,
                show_faces: self.show_faces,
                show_edges: self.show_edges,
                show_grid: self.show_grid && !self.film_shown(),
                show_pmi: self.show_pmi,
                lod: self.lod,
                height_px: rect.height() * ui.ctx().pixels_per_point(),
            },
        ));

        self.draw_curves(ui, rect);
        self.draw_quality(ui, rect);
        self.draw_toolpaths(ui, rect);
        self.draw_cut2d(ui, rect);
        self.draw_deviation(ui, rect);
        self.draw_scan_pairs(ui, rect);
        self.draw_regions(ui, rect);
        self.draw_gcode(ui, rect);
        self.draw_motion_paths(ui, rect);
        self.draw_forces(ui, rect);
        self.draw_chain(ui, rect);
        self.draw_parting_line(ui, rect);
        self.draw_bevel(ui, rect);
        self.draw_scale(ui, rect);
        self.draw_flex(ui, rect);
        self.draw_walls(ui, rect);
        self.draw_bends(ui, rect);
        self.draw_punch(ui, rect);
        self.draw_lofted(ui, rect);
        self.draw_framing(ui, rect);
        self.draw_fitting(ui, rect);
        self.draw_pipes(ui, rect);
        self.draw_hose(ui, rect);
        self.draw_harness(ui, rect);
        self.draw_infill(ui, rect);
        self.draw_mate(ui, rect);
        self.draw_pattern(ui, rect);
        self.fea_overlay(ui, rect);

        self.rules_overlay(ui, rect);
        // --- measurement overlay ---
        if self.measure_mode {
            let painter = ui.painter_at(rect);
            let proj = |v: nurbix_nurbs::Vec3| {
                self.camera
                    .project(v, rect.width() as f64, rect.height() as f64)
                    .map(|p| Pos2::new(rect.left() + p[0] as f32, rect.top() + p[1] as f32))
            };
            let col = Color32::from_rgb(255, 230, 90);
            let pts: Vec<Pos2> = self.measure.iter().filter_map(|v| proj(*v)).collect();
            for p in &pts {
                painter.circle_filled(*p, 4.0, col);
            }
            if self.measure.len() >= 2 {
                let label = |painter: &egui::Painter, at: Pos2, text: String| {
                    let galley =
                        painter.layout_no_wrap(text, egui::FontId::proportional(13.0), col);
                    let r = egui::Align2::CENTER_BOTTOM
                        .anchor_size(at, galley.size())
                        .expand(4.0);
                    painter.rect_filled(r, 4.0, Color32::from_black_alpha(190));
                    painter.galley(r.shrink(4.0).min, galley, col);
                };
                for (i, w) in self.measure.windows(2).enumerate() {
                    let (a, b) = (w[0], w[1]);
                    if let (Some(pa), Some(pb)) = (proj(a), proj(b)) {
                        painter.line_segment([pa, pb], Stroke::new(1.5_f32, col));
                        let d = b - a;
                        let text = if i == 0 {
                            use crate::units::{length, place};
                            format!(
                                "{}  (Δx {}, Δy {}, Δz {})",
                                length(d.length()),
                                place(d.x),
                                place(d.y),
                                place(d.z)
                            )
                        } else {
                            crate::units::length(d.length())
                        };
                        let mid = Pos2::new((pa.x + pb.x) * 0.5, (pa.y + pb.y) * 0.5 - 14.0);
                        label(&painter, mid, text);
                    }
                }
                if let [a, b, c] = self.measure[..] {
                    if let (Some(pb), Some(angle)) = (proj(b), angle_at(a, b, c)) {
                        label(
                            &painter,
                            Pos2::new(pb.x, pb.y + 28.0),
                            tf!("angle {:.2}°", angle.to_degrees()),
                        );
                    }
                }
            } else {
                painter.text(
                    rect.left_top() + Vec2::new(12.0, 10.0),
                    egui::Align2::LEFT_TOP,
                    if self.measure.is_empty() {
                        tr("Measure: click the first point")
                    } else {
                        tr("Measure: click the second point (a third gives the angle)")
                    },
                    egui::FontId::proportional(13.0),
                    col,
                );
            }
        }

        // --- axis gizmo ---
        let painter = ui.painter_at(rect);
        let origin = Pos2::new(rect.left() + 56.0, rect.bottom() - 56.0);
        let (_, r, u) = self.camera.basis();
        for (axis, color, label) in [
            (
                Vec3::new(1.0, 0.0, 0.0),
                Color32::from_rgb(230, 80, 80),
                "X",
            ),
            (
                Vec3::new(0.0, 1.0, 0.0),
                Color32::from_rgb(110, 200, 90),
                "Y",
            ),
            (
                Vec3::new(0.0, 0.0, 1.0),
                Color32::from_rgb(90, 140, 240),
                "Z",
            ),
        ] {
            let v = Vec2::new(axis.dot(r) as f32, -(axis.dot(u) as f32)) * 34.0;
            painter.line_segment([origin, origin + v], Stroke::new(2.5_f32, color));
            painter.text(
                origin + v * 1.3,
                egui::Align2::CENTER_CENTER,
                label,
                egui::FontId::proportional(13.0),
                color,
            );
        }
        if rect.width() >= 1000.0 {
            painter.text(
                rect.right_bottom() + Vec2::new(-12.0, -10.0),
                egui::Align2::RIGHT_BOTTOM,
                match crate::nav::style() {
                    crate::nav::Style::Nurbix => tr(
                        "LMB orbit · MMB/RMB/Shift+LMB pan · Ctrl+LMB select · wheel zoom · F fit",
                    ),
                    _ => tr(crate::nav::words()),
                },
                egui::FontId::proportional(11.0),
                crate::ui::palette(ui.ctx()).text_faint,
            );
        }
        self.net_draw(ui, rect);
        self.free_draw(ui, rect);
        self.trails_ui(ui, rect);
        self.draw_film(ui, rect);
        self.mover_ui(ui, rect);
        self.draw_select_box(ui, rect);
        self.hover_ui(ui, rect, &resp);
        self.tol_paint(ui, rect);
        self.look_paint(ui, rect);
        self.team_paint(ui, rect);
        self.view_cube(ui, rect);
        self.view_bar(ui, rect);
        self.open_component_bar(ui, rect);
        self.welcome_ui(ui, rect);
    }

    /// World-space outlines of the section plane `axis = offset` over the visible bodies.
    pub(super) fn section_outlines(
        &self,
        axis: usize,
        offset: f64,
    ) -> Vec<Vec<nurbix_nurbs::Vec3>> {
        let mut n = nurbix_nurbs::Vec3::ZERO;
        match axis {
            0 => n.x = 1.0,
            1 => n.y = 1.0,
            _ => n.z = 1.0,
        }
        let mut loops = Vec::new();
        for b in self.bodies.iter().filter(|b| b.visible) {
            let wx = b.world_xform();
            if let Some(built) = self.cache.get(b.id) {
                loops.extend(built.mesh.section_loops(n, offset, |p| wx.point(p)));
            }
        }
        loops
    }

    /// The bodies as shown: moved apart while the exploded view is on (picking goes by them
    /// too, so what is clicked is what is seen).
    pub(super) fn shown_bodies(&self) -> std::borrow::Cow<'_, [Body]> {
        if let Some(film) = self.film_bodies() {
            return std::borrow::Cow::Owned(film);
        }
        let open = self.bodies.assembly.open;
        let moves = self.moving_shown();
        let alone = self.fea_alone();
        let anew = (self.pipes_anew())
            .or(self.hose_anew())
            .or(self.harness_anew())
            .or(self.regions_anew());
        let steps = self.exploding();
        let plain = open.is_none() && alone.is_none() && anew.is_none();
        if !steps && self.explode == 0.0 && !moves && plain {
            return std::borrow::Cow::Borrowed(&self.bodies);
        }
        let evenly = if steps { 0.0 } else { self.explode };
        let mut out = exploded(&self.bodies, &self.cache, evenly, self.explode_axes);
        self.show_apart(&mut out);
        if moves {
            self.moving_pose(&mut out);
        }
        if let Some(id) = anew {
            out.iter_mut()
                .filter(|b| b.id == id)
                .for_each(|b| b.visible = false);
        }
        if let Some(open) = open {
            // what is not of the open component stands back
            let back = match self.theme.mode {
                crate::ui::theme::Mode::Light => 0.86,
                _ => 0.30,
            };
            let under = self.bodies.assembly.under(open);
            let its = |b: &Body| b.member.is_some_and(|p| under.contains(&p.comp));
            for b in out.iter_mut().filter(|b| !its(b)) {
                b.color = b.color.map(|c| 0.22 * c + 0.78 * back);
            }
        }
        if let Some(own) = alone {
            (out.iter_mut())
                .filter(|b| !own.contains(&b.id))
                .for_each(|b| b.visible = false);
        }
        std::borrow::Cow::Owned(out)
    }

    pub(super) fn section_ui(&mut self, ctx: &egui::Context) {
        let Some((mut axis, mut offset, mut flip)) = self.section else {
            return;
        };
        let (lo, hi) = world_bounds(&self.bodies, &self.cache, true).unwrap_or((
            nurbix_nurbs::Vec3::ZERO,
            nurbix_nurbs::Vec3::new(1.0, 1.0, 1.0),
        ));
        let mut n = nurbix_nurbs::Vec3::ZERO;
        match axis {
            0 => n.x = 1.0,
            1 => n.y = 1.0,
            _ => n.z = 1.0,
        }
        let area: f64 = self
            .bodies
            .iter()
            .filter(|b| b.visible)
            .filter_map(|b| {
                let wx = b.world_xform();
                let built = self.cache.get(b.id)?;
                Some(built.mesh.section_area(n, offset, |p| wx.point(p)))
            })
            .sum();
        let mut open = true;
        let mut export = None;
        let mut to_sketch = false;
        crate::ui::task_window(tr("Section plane"))
            .open(&mut open)
            .show(ctx, |ui| {
                ui.horizontal_wrapped(|ui| {
                    for (i, n) in ["X", "Y", "Z"].iter().enumerate() {
                        ui.selectable_value(&mut axis, i, *n);
                    }
                    ui.checkbox(&mut flip, tr("Flip"));
                });
                let (a, b) = match axis {
                    0 => (lo.x, hi.x),
                    1 => (lo.y, hi.y),
                    _ => (lo.z, hi.z),
                };
                ui.add(egui::Slider::new(&mut offset, a..=b.max(a + 1e-6)).text(tr("offset")));
                ui.label(tf!("Section area  {:.4}", area));
                ui.horizontal_wrapped(|ui| {
                    if ui.button(tr("Export SVG…")).clicked() {
                        export = Some(false);
                    }
                    if ui.button(tr("Export DXF…")).clicked() {
                        export = Some(true);
                    }
                });
                if ui
                    .button(tr("Sketch from section"))
                    .on_hover_text(tr("a sketch on this plane with the outlines as line loops"))
                    .clicked()
                {
                    to_sketch = true;
                }
            });
        if let Some(dxf) = export {
            self.export_section(axis, offset, dxf);
        }
        if to_sketch {
            self.sketch_from_section(axis, offset);
        }
        self.section = open.then_some((axis, offset, flip));
    }
}
