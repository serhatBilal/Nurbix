//! Pictures and timings taken without a hand on the mouse.

use super::*;

impl NurbixApp {
    /// `NURBIX_BENCH`: the view turned a little each frame once the model is drawn, the frame
    /// times kept, the app closed when there are enough.
    pub(super) fn bench_tick(&mut self, ctx: &egui::Context, started: std::time::Instant) {
        let Some(bench) = &mut self.bench else { return };
        // until the model is drawn the frames come as reading and building ask for them, at
        // most at a screen's rate as they would without the bench (it draws with no wait for
        // the screen, and frames drawn as fast as they go take the cores from the reading)
        if self.build_rx.is_some()
            || !self.imports.is_empty()
            || self.scene.is_none()
            || self.upload_pending
        {
            std::thread::sleep(std::time::Duration::from_millis(16));
            return;
        }
        ctx.request_repaint();
        let work = started.elapsed().as_secs_f64() * 1e3;
        self.camera.orbit(6.0, 0.0);
        if bench.frame(work) {
            self.bench = None;
            ctx.send_viewport_cmd(egui::ViewportCommand::Close);
        }
    }

    pub(super) fn handle_screenshot(&mut self, ctx: &egui::Context) {
        let Some(shot) = &mut self.shot else { return };
        ctx.request_repaint();
        if (self.build_rx.is_some() || self.work.busy()) && !shot.script.now {
            return;
        }
        if shot.frame == 6 && !shot.script.done() {
            return;
        }
        shot.frame += 1;
        if shot.frame == 6 {
            // NURBIX_DRAWING=file.svg|file.dxf|file.pdf writes the technical drawing too
            if let Ok(out) = std::env::var("NURBIX_DRAWING") {
                let format = drawing::DrawingFormat::of_path(std::path::Path::new(&out));
                for bytes in self.drawing_files("drawing", format).into_iter().take(1) {
                    let _ = std::fs::write(&out, bytes);
                }
            }
            // NURBIX_SAVE=file.nbx writes the scene as a project (how the samples are made)
            if let Ok(out) = std::env::var("NURBIX_SAVE") {
                let _ =
                    std::fs::write(&out, crate::doc::save_project(&self.bodies, &self.settings));
            }
            // NURBIX_CAM="tx,ty,tz,dist,yaw,pitch" frames the screenshot (degrees)
            let cam: Vec<f64> = std::env::var("NURBIX_CAM")
                .unwrap_or_default()
                .split(',')
                .filter_map(|v| v.trim().parse().ok())
                .collect();
            if let [x, y, z, dist, yaw, pitch] = cam[..] {
                self.camera.target = nurbix_nurbs::Vec3::new(x, y, z);
                self.camera.dist = dist;
                self.camera.set_view(yaw, pitch);
            }
            // NURBIX_SECTION="axis,offset[,flip]" cuts the view (axis 0 = x, 1 = y, 2 = z)
            let sec: Vec<f64> = std::env::var("NURBIX_SECTION")
                .unwrap_or_default()
                .split(',')
                .filter_map(|v| v.trim().parse().ok())
                .collect();
            if let [axis, offset, ..] = sec[..] {
                let flip = sec.get(2).is_some_and(|f| *f != 0.0);
                self.section = Some(((axis as usize).min(2), offset, flip));
                self.upload_pending = true;
            }
            // NURBIX_GCODE=file.nc writes the roughing (else finishing, else drilling) G-code for
            // the controller NURBIX_POST names (plain, grbl, linuxcnc, mach3, fanuc, haas)
            if let Ok(out) = std::env::var("NURBIX_GCODE") {
                let text = self
                    .roughing_gcode("nurbix")
                    .or_else(|| self.finishing_gcode("nurbix"))
                    .or_else(|| self.drilling_gcode("nurbix"));
                if let Some(text) = text {
                    let _ = std::fs::write(&out, text);
                }
            }
            // NURBIX_STATS=1 prints how many placements the frame draws full, coarse, not at all
            if std::env::var("NURBIX_STATS").is_ok() {
                if let Some(scene) = &self.scene {
                    let n =
                        crate::gpu::lod_counts(scene, &self.last_view_proj, self.last_height_px);
                    println!(
                        "placements: {} full, {} coarse, {} not drawn",
                        n[0], n[1], n[2]
                    );
                }
            }
            // NURBIX_EXPORT=file.step|file.igs|file.sat writes the visible bodies (with their PMI)
            if let Ok(out) = std::env::var("NURBIX_EXPORT") {
                let ext = out.rsplit('.').next().unwrap_or_default();
                let cad = crate::files::Cad::of(&ext.to_ascii_lowercase());
                let cad = cad.unwrap_or(crate::files::Cad::Step);
                self.export_cad_to(std::path::Path::new(&out), cad);
            }
            // NURBIX_EXPLODE=amount shows the exploded view (1 = twice as far from the middle)
            if let Some(a) = std::env::var("NURBIX_EXPLODE")
                .ok()
                .and_then(|v| v.trim().parse::<f64>().ok())
            {
                self.explode_open = true;
                self.explode = a;
                self.upload_pending = true;
                self.fit_pending = true;
            }
            // NURBIX_REVISIONS=note keeps a revision with that note and opens File ▸ Revisions
            if let Ok(note) = std::env::var("NURBIX_REVISIONS") {
                self.revision_note = note;
                self.save_revision();
                self.revisions_open = true;
            }
            // NURBIX_PLUGIN=name runs that plugin (waiting for it) and opens the plugin manager
            if let Ok(name) = std::env::var("NURBIX_PLUGIN") {
                let found = crate::plugins::folder()
                    .map(|d| crate::plugins::discover(&d).0)
                    .unwrap_or_default();
                if let (Some(p), Some(py)) = (
                    found.into_iter().find(|p| p.name == name),
                    crate::plugins::python(),
                ) {
                    let work = std::env::temp_dir()
                        .join(format!("nurbix-plugin-hook-{}", std::process::id()));
                    if let Ok(run) = crate::plugins::run(&p, &work, "", &py) {
                        self.plugin_log = run.log.clone();
                        for o in &run.outputs {
                            self.import_path(o);
                        }
                        let _ = std::fs::remove_dir_all(&run.work);
                    }
                }
                self.plugins_open = true;
                self.fit_pending = true;
            }
            // NURBIX_RENDER=file.png renders the view (NURBIX_RENDER_SPP samples, 400 × 300)
            if let Ok(out) = std::env::var("NURBIX_RENDER") {
                let mut setup = self.render_setup();
                setup.size = [400, 300];
                setup.samples = std::env::var("NURBIX_RENDER_SPP")
                    .ok()
                    .and_then(|v| v.trim().parse().ok())
                    .unwrap_or(16);
                self.settings.render = Some(setup);
                self.render_to(std::path::Path::new(&out));
                self.render.open = true;
            }
            // NURBIX_FILM=file.mp4 makes the project's film on the window's graphics card
            if let Ok(out) = std::env::var("NURBIX_FILM") {
                self.open_film();
                self.film_make(out.into());
            }
            // NURBIX_PAGE=file.html writes the model as a web page, and shows the window for it
            if let Ok(out) = std::env::var("NURBIX_PAGE") {
                self.pages.open = true;
                self.page_make(out.into());
            }
            // NURBIX_PDF3D=file.pdf writes the 3D PDF of the view
            if let Ok(out) = std::env::var("NURBIX_PDF3D") {
                if let Some((bytes, _)) = self.pdf3d_of_view("view") {
                    let _ = std::fs::write(&out, bytes);
                }
            }
            // NURBIX_PALETTE="words" opens the command search with them typed
            if let Ok(q) = std::env::var("NURBIX_PALETTE") {
                self.palette = Some(palette::Palette::with_query(q));
            }
            // NURBIX_VIEW=i turns on saved view i of the first body with saved views
            if let Some(i) = std::env::var("NURBIX_VIEW")
                .ok()
                .and_then(|v| v.trim().parse::<usize>().ok())
            {
                let id = self
                    .bodies
                    .iter()
                    .find(|b| {
                        self.pmi_shown
                            .get(&b.id)
                            .is_some_and(|p| !p.views.is_empty())
                    })
                    .map(|b| b.id);
                if let Some(id) = id {
                    self.set_saved_view(Some((id, i)));
                }
            }
            // NURBIX_PMI=i opens the PMI list with item i of the first body with PMI picked
            if let Some(i) = std::env::var("NURBIX_PMI")
                .ok()
                .and_then(|v| v.trim().parse::<usize>().ok())
            {
                self.pmi_open = true;
                self.pmi_pick = self
                    .bodies
                    .iter()
                    .find(|b| self.pmi_shown.contains_key(&b.id))
                    .map(|b| (b.id, i));
                self.upload_pending = true;
            }
            return;
        }
        if shot.frame == 8 {
            let slot = shot.image.clone();
            let repaint = ctx.clone();
            ctx.send_viewport_cmd(egui::ViewportCommand::Screenshot(
                egui::ScreenshotCallback::new(move |img| {
                    if let Ok(mut g) = slot.lock() {
                        *g = Some(img);
                    }
                    repaint.request_repaint();
                }),
            ));
        }
        let done = shot.image.lock().ok().and_then(|mut g| g.take());
        {
            if let Some(image) = done {
                let [w, h] = image.size;
                let mut raw = Vec::with_capacity(w * h * 4);
                for p in &image.pixels {
                    raw.extend_from_slice(&p.to_array());
                }
                let res = image::save_buffer(
                    &shot.path,
                    &raw,
                    w as u32,
                    h as u32,
                    image::ColorType::Rgba8,
                );
                eprintln!("screenshot {} -> {:?}", shot.path.display(), res);
                ctx.send_viewport_cmd(egui::ViewportCommand::Close);
            }
        }
    }
}
