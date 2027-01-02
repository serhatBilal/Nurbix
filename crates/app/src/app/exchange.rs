//! Files of other programs in and out, and plugins, which work through them.

use super::*;
use crate::files::Cad;

/// Whether the file is a flat drawing, whose curves go into a sketch.
fn is_drawing(path: &std::path::Path) -> bool {
    ["dxf", "dwg", "svg"]
        .iter()
        .any(|e| path.extension().is_some_and(|x| x.eq_ignore_ascii_case(e)))
}

/// What is said of a file of exact solids once it is written.
fn written(file: &crate::files::CadFile, path: &std::path::Path) -> String {
    let to = path.display();
    if file.left > 0 {
        tf!("Exported {} bodies to {}; {} left out: too many triangles for STEP, IGES and SAT, write them as STL or 3MF", file.bodies, to, file.left)
    } else if file.skipped > 0 || file.faceted > 0 {
        tf!(
            "Exported {} bodies to {} ({} as flat triangles, {} faces left out)",
            file.bodies,
            to,
            file.faceted,
            file.skipped
        )
    } else {
        tf!("Exported {} bodies to {}", file.bodies, to)
    }
}

/// What is said of a file once it is read: how much there was in it, and what could not be taken.
fn read_out(path: &std::path::Path, read: &crate::files::Imported) -> String {
    let (mut faces, mut tris) = (0, 0);
    for b in &read.bodies {
        match &b.geom {
            Geometry::Brep(p) => faces += p.faces.len(),
            Geometry::Mesh(m) => tris += m.triangles.len(),
            _ => {}
        }
    }
    let n = read.bodies.len();
    let name = path.file_name().unwrap_or(path.as_os_str());
    let name = name.to_string_lossy();
    let mut said = match (faces, tris) {
        (_, 0) => tf!("Imported {}: {} bodies, {} faces", name, n, faces),
        (0, _) => tf!("Imported {}: {} bodies, {} triangles", name, n, tris),
        _ => tf!(
            "Imported {}: {} bodies, {} faces and {} triangles",
            name,
            n,
            faces,
            tris
        ),
    };
    let mut notes: Vec<String> = Vec::new();
    for (k, v) in &read.facts {
        match *k {
            "noticed" | "not read" | "notes" | "repaired" => {
                notes.extend(v.split("; ").map(crate::i18n::tr_said));
            }
            "PMI" => notes.push(format!("PMI: {}", crate::i18n::tr_said(v))),
            "warnings" => notes.push(tf!("warnings: {}", v)),
            _ => {}
        }
    }
    if !notes.is_empty() {
        said.push_str(&format!(" ({})", notes.join("; ")));
    }
    said
}

impl NurbixApp {
    /// Runs a plugin in the background with the visible bodies as its input.
    pub(super) fn run_plugin(&mut self, plugin: crate::plugins::Plugin) {
        let Some(python) = crate::plugins::python() else {
            self.status = tr("No Python found (set NURBIX_PYTHON)").into();
            return;
        };
        refresh_cache(&self.bodies, &mut self.cache);
        let (bodies, cache) = self.model_copy();
        let pmi = self.pmi.clone();
        let work = std::env::temp_dir().join(format!(
            "nurbix-plugin-{}-{}",
            std::process::id(),
            self.next_rev
        ));
        let (tx, rx) = std::sync::mpsc::channel();
        let name = plugin.name.clone();
        std::thread::spawn(move || {
            let input = crate::files::cad_file(
                &bodies,
                &bodies.assembly,
                &cache,
                &pmi,
                "model",
                crate::files::Cad::Step,
            )
            .map(|f| f.text)
            .unwrap_or_default();
            let r = crate::plugins::run(&plugin, &work, &input, &python);
            let _ = tx.send((name, r));
        });
        self.plugin_job = Some(rx);
        self.status = tr("Running the plugin…").into();
    }

    /// Takes a finished plugin run: imports what it made, keeps what it printed.
    pub(super) fn poll_plugin(&mut self, ctx: &egui::Context) {
        let Some(rx) = &self.plugin_job else { return };
        match rx.try_recv() {
            Ok((name, result)) => {
                self.plugin_job = None;
                match result {
                    Ok(run) => {
                        self.plugin_log = run.log.clone();
                        for p in &run.outputs {
                            self.import_path(p);
                        }
                        // the folder held a copy of the model
                        let _ = std::fs::remove_dir_all(&run.work);
                        self.status = if run.ok {
                            tf!("{}: done, {} files imported", name, run.outputs.len())
                        } else {
                            tf!("{} failed (see the plugin manager's log)", name)
                        };
                    }
                    Err(e) => self.status = tf!("{} failed: {}", name, e),
                }
            }
            Err(std::sync::mpsc::TryRecvError::Empty) => {
                ctx.request_repaint_after(std::time::Duration::from_millis(100));
            }
            Err(std::sync::mpsc::TryRecvError::Disconnected) => self.plugin_job = None,
        }
    }

    /// Plugins ▸ Plugin manager: the plugins found, switched on or off and run, and the last log.
    pub(super) fn plugins_ui(&mut self, ctx: &egui::Context) {
        if !self.plugins_open {
            return;
        }
        let dir = crate::plugins::folder();
        let (found, bad) = dir
            .as_deref()
            .map(crate::plugins::discover)
            .unwrap_or_default();
        let (mut close, mut run, mut switch) = (false, None, None);
        let busy = self.plugin_job.is_some();
        crate::ui::task_window(tr("Plugin manager"))
            .floating(620.0, 460.0)
            .show(ctx, |ui| {
                ui.weak(tr(
                    "Python scripts run on their own: the visible bodies go in as NURBIX_INPUT \
                     (STEP), models left in NURBIX_OUTPUT are imported.",
                ));
                if let Some(d) = &dir {
                    ui.horizontal_wrapped(|ui| {
                        ui.label(tf!("Folder: {}", d.display()));
                        if !d.exists() && ui.small_button(tr("Make it")).clicked() {
                            let _ = std::fs::create_dir_all(d);
                        }
                    });
                }
                if found.is_empty() {
                    ui.label(tr(
                        "No plugins: each is a folder with plugin.json and its script.",
                    ));
                }
                for (i, p) in found.iter().enumerate() {
                    ui.horizontal_wrapped(|ui| {
                        let mut on = p.enabled;
                        if ui.checkbox(&mut on, &p.name).changed() {
                            switch = Some((i, on));
                        }
                        if ui
                            .add_enabled(!busy && p.enabled, egui::Button::new(tr("Run")))
                            .clicked()
                        {
                            run = Some(i);
                        }
                    });
                    if !p.description.is_empty() {
                        ui.weak(format!("    {}", p.description));
                    }
                }
                for b in &bad {
                    ui.colored_label(egui::Color32::LIGHT_RED, b);
                }
                if busy {
                    ui.horizontal_wrapped(|ui| {
                        ui.spinner();
                        ui.label(tr("Running the plugin…"));
                    });
                }
                if !self.plugin_log.is_empty() {
                    ui.separator();
                    ui.strong(tr("Last run's output"));
                    egui::ScrollArea::vertical()
                        .max_height(200.0)
                        .show(ui, |ui| {
                            ui.monospace(&self.plugin_log);
                        });
                }
                close = ui.button(tr("Close")).clicked();
            });
        if let Some((i, on)) = switch {
            if let Err(e) = crate::plugins::set_enabled(&found[i], on) {
                self.status = tf!("Plugin not switched: {}", e);
            }
        }
        if let Some(i) = run {
            let p = found[i].clone();
            self.when_built(move |app| app.run_plugin(p));
        }
        if close {
            self.plugins_open = false;
        }
    }

    pub(super) fn import(&mut self) {
        let Some(path) = rfd::FileDialog::new()
            .add_filter(
                tr("CAD and mesh files"),
                &[
                    "step", "stp", "igs", "iges", "x_t", "xmt_txt", "x_b", "xmt_bin", "sat", "jt",
                    "stl", "obj", "3mf", "dxf", "dwg", "svg", "FCStd", "fcstd", "brep", "brp",
                    "3dm", "ply", "e57", "pcd", "ptx", "pts", "xyz", "asc",
                ],
            )
            .set_title(tr("Import"))
            .pick_file()
        else {
            return;
        };
        self.import_later(&path);
    }

    /// Files dropped on the window: a project is opened, a picture goes under the sketch,
    /// anything else is imported.
    pub(super) fn take_dropped_files(&mut self, ctx: &egui::Context) {
        let paths: Vec<PathBuf> = ctx.input(|i| {
            i.raw
                .dropped_files
                .iter()
                .map(|f| f.path().to_path_buf())
                .filter(|p| !p.as_os_str().is_empty())
                .collect()
        });
        let paths: Vec<PathBuf> = (paths.into_iter())
            .filter(|p| !self.take_dropped(p))
            .collect();
        let (clouds, paths): (Vec<PathBuf>, Vec<PathBuf>) =
            (paths.into_iter()).partition(|p| crate::files::is_cloud(p));
        if !clouds.is_empty() {
            self.scans_open(clouds);
        }
        for p in paths {
            let is = |e: &str| p.extension().is_some_and(|x| x.eq_ignore_ascii_case(e));
            if is("png") || is("jpg") || is("jpeg") {
                match &mut self.sketch {
                    Some(s) => s.put_picture(&p),
                    None => {
                        self.status = tr("Start a sketch first: the picture goes under it").into();
                    }
                }
            } else if p.extension().is_some_and(|e| e.eq_ignore_ascii_case("nbx")) {
                self.leave(super::leave::Go::File(p));
            } else {
                self.import_later(&p);
            }
        }
    }

    pub fn import_path(&mut self, path: &std::path::Path) {
        if is_drawing(path) {
            self.import_drawing(path);
            return;
        }
        let read = crate::files::import_file(path);
        self.take_imported(path, read);
    }

    /// Read `path` in the background, the interface going on meanwhile, its bodies added when
    /// it is read (a sketch from a drawing is read at once).
    pub fn import_later(&mut self, path: &std::path::Path) {
        if crate::files::is_cloud(path) {
            self.scans_open(vec![path.to_path_buf()]);
            return;
        }
        if is_drawing(path) {
            self.import_drawing(path);
            return;
        }
        let (tx, rx) = std::sync::mpsc::channel();
        let owned = path.to_path_buf();
        std::thread::spawn(move || {
            let _ = tx.send(crate::files::import_file(&owned));
        });
        self.imports.push((path.to_path_buf(), rx));
        self.status = tf!(
            "Reading {}…",
            path.file_name()
                .map_or(String::new(), |n| n.to_string_lossy().into_owned())
        );
    }

    /// The files read in the background, taken in the order they were asked for.
    pub(super) fn poll_imports(&mut self, ctx: &egui::Context) {
        while let Some((_, rx)) = self.imports.first() {
            let read = match rx.try_recv() {
                Ok(read) => read,
                Err(std::sync::mpsc::TryRecvError::Empty) => {
                    ctx.request_repaint_after(std::time::Duration::from_millis(60));
                    return;
                }
                Err(std::sync::mpsc::TryRecvError::Disconnected) => {
                    Err(tr("the reading stopped").to_string())
                }
            };
            let (path, _) = self.imports.remove(0);
            self.take_imported(&path, read);
        }
    }

    /// Add the bodies read from `path` (an undo step), or tell why it could not be read.
    pub(super) fn take_imported(
        &mut self,
        path: &std::path::Path,
        read: Result<crate::files::Imported, String>,
    ) {
        let before = self.bodies.clone();
        let mesh = path.extension().is_some_and(|e| {
            let e = e.to_string_lossy().to_ascii_lowercase();
            e == "stl" || e == "obj"
        });
        let result = read.map(|imported| {
            let said = read_out(path, &imported);
            // (pushed as they are: named from the file, not numbered as made ones are)
            let member = self.bodies.assembly.open.map(crate::assembly::Member::new);
            self.bodies.reserve(imported.bodies.len());
            let mut bodies = imported.bodies;
            if let Some(tree) = imported.tree {
                bodies = crate::files::put_components(
                    &tree,
                    bodies,
                    &mut self.bodies,
                    &mut self.settings.bindings,
                    (&mut self.next_id, &mut self.next_rev),
                    &mut self.pmi,
                );
                self.selected = None;
                self.upload_pending = true;
            }
            for nb in bodies {
                let id = self.next_id;
                self.next_id += 1;
                let rev = self.rev();
                self.bodies.push(Body {
                    id,
                    name: nb.name,
                    geom: nb.geom,
                    xf: nb.xf,
                    rot: [0.0; 3],
                    pos: [0.0; 3],
                    color: nb.color.unwrap_or(PALETTE[(id as usize) % PALETTE.len()]),
                    density: 1.0,
                    mates: Vec::new(),
                    callouts: Vec::new(),
                    looks: Default::default(),
                    card: nb.card,
                    visible: true,
                    rev,
                    tail: Default::default(),
                    used: false,
                    member,
                });
                if let Some(p) = nb.pmi {
                    self.pmi.insert(id, p);
                }
                self.selected = Some(id);
                self.upload_pending = true;
            }
            // a mesh stays picked; a file of parts leaves nothing picked
            if !mesh {
                self.selected = None;
            }
            said
        });
        match result {
            Ok(msg) => {
                self.push_undo(before);
                self.upload_pending = true;
                self.fit_pending = true;
                self.status = msg;
            }
            Err(e) => self.status = tf!("Import failed: {}", e),
        }
    }

    /// The visible bodies as exact solids in the format `cad`.
    pub(super) fn export_cad(&mut self, cad: Cad) {
        let (name, exts) = cad.named();
        let Some(path) = rfd::FileDialog::new()
            .add_filter(name, exts)
            .set_file_name(format!("model.{}", exts[0]))
            .save_file()
        else {
            return;
        };
        self.export_cad_to(&path, cad);
    }

    /// [`Self::export_cad`] to `path`.
    pub(super) fn export_cad_to(&mut self, path: &std::path::Path, cad: Cad) {
        let stem = path
            .file_stem()
            .map(|s| s.to_string_lossy().into_owned())
            .unwrap_or_else(|| "model".into());
        let path = path.to_path_buf();
        self.when_built(move |app| {
            refresh_cache(&app.bodies, &mut app.cache);
            let shown = app.bodies.iter().filter(|b| b.visible).count();
            if shown > 0 && crate::files::too_fine(&app.bodies, &app.cache) == shown {
                app.status = crate::i18n::tr_said(crate::files::TOO_FINE);
                return;
            }
            let (bodies, cache) = app.model_copy();
            let pmi = app.pmi.clone();
            app.export_task(path, move |path| {
                let file =
                    crate::files::cad_file(&bodies, &bodies.assembly, &cache, &pmi, &stem, cad)?;
                let said = written(&file, path);
                Some((file.text.into_bytes(), said))
            });
        });
    }

    /// Writes a file in the background: `make` gives its bytes and what to say of it (`None`:
    /// nothing to export).
    pub(super) fn export_task(
        &mut self,
        path: PathBuf,
        make: impl FnOnce(&std::path::Path) -> Option<(Vec<u8>, String)> + Send + 'static,
    ) {
        let name = path
            .file_name()
            .map(|n| n.to_string_lossy().into_owned())
            .unwrap_or_default();
        self.run_task(tf!("Export {}", name), &[], move || {
            let said = match make(&path) {
                None => tr("Nothing to export").into(),
                Some((bytes, said)) => {
                    // (cancelled by now: no file)
                    nurbix_nurbs::work::checkpoint();
                    match std::fs::write(&path, bytes) {
                        Ok(()) => said,
                        Err(e) => tf!("Export failed: {}", e),
                    }
                }
            };
            Box::new(move |app| app.status = said)
        });
    }

    /// The file an export goes to, asked for when there is something to export.
    pub(super) fn export_path(&mut self, kind: &str, ext: &str) -> Option<PathBuf> {
        if !self.bodies.iter().any(|b| b.visible) {
            self.status = tr("Nothing to export").into();
            return None;
        }
        rfd::FileDialog::new()
            .add_filter(kind, &[ext])
            .set_file_name(format!("model.{ext}"))
            .save_file()
    }

    /// Each visible body as its own named, coloured 3MF object.
    pub(super) fn export_3mf(&mut self) {
        let Some(path) = self.export_path("3MF", "3mf") else {
            return;
        };
        let (bodies, cache) = self.model_copy();
        self.export_task(path, move |path| {
            let objects = crate::files::export_objects(&bodies, &cache);
            if objects.is_empty() {
                return None;
            }
            let tris: usize = objects.iter().map(|o| o.mesh.triangles.len()).sum();
            Some((
                nurbix_mesh::threemf::write_3mf(&objects),
                tf!(
                    "Exported {} ({} bodies, {} triangles)",
                    path.display(),
                    objects.len(),
                    tris
                ),
            ))
        });
    }

    pub(super) fn export(&mut self, obj: bool) {
        let (ext, name) = if obj { ("obj", "OBJ") } else { ("stl", "STL") };
        let Some(path) = self.export_path(name, ext) else {
            return;
        };
        let (bodies, cache) = self.model_copy();
        self.export_task(path, move |path| {
            let (bytes, tris) = crate::files::mesh_file(&bodies, &cache, obj)?;
            Some((
                bytes,
                tf!("Exported {} ({} triangles)", path.display(), tris),
            ))
        });
    }

    /// The visible bodies as one glTF 2.0 binary file (web viewers, presentations).
    pub(super) fn export_glb(&mut self) {
        let Some(path) = self.export_path(tr("glTF binary"), "glb") else {
            return;
        };
        let (bodies, cache) = self.model_copy();
        self.export_task(path, move |path| {
            let (bytes, n) = crate::files::glb_file(&bodies, &cache)?;
            Some((bytes, tf!("Exported {} ({} bodies)", path.display(), n)))
        });
    }

    /// The visible bodies as a 3D PDF: the current view is its first view, and a rendered
    /// picture of it stands in where a reader does not show 3D.
    pub(super) fn export_pdf3d(&mut self) {
        let Some(path) = self.export_path("PDF", "pdf") else {
            return;
        };
        let (bodies, cache) = self.model_copy();
        let (view, settings) = self.pdf3d_view();
        self.export_task(path, move |path| {
            let title = path
                .file_stem()
                .map(|s| s.to_string_lossy().into_owned())
                .unwrap_or_default();
            let (bytes, n) =
                crate::files::pdf3d_file(&bodies, &cache, Some(view), &settings, &title)?;
            Some((bytes, tf!("Exported {} ({} bodies)", path.display(), n)))
        });
    }

    /// The current view and the settings of a 3D PDF's poster (960 × 720, at most 16 samples).
    pub(super) fn pdf3d_view(&self) -> (nurbix_mesh::render::View, nurbix_mesh::render::Settings) {
        let mut setup = self.render_setup().sound();
        setup.samples = setup.samples.min(16);
        let view = self.render_view([960, 720]);
        // (where its light cannot be read it is made in daylight)
        let settings = setup.settings(&view).unwrap_or_default();
        (view, settings)
    }

    /// The 3D PDF of the visible bodies from the current view.
    pub(super) fn pdf3d_of_view(&mut self, title: &str) -> Option<(Vec<u8>, usize)> {
        refresh_cache(&self.bodies, &mut self.cache);
        let (view, settings) = self.pdf3d_view();
        crate::files::pdf3d_file(&self.bodies, &self.cache, Some(view), &settings, title)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::app::repeating::tests::demos;
    use nurbix_brep::{tessellate_part, Part, TessParams};

    /// Its volume, or the area of a sheet, and whether it closes.
    fn measured(p: &Part) -> Option<(f64, bool)> {
        let mut t = TessParams::for_part(p);
        t.deflection *= 0.2;
        t.max_angle *= 0.5;
        let (mut mesh, report) = tessellate_part(p, &t);
        let size = match p.is_sheet() {
            true => mesh.surface_area(),
            false => mesh.signed_volume(),
        };
        mesh.weld(1e-6);
        (report.failed_faces == 0).then_some((size, mesh.is_watertight()))
    }

    /// What is wrong with the bodies of a demo once written as SAT and read again; the files go
    /// into the folder `into`.
    fn there_and_back(demo: &str, into: Option<&std::path::Path>) -> (usize, Vec<String>) {
        let mut app = NurbixApp::empty(&egui::Context::default(), String::new(), 0);
        app.work.inline = true;
        app.set_scene(None, Some(demo));
        app.evaluate_parameters();
        refresh_cache(&app.bodies, &mut app.cache);
        let (parts, _, _) = crate::files::export_parts(&app.bodies, &app.cache);
        let mut wrong = Vec::new();
        let few = parts.iter().filter(|p| p.faces.len() < 3000);
        let few: Vec<&Part> = few.collect();
        for (i, p) in few.iter().enumerate() {
            let (text, report) = nurbix_sat::write_sat(std::slice::from_ref(*p), demo);
            if let Some(d) = into {
                std::fs::write(d.join(format!("{demo}-{i}.sat")), &text).unwrap();
            }
            let mut say = |what: String| wrong.push(format!("{i} '{}': {what}", p.name));
            if report.skipped_faces > 0 {
                say(format!("{} faces left out", report.skipped_faces));
            }
            let q = match nurbix_sat::read_sat(text.as_bytes()) {
                Ok(m) if m.parts.len() == 1 => m.parts.into_iter().next().unwrap(),
                Ok(m) => {
                    say(format!("{} bodies", m.parts.len()));
                    continue;
                }
                Err(e) => {
                    say(e);
                    continue;
                }
            };
            if (q.faces.len(), q.wires.len()) != (p.faces.len(), p.wires.len()) {
                let (a, b) = (p.faces.len(), q.faces.len());
                say(format!(
                    "{a} faces and {} curves became {b} and {}",
                    p.wires.len(),
                    q.wires.len()
                ));
            }
            if p.faces.is_empty() {
                continue;
            }
            match (measured(p), measured(&q)) {
                (Some((v, shut)), Some((w, closed))) => {
                    if (v - w).abs() > 2e-3 * v.abs() {
                        say(format!("{v} became {w}"));
                    }
                    if shut && !closed {
                        say("does not close any more".into());
                    }
                }
                (Some(_), None) => say("faces without triangles".into()),
                (None, _) => {}
            }
        }
        (few.len(), wrong)
    }

    #[test]
    fn some_demos_come_back_from_sat() {
        for d in ["hydraulic-valve", "frame", "pipe"] {
            let (n, wrong) = there_and_back(d, None);
            assert!(n > 0 && wrong.is_empty(), "{d}: {wrong:?}");
        }
    }

    /// `PART=1/4` takes every fourth from the first on.
    #[test]
    #[ignore = "some minutes: all demos"]
    fn every_demo_comes_back_from_sat() {
        let (k, of) = match std::env::var("PART") {
            Ok(p) => {
                let (k, of) = p.split_once('/').unwrap();
                (
                    k.parse::<usize>().unwrap() - 1,
                    of.parse::<usize>().unwrap(),
                )
            }
            Err(_) => (0, 1),
        };
        let only = std::env::var("DEMOS").ok();
        let into = std::env::var("SAT_OUT").ok().map(PathBuf::from);
        let (mut bad, mut bodies) = (0, 0);
        for d in demos().into_iter().skip(k).step_by(of) {
            if only.as_ref().is_some_and(|o| !o.split(',').any(|x| x == d)) {
                continue;
            }
            let t = std::time::Instant::now();
            let r = std::panic::catch_unwind(|| there_and_back(d, into.as_deref()));
            let (n, wrong) = r.unwrap_or((0, vec!["PANIC".into()]));
            bodies += n;
            bad += usize::from(!wrong.is_empty());
            let wrong = wrong.join("; ");
            eprintln!(
                "DEMO {d}: {n} bodies ({:.1} s) {wrong}",
                t.elapsed().as_secs_f32()
            );
        }
        eprintln!("DEMOS {bodies} bodies, {bad} demos wrong");
        assert_eq!(bad, 0);
    }
}
