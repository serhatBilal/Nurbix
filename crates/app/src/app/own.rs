//! Modify ▸ Own feature…: a feature of one's own (see `crate::own`) placed on the picked flat
//! face, its values set and shown in the view before it is made; and Edit ▸ Make a feature…,
//! which says what the bodies of the project do where it is placed.

use super::*;
use crate::model::FaceEdit;
use crate::own::{self, Feature, Placed, Recipe, Role};
use nurbix_mesh::TriMesh;
use nurbix_nurbs::Vec3;
use std::sync::mpsc::Receiver;

type Shape = Result<Vec<(Role, TriMesh)>, String>;

#[derive(Default)]
pub(super) struct OwnTool {
    /// The window that places features.
    pub open: bool,
    /// The window that makes the project one.
    pub making: bool,
    list: Vec<(String, Option<std::path::PathBuf>)>,
    feature: Option<Arc<Feature>>,
    draft: Option<Draft>,
    /// The place it was last begun at: another one picked moves it there.
    picked: Option<(u64, usize, Vec3)>,
    /// What it looks like, and with what values that is.
    shape: Option<(Placed, Shape)>,
    job: Option<Receiver<(Placed, Shape)>>,
    said: Option<String>,
}

struct Draft {
    body: u64,
    /// The step of the body's history being changed (none: a new one).
    step: Option<Vec<u32>>,
    placed: Placed,
    /// The body it goes on, in its coordinates, and those in the world.
    part: Arc<nurbix_brep::Part>,
    to_world: nurbix_brep::Xform,
    turned: f64,
}

impl NurbixApp {
    pub(super) fn open_own(&mut self) {
        self.own = OwnTool {
            open: true,
            making: self.own.making,
            list: own::library(),
            ..Default::default()
        };
        self.own_seat();
    }

    /// A feature of the library picked in the window.
    pub(super) fn own_pick(&mut self, name: &str) {
        self.own_take(own::find(name));
    }

    pub(super) fn open_own_making(&mut self) {
        self.own.making = true;
    }

    /// Opens the window on the feature at place `at` of body `id`'s history.
    pub(super) fn open_own_edit(&mut self, id: u64, at: Vec<u32>) {
        let Some(b) = self.bodies.iter().find(|b| b.id == id) else {
            return;
        };
        let Some(Geometry::FaceEdit { base, edit }) = crate::params::node_at(&b.geom, &at) else {
            return;
        };
        let (FaceEdit::Placed(p), Some(part)) = (edit, crate::model::evaluated(base)) else {
            return;
        };
        let place = crate::pattern::place_of(&b.geom, at[0]);
        let mut placed = (**p).clone();
        let part = Arc::new(part.transformed(&base.xf));
        // (where it is now, its face having moved)
        placed.settle(&part);
        self.own = OwnTool {
            open: true,
            making: self.own.making,
            list: own::library(),
            feature: Some(placed.feature.clone()),
            draft: Some(Draft {
                body: id,
                step: Some(at),
                placed,
                part,
                to_world: place.then(&b.world_xform()),
                turned: 0.0,
            }),
            ..Default::default()
        };
    }

    /// The feature picked goes to the face picked, where it was clicked.
    fn own_seat(&mut self) {
        let (Some(feature), Some((id, face))) = (self.own.feature.clone(), self.selected_face)
        else {
            return;
        };
        let step = self.own.draft.as_ref().and_then(|d| d.step.clone());
        if step.is_some() {
            return;
        }
        let part = self.cache.get(id).and_then(|c| c.part.clone());
        let (Some(b), Some(part)) = (self.bodies.iter().find(|b| b.id == id), part) else {
            return;
        };
        let wx = b.world_xform();
        let hit = self.face_hit.unwrap_or(Vec3::ZERO);
        self.own.picked = Some((id, face, hit));
        let at = match self.face_hit {
            Some(p) => wx.inverse().point(p),
            None => nurbix_brep::naming::face_middle(&part.faces[face]),
        };
        // what was set stays set
        let was = self.own.draft.take();
        let size = was.as_ref().and_then(|d| d.placed.size.clone());
        match Placed::on(feature, size, &part, face, at, None) {
            Ok(mut placed) => {
                let mut turned = 0.0;
                if let Some(w) = was.filter(|w| w.placed.feature == placed.feature) {
                    placed.values = w.placed.values;
                    turned = w.turned;
                    placed.turn(turned);
                }
                self.own.draft = Some(Draft {
                    body: id,
                    step: None,
                    placed,
                    part,
                    to_world: wx,
                    turned,
                });
                self.own.said = None;
            }
            Err(e) => self.own.said = Some(crate::i18n::tr_said(&e)),
        }
        self.upload_pending = true;
    }

    /// Works out what the feature looks like, in the background.
    fn own_preview(&mut self, ctx: &egui::Context) {
        if let Some(rx) = &self.own.job {
            match rx.try_recv() {
                Ok(s) => {
                    self.own.shape = Some(s);
                    self.own.job = None;
                    self.upload_pending = true;
                }
                Err(std::sync::mpsc::TryRecvError::Empty) => {
                    ctx.request_repaint_after(std::time::Duration::from_millis(50));
                    return;
                }
                Err(_) => {
                    let e = Err(tr("it could not be worked out").to_string());
                    self.own.shape = self.own.draft.as_ref().map(|d| (d.placed.clone(), e));
                    self.own.job = None;
                }
            }
        }
        let Some(d) = &self.own.draft else {
            return;
        };
        if self.own.shape.as_ref().is_some_and(|s| s.0 == d.placed) {
            return;
        }
        let (tx, rx) = std::sync::mpsc::channel();
        let (placed, part, to) = (d.placed.clone(), d.part.clone(), d.to_world);
        std::thread::spawn(move || {
            let shape = placed.solids(&part).map(|all| {
                let mesh = |(r, p): (Role, nurbix_brep::Part)| {
                    let p = p.transformed(&to);
                    let params = nurbix_brep::TessParams::for_part(&p);
                    (r, nurbix_brep::tessellate_part(&p, &params).0)
                };
                all.into_iter().map(mesh).collect()
            });
            let _ = tx.send((placed, shape));
        });
        self.own.job = Some(rx);
        ctx.request_repaint_after(std::time::Duration::from_millis(50));
    }

    /// The solids of the feature being placed, to show in the view: green added, red cut.
    pub(super) fn own_shown(&self) -> Vec<(&TriMesh, [f32; 3])> {
        let shape = self.own.shape.as_ref().filter(|_| self.own.open);
        let all = shape.and_then(|s| s.1.as_ref().ok());
        let color = |r: Role| match r {
            Role::Add => [0.25, 0.8, 0.4],
            Role::Cut => [0.95, 0.3, 0.22],
        };
        all.into_iter()
            .flatten()
            .map(|(r, m)| (m, color(*r)))
            .collect()
    }

    pub(super) fn own_ui(&mut self, ctx: &egui::Context) {
        self.own_making_ui(ctx);
        if !self.own.open {
            return;
        }
        let seat = self
            .selected_face
            .map(|(id, f)| (id, f, self.face_hit.unwrap_or(Vec3::ZERO)));
        if seat.is_some() && seat != self.own.picked {
            self.own_seat();
        }
        self.own_preview(ctx);
        let (mut open, mut done, mut asked) = (true, false, None);
        let mut resized = None;
        let mut from_file = false;
        let editing = self.own.draft.as_ref().is_some_and(|d| d.step.is_some());
        crate::ui::task_window(tr("Own feature"))
            .open(&mut open)
            .show(ctx, |ui| {
                let own = &mut self.own;
                ui.horizontal(|ui| {
                    let name = own.feature.as_ref().map_or(tr("choose one"), |f| &f.name);
                    ui.add_enabled_ui(!editing, |ui| {
                        egui::ComboBox::from_id_salt("own_feature")
                            .selected_text(name)
                            .show_ui(ui, |ui| {
                                for (n, path) in &own.list {
                                    let on = own.feature.as_ref().is_some_and(|f| f.name == *n);
                                    let r = ui.selectable_label(on, n);
                                    let r = match path {
                                        Some(p) => r.on_hover_text(p.display().to_string()),
                                        None => r.on_hover_text(tr("comes with the program")),
                                    };
                                    if r.clicked() {
                                        asked = Some(n.clone());
                                    }
                                }
                            });
                        from_file = ui.button(tr("Open file…")).clicked();
                    });
                });
                let Some(f) = own.feature.clone() else {
                    ui.weak(tr(
                        "A project whose bodies are added to a part or cut out of it, with its \
                         own values: pick one, then a face. Edit ▸ Make a feature… makes \
                         the open project one.",
                    ));
                    return;
                };
                let about = f.about();
                if !about.is_empty() {
                    ui.weak(tr(&about));
                }
                if let Some(said) = &own.said {
                    ui.colored_label(ui.visuals().warn_fg_color, said);
                }
                let Some(d) = &mut own.draft else {
                    ui.label(tr("Click the face where it is to go."));
                    return;
                };
                egui::Grid::new("own").num_columns(2).show(ui, |ui| {
                    let sizes = f.sizes();
                    if !sizes.is_empty() {
                        ui.label(tr("Size"));
                        let now = d.placed.size.as_deref().unwrap_or("–");
                        egui::ComboBox::from_id_salt("own_size")
                            .selected_text(now)
                            .show_ui(ui, |ui| {
                                for n in &sizes {
                                    let on = d.placed.size.as_ref() == Some(n);
                                    if ui.selectable_label(on, n).clicked() {
                                        resized = Some(n.clone());
                                    }
                                }
                            });
                        ui.end_row();
                    }
                    for (n, v) in &mut d.placed.values {
                        ui.label(n.as_str());
                        ui.add(egui::DragValue::new(v).speed(0.05).max_decimals(4));
                        ui.end_row();
                    }
                    let n = d.placed.on.normal;
                    let was = d.placed.at;
                    for (k, axis) in ["X", "Y", "Z"].iter().enumerate() {
                        // (a face level with the axis is moved over along it)
                        if n[k].abs() > 0.999 {
                            continue;
                        }
                        ui.label(*axis);
                        ui.add(crate::units::len(&mut d.placed.at[k]).speed(0.05));
                        ui.end_row();
                    }
                    if d.placed.at != was {
                        let [x, y, z] = d.placed.at;
                        d.placed.put_at(&d.part, Vec3::new(x, y, z));
                    }
                    ui.label(tr("Angle (°)"));
                    let mut turned = d.turned;
                    ui.add(egui::DragValue::new(&mut turned).speed(0.5).suffix("°"));
                    if turned != d.turned {
                        d.placed.turn(turned - d.turned);
                        d.turned = turned;
                    }
                    ui.end_row();
                });
                let shape = own.shape.as_ref().filter(|s| s.0 == d.placed);
                match shape.map(|s| &s.1) {
                    Some(Err(e)) => {
                        ui.colored_label(ui.visuals().error_fg_color, crate::i18n::tr_said(e));
                    }
                    Some(Ok(_)) => {}
                    None => {
                        ui.spinner();
                    }
                }
                let word = if editing { tr("Apply") } else { tr("Place") };
                let fine = shape.is_some_and(|s| s.1.is_ok());
                done = ui.add_enabled(fine, egui::Button::new(word)).clicked();
            });
        if from_file {
            if let Some(path) = rfd::FileDialog::new()
                .add_filter("Nurbix", &["nbx"])
                .pick_file()
            {
                self.own_take(Feature::read(&path));
            }
        }
        if let Some(n) = asked {
            self.own_take(own::find(&n));
        }
        if let (Some(n), Some(d)) = (resized, &mut self.own.draft) {
            if let Err(e) = d.placed.resize(Some(n)) {
                self.own.said = Some(e);
            }
        }
        if done {
            self.own_place();
        }
        if !open {
            self.own = OwnTool {
                making: self.own.making,
                ..Default::default()
            };
            self.upload_pending = true;
        }
    }

    fn own_take(&mut self, f: Result<Arc<Feature>, String>) {
        match f {
            Ok(f) => {
                self.own.feature = Some(f);
                self.own.said = None;
                if self.own.draft.as_ref().is_some_and(|d| d.step.is_none()) {
                    self.own.draft = None;
                }
                self.own.shape = None;
                self.own_seat();
            }
            Err(e) => self.own.said = Some(crate::i18n::tr_said(&e)),
        }
    }

    /// The feature as it is set goes into the body.
    fn own_place(&mut self) {
        let Some(d) = self.own.draft.take() else {
            return;
        };
        self.own.shape = None;
        self.upload_pending = true;
        let edit = FaceEdit::Placed(Arc::new(d.placed));
        let Some(at) = d.step else {
            // (the next one where another place is picked)
            let hit = self.face_hit.unwrap_or(Vec3::ZERO);
            self.own.picked = self.selected_face.map(|(id, f)| (id, f, hit));
            let id = d.body;
            self.when_built(move |app| app.commit_face_edit(id, edit));
            return;
        };
        let before = self.bodies.clone();
        let rev = self.rev();
        if let Some(b) = self.bodies.iter_mut().find(|b| b.id == d.body) {
            if let Some(Geometry::FaceEdit { edit: e, .. }) =
                crate::params::node_at_mut(&mut b.geom, &at)
            {
                *e = edit;
                b.rev = rev;
                self.push_undo(before);
            }
        }
        self.own.open = false;
        self.apply_parameters();
    }

    /// Edit ▸ Make a feature…
    fn own_making_ui(&mut self, ctx: &egui::Context) {
        if !self.own.making {
            return;
        }
        let (mut open, mut changed, mut save) = (true, false, None);
        let mut recipe = self.settings.feature.clone().unwrap_or_default();
        crate::ui::task_window(tr("Make a feature"))
            .open(&mut open)
            .show(ctx, |ui| {
                ui.weak(tr(
                    "Draw it as it stands on a part whose face is the XY plane, Z pointing out \
                     of the part. What is cut goes below, and a little above, that plane.",
                ));
                egui::Grid::new("own_roles").num_columns(2).show(ui, |ui| {
                    for b in self.bodies.iter().filter(|b| b.visible && !b.used) {
                        ui.label(&b.name);
                        let now = recipe.roles.iter().find(|r| r.0 == b.id).map(|r| r.1);
                        let mut then = now;
                        ui.horizontal(|ui| {
                            for (r, word) in [
                                (Some(Role::Add), tr("add")),
                                (Some(Role::Cut), tr("cut")),
                                (None, tr("neither")),
                            ] {
                                ui.radio_value(&mut then, r, word);
                            }
                        });
                        if then != now {
                            recipe.roles.retain(|r| r.0 != b.id);
                            recipe.roles.extend(then.map(|r| (b.id, r)));
                            changed = true;
                        }
                        ui.end_row();
                    }
                });
                ui.label(tr("What it is for"));
                changed |= ui
                    .add(
                        egui::TextEdit::multiline(&mut recipe.about)
                            .desired_rows(2)
                            .desired_width(f32::INFINITY),
                    )
                    .changed();
                let none = Default::default();
                let (asks, follows): (Vec<_>, Vec<_>) = self
                    .settings
                    .parameters
                    .iter()
                    .filter(|(n, _)| n != own::MATERIAL)
                    .partition(|(_, e)| crate::expr::eval(e, &none).is_ok());
                let names = |v: &[&(String, String)]| {
                    v.iter()
                        .map(|x| x.0.as_str())
                        .collect::<Vec<_>>()
                        .join(", ")
                };
                if asks.is_empty() {
                    ui.weak(tr(
                        "It has no values: parameters given as numbers (Edit ▸ Parameters…) \
                         become the feature's.",
                    ));
                } else {
                    ui.label(tf!("Its values: {}", names(&asks)));
                }
                if !follows.is_empty() {
                    ui.label(tf!("worked out from them: {}", names(&follows)));
                }
                ui.weak(tr(
                    "A parameter called material is given how thick the part is under it.",
                ));
                if ui
                    .add_enabled(
                        !recipe.roles.is_empty(),
                        egui::Button::new(tr("Keep among my features…")),
                    )
                    .clicked()
                {
                    save = own::folder();
                }
            });
        if changed {
            self.settings.feature = Some(recipe).filter(|r| *r != Recipe::default());
            self.dirty = true;
            self.edit_started = true;
        }
        if let Some(dir) = save {
            self.own_keep(&dir);
        }
        self.own.making = open;
    }

    /// The project kept as a feature in a file, in the folder of one's own features unless
    /// another is chosen.
    fn own_keep(&mut self, dir: &std::path::Path) {
        let text = crate::doc::save_project(&self.bodies, &self.settings);
        // (tried first, as it would be placed)
        let f = Feature::of("", &text);
        let made = f.values(None).map(|v| {
            let thick = f.asks_material().then_some(10.0);
            f.made(&(None, v, thick))
        });
        let wrong = match &made {
            Err(e) => Some(e.clone()),
            Ok(m) => m.as_ref().as_ref().err().cloned(),
        };
        if let Some(e) = wrong {
            self.status = tf!("It cannot be placed: {}", crate::i18n::tr_said(&e));
            return;
        }
        let _ = std::fs::create_dir_all(dir);
        let stem = self.path.as_ref().and_then(|p| p.file_stem());
        let stem = stem.map_or("feature".into(), |s| s.to_string_lossy());
        if let Some(path) = rfd::FileDialog::new()
            .set_directory(dir)
            .add_filter("Nurbix", &["nbx"])
            .set_file_name(format!("{stem}.nbx"))
            .save_file()
        {
            self.status = match std::fs::write(&path, text) {
                Ok(()) => tf!("Saved {}", path.display()),
                Err(e) => tf!("Save failed: {}", e),
            };
            self.own.list = own::library();
        }
    }
}
