//! Analysis ▸ Compare shapes…: two bodies, or the model and an earlier state of it, compared
//! face by face (see [`crate::changes`]): new faces green, those with another outline amber,
//! those gone red, with the volume, area and mass before and after.

use super::NurbixApp;
use crate::changes::{all, between, csv, in_one_place, told_once, Change, Fate, Kind, Side};
use crate::i18n::{tf, tr};
use crate::model::{refresh_cache, BuiltCache};
use eframe::egui::{self, Color32, RichText};
use std::path::Path;

#[derive(Default)]
pub struct ChangesState {
    pub open: bool,
    /// What was compared with what.
    title: String,
    /// The model then, and what came of it.
    key: u64,
    list: Vec<Change>,
    /// Those told, and how often each is there (see [`told_once`]).
    rows: Vec<(usize, usize)>,
    pick: Option<usize>,
}

fn paint(f: Fate) -> [f32; 3] {
    match f {
        Fate::Same => [0.62, 0.64, 0.67],
        Fate::Outline => [0.93, 0.68, 0.18],
        Fate::Other => [0.22, 0.72, 0.38],
    }
}

const GONE: [f32; 3] = [0.92, 0.22, 0.20];

fn colour(c: [f32; 3]) -> Color32 {
    let [r, g, b] = c.map(|x| (x * 255.0) as u8);
    Color32::from_rgb(r, g, b)
}

impl NurbixApp {
    /// Two bodies picked are compared at once, the first the one before.
    pub(super) fn open_changes(&mut self) {
        self.changes.open = true;
        self.changes.list.clear();
        self.changes.title.clear();
        self.upload_pending = true;
        let ids = self.picked_bodies();
        if let [a, b] = ids[..] {
            self.compare_bodies(a, b);
        }
    }

    fn compare_bodies(&mut self, a: u64, b: u64) {
        self.when_built(move |app| {
            refresh_cache(&app.bodies, &mut app.cache);
            let sides = Side::all(&app.bodies, &app.cache);
            let find = |id: u64| sides.iter().find(|s| s.body.id == id).cloned();
            let (Some(old), Some(new)) = (find(a), find(b)) else {
                app.status = tr("Compare shapes: a body has no solid").into();
                return;
            };
            let title = format!("{} → {}", old.body.name, new.body.name);
            let key = app.bodies_fingerprint();
            app.run_task(tr("Compare shapes").into(), &[a, b], move || {
                let list = vec![between(&old, &new, in_one_place(&old, &new))];
                Box::new(move |app| app.changes_take(title, key, list))
            });
        });
    }

    /// The model compared with the project in `text`, whose linked files lie beside `path`.
    pub(super) fn compare_with(&mut self, title: String, text: String, path: &Path) {
        let dir = path.parent().map(Path::to_path_buf);
        self.changes.open = true;
        self.when_built(move |app| {
            refresh_cache(&app.bodies, &mut app.cache);
            let new = Side::all(&app.bodies, &app.cache);
            let key = app.bodies_fingerprint();
            app.run_task(tr("Compare shapes").into(), &app.visible_ids(), move || {
                let old = crate::doc::load_project(&text, 1).map(|(mut bodies, _)| {
                    if let Some(dir) = dir {
                        crate::partfile::resolve(&mut bodies, &dir);
                    }
                    let mut cache = BuiltCache::default();
                    refresh_cache(&bodies, &mut cache);
                    Side::all(&bodies, &cache)
                });
                let list = old.map(|old| all(&old, &new));
                Box::new(move |app| match list {
                    Ok(list) => app.changes_take(title, key, list),
                    Err(e) => app.status = tf!("Compare failed: {}", e),
                })
            });
        });
    }

    fn changes_take(&mut self, title: String, key: u64, list: Vec<Change>) {
        let n = list
            .iter()
            .filter(|c| c.kind != Kind::Same || c.moved)
            .count();
        self.status = match n {
            0 => tr("Compare shapes: no differences").into(),
            n => tf!("Compare shapes: {} of {} bodies differ", n, list.len()),
        };
        self.changes = ChangesState {
            open: true,
            title,
            key,
            rows: told_once(&list),
            list,
            pick: None,
        };
        self.selected = None;
        self.selected_face = None;
        self.upload_pending = true;
    }

    /// The faces to draw in the place of the bodies, and those gone.
    pub(super) fn changes_shown(&self) -> Option<Vec<&Change>> {
        let c = &self.changes;
        (c.open && !c.list.is_empty() && c.key == self.bodies_fingerprint()).then(|| match c.pick {
            Some(k) => c.list.get(k).into_iter().collect(),
            None => c.list.iter().collect(),
        })
    }

    pub(super) fn changes_scene(
        &self,
        tris: &mut Vec<crate::gpu::Vertex>,
        indices: &mut Vec<u32>,
        over: (&mut Vec<crate::gpu::Vertex>, &mut Vec<u32>),
        lines: &mut Vec<crate::gpu::LineVertex>,
    ) {
        for c in self.changes_shown().into_iter().flatten() {
            for (mesh, fate) in &c.drawn {
                let at = tris.len();
                crate::model::push_flat(tris, indices, mesh, paint(*fate));
                // (round faces as smooth as they are drawn otherwise; every triangle has its own
                // three corners)
                for (v, n) in tris[at..].iter_mut().zip(&mesh.normals) {
                    v.normal = [n.x as f32, n.y as f32, n.z as f32];
                }
            }
            crate::model::push_flat(over.0, over.1, &c.gone, GONE);
            lines.extend(c.lines.iter().flatten().map(|p| crate::gpu::LineVertex {
                pos: [p.x as f32, p.y as f32, p.z as f32],
                color: [0.06, 0.07, 0.08],
            }));
        }
    }

    pub(super) fn changes_ui(&mut self, ctx: &egui::Context) {
        if !self.changes.open {
            return;
        }
        let two = self.picked_bodies();
        let stale = !self.changes.list.is_empty() && self.changes.key != self.bodies_fingerprint();
        let state = &self.changes;
        let (mut open, mut pick) = (true, state.pick);
        let (mut file, mut pair, mut save, mut close) = (false, false, false, false);
        crate::ui::task_window(tr("Compare shapes")).open(&mut open).show(ctx, |ui| {
            ui.weak(tr("What changed between two states of a part, face by face. Select two bodies, the earlier one first, or take an earlier project file; File ▸ Revisions compares with a revision."));
            ui.horizontal_wrapped(|ui| {
                pair = ui.add_enabled(two.len() == 2, egui::Button::new(tr("Compare the two selected"))).clicked();
                file = ui.button(tr("With a project file…")).clicked();
            });
            if stale {
                ui.colored_label(ui.visuals().warn_fg_color, tr("The model changed since: compare again."));
            }
            if !state.title.is_empty() {
                ui.separator();
                ui.strong(&state.title);
                ui.horizontal_wrapped(|ui| {
                    for (c, text) in [(paint(Fate::Other), "new"), (paint(Fate::Outline), "other outline"), (GONE, "gone"), (paint(Fate::Same), "unchanged")] {
                        ui.colored_label(colour(c), "■");
                        ui.label(tr(text));
                    }
                });
            }
            egui::ScrollArea::vertical().max_height(420.0).show(ui, |ui| {
                for (k, times) in state.rows.iter().copied() {
                    let c = &state.list[k];
                    ui.separator();
                    let mut said = tr(c.kind.label()).to_string();
                    if c.moved {
                        said += &format!(", {}", tr("moved"));
                    }
                    if times > 1 {
                        said += &format!(" ({times}×)");
                    }
                    let row = RichText::new(format!("{}: {said}", c.name)).strong();
                    if ui.selectable_label(pick == Some(k), row).on_hover_text(tr("show this one alone")).clicked() {
                        pick = (pick != Some(k)).then_some(k);
                    }
                    if c.kind == Kind::Same {
                        continue;
                    }
                    egui::Grid::new(("changes", k)).num_columns(2).striped(true).show(ui, |ui| {
                        for (n, v) in c.figures() {
                            ui.label(tr(n));
                            // (the width of the panel is not enough for both on one line)
                            ui.label(v.replace(" → ", " →\n"));
                            ui.end_row();
                        }
                    });
                }
            });
            ui.horizontal(|ui| {
                if !state.list.is_empty() {
                    save = ui.button(tr("Save table…")).clicked();
                }
                close = ui.button(tr("Close")).clicked();
            });
        });
        if pick != self.changes.pick {
            self.changes.pick = pick;
            self.upload_pending = true;
        }
        if let (true, [a, b]) = (pair, &two[..]) {
            self.compare_bodies(*a, *b);
        }
        if file {
            let path = rfd::FileDialog::new()
                .add_filter(tr("Nurbix project"), &["nbx"])
                .pick_file();
            if let Some(p) = path {
                let name = p
                    .file_name()
                    .map_or(String::new(), |n| n.to_string_lossy().into_owned());
                match std::fs::read_to_string(&p) {
                    Ok(text) => self.compare_with(tf!("From {} to the model now", name), text, &p),
                    Err(e) => self.status = tf!("Open failed: {}", e),
                }
            }
        }
        if save {
            let path = rfd::FileDialog::new()
                .add_filter("CSV", &["csv"])
                .set_file_name("changes.csv")
                .save_file();
            if let Some(path) = path {
                self.status = match std::fs::write(&path, csv(&self.changes.list)) {
                    Ok(()) => tf!("Saved {}", path.display()),
                    Err(e) => tf!("Could not save: {}", e),
                };
            }
        }
        if close || !open {
            self.changes = ChangesState::default();
            self.upload_pending = true;
        }
    }

    /// For screenshots: a bracket and what became of it, compared.
    pub(super) fn changes_demo(&mut self) {
        use crate::model::{Geometry, Operand};
        use nurbix_brep::Xform;
        use nurbix_mesh::csg::BoolOp;
        use nurbix_nurbs::Vec3;
        use std::sync::Arc;
        let on = |geom, x, y, z| {
            Arc::new(Operand {
                geom,
                xf: Xform::translation(Vec3::new(x, y, z)),
            })
        };
        let made = |hole: f64, post: f64, extra: bool| {
            let base = Geometry::Box {
                sx: 90.0,
                sy: 50.0,
                sz: 12.0,
            };
            let post = Geometry::Box {
                sx: 14.0,
                sy: 50.0,
                sz: post,
            };
            let mut g = Geometry::Boolean {
                a: on(base, 0.0, 0.0, 0.0),
                b: on(post, 0.0, 0.0, 12.0),
                op: BoolOp::Union,
            };
            let mut bores = vec![(35.0, hole)];
            if extra {
                bores.push((68.0, 5.5));
            }
            for (x, r) in bores {
                let tool = on(Geometry::Cylinder { r, h: 40.0 }, x, 25.0, -10.0);
                g = Geometry::Boolean {
                    a: on(g, 0.0, 0.0, 0.0),
                    b: tool,
                    op: BoolOp::Subtract,
                };
            }
            g
        };
        let a = self.add(made(9.0, 45.0, false), [0.0; 3]);
        let b = self.add(made(12.0, 34.0, true), [0.0; 3]);
        for (id, name) in [(a, tr("Bracket, first")), (b, tr("Bracket, second"))] {
            if let Some(x) = self.bodies.iter_mut().find(|x| x.id == id) {
                x.name = name.into();
                x.density = 7.85e-3;
            }
        }
        self.pick_bodies(&[a, b]);
        self.open_changes();
        self.fit_view();
    }
}
