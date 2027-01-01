//! Components in the window (see `crate::assembly`): making one of the picked bodies, putting
//! in another, editing one in place, and what the other commands do to a body of one.

use super::NurbixApp;
use crate::assembly::{self, Assembly};
use crate::i18n::{tf, tr};
use crate::model::{refresh_cache, world_bounds, Body};
use crate::ui::icons::{self, Icon};
use crate::variant;
use eframe::egui;
use nurbix_brep::Xform;
use nurbix_nurbs::Vec3;

/// A member of the family in a part file to be chosen, for a new component or for one there is.
pub(super) struct MemberPick {
    path: std::path::PathBuf,
    names: Vec<String>,
    find: String,
    comp: Option<u64>,
}

impl NurbixApp {
    /// Bodies and components brought into one after what was done to either.
    /// What is mated inside components goes along with faces that have moved.
    pub(super) fn settle_inside(&mut self) {
        assembly::settle_inside(
            &mut self.bodies,
            &mut self.settings.bindings,
            &mut self.next_id,
        );
    }

    pub(super) fn settle_components(&mut self) {
        // (shapes that follow others are numbered as bodies are: what is changed next has to
        // be told from them)
        self.next_rev = self.next_rev.max(self.next_id);
        if self.at_rest.holds(&self.bodies, &self.settings.bindings) {
            return;
        }
        let of_files = |a: &Assembly| -> Vec<(u64, String)> {
            let tied = a.defs.iter().filter(|d| d.file.is_some());
            tied.map(|d| (d.id, d.name.clone())).collect()
        };
        let before = of_files(&self.bodies.assembly);
        let changed = assembly::settle(
            &mut self.bodies,
            &mut self.settings.bindings,
            &mut self.next_id,
        );
        if !before.is_empty() {
            let a = &self.bodies.assembly;
            let loose = |d: &&(u64, String)| a.def(d.0).is_some_and(|d| d.file.is_none());
            if let Some((_, name)) = before.iter().find(loose) {
                self.status = tf!(
                    "{} was changed here: it does not follow its file any more",
                    name
                );
            }
        }
        // (what comes apart in the exploded view goes along; no change of the drawing's own)
        for drawing in [&mut self.settings.drawing, &mut self.drawing_rest] {
            crate::explode::refresh(&self.bodies, &mut drawing.exploded);
        }
        self.at_rest = assembly::Rest::of(&self.bodies, &self.settings.bindings);
        self.upload_pending |= changed;
    }

    /// The components that move as one the picked bodies are of, and the picked bodies that are
    /// of none.
    pub(super) fn picked_units(&self) -> (Vec<u64>, Vec<u64>) {
        let picked = self.picked_bodies();
        let (mut units, mut single) = (Vec::new(), Vec::new());
        for id in picked {
            let b = self.bodies.iter().find(|b| b.id == id);
            match b.map(|b| self.component_around(b)) {
                Some(Some(u)) if !units.contains(&u) => units.push(u),
                Some(None) => single.push(id),
                _ => {}
            }
        }
        (units, single)
    }

    /// The component body `b` is taken with: also of what moves by itself in a flexible one.
    pub(super) fn component_around(&self, b: &Body) -> Option<u64> {
        self.bodies.assembly.unit(b.member?.comp)
    }

    fn component_around_id(&self, id: u64) -> Option<u64> {
        let b = self.bodies.iter().find(|b| b.id == id)?;
        self.component_around(b)
    }

    /// Body `id`, with the bodies that move as one with it after it.
    pub(super) fn whole_unit(&self, id: u64) -> Vec<u64> {
        let unit = self.bodies.iter().find(|b| b.id == id).and_then(Body::unit);
        let with = |b: &&Body| b.id != id && unit.is_some() && b.unit() == unit;
        let others = self.bodies.iter().filter(with).map(|b| b.id);
        std::iter::once(id).chain(others).collect()
    }

    /// The bodies of component `comp` and of those in it.
    pub(super) fn bodies_in(&self, comp: u64) -> Vec<u64> {
        let under = self.bodies.assembly.under(comp);
        let its = |b: &&Body| b.member.is_some_and(|p| under.contains(&p.comp));
        self.bodies.iter().filter(its).map(|b| b.id).collect()
    }

    /// Changes the components as one undo step.
    pub(super) fn change_components(&mut self, f: impl FnOnce(&mut Self)) {
        self.settle_components();
        let (before, params) = (self.bodies.clone(), self.param_state());
        f(self);
        self.push_undo_with(before, params);
        self.selected_face = None;
        self.selected_edge = None;
        self.upload_pending = true;
    }

    /// Assembly ▸ Make a component: of the picked bodies and components.
    pub(super) fn make_component(&mut self) {
        let (units, single) = self.picked_units();
        let one = match (units.as_slice(), single.as_slice()) {
            ([], [id]) => self.bodies.iter().find(|b| b.id == *id),
            _ => None,
        };
        // a part alone is named by its body
        let name = one.map_or_else(
            || {
                let used = |n: &String| self.bodies.assembly.defs.iter().any(|d| d.name == *n);
                let names = (1..).map(|k| format!("{} {k}", tr("Assembly")));
                names.into_iter().find(|n| !used(n)).unwrap_or_default()
            },
            |b| crate::model::leaf_name(&b.name).to_string(),
        );
        self.settle_components();
        let (before, params) = (self.bodies.clone(), self.param_state());
        let made = assembly::make(
            &mut self.bodies,
            &mut self.settings.bindings,
            &mut self.next_id,
            &single,
            &units,
            &name,
        );
        match made {
            Ok(comp) => {
                self.push_undo_with(before, params);
                self.pick_component(comp);
                self.status = tf!(
                    "{} is a component now: put in more of it with Duplicate or Pattern",
                    name
                );
            }
            Err(e) => self.status = crate::i18n::tr_said(e),
        }
    }

    pub(super) fn pick_component(&mut self, comp: u64) {
        let ids = self.bodies_in(comp);
        self.pick_bodies(&ids);
    }

    /// Another component of the part of `comp` at `at`; its number.
    pub(super) fn insert_like(&mut self, comp: u64, at: Xform) -> Option<u64> {
        let def = self.bodies.assembly.comp(comp)?.def;
        let made = assembly::insert(
            &mut self.bodies,
            &mut self.settings.bindings,
            &mut self.next_id,
            def,
            at,
        );
        match made {
            Ok(id) => {
                assembly::bend_like(
                    &mut self.bodies,
                    &mut self.settings.bindings,
                    &mut self.next_id,
                    id,
                    comp,
                );
                Some(id)
            }
            Err(e) => {
                self.status = crate::i18n::tr_said(e);
                None
            }
        }
    }

    /// One more of each picked component, beside them.
    pub(super) fn duplicate_components(&mut self, units: &[u64]) {
        refresh_cache(&self.bodies, &mut self.cache);
        let bodies: Vec<Body> = self
            .bodies
            .iter()
            .filter(|b| self.component_around(b).is_some_and(|u| units.contains(&u)))
            .cloned()
            .collect();
        let width = world_bounds(&bodies, &self.cache, false).map_or(1.0, |(l, h)| h.x - l.x);
        let step = Xform::translation(Vec3::new(width * 1.2 + 0.5, 0.0, 0.0));
        let units = units.to_vec();
        self.change_components(|app| {
            let mut made = Vec::new();
            for u in units {
                let Some(at) = app.bodies.assembly.comp(u).map(|c| c.at.then(&step)) else {
                    continue;
                };
                if let Some(id) = app.insert_like(u, at) {
                    made.extend(app.bodies_in(id));
                }
            }
            app.pick_bodies(&made);
        });
    }

    /// Opens component `comp` for editing in place; none closes the open one.
    pub(super) fn open_component(&mut self, comp: Option<u64>) {
        if comp == self.bodies.assembly.open {
            return;
        }
        if comp.is_some_and(|c| self.bodies.assembly.is_image(c)) {
            self.status = tr(variant::MIRRORED).into();
            return;
        }
        assembly::open(
            &mut self.bodies,
            &mut self.settings.bindings,
            &mut self.next_id,
            comp,
        );
        self.status = match comp.and_then(|c| self.bodies.assembly.comp(c)) {
            Some(c) => tf!(
                "{} is open: what is done to it is done to every one of it",
                c.name
            ),
            None => tr("Editing in place is finished").into(),
        };
        self.upload_pending = true;
    }

    /// Edit in place, or finish it: the picked component within the open one, else out by one.
    pub(super) fn toggle_open_component(&mut self) {
        let (units, _) = self.picked_units();
        match units.first() {
            Some(&u) => self.open_component(Some(u)),
            None => {
                let a = &self.bodies.assembly;
                let out = a.open.and_then(|c| a.comp(c)).and_then(|c| c.parent);
                self.open_component(out);
            }
        }
    }

    /// Makes component `comp` flexible, or rigid again.
    pub(super) fn bend_component(&mut self, comp: u64, loose: bool) {
        let Some(name) = self.bodies.assembly.comp(comp).map(|c| c.name.clone()) else {
            return;
        };
        self.settle_components();
        let (before, params) = (self.bodies.clone(), self.param_state());
        let done = assembly::bend(
            &mut self.bodies,
            &mut self.settings.bindings,
            &mut self.next_id,
            comp,
            loose,
        );
        self.status = match done {
            Ok(()) => {
                self.push_undo_with(before, params);
                self.upload_pending = true;
                match loose {
                    true => tf!("{} is flexible: with Move, drag what is mated in it", name),
                    false => tf!("{} is rigid again, as its part has it", name),
                }
            }
            Err(e) => crate::i18n::tr_said(e),
        };
    }

    pub(super) fn separate_component(&mut self, comp: u64) {
        self.change_components(|app| {
            assembly::separate(
                &mut app.bodies,
                &mut app.settings.bindings,
                &mut app.next_id,
                comp,
            );
        });
        if let Some(c) = self.bodies.assembly.comp(comp) {
            self.status = tf!("{} is a part of its own now", c.name);
        }
    }

    /// What is changed on component `comp` from now on is so there only; or (`on` false) it is
    /// as its part again.
    pub(super) fn part_component(&mut self, comp: u64, on: bool) {
        self.settle_components();
        let (before, params) = (self.bodies.clone(), self.param_state());
        let parted = if on {
            variant::part_ways
        } else {
            variant::rejoin
        };
        let (b, ids) = (&mut self.settings.bindings, &mut self.next_id);
        let done = parted(&mut self.bodies, b, ids, comp);
        let name = self.bodies.assembly.comp(comp).map(|c| c.name.clone());
        let name = name.unwrap_or_default();
        self.status = match done {
            Ok(()) => {
                self.push_undo_with(before, params);
                self.selected_face = None;
                self.selected_edge = None;
                self.upload_pending = true;
                match on {
                    true => tf!("What is changed on {} is so here only now", name),
                    false => tf!("{} is as its part again", name),
                }
            }
            Err(e) => crate::i18n::tr_said(e),
        };
    }

    pub(super) fn dissolve_component(&mut self, comp: u64) {
        self.change_components(|app| {
            assembly::dissolve(
                &mut app.bodies,
                &mut app.settings.bindings,
                &mut app.next_id,
                comp,
            );
        });
        self.status = tr("Taken apart: its bodies stand by themselves").into();
    }

    /// Deletes components (no undo bookkeeping). What a configuration leaves out of a body of
    /// theirs it leaves out of the same body elsewhere.
    pub(super) fn remove_components(&mut self, comps: &[u64]) {
        for &comp in comps {
            let gone = self.bodies_in(comp);
            for c in &mut self.settings.configurations {
                for (id, _) in &mut c.suppressed {
                    if gone.contains(id) {
                        let left = assembly::alike(&self.bodies, *id);
                        let left = left.into_iter().find(|x| !gone.contains(x));
                        *id = left.unwrap_or(*id);
                    }
                }
            }
            assembly::remove(
                &mut self.bodies,
                &mut self.settings.bindings,
                &mut self.next_id,
                comp,
            );
        }
    }

    /// Renames the part `comp` is of, and all of it by number.
    pub(super) fn rename_component(&mut self, comp: u64, name: &str) {
        self.change_components(|app| assembly::rename(&mut app.bodies, comp, name));
    }

    /// Assembly ▸ Insert a part file…: a project put in as a component that follows its file.
    pub(super) fn insert_part_file(&mut self) {
        let Some(path) = rfd::FileDialog::new()
            .add_filter(tr("Nurbix project"), &["nbx"])
            .pick_file()
        else {
            return;
        };
        self.insert_part_from(&path);
    }

    /// The files the model is of: what a part's file must not be.
    fn own_files(&self) -> Vec<std::path::PathBuf> {
        let own = self.path.as_ref();
        own.and_then(|p| std::fs::canonicalize(p).ok())
            .into_iter()
            .collect()
    }

    /// The project at `path` put in; of a family, the member is asked for first.
    pub(super) fn insert_part_from(&mut self, path: &std::path::Path) {
        match crate::partfile::members(path) {
            Ok(names) if !names.is_empty() => self.ask_member(path, names, None),
            _ => self.insert_member(path, None),
        }
    }

    fn ask_member(&mut self, path: &std::path::Path, names: Vec<String>, comp: Option<u64>) {
        self.member_pick = Some(MemberPick {
            path: path.to_path_buf(),
            names,
            find: String::new(),
            comp,
        });
    }

    /// The window that asks which member of a family it is to be.
    pub(super) fn member_pick_ui(&mut self, ctx: &egui::Context) {
        let Some(pick) = &mut self.member_pick else {
            return;
        };
        let now = pick.comp.and_then(|c| {
            let link = self.bodies.assembly.def_of(c)?.file.as_ref()?;
            link.member.clone()
        });
        let mut open = true;
        let mut chosen: Option<Option<String>> = None;
        let title = pick.path.file_stem().map(|n| n.to_string_lossy());
        egui::Window::new(tf!("Which {}?", title.unwrap_or_default()))
            .id(egui::Id::unique("member-pick"))
            .fade_in(false)
            .open(&mut open)
            .collapsible(false)
            .resizable(false)
            .anchor(egui::Align2::CENTER_CENTER, egui::Vec2::ZERO)
            .show(ctx, |ui| {
                ui.set_width(300.0);
                if pick.names.len() > 12 {
                    let r = ui.add(
                        egui::TextEdit::singleline(&mut pick.find)
                            .hint_text(tr("Search"))
                            .desired_width(f32::INFINITY),
                    );
                    if ui.memory(|m| m.focused().is_none()) {
                        r.request_focus();
                    }
                }
                let find = pick.find.trim().to_lowercase();
                let names = pick.names.iter();
                let names: Vec<&String> =
                    names.filter(|n| n.to_lowercase().contains(&find)).collect();
                let enter = ui.input(|i| i.key_pressed(egui::Key::Enter));
                if let ([one], true) = (&names[..], enter) {
                    chosen = Some(Some(one.to_string()));
                }
                egui::ScrollArea::vertical()
                    .max_height(320.0)
                    .auto_shrink([false, true])
                    .show_rows(ui, 24.0, names.len(), |ui, shown| {
                        for n in &names[shown] {
                            let on = now.as_ref() == Some(*n);
                            let w = egui::vec2(ui.available_width(), 24.0);
                            let b = egui::Button::selectable(on, n.as_str()).min_size(w);
                            if ui.add(b).clicked() {
                                chosen = Some(Some(n.to_string()));
                            }
                        }
                    });
                ui.separator();
                if ui
                    .button(tr("As the project is"))
                    .on_hover_text(tr("the member it was saved with, whichever that is later"))
                    .clicked()
                {
                    chosen = Some(None);
                }
            });
        let esc = ctx.input(|i| i.key_pressed(egui::Key::Escape));
        if let Some(member) = chosen {
            let (path, comp) = (pick.path.clone(), pick.comp);
            self.member_pick = None;
            match comp {
                Some(c) => self.exchange_member(c, &path, member.as_deref()),
                None => self.insert_member(&path, member.as_deref()),
            }
        } else if !open || esc {
            self.member_pick = None;
        }
    }

    /// The definition `read` is, put among those of the model if it is not there as it is.
    pub(super) fn definition_of(&mut self, read: crate::partfile::Read) -> u64 {
        // a file that is here already is the same part
        // (written since it was read, it is taken over first)
        let same = |d: &&assembly::Def| match (&d.file, &read.link) {
            (Some(f), Some(l)) => f.alike(l),
            _ => false,
        };
        let known = self.bodies.assembly.defs.iter().find(same);
        let fresh = known.is_some_and(|d| d.file == read.link);
        let known = known.map(|d| d.id);
        known.filter(|_| fresh).unwrap_or_else(|| {
            crate::partfile::put(
                &mut self.bodies,
                &mut self.settings.bindings,
                &mut self.next_id,
                &mut self.next_rev,
                read,
                known,
            )
        })
    }

    /// Component `comp` becomes another member of the family in the file at `path`.
    pub(super) fn exchange_member(
        &mut self,
        comp: u64,
        path: &std::path::Path,
        member: Option<&str>,
    ) {
        let read = match crate::partfile::read(path, member, &self.own_files()) {
            Ok(r) => r,
            Err(e) => {
                self.status = tf!("Import failed: {}", crate::i18n::tr_said(&e));
                return;
            }
        };
        self.change_components(|app| {
            let def = app.definition_of(read);
            let done = crate::partfile::exchange(
                &mut app.bodies,
                &mut app.settings.bindings,
                &mut app.next_id,
                comp,
                def,
            );
            app.settle_components();
            app.pick_component(comp);
            app.status = match (done, app.bodies.assembly.comp(comp)) {
                (Err(e), _) => crate::i18n::tr_said(e),
                (_, Some(c)) => tf!("It is {} now", c.name),
                _ => String::new(),
            };
        });
        self.part_files.0 = self.part_stamps();
    }

    pub(super) fn insert_member(&mut self, path: &std::path::Path, member: Option<&str>) {
        let read = match crate::partfile::read(path, member, &self.own_files()) {
            Ok(r) => r,
            Err(e) => {
                self.status = tf!("Import failed: {}", crate::i18n::tr_said(&e));
                return;
            }
        };
        self.settle_components();
        // beside what there is
        refresh_cache(&self.bodies, &mut self.cache);
        let there = world_bounds(&self.bodies, &self.cache, true);
        self.change_components(|app| {
            let def = app.definition_of(read);
            let made = assembly::insert(
                &mut app.bodies,
                &mut app.settings.bindings,
                &mut app.next_id,
                def,
                Xform::IDENTITY,
            );
            let comp = match made {
                Ok(comp) => comp,
                Err(e) => {
                    app.status = crate::i18n::tr_said(e);
                    return;
                }
            };
            let ids = app.bodies_in(comp);
            if let Some((_, hi)) = there {
                refresh_cache(&app.bodies, &mut app.cache);
                let its = app.bodies.iter().filter(|b| ids.contains(&b.id));
                let its: Vec<Body> = its.cloned().collect();
                if let Some((lo, h)) = world_bounds(&its, &app.cache, false) {
                    let step = Vec3::new(hi.x - lo.x + 0.2 * (h.x - lo.x) + 0.5, 0.0, 0.0);
                    assembly::shift(&mut app.bodies, comp, &Xform::translation(step));
                    app.settle_components();
                }
            }
            app.pick_bodies(&ids);
            app.status = tf!("Inserted {}", path.display());
        });
        self.part_files.0 = self.part_stamps();
        self.fit_pending = there.is_none();
    }

    /// The part of component `comp` saved as a project of its own, which it follows from then on.
    pub(super) fn save_part_file(&mut self, comp: u64) {
        let Some(name) = self.bodies.assembly.def_of(comp).map(|d| d.name.clone()) else {
            return;
        };
        let name: String = name
            .chars()
            .map(|c| if "/\\:*?\"<>|".contains(c) { '_' } else { c })
            .collect();
        let picked = rfd::FileDialog::new()
            .add_filter(tr("Nurbix project"), &["nbx"])
            .set_file_name(format!("{name}.nbx"))
            .save_file();
        if let Some(path) = picked {
            self.save_part_to(comp, &path);
        }
    }

    pub(super) fn save_part_to(&mut self, comp: u64, path: &std::path::Path) {
        self.settle_components();
        let Some(def) = self.bodies.assembly.comp(comp).map(|c| c.def) else {
            return;
        };
        let made = crate::partfile::project_of(&self.bodies, def, &self.settings);
        let Some((model, settings)) = made else {
            return;
        };
        let text = crate::partfile::text_at(&model, &settings, path);
        if let Err(e) = crate::autosave::write_whole(path, &text) {
            self.status = tf!("Save failed: {}", e);
            return;
        }
        let read = match crate::partfile::read(path, None, &self.own_files()) {
            Ok(r) => r,
            Err(e) => {
                self.status = tf!("Save failed: {}", crate::i18n::tr_said(&e));
                return;
            }
        };
        self.change_components(|app| {
            crate::partfile::tie(
                &mut app.bodies,
                &mut app.settings.bindings,
                &mut app.next_id,
                &mut app.next_rev,
                def,
                read,
            );
            app.pick_component(comp);
        });
        self.part_files.0 = self.part_stamps();
        self.status = tf!("Saved {}", path.display());
    }

    /// Definition `def` stays as it is, whatever becomes of its file.
    fn untie_part(&mut self, def: u64) {
        self.change_components(|app| crate::partfile::untie(&mut app.bodies, def));
        self.status = tr("It stays as it is now, whatever becomes of the file").into();
    }

    /// How the files of the parts stand now.
    pub(super) fn part_stamps(&self) -> Vec<super::PartStamp> {
        let files = self
            .bodies
            .assembly
            .defs
            .iter()
            .filter_map(|d| d.file.as_ref());
        let mut out: Vec<super::PartStamp> = Vec::new();
        for f in files {
            if out.iter().all(|(p, _)| *p != f.path) {
                let meta = std::fs::metadata(&f.path).ok();
                let stamp = meta.and_then(|m| Some((m.modified().ok()?, m.len())));
                out.push((f.path.clone(), stamp));
            }
        }
        out
    }

    /// Every two seconds: a part whose file was written since is as the file has it.
    pub(super) fn part_files_tick(&mut self, ctx: &egui::Context) {
        let any = |a: &Assembly| a.defs.iter().any(|d| d.file.is_some());
        if !any(&self.bodies.assembly) {
            return;
        }
        let every = std::time::Duration::from_secs(2);
        ctx.request_repaint_after(every);
        let due = self.part_files.1.is_none_or(|t| t.elapsed() >= every);
        // (not in the middle of something)
        let still = !self.work.busy()
            && self.sketch.is_none()
            && self.motion.is_none()
            && self.mate_motion.is_none()
            && !ctx.input(|i| i.pointer.any_down());
        if !due || !still {
            return;
        }
        self.part_files.1 = Some(std::time::Instant::now());
        let now = self.part_stamps();
        // (a file taken away and not back yet is waited for)
        let written = |(path, stamp): &super::PartStamp| {
            stamp.is_some()
                && self
                    .part_files
                    .0
                    .iter()
                    .any(|(p, s)| p == path && s != stamp)
        };
        let changed = now.iter().any(written);
        if changed {
            self.look_at_part_files(false);
        } else {
            self.part_files.0 = now;
        }
    }

    /// Takes over the files of parts that have changed: `opened`, those of a project just
    /// opened, which is no step to undo.
    pub(super) fn look_at_part_files(&mut self, opened: bool) {
        use crate::partfile::Note;
        self.part_files.0 = self.part_stamps();
        if self.part_files.0.is_empty() {
            return;
        }
        self.settle_components();
        let (before, params) = (self.bodies.clone(), self.param_state());
        let around = self.own_files();
        let notes = crate::partfile::refresh(
            &mut self.bodies,
            &mut self.settings.bindings,
            &mut self.next_id,
            &mut self.next_rev,
            &around,
        );
        self.part_files.0 = self.part_stamps();
        let taken: Vec<&str> = notes
            .iter()
            .filter_map(|n| match n {
                Note::Taken(name) => Some(name.as_str()),
                _ => None,
            })
            .collect();
        if !taken.is_empty() {
            if opened {
                self.dirty = true;
            } else {
                self.push_undo_with(before, params);
            }
            self.upload_pending = true;
            self.status = tf!("{} changed on disk: updated here", taken.join(", "));
        }
        for n in &notes {
            match n {
                Note::Missing(name, path) if opened => {
                    self.status = tf!(
                        "The file of {} is not there ({}): it stays as it was",
                        name,
                        path.display()
                    );
                }
                Note::Failed(name, e) => {
                    self.status = tf!(
                        "The file of {} cannot be read: {}",
                        name,
                        crate::i18n::tr_said(e)
                    );
                }
                Note::Within(e) => self.status = crate::i18n::tr_said(e),
                _ => {}
            }
        }
    }

    /// In the inspector: what component the body is of, and what can be done with it.
    pub(super) fn component_section(&mut self, ui: &mut egui::Ui, id: u64) {
        let Some(p) = self
            .bodies
            .iter()
            .find(|b| b.id == id)
            .and_then(|b| b.member)
        else {
            return;
        };
        let a = &self.bodies.assembly;
        let shown = p.unit.unwrap_or(p.comp);
        let Some((name, def)) = a.comp(shown).map(|c| (c.name.clone(), c.def)) else {
            return;
        };
        let (count, open) = (a.count(def), a.open == Some(shown));
        let own = a.comp(shown).map_or(def, |c| c.own());
        let like = a.def(own).and_then(|d| d.like.as_ref());
        let like = like.and_then(|l| Some((a.def(l.of)?.name.clone(), l.mirrored)));
        let image = a.is_image(shown);
        let several = count > 1 || a.followed(def);
        // (of what moves in a flexible one that is told)
        let around = self.component_around_id(id).unwrap_or(shown);
        let bends = a.comp(around).is_some_and(|c| c.loose);
        let may = (a.may_bend(around) && around != a.open.unwrap_or(0))
            .then(|| a.comp(around).and_then(|c| a.stiff(c.def)));
        let within = (around != shown).then(|| a.comp(around).map(|c| c.name.clone()));
        if !crate::ui::section(ui, tr("Component")) {
            return;
        }
        ui.horizontal_wrapped(|ui| {
            ui.label(egui::RichText::new(name).strong());
            if count > 1 {
                ui.weak(tf!("one of {}", count));
            }
        });
        ui.horizontal_wrapped(|ui| {
            let word = if open {
                "Finish editing"
            } else {
                "Edit in place"
            };
            let r = ui.add_enabled(!image, egui::Button::new(tr(word)));
            let r = r.on_disabled_hover_text(tr(variant::MIRRORED));
            if r.on_hover_text(tr(OPEN_HELP)).clicked() {
                let to = if open { None } else { Some(shown) };
                self.open_component(to);
            }
            let alone = several || like.is_some();
            let r = ui.add_enabled(alone, egui::Button::new(tr("Make independent")));
            if r.on_hover_text(tr(SEPARATE_HELP)).clicked() {
                self.separate_component(shown);
            }
            if several && !open {
                let r = ui.button(tr("Change here only"));
                if r.on_hover_text(tr(HERE_HELP)).clicked() {
                    self.part_component(shown, true);
                }
            }
        });
        match like {
            Some((name, true)) => {
                ui.weak(tf!("Mirror image of {}, which it follows", name));
            }
            Some((name, false)) => {
                ui.horizontal_wrapped(|ui| {
                    ui.weak(tf!("Changed here only; else it follows {}", name));
                    let r = ui.add_enabled(!open, egui::Button::new(tr("As its part again")));
                    if r.on_hover_text(tr(REJOIN_HELP)).clicked() {
                        self.part_component(shown, false);
                    }
                });
            }
            None => {}
        }
        if let Some(name) = within.flatten() {
            ui.weak(tf!("in {}", name));
        }
        let mut flexible = bends;
        let why = match may {
            Some(Some(why)) if !bends => crate::i18n::tr_said(why),
            _ => tr(FLEXIBLE_HELP).to_string(),
        };
        let can = may.is_some_and(|why| bends || why.is_none());
        let r = ui.add_enabled(can, egui::Checkbox::new(&mut flexible, tr("Flexible")));
        if r.on_hover_text(&*why)
            .on_disabled_hover_text(&*why)
            .changed()
        {
            self.bend_component(around, flexible);
        }
        if count > 1 {
            ui.weak(tf!("A change of its shape changes all {}.", count));
        }
        self.component_card(ui, id, def);
        let file = self.bodies.assembly.def(def).and_then(|d| d.file.clone());
        ui.horizontal_wrapped(|ui| match file {
            Some(link) => {
                let name = link.path.file_name().map(|n| n.to_string_lossy());
                ui.label(tf!("Follows {}", name.unwrap_or_default()))
                    .on_hover_text(link.path.display().to_string());
                let there = link.path.exists();
                if let Some(m) = &link.member {
                    let r = ui.add_enabled(there, egui::Button::new(tf!("Member: {} ▾", m)));
                    if r.on_hover_text(tr("make it another member of the family"))
                        .clicked()
                    {
                        match crate::partfile::members(&link.path) {
                            Ok(names) => self.ask_member(&link.path, names, Some(shown)),
                            Err(e) => self.status = tf!("Open failed: {}", e),
                        }
                    }
                }
                if ui
                    .add_enabled(there, egui::Button::new(tr("Open its file")))
                    .on_hover_text(tr("beside this one; saved there, it changes here"))
                    .clicked()
                {
                    self.leave(super::leave::Go::File(link.path.clone()));
                }
                if ui
                    .button(tr("Unlink"))
                    .on_hover_text(tr("keep it as it is now, whatever becomes of the file"))
                    .clicked()
                {
                    self.untie_part(def);
                }
            }
            None => {
                if ui
                    .button(tr("Save as a part file…"))
                    .on_hover_text(tr(
                        "a project of its own that this follows, and other assemblies can use",
                    ))
                    .clicked()
                {
                    self.save_part_file(shown);
                }
            }
        });
    }

    /// Over the view while a component is open: which, and the way out.
    pub(super) fn open_component_bar(&mut self, ui: &mut egui::Ui, rect: egui::Rect) {
        let a = &self.bodies.assembly;
        let Some(open) = a.open else {
            return;
        };
        let mut way: Vec<(u64, String)> = a
            .way_out(open)
            .into_iter()
            .filter_map(|id| Some((id, a.comp(id)?.name.clone())))
            .collect();
        way.reverse();
        let mut to = None;
        egui::Area::new(egui::Id::unique("open_component"))
            .fixed_pos(rect.center_top() + egui::vec2(0.0, 10.0))
            .pivot(egui::Align2::CENTER_TOP)
            .constrain_to(rect)
            .show(ui.ctx(), |ui| {
                egui::Frame::popup(ui.style()).show(ui, |ui| {
                    ui.horizontal(|ui| {
                        let (at, _) =
                            ui.allocate_exact_size(egui::vec2(16.0, 16.0), egui::Sense::hover());
                        let color = ui.visuals().text_color();
                        icons::paint(ui.painter(), at, Icon::Component, color);
                        ui.label(tr("Editing in place:"));
                        if ui.link(tr("Model")).clicked() {
                            to = Some(None);
                        }
                        for (id, name) in &way {
                            ui.weak("›");
                            if *id == open {
                                ui.strong(name);
                            } else if ui.link(name).clicked() {
                                to = Some(Some(*id));
                            }
                        }
                        ui.add_space(8.0);
                        if ui.button(tr("Finish")).clicked() {
                            to = Some(None);
                        }
                    });
                });
            });
        if let Some(to) = to {
            self.open_component(to);
        }
    }
}

pub(super) const OPEN_HELP: &str = "open it where it is: its bodies move by themselves, new bodies go into it, and every other one of it changes along";
pub(super) const FLEXIBLE_HELP: &str = "what is mated in it moves by itself, as those mates let it: drag it with Move. That is so here only: its part, and every other one of it, stays as it is";
pub(super) const HERE_HELP: &str = "what is done to it from now on is done to this one only: a hole drilled through it where it is built in. Its part still is the one it follows";
pub(super) const REJOIN_HELP: &str = "without what was changed here only";
pub(super) const SEPARATE_HELP: &str =
    "a part of its own from now on: what is changed in it changes no other";
