//! Components in the window (see `crate::assembly`): making one of the picked bodies, putting
//! in another, editing one in place, and what the other commands do to a body of one.

use super::NurbixApp;
use crate::assembly::{self, Assembly};
use crate::i18n::{tf, tr};
use crate::model::{refresh_cache, world_bounds, Body};
use crate::ui::icons::{self, Icon};
use eframe::egui;
use nurbix_brep::Xform;
use nurbix_nurbs::Vec3;

impl NurbixApp {
    /// Bodies and components brought into one after what was done to either.
    pub(super) fn settle_components(&mut self) {
        if self.at_rest.holds(&self.bodies, &self.settings.bindings) {
            return;
        }
        let changed = assembly::settle(
            &mut self.bodies,
            &mut self.settings.bindings,
            &mut self.next_id,
        );
        self.at_rest = assembly::Rest::of(&self.bodies, &self.settings.bindings);
        self.upload_pending |= changed;
    }

    /// The components that move as one the picked bodies are of, and the picked bodies that are
    /// of none.
    pub(super) fn picked_units(&self) -> (Vec<u64>, Vec<u64>) {
        let picked = self.picked_bodies();
        let (mut units, mut single) = (Vec::new(), Vec::new());
        for id in picked {
            match self.bodies.iter().find(|b| b.id == id).map(Body::unit) {
                Some(Some(u)) if !units.contains(&u) => units.push(u),
                Some(None) => single.push(id),
                _ => {}
            }
        }
        (units, single)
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
    fn change_components(&mut self, f: impl FnOnce(&mut Self)) {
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
            Err(e) => self.status = tr(e).into(),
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
            Ok(id) => Some(id),
            Err(e) => {
                self.status = tr(e).into();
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
            .filter(|b| b.unit().is_some_and(|u| units.contains(&u)))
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
        let Some(def) = self.bodies.assembly.comp(comp).map(|c| c.def) else {
            return;
        };
        let name = name.to_string();
        self.change_components(|app| {
            let a: &mut Assembly = std::sync::Arc::make_mut(&mut app.bodies.assembly);
            let Some(d) = a.defs.iter_mut().find(|d| d.id == def) else {
                return;
            };
            let old = std::mem::replace(&mut d.name, name.clone());
            let new = |now: &str| match now.strip_prefix(&old) {
                Some(n) if n.starts_with(':') => format!("{name}{n}"),
                _ => now.to_string(),
            };
            for c in a.comps.iter_mut().filter(|c| c.def == def) {
                c.name = new(&c.name);
            }
            for p in a.defs.iter_mut().flat_map(|d| &mut d.parts) {
                if p.def == def {
                    p.name = new(&p.name);
                }
            }
        });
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
            if ui.button(tr(word)).on_hover_text(tr(OPEN_HELP)).clicked() {
                let to = if open { None } else { Some(shown) };
                self.open_component(to);
            }
            let r = ui.add_enabled(count > 1, egui::Button::new(tr("Make independent")));
            if r.on_hover_text(tr(SEPARATE_HELP)).clicked() {
                self.separate_component(shown);
            }
        });
        if count > 1 {
            ui.weak(tf!("A change of its shape changes all {}.", count));
        }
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
pub(super) const SEPARATE_HELP: &str =
    "a part of its own from now on: what is changed in it changes no other";
