//! Edit ▸ Copy, Cut and Paste: bodies and components over the clipboard, within a project,
//! to another one open beside it or to another Nurbix (see [`crate::clip`]).

use super::*;
use crate::assembly::{self, Member};

/// What was copied last, for the pointer script: it leaves the person's clipboard alone.
static LAST: std::sync::Mutex<String> = std::sync::Mutex::new(String::new());

/// What was copied last here.
pub(super) fn last() -> String {
    LAST.lock().map(|t| t.clone()).unwrap_or_default()
}

impl NurbixApp {
    /// Tells this project from the others open here or elsewhere.
    fn clip_key(&self) -> String {
        format!("{}-{}", std::process::id(), self.number)
    }

    /// The bodies picked go on the clipboard; whether there were any.
    pub(super) fn copy_picked(&mut self, ctx: &egui::Context) -> bool {
        let (units, loose) = self.picked_units();
        let n = self.picked_bodies().len();
        if n == 0 {
            return false;
        }
        self.settle_components();
        let from = self.clip_key();
        let text = crate::clip::copy(&self.bodies, &self.settings, &loose, &units, &from);
        if let Ok(mut last) = LAST.lock() {
            last.clone_from(&text);
        }
        if self.shot.is_none() {
            ctx.copy_text(text);
        }
        self.status = tf!("{} bodies copied", n);
        true
    }

    pub(super) fn cut_picked(&mut self, ctx: &egui::Context) {
        if self.copy_picked(ctx) {
            self.delete_selected();
        }
    }

    /// The bodies in `text`, if it is what [`Self::copy_picked`] made.
    pub(super) fn paste_text(&mut self, text: &str) {
        match crate::clip::read(text) {
            None => {
                self.status = tr("There are no bodies on the clipboard").into();
            }
            Some(Err(e)) => self.status = tf!("Paste failed: {}", e),
            Some(Ok(clip)) => self.put_clip(clip),
        }
    }

    fn put_clip(&mut self, clip: crate::clip::Clip) {
        let here = clip.from == self.clip_key();
        self.change_components(|app| {
            let bodies = crate::clip::renumbered(clip.bodies, &mut app.next_id, &mut app.next_rev);
            // (what is pasted while a component is open is put in it)
            let member = app.bodies.assembly.open.map(Member::new);
            let mut loose = Vec::new();
            for mut b in bodies {
                if app.bodies.iter().any(|o| o.name == b.name) {
                    b.name = tf!("{} copy", b.name);
                }
                b.member = member;
                loose.push(b.id);
                app.bodies.push(b);
            }
            let mut comps = Vec::new();
            let mut defs = Vec::new();
            for p in clip.parts {
                let a = &app.bodies.assembly;
                let is = |d: &assembly::Def| here && d.name == p.read.def.name;
                let known = a.def(p.was).is_some_and(is);
                defs.push(match known {
                    true => p.was,
                    false => app.definition_of(p.read),
                });
            }
            for (part, at, stands) in clip.placed {
                let made = assembly::insert(
                    &mut app.bodies,
                    &mut app.settings.bindings,
                    &mut app.next_id,
                    defs[part],
                    at,
                );
                match made {
                    Ok(comp) => {
                        if let Some(stands) = stands {
                            assembly::bend_to(
                                &mut app.bodies,
                                &mut app.settings.bindings,
                                &mut app.next_id,
                                comp,
                                &stands,
                            );
                        }
                        comps.push(comp);
                    }
                    Err(e) => app.status = crate::i18n::tr_said(e),
                }
            }
            let mut made = loose.clone();
            made.extend(comps.iter().flat_map(|c| app.bodies_in(*c)));
            if made.is_empty() {
                return;
            }
            // where it stood in another project, beside it in its own
            if here {
                refresh_cache(&app.bodies, &mut app.cache);
                let its = app.bodies.iter().filter(|b| made.contains(&b.id));
                let its: Vec<Body> = its.cloned().collect();
                let wide = world_bounds(&its, &app.cache, false).map_or(1.0, |(l, h)| h.x - l.x);
                let step = wide * 1.2 + 0.5;
                for b in app.bodies.iter_mut().filter(|b| loose.contains(&b.id)) {
                    b.pos[0] += step;
                }
                let step = nurbix_brep::Xform::translation(Vec3::new(step, 0.0, 0.0));
                for c in &comps {
                    assembly::shift(&mut app.bodies, *c, &step);
                }
            }
            app.settle_components();
            app.pick_bodies(&made);
            app.status = tf!("{} bodies pasted", made.len());
        });
        self.part_files.0 = self.part_stamps();
    }

    /// What copies, cuts and pastes comes as an event of its own, not as keys.
    pub(super) fn clipboard_keys(&mut self, ctx: &egui::Context) {
        if self.drawing_open || self.family.pasting {
            return;
        }
        let events: Vec<egui::Event> = ctx.input(|i| {
            let ours = |e: &&egui::Event| {
                matches!(
                    e,
                    egui::Event::Copy | egui::Event::Cut | egui::Event::Paste(_)
                )
            };
            i.events.iter().filter(ours).cloned().collect()
        });
        for e in events {
            match e {
                // (while measuring it is the measurement that is copied)
                egui::Event::Copy if self.measure_mode && self.measure.len() >= 2 => {}
                egui::Event::Copy => {
                    self.copy_picked(ctx);
                }
                egui::Event::Cut => self.cut_picked(ctx),
                egui::Event::Paste(text) => self.paste_text(&text),
                _ => {}
            }
        }
    }
}
