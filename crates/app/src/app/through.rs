//! Assembly ▸ Cut through parts: the picked body cut out of all it goes through, where they
//! stand (see `crate::through`).

use super::NurbixApp;
use crate::i18n::{tf, tr};
use crate::model::{crossed_by, refresh_cache, whole_geometry, ClashReport, Geometry};
use eframe::egui;
use std::sync::mpsc::{channel, Receiver, TryRecvError};

pub(super) struct CutDialog {
    tool: u64,
    here: bool,
    keep: bool,
    /// What it goes through, and whether that is cut.
    of: Vec<(u64, bool)>,
    /// How the model was when that was looked for.
    seen: Option<u64>,
    busy: Option<Receiver<ClashReport>>,
    unjudged: usize,
}

impl NurbixApp {
    pub(super) fn open_through(&mut self) {
        let Some(tool) = self.selected else {
            self.status = tr("Select the body to cut with first").into();
            return;
        };
        self.through = Some(CutDialog {
            tool,
            here: true,
            keep: false,
            of: Vec::new(),
            seen: None,
            busy: None,
            unjudged: 0,
        });
    }

    /// What `id` is called where it is in components: "Frame:1 · Plate:2 · Plate".
    fn called(&self, id: u64) -> String {
        let Some(b) = self.bodies.iter().find(|b| b.id == id) else {
            return String::new();
        };
        let a = &self.bodies.assembly;
        let way = b.member.map(|p| a.way_out(p.comp)).unwrap_or_default();
        let way = way.iter().rev().filter_map(|c| a.comp(*c));
        let mut names: Vec<&str> = way.map(|c| c.name.as_str()).collect();
        // (a part of one body is called as that is)
        let alone = b.member.is_some_and(|p| {
            let same = |x: &&crate::model::Body| x.member.is_some_and(|q| q.comp == p.comp);
            self.bodies.iter().filter(same).count() == 1
        });
        if !alone {
            names.push(&b.name);
        }
        names.join(" · ")
    }

    /// Looks for what the tool goes through, where the model changed since.
    fn find_crossed(&mut self, d: &mut CutDialog, ctx: &egui::Context) {
        if let Some(rx) = &d.busy {
            match rx.try_recv() {
                Err(TryRecvError::Empty) => return,
                Ok(r) => {
                    let of = r
                        .clashes
                        .iter()
                        .map(|c| if c.a == d.tool { c.b } else { c.a });
                    let mut of: Vec<u64> = of.collect();
                    of.sort_by_key(|id| self.bodies.iter().position(|b| b.id == *id));
                    let a = &self.bodies.assembly;
                    let bodies = of
                        .iter()
                        .filter_map(|id| self.bodies.iter().find(|b| b.id == *id));
                    // (what is open alone is worked on)
                    let within = |b: &&crate::model::Body| {
                        a.open.is_none_or(|o| {
                            b.member.is_some_and(|p| a.way_out(p.comp).contains(&o))
                        })
                    };
                    let list = bodies.filter(within).map(|b| {
                        let was = d.of.iter().find(|x| x.0 == b.id).map(|x| x.1);
                        // (bolts are not drilled unless asked)
                        let bolt = matches!(whole_geometry(b), Geometry::Fastener(_));
                        (b.id, was.unwrap_or(!bolt))
                    });
                    d.of = list.collect();
                    d.unjudged = r.unjudged;
                }
                Err(TryRecvError::Disconnected) => d.of.clear(),
            }
            d.busy = None;
        }
        let now = self.bodies_fingerprint();
        if d.seen == Some(now) {
            return;
        }
        refresh_cache(&self.bodies, &mut self.cache);
        d.seen = Some(now);
        let (bodies, cache) = self.model_copy();
        let (tx, rx) = channel();
        let (tool, ctx) = (d.tool, ctx.clone());
        let work = move || {
            let _ = tx.send(crossed_by(&bodies, &cache, tool));
            ctx.request_repaint();
        };
        if self.work.inline {
            work();
        } else {
            std::thread::spawn(work);
        }
        d.busy = Some(rx);
    }

    pub(super) fn through_ui(&mut self, ctx: &egui::Context) {
        let Some(mut d) = self.through.take() else {
            return;
        };
        let Some(tool) = self.bodies.iter().find(|b| b.id == d.tool) else {
            return;
        };
        let built_in = tool.member.is_some();
        let name = self.called(d.tool);
        self.find_crossed(&mut d, ctx);
        let other = self.selected.filter(|id| *id != d.tool);
        let other = other.map(|id| (id, self.called(id)));
        let rows: Vec<(u64, String)> = d.of.iter().map(|x| (x.0, self.called(x.0))).collect();
        let a = &self.bodies.assembly;
        let shared = d.of.iter().filter(|x| x.1).any(|x| {
            let b = self.bodies.iter().find(|b| b.id == x.0);
            let def = b.and_then(|b| b.member).map(|p| p.def);
            def.is_some_and(|def| a.count(def) > 1 || a.followed(def))
        });
        let (mut open, mut apply, mut take) = (true, false, None);
        crate::ui::task_window(tr("Cut through parts"))
            .open(&mut open)
            .show(ctx, |ui| {
                ui.horizontal_wrapped(|ui| {
                    ui.label(tr("Cut with"));
                    ui.label(egui::RichText::new(name).strong());
                });
                if let Some((id, name)) = other {
                    if ui.button(tf!("Take {} instead", name)).clicked() {
                        take = Some(id);
                    }
                }
                ui.separator();
                if d.busy.is_some() {
                    ui.horizontal(|ui| {
                        ui.spinner();
                        ui.label(tr("Looking for what it goes through…"));
                    });
                } else if d.of.is_empty() {
                    ui.label(tr("It goes through no other solid."));
                } else {
                    ui.label(tr("It goes through"));
                }
                egui::ScrollArea::vertical().max_height(220.0).show(ui, |ui| {
                    for ((id, on), (_, name)) in d.of.iter_mut().zip(&rows) {
                        ui.push_id(*id, |ui| ui.checkbox(on, name));
                    }
                });
                if d.unjudged > 0 && d.busy.is_none() {
                    ui.weak(tf!(
                        "{} pairs not judged (an open body, or too costly)",
                        d.unjudged
                    ));
                }
                if shared {
                    ui.separator();
                    ui.radio_value(&mut d.here, true, tr("Here only")).on_hover_text(tr(
                        "as holes drilled where the parts are put together: the parts themselves, and every other one of them, stay as they are",
                    ));
                    ui.radio_value(&mut d.here, false, tr("In the parts, so in all of them"));
                }
                let mut keep = d.keep || built_in;
                ui.add_enabled(!built_in, egui::Checkbox::new(&mut keep, tr("Keep the body cut with")));
                d.keep = keep;
                let ready = d.busy.is_none() && d.of.iter().any(|x| x.1);
                apply = ui.add_enabled(ready, egui::Button::new(tr("Cut"))).clicked();
            });
        if let Some(id) = take {
            (d.tool, d.seen, d.keep) = (id, None, false);
            d.of.clear();
        }
        if apply {
            let of: Vec<u64> = d.of.iter().filter(|x| x.1).map(|x| x.0).collect();
            let (tool, here, keep) = (d.tool, d.here, d.keep);
            self.when_built(move |app| app.cut_through(tool, &of, here, keep));
        } else if open {
            self.through = Some(d);
        }
    }

    /// Cuts body `tool` out of `of` (see [`crate::through::cut`]).
    pub(super) fn cut_through(&mut self, tool: u64, of: &[u64], here: bool, keep: bool) {
        self.settle_components();
        let (before, params) = (self.bodies.clone(), self.param_state());
        let (b, ids) = (&mut self.settings.bindings, &mut self.next_id);
        let done = crate::through::cut(&mut self.bodies, b, ids, (tool, of), here);
        self.status = match done {
            Ok(()) => {
                let loose = |b: &&mut crate::model::Body| b.id == tool && b.member.is_none();
                if let Some(b) = self.bodies.iter_mut().find(loose).filter(|_| !keep) {
                    (b.visible, b.used) = (false, true);
                }
                self.push_undo_with(before, params);
                (self.selected_face, self.selected_edge) = (None, None);
                self.pick_bodies(of);
                self.upload_pending = true;
                tf!("Cut out of {} bodies", of.len())
            }
            Err(e) => {
                self.bodies = before;
                crate::i18n::tr_said(e)
            }
        };
    }
}
