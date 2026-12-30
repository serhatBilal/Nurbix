//! The Mate tool: a face, axis or sphere of a body that stays, one of the body that moves, and
//! how the two hold together. The kinds offered are those the two picks allow.

use super::NurbixApp;
use crate::i18n::{tf, tr};
use crate::mating::{give, hold_of, kinds, make, Hold};
use crate::model::MateKind;
use crate::ui::icons::{self, Icon};
use eframe::egui;

/// The tool while it is open.
#[derive(Clone, Copy, Default)]
pub(super) struct MateTool {
    /// The face of the body that stays.
    pub anchor: Option<(u64, usize)>,
    /// Whether faces were being picked before the tool opened.
    faces_before: bool,
}

impl NurbixApp {
    /// Opens the Mate tool; a face already picked is its anchor.
    pub(super) fn open_mate(&mut self) {
        self.mate_tool = Some(MateTool {
            anchor: self.selected_face.take(),
            faces_before: self.face_mode,
        });
        self.face_mode = true;
        self.edge_mode = false;
        self.measure_mode = false;
        self.upload_pending = true;
    }

    /// What face `f` of body `id` offers.
    fn hold_of(&self, (id, f): (u64, usize)) -> Option<Hold> {
        let b = self.bodies.iter().find(|b| b.id == id)?;
        hold_of(b, self.cache.get(id)?, f)
    }

    /// Mates the body of face `own` to that of face `anchor`.
    fn mate_faces(&mut self, kind: MateKind, anchor: (u64, usize), own: (u64, usize)) {
        let (Some(to), Some(from)) = (self.hold_of(anchor), self.hold_of(own)) else {
            return;
        };
        let at = |id: u64| self.bodies.iter().position(|b| b.id == id);
        let (Some(i), Some(k)) = (at(own.0), at(anchor.0)) else {
            return;
        };
        let Some(m) = make(kind, (&self.bodies[i], from), (&self.bodies[k], to)) else {
            return;
        };
        let before = self.bodies.clone();
        give(&mut self.bodies, i, m.mate, m.placed);
        self.push_undo(before);
        self.upload_pending = true;
        self.status = tr(m.said).into();
    }

    /// Takes the selected body's mates away.
    pub(super) fn release_mates(&mut self) {
        let before = self.bodies.clone();
        if let Some(b) = self.bodies.iter_mut().find(|b| Some(b.id) == self.selected) {
            b.mates.clear();
        }
        self.push_undo(before);
        self.upload_pending = true;
        self.status = tr("Mate released").into();
    }

    /// The tool's panel: the two picks, then the mates they allow.
    pub(super) fn mate_ui(&mut self, ctx: &egui::Context) {
        let Some(mut t) = self.mate_tool else { return };
        // the first face picked stays; one of the same body picked again replaces it
        if let Some(f) = self.selected_face {
            if t.anchor.is_none_or(|a| a.0 == f.0) {
                t.anchor = Some(f);
                self.selected_face = None;
                self.upload_pending = true;
            }
        }
        let own = self.selected_face;
        let hold = |f: Option<(u64, usize)>| f.and_then(|f| self.hold_of(f));
        let (to, from) = (hold(t.anchor), hold(own));
        let name = |f: Option<(u64, usize)>, h: Option<Hold>| {
            let b = self.bodies.iter().find(|b| Some(b.id) == f.map(|f| f.0))?;
            Some(match h {
                Some(h) => format!("{} · {}", b.name, tr(h.name())),
                None => tf!("{} · this face cannot be mated", b.name),
            })
        };
        let picks = [
            (
                "Stays",
                "click a face of the body that stays",
                name(t.anchor, to),
            ),
            (
                "Moves",
                "click a face of the body to place",
                name(own, from),
            ),
        ];
        let next = picks.iter().position(|p| p.2.is_none());
        let (mut open, mut over, mut swap) = (true, false, false);
        let mut make = None;
        crate::ui::task_window(tr("Mate"))
            .open(&mut open)
            .show(ctx, |ui| {
                let pal = crate::ui::palette(ui.ctx());
                for (k, (what, ask, picked)) in picks.iter().enumerate() {
                    let on = next == Some(k);
                    egui::Frame::new()
                        .fill(if on { pal.accent_soft } else { pal.surface })
                        .corner_radius(6.0)
                        .inner_margin(8.0)
                        .show(ui, |ui| {
                            ui.set_width(ui.available_width());
                            ui.small(tr(what));
                            match picked {
                                Some(p) => ui.label(p),
                                None => ui.label(
                                    egui::RichText::new(tr(ask)).color(if on {
                                        pal.text
                                    } else {
                                        pal.text_faint
                                    }),
                                ),
                            };
                        });
                }
                ui.horizontal(|ui| {
                    let any = t.anchor.is_some();
                    over = ui
                        .add_enabled(any, egui::Button::new(tr("Start over")))
                        .clicked();
                    swap = ui
                        .add_enabled(any && own.is_some(), egui::Button::new(tr("Swap")))
                        .on_hover_text(tr("the body that stays and the one that moves change places"))
                        .clicked();
                });
                ui.add_space(4.0);
                let offered = to.zip(from).map(|(a, b)| kinds(a, b));
                match offered {
                    None => {
                        ui.weak(tr("The mates the two faces allow are offered here."));
                    }
                    Some([]) => {
                        ui.colored_label(
                            pal.warn,
                            tr("No mate joins these two: pick two planes, two cylinders, two spheres, or a plane and a cylinder."),
                        );
                    }
                    Some(list) => {
                        for (kind, label, what) in list {
                            let r = icons::row(ui, icon_of(*kind), tr(label), false);
                            if r.on_hover_text(tr(what)).clicked() {
                                make = Some(*kind);
                            }
                        }
                    }
                }
            });
        if let (Some(kind), Some(a), Some(b)) = (make, t.anchor, own) {
            self.mate_faces(kind, a, b);
            self.selected = Some(b.0);
            t.anchor = None;
            self.selected_face = None;
        }
        if over {
            t.anchor = None;
            self.selected_face = None;
            self.upload_pending = true;
        }
        if swap {
            std::mem::swap(&mut t.anchor, &mut self.selected_face);
            self.upload_pending = true;
        }
        self.mate_tool = open.then_some(t);
        if !open {
            self.face_mode = t.faces_before;
            self.selected_face = None;
            self.upload_pending = true;
        }
    }
}

fn icon_of(k: MateKind) -> Icon {
    match k {
        MateKind::Face => Icon::Knit,
        MateKind::Flush => Icon::SkCollinear,
        MateKind::Parallel => Icon::SkParallel,
        MateKind::Perpendicular => Icon::SkPerpendicular,
        MateKind::Angle => Icon::Draft,
        MateKind::Revolute => Icon::Redo,
        MateKind::Slider => Icon::SkExtend,
        MateKind::Axis => Icon::SkConcentric,
        MateKind::Ball => Icon::Sphere,
        _ => Icon::SkTangent,
    }
}
