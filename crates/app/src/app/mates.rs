//! The Mate tool: a face, axis or sphere of a body that stays, one of the body that moves, and
//! how the two hold together. The kinds offered are those the two picks allow.

use super::NurbixApp;
use crate::i18n::{tf, tr};
use crate::model::{
    ball_mated, face_axis, face_centre, face_plane, face_radius, hinge_mated, slider_mated, Mate,
    MateKind,
};
use crate::sketch::SketchPlane;
use crate::ui::icons::{self, Icon};
use eframe::egui;
use nurbix_nurbs::Vec3;

/// The tool while it is open.
#[derive(Clone, Copy, Default)]
pub(super) struct MateTool {
    /// The face of the body that stays.
    anchor: Option<(u64, usize)>,
    /// Whether faces were being picked before the tool opened.
    faces_before: bool,
}

/// What a face offers a mate.
#[derive(Clone, Copy, Debug)]
enum Hold {
    /// A point of the plane and its outward normal.
    Plane(Vec3, Vec3),
    /// A point of the axis, its direction and the radius.
    Axis(Vec3, Vec3, f64),
    /// A sphere's centre.
    Centre(Vec3),
}

impl Hold {
    fn name(&self) -> &'static str {
        match self {
            Hold::Plane(..) => "plane",
            Hold::Axis(..) => "axis",
            Hold::Centre(_) => "sphere",
        }
    }
}

/// The mates two picks allow: (what is made, name, what it does), the anchor's first.
fn kinds(anchor: Hold, own: Hold) -> &'static [(MateKind, &'static str, &'static str)] {
    match (anchor, own) {
        (Hold::Plane(..), Hold::Plane(..)) => &[
            (
                MateKind::Face,
                "Face to face",
                "moves the selected face's body so its face touches the anchor face",
            ),
            (
                MateKind::Flush,
                "Flush",
                "the selected face goes into the anchor face's plane, both facing the same way (an offset in Properties)",
            ),
            (
                MateKind::Parallel,
                "Parallel",
                "the selected face is kept parallel to the anchor face; the body stays free to move",
            ),
            (
                MateKind::Perpendicular,
                "Perpendicular",
                "the selected face is kept square to the anchor face; the body stays free to move",
            ),
            (
                MateKind::Angle,
                "Angle",
                "keeps the angle between the two faces' normals (edit it in Properties); position stays",
            ),
        ],
        (Hold::Axis(..), Hold::Axis(..)) => &[
            (
                MateKind::Revolute,
                "Hinge",
                "puts the selected cylinder's axis on the anchor axis and holds its place along it: the body only turns about the axis (Turn in Properties, all the way round; couple it to gears, a belt, a rack or a screw)",
            ),
            (
                MateKind::Slider,
                "Slider",
                "puts the selected cylinder's axis on the anchor axis and holds its turn: the body only slides along the axis (Slide in Properties)",
            ),
            (
                MateKind::Axis,
                "Coaxial",
                "moves the selected face's body so its axis lies on the anchor axis",
            ),
        ],
        (Hold::Centre(_), Hold::Centre(_)) => &[(
            MateKind::Ball,
            "Ball joint",
            "the selected sphere's centre held on the anchor's: the body turns freely about it",
        )],
        (Hold::Plane(..), Hold::Axis(..)) => &[(
            MateKind::Tangent,
            "Tangent",
            "the selected cylinder lies on the anchor face, or the selected face on the anchor cylinder",
        )],
        (Hold::Axis(..), Hold::Plane(..)) => &[(
            MateKind::TangentPlane,
            "Tangent",
            "the selected cylinder lies on the anchor face, or the selected face on the anchor cylinder",
        )],
        _ => &[],
    }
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
        let c = self.cache.get(id)?;
        if let Some(SketchPlane::Custom { origin, normal, .. }) = face_plane(b, c, f) {
            let v = |a: [f64; 3]| Vec3::new(a[0], a[1], a[2]);
            return Some(Hold::Plane(v(origin), v(normal)));
        }
        if let Some((p, d)) = face_axis(b, c, f) {
            return Some(Hold::Axis(p, d, face_radius(b, c, f).unwrap_or(0.0)));
        }
        face_centre(b, c, f).map(Hold::Centre)
    }

    /// Mates the body of face `own` to that of face `anchor`.
    fn mate_faces(&mut self, kind: MateKind, anchor: (u64, usize), own: (u64, usize)) {
        let (Some(to), Some(from)) = (self.hold_of(anchor), self.hold_of(own)) else {
            return;
        };
        let before = self.bodies.clone();
        let Some(other) = self.bodies.iter().find(|b| b.id == anchor.0).cloned() else {
            return;
        };
        let Some(i) = self.bodies.iter().position(|b| b.id == own.0) else {
            return;
        };
        let body = &self.bodies[i];
        let first = |b: &crate::model::Body| b.mates.first().cloned();
        let made: Option<(Mate, Option<crate::model::Body>, &str)> = match (kind, from, to) {
            (MateKind::Face, Hold::Plane(o, n), Hold::Plane(to_o, to_n)) => {
                let mut mate = body.mate_to(kind, (o, n), &other, (to_o, to_n));
                let placed = body.mated_to(o, n, to_o, to_n);
                // alone, the face goes onto the anchor's and keeps its turn there
                if !body.has_mates() {
                    mate.twist = Some(mate.twist_of(&placed, &other));
                }
                Some((mate, Some(placed), "Faces mated"))
            }
            (MateKind::Angle, Hold::Plane(o, n), Hold::Plane(to_o, to_n)) => {
                let mut mate = body.mate_to(kind, (o, n), &other, (to_o, to_n));
                let cos = n.dot(to_n) / (n.length() * to_n.length()).max(1e-300);
                mate.gap = cos.clamp(-1.0, 1.0).acos().to_degrees().round();
                Some((mate, None, "Angle mate set (edit the angle in Properties)"))
            }
            (_, Hold::Plane(o, n), Hold::Plane(to_o, to_n)) => {
                let mate = body.mate_to(kind, (o, n), &other, (to_o, to_n));
                Some((mate, None, "Mate added"))
            }
            (MateKind::Axis, Hold::Axis(p, d, _), Hold::Axis(to_p, to_d, _)) => {
                let mate = body.mate_to(kind, (p, d), &other, (to_p, to_d));
                let placed = body.aligned_axis(p, d, to_p, to_d, Vec3::ZERO);
                Some((mate, Some(placed), "Axes aligned"))
            }
            (MateKind::Slider, Hold::Axis(p, d, _), Hold::Axis(to_p, to_d, _)) => {
                let slid = slider_mated(body, (p, d), &other, (to_p, to_d));
                first(&slid).map(|m| (m, Some(slid), "Slider set: edit Slide in Properties"))
            }
            (MateKind::Revolute, Hold::Axis(p, d, _), Hold::Axis(to_p, to_d, _)) => {
                let hinged = hinge_mated(body, (p, d), &other, (to_p, to_d));
                first(&hinged).map(|m| (m, Some(hinged), "Hinge set: edit Turn in Properties"))
            }
            (MateKind::Ball, Hold::Centre(c), Hold::Centre(to)) => {
                let held = ball_mated(body, c, &other, to);
                first(&held).map(|m| (m, Some(held), "Ball joint set"))
            }
            (MateKind::Tangent, Hold::Axis(p, d, r), Hold::Plane(to_o, to_n)) => {
                let mut mate = body.mate_to(kind, (p, d), &other, (to_o, to_n));
                mate.gap = r;
                Some((mate, None, "Mate added"))
            }
            (MateKind::TangentPlane, Hold::Plane(o, n), Hold::Axis(to_p, to_d, r)) => {
                let mut mate = body.mate_to(kind, (o, n), &other, (to_p, to_d));
                mate.gap = r;
                Some((mate, None, "Mate added"))
            }
            _ => None,
        };
        let Some((mate, placed, said)) = made else {
            return;
        };
        self.give_mate(i, mate, placed);
        self.push_undo(before);
        self.upload_pending = true;
        self.status = tr(said).into();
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
