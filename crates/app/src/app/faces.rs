//! Modify ▸ Move face, Draft faces and Delete face: direct edits of the face picked with F2,
//! kept as steps of the body's history (`crate::model::FaceEdit`).

use super::NurbixApp;
use crate::i18n::{tf, tr};
use crate::model::{refresh_cache, FaceEdit, FaceRef, Geometry, Operand};
use eframe::egui;
use nurbix_nurbs::Vec3;
use std::sync::Arc;

#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum FaceToolKind {
    Move,
    Draft,
}

/// The window of Move face or Draft faces, for the face it was opened on.
pub struct FaceTool {
    kind: FaceToolKind,
    body: u64,
    face: usize,
    /// Move: along the face's own direction, or by a vector.
    distance: f64,
    by_vector: bool,
    shift: [f64; 3],
    /// Draft: degrees, the pull direction (0..6: +X −X +Y −Y +Z −Z of the body), the height
    /// of the neutral plane along it, and whether every face along the pull is drafted.
    angle: f64,
    pull: usize,
    neutral: f64,
    all: bool,
}

const PULLS: [(&str, [f64; 3]); 6] = [
    ("+X", [1.0, 0.0, 0.0]),
    ("-X", [-1.0, 0.0, 0.0]),
    ("+Y", [0.0, 1.0, 0.0]),
    ("-Y", [0.0, -1.0, 0.0]),
    ("+Z", [0.0, 0.0, 1.0]),
    ("-Z", [0.0, 0.0, -1.0]),
];

impl NurbixApp {
    /// Open Move face or Draft faces on the face picked.
    pub(super) fn open_face_tool(&mut self, kind: FaceToolKind) {
        let Some((body, face)) = self.selected_face else {
            return;
        };
        // the neutral plane starts at the body's bottom along +Z
        let bottom = self
            .cache
            .get(body)
            .and_then(|c| c.part.as_ref()?.bounds())
            .map_or(0.0, |(lo, _)| lo.z);
        self.face_tool = Some(FaceTool {
            kind,
            body,
            face,
            distance: 1.0,
            by_vector: false,
            shift: [0.0; 3],
            angle: 3.0,
            pull: 4,
            neutral: bottom,
            all: true,
        });
    }

    /// The edit the window describes, on the part as it is built now.
    fn face_edit_of(&self, d: &FaceTool) -> Option<FaceEdit> {
        let part = self.cache.get(d.body)?.part.clone()?;
        let face = FaceRef::of(&part, d.face)?;
        Some(match d.kind {
            FaceToolKind::Move if d.by_vector => FaceEdit::Move {
                faces: vec![face],
                shift: d.shift,
            },
            FaceToolKind::Move => FaceEdit::Offset {
                face,
                d: d.distance,
            },
            FaceToolKind::Draft => {
                let pull = PULLS[d.pull].1;
                let p = Vec3::new(pull[0], pull[1], pull[2]);
                // every planar face standing along the pull, or the one picked
                let faces: Vec<FaceRef> = if d.all {
                    (0..part.faces.len())
                        .filter(|&i| {
                            let f = &part.faces[i];
                            matches!(&f.surface, nurbix_brep::Surface::Plane(fr)
                                if fr.z.dot(p).abs() < 0.5 * fr.z.length())
                        })
                        .filter_map(|i| FaceRef::of(&part, i))
                        .collect()
                } else {
                    vec![face]
                };
                let at = p * d.neutral;
                FaceEdit::Draft {
                    faces,
                    neutral: [at.x, at.y, at.z],
                    pull,
                    angle: d.angle,
                }
            }
        })
    }

    /// Make `edit` the next step of body `id`'s history, if it can be made on the body as it
    /// is; says why not otherwise. The tool's window goes once it is made.
    pub(super) fn commit_face_edit(&mut self, id: u64, edit: FaceEdit) {
        self.commit_face_edit_saying(id, edit, None);
    }

    /// [`Self::commit_face_edit`], saying `said` once it is made.
    pub(super) fn commit_face_edit_saying(
        &mut self,
        id: u64,
        edit: FaceEdit,
        said: Option<String>,
    ) {
        refresh_cache(&self.bodies, &mut self.cache);
        let Some(part) = self.cache.get(id).and_then(|c| c.part.clone()) else {
            self.status = tr("This body has no B-Rep faces").into();
            return;
        };
        let Some(geom) = self
            .bodies
            .iter()
            .find(|b| b.id == id)
            .map(|b| b.geom.clone())
        else {
            return;
        };
        let label = tr(edit.label()).to_string();
        self.run_task(label.clone(), &[id], move || {
            let tried = edit.apply(&part).map(|_| ()).map_err(|e| e.to_string());
            Box::new(move |app| {
                if let Err(why) = tried {
                    app.status = tf!("{} failed: {}", label, crate::i18n::tr_said(&why));
                    return;
                }
                let before = app.bodies.clone();
                let rev = app.rev();
                let Some(b) = app.bodies.iter_mut().find(|b| b.id == id) else {
                    return;
                };
                b.geom = Geometry::FaceEdit {
                    base: Arc::new(Operand {
                        geom,
                        xf: nurbix_brep::Xform::IDENTITY,
                    }),
                    edit,
                };
                b.rev = rev;
                app.selected_face = None;
                app.selected_edge = None;
                app.face_tool = None;
                app.surface_tool = None;
                app.plastic = None;
                app.push_undo(before);
                app.upload_pending = true;
                app.status = said.unwrap_or_else(|| tf!("{} made", label));
            })
        });
    }

    /// Delete face: the feature of the face picked taken away.
    pub(super) fn delete_picked_face(&mut self) {
        let Some((id, face)) = self.selected_face else {
            return;
        };
        let at = self
            .cache
            .get(id)
            .and_then(|c| FaceRef::of(c.part.as_ref()?, face));
        if let Some(face) = at {
            self.commit_face_edit(id, FaceEdit::Delete { face });
        }
    }

    /// Full round: the face picked made the round that touches it and the faces beside it.
    pub(super) fn round_picked_face(&mut self) {
        let Some((id, face)) = self.selected_face else {
            return;
        };
        let Some(part) = self.cache.get(id).and_then(|c| c.part.clone()) else {
            self.status = tr("This body has no B-Rep faces").into();
            return;
        };
        match (
            nurbix_brep::full_round_of(&part, face, false),
            FaceRef::of(&part, face),
        ) {
            (Ok(how), Some(face)) => {
                let said = tf!("Full round made: radius {}", crate::units::length(how.size));
                let edit = FaceEdit::FullRound { face, other: false };
                self.commit_face_edit_saying(id, edit, Some(said));
            }
            (Err(e), _) => {
                let why = crate::i18n::tr_said(&e.to_string());
                self.status = tf!("{} failed: {}", tr("Full round"), why);
            }
            _ => {}
        }
    }

    pub(super) fn face_tool_ui(&mut self, ctx: &egui::Context) {
        let Some(mut d) = self.face_tool.take() else {
            return;
        };
        let (mut open, mut apply) = (true, false);
        let title = match d.kind {
            FaceToolKind::Move => "Move face",
            FaceToolKind::Draft => "Draft faces",
        };
        crate::ui::task_window(tr(title))
            .open(&mut open)
            .show(ctx, |ui| {
                match d.kind {
                    FaceToolKind::Move => {
                        ui.checkbox(&mut d.by_vector, tr("by a vector (a hole: across its axis)"));
                        if d.by_vector {
                            ui.horizontal_wrapped(|ui| {
                                for (axis, v) in ["X", "Y", "Z"].iter().zip(d.shift.iter_mut()) {
                                    ui.label(*axis);
                                    ui.add(crate::units::len(v).speed(0.05));
                                }
                            });
                        } else {
                            ui.horizontal_wrapped(|ui| {
                                ui.label(tr("Distance"));
                                ui.add(crate::units::len(&mut d.distance).speed(0.05));
                            });
                            ui.weak(tr(
                                "Along the face's outward direction; a hole's wall changes its radius.",
                            ));
                        }
                    }
                    FaceToolKind::Draft => {
                        egui::Grid::new("draft_tool").num_columns(2).show(ui, |ui| {
                            ui.label(tr("Draft (°)"));
                            ui.add(
                                egui::DragValue::new(&mut d.angle)
                                    .speed(0.1)
                                    .range(-60.0..=60.0),
                            );
                            ui.end_row();
                            ui.label(tr("Pull direction"));
                            egui::ComboBox::from_id_salt("draft_pull")
                                .selected_text(PULLS[d.pull].0)
                                .show_ui(ui, |ui| {
                                    for (k, (name, _)) in PULLS.iter().enumerate() {
                                        ui.selectable_value(&mut d.pull, k, *name);
                                    }
                                });
                            ui.end_row();
                            ui.label(tr("Neutral plane at"));
                            ui.add(crate::units::len(&mut d.neutral).speed(0.1))
                                .on_hover_text(tr(
                                    "where along the pull direction the faces keep their place",
                                ));
                            ui.end_row();
                        });
                        ui.checkbox(&mut d.all, tr("every face standing along the pull"));
                    }
                }
                if ui.button(tr("Apply")).clicked() {
                    apply = true;
                }
            });
        if apply {
            if let Some(edit) = self.face_edit_of(&d) {
                let id = d.body;
                self.when_built(move |app| app.commit_face_edit(id, edit));
            }
        }
        if open {
            self.face_tool = Some(d);
        }
    }

    /// A drilled, pocketed block with its walls drafted, the hole moved and the pocket taken
    /// away, each as a step of its history.
    pub(super) fn demo_face_edits(&mut self) {
        use nurbix_mesh::csg::BoolOp;
        let block = self.add(
            Geometry::Box {
                sx: 60.0,
                sy: 40.0,
                sz: 20.0,
            },
            [0.0; 3],
        );
        let hole = self.add(Geometry::Cylinder { r: 6.0, h: 40.0 }, [20.0, 20.0, -10.0]);
        self.apply_boolean(block, hole, BoolOp::Subtract);
        let id = self.bodies.last().map_or(block, |b| b.id);
        refresh_cache(&self.bodies, &mut self.cache);
        let find = |app: &Self, pick: &dyn Fn(&nurbix_brep::Face) -> bool| {
            let part = app.cache.get(id)?.part.clone()?;
            let i = part.faces.iter().position(pick)?;
            FaceRef::of(&part, i)
        };
        // the hole 12 further along x, then 2 larger in radius
        if let Some(face) = find(self, &|f| {
            matches!(f.surface, nurbix_brep::Surface::Cylinder { .. })
        }) {
            self.commit_face_edit(
                id,
                FaceEdit::Move {
                    faces: vec![face],
                    shift: [12.0, 0.0, 0.0],
                },
            );
        }
        if let Some(face) = find(self, &|f| {
            matches!(f.surface, nurbix_brep::Surface::Cylinder { .. })
        }) {
            self.commit_face_edit(id, FaceEdit::Offset { face, d: -2.0 });
        }
        // the walls drafted 8° about the bottom
        self.selected_face = Some((id, 0));
        self.open_face_tool(FaceToolKind::Draft);
        if let Some(mut d) = self.face_tool.take() {
            d.angle = 8.0;
            if let Some(edit) = self.face_edit_of(&d) {
                self.commit_face_edit(id, edit);
            }
            self.face_tool = Some(d);
        }
        self.selected = Some(id);
        // rolled back to before the draft, as the feature tree shows it
        if std::env::var("NURBIX_ROLL").is_ok() {
            if let Some(b) = self.bodies.iter_mut().find(|b| b.id == id) {
                crate::model::roll_to(b, 3);
            }
            self.face_tool = None;
        }
        self.camera.target = Vec3::new(30.0, 20.0, 8.0);
        self.camera.dist = 170.0;
        self.camera.set_view(-55.0, 35.0);
    }
}
