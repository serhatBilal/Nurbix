//! Modify ▸ Feature pattern…: copies of one cut, boss or hole of the selected body in a row or a
//! grid, around an axis, or mirrored across a plane, kept as one step of its history that
//! follows its seed (see `pattern`).

use super::NurbixApp;
use crate::i18n::{tf, tr};
use crate::model::{refresh_cache, Geometry, Operand};
use crate::pattern::PatternKind;
use eframe::egui;
use nurbix_brep::Xform;
use nurbix_nurbs::Vec3;
use std::sync::Arc;

/// The Feature pattern window.
pub(super) struct FeaturePatternDialog {
    body: u64,
    /// The steps that can seed: (place, history entry).
    seeds: Vec<(u32, String)>,
    seed: usize,
    /// 0 linear, 1 circular, 2 mirror.
    kind: usize,
    /// Linear: the direction (an index into `NurbixApp::axes`), reversed or not, spacing,
    /// count; the same for the second direction, used when `grid`.
    dir: [usize; 2],
    reverse: [bool; 2],
    step: [f64; 2],
    count: [f64; 2],
    grid: bool,
    /// Circular: the axis (an index into the axes, or past them the picked cylinder), the
    /// point the X/Y/Z axes go through, the count and the angle.
    axis: usize,
    through: [f64; 3],
    turns: f64,
    angle: f64,
    /// Mirror: the plane (an index into `NurbixApp::base_planes`), and for XY/XZ/YZ how far
    /// along its normal.
    plane: usize,
    offset: f64,
    /// The plane the offset was set for, and the body's centre (world) it starts from.
    offset_for: usize,
    centre: Vec3,
    /// Along an edge: the copies turned with the edge's tangent.
    align: bool,
}

impl NurbixApp {
    /// Opens Modify ▸ Feature pattern… on the selected body, its latest feature the seed.
    pub(super) fn open_feature_pattern(&mut self) {
        let Some(id) = self.selected else {
            return;
        };
        refresh_cache(&self.bodies, &mut self.cache);
        let Some(b) = self.bodies.iter().find(|b| b.id == id) else {
            return;
        };
        let steps = crate::model::history(&b.geom);
        let seeds: Vec<(u32, String)> = crate::pattern::seeds(&b.geom)
            .into_iter()
            .map(|k| (k, steps.get(k as usize).cloned().unwrap_or_default()))
            .collect();
        if seeds.is_empty() {
            self.status = tr("Feature pattern: the body has no cut, boss or hole to repeat").into();
            return;
        }
        let centre = self.cache.get(id).map_or(Vec3::ZERO, |c| {
            b.world_xform().point((c.bounds.0 + c.bounds.1) * 0.5)
        });
        let size = self
            .cache
            .get(id)
            .map_or(10.0, |c| (c.bounds.1 - c.bounds.0).length() * b.xf.s);
        self.feature_pattern = Some(FeaturePatternDialog {
            body: id,
            seed: seeds.len() - 1,
            seeds,
            kind: 0,
            dir: [0, 1],
            reverse: [false; 2],
            step: [(size / 8.0).round().max(1.0); 2],
            count: [3.0, 2.0],
            grid: false,
            axis: 2,
            through: [centre.x, centre.y, centre.z],
            turns: 6.0,
            angle: 360.0,
            plane: 2,
            offset: centre.x,
            offset_for: 2,
            centre,
            align: true,
        });
    }

    pub(super) fn feature_pattern_ui(&mut self, ctx: &egui::Context) {
        let Some(mut d) = self.feature_pattern.take() else {
            return;
        };
        if !self.bodies.iter().any(|b| b.id == d.body) {
            return;
        }
        let axes = self.axes();
        let planes = self.base_planes();
        let cylinder = self.picked_face_axis();
        // a plane chosen anew starts through the body's centre
        if d.offset_for != d.plane {
            if let Some((_, o, n, _)) = planes.get(d.plane) {
                d.offset = (d.centre - *o).dot(*n);
            }
            d.offset_for = d.plane;
        }
        let mut open = true;
        let mut apply = false;
        let mut cancel = false;
        crate::ui::task_window(ctx, tr("Feature pattern"))
            .open(&mut open)
            .resizable(false)
            .show(ctx, |ui| {
                egui::Grid::new("fpat").num_columns(2).show(ui, |ui| {
                    ui.label(tr("Feature"));
                    egui::ComboBox::from_id_salt("fpat_seed")
                        .selected_text(d.seeds[d.seed].1.clone())
                        .show_ui(ui, |ui| {
                            for (i, (k, name)) in d.seeds.iter().enumerate() {
                                ui.selectable_value(&mut d.seed, i, format!("{k}. {name}"));
                            }
                        });
                    ui.end_row();
                    ui.label(tr("Type"));
                    ui.horizontal(|ui| {
                        for (i, t) in ["Linear", "Circular", "Mirror", "Along an edge"].iter().enumerate() {
                            ui.selectable_value(&mut d.kind, i, tr(t));
                        }
                    });
                    ui.end_row();
                    let pick = |ui: &mut egui::Ui, id: &str, at: &mut usize, names: &[String]| {
                        egui::ComboBox::from_id_salt(id)
                            .selected_text(names.get(*at).cloned().unwrap_or_default())
                            .show_ui(ui, |ui| {
                                for (i, n) in names.iter().enumerate() {
                                    ui.selectable_value(at, i, n);
                                }
                            });
                    };
                    let axis_names: Vec<String> = axes.iter().map(|a| a.0.clone()).collect();
                    match d.kind {
                        0 => {
                            for r in 0..2 {
                                if r == 1 {
                                    ui.label("");
                                    ui.checkbox(&mut d.grid, tr("Second direction (a grid)"));
                                    ui.end_row();
                                    if !d.grid {
                                        break;
                                    }
                                }
                                ui.label(if r == 0 { tr("Direction") } else { tr("Direction 2") });
                                ui.horizontal(|ui| {
                                    pick(ui, &format!("fpat_dir{r}"), &mut d.dir[r], &axis_names);
                                    ui.checkbox(&mut d.reverse[r], tr("reverse"));
                                });
                                ui.end_row();
                                ui.label(tr("Spacing, count"));
                                ui.horizontal(|ui| {
                                    ui.add(egui::DragValue::new(&mut d.step[r]).speed(0.1));
                                    ui.add(
                                        egui::DragValue::new(&mut d.count[r])
                                            .speed(0.05)
                                            .range(1.0..=1000.0)
                                            .max_decimals(0),
                                    );
                                });
                                ui.end_row();
                            }
                        }
                        1 => {
                            let mut names = axis_names.clone();
                            names.push(match cylinder {
                                Some(_) => "the picked cylinder or cone (F2)".into(),
                                None => "the picked cylinder or cone (none: F2)".into(),
                            });
                            ui.label(tr("Axis"));
                            pick(ui, "fpat_axis", &mut d.axis, &names);
                            ui.end_row();
                            if d.axis < 3 {
                                ui.label(tr("Through X Y Z"));
                                ui.horizontal(|ui| {
                                    for v in &mut d.through {
                                        ui.add(egui::DragValue::new(v).speed(0.1));
                                    }
                                });
                                ui.end_row();
                            }
                            ui.label(tr("Count, angle"));
                            ui.horizontal(|ui| {
                                ui.add(
                                    egui::DragValue::new(&mut d.turns)
                                        .speed(0.05)
                                        .range(2.0..=1000.0)
                                        .max_decimals(0),
                                );
                                ui.add(
                                    egui::DragValue::new(&mut d.angle)
                                        .speed(1.0)
                                        .range(-360.0..=360.0)
                                        .suffix("°"),
                                );
                            });
                            ui.end_row();
                        }
                        3 => {
                            let edge = self
                                .selected_edge
                                .filter(|(id, _)| *id == d.body)
                                .map(|(_, e)| e);
                            ui.label(tr("Edge"));
                            ui.label(match edge {
                                Some(e) => tf!("edge {} (picked with E)", e),
                                None => tr("none: pick an edge of the body with E").into(),
                            });
                            ui.end_row();
                            ui.label(tr("Spacing, count"));
                            ui.horizontal(|ui| {
                                ui.add(egui::DragValue::new(&mut d.step[0]).speed(0.1).range(0.0..=1e9));
                                ui.add(
                                    egui::DragValue::new(&mut d.count[0])
                                        .speed(0.05)
                                        .range(1.0..=1000.0)
                                        .max_decimals(0),
                                );
                            });
                            ui.end_row();
                            ui.label("");
                            ui.checkbox(&mut d.align, tr("Turn with the edge"));
                            ui.end_row();
                        }
                        _ => {
                            let names: Vec<String> = planes.iter().map(|p| p.0.clone()).collect();
                            ui.label(tr("Plane"));
                            pick(ui, "fpat_plane", &mut d.plane, &names);
                            ui.end_row();
                            if d.plane < 3 {
                                ui.label(tr("At (along its normal)"));
                                ui.add(egui::DragValue::new(&mut d.offset).speed(0.1));
                                ui.end_row();
                            }
                        }
                    }
                });
                ui.weak(match d.kind {
                    0 => "The copies go spacing apart along the direction (the edge picked with E, or a reference axis).",
                    1 => "A whole turn shares 360° among the copies; less spreads them over the angle.",
                    3 => "The copies go spacing apart along the edge from the point nearest the feature (0: the rest of the edge, a closed edge all round, shared equally).",
                    _ => "A sketch cut, boss or hole is mirrored; others cannot be.",
                });
                ui.horizontal(|ui| {
                    if ui.button(tr("Apply")).clicked() {
                        apply = true;
                    }
                    if ui.button(tr("Cancel")).clicked() {
                        cancel = true;
                    }
                });
            });
        if apply {
            match self.feature_pattern_kind(&d, &axes, &planes, cylinder) {
                Some(kind) => self.apply_feature_pattern(d.body, d.seeds[d.seed].0, kind),
                None => {
                    self.status = tr("Feature pattern: pick what the choice names (E or F2)").into()
                }
            }
            return;
        }
        if open && !cancel {
            self.feature_pattern = Some(d);
        }
    }

    /// The pattern the window describes, in the body's own coordinates.
    fn feature_pattern_kind(
        &self,
        d: &FeaturePatternDialog,
        axes: &[(String, Vec3, Vec3)],
        planes: &[(String, Vec3, Vec3, Vec3)],
        cylinder: Option<(Vec3, Vec3)>,
    ) -> Option<PatternKind> {
        let b = self.bodies.iter().find(|b| b.id == d.body)?;
        let to_local = b.world_xform().inverse();
        let unit = |v: Vec3| {
            let l = v.length();
            (l > 1e-12).then(|| v * (1.0 / l))
        };
        let a = |v: Vec3| [v.x, v.y, v.z];
        let local_dir = |v: Vec3| unit(to_local.dir(v)).map(a);
        Some(match d.kind {
            0 => {
                let dir = |r: usize| {
                    let (_, _, v) = axes.get(d.dir[r])?;
                    local_dir(if d.reverse[r] { *v * -1.0 } else { *v })
                };
                let (count2, dir2) = match d.grid {
                    true => (d.count[1], dir(1)?),
                    false => (1.0, [0.0, 0.0, 1.0]),
                };
                PatternKind::Linear {
                    dir: dir(0)?,
                    step: d.step[0],
                    count: d.count[0],
                    dir2,
                    step2: d.step[1],
                    count2,
                }
            }
            1 => {
                let (p, v) = match d.axis {
                    i if i < 3 => {
                        let (_, _, v) = axes.get(i)?;
                        (Vec3::new(d.through[0], d.through[1], d.through[2]), *v)
                    }
                    i if i < axes.len() => {
                        let (_, p, v) = axes.get(i)?;
                        (*p, *v)
                    }
                    _ => cylinder?,
                };
                PatternKind::Circular {
                    point: a(to_local.point(p)),
                    dir: local_dir(v)?,
                    angle: d.angle,
                    count: d.turns,
                }
            }
            3 => {
                let (id, edge) = self.selected_edge.filter(|(id, _)| *id == d.body)?;
                let part = self.bodies.iter().find(|b| b.id == id)?.geom.part()?;
                let r = nurbix_brep::EdgeRef::of(&part, edge);
                PatternKind::Path {
                    edge: r.index,
                    edge_sig: r.sig,
                    edge_faces: r.faces,
                    count: d.count[0],
                    spacing: d.step[0],
                    align: d.align,
                }
            }
            _ => {
                let (_, o, n, _) = planes.get(d.plane)?;
                let n = unit(*n)?;
                let o = if d.plane < 3 { *o + n * d.offset } else { *o };
                PatternKind::Mirror {
                    point: a(to_local.point(o)),
                    normal: local_dir(n)?,
                }
            }
        })
    }

    /// Puts the pattern on body `id` as the newest step of its history; taken back when it
    /// leaves no solid.
    pub(super) fn apply_feature_pattern(&mut self, id: u64, seed: u32, kind: PatternKind) {
        let before = self.bodies.clone();
        let rev = self.rev();
        let Some(b) = self.bodies.iter_mut().find(|b| b.id == id) else {
            return;
        };
        b.geom = Geometry::Pattern {
            base: Arc::new(Operand {
                geom: b.geom.clone(),
                xf: Xform::IDENTITY,
            }),
            seed,
            kind,
        };
        b.rev = rev;
        refresh_cache(&self.bodies, &mut self.cache);
        if self.cache.get(id).is_none_or(|c| c.error.is_some()) {
            self.bodies = before;
            self.status = match kind {
                PatternKind::Mirror { .. } => {
                    "Feature pattern: this feature cannot be mirrored, or its mirror image fails"
                        .into()
                }
                _ => "Feature pattern: a copy leaves the body or fails".into(),
            };
            self.upload_pending = true;
            return;
        }
        self.status = tf!("{} added", kind.name());
        self.push_undo(before);
        self.upload_pending = true;
    }
}
