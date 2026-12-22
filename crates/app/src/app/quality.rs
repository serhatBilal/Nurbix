//! How good curves and surfaces are: the curvature comb of the picked curves or of a face, and
//! how the faces of a body, or two picked edges, meet.

use super::NurbixApp;
use crate::i18n::{tf, tr};
use eframe::egui::{self, Color32, Pos2, Rect, Stroke};
use nurbix_brep::continuity::{self, Continuity, ContinuityReport, FaceEdge, Join};
use nurbix_brep::wire::{self, Tooth};
use nurbix_nurbs::Vec3;
use std::sync::Arc;

/// The comb's window: how it is drawn, and the teeth for what was picked when they were made.
pub struct Combs {
    pub open: bool,
    /// The height of the longest tooth, against the model.
    height: f64,
    /// Lines across a face in each direction.
    lines: usize,
    along: [bool; 2],
    made: Option<(u64, Vec<Vec<Tooth>>)>,
}

impl Default for Combs {
    fn default() -> Combs {
        Combs {
            open: false,
            height: 0.2,
            lines: 5,
            along: [true; 2],
            made: None,
        }
    }
}

/// What the check of joins compares.
type Pair = (Arc<nurbix_brep::Part>, usize);

/// A join found: the body and the edge it is at, and how the faces meet there.
type Found = (u64, usize, Join);

/// The window that lists how faces meet.
pub struct Joins {
    pub open: bool,
    /// Faces that meet at more than this (degrees) make a corner, meant as one.
    angle: f64,
    /// The bodies as they were when checked, and what was found, the worst first.
    found: Option<(u64, Vec<Found>)>,
    pick: Option<usize>,
}

impl Default for Joins {
    fn default() -> Joins {
        Joins {
            open: false,
            angle: 5.0,
            found: None,
            pick: None,
        }
    }
}

/// The best continuity a join reaches, by name.
fn grade(r: &ContinuityReport, size: f64) -> &'static str {
    match r.reached(1e-6 * size) {
        None => "gap",
        Some(Continuity::G0) => "G0",
        Some(Continuity::G1) => "G1",
        Some(Continuity::G2) => "G2",
        Some(Continuity::G3) => "G3",
    }
}

/// How far a report is from smooth, for the order of the list.
fn badness(r: &ContinuityReport, size: f64) -> f64 {
    let order = r.reached(1e-6 * size).map_or(-1.0, |c| c.order() as f64);
    let within = [r.gap / size, r.angle_deg, r.curvature, r.rate];
    let next = within[((order + 1.0) as usize).min(3)];
    -order * 1e6 + next.min(1e5)
}

impl NurbixApp {
    /// What the combs are drawn on, as a number: they are made again when it changes.
    fn comb_key(&self) -> u64 {
        use std::hash::{Hash, Hasher};
        let mut h = std::collections::hash_map::DefaultHasher::new();
        self.bodies_fingerprint().hash(&mut h);
        (self.selected, self.selected_face).hash(&mut h);
        (self.combs.lines, self.combs.along).hash(&mut h);
        for c in &self.curves {
            c.source.hash(&mut h);
            for p in &c.poly {
                [p.x, p.y, p.z].map(f64::to_bits).hash(&mut h);
            }
        }
        h.finish()
    }

    /// The combs of the picked curves; without any, of the picked face's lines; without one, of
    /// the selected body of curves.
    fn combs_of_picked(&self) -> Vec<Vec<Tooth>> {
        const TEETH: usize = 96;
        if !self.curves.is_empty() {
            let of = |c: &super::surfaces::PickedCurve| {
                let (a, b) = c.curve.domain();
                let curve = nurbix_brep::Curve::Nurbs(Arc::new(c.curve.clone()));
                wire::comb(&curve, (a, b), TEETH)
            };
            return self.curves.iter().map(of).collect();
        }
        if let Some((id, f)) = self.selected_face {
            let Some(part) = self.world_part(id) else {
                return Vec::new();
            };
            let n = self.combs.lines;
            let share = |k: usize| (k as f64 + 0.5) / n as f64;
            let ways = [true, false].into_iter().zip(self.combs.along);
            let ways = ways.filter(|w| w.1).map(|w| w.0);
            return ways
                .flat_map(|u| (0..n).map(move |k| (u, share(k))))
                .flat_map(|(u, at)| wire::face_combs(&part, f, u, at, TEETH))
                .collect();
        }
        let part = self.selected.and_then(|id| self.world_part(id));
        part.map_or(Vec::new(), |p| {
            let of = |e: &Arc<nurbix_brep::Edge>| wire::comb(&e.curve, e.range(), TEETH);
            p.wires.iter().map(of).collect()
        })
    }

    /// Analysis ▸ Curvature comb.
    pub(super) fn combs_ui(&mut self, ctx: &egui::Context) {
        if !self.combs.open {
            return;
        }
        let key = self.comb_key();
        if self.combs.made.as_ref().is_none_or(|m| m.0 != key) {
            let made = self.combs_of_picked();
            self.combs.made = Some((key, made));
        }
        let on_face = self.curves.is_empty() && self.selected_face.is_some();
        let c = &mut self.combs;
        let mut open = true;
        crate::ui::task_window(tr("Curvature comb"))
            .open(&mut open)
            .show(ctx, |ui| {
                let teeth = c.made.iter().flat_map(|m| m.1.iter().flatten());
                let (mut most, mut least) = (0.0f64, f64::MAX);
                for t in teeth {
                    let k = t.bend.length();
                    (most, least) = (most.max(k), least.min(k));
                }
                if least == f64::MAX {
                    ui.weak(tr(
                        "Pick curves (Shift+click in edge mode), a face (F2) or a body of curves.",
                    ));
                    return;
                }
                let radius = |k: f64| match k > 1e-9 {
                    true => crate::units::length(1.0 / k),
                    false => tr("straight").to_string(),
                };
                crate::ui::rows(ui, "comb", |ui| {
                    ui.label(tr("Smallest radius"));
                    ui.label(radius(most));
                    ui.end_row();
                    ui.label(tr("Largest radius"));
                    ui.label(radius(least));
                    ui.end_row();
                    ui.label(tr("Height"));
                    ui.add(egui::Slider::new(&mut c.height, 0.02..=1.0).show_value(false));
                    ui.end_row();
                    if on_face {
                        ui.label(tr("Lines"));
                        ui.add(egui::DragValue::new(&mut c.lines).range(1..=40));
                        ui.end_row();
                        ui.label(tr("Runs"));
                        ui.horizontal(|ui| {
                            ui.checkbox(&mut c.along[0], tr("Along U"));
                            ui.checkbox(&mut c.along[1], tr("Along V"));
                        });
                        ui.end_row();
                    }
                });
                ui.weak(tr(
                    "The teeth stand away from the side the curve bends to, as high as it bends. A step between two teeth is a jump of the curvature (G1 only), a corner in the line over them a change of its rate (G2 only).",
                ));
            });
        c.open = open;
    }

    /// The combs, and where the picked join is the worst, over the model.
    pub(super) fn draw_quality(&self, ui: &egui::Ui, rect: Rect) {
        let painter = ui.painter_at(rect);
        let proj = |v: Vec3| {
            self.camera
                .project(v, rect.width() as f64, rect.height() as f64)
                .map(|p| Pos2::new(rect.left() + p[0] as f32, rect.top() + p[1] as f32))
        };
        if let (true, Some((_, combs))) = (self.combs.open, &self.combs.made) {
            let most = combs.iter().flatten().map(|t| t.bend.length());
            let most = most.fold(0.0, f64::max);
            let size = combs
                .iter()
                .map(|c| {
                    let long = |w: &[Tooth]| (w[1].at - w[0].at).length();
                    c.windows(2).map(long).sum::<f64>()
                })
                .fold(0.0, f64::max);
            let up = if most > 1e-12 {
                -self.combs.height * size / most
            } else {
                0.0
            };
            let (tooth, crest) = (
                Color32::from_rgba_unmultiplied(20, 150, 140, 130),
                Color32::from_rgb(10, 130, 120),
            );
            for c in combs {
                let tips: Vec<Option<Pos2>> = c.iter().map(|t| proj(t.at + t.bend * up)).collect();
                for (t, tip) in c.iter().zip(&tips) {
                    if let (Some(a), Some(b)) = (proj(t.at), *tip) {
                        painter.line_segment([a, b], Stroke::new(1.0, tooth));
                    }
                }
                let tips = tips.into_iter().flatten().collect();
                painter.add(egui::Shape::line(tips, Stroke::new(1.8, crest)));
            }
        }
        let worst = self
            .joins
            .open
            .then_some(self.joins.found.as_ref())
            .flatten()
            .zip(self.joins.pick)
            .and_then(|((_, found), k)| found.get(k));
        if let Some((_, _, j)) = worst {
            let r = &j.report;
            for (k, at, text) in [
                (1, j.worst[1], format!("{:.3}°", r.angle_deg)),
                (2, j.worst[2], format!("{:.1} %", 100.0 * r.curvature)),
            ] {
                if let Some(p) = proj(at) {
                    let col = Color32::from_rgb(235, 90, 40);
                    painter.circle_filled(p, 4.5, col);
                    let up = egui::vec2(8.0, if k == 1 { -4.0 } else { 14.0 });
                    let font = egui::FontId::proportional(13.0);
                    painter.text(p + up, egui::Align2::LEFT_BOTTOM, text, font, col);
                }
            }
        }
    }

    /// Analysis ▸ Check joins.
    pub(super) fn joins_ui(&mut self, ctx: &egui::Context) {
        if !self.joins.open {
            return;
        }
        let key = self.bodies_fingerprint();
        let names: std::collections::HashMap<u64, String> =
            self.bodies.iter().map(|b| (b.id, b.name.clone())).collect();
        let size = crate::model::world_bounds(&self.bodies, &self.cache, true)
            .map_or(1.0, |(lo, hi)| (hi - lo).length());
        let pair = self.curves.iter().filter(|c| c.source.is_some()).count() >= 2;
        let ready = pair || self.selected.is_some();
        let (mut open, mut check) = (true, false);
        let was = self.joins.pick;
        let w = &mut self.joins;
        crate::ui::task_window(tr("Check joins"))
            .open(&mut open)
            .show(ctx, |ui| {
                ui.weak(if pair {
                    tr("How the faces at the two picked edges meet.")
                } else {
                    tr("How the faces of the selected body meet along its smooth edges.")
                });
                ui.horizontal_wrapped(|ui| {
                    if !pair {
                        ui.label(tr("Smooth up to"));
                        ui.add(
                            egui::DragValue::new(&mut w.angle)
                                .speed(0.1)
                                .range(0.01..=60.0)
                                .suffix("°"),
                        );
                    }
                    let b = ui.add_enabled(ready, egui::Button::new(tr("Check")));
                    check = b.clicked();
                });
                let Some((k, found)) = &w.found else {
                    return;
                };
                if *k != key {
                    ui.colored_label(
                        Color32::from_rgb(230, 170, 60),
                        tr("The model changed since: check again."),
                    );
                }
                if found.is_empty() {
                    ui.label(tr("No smooth edges: every one is a corner."));
                    return;
                }
                let count = |g: &str| {
                    let is = |f: &&Found| grade(&f.2.report, size) == g;
                    found.iter().filter(is).count()
                };
                let counts: Vec<String> = ["gap", "G0", "G1", "G2", "G3"]
                    .iter()
                    .map(|g| (*g, count(g)))
                    .filter(|(_, n)| *n > 0)
                    .map(|(g, n)| format!("{} × {n}", tr(g)))
                    .collect();
                ui.label(counts.join(",  "));
                egui::ScrollArea::vertical()
                    .max_height(300.0)
                    .show(ui, |ui| {
                        for (i, (id, e, j)) in found.iter().enumerate() {
                            let r = &j.report;
                            let head = tf!(
                                "{}  {}, edge {}",
                                tr(grade(r, size)),
                                names.get(id).map_or("?", String::as_str),
                                e + 1
                            );
                            let row = ui.selectable_label(w.pick == Some(i), head);
                            if row.clicked() {
                                w.pick = (w.pick != Some(i)).then_some(i);
                            }
                            if w.pick == Some(i) {
                                crate::ui::rows(ui, "join", |ui| {
                                    let mut line = |name: &str, value: String| {
                                        ui.label(tr(name));
                                        ui.label(value);
                                        ui.end_row();
                                    };
                                    let gap = r.gap / crate::units::factor();
                                    let unit = crate::units::name();
                                    line("Gap", format!("{gap:.1e} {unit}"));
                                    line("Angle", format!("{:.4}°", r.angle_deg));
                                    let share = |x: f64| format!("{:.2} %", 100.0 * x);
                                    line("Curvature apart", share(r.curvature));
                                    line("Its rate apart", share(r.rate));
                                });
                            }
                        }
                    });
            });
        w.open = open;
        if check {
            self.when_built(move |app| app.check_joins(pair));
        }
        if self.joins.pick != was {
            let at = self.joins.pick.and_then(|k| {
                let (id, e, _) = self.joins.found.as_ref()?.1.get(k)?;
                Some((*id, *e))
            });
            (self.selected_edge, self.edge_set) = (at, None);
            self.upload_pending = true;
        }
        if !open {
            self.joins.pick = None;
        }
    }

    /// Measures the joins of the selected body, or the one between the first two picked edges.
    pub(super) fn check_joins(&mut self, pair: bool) {
        let key = self.bodies_fingerprint();
        let angle = self.joins.angle;
        let edges: Vec<(u64, usize)> = self.curves.iter().filter_map(|c| c.source).collect();
        let ids: Vec<u64> = if pair {
            edges.iter().take(2).map(|e| e.0).collect()
        } else {
            self.selected.into_iter().collect()
        };
        let parts: Vec<Arc<nurbix_brep::Part>> = ids
            .iter()
            .filter_map(|id| self.world_part(*id).map(Arc::new))
            .collect();
        if parts.is_empty() || parts.len() != ids.len() {
            self.status = tr("Only bodies with exact faces have joins to check").into();
            return;
        }
        let first = ids[0];
        self.run_task(tr("Check joins").into(), &ids, move || {
            let mut found: Vec<Found> = match &parts[..] {
                [a, b] => between((a.clone(), edges[0].1), (b.clone(), edges[1].1))
                    .map(|j| (first, edges[0].1, j))
                    .into_iter()
                    .collect(),
                _ => continuity::joins(&parts[0], angle)
                    .into_iter()
                    .map(|(e, j)| (first, e, j))
                    .collect(),
            };
            let size = parts[0].bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
            found.sort_by(|a, b| badness(&b.2.report, size).total_cmp(&badness(&a.2.report, size)));
            Box::new(move |app: &mut NurbixApp| {
                app.status = if pair && found.is_empty() {
                    tr("The two edges do not run along each other").into()
                } else {
                    tf!("{} joins measured", found.len())
                };
                app.joins.pick = (found.len() == 1).then_some(0);
                app.joins.found = Some((key, found));
            })
        });
    }

    /// `--demo comb`, `comb-face`, `joins`: a blend between two surfaces looked at closely.
    pub(super) fn demo_quality(&mut self, what: &str) {
        self.demo_blend();
        self.zebra = false;
        self.curves.clear();
        let blend = self.bodies.iter().find(|b| {
            use crate::derived::Make;
            use crate::model::Geometry;
            matches!(
                &b.geom,
                Geometry::Linked {
                    make: Make::Blend { .. },
                    ..
                }
            )
        });
        let Some(id) = blend.map(|b| b.id) else {
            return;
        };
        self.selected = Some(id);
        self.selected_edge = None;
        match what {
            "joins" => {
                let near = self.bodies[0].id;
                let at = Vec3::new(10.0, 10.0, 0.0);
                let picks = [near, id].map(|b| self.edge_nearest(b, at).map(|e| (b, e)));
                for (b, e) in picks.into_iter().flatten() {
                    self.pick_curve(b, e);
                }
                self.joins.open = true;
                self.check_joins(true);
            }
            _ => {
                self.selected_face = Some((id, 0));
                self.combs.open = true;
                self.combs.along = [false, true];
            }
        }
        self.status.clear();
    }
}

/// How the faces at two edges of two bodies meet.
pub(crate) fn between((a, ea): Pair, (b, eb): Pair) -> Option<Join> {
    let sides = |part: &nurbix_brep::Part, e: usize| {
        let edges = part.edges();
        edges.get(e).map_or(Vec::new(), |e| FaceEdge::of(part, e))
    };
    // (of an edge between two faces, the one that goes on the smoothest)
    let (fa, fb) = (sides(&a, ea), sides(&b, eb));
    fa.iter()
        .flat_map(|a| fb.iter().map(move |b| (a, b)))
        .filter_map(|(a, b)| continuity::join(a, b))
        .min_by(|a, b| a.report.angle_deg.total_cmp(&b.report.angle_deg))
}
