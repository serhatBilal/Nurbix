//! Surfaces from picked curves: edges collected with Shift+click in edge mode are skinned,
//! made into a Coons patch or a Gordon surface, and added as open surface bodies.

use super::palette::Cmd;
use super::NurbixApp;
use crate::derived::{blended, matched, placed_curve, Curve, Make, Net, Source};
use crate::i18n::{tf, tr};
use crate::model::{refresh_cache, FaceEdit, Geometry};
use eframe::egui::{self, Color32, Pos2, Rect, Stroke};
use nurbix_brep::continuity::{Continuity, ContinuityReport};
use nurbix_brep::{EdgeRef, Part, Xform};
use nurbix_nurbs::{NurbsCurve, NurbsSurface, Vec3};
use std::sync::Arc;

/// A picked curve in world space, with a polyline to draw it and the body edge it came from.
#[derive(Clone)]
pub struct PickedCurve {
    pub curve: NurbsCurve,
    pub poly: Vec<Vec3>,
    /// (body id, edge index) of the edge it was picked from.
    pub source: Option<(u64, usize)>,
}

impl PickedCurve {
    pub fn new(curve: NurbsCurve) -> Self {
        let (a, b) = curve.domain();
        let poly = (0..=64)
            .map(|i| curve.point_at(a + (b - a) * i as f64 / 64.0))
            .collect();
        PickedCurve {
            curve,
            poly,
            source: None,
        }
    }
}

/// Settings of the Blend / Match dialog.
#[derive(Clone, Copy)]
pub struct ContinuityDialog {
    pub matching: bool,
    pub first: Continuity,
    pub second: Continuity,
    pub tension_first: f64,
    pub tension_second: f64,
    pub keep_far: bool,
    /// All round the smooth closed borders the edges belong to, where they do.
    pub ring: bool,
}

impl ContinuityDialog {
    fn new(matching: bool) -> Self {
        ContinuityDialog {
            matching,
            first: Continuity::G2,
            second: Continuity::G2,
            tension_first: 1.0,
            tension_second: 1.0,
            keep_far: true,
            ring: true,
        }
    }
}

fn report_text(r: &ContinuityReport) -> String {
    let mut out = tf!(
        "gap {}, angle {}, curvature {}",
        format!("{:.1e}", r.gap),
        format!("{:.4}°", r.angle_deg),
        format!("{:.2} %", r.curvature * 100.0)
    );
    if r.rate > 0.0 {
        out += &tf!(", its rate {}", format!("{:.2} %", r.rate * 100.0));
    }
    out
}

/// A surface tool's window: which tool, its distance or thickness, and for trimming the
/// solid that cuts and which side is kept.
#[derive(Clone)]
pub struct SurfaceTool {
    kind: ToolKind,
    value: f64,
    tool: Option<u64>,
    /// Trimming: the side behind the cutting body is kept, or inside it.
    inside: bool,
    /// Trimming: the cutting surface is cut too and joined, its side behind kept.
    both: Option<bool>,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum ToolKind {
    Offset,
    Thicken,
    Extend,
    Trim,
    /// A fill of the loop of the curves picked.
    Fill,
}

impl NurbixApp {
    /// Add the picked edge `ei` of body `id` to the curve list (world placement).
    pub(super) fn pick_curve(&mut self, id: u64, ei: usize) {
        let Some(b) = self.bodies.iter().find(|b| b.id == id) else {
            return;
        };
        let wx = b.world_xform();
        let Some(edge) = self
            .cache
            .get(id)
            .and_then(|c| c.part.as_ref())
            .and_then(|p| p.edges().get(ei).cloned())
        else {
            self.status = tr("Only edges of B-Rep bodies can be picked as curves").into();
            return;
        };
        let Some(c) = edge.to_nurbs() else {
            self.status = tr("This edge has no curve form").into();
            return;
        };
        match placed_curve(&c, &wx) {
            Ok(c) => {
                let mut pc = PickedCurve::new(c);
                pc.source = Some((id, ei));
                self.curves.push(pc);
                self.status = tf!("{} curves picked", self.curves.len());
            }
            Err(e) => self.status = tf!("Curve not picked: {}", e),
        }
    }

    /// The curves picked, as something made of them holds them: edges of the bodies they were
    /// picked on (followed as the bodies change), or the curves themselves.
    pub(super) fn picked_sources(&self) -> (Vec<Source>, Vec<Curve>) {
        let mut from: Vec<(Source, Part)> = Vec::new();
        let curves = self
            .curves
            .iter()
            .map(|c| {
                let edge = c.source.and_then(|(id, ei)| {
                    let k = match from.iter().position(|(s, _)| s.body == Some(id)) {
                        Some(k) => k,
                        None => {
                            let b = self.bodies.iter().find(|b| b.id == id)?;
                            from.push((Source::new(b, Xform::IDENTITY), self.world_part(id)?));
                            from.len() - 1
                        }
                    };
                    let part = &from[k].1;
                    (ei < part.edges().len()).then(|| Curve::Edge {
                        from: k,
                        edge: EdgeRef::of(part, ei),
                    })
                });
                edge.unwrap_or_else(|| Curve::Fixed(Arc::new(c.curve.clone())))
            })
            .collect();
        (from.into_iter().map(|(s, _)| s).collect(), curves)
    }

    /// Adds a body made of others that follows them, worked out first in the background;
    /// `done` names it and says what was made. `failed` is what is said otherwise.
    pub(super) fn add_linked(
        &mut self,
        from: Vec<Source>,
        make: Make,
        failed: impl FnOnce(String) -> String + Send + 'static,
        done: impl FnOnce(&mut NurbixApp, u64, &Part) + Send + 'static,
    ) {
        let reads: Vec<u64> = from.iter().filter_map(|s| s.body).collect();
        self.run_task(tr(make.label()).into(), &reads, move || {
            let made = make.part(&from);
            Box::new(move |app| match made {
                Ok(part) => {
                    let before = app.bodies.clone();
                    let id = app.add(Geometry::Linked { from, make }, [0.0; 3]);
                    done(app, id, &part);
                    app.push_undo(before);
                    app.upload_pending = true;
                }
                Err(e) => app.status = failed(e),
            })
        });
    }

    pub(super) fn rename(&mut self, id: u64, name: String) {
        if let Some(b) = self.bodies.iter_mut().find(|b| b.id == id) {
            b.name = name;
        }
    }

    fn make_surface(&mut self, kind: Net) {
        let name = kind.name();
        let (from, curves) = self.picked_sources();
        let n = curves.len();
        self.add_linked(
            from,
            Make::Net { kind, curves },
            move |e| tf!("{} failed: {}", name, e),
            move |app, id, _| {
                app.rename(id, format!("{name} {id}"));
                app.curves.clear();
                app.status = tf!("{} surface made from {} curves", name, n);
            },
        );
    }

    /// Runs one of the surface commands.
    pub(super) fn surface_cmd(&mut self, c: Cmd) {
        let tool = |kind: ToolKind, value: f64| {
            Some(SurfaceTool {
                kind,
                value,
                tool: None,
                inside: false,
                both: None,
            })
        };
        match c {
            Cmd::SurfOffset => self.surface_tool = tool(ToolKind::Offset, 1.0),
            Cmd::SurfThicken => self.surface_tool = tool(ToolKind::Thicken, 1.0),
            Cmd::SurfExtend => self.surface_tool = tool(ToolKind::Extend, 5.0),
            Cmd::SurfTrim => {
                self.surface_tool = tool(ToolKind::Trim, 1.0).map(|d| SurfaceTool {
                    tool: self
                        .picked_bodies()
                        .into_iter()
                        .find(|id| Some(*id) != self.selected),
                    ..d
                })
            }
            Cmd::SurfFill => self.surface_tool = tool(ToolKind::Fill, 0.0),
            Cmd::SurfSkin => self.make_surface(Net::Skin),
            Cmd::SurfCoons => self.make_surface(Net::Coons),
            Cmd::SurfGordon => self.make_surface(Net::Gordon),
            Cmd::SurfBlend => self.continuity_dialog = Some(ContinuityDialog::new(false)),
            Cmd::SurfMatch => self.continuity_dialog = Some(ContinuityDialog::new(true)),
            Cmd::ClearCurves => self.curves.clear(),
            _ => {}
        }
    }

    /// The window of the surface tool open: its value, then Apply.
    pub(super) fn surface_tool_ui(&mut self, ctx: &egui::Context) {
        let Some(mut d) = self.surface_tool.take() else {
            return;
        };
        let (mut open, mut apply) = (true, false);
        let title = match d.kind {
            ToolKind::Offset => "Offset surface",
            ToolKind::Thicken => "Thicken",
            ToolKind::Extend => "Extend surface",
            ToolKind::Trim => "Trim surface",
            ToolKind::Fill => "Fill",
        };
        // what can cut: solids, surfaces and curves (0, 1, 2)
        let cutters: Vec<(u64, String, u8)> = self
            .bodies
            .iter()
            .filter(|b| Some(b.id) != self.selected && b.visible)
            .filter_map(|b| {
                let part = self.cache.get(b.id)?.part.as_ref()?;
                let kind = match (part.is_wire(), crate::model::is_open(part)) {
                    (true, _) => 2,
                    (_, true) => 1,
                    _ => 0,
                };
                Some((b.id, b.name.clone(), kind))
            })
            .collect();
        crate::ui::task_window(tr(title))
            .open(&mut open)
            .show(ctx, |ui| {
                match d.kind {
                    ToolKind::Trim => {
                        let name = |id: Option<u64>| {
                            cutters
                                .iter()
                                .find(|c| Some(c.0) == id)
                                .map_or(tr("(pick a body)").to_string(), |c| c.1.clone())
                        };
                        egui::ComboBox::from_label(tr("Cutting body"))
                            .selected_text(name(d.tool))
                            .show_ui(ui, |ui| {
                                for (id, n, _) in &cutters {
                                    ui.selectable_value(&mut d.tool, Some(*id), n);
                                }
                            });
                        let kind = cutters.iter().find(|c| Some(c.0) == d.tool).map(|c| c.2);
                        ui.checkbox(
                            &mut d.inside,
                            tr(match kind {
                                Some(0) => "keep what lies inside it",
                                _ => "Keep the other side",
                            }),
                        );
                        if kind == Some(1) {
                            let mut both = d.both.is_some();
                            ui.checkbox(&mut both, tr("Cut both and join them"));
                            d.both = both.then(|| d.both.unwrap_or(false));
                            if let Some(back) = &mut d.both {
                                ui.checkbox(back, tr("Keep the other side of the second"));
                            }
                        } else {
                            d.both = None;
                        }
                        ui.weak(tr("The side the cutting surface faces is kept, or left of a curve along its way; the other with the tick."));
                    }
                    ToolKind::Fill => {
                        ui.label(tf!("{} curves picked", self.curves.len()));
                        ui.horizontal_wrapped(|ui| {
                            ui.label(tr("Bulge"));
                            ui.add(
                                egui::DragValue::new(&mut d.value)
                                    .speed(0.01)
                                    .range(-2.0..=2.0),
                            )
                            .on_hover_text(tr(
                                "how far the middle is lifted off the loop, as a share of its size (0: as flat as the loop allows)",
                            ));
                        });
                    }
                    _ => {
                        ui.horizontal_wrapped(|ui| {
                            ui.label(tr(if d.kind == ToolKind::Thicken {
                                "Thickness"
                            } else {
                                "Distance"
                            }));
                            ui.add(crate::units::len(&mut d.value).speed(0.05));
                        });
                        if d.kind != ToolKind::Extend {
                            ui.weak(tr("Negative goes to the other side of the surface."));
                        }
                    }
                }
                ui.horizontal_wrapped(|ui| {
                    let ready = d.kind != ToolKind::Trim || d.tool.is_some();
                    if ui
                        .add_enabled(ready, egui::Button::new(tr("Apply")))
                        .clicked()
                    {
                        apply = true;
                    }
                });
            });
        if apply {
            let d = d.clone();
            self.when_built(move |app| app.apply_surface_tool(&d));
        }
        if open {
            self.surface_tool = Some(d);
        }
    }

    /// The part of body `id` as it stands in the world.
    pub(super) fn world_part(&self, id: u64) -> Option<Part> {
        let b = self.bodies.iter().find(|b| b.id == id)?;
        let part = self.cache.get(id)?.part.clone()?;
        Some(part.transformed(&b.world_xform()))
    }

    /// Run the surface tool: a parallel surface and a fill are bodies of their own that
    /// follow what they are made from; the others are steps of the selected body's history
    /// (for Extend, of the body of the edge picked).
    fn apply_surface_tool(&mut self, d: &SurfaceTool) {
        if d.kind == ToolKind::Fill {
            let (from, curves) = self.picked_sources();
            self.add_linked(
                from,
                Make::Fill {
                    curves,
                    bulge: d.value,
                },
                |e| tf!("Surface tool: {}", e),
                |app, id, part| {
                    app.rename(id, format!("Fill {id}"));
                    app.selected = Some(id);
                    app.curves.clear();
                    app.surface_tool = None;
                    app.status = tf!("Fill made: {} patches", part.faces.len());
                },
            );
            return;
        }
        crate::model::refresh_cache(&self.bodies, &mut self.cache);
        let source = match d.kind {
            ToolKind::Extend => self.selected_edge.map(|(id, _)| id),
            _ => self.selected,
        };
        let Some((id, part)) = source.and_then(|id| Some((id, self.part_of(id)?))) else {
            self.status = tr("Select a body with exact faces first").into();
            return;
        };
        let edit = match d.kind {
            ToolKind::Offset => {
                let Some(b) = self.bodies.iter().find(|b| b.id == id) else {
                    return;
                };
                let (name, color) = (format!("{} offset", b.name), b.color);
                self.add_linked(
                    vec![Source::new(b, Xform::IDENTITY)],
                    Make::Offset { d: d.value },
                    |e| tf!("Surface tool: {}", e),
                    move |app, new, _| {
                        if let Some(b) = app.bodies.iter_mut().find(|b| b.id == new) {
                            b.name = name.clone();
                            b.color = color;
                        }
                        app.selected = Some(new);
                        app.selected_edge = None;
                        app.status = tf!("{} made", name);
                    },
                );
                return;
            }
            ToolKind::Fill => return,
            ToolKind::Thicken => FaceEdit::Thicken { d: d.value },
            ToolKind::Extend => FaceEdit::Extend {
                edge: EdgeRef::of(&part, self.selected_edge.map_or(0, |(_, ei)| ei)),
                d: d.value,
            },
            ToolKind::Trim => {
                let Some(other) = d.tool else { return };
                // both cut, or by curves that lie on the surface since they were laid on it: a
                // body of its own that follows the two
                if d.both.is_some() || crate::derived::depends(&self.bodies, other, id) {
                    let find = |id: u64| self.bodies.iter().find(|b| b.id == id);
                    let from: Option<Vec<Source>> = [id, other]
                        .map(|id| find(id).map(|b| Source::new(b, Xform::IDENTITY)))
                        .into_iter()
                        .collect();
                    let Some(from) = from else { return };
                    let make = Make::Trim {
                        ahead: !d.inside,
                        other: d.both.map(|back| !back),
                    };
                    let hide = [Some(id), d.both.map(|_| other)];
                    self.add_linked(
                        from,
                        make,
                        |e| tf!("Surface tool: {}", crate::i18n::tr_said(&e)),
                        move |app, new, _| {
                            for b in app.bodies.iter_mut() {
                                b.visible &= !hide.contains(&Some(b.id));
                            }
                            app.selected = Some(new);
                            app.selected_edge = None;
                            app.surface_tool = None;
                            app.status = tr("Surface trimmed").into();
                        },
                    );
                    return;
                }
                let Some(tool) = self.source_for(id, other) else {
                    return;
                };
                FaceEdit::Trim {
                    tool,
                    inside: d.inside,
                }
            }
        };
        self.commit_face_edit(id, edit);
    }

    /// Body `other` as a step of body `id` uses it: in `id`'s own coordinates. None (and the
    /// status says why) when it is made from `id`.
    fn source_for(&mut self, id: u64, other: u64) -> Option<Source> {
        let find = |id: u64| self.bodies.iter().find(|b| b.id == id);
        let (b, o) = (find(id)?, find(other)?);
        if crate::derived::depends(&self.bodies, other, id) {
            self.status = tf!(
                "{} is made from this body: this body cannot follow it",
                o.name
            );
            return None;
        }
        Some(Source::new(o, b.world_xform().inverse()))
    }

    /// The surfaces made from the picked curves.
    pub(super) fn surface_curves_menu(&mut self, ui: &mut egui::Ui) {
        ui.label(tf!(
            "{} curves picked (Shift+click edges in edge mode, E)",
            self.curves.len()
        ));
        self.items(
            ui,
            &[
                Cmd::SurfSkin,
                Cmd::SurfCoons,
                Cmd::SurfGordon,
                Cmd::SurfFill,
                Cmd::SurfSheet,
            ],
        );
        ui.separator();
        self.items(ui, &[Cmd::SurfBlend, Cmd::SurfMatch, Cmd::ClearCurves]);
    }

    /// The picked curves, numbered in picking order.
    pub(super) fn draw_curves(&self, ui: &egui::Ui, rect: Rect) {
        let spline = self.wire_tool.as_ref().filter(|d| d.takes_points());
        let formed = self.equation_tool.as_ref();
        if self.curves.is_empty() && spline.is_none() && formed.is_none() {
            return;
        }
        let painter = ui.painter_at(rect);
        let proj = |v: Vec3| {
            self.camera
                .project(v, rect.width() as f64, rect.height() as f64)
                .map(|p| Pos2::new(rect.left() + p[0] as f32, rect.top() + p[1] as f32))
        };
        let col = Color32::from_rgb(240, 90, 220);
        if let Some(d) = spline {
            let pts: Vec<Pos2> = d.preview().into_iter().filter_map(proj).collect();
            painter.add(egui::Shape::line(pts, Stroke::new(2.0, col)));
            for p in d.points().filter_map(proj) {
                painter.circle_filled(p, 4.0, col);
            }
        }
        if let Some(d) = formed {
            let pts: Vec<Pos2> = d.drawn().filter_map(proj).collect();
            painter.add(egui::Shape::line(pts, Stroke::new(2.0, col)));
        }
        for (i, c) in self.curves.iter().enumerate() {
            let pts: Vec<Pos2> = c.poly.iter().filter_map(|v| proj(*v)).collect();
            painter.add(egui::Shape::line(pts.clone(), Stroke::new(2.5, col)));
            if let Some(m) = pts.get(pts.len() / 2) {
                painter.text(
                    *m,
                    egui::Align2::LEFT_BOTTOM,
                    format!("{}", i + 1),
                    egui::FontId::proportional(14.0),
                    col,
                );
            }
        }
    }

    fn apply_continuity(&mut self, d: ContinuityDialog) {
        let (Some((ia, ea)), Some((ib, eb))) = (
            self.curves.first().and_then(|c| c.source),
            self.curves.get(1).and_then(|c| c.source),
        ) else {
            self.status = tr("Pick two body edges (Shift+click in edge mode)").into();
            return;
        };
        if d.matching {
            self.apply_match(d, (ia, ea), (ib, eb));
            return;
        }
        let (from, curves) = self.picked_sources();
        let [Curve::Edge { from: ka, edge: a }, Curve::Edge { from: kb, edge: b }, ..] = curves[..]
        else {
            self.status = tr("The picked edges have no faces").into();
            return;
        };
        let edges = [(ka, a), (kb, b)];
        let ends = [(d.first, d.tension_first), (d.second, d.tension_second)];
        let whole = |k: usize, e: &EdgeRef| {
            let part = from[k].part().ok()?;
            let edge = part.edges().get(e.resolve(&part)?)?.clone();
            nurbix_brep::continuity::Rail::ring(&part, &edge)
        };
        let ring = d.ring && whole(ka, &a).is_some() && whole(kb, &b).is_some();
        let fit = match blended(&from, &edges, &ends, ring) {
            Ok((_, fit)) => fit,
            Err(e) => {
                self.status = tf!("Blend failed: {}", e);
                return;
            }
        };
        self.add_linked(
            from,
            Make::Blend { edges, ends, ring },
            |e| tf!("Blend failed: {}", e),
            move |app, id, _| {
                app.rename(id, tf!("Blend {}", id));
                app.curves.clear();
                app.status = tf!(
                    "Blend {}/{}: edge 1 {}; edge 2 {}",
                    format!("{:?}", d.first),
                    format!("{:?}", d.second),
                    report_text(&fit[0]),
                    report_text(&fit[1])
                );
            },
        );
    }

    fn apply_match(&mut self, d: ContinuityDialog, (ia, ea): (u64, usize), (ib, eb): (u64, usize)) {
        let (Some(part), Some(to)) = (self.part_of(ia), self.source_for(ia, ib)) else {
            return;
        };
        let made = to.part().and_then(|target| {
            let (edge, onto) = (EdgeRef::of(&part, ea), EdgeRef::of(&target, eb));
            let (_, fit) = matched(&part, &edge, &target, &onto, d.first, d.keep_far)?;
            Ok((edge, onto, fit))
        });
        match made {
            Ok((edge, onto, fit)) => {
                self.curves.clear();
                self.commit_face_edit_saying(
                    ia,
                    FaceEdit::Match {
                        edge,
                        to,
                        onto,
                        continuity: d.first,
                        keep_far: d.keep_far,
                    },
                    Some(tf!(
                        "Matched {}: {}",
                        format!("{:?}", d.first),
                        report_text(&fit)
                    )),
                );
            }
            Err(e) => self.status = tf!("Match failed: {}", crate::i18n::tr_said(&e)),
        }
    }

    /// The Blend / Match dialog.
    pub(super) fn continuity_dialog_ui(&mut self, ctx: &egui::Context) {
        let Some(mut d) = self.continuity_dialog else {
            return;
        };
        let (mut apply, mut close) = (false, false);
        let title = if d.matching {
            "Match surface"
        } else {
            "Blend surface"
        };
        crate::ui::task_window(tr(title))
            .show(ctx, |ui| {
                let pick = |ui: &mut egui::Ui, label: &str, c: &mut Continuity| {
                    ui.horizontal_wrapped(|ui| {
                        ui.label(tr(label));
                        for (name, v) in [
                            ("G0", Continuity::G0),
                            ("G1", Continuity::G1),
                            ("G2", Continuity::G2),
                            ("G3", Continuity::G3),
                        ] {
                            ui.radio_value(c, v, name);
                        }
                    });
                };
                if d.matching {
                    ui.weak(tr("The first picked edge (a side of a B-spline surface body) moves onto the second."));
                    pick(ui, "Continuity", &mut d.first);
                    ui.checkbox(&mut d.keep_far, tr("Keep the opposite side and its continuity"));
                } else {
                    ui.weak(tr("A new surface bridging the two picked edges."));
                    pick(ui, "At edge 1", &mut d.first);
                    ui.horizontal_wrapped(|ui| {
                        ui.label(tr("Tension 1"));
                        ui.add(
                            egui::DragValue::new(&mut d.tension_first)
                                .speed(0.02)
                                .range(0.05..=5.0),
                        );
                    });
                    pick(ui, "At edge 2", &mut d.second);
                    ui.horizontal_wrapped(|ui| {
                        ui.label(tr("Tension 2"));
                        ui.add(
                            egui::DragValue::new(&mut d.tension_second)
                                .speed(0.02)
                                .range(0.05..=5.0),
                        );
                    });
                    ui.checkbox(&mut d.ring, tr("All round the closed borders"))
                        .on_hover_text(tr("where both edges are part of a border that runs smoothly round, the blend goes all the way round it"));
                }
                ui.horizontal_wrapped(|ui| {
                    apply = ui.button(tr("Apply")).clicked();
                    close = ui.button(tr("Close")).clicked();
                });
            });
        self.continuity_dialog = if apply || close { None } else { Some(d) };
        if apply {
            self.apply_continuity(d);
        }
    }

    /// The edge of body `id` whose middle lies nearest `p`.
    pub(super) fn edge_nearest(&self, id: u64, p: Vec3) -> Option<usize> {
        let b = self.bodies.iter().find(|b| b.id == id)?;
        let part = b.geom.part()?.transformed(&b.world_xform());
        part.edges()
            .iter()
            .enumerate()
            .min_by(|(_, a), (_, c)| {
                let off = |e: &nurbix_brep::Edge| {
                    let (ta, tb) = e.range();
                    (e.curve.point(0.5 * (ta + tb)) - p).length()
                };
                off(a).total_cmp(&off(c))
            })
            .map(|(i, _)| i)
    }

    /// `--demo blend`: two patches bridged by a G2 blend, and a third patch matched G2 to the
    /// second; zebra stripes show the continuity.
    pub(super) fn demo_blend(&mut self) {
        let wavy = |off: Vec3, amp: f64| {
            let pts: Vec<Vec3> = (0..6)
                .flat_map(|i| (0..6).map(move |j| (i, j)))
                .map(|(i, j)| {
                    let (x, y) = (i as f64 * 2.0, j as f64 * 4.0);
                    off + Vec3::new(x, y, amp * (0.5 * x).sin() * (0.15 * y + 0.4).cos())
                })
                .collect();
            nurbix_nurbs::fit::interpolate_surface(&pts, 6, 6, 3, 3).unwrap()
        };
        let mut ids = Vec::new();
        for (s, name) in [
            (wavy(Vec3::ZERO, 2.0), "Patch A"),
            (wavy(Vec3::new(18.0, 0.0, 3.0), -1.5), "Patch B"),
            (wavy(Vec3::new(30.0, 0.0, 5.0), 1.0), "Patch C"),
        ] {
            let id = self.add(
                Geometry::Brep(Arc::new(nurbix_brep::primitives::surface_part(s, name))),
                [0.0; 3],
            );
            if let Some(b) = self.bodies.iter_mut().find(|b| b.id == id) {
                b.name = name.into();
                b.color = [0.62, 0.72, 0.9];
            }
            ids.push(id);
        }
        refresh_cache(&self.bodies, &mut self.cache);
        // A's x = 10 side to B's x = 18 side: a G2 blend
        let (Some(ea), Some(eb)) = (
            self.edge_nearest(ids[0], Vec3::new(10.0, 10.0, 0.0)),
            self.edge_nearest(ids[1], Vec3::new(18.0, 10.0, 3.0)),
        ) else {
            return;
        };
        self.curves.clear();
        self.pick_curve(ids[0], ea);
        self.pick_curve(ids[1], eb);
        self.apply_continuity(ContinuityDialog::new(false));
        let blend_status = self.status.clone();
        // C's x = 30 side matched G2 onto B's x = 28 side
        let (Some(ec), Some(eb2)) = (
            self.edge_nearest(ids[2], Vec3::new(30.0, 10.0, 5.0)),
            self.edge_nearest(ids[1], Vec3::new(28.0, 10.0, 3.0)),
        ) else {
            return;
        };
        self.curves.clear();
        self.pick_curve(ids[2], ec);
        self.pick_curve(ids[1], eb2);
        self.apply_continuity(ContinuityDialog::new(true));
        self.status = format!("{blend_status} | {}", self.status);
        self.zebra = true;
        self.selected = None;
        self.fit_view();
    }

    /// `--demo surfaces`: a skinned surface, a Coons patch and a Gordon surface from curves.
    /// A saddle surface with what the surface tools make of it: its parallel, the surface
    /// extended past an edge, trimmed by a cylinder, and thickened (through the tool's own
    /// path, the window left open).
    pub(super) fn demo_surface_tools(&mut self) {
        use nurbix_brep::surfacing;
        let mut pts = Vec::new();
        for i in 0..3 {
            for j in 0..3 {
                let (x, y) = (20.0 * i as f64, 20.0 * j as f64);
                let zx = if i == 1 { 0.0 } else { 0.01 * x * x };
                let zy = if j == 1 { 0.0 } else { 0.01 * y * y };
                pts.push(Vec3::new(x, y, zx - zy));
            }
        }
        let k = vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0];
        let Ok(s) = NurbsSurface::new(2, 2, k.clone(), k, 3, 3, &pts, &[1.0; 9]) else {
            return;
        };
        let part = nurbix_brep::primitives::surface_part(s, "saddle");
        let put = |app: &mut Self, part: Part, name: &str, at: [f64; 3]| {
            let id = app.add(Geometry::Brep(Arc::new(part)), at);
            if let Some(b) = app.bodies.iter_mut().find(|b| b.id == id) {
                b.name = name.into();
            }
            id
        };
        let base = put(self, part.clone(), "Saddle", [0.0; 3]);
        if let Ok(p) = surfacing::offset_part(&part, 6.0) {
            put(self, p, "Saddle offset", [0.0; 3]);
        }
        if let Ok(p) = surfacing::extend(&part, 1, 12.0) {
            put(self, p, "Saddle extended", [55.0, 0.0, 0.0]);
        }
        let drill = nurbix_brep::primitives::cylinder_part(9.0, 60.0).transformed(
            &nurbix_brep::Xform::translation(Vec3::new(20.0, 20.0, -30.0)),
        );
        if let Ok(p) = nurbix_brep::trim_by_solid(&part, &drill, false) {
            put(self, p, "Saddle trimmed", [0.0, 55.0, 0.0]);
        }
        let again = put(self, part, "Saddle 2", [55.0, 55.0, 0.0]);
        refresh_cache(&self.bodies, &mut self.cache);
        self.selected = Some(again);
        let tool = SurfaceTool {
            kind: ToolKind::Thicken,
            value: 3.0,
            tool: None,
            inside: false,
            both: None,
        };
        self.apply_surface_tool(&tool);
        self.surface_tool = Some(tool);
        let _ = base;
        self.camera.target = Vec3::new(45.0, 45.0, 0.0);
        self.camera.dist = 230.0;
        self.camera.set_view(-60.0, 40.0);
    }

    /// `--demo trim-both`, `trim-both-ui`: a crowned surface and a wall round it cut by each
    /// other and joined, and a surface parted along a curve laid on it.
    pub(super) fn demo_trim(&mut self, open: bool) {
        use crate::derived::Wires;
        let crown = |x0: f64| {
            let mut pts = Vec::new();
            for i in 0..=6 {
                for j in 0..=6 {
                    let (x, y) = (15.0 * i as f64 - 45.0, 10.0 * j as f64 - 30.0);
                    let z = 26.0 - 0.006 * x * x - 0.012 * y * y + 0.05 * x;
                    pts.push(Vec3::new(x0 + x, y, z));
                }
            }
            let s = nurbix_nurbs::fit::interpolate_surface(&pts, 7, 7, 3, 3).unwrap();
            Geometry::Brep(Arc::new(nurbix_brep::primitives::surface_part(s, "crown")))
        };
        let ring = |x0: f64, points: &[[f64; 2]], closed: bool| Geometry::Linked {
            from: Vec::new(),
            make: Make::Wires(Wires::Through {
                points: points.iter().map(|p| [x0 + p[0], p[1], 0.0]).collect(),
                closed,
                ends: [None; 2],
            }),
        };
        let sides = [
            [38.0, 0.0],
            [26.0, 19.0],
            [0.0, 21.0],
            [-26.0, 20.0],
            [-37.0, 0.0],
            [-26.0, -20.0],
            [0.0, -21.0],
            [26.0, -19.0],
        ];
        let top = self.add(crown(0.0), [0.0; 3]);
        let foot = self.add(ring(0.0, &sides, true), [0.0; 3]);
        let source = |app: &Self, id: u64| {
            let b = app.bodies.iter().find(|b| b.id == id).unwrap();
            Source::new(b, Xform::IDENTITY)
        };
        let edge = |from: usize| Curve::Edge {
            from,
            edge: EdgeRef::index(0),
        };
        let from = vec![source(self, foot)];
        let make = Make::Sheet {
            curves: vec![edge(0)],
            dir: Some([0.0, 0.0, 1.0]),
            from: 0.0,
            to: 45.0,
            solid: false,
        };
        let wall = self.add(Geometry::Linked { from, make }, [0.0; 3]);
        // the second: a curve laid on the crown parts it
        let other = self.add(crown(110.0), [0.0; 3]);
        let wave = [[-50.0, -8.0], [-15.0, 12.0], [15.0, -12.0], [50.0, 8.0]];
        let wave = self.add(ring(110.0, &wave, false), [0.0; 3]);
        let from = vec![source(self, wave), source(self, other)];
        let make = Make::Wires(Wires::Project {
            curves: vec![edge(0)],
            onto: 1,
            dir: Some([0.0, 0.0, 1.0]),
            all: false,
        });
        let laid = self.add(Geometry::Linked { from, make }, [0.0; 3]);
        refresh_cache(&self.bodies, &mut self.cache);
        self.selected = Some(other);
        let tool = |tool: u64, inside: bool, both: Option<bool>| SurfaceTool {
            kind: ToolKind::Trim,
            value: 0.0,
            tool: Some(tool),
            inside,
            both,
        };
        self.apply_surface_tool(&tool(laid, false, None));
        self.selected = Some(top);
        let both = tool(wall, true, Some(true));
        if open {
            self.surface_tool = Some(both);
        } else {
            self.apply_surface_tool(&both);
        }
        for b in self.bodies.iter_mut() {
            b.visible &= !b.geom.is_curves();
        }
        self.camera.set_view(-55.0, 28.0);
        self.fit_view();
    }

    /// The curves in which the faces of the parts `a` and `b` (in world space) meet, added
    /// to the picked curves; how many.
    fn add_intersections(&mut self, a: &Part, b: &Part) -> usize {
        let size = [a, b]
            .iter()
            .filter_map(|p| p.bounds())
            .map(|(lo, hi)| (hi - lo).length())
            .fold(0.0, f64::max);
        let tol = (size * 1e-5).max(1e-6);
        let mut found = 0;
        for c in nurbix_brep::ssi::intersect_parts(a, b, tol) {
            let c = c.curve;
            let curve = c
                .curve
                .nurbs_between(c.range.0, c.range.1)
                .or_else(|| nurbix_nurbs::fit::interpolate_curve(&c.points, 1).ok());
            if let Some(curve) = curve {
                self.curves.push(PickedCurve::new(curve));
                found += 1;
            }
        }
        found
    }

    /// Intersection curves: a cube with a slanted cylinder through it, a torus with a ball
    /// in its ring, a wavy surface through a cone.
    pub(super) fn demo_intersect(&mut self) {
        use nurbix_brep::geom::Frame;
        use nurbix_brep::primitives as prim;
        use nurbix_brep::xform::Xform;
        let at =
            |p: Part, d: [f64; 3]| p.transformed(&Xform::translation(Vec3::new(d[0], d[1], d[2])));
        let cube = prim::box_part(40.0, 40.0, 40.0);
        let pin = prim::cylinder_part_in(
            Frame::new(
                Vec3::new(8.0, 20.0, -12.0),
                Vec3::new(0.35, 0.0, 1.0),
                Vec3::new(1.0, 0.0, 0.0),
            ),
            11.0,
            70.0,
        );
        let ring = at(prim::torus_part(22.0, 9.0), [95.0, 20.0, 15.0]);
        let ball = at(prim::sphere_part(14.0), [117.0, 20.0, 17.0]);
        // a wavy sheet through a cone
        let mut pts = Vec::new();
        for i in 0..5 {
            for j in 0..5 {
                let (x, y) = (-28.0 + 14.0 * i as f64, -28.0 + 14.0 * j as f64);
                pts.push(Vec3::new(
                    x,
                    y,
                    14.0 + 6.0 * ((i + 2 * j) as f64 * 1.3).sin(),
                ));
            }
        }
        let sheet = nurbix_nurbs::fit::interpolate_surface(&pts, 5, 5, 3, 3)
            .ok()
            .map(|s| at(prim::surface_part(s, "sheet"), [185.0, 20.0, 0.0]));
        let cone = at(prim::cone_part(22.0, 40.0), [185.0, 20.0, 0.0]);
        let mut pairs = vec![(cube, pin, "Cube", "Pin"), (ring, ball, "Ring", "Ball")];
        if let Some(sheet) = sheet {
            pairs.push((cone, sheet, "Cone", "Sheet"));
        }
        for (a, b, na, nb) in pairs {
            self.add_intersections(&a, &b);
            for (part, name, color) in [(a, na, [0.62, 0.68, 0.78]), (b, nb, [0.85, 0.7, 0.5])] {
                let id = self.add(Geometry::Brep(Arc::new(part)), [0.0; 3]);
                if let Some(body) = self.bodies.iter_mut().find(|x| x.id == id) {
                    body.name = name.into();
                    body.color = color;
                }
            }
        }
        self.status = tf!(
            "{} intersection curves added to the picked curves",
            self.curves.len()
        );
        self.camera.target = Vec3::new(95.0, 20.0, 15.0);
        self.camera.dist = 330.0;
        self.camera.set_view(-65.0, 35.0);
    }

    /// Fills: a six-sided loop of lines going up and down, a pentagon of arcs, a domed disc.
    pub(super) fn demo_fill(&mut self) {
        use nurbix_nurbs::primitives::make_arc;
        let line =
            |a: Vec3, b: Vec3| NurbsCurve::new_bspline(1, vec![0.0, 0.0, 1.0, 1.0], &[a, b]).ok();
        let ring = |n: usize, r: f64, wave: f64| -> Vec<Vec3> {
            (0..n)
                .map(|i| {
                    let t = std::f64::consts::TAU * i as f64 / n as f64;
                    let z = if i % 2 == 0 { wave } else { -wave };
                    Vec3::new(r * t.cos(), r * t.sin(), z)
                })
                .collect()
        };
        let hex = ring(6, 20.0, 5.0);
        let sides: Vec<NurbsCurve> = (0..6)
            .filter_map(|i| line(hex[i], hex[(i + 1) % 6]))
            .collect();
        // a pentagon whose sides bow outwards: arcs through the corners
        let pent = ring(5, 18.0, 0.0);
        let bowed: Vec<NurbsCurve> = (0..5)
            .filter_map(|i| {
                let (a, b) = (pent[i], pent[(i + 1) % 5]);
                let mid = (a + b) * 0.5;
                let out = mid * (1.0 / mid.length());
                let chord = (b - a).length();
                // centre behind the chord: radius of the chord's length
                let c = mid - out * (chord * 0.75f64.sqrt());
                let x = (a - c) * (1.0 / chord);
                let y = Vec3::new(0.0, 0.0, 1.0).cross(x);
                make_arc(c, x, y, chord, 0.0, std::f64::consts::PI / 3.0).ok()
            })
            .collect();
        let circle = make_arc(
            Vec3::ZERO,
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
            15.0,
            0.0,
            std::f64::consts::TAU,
        )
        .ok();
        let sets: [(&[NurbsCurve], f64, [f64; 3], &str); 3] = [
            (&sides, 0.0, [0.0, 0.0, 0.0], "Fill six sides"),
            (&bowed, 0.0, [50.0, 0.0, 0.0], "Fill five arcs"),
            (circle.as_slice(), 0.3, [25.0, 45.0, 0.0], "Fill dome"),
        ];
        for (curves, bulge, at, name) in sets {
            if let Ok(part) = nurbix_brep::fill::fill(curves, bulge) {
                let id = self.add(Geometry::Brep(Arc::new(part)), at);
                if let Some(b) = self.bodies.iter_mut().find(|b| b.id == id) {
                    b.name = name.into();
                }
            }
        }
        self.camera.target = Vec3::new(25.0, 15.0, 0.0);
        self.camera.dist = 190.0;
        self.camera.set_view(-60.0, 40.0);
    }

    pub(super) fn demo_surfaces(&mut self) {
        let interp = |pts: Vec<Vec3>| nurbix_nurbs::fit::interpolate_curve(&pts, 3).unwrap();
        // skin: three wavy sections
        let wave = |y: f64, amp: f64| {
            interp(
                (0..=12)
                    .map(|i| {
                        let x = i as f64 * 2.5;
                        Vec3::new(x, y, amp * (x * 0.3).sin())
                    })
                    .collect(),
            )
        };
        self.curves = [wave(0.0, 2.0), wave(10.0, -3.0), wave(20.0, 4.0)]
            .into_iter()
            .map(PickedCurve::new)
            .collect();
        self.make_surface(Net::Skin);
        // Coons: four curved sides of a patch
        let off = Vec3::new(40.0, 0.0, 0.0);
        let side =
            |f: &dyn Fn(f64) -> Vec3| interp((0..=10).map(|i| f(i as f64 / 10.0) + off).collect());
        let s1 = side(&|t| Vec3::new(20.0 * t, 0.0, 4.0 * (t * std::f64::consts::PI).sin()));
        let s2 = side(&|t| Vec3::new(20.0, 20.0 * t, 3.0 * (t * std::f64::consts::PI).sin()));
        let s3 = side(&|t| Vec3::new(20.0 * (1.0 - t), 20.0, 0.0));
        let s4 = side(&|t| {
            Vec3::new(
                0.0,
                20.0 * (1.0 - t),
                -3.0 * (t * std::f64::consts::PI).sin(),
            )
        });
        self.curves = [s1, s2, s3, s4].into_iter().map(PickedCurve::new).collect();
        self.make_surface(Net::Coons);
        // Gordon: a 3 × 3 network on a bump
        let off = Vec3::new(80.0, 0.0, 0.0);
        let bump = |x: f64, y: f64| {
            Vec3::new(
                x,
                y,
                6.0 * (-((x - 10.0).powi(2) + (y - 10.0).powi(2)) / 40.0).exp(),
            ) + off
        };
        let mut net = Vec::new();
        for k in [0.0, 10.0, 20.0] {
            net.push(interp((0..=20).map(|i| bump(i as f64, k)).collect()));
            net.push(interp((0..=20).map(|i| bump(k, i as f64)).collect()));
        }
        self.curves = net.into_iter().map(PickedCurve::new).collect();
        self.make_surface(Net::Gordon);
        self.selected = None;
        self.fit_view();
    }
}
