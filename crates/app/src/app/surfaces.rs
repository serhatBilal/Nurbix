//! Surfaces from picked curves: edges collected with Shift+click in edge mode are skinned,
//! made into a Coons patch or a Gordon surface, and added as open surface bodies.

use super::NurbixApp;
use crate::i18n::{tf, tr};
use crate::model::{refresh_cache, Geometry};
use eframe::egui::{self, Color32, Pos2, Rect, Stroke};
use nurbix_brep::continuity::{
    blend, match_side, side_of, BlendSide, Continuity, ContinuityReport, FaceEdge,
};
use nurbix_brep::Part;
use nurbix_nurbs::construct::{coons, gordon, skin};
use nurbix_nurbs::{NurbsCurve, NurbsSurface, Vec3, Vec4};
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
        }
    }
}

fn report_text(r: &ContinuityReport) -> String {
    format!(
        "gap {:.1e}, angle {:.4}°, curvature {:.2}%",
        r.gap,
        r.angle_deg,
        r.curvature * 100.0
    )
}

/// A surface tool's window: which tool, its distance or thickness, and for trimming the
/// solid that cuts and which side is kept.
pub struct SurfaceTool {
    kind: ToolKind,
    value: f64,
    tool: Option<u64>,
    inside: bool,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum ToolKind {
    Offset,
    Thicken,
    Extend,
    Trim,
    /// A fill of the loop of the curves picked.
    Fill,
    /// The curves in which the selected body's faces meet another body's.
    Intersect,
}

#[derive(Clone, Copy, PartialEq)]
enum Kind {
    Skin,
    Coons,
    Gordon,
}

/// Size of the curves together (for tolerances).
fn extent(curves: &[NurbsCurve]) -> f64 {
    let (mut lo, mut hi) = (
        Vec3::new(f64::MAX, f64::MAX, f64::MAX),
        Vec3::new(f64::MIN, f64::MIN, f64::MIN),
    );
    for c in curves {
        for h in c.control_points() {
            let p = h.project();
            lo = Vec3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z));
            hi = Vec3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z));
        }
    }
    (hi - lo).length().max(1e-9)
}

/// Split a network into its two families: curves of one family meet every curve of the other
/// and none of their own.
fn families(curves: &[NurbsCurve], tol: f64) -> Result<(Vec<NurbsCurve>, Vec<NurbsCurve>), String> {
    let n = curves.len();
    let sample = |c: &NurbsCurve| -> Vec<Vec3> {
        let (a, b) = c.domain();
        (0..=200)
            .map(|i| c.point_at(a + (b - a) * i as f64 / 200.0))
            .collect()
    };
    let pts: Vec<Vec<Vec3>> = curves.iter().map(sample).collect();
    let meet = |i: usize, j: usize| {
        pts[i]
            .iter()
            .any(|p| pts[j].iter().any(|q| (*p - *q).length() < tol * 20.0))
    };
    let mut side: Vec<Option<bool>> = vec![None; n];
    side[0] = Some(false);
    let mut stack = vec![0];
    while let Some(i) = stack.pop() {
        for j in 0..n {
            if j != i && meet(i, j) {
                let want = !side[i].unwrap_or(false);
                match side[j] {
                    None => {
                        side[j] = Some(want);
                        stack.push(j);
                    }
                    Some(s) if s != want => {
                        return Err("curves of one family cross each other".into());
                    }
                    _ => {}
                }
            }
        }
    }
    if side.iter().any(Option::is_none) {
        return Err("some curves do not meet the network".into());
    }
    let pick = |s: bool| -> Vec<NurbsCurve> {
        (0..n)
            .filter(|&i| side[i] == Some(s))
            .map(|i| curves[i].clone())
            .collect()
    };
    Ok((pick(false), pick(true)))
}

fn build(kind: Kind, curves: &[NurbsCurve]) -> Result<NurbsSurface, String> {
    let tol = extent(curves) * 1e-4;
    match kind {
        Kind::Skin => skin(curves, 3).map_err(|e| e.to_string()),
        Kind::Coons => match curves {
            [a, b, c, d] => coons([a, b, c, d], tol).map_err(|e| e.to_string()),
            _ => Err("a Coons patch needs exactly four curves".into()),
        },
        Kind::Gordon => {
            let (us, vs) = families(curves, tol)?;
            gordon(&us, &vs, tol).map_err(|e| e.to_string())
        }
    }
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
        let ctrl: Vec<Vec4> = c
            .control_points()
            .iter()
            .map(|h| Vec4::from_point(wx.point(h.project()), h.w))
            .collect();
        match NurbsCurve::from_homogeneous(c.degree(), c.knots().to_vec(), ctrl) {
            Ok(c) => {
                let mut pc = PickedCurve::new(c);
                pc.source = Some((id, ei));
                self.curves.push(pc);
                self.status = tf!("{} curves picked", self.curves.len());
            }
            Err(e) => self.status = tf!("Curve not picked: {}", e),
        }
    }

    fn make_surface(&mut self, kind: Kind) {
        let curves: Vec<NurbsCurve> = self.curves.iter().map(|c| c.curve.clone()).collect();
        let name = match kind {
            Kind::Skin => "Skin",
            Kind::Coons => "Coons",
            Kind::Gordon => "Gordon",
        };
        match build(kind, &curves) {
            Ok(s) => {
                let before = self.bodies.clone();
                let part = nurbix_brep::primitives::surface_part(s, name);
                let id = self.add(Geometry::Brep(Arc::new(part)), [0.0; 3]);
                if let Some(b) = self.bodies.iter_mut().find(|b| b.id == id) {
                    b.name = format!("{name} {id}");
                }
                self.push_undo(before);
                self.curves.clear();
                self.status = tf!("{} surface made from {} curves", name, curves.len());
            }
            Err(e) => self.status = tf!("{} failed: {}", name, e),
        }
    }

    /// The Create ▸ Surface tools menu: each opens the tool's window for the selected body.
    fn surface_tools_menu(&mut self, ui: &mut egui::Ui) {
        ui.menu_button(tr("Surface tools"), |ui| {
            let body = self.selected.is_some();
            let edge = self.selected_edge.is_some();
            for (label, kind, ok, tip) in [
                (
                    "Offset surface…",
                    ToolKind::Offset,
                    body,
                    "the selected surface body's parallel at a distance, as a new body",
                ),
                (
                    "Thicken…",
                    ToolKind::Thicken,
                    body,
                    "the selected surface body made a solid of a thickness",
                ),
                (
                    "Extend at selected edge…",
                    ToolKind::Extend,
                    edge,
                    "the surface carried on past the edge picked (E), tangent to it",
                ),
                (
                    "Trim with body…",
                    ToolKind::Trim,
                    body,
                    "the selected surface body without what lies inside a solid (or only that)",
                ),
                (
                    "Intersection curves with body…",
                    ToolKind::Intersect,
                    body,
                    "the exact curves in which the selected body's faces meet another body's, added to the picked curves",
                ),
            ] {
                if ui
                    .add_enabled(ok, egui::Button::new(tr(label)))
                    .on_hover_text(tr(tip))
                    .on_disabled_hover_text(tr(
                        "select a surface body (an edge of it for Extend) first",
                    ))
                    .clicked()
                {
                    ui.close();
                    self.surface_tool = Some(SurfaceTool {
                        kind,
                        value: if kind == ToolKind::Extend { 5.0 } else { 1.0 },
                        tool: None,
                        inside: false,
                    });
                }
            }
        });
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
            ToolKind::Intersect => "Intersection curves",
        };
        let others: Vec<(u64, String)> = self
            .bodies
            .iter()
            .filter(|b| Some(b.id) != self.selected && b.visible)
            .filter(|b| self.cache.get(b.id).is_some_and(|c| c.part.is_some()))
            .map(|b| (b.id, b.name.clone()))
            .collect();
        let solids: Vec<(u64, String)> = self
            .bodies
            .iter()
            .filter(|b| Some(b.id) != self.selected && b.visible)
            .filter(|b| {
                self.cache
                    .get(b.id)
                    .and_then(|c| c.part.as_ref())
                    .is_some_and(|p| !crate::model::is_open(p))
            })
            .map(|b| (b.id, b.name.clone()))
            .collect();
        crate::ui::task_window(ctx, tr(title))
            .open(&mut open)
            .resizable(false)
            .show(ctx, |ui| {
                match d.kind {
                    ToolKind::Trim => {
                        let name = |id: Option<u64>| {
                            solids
                                .iter()
                                .find(|(i, _)| Some(*i) == id)
                                .map_or(tr("(pick a solid)").to_string(), |(_, n)| n.clone())
                        };
                        egui::ComboBox::from_label(tr("Cutting solid"))
                            .selected_text(name(d.tool))
                            .show_ui(ui, |ui| {
                                for (id, n) in &solids {
                                    ui.selectable_value(&mut d.tool, Some(*id), n);
                                }
                            });
                        ui.checkbox(&mut d.inside, tr("keep what lies inside it"));
                    }
                    ToolKind::Intersect => {
                        let name = |id: Option<u64>| {
                            others
                                .iter()
                                .find(|(i, _)| Some(*i) == id)
                                .map_or(tr("(pick a body)").to_string(), |(_, n)| n.clone())
                        };
                        egui::ComboBox::from_label(tr("Other body"))
                            .selected_text(name(d.tool))
                            .show_ui(ui, |ui| {
                                for (id, n) in &others {
                                    ui.selectable_value(&mut d.tool, Some(*id), n);
                                }
                            });
                        ui.weak(tr(
                            "Each curve lies on a face of both bodies; it joins the picked curves (Surface from curves).",
                        ));
                    }
                    ToolKind::Fill => {
                        ui.label(tf!("{} curves picked", self.curves.len()));
                        ui.horizontal(|ui| {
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
                        ui.horizontal(|ui| {
                            ui.label(tr(if d.kind == ToolKind::Thicken {
                                "Thickness"
                            } else {
                                "Distance"
                            }));
                            ui.add(egui::DragValue::new(&mut d.value).speed(0.05));
                        });
                        if d.kind != ToolKind::Extend {
                            ui.weak(tr("Negative goes to the other side of the surface."));
                        }
                    }
                }
                ui.horizontal(|ui| {
                    let ready = !matches!(d.kind, ToolKind::Trim | ToolKind::Intersect)
                        || d.tool.is_some();
                    if ui
                        .add_enabled(ready, egui::Button::new(tr("Apply")))
                        .clicked()
                    {
                        apply = true;
                    }
                });
            });
        if apply {
            self.apply_surface_tool(&d);
        }
        if open {
            self.surface_tool = Some(d);
        }
    }

    /// The part of body `id` as it stands in the world.
    fn world_part(&self, id: u64) -> Option<Part> {
        let b = self.bodies.iter().find(|b| b.id == id)?;
        let part = self.cache.get(id)?.part.clone()?;
        Some(part.transformed(&b.world_xform()))
    }

    /// Run the surface tool on the selected body (the body of the picked edge for Extend):
    /// its result is a new body, the body it was made from hidden, as one undo step.
    fn apply_surface_tool(&mut self, d: &SurfaceTool) {
        use nurbix_brep::surfacing;
        if d.kind == ToolKind::Fill {
            // of the curves picked: a body of its own
            let curves: Vec<NurbsCurve> = self.curves.iter().map(|c| c.curve.clone()).collect();
            match nurbix_brep::fill::fill(&curves, d.value) {
                Ok(part) => {
                    let before = self.bodies.clone();
                    let faces = part.faces.len();
                    let id = self.add(Geometry::Brep(Arc::new(part)), [0.0; 3]);
                    if let Some(b) = self.bodies.iter_mut().find(|b| b.id == id) {
                        b.name = format!("Fill {id}");
                    }
                    self.selected = Some(id);
                    self.push_undo(before);
                    self.curves.clear();
                    self.surface_tool = None;
                    self.upload_pending = true;
                    self.status = tf!("Fill made: {} patches", faces);
                }
                Err(e) => self.status = tf!("Surface tool: {}", e),
            }
            return;
        }
        crate::model::refresh_cache(&self.bodies, &mut self.cache);
        if d.kind == ToolKind::Intersect {
            let parts = self
                .selected
                .and_then(|id| self.world_part(id))
                .zip(d.tool.and_then(|id| self.world_part(id)));
            let Some((a, b)) = parts else {
                self.status = tr("Select a body with exact faces first").into();
                return;
            };
            let found = self.add_intersections(&a, &b);
            self.status = if found == 0 {
                tr("The bodies' faces do not cross").into()
            } else {
                self.surface_tool = None;
                tf!("{} intersection curves added to the picked curves", found)
            };
            return;
        }
        let source = match d.kind {
            ToolKind::Extend => self.selected_edge.map(|(id, _)| id),
            _ => self.selected,
        };
        let Some((id, part)) = source.and_then(|id| Some((id, self.world_part(id)?))) else {
            self.status = tr("Select a body with exact faces first").into();
            return;
        };
        let made: Result<(Part, &str), String> = match d.kind {
            ToolKind::Offset => surfacing::offset_part(&part, d.value)
                .map(|p| (p, "offset"))
                .map_err(|e| e.to_string()),
            ToolKind::Thicken => surfacing::thicken(&part, d.value)
                .map(|p| (p, "thickened"))
                .map_err(|e| e.to_string()),
            ToolKind::Extend => {
                let ei = self.selected_edge.map_or(0, |(_, ei)| ei);
                surfacing::extend(&part, ei, d.value)
                    .map(|p| (p, "extended"))
                    .map_err(|e| e.to_string())
            }
            ToolKind::Fill | ToolKind::Intersect => return,
            ToolKind::Trim => match d.tool.and_then(|t| self.world_part(t)) {
                Some(tool) => nurbix_brep::trim_by_solid(&part, &tool, d.inside)
                    .map(|p| (p, "trimmed"))
                    .map_err(|e| format!("{e:?}")),
                None => Err("no cutting solid".into()),
            },
        };
        match made {
            Ok((part, what)) => {
                let before = self.bodies.clone();
                let (name, color) = self
                    .bodies
                    .iter()
                    .find(|b| b.id == id)
                    .map_or((String::new(), [0.7; 3]), |b| (b.name.clone(), b.color));
                let new = self.add(Geometry::Brep(Arc::new(part)), [0.0; 3]);
                for b in &mut self.bodies {
                    if b.id == new {
                        b.name = format!("{name} {what}");
                        b.color = color;
                    } else if b.id == id && d.kind != ToolKind::Offset {
                        b.visible = false;
                    }
                }
                self.selected = Some(new);
                self.selected_edge = None;
                self.push_undo(before);
                self.upload_pending = true;
                self.status = tf!("{} made", format!("{name} {what}"));
                if d.kind != ToolKind::Offset {
                    self.surface_tool = None;
                }
            }
            Err(e) => self.status = tf!("Surface tool: {}", e),
        }
    }

    /// The Create ▸ Surface from curves menu.
    pub(super) fn surface_menu(&mut self, ui: &mut egui::Ui) {
        self.surface_tools_menu(ui);
        ui.menu_button(tr("Surface from curves"), |ui| {
            ui.label(tf!(
                "{} curves picked (Shift+click edges in edge mode, E)",
                self.curves.len()
            ));
            let n = self.curves.len();
            for (label, kind, ok) in [
                ("Skin through curves (in order)", Kind::Skin, n >= 2),
                ("Coons patch (4 boundary curves)", Kind::Coons, n == 4),
                ("Gordon surface (curve network)", Kind::Gordon, n >= 4),
            ] {
                if ui.add_enabled(ok, egui::Button::new(tr(label))).clicked() {
                    ui.close();
                    self.make_surface(kind);
                }
            }
            if ui
                .add_enabled(n >= 1, egui::Button::new(tr("Fill a loop of curves…")))
                .on_hover_text(tr(
                    "a surface filling the closed loop of the picked curves, whatever their number: a patch per corner, meeting in the middle",
                ))
                .clicked()
            {
                ui.close();
                self.surface_tool = Some(SurfaceTool {
                    kind: ToolKind::Fill,
                    value: 0.0,
                    tool: None,
                    inside: false,
                });
            }
            ui.separator();
            let sourced = self.curves.iter().all(|c| c.source.is_some());
            if ui
                .add_enabled(
                    n == 2 && sourced,
                    egui::Button::new(tr("Blend between 2 picked edges…")),
                )
                .clicked()
            {
                ui.close();
                self.continuity_dialog = Some(ContinuityDialog::new(false));
            }
            if ui
                .add_enabled(
                    n == 2 && sourced,
                    egui::Button::new(tr("Match 1st picked surface edge to the 2nd…")),
                )
                .clicked()
            {
                ui.close();
                self.continuity_dialog = Some(ContinuityDialog::new(true));
            }
            ui.separator();
            if ui
                .add_enabled(n > 0, egui::Button::new(tr("Clear picked curves")))
                .clicked()
            {
                self.curves.clear();
                ui.close();
            }
        });
    }

    /// The picked curves, numbered in picking order.
    pub(super) fn draw_curves(&self, ui: &egui::Ui, rect: Rect) {
        if self.curves.is_empty() {
            return;
        }
        let painter = ui.painter_at(rect);
        let proj = |v: Vec3| {
            self.camera
                .project(v, rect.width() as f64, rect.height() as f64)
                .map(|p| Pos2::new(rect.left() + p[0] as f32, rect.top() + p[1] as f32))
        };
        let col = Color32::from_rgb(240, 90, 220);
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

    /// A picked edge in world space: the body's part placed in the world and the edge there.
    fn world_edge(&self, id: u64, ei: usize) -> Option<(Part, Arc<nurbix_brep::Edge>)> {
        let b = self.bodies.iter().find(|b| b.id == id)?;
        let part = b.geom.part()?.transformed(&b.world_xform());
        let edge = part.edges().get(ei)?.clone();
        Some((part, edge))
    }

    /// The face along a picked edge that best suits `toward`: of the faces meeting there, the
    /// one whose outward direction across the edge points most towards it.
    fn face_edge(&self, id: u64, ei: usize, toward: Vec3) -> Option<FaceEdge> {
        let (part, edge) = self.world_edge(id, ei)?;
        FaceEdge::of(&part, &edge).into_iter().max_by(|a, b| {
            let score = |f: &FaceEdge| {
                let e = f.sample(0.5, &mut None);
                e.out.dot(toward - e.p)
            };
            score(a).total_cmp(&score(b))
        })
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
        let mid = |c: &PickedCurve| c.poly[c.poly.len() / 2];
        let (ma, mb) = (mid(&self.curves[0]), mid(&self.curves[1]));
        let (Some(fa), Some(fb)) = (self.face_edge(ia, ea, mb), self.face_edge(ib, eb, ma)) else {
            self.status = tr("The picked edges have no faces").into();
            return;
        };
        let size = (ma - mb).length().max(fa.length()).max(fb.length());
        let result = blend(
            BlendSide {
                edge: &fa,
                continuity: d.first,
                tension: d.tension_first,
            },
            BlendSide {
                edge: &fb,
                continuity: d.second,
                tension: d.tension_second,
            },
            size * 1e-6,
        );
        match result {
            Ok((s, [ra, rb])) => {
                let before = self.bodies.clone();
                let part = nurbix_brep::primitives::surface_part(s, "Blend");
                let id = self.add(Geometry::Brep(Arc::new(part)), [0.0; 3]);
                if let Some(b) = self.bodies.iter_mut().find(|b| b.id == id) {
                    b.name = tf!("Blend {}", id);
                }
                self.push_undo(before);
                self.curves.clear();
                self.status = tf!(
                    "Blend {}/{}: edge 1 {}; edge 2 {}",
                    format!("{:?}", d.first),
                    format!("{:?}", d.second),
                    report_text(&ra),
                    report_text(&rb)
                );
            }
            Err(e) => self.status = tf!("Blend failed: {}", e),
        }
    }

    fn apply_match(&mut self, d: ContinuityDialog, (ia, ea): (u64, usize), (ib, eb): (u64, usize)) {
        let Some((part, edge)) = self.world_edge(ia, ea) else {
            return;
        };
        let face = match &part.faces[..] {
            [f] => f,
            _ => {
                self.status = tr("Only a single-face surface body can be matched").into();
                return;
            }
        };
        let nurbix_brep::Surface::Nurbs(patch) = &face.surface else {
            self.status = tr("Only a B-spline surface can be matched").into();
            return;
        };
        let s = patch.inner().clone();
        let size = part
            .bounds()
            .map_or(1.0, |(lo, hi)| (hi - lo).length())
            .max(1e-9);
        let Some(side) = side_of(&s, &edge, size * 1e-6) else {
            self.status = tr("The first edge is not a side of the surface").into();
            return;
        };
        let ((u0, u1), (v0, v1)) = (s.domain_u(), s.domain_v());
        let inside = s.point_at(0.5 * (u0 + u1), 0.5 * (v0 + v1));
        let Some(target) = self.face_edge(ib, eb, inside) else {
            self.status = tr("The second edge has no face").into();
            return;
        };
        match match_side(&s, side, &target, d.first, d.keep_far, size * 1e-6) {
            Ok((m, rep)) => {
                let Some(idx) = self.bodies.iter().position(|b| b.id == ia) else {
                    return;
                };
                let before = self.bodies.clone();
                let back = self.bodies[idx].world_xform().inverse();
                let mut matched = nurbix_brep::primitives::surface_part(m, &part.name);
                matched.color = part.color;
                let local = matched.transformed(&back);
                let b = &mut self.bodies[idx];
                b.geom = Geometry::Brep(Arc::new(local));
                b.rev += 1;
                self.push_undo(before);
                self.upload_pending = true;
                self.curves.clear();
                self.status = tf!(
                    "Matched {}: {}",
                    format!("{:?}", d.first),
                    report_text(&rep)
                );
            }
            Err(e) => self.status = tf!("Match failed: {}", e),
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
        crate::ui::task_window(ctx, tr(title))
            .collapsible(false)
            .resizable(false)
            .show(ctx, |ui| {
                let pick = |ui: &mut egui::Ui, label: &str, c: &mut Continuity| {
                    ui.horizontal(|ui| {
                        ui.label(tr(label));
                        for (name, v) in [
                            ("G0", Continuity::G0),
                            ("G1", Continuity::G1),
                            ("G2", Continuity::G2),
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
                    ui.horizontal(|ui| {
                        ui.label(tr("Tension 1"));
                        ui.add(
                            egui::DragValue::new(&mut d.tension_first)
                                .speed(0.02)
                                .range(0.05..=5.0),
                        );
                    });
                    pick(ui, "At edge 2", &mut d.second);
                    ui.horizontal(|ui| {
                        ui.label(tr("Tension 2"));
                        ui.add(
                            egui::DragValue::new(&mut d.tension_second)
                                .speed(0.02)
                                .range(0.05..=5.0),
                        );
                    });
                }
                ui.horizontal(|ui| {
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
    fn edge_nearest(&self, id: u64, p: Vec3) -> Option<usize> {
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
        };
        self.apply_surface_tool(&tool);
        self.surface_tool = Some(tool);
        let _ = base;
        self.camera.target = Vec3::new(45.0, 45.0, 0.0);
        self.camera.dist = 230.0;
        self.camera.set_view(-60.0, 40.0);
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
        self.make_surface(Kind::Skin);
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
        self.make_surface(Kind::Coons);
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
        self.make_surface(Kind::Gordon);
        self.selected = None;
        self.fit_view();
    }
}
