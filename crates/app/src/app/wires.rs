//! Create ▸ Curves in space: splines through points, curves laid onto a body, the curves in
//! which two bodies meet, the curve seen from two sides, lines of a face; and surfaces drawn
//! out of curves. All are bodies of their own that follow what they are made from.

use super::palette::Cmd;
use super::NurbixApp;
use crate::derived::{Curve, Make, Source, Wires};
use crate::i18n::{tf, tr};
use crate::model::{FaceRef, Geometry};
use eframe::egui;
use nurbix_brep::{wire, EdgeRef, Part, Xform};
use nurbix_nurbs::Vec3;
use std::sync::Arc;

/// The ways a direction is chosen, and the direction of each.
const WAYS: [(&str, Option<[f64; 3]>); 4] = [
    ("square to the curves' plane", None),
    ("X", Some([1.0, 0.0, 0.0])),
    ("Y", Some([0.0, 1.0, 0.0])),
    ("Z", Some([0.0, 0.0, 1.0])),
];

#[derive(Clone, Copy, PartialEq, Eq)]
enum Kind {
    Points,
    Project,
    Intersect,
    Combine,
    Iso,
    Sheet,
}

/// The window of a curve tool.
#[derive(Clone)]
pub struct WireTool {
    kind: Kind,
    points: Vec<[f64; 3]>,
    closed: bool,
    ends: [Option<[f64; 3]>; 2],
    dir: Option<[f64; 3]>,
    all: bool,
    other: Option<u64>,
    along_u: bool,
    at: f64,
    reach: [f64; 2],
    /// Closed flat curves make a solid.
    solid: bool,
    /// The spline changed.
    edit: Option<u64>,
}

impl WireTool {
    fn new(kind: Kind) -> WireTool {
        WireTool {
            kind,
            points: Vec::new(),
            closed: false,
            ends: [None; 2],
            dir: None,
            all: false,
            other: None,
            along_u: true,
            at: 0.5,
            reach: [0.0, 10.0],
            solid: true,
            edit: None,
        }
    }

    pub(super) fn takes_points(&self) -> bool {
        self.kind == Kind::Points
    }

    /// The spline as it would be, to draw.
    pub(super) fn preview(&self) -> Vec<Vec3> {
        let pts: Vec<Vec3> = self
            .points
            .iter()
            .map(|p| Vec3::new(p[0], p[1], p[2]))
            .collect();
        let ends = self.ends.map(|e| e.map(|d| Vec3::new(d[0], d[1], d[2])));
        if pts.len() < 2 {
            return Vec::new();
        }
        wire::through(&pts, self.closed, ends)
            .map(|e| {
                let (a, b) = e.range();
                (0..=128)
                    .map(|k| e.curve.point(a + (b - a) * k as f64 / 128.0))
                    .collect()
            })
            .unwrap_or_default()
    }

    pub(super) fn points(&self) -> impl Iterator<Item = Vec3> + '_ {
        self.points.iter().map(|p| Vec3::new(p[0], p[1], p[2]))
    }
}

/// A direction as three numbers, or none: whether it was changed.
fn dir_row(ui: &mut egui::Ui, label: &str, dir: &mut Option<[f64; 3]>) -> bool {
    let before = *dir;
    ui.horizontal(|ui| {
        let mut on = dir.is_some();
        if ui.checkbox(&mut on, tr(label)).changed() {
            *dir = on.then_some([1.0, 0.0, 0.0]);
        }
        for v in dir.iter_mut().flatten() {
            ui.add(egui::DragValue::new(v).speed(0.02));
        }
    });
    before != *dir
}

/// The choice of a direction: whether it was changed.
pub(super) fn way_combo(ui: &mut egui::Ui, id: &str, dir: &mut Option<[f64; 3]>) -> bool {
    let before = *dir;
    let name = WAYS
        .iter()
        .find(|(_, d)| d == dir)
        .map_or("another", |w| w.0);
    egui::ComboBox::from_id_salt(id)
        .selected_text(tr(name))
        .show_ui(ui, |ui| {
            for (name, d) in WAYS {
                ui.selectable_value(dir, d, tr(name));
            }
        });
    before != *dir
}

impl NurbixApp {
    pub(super) fn wire_cmd(&mut self, c: Cmd) {
        let mut d = WireTool::new(match c {
            Cmd::CurvePoints => Kind::Points,
            Cmd::CurveProject => Kind::Project,
            Cmd::SurfIntersect => Kind::Intersect,
            Cmd::CurveCombine => Kind::Combine,
            Cmd::CurveIso => Kind::Iso,
            _ => Kind::Sheet,
        });
        // the second of two bodies picked is the other
        d.other = self
            .picked_bodies()
            .into_iter()
            .find(|id| Some(*id) != self.selected);
        self.wire_tool = Some(d);
    }

    fn picked_edges_of_curves(&self) -> Vec<Arc<nurbix_brep::Edge>> {
        let edge = |c: &nurbix_nurbs::NurbsCurve| {
            let (a, b) = c.domain();
            let (p, q) = (c.point_at(a), c.point_at(b));
            let curve = nurbix_brep::Curve::Nurbs(Arc::new(c.clone()));
            Arc::new(nurbix_brep::Edge::spanning(curve, p, q, a, b))
        };
        self.curves.iter().map(|c| edge(&c.curve)).collect()
    }

    /// Opens the window on the spline `id`, to change its points.
    fn change_spline(&mut self, id: u64) {
        let Some(b) = self.bodies.iter().find(|b| b.id == id) else {
            return;
        };
        let Geometry::Linked {
            make:
                Make::Wires(Wires::Through {
                    points,
                    closed,
                    ends,
                }),
            ..
        } = &b.geom
        else {
            return;
        };
        let wx = b.world_xform();
        let out = |v: Vec3| [v.x, v.y, v.z];
        let vec = |p: [f64; 3]| Vec3::new(p[0], p[1], p[2]);
        self.wire_tool = Some(WireTool {
            points: points.iter().map(|p| out(wx.point(vec(*p)))).collect(),
            closed: *closed,
            ends: ends.map(|e| e.map(|d| out(wx.dir(vec(d))))),
            edit: Some(id),
            ..WireTool::new(Kind::Points)
        });
    }

    /// A point clicked in the view goes to the spline being made.
    pub(super) fn wire_point(&mut self, at: Option<Vec3>) {
        let Some(d) = self.wire_tool.as_mut() else {
            return;
        };
        match at {
            Some(p) => d.points.push([p.x, p.y, p.z]),
            None => self.status = tr("Click a corner, an edge or a face for the next point").into(),
        }
    }

    pub(super) fn wire_ui(&mut self, ctx: &egui::Context) {
        if let Some(id) = self.wire_wanted.take() {
            self.change_spline(id);
        }
        let Some(mut d) = self.wire_tool.take() else {
            return;
        };
        let (mut open, mut apply) = (true, false);
        let title = match d.kind {
            Kind::Points => "Spline through points",
            Kind::Project => "Project curves",
            Kind::Intersect => "Intersection curves",
            Kind::Combine => "Combined curve",
            Kind::Iso => "Face curve",
            Kind::Sheet => "Extrude curves",
        };
        let wires_only = d.kind == Kind::Combine;
        let part_of = |id: u64| self.cache.get(id).and_then(|c| c.part.as_ref());
        let others: Vec<(u64, String)> = self
            .bodies
            .iter()
            .filter(|b| Some(b.id) != self.selected && b.visible)
            .filter(|b| part_of(b.id).is_some_and(|p| p.is_wire() == wires_only))
            .map(|b| (b.id, b.name.clone()))
            .collect();
        let own = self
            .selected
            .and_then(|id| self.bodies.iter().find(|b| b.id == id))
            .map(|b| b.name.clone());
        // (with none picked, all the curves of the body selected)
        let whole = match (d.kind, self.curves.len()) {
            (Kind::Sheet, 0) => self.selected.and_then(part_of).filter(|p| p.is_wire()),
            _ => None,
        };
        let picked = whole.map_or(self.curves.len(), |p| p.wires.len());
        let encloses = d.kind == Kind::Sheet
            && match whole {
                Some(p) => wire::encloses(&p.wires),
                None => wire::encloses(&self.picked_edges_of_curves()),
            };
        let face = self.selected_face.is_some();
        let own_fits = self
            .selected
            .and_then(part_of)
            .is_some_and(|p| p.is_wire() == wires_only);
        let ready = match d.kind {
            Kind::Points => d.points.len() >= if d.closed { 3 } else { 2 },
            Kind::Project => picked > 0 && own_fits,
            Kind::Intersect | Kind::Combine => own_fits && d.other.is_some(),
            Kind::Iso => face,
            Kind::Sheet => picked > 0,
        };
        crate::ui::task_window(tr(title))
            .open(&mut open)
            .show(ctx, |ui| {
                let own_row = |ui: &mut egui::Ui, label: &str| {
                    let name = own.clone().unwrap_or_else(|| tr("(select a body)").into());
                    ui.label(format!("{}: {name}", tr(label)));
                };
                let other_combo = |ui: &mut egui::Ui, other: &mut Option<u64>, label: &str| {
                    let name = others
                        .iter()
                        .find(|(i, _)| Some(*i) == *other)
                        .map_or(tr("(pick a body)").to_string(), |(_, n)| n.clone());
                    egui::ComboBox::from_label(tr(label))
                        .selected_text(name)
                        .show_ui(ui, |ui| {
                            for (id, n) in &others {
                                ui.selectable_value(other, Some(*id), n);
                            }
                        });
                };
                match d.kind {
                    Kind::Points => {
                        points_rows(ui, &mut d.points);
                        ui.checkbox(&mut d.closed, tr("Closed"));
                        if !d.closed {
                            dir_row(ui, "Direction at the start", &mut d.ends[0]);
                            dir_row(ui, "Direction at the end", &mut d.ends[1]);
                        }
                        ui.weak(tr(
                            "Click corners, edges or faces in the view for more points, or type them.",
                        ));
                    }
                    Kind::Project => {
                        ui.label(tf!("{} curves picked", picked));
                        own_row(ui, "Onto");
                        ui.horizontal(|ui| {
                            ui.label(tr("Direction"));
                            way_combo(ui, "wire-way", &mut d.dir);
                        });
                        ui.checkbox(&mut d.all, tr("Every face along the way"))
                            .on_hover_text(tr("else only the first face each curve comes to"));
                    }
                    Kind::Intersect => {
                        own_row(ui, "Body");
                        other_combo(ui, &mut d.other, "Other body");
                    }
                    Kind::Combine => {
                        own_row(ui, "Curves");
                        other_combo(ui, &mut d.other, "Seen from the other side");
                        ui.weak(tr(
                            "The curve that looks like the first from its side and like the second from its own.",
                        ));
                    }
                    Kind::Iso => {
                        ui.horizontal(|ui| {
                            ui.radio_value(&mut d.along_u, true, tr("Along U"));
                            ui.radio_value(&mut d.along_u, false, tr("Along V"));
                        });
                        ui.horizontal(|ui| {
                            ui.label(tr("Share across"));
                            let drag = egui::DragValue::new(&mut d.at).speed(0.005);
                            ui.add(drag.range(0.0..=1.0));
                        });
                        if !face {
                            ui.weak(tr("Pick a face (F2) first."));
                        }
                    }
                    Kind::Sheet => {
                        ui.label(match whole {
                            Some(_) => tf!("Curves of the selected body: {}", picked),
                            None => tf!("{} curves picked", picked),
                        });
                        ui.horizontal(|ui| {
                            ui.label(tr("Direction"));
                            way_combo(ui, "wire-way", &mut d.dir);
                        });
                        for (v, name) in d.reach.iter_mut().zip(["From", "To"]) {
                            ui.horizontal(|ui| {
                                ui.label(tr(name));
                                ui.add(crate::units::len(v).speed(0.1));
                            });
                        }
                        ui.add_enabled_ui(encloses, |ui| {
                            let mut on = d.solid && encloses;
                            let text = tr("Solid, from what the curves enclose");
                            if ui.checkbox(&mut on, text).changed() {
                                d.solid = on;
                            }
                        });
                    }
                }
                if matches!(d.kind, Kind::Project | Kind::Sheet) && picked == 0 {
                    ui.weak(tr("Shift+click edges or curves in edge mode (E) to pick them."));
                }
                let text = tr(if d.edit.is_some() { "Apply" } else { "Make" });
                if ui.add_enabled(ready, egui::Button::new(text)).clicked() {
                    apply = true;
                }
            });
        if apply {
            self.when_built(move |app| app.apply_wire(d));
        } else if open {
            self.wire_tool = Some(d);
        }
    }

    /// Makes what the window asks for; it opens again where that cannot be made.
    fn apply_wire(&mut self, d: WireTool) {
        let source = |app: &NurbixApp, id: Option<u64>| {
            let b = app.bodies.iter().find(|b| Some(b.id) == id)?;
            Some(Source::new(b, Xform::IDENTITY))
        };
        let own = source(self, self.selected);
        let other = source(self, d.other);
        let made: Option<(Vec<Source>, Make)> = match d.kind {
            Kind::Points => {
                if let Some(id) = d.edit {
                    self.spline_changed(id, d);
                    return;
                }
                let make = Wires::Through {
                    points: d.points.clone(),
                    closed: d.closed,
                    ends: d.ends,
                };
                Some((Vec::new(), Make::Wires(make)))
            }
            Kind::Project => own.map(|own| {
                let (mut from, curves) = self.picked_sources();
                let onto = match from.iter().position(|s| s.body == own.body) {
                    Some(k) => k,
                    None => {
                        from.push(own);
                        from.len() - 1
                    }
                };
                let (dir, all) = (d.dir, d.all);
                let make = Wires::Project {
                    curves,
                    onto,
                    dir,
                    all,
                };
                (from, Make::Wires(make))
            }),
            Kind::Intersect => own
                .zip(other)
                .map(|(a, b)| (vec![a, b], Make::Wires(Wires::Intersect))),
            Kind::Combine => own
                .zip(other)
                .map(|(a, b)| (vec![a, b], Make::Wires(Wires::Combine))),
            Kind::Iso => self.selected_face.and_then(|(id, f)| {
                let make = Wires::Iso {
                    face: FaceRef::of(&self.world_part(id)?, f)?,
                    along_u: d.along_u,
                    at: d.at,
                };
                Some((vec![source(self, Some(id))?], Make::Wires(make)))
            }),
            Kind::Sheet => {
                let (mut from, mut curves) = self.picked_sources();
                let mut solid = d.solid && wire::encloses(&self.picked_edges_of_curves());
                let part = self.selected.and_then(|id| self.world_part(id));
                if let (true, Some(part), Some(own)) = (curves.is_empty(), part, own) {
                    let edge = |k| Curve::Edge {
                        from: 0,
                        edge: EdgeRef::of(&part, k),
                    };
                    curves = (0..part.wires.len()).map(edge).collect();
                    solid = d.solid && wire::encloses(&part.wires);
                    from = vec![own];
                }
                let make = Make::Sheet {
                    curves,
                    dir: d.dir,
                    from: d.reach[0],
                    to: d.reach[1],
                    solid,
                };
                Some((from, make))
            }
        };
        let Some((from, make)) = made else {
            self.status = tr("Select a body with exact faces first").into();
            self.wire_tool = Some(d);
            return;
        };
        let name = tr(make.label());
        let clears = matches!(d.kind, Kind::Project | Kind::Sheet);
        let reads: Vec<u64> = from.iter().filter_map(|s| s.body).collect();
        self.run_task(name.into(), &reads, move || {
            let made = make.part(&from);
            Box::new(move |app| match made {
                Ok(part) => {
                    let before = app.bodies.clone();
                    let id = app.add(Geometry::Linked { from, make }, [0.0; 3]);
                    app.rename(id, format!("{name} {id}"));
                    app.selected = Some(id);
                    app.selected_face = None;
                    if clears {
                        app.curves.clear();
                    }
                    app.push_undo(before);
                    app.upload_pending = true;
                    app.status = said(name, &part);
                }
                Err(e) => {
                    app.status = format!("{name}: {}", crate::i18n::tr_said(&e));
                    app.wire_tool = Some(d);
                }
            })
        });
    }

    fn spline_changed(&mut self, id: u64, d: WireTool) {
        let Some(b) = self.bodies.iter().find(|b| b.id == id) else {
            return;
        };
        let back = b.world_xform().inverse();
        let vec = |p: [f64; 3]| Vec3::new(p[0], p[1], p[2]);
        let out = |v: Vec3| [v.x, v.y, v.z];
        let make = Make::Wires(Wires::Through {
            points: d.points.iter().map(|p| out(back.point(vec(*p)))).collect(),
            closed: d.closed,
            ends: d.ends.map(|e| e.map(|x| out(back.dir(vec(x))))),
        });
        match make.part(&[]) {
            Ok(part) => {
                let before = self.bodies.clone();
                let rev = self.rev();
                self.status = said(tr(make.label()), &part);
                if let Some(b) = self.bodies.iter_mut().find(|b| b.id == id) {
                    let from = Vec::new();
                    (b.geom, b.rev) = (Geometry::Linked { from, make }, rev);
                }
                self.push_undo(before);
                self.upload_pending = true;
            }
            Err(e) => {
                self.status = format!("{}: {}", tr(make.label()), crate::i18n::tr_said(&e));
                self.wire_tool = Some(d);
            }
        }
    }
}

/// What was made, with how long the curves are.
fn said(name: &str, part: &Part) -> String {
    if !part.is_wire() {
        return tf!("{} made", name);
    }
    let long = wire::length(&part.wires);
    tf!(
        "{} made: {} curves, {} long",
        name,
        part.wires.len(),
        crate::units::length(long)
    )
}

/// The points of a spline, a row each.
pub(super) fn points_rows(ui: &mut egui::Ui, points: &mut Vec<[f64; 3]>) {
    let (mut away, mut up) = (None, None);
    egui::ScrollArea::vertical()
        .max_height(220.0)
        .show(ui, |ui| {
            for (i, p) in points.iter_mut().enumerate() {
                ui.horizontal(|ui| {
                    ui.label(format!("{}.", i + 1));
                    for v in p.iter_mut() {
                        ui.add(crate::units::len(v).speed(0.1));
                    }
                    if ui
                        .add_enabled(i > 0, egui::Button::new("↑").small())
                        .on_hover_text(tr("One place earlier"))
                        .clicked()
                    {
                        up = Some(i);
                    }
                    if ui.small_button("×").on_hover_text(tr("Remove")).clicked() {
                        away = Some(i);
                    }
                });
            }
        });
    if let Some(i) = up {
        points.swap(i, i - 1);
    }
    if let Some(i) = away {
        points.remove(i);
    }
    if ui.button(tr("Add a point")).clicked() {
        // on from the last, the way the last two go
        points.push(match points[..] {
            [.., a, b] => [0, 1, 2].map(|k| 2.0 * b[k] - a[k]),
            [a] => [a[0] + 10.0, a[1], a[2]],
            [] => [0.0; 3],
        });
    }
}
