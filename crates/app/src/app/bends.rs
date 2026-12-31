//! The windows of what is bent on a sheet that is there: a wall on its edges, a bend or a step
//! along a line across a wall, tabs with the slots they go through (see `nurbix_brep::bending`
//! and `nurbix_brep::tabs`). What comes out is drawn over the sheet while its values change.

use super::NurbixApp;
use crate::derived::Source;
use crate::i18n::{tf, tr, tr_said};
use crate::model::{refresh_cache, FaceEdit, FaceRef, Geometry};
use eframe::egui::{self, Color32, Pos2, Rect, Stroke};
use nurbix_brep::bending::{bend, edge_walls, wall_reach, Bent, EdgeWall, Lies};
use nurbix_brep::tabs::{slots, tabs, Tabs};
use nurbix_brep::{EdgeRef, Part, Xform};
use nurbix_nurbs::Vec3;
use std::sync::Arc;

/// Parts with more faces than this are not tried at every change.
const LIVE: usize = 400;

/// What the window makes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Kind {
    Wall,
    Bend,
    Tabs,
}

/// Everything the window can say; what it makes is told by its kind.
#[derive(Clone, Debug, PartialEq)]
struct Asked {
    wall: EdgeWall,
    bent: Bent,
    tabs: Tabs,
    /// The body the tabs go through, and how much wider its slots are all round.
    into: Option<u64>,
    room: f64,
}

pub(super) struct BendDialog {
    kind: Kind,
    body: u64,
    part: Arc<Part>,
    edges: Vec<usize>,
    /// How thick the sheet is there.
    thick: f64,
    step: Option<Vec<u32>>,
    to_world: Xform,
    asked: Asked,
    tried: Option<Asked>,
    /// The lines of what came out, in the world, or why nothing did.
    lines: Result<Vec<Vec<Vec3>>, String>,
}

/// The inside radius the sheet was bent with last, when its history tells.
fn radius_of(g: &Geometry) -> Option<f64> {
    match g {
        Geometry::SheetMetal(s) => Some(s.radius),
        Geometry::FaceEdit { base, edit } => match edit {
            FaceEdit::ToSheet { how, .. } => Some(how.radius),
            FaceEdit::EdgeWalls { how, .. } => Some(how.radius),
            FaceEdit::Bent { how, .. } => Some(how.radius),
            _ => radius_of(&base.geom),
        },
        Geometry::Linked {
            make: crate::derived::Make::LoftedSheet { how, .. },
            ..
        } => Some(how.radius),
        Geometry::Boolean { a, .. } => radius_of(&a.geom),
        Geometry::Fillet { base, .. } => radius_of(&base.geom),
        _ => None,
    }
}

/// The lines of a part's edges, placed by `x`.
pub(super) fn lines_of(p: &Part, x: &Xform) -> Vec<Vec<Vec3>> {
    let size = p.bounds().map_or(1.0, |(a, b)| (b - a).length());
    let line = |e: &Arc<nurbix_brep::Edge>| {
        let pts = e.polyline(1e-3 * size);
        pts.into_iter().map(|q| x.point(q)).collect()
    };
    p.edges().iter().map(line).collect()
}

impl BendDialog {
    fn made(&self) -> Result<Part, String> {
        let first = *self.edges.first().ok_or("an edge is no longer found")?;
        match self.kind {
            Kind::Wall => {
                edge_walls(&self.part, &self.edges, &self.asked.wall).map_err(|e| e.to_string())
            }
            Kind::Bend => bend(&self.part, first, &self.asked.bent).map_err(|e| e.to_string()),
            Kind::Tabs => tabs(&self.part, first, &self.asked.tabs).map_err(|e| e.to_string()),
        }
    }

    /// For the pictures: a step, or tabs through the body `into`.
    pub(super) fn show(&mut self, step: bool, into: Option<u64>) {
        if step {
            (self.asked.bent.jog, self.asked.bent.away) = (Some(12.0), 60.0);
        }
        (self.asked.into, self.asked.tabs.count) = (into, 3);
    }

    fn edit(&self) -> Option<FaceEdit> {
        let edge = |e: &usize| EdgeRef::of(&self.part, *e);
        Some(match self.kind {
            Kind::Wall => FaceEdit::EdgeWalls {
                edges: self.edges.iter().map(edge).collect(),
                how: self.asked.wall.clone(),
            },
            Kind::Bend => FaceEdit::Bent {
                edge: edge(self.edges.first()?),
                how: self.asked.bent.clone(),
            },
            Kind::Tabs => FaceEdit::Tabs {
                edge: edge(self.edges.first()?),
                how: self.asked.tabs,
            },
        })
    }
}

impl NurbixApp {
    /// Opens the window on the edges picked.
    pub(super) fn open_bends(&mut self, kind: Kind) {
        refresh_cache(&self.bodies, &mut self.cache);
        let Some((id, mut edges)) = self.picked_edges() else {
            self.status = tr("Click a straight edge of the sheet first").into();
            return;
        };
        if kind != Kind::Wall {
            // (the one picked last)
            edges = edges.last().copied().into_iter().collect();
        }
        let (Some(part), Some(body)) = (self.part_of(id), self.bodies.iter().find(|b| b.id == id))
        else {
            self.status = tr("This body has no B-Rep faces").into();
            return;
        };
        let reach = edges.first().and_then(|e| wall_reach(&part, *e));
        let Some((t, deep)) = reach else {
            self.status = tr_said("pick a straight edge of a flat wall of the sheet");
            return;
        };
        let round = |v: f64| (v * 2.0).round() / 2.0;
        let r = radius_of(&body.geom).unwrap_or((1.5 * t).max(0.2));
        let asked = Asked {
            wall: EdgeWall {
                radius: r,
                length: round(8.0 * t).max(5.0 * t),
                relief: t,
                ..EdgeWall::default()
            },
            bent: Bent {
                radius: r,
                away: round(0.4 * deep).max(0.0),
                rule: crate::flat::own_rule(&body.geom).unwrap_or_default(),
                ..Bent::default()
            },
            tabs: Tabs {
                width: round(6.0 * t).max(4.0 * t),
                length: 2.0 * t,
                margin: round(4.0 * t),
                ..Tabs::default()
            },
            into: None,
            room: 0.1,
        };
        self.bends = Some(BendDialog {
            kind,
            body: id,
            edges,
            thick: t,
            step: None,
            to_world: body.world_xform(),
            part,
            asked,
            tried: None,
            lines: Ok(Vec::new()),
        });
    }

    /// Opens it again on the step at `at` of the body's history.
    pub(super) fn open_bends_of(&mut self, id: u64, at: Vec<u32>) {
        let Some(b) = self.bodies.iter().find(|b| b.id == id) else {
            return;
        };
        let Some(Geometry::FaceEdit { base, edit }) = crate::params::node_at(&b.geom, &at) else {
            return;
        };
        let mut asked = Asked {
            wall: EdgeWall::default(),
            bent: Bent::default(),
            tabs: Tabs::default(),
            into: None,
            room: 0.1,
        };
        let (kind, refs) = match edit {
            FaceEdit::EdgeWalls { edges, how } => {
                asked.wall = how.clone();
                (Kind::Wall, edges.clone())
            }
            FaceEdit::Bent { edge, how } => {
                asked.bent = how.clone();
                (Kind::Bend, vec![*edge])
            }
            FaceEdit::Tabs { edge, how } => {
                asked.tabs = *how;
                (Kind::Tabs, vec![*edge])
            }
            _ => return,
        };
        let place = crate::pattern::place_of(&b.geom, at[0]);
        let to_world = place.then(&b.world_xform());
        let made = crate::model::evaluated(base).and_then(|part| {
            let part = Arc::new(part.transformed(&base.xf));
            let edges: Option<Vec<usize>> = refs.iter().map(|e| e.resolve(&part)).collect();
            let edges = edges?;
            let (thick, _) = wall_reach(&part, *edges.first()?)?;
            Some(BendDialog {
                kind,
                body: id,
                edges,
                thick,
                step: Some(at),
                to_world,
                part,
                asked,
                tried: None,
                lines: Ok(Vec::new()),
            })
        });
        match made {
            Some(d) => self.bends = Some(d),
            None => self.status = tr_said("an edge is no longer found"),
        }
    }

    /// The other body with the slots the tabs `made` need.
    fn slotted(&self, d: &BendDialog, made: &Part, into: u64) -> Result<(usize, Part), String> {
        let b = (self.bodies.iter().find(|b| b.id == into)).ok_or("the body is gone")?;
        let part = self.part_of(into).ok_or("this body has no exact faces")?;
        let tool = made.transformed(&d.to_world.then(&b.world_xform().inverse()));
        // the largest face the tabs go through
        let size = |f: usize| {
            let (mut lo, mut hi) = (
                Vec3::new(1.0, 1.0, 1.0) * f64::MAX,
                Vec3::new(1.0, 1.0, 1.0) * f64::MIN,
            );
            for p in part.faces[f].loops.iter().flat_map(|l| l.polyline(1.0)) {
                lo = Vec3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z));
                hi = Vec3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z));
            }
            (hi - lo).length()
        };
        let mut faces: Vec<usize> = (0..part.faces.len())
            .filter(|f| {
                let plain = part.faces[*f].surface.plain();
                plain.is_some_and(|(s, _)| matches!(*s, nurbix_brep::Surface::Plane(_)))
            })
            .collect();
        faces.sort_by(|a, b| size(*b).total_cmp(&size(*a)));
        let mut last = "nothing of the other part goes into this wall".to_string();
        for f in faces.into_iter().take(12) {
            match slots(&part, f, &tool, d.asked.room) {
                Ok(p) => return Ok((f, p)),
                Err(e) => last = e.to_string(),
            }
        }
        Err(last)
    }

    /// Makes what is asked for now, once.
    fn try_bends(&self, d: &mut BendDialog) {
        if d.tried.as_ref() == Some(&d.asked) || d.part.faces.len() > LIVE {
            return;
        }
        d.lines = d.made().and_then(|p| {
            let mut lines = lines_of(&p, &d.to_world);
            if let Some(into) = d.asked.into.filter(|_| d.kind == Kind::Tabs) {
                let (_, cut) = self.slotted(d, &p, into)?;
                if let Some(b) = self.bodies.iter().find(|b| b.id == into) {
                    lines.extend(lines_of(&cut, &b.world_xform()));
                }
            }
            Ok(lines)
        });
        d.tried = Some(d.asked.clone());
    }

    pub(super) fn bends_ui(&mut self, ctx: &egui::Context) {
        let Some(mut d) = self.bends.take() else {
            return;
        };
        if !self.bodies.iter().any(|b| b.id == d.body) {
            return;
        }
        self.try_bends(&mut d);
        let (mut keep, mut apply) = (true, false);
        let title = match d.kind {
            Kind::Wall => tr("Wall on an edge"),
            Kind::Bend => tr("Bend along a line"),
            Kind::Tabs => tr("Tabs and slots"),
        };
        crate::ui::task_window(title).show(ctx, |ui| {
            egui::Grid::new("bends").num_columns(2).show(ui, |ui| {
                match d.kind {
                    Kind::Wall => wall_rows(ui, &mut d.asked.wall),
                    Kind::Bend => bent_rows(ui, &mut d.asked.bent, d.thick),
                    Kind::Tabs => tab_rows(ui, &mut d.asked.tabs),
                };
                if d.kind == Kind::Tabs && d.step.is_none() {
                    ui.label(tr("Slots in"));
                    let name = |id: Option<u64>| {
                        (self.bodies.iter().find(|b| Some(b.id) == id))
                            .map_or(tr("none").to_string(), |b| b.name.clone())
                    };
                    egui::ComboBox::from_id_salt("tabs-into")
                        .selected_text(name(d.asked.into))
                        .show_ui(ui, |ui| {
                            ui.selectable_value(&mut d.asked.into, None, tr("none"));
                            for b in self.bodies.iter().filter(|b| b.id != d.body && b.visible) {
                                ui.selectable_value(&mut d.asked.into, Some(b.id), &b.name);
                            }
                        });
                    ui.end_row();
                    if d.asked.into.is_some() {
                        len_row(ui, "Room round a tab", &mut d.asked.room, 0.0);
                    }
                }
            });
            ui.weak(match d.kind {
                Kind::Wall => tr("On every edge picked, towards the side of the sheet the edge is on; below 0 the other way. An angle of 180° folds it back on the sheet."),
                Kind::Bend => tr("The line runs beside the picked edge. What the bend takes of the flat sheet comes from the K-factor or the bend table, so that the sheet laid flat is as it was."),
                Kind::Tabs => tr("The tabs stand on the picked edge; the other body gets a slot wherever one goes into it, and its slots follow the tabs."),
            });
            if let Err(why) = &d.lines {
                ui.colored_label(ui.visuals().error_fg_color, tr_said(why));
            }
            ui.horizontal_wrapped(|ui| {
                let made = ui.add_enabled(d.lines.is_ok(), egui::Button::new(tr("Apply")));
                apply = made.clicked();
                if ui.button(tr("Cancel")).clicked() {
                    keep = false;
                }
            });
        });
        if apply {
            self.when_built(move |app| app.apply_bends(d));
        } else if keep {
            self.bends = Some(d);
        }
    }

    /// The step added to the body, or changed; with tabs the slots in the other body too.
    pub(super) fn apply_bends(&mut self, d: BendDialog) {
        let (id, Some(edit)) = (d.body, d.edit()) else {
            return;
        };
        if let Some(at) = &d.step {
            let before = self.bodies.clone();
            let rev = self.rev();
            let Some(b) = self.bodies.iter_mut().find(|b| b.id == id) else {
                return;
            };
            if let Some(Geometry::FaceEdit { edit: e, .. }) =
                crate::params::node_at_mut(&mut b.geom, at)
            {
                *e = edit;
                b.rev = rev;
                self.push_undo(before);
            }
            self.apply_parameters();
            return;
        }
        let Some(into) = d.asked.into.filter(|_| d.kind == Kind::Tabs) else {
            self.commit_face_edit(id, edit);
            return;
        };
        if crate::derived::depends(&self.bodies, id, into) {
            self.status =
                tr("The sheet with the tabs is made from the other body: slots cannot follow it")
                    .into();
            return;
        }
        let face = d.made().and_then(|p| self.slotted(&d, &p, into));
        let face = face.and_then(|(f, _)| {
            let part = self.part_of(into).ok_or("this body has no exact faces")?;
            FaceRef::of(&part, f).ok_or("a face is no longer found".to_string())
        });
        let face = match face {
            Ok(f) => f,
            Err(e) => {
                self.status = tf!("Tabs and slots: {}", tr_said(&e));
                return;
            }
        };
        let before = self.bodies.clone();
        self.add_step(id, edit);
        let find = |id: u64| self.bodies.iter().find(|b| b.id == id);
        let (Some(a), Some(b)) = (find(id), find(into)) else {
            return;
        };
        let through = Source::new(a, b.world_xform().inverse());
        let room = d.asked.room;
        self.add_step(
            into,
            FaceEdit::Slots {
                face,
                through,
                room,
            },
        );
        self.push_undo(before);
        self.selected_edge = None;
        self.edge_set = None;
        self.status = tr("Tabs and their slots made").into();
    }

    /// `edit` as the last step of a body, without a word of undo.
    fn add_step(&mut self, id: u64, edit: FaceEdit) {
        let rev = self.rev();
        if let Some(b) = self.bodies.iter_mut().find(|b| b.id == id) {
            let geom = b.geom.clone();
            b.geom = Geometry::FaceEdit {
                base: Arc::new(crate::model::Operand {
                    geom,
                    xf: Xform::IDENTITY,
                }),
                edit,
            };
            b.rev = rev;
        }
        refresh_cache(&self.bodies, &mut self.cache);
    }

    /// The lines of what would be made, over the bodies.
    pub(super) fn draw_bends(&self, ui: &egui::Ui, rect: Rect) {
        if let Some(BendDialog { lines: Ok(l), .. }) = &self.bends {
            self.draw_over(ui, rect, l);
        }
    }

    /// Lines of the world over the bodies.
    pub(super) fn draw_over(&self, ui: &egui::Ui, rect: Rect, lines: &[Vec<Vec3>]) {
        let (w, h) = (rect.width() as f64, rect.height() as f64);
        let on = |p: Vec3| -> Option<Pos2> {
            let p = self.camera.project(p, w, h)?;
            Some(Pos2::new(
                rect.left() + p[0] as f32,
                rect.top() + p[1] as f32,
            ))
        };
        let painter = ui.painter_at(rect);
        let line = Stroke::new(1.5_f32, Color32::from_rgb(255, 170, 40));
        for two in lines.iter().flat_map(|l| l.windows(2)) {
            if let (Some(a), Some(b)) = (on(two[0]), on(two[1])) {
                painter.line_segment([a, b], line);
            }
        }
    }
}

pub(super) fn len_row(ui: &mut egui::Ui, name: &str, v: &mut f64, least: f64) {
    ui.label(tr(name));
    ui.add(crate::units::len(v).speed(0.05).range(least..=1e5));
    ui.end_row();
}

fn angle_row(ui: &mut egui::Ui, v: &mut f64) {
    ui.label(tr("Angle (°)"));
    ui.add(egui::DragValue::new(v).speed(0.5).range(-180.0..=180.0));
    ui.end_row();
}

/// The rows of a wall on an edge; whether one was changed.
pub(super) fn wall_rows(ui: &mut egui::Ui, w: &mut EdgeWall) -> bool {
    let before = w.clone();
    angle_row(ui, &mut w.angle);
    len_row(ui, "Bend radius", &mut w.radius, 1e-3);
    len_row(ui, "Length", &mut w.length, 1e-3);
    len_row(ui, "Away from the start", &mut w.inset[0], 0.0);
    len_row(ui, "Away from the end", &mut w.inset[1], 0.0);
    ui.label(tr("The sheet"));
    ui.vertical(|ui| {
        ui.radio_value(&mut w.within, false, tr("grows by the bend"));
        ui.radio_value(&mut w.within, true, tr("keeps its size"));
    });
    ui.end_row();
    if w.within {
        len_row(ui, "Bend relief", &mut w.relief, 0.0);
    }
    *w != before
}

/// The rows of a bend along a line in a sheet `t` thick; whether one was changed.
pub(super) fn bent_rows(ui: &mut egui::Ui, b: &mut Bent, t: f64) -> bool {
    let before = b.clone();
    ui.label(tr("Away from the edge"));
    ui.add(crate::units::len(&mut b.away).speed(0.1).range(-1e5..=1e5));
    ui.end_row();
    angle_row(ui, &mut b.angle);
    len_row(ui, "Bend radius", &mut b.radius, 1e-3);
    ui.label(tr("Line in the bend"));
    let names = [
        (Lies::Middle, "its middle"),
        (Lies::Start, "its beginning"),
        (Lies::End, "its end"),
    ];
    let now = names.iter().find(|n| n.0 == b.lies).map_or("", |n| n.1);
    egui::ComboBox::from_id_salt("bend-lies")
        .selected_text(tr(now))
        .show_ui(ui, |ui| {
            for (l, name) in names {
                ui.selectable_value(&mut b.lies, l, tr(name));
            }
        });
    ui.end_row();
    ui.label(tr("What is bent"));
    ui.vertical(|ui| {
        ui.radio_value(&mut b.other, false, tr("the side with the edge"));
        ui.radio_value(&mut b.other, true, tr("the other side"));
    });
    ui.end_row();
    ui.label(tr("Make a step"));
    let mut step = b.jog.is_some();
    let hint = tr("Two bends, there and back: the wall goes on beside itself");
    if ui.checkbox(&mut step, "").on_hover_text(hint).changed() {
        let a = b.angle.to_radians();
        let least = (2.0 * b.radius + t) * (1.0 - a.cos());
        b.jog = step.then(|| ((least + 2.0 * t) * 2.0).ceil() / 2.0);
    }
    ui.end_row();
    if let Some(j) = &mut b.jog {
        len_row(ui, "Step height", j, 1e-3);
    }
    let (r, rule) = (b.radius, &mut b.rule);
    super::metal::rule_rows(ui, rule, t, r);
    *b != before
}

/// The rows of tabs; whether one was changed.
pub(super) fn tab_rows(ui: &mut egui::Ui, t: &mut Tabs) -> bool {
    let before = *t;
    ui.label(tr("Tabs"));
    ui.add(egui::DragValue::new(&mut t.count).range(1..=200));
    ui.end_row();
    len_row(ui, "Width", &mut t.width, 1e-3);
    len_row(ui, "Length", &mut t.length, 1e-3);
    len_row(ui, "Away from the ends", &mut t.margin, 0.0);
    len_row(ui, "Corners cut off", &mut t.chamfer, 0.0);
    *t != before
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::holding::body;
    use crate::model::{build, Operand};

    fn step(base: Geometry, edit: FaceEdit) -> Geometry {
        Geometry::FaceEdit {
            base: Arc::new(Operand {
                geom: base,
                xf: Xform::IDENTITY,
            }),
            edit,
        }
    }

    fn plate(sx: f64) -> Geometry {
        Geometry::Box {
            sx,
            sy: 40.0,
            sz: 1.5,
        }
    }

    /// The top edge at the right end of a part.
    fn right(p: &Part) -> EdgeRef {
        let far = p.bounds().unwrap().1;
        let at = |q: Vec3| (q.x - far.x).abs() < 1e-6 && (q.z - 1.5).abs() < 1e-6;
        let i = (p.edges().iter()).position(|e| at(e.start) && at(e.end));
        EdgeRef::of(p, i.unwrap())
    }

    /// A wall on an edge follows a plate made longer, and the sheet's radius is what the next
    /// window begins with.
    #[test]
    fn a_wall_follows_its_plate() {
        let edge = right(&build(&plate(100.0)).part.unwrap());
        let how = EdgeWall::default();
        let wall = FaceEdit::EdgeWalls {
            edges: vec![edge],
            how: how.clone(),
        };
        let [a, b] = [100.0, 130.0].map(|sx| build(&step(plate(sx), wall.clone())));
        assert!(a.error.is_none() && b.error.is_none(), "{:?}", b.error);
        assert!((b.volume - a.volume - 30.0 * 60.0).abs() < 1e-3 * a.volume);
        assert_eq!(radius_of(&step(plate(100.0), wall)), Some(how.radius));
    }

    /// The slots of a second sheet follow the tabs of the first.
    #[test]
    fn slots_follow_the_tabs() {
        let up = Geometry::Box {
            sx: 80.0,
            sy: 2.0,
            sz: 30.0,
        };
        let part = build(&up).part.unwrap();
        let low = |q: Vec3| q.z.abs() + q.y.abs() < 1e-9;
        let e = (part.edges().iter())
            .position(|e| low(e.start) && low(e.end))
            .unwrap();
        let tabbed = |count: usize| {
            let how = Tabs {
                count,
                ..Tabs::default()
            };
            step(
                up.clone(),
                FaceEdit::Tabs {
                    edge: EdgeRef::of(&part, e),
                    how,
                },
            )
        };
        let base = Geometry::Box {
            sx: 80.0,
            sy: 40.0,
            sz: 3.0,
        };
        let under = Xform::translation(Vec3::new(0.0, 20.0, 3.0));
        let flat = build(&base).part.unwrap();
        let top = (0..6)
            .find(|i| (nurbix_brep::naming::face_middle(&flat.faces[*i]).z - 3.0).abs() < 1e-9)
            .unwrap();
        for count in [2, 3] {
            let slotted = step(
                base.clone(),
                FaceEdit::Slots {
                    face: FaceRef::of(&flat, top).unwrap(),
                    through: Source::new(&body(1, tabbed(count)), under),
                    room: 0.1,
                },
            );
            let made = build(&slotted);
            assert!(made.error.is_none(), "{:?}", made.error);
            let want = 9600.0 - count as f64 * 10.2 * 2.2 * 3.0;
            assert!((made.volume - want).abs() < 1e-6 * want, "{}", made.volume);
        }
    }
}
