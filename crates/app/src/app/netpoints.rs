//! Create ▸ Surface tools ▸ Shape by control points…: a face with the net of its control
//! points over it. Points are picked and pulled in the view (themselves, in the plane of the
//! screen; or by the arrows along X, Y, Z and the surface's normal), with those near them
//! drawn along as far as the reach goes and the same on the other side of a plane of symmetry.
//! The body follows while they are pulled; each pull is an undo step, and all of them
//! together one step of the body's history.

use super::mover::{along, axis, on_plane, round_step, segment_distance};
use super::NurbixApp;
use crate::assembly::Model;
use crate::i18n::{tf, tr};
use crate::model::{FaceEdit, FaceRef, Geometry, Operand};
use eframe::egui::{self, Color32, PointerButton, Pos2, Rect, Shape, Stroke, Vec2};
use nurbix_brep::continuity::Continuity;
use nurbix_brep::sculpt::{self, Net, Shaping};
use nurbix_brep::{Part, Surface, Xform};
use nurbix_nurbs::Vec3;
use std::sync::Arc;

/// The length of an arrow, in points.
const ARM: f64 = 70.0;

#[derive(Clone, Copy, Debug, PartialEq)]
enum Hot {
    /// A control point.
    Point(usize),
    /// An arrow: along x, y, z, or the normal (3).
    Arrow(usize),
}

/// A pull under way.
struct Grab {
    hot: Hot,
    centre: Vec3,
    way: Vec3,
    /// What the pointer was at when it took hold.
    from: Vec3,
    /// The moves there were.
    moves: Vec<([usize; 2], Vec3)>,
    by: Vec3,
    /// The bodies as they were, until the pull is an undo step.
    before: Option<Model>,
}

pub(super) struct NetTool {
    id: u64,
    face: FaceRef,
    /// The body without this step, and the face's place in it.
    under: Geometry,
    base: Arc<Part>,
    fi: usize,
    shaping: Shaping,
    net: Net,
    /// The control points as they lie now (body coordinates).
    points: Vec<Vec3>,
    /// How far the surface went from where it was, at the most.
    moved: f64,
    /// Whether the body's last step is this tool's, and the body as it was last seen.
    step: bool,
    rev: u64,
    picked: Vec<usize>,
    hot: Option<Hot>,
    grab: Option<Grab>,
    reach: f64,
    mirror: Option<usize>,
    error: Option<String>,
}

/// The arrows' names and colours.
pub(super) const ARROWS: [(&str, Color32); 4] = [
    ("X", Color32::from_rgb(230, 80, 80)),
    ("Y", Color32::from_rgb(96, 190, 80)),
    ("Z", Color32::from_rgb(84, 136, 240)),
    ("N", Color32::from_rgb(200, 120, 230)),
];

/// The last step of `geom` where it shapes a face, and what lies under it.
fn step_of(geom: &Geometry) -> Option<(&FaceRef, &Shaping, &Geometry)> {
    match geom {
        Geometry::FaceEdit {
            base,
            edit: FaceEdit::Sculpt { face, shaping },
        } => Some((face, shaping, &base.geom)),
        _ => None,
    }
}

impl NetTool {
    /// The tool for body `id`: on its last step where that shapes `face` (or no face is
    /// given), else on `face`, or on its only one.
    fn open(id: u64, geom: &Geometry, rev: u64, face: Option<usize>) -> Result<NetTool, String> {
        let none = "Select a body with exact faces first";
        if let Some((r, shaping, under)) = step_of(geom) {
            let whole = geom.part().ok_or(none)?;
            if face.is_none() || r.resolve(&whole) == face {
                let base = under.part().ok_or(none)?;
                let fi = r.resolve(&base).ok_or("a face is no longer found")?;
                return NetTool::new(id, under.clone(), base, fi, shaping.clone(), Some(rev));
            }
        }
        let base = geom.part().filter(|p| !p.is_wire()).ok_or(none)?;
        let fi = match (face, base.faces.len()) {
            (Some(f), _) => f,
            (None, 1) => 0,
            _ => return Err("Pick a face first".into()),
        };
        let mut t = NetTool::new(id, geom.clone(), base, fi, Shaping::default(), None)?;
        t.rev = rev;
        Ok(t)
    }

    fn new(
        id: u64,
        under: Geometry,
        base: Arc<Part>,
        fi: usize,
        shaping: Shaping,
        step: Option<u64>,
    ) -> Result<NetTool, String> {
        let face = FaceRef::of(&base, fi).ok_or("a face is no longer found")?;
        let net = sculpt::net(&base, fi, &shaping)?;
        let mut t = NetTool {
            id,
            face,
            under,
            base,
            fi,
            points: Vec::new(),
            moved: 0.0,
            shaping,
            net,
            step: step.is_some(),
            rev: step.unwrap_or(0),
            picked: Vec::new(),
            hot: None,
            grab: None,
            reach: 0.0,
            mirror: None,
            error: None,
        };
        t.place();
        Ok(t)
    }

    /// The points where the moves put them, and how far that takes the surface.
    fn place(&mut self) {
        let s = self.net.moved(&self.shaping.moves);
        self.points = s.control_points().iter().map(|h| h.project()).collect();
        self.picked.retain(|k| *k < self.points.len());
        let ((u0, u1), (v0, v1)) = (s.domain_u(), s.domain_v());
        let n = 24;
        let at = |k: usize, a: f64, b: f64| a + (b - a) * k as f64 / n as f64;
        self.moved = (0..=n)
            .flat_map(|i| (0..=n).map(move |j| (i, j)))
            .map(|(i, j)| {
                let (u, v) = (at(i, u0, u1), at(j, v0, v1));
                (s.point_at(u, v) - self.net.surface.point_at(u, v)).length()
            })
            .fold(0.0, f64::max);
    }

    /// Takes the shaping where the face can be so; else says why, and keeps what it had.
    fn take(&mut self, shaping: Shaping) -> bool {
        let made = sculpt::net(&self.base, self.fi, &shaping).and_then(|net| {
            sculpt::sculpt(&self.base, self.fi, &shaping)?;
            Ok(net)
        });
        match made {
            Ok(net) => {
                (self.net, self.shaping, self.error) = (net, shaping, None);
                self.place();
                true
            }
            Err(e) => {
                self.error = Some(e);
                false
            }
        }
    }

    /// The middle of the picked points and the surface's normal there.
    fn centre(&self) -> Option<(Vec3, Vec3)> {
        if self.picked.is_empty() {
            return None;
        }
        let sum = self
            .picked
            .iter()
            .fold(Vec3::ZERO, |a, k| a + self.points[*k]);
        let c = sum * (1.0 / self.picked.len() as f64);
        let s = Surface::nurbs(self.net.moved(&self.shaping.moves));
        let (u, v) = s.inverse(c, None);
        Some((c, s.normal(u, v)))
    }

    /// The moves with the picked points pulled `by` further.
    fn pulled(&self, moves: &[([usize; 2], Vec3)], by: Vec3) -> Shaping {
        let more = self.net.pull(&self.picked, by, self.reach, self.mirror);
        Shaping {
            moves: sculpt::added(moves, &more),
            ..self.shaping.clone()
        }
    }
}

impl NurbixApp {
    /// Opens the tool on the picked face, or on the selected body's shaping step to go on
    /// with it.
    pub(super) fn open_net_tool(&mut self) {
        let face = self.selected_face;
        let id = face.map(|f| f.0).or(self.selected);
        let found = id.and_then(|id| self.bodies.iter().find(|b| b.id == id));
        let Some(b) = found else {
            self.status = tr("Pick a face first").into();
            return;
        };
        match NetTool::open(b.id, &b.geom, b.rev, face.map(|f| f.1)) {
            Ok(t) => {
                self.net_tool = Some(t);
                self.selected_face = None;
                self.upload_pending = true;
            }
            Err(e) => self.status = crate::i18n::tr_said(&e),
        }
    }

    /// The body as the tool has it.
    fn net_commit(&mut self, t: &mut NetTool, before: Option<Model>) {
        let rev = self.rev();
        let Some(b) = self.bodies.iter_mut().find(|b| b.id == t.id) else {
            return;
        };
        b.geom = Geometry::FaceEdit {
            base: Arc::new(Operand {
                geom: t.under.clone(),
                xf: Xform::IDENTITY,
            }),
            edit: FaceEdit::Sculpt {
                face: t.face,
                shaping: t.shaping.clone(),
            },
        };
        b.rev = rev;
        (t.step, t.rev) = (true, rev);
        if let Some(before) = before {
            self.push_undo(before);
        }
        self.dirty = true;
        self.upload_pending = true;
    }

    /// Goes along with what became of the body meanwhile (undone, or changed elsewhere);
    /// `None` when the face is gone.
    fn net_now(&self, t: NetTool) -> Option<NetTool> {
        let b = self.bodies.iter().find(|b| b.id == t.id && b.visible)?;
        if b.rev == t.rev {
            return Some(t);
        }
        let face = t.face.resolve(&*b.geom.part()?)?;
        let mut new = NetTool::open(t.id, &b.geom, b.rev, Some(face)).ok()?;
        if new.net.size() == t.net.size() {
            new.picked = t.picked;
        }
        if !new.step {
            // (its settings, without what was pulled)
            let shaping = Shaping {
                moves: Vec::new(),
                ..t.shaping
            };
            new.take(shaping);
        }
        (new.reach, new.mirror) = (t.reach, t.mirror);
        Some(new)
    }

    /// Whether the tool has the pointer.
    pub(super) fn net_busy(&self) -> bool {
        let t = self.net_tool.as_ref();
        t.is_some_and(|t| t.hot.is_some() || t.grab.is_some())
    }

    /// The tool's points and arrows on the screen: the points, the arrows' ends.
    fn net_layout(&self, t: &NetTool, rect: Rect) -> Option<NetLayout> {
        let b = self.bodies.iter().find(|b| b.id == t.id)?;
        let xf = b.world_xform();
        let points = t.points.iter().map(|p| self.on_screen(rect, xf.point(*p)));
        let mut out = NetLayout {
            points: points.collect(),
            arrows: Vec::new(),
            per_point: 1.0,
        };
        if let Some((c, n)) = t.centre() {
            let (c, n) = (xf.point(c), xf.dir(n));
            out.per_point = self.per_point(rect, c)?;
            for k in 0..4 {
                let way = if k < 3 { axis(k) } else { n };
                let a = self.on_screen(rect, c + way * (0.16 * ARM * out.per_point));
                let b = self.on_screen(rect, c + way * (ARM * out.per_point));
                // (seen along itself an arrow is a dot)
                if let (Some(a), Some(b)) = (a, b) {
                    if (b - a).length() > 14.0 {
                        out.arrows.push((k, way, [a, b]));
                    }
                }
            }
        }
        Some(out)
    }

    /// Picks, drags and leaves the points; before the view takes the drag for itself.
    pub(super) fn net_input(&mut self, ui: &egui::Ui, rect: Rect, resp: &egui::Response) {
        let Some(t) = self.net_tool.take() else {
            return;
        };
        let Some(mut t) = self.net_now(t) else {
            return;
        };
        t.hot = None;
        if self.explode_open {
            t.grab = None;
        } else {
            self.net_drag(&mut t, ui, rect, resp);
        }
        self.net_tool = Some(t);
    }

    fn net_drag(&mut self, t: &mut NetTool, ui: &egui::Ui, rect: Rect, resp: &egui::Response) {
        let Some(b) = self.bodies.iter().find(|b| b.id == t.id) else {
            return;
        };
        let xf = b.world_xform();
        let (toward, ..) = self.camera.basis();
        if let Some(mut g) = t.grab.take() {
            t.hot = Some(g.hot);
            let held = resp.dragged_by(PointerButton::Primary);
            let Some(p) = resp.interact_pointer_pos().filter(|_| held) else {
                return;
            };
            let ray = self.view_ray(rect, p);
            let free = ui.input(|i| i.modifiers.command);
            let step = round_step(
                self.per_point(rect, g.centre).unwrap_or(1e-3) * 2.0,
                if crate::units::inches() { 25.4 } else { 1.0 },
            );
            let snap = |v: f64| if free { v } else { (v / step).round() * step };
            let by = match g.hot {
                Hot::Point(_) => on_plane(g.centre, g.way, ray).map(|d| d - g.from),
                Hot::Arrow(_) => along(g.centre, g.way, ray).map(|d| g.way * snap(d - g.from.x)),
            };
            if let Some(by) = by.filter(|by| (*by - g.by).length() > 0.0) {
                g.by = by;
                // (the pull is seen in the world, the points are the body's)
                let turned = xf.inverse().dir(by) * (1.0 / xf.s);
                let shaping = t.pulled(&g.moves, turned);
                if shaping.moves != t.shaping.moves && t.take(shaping) {
                    let before = g.before.take();
                    self.net_commit(t, before);
                }
            }
            t.grab = Some(g);
            ui.ctx().request_repaint();
            return;
        }
        let Some(layout) = self.net_layout(t, rect) else {
            return;
        };
        t.hot = resp.hover_pos().and_then(|p| layout.at(p, &t.net.locked));
        if resp.clicked_by(PointerButton::Primary) {
            let add = ui.input(|i| i.modifiers.command || i.modifiers.shift);
            match t.hot {
                Some(Hot::Point(k)) if add => match t.picked.iter().position(|x| *x == k) {
                    Some(i) => {
                        t.picked.remove(i);
                    }
                    None => t.picked.push(k),
                },
                Some(Hot::Point(k)) => t.picked = vec![k],
                Some(Hot::Arrow(_)) => {}
                None => t.picked.clear(),
            }
        }
        if resp.drag_started_by(PointerButton::Primary) {
            let Some(p) = ui.input(|i| i.pointer.press_origin()) else {
                return;
            };
            let Some(hot) = layout.at(p, &t.net.locked) else {
                return;
            };
            if let Hot::Point(k) = hot {
                if !t.picked.contains(&k) {
                    t.picked = vec![k];
                }
            }
            let ray = self.view_ray(rect, p);
            let taken = match hot {
                Hot::Point(k) => {
                    let c = xf.point(t.points[k]);
                    on_plane(c, toward, ray).map(|d| (c, toward, d))
                }
                Hot::Arrow(k) => t.centre().and_then(|(c, n)| {
                    let c = xf.point(c);
                    let way = if k < 3 { axis(k) } else { xf.dir(n) };
                    along(c, way, ray).map(|d| (c, way, Vec3::new(d, 0.0, 0.0)))
                }),
            };
            if let Some((centre, way, from)) = taken {
                t.hot = Some(hot);
                t.grab = Some(Grab {
                    hot,
                    centre,
                    way,
                    from,
                    moves: t.shaping.moves.clone(),
                    by: Vec3::ZERO,
                    before: Some(self.bodies.clone()),
                });
            }
        }
    }

    /// Draws the net, its points and the arrows.
    pub(super) fn net_draw(&self, ui: &egui::Ui, rect: Rect) {
        let Some(t) = self.net_tool.as_ref().filter(|_| !self.explode_open) else {
            return;
        };
        let Some(layout) = self.net_layout(t, rect) else {
            return;
        };
        let pal = crate::ui::palette(ui.ctx());
        let painter = ui.painter_at(rect);
        let (nu, nv) = t.net.size();
        let line = Stroke::new(1.0f32, pal.accent.gamma_multiply(0.55));
        for i in 0..nu {
            for j in 0..nv {
                let a = layout.points[i * nv + j];
                let next = [
                    (i + 1 < nu).then(|| (i + 1) * nv + j),
                    (j + 1 < nv).then_some(i * nv + j + 1),
                ];
                for k in next.into_iter().flatten() {
                    if let (Some(a), Some(b)) = (a, layout.points[k]) {
                        painter.line_segment([a, b], line);
                    }
                }
            }
        }
        let gold = Color32::from_rgb(255, 196, 40);
        for (k, p) in layout.points.iter().enumerate() {
            let Some(p) = *p else { continue };
            if t.net.locked[k] {
                painter.circle(p, 2.6, pal.panel, Stroke::new(1.0f32, pal.text_faint));
                continue;
            }
            let hot = t.hot == Some(Hot::Point(k));
            let picked = t.picked.contains(&k);
            let fill = if picked { gold } else { pal.accent };
            let r = if hot || picked { 5.5 } else { 4.0 };
            painter.circle(p, r, fill, Stroke::new(1.2f32, pal.panel));
        }
        for (k, _, [a, b]) in &layout.arrows {
            let (name, base) = ARROWS[*k];
            let hot = t.hot == Some(Hot::Arrow(*k));
            let color = if hot { gold } else { base };
            let d = (*b - *a).normalized();
            let side = Vec2::new(-d.y, d.x) * 5.0;
            painter.line_segment([*a, *b - d * 7.0], Stroke::new(2.4f32, color));
            painter.add(Shape::convex_polygon(
                vec![*b + d * 5.0, *b - d * 8.0 + side, *b - d * 8.0 - side],
                color,
                Stroke::NONE,
            ));
            let font = egui::FontId::proportional(12.0);
            painter.text(
                *b + d * 14.0,
                egui::Align2::CENTER_CENTER,
                name,
                font,
                color,
            );
        }
        if t.hot.is_some() {
            ui.ctx().set_cursor_icon(match t.grab {
                Some(_) => egui::CursorIcon::Grabbing,
                None => egui::CursorIcon::Grab,
            });
        }
    }

    /// The tool's window.
    pub(super) fn net_tool_ui(&mut self, ctx: &egui::Context) {
        let Some(mut t) = self.net_tool.take() else {
            return;
        };
        let mut open = true;
        // what the window asks for: another shaping, and whether the points were pulled
        let mut asked: Option<Shaping> = None;
        let mut fresh = false;
        crate::ui::task_window(tr("Shape by control points"))
            .open(&mut open)
            .show(ctx, |ui| {
                ui.horizontal_wrapped(|ui| {
                    ui.label(tr("Points"));
                    let (nu, nv) = t.net.size();
                    let mut n = [nu, nv];
                    // (with points moved there can only be more)
                    let least = match t.shaping.moves.is_empty() {
                        true => [4, 4],
                        false => n,
                    };
                    ui.add(egui::DragValue::new(&mut n[0]).range(least[0]..=sculpt::MOST).speed(0.05));
                    ui.label("×");
                    ui.add(egui::DragValue::new(&mut n[1]).range(least[1]..=sculpt::MOST).speed(0.05));
                    if n != [nu, nv] {
                        if t.shaping.moves.is_empty() {
                            asked = Some(Shaping { least: n, ..t.shaping.clone() });
                        } else {
                            match sculpt::refined(&t.base, t.fi, &t.shaping, n) {
                                Ok(s) => asked = Some(s),
                                Err(e) => t.error = Some(e),
                            }
                        }
                        fresh = true;
                    }
                })
                .response
                .on_hover_text(tr("more points shape smaller places; the surface stays as it is when they are added"));
                let keep = |ui: &mut egui::Ui, id: &str, label: &str, v: Option<Continuity>, none: bool| {
                    let mut new = v;
                    let name = |c: Option<Continuity>| match c {
                        None => tr("Nothing: they move"),
                        Some(Continuity::G0) => tr("Position (G0)"),
                        Some(Continuity::G1) => tr("Tangent plane (G1)"),
                        Some(Continuity::G2) => tr("Curvature (G2)"),
                        Some(Continuity::G3) => tr("Change of curvature (G3)"),
                    };
                    ui.horizontal_wrapped(|ui| {
                        ui.label(tr(label));
                        egui::ComboBox::from_id_salt(id).selected_text(name(v)).show_ui(ui, |ui| {
                            let all = [None, Some(Continuity::G0), Some(Continuity::G1), Some(Continuity::G2), Some(Continuity::G3)];
                            for c in all.into_iter().skip(usize::from(!none)) {
                                ui.selectable_value(&mut new, c, name(c));
                            }
                        });
                    });
                    (new != v).then_some(new)
                };
                if let Some(Some(c)) = keep(ui, "net-shared", "Shared edges keep", Some(t.shaping.shared), false) {
                    asked = Some(Shaping { shared: c, ..t.shaping.clone() });
                }
                if let Some(c) = keep(ui, "net-free", "Free edges keep", t.shaping.free, true) {
                    asked = Some(Shaping { free: c, ..t.shaping.clone() });
                }
                ui.horizontal_wrapped(|ui| {
                    ui.label(tr("Reach"));
                    ui.add(crate::units::len(&mut t.reach).speed(0.2).range(0.0..=1e6))
                        .on_hover_text(tr("points this near to the picked ones go with them, less the further they are"));
                });
                ui.horizontal_wrapped(|ui| {
                    ui.label(tr("Mirrored across"));
                    let names = [(None, tr("nothing")), (Some(0), "X = 0"), (Some(1), "Y = 0"), (Some(2), "Z = 0")];
                    for (v, name) in names {
                        ui.selectable_value(&mut t.mirror, v, name);
                    }
                });
                ui.separator();
                if t.picked.is_empty() {
                    ui.weak(tr("Click a point (Ctrl: more of them), then drag it or an arrow. Hollow points hold an edge."));
                } else {
                    let nv = t.net.size().1;
                    ui.horizontal_wrapped(|ui| {
                        ui.label(tf!("{} points picked", t.picked.len()));
                        for (label, row) in [("Row", true), ("Column", false)] {
                            if ui.small_button(tr(label)).clicked() {
                                let part = |k: usize| if row { k / nv } else { k % nv };
                                let of: Vec<usize> = t.picked.iter().map(|k| part(*k)).collect();
                                t.picked = (0..t.points.len())
                                    .filter(|k| of.contains(&part(*k)) && !t.net.locked[*k])
                                    .collect();
                            }
                        }
                    });
                    // where the first one is: typed, the others go as far
                    let k = t.picked[0];
                    let p = t.points[k];
                    let mut at = [p.x, p.y, p.z];
                    ui.horizontal_wrapped(|ui| {
                        for (name, v) in ["X", "Y", "Z"].iter().zip(at.iter_mut()) {
                            ui.label(*name);
                            ui.add_enabled(!t.net.locked[k], crate::units::len(v).speed(0.05));
                        }
                    });
                    let by = Vec3::new(at[0], at[1], at[2]) - p;
                    if by.length() > 1e-9 {
                        // (one on the plane of symmetry goes only within it)
                        asked = Some(t.pulled(&t.shaping.moves, by));
                    }
                }
                ui.label(tf!("Largest move of the surface: {} mm", crate::expr::show((t.moved * 1e4).round() / 1e4)));
                if let Some(e) = &t.error {
                    ui.colored_label(crate::ui::palette(ui.ctx()).danger, crate::i18n::tr_said(e));
                }
                if ui
                    .add_enabled(!t.shaping.moves.is_empty(), egui::Button::new(tr("Put all points back")))
                    .clicked()
                {
                    asked = Some(Shaping { moves: Vec::new(), ..t.shaping.clone() });
                }
            });
        if let Some(shaping) = asked {
            let size = t.net.size();
            if t.take(shaping) {
                if fresh && size != t.net.size() {
                    t.picked.clear();
                }
                // (a step only once something is moved)
                if t.step || !t.shaping.moves.is_empty() {
                    let before = self.bodies.clone();
                    self.net_commit(&mut t, Some(before));
                }
            }
        }
        if open {
            self.net_tool = Some(t);
        }
    }

    /// `--demo net`, `net-ui`: a mouse's back out of one flat sheet, pulled up the same on
    /// both sides; the second with the tool open on it.
    pub(super) fn demo_net(&mut self, open: bool) {
        let mut pts = Vec::new();
        for i in 0..5 {
            for j in 0..5 {
                pts.push(Vec3::new(
                    14.0 * i as f64 - 28.0,
                    24.0 * j as f64 - 48.0,
                    0.0,
                ));
            }
        }
        let Ok(s) = nurbix_nurbs::fit::interpolate_surface(&pts, 5, 5, 3, 3) else {
            return;
        };
        let sheet = nurbix_brep::primitives::surface_part(s, "sheet");
        let id = self.add(Geometry::Brep(Arc::new(sheet)), [0.0; 3]);
        self.rename(id, tr("Mouse back").into());
        self.selected = Some(id);
        self.selected_face = None;
        self.open_net_tool();
        let Some(mut t) = self.net_tool.take() else {
            return;
        };
        let start = Shaping {
            least: [9, 11],
            free: Some(Continuity::G0),
            ..Shaping::default()
        };
        t.take(start);
        t.mirror = Some(0);
        for (at, by, reach) in [
            ([8.0, 8.0], [0.0, 0.0, 24.0], 44.0),
            ([17.0, -14.0], [3.0, 0.0, 9.0], 26.0),
            ([8.0, 34.0], [0.0, 6.0, 8.0], 24.0),
        ] {
            let p = Vec3::new(at[0], at[1], 0.0);
            t.picked = t.net.nearest(p).into_iter().collect();
            t.reach = reach;
            let shaping = t.pulled(&t.shaping.moves, Vec3::new(by[0], by[1], by[2]));
            t.take(shaping);
        }
        self.net_commit(&mut t, None);
        if open {
            t.picked = t
                .net
                .nearest(Vec3::new(8.0, 8.0, 0.0))
                .into_iter()
                .collect();
            self.net_tool = Some(t);
        }
        self.fit_view();
    }
}

/// The tool laid out on the screen.
struct NetLayout {
    points: Vec<Option<Pos2>>,
    arrows: Vec<(usize, Vec3, [Pos2; 2])>,
    /// World units per point at the picked points.
    per_point: f64,
}

impl NetLayout {
    /// What lies at `p`: an arrow before a point, the nearest first.
    fn at(&self, p: Pos2, locked: &[bool]) -> Option<Hot> {
        let nearest = |all: &mut dyn Iterator<Item = (f32, Hot)>, within: f32| {
            all.filter(|(d, _)| *d <= within)
                .min_by(|a, b| a.0.total_cmp(&b.0))
                .map(|x| x.1)
        };
        let mut arrows = self
            .arrows
            .iter()
            .map(|(k, _, [a, b])| (segment_distance(p, *a, *b), Hot::Arrow(*k)));
        let mut points = self.points.iter().enumerate().filter_map(|(k, q)| {
            let q = (*q).filter(|_| !locked[k])?;
            Some(((q - p).length(), Hot::Point(k)))
        });
        nearest(&mut arrows, 6.0).or_else(|| nearest(&mut points, 9.0))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use eframe::egui::pos2;

    #[test]
    fn a_step_is_made_gone_on_with_and_undone() {
        let sheet = |z: f64| {
            let p = |x: f64, y: f64| Vec3::new(x, y, z);
            let s = nurbix_nurbs::fit::interpolate_surface(
                &[p(0.0, 0.0), p(0.0, 10.0), p(10.0, 0.0), p(10.0, 10.0)],
                2,
                2,
                1,
                1,
            );
            let part = nurbix_brep::primitives::surface_part(s.unwrap(), "s");
            Geometry::Brep(Arc::new(part))
        };
        let geom = sheet(0.0);
        let mut t = NetTool::open(1, &geom, 5, None).unwrap();
        assert!(!t.step && t.net.size() == (6, 6));
        t.picked = t
            .net
            .nearest(Vec3::new(5.0, 5.0, 0.0))
            .into_iter()
            .collect();
        t.reach = 6.0;
        let s = t.pulled(&[], Vec3::new(0.0, 0.0, 4.0));
        assert!(t.take(s));
        assert!(t.moved > 1.0 && t.moved < 4.0, "{}", t.moved);
        // folded over: kept as it was
        let s = t.pulled(&t.shaping.moves, Vec3::new(30.0, 0.0, 0.0));
        let had = t.shaping.clone();
        assert!(!t.take(s) && t.error.is_some() && t.shaping == had);
        let made = Geometry::FaceEdit {
            base: Arc::new(Operand {
                geom,
                xf: Xform::IDENTITY,
            }),
            edit: FaceEdit::Sculpt {
                face: t.face,
                shaping: had.clone(),
            },
        };
        let part = made.part().unwrap();
        let p = nurbix_brep::tess::TessParams::for_part(&part);
        let (mesh, _) = nurbix_brep::tess::tessellate_part(&part, &p);
        let (lo, hi) = mesh.bounds().unwrap();
        assert!(hi.z > 1.0 && lo.z > -1e-6);
        // opened again it goes on with the step
        let again = NetTool::open(1, &made, 6, Some(0)).unwrap();
        assert!(again.step && again.shaping == had);
        assert_eq!(again.points, t.points);
    }

    #[test]
    fn an_arrow_is_taken_before_a_point_and_a_held_point_never() {
        let layout = NetLayout {
            points: vec![Some(pos2(10.0, 10.0)), Some(pos2(40.0, 10.0)), None],
            arrows: vec![(2, axis(2), [pos2(10.0, 0.0), pos2(10.0, -60.0)])],
            per_point: 1.0,
        };
        let locked = [false, true, false];
        assert_eq!(layout.at(pos2(11.0, 9.0), &locked), Some(Hot::Point(0)));
        assert_eq!(layout.at(pos2(12.0, 1.0), &locked), Some(Hot::Arrow(2)));
        assert_eq!(layout.at(pos2(40.0, 10.0), &locked), None);
    }
}
