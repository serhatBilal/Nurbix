//! Modify ▸ Lattice filling…: a body's inside made of a cell repeated over and over, under a
//! skin or without one. The cell is picked by its picture, faces to be left open are clicked in
//! the view; what is made follows the body (see `crate::infill`).

use super::bends::len_row;
use super::NurbixApp;
use crate::derived::{Make, Source};
use crate::i18n::{tf, tr, tr_said};
use crate::infill::{cell_said, Infill};
use crate::model::{pick_face, refresh_cache, FaceRef, Geometry};
use eframe::egui::{self, pos2, vec2, Color32, Pos2, Rect, Sense, Shape, Stroke};
use nurbix_mesh::lattice::{Cell, Filling};
use nurbix_nurbs::Vec3;
use std::sync::OnceLock;

pub(super) struct InfillDialog {
    /// The body to be filled; none once it is gone (the lattice holds what it last was).
    body: Option<u64>,
    kept: Option<Source>,
    how: Infill,
    edit: Option<u64>,
    /// What was worked out for the values as they are: the share filled.
    known: Option<(Infill, f64)>,
    error: Option<String>,
}

/// The lines of a cell's picture, in a box of 1 by 1.
fn picture(c: Cell) -> &'static [Vec<[f32; 2]>] {
    static ALL: OnceLock<Vec<Vec<Vec<[f32; 2]>>>> = OnceLock::new();
    let all = ALL.get_or_init(|| {
        let flat = |p: &Vec3| {
            let (x, y) = (
                (p.x - p.y) * 0.433,
                (p.x + p.y - 1.0) * 0.25 - (p.z - 0.5) * 0.5,
            );
            [0.5 + x as f32, 0.5 + y as f32]
        };
        let lines = |c: &Cell| {
            let all = Filling::picture(*c);
            all.iter().map(|l| l.iter().map(flat).collect()).collect()
        };
        Cell::ALL.iter().map(lines).collect()
    });
    let at = Cell::ALL.iter().position(|o| *o == c);
    &all[at.unwrap_or(0)]
}

/// The cells by their pictures; whether another was picked.
fn cells(ui: &mut egui::Ui, now: &mut Cell) -> bool {
    let pal = crate::ui::palette(ui.ctx());
    let before = *now;
    const GAP: f32 = 5.0;
    let side = ((ui.available_width() - 4.0 * GAP) / 5.0)
        .clamp(36.0, 64.0)
        .floor();
    for row in Cell::ALL.chunks(5) {
        ui.horizontal(|ui| {
            ui.spacing_mut().item_spacing.x = GAP;
            for c in row {
                let (rect, resp) = ui.allocate_exact_size(vec2(side, side), Sense::click());
                let on = *c == *now;
                let fill = match (on, resp.hovered()) {
                    (true, _) => pal.accent_soft,
                    (false, true) => pal.surface_hover,
                    _ => pal.surface,
                };
                let edge = if on { pal.accent } else { pal.border };
                ui.painter().rect(
                    rect,
                    6.0,
                    fill,
                    Stroke::new(if on { 1.5 } else { 1.0 }, edge),
                    egui::StrokeKind::Inside,
                );
                let room = rect.shrink(6.0);
                let at = |p: &[f32; 2]| room.min + vec2(p[0], p[1]) * room.width();
                // (the cell's own box behind it)
                let faint = Stroke::new(0.7, pal.text_faint.gamma_multiply(0.5));
                let corner = |x: f64, y: f64, z: f64| {
                    at(&[
                        0.5 + ((x - y) * 0.433) as f32,
                        0.5 + ((x + y - 1.0) * 0.25 - (z - 0.5) * 0.5) as f32,
                    ])
                };
                for (a, b) in [
                    ([0., 0., 1.], [1., 0., 1.]),
                    ([1., 0., 1.], [1., 1., 1.]),
                    ([1., 1., 1.], [0., 1., 1.]),
                    ([0., 1., 1.], [0., 0., 1.]),
                    ([1., 0., 1.], [1., 0., 0.]),
                    ([1., 1., 1.], [1., 1., 0.]),
                    ([0., 1., 1.], [0., 1., 0.]),
                    ([1., 0., 0.], [1., 1., 0.]),
                    ([1., 1., 0.], [0., 1., 0.]),
                ] {
                    let ends = [corner(a[0], a[1], a[2]), corner(b[0], b[1], b[2])];
                    ui.painter().line_segment(ends, faint);
                }
                let line = Stroke::new(1.3, if on { pal.accent } else { pal.text_dim });
                for l in picture(*c) {
                    let l: Vec<Pos2> = l.iter().map(at).collect();
                    ui.painter().add(Shape::line(l, line));
                }
                let (name, good) = cell_said(*c);
                let resp = resp.on_hover_text(format!("{}\n{}", tr(name), tr(good)));
                if resp.clicked() {
                    *now = *c;
                }
            }
        });
    }
    *now != before
}

/// The sides of the body a lattice can get thicker toward.
const TOWARD: [(Option<(usize, bool)>, &str); 7] = [
    (None, "the same all over"),
    (Some((0, false)), "+X"),
    (Some((0, true)), "-X"),
    (Some((1, false)), "+Y"),
    (Some((1, true)), "-Y"),
    (Some((2, false)), "+Z"),
    (Some((2, true)), "-Z"),
];

impl InfillDialog {
    fn rows(&mut self, ui: &mut egui::Ui) {
        let how = &mut self.how;
        len_row(ui, "Cell size", &mut how.size, 1e-3);
        ui.label(tr("Cells stretched"));
        let mut stretched =
            how.stretch != [1.0; 3] || ui.data(|d| d.get_temp(stretch_id()) == Some(true));
        if ui.checkbox(&mut stretched, "").changed() {
            ui.data_mut(|d| d.insert_temp(stretch_id(), stretched));
            if !stretched {
                how.stretch = [1.0; 3];
            }
        }
        ui.end_row();
        if stretched {
            ui.label(tr("Times as long along X, Y, Z"));
            ui.horizontal(|ui| {
                for s in &mut how.stretch {
                    ui.add(egui::DragValue::new(s).speed(0.01).range(0.1..=10.0));
                }
            });
            ui.end_row();
        }
        let walls = how.cell.walls();
        let thick = ["Strut thickness", "Wall thickness"][usize::from(walls)];
        len_row(ui, thick, &mut how.thick, 1e-3);
        let share = match &self.known {
            Some((of, share)) if of == &shape_of(how) => *share,
            _ => {
                let share = how.share();
                self.known = Some((shape_of(how), share));
                share
            }
        };
        let mut percent = 100.0 * share;
        let hint =
            tr("How much of the room between the faces is material: the thickness goes with it");
        ui.label(tr("Fills (%)")).on_hover_text(hint);
        let v = egui::DragValue::new(&mut percent)
            .speed(0.2)
            .range(1.0..=80.0)
            .max_decimals(1);
        if ui.add(v).on_hover_text(hint).changed() {
            *how = how.with_share(0.01 * percent);
            // (what was asked for stands there, not what it was rounded to)
            self.known = Some((shape_of(how), 0.01 * percent));
        }
        ui.end_row();
        ui.label(tr("Thicker toward"));
        let now = how.grows.map(|g| (g.0, g.1));
        let mut to = now;
        let name = TOWARD.iter().find(|t| t.0 == now).map_or("", |t| t.1);
        egui::ComboBox::from_id_salt("infill-toward")
            .selected_text(tr(name))
            .show_ui(ui, |ui| {
                for (way, name) in TOWARD {
                    ui.selectable_value(&mut to, way, tr(name));
                }
            });
        ui.end_row();
        if to != now {
            let there = how.grows.map_or(2.0 * how.thick, |g| g.2);
            how.grows = to.map(|(k, down)| (k, down, there));
        }
        if let Some((_, _, there)) = &mut how.grows {
            len_row(ui, "Thickness there", there, 1e-3);
        }
        if !walls {
            len_row(ui, "Joints rounded by", &mut how.round, 0.0);
        }
        len_row(ui, "Skin thickness", &mut how.skin, 0.0);
    }
}

fn stretch_id() -> egui::Id {
    egui::Id::unique("infill-stretched")
}

/// What the share filled depends on.
fn shape_of(how: &Infill) -> Infill {
    Infill {
        skin: 0.0,
        open: Vec::new(),
        grows: None,
        ..how.clone()
    }
}

impl NurbixApp {
    /// The solids that can be filled.
    fn fillable(&self, edit: Option<u64>) -> Vec<(u64, String)> {
        let solid = |b: &&crate::model::Body| {
            let built = self.cache.get(b.id);
            Some(b.id) != edit
                && built.is_some_and(|c| {
                    let sheet = c.part.as_ref().is_some_and(|p| p.is_sheet());
                    !c.is_empty() && !c.is_wire() && !sheet && c.volume > 0.0
                })
        };
        let all = self.bodies.iter().filter(solid);
        all.map(|b| (b.id, b.name.clone())).collect()
    }

    pub(super) fn can_infill(&self) -> bool {
        !self.fillable(None).is_empty()
    }

    /// Opens the window on the body selected, or on the lattice selected once more.
    pub(super) fn open_infill(&mut self) {
        refresh_cache(&self.bodies, &mut self.cache);
        let picked = self.selected;
        if let Some(id) = picked {
            let b = self.bodies.iter().find(|b| b.id == id);
            if b.is_some_and(|b| {
                matches!(
                    &b.geom,
                    Geometry::Linked {
                        make: Make::Lattice(_),
                        ..
                    }
                )
            }) {
                return self.open_infill_of(id);
            }
        }
        let all = self.fillable(None);
        let body = (all.iter().find(|b| Some(b.0) == picked)).or(all.first());
        let Some((body, _)) = body else { return };
        let body = *body;
        // cells and walls that go with its size
        let even = |v: f64| {
            let by = 10f64.powf(v.max(1e-6).log10().floor());
            let of = [1.0, 2.0, 5.0, 10.0].map(|k| k * by);
            of.into_iter().rfind(|k| *k <= v).unwrap_or(by)
        };
        let small = self.cache.get(body).map_or(40.0, |c| {
            let d = c.bounds.1 - c.bounds.0;
            d.x.min(d.y).min(d.z)
        });
        let size = even(0.5 * small);
        let mut how = Infill {
            size,
            thick: 0.1 * size,
            skin: 0.15 * size,
            ..Infill::default()
        };
        // (the face picked is the first left open)
        if let Some((id, face)) = self.selected_face.filter(|f| f.0 == body) {
            let part = self.world_part(id);
            how.open.extend(part.and_then(|p| FaceRef::of(&p, face)));
        }
        self.infill = Some(InfillDialog {
            body: Some(body),
            kept: None,
            how,
            edit: None,
            known: None,
            error: None,
        });
    }

    /// Opens it again on the lattice `id`.
    pub(super) fn open_infill_of(&mut self, id: u64) {
        let Some(b) = self.bodies.iter().find(|b| b.id == id) else {
            return;
        };
        let Geometry::Linked {
            from,
            make: Make::Lattice(how),
        } = &b.geom
        else {
            return;
        };
        let Some(s) = from.first() else { return };
        let of = (s.body).filter(|id| self.bodies.iter().any(|b| b.id == *id));
        self.infill = Some(InfillDialog {
            body: of,
            kept: of.is_none().then(|| s.clone()),
            how: (**how).clone(),
            edit: Some(id),
            known: None,
            error: None,
        });
    }

    fn infill_geom(&self, d: &InfillDialog) -> Result<Geometry, String> {
        let mut from = Vec::new();
        let to = self.loft_space(d.edit);
        let none = || "choose the body to be filled".to_string();
        self.loft_source(&mut from, d.body, &d.kept, d.edit, to)?
            .ok_or_else(none)?;
        let make = Make::Lattice(Box::new(d.how.clone()));
        Ok(Geometry::Linked { from, make })
    }

    pub(super) fn infill_ui(&mut self, ctx: &egui::Context) {
        let Some(mut d) = self.infill.take() else {
            return;
        };
        let (mut open, mut apply, mut cancel) = (true, false, false);
        let all = self.fillable(d.edit);
        let size = d.body.and_then(|id| self.cache.get(id)).map(|c| {
            let (lo, hi) = c.bounds;
            hi - lo
        });
        crate::ui::task_window(tr("Lattice filling"))
            .open(&mut open)
            .show(ctx, |ui| {
                cells(ui, &mut d.how.cell);
                let (name, good) = cell_said(d.how.cell);
                ui.label(egui::RichText::new(tr(name)).strong());
                ui.weak(tr(good));
                ui.add_space(4.0);
                let was = d.body;
                crate::ui::rows(ui, "infill", |ui| {
                    ui.label(tr("Body"));
                    let now = all.iter().find(|b| Some(b.0) == d.body);
                    let now = now.map_or(tr("(deleted body)"), |b| b.1.as_str());
                    egui::ComboBox::from_id_salt("infill-body")
                        .selected_text(now)
                        .show_ui(ui, |ui| {
                            for (id, name) in &all {
                                ui.selectable_value(&mut d.body, Some(*id), name);
                            }
                        });
                    ui.end_row();
                    d.rows(ui);
                    if d.how.skin > 0.0 {
                        ui.label(tr("Faces left open"));
                        ui.horizontal(|ui| {
                            ui.label(d.how.open.len().to_string());
                            let some = !d.how.open.is_empty();
                            if ui.add_enabled(some, egui::Button::new(tr("None"))).clicked() {
                                d.how.open.clear();
                            }
                        });
                        ui.end_row();
                    }
                });
                if d.body != was {
                    d.how.open.clear();
                    d.kept = None;
                }
                if d.how.skin <= 0.0 {
                    ui.weak(tr("No skin: the lattice ends at the faces of the body."));
                } else if d.how.open.is_empty() {
                    ui.weak(tr("Closed all round: powder or resin left inside cannot get out. Click a face in the view to leave it open."));
                } else {
                    ui.weak(tr("Click faces in the view to open or to close them."));
                }
                let why = size.and_then(|s| d.how.refused(s));
                if let Some(why) = why.as_ref().or(d.error.as_ref()) {
                    ui.colored_label(crate::ui::palette(ui.ctx()).danger, tr_said(why));
                }
                ui.horizontal_wrapped(|ui| {
                    let able = why.is_none() && (d.body.is_some() || d.kept.is_some());
                    let made = ui.add_enabled(able, egui::Button::new(tr("Apply")));
                    apply = made.clicked();
                    cancel = ui.button(tr("Cancel")).clicked();
                });
            });
        if apply {
            self.when_built(move |app| app.apply_infill(d));
        } else if open && !cancel {
            self.infill = Some(d);
        }
    }

    /// Makes the lattice, or puts it in the place of the one changed; where it cannot be made
    /// the window comes back and says why.
    pub(super) fn apply_infill(&mut self, mut d: InfillDialog) {
        d.error = None;
        let geom = match self.infill_geom(&d) {
            Ok(g) => g,
            Err(e) => {
                d.error = Some(e);
                self.infill = Some(d);
                return;
            }
        };
        self.take_made(geom.clone(), d.edit, &[]);
        let Some(id) = self.selected else { return };
        if let Some(b) = self.bodies.iter_mut().find(|b| Some(b.id) == d.body) {
            b.visible = false;
        }
        if d.edit.is_none() {
            if let Some(of) = self.bodies.iter().find(|b| Some(b.id) == d.body) {
                let (color, density) = (of.color, of.density);
                let name = tf!("{} (lattice)", of.name);
                if let Some(b) = self.bodies.iter_mut().find(|b| b.id == id) {
                    (b.color, b.density) = (color, density);
                }
                self.rename(id, name);
            }
        }
        let source = d.body;
        self.on_trial(vec![id], 1e-12, move |app| {
            let why = match &geom {
                Geometry::Linked {
                    from,
                    make: Make::Lattice(how),
                } => how.made(from).err(),
                _ => None,
            };
            d.error = why;
            app.infill = Some(d);
        });
        self.when_built(move |app| {
            let now = app.cache.get(id).filter(|c| c.error.is_none());
            let Some(now) = now else { return };
            let whole = source.and_then(|s| app.cache.get(s)).map(|c| c.volume);
            let count = now.mesh.triangles.len();
            app.status = match whole.filter(|v| *v > 0.0) {
                Some(v) => {
                    let share = format!("{:.1}", 100.0 * now.volume / v);
                    tf!(
                        "Lattice: {} % of the body is left, {} triangles",
                        share,
                        count
                    )
                }
                None => tf!("{} triangles", count),
            };
        });
    }

    /// A click in the view while the window is open: the face under it is left open, or closed
    /// again. The body may be hidden (its lattice stands in its place).
    pub(super) fn infill_click(&mut self, rect: Rect, p: Pos2) -> bool {
        let Some(d) = &self.infill else { return false };
        let Some(b) = self.bodies.iter().find(|b| Some(b.id) == d.body) else {
            return false;
        };
        if d.how.skin <= 0.0 {
            return false;
        }
        let mut alone = b.clone();
        alone.visible = true;
        let (o, dir) = self.view_ray(rect, p);
        let Some((id, face, _)) = pick_face(&[alone], &self.cache, o, dir) else {
            return false;
        };
        let to = self.loft_space(d.edit);
        let part = self.world_part(id).map(|p| p.transformed(&to));
        let Some(new) = part.as_ref().and_then(|p| FaceRef::of(p, face)) else {
            return false;
        };
        let Some(d) = &mut self.infill else {
            return false;
        };
        let at = |f: &FaceRef| part.as_ref().and_then(|p| f.resolve(p)) == Some(face);
        let had = d.how.open.len();
        d.how.open.retain(|f| !at(f));
        if d.how.open.len() == had {
            d.how.open.push(new);
        }
        true
    }

    /// The faces left open, and a cell of the lattice as large as it will be.
    pub(super) fn draw_infill(&self, ui: &egui::Ui, rect: Rect) {
        let Some(d) = &self.infill else { return };
        let body = self.bodies.iter().find(|b| Some(b.id) == d.body);
        let Some((b, c)) = body.and_then(|b| Some((b, self.cache.get(b.id)?))) else {
            return;
        };
        let pal = crate::ui::palette(ui.ctx());
        let painter = ui.painter_at(rect);
        let wx = b.world_xform();
        if let (Some(_), true) = (&c.part, d.how.skin > 0.0) {
            let to = self.loft_space(d.edit);
            let part = self.world_part(b.id).map(|p| p.transformed(&to));
            let open: Vec<u32> = (d.how.open.iter())
                .filter_map(|f| part.as_ref().and_then(|p| f.resolve(p)))
                .map(|i| i as u32)
                .collect();
            let fill = pal.accent.gamma_multiply(0.35);
            let mut all = egui::Mesh::default();
            let eye = self.camera.eye();
            for (t, _) in (c.tri_face.iter().enumerate()).filter(|(_, f)| open.contains(f)) {
                let v = c.mesh.triangle_vertices(t).map(|v| wx.point(v));
                // (only what looks this way)
                if (v[1] - v[0]).cross(v[2] - v[0]).dot(eye - v[0]) <= 0.0 {
                    continue;
                }
                let on = v.map(|v| self.on_screen(rect, v));
                if let [Some(a), Some(b), Some(c)] = on {
                    let n = all.vertices.len() as u32;
                    [a, b, c]
                        .into_iter()
                        .for_each(|p| all.colored_vertex(p, fill));
                    all.add_triangle(n, n + 1, n + 2);
                }
            }
            painter.add(Shape::mesh(all));
        }
        // the cell in the middle of the body, where the lattice begins
        let (mut lo, mut hi) = (
            Vec3::new(f64::MAX, f64::MAX, f64::MAX),
            Vec3::new(f64::MIN, f64::MIN, f64::MIN),
        );
        for i in 0..8 {
            let (a, b) = c.bounds;
            let pick = |k: usize, l: f64, h: f64| if i >> k & 1 == 0 { l } else { h };
            let p = wx.point(Vec3::new(
                pick(0, a.x, b.x),
                pick(1, a.y, b.y),
                pick(2, a.z, b.z),
            ));
            lo = Vec3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z));
            hi = Vec3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z));
        }
        let from = (lo + hi) * 0.5;
        let s = d.how.stretch.map(|s| s * d.how.size);
        let at = |p: &Vec3| {
            let p = Vec3::new(p.x * s[0], p.y * s[1], p.z * s[2]);
            self.on_screen(rect, from + p)
        };
        let mut lines = Filling::picture(d.how.cell);
        let boxed = lines.len();
        for i in 0..8usize {
            for k in (0..3).filter(|k| i >> k & 1 == 0) {
                let p = |i: usize| {
                    let on = |k: usize| f64::from(u8::from(i >> k & 1 == 1));
                    Vec3::new(on(0), on(1), on(2))
                };
                lines.push(vec![p(i), p(i | 1 << k)]);
            }
        }
        let gold = Color32::from_rgb(255, 170, 40);
        for (wide, by) in [(3.0, Color32::from_black_alpha(110)), (1.6, gold)] {
            for (k, l) in lines.iter().enumerate() {
                let wide = if k < boxed { wide } else { 0.6 * wide };
                if let Some(l) = l.iter().map(at).collect::<Option<Vec<Pos2>>>() {
                    painter.add(Shape::line(l, Stroke::new(wide, by)));
                }
            }
        }
        let corner = at(&Vec3::new(1.0, 1.0, 1.0));
        if let Some(p) = corner {
            let said = crate::units::length(d.how.size);
            painter.text(
                pos2(p.x + 6.0, p.y - 6.0),
                egui::Align2::LEFT_BOTTOM,
                said,
                egui::FontId::proportional(12.0),
                pal.text,
            );
        }
    }

    /// For the pictures: the window's values.
    pub(super) fn show_infill(&mut self, how: impl FnOnce(&mut Infill)) {
        if let Some(d) = &mut self.infill {
            how(&mut d.how);
        }
    }
}

/// A lattice's rows among a body's properties; whether a value changed, and whether its window
/// is asked for.
pub(super) fn infill_rows(ui: &mut egui::Ui, how: &Infill) -> bool {
    ui.label(tr("Cell"));
    ui.label(tr(cell_said(how.cell).0));
    ui.end_row();
    ui.label("");
    let asked = ui.button(tr("Cell, skin and open faces…")).clicked();
    ui.end_row();
    asked
}
