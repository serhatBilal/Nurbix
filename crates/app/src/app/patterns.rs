//! Modify ▸ Feature pattern…: copies of cuts, bosses or holes of the selected body in a row or a
//! grid, around an axis, along an edge, at points, over a face or mirrored across a plane, kept
//! as one step of its history that follows its seeds (see `pattern`). The copies are drawn
//! while the window is open; a click on one's dot leaves it out.

use super::NurbixApp;
use crate::i18n::{tf, tr};
use crate::model::{evaluated, refresh_cache, Geometry, Operand};
use crate::pattern::{Layout, Pattern, PatternKind, Place};
use eframe::egui::{self, Color32, Pos2, Rect, Stroke};
use nurbix_brep::Xform;
use nurbix_nurbs::Vec3;
use std::sync::Arc;

/// "As it is": the direction, axis or plane a pattern being changed has already.
const KEPT: usize = usize::MAX;

/// The Feature pattern window.
pub(super) struct FeaturePatternDialog {
    body: u64,
    /// The pattern being changed: its place in the body's history, and how it was.
    was: Option<(u32, Pattern)>,
    /// What the pattern goes on: the body before it, and where that lies in the body.
    base: Arc<Operand>,
    to: Xform,
    /// The steps that can seed: (place, history entry, copied).
    seeds: Vec<(u32, String, bool)>,
    /// An index into [`KINDS`].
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
    /// At points: the table as typed, the plane its columns lie in, the point it is measured
    /// from (none: the feature itself), and whether a click on the body adds a row.
    table: String,
    table_plane: usize,
    from: Option<[f64; 3]>,
    clicks: bool,
    /// Over a face.
    layout: Layout,
    spacing: f64,
    margin: f64,
    turned: f64,
    /// The face the first feature copied is on, and which feature that is.
    own_face: (Option<u32>, Option<crate::model::FaceRef>),
    /// The copies left out.
    skip: Vec<[i32; 2]>,
    shown: Shown,
}

/// The copies as they are drawn, and the pattern they were found for.
#[derive(Default)]
struct Shown {
    of: Option<Pattern>,
    lines: Vec<Vec<Vec3>>,
    /// Where the dot of the first copied is, and the middle the places are told from.
    spot: Vec3,
    middle: Vec3,
    /// None where the pattern cannot be laid.
    places: Option<Vec<Place>>,
}

const KINDS: [&str; 6] = [
    "Linear",
    "Circular",
    "Mirror",
    "Along an edge",
    "At points",
    "Fill a face",
];

/// The rows of a table typed or pasted: along, up, turned by (degrees). The numbers stand
/// apart by tabs, semicolons or spaces, or else by commas; a first line of headings is passed
/// over. The line that is no point, if there is one.
fn rows(table: &str) -> Result<Vec<[f64; 3]>, usize> {
    let mut out = Vec::new();
    for (i, line) in table.lines().enumerate() {
        let line = line.trim();
        if line.is_empty() {
            continue;
        }
        let gap = |c: char| c == '\t' || c == ';' || c.is_whitespace();
        let cells: Vec<&str> = match line.contains(gap) {
            true => line.split(gap).filter(|c| !c.is_empty()).collect(),
            false => line.split(',').collect(),
        };
        let at = |k: usize| cells.get(k).and_then(|c| crate::units::parse(c));
        let turn = match cells.get(2) {
            Some(t) => t.trim_end_matches('°').replace(',', ".").parse().ok(),
            None => Some(0.0),
        };
        match (at(0), at(1), turn) {
            (Some(x), Some(y), Some(turn)) if cells.len() <= 3 => out.push([x, y, turn]),
            _ if i == 0 => {}
            _ => return Err(i + 1),
        }
    }
    Ok(out)
}

impl NurbixApp {
    /// Opens Modify ▸ Feature pattern… on the selected body, its latest feature the seed.
    pub(super) fn open_feature_pattern(&mut self) {
        if let Some(id) = self.selected {
            self.open_pattern(id, None);
        }
    }

    /// The window for a new pattern on body `id`, or for changing the one that is the step
    /// `place` of its history.
    pub(super) fn open_pattern(&mut self, id: u64, place: Option<u32>) {
        refresh_cache(&self.bodies, &mut self.cache);
        let Some(b) = self.bodies.iter().find(|b| b.id == id) else {
            return;
        };
        let was = place.and_then(|k| match crate::params::node_at(&b.geom, &[k])? {
            Geometry::Pattern { base, how } => Some((k, how.clone(), base.clone())),
            _ => None,
        });
        if place.is_some() && was.is_none() {
            return;
        }
        let (base, to) = match &was {
            Some((k, _, base)) => (
                base.clone(),
                base.xf.then(&crate::pattern::place_of(&b.geom, *k)),
            ),
            None => {
                let geom = b.geom.clone();
                let xf = Xform::IDENTITY;
                (Arc::new(Operand { geom, xf }), xf)
            }
        };
        let steps = crate::model::history(&base.geom);
        let mut seeds: Vec<(u32, String, bool)> = crate::pattern::seeds(&base.geom)
            .into_iter()
            .map(|k| (k, steps.get(k as usize).cloned().unwrap_or_default(), false))
            .collect();
        let Some(last) = seeds.last_mut() else {
            self.status = tr("Feature pattern: the body has no cut, boss or hole to repeat").into();
            return;
        };
        match &was {
            Some((_, how, _)) => {
                let of = how.seeds();
                seeds.iter_mut().for_each(|s| s.2 = of.contains(&s.0));
            }
            None => last.2 = true,
        }
        let bounds = self.cache.get(id).map(|c| c.bounds);
        let centre = bounds.map_or(Vec3::ZERO, |c| b.world_xform().point((c.0 + c.1) * 0.5));
        let size = bounds.map_or(10.0, |c| (c.1 - c.0).length() * b.xf.s);
        // (the copies clear of each other to begin with)
        let broad = seeds.iter().find(|s| s.2).and_then(|(k, ..)| {
            let part = evaluated(&base)?;
            let row = Pattern::new(*k, PatternKind::none());
            let (solids, middle, _) = crate::pattern::laid(&base.geom, &part, &row)?;
            crate::pattern::breadth(&part, &solids, middle)
        });
        let broad = broad.map_or(0.0, |b| 1.25 * b * to.s);
        let per = crate::units::factor();
        let whole = |mm: f64| (mm / per).ceil().max(1.0) * per;
        let step = whole((size / 8.0).max(broad));
        let on_face = self.picked_face_plane().is_some();
        let mut d = FeaturePatternDialog {
            body: id,
            base,
            to,
            seeds,
            kind: 0,
            dir: [0, 1],
            reverse: [false; 2],
            step: [step; 2],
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
            table: String::new(),
            table_plane: if on_face { 3 } else { 0 },
            from: None,
            clicks: true,
            layout: Layout::Staggered,
            spacing: step,
            margin: whole(size / 80.0),
            turned: 0.0,
            own_face: (None, None),
            skip: Vec::new(),
            shown: Shown::default(),
            was: was.map(|(k, how, _)| (k, how)),
        };
        d.take_kept();
        self.feature_pattern = Some(d);
    }

    pub(super) fn feature_pattern_ui(&mut self, ctx: &egui::Context) {
        let Some(mut d) = self.feature_pattern.take() else {
            return;
        };
        let still = |b: &crate::model::Body| {
            let geom = match &d.was {
                Some((k, _)) => match crate::params::node_at(&b.geom, &[*k]) {
                    Some(Geometry::Pattern { base, .. }) => &base.geom,
                    _ => return false,
                },
                None => &b.geom,
            };
            crate::params::line_len(geom) == crate::params::line_len(&d.base.geom)
        };
        if !(self.bodies.iter()).any(|b| b.id == d.body && still(b)) {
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
        let edge = (self.selected_edge.filter(|(id, _)| *id == d.body)).map(|(_, e)| e);
        let face = self.selected_face.filter(|(id, _)| *id == d.body);
        let mut open = true;
        let mut apply = false;
        let mut cancel = false;
        let title = match d.was {
            Some(_) => tr("Change the pattern"),
            None => tr("Feature pattern"),
        };
        crate::ui::task_window(title)
            .open(&mut open)
            .show(ctx, |ui| {
                ui.label(tr("Features to copy"));
                let list = egui::ScrollArea::vertical().max_height(120.0);
                list.id_salt("fpat_seeds").show(ui, |ui| {
                    for (k, name, on) in &mut d.seeds {
                        ui.checkbox(on, format!("{k}. {}", crate::i18n::tr_step(name)));
                    }
                });
                ui.add_space(4.0);
                egui::Grid::new("fpat").num_columns(2).show(ui, |ui| {
                    ui.label(tr("Type"));
                    let was = d.kind;
                    egui::ComboBox::from_id_salt("fpat_kind")
                        .selected_text(tr(KINDS[d.kind]))
                        .show_ui(ui, |ui| {
                            for (i, t) in KINDS.iter().enumerate() {
                                ui.selectable_value(&mut d.kind, i, tr(t));
                            }
                        });
                    if d.kind != was {
                        d.skip.clear();
                    }
                    ui.end_row();
                    d.kind_ui(ui, &axes, &planes, cylinder.is_some(), edge, face.is_some());
                });
                if d.kind == 4 {
                    d.table_ui(ui);
                }
                ui.weak(tr(match d.kind {
                    0 => "The copies go spacing apart along the direction (the edge picked with E, or a reference axis).",
                    1 => "A whole turn shares 360° among the copies; less spreads them over the angle.",
                    2 => "The mirror image of the features across the plane.",
                    3 => "The copies go spacing apart along the edge from the point nearest the feature (0: the rest of the edge, a closed edge all round, shared equally).",
                    4 => "A row for each copy: across, up, and turned by (°) if you like. Paste them from a spreadsheet, or click on the body.",
                    _ => "Copies from the feature on, over the whole face (F2 picks another): none nearer to its outlines or to its other holes than the margin.",
                }));
                if d.kind != 2 {
                    d.count_ui(ui);
                }
                ui.horizontal_wrapped(|ui| {
                    let ready = d.shown.of.is_some() && d.shown.places.is_some();
                    if ui
                        .add_enabled(ready, egui::Button::new(tr("Apply")))
                        .clicked()
                    {
                        apply = true;
                    }
                    if ui.button(tr("Cancel")).clicked() {
                        cancel = true;
                    }
                });
            });
        if d.kind == 5 {
            d.find_own_face();
        }
        let how = self.pattern_asked(&d, &axes, &planes, cylinder);
        d.show(how);
        if apply {
            if let Some(how) = d.shown.of.clone() {
                self.put_pattern(d.body, d.was.map(|w| w.0), how);
            }
            return;
        }
        if open && !cancel {
            self.feature_pattern = Some(d);
        }
    }

    /// The pattern the window describes, in the coordinates of the body it goes on; None while
    /// something is still to be picked.
    fn pattern_asked(
        &self,
        d: &FeaturePatternDialog,
        axes: &[(String, Vec3, Vec3)],
        planes: &[(String, Vec3, Vec3, Vec3)],
        cylinder: Option<(Vec3, Vec3)>,
    ) -> Option<Pattern> {
        let mut seeds: Vec<u32> = d.seeds.iter().filter(|s| s.2).map(|s| s.0).collect();
        if seeds.is_empty() {
            return None;
        }
        let was = d.was.as_ref().map(|w| &w.1);
        let kept = was.map(|w| &w.kind);
        let b = self.bodies.iter().find(|b| b.id == d.body)?;
        let to_local = d.to.then(&b.world_xform()).inverse();
        let unit = |v: Vec3| {
            let l = v.length();
            (l > 1e-12).then(|| v * (1.0 / l))
        };
        let a = |v: Vec3| [v.x, v.y, v.z];
        let local_dir = |v: Vec3| unit(to_local.dir(v)).map(a);
        // (lengths are typed as they are in the model, and kept as in the body)
        let kind = match d.kind {
            0 => {
                let dir = |r: usize| {
                    let turned = |v: [f64; 3]| match d.reverse[r] {
                        true => v.map(|c| -c),
                        false => v,
                    };
                    if d.dir[r] == KEPT {
                        return match kept? {
                            PatternKind::Linear { dir, dir2, .. } => Some(turned([*dir, *dir2][r])),
                            _ => None,
                        };
                    }
                    let (_, _, v) = axes.get(d.dir[r])?;
                    local_dir(*v).map(turned)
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
                let (point, dir) = match (d.axis, kept) {
                    (KEPT, Some(PatternKind::Circular { point, dir, .. })) => (*point, *dir),
                    (KEPT, _) => return None,
                    (i, _) => {
                        let (p, v) = match axes.get(i) {
                            Some((_, _, v)) if i < 3 => {
                                (Vec3::new(d.through[0], d.through[1], d.through[2]), *v)
                            }
                            Some((_, p, v)) => (*p, *v),
                            None => cylinder?,
                        };
                        (a(to_local.point(p)), local_dir(v)?)
                    }
                };
                PatternKind::Circular {
                    point,
                    dir,
                    angle: d.angle,
                    count: d.turns,
                }
            }
            2 => match (d.plane, kept) {
                (KEPT, Some(k @ PatternKind::Mirror { .. })) => k.clone(),
                (KEPT, _) => return None,
                (i, _) => {
                    let (_, o, n, _) = planes.get(i)?;
                    let n = unit(*n)?;
                    let o = if i < 3 { *o + n * d.offset } else { *o };
                    PatternKind::Mirror {
                        point: a(to_local.point(o)),
                        normal: local_dir(n)?,
                    }
                }
            },
            3 => {
                let picked = (self.selected_edge)
                    .filter(|(id, _)| *id == d.body)
                    .and_then(|(id, edge)| {
                        let r = nurbix_brep::EdgeRef::of(&*self.part_of(id)?, edge);
                        // (picked on the body with its pattern: the edge of the one before it)
                        match &d.was {
                            None => Some(r),
                            Some(_) => {
                                let base = evaluated(&d.base)?;
                                Some(nurbix_brep::EdgeRef::of(&base, r.resolve(&base)?))
                            }
                        }
                    });
                let (edge, edge_sig, edge_faces) = match (picked, kept) {
                    (Some(r), _) => (r.index, r.sig, r.faces),
                    (
                        None,
                        Some(PatternKind::Path {
                            edge,
                            edge_sig,
                            edge_faces,
                            ..
                        }),
                    ) => (*edge, *edge_sig, *edge_faces),
                    _ => return None,
                };
                PatternKind::Path {
                    edge,
                    edge_sig,
                    edge_faces,
                    count: d.count[0],
                    spacing: d.step[0],
                    align: d.align,
                }
            }
            4 => {
                let (x, y) = match (d.table_plane, kept) {
                    (KEPT, Some(PatternKind::Points { x, y, .. })) => (*x, *y),
                    (KEPT, _) => return None,
                    (i, _) => {
                        let (_, _, n, x) = planes.get(i)?;
                        let n = unit(*n)?;
                        (local_dir(*x)?, local_dir(n.cross(*x))?)
                    }
                };
                PatternKind::Points {
                    x,
                    y,
                    from: (d.from).map(|p| a(to_local.point(Vec3::new(p[0], p[1], p[2])))),
                    at: rows(&d.table).ok()?,
                }
            }
            _ => {
                let base = evaluated(&d.base)?;
                let picked = self.selected_face.filter(|(id, _)| *id == d.body);
                let picked = picked.and_then(|(id, f)| match &d.was {
                    None => Some(f),
                    Some(_) => crate::seat::face_ref(&*self.part_of(id)?, f)?.resolve(&base),
                });
                let flat = |f: &usize| crate::seat::plane_of(&base, *f).is_some();
                let face = match (picked.filter(flat), kept) {
                    (Some(f), _) => crate::seat::face_ref(&base, f)?,
                    (
                        None,
                        Some(PatternKind::Fill {
                            face,
                            face_at,
                            face_name,
                            ..
                        }),
                    ) => crate::model::FaceRef {
                        index: *face,
                        at: *face_at,
                        name: *face_name,
                    },
                    _ => d.own_face.1?,
                };
                PatternKind::Fill {
                    face: face.index,
                    face_at: face.at,
                    face_name: face.name,
                    layout: d.layout,
                    spacing: d.spacing,
                    margin: d.margin,
                    angle: d.turned,
                }
            }
        };
        Some(Pattern {
            seed: seeds.remove(0),
            more: seeds,
            kind,
            skip: d.skip.clone(),
            at_once: was.is_none_or(|w| w.at_once),
        })
    }

    /// A click in the view while the window is open: on a copy's dot it leaves the copy out or
    /// takes it back, on the body it adds a row to the table of points. Whether it did.
    pub(super) fn pattern_click(&mut self, rect: Rect, p: Pos2) -> bool {
        let Some(d) = &self.feature_pattern else {
            return false;
        };
        let Some(b) = self.bodies.iter().find(|b| b.id == d.body) else {
            return false;
        };
        let world = d.to.then(&b.world_xform());
        let (w, h) = (rect.width() as f64, rect.height() as f64);
        let near = (d.shown.places.iter().flatten())
            .filter_map(|c| {
                let q = (self.camera).project(world.point(c.to.point(d.shown.spot)), w, h)?;
                let q = Pos2::new(rect.left() + q[0] as f32, rect.top() + q[1] as f32);
                Some((q.distance(p), c.key))
            })
            .filter(|(off, _)| *off <= 9.0)
            .min_by(|a, b| a.0.total_cmp(&b.0));
        if let Some((_, key)) = near {
            let Some(d) = &mut self.feature_pattern else {
                return false;
            };
            match d.skip.iter().position(|k| *k == key) {
                Some(i) => {
                    d.skip.remove(i);
                }
                None => d.skip.push(key),
            }
            return true;
        }
        if d.kind != 4 || !d.clicks {
            return false;
        }
        let axes = match (d.table_plane, &d.was) {
            (KEPT, Some((_, w))) => match &w.kind {
                PatternKind::Points { x, y, .. } => {
                    let v = |a: &[f64; 3]| world.dir(Vec3::new(a[0], a[1], a[2]));
                    Some((v(x), v(y)))
                }
                _ => None,
            },
            (i, _) => {
                let planes = self.base_planes();
                planes.get(i).map(|(_, _, n, x)| (*x, n.cross(*x)))
            }
        };
        let (o, dir) = self.view_ray(rect, p);
        let cam = self.camera.clone();
        let project = move |v: Vec3| cam.project(v, w, h);
        let cursor = [(p.x - rect.left()) as f64, (p.y - rect.top()) as f64];
        let shown = self.shown_bodies();
        let at = super::pick_snap(&shown, &self.cache, &project, cursor, 12.0, 6.0)
            .or_else(|| super::pick_hit(&shown, &self.cache, o, dir).map(|(_, at)| at));
        drop(shown);
        let (Some(at), Some((x, y))) = (at, axes) else {
            return false;
        };
        let from = match d.from {
            Some(p) => Vec3::new(p[0], p[1], p[2]),
            None => world.point(d.shown.middle),
        };
        let unit = |v: Vec3| v * (1.0 / v.length().max(1e-300));
        let per = 1.0 / crate::units::factor();
        let one = |v: Vec3| (((at - from).dot(unit(v)) * per * 1000.0).round() / 1000.0) + 0.0;
        let row = format!("{}\t{}", one(x), one(y));
        if let Some(d) = &mut self.feature_pattern {
            if !d.table.is_empty() && !d.table.ends_with('\n') {
                d.table.push('\n');
            }
            d.table += &row;
            d.table.push('\n');
        }
        true
    }

    /// The copies as they will be, drawn over the body, with a dot on each.
    pub(super) fn draw_pattern(&self, ui: &egui::Ui, rect: Rect) {
        let Some(d) = &self.feature_pattern else {
            return;
        };
        let Some(b) = self.bodies.iter().find(|b| b.id == d.body) else {
            return;
        };
        let Some(places) = &d.shown.places else {
            return;
        };
        let world = d.to.then(&b.world_xform());
        let (w, h) = (rect.width() as f64, rect.height() as f64);
        let on = |p: Vec3| -> Option<Pos2> {
            let p = self.camera.project(world.point(p), w, h)?;
            let p = Pos2::new(rect.left() + p[0] as f32, rect.top() + p[1] as f32);
            Some(p)
        };
        let painter = ui.painter_at(rect);
        let orange = Color32::from_rgb(255, 170, 40);
        let line = Stroke::new(1.5_f32, orange);
        let draw = |pts: &[Vec3], to: &dyn Fn(Vec3) -> Vec3| {
            let pts: Option<Vec<Pos2>> = pts.iter().map(|p| on(to(*p))).collect();
            if let Some(pts) = pts {
                painter.add(egui::Shape::line(pts, line));
            }
        };
        if let Some(PatternKind::Mirror { point, normal }) = d.shown.of.as_ref().map(|p| &p.kind) {
            let v = |a: &[f64; 3]| Vec3::new(a[0], a[1], a[2]);
            let (o, n) = (v(point), v(normal));
            let image = |p: Vec3| p - n * (2.0 * (p - o).dot(n));
            d.shown.lines.iter().for_each(|l| draw(l, &image));
            return;
        }
        // (of very many the dots alone)
        let points: usize = d.shown.lines.iter().map(Vec::len).sum();
        let outlined = points * places.len() <= MOST_POINTS;
        for c in places {
            let left_out = d.skip.contains(&c.key);
            if outlined && !left_out {
                for l in &d.shown.lines {
                    draw(l, &|p| c.to.point(p));
                }
            }
            if let Some(at) = on(c.to.point(d.shown.spot)) {
                if left_out {
                    painter.circle_stroke(at, 4.0, Stroke::new(1.5_f32, Color32::GRAY));
                } else {
                    painter.circle_filled(at, 4.0, orange);
                    painter.circle_stroke(at, 4.0, Stroke::new(1.0_f32, Color32::WHITE));
                }
            }
        }
    }

    /// Puts the pattern on body `id` as the newest step of its history.
    pub(super) fn apply_feature_pattern(&mut self, id: u64, seed: u32, kind: PatternKind) {
        self.put_pattern(id, None, Pattern::new(seed, kind));
    }

    /// Puts the pattern on body `id` as the newest step of its history, or in place of the one
    /// at `place`; taken back when it leaves no solid.
    fn put_pattern(&mut self, id: u64, place: Option<u32>, how: Pattern) {
        let before = self.bodies.clone();
        let rev = self.rev();
        let Some(b) = self.bodies.iter_mut().find(|b| b.id == id) else {
            return;
        };
        let name = crate::i18n::tr_step(&how.kind.name());
        let mirror = matches!(how.kind, PatternKind::Mirror { .. });
        match place {
            Some(k) => {
                let Some(Geometry::Pattern { how: old, .. }) =
                    crate::params::node_at_mut(&mut b.geom, &[k])
                else {
                    return;
                };
                *old = how;
                self.status = tf!("{} changed", name);
            }
            None => {
                b.geom = Geometry::Pattern {
                    base: Arc::new(Operand {
                        geom: b.geom.clone(),
                        xf: Xform::IDENTITY,
                    }),
                    how,
                };
                self.status = tf!("{} added", name);
            }
        }
        b.rev = rev;
        self.push_undo(before);
        self.upload_pending = true;
        self.on_trial(vec![id], 0.0, move |app| {
            app.status = tr(match mirror {
                true => {
                    "Feature pattern: this feature cannot be mirrored, or its mirror image fails"
                }
                false => "Feature pattern: a copy leaves the body or fails",
            })
            .into();
        });
    }
}

/// The most points of outlines drawn for the copies.
const MOST_POINTS: usize = 60_000;

impl FeaturePatternDialog {
    /// Takes over what the pattern being changed is like.
    fn take_kept(&mut self) {
        let Some((_, how)) = &self.was else {
            return;
        };
        self.skip = how.skip.clone();
        self.dir = [KEPT, 1];
        self.axis = KEPT;
        self.plane = KEPT;
        self.offset_for = KEPT;
        self.table_plane = KEPT;
        match &how.kind {
            PatternKind::Linear {
                step,
                count,
                step2,
                count2,
                ..
            } => {
                self.kind = 0;
                (self.step, self.count) = ([*step, *step2], [*count, *count2]);
                self.grid = crate::pattern::whole(*count2) > 1;
                if self.grid {
                    self.dir[1] = KEPT;
                }
            }
            PatternKind::Circular { angle, count, .. } => {
                self.kind = 1;
                (self.turns, self.angle) = (*count, *angle);
            }
            PatternKind::Mirror { .. } => self.kind = 2,
            PatternKind::Path {
                count,
                spacing,
                align,
                ..
            } => {
                self.kind = 3;
                (self.count[0], self.step[0], self.align) = (*count, *spacing, *align);
            }
            PatternKind::Points { from, at, .. } => {
                self.kind = 4;
                let per = 1.0 / crate::units::factor();
                for [x, y, turn] in at {
                    let of = |v: f64| crate::units::tidy(v * per);
                    self.table += &format!("{}\t{}", of(*x), of(*y));
                    if *turn != 0.0 {
                        self.table += &format!("\t{turn}");
                    }
                    self.table.push('\n');
                }
                self.from = from.map(|p| {
                    let p = self.to.point(Vec3::new(p[0], p[1], p[2]));
                    [p.x, p.y, p.z]
                });
            }
            PatternKind::Fill {
                layout,
                spacing,
                margin,
                angle,
                ..
            } => {
                self.kind = 5;
                (self.layout, self.spacing) = (*layout, *spacing);
                (self.margin, self.turned) = (*margin, *angle);
            }
        }
        // (what it does not have is chosen as for a new one)
        if self.kind != 0 {
            self.dir = [0, 1];
        }
        if self.kind != 1 {
            self.axis = 2;
        }
        if self.kind != 2 {
            (self.plane, self.offset_for) = (2, KEPT);
        }
        if self.kind != 4 {
            self.table_plane = 0;
        }
    }

    /// Finds the face the first feature copied is on.
    fn find_own_face(&mut self) {
        let seed = self.seeds.iter().find(|s| s.2).map(|s| s.0);
        if self.own_face.0 == seed {
            return;
        }
        let face = seed.and_then(|seed| {
            let base = evaluated(&self.base)?;
            let row = Pattern::new(seed, PatternKind::none());
            let (solids, middle, _) = crate::pattern::laid(&self.base.geom, &base, &row)?;
            let f = crate::pattern::face_under(&base, &solids, middle)?;
            crate::seat::face_ref(&base, f)
        });
        self.own_face = (seed, face);
    }

    /// Finds the copies of `how` for the view, where it is another than the one shown.
    fn show(&mut self, how: Option<Pattern>) {
        if self.shown.of == how {
            return;
        }
        // (a copy left out moves none of the others)
        let same =
            |a: &Pattern, b: &Pattern| (a.seed, &a.more, &a.kind) == (b.seed, &b.more, &b.kind);
        if let (Some(a), Some(b)) = (&self.shown.of, &how) {
            if same(a, b) {
                self.shown.of = how;
                return;
            }
        }
        let laid = how.as_ref().and_then(|how| {
            let part = evaluated(&self.base)?;
            let (solids, middle, places) = crate::pattern::laid(&self.base.geom, &part, how)?;
            let (lines, spot) = crate::pattern::look(&part, &how.seeds(), &solids);
            Some((lines, spot.unwrap_or(middle), middle, places))
        });
        self.shown = match laid {
            Some((lines, spot, middle, places)) => Shown {
                lines,
                spot,
                middle,
                places: Some(places),
                of: how,
            },
            None => Shown {
                of: how,
                ..Shown::default()
            },
        };
        let there = self.shown.places.as_ref();
        if let Some(all) = there {
            self.skip.retain(|k| all.iter().any(|c| c.key == *k));
        }
    }

    /// How many copies there will be, and the ones left out.
    fn count_ui(&mut self, ui: &mut egui::Ui) {
        match &self.shown.places {
            Some(all) => {
                let out = all.iter().filter(|c| self.skip.contains(&c.key)).count();
                ui.horizontal_wrapped(|ui| {
                    ui.label(tf!("{} copies", all.len() - out));
                    if out > 0 {
                        ui.weak(tf!("{} left out", out));
                        if ui.small_button(tr("Take all")).clicked() {
                            self.skip.clear();
                        }
                    }
                });
                if !all.is_empty() {
                    ui.weak(tr("Click the dot of a copy to leave it out."));
                }
            }
            None if self.shown.of.is_some() => {
                let danger = crate::ui::palette(ui.ctx()).danger;
                ui.colored_label(danger, tr("No copies can be laid so."));
            }
            None => {
                ui.weak(tr("Pick what the choice names (E or F2)"));
            }
        }
    }

    /// The table of points.
    fn table_ui(&mut self, ui: &mut egui::Ui) {
        egui::ScrollArea::vertical()
            .id_salt("fpat_table")
            .max_height(150.0)
            .show(ui, |ui| {
                ui.add(
                    egui::TextEdit::multiline(&mut self.table)
                        .font(egui::TextStyle::Monospace)
                        .hint_text("10\t20\n30\t20\n30\t40\t45")
                        .desired_rows(5)
                        .desired_width(f32::INFINITY),
                );
            });
        if let Err(line) = rows(&self.table) {
            let danger = crate::ui::palette(ui.ctx()).danger;
            ui.colored_label(danger, tf!("Line {} is no point", line));
        }
        ui.horizontal_wrapped(|ui| {
            if ui.button(tr("From a file…")).clicked() {
                let picked = rfd::FileDialog::new()
                    .add_filter(tr("Table"), &["csv", "txt", "tsv"])
                    .pick_file();
                if let Some(text) = picked.and_then(|p| std::fs::read(p).ok()) {
                    self.table = String::from_utf8_lossy(&text).into_owned();
                }
            }
            ui.checkbox(&mut self.clicks, tr("A click on the body adds one"));
        });
    }

    /// What the kind chosen asks for.
    fn kind_ui(
        &mut self,
        ui: &mut egui::Ui,
        axes: &[(String, Vec3, Vec3)],
        planes: &[(String, Vec3, Vec3, Vec3)],
        cylinder: bool,
        edge: Option<usize>,
        face: bool,
    ) {
        let d = self;
        let kept = d.was.as_ref().map(|w| &w.1.kind);
        // a choice by its place, with "as it is" where the pattern has one already
        let pick = |ui: &mut egui::Ui, id: &str, at: &mut usize, names: &[String], keep: bool| {
            let name = |i: usize| match names.get(i) {
                Some(n) => tr(n).to_string(),
                None if i == KEPT => tr("as it is").to_string(),
                None => String::new(),
            };
            egui::ComboBox::from_id_salt(id)
                .selected_text(name(*at))
                .show_ui(ui, |ui| {
                    for i in 0..names.len() {
                        ui.selectable_value(at, i, name(i));
                    }
                    if keep {
                        ui.selectable_value(at, KEPT, name(KEPT));
                    }
                });
        };
        let axis_names: Vec<String> = axes.iter().map(|a| a.0.clone()).collect();
        let plane_names: Vec<String> = planes.iter().map(|p| p.0.clone()).collect();
        let count = |ui: &mut egui::Ui, v: &mut f64, least: f64| {
            ui.add(
                egui::DragValue::new(v)
                    .speed(0.05)
                    .range(least..=1000.0)
                    .max_decimals(0),
            );
        };
        match d.kind {
            0 => {
                let keep = matches!(kept, Some(PatternKind::Linear { .. }));
                for r in 0..2 {
                    if r == 1 {
                        ui.label("");
                        ui.checkbox(&mut d.grid, tr("Second direction (a grid)"));
                        ui.end_row();
                        if !d.grid {
                            break;
                        }
                    }
                    ui.label(if r == 0 {
                        tr("Direction")
                    } else {
                        tr("Direction 2")
                    });
                    ui.horizontal(|ui| {
                        let id = format!("fpat_dir{r}");
                        pick(ui, &id, &mut d.dir[r], &axis_names, keep);
                        ui.checkbox(&mut d.reverse[r], tr("reverse"));
                    });
                    ui.end_row();
                    ui.label(tr("Spacing, count"));
                    ui.horizontal(|ui| {
                        ui.add(crate::units::len(&mut d.step[r]).speed(0.1));
                        count(ui, &mut d.count[r], 1.0);
                    });
                    ui.end_row();
                }
            }
            1 => {
                let mut names = axis_names;
                names.push(match cylinder {
                    true => "the picked cylinder or cone (F2)".into(),
                    false => "the picked cylinder or cone (none: F2)".into(),
                });
                let keep = matches!(kept, Some(PatternKind::Circular { .. }));
                ui.label(tr("Axis"));
                pick(ui, "fpat_axis", &mut d.axis, &names, keep);
                ui.end_row();
                if d.axis < 3 {
                    ui.label(tr("Through X Y Z"));
                    ui.horizontal(|ui| {
                        for v in &mut d.through {
                            ui.add(crate::units::len(v).speed(0.1));
                        }
                    });
                    ui.end_row();
                }
                ui.label(tr("Count, angle"));
                ui.horizontal(|ui| {
                    count(ui, &mut d.turns, 2.0);
                    ui.add(
                        egui::DragValue::new(&mut d.angle)
                            .speed(1.0)
                            .range(-360.0..=360.0)
                            .suffix("°"),
                    );
                });
                ui.end_row();
            }
            2 => {
                let keep = matches!(kept, Some(PatternKind::Mirror { .. }));
                ui.label(tr("Plane"));
                pick(ui, "fpat_plane", &mut d.plane, &plane_names, keep);
                ui.end_row();
                if d.plane < 3 {
                    ui.label(tr("At (along its normal)"));
                    ui.add(crate::units::len(&mut d.offset).speed(0.1));
                    ui.end_row();
                }
            }
            3 => {
                ui.label(tr("Edge"));
                ui.label(match edge {
                    Some(e) => tf!("edge {} (picked with E)", e),
                    None if matches!(kept, Some(PatternKind::Path { .. })) => tr("as it is").into(),
                    None => tr("none: pick an edge of the body with E").into(),
                });
                ui.end_row();
                ui.label(tr("Spacing, count"));
                ui.horizontal(|ui| {
                    ui.add(
                        crate::units::len(&mut d.step[0])
                            .speed(0.1)
                            .range(0.0..=1e9),
                    );
                    count(ui, &mut d.count[0], 1.0);
                });
                ui.end_row();
                ui.label("");
                ui.checkbox(&mut d.align, tr("Turn with the edge"));
                ui.end_row();
            }
            4 => {
                let keep = matches!(kept, Some(PatternKind::Points { .. }));
                ui.label(tr("Plane"));
                pick(
                    ui,
                    "fpat_table_plane",
                    &mut d.table_plane,
                    &plane_names,
                    keep,
                );
                ui.end_row();
                ui.label(tr("Measured from"));
                let mut own = d.from.is_some();
                egui::ComboBox::from_id_salt("fpat_from")
                    .selected_text(match own {
                        true => tr("a point"),
                        false => tr("the feature"),
                    })
                    .show_ui(ui, |ui| {
                        ui.selectable_value(&mut own, false, tr("the feature"));
                        ui.selectable_value(&mut own, true, tr("a point"));
                    });
                if own != d.from.is_some() {
                    d.from = own.then_some([0.0; 3]);
                }
                ui.end_row();
                if let Some(p) = &mut d.from {
                    ui.label(tr("Point X Y Z"));
                    ui.horizontal(|ui| {
                        for v in p {
                            ui.add(crate::units::len(v).speed(0.1));
                        }
                    });
                    ui.end_row();
                }
            }
            _ => {
                ui.label(tr("Face"));
                ui.label(tr(match (face, kept) {
                    (true, _) => "the picked face (F2)",
                    (false, Some(PatternKind::Fill { .. })) => "as it is",
                    _ => "the one the feature is on",
                }));
                ui.end_row();
                ui.label(tr("Layout"));
                let name = |l: Layout| match l {
                    Layout::Staggered => tr("Staggered rows"),
                    Layout::Square => tr("Squares"),
                    Layout::Rings => tr("Rings"),
                };
                let was = d.layout;
                egui::ComboBox::from_id_salt("fpat_layout")
                    .selected_text(name(d.layout))
                    .show_ui(ui, |ui| {
                        for l in [Layout::Staggered, Layout::Square, Layout::Rings] {
                            ui.selectable_value(&mut d.layout, l, name(l));
                        }
                    });
                if d.layout != was {
                    d.skip.clear();
                }
                ui.end_row();
                ui.label(tr("Spacing"));
                ui.add(
                    crate::units::len(&mut d.spacing)
                        .speed(0.1)
                        .range(1e-3..=1e9),
                );
                ui.end_row();
                ui.label(tr("Margin"));
                ui.add(crate::units::len(&mut d.margin).speed(0.1).range(0.0..=1e9));
                ui.end_row();
                ui.label(tr("Rows turned by"));
                ui.add(
                    egui::DragValue::new(&mut d.turned)
                        .speed(1.0)
                        .range(-360.0..=360.0)
                        .suffix("°"),
                );
                ui.end_row();
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::rows;

    #[test]
    fn a_table_is_read_however_its_numbers_stand_apart() {
        let want = Ok(vec![[10.0, 20.0, 0.0], [30.5, -4.0, 45.0]]);
        assert_eq!(rows("10\t20\n30.5\t-4\t45\n"), want);
        assert_eq!(rows("X;Y;Angle\r\n10;20\r\n30,5;-4;45\r\n"), want);
        assert_eq!(rows("x,y\n10,20\n\n30.5,-4,45°"), want);
        assert_eq!(rows("10  20\n30,5 -4 45"), want);
        assert_eq!(rows(""), Ok(vec![]));
        assert_eq!(rows("1 2\n3\n"), Err(2));
        assert_eq!(rows("1 2 3\n1 2 3 4"), Err(2));
    }
}
