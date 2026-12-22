//! File ▸ Export drawing: first-angle technical drawing of the visible bodies (SVG, DXF or PDF),
//! dimensioned from their exact faces, with datums and geometric tolerances for a single part.
//! The tolerance values are the project's (saved with it), set in the Drawing window.

use super::NurbixApp;
use crate::i18n::{tf, tr};
use crate::model::{refresh_cache, BuiltCache};
use eframe::egui;
use nurbix_mesh::drawing::{
    add_broken, add_views, layout_annotated, standard_views, to_dxf, to_pdf, to_svg, Annotations,
    Body, Broken, Detail, DimStyle, Edit, Kind, Removal, Section, Setup, Sheet, Symbol, SymbolKind,
    Tolerances, View, ViewSpec, WeldKind,
};
use nurbix_mesh::TriMesh;
use nurbix_nurbs::Vec3;

/// General tolerance classes offered (ISO 2768-1 linear and angular, -2 geometrical).
const GENERAL: [&str; 4] = ["ISO 2768-fH", "ISO 2768-mK", "ISO 2768-cL", "ISO 2768-vL"];

/// What a drawing is written as.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum DrawingFormat {
    Svg,
    Dxf,
    Pdf,
}

impl DrawingFormat {
    /// The format a file's name asks for: by its extension, SVG unless DXF or PDF.
    pub(crate) fn of_path(p: &std::path::Path) -> Self {
        let ext = p
            .extension()
            .map(|e| e.to_string_lossy().to_ascii_lowercase())
            .unwrap_or_default();
        match ext.as_str() {
            "dxf" => DrawingFormat::Dxf,
            "pdf" => DrawingFormat::Pdf,
            _ => DrawingFormat::Svg,
        }
    }
}

/// The drawing file (`format`) of the visible bodies made with `setup` (tolerance values,
/// section and detail views); `None` when nothing is shown. `cache` must be up to date.
pub(crate) fn drawing_file_of(
    bodies: &[crate::model::Body],
    cache: &BuiltCache,
    setup: &Setup,
    title: &str,
    format: DrawingFormat,
) -> Option<Vec<u8>> {
    let (views, ann) = drawing_views_of(bodies, cache, setup)?;
    let sheet = sheet_of(&views, &ann, setup, title);
    Some(match format {
        DrawingFormat::Svg => to_svg(&sheet).into_bytes(),
        DrawingFormat::Dxf => to_dxf(&sheet).into_bytes(),
        DrawingFormat::Pdf => to_pdf(&sheet, title),
    })
}

/// The sheet of `views` with what was changed by hand: the title block's fields, the views
/// moved, the dimensions and callouts hidden or moved.
pub(crate) fn sheet_of(views: &[View], ann: &Annotations, setup: &Setup, title: &str) -> Sheet {
    let ann = Annotations {
        tolerances: setup.tolerances.clone(),
        title: setup.title.clone(),
        offsets: setup.offsets.clone(),
        edits: setup.edits.clone(),
        dim_style: setup.dim_style,
        symbols: setup.symbols.clone(),
        ..ann.clone()
    };
    layout_annotated(views, &ann, title)
}

/// The views of the visible bodies (the standard ones, the section and the detail asked for)
/// with what they are annotated with; `None` when nothing is shown. This is the slow part of
/// a drawing: lines are sorted into visible and hidden.
pub(crate) fn drawing_views_of(
    bodies: &[crate::model::Body],
    cache: &BuiltCache,
    setup: &Setup,
) -> Option<(Vec<View>, Annotations)> {
    let mut meshes: Vec<(TriMesh, Vec<Vec<Vec3>>)> = Vec::new();
    // the exact boundary of each, where it has one (in world coordinates)
    let mut parts: Vec<Option<nurbix_brep::topo::Part>> = Vec::new();
    // the body each mesh is of
    let mut mesh_of: Vec<usize> = Vec::new();
    let mut ann = Annotations::default();
    for (bi, b) in bodies.iter().enumerate().filter(|(_, b)| b.visible) {
        let Some(built) = cache.get(b.id) else {
            continue;
        };
        let wx = b.world_xform();
        if let Some(part) = &built.part {
            ann.features
                .extend(nurbix_brep::drawing_features(part, &built.mesh, &wx));
        }
        ann.holes.extend(crate::hole::notes(&b.geom, &wx));
        let mesh = TriMesh {
            vertices: built.mesh.vertices.iter().map(|v| wx.point(*v)).collect(),
            normals: Vec::new(),
            triangles: built.mesh.triangles.clone(),
        };
        let edges = built
            .edges
            .iter()
            .map(|[a, c]| vec![wx.point(*a), wx.point(*c)])
            .collect();
        meshes.push((mesh, edges));
        parts.push(built.part.as_ref().map(|p| p.transformed(&wx)));
        mesh_of.push(bi);
    }
    if meshes.iter().all(|(m, _)| m.triangles.is_empty()) {
        return None;
    }
    let views_of: Vec<Body> = meshes
        .iter()
        .map(|(m, e)| Body { mesh: m, edges: e })
        .collect();
    // the standard views exactly: the boundaries' edges and outlines; bodies with none by
    // their triangles
    let hlr_bodies: Vec<nurbix_brep::hlr::HlrBody> = meshes
        .iter()
        .zip(&parts)
        .map(|((m, e), p)| match p {
            Some(p) => nurbix_brep::hlr::HlrBody::Brep(p),
            None => nurbix_brep::hlr::HlrBody::Mesh { mesh: m, edges: e },
        })
        .collect();
    let scene = nurbix_brep::hlr::prepare(&hlr_bodies);
    let mut views: Vec<_> = standard_views()
        .iter()
        .map(|s| nurbix_brep::hlr::view(&scene, s))
        .collect();
    add_views(
        &views_of,
        &mut views,
        &mut ann,
        setup.section.as_ref(),
        setup.detail.as_ref(),
    );
    // an auxiliary view, exact, looking square onto an inclined face
    if let Some(d) = setup.auxiliary {
        let dir = Vec3::new(d[0], d[1], d[2]);
        if dir.length() > 1e-9 {
            let dir = dir * (1.0 / dir.length());
            let up = if dir.z.abs() > 0.99 {
                Vec3::new(0.0, 1.0, 0.0)
            } else {
                Vec3::new(0.0, 0.0, 1.0)
            };
            let spec = ViewSpec {
                name: "Auxiliary C",
                dir,
                up,
            };
            views.push(nurbix_brep::hlr::view(&scene, &spec));
        }
    }
    if let Some(b) = &setup.broken {
        add_broken(&mut views, b);
    }
    // one part gets its features dimensioned and toleranced; several, as an assembly
    // drawing, only their overall sizes
    ann.gdt = meshes.len() == 1;
    if !ann.gdt {
        ann.features.clear();
        ann.holes.clear();
        ann.parts = parts_list(bodies, cache, &meshes, &mesh_of);
    }
    Some((views, ann))
}

/// The drawing shown in the Drawing window: the views (kept while the model and the views
/// asked for stay the same) and the sheet laid out from them.
#[derive(Default)]
pub(crate) struct Preview {
    /// What the views were made of: the visible bodies as they stood, the section and detail.
    made_of: String,
    views: Option<(Vec<View>, Annotations)>,
    /// The setup the sheet was laid out with.
    laid: Option<Setup>,
    sheet: Sheet,
    /// The item picked: its view and key.
    picked: Option<(String, String)>,
    /// What is being dragged: a view (its name and offset at the start) or an item (its
    /// index in the sheet and shift at the start), and the pointer's place then (sheet mm).
    drag: Option<(Dragged, [f64; 2])>,
    /// The views being worked out, and what of.
    job: Option<(String, std::sync::mpsc::Receiver<Views>)>,
}

type Views = Option<(Vec<View>, Annotations)>;

#[derive(Clone)]
enum Dragged {
    View(String, [f64; 2]),
    Item(String, String, bool, f64),
}

/// The box of an item's lines and texts on the sheet: `[x0, y0, x1, y1]`.
fn item_box(sheet: &Sheet, it: &nurbix_mesh::drawing::Item) -> Option<[f64; 4]> {
    let mut b = [f64::MAX, f64::MAX, f64::MIN, f64::MIN];
    let mut add = |p: [f64; 2]| {
        b = [
            b[0].min(p[0]),
            b[1].min(p[1]),
            b[2].max(p[0]),
            b[3].max(p[1]),
        ];
    };
    for l in &sheet.lines[it.lines[0]..it.lines[1]] {
        add(l.a);
        add(l.b);
    }
    for t in &sheet.texts[it.texts[0]..it.texts[1]] {
        add(t.at);
        add([t.at[0] + t.height, t.at[1] + t.height]);
    }
    (b[2] >= b[0]).then_some(b)
}

/// The parts list of an assembly drawing: a row per line of the bill of materials, its
/// balloon pointing at a point of one of its bodies seen in the isometric view.
fn parts_list(
    bodies: &[crate::model::Body],
    cache: &BuiltCache,
    meshes: &[(TriMesh, Vec<Vec<Vec3>>)],
    mesh_of: &[usize],
) -> Vec<nurbix_mesh::drawing::PartRow> {
    let (lines, of) = crate::model::bom_groups(bodies, |b| {
        if b.density == super::properties::UNSET {
            return None;
        }
        let built = cache.get(b.id)?;
        Some(built.measures().volume * b.xf.s.powi(3) * b.density)
    });
    let iso = standard_views()[3];
    let dir = iso.dir * (1.0 / iso.dir.length());
    let right = dir.cross(iso.up);
    let right = right * (1.0 / right.length());
    let up = right.cross(dir);
    let bounds: Vec<Option<(Vec3, Vec3)>> = meshes.iter().map(|(m, _)| m.bounds()).collect();
    let size = bounds
        .iter()
        .flatten()
        .map(|(lo, hi)| (*hi - *lo).length())
        .fold(1.0, f64::max);
    // seen: no body in front of it, toward the viewer
    let seen = |p: Vec3| {
        let o = p - dir * (1e-6 * size);
        let back = dir * -1.0;
        !meshes.iter().zip(&bounds).any(|((m, _), b)| {
            b.is_some_and(|(lo, hi)| ray_box(o, back, lo, hi))
                && (0..m.triangles.len()).any(|t| ray_hits(o, back, m.triangle_vertices(t)))
        })
    };
    lines
        .iter()
        .enumerate()
        .map(|(i, l)| {
            // the first of its bodies with a point in sight, nearest its middle in the view
            let anchor = mesh_of
                .iter()
                .enumerate()
                .filter(|(_, &bi)| of[bi] == Some(i))
                .find_map(|(k, _)| {
                    let (m, _) = &meshes[k];
                    let (lo, hi) = bounds[k]?;
                    let mid = (lo + hi) * 0.5;
                    let flat = |p: &Vec3| {
                        let d = *p - mid;
                        d.dot(right).hypot(d.dot(up))
                    };
                    let mut pts: Vec<Vec3> = m.vertices.clone();
                    pts.sort_by(|a, b| flat(a).total_cmp(&flat(b)));
                    pts.dedup_by(|a, b| (*a - *b).length() < 1e-9 * size);
                    pts.iter()
                        .take(60)
                        .copied()
                        .find(|p| seen(*p))
                        .or(pts.first().copied())
                });
            nurbix_mesh::drawing::PartRow {
                item: i + 1,
                qty: l.qty,
                name: l.name.clone(),
                material: super::properties::material_name(l.density).to_string(),
                anchor,
            }
        })
        .collect()
}

/// Whether the ray from `o` along `d` meets the box from `lo` to `hi`.
fn ray_box(o: Vec3, d: Vec3, lo: Vec3, hi: Vec3) -> bool {
    let (mut t0, mut t1) = (0.0f64, f64::MAX);
    for (o, d, lo, hi) in [
        (o.x, d.x, lo.x, hi.x),
        (o.y, d.y, lo.y, hi.y),
        (o.z, d.z, lo.z, hi.z),
    ] {
        if d.abs() < 1e-300 {
            if o < lo || o > hi {
                return false;
            }
            continue;
        }
        let (a, b) = ((lo - o) / d, (hi - o) / d);
        t0 = t0.max(a.min(b));
        t1 = t1.min(a.max(b));
    }
    t0 <= t1
}

/// Whether the ray from `o` along `d` crosses the triangle ahead of `o` (Möller–Trumbore).
fn ray_hits(o: Vec3, d: Vec3, [a, b, c]: [Vec3; 3]) -> bool {
    let (e1, e2) = (b - a, c - a);
    let p = d.cross(e2);
    let det = e1.dot(p);
    if det.abs() < 1e-300 {
        return false;
    }
    let inv = 1.0 / det;
    let s = o - a;
    let u = s.dot(p) * inv;
    if !(0.0..=1.0).contains(&u) {
        return false;
    }
    let q = s.cross(e1);
    let v = d.dot(q) * inv;
    v >= 0.0 && u + v <= 1.0 && e2.dot(q) * inv > 0.0
}

impl Preview {
    /// The sheet drawn to fit what is left of `ui`; dragging a view moves it (`offsets`),
    /// dragging a dimension moves its line (`edits`), a click picks a dimension or callout.
    fn show(
        &mut self,
        ui: &mut egui::Ui,
        offsets: &mut Vec<(String, [f64; 2])>,
        edits: &mut Vec<Edit>,
    ) {
        use egui::{pos2, Color32, Pos2, Sense, Stroke};
        let sheet = &self.sheet;
        let avail = ui.available_size();
        if sheet.width <= 0.0 {
            ui.weak(tr("Nothing to draw"));
            return;
        }
        let k = ((avail.x - 4.0) / sheet.width as f32)
            .min((avail.y - 4.0) / sheet.height as f32)
            .max(0.2);
        let size = egui::vec2(sheet.width as f32 * k, sheet.height as f32 * k);
        let (rect, resp) = ui.allocate_exact_size(size, Sense::click_and_drag());
        let painter = ui.painter_at(rect);
        painter.rect_filled(rect, 0.0, Color32::WHITE);
        let to = |p: [f64; 2]| -> Pos2 {
            pos2(
                rect.left() + p[0] as f32 * k,
                rect.bottom() - p[1] as f32 * k,
            )
        };
        let from = |p: Pos2| -> [f64; 2] {
            [
                ((p.x - rect.left()) / k) as f64,
                ((rect.bottom() - p.y) / k) as f64,
            ]
        };
        // what is picked is drawn in the accent colour
        let picked = self
            .picked
            .as_ref()
            .and_then(|(v, key)| sheet.items.iter().find(|i| i.view == *v && i.key == *key));
        let in_pick = |range: [usize; 2], i: usize| i >= range[0] && i < range[1];
        let ink = Color32::from_gray(30);
        let accent = Color32::from_rgb(0, 110, 220);
        for (i, l) in sheet.lines.iter().enumerate() {
            let color = if picked.is_some_and(|p| in_pick(p.lines, i)) {
                accent
            } else {
                ink
            };
            let (a, b) = (to(l.a), to(l.b));
            match l.kind {
                Kind::Visible => {
                    painter.line_segment([a, b], Stroke::new((0.5 * k).max(1.2), color));
                }
                Kind::Thin => {
                    painter.line_segment([a, b], Stroke::new((0.18 * k).max(0.6), color));
                }
                Kind::Hidden => {
                    painter.extend(egui::Shape::dashed_line(
                        &[a, b],
                        Stroke::new((0.25 * k).max(0.6), color),
                        2.0 * k,
                        1.0 * k,
                    ));
                }
                Kind::Center => {
                    painter.extend(egui::Shape::dashed_line_with_offset(
                        &[a, b],
                        Stroke::new((0.18 * k).max(0.6), color),
                        &[6.0 * k, 0.8 * k],
                        &[1.2 * k, 1.2 * k],
                        0.0,
                    ));
                }
            }
        }
        // the views' arcs, as chords a tenth of a sheet millimetre off them at most
        for a in &sheet.arcs {
            let pts: Vec<egui::Pos2> = a.polyline(0.1).into_iter().map(to).collect();
            match a.kind {
                Kind::Hidden => painter.extend(egui::Shape::dashed_line(
                    &pts,
                    Stroke::new((0.25 * k).max(0.6), ink),
                    2.0 * k,
                    1.0 * k,
                )),
                Kind::Visible => {
                    painter.add(egui::Shape::line(pts, Stroke::new((0.5 * k).max(1.2), ink)));
                }
                _ => {
                    painter.add(egui::Shape::line(
                        pts,
                        Stroke::new((0.18 * k).max(0.6), ink),
                    ));
                }
            }
        }
        for (i, t) in sheet.solids.iter().enumerate() {
            let color = if picked.is_some_and(|p| in_pick(p.solids, i)) {
                accent
            } else {
                ink
            };
            painter.add(egui::Shape::convex_polygon(
                t.iter().map(|p| to(*p)).collect(),
                color,
                Stroke::NONE,
            ));
        }
        for (i, t) in sheet.texts.iter().enumerate() {
            let color = if picked.is_some_and(|p| in_pick(p.texts, i)) {
                accent
            } else {
                ink
            };
            // the height given is that of the capitals: the font's size is larger
            let px = (t.height as f32 * k * 1.38).max(4.0);
            let galley =
                painter.layout_no_wrap(t.text.clone(), egui::FontId::proportional(px), color);
            let (w, rise) = (galley.size().x, px * 0.78);
            let at = to(t.at);
            let shift = if t.centred { 0.5 * w } else { 0.0 };
            if t.angle.abs() > 1.0 {
                // turned to read from the right: upwards on the sheet
                let pos = pos2(at.x - rise, at.y + shift);
                painter.add(
                    egui::epaint::TextShape::new(pos, galley, color)
                        .with_angle(-(t.angle as f32).to_radians()),
                );
            } else {
                painter.galley(pos2(at.x - shift, at.y - rise), galley, color);
            }
        }
        // what lies under the pointer: an item first (its box, a little larger), then a view
        let hit = |p: [f64; 2]| -> Option<Dragged> {
            for it in &sheet.items {
                let Some(b) = item_box(sheet, it) else {
                    continue;
                };
                if p[0] >= b[0] - 1.5
                    && p[0] <= b[2] + 1.5
                    && p[1] >= b[1] - 1.5
                    && p[1] <= b[3] + 1.5
                {
                    let shift = edits
                        .iter()
                        .find(|e| e.view == it.view && e.key == it.key)
                        .map_or(0.0, |e| e.shift);
                    return Some(Dragged::Item(
                        it.view.clone(),
                        it.key.clone(),
                        it.vertical,
                        shift,
                    ));
                }
            }
            sheet
                .frames
                .iter()
                .find(|f| {
                    p[0] >= f.min[0] && p[0] <= f.max[0] && p[1] >= f.min[1] && p[1] <= f.max[1]
                })
                .map(|f| {
                    let o = offsets
                        .iter()
                        .find(|(n, _)| *n == f.name)
                        .map_or([0.0; 2], |(_, d)| *d);
                    Dragged::View(f.name.clone(), o)
                })
        };
        let pointer = resp.interact_pointer_pos().or(resp.hover_pos()).map(from);
        let under: Option<Dragged> = pointer.and_then(hit);
        if resp.drag_started() {
            self.drag = under.clone().zip(pointer);
            if let Some((Dragged::Item(v, key, ..), _)) = &self.drag {
                self.picked = Some((v.clone(), key.clone()));
            }
        }
        if resp.clicked() {
            self.picked = match under.clone() {
                Some(Dragged::Item(v, key, ..)) => Some((v, key)),
                _ => None,
            };
        }
        if let (Some((what, start)), Some(now)) = (&self.drag, pointer) {
            let d = [now[0] - start[0], now[1] - start[1]];
            match what {
                Dragged::View(name, o) => {
                    offsets.retain(|(n, _)| n != name);
                    let moved = [o[0] + d[0], o[1] + d[1]];
                    if moved[0].abs() + moved[1].abs() > 1e-6 {
                        offsets.push((name.clone(), moved));
                    }
                }
                Dragged::Item(v, key, vertical, shift) => {
                    let movable = sheet
                        .items
                        .iter()
                        .any(|i| i.view == *v && i.key == *key && i.movable);
                    if movable {
                        let moved = shift + if *vertical { d[0] } else { d[1] };
                        edits.retain(|e| !(e.view == *v && e.key == *key));
                        if moved.abs() > 1e-6 {
                            edits.push(Edit {
                                view: v.clone(),
                                key: key.clone(),
                                hidden: false,
                                shift: moved,
                            });
                        }
                    }
                }
            }
        }
        if resp.drag_stopped() {
            self.drag = None;
        }
        if resp.hovered() && under.is_some() {
            ui.ctx().set_cursor_icon(egui::CursorIcon::Grab);
        }
    }
}

impl NurbixApp {
    /// The drawing file (`format`) of the visible bodies; `None` when nothing is shown.
    pub(super) fn drawing_file(&mut self, title: &str, format: DrawingFormat) -> Option<Vec<u8>> {
        refresh_cache(&self.bodies, &mut self.cache);
        drawing_file_of(
            &self.bodies,
            &self.cache,
            &self.settings.drawing,
            title,
            format,
        )
    }

    /// The Drawing window: the tolerance values written on the drawing, then the file.
    pub(super) fn drawing_ui(&mut self, ctx: &egui::Context) {
        if !self.drawing_open {
            return;
        }
        let mut open = true;
        let mut export = false;
        let before = self.settings.drawing.clone();
        self.refresh_preview();
        let mut preview = std::mem::take(&mut self.drawing_preview);
        // the direction looking square onto the selected planar face, for an auxiliary view
        let face_dir = self.selected_face.and_then(|(id, f)| {
            let b = self.bodies.iter().find(|b| b.id == id)?;
            match crate::model::face_plane(b, self.cache.get(id)?, f)? {
                crate::sketch::SketchPlane::Custom { normal, .. } => Some(normal.map(|v| -v)),
                _ => None,
            }
        });
        let Setup {
            tolerances: t,
            section,
            detail,
            title,
            offsets,
            edits,
            auxiliary,
            broken,
            dim_style,
            symbols,
        } = &mut self.settings.drawing;
        crate::ui::task_window(tr("Drawing"))
            .open(&mut open)
            .show(ctx, |ui| {
                ui.label(tr(
                    "Tolerances written on the drawing of a single part (mm):",
                ));
                egui::Grid::new("drawing_tol")
                    .num_columns(2)
                    .show(ui, |ui| {
                        ui.label(tr("Position Ø (holes, bosses)"));
                        ui.add(
                            egui::DragValue::new(&mut t.position)
                                .speed(0.005)
                                .range(0.001..=10.0)
                                .max_decimals(3),
                        );
                        ui.end_row();
                        ui.label(tr("Flatness (datum A)"));
                        ui.add(
                            egui::DragValue::new(&mut t.flatness)
                                .speed(0.005)
                                .range(0.001..=10.0)
                                .max_decimals(3),
                        );
                        ui.end_row();
                        ui.label(tr("Perpendicularity (B, C)"));
                        ui.add(
                            egui::DragValue::new(&mut t.perpendicularity)
                                .speed(0.005)
                                .range(0.001..=10.0)
                                .max_decimals(3),
                        );
                        ui.end_row();
                        ui.label(tr("General tolerances"));
                        egui::ComboBox::from_id_salt("drawing_general")
                            .selected_text(t.general.clone())
                            .show_ui(ui, |ui| {
                                for g in GENERAL {
                                    ui.selectable_value(&mut t.general, g.to_string(), g);
                                }
                            });
                        ui.end_row();
                        ui.label(tr("Note as written"));
                        ui.add(egui::TextEdit::singleline(&mut t.general).desired_width(150.0));
                        ui.end_row();
                    });
                ui.separator();
                // a section: the model cut along a line of the front view
                let mut on = section.is_some();
                ui.checkbox(&mut on, tr("Section view A-A"))
                    .on_hover_text(tr(
                        "the model cut by a plane square to the front view, the cut faces hatched",
                    ));
                if on != section.is_some() {
                    *section = on.then_some(Section {
                        horizontal: false,
                        at: None,
                        flip: false,
                        step: None,
                        bend: None,
                    });
                }
                if let Some(s) = section {
                    ui.horizontal_wrapped(|ui| {
                        ui.radio_value(&mut s.horizontal, false, tr("vertical cut"));
                        ui.radio_value(&mut s.horizontal, true, tr("horizontal cut"));
                        ui.checkbox(&mut s.flip, tr("other side"));
                    });
                    ui.horizontal_wrapped(|ui| {
                        let mut middle = s.at.is_none();
                        ui.checkbox(&mut middle, tr("through the middle"));
                        if middle {
                            s.at = None;
                        } else {
                            let at = s.at.get_or_insert(0.0);
                            ui.label(if s.horizontal { "Z" } else { "X" });
                            ui.add(egui::DragValue::new(at).speed(0.5).max_decimals(3));
                        }
                    });
                    // a stepped (offset) cut: the plane moves at a point along the line
                    let mut stepped = s.step.is_some();
                    ui.checkbox(&mut stepped, tr("stepped"))
                        .on_hover_text(tr(
                            "the cutting plane steps across at a point along the line, to pass through features not in one plane",
                        ));
                    if stepped != s.step.is_some() {
                        s.step = stepped.then(|| [0.0, s.at.unwrap_or(0.0)]);
                    }
                    // an aligned cut: the line bends at a point, the arm past it turned back
                    let mut bent = s.bend.is_some();
                    ui.add_enabled_ui(s.step.is_none(), |ui| {
                        ui.checkbox(&mut bent, tr("aligned"))
                            .on_hover_text(tr(
                                "the cutting line bends at a point (through a hub, say) and the arm past it is turned into the plane of the first",
                            ));
                    });
                    if bent != s.bend.is_some() {
                        s.bend = bent.then_some([0.0, 30.0]);
                    }
                    if let (Some(bd), None) = (s.bend.as_mut(), s.step) {
                        ui.horizontal_wrapped(|ui| {
                            ui.label(tr("bends at"));
                            ui.label(if s.horizontal { "X" } else { "Z" });
                            ui.add(egui::DragValue::new(&mut bd[0]).speed(0.5).max_decimals(3));
                            ui.label(tr("by"));
                            ui.add(egui::DragValue::new(&mut bd[1]).speed(0.5).range(-80.0..=80.0).suffix("°"));
                        });
                    }
                    if let Some(st) = s.step.as_mut() {
                        ui.horizontal_wrapped(|ui| {
                            ui.label(tr("steps at"));
                            ui.label(if s.horizontal { "X" } else { "Z" });
                            ui.add(egui::DragValue::new(&mut st[0]).speed(0.5).max_decimals(3));
                            ui.label(tr("then at"));
                            ui.label(if s.horizontal { "Z" } else { "X" });
                            ui.add(egui::DragValue::new(&mut st[1]).speed(0.5).max_decimals(3));
                        });
                    }
                }
                // a detail: a round piece of a view, larger
                let mut on = detail.is_some();
                ui.checkbox(&mut on, tr("Detail view B"))
                    .on_hover_text(tr("a round piece of a view drawn larger"));
                if on != detail.is_some() {
                    *detail = on.then(Detail::default);
                }
                if let Some(d) = detail {
                    egui::Grid::new("drawing_detail")
                        .num_columns(2)
                        .show(ui, |ui| {
                            ui.label(tr("Of the view"));
                            ui.horizontal(|ui| {
                                for (k, name) in ["Front", "Top", "Left"].iter().enumerate() {
                                    ui.radio_value(&mut d.view, k, tr(name));
                                }
                            });
                            ui.end_row();
                            ui.label(tr("Centre (% of width, height)"));
                            ui.horizontal(|ui| {
                                for c in &mut d.centre {
                                    let mut pct = *c * 100.0;
                                    ui.add(
                                        egui::DragValue::new(&mut pct)
                                            .speed(0.5)
                                            .range(0.0..=100.0)
                                            .max_decimals(1),
                                    );
                                    *c = pct / 100.0;
                                }
                            });
                            ui.end_row();
                            ui.label(tr("Radius (% of the view)"));
                            let mut pct = d.radius * 100.0;
                            ui.add(
                                egui::DragValue::new(&mut pct)
                                    .speed(0.25)
                                    .range(2.0..=60.0)
                                    .max_decimals(1),
                            );
                            d.radius = pct / 100.0;
                            ui.end_row();
                            ui.label(tr("Times larger"));
                            ui.horizontal(|ui| {
                                for f in [2.0, 4.0, 5.0, 10.0] {
                                    ui.radio_value(&mut d.factor, f, format!("{f}×"));
                                }
                            });
                            ui.end_row();
                        });
                }
                // an auxiliary view, square onto an inclined face
                let mut on = auxiliary.is_some();
                ui.checkbox(&mut on, tr("Auxiliary view C"))
                    .on_hover_text(tr("a view looking square onto an inclined face, its true shape"));
                if on != auxiliary.is_some() {
                    *auxiliary = on.then(|| face_dir.unwrap_or([0.0, std::f64::consts::FRAC_1_SQRT_2, -std::f64::consts::FRAC_1_SQRT_2]));
                }
                if let Some(d) = auxiliary {
                    ui.horizontal_wrapped(|ui| {
                        ui.label(tr("Looking along"));
                        for v in d.iter_mut() {
                            ui.add(egui::DragValue::new(v).speed(0.01).range(-1.0..=1.0).max_decimals(4));
                        }
                    });
                    if ui
                        .add_enabled(face_dir.is_some(), egui::Button::new(tr("Square to the selected face")))
                        .on_disabled_hover_text(tr("View > Select faces, then click a planar face"))
                        .clicked()
                    {
                        if let Some(f) = face_dir {
                            *d = f;
                        }
                    }
                }
                // a broken view: a long part drawn shorter
                let mut on = broken.is_some();
                ui.checkbox(&mut on, tr("Broken view D"))
                    .on_hover_text(tr(
                        "the front view with a band of its length taken out, its overall length still as it is",
                    ));
                if on != broken.is_some() {
                    *broken = on.then(Broken::default);
                }
                if let Some(b) = broken {
                    ui.horizontal_wrapped(|ui| {
                        ui.label(tr("Taken out from (% of length)"));
                        for v in [&mut b.from, &mut b.to] {
                            let mut pct = *v * 100.0;
                            ui.add(egui::DragValue::new(&mut pct).speed(0.5).range(0.0..=100.0).max_decimals(1));
                            *v = pct / 100.0;
                        }
                    });
                }
                ui.separator();
                ui.horizontal_wrapped(|ui| {
                    ui.label(tr("Locating dimensions"));
                    for (label, st) in [
                        ("baseline", DimStyle::Baseline),
                        ("chain", DimStyle::Chain),
                        ("ordinate", DimStyle::Ordinate),
                    ] {
                        ui.radio_value(dim_style, st, tr(label));
                    }
                });
                // surface texture and weld symbols
                ui.separator();
                ui.label(tr("Symbols"));
                let mut gone = None;
                for (k, sym) in symbols.iter_mut().enumerate() {
                    ui.horizontal_wrapped(|ui| {
                        egui::ComboBox::from_id_salt(("sym-view", k))
                            .selected_text(tr(&sym.view))
                            .width(60.0)
                            .show_ui(ui, |ui| {
                                for name in ["Front", "Top", "Left"] {
                                    ui.selectable_value(&mut sym.view, name.to_string(), tr(name));
                                }
                            });
                        for v in &mut sym.at {
                            let mut pct = *v * 100.0;
                            ui.add(egui::DragValue::new(&mut pct).speed(0.5).range(0.0..=100.0).suffix("%").max_decimals(0));
                            *v = pct / 100.0;
                        }
                        if ui.small_button("×").on_hover_text(tr("remove the symbol")).clicked() {
                            gone = Some(k);
                        }
                    });
                    ui.horizontal_wrapped(|ui| match &mut sym.kind {
                        SymbolKind::Roughness { ra, removal } => {
                            ui.label("Ra");
                            ui.add(egui::DragValue::new(ra).speed(0.05).range(0.006..=100.0).suffix(" µm"));
                            egui::ComboBox::from_id_salt(("sym-removal", k))
                                .selected_text(tr(match removal {
                                    Removal::Any => "any process",
                                    Removal::Required => "machined",
                                    Removal::Prohibited => "no removal",
                                }))
                                .show_ui(ui, |ui| {
                                    ui.selectable_value(removal, Removal::Any, tr("any process"));
                                    ui.selectable_value(removal, Removal::Required, tr("machined"));
                                    ui.selectable_value(removal, Removal::Prohibited, tr("no removal"));
                                });
                        }
                        SymbolKind::Weld { kind, size, other_side, all_around } => {
                            let name = |w: WeldKind| match w {
                                WeldKind::Fillet => "fillet",
                                WeldKind::SquareButt => "square butt",
                                WeldKind::SingleV => "single V",
                                WeldKind::SingleBevel => "single bevel",
                                WeldKind::Spot => "spot",
                            };
                            egui::ComboBox::from_id_salt(("sym-weld", k))
                                .selected_text(tr(name(*kind)))
                                .show_ui(ui, |ui| {
                                    for w in [
                                        WeldKind::Fillet,
                                        WeldKind::SquareButt,
                                        WeldKind::SingleV,
                                        WeldKind::SingleBevel,
                                        WeldKind::Spot,
                                    ] {
                                        ui.selectable_value(kind, w, tr(name(w)));
                                    }
                                });
                            ui.add(egui::DragValue::new(size).speed(0.1).range(0.0..=100.0).prefix(tr("size ")));
                            ui.checkbox(other_side, tr("other side"));
                            ui.checkbox(all_around, tr("all round"));
                        }
                    });
                }
                if let Some(k) = gone {
                    symbols.remove(k);
                }
                ui.horizontal_wrapped(|ui| {
                    if ui.button(tr("+ Roughness")).clicked() {
                        symbols.push(Symbol {
                            view: "Front".into(),
                            at: [0.5, 1.0],
                            kind: SymbolKind::Roughness { ra: 3.2, removal: Removal::Required },
                        });
                    }
                    if ui.button(tr("+ Weld")).clicked() {
                        symbols.push(Symbol {
                            view: "Front".into(),
                            at: [0.5, 0.5],
                            kind: SymbolKind::Weld {
                                kind: WeldKind::Fillet,
                                size: 4.0,
                                other_side: false,
                                all_around: false,
                            },
                        });
                    }
                });
                ui.separator();
                ui.label(tr("Title block"));
                egui::Grid::new("drawing_title").num_columns(2).show(ui, |ui| {
                    for (label, value) in [
                        ("Title", &mut title.title),
                        ("Drawn by", &mut title.drawn_by),
                        ("Date", &mut title.date),
                        ("Material", &mut title.material),
                        ("Drawing no.", &mut title.number),
                        ("Revision", &mut title.revision),
                    ] {
                        ui.label(tr(label));
                        ui.add(egui::TextEdit::singleline(value).desired_width(170.0));
                        ui.end_row();
                    }
                });
                ui.separator();
                ui.weak(tr(
                    "In the sheet: drag a view to move it, drag a dimension to move its line, click a dimension or callout to pick it.",
                ));
                if let Some((v, key)) = preview.picked.clone() {
                    ui.horizontal_wrapped(|ui| {
                        ui.label(format!("{} · {}", tr(&v), key.split('#').next().unwrap_or("")));
                        if ui.button(tr("Hide")).clicked() {
                            edits.retain(|e| !(e.view == v && e.key == key));
                            edits.push(Edit {
                                view: v.clone(),
                                key: key.clone(),
                                hidden: true,
                                shift: 0.0,
                            });
                            preview.picked = None;
                        }
                        if ui.button(tr("Put back")).clicked() {
                            edits.retain(|e| !(e.view == v && e.key == key));
                        }
                    });
                }
                let hidden = edits.iter().filter(|e| e.hidden).count();
                ui.horizontal_wrapped(|ui| {
                    if ui
                        .add_enabled(!edits.is_empty(), egui::Button::new(tr("All dimensions back")))
                        .on_hover_text(tf!("{} hidden", hidden))
                        .clicked()
                    {
                        edits.clear();
                    }
                    if ui
                        .add_enabled(!offsets.is_empty(), egui::Button::new(tr("Views back")))
                        .clicked()
                    {
                        offsets.clear();
                    }
                });
                ui.separator();
                ui.horizontal_wrapped(|ui| {
                    if ui.button(tr("Defaults")).clicked() {
                        *t = Tolerances::default();
                    }
                    if ui.button(tr("Export PDF / SVG / DXF…")).clicked() {
                        export = true;
                    }
                });
            });
        self.drawing_preview = preview;
        if self.settings.drawing != before {
            self.dirty = true;
        }
        if export {
            self.export_drawing();
        }
        self.drawing_open = open && !export;
    }

    /// The sheet in the viewport's place while the Drawing tool is open.
    pub(super) fn drawing_sheet_ui(&mut self, ui: &mut egui::Ui) {
        let before = self.settings.drawing.clone();
        let mut preview = std::mem::take(&mut self.drawing_preview);
        egui::Frame::new().inner_margin(16.0).show(ui, |ui| {
            let setup = &mut self.settings.drawing;
            ui.centered_and_justified(|ui| {
                preview.show(ui, &mut setup.offsets, &mut setup.edits);
            });
        });
        self.drawing_preview = preview;
        if self.settings.drawing != before {
            self.dirty = true;
        }
    }

    /// Bring the Drawing window's sheet up to date: the views when the model or the views
    /// asked for changed, the layout when anything of the setup did.
    fn refresh_preview(&mut self) {
        let built = self.work.inline || self.cache.holds(&self.bodies);
        if self.work.inline {
            refresh_cache(&self.bodies, &mut self.cache);
        }
        let title = self.drawing_title();
        let setup = &self.settings.drawing;
        let made_of = format!(
            "{:?} {:?} {:?}",
            self.bodies
                .iter()
                .filter(|b| b.visible)
                .map(|b| (b.id, b.rev, b.world_xform()))
                .collect::<Vec<_>>(),
            setup.section,
            setup.detail
        ) + &format!("{:?} {:?}", setup.auxiliary, setup.broken);
        let p = &mut self.drawing_preview;
        // the views in the background, the sheet of before shown until they are there
        if let Some((of, rx)) = &p.job {
            use std::sync::mpsc::TryRecvError;
            match rx.try_recv() {
                Ok(views) => {
                    p.views = views;
                    p.made_of = of.clone();
                    p.laid = None;
                    p.job = None;
                }
                Err(TryRecvError::Empty) => {
                    if *of != made_of {
                        self.work.stop(super::work::SHEET);
                    }
                }
                Err(TryRecvError::Disconnected) => {
                    if self.work.cancelled(super::work::SHEET) {
                        // (not begun again until something changes)
                        p.made_of = of.clone();
                    }
                    p.job = None;
                }
            }
        }
        if p.made_of != made_of && p.job.is_none() && built {
            if self.work.inline {
                p.views = drawing_views_of(&self.bodies, &self.cache, setup);
                p.made_of = made_of;
                p.laid = None;
            } else {
                let (bodies, cache) = (self.bodies.clone(), self.cache.clone());
                let setup = setup.clone();
                let rx = self.work.spawn(
                    super::work::SHEET,
                    tr("Drawing").into(),
                    move |_| drawing_views_of(&bodies, &cache, &setup),
                    || None,
                );
                p.job = Some((made_of, rx));
            }
        }
        if p.laid.as_ref() != Some(setup) {
            p.sheet = match &p.views {
                Some((views, ann)) => sheet_of(views, ann, setup, &title),
                None => Sheet::default(),
            };
            p.laid = Some(setup.clone());
        }
    }

    /// The drawing's title when the title block gives none: the project's name.
    fn drawing_title(&self) -> String {
        self.path
            .as_ref()
            .and_then(|p| p.file_stem())
            .map(|s| s.to_string_lossy().into_owned())
            .unwrap_or_else(|| "drawing".into())
    }

    pub(super) fn export_drawing(&mut self) {
        let Some(path) = rfd::FileDialog::new()
            .add_filter(tr("PDF drawing"), &["pdf"])
            .add_filter(tr("SVG drawing"), &["svg"])
            .add_filter(tr("DXF drawing"), &["dxf"])
            .set_file_name("drawing.pdf")
            .save_file()
        else {
            return;
        };
        let format = DrawingFormat::of_path(&path);
        self.when_built(move |app| {
            let (bodies, cache) = app.model_copy();
            let setup = app.settings.drawing.clone();
            app.export_task(path, move |path| {
                let title = path
                    .file_stem()
                    .map(|s| s.to_string_lossy().into_owned())
                    .unwrap_or_else(|| "drawing".into());
                let bytes = drawing_file_of(&bodies, &cache, &setup, &title, format)?;
                Some((bytes, tf!("Drawing written to {}", path.display())))
            });
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::{Body as ModelBody, Geometry};

    fn block() -> (Vec<ModelBody>, BuiltCache) {
        let bodies = vec![ModelBody {
            id: 1,
            name: "block".into(),
            geom: Geometry::Box {
                sx: 40.0,
                sy: 30.0,
                sz: 20.0,
            },
            xf: nurbix_brep::Xform::IDENTITY,
            rot: [0.0; 3],
            pos: [0.0; 3],
            color: [0.5; 3],
            density: 1.0,
            mates: Vec::new(),
            visible: true,
            rev: 0,
            tail: Default::default(),
            used: false,
            member: None,
        }];
        let mut cache = BuiltCache::default();
        refresh_cache(&bodies, &mut cache);
        (bodies, cache)
    }

    #[test]
    fn an_assembly_drawing_lists_its_parts_and_points_balloons_at_them() {
        // a plate and two pins standing on it: a list of two lines, the pins counted twice
        let mut bodies = block().0;
        bodies[0].name = "Plate".into();
        for (id, x) in [(2, 10.0), (3, 30.0)] {
            bodies.push(ModelBody {
                id,
                name: "Pin".into(),
                geom: Geometry::Cylinder { r: 2.0, h: 15.0 },
                pos: [x, 15.0, 20.0],
                density: 7.85e-3,
                ..bodies[0].clone()
            });
        }
        let mut cache = BuiltCache::default();
        refresh_cache(&bodies, &mut cache);
        let svg = String::from_utf8(
            drawing_file_of(&bodies, &cache, &Setup::default(), "a", DrawingFormat::Svg).unwrap(),
        )
        .unwrap();
        for want in [
            ">ITEM<",
            ">QTY<",
            ">PART<",
            ">MATERIAL<",
            ">Plate<",
            ">Pin<",
            ">Steel<",
        ] {
            assert!(svg.contains(want), "{want} missing");
        }
        // the pins' row says two; a balloon for each row
        assert!(svg.contains(">2<"));
        let rows = parts_list(&bodies, &cache, &meshes_of(&bodies, &cache), &[0, 1, 2]);
        assert_eq!(rows.len(), 2);
        assert_eq!((rows[1].name.as_str(), rows[1].qty), ("Pin", 2));
        // the pins' anchor is on a pin, seen from the isometric view's side (its top end)
        let a = rows[1].anchor.unwrap();
        assert!(a.z > 20.0 - 1e-9 && ((a.x - 10.0).hypot(a.y - 15.0) <= 2.0 + 1e-6));
    }

    /// The world meshes of the bodies, as the drawing makes them.
    fn meshes_of(bodies: &[ModelBody], cache: &BuiltCache) -> Vec<(TriMesh, Vec<Vec<Vec3>>)> {
        bodies
            .iter()
            .map(|b| {
                let built = cache.get(b.id).unwrap();
                let wx = b.world_xform();
                let mesh = TriMesh {
                    vertices: built.mesh.vertices.iter().map(|v| wx.point(*v)).collect(),
                    normals: Vec::new(),
                    triangles: built.mesh.triangles.clone(),
                };
                (mesh, Vec::new())
            })
            .collect()
    }

    #[test]
    fn the_drawing_carries_the_tolerance_values_given() {
        let (bodies, cache) = block();
        let with = |tol: &Tolerances| Setup {
            tolerances: tol.clone(),
            ..Setup::default()
        };
        let text = |tol: &Tolerances, f: DrawingFormat| {
            String::from_utf8(drawing_file_of(&bodies, &cache, &with(tol), "d", f).unwrap())
                .unwrap()
        };
        let plain = text(&Tolerances::default(), DrawingFormat::Svg);
        assert!(plain.contains("ISO 2768-mK"));
        let tol = Tolerances {
            position: 0.2,
            flatness: 0.012,
            perpendicularity: 0.034,
            general: "ISO 2768-fH".into(),
        };
        let svg = text(&tol, DrawingFormat::Svg);
        for want in ["ISO 2768-fH", "0.012", "0.034"] {
            assert!(svg.contains(want), "{want} missing");
        }
        assert!(!svg.contains("ISO 2768-mK"));
        let dxf = text(&tol, DrawingFormat::Dxf);
        assert!(dxf.contains("ISO 2768-fH") && dxf.contains("0.012"));
        let pdf = drawing_file_of(&bodies, &cache, &with(&tol), "d", DrawingFormat::Pdf).unwrap();
        // a section and a detail are drawn when asked for
        assert!(!plain.contains("SECTION") && !plain.contains("DETAIL"));
        let more = Setup {
            section: Some(Section {
                horizontal: false,
                at: Some(10.0),
                flip: false,
                step: None,
                bend: None,
            }),
            detail: Some(Detail::default()),
            ..Setup::default()
        };
        let svg = String::from_utf8(
            drawing_file_of(&bodies, &cache, &more, "d", DrawingFormat::Svg).unwrap(),
        )
        .unwrap();
        // (the detail twice the scale of the other views, which this block gets at 2:1)
        assert!(svg.contains("SECTION A-A") && svg.contains("DETAIL B (4:1)"));
        assert!(pdf.starts_with(b"%PDF-1.4") && pdf.ends_with(b"%%EOF\n"));
        // an auxiliary view, a broken view and a stepped section
        let views = Setup {
            section: Some(Section {
                horizontal: false,
                at: Some(10.0),
                flip: false,
                step: Some([10.0, 30.0]),
                bend: None,
            }),
            auxiliary: Some([
                0.0,
                std::f64::consts::FRAC_1_SQRT_2,
                -std::f64::consts::FRAC_1_SQRT_2,
            ]),
            broken: Some(Broken::default()),
            ..Setup::default()
        };
        let svg = String::from_utf8(
            drawing_file_of(&bodies, &cache, &views, "d", DrawingFormat::Svg).unwrap(),
        )
        .unwrap();
        for want in ["SECTION A-A", "AUXILIARY C", "BROKEN D"] {
            assert!(svg.contains(want), "{want} missing");
        }
        let of = |p: &str| DrawingFormat::of_path(std::path::Path::new(p));
        assert_eq!(
            (of("a.PDF"), of("b.dxf"), of("c.svg"), of("d")),
            (
                DrawingFormat::Pdf,
                DrawingFormat::Dxf,
                DrawingFormat::Svg,
                DrawingFormat::Svg
            )
        );
    }
}
