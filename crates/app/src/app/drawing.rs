//! File ▸ Export drawing: technical drawing of the bodies on any number of sheets (SVG, DXF,
//! DWG or PDF), dimensioned from their exact faces, with datums and geometric tolerances for a single
//! part. The sheets are the project's (saved with it), set in the Drawing window.

use super::drawing_check::Asked;
use super::sheet_pmi::{self, on_sheet, standing, Standing};
use super::NurbixApp;
use crate::i18n::{tf, tr};
use crate::model::{refresh_cache, BuiltCache};
use eframe::egui;
use nurbix_mesh::drawing::placed::{Held, Placed, Target};
use nurbix_mesh::drawing::{
    compose, layout_annotated, to_dwg, to_dxf, to_pdf_pages, to_svg, Annotations, Body, CircArc,
    DimStyle, Drawing, Edit, Kind, Line, Removal, Setup, Sheet, Side, Symbol, SymbolKind,
    Tolerances, View, WeldKind,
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
    Dwg,
    Pdf,
}

impl DrawingFormat {
    /// The format a file's name asks for: by its extension, SVG unless DXF, DWG or PDF.
    pub(crate) fn of_path(p: &std::path::Path) -> Self {
        let ext = p
            .extension()
            .map(|e| e.to_string_lossy().to_ascii_lowercase())
            .unwrap_or_default();
        match ext.as_str() {
            "dxf" => DrawingFormat::Dxf,
            "dwg" => DrawingFormat::Dwg,
            "pdf" => DrawingFormat::Pdf,
            _ => DrawingFormat::Svg,
        }
    }
}

/// The files (`format`) of the drawing's sheets, or of the one `only`: a PDF holds them all, an
/// SVG, a DXF or a DWG one each. Sheets with nothing on them are left out; no file when that leaves
/// none. `cache` must be up to date.
pub(crate) fn drawing_files_of(
    bodies: &[crate::model::Body],
    cache: &BuiltCache,
    drawing: &Drawing,
    only: Option<usize>,
    title: &str,
    format: DrawingFormat,
) -> Vec<Vec<u8>> {
    let made = sheets_of(bodies, cache, drawing, only, title);
    let sheets: Vec<Sheet> = made.into_iter().map(|m| m.sheet).collect();
    files_of(&sheets, title, format)
}

/// The files of sheets: a PDF holds them all, the other formats one each.
pub(crate) fn files_of(sheets: &[Sheet], title: &str, format: DrawingFormat) -> Vec<Vec<u8>> {
    if sheets.is_empty() {
        return Vec::new();
    }
    match format {
        DrawingFormat::Svg => sheets.iter().map(|s| to_svg(s).into_bytes()).collect(),
        DrawingFormat::Dxf => sheets.iter().map(|s| to_dxf(s).into_bytes()).collect(),
        DrawingFormat::Dwg => {
            let since = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH);
            let now = since.map_or(0, |d| d.as_secs());
            sheets.iter().map(|s| to_dwg(s, now)).collect()
        }
        DrawingFormat::Pdf => vec![to_pdf_pages(sheets, title)],
    }
}

/// A sheet of the drawing with all it was laid out from.
pub(crate) struct Made {
    /// Which of the drawing's it is.
    pub at: usize,
    pub views: Vec<View>,
    pub ann: Annotations,
    pub sheet: Sheet,
}

/// The drawing's sheets, or the one `only`, those with nothing on them left out. `cache` must be
/// up to date.
pub(crate) fn sheets_of(
    bodies: &[crate::model::Body],
    cache: &BuiltCache,
    drawing: &Drawing,
    only: Option<usize>,
    title: &str,
) -> Vec<Made> {
    let given = standing(bodies, cache, drawing);
    (0..drawing.sheets.len())
        .filter(|k| only.is_none_or(|o| o == *k))
        .filter_map(|at| {
            let (views, ann) = drawing_views_of(bodies, cache, drawing, at)?;
            let held = held_of(bodies, cache, (drawing, at));
            let ann = dressed(&ann, drawing, at, &held, &given);
            let sheet = layout_annotated(&views, &ann, title);
            Some(Made {
                at,
                views,
                ann,
                sheet,
            })
        })
        .collect()
}

/// The file of the `n`-th sheet beside the first one's: `plate.svg`, `plate-2.svg`.
pub(crate) fn sheet_path(first: &std::path::Path, n: usize) -> std::path::PathBuf {
    let part = |p: Option<&std::ffi::OsStr>| {
        p.map(|s| s.to_string_lossy().into_owned())
            .unwrap_or_default()
    };
    let (stem, ext) = (part(first.file_stem()), part(first.extension()));
    first.with_file_name(format!("{stem}-{n}.{ext}"))
}

/// The sheet `k` of `views` with what was changed by hand: the title block's fields, the views
/// moved, the dimensions and callouts hidden or moved, and those placed (`held`: see
/// [`held_of`]), with what is `given` to the model's faces (see [`standing`]).
pub(crate) fn sheet_of(
    views: &[View],
    ann: &Annotations,
    drawing: &Drawing,
    k: usize,
    title: &str,
    held: &[Placement],
    given: &[Standing],
) -> Sheet {
    layout_annotated(views, &dressed(ann, drawing, k, held, given), title)
}

/// What the sheet `k` is laid out with: `ann`, what its views are annotated with, and all that
/// was set on it by hand.
fn dressed(
    ann: &Annotations,
    drawing: &Drawing,
    k: usize,
    held: &[Placement],
    given: &[Standing],
) -> Annotations {
    let setup = &drawing.sheets[k];
    let many = drawing.sheets.len();
    // (a part's own number stands where none is written)
    let mut fields = setup.title.clone();
    if fields.number.trim().is_empty() {
        fields.number.clone_from(&ann.title.number);
    }
    Annotations {
        tolerances: setup.tolerances.clone(),
        title: fields,
        offsets: setup.offsets.clone(),
        edits: setup.edits.clone(),
        dim_style: setup.dim_style,
        symbols: setup.symbols.clone(),
        format: setup.format,
        page: (many > 1).then_some([k + 1, many]),
        bare: setup.bare,
        placed: held.to_vec(),
        given: on_sheet(given, k),
        hole_table: setup.hole_table.clone(),
        bend_table: setup.bend_table,
        cut_table: setup.cut_table,
        revisions: setup.revisions.clone(),
        ..ann.clone()
    }
}

/// A dimension placed by hand: which of its sheet's, and what it holds to as it lies now.
pub(crate) type Placement = (usize, Placed, Vec<Held>);

/// The dimensions placed by hand on the sheet `setup` with what they hold to, those left out
/// for which some of that is gone.
pub(crate) fn held_of(
    bodies: &[crate::model::Body],
    cache: &BuiltCache,
    (drawing, k): (&Drawing, usize),
) -> Vec<Placement> {
    let setup = &drawing.sheets[k];
    let bodies = &*crate::explode::on_sheet(bodies, drawing, setup);
    let find = |t: &Target| crate::holding::find(bodies, cache, t);
    setup
        .placed
        .iter()
        .enumerate()
        .filter_map(|(k, d)| {
            let held = d.of.iter().map(find).collect::<Option<Vec<Held>>>()?;
            Some((k, d.clone(), held))
        })
        .collect()
}

/// Whether the sheet `setup` draws the body `b`: one it names, else any visible.
pub(crate) fn draws(setup: &Setup, b: &crate::model::Body) -> bool {
    match &setup.bodies {
        Some(ids) => ids.contains(&b.id),
        None => b.visible,
    }
}

/// The views of the drawing's sheet `k` with what they are annotated with; `None` when no body
/// is on it. This is the slow part of a drawing: lines are sorted into visible and hidden.
pub(crate) fn drawing_views_of(
    bodies: &[crate::model::Body],
    cache: &BuiltCache,
    drawing: &Drawing,
    k: usize,
) -> Option<(Vec<View>, Annotations)> {
    let setup = drawing.sheets.get(k)?;
    let at_home = bodies;
    let bodies = &*crate::explode::on_sheet(bodies, drawing, setup);
    let mut meshes: Vec<(TriMesh, Vec<Vec<Vec3>>)> = Vec::new();
    // the exact boundary of each, where it has one (in world coordinates)
    let mut parts: Vec<Option<nurbix_brep::topo::Part>> = Vec::new();
    // the body each mesh is of
    let mut mesh_of: Vec<usize> = Vec::new();
    let (mut features, mut holes) = (Vec::new(), Vec::new());
    let mut bends = Vec::new();
    for (bi, b) in bodies.iter().enumerate().filter(|(_, b)| draws(setup, b)) {
        let Some(built) = cache.get(b.id) else {
            continue;
        };
        let wx = b.world_xform();
        if let Some(part) = &built.part {
            features.extend(nurbix_brep::drawing_features(part, &built.mesh, &wx));
        }
        holes.extend(crate::hole::notes(&b.geom, &wx));
        bends.extend(crate::flat::notes(&b.geom, &wx));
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
    // the views that cut nothing exactly: the boundaries' edges and outlines; bodies with
    // none by their triangles
    let hlr_bodies: Vec<nurbix_brep::hlr::HlrBody> = meshes
        .iter()
        .zip(&parts)
        .map(|((m, e), p)| match p {
            Some(p) => nurbix_brep::hlr::HlrBody::Brep(p),
            None => nurbix_brep::hlr::HlrBody::Mesh { mesh: m, edges: e },
        })
        .collect();
    let scene = nurbix_brep::hlr::prepare(&hlr_bodies);
    let (mut views, mut ann) = compose(
        &views_of,
        &drawing.sheets,
        k,
        &|spec| nurbix_brep::hlr::view(&scene, spec),
        &|cut| nurbix_brep::cutaway::section(&hlr_bodies, cut),
        &|spec, open| nurbix_brep::cutaway::opened(&hlr_bodies, spec, open),
    );
    ann.bends = bends;
    for (k, i) in mesh_of.iter().enumerate() {
        ann.cuts.extend(cuts_of(&bodies[*i], &meshes[k].0));
        ann.cuts.extend(pipes_of(&bodies[*i], &meshes[k].0));
    }
    // one part gets its features dimensioned and toleranced; several, as an assembly
    // drawing, only their overall sizes
    // (curves drawn beside a part are none themselves)
    let mut solid = (0..meshes.len()).filter(|k| !meshes[*k].0.triangles.is_empty());
    let first = solid.next().unwrap_or(0);
    ann.gdt = solid.next().is_none();
    if ann.gdt {
        (ann.features, ann.holes) = (features, holes);
        ann.title.number = bodies[mesh_of[first]].card.number.trim().to_string();
    } else if setup.view(Side::Isometric.name()).is_some() {
        // (the list belongs beside the view its balloons stand in)
        // (of the parts that are on the sheet; what is nothing but curves is none)
        let mut drawn = bodies.to_vec();
        drawn.iter_mut().for_each(|b| b.visible = false);
        for (k, i) in mesh_of.iter().enumerate() {
            drawn[*i].visible = !meshes[k].0.triangles.is_empty();
        }
        ann.parts = parts_list(&drawn, cache, &meshes, &mesh_of);
    }
    if setup.exploded && drawing.exploded.trails {
        let drawn: Vec<crate::model::Body> = mesh_of.iter().map(|i| at_home[*i].clone()).collect();
        let ways = crate::explode::trails(&drawn, cache, &drawing.exploded, f64::INFINITY);
        draw_trails(&hlr_bodies, &ways, &mut views);
    } else if !setup.exploded {
        for (i, o) in setup.others.iter().enumerate() {
            if !other_position(bodies, cache, setup, o, &mut views) {
                ann.stuck.push(i);
            }
        }
    }
    Some((views, ann))
}

/// The lines along which things came apart, where nothing is before them, on the views in
/// projection and the isometric one.
fn draw_trails(bodies: &[nurbix_brep::hlr::HlrBody], ways: &[[Vec3; 2]], views: &mut [View]) {
    use nurbix_brep::hlr::{prepare, view_of, HlrBody};
    let (none, n) = (TriMesh::default(), bodies.len());
    let edges: Vec<Vec<Vec3>> = ways.iter().map(|w| w.to_vec()).collect();
    let ways = HlrBody::Mesh {
        mesh: &none,
        edges: &edges,
    };
    let bodies: Vec<HlrBody> = bodies.iter().copied().chain([ways]).collect();
    let scene = prepare(&bodies);
    for v in views {
        let Some(side) = Side::of_name(&v.name) else {
            continue;
        };
        let g = view_of(&scene, &side.spec(), &|i| i == n);
        let seen = g.lines.into_iter().filter(|l| l.kind == Kind::Visible);
        v.ghost.lines.extend(seen.map(|l| Line {
            kind: Kind::Phantom,
            ..l
        }));
    }
}

/// Draw what stands elsewhere with the mate `o` names at its other value on the views in
/// projection and the isometric one; whether that place can be reached.
fn other_position(
    bodies: &[crate::model::Body],
    cache: &BuiltCache,
    setup: &Setup,
    o: &nurbix_mesh::drawing::Other,
    views: &mut [View],
) -> bool {
    use nurbix_brep::hlr::{prepare, view_of, HlrBody};
    let mut posed = bodies.to_vec();
    let Some(at) = posed.iter().position(|b| b.id == o.body) else {
        return false;
    };
    let Some(from) = (posed[at].mates.get(o.mate))
        .filter(|m| m.kind.drivable())
        .map(|m| m.held_gap())
    else {
        return false;
    };
    // (little by little: a linkage keeps the way it is put together)
    const STEPS: usize = 24;
    for k in 1..=STEPS {
        posed[at].mates[o.mate].gap = from + (o.value - from) * k as f64 / STEPS as f64;
        crate::model::solve_mates(&mut posed);
    }
    let there = posed[at].mates[o.mate].held_gap();
    if (there - o.value).abs() > 1e-4
        || (0..posed.len()).any(|i| {
            let off = |of: &[crate::model::Body]| crate::model::mates_error(of, i);
            off(&posed) > off(bodies) + 1e-3
        })
    {
        return false;
    }
    type Meshed = (
        Option<nurbix_brep::topo::Part>,
        TriMesh,
        Vec<Vec<Vec3>>,
        bool,
    );
    let mut all: Vec<Meshed> = Vec::new();
    for (now, b) in bodies.iter().zip(&posed).filter(|(b, _)| draws(setup, b)) {
        let Some(built) = cache.get(b.id) else {
            continue;
        };
        let (x, was) = (b.world_xform(), now.world_xform());
        let (lo, hi) = built.bounds;
        let far = 1e-6 * (1.0 + (hi - lo).length());
        let ends = [lo, hi, Vec3::new(lo.x, hi.y, lo.z)];
        let moved = ends
            .iter()
            .any(|p| (x.point(*p) - was.point(*p)).length() > far);
        let part = built.part.as_ref().map(|p| p.transformed(&x));
        let (mut mesh, mut edges) = (TriMesh::default(), Vec::new());
        if part.is_none() {
            mesh.vertices = built.mesh.vertices.iter().map(|v| x.point(*v)).collect();
            mesh.triangles = built.mesh.triangles.clone();
            edges = (built.edges.iter())
                .map(|[a, c]| vec![x.point(*a), x.point(*c)])
                .collect();
        }
        all.push((part, mesh, edges, moved));
    }
    if !all.iter().any(|b| b.3) {
        return true;
    }
    let solids: Vec<HlrBody> = (all.iter())
        .map(|(part, mesh, edges, _)| match part {
            Some(p) => HlrBody::Brep(p),
            None => HlrBody::Mesh { mesh, edges },
        })
        .collect();
    let scene = prepare(&solids);
    for v in views {
        let Some(side) = Side::of_name(&v.name) else {
            continue;
        };
        let g = view_of(&scene, &side.spec(), &|i| all[i].3);
        let seen = |k: Kind| k == Kind::Visible;
        let lines = g.lines.into_iter().filter(|l| seen(l.kind));
        v.ghost.lines.extend(lines.map(|l| Line {
            kind: Kind::Phantom,
            ..l
        }));
        let arcs = g.arcs.into_iter().filter(|a| seen(a.kind));
        v.ghost.arcs.extend(arcs.map(|a| CircArc {
            kind: Kind::Phantom,
            ..a
        }));
    }
    true
}

/// The drawing shown in the Drawing window: the views (kept while the model and the views
/// asked for stay the same) and the sheet laid out from them.
#[derive(Default)]
pub(crate) struct Preview {
    /// What the views were made of: the visible bodies as they stood, the section and detail.
    pub(super) made_of: String,
    pub(super) views: Option<(Vec<View>, Annotations)>,
    /// What the sheet was laid out from: the drawing, which sheet it is, what is given to the
    /// model's faces.
    laid: Option<(Drawing, usize, Vec<crate::callout::Callout>)>,
    pub(super) sheet: Sheet,
    /// The dimensions placed on it whose edges and faces were found.
    pub(super) held: Vec<Placement>,
    /// What is given to the model's faces.
    pub(super) given: Vec<Standing>,
    /// The dimension being placed, while that tool is on, and what it can hold to.
    pub(super) tool: Option<super::dims::Tool>,
    pub(super) near: super::dims::Near,
    /// The outline of a broken-out section being drawn, while that tool is on.
    pub(super) cutter: Option<super::openings::Cutter>,
    /// How it is looked at, when not whole.
    zoom: Option<Zoom>,
    /// The sheet open in the window.
    pub(super) at: usize,
    /// The item picked: its view and key.
    pub(super) picked: Option<(String, String)>,
    /// The places of what was found wrong that is shown.
    pub(super) marks: Vec<[f64; 4]>,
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
    /// A dimension placed by hand.
    Placed(usize),
    /// Given to the model's faces: its key, its item's view and key, and what of it is gripped.
    Given(String, (String, String), [f64; 2]),
}

/// The box of an item's lines and texts on the sheet: `[x0, y0, x1, y1]`.
fn item_box(sheet: &Sheet, it: &nurbix_mesh::drawing::Item) -> Option<[f64; 4]> {
    // (what is written, not all its leader goes past)
    if let Some(g) = it.given.as_ref().filter(|_| it.lines[1] > it.lines[0]) {
        return Some(g.area);
    }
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

/// The parts of a pipe run or a hose, each kind with a place on one of them that can be seen in
/// the isometric view, `mesh` being the body as it stands.
fn pipes_of(b: &crate::model::Body, mesh: &TriMesh) -> Vec<nurbix_mesh::drawing::CutRow> {
    use crate::derived::Make;
    let crate::model::Geometry::Linked { from, make } = &b.geom else {
        return Vec::new();
    };
    let density = match b.density == super::properties::UNSET {
        true => crate::frames::STEEL,
        false => b.density,
    };
    // how many, its texts, what one weighs, and places on them with how far their outside is
    type Of = (usize, [String; 3], f64, Vec<(Vec3, f64)>);
    let rows: Vec<Of> = match make {
        Make::Pipes(p) => {
            let Ok(made) = p.made(from) else {
                return Vec::new();
            };
            let of = |r: &crate::piping::Row| {
                let places = r.pieces.iter().map(|k| (made.place(*k), made.reach(*k)));
                let mass = 1e-3 * made.volume(r) * density;
                (r.count, r.what.on_sheet(&p.sizes), mass, places.collect())
            };
            made.rows.iter().map(of).collect()
        }
        Make::Hose(h) => {
            let Ok(made) = h.made(from) else {
                return Vec::new();
            };
            let of = |r: &crate::hosing::Row| {
                let mass = made.mass(r, density).unwrap_or(0.0);
                (r.count, r.what.on_sheet(), mass, made.places(r))
            };
            made.rows.iter().map(of).collect()
        }
        Make::Harness(h) => {
            let Ok(made) = h.made(from) else {
                return Vec::new();
            };
            let of =
                |r: &crate::harness::Row| (r.count, r.on_sheet(), 0.0, made.places(r, &h.plugs));
            made.rows.iter().map(of).collect()
        }
        _ => return Vec::new(),
    };
    let xf = b.world_xform();
    let back = Side::Isometric.spec().dir;
    let back = back * (-1.0 / back.length());
    let seen =
        |o: Vec3| !(0..mesh.triangles.len()).any(|t| ray_hits(o, back, mesh.triangle_vertices(t)));
    (rows.into_iter())
        .map(|(count, [section, length, cuts], mass, places)| {
            let mut all = places.iter().map(|(at, reach)| {
                let p = xf.point(*at);
                (p, p + back * (reach * xf.s))
            });
            let first = all.clone().next().map(|p| p.0);
            let mass = mass * xf.s.powi(3);
            nurbix_mesh::drawing::CutRow {
                count,
                section,
                length,
                cuts,
                mass: match mass > 0.0 {
                    true => format!("{mass:.2}"),
                    false => String::new(),
                },
                anchor: all.find(|p| seen(p.1)).map(|p| p.0).or(first),
                piping: true,
            }
        })
        .collect()
}

/// What the members of a frame are cut from, each kind with a place on one of them that can be
/// seen in the isometric view, `mesh` being the frame as it stands.
fn cuts_of(b: &crate::model::Body, mesh: &TriMesh) -> Vec<nurbix_mesh::drawing::CutRow> {
    let crate::model::Geometry::Linked {
        from,
        make: crate::derived::Make::Frame(f),
    } = &b.geom
    else {
        return Vec::new();
    };
    let Ok(made) = f.made(from) else {
        return Vec::new();
    };
    let xf = b.world_xform();
    let back = Side::Isometric.spec().dir;
    let back = back * (-1.0 / back.length());
    let density = match b.density == super::properties::UNSET {
        true => crate::frames::STEEL,
        false => b.density,
    };
    let places = |m: usize| {
        let (own, group) = (&made.members[m], &f.groups[made.groups[m]]);
        let [w, h] = group.is.shape.size();
        // (out of the member itself, towards who looks)
        let out = back * (0.8 * w.hypot(h) * xf.s);
        [0.0, 0.25, -0.25].map(move |t| {
            let p = xf.point(own.mid.o + own.mid.z * (t * own.length));
            (p, p + out)
        })
    };
    let seen =
        |o: Vec3| !(0..mesh.triangles.len()).any(|t| ray_hits(o, back, mesh.triangle_vertices(t)));
    (made.rows.iter())
        .map(|r| {
            let mut all = r.members.iter().flat_map(|m| places(*m));
            let first = all.clone().next().map(|p| p.0);
            nurbix_mesh::drawing::CutRow {
                count: r.members.len(),
                section: r.size.clone(),
                length: crate::cutting::short(r.length * xf.s),
                cuts: r.cuts_as("FITTED", |t| format!(", {t}°")),
                mass: format!("{:.2}", 1e-3 * r.mass(density) * xf.s.powi(3)),
                anchor: all.find(|p| seen(p.1)).map(|p| p.0).or(first),
                piping: false,
            }
        })
        .collect()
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
    let iso = Side::Isometric.spec();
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
            let its: Vec<usize> = (0..mesh_of.len())
                .filter(|&k| of[mesh_of[k]] == Some(i))
                .collect();
            let mut first: Option<(Vec3, bool)> = None;
            for &k in &its {
                let (Some((lo, hi)), (m, _)) = (bounds[k], &meshes[k]) else {
                    continue;
                };
                let mid = (lo + hi) * 0.5;
                let flat = |p: &Vec3| {
                    let d = *p - mid;
                    d.dot(right).hypot(d.dot(up))
                };
                let mut pts: Vec<Vec3> = m.vertices.clone();
                pts.sort_by(|a, b| flat(a).total_cmp(&flat(b)));
                pts.dedup_by(|a, b| (*a - *b).length() < 1e-9 * size);
                if let Some(p) = pts.iter().take(60).find(|p| seen(**p)) {
                    first = Some((*p, true));
                    break;
                }
                first = first.or(pts.first().map(|p| (*p, false)));
            }
            nurbix_mesh::drawing::PartRow {
                item: i + 1,
                qty: l.qty,
                name: l.name.clone(),
                number: l.card.number.clone(),
                description: l.card.description.clone(),
                material: super::properties::material_name(l.density).to_string(),
                anchor: first.map(|p| p.0),
                seen: first.is_some_and(|p| p.1),
                bodies: its,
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

/// What is picked, or about to be.
pub(super) const ACCENT: egui::Color32 = egui::Color32::from_rgb(0, 110, 220);

/// Draw `sheet` in `ink`, what the item `picked` draws in the accent colour; `k` points a
/// millimetre, `to` a place of the sheet on the screen.
pub(super) fn paint(
    painter: &egui::Painter,
    sheet: &Sheet,
    k: f32,
    to: &dyn Fn([f64; 2]) -> egui::Pos2,
    ink: egui::Color32,
    picked: Option<&nurbix_mesh::drawing::Item>,
) {
    use egui::{pos2, Stroke};
    let in_pick = |range: [usize; 2], i: usize| i >= range[0] && i < range[1];
    let accent = ACCENT;
    let dashed = |pts: &[egui::Pos2], stroke: Stroke, kind: Kind| {
        let (dash, gap): (&[f32], f32) = match kind {
            Kind::Hidden => (&[2.0], 1.0),
            Kind::Center => (&[6.0, 0.8], 1.2),
            _ => (&[6.0, 0.8, 0.8], 1.2),
        };
        let dash: Vec<f32> = dash.iter().map(|d| d * k).collect();
        let gaps = vec![gap * k; dash.len()];
        egui::Shape::dashed_line_with_offset(pts, stroke, &dash, &gaps, 0.0)
    };
    // (dashes run on over the pieces of a curve)
    for kind in [
        Kind::Thin,
        Kind::Hidden,
        Kind::Center,
        Kind::Phantom,
        Kind::Visible,
    ] {
        for (i, pts) in nurbix_mesh::drawing::runs(sheet, kind) {
            let color = if picked.is_some_and(|p| in_pick(p.lines, i)) {
                accent
            } else {
                ink
            };
            let pts: Vec<egui::Pos2> = pts.into_iter().map(to).collect();
            let wide = match kind {
                Kind::Visible => (0.5 * k).max(1.2),
                Kind::Hidden => (0.25 * k).max(0.6),
                _ => (0.18 * k).max(0.6),
            };
            let stroke = Stroke::new(wide, color);
            match kind {
                Kind::Visible | Kind::Thin => {
                    for w in pts.windows(2) {
                        painter.line_segment([w[0], w[1]], stroke);
                    }
                }
                _ => painter.extend(dashed(&pts, stroke, kind)),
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
            Kind::Phantom => {
                let stroke = Stroke::new((0.18 * k).max(0.6), ink);
                painter.extend(dashed(&pts, stroke, Kind::Phantom));
            }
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
        // (the font's size, as the files have it)
        let px = (t.height as f32 * k).max(4.0);
        let galley = painter.layout_no_wrap(t.text.clone(), egui::FontId::proportional(px), color);
        // (from the top of the text's box to the line it stands on)
        let first = galley.rows.first();
        let rise = first
            .and_then(|r| Some(r.pos.y + r.glyphs.first()?.pos.y))
            .unwrap_or(px * 0.78);
        let w = galley.size().x;
        let at = to(t.at);
        let shift = if t.centred { 0.5 * w } else { 0.0 };
        if t.angle.abs() > 0.01 {
            // turned about where it starts on its line: back along it, then up over it
            let (sin, cos) = (t.angle as f32).to_radians().sin_cos();
            let pos = pos2(
                at.x - shift * cos - rise * sin,
                at.y + shift * sin - rise * cos,
            );
            painter.add(
                egui::epaint::TextShape::new(pos, galley, color)
                    .with_angle(-(t.angle as f32).to_radians()),
            );
        } else {
            painter.galley(pos2(at.x - shift, at.y - rise), galley, color);
        }
    }
}

/// How many times larger than fitting a sheet is looked at, and its place (mm) in the middle.
pub(super) type Zoom = (f32, [f64; 2]);

/// `was` after the wheel (it zooms about the pointer) and a drag with the middle or the right
/// button (it moves the sheet) over `area`, where `fit` points make a millimetre when the
/// whole sheet is seen; none for the whole sheet.
fn zoomed(
    ui: &egui::Ui,
    resp: &egui::Response,
    area: egui::Rect,
    fit: f32,
    (times, mut c): Zoom,
) -> Option<Zoom> {
    let mut now = times;
    if let Some(p) = resp.hover_pos() {
        let (wheel, pinch) = ui.input(|i| (i.smooth_scroll_delta.y, i.zoom_delta()));
        now = (times * (wheel / 300.0).exp() * pinch).clamp(1.0, 30.0);
        let off = (p - area.center()) / fit;
        let by = 1.0 / times - 1.0 / now;
        c = [c[0] + (off.x * by) as f64, c[1] - (off.y * by) as f64];
    }
    if let Some(m) = crate::puck::step(ui.ctx()) {
        now = (now * m.slide[2].exp() as f32).clamp(1.0, 30.0);
        let high = (area.height() / (fit * now)) as f64;
        c = [c[0] - m.slide[0] * high, c[1] - m.slide[1] * high];
    }
    let hand = [egui::PointerButton::Middle, egui::PointerButton::Secondary];
    if hand.iter().any(|b| resp.dragged_by(*b)) {
        let d = resp.drag_delta() / (fit * now);
        c = [c[0] - d.x as f64, c[1] + d.y as f64];
    }
    (now > 1.0 + 1e-4).then_some((now, c))
}

/// The paper of a sheet in what is left of `ui`, whole or as `zoom` has it: what the pointer did
/// on it, where it is painted, its place on the screen and the points a millimetre takes there.
pub(super) fn paper(
    ui: &mut egui::Ui,
    sheet: &Sheet,
    zoom: &mut Option<Zoom>,
) -> (egui::Response, egui::Painter, egui::Rect, f32) {
    let avail = ui.available_size();
    let fit = ((avail.x - 4.0) / sheet.width as f32)
        .min((avail.y - 4.0) / sheet.height as f32)
        .max(0.2);
    let (area, resp) = ui.allocate_exact_size(avail, egui::Sense::click_and_drag());
    let whole = (1.0, [0.5 * sheet.width, 0.5 * sheet.height]);
    *zoom = zoomed(ui, &resp, area, fit, zoom.unwrap_or(whole));
    let (times, centre) = zoom.unwrap_or(whole);
    let k = fit * times;
    let corner = area.center() - egui::vec2(centre[0] as f32, -centre[1] as f32) * k;
    let size = egui::vec2(sheet.width as f32, sheet.height as f32) * k;
    let rect = egui::Rect::from_min_size(corner - egui::vec2(0.0, size.y), size);
    let painter = ui.painter_at(area);
    painter.rect_filled(rect, 0.0, egui::Color32::WHITE);
    (resp, painter, rect, k)
}

/// A sheet to look at only: the wheel zooms, the middle or right button moves it, a double click
/// shows it whole.
pub(super) fn look_at(ui: &mut egui::Ui, sheet: &Sheet, zoom: &mut Option<Zoom>) {
    let (resp, painter, rect, k) = paper(ui, sheet, zoom);
    let to = |p: [f64; 2]| {
        egui::pos2(
            rect.left() + p[0] as f32 * k,
            rect.bottom() - p[1] as f32 * k,
        )
    };
    paint(&painter, sheet, k, &to, egui::Color32::from_gray(30), None);
    if resp.double_clicked() {
        *zoom = None;
    }
}

impl Preview {
    /// The sheet drawn to fit what is left of `ui`; dragging a view moves it, dragging a
    /// dimension moves its line, a click picks a dimension or callout. While a dimension is
    /// being placed the pointer picks what it holds to (`key` names it) and where it stands.
    pub(super) fn show(&mut self, ui: &mut egui::Ui, setup: &mut Setup, key: &super::dims::Key) {
        use egui::{pos2, Color32, Pos2};
        let sheet = &self.sheet;
        if sheet.width <= 0.0 {
            ui.weak(tr("Nothing to draw"));
            return;
        }
        let (resp, painter, rect, k) = paper(ui, sheet, &mut self.zoom);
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
        paint(&painter, sheet, k, &to, Color32::from_gray(30), picked);
        for b in &self.marks {
            let room = egui::Rect::from_two_pos(to([b[0], b[1]]), to([b[2], b[3]])).expand(3.0);
            let colour = Color32::from_rgb(214, 90, 0);
            painter.rect_filled(room, 3.0, colour.gamma_multiply(0.12));
            let line = egui::Stroke::new(1.6, colour);
            painter.rect_stroke(room, 3.0, line, egui::StrokeKind::Outside);
        }
        if self.tool.is_some() || self.cutter.is_some() {
            let on = super::dims::Paper {
                painter: &painter,
                resp: &resp,
                k,
                to: &to,
                from: &from,
            };
            match self.cutter.is_some() {
                true => self.cut_open(ui, &on, setup),
                false => self.place(ui, &on, setup, key),
            }
            return;
        }
        let Setup {
            offsets,
            edits,
            placed,
            given,
            ..
        } = setup;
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
                    if let Some(k) = it.placed {
                        return Some(Dragged::Placed(k));
                    }
                    if let Some(g) = &it.given {
                        let item = (it.view.clone(), it.key.clone());
                        return Some(Dragged::Given(g.key.clone(), item, [0.0; 2]));
                    }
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
        let item_of = |k: usize| {
            let it = sheet.items.iter().find(|i| i.placed == Some(k))?;
            Some((it.view.clone(), it.key.clone()))
        };
        let pointer = resp.interact_pointer_pos().or(resp.hover_pos()).map(from);
        let under: Option<Dragged> = pointer.and_then(hit);
        if resp.drag_started_by(egui::PointerButton::Primary) {
            // (what was pressed on: a quick pull has left it by now)
            let pressed = ui.input(|i| i.pointer.press_origin()).map(from).or(pointer);
            self.drag = pressed.and_then(hit).zip(pressed);
            if let Some((Dragged::Given(key, _, _), at)) = &self.drag {
                let grip = sheet_pmi::grip(self, key, *at);
                if let Some((Dragged::Given(_, _, g), _)) = &mut self.drag {
                    *g = grip;
                }
            }
            match &self.drag {
                Some((Dragged::Given(_, item, _), _)) => self.picked = Some(item.clone()),
                Some((Dragged::Item(v, key, ..), _)) => {
                    self.picked = Some((v.clone(), key.clone()));
                }
                Some((Dragged::Placed(k), _)) => self.picked = item_of(*k),
                _ => {}
            }
        }
        if resp.double_clicked() && under.is_none() {
            self.zoom = None;
        }
        if resp.clicked() {
            self.picked = match under.clone() {
                Some(Dragged::Item(v, key, ..)) => Some((v, key)),
                Some(Dragged::Placed(k)) => item_of(k),
                Some(Dragged::Given(_, item, _)) => Some(item),
                _ => None,
            };
        }
        if let (Some((what, start)), Some(now)) = (&self.drag, pointer) {
            let d = [now[0] - start[0], now[1] - start[1]];
            match what {
                // (its value goes where the pointer is)
                Dragged::Placed(k) if d[0].hypot(d[1]) > 0.5 => {
                    if let (Some(to), Some(p)) = (
                        super::dims::moved(&self.views, sheet, &self.held, *k, now),
                        placed.get_mut(*k),
                    ) {
                        p.place = to;
                    }
                }
                Dragged::Placed(_) => {}
                Dragged::Given(key, _, grip) => {
                    let to = sheet_pmi::taken(self, key, *grip, now);
                    if let Some(to) = to.filter(|_| d[0].hypot(d[1]) > 0.5) {
                        given.retain(|g| g.key != *key);
                        given.push(to);
                    }
                }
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
    /// The files (`format`) of the drawing's sheets; none when nothing is shown.
    pub(super) fn drawing_files(&mut self, title: &str, format: DrawingFormat) -> Vec<Vec<u8>> {
        refresh_cache(&self.bodies, &mut self.cache);
        let drawing = &self.settings.drawing;
        drawing_files_of(&self.bodies, &self.cache, drawing, None, title, format)
    }

    /// The Drawing window: the sheets, the views of the open one and what is written on it, then
    /// the file.
    pub(super) fn drawing_ui(&mut self, ctx: &egui::Context) {
        if !self.drawing_open {
            return;
        }
        let mut open = true;
        let (mut export, mut print, mut check) = (false, false, false);
        let before = self.settings.drawing.clone();
        let old = self.check_is_old();
        self.refresh_preview();
        let mut preview = std::mem::take(&mut self.drawing_preview);
        let chosen = self.picked_bodies();
        let drawn: Vec<(u64, String)> =
            self.bodies.iter().map(|b| (b.id, b.name.clone())).collect();
        let camera = {
            let (f, _, u) = self.camera.basis();
            ([f.x, f.y, f.z], [u.x, u.y, u.z])
        };
        // the direction looking square onto the selected planar face, for an auxiliary view
        let face_dir = self.selected_face.and_then(|(id, f)| {
            let b = self.bodies.iter().find(|b| b.id == id)?;
            match crate::model::face_plane(b, self.cache.get(id)?, f)? {
                crate::sketch::SketchPlane::Custom { normal, .. } => Some(normal.map(|v| -v)),
                _ => None,
            }
        });
        let look = super::sheets::Look { face_dir, camera };
        let joints = super::positions::joints(&self.bodies);
        let overfull = preview.sheet.overfull;
        let drawing = &mut self.settings.drawing;
        let checkup = &mut self.drawing_check;
        crate::ui::task_window(tr("Drawing"))
            .open(&mut open)
            .show(ctx, |ui| {
                super::sheets::sheet_tabs(ui, drawing, &mut preview.at);
                // (first of all what was found, as long as it is open)
                if let Some(c) = checkup {
                    match super::drawing_check::found_ui(ui, c, old, &mut preview, drawing) {
                        Asked::Again => check = true,
                        Asked::Close => *checkup = None,
                        Asked::Nothing => {}
                    }
                }
                super::dims::dims_ui(ui, &mut drawing.sheets[preview.at], &mut preview);
                sheet_pmi::given_ui(ui, drawing, &preview);
                super::sheets::format_ui(ui, drawing, preview.at, &chosen, &drawn, overfull);
                super::sheets::views_ui(ui, drawing, &mut preview, &look);
                let sheet = &mut drawing.sheets[preview.at];
                super::positions::positions_ui(ui, sheet, &joints, &preview);
                super::sheet_tables::tables_ui(ui, &mut drawing.sheets[preview.at], &preview);
                let views: Vec<String> = drawing.sheets[preview.at]
                    .views
                    .iter()
                    .map(|v| v.name())
                    .collect();
                let Setup {
                    tolerances: t,
                    title,
                    offsets,
                    edits,
                    dim_style,
                    symbols,
                    given,
                    ..
                } = &mut drawing.sheets[preview.at];
                ui.separator();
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
                            .selected_text(super::sheets::said(&sym.view))
                            .width(60.0)
                            .show_ui(ui, |ui| {
                                for name in &views {
                                    let said = super::sheets::said(name);
                                    ui.selectable_value(&mut sym.view, name.clone(), said);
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
                let on = views.first().cloned().unwrap_or_default();
                ui.add_enabled_ui(!views.is_empty(), |ui| ui.horizontal_wrapped(|ui| {
                    if ui.button(tr("+ Roughness")).clicked() {
                        symbols.push(Symbol {
                            view: on.clone(),
                            at: [0.5, 1.0],
                            kind: SymbolKind::Roughness { ra: 3.2, removal: Removal::Required },
                        });
                    }
                    if ui.button(tr("+ Weld")).clicked() {
                        symbols.push(Symbol {
                            view: on.clone(),
                            at: [0.5, 0.5],
                            kind: SymbolKind::Weld {
                                kind: WeldKind::Fillet,
                                size: 4.0,
                                other_side: false,
                                all_around: false,
                            },
                        });
                    }
                }));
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
                        ("Approved by", &mut title.approved),
                    ] {
                        // (the number of the part drawn stands where none is written)
                        let part = preview.views.as_ref().map(|(_, a)| a.title.number.as_str());
                        let hint = part.filter(|_| label == "Drawing no.").unwrap_or("");
                        ui.label(tr(label));
                        let field = egui::TextEdit::singleline(value).desired_width(170.0);
                        ui.add(field.hint_text(hint));
                        ui.end_row();
                    }
                });
                ui.separator();
                ui.weak(tr(
                    "In the sheet: drag a view to move it, drag a dimension to move its line, click a dimension or callout to pick it. The wheel zooms, the middle or right button moves the sheet, a double click shows it whole.",
                ));
                let by_hand = |key: &str| key.starts_with('P');
                if let Some((v, key)) = preview.picked.clone().filter(|p| !by_hand(&p.1)) {
                    ui.horizontal_wrapped(|ui| {
                        let named = sheet_pmi::named(&preview, &key);
                        let name = named.unwrap_or_else(|| key.split('#').next().unwrap_or("").into());
                        ui.label(format!("{} · {}", super::sheets::said(&v), name));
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
                        .add_enabled(!(edits.is_empty() && given.is_empty()), egui::Button::new(tr("All dimensions back")))
                        .on_hover_text(tf!("{} hidden", hidden))
                        .clicked()
                    {
                        edits.clear();
                        given.clear();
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
                    if ui.button(tr("Export PDF / SVG / DXF / DWG…")).clicked() {
                        export = true;
                    }
                    print = ui.button(tr("Print…")).clicked();
                    check |= ui
                        .button(tr("Check"))
                        .on_hover_text(tr(super::menus::help(super::palette::Cmd::CheckDrawing)))
                        .clicked();
                });
            });
        self.drawing_preview = preview;
        if self.settings.drawing != before {
            self.dirty = true;
        }
        if export {
            self.export_drawing();
        }
        if print {
            self.open_print();
        }
        if check {
            self.check_drawing();
        }
        self.drawing_open = open && !export;
    }

    /// The sheet in the viewport's place while the Drawing tool is open.
    pub(super) fn drawing_sheet_ui(&mut self, ui: &mut egui::Ui) {
        let before = self.settings.drawing.clone();
        let mut preview = std::mem::take(&mut self.drawing_preview);
        preview.near_up_to_date(&self.bodies, &self.cache, &self.settings.drawing);
        preview.marks = super::drawing_check::marks(self.drawing_check.as_ref(), preview.at);
        let (bodies, cache) = (&self.bodies, &self.cache);
        let key = |id: u64, piece: crate::holding::Piece| {
            let part = cache.get(id)?.part.as_ref()?;
            let there = bodies.iter().any(|b| b.id == id);
            there.then(|| crate::holding::target(id, part, piece))?
        };
        egui::Frame::new().inner_margin(16.0).show(ui, |ui| {
            let at = preview.at.min(self.settings.drawing.sheets.len() - 1);
            let setup = &mut self.settings.drawing.sheets[at];
            ui.centered_and_justified(|ui| {
                preview.show(ui, setup, &key);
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
        let drawing = &self.settings.drawing;
        let p = &mut self.drawing_preview;
        p.at = p.at.min(drawing.sheets.len() - 1);
        let k = p.at;
        let setup = &drawing.sheets[k];
        // the views of the other sheets are marked on this one's
        let made_of = format!(
            "{k} {:?} {:?}",
            self.bodies
                .iter()
                .filter(|b| draws(setup, b))
                .map(|b| (b.id, b.rev, b.world_xform(), &b.card))
                .collect::<Vec<_>>(),
            drawing
                .sheets
                .iter()
                .map(|s| (&s.bodies, &s.views))
                .collect::<Vec<_>>(),
        );
        let made_of = match setup.exploded {
            true => format!("{made_of} {:?}", drawing.exploded),
            false => made_of,
        };
        // (another position is as the mates have it)
        let made_of = match setup.others.is_empty() {
            true => made_of,
            false => {
                let mates: Vec<_> = self.bodies.iter().map(|b| (b.id, &b.mates)).collect();
                format!("{made_of} {:?} {mates:?}", setup.others)
            }
        };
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
                p.views = drawing_views_of(&self.bodies, &self.cache, drawing, k);
                p.made_of = made_of;
                p.laid = None;
            } else {
                let (bodies, cache) = (self.bodies.clone(), self.cache.clone());
                let drawing = drawing.clone();
                let rx = self.work.spawn(
                    super::work::SHEET,
                    tr("Drawing").into(),
                    move |_| drawing_views_of(&bodies, &cache, &drawing, k),
                    || None,
                );
                p.job = Some((made_of, rx));
            }
        }
        let laid = (drawing.clone(), k, sheet_pmi::given_to(&self.bodies));
        if p.laid.as_ref() != Some(&laid) {
            p.held = held_of(&self.bodies, &self.cache, (drawing, k));
            p.given = standing(&self.bodies, &self.cache, drawing);
            p.sheet = match &p.views {
                Some((views, ann)) => sheet_of(views, ann, drawing, k, &title, &p.held, &p.given),
                None => Sheet::default(),
            };
            p.laid = Some(laid);
        }
    }

    /// The drawing's title when the title block gives none: the project's name.
    pub(super) fn drawing_title(&self) -> String {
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
            .add_filter(tr("DWG drawing"), &["dwg"])
            .set_file_name("drawing.pdf")
            .save_file()
        else {
            return;
        };
        self.lesson_saw = Some("drawing");
        let format = DrawingFormat::of_path(&path);
        self.when_built(move |app| {
            let (bodies, cache) = app.model_copy();
            let drawing = app.settings.drawing.clone();
            // a PDF holds every sheet, the other formats the one open
            let only = (format != DrawingFormat::Pdf).then_some(app.drawing_preview.at);
            app.export_task(path, move |path| {
                let title = path
                    .file_stem()
                    .map(|s| s.to_string_lossy().into_owned())
                    .unwrap_or_else(|| "drawing".into());
                let bytes = drawing_files_of(&bodies, &cache, &drawing, only, &title, format)
                    .into_iter()
                    .next()?;
                Some((bytes, tf!("Drawing written to {}", path.display())))
            });
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::{Body as ModelBody, Geometry};
    use nurbix_mesh::drawing::{Broken, Detail, Drawn, Paper, Section, Shown};

    /// The first file of the drawing of one sheet made with `setup`.
    fn drawing_file_of(
        bodies: &[ModelBody],
        cache: &BuiltCache,
        setup: &Setup,
        title: &str,
        format: DrawingFormat,
    ) -> Option<Vec<u8>> {
        let drawing = Drawing {
            sheets: vec![setup.clone()],
            ..Drawing::default()
        };
        drawing_files_of(bodies, cache, &drawing, None, title, format)
            .into_iter()
            .next()
    }

    /// The usual sheet with `more` views, lettered from A.
    fn with_views(more: Vec<Drawn>) -> Setup {
        let mut d = Drawing::default();
        for m in more {
            let letter = d.free_letter();
            d.sheets[0].views.push(Shown::new(&letter, m));
        }
        d.sheets.remove(0)
    }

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
            card: Default::default(),
            density: 1.0,
            mates: Vec::new(),
            visible: true,
            rev: 0,
            tail: Default::default(),
            used: false,
            callouts: Vec::new(),
            looks: Default::default(),
            member: None,
        }];
        let mut cache = BuiltCache::default();
        refresh_cache(&bodies, &mut cache);
        (bodies, cache)
    }

    /// A DWG holds what the DXF of the same drawing does.
    #[test]
    fn a_dwg_is_the_same_drawing_as_the_dxf() {
        let bodies = vec![ModelBody {
            geom: Geometry::Cylinder { r: 20.0, h: 30.0 },
            rot: [25.0, 0.0, 0.0],
            ..block().0[0].clone()
        }];
        let mut cache = BuiltCache::default();
        refresh_cache(&bodies, &mut cache);
        let of = |f| drawing_file_of(&bodies, &cache, &Setup::default(), "a", f).unwrap();
        let dxf = String::from_utf8(of(DrawingFormat::Dxf)).unwrap();
        let d = nurbix_dwg::read_dwg(&of(DrawingFormat::Dwg)).unwrap();
        assert_eq!(d.insunits, Some(4));
        let count = |kind: &str| dxf.matches(&format!("\n0\n{kind}\n")).count();
        let has =
            |f: &dyn Fn(&nurbix_dwg::Entity) -> bool| d.entities.iter().filter(|e| f(e)).count();
        use nurbix_dwg::Entity as E;
        assert_eq!(has(&|e| matches!(e, E::Line { .. })), count("LINE"));
        assert_eq!(has(&|e| matches!(e, E::Arc { .. })), count("ARC"));
        assert_eq!(has(&|e| matches!(e, E::Circle { .. })), count("CIRCLE"));
        // the hidden halves of the tilted rims are dashed curves
        let bent = has(&|e| matches!(e, E::Poly { verts, .. } if verts.len() > 2));
        assert_eq!(bent, count("POLYLINE"));
        assert!(bent > 0);
        let skipped = |k: &str| d.skipped.get(k).copied().unwrap_or(0);
        assert_eq!(skipped("TEXT"), count("TEXT"));
        assert_eq!(skipped("SOLID"), count("SOLID"));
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

    #[test]
    fn a_frame_has_its_cut_list_on_the_sheet() {
        let bodies = vec![crate::holding::body(
            3,
            crate::fittings::tests::stand(900.0),
        )];
        let mut cache = BuiltCache::default();
        refresh_cache(&bodies, &mut cache);
        let svg = |cut_table: bool| {
            let setup = Setup {
                cut_table,
                ..Setup::default()
            };
            let made = drawing_file_of(&bodies, &cache, &setup, "a", DrawingFormat::Svg);
            String::from_utf8(made.unwrap()).unwrap()
        };
        let (without, with) = (svg(false), svg(true));
        for want in [">SECTION<", ">SHS 50x50x3<", ">45° / 45°<", ">QTY<"] {
            assert!(with.contains(want) && !without.contains(want), "{want}");
        }
        // (each row's number twice: in the table and in a balloon)
        assert_eq!(
            with.matches(">3<").count(),
            without.matches(">3<").count() + 2
        );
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
        let more = with_views(vec![
            Drawn::Section(Section {
                at: Some(10.0),
                ..Section::default()
            }),
            Drawn::Detail(Detail::default()),
        ]);
        let svg = String::from_utf8(
            drawing_file_of(&bodies, &cache, &more, "d", DrawingFormat::Svg).unwrap(),
        )
        .unwrap();
        // (the detail twice the scale of the other views, which this block gets at 2:1)
        assert!(svg.contains("SECTION A-A") && svg.contains("DETAIL B (4:1)"));
        assert!(pdf.starts_with(b"%PDF-1.4") && pdf.ends_with(b"%%EOF\n"));
        // an auxiliary view, a broken view and a stepped section
        let k = std::f64::consts::FRAC_1_SQRT_2;
        let views = with_views(vec![
            Drawn::Section(Section {
                at: Some(10.0),
                step: Some([10.0, 30.0]),
                ..Section::default()
            }),
            Drawn::Auxiliary {
                dir: [0.0, k, -k],
                up: None,
            },
            Drawn::Broken(Broken::default()),
        ]);
        let svg = String::from_utf8(
            drawing_file_of(&bodies, &cache, &views, "d", DrawingFormat::Svg).unwrap(),
        )
        .unwrap();
        for want in ["SECTION A-A", "AUXILIARY B", "BROKEN C"] {
            assert!(svg.contains(want), "{want} missing");
        }
        let of = |p: &str| DrawingFormat::of_path(std::path::Path::new(p));
        assert_eq!(of("e.DWG"), DrawingFormat::Dwg);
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

    #[test]
    fn sheets_become_the_pages_of_one_pdf_or_files_of_their_own() {
        // two blocks: the first sheet an assembly drawing, the second one block alone
        let mut bodies = block().0;
        bodies.push(ModelBody {
            id: 2,
            name: "Pin".into(),
            geom: Geometry::Cylinder { r: 4.0, h: 25.0 },
            pos: [60.0, 0.0, 0.0],
            ..bodies[0].clone()
        });
        let mut cache = BuiltCache::default();
        refresh_cache(&bodies, &mut cache);
        let mut drawing = Drawing::default();
        let k = drawing.add_sheet(0);
        drawing.sheets[k].bodies = Some(vec![2]);
        drawing.sheets[k].format.paper = Paper::A4;
        drawing.sheets[k].views = vec![Shown::side(Side::Front), Shown::side(Side::Top)];
        let files = |only, f| drawing_files_of(&bodies, &cache, &drawing, only, "t", f);
        let svg: Vec<String> = files(None, DrawingFormat::Svg)
            .into_iter()
            .map(|b| String::from_utf8(b).unwrap())
            .collect();
        assert_eq!(svg.len(), 2);
        assert!(svg[0].contains("Sheet 1 / 2") && svg[0].contains(">ITEM<"));
        // the part's own sheet: its diameter and tolerances, no list
        assert!(svg[1].contains("Sheet 2 / 2") && !svg[1].contains(">ITEM<"));
        let (one, two) = (svg[0].contains(">Ø8<"), svg[1].contains(">Ø8<"));
        assert!(two && !one, "{}", svg[1]);
        assert_eq!(files(Some(1), DrawingFormat::Svg).len(), 1);
        // one PDF, a page of A3 and one of A4
        let pdf = files(None, DrawingFormat::Pdf);
        assert_eq!(pdf.len(), 1);
        let text = String::from_utf8_lossy(&pdf[0]).into_owned();
        assert!(text.contains("/Count 2"));
        assert!(text.contains("[0 0 1190.55 841.89]") && text.contains("[0 0 841.89 595.28]"));
        // a sheet of a body that is gone is left out
        drawing.sheets[k].bodies = Some(vec![9]);
        let left = drawing_files_of(&bodies, &cache, &drawing, None, "t", DrawingFormat::Svg);
        assert_eq!(left.len(), 1);
        let path = sheet_path(std::path::Path::new("out/plate.svg"), 2);
        assert_eq!(path, std::path::Path::new("out/plate-2.svg"));
    }
}
