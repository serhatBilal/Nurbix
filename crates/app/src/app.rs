//! Application shell: menus, feature tree, properties and the 3D viewport.

use crate::camera::Camera;
use crate::gpu::{GpuResources, SceneCpu, Uniforms, ViewCallback};
use crate::i18n::{tf, tr, tr_lead};
use crate::model::*;
use crate::sketch::{SketchData, SketchOp, SketchPlane};
use crate::sketcher::{Join, Outcome, SketchSession};
use eframe::egui::{self, Color32, Key, PointerButton, Pos2, Sense, Stroke, Vec2};
use eframe::egui_wgpu;
use nurbix_mesh::csg::BoolOp;
use nurbix_nurbs::Vec3;

mod cam;
mod cut2d;
mod deviation;
pub(crate) mod drawing;
mod faces;
mod fasteners;
mod fea;
mod gview;
mod help;
mod holes;
mod knit;
mod minkowski;
mod mold;
mod palette;
mod patterns;
mod plastic;
mod relief;
mod render;
mod ribbon;
mod samples;
mod surfaces;
mod tools;
mod viewcube;
mod welcome;
use crate::files::PALETTE;
use std::path::PathBuf;
use std::sync::Arc;

/// Seconds of a mate's run from one limit to the other and back.
const MATE_PERIOD: f64 = 4.0;

/// Pull directions offered by the draft analysis.
const PULLS: [(&str, [f64; 3]); 6] = [
    ("+Z", [0.0, 0.0, 1.0]),
    ("−Z", [0.0, 0.0, -1.0]),
    ("+X", [1.0, 0.0, 0.0]),
    ("−X", [-1.0, 0.0, 0.0]),
    ("+Y", [0.0, 1.0, 0.0]),
    ("−Y", [0.0, -1.0, 0.0]),
];

/// Create ▸ Reference geometry: what to make (0 plane offset, 1 plane at an angle, 2 plane
/// through three measured points, 3 axis through two measured points, 4 axis of the picked
/// cylinder or cone, 5 axis along the picked straight edge, 6 point at the last measured
/// point), the base plane (0–2 XY/XZ/YZ, 3 the picked face, 4 + k reference plane k), the axis
/// to turn about (0–2 X/Y/Z, 3 the picked edge, 4 + k reference axis k), distance and angle.
#[derive(Clone, Copy)]
struct RefDialog {
    kind: usize,
    base: usize,
    axis: usize,
    dist: f64,
    angle: f64,
}

/// A motion study run on a mate (see [`crate::model::motion_study`]).
struct MotionStudy {
    body: u64,
    mate: usize,
    steps: Vec<crate::model::MotionStep>,
    /// The mate's value before the study (put back when it closes).
    before: f64,
    shown: usize,
}

/// Modify ▸ Split body: the cutting plane (0 = X, 1 = Y, 2 = Z at `at`, 3 = the picked planar
/// face) and which halves to keep (0 both, 1 the side the plane's normal points to, 2 the other).
#[derive(Clone, Copy)]
struct SplitDialog {
    plane: usize,
    at: f64,
    keep: usize,
}

#[derive(Clone, Copy)]
struct PatternDialog {
    circular: bool,
    count: u32,
    offset: [f64; 3],
    axis: [f64; 3],
    angle: f64,
}

/// Common materials as (name, density in g/mm³): with the model in millimetres the mass
/// comes out in grams.
const MATERIALS: [(&str, f64); 7] = [
    ("Steel", 7.85e-3),
    ("Stainless steel", 8.0e-3),
    ("Aluminium", 2.70e-3),
    ("Copper", 8.96e-3),
    ("Brass", 8.5e-3),
    ("Titanium", 4.51e-3),
    ("ABS plastic", 1.04e-3),
];

/// What Properties knows of the values of a body bound to expressions of the parameters.
struct BindCtx<'a> {
    body: u64,
    /// The expression of each bound value, by place and name.
    bound: std::collections::HashMap<(Vec<u32>, String), String>,
    /// The parameters' values.
    vars: &'a std::collections::HashMap<String, f64>,
}

/// Bindings asked for in Properties this frame: (place, name, expression or none to free).
#[derive(Default)]
struct BindRequests {
    made: Vec<(Vec<u32>, String, Option<String>)>,
    open_window: bool,
}

/// A value of a body in Properties: `drag` edits it, or, when an expression of the parameters
/// drives it, the expression and the value `now` are shown instead. A right click binds the
/// value to an expression (shown worked out while typed) or frees it.
fn bindable(
    ui: &mut egui::Ui,
    now: f64,
    drag: egui::DragValue<'_>,
    (at, field): (&[u32], &str),
    ctx: &BindCtx,
    out: &mut BindRequests,
) -> egui::Response {
    let key = (at.to_vec(), field.to_string());
    let driven = ctx.bound.get(&key);
    let r = match driven {
        None => ui.add(drag),
        Some(e) => ui
            .add(
                egui::Label::new(
                    egui::RichText::new(format!("{e} = {}", crate::expr::show(now)))
                        .color(Color32::from_rgb(130, 190, 255)),
                )
                .sense(Sense::click()),
            )
            .on_hover_text(tr(
                "Driven by Edit > Parameters; right click to change or free it",
            )),
    };
    r.context_menu(|ui| {
        let id = ui.make_persistent_id(("bind", ctx.body, &key));
        let mut text: String = ui
            .data_mut(|d| d.get_temp(id))
            .or_else(|| driven.cloned())
            .unwrap_or_default();
        ui.label(tf!("Drive {} by an expression", field));
        let edit = ui.add(
            egui::TextEdit::singleline(&mut text)
                .hint_text("e.g. w / 2")
                .desired_width(160.0),
        );
        let worked = crate::expr::eval(text.trim(), ctx.vars);
        match &worked {
            Ok(v) => {
                ui.weak(format!("= {}", crate::expr::show(*v)));
            }
            Err(e) if !text.trim().is_empty() => {
                ui.colored_label(Color32::LIGHT_RED, e);
            }
            Err(_) => {
                ui.weak(tr(
                    "names of parameters, numbers, + − * / ^ ( ), sin, sqrt, min, max…",
                ));
            }
        }
        let enter = edit.lost_focus() && ui.input(|i| i.key_pressed(Key::Enter));
        ui.horizontal(|ui| {
            let bind = ui.add_enabled(worked.is_ok(), egui::Button::new(tr("Bind")));
            if worked.is_ok() && (bind.clicked() || enter) {
                out.made
                    .push((key.0.clone(), key.1.clone(), Some(text.trim().to_string())));
                ui.close();
            }
            if driven.is_some() && ui.button(tr("Free")).clicked() {
                out.made.push((key.0.clone(), key.1.clone(), None));
                ui.close();
            }
            if ui.button(tr("Parameters…")).clicked() {
                out.open_window = true;
                ui.close();
            }
        });
        ui.data_mut(|d| d.insert_temp(id, text));
    });
    r
}

/// The cosmetic thread of a tapped hole in the 3D view: a ring at its major diameter around the
/// mouth, lifted a little off the face so it shows on it (nothing for other holes).
fn thread_ring(h: &crate::hole::HoleNote) -> Vec<crate::gpu::LineVertex> {
    let Some((major, _)) = h.thread else {
        return Vec::new();
    };
    let a = h.dir * -1.0;
    let x = if a.x.abs() < 0.9 {
        nurbix_nurbs::Vec3::new(1.0, 0.0, 0.0)
    } else {
        nurbix_nurbs::Vec3::new(0.0, 1.0, 0.0)
    };
    let u = (x - a * x.dot(a)) * (1.0 / (x - a * x.dot(a)).length());
    let v = a.cross(u);
    let r = major / 2.0;
    let c = h.mouth + a * (0.02 * r).max(1e-3);
    let at = |k: usize| {
        let th = std::f64::consts::TAU * k as f64 / 48.0;
        let p = c + u * (r * th.cos()) + v * (r * th.sin());
        crate::gpu::LineVertex {
            pos: [p.x as f32, p.y as f32, p.z as f32],
            color: [0.35, 0.75, 1.0],
        }
    };
    (0..48).flat_map(|k| [at(k), at(k + 1)]).collect()
}

/// The preset whose density matches, else "Custom".
fn material_name(density: f64) -> &'static str {
    MATERIALS
        .iter()
        .find(|(_, d)| (d - density).abs() <= 1e-9 * d.max(1.0) + 1e-12)
        .map_or("Custom", |(n, _)| n)
}

/// The measurement as plain text: the distance and deltas of the first segment, the length of
/// the second and the angle between them when there are three points.
fn measure_text(pts: &[nurbix_nurbs::Vec3]) -> String {
    let mut out = String::new();
    for (i, w) in pts.windows(2).enumerate() {
        let d = w[1] - w[0];
        if i == 0 {
            out += &tf!(
                "distance {:.6} (dx {:.6}, dy {:.6}, dz {:.6})",
                d.length(),
                d.x,
                d.y,
                d.z
            );
        } else {
            out += &tf!("\nsecond distance {:.6}", d.length());
        }
    }
    if let [a, b, c] = pts[..] {
        if let Some(angle) = angle_at(a, b, c) {
            out += &tf!("\nangle {:.4}°", angle.to_degrees());
        }
    }
    out
}

/// Angle at `b` between the segments to `a` and `c`; `None` if either has no length.
fn angle_at(a: nurbix_nurbs::Vec3, b: nurbix_nurbs::Vec3, c: nurbix_nurbs::Vec3) -> Option<f64> {
    let (u, v) = (a - b, c - b);
    let (lu, lv) = (u.length(), v.length());
    (lu > 1e-12 && lv > 1e-12).then(|| (u.dot(v) / (lu * lv)).clamp(-1.0, 1.0).acos())
}

impl Default for PatternDialog {
    fn default() -> Self {
        Self {
            circular: false,
            count: 4,
            offset: [5.0, 0.0, 0.0],
            axis: [0.0, 0.0, 1.0],
            angle: 360.0,
        }
    }
}

struct Shot {
    path: PathBuf,
    frame: u32,
    /// Filled by the screenshot callback once the GPU read-back finishes.
    image: std::sync::Arc<std::sync::Mutex<Option<std::sync::Arc<egui::ColorImage>>>>,
}

/// A shell worked out in the background: the body, its revision when asked, the wall, the
/// faces left open and where the outcome arrives.
struct ShellJob {
    id: u64,
    rev: u64,
    thickness: f64,
    open: Vec<crate::model::PlaneRef>,
    rx: std::sync::mpsc::Receiver<Result<(), String>>,
}

pub struct NurbixApp {
    bodies: Vec<Body>,
    cache: BuiltCache,
    selected: Option<u64>,
    next_id: u64,
    next_rev: u64,
    /// Undo and redo steps: the bodies and the parameters (rows, bindings) as they were.
    undo: Vec<(Vec<Body>, ParamState)>,
    redo: Vec<(Vec<Body>, ParamState)>,
    camera: Camera,
    scene: Option<Arc<SceneCpu>>,
    upload_pending: bool,
    scene_gen: u64,
    show_faces: bool,
    show_edges: bool,
    show_grid: bool,
    /// PMI of imported bodies, and whether its callouts are drawn.
    pmi: crate::model::Pmi,
    show_pmi: bool,
    /// Bodies placed many times or small on screen drawn coarse, those out of view not drawn.
    lod: bool,
    /// The last frame's view-projection and viewport height (for NURBIX_STATS).
    last_view_proj: crate::camera::Mat4,
    last_height_px: f32,
    /// The PMI list window, and the item picked in it (body, item).
    pmi_open: bool,
    pmi_pick: Option<(u64, usize)>,
    /// The saved view on: (body, index into its PMI's views); only its callouts are drawn.
    pmi_view: Option<(u64, usize)>,
    /// Width over height of the 3D view, as last drawn.
    view_aspect: f64,
    status: String,
    shot: Option<Shot>,
    /// Frame times gathered for `NURBIX_BENCH` (see [`crate::bench`]).
    bench: Option<crate::bench::Bench>,
    /// Set by UI code when the user starts an edit; the pre-edit state becomes an undo step.
    edit_started: bool,
    sketch: Option<SketchSession>,
    bool_dialog: Option<(Option<u64>, Option<u64>, BoolOp)>,
    pattern: Option<PatternDialog>,
    face_mode: bool,
    selected_face: Option<(u64, usize)>,
    measure_mode: bool,
    measure: Vec<nurbix_nurbs::Vec3>,
    /// Section plane: (axis 0..3, offset, keep the far side).
    section: Option<(usize, f64, bool)>,
    build_rx: Option<std::sync::mpsc::Receiver<Vec<BuildResult>>>,
    /// Files being read in the background, in the order asked for (see `import_later`).
    imports: Vec<(
        PathBuf,
        std::sync::mpsc::Receiver<Result<crate::files::Imported, String>>,
    )>,
    /// A shell being worked out in the background (a large free-form body takes a while).
    shell_job: Option<ShellJob>,
    fit_pending: bool,
    edge_mode: bool,
    /// Face (body, world origin, outward normal) other bodies are mated to.
    mate_anchor: Option<(u64, nurbix_nurbs::Vec3, nurbix_nurbs::Vec3)>,
    bom_open: bool,
    /// Project settings saved with the bodies (drawing tolerances).
    settings: crate::doc::Settings,
    /// File ▸ Export drawing: the window of tolerance values before the file dialog.
    drawing_open: bool,
    /// The sheet shown in the Drawing window.
    drawing_preview: drawing::Preview,
    /// Draft analysis: the pull direction (index into [`PULLS`]) and the minimum draft (degrees).
    draft_pull: usize,
    draft_min: f64,
    /// What the draft colours were made for (pull, minimum, placements), and the class areas.
    draft_key: u64,
    draft_areas: Option<(u64, [f64; 3])>,
    /// View ▸ Interference check: the window, the last check (with what it was made for) and
    /// the overlap picked in it.
    interference_open: bool,
    clash: Option<(u64, ClashReport)>,
    clash_pick: Option<usize>,
    /// A mate run between its limits: the body, the time its motion started from its lower
    /// limit, and the slide (or angle) to put back when it stops.
    mate_motion: Option<(u64, f64, f64)>,
    /// The last motion study, its body, mate and the mate's value before it, the step shown;
    /// and how many steps a study takes.
    motion: Option<MotionStudy>,
    motion_steps: usize,
    /// File ▸ Revisions: open, the note for the next one, the last comparison (revision, lines).
    revisions_open: bool,
    revision_note: String,
    revision_diff: Option<(u32, Vec<String>)>,
    /// Plugins: the manager window, the last run's log, and a run going on.
    render: render::RenderState,
    mold: mold::MoldState,
    plugins_open: bool,
    plugin_log: String,
    plugin_job: Option<std::sync::mpsc::Receiver<(String, Result<crate::plugins::Run, String>)>>,
    /// Help ▸ About.
    about_open: bool,
    /// The look in force, and whether it changed this frame (to apply and keep it).
    theme: crate::ui::theme::Theme,
    theme_changed: bool,
    settings_open: bool,
    /// The ribbon's chosen tab.
    ribbon_tab: usize,
    /// The view cube's turn under way.
    view_turn: Option<viewcube::ViewTurn>,
    /// Whether the side panels are shown, and which fitted the window when last looked at
    /// (a window grown or shrunk past a panel's room shows or hides it; the user's choice
    /// stands until then).
    tree_open: bool,
    props_open: bool,
    panels_fit: Option<(bool, bool)>,
    /// A newer release to tell about, and GitHub's answer under way.
    update: Option<crate::update::Release>,
    update_rx: Option<std::sync::mpsc::Receiver<Option<crate::update::Release>>>,
    /// What About's "check now" found ("" while asking).
    update_note: Option<String>,
    /// The crash report of an earlier session, to tell of.
    crash_notice: Option<PathBuf>,
    /// The Help windows, and the graphics adapter in use (for problem reports).
    help: help::HelpState,
    gpu_info: String,
    /// Command search (Ctrl+K), while open.
    palette: Option<palette::Palette>,
    /// View ▸ Exploded view: the window, how far the bodies move apart (1 = twice as far from
    /// the middle) and along which axes.
    explode_open: bool,
    explode: f64,
    explode_axes: [bool; 3],
    /// Modify ▸ Split body, while open.
    split: Option<SplitDialog>,
    /// Create ▸ Reference geometry, while open.
    ref_dialog: Option<RefDialog>,
    /// Modify ▸ Hole…, while open.
    hole_dialog: Option<holes::HoleDialog>,
    plastic: Option<plastic::PlasticDialog>,
    /// Modify ▸ Feature pattern…, while open.
    feature_pattern: Option<patterns::FeaturePatternDialog>,
    /// Create ▸ Standard part…, while open.
    standard_part: Option<fasteners::StandardPartDialog>,
    /// Modify ▸ Knit surfaces…, while open.
    knit_dialog: Option<knit::KnitDialog>,
    /// A face a demo keeps picked.
    demo_face: Option<(u64, usize)>,
    /// Where the picked face was clicked (world).
    face_hit: Option<nurbix_nurbs::Vec3>,
    /// Edit ▸ Parameters: the window, the values last worked out, and the row that failed.
    params_open: bool,
    /// Parameters or bindings changed: work them out again.
    params_dirty: bool,
    param_values: std::collections::HashMap<String, f64>,
    param_error: Option<(usize, String)>,
    analysis: Analysis,
    zebra: bool,
    curv: CurvCache,
    /// Axis (body, world point, unit direction) other bodies are aligned to.
    axis_anchor: Option<(u64, nurbix_nurbs::Vec3, nurbix_nurbs::Vec3)>,
    /// The radius of the cylinder the axis anchor is of (for tangent mates).
    axis_anchor_radius: Option<f64>,
    /// A sphere's centre (body, world point) other bodies' spheres are held on by ball joints.
    ball_anchor: Option<(u64, nurbix_nurbs::Vec3)>,
    /// A body with mates moved by hand this frame: where it stood (position, rotation); the
    /// bodies joined to it go with it.
    group_moved: Option<(u64, [f64; 3], [f64; 3])>,
    /// The flat pattern of a sheet metal body asked for: as a body (`true`) or as a DXF.
    sheet_flat: Option<(u64, bool)>,
    selected_edge: Option<(u64, usize)>,
    /// Edges picked together with Ctrl+click: the body, its revision when they were picked and
    /// the edges in pick order (the picked edge among them).
    edge_set: Option<(u64, u64, Vec<usize>)>,
    /// Sweep paths along the picked edges, with the selection they were made for.
    edge_hints: Option<(EdgeHintsKey, crate::sketcher::EdgeHints)>,
    /// Curves picked for surfaces (Shift+click edges in edge mode).
    curves: Vec<surfaces::PickedCurve>,
    cam: cam::CamState,
    cut2d: cut2d::Cut2dState,
    deviation: Box<deviation::DeviationState>,
    relief: Box<relief::ReliefState>,
    tools: tools::ToolLibrary,
    /// The Minkowski sum window: the body and the convex body.
    minkowski_dialog: Option<(Option<u64>, Option<u64>)>,
    gview: gview::GcodeView,
    continuity_dialog: Option<surfaces::ContinuityDialog>,
    /// The window of a surface tool (offset, thicken, extend, trim).
    surface_tool: Option<surfaces::SurfaceTool>,
    /// The window of Move face or Draft faces.
    face_tool: Option<faces::FaceTool>,
    fea: fea::FeaState,
    round: Option<(bool, f64)>,
    /// Body and body-local position of a picked edge end point (a corner candidate).
    selected_corner: Option<(u64, [f64; 3])>,
    /// The open round dialog blends a corner instead of an edge.
    round_corner: bool,
    /// Wall thickness while the shell dialog is open.
    shell_dialog: Option<f64>,
    /// End size for a variable-radius fillet, when enabled in the dialog.
    round_end: Option<f64>,
    /// The round dialog also rounds the edges that run on smoothly from the picked one.
    round_chain: bool,
    /// Those edges while the dialog is open, for the (body, edge, revision) they were found for.
    round_chain_edges: Option<((u64, usize, u64), Vec<usize>)>,
    path: Option<PathBuf>,
    dirty: bool,
    last_title: String,
    /// The autosave of this session (none: turned off, or screenshots and demos).
    autosave: Option<crate::autosave::Session>,
    /// Edits made (undo steps, undos and redos), counted for the autosave.
    edits: u64,
    /// `edits` when the autosave was last written (or the work saved), and when.
    autosaved: (u64, std::time::Instant),
    autosave_job: Option<std::thread::JoinHandle<std::io::Result<()>>>,
    /// Unsaved work of earlier sessions, offered at start.
    recover: Vec<crate::autosave::Leftover>,
}

/// The selection a set of sweep path hints was made for: body, picked edges, the picked edge,
/// the body's mesh and its placement.
type EdgeHintsKey = (u64, Vec<usize>, usize, usize, nurbix_brep::Xform);

/// The parameters' rows (name, expression) and bindings, as an undo step keeps them.
type ParamState = (Vec<(String, String)>, Vec<crate::doc::Binding>);

/// What a click in the model tree asks for.
#[derive(Clone)]
enum TreeAction {
    Select(u64),
    /// Show these bodies only.
    Isolate(Vec<u64>),
    Show(Vec<u64>, bool),
    Duplicate(u64),
    Delete(u64),
    ShowAll,
    Rename(u64),
    /// Roll the body back or forward: so many of its history entries stay in force.
    Roll(u64, usize),
}

/// Which side panels a window `width` wide has room for: (tree, properties).
fn panels_fit(width: f32) -> (bool, bool) {
    (width >= 820.0, width >= 1100.0)
}

/// The icon of a body in the tree, by what it is.
fn body_icon(label: &str) -> crate::ui::icons::Icon {
    use crate::ui::icons::Icon;
    match label {
        "Box" => Icon::Box,
        "Cylinder" => Icon::Cylinder,
        "Sphere" => Icon::Sphere,
        "Cone" => Icon::Cone,
        "Torus" => Icon::Torus,
        "Boolean" => Icon::Boolean,
        "Chamfer" => Icon::Chamfer,
        "Fillet" | "Corner blend" => Icon::Fillet,
        "Shell" => Icon::Shell,
        "Sketch" => Icon::Sketch,
        "Mesh" => Icon::MeshSolid,
        "Pattern" => Icon::Pattern,
        "Standard part" => Icon::StandardPart,
        "Thread" => Icon::Thread,
        "Surface" => Icon::Plane,
        "Sheet metal" => Icon::Knit,
        _ => Icon::Box,
    }
}

/// The rows of one assembly group: its sub-assemblies (collapsible, with a visibility box for
/// all their bodies), then its bodies.
fn tree_rows(
    ui: &mut egui::Ui,
    node: &AssemblyGroup,
    bodies: &mut [Body],
    (selected, cache): (Option<u64>, &BuiltCache),
    action: &mut Option<TreeAction>,
    toggled: &mut bool,
) {
    for g in &node.groups {
        let members = g.members();
        let ids: Vec<u64> = members.iter().map(|&i| bodies[i].id).collect();
        let shown = members.iter().filter(|&&i| bodies[i].visible).count();
        let id = ui.make_persistent_id(("assembly", &g.path));
        egui::collapsing_header::CollapsingState::load_with_default_open(ui.ctx(), id, true)
            .show_header(ui, |ui| {
                let mut all = shown == members.len();
                let boxed = egui::Checkbox::new(&mut all, "")
                    .indeterminate(shown > 0 && shown < members.len());
                if ui.add(boxed).changed() {
                    for &i in &members {
                        bodies[i].visible = all;
                    }
                    *toggled = true;
                }
                let r = ui
                    .add(
                        egui::Label::new(
                            egui::RichText::new(format!("{}  ({})", g.name, members.len()))
                                .strong(),
                        )
                        .sense(egui::Sense::click()),
                    )
                    .on_hover_text(&g.path);
                r.context_menu(|ui| {
                    if ui.button(tr("Show only this group")).clicked() {
                        *action = Some(TreeAction::Isolate(ids.clone()));
                        ui.close();
                    }
                    if ui.button(tr("Show group")).clicked() {
                        *action = Some(TreeAction::Show(ids.clone(), true));
                        ui.close();
                    }
                    if ui.button(tr("Hide group")).clicked() {
                        *action = Some(TreeAction::Show(ids.clone(), false));
                        ui.close();
                    }
                });
            })
            .body(|ui| tree_rows(ui, g, bodies, (selected, cache), action, toggled));
    }
    // what each body hangs on (by name), for the rows under it
    let deps = crate::model::dependencies(bodies);
    let mut needs: std::collections::HashMap<u64, Vec<String>> = std::collections::HashMap::new();
    if !deps.is_empty() {
        let names: std::collections::HashMap<u64, &str> =
            bodies.iter().map(|b| (b.id, b.name.as_str())).collect();
        for (from, to, _) in deps {
            if let Some(name) = names.get(&to) {
                needs
                    .entry(from)
                    .or_default()
                    .push(leaf_name(name).to_string());
            }
        }
    }
    // a body's row out of sight takes its place without being drawn (thousands of rows a
    // frame otherwise): its height as the last row drawn had it
    let row_key = egui::Id::unique("tree row height");
    let mut row_h = ui
        .data(|d| d.get_temp::<f32>(row_key))
        .unwrap_or(ui.spacing().interact_size.y);
    let no_needs = Vec::new();
    for &i in &node.bodies {
        let b = &mut bodies[i];
        let mated: Vec<&String> = needs.get(&b.id).unwrap_or(&no_needs).iter().collect();
        if selected != Some(b.id) && mated.is_empty() {
            let size = Vec2::new(ui.available_width(), row_h);
            if !ui.is_rect_visible(egui::Rect::from_min_size(ui.cursor().min, size)) {
                ui.allocate_space(size);
                continue;
            }
        }
        // the selected body's features, the rollback bar among them, and what it hangs on
        let rows = (selected == Some(b.id)).then(|| crate::model::feature_tree(b));
        let id = b.id;
        let under = |ui: &mut egui::Ui, action: &mut Option<TreeAction>| {
            let Some((features, active)) = &rows else {
                return;
            };
            if features.len() > 1 {
                for (k, f) in features.iter().enumerate() {
                    ui.horizontal(|ui| {
                        ui.add_space(28.0);
                        let text = egui::RichText::new(format!("{}. {}", k + 1, tr_lead(f))).small();
                        let text = if k < *active { text } else { text.weak().italics() };
                        let r = ui
                            .add(egui::Label::new(text).sense(egui::Sense::click()))
                            .on_hover_text(tr(
                                "click to roll the body back to just after this feature; what is done then goes under the later ones",
                            ));
                        if r.clicked() {
                            *action = Some(TreeAction::Roll(id, k + 1));
                        }
                    });
                    if k + 1 == *active && *active < features.len() {
                        ui.horizontal(|ui| {
                            ui.add_space(28.0);
                            ui.colored_label(
                                Color32::from_rgb(230, 170, 60),
                                egui::RichText::new(tr("--- rolled back to here ---")).small(),
                            );
                            if ui.small_button(tr("forward")).clicked() {
                                *action = Some(TreeAction::Roll(id, usize::MAX));
                            }
                        });
                    }
                }
            }
            for name in &mated {
                ui.horizontal(|ui| {
                    ui.add_space(28.0);
                    ui.weak(egui::RichText::new(tf!("needs {} (mate)", name)).small());
                });
            }
        };
        let drawn = ui.horizontal(|ui| {
            let eye = if b.visible {
                crate::ui::icons::Icon::Eye
            } else {
                crate::ui::icons::Icon::EyeOff
            };
            let r = crate::ui::icons::button(ui, eye, None, 14.0, false, true)
                .on_hover_text(tr(if b.visible { "Hide" } else { "Show" }));
            if r.clicked() {
                b.visible = !b.visible;
                *toggled = true;
            }
            let failed = cache.get(b.id).and_then(|c| c.error.clone());
            let pal = crate::ui::palette(ui.ctx());
            let (icon_rect, _) = ui.allocate_exact_size(Vec2::splat(16.0), egui::Sense::hover());
            let icon_color = if failed.is_some() {
                pal.danger
            } else if b.visible {
                pal.text_dim
            } else {
                pal.text_faint
            };
            crate::ui::icons::paint(
                ui.painter(),
                icon_rect,
                body_icon(b.geom.label()),
                icon_color,
            );
            let label = format!(
                "{}{}{}  ·  {}",
                if failed.is_some() { "(!) " } else { "" },
                if b.has_mates() { "[M] " } else { "" },
                leaf_name(&b.name),
                tr(b.geom.label())
            );
            let text = egui::RichText::new(label);
            let text = if failed.is_some() {
                text.color(pal.danger)
            } else if !b.visible {
                text.color(pal.text_faint)
            } else {
                text
            };
            let mut r = ui.selectable_label(selected == Some(b.id), text);
            if let Some(e) = failed {
                r = r.on_hover_text(e);
            } else if b.name.contains('/') {
                r = r.on_hover_text(&b.name);
            }
            if r.clicked() {
                *action = Some(TreeAction::Select(b.id));
            }
            if r.double_clicked() {
                *action = Some(TreeAction::Rename(b.id));
            }
            r.context_menu(|ui| {
                if ui.button(tr("Select")).clicked() {
                    *action = Some(TreeAction::Select(b.id));
                    ui.close();
                }
                if ui.button(tr("Rename")).clicked() {
                    *action = Some(TreeAction::Rename(b.id));
                    ui.close();
                }
                if ui.button(tr("Isolate (hide others)")).clicked() {
                    *action = Some(TreeAction::Isolate(vec![b.id]));
                    ui.close();
                }
                if ui.button(tr("Duplicate")).clicked() {
                    *action = Some(TreeAction::Duplicate(b.id));
                    ui.close();
                }
                ui.separator();
                if ui.button(tr("Delete")).clicked() {
                    *action = Some(TreeAction::Delete(b.id));
                    ui.close();
                }
            });
        });
        row_h = drawn.response.rect.height();
        under(ui, action);
    }
    ui.data_mut(|d| d.insert_temp(row_key, row_h));
}

/// What the device must have for the viewport's lists of draws.
fn wgpu_need() -> egui_wgpu::wgpu::Features {
    egui_wgpu::wgpu::Features::INDIRECT_FIRST_INSTANCE
}

impl NurbixApp {
    pub fn new(
        cc: &eframe::CreationContext<'_>,
        screenshot: Option<PathBuf>,
        open: Option<PathBuf>,
        demo: Option<String>,
    ) -> Self {
        let rs = cc
            .wgpu_render_state
            .as_ref()
            .expect("wgpu backend required");
        rs.renderer
            .write()
            .callback_resources
            .insert(GpuResources::new(&rs.device, rs.target_format, {
                // lists of draws when the device was given what they need (NURBIX_NO_INDIRECT
                // draws one by one, as a device without it does)
                let need = wgpu_need();
                !need.is_empty()
                    && rs.device.features().contains(need)
                    && std::env::var("NURBIX_NO_INDIRECT").is_err()
            }));

        crate::ui::install_fonts(&cc.egui_ctx);
        crate::ui::set_theme(&cc.egui_ctx, crate::ui::theme::Theme::saved());
        let gpu_info;
        {
            // the graphics adapter in the log: the first thing to know about a display problem
            let a = rs.adapter.get_info();
            gpu_info = format!(
                "{} ({:?}, {:?}, {})",
                a.name, a.device_type, a.backend, a.driver_info
            );
            log::info!(
                "graphics: {} ({:?}, {:?}, driver {} {})",
                a.name,
                a.device_type,
                a.backend,
                a.driver,
                a.driver_info
            );
        }

        let screenshot_free = screenshot.is_none();
        let mut app = Self {
            bodies: Vec::new(),
            cache: BuiltCache::default(),
            selected: None,
            next_id: 1,
            next_rev: 1,
            undo: Vec::new(),
            redo: Vec::new(),
            camera: Camera::default(),
            scene: None,
            upload_pending: true,
            scene_gen: 0,
            show_faces: true,
            show_edges: true,
            show_grid: true,
            pmi: Default::default(),
            show_pmi: true,
            // NURBIX_LOD=0 draws every placement in full
            lod: std::env::var("NURBIX_LOD").map_or(true, |v| v.trim() != "0"),
            last_view_proj: [[0.0; 4]; 4],
            last_height_px: 1.0,
            pmi_open: false,
            pmi_pick: None,
            pmi_view: None,
            view_aspect: 1.5,
            status: tr("Ready").into(),
            bench: crate::bench::Bench::from_env(),
            shot: screenshot.map(|path| Shot {
                path,
                frame: 0,
                image: Default::default(),
            }),
            edit_started: false,
            sketch: None,
            bool_dialog: None,
            pattern: None,
            face_mode: false,
            selected_face: None,
            measure_mode: false,
            measure: Vec::new(),
            section: None,
            build_rx: None,
            imports: Vec::new(),
            shell_job: None,
            fit_pending: false,
            edge_mode: false,
            mate_anchor: None,
            bom_open: false,
            settings: Default::default(),
            drawing_open: false,
            drawing_preview: Default::default(),
            draft_pull: 0,
            draft_min: 1.0,
            draft_key: 0,
            draft_areas: None,
            interference_open: false,
            clash: None,
            clash_pick: None,
            mate_motion: None,
            motion: None,
            motion_steps: 24,
            revisions_open: false,
            revision_note: String::new(),
            revision_diff: None,
            render: render::RenderState::default(),
            mold: mold::MoldState::default(),
            plugins_open: false,
            plugin_log: String::new(),
            plugin_job: None,
            about_open: false,
            theme: crate::ui::theme::Theme::saved(),
            theme_changed: false,
            settings_open: false,
            ribbon_tab: 0,
            view_turn: None,
            tree_open: true,
            props_open: true,
            panels_fit: None,
            update: None,
            update_rx: None,
            update_note: None,
            crash_notice: None,
            help: help::HelpState::default(),
            gpu_info,
            palette: None,
            explode_open: false,
            explode: 0.0,
            explode_axes: [true; 3],
            split: None,
            ref_dialog: None,
            hole_dialog: None,
            plastic: None,
            feature_pattern: None,
            standard_part: None,
            knit_dialog: None,
            demo_face: None,
            face_hit: None,
            params_open: false,
            params_dirty: false,
            param_values: Default::default(),
            param_error: None,
            analysis: Analysis::Off,
            zebra: false,
            curv: CurvCache::new(),
            axis_anchor: None,
            axis_anchor_radius: None,
            ball_anchor: None,
            group_moved: None,
            sheet_flat: None,
            selected_edge: None,
            edge_set: None,
            edge_hints: None,
            curves: Vec::new(),
            cam: cam::CamState::default(),
            cut2d: cut2d::Cut2dState::default(),
            deviation: Box::default(),
            relief: Box::default(),
            tools: tools::ToolLibrary::default(),
            minkowski_dialog: None,
            gview: gview::GcodeView::default(),
            continuity_dialog: None,
            surface_tool: None,
            face_tool: None,
            fea: fea::FeaState::default(),
            round: None,
            selected_corner: None,
            round_corner: false,
            shell_dialog: None,
            round_end: None,
            round_chain: true,
            round_chain_edges: None,
            path: None,
            dirty: false,
            last_title: String::new(),
            autosave: None,
            edits: 0,
            autosaved: (0, std::time::Instant::now()),
            autosave_job: None,
            recover: Vec::new(),
        };
        let autosave = (screenshot_free && demo.is_none() && crate::autosave::enabled())
            || crate::autosave::forced();
        // NURBIX_POST=grbl|linuxcnc|mach3|fanuc|haas picks the controller G-code is written for
        if let Some(d) = std::env::var("NURBIX_POST")
            .ok()
            .and_then(|k| nurbix_mesh::post::Dialect::from_key(&k))
        {
            app.cam.post.dialect = d;
        }
        match (open, demo.as_deref()) {
            (_, Some("welcome")) => {}
            // a solid and its exact mirror image across YZ
            (_, Some("mirror")) => {
                app.open_sample(1);
                app.selected = app.bodies.first().map(|b| b.id);
                app.mirror_selected([1.0, 0.0, 0.0]);
            }
            // a built-in sample, by its place in the list (for pictures of it)
            (_, Some(d)) if d.starts_with("sample-") => {
                if let Ok(k) = d["sample-".len()..].parse::<usize>() {
                    app.open_sample(k);
                }
            }
            // the Help windows (for the guide's pictures)
            (_, Some("help-guide")) => app.help.guide_open = true,
            (_, Some("help-shortcuts")) => app.help.shortcuts_open = true,
            (_, Some("help-report")) => {
                app.demo_scene();
                app.help.report_open = true;
            }
            (_, Some("boolean")) => app.demo_boolean(),
            (_, Some("revolve")) => app.demo_revolve(),
            (_, Some("loft")) => app.demo_loft(),
            (_, Some("text")) => app.demo_text(),
            (_, Some("surfaces")) => app.demo_surfaces(),
            (_, Some("blend")) => app.demo_blend(),
            (_, Some("fea")) => app.demo_fea(),
            (_, Some("modal")) => app.demo_modal(),
            (_, Some("thermal")) => app.demo_thermal(),
            (_, Some("buckling")) => app.demo_buckling(),
            (_, Some("bonded")) => app.demo_bonded(),
            (_, Some("contact")) => app.demo_contact(),
            (_, Some("weldment")) => app.demo_weldment(),
            (_, Some("mold")) => {
                // a cup open upwards: parted at its rim, the pocket's core goes with the cavity
                let cup = app.add(
                    Geometry::Box {
                        sx: 60.0,
                        sy: 40.0,
                        sz: 30.0,
                    },
                    [0.0; 3],
                );
                let pocket = app.add(
                    Geometry::Box {
                        sx: 44.0,
                        sy: 24.0,
                        sz: 30.0,
                    },
                    [8.0, 8.0, 8.0],
                );
                app.combine(cup, pocket, BoolOp::Subtract);
                app.selected = app.bodies.last().map(|b| b.id);
                app.open_mold();
                app.make_mold();
                // the halves apart, to be seen
                let n = app.bodies.len();
                if n >= 2 {
                    app.bodies[n - 2].pos[2] += 40.0;
                    app.bodies[n - 1].pos[2] -= 40.0;
                }
                app.fit_view();
            }
            (_, Some("motion")) => {
                app.demo_slider();
                let collar = app.selected;
                // a stop over the rail (clear of it) in the collar's way near the end of its
                // travel
                app.add(
                    Geometry::Box {
                        sx: 8.0,
                        sy: 30.0,
                        sz: 15.0,
                    },
                    [45.0, -15.0, 15.0],
                );
                app.selected = collar;
                if let Some(id) = collar {
                    app.run_motion_study(id, 0);
                    if let Some(st) = &mut app.motion {
                        st.shown = st.steps.len() - 1;
                        let value = st.steps[st.shown].value;
                        if let Some(m) = app
                            .bodies
                            .iter_mut()
                            .find(|b| b.id == id)
                            .and_then(|b| b.mates.first_mut())
                        {
                            m.gap = value;
                        }
                    }
                }
            }
            (_, Some("finish")) => {
                app.demo_boolean();
                app.cam.finish_open = true;
                app.cam.finish.tool_diameter = 4.0;
                app.cam.finish.stepover = 1.0;
                app.cam.finish.strategy = nurbix_mesh::finish::Strategy::Waterline;
                app.cam.finish.z_step = 1.5;
                app.finish_generate();
            }
            (_, Some("simulate")) => {
                // roughing, then a ball finish, cut into a block; the stock added as a body
                app.demo_boolean();
                app.cam.params.tool_diameter = 4.0;
                app.cam.params.allowance = 0.3;
                app.cam_generate();
                app.cam.finish.tool_diameter = 3.0;
                app.cam.finish.stepover = 0.5;
                app.finish_generate();
                app.sim_run();
                if let Some(r) = &app.cam.sim {
                    let mesh = r.stock.mesh();
                    let id = app.add(Geometry::Mesh(Arc::new(mesh)), [0.0; 3]);
                    for b in app.bodies.iter_mut() {
                        b.visible = b.id == id;
                    }
                }
                app.fit_view();
            }
            (_, Some("drill")) => app.demo_drill(),
            (_, Some("joints")) => {
                // a plate with two arms hinged on it, the second geared to the first (20 teeth
                // driving 40) and a rack driven by the first (a pinion of radius 10)
                use nurbix_nurbs::Vec3;
                let bar = |sx: f64| Geometry::Box {
                    sx,
                    sy: 6.0,
                    sz: 4.0,
                };
                let plate = app.add(
                    Geometry::Box {
                        sx: 120.0,
                        sy: 70.0,
                        sz: 5.0,
                    },
                    [0.0; 3],
                );
                let a = app.add(bar(40.0), [27.0, 37.0, 5.0]);
                let b = app.add(bar(28.0), [77.0, 37.0, 5.0]);
                let rack = app.add(
                    Geometry::Box {
                        sx: 70.0,
                        sy: 6.0,
                        sz: 6.0,
                    },
                    [20.0, 8.0, 5.0],
                );
                let z = Vec3::new(0.0, 0.0, 1.0);
                let find = |app: &NurbixApp, id: u64| app.bodies.iter().position(|b| b.id == id);
                if let (Some(pi), Some(ai), Some(bi), Some(ri)) = (
                    find(&app, plate),
                    find(&app, a),
                    find(&app, b),
                    find(&app, rack),
                ) {
                    let plate_b = app.bodies[pi].clone();
                    for (i, p) in [
                        (ai, Vec3::new(30.0, 40.0, 5.0)),
                        (bi, Vec3::new(80.0, 40.0, 5.0)),
                    ] {
                        app.bodies[i] = hinge_mated(&app.bodies[i], (p, z), &plate_b, (p, z));
                    }
                    let x = Vec3::new(1.0, 0.0, 0.0);
                    let rp = Vec3::new(20.0, 11.0, 8.0);
                    app.bodies[ri] = slider_mated(&app.bodies[ri], (rp, x), &plate_b, (rp, x));
                    let lead = app.bodies[ai].mates[0].gap;
                    let gb = app.bodies[bi].mates[0].gap;
                    app.bodies[bi].mates[0].follow = Some(Follow {
                        kind: Coupling::Gear,
                        body: a,
                        mate: 0,
                        a: 20.0,
                        b: 40.0,
                        offset: gb + 0.5 * lead,
                    });
                    let slide = app.bodies[ri].mates[0].gap;
                    app.bodies[ri].mates[0].follow = Some(Follow {
                        kind: Coupling::RackPinion,
                        body: a,
                        mate: 0,
                        a: 10.0,
                        b: 0.0,
                        offset: slide - 10.0 * lead.to_radians(),
                    });
                    app.bodies[ai].mates[0].limits = Some([lead, lead + 360.0]);
                    app.bodies[ai].mates[0].gap = lead + 75.0;
                    solve_mates(&mut app.bodies);
                    app.selected = Some(b);
                }
                app.fit_view();
            }
            (_, Some("deviation")) => {
                // a ball and a "scan" of it: noise of ±0.02, a dent and a bump
                let id = app.add(Geometry::Sphere { r: 15.0 }, [0.0, 0.0, 0.0]);
                app.selected = Some(id);
                refresh_cache(&app.bodies, &mut app.cache);
                let wx = app
                    .bodies
                    .iter()
                    .find(|b| b.id == id)
                    .map(|b| b.world_xform());
                let c = match (app.cache.get(id), wx) {
                    (Some(b), Some(wx)) => wx.point((b.bounds.0 + b.bounds.1) * 0.5),
                    _ => nurbix_nurbs::Vec3::ZERO,
                };
                let n = 30_000;
                let mut seed = 11u64;
                let points = (0..n)
                    .map(|k| {
                        // a Fibonacci sphere
                        let z = 1.0 - 2.0 * (k as f64 + 0.5) / n as f64;
                        let a = k as f64 * std::f64::consts::PI * (3.0 - 5f64.sqrt());
                        let d = nurbix_nurbs::Vec3::new(
                            (1.0 - z * z).sqrt() * a.cos(),
                            (1.0 - z * z).sqrt() * a.sin(),
                            z,
                        );
                        seed = seed
                            .wrapping_mul(6364136223846793005)
                            .wrapping_add(1442695040888963407);
                        let noise = ((seed >> 11) as f64 / (1u64 << 53) as f64 - 0.5) * 0.04;
                        let bump = 0.3
                            * (-(d - nurbix_nurbs::Vec3::new(0.0, -1.0, 0.3))
                                .dot(d - nurbix_nurbs::Vec3::new(0.0, -1.0, 0.3))
                                * 12.0)
                                .exp()
                            - 0.2
                                * (-(d - nurbix_nurbs::Vec3::new(0.7, 0.0, 0.7))
                                    .dot(d - nurbix_nurbs::Vec3::new(0.7, 0.0, 0.7))
                                    * 20.0)
                                    .exp();
                        c + d * (15.0 + noise + bump)
                    })
                    .collect();
                app.deviation.name = "demo scan".into();
                app.deviation.points = points;
                app.deviation.open = true;
                app.deviation_compute();
                app.fit_view();
            }
            (_, Some("vcarve")) => {
                // raised letters, V-carved into their top
                let mut data = SketchData::new(SketchPlane::Xy);
                if let Some(font) = crate::text::fonts().first() {
                    let made = crate::text::font_data(font).and_then(|d| {
                        crate::text::outlines(&d, font.index, "NURBIX", 25.0, [0.0, 0.0])
                    });
                    if let Ok(contours) = made {
                        crate::text::add_to_sketch(&mut data.sk, &contours, 0.02);
                    }
                }
                let mut s = SketchSession::new(data, None, SketchOp::Extrude { depth: 4.0 });
                s.set_status();
                app.sketch = Some(s);
                app.finish_sketch();
                app.fit_view();
                app.cut2d.v_params.max_depth = 2.0;
                app.cut2d.v_params.spacing = 0.1;
                app.cut2d.v_open = true;
                app.vcarve_generate();
            }
            (_, Some("gcode")) => {
                // a router program for a plate with a hole, written for a Fanuc with arcs,
                // read back in the G-code window
                use nurbix_mesh::cut2d::{plan, program, Cut2dParams, Machine};
                let plate = vec![
                    vec![[0.0, 0.0], [120.0, 0.0], [120.0, 70.0], [0.0, 70.0]],
                    (0..96)
                        .map(|k| {
                            let t = std::f64::consts::TAU * k as f64 / 96.0;
                            [90.0 + 15.0 * t.cos(), 35.0 + 15.0 * t.sin()]
                        })
                        .collect(),
                ];
                let p = Cut2dParams {
                    top: 6.0,
                    ..Cut2dParams::new(Machine::Router)
                };
                if let Ok(cut) = plan(&plate, &p) {
                    let post = nurbix_mesh::post::Post {
                        dialect: nurbix_mesh::post::Dialect::Fanuc,
                        arc_tolerance: 0.01,
                        ..Default::default()
                    };
                    let text = nurbix_mesh::post::write(&program(&cut, &p, "plate"), &post);
                    app.gcode_load("plate.nc".into(), &text);
                    app.camera.target = Vec3::new(60.0, 35.0, 3.0);
                    app.camera.dist = 220.0;
                }
            }
            (_, Some(d)) if d.starts_with("cut2d") => {
                // a 6 mm plate with a slot, two holes and rounded corners, cut out by the
                // machine named after "cut2d-" (router by default)
                let mut data = SketchData::new(SketchPlane::Xy);
                let sk = &mut data.sk;
                let p = [
                    sk.add_point(0.0, 0.0),
                    sk.add_point(120.0, 0.0),
                    sk.add_point(120.0, 70.0),
                    sk.add_point(0.0, 70.0),
                ];
                for i in 0..4 {
                    sk.add_line(p[i], p[(i + 1) % 4]);
                }
                for (x, y, r) in [(20.0, 20.0, 6.0), (20.0, 50.0, 6.0), (95.0, 35.0, 15.0)] {
                    let c = sk.add_point(x, y);
                    sk.add_circle(c, r);
                }
                let mut s = SketchSession::new(data, None, SketchOp::Extrude { depth: 6.0 });
                s.set_status();
                app.sketch = Some(s);
                app.finish_sketch();
                app.fit_view();
                let machine = match d.strip_prefix("cut2d-") {
                    Some("laser") => nurbix_mesh::cut2d::Machine::Laser,
                    Some("plasma") => nurbix_mesh::cut2d::Machine::Plasma,
                    Some("knife") => nurbix_mesh::cut2d::Machine::DragKnife,
                    _ => nurbix_mesh::cut2d::Machine::Router,
                };
                app.cut2d.params = nurbix_mesh::cut2d::Cut2dParams::new(machine);
                app.cut2d.open = true;
                app.cut2d_generate();
            }
            (_, Some("cam")) | (_, Some("cam-adaptive")) => {
                app.demo_boolean();
                app.cam.open = true;
                app.cam.params.tool_diameter = 4.0;
                app.cam.params.ramp_angle = 3.0;
                app.cam.params.adaptive = demo.as_deref() == Some("cam-adaptive");
                if app.cam.params.adaptive {
                    app.cam.params.stepover = 0.2;
                }
                app.cam_generate();
            }
            (_, Some("minkowski")) => {
                // a plate rounded all over by a ball
                let plate = app.add(
                    Geometry::Box {
                        sx: 40.0,
                        sy: 25.0,
                        sz: 6.0,
                    },
                    [0.0; 3],
                );
                let ball = app.add(Geometry::Sphere { r: 3.0 }, [0.0; 3]);
                app.minkowski_apply(plate, ball);
                app.fit_view();
            }
            (_, Some("tools")) => {
                // the tool library, its 6 mm end mill put into the 2.5D window
                app.demo_boolean();
                app.tools.open = true;
                app.tools.tools = Some(tools::default_library());
            }
            (_, Some("chain")) => app.demo_chain(),
            (_, Some("keyway")) => app.demo_keyway(),
            (_, Some("slider")) => app.demo_slider(),
            (_, Some("corner")) => {
                let id = app.add(
                    Geometry::Box {
                        sx: 40.0,
                        sy: 30.0,
                        sz: 20.0,
                    },
                    [0.0; 3],
                );
                if let Some(b) = app.bodies.iter_mut().find(|b| b.id == id) {
                    b.geom = Geometry::FilletCorner {
                        base: Arc::new(Operand {
                            geom: b.geom.clone(),
                            xf: nurbix_brep::Xform::IDENTITY,
                        }),
                        vertex: [40.0, 30.0, 20.0],
                        size: 6.0,
                    };
                }
                app.fit_view();
            }
            (_, Some("mates")) => app.demo_mates(),
            (_, Some("curvature")) => {
                app.add(
                    Geometry::Torus {
                        major: 30.0,
                        minor: 10.0,
                    },
                    [0.0; 3],
                );
                app.analysis = Analysis::Gaussian;
                app.fit_view();
            }
            (_, Some("relief")) => {
                // a lithophane of a made-up picture: rings round a dark middle
                let (w, h) = (160usize, 120usize);
                let gray: Vec<u8> = (0..h)
                    .flat_map(|r| {
                        (0..w).map(move |i| {
                            let (x, y) = (i as f64 - 80.0, r as f64 - 60.0);
                            let d = (x * x + y * y).sqrt();
                            (127.5 + 127.5 * (d / 6.0).cos() * (-d / 70.0).exp().min(1.0)) as u8
                        })
                    })
                    .collect();
                app.relief.map = nurbix_mesh::relief::HeightMap::from_gray(w, h, &gray);
                app.relief.name = "rings".into();
                app.relief.params = nurbix_mesh::relief::ReliefParams {
                    width: 100.0,
                    base: 0.8,
                    height: 2.4,
                    invert: true,
                };
                app.relief.open = true;
                app.relief_create();
                app.camera.set_view(-70.0, 40.0);
                app.fit_view();
            }
            (_, Some("roof")) => {
                // an L-shaped house with a courtyard, roofed at 35°
                let mut data = SketchData::new(SketchPlane::Xy);
                let ring = |sk: &mut nurbix_solver::Sketch, pts: &[[f64; 2]]| {
                    let ids: Vec<_> = pts.iter().map(|p| sk.add_point(p[0], p[1])).collect();
                    for k in 0..ids.len() {
                        sk.add_line(ids[k], ids[(k + 1) % ids.len()]);
                    }
                };
                ring(
                    &mut data.sk,
                    &[
                        [0.0, 0.0],
                        [60.0, 0.0],
                        [60.0, 24.0],
                        [24.0, 24.0],
                        [24.0, 50.0],
                        [0.0, 50.0],
                    ],
                );
                ring(
                    &mut data.sk,
                    &[[6.0, 6.0], [16.0, 6.0], [16.0, 16.0], [6.0, 16.0]],
                );
                let mut s = SketchSession::new(data, None, SketchOp::Roof { angle: 35.0 });
                s.set_status();
                app.sketch = Some(s);
                app.finish_sketch();
                app.camera.set_view(-60.0, 35.0);
                app.fit_view();
            }
            (_, Some("draft")) => {
                // walls with and without draft against +Z: a block, a cone, a ball
                app.add(
                    Geometry::Box {
                        sx: 30.0,
                        sy: 30.0,
                        sz: 20.0,
                    },
                    [-50.0, -15.0, 0.0],
                );
                app.add(Geometry::Cone { r: 15.0, h: 25.0 }, [0.0, 0.0, 0.0]);
                app.add(Geometry::Sphere { r: 15.0 }, [40.0, 0.0, 15.0]);
                app.selected = None;
                app.analysis = Analysis::Draft;
                app.fit_view();
            }
            (_, Some("interference")) => {
                // a pin 1 mm too thick for its hole, and a block sunk into the plate's edge
                let plate = app.add(
                    Geometry::Box {
                        sx: 60.0,
                        sy: 40.0,
                        sz: 10.0,
                    },
                    [0.0; 3],
                );
                let hole = app.add(Geometry::Cylinder { r: 5.0, h: 30.0 }, [30.0, 20.0, -10.0]);
                app.apply_boolean(plate, hole, BoolOp::Subtract);
                app.add(Geometry::Cylinder { r: 6.0, h: 30.0 }, [30.0, 20.0, -10.0]);
                app.add(
                    Geometry::Box {
                        sx: 15.0,
                        sy: 15.0,
                        sz: 15.0,
                    },
                    [50.0, -5.0, 5.0],
                );
                app.selected = None;
                app.interference_open = true;
                refresh_cache(&app.bodies, &mut app.cache);
                let report = interferences(&app.bodies, &app.cache);
                app.clash = Some((app.bodies_fingerprint(), report));
                app.camera.target = nurbix_nurbs::Vec3::new(35.0, 15.0, 5.0);
                app.camera.dist = 150.0;
                app.camera.set_view(-50.0, 30.0);
            }
            (_, Some("split")) => {
                // a plate with a hole split across X through the hole, shown pulled apart
                let plate = app.add(
                    Geometry::Box {
                        sx: 60.0,
                        sy: 40.0,
                        sz: 10.0,
                    },
                    [0.0; 3],
                );
                let hole = app.add(Geometry::Cylinder { r: 6.0, h: 30.0 }, [30.0, 20.0, -10.0]);
                app.apply_boolean(plate, hole, BoolOp::Subtract);
                if let Some(id) = app.selected {
                    let d = SplitDialog {
                        plane: 0,
                        at: 30.0,
                        keep: 0,
                    };
                    app.apply_split(id, d, None);
                }
                app.selected = None;
                app.explode_open = true;
                app.explode = 0.4;
                app.fit_view();
            }
            (_, Some("rib")) => {
                // an L bracket 20 wide about the XZ plane, a rib across its inside corner
                let base = app.add(
                    Geometry::Box {
                        sx: 40.0,
                        sy: 20.0,
                        sz: 5.0,
                    },
                    [0.0, -10.0, 0.0],
                );
                let wall = app.add(
                    Geometry::Box {
                        sx: 5.0,
                        sy: 20.0,
                        sz: 30.0,
                    },
                    [0.0, -10.0, 0.0],
                );
                app.apply_boolean(base, wall, BoolOp::Union);
                let mut d = SketchData::new(SketchPlane::Xz);
                let (p, q) = (d.sk.add_point(5.0, 25.0), d.sk.add_point(30.0, 5.0));
                d.sk.add_line(p, q);
                app.sketch = Some(SketchSession::new(
                    d,
                    None,
                    SketchOp::Rib { thickness: 3.0 },
                ));
                app.finish_sketch();
                app.selected = None;
                app.camera.target = nurbix_nurbs::Vec3::new(18.0, 0.0, 12.0);
                app.camera.dist = 110.0;
                app.camera.set_view(-60.0, 25.0);
            }
            (_, Some("offset")) => {
                // a plate with a hole: a sketch on its top face takes in the face's outline
                // and offsets it 4 inwards
                let plate = app.add(
                    Geometry::Box {
                        sx: 60.0,
                        sy: 40.0,
                        sz: 10.0,
                    },
                    [0.0; 3],
                );
                let hole = app.add(Geometry::Cylinder { r: 6.0, h: 30.0 }, [30.0, 20.0, -10.0]);
                app.apply_boolean(plate, hole, BoolOp::Subtract);
                refresh_cache(&app.bodies, &mut app.cache);
                let id = app.selected.unwrap_or(plate);
                let top = app
                    .cache
                    .get(id)
                    .and_then(|c| c.part.clone())
                    .and_then(|p| {
                        p.faces.iter().position(|f| match &f.surface {
                            nurbix_brep::Surface::Plane(fr) => {
                                (fr.o.z - 10.0).abs() < 1e-9 && fr.z.z.abs() > 0.99
                            }
                            _ => false,
                        })
                    });
                if let Some(f) = top {
                    app.selected_face = Some((id, f));
                    let plane = app.picked_face_plane();
                    if let Some(plane) = plane {
                        let mut s = SketchSession::new(
                            SketchData::new(plane),
                            None,
                            SketchOp::Extrude { depth: -3.0 },
                        )
                        .on_target(id, Join::Cut);
                        s.reference = app.sketch_reference(plane);
                        s.reference_asked = true;
                        s.use_reference();
                        s.select_curves(-4.0);
                        s.offset_selection();
                        app.sketch = Some(s);
                    }
                }
            }
            (_, Some(d)) if d.starts_with("sketch-diagnose") => {
                // a rectangle held twice over (a parallel the horizontals already give) and,
                // with "-conflict", given a second width that cannot hold; a hole whose height
                // is not given stays free
                use nurbix_solver::Constraint as K;
                let mut data = SketchData::new(SketchPlane::Xy);
                let sk = &mut data.sk;
                let p = [
                    sk.add_point(0.2, -0.1),
                    sk.add_point(7.0, 0.3),
                    sk.add_point(7.3, 4.0),
                    sk.add_point(-0.2, 4.4),
                ];
                let l: Vec<nurbix_solver::Line> =
                    (0..4).map(|i| sk.add_line(p[i], p[(i + 1) % 4])).collect();
                sk.add_constraint(K::Fixed(p[0], [0.0, 0.0]));
                sk.add_constraint(K::Horizontal(p[0], p[1]));
                sk.add_constraint(K::Vertical(p[1], p[2]));
                sk.add_constraint(K::Horizontal(p[2], p[3]));
                sk.add_constraint(K::Vertical(p[3], p[0]));
                sk.add_constraint(K::HorizontalDistance(p[0], p[1], 80.0));
                sk.add_constraint(K::VerticalDistance(p[1], p[2], 50.0));
                sk.add_constraint(K::Parallel(l[0], l[2]));
                if d.ends_with("-conflict") {
                    sk.add_constraint(K::Distance(p[2], p[3], 70.0));
                }
                if d.ends_with("-reference") {
                    let r = sk.add_constraint(K::Distance(p[0], p[2], 0.0));
                    sk.set_reference(r, true);
                }
                let c = sk.add_point(30.0, 25.0);
                let hole = sk.add_circle(c, 8.0);
                sk.add_constraint(K::Radius(hole, 8.0));
                sk.add_constraint(K::HorizontalDistance(p[0], c, 30.0));
                let _ = sk.solve();
                let mut s = SketchSession::new(data, None, SketchOp::Extrude { depth: 12.0 });
                s.set_status();
                app.sketch = Some(s);
            }
            (_, Some("sketch-g2")) => {
                // a line, a spline and an arc: the spline meeting both with the same tangent
                // and curvature, its comb shown
                use nurbix_solver::{Geo, SplineEnd};
                let mut data = SketchData::new(SketchPlane::Xy);
                let sk = &mut data.sk;
                let (a, b) = (sk.add_point(0.0, 0.0), sk.add_point(30.0, 0.0));
                let l = sk.add_line(a, b);
                let (c0, s0, e0) = (
                    sk.add_point(70.0, 30.0),
                    sk.add_point(70.0, 15.0),
                    sk.add_point(85.0, 30.0),
                );
                let arc = sk.add_arc(c0, s0, e0);
                let (q1, q2) = (sk.add_point(45.0, 4.0), sk.add_point(58.0, 13.0));
                let s = sk.add_spline(vec![b, q1, q2, s0]);
                sk.set_spline_end(s, 0, SplineEnd::Curvature(Geo::Line(l)));
                sk.set_spline_end(s, 1, SplineEnd::Curvature(Geo::Arc(arc)));
                let mut s = SketchSession::new(data, None, SketchOp::Extrude { depth: 5.0 });
                s.combs = true;
                s.set_status();
                app.sketch = Some(s);
            }
            (_, Some("sketch-pattern")) => {
                // a flange sketch: six holes repeated round the centre, and a notch mirrored
                // across a construction line
                use crate::sketch::{mirror_entities, pattern_entities};
                let mut d = SketchData::new(SketchPlane::Xy);
                let sk = &mut d.sk;
                let o = sk.add_point(0.0, 0.0);
                sk.add_circle(o, 30.0);
                let h = sk.add_point(22.0, 0.0);
                let hole = sk.add_circle(h, 3.0);
                let turn = |q: [f64; 2], k: usize| {
                    let t = std::f64::consts::TAU * k as f64 / 6.0;
                    [
                        q[0] * t.cos() - q[1] * t.sin(),
                        q[0] * t.sin() + q[1] * t.cos(),
                    ]
                };
                let holes = crate::sketch::Curves {
                    circles: vec![hole],
                    ..Default::default()
                };
                let _ = pattern_entities(sk, &holes, 6, &turn);
                let (a, b) = (sk.add_point(0.0, -36.0), sk.add_point(0.0, 36.0));
                let axis = sk.add_line(a, b);
                sk.set_construction(nurbix_solver::Geo::Line(axis), true);
                let p: Vec<_> = [[4.0, 8.0], [12.0, 8.0], [8.0, 14.0]]
                    .iter()
                    .map(|q| sk.add_point(q[0], q[1]))
                    .collect();
                let notch: Vec<_> = (0..3).map(|i| sk.add_line(p[i], p[(i + 1) % 3])).collect();
                let notch = crate::sketch::Curves {
                    lines: notch,
                    ..Default::default()
                };
                let _ = mirror_entities(sk, &notch, axis);
                let _ = sk.solve();
                app.sketch = Some(SketchSession::new(
                    d,
                    None,
                    SketchOp::Extrude { depth: 6.0 },
                ));
            }
            (_, Some(d)) if d == "spline" || d == "spline-ui" => {
                // a cam: a closed spline through six points with an elliptic hole, extruded
                let mut data = SketchData::new(SketchPlane::Xy);
                let sk = &mut data.sk;
                let p: Vec<_> = [
                    [30.0, 0.0],
                    [18.0, 16.0],
                    [-4.0, 18.0],
                    [-16.0, 6.0],
                    [-14.0, -10.0],
                    [10.0, -16.0],
                ]
                .iter()
                .map(|q| sk.add_point(q[0], q[1]))
                .collect();
                let mut ring = p.clone();
                ring.push(p[0]);
                sk.add_spline(ring);
                let (c, m) = (sk.add_point(2.0, 0.0), sk.add_point(10.0, 3.0));
                sk.add_ellipse(c, m, 4.0);
                let session = SketchSession::new(data, None, SketchOp::Extrude { depth: 8.0 });
                app.sketch = Some(session);
                if d == "spline" {
                    app.finish_sketch();
                    app.camera.dist = 110.0;
                    app.camera.set_view(-60.0, 35.0);
                }
            }
            (_, Some(d)) if d == "holes" || d == "holes-ui" => {
                // a block with a hole of each kind: M6 clearance, M8 counterbored, M8
                // countersunk (through), M8 tapped 10 deep; holes-ui opens the Hole window on
                // the top face
                use crate::hole::{Fit, HoleKind, HoleSpec, SIZES};
                use nurbix_nurbs::Vec3;
                let mut body = app.add(
                    Geometry::Box {
                        sx: 80.0,
                        sy: 50.0,
                        sz: 20.0,
                    },
                    [0.0; 3],
                );
                let k = |n: &str| SIZES.iter().position(|s| s.name == n).unwrap_or(0);
                let holes = [
                    (HoleKind::Simple, "M6", None, 12.0),
                    (HoleKind::Counterbore, "M8", None, 30.0),
                    (HoleKind::Countersink, "M8", None, 50.0),
                    (HoleKind::Tapped, "M8", Some(10.0), 68.0),
                ];
                for (kind, size, depth, x) in holes {
                    let h = HoleSpec::standard(kind, k(size), Fit::Normal, depth, 400.0);
                    let data = h.sketch(
                        Vec3::new(x, 25.0, 20.0),
                        Vec3::new(0.0, 0.0, 1.0),
                        Vec3::new(1.0, 0.0, 0.0),
                    );
                    let tool = app.add(
                        Geometry::Sketch {
                            data: Arc::new(data),
                            op: crate::hole::OP,
                        },
                        [0.0; 3],
                    );
                    app.combine(body, tool, BoolOp::Subtract);
                    body = app.bodies.last().map_or(body, |b| b.id);
                }
                app.selected = Some(body);
                app.camera.set_view(-50.0, 35.0);
                app.fit_view();
                if d == "holes-ui" {
                    refresh_cache(&app.bodies, &mut app.cache);
                    let top = app.bodies.iter().find(|b| b.id == body).and_then(|b| {
                        let built = app.cache.get(body)?;
                        let n = built.part.as_ref()?.faces.len();
                        (0..n).find(|&f| {
                            matches!(face_plane(b, built, f),
                                Some(SketchPlane::Custom { origin, normal, .. })
                                    if normal[2] > 0.99 && (origin[2] - 20.0).abs() < 1e-6)
                        })
                    });
                    app.selected_face = top.map(|f| (body, f));
                    app.face_hit = Some(Vec3::new(40.0, 10.0, 20.0));
                    app.open_hole();
                }
            }
            (_, Some(d))
                if d == "feature-pattern"
                    || d == "feature-pattern-ui"
                    || d == "standard-parts"
                    || d == "standard-parts-ui" =>
            {
                // a plate with an M6 hole repeated six times about its middle and a pocket
                // mirrored across it; feature-pattern-ui opens the window
                use crate::hole::{Fit, HoleKind, HoleSpec, SIZES};
                use crate::pattern::PatternKind;
                use nurbix_nurbs::Vec3;
                let mut body = app.add(
                    Geometry::Box {
                        sx: 120.0,
                        sy: 80.0,
                        sz: 10.0,
                    },
                    [0.0; 3],
                );
                let m6 = SIZES.iter().position(|s| s.name == "M6").unwrap_or(0);
                let hole = HoleSpec::standard(HoleKind::Simple, m6, Fit::Normal, None, 200.0);
                let up = Vec3::new(0.0, 0.0, 1.0);
                let x = Vec3::new(1.0, 0.0, 0.0);
                let mut pocket = SketchData::new(SketchPlane::Custom {
                    origin: [0.0, 0.0, 10.0],
                    normal: [0.0, 0.0, 1.0],
                    x: [1.0, 0.0, 0.0],
                });
                let p: Vec<_> = [[10.0, 30.0], [30.0, 30.0], [30.0, 50.0], [10.0, 50.0]]
                    .iter()
                    .map(|q| pocket.sk.add_point(q[0], q[1]))
                    .collect();
                for i in 0..4 {
                    pocket.sk.add_line(p[i], p[(i + 1) % 4]);
                }
                let tools = [
                    (
                        hole.sketch(Vec3::new(85.0, 40.0, 10.0), up, x),
                        crate::hole::OP,
                    ),
                    (pocket, SketchOp::Extrude { depth: -5.0 }),
                ];
                for (data, op) in tools {
                    let tool = app.add(
                        Geometry::Sketch {
                            data: Arc::new(data),
                            op,
                        },
                        [0.0; 3],
                    );
                    app.combine(body, tool, BoolOp::Subtract);
                    body = app.bodies.last().map_or(body, |b| b.id);
                }
                let kinds = [
                    (
                        1,
                        PatternKind::Circular {
                            point: [60.0, 40.0, 0.0],
                            dir: [0.0, 0.0, 1.0],
                            angle: 360.0,
                            count: 6.0,
                        },
                    ),
                    (
                        2,
                        PatternKind::Mirror {
                            point: [60.0, 0.0, 0.0],
                            normal: [1.0, 0.0, 0.0],
                        },
                    ),
                ];
                for (seed, kind) in kinds {
                    app.apply_feature_pattern(body, seed, kind);
                }
                app.selected = Some(body);
                app.camera.set_view(-50.0, 40.0);
                app.fit_view();
                if d == "feature-pattern-ui" {
                    app.open_feature_pattern();
                }
                if d == "standard-parts" || d == "standard-parts-ui" {
                    // pick the wall of the first hole: an M6 bolt, washer and nut in all six
                    refresh_cache(&app.bodies, &mut app.cache);
                    let wall = app.cache.get(body).and_then(|c| {
                        c.part.as_ref()?.faces.iter().position(|f| {
                            matches!(f.surface, nurbix_brep::Surface::Cylinder { radius, .. }
                                if (radius - 3.3).abs() < 1e-9)
                        })
                    });
                    app.selected_face = wall.map(|f| (body, f));
                    app.demo_face = app.selected_face;
                    if d == "standard-parts" {
                        use crate::fastener::FastenerKind as K;
                        app.demo_fill_holes(&[K::Washer, K::HexBolt, K::HexNut]);
                        app.camera.set_view(-35.0, -25.0);
                        app.fit_view();
                    } else {
                        app.open_standard_part();
                    }
                }
            }
            (_, Some(d)) if d == "knit" || d == "knit-done" => {
                // a box's six faces as surface bodies of their own: the Knit window, or knit
                let cube = nurbix_brep::primitives::box_part(40.0, 30.0, 20.0);
                for (i, f) in cube.faces.iter().enumerate() {
                    let sheet = nurbix_brep::Part {
                        name: tf!("Sheet {}", i + 1),
                        faces: vec![f.clone()],
                        ..Default::default()
                    }
                    .transformed(&nurbix_brep::Xform::IDENTITY);
                    let id = app.add(Geometry::Brep(Arc::new(sheet)), [0.0; 3]);
                    if let Some(b) = app.bodies.iter_mut().find(|b| b.id == id) {
                        b.name = tf!("Sheet {}", i + 1);
                    }
                }
                app.camera.set_view(-50.0, 30.0);
                app.fit_view();
                app.open_knit();
                if d == "knit-done" {
                    if let Some(k) = app.knit_dialog.take() {
                        app.apply_knit(&k);
                    }
                }
            }
            (_, Some("parameters")) => {
                // a plate w × d × t with a hole through its middle, all from Edit ▸ Parameters;
                // NURBIX_W sets w
                let w = std::env::var("NURBIX_W").unwrap_or_else(|_| "60".into());
                app.settings.parameters = [
                    ("w", w.as_str()),
                    ("d", "w * 2 / 3"),
                    ("t", "8"),
                    ("hole", "w / 8"),
                ]
                .iter()
                .map(|(n, e)| (n.to_string(), e.to_string()))
                .collect();
                let bind = |body: u64, field: &str, expr: &str| crate::doc::Binding {
                    body,
                    at: vec![0],
                    field: field.into(),
                    expr: expr.into(),
                };
                let plate = app.add(
                    Geometry::Box {
                        sx: 1.0,
                        sy: 1.0,
                        sz: 1.0,
                    },
                    [0.0; 3],
                );
                app.settings.bindings.extend([
                    bind(plate, "Length X", "w"),
                    bind(plate, "Length Y", "d"),
                    bind(plate, "Length Z", "t"),
                ]);
                let mut d = SketchData::new(SketchPlane::Xy);
                let o = d.sk.add_point(0.0, 0.0);
                let c = d.sk.add_point(30.0, 20.0);
                let circle = d.sk.add_circle(c, 5.0);
                d.sk.add_constraint(nurbix_solver::Constraint::Fixed(o, [0.0, 0.0]));
                for (k, e) in [
                    (
                        nurbix_solver::Constraint::HorizontalDistance(o, c, 30.0),
                        "w / 2",
                    ),
                    (
                        nurbix_solver::Constraint::VerticalDistance(o, c, 20.0),
                        "d / 2",
                    ),
                    (nurbix_solver::Constraint::Radius(circle, 5.0), "hole"),
                ] {
                    let i = d.sk.add_constraint(k);
                    d.sk.set_expr(i, Some(e.into()));
                }
                let tool = app.add(
                    Geometry::Sketch {
                        data: Arc::new(d),
                        op: SketchOp::Extrude { depth: 10.0 },
                    },
                    [0.0, 0.0, -1.0],
                );
                app.settings.bindings.push(bind(tool, "Depth", "t + 2"));
                app.combine(plate, tool, BoolOp::Subtract);
                app.apply_parameters();
                app.selected = app.bodies.last().map(|b| b.id);
                app.params_open = true;
                app.camera.set_view(-60.0, 30.0);
                app.fit_view();
            }
            (_, Some("references")) => {
                // a block, a plane 30 above XY with a disc sketched on it, a plane turned 45°
                // about X and an axis
                use nurbix_nurbs::Vec3;
                app.add(
                    Geometry::Box {
                        sx: 40.0,
                        sy: 30.0,
                        sz: 10.0,
                    },
                    [0.0; 3],
                );
                let (z, x) = (Vec3::new(0.0, 0.0, 1.0), Vec3::new(1.0, 0.0, 0.0));
                let made = [
                    ("Plane 1", RefKind::offset_plane(Vec3::ZERO, z, x, 30.0)),
                    ("Plane 2", RefKind::turned_plane(z, x, Vec3::ZERO, x, 45.0)),
                    (
                        "Axis 1",
                        RefKind::axis_through(
                            Vec3::new(40.0, 0.0, 0.0),
                            Vec3::new(40.0, 30.0, 0.0),
                        ),
                    ),
                ];
                for (name, kind) in made {
                    if let Some(kind) = kind {
                        app.settings.references.push(RefGeom {
                            name: name.into(),
                            kind,
                            visible: true,
                        });
                    }
                }
                if let Some(plane) = app.settings.references[0].kind.sketch_plane() {
                    let mut d = SketchData::new(plane);
                    let c = d.sk.add_point(20.0, 15.0);
                    d.sk.add_circle(c, 8.0);
                    app.sketch = Some(SketchSession::new(
                        d,
                        None,
                        SketchOp::Extrude { depth: 5.0 },
                    ));
                    app.finish_sketch();
                }
                app.selected = None;
                app.camera.target = Vec3::new(20.0, 15.0, 15.0);
                app.camera.dist = 160.0;
                app.camera.set_view(-55.0, 25.0);
            }
            (_, Some("zebra")) => {
                app.add(Geometry::Sphere { r: 20.0 }, [0.0; 3]);
                app.add(
                    Geometry::Torus {
                        major: 30.0,
                        minor: 8.0,
                    },
                    [70.0, 0.0, 0.0],
                );
                app.zebra = true;
                app.fit_view();
            }
            (_, Some("mixedcorner")) => {
                let base = app.add(
                    Geometry::Box {
                        sx: 20.0,
                        sy: 20.0,
                        sz: 8.0,
                    },
                    [0.0; 3],
                );
                let tower = app.add(
                    Geometry::Box {
                        sx: 8.0,
                        sy: 8.0,
                        sz: 8.0,
                    },
                    [4.0, 4.0, 8.0],
                );
                app.apply_boolean(base, tower, BoolOp::Union);
                let id = app.selected.unwrap_or(base);
                app.selected_corner = Some((id, [12.0, 4.0, 8.0]));
                app.apply_corner(1.5);
                app.selected = None;
                app.selected_corner = None;
                app.camera.target = nurbix_nurbs::Vec3::new(12.0, 4.0, 8.0);
                app.camera.dist = 14.0;
                app.camera.set_view(-60.0, 35.0);
            }
            (_, Some("drawing")) => {
                // a plate with a hole and the Drawing window of its tolerance values
                let plate = app.add(
                    Geometry::Box {
                        sx: 60.0,
                        sy: 40.0,
                        sz: 10.0,
                    },
                    [0.0; 3],
                );
                let hole = app.add(Geometry::Cylinder { r: 6.0, h: 30.0 }, [30.0, 20.0, -10.0]);
                app.apply_boolean(plate, hole, BoolOp::Subtract);
                app.selected = None;
                app.drawing_open = true;
                // a section through the hole, a filled title block, one dimension moved
                let d = &mut app.settings.drawing;
                d.section = Some(nurbix_mesh::drawing::Section {
                    horizontal: false,
                    at: None,
                    flip: false,
                    step: None,
                    bend: None,
                });
                d.title.title = "Plate".into();
                d.title.drawn_by = "Nurbix".into();
                d.title.number = "NX-001".into();
                d.edits.push(nurbix_mesh::drawing::Edit {
                    view: "Front".into(),
                    key: "H60#0".into(),
                    hidden: false,
                    shift: -8.0,
                });
                app.camera.target = nurbix_nurbs::Vec3::new(30.0, 20.0, 5.0);
                app.camera.dist = 140.0;
                app.camera.set_view(-50.0, 30.0);
            }
            (_, Some("drawing-aligned")) => {
                // a block with two cross holes, one on an arm 30° off: an aligned section
                let mut block = app.add(
                    Geometry::Box {
                        sx: 40.0,
                        sy: 30.0,
                        sz: 40.0,
                    },
                    [0.0; 3],
                );
                let th = 30f64.to_radians();
                for (x, z) in [
                    (20.0, 8.0),
                    (20.0 + 12.0 * th.sin(), 20.0 + 12.0 * th.cos()),
                ] {
                    let hole = app.add(Geometry::Cylinder { r: 3.0, h: 40.0 }, [x, 35.0, z]);
                    if let Some(b) = app.bodies.iter_mut().find(|b| b.id == hole) {
                        b.rot = [90.0, 0.0, 0.0];
                    }
                    app.apply_boolean(block, hole, BoolOp::Subtract);
                    block = app.bodies.last().map_or(block, |b| b.id);
                }
                app.selected = None;
                app.drawing_open = true;
                app.settings.drawing.section = Some(nurbix_mesh::drawing::Section {
                    horizontal: false,
                    at: Some(20.0),
                    flip: false,
                    step: None,
                    bend: Some([20.0, 30.0]),
                });
            }
            (_, Some("drawing-more")) => {
                // a long bar with two holes: a stepped section through both, a broken view,
                // an auxiliary view, ordinate dimensions, a roughness and a weld symbol
                use nurbix_mesh::drawing::{
                    Broken, DimStyle, Removal, Symbol, SymbolKind, WeldKind,
                };
                let mut bar = app.add(
                    Geometry::Box {
                        sx: 160.0,
                        sy: 30.0,
                        sz: 12.0,
                    },
                    [0.0; 3],
                );
                for x in [30.0, 120.0] {
                    let hole = app.add(Geometry::Cylinder { r: 5.0, h: 30.0 }, [x, 15.0, -10.0]);
                    app.apply_boolean(bar, hole, BoolOp::Subtract);
                    // (the result is a new body, the last)
                    bar = app.bodies.last().map_or(bar, |b| b.id);
                }
                app.selected = None;
                app.drawing_open = true;
                let d = &mut app.settings.drawing;
                d.section = Some(nurbix_mesh::drawing::Section {
                    horizontal: true,
                    at: Some(4.0),
                    flip: false,
                    step: Some([80.0, 8.0]),
                    bend: None,
                });
                d.broken = Some(Broken {
                    from: 0.35,
                    to: 0.6,
                });
                d.auxiliary = Some([
                    0.0,
                    std::f64::consts::FRAC_1_SQRT_2,
                    -std::f64::consts::FRAC_1_SQRT_2,
                ]);
                d.dim_style = DimStyle::Ordinate;
                d.symbols = vec![
                    Symbol {
                        view: "Front".into(),
                        at: [0.3, 1.0],
                        kind: SymbolKind::Roughness {
                            ra: 1.6,
                            removal: Removal::Required,
                        },
                    },
                    Symbol {
                        view: "Top".into(),
                        at: [0.9, 1.0],
                        kind: SymbolKind::Weld {
                            kind: WeldKind::Fillet,
                            size: 4.0,
                            other_side: false,
                            all_around: true,
                        },
                    },
                ];
                d.title.title = "Bar".into();
            }
            (_, Some("sheet-metal")) => {
                // a channel with a stepped flange on a third edge, and its flat pattern
                use nurbix_brep::sheet::{Bend, Flange, SheetMetal};
                let mut s = SheetMetal::default();
                s.flanges.push(Flange {
                    edge: 1,
                    bends: vec![
                        Bend {
                            angle: 90.0,
                            length: 12.0,
                        },
                        Bend {
                            angle: -90.0,
                            length: 8.0,
                        },
                    ],
                    inset: [8.0, 8.0],
                });
                let id = app.add(Geometry::SheetMetal(s), [0.0; 3]);
                app.flat_pattern(id, true);
                app.selected = Some(id);
                app.camera.target = nurbix_nurbs::Vec3::new(50.0, -20.0, 5.0);
                app.camera.dist = 300.0;
                app.camera.set_view(-55.0, 35.0);
            }
            (_, Some("sheet-sketch")) => app.demo_sheet_sketch(),
            (_, Some("plastic")) => {
                // an open box with walls of 2, a lip round its rim and two ribbed bosses inside
                use nurbix_brep::plastic::{boss, lip, Boss, Lip};
                use nurbix_brep::primitives::box_part;
                let outer = box_part(60.0, 40.0, 20.0);
                let cavity = box_part(56.0, 36.0, 20.0).transformed(
                    &nurbix_brep::Xform::translation(nurbix_nurbs::Vec3::new(2.0, 2.0, 2.0)),
                );
                let mut part =
                    nurbix_brep::boolean(&outer, &cavity, nurbix_mesh::csg::BoolOp::Subtract)
                        .expect("shelled");
                let rim = part
                    .faces
                    .iter()
                    .position(|f| f.loops.len() == 2 && f.loops[0].coedges[0].edge.start.z > 19.9);
                if let Some(rim) = rim {
                    let spec = Lip {
                        width: 1.0,
                        height: 1.5,
                        groove: false,
                        gap: 0.0,
                        outside: false,
                    };
                    if let Ok(p) = lip(&part, rim, &spec) {
                        part = p;
                    }
                }
                for x in [12.0, 48.0] {
                    let b = Boss {
                        at: nurbix_nurbs::Vec3::new(x, 20.0, 2.0),
                        dir: nurbix_nurbs::Vec3::new(0.0, 0.0, 1.0),
                        diameter: 6.0,
                        height: 12.0,
                        draft: 1.0,
                        hole_diameter: 2.5,
                        hole_depth: 0.0,
                        ribs: 4,
                        rib_thickness: 1.0,
                        rib_length: 3.0,
                        rib_offset: 3.0,
                    };
                    if let Ok(p) = boss(&part, &b) {
                        part = p;
                    }
                }
                let id = app.add(Geometry::Brep(Arc::new(part)), [0.0; 3]);
                app.selected = Some(id);
                app.camera.target = nurbix_nurbs::Vec3::new(30.0, 20.0, 8.0);
                app.camera.dist = 120.0;
                app.camera.set_view(-35.0, 40.0);
            }
            (_, Some("thread")) => {
                // an M10 shaft threaded 15 from its top end
                let id = app.add(Geometry::Cylinder { r: 5.0, h: 30.0 }, [0.0; 3]);
                let top = app
                    .bodies
                    .iter()
                    .find(|b| b.id == id)
                    .and_then(|b| b.geom.part())
                    .and_then(|p| {
                        p.edges().iter().position(|e| {
                            matches!(e.curve, nurbix_brep::Curve::Circle { .. }) && e.start.z > 29.0
                        })
                    });
                if let Some(ei) = top {
                    app.selected_edge = Some((id, ei));
                    app.apply_thread();
                }
                if let Some(b) = app.bodies.iter_mut().find(|b| b.visible) {
                    for t in crate::thread::threads_mut(&mut b.geom) {
                        t.length = 15.0;
                    }
                    b.rev = b.rev.wrapping_add(1);
                    app.selected = Some(b.id);
                }
                app.camera.target = nurbix_nurbs::Vec3::new(0.0, 0.0, 18.0);
                app.camera.dist = 60.0;
                app.camera.set_view(-50.0, 15.0);
            }
            (_, Some("surface-tools")) => app.demo_surface_tools(),
            (_, Some("fill")) => app.demo_fill(),
            (_, Some("intersect")) => app.demo_intersect(),
            (_, Some("face-edits")) => app.demo_face_edits(),
            (_, Some("bom")) => {
                app.demo_mates();
                app.bom_open = true;
            }
            (_, Some("pipe")) => app.demo_pipe(),
            (_, Some("sweep")) => app.demo_sweep(),
            (_, Some("sweep_edges")) => app.demo_sweep_edges(),
            (_, Some("helix")) => app.demo_helix(),
            (_, Some("qa")) => app.demo_qa(),
            (_, Some("fillet")) => {
                let id = app.add(
                    Geometry::Box {
                        sx: 40.0,
                        sy: 30.0,
                        sz: 20.0,
                    },
                    [0.0; 3],
                );
                // (axis of the edge, fixed coordinates it must have, chamfer?, size)
                type Pred<'a> = &'a dyn Fn(nurbix_nurbs::Vec3) -> bool;
                let on =
                    |p: nurbix_nurbs::Vec3,
                     q: nurbix_nurbs::Vec3,
                     f: &dyn Fn(nurbix_nurbs::Vec3) -> bool| f(p) && f(q);
                let steps: [(Pred, bool, f64); 3] = [
                    (
                        &|v| v.y.abs() < 1e-6 && (v.z - 20.0).abs() < 1e-6,
                        false,
                        4.0,
                    ),
                    (
                        &|v| (v.x - 40.0).abs() < 1e-6 && (v.z - 20.0).abs() < 1e-6,
                        false,
                        4.0,
                    ),
                    (&|v| v.x.abs() < 1e-6 && v.y.abs() < 1e-6, true, 3.0),
                ];
                for (pred, chamfer, size) in steps {
                    let part = app
                        .bodies
                        .iter()
                        .find(|x| x.id == id)
                        .and_then(|x| x.geom.part());
                    let Some(part) = part else { break };
                    let found = part.edges().iter().position(|e| on(e.start, e.end, pred));
                    if let Some(ei) = found {
                        app.selected_edge = Some((id, ei));
                        app.apply_round(chamfer, size, None, false);
                    }
                }
                app.selected_edge = None;
                app.fit_view();
            }
            (_, Some("pocket")) => app.demo_pocket(),
            (_, Some("restfinish")) => {
                app.demo_boolean();
                app.cam.finish_open = true;
                app.cam.finish.tool_diameter = 8.0;
                app.cam.finish.stepover = 1.0;
                app.finish_generate();
                app.cam.finish_rest = true;
                app.cam.finish.tool_diameter = 3.0;
                app.cam.finish.stepover = 0.5;
                app.finish_generate();
            }
            (_, Some("finish25")) => {
                app.demo_pocket();
                app.cam.open = true;
                app.cam.op = cam::CamOp::Finish;
                app.cam.params.tool_diameter = 6.0;
                app.cam.params.stepdown = 4.0;
                app.cam_generate();
            }
            (_, Some("rest")) => {
                app.demo_pocket();
                app.cam.open = true;
                app.cam.params.tool_diameter = 10.0;
                app.cam.params.stepdown = 4.0;
                app.cam_generate();
                app.cam.op = cam::CamOp::Rest;
                app.cam.params.tool_diameter = 4.0;
                app.cam.params.stepdown = 2.0;
                app.cam_generate();
            }
            (_, Some("measure")) => {
                app.demo_boolean();
                app.measure_mode = true;
                app.measure = vec![
                    nurbix_nurbs::Vec3::new(0.0, 0.0, 20.0),
                    nurbix_nurbs::Vec3::new(40.0, 40.0, 20.0),
                ];
            }
            (_, Some("section")) => {
                app.demo_boolean();
                app.section = Some((1, 20.0, false));
            }
            (_, Some("lod")) => {
                // 30 x 30 spheres seen low along the rows: the near ones large, the far ones
                // a few pixels, those behind the camera's sides out of view
                for j in 0..30 {
                    let id = app.add(Geometry::Sphere { r: 2.0 }, [0.0, 6.0 * j as f64, 0.0]);
                    app.selected = Some(id);
                    app.apply_pattern(PatternDialog {
                        count: 30,
                        offset: [6.0, 0.0, 0.0],
                        ..Default::default()
                    });
                }
                app.selected = None;
                app.camera.target = nurbix_nurbs::Vec3::new(20.0, 40.0, 0.0);
                app.camera.dist = 45.0;
                app.camera.set_view(-60.0, 12.0);
            }
            (_, Some("pattern")) => {
                let id = app.add(Geometry::Cone { r: 1.5, h: 5.0 }, [8.0, 0.0, 0.0]);
                app.selected = Some(id);
                app.apply_pattern(PatternDialog {
                    circular: true,
                    count: 8,
                    angle: 360.0,
                    ..Default::default()
                });
                let id = app.add(
                    Geometry::Box {
                        sx: 3.0,
                        sy: 1.0,
                        sz: 1.0,
                    },
                    [-1.5, -0.5, 0.0],
                );
                app.selected = Some(id);
                app.apply_pattern(PatternDialog {
                    count: 5,
                    offset: [0.0, 0.0, 1.5],
                    ..Default::default()
                });
                app.selected = None;
                app.fit_view();
            }
            (_, Some(d)) => app.demo_sketch(d == "sketch-ui"),
            (Some(path), _) if path.extension().is_some_and(|e| e == "nbx") => {
                app.open_project_path(&path)
            }
            (Some(path), _) if app.shot.is_none() && std::env::var("NURBIX_SHELL").is_err() => {
                app.import_later(&path)
            }
            (Some(path), _) => {
                app.import_path(&path);
                // NURBIX_SHELL=thickness hollows the first body (for screenshots)
                if let Some(t) = std::env::var("NURBIX_SHELL")
                    .ok()
                    .and_then(|v| v.parse::<f64>().ok())
                {
                    app.selected = app.bodies.first().map(|b| b.id);
                    // NURBIX_SHELL_OPEN=face leaves that face of it open
                    app.selected_face = std::env::var("NURBIX_SHELL_OPEN")
                        .ok()
                        .and_then(|v| v.parse::<usize>().ok())
                        .zip(app.selected)
                        .map(|(f, id)| (id, f));
                    app.apply_shell(t);
                    app.selected = None;
                }
            }
            // a start with nothing asked for is an empty model under the welcome card;
            // screenshots without a demo show the sample scene
            (None, None) if app.shot.is_some() => {
                app.demo_scene();
                app.selected = Some(2);
            }
            (None, None) => {}
        }
        // NURBIX_BENCH_GRID: a large made-up assembly to measure on
        if let Some(grid) = crate::bench::grid_from_env(app.next_id) {
            app.next_id += grid.len() as u64;
            app.bodies.extend(grid);
            app.upload_pending = true;
            // built in the background as an opened file is, the view fitted once it is
            app.fit_pending = true;
        }
        if let Some(dir) = crate::autosave::folder().filter(|_| autosave) {
            app.recover = crate::autosave::leftovers(&dir);
            app.autosave = crate::autosave::Session::start(&dir).ok();
        }
        // a real session is told of an earlier crash's report
        if screenshot_free && demo.is_none() {
            app.crash_notice = crate::crash::unseen_report();
        }
        // a real session (not a demo or a screenshot) hears of newer releases
        if screenshot_free && demo.is_none() && crate::update::enabled() {
            app.update = crate::update::known();
            app.update_rx = crate::update::start(false);
        }
        app
    }

    /// Build a dimensioned plate-with-hole sketch for screenshots; `ui` keeps the editor open.
    fn demo_sketch(&mut self, ui: bool) {
        use nurbix_solver::Constraint as K;
        let mut d = SketchData::new(SketchPlane::Xy);
        let sk = &mut d.sk;
        let p = [
            sk.add_point(0.2, -0.1),
            sk.add_point(7.0, 0.3),
            sk.add_point(7.3, 4.0),
            sk.add_point(-0.2, 4.4),
        ];
        for i in 0..4 {
            sk.add_line(p[i], p[(i + 1) % 4]);
        }
        sk.add_constraint(K::Fixed(p[0], [0.0, 0.0]));
        sk.add_constraint(K::Horizontal(p[0], p[1]));
        sk.add_constraint(K::Vertical(p[1], p[2]));
        sk.add_constraint(K::Horizontal(p[2], p[3]));
        sk.add_constraint(K::Vertical(p[3], p[0]));
        sk.add_constraint(K::HorizontalDistance(p[0], p[1], 80.0));
        sk.add_constraint(K::VerticalDistance(p[1], p[2], 50.0));
        let c = sk.add_point(30.0, 25.0);
        let hole = sk.add_circle(c, 8.0);
        sk.add_constraint(K::Radius(hole, 8.0));
        sk.add_constraint(K::HorizontalDistance(p[0], c, 30.0));
        sk.add_constraint(K::VerticalDistance(p[0], c, 25.0));
        let c2 = sk.add_point(60.0, 25.0);
        let h2 = sk.add_circle(c2, 5.0);
        sk.add_constraint(K::EqualRadius(hole, h2));
        sk.add_constraint(K::Horizontal(c, c2));
        sk.add_constraint(K::HorizontalDistance(c, c2, 30.0));
        // a construction centre line through both holes: no part of the profile
        let (e0, e1) = (sk.add_point(-6.0, 25.0), sk.add_point(86.0, 25.0));
        let axis = sk.add_line(e0, e1);
        sk.set_construction(nurbix_solver::Geo::Line(axis), true);
        sk.add_constraint(K::PointOnLine(c, axis));
        sk.add_constraint(K::PointOnLine(c2, axis));
        let _ = sk.solve();
        let mut session = SketchSession::new(d, None, SketchOp::Extrude { depth: 12.0 });
        if ui {
            session.set_status();
            self.sketch = Some(session);
        } else {
            self.sketch = Some(session);
            self.finish_sketch();
            self.fit_view();
        }
    }

    /// Sheet metal on a sketched base, on the front (XZ) plane: a plate 90 × 60 whose top
    /// right corner is rounded (r 15), with a hole; flanges on its bottom, left and right
    /// edges, corner reliefs where they meet, and the flat pattern beside it.
    fn demo_sheet_sketch(&mut self) {
        let mut d = SketchData::new(SketchPlane::Xz);
        let sk = &mut d.sk;
        let p = [
            sk.add_point(0.0, 0.0),
            sk.add_point(90.0, 0.0),
            sk.add_point(90.0, 45.0),
            sk.add_point(75.0, 60.0),
            sk.add_point(0.0, 60.0),
        ];
        let centre = sk.add_point(75.0, 45.0);
        sk.add_line(p[0], p[1]);
        sk.add_line(p[1], p[2]);
        sk.add_arc(centre, p[2], p[3]);
        sk.add_line(p[3], p[4]);
        sk.add_line(p[4], p[0]);
        let c = sk.add_point(30.0, 30.0);
        sk.add_circle(c, 8.0);
        let before = self.bodies.len();
        self.sketch = Some(SketchSession::new(
            d,
            None,
            SketchOp::Extrude { depth: 2.0 },
        ));
        self.finish_sketch();
        let Some(id) = self.bodies.get(before).map(|b| b.id) else {
            return;
        };
        self.selected = Some(id);
        self.sheet_from_sketch();
        let Some(id) = self.selected else {
            return;
        };
        if let Some(Geometry::SheetMetal(s)) = self
            .bodies
            .iter_mut()
            .find(|b| b.id == id)
            .map(|b| &mut b.geom)
        {
            use nurbix_brep::sheet::{Bend, Flange};
            s.relief = 2.0;
            // the straight edges with a flange: the bottom, the right side, the left side
            let edges: Vec<usize> = s
                .edges()
                .iter()
                .enumerate()
                .filter(|(_, l)| l.is_some())
                .map(|(e, _)| e)
                .collect();
            for &e in [edges[0], edges[1], edges[edges.len() - 1]].iter() {
                s.flanges.push(Flange {
                    edge: e,
                    bends: vec![Bend {
                        angle: 90.0,
                        length: 15.0,
                    }],
                    inset: [0.0; 2],
                });
            }
        }
        if let Some(b) = self.bodies.iter_mut().find(|b| b.id == id) {
            b.rev = b.rev.wrapping_add(1);
        }
        self.flat_pattern(id, true);
        self.selected = Some(id);
        self.fit_view();
    }

    /// Quality-assurance scene: every edit command applied through the same code the menus use.
    /// A plate with a block stood on it (face mate with a gap and twist) and a pin on an axis
    /// mate with an offset; the block is selected so the mate rows show in Properties.
    fn demo_mates(&mut self) {
        use nurbix_nurbs::Vec3;
        let plate = self.add(
            Geometry::Box {
                sx: 80.0,
                sy: 60.0,
                sz: 10.0,
            },
            [0.0; 3],
        );
        let block = self.add(
            Geometry::Box {
                sx: 20.0,
                sy: 20.0,
                sz: 20.0,
            },
            [100.0, 40.0, 30.0],
        );
        let pin = self.add(Geometry::Cylinder { r: 4.0, h: 30.0 }, [-50.0, 10.0, 0.0]);
        let get = |a: &Self, id: u64| a.bodies.iter().find(|b| b.id == id).cloned().unwrap();
        // block bottom (z = 0, facing down) onto the plate top (z = 10, facing up)
        let (pl, bl) = (get(self, plate), get(self, block));
        let top = (
            pl.world_xform().point(Vec3::new(40.0, 30.0, 10.0)),
            Vec3::new(0.0, 0.0, 1.0),
        );
        let bottom = (
            bl.world_xform().point(Vec3::new(10.0, 10.0, 0.0)),
            Vec3::new(0.0, 0.0, -1.0),
        );
        let mut mate = bl.mate_to(MateKind::Face, bottom, &pl, top);
        let placed = bl.mated_to(bottom.0, bottom.1, top.0, top.1);
        mate.gap = 5.0;
        mate.twist = Some(mate.twist_of(&placed, &pl) + 30.0);
        if let Some(b) = self.bodies.iter_mut().find(|b| b.id == block) {
            b.mates = vec![mate];
        }
        // pin axis (through its base centre) beside the block's axis, 25 apart
        let (bl, pi) = (get(self, block), get(self, pin));
        let ax = Vec3::new(0.0, 0.0, 1.0);
        let mut m = pi.mate_to(
            MateKind::Axis,
            (pi.world_xform().point(Vec3::ZERO), ax),
            &bl,
            (bl.world_xform().point(Vec3::new(10.0, 10.0, 0.0)), ax),
        );
        m.gap = 25.0;
        m.twist = Some(45.0);
        if let Some(b) = self.bodies.iter_mut().find(|b| b.id == pin) {
            b.mates = vec![m];
        }
        solve_mates(&mut self.bodies);
        self.selected = Some(block);
        self.fit_view();
    }

    fn demo_qa(&mut self) {
        use nurbix_nurbs::Vec3;
        let cube = |app: &mut Self, x: f64| {
            app.add(
                Geometry::Box {
                    sx: 20.0,
                    sy: 20.0,
                    sz: 20.0,
                },
                [x, 0.0, 0.0],
            )
        };
        let part_of = |app: &Self, id: u64| {
            app.bodies
                .iter()
                .find(|b| b.id == id)
                .and_then(|b| b.geom.part())
        };
        // A: variable-radius fillet on a top edge
        let a = cube(self, 0.0);
        if let Some(part) = part_of(self, a) {
            if let Some(ei) = part.edges().iter().position(|e| {
                e.start.z == 20.0 && e.end.z == 20.0 && e.start.y == 0.0 && e.end.y == 0.0
            }) {
                self.selected_edge = Some((a, ei));
                self.apply_round(false, 1.0, Some(6.0), false);
            }
        }
        // B: corner blend
        let b = cube(self, 40.0);
        self.selected_corner = Some((b, [20.0, 20.0, 20.0]));
        self.apply_corner(6.0);
        // C: shell with the top face open
        let c = cube(self, 80.0);
        self.selected = Some(c);
        if let Some(part) = part_of(self, c) {
            if let Some(fi) = part.faces.iter().position(|f| {
                matches!(&f.surface, nurbix_brep::Surface::Plane(fr)
                    if (fr.z * if f.same_sense { 1.0 } else { -1.0 }).z > 0.99)
            }) {
                self.selected_face = Some((c, fi));
            }
        }
        self.apply_shell(2.0);
        // D: cylinder with a rounded rim
        let d = self.add(Geometry::Cylinder { r: 10.0, h: 20.0 }, [130.0, 10.0, 0.0]);
        if let Some(part) = part_of(self, d) {
            if let Some(ei) = part.edges().iter().position(|e| {
                matches!(e.curve, nurbix_brep::Curve::Circle { .. })
                    && (e.start.z - 20.0).abs() < 1e-9
            }) {
                self.selected_edge = Some((d, ei));
                self.apply_round(false, 3.0, None, false);
            }
        }
        // E: plate with a bore, mouth rounded
        let plate = self.add(
            Geometry::Box {
                sx: 40.0,
                sy: 40.0,
                sz: 10.0,
            },
            [170.0, 0.0, 0.0],
        );
        let bore = self.add(Geometry::Cylinder { r: 8.0, h: 14.0 }, [190.0, 20.0, -2.0]);
        self.combine(plate, bore, BoolOp::Subtract);
        // the result is a new body
        let plate = self.bodies.last().map_or(plate, |b| b.id);
        if let Some(part) = part_of(self, plate) {
            if let Some(ei) = part.edges().iter().position(|e| {
                matches!(e.curve, nurbix_brep::Curve::Circle { .. })
                    && (e.start.z - 10.0).abs() < 1e-6
            }) {
                self.selected_edge = Some((plate, ei));
                self.apply_round(false, 2.0, None, false);
            }
        }
        // F: rectangular pocket in a block; round the pocket's floor corner
        let block = self.add(
            Geometry::Box {
                sx: 40.0,
                sy: 40.0,
                sz: 20.0,
            },
            [0.0, 60.0, 0.0],
        );
        let tool = self.add(
            Geometry::Box {
                sx: 16.0,
                sy: 16.0,
                sz: 12.0,
            },
            [12.0, 72.0, 12.0],
        );
        self.combine(block, tool, BoolOp::Subtract);
        let pocketed = self.bodies.last().map_or(block, |b| b.id);
        self.selected_corner = Some((pocketed, [12.0, 72.0, 12.0]));
        self.apply_corner(3.0);
        eprintln!("qa pocket corner: {}", self.status);
        // G: a lofted body has ruled NURBS faces: rounding it must fail politely
        let lofted = self.add(
            Geometry::Box {
                sx: 10.0,
                sy: 10.0,
                sz: 10.0,
            },
            [60.0, 60.0, 0.0],
        );
        let _ = lofted;
        let _ = Vec3::ZERO;
        self.selected = None;
        self.selected_edge = None;
        self.selected_face = None;
        self.selected_corner = None;
        self.fit_view();
    }

    /// A round-wire spring: a circle of radius 2 at distance 20 from the axis, 4 turns.
    /// A collar on a slider mate along a rail lying on a base plate; the collar is selected so
    /// its Slide row shows in Properties.
    fn demo_slider(&mut self) {
        use nurbix_nurbs::Vec3;
        let base = self.add(
            Geometry::Box {
                sx: 120.0,
                sy: 40.0,
                sz: 6.0,
            },
            [-10.0, -20.0, -6.0],
        );
        // the rail: a cylinder turned to lie along X, on the base
        let rail = self.add(Geometry::Cylinder { r: 4.0, h: 100.0 }, [0.0, 0.0, 10.0]);
        if let Some(b) = self.bodies.iter_mut().find(|b| b.id == rail) {
            b.rot = [0.0, 90.0, 0.0];
        }
        let collar = self.add(Geometry::Cylinder { r: 9.0, h: 14.0 }, [30.0, 25.0, 40.0]);
        let get = |a: &Self, id: u64| a.bodies.iter().find(|b| b.id == id).cloned();
        if let (Some(r), Some(c)) = (get(self, rail), get(self, collar)) {
            let axis = |b: &Body| {
                let w = b.world_xform();
                (w.point(Vec3::ZERO), w.dir(Vec3::new(0.0, 0.0, 1.0)))
            };
            let mut slid = slider_mated(&c, axis(&c), &r, axis(&r));
            if let Some(m) = slid.mates.first_mut() {
                m.gap = 35.0;
            }
            if let Some(b) = self.bodies.iter_mut().find(|b| b.id == collar) {
                *b = slid;
            }
        }
        // the collar may travel 0 to 40 along the shaft
        if let Some(m) = self
            .bodies
            .iter_mut()
            .find(|b| b.id == collar)
            .and_then(|b| b.mates.first_mut())
        {
            m.limits = Some([0.0, 40.0]);
        }
        solve_mates(&mut self.bodies);
        let _ = base;
        self.selected = Some(collar);
        self.fit_view();
    }

    /// Tangent chains rounded in one go: the top and foot outline of a boss on a plate, the rim
    /// of a pocket (bevelled), and the top of a box whose vertical edges are rounded.
    /// Two shafts, one with a keyway milled into its side and one with a key standing on it,
    /// their rims (straight sides and the curves where the round ends meet the shaft) rounded
    /// R2 as tangent chains, with zebra stripes over the fillets.
    fn demo_keyway(&mut self) {
        use nurbix_brep::{Frame, Loop2, Profile, Seg2};
        use std::f64::consts::PI;
        let (r, half) = (4.0, 15.0);
        let stadium = Profile {
            outer: Loop2 {
                segs: vec![
                    Seg2::Line {
                        a: [-r, -half],
                        b: [-r, half],
                    },
                    Seg2::Arc {
                        center: [0.0, half],
                        r,
                        a0: PI,
                        a1: 0.0,
                    },
                    Seg2::Line {
                        a: [r, half],
                        b: [r, -half],
                    },
                    Seg2::Arc {
                        center: [0.0, -half],
                        r,
                        a0: 0.0,
                        a1: -PI,
                    },
                ],
            },
            holes: Vec::new(),
        };
        let plane = Frame::new(
            Vec3::new(14.0, 0.0, 30.0),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
        );
        for (k, key) in [false, true].into_iter().enumerate() {
            let shaft = nurbix_brep::primitives::cylinder_part(20.0, 60.0);
            let depth = if key { 10.0 } else { 20.0 };
            let op = if key { BoolOp::Union } else { BoolOp::Subtract };
            let Some(part) = nurbix_brep::extrude(&stadium, &plane, depth)
                .ok()
                .and_then(|tool| nurbix_brep::boolean(&shaft, &tool, op).ok())
            else {
                continue;
            };
            // a straight side of the rim, on the shaft
            let rim = part.edges().iter().position(|e| {
                [e.start, e.end]
                    .iter()
                    .all(|p| (p.y - 4.0).abs() < 1e-9 && (p.x.hypot(p.y) - 20.0).abs() < 0.1)
            });
            let id = self.add(Geometry::Brep(Arc::new(part)), [0.0, 70.0 * k as f64, 0.0]);
            if let Some(ei) = rim {
                self.selected_edge = Some((id, ei));
                self.apply_round(false, 2.0, None, true);
                eprintln!("keyway demo: {}", self.status);
            }
        }
        self.selected_edge = None;
        self.zebra = true;
        self.fit_view();
    }

    fn demo_chain(&mut self) {
        use nurbix_brep::{Frame, Profile};
        let up = Vec3::new(0.0, 0.0, 1.0);
        let ex = Vec3::new(1.0, 0.0, 0.0);
        let rr = Profile::rounded_rectangle(30.0, 18.0, 5.0);
        let plate = nurbix_brep::primitives::box_part(50.0, 38.0, 6.0);
        let part = nurbix_brep::extrude(&rr, &Frame::new(Vec3::new(10.0, 10.0, 6.0), up, ex), 12.0)
            .ok()
            .and_then(|boss| nurbix_brep::boolean(&plate, &boss, BoolOp::Union).ok());
        let block = nurbix_brep::primitives::box_part(50.0, 38.0, 16.0);
        let pocket =
            nurbix_brep::extrude(&rr, &Frame::new(Vec3::new(10.0, 10.0, 6.0), up, ex), 12.0)
                .ok()
                .and_then(|cut| nurbix_brep::boolean(&block, &cut, BoolOp::Subtract).ok());
        let round = |app: &mut Self,
                     id: u64,
                     pick: &dyn Fn(Vec3, Vec3) -> bool,
                     size: f64,
                     chamfer: bool| {
            let Some(part) = app
                .bodies
                .iter()
                .find(|b| b.id == id)
                .and_then(|b| b.geom.part())
            else {
                return;
            };
            if let Some(ei) = part.edges().iter().position(|e| pick(e.start, e.end)) {
                app.selected_edge = Some((id, ei));
                app.apply_round(chamfer, size, None, true);
                eprintln!("chain demo: {}", app.status);
            }
        };
        let front = |z: f64| {
            move |a: Vec3, b: Vec3| {
                [a, b]
                    .iter()
                    .all(|p| (p.z - z).abs() < 1e-6 && (p.y - 10.0).abs() < 1e-6)
            }
        };
        if let Some(part) = part {
            let id = self.add(Geometry::Brep(Arc::new(part)), [0.0; 3]);
            round(self, id, &front(18.0), 3.0, false);
            round(self, id, &front(6.0), 2.0, false);
        }
        if let Some(part) = pocket {
            let id = self.add(Geometry::Brep(Arc::new(part)), [60.0, 0.0, 0.0]);
            round(self, id, &front(16.0), 2.0, true);
        }
        let id = self.add(
            Geometry::Box {
                sx: 40.0,
                sy: 30.0,
                sz: 20.0,
            },
            [120.0, 0.0, 0.0],
        );
        for (x, y) in [(0.0, 0.0), (40.0, 0.0), (40.0, 30.0), (0.0, 30.0)] {
            let vertical = move |a: Vec3, b: Vec3| {
                [a, b]
                    .iter()
                    .all(|p| (p.x - x).abs() < 1e-6 && (p.y - y).abs() < 1e-6)
            };
            let Some(part) = self
                .bodies
                .iter()
                .find(|b| b.id == id)
                .and_then(|b| b.geom.part())
            else {
                break;
            };
            if let Some(ei) = part.edges().iter().position(|e| vertical(e.start, e.end)) {
                self.selected_edge = Some((id, ei));
                self.apply_round(false, 8.0, None, false);
            }
        }
        round(
            self,
            id,
            &|a: Vec3, b: Vec3| {
                [a, b]
                    .iter()
                    .all(|p| (p.z - 20.0).abs() < 1e-6 && p.y.abs() < 1e-6)
            },
            3.0,
            false,
        );
        self.selected_edge = None;
        self.fit_view();
    }

    fn demo_helix(&mut self) {
        let mut d = SketchData::new(SketchPlane::Xy);
        let c = d.sk.add_point(20.0, 0.0);
        d.sk.add_circle(c, 2.0);
        let mut session = SketchSession::new(
            d,
            None,
            SketchOp::Helix {
                pitch: 7.0,
                turns: 4.0,
            },
        );
        session.set_status();
        self.sketch = Some(session);
        self.finish_sketch();
        self.fit_view();
    }

    /// A rectangular bar with a bore swept along a line–arc–line path.
    /// The picked edges: those picked together with Ctrl+click when they still hold the picked
    /// edge of the body as it was, else the picked edge alone.
    fn picked_edges(&self) -> Option<(u64, Vec<usize>)> {
        let (id, ei) = self.selected_edge?;
        let rev = self.bodies.iter().find(|b| b.id == id).map(|b| b.rev);
        Some(match &self.edge_set {
            Some((sid, at, set)) if *sid == id && Some(*at) == rev && set.contains(&ei) => {
                (id, set.clone())
            }
            _ => (id, vec![ei]),
        })
    }

    /// Ctrl+click on an edge: add it to the picked edges of its body, or take it away.
    fn toggle_edge(&mut self, id: u64, ei: usize) {
        let mut set = match self.picked_edges() {
            Some((sid, set)) if sid == id => set,
            _ => Vec::new(),
        };
        if let Some(k) = set.iter().position(|e| *e == ei) {
            set.remove(k);
        } else {
            set.push(ei);
        }
        self.selected_edge = set.last().map(|&e| (id, e));
        self.status = match set.len() {
            0 => tr("No edges picked").into(),
            1 => tr("1 edge picked (Ctrl+click adds more)").into(),
            n => tf!("{} edges picked (Ctrl+click adds or removes one)", n),
        };
        let rev = self.bodies.iter().find(|b| b.id == id).map_or(0, |b| b.rev);
        self.edge_set = (!set.is_empty()).then_some((id, rev, set));
    }

    /// Sweep paths along the picked edges (tangent chain, outline, the Ctrl+click set), made
    /// from the edges' exact curves and kept while the selection stays.
    fn sweep_edge_hints(&mut self) -> crate::sketcher::EdgeHints {
        use crate::sketcher::{edge_chain_order, edge_path, order_edges, EdgeHints};
        use nurbix_nurbs::Vec3;
        let Some((id, picks)) = self.picked_edges() else {
            return EdgeHints::default();
        };
        let (Some(built), Some(body)) = (
            self.cache.get(id).cloned(),
            self.bodies.iter().find(|b| b.id == id),
        ) else {
            return EdgeHints::default();
        };
        let wx = body.world_xform();
        let ei = self.selected_edge.map_or(0, |(_, ei)| ei);
        let key = (id, picks.clone(), ei, Arc::as_ptr(&built) as usize, wx);
        if let Some((k, hints)) = &self.edge_hints {
            if *k == key {
                return hints.clone();
            }
        }
        let Some(part) = built.part.as_ref() else {
            return EdgeHints::default();
        };
        let polys = &built.edge_polys;
        // the ends of joining edges coincide up to a tiny fraction of the body size
        let size = polys
            .iter()
            .flatten()
            .map(|p| p.x.abs().max(p.y.abs()).max(p.z.abs()))
            .fold(1.0, f64::max);
        let tol = 1e-6 * size;
        let edges = part.edges();
        let defl = nurbix_brep::TessParams::for_part(part).deflection * 0.25;
        let ends: Vec<(Vec3, Vec3)> = polys
            .iter()
            .map(|p| {
                let first = p.first().copied().unwrap_or(Vec3::ZERO);
                (first, p.last().copied().unwrap_or(first))
            })
            .collect();
        let path_of = |order: Vec<(usize, bool)>| {
            let (&(a, a_back), &(b, b_back)) = (order.first()?, order.last()?);
            let start = if a_back { ends[a].1 } else { ends[a].0 };
            let end = if b_back { ends[b].0 } else { ends[b].1 };
            let closed = (start - end).length() <= tol;
            Some(edge_path(&edges, &order, closed, &wx, defl))
        };
        let hints = EdgeHints {
            tangent: path_of(edge_chain_order(polys, ei, tol, false)),
            outline: path_of(edge_chain_order(polys, ei, tol, true)),
            picked: (picks.len() > 1).then(|| {
                order_edges(&ends, &picks, tol)
                    .map(|(order, closed)| edge_path(&edges, &order, closed, &wx, defl))
            }),
            count: picks.len(),
        };
        self.edge_hints = Some((key, hints.clone()));
        hints
    }

    /// Sweeps along model edges picked together, as Ctrl+click picks them: a round bar laid
    /// round the top of a plate (closed, every corner mitred) and a square bar along three
    /// edges of a block that bend out of one plane.
    fn demo_sweep_edges(&mut self) {
        let plate = nurbix_brep::primitives::box_part(60.0, 40.0, 10.0);
        let top: Vec<usize> = plate
            .edges()
            .iter()
            .enumerate()
            .filter(|(_, e)| (e.start.z - 10.0).abs() < 1e-9 && (e.end.z - 10.0).abs() < 1e-9)
            .map(|(i, _)| i)
            .collect();
        let block = nurbix_brep::primitives::box_part(30.0, 30.0, 30.0);
        let on = |e: &nurbix_brep::Edge, f: &dyn Fn(Vec3) -> bool| f(e.start) && f(e.end);
        let near = |a: f64, b: f64| (a - b).abs() < 1e-9;
        let bend: Vec<usize> = block
            .edges()
            .iter()
            .enumerate()
            .filter(|(_, e)| {
                on(e, &|p| near(p.y, 0.0) && near(p.z, 0.0))
                    || on(e, &|p| near(p.x, 30.0) && near(p.y, 0.0))
                    || on(e, &|p| near(p.x, 30.0) && near(p.z, 30.0))
            })
            .map(|(i, _)| i)
            .collect();
        self.sweep_demo_edges(block, [0.0, 70.0, 0.0], &bend, false);
        self.sweep_demo_edges(plate, [0.0; 3], &top, true);
        self.edge_mode = true;
        self.fit_view();
    }

    /// Add `part` at `offset` and sweep a round (or square) bar along its edges `picks`, joined
    /// in order; the edges stay picked.
    fn sweep_demo_edges(
        &mut self,
        part: nurbix_brep::Part,
        offset: [f64; 3],
        picks: &[usize],
        round: bool,
    ) {
        use crate::sketcher::{edge_path, order_edges};
        let edges = part.edges();
        let ends: Vec<_> = edges.iter().map(|e| (e.start, e.end)).collect();
        let id = self.add(Geometry::Brep(Arc::new(part.clone())), offset);
        let Ok((order, closed)) = order_edges(&ends, picks, 1e-6) else {
            return;
        };
        let to_world = nurbix_brep::Xform::translation(Vec3::new(offset[0], offset[1], offset[2]));
        let path = edge_path(&edges, &order, closed, &to_world, 0.02);
        let mut d = SketchData::new(SketchPlane::Xy);
        let s = [path.points[0].x, path.points[0].y];
        let sk = &mut d.sk;
        if round {
            let c = sk.add_point(s[0], s[1]);
            sk.add_circle(c, 2.0);
        } else {
            let q = [(-2.0, -2.0), (2.0, -2.0), (2.0, 2.0), (-2.0, 2.0)]
                .map(|(x, y)| sk.add_point(s[0] + x, s[1] + y));
            for i in 0..4 {
                sk.add_line(q[i], q[(i + 1) % 4]);
            }
        }
        d.edge_path = path.points.iter().map(|p| [p.x, p.y, p.z]).collect();
        d.edge_corners = path.corners;
        let mut session = SketchSession::new(
            d,
            None,
            SketchOp::Sweep {
                twist: 0.0,
                scale: 1.0,
                rise: 0.0,
            },
        );
        session.set_status();
        self.sketch = Some(session);
        self.finish_sketch();
        eprintln!("sweep_edges demo: {}", self.status);
        let rev = self.bodies.iter().find(|b| b.id == id).map_or(0, |b| b.rev);
        self.selected_edge = picks.last().map(|&e| (id, e));
        self.edge_set = Some((id, rev, picks.to_vec()));
    }

    fn demo_sweep(&mut self) {
        let mut d = SketchData::new(SketchPlane::Xy);
        let sk = &mut d.sk;
        let p = [
            sk.add_point(0.0, 0.0),
            sk.add_point(60.0, 0.0),
            sk.add_point(90.0, 30.0),
            sk.add_point(90.0, 80.0),
        ];
        let c = sk.add_point(60.0, 30.0);
        sk.add_line(p[0], p[1]);
        sk.add_arc(c, p[1], p[2]);
        sk.add_line(p[2], p[3]);
        let q = [
            sk.add_point(-8.0, -5.0),
            sk.add_point(8.0, -5.0),
            sk.add_point(8.0, 5.0),
            sk.add_point(-8.0, 5.0),
        ];
        for i in 0..4 {
            sk.add_line(q[i], q[(i + 1) % 4]);
        }
        let hc = sk.add_point(0.0, 0.0);
        sk.add_circle(hc, 3.0);
        let mut session = SketchSession::new(
            d,
            None,
            SketchOp::Sweep {
                twist: 60.0,
                scale: 0.7,
                rise: 0.0,
            },
        );
        session.set_status();
        self.sketch = Some(session);
        self.finish_sketch();
        self.fit_view();
    }

    /// A hollow pipe along a line–arc–line path.
    fn demo_pipe(&mut self) {
        let mut d = SketchData::new(SketchPlane::Xy);
        let sk = &mut d.sk;
        let p = [
            sk.add_point(0.0, 0.0),
            sk.add_point(60.0, 0.0),
            sk.add_point(100.0, 40.0),
            sk.add_point(100.0, 100.0),
        ];
        let c = sk.add_point(60.0, 40.0);
        sk.add_line(p[0], p[1]);
        sk.add_arc(c, p[1], p[2]);
        sk.add_line(p[2], p[3]);
        let mut session = SketchSession::new(
            d,
            None,
            SketchOp::Pipe {
                radius: 8.0,
                wall: 2.0,
            },
        );
        session.set_status();
        self.sketch = Some(session);
        self.finish_sketch();
        self.fit_view();
    }

    /// A twisted, tapered tower next to an open container, both from sketches.
    fn demo_loft(&mut self) {
        let square = |x0: f64, y0: f64, w: f64, h: f64| {
            let mut d = SketchData::new(SketchPlane::Xy);
            let p = [
                d.sk.add_point(x0, y0),
                d.sk.add_point(x0 + w, y0),
                d.sk.add_point(x0 + w, y0 + h),
                d.sk.add_point(x0, y0 + h),
            ];
            for i in 0..4 {
                d.sk.add_line(p[i], p[(i + 1) % 4]);
            }
            d
        };
        for (d, op) in [
            (
                square(-15.0, -15.0, 30.0, 30.0),
                SketchOp::Loft {
                    depth: 60.0,
                    scale: 0.4,
                    twist: 90.0,
                },
            ),
            (
                square(25.0, -20.0, 50.0, 40.0),
                SketchOp::Shell {
                    depth: 25.0,
                    wall: 3.0,
                    floor: 4.0,
                },
            ),
        ] {
            let mut session = SketchSession::new(d, None, op);
            session.set_status();
            self.sketch = Some(session);
            self.finish_sketch();
        }
        self.fit_view();
    }

    /// Text in a sketch (the built-in font) extruded into letters.
    fn demo_text(&mut self) {
        let mut d = SketchData::new(SketchPlane::Xy);
        if let Ok(data) = crate::text::font_data(&crate::text::fonts()[0]) {
            if let Ok(contours) = crate::text::outlines(&data, 0, "Nurbix 8", 20.0, [0.0, 0.0]) {
                crate::text::add_to_sketch(&mut d.sk, &contours, 1e-6);
            }
        }
        let mut session = SketchSession::new(d, None, SketchOp::Extrude { depth: 4.0 });
        session.set_status();
        self.sketch = Some(session);
        self.finish_sketch();
        self.fit_view();
    }

    /// A vase: a profile of lines and arcs revolved about the Y axis.
    fn demo_revolve(&mut self) {
        let mut d = SketchData::new(SketchPlane::Xy);
        let sk = &mut d.sk;
        let p0 = sk.add_point(0.0, 0.0);
        let p1 = sk.add_point(30.0, 0.0);
        let p2 = sk.add_point(30.0, 8.0);
        let top = sk.add_point(18.0, 100.0);
        let rim = sk.add_point(0.0, 100.0);
        sk.add_line(p0, p1);
        sk.add_line(p1, p2);
        // belly: arc centred at (-20, 54) through (30,8)… approximated with centre and end points
        let ctr = sk.add_point(-10.0, 54.0);
        let end = sk.add_point(26.0, 92.0);
        sk.add_arc(ctr, p2, end);
        sk.add_line(end, top);
        sk.add_line(top, rim);
        sk.add_line(rim, p0);
        let mut session = SketchSession::new(
            d,
            None,
            SketchOp::Revolve {
                axis: nurbix_brep::ProfileAxis::Y,
                angle: 360.0,
            },
        );
        session.set_status();
        self.sketch = Some(session);
        self.finish_sketch();
        self.fit_view();
    }

    /// A block with a square-cornered pocket and a round one cut from a sketch on its top.
    /// A plate with four through holes Ø6 and two blind holes Ø4 8 deep, the drilling
    /// dialog open on them.
    fn demo_drill(&mut self) {
        let mut id = self.add(
            Geometry::Box {
                sx: 60.0,
                sy: 40.0,
                sz: 20.0,
            },
            [0.0; 3],
        );
        // (centres, radius, cut depth): through, then blind
        let through = [(10.0, 10.0), (50.0, 10.0), (10.0, 30.0), (50.0, 30.0)];
        let blind = [(30.0, 20.0), (22.0, 12.0)];
        for (centres, r, depth) in [(&through[..], 3.0, -25.0), (&blind[..], 2.0, -8.0)] {
            refresh_cache(&self.bodies, &mut self.cache);
            let Some(body) = self.bodies.iter().find(|b| b.id == id).cloned() else {
                return;
            };
            let top = self.cache.get(id).and_then(|b| {
                (0..b.face_ranges.len())
                    .find(|&f| {
                        matches!(face_plane(&body, b, f),
                            Some(crate::sketch::SketchPlane::Custom { normal, origin, .. })
                                if normal[2] > 0.9 && origin[2] > 19.0)
                    })
                    .and_then(|f| face_plane(&body, b, f))
            });
            let Some(plane) = top else { return };
            let mut d = SketchData::new(plane);
            for &(x, y) in centres {
                let c = d.sk.add_point(x, y);
                d.sk.add_circle(c, r);
            }
            self.sketch = Some(
                SketchSession::new(d, None, SketchOp::Extrude { depth }).on_target(id, Join::Cut),
            );
            self.finish_sketch();
            id = self.bodies.last().map(|b| b.id).unwrap_or(id);
        }
        self.selected = Some(id);
        self.fit_view();
        self.cam.drill_open = true;
        self.drill_find();
    }

    /// A welded 400 × 300 frame of 40 × 40 × 3 tube on XY, with its cut list.
    fn demo_weldment(&mut self) {
        let mut d = SketchData::new(crate::sketch::SketchPlane::Xy);
        let p = [
            d.sk.add_point(0.0, 0.0),
            d.sk.add_point(400.0, 0.0),
            d.sk.add_point(400.0, 300.0),
            d.sk.add_point(0.0, 300.0),
        ];
        for i in 0..4 {
            d.sk.add_line(p[i], p[(i + 1) % 4]);
        }
        self.sketch = Some(SketchSession::new(
            d,
            None,
            SketchOp::Weldment { section: 0 },
        ));
        self.finish_sketch();
        self.selected = self.bodies.last().map(|b| b.id);
        self.fit_view();
    }

    fn demo_pocket(&mut self) {
        let id = self.add(
            Geometry::Box {
                sx: 60.0,
                sy: 40.0,
                sz: 20.0,
            },
            [0.0; 3],
        );
        refresh_cache(&self.bodies, &mut self.cache);
        let body = self.bodies.iter().find(|b| b.id == id).cloned().unwrap();
        let top = self.cache.get(id).and_then(|b| (0..b.face_ranges.len()).find(|&f| matches!(face_plane(&body, b, f), Some(crate::sketch::SketchPlane::Custom { normal, .. }) if normal[2] > 0.9)).and_then(|f| face_plane(&body, b, f)));
        if let Some(plane) = top {
            let mut d = SketchData::new(plane);
            let sk = &mut d.sk;
            let p = [
                sk.add_point(8.0, 8.0),
                sk.add_point(30.0, 8.0),
                sk.add_point(30.0, 32.0),
                sk.add_point(8.0, 32.0),
            ];
            for i in 0..4 {
                sk.add_line(p[i], p[(i + 1) % 4]);
            }
            let c = sk.add_point(45.0, 20.0);
            sk.add_circle(c, 7.0);
            self.sketch = Some(
                SketchSession::new(d, None, SketchOp::Extrude { depth: -8.0 })
                    .on_target(id, Join::Cut),
            );
            self.finish_sketch();
        }
        self.selected = self.bodies.last().map(|b| b.id);
        self.fit_view();
    }

    fn demo_boolean(&mut self) {
        let block = self.add(
            Geometry::Box {
                sx: 40.0,
                sy: 40.0,
                sz: 20.0,
            },
            [0.0; 3],
        );
        let bore = self.add(Geometry::Cylinder { r: 8.0, h: 30.0 }, [20.0, 20.0, -5.0]);
        let ball = self.add(Geometry::Sphere { r: 14.0 }, [20.0, 20.0, 20.0]);
        let tube = self.add(Geometry::Cylinder { r: 5.0, h: 50.0 }, [5.0, 20.0, 10.0]);
        if let Some(t) = self.bodies.iter_mut().find(|b| b.id == tube) {
            t.rot = [0.0, 90.0, 0.0];
            t.pos = [-5.0, 12.0, 10.0];
        }
        self.apply_boolean(block, bore, BoolOp::Subtract);
        let r1 = self.selected.unwrap_or(block);
        self.apply_boolean(r1, ball, BoolOp::Subtract);
        let r2 = self.selected.unwrap_or(r1);
        self.apply_boolean(r2, tube, BoolOp::Subtract);
        self.fit_view();
    }

    fn demo_scene(&mut self) {
        self.add(
            Geometry::Box {
                sx: 3.0,
                sy: 3.0,
                sz: 2.0,
            },
            [-6.0, -1.5, 0.0],
        );
        self.add(Geometry::Cylinder { r: 1.2, h: 3.0 }, [-1.0, 0.0, 0.0]);
        self.add(Geometry::Sphere { r: 1.5 }, [3.5, 0.0, 1.5]);
        self.add(
            Geometry::Torus {
                major: 2.0,
                minor: 0.6,
            },
            [8.0, 0.0, 0.6],
        );
        self.add(Geometry::Cone { r: 1.4, h: 3.0 }, [3.5, 5.0, 0.0]);
        self.selected = None;
        self.undo.clear();
        self.fit_view();
    }

    fn rev(&mut self) -> u64 {
        self.next_rev += 1;
        self.next_rev
    }

    fn add(&mut self, geom: Geometry, pos: [f64; 3]) -> u64 {
        let id = self.next_id;
        self.next_id += 1;
        // number by name, not by current kind: a box that became a "Fillet" is still a box
        let n = self
            .bodies
            .iter()
            .filter(|b| b.name.starts_with(tr(geom.label())))
            .count()
            + 1;
        let rev = self.rev();
        self.bodies.push(Body {
            id,
            // (named in the interface's language: "Kutu 1" in Turkish)
            name: format!("{} {}", tr(geom.label()), n),
            geom,
            xf: nurbix_brep::Xform::IDENTITY,
            rot: [0.0; 3],
            pos,
            color: PALETTE[(id as usize) % PALETTE.len()],
            density: 1.0,
            mates: Vec::new(),
            visible: true,
            rev,
            tail: Default::default(),
        });
        self.selected = Some(id);
        self.upload_pending = true;
        id
    }

    /// An undo step back to bodies `before` (the parameters as they are now).
    fn push_undo(&mut self, before: Vec<Body>) {
        let params = self.param_state();
        self.push_undo_with(before, params);
    }

    fn push_undo_with(&mut self, before: Vec<Body>, params: ParamState) {
        self.dirty = true;
        self.edits += 1;
        self.undo.push((before, params));
        if self.undo.len() > 200 {
            self.undo.remove(0);
        }
        self.redo.clear();
    }

    /// The parameters' rows and bindings, as an undo step keeps them.
    fn param_state(&self) -> ParamState {
        (
            self.settings.parameters.clone(),
            self.settings.bindings.clone(),
        )
    }

    /// Bodies and parameters back as `step` has them; what they were goes into the returned
    /// step.
    fn swap_step(&mut self, step: (Vec<Body>, ParamState)) -> (Vec<Body>, ParamState) {
        let (bodies, (rows, bindings)) = step;
        let was = (
            std::mem::replace(&mut self.bodies, bodies),
            (
                std::mem::replace(&mut self.settings.parameters, rows),
                std::mem::replace(&mut self.settings.bindings, bindings),
            ),
        );
        self.evaluate_parameters();
        self.upload_pending = true;
        was
    }

    fn do_undo(&mut self) {
        self.dirty = true;
        self.edits += 1;
        if let Some(prev) = self.undo.pop() {
            let now = self.swap_step(prev);
            self.redo.push(now);
            self.status = tr("Undo").into();
        }
    }

    fn do_redo(&mut self) {
        self.dirty = true;
        self.edits += 1;
        if let Some(next) = self.redo.pop() {
            let now = self.swap_step(next);
            self.undo.push(now);
            self.status = tr("Redo").into();
        }
    }

    fn fit_view(&mut self) {
        refresh_cache(&self.bodies, &mut self.cache);
        // what is shown: the exploded view's places too
        let bounds = world_bounds(&self.shown_bodies(), &self.cache, true);
        if let Some((lo, hi)) = bounds {
            self.camera.fit(lo, hi);
        }
    }

    /// Turn saved view `vi` of body `id` on: the camera looks along the view's line of sight
    /// with its up (in parallel when the view is), framing the body and the view's callouts,
    /// and only those callouts are drawn. `None` shows every callout again. (The windows the
    /// NIST files give do not frame the views' own callouts, so they are not followed.)
    fn set_saved_view(&mut self, view: Option<(u64, usize)>) {
        self.pmi_view = None;
        self.upload_pending = true;
        let Some((id, vi)) = view else { return };
        refresh_cache(&self.bodies, &mut self.cache);
        let (Some(b), Some(p)) = (
            self.bodies.iter().find(|b| b.id == id),
            self.pmi.get(&id).cloned(),
        ) else {
            return;
        };
        let Some(v) = p.views.get(vi) else { return };
        let wx = b.world_xform();
        let (eye, target) = (wx.point(v.eye), wx.point(v.target));
        let sight = target - eye;
        if sight.length() < 1e-12 {
            return;
        }
        self.camera.aim(target, sight, wx.dir(v.up), sight.length());
        self.camera.ortho = v.parallel;
        // frame what the view shows: the body and its callouts
        let (_, r, u) = self.camera.basis();
        let mut points: Vec<nurbix_nurbs::Vec3> = Vec::new();
        if let Some(built) = self.cache.get(id) {
            points.extend(built.mesh.vertices.iter().map(|q| wx.point(*q)));
        }
        for c in v.callouts.iter().filter_map(|&c| p.callouts.get(c)) {
            points.extend(c.lines.iter().flatten().map(|q| wx.point(*q)));
            points.extend(c.fills.iter().flatten().map(|q| wx.point(*q)));
        }
        if !points.is_empty() {
            let (mut lo, mut hi) = ([f64::MAX; 2], [f64::MIN; 2]);
            for q in &points {
                let d = *q - target;
                let (x, y) = (d.dot(r), d.dot(u));
                lo = [lo[0].min(x), lo[1].min(y)];
                hi = [hi[0].max(x), hi[1].max(y)];
            }
            let centre = target + r * (0.5 * (lo[0] + hi[0])) + u * (0.5 * (lo[1] + hi[1]));
            let half = (0.5 * (hi[1] - lo[1]))
                .max(0.5 * (hi[0] - lo[0]) / self.view_aspect.max(1e-3))
                .max(1e-6)
                * 1.06;
            let dist = half / (self.camera.fov_y / 2.0).tan();
            self.camera.aim(centre, sight, wx.dir(v.up), dist);
        }
        self.pmi_view = Some((id, vi));
    }

    fn save_to(&mut self, path: PathBuf) {
        match std::fs::write(
            &path,
            crate::doc::save_project(&self.bodies, &self.settings),
        ) {
            Ok(()) => {
                self.status = tf!("Saved {}", path.display());
                self.remember_file(&path);
                self.path = Some(path);
                self.dirty = false;
                self.work_saved();
            }
            Err(e) => self.status = tf!("Save failed: {}", e),
        }
    }

    fn save(&mut self) {
        match self.path.clone() {
            Some(p) => self.save_to(p),
            None => self.save_as(),
        }
    }

    fn save_as(&mut self) {
        if let Some(p) = rfd::FileDialog::new()
            .add_filter(tr("Nurbix project"), &["nbx"])
            .set_file_name("model.nbx")
            .save_file()
        {
            self.save_to(p);
        }
    }

    pub fn open_project_path(&mut self, path: &std::path::Path) {
        match std::fs::read_to_string(path) {
            Ok(text) => {
                if self.load_project_text(&text, Some(path)) {
                    self.work_saved();
                    self.remember_file(path);
                    self.status = tf!("Opened {}", path.display());
                }
            }
            Err(e) => self.status = tf!("Open failed: {}", e),
        }
    }

    /// The project of `text` in place of the model (its file `path`); false when it is not a
    /// project (the status says why).
    fn load_project_text(&mut self, text: &str, path: Option<&std::path::Path>) -> bool {
        let rev = self.next_rev + 1;
        match crate::doc::load_project(text, rev) {
            Ok((bodies, settings)) => {
                self.settings = settings;
                self.param_values.clear();
                self.next_id = bodies.iter().map(|b| b.id).max().unwrap_or(0) + 1;
                self.next_rev = rev + bodies.len() as u64 + 1;
                self.bodies = bodies;
                self.selected = None;
                self.undo.clear();
                self.redo.clear();
                self.upload_pending = true;
                self.fit_pending = true;
                self.path = path.map(|p| p.to_path_buf());
                self.dirty = false;
                self.apply_parameters();
                true
            }
            Err(e) => {
                self.status = tf!("Open failed: {}", e);
                false
            }
        }
    }

    /// `path` put first among the recent files (not by demos and screenshots, which have no
    /// autosave).
    fn remember_file(&self, path: &std::path::Path) {
        if self.autosave.is_some() {
            crate::prefs::add_recent(&std::fs::canonicalize(path).unwrap_or_else(|_| path.into()));
        }
    }

    /// The model is as its file has it: the autosave has nothing to keep.
    fn work_saved(&mut self) {
        self.autosaved = (self.edits, std::time::Instant::now());
        if let Some(s) = &self.autosave {
            s.clear();
        }
    }

    /// What the autosave writes: the project's text and what it belongs to.
    fn autosave_content(&self) -> (String, crate::autosave::Meta) {
        let meta = crate::autosave::Meta {
            original: self.path.clone(),
            time: std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .map_or(0, |d| d.as_secs()),
            bodies: self.bodies.len(),
        };
        (crate::doc::save_project(&self.bodies, &self.settings), meta)
    }

    /// Writes the unsaved work in the background once it has waited the autosave interval.
    fn autosave_tick(&mut self, ctx: &egui::Context) {
        if self.autosave_job.as_ref().is_some_and(|j| j.is_finished()) {
            if let Some(Err(e)) = self.autosave_job.take().and_then(|j| j.join().ok()) {
                self.status = tf!("Autosave failed: {}", e);
            }
        }
        let Some(session) = &self.autosave else {
            return;
        };
        if !self.dirty || self.edits == self.autosaved.0 || self.autosave_job.is_some() {
            return;
        }
        let wait = crate::autosave::interval();
        let since = self.autosaved.1.elapsed();
        if since < wait {
            // come back when it is due, even if nothing else happens
            ctx.request_repaint_after(wait - since);
            return;
        }
        let writer = session.writer();
        let (text, meta) = self.autosave_content();
        self.autosave_job = Some(std::thread::spawn(move || writer.write(&text, &meta)));
        self.autosaved = (self.edits, std::time::Instant::now());
    }

    /// At start: unsaved work of a Nurbix that ended without saving it, to take back or drop.
    fn recover_ui(&mut self, ctx: &egui::Context) {
        if self.recover.is_empty() {
            return;
        }
        let (mut take, mut drop, mut later) = (None, None, false);
        egui::Window::new(tr("Recover unsaved work"))
            .collapsible(false)
            .resizable(false)
            .anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0])
            .show(ctx, |ui| {
                ui.label(tr(
                    "Nurbix ended with changes that were not saved (it was closed or it crashed).",
                ));
                ui.add_space(4.0);
                for (k, l) in self.recover.iter().enumerate() {
                    ui.horizontal(|ui| {
                        let name = l
                            .meta
                            .original
                            .as_ref()
                            .and_then(|p| p.file_name())
                            .map_or_else(
                                || tr("Untitled").to_string(),
                                |n| n.to_string_lossy().into_owned(),
                            );
                        ui.label(format!(
                            "{name}  {}  {}",
                            crate::revisions::utc(l.meta.time),
                            tf!("{} bodies", l.meta.bodies)
                        ));
                        if ui.button(tr("Recover")).clicked() {
                            take = Some(k);
                        }
                        if ui.button(tr("Discard")).clicked() {
                            drop = Some(k);
                        }
                    });
                }
                ui.add_space(4.0);
                later = ui.button(tr("Later")).clicked();
            });
        // NURBIX_RECOVER=first takes the newest back at once (for checks)
        if std::env::var("NURBIX_RECOVER").is_ok_and(|v| v == "first") {
            take = Some(0);
        }
        if let Some(k) = take {
            let l = self.recover.remove(k);
            match l.text() {
                Ok(text) => {
                    if self.load_project_text(&text, l.meta.original.as_deref()) {
                        // the work is this session's now: unsaved, and autosaved as its own
                        self.dirty = true;
                        self.edits += 1;
                        self.autosaved.1 = std::time::Instant::now() - crate::autosave::interval();
                        l.discard();
                        self.status = tr("Recovered the unsaved work").into();
                    }
                }
                Err(e) => self.status = tf!("Open failed: {}", e),
            }
        }
        if let Some(k) = drop {
            self.recover.remove(k).discard();
        }
        if later {
            self.recover.clear();
        }
    }

    /// Keeps the model as the project's next revision (saving the project too).
    fn save_revision(&mut self) {
        let Some(path) = self.path.clone() else {
            self.status = tr("Save the project first").into();
            return;
        };
        let text = crate::doc::save_project(&self.bodies, &self.settings);
        self.save_to(path.clone());
        let now = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map_or(0, |d| d.as_secs());
        match crate::revisions::add(&path, &text, &self.revision_note, now) {
            Ok(r) => {
                self.status = tf!("Revision {} kept", r.number);
                self.revision_note.clear();
            }
            Err(e) => self.status = tf!("Revision failed: {}", e),
        }
    }

    /// Opens revision `n` of the project as an unsaved model (Save as keeps it).
    fn open_revision(&mut self, n: u32) {
        let Some(path) = self.path.clone() else {
            return;
        };
        let rev = self.next_rev + 1;
        let result =
            crate::revisions::text_of(&path, n).and_then(|t| crate::doc::load_project(&t, rev));
        match result {
            Ok((bodies, settings)) => {
                let before = self.bodies.clone();
                self.settings = settings;
                self.param_values.clear();
                self.next_id = self
                    .next_id
                    .max(bodies.iter().map(|b| b.id).max().unwrap_or(0) + 1);
                self.next_rev = rev + bodies.len() as u64 + 1;
                self.bodies = bodies;
                self.selected = None;
                self.push_undo(before);
                self.upload_pending = true;
                self.fit_pending = true;
                // not the project file any more: saving asks where
                self.path = None;
                self.dirty = true;
                self.revision_diff = None;
                self.status = tf!("Opened revision {} (not saved: Save as keeps it)", n);
                self.apply_parameters();
            }
            Err(e) => self.status = tf!("Open failed: {}", e),
        }
    }

    /// File ▸ Revisions: keep, list, open and compare the project's revisions.
    fn revisions_ui(&mut self, ctx: &egui::Context) {
        if !self.revisions_open {
            return;
        }
        let (mut keep, mut open, mut compare, mut close) = (false, None, None, false);
        let path = self.path.clone();
        let list = path
            .as_deref()
            .map(crate::revisions::list)
            .unwrap_or_default();
        crate::ui::task_window(ctx, tr("Revisions"))
            .collapsible(false)
            .resizable(true)
            .show(ctx, |ui| {
                match &path {
                    None => {
                        ui.label(tr(
                            "Save the project first: revisions are kept beside its file.",
                        ));
                    }
                    Some(p) => {
                        ui.weak(tf!("Kept in {}", crate::revisions::folder(p).display()));
                        ui.horizontal(|ui| {
                            ui.label(tr("Note"));
                            ui.text_edit_singleline(&mut self.revision_note);
                            keep = ui.button(tr("Save revision")).clicked();
                        });
                    }
                }
                egui::ScrollArea::vertical()
                    .max_height(260.0)
                    .show(ui, |ui| {
                        for r in list.iter().rev() {
                            ui.horizontal(|ui| {
                                ui.label(format!(
                                    "r{}  {}  {}",
                                    r.number,
                                    crate::revisions::utc(r.time),
                                    tf!("{} bodies", r.bodies)
                                ));
                                if ui.small_button(tr("Open")).clicked() {
                                    open = Some(r.number);
                                }
                                if ui.small_button(tr("Compare")).clicked() {
                                    compare = Some(r.number);
                                }
                            });
                            if !r.note.is_empty() {
                                ui.weak(format!("    {}", r.note));
                            }
                        }
                    });
                if let Some((n, lines)) = &self.revision_diff {
                    ui.separator();
                    ui.strong(tf!("From revision {} to the model now:", n));
                    if lines.is_empty() {
                        ui.label(tr("no differences"));
                    }
                    for l in lines {
                        ui.label(l);
                    }
                }
                close = ui.button(tr("Close")).clicked();
            });
        if keep {
            self.save_revision();
        }
        if let Some(n) = open {
            self.open_revision(n);
        }
        if let (Some(n), Some(p)) = (compare, &path) {
            let now = crate::doc::save_project(&self.bodies, &self.settings);
            self.revision_diff = match crate::revisions::text_of(p, n)
                .and_then(|old| crate::revisions::compare(&old, &now))
            {
                Ok(lines) => Some((n, lines)),
                Err(e) => {
                    self.status = tf!("Compare failed: {}", e);
                    None
                }
            };
        }
        if close {
            self.revisions_open = false;
            self.revision_diff = None;
        }
    }

    /// Runs a plugin in the background with the visible bodies as its input.
    fn run_plugin(&mut self, plugin: crate::plugins::Plugin) {
        let Some(python) = crate::plugins::python() else {
            self.status = tr("No Python found (set NURBIX_PYTHON)").into();
            return;
        };
        refresh_cache(&self.bodies, &mut self.cache);
        let input = crate::files::cad_file(&self.bodies, &self.cache, &self.pmi, "model", false)
            .map(|f| f.text)
            .unwrap_or_default();
        let work = std::env::temp_dir().join(format!(
            "nurbix-plugin-{}-{}",
            std::process::id(),
            self.next_rev
        ));
        let (tx, rx) = std::sync::mpsc::channel();
        let name = plugin.name.clone();
        std::thread::spawn(move || {
            let r = crate::plugins::run(&plugin, &work, &input, &python);
            let _ = tx.send((name, r));
        });
        self.plugin_job = Some(rx);
        self.status = tr("Running the plugin…").into();
    }

    /// Takes a finished plugin run: imports what it made, keeps what it printed.
    fn poll_plugin(&mut self, ctx: &egui::Context) {
        let Some(rx) = &self.plugin_job else { return };
        match rx.try_recv() {
            Ok((name, result)) => {
                self.plugin_job = None;
                match result {
                    Ok(run) => {
                        self.plugin_log = run.log.clone();
                        for p in &run.outputs {
                            self.import_path(p);
                        }
                        // the folder held a copy of the model
                        let _ = std::fs::remove_dir_all(&run.work);
                        self.status = if run.ok {
                            tf!("{}: done, {} files imported", name, run.outputs.len())
                        } else {
                            tf!("{} failed (see the plugin manager's log)", name)
                        };
                    }
                    Err(e) => self.status = tf!("{} failed: {}", name, e),
                }
            }
            Err(std::sync::mpsc::TryRecvError::Empty) => {
                ctx.request_repaint_after(std::time::Duration::from_millis(100));
            }
            Err(std::sync::mpsc::TryRecvError::Disconnected) => self.plugin_job = None,
        }
    }

    /// Plugins ▸ Plugin manager: the plugins found, switched on or off and run, and the last log.
    fn plugins_ui(&mut self, ctx: &egui::Context) {
        if !self.plugins_open {
            return;
        }
        let dir = crate::plugins::folder();
        let (found, bad) = dir
            .as_deref()
            .map(crate::plugins::discover)
            .unwrap_or_default();
        let (mut close, mut run, mut switch) = (false, None, None);
        let busy = self.plugin_job.is_some();
        crate::ui::task_window(ctx, tr("Plugin manager"))
            .collapsible(false)
            .resizable(true)
            .show(ctx, |ui| {
                ui.weak(tr(
                    "Python scripts run on their own: the visible bodies go in as NURBIX_INPUT \
                     (STEP), models left in NURBIX_OUTPUT are imported.",
                ));
                if let Some(d) = &dir {
                    ui.horizontal(|ui| {
                        ui.label(tf!("Folder: {}", d.display()));
                        if !d.exists() && ui.small_button(tr("Make it")).clicked() {
                            let _ = std::fs::create_dir_all(d);
                        }
                    });
                }
                if found.is_empty() {
                    ui.label(tr(
                        "No plugins: each is a folder with plugin.json and its script.",
                    ));
                }
                for (i, p) in found.iter().enumerate() {
                    ui.horizontal(|ui| {
                        let mut on = p.enabled;
                        if ui.checkbox(&mut on, &p.name).changed() {
                            switch = Some((i, on));
                        }
                        if ui
                            .add_enabled(!busy && p.enabled, egui::Button::new(tr("Run")))
                            .clicked()
                        {
                            run = Some(i);
                        }
                    });
                    if !p.description.is_empty() {
                        ui.weak(format!("    {}", p.description));
                    }
                }
                for b in &bad {
                    ui.colored_label(egui::Color32::LIGHT_RED, b);
                }
                if busy {
                    ui.horizontal(|ui| {
                        ui.spinner();
                        ui.label(tr("Running the plugin…"));
                    });
                }
                if !self.plugin_log.is_empty() {
                    ui.separator();
                    ui.strong(tr("Last run's output"));
                    egui::ScrollArea::vertical()
                        .max_height(200.0)
                        .show(ui, |ui| {
                            ui.monospace(&self.plugin_log);
                        });
                }
                close = ui.button(tr("Close")).clicked();
            });
        if let Some((i, on)) = switch {
            if let Err(e) = crate::plugins::set_enabled(&found[i], on) {
                self.status = tf!("Plugin not switched: {}", e);
            }
        }
        if let Some(i) = run {
            self.run_plugin(found[i].clone());
        }
        if close {
            self.plugins_open = false;
        }
    }

    fn open_project(&mut self) {
        if let Some(p) = rfd::FileDialog::new()
            .add_filter(tr("Nurbix project"), &["nbx"])
            .pick_file()
        {
            self.open_project_path(&p);
        }
    }

    fn import(&mut self) {
        let Some(path) = rfd::FileDialog::new()
            .add_filter(
                tr("CAD and mesh files"),
                &[
                    "step", "stp", "igs", "iges", "x_t", "xmt_txt", "x_b", "xmt_bin", "jt", "stl",
                    "obj", "3mf", "dxf", "dwg", "FCStd", "fcstd", "brep", "brp", "3dm",
                ],
            )
            .set_title(tr("Import"))
            .pick_file()
        else {
            return;
        };
        self.import_later(&path);
    }

    /// The window telling of an earlier session's crash report.
    fn crash_notice_ui(&mut self, ctx: &egui::Context) {
        let Some(path) = self.crash_notice.clone() else {
            return;
        };
        let mut close = false;
        egui::Window::new(tr("The last session ended with an error"))
            .collapsible(false)
            .resizable(false)
            .anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0])
            .show(ctx, |ui| {
                ui.label(tr("Nurbix closed because of an error last time. A report was written; sending it helps fix the problem. It holds the error, the version and system, and the last lines of the log; no models."));
                ui.add_space(4.0);
                ui.monospace(path.display().to_string());
                ui.add_space(6.0);
                ui.horizontal(|ui| {
                    if ui.button(tr("Show the report")).clicked() {
                        crate::crash::reveal(&path);
                    }
                    if ui.button(tr("Copy its path")).clicked() {
                        ui.ctx().copy_text(path.display().to_string());
                    }
                    if ui.button(tr("Close")).clicked() {
                        close = true;
                    }
                });
            });
        if close {
            crate::crash::mark_seen(&path);
            self.crash_notice = None;
        }
    }

    /// GitHub's answer about a newer release, when it has come.
    fn poll_update(&mut self) {
        let Some(rx) = &self.update_rx else { return };
        let Ok(found) = rx.try_recv() else { return };
        self.update_rx = None;
        match found {
            Some(r) => {
                crate::update::remember(&r);
                self.update_note = Some(tf!("Version {} is out", r.version));
                self.update = Some(r);
            }
            None => {
                self.update_note = Some(tf!(
                    "No newer version found (this is {})",
                    env!("CARGO_PKG_VERSION")
                ))
            }
        }
    }

    /// Files dropped on the window: a project is opened, anything else imported.
    fn take_dropped_files(&mut self, ctx: &egui::Context) {
        let paths: Vec<PathBuf> = ctx.input(|i| {
            i.raw
                .dropped_files
                .iter()
                .map(|f| f.path().to_path_buf())
                .filter(|p| !p.as_os_str().is_empty())
                .collect()
        });
        for p in paths {
            if p.extension().is_some_and(|e| e.eq_ignore_ascii_case("nbx")) {
                self.open_project_path(&p);
            } else {
                self.import_later(&p);
            }
        }
    }

    pub fn import_path(&mut self, path: &std::path::Path) {
        if path
            .extension()
            .is_some_and(|e| e.eq_ignore_ascii_case("dxf") || e.eq_ignore_ascii_case("dwg"))
        {
            self.import_dxf_sketch(path);
            return;
        }
        let read = crate::files::import_file(path);
        self.take_imported(path, read);
    }

    /// Read `path` in the background, the interface going on meanwhile, its bodies added when
    /// it is read (a sketch from a drawing is read at once).
    pub fn import_later(&mut self, path: &std::path::Path) {
        if path
            .extension()
            .is_some_and(|e| e.eq_ignore_ascii_case("dxf") || e.eq_ignore_ascii_case("dwg"))
        {
            self.import_dxf_sketch(path);
            return;
        }
        let (tx, rx) = std::sync::mpsc::channel();
        let owned = path.to_path_buf();
        std::thread::spawn(move || {
            let _ = tx.send(crate::files::import_file(&owned));
        });
        self.imports.push((path.to_path_buf(), rx));
        self.status = tf!(
            "Reading {}…",
            path.file_name()
                .map_or(String::new(), |n| n.to_string_lossy().into_owned())
        );
    }

    /// The files read in the background, taken in the order they were asked for.
    fn poll_imports(&mut self, ctx: &egui::Context) {
        while let Some((_, rx)) = self.imports.first() {
            let read = match rx.try_recv() {
                Ok(read) => read,
                Err(std::sync::mpsc::TryRecvError::Empty) => {
                    ctx.request_repaint_after(std::time::Duration::from_millis(60));
                    return;
                }
                Err(std::sync::mpsc::TryRecvError::Disconnected) => {
                    Err(tr("the reading stopped").to_string())
                }
            };
            let (path, _) = self.imports.remove(0);
            self.take_imported(&path, read);
        }
    }

    /// Add the bodies read from `path` (an undo step), or tell why it could not be read.
    fn take_imported(
        &mut self,
        path: &std::path::Path,
        read: Result<crate::files::Imported, String>,
    ) {
        let before = self.bodies.clone();
        let mesh = path.extension().is_some_and(|e| {
            let e = e.to_string_lossy().to_ascii_lowercase();
            e == "stl" || e == "obj"
        });
        let result = read.map(|imported| {
            // (pushed as they are: named from the file, not numbered as made ones are)
            self.bodies.reserve(imported.bodies.len());
            for nb in imported.bodies {
                let id = self.next_id;
                self.next_id += 1;
                let rev = self.rev();
                self.bodies.push(Body {
                    id,
                    name: nb.name,
                    geom: nb.geom,
                    xf: nb.xf,
                    rot: [0.0; 3],
                    pos: [0.0; 3],
                    color: nb.color.unwrap_or(PALETTE[(id as usize) % PALETTE.len()]),
                    density: 1.0,
                    mates: Vec::new(),
                    visible: true,
                    rev,
                    tail: Default::default(),
                });
                if let Some(p) = nb.pmi {
                    self.pmi.insert(id, p);
                }
                self.selected = Some(id);
                self.upload_pending = true;
            }
            // a mesh stays picked; a file of parts leaves nothing picked
            if !mesh {
                self.selected = None;
            }
            imported.summary
        });
        match result {
            Ok(msg) => {
                self.push_undo(before);
                self.upload_pending = true;
                self.fit_pending = true;
                self.status = msg;
            }
            Err(e) => self.status = tf!("Import failed: {}", e),
        }
    }

    /// STEP (AP214; AP242 with the bodies' graphical PMI) or, with `iges`, IGES 5.3 of the
    /// visible bodies.
    fn export_cad(&mut self, iges: bool) {
        let (name, exts, file) = if iges {
            ("IGES", &["igs", "iges"][..], "model.igs")
        } else {
            ("STEP", &["step", "stp"][..], "model.step")
        };
        let Some(path) = rfd::FileDialog::new()
            .add_filter(name, exts)
            .set_file_name(file)
            .save_file()
        else {
            return;
        };
        self.export_cad_to(&path, iges);
    }

    /// [`Self::export_cad`] to `path`.
    fn export_cad_to(&mut self, path: &std::path::Path, iges: bool) {
        refresh_cache(&self.bodies, &mut self.cache);
        let stem = path
            .file_stem()
            .map(|s| s.to_string_lossy().into_owned())
            .unwrap_or_else(|| "model".into());
        let Some(file) = crate::files::cad_file(&self.bodies, &self.cache, &self.pmi, &stem, iges)
        else {
            self.status = tr("Nothing to export").into();
            return;
        };
        self.status = match std::fs::write(path, &file.text) {
            Ok(()) => file.written(path),
            Err(e) => tf!("Export failed: {}", e),
        };
    }

    /// Each visible body as its own named, coloured 3MF object.
    fn export_3mf(&mut self) {
        refresh_cache(&self.bodies, &mut self.cache);
        let objects = crate::files::export_objects(&self.bodies, &self.cache);
        if objects.is_empty() {
            self.status = tr("Nothing to export").into();
            return;
        }
        let Some(path) = rfd::FileDialog::new()
            .add_filter("3MF", &["3mf"])
            .set_file_name("model.3mf")
            .save_file()
        else {
            return;
        };
        let tris: usize = objects.iter().map(|o| o.mesh.triangles.len()).sum();
        self.status = match std::fs::write(&path, nurbix_mesh::threemf::write_3mf(&objects)) {
            Ok(()) => tf!(
                "Exported {} ({} bodies, {} triangles)",
                path.display(),
                objects.len(),
                tris
            ),
            Err(e) => tf!("Export failed: {}", e),
        };
    }

    fn export(&mut self, obj: bool) {
        refresh_cache(&self.bodies, &mut self.cache);
        let Some((bytes, tris)) = crate::files::mesh_file(&self.bodies, &self.cache, obj) else {
            self.status = tr("Nothing to export").into();
            return;
        };
        let (ext, name) = if obj { ("obj", "OBJ") } else { ("stl", "STL") };
        let Some(path) = rfd::FileDialog::new()
            .add_filter(name, &[ext])
            .set_file_name(format!("model.{ext}"))
            .save_file()
        else {
            return;
        };
        self.status = match std::fs::write(&path, bytes) {
            Ok(()) => tf!("Exported {} ({} triangles)", path.display(), tris),
            Err(e) => tf!("Export failed: {}", e),
        };
    }

    /// The visible bodies as one glTF 2.0 binary file (web viewers, presentations).
    fn export_glb(&mut self) {
        refresh_cache(&self.bodies, &mut self.cache);
        let Some((bytes, n)) = crate::files::glb_file(&self.bodies, &self.cache) else {
            self.status = tr("Nothing to export").into();
            return;
        };
        let Some(path) = rfd::FileDialog::new()
            .add_filter(tr("glTF binary"), &["glb"])
            .set_file_name("model.glb")
            .save_file()
        else {
            return;
        };
        self.status = match std::fs::write(&path, bytes) {
            Ok(()) => tf!("Exported {} ({} bodies)", path.display(), n),
            Err(e) => tf!("Export failed: {}", e),
        };
    }

    /// The visible bodies as a 3D PDF: the current view is its first view, and a rendered
    /// picture of it stands in where a reader does not show 3D.
    fn export_pdf3d(&mut self) {
        refresh_cache(&self.bodies, &mut self.cache);
        let any = self.bodies.iter().filter(|b| b.visible).any(|b| {
            self.cache
                .get(b.id)
                .is_some_and(|c| !c.mesh.triangles.is_empty())
        });
        if !any {
            self.status = tr("Nothing to export").into();
            return;
        }
        let Some(path) = rfd::FileDialog::new()
            .add_filter("PDF", &["pdf"])
            .set_file_name("model.pdf")
            .save_file()
        else {
            return;
        };
        let title = path
            .file_stem()
            .map(|s| s.to_string_lossy().into_owned())
            .unwrap_or_default();
        let Some((bytes, n)) = self.pdf3d_of_view(&title) else {
            self.status = tr("Nothing to export").into();
            return;
        };
        self.status = match std::fs::write(&path, bytes) {
            Ok(()) => tf!("Exported {} ({} bodies)", path.display(), n),
            Err(e) => tf!("Export failed: {}", e),
        };
    }

    /// The 3D PDF of the visible bodies from the current view (its poster at the render
    /// size, at most 16 samples).
    fn pdf3d_of_view(&mut self, title: &str) -> Option<(Vec<u8>, usize)> {
        refresh_cache(&self.bodies, &mut self.cache);
        let mut settings = self.render.settings();
        settings.samples = settings.samples.min(16);
        let view = self.render_view();
        crate::files::pdf3d_file(&self.bodies, &self.cache, Some(view), &settings, title)
    }

    fn menu_bar(&mut self, ui: &mut egui::Ui) {
        egui::MenuBar::new().ui(ui, |ui| {
            ui.menu_button(tr("File"), |ui| {
                if ui.button(tr("Open project…  Ctrl+O")).clicked() {
                    ui.close();
                    self.open_project();
                }
                ui.menu_button(tr("Open sample"), |ui| {
                    for (k, &(name, what, _)) in samples::SAMPLES.iter().enumerate() {
                        if ui.button(tr(name)).on_hover_text(tr(what)).clicked() {
                            ui.close();
                            self.open_sample(k);
                        }
                    }
                });
                let recent = crate::prefs::recent();
                ui.add_enabled_ui(!recent.is_empty(), |ui| {
                    ui.menu_button(tr("Open recent"), |ui| {
                        for p in recent {
                            let name = p.file_name().map_or_else(
                                || p.display().to_string(),
                                |n| n.to_string_lossy().into_owned(),
                            );
                            let r = ui.button(name).on_hover_text(p.display().to_string());
                            if r.clicked() {
                                ui.close();
                                self.open_project_path(&p);
                            }
                        }
                    });
                });
                if ui.button(tr("Save  Ctrl+S")).clicked() {
                    ui.close();
                    self.save();
                }
                if ui.button(tr("Save as…")).clicked() {
                    ui.close();
                    self.save_as();
                }
                if ui.button(tr("Revisions…")).clicked() {
                    ui.close();
                    self.revisions_open = true;
                }
                ui.separator();
                if ui.button(tr("New")).clicked() {
                    let before = self.bodies.clone();
                    self.bodies.clear();
                    self.selected = None;
                    self.upload_pending = true;
                    self.push_undo(before);
                    ui.close();
                }
                if ui.button(tr("Import STEP / IGES / Parasolid / JT / STL / OBJ / 3MF / DXF / DWG…")).clicked() {
                    ui.close();
                    self.import();
                }
                ui.separator();
                if ui.button(tr("Export STEP…")).clicked() {
                    ui.close();
                    self.export_cad(false);
                }
                if ui.button(tr("Export IGES…")).clicked() {
                    ui.close();
                    self.export_cad(true);
                }
                if ui.button(tr("Export STL…")).clicked() {
                    ui.close();
                    self.export(false);
                }
                if ui.button(tr("Export OBJ…")).clicked() {
                    ui.close();
                    self.export(true);
                }
                if ui.button(tr("Export 3MF…")).clicked() {
                    ui.close();
                    self.export_3mf();
                }
                if ui.button(tr("Export glTF (.glb)…")).clicked() {
                    ui.close();
                    self.export_glb();
                }
                if ui.button(tr("Export 3D PDF…")).clicked() {
                    ui.close();
                    self.export_pdf3d();
                }
                ui.separator();
                if ui.button(tr("Export drawing (PDF / SVG / DXF)…")).clicked() {
                    ui.close();
                    self.drawing_open = true;
                }
            });
            ui.menu_button(tr("Edit"), |ui| {
                if ui
                    .add_enabled(!self.undo.is_empty(), egui::Button::new(tr("Undo  Ctrl+Z")))
                    .clicked()
                {
                    self.do_undo();
                    ui.close();
                }
                if ui
                    .add_enabled(
                        !self.redo.is_empty(),
                        egui::Button::new(tr("Redo  Ctrl+Shift+Z")),
                    )
                    .clicked()
                {
                    self.do_redo();
                    ui.close();
                }
                if ui
                    .add_enabled(
                        self.selected.is_some(),
                        egui::Button::new(tr("Duplicate  Ctrl+D")),
                    )
                    .clicked()
                {
                    self.duplicate_selected();
                    ui.close();
                }
                if ui
                    .add_enabled(self.selected.is_some(), egui::Button::new(tr("Delete  Del")))
                    .clicked()
                {
                    self.delete_selected();
                    ui.close();
                }
                ui.separator();
                if ui.button(tr("Parameters…")).clicked() {
                    self.params_open = true;
                    ui.close();
                }
            });
            ui.menu_button(tr("Create"), |ui| {
                let items: [(&str, Geometry); 5] = [
                    (
                        "Box",
                        Geometry::Box {
                            sx: 2.0,
                            sy: 2.0,
                            sz: 2.0,
                        },
                    ),
                    ("Cylinder", Geometry::Cylinder { r: 1.0, h: 2.0 }),
                    ("Sphere", Geometry::Sphere { r: 1.0 }),
                    ("Cone", Geometry::Cone { r: 1.0, h: 2.0 }),
                    (
                        "Torus",
                        Geometry::Torus {
                            major: 2.0,
                            minor: 0.5,
                        },
                    ),
                ];
                for (label, g) in items {
                    if ui.button(tr(label)).clicked() {
                        let before = self.bodies.clone();
                        self.add(g, [0.0; 3]);
                        self.push_undo(before);
                        ui.close();
                    }
                }
                if ui
                    .button(tr("Relief from image…"))
                    .on_hover_text(tr(
                        "a grey picture or a table of numbers made a solid: a height map, or a lithophane",
                    ))
                    .clicked()
                {
                    self.relief.open = true;
                    ui.close();
                }
                ui.separator();
                self.surface_menu(ui);
                ui.menu_button(tr("Sketch on plane"), |ui| {
                    let mut planes: Vec<(String, SketchPlane)> = SketchPlane::ALL
                        .iter()
                        .map(|p| (p.label().to_string(), *p))
                        .collect();
                    planes.extend(self.settings.references.iter().filter_map(|r| {
                        r.kind.sketch_plane().map(|p| (r.name.clone(), p))
                    }));
                    for (label, plane) in planes {
                        if ui.button(tr(&label)).clicked() {
                            self.sketch = Some(SketchSession::new(SketchData::new(plane), None, SketchOp::Extrude { depth: 5.0 }));
                            self.status = tr("Sketch: draw with Line / Rectangle / Circle, add constraints, then Finish").into();
                            ui.close();
                        }
                    }
                });
                if ui.button(tr("Reference geometry…")).clicked() {
                    self.open_references();
                    ui.close();
                }
                if ui
                    .button(tr("Standard part…"))
                    .on_hover_text(
                        tr("an ISO bolt, socket screw, nut or washer; pick a hole's wall (F2) to \
                         seat it in that hole and the ones like it"),
                    )
                    .clicked()
                {
                    self.open_standard_part();
                    ui.close();
                }
                if ui
                    .button(tr("Sheet metal"))
                    .on_hover_text(tr(
                        "a flat base with flanges bent from its edges; sizes, bends and the flat pattern in Properties",
                    ))
                    .clicked()
                {
                    let before = self.bodies.clone();
                    self.add(
                        Geometry::SheetMetal(nurbix_brep::sheet::SheetMetal::default()),
                        [0.0; 3],
                    );
                    self.push_undo(before);
                    ui.close();
                }
                let sketch_selected = self.selected.is_some_and(|id| {
                    self.bodies
                        .iter()
                        .any(|b| b.id == id && matches!(b.geom, Geometry::Sketch { .. }))
                });
                if ui
                    .add_enabled(sketch_selected, egui::Button::new(tr("Sheet metal from sketch")))
                    .on_hover_text(tr(
                        "sheet metal whose base is the selected sketch's outline (lines, arcs, holes), on its plane; flanges go on its straight edges",
                    ))
                    .clicked()
                {
                    self.sheet_from_sketch();
                    ui.close();
                }
            });
            ui.menu_button(tr("Modify"), |ui| {
                if ui
                    .add_enabled(self.selected.is_some(), egui::Button::new(tr("Pattern…")))
                    .on_hover_text(tr("copies of the whole selected body, as new bodies"))
                    .clicked()
                {
                    self.pattern = Some(PatternDialog::default());
                    ui.close();
                }
                if ui
                    .add_enabled(self.selected.is_some(), egui::Button::new(tr("Feature pattern…")))
                    .on_hover_text(
                        tr("a cut, boss or hole of the selected body repeated in a row, a grid or \
                         a circle, or mirrored, as one step of its history"),
                    )
                    .clicked()
                {
                    self.open_feature_pattern();
                    ui.close();
                }
                if ui
                    .add_enabled(self.selected.is_some(), egui::Button::new(tr("Shell…")))
                    .on_disabled_hover_text(
                        tr("Select a solid with planar faces (optionally pick a face with F2 to open)"),
                    )
                    .clicked()
                {
                    self.shell_dialog = Some(1.0);
                    ui.close();
                }
                let can_round = self.selected_edge.is_some();
                if ui
                    .add_enabled(can_round, egui::Button::new(tr("Fillet edge…")))
                    .on_disabled_hover_text(tr("Enable View > Select edges and click an edge"))
                    .clicked()
                {
                    self.round = Some((false, 1.0));
                    ui.close();
                }
                if ui
                    .add_enabled(can_round, egui::Button::new(tr("Chamfer edge…")))
                    .clicked()
                {
                    self.round = Some((true, 1.0));
                    ui.close();
                }
                if ui
                    .add_enabled(can_round, egui::Button::new(tr("Thread")))
                    .on_hover_text(tr(
                        "a modelled ISO metric thread cut from the picked circular edge into its shaft (at the major diameter) or hole (at the tap drill); size and length in Properties",
                    ))
                    .clicked()
                {
                    self.apply_thread();
                    ui.close();
                }
                if ui
                    .add_enabled(
                        self.selected_corner.is_some(),
                        egui::Button::new(tr("Round corner…")),
                    )
                    .on_disabled_hover_text(
                        tr("Select edges, then click an edge close to the corner you want"),
                    )
                    .clicked()
                {
                    self.round_corner = true;
                    self.round = Some((false, 1.0));
                    ui.close();
                }
                ui.separator();
                let face_ok = self.selected_face.and_then(|(id, f)| {
                    let b = self.bodies.iter().find(|b| b.id == id)?;
                    face_plane(b, self.cache.get(id)?, f)
                });
                if ui
                    .add_enabled(
                        face_ok.is_some(),
                        egui::Button::new(tr("Sketch on face (cut)…")),
                    )
                    .on_disabled_hover_text(tr("View > Select faces, then click a planar face"))
                    .clicked()
                {
                    if let (Some(plane), Some((id, _))) = (face_ok, self.selected_face) {
                        self.sketch = Some(
                            SketchSession::new(
                                SketchData::new(plane),
                                None,
                                SketchOp::Extrude { depth: -5.0 },
                            )
                            .on_target(id, Join::Cut),
                        );
                        self.status =
                            tr("Sketch on face: draw a closed profile, pick Cut or Boss, then Finish")
                                .into();
                    }
                    ui.close();
                }
                if ui
                    .add_enabled(
                        face_ok.is_some(),
                        egui::Button::new(tr("Sketch on face (boss)…")),
                    )
                    .clicked()
                {
                    if let (Some(plane), Some((id, _))) = (face_ok, self.selected_face) {
                        self.sketch = Some(
                            SketchSession::new(
                                SketchData::new(plane),
                                None,
                                SketchOp::Extrude { depth: 5.0 },
                            )
                            .on_target(id, Join::Boss),
                        );
                    }
                    ui.close();
                }
                if ui
                    .add_enabled(face_ok.is_some(), egui::Button::new(tr("Hole…")))
                    .on_hover_text(
                        tr("a simple, counterbored, countersunk or tapped ISO metric hole into the \
                         selected planar face"),
                    )
                    .on_disabled_hover_text(tr("View > Select faces, then click a planar face"))
                    .clicked()
                {
                    self.open_hole();
                    ui.close();
                }
                ui.separator();
                let face_geom = |plane: Option<SketchPlane>| match plane {
                    Some(SketchPlane::Custom { origin, normal, .. }) => Some((
                        nurbix_nurbs::Vec3::new(origin[0], origin[1], origin[2]),
                        nurbix_nurbs::Vec3::new(normal[0], normal[1], normal[2]),
                    )),
                    _ => None,
                };
                if ui
                    .add_enabled(face_ok.is_some(), egui::Button::new(tr("Mate: use face as anchor")))
                    .on_hover_text(tr("remember the selected planar face; other bodies can be put on it"))
                    .on_disabled_hover_text(tr("View > Select faces, then click a planar face"))
                    .clicked()
                {
                    self.mate_anchor = self
                        .selected_face
                        .zip(face_geom(face_ok))
                        .map(|((id, _), (o, n))| (id, o, n));
                    self.status = tr("Mate anchor set: select a face of another body, then Mate: put on anchor").into();
                    ui.close();
                }
                let can_mate = face_ok.is_some()
                    && self
                        .mate_anchor
                        .zip(self.selected_face)
                        .is_some_and(|((a, _, _), (id, _))| a != id);
                if ui
                    .add_enabled(can_mate, egui::Button::new(tr("Mate: put selected face on anchor")))
                    .on_hover_text(tr("moves the selected face's body so its face touches the anchor face"))
                    .on_disabled_hover_text(tr("set an anchor on one body, then select a planar face of another"))
                    .clicked()
                {
                    if let (Some((o, n)), Some((anchor, to_o, to_n)), Some((id, _))) =
                        (face_geom(face_ok), self.mate_anchor, self.selected_face)
                    {
                        let before = self.bodies.clone();
                        let other = self.bodies.iter().find(|b| b.id == anchor).cloned();
                        if let (Some(i), Some(other)) =
                            (self.bodies.iter().position(|b| b.id == id), other)
                        {
                            let mate = self.bodies[i].mate_to(
                                MateKind::Face,
                                (o, n),
                                &other,
                                (to_o, to_n),
                            );
                            let placed = self.bodies[i].mated_to(o, n, to_o, to_n);
                            let mut mate = mate;
                            // alone, the face goes onto the anchor's and keeps its turn there
                            if !self.bodies[i].has_mates() {
                                mate.twist = Some(mate.twist_of(&placed, &other));
                            }
                            self.give_mate(i, mate, Some(placed));
                            self.push_undo(before);
                            self.upload_pending = true;
                            self.status = tr("Faces mated").into();
                        }
                    }
                    ui.close();
                }
                if ui
                    .add_enabled(can_mate, egui::Button::new(tr("Mate: set angle to anchor face")))
                    .on_hover_text(tr("keeps the angle between the two faces' normals (edit it in Properties); position stays"))
                    .on_disabled_hover_text(tr("set an anchor on one body, then select a planar face of another"))
                    .clicked()
                {
                    if let (Some((o, n)), Some((anchor, to_o, to_n)), Some((id, _))) =
                        (face_geom(face_ok), self.mate_anchor, self.selected_face)
                    {
                        let before = self.bodies.clone();
                        let other = self.bodies.iter().find(|b| b.id == anchor).cloned();
                        if let (Some(i), Some(other)) =
                            (self.bodies.iter().position(|b| b.id == id), other)
                        {
                            let mut mate = self.bodies[i].mate_to(
                                MateKind::Angle,
                                (o, n),
                                &other,
                                (to_o, to_n),
                            );
                            let cos = n.dot(to_n) / (n.length() * to_n.length()).max(1e-300);
                            mate.gap = cos.clamp(-1.0, 1.0).acos().to_degrees().round();
                            self.give_mate(i, mate, None);
                            self.push_undo(before);
                            self.upload_pending = true;
                            self.status = tr("Angle mate set (edit the angle in Properties)").into();
                        }
                    }
                    ui.close();
                }
                let axis_ok = self.selected_face.and_then(|(id, f)| {
                    let b = self.bodies.iter().find(|b| b.id == id)?;
                    face_axis(b, self.cache.get(id)?, f)
                });
                if ui
                    .add_enabled(axis_ok.is_some(), egui::Button::new(tr("Mate: use axis as anchor")))
                    .on_hover_text(tr("remember the axis of the selected cylindrical / conical face"))
                    .on_disabled_hover_text(tr("View > Select faces, then click a cylinder or cone"))
                    .clicked()
                {
                    self.axis_anchor = self
                        .selected_face
                        .zip(axis_ok)
                        .map(|((id, _), (p, d))| (id, p, d));
                    self.axis_anchor_radius = self.selected_face.and_then(|(id, f)| {
                        let b = self.bodies.iter().find(|b| b.id == id)?;
                        crate::model::face_radius(b, self.cache.get(id)?, f)
                    });
                    self.status = tr("Axis anchor set: select a cylinder of another body, then Mate: align axis").into();
                    ui.close();
                }
                let can_align = axis_ok.is_some()
                    && self
                        .axis_anchor
                        .zip(self.selected_face)
                        .is_some_and(|((a, _, _), (id, _))| a != id);
                if ui
                    .add_enabled(can_align, egui::Button::new(tr("Mate: align axis to anchor")))
                    .on_hover_text(tr("moves the selected face's body so its axis lies on the anchor axis"))
                    .on_disabled_hover_text(tr("set an axis anchor on one body, then select a cylinder of another"))
                    .clicked()
                {
                    if let (Some((p, d)), Some((anchor, to_p, to_d)), Some((id, _))) =
                        (axis_ok, self.axis_anchor, self.selected_face)
                    {
                        let before = self.bodies.clone();
                        let other = self.bodies.iter().find(|b| b.id == anchor).cloned();
                        if let (Some(i), Some(other)) =
                            (self.bodies.iter().position(|b| b.id == id), other)
                        {
                            let mate = self.bodies[i].mate_to(
                                MateKind::Axis,
                                (p, d),
                                &other,
                                (to_p, to_d),
                            );
                            let placed = self.bodies[i].aligned_axis(p, d, to_p, to_d, Vec3::ZERO);
                            self.give_mate(i, mate, Some(placed));
                            self.push_undo(before);
                            self.upload_pending = true;
                            self.status = tr("Axes aligned").into();
                        }
                    }
                    ui.close();
                }
                if ui
                    .add_enabled(can_align, egui::Button::new(tr("Mate: slide along anchor axis")))
                    .on_hover_text(tr("puts the selected cylinder's axis on the anchor axis and holds its turn: the body only slides along the axis (Slide in Properties)"))
                    .on_disabled_hover_text(tr("set an axis anchor on one body, then select a cylinder of another"))
                    .clicked()
                {
                    if let (Some((p, d)), Some((anchor, to_p, to_d)), Some((id, _))) =
                        (axis_ok, self.axis_anchor, self.selected_face)
                    {
                        let before = self.bodies.clone();
                        let other = self.bodies.iter().find(|b| b.id == anchor).cloned();
                        if let (Some(i), Some(other)) =
                            (self.bodies.iter().position(|b| b.id == id), other)
                        {
                            let slid = slider_mated(&self.bodies[i], (p, d), &other, (to_p, to_d));
                            if let Some(mate) = slid.mates.first().cloned() {
                                self.give_mate(i, mate, Some(slid));
                            }
                            self.push_undo(before);
                            self.upload_pending = true;
                            self.status = tr("Slider set: edit Slide in Properties").into();
                        }
                    }
                    ui.close();
                }
                if ui
                    .add_enabled(can_align, egui::Button::new(tr("Mate: hinge on anchor axis")))
                    .on_hover_text(tr("puts the selected cylinder's axis on the anchor axis and holds its place along it: the body only turns about the axis (Turn in Properties, all the way round; couple it to gears, a belt, a rack or a screw)"))
                    .on_disabled_hover_text(tr("set an axis anchor on one body, then select a cylinder of another"))
                    .clicked()
                {
                    if let (Some((p, d)), Some((anchor, to_p, to_d)), Some((id, _))) =
                        (axis_ok, self.axis_anchor, self.selected_face)
                    {
                        let before = self.bodies.clone();
                        let other = self.bodies.iter().find(|b| b.id == anchor).cloned();
                        if let (Some(i), Some(other)) =
                            (self.bodies.iter().position(|b| b.id == id), other)
                        {
                            let hinged = hinge_mated(&self.bodies[i], (p, d), &other, (to_p, to_d));
                            if let Some(mate) = hinged.mates.first().cloned() {
                                self.give_mate(i, mate, Some(hinged));
                            }
                            self.push_undo(before);
                            self.upload_pending = true;
                            self.status = tr("Hinge set: edit Turn in Properties").into();
                        }
                    }
                    ui.close();
                }
                // ball joints: a sphere's centre on another sphere's
                let centre_ok = self.selected_face.and_then(|(id, f)| {
                    let b = self.bodies.iter().find(|b| b.id == id)?;
                    face_centre(b, self.cache.get(id)?, f)
                });
                if ui
                    .add_enabled(centre_ok.is_some(), egui::Button::new(tr("Mate: use sphere centre as anchor")))
                    .on_hover_text(tr("remember the centre of the selected spherical face (a ball joint's socket)"))
                    .on_disabled_hover_text(tr("View > Select faces, then click a sphere"))
                    .clicked()
                {
                    self.ball_anchor = self.selected_face.zip(centre_ok).map(|((id, _), c)| (id, c));
                    self.status = tr("Ball anchor set: select a sphere of another body, then Mate: ball joint").into();
                    ui.close();
                }
                let can_ball = centre_ok.is_some()
                    && self
                        .ball_anchor
                        .zip(self.selected_face)
                        .is_some_and(|((a, _), (id, _))| a != id);
                if ui
                    .add_enabled(can_ball, egui::Button::new(tr("Mate: ball joint on anchor")))
                    .on_hover_text(tr("the selected sphere's centre held on the anchor's: the body turns freely about it"))
                    .on_disabled_hover_text(tr("set a sphere anchor on one body, then select a sphere of another"))
                    .clicked()
                {
                    if let (Some(c), Some((anchor, to)), Some((id, _))) =
                        (centre_ok, self.ball_anchor, self.selected_face)
                    {
                        let before = self.bodies.clone();
                        let other = self.bodies.iter().find(|b| b.id == anchor).cloned();
                        if let (Some(i), Some(other)) =
                            (self.bodies.iter().position(|b| b.id == id), other)
                        {
                            let held = ball_mated(&self.bodies[i], c, &other, to);
                            if let Some(mate) = held.mates.first().cloned() {
                                self.give_mate(i, mate, Some(held));
                            }
                            self.push_undo(before);
                            self.upload_pending = true;
                            self.status = tr("Ball joint set").into();
                        }
                    }
                    ui.close();
                }
                // the mates that hold less: several of them place a body together
                for (label, kind, tip) in [
                    (
                        "Mate: flush with anchor face",
                        MateKind::Flush,
                        "the selected face goes into the anchor face's plane, both facing the same way (an offset in Properties)",
                    ),
                    (
                        "Mate: parallel to anchor face",
                        MateKind::Parallel,
                        "the selected face is kept parallel to the anchor face; the body stays free to move",
                    ),
                    (
                        "Mate: perpendicular to anchor face",
                        MateKind::Perpendicular,
                        "the selected face is kept square to the anchor face; the body stays free to move",
                    ),
                ] {
                    if ui
                        .add_enabled(can_mate, egui::Button::new(tr(label)))
                        .on_hover_text(tr(tip))
                        .on_disabled_hover_text(tr("set an anchor on one body, then select a planar face of another"))
                        .clicked()
                    {
                        if let (Some((o, n)), Some((anchor, to_o, to_n)), Some((id, _))) =
                            (face_geom(face_ok), self.mate_anchor, self.selected_face)
                        {
                            let before = self.bodies.clone();
                            let other = self.bodies.iter().find(|b| b.id == anchor).cloned();
                            if let (Some(i), Some(other)) =
                                (self.bodies.iter().position(|b| b.id == id), other)
                            {
                                let mate =
                                    self.bodies[i].mate_to(kind, (o, n), &other, (to_o, to_n));
                                self.give_mate(i, mate, None);
                                self.push_undo(before);
                                self.upload_pending = true;
                                self.status = tr("Mate added").into();
                            }
                        }
                        ui.close();
                    }
                }
                // tangent: a cylinder on the anchor face, or a face on the anchor cylinder
                let own_radius = self.selected_face.and_then(|(id, f)| {
                    let b = self.bodies.iter().find(|b| b.id == id)?;
                    crate::model::face_radius(b, self.cache.get(id)?, f)
                });
                let on_plane = axis_ok
                    .zip(own_radius)
                    .zip(self.mate_anchor)
                    .zip(self.selected_face)
                    .filter(|((_, (a, _, _)), (id, _))| a != id)
                    .map(|((((p, d), r), (a, to_o, to_n)), (id, _))| {
                        (id, MateKind::Tangent, (p, d), a, (to_o, to_n), r)
                    });
                let on_cylinder = face_geom(face_ok)
                    .zip(self.axis_anchor)
                    .zip(self.axis_anchor_radius)
                    .zip(self.selected_face)
                    .filter(|(((_, (a, _, _)), _), (id, _))| a != id)
                    .map(|((((o, n), (a, to_p, to_d)), r), (id, _))| {
                        (id, MateKind::TangentPlane, (o, n), a, (to_p, to_d), r)
                    });
                let tangent = on_plane.or(on_cylinder);
                if ui
                    .add_enabled(tangent.is_some(), egui::Button::new(tr("Mate: tangent to anchor")))
                    .on_hover_text(tr("the selected cylinder lies on the anchor face, or the selected face on the anchor cylinder"))
                    .on_disabled_hover_text(tr("a cylinder with a face anchor on another body, or a planar face with an axis anchor"))
                    .clicked()
                {
                    if let Some((id, kind, own, anchor, to, radius)) = tangent {
                        let before = self.bodies.clone();
                        let other = self.bodies.iter().find(|b| b.id == anchor).cloned();
                        if let (Some(i), Some(other)) =
                            (self.bodies.iter().position(|b| b.id == id), other)
                        {
                            let mut mate = self.bodies[i].mate_to(kind, own, &other, to);
                            mate.gap = radius;
                            self.give_mate(i, mate, None);
                            self.push_undo(before);
                            self.upload_pending = true;
                            self.status = tr("Mate added").into();
                        }
                    }
                    ui.close();
                }
                // direct edits of the face picked
                let picked = self.selected_face.is_some();
                for (label, tip, what) in [
                    (
                        "Move face…",
                        "the picked face moved along its direction or by a vector: the faces round it follow; a hole is resized or moved",
                        0,
                    ),
                    (
                        "Draft faces…",
                        "planar faces tilted about a neutral plane so the part releases along a pull direction",
                        1,
                    ),
                    (
                        "Delete face",
                        "the hole, pocket, boss, chamfer or round the picked face belongs to taken away",
                        2,
                    ),
                ] {
                    if ui
                        .add_enabled(picked, egui::Button::new(tr(label)))
                        .on_hover_text(tr(tip))
                        .on_disabled_hover_text(tr("View > Select faces, then click a face"))
                        .clicked()
                    {
                        match what {
                            0 => self.open_face_tool(faces::FaceToolKind::Move),
                            1 => self.open_face_tool(faces::FaceToolKind::Draft),
                            _ => self.delete_picked_face(),
                        }
                        ui.close();
                    }
                }
                if ui
                    .add_enabled(picked, egui::Button::new(tr("Boss…")))
                    .on_hover_text(tr("a screw boss standing on the picked face: a post with a hole and ribs, its draft"))
                    .clicked()
                {
                    self.open_boss();
                    ui.close();
                }
                if ui
                    .add_enabled(picked, egui::Button::new(tr("Lip / groove…")))
                    .on_hover_text(tr("a lip raised from, or a groove cut into, the picked rim of a shelled body"))
                    .clicked()
                {
                    self.open_lip();
                    ui.close();
                }
                ui.separator();
                let has_mate = self
                    .selected
                    .and_then(|id| self.bodies.iter().find(|b| b.id == id))
                    .is_some_and(|b| b.has_mates());
                if ui
                    .add_enabled(has_mate, egui::Button::new(tr("Mate: release selected body")))
                    .on_hover_text(tr("the body stops following the face / axis it was mated to"))
                    .clicked()
                {
                    let before = self.bodies.clone();
                    if let Some(b) = self
                        .bodies
                        .iter_mut()
                        .find(|b| Some(b.id) == self.selected)
                    {
                        b.mates.clear();
                    }
                    self.push_undo(before);
                    self.status = tr("Mate released").into();
                    ui.close();
                }
                ui.separator();
                ui.menu_button(tr("Mirror copy"), |ui| {
                    for (label, n) in [
                        ("across YZ (flip X)", [1.0, 0.0, 0.0]),
                        ("across XZ (flip Y)", [0.0, 1.0, 0.0]),
                        ("across XY (flip Z)", [0.0, 0.0, 1.0]),
                    ] {
                        if ui
                            .add_enabled(self.selected.is_some(), egui::Button::new(label))
                            .clicked()
                        {
                            self.mirror_selected(n);
                            ui.close();
                        }
                    }
                });
                if ui.button(tr("Boolean…")).clicked() {
                    self.bool_dialog = Some((self.selected, None, BoolOp::Subtract));
                    ui.close();
                }
                if ui
                    .add_enabled(self.selected.is_some(), egui::Button::new(tr("Split body…")))
                    .on_disabled_hover_text(tr("Select a body first"))
                    .clicked()
                {
                    self.open_split();
                    ui.close();
                }
                if ui
                    .add_enabled(
                        self.selected.is_some(),
                        egui::Button::new(tr("Merge faces on one surface")),
                    )
                    .on_hover_text(tr(
                        "neighbouring faces of one plane, cylinder or cone made one face, and \
                         edges of one line or circle one edge",
                    ))
                    .on_disabled_hover_text(tr("Select a body first"))
                    .clicked()
                {
                    self.unify_selected();
                    ui.close();
                }
                if ui
                    .add_enabled(self.selected.is_some(), egui::Button::new(tr("Mesh to solid")))
                    .on_hover_text(tr(
                        "a closed mesh (STL, OBJ, 3MF, JT) made a solid: its planes, cylinders, \
                         cones, spheres and tori exact faces, the rest facets",
                    ))
                    .on_disabled_hover_text(tr("Select a body first"))
                    .clicked()
                {
                    self.mesh_to_solid();
                    ui.close();
                }
                if ui
                    .button(tr("Minkowski sum…"))
                    .on_hover_text(tr("a body swept over a convex one: rounded by a ball, grown by a box"))
                    .clicked()
                {
                    self.minkowski_dialog = Some((self.selected, None));
                    ui.close();
                }
                if ui
                    .add_enabled(self.selected.is_some(), egui::Button::new(tr("Repair mesh")))
                    .on_hover_text(tr(
                        "the selected mesh checked and healed: points welded, degenerate and \
                         repeated triangles dropped, turned one way and outward, holes filled",
                    ))
                    .on_disabled_hover_text(tr("Select a body first"))
                    .clicked()
                {
                    self.repair_mesh(false);
                    ui.close();
                }
                if ui
                    .add_enabled(self.selected.is_some(), egui::Button::new(tr("Smooth mesh")))
                    .on_hover_text(tr(
                        "the selected mesh smoothed (Taubin: bumps out, its size kept; open edges stay)",
                    ))
                    .on_disabled_hover_text(tr("Select a body first"))
                    .clicked()
                {
                    self.repair_mesh(true);
                    ui.close();
                }
                if ui
                    .add_enabled(self.selected.is_some(), egui::Button::new(tr("Mold…")))
                    .on_disabled_hover_text(tr("Select a body first"))
                    .clicked()
                {
                    self.open_mold();
                    ui.close();
                }
                if ui
                    .button(tr("Knit surfaces…"))
                    .on_hover_text(
                        tr("surface bodies sewn where their edges meet: a solid when they close a \
                         volume"),
                    )
                    .clicked()
                {
                    self.open_knit();
                    ui.close();
                }
            });
            ui.menu_button("CAM", |ui| {
                if ui.button(tr("2.5D roughing…")).clicked() {
                    ui.close();
                    self.cam.open = true;
                    if self.cam.op == cam::CamOp::Finish {
                        self.cam.op = cam::CamOp::Rough;
                    }
                }
                if ui.button(tr("2.5D finishing…")).clicked() {
                    ui.close();
                    self.cam.open = true;
                    self.cam.op = cam::CamOp::Finish;
                }
                if ui.button(tr("3-axis finishing…")).clicked() {
                    ui.close();
                    self.cam.finish_open = true;
                }
                if ui.button(tr("Drilling…")).clicked() {
                    ui.close();
                    self.cam.drill_open = true;
                    self.drill_find();
                }
                if ui
                    .button(tr("2D cutting (router, laser, plasma, knife)…"))
                    .clicked()
                {
                    ui.close();
                    self.cut2d.open = true;
                }
                if ui.button(tr("V-carve…")).clicked() {
                    ui.close();
                    self.cut2d.v_open = true;
                }
                if ui
                    .button(tr("Open G-code…"))
                    .on_hover_text(tr(
                        "Read a program back (any CAM system's): preview, report, time, stock",
                    ))
                    .clicked()
                {
                    ui.close();
                    self.gview.open = true;
                    self.gcode_open_file();
                }
                ui.separator();
                if ui
                    .button(tr("Tool library…"))
                    .on_hover_text(tr("your tools and their cutting data, put into the CAM windows with one click"))
                    .clicked()
                {
                    ui.close();
                    self.tools.open = true;
                }
                if ui
                    .button(tr("Save job G-code…"))
                    .on_hover_text(tr(
                        "the 2.5D paths, the 3-axis finish and the drilling made so far in one program, changing tools between them",
                    ))
                    .clicked()
                {
                    ui.close();
                    self.save_job();
                }
                if ui
                    .button(tr("Simulate stock…"))
                    .on_hover_text(tr(
                        "the paths made so far cut a block of stock: material left, gouges, rapids through stock, cuts above the flutes",
                    ))
                    .clicked()
                {
                    ui.close();
                    self.sim_run();
                }
            });
            ui.menu_button(tr("Plugins"), |ui| {
                if ui.button(tr("Plugin manager…")).clicked() {
                    ui.close();
                    self.plugins_open = true;
                }
                let found = crate::plugins::folder()
                    .map(|d| crate::plugins::discover(&d).0)
                    .unwrap_or_default();
                if !found.is_empty() {
                    ui.separator();
                }
                for p in found.into_iter().filter(|p| p.enabled) {
                    let busy = self.plugin_job.is_some();
                    if ui
                        .add_enabled(!busy, egui::Button::new(&p.name))
                        .on_hover_text(&p.description)
                        .clicked()
                    {
                        ui.close();
                        self.run_plugin(p);
                    }
                }
            });
            ui.menu_button("FEA", |ui| {
                if ui.button(tr("Static analysis…")).clicked() {
                    ui.close();
                    self.fea_open();
                }
                if ui.button(tr("Modal analysis…")).clicked() {
                    ui.close();
                    self.fea_open();
                }
            });
            ui.menu_button(tr("View"), |ui| {
                if ui.button(tr("Fit all  F")).clicked() {
                    self.fit_view();
                    ui.close();
                }
                if ui.button(tr("Isometric  0")).clicked() {
                    self.camera.set_iso();
                    ui.close();
                }
                if ui.button(tr("Front  1")).clicked() {
                    self.camera.set_front();
                    ui.close();
                }
                if ui.button(tr("Right  3")).clicked() {
                    self.camera.set_right();
                    ui.close();
                }
                if ui.button(tr("Top  7")).clicked() {
                    self.camera.set_top();
                    ui.close();
                }
                ui.checkbox(&mut self.camera.ortho, tr("Orthographic"));
                ui.separator();
                ui.checkbox(&mut self.show_faces, tr("Shaded faces"));
                ui.checkbox(&mut self.show_edges, tr("Edges"));
                ui.checkbox(&mut self.show_grid, tr("Grid"));
                ui.checkbox(&mut self.show_pmi, tr("PMI (annotations)"));
                ui.checkbox(&mut self.lod, tr("Level of detail and culling"))
                    .on_hover_text(tr(
                        "Bodies under 48 pixels on screen drawn coarse, out of view or under a \
                         pixel not drawn (bodies shown as they are)",
                    ));
                ui.checkbox(&mut self.pmi_open, tr("PMI list"));
                // the saved views of the bodies with PMI, in the order of the bodies
                let views: Vec<(u64, usize, String)> = self
                    .bodies
                    .iter()
                    .filter_map(|b| Some((b, self.pmi.get(&b.id)?)))
                    .flat_map(|(b, p)| {
                        p.views
                            .iter()
                            .enumerate()
                            .map(move |(vi, v)| (b.id, vi, format!("{}: {}", b.name, v.name)))
                    })
                    .collect();
                if !views.is_empty() {
                    ui.menu_button(tr("Saved views"), |ui| {
                        if ui
                            .radio(self.pmi_view.is_none(), tr("All annotations"))
                            .clicked()
                        {
                            self.set_saved_view(None);
                            ui.close();
                        }
                        for (id, vi, label) in views {
                            if ui
                                .radio(self.pmi_view == Some((id, vi)), label)
                                .clicked()
                            {
                                self.show_pmi = true;
                                self.set_saved_view(Some((id, vi)));
                                ui.close();
                            }
                        }
                    });
                }
                ui.checkbox(&mut self.bom_open, tr("Bill of materials"));
                if ui
                    .checkbox(&mut self.interference_open, tr("Interference check"))
                    .changed()
                {
                    self.upload_pending = true;
                }
                if ui.checkbox(&mut self.explode_open, tr("Exploded view")).changed() {
                    if self.explode_open && self.explode == 0.0 {
                        self.explode = 0.5;
                    }
                    if !self.explode_open {
                        self.explode = 0.0;
                    }
                    self.upload_pending = true;
                }
                if ui.button(tr("Render…")).clicked() {
                    ui.close();
                    self.render.open = true;
                }
                ui.checkbox(&mut self.zebra, tr("Zebra stripes"));
                ui.menu_button(tr("Surface analysis"), |ui| {
                    for (label, a) in [
                        ("Off", Analysis::Off),
                        ("Gaussian curvature", Analysis::Gaussian),
                        ("Mean curvature", Analysis::Mean),
                        ("Draft", Analysis::Draft),
                        ("FEA von Mises stress", Analysis::Stress),
                        ("FEA mode shape", Analysis::Mode),
                        ("FEA temperature", Analysis::Temperature),
                    ] {
                        if ui.radio_value(&mut self.analysis, a, tr(label)).clicked() {
                            self.upload_pending = true;
                            ui.close();
                        }
                    }
                });
                if ui
                    .button(tr("Deviation from a scan…"))
                    .on_hover_text(tr(
                        "a point cloud or mesh (XYZ, PCD, PLY, STL, OBJ) coloured by its distance to the selected body",
                    ))
                    .clicked()
                {
                    self.deviation.open = true;
                    ui.close();
                }
                ui.separator();
                let mut on = self.section.is_some();
                if ui.checkbox(&mut on, tr("Section plane")).changed() {
                    self.section = on.then(|| {
                        let (lo, hi) = world_bounds(&self.bodies, &self.cache, true)
                            .unwrap_or((nurbix_nurbs::Vec3::ZERO, nurbix_nurbs::Vec3::ZERO));
                        (2, 0.5 * (lo.z + hi.z), false)
                    });
                }
                if ui
                    .checkbox(&mut self.face_mode, tr("Select faces  F2"))
                    .changed()
                {
                    self.selected_face = None;
                    self.upload_pending = true;
                }
                if ui.checkbox(&mut self.measure_mode, tr("Measure  M")).changed() {
                    self.measure.clear();
                }
                if ui
                    .checkbox(&mut self.edge_mode, tr("Select edges  E"))
                    .changed()
                {
                    self.selected_edge = None;
                    self.selected_corner = None;
                    self.upload_pending = true;
                }
            });
            ui.menu_button(tr("Help"), |ui| {
                if ui.button(tr("User guide")).clicked() {
                    ui.close();
                    self.help.guide_open = true;
                }
                if ui.button(tr("Keyboard shortcuts")).clicked() {
                    ui.close();
                    self.help.shortcuts_open = true;
                }
                if ui.button(tr("Report a problem…")).clicked() {
                    ui.close();
                    self.help.report_open = true;
                }
                if let Some(site) = crate::links::SITE {
                    if ui.button(tr("Web site")).clicked() {
                        ui.close();
                        crate::links::open(site);
                    }
                }
                if ui
                    .add_enabled(self.update_rx.is_none(), egui::Button::new(tr("Check for updates")))
                    .clicked()
                {
                    ui.close();
                    self.update_note = None;
                    self.update_rx = crate::update::start(true);
                    self.about_open = true;
                }
                ui.separator();
                ui.menu_button(tr("Language"), |ui| {
                    let now = crate::i18n::lang();
                    for (l, name) in [
                        (crate::i18n::Lang::En, "English"),
                        (crate::i18n::Lang::Tr, "Türkçe"),
                    ] {
                        if ui.radio(now == l, name).clicked() && now != l {
                            // kept for the next start; every text follows from the next frame
                            crate::i18n::set_lang(l);
                            crate::i18n::save_lang(l);
                            ui.close();
                        }
                    }
                });
                if ui.button(tr("About Nurbix")).clicked() {
                    ui.close();
                    self.about_open = true;
                }
            });
        });
    }

    fn duplicate_selected(&mut self) {
        let Some(id) = self.selected else { return };
        let Some(src) = self.bodies.iter().find(|b| b.id == id).cloned() else {
            return;
        };
        let before = self.bodies.clone();
        refresh_cache(&self.bodies, &mut self.cache);
        let width = self
            .cache
            .get(id)
            .map_or(1.0, |b| (b.bounds.1.x - b.bounds.0.x) * src.xf.s);
        let new_id = self.next_id;
        self.next_id += 1;
        let rev = self.rev();
        self.bodies.push(Body {
            id: new_id,
            name: tf!("{} copy", src.name),
            pos: [src.pos[0] + width * 1.2 + 0.5, src.pos[1], src.pos[2]],
            rev,
            mates: Vec::new(),
            ..src
        });
        crate::params::carry(&mut self.settings.bindings, id, new_id, &[]);
        self.selected = Some(new_id);
        self.push_undo(before);
        self.upload_pending = true;
        self.status = tr("Duplicated").into();
    }

    /// Add a mirrored (mesh) copy of the selected body across a world plane through the origin.
    fn mirror_selected(&mut self, n: [f64; 3]) {
        let Some(id) = self.selected else { return };
        let Some(src) = self.bodies.iter().find(|b| b.id == id).cloned() else {
            return;
        };
        refresh_cache(&self.bodies, &mut self.cache);
        let Some(built) = self.cache.get(id).cloned() else {
            return;
        };
        let wx = src.world_xform();
        let normal = nurbix_nurbs::Vec3::new(n[0], n[1], n[2]);
        // a solid's mirror image is an exact solid (the plane through the origin); a mesh
        // body's is a mesh
        let exact = built.part.as_ref().and_then(|p| {
            p.transformed(&wx)
                .mirrored(nurbix_nurbs::Vec3::ZERO, normal)
        });
        let (geom, status) = match exact {
            Some(part) => (Geometry::Brep(Arc::new(part)), tr("Mirrored copy added")),
            None => {
                let mut m = (*built.mesh).clone();
                for v in &mut m.vertices {
                    *v = wx.point(*v);
                }
                for nn in &mut m.normals {
                    *nn = wx.dir(*nn);
                }
                (
                    Geometry::Mesh(Arc::new(m.mirrored(normal))),
                    tr("Mirrored copy added (as a mesh body)"),
                )
            }
        };
        let before = self.bodies.clone();
        let new_id = self.add(geom, [0.0; 3]);
        if let Some(b) = self.bodies.iter_mut().find(|b| b.id == new_id) {
            b.name = tf!("{} mirror", src.name);
            b.color = src.color;
        }
        self.push_undo(before);
        self.upload_pending = true;
        self.status = status.into();
    }

    fn delete_selected(&mut self) {
        if let Some(id) = self.selected.take() {
            let before = self.bodies.clone();
            self.bodies.retain(|b| b.id != id);
            self.push_undo(before);
            self.upload_pending = true;
        }
    }

    fn tree_ui(&mut self, ui: &mut egui::Ui) {
        ui.heading(tr("Model"));
        ui.separator();
        let mut action: Option<TreeAction> = None;
        ui.horizontal(|ui| {
            if ui.small_button(tr("Show all")).clicked() {
                action = Some(TreeAction::ShowAll);
            }
            ui.weak(tf!("{} bodies", self.bodies.len()));
        });
        if !self.settings.references.is_empty() {
            let mut gone = None;
            let mut changed = false;
            egui::CollapsingHeader::new(tf!("References ({})", self.settings.references.len()))
                .default_open(true)
                .show(ui, |ui| {
                    for (k, r) in self.settings.references.iter_mut().enumerate() {
                        ui.horizontal(|ui| {
                            changed |= ui.checkbox(&mut r.visible, &r.name).changed();
                            if ui.small_button("×").on_hover_text(tr("delete")).clicked() {
                                gone = Some(k);
                            }
                        });
                    }
                });
            if let Some(k) = gone {
                self.settings.references.remove(k);
                changed = true;
            }
            if changed {
                self.dirty = true;
                self.upload_pending = true;
            }
        }
        let tree = AssemblyGroup::of(self.bodies.iter().map(|b| b.name.as_str()));
        egui::ScrollArea::vertical().show(ui, |ui| {
            let mut toggled = false;
            tree_rows(
                ui,
                &tree,
                &mut self.bodies,
                (self.selected, &self.cache),
                &mut action,
                &mut toggled,
            );
            if toggled {
                self.upload_pending = true;
                self.edit_started = true;
            }
            if self.bodies.is_empty() {
                ui.weak(tr("Empty. Use Create > or File > Import."));
            }
        });
        match action {
            Some(TreeAction::Select(id)) => {
                self.selected = Some(id);
                self.upload_pending = true;
            }
            Some(TreeAction::Roll(id, keep)) => {
                let before = self.bodies.clone();
                let rev = self.rev();
                if let Some(b) = self.bodies.iter_mut().find(|b| b.id == id) {
                    if crate::model::roll_to(b, keep) {
                        b.rev = rev;
                        let back = b.tail.len();
                        self.push_undo(before);
                        self.selected_face = None;
                        self.selected_edge = None;
                        self.upload_pending = true;
                        self.status = if back == 0 {
                            tr("Rolled forward: every feature is in force").into()
                        } else {
                            tf!("Rolled back: {} feature(s) set aside", back)
                        };
                    }
                }
            }
            Some(TreeAction::Rename(id)) => {
                // the name field in the properties panel is the editor: just select the body
                self.selected = Some(id);
                self.status = tr("Rename in the Properties panel").into();
                self.upload_pending = true;
            }
            Some(TreeAction::Isolate(ids)) => {
                let before = self.bodies.clone();
                for b in &mut self.bodies {
                    b.visible = ids.contains(&b.id);
                }
                if let [id] = ids[..] {
                    self.selected = Some(id);
                }
                self.push_undo(before);
                self.upload_pending = true;
            }
            Some(TreeAction::Show(ids, on)) => {
                let before = self.bodies.clone();
                for b in self.bodies.iter_mut().filter(|b| ids.contains(&b.id)) {
                    b.visible = on;
                }
                self.push_undo(before);
                self.upload_pending = true;
            }
            Some(TreeAction::ShowAll) => {
                let before = self.bodies.clone();
                for b in &mut self.bodies {
                    b.visible = true;
                }
                self.push_undo(before);
                self.upload_pending = true;
            }
            Some(TreeAction::Duplicate(id)) => {
                self.selected = Some(id);
                self.duplicate_selected();
            }
            Some(TreeAction::Delete(id)) => {
                self.selected = Some(id);
                self.delete_selected();
            }
            None => {}
        }
    }

    fn properties_ui(&mut self, ui: &mut egui::Ui) {
        ui.heading(tr("Properties"));
        ui.separator();
        let Some(id) = self.selected else {
            ui.weak(tr("Select a body."));
            return;
        };
        let rev = self.rev();
        let Some(idx) = self.bodies.iter().position(|b| b.id == id) else {
            return;
        };
        let mut edit = false;
        let mut open_sketch = false;
        let mut open_tool: Option<usize> = None;
        let mut geom_changed = false;
        let mut look_changed = false;

        let mut track = |r: &egui::Response, flag: &mut bool| {
            if r.drag_started() || (r.changed() && !r.dragged()) {
                edit = true;
            }
            if r.changed() {
                *flag = true;
            }
        };

        let b = &mut self.bodies[idx];
        let r = ui.text_edit_singleline(&mut b.name);
        track(&r, &mut look_changed);
        ui.horizontal(|ui| {
            ui.label(tr("Color"));
            let r = ui.color_edit_button_rgb(&mut b.color);
            track(&r, &mut look_changed);
        });

        let params_open = crate::ui::section(ui, tr("Parameters"));
        // values driven by expressions of the parameters (Edit ▸ Parameters): by their place in
        // the body's geometry and their name; a right click binds or frees one
        let body_id = b.id;
        let bind = BindCtx {
            body: body_id,
            bound: self
                .settings
                .bindings
                .iter()
                .filter(|x| x.body == body_id)
                .map(|x| ((x.at.clone(), x.field.clone()), x.expr.clone()))
                .collect(),
            vars: &self.param_values,
        };
        let mut binds = BindRequests::default();
        let top_at = crate::params::top(&b.geom);
        let round_at = crate::params::round_places(&b.geom);
        let tool_at = crate::params::sketch_tool_places(&b.geom);
        // a standard part named after itself keeps the name of what it becomes
        let part_name = match &b.geom {
            Geometry::Fastener(f) => Some(f.name()),
            _ => None,
        };
        let mut part_resized = false;
        if params_open {
            egui::Grid::new("params").num_columns(2).show(ui, |ui| {
            // values are held to the range only when edited: shown, a value outside it (a
            // sweep's rise of 0, a downward extrusion) used to be clamped and the body rebuilt
            let mut dv =
                |ui: &mut egui::Ui, label: &str, v: &mut f64, min: f64, flag: &mut bool| {
                    ui.label(tr(label));
                    let now = *v;
                    let drag = egui::DragValue::new(v)
                        .speed(0.05)
                        .range(min..=1e6)
                        .clamp_existing_to_range(false);
                    let r = bindable(ui, now, drag, (&top_at, label), &bind, &mut binds);
                    track(&r, flag);
                    ui.end_row();
                };
            match &mut b.geom {
                Geometry::Box { sx, sy, sz } => {
                    dv(ui, "Length X", sx, 1e-3, &mut geom_changed);
                    dv(ui, "Length Y", sy, 1e-3, &mut geom_changed);
                    dv(ui, "Length Z", sz, 1e-3, &mut geom_changed);
                }
                Geometry::Cylinder { r, h } | Geometry::Cone { r, h } => {
                    dv(ui, "Radius", r, 1e-3, &mut geom_changed);
                    dv(ui, "Height", h, 1e-3, &mut geom_changed);
                }
                Geometry::Sphere { r } => dv(ui, "Radius", r, 1e-3, &mut geom_changed),
                Geometry::Torus { major, minor } => {
                    dv(ui, "Major radius", major, 1e-3, &mut geom_changed);
                    dv(ui, "Minor radius", minor, 1e-3, &mut geom_changed);
                }
                Geometry::Mesh(m) => {
                    ui.label(tr("Triangles"));
                    ui.label(m.triangles.len().to_string());
                    ui.end_row();
                }
                Geometry::Shell { thickness, .. } => {
                    dv(ui, "Wall", thickness, 1e-4, &mut geom_changed);
                }
                Geometry::FaceEdit { edit, .. } => match edit {
                    crate::model::FaceEdit::Offset { d, .. } => {
                        dv(ui, "Distance", d, f64::MIN, &mut geom_changed);
                    }
                    crate::model::FaceEdit::Draft { angle, .. } => {
                        dv(ui, "Draft (°)", angle, -89.0, &mut geom_changed);
                    }
                    crate::model::FaceEdit::Move { shift, .. } => {
                        for (axis, v) in ["X", "Y", "Z"].iter().zip(shift.iter_mut()) {
                            ui.label(*axis);
                            let r = ui.add(egui::DragValue::new(v).speed(0.05));
                            track(&r, &mut geom_changed);
                            ui.end_row();
                        }
                    }
                    crate::model::FaceEdit::Delete { .. } => {
                        ui.label(tr("Operation"));
                        ui.label(tr("Delete face"));
                        ui.end_row();
                    }
                    crate::model::FaceEdit::Boss { boss } => {
                        dv(ui, "Diameter", &mut boss.diameter, 1e-3, &mut geom_changed);
                        dv(ui, "Height", &mut boss.height, 1e-3, &mut geom_changed);
                        dv(ui, "Draft (°)", &mut boss.draft, 0.0, &mut geom_changed);
                        dv(ui, "Hole diameter", &mut boss.hole_diameter, 0.0, &mut geom_changed);
                        dv(ui, "Hole depth", &mut boss.hole_depth, 0.0, &mut geom_changed);
                        let mut ribs = boss.ribs as f64;
                        dv(ui, "Ribs", &mut ribs, 0.0, &mut geom_changed);
                        boss.ribs = ribs.round().clamp(0.0, 64.0) as usize;
                        dv(ui, "Rib thickness", &mut boss.rib_thickness, 1e-3, &mut geom_changed);
                        dv(ui, "Rib length", &mut boss.rib_length, 1e-3, &mut geom_changed);
                        dv(ui, "Rib offset", &mut boss.rib_offset, 0.0, &mut geom_changed);
                    }
                    crate::model::FaceEdit::Lip { lip, .. } => {
                        dv(ui, "Width", &mut lip.width, 1e-3, &mut geom_changed);
                        dv(ui, "Height", &mut lip.height, 1e-3, &mut geom_changed);
                        if lip.groove {
                            dv(ui, "Gap", &mut lip.gap, 0.0, &mut geom_changed);
                        }
                    }
                },
                Geometry::FilletCorner { size, .. } => {
                    dv(ui, "Corner radius", size, 1e-4, &mut geom_changed);
                }
                Geometry::Fillet {
                    size,
                    size_end,
                    chamfer,
                    ..
                } => {
                    if let Some(end) = size_end {
                        dv(ui, "End size", end, 1e-4, &mut geom_changed);
                    }
                    dv(
                        ui,
                        if *chamfer { "Distance" } else { "Radius" },
                        size,
                        1e-4,
                        &mut geom_changed,
                    );
                }
                Geometry::Boolean { op, .. } => {
                    ui.label(tr("Operation"));
                    ui.label(tr(&format!("{op:?}")));
                    ui.end_row();
                }
                Geometry::SheetMetal(s) => {
                    if s.base.is_none() {
                        dv(ui, "Width", &mut s.width, 1.0, &mut geom_changed);
                        dv(ui, "Length", &mut s.length, 1.0, &mut geom_changed);
                    } else {
                        ui.label(tr("Base"));
                        ui.label(tf!("sketched outline, {} edges", s.edges().len()));
                        ui.end_row();
                    }
                    dv(ui, "Thickness", &mut s.thickness, 0.1, &mut geom_changed);
                    dv(ui, "Bend radius", &mut s.radius, 0.0, &mut geom_changed);
                    dv(ui, "Corner relief", &mut s.relief, 0.0, &mut geom_changed);
                    ui.label(tr("K-factor"));
                    let r = ui.add(
                        egui::DragValue::new(&mut s.k_factor)
                            .speed(0.005)
                            .range(0.0..=1.0)
                            .max_decimals(3),
                    );
                    track(&r, &mut geom_changed);
                    ui.end_row();
                }
                Geometry::Thread(t) => {
                    ui.label(tr("Thread"));
                    ui.label(t.name());
                    ui.end_row();
                    dv(ui, "Length", &mut t.length, 1e-3, &mut geom_changed);
                }
                Geometry::Fastener(f) => {
                    ui.label(tr("Part"));
                    ui.label(f.kind.name());
                    ui.end_row();
                    ui.label(tr("Size"));
                    let mut size = f.size.clone();
                    egui::ComboBox::from_id_salt("fastener_size")
                        .selected_text(size.clone())
                        .show_ui(ui, |ui| {
                            for d in &crate::fastener::DIMS {
                                ui.selectable_value(&mut size, d.name.to_string(), d.name);
                            }
                        });
                    ui.end_row();
                    if size != f.size {
                        f.size = size;
                        part_resized = true;
                    }
                    if f.kind.has_length() {
                        dv(ui, "Length", &mut f.length, 1.0, &mut geom_changed);
                    }
                }
                Geometry::Pattern { kind, .. } => {
                    use crate::pattern::PatternKind as K;
                    match kind {
                        K::Linear {
                            step,
                            count,
                            step2,
                            count2,
                            ..
                        } => {
                            dv(ui, "Count", count, 1.0, &mut geom_changed);
                            dv(ui, "Spacing", step, -1e6, &mut geom_changed);
                            dv(ui, "Count 2", count2, 1.0, &mut geom_changed);
                            if crate::pattern::whole(*count2) > 1 {
                                dv(ui, "Spacing 2", step2, -1e6, &mut geom_changed);
                            }
                        }
                        K::Circular { count, angle, .. } => {
                            dv(ui, "Count", count, 1.0, &mut geom_changed);
                            dv(ui, "Angle (°)", angle, -360.0, &mut geom_changed);
                        }
                        K::Mirror { .. } => {
                            ui.label(tr("Mirror"));
                            ui.label(tr("across its plane"));
                            ui.end_row();
                        }
                        K::Path {
                            count,
                            spacing,
                            align,
                            ..
                        } => {
                            dv(ui, "Count", count, 1.0, &mut geom_changed);
                            dv(ui, "Spacing", spacing, 0.0, &mut geom_changed);
                            ui.label(tr("Turn with the edge"));
                            geom_changed |= ui.checkbox(align, "").changed();
                            ui.end_row();
                        }
                    }
                }
                Geometry::Sketch { data, op } => {
                    match op {
                        SketchOp::Extrude { depth } => {
                            dv(ui, "Depth", depth, 1e-3, &mut geom_changed)
                        }
                        SketchOp::Helix { pitch, turns } => {
                            dv(ui, "Pitch", pitch, 1e-3, &mut geom_changed);
                            dv(ui, "Turns", turns, 0.05, &mut geom_changed);
                        }
                        SketchOp::Sweep { twist, scale, rise } => {
                            dv(ui, "Rise", rise, -1e6, &mut geom_changed);
                            dv(ui, "Twist (°)", twist, -3600.0, &mut geom_changed);
                            dv(ui, "End scale", scale, 0.05, &mut geom_changed);
                            if !data.edge_path.is_empty() {
                                ui.label(tr("Edge path"));
                                ui.horizontal(|ui| {
                                    ui.label(tf!(
                                        "{} points, {} corners",
                                        data.edge_path.len(),
                                        data.edge_corners.len()
                                    ));
                                    if ui.small_button(tr("clear")).clicked() {
                                        let d = Arc::make_mut(data);
                                        d.edge_path.clear();
                                        d.edge_corners.clear();
                                        geom_changed = true;
                                    }
                                });
                                ui.end_row();
                            }
                            ui.label(tr("3D path"));
                            ui.vertical(|ui| {
                                if crate::sketcher::path3_editor(ui, &mut Arc::make_mut(data).path3)
                                {
                                    geom_changed = true;
                                }
                            });
                            ui.end_row();
                        }
                        SketchOp::Draft { depth, angle } => {
                            dv(ui, "Depth", depth, 1e-3, &mut geom_changed);
                            dv(ui, "Draft (°)", angle, -60.0, &mut geom_changed);
                        }
                        SketchOp::Roof { angle } => {
                            dv(ui, "Slope (°)", angle, 1.0, &mut geom_changed);
                            *angle = angle.min(89.0);
                        }
                        SketchOp::Pipe { radius, wall } => {
                            dv(ui, "Radius", radius, 0.01, &mut geom_changed);
                            dv(ui, "Wall", wall, 0.01, &mut geom_changed);
                        }
                        SketchOp::Weldment { section } => {
                            ui.label(tr("Section"));
                            if crate::sketcher::section_combo(ui, "prop-section", section) {
                                geom_changed = true;
                            }
                            ui.end_row();
                            // the cut list: count × length at the long edge, end cuts
                            ui.label(tr("Cut list"));
                            ui.vertical(|ui| {
                                match crate::sketch::weldment_cut_list(data, *section) {
                                    Ok((items, crowded, abuts)) => {
                                    for c in items {
                                        ui.label(format!(
                                            "{} × {:.1} mm  ({:.1}°, {:.1}°)",
                                            c.count, c.length, c.angles[0], c.angles[1]
                                        ));
                                    }
                                    if abuts > 0 {
                                        ui.weak(tf!("{} ends cut back to the member they meet", abuts));
                                    }
                                    if crowded > 0 {
                                        ui.colored_label(
                                            egui::Color32::LIGHT_RED,
                                            tf!("{} ends where three or more meet: left square, fit by hand", crowded),
                                        );
                                    }
                                }
                                Err(e) => {
                                        ui.weak(e);
                                    }
                                }
                            });
                            ui.end_row();
                        }
                        SketchOp::Rib { thickness } => {
                            dv(ui, "Thickness", thickness, 1e-3, &mut geom_changed)
                        }
                        SketchOp::Shell { depth, wall, floor } => {
                            dv(ui, "Depth", depth, 1e-3, &mut geom_changed);
                            dv(ui, "Wall", wall, 0.01, &mut geom_changed);
                            dv(ui, "Floor", floor, 0.01, &mut geom_changed);
                        }
                        SketchOp::Loft {
                            depth,
                            scale,
                            twist,
                        } => {
                            dv(ui, "Depth", depth, 1e-3, &mut geom_changed);
                            dv(ui, "End scale", scale, 0.01, &mut geom_changed);
                            dv(ui, "Twist (°)", twist, 1.0, &mut geom_changed);
                        }
                        SketchOp::Revolve { axis, angle } => {
                            dv(ui, "Angle (°)", angle, 1.0, &mut geom_changed);
                            ui.label(tr("Axis"));
                            let mut a = *axis;
                            ui.horizontal(|ui| {
                                ui.selectable_value(&mut a, nurbix_brep::ProfileAxis::X, "X");
                                ui.selectable_value(&mut a, nurbix_brep::ProfileAxis::Y, "Y");
                            });
                            if a != *axis {
                                *axis = a;
                                geom_changed = true;
                            }
                            ui.end_row();
                        }
                    }
                    ui.label(tr("Plane"));
                    ui.label(tr(data.plane.label()));
                    ui.end_row();
                    ui.label("");
                    if ui.button(tr("Edit sketch…")).clicked() {
                        open_sketch = true;
                    }
                    ui.end_row();
                }
                Geometry::Brep(p) => {
                    ui.label(tr("Faces"));
                    ui.label(p.faces.len().to_string());
                    ui.end_row();
                }
            }
        });
        }

        if part_resized {
            geom_changed = true;
            self.edit_started = true;
        }
        if let (Some(was), Geometry::Fastener(f)) = (&part_name, &b.geom) {
            if *was == b.name && f.name() != *was {
                b.name = f.name();
            }
        }
        // sheet metal: the flange of each edge as its bends, and the flat pattern
        if let Geometry::SheetMetal(s) = &mut b.geom {
            use nurbix_brep::sheet::{Bend, Flange};
            ui.add_space(6.0);
            ui.label(egui::RichText::new(tr("Flanges")).strong());
            // the rectangle's four edges by where they lie, a sketched outline's straight ones
            // by number and length
            let names: Vec<(usize, String)> = if s.base.is_none() {
                [
                    "Edge 1 (y = 0)",
                    "Edge 2 (x = width)",
                    "Edge 3 (y = length)",
                    "Edge 4 (x = 0)",
                ]
                .iter()
                .enumerate()
                .map(|(e, n)| (e, tr(n).to_string()))
                .collect()
            } else {
                s.edges()
                    .iter()
                    .enumerate()
                    .filter_map(|(e, l)| l.map(|l| (e, tf!("Edge {} ({:.1} long)", e + 1, l))))
                    .collect()
            };
            for (e, name) in names {
                let mut on = s.flanges.iter().any(|f| f.edge == e);
                if ui.checkbox(&mut on, name).changed() {
                    s.flanges.retain(|f| f.edge != e);
                    if on {
                        s.flanges.push(Flange {
                            edge: e,
                            bends: vec![Bend {
                                angle: 90.0,
                                length: 20.0,
                            }],
                            inset: [0.0; 2],
                        });
                    }
                    geom_changed = true;
                    self.edit_started = true;
                }
                let Some(f) = s.flanges.iter_mut().find(|f| f.edge == e) else {
                    continue;
                };
                for bend in &mut f.bends {
                    ui.horizontal(|ui| {
                        ui.add_space(18.0);
                        let r = ui
                            .add(
                                egui::DragValue::new(&mut bend.angle)
                                    .speed(1.0)
                                    .range(-180.0..=180.0)
                                    .suffix("°"),
                            )
                            .on_hover_text(tr("bend angle: up when positive, down when negative"));
                        track(&r, &mut geom_changed);
                        let r = ui
                            .add(
                                egui::DragValue::new(&mut bend.length)
                                    .speed(0.25)
                                    .range(0.0..=f64::MAX)
                                    .prefix("L "),
                            )
                            .on_hover_text(tr("length of the straight piece after the bend"));
                        track(&r, &mut geom_changed);
                    });
                }
                ui.horizontal(|ui| {
                    ui.add_space(18.0);
                    if ui.small_button(tr("+ bend")).clicked() {
                        f.bends.push(Bend {
                            angle: 90.0,
                            length: 10.0,
                        });
                        geom_changed = true;
                        self.edit_started = true;
                    }
                    if f.bends.len() > 1 && ui.small_button(tr("- bend")).clicked() {
                        f.bends.pop();
                        geom_changed = true;
                        self.edit_started = true;
                    }
                    for inset in &mut f.inset {
                        let r = ui
                            .add(
                                egui::DragValue::new(inset)
                                    .speed(0.25)
                                    .range(0.0..=f64::MAX)
                                    .prefix("|< "),
                            )
                            .on_hover_text(tr("how far the flange stays clear of the edge's end"));
                        track(&r, &mut geom_changed);
                    }
                });
            }
            ui.horizontal(|ui| {
                if ui
                    .button(tr("Flat pattern as a body"))
                    .on_hover_text(tr(
                        "the sheet unfolded: bends developed with the K-factor, as a new body",
                    ))
                    .clicked()
                {
                    self.sheet_flat = Some((b.id, true));
                }
                if ui.button(tr("Flat pattern (DXF)…")).clicked() {
                    self.sheet_flat = Some((b.id, false));
                }
            });
        }

        let stood = (b.pos, b.rot);
        if crate::ui::section(ui, tr("Placement")) {
            ui.label(egui::RichText::new(tr("Position")).small().weak());
            ui.horizontal(|ui| {
                for (axis, v) in ["X", "Y", "Z"].iter().zip(b.pos.iter_mut()) {
                    ui.label(*axis);
                    let r = ui.add(egui::DragValue::new(v).speed(0.05));
                    track(&r, &mut look_changed);
                }
            });
            ui.label(egui::RichText::new(tr("Rotation (°)")).small().weak());
            ui.horizontal(|ui| {
                for (axis, v) in ["X", "Y", "Z"].iter().zip(b.rot.iter_mut()) {
                    ui.label(*axis);
                    let r = ui.add(egui::DragValue::new(v).speed(0.5));
                    track(&r, &mut look_changed);
                }
            });
        }
        // a body held by mates moved by hand takes the bodies joined to it along
        if (b.pos, b.rot) != stood && b.has_mates() {
            self.group_moved = Some((b.id, stood.0, stood.1));
        }

        let steps = crate::model::history(&b.geom);
        if steps.len() > 1 && crate::ui::section(ui, tr("History")) {
            let mut remove = None;
            let mut raise = None;
            for (i, s) in steps.iter().enumerate() {
                ui.horizontal(|ui| {
                    ui.label(format!("{}. {}", i + 1, crate::i18n::tr_lead(s)));
                    if i > 1
                        && ui
                            .small_button(tr("up"))
                            .on_hover_text(tr("Move earlier"))
                            .clicked()
                    {
                        raise = Some(i);
                    }
                    if i > 0
                        && ui
                            .small_button("×")
                            .on_hover_text(tr("Remove this feature"))
                            .clicked()
                    {
                        remove = Some(i);
                    }
                });
            }
            // history entry i is place i up the main line: bound values move with their features
            if let Some(k) = raise {
                if let Some(g) = crate::model::move_feature_up(&b.geom, k) {
                    b.geom = g;
                    geom_changed = true;
                    let k = k as u32;
                    crate::params::remap(&mut self.settings.bindings, body_id, |i| {
                        Some(match i {
                            _ if i == k => k - 1,
                            _ if i == k - 1 => k,
                            _ => i,
                        })
                    });
                }
            }
            if let Some(k) = remove {
                if let Some(g) = crate::model::remove_feature(&b.geom, k) {
                    b.geom = g;
                    geom_changed = true;
                    let k = k as u32;
                    crate::params::remap(&mut self.settings.bindings, body_id, |i| {
                        (i != k).then_some(if i > k { i - 1 } else { i })
                    });
                }
            }
        }
        let rounds = crate::model::round_sizes_mut(&mut b.geom);
        if !rounds.is_empty() && crate::ui::section(ui, tr("Edit features")) {
            for (i, (name, size)) in rounds.into_iter().enumerate() {
                ui.horizontal(|ui| {
                    // numbered by its step in History
                    let step = round_at.get(i).map_or(i + 1, |(at, _)| at[0] as usize + 1);
                    ui.label(format!("{} · {step}", tr(name)));
                    let now = *size;
                    let drag = egui::DragValue::new(size).speed(0.05).range(1e-4..=1e6);
                    let r = match round_at.get(i) {
                        Some((at, field)) => {
                            bindable(ui, now, drag, (at, field), &bind, &mut binds)
                        }
                        None => ui.add(drag),
                    };
                    track(&r, &mut geom_changed);
                });
            }
        }
        if let Some(prev) = crate::model::without_last_round(&b.geom) {
            if ui.button(tr("Remove last fillet / blend")).clicked() {
                let last = top_at[0];
                b.geom = prev;
                geom_changed = true;
                crate::params::remap(&mut self.settings.bindings, body_id, |i| {
                    (i != last).then_some(i)
                });
            }
        }

        // modelled threads: their size and length
        let threads = crate::thread::threads_mut(&mut b.geom);
        if !threads.is_empty() {
            ui.add_space(6.0);
            ui.label(egui::RichText::new(tr("Threads")).strong());
            for (k, t) in threads.into_iter().enumerate() {
                ui.horizontal(|ui| {
                    ui.label(format!("#{}", k + 1));
                    let kind = if t.external {
                        tr("external")
                    } else {
                        tr("internal")
                    };
                    egui::ComboBox::from_id_salt(("thread size", k))
                        .selected_text(format!("{} {kind}", t.name()))
                        .show_ui(ui, |ui| {
                            for (d, p) in nurbix_brep::thread::ISO_COARSE {
                                let label = format!("M{}x{}", d, p);
                                if ui
                                    .selectable_label(t.major == d && t.pitch == p, label)
                                    .clicked()
                                {
                                    t.set_size(d);
                                    geom_changed = true;
                                    self.edit_started = true;
                                }
                            }
                        });
                    let r = ui.add(
                        egui::DragValue::new(&mut t.length)
                            .speed(0.25)
                            .range(0.1..=1e5)
                            .prefix(tr("length ")),
                    );
                    track(&r, &mut geom_changed);
                    if let Some(why) = t.problem() {
                        ui.colored_label(egui::Color32::from_rgb(230, 80, 60), why);
                    }
                });
            }
        }

        // sketch tools inside boolean / fillet chains stay editable
        let mut edit_hole = None;
        let tools = sketch_tool_count(&b.geom);
        if tools > 0 {
            ui.add_space(6.0);
            ui.label(egui::RichText::new(tr("Sketch tools")).strong());
            for k in 0..tools {
                ui.horizontal(|ui| {
                    ui.label(format!("#{}", k + 1));
                    let at = tool_at.get(k).cloned().unwrap_or_default();
                    let tool = sketch_tool_mut(&mut b.geom, k);
                    // a hole made to a standard: its name, its depth, and its own window
                    if let Some(Geometry::Sketch { data, .. }) = tool {
                        if let Some(name) = data.hole.as_ref().map(|h| h.name()) {
                            ui.label(name);
                            let d = Arc::make_mut(data);
                            if let Some(depth) = d.hole.as_mut().and_then(|h| h.depth.as_mut()) {
                                let now = *depth;
                                let drag = egui::DragValue::new(depth)
                                    .speed(0.1)
                                    .range(1e-3..=1e6)
                                    .prefix(tr("depth "));
                                let r =
                                    bindable(ui, now, drag, (&at, "Hole depth"), &bind, &mut binds);
                                if r.changed() {
                                    crate::hole::refresh(d);
                                }
                                track(&r, &mut geom_changed);
                            }
                            if ui.button(tr("Edit hole…")).clicked() {
                                edit_hole = Some(k);
                            }
                            return;
                        }
                    }
                    if let Some(Geometry::Sketch { op, .. }) = sketch_tool_mut(&mut b.geom, k) {
                        let mut val = |ui: &mut egui::Ui,
                                       v: &mut f64,
                                       field: &str,
                                       make: &dyn Fn(egui::DragValue) -> egui::DragValue| {
                            let now = *v;
                            let drag = make(egui::DragValue::new(v));
                            let r = bindable(ui, now, drag, (&at, field), &bind, &mut binds);
                            track(&r, &mut geom_changed);
                        };
                        match op {
                            SketchOp::Extrude { depth } => {
                                val(ui, depth, "Depth", &|d| d.speed(0.1).prefix(tr("depth ")))
                            }
                            SketchOp::Helix { pitch, turns } => {
                                val(ui, pitch, "Pitch", &|d| d.speed(0.05).prefix(tr("pitch ")));
                                val(ui, turns, "Turns", &|d| d.speed(0.05).prefix(tr("turns ")));
                            }
                            SketchOp::Sweep { twist, scale, rise } => {
                                val(ui, rise, "Rise", &|d| d.speed(0.1).prefix(tr("rise ")));
                                val(ui, twist, "Twist (°)", &|d| {
                                    d.speed(0.5).prefix(tr("twist "))
                                });
                                val(ui, scale, "End scale", &|d| d.speed(0.01).prefix("× "));
                            }
                            SketchOp::Draft { depth, angle } => {
                                val(ui, depth, "Depth", &|d| d.speed(0.1).prefix(tr("depth ")));
                                val(ui, angle, "Draft (°)", &|d| d.speed(0.2).suffix("°"));
                            }
                            SketchOp::Roof { angle } => {
                                val(ui, angle, "Slope (°)", &|d| {
                                    d.speed(0.5).range(1.0..=89.0).suffix("°")
                                });
                            }
                            SketchOp::Pipe { radius, wall } => {
                                val(ui, radius, "Radius", &|d| d.speed(0.05).prefix("r "));
                                val(ui, wall, "Wall", &|d| d.speed(0.05).prefix(tr("wall ")));
                            }
                            SketchOp::Shell { depth, wall, .. } => {
                                val(ui, depth, "Depth", &|d| d.speed(0.1).prefix(tr("depth ")));
                                val(ui, wall, "Wall", &|d| d.speed(0.05).prefix(tr("wall ")));
                            }
                            SketchOp::Loft { depth, scale, .. } => {
                                val(ui, depth, "Depth", &|d| d.speed(0.1).prefix(tr("depth ")));
                                val(ui, scale, "End scale", &|d| d.speed(0.01).prefix("× "));
                            }
                            SketchOp::Revolve { angle, .. } => {
                                val(ui, angle, "Angle (°)", &|d| d.speed(1.0).suffix("°"))
                            }
                            SketchOp::Rib { thickness } => val(ui, thickness, "Thickness", &|d| {
                                d.speed(0.05).prefix(tr("rib "))
                            }),
                            SketchOp::Weldment { .. } => {}
                        }
                    }
                    if ui.button(tr("Edit sketch…")).clicked() {
                        open_tool = Some(k);
                    }
                });
            }
        }
        if binds.open_window {
            self.params_open = true;
        }
        if !binds.made.is_empty() {
            for (at, field, e) in binds.made {
                self.settings
                    .bindings
                    .retain(|x| !(x.body == body_id && x.at == at && x.field == field));
                if let Some(expr) = e {
                    self.settings.bindings.push(crate::doc::Binding {
                        body: body_id,
                        at,
                        field,
                        expr,
                    });
                }
            }
            self.dirty = true;
            self.params_dirty = true;
            self.edit_started = true;
        }

        if geom_changed {
            b.rev = rev;
        }
        if let Some(k) = open_tool {
            if let Some(Geometry::Sketch { data, op }) = sketch_tool_mut(&mut b.geom, k) {
                let mut session = SketchSession::new((**data).clone(), Some(id), *op);
                session.tool_index = Some(k);
                self.sketch = Some(session);
            }
        }
        if open_sketch {
            if let Geometry::Sketch { data, op } = &b.geom {
                self.sketch = Some(SketchSession::new((**data).clone(), Some(id), *op));
            }
        }
        if let Some(k) = edit_hole {
            self.open_hole_edit(id, k);
        }
        if edit {
            self.edit_started = true;
        }
        if geom_changed || look_changed {
            self.upload_pending = true;
        }

        // (the section's header shown only for a built body)
        let built = self.cache.get(id).cloned();
        if let Some(built) = built.filter(|_| crate::ui::section(ui, tr("Measurements"))) {
            let k = self
                .bodies
                .iter()
                .find(|b| b.id == id)
                .map_or(1.0, |b| b.xf.s);
            ui.label(tf!("Volume   {:.4}", built.volume * k * k * k));
            ui.label(tf!("Area     {:.4}", built.area * k * k));
            let mut density = self
                .bodies
                .iter()
                .find(|b| b.id == id)
                .map_or(1.0, |b| b.density);
            let before = density;
            ui.horizontal(|ui| {
                ui.label(tr("Material"));
                let current = material_name(density);
                egui::ComboBox::from_id_salt("material")
                    .selected_text(tr(current))
                    .show_ui(ui, |ui| {
                        for (name, d) in MATERIALS {
                            if ui.selectable_label(name == current, tr(name)).clicked() {
                                density = d;
                            }
                        }
                    });
            });
            ui.horizontal(|ui| {
                ui.label(tr("Density"));
                ui.add(
                    egui::DragValue::new(&mut density)
                        .speed(0.01)
                        .range(0.0..=1e6),
                );
            });
            if density != before {
                if let Some(b) = self.bodies.iter_mut().find(|b| b.id == id) {
                    b.density = density;
                }
                self.edit_started = true;
            }
            if let Some(why) = mate_problem(&self.bodies, id) {
                ui.colored_label(egui::Color32::LIGHT_RED, tf!("Mate problem: {}", tr(why)));
            }
            let mut stop_motion = false;
            let mut released = None;
            let mut study = None;
            let count = self
                .bodies
                .iter()
                .find(|b| b.id == id)
                .map_or(0, |b| b.mates.len());
            // the mates others can follow: (body, mate, kind, value)
            let leaders: Vec<(u64, usize, MateKind, f64)> = self
                .bodies
                .iter()
                .flat_map(|b| {
                    b.mates
                        .iter()
                        .enumerate()
                        .filter(|(_, m)| matches!(m.kind, MateKind::Slider | MateKind::Revolute))
                        .map(move |(k, m)| (b.id, k, m.kind, m.held_gap()))
                })
                .collect();
            for mi in 0..count {
                let Some(m) = self
                    .bodies
                    .iter_mut()
                    .find(|b| b.id == id)
                    .and_then(|b| b.mates.get_mut(mi))
                else {
                    break;
                };
                let before = (m.gap, m.twist, m.limits, m.along, m.follow.clone());
                let alone = count == 1;
                let face = m.kind == MateKind::Face;
                let angle = m.kind == MateKind::Angle;
                let slider = m.kind == MateKind::Slider;
                let hinge = m.kind == MateKind::Revolute;
                // a coupled mate's value is set by the mate it follows
                let coupled = m.follow.as_ref().is_some_and(|f| !f.sets_along(m.kind));
                ui.horizontal(|ui| {
                    ui.label(tf!("Mated to body {} ({})", m.to, tr(m.kind.label())));
                    if ui
                        .small_button("×")
                        .on_hover_text(tr("release this mate"))
                        .clicked()
                    {
                        released = Some(mi);
                    }
                });
                // what the mate holds as a number, if any
                let value = match m.kind {
                    MateKind::Face => Some("Mate gap"),
                    MateKind::Axis => Some("Axis offset"),
                    MateKind::Angle => Some("Face angle"),
                    MateKind::Slider => Some("Slide"),
                    MateKind::Flush => Some("Offset"),
                    MateKind::Tangent | MateKind::TangentPlane => Some("Radius"),
                    MateKind::Revolute => Some("Turn"),
                    MateKind::Parallel | MateKind::Perpendicular | MateKind::Ball => None,
                };
                let Some(value) = value else {
                    continue;
                };
                ui.horizontal(|ui| {
                    ui.label(tr(value));
                    let turn = angle || hinge;
                    let drag = egui::DragValue::new(&mut m.gap).speed(if turn { 0.5 } else { 0.05 });
                    let drag = if angle {
                        drag.range(0.0..=180.0).suffix("°")
                    } else if hinge {
                        drag.suffix("°")
                    } else {
                        drag
                    };
                    ui.add_enabled(!coupled, drag)
                        .on_hover_text(if hinge {
                            tr("turn about the anchor axis, relative to the anchor (all the way round)")
                        } else if angle {
                            tr("angle between the two face normals (180° = faces looking at each other, 0° = same direction)")
                        } else if face {
                            tr("distance left between the mated faces (negative sinks into the anchor)")
                        } else if slider {
                            tr("position along the anchor axis, from the anchor's axis point")
                        } else if m.kind == MateKind::Axis {
                            tr("distance between the two parallel axes")
                        } else if m.kind == MateKind::Flush {
                            tr("how far the face stands above the anchor face's plane")
                        } else {
                            tr("the radius of the cylinder lying on the face")
                        });
                });
                if slider && alone {
                    let mut t = m.twist.unwrap_or(0.0);
                    ui.horizontal(|ui| {
                        ui.label(tr("Slider turn"));
                        ui.add(egui::DragValue::new(&mut t).speed(0.5).suffix("°"))
                            .on_hover_text(tr(
                                "turn about the axis, relative to the anchor (held while sliding)",
                            ));
                    });
                    m.twist = Some(t);
                } else if face && alone {
                    if let Some(t) = m.twist.as_mut() {
                        ui.horizontal(|ui| {
                            ui.label(tr("Mate twist"));
                            ui.add(egui::DragValue::new(t).speed(0.5).suffix("°"))
                                .on_hover_text(tr(
                                    "turn about the face normal, relative to the anchor",
                                ));
                        });
                    }
                } else if m.kind == MateKind::Axis && alone && m.gap != 0.0 {
                    let mut t = m.twist.unwrap_or(0.0);
                    ui.horizontal(|ui| {
                        ui.label(tr("Offset angle"));
                        ui.add(egui::DragValue::new(&mut t).speed(0.5).suffix("°"))
                            .on_hover_text(tr("direction of the offset around the anchor axis"));
                    });
                    m.twist = Some(t);
                }
                if hinge && alone {
                    ui.horizontal(|ui| {
                        ui.label(tr("Along axis"));
                        ui.add_enabled(
                            !m.follow.as_ref().is_some_and(|f| f.sets_along(m.kind)),
                            egui::DragValue::new(&mut m.along).speed(0.05),
                        )
                        .on_hover_text(tr(
                            "position along the anchor axis, from the anchor's axis point",
                        ));
                    });
                }
                if slider || angle || hinge {
                    let mut on = m.limits.is_some();
                    let unit = if angle || hinge { "°" } else { "" };
                    let speed = if angle || hinge { 0.5 } else { 0.05 };
                    ui.horizontal(|ui| {
                        if ui
                            .checkbox(&mut on, tr("Limits"))
                            .on_hover_text(if angle {
                                tr("hold the angle within a range")
                            } else {
                                tr("hold the slide within a range")
                            })
                            .changed()
                        {
                            m.limits = on.then(|| {
                                if angle {
                                    [(m.gap - 30.0).max(0.0), (m.gap + 30.0).min(180.0)]
                                } else if hinge {
                                    [m.gap, m.gap + 360.0]
                                } else {
                                    [m.gap - 10.0, m.gap + 10.0]
                                }
                            });
                        }
                        if let Some(l) = m.limits.as_mut() {
                            ui.add(
                                egui::DragValue::new(&mut l[0])
                                    .speed(speed)
                                    .prefix(tr("min "))
                                    .suffix(unit),
                            );
                            ui.add(
                                egui::DragValue::new(&mut l[1])
                                    .speed(speed)
                                    .prefix(tr("max "))
                                    .suffix(unit),
                            );
                            if angle {
                                *l = l.map(|v| v.clamp(0.0, 180.0));
                            }
                            if l[0] > l[1] {
                                l.swap(0, 1);
                            }
                        }
                    });
                    if let Some([lo, hi]) = m.limits {
                        m.gap = m.gap.clamp(lo, hi);
                        let mut moving = self.mate_motion.is_some_and(|(b, ..)| b == id);
                        if ui
                            .checkbox(&mut moving, tr("Move between limits"))
                            .on_hover_text(tr(
                                "run the mate back and forth between its limits (view only)",
                            ))
                            .changed()
                        {
                            self.mate_motion = moving.then(|| {
                                // start where it stands: the phase whose position is the gap
                                let x = if hi > lo {
                                    (m.gap - lo) / (hi - lo)
                                } else {
                                    0.0
                                };
                                let phase = (1.0 - 2.0 * x).clamp(-1.0f64, 1.0).acos();
                                let now = ui.ctx().input(|i| i.time);
                                (id, now - phase / std::f64::consts::TAU * MATE_PERIOD, m.gap)
                            });
                            if !moving {
                                stop_motion = true;
                            }
                        }
                        ui.horizontal(|ui| {
                            if ui
                                .button(tr("Motion study"))
                                .on_hover_text(tr(
                                    "drive the mate from limit to limit in steps: overlaps of the \
                                     visible bodies at each step, and the paths of their middles",
                                ))
                                .clicked()
                            {
                                study = Some(mi);
                            }
                            ui.add(
                                egui::DragValue::new(&mut self.motion_steps)
                                    .range(2..=500)
                                    .suffix(tr(" steps")),
                            );
                        });
                    }
                }
                if slider || hinge {
                    coupling_ui(ui, mi, (id, m), &leaders);
                }
                if (m.gap, m.twist, m.limits, m.along, m.follow.clone()) != before
                    && self.mate_motion.is_none()
                {
                    self.edit_started = true;
                    self.upload_pending = true;
                }
            }
            if let Some(mi) = released {
                if let Some(b) = self.bodies.iter_mut().find(|b| b.id == id) {
                    b.mates.remove(mi);
                }
                self.edit_started = true;
                self.upload_pending = true;
            }
            if stop_motion {
                self.stop_mate_motion();
            }
            if let Some(mi) = study {
                self.run_motion_study(id, mi);
            }
            ui.label(tf!("Mass     {:.4}", built.volume * k * k * k * density))
            .on_hover_text(tr("volume x density; grams when the model is in mm and the density in g/mm³ (the material presets)"));
            let size = (built.bounds.1 - built.bounds.0) * k;
            ui.label(tf!(
                "Size     {:.3} × {:.3} × {:.3}",
                size.x,
                size.y,
                size.z
            ));
            if let (Some(c), Some(b)) = (built.centroid, self.bodies.iter().find(|b| b.id == id)) {
                let w = b.world_xform().point(c);
                ui.label(tf!("Centroid  {:.3}, {:.3}, {:.3}", w.x, w.y, w.z));
            }
            if let Some(m) = built.moments {
                // mass x length²: the size factor enters to the fifth power
                let f = k.powi(5) * density;
                ui.label(tf!(
                    "Inertia   {:.4}, {:.4}, {:.4}",
                    m[0] * f,
                    m[1] * f,
                    m[2] * f
                ))
                .on_hover_text(tr("principal moments about the centre of mass"));
            }
            if let (Some(t), Some(b)) = (built.inertia, self.bodies.iter().find(|b| b.id == id)) {
                // I_world = R I Rᵀ (the rotation of the body's placement)
                let r = b.world_xform().r;
                let f = k.powi(5) * density;
                let mut w = [[0.0f64; 3]; 3];
                for (i, row) in w.iter_mut().enumerate() {
                    for (j, e) in row.iter_mut().enumerate() {
                        for a in 0..3 {
                            for c in 0..3 {
                                *e += r[i][a] * t[a][c] * r[j][c];
                            }
                        }
                        *e *= f;
                    }
                }
                ui.label(format!(
                    "I xx {:.4}  yy {:.4}  zz {:.4}",
                    w[0][0], w[1][1], w[2][2]
                ))
                .on_hover_text(tr("inertia tensor about the centre of mass, world axes"));
                ui.label(format!(
                    "I xy {:.4}  xz {:.4}  yz {:.4}",
                    w[0][1], w[0][2], w[1][2]
                ));
            }
            ui.label(tf!("Triangles {}", built.mesh.triangles.len()));
            if built.failed_faces > 0 {
                ui.colored_label(
                    Color32::from_rgb(230, 160, 60),
                    tf!("{} faces could not be meshed", built.failed_faces),
                );
            }
        }
    }

    fn viewport_ui(&mut self, ui: &mut egui::Ui) {
        let avail = ui.available_size();
        let (rect, resp) = ui.allocate_exact_size(avail, Sense::click_and_drag());
        crate::ui::set_viewport_rect(ui.ctx(), rect);
        let aspect = rect.width() / rect.height().max(1.0);
        self.view_aspect = aspect as f64;

        // --- navigation ---
        self.step_view_turn(ui, resp.dragged());
        let shift = ui.input(|i| i.modifiers.shift);
        let d = resp.drag_delta();
        if resp.dragged_by(PointerButton::Middle)
            || resp.dragged_by(PointerButton::Secondary)
            || (resp.dragged_by(PointerButton::Primary) && shift)
        {
            self.camera
                .pan(d.x as f64, d.y as f64, rect.height() as f64);
        } else if resp.dragged_by(PointerButton::Primary) {
            self.camera.orbit(d.x as f64, d.y as f64);
        }
        if resp.hovered() {
            let scroll = ui.input(|i| i.smooth_scroll_delta.y);
            if scroll != 0.0 {
                self.camera.zoom(scroll as f64);
            }
        }

        // --- picking ---
        if resp.clicked_by(PointerButton::Primary) && self.face_mode {
            if let Some(p) = resp.interact_pointer_pos() {
                let nx = ((p.x - rect.left()) / rect.width() * 2.0 - 1.0) as f64;
                let ny = (1.0 - (p.y - rect.top()) / rect.height() * 2.0) as f64;
                let (o, dir) = self.camera.ray(nx, ny, aspect as f64);
                let hit = pick_face(&self.shown_bodies(), &self.cache, o, dir);
                self.face_hit = hit.map(|(_, _, p)| p);
                self.selected_face = hit.map(|(id, f, _)| (id, f));
                if let Some((id, _)) = self.selected_face {
                    self.selected = Some(id);
                }
                self.upload_pending = true;
            }
        } else if resp.clicked_by(PointerButton::Primary) && self.measure_mode {
            if let Some(p) = resp.interact_pointer_pos() {
                let nx = ((p.x - rect.left()) / rect.width() * 2.0 - 1.0) as f64;
                let ny = (1.0 - (p.y - rect.top()) / rect.height() * 2.0) as f64;
                let (o, dir) = self.camera.ray(nx, ny, aspect as f64);
                // corners and edges win over the surface point behind them
                let (w, h) = (rect.width() as f64, rect.height() as f64);
                let cam = self.camera.clone();
                let project = move |v: nurbix_nurbs::Vec3| cam.project(v, w, h);
                let cursor = [(p.x - rect.left()) as f64, (p.y - rect.top()) as f64];
                let shown = self.shown_bodies();
                let snapped = pick_snap(&shown, &self.cache, &project, cursor, 12.0, 6.0);
                let hit =
                    snapped.or_else(|| pick_hit(&shown, &self.cache, o, dir).map(|(_, pt)| pt));
                drop(shown);
                if let Some(pt) = hit {
                    if self.measure.len() >= 3 {
                        self.measure.clear();
                    }
                    self.measure.push(pt);
                }
            }
        } else if resp.clicked_by(PointerButton::Primary) && self.edge_mode {
            if let Some(p) = resp.interact_pointer_pos() {
                let (w, h) = (rect.width() as f64, rect.height() as f64);
                let cam = self.camera.clone();
                let project = move |v: nurbix_nurbs::Vec3| cam.project(v, w, h);
                let cursor = [(p.x - rect.left()) as f64, (p.y - rect.top()) as f64];
                let hit = pick_edge(&self.shown_bodies(), &self.cache, &project, cursor, 7.0);
                // Shift+click collects the edge as a curve for surfaces, Ctrl+click adds it
                // to (or takes it from) the picked edges
                let collect = ui.input(|i| i.modifiers.shift);
                let add = ui.input(|i| i.modifiers.command);
                if collect {
                    if let Some((id, ei)) = hit {
                        self.pick_curve(id, ei);
                    }
                } else if add {
                    if let Some((id, ei)) = hit {
                        self.toggle_edge(id, ei);
                    }
                    self.selected_corner = None;
                } else {
                    self.selected_edge = hit;
                    self.edge_set = None;
                    self.selected_corner = None;
                }
                if let Some((id, _)) = hit.filter(|_| add && !collect) {
                    self.selected = Some(id);
                }
                if let Some((id, ei)) = hit.filter(|_| !collect && !add) {
                    self.selected = Some(id);
                    // clicking close to an end of the edge picks that corner as well
                    let wx = self
                        .shown_bodies()
                        .iter()
                        .find(|b| b.id == id)
                        .map(|b| b.world_xform());
                    if let (Some(wx), Some(poly)) =
                        (wx, self.cache.get(id).and_then(|c| c.edge_polys.get(ei)))
                    {
                        let ends = [poly.first().copied(), poly.last().copied()];
                        let nearest = ends
                            .into_iter()
                            .flatten()
                            .filter_map(|v| {
                                let s = project(wx.point(v))?;
                                let d = (s[0] - cursor[0]).hypot(s[1] - cursor[1]);
                                (d <= 16.0).then_some((d, v))
                            })
                            .min_by(|a, b| a.0.total_cmp(&b.0));
                        if let Some((_, v)) = nearest {
                            self.selected_corner = Some((id, [v.x, v.y, v.z]));
                            self.status = tr("Corner picked: Modify > Round corner…").into();
                        }
                    }
                }
                self.upload_pending = true;
            }
        } else if resp.clicked_by(PointerButton::Primary) {
            if let Some(p) = resp.interact_pointer_pos() {
                let nx = ((p.x - rect.left()) / rect.width() * 2.0 - 1.0) as f64;
                let ny = (1.0 - (p.y - rect.top()) / rect.height() * 2.0) as f64;
                let (o, dir) = self.camera.ray(nx, ny, aspect as f64);
                let hit = pick(&self.shown_bodies(), &self.cache, o, dir);
                if hit != self.selected {
                    self.selected = hit;
                    self.upload_pending = true;
                }
            }
        }

        // --- scene upload & draw ---
        if self.upload_pending || self.scene.is_none() {
            if self.analysis == Analysis::Draft {
                let key = self.draft_fingerprint();
                if key != self.draft_key {
                    self.curv.retain(|k, _| k.2 != Analysis::Draft);
                    self.draft_key = key;
                }
            }
            fill_curvature(
                &self.bodies,
                &self.cache,
                self.analysis,
                self.draft_params(),
                &mut self.curv,
            );
            let several = self.picked_edges().filter(|(_, set)| set.len() > 1);
            let picked = several.or_else(|| {
                self.selected_edge
                    .map(|(id, ei)| match &self.round_chain_edges {
                        Some(((cid, cei, _), chain)) if (*cid, *cei) == (id, ei) => {
                            (id, chain.clone())
                        }
                        _ => (id, vec![ei]),
                    })
            });
            let mut scene = assemble_scene(
                &self.shown_bodies(),
                &self.cache,
                self.selected,
                picked.as_ref().map(|(id, v)| (*id, v.as_slice())),
                self.selected_face,
                self.analysis,
                &self.curv,
                &self.pmi,
                self.pmi_pick,
                self.pmi_view
                    .filter(|(id, vi)| self.pmi.get(id).is_some_and(|p| *vi < p.views.len())),
            );
            // on a light backdrop the grid's grey lines are drawn lighter (the axes keep theirs)
            if self.theme.mode == crate::ui::theme::Mode::Light {
                for v in scene.grid.iter_mut() {
                    if (v.color[1] - v.color[0]).abs() < 0.05 {
                        v.color = v.color.map(|c| 1.0 - (1.0 - c) * 0.42);
                    }
                }
            }
            // the overlaps of the last interference check, seen through the bodies
            if let (true, Some((key, report))) = (self.interference_open, &self.clash) {
                if *key == self.bodies_fingerprint() {
                    for (i, c) in report.clashes.iter().enumerate() {
                        let color = if self.clash_pick == Some(i) {
                            [1.0, 0.85, 0.15]
                        } else {
                            [0.95, 0.18, 0.12]
                        };
                        push_flat(
                            &mut scene.overlay_tris,
                            &mut scene.overlay_indices,
                            &c.mesh,
                            color,
                        );
                    }
                }
            }
            // reference planes, axes and points, sized to the model
            let (size, mid) = world_bounds(&self.bodies, &self.cache, true)
                .map_or((50.0, nurbix_nurbs::Vec3::ZERO), |(lo, hi)| {
                    ((hi - lo).length() * 0.6, (lo + hi) * 0.5)
                });
            for r in self.settings.references.iter().filter(|r| r.visible) {
                scene.ref_lines.extend(r.kind.lines(size.max(20.0), mid));
            }
            // cosmetic threads: a ring at the major diameter around each tapped hole's mouth
            for b in self.shown_bodies().iter().filter(|b| b.visible) {
                for h in crate::hole::notes(&b.geom, &b.world_xform()) {
                    scene.ref_lines.extend(thread_ring(&h));
                }
            }
            self.scene = Some(Arc::new(scene));
            self.scene_gen += 1;
        }
        self.upload_pending = false;

        let (f, r, u) = self.camera.basis();
        let key = (-f) * 0.7 + r * -0.5 + u * 0.8;
        let eye = self.camera.eye();
        let uniforms = Uniforms {
            view_proj: self.camera.view_proj(aspect),
            eye: [
                eye.x as f32,
                eye.y as f32,
                eye.z as f32,
                if self.zebra { 2.0 } else { 1.0 },
            ],
            light: [
                key.x as f32,
                key.y as f32,
                key.z as f32,
                if self.section.is_some() { 1.0 } else { 0.0 },
            ],
            clip: match self.section {
                Some((axis, offset, flip)) => {
                    let s = if flip { -1.0 } else { 1.0 };
                    let mut n = [0.0f32; 4];
                    n[axis.min(2)] = s as f32;
                    n[3] = (s * offset) as f32;
                    n
                }
                None => [0.0; 4],
            },
        };
        {
            let pal = crate::ui::palette(ui.ctx());
            crate::ui::theme::gradient(ui.painter(), rect, pal.view_top, pal.view_bottom);
        }
        self.last_view_proj = uniforms.view_proj;
        self.last_height_px = rect.height() * ui.ctx().pixels_per_point();
        ui.painter().add(egui_wgpu::Callback::new_paint_callback(
            rect,
            ViewCallback {
                uniforms,
                scene: self.scene.clone(),
                scene_gen: self.scene_gen,
                show_faces: self.show_faces,
                show_edges: self.show_edges,
                show_grid: self.show_grid,
                show_pmi: self.show_pmi,
                lod: self.lod,
                height_px: rect.height() * ui.ctx().pixels_per_point(),
            },
        ));

        self.draw_curves(ui, rect);
        self.draw_toolpaths(ui, rect);
        self.draw_cut2d(ui, rect);
        self.draw_deviation(ui, rect);
        self.draw_gcode(ui, rect);
        self.draw_motion_paths(ui, rect);
        self.draw_parting_line(ui, rect);
        self.fea_legend(ui, rect);
        self.draw_mode_shape(ui, rect);

        // --- measurement overlay ---
        if self.measure_mode {
            let painter = ui.painter_at(rect);
            let proj = |v: nurbix_nurbs::Vec3| {
                self.camera
                    .project(v, rect.width() as f64, rect.height() as f64)
                    .map(|p| Pos2::new(rect.left() + p[0] as f32, rect.top() + p[1] as f32))
            };
            let col = Color32::from_rgb(255, 230, 90);
            let pts: Vec<Pos2> = self.measure.iter().filter_map(|v| proj(*v)).collect();
            for p in &pts {
                painter.circle_filled(*p, 4.0, col);
            }
            if self.measure.len() >= 2 {
                let label = |painter: &egui::Painter, at: Pos2, text: String| {
                    let galley =
                        painter.layout_no_wrap(text, egui::FontId::proportional(13.0), col);
                    let r = egui::Align2::CENTER_BOTTOM
                        .anchor_size(at, galley.size())
                        .expand(4.0);
                    painter.rect_filled(r, 4.0, Color32::from_black_alpha(190));
                    painter.galley(r.shrink(4.0).min, galley, col);
                };
                for (i, w) in self.measure.windows(2).enumerate() {
                    let (a, b) = (w[0], w[1]);
                    if let (Some(pa), Some(pb)) = (proj(a), proj(b)) {
                        painter.line_segment([pa, pb], Stroke::new(1.5_f32, col));
                        let d = b - a;
                        let text = if i == 0 {
                            format!(
                                "{:.3}  (Δx {:.3}, Δy {:.3}, Δz {:.3})",
                                d.length(),
                                d.x,
                                d.y,
                                d.z
                            )
                        } else {
                            format!("{:.3}", d.length())
                        };
                        let mid = Pos2::new((pa.x + pb.x) * 0.5, (pa.y + pb.y) * 0.5 - 14.0);
                        label(&painter, mid, text);
                    }
                }
                if let [a, b, c] = self.measure[..] {
                    if let (Some(pb), Some(angle)) = (proj(b), angle_at(a, b, c)) {
                        label(
                            &painter,
                            Pos2::new(pb.x, pb.y + 28.0),
                            tf!("angle {:.2}°", angle.to_degrees()),
                        );
                    }
                }
            } else {
                painter.text(
                    rect.left_top() + Vec2::new(12.0, 10.0),
                    egui::Align2::LEFT_TOP,
                    if self.measure.is_empty() {
                        tr("Measure: click the first point")
                    } else {
                        tr("Measure: click the second point (a third gives the angle)")
                    },
                    egui::FontId::proportional(13.0),
                    col,
                );
            }
        }

        // --- axis gizmo ---
        let painter = ui.painter_at(rect);
        let origin = Pos2::new(rect.left() + 56.0, rect.bottom() - 56.0);
        for (axis, color, label) in [
            (
                Vec3::new(1.0, 0.0, 0.0),
                Color32::from_rgb(230, 80, 80),
                "X",
            ),
            (
                Vec3::new(0.0, 1.0, 0.0),
                Color32::from_rgb(110, 200, 90),
                "Y",
            ),
            (
                Vec3::new(0.0, 0.0, 1.0),
                Color32::from_rgb(90, 140, 240),
                "Z",
            ),
        ] {
            let v = Vec2::new(axis.dot(r) as f32, -(axis.dot(u) as f32)) * 34.0;
            painter.line_segment([origin, origin + v], Stroke::new(2.5_f32, color));
            painter.text(
                origin + v * 1.3,
                egui::Align2::CENTER_CENTER,
                label,
                egui::FontId::proportional(13.0),
                color,
            );
        }
        if rect.width() >= 1000.0 {
            painter.text(
                rect.right_bottom() + Vec2::new(-12.0, -10.0),
                egui::Align2::RIGHT_BOTTOM,
                tr("LMB orbit · MMB/RMB/Shift+LMB pan · wheel zoom · F fit"),
                egui::FontId::proportional(11.0),
                crate::ui::palette(ui.ctx()).text_faint,
            );
        }
        self.view_cube(ui, rect);
        self.view_bar(ui, rect);
        self.welcome_ui(ui, rect);
    }

    fn boolean_dialog_ui(&mut self, ctx: &egui::Context) {
        let Some((mut a, mut b, mut op)) = self.bool_dialog else {
            return;
        };
        let names: Vec<(u64, String)> =
            self.bodies.iter().map(|x| (x.id, x.name.clone())).collect();
        let name_of = |id: Option<u64>| {
            id.and_then(|i| names.iter().find(|n| n.0 == i))
                .map_or("— choose —".to_string(), |n| n.1.clone())
        };
        let (mut apply, mut close) = (false, false);
        crate::ui::task_window(ctx, tr("Boolean"))
            .collapsible(false)
            .resizable(false)
            .show(ctx, |ui| {
                for (label, slot) in [("Target (A)", &mut a), ("Tool (B)", &mut b)] {
                    egui::ComboBox::from_label(tr(label))
                        .selected_text(name_of(*slot))
                        .show_ui(ui, |ui| {
                            for (id, n) in &names {
                                ui.selectable_value(slot, Some(*id), n);
                            }
                        });
                }
                ui.horizontal(|ui| {
                    ui.radio_value(&mut op, BoolOp::Union, tr("Union"));
                    ui.radio_value(&mut op, BoolOp::Subtract, tr("Subtract (A − B)"));
                    ui.radio_value(&mut op, BoolOp::Intersect, tr("Intersect"));
                });
                ui.horizontal(|ui| {
                    apply = ui
                        .add_enabled(
                            a.is_some() && b.is_some() && a != b,
                            egui::Button::new(tr("Apply")),
                        )
                        .clicked();
                    close = ui.button(tr("Close")).clicked();
                });
            });
        self.bool_dialog = if close { None } else { Some((a, b, op)) };
        if apply {
            if let (Some(a), Some(b)) = (a, b) {
                self.apply_boolean(a, b, op);
            }
        }
    }

    /// World-space outlines of the section plane `axis = offset` over the visible bodies.
    fn section_outlines(&self, axis: usize, offset: f64) -> Vec<Vec<nurbix_nurbs::Vec3>> {
        let mut n = nurbix_nurbs::Vec3::ZERO;
        match axis {
            0 => n.x = 1.0,
            1 => n.y = 1.0,
            _ => n.z = 1.0,
        }
        let mut loops = Vec::new();
        for b in self.bodies.iter().filter(|b| b.visible) {
            let wx = b.world_xform();
            if let Some(built) = self.cache.get(b.id) {
                loops.extend(built.mesh.section_loops(n, offset, |p| wx.point(p)));
            }
        }
        loops
    }

    /// Starts a sketch on the XY plane holding the lines, arcs and circles of a DXF or DWG file.
    fn import_dxf_sketch(&mut self, path: &std::path::Path) {
        let dwg = path
            .extension()
            .is_some_and(|e| e.eq_ignore_ascii_case("dwg"));
        let result = std::fs::read(path)
            .map_err(|e| e.to_string())
            .and_then(|bytes| {
                if dwg {
                    nurbix_dwg::read_dwg(&bytes).map(|d| crate::dxfin::from_dwg(&d))
                } else {
                    crate::dxfin::read_dxf(&String::from_utf8_lossy(&bytes))
                }
            });
        match result {
            Ok(d) if d.lines + d.arcs + d.circles + d.ellipses + d.splines == 0 => {
                self.status = tf!("{} — nothing to sketch", d.summary());
            }
            Ok(d) => {
                self.status = tf!(
                    "{}: pick a plane and an operation, then Finish sketch",
                    d.summary()
                );
                self.sketch = Some(SketchSession::new(
                    d.data,
                    None,
                    SketchOp::Extrude { depth: 5.0 },
                ));
            }
            Err(e) => self.status = tf!("{} import failed: {}", if dwg { "DWG" } else { "DXF" }, e),
        }
    }

    /// Starts a sketch on the section plane holding the cut outlines.
    fn sketch_from_section(&mut self, axis: usize, offset: f64) {
        let loops = self.section_outlines(axis, offset);
        if loops.is_empty() {
            self.status = tr("The section plane cuts nothing").into();
            return;
        }
        let data = crate::sectionio::to_sketch(
            axis,
            offset,
            &crate::sectionio::project_loops(axis, &loops),
        );
        self.sketch = Some(SketchSession::new(
            data,
            None,
            SketchOp::Extrude { depth: 5.0 },
        ));
        self.section = None;
        self.status = tr("Sketch from section: edit the outlines, then Finish").into();
    }

    /// Writes the outlines of the current section plane as an SVG or DXF drawing.
    fn export_section(&mut self, axis: usize, offset: f64, dxf: bool) {
        let loops = self.section_outlines(axis, offset);
        if loops.is_empty() {
            self.status = tr("The section plane cuts nothing").into();
            return;
        }
        let loops = crate::sectionio::project_loops(axis, &loops);
        let (ext, name) = if dxf { ("dxf", "DXF") } else { ("svg", "SVG") };
        let Some(path) = rfd::FileDialog::new()
            .add_filter(name, &[ext])
            .set_file_name(format!("section.{ext}"))
            .save_file()
        else {
            return;
        };
        let text = if dxf {
            crate::sectionio::to_dxf(&loops)
        } else {
            crate::sectionio::to_svg(&loops)
        };
        self.status = match std::fs::write(&path, text) {
            Ok(()) => tf!("Exported {} outlines to {}", loops.len(), path.display()),
            Err(e) => tf!("Export failed: {}", e),
        };
    }

    /// Mass of a body in the model's units (volume × density), if it is built.
    fn body_mass(&self, b: &Body) -> Option<f64> {
        let built = self.cache.get(b.id)?;
        let k = b.xf.s;
        Some(built.volume * k * k * k * b.density)
    }

    /// Moves the mate run between its limits to where it is now in its period.
    /// The flat pattern of sheet metal body `id`: a new body beside it, or a DXF of its
    /// outline and bend lines.
    fn flat_pattern(&mut self, id: u64, as_body: bool) {
        let Some(b) = self.bodies.iter().find(|b| b.id == id) else {
            return;
        };
        let Geometry::SheetMetal(s) = &b.geom else {
            return;
        };
        let (s, name, pos, xf, rot) = (s.clone(), b.name.clone(), b.pos, b.xf, b.rot);
        if as_body {
            match s.flat_part() {
                Ok(part) => {
                    let before = self.bodies.clone();
                    let (lo, hi) = part.bounds().unwrap_or((Vec3::ZERO, Vec3::ZERO));
                    // beside the part, clear of its flanges (in the base's plane: a sheet made
                    // on a sketch's plane keeps its flat pattern there)
                    let shift = -(hi.y - lo.y) - 30.0 - lo.y;
                    let plain = xf.is_identity() && rot == [0.0; 3];
                    let at = if plain {
                        [pos[0], pos[1] + shift, pos[2]]
                    } else {
                        pos
                    };
                    let new = self.add(Geometry::Brep(Arc::new(part)), at);
                    if let Some(nb) = self.bodies.iter_mut().find(|x| x.id == new) {
                        nb.name = format!("{name} flat");
                        if !plain {
                            nb.xf = nurbix_brep::Xform::translation(Vec3::new(0.0, shift, 0.0))
                                .then(&xf);
                            nb.rot = rot;
                        }
                    }
                    self.push_undo(before);
                    self.status = tf!("Flat pattern of {} added", name);
                }
                Err(e) => self.status = tf!("Flat pattern: {}", e),
            }
            return;
        }
        let flat = match s.flat() {
            Ok(f) => f,
            Err(e) => {
                self.status = tf!("Flat pattern: {}", e);
                return;
            }
        };
        let Some(path) = rfd::FileDialog::new()
            .add_filter("DXF", &["dxf"])
            .set_file_name("flat.dxf")
            .save_file()
        else {
            return;
        };
        self.status = match std::fs::write(&path, flat.to_dxf()) {
            Ok(()) => tf!("Flat pattern written to {}", path.display()),
            Err(e) => tf!("Export failed: {}", e),
        };
    }

    /// Give body `i` the mate `mate`. A body with no other mate goes where the mate puts it
    /// (`placed`: on the anchor's own point); one held by others settles with them all.
    fn give_mate(&mut self, i: usize, mate: Mate, placed: Option<Body>) {
        let others = self.bodies[i]
            .mates
            .iter()
            .any(|m| !(m.kind == mate.kind && m.to == mate.to));
        if let Some(p) = placed.filter(|_| !others) {
            self.bodies[i] = Body {
                mates: Vec::new(),
                ..p
            };
        }
        self.bodies[i].add_mate(mate);
        solve_mates(&mut self.bodies);
    }

    fn run_mate_motion(&mut self, ctx: &egui::Context) {
        let Some((id, t0, _)) = self.mate_motion else {
            return;
        };
        let now = ctx.input(|i| i.time);
        match self
            .bodies
            .iter_mut()
            .find(|b| b.id == id)
            .and_then(|b| b.mates.iter_mut().find(|m| m.limits.is_some()))
        {
            Some(Mate {
                limits: Some([lo, hi]),
                gap,
                ..
            }) => {
                let phase = (now - t0) / MATE_PERIOD * std::f64::consts::TAU;
                *gap = *lo + (*hi - *lo) * 0.5 * (1.0 - phase.cos());
                ctx.request_repaint();
            }
            _ => self.mate_motion = None,
        }
    }

    /// Stops the mate run between its limits, the body back where it stood.
    fn stop_mate_motion(&mut self) {
        if let Some((id, _, gap)) = self.mate_motion.take() {
            if let Some(m) = self
                .bodies
                .iter_mut()
                .find(|b| b.id == id)
                .and_then(|b| b.mates.iter_mut().find(|m| m.limits.is_some()))
            {
                m.gap = gap;
            }
            self.upload_pending = true;
        }
    }

    /// Runs a motion study of mate `mate` of body `id` and opens its window.
    fn run_motion_study(&mut self, id: u64, mate: usize) {
        self.stop_mate_motion();
        self.close_motion_study();
        refresh_cache(&self.bodies, &mut self.cache);
        let t = std::time::Instant::now();
        match crate::model::motion_study(&self.bodies, &self.cache, id, mate, self.motion_steps) {
            Ok(steps) => {
                let before = self
                    .bodies
                    .iter()
                    .find(|b| b.id == id)
                    .and_then(|b| b.mates.get(mate))
                    .map_or(0.0, |m| m.gap);
                let hits = steps.iter().filter(|s| !s.clashes.is_empty()).count();
                self.status = tf!(
                    "Motion study: {} steps, overlaps at {}, in {:.1} s",
                    steps.len(),
                    hits,
                    t.elapsed().as_secs_f64()
                );
                self.motion = Some(MotionStudy {
                    body: id,
                    mate,
                    steps,
                    before,
                    shown: 0,
                });
            }
            Err(e) => self.status = tf!("Motion study failed: {}", e),
        }
    }

    /// Closes the motion study, the mate back at its value before it.
    fn close_motion_study(&mut self) {
        if let Some(st) = self.motion.take() {
            if let Some(m) = self
                .bodies
                .iter_mut()
                .find(|b| b.id == st.body)
                .and_then(|b| b.mates.get_mut(st.mate))
            {
                m.gap = st.before;
            }
            self.upload_pending = true;
        }
    }

    /// The motion study's window: what overlaps when, and a step to look at.
    fn motion_study_ui(&mut self, ctx: &egui::Context) {
        let Some(st) = &mut self.motion else {
            return;
        };
        let name = |id: u64| {
            self.bodies
                .iter()
                .find(|b| b.id == id)
                .map_or(format!("#{id}"), |b| b.name.clone())
        };
        // each overlapping pair: at how many steps, and over which values
        let mut pairs: Vec<((u64, u64), usize, f64, f64)> = Vec::new();
        for s in &st.steps {
            for &(a, b, _) in &s.clashes {
                match pairs.iter_mut().find(|p| p.0 == (a, b)) {
                    Some(p) => {
                        p.1 += 1;
                        p.3 = s.value;
                    }
                    None => pairs.push(((a, b), 1, s.value, s.value)),
                }
            }
        }
        let (mut close, mut show) = (false, None);
        let n = st.steps.len();
        crate::ui::task_window(ctx, tr("Motion study"))
            .collapsible(false)
            .resizable(false)
            .show(ctx, |ui| {
                ui.label(tf!(
                    "{} steps from {:.3} to {:.3}",
                    n,
                    st.steps[0].value,
                    st.steps[n - 1].value
                ));
                if pairs.is_empty() {
                    ui.label(tr("No overlaps at any step."));
                }
                for ((a, b), count, from, to) in &pairs {
                    let text = if *count == n {
                        tf!(
                            "{} and {}: overlap at every step (a fit?)",
                            name(*a),
                            name(*b)
                        )
                    } else {
                        tf!(
                            "{} and {}: collide at {} steps, {:.3} to {:.3}",
                            name(*a),
                            name(*b),
                            count,
                            from,
                            to
                        )
                    };
                    ui.label(text);
                }
                let mut k = st.shown;
                ui.horizontal(|ui| {
                    ui.label(tr("Step"));
                    if ui.add(egui::Slider::new(&mut k, 0..=n - 1)).changed() {
                        show = Some(k);
                    }
                });
                let s = &st.steps[st.shown];
                ui.weak(tf!(
                    "value {:.3}; {} overlapping pairs, {:.3} mm³ in all",
                    s.value,
                    s.clashes.len(),
                    s.clashes.iter().map(|c| c.2).sum::<f64>()
                ));
                close = ui.button(tr("Close")).clicked();
            });
        if let Some(k) = show {
            st.shown = k;
            let value = st.steps[k].value;
            let (body, mate) = (st.body, st.mate);
            if let Some(m) = self
                .bodies
                .iter_mut()
                .find(|b| b.id == body)
                .and_then(|b| b.mates.get_mut(mate))
            {
                m.gap = value;
            }
            self.upload_pending = true;
        }
        if close {
            self.close_motion_study();
        }
    }

    /// The paths of the middles of the bodies a motion study moves.
    fn draw_motion_paths(&self, ui: &egui::Ui, rect: egui::Rect) {
        let Some(st) = &self.motion else { return };
        let painter = ui.painter_at(rect);
        // a step collides when a pair overlaps there that does not overlap at every step
        let always: Vec<(u64, u64)> = st.steps[0]
            .clashes
            .iter()
            .map(|c| (c.0, c.1))
            .filter(|p| {
                st.steps
                    .iter()
                    .all(|s| s.clashes.iter().any(|c| (c.0, c.1) == *p))
            })
            .collect();
        let collides = |k: usize| {
            st.steps[k]
                .clashes
                .iter()
                .any(|c| !always.contains(&(c.0, c.1)))
        };
        let ids: Vec<u64> = st.steps[0].centres.iter().map(|c| c.0).collect();
        for id in ids {
            let pts: Vec<nurbix_nurbs::Vec3> = st
                .steps
                .iter()
                .filter_map(|s| s.centres.iter().find(|c| c.0 == id).map(|c| c.1))
                .collect();
            if pts.windows(2).all(|w| (w[1] - w[0]).length() < 1e-9) {
                continue;
            }
            let scr: Vec<egui::Pos2> = pts
                .iter()
                .filter_map(|p| {
                    self.camera
                        .project(*p, rect.width() as f64, rect.height() as f64)
                        .map(|q| {
                            egui::Pos2::new(rect.left() + q[0] as f32, rect.top() + q[1] as f32)
                        })
                })
                .collect();
            let col = egui::Color32::from_rgb(255, 210, 70);
            painter.add(egui::Shape::line(scr.clone(), egui::Stroke::new(2.0, col)));
            for (k, q) in scr.iter().enumerate() {
                let c = if collides(k) {
                    egui::Color32::from_rgb(255, 80, 70)
                } else {
                    col
                };
                painter.circle_filled(*q, if k == st.shown { 5.0 } else { 2.5 }, c);
            }
        }
    }

    /// Opens Modify ▸ Split body for the selected body: a cut across X through its middle.
    fn open_split(&mut self) {
        let Some(id) = self.selected else {
            return;
        };
        refresh_cache(&self.bodies, &mut self.cache);
        let mid = self
            .bodies
            .iter()
            .find(|b| b.id == id)
            .zip(self.cache.get(id))
            .map_or(0.0, |(b, built)| {
                let (lo, hi) = built.bounds;
                b.world_xform().point((lo + hi) * 0.5).x
            });
        self.split = Some(SplitDialog {
            plane: 0,
            at: mid,
            keep: 0,
        });
    }

    /// The Split body window: the plane, the halves to keep, then Split.
    fn split_ui(&mut self, ctx: &egui::Context) {
        let Some(mut d) = self.split else {
            return;
        };
        let Some(id) = self.selected else {
            self.split = None;
            return;
        };
        let face = self.picked_face_plane();
        let mut open = true;
        let mut apply = false;
        crate::ui::task_window(ctx, tr("Split body"))
            .open(&mut open)
            .resizable(false)
            .show(ctx, |ui| {
                let names = [
                    "across X (YZ plane)",
                    "across Y (XZ plane)",
                    "across Z (XY plane)",
                    "the picked face (F2)",
                ];
                egui::ComboBox::from_label(tr("Plane"))
                    .selected_text(names[d.plane])
                    .show_ui(ui, |ui| {
                        for (k, name) in names.iter().enumerate() {
                            if k < 3 || face.is_some() {
                                ui.selectable_value(&mut d.plane, k, *name);
                            }
                        }
                    });
                if d.plane < 3 {
                    ui.add(
                        egui::DragValue::new(&mut d.at)
                            .speed(0.1)
                            .prefix(["x = ", "y = ", "z = "][d.plane]),
                    );
                } else if face.is_none() {
                    ui.colored_label(
                        Color32::from_rgb(230, 170, 60),
                        tr("Pick a planar face with F2"),
                    );
                }
                ui.label(tr("Keep"));
                ui.radio_value(&mut d.keep, 0, tr("both halves"));
                ui.radio_value(&mut d.keep, 1, tr("the side the plane faces (+)"));
                ui.radio_value(&mut d.keep, 2, tr("the other side (−)"));
                if ui
                    .add_enabled(
                        d.plane < 3 || face.is_some(),
                        egui::Button::new(tr("Split")),
                    )
                    .clicked()
                {
                    apply = true;
                }
            });
        self.split = open.then_some(d);
        if apply && self.apply_split(id, d, face) {
            self.split = None;
        }
    }

    /// Splits body `id` as the dialog `d` says (`face`: the picked face's plane); whether it
    /// did (a plane missing the body leaves it whole).
    fn apply_split(&mut self, id: u64, d: SplitDialog, face: Option<SketchPlane>) -> bool {
        refresh_cache(&self.bodies, &mut self.cache);
        let plane = match (d.plane, face) {
            (k @ 0..=2, _) => {
                let mut n = [0.0; 3];
                n[k] = 1.0;
                let mut p = [0.0; 3];
                p[k] = d.at;
                Some((
                    nurbix_nurbs::Vec3::new(p[0], p[1], p[2]),
                    nurbix_nurbs::Vec3::new(n[0], n[1], n[2]),
                ))
            }
            (_, Some(SketchPlane::Custom { origin, normal, .. })) => Some((
                nurbix_nurbs::Vec3::new(origin[0], origin[1], origin[2]),
                nurbix_nurbs::Vec3::new(normal[0], normal[1], normal[2]),
            )),
            _ => None,
        };
        let (Some((p, n)), Some(body), Some(built)) = (
            plane,
            self.bodies.iter().find(|b| b.id == id).cloned(),
            self.cache.get(id).cloned(),
        ) else {
            return false;
        };
        let (plus, minus) = split_by_plane(&body, &built, p, n);
        let before = self.bodies.clone();
        let mut made = Vec::new();
        for (k, geom, mark) in [(1, plus, "+"), (2, minus, "−")] {
            if d.keep == 0 || d.keep == k {
                let new = self.add(geom, [0.0; 3]);
                if let Some(x) = self.bodies.iter_mut().find(|x| x.id == new) {
                    x.name = format!("{} {mark}", body.name);
                    x.color = body.color;
                    x.density = body.density;
                }
                made.push(new);
            }
        }
        refresh_cache(&self.bodies, &mut self.cache);
        let whole = built.volume.abs().max(1e-300);
        let empty = made.iter().any(|m| {
            self.cache
                .get(*m)
                .is_none_or(|c| c.error.is_some() || c.volume.abs() < 1e-9 * whole)
        });
        if empty {
            self.bodies = before;
            self.status = tr("The plane does not cut the body").into();
            self.upload_pending = true;
            return false;
        }
        if let Some(x) = self.bodies.iter_mut().find(|x| x.id == id) {
            x.visible = false;
        }
        // each half is the body cut by a box: its values stay bound
        for m in &made {
            crate::params::carry(&mut self.settings.bindings, id, *m, &[]);
        }
        self.selected = made.first().copied();
        self.push_undo(before);
        self.upload_pending = true;
        self.status = tf!("Split {} into {} bodies", body.name, made.len());
        true
    }

    /// Model edges a new sketch on `plane` can take in (Use model edges): the outline of the
    /// picked face when it lies in that plane, and the picked edges, projected onto the plane,
    /// in sketch coordinates.
    fn sketch_reference(&mut self, plane: SketchPlane) -> Vec<(Vec<[f64; 2]>, bool)> {
        refresh_cache(&self.bodies, &mut self.cache);
        let frame = plane.frame();
        let to2 = |q: nurbix_nurbs::Vec3| {
            let d = q - frame.o;
            [d.dot(frame.x), d.dot(frame.y)]
        };
        let mut out = Vec::new();
        if let Some((id, f)) = self.selected_face {
            let face = self
                .bodies
                .iter()
                .find(|b| b.id == id)
                .zip(self.cache.get(id).and_then(|c| c.part.clone()));
            if let Some((b, part)) = face {
                let wx = b.world_xform();
                if let Some(face) = part.faces.get(f) {
                    let size = part
                        .bounds()
                        .map_or(1.0, |(lo, hi)| (hi - lo).length())
                        .max(1e-9);
                    for l in &face.loops {
                        let pts: Vec<nurbix_nurbs::Vec3> = l
                            .polyline(size * 1e-4)
                            .into_iter()
                            .map(|p| wx.point(p))
                            .collect();
                        let in_plane = pts
                            .iter()
                            .all(|p| (*p - frame.o).dot(frame.z).abs() <= 1e-6 * size);
                        if in_plane && pts.len() >= 3 {
                            out.push((pts.into_iter().map(to2).collect(), true));
                        }
                    }
                }
            }
        }
        if let Some((id, edges)) = self.picked_edges() {
            let wx = self
                .bodies
                .iter()
                .find(|b| b.id == id)
                .map(|b| b.world_xform());
            if let (Some(wx), Some(built)) = (wx, self.cache.get(id)) {
                for e in edges {
                    if let Some(poly) = built.edge_polys.get(e) {
                        let pts: Vec<[f64; 2]> = poly.iter().map(|p| to2(wx.point(*p))).collect();
                        if pts.len() >= 2 {
                            out.push((pts, false));
                        }
                    }
                }
            }
        }
        out
    }

    /// Works the parameters' values out (for the Parameters window and the sketcher), or the
    /// row that fails; the bodies are left as they are.
    fn evaluate_parameters(&mut self) -> Option<std::collections::HashMap<String, f64>> {
        match crate::expr::eval_table(&self.settings.effective_parameters()) {
            Ok(v) => {
                self.param_error = None;
                self.param_values = v.clone();
                Some(v)
            }
            Err(e) => {
                self.param_error = Some(e);
                None
            }
        }
    }

    /// Works the parameters out and puts them where they are bound: body values and sketch
    /// dimensions with expressions (`params::drive`); the bodies changed are rebuilt. A failing
    /// row leaves everything as it was and is shown in Edit ▸ Parameters. Whether any body
    /// changed.
    fn apply_parameters(&mut self) -> bool {
        let Some(vars) = self.evaluate_parameters() else {
            return false;
        };
        let rev = self.rev();
        let (any, failed) =
            crate::params::drive(&mut self.bodies, &self.settings.bindings, &vars, rev);
        if let Some(f) = failed.first() {
            self.status = tf!("Parameters: {}", f);
        }
        self.upload_pending |= any;
        any
    }

    /// The Parameters window: name, expression and value of each, the values bound to them.
    /// A name changed is changed in every expression of the project when its field is left.
    fn parameters_ui(&mut self, ctx: &egui::Context) {
        if !self.params_open {
            return;
        }
        let mut open = true;
        let mut changed = false;
        let mut gone_row = None;
        let mut raise_row = None;
        let mut gone_bind = None;
        let mut renamed: Option<(String, String)> = None;
        // each shown body's name, history steps and sketch tools' places, to say where a bound
        // value is; bodies hidden (taken into a boolean) are only counted
        struct Shown {
            name: String,
            steps: Vec<String>,
            tools: Vec<Vec<u32>>,
        }
        let shown: std::collections::HashMap<u64, Shown> = self
            .bodies
            .iter()
            .filter(|b| b.visible)
            .map(|b| {
                let shown = Shown {
                    name: b.name.clone(),
                    steps: crate::model::history(&b.geom),
                    tools: crate::params::sketch_tool_places(&b.geom),
                };
                (b.id, shown)
            })
            .collect();
        // every shown body's whole history, for the features a configuration leaves out
        let histories: Vec<(u64, String, Vec<String>)> = self
            .bodies
            .iter()
            .filter(|b| b.visible)
            .map(|b| {
                let whole = crate::model::whole_geometry(b);
                (b.id, b.name.clone(), crate::model::history(&whole))
            })
            .collect();
        let mut activate: Option<Option<usize>> = None;
        let mut gone_config = None;
        let mut resuppress = false;
        crate::ui::task_window(ctx, tr("Parameters"))
            .open(&mut open)
            .default_width(440.0)
            .show(ctx, |ui| {
                ui.weak(tr(
                    "Each row may use the rows above it: + − * / ^, ( ), sin cos tan (degrees), \
                     asin acos atan, sqrt, abs, min, max, round, floor, ceil, pi.",
                ));
                egui::Grid::new("param_rows").num_columns(4).show(ui, |ui| {
                    ui.strong(tr("Name"));
                    ui.strong(tr("Expression"));
                    ui.strong(tr("Value"));
                    ui.end_row();
                    let rows = self.settings.parameters.len();
                    for (k, (name, text)) in self.settings.parameters.iter_mut().enumerate() {
                        let r = ui.add(egui::TextEdit::singleline(name).desired_width(80.0));
                        // the name as it was when its field was entered
                        let was_id = ui.make_persistent_id(("param_name", k));
                        if r.gained_focus() {
                            ui.data_mut(|d| d.insert_temp(was_id, name.clone()));
                        }
                        if r.lost_focus() {
                            if let Some(was) = ui.data_mut(|d| d.remove_temp::<String>(was_id)) {
                                if was != *name {
                                    renamed = Some((was, name.clone()));
                                }
                            }
                        }
                        changed |= r.changed();
                        changed |= ui
                            .add(egui::TextEdit::singleline(text).desired_width(170.0))
                            .changed();
                        match (&self.param_error, self.param_values.get(name.as_str())) {
                            (Some((bad, why)), _) if *bad == k => {
                                ui.colored_label(Color32::LIGHT_RED, why);
                            }
                            (Some((bad, _)), _) if k > *bad => {
                                ui.weak("—");
                            }
                            (_, Some(v)) => {
                                ui.label(crate::expr::show(*v));
                            }
                            _ => {
                                ui.weak("—");
                            }
                        }
                        ui.horizontal(|ui| {
                            if k > 0
                                && ui
                                    .small_button(tr("up"))
                                    .on_hover_text(tr("Move up"))
                                    .clicked()
                            {
                                raise_row = Some(k);
                            }
                            if ui.small_button("×").on_hover_text(tr("Remove")).clicked() {
                                gone_row = Some(k);
                            }
                        });
                        ui.end_row();
                    }
                    if rows == 0 {
                        ui.weak(tr("No parameters yet."));
                        ui.end_row();
                    }
                });
                if ui.button(tr("Add parameter")).clicked() {
                    let taken = |n: &str| self.settings.parameters.iter().any(|(p, _)| p == n);
                    let name = (1..)
                        .map(|n| format!("p{n}"))
                        .find(|n| !taken(n))
                        .unwrap_or_default();
                    self.settings.parameters.push((name, "0".into()));
                    changed = true;
                }
                ui.separator();
                if self.settings.bindings.is_empty() {
                    ui.weak(tr(
                        "Right click a value in Properties (a size, a depth, a fillet) to drive \
                         it by an expression; sketch dimensions take one in the sketcher.",
                    ));
                } else {
                    ui.label(tr(
                        "Bound values (right click a value in Properties to bind one):",
                    ));
                    let mut hidden = 0;
                    for (k, b) in self.settings.bindings.iter().enumerate() {
                        let Some(body) = shown.get(&b.body) else {
                            hidden += usize::from(self.bodies.iter().any(|x| x.id == b.body));
                            continue;
                        };
                        // the body itself, a step of its history, or one of its sketch tools
                        let place = match b.at.as_slice() {
                            [i] if *i as usize + 1 == body.steps.len() => String::new(),
                            [i] => body
                                .steps
                                .get(*i as usize)
                                .map(|s| format!(" · {s}"))
                                .unwrap_or_default(),
                            at => body
                                .tools
                                .iter()
                                .position(|t| t == at)
                                .map(|t| tf!(" · sketch tool #{}", t + 1))
                                .unwrap_or_default(),
                        };
                        ui.horizontal(|ui| {
                            ui.label(format!(
                                "{}{place} · {} = {}",
                                body.name,
                                tr(&b.field),
                                b.expr
                            ));
                            if ui.small_button(tr("free")).clicked() {
                                gone_bind = Some(k);
                            }
                        });
                    }
                    if hidden > 0 {
                        ui.weak(tf!("and {} on hidden bodies", hidden));
                    }
                }
                ui.separator();
                ui.strong(tr("Configurations"));
                ui.horizontal(|ui| {
                    if ui
                        .radio(self.settings.active.is_none(), tr("as the table is"))
                        .clicked()
                    {
                        activate = Some(None);
                    }
                });
                for (k, c) in self.settings.configurations.iter_mut().enumerate() {
                    ui.horizontal(|ui| {
                        if ui.radio(self.settings.active == Some(k), "").clicked() {
                            activate = Some(Some(k));
                        }
                        changed |= ui
                            .add(egui::TextEdit::singleline(&mut c.name).desired_width(120.0))
                            .changed();
                        if ui.small_button("×").on_hover_text(tr("Delete")).clicked() {
                            gone_config = Some(k);
                        }
                    });
                }
                if ui.button(tr("+ configuration")).clicked() {
                    let n = self.settings.configurations.len() + 1;
                    self.settings
                        .configurations
                        .push(crate::doc::Configuration {
                            name: tf!("Configuration {}", n),
                            ..Default::default()
                        });
                    activate = Some(Some(n - 1));
                }
                // the configuration in force: its values and the features it leaves out
                if let Some(k) = self.settings.active {
                    let names: Vec<String> = self
                        .settings
                        .parameters
                        .iter()
                        .map(|(n, _)| n.clone())
                        .collect();
                    let c = &mut self.settings.configurations[k];
                    ui.label(tf!("“{}”: other values", c.name));
                    egui::Grid::new("config_values")
                        .num_columns(2)
                        .show(ui, |ui| {
                            for name in &names {
                                let at = c.values.iter().position(|(n, _)| n == name);
                                let mut on = at.is_some();
                                if ui.checkbox(&mut on, name.as_str()).changed() {
                                    match at {
                                        Some(i) if !on => {
                                            c.values.remove(i);
                                        }
                                        None if on => {
                                            let base = self
                                                .settings
                                                .parameters
                                                .iter()
                                                .find(|(n, _)| n == name)
                                                .map_or("0".to_string(), |(_, e)| e.clone());
                                            c.values.push((name.clone(), base));
                                        }
                                        _ => {}
                                    }
                                    changed = true;
                                }
                                if let Some(i) = c.values.iter().position(|(n, _)| n == name) {
                                    changed |= ui
                                        .add(
                                            egui::TextEdit::singleline(&mut c.values[i].1)
                                                .desired_width(120.0),
                                        )
                                        .changed();
                                }
                                ui.end_row();
                            }
                        });
                    ui.label(tr("Features left out:"));
                    for (id, body, steps) in &histories {
                        for (i, step) in steps.iter().enumerate().skip(1) {
                            let at = c.suppressed.iter().position(|x| *x == (*id, i));
                            let mut on = at.is_some();
                            if ui.checkbox(&mut on, format!("{body} · {step}")).changed() {
                                match at {
                                    Some(j) => {
                                        c.suppressed.remove(j);
                                    }
                                    None => c.suppressed.push((*id, i)),
                                }
                                resuppress = true;
                            }
                        }
                    }
                }
            });
        if let Some(k) = gone_config {
            self.settings.configurations.remove(k);
            activate = match self.settings.active {
                Some(a) if a == k => Some(None),
                Some(a) if a > k => {
                    self.settings.active = Some(a - 1);
                    activate
                }
                _ => activate,
            };
            changed = true;
        }
        if let Some(k) = activate.or(resuppress.then_some(self.settings.active)) {
            self.activate_configuration(k);
            changed = true;
        }
        if let Some(k) = raise_row {
            self.settings.parameters.swap(k, k - 1);
            changed = true;
        }
        if let Some(k) = gone_row {
            self.settings.parameters.remove(k);
            changed = true;
        }
        if let Some(k) = gone_bind {
            self.settings.bindings.remove(k);
            changed = true;
        }
        // a new name, unique and a name, reaches every expression that used the old one
        if let Some((old, new)) = renamed {
            let unique = self
                .settings
                .parameters
                .iter()
                .filter(|(n, _)| *n == new)
                .count()
                == 1;
            if crate::expr::is_name(&old) && crate::expr::is_name(&new) && unique {
                crate::params::rename(
                    &mut self.settings.parameters,
                    &mut self.settings.bindings,
                    &mut self.bodies,
                    &old,
                    &new,
                );
                if let Some(s) = self.sketch.as_mut() {
                    s.rename_parameter(&old, &new);
                }
                changed = true;
            }
        }
        // every change is an undo step: the parameters and the bodies they moved
        if changed {
            self.dirty = true;
            self.edit_started = true;
            self.apply_parameters();
        }
        self.params_open = open;
    }

    /// Puts configuration `k` in force (none: the parameter table as written, every feature):
    /// its features left out of the bodies, those of the one before put back, its values
    /// driving the parameters' bindings.
    fn activate_configuration(&mut self, k: Option<usize>) {
        self.settings.active = k.filter(|k| *k < self.settings.configurations.len());
        let rev = self.rev();
        let settings = &self.settings;
        for b in &mut self.bodies {
            if crate::model::suppress(b, &settings.suppressed_of(b.id)) {
                b.rev = rev;
            }
        }
        self.dirty = true;
        self.upload_pending = true;
        self.apply_parameters();
        self.status = match self
            .settings
            .active
            .and_then(|k| self.settings.configurations.get(k))
        {
            Some(c) => tf!("Configuration: {}", c.name),
            None => tr("Parameters as the table has them").into(),
        };
    }

    /// Opens Create ▸ Reference geometry.
    fn open_references(&mut self) {
        self.ref_dialog = Some(RefDialog {
            kind: 0,
            base: if self.picked_face_plane().is_some() {
                3
            } else {
                0
            },
            axis: 0,
            dist: 10.0,
            angle: 45.0,
        });
    }

    /// Base planes to offset or turn: the three planes, the picked face, the reference planes
    /// (name, origin, normal, x).
    fn base_planes(
        &self,
    ) -> Vec<(
        String,
        nurbix_nurbs::Vec3,
        nurbix_nurbs::Vec3,
        nurbix_nurbs::Vec3,
    )> {
        let of = |label: String, p: SketchPlane| {
            let f = p.frame();
            (label, f.o, f.z, f.x)
        };
        let mut out: Vec<_> = SketchPlane::ALL
            .iter()
            .map(|p| of(p.label().to_string(), *p))
            .collect();
        match self.picked_face_plane() {
            Some(p) => out.push(of("the picked face (F2)".into(), p)),
            None => out.push((
                "the picked face (none: F2)".into(),
                Default::default(),
                Default::default(),
                Default::default(),
            )),
        }
        out.extend(
            self.settings
                .references
                .iter()
                .filter_map(|r| r.kind.sketch_plane().map(|p| of(r.name.clone(), p))),
        );
        out
    }

    /// Axes to turn about: X, Y, Z, the picked straight edge, the reference axes (name, point,
    /// direction; a zero direction when not there).
    fn axes(&self) -> Vec<(String, nurbix_nurbs::Vec3, nurbix_nurbs::Vec3)> {
        use nurbix_nurbs::Vec3;
        let mut out = vec![
            ("X axis".to_string(), Vec3::ZERO, Vec3::new(1.0, 0.0, 0.0)),
            ("Y axis".to_string(), Vec3::ZERO, Vec3::new(0.0, 1.0, 0.0)),
            ("Z axis".to_string(), Vec3::ZERO, Vec3::new(0.0, 0.0, 1.0)),
        ];
        match self.picked_line() {
            Some((p, d)) => out.push(("the picked edge (E)".into(), p, d)),
            None => out.push(("the picked edge (none: E)".into(), Vec3::ZERO, Vec3::ZERO)),
        }
        out.extend(
            self.settings
                .references
                .iter()
                .filter_map(|r| match r.kind {
                    RefKind::Axis { point, dir } => Some((
                        r.name.clone(),
                        Vec3::new(point[0], point[1], point[2]),
                        Vec3::new(dir[0], dir[1], dir[2]),
                    )),
                    _ => None,
                }),
        );
        out
    }

    /// The picked edge as a line (a point on it, its unit direction), when it is straight.
    fn picked_line(&self) -> Option<(nurbix_nurbs::Vec3, nurbix_nurbs::Vec3)> {
        let (id, ei) = self.selected_edge?;
        let b = self.bodies.iter().find(|b| b.id == id)?;
        let poly = self.cache.get(id)?.edge_polys.get(ei)?;
        let wx = b.world_xform();
        let pts: Vec<_> = poly.iter().map(|p| wx.point(*p)).collect();
        let (a, z) = (*pts.first()?, *pts.last()?);
        let d = z - a;
        let l = d.length();
        if l <= 0.0 {
            return None;
        }
        let u = d * (1.0 / l);
        let straight = pts.iter().all(|p| {
            let w = *p - a;
            (w - u * w.dot(u)).length() <= 1e-6 * l
        });
        straight.then_some((a, u))
    }

    /// The axis of the picked face, when it is a cylinder or a cone.
    fn picked_face_axis(&self) -> Option<(nurbix_nurbs::Vec3, nurbix_nurbs::Vec3)> {
        let (id, f) = self.selected_face?;
        let b = self.bodies.iter().find(|b| b.id == id)?;
        let part = self.cache.get(id)?.part.clone()?;
        let frame = match &part.faces.get(f)?.surface {
            nurbix_brep::Surface::Cylinder { frame, .. }
            | nurbix_brep::Surface::Cone { frame, .. } => *frame,
            _ => return None,
        };
        let wx = b.world_xform();
        Some((wx.point(frame.o), wx.dir(frame.z)))
    }

    /// The Reference geometry window: what to make and from what, then Create.
    fn references_ui(&mut self, ctx: &egui::Context) {
        let Some(mut d) = self.ref_dialog else {
            return;
        };
        let planes = self.base_planes();
        let axes = self.axes();
        let measured = self.measure.clone();
        let face_axis = self.picked_face_axis();
        let mut open = true;
        let mut create = false;
        crate::ui::task_window(ctx, tr("Reference geometry"))
            .open(&mut open)
            .resizable(false)
            .show(ctx, |ui| {
                let kinds = [
                    "Plane: offset from a plane",
                    "Plane: at an angle about an axis",
                    "Plane: through 3 measured points (M)",
                    "Axis: through 2 measured points (M)",
                    "Axis: of the picked cylinder or cone (F2)",
                    "Axis: along the picked straight edge (E)",
                    "Point: at the last measured point (M)",
                ];
                egui::ComboBox::from_id_salt("ref_kind")
                    .selected_text(kinds[d.kind])
                    .show_ui(ui, |ui| {
                        for (k, name) in kinds.iter().enumerate() {
                            ui.selectable_value(&mut d.kind, k, *name);
                        }
                    });
                if d.kind <= 1 {
                    d.base = d.base.min(planes.len() - 1);
                    egui::ComboBox::from_label(tr("from"))
                        .selected_text(planes[d.base].0.clone())
                        .show_ui(ui, |ui| {
                            for (k, p) in planes.iter().enumerate() {
                                ui.selectable_value(&mut d.base, k, p.0.clone());
                            }
                        });
                }
                if d.kind == 0 {
                    ui.add(
                        egui::DragValue::new(&mut d.dist)
                            .speed(0.1)
                            .prefix(tr("distance ")),
                    );
                }
                if d.kind == 1 {
                    d.axis = d.axis.min(axes.len() - 1);
                    egui::ComboBox::from_label(tr("about"))
                        .selected_text(axes[d.axis].0.clone())
                        .show_ui(ui, |ui| {
                            for (k, a) in axes.iter().enumerate() {
                                ui.selectable_value(&mut d.axis, k, a.0.clone());
                            }
                        });
                    ui.add(
                        egui::DragValue::new(&mut d.angle)
                            .speed(0.5)
                            .suffix("°")
                            .prefix(tr("angle ")),
                    );
                }
                if matches!(d.kind, 2 | 3 | 6) {
                    ui.weak(tf!(
                        "{} points measured (View > Measure, M)",
                        measured.len()
                    ));
                }
                if d.kind == 4 && face_axis.is_none() {
                    ui.weak(tr("Pick a cylinder or cone with F2"));
                }
                if ui.button(tr("Create")).clicked() {
                    create = true;
                }
            });
        self.ref_dialog = open.then_some(d);
        if !create {
            return;
        }
        let made = match d.kind {
            0 | 1 => {
                let (_, o, n, x) = planes[d.base].clone();
                if n.length() == 0.0 {
                    None
                } else if d.kind == 0 {
                    RefKind::offset_plane(o, n, x, d.dist)
                } else {
                    let (_, p, a) = axes[d.axis].clone();
                    if a.length() == 0.0 {
                        None
                    } else {
                        RefKind::turned_plane(n, x, p, a, d.angle)
                    }
                }
            }
            2 => match measured.as_slice() {
                [a, b, c, ..] => RefKind::plane_through(*a, *b, *c),
                _ => None,
            },
            3 => match measured.as_slice() {
                [a, b, ..] => RefKind::axis_through(*a, *b),
                _ => None,
            },
            4 => face_axis.and_then(|(p, a)| RefKind::axis_through(p, p + a)),
            5 => self
                .picked_line()
                .and_then(|(p, a)| RefKind::axis_through(p, p + a)),
            _ => measured.last().map(|p| RefKind::Point([p.x, p.y, p.z])),
        };
        let Some(kind) = made else {
            self.status = tr(
                "Reference geometry: what it is made from is not there (pick or measure it first)",
            )
            .into();
            return;
        };
        let word = match kind {
            RefKind::Plane { .. } => "Plane",
            RefKind::Axis { .. } => "Axis",
            RefKind::Point(_) => "Point",
        };
        let n = self
            .settings
            .references
            .iter()
            .filter(|r| r.name.starts_with(word))
            .count()
            + 1;
        let name = format!("{word} {n}");
        self.status = tf!("{} made", name);
        self.settings.references.push(RefGeom {
            name,
            kind,
            visible: true,
        });
        self.dirty = true;
        self.upload_pending = true;
    }

    /// The bodies as shown: moved apart while the exploded view is on (picking goes by them
    /// too, so what is clicked is what is seen).
    fn shown_bodies(&self) -> std::borrow::Cow<'_, [Body]> {
        if self.explode == 0.0 {
            std::borrow::Cow::Borrowed(&self.bodies)
        } else {
            std::borrow::Cow::Owned(exploded(
                &self.bodies,
                &self.cache,
                self.explode,
                self.explode_axes,
            ))
        }
    }

    /// The Exploded view window: how far apart, along which axes.
    fn explode_ui(&mut self, ctx: &egui::Context) {
        if !self.explode_open {
            return;
        }
        let (before, axes) = (self.explode, self.explode_axes);
        let mut open = true;
        crate::ui::task_window(ctx, tr("Exploded view"))
            .open(&mut open)
            .resizable(false)
            .show(ctx, |ui| {
                ui.add(
                    egui::Slider::new(&mut self.explode, 0.0..=3.0)
                        .text(tr("apart"))
                        .custom_formatter(|v, _| format!("{:.0} %", v * 100.0)),
                )
                .on_hover_text(tr("how far each body moves out from the middle, as a share of its distance from it"));
                ui.horizontal(|ui| {
                    ui.label(tr("Along"));
                    ui.checkbox(&mut self.explode_axes[0], "X");
                    ui.checkbox(&mut self.explode_axes[1], "Y");
                    ui.checkbox(&mut self.explode_axes[2], "Z");
                });
                ui.weak(tr("For viewing only: the bodies keep their places in the model."));
            });
        if (self.explode, self.explode_axes) != (before, axes) {
            self.upload_pending = true;
        }
        if !open {
            self.explode_open = false;
            self.explode = 0.0;
            self.upload_pending = true;
        }
    }

    /// What an interference check depends on: the visible bodies, their geometry revisions and
    /// placements.
    fn bodies_fingerprint(&self) -> u64 {
        use std::hash::{Hash, Hasher};
        let mut h = std::collections::hash_map::DefaultHasher::new();
        for b in self.bodies.iter().filter(|b| b.visible) {
            (b.id, b.rev).hash(&mut h);
            let wx = b.world_xform();
            for v in
                wx.r.iter()
                    .flatten()
                    .chain([&wx.s, &wx.t.x, &wx.t.y, &wx.t.z])
            {
                v.to_bits().hash(&mut h);
            }
        }
        h.finish()
    }

    /// The Interference window: overlaps between the visible bodies, worked out on demand.
    fn interference_ui(&mut self, ctx: &egui::Context) {
        if !self.interference_open {
            return;
        }
        let key = self.bodies_fingerprint();
        let names: std::collections::HashMap<u64, &str> = self
            .bodies
            .iter()
            .map(|b| (b.id, b.name.as_str()))
            .collect();
        let mut open = true;
        let mut check = false;
        let mut pick = self.clash_pick;
        crate::ui::task_window(ctx, tr("Interference"))
            .open(&mut open)
            .default_width(380.0)
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    if ui.button(tr("Check")).clicked() {
                        check = true;
                    }
                    ui.label(match &self.clash {
                        None => "overlaps between the visible bodies".to_string(),
                        Some((_, r)) => {
                            tf!("{} bodies, {} overlapping pairs", r.bodies, r.clashes.len())
                        }
                    });
                });
                let Some((k, r)) = &self.clash else {
                    return;
                };
                if *k != key {
                    ui.colored_label(
                        Color32::from_rgb(230, 170, 60),
                        tr("The model changed since: check again."),
                    );
                }
                if r.clashes.is_empty() {
                    ui.label(tr("No interference."));
                }
                egui::ScrollArea::vertical()
                    .max_height(260.0)
                    .show(ui, |ui| {
                        for (i, c) in r.clashes.iter().enumerate() {
                            let name = |id: u64| names.get(&id).copied().unwrap_or("?");
                            let text =
                                format!("{} – {}: {:.3} mm\u{b3}", name(c.a), name(c.b), c.volume);
                            if ui.selectable_label(pick == Some(i), text).clicked() {
                                pick = (pick != Some(i)).then_some(i);
                            }
                        }
                    });
                if r.unjudged > 0 {
                    ui.label(tf!(
                        "{} pairs not judged (an open body, or too costly)",
                        r.unjudged
                    ));
                }
            });
        if check {
            refresh_cache(&self.bodies, &mut self.cache);
            let report = interferences(&self.bodies, &self.cache);
            self.status = match report.clashes.len() {
                0 => tf!("No interference among {} bodies", report.bodies),
                n => tf!("{} overlapping pairs among {} bodies", n, report.bodies),
            };
            self.clash = Some((key, report));
            pick = None;
            self.upload_pending = true;
        }
        if pick != self.clash_pick {
            self.clash_pick = pick;
            self.upload_pending = true;
        }
        if !open {
            self.interference_open = false;
            self.upload_pending = true;
        }
    }

    /// The draft analysis' unit pull direction and minimum angle (degrees).
    fn draft_params(&self) -> (nurbix_nurbs::Vec3, f64) {
        let d = PULLS[self.draft_pull.min(PULLS.len() - 1)].1;
        (nurbix_nurbs::Vec3::new(d[0], d[1], d[2]), self.draft_min)
    }

    /// What the draft colours and areas depend on: pull, minimum and the visible bodies'
    /// geometry revisions and placements.
    fn draft_fingerprint(&self) -> u64 {
        use std::hash::{Hash, Hasher};
        let mut h = std::collections::hash_map::DefaultHasher::new();
        self.draft_pull.hash(&mut h);
        self.draft_min.to_bits().hash(&mut h);
        for b in self.bodies.iter().filter(|b| b.visible) {
            (b.id, b.rev).hash(&mut h);
            let wx = b.world_xform();
            for v in wx.r.iter().flatten().chain([&wx.s]) {
                v.to_bits().hash(&mut h);
            }
        }
        h.finish()
    }

    /// The draft analysis window: pull direction, minimum draft and the legend with the area
    /// of each class.
    fn draft_ui(&mut self, ctx: &egui::Context) {
        if self.analysis != Analysis::Draft {
            return;
        }
        refresh_cache(&self.bodies, &mut self.cache);
        let key = self.draft_fingerprint();
        let areas = match self.draft_areas {
            Some((k, a)) if k == key => a,
            _ => {
                let (pull, min) = self.draft_params();
                let a = draft_areas(&self.bodies, &self.cache, pull, min);
                self.draft_areas = Some((key, a));
                a
            }
        };
        let total = areas.iter().sum::<f64>().max(1e-300);
        let (mut pull, mut min) = (self.draft_pull, self.draft_min);
        let mut open = true;
        crate::ui::task_window(ctx, tr("Draft analysis"))
            .open(&mut open)
            .resizable(false)
            .show(ctx, |ui| {
                egui::Grid::new("draft_params")
                    .num_columns(2)
                    .show(ui, |ui| {
                        ui.label(tr("Pull direction"));
                        egui::ComboBox::from_id_salt("draft_pull")
                            .selected_text(PULLS[pull].0)
                            .show_ui(ui, |ui| {
                                for (i, (label, _)) in PULLS.iter().enumerate() {
                                    ui.selectable_value(&mut pull, i, *label);
                                }
                            });
                        ui.end_row();
                        ui.label(tr("Minimum draft"));
                        ui.add(
                            egui::DragValue::new(&mut min)
                                .speed(0.1)
                                .range(0.0..=45.0)
                                .max_decimals(2)
                                .suffix("°"),
                        );
                        ui.end_row();
                    });
                ui.separator();
                for (i, label) in ["Positive draft", "Negative draft", "Needs draft"]
                    .iter()
                    .enumerate()
                {
                    ui.horizontal(|ui| {
                        let (rect, _) =
                            ui.allocate_exact_size(egui::vec2(14.0, 14.0), Sense::hover());
                        let [r, g, b] = DRAFT_COLORS[i].map(|c| (c * 255.0) as u8);
                        ui.painter()
                            .rect_filled(rect, 2.0, Color32::from_rgb(r, g, b));
                        ui.label(format!("{}: {:.1} %", tr(label), 100.0 * areas[i] / total));
                    });
                }
            });
        if pull != self.draft_pull || min != self.draft_min {
            self.draft_pull = pull;
            self.draft_min = min;
            self.upload_pending = true;
        }
        if !open {
            self.analysis = Analysis::Off;
            self.upload_pending = true;
        }
    }

    fn bom_ui(&mut self, ctx: &egui::Context) {
        if !self.bom_open {
            return;
        }
        refresh_cache(&self.bodies, &mut self.cache);
        let lines = bom_lines(&self.bodies, |b| self.body_mass(b));
        let mut open = true;
        let mut save = false;
        crate::ui::task_window(ctx, tr("Bill of materials"))
            .open(&mut open)
            .default_width(420.0)
            .show(ctx, |ui| {
                egui::Grid::new("bom").striped(true).show(ui, |ui| {
                    for h in ["#", "Name", "Qty", "Material", "Unit mass", "Total"] {
                        ui.strong(tr(h));
                    }
                    ui.end_row();
                    for (i, l) in lines.iter().enumerate() {
                        let num = |m: Option<f64>| m.map_or("-".into(), |m| format!("{m:.4}"));
                        ui.label((i + 1).to_string());
                        ui.label(&l.name);
                        ui.label(l.qty.to_string());
                        ui.label(material_name(l.density));
                        ui.label(num(l.unit_mass));
                        ui.label(num(l.total_mass()));
                        ui.end_row();
                    }
                });
                let total: f64 = lines.iter().filter_map(BomLine::total_mass).sum();
                ui.separator();
                ui.label(tf!(
                    "{} parts, total mass {:.4}",
                    lines.iter().map(|l| l.qty).sum::<usize>(),
                    total
                ));
                save = ui.button(tr("Export CSV…")).clicked();
            });
        if save {
            if let Some(path) = rfd::FileDialog::new()
                .add_filter("CSV", &["csv"])
                .set_file_name("bom.csv")
                .save_file()
            {
                let csv = bom_csv(&lines, |d| material_name(d).to_string());
                self.status = match std::fs::write(&path, csv) {
                    Ok(()) => tf!("BOM written to {}", path.display()),
                    Err(e) => tf!("BOM export failed: {}", e),
                };
            }
        }
        self.bom_open = open;
    }

    /// The semantic PMI of a body (the selected one, else the first shown with PMI) by kind;
    /// picking an item lights up its faces, edges and callouts.
    fn pmi_ui(&mut self, ctx: &egui::Context) {
        use nurbix_step::reader::SemanticKind as K;
        if !self.pmi_open {
            if self.pmi_pick.take().is_some() {
                self.upload_pending = true;
            }
            return;
        }
        let body = self
            .selected
            .filter(|id| self.pmi.contains_key(id))
            .or_else(|| {
                self.bodies
                    .iter()
                    .find(|b| b.visible && self.pmi.contains_key(&b.id))
                    .map(|b| b.id)
            });
        let mut open = true;
        let mut pick = self.pmi_pick;
        // beside the properties panel, clear of the model tree
        let screen = ctx.content_rect();
        egui::Window::new("PMI")
            .open(&mut open)
            .default_pos([screen.max.x - 680.0, screen.min.y + 40.0])
            .default_width(400.0)
            .default_height(440.0)
            .show(ctx, |ui| {
                let Some((id, p)) = body.and_then(|id| Some((id, self.pmi.get(&id)?))) else {
                    ui.label(tr(
                        "No body with PMI: import an AP242 STEP file that carries it.",
                    ));
                    return;
                };
                let name = self
                    .bodies
                    .iter()
                    .find(|b| b.id == id)
                    .map_or("", |b| b.name.as_str());
                ui.label(tf!(
                    "{}: {} items, {} callouts",
                    name,
                    p.items.len(),
                    p.callouts.len()
                ));
                if let Some(u) = p.unit {
                    ui.weak(tf!("Values as the file gives them, in {}", u));
                }
                let changed = !matches!(
                    (self.cache.get(id).and_then(|b| b.part.as_ref()), &p.part),
                    (Some(a), Some(b)) if Arc::ptr_eq(a, b)
                );
                if changed {
                    ui.weak(tr(
                        "The body has changed since import: its faces are not lit.",
                    ));
                }
                if p.items.is_empty() {
                    ui.weak(tr("No semantic PMI: the callouts are only drawn."));
                }
                ui.separator();
                egui::ScrollArea::vertical().show(ui, |ui| {
                    for (kind, title) in [
                        (K::Datum, "Datums"),
                        (K::DatumTarget, "Datum targets"),
                        (K::Dimension, "Dimensions"),
                        (K::Tolerance, "Geometric tolerances"),
                        (K::Note, "Notes"),
                    ] {
                        let rows: Vec<usize> = (0..p.items.len())
                            .filter(|&i| p.items[i].kind == kind)
                            .collect();
                        if rows.is_empty() {
                            continue;
                        }
                        egui::CollapsingHeader::new(format!("{} ({})", tr(title), rows.len()))
                            .default_open(kind != K::Note)
                            .show(ui, |ui| {
                                for i in rows {
                                    let it = &p.items[i];
                                    let on = pick == Some((id, i));
                                    let mut lines = it.text.lines();
                                    let mut label = lines.next().unwrap_or("").to_string();
                                    if lines.next().is_some() {
                                        label.push_str(" …");
                                    }
                                    let callouts: Vec<&str> = it
                                        .callouts
                                        .iter()
                                        .filter_map(|&c| p.callouts.get(c))
                                        .map(|c| c.name.as_str())
                                        .collect();
                                    let mut tip = it.text.clone();
                                    if !it.name.is_empty() {
                                        tip.push_str(&format!("\n({})", it.name));
                                    }
                                    tip.push_str(&tf!(
                                        "\n{} faces, {} edges/axes/points",
                                        it.faces.len(),
                                        it.marks.len()
                                    ));
                                    if !callouts.is_empty() {
                                        tip.push_str(&tf!("\nCallouts: {}", callouts.join(", ")));
                                    }
                                    if ui.selectable_label(on, label).on_hover_text(tip).clicked() {
                                        pick = if on { None } else { Some((id, i)) };
                                    }
                                }
                            });
                    }
                });
            });
        if !open {
            self.pmi_open = false;
            pick = None;
        }
        if pick != self.pmi_pick {
            self.pmi_pick = pick;
            self.upload_pending = true;
        }
    }

    fn section_ui(&mut self, ctx: &egui::Context) {
        let Some((mut axis, mut offset, mut flip)) = self.section else {
            return;
        };
        let (lo, hi) = world_bounds(&self.bodies, &self.cache, true).unwrap_or((
            nurbix_nurbs::Vec3::ZERO,
            nurbix_nurbs::Vec3::new(1.0, 1.0, 1.0),
        ));
        let mut n = nurbix_nurbs::Vec3::ZERO;
        match axis {
            0 => n.x = 1.0,
            1 => n.y = 1.0,
            _ => n.z = 1.0,
        }
        let area: f64 = self
            .bodies
            .iter()
            .filter(|b| b.visible)
            .filter_map(|b| {
                let wx = b.world_xform();
                let built = self.cache.get(b.id)?;
                Some(built.mesh.section_area(n, offset, |p| wx.point(p)))
            })
            .sum();
        let mut open = true;
        let mut export = None;
        let mut to_sketch = false;
        crate::ui::task_window(ctx, tr("Section plane"))
            .open(&mut open)
            .resizable(false)
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    for (i, n) in ["X", "Y", "Z"].iter().enumerate() {
                        ui.selectable_value(&mut axis, i, *n);
                    }
                    ui.checkbox(&mut flip, tr("Flip"));
                });
                let (a, b) = match axis {
                    0 => (lo.x, hi.x),
                    1 => (lo.y, hi.y),
                    _ => (lo.z, hi.z),
                };
                ui.add(egui::Slider::new(&mut offset, a..=b.max(a + 1e-6)).text(tr("offset")));
                ui.label(tf!("Section area  {:.4}", area));
                ui.horizontal(|ui| {
                    if ui.button(tr("Export SVG…")).clicked() {
                        export = Some(false);
                    }
                    if ui.button(tr("Export DXF…")).clicked() {
                        export = Some(true);
                    }
                });
                if ui
                    .button(tr("Sketch from section"))
                    .on_hover_text(tr("a sketch on this plane with the outlines as line loops"))
                    .clicked()
                {
                    to_sketch = true;
                }
            });
        if let Some(dxf) = export {
            self.export_section(axis, offset, dxf);
        }
        if to_sketch {
            self.sketch_from_section(axis, offset);
        }
        self.section = open.then_some((axis, offset, flip));
    }

    fn round_dialog_ui(&mut self, ctx: &egui::Context) {
        let Some((chamfer, mut size)) = self.round else {
            return;
        };
        let (mut apply, mut close) = (false, false);
        crate::ui::task_window(
            ctx,
            if self.round_corner {
                tr("Round corner")
            } else if chamfer {
                tr("Chamfer edge")
            } else {
                tr("Fillet edge")
            },
        )
        .collapsible(false)
        .resizable(false)
        .show(ctx, |ui| {
            ui.horizontal(|ui| {
                ui.label(if chamfer {
                    tr("Distance")
                } else {
                    tr("Radius")
                });
                ui.add(
                    egui::DragValue::new(&mut size)
                        .speed(0.05)
                        .range(1e-4..=1e6),
                );
            });
            if !self.round_corner {
                let mut variable = self.round_end.is_some();
                if ui
                    .checkbox(&mut variable, tr("Variable (different size at the end)"))
                    .changed()
                {
                    self.round_end = variable.then_some(size);
                }
                if let Some(end) = self.round_end.as_mut() {
                    ui.horizontal(|ui| {
                        ui.label(tr("End size"));
                        ui.add(egui::DragValue::new(end).speed(0.05).range(1e-4..=1e6));
                    });
                }
                ui.add_enabled(
                    self.round_end.is_none(),
                    egui::Checkbox::new(&mut self.round_chain, tr("Tangent chain")),
                )
                .on_hover_text(tr(
                    "Also round the edges that run on smoothly from this one",
                ))
                .on_disabled_hover_text(tr("A variable size applies to one edge"));
                if let Some((_, chain)) = &self.round_chain_edges {
                    if chain.len() > 1 {
                        ui.weak(tf!("{} edges", chain.len()));
                    }
                }
            }
            ui.horizontal(|ui| {
                apply = ui.button(tr("Apply")).clicked();
                close = ui.button(tr("Close")).clicked();
            });
        });
        self.round = if close || apply {
            None
        } else {
            Some((chamfer, size))
        };
        let chain = self.round_chain && self.round_end.is_none() && !self.round_corner;
        if close || apply {
            let corner = std::mem::take(&mut self.round_corner);
            if close {
                self.round_end = None;
            }
            if apply {
                if corner {
                    self.apply_corner(size);
                } else {
                    let end = self.round_end.take();
                    self.apply_round(chamfer, size, end, chain);
                }
            }
        }
        self.show_round_chain(self.round.is_some() && chain);
    }

    /// Highlight the tangent chain of the picked edge (or stop).
    fn show_round_chain(&mut self, on: bool) {
        let key = self.selected_edge.and_then(|(id, ei)| {
            let b = self.bodies.iter().find(|b| b.id == id)?;
            Some((id, ei, b.rev))
        });
        let want = key.filter(|_| on);
        if want == self.round_chain_edges.as_ref().map(|(k, _)| *k) {
            return;
        }
        self.round_chain_edges = want.and_then(|(id, ei, rev)| {
            let part = self.bodies.iter().find(|b| b.id == id)?.geom.part()?;
            Some(((id, ei, rev), nurbix_brep::fillet_chain_edges(&part, ei)))
        });
        self.upload_pending = true;
    }

    fn apply_corner(&mut self, size: f64) {
        let Some((id, v)) = self.selected_corner else {
            return;
        };
        let Some(idx) = self.bodies.iter().position(|b| b.id == id) else {
            return;
        };
        let Some(part) = self.bodies[idx].geom.part() else {
            self.status = tr("This body has no B-Rep edges").into();
            return;
        };
        let vertex = nurbix_nurbs::Vec3::new(v[0], v[1], v[2]);
        if let Err(e) = nurbix_brep::fillet_corner(&part, vertex, size) {
            self.status = tf!("Cannot round this corner: {}", e);
            return;
        }
        let before = self.bodies.clone();
        let rev = self.rev();
        let geom = Geometry::FilletCorner {
            base: Arc::new(Operand {
                geom: self.bodies[idx].geom.clone(),
                xf: nurbix_brep::Xform::IDENTITY,
            }),
            vertex: v,
            size,
        };
        self.bodies[idx].geom = geom;
        self.bodies[idx].rev = rev;
        self.selected_edge = None;
        self.selected_corner = None;
        self.push_undo(before);
        self.upload_pending = true;
        self.status = tr("Corner rounded").into();
    }

    /// Modify ▸ Merge faces on one surface: the selected body's faces on one surface made one
    /// (a solid read from a file split by its writer; booleans do it themselves). The body keeps
    /// the merged solid as its geometry.
    pub(super) fn unify_selected(&mut self) {
        let Some(id) = self.selected else {
            return;
        };
        let Some(idx) = self.bodies.iter().position(|b| b.id == id) else {
            return;
        };
        // PMI points at faces by their number
        if self.pmi.contains_key(&id) {
            self.status =
                tr("This body carries PMI that refers to its faces: they are kept").into();
            return;
        }
        let Some(part) = self.bodies[idx].geom.part() else {
            self.status = tr("This body has no B-Rep edges").into();
            return;
        };
        let out = nurbix_brep::unify(&part);
        let (was, now) = (part.faces.len(), out.faces.len());
        // a solid that closed must still close
        let closes = |p: &nurbix_brep::Part| {
            let (mut m, rep) =
                nurbix_brep::tessellate_part(p, &nurbix_brep::TessParams::for_part(p));
            m.weld(1e-6 * p.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length()));
            rep.failed_faces == 0 && m.is_watertight()
        };
        if now != was && closes(&part) && !closes(&out) {
            self.status =
                tr("Merging the faces would leave the solid open: it is kept as it is").into();
            return;
        }
        if now == was && out.edges().len() == part.edges().len() {
            self.status = tf!("No faces to merge ({} faces)", was);
            return;
        }
        let before = self.bodies.clone();
        let rev = self.rev();
        self.bodies[idx].geom = Geometry::Brep(Arc::new(out));
        self.bodies[idx].rev = rev;
        self.push_undo(before);
        self.upload_pending = true;
        self.status = tf!("Merged faces: {} → {}", was, now);
    }

    /// Modify ▸ Mesh to solid: the selected mesh body made a solid of planes, cylinders, cones,
    /// spheres and tori
    /// where its triangles lie on them, facets elsewhere.
    /// A modelled thread cut from the picked circular edge into its shaft or hole.
    pub(super) fn apply_thread(&mut self) {
        let Some((id, ei)) = self.selected_edge else {
            self.status = tr("Thread: pick a circular edge (View ▸ Select edges)").into();
            return;
        };
        let Some(body) = self.bodies.iter().find(|b| b.id == id) else {
            return;
        };
        let Some(part) = body.geom.part() else {
            self.status = tr("Thread: the body has no exact boundary").into();
            return;
        };
        let thread = match crate::thread::Thread::from_edge(&part, ei, &body.world_xform()) {
            Ok(t) => t,
            Err(e) => {
                self.status = tf!("Thread: {}", tr(e));
                return;
            }
        };
        let name = thread.name();
        let before = self.bodies.clone();
        let tool = self.add(Geometry::Thread(thread), [0.0; 3]);
        if let Some(t) = self.bodies.iter_mut().find(|b| b.id == tool) {
            t.name = tf!("Thread {}", name);
        }
        if !self.combine(id, tool, BoolOp::Subtract) {
            self.bodies = before;
            return;
        }
        self.selected_edge = None;
        self.push_undo(before);
        self.status = tf!("Thread {} cut; its size and length are in Properties", name);
    }

    /// A sheet metal part whose base is the selected sketch's largest closed region (its holes
    /// too), on the sketch's plane; the sketch is hidden.
    pub(super) fn sheet_from_sketch(&mut self) {
        let Some(idx) = self
            .selected
            .and_then(|id| self.bodies.iter().position(|b| b.id == id))
        else {
            return;
        };
        let Geometry::Sketch { data, .. } = &self.bodies[idx].geom else {
            self.status = tr("Sheet metal from sketch: select a sketch body").into();
            return;
        };
        let (profiles, _) = crate::sketch::profiles(&data.sk);
        let Some(base) = profiles
            .into_iter()
            .max_by(|a, b| a.area().total_cmp(&b.area()))
        else {
            self.status = tr("Sheet metal from sketch: the sketch has no closed outline").into();
            return;
        };
        let f = data.plane.frame();
        let on_plane = nurbix_brep::Xform {
            r: [
                [f.x.x, f.y.x, f.z.x],
                [f.x.y, f.y.y, f.z.y],
                [f.x.z, f.y.z, f.z.z],
            ],
            t: f.o,
            s: 1.0,
        };
        let pts = base.outer.polyline_points();
        let span = |k: usize| {
            let (lo, hi) = pts
                .iter()
                .fold((f64::MAX, f64::MIN), |(l, h), p| (l.min(p[k]), h.max(p[k])));
            (hi - lo).max(1e-6)
        };
        let sheet = nurbix_brep::sheet::SheetMetal {
            width: span(0),
            length: span(1),
            flanges: Vec::new(),
            base: Some(base),
            ..nurbix_brep::sheet::SheetMetal::default()
        };
        if let Err(e) = sheet.part() {
            self.status = tf!("Sheet metal from sketch: {}", e);
            return;
        }
        let before = self.bodies.clone();
        let (xf, rot, pos) = {
            let b = &self.bodies[idx];
            (on_plane.then(&b.xf), b.rot, b.pos)
        };
        self.bodies[idx].visible = false;
        let id = self.add(Geometry::SheetMetal(sheet), pos);
        if let Some(b) = self.bodies.iter_mut().find(|b| b.id == id) {
            b.xf = xf;
            b.rot = rot;
        }
        self.selected = Some(id);
        self.push_undo(before);
        self.status =
            tr("Sheet metal from sketch: add flanges to its straight edges in Properties").into();
    }

    /// Modify ▸ Repair mesh / Smooth mesh on the selected mesh body.
    pub(super) fn repair_mesh(&mut self, smooth: bool) {
        let Some(id) = self.selected else {
            return;
        };
        let Some(idx) = self.bodies.iter().position(|b| b.id == id) else {
            return;
        };
        let Geometry::Mesh(m) = &self.bodies[idx].geom else {
            self.status = tr("Select a mesh body (read from STL, OBJ, 3MF or JT)").into();
            return;
        };
        let mut mesh = (**m).clone();
        let size = mesh
            .bounds()
            .map_or(1.0, |(lo, hi)| (hi - lo).length())
            .max(1e-9);
        let msg = if smooth {
            mesh.weld(size * 1e-7);
            nurbix_mesh::heal::taubin(&mut mesh, 10, 0.5, -0.53);
            tr("Mesh smoothed (10 Taubin steps)").to_string()
        } else {
            let rep = nurbix_mesh::heal::heal(&mut mesh, size * 1e-7);
            let after = nurbix_mesh::heal::check(&mesh);
            let mut msg = tf!(
                "Repair mesh: {} points welded, {} degenerate and {} repeated triangles dropped, {} turned, {} holes filled",
                rep.welded,
                rep.degenerate_removed,
                rep.duplicates_removed,
                rep.flipped,
                rep.holes_filled
            );
            msg += &if after.is_sound() {
                tr("; the mesh is closed and sound").to_string()
            } else {
                tf!(
                    "; left: {} open edges, {} edges of 3+ triangles, {} crossing triangle pairs",
                    after.open_edges,
                    after.nonmanifold_edges,
                    after.self_intersections
                )
            };
            msg
        };
        let before = self.bodies.clone();
        let rev = self.rev();
        self.bodies[idx].geom = Geometry::Mesh(Arc::new(mesh));
        self.bodies[idx].rev = rev;
        self.push_undo(before);
        self.upload_pending = true;
        self.status = msg;
    }

    pub(super) fn mesh_to_solid(&mut self) {
        let Some(id) = self.selected else {
            return;
        };
        let Some(idx) = self.bodies.iter().position(|b| b.id == id) else {
            return;
        };
        let Geometry::Mesh(m) = &self.bodies[idx].geom else {
            self.status =
                tr("Mesh to solid: select a mesh body (read from STL, OBJ, 3MF or JT)").into();
            return;
        };
        let mut mesh = (**m).clone();
        let size = mesh
            .bounds()
            .map_or(1.0, |(lo, hi)| (hi - lo).length())
            .max(1e-9);
        mesh.weld(size * 1e-7);
        if !mesh.is_watertight() {
            self.status = tr("Mesh to solid: the mesh is not closed").into();
            return;
        }
        let name = self.bodies[idx].name.clone();
        let (part, count) =
            nurbix_brep::mesh_to_brep(&mesh.vertices, &mesh.triangles, &name, 2e-5 * size);
        let (mut check, rep) =
            nurbix_brep::tessellate_part(&part, &nurbix_brep::TessParams::for_part(&part));
        check.weld(size * 1e-7);
        if rep.failed_faces > 0 || !check.is_watertight() {
            self.status = tr("Mesh to solid: the solid would not close; the mesh is kept").into();
            return;
        }
        let before = self.bodies.clone();
        let rev = self.rev();
        self.bodies[idx].geom = Geometry::Brep(Arc::new(part));
        self.bodies[idx].rev = rev;
        self.push_undo(before);
        self.upload_pending = true;
        self.status = tf!(
            "Mesh to solid: {} planes, {} cylinders, {} cones, {} spheres, {} tori, {} facets",
            count.planes,
            count.cylinders,
            count.cones,
            count.spheres,
            count.tori,
            count.facets
        );
    }

    fn apply_round(&mut self, chamfer: bool, size: f64, size_end: Option<f64>, chain: bool) {
        let Some((id, edge)) = self.selected_edge else {
            return;
        };
        let Some(idx) = self.bodies.iter().position(|b| b.id == id) else {
            return;
        };
        let geom = Geometry::Fillet {
            base: Arc::new(Operand {
                geom: self.bodies[idx].geom.clone(),
                xf: nurbix_brep::Xform::IDENTITY,
            }),
            edge: nurbix_brep::EdgeRef::of(&self.bodies[idx].geom.part().unwrap_or_default(), edge),
            size,
            size_end,
            chamfer,
            chain,
        };
        // evaluate once up front so a failure can be reported instead of emptying the body
        let Some(part) = self.bodies[idx].geom.part() else {
            self.status = tr("This body has no B-Rep edges").into();
            return;
        };
        let attempt = match size_end {
            Some(end) => nurbix_brep::fillet_edge_var(&part, edge, size, end, chamfer),
            None if chain => nurbix_brep::fillet_chain(&part, edge, size, chamfer),
            None => nurbix_brep::fillet_edge(&part, edge, size, chamfer),
        };
        if let Err(e) = attempt {
            self.status = tf!("Cannot round this edge: {}", e);
            return;
        }
        let before = self.bodies.clone();
        let rev = self.rev();
        self.bodies[idx].geom = geom;
        self.bodies[idx].rev = rev;
        self.selected_edge = None;
        self.push_undo(before);
        self.upload_pending = true;
        self.status = tr(if chamfer {
            "Chamfer applied"
        } else {
            "Fillet applied"
        })
        .into();
    }

    fn shell_dialog_ui(&mut self, ctx: &egui::Context) {
        let Some(mut t) = self.shell_dialog else {
            return;
        };
        let (mut apply, mut close) = (false, false);
        crate::ui::task_window(ctx, tr("Shell"))
            .collapsible(false)
            .resizable(false)
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    ui.label(tr("Wall thickness"));
                    ui.add(egui::DragValue::new(&mut t).speed(0.05).range(1e-4..=1e6));
                });
                ui.weak(match self.selected_face {
                    Some(_) => "The selected face is removed (open).",
                    None => "No face selected: the cavity stays closed.",
                });
                ui.horizontal(|ui| {
                    apply = ui.button(tr("Apply")).clicked();
                    close = ui.button(tr("Close")).clicked();
                });
            });
        self.shell_dialog = if close || apply { None } else { Some(t) };
        if apply {
            self.start_shell(t);
        }
    }

    /// The selected body, its part and the faces left open (the selected face of that body) for
    /// a shell.
    fn shell_request(
        &mut self,
    ) -> Option<(u64, Arc<nurbix_brep::Part>, Vec<crate::model::PlaneRef>)> {
        let id = self.selected?;
        let idx = self.bodies.iter().position(|b| b.id == id)?;
        let Some(part) = self.bodies[idx].geom.part() else {
            self.status = tr("This body has no B-Rep faces").into();
            return None;
        };
        let open: Vec<crate::model::PlaneRef> = self
            .selected_face
            .filter(|(bid, _)| *bid == id)
            .and_then(|(_, fi)| crate::model::PlaneRef::of(&part, fi))
            .into_iter()
            .collect();
        Some((id, part, open))
    }

    /// Shell the selected body, waiting for the result.
    fn apply_shell(&mut self, thickness: f64) {
        let Some((id, part, open)) = self.shell_request() else {
            return;
        };
        let faces: Vec<usize> = open.iter().filter_map(|r| r.resolve(&part)).collect();
        match nurbix_brep::shell_body(&part, thickness, &faces) {
            Ok(_) => self.commit_shell(id, thickness, open),
            Err(e) => self.status = tf!("Cannot shell this body: {}", e),
        }
    }

    /// Shell the selected body in the background; the body changes once the shell is found
    /// (see [`Self::poll_shell`]).
    fn start_shell(&mut self, thickness: f64) {
        if self.shell_job.is_some() {
            self.status = tr("A shell is still being worked out").into();
            return;
        }
        let Some((id, part, open)) = self.shell_request() else {
            return;
        };
        let Some(rev) = self.bodies.iter().find(|b| b.id == id).map(|b| b.rev) else {
            return;
        };
        let faces: Vec<usize> = open.iter().filter_map(|r| r.resolve(&part)).collect();
        let (tx, rx) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            // the result stays in the shell's memory: building the body takes it from there
            let outcome = nurbix_brep::shell_body(&part, thickness, &faces)
                .map(|_| ())
                .map_err(|e| e.to_string());
            let _ = tx.send(outcome);
        });
        self.shell_job = Some(ShellJob {
            id,
            rev,
            thickness,
            open,
            rx,
        });
        self.status = tr("Shelling…").into();
    }

    /// Take the outcome of a background shell once it is there.
    fn poll_shell(&mut self, ctx: &egui::Context) {
        let Some(job) = &self.shell_job else { return };
        let outcome = match job.rx.try_recv() {
            Ok(outcome) => outcome,
            Err(std::sync::mpsc::TryRecvError::Empty) => {
                ctx.request_repaint_after(std::time::Duration::from_millis(100));
                return;
            }
            Err(std::sync::mpsc::TryRecvError::Disconnected) => Err("the work stopped".into()),
        };
        let Some(job) = self.shell_job.take() else {
            return;
        };
        let unchanged = self
            .bodies
            .iter()
            .any(|b| b.id == job.id && b.rev == job.rev);
        match outcome {
            Ok(()) if unchanged => self.commit_shell(job.id, job.thickness, job.open),
            Ok(()) => self.status = tr("Shell dropped: the body changed meanwhile").into(),
            Err(e) => self.status = tf!("Cannot shell this body: {}", e),
        }
        ctx.request_repaint();
    }

    /// Turn body `id` into its shell.
    fn commit_shell(&mut self, id: u64, thickness: f64, open: Vec<crate::model::PlaneRef>) {
        let Some(idx) = self.bodies.iter().position(|b| b.id == id) else {
            return;
        };
        let before = self.bodies.clone();
        let rev = self.rev();
        self.bodies[idx].geom = Geometry::Shell {
            base: Arc::new(Operand {
                geom: self.bodies[idx].geom.clone(),
                xf: nurbix_brep::Xform::IDENTITY,
            }),
            thickness,
            open,
        };
        self.bodies[idx].rev = rev;
        self.selected_face = None;
        self.push_undo(before);
        self.upload_pending = true;
        self.status = tr("Shell applied").into();
    }

    fn pattern_dialog_ui(&mut self, ctx: &egui::Context) {
        let Some(mut d) = self.pattern else { return };
        let (mut apply, mut close) = (false, false);
        crate::ui::task_window(ctx, tr("Pattern"))
            .collapsible(false)
            .resizable(false)
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    ui.radio_value(&mut d.circular, false, tr("Linear"));
                    ui.radio_value(&mut d.circular, true, tr("Circular"));
                });
                ui.horizontal(|ui| {
                    ui.label(tr("Count"));
                    ui.add(egui::DragValue::new(&mut d.count).range(2..=500));
                });
                if d.circular {
                    ui.horizontal(|ui| {
                        ui.label(tr("Axis"));
                        for v in &mut d.axis {
                            ui.add(egui::DragValue::new(v).speed(0.1));
                        }
                    });
                    ui.horizontal(|ui| {
                        ui.label(tr("Total angle (°)"));
                        ui.add(
                            egui::DragValue::new(&mut d.angle)
                                .speed(1.0)
                                .range(1.0..=360.0),
                        );
                    });
                } else {
                    ui.horizontal(|ui| {
                        ui.label(tr("Step"));
                        for v in &mut d.offset {
                            ui.add(egui::DragValue::new(v).speed(0.1));
                        }
                    });
                }
                ui.horizontal(|ui| {
                    apply = ui.button(tr("Apply")).clicked();
                    close = ui.button(tr("Close")).clicked();
                });
            });
        self.pattern = if close || apply { None } else { Some(d) };
        if apply {
            self.apply_pattern(d);
        }
    }

    fn apply_pattern(&mut self, d: PatternDialog) {
        let Some(src) = self
            .selected
            .and_then(|id| self.bodies.iter().find(|b| b.id == id).cloned())
        else {
            return;
        };
        let before = self.bodies.clone();
        let n = d.count.max(2);
        // a full turn must not repeat the first copy
        let step = if d.angle >= 359.999 {
            d.angle / n as f64
        } else {
            d.angle / (n - 1) as f64
        };
        for i in 1..n {
            let mut copy = if d.circular {
                src.rotated_about(d.axis, step * i as f64)
            } else {
                let mut c = src.clone();
                c.mates.clear();
                for k in 0..3 {
                    c.pos[k] += d.offset[k] * i as f64;
                }
                c
            };
            copy.id = self.next_id;
            self.next_id += 1;
            copy.rev = self.rev();
            copy.name = format!("{} #{}", src.name, i + 1);
            self.bodies.push(copy);
        }
        self.push_undo(before);
        self.upload_pending = true;
        self.status = tf!("Pattern: {} instances", n);
    }

    fn apply_boolean(&mut self, a: u64, b: u64, op: BoolOp) {
        let before = self.bodies.clone();
        if self.combine(a, b, op) {
            self.push_undo(before);
            self.bool_dialog = None;
            self.upload_pending = true;
            self.status = tf!("{} done", tr(&format!("{op:?}")));
        }
    }

    /// Replace bodies `a` and `b` by their boolean combination (no undo bookkeeping).
    fn combine(&mut self, a: u64, b: u64, op: BoolOp) -> bool {
        let operand = |bodies: &[Body], id: u64| {
            bodies.iter().find(|x| x.id == id).map(|x| Operand {
                geom: x.geom.clone(),
                xf: x.world_xform(),
            })
        };
        let (Some(oa), Some(ob)) = (operand(&self.bodies, a), operand(&self.bodies, b)) else {
            return false;
        };
        let name = tr(&format!("{op:?}")).to_string();
        // values bound in either body stay bound in the result: the first body's geometry is
        // its main line, the second's sits under the boolean on top of it
        let under_b = [crate::params::line_len(&oa.geom) as u32];
        let id = self.add(
            Geometry::Boolean {
                a: Arc::new(oa),
                b: Arc::new(ob),
                op,
            },
            [0.0; 3],
        );
        crate::params::carry(&mut self.settings.bindings, a, id, &[]);
        crate::params::carry(&mut self.settings.bindings, b, id, &under_b);
        for x in &mut self.bodies {
            if x.id == a || x.id == b {
                x.visible = false;
            }
        }
        if let Some(x) = self.bodies.iter_mut().find(|x| x.id == id) {
            x.name = format!("{name} {id}");
        }
        true
    }

    fn finish_sketch(&mut self) {
        let Some(session) = self.sketch.take() else {
            return;
        };
        let op = match session.op {
            SketchOp::Extrude { depth } if depth.abs() < 1e-6 => SketchOp::Extrude { depth: 1.0 },
            o => o,
        };
        if let SketchOp::Rib { thickness } = op {
            self.finish_rib(session, thickness);
            return;
        }
        let (regions, open) = crate::sketch::profiles(&session.data.sk);
        let sweep = matches!(op, SketchOp::Sweep { .. });
        let edge_sweep = sweep && !session.data.edge_path.is_empty();
        let path3_sweep = sweep && !edge_sweep && !session.data.path3.is_empty();
        if edge_sweep {
            let SketchOp::Sweep { twist, scale, .. } = op else {
                unreachable!()
            };
            let verdict = if regions.is_empty() {
                Err("Sweep needs a closed profile loop around the path start".to_string())
            } else {
                regions
                    .iter()
                    .try_for_each(|p| {
                        crate::sketch::sweep_profile_edges(&session.data, p, twist, scale)
                            .map(|_| ())
                    })
                    .map_err(|e| tf!("Sweep: {}", e))
            };
            if let Err(msg) = verdict {
                self.status = msg;
                self.sketch = Some(session);
                return;
            }
        } else if path3_sweep {
            let SketchOp::Sweep { twist, scale, .. } = op else {
                unreachable!()
            };
            let verdict = if regions.is_empty() {
                Err("Sweep needs a closed profile loop around the path start".to_string())
            } else if session.data.path3.len() < 2 {
                Err("a 3D sweep path needs at least two points".to_string())
            } else {
                regions
                    .iter()
                    .try_for_each(|p| {
                        crate::sketch::sweep_profile3(&session.data, p, twist, scale).map(|_| ())
                    })
                    .map_err(|e| tf!("Sweep: {}", e))
            };
            if let Err(msg) = verdict {
                self.status = msg;
                self.sketch = Some(session);
                return;
            }
        } else if matches!(op, SketchOp::Sweep { .. })
            && crate::sketch::spline_path(&session.data.sk).is_some()
        {
            // along a spline (with a guide, if a construction spline is drawn)
            if regions.is_empty() {
                self.status = tr("Sweep needs a closed profile loop besides the open path").into();
                self.sketch = Some(session);
                return;
            }
            if crate::sketch::build_sketch(&session.data, op).is_none() {
                self.status = tr(
                    "Sweep: the profile could not follow the spline (a guide must cross every section)",
                )
                .into();
                self.sketch = Some(session);
                return;
            }
        } else if matches!(op, SketchOp::Pipe { .. } | SketchOp::Sweep { .. }) {
            let verdict = match crate::sketch::open_path(&session.data.sk) {
                None => Err(
                    "Pipe needs one open chain of lines/arcs (no branches, no closed loops)"
                        .to_string(),
                ),
                Some(path) => match op {
                    SketchOp::Pipe { radius, wall } => {
                        nurbix_brep::pipe(&path, &session.data.plane.frame(), radius, wall)
                            .map(|_| ())
                            .map_err(|e| tf!("Pipe: {}", e))
                    }
                    SketchOp::Sweep { .. } if regions.is_empty() => {
                        Err("Sweep needs a closed profile loop besides the open path".to_string())
                    }
                    SketchOp::Sweep { twist, scale, rise } => {
                        let start = path[0].start();
                        regions
                            .iter()
                            .try_for_each(|p| {
                                crate::sketch::sweep_profile(
                                    &path,
                                    &p.translated([-start[0], -start[1]]),
                                    &session.data.plane.frame(),
                                    twist,
                                    scale,
                                    rise,
                                )
                                .map(|_| ())
                            })
                            .map_err(|e| tf!("Sweep: {}", e))
                    }
                    _ => Ok(()),
                },
            };
            if let Err(msg) = verdict {
                self.status = msg;
                self.sketch = Some(session);
                return;
            }
        } else if regions.is_empty() {
            self.status = tf!(
                "Sketch has no closed region{}",
                if open > 0 {
                    tr(" (open line chains found)")
                } else {
                    ""
                }
            );
            self.sketch = Some(session);
            return;
        }
        let before = self.bodies.clone();
        let mut data = session.data;
        // a hole's sketch changed by hand is a hole no longer
        if data.hole.is_some() {
            let mut made = data.clone();
            crate::hole::refresh(&mut made);
            if format!("{:?}", made.sk) != format!("{:?}", data.sk) {
                data.hole = None;
            }
        }
        // the members a weldment makes: its lines that are not construction geometry
        let lines = (0..data.sk.num_lines())
            .filter(|&i| {
                !data
                    .sk
                    .is_construction(nurbix_solver::Geo::Line(nurbix_solver::Line(i)))
            })
            .count();
        let geom = Geometry::Sketch {
            data: Arc::new(data),
            op,
        };
        match session.body {
            Some(id) => {
                let rev = self.rev();
                if let Some(b) = self.bodies.iter_mut().find(|b| b.id == id) {
                    match session
                        .tool_index
                        .and_then(|k| sketch_tool_mut(&mut b.geom, k))
                    {
                        Some(tool) => *tool = geom,
                        None => b.geom = geom,
                    }
                    b.rev = rev;
                }
                self.selected = Some(id);
            }
            None => {
                let tool = self.add(geom, [0.0; 3]);
                // sketches drawn on a face cut into / build on that body
                if let (Some(target), true) = (session.target, session.join != Join::New) {
                    let op = if session.join == Join::Cut {
                        BoolOp::Subtract
                    } else {
                        BoolOp::Union
                    };
                    self.combine(target, tool, op);
                }
            }
        }
        self.push_undo(before);
        // the sketch's values bound to parameters (its depth, say) follow them again
        self.apply_parameters();
        self.selected_face = None;
        self.upload_pending = true;
        let verb = match op {
            SketchOp::Extrude { .. } => "extruded",
            SketchOp::Revolve { .. } => "revolved",
            SketchOp::Loft { .. } => "lofted",
            SketchOp::Shell { .. } => "shelled",
            SketchOp::Pipe { .. } => "piped",
            SketchOp::Draft { .. } => "extruded with draft",
            SketchOp::Sweep { .. } => "swept",
            SketchOp::Helix { .. } => "wound into a coil",
            SketchOp::Rib { .. } => "made a rib",
            SketchOp::Weldment { .. } => "made a weldment",
            SketchOp::Roof { .. } => "roofed",
        };
        self.status = if matches!(op, SketchOp::Pipe { .. } | SketchOp::Sweep { .. }) {
            tf!("Sketch {} along its path", verb)
        } else if let SketchOp::Weldment { .. } = op {
            tf!("Sketch {}: {} members", verb, lines)
        } else {
            tf!("Sketch {}: {} region(s)", verb, regions.len())
        };
    }

    /// Finishes a rib sketch: the open line fills up to the walls of the body it is drawn on
    /// (the sketch's target, else the selected body), joined to that body.
    fn finish_rib(&mut self, session: SketchSession, thickness: f64) {
        let target = session
            .target
            .or(self.selected)
            .filter(|id| self.bodies.iter().any(|b| b.id == *id && b.visible));
        let Some(target) = target else {
            self.status = tr("Rib: select the body it stands on, then Finish sketch").into();
            self.sketch = Some(session);
            return;
        };
        refresh_cache(&self.bodies, &mut self.cache);
        let frame = session.data.plane.frame();
        let section: Vec<Vec<[f64; 2]>> = match (
            self.bodies.iter().find(|b| b.id == target),
            self.cache.get(target),
        ) {
            (Some(b), Some(built)) => {
                let wx = b.world_xform();
                built
                    .mesh
                    .section_loops(frame.z, frame.z.dot(frame.o), |p| wx.point(p))
                    .into_iter()
                    .map(|l| {
                        l.into_iter()
                            .map(|q| {
                                let d = q - frame.o;
                                [d.dot(frame.x), d.dot(frame.y)]
                            })
                            .collect()
                    })
                    .collect()
            }
            _ => Vec::new(),
        };
        match crate::sketch::rib_part(&session.data, thickness, &section) {
            Err(e) => {
                self.status = tf!("Rib: {}", e);
                self.sketch = Some(session);
            }
            Ok(part) => {
                let before = self.bodies.clone();
                let name = self
                    .bodies
                    .iter()
                    .find(|b| b.id == target)
                    .map(|b| b.name.clone())
                    .unwrap_or_default();
                let rib = self.add(Geometry::Brep(Arc::new(part)), [0.0; 3]);
                if let Some(b) = self.bodies.iter_mut().find(|b| b.id == rib) {
                    b.name = "Rib".into();
                }
                self.combine(target, rib, BoolOp::Union);
                self.push_undo(before);
                self.selected_face = None;
                self.upload_pending = true;
                self.status = tf!("Rib {} thick added to {}", thickness, name);
            }
        }
    }

    /// Collect finished background tessellations and start new ones for stale bodies.
    fn poll_builds(&mut self, ctx: &egui::Context) {
        if let Some(rx) = &self.build_rx {
            match rx.try_recv() {
                Ok(results) => {
                    for r in results {
                        self.cache.accept(r);
                    }
                    self.cache.prune(&self.bodies);
                    for b in &self.bodies {
                        if let Some(e) = self.cache.get(b.id).and_then(|c| c.error.as_ref()) {
                            self.status = format!("{}: {e}", b.name);
                        }
                    }
                    self.build_rx = None;
                    self.upload_pending = true;
                    ctx.request_repaint();
                }
                Err(std::sync::mpsc::TryRecvError::Empty) => {
                    ctx.request_repaint_after(std::time::Duration::from_millis(60));
                    return;
                }
                Err(std::sync::mpsc::TryRecvError::Disconnected) => self.build_rx = None,
            }
        }
        let jobs = self.cache.missing(&self.bodies);
        if jobs.is_empty() {
            if self.fit_pending {
                self.fit_pending = false;
                self.fit_view();
            }
            return;
        }
        let known = self.cache.part_snapshot();
        let (tx, rx) = std::sync::mpsc::channel();
        let ctx2 = ctx.clone();
        std::thread::spawn(move || {
            let _ = tx.send(run_jobs(jobs, known));
            ctx2.request_repaint();
        });
        self.build_rx = Some(rx);
    }

    fn handle_keys(&mut self, ctx: &egui::Context) {
        if self.sketch.is_some() || ctx.egui_wants_keyboard_input() {
            return;
        }
        let (undo, redo, del, fit, k0, k1, k3, k7) = ctx.input(|i| {
            let cmd = i.modifiers.command;
            (
                cmd && !i.modifiers.shift && i.key_pressed(Key::Z),
                (cmd && i.modifiers.shift && i.key_pressed(Key::Z))
                    || (cmd && i.key_pressed(Key::Y)),
                i.key_pressed(Key::Delete),
                i.key_pressed(Key::F),
                i.key_pressed(Key::Num0),
                i.key_pressed(Key::Num1),
                i.key_pressed(Key::Num3),
                i.key_pressed(Key::Num7),
            )
        });
        let (save, open) = ctx.input(|i| {
            (
                i.modifiers.command && i.key_pressed(Key::S),
                i.modifiers.command && i.key_pressed(Key::O),
            )
        });
        if ctx.input(|i| i.key_pressed(Key::F2)) {
            self.face_mode = !self.face_mode;
            self.selected_face = None;
            self.upload_pending = true;
        }
        if ctx.input(|i| !i.modifiers.command && i.key_pressed(Key::M)) {
            self.measure_mode = !self.measure_mode;
            self.measure.clear();
        }
        // Ctrl+C in measure mode copies the result as text
        if self.measure_mode
            && self.measure.len() >= 2
            && ctx.input(|i| i.events.iter().any(|e| matches!(e, egui::Event::Copy)))
        {
            ctx.copy_text(measure_text(&self.measure));
            self.status = tr("Measurement copied").into();
        }
        if ctx.input(|i| !i.modifiers.command && i.key_pressed(Key::E)) {
            self.edge_mode = !self.edge_mode;
            self.selected_edge = None;
            self.upload_pending = true;
        }
        if ctx.input(|i| i.modifiers.command && i.key_pressed(Key::D)) {
            self.duplicate_selected();
        }
        if save {
            self.save();
        }
        if open {
            self.open_project();
        }
        if undo {
            self.do_undo();
        }
        if redo {
            self.do_redo();
        }
        if del {
            self.delete_selected();
        }
        if fit {
            self.fit_view();
        }
        if k0 {
            self.camera.set_iso();
        }
        if k1 {
            self.camera.set_front();
        }
        if k3 {
            self.camera.set_right();
        }
        if k7 {
            self.camera.set_top();
        }
    }

    /// `NURBIX_BENCH`: the view turned a little each frame once the model is drawn, the frame
    /// times kept, the app closed when there are enough.
    fn bench_tick(&mut self, ctx: &egui::Context, started: std::time::Instant) {
        let Some(bench) = &mut self.bench else { return };
        // until the model is drawn the frames come as reading and building ask for them, at
        // most at a screen's rate as they would without the bench (it draws with no wait for
        // the screen, and frames drawn as fast as they go take the cores from the reading)
        if self.build_rx.is_some()
            || !self.imports.is_empty()
            || self.scene.is_none()
            || self.upload_pending
        {
            std::thread::sleep(std::time::Duration::from_millis(16));
            return;
        }
        ctx.request_repaint();
        let work = started.elapsed().as_secs_f64() * 1e3;
        self.camera.orbit(6.0, 0.0);
        if bench.frame(work) {
            self.bench = None;
            ctx.send_viewport_cmd(egui::ViewportCommand::Close);
        }
    }

    fn handle_screenshot(&mut self, ctx: &egui::Context) {
        let Some(shot) = &mut self.shot else { return };
        ctx.request_repaint();
        if self.build_rx.is_some() {
            return;
        }
        shot.frame += 1;
        if shot.frame == 6 {
            // NURBIX_DRAWING=file.svg|file.dxf|file.pdf writes the technical drawing too
            if let Ok(out) = std::env::var("NURBIX_DRAWING") {
                let format = drawing::DrawingFormat::of_path(std::path::Path::new(&out));
                if let Some(bytes) = self.drawing_file("drawing", format) {
                    let _ = std::fs::write(&out, bytes);
                }
            }
            // NURBIX_SAVE=file.nbx writes the scene as a project (how the samples are made)
            if let Ok(out) = std::env::var("NURBIX_SAVE") {
                let _ =
                    std::fs::write(&out, crate::doc::save_project(&self.bodies, &self.settings));
            }
            // NURBIX_CAM="tx,ty,tz,dist,yaw,pitch" frames the screenshot (degrees)
            let cam: Vec<f64> = std::env::var("NURBIX_CAM")
                .unwrap_or_default()
                .split(',')
                .filter_map(|v| v.trim().parse().ok())
                .collect();
            if let [x, y, z, dist, yaw, pitch] = cam[..] {
                self.camera.target = nurbix_nurbs::Vec3::new(x, y, z);
                self.camera.dist = dist;
                self.camera.set_view(yaw, pitch);
            }
            // NURBIX_SECTION="axis,offset[,flip]" cuts the view (axis 0 = x, 1 = y, 2 = z)
            let sec: Vec<f64> = std::env::var("NURBIX_SECTION")
                .unwrap_or_default()
                .split(',')
                .filter_map(|v| v.trim().parse().ok())
                .collect();
            if let [axis, offset, ..] = sec[..] {
                let flip = sec.get(2).is_some_and(|f| *f != 0.0);
                self.section = Some(((axis as usize).min(2), offset, flip));
                self.upload_pending = true;
            }
            // NURBIX_GCODE=file.nc writes the roughing (else finishing, else drilling) G-code for
            // the controller NURBIX_POST names (plain, grbl, linuxcnc, mach3, fanuc, haas)
            if let Ok(out) = std::env::var("NURBIX_GCODE") {
                let text = self
                    .roughing_gcode("nurbix")
                    .or_else(|| self.finishing_gcode("nurbix"))
                    .or_else(|| self.drilling_gcode("nurbix"));
                if let Some(text) = text {
                    let _ = std::fs::write(&out, text);
                }
            }
            // NURBIX_STATS=1 prints how many placements the frame draws full, coarse, not at all
            if std::env::var("NURBIX_STATS").is_ok() {
                if let Some(scene) = &self.scene {
                    let n =
                        crate::gpu::lod_counts(scene, &self.last_view_proj, self.last_height_px);
                    println!(
                        "placements: {} full, {} coarse, {} not drawn",
                        n[0], n[1], n[2]
                    );
                }
            }
            // NURBIX_EXPORT=file.step|file.igs writes the visible bodies (with their PMI)
            if let Ok(out) = std::env::var("NURBIX_EXPORT") {
                let iges = out.to_ascii_lowercase().ends_with(".igs")
                    || out.to_ascii_lowercase().ends_with(".iges");
                self.export_cad_to(std::path::Path::new(&out), iges);
            }
            // NURBIX_EXPLODE=amount shows the exploded view (1 = twice as far from the middle)
            if let Some(a) = std::env::var("NURBIX_EXPLODE")
                .ok()
                .and_then(|v| v.trim().parse::<f64>().ok())
            {
                self.explode_open = true;
                self.explode = a;
                self.upload_pending = true;
                self.fit_pending = true;
            }
            // NURBIX_REVISIONS=note keeps a revision with that note and opens File ▸ Revisions
            if let Ok(note) = std::env::var("NURBIX_REVISIONS") {
                self.revision_note = note;
                self.save_revision();
                self.revisions_open = true;
            }
            // NURBIX_PLUGIN=name runs that plugin (waiting for it) and opens the plugin manager
            if let Ok(name) = std::env::var("NURBIX_PLUGIN") {
                let found = crate::plugins::folder()
                    .map(|d| crate::plugins::discover(&d).0)
                    .unwrap_or_default();
                if let (Some(p), Some(py)) = (
                    found.into_iter().find(|p| p.name == name),
                    crate::plugins::python(),
                ) {
                    let work = std::env::temp_dir()
                        .join(format!("nurbix-plugin-hook-{}", std::process::id()));
                    if let Ok(run) = crate::plugins::run(&p, &work, "", &py) {
                        self.plugin_log = run.log.clone();
                        for o in &run.outputs {
                            self.import_path(o);
                        }
                        let _ = std::fs::remove_dir_all(&run.work);
                    }
                }
                self.plugins_open = true;
                self.fit_pending = true;
            }
            // NURBIX_RENDER=file.png renders the view (NURBIX_RENDER_SPP samples, 400 × 300)
            if let Ok(out) = std::env::var("NURBIX_RENDER") {
                self.render.width = 400;
                self.render.height = 300;
                self.render.samples = std::env::var("NURBIX_RENDER_SPP")
                    .ok()
                    .and_then(|v| v.trim().parse().ok())
                    .unwrap_or(16);
                self.render_to(std::path::Path::new(&out));
                self.render.open = true;
            }
            // NURBIX_PDF3D=file.pdf writes the 3D PDF of the view
            if let Ok(out) = std::env::var("NURBIX_PDF3D") {
                if let Some((bytes, _)) = self.pdf3d_of_view("view") {
                    let _ = std::fs::write(&out, bytes);
                }
            }
            // NURBIX_PALETTE="words" opens the command search with them typed
            if let Ok(q) = std::env::var("NURBIX_PALETTE") {
                self.palette = Some(palette::Palette::with_query(q));
            }
            // NURBIX_VIEW=i turns on saved view i of the first body with saved views
            if let Some(i) = std::env::var("NURBIX_VIEW")
                .ok()
                .and_then(|v| v.trim().parse::<usize>().ok())
            {
                let id = self
                    .bodies
                    .iter()
                    .find(|b| self.pmi.get(&b.id).is_some_and(|p| !p.views.is_empty()))
                    .map(|b| b.id);
                if let Some(id) = id {
                    self.set_saved_view(Some((id, i)));
                }
            }
            // NURBIX_PMI=i opens the PMI list with item i of the first body with PMI picked
            if let Some(i) = std::env::var("NURBIX_PMI")
                .ok()
                .and_then(|v| v.trim().parse::<usize>().ok())
            {
                self.pmi_open = true;
                self.pmi_pick = self
                    .bodies
                    .iter()
                    .find(|b| self.pmi.contains_key(&b.id))
                    .map(|b| (b.id, i));
                self.upload_pending = true;
            }
            return;
        }
        if shot.frame == 8 {
            let slot = shot.image.clone();
            let repaint = ctx.clone();
            ctx.send_viewport_cmd(egui::ViewportCommand::Screenshot(
                egui::ScreenshotCallback::new(move |img| {
                    if let Ok(mut g) = slot.lock() {
                        *g = Some(img);
                    }
                    repaint.request_repaint();
                }),
            ));
        }
        let done = shot.image.lock().ok().and_then(|mut g| g.take());
        {
            if let Some(image) = done {
                let [w, h] = image.size;
                let mut raw = Vec::with_capacity(w * h * 4);
                for p in &image.pixels {
                    raw.extend_from_slice(&p.to_array());
                }
                let res = image::save_buffer(
                    &shot.path,
                    &raw,
                    w as u32,
                    h as u32,
                    image::ColorType::Rgba8,
                );
                eprintln!("screenshot {} -> {:?}", shot.path.display(), res);
                ctx.send_viewport_cmd(egui::ViewportCommand::Close);
            }
        }
    }
}

impl eframe::App for NurbixApp {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        let ctx = &ui.ctx().clone();
        let started = std::time::Instant::now();
        let before = self.bodies.clone();
        let params_before = self.param_state();
        self.edit_started = false;
        self.handle_keys(ctx);
        self.take_dropped_files(ctx);
        self.poll_update();

        if std::mem::take(&mut self.theme_changed) {
            crate::ui::set_theme(ctx, self.theme);
            self.theme.save();
            self.upload_pending = true;
        }
        egui::Panel::top("menu").show(ui, |ui| self.menu_bar(ui));
        egui::Panel::top("ribbon")
            .frame(
                egui::Frame::new()
                    .fill(crate::ui::palette(ctx).base)
                    .inner_margin(egui::Margin::symmetric(8, 2)),
            )
            .show(ui, |ui| self.ribbon_ui(ui));
        egui::Panel::bottom("status").show(ui, |ui| {
            ui.horizontal(|ui| {
                if self.build_rx.is_some() {
                    ui.spinner();
                    ui.label(tr("Tessellating…"));
                } else if !self.imports.is_empty() {
                    ui.spinner();
                }
                ui.label(&self.status);
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    let tris: usize = self
                        .bodies
                        .iter()
                        .filter(|b| b.visible)
                        .filter_map(|b| self.cache.get(b.id))
                        .map(|c| c.mesh.triangles.len())
                        .sum();
                    ui.weak(tf!("{} bodies · {} triangles", self.bodies.len(), tris));
                });
            });
        });
        // the side panels fold away on a narrow window: the properties first, then the tree
        let fit = panels_fit(ui.max_rect().width());
        if self.panels_fit != Some(fit) {
            self.panels_fit = Some(fit);
            (self.tree_open, self.props_open) = fit;
        }
        let mut open = self.tree_open;
        egui::Panel::left("tree")
            .default_size(230.0)
            .size_range(170.0..=420.0)
            .show_collapsible(ui, &mut open, |ui| self.tree_ui(ui));
        self.tree_open = open;
        self.poll_shell(ctx);
        self.poll_imports(ctx);
        self.poll_builds(ctx);
        self.run_mate_motion(ctx);
        if let Some(s) = self.sketch.as_mut() {
            if s.params != self.param_values {
                s.params = self.param_values.clone();
            }
        }
        // a new sketch learns the model edges it can take in (the picked face, picked edges)
        let ask = self
            .sketch
            .as_ref()
            .filter(|s| !s.reference_asked && s.body.is_none())
            .map(|s| s.data.plane);
        if let Some(plane) = ask {
            let refs = self.sketch_reference(plane);
            if let Some(s) = self.sketch.as_mut() {
                s.reference = refs;
                s.reference_asked = true;
            }
        }
        if let Some((id, as_body)) = self.sheet_flat.take() {
            self.flat_pattern(id, as_body);
        }
        if let Some((id, pos, rot)) = self.group_moved.take() {
            crate::model::move_group(&mut self.bodies, id, pos, rot);
            self.upload_pending = true;
        }
        if solve_mates(&mut self.bodies) {
            self.upload_pending = true;
        }
        self.boolean_dialog_ui(ctx);
        self.pattern_dialog_ui(ctx);
        self.shell_dialog_ui(ctx);
        self.cam_dialog_ui(ctx);
        self.finish_dialog_ui(ctx);
        self.drill_dialog_ui(ctx);
        self.cut2d_dialog_ui(ctx);
        self.deviation_dialog_ui(ctx);
        self.relief_dialog_ui(ctx);
        self.tool_library_ui(ctx);
        self.minkowski_dialog_ui(ctx);
        self.vcarve_dialog_ui(ctx);
        self.gcode_dialog_ui(ctx);
        self.sim_dialog_ui(ctx);
        self.motion_study_ui(ctx);
        self.revisions_ui(ctx);
        self.plugins_ui(ctx);
        self.render_ui(ctx);
        self.mold_dialog_ui(ctx);
        self.poll_plugin(ctx);
        self.continuity_dialog_ui(ctx);
        self.surface_tool_ui(ctx);
        self.face_tool_ui(ctx);
        self.fea_dialog_ui(ctx);
        self.fea_poll(ctx);
        self.section_ui(ctx);
        self.bom_ui(ctx);
        self.drawing_ui(ctx);
        self.draft_ui(ctx);
        self.interference_ui(ctx);
        self.palette_ui(ctx);
        self.settings_ui(ctx);
        self.explode_ui(ctx);
        self.split_ui(ctx);
        self.references_ui(ctx);
        self.parameters_ui(ctx);
        self.hole_dialog_ui(ctx);
        self.plastic_dialog_ui(ctx);
        self.feature_pattern_ui(ctx);
        self.standard_part_ui(ctx);
        self.knit_ui(ctx);
        if self.about_open {
            let mut open = true;
            egui::Window::new(tr("About Nurbix"))
                .open(&mut open)
                .resizable(false)
                .collapsible(false)
                .show(ctx, |ui| {
                    ui.horizontal(|ui| {
                        crate::ui::brand::logo_image(ui, 48.0);
                        ui.heading("Nurbix");
                        crate::ui::badge(ui, tr("Beta"));
                    });
                    ui.label(tf!("Version {}", crate::cli::version()));
                    ui.label(tr(
                        "A CAD program in Rust on a NURBS kernel (The NURBS Book).",
                    ));
                    ui.label(tr("Free and open source software (GNU GPL, version 3 or later), in beta."));
                    ui.label("Copyright © 2025–2026 Serhat Bilal");
                    ui.label(tr("Free software: you may use, study, share and change it under the GNU General Public License, version 3 or (at your option) any later version. It comes with ABSOLUTELY NO WARRANTY. Terms: LICENSE · components: THIRD-PARTY-NOTICES.txt"));
                    ui.label(tr("Reference: docs/MANUAL.md · command line: nurbix --help"));
                    ui.separator();
                    ui.horizontal(|ui| {
                        let asking = self.update_rx.is_some();
                        if ui
                            .add_enabled(!asking, egui::Button::new(tr("Check for updates")))
                            .clicked()
                        {
                            self.update_note = None;
                            self.update_rx = crate::update::start(true);
                        }
                        if asking {
                            ui.spinner();
                        } else if let Some(n) = &self.update_note {
                            ui.label(n);
                        }
                    });
                });
            self.about_open = open;
        }
        self.crash_notice_ui(ctx);
        self.help_ui(ctx);
        self.pmi_ui(ctx);
        self.round_dialog_ui(ctx);
        let mut outcome = Outcome::Continue;
        if self
            .sketch
            .as_ref()
            .is_some_and(|sk| matches!(sk.op, SketchOp::Sweep { .. }))
        {
            let hints = self.sweep_edge_hints();
            if let Some(sk) = &mut self.sketch {
                sk.edge_hints = hints;
            }
        }
        let mut open = self.props_open;
        egui::Panel::right("props")
            .default_size(250.0)
            .size_range(200.0..=460.0)
            .show_collapsible(ui, &mut open, |ui| match &mut self.sketch {
                Some(sk) => sk.constraints_ui(ui),
                None => self.properties_ui(ui),
            });
        self.props_open = open;
        egui::CentralPanel::default()
            .frame(egui::Frame::new().fill(crate::ui::palette(ctx).view_bottom))
            .show(ui, |ui| match &mut self.sketch {
                Some(sk) => outcome = sk.canvas(ui),
                None => self.viewport_ui(ui),
            });
        match outcome {
            Outcome::Continue => {}
            Outcome::Cancel => {
                self.sketch = None;
                self.status = tr("Sketch cancelled").into();
            }
            Outcome::Finish => self.finish_sketch(),
        }

        // bindings made this frame drive their values in the same undo step
        if std::mem::take(&mut self.params_dirty) && self.apply_parameters() {
            self.edit_started = true;
        }
        if self.edit_started {
            self.push_undo_with(before, params_before);
        }
        let title = format!(
            "{}{} — Nurbix",
            self.path
                .as_ref()
                .and_then(|p| p.file_name())
                .map_or("Untitled".into(), |n| n.to_string_lossy().into_owned()),
            if self.dirty { " •" } else { "" }
        );
        if title != self.last_title {
            ctx.send_viewport_cmd(egui::ViewportCommand::Title(title.clone()));
            self.last_title = title;
        }
        self.recover_ui(ctx);
        self.autosave_tick(ctx);
        self.handle_screenshot(ctx);
        self.bench_tick(ctx, started);
    }

    fn on_exit(&mut self) {
        let Some(session) = self.autosave.take() else {
            return;
        };
        if let Some(j) = self.autosave_job.take() {
            let _ = j.join();
        }
        // unsaved work is written once more and kept for the next start
        let keep = self.dirty && !self.bodies.is_empty();
        if keep {
            let (text, meta) = self.autosave_content();
            let _ = session.write(&text, &meta);
        }
        session.end(keep);
    }
}

/// Properties: the coupling of mate `mi` (`m`, of body `id`) to another drivable mate: which
/// it follows, how (gear, belt, rack and pinion, screw) and the numbers giving the ratio. The
/// offset is set so that nothing moves when the coupling is made or changed.
fn coupling_ui(
    ui: &mut egui::Ui,
    mi: usize,
    (id, m): (u64, &mut Mate),
    leaders: &[(u64, usize, MateKind, f64)],
) {
    use crate::model::{Coupling, Follow};
    let kind = m.kind;
    // the mates it may follow: any other, or itself for a screw on a hinge
    let choices: Vec<(u64, usize, MateKind, f64)> = leaders
        .iter()
        .copied()
        .filter(|&(b, k, ..)| (b, k) != (id, mi) || kind == MateKind::Revolute)
        .collect();
    let before = m.follow.clone();
    let mut on = m.follow.is_some();
    if ui
        .checkbox(&mut on, tr("Coupled"))
        .on_hover_text(tr(
            "the value follows another hinge or slider: gears, a belt, a rack and pinion or a screw",
        ))
        .changed()
    {
        m.follow = on
            .then(|| {
                let &(body, mate, lk, _) = choices
                    .iter()
                    .find(|c| (c.0, c.1) != (id, mi))
                    .or(choices.first())?;
                let kind = match (lk, kind) {
                    (MateKind::Revolute, MateKind::Revolute) if (body, mate) == (id, mi) => {
                        Coupling::Screw
                    }
                    (MateKind::Revolute, MateKind::Revolute) => Coupling::Gear,
                    _ => Coupling::RackPinion,
                };
                let (a, b) = match kind {
                    Coupling::Gear => (20.0, 20.0),
                    Coupling::RackPinion => (10.0, 0.0),
                    _ => (1.0, 0.0),
                };
                Some(Follow {
                    kind,
                    body,
                    mate,
                    a,
                    b,
                    offset: 0.0,
                })
            })
            .flatten();
    }
    let Some(f) = m.follow.as_mut() else {
        return;
    };
    let name = |&(b, k, mk, _): &(u64, usize, MateKind, f64)| {
        if (b, k) == (id, mi) {
            tf!("itself ({})", tr(mk.label()))
        } else {
            tf!("body {}, mate {} ({})", b, k + 1, tr(mk.label()))
        }
    };
    ui.horizontal(|ui| {
        ui.label(tr("Follows"));
        let current = choices
            .iter()
            .find(|c| (c.0, c.1) == (f.body, f.mate))
            .map_or_else(|| tr("(gone)").to_string(), name);
        egui::ComboBox::from_id_salt(("follow-leader", mi))
            .selected_text(current)
            .show_ui(ui, |ui| {
                for c in &choices {
                    if ui
                        .selectable_label((c.0, c.1) == (f.body, f.mate), name(c))
                        .clicked()
                    {
                        (f.body, f.mate) = (c.0, c.1);
                    }
                }
            });
        egui::ComboBox::from_id_salt(("follow-kind", mi))
            .selected_text(tr(f.kind.label()))
            .show_ui(ui, |ui| {
                for c in Coupling::ALL {
                    ui.selectable_value(&mut f.kind, c, tr(c.label()));
                }
            });
    });
    let leader = choices
        .iter()
        .find(|c| (c.0, c.1) == (f.body, f.mate))
        .copied();
    ui.horizontal(|ui| match f.kind {
        Coupling::Gear => {
            ui.label(tr("Teeth"));
            ui.add(
                egui::DragValue::new(&mut f.a)
                    .speed(0.2)
                    .range(1.0..=10_000.0)
                    .prefix(tr("leader ")),
            );
            ui.add(
                egui::DragValue::new(&mut f.b)
                    .speed(0.2)
                    .range(1.0..=10_000.0)
                    .prefix(tr("this ")),
            );
        }
        Coupling::Belt => {
            ui.label(tr("Pulley diameters"));
            ui.add(
                egui::DragValue::new(&mut f.a)
                    .speed(0.1)
                    .range(1e-3..=1e6)
                    .prefix(tr("leader ")),
            );
            ui.add(
                egui::DragValue::new(&mut f.b)
                    .speed(0.1)
                    .range(1e-3..=1e6)
                    .prefix(tr("this ")),
            );
        }
        Coupling::RackPinion => {
            ui.label(tr("Pinion pitch radius"));
            ui.add(egui::DragValue::new(&mut f.a).speed(0.05).range(1e-3..=1e6));
        }
        Coupling::Screw => {
            ui.label(tr("Lead per turn"));
            ui.add(egui::DragValue::new(&mut f.a).speed(0.01))
                .on_hover_text(tr("negative for a left-hand thread"));
        }
    });
    match leader.and_then(|(_, _, lk, _)| f.ratio(lk, kind)) {
        Some(r) => {
            ui.weak(tf!("ratio {}", format!("{r:.5}")));
        }
        None => {
            ui.colored_label(
                egui::Color32::LIGHT_RED,
                tr("this coupling does not join these two mates"),
            );
        }
    }
    // made or changed: the offset that keeps the follower where it stands
    let changed = before
        .as_ref()
        .is_none_or(|b| (b.kind, b.body, b.mate, b.a, b.b) != (f.kind, f.body, f.mate, f.a, f.b));
    if changed {
        if let Some((_, _, lk, lv)) = leader {
            if let Some(r) = f.ratio(lk, kind) {
                let now = if f.sets_along(kind) {
                    m.along
                } else {
                    m.held_gap()
                };
                if let Some(f) = m.follow.as_mut() {
                    f.offset = now - r * lv;
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {

    #[test]
    fn side_panels_fold_on_narrow_windows_properties_first() {
        assert_eq!(super::panels_fit(1360.0), (true, true));
        assert_eq!(super::panels_fit(1000.0), (true, false));
        assert_eq!(super::panels_fit(800.0), (false, false));
    }
    use super::{angle_at, material_name, measure_text};
    use nurbix_nurbs::Vec3;

    #[test]
    fn the_measured_angle_is_taken_at_the_middle_point() {
        let o = Vec3::new(1.0, 1.0, 1.0);
        let right = angle_at(
            o + Vec3::new(2.0, 0.0, 0.0),
            o,
            o + Vec3::new(0.0, 3.0, 0.0),
        );
        assert!((right.unwrap() - std::f64::consts::FRAC_PI_2).abs() < 1e-12);
        let straight = angle_at(
            o + Vec3::new(1.0, 0.0, 0.0),
            o,
            o - Vec3::new(1.0, 0.0, 0.0),
        );
        assert!((straight.unwrap() - std::f64::consts::PI).abs() < 1e-12);
        assert!(angle_at(o, o, o + Vec3::new(1.0, 0.0, 0.0)).is_none());
    }

    #[test]
    fn the_copied_measurement_lists_distance_and_angle() {
        let o = Vec3::new(0.0, 0.0, 0.0);
        let pts = [Vec3::new(3.0, 4.0, 0.0), o, Vec3::new(0.0, 0.0, 2.0)];
        let text = measure_text(&pts);
        assert!(text.starts_with("distance 5.000000 (dx -3.000000, dy -4.000000"));
        assert!(text.contains("second distance 2.000000"));
        assert!(text.ends_with("angle 90.0000°"));
        assert_eq!(measure_text(&pts[..2]).lines().count(), 1);
    }

    #[test]
    fn a_density_is_named_after_its_material_or_custom() {
        assert_eq!(material_name(2.70e-3), "Aluminium");
        assert_eq!(material_name(7.85e-3), "Steel");
        assert_eq!(material_name(1.0), "Custom");
    }
}
