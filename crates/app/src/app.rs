//! Application shell: menus, feature tree, properties and the 3D viewport.

pub use tabs::Projects;

pub(crate) use self::properties::{material_name, UNSET};
use crate::assembly::Model;
use crate::camera::Camera;
use crate::gpu::{GpuResources, SceneCpu, Uniforms, ViewCallback};
use crate::i18n::{tf, tr};
use crate::model::*;
use crate::sketch::{SketchData, SketchOp, SketchPlane};
use crate::sketcher::{Join, Outcome, SketchSession};
use eframe::egui::{self, Color32, Key, PointerButton, Pos2, Sense, Stroke, Vec2};
use eframe::egui_wgpu;
use nurbix_mesh::csg::BoolOp;
use nurbix_nurbs::Vec3;

mod bends;
mod bevels;
mod boards;
mod cam;
mod cards;
mod chains;
mod changes;
mod checks;
mod components;
mod controllers;
mod copying;
mod cut2d;
mod cutlist;
mod demos;
mod deviation;
mod dims;
pub(crate) mod drawing;
pub(crate) mod drawing_check;
mod elements;
mod equations;
mod exchange;
mod exploding;
mod faces;
mod family;
mod fasteners;
mod fea;
mod films;
mod fitting;
mod framing;
mod freeform;
mod gview;
mod halo;
mod harnesses;
mod help;
mod holes;
mod hoses;
mod infill;
mod inspector;
mod jobs;
mod knit;
mod knobs;
mod lathes;
mod leave;
mod lessons;
mod loft;
mod lofted;
mod looks;
mod mates;
mod menus;
mod metal;
mod minkowski;
mod mirror;
mod mold;
mod motion;
pub(crate) mod mover;
mod moving;
mod nesting;
mod netpoints;
mod openings;
mod own;
mod pages;
mod palette;
mod parameters;
mod patterns;
mod picking;
mod pipes;
mod plastic;
mod pointing;
mod positions;
mod print;
mod project;
mod properties;
mod pulling;
mod punch;
mod quality;
mod speeds;
mod through;
pub(crate) use deviation::measured as deviation_measured;
pub(crate) use quality::between;
mod references;
mod relief;
mod render;
mod repeating;
mod ribbon;
mod rules;
#[cfg(test)]
pub(crate) use rules::READY as READY_RULES;
mod flexes;
mod regions;
mod samples;
mod scales;
mod scans;
mod script;
pub(crate) mod sheet_pmi;
mod sheet_tables;
mod sheets;
mod shots;
mod sketching;
mod solid_mouse;
mod solids;
mod surfaces;
mod sweeps;
mod tabs;
mod team;
mod templates;
mod tolerances;
mod tools;
mod tree;
mod viewcube;
mod viewport;
mod walls;
mod welcome;
mod wire_cuts;
mod wires;
mod work;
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
#[derive(Clone)]
struct RefDialog {
    kind: usize,
    base: usize,
    axis: usize,
    dist: f64,
    angle: f64,
    /// The distance or the angle as an expression of the parameters (empty: the number).
    expr: String,
    /// Changing this reference instead of making one, and what it was made from.
    edit: Option<(u64, crate::place::Recipe)>,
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

/// A part's file, when it was last written and how long it is (none: it is not there).
type PartStamp = (PathBuf, Option<(std::time::SystemTime, u64)>);

#[derive(Clone, Copy)]
struct PatternDialog {
    circular: bool,
    count: u32,
    offset: [f64; 3],
    axis: [f64; 3],
    angle: f64,
}

/// A body, edges of it and its revision, and those edges with all that run on smoothly from them.
type RoundChains = ((u64, Vec<usize>, u64), Vec<usize>);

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
        ui.label(tf!("Drive {} by an expression", tr(field)));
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
                ui.colored_label(Color32::LIGHT_RED, crate::i18n::tr_said(e));
            }
            Err(_) => {
                ui.weak(tr(
                    "names of parameters, numbers, + − * / ^ ( ), sin, sqrt, min, max…",
                ));
            }
        }
        let enter = edit.lost_focus() && ui.input(|i| i.key_pressed(Key::Enter));
        ui.horizontal_wrapped(|ui| {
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

/// The measurement as plain text: the distance and deltas of the first segment, the length of
/// the second and the angle between them when there are three points.
fn measure_text(pts: &[nurbix_nurbs::Vec3]) -> String {
    let mut out = String::new();
    for (i, w) in pts.windows(2).enumerate() {
        let d = w[1] - w[0];
        if i == 0 {
            out += &tf!(
                "distance {} (dx {}, dy {}, dz {})",
                crate::units::length(d.length()),
                crate::units::place(d.x),
                crate::units::place(d.y),
                crate::units::place(d.z)
            );
        } else {
            out += &tf!("\nsecond distance {}", crate::units::length(d.length()));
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
    script: script::Script,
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
    rx: std::sync::mpsc::Receiver<Result<bool, String>>,
}

pub struct NurbixApp {
    bodies: Model,
    /// The model as its components last came to rest.
    at_rest: crate::assembly::Rest,
    /// The files of the parts as they were last looked at, and when that was.
    part_files: (Vec<PartStamp>, Option<std::time::Instant>),
    cache: BuiltCache,
    selected: Option<u64>,
    /// The bodies selected beside that one, and the one they were picked with.
    also: (Option<u64>, Vec<u64>),
    tree: tree::TreeState,
    next_id: u64,
    next_rev: u64,
    /// Undo and redo steps: the bodies and the parameters (rows, bindings) as they were.
    undo: Vec<(Model, ParamState)>,
    redo: Vec<(Model, ParamState)>,
    camera: Camera,
    scene: Option<Arc<SceneCpu>>,
    upload_pending: bool,
    scene_gen: u64,
    show_faces: bool,
    show_edges: bool,
    show_grid: bool,
    /// PMI of imported bodies, and whether its callouts are drawn.
    pmi: crate::model::Pmi,
    /// It with what was given to the bodies in the program, as it is shown.
    pmi_shown: crate::model::Pmi,
    pmi_made: std::collections::HashMap<u64, tolerances::ShownPmi>,
    tol_tool: Option<tolerances::TolTool>,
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
    /// Work in the background: what runs, what waits for it.
    work: work::Work,
    /// Files being read in the background, in the order asked for (see `import_later`).
    imports: Vec<(
        PathBuf,
        std::sync::mpsc::Receiver<Result<crate::files::Imported, String>>,
    )>,
    /// A shell being worked out in the background (a large free-form body takes a while).
    shell_job: Option<ShellJob>,
    fit_pending: bool,
    /// The model was empty in the last frame: its first body comes into view.
    was_empty: bool,
    edge_mode: bool,
    /// The Mate tool, while open.
    mate_tool: Option<mates::MateTool>,
    /// What the mates were last brought to.
    ties: crate::ties::Ties,
    bom_open: bool,
    /// The bill of materials by components, not by parts.
    bom_tree: bool,
    cards: cards::Cards,
    /// Project settings saved with the bodies (drawing tolerances).
    settings: crate::doc::Settings,
    /// File ▸ Export drawing: the window of tolerance values before the file dialog.
    drawing_open: bool,
    /// File ▸ Print drawing, while it is open.
    print: Option<print::PrintWindow>,
    /// What was found when the drawing was looked over.
    drawing_check: Option<drawing_check::Checkup>,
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
    /// Others at the project: who has it open, comments, its approval.
    team: Box<team::TeamState>,
    macros: Box<repeating::MacroState>,
    /// A step of the approval is being saved, not a change of the model.
    stepping: bool,
    window: egui::Context,
    revision_note: String,
    revision_diff: Option<(u32, Vec<String>)>,
    /// Plugins: the manager window, the last run's log, and a run going on.
    render: render::RenderState,
    film: films::FilmState,
    pages: pages::PageState,
    scans: Box<scans::ScansState>,
    regions: Box<regions::RegionsState>,
    mold: mold::MoldState,
    plugins_open: bool,
    plugin_log: String,
    plugin_job: Option<std::sync::mpsc::Receiver<(String, Result<crate::plugins::Run, String>)>>,
    /// Help ▸ About.
    about_open: bool,
    /// The lesson being done, and what its step was told of (a file written).
    lesson: Option<lessons::Running>,
    lesson_saw: Option<&'static str>,
    /// Where to go once it is said what becomes of the changes.
    /// Asked to be closed with changes not saved: what becomes of them is asked.
    closing: bool,
    /// Which of the projects opened since the start this is.
    number: usize,
    /// The projects open beside this one.
    strip: tabs::Strip,
    templates: templates::TemplatesState,
    /// The start card put away, the tab it shows, and the lessons done (read once).
    start_hidden: bool,
    start_tab: usize,
    lessons_done: Option<Vec<bool>>,
    /// The look in force, and whether it changed this frame (to apply and keep it).
    theme: crate::ui::theme::Theme,
    theme_changed: bool,
    settings_open: bool,
    /// The command run last, for Edit > Repeat the last command.
    last_cmd: Option<palette::Cmd>,
    /// The kinds of faces and edges the picking modes keep to, and what a click would pick.
    pick_kinds: (picking::FaceKind, picking::EdgeKind),
    hover: picking::Hover,
    /// The ring of commands round the pointer; it is asked for by its command.
    halo: Option<halo::Halo>,
    halo_asked: bool,
    /// The ribbon's chosen tab.
    ribbon_tab: usize,
    /// The view cube's turn under way.
    view_turn: Option<viewcube::ViewTurn>,
    /// What the cap of a 3D mouse turns the view about, until it is let go.
    puck_about: Option<nurbix_nurbs::Vec3>,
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
    exploding: exploding::Exploding,
    controllers: controllers::Controllers,
    speeds: speeds::SpeedsState,
    /// Modify ▸ Split body, while open.
    split: Option<SplitDialog>,
    /// Create ▸ Reference geometry, while open.
    ref_dialog: Option<RefDialog>,
    /// Modify ▸ Hole…, while open.
    hole_dialog: Option<holes::HoleDialog>,
    plastic: Option<plastic::PlasticDialog>,
    walls: Option<walls::WallsDialog>,
    bends: Option<bends::BendDialog>,
    punch: Option<punch::PunchDialog>,
    lofted: Option<lofted::LoftedDialog>,
    skeleton: Option<framing::SkeletonDialog>,
    framing: Option<framing::FrameDialog>,
    fitting: Option<fitting::FittingDialog>,
    pipes: Option<pipes::PipesDialog>,
    hose: Option<hoses::HoseDialog>,
    harness: Option<harnesses::HarnessDialog>,
    look_tool: Option<looks::LookTool>,
    swatches: looks::Swatches,
    board: Option<boards::BoardWindow>,
    /// The window that fills a body with a lattice.
    infill: Option<infill::InfillDialog>,
    through: Option<through::CutDialog>,
    cutting: Option<cutlist::CutDialog>,
    /// Modify ▸ Feature pattern…, while open.
    feature_pattern: Option<patterns::FeaturePatternDialog>,
    /// Create ▸ Standard part…, while open.
    standard_part: Option<fasteners::StandardPartDialog>,
    /// Create ▸ Gears… and Create ▸ Machine element….
    gears: Option<elements::GearsDialog>,
    chains: chains::ChainState,
    changes: changes::ChangesState,
    element: Option<elements::ElementDialog>,
    /// Modify ▸ Knit surfaces…, while open.
    knit_dialog: Option<knit::KnitDialog>,
    loft_dialog: Option<loft::LoftDialog>,
    /// The loft whose sections are to be changed (asked for in Properties).
    loft_wanted: Option<u64>,
    sweep_dialog: Option<sweeps::SweepDialog>,
    sweep_wanted: Option<u64>,
    mirror_dialog: Option<mirror::MirrorDialog>,
    /// A face a demo keeps picked.
    demo_face: Option<(u64, usize)>,
    /// Where the picked face was clicked (world).
    face_hit: Option<nurbix_nurbs::Vec3>,
    /// Edit ▸ Parameters: the window, the values last worked out, and the row that failed.
    params_open: bool,
    family: family::FamilyTool,
    rules: rules::RulesTool,
    own: own::OwnTool,
    /// The drawing as the last undo step left it: what is changed on it since is one more.
    drawing_rest: nurbix_mesh::drawing::Drawing,
    /// A step was made this frame.
    drawing_stepped: bool,
    /// Which member of a part file's family is to be put in.
    member_pick: Option<components::MemberPick>,
    /// Parameters or bindings changed: work them out again.
    params_dirty: bool,
    param_values: std::collections::HashMap<String, f64>,
    param_error: Option<(usize, String)>,
    analysis: Analysis,
    zebra: bool,
    curv: CurvCache,
    /// A body with mates moved by hand this frame: where it stood (position, rotation); the
    /// bodies joined to it go with it.
    group_moved: Option<(u64, [f64; 3], [f64; 3])>,
    /// The edit ([`Self::edits`]) after which bodies with a bound place were last put there.
    placed: u64,
    /// The flat pattern of a body asked for: as a body (`true`) or as a DXF.
    sheet_flat: Option<(u64, bool)>,
    /// The flat pattern Properties shows.
    flat_seen: Option<metal::Seen>,
    selected_edge: Option<(u64, usize)>,
    mover: mover::Mover,
    pulling: pulling::Pulling,
    /// The selection box being drawn in the view: where it began and where it is.
    select_from: Option<Pos2>,
    select_to: Option<Pos2>,
    /// The face or edge picked is only what a right click pointed at.
    pointed: bool,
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
    /// The machining job's window and what was worked out of it.
    jobs: jobs::JobState,
    /// The turning job's.
    lathe: lathes::LatheState,
    /// The wire cutting job's.
    erode: wire_cuts::WireState,
    /// The motion study's.
    moving: moving::MotionState,
    nesting: nesting::NestState,
    /// The Minkowski sum window: the body and the convex body.
    minkowski_dialog: Option<(Option<u64>, Option<u64>)>,
    gview: gview::GcodeView,
    continuity_dialog: Option<surfaces::ContinuityDialog>,
    /// The window of a surface tool (offset, thicken, extend, trim).
    surface_tool: Option<surfaces::SurfaceTool>,
    scale_tool: Option<scales::ScaleTool>,
    flex_tool: Option<flexes::FlexTool>,
    net_tool: Option<netpoints::NetTool>,
    free_tool: Option<freeform::FreeTool>,
    free_start: Option<freeform::FreeStart>,
    /// The window of a curve tool (Create ▸ Curves in space).
    wire_tool: Option<wires::WireTool>,
    equation_tool: Option<equations::EquationTool>,
    /// The curve whose equation is to be opened.
    equation_wanted: Option<u64>,
    combs: quality::Combs,
    joins: quality::Joins,
    /// The spline whose points are to be changed (asked for in Properties).
    wire_wanted: Option<u64>,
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
    /// The chamfer is not alike on both faces.
    round_bevel: Option<crate::model::Bevel>,
    /// Where it lies on the edges picked, for the view.
    bevel_marks: Option<bevels::Marks>,
    /// The faces' curvature is to run on into the round.
    round_smooth: bool,
    /// Those edges while the dialog is open, for the picked ones they were found for.
    round_chain_edges: Option<RoundChains>,
    path: Option<PathBuf>,
    dirty: bool,
    last_title: String,
    /// The autosave of this session (none: turned off, or screenshots and demos).
    autosave: Option<crate::autosave::Session>,
    /// Edits made (undo steps, undos and redos), counted for the autosave.
    edits: u64,
    /// How often what lies on faces and planes has been moved since the last edit (the edit's
    /// number, the times).
    followed: (u64, u32),
    /// `edits` when the autosave was last written (or the work saved), and when.
    autosaved: (u64, std::time::Instant),
    autosave_job: Option<std::thread::JoinHandle<std::io::Result<()>>>,
    /// Unsaved work of earlier sessions, offered at start.
    recover: Vec<crate::autosave::Leftover>,
}

/// The selection a set of sweep path hints was made for: body, picked edges, the picked edge,
/// the body's mesh and its placement.
type EdgeHintsKey = (u64, Vec<usize>, usize, usize, nurbix_brep::Xform);

/// All an undo step keeps besides the bodies: parameters and what they drive, reference
/// geometry, the family of parts, rules, and the drawing.
type ParamState = crate::doc::Settings;

/// Which side panels a window `width` wide has room for: (tree, properties).
fn panels_fit(width: f32) -> (bool, bool) {
    (width >= 820.0, width >= 1100.0)
}

/// What the device must have for the viewport's lists of draws.
fn wgpu_need() -> egui_wgpu::wgpu::Features {
    egui_wgpu::wgpu::Features::INDIRECT_FIRST_INSTANCE
}

/// `m` with every triangle a hair out of its plane: drawn over the surface it lies on it does
/// not flicker through it.
fn lifted(m: &nurbix_mesh::TriMesh) -> nurbix_mesh::TriMesh {
    let out = 1e-4 * m.bounds().map_or(0.0, |(lo, hi)| (hi - lo).length());
    let mut r = nurbix_mesh::TriMesh::default();
    for t in 0..m.triangles.len() {
        let [a, b, c] = m.triangle_vertices(t);
        let n = (b - a).cross(c - a);
        let up = n * (out / n.length().max(1e-300));
        let k = r.vertices.len() as u32;
        r.vertices.extend([a + up, b + up, c + up]);
        r.triangles.push([k, k + 1, k + 2]);
    }
    r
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
        // lists of draws when the device was given what they need (NURBIX_NO_INDIRECT draws one
        // by one, as a device without it does)
        let need = wgpu_need();
        let multi = !need.is_empty()
            && rs.device.features().contains(need)
            && std::env::var("NURBIX_NO_INDIRECT").is_err();
        rs.renderer
            .write()
            .callback_resources
            .insert(GpuResources::new(&rs.device, rs.target_format, multi));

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
        let mut app = Self::empty(&cc.egui_ctx, gpu_info, 0);
        app.film.card = Some(crate::offscreen::Card {
            device: rs.device.clone(),
            queue: rs.queue.clone(),
            multi,
        });
        app.work.inline = demo.is_some();
        app.bench = crate::bench::Bench::from_env();
        app.shot = screenshot.map(|path| Shot {
            path,
            frame: 0,
            script: script::Script::from_env(),
            image: Default::default(),
        });
        let autosave = (screenshot_free && demo.is_none() && crate::autosave::enabled())
            || crate::autosave::forced();
        // (before the file named at the start is opened: others are told by it who has it open)
        if let Some(dir) = crate::autosave::folder().filter(|_| autosave) {
            app.recover = crate::autosave::leftovers(&dir);
            app.autosave = crate::autosave::Session::start(&dir).ok();
        }
        app.set_scene(open, demo.as_deref());
        // NURBIX_BENCH_GRID: a large made-up assembly to measure on
        if let Some(grid) = crate::bench::grid_from_env(app.next_id) {
            app.next_id += grid.len() as u64;
            app.bodies.extend(grid);
            app.upload_pending = true;
            // built in the background as an opened file is, the view fitted once it is
            app.fit_pending = true;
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
        app.work.inline = false;
        app
    }

    /// A project with nothing in it, the `number`th opened.
    fn empty(ctx: &egui::Context, gpu_info: String, number: usize) -> Self {
        let mut app = Self {
            bodies: Model::default(),
            at_rest: Default::default(),
            part_files: Default::default(),
            cache: BuiltCache::default(),
            selected: None,
            also: Default::default(),
            tree: Default::default(),
            next_id: 1,
            // (what is known by its revision is not taken for another project's)
            next_rev: ((number as u64) << 40) + 1,
            undo: Vec::new(),
            redo: Vec::new(),
            camera: Camera::default(),
            scene: None,
            upload_pending: true,
            scene_gen: (number as u64) << 40,
            show_faces: true,
            show_edges: true,
            show_grid: true,
            pmi: Default::default(),
            pmi_shown: Default::default(),
            pmi_made: Default::default(),
            tol_tool: None,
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
            bench: None,
            shot: None,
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
            work: work::Work::new(ctx.clone(), number, false),
            imports: Vec::new(),
            shell_job: None,
            fit_pending: false,
            was_empty: false,
            edge_mode: false,
            mate_tool: None,
            ties: Default::default(),
            bom_open: false,
            bom_tree: true,
            cards: Default::default(),
            settings: Default::default(),
            drawing_open: false,
            print: None,
            drawing_check: None,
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
            team: Box::default(),
            macros: Box::default(),
            stepping: false,
            window: ctx.clone(),
            revision_note: String::new(),
            revision_diff: None,
            render: render::RenderState::default(),
            film: films::FilmState::default(),
            pages: pages::PageState::default(),
            scans: Box::default(),
            regions: Box::default(),
            mold: mold::MoldState::default(),
            plugins_open: false,
            plugin_log: String::new(),
            plugin_job: None,
            about_open: false,
            lesson: None,
            lesson_saw: None,
            closing: false,
            number,
            strip: Default::default(),
            templates: Default::default(),
            start_hidden: false,
            start_tab: 0,
            lessons_done: None,
            theme: crate::ui::theme::Theme::saved(),
            theme_changed: false,
            settings_open: false,
            last_cmd: None,
            pick_kinds: Default::default(),
            hover: Default::default(),
            halo: None,
            halo_asked: false,
            ribbon_tab: 0,
            view_turn: None,
            puck_about: None,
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
            exploding: Default::default(),
            controllers: Default::default(),
            speeds: Default::default(),
            split: None,
            ref_dialog: None,
            hole_dialog: None,
            plastic: None,
            walls: None,
            bends: None,
            punch: None,
            lofted: None,
            skeleton: None,
            framing: None,
            fitting: None,
            pipes: None,
            hose: None,
            harness: None,
            look_tool: None,
            swatches: Default::default(),
            board: None,
            infill: None,
            through: None,
            cutting: None,
            feature_pattern: None,
            standard_part: None,
            gears: None,
            chains: Default::default(),
            changes: Default::default(),
            element: None,
            knit_dialog: None,
            loft_dialog: None,
            loft_wanted: None,
            sweep_dialog: None,
            sweep_wanted: None,
            mirror_dialog: None,
            demo_face: None,
            face_hit: None,
            params_open: false,
            family: Default::default(),
            rules: Default::default(),
            own: Default::default(),
            drawing_rest: Default::default(),
            drawing_stepped: false,
            member_pick: None,
            params_dirty: false,
            param_values: Default::default(),
            param_error: None,
            analysis: Analysis::Off,
            zebra: false,
            curv: CurvCache::new(),
            group_moved: None,
            placed: 0,
            sheet_flat: None,
            flat_seen: None,
            selected_edge: None,
            mover: mover::Mover::default(),
            pulling: Default::default(),
            select_from: None,
            select_to: None,
            pointed: false,
            edge_set: None,
            edge_hints: None,
            curves: Vec::new(),
            cam: cam::CamState::default(),
            cut2d: cut2d::Cut2dState::default(),
            deviation: Box::default(),
            relief: Box::default(),
            tools: tools::ToolLibrary::default(),
            jobs: Default::default(),
            lathe: Default::default(),
            erode: Default::default(),
            moving: Default::default(),
            nesting: Default::default(),
            minkowski_dialog: None,
            gview: gview::GcodeView::default(),
            continuity_dialog: None,
            surface_tool: None,
            scale_tool: None,
            flex_tool: None,
            net_tool: None,
            free_tool: None,
            free_start: None,
            wire_tool: None,
            equation_tool: None,
            equation_wanted: None,
            combs: Default::default(),
            joins: Default::default(),
            wire_wanted: None,
            face_tool: None,
            fea: fea::FeaState::default(),
            round: None,
            selected_corner: None,
            round_corner: false,
            shell_dialog: None,
            round_end: None,
            round_bevel: None,
            bevel_marks: None,
            round_chain: true,
            round_smooth: false,
            round_chain_edges: None,
            path: None,
            dirty: false,
            last_title: String::new(),
            autosave: None,
            edits: 0,
            followed: (0, 0),
            autosaved: (0, std::time::Instant::now()),
            autosave_job: None,
            recover: Vec::new(),
        };
        // NURBIX_POST=grbl|linuxcnc|mach3|fanuc|haas|sinumerik|heidenhain picks the controller G-code is written for
        if let Some(d) = std::env::var("NURBIX_POST")
            .ok()
            .and_then(|k| nurbix_mesh::post::Dialect::from_key(&k))
        {
            app.cam.post.dialect = d;
        }
        app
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
        let member = self.bodies.assembly.open.map(crate::assembly::Member::new);
        let own = if geom.is_curves() {
            crate::model::CURVE_COLOR
        } else {
            PALETTE[(id as usize) % PALETTE.len()]
        };
        self.bodies.push(Body {
            id,
            // (named in the interface's language: "Kutu 1" in Turkish)
            name: format!("{} {}", tr(geom.label()), n),
            geom,
            xf: nurbix_brep::Xform::IDENTITY,
            rot: [0.0; 3],
            pos,
            color: own,
            density: 1.0,
            mates: Vec::new(),
            callouts: Vec::new(),
            looks: Default::default(),
            card: Default::default(),
            visible: true,
            rev,
            tail: Default::default(),
            used: false,
            // (what is made while a component is open is made in it)
            member,
        });
        self.selected = Some(id);
        self.upload_pending = true;
        id
    }

    /// An undo step back to bodies `before` (the parameters as they are now).
    fn push_undo(&mut self, before: Model) {
        let params = self.param_state();
        self.push_undo_with(before, params);
    }

    fn push_undo_with(&mut self, before: Model, mut params: ParamState) {
        self.macros.closed(&before);
        // (what the step itself does to the drawing is part of it)
        params.drawing = self.drawing_rest.clone();
        params.machining = self.jobs.rest.clone();
        params.turning = self.lathe.rest.clone();
        params.wire_cutting = self.erode.rest.clone();
        params.motion = self.moving.rest.clone();
        params.nesting = self.nesting.rest.clone();
        params.render = self.render.rest.clone();
        params.film = self.film.rest.clone();
        params.strength = self.fea.rest.clone();
        params.chains = self.chains.rest.clone();
        self.drawing_stepped = true;
        self.dirty = true;
        self.edits += 1;
        self.undo.push((before, params));
        if self.undo.len() > 200 {
            self.undo.remove(0);
        }
        self.redo.clear();
    }

    /// What an undo step keeps besides the bodies.
    fn param_state(&self) -> ParamState {
        self.settings.clone()
    }

    /// The drawing, the jobs and the studies as they are now: the next change of one of them is
    /// a step of its own.
    fn studies_at_rest(&mut self) {
        self.drawing_rest = self.settings.drawing.clone();
        self.jobs.rest = self.settings.machining.clone();
        self.lathe.rest = self.settings.turning.clone();
        self.erode.rest = self.settings.wire_cutting.clone();
        self.moving.rest = self.settings.motion.clone();
        self.nesting.rest = self.settings.nesting.clone();
        self.render.rest = self.settings.render.clone();
        self.film.rest = self.settings.film.clone();
        self.fea.rest = self.settings.strength.clone();
        self.chains.rest = self.settings.chains.clone();
    }

    /// Changes of the drawing or the machining job alone become an undo step, once a drag is
    /// let go and a field left.
    fn drawing_step(&mut self, ctx: &egui::Context) {
        if std::mem::take(&mut self.drawing_stepped) {
            self.studies_at_rest();
            return;
        }
        let same = self.settings.drawing == self.drawing_rest
            && self.settings.machining == self.jobs.rest
            && self.settings.turning == self.lathe.rest
            && self.settings.wire_cutting == self.erode.rest
            && self.settings.motion == self.moving.rest
            && self.settings.nesting == self.nesting.rest
            && self.settings.render == self.render.rest
            && self.settings.film == self.film.rest
            && self.settings.strength == self.fea.rest
            && self.settings.chains == self.chains.rest;
        if same || ctx.input(|i| i.pointer.any_down()) || ctx.memory(|m| m.focused().is_some()) {
            return;
        }
        self.push_undo_with(self.bodies.clone(), self.settings.clone());
        self.drawing_stepped = false;
        self.studies_at_rest();
    }

    /// Bodies and parameters back as `step` has them; what they were goes into the returned
    /// step.
    fn swap_step(&mut self, step: (Model, ParamState)) -> (Model, ParamState) {
        let (bodies, settings) = step;
        // (what is on the sheet and no step yet goes back with the step before it)
        let was = (
            std::mem::replace(&mut self.bodies, bodies),
            std::mem::replace(&mut self.settings, settings),
        );
        self.studies_at_rest();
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
            self.macros.undone(&self.bodies);
            self.status = tr("Undo").into();
        }
    }

    fn do_redo(&mut self) {
        self.dirty = true;
        self.edits += 1;
        if let Some(next) = self.redo.pop() {
            self.macros.closed(&self.bodies);
            let now = self.swap_step(next);
            self.undo.push(now);
            self.status = tr("Redo").into();
        }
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
                ui.horizontal_wrapped(|ui| {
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

    /// Collect finished background tessellations and start new ones for stale bodies.
    fn poll_builds(&mut self, ctx: &egui::Context) {
        if let Some(rx) = &self.build_rx {
            use work::BUILD;
            match rx.try_recv() {
                Ok(results) => {
                    for r in results {
                        self.cache.accept(r);
                    }
                    self.cache.prune(&self.bodies);
                    for b in &self.bodies {
                        let built = self.cache.get(b.id);
                        if let Some(e) = built.and_then(|c| c.error.as_ref().or(c.note.as_ref())) {
                            self.status = format!("{}: {}", b.name, crate::i18n::tr_said(e));
                        }
                    }
                    self.build_rx = None;
                    self.upload_pending = true;
                    ctx.request_repaint();
                }
                Err(std::sync::mpsc::TryRecvError::Empty) => {
                    // nothing of what is being built is wanted any more (undone, edited on):
                    // it makes way
                    let wanted = |&(id, rev): &(u64, u64)| {
                        self.bodies.iter().any(|b| b.id == id && b.rev == rev)
                    };
                    if self.work.seconds(BUILD) > 1.0 && !self.work.building.iter().any(wanted) {
                        self.work.stop(BUILD);
                    }
                    ctx.request_repaint_after(std::time::Duration::from_millis(60));
                    return;
                }
                Err(std::sync::mpsc::TryRecvError::Disconnected) => {
                    self.build_rx = None;
                    if self.work.cancelled(BUILD) {
                        self.give_up_build();
                    }
                }
            }
        }
        let jobs = self.cache.missing(&self.bodies);
        if jobs.is_empty() {
            self.run_waiting();
            if self.fit_pending {
                self.fit_pending = false;
                self.fit_view();
            }
            return;
        }
        let known = self.cache.part_snapshot();
        self.work.building = jobs.iter().map(|j| (j.id, j.rev)).collect();
        let count = std::sync::atomic::Ordering::Relaxed;
        self.build_rx = Some(self.work.spawn(
            work::BUILD,
            tr("Building bodies").into(),
            move |p| {
                run_jobs_told(
                    jobs,
                    known,
                    |n| p.total.store(n, count),
                    || {
                        p.done.fetch_add(1, count);
                    },
                )
            },
            Vec::new,
        ));
    }

    fn handle_keys(&mut self, ctx: &egui::Context) {
        // (to another project also from a sketch or a field)
        if !crate::keys::waiting() {
            for (k, held) in crate::keys::pressed(ctx) {
                match palette::cmd_of_keys(k) {
                    Some(palette::Cmd::NextProject) if !held => self.turn_tabs(true),
                    Some(palette::Cmd::PreviousProject) if !held => self.turn_tabs(false),
                    _ => {}
                }
            }
        }
        if self.sketch.is_some()
            || self.halo.is_some()
            || ctx.egui_wants_keyboard_input()
            || crate::keys::waiting()
        {
            return;
        }
        // Ctrl+C in measure mode copies the result as text
        if self.measure_mode
            && self.measure.len() >= 2
            && ctx.input(|i| i.events.iter().any(|e| matches!(e, egui::Event::Copy)))
        {
            ctx.copy_text(measure_text(&self.measure));
            self.status = tr("Measurement copied").into();
        }
        self.clipboard_keys(ctx);
        if ctx.input(|i| i.key_pressed(Key::Escape)) {
            let shaping = self.escape_freeform();
            let idle =
                !self.mover.on && !shaping && self.net_tool.is_none() && self.tol_tool.is_none();
            let idle = idle && self.look_tool.is_none();
            self.mover.on = false;
            self.net_tool = None;
            self.close_tolerances();
            self.close_looks();
            if idle && self.round.is_none() && self.picked_sub().is_some() {
                self.drop_sub();
            }
        }
        for (k, held) in crate::keys::pressed(ctx) {
            let Some(c) = palette::cmd_of_keys(k) else {
                continue;
            };
            // (a key held down goes on undoing, but does not switch a mode to and fro)
            if held && !matches!(c, palette::Cmd::Undo | palette::Cmd::Redo) {
                continue;
            }
            if matches!(c, palette::Cmd::NextProject | palette::Cmd::PreviousProject) {
                continue;
            }
            if c == palette::Cmd::Delete {
                self.delete_picked();
            } else {
                self.run_cmd(c);
            }
        }
    }

    /// The delete key: what is picked on the sheet or the callout being set, else the bodies.
    fn delete_picked(&mut self) {
        if self.drawing_open {
            // the sheet stands in the model's place: what is picked there, never a body
            let at = self.drawing_preview.at;
            if let Some(sheet) = self.settings.drawing.sheets.get_mut(at) {
                self.dirty |= dims::remove_picked(sheet, &mut self.drawing_preview);
            }
        } else if self.tol_tool.is_some() {
            // the callout being set, never the body it is on
            self.remove_callout();
        } else if self.look_tool.is_some() {
            // what is being painted, never the body
            self.remove_look();
        } else if !self.delete_in_freeform() {
            self.delete_selected();
        }
    }
}

/// Whether the keys pressed undo (`true`) or redo (`false`), in the model and in a sketch.
pub fn undoes(k: crate::keys::Keys) -> Option<bool> {
    match palette::cmd_of_keys(k)? {
        palette::Cmd::Undo => Some(true),
        palette::Cmd::Redo => Some(false),
        _ => None,
    }
}

impl eframe::App for NurbixApp {
    /// A screenshot is taken as if the mouse were elsewhere: nothing lit under it.
    fn raw_input_hook(&mut self, _ctx: &egui::Context, raw: &mut egui::RawInput) {
        if let Some(shot) = &mut self.shot {
            raw.events.retain(|e| {
                !matches!(
                    e,
                    egui::Event::PointerMoved(_)
                        | egui::Event::MouseMoved(_)
                        | egui::Event::PointerButton { .. }
                        | egui::Event::PointerGone
                )
            });
            if shot.frame == 6 {
                shot.script.play(raw);
            }
        }
    }

    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        let ctx = &ui.ctx().clone();
        let started = std::time::Instant::now();
        let before = self.bodies.clone();
        let params_before = self.param_state();
        self.edit_started = false;
        self.puck_buttons(ctx);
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
        self.tabs_ui(ui);
        egui::Panel::bottom("status").show(ui, |ui| {
            ui.horizontal(|ui| {
                self.work_ui(ui);
                if !self.imports.is_empty() {
                    ui.spinner();
                }
                ui.label(crate::i18n::tr_said(&self.status));
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    let tris: usize = self
                        .bodies
                        .iter()
                        .filter(|b| b.visible)
                        .filter_map(|b| self.cache.get(b.id))
                        .map(|c| c.mesh.triangles.len())
                        .sum();
                    ui.weak(tf!("{} bodies · {} triangles", self.bodies.len(), tris));
                    self.rules_status(ui);
                    self.team_status(ui);
                });
            });
        });
        self.team_strip(ui);
        self.macro_strip(ui);
        // the side panels fold away on a narrow window: the properties first, then the tree
        let fit = panels_fit(ui.max_rect().width());
        if self.panels_fit != Some(fit) {
            self.panels_fit = Some(fit);
            (self.tree_open, self.props_open) = fit;
        }
        // (the drawing's sheet takes the model tree's room)
        let mut open = self.tree_open && !self.drawing_open;
        egui::Panel::left("tree")
            .default_size(240.0)
            .size_range(170.0..=420.0)
            .show_collapsible(ui, &mut open, |ui| self.tree_ui(ui));
        if !self.drawing_open {
            self.tree_open = open;
        }
        self.poll_work();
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
            .filter(|s| !s.reference_asked && s.body.is_none() && self.cache.holds(&self.bodies))
            .map(|s| s.data.plane);
        if let Some(plane) = ask {
            let refs = self.sketch_reference(plane);
            if let Some(s) = self.sketch.as_mut() {
                s.reference = refs;
                s.reference_asked = true;
            }
        }
        // (and is laid over the model, seen along its normal)
        let over = self
            .sketch
            .as_ref()
            .is_some_and(|s| s.behind_on != Some((s.data.plane, s.wraps())))
            && self.cache.holds(&self.bodies);
        if over {
            self.lay_behind();
        }
        if let Some((id, as_body)) = self.sheet_flat.take() {
            if as_body {
                self.flat_pattern(id, None);
            } else {
                self.export_flat(id);
            }
        }
        if let Some((id, pos, rot)) = self.group_moved.take() {
            crate::model::move_group(&mut self.bodies, id, pos, rot);
            self.upload_pending = true;
        }
        if self.ties.follow(&mut self.bodies, &self.cache) {
            self.settle_inside();
            self.upload_pending = true;
        }
        if solve_mates(&mut self.bodies) {
            self.upload_pending = true;
        }
        self.settle_components();
        // what is made from other bodies follows them (once a drag is let go)
        if self.work.inline || !ctx.input(|i| i.pointer.any_down()) {
            let next = &mut self.next_rev;
            let moved = crate::derived::relink(&mut self.bodies, |_| {
                *next += 1;
                *next
            });
            self.upload_pending |= moved;
            self.follow_places();
            self.keep_places();
            // (before any of it is built: once for all the components of a part)
            self.settle_components();
        }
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
        self.side_panel(ui);
        self.moving_strip(ui);
        // the tools draw themselves into the side panel's tabs (or a window of their own)
        self.boolean_dialog_ui(ctx);
        self.pattern_dialog_ui(ctx);
        self.shell_dialog_ui(ctx);
        self.cam_dialog_ui(ctx);
        self.finish_dialog_ui(ctx);
        self.drill_dialog_ui(ctx);
        self.cut2d_dialog_ui(ctx);
        self.deviation_dialog_ui(ctx);
        self.scans_ui(ctx);
        self.regions_ui(ctx);
        self.relief_dialog_ui(ctx);
        self.tool_library_ui(ctx);
        self.controllers_ui(ctx);
        self.speeds_ui(ctx);
        self.nesting_ui(ctx);
        self.minkowski_dialog_ui(ctx);
        self.vcarve_dialog_ui(ctx);
        self.gcode_dialog_ui(ctx);
        self.sim_dialog_ui(ctx);
        self.job_tick(ctx);
        self.job_ui(ctx);
        self.lathe_tick(ctx);
        self.erode_tick(ctx);
        self.lathe_ui(ctx);
        self.erode_ui(ctx);
        self.moving_tick(ctx);
        self.moving_ui(ctx);
        self.motion_study_ui(ctx);
        self.revisions_ui(ctx);
        self.team_ui(ctx);
        self.macros_ui(ctx);
        self.plugins_ui(ctx);
        self.render_ui(ctx);
        self.film_ui(ctx);
        self.page_ui(ctx);
        self.mold_dialog_ui(ctx);
        self.poll_plugin(ctx);
        self.continuity_dialog_ui(ctx);
        self.surface_tool_ui(ctx);
        self.scale_tool_ui(ctx);
        self.flex_tool_ui(ctx);
        self.net_tool_ui(ctx);
        self.freeform_ui(ctx);
        self.wire_ui(ctx);
        self.equation_ui(ctx);
        self.combs_ui(ctx);
        self.joins_ui(ctx);
        self.face_tool_ui(ctx);
        self.fea_ui(ctx);
        self.section_ui(ctx);
        self.bom_ui(ctx);
        self.drawing_ui(ctx);
        self.print_ui(ctx);
        self.draft_ui(ctx);
        self.interference_ui(ctx);
        self.palette_ui(ctx);
        if std::mem::take(&mut self.halo_asked) {
            self.open_halo(ctx);
        }
        self.halo_ui(ctx);
        self.settings_ui(ctx);
        self.explode_ui(ctx);
        self.split_ui(ctx);
        self.references_ui(ctx);
        self.parameters_ui(ctx);
        self.family_ui(ctx);
        self.rules_ui(ctx);
        self.own_ui(ctx);
        self.member_pick_ui(ctx);
        self.hole_dialog_ui(ctx);
        self.plastic_dialog_ui(ctx);
        self.walls_ui(ctx);
        self.bends_ui(ctx);
        self.punch_ui(ctx);
        self.lofted_ui(ctx);
        self.skeleton_ui(ctx);
        self.framing_ui(ctx);
        self.fitting_ui(ctx);
        self.pipes_ui(ctx);
        self.hose_ui(ctx);
        self.harness_ui(ctx);
        self.looks_ui(ctx);
        self.board_ui(ctx);
        self.infill_ui(ctx);
        self.through_ui(ctx);
        self.cutting_ui(ctx);
        self.feature_pattern_ui(ctx);
        self.standard_part_ui(ctx);
        self.gears_ui(ctx);
        self.chains_ui(ctx);
        self.changes_ui(ctx);
        self.element_ui(ctx);
        self.knit_ui(ctx);
        self.loft_ui(ctx);
        self.sweep_ui(ctx);
        self.mirror_ui(ctx);
        self.mate_ui(ctx);
        self.tolerances_ui(ctx);
        if self.about_open {
            let mut open = true;
            egui::Window::new(tr("About Nurbix"))
                .open(&mut open)
                .resizable(false)
                .collapsible(false)
                .show(ctx, |ui| {
                    ui.horizontal_wrapped(|ui| {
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
                    ui.horizontal_wrapped(|ui| {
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
        self.templates_ui(ctx);
        self.leave_ui(ctx);
        self.lesson_ui(ctx, ui.available_rect_before_wrap());
        let mut outcome = Outcome::Continue;
        egui::CentralPanel::default()
            .frame(egui::Frame::new().fill(crate::ui::palette(ctx).view_bottom))
            .show(ui, |ui| match &mut self.sketch {
                Some(sk) => outcome = sk.canvas(ui),
                None if self.drawing_open => self.drawing_sheet_ui(ui),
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
        self.rules_follow_names(&before);
        if self.edit_started {
            self.push_undo_with(before, params_before);
        }
        self.drawing_step(ctx);
        let empty = self.bodies.is_empty();
        if std::mem::replace(&mut self.was_empty, empty) && !empty {
            self.fit_view();
        }
        self.rules_tick(ctx);
        let title = format!(
            "{}{} — Nurbix",
            self.project_name(),
            if self.dirty { " •" } else { "" }
        );
        if title != self.last_title {
            ctx.send_viewport_cmd(egui::ViewportCommand::Title(title.clone()));
            self.last_title = title;
        }
        self.recover_ui(ctx);
        self.autosave_tick(ctx);
        self.team_tick();
        self.part_files_tick(ctx);
        self.handle_screenshot(ctx);
        self.bench_tick(ctx, started);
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
    ui.horizontal_wrapped(|ui| {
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
    ui.horizontal_wrapped(|ui| match f.kind {
        Coupling::Gear => {
            let mut ring = f.a * f.b < 0.0;
            let (mut a, mut b) = (f.a.abs(), f.b.abs());
            ui.label(tr("Teeth"));
            for (v, name) in [(&mut a, tr("leader ")), (&mut b, tr("this "))] {
                ui.add(
                    egui::DragValue::new(v)
                        .speed(0.2)
                        .range(1.0..=10_000.0)
                        .prefix(name),
                );
            }
            ui.checkbox(&mut ring, tr("Ring gear")).on_hover_text(tr(
                "The larger one has its teeth inside: the two turn the same way",
            ));
            // (the ring's teeth are negative)
            (f.a, f.b) = match (ring, a > b) {
                (false, _) => (a, b),
                (true, true) => (-a, b),
                (true, false) => (a, -b),
            };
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
            let f = f.clone();
            m.couple(f, lk, lv);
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
        assert!(text.starts_with("distance 5 mm (dx -3, dy -4"));
        assert!(text.contains("second distance 2 mm"));
        assert!(text.ends_with("angle 90.0000°"));
        assert_eq!(measure_text(&pts[..2]).lines().count(), 1);
    }

    #[test]
    fn a_density_is_named_after_its_material_or_custom() {
        assert_eq!(material_name(2.70e-3), "Aluminium");
        assert_eq!(material_name(7.85e-3), "Steel");
        assert_eq!(material_name(1.0), "Not set");
        assert_eq!(material_name(1.23e-3), "Custom");
    }
}
